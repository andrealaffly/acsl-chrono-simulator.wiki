## 🎛️ How to Add a Controller

Controllers belong to a **platform**. Each platform keeps its own controllers in `controllers/`:

```text
include/sim-uav/sim-platforms/sim-<platform>/controllers/<controller>/<controller>-<platform>.hpp
src/sim-uav/sim-platforms/sim-<platform>/controllers/<controller>/<controller>-<platform>.cpp
chrono-assets/parameters/<platform>/<CONTROLLER>/gains_<CONTROLLER>.json
```

This page dissects **MRAC Geometric on the medium quadcopter** (`quadm`, controller key `mrac_geometric`), then shows how to add your own controller. Each platform has a geometric MRAC implementation. For the control equations and signal paths, see [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems).

Choose the procedure that matches the transfer:

| Task | Procedure |
|---|---|
| Add a native simulator law or a separately selectable copy | Follow the class walkthrough and [registration steps](#adding-your-own-controller) below. |
| Adapt a native controller to another simulated UAV | Start with [Port between simulator platforms](#port-between-simulator-platforms), then use the same registration steps. |
| Transfer a native controller to ACSL Flight Stack | Prepare the [donor handoff](#prepare-a-controller-for-flight-stack-transfer), then follow [Porting a controller from the Chrono simulator](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Porting-a-Controller-from-the-Chrono-Simulator) in the receiving wiki. |

The transfer additions are checked against simulator revision `41dc8b09e2021092e33547b55f7c702fa54ffe35` and flight-stack revision `60493176743d11c6d3ac034a22b61492efa8699e`. Sections 1–6 illustrate the existing geometric MRAC interface; their equations, state count and gains are example-specific. The porting and handoff procedures apply to any controller. Existing snippets remain shortened teaching examples; use the pinned implementation when constructing a build. A registered native controller does not establish a corresponding flight-stack implementation. Companion wiki links name the prepared pages at their intended GitHub addresses; publication is separate.

> [!NOTE]
> The controller receives position and linear velocity in North–East–Down (NED). It receives attitude relative to NED and angular rates in the selected local frame. For frame selection, units, and the time associated with each sample, see [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing).

> [!TIP]
> Read [How to Set Up a New UAV](How-to-Set-Up-A-New-UAV) first if C++ syntax like `_acsl_::_quadm_::` or `chrono::ChVector3d` is new to you. It has a short primer.

---

## How a controller is called

In MIL with local control enabled, `sim-bridge` advances physics, then calls `update()` and `run()` on the selected controller. In the ordinary motor interface, the bridge reads the motor commands and applies them for the next physics interval. See [Simulator Architecture and Execution Flow](Simulator-Architecture-and-Execution-Flow).

After startup initialization, each local control step calls `update(...)`, then `run(dt)`, then reads the active `get_t1()` through `get_t8()` channels. Record the state/reference sample and the output phase when comparing this route with an external controller.

Local controllers inherit from `controller_base` (`include/sim-utilities/sim-control-base.hpp`). It holds references to the trajectory (`m_traj`) and logger, and stores up to eight normalized motor commands in `control_input`. The bridge reads the channels for the platform's motors and applies the platform's motor calibration.

---

## 1. The header: `mrac-geometric-quadm.hpp`

The header declares **what** the controller has. Trimmed to the essentials:

```cpp
#include "sim-control-base.hpp"       // controller_base
#include "quadm-parameter-file.hpp"   // MASS, inertia, MAX_THRUST, mixer matrix, thrust polynomial

namespace _acsl_ { namespace _quadm_ { namespace _mrac_geometric_ {

constexpr int NSI = 111;              // number of states the controller integrates (see step 5)

struct controller_internal_parameters {         // "cip": gains and fixed matrices, read from JSON
    Eigen::Matrix<double, 3, 3> Kp_tran;
    Eigen::Matrix<double, 3, 3> Kd_tran;
    // ...
};

struct controller_integrated_state_members {    // "csm": states that are integrated over time
    Eigen::Matrix<double, 3, 1> e_tran_pos_I;   // integral of position error
    Eigen::Matrix<double, 6, 3> K_hat_x_tran;   // adaptive gains
    // ...
};

struct controller_internal_members {            // "cim": everything computed during a step
    double t;
    Eigen::Matrix<double, 3, 1> r_user;         // reference position
    // ...
};

class mrac_geometric : public ::_acsl_::_control_::controller_base,   // the controller interface
                       public ::_acsl_::_logger_::blackbox           // the logging interface
{
public:
    mrac_geometric(_acsl_::_logger_::simlog& logger, ::_acsl_::_trajectory_::trajectorybase& trajectory);

    void init() override;                                    // load gains, set up
    void read_params(const std::string& jsonFile) override;  // parse the gains JSON
    void update(double time, double x, double y, double z,
                double vx, double vy, double vz,
                double q0, double q1, double q2, double q3,
                double roll, double pitch, double yaw,
                double w_x, double w_y, double w_z) override; // receive the state
    void run(const double time_step_rk4_) override;          // compute the control

    bool InitiateLogging() override;                         // logging (blackbox)
    void ConfigureHeaders() override;
    void LogData() override;

private:
    _control_::rk4_array<double, NSI> y, dy;                 // integrator state and derivative
    void model(const _control_::rk4_array<double, NSI>& y, _control_::rk4_array<double, NSI>& dy, double t);
    boost::numeric::odeint::runge_kutta4<_control_::rk4_array<double, NSI>> rk4;

    controller_internal_parameters      cip;
    controller_internal_members         cim;
    controller_integrated_state_members csm;

    void compute_translational_control_in_I();   // your algorithm, split into readable steps
    void compute_u1_R_d();
    void compute_rotational_control();
    void compute_normalized_thrusts();
    void assign_from_rk4();
};

} } }
```

> [!NOTE]
> Platform constants that every controller of that platform shares, such as `MASS`, `inertia_matrix_q`, `MAX_THRUST`, `mixer_matrix_quadm` and `thrust_polynomial_coeff_quadm`, live in `controllers/quadm-parameter-file.hpp`.

---

## 2. Constructor and `init()`: load the gains

```cpp
mrac_geometric::mrac_geometric(_acsl_::_logger_::simlog& logger, ::_acsl_::_trajectory_::trajectorybase& trajectory)
    : ::_acsl_::_control_::controller_base(logger, trajectory)    // hand logger + trajectory to the base
{
    init();
}

void mrac_geometric::init()
{
    read_params("../chrono-assets/parameters/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json");

    y.fill(0.0);            // integrator starts at zero
    dy.fill(0.0);

    InitiateLogging();      // create the log folder
    ConfigureHeaders();     // write the CSV header row

    // ... build fixed matrices from the gains, e.g. solve the Lyapunov equation:
    cip.P_tran = ::_lyapunov_solver_::RealContinuousLyapunovEquation(cip.A_ref_tran, cip.Q_tran);
}
```

The path is relative to `build/`, where `acsl_sim` runs.

---

## 3. `read_params()`: the gains file

Each matrix in the JSON has a `scaling_coef` and a `matrix`:

```json
{
  "TRANSLATIONAL": {
    "KP_translational": {
      "scaling_coef": 1.0,
      "matrix": [[8.0, 0.0, 0.0],
                 [0.0, 9.0, 0.0],
                 [0.0, 0.0, 9.0]]
    }
  },
  "ROBUSTIFICATION": {
    "sigma_x_translational": 0.0
  }
}
```

```cpp
void mrac_geometric::read_params(const std::string& jsonFile)
{
    std::ifstream file(jsonFile);
    nlohmann::json j;
    file >> j;

    // matrix entries: scaling_coef * matrix, checked to be 3x3
    cip.Kp_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KP_translational"], 3, 3);

    // plain numbers
    cip.sigma_x_translational = j["ROBUSTIFICATION"]["sigma_x_translational"];
}
```

> [!TIP]
> Use this `{scaling_coef, matrix}` layout and the folder naming below for the GUI's **Gains** tab. To tune the controller with the genetic algorithm, map its logged signals in [Logging](#6-logging). See [Stored and effective gains](Controller-Parameters-and-Gain-Tuning#stored-and-effective-gains).

---

## 4. `update()`: read the state and the reference

```cpp
void mrac_geometric::update(double time, double x, double y, double z, double vx, double vy, double vz,
                            double q0, double q1, double q2, double q3,
                            double roll, double pitch, double yaw, double w_x, double w_y, double w_z)
{
    cim.t = time;
    cim.x_tran_pos << x, y, z;                                  // NED position [m]
    cim.x_tran_vel << vx, vy, vz;                               // NED velocity [m/s]
    cim.q     = Eigen::Quaterniond(q0, q1, q2, q3).normalized();
    cim.Rji   = cim.q.toRotationMatrix();                       // body -> inertial
    cim.omega << w_x, w_y, w_z;                                 // body rates [rad/s]

    m_traj.UpdateModule(time);                                  // ask the trajectory module for time t
    cim.r_user      = m_traj.GetPosition();
    cim.r_dot_user  = m_traj.GetVelocity();
    cim.r_ddot_user = m_traj.GetAcceleration();
    cim.psi_user    = m_traj.GetEulerAngle()(2);                // yaw reference

    assign_from_rk4();                                          // unpack integrated states into csm
}
```

The reference comes from whichever [trajectory module](Trajectory-Modules) is enabled.

---

## 5. `run()`: the control law

```cpp
void mrac_geometric::run(const double time_step_rk4_)
{
    compute_translational_control_in_I();     // 1. outer loop: position -> desired force
    compute_translational_control_rate();     // 2. derivative of that force (filtered)
    compute_u1_R_d();                         // 3. total thrust u1 and desired attitude R_d
    compute_rotational_control();             // 4. inner loop: attitude -> moments
    compute_normalized_thrusts();             // 5. forces/moments -> motor commands (0..1)

    rk4.do_step(boost::bind(&mrac_geometric::model, this, bph::_1, bph::_2, bph::_3),
                y, cim.t, time_step_rk4_);    // 6. integrate integral errors, adaptive gains, filters

    this->LogData();                          // 7. write one log row
}
```

**The allocation and normalization step fills the commands consumed by the bridge.** It writes `control_input`:

```cpp
void mrac_geometric::compute_normalized_thrusts()
{
    cim.Thrust     = mixer_matrix_quadm * cim.u;                            // [u1, moments] -> thrust per motor [N]
    cim.Sat_Thrust = cim.Thrust.cwiseMin(MAX_THRUST).cwiseMax(MIN_THRUST);  // saturate

    control_input(0) = ::_shared_::_compute_::evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(0));
    control_input(1) = ::_shared_::_compute_::evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(1));
    control_input(2) = ::_shared_::_compute_::evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(2));
    control_input(3) = ::_shared_::_compute_::evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(3));
}
```

`thrust_polynomial_coeff_quadm` converts newtons to the normalized command. It is the `thrust_to_normalized_thrust_polynomial` output of the [motor polynomial MATLAB script](How-to-Set-Up-A-New-UAV#-getting-the-motor-polynomials-matlab-scriptsmotor-thrust-polynomial).

### The integrator

> [!NOTE]
> **In plain words:** many control laws contain quantities that *evolve over time*: an integral of the error, a reference model, adaptive gains, filters. You write down how fast each one changes (its derivative), and the integrator works out the new values for the next step.
>
> - **`y`** is one long list of numbers holding all those quantities. **`dy`** holds their rates of change.
> - **`NSI`** is the length of that list. Count every number: a 3×1 vector adds 3, a 6×3 matrix adds 18. In MRAC Geometric they add up to 111.
> - **`model()`** packs your derivatives into `dy`, one quantity after another.
> - **`assign_from_rk4()`** unpacks the new values from `y` back into named variables, **in the same order**.
> - **`rk4.do_step(...)`** in `run()` advances the stored controller states by one time step with the RK4 stepper.
>
> If `NSI` or the order is wrong, values can end up in the wrong variables. If your controller has nothing to integrate (for example a plain PD controller), this state storage is unnecessary.

For the integrated states in this example, `model()` packs derivatives computed earlier in `run()` into `dy`. `assign_from_rk4()` unpacks the integrated values from `y`. Both must list the members **in the same order**, and `NSI` must equal the total number of scalars.

When adding a state, record its shape, offset, initialization, derivative and reset condition. Initialization based on the first measured error must update both the named member and its packed values. Check that every derivative slot is written. The cached-derivative callback in this example does not reevaluate the feedback dynamics at each intermediate RK4 state; changing that behavior is a separate numerical change to compare explicitly.

```cpp
void mrac_geometric::model(const _control_::rk4_array<double, NSI>& y, _control_::rk4_array<double, NSI>& dy, double t)
{
    int index = 0;
    ::_shared_::_serialize_::assignElementsToDxdt(cim.e_tran_pos,       dy, index);   // d/dt of e_tran_pos_I
    ::_shared_::_serialize_::assignElementsToDxdt(cim.K_hat_x_tran_dot, dy, index);   // d/dt of K_hat_x_tran
    // ...
}

void mrac_geometric::assign_from_rk4()
{
    int index = 0;
    ::_shared_::_deserialize_::assignElementsToMembers(csm.e_tran_pos_I, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.K_hat_x_tran, y, index);
    // ... same order as model()
}
```

---

## 6. Logging

```cpp
bool mrac_geometric::InitiateLogging()
{
    return _logger_::_filesystem_::setupControllerLogging(this->m_logger, "quadm", "MRAC_GEOMETRIC");
}

void mrac_geometric::ConfigureHeaders()        // one header per column
{
    std::ostringstream oss;
    oss << ", " << "Controller Time [s], " << "Position x [m], " /* ... */ ;
    // ... write oss to the control logger (copy the tail of this function from mrac-geometric)
}

void mrac_geometric::LogData()                 // one value per column, same order
{
    std::ostringstream oss;
    oss << ", " << cim.t << ", " << cim.x_tran(0) << ", " /* ... */ ;
    BOOST_LOG(m_logger.GetControlLogger()) << oss.str();
}
```

Logs are written under `sim-log/`. For genetic algorithm (GA) tuning, match the `columns` settings in `config/ga-config.yaml` to the controller log header. At source revision `1bd727982e0c`, the shipped contract is:

| Configuration field | Required log columns, in axis order |
|---|---|
| `time` | `Controller Time [s]` |
| `position` | `Position x [m]`, `Position y [m]`, `Position z [m]` |
| `position_reference` | `User Position x [m]`, `User Position y [m]`, `User Position z [m]` |
| `velocity` | `Velocity x [m/s]`, `Velocity y [m/s]`, `Velocity z [m/s]` |
| `velocity_reference` | `User Velocity x [m/s]`, `User Velocity y [m/s]`, `User Velocity z [m/s]` |
| `thrust_pattern` | `Normalized Thrust 1 [-]` through `Normalized Thrust N [-]`, with consecutive motor indices |

The GA computes position and velocity errors as **plant minus user trajectory** from these pairs. Preserve the common axis order, units, frames, and physical-point meanings. A controller may additionally log errors relative to an internal MRAC reference model; those diagnostic channels do not replace the plant/user pairs required by the shipped tuner. Check the columns in a fresh baseline log. The baseline checks also verify copied gains, finite metrics, usable flight duration, process exit, and the simulator's `TRAJECTORY TMAX [s]` announcement. [Current GA column contract][ga-columns-current] · [Metric calculation][ga-metrics-current] · [Baseline checks][ga-session-current].

Choose gain entries and parameterizations consistent with the controller's design assumptions. In particular, use `full` mode for a symmetric positive-definite matrix when its independent Cholesky-factor entries should vary. The factor is lower triangular with strictly positive diagonal entries. Start from hand-tuned gains or gains adapted and checked for this vehicle. See [Select the gain and define the search](Controller-Parameters-and-Gain-Tuning#select-the-gain-and-define-the-search), [Understand what the tuner scores](Controller-Parameters-and-Gain-Tuning#understand-what-the-tuner-scores), and [Find the run and choose the log](Reading-and-Preserving-Simulation-Results#find-the-run-and-choose-the-log).

---

## Port between simulator platforms

A controller port reuses a law with an explicitly revised plant and interface contract. Identify the source and destination platform, controller key and commit before making the copy. Keep a runnable source-platform baseline and document the destination's nominal parameters separately from the physical Chrono plant.

| Boundary | Decision required before transferring the law |
|---|---|
| State and physical point | Check axes, quaternion order, angular-rate representation, and the physical points associated with position and velocity. NED coordinates alone do not make two state interfaces equivalent. Use [Frames, units, and timing](Coordinate-Frames-Units-and-Timing#position-and-velocity-refer-to-physical-points). |
| Reference and memory | Confirm the required trajectory derivatives, time origin, filters, reference-model initialization and resets. Preserve the packed-state order or record a deliberate mapping. |
| Plant and regressors | Reconcile nominal mass, inertia, aerodynamic terms and uncertainty parameterization; assess whether the method's matching assumptions still apply. Copying a controller does not change the simulated plant. |
| Actuator realization | Rebuild the mixer for the destination motor geometry/order, spin directions, thrust limits and calibration. A four-motor QUADM allocation is not an eight-motor X8 allocation. |

First verify the copied algorithm on the original platform under identical inputs and tuning. Then adapt the destination parameters and compare it against a destination baseline. A changed plant need not reproduce the original aircraft's trajectory. Keep tuning, numerical-method changes and repairs identifiable so that each observed difference has an explanation. Use [Contributing to the simulator](Contributing-to-the-Simulator#submit-evidence-of-improvement) for the comparison evidence and [How to Set Up a New UAV](How-to-Set-Up-A-New-UAV) if the destination plant is new.

<a id="adding-your-own-controller"></a>

# ➕ Adding Your Own Controller

The steps below register a copy of QUADM's geometric MRAC as `my_ctrl`. For another platform, start from a controller implemented for that platform. For a new airframe, define the controller's nominal mass and inertia and supply a gains file that its parameter reader accepts. In either case, check the state frame, the reference channels, and the outputs expected by the bridge. Match the number and order of motor commands, the thrust limits, and the calibration. For a controller that allocates collective thrust and moments to motors, also check the mixer against the rotor geometry and spin directions. [Controllers per platform](Supported-Platforms-and-Controllers#controllers-per-platform) · [Using the reference in a controller](Trajectory-Modules#using-the-reference-in-a-controller) · [Where to make a change](Simulator-Architecture-and-Execution-Flow#where-to-make-a-change).

**1. Copy `mrac-geometric` and rename it.**

```text
include/.../sim-quadm/controllers/my-ctrl/my-ctrl-quadm.hpp       <- from mrac-geometric/mrac-geometric-quadm.hpp
src/.../sim-quadm/controllers/my-ctrl/my-ctrl-quadm.cpp           <- from mrac-geometric/mrac-geometric-quadm.cpp
chrono-assets/parameters/quadm/MY_CTRL/gains_MY_CTRL.json         <- from MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json
```

In both C++ files, rename:

| From | To |
|---|---|
| namespace `_mrac_geometric_` | `_my_ctrl_` |
| class `mrac_geometric` | `my_ctrl` |
| include guard `MRAC_GEOMETRIC_QUADM_HPP_` | `MY_CTRL_QUADM_HPP_` |
| `#include "mrac-geometric-quadm.hpp"` | `#include "my-ctrl-quadm.hpp"` |
| gains path in `init()` | `.../quadm/MY_CTRL/gains_MY_CTRL.json` |
| `"MRAC_GEOMETRIC"` in `InitiateLogging()` | `"MY_CTRL"` |

Keep the copied control law and gains for the first run so you can verify the new registration independently.

> [!IMPORTANT]
> The gains folder must be the YAML key in UPPER CASE (`my_ctrl` → `MY_CTRL/gains_MY_CTRL.json`). That is where the GUI's Gains tab and the GA page look for it.

**2. Register it in `include/sim-uav/sim-platforms/sim-controllers.hpp`** (four places):

```cpp
#include "my-ctrl-quadm.hpp"                                   // a) include

struct quadm {
    // ...
    bool my_ctrl{};                                            // b) flag (name = YAML key)
} quadm;

{"quadm", "my_ctrl", quadm.my_ctrl},                           // c) entry in asVectorRef()

else if (active.first == "quadm" && active.second == "my_ctrl") {         // d) branch in createSelectedController()
    _message_::SIMULATOR_INFO("[SIMCTL]: ATTACHING MY CTRL CONTROLLER TO QUADM");
    return std::make_unique< ::_acsl_::_quadm_::_my_ctrl_::my_ctrl >(logger, trajectory);
}
```

**3. Add it to `CMakeLists.txt`**, next to the platform's other controllers:

```cmake
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/sim-uav/sim-platforms/sim-quadm/controllers/my-ctrl)
# ...and in the source list:
   ${CMAKE_CURRENT_SOURCE_DIR}/src/sim-uav/sim-platforms/sim-quadm/controllers/my-ctrl/my-ctrl-quadm.cpp
```

**4. Add the controller key to the active `config/sim-config.yaml` and any saved mission you plan to load.** Add `my_ctrl: false` under the existing QUADM controller group so the GUI can select it.

```yaml
controller:
  quadm:
    my_ctrl: false
```

**5. Verify the copied controller.** Use a QUADM mission with MIL and ordinary motor actuation. Run the original controller to establish a baseline if you need one, then verify the copy under the same mission settings.

1. Click **Simulator → Build**.
2. On **Settings → Simulator**, select `my_ctrl` (it now appears under the quadm controllers).
3. Click **Run** with `my_ctrl` selected. Check the selected controller in the console and confirm the `MY_CTRL` log and gains copy. Check that its motor channels and simulated-time coverage match the baseline. [Find the run and choose the log](Reading-and-Preserving-Simulation-Results#find-the-run-and-choose-the-log) · [Check that the run covers the intended interval](Reading-and-Preserving-Simulation-Results#check-that-the-run-covers-the-intended-interval).

**6. Implement the new control law.** Update the `compute_*` functions, controller state storage, `NSI` if it changes, gains, and diagnostic fields together. Rebuild and repeat the single-flight checks before running a batch.

You can edit its gains on the **Gains** tab. See [How to Use the Simulator](How-to-Use-the-Simulator).

> [!WARNING]
> Exactly one controller can be enabled, and it must belong to the selected platform. Otherwise the simulator reports an error at startup.

## Prepare a controller for flight-stack transfer

The following steps apply to any control system. Ordinary QUADM geometric MRAC (`mrac_geometric`) is the example because it already exists in both the simulator and flight stack at the pinned revisions. The receiving [flight-stack porting guide](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Porting-a-Controller-from-the-Chrono-Simulator) maps those existing files and explains target adapters. Keep method-specific equations and state dimensions on their control-system pages, and use each repository's own registration procedure.

1. **Pin and extract.** Record the donor commit, platform/key, header, source, complete gains file and license. Include the immediate helper dependencies or identify equivalent target implementations. Keep file hashes and a manifest. Extracting those files does not create a standalone application.
2. **Isolate the mathematical change.** Compare the donor with its native baseline, then compare that baseline with the receiving implementation. A diff between two simulator controllers is not a flight-stack patch. Preserve a record of inherited behavior and any separately deferred corrections.
3. **Capture a reproducible donor case.** Preserve mission, trajectory, initial condition, physical plant, nominal controller parameters, effective gains, step size, frame selection and actuation mode. Use ordinary motor actuation for a comparison with the flight-stack lockstep route; `Treat As Rigid Body` bypasses that actuator path. Follow [the run archive checklist](Reading-and-Preserving-Simulation-Results#preserve-a-run-that-someone-else-can-repeat).
4. **Specify the comparison boundary.** Supply matching state/reference samples and initialized controller memory when available, with fields for requested force/moment, allocated and limited thrust, and normalized command. Record the evaluation phase and precision. Standard controller logs alone may omit internal state or full replay precision; identify any required instrumentation instead of claiming exact replay.
5. **Hand off the receiving work.** State the proposed target class and peer key, required adapters, changed equations and pending checks. The target implementation must exist before selecting its key in a [SIL/HIL experiment](SIL-and-HIL-Simulations). A matching name or successful handshake does not establish donor/target numerical equivalence.

If the controller already exists in the target, first identify the behavior that actually needs transferring; a second selector is not required merely to compare existing implementations. Record extraction, adaptation, build and experiment evidence separately. Keep any inherited issue or deferred correction explicit in the accompanying review record.

## Technical details

[C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference) · [Assets reference](Assets-Reference) · [Simulation logs reference](Simulation-Logs-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.


[ga-columns-current]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/config/ga-config.yaml
[ga-metrics-current]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/metrics.py
[ga-session-current]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
