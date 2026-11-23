## 🎛️ How to Add a Controller

Controllers belong to a **platform**. Each platform keeps its own controllers in `controllers/`:

```text
include/sim-uav/sim-platforms/sim-<platform>/controllers/<controller>/<controller>-<platform>.hpp
src/sim-uav/sim-platforms/sim-<platform>/controllers/<controller>/<controller>-<platform>.cpp
chrono-assets/parameters/<platform>/<CONTROLLER>/gains_<CONTROLLER>.json
```

This page dissects a working controller, **MRAC Geometric on the medium quadcopter** (`quadm`, controller key `mrac_geometric`), and then shows how to add your own. Every platform has an `mrac-geometric` controller with the same structure, so this applies to all of them.

> [!NOTE]
> **Coordinate convention: NED.** Everything in the simulator uses *North-East-Down* axes: `x` points forward (north), `y` points right (east), and `z` points **down**. A UAV 1 m above the ground is at `z = -1`, and thrust acts along the body's `-z` axis.

> [!TIP]
> Read [How to Set Up a New UAV](How-to-Set-Up-A-New-UAV) first if C++ syntax like `_acsl_::_quadm_::` or `chrono::ChVector3d` is new to you. It has a short primer.

---

## How a controller is called

On every simulator step, `sim-bridge` makes the same three calls on the selected controller:

```text
          ┌──────────────── every step ───────────────┐
 startup  │                                           │
 init()   │ update(t, position, velocity, attitude…)  │  ← sim-bridge gives you the UAV state
          │ run(dt)                                   │  ← you compute the control law
          │ get_t1() … get_t8()                       │  ← sim-bridge reads your motor commands (0–1)
          └───────────────────────────────────────────┘
```

All controllers inherit from `controller_base` (`include/sim-utilities/sim-control-base.hpp`). It stores the trajectory (`m_traj`), the logger, and `control_input`, the eight normalized motor commands that `get_t1()`…`get_t8()` return. The simulator turns those commands into thrust using the motor polynomials of the platform.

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
> If you keep this `{scaling_coef, matrix}` layout and the folder naming below, the GUI's **Gains** tab can edit your gains and the **Genetic Algorithm** page can tune them without any extra work.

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

**The final step is the one that matters to the simulator.** It fills `control_input`:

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
> - **`rk4.do_step(...)`** in `run()` advances everything by one time step with a 4th-order Runge-Kutta method.
>
> If `NSI` or the order is wrong, values end up in the wrong variables. That is the most common bug when writing a new controller. If your controller has nothing to integrate (for example a plain PD controller), you can skip all of this.

Anything with a time derivative goes through one RK4 integrator: integral errors, reference models, adaptive gains and filters. `model()` packs the derivatives into `dy`, and `assign_from_rk4()` unpacks the integrated values from `y`. Both must list the members **in the same order**, and `NSI` must equal the total number of scalars.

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

Logs are written under `sim-log/`. The **Genetic Algorithm** page reads them, so to be GA-tunable your log needs the columns named in `config/ga-config.yaml`:

- `Controller Time [s]`
- `Error in x [m]`, `Error in y [m]`, `Error in z [m]`
- `Error in vx [m/s]`, `Error in vy [m/s]`, `Error in vz [m/s]`
- `Normalized Thrust 1 [-]` … `Normalized Thrust N [-]`

---

# ➕ Adding Your Own Controller

Example: a controller `my_ctrl` on `quadm`. For another platform, swap in `qrbp`, `tailsitter`, `x8`, or your own.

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

Build and run it once unchanged. Then replace the algorithm (the `compute_*` functions, the structs, `NSI` and the gains) with your own.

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

**4. Add it to `config/sim-config.yaml`:**

```yaml
controller:
  quadm:
    my_ctrl: false
```

**5. Build and fly.** In the GUI:

1. Click **Simulator → Build**.
2. On **Settings → Simulator**, select `my_ctrl` (it now appears under the quadm controllers).
3. Click **Run**.

You can edit its gains on the **Gains** tab. See [How to Use the Simulator](How-to-Use-the-Simulator).

> [!WARNING]
> Exactly one controller can be enabled, and it must belong to the selected platform. Otherwise the simulator reports an error at startup.
