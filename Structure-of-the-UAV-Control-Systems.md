# Structure of the UAV Control Systems

For all four airframes and their registered controller selections, see the table of [outer and inner loops by UAV](UAV-Control-System-Architecture#outer-and-inner-loops-by-uav).

**User architecture guide:** [UAV Control System Architecture](UAV-Control-System-Architecture), [MRAC outer loop](MRAC-Outer-Loop), [MRAC inner loop](MRAC-Inner-Loop), and [NMPC architecture](NMPC-Control-Architecture). This companion page provides the detailed implementation and source map.

A simulation combines a physical UAV model, a reference trajectory, a controller, and an actuator model. This page explains how those components form a feedback loop, then uses geometric model reference adaptive control (MRAC) on the medium quadcopter (`quadm`) to illustrate one controller architecture. [Follow the same signal path in another implementation](#trace-another-platform-and-controller) to see where the design differs.

**Reading paths.** For an introduction, read Sections 1–2, the opening diagram of Section 3, and the controller-family overview in Section 4. For a detailed treatment, continue through Sections 3.1–3.5, the predictive and hybrid architectures, actuation, execution order, and source map. To select a controller, see [Supported Platforms and Controllers](Supported-Platforms-and-Controllers). To implement one, see [How to Add a Controller](How-to-Add-a-Controller).

## 1. The complete feedback loop

In model-in-the-loop (MIL) operation, the selected C++ controller executes inside the simulator. The bridge supplies the simulated vehicle state to that controller, which accesses the selected trajectory module and produces motor commands.

```mermaid
flowchart TD
    REF["Reference trajectory"] -->|"Reference signals"| CTRL["Selected controller"]
    CTRL -->|"Normalized motor commands"| ACT["Actuator model"]
    ACT -->|"Forces and torques"| PLANT["UAV and environment in Chrono"]
    PLANT -->|"Simulated state"| STATE["State extraction and frame conversion"]
    STATE -->|"Position, velocity, attitude, body rates"| CTRL
```

This diagram shows the ordinary per-motor interface. The controller may contain several feedback loops, reference models, filters, adaptive laws, or optimizers. Its internal structure depends on the selected controller.

| Component | Responsibility | Principal location |
|---|---|---|
| Reference trajectory | Supplies the requested motion as a function of simulation time. | `sim-trajectory` and `chrono-assets/trajectories/` |
| Controller | Computes commands using the reference, vehicle state, parameters, and its own internal state. | The selected platform's `controllers/` directory |
| Actuator model | Converts each normalized motor command into physical thrust, reaction torque, and rotor motion. | `sim-uav.tpp` and platform motor parameters |
| Physical plant | Represents the chassis, rotors, joints, payloads, contact, and enabled aerodynamic loads. | Platform builders and Project Chrono |
| Bridge | Selects components, extracts state, routes commands, and coordinates execution. | `sim-bridge.cpp` |

The ordinary feedback interface obtains state directly from the simulated bodies. A sensor model or observer is a separate component whose role must be established for the selected implementation.

In software-in-the-loop (SIL) and hardware-in-the-loop (HIL) operation, the external flight stack computes the motor commands. The simulator continues to provide the physical plant and actuator model. Section 8 explains this execution boundary.

Implementation: [bridge][bridge], [controller interface][control-base], and [UAV implementation][uav].

### Three different models

The word *model* has several meanings in a control-system simulation.

| Model | Purpose |
|---|---|
| **Physical plant model** | Determines how the simulated UAV moves under applied loads. |
| **MRAC reference model** | Defines an internal target response that the adaptive controller seeks to reproduce. |
| **NMPC prediction model** | Predicts future motion under candidate controls so that the optimizer can choose an input sequence. |

The physical model contains the masses, inertias, motor characteristics, aerodynamic surfaces, and payload construction used by Chrono. The controller uses its own nominal parameters, such as an assumed mass, inertia, or control-effectiveness model. Those parameters can deliberately differ from the simulated plant in an uncertainty study.

Editing a controller's nominal mass does not change the mass of the simulated chassis. Likewise, editing the platform's physical inertia does not automatically update the inertia assumed by its controllers.

## 2. Signals, frames, and reference models

The following notation is used throughout this page.

| Symbol | Meaning | Units or representation |
|---|---|---|
| $p_u,v_u,a_u$ | User-requested position, velocity, and acceleration | m, m/s, m/s²; inertial NED coordinates |
| $\psi_u$ | User-requested yaw | rad |
| $p,v$ | Position and linear velocity supplied to the controller | m, m/s; NED coordinates |
| $R$ | Rotation from the controller's body frame to inertial NED coordinates | $R\in\mathrm{SO}(3)$ |
| $\omega$ | Vehicle angular velocity expressed in the body frame | rad/s |
| $p_m,v_m$ | Translational MRAC reference-model states | m, m/s |
| $\omega_m$ | Angular-velocity reference-model state | rad/s |
| $\mu$ | Requested translational control force | N; inertial coordinates |
| $u_1,\tau$ | Collective thrust magnitude and body moment vector | N, N·m |
| $T_i,c_i$ | Individual motor thrust request and normalized command | N, dimensionless |

NED means north–east–down: the third inertial axis points downward. In the ordinary multirotor body convention, positive collective thrust acts along the negative body $z$ axis. Quaternion inputs are scalar-first, $(q_0,q_1,q_2,q_3)$; Euler angles are supplied in radians. Body angular velocity and the time derivatives of Euler angles are different quantities.

The bridge can instead supply attitude and angular velocity in the biplane frame through `mode.enable_biplane_frame_data`. Position and linear velocity remain in NED. The controller's equations and nominal parameters must use the same body-frame convention as those inputs.

**Reference points also matter.** The state interface reports chassis position at its auxiliary reference point and linear velocity at its center of mass. Keep those points explicit when deriving models or interpreting logs. See [Position and velocity refer to physical points](Coordinate-Frames-Units-and-Timing#position-and-velocity-refer-to-physical-points) and the [state extraction implementation][state-extraction].

### The user trajectory and the MRAC reference trajectory

For geometric MRAC, define the translational state and reference-model state as

$$
x=\begin{bmatrix}p\\v\end{bmatrix},
\qquad
x_m=\begin{bmatrix}p_m\\v_m\end{bmatrix}.
$$

The plant-to-model errors are

$$
e_p=p-p_m,\qquad e_v=v-v_m.
$$

The reference model itself is driven toward the user trajectory. Consequently,

$$
p-p_u=(p-p_m)+(p_m-p_u).
$$

The two terms on the right answer different questions: how closely the vehicle follows the reference model, and how closely that reference model follows the requested trajectory.

```mermaid
flowchart TD
    USER["User trajectory"] -->|"Command construction"| MODEL["Reference model"]
    MODEL -->|"Target state"| ERROR["Plant-to-model error"]
    VEH["Vehicle state"] -->|"Actual state"| ERROR
    ERROR --> LAW["Feedback and adaptive laws"]
    LAW -->|"Control through actuators and plant"| VEH
    MODEL -->|"Reference feedforward"| LAW
    VEH -->|"Regressor inputs"| LAW
```

A reference model has its own dynamics and initial conditions. Its response need not coincide with the user trajectory during a transient. In predictive control, future reference samples instead enter an optimization horizon; that prediction plays a different role from an MRAC reference model.

The trajectory interface exposes translational and orientation-related signals. Each controller consumes a particular subset. For example, QUADM geometric MRAC reads position, velocity, acceleration, yaw, and yaw rate, then constructs a desired attitude from the requested force. When selecting a reference for another controller, check which channels that implementation reads and which channels the trajectory module supplies. See [Trajectory Modules](Trajectory-Modules) and the [geometric MRAC state update][geom-update].

## 3. Worked architecture: geometric MRAC on the medium quadcopter

Select platform `quadm` and controller `mrac_geometric` to identify this implementation. Its architecture has an outer translational loop and an inner rotational loop.

```mermaid
flowchart TD
    USER["User trajectory"] -->|"Position, velocity and acceleration"| OUTER["Translational reference model and MRAC"]
    USER -->|"Yaw and yaw rate"| GEOM["Thrust and desired-attitude construction"]
    OUTER -->|"Requested force"| GEOM
    GEOM -->|"Desired attitude and rate"| INNER["Rotational reference model and MRAC"]
    GEOM -->|"Collective thrust"| ALLOC["Motor allocation and conversion"]
    INNER -->|"Body moments"| ALLOC
    ALLOC --> PLANT["Actuators and physical UAV"]
    PLANT -->|"Position, velocity and attitude"| OUTER
    PLANT -->|"Attitude and body rate"| GEOM
    PLANT -->|"Attitude and body rate"| INNER
```

The two loops share the physical vehicle: changing attitude changes the direction of thrust and therefore changes translational acceleration.

### 3.1 Translational reference model

Let $m_0$ denote the controller's nominal vehicle mass. The implementation forms a command

$$
r_c=m_0\left(
-K_{i,m}\int (p_m-p_u)\,dt
+K_{p,m}p_u+K_{d,m}v_u+a_u
\right)
$$

and advances the reference model

$$
\dot x_m=
\begin{bmatrix}
0&I\\
-K_{p,m}&-K_{d,m}
\end{bmatrix}x_m+
\begin{bmatrix}
0\\
I/m_0
\end{bmatrix}r_c.
$$

Thus the user trajectory drives a dynamical target. The matrices defining this target belong to the controller parameters, while $x_m$ and the error integral are evolving controller states.

Implementation: [reference-model initialization][geom-model] and [translational control][geom-translation].

### 3.2 Baseline and adaptive translational control

At the architectural level, the requested force is

$$
\mu=\mu_{\mathrm{base}}+\mu_{\mathrm{ad}}.
$$

For this implementation, the baseline contribution is

$$
\mu_{\mathrm{base}}
=
m_0\left(
-K_p e_p-K_d e_v-K_i\int e_p\,dt+\dot v_m
\right)
-m_0g e_3,
\qquad
e_3=\begin{bmatrix}0\\0\\1\end{bmatrix}.
$$

The final term compensates gravity in NED coordinates. The adaptive contribution uses coefficients updated from the plant-to-reference-model tracking error. It is evaluated using the current controller state at each update.

The adaptive-law calculation includes dead-zone modulation, an error-dependent modification, and projection. These operators act on parameter-update laws: they determine how adaptation responds to small errors and how parameter updates are constrained. Their configuration is part of the controller design. See the [translational implementation][geom-translation] and shared [adaptive-law][adaptive], [dead-zone][deadzone], and [projection][projection] utilities.

### 3.3 Turning a force request into thrust and attitude

A multirotor changes the direction of its thrust by changing its attitude. For a nonzero requested force, this controller computes

$$
u_1=\lVert\mu\rVert_2,\qquad
b_{3d}=-\frac{\mu}{\lVert\mu\rVert_2}.
$$

The desired third body axis therefore points opposite the requested force. The yaw command provides a heading direction,

$$
h_\psi=
\begin{bmatrix}
\cos\psi_u\\
\sin\psi_u\\
0
\end{bmatrix}.
$$

Where the cross product is nonzero, the remaining axes are constructed as

$$
b_{2d}=\frac{b_{3d}\times h_\psi}
{\lVert b_{3d}\times h_\psi\rVert_2},
\qquad
b_{1d}=b_{2d}\times b_{3d},
\qquad
R_d=\begin{bmatrix}b_{1d}&b_{2d}&b_{3d}\end{bmatrix}.
$$

This construction gives $-u_1R_de_3=\mu$. The attitude loop then seeks to orient the actual vehicle so its thrust realizes that requested direction.

The controller uses dynamic filters in constructing force derivatives and rotational feedforward signals. The desired angular velocity expressed in the desired frame is obtained from $R_d^\top\dot R_d$ and transformed into the current body frame before comparison with body angular velocity.

Implementation: [force filtering and attitude construction][geom-attitude].

### 3.4 Rotational reference model and adaptive moments

The rotational loop contains both geometric attitude feedback and an angular-velocity reference model. Three quantities have distinct roles:

- The geometric attitude error compares $R$ and $R_d$.
- The rate-tracking error $\omega-\omega_m$ compares the vehicle with the angular-velocity reference model.
- The model-following error $\omega_m-\omega_d$ compares that model with the desired rate expressed in the current body frame.

The resulting body moment has the structure

$$
\tau=\tau_{\mathrm{base}}+\tau_{\mathrm{ad}}.
$$

The baseline uses attitude and rate feedback, nominal inertia, and feedforward terms. The adaptive moment depends on evolving adaptive coefficients and a regressor. Its update uses the rotational tracking error, together with the configured adaptation modifiers.

This creates a chain of targets: the translational loop requests a force; the force and yaw determine an attitude; attitude kinematics determine rate commands; and the rotational loop produces moments to follow them.

Implementation: [rotational control][geom-rotation].

### 3.5 What evolves inside the controller?

Chrono advances the physical UAV. The controller separately advances its reference models, integral states, adaptive coefficients, and dynamic filters.

| Category | Examples | Code organization |
|---|---|---|
| Parameters and fixed matrices | Loaded feedback and adaptation gains, modifier settings, and reference-model matrices assembled during initialization | `controller_internal_parameters` (`cip`) |
| Integrated states | Reference-model states, error integrals, adaptive matrices, filter states | `controller_integrated_state_members` (`csm`) |
| Values computed during an update | Tracking errors, desired attitude, requested force, moments, motor thrust requests | `controller_internal_members` (`cim`) |

The inherited `control_input` vector stores the normalized motor commands returned through the controller interface.

The integration-storage length `NSI` counts auxiliary controller scalars. It is separate from the physical plant's state dimension and from an NMPC horizon length. See the [controller header][geom-header] and the implementation tutorial, [How to Add a Controller](How-to-Add-a-Controller).

## 4. How the controller families differ

The shared controller interface allows different internal architectures. A common controller key identifies a family. Each implementation can have its own nominal plant, aerodynamic terms, motor allocation, gains, and log fields.

| Controller key or family | Structural distinction |
|---|---|
| `pid_omega`, `mrac_omega` | Use Euler-attitude and body-rate feedback. The MRAC form adds translational and angular-velocity reference models and adaptive corrections. |
| `pid_quaternion` | Uses quaternion-based attitude feedback in the rotational loop. |
| `pid_geometric`, `mrac_geometric` | Use rotation-matrix geometry for attitude feedback. The geometric MRAC example above also contains translational and angular-velocity reference models. |
| `mrac_observer` | QRBP's measured-state MRAC controller additionally computes adaptive-observer and differentiator channels. Those estimates run alongside the feedback law; they do not replace the measured state used by that law. |
| `mrac_long_lat` | Organizes QRBP control into longitudinal and lateral channels, with pitch/thrust generation and lateral commands treated in their respective channels. |
| `mrac_geometric_na_ebci` | Adds a configurable, non-adaptive **error-bounding control input (EBCI)** to both geometric-MRAC loops. “Non-adaptive” describes the additional EBCI term. |
| `backstepping_geometric` | QUADM translational MRAC with geometric adaptive backstepping on attitude. The rotational law supports a fixed-ellipsoid constraint on the virtual-rate tracking error. See [Adaptive backstepping on the QUADM](QUADM-Adaptive-Backstepping-Architecture). |
| `nmpc` | Predicts coupled vehicle motion and optimizes a sequence of individual motor thrusts. See Section 5. |
| `nmpc_hybrid` | Combines separate translational and rotational NMPC baselines with MRAC augmentation and a translational reference-model reset mechanism. See Section 6. |
| Tailsitter `mrac_hybrid` | Uses geometric MRAC with a hybrid reset mechanism in its translational reference model. See Section 6. |

Use [Supported Platforms and Controllers](Supported-Platforms-and-Controllers) for the platform–controller selection matrix. The [controller registry][registry] identifies the executable selections. Detailed examples include [QRBP observer channels][observer], [longitudinal/lateral control][longlat], and [the EBCI variant][ebci].

## 5. Full-vehicle NMPC

QUADM's `nmpc` controller predicts position, velocity, attitude, and angular velocity together. Its decision variables are the individual motor thrusts over a finite horizon.

```mermaid
flowchart TD
    REF["Future trajectory samples"] --> OPT["Finite-horizon optimization"]
    MODEL["Nominal vehicle prediction model"] --> OPT
    PLANT["Actuator model and physical UAV"] -->|"Current state as initial condition"| OPT
    OPT -->|"First motor-thrust vector"| ACT["Thrust limits and command conversion"]
    ACT -->|"Normalized motor commands"| PLANT
    OPT -->|"Shifted input sequence"| WARM["Warm start"]
    WARM --> OPT
```

At each controller update, it:

1. Receives the current vehicle state and evaluates the reference.
2. Builds future reference samples on the prediction time grid.
3. Solves a finite-horizon tracking problem.
4. Takes the first planned vector of motor thrusts, limits it, and converts it into normalized commands.
5. Shifts the planned sequence to warm-start the next optimization.

This is receding-horizon control: the prediction is recomputed from the latest state. The implementation also uses a position-error integral to construct a bounded acceleration-disturbance estimate for its prediction model.

Two time intervals are especially important. The physics step determines when new simulated state is available and the controller is called. The prediction interval determines the spacing of states inside the optimization. In this full-vehicle NMPC implementation, a larger prediction interval does not by itself reduce the frequency of optimizer calls.

The full-vehicle architecture selects individual thrusts directly. The cascaded geometric-MRAC architecture first constructs a collective thrust and body-moment request, then allocates that request to motors.

Implementation: [NMPC source][nmpc] and [NMPC header][nmpc-header].

## 6. Predictive/adaptive combinations and hybrid reference models

### 6.1 QUADM NMPC with MRAC augmentation

Theory: [Nonlinear MPC and MRAC augmentation](Nonlinear-Model-Predictive-Control) and [Formulation 2](Hybrid-MRAC-Formulation-2).

The `nmpc_hybrid` controller contains **two predictive baselines**: a translational NMPC outer loop and an attitude NMPC inner loop. Both are augmented by adaptive control.

```mermaid
flowchart TD
    REF["User trajectory"] -->|"Position, velocity and acceleration preview"| OUT["Outer NMPC baseline"]
    REF -->|"Yaw and yaw rate"| GEO["Force filtering and attitude construction"]
    OUT -->|"Baseline force and model-driving command"| AMRAC["Translational reference model and MRAC"]
    AMRAC -->|"Combined force"| GEO
    OUT -->|"Accepted force plan"| GEO
    GEO -->|"Attitude and rate preview"| INNER["Inner NMPC baseline"]
    INNER -->|"Baseline moment"| RMRAC["Angular-velocity reference model and MRAC"]
    GEO -->|"Attitude and rate commands"| RMRAC
    AMRAC -->|"Norm of combined force: collective thrust"| ACT["Motor allocation and physical UAV"]
    RMRAC -->|"Combined moment"| ACT
    ACT -->|"Position and velocity"| OUT
    ACT -->|"Position and velocity"| AMRAC
    ACT -->|"Attitude and rate"| INNER
    ACT -->|"Attitude and rate"| RMRAC
```

The outer loop forms

$$
\mu=\mu_{\mathrm{NMPC}}+\mu_{\mathrm{ad}},
$$

while the inner loop forms

$$
\tau=\tau_{\mathrm{NMPC}}+\tau_{\mathrm{ad}}.
$$

The predictive baselines also enter the regressors used by the adaptive augmentation. The outer predictive solution helps drive the translational reference model. The inner preview propagates the command filters using the accepted outer force plan plus the current adaptive force held constant. Collective thrust is the norm of the combined, unfiltered force; the desired attitude uses the filtered force direction together with the yaw command.

The two optimizers have separate solve schedules. Their baseline outputs are held between scheduled solves, while the adaptive channels are updated at controller ticks. In this implementation, `dt_outer` sets both the outer solve period and its prediction interval; `dt_inner` serves both roles for the inner optimizer. The simulator's physics step determines the intervening controller updates.

This implementation also monitors the translational plant-to-model position-error norm and can reset the translational reference-model state after a threshold and dwell condition. The adaptive gains are retained through that reset. A reference-model reset is an event in the adaptive architecture; it is distinct from the periodic schedule used to call either optimizer.

Implementation: [combined predictive/adaptive controller][nmpc-hybrid] and [its parameter and state definitions][nmpc-hybrid-header].

### 6.2 Tailsitter hybrid MRAC

Theory: [Formulation 1](Hybrid-MRAC-Formulation-1). The [comparison of the two formulations](Hybrid-MRAC) explains the difference from Formulation 2.

Tailsitter `mrac_hybrid` retains geometric-MRAC translational and rotational control and introduces discrete resets into the translational reference model. Its structure is continuous evolution of controller states punctuated by reference-model jumps.

Its reset rule uses accumulated positive changes of a quadratic tracking-error measure, an integrated error measure, and a series-based reset construction. This differs from the position-error threshold and dwell condition used by QUADM `nmpc_hybrid`. After integrating the controller states, the reset modifies the translational reference state, changing the subsequent plant-to-model tracking error; the actual simulated vehicle state continues to evolve under Chrono.

Tailsitter hybrid MRAC therefore has no NMPC optimizer. QUADM `nmpc_hybrid` includes both scheduled predictive baselines and a reference-model reset mechanism. The name “hybrid” should be interpreted with the selected controller's architecture.

Implementation: [tailsitter hybrid controller][tails-hybrid] and [shared hybrid-update utilities][adaptive].

## 7. From a control request to physical forces

### Allocation, saturation, and calibration

For the geometric-MRAC example, collect the virtual control request as

$$
u=
\begin{bmatrix}
u_1&\tau_x&\tau_y&\tau_z
\end{bmatrix}^{\mathsf T}.
$$

The platform mixer produces individual thrust requests:

$$
T_{\mathrm{requested}}=M_{\mathrm{mix}}u.
$$

The controller then limits each thrust in newtons and converts it into a normalized motor command:

$$
T_{\mathrm{sat},i}
=
\min\!\left(T_{\max},
\max\!\left(T_{\min},T_{\mathrm{requested},i}\right)\right),
\qquad
c_i=P_{\mathrm{N}\rightarrow\mathrm{cmd}}(T_{\mathrm{sat},i}).
$$

On the physical-plant side, `SetThrustSetPoint()` evaluates a platform-specific calibration,

$$
T_{\mathrm{applied},i}
=
P_{\mathrm{cmd}\rightarrow\mathrm{N}}(c_i),
$$

then applies the associated thrust and reaction torque and sets rotor motion.

These are distinct quantities: the requested thrust, the limited thrust, the normalized command, and the physical load produced by the plant model. The controller and plant use separately configured mappings. A normalized command is dimensionless; it is not a force in newtons or necessarily a linear percentage of thrust.

Motor numbering, rotor geometry, and spin directions connect the mixer to the physical vehicle. When enabling a simulator-side motor disturbance in ordinary MIL, the bridge modifies the selected normalized command before the plant evaluates its calibration.

Implementation: [geometric-MRAC motor allocation][geom-allocation], [controller platform parameters][quadm-params], [bridge actuation][bridge-actuation], and [motor conversion][motor-conversion].

### Direct thrust and moments

The controller interface also provides a four-component output for collective thrust and body moments applied at the chassis center of mass. The `debug.treat_as_rigid_body` option selects that interface in MIL.

This route bypasses per-motor dispatch and calibration. It requires a controller that explicitly supplies the four-component output. In the linked source revision, that output is populated by QUADM `nmpc`, QUADM `nmpc_hybrid`, and QRBP `mrac_long_lat`. QUADM `backstepping_geometric` also supplies the four-component output in revision `d8c90e6`. Its two supplied missions use ordinary motor allocation. [Moment and allocation paths](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L595-L617). Use the ordinary motor interface for the geometric-MRAC example developed on this page.

The external SIL/HIL interface exchanges per-motor commands. Its startup configuration requires direct center-of-mass actuation to be disabled.

## 8. Execution order and where control runs

### MIL: one feedback update

The bridge advances physics, passes the new state to `update(...)`, calls `run(h)` with the physics step $h$, and dispatches the new command for the following integration interval. The controller's internal work and diagnostic fields depend on the selected implementation. Follow [How a simulation step runs](Simulator-Architecture-and-Execution-Flow#how-a-simulation-step-runs) for bridge dispatch and [Follow one simulation step](Coordinate-Frames-Units-and-Timing#follow-one-simulation-step) to interpret controller and physics timestamps.

For QUADM geometric MRAC specifically, `run()` computes translational control, force filtering, desired attitude, rotational control, and motor commands; it then advances its auxiliary states and writes its controller log. See the [controller update sequence][geom-run] and [bridge physics step][bridge-step].

### SIL/HIL: an external command source

The external flight stack computes the motor commands from the simulator's state and reference. Analyze the executed controller using the flight stack's parameters and logs alongside the simulator's physical and network records. The simulator's local gain copy belongs to the controller object it constructs at startup. See [SIL and HIL Simulations](SIL-and-HIL-Simulations) for the lockstep exchange and [What changes across execution modes?](Simulator-Architecture-and-Execution-Flow#what-changes-across-execution-modes) for the bridge's dispatch paths. [External dispatch][bridge-external] · [Lockstep client][lockstep].

### The clocks to distinguish

For reference models, filters, integrals, and adaptive states, check how the controller integrates its internal states during `run(h)`. For predictive controllers, check when each optimizer runs and how far it looks ahead. [Simulation time, reference grids, and elapsed time](Coordinate-Frames-Units-and-Timing#simulation-time-reference-grids-and-elapsed-time) describes these clocks alongside the physics step, rendering, and wall time.

## 9. Connecting the diagrams to code and results

### Source map

Paths below are relative to the repository root. Source links identify the implementation revision used for this explanation.

| Diagram element or question | Code or asset |
|---|---|
| Which controller is instantiated? | [Controller registry and factory][registry] |
| What input and output does every local controller expose? | [include/sim-utilities/sim-control-base.hpp][control-base] |
| Who supplies state and dispatches commands? | [src/sim-bridge/sim-bridge.cpp][bridge] |
| What signals can a trajectory expose? | [include/sim-trajectory/sim-trajectory.hpp][trajectory] |
| What is the physical QUADM model? | [Platform construction][quadm-plant] and [shared UAV implementation][uav] |
| What nominal QUADM parameters does control use? | [quadm-parameter-file.hpp][quadm-params] |
| What are the geometric-MRAC controller's states and computations? | [Header][geom-header] and [implementation][geom-source] |
| Where are its editable gains? | [chrono-assets/parameters/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json][geom-gains] |

Within the geometric-MRAC implementation:

| Function | Architectural role |
|---|---|
| `read_params()` and `init()` | Load parameters and initialize controller models and storage |
| `update()` | Receive vehicle state, evaluate the reference, and unpack auxiliary states |
| `compute_translational_control_in_I()` | Compute the translational reference-model dynamics and baseline/adaptive force |
| `compute_translational_control_rate()` | Compute force-filter dynamics |
| `compute_u1_R_d()` | Construct collective thrust, desired attitude, and rotational feedforward quantities |
| `compute_rotational_control()` | Compute geometric feedback, the rate reference model, and adaptive moments |
| `compute_normalized_thrusts()` | Allocate virtual control, limit motor thrusts, and convert them into commands |
| `model()` and `assign_from_rk4()` | Pack auxiliary-state derivatives and unpack stored controller states |
| `run()` | Coordinate the controller update |
| `ConfigureHeaders()` and `LogData()` | Define and write controller diagnostics |

### Trace another platform and controller

1. **Find the implementation.** Pick a registered pair in [Supported Platforms and Controllers](Supported-Platforms-and-Controllers#controllers-per-platform) and follow its factory branch to the controller class. Read `update()` and any reference queries in `run()` to identify the state and trajectory channels it uses. Check [the body's angular convention](Coordinate-Frames-Units-and-Timing#ordinary-and-biplane-angular-coordinates) before interpreting attitude or rate signals.
2. **Trace the feedback and actuation.** Identify the controller's error target, any internal states or prediction, and its outputs. Follow those outputs to the plant and compare the controller's nominal parameters with the physical model. For example, X8 geometric MRAC shares the reference-model structure of the QUADM example and uses an eight-row mixer for its coaxial rotor pairs. Tailsitter hybrid MRAC adds translational reference-model resets to geometric MRAC. [X8 mixer][x8-mixer] · [Tailsitter hybrid MRAC](#62-tailsitter-hybrid-mrac).
3. **Read the diagnostics.** Match `ConfigureHeaders()` to `LogData()` and trace the values back to the error and actuation calculations. Use [Adapt the comparison to another setup](Reading-and-Preserving-Simulation-Results#adapt-the-comparison-to-another-setup) when changing the inputs to the results example.

### What to inspect in a run

To compare controllers, measure how each follows the user trajectory. If a controller has an internal reference model, examine its plant-to-model error to understand how the internal loop is working. The Results guide shows how to [compute a common tracking error](Reading-and-Preserving-Simulation-Results#build-the-same-tracking-error) and [compare motor requests and limits](Reading-and-Preserving-Simulation-Results#compare-motor-commands-and-thrust-limits). If you are tuning gains, check [what the tuner scores](Controller-Parameters-and-Gain-Tuning#understand-what-the-tuner-scores) to see which error those scores represent.

## Further reading

- [How to Use the Simulator](How-to-Use-the-Simulator)
- [Supported Platforms and Controllers](Supported-Platforms-and-Controllers)
- [Trajectory Modules](Trajectory-Modules)
- [How to Add a Controller](How-to-Add-a-Controller)
- [How to Set Up A New UAV](How-to-Set-Up-A-New-UAV)
- [SIL and HIL Simulations](SIL-and-HIL-Simulations)
- Control-theory background: [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation), including [classical and robust MRAC](Classical-and-Robust-MRAC), [two-layer MRAC](Two-Layer-MRAC), [constrained MRAC](Constrained-MRAC), [hybrid MRAC Formulations 1 and 2](Hybrid-MRAC), and [NMPC](Nonlinear-Model-Predictive-Control). These modules provide mathematical background and explicit book references; the controller registry identifies the available implementations.

*Implementation reference: [source revision 1d7f4ce50a54](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56).*

## Technical details

[C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[bridge]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp
[control-base]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/sim-control-base.hpp
[uav]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp
[state-extraction]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1389-L1499
[geom-update]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L187-L239
[geom-model]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L144-L183
[geom-translation]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L298-L404
[geom-attitude]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L407-L505
[geom-rotation]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L508-L626
[geom-allocation]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L629-L648
[geom-run]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L651-L683
[geom-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.hpp
[geom-source]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp
[geom-gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json
[x8-mixer]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-x8/controllers/x8-parameter-file.hpp#L204-L249
[adaptive]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/adaptive-laws.hpp
[deadzone]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/deadzone-operator.hpp
[projection]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/projection-operator.hpp
[registry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp
[observer]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-observer/mrac-observer-qrbp.cpp
[longlat]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-long-lat/mrac-long-lat-qrbp.cpp
[ebci]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric-na-ebci/mrac-geometric-na-ebci-quadm.cpp
[nmpc]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp
[nmpc-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.hpp
[nmpc-hybrid]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp
[nmpc-hybrid-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.hpp
[tails-hybrid]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-hybrid/mrac-hybrid-tailsitter.cpp
[quadm-params]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/controllers/quadm-parameter-file.hpp
[bridge-actuation]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L721-L842
[motor-conversion]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1643-L1662
[bridge-step]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L924-L1021
[bridge-external]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L860-L904
[lockstep]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp
[trajectory]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectory.hpp
[quadm-plant]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/sim-quadm.cpp
