# Coordinate Frames, Units, and Timing

The simulator advances the vehicle in Chrono's world coordinates, supplies the controller with navigation and body coordinates, and applies the resulting motor commands to the physical model. When following a signal through that loop, keep track of **the frame it is expressed in, the point it describes, and the time it belongs to**.

The worked step below uses the shipped **Default** mission on the medium quadcopter (`quadm`) with the full-vehicle `nmpc` controller in model-in-the-loop (MIL) mode. Use [Check the conventions for your setup](#check-the-conventions-for-your-setup) to identify the corresponding settings and signals in a different run. For the controller and actuator blocks, see [The complete feedback loop](Structure-of-the-UAV-Control-Systems#1-the-complete-feedback-loop). [Default mission][default].

## Follow one simulation step

The Default mission advances physics in steps of 5 ms. Suppose the simulator has reached `t = 5 ms` and has applied the motor commands computed from the state at that time.

```mermaid
sequenceDiagram
    participant P as Chrono and actuators
    participant B as Simulation bridge
    participant C as Local controller
    B->>P: Advance physics from 5 to 10 ms
    P-->>B: Vehicle state at 10 ms
    B->>C: State at 10 ms and 5 ms step
    C->>C: Evaluate reference and compute command
    C-->>B: Motor command for next step
    B->>P: Set actuator inputs at 10 ms
    B->>B: Write physics output at 10 ms if enabled
    B->>P: Advance physics from 10 to 15 ms
```

At 10 ms the controller receives NED position and velocity, attitude, and local angular velocity. It evaluates its reference at the current simulation time and computes a new command. For NMPC, that computation also uses future reference samples. The command computed at **10 ms** first affects the step **from 10 to 15 ms**. The state at 10 ms has already been integrated using the preceding inputs.

With simulation time initialized to zero, the first ordinary controller update follows the first physics step. A controller row and a physics row with the same timestamp describe the same simulation boundary. The local controller writes its diagnostics within `run()`. The bridge dispatches the command and then reads the state for enabled physics logging. [Physics and control update][bridge-step] · [Physics log writer][physics-write] · [NMPC control calculation][nmpc-run].

## Coordinate frames

| Frame | Axes or orientation | Where it appears |
|---|---|---|
| **Chrono world** $W$ | In this simulator `+X` is north, `+Y` is up, and `+Z` is east | Physics engine, scene construction, and world quantities in platform code |
| **Navigation** $N$ | North, east, down (NED) | Trajectory positions, reported positions and linear velocities, and the controller's inertial coordinates |
| **Ordinary body** $B$ | Chassis axes. The ordinary multirotor convention uses forward, right, down | Vehicle attitude and body rates, controller moments, and rotor geometry |
| **Biplane body** $B_{\mathrm{bp}}$ | Alternative chassis-attached axes, with a quarter turn about the ordinary body `+y` axis for the aligned chassis frames | Biplane attitude and angular rates supplied to selected controllers |

### Chrono world and NED

The simulator places the NED origin at the Chrono world origin. For positions and vector components, the mappings are

$$
(x_W,y_W,z_W)=(x_N,-z_N,y_N),
\qquad
(x_N,y_N,z_N)=(x_W,z_W,-y_W).
$$

For example, a waypoint 2 m north, 1 m east, and 3 m above the origin is `(2, 1, −3)` in a NED trajectory file and `(2, 3, 1)` in the Chrono world. Gravity points along positive down in NED and negative `Y` in the Chrono world. External east–north–up (ENU) data have components $(y_N,x_N,-z_N)$, so convert them explicitly before use. [World/NED transformation][axis-map] · [NED frame definition][ned-frame] · [Gravity setup][gravity].

For an attitude, specify both frames before composing rotations. Write $R_{A\leftarrow B}$ for the rotation that maps components from $B$ into $A$. The chassis attitude reported in NED satisfies

$$
R_{N\leftarrow B}=R_{W\leftarrow N}^{\mathsf T}R_{W\leftarrow B}.
$$

Recall that $R_{W\leftarrow N}^{\mathsf T} = R_{N\leftarrow W}$.

For a platform with a custom initial attitude, verify the requested orientation against the extracted quaternion before running a tracking experiment. Use a nonzero yaw or a combined-axis pose for that check. [Chassis pose and state extraction][state-pose].

### Ordinary and biplane angular coordinates

The scalar-first quaternion $(q_0,q_1,q_2,q_3)=(w,x,y,z)$ represents the reported frame orientation with respect to NED. In QUADM geometric MRAC, the normalized quaternion yields the body-to-NED rotation used to express body vectors in inertial coordinates. Quaternion arrays from other tools may use a different component order, so check the order at the interface. [Controller signature][control-base] · [Geometric MRAC state update][geom-update].

With the ordinary multirotor convention, positive collective thrust acts along the negative body $z$ axis. At level attitude aligned with NED, this is upward. As the body tilts, the same body-axis thrust has horizontal components in NED. [Thrust axis in the physical model][actuator-axis].

The chassis state also provides a biplane quaternion and biplane angular components. At the state interface, the angular-velocity mapping is

$$
\omega^{B}=(\omega_x,\omega_y,\omega_z)
\quad\Longrightarrow\quad
\omega^{B_{\mathrm{bp}}}=(-\omega_z,\omega_y,\omega_x).
$$

The same component mapping is applied to angular acceleration. The `mode.enable_biplane_frame_data` setting selects which attitude and body-rate fields go to the controller. Position and linear velocity remain in NED. The biplane Euler triplet uses a separate extraction and remapping routine. Use the quaternion for orientation transformations and use the supplied body-rate fields for rotational dynamics. [Biplane frame construction][bp-frame] · [Angular state extraction][state-angular] · [Biplane Euler conversion][bp-euler] · [MIL and external state selection][bridge-state] · [External state selection][external-state].

## Position and velocity refer to physical points

The reported chassis position comes from Chrono's **auxiliary reference frame**, the frame used to locate the chassis reference point. Linear velocity and acceleration come from the chassis **center of mass**. Both are expressed in NED. The origin-placement settings use the center of mass when computing the translation of the UAV body list. [Chrono body-frame definition][chrono-body] · [State extraction][state-pose] · [Origin placement][origin].

| Quantity | Physical point | Expressed in |
|---|---|---|
| Chassis position $p_{\mathrm{ref}}^N$ | Auxiliary reference point | NED |
| Chassis linear velocity $v_{\mathrm{COM}}^N$ | Center of mass | NED |
| Chassis linear acceleration $a_{\mathrm{COM}}^N$ | Center of mass | NED |

The reference point and center of mass of the shipped QUADM chassis are about **1.35 mm apart**. If the center of mass is placed at the origin, the reference point can therefore have a small nonzero position before the first step. [QUADM chassis parameters][quadm-com] · [Origin placement][origin].

When the body rotates, the derivative of the reference-point position includes a contribution from this offset. With $r_{\mathrm{COM}\to\mathrm{ref}}^N$ the displacement from the center of mass to the reference point and $\omega^N$ the angular velocity expressed in NED,

$$
\dot p_{\mathrm{ref}}^N
=
v_{\mathrm{COM}}^N+\omega^N\times r_{\mathrm{COM}\to\mathrm{ref}}^N.
$$

Use that relation when comparing finite differences of logged position with logged velocity. Express both vectors in the cross product in the same frame. For ordinary QUADM body rates, $\omega^N=R_{N\leftarrow B}\omega^B$.

## Units at the controller, trajectory, and log interfaces

The following field names are for the chassis group of `physics.log`. The log repeats the body schema for each propeller. The chassis has both sets of angular fields regardless of which set is sent to the controller. Use the ordinary angular fields for propeller analysis. [Physics headers][physics-headers] · [Chassis state][state-angular] · [Propeller state][prop-state].

| Signal | Units and convention | Physics log fields |
|---|---|---|
| Simulation time | s | `chassis_t` |
| Position | m, NED | `chassis_x`, `chassis_y`, `chassis_z` |
| Linear velocity | m/s, NED | `chassis_vx`, `chassis_vy`, `chassis_vz` |
| Linear acceleration | m/s², NED | `chassis_ax`, `chassis_ay`, `chassis_az` |
| Attitude angles | rad, ordinary or biplane Euler representation | `chassis_phi`, `chassis_theta`, `chassis_psi`, and their `_bp` counterparts |
| Attitude quaternion | Dimensionless, scalar first | `chassis_q0` through `chassis_q3`, and their `_bp` counterparts |
| Angular velocity | rad/s, local angular components | `chassis_wx`, `chassis_wy`, `chassis_wz`, and their `_bp` counterparts |
| Angular acceleration | rad/s², local angular components | `chassis_alphx`, `chassis_alphy`, `chassis_alphz`, and their `_bp` counterparts |
| Applied force | N, inertial NED or chassis body coordinates | `chassis_muIx`, `chassis_muIy`, `chassis_muIz` and `chassis_muJx`, `chassis_muJy`, `chassis_muJz` |
| Applied torque | N·m, body-local Chrono applied torque | `chassis_tauJx`, `chassis_tauJy`, `chassis_tau_Jz` |

Chrono's applied-load fields report the body loads from its step-level calculation. They exclude constraint reactions. The controller's motor thrust and normalized-command fields describe its actuator requests. For per-motor command analysis, use the selected controller's log or the SIL/HIL reply log. [Applied-load extraction][state-loads] · [Chrono load getter][chrono-loads] · [Chrono applied-load definitions][chrono-load-definitions] · [NMPC diagnostics][nmpc-log] · [Lockstep diagnostics][lockstep-log].

The terminal displays Euler angles in degrees and body rates in rad/s. The controller interface and physics log use radians for angles. [Terminal output][terminal-units].

### Euler angle derivatives and body rates

The ordinary chassis roll, pitch, and yaw reported by Chrono use the 3–2–1 attitude convention $R_{N\leftarrow B}=R_z(\psi)R_y(\theta)R_x(\phi)$ with

$$
R_x(\phi) \triangleq
\begin{bmatrix}
1 & 0 & 0\\
0 & \cos\phi & -\sin\phi\\
0 & \sin\phi & \cos\phi
\end{bmatrix},
$$

$$
R_y(\theta) \triangleq
\begin{bmatrix}
\cos\theta & 0 & \sin\theta\\
0 & 1 & 0\\
-\sin\theta & 0 & \cos\theta
\end{bmatrix},
$$

$$
R_z(\psi) \triangleq
\begin{bmatrix}
\cos\psi & -\sin\psi & 0\\
\sin\psi & \cos\psi & 0\\
0 & 0 & 1
\end{bmatrix}.
$$

The Euler angle derivatives give the angular-velocity components in body coordinates through

$$
    \begin{bmatrix}\omega_x\\\omega_y\\\omega_z\end{bmatrix}
    =
    \begin{bmatrix}
    1 & 0 & -\sin\theta\\
    0 & \cos\phi & \sin\phi\cos\theta\\
    0 & -\sin\phi & \cos\phi\cos\theta
    \end{bmatrix}
    \begin{bmatrix}\dot\phi\\\dot\theta\\\dot\psi\end{bmatrix}.
$$

For instance, at zero roll and 30° pitch, a yaw-coordinate rate of 1 rad/s with roll and pitch held fixed gives body components $(-0.5,0,\sqrt{3}/2)$ rad/s. The inverse conversion becomes singular when $\cos\theta=0$. Use the kinematics for the chosen attitude representation when working with remapped biplane angles. [Chrono Euler extraction][chrono-euler] · [Euler-rate conversion helpers][euler-jacobian].

The reference interface exposes Euler derivatives separately from angular velocity and angular acceleration. The polynomial module supplies heading through its Euler yaw channel and computes yaw derivatives along the path. Its quaternion and body angular kinematics channels carry placeholder values. The sampled interpolation module reads separate channels from the CSV and interpolates them independently, including the quaternion components. When preparing an attitude-changing sampled reference, check the rate frames, quaternion norms, and agreement of the derivative channels at intermediate times. The MATLAB waypoint input for interpolation takes angles in degrees and converts them to radians for runtime use. [Trajectory interface][trajectory] · [Polynomial yaw evaluator][poly-yaw] · [Sampled interpolation evaluator][interp] · [Trajectory Modules](Trajectory-Modules).

## How a motor command becomes thrust

Two approaches are used in this simulator.
Either the control algorithm decides the thrust for each motor, as it occurs in systems based on nonlinear model predictive control (NMPC), or the control algorithm decides the norm of the total thrust (a scalar) and the moment of the thrust (a vector in $\mathbb{R}^3$), and the thrust each motor must provide is deduced accordingly, as it corrus in systems based on model reference adaptive control (MRAC).

The NMPC controller's output starts as a per-rotor thrust request in newtons. It limits each request, converts it to a dimensionless command, and passes the command to the bridge. The physical motor model then evaluates its own calibration to obtain the thrust to apply. For a controller that starts with collective thrust and body moments, an allocation step precedes per-rotor thrust limiting. [NMPC actuation][nmpc-run] · [Motor conversion][motor-conversion] · [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems).

| Quantity | Quantity at the interface | Example QUADM NMPC log label |
|---|---|---|
| Requested motor thrust | N | `Thrust 1 [N]` |
| Limited motor thrust | N | `Saturated Thrust 1 [N]` |
| Normalized motor command | Dimensionless | `Normalized Thrust 1 [-]` |
| Calibrated physical thrust | N, force applied along the configured actuator axis | Computed by the plant's actuator model |

The thrust curves used in this simulator are deduced experimentally from actual motors for UAVs.
These curves map a normalized input coefficient provided to the flight control unit (FCU) to the thrust produced by the motor.
These curves are in the form of polynomials interpolating measured data points.

For the shipped QUADM plant calibration, evaluating the polynomial at command 0.50 gives about 7.51 N. At 0.25 it gives about 2.85 N. The command-to-thrust mapping is nonlinear. In ordinary MIL, the optional motor disturbance scales the normalized command before that mapping. To quantify a change in modeled force, evaluate the calibration at the original and scaled commands. [QUADM calibration coefficients][quadm-motor] · [Bridge command dispatch][bridge-actuation] · [NMPC log labels][nmpc-log].

## Simulation time, reference grids, and elapsed time

| Clock or grid | Source | Interpretation |
|---|---|---|
| **Physics step** | `solver.StepSize` in `phy-config.yaml` | Chrono advances by this interval. In ordinary MIL the bridge calls the local controller for each step and passes it the same step size. |
| **Controller internal-state integration** | The selected controller's `run()` and integrator | How the implementation advances its reference models, filters, integrals, or adaptive states. |
| **Prediction grid** | The predictive controller's intervals and horizon lengths, for example `dt_mpc` and the compiled horizon length in QUADM NMPC | Spacing and number of intervals inside each predictive solve. |
| **Predictive solve schedule** | Controller implementation and settings | When an optimizer recomputes its plan. Full-vehicle QUADM NMPC solves at each controller update. QUADM `nmpc_hybrid` schedules its two optimizers separately. |
| **Trajectory time grid** | Polynomial segment times or CSV sample times | Defines the supplied reference asset. The evaluator is queried at the times required by the controller. |
| **Rendering interval** | `main.target_frame_rate` in `vis-config.yaml` | A simulated-time threshold checked on physics ticks when rendering is enabled. |
| **Elapsed wall time** | The execution clock | Measures computation, pacing, rendering, and communication. `solver.ThrottleRealTime` requests soft wall-clock pacing. |

The shipped QUADM NMPC uses **30 prediction intervals of 30 ms**, for a 0.90 s look-ahead. At `t = 10 ms`, it samples the reference at 10, 40, 70 ms, and so on through 910 ms. The next solve starts at `t = 15 ms` and uses the new state. The 30 ms prediction interval describes the planner's grid. The effective command update interval in this example is 5 ms. [Default physics settings][default-physics] · [NMPC gains][nmpc-gains] · [Horizon length][nmpc-header] · [Reference sampling][nmpc-preview] · [Controller execution][nmpc-run] · [Rendering schedule][render].

When aligning plots from the same run, use `chassis_t` for the physics log and the time field in the selected controller's log, labelled `Controller Time [s]` in the Default example. Match simulated timestamps within numerical tolerance when needed. To relate a command to the resulting motion, associate that command with the following integration interval. A timestamp in the text log prefix records wall-clock time. `Algorithm Execution Time [us]`, where available, measures computation in microseconds. [Physics log headers][physics-headers] · [Log format][log-format] · [NMPC diagnostics][nmpc-log].

### The SIL/HIL clock

In software-in-the-loop (SIL) and hardware-in-the-loop (HIL) operation, the simulator uploads reference samples on the physics grid at startup. At each step it sends the current simulation time, state, and reference and waits for the external controller's reply before continuing. The same NED translation and selected body-attitude convention apply to the transmitted state. Set the simulator's attitude-frame option to match the external controller's expected frame. The handshake exchanges protocol version, platform, controller, and step size. [SIL and HIL Simulations](SIL-and-HIL-Simulations) · [Reference upload][reference-upload] · [Handshake definition][handshake] · [State and reference packet][external-state].

For enabled network logging, `time` reports simulated seconds and `rtt_us` measures the elapsed microseconds for a step exchange. Use `time` to align network commands with simulated state. Use `rtt_us` to assess the timing of the external feedback path. [Lockstep log header][lockstep-header] · [Step reply and log writer][lockstep-log].

## Check the conventions for your setup

| Follow the signal | What to check |
|---|---|
| State into control | Check `mode.enable_biplane_frame_data` and the frame the controller expects. Compare a known pose with the quaternion it receives. Identify the point used for each position or velocity channel and use the selected chassis's reference-point offset if you relate the two. |
| Trajectory into control | Verify that the module supplies the channels the controller reads, including derivative and attitude conventions. For a predictive controller, also check the queried times near trajectory phase boundaries. [Reference channels](Trajectory-Modules). |
| Control into the plant | For the per-motor interface, verify the rotor count, numbering, thrust axes, calibration, and limits for the selected platform. In the direct thrust-and-moments interface the bridge applies loads to the chassis. [Direct thrust and moments](Structure-of-the-UAV-Control-Systems#direct-thrust-and-moments). |
| Samples into analysis | Read the mission's physics step and the controller's own time fields and update schedule. Check the solver cadence and prediction grid for each optimizer if present. Use the observed timestamps and the trajectory phase of interest to set the comparison window. [Adapt the comparison to another setup](Reading-and-Preserving-Simulation-Results#adapt-the-comparison-to-another-setup). |

*Source revision [`1d7f4ce50a54`][revision]. The worked step uses the checked-in Default mission settings and illustrates execution order.*

## Technical details

[C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference) · [Simulation logs reference](Simulation-Logs-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[default]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default/sim-config.yaml
[bridge-step]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L924-L1021
[physics-write]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1352-L1371
[nmpc-run]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L492-L553
[axis-map]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-helpers.cpp#L55-L79
[ned-frame]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L75-L93
[gravity]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-system/sim-system.cpp#L247-L260
[state-pose]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1396-L1461
[control-base]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/sim-control-base.hpp#L138-L161
[geom-update]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L191-L234
[actuator-axis]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1008-L1046
[bp-frame]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L178-L200
[state-angular]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1463-L1487
[bp-euler]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-helpers.cpp#L336-L407
[bridge-state]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L967-L1009
[external-state]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L860-L903
[origin]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L207-L278
[quadm-com]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/sim-quadm.cpp#L63-L73
[physics-headers]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1261-L1299
[prop-state]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1555-L1595
[state-loads]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1489-L1496
[motor-conversion]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1643-L1662
[nmpc-log]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L566-L634
[lockstep-log]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp#L235-L290
[euler-jacobian]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-helpers.cpp#L93-L164
[trajectory]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectory.hpp#L59-L87
[poly-yaw]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L209-L281
[interp]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/vector-interpolation/vector-interpolation-trajectory.cpp#L167-L218
[quadm-motor]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/sim-quadm.cpp#L425-L469
[bridge-actuation]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L721-L779
[default-physics]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default/phy-config.yaml#L49-L68
[nmpc-gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/quadm/NMPC/gains_NMPC.json#L1-L8
[nmpc-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.hpp#L55-L66
[nmpc-preview]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L246-L282
[render]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L459-L476
[log-format]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L434-L496
[handshake]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages/src/acsl_lockstep_interfaces/srv/Handshake.srv#L5-L16
[lockstep-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp#L97-L106
[terminal-units]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1043-L1058
[reference-upload]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1470-L1491
[chrono-body]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/chrono/physics/ChBodyAuxRef.h#L38-L50
[chrono-euler]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/chrono/core/ChQuaternion.h#L1123-L1154
[chrono-loads]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/chrono/physics/ChSystem.cpp#L1121-L1142
[chrono-load-definitions]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/chrono/physics/ChBody.h#L342-L352
[revision]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56
