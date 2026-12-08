# UAV Control System Architecture

The simulator implements several ways to turn a user trajectory into motor commands. The QRBP fixed-gain controllers use a translational proportional–integral–derivative (PID) loop and a rotational PID or proportional–derivative (PD) loop. Several MRAC controllers use the same feedback principles to construct a baseline force and moment, then add adaptive corrections. The QUADM predictive controllers choose individual rotor thrusts or separate force and moment baselines by optimization. The QUADM backstepping controller combines translational MRAC with a geometric attitude loop whose angular-rate tracking error can be constrained.

This section explains the signals, models, and interactions that users need to select a controller, configure an experiment, and interpret its results. It complements [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation), which develops the control laws and their assumptions.

## Pages in this section

| Page | What it explains |
|---|---|
| **This overview** | Standalone QRBP controllers with PID and PD feedback, common signals, and the relationship between commanded and realized motion. |
| [MRAC outer loop](MRAC-Outer-Loop) | Translational PID tracking of the user path or an MRAC reference model, and the force delivered to attitude control. |
| [Differentiators in the control architecture](Differentiators-in-the-Control-Architecture) | How force-derivative estimates produce attitude/rate references; fixed filters, adaptive differentiation, and the settings used by each controller. |
| [MRAC inner loop](MRAC-Inner-Loop) | Euler PID, quaternion and geometric PD, and how a rate reference model changes the MRAC moment law. |
| [Adaptive backstepping on the QUADM](QUADM-Adaptive-Backstepping-Architecture) | Virtual angular velocity, body moments, the constraint switch, and the logged barrier margin. |
| [NMPC control architecture](NMPC-Control-Architecture) | Full-vehicle NMPC and the two predictive baselines used in NMPC–MRAC, including previews, input holds, and hybrid events. |

The standalone examples use the quadrotor biplane (`qrbp`). The worked MRAC and NMPC examples use the medium quadcopter (`quadm`). See [Supported Platforms and Controllers](Supported-Platforms-and-Controllers) for the airframes and available selections.

<a id="architecture-choices"></a>

## Outer and inner loops by UAV

The original 17 rows retain their source citations. The added `mrac_geometric_2l` row is verified at `41dc8b09e2021092e33547b55f7c702fa54ffe35`, whose [registry](https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-uav/sim-platforms/sim-controllers.hpp) has 18 pairs. This update does not re-audit every older implementation.

Each row is one platform and controller selection for a model-in-the-loop (MIL) simulation. Choose the UAV first, then select the controller key shown in the same row. Each key links to its C++ implementation. In software- or hardware-in-the-loop operation, the external flight stack supplies the controller. [Registry and controller factory](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/include/sim-uav/sim-platforms/sim-controllers.hpp#L190-L317) · [SIL and HIL simulations](SIL-and-HIL-Simulations)

In the table, **MRAC** means model reference adaptive control, **NMPC** means nonlinear model predictive control, and **EBCI** means error-bounding control input. A position PID tracks the user trajectory. In the position MRAC rows with a PID baseline, the PID tracks the translational reference model and the adaptive law adds a force correction.

| UAV platform | Controller key | Outer loop · position and force | Inner loop · attitude and moment |
|---|---|---|---|
| Quadrotor biplane (`qrbp`) | [`pid_omega`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-omega/pid-omega-qrbp.cpp) | Position PID with acceleration feedforward | Euler-angle PID with body-rate feedback |
| Quadrotor biplane (`qrbp`) | [`pid_quaternion`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-quaternion/pid-quaternion-qrbp.cpp) | Position PID with acceleration feedforward | Quaternion attitude PD with body-rate feedback |
| Quadrotor biplane (`qrbp`) | [`pid_geometric`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-geometric/pid-geometric-qrbp.cpp) | Position PID with acceleration feedforward | Geometric attitude PD on $\mathrm{SO}(3)$ with body-rate feedback |
| Quadrotor biplane (`qrbp`) | [`mrac_omega`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-omega/mrac-omega-qrbp.cpp) | Position MRAC with a PID and feedforward baseline | Body-rate MRAC with an Euler-angle PID baseline |
| Quadrotor biplane (`qrbp`) | [`mrac_geometric`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-geometric/mrac-geometric-qrbp.cpp) | Position MRAC with a PID and feedforward baseline | Body-rate MRAC with a geometric attitude PD baseline on $\mathrm{SO}(3)$ |
| Quadrotor biplane (`qrbp`) | [`mrac_observer`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-observer/mrac-observer-qrbp.cpp) | Position MRAC with a PID and feedforward baseline and an auxiliary adaptive observer | Body-rate MRAC with an Euler-angle PID baseline and an auxiliary adaptive differentiator |
| Quadrotor biplane (`qrbp`) | [`mrac_long_lat`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-long-lat/mrac-long-lat-qrbp.cpp) | Separate longitudinal $(x,z)$ and lateral $y$ position MRAC loops | Pitch MRAC in the longitudinal channel and roll/yaw MRAC in the lateral channel |
| Tailsitter VTOL (`tailsitter`) | [`mrac_geometric`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-geometric/mrac-geometric-tailsitter.cpp) | Position MRAC with a PID and feedforward baseline | Body-rate MRAC with a geometric attitude PD baseline on $\mathrm{SO}(3)$ |
| Tailsitter VTOL (`tailsitter`) | [`mrac_hybrid`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-hybrid/mrac-hybrid-tailsitter.cpp) | Hybrid position MRAC with a PID baseline and series-based reference resets (Formulation 1) | Body-rate MRAC with a geometric attitude PD baseline on $\mathrm{SO}(3)$ and a continuously evolving rate reference |
| Medium quadcopter (`quadm`) | [`mrac_omega`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-omega/mrac-omega-quadm.cpp) | Position MRAC with a PID and feedforward baseline | Body-rate MRAC with an Euler-angle PID baseline |
| Medium quadcopter (`quadm`) | [`mrac_geometric`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp) | Position MRAC with a PID and feedforward baseline | Body-rate MRAC with a geometric attitude PD baseline on $\mathrm{SO}(3)$ |
| Medium quadcopter (`quadm`) | [`mrac_geometric_2l`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric-2l/mrac-geometric-2l-quadm.cpp) | Two-layer position MRAC: additional error-transient model and adaptive error feedback | Ordinary body-rate MRAC with geometric attitude PD; see the [two-layer implementation map](Two-Layer-MRAC#quadm-implementation-map) |
| Medium quadcopter (`quadm`) | [`mrac_geometric_na_ebci`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric-na-ebci/mrac-geometric-na-ebci-quadm.cpp) | Position MRAC with a PID and feedforward baseline and optional non-adaptive EBCI | Body-rate MRAC with a geometric attitude PD baseline on $\mathrm{SO}(3)$ and optional non-adaptive EBCI |
| Medium quadcopter (`quadm`) | [`backstepping_geometric`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp) | Position MRAC with a PID and feedforward baseline | Geometric adaptive backstepping with a moment baseline. The gains select unconstrained or barrier-constrained adaptation. |
| Medium quadcopter (`quadm`) | [`nmpc`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp) | Full-vehicle NMPC tracks translation and rotation jointly | The same optimization computes four individual rotor thrusts directly |
| Medium quadcopter (`quadm`) | [`nmpc_hybrid`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp) | Translational NMPC force baseline plus hybrid MRAC with reference resets (Formulation 2) | Attitude NMPC moment baseline plus body-rate MRAC with a continuous rate reference |
| X8 coaxial octocopter (`x8`) | [`mrac_omega`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-omega/mrac-omega-x8.cpp) | Position MRAC with a PID and feedforward baseline | Body-rate MRAC with an Euler-angle PID baseline |
| X8 coaxial octocopter (`x8`) | [`mrac_geometric`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp) | Position MRAC with a PID and feedforward baseline | Body-rate MRAC with a geometric attitude PD baseline on $\mathrm{SO}(3)$ |


The two QUADM backstepping modes share one controller key. Its constraint acts on the error between measured and virtual angular velocity. The tailsitter and QUADM hybrid controllers both reset a translational reference, but only the QUADM selection uses predictive force and moment baselines. [Backstepping architecture](QUADM-Adaptive-Backstepping-Architecture) · [Hybrid formulations](Hybrid-MRAC) · [NMPC architecture](NMPC-Control-Architecture)

**Contributions welcome.** If a control system is available on one UAV, we encourage you to adapt it to another. We also welcome entirely new control systems and UAV platforms. For example, the X8 has an eight-rotor mixer and currently offers two MRAC controllers. A port of the QUADM adaptive backstepping controller would add a new choice for that airframe. See the [contribution guide](Contributing-to-the-Simulator#contribute-a-controller-or-uav) for how to submit a port, controller, or vehicle model.

## Standalone PID and PD controllers on the QRBP

For the gain definitions and a simulator tuning procedure, see [PID and PD control](PID-and-PD-Control).

All three standalone controllers use position PID. The attitude loop uses PID with Euler-angle feedback or PD with quaternion or rotation-matrix feedback. In the simulator settings, select platform `qrbp` and one of the three controller keys. Each selection instantiates its own C++ controller, loads its own gains, and computes motor commands directly through the QRBP mixer. QRBP is the only platform with these standalone selections. [Controller registry and factory](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/include/sim-uav/sim-platforms/sim-controllers.hpp#L188-L270)

| QRBP controller key | Translational feedback | Rotational feedback |
|---|---|---|
| `pid_omega` | PID on user-trajectory tracking error | PID on Euler-angle error, its integral, and body-rate error |
| `pid_quaternion` | Same translational PID | PD using the code’s quaternion-error vector and body-rate error |
| `pid_geometric` | Same translational PID | PD using a weighted attitude error on $\mathrm{SO}(3)$ and body-rate error |

All three combine translational feedback with trajectory-acceleration feedforward and gravity compensation. The resulting force request sets collective thrust and, together with heading, the attitude command. The rotational law then supplies the three body moments. In these classes, names such as `mu_tran_baseline` and `tau_rot_baseline` denote intermediate commands in this fixed-gain calculation. The controller proceeds to allocation without an MRAC update. [Omega update](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-omega/pid-omega-qrbp.cpp#L288-L325) · [Quaternion update](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-quaternion/pid-quaternion-qrbp.cpp#L395-L432) · [Geometric update](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-geometric/pid-geometric-qrbp.cpp#L348-L387)

The [outer-loop equations](MRAC-Outer-Loop#standalone-qrbp-position-loop) identify the trajectory that each PID law tracks. The [inner-loop equations](MRAC-Inner-Loop#standalone-qrbp-attitude-feedback) identify the integrated signal and the rate used for damping.

## The feedback loop

```mermaid
flowchart TD
    REF["User trajectory"] --> OUT["Outer-loop controller"]
    OUT -->|"Inertial force"| CMD["Command generator"]
    OUT -->|"Force"| DIFF["Fixed or adaptive differentiator"]
    DIFF -->|"Force-rate estimate"| CMD
    REF -->|"Heading"| CMD
    CMD -->|"Attitude and rate targets"| IN["Inner-loop controller"]
    CMD -->|"Collective thrust"| MIX["Motor allocation"]
    IN -->|"Body moments"| MIX
    MIX --> ACT["Actuators and UAV"]
    ACT -->|"Position and velocity"| OUT
    ACT -->|"Attitude and body rate"| IN
```

The command generator combines the force, its derivative estimate, and the heading command. The [differentiator page](Differentiators-in-the-Control-Architecture) distinguishes the fixed and adaptive implementations and the additional force smoothing used by NMPC–MRAC.

The diagram shows the geometric cascade. QRBP `pid_omega` differentiates desired roll and pitch, and `pid_quaternion` differentiates the thrust-alignment quaternion. The full-vehicle QUADM `nmpc` selection optimizes individual motor thrusts jointly.

In ordinary model-in-the-loop (MIL) operation, the bridge passes the simulated state to the selected C++ controller. The controller reads trajectory signals, computes its output, and advances its internal states. The bridge routes the motor commands to the actuator model, and Chrono advances the physical vehicle. In SIL/HIL operation, the external flight stack supplies the control output; see [SIL and HIL Simulations](SIL-and-HIL-Simulations).

## Signals and coordinate conventions

Throughout these pages, $N$ is the inertial north–east–down frame, $B$ is the ordinary multirotor body frame, and $R$ maps body vectors into $N$. The third inertial axis points down; positive collective thrust acts along the **negative** body third axis.

| Symbol | Meaning | Frame and units |
|---|---|---|
| $p_u,v_u,a_u$ | User-requested position, velocity, acceleration | NED; m, m/s, m/s² |
| $\psi_u$ | Heading command | rad |
| $p,v$ | Vehicle position and velocity used by the controller | NED; m, m/s |
| $R,\omega$ | Attitude and body angular velocity | $R\in\mathrm{SO}(3)$; $\omega$ in body coordinates, rad/s |
| $p_m,v_m,\omega_m$ | MRAC reference-model states | Same coordinates as their corresponding plant states |
| $\mu$ | Requested propulsive force from the outer loop | NED; N |
| $R_d,\Omega_d$ | Desired attitude and desired rate expressed in the desired body frame | Rotation matrix; rad/s |
| $\omega_d=R^\top R_d\Omega_d$ | Desired rate expressed in the current body frame | rad/s |
| $T_c,\tau_c$ | Commanded collective thrust magnitude and body moments | N; N·m |
| $f_j,c_j$ | Individual rotor thrust request and normalized motor command | N; dimensionless |

In the rigid-body equations, $p$ and $v$ refer to the same physical point, normally the center of mass. The simulator's state interface reports chassis position at its auxiliary reference point and velocity at its center of mass. Use the platform geometry to account for that offset when it matters. Frame selection, physical points, quaternion ordering, and Euler-rate conversions are covered in [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing).

## Three models and four trajectories

| Model | What it represents | What a user changes |
|---|---|---|
| **Physical plant in Chrono** | The simulated vehicle, actuators, payloads, contact, and enabled aerodynamic loads. | Physical platform/environment settings. |
| **MRAC reference model** | The internal response the adaptive loop seeks to follow. | Reference-model gains and initial conditions. |
| **NMPC prediction model** | Nominal future motion under trial control inputs. | Nominal controller parameters, prediction interval, horizon, and optimization weights. |

The user trajectory, MRAC reference trajectory, NMPC predicted trajectory, and actual flight trajectory have distinct roles. In particular,

$$
p-p_u=(p-p_m)+(p_m-p_u).
$$

A small plant-to-model error $p-p_m$ does not by itself establish accurate tracking of the user's path. Likewise, an NMPC prediction is a computed possibility under a nominal model, not a future measurement. The adaptive gains are controller states; they need not identify physical mass, inertia, or drag uniquely.

Changing nominal mass or inertia in a controller does not change the physical vehicle constructed in Chrono. This separation supports deliberate uncertainty experiments. [Classical and robust MRAC](Classical-and-Robust-MRAC) explains matching, tracking, and the distinction between parameter estimation and parameter convergence.

## How the loops interact physically

For the multirotor rigid-body model,

$$
\dot p=v,\qquad
m\dot v=mg e_3-TR e_3+F_{\mathrm{aero}}+d_f,
$$

$$
\dot R=R\omega^\times,\qquad
J\dot\omega=\tau-\omega\times(J\omega)+d_\tau.
$$

Here $T$ and $\tau$ are realized thrust and moments, $e_3=[0,0,1]^\top$, and $\omega^\times b=\omega\times b$. The outer loop treats $\mu$ as a virtual three-axis force. The inner loop and actuators determine how closely the physical force $-TR e_3$ follows that request.

Define the force-realization error

$$
\delta_f=-TR e_3-\mu.
$$

Attitude lag, force filtering, motor limits, and actuator calibration can all contribute to this error. The outer-loop model must account for it. Similarly, $\delta_\tau=\tau-\tau_c$ measures moment-realization error. The [outer-loop](MRAC-Outer-Loop) and [inner-loop](MRAC-Inner-Loop) pages show where these signals enter.

“Outer” and “inner” describe the cascade. They do not imply that two separate controller tasks run at different rates. The ordinary MRAC implementations compute both loops during a controller tick. The NMPC–MRAC implementation has additional, separately scheduled optimizer calls.

## Connect the architecture to the fundamentals

| Architectural question | Fundamentals page |
|---|---|
| How are the command derivatives estimated? | [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators) |
| How does a reference model drive adaptation? | [Classical and robust MRAC](Classical-and-Robust-MRAC) |
| How are additional error dynamics used to shape transients? | [Two-layer MRAC](Two-Layer-MRAC) |
| How does the virtual rate define a rotational error that can be constrained? | [Adaptive backstepping and constrained adaptive backstepping](Adaptive-Backstepping) |
| How can tracking-error envelopes be enforced under the required hypotheses? | [Constrained MRAC](Constrained-MRAC) |
| What changes at a hybrid reference event? | [Hybrid MRAC](Hybrid-MRAC), [Formulation 1](Hybrid-MRAC-Formulation-1), and [Formulation 2](Hybrid-MRAC-Formulation-2) |
| How is a predictive baseline augmented adaptively? | [Nonlinear MPC and MRAC augmentation](Nonlinear-Model-Predictive-Control) |

**Two-loop** control means a translational/rotational cascade. **Two-layer MRAC** means an additional adaptive error-model construction inside a loop. They are different design choices. Similarly, parameter projection, rotor-thrust saturation, and constrained MRAC impose different kinds of bounds.

The adaptive foundations are developed in Andrea L’Afflitto's *Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques*, especially Chapters 3, 4, 6, 7, and 9, together with Chapter 8, “Model Reference Adaptive Observers,” for the adaptive differentiator. Full citations and chapter/section mappings are provided in [Reading material](Reading-Material).

## What to inspect in an experiment

For a standalone QRBP run, compare the requested and measured position and velocity, the desired and measured attitude and body rate, and the requested and limited motor thrusts. The corresponding gains are in `PID_OMEGA/`, `PID_QUATERNION/`, and `PID_GEOMETRIC/` under `chrono-assets/parameters/qrbp/`. For MRAC, also compare plant-to-model and model-to-user tracking errors and the baseline and adaptive inputs separately. For NMPC, inspect solve timestamps, cost, iterations, and execution time. For hybrid MRAC, mark reference resets alongside the continuous vehicle trajectory.

Use [Reading and Preserving Simulation Results](Reading-and-Preserving-Simulation-Results) and [Controller Parameters and Gain Tuning](Controller-Parameters-and-Gain-Tuning) for the experiment workflow. The code-oriented companion is [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems).

*The PID and PD descriptions and their implementation links use simulator revision [`a7cf465e7868`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/a7cf465e78686add91bbebc5457bde4476af0fa6). Earlier source links in this section retain their cited revisions.*

## Technical details

[C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

