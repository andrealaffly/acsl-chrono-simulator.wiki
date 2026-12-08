# NMPC control architecture

The simulator provides two QUADM predictive architectures. **`nmpc`** optimizes individual rotor thrusts using a coupled vehicle model. **`nmpc_hybrid`** uses separate outer and inner predictive controllers as baselines for MRAC, with a hybrid translational reference model.

This page explains their signals and execution. The optimal-control formulation, numerical methods, feasibility conditions, and baseline-augmentation analysis are in [Nonlinear MPC and MRAC augmentation](Nonlinear-Model-Predictive-Control), within [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation). The force/attitude interconnection is introduced in [UAV Control System Architecture](UAV-Control-System-Architecture).

## Choose the predictive architecture

| Feature | QUADM `nmpc` | QUADM `nmpc_hybrid` |
|---|---|---|
| Optimization state | Position, velocity, attitude, and body rate together. | Outer: position/velocity. Inner: attitude/body rate. |
| Decision inputs | Four individual rotor thrusts. | Outer: three-axis inertial force. Inner: three-axis body moment. |
| Baseline outputs | First rotor-thrust vector is applied through motor conversion. | First force and moment are held as separate baselines. |
| Adaptive augmentation | No MRAC channel. | MRAC force and moment corrections. |
| Internal target models | Prediction and reference preview. | Predictions, previews, and two MRAC reference models. |
| Reference reset | None. | Optional translational reference reset with threshold/dwell settings. |
| Solve schedule | Every controller update. | Separate outer/inner solve periods. |

Tailsitter `mrac_hybrid` is another hybrid adaptive controller, without an NMPC optimizer. Its reference events use [Formulation 1](Hybrid-MRAC-Formulation-1). The adaptive construction used with NMPC is [Formulation 2](Hybrid-MRAC-Formulation-2).

An overbar below denotes a nominal prediction or optimizer input. The unbarred state is the measured physical state. The mass $m_0$, inertia $J_0$, and other prediction parameters are prescribed controller data.

### Where integral and proportional feedback enter

In both QUADM predictive selections the optimizer supplies the nominal actuator input. Their feedback terms have the following roles.

| Selection | Integral or proportional term | How the command reaches the plant |
|---|---|---|
| `nmpc` | The position-error integral is driven by $p-p_u$. Multiplication by $K_i$ and componentwise limiting give the acceleration estimate $\widehat d$ used in the prediction and reference calculation. | The four components of the first optimized input are the requested rotor thrusts. [Estimator](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L198-L242) · [Control update](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L518-L541) |
| `nmpc_hybrid` | When enabled, the disturbance estimator integrates $p-p_m$ and supplies a limited $\widehat d$ to the outer prediction. In the rotational channel $-k_R e_R$ enters the rate command $\omega_c=\omega_d-k_R e_R$. | The outer and inner optimizers supply held force and moment baselines. MRAC adds adaptive force and moment corrections before allocation. [Estimator](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp#L489-L509) · [Force hold](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp#L534-L561) · [Moment hold](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp#L1046-L1062) · [Rate command](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp#L1391-L1404) |

In these implementations the optimizer decision variables are the rotor thrusts, force, or moment themselves. The integral gain acts in the disturbance estimator, the attitude gain shapes the rate reference, and the position and velocity weights enter the optimization cost. Neither QUADM selection adds a separately computed PID force or torque to the optimizer output. For a comparison with fixed-gain feedback plus feedforward, see [standalone QRBP controllers](UAV-Control-System-Architecture#standalone-pid-and-pd-controllers-on-the-qrbp).

## Full-vehicle NMPC

```mermaid
flowchart TD
    REF["Future trajectory samples"] --> OPT["Coupled vehicle optimization"]
    X["Measured position, velocity, attitude, rate"] --> OPT
    MODEL["Nominal vehicle model"] --> OPT
    OPT -->|"First rotor-thrust vector"| MOTOR["Thrust limits and motor conversion"]
    MOTOR --> UAV["Actuators and UAV"]
    UAV --> X
    OPT -->|"Shifted input plan"| WARM["Warm start"]
    WARM --> OPT
```

### Prediction and reference preview

The prediction state is $(\bar p,\bar v,\bar R,\bar\omega)$. The local error coordinates have dimension 12: three components each for position, velocity, relative rotation, and rate. Storing a rotation matrix does not mean that nine independent attitude coordinates are optimized.

If $\bar f\in\mathbb R^4$ is the rotor-thrust vector and $G_0$ maps rotor thrusts to collective thrust and moments,

$$
\begin{bmatrix}\bar T\\\bar\tau\end{bmatrix}=G_0\bar f.
$$

The implementation's nominal dynamics correspond to

$$
\dot{\bar p}=\bar v,\qquad
\dot{\bar v}=ge_3+\widehat d-\frac{\bar T}{m_0}\bar R e_3,
$$

$$
\dot{\bar R}=\bar R\bar\omega^\times,\qquad
\dot{\bar\omega}=J_0^{-1}
\bigl[\bar\tau-\bar\omega\times(J_0\bar\omega)\bigr].
$$

The acceleration estimate $\widehat d$ is formed from a position-error integral and limited componentwise. It is held as prediction data for a solve. This integral-based term is not an MRAC gain update or an MRAC reference model.

Position, velocity, and rate are propagated by explicit Euler steps; rotation is propagated as

$$
\bar R_{j+1}=\bar R_j\exp(h\bar\omega_j^\times),
$$

which preserves the rotation-matrix geometry. The reference preview samples position, velocity, acceleration, and yaw from the trajectory. It constructs desired rotations from nominal thrust directions, estimates angular rates from consecutive rotations, and builds nominal rotor-thrust references. Limiting those reference thrusts bounds the reference inputs; it does not establish that the entire requested state trajectory is dynamically achievable.

### Optimization and application

The objective penalizes state-tracking residuals and deviations from the reference rotor thrusts, with a terminal state penalty. The implementation uses local backward/forward optimization passes, regularization, and a line search. Candidate thrusts are limited to the configured motor range.

At every controller tick, the solver initializes from the measured vehicle state, updates the reference preview, improves the current plan where possible, and applies its first rotor-thrust vector. The input plan is shifted fractionally according to the elapsed controller step relative to the prediction interval.

The compiled horizon contains **30 prediction intervals**. `HORIZON.dt_mpc` sets their spacing, so the prediction duration is $30\,\texttt{dt\_mpc}$. Increasing that interval changes the prediction, but does not reduce optimizer-call frequency in this implementation.

## Cascaded NMPC with MRAC augmentation

Here the predictive controllers provide nominal actions, and the adaptive controllers correct their respective matched models:

$$
\mu=\mu_{\mathrm{NMPC}}+\mu_{\mathrm{ad}},\qquad
\tau_c=\tau_{\mathrm{NMPC}}+\tau_{\mathrm{ad}}.
$$

```mermaid
flowchart TD
    USER["User trajectory"] --> OUT["Outer NMPC"]
    OUT -->|"Held force and local plan"| OMRAC["Outer reference model and MRAC"]
    OMRAC -->|"Combined force"| CMD["Force filter and attitude command"]
    USER -->|"Heading"| CMD
    OUT -->|"Accepted force plan"| PREVIEW["Command-generator preview"]
    CMD -->|"Current filter state"| PREVIEW
    OMRAC -->|"Current adaptive force"| PREVIEW
    PREVIEW --> IN["Inner NMPC"]
    IN -->|"Held moment"| IMRAC["Rate reference model and MRAC"]
    CMD -->|"Attitude and rate targets"| IMRAC
    CMD -->|"Collective thrust"| MIX["Motor allocation"]
    IMRAC -->|"Combined moment"| MIX
```

Measured position/velocity initialize the outer prediction and enter outer MRAC. Measured attitude/body rate initialize the inner prediction and enter inner MRAC. The diagram emphasizes the command/preview dependencies; the physical feedback paths are shown in the [architecture overview](UAV-Control-System-Architecture).

### Outer predictive baseline

The outer decision variable is a three-axis force $\bar\mu$. The manuscript under review permits a nonlinear nominal drag model,

$$
\dot{\bar p}=\bar v,\qquad
\dot{\bar v}=ge_3+m_0^{-1}
\bigl[\bar\mu+\bar F_D(\bar v-\bar w)\bigr].
$$

The documented QUADM implementation uses a double-integrator prediction with a prescribed acceleration estimate:

$$
\bar a=ge_3+\widehat d+\bar\mu/m_0,
$$

$$
\bar p_{j+1}=\bar p_j+h_o\bar v_j+\tfrac12h_o^2\bar a_j,\qquad
\bar v_{j+1}=\bar v_j+h_o\bar a_j.
$$

This is the exact held-force step for that nominal model. The optional estimate $\widehat d$ uses plant-to-reference-model position error and is zero when its setting is disabled. The outer model is therefore a linear dynamical specialization within the NMPC–MRAC architecture; the attitude dynamics and several input constructions remain nonlinear.

The optimizer samples the user path over its horizon. Its costs penalize predicted position/velocity error and force deviation from a nominal feedforward value. Its force handling imposes magnitude and tilt limits on the **baseline force**. The accepted plan is retained for inner-preview generation; its first force is held until the next outer solve.

### How the outer plan drives the MRAC reference

Let $s_k$ be the most recent outer solve time. The implementation stores measured $(p_k,v_k)$ and the nominal acceleration $a_k$ associated with its first held force. Between solves it forms

$$
p_\star(t)=p_k+v_k(t-s_k)+\tfrac12a_k(t-s_k)^2,\qquad
v_\star(t)=v_k+a_k(t-s_k),
$$

$$
r_o(t)=p_\star(t)+K_p^{-1}\bigl(K_vv_\star(t)+a_k\bigr).
$$

This drives the continuous MRAC reference model

$$
\dot p_m=v_m,\qquad
\dot v_m=-K_pp_m-K_vv_m+K_pr_o.
$$

The optimizer is reinitialized from the measured state at a solve; the MRAC reference state is not automatically overwritten by that measurement. Updating $r_o$ and the held baseline is different from a hybrid reference reset.

The baseline force also enters the adaptive regressor. That is the baseline-augmentation construction explained in [Classical and robust MRAC](Classical-and-Robust-MRAC) and [Nonlinear MPC and MRAC augmentation](Nonlinear-Model-Predictive-Control). The uncertainty features in the adaptive model can be richer than the model used by the nominal optimizer.

### Command generation and inner preview

The combined outer force drives a dynamic filter. The controller uses

$$
T_c=\lVert\mu\rVert
$$

from the unfiltered combined force and constructs $R_d$ from the filtered force direction plus the heading command. Its desired rate comes from the derivative of that shaped attitude. See [MRAC outer loop](MRAC-Outer-Loop#from-force-to-thrust-and-attitude) and [MRAC inner loop](MRAC-Inner-Loop#command-smoothing-and-angular-rates).

At an inner solve, the preview starts from the current command-filter state. It propagates that filter using the accepted outer force plan with the **current adaptive force held constant**. The first preview interval uses the current combined force. Heading is extrapolated from the current yaw and yaw rate. Consecutive desired rotations provide rate and acceleration previews.

Holding the present adaptive force in a preview is a specified nominal approximation. It does not predict future adaptive gains, disturbances, or actual flight motion.

### Inner predictive baseline and adaptive moments

The inner prediction state is $(\bar R,\bar\omega)$ and the decision input is $\bar\tau$. The nominal model is

$$
\bar R_{j+1}=\bar R_j\exp(h_i\bar\omega_j^\times),
$$

$$
\bar\omega_{j+1}=\bar\omega_j+h_iJ_0^{-1}
\bigl[\bar\tau_j-\bar\omega_j\times(J_0\bar\omega_j)\bigr].
$$

Its costs use relative-attitude and rate residuals,

$$
\bar\eta=\bigl[\log(\bar R_d^\top\bar R)\bigr]^\vee,
\qquad
\bar e_\omega=\bar\omega-\bar R^\top\bar R_d\bar\Omega_d,
$$

together with torque deviation from nominal feedforward and a terminal penalty. The logarithm uses an appropriate local branch; its angle representation is not globally single-valued at $\pi$.

The first accepted torque is held as $\tau_{\mathrm{NMPC}}$. The rate-reference command incorporates attitude feedback, and inner MRAC computes $\tau_{\mathrm{ad}}$ from the measured rate, reference command, and augmented regressor. The equations are given in [MRAC inner loop](MRAC-Inner-Loop#rate-reference-in-nmpcmrac).

## Allocation and the meaning of constraints

For full-vehicle NMPC, the decision inputs are rotor thrusts, so their bounds can be imposed directly in the prediction rollout. For cascaded NMPC–MRAC, force and moment decisions must share rotor authority.

The current inner solver scales candidate torque along its direction using the mixer and motor bounds. It uses the **current combined collective thrust**, held as one value for the inner solve. This is the implemented allocation approximation. The manuscript's more general construction permits a stage-dependent collective-thrust preview and corresponding torque-feasibility sets.

After optimization, MRAC adds its correction, and final motor allocation/limiting acts on the **combined** force and moment request. The following bounds address different signals:

| Bound or mechanism | Signal it addresses |
|---|---|
| Outer force magnitude/tilt limits | Nominal baseline force chosen by the outer optimizer. |
| Inner allocation-based torque scaling | Nominal baseline torque under the solve's collective-thrust assumption. |
| Adaptive parameter projection | Estimated parameter matrices. |
| Final motor-thrust limits | Individual requests sent to motor-command conversion. |
| [Constrained MRAC](Constrained-MRAC) | A prescribed tracking-error envelope under its design hypotheses. |

A nominal input bound does not automatically bound the baseline-plus-adaptive input. To design an explicit adaptive reserve, the manuscript uses admissible sets satisfying

$$
\mathcal U_{\mathrm{BL}}\oplus\mathcal U_{\mathrm{ad}}
\subseteq\mathcal U_{\mathrm{cmd}}.
$$

This is an additional design condition, not an automatic consequence of selecting `nmpc_hybrid`. Bounds on both adaptive gains and regressors are needed to bound the adaptive input. Actual force and torque realization errors remain part of the robust interconnection.

Likewise, the configurable quadratic terminal penalty is not itself a terminal invariant set. Cost-reducing local optimization with input limiting does not, by itself, establish obstacle avoidance, general state-constraint satisfaction, or recursive feasibility. The precise theoretical conditions are developed in [the NMPC fundamentals](Nonlinear-Model-Predictive-Control#4-nominal-recursive-feasibility-and-stability).

## Timing, input holds, and hybrid events

| Quantity | Full-vehicle `nmpc` | Cascaded `nmpc_hybrid` |
|---|---|---|
| Controller/physics tick | MIL controller called on each physics step. | Same; both MRAC loops and command generator are evaluated on controller ticks. |
| Prediction interval | `HORIZON.dt_mpc`. | `OUTER_NMPC.dt` and `INNER_NMPC.dt`. |
| Solve period | Every controller tick. | Respective outer/inner prediction intervals also serve as solve periods. |
| Compiled horizon | `NH = 30`. | `NH_O = 30`, `NH_I = 20`. |
| Applied hold | First rotor-thrust command until the next controller update. | First outer force and first inner torque held independently between solves. |
| Hybrid event | None in this controller. | Optional translational reference event, checked separately from solve timing. |

Scheduled solves occur on available controller ticks. If a requested period is not an integer multiple of the physics step, inspect the recorded solve timestamps to determine the realized cadence. Prediction duration, controller step, solve cadence, and elapsed computation time are different quantities.

For `nmpc_hybrid`, the tick order is:

1. Check the translational hybrid-reference condition using the current plant/reference states.
2. Update the optional disturbance estimate and solve the outer problem if due.
3. Evaluate outer MRAC and the combined force.
4. Evaluate the force filter, thrust request, and attitude/rate commands.
5. Solve the inner problem if due and evaluate inner MRAC.
6. Allocate/limit rotor thrusts, convert motor commands, and advance controller states.

The implemented hybrid event uses a position-error threshold and a dwell condition. It changes the translational reference state and retains the adaptive gains. Ordinary optimizer updates change held inputs and solver memory; they do not reset physical state or automatically reset either MRAC reference model.

[Formulation 2](Hybrid-MRAC-Formulation-2) also treats synchronized resets at notified physical events under explicit assumptions. Its general theorem and this particular threshold-triggered controller realization have distinct scopes. [Formulation 1](Hybrid-MRAC-Formulation-1) uses a different event construction.

## Configuring and evaluating a run

The outer/inner horizons and solver settings should be considered alongside command filtering, MRAC gains, and actuator authority.

| Setting group | Main effect |
|---|---|
| Prediction interval and compiled horizon | Preview duration and prediction resolution. |
| State, input, and terminal weights | Tradeoff between nominal tracking, input deviation, and predicted terminal behavior. |
| Iteration count, regularization, line search | Numerical progress and computation per solve. |
| Outer thrust/tilt settings | Allowed baseline force requests. |
| Reference-model and adaptive gains | Response targeted by MRAC and its adaptation rate. |
| Force filters | Smoothness and lag of desired attitude and its preview. |
| `HYBRID` settings | Enable flag, position-error threshold, contraction factor, and dwell time. |

The controllers retain their current input plan when a line search finds no lower-cost candidate; a zero accepted-iteration count can mean that no improvement was found. It is not an optimality or safety certificate. Inspect the cost before/after solving, accepted iterations, step size, solve flags, and execution duration together with physical tracking and saturation.

For an informative comparison, keep the physical vehicle, trajectory, disturbances, physics step, and motor limits fixed. Compare user-path error, reference-model error where present, attitude/rate tracking, baseline/adaptive contributions, motor limiting, and computation. See [Reading and Preserving Simulation Results](Reading-and-Preserving-Simulation-Results) and [Controller Parameters and Gain Tuning](Controller-Parameters-and-Gain-Tuning).

## Sources and further reading

The architecture draws on G. M. Kumar, X. E. Casanova Pabon, and A. L’Afflitto, *Nonlinear MPC and Hybrid MRAC with Applications to Multi-Rotor UAVs*, under review, Sections III and IV. The adaptive foundations are from Andrea L’Afflitto, *Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques*, Chapters 3, 4, and 9. Full bibliographic details and the general NMPC references appear in [Reading material](Reading-Material).

- [Full-vehicle NMPC implementation][nmpc] and [header][nmpc-header].
- [Cascaded NMPC–MRAC implementation][hybrid] and [header][hybrid-header].
- [NMPC theory and MRAC augmentation](Nonlinear-Model-Predictive-Control).
- [Outer-loop architecture](MRAC-Outer-Loop) and [inner-loop architecture](MRAC-Inner-Loop).

## Technical details

[C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference) · [Configuration reference](Configuration-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[nmpc]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp
[nmpc-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.hpp
[hybrid]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp
[hybrid-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.hpp
