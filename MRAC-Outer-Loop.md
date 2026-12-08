# MRAC outer loop: from a trajectory to a force request

The outer loop controls translation. It compares the UAV's position and velocity with a dynamical reference, combines a baseline force with adaptive feedback, and sends the resulting inertial force request to the thrust/attitude command generator.

Start with the [UAV Control System Architecture](UAV-Control-System-Architecture) overview. The adaptive-law foundations are in [Classical and robust MRAC](Classical-and-Robust-MRAC); the receiving rotational loop is described in [MRAC inner loop](MRAC-Inner-Loop).

## Standalone QRBP position loop

At time $t$, the three QRBP `pid_*` controllers read user position $p_u(t)$, velocity $v_u(t)$, and acceleration $a_u(t)$ in NED coordinates. For measured position $p(t)$ and velocity $v(t)$, define $e_{p,u}=p-p_u$, $e_{v,u}=v-v_u$ and $\dot z_u=e_{p,u}$. With prescribed mass $m_0$, fixed $3\times3$ gain matrices $K_p,K_i,K_d$, gravity magnitude $g$, and NED down-axis unit vector $e_3$, the force request is

$$
\mu=m_0\bigl(-K_pe_{p,u}-K_iz_u-K_de_{v,u}+a_u\bigr)-m_0g e_3.
$$

In `compute_translational_control_in_I()`, the quantity in parentheses times $m_0$ is `mu_tran_baseline`. The code subtracts weight to form `mu_tran_I`, the force passed to the thrust/attitude calculation. At nominal hover with zero errors, zero integral state, and zero commanded acceleration, this gives $\mu=-m_0g e_3$, with collective thrust magnitude $m_0g$. [Omega force](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-omega/pid-omega-qrbp.cpp#L189-L203) · [Quaternion force](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-quaternion/pid-quaternion-qrbp.cpp#L190-L204) · [Geometric force](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-geometric/pid-geometric-qrbp.cpp#L193-L207)

For comparison, in geometric MRAC the corresponding feedback signals are $p-p_m$, $v-v_m$, and the integral of $p-p_m$. Feedforward uses the reference-model acceleration $\dot v_m$. The adaptive force is added after this baseline is formed. Setting the adaptive contribution to zero still leaves the reference model in the loop, so the resulting command can differ from the direct user-trajectory PID command. [QRBP model and PID baseline](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-geometric/mrac-geometric-qrbp.cpp#L298-L324) · [Adaptive force sum](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-geometric/mrac-geometric-qrbp.cpp#L394-L400)

## Inputs, output, and evolving states

| Item | Meaning |
|---|---|
| Trajectory inputs | Requested NED position $p_u$, velocity $v_u$, and acceleration $a_u$. |
| Feedback | NED position $p$ and velocity $v$; attitude is also needed by implementations with body-coordinate regressors. |
| Adaptive plant state | $x_o=\operatorname{col}(p,v)\in\mathbb R^6$. |
| Reference-model state | $x_m=\operatorname{col}(p_m,v_m)\in\mathbb R^6$. |
| Tracking error | $e_o=x_o-x_m=\operatorname{col}(e_p,e_v)$. |
| Output | Desired propulsive force $\mu\in\mathbb R^3$ in NED coordinates, in newtons. |
| Controller memory | Reference states, adaptive matrices, and any configured integrals or command-filter states. |

The output is a force request, not a position command, acceleration measurement, or vector of motor commands. The downstream conversion also uses the heading $\psi_u$.

```mermaid
flowchart TD
    USER["Position, velocity, acceleration"] --> REF["Translational reference model"]
    REF -->|"Reference state"| ERR["Plant-to-model error"]
    X["Measured position and velocity"] --> ERR
    REF --> BASE["Baseline force"]
    ERR --> BASE
    ERR --> AD["Adaptive force and gain updates"]
    X --> AD
    BASE -->|"Known baseline signal"| AD
    BASE --> SUM["Combined force"]
    AD --> SUM
    SUM --> CMD["Thrust and attitude commands"]
```

The NMPC variant replaces the baseline block with a predictive optimizer and also uses its accepted local plan to drive the reference model. See [NMPC control architecture](NMPC-Control-Architecture).

## Translational dynamics and the virtual input

The rigid-body force balance is

$$
\dot p=v,\qquad
m\dot v=mg e_3-TR e_3+F_D+d_f.
$$

With $\delta_f=-TR e_3-\mu$, the same dynamics become

$$
\dot v=ge_3+\frac{1}{m}(\mu+F_D+d_f+\delta_f).
$$

This equation explains the outer/inner separation: the outer loop designs $\mu$, while the attitude loop and actuators determine $\delta_f$. There is no assumption that a quadcopter can independently apply three inertial forces without changing its attitude.

For the drag-only model in the NMPC–MRAC manuscript under review, define

$$
A_o=\begin{bmatrix}0&I\\0&0\end{bmatrix},\qquad
B_o=\begin{bmatrix}0\\I\end{bmatrix},\qquad
\Lambda_o=\frac{1}{m}I.
$$

With an available wind estimate $\widehat w$ and mode-dependent drag coefficient $d_i\geq0$,

$$
\Phi_{o,i}=\begin{bmatrix}1\\\lVert v-\widehat w\rVert(v-\widehat w)\end{bmatrix},
\qquad
\Theta_{o,i}^{\top}=\begin{bmatrix}mg e_3&-d_i I\end{bmatrix},
$$

$$
\dot x_o=A_o x_o+B_o\Lambda_o
\bigl[\mu+\Theta_{o,i}^{\top}\Phi_{o,i}\bigr]+\xi_{o,i}.
$$

The residual $\xi_{o,i}$ includes force-realization error, disturbances, and the drag error caused by imperfect wind information. Set $\widehat w=0$ when that is the selected controller assumption; unmeasured wind is not a known regressor. This reduction is a model for the adaptive design, not a claim that every simulated aerodynamic force has this form.

QUADM `mrac_omega` and `mrac_geometric` use a body-velocity drag feature in their ordinary controller organization. QUADM `nmpc_hybrid` uses the constant-plus-relative-speed feature above. Regressor definitions, ordering, and adaptive matrix sizes belong to the selected implementation.

## The user path and the reference model

The position error has two components:

$$
p-p_u=e_p+(p_m-p_u).
$$

The adaptive law responds to the plant-to-model error $e_o$. The reference-model design controls how $p_m$ follows the user path or the nominal plan supplied by NMPC.

### Ordinary QUADM MRAC reference model

The `mrac_omega` and `mrac_geometric` translational organization uses nominal mass $m_0$ and

$$
\dot x_m=A_mx_m+B_mr_o,
\qquad
A_m=\begin{bmatrix}0&I\\-K_{p,m}&-K_{d,m}\end{bmatrix},
\qquad
B_m=\begin{bmatrix}0\\I/m_0\end{bmatrix},
$$

$$
\dot z_m=p_m-p_u,\qquad
r_o=m_0\bigl(-K_{i,m}z_m+K_{p,m}p_u+K_{d,m}v_u+a_u\bigr).
$$

Thus the reference-model command $r_o$ is force-scaled. If $K_{i,m}=0$ and the path derivatives are consistent, the model-to-user error satisfies

$$
\ddot{(p_m-p_u)}+K_{d,m}\dot{(p_m-p_u)}+K_{p,m}(p_m-p_u)=0.
$$

With integral feedback enabled, the augmented reference dynamics include $z_m$. For an uncoupled axis their characteristic polynomial is

$$
s^3+k_{d,m}s^2+k_{p,m}s+k_{i,m}.
$$

Positive gains with $k_{d,m}k_{p,m}>k_{i,m}$ give the usual scalar Hurwitz condition. For coupled matrices, assess the full augmented system. The reference model's integral gains therefore need their own stability check.

The two integral states have different physical meanings. The reference-model integrator accumulates $p_m-p_u$ and shapes the trajectory $p_m$. The baseline integrator accumulates $p-p_m$ and changes the requested plant force. The standalone QRBP controller has a single translational error integral, driven directly by $p-p_u$.

### Reference model in the NMPC–MRAC construction

Formulation 2 uses another normalization:

$$
A_m=\begin{bmatrix}0&I\\-K_p&-K_v\end{bmatrix},\qquad
B_m=\begin{bmatrix}0\\K_p\end{bmatrix},
\qquad
r_o=p_d+K_p^{-1}(K_vv_d+a_d).
$$

Here $r_o$ is position-scaled, and $(p_d,v_d,a_d)$ denotes the trajectory driving this reference model. In QUADM `nmpc_hybrid`, it is the short nominal plan reconstructed from the latest outer NMPC solution. It is not simply the current user position. See [the NMPC reference-model interface](NMPC-Control-Architecture#how-the-outer-plan-drives-the-mrac-reference).

Both constructions define stable target dynamics under their respective design conditions. Their commands and gain matrices use different normalizations; keep each set together when configuring or comparing controllers.

## Baseline force and adaptive augmentation

The combined force is

$$
\mu=\mu_{\mathrm{BL}}+\mu_{\mathrm{ad}}.
$$

For the ordinary QUADM translational baseline, let $\dot z_p=e_p$. Then

$$
\mu_{\mathrm{BL}}
=m_0\bigl(-K_pe_p-K_de_v-K_iz_p+\dot v_m\bigr)-m_0g e_3.
$$

The proportional, derivative, and integral terms correct plant-to-model error; $\dot v_m$ supplies reference acceleration; and $-m_0g e_3$ compensates nominal weight. At a level nominal hover with zero errors, this becomes an upward force $\mu_{\mathrm{BL}}=-m_0g e_3$.

The baseline-augmentation form used in `mrac_omega` and `nmpc_hybrid` is

$$
\mu_{\mathrm{ad}}
=\widehat K_x^\top x_o+\widehat K_r^\top r_o
-\widehat\Theta_b^\top\Phi_b.
$$

The augmented regressor $\Phi_b$ contains the known baseline and the selected uncertainty features. For example, the manuscript uses $\Phi_b=\operatorname{col}(\Phi_o,\mu_{\mathrm{BL}})$; the ordinary `mrac_omega` implementation stores the baseline block first. Matrix blocks must follow that ordering.

Including the baseline in the regressor lets MRAC augment a known controller without requiring its internal design to be repeated in the adaptive derivation. Zero adaptive matrices initially give the baseline-only command. Adaptive matrices are subsequently driven by $e_o$; a small user-path error alone does not determine their update.

For $e_o=x_o-x_m$, the classical cancellation laws have the signs

$$
\dot{\widehat K}_x=-\Gamma_xx_o e_o^\top P_oB_o,\qquad
\dot{\widehat K}_r=-\Gamma_rr_o e_o^\top P_oB_o,\qquad
\dot{\widehat\Theta}_b=+\Gamma_\Theta\Phi_b e_o^\top P_oB_o,
$$

where $A_m^\top P_o+P_oA_m=-Q_o$, $Q_o\succ0$. These are the **unmodified design equations**. Robust implementations apply their configured adaptive-update operators. See [Classical and robust MRAC](Classical-and-Robust-MRAC) for projection, dead zones, leakage modifications, and their hypotheses; [Formulation 2](Hybrid-MRAC-Formulation-2) gives the weighted-projection formulation used in the NMPC analysis.

## From force to thrust and attitude

For a nonzero force and a geometric command generator,

$$
T_c=\lVert\mu\rVert,\qquad b_{3d}=-\frac{\mu}{\lVert\mu\rVert},\qquad
c_1=\begin{bmatrix}\cos\psi_u\\\sin\psi_u\\0\end{bmatrix},
$$

$$
b_{2d}=\frac{b_{3d}\times c_1}{\lVert b_{3d}\times c_1\rVert},\qquad
b_{1d}=b_{2d}\times b_{3d},\qquad
R_d=\begin{bmatrix}b_{1d}&b_{2d}&b_{3d}\end{bmatrix}.
$$

The desired attitude satisfies $-T_cR_de_3=\mu$. The heading vector selects the first body axis through a projection onto the plane perpendicular to $b_{3d}$; at nonzero tilt, its resulting horizontal azimuth need not equal $\psi_u$ exactly.

The map requires nonzero force and $b_{3d}\times c_1\neq0$. Choose commands in the intended operating envelope. An Euler-attitude implementation such as `mrac_omega` instead constructs desired roll and pitch and uses filtered derivatives with its Euler/body-rate transformation.

QUADM `mrac_geometric` uses the combined force direction and a filtered derivative estimate. QUADM `nmpc_hybrid` uses the **filtered force direction** for $R_d$, while retaining $T_c=\lVert\mu\rVert$ from the unfiltered combined force. This command shaping contributes to $\delta_f$ even if the vehicle follows the shaped attitude exactly. See [MRAC inner loop](MRAC-Inner-Loop#command-smoothing-and-angular-rates).

## Hybrid and constrained outer loops

The tailsitter hybrid controller and QUADM NMPC–MRAC controller can reset their translational reference state. The physical position and velocity do not jump merely because the reference changes. The resulting change in $p-p_m$ must be interpreted alongside the continuous physical error $p-p_u$.

- [Formulation 2](Hybrid-MRAC-Formulation-2) explains contraction resets and the formulation used with NMPC. QUADM `nmpc_hybrid` applies an outer reference reset using a position-error threshold and a dwell condition.
- [Formulation 1](Hybrid-MRAC-Formulation-1) explains the distinct energy-history/series construction associated with tailsitter `mrac_hybrid`.
- [Constrained MRAC](Constrained-MRAC) explains tracking-error envelopes. Such an envelope bounds $x_o-x_m$ under its assumptions; it does not automatically impose motor, tilt, or absolute-position limits.
- [Two-layer MRAC](Two-Layer-MRAC) explains additional transient-error dynamics that can be incorporated into an adaptive loop. The outer/inner cascade alone is not two-layer MRAC.

The tailsitter geometric and hybrid controllers also include translational PID feedback in their force baselines and subtract an estimated aerodynamic force. The QRBP longitudinal/lateral MRAC instead computes its longitudinal and lateral PID force baselines in separate channels. Use the error definitions and force mappings in those implementations when tracing their commands. [Tailsitter geometric](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-geometric/mrac-geometric-tailsitter.cpp#L376-L400) · [Tailsitter hybrid](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-hybrid/mrac-hybrid-tailsitter.cpp#L418-L443) · [QRBP longitudinal](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-long-lat/mrac-long-lat-qrbp.cpp#L591-L624) · [QRBP lateral](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-long-lat/mrac-long-lat-qrbp.cpp#L980-L1015)

## Using the outer-loop logs

| Observation | Signals to compare |
|---|---|
| Vehicle follows the reference model but lags the user path. | $p-p_m$ versus $p_m-p_u$; reference gains and the path or nominal plan driving the model. |
| Force command changes sharply but motion responds slowly. | $\mu$, desired/actual attitude, collective thrust, and motor saturation. |
| Small tracking error accompanies a large adaptive force. | Baseline/adaptive force separately, adaptive matrices, regressors, and nominal model mismatch. |
| A hybrid reset appears to remove position error instantly. | Reference states and event timestamps alongside physical position and user-path error. |
| A run improves after larger adaptation gains. | Transients, actuator activity, integration step, and robustness settings as well as position error. |

Use the selected run's log headers to identify these quantities; availability varies by controller. Preserve the trajectory, physical model, controller gains, and run timing when comparing designs. See [Reading and Preserving Simulation Results](Reading-and-Preserving-Simulation-Results).

## References and implementation map

Andrea L’Afflitto, *Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques*: Chapter 3 for direct MRAC and baseline augmentation; Chapter 4 for robustness; Chapter 6 for constraints; and Chapter 9 for hybrid designs. The drag-only UAV reduction and predictive-baseline interconnection are from Sections IV-A–IV-C of the NMPC–MRAC manuscript under review. Full citations appear in [Reading material](Reading-Material).

| Implementation | Relevant computations |
|---|---|
| [QUADM `mrac_omega`][omega] | `compute_translational_control_in_I()`; `compute_outer_loop_regressor()`; `compute_u1_eta_d()`. |
| [QUADM `mrac_geometric`][geometric] | `compute_translational_control_in_I()`; `compute_translational_control_rate()`; `compute_u1_R_d()`. |
| [QUADM `nmpc_hybrid`][nmpc-hybrid] | `compute_outer_nmpc()`; `compute_translational_control_in_I()`; `compute_hybrid_reference_reset()`. |

For the force-command derivative and its tuning tradeoffs, see [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators) and [Differentiators in the control architecture](Differentiators-in-the-Control-Architecture).

## Technical details

[C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference) · [Assets reference](Assets-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[omega]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-omega/mrac-omega-quadm.cpp
[geometric]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp
[nmpc-hybrid]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp
