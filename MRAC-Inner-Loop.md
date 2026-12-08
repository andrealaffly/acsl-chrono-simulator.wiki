# MRAC inner loop: attitude, angular rate, and moments

The inner loop orients the UAV so that its thrust follows the force requested by the outer loop. Attitude feedback generates corrective rotational motion, an angular-velocity reference model supplies the adaptive target, and the controller commands body moments. Motor allocation combines those moments with collective thrust.

Read the [architecture overview](UAV-Control-System-Architecture) and [MRAC outer loop](MRAC-Outer-Loop) for the incoming signals. [Classical and robust MRAC](Classical-and-Robust-MRAC) provides the reference-model and adaptive-update derivations.

## Standalone QRBP attitude feedback

All three standalone controllers compare measured body angular velocity $\omega$ with their generated rate command $\omega_d$. Write $e_{\omega,d}=\omega-\omega_d$. The attitude coordinates and the presence of an attitude-error integral determine the rotational feedback law.

| Selection | Attitude signal in the proportional term | Integral in the moment command |
|---|---|---|
| `pid_omega` | Euler-angle error $e_\eta=\eta-\eta_d$, using the continuous yaw-error convention | $\dot z_\eta=e_\eta$ |
| `pid_quaternion` | `q_e_vec`, the vector part of the implementation’s normalized, sign-processed quaternion error | None |
| `pid_geometric` | `Xi_e`, a weighted rotation-matrix error computed from $R_d^\top R$ | None |

For `pid_omega`, let $J_0$ be the prescribed inertia and $\alpha_d$ the angular-acceleration command obtained by filtering desired body rates. The code requests

$$
\tau_c=J_0\bigl(-K_p e_\eta-K_i z_\eta-K_d e_{\omega,d}+\alpha_d\bigr)
       +\omega\times(J_0\omega).
$$

The derivative channel uses measured body rate and the generated desired body rate. The integral channel uses Euler-angle error. The quaternion and geometric variants use the feedback moment $-J_0(K_p e_A+K_d e_{\omega,d})$, where $e_A$ is the attitude signal in the table. Each then supplies its own feedforward and rigid-body compensation terms. All three pass collective thrust and the resulting moments to motor allocation. [Euler PID and allocation](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-omega/pid-omega-qrbp.cpp#L258-L301) · [Quaternion error and PD](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-quaternion/pid-quaternion-qrbp.cpp#L343-L389) · [Geometric error and PD](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-geometric/pid-geometric-qrbp.cpp#L308-L342)

## The rotational signal path

```mermaid
flowchart TD
    F["Outer force and heading"] --> CMD["Attitude and rate command generator"]
    CMD -->|"Attitude target"| ATT["Attitude feedback"]
    CMD -->|"Desired angular motion"| REF["Angular-rate reference model"]
    ATT --> TOR["Baseline and adaptive moments"]
    REF -->|"Reference rate"| TOR
    STATE["Measured attitude and body rate"] --> ATT
    STATE --> TOR
    TOR -->|"Body moment request"| MIX["Allocation with collective thrust"]
    MIX --> UAV["Actuators and UAV"]
    UAV --> STATE
```

This diagram shows the ordinary adaptive cascade. In NMPC–MRAC, attitude feedback also enters the rate-reference command, and the inner NMPC supplies the baseline moment. The detailed routing is described below and in [NMPC control architecture](NMPC-Control-Architecture).

| Signal | Role |
|---|---|
| $R_d$ | Desired body-to-NED rotation constructed from force and heading. |
| $R$ | Actual body-to-NED rotation supplied to the controller. |
| $\Omega_d$ | Desired angular velocity expressed in the desired body frame. |
| $\omega_d=R^\top R_d\Omega_d$ | Desired angular velocity expressed in the actual body frame. |
| $\omega$ | Actual body angular velocity. |
| $\omega_m$ | Angular-velocity reference-model state. |
| $e_\omega=\omega-\omega_m$ | Plant-to-model rate error that drives adaptation. |
| $\tau_c$ | Requested body moment, in N·m. |

The commanded rate and the reference-model rate are distinct. A reference-model command that enters $\dot\omega_m$ can have acceleration units even when its source-code name contains `omega_cmd`.

## Rotational dynamics and the adaptive state

For realized body moment $\tau$,

$$
\dot R=R\omega^\times,\qquad
J\dot\omega=\tau-\omega\times(J\omega)+d_\tau.
$$

The adaptive plant state is usually the **three-component angular velocity**, not the nine entries of $R$ and not the Euler angles. Attitude remains part of the nonlinear feedback interconnection.

For diagonal inertia $J=\operatorname{diag}(J_x,J_y,J_z)$, define

$$
\Phi_i=\begin{bmatrix}\omega_y\omega_z\\\omega_x\omega_z\\\omega_x\omega_y\end{bmatrix},
\qquad
\Theta_i^\top=\operatorname{diag}(J_y-J_z,J_z-J_x,J_x-J_y).
$$

Then $\Theta_i^\top\Phi_i=-\omega\times(J\omega)$ and the rate dynamics take the MRAC form

$$
\dot\omega=\Lambda_i\bigl[\tau_c+\Theta_i^\top\Phi_i\bigr]+\xi_i,
\qquad \Lambda_i=J^{-1},
$$

$$
\xi_i=J^{-1}(d_\tau+\delta_\tau),\qquad \delta_\tau=\tau-\tau_c.
$$

The diagonal example explains why products of angular-rate components appear in the regressors. The NMPC–MRAC manuscript permits an $xz$ product of inertia. Its implementation uses four features,

$$
\Phi_i=\operatorname{col}
(\omega_x\omega_y,\omega_x\omega_z,\omega_y\omega_z,
\omega_z^2-\omega_x^2).
$$

For the positive-diagonal-effectiveness analysis of Formulation 2, the off-diagonal part of $J^{-1}$ is retained in a residual. Its bound depends on bounded rates and torque. See [the UAV application in the NMPC fundamentals](Nonlinear-Model-Predictive-Control) and the manuscript mapping in [Reading material](Reading-Material). A general unknown full inertia inverse should not simply be labeled a diagonal input-effectiveness matrix.

## Command smoothing and angular rates

For a smooth desired attitude,

$$
\Omega_d=(R_d^\top\dot R_d)^\vee,
\qquad
\omega_d=R^\top R_d\Omega_d,
$$

where $(\cdot)^\vee$ extracts the vector associated with a skew-symmetric matrix. The coordinate transformation is needed before subtracting a desired rate from the measured body rate.

The force-to-attitude map inherits variations in the force request. The QUADM geometric MRAC implementation uses a fixed force-derivative filter and a further rate-derivative filter for rotational feedforward. The NMPC–MRAC implementation generates $R_d$ from a low-pass force output, with a derivative from the same filter, because its held baseline force changes at optimizer updates.

Tailsitter geometric controllers also provide an adaptive force differentiator. Its selection, startup interval, and relationship to the rate filters are detailed in [Differentiators in the control architecture](Differentiators-in-the-Control-Architecture); its mathematical foundations are in [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators).

Filtering changes the command seen by the attitude loop and introduces lag. Its settings therefore affect both rotational tracking and the force-realization error seen by the outer loop. Numerical differentiation of a held force at an update would produce an impulse-like rate request rather than a meaningful smooth attitude trajectory.

In `mrac_omega`, the command generator produces desired roll and pitch, combines them with user yaw, filters angle derivatives, and maps Euler rates to body rates using the implementation's attitude-dependent Jacobian. Body angular velocity is not generally equal to $\operatorname{col}(\dot\phi,\dot\theta,\dot\psi)$. See [Euler angle derivatives and body rates](Coordinate-Frames-Units-and-Timing#euler-angle-derivatives-and-body-rates).

## Attitude feedback and rate reference models

### Euler-attitude MRAC

QUADM `mrac_omega` forms attitude error $e_\eta=\eta-\eta_d$, with a continuous yaw-error convention. It separately forms

$$
e_\omega=\omega-\omega_m,\qquad e_{m,d}=\omega_m-\omega_d.
$$

The angular-rate reference has the structure

$$
\dot z_\omega=e_{m,d},\qquad
r_i=K_{\omega,m}\omega_d-K_{I,\omega}z_\omega+a_d,
$$

$$
\dot\omega_m=-K_{\omega,m}\omega_m+r_i,
$$

where $a_d$ is the desired-rate derivative signal generated by the filters. The reference model smooths/shapes the rate target while the baseline retains direct attitude feedback.

With $\dot z_\eta=e_\eta$ and nominal inertia $J_0$, the baseline in this implementation is

$$
\tau_{\mathrm{BL}}
=J_0\bigl(-K_{p,\eta}e_\eta-K_{d,\omega}e_\omega
-K_{i,\eta}z_\eta+\dot\omega_m\bigr)
+\omega\times(J_0\omega).
$$

The gyroscopic term compensates nominal rotational coupling. Both standalone QRBP `pid_omega` and QUADM `mrac_omega` use Euler-angle PID feedback. In the MRAC moment baseline, damping uses $\omega-\omega_m$ and feedforward uses $\dot\omega_m$. In the standalone law above, damping uses $\omega-\omega_d$ and feedforward uses $\alpha_d$. [QUADM Euler baseline](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-omega/mrac-omega-quadm.cpp#L472-L497)

### Geometric-attitude MRAC

QUADM `mrac_geometric` computes a weighted attitude error $\Xi_e$ from $R_d^\top R$. Its moment baseline contains geometric PD feedback $-J_0[K_p\Xi_e+K_d(\omega-\omega_m)]$ and a separate feedforward term. The rate-reference command has its own integral of $\omega_m-\omega_d$, which shapes the reference-model rate $\omega_m$. MRAC adds its adaptive moment to this baseline. [Reference-model integral and PD baseline](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L519-L543) · [Applied moment sum](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L614-L622)

This removes Euler-coordinate singularities from the attitude representation. It does not imply a global convergence guarantee for every attitude and gain choice. The nonlinear attitude error and command-generation domain remain part of the design.

### Rate reference in NMPC–MRAC

Formulation 2 uses

$$
e_R=\tfrac12(R_d^\top R-R^\top R_d)^\vee,
\qquad
\omega_c=R^\top R_d\Omega_d-k_Re_R,
$$

$$
r_i=K_\omega\omega_c,\qquad
\dot\omega_m=-K_\omega\omega_m+r_i.
$$

Attitude error therefore changes the rate target, and the inner NMPC supplies the baseline torque. This is the routing implemented by QUADM `nmpc_hybrid`.

The vector $e_R$ is dimensionless and locally behaves like a small rotation error. It is not a globally unique angle vector; in particular, it can vanish at relative rotations of $180^\circ$. Bounded $\omega-\omega_m$ alone does not prove that $R$ converges to $R_d$.

## Adaptive moment generation

The adaptive moment augments the chosen baseline:

$$
\tau_c=\tau_{\mathrm{BL}}+\tau_{\mathrm{ad}},
$$

$$
\tau_{\mathrm{ad}}
=\widehat K_{x,i}^{\top}\omega
+\widehat K_{r,i}^{\top}r_i
-\widehat\Theta_{b,i}^{\top}\Phi_{b,i}.
$$

The augmented regressor contains the rotational uncertainty features and the known baseline moment. The implementation's block ordering must match its adaptive matrices.

The rate error $e_\omega$ drives adaptation through $e_\omega^\top P_iB_i$, with $B_i=I$ for the rate model. Attitude error affects adaptation indirectly through the command and baseline; it is not substituted for the rate error in this MRAC model.

For example, a nominal zero-disturbance adaptive design with $A_{m,i}=-K_\omega$ uses $P_i\succ0$ solving

$$
A_{m,i}^\top P_i+P_iA_{m,i}=-Q_i,\qquad Q_i\succ0.
$$

The adaptive-law signs, robust modifications, and projection hypotheses follow [Classical and robust MRAC](Classical-and-Robust-MRAC). The hybrid design with projection is detailed in [Formulation 2](Hybrid-MRAC-Formulation-2).

## Combining moments with thrust

The outer-loop command generator supplies $T_c$; the rotational loop supplies $\tau_c$. For QUADM, the mixer maps the four-component request to four rotor thrusts:

$$
u_c=\begin{bmatrix}T_c\\\tau_c\end{bmatrix},\qquad
f_{\mathrm{req}}=M_{\mathrm{mix}}u_c.
$$

The per-motor path then limits and converts each request:

$$
f_{\mathrm{lim},j}=\min(f_{\max,j},\max(f_{\min,j},f_{\mathrm{req},j})),
\qquad
c_j=\mathcal C_j(f_{\mathrm{lim},j}).
$$

Here $\mathcal C_j$ is the controller's thrust-to-command calibration. The actuator model converts normalized commands into physical forces and reaction moments using its own parameters. The ordinary motor interface and the optional direct thrust/moment interface are described in [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems#7-from-a-control-request-to-physical-forces).

Collective thrust and moments compete for the same rotor authority. Near maximum collective thrust, there may be little room to increase one motor further to create a roll or pitch moment. Limiting the individual rotor requests can change both the collective thrust and the moment actually realized.

For that reason, parameter projection, nominal NMPC torque limits, and motor saturation serve different purposes. Projection bounds adaptive parameters under its conditions. Motor limits bound individual actuator requests. The tracking-envelope design in [Constrained MRAC](Constrained-MRAC) requires its own interconnection assumptions; it is not established by clipping the rotor thrusts.

## Variants and events

| Variant | What changes in the rotational architecture |
|---|---|
| QRBP, QUADM, X8 `mrac_omega` | Euler PID baseline, a body-rate reference model, and adaptive moments. QRBP `mrac_observer` also uses this baseline. |
| QRBP, QUADM, X8, tailsitter `mrac_geometric` | Geometric PD moment baseline, a body-rate reference model, and adaptive moments. |
| `mrac_geometric_na_ebci` | Adds a configurable non-adaptive error-bounding input to the adaptive rotational controller. |
| Tailsitter `mrac_hybrid` | Retains geometric rotational control while its translational reference model uses [Formulation 1](Hybrid-MRAC-Formulation-1). |
| QUADM `nmpc_hybrid` | Replaces the baseline moment with a held NMPC output and uses attitude-corrected rate-reference commands. Its implemented reference reset is translational. |

In the general Formulation 2 framework, a notified physical event can require synchronized resets in both adaptive reference models. That general construction should be distinguished from the translational-only reference events in these particular controller selections. See [Hybrid MRAC: Formulations 1 and 2](Hybrid-MRAC).

## Reading rotational performance

Plot attitude tracking, $\omega-\omega_m$, and $\omega_m-\omega_d$ separately. Also inspect baseline/adaptive moments, collective thrust, requested/limited rotor thrusts, and filter transients. A small rate-model error can coexist with a poorly chosen attitude target or a lagging rate reference.

When tuning the cascade, first establish acceptable rotational tracking and actuator use for the intended envelope, then increase translational demands while monitoring attitude lag and saturation. A faster inner response is a useful design aim, but no universal bandwidth ratio replaces checking the coupled system. Use [Controller Parameters and Gain Tuning](Controller-Parameters-and-Gain-Tuning) for repeatable comparisons.

## References and implementation map

Andrea L’Afflitto's *Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques*, Chapters 3 and 4, supplies the direct/robust MRAC foundations; Chapters 6 and 9 cover constrained and hybrid extensions. Sections IV-A–IV-C of the NMPC–MRAC manuscript under review give the rigid-body reduction, rate-reference construction, and predictive baseline. See [Reading material](Reading-Material).

| Implementation | Relevant computations |
|---|---|
| [QUADM `mrac_omega`][omega] | `compute_u1_eta_d()`; `compute_rotational_control()`; `compute_normalized_thrusts()`. |
| [QUADM `mrac_geometric`][geometric] | `compute_u1_R_d()`; `compute_rotational_control()`; `compute_normalized_thrusts()`. |
| [QUADM `nmpc_hybrid`][nmpc-hybrid] | `compute_inner_reference_horizon()`; `compute_inner_nmpc()`; `compute_rotational_control()`; `inner_clamp_torque()`. |

The alternative QUADM inner loop constructs a virtual angular velocity directly from the attitude error and the desired rate. Its optional barrier acts on the difference between measured and virtual angular velocity. See [Adaptive backstepping on the QUADM](QUADM-Adaptive-Backstepping-Architecture) and [Adaptive backstepping and constrained adaptive backstepping](Adaptive-Backstepping).

## Technical details## Technical details

[C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference) · [Assets reference](Assets-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[omega]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-omega/mrac-omega-quadm.cpp
[geometric]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp
[nmpc-hybrid]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp
