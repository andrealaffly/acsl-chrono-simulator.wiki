# Differentiators in the control architecture

The outer loop requests a force; the inner loop must turn the vehicle so that its thrust follows that force. A differentiator helps construct the **angular motion required by a changing force direction**. In some controllers this is a fixed linear filter. In the tailsitter controllers, a model-reference adaptive differentiator is also implemented and can be selected through the gains file.

This page explains where those signals enter the simulator. Start with the [UAV control architecture](UAV-Control-System-Architecture), [MRAC outer loop](MRAC-Outer-Loop), and [MRAC inner loop](MRAC-Inner-Loop). For the underlying differentiation problem, observer interpretation, and assumptions, read [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators), within [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation). Bibliographic guidance is collected in [Reading material](Reading-Material).

The source links for the standalone QRBP controllers below are linked to [`a7cf465e7868`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/a7cf465e78686add91bbebc5457bde4476af0fa6). The previously documented MRAC filter selections and shipped gains are pinned to [`1d7f4ce50a54`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56).

## 1. What the differentiator contributes

Consider a vehicle hovering and then accelerating sideways. The outer loop changes its requested force $\mu$. The force direction determines the desired tilt, while the rate at which that direction changes determines a desired angular velocity. The inner loop uses this angular-motion command together with attitude feedback to generate moments.

Three operations should therefore be distinguished:

| Operation | Input and result | Purpose |
|---|---|---|
| Force-to-attitude conversion | Force and heading determine thrust magnitude and desired attitude. | Point the thrust in the requested direction. |
| Differentiation | A force or attitude signal supplies an estimate of its time derivative. | Construct angular-rate and, where required, acceleration feedforward. |
| Force smoothing | A force request supplies a filtered force signal. | Shape the attitude command itself when force updates are abrupt. |

The differentiator is **part of the command generator between the loops**; it is not the entire interconnection. It also does not replace the angular-rate reference model used by MRAC. That model generates $\omega_m$, the target for adaptive rate tracking, whereas the command generator supplies the desired angular motion that drives the model.

```mermaid
flowchart TD
    MU["Outer-loop force"] --> T["Thrust magnitude"]
    MU --> D["Force differentiator"]
    MU --> G["Attitude geometry"]
    H["Heading and heading rate"] --> G
    D -->|"Force derivative estimate"| G
    G -->|"Desired attitude and rate"| IN["Inner-loop control"]
    T --> MIX["Motor allocation"]
    IN -->|"Body moments"| MIX
```

This diagram shows the direct-force geometric path. The NMPC–MRAC variant inserts force smoothing before the attitude geometry, as explained below. The Euler-angle path differentiates the generated angle commands instead.

### Derivative feedback in the QRBP PID and PD controllers

In the outer loop, $-K_d(v-v_u)$ uses measured velocity and trajectory velocity directly. In the inner loop, $-K_d(\omega-\omega_d)$ uses measured body rate and the desired rate produced by the command generator. The fixed filters act on **commands** to construct desired angular motion. This is why even the rotational PD controllers carry filter states while having no attitude-error integrator. See [standalone QRBP attitude feedback](MRAC-Inner-Loop#standalone-qrbp-attitude-feedback).

## 2. Force geometry and the need for a derivative

Use the notation of the architecture overview: $R$ maps actual body coordinates into the inertial NED frame, $R_d$ maps desired body coordinates into that frame, and positive collective thrust acts along the negative body third axis. For nonzero requested force,

$$
T_c=\lVert\mu\rVert,\qquad
b_{3d}=-\frac{\mu}{\lVert\mu\rVert}.
$$

The desired third body axis $b_{3d}=R_de_3$ determines the thrust direction. For a differentiable force, its exact derivative is

$$
\dot b_{3d}
=-\frac{1}{\lVert\mu\rVert}
\left(I-b_{3d}b_{3d}^{\top}\right)\dot\mu.
$$

The projection $I-b_{3d}b_{3d}^{\top}$ removes the part of $\dot\mu$ parallel to the force. Increasing thrust along an unchanged direction need not rotate the vehicle. Changing the force direction does.

The other two axes depend on the heading convention. QUADM geometric MRAC uses

$$
c_1=\operatorname{col}(\cos\psi_u,\sin\psi_u,0),\qquad
b_{2d}=\frac{b_{3d}\times c_1}{\lVert b_{3d}\times c_1\rVert},\qquad
b_{1d}=b_{2d}\times b_{3d}.
$$

The tailsitter geometric implementation instead uses a lateral heading vector,

$$
c_2=\operatorname{col}(-\sin\psi_u,\cos\psi_u,0),\qquad
b_{1d}=\frac{c_2\times b_{3d}}{\lVert c_2\times b_{3d}\rVert},\qquad
b_{2d}=b_{3d}\times b_{1d}.
$$

This choice supports the tailsitter's intended orientation range. Both constructions require nonzero denominators; the lateral-vector construction does not remove every possible geometric degeneracy. Differentiating the selected triad uses the force derivative and the user heading rate $\dot\psi_u$. [QUADM geometry][quad-geometry] · [Tailsitter geometry][tail-geometry].

The implementation substitutes its derivative estimate $\widehat{\dot\mu}$ into these expressions. If $R_d$ is constructed from the unfiltered force, an imperfect derivative estimate means that the computed derivative signal need not equal the exact time derivative of that $R_d$. This distinction matters when interpreting rate feedforward and evaluating differentiation error.

## 3. Desired rates, frames, and acceleration feedforward

For an exactly differentiated desired attitude,

$$
\Omega_d=(R_d^{\top}\dot R_d)^\vee,\qquad
\omega_d=R^{\top}R_d\Omega_d.
$$

Here $\Omega_d$ is expressed in the **desired** body frame and $\omega_d$ in the **actual** body frame. The operator $(\cdot)^\vee$ extracts the vector associated with a skew-symmetric matrix. In the implementation, the computed attitude-derivative signal supplies this calculation. Using the same numerical components in both frames would generally give the wrong rate command.

QUADM and tailsitter geometric MRAC then apply a further fixed differentiating filter to each component of $\omega_d$. Their acceleration feedforward is constructed as

$$
\alpha_d
=\widehat{\frac{d\omega_d}{dt}}+\omega\times\omega_d.
$$

The cross product accounts for the rotating coordinates: with exact derivatives, the expression equals $R^{\top}R_d\dot\Omega_d$. Thus the derivative of the components of a vector in the moving body frame and its angular-acceleration feedforward are distinct quantities. The code uses `omega_dot_d_J` for the filtered component derivatives and `alpha_d` for the corrected result. [QUADM rate/acceleration construction][quad-geometry] · [Tailsitter rate/acceleration construction][tail-geometry].

These signals feed the rotational reference construction and baseline. The measured body rate $\omega$, desired rate $\omega_d$, and reference-model rate $\omega_m$ remain separate. An accurate differentiator alone does not establish accurate attitude tracking or small $\omega-\omega_m$.

## 4. Which implementation uses which mechanism?

| Platform and controller | Signal differentiated or smoothed | Implemented choice and shipped behavior |
|---|---|---|
| QRBP `pid_omega` | Desired roll and pitch, then desired body-rate components. | Fixed filters supply roll/pitch rates. The trajectory supplies yaw rate. The Euler-rate Jacobian yields $\omega_d$, and fixed rate filters supply $\alpha_d$. [Angle and rate filters](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-omega/pid-omega-qrbp.cpp#L206-L255) |
| QRBP `pid_quaternion` | Four components of the thrust-alignment quaternion, then desired body-rate components. | The filtered quaternion derivative is projected onto the tangent space. The code uses it to construct $\omega_d$ and filters the rate components for $\alpha_d$. [Quaternion and rate filters](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-quaternion/pid-quaternion-qrbp.cpp#L242-L298) |
| QRBP `pid_geometric` | Inertial force request, then desired body-rate components. | Force and heading define $R_d$. A fixed force-derivative filter supplies the derivative used to construct $\dot R_d$ and $\omega_d$. Fixed rate filters supply $\alpha_d$. [Force and rate filters](https://github.com/andrealaffly/acsl-chrono-simulator/blob/a7cf465e78686add91bbebc5457bde4476af0fa6/src/sim-uav/sim-platforms/sim-qrbp/controllers/pid-geometric/pid-geometric-qrbp.cpp#L209-L305) |
| QUADM `mrac_geometric` | Outer force, then desired body-rate components. | Fixed linear differentiating filters for both stages. |
| QUADM `backstepping_geometric` | Requested force, then desired angular rate in the desired frame. | Fixed filters supply the two derivatives used by the geometric command generator and moment law. See [Adaptive backstepping on the QUADM](QUADM-Adaptive-Backstepping-Architecture). |
| QUADM `mrac_omega` | Desired roll/pitch, then desired body-rate components. | Fixed angle-derivative filters and fixed rate-derivative filters. |
| Tailsitter `mrac_geometric` | Outer force, then desired body-rate components. | Force derivative can come from a fixed filter or VS 2L MRAD. Shipped `FILTERS.use_filter=false` selects MRAD after the initial four seconds; the rate-derivative stage remains fixed. |
| Tailsitter `mrac_hybrid` | Same force/rate path as its geometric counterpart. | Both force-derivative mechanisms are implemented. Shipped `FILTERS.use_filter=true` selects the fixed force filter. |
| QUADM `nmpc_hybrid` | Combined outer force. | A fixed filter provides both a low-pass force and a derivative output for attitude/rate generation. |
| QRBP `mrac_observer` | Actual attitude in auxiliary MRAD channels; separate translational MRAO channels. | These observation channels run alongside measured-state feedback. The interloop angle-command path still uses fixed filters. |
| QRBP `mrac_long_lat` | Actual Euler-angle signals. | A two-layer MRAD supplies an estimated pitch derivative to the longitudinal inner-loop state. This is a feedback-estimation role. |

Sources: [QUADM geometric][quad-filter], [QUADM omega][quad-omega], [tailsitter geometric selection][tail-select], [tailsitter hybrid selection][hybrid-select], [NMPC–MRAC filter][nmpc-filter], [QRBP observer command path][qrbp-command], [QRBP differentiator][qrbp-diff], and [QRBP longitudinal feedback][longlat-feedback]. Tailsitter defaults: [geometric gains][tail-gains] and [hybrid gains][hybrid-gains].

These are platform-specific implementations. A shared controller-family name does not imply identical differentiators or gains. The full-vehicle QUADM `nmpc` selection also has a different architecture: it optimizes vehicle motion and rotor thrusts jointly rather than using this MRAC outer/inner cascade.

## 5. The tailsitter adaptive differentiator

For the observer update costs in §8.8 of the book, the tuning procedure in §8.9, and the pendulum examples, see [the adaptive-observer reading guide](Fixed-and-Adaptive-Differentiators#computational-cost-tuning-and-further-reading).

`compute_translational_control_rate()` computes both the fixed filter dynamics and the adaptive differentiator dynamics. The adaptive construction is labeled **VS 2L MRAD** in the source: variable-structure, two-layer, model-reference adaptive differentiator. Its measured signal is the outer-loop force, not vehicle position, measured angular velocity, or a direct numerical difference of successive force samples.

The code assembles

$$
z=\begin{bmatrix}\displaystyle\int\mu(\tau)\,d\tau\\\mu\end{bmatrix},
\qquad y=C_dz,
\qquad e_y=y-C_d\widehat z,
\qquad \nu=z-\widehat z-\eta.
$$

Here $\widehat z\in\mathbb R^6$ is the observer state and $\eta$ is the auxiliary transient state. The implementation evolves a reference-model observer with adaptive terms, a variable-structure term, and projected parameter updates. Its force-derivative output is

$$
\widehat{\dot\mu}=\dot{\widehat z}_{4:6}.
$$

In C++ indexing, these are `x_hat_vs_2l_mrad_dot(3)`, `(4)`, and `(5)`. They are derivatives of the force-estimate components, not the first three components of the estimated state. See the [adaptive computations][tail-adaptive] and the theory in [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators).

The observer foundations are developed in Chapter 8 of Andrea L'Afflitto's *Robust Adaptive Systems*, particularly Section 8.5 on two-layer model-reference adaptive observers and Section 8.6.2 on their variable-structure construction. Section 8.9 discusses tuning. These theoretical references explain the design family; the source links above identify the implemented signal, equations, and output selection. See [Reading material](Reading-Material) for the full book citation.

The selection logic is explicit:

| Condition | Force-derivative signal passed downstream |
|---|---|
| `use_filter == true` | Fixed filter output throughout the run. |
| `use_filter == false` and controller time $t<4.0$ s | Fixed filter output. |
| `use_filter == false` and controller time $t\geq4.0$ s | Adaptive differentiator output. |

The adaptive states evolve before the output switch; the switch chooses which computed derivative drives attitude/rate generation. The four-second threshold is a source-code condition in this revision, not a general settling-time guarantee. The two-layer construction is internal to the differentiator and is unrelated to calling translation and rotation the outer and inner loops. [Geometric selection][tail-select] · [Hybrid selection][hybrid-select].

## 6. Why NMPC–MRAC also smooths the force

In QUADM `nmpc_hybrid`, the outer NMPC baseline is held between optimizer updates and combined with adaptive augmentation. Abrupt changes of that force request would otherwise cause abrupt changes of the desired attitude. The fixed filter has two outputs per axis,

$$
\dot\chi_j=A_f\chi_j+B_f\mu_j,\qquad
\mu_{f,j}=C_{\mathrm{LP}}\chi_j,\qquad
d_{f,j}=C_{\mathrm{D}}\chi_j.
$$

The command generator uses $\mu_f$ for the desired force direction and $d_f$ for its derivative calculation. This differs from QUADM geometric MRAC, where the unfiltered force determines the desired attitude and a filter supplies only the derivative estimate. [Filter outputs][nmpc-filter] · [Attitude/rate construction][nmpc-geometry].

The NMPC–MRAC implementation retains the unfiltered magnitude for collective thrust:

$$
T_c=\lVert\mu\rVert,\qquad
b_{3d}=-\frac{\mu_f}{\lVert\mu_f\rVert}.
$$

Consequently, even with exact attitude and thrust realization, the commanded propulsive force is $\lVert\mu\rVert\mu_f/\lVert\mu_f\rVert$, which need not equal $\mu$. Command shaping therefore contributes to the force-realization error seen by the outer loop. The prediction previews, held baselines, and rate-reference routing are described in [NMPC control architecture](NMPC-Control-Architecture).

## 7. Euler commands and QRBP observation channels

QUADM `mrac_omega` obtains desired roll and pitch from the force request, differentiates those angle commands through fixed filters, combines them with the supplied yaw-rate command, and applies the Euler-rate-to-body-rate Jacobian evaluated at the current attitude. Further fixed filters supply its acceleration signal. This path does not differentiate the force directly and does not use the geometric formula for $R_d^{\top}\dot R_d$. [Implementation][quad-omega].

The name QRBP `mrac_observer` requires a separate distinction. Its `observe_outerloop()` computes adaptive translational-observer channels. Its `differentiate_innerloop()` computes MRAD channels from actual unwrapped Euler angles and their integrals. The controller still uses measured state in its feedback law and fixed filters for desired angle/rate command generation. Those auxiliary estimates should not be described as the adaptive bridge between its outer and inner commands. [Observer/differentiator computations][qrbp-observers] · [Execution order][qrbp-run].

QRBP `mrac_long_lat` does use an adaptive derivative estimate in feedback: its longitudinal inner-loop state includes actual pitch and the estimated pitch derivative. Estimating a measured attitude derivative serves a different purpose from estimating the derivative of the outer-loop force. [Differentiator][longlat-diff] · [Feedback use][longlat-feedback].

## 8. Configuration and interpretation

Preserve the selected platform/controller, gains file, initialization, and integration step when comparing differentiation methods. For the tailsitter comparison, retain both the fixed-filter and `DIFFERENTIATOR` blocks: the fixed output supplies the startup interval even when the adaptive output is selected later. The [MATLAB tools reference](MATLAB-Tools-Reference#4-observer-and-differentiator-parameter-tools) explains the offline parameter generators; exporting a parameter block does not install it or select it in a controller.

Inspect the force request, derivative estimate, desired/actual attitude, desired/measured/reference angular rates, and requested/limited motor thrusts together. Around the tailsitter switch, examine derivative and moment transients. When comparing force smoothing, also examine the raw and filtered force directions. Signal availability depends on the selected log schema; see [Simulation logs reference](Simulation-Logs-Reference).

A smaller observer error or smoother derivative trace is useful evidence about that component. It does not alone prove convergence of the derivative estimate, stability of the coupled vehicle, or satisfaction of actuator limits. Those conclusions require the assumptions of the differentiator and controller designs and an analysis of their interconnection. [Reading material](Reading-Material) provides the theoretical references; [Controller parameters and gain tuning](Controller-Parameters-and-Gain-Tuning) describes reproducible experiment comparisons.

[quad-filter]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L407-L423
[quad-geometry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L426-L505
[quad-omega]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-omega/mrac-omega-quadm.cpp#L419-L469
[tail-adaptive]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-geometric/mrac-geometric-tailsitter.cpp#L502-L600
[tail-select]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-geometric/mrac-geometric-tailsitter.cpp#L603-L623
[tail-geometry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-geometric/mrac-geometric-tailsitter.cpp#L626-L706
[hybrid-select]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-hybrid/mrac-hybrid-tailsitter.cpp#L648-L668
[tail-gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/tailsitter/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json#L317-L338
[hybrid-gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/tailsitter/MRAC_HYBRID/gains_MRAC_HYBRID.json#L322-L343
[nmpc-filter]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp#L903-L924
[nmpc-geometry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp#L969-L1023
[qrbp-command]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-observer/mrac-observer-qrbp.cpp#L754-L830
[qrbp-diff]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-observer/mrac-observer-qrbp.cpp#L1175-L1210
[qrbp-observers]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-observer/mrac-observer-qrbp.cpp#L931-L1453
[qrbp-run]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-observer/mrac-observer-qrbp.cpp#L1457-L1488
[longlat-diff]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-long-lat/mrac-long-lat-qrbp.cpp#L510-L585
[longlat-feedback]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-long-lat/mrac-long-lat-qrbp.cpp#L760-L780
