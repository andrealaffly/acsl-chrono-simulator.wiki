# Two-layer MRAC

Two-layer MRAC introduces an additional reference model for the **tracking-error transient**. The ordinary reference model specifies the desired state trajectory. The additional model specifies how the initial mismatch between plant and reference should decay.

**Book reference:** Andrea L’Afflitto, _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_ [B], Chapter 7, “Fast Transients in Adaptive Control,” particularly “Two-Layer Model Reference Adaptive Control.” Robust and constrained variants are developed in the same chapter. See [Reading material](Reading-Material).

For a first reading, use Sections 1, 5, and 7. The derivation in Sections 2–4 uses the sign convention of [Classical and robust MRAC](Classical-and-Robust-MRAC).

## Computational cost, tuning, and further reading

Chapter 7 of *Robust Adaptive Systems* develops the two-layer architecture. **§7.9, “Computational Cost of MRAC Systems with Fast Transients,”** gives the two-layer MRAC count in §7.9.1, the robust and constrained variants in §§7.9.3–7.9.6, and their comparison in §7.9.7. These operation counts help identify the cost of advancing the additional states and adaptive laws.

**§7.10, “Tuning Guidelines,”** separates MRAC (§7.10.1) from backstepping (§7.10.2). For MRAC, tune the corresponding single-layer design first. Then select the transient matrix within the admissible family and assess tracking and control effort as the transient poles change.

For additional reading, Chapter 3 (§§3.6–3.9) covers the underlying single-layer design, Chapter 4 (§4.10) covers robust modifications, and Chapter 6 (§6.7) covers constraint tuning. Section 7.12 gives the chapter’s recommended literature. For a worked comparison with tracking constraints, use the companion pendulum examples. [Two-layer MRAC slides](https://adaptiveexamples.com/downloads/slides/ch07/Lecture07_Slides.pdf) · [Soft tracking constraints](https://adaptiveexamples.com/#ch07/pendulum_soft_constraints) · [Two-layer funnel MRAC](https://adaptiveexamples.com/#ch07/pendulum_funnel).

## 1. Why introduce another reference model?

In classical MRAC, the error equation contains the same $A_{\mathrm{ref}}$ that defines the reference trajectory. Increasing adaptation rates changes the response, but does not independently prescribe a transient model for the tracking error.

Two-layer MRAC separates those choices. Set

$$
e=x-x_{\mathrm{ref}},
\qquad
\dot e_t=A_t e_t,
\qquad
e_t(t_0)=e(t_0),
$$

where $A_t$ is a chosen Hurwitz transient matrix. The **second-layer error** is

$$
\varepsilon=e-e_t,
\qquad
\varepsilon(t_0)=0.
$$

Adaptation drives the actual error toward the transient target $e_t$. Because $e_t\to0$, achieving this target also produces plant-to-reference tracking.

The two layers are the reference trajectory and the error-transient model. They are different from a UAV's outer translational and inner rotational control loops. Either physical loop can, in principle, use a two-layer design.

## 2. An additional matching condition

Consider the disturbance-free plant

$$
\dot x=Ax+B\Lambda[u+\Theta_\star^\top\Phi(t,x)]
$$

and reference model

$$
\dot x_{\mathrm{ref}}=A_{\mathrm{ref}}x_{\mathrm{ref}}+B_{\mathrm{ref}}r.
$$

Use the assumptions and ideal gains of classical MRAC, including

$$
A_{\mathrm{ref}}=A+B\Lambda K_{x\star}^\top,
\qquad
B_{\mathrm{ref}}=B\Lambda K_{r\star}^\top.
$$

Two-layer MRAC additionally requires an ideal $K_{g\star}$ satisfying

$$
A_t=A_{\mathrm{ref}}+B\Lambda K_{g\star}^\top.
$$

Since $\Lambda$ is nonsingular, an equivalent design test is

$$
A_t-A_{\mathrm{ref}}=BL
$$

for some $L$. Thus a desired transient matrix must be compatible with the input directions. Pole placement can help construct $A_t$ within this family when $(A_{\mathrm{ref}},B)$ is controllable.

### A two-state example

Take

$$
A_{\mathrm{ref}}=
\begin{bmatrix}0&1\\-2&-3\end{bmatrix},
\qquad
B=\begin{bmatrix}0\\1\end{bmatrix}.
$$

The reference poles are $-1,-2$. Choosing $L=[-18\ \ -6]$ gives

$$
A_t=A_{\mathrm{ref}}+BL
=\begin{bmatrix}0&1\\-20&-9\end{bmatrix},
$$

whose poles are $-4,-5$. This choice satisfies the structural condition without requiring knowledge of $\Lambda$. The corresponding ideal gain is $K_{g\star}^\top=\Lambda^{-1}L$, whose existence is used in the proof.

Choosing $A_t=-6I$ for this example would change the first row and would not satisfy the same matching condition.

## 3. Control and adaptive laws

Let

$$
\pi=\operatorname{col}(x,r,-\Phi),
\qquad
K_\star=\operatorname{col}(K_{x\star},K_{r\star},\Theta_\star).
$$

Use

$$
u=\widehat K^\top\pi+\widehat K_g^\top e.
$$

Choose $Q_t\succ0$ and solve

$$
A_t^\top P_t+P_tA_t=-Q_t.
$$

For positive-definite adaptation matrices, set

$$
\dot{\widehat K}=-\Gamma\pi\varepsilon^\top P_tB,
\qquad
\dot{\widehat K}_g=-\Gamma_g e\varepsilon^\top P_tB.
$$

Both updates use the second-layer error $\varepsilon$. The additional regressor in the second equation is the original tracking error $e$.

Define

$$
\pi_2=\operatorname{col}(\pi,e),
\quad
K_{2\star}=\operatorname{col}(K_\star,K_{g\star}),
\quad
\widehat K_2=\operatorname{col}(\widehat K,\widehat K_g),
\quad
\Gamma_2=\operatorname{diag}(\Gamma,\Gamma_g).
$$

With $\widetilde K_2=\widehat K_2-K_{2\star}$, the error equation becomes

$$
\dot\varepsilon=A_t\varepsilon+B\Lambda\widetilde K_2^\top\pi_2.
$$

This has the same cancellation structure as classical MRAC, now with $A_t$, $P_t$, and $\varepsilon$.

## 4. Stability and the transient envelope

Use

$$
V_2=\varepsilon^\top P_t\varepsilon+
\operatorname{tr}\!\left(\widetilde K_2^\top\Gamma_2^{-1}\widetilde K_2\Lambda\right).
$$

The adaptive laws give

$$
\dot V_2=-\varepsilon^\top Q_t\varepsilon.
$$

Under the classical boundedness and regularity assumptions, $\varepsilon\to0$, the adaptive gains remain bounded, and $e=e_t+\varepsilon\to0$.

To interpret the transient, let

$$
d_2=B\Lambda\widetilde K_2^\top\pi_2,
\qquad
\|d_2(t)\|\leq\bar d_2.
$$

For constants $\kappa_t\geq1$ and $\alpha_t>0$ satisfying

$$
\|\exp(A_t\tau)\|\leq\kappa_t e^{-\alpha_t\tau},
\qquad \tau\geq0,
$$

variation of constants gives

$$
\|e(t)\|
\leq
\kappa_t e^{-\alpha_t(t-t_0)}\|e(t_0)\|
+\frac{\kappa_t\bar d_2}{\alpha_t}
\left(1-e^{-\alpha_t(t-t_0)}\right).
$$

The first term is the designed initial-error transient. The second bounds adaptive forcing. The displayed envelope is a **practical exponential bound**, not a statement that the entire tracking error has an independently prescribed exponential decay to zero. The separate Lyapunov argument establishes asymptotic convergence in the ideal disturbance-free case.

For any $\alpha_t<-\max\operatorname{Re}\lambda(A_t)$, an exponential matrix bound exists. Chapter 7 also considers the stronger spectral separation

$$
\max\operatorname{Re}\lambda(A_t)
<\min\operatorname{Re}\lambda(A_{\mathrm{ref}}),
$$

which permits a transient-envelope rate greater than every modal decay rate of the reference model. Conditioning and nonnormal transient growth still affect $\kappa_t$. Faster poles alone do not certify a smaller peak error or smaller control effort.

## 5. Robust and constrained extensions

For a bounded residual $\xi$, the second-layer error equation gains an additive $\xi$ term. Chapter 7 of [B] develops dead-zone, leakage, and projection variants using this second-layer structure. Their results account for persistent disturbances and generally produce ultimate bounds.

Constrained two-layer MRAC prescribes an envelope for the relevant error variables and uses a barrier-based adaptive law. Because

$$
e=e_t+\varepsilon,
$$

a bound on $\varepsilon$ alone is not the same bound on $e$. A simple sufficient design condition is that the translated set $e_t(t)+\mathcal E_\varepsilon(t)$ lie inside the allowed tracking-error set. Chapter 7 provides the specialized constrained and funnel formulations; [Constrained MRAC](Constrained-MRAC) introduces the underlying barrier mechanism.

Hybrid two-layer MRAC further requires consistent reset maps for the transient model and error variables. Adding a reset to the ordinary reference model without updating that analysis changes the second-layer dynamics.

## 6. Numerical implementation

For constant $A_t$, the transient target can be evaluated as

$$
e_t(t)=\exp(A_t(t-t_0))e(t_0).
$$

Alternatively, integrate it alongside the reference state and adaptive matrices. Evaluate $x$, $x_{\mathrm{ref}}$, $e_t$, and $\widehat K_2$ at compatible times or integration stages. An inconsistent $e_t(t_0)$ changes $\varepsilon(t_0)$ and the transient bound.

If state components have different units, scale the state before comparing matrix norms, setting adaptation rates, or interpreting transient envelopes. Check the matching condition numerically as a residual $A_t-A_{\mathrm{ref}}-BL$ and verify both Lyapunov equations before running an experiment.

## 7. What to compare in the simulator

At simulator revision [`41dc8b09e2021092e33547b55f7c702fa54ffe35`][source-revision], the registry and factory include **`quadm` / `mrac_geometric_2l`**, and CMake includes its source. This supersedes the earlier documentation snapshot in which two-layer MRAC was described only as an extension. The second layer is in **translation**; the inner loop retains geometric attitude feedback and ordinary body-rate MRAC. [Registry and factory][registry] · [Build entries][build]

### QUADM implementation map

This section is the source reference for extracting the two-layer donor. Use [How to Add a Controller](How-to-Add-a-Controller#prepare-a-controller-for-flight-stack-transfer) for the donor handoff and the receiving [flight-stack porting guide](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Porting-a-Controller-from-the-Chrono-Simulator) for target adapters. Registration in this simulator does not establish a two-layer flight-stack implementation or a tested SIL/HIL pair.

| Donor artifact | What it supplies |
|---|---|
| [`mrac-geometric-2l-quadm.hpp`][header] and [`mrac-geometric-2l-quadm.cpp`][implementation] | Declarations, equations, initialization, state packing and logging. |
| [`gains_MRAC_GEOMETRIC_2L.json`][gains] | Complete tuning read by the donor; preserve existing changed keys as well as new keys. |
| [`adaptive-laws.hpp`][adaptive], [`deadzone-operator.hpp`][deadzone], [`projection-operator.hpp`][projection], [`continuous-lyapunov-equation.hpp`][lyapunov] | The actual adaptive update, dead zone, parameter projection and Lyapunov solve used by the controller. |
| [`quadm-parameter-file.hpp`][parameters] and [`sim-control-base.hpp`][base] | Nominal plant/calibration and simulator interface dependencies. Use target counterparts when adapting to another application. |
| [`LICENSE`][license] | Upstream license and notices to preserve with extracted or derived files. |

Compare with the ordinary [QUADM geometric MRAC implementation][baseline] to isolate the second-layer additions. The correspondence with the notation above is:

| Mathematical role | Donor implementation and transfer requirement |
|---|---|
| Transient matrix $A_t$ | `A_aux_tran`, formed from `Kp_aux_tran` and `Kd_aux_tran`; use it in the translational Lyapunov solve in place of `A_ref_tran`. The ordinary reference model is retained. |
| Transient target $e_t$ | `e_aux_tran`, six integrated entries. Initialize it from the first measured `e_tran` in both the named member and packed array; retain the initialization flag and offset. |
| Second-layer error $\varepsilon$ | `eps_tran`; use it in the translational dead zone and in the error factor of all four translational adaptive updates. The new gain's regressor remains `e_tran`. |
| Added feedback | `K_hat_g_tran.transpose() * e_tran`; the $6\times3$ gain uses **positive** `Gamma_g_tran` with the **negative** regressor `-e_tran` in the robust helper, then ball projection with its own limits. |
| Packed-state layout | Existing 111 entries retain their order. Append `e_aux_tran` at zero-based indices 111–116 and the 18 gain entries at 117–134: **135 total**. Match the matrix storage order in deserialization and derivative packing. |
| Added tuning | `KP_aux_translational`, `KD_aux_translational`, `Gamma_g_translational`, `sigma_g_translational`, `projection_x_max_g_translational`, `projection_epsilon_g_translational`. The supplied `Q_translational` also differs from the ordinary controller; copying only the new keys is incomplete. |
| Added diagnostics | **34 scalar fields:** six transient-target components, six second-layer-error components, three added-force components, one projection flag and eighteen gain entries. Keep header and row order consistent. |

The implementation integrates cached derivatives, as described in [the controller tutorial](How-to-Add-a-Controller#the-integrator); it does not reevaluate the control law at each intermediate RK4 state. Its auxiliary-pole warning is a spectral diagnostic, not a closed-loop certificate. The continuous-time arguments above do not by themselves validate this sampled, saturated UAV cascade.

The inherited `K_hat_x` and `K_hat_r` calls pass negative adaptation matrices to a helper that multiplies both gradient and e-modification terms by that matrix. For positive diagonal gains, the resulting leakage contribution is outward before projection. The new `K_hat_g_tran` call has the distinct signed arguments listed above. The extraction preserves these calls; the sign correction is deferred. Do not infer that every implemented robust update satisfies the dissipative-leakage hypothesis of the theory.

### Compare the initial-error transient

For a comparison with classical MRAC, keep the same ordinary reference model and user trajectory. Record $e$, $e_t$, $\varepsilon$, the additional gains, control effort, and actuator saturation. Compare peak error and settling behavior across several initial mismatches and uncertainties. If $e(t_0)=0$, the designed homogeneous target is identically zero; that experiment alone does not demonstrate the initial-error transient mechanism.

Choose $A_t$ jointly with actuator bandwidth, numerical step size, and the adaptation matrices. The purpose of the second layer is an additional design degree of freedom, not an instruction to choose the fastest numerically attainable poles.

**Continue:** [Constrained MRAC](Constrained-MRAC) or [Hybrid MRAC](Hybrid-MRAC).

## Technical details

When implementing this design, use the [controller interfaces and integrated-state storage](Cpp-Headers-Reference#simulation-and-controller-interfaces) and [C++ implementation map](Cpp-Source-Reference#part-ii--implementation-map-for-contributors) to locate the required changes.

[source-revision]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/41dc8b09e2021092e33547b55f7c702fa54ffe35
[registry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-uav/sim-platforms/sim-controllers.hpp
[build]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/CMakeLists.txt
[header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric-2l/mrac-geometric-2l-quadm.hpp
[implementation]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric-2l/mrac-geometric-2l-quadm.cpp
[gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/chrono-assets/parameters/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json
[adaptive]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-utilities/adaptive-laws.hpp
[deadzone]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-utilities/deadzone-operator.hpp
[projection]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-utilities/projection-operator.hpp
[lyapunov]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-utilities/continuous-lyapunov-equation.hpp
[parameters]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-uav/sim-platforms/sim-quadm/controllers/quadm-parameter-file.hpp
[base]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/include/sim-utilities/sim-control-base.hpp
[license]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/LICENSE
[baseline]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/41dc8b09e2021092e33547b55f7c702fa54ffe35/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp

