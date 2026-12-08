# Hybrid MRAC: Formulation 2

**Formulation 2**, drawn from the adaptive-control book and used with NMPC, designs reference-model resets so that the tracking-error energy cannot increase at a synchronized event. It is the hybrid MRAC foundation used in the NMPC–MRAC manuscript under review. The projected version treats bounded disturbances while keeping adaptive gains in a prescribed set.

**Book reference:** Andrea L’Afflitto, _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_ [B], Chapter 9, “Adaptive Control for Hybrid Dynamical Systems,” especially “MRAC for Hybrid Systems” and “Robust MRAC for Hybrid Systems.” The weighted projection is defined in Chapter 4, §4.6. **Companion source:** [M], Sections II-A and III. See [Reading material](Reading-Material).

The distinct [Formulation 1](Hybrid-MRAC-Formulation-1), developed in the 2023 paper, has its own module. Begin with the [comparison](Hybrid-MRAC) if choosing between them.

For Chapter 9 cost (§9.10), tuning (§9.11), presentation slides, and worked examples, see [the hybrid MRAC reading guide](Hybrid-MRAC#computational-cost-tuning-and-further-reading).

## 1. Plant and reference flows

Let $i=\sigma(t)\in\{1,\ldots,s\}$. Between physical events, the plant follows

$$
\dot x=A_i x+B_i\Lambda[u+\Theta_{i\star}^\top\Phi_i(t,x)]+\xi_i(t).
$$

The state and mode are measured. The matrices $B_i$ and regressors $\Phi_i$ are known. Each $A_i$ and $\Theta_{i\star}$ is an unknown constant associated with that mode. The unknown positive diagonal $\Lambda$ is **constant and common to all modes**. The disturbances satisfy $\|\xi_i(t)\|\leq\bar\xi_i$.

The reference flow is

$$
\dot x_{\mathrm{ref}}=A_{\mathrm{ref},i}x_{\mathrm{ref}}+B_{\mathrm{ref},i}r,
$$

where $r$ is bounded and each $A_{\mathrm{ref},i}$ is Hurwitz. For each mode, assume ideal gains exist with

$$
A_{\mathrm{ref},i}=A_i+B_i\Lambda K_{x,i\star}^\top,
\qquad
B_{\mathrm{ref},i}=B_i\Lambda K_{r,i\star}^\top.
$$

Choose $Q_i\succ0$ and solve

$$
A_{\mathrm{ref},i}^\top P_i+P_iA_{\mathrm{ref},i}=-Q_i.
$$

Different modes can have different $P_i$. Stability of every reference matrix separately is not enough for arbitrary switching; the reset construction accounts for the change of metric.

## 2. One fixed gain bank

For each mode, define

$$
\pi_i=\operatorname{col}(x,r,-\Phi_i),
\qquad
K_{i\star}=\operatorname{col}(K_{x,i\star},K_{r,i\star},\Theta_{i\star}).
$$

Stack the ideal gains once and activate the appropriate regressor block:

$$
K_\star=\operatorname{col}(K_{1\star},\ldots,K_{s\star}),
\qquad
\pi_H=\operatorname{col}
(\mathbf1_{\{\sigma=1\}}\pi_1,\ldots,\mathbf1_{\{\sigma=s\}}\pi_s).
$$

Then

$$
u=\widehat K^\top\pi_H,
\qquad
\dot{\widehat K}=
\operatorname{Proj}_{\Gamma}
\left(\widehat K,-\Gamma\pi_H e^\top P_iB_i\right),
\qquad e=x-x_{\mathrm{ref}}.
$$

Use one fixed positive-definite $\Gamma$ for the entire bank. It can contain different adaptation rates for different blocks, but it is not replaced at each mode transition. With a block-diagonal metric and compatible blockwise projection, inactive blocks retain their estimates. More general coupled metrics can couple updates across blocks.

The ideal bank lies in a compact inner projection set $\mathcal K_0$, and the initial adaptive bank lies in the corresponding compact outer set $\mathcal K_1$. The weighted operator is defined in [Classical and robust MRAC](Classical-and-Robust-MRAC#6-weighted-projection-and-a-quantitative-bound).

## 3. Synchronized resets

At a physical plant event, let $i^-$ and $i^+$ be the measured modes and let $x^+$ be the measured post-reset state. Choose $\rho_k\in[0,1]$ and apply

$$
x_{\mathrm{ref}}^+
=x^+-\rho_kP_{i^+}^{-1/2}P_{i^-}^{1/2}e^-,
\qquad
\widehat K^+=\widehat K^-.
$$

The square roots are the symmetric positive-definite square roots. Consequently,

$$
e^+=\rho_kP_{i^+}^{-1/2}P_{i^-}^{1/2}e^-,
\qquad
(e^+)^\top P_{i^+}e^+=\rho_k^2(e^-)^\top P_{i^-}e^-.
$$

The controller needs the notification and post-event measurement; it does not need to predict the event or evaluate an unknown physical reset map.

| Choice | Effect on weighted error energy |
|---|---|
| $\rho_k=1$ | Preserves the energy across the reset, including a metric change. |
| $0<\rho_k<1$ | Contracts the energy by $\rho_k^2$. |
| $\rho_k=0$ | Sets the reference state equal to the measured post-event plant state. |

Setting the error to zero by resetting a reference changes the target. It does not establish physical tracking of the original user command at that instant.

## 4. Flow and jump analysis

Let $\widetilde K=\widehat K-K_\star$ and use

$$
V=e^\top P_i e+
\operatorname{tr}\!\left(\widetilde K^\top\Gamma^{-1}\widetilde K\Lambda\right).
$$

Weighted projection gives, along flows,

$$
\dot V\leq-e^\top Q_i e+2e^\top P_i\xi_i.
$$

At a synchronized event, the ideal bank, adaptive bank, $\Gamma$, and $\Lambda$ remain unchanged. Therefore,

$$
V^+-V^-=-(1-\rho_k^2)(e^-)^\top P_{i^-}e^-\leq0.
$$

The argument combines flow dissipation and nonincreasing jump energy.

For a quantitative robust bound, define

$$
p_- = \min_i\lambda_{\min}(P_i),
\qquad p_+ = \max_i\lambda_{\max}(P_i),
\qquad
\epsilon_0=2\max_i\frac{\lambda_{\max}(P_i)\bar\xi_i}{\lambda_{\min}(Q_i)},
$$

and

$$
D_K=\max_{H\in\mathcal K_1,\ K\in\mathcal K_0}
\operatorname{tr}\!\left[(H-K)^\top\Gamma^{-1}(H-K)\Lambda\right].
$$

The result in [M] gives

$$
V(t)\leq\max\{V(t_0),p_+\epsilon_0^2+D_K\},
\qquad
\limsup_{t\to\infty}\|e(t)\|
\leq\sqrt{\frac{p_+\epsilon_0^2+D_K}{p_-}}.
$$

Besides matching and valid projection sets, this result assumes regular regressors, bounded commands and disturbances, complete well-posed solutions, positive physical-event dwell time, and bounded post-reset physical states. The synchronized version assumes notifications with no latency or false events and access to post-reset state and mode before resetting the reference. Under these hypotheses, the plant and reference states are bounded. With zero residuals, the disturbance-free flow/jump argument yields $e(t)\to0$.

The numerical bound requires bounds on unknown input effectiveness and ideal gains. It certifies tracking of the hybrid reference, not an actuator envelope or arbitrary physical-state constraints.

## 5. The reference-only contraction used with NMPC

For one mode and no simultaneous physical jump, $P_+=P_-=P$ and $x^+=x^-$. The map simplifies to

$$
x_{\mathrm{ref}}^+=x-\rho e^-.
$$

In the documented QUADM `nmpc_hybrid` implementation, the translational reset is triggered when the position-error norm reaches a threshold and the minimum time since the preceding reset has elapsed. It resets the translational reference state, including position and velocity, and retains adaptive gains. The reset is evaluated at the start of the controller tick.

This is a reference-only realization of the contraction map. The synchronized physical-reset theorem above and this threshold-triggered implementation have different event assumptions. The energy identity remains useful, while boundedness of the complete reference-generator interconnection must be established for the event logic actually used.

The user-facing parameters are the enable flag, position-error threshold, contraction factor, and dwell time. A positive dwell time separates reference resets. The implementation's `HYBRID` parameters use the keys `use_hybrid`, `error_norm_threshold`, `rho`, and `dwell_time`.

## 6. NMPC samples are separate events

Let the NMPC baseline be held between sampling times:

$$
u_{\mathrm{BL}}(t)=\beta_k,
\qquad s_k\leq t<s_{k+1},
\qquad u=u_{\mathrm{BL}}+u_{\mathrm{MRAC}}.
$$

Augment the regressor with $u_{\mathrm{BL}}$, as in [Classical and robust MRAC](Classical-and-Robust-MRAC#7-augment-a-baseline-controller). An ordinary sampling event changes $\beta$ but leaves $x$, $x_{\mathrm{ref}}$, and $\widehat K$ continuous. The Lyapunov function therefore has zero jump at that sample.

For coincident physical and sampling events, [M] processes the physical and synchronized reference resets first, then initializes NMPC from the post-event measurement. The sampling index is not a new plant mode and does not require another block in the adaptive gain bank.

See [Nonlinear MPC](Nonlinear-Model-Predictive-Control) for the optimization, baseline augmentation, and nominal-constraint interpretation.

## 7. Use and assess this formulation

Choose `quadm` + `nmpc_hybrid` for the associated simulator architecture. Compare identical runs with the reference reset enabled and disabled while keeping the NMPC settings and adaptive gains fixed. Then vary one reset parameter at a time.

Record plant-to-model and plant-to-user errors, reset counts and times, pre/post reference states, baseline and adaptive inputs, optimizer status, and actuator realization. Verify the intended contraction from values at the same event time; comparing two ordinary logging samples mixes continuous evolution with the reset.

If a physical experiment changes mass or inertia across modes, reconsider the common-$\Lambda$ assumption. For a UAV cascade, also establish bounds on the residuals caused by attitude error, force realization, torque allocation, and wind-estimation error. A per-loop tracking statement alone is not a complete global attitude or coupled-cascade theorem.

## Technical details

For the QUADM NMPC/MRAC implementation paths and command interfaces, see the [C++ source reference](Cpp-Source-Reference#airframes-and-controller-implementations) and [controller interfaces](Cpp-Headers-Reference#simulation-and-controller-interfaces).

