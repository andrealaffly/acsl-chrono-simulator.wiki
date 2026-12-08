# Hybrid MRAC: Formulation 1

**Formulation 1**, developed in the 2023 paper [H23], adds reference-model resets after physical hybrid events. Its distinguishing feature is an event schedule based on **accumulated flow dissipation and jump energy**, together with **summable reductions of tracking-error energy**. It is the formulation associated with the series-based hybrid controller in this project.

**Primary reference [H23]:** Andrea L’Afflitto, “Model reference adaptive control for nonlinear time-varying hybrid dynamical systems,” _International Journal of Adaptive Control and Signal Processing_, 37(8), 2162–2183, 2023. [DOI: 10.1002/acs.3631](https://doi.org/10.1002/acs.3631). The construction is in Section 5, particularly equations (23)–(40) and Theorem 4.

**Book connection:** Andrea L’Afflitto, _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_ [B], Chapter 9, provides the broader treatment of hybrid adaptive control. [Formulation 2](Hybrid-MRAC-Formulation-2), used in the NMPC manuscript, is explained separately. See [Reading material](Reading-Material) for the source mapping.

For a comparison with the book’s hybrid construction, see [the hybrid MRAC reading guide](Hybrid-MRAC#computational-cost-tuning-and-further-reading).

## 1. The role of an additional reference reset

A physical event can suddenly change the state or dynamics, increasing the mismatch between plant and reference. The paper permits additional resets of the internal reference after such events. These reduce the plant-to-reference error without resetting adaptive gains.

The reference continues to evolve according to its model between resets, driven by the user's command. Moving the reference at a discrete event can change the following control transient. Its effect must therefore be assessed using both the plant-to-reference error and the plant-to-user error.

The documented `tailsitter` + `mrac_hybrid` controller has this series-based architecture in its translational loop. Its rotational loop remains a geometric MRAC construction. This selection has no NMPC optimizer.

## 2. Flow dynamics and adaptive gain bank

Use the shared convention $e=x-x_{\mathrm{ref}}$. In equivalent gain-bank notation, the paper's error model has the form

$$
\dot e=A_{\mathrm{ref},i}e+B_i[u-K_\star^\top\pi_H],
\qquad i=\sigma(t),
$$

where $A_{\mathrm{ref},i}$ is Hurwitz and $B_i$ is known. A representative matched plant and reference pair is

$$
\dot x=A_i x+B_i[u+\Theta_{i\star}^\top\Phi_i(t,x)],
\qquad
\dot x_{\mathrm{ref}}=A_{\mathrm{ref},i}x_{\mathrm{ref}}+B_{\mathrm{ref},i}r,
$$

with ideal gains satisfying

$$
A_{\mathrm{ref},i}=A_i+B_iK_{x,i\star}^\top,
\qquad
B_{\mathrm{ref},i}=B_iK_{r,i\star}^\top.
$$

The regressor stacks measured states, commands, and known nonlinear functions with the appropriate signs. A fixed bank contains the ideal gains for all modes or prescribed groups of modes; indicator functions activate the relevant regressor blocks. The grouping must correspond to parameters genuinely shared between those modes.

With $\widetilde K=\widehat K-K_\star$, use

$$
u=\widehat K^\top\pi_H,
\qquad
\dot{\widehat K}=-\Gamma\pi_H e^\top P_iB_i,
\qquad
A_{\mathrm{ref},i}^\top P_i+P_iA_{\mathrm{ref},i}=-Q_i.
$$

Here $\Gamma\succ0$ is fixed and $P_i,Q_i\succ0$. These equations use the same error and control signs as the other modules. The adaptive bank is continuous across events.

The Lyapunov function and a common flow-dissipation bound are

$$
V=E+\operatorname{tr}(\widetilde K^\top\Gamma^{-1}\widetilde K),
\qquad
E=e^\top P_i e,
\qquad
W(e)=q_-\|e\|^2,
\qquad q_-=\min_i\lambda_{\min}(Q_i),
$$

so that $\dot V=-e^\top Q_i e\leq-W(e)$ during flows.

Unlike Formulation 2, the Formulation 1 source paper does not introduce a separate unknown common input-effectiveness matrix $\Lambda$. Its basic result also does not include an arbitrary bounded unmatched residual.

## 3. Accumulate flow dissipation and jump energy

Let $t_j$ enumerate all relevant events. Define

$$
D(t)=\int_{t_0}^{t}W(e(\tau))\,d\tau,
$$

and the signed cumulative jump energy before a candidate event,

$$
J(t^-)=\sum_{t_j<t}
\left[(e_j^+)^\top P_{i_j^+}e_j^+
-(e_j^-)^\top P_{i_j^-}e_j^-\right].
$$

Because adaptive gains remain continuous and the parameter-energy metric is fixed, the jump in $V$ equals the jump in $E$. Thus the history used in the resetting mechanism can be evaluated from measured errors and known Lyapunov matrices without knowing $K_\star$.

Equation (37) in [H23] defines additional reference-reset times after the applicable physical event and previous reference reset using the condition

$$
D(t)\geq J(t^-).
$$

The complete event definition includes the ordering of those events and the paper's existence assumptions. The inequality alone is not an instruction to reset repeatedly at the same instant. The paper's Assumption 3 concerns existence of the required reference-reset sequence; its hybrid solution conditions and completeness are also part of the result.

The jump history is **signed** and belongs to the complete hybrid event sequence. A physical jump can increase $E$, while the additional reference resets decrease it. Flow dissipation, physical events, and controller events must be accounted for consistently.

## 4. Choose a summable energy reduction

At a reference-only event with pre-event energy $E_j^->0$, choose

$$
0<s_j<E_j^-,
\qquad
\sum_{j=1}^{\infty}s_j<\infty.
$$

Then define

$$
\rho_j=\sqrt{1-\frac{s_j}{E_j^-}},
\qquad
x_{\mathrm{ref}}^+
=x-\rho_jP_+^{-1/2}P_-^{1/2}e^-.
$$

The physical state is unchanged at this reference-only event, and the resulting error satisfies

$$
E_j^+=E_j^--s_j.
$$

For a fixed metric this reduces to

$$
x_{\mathrm{ref}}^+
=x_{\mathrm{ref}}^-+
\left(1-\sqrt{1-\frac{s_j}{E_j^-}}\right)e^-.
$$

The paper discusses selecting a subsequence of a convergent positive series. A convenient alternative satisfying the same decrement requirements is

$$
b_j=\frac{c}{(j+1)^a},\qquad
s_j=\min\{b_j,E_j^-/2\},
\qquad c>0,\quad a>1.
$$

Here $j$ increases at each reference reset, $s_j<E_j^-$, and $\sum s_j\leq\sum b_j<\infty$. The coefficient $c$ has the units of the chosen energy measure. This is an illustrative admissible decrement construction; it does not replace the event conditions. If $E_j^-=0$, skip the reference reset and do not evaluate the ratio.

The decrement controls how far the internal reference moves. For example, $s_j=E_j^-/2$ gives $\rho_j=1/\sqrt2$: the energy halves, while the fixed-metric error vector is multiplied by $1/\sqrt2$.

## 5. What the paper's convergence result covers

Theorem 4 in [H23] states boundedness of the tracking error and adaptive gains and asymptotic convergence of the tracking error, subject to the paper's matching, regularity, complete-solution, event, and reference-reset existence conditions. Its argument uses a hybrid LaSalle–Yoshizawa result involving flow dissipation and finite cumulative Lyapunov jump variation.

The summability of reference-reset decrements is one part of that argument. It does not independently certify arbitrary physical reset maps or arbitrary event sequences. The hybrid assumptions concern the full trajectory, including physical events. Section 5.1 of the paper treats the error reset map as a known, uncontrollable property of the dynamics and the reset times as observable.

The basic theorem addresses matched and parametric uncertainties. For persistent residual disturbances, use an explicitly robust hybrid result, such as Formulation 2 with projection, with its own hypotheses. Likewise, resets do not by themselves impose physical state or actuator constraints.

## 6. How users encounter the series-based implementation

Select `tailsitter` and `mrac_hybrid`. The documented implementation applies its hybrid update to the translational reference model after integrating the controller states. Its relevant `HYBRID` settings are:

| Setting | User-facing role |
|---|---|
| `use_hybrid` | Enables the translational reference-reset mechanism. |
| `alpha_hybrid_series_translational` | Exponent used in the series elements. A mathematical $j^{-a}$ summability condition requires $a>1$. |
| `tolerance_time_reset_series_hybrid_translational` | Controls the implementation's handling of series-history restart after elapsed time. |

The last parameter concerns series-history management; it is not the contraction factor or the explicit minimum inter-reset time used by the QUADM contraction-based implementation. Treat the actual numerical event logic as part of the controller configuration when interpreting a run.

For a meaningful comparison, save the series settings, initial reference, gain matrices, and complete mission. Plot plant-to-user and plant-to-model errors together, and mark reference-reset times. Record the weighted error energy, series index, and accumulator signals where available. Compare otherwise identical runs with the hybrid mechanism enabled and disabled.

The control architecture and integration sequence are described in [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems). The direct comparison with Formulation 2 is in [Hybrid MRAC](Hybrid-MRAC).

## Technical details

For the tailsitter implementation paths and reset-helper locations, see the [C++ source reference](Cpp-Source-Reference#airframes-and-controller-implementations) and [shared utility headers](Cpp-Headers-Reference#shared-utility-headers).

