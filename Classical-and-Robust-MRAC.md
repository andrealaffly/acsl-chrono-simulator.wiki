# Classical and robust MRAC

**Model reference adaptive control (MRAC)** makes a controlled state follow a reference model despite specified modeling uncertainties. The designer chooses the desired reference dynamics; an adaptive law updates feedback gains using the measured tracking error.

**Book reference:** Andrea L’Afflitto, _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_ [B], Chapter 3, “Direct Model Reference Adaptive Control,” and Chapter 4, “Robust Direct Model Reference Adaptive Control.” See [Reading material](Reading-Material).

[PID and PD control](PID-and-PD-Control) introduces the fixed-gain baseline used in several simulator controllers. This page follows the additional reference-model and adaptive signals.

For a first reading, use Sections 1, 5, 7, and 8. Sections 2–4 and 6 provide the mathematical construction.

## Computational cost, tuning, and further reading

In Andrea L’Afflitto’s *Robust Adaptive Systems*, use Chapter 3 for the nominal controller and Chapter 4 for its robust modifications.

| Design question | Classical direct MRAC | Robust direct MRAC |
|---|---|---|
| What does one controller update cost? | §3.7, “Computational Cost of MRAC,” counts the arithmetic in the control and adaptive updates. | §4.9, “Computational Cost of Robust MRAC,” separates dead-zone (§4.9.2), leakage (§§4.9.3–4.9.4), and weighted projection (§4.9.5). |
| Which parameters should I tune first? | §3.9, “Tuning Guidelines,” starts with the reference model and nominal baseline. Read §3.6 for the effects of the reference-model parameters, adaptation rates, and Lyapunov equation. | §4.10, “Tuning Guidelines,” treats the dead-zone threshold (§4.10.2), leakage parameters (§4.10.3), and weighted projection (§4.10.4). |

For additional reading, Chapter 6 (§§6.2–6.4) introduces tracking-error constraints, and Chapter 7 (§§7.3–7.5) develops the transient and two-layer designs. The authors and papers recommended for direct and robust MRAC appear in §§3.13 and 4.12.

The companion site pairs the Chapter 3 slides with a worked gain-tuning example and the Chapter 4 slides with a projected-MRAC example. [Classical MRAC slides](https://adaptiveexamples.com/downloads/slides/ch03/Lecture03_Slides.pdf) · [Genetic-algorithm tuning](https://adaptiveexamples.com/#ch03/GAtuning) · [Robust MRAC slides](https://adaptiveexamples.com/downloads/slides/ch04/Lecture04_Slides.pdf) · [MRAC with projection](https://adaptiveexamples.com/#ch04/projection_mrac).

## 1. The feedback idea

The reference model is a dynamical system, not just a list of desired positions. It processes a command $r(t)$ and produces the state $x_{\mathrm{ref}}(t)$ that the controlled plant should follow. The error is

$$
e(t)=x(t)-x_{\mathrm{ref}}(t).
$$

The controller evaluates known functions of the measured state and command, multiplies them by adaptive gains, and updates those gains from the tracking error. Direct MRAC adapts the control gains directly; it does not require a separate online identification of the full plant model.

```mermaid
flowchart TD
    R["Command"] --> M["Reference model"]
    M --> E["Tracking error"]
    X["Plant state"] --> E
    E --> A["Adaptive law"]
    A --> U["Control law"]
    X --> U
    R --> U
    U --> P["Plant and actuators"]
    P --> X
```

## 2. Plant, reference model, and matching

Consider

$$
\dot x=Ax+B\Lambda\bigl[u+\Theta_\star^\top\Phi(t,x)\bigr]+\xi(t),
\qquad
\dot x_{\mathrm{ref}}=A_{\mathrm{ref}}x_{\mathrm{ref}}+B_{\mathrm{ref}}r.
$$

Here $x\in\mathbb R^n$, $u,r\in\mathbb R^m$, and $\Phi\in\mathbb R^N$. The matrices $B\in\mathbb R^{n\times m}$, $A_{\mathrm{ref}}$, and $B_{\mathrm{ref}}$, and the regressor $\Phi$, are known. The constant matrices $A$ and $\Theta_\star\in\mathbb R^{N\times m}$ are unknown. The unknown constant $\Lambda\in\mathbb R^{m\times m}$ is diagonal and positive definite. This assumption fixes the input directions and signs while allowing unknown positive effectiveness factors.

Classical MRAC uses $\xi=0$. Robust MRAC allows a bounded residual, $\|\xi(t)\|\leq\bar\xi$. The residual may include unparameterized matched effects as well as effects outside the range of $B\Lambda$.

The basic hypotheses are a bounded command, a Hurwitz reference matrix, measurable state, a regressor locally Lipschitz in state and uniformly bounded in time on bounded state sets, and a well-posed closed loop. The reference-model design must also satisfy the **matching conditions**: some constant ideal gains $K_{x\star}\in\mathbb R^{n\times m}$ and $K_{r\star}\in\mathbb R^{m\times m}$ exist with

$$
A_{\mathrm{ref}}=A+B\Lambda K_{x\star}^\top,
\qquad
B_{\mathrm{ref}}=B\Lambda K_{r\star}^\top.
$$

Existence is a structural requirement. Controllability alone does not make an arbitrary pair of full matrices $A_{\mathrm{ref}},B_{\mathrm{ref}}$ match a prescribed input matrix.

For example, if $B=\operatorname{col}(0,1)$, feedback can change the second row of a two-state system matrix. It cannot directly change its first row. Choose reference dynamics within that compatible family.

## 3. Control and adaptation

Set $q=n+m+N$ and define

$$
\pi=\operatorname{col}(x,r,-\Phi),
\qquad
K_\star=\operatorname{col}(K_{x\star},K_{r\star},\Theta_\star),
\qquad
\widetilde K=\widehat K-K_\star.
$$

The controller is

$$
u=\widehat K^\top\pi
=\widehat K_x^\top x+\widehat K_r^\top r-\widehat\Theta^\top\Phi.
$$

Choose $Q=Q^\top\succ0$ and solve

$$
A_{\mathrm{ref}}^\top P+PA_{\mathrm{ref}}=-Q.
$$

Because $A_{\mathrm{ref}}$ is Hurwitz, this equation has a unique $P=P^\top\succ0$. With $\Gamma=\Gamma^\top\succ0$, classical adaptation is

$$
\dot{\widehat K}=-\Gamma\pi e^\top PB.
$$

This sign corresponds to $e=x-x_{\mathrm{ref}}$ and the control law above. For a block-diagonal $\Gamma=\operatorname{diag}(\Gamma_x,\Gamma_r,\Gamma_\Theta)$, it gives

$$
\dot{\widehat K}_x=-\Gamma_xxe^\top PB,
\qquad
\dot{\widehat K}_r=-\Gamma_rre^\top PB,
\qquad
\dot{\widehat\Theta}=+\Gamma_\Theta\Phi e^\top PB.
$$

The last sign follows from the minus sign already included in the regressor. When translating equations into code, preserve the entire error, regressor, and control convention together.

## 4. Why the adaptive law works

Matching yields

$$
\dot e=A_{\mathrm{ref}}e+B\Lambda\widetilde K^\top\pi+\xi.
$$

Use the Lyapunov function

$$
V=e^\top Pe+
\operatorname{tr}\!\left(\widetilde K^\top\Gamma^{-1}\widetilde K\Lambda\right).
$$

The adaptive law cancels the mixed state–parameter term, giving

$$
\dot V=-e^\top Qe+2e^\top P\xi.
$$

For $\xi=0$, $V$ is nonincreasing. Thus the tracking error and adaptive gains remain bounded. With the boundedness and regularity hypotheses above, the error is square-integrable with sufficient continuity to conclude $e(t)\to0$. The bounded reference trajectory then gives bounded $x$ and bounded regressor signals.

This argument does **not** conclude $\widetilde K(t)\to0$. Several gain values can produce the same tracking behavior along a particular trajectory. Persistent excitation and appropriate identifiability assumptions enter a parameter-convergence analysis.

For a bounded nonzero residual,

$$
\dot V\leq-\lambda_{\min}(Q)\|e\|^2
+2\lambda_{\max}(P)\bar\xi\|e\|.
$$

The right-hand side is negative outside a disturbance-dependent region, but it does not itself bound parameter drift under unmodified adaptation. This motivates the robust laws in Chapter 4 of [B].

## 5. Four robust modifications

Write $Y=-\Gamma\pi e^\top PB$.

| Modification | Representative adaptive law | Design purpose |
|---|---|---|
| Dead zone | $\dot{\widehat K}=d(e)Y$, with $d=0$ in a chosen small-error region and $d=1$ outside | Avoid persistent adaptation to residual errors or noise. |
| $\sigma$-modification | $\dot{\widehat K}=Y-\sigma\Gamma\widehat K$, $\sigma>0$ | Add constant leakage that opposes parameter drift. |
| $e$-modification | $\dot{\widehat K}=Y-\sigma\lVert e\rVert \Gamma\widehat K$ | Make the leakage strength depend on the error. |
| Projection | $\dot{\widehat K}=\operatorname{Proj}_{\Gamma}(\widehat K,Y)$ | Keep estimates inside a prescribed compact set. |

The $e$-modification shown is the convention used in [B]. Other implementations use a filtered-error norm or $\|B^\top Pe\|$; the proof and tuning must correspond to the chosen signal. Smooth dead-zone transitions similarly require the appropriate robust analysis.

Leakage introduces a tradeoff between resistance to drift and tracking bias. A smaller dead zone adapts to smaller errors but can react more strongly to noise. Projection is useful when credible gain bounds are available; its ideal-parameter containment assumption is part of the guarantee.

A robust result normally establishes boundedness and an ultimate tracking neighborhood. The neighborhood depends on disturbance bounds, model and adaptation matrices, and the chosen modification. It is not automatically an invariant error envelope.

## 6. Weighted projection and a quantitative bound

For each column $k$ of $\widehat K$, choose a continuously differentiable convex function $h(k)$ with locally Lipschitz gradient, a nonempty interior sublevel set, and compact outer set

$$
\Omega_0=\{k:h(k)\leq0\},
\qquad
\Omega_1=\{k:h(k)\leq1\}.
$$

The ideal column belongs to $\Omega_0$ and the initial estimate to $\Omega_1$. With $g=\nabla h(k)$, the weighted continuous convex projection is

$$
\operatorname{proj}_{\Gamma}(k,y)=
\begin{cases}
y-h(k)\dfrac{\Gamma g\,g^\top y}{g^\top\Gamma g},
&h(k)>0\ \text{and}\ g^\top y>0,\\
y,&\text{otherwise}.
\end{cases}
$$

Apply this operator column by column. The denominator is positive on its active branch. At the outer boundary it removes outward motion, while in the interior it leaves inward updates unchanged. Its weighted inequality makes the extra term in $\dot V$ nonpositive.

For a spherical example, choose radii $0<R_0<R_1$ and

$$
h(k)=\frac{\|k\|^2-R_0^2}{R_1^2-R_0^2}.
$$

The metric in the projection must match the $\Gamma^{-1}$ parameter energy. An arbitrary unweighted projection is not interchangeable with this operator for general adaptation matrices.

Let $\mathcal K_0,\mathcal K_1$ be the resulting matrix sets. Define

$$
\epsilon_0=\frac{2\lambda_{\max}(P)\bar\xi}{\lambda_{\min}(Q)},
\qquad
D_K=\max_{H\in\mathcal K_1,\ K\in\mathcal K_0}
\operatorname{tr}\!\left[(H-K)^\top\Gamma^{-1}(H-K)\Lambda\right].
$$

Compactness makes $D_K$ finite. The projection argument gives

$$
V(t)\leq\max\{V(t_0),\lambda_{\max}(P)\epsilon_0^2+D_K\},
$$

and, under the stated complete-solution hypotheses,

$$
\limsup_{t\to\infty}\|e(t)\|
\leq
\sqrt{\frac{\lambda_{\max}(P)\epsilon_0^2+D_K}{\lambda_{\min}(P)}}.
$$

The threshold $\epsilon_0$ alone is not this certified radius. Computing the radius numerically also requires an upper bound on $\Lambda$ and valid ideal-gain bounds. With zero residual, the disturbance-free argument can establish asymptotic tracking even though this conservative radius remains nonzero.

## 7. Augment a baseline controller

Chapter 3 of [B], “MRAC Laws to Improve a Baseline Controller,” treats

$$
u=u_{\mathrm{BL}}+u_{\mathrm{MRAC}}.
$$

The baseline can be a nominal feedback law or the bounded output of an NMPC optimizer. To apply the same MRAC construction, include its actual computed output in the regressor:

$$
\Phi_b=\operatorname{col}(\Phi,u_{\mathrm{BL}}),
\qquad
\Theta_{b\star}=\operatorname{col}(\Theta_\star,I_m).
$$

Then

$$
u_{\mathrm{BL}}+\Theta_\star^\top\Phi
=\Theta_{b\star}^\top\Phi_b.
$$

Use $u_{\mathrm{MRAC}}=\widehat K_b^\top\operatorname{col}(x,r,-\Phi_b)$ and the corresponding adaptive law. This construction preserves a constant ideal parameter matrix even when the baseline output changes. The baseline must be bounded and its interconnection well posed. No derivative of its output is needed.

Initializing $\widehat K_b=0$ gives baseline-only initial control, provided zero is allowed by the chosen projection set. The analysis requires the ideal augmented matrix, including the identity block, to belong to the inner set. The adaptive contribution need not stay small or vanish: both terms jointly produce the reference-model response.

## 8. Use MRAC in a UAV experiment

For a multirotor, a translational MRAC loop often uses $x=\operatorname{col}(p,v)$ and requests a force. A rotational loop uses angular velocity and requests a moment. Force-to-attitude construction and motor allocation connect the loops to the physical actuators; see [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems).

Start from a saved mission with a working baseline. Compare baseline-only and adaptive operation under the same plant parameters. Then change one uncertainty at a time, such as the controller's assumed mass relative to the physical mass, and compare identical disturbances and initial conditions.

Useful records are $x$, $x_{\mathrm{ref}}$, the user trajectory, adaptive gains, baseline and adaptive command components, realized actuator commands, and projection or dead-zone activation. Tune reference dynamics and baseline behavior before making large adaptation-rate changes. Faster adaptation can increase sensitivity to discretization, noise, and actuator bandwidth.

If the requested input is $u_c$ but the realized input is $u_a$, the difference contributes

$$
\xi_{\mathrm{act}}=B\Lambda(u_a-u_c)
$$

to the error dynamics. Saturation and allocation therefore belong in the model and validation. A continuous-time result for $u_c$ is not automatically a guarantee for a sampled controller driving saturated motors.

**Continue:** [Two-layer MRAC](Two-Layer-MRAC), [Constrained MRAC](Constrained-MRAC), or [Hybrid MRAC](Hybrid-MRAC).

## Technical details

For implementation details, see the [adaptive-law utility headers](Cpp-Headers-Reference#shared-utility-headers), [controller gain files](Assets-Reference#controller-parameters), and [logged tracking errors](Simulation-Logs-Reference#controller-headers-gains-and-tracking-errors).

