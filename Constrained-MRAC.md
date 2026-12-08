# Constrained MRAC

Constrained MRAC adds a requirement to model following: the tracking error must remain inside a specified set throughout the transient. For a UAV, this can describe a position-and-velocity envelope around a reference trajectory. A **barrier Lyapunov function** assigns increasing energy as the error approaches the boundary, and the adaptive law is designed using that energy.

**Book reference:** Andrea L’Afflitto, _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_ [B], Chapter 6, “Adaptive Control with Constraints.” Chapter 7 treats constrained two-layer MRAC; Chapter 10 treats variable-structure extensions. See [Reading material](Reading-Material).

For a first reading, use Sections 1–2 and 7–8. Sections 3–6 explain the barrier construction and the conditions behind its guarantee.

## Computational cost, tuning, and further reading

In Chapter 6 of *Robust Adaptive Systems*, **§6.6, “Computational Cost of Constrained Adaptive Control Systems,”** separates MRAC with a fixed tracking-error constraint (§6.6.1) from funnel MRAC (§6.6.2). Section 6.6.5 compares these designs with the constrained backstepping variants.

**§6.7, “Tuning Guidelines,”** starts from a tuned unconstrained design, then introduces the constraint geometry and barrier parameters. Use §6.7.1 for a fixed envelope, §6.7.2 for robust constrained MRAC, §6.7.4 for a time-varying envelope, and §6.7.5 for numerical implementation.

For additional reading, Chapters 3 (§3.9) and 4 (§4.10) give the underlying tuning procedures. Chapter 7 (§7.6) extends the construction to two-layer MRAC, and Chapter 10 (§10.4) treats variable-structure MRAC with tracking-error constraints. Section 6.9 gives the chapter’s recommended literature. The companion examples let readers compare a fixed envelope, projection, and a funnel on a pendulum. [Constrained control slides](https://adaptiveexamples.com/downloads/slides/ch06/Lecture06_Slides.pdf) · [Fixed envelope](https://adaptiveexamples.com/#ch06/pendulum) · [Constrained projection](https://adaptiveexamples.com/#ch06/projection) · [Funnel](https://adaptiveexamples.com/#ch06/pendulum2).

## 1. Specify what is constrained

| Constraint | Mathematical object | Typical mechanism |
|---|---|---|
| Tracking-error envelope | $e=x-x_{\mathrm{ref}}\in\mathcal E(t)$ | Constrained MRAC or funnel MRAC |
| Adaptive-gain bound | $\widehat K\in\mathcal K$ | Projection of the adaptive update |
| Physical state limit | $x\in\mathcal X$ | Reference-envelope containment plus a valid tracking guarantee, or a dedicated constrained design |
| Input or rotor limit | $u\in\mathcal U$ | Input-aware design, allocation, and actuator modeling |
| Predicted state/input limit | $\bar z\in\bar{\mathcal X}$, $\bar\nu\in\bar{\mathcal U}$ | Constraints in the NMPC optimization |

These sets concern different signals. Bounding gains does not directly bound tracking error; constraining an NMPC prediction does not directly constrain the uncertain plant.

To convert a tracking-error envelope into a physical-state guarantee, verify

$$
x_{\mathrm{ref}}(t)+\mathcal E(t)\subseteq\mathcal X
\qquad\text{for every }t.
$$

If $x$ includes both position and velocity, check this inclusion in the relevant coordinates or through the appropriate output map. A position constraint alone does not control velocity.

## 2. An ellipsoidal error envelope

Let

$$
\mathcal E=\{e:e^\top Me<e_{\max}^2\},
\qquad M=M^\top\succ0,\qquad e_{\max}>0,
$$

and define the margin

$$
h(e)=e_{\max}^2-e^\top Me.
$$

A strictly positive margin means the error is inside the envelope. The semi-axis along an eigenvector of $M$ is $e_{\max}/\sqrt{\lambda_i(M)}$.

For mixed position and velocity errors, a useful normalization is

$$
e^\top Me=
\sum_{j=1}^{3}\frac{e_{p,j}^2}{a_{p,j}^2}
+\sum_{j=1}^{3}\frac{e_{v,j}^2}{a_{v,j}^2},
\qquad e_{\max}=1.
$$

The $a_{p,j}$ have units of position and the $a_{v,j}$ have units of velocity. The resulting envelope is an ellipsoid inside the corresponding componentwise box, not the entire box. The metric also has to be compatible with the reference dynamics, as explained next.

## 3. Disturbance-free constrained MRAC

Use the matched plant and reference model

$$
\dot x=Ax+B\Lambda[u+\Theta_\star^\top\Phi(t,x)],
\qquad
\dot x_{\mathrm{ref}}=A_{\mathrm{ref}}x_{\mathrm{ref}}+B_{\mathrm{ref}}r,
$$

with the measured-state, bounded-command, constant-parameter, positive-diagonal-$\Lambda$, regressor-regularity, and matching assumptions of [Classical and robust MRAC](Classical-and-Robust-MRAC). Set

$$
\pi=\operatorname{col}(x,r,-\Phi),
\quad K_\star=\operatorname{col}(K_{x\star},K_{r\star},\Theta_\star),
\quad \widetilde K=\widehat K-K_\star.
$$

Choose $P,Q\succ0$ satisfying

$$
A_{\mathrm{ref}}^\top P+PA_{\mathrm{ref}}=-Q.
$$

The constraint metric must satisfy the additional compatibility condition

$$
A_{\mathrm{ref}}^\top M+MA_{\mathrm{ref}}\preceq0.
$$

Choosing a positive scalar multiple of $P$ for $M$ is one way to obtain compatibility. An arbitrarily chosen diagonal envelope is not automatically compatible.

Define the barrier energy and its gradient matrix:

$$
V_e(e)=\frac{e^\top Pe}{h(e)},
\qquad
P_e(e)=\frac{P+V_e(e)M}{h(e)},
\qquad
\nabla_e V_e=2P_e(e)e.
$$

The control law retains its MRAC form, while the adaptive law uses the barrier gradient:

$$
u=\widehat K^\top\pi,
\qquad
\dot{\widehat K}=-\Gamma\pi e^\top P_e(e)B,
\qquad\Gamma\succ0.
$$

The controller starts strictly inside the envelope: $h(e(t_0))>0$.

### The invariance argument

For

$$
V=V_e(e)+
\operatorname{tr}\!\left(\widetilde K^\top\Gamma^{-1}\widetilde K\Lambda\right),
$$

the parameter terms cancel and

$$
\dot V=
-\frac{e^\top Qe}{h}
+\frac{V_e}{h}e^\top(A_{\mathrm{ref}}^\top M+MA_{\mathrm{ref}})e
\leq-\frac{e^\top Qe}{h}.
$$

Thus $V$ stays finite. Since $V_e\to\infty$ as the boundary is approached, the trajectory cannot reach that boundary. The barrier sublevel set remains strictly inside $\mathcal E$, which also allows continuation of the solution under the stated regularity hypotheses. The same analysis yields bounded gains and asymptotic tracking.

More explicitly, if $V_e\leq V_c<\infty$, then

$$
e^\top(P+V_cM)e\leq V_c e_{\max}^2.
$$

This is an interior ellipsoid and makes the positive separation from the constraint boundary explicit.

For the more general constraint $h(e^\top Me)>0$ used in [B], replace the matrix above by

$$
P_e(e)=\frac{P-V_e(e)h'(e^\top Me)M}{h(e^\top Me)}.
$$

The book specifies the regularity, positivity, boundary, and monotonicity conditions on $h$ required by this construction.

## 4. A small design example

Consider two normalized controlled states with

$$
A_{\mathrm{ref}}=\operatorname{diag}(-2,-3),
\quad Q=I,
\quad P=\operatorname{diag}(1/4,1/6),
\quad M=I,
\quad e_{\max}=1.
$$

The Lyapunov equation holds, and $A_{\mathrm{ref}}^\top M+MA_{\mathrm{ref}}=\operatorname{diag}(-4,-6)\prec0$. The error $e(t_0)=\operatorname{col}(0.4,0.2)$ has margin $h=0.8$ and is admissible.

This verifies the reference-metric and initial-error conditions. A complete controller design still requires a matching plant model, a valid regressor, and feasible actuation. The example is an algebraic design check rather than a simulated flight result.

## 5. Robust constrained MRAC

Add a residual disturbance $\xi$ with $\|\xi(t)\|\leq\bar\xi$. The derivative now contains

$$
2e^\top P_e(e)\xi.
$$

Because $P_e(e)$ grows near the boundary, an unconstrained-MRAC disturbance estimate cannot simply be reused unchanged. Chapter 6 of [B] derives constrained dead-zone, $\sigma$-modification, $e$-modification, and projection results with compatibility conditions involving the barrier.

For the ellipsoidal case, define

$$
R_M=-(A_{\mathrm{ref}}^\top M+MA_{\mathrm{ref}}),
\quad C(e)=P+V_e(e)M,
\quad\chi(e)=V_e(e)e^\top R_Me.
$$

A sufficient condition used by the projected formulation is the existence of a finite $\epsilon_h\geq0$ such that

$$
2\bar\xi\|C(e)e\|
\leq\chi(e)+\lambda_{\min}(Q)\epsilon_h\|e\|
\qquad\text{for all }e\in\mathcal E,
$$

with the closed ball $\{e:\|e\|\leq\epsilon_h\}$ strictly inside $\mathcal E$. These conditions ensure that dissipation can dominate the disturbance before the envelope boundary is reached.

Use the weighted projection defined in [Classical and robust MRAC](Classical-and-Robust-MRAC#6-weighted-projection-and-a-quantitative-bound):

$$
\dot{\widehat K}=
\operatorname{Proj}_{\Gamma}
\left(\widehat K,-\Gamma\pi e^\top P_e(e)B\right).
$$

The ideal gains must lie in the inner projection set and the initial estimates in the compact outer set. If their parameter energy is bounded by $D_K$, define

$$
V_{e,c}=\max_{\|e\|\leq\epsilon_h}V_e(e),
\qquad
\overline V_c=V_{e,c}+D_K.
$$

Then the argument gives an all-time bound $V(t)\leq\max\{V(t_0),\overline V_c\}$, invariance of the error envelope, and an ultimate bound on the barrier energy. The interior-ellipsoid formula in Section 3 converts each energy bound into a tracking-error set. A persistent disturbance generally prevents an asymptotic zero-error conclusion.

### An algebraic compatibility check

When $R_M\succ0$, write

$$
p_+=\lambda_{\max}(P),\quad
m_+=\lambda_{\max}(M),\quad
q_-=\lambda_{\min}(Q),\quad
r_-=\lambda_{\min}(R_M),\quad
a=\frac{2\bar\xi m_+}{r_-}.
$$

If $e_{\max}^2>m_+a^2$, a sufficient threshold from [B], Chapter 6, is

$$
\epsilon_h=
\frac{2\bar\xi p_+}{q_-}
\frac{e_{\max}^2}{e_{\max}^2-m_+a^2}.
$$

Also verify $m_+\epsilon_h^2<e_{\max}^2$. These are sufficient, potentially conservative conditions. If they fail, the chosen envelope is not certified by this test; increasing adaptation rates alone does not repair that failure.

## 6. Funnel MRAC: a time-varying envelope

A funnel replaces a fixed radius by a time-dependent one:

$$
\mathcal E(t)=\{e:e^\top Me<\rho(t)^2\},
\qquad h(t,e)=\rho(t)^2-e^\top Me.
$$

For example, a requested radius can decrease toward a positive limit,

$$
\rho_{\mathrm{user}}(t)=\rho_\infty+
(\rho_0-\rho_\infty)e^{-a(t-t_0)},
\qquad\rho_0>\rho_\infty>0.
$$

The barrier is $V_e=e^\top Pe/h(t,e)$ and

$$
P_e(t,e)=\frac{P+V_eM}{h}.
$$

In the disturbance-free case, the derivative bound becomes

$$
\dot V\leq-
\frac{e^\top Qe+V_e\,\partial_t h}{h}.
$$

A contracting radius has $\partial_t h=2\rho\dot\rho<0$ and consumes part of the available dissipation. Therefore, arbitrary contraction speed is not admissible.

Chapter 6 distinguishes the **requested** envelope from an **implemented** envelope whose evolution satisfies, for example,

$$
e^\top Qe+V_e\,\partial_t h
\geq\delta\|e\|^2,
\qquad0<\delta<\lambda_{\min}(Q).
$$

When a requested contraction is incompatible, the implemented envelope can suspend or relax that contraction through the book's admissible-envelope construction. The guarantee then concerns the implemented envelope. Log both envelopes so that a relaxed requirement is visible in the results.

This time-varying construction also needs the book's uniform envelope bounds, initial feasibility, and regularity conditions. The displayed disturbance-free law is not by itself a robust funnel theorem.

## 7. Inputs, EBCI, and physical feasibility

The barrier design assumes that the input in the model can be realized. Near the envelope boundary, the adaptive update can become large. Finite thrust, torque, and actuator bandwidth must therefore be considered when choosing the reference, initial envelope, and operating domain.

For an actuator realization error, the residual contains $B\Lambda(u_a-u_c)$. A robust constrained claim requires a valid bound for that residual on the relevant domain, together with the barrier compatibility conditions. Clipping an input or replacing a small denominator by a numerical floor changes the analyzed system.

An error-bounding control input, or **EBCI**, adds a term directly to the control law. The `mrac_geometric_na_ebci` selection uses such an additional term. Its name does not mean it implements the barrier envelope developed here. Chapter 10 of [B] discusses variable-structure MRAC and tracking-error constraints as related, separately specified constructions.

## 8. Plan and evaluate an experiment

There is no separate constrained-MRAC controller selection in the documented registry. For an implementation, follow [How to Add a Controller](How-to-Add-a-Controller) with the selected constrained law and its complete assumptions.

Before a run, verify the initial margin, matrix compatibility, scaling, reference-envelope containment, and input feasibility for the proposed maneuver. During a run, record $e^\top Me$, $h(t,e)$, the requested and implemented envelope, gain norms, and realized actuator commands. Evaluate the envelope between saved samples or use a justified interpolation/error bound when assessing continuous-time constraint satisfaction.

Compare a constrained design with ordinary MRAC under the same initial conditions and disturbances. Report the minimum margin and maximum transient error as well as RMS error. A controller can have a small RMS error while briefly violating its envelope.

**Continue:** [Hybrid MRAC](Hybrid-MRAC) or [Nonlinear MPC](Nonlinear-Model-Predictive-Control).

## Technical details

When implementing a constrained design, see the [controller interfaces](Cpp-Headers-Reference#simulation-and-controller-interfaces) and [gain-file contracts](Assets-Reference#controller-parameters). Use the [simulation log reference](Simulation-Logs-Reference) to plan the signals needed to assess the constraint.

