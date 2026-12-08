# Adaptive backstepping and constrained adaptive backstepping

Adaptive backstepping applies when the input that would stabilize one part of a plant is itself a state governed by another differential equation. For a rigid body, angular velocity determines how attitude changes, while torque determines how angular velocity changes. A backstepping controller first chooses a desired angular velocity and then computes the torque needed to track it. The constrained variation also prescribes how far the actual angular velocity may depart from that virtual command during the transient.

For the plant and the two tracking objectives, start with Sections 1 and 2. Sections 3–6 develop the adaptive laws and their guarantees. Section 7 identifies the corresponding signals in the QUADM. Chapters 5 and 6 of Andrea L’Afflitto’s *Robust Adaptive Systems* provide further reading. [Reading material](Reading-Material)

## 1. Plant and tracking objective

For $t\ge t_0$, consider the nonlinear, time-varying plant

$$
\begin{aligned}
\dot x(t)&=a(t,x(t))+b(t,x(t))\,\zeta(t)+\xi_1(t),
& x(t_0)&=x_0,\\
\dot\zeta(t)&=A\zeta(t)+\Lambda\bigl[u(t)+\Theta^\top\Phi(t,x(t),\zeta(t))\bigr]+\xi_2(t),
& \zeta(t_0)&=\zeta_0 .
\end{aligned}
$$

| Quantity | Dimension | Role |
|---|---|---|
| $x(t),\ \zeta(t),\ u(t)$ | $n,\ m,\ m$ | Measured higher-level state in tracking-error coordinates, measured lower-level state, and applied control input. |
| $a(t,x),\ b(t,x)$ | $n,\ n\times m$ | Known drift and the known map from $\zeta$ to the higher-level dynamics. A desired trajectory and its derivatives may enter through the time dependence. |
| $\Phi(t,x,\zeta),\ \Theta$ | $N,\ N\times m$ | Known regressor and unknown constant coefficients. The term $\Theta^\top\Phi$ enters through the same channel as $u$. |
| $A,\ \Lambda$ | $m\times m$ each | Unknown constant lower-level dynamics matrix and unknown constant diagonal, positive-definite input-effectiveness matrix. |
| $\xi_1(t),\ \xi_2(t)$ | $n,\ m$ | Residual uncertainties in the two equations. They vanish in the classical design and have prescribed bounds in the robust design. |

The functions $a$, $b$, and $\Phi$ are continuous in time, locally Lipschitz in their state arguments, and bounded uniformly in time on bounded state sets. The design seeks $x(t)\to0$ while keeping the states, adaptive estimates, and input bounded. With residual uncertainties, the design seeks an ultimate tracking neighborhood whose size is compatible with their bounds.

The input $u$ appears only in $\dot\zeta$. Choosing a stabilizing value for $\zeta$ is therefore only the first step. The controller must also drive the actual $\zeta$ toward that value. The constrained design imposes an additional requirement on this second error for every $t\ge t_0$.

## 2. The virtual control and the backstepping error

Choose a differentiable **virtual control** $\alpha(t,x)\in\mathbb R^m$ and a continuously differentiable function $V_1(t,x)$ for the higher-level system. In the nominal design, $V_1$ is bounded above and below by positive-definite, radially unbounded functions of $x$. For some continuous positive-definite $W$, choose them to satisfy

$$
\partial_t V_1(t,x)+\nabla_x V_1(t,x)^\top
       [a(t,x)+b(t,x)\alpha(t,x)]\le -W(x).
$$

This inequality describes what the higher-level system would do if $\zeta$ could follow $\alpha$ exactly. Define the **backstepping error** $s(t)=\zeta(t)-\alpha(t,x(t))$ and $c(t,x)=b(t,x)^\top\nabla_x V_1(t,x)\in\mathbb R^m$, using a column gradient. Substituting $\zeta=\alpha+s$ into the actual plant gives

$$
\dot V_1\le -W(x)+c(t,x)^\top s+\nabla_x V_1(t,x)^\top\xi_1(t).
$$

The term $c^\top s$ is the coupling the second design step must handle. For example, with scalar kinematics $\dot x=\zeta$ and $\alpha=-k x$, $k>0$, the actual error dynamics are $\dot x=-kx+s$. Even when the measured rate is zero, a nonzero position error calls for motion and produces $s=kx$.

For the attitude loop, the two plant states feed back into the torque calculation as follows.

```mermaid
flowchart TD
    D["Desired attitude and rate"] --> A["Virtual angular velocity"]
    X["Attitude"] --> A
    A --> S["Backstepping error"]
    W["Body angular velocity"] --> S
    S --> U["Torque law"]
    S --> P["Parameter update"]
    P -->|"Parameter estimates"| U
    U -->|"Requested moment"| J["Actuators and rotational dynamics"]
    J --> W
    W --> K["Attitude kinematics"]
    K --> X
```

## 3. Classical adaptive control and update law

Differentiate $s=\zeta-\alpha(t,x)$. Introduce the known part of the virtual-control derivative and the effective disturbance

$$
d_\alpha(t,x,\zeta)=\partial_t\alpha(t,x)+D_x\alpha(t,x)[a(t,x)+b(t,x)\zeta],
\qquad
\xi_s(t)=\xi_2(t)-D_x\alpha(t,x(t))\,\xi_1(t).
$$

Both are $m$-vectors. Thus $\dot s=A\zeta+\Lambda(u+\Theta^\top\Phi)-d_\alpha+\xi_s$. The regressor used for adaptation must account for $A\zeta$, the unknown input effectiveness, and the coupling $c^\top s$. Let $q=N+2m$ and define

$$
\begin{aligned}
\Phi_{\rm aug}(t,x,\zeta)&=\mathrm{col}\bigl(\Phi(t,x,\zeta),\,\zeta,\,c(t,x)-d_\alpha(t,x,\zeta)\bigr)\in\mathbb R^q,\\
\Theta_\star^\top&=\begin{bmatrix}\Theta^\top&\Lambda^{-1}A&\Lambda^{-1}\end{bmatrix}\in\mathbb R^{m\times q}.
\end{aligned}
$$

Here $\mathrm{col}$ stacks its arguments vertically. With these definitions,

$$
\dot s=\Lambda\bigl(u+\Theta_\star^\top\Phi_{\rm aug}\bigr)-c+\xi_s .
$$

All entries of $\Phi_{\rm aug}$ are available to the controller. Only the analysis uses the ideal coefficients $\Theta_\star$. Choose a positive diagonal $K\in\mathbb R^{m\times m}$ and a symmetric positive-definite $\Gamma\in\mathbb R^{q\times q}$. With $\widehat\Theta(t_0)=\widehat\Theta_0\in\mathbb R^{q\times m}$, use

$$
u=-Ks-\widehat\Theta^\top\Phi_{\rm aug},
\qquad
\dot{\widehat\Theta}=\Gamma\Phi_{\rm aug}s^\top.
$$

The term $-Ks$ damps the error in the virtual control. Each of the $m$ columns of $\widehat\Theta$ supplies the estimated coefficients for one input channel. The positive sign of the update follows from $s=\zeta-\alpha$ and the negative sign of the adaptive term in $u$.

## 4. Why the adaptive law works

In the nominal plant, $\xi_1=\xi_2=0$. With $\widetilde\Theta=\widehat\Theta-\Theta_\star$, consider

$$
V=V_1(t,x)+\tfrac12 s^\top s+
\tfrac12\mathrm{tr}\!\left(\widetilde\Theta^\top\Gamma^{-1}\widetilde\Theta\Lambda\right).
$$

There are two cancellations. The contribution $-s^\top c$ in $s^\top\dot s$ cancels $c^\top s$ in $\dot V_1$. The derivative of the parameter-error energy cancels $-s^\top\Lambda\widetilde\Theta^\top\Phi_{\rm aug}$ through the adaptive law. Hence

$$
\dot V\le -W(x)-s^\top\Lambda K s .
$$

Since $\Lambda$ and $K$ are positive diagonal, both errors dissipate energy. Under the boundedness and regularity hypotheses for the virtual control and plant, the states, estimates, and input remain bounded, and both $x(t)$ and $s(t)$ converge to zero. This is the classical result developed in §5.3, Theorem 5.1. Parameter identification would require additional excitation conditions.

## 5. Constrained adaptive backstepping

### A time-invariant constraint on the backstepping error

Specify a positive diagonal $M\in\mathbb R^{m\times m}$ and $s_{\max}>0$. The constrained design starts with $s(t_0)$ in the open ellipsoid

$$
\mathcal{S}^{\circ}
=\lbrace s\in\mathbb{R}^{m}:s^\top M s \lt s_{\max}^{2}\rbrace,
\qquad
H(s)=s_{\max}^{2}-s^\top M s.
$$

It seeks $H(s(t))>0$ throughout the transient as well as convergence in the nominal case. Along coordinate $i$, the allowable magnitude is $s_{\max}/\sqrt{M_{ii}}$ when the other components vanish. In $\zeta$ coordinates, this ellipsoid is centered at the moving virtual command $\alpha(t,x(t))$.

For this particular constraint, replace the quadratic error energy with a barrier energy $B$ and write its gradient as $\nabla_s B=L(s)s$, where

$$
B(s)=\frac{s^\top s}{2H(s)},\qquad
L(s)=\frac{1}{H(s)}
\left(I_m+\frac{s^\top s}{H(s)}M\right),\qquad s\in\mathcal S^\circ.
$$

Differentiating $B$ gives $\dot B=s^\top L(s)\dot s$. This explains **two changes to the nominal design**. First, replace the final block $c-d_\alpha$ in the regressor by $L(s)^{-1}c-d_\alpha$. Call the resulting vector $\Phi_{\rm c}$. This leaves a term $-L(s)^{-1}c$ in $\dot s$, so $\dot B$ still contains $-s^\top c$. Second, weight the adaptive update with the same metric.

$$
u=-Ks-\widehat\Theta^\top\Phi_{\rm c},
\qquad
\dot{\widehat\Theta}=\Gamma\Phi_{\rm c}s^\top L(s).
$$

The composite Lyapunov function from Section 4, with $B(s)$ in place of $\tfrac12s^\top s$, now satisfies $\dot V\le -W(x)-s^\top L(s)\Lambda K s$ for the nominal model. All three matrices in the damping term are positive diagonal. Since $B(s)$ tends to infinity at the boundary, bounded $V$ keeps an initially admissible solution inside the ellipsoid. Under the hypotheses of §6.5.2, Theorem 6.8, constraint preservation holds for all time and both errors converge to zero.

## 6. Robust adaptation under residual uncertainty

The disturbance in $\dot x$ also enters $\dot s$ through the derivative of the virtual control. For example, if $\|\xi_i(t)\|\le\bar\xi_i$ for $i=1,2$ and $\|D_x\alpha(t,x)\|\le\bar\alpha_x$ on the operating domain, then $\|\xi_s(t)\|\le\bar\xi_2+\bar\alpha_x\bar\xi_1$. The residual terms in $\dot V$ are $\nabla_x V_1^\top\xi_1+s^\top\xi_s$ for the quadratic design and $\nabla_x V_1^\top\xi_1+s^\top L(s)\xi_s$ for the barrier design.

One robust modification applies weighted continuous convex projection, column by column, to the candidate update $Y$ from Section 3 or 5.

$$
\dot{\widehat\Theta}=\mathrm{Proj}_{\Gamma}(\widehat\Theta,Y).
$$

The projection sets encode bounds on the adaptive coefficients. The ellipsoid $\mathcal S^\circ$ specifies an allowable **state tracking error**. For the projected constrained result, each ideal parameter column must belong to its prescribed inner set, and each initial estimate to its outer set. The disturbance bounds, virtual-control decay, damping, and barrier must also satisfy the performance conditions for the requested tracking neighborhood. Under those hypotheses, Theorem 6.10 gives an all-time bound on $s$ inside the ellipsoid and an ultimate tracking neighborhood for $x$. Section 5.4.2, Theorem 5.3, treats projection for the unconstrained design. [Weighted projection in classical and robust MRAC](Classical-and-Robust-MRAC)

## 7. The QUADM rotational plant and its implementation

For a rigid body with constant inertia $J=J^\top\succ0$ about its center of mass, the rotational model is

$$
\dot R=R[\omega]_\times,\qquad
J\dot\omega=-\omega\times(J\omega)+\tau_{\rm a}+d_\tau .
$$

Here $R\in\mathrm{SO}(3)$ maps body coordinates to inertial coordinates, $\omega\in\mathbb R^3$ is body angular velocity, $[\omega]_\times v=\omega\times v$, $\tau_{\rm a}$ is the applied body moment, and $d_\tau$ collects residual external moments. In principal body axes, $J$ is diagonal. Then $J^{-1}$ plays the role of $\Lambda$, and the three products $\omega_2\omega_3$, $\omega_1\omega_3$, and $\omega_1\omega_2$ parameterize the gyroscopic torque. If the controller requests $\tau_{\rm c}$, the difference $J^{-1}(\tau_{\rm a}-\tau_{\rm c})$ also enters the angular-acceleration error.

The translational MRAC loop supplies a desired rotation $R_d$ through its force command and the user’s heading. Let $\Omega_d=(R_d^\top\dot R_d)^\vee$ denote the desired angular velocity expressed in the desired frame. The vee map converts a skew-symmetric matrix into its three-vector. The relative rotation $Q=R_d^\top R$ satisfies $\dot Q=Q[\omega-Q^\top\Omega_d]_\times$. The following assignments connect the plant to the QUADM controller on the rotation-logarithm chart with relative angle less than $\pi$.

| Backstepping quantity | QUADM signal and meaning |
|---|---|
| Higher-level state $x$ | $e_R=(\log Q)^\vee$, the rotation-vector tracking error. |
| Lower-level state $\zeta$ | $\omega$, the measured body angular velocity. |
| Virtual control $\alpha(t,x)$ | $Q^\top\Omega_d-\kappa e_R$, with $\kappa>0$. The first term transports the desired rate to the current body frame. The second requests a rate that reduces the attitude error. |
| Error $s=\zeta-\alpha$ | $\omega-Q^\top\Omega_d+\kappa e_R$. This is the quantity used by the constraint. |
| Requested input | $\tau_{\rm c}=\tau_{\rm BL}-Ks-\widehat\Theta^\top\Phi_{\rm code}$. The geometric baseline $\tau_{\rm BL}$ supplies nominal feedback and feedforward. The nine-component regressor stacks the three angular-rate products, the body rate, and three terms from the virtual-control calculation. |

For example, if $\omega=Q^\top\Omega_d$ while $Q\ne I_3$, the relative rotation is instantaneously constant. The backstepping error is then $s=\kappa e_R$. The controller requests corrective motion even though the transported desired rate matches the measured rate. Once $s=0$, the kinematics give $\dot Q=Q[-\kappa e_R]_\times$. On this chart the error then decays as $\dot e_R=-\kappa e_R$. [QUADM command generator and rotational control](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L445-L593)

**Implemented mode switch.** Both QUADM modes use the same regressor and moment calculation. With `use_constraint` set to `false`, the candidate parameter update is $Y=\Gamma\Phi_{\rm code}s^\top$. With the flag set to `true`, the code evaluates

$$
V_{s,\rm code}=\frac{s^\top s}{2H(s)},\qquad
Y=\frac{1}{H(s)}\,\Gamma\Phi_{\rm code}s^\top
       \bigl(I_3+V_{s,\rm code}M\bigr).
$$

The controller evaluates the regressor before the mode switch and uses the weighting shown here. The continuous-time derivation in Section 5 uses its own regressor $\Phi_{\rm c}$ and gradient metric $L(s)$. In both QUADM modes, the candidate update goes through a column-wise ball projection routine gated by $\|e_R\|$ and `robust_mu`. In constrained mode, an evaluated margin $H\le0$ raises a domain error. [Controller branches](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L528-L593) · [Projection routine](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/include/sim-utilities/projection-operator.hpp#L352-L398)

To compare modes, keep the mission, initial condition, disturbance, and gains fixed and change only `use_constraint`. Inspect the attitude error, all three components of $s$, and the requested moments and the raw and limited motor thrusts. In the constrained run, plot `Barrier h` or compare `Constraint alpha` with `Constraint limit s_max^2`. The minimum sampled margin records the closest observed approach to the boundary. [QUADM architecture and log channels](QUADM-Adaptive-Backstepping-Architecture)

## Computational cost, tuning, and further reading

| Design question | Where to read in *Robust Adaptive Systems* |
|---|---|
| How are the nominal feedback and adaptive laws constructed? | §5.3, Theorem 5.1 and Algorithm 5.1. For the fixed-constraint design, see §§6.5.1–6.5.2, Theorem 6.8 and Algorithm 6.7. |
| How does projection change the result? | §5.4.2, Theorem 5.3 and Algorithm 5.2, and §6.5.4, Theorem 6.10. |
| Where is a worked rotational example? | §5.5.3, beginning on p. 209, develops a rigid-body design using Rodrigues attitude-error coordinates. |
| What does an update cost, and which parameters should be tuned first? | §§5.6–5.7 cover unconstrained adaptive backstepping. §§6.6.3 and 6.7.3 cover fixed constraints. Tune the virtual control and unconstrained response first, then choose $M$ and $s_{\max}$ using the required operating envelope. |

Andrea L’Afflitto, *Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques*, Springer, London, 2027. The references above follow the December 3, 2026 manuscript. [Book companion](https://adaptiveexamples.com/) · [Wiki reading material](Reading-Material)
