# Nonlinear model predictive control and MRAC augmentation

Nonlinear model predictive control (NMPC) repeatedly predicts future motion, optimizes a finite sequence of inputs, and applies its first input. It uses a nonlinear nominal model and can include limits on predicted motion and commanded inputs. Replanning uses the newest available state measurement.

This module covers NMPC by itself and its use as a baseline for robust hybrid MRAC under **Formulation 2**. The two methods have complementary roles: NMPC chooses nominal actions over a horizon; MRAC adapts feedback to the uncertainties admitted by its plant model.

**Primary source [M]:** G. M. Kumar, X. E. Casanova Pabon, and A. L’Afflitto, _Nonlinear MPC and Hybrid MRAC with Applications to Multi-Rotor UAVs_, under review, Sections II-B, III, and IV. **Adaptive-control book [B]:** Andrea L’Afflitto, _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_, Chapters 3, 4, and 9. See [Reading material](Reading-Material).

For a first reading, use Sections 1, 5, and 9–10. Sections 2–4 and 6–8 give the optimization and interconnection details.

## 1. The receding-horizon loop

At each NMPC sampling instant:

1. Initialize the prediction from the measured or estimated current state.
2. Build the reference preview and nominal model data over the horizon.
3. Compute an acceptable input plan.
4. Apply its first input until the next scheduled update.
5. Shift the plan to initialize the next numerical solve.

```mermaid
flowchart TD
    X["Measured state"] --> O["Finite-horizon optimizer"]
    R["Reference preview"] --> O
    M["Nominal prediction model"] --> O
    O --> H["First input and hold"]
    H --> P["Actuators and plant"]
    P --> X
    O --> W["Shifted plan"]
    W --> O
```

An overbar marks a **nominal prediction**, not a future measurement. Initializing $\bar z_{0|k}=x(s_k)$ does not imply that $\bar z_{1|k}$ will equal the next actual plant state.

## 2. Finite-horizon optimization

Let the nominal discrete model be

$$
\bar z_{j+1|k}=\bar f_d(\bar z_{j|k},\bar\nu_{j|k}).
$$

The map can be an exact held-input flow or a numerical approximation to a continuous nominal model. Let $N_p$ denote the horizon length. A standard problem is

$$
\begin{aligned}
\min_{\{\bar z_{j|k},\bar\nu_{j|k}\}}\quad &
\sum_{j=0}^{N_p-1}\bar\ell(\bar z_{j|k},\bar\nu_{j|k})
+\bar V_f(\bar z_{N_p|k})\\
\text{subject to}\quad &\bar z_{0|k}=\bar z_k^{\mathrm{init}},\\
&\bar z_{j+1|k}=\bar f_d(\bar z_{j|k},\bar\nu_{j|k}),\\
&\bar z_{j|k}\in\bar{\mathcal X},\quad
\bar\nu_{j|k}\in\bar{\mathcal U},\quad j=0,\ldots,N_p-1,\\
&\bar z_{N_p|k}\in\bar{\mathcal X}_f\subseteq\bar{\mathcal X}.
\end{aligned}
$$

The nominal feedback is the first planned input,

$$
\bar\mu_{\mathrm{MPC}}(\bar z_k^{\mathrm{init}})=\bar\nu_{0|k}^\star.
$$

For regulation around a nominal equilibrium $(\bar z_s,\bar\nu_s)$, common costs are

$$
\bar\ell=\tfrac12\|\bar z-\bar z_s\|_{Q_M}^2
+\tfrac12\|\bar\nu-\bar\nu_s\|_{R_M}^2,
\qquad
\bar V_f=\tfrac12\|\bar z-\bar z_s\|_{P_M}^2.
$$

Here $Q_M\succeq0$, $R_M\succ0$, and $P_M\succ0$ are known design weights. Tracking uses a reference sequence consistent with the nominal dynamics and, when needed, time-dependent terminal ingredients. An input increment penalty or slew limit requires the previous input as known data or as an augmented state.

Choose units or normalization before tuning weights: a meter of position error, a radian of attitude error, and a newton of thrust are not directly comparable numbers.

## 3. Numerical solution methods

| Method | What it does | What it does not establish by itself |
|---|---|---|
| Single shooting | Optimizes inputs and generates predicted states by integration. | Convexity or a global optimum. |
| Multiple shooting | Keeps states and inputs as variables and enforces dynamics between stages. | Feasibility without solving the resulting constraints. |
| Sequential quadratic programming (SQP) | Solves local quadratic approximations with linearized constraints. | Global convergence from an arbitrary initial plan. |
| Iterative LQR (iLQR) | Uses local linear-quadratic structure and backward/forward passes. | General state and terminal constraints through input clipping alone. |
| Real-time iteration (RTI) | Takes a limited Newton-type update per sample, using a warm start. | An optimal or feasible plan after an arbitrary large disturbance or reset. |

For SQP, if $y$ collects prediction variables, $J$ is the cost, and $c=0$, $g\leq0$ are constraints, a local step solves

$$
\begin{aligned}
\min_{\delta y}\quad &\nabla J(y)^\top\delta y+\tfrac12\delta y^\top H\delta y\\
\text{subject to}\quad &c(y)+c_y(y)\delta y=0,\\
&g(y)+g_y(y)\delta y\leq0.
\end{aligned}
$$

The matrix $H$ approximates the Lagrangian Hessian; a Gauss–Newton approximation is useful for least-squares costs. Regularization and line search improve numerical behavior. Input clipping during rollout enforces those particular input bounds, but is not a substitute for a constrained optimization method.

Warm starts are especially useful when consecutive problems change little. After a large state change, reference discontinuity, or hybrid reset, reassess feasibility and the solver's acceptance conditions.

## 4. Nominal recursive feasibility and stability

The standard argument is about the **nominal closed loop**. Suppose the problem has an attained solution and a terminal feedback $\bar\kappa_f$ satisfies, for all $\bar z\in\bar{\mathcal X}_f$,

$$
\bar\kappa_f(\bar z)\in\bar{\mathcal U},
\qquad
\bar f_d(\bar z,\bar\kappa_f(\bar z))\in\bar{\mathcal X}_f,
$$

and

$$
\bar V_f(\bar f_d(\bar z,\bar\kappa_f(\bar z)))-\bar V_f(\bar z)
\leq-\bar\ell(\bar z,\bar\kappa_f(\bar z)).
$$

Shift the preceding plan by one stage and append the terminal feedback. This is a feasible candidate from its **nominal one-step successor**. Consequently,

$$
\bar V_{N_p}^\star(\bar z_{k+1})-\bar V_{N_p}^\star(\bar z_k)
\leq-\bar\ell(\bar z_k,\bar\mu_{\mathrm{MPC}}(\bar z_k)).
$$

With a positive-definite state penalty and suitable local upper and lower value-function bounds around a feasible equilibrium, this proves nominal asymptotic stability. A linear-quadratic terminal design supplies candidates, but nonlinear terminal invariance and decrease still have to hold on the selected terminal set.

An inexact solver can retain this argument if every accepted plan is feasible and costs no more than the shifted feasible candidate. A fixed iteration count or a decreasing numerical objective alone does not establish those conditions.

Reinitialization from a disturbed physical state can produce a different problem whose feasibility must be checked again. Nominal feasibility and stability do not automatically transfer to an uncertain plant with an added adaptive input.

## 5. Use NMPC as an MRAC baseline

Consider the uncertain plant

$$
\dot x=A_i x+B_i\Lambda[u+\Theta_{i\star}^\top\Phi_i(t,x)]+\xi_i.
$$

The optimizer uses prescribed nominal data, for example

$$
\dot{\bar z}=
\bar A_i\bar z+B_i\bar\Lambda
[\bar\nu+\bar\Theta_i^\top\Phi_i(t,\bar z)].
$$

At times $s_k=t_0+kh_s$, initialize $\bar z_k^{\mathrm{init}}=x(s_k)$, compute a baseline $\beta_k$, and hold it:

$$
u_{\mathrm{BL}}(t)=\beta_k,
\qquad s_k\leq t<s_{k+1}.
$$

The actual command is

$$
u=u_{\mathrm{BL}}+u_{\mathrm{MRAC}}.
$$

For the MRAC derivation, augment the known regressor:

$$
\Phi_{b,i}=\operatorname{col}(\Phi_i,u_{\mathrm{BL}}),
\qquad
\Theta_{b,i\star}=\operatorname{col}(\Theta_{i\star},I_m).
$$

The identity block represents the known baseline contribution. Stack the mode-dependent gains and regressors as in [Formulation 2](Hybrid-MRAC-Formulation-2), and use

$$
u_{\mathrm{MRAC}}=\widehat K_b^\top\pi_{b,H},
\qquad
\dot{\widehat K}_b=
\operatorname{Proj}_{\Gamma_b}
\left(\widehat K_b,-\Gamma_b\pi_{b,H}e^\top P_iB_i\right).
$$

The baseline is a known time signal. It need not be differentiated, and a new baseline value does not change the ideal gain bank. This is the baseline-augmentation construction of [B], Chapter 3, combined with the robust hybrid analysis in Chapters 4 and 9.

If the baseline input set is compact, accepted baseline commands are bounded. An implementation must also define a bounded action if no acceptable plan is returned. Retaining a previously bounded held input preserves boundedness of that signal; it does not by itself certify safe flight or feasibility of the newly initialized optimization.

## 6. Two event schedules in the interconnection

At an ordinary NMPC update, the held baseline may jump, while the physical state, reference state, and adaptive gains remain continuous. The MRAC Lyapunov function has zero jump because it contains the tracking error and parameter error, not the held baseline.

At a synchronized physical/reset event, the Formulation 2 map gives

$$
x_{\mathrm{ref}}^+
=x^+-\rho P_+^{-1/2}P_-^{1/2}e^-,
\qquad\widehat K_b^+=\widehat K_b^-.
$$

This event contributes a nonpositive jump to the same Lyapunov function. In the single-mode reference-only implementation, the map reduces to $x_{\mathrm{ref}}^+=x-\rho e^-$.

The robust tracking bound from [M] depends on matching, bounded residuals and baseline signals, valid projection sets, event assumptions, and a complete well-posed interconnection. It does not require exact NMPC optimality. Conversely, it does not prove that the augmented input or actual state satisfies every constraint placed on the nominal prediction.

**Formulation 1** uses the series-based event schedule developed in the 2023 paper. This NMPC construction uses **Formulation 2**; see the [comparison](Hybrid-MRAC).

## 7. Multirotor models and two predictive baselines

### Physical model and force direction

Use an inertial frame whose third axis points downward. Let $R$ map body vectors into that inertial frame, $p,v$ be position and velocity, and $\omega$ be body angular velocity. The drag-only multirotor model in [M] is

$$
\dot p=v,
\qquad
m\dot v=mg e_3-TR e_3+F_D(v-w)+d_f,
$$

$$
\dot R=R\omega^\times,
\qquad
J\dot\omega=\tau-\omega^\times J\omega+d_\tau,
\qquad
F_D(a)=-d\|a\|a.
$$

Here $T\geq0$ is collective thrust, $\tau$ is realized torque, $w$ is wind velocity, and $a^\times b=a\times b$. Mass and inertia are constant in this construction. Wing lift, side force, and wing aerodynamic moments are not included in this particular multirotor prediction model.

The outer loop requests an inertial propulsive force $\mu$. When $\mu\ne0$,

$$
T_c=\|\mu\|,
\qquad b_{3d}=-\frac{\mu}{\|\mu\|}.
$$

A heading direction and $b_{3d}$ define the desired attitude where their construction is nonsingular. The inner loop must turn the vehicle to realize that thrust direction. If an attitude command needs derivatives, a smooth command generator supplies them; differentiating a zero-order-held force as if it were smooth is inappropriate.

### Outer-loop NMPC

Use $\bar z_o=\operatorname{col}(\bar p,\bar v)$ and nominal force $\bar\nu_o$:

$$
\dot{\bar p}=\bar v,
\qquad
\dot{\bar v}=g e_3+\bar m^{-1}
[\bar\nu_o+\bar F_D(\bar v-\bar w)].
$$

For a reference preview $\bar p_r,\bar v_r,\bar a_r$, the nominal feedforward force is

$$
\bar\mu_{\mathrm{ff}}
=\bar m(\bar a_r-g e_3)-\bar F_D(\bar v_r-\bar w).
$$

A stage cost penalizes position error, velocity error, and deviation from this force. Constraints can limit predicted position, speed, thrust magnitude, and tilt. For example,

$$
\bar T_{\min}\leq\|\bar\nu_o\|\leq\bar T_{\max},
\qquad
-e_3^\top\bar\nu_o\geq\|\bar\nu_o\|\cos\bar\theta_{\max}.
$$

The first planned force becomes the held outer baseline. The combined force is $\mu=u_{\mathrm{BL},o}+u_{\mathrm{MRAC},o}$.

### Inner-loop NMPC

Use nominal state $(\bar R,\bar\omega)$ and torque $\bar\nu_i$:

$$
\dot{\bar R}=\bar R\bar\omega^\times,
\qquad
\dot{\bar\omega}=\bar J^{-1}
[\bar\nu_i-\bar\omega^\times\bar J\bar\omega].
$$

A group-preserving first-order orientation update is

$$
\bar R_{j+1}=\bar R_j\exp(h_i\bar\omega_j^\times).
$$

This keeps the nominal rotation on $\mathrm{SO}(3)$. A local attitude cost can use

$$
\bar\eta=[\log(\bar R_d^\top\bar R)]^\vee,
\qquad
\bar e_\omega=\bar\omega-\bar R^\top\bar R_d\bar\Omega_d,
$$

with a continuous logarithm branch away from relative rotation angle $\pi$. A nominal moment reference is used in the torque penalty. The first planned torque becomes the held inner baseline, and $\tau_c=u_{\mathrm{BL},i}+u_{\mathrm{MRAC},i}$.

The inner preview is generated from available command-generator state and a specified nominal outer plan. It does not require knowledge of future realized disturbances or future adaptive gains.

### What remains in the MRAC residual

The outer force realization error is $\delta_f=-TR e_3-\mu$. Together with drag/wind mismatch and external loads, it enters the translational residual. The torque realization error $\delta_\tau=\tau-\tau_c$ enters the rotational residual.

The manuscript reduces the translational MRAC state to $(p,v)$ and the rotational MRAC state to $\omega$. For a general inertia with a nonzero product of inertia, its rotational reduction uses a diagonal effectiveness term plus a residual whose boundedness must hold on the operating domain. Angular-rate tracking alone does not prove global attitude convergence.

## 8. Reserve input authority for adaptation

Nominal constraints on the baseline do not constrain the sum automatically. Choose baseline and adaptive-reserve sets such that

$$
\mathcal U_{\mathrm{BL}}\oplus\mathcal U_{\mathrm{ad}}
\subseteq\mathcal U_{\mathrm{cmd}}.
$$

Here $\oplus$ denotes all pairwise vector sums. The reserve requires a bound on the adaptive command. Projection bounds gains, and a regressor bound is also needed; for example,

$$
\|u_{\mathrm{MRAC}}\|
\leq\|\widehat K_b\|_2\,\|\pi_{b,H}\|.
$$

Collective thrust and torque share the same motors. For a nominal allocation matrix $\bar G$ and rotor thrust vector $\bar f$, an admissible torque at collective thrust $\bar T_c$ must satisfy

$$
\exists\bar f\in[\bar f_{\min},\bar f_{\max}]:
\qquad
\bar G\bar f=\begin{bmatrix}\bar T_c\\\bar\nu_i\end{bmatrix}.
$$

Independent force and torque box limits can miss this coupling. Nominal allocation feasibility also needs conservative margins and a physical actuation model before it can support a claim about realized motor limits.

To certify actual state constraints, a separate robust invariant-error or constrained-control argument is needed. [Constrained MRAC](Constrained-MRAC) explains one tracking-envelope approach; combining it with NMPC requires a proof for that combined design.

## 9. Choose the simulator architecture

| Selection | Prediction and decision input | Execution |
|---|---|---|
| `quadm` + `nmpc` | Coupled vehicle prediction; individual rotor thrusts are decision variables. | Optimizer is called at controller updates; the prediction interval is a separate quantity. |
| `quadm` + `nmpc_hybrid` | Separate translational force and rotational torque predictions, each with MRAC augmentation. | Separate outer/inner solve schedules; baseline outputs are held between solves. |

The full-vehicle `nmpc` architecture and the cascaded NMPC–MRAC architecture are different controller designs. In the documented `nmpc_hybrid` implementation, `dt_outer` and `dt_inner` describe each optimizer's scheduling and prediction interval. Its contraction-based reset acts on the translational reference model.

Three time quantities matter: the physics/controller integration step, the interval between optimization updates, and the spacing of prediction nodes. The horizon duration is $N_p h_{\mathrm{pred}}$. Increasing prediction-node spacing is not universally equivalent to reducing how often the optimizer runs.

## 10. Run a useful NMPC comparison

Start with a saved nominal mission and verify model signs, units, actuator conversion, and reference preview. Tune the horizon and costs with realistic solve budgets. Then introduce nominal/physical parameter mismatch under identical conditions and compare NMPC alone with NMPC–MRAC.

Record actual and predicted motion, baseline and adaptive force/torque, solver status, solve time, accepted cost, input limits, realized motor commands, and reference resets. Report the fraction of solves meeting their deadline and acceptance conditions. A trajectory plot by itself does not reveal infeasible plans, fallback use, or missed computation deadlines.

For hybrid comparisons, separate the effects of adaptation and reference resets by changing one feature at a time. For every result, identify whether the reported error is relative to the user trajectory or the internal MRAC reference.

Use [Reading and Preserving Simulation Results](Reading-and-Preserving-Simulation-Results) to archive the mission and analysis, and [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems) to follow the force, attitude, torque, and motor interfaces.

## Technical details

For the predictive-controller implementation, parameter files, and diagnostic fields, see the [C++ source reference](Cpp-Source-Reference#airframes-and-controller-implementations), [controller parameters](Assets-Reference#controller-parameters), and [simulation logs](Simulation-Logs-Reference).

