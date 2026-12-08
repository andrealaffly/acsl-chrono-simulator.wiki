# Fixed and adaptive differentiators

A differentiator estimates the rate of change of a signal that is available as values rather than as an analytical formula. In the simulator, the signal can be the outer-loop virtual force. Its derivative is needed to generate the angular motion requested of the inner loop.

This page first develops fixed linear differentiating filters, then explains why a model-reference adaptive differentiator can be preferable when the signal dynamics are uncertain or vary substantially during a maneuver. The adaptive construction provides additional ways to shape the estimation error and handle specified uncertainties; it does not remove the fundamental sensitivity of differentiation to noise.

**Book reference:** Andrea L’Afflitto, _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_ [B], Chapter 8, “Model Reference Adaptive Observers”: Sections 8.3–8.6, especially Section 8.6.2, “Two-layer variable structure model reference adaptive observers”; Section 8.9 provides tuning guidelines. See [Reading material](Reading-Material) for the full chapter mapping.

For a first reading, use Sections 1–3 and 7–8. Sections 4–6 give the observer construction and its assumptions. For the actual UAV signal routing, read [Differentiators in the control architecture](Differentiators-in-the-Control-Architecture).

## Computational cost, tuning, and further reading

For the adaptive observer underlying the differentiator, see **Chapter 8, “Model Reference Adaptive Observers,”** in *Robust Adaptive Systems*. **§8.8, “Computational Cost of MRAO,”** treats classical (§8.8.2), two-layer (§8.8.3), and variable-structure (§8.8.4) observers and compares them in §8.8.5. These counts apply to the observer updates. The full UAV controller also runs command generation, feedback, and motor allocation.

**§8.9, “Tuning Guidelines,”** begins with an admissible Hurwitz reference matrix and the observer matching condition. It then treats the observer gain and its strict-positive-realness certificate before the remaining adaptation and robustness parameters. For the two-layer variable-structure observer used in the differentiator discussion, read §8.6.2 alongside §8.9.

For additional reading, Chapter 4 (§4.6) develops weighted projection, Chapter 7 (§7.4) develops the two-layer controller construction, and Chapter 8 (§§8.7.1–8.7.3) shows pendulum observers in isolation and in output feedback. Section 8.11 gives the chapter’s recommended literature. [Adaptive observer slides](https://adaptiveexamples.com/downloads/slides/ch08/Lecture08_Slides.pdf) · [Two-layer pendulum observer](https://adaptiveexamples.com/#ch08/two_layer_pendulum) · [MRAC with an adaptive observer](https://adaptiveexamples.com/#ch08/output_feedback_pendulum).

## 1. Fixed linear differentiating filters

For a scalar signal $s(t)$, an ideal differentiator has transfer function $H(p)=p$, where $p$ is the Laplace variable. Its gain at frequency $\Omega$ is $\Omega$. Consequently, even a small high-frequency component of a measured signal can produce a large derivative estimate. A backward difference, $(s_k-s_{k-1})/h$, has the same basic difficulty: independent sample errors are divided by the sampling interval $h$.

A realizable differentiator therefore combines differentiation with filtering. One representative second-order realization is

$$
\dot x_f=A_fx_f+B_fs,\qquad \widehat{\dot s}=C_fx_f,
$$

$$
A_f=\begin{bmatrix}0&1\\-\omega_n^2&-2\zeta_f\omega_n\end{bmatrix},
\qquad B_f=\begin{bmatrix}0\\\omega_n^2\end{bmatrix},
\qquad C_f=\begin{bmatrix}0&1\end{bmatrix},
$$

where $\omega_n>0$ and $\zeta_f>0$. With zero initial conditions,

$$
H_f(p)=\frac{\widehat{\dot S}(p)}{S(p)}
=\frac{\omega_n^2p}{p^2+2\zeta_f\omega_np+\omega_n^2}.
$$

This is a representative design, not a declaration that every controller uses these particular matrix entries. The simulator stores its chosen realizations as $A$-, $B$-, and $C$-filter matrices. The first filter state in this example is a low-pass estimate of $s$, and the second is its derivative.

For $\Omega\ll\omega_n$, $H_f(j\Omega)\approx j\Omega$. For $\Omega\gg\omega_n$, its magnitude approaches $\omega_n^2/\Omega$, so sufficiently high-frequency noise is attenuated. For a sinusoidal input, the ratio between the estimated and ideal derivative is

$$
\frac{H_f(j\Omega)}{j\Omega}
=\frac{1}{1-r^2+j2\zeta_f r},\qquad r=\frac{\Omega}{\omega_n}.
$$

This expression makes both amplitude distortion and phase lag visible. At low frequencies the phase lag is approximately $2\zeta_f\Omega/\omega_n$ radians, corresponding to an approximate delay $2\zeta_f/\omega_n$.

Increasing $\omega_n$ improves tracking of faster signal variations but passes more noise over the relevant frequency range and demands a smaller numerical integration step. Increasing damping changes the transient and frequency response. The filter remains a useful, predictable choice when the useful signal frequencies and noise spectrum are sufficiently well separated.

A jump in $s$ has no ordinary finite derivative at the jump. A filter produces a finite transient in response to it. Neither that transient nor an adaptive estimate should be interpreted as an exact classical derivative of the discontinuous signal.

## 2. Why an adaptive differentiator can be preferable

A single fixed bandwidth can be difficult to choose for a UAV command that changes from gentle motion to aggressive maneuvers, or whose dynamics change as the outer controller adapts. A low bandwidth suppresses fluctuations but delays the rotational feedforward. A high bandwidth follows rapid commands but makes noise and numerical artifacts more visible to the inner loop.

A model-reference adaptive differentiator introduces an internal dynamical model and adjusts its correction gains using an estimation error. Its potential advantages are:

- **Online correction of modeled uncertainty.** Adaptive gains can compensate specified unknown components of the signal dynamics instead of relying entirely on a fixed filter bandwidth.
- **Separate transient design.** A two-layer construction adds a model for the observation-error transient.
- **Explicit robustness mechanisms.** Projection bounds adaptive parameters, while a variable-structure term counters a matched uncertainty with a known bound.

These advantages can make the adaptive construction preferable when an appropriate signal model is available and the fixed-filter tradeoff limits closed-loop performance. They require the matching, observer-design, boundedness, and numerical conditions developed below. An adaptive differentiator does not automatically outperform a well-tuned fixed filter, identify physical parameters, or reject arbitrary measurement noise. Its gains, initialization, and switching term can themselves produce transients.

| Design | Main tuning choices | Principal tradeoff |
|---|---|---|
| Fixed linear filter | Bandwidth, damping, initial filter state | Frequency response is predictable, but fixed throughout the maneuver. |
| Model-reference adaptive differentiator | Reference model, output injection, adaptation rates, parameter bounds | Can adjust modeled corrections online, with more states and stronger design assumptions. |
| Two-layer variable-structure adaptive differentiator | Above choices plus transient model and uncertainty bound | Adds transient shaping and robust injection, with possible switching sensitivity. |

## 3. From differentiation to observation

An **observer** reconstructs a dynamical state from available outputs. A **model-reference adaptive observer (MRAO)** uses a chosen reference-model structure and adaptive gains to accommodate specified model uncertainty. A **model-reference adaptive differentiator (MRAD)** applies this idea to a signal model and extracts a derivative estimate from its internal dynamics.

The tailsitter implementation constructs, for a three-component signal $s=\mu$,

$$
z=\begin{bmatrix}q_s\\s\end{bmatrix},
\qquad \dot q_s=s,
\qquad y=C_sz,
\qquad C_s=\begin{bmatrix}0&I_3\end{bmatrix}.
$$

Thus $y=s$. Both $s$ and the internally accumulated $q_s$ are available; the desired quantity is $\dot s$. With

$$
A_0=\begin{bmatrix}0&I_3\\0&0\end{bmatrix},
\qquad B_0=\begin{bmatrix}0\\I_3\end{bmatrix},
$$

the identity $\dot z=A_0z+B_0\dot s$ holds wherever $s$ is differentiable. The simulator evolves an estimate $\widehat z$ and extracts

$$
\widehat{\dot s}=C_s\dot{\widehat z}.
$$

This identity explains the signal embedding. Applying an adaptive-observation theorem additionally requires a suitable model of the signal dynamics and verification of that theorem's assumptions. The embedding alone does not establish matching or a positive-real observer realization. In particular, an integral coordinate need not remain bounded on an infinite time interval merely because the original signal is bounded.

## 4. The model-reference observation foundations

The book develops MRAO for the deterministic model

$$
\dot x=Ax+B\Lambda\bigl[u+\Theta_\star^\top\Phi(t,x)\bigr]+\xi,
\qquad y=Cx.
$$

Here $B$ and $C$ are known, $A$, the positive diagonal matrix $\Lambda$, and $\Theta_\star$ are unknown, and $\xi$ is a bounded residual. The known input is bounded and continuous; the regressor satisfies the stated regularity and Lipschitz conditions. Controllability, observability, and the relevant matching conditions are assumptions, not consequences of choosing adaptive gains.

Write the observation error as $e_o=x-\widehat x$. A classical MRAO uses a chosen Hurwitz matrix $A_r$, output injection $L(y-C\widehat x)$, and adaptive corrections. The matching condition has the output-feedback structure

$$
A_r=A+B\Lambda K_{y\star}^{\top}C.
$$

The factor $C$ restricts which reference matrices can be matched. A Hurwitz $A_r$ alone is insufficient.

An essential condition in the book's construction is strict positive realness of the observer error channel. For $F=A_r-LC$, the associated certificate includes

$$
F^\top P+PF=-\epsilon P-W^\top W,
\qquad PB=C^\top,
\qquad P\succ0,\quad\epsilon>0.
$$

The equality $PB=C^\top$ connects the unmeasured state error in the Lyapunov derivative to the measured output error. It is the reason an adaptive update driven by that output error can cancel the state–parameter cross term. Checking only the eigenvalues of $F$ does not check this condition.

The book's “Nominal Model Reformulation for Adaptive Observation” permits replacing the nominal matrices by suitable $A_s,B_s$ and absorbing the difference into a residual. This requires a valid bound on that enlarged residual and the observer conditions for the new realization. It does not make a matching or positive-real condition unnecessary without accounting for the model change.

## 5. Two layers and variable-structure robustness

Introduce a desired observation-error transient

$$
\dot\eta_t=A_t\eta_t,\qquad \nu=e_o-\eta_t,
\qquad e_y=y-C\widehat x,
\qquad q=e_y-C\eta_t=C\nu.
$$

The additional matching condition is

$$
A_t=A_r+B\Lambda K_{g\star}^{\top}C.
$$

Here $A_t$ is Hurwitz. The two layers are the observation and transient models; they are distinct from the UAV's outer and inner physical control loops. Setting $\eta_t(t_0)=e_o(t_0)$ gives $\nu(t_0)=0$ when the initial observation error is known. General observation problems do not necessarily provide that information.

The book's two-layer variable-structure design uses

$$
\varphi_g=\operatorname{col}(-u,y,e_y),
$$

$$
\dot{\widehat x}
=A_r\widehat x+B\bigl[\beta-\widehat{\mathcal K}_g^\top\varphi_g\bigr]+Lq,
$$

$$
\dot{\widehat{\mathcal K}}_g
=\operatorname{Proj}_{\Gamma_g}
\left(\widehat{\mathcal K}_g,-\Gamma_g\varphi_gq^\top\right),
\qquad \Gamma_g\succ0.
$$

The ideal augmented gain absorbs the unknown effectiveness and matching gains, with

$$
\mathcal K_{g\star}^\top=
\begin{bmatrix}\Lambda&\Lambda K_{y\star}^\top&\Lambda K_{g\star}^\top\end{bmatrix}.
$$

For a continuous known bound

$$
\|\Lambda\Theta_\star^\top\Phi(t,x)\|\leq\rho(t),
$$

the ideal variable-structure term is

$$
\beta(t)=
\begin{cases}
\rho(t)q/\|q\|,&q\ne0,\\
0,&q=0.
\end{cases}
$$

Projection confines the estimate to a prescribed compact outer set containing its initial value; the ideal gain must lie in the associated inner set. The projection metric must match the parameter energy. See [Classical and robust MRAC](Classical-and-Robust-MRAC#6-weighted-projection-and-a-quantitative-bound) for the weighted projection construction.

### Why these terms help

Let $F_t=A_t-LC$ and $\widetilde{\mathcal K}_g=\widehat{\mathcal K}_g-\mathcal K_{g\star}$. Under matching,

$$
\dot\nu=F_t\nu+B\widetilde{\mathcal K}_g^\top\varphi_g
+B\Lambda\Theta_\star^\top\Phi-B\beta+\xi.
$$

Use the positive-real certificate for $F_t$ and

$$
V=\nu^\top P\nu+
\operatorname{tr}\bigl(\widetilde{\mathcal K}_g^\top\Gamma_g^{-1}\widetilde{\mathcal K}_g\bigr).
$$

Because $PB=C^\top$, the adaptive update cancels the mixed term involving $\widetilde{\mathcal K}_g$. The projection inequality preserves this cancellation bound. Moreover,

$$
q^\top\bigl(\Lambda\Theta_\star^\top\Phi-\beta\bigr)
\leq\|q\|\rho-\rho\|q\|=0.
$$

Consequently, with $Q_o=\epsilon P+W^\top W\succ0$,

$$
\dot V\leq-\nu^\top Q_o\nu+2\nu^\top P\xi
\leq-a\|\nu\|^2+b\|\nu\|,
$$

where $a=\lambda_{\min}(Q_o)$ and $b=2\lambda_{\max}(P)\overline\xi$. This is the mechanism behind robust observation-error bounds. The book develops uniform boundedness, ultimate neighborhoods, and practical exponential certificates of the form

$$
\|e_o(t)\|\leq R+c e^{-\alpha(t-t_0)}.
$$

The radius $R$, transient coefficient $c$, and rate $\alpha$ must be assessed together. With a persistent residual, an exponential envelope toward a neighborhood is different from exponential convergence to zero. The disturbance-free asymptotic conclusions require the additional hypotheses stated in the book, including appropriate bounded-regressor conditions. The discontinuous ideal variable-structure system is interpreted in the Filippov sense.

## 6. Connecting the theory to the implemented differentiator

The tailsitter source labels its construction `MRAD 2L VS`. Using $z$ from Section 3, it forms $\nu=z-\widehat z-\eta_t$, $y=C_sz$, and $e_y=y-C_s\widehat z$. In the notation of its gain blocks, the implemented equations have the structure

$$
u_d=s-\widehat K_y^\top y+\widehat\Theta^\top\Phi_y
-\widehat K_{gy}^\top e_y+\beta_d,
\qquad \Phi_y=s,
$$

$$
\dot{\widehat z}=A_r\widehat z+B_du_d+LC_s\nu,
\qquad \dot\eta_t=A_t\eta_t.
$$

Its gain updates are projected versions of

$$
\dot{\widehat K}_y=-\Gamma_y y(C_s\nu)^\top,
\qquad
\dot{\widehat\Theta}=-\Gamma_\Theta\Phi_y(C_s\nu)^\top,
\qquad
\dot{\widehat K}_{gy}=-\Gamma_{gy}e_y(C_s\nu)^\top.
$$

The derivative output is $C_s\dot{\widehat z}$. The code uses a scaled variable-structure correction and a small-error cutoff, and its adaptive blocks differ from the book’s §8.6.2 formulation summarized in Section 5 of this page. These are implementation choices to include when assessing the deployed design; the ideal theorem is not transferred to a gain file by the `MRAD` label alone. The [architecture page](Differentiators-in-the-Control-Architecture) identifies the exact source, selection flag, initialization interval, and downstream uses.

The offline parameter generator prepares candidate observer, transient, adaptation, and projection matrices. Its role is parameter design, whereas the C++ controller evaluates the differentiator online. Read [MATLAB engineering tools](MATLAB-Tools-Reference#4-observer-and-differentiator-parameter-tools) for their separate roles and the JSON integration contract.

## 7. What a derivative-error guarantee requires

When a desired derivative is a known linear function of an observed state, its error can be bounded directly from the state-observation error. That statement requires a signal model and output satisfying the observation theorem. For the signal embedding, let $e_o=z-\widehat z$. The implementation here takes the derivative of the observer state:

$$
\dot s-\widehat{\dot s}=C_s\dot e_o.
$$

Thus a small state-estimation error does not, by itself, imply a small derivative error. Even a smooth error converging to zero can have a derivative that does not converge to zero. A derivative claim therefore needs the error dynamics, regularity, and forcing bounds, or a theorem directly establishing differentiation performance.

For example, if $\dot\nu=F_t\nu+d$ and $e_o=\nu+\eta_t$, then

$$
\|\dot s-\widehat{\dot s}\|
\leq\|C_sF_t\|\,\|\nu\|
+\|C_sA_t\|\,\|\eta_t\|
+\|C_s\|\,\|d\|.
$$

This bound separates estimation transients from the remaining forcing. It also shows why placing observer poles farther left is not a complete derivative-accuracy argument: the same matrices multiply the residual estimation error.

Measurement noise, discontinuous commands, finite integration steps, saturation, and any smoothing or cutoff in the variable-structure term must be included in the interpretation of a numerical result. A known bounded residual supports a deterministic robustness claim; it is not automatically a stochastic noise model.

## 8. Choosing and comparing the two approaches

Start with a fixed-filter baseline. Use signals with a known derivative, including ramps, smooth sinusoids at several frequencies, and a smooth chirp or maneuver-like transient. Add the same specified noise to both methods. Compare derivative error, phase delay, peak startup error, and sensitivity to the integration step. Include the actual switch into the adaptive output if the controller uses one.

Then compare the closed-loop quantities that motivated differentiation: desired angular velocity and acceleration, attitude tracking, force-realization error, and motor saturation. A derivative trace that looks smoother can also be more delayed. Conversely, reduced derivative error may not improve flight tracking when actuator limits dominate.

Prefer the adaptive design when those tests demonstrate a useful improvement over the fixed filter and its model and robustness conditions apply. Keep the fixed filter when it already provides adequate accuracy and robustness with simpler tuning.

**Continue:** [Differentiators in the control architecture](Differentiators-in-the-Control-Architecture), [Reading material](Reading-Material), or [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation).

## Implementation sources

The implementation discussion refers to revision `1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56`.

- [Tailsitter geometric MRAC: fixed filter, adaptive differentiator, and output selection](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-geometric/mrac-geometric-tailsitter.cpp#L502-L623).
- [Control-input differentiator parameter generator](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-differentiator-mu-tran-tuner/adaptive_translational_control_input_differentiator_parameter_generator.m).
- [QUADM geometric MRAC: fixed force-derivative filter](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L406-L423).
