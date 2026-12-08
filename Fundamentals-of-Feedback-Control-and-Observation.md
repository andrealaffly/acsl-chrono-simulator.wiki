# Fundamentals of feedback control and observation

Start with [PID and PD control](PID-and-PD-Control) to see how position error, velocity error, and accumulated position error enter a fixed-gain controller. The three standalone QRBP controllers apply this law to the user trajectory. Its geometric MRAC controller uses the same feedback terms to track an internal reference model and adds an adaptive correction.

Adaptive control updates a control law while a system operates. In this simulator, the purpose is to make a UAV follow a prescribed response despite uncertainty in quantities such as mass, aerodynamic coefficients, or control effectiveness. The physical UAV evolves in Project Chrono; the adaptive controller evolves its own reference models, parameter estimates, and filters.

Adaptive observation estimates signals or states using a dynamical model and online adaptation. Here it also supplies an adaptive differentiator for the outer-loop force command, so the rotational loop can receive angular-rate references. Observation error, tracking error, and derivative-estimation error are distinct quantities.

These modules explain the controller and observer families from two perspectives. **For a first reading**, use the introductory sections, examples, and experiment guidance. **For a detailed reading**, continue through the models, adaptive laws, assumptions, and Lyapunov arguments. All explanations and equations are contained in these Markdown pages.

The principal adaptive-control reference is **Andrea L’Afflitto, _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_**, cited here as **[B]**. Chapter references follow the 2026 manuscript. The NMPC material also draws on the manuscript **_Nonlinear MPC and Hybrid MRAC with Applications to Multi-Rotor UAVs_ [M]**, under review. Full citations and chapter-to-module mappings appear in [Reading material](Reading-Material).

## 1. Choose a module

| Module | Main question | Main reference |
|---|---|---|
| [PID and PD control](PID-and-PD-Control) | What do the three gains do, and how should the attitude and position loops be tuned? | [PID reading](Reading-Material#pid-feedback) and [QRBP implementation](UAV-Control-System-Architecture#standalone-pid-and-pd-controllers-on-the-qrbp) |
| [Classical and robust MRAC](Classical-and-Robust-MRAC) | How does a controller adapt, and how are disturbances handled? | [B], Chapters 3 and 4 |
| [Adaptive backstepping and constrained adaptive backstepping](Adaptive-Backstepping) | How does a virtual angular velocity stabilize attitude, and how can its tracking error be constrained? | [B], §§5.3, 5.4.2, 5.5.3 and 6.5.1–6.5.4 |
| [Two-layer MRAC](Two-Layer-MRAC) | How can the desired tracking-error transient be designed separately from the reference trajectory? | [B], Chapter 7 |
| [Constrained MRAC](Constrained-MRAC) | How can the tracking error remain inside a prescribed envelope? | [B], Chapter 6; related extensions in Chapters 7 and 10 |
| [Hybrid MRAC: choosing between Formulations 1 and 2](Hybrid-MRAC) | Which hybrid formulation applies, and what does a reference reset do? | [B], Chapter 9; [H23] |
| [Formulation 1](Hybrid-MRAC-Formulation-1) | How do accumulated jump energy and a convergent series determine additional reference resets? | [H23], Section 5 |
| [Formulation 2](Hybrid-MRAC-Formulation-2) | How do reference resets contract tracking-error energy, including in an NMPC–MRAC architecture? | [B], Chapter 9; [M], Sections II-A and III |
| [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators) | How do linear filters approximate derivatives, and when can model-reference adaptive observation improve the estimate? | [B], Chapter 8, especially Sections 8.3–8.6.2 and 8.9; see [Reading material](Reading-Material) |
| [Nonlinear MPC and its MRAC augmentation](Nonlinear-Model-Predictive-Control) | How does a predictive baseline plan motion, and how can MRAC augment it? | [M], Sections II-B–IV |

**Hybrid naming:** Formulation 1 is the 2023-paper approach; Formulation 2 is the book-based approach used with NMPC.

**Reading paths**

- **Tune a fixed-gain controller.** Read [PID and PD control](PID-and-PD-Control), then follow the [QRBP architecture](UAV-Control-System-Architecture#standalone-pid-and-pd-controllers-on-the-qrbp) from position error to motor commands.
- **Understand adaptive augmentation.** Read [PID and PD control](PID-and-PD-Control) followed by [Classical and robust MRAC](Classical-and-Robust-MRAC). Continue to two-layer, constrained, or hybrid MRAC for the design of interest.
- **Study prediction or observation.** For a predictive baseline, begin with [Nonlinear MPC](Nonlinear-Model-Predictive-Control). For command derivatives, begin with [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators) and follow its fixed-filter example into adaptive observation.

## 2. Keep three models separate

| Model | Role | Typical uncertainty treatment |
|---|---|---|
| **Chrono plant model** | Produces the simulated vehicle motion and physical interaction with the environment. | Physical parameters and enabled loads define the simulated experiment. |
| **MRAC reference model** | Defines the response the controlled state should follow. | Its matrices and initial state are design choices. |
| **NMPC prediction model** | Predicts candidate future trajectories over a finite horizon. | Uses prescribed nominal parameters and available estimates or previews. |

Changing a nominal mass in a controller changes its calculations. Changing the physical vehicle mass changes the plant. These are different experiments.

Let $x$ be the controlled plant state and $x_{\mathrm{ref}}$ the MRAC reference-model state. In the MRAC modules,

$$
e=x-x_{\mathrm{ref}}.
$$

If $x_{\mathrm{user}}$ denotes the requested motion, then

$$
x-x_{\mathrm{user}}
=(x-x_{\mathrm{ref}})+(x_{\mathrm{ref}}-x_{\mathrm{user}}).
$$

In standalone QRBP position control the feedback error is measured position minus user-requested position. In MRAC, the first term measures plant-to-model tracking. The second measures how the internal model follows the user's request. Record both when comparing controllers, especially when the reference model can reset.

## 3. Shared notation

| Symbol | Meaning |
|---|---|
| $x\in\mathbb R^n$, $u\in\mathbb R^m$ | Controlled plant state and input |
| $K_p,K_i,K_d$ | Fixed proportional, integral, and derivative feedback gains in a PID loop ($K_i=0$ for PD) |
| $r\in\mathbb R^m$ | Command driving the MRAC reference model |
| $A_{\mathrm{ref}}$, $B_{\mathrm{ref}}$ | Known reference-model matrices |
| $\Phi(t,x)\in\mathbb R^N$ | Known regressor containing measurable functions |
| $K_\star$, $\widehat K$ | Ideal constant gain matrix and its adaptive estimate |
| $\widetilde K=\widehat K-K_\star$ | Parameter error used in analysis |
| $P\succ0$, $Q\succ0$ | Matrices satisfying a Lyapunov equation |
| $\Gamma\succ0$ | Adaptation-rate matrix |
| $\xi$ | Residual disturbance outside the exact parameterization |
| $\sigma(t)$ | Discrete plant-mode label |
| $t^-$, $t^+$ | Values immediately before and after an event |
| $\bar z$, $\bar\nu$ | Nominal NMPC prediction state and decision input |

The subscript $\star$ distinguishes an ideal gain from its estimate. It does not imply the controller knows that gain. A superscript $\top$ denotes transpose, $\operatorname{col}$ stacks vectors or matrices vertically, and $\|v\|_W^2=v^\top Wv$. Unless specified otherwise, vector norms are Euclidean.

## 4. What each guarantee means

| Statement | What it establishes |
|---|---|
| $e(t)\to0$ | Asymptotic tracking of the reference model, under the stated hypotheses. |
| $\limsup_{t\to\infty}\lVert e(t)\rVert \leq R$ | An ultimate tracking neighborhood; it is not an all-time error limit. |
| $e(t)\in\mathcal E(t)$ for all $t$ | An invariant tracking-error envelope, including the transient. |
| $\widehat K(t)\in\mathcal K$ | A bound on adaptive gains; actuator limits require additional information. |
| Nominal recursive feasibility | A feasible NMPC plan remains available along the specified nominal closed loop. |
| A reference reset reduces $e^\top Pe$ | The internal target moves so the measured plant-to-model error decreases instantaneously. |

An adaptive parameter need not converge to the physical coefficient it resembles. Tracking and parameter identification are different goals. Identification requires additional excitation and identifiability conditions.

## 5. Relate the modules to simulator choices

Select both the **platform** and **controller** in the simulator. [Reading material](Reading-Material#simulator-source) identifies the source revisions used for these mappings.

| Selection or topic | Connection to these modules |
|---|---|
| `qrbp` + `pid_omega`, `pid_quaternion`, or `pid_geometric` | Standalone translational PID. The attitude loop uses Euler PID, quaternion PD, or geometric PD, respectively. |
| `mrac_omega`, `mrac_geometric` | MRAC organized around the platform's translational and rotational loops. |
| `tailsitter` + `mrac_hybrid` | Hybrid reference resetting using a series-based construction associated with Formulation 1. |
| `quadm` + `backstepping_geometric` | Translational MRAC with an adaptive backstepping attitude loop. The gains select the unconstrained or fixed-ellipsoid update. See [Adaptive backstepping on the QUADM](QUADM-Adaptive-Backstepping-Architecture). |
| `quadm` + `nmpc` | Full-vehicle NMPC with individual rotor-thrust decision variables. |
| `quadm` + `nmpc_hybrid` | Separate force and torque NMPC baselines with adaptive augmentation and a contraction-based translational reference reset. |
| `quadm` + `mrac_geometric_na_ebci` | MRAC with an additional non-adaptive error-bounding control input (EBCI). |
| Tailsitter adaptive force differentiator | A two-layer, variable-structure adaptive differentiator inside the command generator; selection depends on the controller gains. See [Differentiators in the control architecture](Differentiators-in-the-Control-Architecture). |
| `quadm` + `mrac_geometric_2l` | Two-layer MRAC in translation, registered at `41dc8b09e2021092e33547b55f7c702fa54ffe35`. See the [implementation map](Two-Layer-MRAC#quadm-implementation-map); the inner loop remains ordinary geometric/body-rate MRAC. |
| Constrained MRAC | A design framework for tracking-error envelopes; it is not a separate registered controller selection in the documented revision. |

The two physical loops of a multirotor are different from the two layers of two-layer MRAC or a two-layer adaptive observer. Likewise, EBCI, gain projection, and an invariant tracking-error envelope have different purposes.

For interfaces, frames, and actuator conversion, continue to [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems). For the complete selection matrix, use [Supported Platforms and Controllers](Supported-Platforms-and-Controllers).

## 6. Design a useful comparison

Keep the physical vehicle, mission, initial conditions, disturbances, actuator limits, and numerical settings fixed while changing the controller feature under study. Save the complete mission and gains with each run.

Measure plant-to-user tracking, control effort, and actuator saturation. For the standalone PID and PD controllers, compare settling time, overshoot, and residual error after a hold. For MRAC, also measure plant-to-model tracking. For hybrid MRAC, include reset times and both sides of each reference jump. For NMPC, include solve times and accepted-plan status. For constrained MRAC, include the envelope margin throughout the run.

Use [Reading and Preserving Simulation Results](Reading-and-Preserving-Simulation-Results) for the common experiment workflow and [Controller Parameters and Gain Tuning](Controller-Parameters-and-Gain-Tuning) for repeatable tuning. A simulation demonstrates behavior for the tested conditions; the mathematical guarantee depends on the assumptions in the relevant module.

## Technical details

[C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

