# Reading material

The Fundamentals of feedback control and observation modules contain their own explanations, equations, and examples. The references below provide the underlying derivations and further reading; no externally hosted tutorial page is needed to read the modules.

## PID feedback

Karl J. Åström and Richard M. Murray, *Feedback Systems*, discuss proportional, integral, and derivative action, PID tuning, derivative filtering, and integral windup. The simulator example applies these ideas to the QRBP attitude and position loops. [Authors’ PID chapter](https://fbswiki.org/wiki/index.php/PID_Control) · [PID and PD control](PID-and-PD-Control)

## The adaptive-control book

**[B] Andrea L’Afflitto. _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_. Springer, London, 2027.**

The backstepping and GA-tuning references use the compiled manuscript dated 3 December 2026. The earlier module references were checked against the 2 November 2026 manuscript. The book companion provides presentation slides and worked MATLAB examples organized by chapter. [AdaptiveExamples.com](https://adaptiveexamples.com/).

| Module | Book chapter | Sections to consult |
|---|---|---|
| [Classical and robust MRAC](Classical-and-Robust-MRAC) | Chapter 3, “Direct Model Reference Adaptive Control” | “Problem Formulation”; “Control Law and Adaptive Laws”; “Classical Direct MRAC Framework”; “MRAC Laws to Improve a Baseline Controller”; “Tuning Guidelines” |
| [Classical and robust MRAC](Classical-and-Robust-MRAC) | Chapter 4, “Robust Direct Model Reference Adaptive Control” | Dead-zone, $\sigma$-, and $e$-modifications; “Robust MRAC via Continuous Convex Projection Operator”; “Robustness to State and Tracking Error Measurements” |
| [Adaptive backstepping and constrained adaptive backstepping](Adaptive-Backstepping) | Chapter 5, “Robust Adaptive Backstepping Control” | §5.3 (Theorem 5.1 and Algorithm 5.1), §5.4.2 (Theorem 5.3 and Algorithm 5.2), and §5.5.3 (rigid-body attitude example). |
| [Constrained adaptive backstepping](Adaptive-Backstepping#a-time-invariant-constraint-on-the-backstepping-error) | Chapter 6, “Adaptive Control with Constraints” | §§6.5.1–6.5.2 (Theorem 6.8 and Algorithm 6.7), §6.5.4 (Theorem 6.10), and §6.7.3 (tuning). |
| [Two-layer MRAC](Two-Layer-MRAC) | Chapter 7, “Fast Transients in Adaptive Control” | “Two-Layer Model Reference Adaptive Control”; “Robust Two-Layer Model Reference Adaptive Control”; “Constrained Two-Layer Model Reference Adaptive Control” |
| [Constrained MRAC](Constrained-MRAC) | Chapter 6, “Adaptive Control with Constraints” | “MRAC with Constraints on the Tracking Error”; “Robust MRAC with Constraints on the Tracking Error”; “Funnel Model Reference Adaptive Control”; “Tuning Guidelines” |
| [Constrained MRAC](Constrained-MRAC) | Chapter 10, “Variable-Structure Adaptive Control” | “Variable Structure MRAC”; “Variable-Structure MRAC with Tracking-Error Constraints” |
| [Formulation 1](Hybrid-MRAC-Formulation-1) | Chapter 9 for the broader topic; [H23] for this distinct formulation | Hybrid systems and LaSalle–Yoshizawa background; the paper's event schedule is identified separately below. |
| [Formulation 2](Hybrid-MRAC-Formulation-2) | Chapter 9, “Adaptive Control for Hybrid Dynamical Systems” | “Elements of Hybrid Systems Theory”; “MRAC for Hybrid Systems”; “Robust MRAC for Hybrid Systems”; “Tuning Guidelines” |
| [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators) | Chapter 8, “Model Reference Adaptive Observers” | Sections 8.2–8.4: problem formulation, MRAO construction, and nominal-model reformulation; Section 8.5: two-layer MRAO; Sections 8.6.1–8.6.2: variable-structure and two-layer variable-structure MRAO; Sections 8.8–8.9: computational cost and tuning |
| [Differentiators in the control architecture](Differentiators-in-the-Control-Architecture) | Chapter 8, with Chapters 3 and 4 for the surrounding controllers | Observer assumptions and error bounds in Sections 8.2–8.6.2; implementation choices and tuning in Sections 8.8–8.9; use the controller-specific source map on the architecture page |
| [NMPC–MRAC](Nonlinear-Model-Predictive-Control) | Chapters 3, 4, and 9 | Baseline augmentation, weighted projection, fixed gain banks, and hybrid reference resets |

The book supplies the adaptive-control foundations. The NMPC optimal-control problem and the detailed multirotor NMPC–MRAC interconnection in these modules are drawn from [M], with the general NMPC references below.

## Genetic algorithm gain tuning

The simulator's [GA tuning workflow](Controller-Parameters-and-Gain-Tuning) and [Python reference](Python-Gain-Tuning-Reference) use **Chapter 3, “Direct MRAC,” §3.9, “Tuning Guidelines,” of [B]** for the MRAC design context. The section motivates simulation-based numerical tuning of a nonconvex problem, including genetic algorithms and gain parameterizations that preserve positive definiteness. Start from gains obtained by hand tuning or adapted from a similar vehicle, then use the simulator to evaluate the candidate designs.

| Topic | Location in the December 3, 2026 manuscript |
|---|---|
| Reference-model, baseline-controller, and adaptive-rate choices; nominal tuning conditions | Chapter 3, §3.9, “Tuning Guidelines.” |
| Symmetric positive-definite matrix written as $G=LL^{\mathsf T}$, where $L$ is lower triangular with strictly positive diagonal entries | Proposition 3.1 and equation (3.65). |
| Cholesky factors for $\Gamma$ and $Q$ and bounds on the entries searched by the optimizer | Discussion following Proposition 3.1 and equations (3.66)–(3.67). |
| Overshoot, tracking-error, control-effort, and weighted cost functions for GA tuning | Equations (3.68)–(3.72). |

The book's objectives provide design guidance. The simulator's current implementation uses sample RMS user-trajectory tracking errors and normalized motor-command effort; their definitions and baseline normalization appear in the [GA objective reference](Python-Gain-Tuning-Reference#3-what-the-ga-minimizes). The companion site also provides the [Chapter 3 GA-tuning example](https://adaptiveexamples.com/#ch03/GAtuning).

For the evolutionary algorithm itself, see K. Deb, A. Pratap, S. Agarwal, and T. Meyarivan, “A Fast and Elitist Multiobjective Genetic Algorithm: NSGA-II,” *IEEE Transactions on Evolutionary Computation*, 6(2), 182–197, 2002, [doi:10.1109/4235.996017](https://doi.org/10.1109/4235.996017). The [GA theory discussion](Python-Gain-Tuning-Reference#4-genetic-algorithm-theory-relevant-to-this-feature) connects nondominated sorting, elitism, crossover, mutation, and diversity preservation to this feature.

## Computational cost and tuning by chapter

| Book topic | Computational cost | Tuning guidelines | Recommended additional reading in that chapter | Slides and worked examples |
|---|---|---|---|---|
| Classical direct MRAC | §3.7 | §3.9 | §3.13 | [Chapter 3 companion](https://adaptiveexamples.com/#ch03) |
| Robust direct MRAC | §4.9 | §4.10 | §4.12 | [Chapter 4 companion](https://adaptiveexamples.com/#ch04) |
| Adaptive backstepping | §5.6 | §5.7 | §5.9 | [Chapter 5 companion](https://adaptiveexamples.com/#ch05) |
| Constrained adaptive control | §6.6 | §6.7 | §6.9 | [Chapter 6 companion](https://adaptiveexamples.com/#ch06) |
| Two-layer and fast-transient MRAC | §7.9 | §7.10 | §7.12 | [Chapter 7 companion](https://adaptiveexamples.com/#ch07) |
| Model reference adaptive observers | §8.8 | §8.9 | §8.11 | [Chapter 8 companion](https://adaptiveexamples.com/#ch08) |
| Hybrid adaptive control | §9.10 | §9.11 | §9.13 | [Chapter 9 companion](https://adaptiveexamples.com/#ch09) |

## Reading path for adaptive observation and differentiation

Start with [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators) for the linear-filter baseline, the bandwidth/lag/noise tradeoff, and the reason to introduce adaptation. Then use **Chapter 8, “Model Reference Adaptive Observers,” of [B]** in this order:

| Reading | Purpose |
|---|---|
| **8.2, “Problem Formulation”** | Identify the measured output, admissible uncertainty, and observation objective. |
| **8.3, “Model Reference Adaptive Observers”** | Study the reference-model construction, matching conditions, output-error correction, projected adaptation, and practical error bounds. |
| **8.4, “Nominal Model Reformulation for Adaptive Observation”** | Understand why an alternative nominal representation may be needed and how it changes the residual uncertainty bound. |
| **8.5, “Two-Layer Model Reference Adaptive Observers”** | Separate the desired transient model from the remaining observation error. |
| **8.6, “Adaptive Variable Structure Observers”** | Read **8.6.1, “Variable structure model reference adaptive observers,”** followed by **8.6.2, “Two-layer variable structure model reference adaptive observers,”** for the robust correction and its hypotheses. |
| **8.8, “Computational Cost of MRAO,” and 8.9, “Tuning Guidelines”** | Assess implementation cost, design feasibility, projection sets, adaptation rates, noise sensitivity, and the complete error certificate. |

These chapter and section numbers follow the compiled 2026 book manuscript. Chapter 4, §4.6, supplies the continuous convex projection background. The [architecture page](Differentiators-in-the-Control-Architecture) maps these ideas to the implemented differentiator without treating every fixed filter as an adaptive observer or transferring an observer theorem to a derivative estimate without checking its hypotheses.

## The two hybrid sources

**Formulation 1** refers to the 2023 paper [H23]. **Formulation 2** refers to the book-based hybrid construction used with NMPC in [M].

**[H23] Andrea L’Afflitto.** “Model reference adaptive control for nonlinear time-varying hybrid dynamical systems.” _International Journal of Adaptive Control and Signal Processing_, vol. 37, no. 8, pp. 2162–2183, 2023. [https://doi.org/10.1002/acs.3631](https://doi.org/10.1002/acs.3631).

[Formulation 1](Hybrid-MRAC-Formulation-1) uses Section 5: the matched hybrid error model, a fixed adaptive gain bank, accumulated jump-energy and flow-dissipation quantities, and reference-reset energy decrements selected from a convergent series. The paper's Theorem 4 states its MRAC result under the associated hypotheses.

**[M] G. M. Kumar, X. E. Casanova Pabon, and A. L’Afflitto.** _Nonlinear MPC and Hybrid MRAC with Applications to Multi-Rotor UAVs_. Under review.

| Manuscript location | Material used in these modules |
|---|---|
| Section II-A | Formulation 2: robust hybrid MRAC, weighted projection, fixed gain bank, synchronized contraction resets, and baseline augmentation. |
| Section II-B | Nominal NMPC problem, transcription, numerical solution, terminal conditions, and nominal feasibility/stability. |
| Section III | Held NMPC baseline, adaptive augmentation, separate physical and sampling events, and robust tracking analysis. |
| Section IV-A | Multirotor rigid-body model, NED force convention, and outer/inner-loop arrangement. |
| Section IV-B | Translational and angular-rate reductions to MRAC form and the associated residual terms. |
| Section IV-C | Outer/inner NMPC models, input holds, nominal allocation constraints, and adaptive-input reserves. |

## General NMPC references

**[RMD] J. B. Rawlings, D. Q. Mayne, and M. M. Diehl.** _Model Predictive Control: Theory, Computation, and Design_. 2nd ed., Nob Hill Publishing, 2017. [Authors' book page](https://sites.engineering.ucsb.edu/~jbraw/mpc/index.html).

**[CA98] H. Chen and F. Allgöwer.** “A quasi-infinite horizon nonlinear model predictive control scheme with guaranteed stability.” _Automatica_, 34(10), 1205–1217, 1998.

**[SMR99] P. O. M. Scokaert, D. Q. Mayne, and J. B. Rawlings.** “Suboptimal model predictive control (feasibility implies stability).” _IEEE Transactions on Automatic Control_, 44(3), 648–654, 1999.

**[LT04] W. Li and E. Todorov.** “Iterative linear quadratic regulator design for nonlinear biological movement systems.” _Proceedings of ICINCO_, 2004.

**[TMT14] Y. Tassa, N. Mansard, and E. Todorov.** “Control-limited differential dynamic programming.” _Proceedings of IEEE ICRA_, 2014.

**[D02] M. Diehl, H. G. Bock, J. P. Schlöder, R. Findeisen, Z. Nagy, and F. Allgöwer.** “Real-time optimization and nonlinear model predictive control of processes governed by differential-algebraic equations.” _Journal of Process Control_, 12(4), 577–585, 2002.

**[D05] M. Diehl, R. Findeisen, F. Allgöwer, H. G. Bock, and J. P. Schlöder.** “Nominal stability of real-time iteration scheme for nonlinear model predictive control.” _IEE Proceedings—Control Theory and Applications_, 152(3), 296–308, 2005.

These works are identified in [M]. The terminal-set discussion relates to [RMD] and [CA98]; feasible suboptimal-plan acceptance to [SMR99]; iLQR and input constraints to [LT04] and [TMT14]; and real-time iteration to [D02] and [D05].

## Simulator source

The adaptive backstepping pages cite simulator revision `d8c90e6f41a02b87e8d07425aeece8f718d6a43e`. The PID and PD fundamentals and architecture pages citeThe PID and PD fundamentals and architecture pages cite simulator revision **`a7cf465e78686add91bbebc5457bde4476af0fa6`**. The earlier implementation mappings cite **`1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56`**. A mathematical topic and a registered controller selection are not necessarily the same thing.

| Topic | Source |
|---|---|
| QUADM adaptive backstepping and constraint selection | [Rotational controller](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L512-L593) · [Shared gains file](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/chrono-assets/parameters/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json#L158-L193) |
| Platform/controller selections | [Controller registry](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp) |
| Adaptive updates and the two hybrid reset helpers | [Adaptive-law utilities](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/adaptive-laws.hpp) |
| Parameter projection utilities | [Projection operators](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/projection-operator.hpp) |
| Tailsitter series-based hybrid controller | [Tailsitter `mrac_hybrid`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-hybrid/mrac-hybrid-tailsitter.cpp) |
| Full-vehicle NMPC | [QUADM `nmpc`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp) |
| Cascaded NMPC with adaptive augmentation | [QUADM `nmpc_hybrid`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc-hybrid/nmpc-hybrid-quadm.cpp) |
| EBCI architecture | [QUADM `mrac_geometric_na_ebci`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric-na-ebci/mrac-geometric-na-ebci-quadm.cpp) |

For the user workflow and signal interfaces, see [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems), [Supported Platforms and Controllers](Supported-Platforms-and-Controllers), and [Reading and Preserving Simulation Results](Reading-and-Preserving-Simulation-Results).

## Technical details

For file-level implementation references, see the [C++ controller index](Cpp-Headers-Reference#controller-source-index) and [dependency and interface revisions](Libraries-and-Lockstep-Reference).

