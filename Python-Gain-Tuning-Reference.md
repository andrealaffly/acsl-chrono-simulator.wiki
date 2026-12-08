# Genetic algorithm gain tuning: Python reference

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Controller parameters and gain tuning](Controller-Parameters-and-Gain-Tuning)

**Source review:** December 7, 2026. Implementation details refer to repository revision [1bd727982e0c361529c6c93a4a650a8c834a6034](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1bd727982e0c361529c6c93a4a650a8c834a6034), including `python-modules/ga/`, the GA configuration, and the graphical interface. Algorithm references appear at the end of this page.

## 1. Purpose of the gain-tuning feature

The simulator implements **offline controller gain tuning using genetic algorithms (GAs)**. The user selects controller parameters, their admissible ranges, and a simulation mission. The tuner evolves a population of candidate parameter sets, evaluates each candidate by running the compiled simulator, and uses the resulting flight performance to construct subsequent generations. Its default algorithm is **NSGA-II**, which searches for tradeoffs between position tracking, velocity tracking, and motor-command effort.

**Genetic algorithms are used because the underlying gain-tuning problem is nonconvex and GA is a gradient-free optimization method.** The dependence of closed-loop performance on the gains involves nonlinear vehicle dynamics, the controller, actuator saturation, and failure penalties. The resulting objective functions can have multiple local minima and need not be smooth. A GA searches using simulated performance evaluations without requiring convexity or derivatives of the objectives with respect to the gains.

The Python package supplies the evolutionary search and experiment management. Project Chrono and the C++ controller supply the closed-loop response used to evaluate each candidate. The simulation therefore acts as the performance evaluator for each proposed set of gains.

The search is **hot-started from hand-tuned gains or gains adapted from a similar vehicle**. These gains are installed as the active baseline before starting the session. They seed the first population and determine the center of the bounded search domain, as detailed in Section 2.4. For MRAC-specific tuning guidance, see [L’Afflitto, Chapter 3, Section 3.9, “Tuning Guidelines”](#book-reference).

A tuning session changes selected, fixed controller settings **between simulations**. If the selected controller is adaptive, its adaptive estimates still evolve according to its own adaptation law **within each simulation**. For example, a GA may tune an adaptation-rate matrix, while the MRAC law updates its parameter estimates during flight. These are two distinct update mechanisms.

Both translational and rotational controller parameters can be selected. The shipped objectives assess translational tracking and normalized motor commands; they do not include a separate attitude-error objective. A change to rotational gains is therefore judged through its effect on these measured closed-loop quantities.

This page explains the optimization problem, the relevant GA theory, and the practical workflow before mapping these concepts to the Python implementation.

## 2. From controller gains to a chromosome

### 2.1 Genes, candidates, and the search domain

Let $g\in\mathbb R^d$ denote a vector of **genes**, or chromosome. The decoder maps $g$ into a complete controller gains file, denoted by $\theta=D(g)$. Untuned entries retain their baseline values. A **candidate**, or individual, is one such vector together with its decoded gains and measured performance. A **population** contains several candidates evaluated during a generation.

The bounded search domain is

$$
\mathcal G=\left\lbrace g\in\mathbb R^d:g_{\min,i}\leq g_i\leq g_{\max,i},\quad i=1,\ldots,d\right\rbrace.
$$

The representation matters: a matrix selected in `scaling` mode contributes one gene, whereas a full symmetric positive-definite $n\times n$ matrix contributes $n(n+1)/2$ genes. Increasing the number of genes gives the search more freedom and increases the amount of exploration needed.

The codec discovers matrix entries stored as dictionaries containing `scaling_coef` and `matrix`, and nonzero numeric scalar entries. Boolean switches are excluded. A plain numeric list without the matrix wrapper is not independently discovered as a tunable vector. Dotted paths identify parameters, for example `TRANSLATIONAL.KP_translational`; the default exclusion pattern is `*filter*`.

| Tuning mode | What changes | Number of genes and preserved structure |
|---|---|---|
| `scaling` | The matrix's positive `scaling_coef` | One gene; the raw matrix and its relative entries stay fixed. |
| `diagonal` | Each nonzero diagonal entry of a square matrix | One gene per nonzero diagonal entry; off-diagonal entries and zero entries stay fixed. |
| `elements` | Each nonzero matrix entry | One gene per nonzero entry; existing zeros stay zero. Symmetry is not generally preserved. |
| `full` | A Cholesky factor of a symmetric positive-definite raw matrix | $n(n+1)/2$ genes; reconstruction can introduce off-diagonal coupling. The scaling coefficient stays fixed. |
| `value` | A nonzero scalar | One gene; the original sign is retained. Integer-valued JSON entries are rounded to nonzero integers. |

Choose entries that the selected C++ controller actually uses. Structural discovery of a JSON field does not establish its control-theoretic role.

### 2.2 Why most genes use logarithmic coordinates

For a nonzero parameter $v$ with baseline $v_0$, the logarithmic encoding is

$$
g_0=\log\lvert v_0\rvert,\qquad
v(g)=\operatorname{sgn}(v_0)\exp(g).
$$

With `bound_factor` $b>1$, the bounds become

$$
g_0-\log b\leq g\leq g_0+\log b,
\qquad
\frac{\lvert v_0\rvert}{b}\leq\lvert v(g)\rvert\leq b\lvert v_0\rvert.
$$

Thus, `bound_factor: 2.0` explores half to twice the baseline magnitude. The sign is fixed, and a zero entry cannot be activated by these logarithmic modes. Bounds are applied before output rounding.

This encoding makes changes relative to a parameter's scale: adding $\delta$ to a gene multiplies its magnitude by $\exp(\delta)$. It is useful when controller parameters have very different magnitudes. Random sampling uniformly in a logarithmic gene also gives equal probability to equal multiplicative intervals, rather than equal additive intervals in the physical gain.

### 2.3 Positive-definite matrices and Cholesky factorization

MRAC design involves symmetric positive-definite matrices, including the adaptive-rate matrix $\Gamma$ and the weighting matrix $Q$ in the algebraic Lyapunov equation. Their entries cannot be varied arbitrarily if positive definiteness is to be preserved. **Cholesky factorization** provides the parameterization

$$
\Gamma=L_\Gamma L_\Gamma^{\rm T},\qquad
Q=L_Q L_Q^{\rm T},
$$

where $L_\Gamma$ and $L_Q$ are lower-triangular matrices with strictly positive diagonal entries. Their strictly lower-triangular entries may have either sign. The precise requirement on each triangular factor is a positive diagonal; the symmetric product of the factor and its transpose is positive definite. See [Chapter 3, Section 3.9, Proposition 3.1 and equations (3.65)–(3.67)](#book-reference).

The tuner's `full` mode uses this construction for a selected raw matrix. It factors the baseline as $M_0=L_0L_0^{\rm T}$, then evolves the independent entries of $L$. Diagonal entries are represented logarithmically, so they remain positive; strictly lower-triangular entries are represented linearly. Each candidate matrix is reconstructed as

$$
M(g)=L(g)L^{\rm T}(g),\qquad L_{ii}(g)>0.
$$

The positive diagonal makes $L(g)$ nonsingular. Consequently, for every nonzero $x\in\mathbb R^n$,

$$
x^{\rm T}M(g)x
=x^{\rm T}L(g)L^{\rm T}(g)x
=\lVert L^{\rm T}(g)x\rVert_2^2>0.
$$

This proves positive definiteness in exact arithmetic; symmetry follows directly from the product. The parameterization lets the GA tune an adaptive-rate matrix by searching over triangular-factor entries while enforcing positivity of the diagonal. The decoder reconstructs the full matrix before writing the controller gains file.

For an off-diagonal factor entry, the implemented interval has center $(L_0)_{ij}$ and half-width

$$
\Delta_{ij}=\sqrt{(L_0)_{ii}(L_0)_{jj}}\left(1-\frac{1}{b}\right),\qquad i>j.
$$

Accordingly, `bound_factor` does not directly bound every reconstructed matrix entry or eigenvalue by that same factor. The codec rounds tuned values to six significant digits; check the saved matrix's eigenvalues when using poorly conditioned matrices. Positive definiteness of the effective scaled matrix also requires a positive retained scaling coefficient.

For a positive diagonal matrix, `diagonal` mode preserves positive definiteness. Changing only the diagonal of a matrix with fixed off-diagonal coupling does not generally do so. Use a representation consistent with the controller's required matrix structure.

**Implementation:** [gain encoding and decoding][src-codec], [gain formatting][src-format].

### 2.4 Hot start from existing controller gains

The starting gains incorporate prior control-design work: they may have been tuned by hand on the target vehicle or adapted from a similar vehicle. Load these values into the target controller's active gains JSON before launching the GA. When transferring gains, check that their parameter meanings, dimensions, units, and matrix structure match the target controller, and account for differences in vehicle mass, inertia, and actuator authority. Evaluate the resulting baseline on the target vehicle's simulated mission.

The current implementation uses this hot start in three ways:

1. It encodes the active baseline into $g_0$ and inserts $g_0$ as the first member of the initial population.
2. It constructs the gene bounds around the baseline values using the selected tuning modes and bound factors.
3. It evaluates the baseline twice to establish performance normalization and check repeatability before evolving subsequent generations.

The remaining initial candidates are sampled randomly within those bounds. Thus, existing gains provide an engineering-informed starting point while the population explores alternative combinations. Here, a hot start means seeding a new search with existing gains; it does not resume the internal optimizer state of a previous session. Baseline acceptance follows the checks in Section 3.3, including the minimum flight duration and usable scoring window.

**Implementation:** [population initialization][src-optimizer], [bounds and baseline encoding][src-codec], [baseline evaluations][src-session].

## 3. What the GA minimizes

### 3.1 Simulation-based objectives

For fixed mission settings, the simulator maps each decoded candidate into sampled flight data. The current implementation forms errors explicitly against the **user trajectory**:

$$
e_p(t)=p(t)-p_{\rm user}(t),\qquad
e_v(t)=v(t)-v_{\rm user}(t).
$$

These errors are computed from separate plant and user-reference columns. In an MRAC experiment, the GA therefore evaluates requested-trajectory tracking, including the effect of reference-model dynamics, rather than substituting the internal model-following error.

Let $K$ be the number of included samples, $N$ the number of logged motors, and $u_{i,k}$ motor $i$'s saturated normalized thrust command at sample $k$. The raw objectives are

$$
\begin{aligned}
J_p(g)&=\sqrt{\frac{1}{K}\sum_{k=1}^{K}\lVert e_{p,k}(g)\rVert_2^2},\\
J_v(g)&=\sqrt{\frac{1}{K}\sum_{k=1}^{K}\lVert e_{v,k}(g)\rVert_2^2},\\
J_u(g)&=\sqrt{\frac{1}{KN}\sum_{k=1}^{K}\sum_{i=1}^{N}u_{i,k}^2(g)}.
\end{aligned}
$$

The first two metrics have units of meters and meters per second; $J_u$ is dimensionless. These are sample averages, so their interpretation as time RMS assumes suitable uniform sampling. The effort metric is a motor-command proxy, not electrical energy or power. Saturation fraction is recorded separately and is not an optimized objective.

`objectives.ignore_initial_seconds` excludes earlier samples from the RMS window. Crash detection still examines those samples. For a detected crash, the raw metrics use finite samples before the crash and after the configured exclusion time, while the optimization score uses the failure penalty described below.

### 3.2 Baseline normalization and a scalar score

The first baseline run supplies normalization values $J_j^0$, where $j\in\{p,v,u\}$. For a completed candidate with finite RMS metrics, the objective supplied to the optimizer is

$$
f_j(g)=\operatorname{clip}\left(
\frac{J_j(g)}{\max(\lvert J_j^0\rvert,10^{-9})},\,0,\,f_{\max}
\right).
$$

The default cap is $f_{\max}=100$. Below the cap and away from the numerical floor, $f_j=0.8$ means a 20% reduction in that raw RMS metric relative to the baseline. A valid, completed baseline with nonzero metrics above the floor has normalized objectives $(1,1,1)$. Very small baseline metrics make ratios sensitive; always inspect the raw values as well.

The scalar score is

$$
S(g)=w_p f_p(g)+w_v f_v(g)+w_u f_u(g),\qquad
w_j\geq0,\qquad w_p+w_v+w_u>0.
$$

The shipped weights are $(w_p,w_v,w_u)=(1,0.1,0.1)$, giving a score of $1.2$ for the completed baseline described above. The weights express preferences between **relative** changes in the metrics; they need not sum to one. Lower scores are better throughout this implementation, even where GA terminology calls the assessment “fitness.”

For additional MRAC tuning objectives and their weighted combination, see [Chapter 3, Section 3.9, equations (3.68)–(3.72)](#book-reference). The simulator applies these numerical tuning ideas using the user-trajectory RMS errors and normalized motor-command effort defined above.

| Configuration key | Search method | Information used to guide the search |
|---|---|---|
| `nsga2` | Multiobjective genetic algorithm; default | The vector $(f_p,f_v,f_u)$. Weights select the reported best result but do not enter the dominance relation. |
| `ga` | Single-objective genetic algorithm | The weighted score $S$. |
| `de` | Differential evolution | The weighted score $S$; the adapter selects `DE/rand/1/bin`, with `CR = 0.9` and `F = 0.8`. |

Differential evolution is an alternative evolutionary search method available through the same tuning infrastructure. Its donor-vector construction differs from the crossover and mutation used by the GA options.

Setting a weight to zero does **not** remove that objective from NSGA-II or the reported three-objective Pareto comparison. Changing the objective vector requires an implementation change.

### 3.3 Unsuccessful flights and survival penalties

The scorer flags nonfinite values in the scored signals or time, and position-error norms that remain above `crash.position_error_threshold` for at least `crash.hold_seconds`. The defaults are 2 m and 0.5 s. For a sustained threshold violation, the recorded crash time is the beginning of the qualifying interval.

Let $T$ be the trajectory duration announced by the simulator as `TRAJECTORY TMAX [s]`, established during the baseline runs. A crash or early termination receives the following penalty on each objective:

$$
f_p=f_v=f_u=P(t_s),\qquad
P(t_s)=P_0\left[1+\operatorname{clip}\left(\frac{T-t_s}{T},0,1\right)\right],
$$

where $t_s$ is the detected survival time or the last logged time for an early end. A run without usable metrics receives $P(0)$. A nonzero simulator exit code also prevents a candidate from being treated as a clean completed run. The default completion tolerance is `crash.early_end_tolerance_seconds: 0.5`.

With $P_0=1000$ and $f_{\max}=100$, every normally scored completed candidate ranks ahead of every penalized candidate. Among penalized candidates, surviving longer reduces the penalty. This gives the search useful information even when early generations contain unsuccessful flights. It does not introduce explicit optimization constraints for every possible state or actuator limit.

The baseline is run twice. Each run must exit successfully, announce a consistent positive $T$, match its gains copy and log contract, and provide a finite, nonempty scoring window. It must survive at least `crash.baseline_min_flight_seconds` (default 5 s) and reach the scoring window. A baseline that subsequently triggers crash detection may still be accepted. Its precrash metrics then set the normalization, while its own optimization score is penalized. In that case, a ratio below one is relative to those partial-flight metrics, not to a successful full-mission baseline.

**Implementation:** [objective and penalty calculations][src-metrics], [baseline and evaluation logic][src-session], [default configuration][src-config].

## 4. Genetic algorithm theory relevant to this feature

### 4.1 Population evolution

A GA searches through a population of candidates. Evaluation provides performance information; selection favors promising parents; crossover combines parental information; mutation introduces variation; and survival determines the next population. These operations allow continued exploration while reusing information from successful evaluations. See the [pymoo GA description](https://pymoo.org/algorithms/soo/ga.html).

| GA concept | Meaning for controller tuning |
|---|---|
| Initialization | Hot-start with hand-tuned gains or gains adapted from a similar vehicle. Insert the baseline genes in the first population's first position and sample the remaining candidates inside the encoded bounds. |
| Parent selection | Prefer candidates with better scalar scores or favorable multiobjective comparisons, so their genes are more likely to contribute to offspring. |
| Crossover | Form new combinations of controller parameters from selected parents. Coupled gains are judged together through a new closed-loop simulation. |
| Mutation | Perturb genes to explore values missing from the current population and help retain diversity. In logarithmic coordinates, additive perturbations represent multiplicative gain changes. |
| Elitist survival | Compare parents and offspring when forming the next population, retaining strong candidates according to the algorithm's ranking rule. |

The `ga` and `nsga2` adapters use pymoo's real-valued defaults, including **simulated binary crossover (SBX)** and **polynomial mutation**. SBX operates on real-valued genes: its name does not imply that this tuner stores gains as bit strings. It draws offspring coordinates from a distribution controlled by the parents and variable bounds. Polynomial mutation randomly perturbs coordinates within their bounds. Operator distribution indices control how concentrated these changes are. See the [SBX documentation](https://pymoo.org/operators/crossover.html) and [mutation documentation](https://pymoo.org/operators/mutation.html).

The current adapter passes population size and initial samples to these algorithms; it does not expose crossover probabilities, mutation probabilities, or distribution indices as GA YAML settings. Those defaults belong to the installed pymoo version. Changing them requires editing `optimizer.py`; record the pymoo version when preserving a tuning experiment.

### 4.2 Pareto dominance and NSGA-II

Tracking and effort can compete: one candidate may track more closely while using larger motor commands. For minimization, candidate $a$ **dominates** candidate $b$ when

$$
f_j(a)\leq f_j(b)\quad\text{for every objective }j,
\qquad
f_j(a)<f_j(b)\quad\text{for at least one objective }j.
$$

For example, consider these illustrative normalized results, not measured simulator output:

| Candidate | Position | Velocity | Effort | Interpretation |
|---|---:|---:|---:|---|
| A | 0.70 | 0.90 | 1.10 | Better tracking than B, with greater effort. |
| B | 0.85 | 0.95 | 0.80 | Lower effort than A, with greater tracking errors. |
| C | 0.90 | 1.00 | 1.20 | Dominated by both A and B. |

A and B are nondominated relative to each other. Both belong on the tradeoff front for this example; C does not. With the shipped weights, their scores are $S_A=0.90$, $S_B=1.025$, and $S_C=1.12$, so the reported scalar preference is A.

NSGA-II sorts candidates into nondominated fronts. During survival, it fills the next population from the best fronts; if the last accepted front is too large, **crowding distance** favors candidates in less densely represented parts of objective space. Boundary candidates receive special priority. This combines elitism with diversity across tradeoffs. Crowding measures separation in objective values, not similarity between gain matrices. See [Deb et al.](https://doi.org/10.1109/4235.996017) and the [pymoo NSGA-II description](https://pymoo.org/algorithms/moo/nsga2.html).

The saved Pareto set is an **empirical nondominated set among evaluated successful candidates**, not a proof that the true Pareto front has been found. The session recomputes this set from its evaluation history, rather than merely copying the optimizer's final population. It also reports a weighted-score best candidate, with baseline runs included in that comparison.

Use `nsga2` when examining tradeoffs is part of the design decision. Use `ga` when the weighted score already expresses the intended preference. A weighted sum is convenient, but varying its weights need not recover every Pareto point for a nonconvex attainable objective set.

### 4.3 Exploration, computational budget, and convergence

A wider domain and a larger population can explore more gain combinations. More generations allow repeated selection and variation. These choices consume simulator evaluations, which usually dominate the computational cost. A small population that becomes too similar can stagnate in a limited region; adding many genes without increasing the evaluation budget can leave most of the domain poorly explored.

For population size $\mu$ and $G$ generations, the nominal budget is

$$
N_{\rm candidate}=\mu G,
$$

where the first generation is the initial population. The defaults give $20\times10=200$ candidate positions, in addition to two baseline simulations. The baseline's first evaluation is cached and reused when its genes appear in the initial population. Other repeated genes also reuse cached evaluations; gain-copy mismatches can cause retries. Consequently, candidate positions and launched simulations are different counts.

Termination uses the configured generation budget. A score plateau or a completed session does not certify a global optimum. Repeat promising searches with different seeds and compare their results. A fixed `algorithm.seed` reproduces the optimizer's random choices under the same software conditions; it does not establish deterministic physics or eliminate variation in simulation measurements.

Finally, lower finite-horizon RMS errors do not establish closed-loop stability, all-time constraint satisfaction, or robustness outside the evaluated mission. Preserve the controller's theoretical requirements when choosing tunable parameters and validate the selected gains on additional relevant cases.

**Implementation:** [algorithm adapters and initialization][src-optimizer], [generation loop and cache][src-session].

## 5. Configure and run a tuning session

### 5.1 Prepare the simulation experiment

Build the simulator, load the hand-tuned or adapted gains that will provide the hot start, and establish an ordinary run for the intended vehicle, controller, trajectory, and numerical settings. The supplied `GA_template` mission selects **X8 / MRAC_GEOMETRIC** and provides the relevant execution-mode settings. Loading it changes the active mission, so inspect the selected experiment and its baseline gains before starting.

The GA uses the active platform and controller from `config/sim-config.yaml`. Their gains are resolved through the convention

```text
chrono-assets/parameters/<platform>/<CTRL>/gains_<CTRL>.json
```

Here, `<CTRL>` is the controller configuration key in uppercase. The GA configuration does not select a different platform, controller, or trajectory.

The following preflight settings apply in the reviewed implementation:

| File | Field | Required value |
|---|---|---|
| `sim-config.yaml` | `mode.enable_wrapper` | `true` |
| `sim-config.yaml` | `mode.enable_flightstack_loop` | `false` |
| `sim-config.yaml` | `debug.terminal` | `false` |
| `sim-config.yaml` | `debug.sim_debug_stop` | `false` |
| `sim-config.yaml` | `debug.developer_mode` | `false` |
| `sim-config.yaml` | `debug.developer_mode_steps` | `false` |
| `sim-config.yaml` | `debug.treat_as_rigid_body` | `false` |
| `sim-config.yaml` | `origin.set_origin_to_zero` | `true` |
| `sim-config.yaml` | `origin.set_origin_to_custom` | `false` |
| `sim-config.yaml` | `origin.set_origin_to_random` | `false` |
| `sim-config.yaml` | `motor_disturbances.reduce_efficiency` | `false` |
| `vis-config.yaml` | `main.enable_vis` | `false` |

This workflow tunes the local C++ controller in MIL. It does not directly tune an external SIL/HIL flight stack or automatically aggregate randomized missions. Use one tuning session per checkout and keep its mission settings and active gains unchanged by other processes while it runs.

The Python environment must provide NumPy, PyYAML, and pymoo. Use the same initialized runtime environment that can launch `build/acsl_sim`; the runner launches that executable with `build/` as its working directory.

### 5.2 Select gains and define a small first experiment

From the repository root, inspect the available entries and check the setup:

```bash
python3 python-modules/ga/run_ga.py --list
python3 python-modules/ga/run_ga.py --check
```

`--list` reports the parameters and their available tuning modes. `--check` performs preflight without launching simulations. The actual tune selection and baseline performance are checked as the session starts.

For the X8 geometric MRAC controller, the following session overlay selects two genes: the scale factors for translational and rotational proportional gains. The ranges and budget are an illustrative pilot experiment, not validated gain recommendations.

```yaml
algorithm:
  name: nsga2
  population_size: 20
  generations: 10
  seed: 42

objectives:
  weights:
    position: 1.0
    velocity: 0.1
    effort: 0.1

tune:
  - path: TRANSLATIONAL.KP_translational
    mode: scaling
    bound_factor: 2.0
  - path: ROTATIONAL.KP_rotational
    mode: scaling
    bound_factor: 2.0
```

At the reviewed revision, both of these scale coefficients are `0.5`, so this example explores each coefficient from `0.25` to `1.0` while retaining its raw matrix. The bounds are always centered on the gains active when the session starts; applying a result and starting another session changes that center.

Save the overlay as `my_ga_session.yaml` and run:

```bash
python3 python-modules/ga/run_ga.py --check --session my_ga_session.yaml
python3 python-modules/ga/run_ga.py --session my_ga_session.yaml
```

The overlay is recursively merged over `config/ga-config.yaml`. Dictionary entries merge by key, while lists are replaced: its `tune` list replaces the default selection completely. Each parameter path may be selected only once. The shipped default selection is empty, so the user must choose gains before optimization can begin.

### 5.3 Run from the graphical interface

Launch the control panel from the repository root:

```bash
python3 scripts/gui.py
```

On the **Genetic Algorithm** page, select parameter rows and modes in **Gains**, configure and save **Settings**, run **Pre-flight**, and select **Start**. The **Run** tab displays progress and results. **Stop** interrupts the session through its cleanup path. The GUI uses the same backend and scoring rules as the CLI.

**Implementation:** [mission template][src-template], [preflight checks][src-preflight], [CLI][src-cli], [GUI backend][src-gui-api], [GUI page][src-gui-page], [X8 gains][src-x8-gains].

## 6. What happens during the run

```mermaid
flowchart TD
    A["Select mission, genes, and bounds"] --> B["Snapshot gains and evaluate baseline twice"]
    B --> C["Hot-start population with baseline gains"]
    C --> D["Decode candidates and run simulations"]
    D --> E["Compute objectives or penalties"]
    E --> F["Rank candidates and update results"]
    F --> G{"Generation budget reached?"}
    G -->|No| H["Selection, crossover, and mutation"]
    H --> D
    G -->|Yes| I["Restore starting gains and save results"]
```

The diagram describes the GA options. In the implementation, `optimizer.ask()` supplies candidates and `optimizer.tell()` receives their scores; pymoo performs the evolutionary operations. This arrangement lets the session coordinate expensive simulator runs outside the optimization library.

The baseline snapshot preserves the original gain-file bytes. After the two baseline evaluations establish normalization and trajectory duration, each uncached gene vector is decoded into a complete JSON file and simulated. Gene vectors rounded to 12 decimal places form cache keys. Because tuned JSON values are also rounded, distinct gene vectors can occasionally produce identical physical gains without sharing a cache key.

The two baseline RMS vectors are compared for repeatability, using `runner.repeatability_tolerance` (default `0.001`). An excessive difference produces a warning; it does not automatically stop tuning or trigger repeated sampling of every candidate. When repeatability is poor, rerun finalists and compare performance variation before interpreting small score improvements.

### 6.1 Population size and simulation concurrency

`algorithm.population_size` controls the search population. `runner.concurrent_runs` controls how many simulations may overlap. Increasing concurrency does not increase the genetic population or the number of generations.

The simulator consumes one active gains path. The runner writes a candidate atomically, launches it, and waits for a run directory containing its copied gains before starting the next candidate. Already-started simulations can then run concurrently. On completion, the copied gains are compared byte-for-byte with the candidate payload. A mismatch is retried up to `runner.max_retries` additional times.

The shipped runner defaults are three concurrent runs, one second of launch spacing, a 180 s startup timeout, no overall run timeout (`0`), and two mismatch retries. Choose concurrency according to CPU and memory capacity; additional processes need not give proportional speedup.

For planning, an approximate wall-time estimate is $(2+\mu G)t_{\rm run}/c$, where $c$ is concurrency and $t_{\rm run}$ is a representative run time. Startup spacing, varying candidate durations, caching, and resource contention limit this estimate.

### 6.2 The required controller log

The default column contract is:

| Quantity | Exact headers |
|---|---|
| Time | `Controller Time [s]` |
| Plant position | `Position x [m]`, `Position y [m]`, `Position z [m]` |
| User position | `User Position x [m]`, `User Position y [m]`, `User Position z [m]` |
| Plant velocity | `Velocity x [m/s]`, `Velocity y [m/s]`, `Velocity z [m/s]` |
| User velocity | `User Velocity x [m/s]`, `User Velocity y [m/s]`, `User Velocity z [m/s]` |
| Motor commands | `Normalized Thrust 1 [-]`, `Normalized Thrust 2 [-]`, continuing through motor $N$ |

The reader parses the Boost.Log payload and checks the configured names and contiguous motor numbering. A “GA-ready” header means that this data interface is present. When adding a controller, verify the corresponding signal meanings, frames, units, sample times, and motor count as well. See [Simulation logs](Simulation-Logs-Reference) and [Coordinate frames, units, and timing](Coordinate-Frames-Units-and-Timing).

**Implementation:** [session coordinator][src-session], [simulator runner][src-runner], [log reader][src-log-reader].

## 7. Choose settings and interpret the result

| Design choice | Practical implication |
|---|---|
| Gene selection | Begin with a small group of physically meaningful parameters. Tune a scale first when retaining matrix shape is appropriate; expand the representation when independent directions or couplings are needed. |
| Bounds | Use control-theoretic requirements and a baseline experiment to define a meaningful domain. The shipped default factor is 10; it is a search setting, not an admissibility certificate. Frequent crashes suggest revisiting the domain, the baseline, or the mission. |
| Population and generations | The implementation requires at least four population members and one generation. The defaults provide an initial budget, not evidence of convergence for every dimension. |
| Weights | Choose preferences before a scalar GA search. Under NSGA-II, inspect the front and raw metrics before accepting the weighted-score favorite. |
| Scoring window | Exclude startup only when that matches the intended performance question. Keep startup behavior in the final validation. Ensure a nonempty scoring window. |
| Seed and repetitions | Use an explicit seed for repeatable optimizer choices and several seeds to assess search variability. Reevaluate finalists when simulation measurements vary. |
| Candidate at a bound | Inspect whether the bound is a genuine design restriction. A boundary result alone does not justify enlarging the domain. |

The session normally restores the starting gains during cleanup. It saves a successful nonbaseline best candidate in `ga_tuned/` when one is selected; if the baseline remains best, no new best-gains file is written there. Pareto candidates remain available for a different performance preference. Saving a candidate does not automatically install it.

Use **Apply Tuned Gains...** to install the selected saved file, then rerun the mission independently. Compare position and velocity errors, motor commands, saturation fraction, and relevant attitude or adaptive-state histories. The three RMS objectives can hide peaks, oscillations, and short transients; use the logs to assess those features directly.

Evaluate promising gains on additional trajectories and relevant initial conditions, payloads, or disturbances through separately configured validation runs. This validates performance outside the tuning mission. Joint optimization across multiple scenarios would require extending the session scheduler and objective aggregation; it is not a built-in consequence of population-based search.

## 8. Saved files and reproducibility

In these paths, `<platform>` is the platform key, `<CTRL>` is the uppercase controller key, and `<timestamp>` identifies the session.

| Location | Purpose |
|---|---|
| `chrono-assets/parameters/<platform>/<CTRL>/gains_<CTRL>.json` | Active gains, temporarily replaced during evaluations and normally restored during cleanup. |
| `chrono-assets/parameters/<platform>/<CTRL>/baseline_tune/` | Snapshot of the starting gains. |
| `chrono-assets/parameters/<platform>/<CTRL>/ga_tuned/` | Saved best successful nonbaseline gains, when selected. |
| `sim-log/<platform>/ga/<timestamp>/session.yaml` | Merged GA configuration and gain selection. |
| `sim-log/<platform>/ga/<timestamp>/history.csv` | Recorded evaluations, statuses, raw metrics, normalized objectives, weighted scores, run paths, and decoded parameter values. For `full` mode, gene-value columns describe Cholesky entries. |
| `sim-log/<platform>/ga/<timestamp>/progress.json` | Session state, generation counts, baseline and best-result summaries. |
| `sim-log/<platform>/ga/<timestamp>/pareto.json` | Current empirical front membership and paths to saved candidates. |
| `sim-log/<platform>/ga/<timestamp>/pareto/` | Gain files written for Pareto candidates. Use `pareto.json` for current membership; older files can remain after becoming dominated. |
| `sim-log/<platform>/ga/<timestamp>/console/` | Simulator console output for candidate runs and retries. |
| `sim-log/<platform>/wrapper/batch_NNN/run_N/<CTRL>/` | Individual controller log and copied parameters under `params/`. |
| `sim-log/.ga_session.lock` | Session identity and baseline recovery information. |

Evaluation statuses distinguish `ok`, `crashed`, `ended_early`, `failed`, and `mismatch`. Session states such as `done`, `stopped`, and `failed` describe the overall search. A stopped session may still save successful candidates evaluated before interruption, so a saved gains file alone does not establish completion of the requested generation budget.

For reproducibility, preserve the source revision and build, Python and pymoo versions, active simulator configuration, trajectory and relevant physical assets, baseline, GA configuration, explicit random seed, and result logs. `session.yaml` contains GA settings; it is not a complete snapshot of the simulated experiment. Record the revision and validation evidence for any gains adopted afterward.

**Implementation:** [gain storage and restoration][src-store], [report generation][src-reporting], [session finalization][src-session].

## 9. Python implementation map

The numerical optimizer is one part of a complete simulation-based tuning system. The table maps each part of that workflow to its implementation; paths are relative to `python-modules/ga/`.

| File | Role in the GA tuning procedure |
|---|---|
| [`__init__.py`][src-init] | Package overview. |
| [`__main__.py`][src-main] | Entry point for `python3 -m ga` when the package is on the Python path. |
| [`run_ga.py`][src-cli] | CLI inspection, preflight, and session launch. |
| [`context.py`][src-context] | Resolve the selected controller, gain paths, and merged GA configuration. |
| [`gains_codec.py`][src-codec] | Discover parameters and map between chromosomes and complete gains files. |
| [`gains_format.py`][src-format] | Deterministic JSON formatting and the rounding helper used by the codec. |
| [`gains_store.py`][src-store] | Snapshot, candidate writes, restoration, recovery, and Apply. |
| [`optimizer.py`][src-optimizer] | pymoo GA, NSGA-II, and DE adapters using `ask()` and `tell()`. |
| [`sim_runner.py`][src-runner] | Launch candidate simulations, coordinate startup, check copied gains, and enforce timeouts. |
| [`log_reader.py`][src-log-reader] | Parse controller logs and check the data needed to evaluate fitness. |
| [`metrics.py`][src-metrics] | Tracking/effort objectives, normalization, crash detection, and penalties. |
| [`session.py`][src-session] | Baseline evaluations, generations, caching, candidate scoring, Pareto records, and finalization. |
| [`reporting.py`][src-reporting] | Console messages, CSV history, and JSON progress/results. |
| [`preflight.py`][src-preflight] | Check execution modes, dependencies, configuration, and prior log headers. |
| [`gui_api.py`][src-gui-api] | Backend shared with the graphical Genetic Algorithm page. |
| [`utils.py`][src-utils] | Nested parameter access and recursive configuration merging. |

The GUI widgets are in [`scripts/acsl_gui/pages/genetic_algorithm.py`][src-gui-page]. The GA launches its own simulator processes; wrapper mode supplies the simulator's batch behavior and logging, but the GA does not delegate optimization to `scripts/wrapper.py`.

To extend the search, modify the relevant numerical definition and its supporting interfaces together. A new objective needs metric calculation, optimizer dimensions, configuration, history/report fields, and GUI presentation. A new tuning mode needs a decoder and bounds that preserve the intended parameter structure. A new controller needs compatible consumed gains, naming, and logged signals. Multiple-scenario tuning additionally needs explicit scenario scheduling and aggregation rules.

## 10. Reading material

### Book reference

**[B] A. L’Afflitto, *Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques*, Springer. Chapter 3, “Direct MRAC,” Section 3.9, “Tuning Guidelines.”**

This section provides the MRAC design context for numerical gain tuning, including the use of genetic algorithms and the preservation of positive definiteness through Cholesky factors. The following references use the section and equation numbering in the December 3, 2026 manuscript:

| Topic | Reference in Chapter 3 |
|---|---|
| Tuning under nominal conditions; reference-model, baseline-controller, and adaptive-rate choices | Section 3.9, “Tuning Guidelines.” |
| Characterization of symmetric positive-definite matrices as products of triangular factors and their transposes | Proposition 3.1 and equation (3.65). |
| Cholesky parameterizations of $\Gamma$ and $Q$ and bounded searches over their factor entries | Discussion following Proposition 3.1 and equations (3.66)–(3.67). |
| Overshoot, tracking-error, and control-effort objectives for GA tuning, with a weighted combination | Equations (3.68)–(3.72). |

### Algorithm references

1. K. Deb, A. Pratap, S. Agarwal, and T. Meyarivan, “A Fast and Elitist Multiobjective Genetic Algorithm: NSGA-II,” *IEEE Transactions on Evolutionary Computation*, vol. 6, no. 2, pp. 182–197, 2002. [DOI](https://doi.org/10.1109/4235.996017). Introduces nondominated sorting, elitism, and diversity preservation used to understand the default tuning algorithm.
2. K. Deb and R. B. Agrawal, “Simulated Binary Crossover for Continuous Search Space,” *Complex Systems*, vol. 9, pp. 115–148, 1995. [Article](https://content.wolfram.com/uploads/sites/13/2018/02/09-2-2.pdf). Background on real-valued crossover.
3. pymoo documentation: [GA](https://pymoo.org/algorithms/soo/ga.html), [NSGA-II](https://pymoo.org/algorithms/moo/nsga2.html), [SBX crossover](https://pymoo.org/operators/crossover.html), [polynomial mutation](https://pymoo.org/operators/mutation.html), and [differential evolution](https://pymoo.org/algorithms/soo/de.html). Consult the installed version for exact operator defaults.

For the simulator context, continue with [Controller parameters and gain tuning](Controller-Parameters-and-Gain-Tuning), [Reading and preserving simulation results](Reading-and-Preserving-Simulation-Results), [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation), and [UAV control system architecture](UAV-Control-System-Architecture). The controller theory explains admissible gain structure and stability assumptions; the GA supplies a numerical search within the design choices made by the user.

[src-init]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/__init__.py
[src-main]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/__main__.py
[src-cli]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/run_ga.py
[src-context]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/context.py
[src-codec]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_codec.py
[src-format]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_format.py
[src-store]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_store.py
[src-optimizer]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/optimizer.py
[src-runner]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/sim_runner.py
[src-log-reader]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/log_reader.py
[src-metrics]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/metrics.py
[src-session]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[src-reporting]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/reporting.py
[src-preflight]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/preflight.py
[src-gui-api]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gui_api.py
[src-utils]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/utils.py
[src-gui-page]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/scripts/acsl_gui/pages/genetic_algorithm.py
[src-config]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/config/ga-config.yaml
[src-template]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/config/GA_template/sim-config.yaml
[src-x8-gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/chrono-assets/parameters/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json

