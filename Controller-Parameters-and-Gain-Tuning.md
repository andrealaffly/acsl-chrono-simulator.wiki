# Controller Parameters and Gain Tuning

This tutorial uses a **genetic algorithm (GA)** to tune the translational proportional gain of the X8 geometric model reference adaptive controller (MRAC). Start from the shipped `GA_template` mission, vary the three diagonal entries of one gain matrix, and trace each candidate to its flight logs. Then evaluate a selected candidate against the original gains on two trajectories. For another platform or controller, see [Adapt tuning to another setup](#adapt-tuning-to-another-setup).

For manual tuning of a standalone QRBP cascade, follow [PID and PD control](PID-and-PD-Control#4-tuning-the-qrbp-in-simulation).

## Why use a genetic algorithm?

The gain-tuning problem is nonconvex: nonlinear vehicle dynamics, coupled controller parameters, actuator saturation, and failed-flight penalties can produce multiple local minima. A GA is a **gradient-free** method. It searches a population of candidate gain sets using the performance measured in simulations, without requiring derivatives of that performance with respect to the gains. The default algorithm, NSGA-II, searches for tradeoffs among tracking accuracy and motor-command effort.

The GA runs offline across repeated simulated flights. Within each flight, MRAC still updates its adaptive estimates according to the controller's adaptive laws. The GA selects design gains, including any selected adaptation-rate matrices; these two update mechanisms operate at different levels.

Use the [GA gain-tuning reference](Python-Gain-Tuning-Reference) for the mathematical formulation and implementation. Chapter 3, §3.9, “Tuning Guidelines,” of Andrea L’Afflitto's *Robust Adaptive Systems* supplies the MRAC design context; see the [specific book references](Reading-Material#genetic-algorithm-gain-tuning).

## Find the parameters the controller reads

The active gains file for `x8 / mrac_geometric` is `chrono-assets/parameters/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json`. In the GUI, **Settings → Gains** edits the active file. **Genetic Algorithm → Gains** selects the entries and ranges to search. The simulator loads the active JSON when it constructs the controller. [X8 gains file][x8-gains] · [Controller parameter loading][read-parameters] · [Tuning selection][ga-gains-ui].

The parameter groups serve different purposes. In this controller, `TRANSLATIONAL.KP_translational` acts on position error relative to the translational reference model. The terms with `refmod` in their names help define that model and its command. Adaptation gains such as `Gamma_x_translational` scale adaptive updates. A change to the proportional gain acts directly on baseline feedback and can also change the errors that drive adaptation. For the model and controller architecture, see [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems). [Reference-model setup][reference-model] · [Translational control and adaptation][trans-control].

### Stored and effective gains

Matrix entries in the X8 gains file have a `matrix` and a `scaling_coef`. The controller multiplies the two on loading:

$$
K_{\mathrm{effective}}=sK_{\mathrm{stored}}.
$$

The shipped `KP_translational` has scale $s=0.5$ and stored diagonal $(18.5,20.5,34.5)$. Its effective diagonal is $(9.25,10.25,17.25)$. Keep the controller's expected matrix dimensions when editing; this entry is $3\times3$. [Shipped proportional gain][x8-kp] · [Scaled-matrix loader][scale-loader] · [X8 parameter reader][read-parameters].

## Prepare a baseline on the tuning mission

**Hot start with existing gains.** Use hand-tuned gains for the target vehicle or gains adapted from a similar vehicle as the active baseline. Check parameter meanings, dimensions, units, and the target vehicle's mass, inertia, and actuator authority before transferring a gain set. The GA places the encoded baseline in the first population and defines the search bounds around it; the remaining initial candidates are sampled within those bounds. This starts a new search from prior engineering work. [Population initialization][optimizer] · [Baseline and bounds][encoding].

1. Use **Settings → Load Mission → GA_template**. Confirm `x8 / mrac_geometric`, the `bean_trajectory_modified0p8` polynomial reference, the 5 ms physics step, and MIL operation. The template enables wrapper mode and physics logging. It uses the zero origin, headless execution, ordinary motor actuation, and the full trajectory, with terminal state printing and motor disturbances off. [Template simulator settings][template-sim] · [Template physics step][template-phy] · [Template visualization][template-vis].
2. Archive the active gains JSON, the trajectory asset, and the effective YAML files. Keep the baseline gains copy available before the first search. [Run archive checklist](Reading-and-Preserving-Simulation-Results#preserve-a-run-that-someone-else-can-repeat).
3. On the main **Simulator** page, use **Run** for one ordinary baseline flight. Wrapper mode gives that flight a wrapper run folder. The nominal trajectory end is **41.8 s**. Check the console, exit status, and expected sample coverage. The first sample is normally at 0.005 s, and the last should reach 41.8 s within the final 5 ms step. Verify finite position, error, and motor-command samples. [Single-run launch][single-run] · [Trajectory timing][timing] · [Tuning trajectory][bean] · [Run coverage checks](Reading-and-Preserving-Simulation-Results#check-that-the-run-covers-the-intended-interval).

The tuner starts two more baseline flights with the original gains. It compares their three RMS metrics and warns if their relative differences exceed its repeatability tolerance. The first baseline supplies the normalization denominators. The expected mission duration comes from the simulator's **`TRAJECTORY TMAX [s]`** console message, and the two announced durations must agree. The checks also require successful simulator exit, matching copied gains, the required columns, finite metrics, and a nonempty scoring window. [Baseline evaluations][ga-baseline] · [Normalization and duration][scorer] · [Pre-flight checks][preflight].

The default minimum baseline survival time is 5 s, with usable samples after any ignored initial interval. The tuner can accept a baseline that crashes later, so acceptance does not establish completion of the mission. Inspect both baseline flights and record whether tuning begins from a completed or failed flight. The selected result must still pass the validation below. [Baseline acceptance][ga-baseline].

## Select the gain and define the search

Open **Genetic Algorithm → Gains**. Click **Clear All**, then find `TRANSLATIONAL.KP_translational`. Set **Mode** to `diagonal` and **Range factor** to **1.25**. The GUI should show **three genes across one entry**, one for each nonzero diagonal element. The tuner varies their magnitudes independently on a logarithmic scale. The off-diagonal entries and scale stay fixed. [GUI gain selection][ga-gains-ui] · [Diagonal encoding][diagonal].

For factor $f=1.25$, each positive entry $a$ varies between $a/f$ and $fa$. Because the scale stays at 0.5, the effective bounds are:

| NED axis | Stored diagonal | Effective baseline | Effective lower bound | Effective upper bound |
|---|---:|---:|---:|---:|
| North | 18.5 | 9.25 | 7.4 | 11.5625 |
| East | 20.5 | 10.25 | 8.2 | 12.8125 |
| Down | 34.5 | 17.25 | 13.8 | 21.5625 |

These numbers apply to the shipped JSON. Recompute the bounds from the active file if you started with different gains.

### Other search modes

| Mode | What varies |
|---|---|
| `value` | One scalar JSON entry |
| `scaling` | The positive scale of a matrix, with the stored matrix held fixed |
| `diagonal` | The magnitudes of the nonzero diagonal entries of a square matrix. Signs are preserved. |
| `elements` | The magnitudes of the nonzero matrix entries. Signs are preserved. |
| `full` | The lower-triangular Cholesky factor of a symmetric positive-definite stored matrix, with strictly positive diagonal entries. The stored matrix is reconstructed as $LL^{\mathsf T}$. |

The GUI offers modes that fit each entry. For this example the diagonal mode preserves the structure of the proportional gain and gives each axis its own search variable. The same bounds factor applies to the selected stored entries. [Mode discovery][modes] · [Gain encoding][encoding].

### Preserve positive definiteness with Cholesky factors

For a symmetric positive-definite matrix such as an adaptive-rate matrix $\Gamma$, use the parameterization

$$
\Gamma=L_\Gamma L_\Gamma^{\mathsf T},
\qquad L_\Gamma\ \text{lower triangular},
\qquad (L_\Gamma)_{ii}>0.
$$

The GA varies the independent entries of the factor and reconstructs the matrix for each candidate. In `full` mode, diagonal factor entries use logarithmic coordinates to keep them positive, while entries below the diagonal can have either sign. Every nonsingular factor produces a symmetric positive-definite product in exact arithmetic. A positive retained `scaling_coef` is also required for the effective scaled matrix to remain positive definite. Check the saved matrix when working with poorly conditioned gains because the codec rounds its entries. [Cholesky encoding][encoding] · [Full parameterization](Python-Gain-Tuning-Reference#23-positive-definite-matrices-and-cholesky-factorization).

The same construction applies to a positive-definite design matrix $Q$ when that matrix is selected for tuning. The factor is **triangular with a positive diagonal**; positive definiteness is the property enforced on its symmetric product. For the theoretical basis, see Chapter 3, §3.9, Proposition 3.1 and equations (3.65)–(3.67) in the [book](Reading-Material#genetic-algorithm-gain-tuning). For an already positive diagonal matrix, `diagonal` mode is sufficient; changing only the diagonal of a coupled matrix does not generally preserve positive definiteness.

### How the population evolves

1. **Initialize.** Encode the baseline as one chromosome and sample the other candidates inside the selected bounds. A gene is one encoded scalar, which may represent a gain, scale, or Cholesky-factor entry.
2. **Evaluate.** Decode each candidate into a complete gains file, run the simulator, and compute tracking and effort objectives. Failed candidates receive penalties.
3. **Select parents.** NSGA-II uses nondominated comparisons and diversity information to favor promising candidates while retaining different tradeoffs.
4. **Generate offspring.** Crossover combines parental genes; mutation perturbs them to explore additional combinations. The pymoo GA implementations use real-valued simulated binary crossover and polynomial mutation with the installed library's defaults.
5. **Select survivors.** NSGA-II considers parents and offspring together. Elitism retains good candidates, and crowding distance helps preserve diversity along the estimated Pareto front. Repeat until the generation budget is exhausted.

A larger population or more generations increases the evaluation budget. A finite GA run does not guarantee the global optimum, and good simulated fitness does not establish closed-loop stability. Choose admissible gain structures from the controller theory and validate the resulting candidates on additional trajectories. The [GA theory reference](Python-Gain-Tuning-Reference#4-genetic-algorithm-theory-relevant-to-this-feature) explains selection, diversity, and budget choices in more detail. [Optimizer adapter][optimizer].

## Start and follow the tuning session

On **Genetic Algorithm → Settings**, use the values below for a small demonstration. They override the template's population, generation count, seed, and concurrency. Keep the template objectives and penalty settings.

| Setting | Example value |
|---|---|
| Algorithm | NSGA-II (`nsga2`) |
| Population Size | 6 |
| Generations | 2 |
| Seed | 42 |
| Concurrent Runs | 1 |

Choose **Save ga-config.yaml**, then **Run Pre-flight** and resolve any blocking checks. Choose **Start** to launch the search. Follow the **Run** tab for the baseline, progress, candidate results, and session directory. The example requests 12 optimizer positions and two baseline flights. Cache reuse and retries affect the actual launch count. The seed controls the optimizer's candidate generation. Keep the mission settings, trajectory, and gains path reserved for this session while it runs. [Settings form][ga-settings-ui] · [Pre-flight and start controls][ga-start-ui] · [Template GA settings][template-ga] · [Candidate scheduling and cache][ga-candidates].

**GA concurrency** comes from `runner.concurrent_runs` in `ga-config.yaml`. It sets the number of candidate simulations active at once. The ordinary batch settings under `wrapper-config.yaml` govern **Run Wrapper**. The tuner temporarily writes each candidate to the active gains path and checks the copy recorded by the simulator. With concurrent candidates, it waits for that acknowledgment before replacing the active file again. [Candidate launches and gain-copy check][candidate-launch] · [Gain file lifecycle][gain-lifecycle] · [Configuring Missions and Running Batches](Configuring-Missions-and-Running-Batches).

### Run the same session from a terminal

With `GA_template` active, create `x8-kp-session.yaml` with the contents below. The session file overrides the named settings in `config/ga-config.yaml` and sets the entire tune list. [Session argument][ga-cli] · [Configuration merge][config-merge].

```yaml
algorithm:
  name: nsga2
  population_size: 6
  generations: 2
  seed: 42
runner:
  concurrent_runs: 1
tune:
  - path: TRANSLATIONAL.KP_translational
    mode: diagonal
    bound_factor: 1.25
```

From the repository root, use the same Python environment that supplies the simulator's GA dependencies.

```bash
python3 python-modules/ga/run_ga.py --list
python3 python-modules/ga/run_ga.py --check --session x8-kp-session.yaml
python3 python-modules/ga/run_ga.py --session x8-kp-session.yaml
```

`--list` shows discoverable entries and their modes. `--check` runs the pre-flight checks. The final command launches the session. [GA command line][ga-cli].

## Understand what the tuner scores

For a selected window of $n$ time samples, the template uses these three quantities.

| Objective | Computation | X8 geometric MRAC interpretation |
|---|---|---|
| Position, m | RMS Euclidean norm of `Position` minus `User Position` | Vehicle position relative to the user trajectory |
| Velocity, m/s | RMS Euclidean norm of `Velocity` minus `User Velocity` | Vehicle velocity relative to the user trajectory |
| Effort, dimensionless | RMS of the normalized motor commands across the selected times and all eight motors | Proxy for actuator demand |

For example, the first metric is $\sqrt{\tfrac{1}{n}\sum_{k=1}^{n}\lVert p_k-p_{\mathrm{user},k}\rVert_2^2}$. The GA forms the errors from the logged plant and user-reference columns. The X8's separate `Error in ...` channels describe plant-to-MRAC-model errors and remain useful diagnostics. The effort objective is a proxy for command demand, not a measurement of electrical energy. The template also reports the fraction of normalized motor commands at or below 0.01 or at or above 0.99; this fraction is not an additional optimization objective. For occupancy of the controller's force limits, use the limited thrust in newtons and that setup's configured bounds. [X8 error calculation][x8-error] · [X8 log headers][x8-log] · [Scoring sample window and metrics][metrics] · [GA objective settings][template-objectives] · [X8 baseline and candidate gains](Reading-and-Preserving-Simulation-Results#x8-baseline-and-candidate-gains).

The tuner divides each raw objective by its first-baseline value, with a numerical floor on the denominator. It caps the successful-run ratios at the configured limit of 100. With NSGA-II it searches the three normalized objectives jointly. The default weights $(1.0,0.1,0.1)$ rank the reported tradeoffs by a weighted sum. A candidate dominates another when it matches or improves every objective and improves at least one. The Pareto front contains the retained candidates that are undominated. [Objective normalization][scorer] · [Optimization modes][optimizer] · [Pareto report][pareto].

For illustration, ratios of 0.80 for position, 1.20 for velocity, and 1.10 for effort give a weighted score of 1.03. A baseline with ratios of 1.00 for all three has a score of 1.20. The candidate ranks better under these weights even though its velocity error and effort are larger. Inspect the three raw metrics and the motor traces before selecting a tradeoff.

Read the crash and early-end status alongside the scores. The template penalizes nonfinite scored signals, position-error norm above 2 m sustained for 0.5 s, and flights ending more than 0.5 s before the mission duration announced as `TRAJECTORY TMAX [s]`. Nonzero simulator exits are also penalized. Penalties increase as the surviving fraction of the intended mission decreases. Check the candidate's console and actual mission coverage before accepting a result. [GA penalty settings][template-crash] · [Evaluation and status logic][candidate-status].

## Trace a candidate to the actual flight

Find the session under `sim-log/x8/ga/<timestamp>/`. Begin with `history.csv`, choose a candidate by `eval_id`, and follow `run_dir` to its simulator output.

| Record | What to look for |
|---|---|
| `session.yaml` | Resolved settings, gain selection, and bounds factor for that session |
| `history.csv` | Evaluation ID, status, flight path, RMS metrics, final time, objective ratios, weighted score, and gene values |
| `console/<eval_id>.log` | Candidate simulator output. A retry can have a separate suffixed file. |
| `pareto.json` | Current tradeoffs and paths to the corresponding candidate gain files |
| `<run_dir>/MRAC_GEOMETRIC/controller_log.log` | State, reference, errors, and motor commands used to calculate the metrics |
| `<run_dir>/MRAC_GEOMETRIC/params/gains_MRAC_GEOMETRIC.json` | Gain file copied by the simulator for this candidate |

The three `TRANSLATIONAL.KP_translational[0,0]`, `[1,1]`, and `[2,2]` history columns record the **stored** diagonal entries from the candidate JSON. Multiply by the candidate's scale factor to interpret the effective gain. Follow `pareto.json` to select a currently reported candidate. Compare the selected gain file with the flight's gain copy to verify which parameters produced the metrics, then compare the JSON values with the baseline to confirm which gains changed. Archive the session directory and its referenced flights together. [Session output schema][reporting] · [Stored gene values][gene-values] · [Pareto files][pareto] · [Gain-file verification][candidate-launch].

## Validate a selected candidate, then apply it

Use **Stop** in the GUI or Ctrl+C at the terminal to end a session early. Normal session cleanup restores the active gain file to its starting bytes. The session stores candidate gain files separately. It can save a selected improvement under `ga_tuned/` when its best result beats the baseline. After an interruption, wait for its child processes to exit and compare the active gain file with your archived baseline. If needed, restore the archived bytes before starting another flight. [GUI stop control][ga-stop-ui] · [Gains snapshot and restoration][gain-lifecycle] · [Session cleanup][cleanup] · [Saved candidates][finalize].

1. **Rerun the original and candidate gains on the tuning mission.** Use **Simulator → Run** with the same simulation settings and run one gain set at a time. Temporarily install the chosen candidate using **Apply Tuned Gains...** with its row selected, or copy the verified candidate JSON to the active gains path. Restore the archived baseline to rerun it. Use the gain copy in each flight directory to confirm the file actually loaded.
2. **Change only the trajectory for the second test.** Save a copy of the validation mission and set `poly.filename` to `rollercoaster_trajectory1p2`, retaining `poly.filetype: json`. The nominal end of this trajectory is **28.16 s**. Run the original and candidate again with those same settings. Archive the second trajectory file and its results with the comparison. [Bundled second trajectory][rollercoaster] · [Example mission selection][x8-mission] · [Trajectory timing][timing].
3. **Review both pairs before keeping a candidate.** On each trajectory, confirm successful completion and compare the runs over the same simulated-time interval. Compute RMS and sampled peak error using `Position` minus `User Position`, then inspect the internal-reference errors and normalized motor commands. Look for a tracking improvement that meets your actuator and repeatability criteria on both trajectories. Use the raw metrics for the second comparison because the tuning ratios use the first tuning baseline. [X8 state and user reference fields][x8-log] · [Analyze the X8 baseline and candidate flights](Reading-and-Preserving-Simulation-Results#x8-baseline-and-candidate-gains).

After validation, keep the accepted file as the active gains, or restore the original gains for subsequent work. In the GUI, **Apply Tuned Gains...** shows the source and active destination before copying. Preserve the original and selected gains, the active and held-out mission inputs, and the validation runs. [Apply workflow][apply] · [Applying a saved file][apply-file].

## Adapt tuning to another setup

1. **Choose a supported pair.** Use `GA_template` as a starting point, then select the platform, controller, and a suitable trajectory. Verify the controller's frame setting and the trajectory channels it needs. Use headless wrapper mode in MIL with ordinary per-motor actuation. Select zero origin and clear custom and random origins. Disable motor disturbances and the debug stop, then use **Genetic Algorithm → Settings → Run Pre-flight** to check the configuration. [Supported Platforms and Controllers](Supported-Platforms-and-Controllers) · [Trajectory Modules](Trajectory-Modules) · [Pre-flight checks][preflight].
2. **Choose gains from the active file.** Use **Genetic Algorithm → Gains** or `python3 python-modules/ga/run_ga.py --list` to see the entries and tuning modes for the selected controller. Check what each parameter affects, how the controller loads it, and what bounds are appropriate for its baseline value. [Stored and effective gains](#stored-and-effective-gains) · [Mode discovery][modes] · [GA command line][ga-cli].
3. **Verify the scoring signals on a fresh baseline.** Match `ga-config.yaml`'s `columns` to simulated time, the plant and user-reference position triplets, the plant and user-reference velocity triplets, and normalized motor commands. The GA computes plant minus user reference for each pair. Keep the axis order, units, frames, and physical-point meanings consistent. The motor pattern captures the motor number and requires consecutive indices from 1 through the logged motor count. The tuner rechecks these columns and the announced mission duration in its baseline flights. [GA column settings][template-columns] · [Column matching][column-matching] · [Baseline evaluations][ga-baseline].
4. **Validate with a paired comparison.** On each trajectory, fly the original and candidate gains under the same conditions and compare them against the same user reference. Review raw tracking and actuator metrics for the new setup. [Design a comparison](Configuring-Missions-and-Running-Batches#design-a-comparison) · [Adapt the comparison to another setup](Reading-and-Preserving-Simulation-Results#adapt-the-comparison-to-another-setup).

*The X8 example's mission and controller-source links retain revision [`1d7f4ce50a54`][revision]. The GA workflow, objectives, baseline checks, and gain encoding were updated against [`1bd727982e0c`][ga-revision], matching the [GA gain-tuning reference](Python-Gain-Tuning-Reference). Book section and equation numbers refer to the December 3, 2026 manuscript.*

For the force-command derivative and its tuning tradeoffs, see [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators) and [Differentiators in the control architecture](Differentiators-in-the-Control-Architecture).

## Technical details

[Assets reference](Assets-Reference) · [GA gain-tuning reference](Python-Gain-Tuning-Reference) · [MATLAB engineering tools reference](MATLAB-Tools-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[x8-gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/chrono-assets/parameters/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json
[read-parameters]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp#L65-L102
[ga-gains-ui]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/scripts/acsl_gui/pages/genetic_algorithm.py
[reference-model]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp#L150-L180
[trans-control]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp#L296-L369
[x8-kp]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/chrono-assets/parameters/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json
[scale-loader]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-helpers.cpp#L677-L686
[template-sim]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/GA_template/sim-config.yaml
[template-phy]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/GA_template/phy-config.yaml#L49-L68
[template-vis]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/GA_template/vis-config.yaml#L35-L48
[single-run]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L265-L279
[timing]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L298-L319
[bean]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/bean_trajectory_modified0p8.json
[ga-baseline]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[scorer]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/metrics.py
[preflight]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/preflight.py
[template-columns]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/config/ga-config.yaml
[column-matching]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/log_reader.py
[diagonal]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_codec.py
[modes]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_codec.py
[encoding]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_codec.py
[ga-settings-ui]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/scripts/acsl_gui/pages/genetic_algorithm.py
[ga-start-ui]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/scripts/acsl_gui/pages/genetic_algorithm.py
[ga-stop-ui]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/scripts/acsl_gui/pages/genetic_algorithm.py
[template-ga]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/config/ga-config.yaml
[ga-candidates]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[candidate-launch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/sim_runner.py
[gain-lifecycle]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_store.py
[ga-cli]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/run_ga.py
[config-merge]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/utils.py
[x8-error]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp#L298-L324
[x8-log]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp#L708-L741
[metrics]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/metrics.py
[template-objectives]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/config/ga-config.yaml
[optimizer]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/optimizer.py
[pareto]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[template-crash]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/config/ga-config.yaml
[candidate-status]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[reporting]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/reporting.py
[gene-values]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_codec.py
[cleanup]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[finalize]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[rollercoaster]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/rollercoaster_trajectory1p2.json
[x8-mission]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/x8_MRAC_Geometric/sim-config.yaml#L215-L221
[apply]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/scripts/acsl_gui/pages/genetic_algorithm.py
[apply-file]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_store.py
[revision]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56

[ga-revision]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1bd727982e0c361529c6c93a4a650a8c834a6034
