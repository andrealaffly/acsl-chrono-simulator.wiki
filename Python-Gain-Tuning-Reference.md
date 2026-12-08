# Python gain-tuning reference

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Start with the related workflow](Controller-Parameters-and-Gain-Tuning)

**Source review date:** November 27, 2026  
**Repository revision:** [1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56)  
**Coverage:** all 15 tracked Python files in this folder, totaling 3,392 lines including license headers and comments.

## 1. What this folder does

The folder contains one package, **ga**, which tunes controller parameters through repeated runs of the compiled C++ simulator. Python proposes gains, writes them to the active controller JSON, launches build/acsl_sim, reads its controller log, and assigns optimization scores.

The physics, vehicle model and control-law calculations remain in C++. This folder provides the experiment and optimization layer. It contains no PyChrono simulation implementation, trajectory generator or general-purpose Python binding to the simulator.

The CLI and the Genetic Algorithm page in the graphical control panel use the same package. The GUI widgets are implemented in scripts/acsl_gui/pages/genetic_algorithm.py; ga/gui_api.py supplies their backend. The GA launches its own child simulations directly and does not call scripts/wrapper.py.

For a new user, the main concepts are:

- **Baseline:** the active controller gains at the beginning of a session.
- **Selection:** the JSON parameter to tune, its tuning mode and its allowed range.
- **Candidate:** one complete gains file produced from a gene vector.
- **Evaluation:** one candidate's simulated result, metrics and score.
- **Pareto front:** successful candidates for which no other retained successful candidate is at least as good in all three objectives and strictly better in one.

A “GA-ready” log header establishes that named columns exist. It does not establish controller correctness, stability or successful completion of the intended experiment.

## 2. Complete file map

All paths in this table are relative to python-modules/ga/.

| File | Lines | Responsibility |
|---|---:|---|
| [__init__.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/__init__.py) | 97 | Package overview and the intended data flow; no executable initialization. |
| [__main__.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/__main__.py) | 47 | Module entry point for `python3 -m ga`; calls `run_ga.main()`. |
| [run_ga.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/run_ga.py) | 133 | CLI parsing, gain listing, pre-flight reporting and dispatch to `run_session()`. |
| [context.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/context.py) | 204 | Repository paths; `SimContext`; active platform/controller resolution; YAML loading and merged GA configuration. |
| [gains_codec.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gains_codec.py) | 371 | Discover tunable JSON entries; validate selections; convert gains to gene vectors and back. |
| [gains_store.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gains_store.py) | 237 | Atomic file replacement, baseline snapshot, recovery record, candidate writes, restoration and Apply. |
| [sim_runner.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/sim_runner.py) | 302 | Launch `acsl_sim`; stagger startup; associate run directories; compare copied gains; enforce deadlines and terminate children. |
| [log_reader.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/log_reader.py) | 267 | Parse Boost.Log records; validate required headers and motor numbering; locate previous logs and estimate wall time. |
| [metrics.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/metrics.py) | 266 | Compute position, velocity and motor-command RMS; detect crashes; normalize objectives and compute penalties. |
| [optimizer.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/optimizer.py) | 153 | pymoo NSGA-II, differential evolution and GA adapters using `ask()` / `tell()`. |
| [session.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/session.py) | 550 | Coordinate baseline runs, caching, generations, evaluation status, cleanup, Pareto output and final results. |
| [reporting.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/reporting.py) | 164 | Console messages; atomic JSON progress; CSV history and session folder creation. |
| [preflight.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/preflight.py) | 172 | Check dependencies, active simulator settings, gains-file presence, competing session and prior log header. |
| [gui_api.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gui_api.py) | 330 | GUI-facing settings rules, selections, session-file creation, launch command, progress reading, estimates and Apply source. |
| [utils.py](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/utils.py) | 99 | Nested-dictionary access and recursive configuration merge. |

The package has no installer or dependency declaration within python-modules/. Its external Python dependencies are NumPy, PyYAML and pymoo. pymoo is imported lazily inside Optimizer; NumPy and PyYAML are imported by the modules used by the CLI and GUI. Confirm that all three are available in the interpreter used to launch the GUI or CLI.

## 3. How one session works

```mermaid
flowchart TD
    UI["CLI or GUI"] --> S["Session coordinator"]
    CFG["Active settings and gains"] --> S
    S --> C["Gain encoding"]
    C --> O["Optimizer"]
    O --> W["Candidate gain file"]
    W --> R["Simulator processes"]
    R --> L["Controller logs and gain copies"]
    L --> M["Metrics and validity checks"]
    M --> O
    M --> A["History and Pareto results"]
    S --> B["Baseline snapshot and restoration"]
```

1. **Resolve the target.** Read config/sim-config.yaml and config/vis-config.yaml. Select the active platform and the active controller within that platform. Derive the controller gains path by uppercasing its configuration key.
2. **Merge tuning settings.** Read config/ga-config.yaml and recursively overlay an optional --session YAML file. Dictionaries merge by key; lists and scalar values are replaced. The tune list therefore replaces the default list completely.
3. **Run pre-flight.** Check the simulator settings required for this workflow, executable/gains presence, dependency availability, competing GA process and, if present, the latest controller-log header. A previous log-header mismatch is only a warning; fresh baseline logs are checked again.
4. **Prepare the session.** Attempt stale-session recovery, parse selections, build the gene codec and create the timestamped session directory. Save the merged GA settings as session.yaml.
5. **Snapshot gains.** Save the original file bytes under baseline_tune/ and write the recovery record under sim-log/.ga_session.lock.
6. **Run the baseline twice.** Use the original bytes, check the returned log contract and gain copy, calculate metrics and compare the three raw metrics between runs. Excess repeatability error prints a warning and does not stop optimization. The first baseline establishes the normalization denominators and expected endpoint.
7. **Optimize.** Ask pymoo for candidates, decode them, run those absent from the cache, score them and return the objective values to pymoo. Each generation updates history, progress and the Pareto summary.
8. **Clean up and save results.** Stop tracked simulations, restore the starting gains and deactivate the wrapper session marker. Write final reports and save the best successful nonbaseline candidate under ga_tuned/, when one was selected.

The normal cleanup path restores the baseline rather than installing the best candidate automatically. The GUI's **Apply** action installs a selected saved result afterward. After an interruption, preserve the snapshot and recovery record, confirm that simulation processes have stopped, and verify that the active gains match the intended baseline before another experiment.

The recovery file is intended to prevent overlapping sessions, but it is not an exclusive operating-system lock. Treat shared active settings and gains as belonging to one experiment while tuning.

**Source:** [Session implementation](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/session.py#L480-L550), [runner](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/sim_runner.py#L157-L283).

## 4. Introductory use

### 4.1 Choose a suitable active mission

The checked-in active mission selects **quadm / NMPC**, with visualization and terminal state printing enabled and wrapper mode disabled. It is not ready for GA operation as shipped.

The supplied **GA_template** preset selects **x8 / MRAC_GEOMETRIC**, disables visualization and terminal state printing, and enables wrapper mode. Loading this preset changes the active mission; verify the target and trajectory before starting. A template still needs a nonempty tune selection, a usable simulator build and a baseline that completes the intended mission.

The following are the exact required mode choices checked by preflight.py:

| Configuration field | Required value |
|---|---|
| sim-config: mode.enable_wrapper | true |
| sim-config: mode.enable_flightstack_loop | false |
| sim-config: debug.terminal | false |
| sim-config: debug.sim_debug_stop | false |
| sim-config: debug.developer_mode | false |
| sim-config: debug.developer_mode_steps | false |
| sim-config: debug.treat_as_rigid_body | false |
| sim-config: origin.set_origin_to_zero | true |
| sim-config: origin.set_origin_to_custom | false |
| sim-config: origin.set_origin_to_random | false |
| sim-config: motor_disturbances.reduce_efficiency | false |
| vis-config: main.enable_vis | false |

These restrictions define this tuner's supported experiment setup. In particular, this path does not tune an external SIL/HIL flight stack or a batch of randomized initial conditions.

Use the same initialized runtime environment that can already launch the compiled simulator. The GA expects build/acsl_sim and runs it with build/ as its working directory.

### 4.2 Inspect and validate from the command line

From the repository root:

```bash
python3 python-modules/ga/run_ga.py --list
python3 python-modules/ga/run_ga.py --check
```

--list shows discovered parameters and their permitted tuning modes. It can list the gains even when other pre-flight checks would block a simulation, provided the target and gains file resolve. --check does not launch simulations. Its validation is incomplete at this revision: it does not validate every numeric setting, the actual tune list or the full baseline result.

To run the package using -m, put python-modules/ on Python's import path, or run python3 -m ga from within that directory. The directory's hyphenated name is a repository container, not the Python package name.

### 4.3 Define a small selection

For the X8 geometric MRAC controller selected by GA_template, the following is a two-gene example session file. It demonstrates the interface; these bounds are illustrative and require validation for the intended experiment.

```yaml
algorithm:
  name: nsga2
  population_size: 20
  generations: 10
  seed: 42

tune:
  - path: TRANSLATIONAL.KP_translational
    mode: scaling
    bound_factor: 2.0
  - path: ROTATIONAL.KP_rotational
    mode: scaling
    bound_factor: 2.0
```

Save it, for example, as my_ga_session.yaml at the repository root, then:

```bash
python3 python-modules/ga/run_ga.py --check --session my_ga_session.yaml
python3 python-modules/ga/run_ga.py --session my_ga_session.yaml
```

The session file changes GA settings only. It does not select the simulator platform, controller or trajectory. Those remain controlled by the active simulator configuration.

In the GUI, save the GA Settings tab, select gain rows in the Gains tab, and start from the Genetic Algorithm page. The GUI writes a tune-list overlay and launches run_ga.py in a separate process. The Run tab polls progress.json and pareto.json. Stop sends SIGINT.

While tuning, keep the active mission and gains under the control of that session. Do not launch unrelated simulations that consume the same files. Before **Apply**, verify both the selected result path and the destination controller, particularly after a mission or controller change.

**Source:** [Pre-flight rules](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/preflight.py#L82-L167), [CLI](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/run_ga.py#L100-L129), [GUI bridge](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gui_api.py#L219-L241).

## 5. Gain representation and search space

### 5.1 Discovery

The codec walks the gains dictionary and recognizes:

- A dictionary containing scaling_coef and matrix as one matrix entry.
- A plain numeric value, excluding booleans, as a scalar entry.
- Other dictionaries as nested sections to traverse.

A plain numeric list without the matrix/scaling_coef wrapper is not discovered as a tunable vector. Dotted paths identify entries, such as TRANSLATIONAL.KP_translational. Case-insensitive glob exclusions are checked against the full path. The shipped exclusion is *filter*.

Discovery is based on JSON structure. It does not verify that C++ consumes the parameter, that the requested dimensions agree with C++, or that the controller remains stable after changing it. Check the selected C++ reader before choosing parameters to tune.

### 5.2 Modes

| Mode | Variables changed | Gene count and constraints |
|---|---|---|
| scaling | Matrix scaling_coef | One logarithmic gene; requires a positive coefficient. The matrix entries retain baseline values. |
| diagonal | Nonzero diagonal entries of a square matrix | One logarithmic gene per chosen entry. Zeros and off-diagonal entries retain their baseline values. |
| elements | Every nonzero matrix entry | One logarithmic gene per nonzero cell. Zero cells remain zero. |
| full | Lower-triangular Cholesky factor of the raw matrix | n(n+1)/2 genes for an n-by-n matrix. Raw baseline must be symmetric positive definite. Diagonal factor entries are logarithmic; off-diagonal factor entries are linear. Decode reconstructs L Lᵀ. |
| value | A nonzero scalar | One logarithmic gene. Sign is preserved; integer literals are rounded by the current implementation, so continuous-valued scalars must be represented and checked accordingly. |

For logarithmic entries, g = log(abs(v)) and the decoded value is sign(v) exp(g). With bound factor k > 1, the interval is g₀ ± log(k), so the magnitude ranges from abs(v₀)/k to abs(v₀)k.

The full mode has different bounds: each diagonal entry of L has the multiplicative factor range; an off-diagonal entry Lᵢⱼ has an additive half-width sqrt(Lᵢᵢ Lⱼⱼ)(1 − 1/k). Consequently, k does not directly bound each entry or eigenvalue of the reconstructed matrix by the same multiplicative factor. Full mode can introduce nonzero off-diagonal matrix entries.

Full mode preserves positive definiteness of the reconstructed raw matrix mathematically. The other modes do not generally preserve positive definiteness when off-diagonal coupling is present. The scaling coefficient is a separate retained quantity in full mode. None of these choices certifies closed-loop stability, matching conditions or the assumptions of the adaptive law.

Untuned entries are deep-copied from the baseline. The candidate is written as an entire JSON file with deterministic indentation, because the runner compares its bytes against the C++ gain-file copy.

**Source:** [Codec discovery](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gains_codec.py#L124-L171), [encoding and decoding](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gains_codec.py#L208-L371).

## 6. Objectives, crash detection and optimization

### 6.1 The log contract

By default, the required fixed headers are:

| Meaning | Exact header |
|---|---|
| Time | Controller Time [s] |
| Position error | Error in x [m], Error in y [m], Error in z [m] |
| Velocity error | Error in vx [m/s], Error in vy [m/s], Error in vz [m/s] |
| Motor commands | Normalized Thrust 1 [-], Normalized Thrust 2 [-], and so forth |

The motor-column regular expression must capture the motor index, and the detected indices must be contiguous from 1 to N. The package infers N from the header; it does not independently check the airframe's expected number of motors.

The reader strips the five Boost.Log prefix fields and parses the comma-separated payload. Unparseable scalars become NaN, nonmodal row widths may be discarded, and differing header/data widths may be truncated. Inspect raw row widths and require finite signals and strictly increasing time before accepting scores.

QRBP `mrac_long_lat` does not emit the shipped combination of standard error names and normalized motor-command columns. The other 15 implementations have matching headers at this revision; this establishes header compatibility only. See [Simulation logs](Simulation-Logs-Reference) for the controller table.

### 6.2 What is minimized

Let K be the number of included samples and N the number of logged motors. The implementation computes:

- Position: Jp = sqrt((1/K) Σₖ ||ep,k||²).
- Velocity: Jv = sqrt((1/K) Σₖ ||ev,k||²).
- Effort: Ju = sqrt((1/(KN)) Σₖ Σᵢ uᵢ,k²).

These are sample averages, without timestamp-based quadrature. Their interpretation as time RMS assumes suitable uniform sampling. Effort is an RMS proxy based on normalized motor commands; it is not measured energy or electrical power. Saturation fraction is reported separately and is not one of the three optimized objectives.

The error signals are exactly those recorded under the configured headers. MRAC model-following errors and NMPC user-trajectory errors can appear under identical names; use [tracking-error semantics](Reading-and-Preserving-Simulation-Results) to choose a common comparison quantity.

For a valid completed run, the normalized objective is clipped to [0, max_normalized] after division by max(abs(baseline metric), 10⁻⁹). If a baseline metric is nonzero and above the numerical floor, its normalized value is 1. A baseline metric of zero does not have that property.

The shipped weights are position 1.0, velocity 0.1 and effort 0.1. The weighted sum selects the single best successful evaluation and is the optimization objective for DE and GA.

| Algorithm key | Optimization input |
|---|---|
| nsga2 | All three normalized objectives as a vector. Weights influence the reported best candidate, not the three-objective dominance relation. |
| de | Weighted sum; DE/rand/1/bin with CR = 0.9 and F = 0.8. |
| ga | Weighted sum using pymoo's GA implementation. |

An objective with zero weight is still part of the NSGA-II vector and the reported three-objective Pareto comparison.

### 6.3 Crash and incomplete-run handling

Crash detection examines the entire log, including samples before ignore_initial_seconds. That setting excludes samples from RMS calculation; it does not disable crash detection during startup.

A run is flagged as crashed if a scored signal or its timestamp is nonfinite, or if the position-error norm exceeds the configured threshold continuously for at least hold_seconds. For the latter event, the recorded crash time is the start of the qualifying interval.

With T set to the first baseline's final logged time, the penalty on each objective is:

P = penalty_base × [1 + clip((T − t_survival)/T, 0, 1)].

A run ending more than time_tolerance_seconds before T receives the corresponding survival penalty. A run with no usable metrics receives the worst penalty. The default cap 100 and penalty base 1000 separate valid completed runs from penalized runs, so retain a penalty base above the maximum normalized objective when customizing these settings.

Independently verify that both baseline runs reach the intended mission endpoint with successful process outcomes and finite, nonempty scoring windows. The first recorded endpoint and a repeatability message are insufficient on their own to establish full-mission completion.

### 6.4 Caching and repeatability

The first optimizer population is sampled within bounds and seeded with the baseline as its first member. Each gene vector is rounded to 12 decimal places for the cache key. Duplicate vectors reuse the earliest evaluation rather than repeating the simulation.

For the default 20 candidates and 10 generations, there are nominally 200 optimizer candidate positions, plus two baseline flights. Baseline reuse and other duplicates reduce actual launches; gain-mismatch retries increase them. The GUI estimate uses (2 + population × generations) × prior run time / concurrency and should be treated as approximate.

The repeatability test compares the two baseline raw RMS vectors. It neither compares complete trajectories nor proves determinism. If the warning is raised, subsequent single-evaluation caching still operates. The optimizer seed controls candidate generation, not an independently validated simulator noise model.

**Source:** [Metrics](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/metrics.py#L131-L266), [optimizer](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/optimizer.py#L85-L153), [generation loop](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/session.py#L327-L410).

## 7. How concurrent runs share one gains file

The compiled controller reads a fixed active gains path. There is no per-process gains-file argument in this workflow. The runner therefore serializes startup while allowing already-started simulations to overlap:

1. Write candidate A atomically and launch A.
2. Wait for a new run directory containing a copied gains file.
3. After that acknowledgement and the launch-spacing interval, write candidate B and launch B.
4. When each process finishes, compare its copied gains file byte-for-byte with that request's payload.
5. Retry a mismatched candidate up to max_retries additional times.

With the default max_retries = 2, a gain mismatch can cause up to three attempts. Crash, timeout and general failed-result statuses are not retried by this mismatch-specific logic.

For example, the X8 geometric MRAC implementation reads parameters before initiating controller logging, and the logger then copies the active gains JSON. This makes the copy a useful acknowledgement within an isolated tuning experiment. It is still a copy of the path made after parameter loading, rather than serialization of the controller's actual in-memory values.

Keep the checkout isolated during tuning. A gains-file copy identifies the copied bytes; it does not serialize the controller’s in-memory values or independently authenticate the producing process. Preserve the request-to-run association and its console output when evaluating a candidate.

The runner polls at 0.2 s intervals. The default concurrency is three, launch spacing one second, startup timeout 180 s, and total run timeout zero (disabled). Startup is governed separately by `start_timeout_seconds`; set and assess both limits for the expected load and simulation duration.

**Source:** [Launch and acknowledgement](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/sim_runner.py#L171-L270), [X8 initialization](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp#L131-L142), [gain copying](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L498-L529).

## 8. Outputs and result interpretation

In the following paths, CTRL is the uppercased controller key and timestamp has one-second resolution.

| Location | Contents and interpretation |
|---|---|
| chrono-assets/parameters/platform/CTRL/gains_CTRL.json | Active input, temporarily replaced for each candidate and normally restored at session exit. |
| chrono-assets/parameters/platform/CTRL/baseline_tune/gains_CTRL_timestamp.json | Starting gains, preserving their original bytes. |
| chrono-assets/parameters/platform/CTRL/ga_tuned/gains_CTRL_timestamp.json | Selected successful nonbaseline best result, when the finalizer chooses one. |
| sim-log/platform/ga/timestamp/session.yaml | Merged GA configuration and tune selection. It is not a complete simulator/asset snapshot. |
| sim-log/platform/ga/timestamp/history.csv | Baseline and new recorded evaluations, raw metrics, normalized objectives, weighted score, run directory and physical gene values. Cache reuses do not create separate new-evaluation rows. |
| sim-log/platform/ga/timestamp/progress.json | Current state, counts, elapsed time, estimate, baseline and best-result summary. |
| sim-log/platform/ga/timestamp/pareto.json | Authoritative current front membership, weights, best evaluation and saved tuned-file path. |
| sim-log/platform/ga/timestamp/pareto/ | Gain files written for front members. Former members can remain here after becoming dominated. |
| sim-log/platform/ga/timestamp/console/ | Simulator stdout/stderr per request. Mismatch retries receive suffixes. |
| sim-log/platform/wrapper/date/run_N/CTRL/ | Individual candidate controller log and copied gains under params/. |
| sim-log/.ga_session.lock | PID and paths linking the active gains to the recovery snapshot. |
| sim-log/platform/ga/.gui_session.yaml | The GUI's tune-list overlay used to start a session. |

progress.json states include starting, dry_run, running, done, stopped and failed. Evaluation statuses are distinct:

| Evaluation status | Meaning in the implemented logic |
|---|---|
| ok | Usable metrics, no detected crash and no early endpoint relative to the baseline. This currently does not require exit code zero. |
| crashed | Log signals triggered crash detection. |
| ended_early | Endpoint was too early relative to the first baseline. |
| failed | No usable metrics, a runner-reported error, or a failed log contract. |
| mismatch | Copied gains differ from the request, without another runner error taking precedence. |

The CLI exit codes are 0 for completion or a successful inspection command; 1 for a failed session; 2 for pre-flight/setup rejection; and 130 for interruption through the handled stop path.

A stopped or failed session can still finalize and save successful candidates evaluated before the interruption. Therefore, a saved gain file by itself does not mean all requested generations finished.

In addition to the GA report, a reproducible experiment record needs the simulator revision/build, active mission settings, trajectory contents and relevant model/parameter assets. A null optimizer seed does not record a concrete seed for rerunning the same random search.

## 9. Developer extension points

| Intended change | Files and contracts to update |
|---|---|
| Add a controller to tuning | Confirm registry selection, conventional gain path and controller log folder; provide consumed JSON parameters and the required log signals. Discovery alone is insufficient. |
| Add a tuning mode or explicit discrete/continuous parameter type | gains_codec.py discovery, Selection validation and block construction; expose its label through MODE_DESCRIPTIONS and verify the GUI's allowed choices. |
| Add an objective | metrics.py OBJECTIVES, metric structure and scorer; optimizer dimensions; session.py's currently hard-coded objective history fields and console summaries; reporting.HISTORY_COLUMNS; GUI display and configuration. |
| Change the error reference | C++ logged signal definitions and names; GA column configuration; documentation distinguishing reference-model following from trajectory tracking. |
| Add an optimization algorithm | optimizer.ALGORITHMS and _make_algorithm(); scalar/vector score routing and validation; the GUI gets its labels through gui_api.py. |
| Support robust tuning across several missions or initial conditions | Extend session scheduling and aggregation, isolate run inputs and record scenario identity. The present code restricts random placement and tunes one active mission. |
| Make parallel evaluation independent | Add a C++ per-run configuration/gains path or run manifest, explicit run ID and consumed-input digest; update runner association and reporting together. |
| Change session cancellation or recovery | gains_store.py, sim_runner.py and run_session() must retain ownership and recovery metadata through every failure path. |

When extending tuning, preserve the contracts between numerical search, simulator orchestration, scoring, file ownership, and GUI support. Validate complete baselines and finite metrics, recovery after interruption, input types, and the association between a candidate and its logged run.

## Related reading

Return to [Technical Reference](Technical-Reference) or the [repository map](Repository-Folder-Map). Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for shared signal conventions. For control-law assumptions and their UAV interconnection, see [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) and [UAV Control System Architecture](UAV-Control-System-Architecture).


