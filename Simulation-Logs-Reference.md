# Simulation logs reference

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Start with the related workflow](Reading-and-Preserving-Simulation-Results)

The general log-schema discussion and historical controller inventory retain source revision `1d7f4ce50a54`, examined November 27, 2026. Wrapper batch paths and the GA scoring contract, baseline checks, and report interpretation were updated against `1bd727982e0c`. Source links identify the applicable revision. [Original repository snapshot][revision]

## Finding the output of a run

`sim-log/` is the simulator’s local results directory. A fresh checkout contains a zero-byte `.gitkeep` and a `.gitignore` that excludes generated files. There are no example flights in the repository. The C++ executable resolves `../sim-log` relative to its working directory. The GUI and wrapper launch it from `build/`. For the examples below, paths start at the repository root. [Directory rules][l-ignore] · [Logger startup][l-start] · [Wrapper launch][l-wrapper]

| How the run was started | Where to look under `sim-log/` | What identifies the experiment |
|---|---|---|
| One flight, wrapper off | `<platform>/YYYY_MM_DD/flight_run_HH_MM_SS/` | Local date and start time, to the second. The three YAML copies are in this run’s `config/`. |
| Wrapper batch | `<platform>/wrapper/batch_NNN/run_N/` | One numbered batch per driver session, with run numbers starting at 1. Four YAML copies live in `batch_NNN/config/` and are shared by that batch's flights. |
| Ordinary wrapper console | `<platform>/wrapper/console/run_001.log`, etc. | Combined standard output and error. This number starts at 001 for each Python invocation. Find the **CREATED LOG DIRECTORY** line inside it to identify the corresponding C++ run. |
| Genetic algorithm (GA) | `<platform>/ga/YYYY_MM_DD_HH_MM_SS/` | The evolutionary tuning session holds reports and candidate console files. Each simulated candidate produces a separate `wrapper/batch_NNN/run_N/`. Follow `run_dir` in `history.csv`. |
| External flight stack in SIL/HIL | The same single-run or wrapper flight directory | The external flight-stack switch changes which process computes control. Logged step exchanges are in `network.log` when enabled. |

Platform keys are `qrbp`, `tailsitter`, `quadm`, and `x8`. The wrapper marker `wrapper/.session.bak` records the active batch and its driver process ID. The C++ logger reuses the batch only for an active marker belonging to the same parent process; otherwise it allocates the next `batch_NNN`. The GA marks the session inactive during cleanup. Older source revisions used date-based wrapper folders, so follow the recorded run path when examining archived flights. [Single-flight allocator][l-single] · [Batch allocation and settings archive][l-number] · [GA cleanup][l-gaend]

### The shipped medium-quadrotor example

The active YAML selects `quadm`, NMPC, a minimum-jerk polynomial trajectory, MIL, and `debug.log_physics: true`. After a successful ordinary run, open `sim-log/quadm/<date>/flight_run_<time>/`. Start with these four paths. [Run settings][l-settings] · [Platform][l-selection] · [Controller][l-ctrlchoose] · [Selected trajectory][l-traj]

| Path inside that flight | Question it answers |
|---|---|
| `config/sim-config.yaml`, `config/phy-config.yaml`, `config/vis-config.yaml` | Which settings were copied at startup? The trajectory filename in the first file points back to an asset. |
| `physics.log` | Where did the simulated chassis and propellers move? Use `chassis_t` for time in seconds and `chassis_x`, `chassis_y`, `chassis_z` for position in North–East–Down (NED) coordinates. Increasing `chassis_z` denotes downward motion. |
| `NMPC/controller_log.log` | What did NMPC receive, command and compute? The header includes the user reference, errors, solve time, costs, moments, and motor commands. |
| `NMPC/params/gains_NMPC.json` | Which local NMPC gain file was copied when controller logging started? Compare this copy across runs. |

A SIL/HIL run differs in two important ways. The selected local controller is still constructed and can leave its header and local gains in the run folder. Its `run()` method is bypassed, so these files cannot establish what gains the external controller used. The shipped **SIL_HIL Default** preset disables physics logging and enables network logging. A header-only local controller log and an absent `physics.log` are therefore consistent with a successful external flight. Developer mode also bypasses the per-step controller calls. [Controller construction][l-factory] · [NMPC initialization][l-init] · [Update dispatch][l-dispatch] · [SIL/HIL preset][l-silcfg]

### Choosing a file and a time axis

| File | When it is populated | Format and interpretation |
|---|---|---|
| `physics.log` | `debug.log_physics` enables the sink and one row per completed physics update. | Boost.Log text. Use the simulated time in the chassis block. The bridge advances Chrono before logging, so the first ordinary sample is one physics step after startup. The shipped step is 0.005 s, or 200 samples per simulated second. |
| `<CONTROLLER>/controller_log.log` | The built-in controller initializes its own logger independently of the physics and terminal switches. It writes data when the local controller executes. | Boost.Log text. Use `Controller Time [s]`. Where present, `Algorithm Execution Time [us]` measures elapsed computation time. Its units and meaning differ from the simulation clock. Read the file’s own header for controller-specific columns. |
| `network.log` | `mode.enable_flightstack_loop` and `debug.log_network`, when the file opens. One row follows each accepted Step reply. | Plain comma-separated text with `time, seq, rtt_us, motor1, …, motor8`. Time is simulated seconds. RTT is elapsed microseconds from the simulator’s request through the reply, including transport and controller computation. All eight normalized reply slots are recorded. The bridge applies only the platform’s first `GetPropCount()` entries. |
| `network_summary.log` | Written by `Finish()` if the network log is open, before waiting for the finish reply. | Plain text. Successful Step count, RTT minimum/mean/99th percentile/maximum, cumulative wait, elapsed wall time and real-time factor, or a message that no steps were timed. A summary file alone cannot confirm that the external stack acknowledged Finish. |
| Wrapper or GA `console/*.log` | A Python launcher captures the child’s output. | Human-readable setup diagnostics, errors and any enabled terminal state output. An ordinary direct launch sends this output to its terminal. |

The five bracketed fields on physics and controller lines are wall-clock timestamp, thread ID, tag, process ID and Boost line ID. After them comes a comma-delimited header or numeric payload, usually with an empty field at each end. Join physics and control records on simulated time. The wall-clock timestamp is appropriate for elapsed runtime, and the Boost line ID is shared infrastructure rather than a simulation step index. [Physics switch][l-phyinit] · [Per-step write][l-writephy] · [Physics sink][l-physhead] · [Controller sink][l-ctrlsink] · [Step size][l-stepcfg] · [Clock advance][l-advance] · [Network switch][l-gatenet] · [Network file][l-netopen] · [Accepted replies][l-netstep] · [Motor dispatch][l-motors] · [Finish and timing][l-summary]

**Read an NMPC log in Python.** From the repository root, set `run` to the flight directory you want to inspect. This uses the project’s reader and NumPy. For this controller, positive `Error in x [m]` means the vehicle’s north position exceeds the user-commanded north position. [Log reader][l-reader] · [NMPC error definition][l-nerror]

```bash
run='sim-log/quadm/YYYY_MM_DD/flight_run_HH_MM_SS'
PYTHONPATH=python-modules python3 - "$run/NMPC/controller_log.log" <<'PY'
import sys
from pathlib import Path
from ga.log_reader import read_controller_log

log = read_controller_log(Path(sys.argv[1]))
t = log.column("Controller Time [s]")
ex = log.column("Error in x [m]")
print(f"{len(t)} samples, {t[0]:g} to {t[-1]:g} s")
print(f"Peak absolute north error: {abs(ex).max():g} m")
PY
```

## How records are written and interpreted

### Physics columns and frames

The bridge emits a `chassis` block followed by `propeller_1` through `propeller_P`. Each block has 45 fields in the following order. A four-propeller QRBP, tailsitter or medium quadrotor therefore has **225 numeric columns**. The X8 has **405**. A separate body such as the X8 payload has no block. [Header builder][l-fields] · [State serializer][l-serialize] · [X8 payload setup][l-x8payload]

| Fields per body | Suffixes, in order | Meaning |
|---|---|---|
| 1 | `_t` | Chrono simulation time, s. Repeated for each body. |
| 9 | `_x/y/z`, `_vx/vy/vz`, `_ax/ay/az` | Position (m), velocity (m/s) and acceleration (m/s²), expressed in NED. Position is the auxiliary reference point. Linear velocity and acceleration are taken at the center of mass. A rotating body with an offset between those points can show a difference between the logged velocity and the derivative of logged position. |
| 6 | `_phi/theta/psi`, then the same three with `_bp` | Attitude angles, rad. The chassis uses a separate biplane orientation convention for the second triplet. |
| 8 | `_q0/q1/q2/q3`, then the same four with `_bp` | Quaternions, scalar component first. The chassis supplies both attitudes. |
| 12 | `_wx/wy/wz`, the same three with `_bp`, then `_alphx/alphy/alphz` and their `_bp` counterparts | Body angular rates (rad/s) and accelerations (rad/s²), with biplane components for the chassis. |
| 9 | `_muIx/muIy/muIz`, `_muJx/muJy/muJz`, `_tauJx/tauJy/tau_Jz` | Resultant applied force in inertial NED and body coordinates (N), followed by applied torque from Chrono (N·m). The last column is spelled, for example, `chassis_tau_Jz`. Chrono excludes constraint reactions from its applied-load getters. |

**Exclude all 13 `propeller_N_*_bp` fields from attitude and angular-motion analysis.** The propeller getter leaves these members at their Chrono defaults. All are zero, including the four quaternion entries. That quaternion has zero norm. The ordinary propeller attitude and angular-motion fields are populated. The chassis biplane fields are computed regardless of the switch that chooses which attitude to feed the controller. [Chassis getter][l-chassis] · [Propeller getter][l-prop] · [Chrono vector default][l-vec] · [Chrono quaternion default][l-quat] · [Chrono body frames][l-com] · [Applied loads][l-loads]

### Controller headers, gains and tracking errors

The table below preserves the controller-directory inventory from revision `1d7f4ce50a54`. These implementations use the common writer for `controller_log.log` and `params/gains_<CONTROLLER>.json`. Consult [Supported Platforms and Controllers](Supported-Platforms-and-Controllers) for the later controller additions. This inventory is not a certification that every listed controller meets the current GA contract. [Original controller factory][l-registry] · [Gains copy][l-copygains]

| Platform | Controller directory names in the original inventory |
|---|---|
| `quadm` | `MRAC_GEOMETRIC`, `MRAC_GEOMETRIC_NA_EBCI`, `MRAC_OMEGA`, `NMPC`, `NMPC_HYBRID` |
| `x8` | `MRAC_GEOMETRIC`, `MRAC_OMEGA` |
| `tailsitter` | `MRAC_GEOMETRIC`, `MRAC_HYBRID` |
| `qrbp` | `MRAC_GEOMETRIC`, `MRAC_LONG_LAT`, `MRAC_OBSERVER`, `MRAC_OMEGA`, `PID_GEOMETRIC`, `PID_OMEGA`, `PID_QUATERNION` |

For GA tuning at revision `1bd727982e0c`, verify these columns on a fresh controller log. The default contract uses the following names. [Required columns][l-contract]

| Data | Header names |
|---|---|
| Simulation time | `Controller Time [s]` |
| Plant position | `Position x [m]`, `Position y [m]`, `Position z [m]` |
| User position | `User Position x [m]`, `User Position y [m]`, `User Position z [m]` |
| Plant velocity | `Velocity x [m/s]`, `Velocity y [m/s]`, `Velocity z [m/s]` |
| User velocity | `User Velocity x [m/s]`, `User Velocity y [m/s]`, `User Velocity z [m/s]` |
| Motor commands | `Normalized Thrust 1 [-]` through `Normalized Thrust N [-]`, without gaps in motor numbering |

The tuner forms **plant-minus-user** errors from these pairs, computes the RMS position and velocity error norms, and computes RMS normalized commands across time and motors. The two baseline evaluations check the header, gains copy, successful process exit, matching announced trajectory durations, and finite metrics over a usable scoring window. The default 5 s minimum survival check can admit a baseline that crashes later. Thus, inspect the actual mission coverage as well as the baseline acceptance status. [Baseline checks][l-dry] · [GA metrics][l-metrics]

Three distinctions matter when comparing controllers.

- **Which trajectory is the reference?** On `quadm`, NMPC logs position and velocity relative to the user trajectory under the six standard error headers. Geometric MRAC logs plant minus reference-model state under those same headers. To compare user-trajectory tracking across the two controllers, subtract the `User Position` and `User Velocity` triplets from the corresponding vehicle triplets on each file’s time grid. For MRAC, the plant-to-user error equals the plant-to-model error plus the model-to-user error. With the current default configuration, the GA computes those same plant-to-user differences directly. The precomputed `Error in ...` columns remain controller-specific diagnostics. [NMPC][l-nerror] · [Geometric MRAC][l-merror] · [GA metrics][l-metrics]
- **Which motor thrust is expressed in newtons?** On the X8, `Thrust Motor 1 [N]` is the saturated thrust for geometric MRAC and the pre-saturation request for MRAC Omega. On the medium-quadrotor NMPC, separate headers identify raw thrust, saturated thrust and normalized output. Use the explicitly defined quantity for the controller and comparison at hand. [X8 geometric row][l-thrgeom] · [X8 Omega row][l-thromega] · [NMPC header and row][l-nschema]
- **Which zeros represent measurements?** MRAC Omega on `quadm`, `qrbp` and `x8`, and MRAC Observer on `qrbp`, write 31 literal zeros per row under aerodynamic and dynamic-inversion headers. A zero in those channels cannot establish zero lift, sideslip, or load. Some integrated-error headers also use the instantaneous error’s units. [QRBP field names][l-zerohead] · [QRBP Omega row][l-zerorow] · [QRBP Observer row][l-zeroobs] · [Example integral fields][l-units]

The bundled reader converts nonnumeric fields to NaN, keeps the most frequent data-row width, and limits columns to the common header/data width. For a result used in a paper, check raw row widths, finite values, strictly increasing timestamps, timestamp gaps, and the final simulation time before computing aggregates. A damaged interior row can disappear during import. [Reader behavior][l-reader]

### Following one tuning evaluation

Start with `sim-log/<platform>/ga/<timestamp>/history.csv`. Identify the evaluation by `eval_id` and follow `run_dir` to the wrapper flight data. In that flight, the controller's `params/` holds the copied candidate gains, and `controller_log.log` supplies the state, user-reference, and motor-command histories used for scoring. The runner discovers new run folders, waits for a gains copy, and compares its bytes with the planned candidate. A retry can have a separate console file. The console's `TRAJECTORY TMAX [s]` supplies the intended mission duration used for early-end and survival penalties; it is independent of the baseline's last logged sample. [Candidate-to-flight association][l-match] · [History row][l-history] · [Retries][l-retry] · [Duration and scoring][l-metrics]

| Path | Purpose |
|---|---|
| `ga/<timestamp>/session.yaml` | Resolved GA configuration, including the selected tune list. The GUI’s `ga/.gui_session.yaml` is a reusable input to the launcher. |
| `ga/<timestamp>/progress.json` | Current status, rewritten as the session advances. The GUI reads this file. |
| `ga/<timestamp>/history.csv` | Recorded evaluations, status, run directory when known, scores, physical metrics and gene values. |
| `ga/<timestamp>/console/*.log` | Per-evaluation simulator output, e.g. `baseline_1.log`, `g003_c007.log` or a suffixed retry. |
| `ga/<timestamp>/pareto.json`, `pareto/*.json` | The JSON lists the current nondominated successful candidates from the evaluated history and their gains paths. Former front members’ gain files can remain on disk. Use `pareto.json` to determine membership. |
| `sim-log/.ga_session.lock` | Shared GA recovery record with the process ID, active gains path and baseline snapshot path. Preserve it if a session is interrupted until the baseline has been recovered. |

A session also writes under `chrono-assets/parameters/<platform>/<CONTROLLER>/`. `baseline_tune/` contains the original gains snapshot. A selected improvement is saved in `ga_tuned/`, and normal cleanup restores the active gains. When archiving a tuning study, keep the GA session and the referenced wrapper flights together. The reports can contain absolute paths tied to the original checkout. [Report files][l-reports] · [GA session creation][l-gasetup] · [Pareto membership][l-pareto] · [Gains lifecycle][l-lock] · [GUI session input][l-gui]

### Extending the logging code

| Intended change | Code to edit together |
|---|---|
| Change flight paths or run identity | `simlog::ConfigureLogDirectorySingleRun()` and `ConfigureLogDirectoryWrapperRun()` in `src/sim-utilities/sim-logger.cpp`. Check the ordinary wrapper’s marker logic and the GA runner’s directory and copied-gains discovery. A path-format change can break candidate association. [C++ allocator][l-number] · [Python discovery][l-match] |
| Add a physical quantity | Populate it in each relevant getter in `src/sim-uav/sim-uav.tpp`, serialize it in `m_states::SerializeStateData()`, and add the corresponding suffix in `simbridge::ConfigureHeaders()`. Check one four- and one eight-propeller file, including field order and an identifiable test value. [Header][l-fields] · [Serializer][l-serialize] · [Propeller getter][l-prop] |
| Add a controller diagnostic | Change that controller’s `ConfigureHeaders()` and `LogData()` in the same order. Append fields where positional readers depend on earlier columns. Matrix helpers label zero-based `(row\|column)` entries by columns first. Preserve the GA-required names or update the specification and its readers. [NMPC implementation][l-nschema] · [Matrix helpers][l-matrix] · [Required columns][l-contract] |
| Change a network or GA report | For network fields, change both the header and Step writer in `sim-lockstep.cpp`. For score inputs, trace `ga/log_reader.py` through `ga/metrics.py`, `ga/session.py` and `ga/reporting.py`. The GUI reads the JSON schemas directly. [Network writer][l-netstep] · [Reader][l-reader] · [Metrics][l-metrics] · [Reports][l-reports] |

### What a saved flight can establish

Single-run configuration copies and local gains identify many inputs. The archive does not include the trajectory asset’s contents, simulator commit or binary, or a structured record of the sampled random origin. The random-placement code prints the sampled position to standard output. A current wrapper batch shares its own `batch_NNN/config/` across flights; older date-based archives may share `wrapper/config/` across batches. Ordinary wrapper console filenames are reused. For a repeatable experiment, retain the source revision, actual trajectory asset and run-specific settings alongside the flight. For SIL/HIL, include the external flight-stack revision, gains and log. Two single flights of the same platform started within one wall-clock second can reuse a directory. A run folder can also be created before initialization or before a handshake succeeds. Check for samples, their final simulated time, and the process outcome when determining whether a flight completed. [Copy policy][l-single] · [Random placement][l-origin] · [Shared YAML][l-wrapcfg] · [Wrapper console][l-wrapper]

## Related reading

Return to [Technical Reference](Technical-Reference) or the [repository map](Repository-Folder-Map). Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for shared signal conventions. For control-law assumptions and their UAV interconnection, see [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) and [UAV Control System Architecture](UAV-Control-System-Architecture).

[l-advance]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L928-L948
[l-chassis]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1392-L1499
[l-com]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/chrono/physics/ChBodyAuxRef.h#L37-L50
[l-contract]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/config/ga-config.yaml
[l-copygains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[l-ctrlchoose]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml#L185-L194
[l-ctrlsink]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[l-dispatch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L961-L1020
[l-dry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[l-factory]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L339-L357
[l-fields]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1261-L1308
[l-gaend]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[l-gasetup]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[l-gatenet]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1416-L1436
[l-gui]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gui_api.py
[l-history]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[l-ignore]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/sim-log/.gitignore#L1-L6
[l-inactive]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L317-L330
[l-init]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L106-L119
[l-loads]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/chrono/physics/ChBody.h#L342-L352
[l-lock]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_store.py
[l-match]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/sim_runner.py
[l-matrix]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/sim-templated-helpers.hpp#L337-L354
[l-merror]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L296-L310
[l-metrics]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/metrics.py
[l-motors]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L889-L904
[l-nerror]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L194-L206
[l-netopen]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp#L99-L109
[l-netstep]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp#L235-L290
[l-nschema]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L567-L724
[l-number]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[l-origin]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L251-L274
[l-pareto]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[l-phyinit]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-bridge/sim-bridge.hpp#L99-L116
[l-physhead]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1152-L1221
[l-prop]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1513-L1595
[l-quat]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/chrono/core/ChQuaternion.h#L520-L526
[l-reader]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/log_reader.py
[l-registry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp#L183-L211
[l-reports]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/reporting.py
[l-retry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[l-selection]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml#L91-L102
[l-serialize]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-uav.hpp#L375-L414
[l-settings]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml#L45-L80
[l-silcfg]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/SIL_HIL%20Default/sim-config.yaml#L45-L69
[l-single]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[l-start]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[l-stepcfg]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/phy-config.yaml#L55-L64
[l-summary]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp#L296-L348
[l-thrgeom]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp#L947-L971
[l-thromega]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-omega/mrac-omega-x8.cpp#L979-L1002
[l-traj]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml#L205-L221
[l-units]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L728-L786
[l-vec]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/chrono/core/ChVector3.h#L485-L490
[l-wrapcfg]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[l-wrapper]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L211-L224
[l-writephy]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1117-L1124
[l-x8payload]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-x8/sim-x8.hpp#L83-L98
[l-zerohead]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-omega/mrac-omega-qrbp.cpp#L715-L749
[l-zeroobs]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-observer/mrac-observer-qrbp.cpp#L1844-L1852
[l-zerorow]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-omega/mrac-omega-qrbp.cpp#L894-L935
[revision]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56
