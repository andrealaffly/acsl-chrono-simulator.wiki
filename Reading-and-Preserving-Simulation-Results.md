# Reading and Preserving Simulation Results

Use the physics log to see how the simulated vehicle moved, the controller log to see what the controller computed, and the run configuration to record the conditions under which it happened. This page walks through those records, compares geometric MRAC and NMPC on the same medium quadcopter, and shows how to use that analysis for X8 gain validation.

## Find the run and choose the log

Run a mission from the simulator GUI or launch the built executable from `build/`. Find the **CREATED LOG DIRECTORY** line in the console and record that path. A standalone flight on QUADM typically looks like this. [How to Use the Simulator](How-to-Use-the-Simulator) · [Single-run directory creation][single-run].

```text
sim-log/quadm/YYYY_MM_DD/flight_run_HH_MM_SS/
  config/
    sim-config.yaml
    phy-config.yaml
    vis-config.yaml
  physics.log
  NMPC/
    controller_log.log
    params/gains_NMPC.json
```

The controller directory is `MRAC_GEOMETRIC/` for geometric MRAC. For ordinary single runs, the three YAML copies show the settings archived at startup. The controller's `params/` directory holds its copied local gains. Enable `debug.log_physics` to write `physics.log`. [Configuration copies][single-run] · [Controller log and gains copy][controller-files] · [Physics logging switch][physics-switch].

| What you want to know | Where to look | Time column |
|---|---|---|
| Where did the chassis go? | `physics.log`, beginning with the `chassis_` fields | `chassis_t`, simulated seconds |
| What reference, error, and commands did the local controller use? | `<CONTROLLER>/controller_log.log`. Read that controller's header for its signals. | `Controller Time [s]`, simulated seconds |
| What commands did the external flight stack return? | `network.log` in SIL/HIL, with network logging enabled | `time`, simulated seconds. `rtt_us` measures round-trip wall time in microseconds. |
| Did startup and termination succeed? | Console output, process exit status, and the final simulation samples | Use the final simulated timestamp to check coverage. |

At the GA revision covered here, wrapper-mode flights use `sim-log/<platform>/wrapper/batch_NNN/run_N/`, with settings in that batch's `config/`. Older date-based wrapper archives remain interpretable through their recorded paths. Match each console file to the simulator directory printed inside it. For a genetic algorithm (GA) session, follow `run_dir` in `ga/<session>/history.csv` and keep the reports with the referenced flights. [Current batch allocation][wrapper-config] · [Trace a tuning candidate to its flight](Controller-Parameters-and-Gain-Tuning#trace-a-candidate-to-the-actual-flight).

The physics and controller files have a Boost.Log prefix before the comma-separated payload. Use the simulated time in the payload to align plots. On a fixed-step MIL run, samples normally occur once per physics step and start at the first step after zero. A command recorded at $t_k$ affects the next physics interval. The time in the text prefix is wall-clock time. [State and command update][bridge-step] · [Physics log writer][physics-write] · [Controller log reader][log-reader] · [Simulation time and reference grids](Coordinate-Frames-Units-and-Timing#simulation-time-reference-grids-and-elapsed-time).

## Check that the run covers the intended interval

1. Confirm the archived platform, controller, trajectory, step size, and stop setting. In a normal mission, the simulator stops at the first step that reaches or exceeds the trajectory module's end time. An enabled `debug.sim_debug_stop` uses `debug.sim_stop_time` as the stopping threshold.
2. Check the console and exit status, then confirm the expected first and last timestamps. A run directory can exist before a controller produces data. With fixed-step logging, check the intervals between rows for gaps or duplicates and confirm that the fields used in the analysis are finite.
3. Check mission performance separately. Reaching the final simulation time establishes time coverage. A successful landing or acceptable tracking error requires a criterion based on the trajectory and vehicle state.

The bundled controller reader looks up columns by name and can discard rows with irregular field counts. A timestamp check after import helps detect missing rows, and the raw file is useful for investigating a failed check. [Loop and stop logic][run-loop] · [Run creation at startup][logger-config] · [Simulator exit status in the GUI][gui-exit] · [Controller log reader][log-reader].

For the [two-origin batch example](Configuring-Missions-and-Running-Batches#set-up-both-batches-in-the-gui), check each flight against its 5 s debug stop. The controller comparison below starts from a fresh load of **Default** and uses the full mission.

## Worked comparison of geometric MRAC and NMPC

### Run the two controllers

Use the **Default** mission as the baseline. It selects QUADM in MIL, uses a 5 ms physics step and the `bean_trajectory_modified0p8.json` polynomial trajectory, and enables physics logging. Disable the debug stop and use the ordinary motor interface, the default fixed origin, and no motor disturbance. [Ready-made missions](Supported-Platforms-and-Controllers#ready-made-missions) · [Default mission][default] · [Physics step][default-physics] · [Trajectory asset][bean].

1. Load **Default** and run `quadm / nmpc`. Record the console's run path and preserve the console output.
2. With the same mission settings, select `quadm / mrac_geometric` in place of `quadm / nmpc` and run it. Use the controller's own gains. Confirm a distinct run directory before collecting the files. The single-run directory name has one-second resolution.
3. Verify both flights reach the nominal **41.8 s** mission end, allowing one final physics step for the stopping check. This example uses the run's first logged sample, **0.005 s**, through **27.5 s**, inclusive, for performance comparisons.

The trajectory's last waypoint is at 28.8 s. The rest of the nominal mission covers 7 s of hover, 4 s of landing, and a 2 s post-landing buffer. The comparison interval leaves room for the NMPC controller's full 0.90 s preview to remain inside the waypoint phase. It measures tracking along that part of the path. To compare hover or landing, define a shared reference for the phase and verify the reference used for scoring. [Polynomial trajectory timing][poly-timing] · [Landing and buffer constants][poly-header] · [NMPC reference preview][nmpc-preview] · [Prediction step][nmpc-gains].

### Build the same tracking error

Read the chassis position in NED, $p_k$, and the user trajectory position, $p_{\mathrm{user},k}$, from each controller log. Use the same definition for both controllers.

$$
e_k=p_k-p_{\mathrm{user},k}.
$$

| Quantity | QUADM log columns |
|---|---|
| Vehicle position | `Position x [m]`, `Position y [m]`, `Position z [m]` |
| Prescribed position | `User Position x [m]`, `User Position y [m]`, `User Position z [m]` |
| MRAC internal model position | `Reference Position x [m]`, `Reference Position y [m]`, `Reference Position z [m]` in `MRAC_GEOMETRIC` |

On QUADM, the standard `Error in x [m]`, `Error in y [m]`, and `Error in z [m]` columns describe plant-to-model error in geometric MRAC and plant-to-user error in NMPC. Their velocity error columns follow the same distinction. The MRAC error to the model is useful for diagnosing adaptation, while $e_k$ measures tracking of the requested path. Use the `Velocity` and `User Velocity` triplets to compute a comparable velocity error if needed. [User trajectory and MRAC reference trajectory](Structure-of-the-UAV-Control-Systems#the-user-trajectory-and-the-mrac-reference-trajectory) · [What the tuner scores](Controller-Parameters-and-Gain-Tuning#understand-what-the-tuner-scores) · [Geometric MRAC error definition][mrac-error] · [NMPC error definition][nmpc-error] · [MRAC log fields][mrac-state] · [NMPC log fields][nmpc-state].

For $n$ samples on the common uniform grid, report position RMS and sampled peak error in metres.

$$
e_{\mathrm{RMS}}=\sqrt{\frac{1}{n}\sum_{k=1}^{n}\lVert e_k\rVert_2^2},
\qquad
e_{\mathrm{peak}}=\max_{1\le k\le n}\lVert e_k\rVert_2.
$$

Use the same interval and frame for both metrics. The peak is the largest logged sample. For nonuniform samples, choose a common grid or specify how intervals are weighted.

### Compare motor commands and thrust limits

| Quantity | Geometric MRAC | NMPC |
|---|---|---|
| Normalized motor command | `Normalized Thrust i [-]` | `Normalized Thrust i [-]` |
| Controller's limited thrust in N | `Thrust Motor i [N]` | `Saturated Thrust i [N]` |
| Pre-limit motor thrust vector | Computed internally as `cim.Thrust` | `Thrust i [N]` |

For these QUADM controllers, the configured per-motor thrust bounds are 0.3 and 18 N. Plot the four limited thrust traces against these bounds and report the fraction of motor samples **at a bound** within a stated tolerance. A thrust value can lie at a bound even when the limiter made no adjustment. The dimensionless command has its own diagnostic. For example, the GA reports how often it lies near 0 or 1. The plant uses a calibration curve to turn that command into physical thrust, and the physics log records the resultant load on the body. [Allocation, saturation, and calibration](Structure-of-the-UAV-Control-Systems#allocation-saturation-and-calibration) · [QUADM thrust bounds][quadm-params] · [MRAC motor columns][mrac-motor] · [MRAC row values][mrac-row] · [NMPC motor columns][nmpc-motor] · [NMPC row values][nmpc-row] · [Actuator calibration][actuator].

### Compute the metrics and plot the results

Run this from the repository root with NumPy and Matplotlib available in the analysis environment. Replace the two paths with the recorded run directories. The settings at the top describe this QUADM example. The script checks coverage, confirms a common scoring grid and logged translational reference, prints the tracking metrics and bound percentages, and saves a plot. [Built-in controller log reader][log-reader].

```bash
first_run='path/to/the/MRAC/flight_directory'
second_run='path/to/the/NMPC/flight_directory'
PYTHONPATH=python-modules python3 - "$first_run" "$second_run" comparison.svg <<'PY'
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from ga.log_reader import read_controller_log

STEP = 0.005
MISSION_END = 41.8
SCORE_START, SCORE_END = 0.005, 27.5
TIME_TOL = 1e-6
THRUST_TOL = 1e-4
TIME_COLUMN = "Controller Time [s]"
POSITION_COLUMNS = [f"Position {axis} [m]" for axis in "xyz"]
REFERENCE_COLUMNS = [
    f"User {quantity} {axis} [{units}]"
    for quantity, units in (("Position", "m"), ("Velocity", "m/s"), ("Acceleration", "m/s^2"))
    for axis in "xyz"
]
COMMAND_COLUMN = "Normalized Thrust {i} [-]"

CASES = (
    {
        "label": "Geometric MRAC",
        "controller": "MRAC_GEOMETRIC",
        "motor_count": 4,
        "thrust_column": "Thrust Motor {i} [N]",
        "thrust_bounds": (0.3, 18.0),
    },
    {
        "label": "NMPC",
        "controller": "NMPC",
        "motor_count": 4,
        "thrust_column": "Saturated Thrust {i} [N]",
        "thrust_bounds": (0.3, 18.0),
    },
)

if not STEP <= SCORE_START <= SCORE_END <= MISSION_END:
    raise ValueError("Choose a scoring interval from the first sample through mission end")

def read_flight(folder, case):
    path = Path(folder) / case["controller"] / "controller_log.log"
    log = read_controller_log(path)
    time = log.column(TIME_COLUMN)
    expected = STEP * np.arange(1, len(time) + 1)
    if not np.allclose(time, expected, rtol=0, atol=TIME_TOL):
        raise ValueError(f"{path}: missing, duplicated, or unexpected time samples")
    if not MISSION_END - TIME_TOL <= time[-1] <= MISSION_END + STEP + TIME_TOL:
        raise ValueError(f"{path}: expected end near {MISSION_END:g} s, got {time[-1]:g} s")

    position = log.columns_array(POSITION_COLUMNS)
    reference = log.columns_array(REFERENCE_COLUMNS)
    motors = range(1, case["motor_count"] + 1)
    command = log.columns_array([COMMAND_COLUMN.format(i=i) for i in motors])
    thrust = log.columns_array([case["thrust_column"].format(i=i) for i in motors])
    for values in (position, reference, command, thrust):
        if not np.isfinite(values).all():
            raise ValueError(f"{path}: nonfinite data in the selected columns")

    score = (expected >= SCORE_START - TIME_TOL) & (expected <= SCORE_END + TIME_TOL)
    if not score.any():
        raise ValueError(f"{path}: no samples fall in the scoring interval")
    error = np.linalg.norm(position[score] - reference[score, :3], axis=1)
    return time[score], error, reference[score], command[score], thrust[score]

flights = [read_flight(folder, case) for folder, case in zip(sys.argv[1:3], CASES)]
time_a, _, reference_a, _, _ = flights[0]
time_b, _, reference_b, _, _ = flights[1]
if time_a.shape != time_b.shape or not np.allclose(time_a, time_b, rtol=0, atol=2 * TIME_TOL):
    raise ValueError("The scored time grids differ")
if not np.allclose(reference_a, reference_b, rtol=2e-6, atol=1e-6):
    raise ValueError("Logged user trajectories differ on the scoring grid")

fig = plt.figure(figsize=(10, 8), constrained_layout=True)
grid = fig.add_gridspec(3, 2)
error_ax = fig.add_subplot(grid[0, :])
command_left = fig.add_subplot(grid[1, 0], sharex=error_ax)
thrust_left = fig.add_subplot(grid[2, 0], sharex=error_ax)
command_axes = (command_left, fig.add_subplot(grid[1, 1], sharex=error_ax, sharey=command_left))
thrust_axes = (thrust_left, fig.add_subplot(grid[2, 1], sharex=error_ax, sharey=thrust_left))

for column, (case, flight) in enumerate(zip(CASES, flights)):
    name = case["label"]
    time, error, _, command, thrust = flight
    lower_thrust, upper_thrust = case["thrust_bounds"]
    lower = np.isclose(thrust, lower_thrust, rtol=0, atol=THRUST_TOL)
    upper = np.isclose(thrust, upper_thrust, rtol=0, atol=THRUST_TOL)
    rms = np.sqrt(np.mean(error**2))
    print(f"{name}: RMS {rms:.4g} m, peak {error.max():.4g} m, "
          f"lower bound {lower.mean():.1%}, upper bound {upper.mean():.1%}")

    error_ax.plot(time, error, label=name)
    command_ax, thrust_ax = command_axes[column], thrust_axes[column]
    for i in range(case["motor_count"]):
        command_ax.step(time, command[:, i], where="post", label=f"Motor {i + 1}")
        thrust_ax.step(time, thrust[:, i], where="post")
    for bound in (lower_thrust, upper_thrust):
        thrust_ax.axhline(bound, color="0.5", linestyle="--", linewidth=0.8)
    command_ax.set(title=name, ylabel="Normalized command")
    thrust_ax.set(xlabel="Simulation time [s]", ylabel="Limited thrust [N]")
    command_ax.legend(ncol=2)

error_ax.set(ylabel="Position error norm [m]")
error_ax.legend()
fig.savefig(sys.argv[3])
PY
```

The bound percentages count motor-by-time samples over the selected window. The plot shows which motor reached a bound and when. Report the platform, trajectory, scoring interval, gain files, and disturbance settings alongside any metrics.

## Adapt the comparison to another setup

Start with the [experiment design](Configuring-Missions-and-Running-Batches#design-a-comparison). Use a common user reference and a common phase for a tracking comparison. Check the position frame, units, and physical point on each aircraft. In particular, the initial origin is set at the chassis center of mass and the controller can report position at the chassis reference point. [Position and velocity conventions](Coordinate-Frames-Units-and-Timing#position-and-velocity-refer-to-physical-points).

| Script settings | Where to find the values |
|---|---|
| `STEP`, `MISSION_END` | Read the effective `StepSize` in the physics YAML. Use the selected trajectory module's end time or the enabled debug stop to check run coverage. If the planned end times differ, check each run against its own end time. |
| `SCORE_START`, `SCORE_END` | Choose the same interval for both runs based on the question, the trajectory phase, and any controller preview. Check that both runs cover the interval. |
| `TIME_COLUMN`, `POSITION_COLUMNS`, `REFERENCE_COLUMNS` | Read each log header. The script uses a common header for these fields and expects position, velocity, and acceleration triplets in that order for the reference check. If names differ, supply the matching fields separately for each case. Verify their meaning and units using the controller's log writer. |
| `CASES`, `COMMAND_COLUMN` | Use each run's controller folder, actual motor channel count, and column names for normalized commands and limited thrust. Take the limits in newtons from the active controller's platform parameters. If the command headers differ between cases, specify them per case. |

The script is for local controller logs with a common fixed sampling step and per-motor outputs. When sample times differ, check raw coverage first, then align state and reference data on a documented shared simulation-time grid or use a time-weighted metric over the same interval. State the sample grid used for any reported peak. When a controller omits the user reference, pair logged state with the prescribed trajectory evaluated at the same simulated time and in the same frame. For SIL/HIL, use the enabled physics, network, and external controller logs. Compare motor metrics only for channels with matching meanings and units, and report the motor count and limits with bound occupancy. For other actuation interfaces, use the applicable logged inputs. [SIL/HIL logging](SIL-and-HIL-Simulations) · [Direct thrust and moments](Structure-of-the-UAV-Control-Systems#direct-thrust-and-moments).

### X8 baseline and candidate gains

Use the two X8 flights from [candidate validation](Controller-Parameters-and-Gain-Tuning#validate-a-selected-candidate-then-apply-it) as the script inputs, with the baseline directory first. Relabel the entries in `CASES` as **Baseline gains** and **Candidate gains**. Set these values in both entries and keep the shared time, position, user-reference, and normalized command columns as shown above. [X8 controller log headers][x8-log-state] · [X8 command and thrust headers][x8-log-motors] · [X8 thrust bounds][x8-bounds].

| Key | Value for both X8 flights |
|---|---|
| `"controller"` | `"MRAC_GEOMETRIC"` |
| `"motor_count"` | `8` |
| `"thrust_column"` | `"Thrust Motor {i} [N]"` |
| `"thrust_bounds"` | `(0.6275, 9.9)` N |

Run the analysis separately for each trajectory's pair. With the documented X8 setup, `STEP` is 0.005 s. For example, to score the waypoint phase, keep `SCORE_START` at 0.005 s and end one sample before the last waypoint, where hover begins. Choose and record the window appropriate to the maneuver you are testing. [Tuning mission][x8-tuning-mission] · [Tuning trajectory][bean] · [Rollercoaster trajectory][rollercoaster] · [Polynomial trajectory phase logic][poly-phase].

| X8 trajectory | `MISSION_END` (s) | Last waypoint (s) | Example `SCORE_END` (s) |
|---|---:|---:|---:|
| Bean, used for tuning | 41.8 | 28.8 | 28.795 |
| Rollercoaster, used for validation | 28.16 | 20.16 | 20.155 |

Report the baseline and candidate user-path metrics for both trajectories. The current GA also scores plant-minus-user position and velocity errors, together with normalized motor-command effort. To reproduce a GA fitness value, use its saved scoring settings and eligible samples; the shorter waypoint-only window above is a separate validation comparison. Report the internal-MRAC-reference errors and motor saturation as additional diagnostics. [What the tuner scores](Controller-Parameters-and-Gain-Tuning#understand-what-the-tuner-scores) · [Current metric calculation][ga-metrics-current].

NSGA-II retains several tracking/effort tradeoffs. A lower weighted score can hide degradation in one objective, so compare the raw position, velocity, and effort metrics before selecting gains. Record the initial hand-tuned or similar-vehicle gains, search bounds, population size, generation count, and random seed. Check each selected flight against the intended duration reported as `TRAJECTORY TMAX [s]`, its process exit, and its crash status. The baseline's acceptance by the tuner does not imply that it completed the mission. [GA objectives and penalties](Python-Gain-Tuning-Reference#3-what-the-ga-minimizes) · [Candidate validation](Controller-Parameters-and-Gain-Tuning#validate-a-selected-candidate-then-apply-it).

## Preserve a run that someone else can repeat

Save a copy of the run directory and keep the input files and analysis alongside it. A YAML snapshot records the chosen asset path. Include the actual asset bytes so a later edit at that path cannot change the experiment. [Run configuration copies][single-run] · [Local gain snapshot][controller-files] · [Trajectory selection][default].

| Keep | Record |
|---|---|
| **Simulator and build** | Repository commit, local changes, dependency revisions, and the toolchain or build settings needed to reproduce the executable |
| **Effective configuration** | The actual simulation, physics, and visualization YAML used by each run. Add wrapper or GA settings for those modes. |
| **Gains and reference asset** | Each controller's exact gains JSON and the actual trajectory JSON or CSV. Keep paths or checksums with the copies. |
| **Initial condition and disturbances** | Origin and frame selections, initial conditions, scene or payload changes, and motor disturbance settings. For a random origin, preserve the sampled position printed in the console and use a custom origin to repeat that placement. |
| **Run evidence** | Run directory, raw logs, console output, exit status, final simulated time, and any additional completion checks |
| **Analysis** | Script or notebook, scoring window, error definition, metrics, units, and plots |

A current wrapper batch shares `wrapper/batch_NNN/config/` across its flights. Archive that directory and the console files with the batch results. Older date-based runs may instead share `wrapper/config/` across batches. For a GA study, retain the resolved session settings, original hot-start gains, candidate log copies, reports, source and Python dependency versions, and referenced flights used to select the result. [Wrapper configuration copies][wrapper-config] · [Wrapper console paths][wrapper-console] · [GA session configuration][ga-session] · [GA candidate gains check][ga-candidate].

For SIL/HIL, preserve the external flight stack's revision, controller parameters, logs, and the simulator's network logs. The simulator still constructs its selected local controller during setup, so its local gain copy documents that instance. The external controller provides the commands during the run. Check the console for the external finish acknowledgement and use step counts and final simulated time to assess coverage. [SIL and HIL Simulations](SIL-and-HIL-Simulations) · [Local construction][local-construction] · [External dispatch][bridge-step] · [Finish handling][finish].

*The controller comparison and analysis script retain source revision [`1d7f4ce50a54`][revision]. The GA scoring interpretation, baseline-duration checks, and wrapper batch paths were updated against `1bd727982e0c`, matching the [GA gain-tuning reference](Python-Gain-Tuning-Reference). This page describes a procedure; it does not report newly executed flights.*

## Technical details

[Simulation logs reference](Simulation-Logs-Reference) · [GA gain-tuning reference](Python-Gain-Tuning-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[single-run]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[controller-files]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[physics-switch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-bridge/sim-bridge.hpp#L99-L116
[wrapper-console]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L211-L224
[bridge-step]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L924-L1021
[physics-write]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1352-L1371
[log-reader]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/log_reader.py
[run-loop]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1497-L1557
[logger-config]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[gui-exit]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L265-L292
[default]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default/sim-config.yaml
[default-physics]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default/phy-config.yaml#L49-L68
[bean]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/bean_trajectory_modified0p8.json
[rollercoaster]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/rollercoaster_trajectory1p2.json
[poly-timing]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L298-L319
[poly-phase]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L344-L379
[poly-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.hpp#L110-L121
[nmpc-preview]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L243-L282
[nmpc-gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/quadm/NMPC/gains_NMPC.json#L1-L9
[mrac-error]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L296-L310
[nmpc-error]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L194-L206
[mrac-state]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L698-L743
[nmpc-state]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L570-L600
[quadm-params]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/controllers/quadm-parameter-file.hpp#L78-L87
[mrac-motor]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L795-L802
[mrac-row]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/mrac-geometric/mrac-geometric-quadm.cpp#L932-L944
[nmpc-motor]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L621-L632
[nmpc-row]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L705-L716
[x8-log-state]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp#L710-L735
[x8-log-motors]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers/mrac-geometric/mrac-geometric-x8.cpp#L803-L818
[x8-bounds]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-x8/controllers/x8-parameter-file.hpp#L88-L91
[x8-tuning-mission]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/GA_template/sim-config.yaml
[actuator]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1643-L1662
[wrapper-config]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[ga-session]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[ga-candidate]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/sim_runner.py
[local-construction]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L339-L357
[finish]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1561-L1573
[revision]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56

[ga-metrics-current]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/metrics.py
