# Configuring Missions and Running Batches

A **mission** saves a named set of configuration files. A **batch** starts the simulator several times using the active settings. In this tutorial, you will run two QUADM/NMPC missions twice each, with a 0.10 m northward shift in the starting position between cases. Each flight stops at 5.0 s to study the initial response. The [worked controller comparison](Reading-and-Preserving-Simulation-Results#worked-comparison-of-geometric-mrac-and-nmpc) uses full 41.8 s QUADM flights and a separate scoring window.

You need a built simulator and PyYAML in the Python environment that runs the wrapper. Start the GUI from the repository root with `python3 scripts/gui.py`. The YAML equivalents below also work from a terminal. [How to Use the Simulator](How-to-Use-the-Simulator) · [Wrapper entry point][wrapper-start].

## What a mission saves

The YAML files directly under `config/` are the **active configuration**. The simulator, wrapper, and tuning tool read the active files at runtime. A saved mission lives at `config/<mission-name>/`. Loading a mission copies its files into the active configuration. [Configuration directory][config] · [Mission loading][load].

| GUI location | Active file | What it controls |
|---|---|---|
| **Settings → Simulator** | `config/sim-config.yaml` | Mode, vehicle, controller, trajectory, origin, aerodynamics, motor disturbance, and logging |
| **Settings → Physics** | `config/phy-config.yaml` | Gravity, solver settings, physics step, collision detection, and real-time pacing |
| **Settings → Visualization** | `config/vis-config.yaml` | Renderer, camera, and overlays |
| **Settings → Wrapper** | `config/wrapper-config.yaml` | Total runs and concurrent runs for the ordinary wrapper |
| **Genetic Algorithm → Settings** | `config/ga-config.yaml` | Gain tuning and candidate evaluation settings |

**Save Mission** writes the current YAML settings to `config/` and copies them into the named mission folder. It also saves a description in `mission.txt`. The four Settings YAML files are part of every mission. The GA file is included when present. Loading an older mission without that file keeps the active GA settings. **Load Mission** offers to save the current configuration before replacing it. [Mission file list][mission-files] · [Save Mission][save] · [Load Mission dialog][load-dialog].

Controller gains and trajectory data are separate assets. The mission selects a controller and a trajectory filename. Preserve the actual gains JSON and trajectory JSON or CSV alongside the mission when you need to reproduce a run. [NMPC gains loading][nmpc-load] · [Trajectory selection][trajectory-select] · [Run archive checklist](Reading-and-Preserving-Simulation-Results#preserve-a-run-that-someone-else-can-repeat).

## Set up both batches in the GUI

### 1. Prepare the common configuration

1. Go to **Settings → Load Mission** and select **Default**. It provides the medium quadcopter (`quadm`), NMPC (`nmpc`), the flat environment, and the `bean_trajectory_modified0p8` polynomial trajectory in model-in-the-loop (MIL) mode. The physics step is **5 ms**. [Default simulator settings][default-sim] · [Default physics settings][default-phy].
2. On the **Simulator** settings tab, turn on **Enable Wrapper** and **Log Physics**. Turn off **Terminal** to keep the child console files focused on setup and completion. Turn on **Sim Debug Stop** and set **Sim Stop Time** to **5.0 s**. The two batches will cover the early part of the same trajectory.
3. On the **Visualization** tab, turn off **Enable Vis** for headless runs. On the **Wrapper** tab, set **Total Runs** to **2** and **Concurrent Runs** to **1**. [Simulator settings][sim-settings] · [Visualization setting][vis] · [Wrapper settings][wrapper-yaml].

Use the same installed simulator, controller gains, trajectory, physics settings, and stop time for both batches. The Default mission uses the ordinary motor interface and leaves motor disturbances off. [Default simulator settings][default-sim].

### 2. Save two starting positions

In **Settings → Simulator**, find **UAV Origin**. Turn on **Set Origin To Custom** and clear **Set Origin To Zero** and **Set Origin To Random**. Enter the three coordinates in **Custom Origin**. Create both missions with **Save Mission**, using a new name and a description for each case.

| Mission name | Custom origin $(x,y,z)$ in NED metres | Purpose |
|---|---|---|
| `QUADM_Batch_Origin` | $(0.00,\,0.00,\,0.00)$ | Start at the NED origin |
| `QUADM_Batch_North010` | $(0.10,\,0.00,\,0.00)$ | Start 0.10 m north at the same height |

Save the first mission with `x = 0.00`. Change only `x` to `0.10` and save the second under its own name. Both use the same custom-origin mode. The setting places the chassis center of mass at the requested coordinates. The recorded chassis position is at the auxiliary reference point, and the first physics sample follows a physics step. Expect the early logged positions to differ by approximately 0.10 m in the north component. The trajectory stays in the same NED frame in both runs. [Origin logic][origin] · [State extraction][state] · [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing).

### 3. Run and record each batch

1. Load `QUADM_Batch_Origin`. On the main **Simulator** page, choose **Run Wrapper**. The wrapper should announce **2 total** and **1 concurrent**. With a concurrency of one, it waits for a child to finish before launching the next one.
2. After the batch ends, record the summary and archive the mission settings, console logs, and two flight folders. The steps below show how to match the records.
3. Load `QUADM_Batch_North010` and repeat. Keep its results with its own mission snapshot.

The main **Simulator → Run** button launches a single simulator process. With wrapper mode enabled, that single process still uses the wrapper log layout. **Run Wrapper** applies the configured run count and concurrency. Keep the active settings, gains, and trajectory fixed while a batch is running, because later children read those files when they start. [GUI launch commands][launch] · [Wrapper scheduler][wrapper-scheduler] · [Log directory selection][log-route].

## YAML and terminal equivalents

Use the complete **Default** mission files as the starting point when working without the GUI. Apply the changes below to the active files of each case. The simulator settings and visualization snippets show selected keys. Retain the other keys in those files, including the `origin.geofence` and trajectory sections. [Default mission][default] · [Configuration reader][config-read].

In `config/sim-config.yaml`, set these values for the first case. For the second case update `origin.custom_origin.x` to `0.10`.

```yaml
mode:
  enable_wrapper: true
debug:
  terminal: false
  log_physics: true
  sim_debug_stop: true
  sim_stop_time: 5.0
origin:
  set_origin_to_zero: false
  set_origin_to_custom: true
  custom_origin:
    x: 0.0
    y: 0.0
    z: 0.0
  set_origin_to_random: false
```

In `config/vis-config.yaml`, set `main.enable_vis` to `false`. In `config/wrapper-config.yaml`, set the run count and concurrency.

```yaml
wrapper:
  total_runs: 2
  concurrent_runs: 1
```

Use positive integers. `total_runs` counts the launches requested for this invocation. `concurrent_runs` caps the number of live simulator processes. The wrapper staggers launches and fills slots as children exit. For example, four total with concurrency two still requests four flights, with at most two executing at once. A child process that exits with an error counts toward the requested launches, and the wrapper continues with the remaining runs. [Batch settings parser][wrapper-settings] · [Launch and completion loop][wrapper-scheduler].

With the desired mission copied into the active files, run this from the repository root. The wrapper starts each child in `build/`, which is where the executable resolves its relative paths. [Wrapper paths][wrapper-paths] · [Child launch][wrapper-child].

```bash
python3 scripts/wrapper.py
```

## Match console output to flight folders

The wrapper's console index is the launch order **within that invocation**. The simulator's flight directory uses a separate run number that can continue from earlier batches. The child console is the link between the two. [Console files][wrapper-child] · [Flight directory allocation][flight-path].

| Record | Where to find it for QUADM |
|---|---|
| Batch summary and each child's exit status | Main GUI console or the terminal that launched the wrapper |
| First and second child consoles | `sim-log/quadm/wrapper/console/run_001.log` and `run_002.log` |
| Per-flight data | `sim-log/quadm/wrapper/YYYY_MM_DD/run_N/` as identified by the **CREATED LOG DIRECTORY** line in that child's console |
| Gains used by the local NMPC controller | `NMPC/params/gains_NMPC.json` in that flight folder |
| State and controller samples | `physics.log` and `NMPC/controller_log.log` in that flight folder |

If the console path begins with `../sim-log/`, interpret it from `build/`. From the repository root that same path starts with `sim-log/`. Copy the child consoles before starting the next batch, since the wrapper opens the same numbered files for each invocation. For the full wrapper summary, record the parent console separately. [Child paths and console output][wrapper-child] · [Run directory message][flight-path] · [Copied controller gains][gain-copy].

For each batch, check that the wrapper launched two children and reported their exit statuses. A disabled wrapper flag returns after a warning, so check for the startup and completion summaries even when the command exits with code 0. Then verify that each 5 ms log starts at about `0.005 s`, has the expected sample spacing, and reaches the **5.0 s** stop threshold within one physics step. Compare early `chassis_x` values between cases and use the same time interval for any tracking metric. [Wrapper entry and status][wrapper-start] · [Exit handling][wrapper-scheduler] · [Simulation stopping check][run-stop] · [Run coverage checks](Reading-and-Preserving-Simulation-Results#check-that-the-run-covers-the-intended-interval).

## Design a comparison

Start from a bundled mission for your airframe when one is available. Choose a supported platform and controller pair. Check the controller's expected frame setting, the platform's aerodynamic and actuation settings, and the reference channels supplied by the trajectory module. Set the intended stop condition and verify the simulation step before running a baseline. [Supported Platforms and Controllers](Supported-Platforms-and-Controllers) · [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) · [Trajectory Modules](Trajectory-Modules).

| Question | What to change | What to hold fixed or record |
|---|---|---|
| How does one setup respond to a change in conditions? | Vary one input, such as the starting position or a supported motor disturbance. | Keep the airframe, controller, gains, reference, physics step, and scoring window fixed. |
| How do two controllers track on the same airframe? | Select each controller and its own verified gains. | Match the initial conditions, plant and environment settings, trajectory, physics step, and scoring window. Record the gains used for each flight. |
| How do two platform setups perform on the same task? | Select a compatible controller and gains for each airframe. | Choose a task feasible for both and score the same phase using the same physical quantities. Record initial conditions, physics step, payload, aerodynamics, and rotor limits. Interpret the result for each complete setup. |

For repeated runs, save a mission and start a batch for each case. For randomized placement, enable **Set Origin To Random** alone and use ordered bounds in NED metres. For an initial altitude between 1.1 and 2.5 m above the origin, use `z_min: -2.5` and `z_max: -1.1`. Save the sampled NED position from each child console, then replay those positions as custom origins so each case in a paired comparison starts from the same placements. [Origin placement and sampling][origin] · [Adapt the comparison to another setup](Reading-and-Preserving-Simulation-Results#adapt-the-comparison-to-another-setup).

For automated gain tuning, start from `GA_template`. The tuner requires the zero-origin setting, with custom and random origins cleared and the debug stop disabled. [Prepare a baseline on the tuning mission](Controller-Parameters-and-Gain-Tuning#prepare-a-baseline-on-the-tuning-mission).

## Keep a batch reproducible

Keep one archive per batch. Add the wrapper summary and child consoles to the run archive so each launch can be matched to its flight folder. Save a per-batch copy of the effective YAML because the wrapper's `config/` directory is shared under the platform and retains existing copies. In the worked example, compare the archived settings and assets to check that only the starting position changed. Use each flight's gain copy to confirm what the controller loaded. [Shared wrapper configuration][wrapper-config] · [Gains archive][gain-copy] · [Run archive checklist](Reading-and-Preserving-Simulation-Results#preserve-a-run-that-someone-else-can-repeat).

*Source revision [`1d7f4ce50a54`][revision]. The workflow uses the checked-in Default settings with the changes listed above.*

## Technical details

[Configuration reference](Configuration-Reference) · [Scripts and graphical interface reference](Scripts-Reference) · [Assets reference](Assets-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[wrapper-start]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L246-L265
[load]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L363-L385
[mission-files]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L86-L110
[save]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L688-L754
[load-dialog]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L297-L323
[nmpc-load]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L106-L119
[trajectory-select]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectories/sim-traj-selection.hpp
[default-sim]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default/sim-config.yaml
[default-phy]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default/phy-config.yaml#L48-L68
[sim-settings]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml#L45-L87
[vis]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/vis-config.yaml#L35-L48
[wrapper-yaml]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/wrapper-config.yaml#L41-L52
[origin]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L207-L278
[state]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1398-L1454
[launch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L265-L297
[wrapper-scheduler]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L275-L327
[log-route]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L59-L82
[config-read]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L101-L161
[wrapper-settings]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L165-L180
[wrapper-paths]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L83-L97
[wrapper-child]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L205-L224
[flight-path]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L325-L363
[gain-copy]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L498-L530
[run-stop]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1530-L1557
[wrapper-config]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L365-L408
[config]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config
[default]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default
[revision]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56
