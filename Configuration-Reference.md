# Configuration reference

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Start with the related workflow](Configuring-Missions-and-Running-Batches)

The five YAML files directly under `config/` are the active settings. Start with `sim-config.yaml` to choose the aircraft, controller, and reference trajectory. The five subfolders are saved missions. Loading one in the graphical control panel copies its settings into the active files. [Configuration directory][cfg] · [Mission loader][missionload]

**Source version.** The general configuration and mission inventory retains commit `1d7f4ce50a54`. The GA settings, scoring contract, baseline checks, and wrapper batch paths below were updated against `1bd727982e0c`, matching the [GA gain-tuning reference](Python-Gain-Tuning-Reference). Source links distinguish these revisions. [Original source tree][repo]

The examples on this page trace the checked-in settings and source at the stated revision. Confirm a successful build and the expected completed run on your setup; the example descriptions do not report an end-to-end flight validation.

## 1. Running an existing mission

### Which file should I open?

| Active file | What you can change | Who reads it |
|---|---|---|
| [sim-config.yaml][sim] | Model-in-the-loop (MIL) or external flight-stack operation, aircraft, controller, scene, trajectory, starting position, aerodynamic models, motor disturbance, and diagnostic output | The C++ bridge reads the run settings. The logger, batch launcher, and gain tuner also read the selections they need. |
| [phy-config.yaml][phy] | Gravity, physics time step, wall-clock pacing, solver, and collision settings | The C++ physics system and simulation loop |
| [vis-config.yaml][vis] | Graphics on/off, rendering backend, frame rate, camera, overlays, and window | The C++ visualization system and rendering loop |
| [wrapper-config.yaml][wrapperyaml] | Number of ordinary batch runs and maximum simultaneous runs | The Python wrapper launched by **Run Wrapper** |
| [ga-config.yaml][gayaml] | Which gains to tune, search ranges, optimizer, objectives, failure penalties, and number of simultaneous candidate evaluations | The Python genetic algorithm (GA) package and its GUI page |

### Run the default medium quadrotor

1. From the repository root, start the control panel with `python3 scripts/gui.py`. In **Settings → Load Mission**, select **Default**. Its five YAML files are byte-for-byte identical to the checked-in active files at this revision.
2. In **Settings → Simulator**, the selected platform is `quadm`, its controller is `nmpc` (nonlinear model predictive control), and `poly.filename` is `bean_trajectory_modified0p8`. This is a MIL run in the flat environment. **Physics** sets a 5 ms time step. **Visualization** enables Irrlicht with a 60 frames/s target.
3. After building the simulator, choose **Simulator → Run**. For a direct launch from the repository root, use `(cd build && ./acsl_sim)`. The binary resolves `../config/` and `../chrono-assets/` relative to its working directory.
4. Look under `sim-log/quadm/YYYY_MM_DD/flight_run_HH_MM_SS/`. The `config/` subfolder records the simulation, physics, and visualization YAML. The baseline also writes `physics.log`. The `NMPC/` subfolder holds the controller log and gains record.

The default run has a **nominal duration of 41.8 s of simulated time**. The last waypoint occurs at 28.8 s, followed by 7 s of hover, 4 s of landing, and a 2 s post-landing buffer. The `debug.sim_stop_time` value of 15 s takes effect only when `debug.sim_debug_stop` is enabled. The selected NMPC gains file also sets a 30 ms prediction-model step, distinct from the 5 ms physics and MIL controller-update interval. [Default trajectory][bean] · [Polynomial timing][polytiming] · [Landing constants][polyconstants] · [Loop termination][runloop] · [NMPC gains][nmpcgains] · [NMPC update][nmpcsrc]

**Try a five-second run.** Load **Default**, set `debug.sim_debug_stop` to `true` and `debug.sim_stop_time` to `5.0`, then choose **Save sim-config.yaml** and **Run**. To keep that experiment available, use **Save Mission** and give it a new name. To return to the full trajectory, load **Default** again. YAML edits take effect on the next launch. [Settings editor][settings] · [Simulator launch][launch]

### What each saved mission selects

All five select the flat environment and a minimum-jerk polynomial JSON trajectory. The filename column gives the stem under `chrono-assets/trajectories/minjerkpoly/`. The table lists the saved values, so it can also be used to compare two missions before loading either one.

| Mission | Mode and selected controller | Trajectory filename | Physics step | Other settings that distinguish the run |
|---|---|---|---:|---|
| [Default][default] | MIL · `quadm / nmpc` | `bean_trajectory_modified0p8` | 5 ms | Chassis center of mass moved to the NED origin. Chassis drag and wing aerodynamics off. Terminal, physics log, and Irrlicht on. |
| [GA_template][gatemplate] | MIL, wrapper enabled · `x8 / mrac_geometric` | `bean_trajectory_modified0p8` | 5 ms | Zero origin, terminal printing off, graphics off. Satisfies the tuner's 12 required simulation/visualization flags. Choose gains before starting a search. |
| [SIL_HIL Default][sil] | External flight stack · `quadm / mrac_geometric` | `bean_trajectory0p2` | 1 ms | ROS 2 domain 49. Imported chassis position, chassis drag and wing-aerodynamics flags on, terminal and physics log off, network log on. Chase distance 0.05 m. |
| [Tailsitter_Hybrid][tails] | MIL · `tailsitter / mrac_hybrid`, [Formulation 1](Hybrid-MRAC-Formulation-1) | `faster_bank_traj0p8` | 1 ms | Imported chassis position, chassis drag and wing aerodynamics on, 120 frames/s target, 0.05 m chase distance. The biplane-frame control-data flag is off. |
| [x8_MRAC_Geometric][x8] | MIL · `x8 / mrac_geometric` | `rollercoaster_trajectory1p2` | 5 ms | Zero origin, graphics and terminal on. The X8 platform constructor attaches its payload. The active reference is the `1p2` file selected in YAML. |

**Reproducing a mission.** Use lockstep **protocol 3** with matching service definitions on the simulator and flight stack; see [Libraries and lockstep interfaces](Libraries-and-Lockstep-Reference). A saved mission contains configuration files and `mission.txt`. Preserve the selected gains and trajectory separately, because later edits to those assets affect a rerun. The default controller reads `chrono-assets/parameters/quadm/NMPC/gains_NMPC.json`. [SIL/HIL mission note][silnote] · [Handshake definition][handshake] · [X8 mission note][x8note] · [X8 payload setup][x8ctor] · [Mission save][missionsave] · [NMPC parameter loading][nmpcread]

## 2. Editing and extending the configuration

### Simulation settings and selection rules

| Section of `sim-config.yaml` | Meaning and constraints |
|---|---|
| `mode` | `enable_flightstack_loop: false` runs the local MIL controller. Setting it to `true` starts the ROS 2 lockstep path used for both software-in-the-loop (SIL) and hardware-in-the-loop (HIL). `ros_domain_id` selects the link's domain. `enable_biplane_frame_data` switches the attitude and angular-velocity data supplied to control to the biplane frame. `enable_wrapper` selects batch-style logging and enables the Python wrapper to launch a batch. |
| `platform`, `controller`, `environment` | Select one registered platform, one registered controller across the entire controller tree, and one environment. The controller must belong to the selected platform. Changing platform in the GUI clears the previous controller selection. The supplied environment is `flat`. |
| `origin` | `set_origin_to_zero` moves the chassis **center of mass** to NED (north, east, down) coordinates (0, 0, 0). `set_origin_to_custom` uses `custom_origin.{x,y,z}` in metres. `set_origin_to_random` samples each axis between its `geofence` limits. The bridge translates the UAV body list by the resulting position offset. Reported chassis position uses the auxiliary reference point, so it need not become exactly zero. Additional bodies outside that list, including the X8’s loose payload spheres, require a separate placement check. See [physical points and frames](Coordinate-Frames-Units-and-Timing#position-and-velocity-refer-to-physical-points). All three flags false preserves the imported placement. Multiple true flags cause an error. |
| `aerodynamics` | `chassis_drag` and `wing_aero` independently activate model computations. Chassis drag needs the platform's drag coefficient, air density, and surface area. Wing forces use the surfaces configured for that aircraft. `aero_terminal` adds wing details when wing aerodynamics and terminal state printing are both on. |
| `motor_disturbances` | During per-motor MIL control, `reduce_efficiency` scales the command of the one-based `affected_motor` from `time_of_disturbance` onward. `total_efficiency: 0.8` retains 80% of that motor's command. The active file specifies motor 1 at 40 s and leaves the disturbance off. The rigid-body control path bypasses per-motor scaling. |
| `debug` | `terminal` prints chassis states. `log_physics` records chassis and propeller states, while `log_network` enables lockstep timing logs during SIL/HIL. `sim_debug_stop` activates the time limit in `sim_stop_time` (seconds). `developer_mode` advances the model with control disabled and can continue indefinitely without a debug stop. `developer_mode_steps` pauses for keyboard input at each step. `treat_as_rigid_body` applies the controller’s collective thrust and moments at the center of mass. At this revision only QUADM `nmpc`, QUADM `nmpc_hybrid`, and QRBP `mrac_long_lat` write that command vector; wiring alone does not establish validated controller support. See [direct thrust and moments](Structure-of-the-UAV-Control-Systems#direct-thrust-and-moments). |
| `interp`, `poly` | Enable exactly one. `interp` reads `chrono-assets/trajectories/interpolation/<filename>.csv`. `poly` reads `chrono-assets/trajectories/minjerkpoly/<filename>.json`. Enter the filename stem and the lowercase extension in separate fields. Keep both sections present, since the reader accesses both. |

**Random starting positions.** Every supplied preset leaves random placement off. All six configuration sets carry `z_min: -1.1` and `z_max: -2.5`. The sampler takes its lower and upper bounds in that order, and the visualization computes the box size as maximum minus minimum. To sample the intended altitude range of 1.1–2.5 m above the NED origin, set **`z_min: -2.5`, `z_max: -1.1`** before enabling random placement. The geofence defines the starting-position sample and draws a box. It imposes no in-flight trajectory constraint. [Origin settings][originyaml] · [Sampling and box construction][origin]

**SIL/HIL startup.** The simulator holds the clock at zero while waiting for the external flight stack. Configure matching ROS 2 domains and a lockstep flight-stack build. The simulator still selects and constructs the configured controller during startup. Its handshake sends the platform, controller, protocol version, and step size, then it uploads the sampled reference. During the run the external stack supplies motor commands. The bridge rejects `treat_as_rigid_body: true` and `motor_disturbances.reduce_efficiency: true` on this path. For a lockstep motor-failure test, its diagnostic points to the flight stack's `MotorFailureParams` in `flight_main_params.json`. [Startup and trajectory upload][lockstart] · [Handshake fields][handshake] · [Control dispatch][control]

#### Registered MIL platform–controller pairs

| `platform` key | Valid keys under `controller.<platform>` |
|---|---|
| `qrbp` | `pid_omega`, `mrac_omega`, `mrac_observer`, `mrac_long_lat`, `pid_quaternion`, `pid_geometric`, `mrac_geometric` |
| `tailsitter` | `mrac_geometric`, `mrac_hybrid` |
| `quadm` | `mrac_omega`, `mrac_geometric`, `mrac_geometric_na_ebci`, `nmpc`, `nmpc_hybrid` |
| `x8` | `mrac_omega`, `mrac_geometric` |

The YAML also contains `controller.x8copter` with `pid`, `mrac`, and `tlmrac`. The C++ platform and controller registries omit that group. To run the supplied X8, select `platform.x8` and one of the two registered `controller.x8` entries above. [Platform registry][platforms] · [Controller registry][controllers] · [Controller validation][controllercheck]

### Physics and visualization

| Keys | Checked-in values | Effect |
|---|---|---|
| `physics.gravity` | `true` | Applies (0, 0, 9.80665) m/s² in NED, converted to the Chrono frame. `false` gives zero gravity. |
| `solver.PSOR`, `MaxIterations`, `EnableWarmStart` | `true`, `150`, `true` | Select the projected successive over-relaxation solver, cap its iterations per physics step, and reuse the prior solution as a starting guess. PSOR is the sole solver wired into this configuration. |
| `solver.StepSize`, `ThrottleRealTime` | `5e-3` s, `false` | Chrono advances one fixed step per tick. The MIL controller receives the same step. Throttling adds soft wall-clock pacing. |
| `collision.BULLET`, `MULTICORE` | `true`, `false` | Select exactly one collision backend. Setup rejects both true and both false. |
| `collision.DefaultSuggestedEnvelope`, `DefaultSuggestedMargin`, `ContactBreakingThreshold` | 0.003, 0.003, 0.002 m | The first two go to Chrono's collision-model defaults. The third is passed to the Bullet contact-breaking setter. |
| `main.enable_vis`, `enable_irrlicht`, `enable_vulkan`, `target_frame_rate` | `true`, `true`, `false`, 60 frames/s | Set `enable_vis: false` for a headless run. With graphics on, selecting both backends or neither produces a warning and selects Irrlicht. Rendering is scheduled against simulated time. |
| `camera.enable_static_cam`, `mv_cam_chase_ht`, `mv_cam_chase_dt` | `false`, 1.0 m, 1.0 m | The default camera follows the chassis. The last two keys set chase height and distance. |
| `render.*` | NED axes, body axes, and trajectory on | Other switches draw propeller, center-of-gravity, biplane, chassis-drag, and wing-aerodynamic frames, shadows, or collision shapes. Collision-shape drawing is wired into the Irrlicht path in this revision. |
| `window.width`, `height`, `title` | 1000 × 1000 px, `ACSL PHYSICS SIMULATOR` | Set the graphics window dimensions and title. |

For example, the 1 ms step in the tailsitter mission requests 1,000 physics steps per simulated second, while its 120 frames/s target controls when the renderer may draw. Changing the latter leaves the numerical integration interval at 1 ms. [Physics setup][physrc] · [Graphics setup][vissrc] · [Rendering cadence][renderloop] · [Physics and control step][control]

### Ordinary batches and gain tuning

**Repeating a mission.** Set `mode.enable_wrapper: true` in the active simulation file. Set `wrapper.total_runs` and `wrapper.concurrent_runs` in `wrapper-config.yaml`, then choose **Run Wrapper** or run `python3 scripts/wrapper.py` from the root. The defaults request 100 simulations with up to three running together. The wrapper staggers launches by at least one second and fills available slots until it has launched every requested run. A direct invocation of `acsl_sim` still starts one simulation. It uses the wrapper log layout whenever the flag is enabled. [Wrapper launcher][wrapperpy] · [Logger selection][logger]

**Tuning gains with a genetic algorithm.** Load **GA_template**, open **Genetic Algorithm → Gains**, and select at least one gain and search mode before **Start**. The template's `tune: []` is empty. For example, selecting `diagonal` for the X8 geometric MRAC entry `TRANSLATIONAL.KP_translational` tunes its three nonzero diagonal elements. Use hand-tuned gains or gains adapted from a similar vehicle as the active baseline; that baseline seeds the population and sets the bounds for this gradient-free search over a nonconvex problem. Use `full` mode to vary Cholesky factors of symmetric positive-definite matrices. The GA launches its own candidates, with concurrency set independently of the ordinary wrapper's run count. [X8 gains][x8gains] · [Gain encodings][codec] · [GA runner][garunner] · [Theory and hot-start procedure](Python-Gain-Tuning-Reference)

| GA setting | Checked-in behavior |
|---|---|
| `algorithm` | `nsga2` uses NSGA-II to search three objectives with a population of 20 over 10 generations. The default seed is `null`. The alternatives `ga` (single-objective GA) and `de` (differential evolution) minimize a weighted sum. Differential evolution is a separate gradient-free evolutionary algorithm. |
| `objectives` | Scores RMS norms of plant-minus-user position and velocity errors, and RMS normalized motor commands. Each successful-run metric is normalized to the first baseline, with denominator floor `1e-9`, and capped at 100. Weights 1.0, 0.1, and 0.1 form the scalar score; NSGA-II still optimizes all three components. Scoring starts at 0 s. Saturation at ≤0.01 or ≥0.99 is recorded separately. |
| `crash` | Position-error norm above 2 m sustained for 0.5 s, nonfinite scored data, or ending more than 0.5 s before the announced `TRAJECTORY TMAX [s]` triggers a penalty. Its base is 1,000 and increases with the fraction of the intended mission missed. Nonzero simulator exits are also penalized. `baseline_min_flight_seconds: 5.0` permits tuning from a baseline that survives the minimum and crashes later. |
| `runner` | Up to three candidate simulations, a 1 s launch stagger, a 180 s startup timeout, and no total timeout by default. The tuner verifies the gains copied into each run, allows two retries on mismatch, and compares two baseline dry runs with relative tolerance 0.001. The baseline checks also require zero simulator exit codes and matching announced mission durations. |
| `columns` | Maps time plus `position`, `position_reference`, `velocity`, and `velocity_reference` triplets. The shipped references are the user trajectory; the tuner subtracts each reference from its plant counterpart. `thrust_pattern` identifies normalized motor commands numbered consecutively from 1. These inputs replace the older precomputed-error-column contract. |
| `exclude_patterns`, `default_bound_factor`, `tune` | The default exclusion is `*filter*`, case-insensitive. The default range factor is 10. Each selected JSON path names a supported mode (`value`, `scaling`, `diagonal`, `elements`, or `full`) and can override the factor. |

For CLI use, run `python3 python-modules/ga/run_ga.py --list` to inspect eligible gains and `--check` to run preflight. To start a search with a saved selection, use `python3 python-modules/ga/run_ga.py --session my-session.yaml`. The session overrides nested settings by key and replaces lists such as `tune` in full. For the X8 example, the session file needs only the following selection.

```yaml
tune:
  - path: TRANSLATIONAL.KP_translational
    mode: diagonal
```

Preflight checks the required **settings**: wrapper mode, MIL, zero origin, graphics and terminal printing off, debug stopping disabled, and the developer, step, rigid-body, and motor-disturbance switches off. It also checks the executable, gains file, and Python optimizer dependency. These checks do not demonstrate mission completion. Before tuning, independently verify the intended final time, process outcome, a nonempty scoring window, and finite baseline metrics. During tuning the active gains file temporarily holds candidates. Normal cleanup restores the baseline; after an interruption, preserve the baseline snapshot and recovery record and verify the active gains before another experiment. Apply a reviewed result from `ga_tuned/` separately. [Preflight][preflight] · [CLI][gacli] · [Session merge][merge] · [Scoring][metrics] · [Session lifecycle][gasession]

### Configuration records and maintenance

| Operation | Files written or read | Implication for reproducing a run |
|---|---|---|
| **Save Mission / Load Mission** | The four required files are `sim-config.yaml`, `phy-config.yaml`, `vis-config.yaml`, `wrapper-config.yaml`. The GUI also copies `ga-config.yaml` when present and uses `mission.txt` as the description. | All shipped presets contain all six files. An older preset without GA settings leaves the current active GA file in place. Save Mission updates the active YAML as well as the named snapshot. |
| Single run | `sim-log/<platform>/<date>/flight_run_<time>/config/` receives the three C++ runtime YAML files. The controller logger also records its gains under the controller subfolder. | Use these run-specific copies when identifying the configuration used for a past MIL result. |
| Ordinary wrapper | Each run gets `sim-log/<platform>/wrapper/batch_NNN/run_N/`. The four YAML files are copied once to that batch's `config/`. | The active batch marker records the driver process. A new driver receives a new batch folder. Retain the batch configuration and run-specific gains together. |
| GA session | `sim-log/<platform>/ga/<timestamp>/session.yaml` records the merged tuner settings. `history.csv` and `pareto.json` record evaluations and results. Candidate simulation logs use the wrapper hierarchy. | Use the GA session record for search settings and the candidate's logged gains for the controller parameters actually evaluated. |

**Adding a configuration field.** Begin with the code that consumes it. The bridge reads simulation options from the active YAML, and `simsystem` reads the physics and visualization files during construction, including visualization settings for a headless run. These readers access named keys directly. When making a new key required, add it to the active file and every distributed preset that can replace that file. For compatibility with users' existing missions, supply a reader-side default or migrate their snapshots. The Settings page derives most scalar fields from the YAML, with explicit rules for platform/controller selection, mutually exclusive choices, and trajectory dropdowns. [Bridge reader][bridgeread] · [System readers][sysread] · [GUI field rules][guifields]

**Adding a selectable implementation.** For a new aircraft or controller, register its key and constructor in the appropriate C++ factory, add its configuration entries, and include any new compiled source in the build. For a trajectory module, update its selector, path resolution, and any GUI filename chooser. For an existing controller's gain change, edit the corresponding JSON under `chrono-assets/parameters/`. [Platform factory][platforms] · [Controller factory][controllers] · [Environment factory][locales] · [Trajectory selector][trajselect] · [Build definition][cmake]

## Related reading

Return to [Technical Reference](Technical-Reference) or the [repository map](Repository-Folder-Map). Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for shared signal conventions. For control-law assumptions and their UAV interconnection, see [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) and [UAV Control System Architecture](UAV-Control-System-Architecture).

[repo]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56
[cfg]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config
[sim]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml
[phy]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/phy-config.yaml
[vis]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/vis-config.yaml
[wrapperyaml]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/wrapper-config.yaml
[gayaml]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/config/ga-config.yaml
[default]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default
[gatemplate]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/GA_template
[sil]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/SIL_HIL%20Default
[tails]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Tailsitter_Hybrid
[x8]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/x8_MRAC_Geometric
[bean]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/bean_trajectory_modified0p8.json
[polytiming]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L294-L316
[polyconstants]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.hpp#L115-L116
[runloop]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1500-L1560
[nmpcgains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/quadm/NMPC/gains_NMPC.json
[nmpcsrc]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L487-L546
[settings]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py
[launch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L265-L292
[silnote]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/SIL_HIL%20Default/mission.txt
[handshake]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages/src/acsl_lockstep_interfaces/srv/Handshake.srv
[x8note]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/x8_MRAC_Geometric/mission.txt
[x8ctor]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-x8/sim-x8.hpp#L70-L96
[missionsave]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L688-L753
[missionload]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L363-L385
[nmpcread]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L103-L111
[originyaml]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml#L104-L130
[origin]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L153-L313
[lockstart]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1417-L1495
[control]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L924-L1021
[platforms]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-platforms.hpp
[controllers]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp#L187-L313
[controllercheck]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp#L333-L355
[physrc]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-system/sim-system.cpp#L233-L305
[vissrc]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-system/sim-system.cpp#L364-L683
[renderloop]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L459-L485
[wrapperpy]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py
[logger]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/src/sim-utilities/sim-logger.cpp
[x8gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/chrono-assets/parameters/x8/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json
[codec]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_codec.py
[garunner]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/sim_runner.py
[preflight]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/preflight.py
[gacli]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/run_ga.py
[merge]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/utils.py
[metrics]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/metrics.py
[gasession]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
[bridgeread]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L85-L202
[sysread]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-system/sim-system.cpp#L67-L204
[guifields]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L86-L160
[locales]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-scene/sim-locales/sim-locales.hpp
[trajselect]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectories/sim-traj-selection.hpp
[cmake]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt
