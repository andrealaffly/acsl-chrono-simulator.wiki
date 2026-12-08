# Simulator Architecture and Execution Flow

The simulator is a C++ executable built around a Project Chrono physics system. The **bridge** selects the scene, vehicle, reference, and controller, then coordinates physics, control, and logging. This page follows the checked-in **Default** mission, which uses the medium quadcopter (`quadm`), its `nmpc` controller, a flat scene, and a polynomial trajectory in model-in-the-loop (MIL) mode. [Default configuration][default] · [Bridge implementation][bridge].

Use [Configuring Missions and Running Batches](Configuring-Missions-and-Running-Batches) to select and run a mission. Use [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems#trace-another-platform-and-controller) to follow the signal path within the controller instantiated by the bridge.

## From the launch command to the executable

In the GUI, **Simulator → Run** starts one `acsl_sim` process in `build/`. From the repository root, the corresponding terminal command is:

```bash
(cd build && ./acsl_sim)
```

The working directory matters because the executable opens paths such as `../config/` and `../chrono-assets/` relative to it. **Run Wrapper** invokes the Python batch launcher, which starts multiple instances of the same executable. The genetic algorithm (GA) gain tuner also launches separate simulator processes to evaluate candidate gain sets. The selected physics and control loop are inside `acsl_sim`. [GUI launch actions][gui-launch] · [Wrapper launch][wrapper] · [GA simulator launches][ga-launch] · [Simulator configuration path][sim-config-path].

## The offline GA tuning loop

The Python package `python-modules/ga/` owns the evolutionary search. Its chromosome represents selected controller gains, scales, or entries of Cholesky factors. Hand-tuned gains or gains adapted from a similar vehicle provide a hot start: the baseline seeds the first population and centers the search bounds. The default NSGA-II optimizer proposes candidate chromosomes, the gain codec reconstructs the controller JSON, and the runner launches `acsl_sim` for each uncached candidate.

The simulator evaluates the complete closed-loop flight. The Python log reader and metrics code then compute user-trajectory position and velocity errors and normalized motor-command effort. These objective values return to the optimizer, which uses selection, crossover, mutation, and survivor selection to construct successive populations. This gradient-free procedure addresses the nonconvex gain-tuning problem. [Optimizer][ga-optimizer] · [Gain codec][ga-codec] · [Objective calculation][ga-metrics].

```mermaid
flowchart TD
    A["GA population"] --> B["Candidate gains"]
    B --> C["Closed-loop simulation"]
    C --> D["Tracking and effort scores"]
    D --> A
```

MRAC adaptation remains inside each simulated controller execution; it updates adaptive estimates during the flight. GA evolution operates across candidate flights and selects fixed design gains for those executions. The GA owns its candidate scheduler and uses wrapper mode for batch logging. Ordinary **Run Wrapper** repeats configured simulations through a separate launcher. Normal GA cleanup restores the starting active gains, and the user applies a validated candidate separately. [Session orchestration][ga-session] · [Practical tuning workflow](Controller-Parameters-and-Gain-Tuning) · [GA theory and implementation](Python-Gain-Tuning-Reference).

The GA description above follows source revision `1bd727982e0c`; the rest of this execution walkthrough retains its individually pinned source links.

## Who owns each component?

```mermaid
flowchart TD
    MAIN["main"] --> LOGGER["Run logger"]
    MAIN --> BRIDGE["Simulation bridge"]
    BRIDGE --> SYS["Physics and visualization"]
    BRIDGE --> PLANT["Scene and UAV"]
    BRIDGE --> TRAJ["Trajectory module"]
    BRIDGE --> CTRL["Local controller"]
    CTRL -.->|"Uses reference"| TRAJ
    BRIDGE -.->|"Uses logger"| LOGGER
    CTRL -.->|"Uses logger"| LOGGER
```

Solid arrows show ownership of C++ objects. Dashed arrows show use through references. `main()` creates the logger before it constructs the bridge, so the logger remains available throughout the bridge's lifetime. The bridge owns the physics and visualization object, the selected scene and UAV, the trajectory, and the local controller. The controller receives references to the trajectory and logger. In SIL/HIL the bridge also owns a lockstep client. [Program entry point][entry] · [Bridge members][bridge-members] · [Controller base interface][control-base].

| Component | Responsibility | Source entry point |
|---|---|---|
| `simlog` | Creates the run directory and sets up the log streams used by the bridge and controllers | [Logger constructor][logger-init] · [Logger implementation][logger] |
| `simbridge` | Reads simulator selections, constructs components, runs the time loop, routes control, and records physical state | [Bridge header and constructor][bridge-init] · [Bridge implementation][bridge] |
| `simsystem` | Reads physics and visualization settings and owns the Chrono system and renderers | [System header][system-header] · [System implementation][system-source] |
| Scene and UAV | Construct the bodies, shapes, joints, actuators, and model-specific data placed in the Chrono system | [Flat scene][flat-source] · [QUADM platform][quadm-header] · [Shared UAV implementation][uav-source] |
| `trajectorybase` | Defines the reference interface, including time queries, desired states, end time, and a visual shape | [Trajectory interface][trajectory-base] · [Module selection][trajectory-select] |
| `controller_base` | Defines the local controller's lifecycle, state input, numerical step, and actuation outputs | [Controller interface][control-base] · [Controller selection][controller-factory] |
| `simlockstep` | Implements the ROS 2 client that exchanges reference data, state, and motor commands with the external flight stack | [Lockstep client][lockstep] · [Service definitions][services] |

## What happens before the first step?

| Order | Startup stage | Where to follow it |
|---:|---|---|
| 1 | `main()` sets the Chrono data path supplied by the build. The logger reads the active mode and initializes the single-run or wrapper directory before the bridge is created. | [Entry point][entry] · [Log directory selection][log-route] |
| 2 | The bridge's `simsystem` member loads the active physics and visualization YAML. The bridge constructor configures the Chrono physics system. | [System constructor][system-config] · [Bridge constructor][bridge-init] · [Physics setup][physics-setup] |
| 3 | `ConfigureSimulatorFromConfig()` reads `sim-config.yaml`, creates the selected scene and UAV in the same Chrono system, and applies the configured initial placement. | [Simulator settings reader][read-sim] · [Scene and UAV creation][create-plant] · [Origin placement][place] |
| 4 | The bridge selects a trajectory module, resolves the asset path, and initializes the reference. If trajectory drawing is enabled, it attaches the visual shape to the vehicle's NED frame body. | [Trajectory initialization][init-trajectory] · [Module selection][trajectory-select] |
| 5 | The bridge validates the platform and controller selection, then passes the initialized trajectory to the controller factory. The selected controller initializes its own parameters, state, and diagnostics. | [Controller creation][init-controller] · [Controller factory][controller-factory] |
| 6 | The bridge configures visualization and opens the physics log if enabled. When `main()` calls `EverRun()`, the bridge asks Chrono to assemble the model at time zero. | [Bridge constructor][bridge-init] · [Assembly][assemble] |

On **Default** these stages select the `flat` scene, `quadm`, and the `poly` asset `bean_trajectory_modified0p8.json`. The `nmpc` constructor calls `init()`, which reads `gains_NMPC.json`, initializes the controller data, and sets up the controller log. On **Tailsitter_Hybrid** the same startup stages select `tailsitter`, `faster_bank_traj0p8.json`, and `mrac_hybrid`. To follow another pair, start with the active YAML, then use the registries to find the selected builders and controller. [Default settings][default] · [NMPC construction][nmpc-ctor] · [NMPC initialization][nmpc-init] · [Tailsitter_Hybrid settings][tailsitter-mission] · [Platform registry][platform-registry] · [Controller registry][controller-registry].

The run directory is allocated early in startup. To verify the launch progressed through assembly and control, check the console and the first recorded samples. [Logger constructor][logger-init] · [Check that the run covers the intended interval](Reading-and-Preserving-Simulation-Results#check-that-the-run-covers-the-intended-interval).

## How a simulation step runs

`EverRun()` checks the stop condition, gives the renderer a chance to draw, and calls `UpdatePhysicsSystem()`. Follow that function to see which commands affect each physics interval. [Main loop][loop] · [Physics step and control routing][step].

```mermaid
flowchart TD
    CHECK["Check stop time"] -->|"Continue"| RENDER["Draw if due"]
    RENDER --> PHYS["Advance Chrono and extract state"]
    PHYS --> DECIDE{"Control mode"}
    DECIDE -->|"MIL"| LOCAL["Run local controller"]
    DECIDE -->|"SIL or HIL"| EXT["Exchange state and commands"]
    DECIDE -->|"Developer mode"| RECORD["Record enabled output"]
    LOCAL --> APPLY["Dispatch actuator inputs"]
    EXT --> APPLY
    APPLY --> RECORD
    RECORD --> PAUSE["Pause if requested"]
    PAUSE --> CHECK
    CHECK -->|"Finished"| END["Return from the loop"]
```

1. **Advance physics.** Chrono steps by `solver.StepSize`. The bridge can pace the step against wall time if configured. It reads the vehicle state at the new time and updates enabled aerodynamic loads.
2. **Compute control.** In MIL, the bridge calls `update(...)` with the sampled state and then calls `run(step_size)` on the selected `controller_base` implementation. That implementation determines which references it consumes, how it computes commands, and when it writes diagnostics. [Controller architectures](Structure-of-the-UAV-Control-Systems#4-how-the-controller-families-differ).
3. **Apply control.** With ordinary per-motor actuation, the bridge reads the outputs for the active rotors, optionally scales a selected motor command if the disturbance is enabled, and passes the commands to `SetThrustSetPoint()`. The platform's motor calibration supplies the forces, reaction torques, and rotor motion. The new commands affect the following physics interval.
4. **Record and continue.** The bridge writes enabled terminal and physics output. At the end of the iteration, `EverPause()` waits for Enter if step-by-step mode is enabled. The next loop check uses the simulation clock.

The [worked 5 ms step](Coordinate-Frames-Units-and-Timing#follow-one-simulation-step) shows how controller and physics samples align. Even when the bridge calls `run(step_size)` each tick, the selected controller may run internal solvers on a separate schedule. For example, Default's full-vehicle NMPC solves every tick, while `nmpc_hybrid` schedules two optimizers. [Simulation time, reference grids, and elapsed time](Coordinate-Frames-Units-and-Timing#simulation-time-reference-grids-and-elapsed-time) · [Physics advance and state extraction][step] · [NMPC run][nmpc-run] · [Actuation dispatch][actuate] · [Motor calibration][motor] · [Physics output][physics-log] · [Step-by-step pause][pause].

### What changes across execution modes?

| Mode or setting | Effect in the bridge |
|---|---|
| **MIL** | The selected local C++ controller runs on each physics tick. Ordinary actuation uses normalized per-motor commands. A controller that supplies direct chassis thrust and moments can use the alternate `treat_as_rigid_body` interface in MIL. |
| **SIL/HIL** | The simulator remains responsible for Chrono, simulation time, and actuation. The flight stack computes the motor commands. The local controller is constructed at startup, and the bridge uses the external exchange for control during the run. |
| **Developer mode** | The bridge advances physics and produces configured visualization and outputs while skipping both control branches. Set a debug stop to give this mode a simulated-time end. |
| **Wrapper mode** | The mode flag selects the wrapper log layout. The Python launcher supplies repeated processes when you choose **Run Wrapper**. Each child executes the same bridge loop. |

In SIL/HIL, the bridge waits for the ROS 2 services after assembly and uploads reference samples on the physics grid after the handshake. `UpdateControlActionLockstep()` handles each step exchange and the bridge attempts `Finish` on normal exit. The [SIL/HIL workflow](SIL-and-HIL-Simulations#how-it-works) explains the handshake and how to configure both programs. [Wait gate and reference upload][wait] · [Per-step exchange][external-step] · [Finish handling][finish].

In an ordinary flight, the loop exits once simulated time reaches the trajectory's end time. An enabled debug stop substitutes its configured time. Renderer events govern drawing, while the simulator's stop check uses time. In MIL the bridge returns to `main()` after the loop. The bridge's members are released before the main-owned logger goes out of scope. [Loop termination][loop] · [Rendering gate][render] · [Entry point][entry].

## Where to make a change

The header and source trees mirror each other for most components. Shared UAV and environment template implementations live in `src/` as `.tpp` files and are included by their headers. The top-level `CMakeLists.txt` lists include directories and source files explicitly for `acsl_sim`. Add each new source file to `SOURCES` and add an include path when the new header directory needs one. A YAML selection activates a compiled class through its registry. [UAV template include][uav-header] · [Environment template include][environment-header] · [Build include paths][build-includes] · [Executable sources][build-sources].

| You want to change | Start here |
|---|---|
| Select an existing controller, platform, origin, or scene | `config/sim-config.yaml` and the matching registry |
| Tune gains for an existing controller | Its JSON in `chrono-assets/parameters/` and the implementation's `read_params()`. See [Controller Parameters and Gain Tuning](Controller-Parameters-and-Gain-Tuning). |
| Change the plant's mass, inertia, motor placement, or aerodynamics | The platform builder under `sim-uav/sim-platforms/` and the shared UAV methods |
| Change the controller's assumed mass, inertia, or allocation | The platform's controller parameter header and the selected controller. These describe the model used by the control law. |
| Add waypoint data in a supported format | The appropriate `chrono-assets/trajectories/` folder and trajectory selection. See [Trajectory Modules](Trajectory-Modules). |
| Change what is logged | Pair a controller's `ConfigureHeaders()` with `LogData()`, or follow the physics header and body-state serializer. Preserve field order and update consumers such as the gain tuner when needed. |

### Add a controller to an existing platform

1. Add a header under `include/sim-uav/sim-platforms/sim-<platform>/controllers/` and the matching source under `src/`. Start from a controller on that platform. Use the controller base interface for initialization, state and reference access, per-step control, and outputs.
2. Add the header, platform-specific Boolean member, key in `asVectorRef()`, and construction branch in `sim-controllers.hpp`. Put the new Boolean under `controller.<platform>` in the active YAML and in saved missions you plan to load. Give it a gains file and register the source and include directory in CMake.
3. Build and try one MIL run with the intended actuation interface. Verify platform and controller selection, expected log time span, and the logged parameter copy. With per-motor actuation, verify the rotor mapping. If the controller participates in GA tuning, verify the log fields and the signals they carry. [Interface checks](Coordinate-Frames-Units-and-Timing#check-the-conventions-for-your-setup) · [Tuning scores](Controller-Parameters-and-Gain-Tuning#understand-what-the-tuner-scores).

The GUI discovers platform and controller choices from the YAML. The C++ registry defines which of those choices the executable can instantiate. Use the naming convention `chrono-assets/parameters/<platform>/<CONTROLLER>/gains_<CONTROLLER>.json` for GUI gains lookup. [Controller registry and enumeration][controller-registry] · [Controller factory][controller-factory] · [Bridge reads registered keys][init-controller] · [GUI platform and controller forms][gui-controllers] · [How to Add a Controller](How-to-Add-a-Controller).

### Add a UAV

1. Follow the header and builder for a similar airframe. Derive from `simuav<NOP>` with the appropriate rotor count. Define the assembly, collision geometry, mass properties, rotor positions and directions, motor calibration, and any aerodynamic surfaces or payload. Place the required assets under `chrono-assets/`.
2. In `sim-platforms.hpp` add the include, Boolean flag, key in `asVectorRef()`, and factory branch. Add the new platform key to the active configuration and missions you plan to load. Provide at least one compatible controller and its parameters through the controller registry. Add the new builder and header directory to CMake.
3. Build and verify the assembled geometry and frames. Check rotor numbering, rotation directions, and the actuator-to-rotor mapping before closing the loop. The existing per-motor interface supports one through eight motor channels. Verify the controller's assumptions against the physical model for the intended simulation.

[Platform factory and registry][platform-registry] · [QUADM assembly example][quadm-header] · [Shared UAV template][uav-source] · [Motor dispatch][actuate] · [How to Set Up A New UAV](How-to-Set-Up-A-New-UAV) · [Interface checks](Coordinate-Frames-Units-and-Timing#check-the-conventions-for-your-setup).

### Add a trajectory module

1. Implement `trajectorybase` with a new header and source. Follow the existing evaluator structure for initialization, loading the asset, queries at specified times, end time, and optional visual geometry. Provide the position, attitude, and derivative channels consumed by the controllers or external interface you intend to use.
2. In `sim-traj-selection.hpp` add the module type, its YAML reader, selection validation, module name, file resolution, and factory branch. Add the keys to the active configuration and relevant missions. Register the new header directory and source in CMake. If the GUI should offer a file picker for the new type, extend its trajectory filename providers and selection group.
3. Verify reference queries at the start, at phase boundaries, and near the end. Exercise time queries in the orders used by the controller, including NMPC look-ahead, and verify units and frames before a closed-loop run.

[Trajectory interface][trajectory-base] · [Trajectory selector][trajectory-select] · [Existing polynomial module][polynomial] · [GUI trajectory fields][gui-trajectory] · [Trajectory Modules](Trajectory-Modules).

## Build and integration boundaries

The simulator links Project Chrono, Boost.Log, ROS 2, and the generated `acsl_lockstep_interfaces` package. The runtime mode determines whether the bridge constructs a lockstep client. For a new SIL/HIL combination, check that the external flight stack recognizes the selected platform and controller keys. To change external state, reference, or motor fields, trace the bridge mapping, the client, the service definitions, and the corresponding flight stack code together. [CMake dependencies][build-deps] · [Linking the executable][build-link] · [Service definitions][services].

Configuration, gain, and trajectory assets are read at startup or during initialization, so relaunch after changing those inputs. Rebuild after modifying compiled code or the build definition. After an extension, start with one run and confirm the selected class, matching input files, and expected log fields before launching a batch. [Configuration loading][read-sim] · [Trajectory initialization][init-trajectory] · [Controller initialization][nmpc-init] · [Configuring Missions and Running Batches](Configuring-Missions-and-Running-Batches).

*Source revision [`1d7f4ce50a54`][revision].*

## Technical details

[Repository folder map](Repository-Folder-Map) · [C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

[default]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default/sim-config.yaml
[tailsitter-mission]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Tailsitter_Hybrid/sim-config.yaml
[bridge]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp
[gui-launch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L265-L297
[wrapper]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L211-L224
[ga-launch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/sim_runner.py
[sim-config-path]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-bridge/sim-bridge.hpp#L213-L218
[entry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-main/sim-main.cpp#L39-L63
[bridge-members]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-bridge/sim-bridge.hpp#L283-L349
[bridge-init]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-bridge/sim-bridge.hpp#L99-L118
[control-base]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/sim-control-base.hpp
[logger-init]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/sim-logger.hpp#L127-L141
[logger]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp
[system-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-system/sim-system.hpp
[system-source]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-system/sim-system.cpp
[flat-source]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-scene/sim-locales/sim-flat/sim-flat.cpp
[quadm-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/sim-quadm.hpp
[uav-source]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp
[trajectory-base]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectory.hpp
[trajectory-select]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectories/sim-traj-selection.hpp
[controller-factory]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp#L239-L321
[lockstep]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp
[log-route]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L52-L78
[system-config]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-system/sim-system.hpp#L132-L150
[physics-setup]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-system/sim-system.cpp#L232-L303
[read-sim]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L82-L161
[create-plant]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L163-L201
[place]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L207-L278
[init-trajectory]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L297-L336
[init-controller]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L338-L357
[nmpc-ctor]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L64-L74
[nmpc-init]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L105-L145
[assemble]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1497-L1507
[loop]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1497-L1575
[step]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L924-L1021
[nmpc-run]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L492-L553
[actuate]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L721-L842
[motor]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L1643-L1662
[physics-log]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1117-L1125
[pause]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1394-L1403
[wait]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1416-L1494
[external-step]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L860-L903
[finish]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1561-L1573
[render]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L459-L476
[uav-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-uav.hpp#L940-L945
[environment-header]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-scene/sim-environment.hpp
[build-includes]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L164-L218
[build-sources]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L244-L285
[controller-registry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp#L130-L207
[gui-controllers]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L467-L564
[platform-registry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-platforms.hpp#L70-L175
[polynomial]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp
[gui-trajectory]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L112-L159
[build-deps]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L100-L120
[build-link]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L285-L321
[services]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages/src/acsl_lockstep_interfaces/srv
[revision]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56

[ga-optimizer]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/optimizer.py
[ga-codec]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/gains_codec.py
[ga-metrics]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/metrics.py
[ga-session]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1bd727982e0c361529c6c93a4a650a8c834a6034/python-modules/ga/session.py
