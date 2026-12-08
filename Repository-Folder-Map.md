# Repository folder map

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Start with the related workflow](Simulator-Architecture-and-Execution-Flow)

[Source snapshot](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56) · `main` at `1d7f4ce50a54` · November 23, 2026

The ACSL simulator uses Project Chrono to advance a UAV’s rigid-body dynamics. In model-in-the-loop (MIL) operation, a C++ controller runs inside the simulator. In software-in-the-loop (SIL) and hardware-in-the-loop (HIL) operation, an external ACSL flight stack exchanges state and motor commands with the simulator through ROS 2. The same folder map serves all three modes. [Simulation loop](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp) · [Flight-stack interface](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep)

The examples on this page trace the checked-in settings and source at the stated revision. Confirm a successful build and the expected completed run on your setup; the example descriptions do not report an end-to-end flight validation.

## The ten top-level folders

| Folder | What it does | When to open it |
|---|---|---|
| [`config/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config) | Holds the active YAML configuration and five named mission presets. | Select the UAV, controller, trajectory, physics, visualization, or execution mode. |
| [`chrono-assets/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets) | Supplies the UAV geometry, controller parameters, and reference trajectories. Also holds installer and GUI artwork. | Locate the gains, meshes, or trajectory data used by a selected configuration. |
| [`scripts/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts) | Contains the Python installer, graphical control panel, and wrapper for repeated simulations. | Install the simulator, launch one run, or run a batch. |
| [`build/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/build) | CMake build directory for the ACSL application. A successful build creates `acsl_sim` here. | Run the compiled simulator directly or inspect its build products. |
| [`sim-log/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/sim-log) | Receives simulation outputs, configuration records, and tuning reports. | Find the results for a particular platform, run, or tuning session. |
| [`include/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include) | Defines the simulator’s C++ interfaces, selection logic, and some implementations in headers. | Find the contract a platform, controller, or trajectory implementation must satisfy. |
| [`src/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src) | Implements the simulation loop, configuration of Chrono, UAVs, controllers, trajectories, and logging. | Trace execution or change the simulator’s behavior. |
| [`matlab-scripts/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts) | Holds offline engineering tools for trajectory generation, motor calibration, observer and differentiator design, and regressor calculations. | Generate a new reference or derive parameters for a model or controller. |
| [`python-modules/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules) | Contains the genetic algorithm (GA) package for tuning controller gains through repeated simulator evaluations. | Inspect how candidate gains are selected, applied, scored, and saved. |
| [`libraries/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries) | Holds Project Chrono, external dependencies, the ROS 2 interface workspace, and the SolidWorks export plugin. | Work on engine integration, build dependencies, CAD export, or the flight-stack protocol. |

At the root, [`CMakeLists.txt`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt) defines the `acsl_sim` target and lists the C++ sources it compiles. [`.gitmodules`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/.gitmodules) identifies dependencies supplied as Git submodules. [`.gitattributes`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/.gitattributes) specifies Git LFS for the OBJ meshes under `chrono-assets/`. The project introduction and license are in [`README.md`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/README.md) and [`LICENSE`](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/LICENSE). The [GitHub Wiki](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) lives in a separate repository.

## Following an existing simulation

The checked-in [active configuration](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml) provides a concrete example. It selects the medium quadrotor (`quadm`), nonlinear model predictive control (`nmpc`), a flat environment, and a minimum-jerk polynomial trajectory in MIL mode. The paths below follow that selection from the control panel to the output.

| Step | Where to look | What happens |
|---|---|---|
| 1. Select the run | [`config/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config) | The control panel edits the YAML files directly under this folder. Loading a named mission copies its settings into those active files. |
| 2. Resolve the airframe | [Medium-quadrotor meshes](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/models/medianoQuad/medianoQuad_shapes) and [C++ platform](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm) | The configuration key is `quadm`. The corresponding platform class uses geometry from the differently named `medianoQuad/` folder. |
| 3. Resolve the controller and reference | [NMPC parameters](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/quadm/NMPC/gains_NMPC.json) and [Trajectory coefficients](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/bean_trajectory_modified0p8.json) | The controller reads its gains from the platform/controller directory. The trajectory selector resolves the `poly.filename` and `poly.filetype` settings under `trajectories/minjerkpoly/`. |
| 4. Launch the simulation | [Control panel](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/gui.py) and [`build/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/build) | After installation and build, launch the panel with `python3 scripts/gui.py` from the repository root and choose **Run**. For direct execution, change into `build/` and run `./acsl_sim`. The working directory matters because the executable resolves paths such as `../config/`. |
| 5. Find the results | [`sim-log/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/sim-log) | A single run for this platform creates `sim-log/quadm/YYYY_MM_DD/flight_run_HH_MM_SS/`. Its `config/` subfolder records the simulation, physics, and visualization YAML files. With physics logging enabled, `physics.log` records the simulated state. |

**Where the configuration ends.** Choosing another built-in controller changes a setting in `config/`. Tuning the selected controller’s gains takes you to `chrono-assets/parameters/`. Changing the equations that compute its control input takes you to its C++ folder under `src/sim-uav/` and the matching headers in `include/sim-uav/`. [Controller selection](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp) · [NMPC implementation](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp)

### Mission presets under `config/`

The active files are `sim-config.yaml` for run selections, `phy-config.yaml` for the physics system and step size, `vis-config.yaml` for rendering, `wrapper-config.yaml` for batch execution, and `ga-config.yaml` for gain tuning. Each subfolder below stores a snapshot of those five files and a `mission.txt` description. Loading a mission updates the active configuration. [Mission loading and saving](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py)

| Preset folder | Selection in its saved simulation configuration |
|---|---|
| [`Default/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default) | Baseline MIL mission using `quadm`, NMPC, and the `bean_trajectory_modified0p8` polynomial trajectory. |
| [`GA_template/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/GA_template) | Gain-tuning starting point with wrapper mode enabled, the X8 selected, and geometric model reference adaptive control (MRAC). |
| [`SIL_HIL Default/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/SIL_HIL%20Default) | Enables the external flight-stack loop and selects `quadm` and geometric MRAC. |
| [`Tailsitter_Hybrid/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Tailsitter_Hybrid) | Selects the tailsitter, hybrid MRAC [Formulation 1](Hybrid-MRAC-Formulation-1), wing aerodynamics, and the `faster_bank_traj0p8` trajectory. |
| [`x8_MRAC_Geometric/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/x8_MRAC_Geometric) | Selects the X8, geometric MRAC, and a roller-coaster trajectory. Use `rollercoaster_trajectory1p2`, the filename selected by the saved YAML. |

### Assets, run tools, and generated output

| Folder or path pattern | Role |
|---|---|
| [`chrono-assets/models/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/models) | One directory per airframe. Each contains a SolidWorks-generated C++/header export and a shapes folder. The exports provide dimensions, mass properties, frames, and other model data for constructing the ACSL platform. CMake compiles the platform implementations under `src/sim-uav/`. |
| [`chrono-assets/parameters/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters) | One directory per platform, then one per controller. The controller reads its gains JSON here. Some controllers also have alternative gain sets. |
| [`chrono-assets/trajectories/interpolation/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/interpolation) | CSV files of sampled reference data for vector interpolation. |
| [`chrono-assets/trajectories/minjerkpoly/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly) | JSON files containing the piecewise-polynomial trajectory data used by the minimum-jerk module. |
| [`chrono-assets/sim-assets/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/sim-assets) | Simulator logo and progress animation used by the Python interfaces. |
| [`scripts/acsl_gui/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui) | Shared control-panel code, including the application shell, console, dialogs, widgets, gains viewer, and YAML form editor. |
| [`scripts/acsl_gui/pages/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages) | Implements the **Simulator**, **Settings**, and **Genetic Algorithm** pages. The GA page calls the tuning package under `python-modules/ga/`. |
| [`scripts/cache/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/cache) | Installer workspace for downloading and building VulkanSceneGraph dependencies. |
| [`python-modules/ga/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga) | Implements the optimizer, gain-file handling, simulator launches, log reading, objective evaluation, and session reporting. The CLI and GUI share this package. |
| [`build/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/build) and [`sim-log/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/sim-log) | Git tracks placeholder files in both directories. CMake generates the application build locally. The logger creates single-run and batch directories, and the GA creates its session reports. |

Batch runs use `sim-log/<platform>/wrapper/<date>/run_<N>/`. GA session reports use `sim-log/<platform>/ga/<timestamp>/`, while individual GA candidate simulations use the wrapper hierarchy. For an unexpected score, start in the GA session and then inspect the corresponding candidate’s controller log. [Run-directory construction](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp) · [GA output paths](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/context.py)

## Where to change the simulator

Start at `src/sim-main/` to see how the executable starts, then open `src/sim-bridge/` to see how a run proceeds. The entry point sets the Chrono data path, creates the logger and bridge, and calls `simbridge::EverRun()`. The bridge coordinates the subsystems below. In MIL it invokes the selected local controller. In SIL/HIL the lockstep client exchanges data with the external flight stack. [Entry point](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-main/sim-main.cpp) · [Bridge and time loop](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp)

### The paired C++ folders

Each row names a real subfolder under **both** `include/` and `src/`. Read the header and implementation together. In particular, selection logic and some numerical methods live in headers, and the UAV and scene base classes have template implementations (`.tpp`) under `src/`.

| Module | Responsibility | Source folders |
|---|---|---|
| `sim-main/` | Entry point and ownership of the logger and bridge. | [Headers](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-main) · [Source](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-main) |
| `sim-bridge/` | Creates and connects the selected components, advances the loop, coordinates control and physics updates, and dispatches visualization and logging. | [Headers](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-bridge) · [Source](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge) |
| `sim-system/` | Constructs and configures the Chrono physics and visualization systems using the physics and visualization YAML files. | [Headers](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-system) · [Source](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-system) |
| `sim-scene/` | Defines the environment and its bodies. `sim-locales/sim-flat/` implements the supplied flat-ground scene. | [Headers](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-scene) · [Source](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-scene) |
| `sim-uav/` | Implements the common UAV model and its platform specializations, including chassis, propellers, joints, actuators, and state extraction. `sim-platforms/` organizes the airframes and their controllers. | [Headers](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav) · [Source](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav) |
| `sim-trajectory/` | Defines the reference-trajectory interface and its selection. Under `sim-trajectories/`, `piecewise-polynomial/` evaluates polynomial segments and `vector-interpolation/` interpolates sampled references. | [Headers](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory) · [Source](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory) |
| `sim-aerofoil/` | Evaluates lift, drag, and pitching-moment coefficients. The supplied coefficient model lives under `include/sim-aerofoil/sim-aerofoils/NACA0012/`. | [Headers](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-aerofoil) · [Source](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-aerofoil) |
| `sim-lockstep/` | Implements the simulator-side ROS 2 client for the external flight stack. It handles the handshake, reference upload, per-step state/command exchange, and end of run. | [Headers](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-lockstep) · [Source](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep) |
| `sim-utilities/` | Shared controller base class, adaptive laws, projection and dead-zone operators, Lyapunov-equation solver, numerical helpers, and logging. | [Headers](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities) · [Source](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities) |

### How platform, controller, and asset folders correspond

The code path on both sides is `{include,src}/sim-uav/sim-platforms/sim-<platform>/controllers/<controller>/`. Each controller leaf contains the code for **that platform’s** implementation. The table gives the exact code folder spellings. Under `chrono-assets/parameters/<platform>/`, the matching gain directories use uppercase names and underscores, for example `mrac-geometric-na-ebci/` maps to `MRAC_GEOMETRIC_NA_EBCI/`.

| Platform key and airframe | Geometry under `chrono-assets/models/` | Controller folders under the platform’s `controllers/` |
|---|---|---|
| `qrbp` · quadrotor biplane | [`qrbp/qrbp_shapes/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/models/qrbp/qrbp_shapes) | [`mrac-geometric`, `mrac-long-lat`, `mrac-observer`, `mrac-omega`, `pid-geometric`, `pid-omega`, `pid-quaternion`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers) |
| `quadm` · medium quadrotor | [`medianoQuad/medianoQuad_shapes/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/models/medianoQuad/medianoQuad_shapes) | [`mrac-geometric`, `mrac-geometric-na-ebci`, `mrac-omega`, `nmpc`, `nmpc-hybrid`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers) |
| `tailsitter` · tailsitter VTOL UAV | [`tailsitter/tailsitter_shapes/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/models/tailsitter/tailsitter_shapes) | [`mrac-geometric`, `mrac-hybrid`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers) |
| `x8` · coaxial octocopter | [`x8/X8_shapes/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/models/x8/X8_shapes) | [`mrac-geometric`, `mrac-omega`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/controllers) |

When adding a platform or controller, the selection code in `include/sim-uav/sim-platforms/` connects the YAML choice to the concrete C++ class. The root build file identifies the source files included in the executable. These are the places to check alongside the model, gains, and controller folders. [Platform selection](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-platforms.hpp) · [Controller selection](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp) · [Build definition](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt)

### Offline engineering tools in `matlab-scripts/`

| Folder | Inputs, outputs, and purpose |
|---|---|
| [`min-jerk-poly/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly) | Generates minimum-jerk polynomial references from waypoint and timing specifications. `input/` holds specifications and `functions/` supports generation and export. `output/cpp/<case>/` holds the C++-targeted JSON and its YAML specification. `output/matlab/<case>/` holds sampled MATLAB output. |
| [`lvi-trajectory/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory) | Generates sampled references for vector interpolation. `input/` holds the specification, `functions/` computes and checks the reference, and `output/<case>/` holds CSV and YAML exports. |
| [`motor-thrust-polynomial/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/motor-thrust-polynomial) | Fits motor calibration polynomials from bench measurements. `data/` holds workbooks, `functions/` processes and fits their data, and `output/<motor>/` holds calibration JSON. |
| [`adaptive-observer-tuner/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-observer-tuner) | Generates translational observer and rotational differentiator parameters. Its `functions/` folder provides matrix construction and checks such as controllability and observability. |
| [`adaptive-differentiator-mu-tran-tuner/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-differentiator-mu-tran-tuner) | Generates parameters for the adaptive differentiator of the translational control input. |
| [`regressor-vector-computation/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/regressor-vector-computation) | Collects a derivation reference and a MATLAB live script under `tailsitter/` for the platform’s regressor calculation. |

The repeated `<case>/` and `<motor>/` subfolders identify individual exports. To use a generated trajectory in the C++ simulator, place the minimum-jerk JSON in `chrono-assets/trajectories/minjerkpoly/` or the **37-column LVI CSV** in `chrono-assets/trajectories/interpolation/`, then select it in the active configuration. The minimum-jerk generator’s separate **27-column MATLAB CSV** is not a runtime interpolation input. See [MATLAB engineering tools](MATLAB-Tools-Reference) for the two export contracts. [Runtime filename resolution](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectories/sim-traj-selection.hpp)

### Engine, interfaces, and dependencies in `libraries/`

| Folder | Role |
|---|---|
| [`chrono/` (submodule)](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries) | Project Chrono engine source, pinned by the simulator repository. |
| [`chrono-build/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-build) | Local build tree for Project Chrono itself. The simulator’s CMake configuration looks here for the Chrono package. The ACSL executable is built in the repository’s top-level `build/`. |
| [`chrono-ros-messages/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages) | ROS 2 workspace. Its `src/` holds three interface packages. |
| [`chrono-ros-messages/src/acsl_lockstep_interfaces/srv/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages/src/acsl_lockstep_interfaces/srv) | ACSL service definitions for handshake, trajectory transfer, one simulation step, and finish. These specify the messages exchanged by the C++ lockstep client and the external server. |
| [`chrono-ros-messages/src/chrono_ros_interfaces/` and `px4_msgs/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages/src) | Submodules containing Chrono ROS interfaces and PX4 message definitions, respectively. |
| [`chrono-solidworks-plugin/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-solidworks-plugin) | Contains the SolidWorks plugin installer used to export airframe assemblies for Chrono. |
| [`third-party/`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/third-party) | Dependency source, submodules, and a build-directory placeholder. See the package inventory below. |

| Folders under `libraries/third-party/` | Function |
|---|---|
| `CMake/`, `boost/`, `blaze/` | Build tooling, general-purpose C++ libraries (including Boost.Log), and linear algebra, respectively. |
| `fkYAML/`, `nlohmann-json/`, `d99kris-rapidcsv/`, `rncarpio-linterp/` | YAML parsing, JSON handling, CSV reading, and interpolation. |
| `yamlmatlab/` | YAML support for the MATLAB engineering tools. |
| `glew-2.1.0/`, `glfw-3.3.8/`, `glm-0.9.9.8/` | OpenGL extension loading, window/context management, and graphics mathematics. |
| `opencascade-7.4.0/`, `librealsense-2.53.1/` | Open CASCADE CAD libraries and the Intel RealSense SDK. |
| `vsg-build/` | Tracked placeholder. The current installer stages VulkanSceneGraph source and builds in `scripts/cache/vsg/`. |

This inventory stops at the package boundary for external libraries. Their internal source, tests, and examples belong to the upstream projects. [Submodule definitions](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/.gitmodules) · [Installer source](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py)

## Reading paths through the reference

For an existing mission, follow [configuration](Configuration-Reference), [assets](Assets-Reference), [launch scripts](Scripts-Reference), [the application build](Build-Reference), and [simulation logs](Simulation-Logs-Reference). These pages connect the selected inputs to the resulting records.

For implementation work, read the paired [C++ headers](Cpp-Headers-Reference) and [C++ source](Cpp-Source-Reference). Then open the specialized reference for [MATLAB tools](MATLAB-Tools-Reference), [Python gain tuning](Python-Gain-Tuning-Reference), or [libraries and lockstep interfaces](Libraries-and-Lockstep-Reference).

The [Technical Reference](Technical-Reference) lists every detailed guide and its companion workflow. For the feedback design, use [UAV Control System Architecture](UAV-Control-System-Architecture); for the adaptive laws and their assumptions, use [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation).

## Related reading

Return to [Technical Reference](Technical-Reference) or the [repository map](Repository-Folder-Map). Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for shared signal conventions. For control-law assumptions and their UAV interconnection, see [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) and [UAV Control System Architecture](UAV-Control-System-Architecture).

In controller names, tailsitter `mrac_hybrid` is associated with [Formulation 1](Hybrid-MRAC-Formulation-1), and QUADM `nmpc_hybrid` with [Formulation 2](Hybrid-MRAC-Formulation-2). Exact source identifiers retain their repository spelling.


