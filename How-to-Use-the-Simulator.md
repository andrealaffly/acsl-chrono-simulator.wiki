## 🚀 Launching the Control Panel

The **Control Panel GUI** edits the active mission YAML files in `config/` and provides controls to build, run, and tune the simulator from one window.

```bash
cd <path-to-acsl-chrono-simulator>
python3 scripts/gui.py
```

> [!NOTE]
> Everything the GUI needs is installed by `installer.py`. If you haven't set up the simulator yet, follow [How to Install Chrono](How-to-Install-Chrono) first.

The sidebar has three pages: **Simulator**, **Genetic Algorithm**, and **Settings**. The status line at the bottom left shows what the GUI is currently doing.

> [!NOTE]
> You can also edit `config/*.yaml` by hand and run `./acsl_sim` from `build/`. Changes to mission settings take effect on the next launch. Rebuild after changing compiled code or the build definition.

---

## 🖥️ Simulator Page

![Simulator page](images/gui/simulator-page.png)

| Card | What it does |
|---|---|
| **Build** | Runs `make` in `build/`. If `build/` was cleaned, it runs `cmake ..` first. |
| **Clean** | Deletes everything in `build/` except `.gitignore` and `.gitkeep` (asks for confirmation first). |
| **Run** | Launches `build/acsl_sim`, a single simulation. |
| **Run Wrapper** | Launches `scripts/wrapper.py`, which runs many simulations in batches (see [Wrapper tab](#wrapper-tab-wrapper-configyaml)). |
| **Quit Simulation** | Sends Ctrl+C to a running simulation or wrapper. It is only active while one is running. |

All output is streamed into the **Console**. Here it shows a build followed by a running simulation:

![Build output](images/gui/simulator-build.png)
![Simulator running](images/gui/simulator-running.png)

Use the run directory printed in the console to find the state and controller output. [Reading and Preserving Simulation Results](Reading-and-Preserving-Simulation-Results) shows how to check run coverage and compare logs.

---

## ⚙️ Settings Page

The Settings page is a form editor for `config/*.yaml`. Each tab is one file, and the comments in the YAML file appear as help text under each field. Saving keeps all comments intact.

- **Save `<file>`** at the bottom of each tab writes that file. A tab with unsaved edits shows a `*` after its name.
- Options marked *"Only one … at a time"* are mutually exclusive. Checking one unchecks the others.
- Invalid values are flagged and block the save.

### Simulator tab (`sim-config.yaml`)

**Simulation Mode & Debugging:** Select MIL (*model-in-the-loop*) for local control, or enable the flight-stack loop and set the ROS domain for [SIL/HIL](SIL-and-HIL-Simulations). The biplane option selects a different representation for attitude and body angular velocity. This section also contains wrapper mode, terminal output, logging, auto-stop time, and developer mode. See [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for the state conventions.

![Simulation mode](images/gui/settings-simulator-mode.png)

**Platform & Controller:** pick the UAV from the **UAV Platform** dropdown. The controller list updates to show only that platform's controllers. Select exactly one. See [Supported Platforms and Controllers](Supported-Platforms-and-Controllers) for what each one is.

![Platform and controller](images/gui/settings-platform-controller.png)

**Aerodynamics & Motor Disturbances:** chassis drag and wing aerodynamics, and a motor that loses efficiency at a given time.

![Aerodynamics and motor disturbances](images/gui/settings-aero-motor.png)

**Environment & Trajectory:** the scene, and the trajectory module: either **Interpolation Trajectory (interp)** or **Minimum-Jerk Polynomial Trajectory (poly)**. Each module's **Filename** dropdown lists the files in `chrono-assets/trajectories/`. See [Trajectory Modules](Trajectory-Modules) to make your own.

![Environment and trajectory settings](images/gui/settings-scenario.png)

**UAV Origin:** start at the origin, at a custom `(x, y, z)`, or at a random point inside a geofence.

![Origin settings](images/gui/settings-origin.png)

### Physics tab (`phy-config.yaml`)

Gravity, solver (`PSOR`, `Max Iterations`, `Step Size`, warm start, real-time throttle), and collision system (`BULLET` or `MULTICORE`).

![Physics tab](images/gui/settings-physics.png)

> [!TIP]
> If the states go to **NaN**, increase `Max Iterations` or decrease `Step Size`. Leave `Throttle Real Time` **off** unless your CPU runs the simulation faster than real time and you need real-time pacing (for example, for SIL/HIL).

### Visualization tab (`vis-config.yaml`)

Visualization on/off (off runs headless, which is much faster), renderer (**Vulkan** or **Irrlicht**, one only), target frame rate, camera (static or chase), which frames and overlays to render, and the window size.

![Visualization tab](images/gui/settings-visualization.png)

### Gains tab

Edits the gains file of the **currently selected controller**, which is `chrono-assets/parameters/<platform>/<CONTROLLER>/gains_<CONTROLLER>.json`. Use **Save Gains** to write the file and **Reload** to discard your edits.

![Gains tab](images/gui/settings-gains.png)

### Wrapper tab (`wrapper-config.yaml`)

`Total Runs` sets how many simulations **Run Wrapper** executes, and `Concurrent Runs` sets how many run at the same time. Turn on **Enable Wrapper** in the Simulator tab before using it.

![Wrapper tab](images/gui/settings-wrapper.png)

### Missions

A **mission** is a named snapshot of the active YAML settings. Its folder `config/<mission>/` holds the simulator, physics, visualization, and wrapper YAML files, the GA settings when present, and a short description.

| Button | What it does |
|---|---|
| **Save Mission** | Saves the current configuration under a name and description. |
| **Load Mission** | Copies a saved mission over `config/*.yaml`. It first offers to save the current configuration. |
| **Delete Missions** | Deletes one or more saved missions. `Default` (the original baseline) is protected. |

| Save | Load | Delete |
|---|---|---|
| ![Save mission](images/gui/mission-save.png) | ![Load mission](images/gui/mission-load.png) | ![Delete missions](images/gui/mission-delete.png) |

> [!NOTE]
> Save the selected gains and trajectory files alongside the mission when you need to reproduce a run. Use [Ready-made missions](Supported-Platforms-and-Controllers#ready-made-missions) to pick a preset and [Configuring Missions and Running Batches](Configuring-Missions-and-Running-Batches#what-a-mission-saves) for what to save.

---

## 🧬 Genetic Algorithm Page

This page tunes the **active controller's gains** with a genetic algorithm (NSGA-II by default). Each candidate is scored on position error, velocity error, and motor command effort. The header shows the selected platform, controller, gains file, and estimated run time. [Controller Parameters and Gain Tuning](Controller-Parameters-and-Gain-Tuning) explains the objective definitions and follows an X8 tuning example.

| Button | What it does |
|---|---|
| **Start** / **Stop** | Starts a tuning session or requests a stop. Normal cleanup restores the original gains. |
| **Run Pre-flight** | Re-runs the checks listed on the **Pre-flight** tab. |
| **Reload** | Re-reads the active platform, controller, and gains file. |
| **Apply Tuned Gains…** | Copies a selected result over the active gains file. The tuning session saves its starting gains in `baseline_tune/`. |

**1. Gains:** choose which entries to tune and how, and give each a **Range factor**. The value may vary between `value / factor` and `value × factor`.

![GA gains](images/gui/ga-gains.png)

**2. Settings:** edits `config/ga-config.yaml`: optimizer, population size, generations, objective weights, crash detection, and parallel runs.

![GA settings](images/gui/ga-settings.png)

**3. Pre-flight:** every blocking check must show **OK**. Otherwise **Start** refuses to run and shows a *Pre-flight failed* dialog. Fix any failures on the Settings page. For example, GA sessions require **Enable Wrapper** on and **Terminal** printing off.

![GA pre-flight](images/gui/ga-preflight.png)

**4. Run:** progress, the best result so far, the ranked results table (select a row to apply it), and the GA console.

![GA run](images/gui/ga-run.png)

---

## 🧩 Simulator Modules

The C++ modules use `include/<module>/` for headers and `src/<module>/` for implementations. See [Simulator Architecture and Execution Flow](Simulator-Architecture-and-Execution-Flow) for how they fit together during a run.

| Module | What it is |
|---|---|
| `sim-main` | Program entry point (`acsl_sim`). |
| `sim-system` | The Chrono physical system: gravity, solver, collision system, and step size from `phy-config.yaml`. |
| `sim-bridge` | The core of the simulator. Reads the configs, builds the selected UAV, attaches its controller and trajectory, and runs the loop in MIL or SIL/HIL mode. |
| `sim-uav` | UAV API (`sim-uav.hpp`) plus one folder per platform in `sim-platforms/` (`sim-qrbp`, `sim-tailsitter`, `sim-quadm`, `sim-x8`). Each platform folder holds the body, propellers, motors, aerodynamics, and its `controllers/`. See [How to Set Up a New UAV](How-to-Set-Up-A-New-UAV). |
| `sim-uav/sim-platforms/sim-controllers.hpp` | The controller registry: which controllers exist per platform, and the factory that creates the selected one. See [How to Add a Controller](How-to-Add-a-Controller). |
| `sim-trajectory` | Trajectory base class plus the `piecewise-polynomial` (min-jerk) and `vector-interpolation` modules. Trajectory files live in `chrono-assets/trajectories/`. See [Trajectory Modules](Trajectory-Modules). |
| `sim-scene` | Environments ("locales") the UAV flies in, for example `sim-flat`. |
| `sim-aerofoil` | Airfoil coefficient models (CL, CD, CM), for example `NACA0012`, used for wing aerodynamics. |
| `sim-lockstep` | Lockstep client for SIL/HIL with the ACSL Flight Stack (`Enable Flightstack Loop`). |
| `sim-utilities` | Shared code: `controller_base` (`sim-control-base.hpp`), logger, messages, helpers, and adaptive-control tools (Lyapunov solver, projection, dead-zone operators, adaptive laws). |
| `scripts/` | `gui.py` (this GUI), `wrapper.py` (batch runs), and `installer.py`. |
| `python-modules/ga` | The genetic-algorithm tuner behind the GA page. |
| `matlab-scripts/` | MATLAB helpers: motor thrust polynomials, min-jerk and interpolation trajectories, adaptive observer/differentiator tuners, regressor computation. |

---

## 📚 Going Further

- [Supported Platforms and Controllers](Supported-Platforms-and-Controllers): the bundled UAVs, their controllers, and the example missions.
- [Trajectory Modules](Trajectory-Modules): create your own reference trajectories with the MATLAB helpers.
- [How to Add a Controller](How-to-Add-a-Controller): a walkthrough of the MRAC Geometric controller, then the steps to add your own.
- [How to Set Up a New UAV](How-to-Set-Up-A-New-UAV): a walkthrough of the tailsitter platform, then the steps to add your own UAV (including motor polynomials).

## Technical details

[Scripts and graphical interface reference](Scripts-Reference) · [Configuration reference](Configuration-Reference) · [Application build reference](Build-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

