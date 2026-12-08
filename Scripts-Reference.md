# Scripts and graphical interface reference

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Start with the related workflow](How-to-Use-the-Simulator)

`scripts/` is the operator interface to the C++ simulator. Its three Python entry points set up the host, launch the desktop control panel, and repeat a saved simulation. The control panel also starts gain tuning, whose implementation lives in `python-modules/ga/`. The aircraft dynamics, controllers, and integration loop run in the compiled `acsl_sim` process. This guide covers all 19 tracked files in `scripts/` at commit `1d7f4ce50a54`, reviewed November 27, 2026. [Folder at the source revision][tree] · [Simulator entry point][main]

The examples on this page trace the checked-in settings and source at the stated revision. Confirm a successful build and the expected completed run on your setup; the example descriptions do not report an end-to-end flight validation.

## For users

### Choose the entry point

| Task | Where to start | Result |
|---|---|---|
| Prepare a fresh installation | From `scripts/`, run `sudo python3 installer.py` in the supported Ubuntu environment. | A graphical installer prepares dependencies, builds the ROS 2 message workspace, and offers to compile Project Chrono in `libraries/chrono-build/`. [Installer workflow][install-flow] |
| Build and run an experiment | From the repository root, run `python3 scripts/gui.py`. | The panel opens on **Simulator**. **Build** prepares `build/acsl_sim`. **Run** starts one process with `build/` as its working directory. [Page registration][entry] · [Build][build] · [Run][run] |
| Repeat an experiment | From the repository root, run `python3 scripts/wrapper.py`, or select **Simulator → Run Wrapper**. | The wrapper launches the executable repeatedly with the active configuration. It prints a batch summary and captures each child’s console output. [Wrapper launch and completion][batch] |
| Tune controller gains | Open **Genetic Algorithm** in the panel. | The page selects gain entries, checks the saved configuration, and runs the GA package with a session file. [GA start][ga-start] · [Command construction][ga-command] |

### First build and single run

1. Start with a checkout that includes its Git submodules and Git LFS assets. The installer accepts Ubuntu **22.04** (ROS 2 Humble) and **24.04** (ROS 2 Jazzy), including such a guest under WSL2. It checks administrator privileges, the working-directory name `scripts`, the OS release, and `apt`. Both the installer and the control panel need a graphical display. [Install instructions][install-wiki] · [Host checks][host]
2. In the installer, review the packages it selects. The update screen offers a system upgrade. If ROS is missing and you select its installation, that later stage also runs `apt upgrade -y`, even after you skipped the initial upgrade. To prepare the application build, compile the ROS message workspace and accept the final Chrono compile step. If you skip installing a missing ROS distribution, the installer exits before these builds. The installer can add the ROS setup line to your shell startup file. [Prerequisite stages][install-flow] · [ROS setup][ros-stage] · [ROS install commands][ros-install]
3. Open a terminal with the matching ROS environment loaded. If you skipped shell setup, use `source /opt/ros/humble/setup.bash` on 22.04 or `source /opt/ros/jazzy/setup.bash` on 24.04. From the repository root launch the panel as your ordinary user and choose **Build**. With no `build/CMakeCache.txt`, the panel runs `cmake ..` before parallel `make`. The CMake project looks for Chrono in `libraries/chrono-build/cmake` and the local lockstep interface under the ROS workspace’s install tree. [Application CMake][cmake-app] · [Build handler][build]
4. For a reproducible first example, choose **Settings → Load Mission → Default**. This copies the saved YAML into the active `config/` files. The shipped preset selects the medium quadrotor (`quadm`), NMPC, and a minimum-jerk polynomial reference. After changing an individual tab, use its **Save** button. **Run** reads the files already on disk. The mission label initially says **Default** even if a previous session left other files active. [Preset][default] · [Mission loading][mission-load] · [Run handler][run]
5. Select **Simulator → Run**. With wrapper mode off, look in `sim-log/quadm/YYYY_MM_DD/flight_run_HH_MM_SS/` for that run. From a terminal, the equivalent command from the repository root is `(cd build && ./acsl_sim)`. The **Run** card always launches one process. If wrapper mode is enabled, that one process uses the wrapper logging layout. [Process launch][run] · [C++ log routing][log-router]

**Clean** asks for confirmation and removes every entry in the application's `build/` except `.gitignore` and `.gitkeep`, including any file you placed there yourself. The next **Build** reconfigures CMake. The installer’s Chrono build lives separately in `libraries/chrono-build/`. [Clean handler][clean] · [Chrono build directory][chrono-build]

For dependency source builds, check the actual CMake version and selected packages against the [build requirements](Build-Reference#which-project-produces-which-files). Passing the installer’s minimum-version check alone does not establish compatibility with those packages.

### What Settings saves

| Control | Files affected | What to remember |
|---|---|---|
| **Simulator**, **Physics**, **Visualization**, **Wrapper** tabs | Respectively `config/sim-config.yaml`, `phy-config.yaml`, `vis-config.yaml`, `wrapper-config.yaml` | Each tab saves its own file. Selecting another platform clears the previous controller selections. Choose its controller before saving. [Tab map][settings-map] · [Platform change][platform] |
| **Gains → Save Gains** | `chrono-assets/parameters/<platform>/<CONTROLLER>/gains_<CONTROLLER>.json` | The editor follows the platform/controller currently shown in Settings, including unsaved selections. Check the displayed pathname. Saving writes directly to the controller asset. [Gain selection][gains-choose] · [JSON save][gains-save] |
| **Save Mission** | The four active YAML files and their copies in `config/<name>/`, a `mission.txt` description, and `ga-config.yaml` when present | The operation also saves pending GA settings through the other page’s save hook. Controller gains, trajectory assets, and per-session GA gain selections are separate. [Mission save][mission-save] · [GA session selections][ga-command] |
| **Load Mission** / **Delete Missions** | Load overwrites active files. Delete removes the selected preset folders. | When an older preset lacks `ga-config.yaml`, the active GA settings carry over. **Default** is protected from deletion in the GUI, and can be overwritten after confirmation. [Mission files][mission-files] · [Load and delete][mission-load] · [Overwrite confirmation][mission-save] |

### Batch runs and their records

Enable `mode.enable_wrapper` on the **Simulator** settings tab, choose one platform and controller, and save. On **Wrapper**, set and save `wrapper.total_runs` and `wrapper.concurrent_runs`. For a first batch, two total runs with concurrency one make the sequence easy to inspect. The shipped active wrapper file specifies **100 total, three concurrent**. With the mode flag off, the wrapper prints a warning and exits with status 0 after launching zero runs. [Shipped counts][wrapper-yaml] · [Preconditions][batch-pre]

The wrapper uses PyYAML. A nonpositive total stops the batch, a nonpositive concurrency falls back to one, and concurrency above the total is clamped to the total. Use positive integers for both fields. [Settings reader][batch-settings]

It launches children at least one second apart, polls them, and fills a free slot until all requested runs have been attempted. A nonzero child exit counts as a failed run and processing continues. The wrapper returns 0 if all children exit successfully, 1 if any fail, and 130 on an interrupt it handles. Its success counter measures process exit status. Use the simulation logs to evaluate flight performance. To stop an active batch, use **Quit Simulation** or Ctrl+C and wait for the wrapper to exit before closing the panel. [Dispatch and cleanup][batch] · [GUI interrupt][quit]

| Output | Path beneath `sim-log/<platform>/wrapper/` | How to interpret it |
|---|---|---|
| Python-captured stdout and stderr | `console/run_001.log`, `console/run_002.log`, … | Numbered by launch order from one on every wrapper invocation. A later session overwrites matching numbers. A shorter session leaves old higher-numbered files behind. Preserve the console directory before repeating a batch whose output you need. [Console filenames][batch-launch] |
| Simulator data | `YYYY_MM_DD/run_<N>/` | C++ chooses the next available number by scanning the date directory. It can continue numbering from a previous batch, so the suffix need not equal the Python console index. [C++ numbering][log-number] |
| YAML copies and session marker | `config/` and `.session.bak` | The YAML copies are shared across dates and existing copies are skipped. C++ can reuse the date of an active marker touched within one hour. The wrapper writes `inactive` during normal or handled-interrupt cleanup. [Config copies][log-copy] · [Marker logic][log-marker] · [Wrapper cleanup][batch] |

### Gain tuning

Save the platform, controller, and simulation settings first. The shipped **GA_template** mission provides an X8 geometric MRAC example. On **Genetic Algorithm → Gains**, choose the parameters to vary and their ranges. **Settings** on this page edits `config/ga-config.yaml`, including the optimizer and its own `runner.concurrent_runs`. **Run Pre-flight** checks the binary, target gains, required modes, controller-log column settings, and Python dependencies. NumPy and PyYAML are needed to import the page. With those available, a missing pymoo appears as a blocking pre-flight item. [GA template][ga-template] · [Page and tabs][ga-page] · [Pre-flight][preflight]

**Start** launches `python-modules/ga/run_ga.py --session …`. The GA has its own candidate scheduler. It writes trial gains to the active controller JSON, backs up the starting gains in `baseline_tune/`, and restores them on normal completion. After an interruption, retain the baseline snapshot and recovery record, confirm that the child simulations have stopped, and verify the active gains before another experiment. The GA session record lives in `sim-log/<platform>/ga/<timestamp>/`. Candidate flight data use the wrapper log hierarchy. A best result that beats the baseline can be saved in the controller’s `ga_tuned/` folder. **Stop** interrupts the tuning process. **Apply Tuned Gains…** is a separate, confirmed copy to the active controller. [GA handoff][ga-command] · [Session lifecycle][ga-session] · [Results][ga-results]

During tuning, use one experiment at a time in the checkout. The ordinary Simulator and Settings pages can still launch a run or change shared files. After switching controllers, check **both paths** in the Apply dialog. A result retained from the preceding controller can still be offered. Save any outstanding gain edits successfully before loading another mission. [GA target refresh][ga-refresh] · [Apply handler][ga-apply] · [Mission loading][mission-load]

## For contributors

### File inventory

Paths below are relative to `scripts/`. The count includes 17 Python files and the two tracked cache files. [Complete tree][tree]

| File or files | Responsibility |
|---|---|
| `installer.py` | Host validation, Tk installer, package discovery, installation callbacks, ROS workspace and Chrono build. |
| `gui.py` | Resolves the repository from its own path, adds `python-modules/` to the import path, registers pages, starts Tk. |
| `wrapper.py` | Parses batch settings, manages child processes and interrupts, writes console logs, reports completion. |
| `acsl_gui/__init__.py`, `acsl_gui/pages/__init__.py` | Python package markers for the GUI and its pages. |
| `acsl_gui/shell.py`, `acsl_gui/pages/base.py` | Sidebar and window lifecycle. The base class defines page construction, navigation, dirty state, mission hooks, and shutdown. |
| `acsl_gui/pages/simulator.py` | Build, clean, single-run and wrapper commands, button state, process exit handling. |
| `acsl_gui/pages/settings.py` | Configuration tabs, controller filtering, trajectory choices, gain-file selection and mission persistence. |
| `acsl_gui/pages/genetic_algorithm.py` | GA controls, gain selection, pre-flight display, progress polling, results and Apply. |
| `acsl_gui/yaml_form.py` | Line-based editor for the repository’s indented mapping/scalar format. Associates preceding comments with fields and retains other lines when rendering. |
| `acsl_gui/gains_view.py` | JSON gain editor for scalars and matrices, including scaled-identity, diagonal and full matrix views. |
| `acsl_gui/console.py`, `acsl_gui/ansi.py` | Starts subprocesses, queues merged stdout/stderr, schedules Tk updates, and interprets ANSI color/style codes. |
| `acsl_gui/dialogs.py`, `acsl_gui/widgets.py`, `acsl_gui/theme.py` | Confirmation and selection dialogs, scrollable frames, labels, and common Tk/ttk styles. |
| `cache/.gitignore`, `cache/.gitkeep` | Retain the cache directory in Git. During a VSG installation, generated sources and builds go beneath `cache/vsg/`. |

### Where to make a change

| Change | Implementation path |
|---|---|
| Add a scalar setting | Add it to the relevant active YAML and applicable presets. The form discovers scalar leaves within sections and displays preceding comments as help. In `settings.py`, use `FIELD_OVERRIDES` for a directory-backed chooser and `EXCLUSIVE_GROUPS` for mutually exclusive controls. Implement range, cross-field and C++ validation where needed. The form parser is designed for these files’ simple mappings. GA list settings such as log-column names are edited in YAML. [Parser][parser] · [Overrides][settings-map] · [GA field rules][ga-fields] |
| Add a new mission-managed file | Update `CONFIG_FILES` if the Settings page owns the file. Use `MISSION_EXTRA_FILES` and the owning page’s save/reload hooks when another page owns it. The four required filenames determine which directories appear as presets. [Mission discovery][mission-files] · [Page hooks][base] |
| Add a new sidebar page | Implement `Page` with a unique `key`, a `label`, and `build(parent)`. Register an instance in `gui.py` in sidebar order. The shell builds the page on first display and calls `on_show()` on each visit. Implement `on_close()` for child processes and `has_unsaved_changes()` for pending work. [Page interface][base] · [Registration][entry] · [Shell lifecycle][shell] |
| Change batch scheduling or logging | Modify `wrapper.py` for ordinary batches. Change the GA’s `sim_runner.py` for candidate evaluation. Changes to run-directory allocation, session-date rollover or YAML archival belong in `src/sim-utilities/sim-logger.cpp`. Coordinate the Python and C++ sides when changing how runs are identified. [Wrapper][batch] · [GA runner][ga-runner] · [Logger][log-number] |
| Change the installer or rendering dependencies | Add detection and installation callbacks in `make_install_items()`. The source build pins Assimp v5.3.1, VulkanSceneGraph v1.1.4, vsgXchange v1.1.2, vsgImGui v0.6.0, and vsgExamples v1.1.4 in `VSG_REPOSITORIES`. The installer can clean/rebuild its VSG sources and replace installed VSG artifacts under `/usr/local`. Its ROS rebuild cleans the workspace’s `build/`, `install/` and `log/`. Chrono configuration and the ACSL application build have separate CMake settings. [Install items][install-items] · [VSG pins][vsg] · [ROS workspace][ros-build] · [Chrono modules][chrono-cmake] |
| Change how a GA result is selected or applied | The page owns the displayed result and controller selection. `ga/gui_api.py` resolves the selected source, and `ga/gains_store.py` writes the destination. Verify that a result still belongs to the active controller after a mission change, reload, or page switch. [Result selection][ga-apply] · [Gains store][gain-store] |

## Related reading

Return to [Technical Reference](Technical-Reference) or the [repository map](Repository-Folder-Map). Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for shared signal conventions. For control-law assumptions and their UAV interconnection, see [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) and [UAV Control System Architecture](UAV-Control-System-Architecture).

[tree]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts
[main]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-main/sim-main.cpp#L40-L66
[install-flow]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1963-L2019
[entry]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/gui.py#L83-L117
[build]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L202-L218
[run]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L264-L294
[batch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L246-L327
[ga-start]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/genetic_algorithm.py#L552-L606
[ga-command]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gui_api.py#L218-L241
[install-wiki]: How-to-Install-Chrono
[host]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L215-L236
[ros-install]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1524-L1545
[ros-stage]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1926-L1955
[cmake-app]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L86-L115
[default]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/Default/sim-config.yaml
[mission-load]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L297-L385
[log-router]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L55-L81
[clean]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L229-L262
[chrono-build]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1747-L1777
[settings-map]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L86-L159
[platform]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L500-L531
[gains-choose]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L434-L465
[gains-save]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/gains_view.py#L422-L454
[mission-save]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L688-L754
[mission-files]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L237-L281
[wrapper-yaml]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/wrapper-config.yaml#L42-L52
[batch-pre]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L246-L260
[batch-settings]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L165-L180
[quit]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L281-L306
[batch-launch]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L211-L224
[log-number]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L328-L363
[log-copy]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L366-L400
[log-marker]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L265-L325
[ga-template]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/GA_template/sim-config.yaml
[ga-page]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/genetic_algorithm.py#L114-L181
[preflight]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/preflight.py#L82-L171
[ga-session]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/session.py#L486-L550
[ga-results]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/session.py#L450-L478
[ga-refresh]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/genetic_algorithm.py#L503-L550
[ga-apply]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/genetic_algorithm.py#L666-L705
[parser]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/yaml_form.py#L181-L253
[ga-fields]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gui_api.py#L92-L108
[base]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/base.py#L51-L95
[shell]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/shell.py#L162-L204
[ga-runner]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/sim_runner.py#L157-L274
[install-items]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1574-L1596
[vsg]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1317-L1334
[ros-build]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1670-L1719
[chrono-cmake]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1780-L1826
[gain-store]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gains_store.py#L225-L237
