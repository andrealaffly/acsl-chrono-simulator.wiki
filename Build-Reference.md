# Application build reference

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Start with the related workflow](How-to-Install-Chrono)

`build/` serves two purposes. CMake writes the compiled ACSL simulator here, and the project’s launchers use this folder as the simulator’s working directory. In a fresh checkout, Git supplies just two small files. The executable appears after the **application** build. [Source directory][b-tree] · [Executable target][b-src] · [GUI launch][b-run]

Repository revision `1d7f4ce50a54` (November 23, 2026). Examined November 27, 2026.

## Using the simulator

### First build and run

1. Complete the project’s dependency installation, including the ROS 2 interface workspace and compilation of Project Chrono. The installer puts the engine build in `libraries/chrono-build/`. The separate **Build** action on the Simulator page compiles the ACSL application. [Installer stages][b-stages] · [Engine compilation][b-engine] · [Installation guide, section 3][b-installwiki]
2. Open a shell with the ROS 2 base environment active. The installer pairs Ubuntu 22.04 with Humble and 24.04 with Jazzy. If needed, run `source /opt/ros/humble/setup.bash` or `source /opt/ros/jazzy/setup.bash` for the installed distribution. A setup line added to `.bashrc` takes effect in a new interactive Bash session. [Distribution mapping][b-versions] · [Installer shell setup][b-env] · [CMake package discovery][b-deps]
3. From the repository root, run `python3 scripts/gui.py`. On the **Simulator** page select **Build**, then **Run**. Build runs `cmake ..` when `build/CMakeCache.txt` is absent, followed by `make -jN`, where `N` is Python’s reported CPU count or one if unavailable. Run starts the existing executable. If Build reports success but Run reports it missing, see the first troubleshooting row below. [Build handler][b-gui] · [Run handler][b-run]

For a terminal build, run the following in Bash from the repository root after setting up the dependencies. The explicit target makes a missing simulator target visible. The final command runs only if configuration and compilation both succeed. The Unix Makefiles generator keeps this tree usable with the current GUI.

```bash
cmake -S . -B build -G "Unix Makefiles" &&
  cmake --build build --target acsl_sim --parallel &&
  (cd build && ./acsl_sim)
```

For a later flight with an already built executable, use `(cd build && ./acsl_sim)` from the root. Running `./build/acsl_sim` from the root leaves the process in the root, so `../config/sim-config.yaml` resolves **above** the checkout. Selecting another existing mission, changing saved YAML settings, tuning gains in JSON, or editing trajectory data takes effect on the next applicable run. Editing the C++ controller, platform, or trajectory implementation requires a rebuild. [Configuration input][b-bridge] · [Controller gains example][b-gains] · [Trajectory lookup][b-traj] · [CMake build command][b-cmakebuild]

### What the files mean

| Path | When it appears | What it tells you |
|---|---|---|
| `build/.gitignore` | Tracked, 107 bytes | `*` ignores local contents, with exceptions for `.gitignore` and `.gitkeep`. This applies to hand-written files placed here as well as compiled products. [Ignore rules][b-ignore] |
| `build/.gitkeep` | Tracked, zero bytes | A placeholder for the directory layout. It carries no CMake settings. [Tracked file][b-keep] |
| `build/CMakeCache.txt` | During configuration, including some failed attempts | Records the generator, build type and discovered package paths. Its presence alone cannot establish that the project generated build rules. [GUI cache check][b-gui] |
| `build/Makefile`, `build/CMakeFiles/`, `build/cmake_install.cmake` | Typical Unix Makefiles configuration | Generated rules, CMake’s working files, and its install script. During compilation, object and dependency files accumulate under `CMakeFiles/acsl_sim.dir/`. Edit the root `CMakeLists.txt` to change the rules. [Target definition][b-src] |
| `build/acsl_sim` | After the target links successfully | The application executable used for a single simulation, wrapper batches and genetic-algorithm trials. [GUI][b-run] · [Wrapper][b-wrapper] · [Tuner][b-ga] |

**Clean** removes every entry directly under `build/` except the two tracked filenames. It recursively removes subdirectories. Keep local scripts, notes, results, and files you want to retain elsewhere. The next GUI Build normally configures from scratch. Simulation logs go under the separate `sim-log/` tree. [Clean implementation][b-clean] · [Logger][b-logger]

## Maintaining the application build

### Which project produces which files?

| Source and build tree | Product and downstream use |
|---|---|
| `libraries/chrono/` → `libraries/chrono-build/` | Project Chrono’s libraries and build-tree package configuration. The default ACSL lookup points to `libraries/chrono-build/cmake/chrono-config.cmake`. Set `-DChrono_DIR=/absolute/path/to/package-directory` at application configuration time to select a compatible external package. [Installer][b-setup] · [Upstream package generation][b-upgen] · [ACSL default][b-cache] |
| `libraries/chrono-ros-messages/` → its colcon `build/` and `install/` | Provides the simulator’s ROS 2 lockstep service types. The application adds `libraries/chrono-ros-messages/install/acsl_lockstep_interfaces` to its package search path and links the exported targets. The base ROS 2 environment supplies `rclcpp`. [Package lookup][b-deps] · [Target linkage][b-link] |
| Repository root → top-level `build/` | CMake project `acsl_physics_sim` defines target `acsl_sim`. The root list contains 31 C++ translation units, covering all tracked `.cpp` files in `src/` at this revision. They build into one executable with the platform, controller, trajectory, and lockstep implementations. [Project declaration][b-min] · [Source list and target][b-src] |

The application declares CMake 3.18 as its minimum. The installer checks for 3.20 or later. This minimum-version check does not establish compatibility with all bundled source builds: selected dependency scripts request policy versions older than CMake 4 permits by default. The bundled fallback source is CMake 3.28.3; verify the selected dependency route and actual toolchain before building. See [dependency integration](Libraries-and-Lockstep-Reference#5-build-and-maintenance-workflow-for-developers). An unset build type defaults to `Release`. The root target requests Boost **1.71 or later** with `log`, `log_setup`, `system`, `filesystem`, and `thread`. It also requires `rclcpp` and `acsl_lockstep_interfaces`. Usable Chrono support includes both Irrlicht and VSG. PardisoMKL is optional. These are build dependencies even for a headless model-in-the-loop run because the project defines one executable. [Application minimum][b-min] · [Installer check][b-versions] · [Build type][b-cache] · [Dependency declarations][b-deps] · [Missing component handling][b-upcomp]

When adding a separately compiled `.cpp`, place it in the corresponding `src/` module, add it to `SOURCES` in the root `CMakeLists.txt`, and add any new include search directory used by the headers. Reconfigure and build the named target. The project lists files explicitly. A new file sitting under `src/` alone does not join the build. To debug an existing Unix Makefiles tree, reconfigure with `cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug` and rebuild. [Include directories][b-includes] · [Source list][b-src] · [Build type default][b-cache]

### How the executable locates its data

| Item | How `acsl_sim` locates it |
|---|---|
| Active YAML | The bridge and physics/visualization system use `../config/sim-config.yaml`, `../config/phy-config.yaml`, and `../config/vis-config.yaml` from the process working directory. [Bridge][b-bridge] · [System][b-sys] |
| UAV geometry, gains, and reference trajectory | The platform, controller, and trajectory reader use paths under `../chrono-assets/`. Examples are the medium quadrotor mesh directory, its NMPC gains, and the selected trajectory file. [Geometry][b-shape] · [Gains][b-gains] · [Trajectory][b-traj] |
| Experiment records | The logger starts at `../sim-log` and uses the active configuration to select the single-run or wrapper layout. [Logger][b-logger] |
| Project Chrono data and ROS 2 service libraries | CMake passes `CHRONO_DATA_DIR` and a checkout-specific `LOCKSTEP_INTERFACES_LIB_DIR` into the binary. Main sets Chrono’s data path at startup. The lockstep client prepends its interface library directory when instantiated. A moved checkout can therefore require reconfiguration and recompilation even when `../config/` still resolves. [Definitions and linker settings][b-link] · [Main][b-main] · [Lockstep client][b-rosrun] |

The GUI and wrapper launch `./acsl_sim` in `build/`. The genetic algorithm launches the same binary there for each candidate through its own runner. A separate debug or Ninja build can be useful for development, but all three shipped launchers select the top-level `build/acsl_sim`. For a direct run of a binary in a separate build tree, keep the repository’s `build/` as the working directory and invoke the other binary by its absolute path. [GUI][b-run] · [Wrapper][b-wrapper] · [GA paths][b-gactx] · [GA launch][b-ga]

### Troubleshooting from the repository root

| Symptom | What to check or do |
|---|---|
| **Build reports success, then Run says the executable is missing.** | Check the configuration output for the Chrono diagnostic. Verify the engine build and both requested visualization modules, re-run `cmake -S . -B build`, then run `cmake --build build --target acsl_sim`. A missing named target exposes the otherwise successful empty build. [Chrono check][b-early] · [GUI status][b-gui] |
| **Build says Make cannot find a makefile after a dependency failure.** | Fix the first missing dependency, then run `cmake -S . -B build` explicitly. A failed configure can leave a cache and no generated Makefile. Clicking Build again skips configuration while that cache exists. [Build steps][b-gui] |
| **The directory contains `build.ninja`, and GUI Build fails.** | Use `cmake --build build --target acsl_sim` in the terminal for that tree. To resume GUI builds, preserve any files you need, clean the application tree, and configure it with `-G "Unix Makefiles"`. [GUI command][b-gui] · [CMake build interface][b-cmakebuild] |
| **CMake cannot find Boost, `rclcpp`, or the interface package.** | For Boost, read the component names in the error. The installer’s header check can pass with component libraries missing. For `rclcpp`, activate the base ROS 2 environment in the shell launching the build. For `acsl_lockstep_interfaces`, check the local colcon install prefix. [Boost detection][b-detect] · [Discovery paths][b-deps] · [ROS environment][b-envmsg] |
| **A launcher finds the executable, then reports “Permission denied.”** | Check `test -x build/acsl_sim` and the mount’s execution policy. A regular file with execute permission removed passes the current presence tests. [GUI check][b-run] · [Wrapper check][b-wrapcheck] · [GA preflight][b-gacheck] |
| **The executable starts but cannot open the YAML or locate assets.** | Run `(cd build && ./acsl_sim)`. From that directory, `../config/`, `../chrono-assets/`, and `../sim-log/` point into the checkout. [Configuration path][b-bridge] · [Trajectory path][b-traj] · [Log path][b-logger] |

## Related reading

Return to [Technical Reference](Technical-Reference) or the [repository map](Repository-Folder-Map). Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for shared signal conventions. For control-law assumptions and their UAV interconnection, see [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) and [UAV Control System Architecture](UAV-Control-System-Architecture).

[b-tree]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/build
[b-src]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L244-L285
[b-run]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L265-L275
[b-stages]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1985-L1996
[b-engine]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1868-L1886
[b-installwiki]: How-to-Install-Chrono
[b-versions]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L103-L107
[b-env]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1064-L1088
[b-deps]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L103-L117
[b-gui]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L202-L227
[b-bridge]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-bridge/sim-bridge.hpp#L215-L220
[b-gains]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L105-L112
[b-traj]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectories/sim-traj-selection.hpp#L145-L156
[b-cmakebuild]: https://cmake.org/cmake/help/v3.31/manual/cmake.1.html#build-a-project
[b-ignore]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/build/.gitignore#L1-L6
[b-keep]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/build/.gitkeep
[b-wrapper]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L211-L224
[b-ga]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/sim_runner.py#L180-L192
[b-clean]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/simulator.py#L232-L262
[b-logger]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L52-L75
[b-setup]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1780-L1824
[b-upgen]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/CMakeLists.txt#L1004-L1010
[b-cache]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L86-L101
[b-link]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L296-L321
[b-min]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L33-L41
[b-upcomp]: https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/cmake/chrono-config.cmake.in#L254-L272
[b-includes]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L159-L218
[b-sys]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-system/sim-system.hpp#L199-L204
[b-shape]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/sim-quadm.hpp#L83-L89
[b-main]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-main/sim-main.cpp#L39-L60
[b-rosrun]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp#L54-L69
[b-gactx]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/context.py#L69-L78
[b-early]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L114-L131
[b-detect]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1577-L1588
[b-envmsg]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1093-L1102
[b-wrapcheck]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/wrapper.py#L245-L260
[b-gacheck]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/preflight.py#L150-L160
