# Libraries and lockstep interfaces reference

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Start with the related workflow](SIL-and-HIL-Simulations)

**Examined November 27, 2026 · simulator revision `1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56`.**

`libraries/` supplies the physics engine, external dependencies, ROS message definitions and CAD export tooling. It also contains placeholders for generated builds. The custom `acsl_lockstep_interfaces` package is the part that defines the simulator’s communication contract with the external ACSL flight stack.

This reference inventories **81,683 tracked entries: 81,672 ordinary files and 11 submodule pointers**. It covers dependency pins and the ACSL integration boundaries, including all six files in the custom interface package. Consult upstream documentation for the dependencies’ internal APIs.

## 1. Overview for a new user

| Location | Purpose | When a user encounters it |
|---|---|---|
| `libraries/chrono/` | Pinned Project Chrono source; the checked revision declares **9.0.1**. | Building or changing the physics engine. |
| `libraries/chrono-build/` | Local Chrono build directory. Git tracks only two placeholder/control files. | The installer builds the engine here; the application searches its `cmake/` package directory. |
| `libraries/chrono-ros-messages/` | ROS 2 workspace with three interface packages. | Building the custom services used by SIL/HIL and the two additional upstream interface packages. |
| `libraries/chrono-solidworks-plugin/` | Contains `Chrono_SolidWorks_v9.0.exe`. | Exporting CAD assemblies from SolidWorks. This is a separate authoring tool, not a simulator runtime executable. |
| `libraries/third-party/` | Bundled dependency distributions, pinned submodules and a VSG build placeholder. | Installation, compilation and the MATLAB trajectory generators. |

The simulator executable is built in the repository’s **top-level `build/`**. That is separate from `libraries/chrono-build/` and the ROS workspace’s generated `build/` and `install/` directories. A fresh repository has source and placeholders, not a prebuilt engine or generated ROS types.

Ordinary mission editing belongs in `config/` and `chrono-assets/`. Changes inside `libraries/` are normally dependency, engine, CAD-export or communication-interface work. Keep the repository revision and its submodule commits together when reproducing experiments.

Sources: [submodule definitions](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/.gitmodules), [engine package discovery](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L84-L117), [installer engine build paths](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1746-L1827), [pinned Chrono version](https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/CMakeLists.txt#L40-L46).

## 2. What is tracked

The following counts describe entries in the simulator Git tree. Each submodule contributes **one gitlink**, regardless of the size of its own repository. Generated local output is not included.

| Directory | Tracked entries | Storage and integration |
|---|---:|---|
| `chrono/` | 1 | Submodule; source for the local engine build. |
| `chrono-build/` | 2 | Build placeholder; generated engine artifacts are ignored. |
| `chrono-ros-messages/` | 9 | Six custom package files, one ignore file and two submodule pointers. |
| `chrono-solidworks-plugin/` | 1 | Windows installer binary for the separate CAD export workflow. |
| `third-party/CMake/` | 1 | Submodule; fallback CMake **3.28.3** source. |
| `third-party/boost/` | 1 | Submodule; version declaration **1.86.0**. The application may use another installed version satisfying its package search. |
| `third-party/blaze/` | 1 | Submodule; headers installed for the broader Chrono configuration. |
| `third-party/fkYAML/` | 1 | Submodule; **0.4.2**; C++ YAML reader. |
| `third-party/nlohmann-json/` | 1 | Submodule; **3.12.0**; JSON parsing. |
| `third-party/d99kris-rapidcsv/` | 1 | Submodule; CSV parsing. The exact commit is the version identifier used here. |
| `third-party/rncarpio-linterp/` | 1 | Submodule; multidimensional linear interpolation, used for one-dimensional time interpolation. |
| `third-party/yamlmatlab/` | 1 | Submodule; MATLAB YAML reading and writing. |
| `third-party/glew-2.1.0/` | 1,332 | Bundled GLEW **2.1.0** distribution; OpenGL extension loading. |
| `third-party/glfw-3.3.8/` | 371 | Bundled GLFW **3.3.8** distribution; OpenGL windows and input. |
| `third-party/glm-0.9.9.8/` | 1,514 | Bundled GLM **0.9.9.8** distribution; graphics mathematics headers. |
| `third-party/librealsense-2.53.1/` | 3,507 | Bundled Intel RealSense **2.53.1** SDK. Installed by the broader setup; no direct consumer was found in the simulator’s `include/` or `src/`. |
| `third-party/opencascade-7.4.0/` | 74,936 | Bundled CAD toolkit. Its version headers declare **7.4.0.beta**. |
| `third-party/vsg-build/` | 2 | Placeholder; the current installer builds VSG under `scripts/cache/vsg/`. |
| **Total** | **81,683** | **11 submodules and five bundled source distributions**, plus custom files and placeholders. |

Open CASCADE accounts for **91.74%** of these entries. Its distribution includes 29,293 files under `doc/`, 18,820 under `tests/`, 14,612 under `src/`, and 8,326 under `inc/`. These are upstream package contents; they should not become individual ACSL manual sections. Package purpose, provenance, installation and the ACSL integration are the useful documentation boundaries.

No tracked `CMakeCache.txt`, `cmake_install.cmake` or `compile_commands.json` was found anywhere under `libraries/`. GLEW’s tracked `build/` contains build-system source, including `build/cmake/CMakeLists.txt`; its name does not mean it is disposable generated output.

Version evidence is in the pinned upstream CMake files and the bundled version headers. GLM’s root CMake project reports `0.9.9`, while `glm/detail/setup.hpp` includes revision **8**. Use the header’s full version when identifying that snapshot.

## 3. How the simulator consumes the dependencies

### Direct application dependencies

| Dependency | Integration | Application use |
|---|---|---|
| Chrono core | `find_package(Chrono ...)`, exported includes and libraries | Bodies, joints, constraints, state extraction, stepping and collision support. |
| Chrono Irrlicht and VSG | Both required in root CMake; both visual-system headers included | The selected rendering backend. Disabling visualization at runtime does not remove these build requirements. |
| Boost | Installed package, minimum **1.71**, components `log`, `log_setup`, `system`, `filesystem`, `thread` | Logging and supporting facilities; controller code also uses header-based Odeint and mathematical utilities. |
| `rclcpp` | Required installed ROS 2 package | ACSL lockstep clients. It is a build dependency even when a mission uses MIL. |
| `acsl_lockstep_interfaces` | Required generated ROS package from the local workspace | C++ request/response types and ROS type support. |
| fkYAML | Local `single_include/` path | Simulator, physics and visualization YAML settings. |
| nlohmann JSON | Local `include/` path | Controller gains and polynomial trajectory data. |
| rapidcsv | Local `src/` include path | Sampled CSV trajectory columns. |
| linterp | Local `src/` include path | Interpolators used by the sampled trajectory module. |
| Eigen | Obtained through the Chrono include/dependency configuration; installer installs `libeigen3-dev` | Controller matrices and numerical helpers. There is no separate Eigen directory in `libraries/`. |

The four small C++ parsing/interpolation submodules are included directly from this checkout. They do not require four separate application library builds. In contrast, the Boost submodule is an installer source: the root application uses `find_package(Boost ...)`, so the checked-in Boost revision does not prove which installed Boost the compiler and linker actually select.

Sources: [CMake dependencies](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L103-L117), [direct include paths](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L164-L168), [link dependencies](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L307-L315), [helper headers](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/sim-helpers.hpp#L62-L90), [controller numerical headers](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-utilities/sim-control-base.hpp#L55-L66), [Eigen installation](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1213-L1214).

### Broader installation and offline tools

The installer requests seven Chrono modules: **CASCADE, IRRLICHT, MULTICORE, OPENGL, POSTPROCESS, VEHICLE and VSG**. The application’s explicit package request requires **Irrlicht and VSG**, with **PardisoMKL optional**. These are different layers: the installer provisions a broader engine than the application’s explicit module list. Do not describe every installed package as a direct dependency of every flight simulation.

Blaze supports the broader engine configuration; GLEW, GLFW and GLM support the OpenGL toolchain; Open CASCADE supports CAD functionality. The inspected application does not directly include their APIs. Librealsense is installed by the setup but no simulator runtime consumer was found. This inventory does not establish that any of them can safely be removed from the full supported installation.

The installer does **not** enable `ENABLE_MODULE_ROS`. At the pinned Chrono revision, that module defaults to OFF. ACSL’s lockstep client uses `rclcpp` and its own services directly, so the ROS workspace’s existence does not imply that the simulator uses `Chrono::ROS`. Neither `chrono_ros_interfaces` nor `px4_msgs` is requested by the application’s root CMake file or directly included by its source. Both are nevertheless built by the installer’s workspace-wide `colcon build`.

VSG has a separate installation route: sources are downloaded into `scripts/cache/vsg/download_vsg/`, builds go under `scripts/cache/vsg/build/`, and installation targets `/usr/local`. Its selected tags are assimp **v5.3.1**, VulkanSceneGraph **v1.1.4**, vsgXchange **v1.1.2**, vsgImGui **v0.6.0** and vsgExamples **v1.1.4**. These are installer tag selections, not additional gitlinks in `libraries/`. Record the actual installed versions selected by the build; presence checks alone do not establish version equivalence.

`yamlmatlab/` is separate from fkYAML: the minimum-jerk and vector-interpolation MATLAB generators add it to the MATLAB path. Editing it affects offline generation, whereas fkYAML supplies the C++ runtime reader. The SolidWorks installer is likewise an offline authoring tool. The simulator consumes the exported/processed model assets under `chrono-assets/`.

Sources: [installer module selection](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1805-L1816), [Chrono ROS default](https://github.com/projectchrono/chrono/blob/3c8778609d7569c39bcd71a5ebc92c7785c1f09b/src/chrono_ros/CMakeLists.txt#L7-L11), [ROS workspace build](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1678-L1702), [VSG versions and paths](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1318-L1329), [VSG build locations](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1447-L1458), [MATLAB polynomial tool](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/trajectory_generator.m#L53-L57), [MATLAB sampled tool](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/vector_interpolation_trajectory_generator.m#L61-L65).

## 4. The custom lockstep interface package

`libraries/chrono-ros-messages/src/acsl_lockstep_interfaces/` is an ordinary tracked directory, not a submodule. It has exactly six files: `CMakeLists.txt`, `package.xml` and four `.srv` definitions. Its package version is **0.0.1**; its wire-protocol constant is **3**. Those values serve different purposes and are not expected to be numerically equal.

The CMake file registers all four services with `rosidl_generate_interfaces`. The manifest declares `ament_cmake`, the ROS interface generators and the generated runtime support. The services use primitive types and arrays rather than imported geometry messages.

| Order and service | Request | Response | When it is used |
|---|---|---|---|
| 1. `Handshake.srv` | Protocol version, platform, controller, physics/controller step size | Acceptance, server protocol/platform/controller, rejection message | After all four service endpoints are discoverable. |
| 2. `Trajectory.srv` | Sample interval, total sample count, first sample index, eight flattened arrays | Acceptance and rejection message | Uploads the full reference in chunks before any controller step. |
| 3. `Step.srv` | Sequence, simulation time, measured state, eight current reference vectors | Success flag, echoed sequence, eight normalized motor commands | Once per lockstep evaluation. |
| 4. `Finish.srv` | Step count and final simulation time | Success flag and completed step count | At normal termination or the configured stop. |

The endpoint names are `/acsl_lockstep/handshake`, `/acsl_lockstep/trajectory`, `/acsl_lockstep/step` and `/acsl_lockstep/finish`. Discovery requires all four. A successful handshake is followed by the trajectory upload; it is not sufficient by itself to begin stepping.

### State and reference meanings

Step carries time in seconds, position in metres, velocity in metres per second, a scalar-first quaternion, Euler angles in radians, and body angular velocity `(p,q,r)` in radians per second. Position and velocity are taken from the simulator’s NED state. Attitude and body-rate representations depend on `mode.enable_biplane_frame_data`; configure the simulator and external controller to use the same choice. The handshake does not negotiate this frame setting. See [shared frame conventions](Coordinate-Frames-Units-and-Timing).

The following eight vectors occur in both Step and Trajectory:

| Field | Content and intended units |
|---|---|
| `ref_position` | NED position, m |
| `ref_velocity` | NED velocity, m/s |
| `ref_acceleration` | NED acceleration, m/s² |
| `ref_angle` | Roll, pitch, yaw, rad |
| `ref_angular_rate` | Euler-angle derivatives, rad/s |
| `ref_angular_rate_dot` | Euler-angle second derivatives, rad/s² |
| `ref_angular_velocity` | Body angular velocity, rad/s, as defined by the trajectory interface |
| `ref_angular_acceleration` | Body angular acceleration, rad/s², as defined by the trajectory interface |

Euler-angle derivatives and body angular velocity are distinct quantities. The implementation reads them from separate trajectory getters. Although the trajectory abstraction also has quaternion references and derivatives, these four service definitions do not transfer those reference channels. The quaternion in Step is the **measured state quaternion**.

For a chunk containing `k` samples, each of the eight trajectory arrays has `3k` values, ordered sample by sample. The client uses chunks of at most **1,000 samples**, corresponding to **192,000 bytes of reference floating-point values** before message metadata and transport overhead. It samples at `t_i = i·dt`, with `ceil(Tmax/dt)+1` samples; the last sample can lie slightly beyond `Tmax` when the horizon is not an integer multiple of `dt`.

The eight motor outputs are normalized commands, not forces in newtons. The bridge sends output index `i-1` to one-based actuator `i`, for the selected platform’s actual propeller count. An eight-entry service response does not imply eight physical rotors on every platform.

The client has a **2 s** timeout for a handshake, each trajectory chunk and Finish; Step uses **1 s**. The bridge retries a timed-out handshake up to three times. These limits and the service-discovery gate matter when documenting SIL/HIL startup and network delays.

Sources: [service definitions](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages/src/acsl_lockstep_interfaces/srv), [generated package](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages/src/acsl_lockstep_interfaces/CMakeLists.txt), [manifest](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages/src/acsl_lockstep_interfaces/package.xml), [endpoint creation and discovery](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp#L78-L140), [chunking](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-lockstep/sim-lockstep.cpp#L179-L229), [state/reference and motor dispatch](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L860-L903), [reference units](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectory.hpp#L59-L73), [timeouts](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-lockstep/sim-lockstep.hpp#L156-L161), [startup and sampling](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1450-L1493).

### Verified counterpart in the flight stack

The source contract requires the `.srv` files to remain byte-identical in the simulator and flight-stack repositories and requires a protocol-version increment when a definition changes.

| External checkout inspected | Result |
|---|---|
| Flight-stack `main`, `5e5c56ecbd4b367945ad0fa5152f8987d21d1bbb` | The complete returned tree has no `acsl_lockstep_interfaces` directory or `utils/start_lockstep.sh`. |
| Flight-stack `dev`, `e6613c16c789cdf87f6b1eb4624ffc35c133d11c` | All four service files are present and **byte-identical** to the simulator at the pinned revision. The server and launcher are also present. |

This establishes the matching interface revision. It does not certify controller equivalence, ROS interoperability, successful compilation or SIL/HIL execution. Use the recorded pair for schema matching; record separate build and execution evidence for any pair used in an experiment.

Sources: [matching dev package](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/e6613c16c789cdf87f6b1eb4624ffc35c133d11c/src/acsl_lockstep_interfaces/package.xml), [dev server](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/e6613c16c789cdf87f6b1eb4624ffc35c133d11c/src/acsl_flight/src/lockstep/lockstep_node.cpp), [dev launcher](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/e6613c16c789cdf87f6b1eb4624ffc35c133d11c/utils/start_lockstep.sh), [simulator SIL/HIL instructions](SIL-and-HIL-Simulations).

## 5. Build and maintenance workflow for developers

On a fresh full checkout, initialize the pinned dependency commits before installing or building:

```bash
git submodule update --init --recursive
git submodule status --recursive
```

The recursive step also covers nested dependencies such as Boost’s component repositories. The `branch = master` entry for linterp does not supersede the recorded gitlink during an ordinary submodule update. A deliberate remote-tracking update is a dependency change and should be reviewed and recorded as such.

The existing installer first provisions selected dependencies, then builds the ROS workspace, then configures and builds Chrono. The application build is a later step. For documentation, distinguish these outputs explicitly:

| Build | Inputs | Generated result |
|---|---|---|
| ROS interfaces | Base ROS environment and `chrono-ros-messages/src/` | Workspace `build/`, `install/`, `log/`; generated service headers and shared type-support libraries. |
| Chrono engine | Pinned `chrono/`, installed dependencies and installer module selections | `libraries/chrono-build/`, including its CMake package and engine libraries. |
| ACSL application | `include/`, `src/`, the engine package, Boost, ROS and generated ACSL services | Top-level `build/acsl_sim`. |

The installer maps Ubuntu **22.04 → Humble** and **24.04 → Jazzy**. Its ROS build sources the selected base distribution. Root application configuration still needs that base ROS installation discoverable. The application adds the local ACSL interface package prefix explicitly; its runtime configuration also points to that package’s library directory. Those mechanisms do not replace the base ROS installation or make the whole repository relocatable without rebuilding.

For a prepared installation, the generator-independent application commands are:

```bash
# Run from the repository root after activating the appropriate base ROS environment.
cmake -S . -B build
cmake --build build --target acsl_sim --parallel
```

Build the explicit `acsl_sim` target and verify the resulting executable. Configuration success alone does not demonstrate a usable simulator. The application uses C++17 facilities, so verify the selected compiler standard. Also check the actual CMake version against the chosen dependency source-build route: selected bundled scripts request policy compatibility older than CMake 4 permits by default. The repository’s fallback CMake source is 3.28.3. These commands describe the source-defined interface; a complete dependency build and simulator run are separate validation steps.

The default ROS build is an isolated colcon installation. The application assumes `install/acsl_lockstep_interfaces/` both in its package prefix and in the type-support library path. A merged installation or relocated interface workspace requires coordinated CMake changes; it is not the layout used by the current installer.

When changing a service, edit both repositories, increment `PROTOCOL_VERSION` in both Handshake definitions, compare all four `.srv` files, rebuild both interface packages and their consumers, and check rejection of an incompatible peer. Record the body-frame convention, units, motor order and permitted array sizes alongside the schemas. Generate no C++ service headers by hand.

For dependency upgrades, retain the original commit/archive identity, identify local changes, and record the actual installed versions selected by the build. The various third-party packages carry their own notices; the root simulator license is not a package-by-package dependency manifest.

Sources: [OS mapping](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L105-L107), [workspace build](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L1678-L1702), [application prefix](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L107-L112), [runtime library path](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L297-L320), [service synchronization rule](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/libraries/chrono-ros-messages/src/acsl_lockstep_interfaces/package.xml#L6-L8).

## Appendix A. Exact submodule pins

| Path | Exact pinned commit |
|---|---|
| `libraries/chrono` | `3c8778609d7569c39bcd71a5ebc92c7785c1f09b` |
| `libraries/chrono-ros-messages/src/chrono_ros_interfaces` | `192169c4e6cb22fd281c8631f8365c9ee1d41aec` |
| `libraries/chrono-ros-messages/src/px4_msgs` | `f004689a99536c55c1e159a19ba1b39b1ccc268e` |
| `libraries/third-party/CMake` | `5e984bb35232116a54de7db39788cb162ca7c263` |
| `libraries/third-party/blaze` | `3156507a4b7a6a9cd413ef87df0a0aa2b1c697d9` |
| `libraries/third-party/boost` | `65c1319bb92fe7a9a4abd588eff5818d9c2bccf9` |
| `libraries/third-party/d99kris-rapidcsv` | `8b70667db5d1472fd834f1b0261ee34050c292bf` |
| `libraries/third-party/fkYAML` | `721edb3e1a817e527fd9e1e18a3bea300822522e` |
| `libraries/third-party/nlohmann-json` | `60b39ce2d7bb97260a29f07f28a2fd33a040d9b6` |
| `libraries/third-party/rncarpio-linterp` | `c829991cfc51e01b8e950ea363fdc99ee5f51b34` |
| `libraries/third-party/yamlmatlab` | `85445c709e50802e02181a4758f8c987c6ec967c` |

The version labels above describe the inspected source declarations, not necessarily a clean release tag or the system installation ultimately selected by CMake.

## Appendix B. Matching interface checksums

These SHA-256 values apply to both the simulator and the recorded flight-stack `dev` checkout.

| Service file | Bytes | SHA-256 |
|---|---:|---|
| `Handshake.srv` | 1,256 | `09e101e3138f694247143d3239fa824d70160dd313ef8d3b85f5998d9e1a3371` |
| `Step.srv` | 1,728 | `08508b528e89187a92c06083d11ac9298a792c4dc2a2c88dc019f3dbd82eeb47` |
| `Trajectory.srv` | 1,219 | `8d070edf339e40200f4faaca5c8f8ed9e8970cb38161e2cc7fac22356ed39d9b` |
| `Finish.srv` | 597 | `9b2fc0e1935dd5ff5c42e256ca638b7c7ec74de93787dc5c5a4b39637f52a462` |

## Related reading

Return to [Technical Reference](Technical-Reference) or the [repository map](Repository-Folder-Map). Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for shared signal conventions. For control-law assumptions and their UAV interconnection, see [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) and [UAV Control System Architecture](UAV-Control-System-Architecture).


