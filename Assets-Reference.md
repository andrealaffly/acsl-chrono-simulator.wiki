# Assets reference

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Start with the related workflow](Trajectory-Modules)

`config/sim-config.yaml` selects a platform, controller and reference trajectory. `chrono-assets/` supplies the mesh files, controller gains and reference data those selections use. The same directory also holds the SolidWorks exports used when developing the platforms and two images used by the Python tools. This guide covers the 122 tracked files at commit `1d7f4ce50a54`, the revision used for the folder map and configuration guide. [Asset tree][atree] · [Active configuration][cfgfull]

The examples on this page trace the checked-in settings and source at the stated revision. Confirm a successful build and the expected completed run on your setup; the example descriptions do not report an end-to-end flight validation.

## 1. Using the supplied assets

| Directory | Tracked files | What a user will find |
|---|---:|---|
| `models/` | 29 | Four platform folders containing 12 Wavefront OBJ meshes, four material libraries, four Blender projects, four SolidWorks C++/header pairs and an X8 mass-properties report. |
| `parameters/` | 20 | One active gains JSON for each of 16 platform–controller pairs and four alternatives for the medium quadrotor's geometric MRAC. |
| `trajectories/` | 71 | 68 minimum-jerk polynomial JSON files and one sampled CSV reference. Each of the two directories also tracks an empty `.gitkeep`. |
| `sim-assets/` | 2 | The control-panel and installer logo, plus the installer's animated progress image. |

### Follow the default run from configuration to disk

| Selection in the Default mission | File the simulator uses, relative to `chrono-assets/` |
|---|---|
| Medium quadrotor, `platform.quadm` | `models/medianoQuad/medianoQuad_shapes/chassis.obj` and `prop.obj` in the same directory |
| Nonlinear model predictive control, `controller.quadm.nmpc` | `parameters/quadm/NMPC/gains_NMPC.json` |
| Polynomial reference, `poly.filename: bean_trajectory_modified0p8` | `trajectories/minjerkpoly/bean_trajectory_modified0p8.json` |

The selected JSON describes ten waypoints in north–east–down (NED) coordinates. Its last waypoint is at `(0, 0, −1)` m at 28.8 s. The file requests 7 s of hover. The module adds 4 s of landing and a 2 s post-landing buffer, giving **41.8 s of nominal simulated time**. The identically named MATLAB output requests 15 s of hover. Copying that file over the runtime asset would extend the same mission to **49.8 s**. [Platform constructor][quadheader] · [Controller reader][nmpc] · [Runtime JSON][beanrun] · [MATLAB output][beangen] · [Timing code][polyinit]

**To change the reference**, open **Settings → Simulator** and enable one trajectory module. Choose a filename stem, save `sim-config.yaml`, and start a new run. For a hand edit, leave both YAML sections present. Use `poly.enabled: true`, `interp.enabled: false` and `poly.filetype: json` for polynomial references. Reverse the enabled flags and set `interp.filetype: csv` for sampled references. The readers use paths beginning with `../chrono-assets/`. For a direct launch of a built simulator from the repository root, use `(cd build && ./acsl_sim)`. [YAML selection][cfgtrj] · [Path construction][selector] · [Settings chooser][chooser]

| Reference to try | What it requests |
|---|---|
| `poly / takeoff_1meter` | Two waypoints from the origin to `(0, 0, −1)` m in 4 s, followed by 10 s of hover. With the landing and buffer, the nominal run lasts 20 s. |
| `poly / rollercoaster_trajectory1p2` | The saved X8 geometric MRAC mission's reference. It has 18 waypoints. The last is at 20.16 s, followed by 2 s of hover, landing and buffer. |
| `interp / temp` | The shipped CSV. It starts at the origin, rises to 1 m above the NED origin and finishes at `(10, 0, −1)` m at 24 s. The module takes its end time directly from the CSV. Include any desired landing in the samples. |

The polynomial collection also includes bank, bean, biplane, diving, `fto`, tailsitter and transition cases. In the MATLAB generator, an `alpha_factor` scales the cumulative segment times. The writer encodes its decimal point as `p` in generated names. To reproduce a run, take the actual times from the selected file. [Takeoff asset][take] · [X8 reference][roller] · [CSV example][temp] · [Generator time scaling][timescale] · [Filename convention][polywriter]

**To change controller gains**, select the platform and controller on **Settings → Simulator**, then open **Settings → Gains**. **Save Gains** writes the controller's active JSON. A named mission preserves the configuration selections. For a reproducible experiment, keep the exact trajectory file or its commit and retain the controller log's `<CONTROLLER>/params/gains_<CONTROLLER>.json`. A saved mission alone cannot recover an earlier edit to either asset. [Gains editor][editor] · [Mission save][missions] · [Gains log][gainlog]

## 2. Editing and extending the assets

### Airframes and mesh conventions

| Platform key | Shapes directory relative to `models/` | Runtime mesh use |
|---|---|---|
| `quadm` | `medianoQuad/medianoQuad_shapes/` | `chassis.obj` and one `prop.obj` reused for four propellers |
| `qrbp` | `qrbp/qrbp_shapes/` | `chassis.obj` and one `prop.obj` reused for four propellers |
| `tailsitter` | `tailsitter/tailsitter_shapes/` | `chassis.obj` and one `propeller.obj` reused for four propellers. The constructor leaves the payload disabled. Its optional payload routine uses `box.obj` for both display and contact. The separate `box_collision.obj` is unused on that path. |
| `x8` | `x8/X8_shapes/` | `chassis.obj` and one `prop.obj` reused for eight propellers. The constructor attaches the box payload and selects `box.obj` for display and `box_collision.obj` for contact. Those two X8 files are byte-identical at this revision. |

**Changing the appearance.** Git LFS manages all 12 OBJ files. In a clone that has only small text pointers, run `git lfs install --local` and `git lfs pull` from the repository root. A pointer begins with `version https://git-lfs.github.com/spec/v1`. Each of the four chassis meshes names its adjacent `chassis.mtl`. Edit the corresponding `chassis.blend` if needed, preserve the mesh's frame, scale and origin, and export the OBJ with its material library. The shared UAV code opens chassis and propeller meshes during body construction, including headless runs. [LFS rule][lfs] · [Chassis loader][chload] · [Propeller loader][propload] · [Tailsitter payload][tailbox] · [X8 payload][x8box]

**Changing the physics.** The SolidWorks `.cpp` and `.h` files under `models/` are reference exports. CMake compiles the implementations under `src/sim-uav/sim-platforms/`. Change the compiled platform's mass, inertia, center-of-mass frame, collision primitives or motor placement when revising the physical model. The platform constructor selects the shapes directory, and the shared UAV code attaches the visual mesh and collision geometry separately. On X8 the additional text file records SolidWorks mass properties for two assemblies. It can be used to cross-check model values. A new platform also needs entries in the platform/controller registries and build list. [Compiled source list][buildsrc] · [Quadrotor implementation][quadimpl] · [X8 measurement report][x8mass] · [Platform registry][preg] · [Controller registry][creg]

### Controller parameters

Use the exact path `parameters/<platform>/<CONTROLLER>/gains_<CONTROLLER>.json`. The controller key from YAML uses lowercase and underscores. The directory and filename use the uppercase spelling. The C++ reader for the selected controller determines the available fields and matrix dimensions. [Registry][creg] · [Gain directories][paramtree] · [GUI path construction][gpath]

| Platform | Active controller directories |
|---|---|
| `qrbp` | `PID_OMEGA`, `PID_QUATERNION`, `PID_GEOMETRIC`, `MRAC_OMEGA`, `MRAC_GEOMETRIC`, `MRAC_OBSERVER`, `MRAC_LONG_LAT` |
| `quadm` | `MRAC_OMEGA`, `MRAC_GEOMETRIC`, `MRAC_GEOMETRIC_NA_EBCI`, `NMPC`, `NMPC_HYBRID` |
| `tailsitter` | `MRAC_GEOMETRIC`, `MRAC_HYBRID` |
| `x8` | `MRAC_OMEGA`, `MRAC_GEOMETRIC` |

For a matrix read by `jsonToScaledMatrixXd`, the effective matrix is `scaling_coef × matrix`. For example, the default NMPC file stores `COST.Q_diagonal` and `COST.Qf_diagonal` as 1 × 12 rows with identical entries. Their respective scale factors of 1 and 10 give a terminal diagonal ten times the stage diagonal. The C++ reader turns these rows into diagonal matrices. Adaptive controllers also carry gains for adaptation and robustification, plus filters, observers or differentiators where their own implementation uses them. For QRBP MRAC implementations that read a 12 × 12 rotational adaptation block, only that consumed block affects the controller. Check the reader’s dimensions before selecting entries to tune. [NMPC file][nfile] · [NMPC reader][nmpc] · [Matrix reader][scaled] · [QRBP data][qrggain] · [QRBP reader][qrgread]

Within `quadm/MRAC_GEOMETRIC/`, the alternatives end in `_detuned_0`, `_detuned_1`, `_detuned_2` and `_tuned_base`. The last is byte-identical to the active file at this commit. To evaluate an alternative, retain the current active file and put a copy of the selected variant at the canonical filename before launching. During genetic-algorithm tuning, the tuner snapshots the baseline, temporarily writes candidates to that same canonical file, and restores the baseline during normal cleanup. After an interruption, preserve the original snapshot and recovery record and verify the active gains before starting another experiment. The session's selected result can be saved separately under `ga_tuned/`. [Variants][variants] · [Tuner storage][gastore]

### Polynomial JSON format

| Field | Interpretation |
|---|---|
| `waypoints` | Three rows containing the north, east and down coordinates in metres. Column *i* contains waypoint *i*. The reader loads this array. It evaluates the coefficient rows to produce the flight reference. |
| `waypoint_times` | One absolute time in seconds per waypoint. All supplied time vectors start at zero and increase strictly. |
| `piecewise_polynomial_coefficients` | Three consecutive rows per segment in x, y, z order. Each shipped row has eight coefficients, ordered from the highest power down to the constant. Evaluate at local time τ = t − tᵢ. The module differentiates the rows for velocity, acceleration and jerk. |
| `hover_time.seconds` | Time to hold after the last flight segment. The module then uses its built-in vertical landing profile. |

For *N* waypoints, the coefficient matrix in the shipped format has `3(N−1)` rows. To change a path, edit the generator input under `matlab-scripts/min-jerk-poly/`, run `trajectory_generator.m` from that directory with `codebase: cpp`, and copy the resulting JSON from `output/cpp/<case>/` to `chrono-assets/trajectories/minjerkpoly/`. Editing just the waypoint coordinates leaves the evaluated polynomial path unchanged. The MATLAB preview supports `set_yaw_zero`. The exported JSON omits that flag. The C++ module derives yaw from horizontal velocity and holds the previous yaw near zero speed or after the last waypoint. [MATLAB generator][polygen] · [MATLAB export][polyexport] · [Coefficient unpacking][coeff] · [Segment clock][clock] · [Yaw computation][yaw]

**Check the final height before using a polynomial reference.** The built-in landing profile starts at NED z = −1 m and ends at z = 0 over 4 s. It holds the previous horizontal position. Of 68 assets, 27 have a terminal z of −1 m and 41 end at another height. For example, `fto0p322` finishes at −0.8 m, so entering the landing profile commands a height increase of about 0.2 m before descent. `biplane_traj0p4` finishes at −1.2 m, producing a step of the opposite sign. These are changes in the commanded reference. [Landing constants][landingconst] · [Hover and landing branches][landcode] · [FTO example][fto] · [Biplane example][biplane]

### Sampled CSV format

The interpolation reader looks up 37 columns by name. Keep one header row and one finite numeric row per sample, with strictly increasing time. The module interpolates each channel independently and uses the largest recorded time as its end time. The shipped `temp.csv` has 397 samples over 24 s, with identity orientation throughout. [CSV file][temp] · [Reader and interpolators][interp] · [Trajectory interface and units][trunits]

| Quantity | Exact column names or expansion | Units |
|---|---|---|
| Time | `time` | s |
| NED position, velocity, acceleration | `pos_x/y/z`, `vel_x/y/z`, `acc_x/y/z` | m, m/s, m/s² |
| Euler angles | `euler_roll`, `euler_pitch`, `euler_yaw` | rad |
| Euler rates and accelerations | `euler_rate_r/p/y`, `euler_acc_r/p/y` | rad/s, rad/s² |
| Quaternion, first and second derivatives | `quat_w/x/y/z`, `quat_rate_w/x/y/z`, `quat_acc_w/x/y/z` | dimensionless, 1/s, 1/s² |
| Angular velocity and acceleration | `ang_vel_x/y/z`, `ang_acc_x/y/z` | rad/s, rad/s² |

Here `pos_x/y/z` expands to the three columns `pos_x`, `pos_y` and `pos_z`, and the other slash-separated entries follow the same rule. To generate a new CSV, use `matlab-scripts/lvi-trajectory/vector_interpolation_trajectory_generator.m` from its own directory, then copy `output/<name>/<name>.csv` into `chrono-assets/trajectories/interpolation/`. The runtime `temp.csv` is byte-identical to its MATLAB output. Only this CSV is installed in the runtime directory. [MATLAB entry point][csvgen] · [Exporter][csvexport]

**Validate every generated CSV before use.** Check translational derivative consistency at the initial sample, segment joins, and intermediate times, including when attitude is constant. For changing attitude, also verify Euler component order, Euler derivatives, quaternion norm and derivatives, and angular-rate frames against the channels actually consumed by the selected controller. The shipped constant-attitude example does not validate these channels for general rotations. The external flight stack receives the position, velocity, acceleration, Euler, and angular-velocity/acceleration fields; quaternion reference channels are not uploaded. See the [MATLAB LVI workflow](MATLAB-Tools-Reference#3-generate-a-sampled-pose-trajectory-with-lvi) and [shared conventions](Coordinate-Frames-Units-and-Timing). [MATLAB computation][rotmat] · [MATLAB axis order][mw] · [CSV column assignments][csvexport] · [C++ assignments][qassign] · [Lockstep fields][lockupload]

### Interface artwork

The installer and GUI both open `acsl_sim_logo.jpeg`. Its contents are a 2048 × 520 RGBA PNG. The installer also reads individual frames from `progress.gif`, an 800 × 600 GIF. If renaming the logo to match its format, update both Python paths together. [Artwork][media] · [Installer][installpic] · [Control panel][logo]

## Related reading

Return to [Technical Reference](Technical-Reference) or the [repository map](Repository-Folder-Map). Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for shared signal conventions. For control-law assumptions and their UAV interconnection, see [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) and [UAV Control System Architecture](UAV-Control-System-Architecture).

[atree]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets
[cfgfull]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml
[quadheader]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-quadm/sim-quadm.hpp#L80-L99
[nmpc]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/controllers/nmpc/nmpc-quadm.cpp#L74-L109
[beanrun]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/bean_trajectory_modified0p8.json
[beangen]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/output/cpp/bean_trajectory_modified0p8/bean_trajectory_modified0p8.json
[polyinit]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L297-L319
[cfgtrj]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml#L207-L221
[selector]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectories/sim-traj-selection.hpp#L111-L156
[chooser]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L146-L158
[take]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/takeoff_1meter.json
[roller]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/rollercoaster_trajectory1p2.json
[temp]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/interpolation/temp.csv
[timescale]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/functions/read_input.m#L71-L89
[polywriter]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/functions/structToJSONcpp.m
[editor]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/gains_view.py#L357-L378
[missions]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/pages/settings.py#L688-L750
[gainlog]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-logger.cpp#L498-L520
[lfs]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/.gitattributes
[chload]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L313-L352
[propload]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-uav.tpp#L637-L681
[tailbox]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp#L677-L712
[x8box]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/sim-x8.cpp#L910-L945
[buildsrc]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/CMakeLists.txt#L250-L282
[quadimpl]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/sim-quadm.cpp#L57-L107
[x8mass]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/models/x8/Inferred_Properties_Meassure_Tool.txt
[preg]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-platforms.hpp
[creg]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-uav/sim-platforms/sim-controllers.hpp
[paramtree]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters
[gpath]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/gains_view.py#L79-L82
[nfile]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/quadm/NMPC/gains_NMPC.json
[scaled]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-utilities/sim-helpers.cpp#L675-L687
[qrggain]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json#L174-L210
[qrgread]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-geometric/mrac-geometric-qrbp.cpp#L89-L96
[variants]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/parameters/quadm/MRAC_GEOMETRIC
[gastore]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/python-modules/ga/gains_store.py#L180-L223
[polygen]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/trajectory_generator.m#L59-L78
[polyexport]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/trajectory_generator.m#L168-L179
[coeff]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L49-L103
[clock]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L119-L135
[yaw]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L207-L247
[landingconst]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.hpp#L115-L166
[landcode]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L359-L409
[fto]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/fto0p322.json
[biplane]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/trajectories/minjerkpoly/biplane_traj0p4.json
[interp]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/vector-interpolation/vector-interpolation-trajectory.cpp#L48-L161
[trunits]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/include/sim-trajectory/sim-trajectory.hpp#L100-L182
[csvgen]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/vector_interpolation_trajectory_generator.m
[csvexport]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/functions/export_ref_traj_and_yaml.m#L59-L112
[rotmat]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/functions/compute_trajectory.m#L115-L125
[mw]: https://www.mathworks.com/help/robotics/ref/rotm2eul.html
[qassign]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/vector-interpolation/vector-interpolation-trajectory.cpp#L140-L144
[lockupload]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-bridge/sim-bridge.cpp#L1470-L1489
[media]: https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/chrono-assets/sim-assets
[installpic]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/installer.py#L101-L105
[logo]: https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/scripts/acsl_gui/shell.py#L92-L104
