# MATLAB engineering tools reference

> **Technical Reference** · [All detailed guides](Technical-Reference) · [Start with the related workflow](Trajectory-Modules)

This reference describes the offline tools and the contracts their outputs must satisfy.

Source snapshot: commit `1d7f4ce50a54`. The procedures below follow the checked-in scripts and data; they are not a record of a completed MATLAB/CVX run or simulator flight.

## 1. Introductory overview

`matlab-scripts/` is the simulator’s collection of **offline engineering tools**. It prepares trajectories, motor models, observer/differentiator parameters, and symbolic regressors. It does not run the Chrono simulation, compile the application, or analyze simulation logs. Existing C++ simulations can use their installed inputs without executing these scripts.

The folder contains 176 tracked entries in six groups. There are 35 ordinary MATLAB source files, one MATLAB live script, a two-page mathematical note, six workbooks, and archived outputs. An entry count is not a count of independently maintained algorithms.

| Subfolder | Tracked entries | Main purpose | Principal result |
|---|---:|---|---|
| `min-jerk-poly/` | 134 | Generate smooth position references through timed waypoints; preview heading | C++ polynomial JSON and its input YAML; alternatively a separate MATLAB-format CSV |
| `lvi-trajectory/` | 13 | Generate sampled position and attitude references between poses | A 37-column CSV and its input YAML |
| `motor-thrust-polynomial/` | 13 | Fit thrust, inverse-thrust, and motor-speed polynomials from workbooks | Calibration JSON and diagnostic plots |
| `adaptive-observer-tuner/` | 12 | Prepare a translational observer and a rotational differentiator | `observer_config.json`, `differentiator_config.json` |
| `adaptive-differentiator-mu-tran-tuner/` | 2 | Prepare a differentiator for the translational control input | A separate `differentiator_config.json` |
| `regressor-vector-computation/` | 2 | Derive and check tailsitter uncertainty regressors symbolically | Displayed symbolic expressions; no automatic C++ export |

### 1.1 Where outputs go

| Tool output | How it reaches a simulation |
|---|---|
| Minimum-jerk JSON | Copy the selected JSON to `chrono-assets/trajectories/minjerkpoly/`, then select it using `poly` in `config/sim-config.yaml`. |
| LVI CSV | Copy the CSV to `chrono-assets/trajectories/interpolation/`, then select it using `interp`. |
| Observer/differentiator JSON | Transfer the appropriate block into the target controller’s existing gains JSON under `chrono-assets/parameters/`; these small files are not complete controller configurations. |
| Motor calibration JSON | Use it to review/update the hardcoded polynomial vectors and constants in the relevant platform’s `Configure…Motors()` implementation; rebuilding is required after a C++ change. No runtime calibration-JSON loader was found in this revision. |
| Symbolic regressors | Transfer the reviewed expressions into the controller implementation and verify numerical agreement; rebuilding is required. |

Generating a file does **not** install or select it. Re-running a script with the same name can overwrite its local output. Do not replace a complete controller gains file with an `OBSERVER`-only or `DIFFERENTIATOR`-only file.

### 1.2 Working directory and dependencies

Run each entry script with its **own subfolder as MATLAB’s current folder**. Relative `functions/`, `data/`, `input/`, and `output/` paths depend on this. The control-input differentiator also imports helpers from `../adaptive-observer-tuner/functions/`. The entry scripts clear the MATLAB workspace and close figures.

| Tool family | Dependencies visible in the code |
|---|---|
| Polynomial trajectory | `minjerkpolytraj`; the script names UAV Toolbox. Confirm that this function is available in the installed MATLAB release/toolbox set. It is also documented under Robotics System Toolbox. |
| LVI trajectory | Robotics System Toolbox functions including `transformtraj`, `eul2tform`, `rotm2quat`, and `rotm2eul`. |
| Both trajectory generators | The `yamlmatlab` Git submodule at `libraries/third-party/yamlmatlab/`; its `yaml.ReadYaml` must resolve. |
| Observer/differentiator tuning | Control System Toolbox functions `ctrb`, `obsv`, and `lyap`; a separately installed and configured CVX with an SDP-capable solver. The scripts do not install CVX. |
| Motor calibration | MATLAB workbook/table, polynomial-fitting, plotting, and JSON functions. No Curve Fitting Toolbox API is called. |
| Regressor notebook | Symbolic Math Toolbox. |

Useful preflight checks are `which minjerkpolytraj`, `which transformtraj`, `which yaml.ReadYaml`, `which lyap`, and `which cvx_begin`, as applicable. There is no tested common minimum MATLAB release or complete setup guide in this folder. Octave compatibility has not been established for these workflows.

Sources: [trajectory_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/trajectory_generator.m#L44-L186) · [vector_interpolation_trajectory_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/vector_interpolation_trajectory_generator.m#L47-L188) · [adaptive_translational_observer_parameter_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-observer-tuner/adaptive_translational_observer_parameter_generator.m#L49-L185) · [adaptive_translational_control_input_differentiator_parameter_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-differentiator-mu-tran-tuner/adaptive_translational_control_input_differentiator_parameter_generator.m#L49-L184) · [.gitmodules](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/.gitmodules). Function references: [minimum-jerk trajectories](https://www.mathworks.com/help/robotics/ref/minjerkpolytraj.html), [transform trajectories](https://www.mathworks.com/help/robotics/ref/transformtraj.html), [CVX solver requirements and results](https://cvxr.com/cvx/doc/solver.html).

## 2. Generate a minimum-jerk reference

Entry point: `min-jerk-poly/trajectory_generator.m`.

1. Edit `min-jerk-poly/input/datafile.yaml`.
2. Make `min-jerk-poly/` the current folder and run `trajectory_generator`.
3. Review position, velocity, acceleration, heading, and heading derivatives in the two previews.
4. Inspect `output/cpp/<name><alpha-token>/<name><alpha-token>.json` and the saved YAML.
5. Copy the chosen JSON to the runtime trajectory directory and select its basename in `poly.filename` with `poly.filetype: json`. Enable `poly` and disable `interp`.

For example, the checked-in input has `name: faster_bank_traj` and `alpha_factor: 0.8`, so its output basename is `faster_bank_traj0p8`. An integer-valued factor is rendered with a `p0` suffix. The script builds this filename automatically; changing the YAML name changes the destination.

| YAML field | Actual meaning |
|---|---|
| `name` | Output-name prefix. |
| `codebase` | Exact string `cpp` requests JSON; `matlab` requests the separate MATLAB CSV format. Other values match neither export branch. |
| `alpha_factor` | Multiplies cumulative waypoint times. A smaller positive value compresses the motion in time. It does not scale the separately stored hover duration. |
| `numsamples` | Number of samples returned by `minjerkpolytraj` for its initial sampled trajectory/preview. It is not the number of polynomial segments or the C++ integration rate. |
| `tstep` | Step used to re-evaluate the polynomial for the heading preview and MATLAB CSV. It is independent of `solver.StepSize`. A colon grid need not include the exact terminal time unless the interval is divisible by this step. |
| `hover_time` | Seconds exported as `hover_time.seconds`; used by the C++ phase logic after the polynomial path. |
| `set_yaw_zero` | Selects zero heading in the MATLAB preview/CSV. This policy is not exported to the C++ JSON. |
| `waypoints` | Position records `x,y,z` and incremental time `time`. Use the simulator’s NED position convention: z is positive down. |

Times are accumulated as

$$
t_i=\alpha\sum_{j=1}^{i}\Delta t_j.
$$

Use zero for the first waypoint time and positive durations thereafter. Each later `time` describes travel **to that waypoint from the previous one**. It is not an absolute arrival time. For fixed geometry and uniformly scaled times, compression increases velocity, acceleration, and jerk; inspect those demands before using a faster reference.

### 2.1 File format and computation

`read_input` builds a 3×N waypoint matrix and the accumulated times. `minjerkpolytraj` produces the piecewise polynomial. In all 58 archived JSONs the coefficient array has 3(N−1) rows and eight columns: one degree-seven polynomial per coordinate per segment. The interleaved row order is x₁,y₁,z₁,x₂,y₂,z₂,…, with descending powers of **segment-local time**. The helper functions deinterleave and differentiate these rows for evaluation and heading calculations.

The C++ JSON contract contains:

```text
hover_time.seconds
waypoints
waypoint_times
piecewise_polynomial_coefficients
```

The runtime evaluates the polynomial itself; it does not load the plotted samples. The exported YAML is a generation record, not an additional runtime trajectory input. The polynomial preview covers the polynomial time interval and does not demonstrate the C++ hover/landing sequence.

Heading is derived from horizontal velocity using `atan2(v_y,v_x)` unless held at zero. Check the runtime heading policy at low speed, segment joins, hover, and landing. The MATLAB preview covers only the polynomial interval; evaluate the C++ reference over every phase and over the future times queried by NMPC. See [Trajectory Modules](Trajectory-Modules).

### 2.2 Keep generated and installed assets distinct

The archived generator output and installed runtime assets can have different hover times or coefficients even when their filenames match. Preserve the exact selected file with each experiment and validate its required keys, finite coefficients, dimensions, increasing waypoint times, and continuity at joins before installing it.

The `codebase: matlab` export is a **27-column CSV** for the MATLAB workflow. Runtime interpolation requires the separate **37-column LVI CSV** described below. The polynomial simulator reads the C++ JSON directly.

Sources: [read_input.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/functions/read_input.m#L58-L89) · [trajectory_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/trajectory_generator.m#L44-L186) · [structToJSONcpp.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/functions/structToJSONcpp.m#L45-L97) · [output_for_matlab.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/min-jerk-poly/functions/output_for_matlab.m#L164-L224) · [piecewise-polynomial-trajectory.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-trajectory/sim-trajectories/piecewise-polynomial/piecewise-polynomial-trajectory.cpp#L285-L310) · [sim-config.yaml](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/config/sim-config.yaml#L205-L221).

## 3. Generate a sampled pose trajectory with LVI

Entry point: `lvi-trajectory/vector_interpolation_trajectory_generator.m`. Edit `input/datafile.yaml`, run from this folder, inspect the plots, and find `output/<name>/<name>.csv` plus `<name>.yaml`. The parsed `codebase` field is not used to choose an export format or output folder in this tool. The checked-in value `matlab` therefore still produces the LVI CSV.

Each waypoint includes `x,y,z,phi,theta,psi,time`. Positions use NED and metres. Input Euler angles are **degrees**: `process_input_file` converts them to radians and constructs ZYX rotations from `[psi,theta,phi]`. The exported angular quantities are in radians, rad/s, or rad/s². Times are cumulative increments, as for the polynomial tool, but there is no alpha factor. Each increment contributes to that waypoint’s arrival time; use zero for the first waypoint and positive durations thereafter.

`compute_trajectory` calls `transformtraj` separately for consecutive poses, with 100 samples per segment and default linear time scaling. It retains 99 samples per segment and prepends the initial pose, giving `1+99(N−1)` rows. This is **not a fixed 100 Hz sampling rate**. The shipped five-waypoint `temp` example has 397 rows and lasts 24 s, with segment-dependent sample spacing.

| CSV columns | Count | Meaning/limitation |
|---|---:|---|
| `time` | 1 | Seconds; strictly increasing in the two shipped LVI CSVs. |
| `pos_*`, `vel_*`, `acc_*` | 9 | Translational position and derivatives. Check their consistency at startup, segment joins, and intermediate times, including for constant-attitude paths. |
| `euler_roll,pitch,yaw` and Euler rate/acceleration groups | 9 | Angular coordinates and derivatives. Verify roll/pitch/yaw ordering and provide physically consistent derivatives for a changing attitude. |
| `quat_*`, `quat_rate_*`, `quat_acc_*` | 12 | Scalar-first quaternion and its derivatives. Validate the norm, derivative consistency, and the channels consumed by the chosen controller. |
| `ang_vel_*`, `ang_acc_*` | 6 | Angular velocity and acceleration, labeled NED in the code. A general nonidentity rotation should be used to verify frame conventions and quaternion-derivative consistency when extending this tool. |

The two archived files are `temp.csv` (397 rows, 24 s) and `fw_trajectory.csv` (397 rows, 26 s). Unit quaternion samples do not by themselves establish unit norm under independent componentwise interpolation. Check both sample values and intermediate query times in the actual C++ consumer, using nonidentity rotations when validating orientation channels.

To select a reviewed CSV, place it under `chrono-assets/trajectories/interpolation/`, set `interp.enabled: true`, `interp.filename` to its basename, `interp.filetype: csv`, and `poly.enabled: false`. Use the resulting file only after the required position, derivative, attitude, and rate channels pass the consistency checks for the intended controller.

The plotting comparison is not an independent validation: it queries `interp1` at the original sample times and compares against the same arrays, including channels that are held at zero. It does not test C++ reading, between-sample derivatives, or equivalent orientation representations.

Sources: [vector_interpolation_trajectory_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/vector_interpolation_trajectory_generator.m#L47-L188) · [process_input_file.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/functions/process_input_file.m#L79-L112) · [compute_trajectory.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/functions/compute_trajectory.m#L94-L142) · [export_ref_traj_and_yaml.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/functions/export_ref_traj_and_yaml.m#L59-L130) · [compare_traj_interpolation.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/lvi-trajectory/functions/compare_traj_interpolation.m#L59-L97). [MathWorks documents linear default time scaling](https://www.mathworks.com/help/robotics/ref/transformtraj.html).

## 4. Observer and differentiator parameter tools

These scripts build design matrices, check eigenvalue ordering, controllability and observability, solve an initial Lyapunov equation, form pseudoinverse gain estimates, scan 36 epsilon values with CVX, and serialize a selected set of parameters. Adaptation rates and projection settings are entered manually near the top of each script. There is no implemented GA stage.

| Entry script | Output | Output matrix C | Uncertainty dimension |
|---|---|---|---:|
| `adaptive-observer-tuner/adaptive_translational_observer_parameter_generator.m` | `observer_config.json`, top-level `OBSERVER` | `[0₃,I₃]` | 4 |
| `adaptive-observer-tuner/adaptive_rotational_differentiator_parameter_generator.m` | `differentiator_config.json`, top-level `DIFFERENTIATOR` | `[I₃,I₃]` | 3 |
| `adaptive-differentiator-mu-tran-tuner/adaptive_translational_control_input_differentiator_parameter_generator.m` | A different `differentiator_config.json`, same top-level label | `[0₃,I₃]` | 3 |

The identically named differentiator files serve different signal choices. Do not choose one merely by its basename.

For the force-command derivative and its tuning tradeoffs, see [Fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators) and [Differentiators in the control architecture](Differentiators-in-the-Control-Architecture).

### 4.1 Design and integration contract

The common second-order matrices have the form

$$
A=\begin{bmatrix}0&I\\0&0\end{bmatrix},\quad
B=\begin{bmatrix}0\\I\end{bmatrix},\quad
A_{\rm ref}=\begin{bmatrix}0&I\\-K_P&-K_D\end{bmatrix}.
$$

The translational observer assumes a mass of approximately 1.68817748 kg and uses Λ=I/m. Both differentiators use Λ=1. These choices are embedded in the scripts; they are not read from the active airframe. The reference/transient construction flags default to generating the transient matrix from the reference matrix. Setting both true is rejected; both false retains the supplied matrices and still runs the subsequent checks.

| Exported matrix | Dimensions |
|---|---|
| `C_*` | 3×6 |
| `B_*`, `L_*` | 6×3 |
| `A_ref_y_*`, `A_tran_y_*` | 6×6 |
| `Gamma_y_*`, `Gamma_g_y_*`, `K_ye_*`, `K_gye_*` | 3×3 |
| `Gamma_Theta_*` | 4×4 for the observer; 3×3 for differentiators |
| `Theta_e_*` | 4×3 for the observer; 3×3 for differentiators |

Matrix entries use the runtime pattern `{ "scaling_coef": 1, "matrix": [...] }`; projection settings and uncertainty bounds are scalars. QRBP `MRAC_OBSERVER` reads both kinds of block. QRBP `MRAC_LONG_LAT` and tailsitter geometric MRAC and hybrid MRAC [Formulation 1](Hybrid-MRAC-Formulation-1) controllers also read a `DIFFERENTIATOR` block, but compatibility depends on the measured signal, C matrix, dimensions, and adaptation equations. Check the target reader to identify which exported fields it consumes.

### 4.2 Validate candidate parameters before integration

Treat these outputs as **candidate parameter blocks requiring independent design validation**. Before installing a block, check the measured signal and plant assumptions, finite entries, dimensions, adaptation rates after serialization, matching residuals, actual eigenvalues, and the mathematical inequalities used by the design. Preserve the solver status, primal matrices, residuals, and the design margin alongside the output. A saved JSON or console success message does not certify feasibility or closed-loop stability.

For the theory and assumptions, follow the relevant chapter and section references in [Reading material](Reading-Material). The scripts’ numerical output must be assessed against the particular observer or differentiator design being implemented.

Sources: [adaptive_translational_observer_parameter_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-observer-tuner/adaptive_translational_observer_parameter_generator.m#L49-L185) · [adaptive_rotational_differentiator_parameter_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-observer-tuner/adaptive_rotational_differentiator_parameter_generator.m#L49-L184) · [adaptive_translational_control_input_differentiator_parameter_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-differentiator-mu-tran-tuner/adaptive_translational_control_input_differentiator_parameter_generator.m#L49-L184) · [adaptive_translational_observer_parameter_generator.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-observer-tuner/adaptive_translational_observer_parameter_generator.m#L189-L273) · [clean_val.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-observer-tuner/functions/clean_val.m#L45-L52) · [generate_A_tran_y.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-observer-tuner/functions/generate_A_tran_y.m#L11-L43) · [generate_A_ref_y.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/adaptive-observer-tuner/functions/generate_A_ref_y.m#L11-L43) · [mrac-observer-qrbp.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-observer/mrac-observer-qrbp.cpp#L129-L182) · [mrac-long-lat-qrbp.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/controllers/mrac-long-lat/mrac-long-lat-qrbp.cpp#L74-L96) · [mrac-geometric-tailsitter.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-geometric/mrac-geometric-tailsitter.cpp#L132-L157).

## 5. Motor calibration

Entry point: `motor-thrust-polynomial/motor_thrust_polynomial.m`. Select the motor’s F string and propeller diameter near the bottom of its setup section, then run from `motor-thrust-polynomial/`. The checked-in selection is `p2306_v3_2550Kv`, with D=0.12446 m. Density is 1.225 kg/m³ and both fitted degrees default to seven.

### 5.1 Inputs, computations, and outputs

| Dataset | Propeller diameter in script | Thrust sheets | RPM samples | Closest runtime use, verified from coefficient values |
|---|---:|---:|---:|---|
| `velox_v2808_1300kv` | 0.1778 m | 4 | 5 | QUADM; QRBP uses closely related coefficients with separate constants/overrides |
| `antigravity_mn5008_400kv` | 0.4064 m | 4 | 20 | Tailsitter |
| `p2306_v3_2550Kv` | 0.12446 m | 4 | 5 | X8 |

The thrust workbook must have exactly four sheets. After MATLAB’s table-header conversion, the reader expects `ControlInput`, `CorrectedThrust_g_`, and `CorrectedThrust_N_`. It takes command values only from the first sheet and averages the four thrust columns row by row. The RPM workbook is `<F>_rpm.xlsx`; only its first sheet is read, using `ControlInput` and `RPM`.

`processSheet` fits command→thrust in newtons, samples it at 1,000 command values on [0.05,1], and fits its approximate inverse with `revP`. It separately fits command→rev/s and command→rad/s after converting RPM. It estimates

$$
C_T(u)=\frac{T(u)}{\rho D^4 n(u)^2},\qquad n\text{ in rev/s},
$$

then takes the mean of the **20 largest** values on this grid. This is not an average over the entire operating range, nor a direct measurement of motor torque.

`writeCalibrationJson` creates `output/<F>/<F>_calibration.json` with:

| JSON field | Actual numerical meaning |
|---|---|
| `normalized_thrust_to_thrust_polynomial` | Descending-power coefficients, dimensionless command → N |
| `thrust_to_normalized_thrust_polynomial` | N → dimensionless command |
| `normalized_thrust_to_rps_polynomial` | **Despite its name: command → rad/s**, copied from `normalized_thrust_to_rads_polynomial` |
| `estimated_Ct` | The top-20 statistic of the dimensionless thrust coefficient |

For P2306 at command 1, the speed polynomial evaluates to 3015.614788, matching 28797 rpm×2π/60. It is not 479.95 rev/s. The current C++ comments already identify these arrays as rad/s; applying another 2π multiplier would introduce an error.

### 5.2 Validate and preserve a calibration

Align commands across repeated workbook sheets before averaging. Select a polynomial degree supported by the number and range of independent measurements; check fit residuals, extrapolation, monotonicity, and the thrust-to-command round trip over the intended operating range. Validate any torque model with its own dimensions and calibration evidence.

Preserve the raw workbooks, measurement provenance, diameter, density, selected degree, fitted range, and validation results. The calibration JSON alone does not contain this complete record. Compare exported coefficients numerically with the correct C++ platform, including the **rad/s** convention above, before rebuilding.

Sources: [motor_thrust_polynomial.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/motor-thrust-polynomial/motor_thrust_polynomial.m#L64-L136) · [processSheet.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/motor-thrust-polynomial/functions/processSheet.m#L119-L174) · [processSheet.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/motor-thrust-polynomial/functions/processSheet.m#L180-L223) · [writeCalibrationJson.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/motor-thrust-polynomial/functions/writeCalibrationJson.m#L130-L137) · [processSheet.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/motor-thrust-polynomial/functions/processSheet.m#L338-L368) · [revP.m](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/motor-thrust-polynomial/functions/revP.m#L104-L149) · [sim-quadm.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-quadm/sim-quadm.cpp#L420-L470) · [sim-qrbp.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-qrbp/sim-qrbp.cpp#L445-L494) · [sim-tailsitter.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp#L467-L517) · [sim-x8.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-x8/sim-x8.cpp#L714-L769).

## 6. Symbolic regressor calculations

`regressor-vector-computation/tailsitter/regressor.mlx` is a derivation notebook. It uses symbolic variables to factor baseline/gravity terms, aerodynamic forces, inertia cross-products, and aerodynamic moments. It displays three regressors:

| Quantity | Length | Role |
|---|---:|---|
| Phi1 | 4 | Three baseline translational-control components plus gravity |
| Phi2 | 4 | Dynamic-pressure-scaled sums of lift/drag coefficients |
| Phi_in | 9 | Three angular-velocity products plus six aerodynamic terms |

The C++ inner-loop regressor is augmented with three baseline torque components to form 12 entries. The notebook makes assumptions including diagonal inertia, symmetric arm locations, and a common velocity magnitude. Its symbolic equality checks establish algebraic consistency for its chosen model; they do not verify that the model equals the forces applied by Chrono.

Before transferring a regressor to C++, compare every component on asymmetric, nonzero test inputs; distinct left/right aerodynamic coefficients help distinguish terms that symmetric inputs can conceal. Validate the force and moment model separately from the algebraic factorization.

`MRAC_for_DCMs_in_the_Outer_Loop.pdf` is a two-page January 2025 derivation attributed to Giorgio Orlando. It motivates adaptive laws with direction cosine matrices multiplying uncertainty terms, using a scalar-multiple-of-identity input-gain assumption. It is mathematical background, not an executable tool or an installation guide. Check its assumptions against the controller in which it is used.

Sources: [regressor.mlx](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/regressor-vector-computation/tailsitter/regressor.mlx) · [MRAC_for_DCMs_in_the_Outer_Loop.pdf](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/matlab-scripts/regressor-vector-computation/MRAC_for_DCMs_in_the_Outer_Loop.pdf) · [mrac-geometric-tailsitter.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-geometric/mrac-geometric-tailsitter.cpp#L747-L759) · [mrac-hybrid-tailsitter.cpp](https://github.com/andrealaffly/acsl-chrono-simulator/blob/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56/src/sim-uav/sim-platforms/sim-tailsitter/controllers/mrac-hybrid/mrac-hybrid-tailsitter.cpp#L793-L805).

## 7. Developer map of the MATLAB source

| Group | Files/functions and responsibilities |
|---|---|
| Polynomial entry and input | `trajectory_generator.m`; `read_input.m` parses YAML and accumulates time. |
| Polynomial algebra | `PolyCoefReshape.m` splits x/y/z rows; `PolyDerMatrix.m` differentiates them; `getSegmentIndexAndLocalTime.m` selects a segment and local time. The last helper assumes an in-range query. |
| Heading | `ComputeYawTrajectory.m`, `norm2D.m`, `norm2Dder.m`; calculate heading and derivatives from velocity, acceleration, and jerk. Low-speed guarding is in the caller. |
| Polynomial preview/export | `animate_3d_trajectory.m`, `animate_3d_traj_with_heading.m`, `structToJSONcpp.m`, `output_for_matlab.m`. Use simulation timestamps, rather than animation playback speed, to assess trajectory timing. |
| LVI input/computation | `vector_interpolation_trajectory_generator.m`, `process_input_file.m`, `compute_trajectory.m`. |
| LVI visualization/export | `animate_trajectory.m`, `plot_translational_data.m`, `plot_rotational_data.m`, `compare_traj_interpolation.m`, `export_ref_traj_and_yaml.m`. |
| Observer-family entry scripts | The three long-named parameter-generator scripts listed in Section 4. |
| Shared tuning helpers | `check_controllability.m`, `check_observability.m`, `check_eigen_condition.m`, `generate_A_ref_y.m`, `generate_A_tran_y.m`, `clean_val.m`, `fmtnum.m`, `write_matrix.m`. |
| Motor calibration | `motor_thrust_polynomial.m`, `processSheet.m`, `revP.m`, `writeCalibrationJson.m`. |
| Symbolic derivation | `tailsitter/regressor.mlx`; displayed expressions require reviewed manual integration. |

### 7.1 Recommended extension boundaries

For a new waypoint path, edit the corresponding YAML and preserve its output record. For a new trajectory algorithm, separate input validation, generation, visualization, and export so that plotting is optional and the export contract can be checked independently.

For a new motor, add measured workbooks with aligned commands, explicitly select diameter and density, choose supported fit degrees, and validate the operating range and inverse. Review the correct C++ platform values after export; the JSON is not automatically consumed.

For a new observer/differentiator, independently validate the design conditions above. Parameterize the plant matrices and signal definition, retain full numerical precision, and save a certificate with solver status, matrix residuals, and actual stability margins. A console message alone is not a certificate.

For a new regressor, compare each symbolic component with C++ over asymmetric, nonzero test inputs. Verify the physical force/moment model separately from the symbolic factorization.

## Related reading

Return to [Technical Reference](Technical-Reference) or the [repository map](Repository-Folder-Map). Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for shared signal conventions. For control-law assumptions and their UAV interconnection, see [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation) and [UAV Control System Architecture](UAV-Control-System-Architecture).


