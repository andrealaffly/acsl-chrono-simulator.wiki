## 🧭 Trajectory Modules

A trajectory module supplies position, velocity, and acceleration references in NED coordinates. The polynomial module also supplies a heading reference, while vector interpolation can supply full attitude references. Pick a module in the GUI on **Settings → Simulator**, under *Trajectory Module Selection* (`interp` / `poly` in `sim-config.yaml`).

| Module | YAML key | File it reads | Made with | Best for |
|---|---|---|---|---|
| **Min-jerk polynomial** | `poly` | `chrono-assets/trajectories/minjerkpoly/<filename>.json` | `matlab-scripts/min-jerk-poly/` | Smooth position paths through waypoints, with path-following or fixed zero yaw |
| **Vector interpolation** | `interp` | `chrono-assets/trajectories/interpolation/<filename>.csv` | `matlab-scripts/lvi-trajectory/` | Full pose references, where you set roll, pitch and yaw at each waypoint |

![Trajectory settings](images/gui/settings-scenario.png)

In the GUI, each module has its own checkbox, **Interpolation Trajectory (interp)** or **Minimum-Jerk Polynomial Trajectory (poly)**, followed by **Filename** and **Filetype**. Only one can be enabled. **Filename** lists the files already in the matching `chrono-assets/trajectories/` folder.

> [!NOTE]
> Translational references use **NED** (North-East-Down), so `z: -1.0` places a waypoint 1 m above the NED origin. See [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for the translation and attitude conventions.

---

## Min-jerk polynomial (`poly`)

**1. Describe the path** in `matlab-scripts/min-jerk-poly/input/datafile.yaml`:

```yaml
name: bank_traj           # output file name
codebase: cpp             # "cpp" for the simulator / flight stack, "matlab" for MATLAB sims
alpha_factor: 0.8         # scales every segment time: < 1 is faster, > 1 is slower
numsamples: 200
tstep: 0.01
hover_time: 10.0          # seconds to hover at the last waypoint before landing
set_yaw_zero: false       # false: yaw follows the direction of travel; true: yaw stays 0
waypoints:                # time = duration of the segment ENDING at this waypoint [s] (first is 0.0)
  - x: -0.8
    y: 0.14
    z: 0.2
    time: 0.0
  - x: 0.1
    y: 0.0
    z: -0.5
    time: 3.0
  - x: 1.0
    y: 0.0
    z: -1.1
    time: 1.75
```

**2. Run** `trajectory_generator.m` from inside `matlab-scripts/min-jerk-poly/`. It needs MATLAB's UAV Toolbox. It plots and animates the path, then writes `output/cpp/<name><alpha>/<name><alpha>.json`, for example `bank_traj0p8.json`.

**3. Copy** the `.json` into `chrono-assets/trajectories/minjerkpoly/`.

**4. Select it in the GUI:** tick **Minimum-Jerk Polynomial Trajectory (poly)**, pick the file in **Filename**, and save.

After the waypoint segment, the module schedules `hover_time` seconds of hover, a 4-second landing reference, and a 2-second buffer. With the debug stop disabled, the run ends when the simulation clock reaches or passes that scheduled endpoint.

---

## Vector interpolation (`interp`)

**1. Describe the poses** in `matlab-scripts/lvi-trajectory/input/datafile.yaml`, with roll `phi`, pitch `theta` and yaw `psi` in **degrees**:

```yaml
name: temp
codebase: matlab
waypoints:                # time = duration of the segment ENDING at this waypoint [s] (first is 0.0)
  - x: 0.0
    y: 0.0
    z: 0.0
    phi: 0.0
    theta: 0.0
    psi: 0.0
    time: 0.0
  - x: 0.0
    y: 0.0
    z: -1.0
    phi: 0.0
    theta: 0.0
    psi: 0.0
    time: 2.5
```

**2. Run** `vector_interpolation_trajectory_generator.m` from inside `matlab-scripts/lvi-trajectory/`. It needs MATLAB's Robotics System Toolbox. It plots the translational and rotational references, checks the interpolation, and writes `output/<name>/<name>.csv`.

**3. Copy** the `.csv` into `chrono-assets/trajectories/interpolation/`.

**4. Select it in the GUI:** tick **Interpolation Trajectory (interp)**, pick the file in **Filename**, and save.

---

## Using the reference in a controller

Every controller receives the active module as `m_traj`:

```cpp
m_traj.UpdateModule(time);                       // evaluate the reference at time t
Eigen::Vector3d r     = m_traj.GetPosition();    // [m], NED
Eigen::Vector3d r_dot = m_traj.GetVelocity();
Eigen::Vector3d r_dd  = m_traj.GetAcceleration();
double psi            = m_traj.GetEulerAngle()(2);   // yaw
```

Choose a module by checking the reference getters used by the selected controller. QUADM geometric MRAC reads position, velocity, acceleration, yaw, and yaw rate, then computes its desired attitude from the force request. The polynomial module supplies heading through `GetEulerAngle()` and leaves its quaternion and body angular kinematics fields as placeholders. For a controller that uses `GetQuat()` or `GetAngVel()`, check that the asset supplies consistent attitude and body rates. `GetEulerRate()` supplies the derivatives of the attitude angles. [Signals, frames, and reference models](Structure-of-the-UAV-Control-Systems#2-signals-frames-and-reference-models) · [Euler angle derivatives and body rates](Coordinate-Frames-Units-and-Timing#euler-angle-derivatives-and-body-rates).

When changing a trajectory, check its end time and choose a scoring interval within the phase you want to compare. For a predictive controller, also check reference queries over its look-ahead near phase boundaries. See [Adapt the comparison to another setup](Reading-and-Preserving-Simulation-Results#adapt-the-comparison-to-another-setup) and [Add a trajectory module](Simulator-Architecture-and-Execution-Flow#add-a-trajectory-module).

> [!TIP]
> Enable **Render Trajectory** on the Visualization tab to draw the reference path in the 3-D view.

## Technical details

[Assets reference](Assets-Reference) · [MATLAB engineering tools reference](MATLAB-Tools-Reference) · [C++ implementation reference](Cpp-Source-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

