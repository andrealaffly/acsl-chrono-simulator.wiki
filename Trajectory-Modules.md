## 🧭 Trajectory Modules

A trajectory module supplies the **reference** the controller tracks: position, velocity, acceleration and attitude at every time *t*. There are two modules. You pick one in the GUI on **Settings → Simulator**, under *Trajectory Module Selection* (`interp` / `poly` in `sim-config.yaml`).

| Module | YAML key | File it reads | Made with | Best for |
|---|---|---|---|---|
| **Min-jerk polynomial** | `poly` | `chrono-assets/trajectories/minjerkpoly/<filename>.json` | `matlab-scripts/min-jerk-poly/` | Smooth position paths through waypoints; yaw follows the path |
| **Vector interpolation** | `interp` | `chrono-assets/trajectories/interpolation/<filename>.csv` | `matlab-scripts/lvi-trajectory/` | Full pose references, where you set roll, pitch and yaw at each waypoint |

![Trajectory settings](images/gui/settings-scenario.png)

In the GUI, each module has its own checkbox, **Interpolation Trajectory (interp)** or **Minimum-Jerk Polynomial Trajectory (poly)**, followed by **Filename** and **Filetype**. Only one can be enabled. **Filename** lists the files already in the matching `chrono-assets/trajectories/` folder.

> [!NOTE]
> All coordinates are **NED** (North-East-Down): `z` is negative **up**, so `z: -1.0` is 1 m above the ground.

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

In the simulator, the UAV flies the waypoints, hovers at the last one for `hover_time` seconds, and then lands. The simulation ends shortly after landing.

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

`GetQuat()`, `GetAngVel()`, `GetEulerRate()` and others are available too (see `include/sim-trajectory/sim-trajectory.hpp`). See [How to Add a Controller](How-to-Add-a-Controller) for the full context.

> [!TIP]
> Enable **Render Trajectory** on the Visualization tab to draw the reference path in the 3-D view.
