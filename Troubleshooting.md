## 🛠️ Troubleshooting

Problems with **installing** are covered in [How to Install Chrono → Troubleshooting](How-to-Install-Chrono#️-troubleshooting). This page covers problems when **building and running** the simulator.

> [!TIP]
> Most startup errors come from conflicting choices in `sim-config.yaml`. The GUI's **Settings** page unchecks conflicting options for you, so make the change there, save, and click **Run** again.

---

### Startup errors in the Console

| Message | Cause and fix |
|---|---|
| `NO UAV PLATFORM SELECTED` / `MULTIPLE UAV PLATFORMS SELECTED` | Pick exactly one **UAV Platform** on Settings → Simulator. |
| `NO CONTROLLER SELECTED` / `MULTIPLE CONTROLLERS SELECTED` | Tick exactly one controller. |
| `PLATFORM & CONTROLLER MISMATCH` | The ticked controller belongs to a different platform. Pick one listed under the selected platform. |
| `BOTH TRAJECTORY MODULES ACTIVE!` | Tick only one of **Interpolation Trajectory (interp)** and **Minimum-Jerk Polynomial Trajectory (poly)**. |
| `POLYNOMIAL MODULE REQUIRES FILETYPE 'JSON'` / `INTERP MODULE REQUIRES FILETYPE 'CSV'` | Set the module's `Filetype` to `json` (poly) or `csv` (interp). |
| `[SIMTRj]: CANNOT OPEN FILE...` | The trajectory file isn't in `chrono-assets/trajectories/minjerkpoly/` or `.../interpolation/`. See [Trajectory Modules](Trajectory-Modules). |
| `MULTIPLE SET ORIGIN MODES SELECTED` | Pick exactly one origin option (zero, custom, or random). |
| `CHASSIS DRAG ENABLED BUT ... IS NOT SET FOR THIS UAV` | This platform has no chassis aerodynamics configured. Turn **Chassis Drag** off, or add the values (see [How to Set Up a New UAV](How-to-Set-Up-A-New-UAV)). |
| `NO SOLVER PICKED` / `PICK ONE COLLISION SYSTEM AT A TIME` / `BOTH COLLISION SYSTEMS ARE NOT ACTIVE` | On the Physics tab, enable `PSOR` and exactly one of `BULLET` / `MULTICORE`. |
| `HIL / SIL ...` | See [SIL and HIL Simulations](SIL-and-HIL-Simulations). |

---

### The simulation runs but something is wrong

| Symptom | What to try |
|---|---|
| States become **NaN** or the UAV "explodes" | On the Physics tab, raise `Max Iterations` or lower `Step Size`. For a new UAV, check its links and inertias first. |
| UAV falls or flips immediately | Check that the controller's gains file exists (`chrono-assets/parameters/<platform>/<CONTROLLER>/gains_<CONTROLLER>.json`) and is tuned for this platform. For a new UAV, check the motor spin directions and numbering. |
| Simulation is very slow | Turn visualization off (Visualization tab → `Enable Vis`), turn `Throttle Real Time` off, and turn `Terminal` printing off. |
| Nothing renders / window is black | Switch renderer: enable either `Enable Vulkan` or `Enable Irrlicht` (only one). On WSL2, see the Vulkan notes in [How to Install Chrono](How-to-Install-Chrono#wsl2-specific-setup). |
| Simulation stops early | `Sim Debug Stop` is on (Settings → Simulator, Debugging). Turn it off to run the full trajectory. |

---

### Building

| Symptom | What to try |
|---|---|
| Build fails after you added a controller or platform | Check that the new `.cpp` is in `CMakeLists.txt`, its header folder has an `include_directories(...)` line, and the names in `sim-controllers.hpp` / `sim-platforms.hpp` match. See [How to Add a Controller](How-to-Add-a-Controller). |
| Strange build errors after pulling new code | Click **Clean**, then **Build** (Clean removes the CMake cache, so the next build reconfigures from scratch). |
| **Run** says the executable is missing | Build first. `build/acsl_sim` only exists after a successful build. |

---

### GUI

| Symptom | What to try |
|---|---|
| `Tkinter is required but not installed` | Re-run `installer.py`, or `sudo apt install python3-tk`. |
| No **Genetic Algorithm** page | `numpy` / `pymoo` are missing. Re-run `installer.py`. |
| GA **Start** shows *Pre-flight failed* | Open the **Pre-flight** tab and fix each `FAIL`. The quickest route is **Load Mission → `GA_template`**, which sets `Enable Wrapper` on, `Terminal` off and visualization off. |
| My edits disappeared | **Load Mission** overwrites `config/*.yaml`. Save your setup with **Save Mission** first. |

---

Still stuck? Open an issue on the [main repository](https://github.com/andrealaffly/acsl-chrono-simulator/issues) with the Console output and your mission (`config/<mission>/`).

## Technical details

[Application build reference](Build-Reference) · [Scripts and graphical interface reference](Scripts-Reference) · [Libraries and lockstep interfaces reference](Libraries-and-Lockstep-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

