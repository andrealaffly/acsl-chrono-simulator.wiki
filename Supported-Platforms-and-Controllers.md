## 🚁 Supported Platforms and Controllers

The simulator ships with four UAV **platforms**. Each has its own set of **controllers**. You pick both in the GUI on **Settings → Simulator**: choose the **UAV Platform** first, and the controller list then shows only that platform's controllers.

| | Name in the GUI / YAML | Airframe | Rotors | Wings | Mass (chassis) |
|---|---|---|---|---|---|
| ![QRBP](images/platforms/qrbp.png) | `qrbp` | **Quadrotor biplane**: a VTOL quadcopter with two wings, flying both as a multirotor and in wing-borne forward flight | 4 | 2 (NACA 0012) | 1.67 kg |
| ![Tailsitter](images/platforms/tailsitter.png) | `tailsitter` | **Tailsitter VTOL**: like the QRBP, with larger wings plus two vertical stabilizers for lateral stability in forward flight | 4 | 2 + 2 stabilizers (NACA 0012) | 1.54 kg |
| ![Medium quadcopter](images/platforms/quadm.png) | `quadm` | **Medium quadcopter**: a conventional X-configuration quadcopter | 4 | none | 1.27 kg |
| ![X8](images/platforms/x8.png) | `x8` | **X8 coaxial octocopter**: four arms with two counter-rotating motors each, carrying a box with free-rolling balls as an unsteady payload | 8 (4 coaxial pairs) | none | 1.52 kg |

> [!NOTE]
> **Wing Aero** (Settings → Simulator → Aerodynamics) must be enabled for wing forces to be computed on the QRBP and the tailsitter.
>
> **Enable Biplane Frame Data** (Simulation Mode) hands the controller the attitude expressed in the *biplane frame* instead of the body frame. Turn it on only for a controller written for that frame. The bundled `Tailsitter_Hybrid` mission, for example, leaves it off.

---

## Controllers per platform

Names are shown as they appear in the GUI, with the YAML key in brackets.

### `qrbp`: Quadrotor biplane

| Controller | What it is |
|---|---|
| Pid Omega (`pid_omega`) | PID; attitude control through an angular-velocity (ω) reference model |
| Mrac Omega (`mrac_omega`) | Model reference adaptive control (MRAC) version of the above |
| Mrac Observer (`mrac_observer`) | MRAC omega with an adaptive state observer |
| Mrac Long Lat (`mrac_long_lat`) | MRAC with separate longitudinal / lateral control |
| Pid Quaternion (`pid_quaternion`) | PID with quaternion-based attitude control |
| Pid Geometric (`pid_geometric`) | PID with geometric attitude control on SO(3) |
| Mrac Geometric (`mrac_geometric`) | MRAC with geometric attitude control on SO(3) |

### `tailsitter`: Tailsitter VTOL

| Controller | What it is |
|---|---|
| Mrac Geometric (`mrac_geometric`) | MRAC with geometric attitude control on SO(3) |
| Mrac Hybrid (`mrac_hybrid`) | Geometric MRAC inner loop with a hybrid MRAC outer loop |

### `quadm`: Medium quadcopter

| Controller | What it is |
|---|---|
| Mrac Omega (`mrac_omega`) | MRAC; attitude control through an angular-velocity (ω) reference model |
| Mrac Geometric (`mrac_geometric`) | MRAC with geometric attitude control on SO(3). This is the controller dissected in [How to Add a Controller](How-to-Add-a-Controller). |
| Mrac Geometric Na Ebci (`mrac_geometric_na_ebci`) | Geometric MRAC with a non-adaptive EBCI |
| Nmpc (`nmpc`) | Nonlinear model predictive control |
| Nmpc Hybrid (`nmpc_hybrid`) | NMPC combined with hybrid MRAC |

### `x8`: Coaxial octocopter

| Controller | What it is |
|---|---|
| Mrac Omega (`mrac_omega`) | MRAC; attitude control through an angular-velocity (ω) reference model |
| Mrac Geometric (`mrac_geometric`) | MRAC with geometric attitude control on SO(3) |

> [!TIP]
> New to adaptive control? The sidebar links primers on [classical and robust MRAC](https://lafflitto.com/GitHub/Classical_Robust_MRAC.html), [two-layer MRAC](https://lafflitto.com/GitHub/Two_Layer_MRAC.html) and [hybrid MRAC](https://lafflitto.com/GitHub/Hybrid_MRAC.html).

Each controller's gains live in `chrono-assets/parameters/<platform>/<CONTROLLER>/gains_<CONTROLLER>.json` and can be edited on the GUI's **Gains** tab.

---

## Ready-made missions

**Settings → Load Mission** includes example setups:

| Mission | What it runs |
|---|---|
| `Default` | The baseline configuration |
| `Tailsitter_Hybrid` | Tailsitter with MRAC Hybrid, starting with a forceful drop |
| `x8_MRAC_Geometric` | X8 with MRAC Geometric and its unsteady payload, flying the rollercoaster trajectory |
| `GA_template` | A starting point for genetic-algorithm tuning |
| `SIL_HIL Default` | The starting point for [SIL and HIL simulations](SIL-and-HIL-Simulations) |

---

## Where each platform lives

| Platform | Code | Meshes |
|---|---|---|
| `qrbp` | `sim-uav/sim-platforms/sim-qrbp/` | `chrono-assets/models/qrbp/` |
| `tailsitter` | `sim-uav/sim-platforms/sim-tailsitter/` | `chrono-assets/models/tailsitter/` |
| `quadm` | `sim-uav/sim-platforms/sim-quadm/` | `chrono-assets/models/medianoQuad/` |
| `x8` | `sim-uav/sim-platforms/sim-x8/` | `chrono-assets/models/x8/` |

Code lives under both `include/` (headers) and `src/` (sources). To add your own platform, see [How to Set Up a New UAV](How-to-Set-Up-A-New-UAV). To add a controller to any platform, see [How to Add a Controller](How-to-Add-a-Controller).
