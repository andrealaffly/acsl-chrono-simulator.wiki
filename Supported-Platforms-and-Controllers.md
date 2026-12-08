## 🚁 Supported Platforms and Controllers

Compare the [outer and inner loops by uav](UAV-Control-System-Architecture#outer-and-inner-loops-by-uav) to see the position and attitude control laws for every supported combination. To add a pairing, a new control system, or a new airframe, see the [contribution guide](Contributing-to-the-Simulator#contribute-a-controller-or-uav).

For the control signal paths, see [UAV Control System Architecture](UAV-Control-System-Architecture), including the [MRAC outer loop](MRAC-Outer-Loop), [MRAC inner loop](MRAC-Inner-Loop), and [NMPC architecture](NMPC-Control-Architecture).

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
> **Enable Biplane Frame Data** (Simulation Mode) supplies attitude and body angular velocity in the biplane representation. Match this setting to the controller's expected frame. The bundled `Tailsitter_Hybrid` mission leaves it off. See [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing).

---

## Controllers per platform

Names are shown as they appear in the GUI, with the YAML key in brackets. See [Structure of the UAV Control Systems](Structure-of-the-UAV-Control-Systems) for the feedback loops, reference models, and actuator interfaces used by the controller families.

### `qrbp`: Quadrotor biplane

| Controller | What it is |
|---|---|
| Pid Omega (`pid_omega`) | PID with Euler attitude and body rate feedback |
| Mrac Omega (`mrac_omega`) | Model reference adaptive control (MRAC) version of the above |
| Mrac Observer (`mrac_observer`) | Measured-state MRAC with auxiliary adaptive observer and differentiator channels |
| Mrac Long Lat (`mrac_long_lat`) | MRAC with separate longitudinal / lateral control |
| Pid Quaternion (`pid_quaternion`) | PID with quaternion-based attitude control |
| Pid Geometric (`pid_geometric`) | PID with geometric attitude control on SO(3) |
| Mrac Geometric (`mrac_geometric`) | MRAC with geometric attitude control on SO(3) |

### `tailsitter`: Tailsitter VTOL

| Controller | What it is |
|---|---|
| Mrac Geometric (`mrac_geometric`) | MRAC with geometric attitude control on SO(3) |
| Mrac Hybrid (`mrac_hybrid`) | Geometric MRAC inner loop with an outer loop using [Formulation 1](Hybrid-MRAC-Formulation-1) |

### `quadm`: Medium quadcopter

The two-layer entry below is verified at `41dc8b09e2021092e33547b55f7c702fa54ffe35`; other implementation descriptions retain their cited revisions. The native registry at this revision contains 18 platform/controller pairs. Availability in an external flight stack must be checked separately.

| Controller | What it is |
|---|---|
| Mrac Omega (`mrac_omega`) | MRAC; attitude control through an angular-velocity (ω) reference model |
| Mrac Geometric (`mrac_geometric`) | MRAC with geometric attitude control on SO(3). This is the controller dissected in [How to Add a Controller](How-to-Add-a-Controller). |
| Mrac Geometric 2l (`mrac_geometric_2l`) | [Two-layer translational MRAC](Two-Layer-MRAC#quadm-implementation-map) with the ordinary geometric attitude/body-rate MRAC inner loop. |
| Backstepping Geometric (`backstepping_geometric`) | Translational MRAC with adaptive backstepping attitude control. `use_constraint` selects a fixed ellipsoidal bound on the virtual-rate error. See [Adaptive backstepping on the QUADM](QUADM-Adaptive-Backstepping-Architecture). |
| Mrac Geometric Na Ebci (`mrac_geometric_na_ebci`) | Geometric MRAC with a non-adaptive EBCI |
| Nmpc (`nmpc`) | Nonlinear model predictive control |
| Nmpc Hybrid (`nmpc_hybrid`) | Translational and rotational NMPC baselines augmented by MRAC, with translational reference resets based on [Formulation 2](Hybrid-MRAC-Formulation-2) |

### `x8`: Coaxial octocopter

| Controller | What it is |
|---|---|
| Mrac Omega (`mrac_omega`) | MRAC; attitude control through an angular-velocity (ω) reference model |
| Mrac Geometric (`mrac_geometric`) | MRAC with geometric attitude control on SO(3) |

> [!TIP]
> New to adaptive control? Start with [Fundamentals of feedback control and observation](Fundamentals-of-Feedback-Control-and-Observation). The modules explain [classical and robust MRAC](Classical-and-Robust-MRAC), [two-layer MRAC](Two-Layer-MRAC), [constrained MRAC](Constrained-MRAC), the [hybrid MRAC Formulations 1 and 2](Hybrid-MRAC), and [NMPC with adaptive augmentation](Nonlinear-Model-Predictive-Control). Each module includes explicit references to the adaptive-control book.

Each controller's gains live in `chrono-assets/parameters/<platform>/<CONTROLLER>/gains_<CONTROLLER>.json` and can be edited on the GUI's **Gains** tab. For the parameter format and an X8 tuning example, see [Controller Parameters and Gain Tuning](Controller-Parameters-and-Gain-Tuning).

---

## Ready-made missions

**Settings → Load Mission** includes the example setups below. See [Configuring Missions and Running Batches](Configuring-Missions-and-Running-Batches) for how to save, load, and archive a mission.

| Mission | What it runs | Where to start |
|---|---|---|
| `Default` | QUADM NMPC in MIL on the bean trajectory | Use a 5 s debug stop for the [initial-position batches](Configuring-Missions-and-Running-Batches#set-up-both-batches-in-the-gui). Reload the preset for the [full-flight MRAC and NMPC comparison](Reading-and-Preserving-Simulation-Results#run-the-two-controllers). |
| `BACKSTEPPING_nominal`, `BACKSTEPPING_off_nominal` | QUADM adaptive backstepping on a figure-eight, with a motor 1 efficiency disturbance in the off-nominal case. | [Adaptive backstepping on the QUADM](QUADM-Adaptive-Backstepping-Architecture) |
| `Tailsitter_Hybrid` | Tailsitter with MRAC Hybrid, starting with a forceful drop | See [Tailsitter hybrid MRAC](Structure-of-the-UAV-Control-Systems#62-tailsitter-hybrid-mrac) for the controller's reference model. |
| `x8_MRAC_Geometric` | X8 with MRAC Geometric and its unsteady payload, flying the rollercoaster trajectory | The [gain validation example](Reading-and-Preserving-Simulation-Results#x8-baseline-and-candidate-gains) uses this preset's trajectory with the tuning mission settings. |
| `GA_template` | X8 geometric MRAC in MIL on the bean trajectory | Use this preset to [prepare the tuning baseline](Controller-Parameters-and-Gain-Tuning#prepare-a-baseline-on-the-tuning-mission). |
| `SIL_HIL Default` | External control through the flight-stack loop | Follow [SIL and HIL Simulations](SIL-and-HIL-Simulations#simulator-side) to match the flight stack settings. |

---

## Where each platform lives

| Platform | Code | Meshes |
|---|---|---|
| `qrbp` | `sim-uav/sim-platforms/sim-qrbp/` | `chrono-assets/models/qrbp/` |
| `tailsitter` | `sim-uav/sim-platforms/sim-tailsitter/` | `chrono-assets/models/tailsitter/` |
| `quadm` | `sim-uav/sim-platforms/sim-quadm/` | `chrono-assets/models/medianoQuad/` |
| `x8` | `sim-uav/sim-platforms/sim-x8/` | `chrono-assets/models/x8/` |

Code lives under both `include/` (headers) and `src/` (sources). To add your own platform, see [How to Set Up a New UAV](How-to-Set-Up-A-New-UAV). To add a controller to any platform, see [How to Add a Controller](How-to-Add-a-Controller).

## Technical details

[Configuration reference](Configuration-Reference) · [C++ headers and interfaces reference](Cpp-Headers-Reference) · [Assets reference](Assets-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

