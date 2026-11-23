<p align="center">
  <img src="images/chrono_sim_compressed.png" alt="acsl-chrono-simulator Logo" height="120"/>
</p>

<h1 align="center">
  <img src="https://img.shields.io/github/stars/andrealaffly/acsl-chrono-simulator?style=social" alt="GitHub Stars"/>
  <img src="https://img.shields.io/github/forks/andrealaffly/acsl-chrono-simulator?style=social" alt="GitHub Forks"/>
  <img src="https://img.shields.io/github/repo-size/andrealaffly/acsl-chrono-simulator" alt="Repo Size"/>
</h1>

---

<p align="center">
  <b>Welcome to the wiki of <a href="https://github.com/andrealaffly/acsl-chrono-simulator">acsl-chrono-simulator</a></b><br>
  <em>A Project Chrono-Based High-Fidelity Simulator for UAVs</em>
</p>

---

# 🧭 Getting Started

New here? Follow these pages in order:

| Step | Page | You will |
|---|---|---|
| 1 | [How to Install Chrono](How-to-Install-Chrono) | Clone the repo and run `installer.py` |
| 2 | [How to Use the Simulator](How-to-Use-the-Simulator) | Build, configure, and fly from the Control Panel GUI |
| 3 | [Supported Platforms and Controllers](Supported-Platforms-and-Controllers) | See which UAVs and controllers are included |
| 4 | [Trajectory Modules](Trajectory-Modules) | Design your own reference trajectories |
| 5 | [How to Add a Controller](How-to-Add-a-Controller) | Write and plug in your own control law |
| 6 | [How to Set Up A New UAV](How-to-Set-Up-A-New-UAV) | Bring your own airframe from SolidWorks |
| 7 | [SIL and HIL Simulations](SIL-and-HIL-Simulations) | Fly the real ACSL Flight Stack against the simulator |

Something not working? See [Troubleshooting](Troubleshooting).

---

# 🚁 Motivation

The scope of this simulator is to **bridge the gap between control theory and its application to UAV control systems**.

Multi-rotor UAVs, due to their relative simplicity and the simplicity of popular controllers for UAVs such as PID (proportional-integral-derivative), have been the focus for direct coding, testing, and tuning of control systems. However, as UAVs take on **more complex missions**—from last-mile delivery, exerting contact forces on surfaces, to transporting shared loads—the need for advanced control systems and rigorous testing grows.

Testing directly on hardware can be risky and inefficient. This simulator leverages the **high-fidelity physics engine [Project Chrono](https://github.com/projectchrono)** to enable realistic simulation of UAV dynamics and control.

> ✨ **Real-world success:** We tuned a PID controller using this simulator and successfully transferred gains to a real UAV, achieving a stable first takeoff! Minimal additional tuning was required—a testament to the simulator's fidelity. This achievement enthused us and motivated us to invest in this long-term project.

---

# 🧑‍🔬 About the Project

The principal investigator of ACSL (Advanced Control Systems Lab) at Virginia Tech, Dr. L'Afflitto, champions the open sharing of research outcomes. Sometimes, peer-reviewed papers just aren't enough! This project is a step toward greater transparency and collaboration.

---

# ⭐🧩 Key features

> Balls that are free to roll in a case can be used as payloads. Payload dropping feature enabled.

> Payloads connected to the UAV by flexible ropes can be included. Chrono's finite-element analysis tools guarantee high-quality simulations

> A growing set of control systems, including PID, MRAC, geometric adaptive, and NMPC controllers.

> A growing set of supported platforms includes quadcopters and VTOL UAVs; see the “Examples & Tutorials” section.

> Enables high-fidelity modeling of arbitrary aerodynamic surfaces.

---

# ♊ About a Similar Project

This project closely mimics the [UAV_Sim_PyChrono](https://github.com/andrealaffly/UAV_Sim_PyChrono) project. 
However, key differences are worth noting.
This codebase allows considerably faster simulations and fluid payloads.
In the future, these projects will be merged into a single framework; stay tuned!

---

# 🤝 Get Involved

We hope the **aerospace community** and the **controls community** may find this project useful. Please:

- Upload new control systems
- Add features
- Share constructive feedback

Your contributions and insights are invaluable! Explore this wiki and the preloaded examples to get started.

---

<p align="center">
  <img src="images/ACSL_Logo_2.png" alt="Virginia Tech ACSL Logo" height="60"/>
</p>

<p align="center">
  <b>Enjoy exploring acsl-chrono-simulator!</b> <br>
  <em>Let's elevate UAV research together.</em>
</p>