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

# 🧭 How to use this wiki

This wiki brings together **two levels of documentation in one place**. Start with the overviews and practical workflows to understand the simulator and run an experiment. Follow the links to the Technical Reference when you need the exact files, interfaces, data formats, or implementation details behind a workflow.

| Level | What you will find | When to use it |
|---|---|---|
| **Overviews and workflows** | Capabilities, installation, experiments, control methods, UAV control architecture, and extension tutorials. Pages are organized around concepts and tasks. | You want to understand a feature, use an existing controller, interpret a result, or plan a change. |
| **Technical Reference** | A repository map and detailed guides to each of the ten top-level folders. Pages explain configuration fields, assets, source files, interfaces, tools, and output records. | You need to trace a setting into code, inspect an algorithm's implementation, or modify the simulator. |

The two levels are connected: workflow pages link to the corresponding detailed guides, and each detailed guide links back to its introductory workflow. You can enter at either level and read only what your task requires.

## What each section covers

| Section | Purpose and starting page |
|---|---|
| **Setup and running experiments** | [Install the dependencies](How-to-Install-Chrono), [build and launch the simulator](How-to-Use-the-Simulator), [configure missions and batches](Configuring-Missions-and-Running-Batches), [read and preserve results](Reading-and-Preserving-Simulation-Results), and [tune gains](Controller-Parameters-and-Gain-Tuning). [SIL and HIL](SIL-and-HIL-Simulations) explain operation with an external flight stack. |
| **Fundamentals of feedback control and observation** | [Overview and reading paths](Fundamentals-of-Feedback-Control-and-Observation) introduces [PID and PD control](PID-and-PD-Control), classical and robust MRAC, two-layer and constrained MRAC, [Adaptive backstepping and constrained adaptive backstepping](Adaptive-Backstepping), both hybrid formulations, NMPC, and [fixed and adaptive differentiators](Fixed-and-Adaptive-Differentiators). |
| **UAV Control System Architecture** | [Follow the UAV feedback path](UAV-Control-System-Architecture): the [MRAC outer loop](MRAC-Outer-Loop), [differentiator connection](Differentiators-in-the-Control-Architecture), [MRAC inner loop](MRAC-Inner-Loop), the [QUADM backstepping attitude loop](QUADM-Adaptive-Backstepping-Architecture), and [NMPC control architectures](NMPC-Control-Architecture). These pages explain how the control methods become interconnected UAV control loops and link directly to Fundamentals. |
| **Extending the simulator** | [Trace execution through the software](Simulator-Architecture-and-Execution-Flow), then follow the tutorial for [adding a controller](How-to-Add-a-Controller), [adding a UAV](How-to-Set-Up-A-New-UAV), or [adding a trajectory module](Simulator-Architecture-and-Execution-Flow#add-a-trajectory-module). |
| **Technical Reference** | [Open the detailed guide index](Technical-Reference), beginning with the [repository folder map](Repository-Folder-Map). Continue to the folder relevant to your work, from `config/` and `chrono-assets/` to the C++ implementation, engineering tools, and dependencies. |
| **Shared reference and contribution guidelines** | Check [supported platforms and controllers](Supported-Platforms-and-Controllers), [trajectory modules](Trajectory-Modules), and [coordinate frames, units, and timing](Coordinate-Frames-Units-and-Timing). Use [Troubleshooting](Troubleshooting) for problems and [Contributing to the Simulator](Contributing-to-the-Simulator) to prepare changes and evidence. |
| **AI reader and handover** | [Download the foundation and searchable Wiki reference](AI-Reader-and-Handover), then give them to an AI assistant with your task. The page explains what to attach and how to use the material. |

**Control architecture and software architecture answer different questions.** UAV Control System Architecture explains the signals, reference models, and feedback loops. Simulator Architecture and Execution Flow explains which software components construct those loops, call them, and advance the physical simulation. Technical Reference identifies the files and interfaces behind both.

## Choose a reading path

- **Run your first experiment:** installation → simulator use → mission configuration → results. The [ready-made missions](Supported-Platforms-and-Controllers#ready-made-missions) identify useful starting settings. Open the detailed configuration or log guide when you need a field-level explanation.
- **Understand or compare controllers:** Fundamentals → UAV Control System Architecture → the selected controller's parameters and logs. Check the definition of the tracking error and the experiment settings before comparing results.
- **Modify or extend the simulator:** Simulator Architecture and Execution Flow → the repository map → the relevant folder guide → the extension tutorial and contribution guidelines. Read paired C++ headers and source files together when changing an interface.

## Shared conventions and terminology

[Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) shows the common reference for interpreting signals across pages.
<!-- your comment here --Throughout the wiki, **[Formulation 1](Hybrid-MRAC-Formulation-1)** means the hybrid MRAC formulation from the **2023 paper**, and **[Formulation 2](Hybrid-MRAC-Formulation-2)** means the **book formulation used with NMPC**. [Reading material](Reading-Material) identifies the paper, book chapters, and NMPC manuscript explicitly. -->

---

# 🚁 Motivation

The scope of this simulator is to **bridge the gap between control theory and its application to UAV control systems**.

Multi-rotor UAVs, due to their relative simplicity and the simplicity of popular controllers for UAVs such as PID (proportional-integral-derivative), have been the focus for direct coding, testing, and tuning of control systems. However, as UAVs take on **more complex missions**—from last-mile delivery, exerting contact forces on surfaces, to transporting shared or fluid loads—the need for advanced control systems and rigorous testing grows.

Testing directly on hardware can be risky and inefficient. This simulator leverages the **high-fidelity physics engine [Project Chrono](https://github.com/projectchrono)** to enable realistic simulation of UAV dynamics and control.

> ✨ **Real-world success:** We tuned a PID controller using this simulator and successfully transferred gains to a real UAV, achieving a stable first takeoff! Minimal additional tuning was required—a testament to the simulator's fidelity. This achievement enthused us and motivated us to invest in this long-term project.

---

# 🧑‍🔬 About the Project

The principal investigator of ACSL (Advanced Control Systems Lab) at Virginia Tech, Dr. L'Afflitto, champions the open sharing of research outcomes. Sometimes, peer-reviewed papers just aren't enough! This project is a step toward greater transparency and collaboration.

---

# ⭐🧩 Key features

> Automated tuning through genetic algorithms (GA).

> Ability to text multiple simulation scenarios concurrently and faster than real time.

> Ability to test the same control system in model-in-the-loop (MIL), software-in-the-loop (SIL), and hardware-in-the-loop (HIL) scenarios for a seamless transition to flight.

> Balls that are free to roll in a case can be used as payloads. Payload dropping feature enabled.

> Payloads connected to the UAV by flexible ropes can be included. Chrono's finite-element analysis tools guarantee high-quality simulations

> A growing set of control systems, including PID, MRAC, geometric adaptive, and NMPC controllers.

> The [supported platforms](Supported-Platforms-and-Controllers) include quadcopters and VTOL UAVs.

> Enables high-fidelity modeling of arbitrary aerodynamic surfaces.

---

# ♊ About a Similar Project

This project closely mimics the [UAV_Sim_PyChrono](https://github.com/andrealaffly/UAV_Sim_PyChrono) project. 
However, key differences are worth noting.
This codebase allows considerably faster simulations, fluid payloads, and a more natural transition from simulation to flight.
<!-- In the future, these projects will be merged into a single framework; stay tuned!-->

---

# 🤝 Get Involved

We welcome new control systems, simulator features, documentation improvements, and constructive feedback from the aerospace and controls communities. See [Contributing to the Simulator](Contributing-to-the-Simulator) for how to prepare an edit, write review comments, and submit evidence.

---

<p align="center">
  <img src="images/ACSL_Logo_2.png" alt="Virginia Tech ACSL Logo" height="60"/>
</p>

<p align="center">
  <b>Enjoy exploring acsl-chrono-simulator!</b> <br>
  <em>Let's elevate UAV research together.</em>
</p>
