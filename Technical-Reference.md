# Technical Reference

The Technical Reference is the detailed, file-oriented level of this wiki. It complements the conceptual explanations and practical workflows with the configuration fields, data formats, code interfaces, and implementation paths needed to inspect or extend the simulator.

Start with the [repository folder map](Repository-Folder-Map) if you are unfamiliar with the source tree. Otherwise, open the folder relevant to your task. Each guide links back to its introductory companion. In the sidebar, Technical Reference follows Fundamentals of feedback control and observation and precedes Publications. This overview is the first entry, followed by direct links to all eleven detailed guides.

## Detailed guides

| Folder or scope | Detailed guide | What it covers | Start with this overview or workflow |
|---|---|---|---|
| Repository root | [Repository folder map](Repository-Folder-Map) | The ten folders, paired headers and source, assets, execution paths, and tools. | [Simulator architecture and execution flow](Simulator-Architecture-and-Execution-Flow) |
| `config/` | [Configuration reference](Configuration-Reference) | The five active YAML files, mission presets, selection rules, physics, visualization, batches, and GA settings. | [Configuring missions and running batches](Configuring-Missions-and-Running-Batches) |
| `chrono-assets/` | [Assets reference](Assets-Reference) | Geometry, controller gains, polynomial JSON, sampled CSV, and their runtime consumers. | [Trajectory modules](Trajectory-Modules) and [controller parameters](Controller-Parameters-and-Gain-Tuning) |
| `scripts/` | [Scripts and graphical interface](Scripts-Reference) | Installer, GUI pages, mission editing, wrapper runs, GA handoff, and extension points. | [How to use the simulator](How-to-Use-the-Simulator) |
| `build/` | [Application build](Build-Reference) | Build products, explicit targets, launch working directory, dependency discovery, and troubleshooting. | [Installation](How-to-Install-Chrono) |
| `sim-log/` | [Simulation logs](Simulation-Logs-Reference) | Run directories, physics and controller schemas, gains copies, network timing, and GA records. | [Reading and preserving results](Reading-and-Preserving-Simulation-Results) |
| `include/` | [C++ headers and interfaces](Cpp-Headers-Reference) | Registries, class contracts, controller state declarations, utility headers, and paired implementations. | [Adding a controller](How-to-Add-a-Controller) and [software execution](Simulator-Architecture-and-Execution-Flow) |
| `src/` | [C++ implementation](Cpp-Source-Reference) | Startup, physics/control order, actuation, source modules, and concrete extension paths. | [Simulator architecture and execution flow](Simulator-Architecture-and-Execution-Flow) |
| `matlab-scripts/` | [MATLAB engineering tools](MATLAB-Tools-Reference) | Trajectory generation, calibration, observer/differentiator parameter blocks, and symbolic regressors. | [Trajectory modules](Trajectory-Modules) and [controller parameters](Controller-Parameters-and-Gain-Tuning) |
| `python-modules/` | [GA gain tuning: Python reference](Python-Gain-Tuning-Reference) | Nonconvex, gradient-free gain optimization; hot starts; Cholesky encoding; GA operators and NSGA-II; simulation objectives, scheduling, recovery, and reports. | [Controller parameters and gain tuning](Controller-Parameters-and-Gain-Tuning) |
| `libraries/` | [Libraries and lockstep interfaces](Libraries-and-Lockstep-Reference) | Dependency pins, build integration, ROS service schemas, and matching external interfaces. | [SIL and HIL simulations](SIL-and-HIL-Simulations) and [installation](How-to-Install-Chrono) |

## Follow a task across folders

- **Transfer a controller:** use [How to Add a Controller](How-to-Add-a-Controller#port-between-simulator-platforms) for an aircraft change within the simulator, or its [flight-stack handoff](How-to-Add-a-Controller#prepare-a-controller-for-flight-stack-transfer) for an application change. The receiving wiki owns target integration; [Two-layer MRAC](Two-Layer-MRAC#quadm-implementation-map) owns the worked donor's state/gain map.

- **Reproduce a mission:** configuration → assets → scripts/build → simulation logs. Keep the selected trajectory and gains with the run-specific settings and results.
- **Change a controller:** read the [UAV control architecture](UAV-Control-System-Architecture) and the relevant [Fundamentals module](Fundamentals-of-Feedback-Control-and-Observation), then follow C++ headers → C++ source → gains assets → controller logs. The source and header references describe implementation contracts; the Fundamentals modules describe the assumptions behind the control law.
- **Create a trajectory:** MATLAB tools → the correct JSON or CSV asset format → configuration → the runtime trajectory consumer. The 37-column LVI CSV and the polynomial generator's 27-column MATLAB CSV serve different consumers.
- **Extend GA gain tuning:** follow the [GA reference](Python-Gain-Tuning-Reference) through gain encoding, evolutionary search, simulation evaluation, and reports. Use scripts and logs for the launch and scoring interfaces, and [Reading material](Reading-Material#genetic-algorithm-gain-tuning) for Chapter 3 of the adaptive-control book.
- **Extend external control:** use libraries and lockstep interfaces with the C++ implementation for SIL/HIL.

## Common conventions and source scope

Use [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) as the common convention reference, [Supported Platforms and Controllers](Supported-Platforms-and-Controllers) for available selections, and [Reading and Preserving Simulation Results](Reading-and-Preserving-Simulation-Results) for the experiment record and interpretation of scores. Source-specific tables repeat field names only where needed to explain a file contract.

The original technical-reference snapshot uses simulator revision [`1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56). The GA gain-tuning reference and the GA-related sections of its companion pages were updated against [`1bd727982e0c361529c6c93a4a650a8c834a6034`](https://github.com/andrealaffly/acsl-chrono-simulator/tree/1bd727982e0c361529c6c93a4a650a8c834a6034). Each page identifies its source scope; other sections retain their pinned revisions. The procedures follow inspected code and data and do not establish a completed build or flight on every supported setup. Record the revision and actual dependencies used in your experiment, and check the corresponding contracts when working on another revision.

Throughout the reference, hybrid MRAC **[Formulation 1](Hybrid-MRAC-Formulation-1)** is the 2023-paper formulation; **[Formulation 2](Hybrid-MRAC-Formulation-2)** is the book formulation used with NMPC. Repository identifiers such as `mrac_hybrid` and `nmpc_hybrid` retain their exact spelling. See [Reading material](Reading-Material) for the explicit book and paper citations.

Return to [Home](Home) for the complete wiki structure, or use [Contributing to the Simulator](Contributing-to-the-Simulator) when preparing an extension.
