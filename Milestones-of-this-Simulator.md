# Chronology


## Jump to Year
- [Chronology](#chronology)
  - [Jump to Year](#jump-to-year)
    - [2026](#2026)
    - [2025](#2025)



### 2026
- **July 2026**
  
    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now supports control system simulation for a 7" quadcopter.

    A Geometric Adaptive Control Framework on SO(3) has been added for the quadcopter UAV, enabling unified full-envelope trajectory tracking of position and attitude.

    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now includes a Vulkan-based visualization module.

    A new target-fps parameter significantly improves visualization performance.

    A real-time simulation throttle flag has been added, greatly accelerating both numerical simulation and visualization.


- **June 2026**
  
    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now supports control system simulation for a tailsitter VTOL UAV -- similar to the QRBP with larger wings and stablizers for lateral stability in forward flight.

    A Geometric Adaptive Control Framework on SO(3) has been added for the tailsitter UAV, enabling unified full-envelope trajectory tracking of position and attitude.

    A hybrid model reference adaptive controller has been added for the tailsitter UAV.

    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) can now simulate arbitrary motor failures and inefficiencies.


- **April 2026**
  
    A Geometric Adaptive Control Framework on SO(3) has been added for the QRBP UAV, enabling unified full-envelope trajectory tracking of position and attitude.


- **March 2026**
  
    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now includes a developer mode feature for applying thrust forces and moments directly at the UAV center of mass.

    Developer mode now supports single-step simulation progression, improving debugging of UAV and payload imports.


- **February 2026**
  
    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) can now simulate aerodynamic forces across arbitrary surfaces with high fidelity.


- **January 2026**
  
    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now includes a developer mode for debugging and testing.


---
### 2025
- **December 2025**
  
    An adaptive observer framework has been added for the QRBP UAV to estimate system states. A MATLAB helper script for tuning is available in `matlab-scripts/`.


- **November 2025**

    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now supports control system simulation for a QRBP (Quad-Rotor Biplane) VTOL UAV.

- **October 2025**

    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now includes two user-defined trajectory modules:

    - *Min-jerk polynomial trajectory module* — generates time-parameterized trajectories using MATLAB's minimum-jerk function, with a helper script in `matlab-scripts/`.
    - *Interpolation trajectory module* — generates time-parameterized trajectories using MATLAB transformation functions, with a helper script in `matlab-scripts/`.


- **September 2025**

    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now includes a dedicated UAV API for managing all UAV-related physics objects.

    The simulator can now generate experimental curves for arbitrary motor–propeller combinations from experimental data on a dedicated thrust stand and emulate PX4 control inputs using normalized signals for accurate digital twin behavior.

    A dedicated log file now records the states of each individual 6-DOF rigid body within the UAV.


- **August 2025**
    
    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now includes a `sim-scene` module for importing arbitrary environments.


- **June 2025**
  
    [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) now includes an executable bash script to install Project Chrono v9.0.1 and its dependencies.