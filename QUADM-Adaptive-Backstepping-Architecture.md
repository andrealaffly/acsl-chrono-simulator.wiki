# Adaptive backstepping on the medium quadcopter

Select platform `quadm` and controller `backstepping_geometric` for a translational MRAC outer loop and a geometric adaptive-backstepping attitude loop. Both the unconstrained and constrained modes use this same controller. The setting `BACKSTEPPING.use_constraint` in the gains file selects the rotational adaptive law. [Controller registry](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/include/sim-uav/sim-platforms/sim-controllers.hpp#L193-L210) · [Gains and mode selection](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/chrono-assets/parameters/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json#L158-L193)

## From a position command to a body moment

| Stage | Signals and computation |
|---|---|
| Position tracking | A translational reference model follows the user trajectory. Position and velocity error relative to that model drive a PID and feedforward force baseline. An MRAC correction gives the requested NED force $\mu$. |
| Thrust and attitude command | The collective thrust request is $T_c=\lVert\mu\rVert$. The desired third body axis is $-\mu/T_c$. This axis and the commanded heading define the desired rotation $R_d$. The construction requires nonzero force and a heading direction that is not parallel to this axis. |
| Desired angular motion | Fixed linear filters estimate the force derivative. The command generator forms $\dot R_d$ and the desired-frame rate $\Omega_d=(R_d^\top\dot R_d)^\vee$. A second set of fixed filters estimates $\dot\Omega_d$ for the moment calculation. |
| Attitude tracking | The controller combines measured attitude and body rate with $R_d$ and $\Omega_d$ to construct the virtual angular velocity and backstepping error below. |
| Allocation | The controller combines the requested body moment and collective thrust. In ordinary MIL, the QUADM mixer allocates four rotor thrusts, limits each thrust, and converts it into a normalized motor command. |

[Outer-loop calculation](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L317-L424) · [Command generator and filters](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L426-L510) · [Rotational law and allocation](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L512-L617)

Let $R\in\mathrm{SO}(3)$ map body coordinates into NED and let $\omega\in\mathbb R^3$ be the measured angular velocity in body coordinates. At each controller update, the inner loop computes

$$
Q=R_d^\top R,\qquad e_R=(\log Q)^\vee,\qquad
\alpha=Q^\top\Omega_d-\kappa e_R,\qquad s=\omega-\alpha .
$$

The vee operator maps a skew-symmetric matrix to its three-vector. The transported rate $Q^\top\Omega_d$ is expressed in the current body frame. The term $-\kappa e_R$ adds the angular motion requested to reduce the attitude error. Thus $s$ measures how closely the body follows the rate needed to correct its orientation. The body-moment request sums a geometric feedback and feedforward baseline with $-Ks-\widehat\Theta^\top\Phi_{\rm aug}$. Both modes use this moment law. The mode changes how the controller updates $\widehat\Theta$. [Attitude error, regressor, moment and update](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L512-L593)

## Select and inspect a mode

| Gains setting | What changes in the attitude loop | What to inspect in the controller log |
|---|---|---|
| `use_constraint: false` | The parameter update uses $s$ with identity metric and unit scale. | Compare `Backstepping s_x/y/z`, `Attitude error norm`, and the baseline and adaptive moments. The code stores zero in `Barrier h` in this mode. |
| `use_constraint: true` | The update uses the margin $h=s_{\max}^2-s^\top M s$. The code requires $s_{\max}>0$, positive diagonal $M$, and $h>0$ at each evaluation. An evaluation with $h\leq0$ raises a domain error. | Plot `Constraint alpha` and `Constraint limit s_max^2` together, or plot their difference, `Barrier h`. The smallest positive margin marks the closest sampled approach to the boundary. |

In the supplied gains, the constrained mode is enabled, $s_{\max}=0.5$, and $M=0.00015625\,I_3$ to the precision shown. Thus the boundary is at $\lVert s\rVert=40\ \mathrm{rad/s}$. The configured value $0.5$ is a radius in the weighted norm $\sqrt{s^\top M s}$. The attitude-angle error has its own log channel. [Gains](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/chrono-assets/parameters/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json#L182-L192) · [Barrier evaluation](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L542-L561) · [Log column names](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/src/sim-uav/sim-platforms/sim-quadm/controllers/backstepping-geometric/backstepping-geometric-quadm.cpp#L727-L772)

The presets `BACKSTEPPING_nominal` and `BACKSTEPPING_off_nominal` both select this controller for an aggressive figure-eight. The off-nominal preset varies motor 1 efficiency during part of the maneuver. To compare constraint modes, use the same preset and initial conditions for both runs, change only `use_constraint`, and save the gains with each log. This separates the effect of the barrier from the change in motor effectiveness. [Nominal mission](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/BACKSTEPPING_nominal/mission.txt) · [Off-nominal mission](https://github.com/andrealaffly/acsl-chrono-simulator/blob/d8c90e6f41a02b87e8d07425aeece8f718d6a43e/config/BACKSTEPPING_off_nominal/mission.txt)

For the control principle and further reading in Andrea L’Afflitto’s *Robust Adaptive Systems*, see Chapter 5, §§5.3, 5.4.2 and 5.5.3, for adaptive backstepping and the rigid-body example. Chapter 6, §§6.5.1–6.5.2 and 6.5.4, develops the fixed constraint and its robust variation. [Adaptive backstepping theory](Adaptive-Backstepping) · [Reading material](Reading-Material)
