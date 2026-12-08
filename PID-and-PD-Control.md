# PID and PD control

**Proportional–derivative (PD) control** uses position error to command a restoring acceleration and velocity error to damp the motion. **Proportional–integral–derivative (PID) control** adds an integral of position error. This third term allows the controller to sustain a correction at zero tracking error, as when a vehicle must counter a constant disturbance in hover.

The quadrotor biplane (QRBP) has three standalone controllers with fixed feedback gains. All three use PID for position. The attitude law depends on the selected controller.

## 1. Tracking a position command

Consider one translational axis. Let $p(t)$ be the measured position and $p_u(t)$ a twice-differentiable desired position. Write $v_u(t)=\dot p_u(t)$ and $a_u(t)=\ddot p_u(t)$. With the simulator’s measured-minus-desired convention, the position and velocity errors are $e(t)=p(t)-p_u(t)$ and $\dot e(t)=v(t)-v_u(t)$, where $v(t)=\dot p(t)$. The commanded acceleration is

$$
a_c(t)=a_u(t)-k_p e(t)-k_d\dot e(t)-k_i z(t),
\qquad \dot z(t)=e(t).
$$

The feedforward term $a_u(t)$ supplies the acceleration of the desired trajectory. At an instant when the vehicle crosses the desired position, the proportional term vanishes. The derivative term still opposes the relative velocity, damping the motion through the target. Setting $k_i=0$ gives the PD law.

To see what integral action changes, suppose the realized acceleration is $\ddot p(t)=a_c(t)+d$, where $d$ is a constant disturbance acceleration. With positive PD gains, the steady position error is $e_\infty=d/k_p$. With a stable PID loop, equilibrium requires $\dot z=0$, hence $e_\infty=0$. The stored integral then supplies the correction $-k_i z_\infty=-d$.

## 2. Choosing the gains

For the nominal axis with $d=0$, PD feedback gives $\ddot e+k_d\dot e+k_p e=0$. Choose a natural frequency $\omega_n>0$ to set the response speed and a damping ratio $\zeta>0$ to shape the transient. Matching the characteristic polynomial gives $k_p=\omega_n^2$ and $k_d=2\zeta\omega_n$.

With integral action, the characteristic polynomial is $s^3+k_d s^2+k_p s+k_i$. To retain the chosen pair of poles and place a third pole at $-\lambda$, with $\lambda>0$, match this polynomial to $(s+\lambda)(s^2+2\zeta\omega_n s+\omega_n^2)$. This gives

$$
k_d=2\zeta\omega_n+\lambda,\qquad
k_p=\omega_n^2+2\zeta\omega_n\lambda,\qquad
k_i=\lambda\omega_n^2.
$$

For example, $\omega_n=2$ rad/s and $\zeta=0.8$ give PD gains $k_p=4$ s⁻² and $k_d=3.2$ s⁻¹. A constant disturbance of $0.2$ m/s² then leaves a $5$ cm position error. Choosing $\lambda=0.4$ s⁻¹ gives PID gains $k_p=5.28$ s⁻², $k_d=3.6$ s⁻¹, and $k_i=1.6$ s⁻³. The ideal axis rejects the same disturbance asymptotically. These calculations assume that the commanded acceleration can be realized. In the UAV, attitude dynamics and motor limits also affect the response.

## 3. Where PID and PD enter the QRBP

The standalone position loop applies the vector form of the acceleration law to the user trajectory. It uses the nominal mass and gravity to convert that command into a force request, from which the controller obtains collective thrust and desired attitude. In the attitude loop, all three controllers use the difference between measured and desired body angular velocity for damping. [Position loop](MRAC-Outer-Loop#standalone-qrbp-position-loop) · [Attitude laws](MRAC-Inner-Loop#standalone-qrbp-attitude-feedback)

| Controller selection | Position feedback | Attitude feedback |
|---|---|---|
| `pid_omega` | PID | PID using Euler-angle error and its integral |
| `pid_quaternion` | PID | PD using the vector part of the quaternion error |
| `pid_geometric` | PID | PD using a weighted rotation-matrix error |

The QRBP geometric MRAC controller also uses a translational PID baseline. There, position and velocity feedback track the **reference-model trajectory**, and an adaptive force augments the baseline. The three standalone selections track the **user trajectory** directly. Section 3.8 of Andrea L’Afflitto’s *Robust Adaptive Systems* develops the baseline-augmentation principle. [Classical and robust MRAC](Classical-and-Robust-MRAC#7-augment-a-baseline-controller)

## 4. Tuning the QRBP in simulation

Start from the selected controller’s saved gains. Use a short hover followed by a smooth maneuver, and keep the trajectory, payload, command filters, and time step fixed across trials. In **Settings → Gains**, the effective gain for each matrix in `BASELINE` is `scaling_coef` times `matrix`.

1. **Tune attitude first.** Compare desired and measured attitude and body rate. On one axis, increase `KP_rotational` if tracking is slow and thrust margin is available. Adjust `KD_rotational` to damp oscillation while monitoring motor activity. For `pid_omega`, start with `KI_rotational` at zero and introduce integral action if a repeatable attitude offset persists.
2. **Tune position with attitude gains fixed.** Begin with zero `KI_translational` on the axis under study. Use the PD calculation in Section 2 to choose initial `KP_translational` and `KD_translational` values. Choose a position response slow enough for the attitude loop to follow. If the hover shows a persistent offset, introduce integral action and recheck the transient.
3. **Check the coupled response.** Compare overshoot, settling time, residual error, and per-motor thrust on the original maneuver and on a second trajectory. If the integral continues to grow while a motor remains at its thrust limit, reduce demand and repeat the trial before increasing integral gain. [Controller parameters and gain tuning](Controller-Parameters-and-Gain-Tuning)

For further reading on integral action, tuning, and windup, see the PID chapter in Karl J. Åström and Richard M. Murray’s *Feedback Systems*. [PID Control](https://fbswiki.org/wiki/index.php/PID_Control)
