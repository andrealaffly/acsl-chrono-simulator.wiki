## 🔁 SIL and HIL Simulations

In **MIL** (model-in-the-loop, the default) the controller runs **inside** the simulator. In **SIL** and **HIL** the simulator hands control to the [ACSL Flight Stack Winged](https://github.com/andrealaffly/ACSL-flightstack-winged), which runs the controller exactly as it would on the real UAV:

| Mode | Where the flight stack runs |
|---|---|
| **SIL** (software-in-the-loop) | On the same computer as the simulator |
| **HIL** (hardware-in-the-loop) | On the UAV's companion computer, connected to the simulator over the network |

> [!IMPORTANT]
> Cloning and building the flight stack are covered in the **[ACSL Flight Stack Winged wiki](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki)**. This page covers what you need to set on each side to connect the two.

---

## How it works

The two programs run in **strict lockstep** over ROS 2. The simulator owns the clock, and the flight stack is the server.

```text
 acsl-chrono-simulator (client)                     ACSL flight stack (server, lockstep node)
 ─────────────────────────────                      ─────────────────────────────────────────
 1. Handshake: protocol version, platform,  ───►    checks protocol / platform / controller / step size
    controller, step size                   ◄───    accepted, or rejected with the reason
 2. Upload the reference trajectory         ───►    the flight stack tracks the simulator's trajectory
 3. Every step: time + UAV state + reference ───►   runs its controller
                                             ◄───   8 normalized motor commands
 4. Finish: final time and number of steps  ───►    checks the step count, shuts down cleanly
```

Because the simulator waits for every reply, the results don't depend on CPU or network speed.

---

## Simulator side

1. In the GUI, go to **Settings → Load Mission** and load **`SIL_HIL Default`**. It enables the flight-stack loop, sets ROS domain ID `49`, and turns off terminal printing and physics logging.
2. On **Settings → Simulator**, check:

   | Setting | Value |
   |---|---|
   | `Enable Flightstack Loop` | ✅ on |
   | `Ros Domain Id` | Same as `LOCKSTEP_DOMAIN_ID` in the flight stack's `utils/start_lockstep.sh` (default `49`) |
   | **UAV Platform** and **Controller** | The **same** as `platform_of_choice` / `controller_of_choice` in the flight stack's `control_config.hpp` |
   | Trajectory module | The trajectory you want flown. It is uploaded to the flight stack. |
   | `Reduce Efficiency` (motor disturbances) | ❌ off. In SIL/HIL, motor failures are set in the flight stack's `flight_main_params.json` (`MotorFailureParams`). |
   | `Treat As Rigid Body` | ❌ off (not supported in SIL/HIL) |
   | `Log Network` | Optional: logs the timing of every exchange |

3. Save, then click **Run** on the Simulator page. You can start the simulator before or after the flight stack. It waits until the flight stack is up.

> [!NOTE]
> The simulator sets the ROS domain from `sim-config.yaml` itself, so you do not need to source ROS 2 or export `ROS_DOMAIN_ID` before launching it.

---

## Flight stack side

Build the flight stack first by following the [flight stack wiki](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki). Then:

1. In `src/acsl_flight/include/config/global_config.hpp`, set:

   ```cpp
   #define SIMULATION_LOCKSTEP 1
   ```

2. In `src/acsl_flight/include/config/control_config.hpp`, select the **same platform and controller** as the simulator.
3. Rebuild with `colcon`.
4. Start the lockstep node:

   ```bash
   ./utils/start_lockstep.sh
   ```

   It refuses to start unless `SIMULATION_LOCKSTEP` is `1`, then prints `Waiting for the simulator handshake...`.

> [!NOTE]
> Restart `start_lockstep.sh` for **every** simulation run. Once a run has started, the lockstep node rejects new handshakes, and it shuts down by itself when the simulator finishes.

### HIL

Run the flight stack on the companion computer and the simulator on your desktop:

- Put both on the **same network**.
- Use the **same ROS domain ID** on both.
- `start_lockstep.sh` already forces ROS 2 traffic over UDP (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`).

Consider enabling `Throttle Real Time` on the Physics tab if you want the run paced like a real flight.

---

## Common handshake errors

The simulator prints `[SIMBRG]: HIL / SIL handshake failed:` followed by the flight stack's reason:

| Reason | Fix |
|---|---|
| `Protocol version mismatch` | The `acsl_lockstep_interfaces` package differs between the two repos. Update both to the same version. The simulator's copy is in `libraries/chrono-ros-messages/` and is rebuilt by `installer.py`. |
| `Platform mismatch` / `Controller mismatch` | Make the simulator's Settings match `control_config.hpp`, or the other way round. |
| `Lockstep already running` | Restart `start_lockstep.sh` before each run. |
| Simulator keeps printing `HIL / SIL: still waiting for the flightstack...` | The flight stack isn't running, the domain IDs differ, or (HIL) the machines can't reach each other. |
