## 🔁 SIL and HIL Simulations

In **MIL** (model-in-the-loop, the default) the controller runs **inside** the simulator. In **SIL** and **HIL**, the simulator sends the vehicle state and trajectory reference to the external controller in [ACSL Flight Stack Winged](https://github.com/andrealaffly/ACSL-flightstack-winged).

| Mode | Where the flight stack runs |
|---|---|
| **SIL** (software-in-the-loop) | On the same computer as the simulator |
| **HIL** (hardware-in-the-loop) | On the UAV's companion computer, connected to the simulator over the network |

> [!IMPORTANT]
> Cloning and building the flight stack are covered in the **[ACSL Flight Stack Winged wiki](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki)**. This page covers what you need to set on each side to connect the two.

---

## How it works

The two programs run in **strict lockstep** over ROS 2. The simulator owns the clock, and the flight stack is the server.

| Phase | Simulator client | External flight-stack server |
|---|---|---|
| Handshake | Sends protocol version, platform, controller, and step size. | Accepts the matching setup or returns a reason for rejection. |
| Trajectory upload | Sends the sampled reference in chunks. | Stores the reference before control stepping begins. |
| Each step | Advances physics, sends time/state/reference, and waits. | Computes control and returns eight normalized motor-command slots. |
| Finish | Sends final time and step count. | Replies with the completed step count and closes the session. |

The simulator advances by the configured physics step and waits for the flight stack's reply before proceeding. Computation and network latency affect elapsed wall time. A step exchange that exceeds its timeout stops the run. See [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for the simulation clock and state conventions.

---

## Simulator side

1. In the GUI, go to **Settings → Load Mission** and load **`SIL_HIL Default`**. It enables the flight-stack loop, sets ROS domain ID `49`, and turns off terminal printing and physics logging.
2. On **Settings → Simulator**, check:

   | Setting | Value |
   |---|---|
   | `Enable Flightstack Loop` | ✅ on |
   | `Ros Domain Id` | Same as `LOCKSTEP_DOMAIN_ID` in the flight stack's `utils/start_lockstep.sh` (default `49`) |
   | **UAV Platform** and **Controller** | The **same** as `platform_of_choice` / `controller_of_choice` in the flight stack's `control_config.hpp` |
   | `Enable Biplane Frame Data` | Match the attitude and angular-rate frame expected by the flight stack controller. |
   | Trajectory module | The trajectory you want flown. It is uploaded to the flight stack. |
   | `Reduce Efficiency` (motor disturbances) | ❌ off. In SIL/HIL, motor failures are set in the flight stack's `flight_main_params.json` (`MotorFailureParams`). |
   | `Treat As Rigid Body` | ❌ off (not supported in SIL/HIL) |
   | `Log Network` | Optionally records the timing of successful step exchanges |

3. Save, then click **Run** on the Simulator page. You can start the simulator before or after the flight stack. It waits until the flight stack is up.

> [!NOTE]
> The simulator sets the ROS domain from `sim-config.yaml` itself; a separate `ROS_DOMAIN_ID` export is unnecessary for that choice. Keep the ROS runtime environment required by your build available. Application compilation and the external flight stack require their appropriate ROS environment setup.

With network logging enabled, use `network.log` for simulated step times, returned motor commands, and elapsed round-trip times. Keep those records with the simulator and flight stack settings. [Preserve a run that someone else can repeat](Reading-and-Preserving-Simulation-Results#preserve-a-run-that-someone-else-can-repeat).

---

## Flight stack side

For a controller transferred from native MIL, complete [the donor handoff](How-to-Add-a-Controller#prepare-a-controller-for-flight-stack-transfer) and [the flight-stack adaptation](https://github.com/andrealaffly/ACSL-flightstack-winged/wiki/Porting-a-Controller-from-the-Chrono-Simulator) before this connection procedure. Matching the selected key is necessary but does not establish identical equations, gains, initialized memory or output conversion. The native `mrac_geometric_2l` selection at simulator revision `41dc8b09e2021092e33547b55f7c702fa54ffe35` has no registered counterpart at the inspected flight-stack revision `60493176743d11c6d3ac034a22b61492efa8699e`.

At simulator revision `1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56`, the matching service schemas and launcher were identified in flight-stack **`dev` revision `e6613c16c789cdf87f6b1eb4624ffc35c133d11c`**. This is a source/schema match, not a claim of an executed SIL/HIL test. Use [Libraries and lockstep interfaces](Libraries-and-Lockstep-Reference#verified-counterpart-in-the-flight-stack) for the exact pair, service definitions, and checksums. Keep the simulator's attitude-frame setting consistent with the external controller; the handshake does not negotiate that setting.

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

## Technical details

[Libraries and lockstep interfaces reference](Libraries-and-Lockstep-Reference) · [C++ implementation reference](Cpp-Source-Reference) · [Simulation logs reference](Simulation-Logs-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

