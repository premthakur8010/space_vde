# Runtime Data Flow, Timing & CSV Logging

This guide traces what happens from the moment you start the programs until docking contact and replay — including exact loop rates, what packets move where, how contact rebound works, and how CSV logging runs without slowing down physics.

---

## 1. What Happens at Startup

When `physics_engine` starts:
1. **Timer precision (Windows):** Calls `timeBeginPeriod(1)` so Windows wakes threads every **1 ms** instead of its default **15.6 ms**. *(Linux already has high-resolution kernel timers.)*
2. **Default config check:** Verifies `space_vde/config/default.xml` matches the factory copy compiled inside the executable (`DefaultConfig.hpp`). If missing or edited, it restores it automatically.
3. **Load XML & Reset State:** Reads `simulation_config.xml`, places Chaser (`100 mm`) and Target (`650 mm`) at `T = 0.0 s`, and opens `logs/simulation_trajectory.csv` (clearing any old active log and writing the header row).
4. **Open UDP Sockets & Wait Ready:** Opens ports `5001`, `5002`, `5005`, `5006` and sends an initial pose command to hardware. Unless `--auto-start` is used, physics stays **paused at `T = 0.0 s`** until you click **`START SIM`** in `vde_sim` (meanwhile still keeping hardware watchdogs happy at 500 Hz and updating the UI at 125 Hz).

---

## 2. Exact Update & Networking Schedule

| How Often | Where | What Happens |
|---|---|---|
| **Every `1 ms` (`1000 Hz`)** | `physics_engine` main loop | 1. Checks UDP `:5001` for UI commands (`START SIM`, `RESET`, `RELOAD XML`, mass/inertia edits).<br>2. Drains UDP `:5005` for the latest `HardwareTelemetryPacket` (`225 B`) from the Hardware Emulator / lab hardware.<br>3. If running, advances physics by `dt = 0.001 s` (`DynamicsEngine::step`) and sends 1 row to the CSV logger (`logdecimation = 1`). |
| **Every `2 ms` (`500 Hz`)** | `physics_engine` (`tickCount % 2`) & `HardwareEmulator` | `physics_engine` sends a `HardwareCommandPacket` (`105 B`) on UDP `:5006` telling hardware the current relative docking pose and speed. Every `2 ms`, `HardwareEmulator` moves its 6 simulated legs, checks for plate contact, and sends `225 B` sensor telemetry back on UDP `:5005`. |
| **Every `8 ms` (`125 Hz`)** | `physics_engine` (`tickCount % 8`) | Sends a `StatePacket` (`1049 B`) to `vde_sim` on UDP `:5002` with 3D positions, orientations, velocities, and live load-cell forces. |
| **Every `8.33 ms` (`120 Hz`)** | `vde_sim` UI | Grabs the newest `StatePacket`, updates the scrolling `30 s` graphs, and redraws the OpenGL 3D window. |
| **Every `500 ms` (`2 Hz`)** | `physics_engine` console | Prints current time, relative distance, closing speed, and yaw in the terminal. |

### How Exact 1 ms Timing Is Kept
At the end of every cycle, if time remains before the `1 ms` deadline:
- While more than `200 us` remain, it yields the CPU so `vde_sim` and `HardwareEmulator` can run smoothly.
- For the last `200 us`, it busy-waits on the high-resolution clock (`steady_clock`) so the next physics step starts right on time.

---

## 3. What Goes to Hardware vs. What Goes to the UI

### Received From Hardware / Emulator (`225 B` on UDP `:5005`)
Every 2 ms, `applyHardwareTelemetry()` unpacks:
- **Measured pose (`measuredRelativePose`):** Where the Stewart platform encoders say the platform is right now.
- **6 actuator leg lengths (`legLengths[6]`):** Individual stroke lengths in meters.
- **Load-cell forces & torques (`gspForceTorque`, `fspForceTorque`):** Contact push and twisting moments (`torque` first, `force` second).
- **Contact flag (`contactActive`):** `1` when docking plates touch, `0` in open space.

### Pre-Contact Noise Filtering
Real force sensors (and `HardwareEmulator`) always have tiny random background noise (`~0.5 N`) even when nothing is touching. `physics_engine` handles this cleanly:
- **Sent to UI:** Raw sensor forces are **always** forwarded to `vde_sim` so you see realistic live sensor readings on the gauges.
- **Sent to Physics:** Forces are only fed into `DynamicsEngine` when **`contactActive == 1`**, so pre-contact noise never pushes the Chaser around before actual impact.

### Sent to 3D UI (`1049 B` on UDP `:5002`)
`StatePacket` sends `vde_sim` the relative Chaser/Target docking pose, clamped VDE testbed coordinates, raw load-cell wrenches, individual spacecraft ECI states, and whether the simulation is `Paused` or `Running`.

---

## 4. Closed-Loop Post-Contact Physics (How Rebound Happens)

The physical hardware (or emulator) only supplies **contact forces**; **`physics_engine` calculates the spacecraft bounce**:

1. **Free Approach (`T = 0` to `11 s`):** Chaser moves forward at `+0.050 m/s` from `-0.550 m` toward `0.000 m`. `contactActive` is `0`, so speed stays constant.
2. **Impact (`T = 11 s`):** Chaser reaches `0.000 m` and the docking interfaces meet. The emulator's contact sensors compress and report a negative resistive force (`Fx < 0`) back to `physics_engine` on `:5005`.
3. **Deceleration & Turnaround (`T = 11` to `11.5 s`):** `physics_engine` applies Newton's Law (`a = Fx / mass`). Forward speed slows from `+0.050 m/s` down to `0.000 m/s` (at ~`+18 mm` penetration) and reverses direction.
4. **Rebound & Retraction (`T = 11.5` to `12+ s`):** Chaser's velocity becomes negative (`~-0.088 m/s`), moving away from Target. `physics_engine` sends those retreating positions to `:5006`, so the Stewart platform legs retract smoothly. Once separation returns past `0.0 m`, `contactActive` drops back to `0` and Chaser glides backward cleanly.

---

## 5. How CSV Logging & Replay Work

### Why Logging Uses a Background Thread (`CsvLogger`)
Writing directly to disk inside a `1000 Hz` loop can randomly stall for 5–50 ms (due to Windows disk flushes or antivirus checks). To prevent timing hiccups:
1. Inside the 1 ms loop, `TelemetryAccumulator` collects each step. Every `logdecimation` steps (default **`1` = every `1 ms`**), it packs a 28-column snapshot.
2. `CsvLogger::log()` drops that snapshot into an in-memory queue (`< 50 ns`, capped at `20,000` queued rows).
3. A separate background thread drains the queue and writes lines to `space_vde/logs/simulation_trajectory.csv` without ever blocking physics. Stopping `physics_engine` (`Ctrl+C`) flushes all remaining rows cleanly.

### Logged Time Columns Explained
- **`timestamp_s`:** Simulated physics time (`stepCount * 0.001 s`). Advances by exact `0.001 s` per step.
- **`wall_time_s`:** Real-world elapsed seconds on your computer clock (`steady_clock`) since clicking `START SIM` / `RESET`. Matches `timestamp_s` 1:1 when running in real time.
- **`cycle_period_us`:** Actual time taken between the start of two back-to-back loops in microseconds (target = `1000.0 us`; `0.0` on the very first step).
- **`cycle_overrun`:** `1` if `cycle_period_us > 1100.0 us` (>10% late), otherwise `0`.

### Saving Runs (`STORE RUN`) & Replaying (`REPLAY`)
- Each fresh launch or **`RESET (T=0)`** clears `simulation_trajectory.csv` so the new run starts clean.
- Click **`STORE RUN`** in `vde_sim` to copy the current recorded CSV to a named file (`space_vde/logs/<your_name>.csv`) before resetting.
- Click **`REPLAY`** (works anytime, even right after opening the UI before clicking `START SIM`) to pick any saved `.csv` file from `space_vde/logs/`. `ReplayPlayer` loads the recorded rows, smoothly interpolates positions and orientations at your chosen playback speed (`0.25x`–`4x`), and drives both 3D views and telemetry plots.
