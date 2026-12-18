# System Overview

The Space Docking System splits simulation physics, 3D visualization, and physical hardware control into **separate programs** that communicate over local or LAN UDP messages.

Separating them gives three practical benefits:
1. **Steady physics timing:** Drawing 3D graphics, handling UI clicks, or writing log files to disk never stalls the `1000 Hz` (`1 ms`) physics calculations.
2. **Hardware-in-the-Loop (HIL) transparency:** `physics_engine` sends and receives the exact same UDP hardware packets whether physical VDE laboratory hardware is plugged in on UDP `:5005`/`:5006` (`HIL` mode) or disconnected (`SIL` software-only mode).
3. **One shared data contract:** Data structs, unit conversions, and network packet layouts are written once in `space_vde/` and compiled directly into both programs so data never disagrees across boundaries.

---

## 1. System Block Diagram

![Space VDE - System Architecture](./images/system-architecture.jpg)

*(When physical lab hardware is not connected, launching `run_simulation_with_emulator` starts a standalone loopback emulator process on UDP `:5005`/`:5006` so the full HIL loop can be tested locally.)*

---

## 2. Single Source of Truth (Shared Header Design)

Instead of keeping separate copies of data structures and UDP packets in the physics engine and UI, every shared type is defined **once** inside `space_vde/` and compiled directly into both executables. This eliminates silent field-order mismatches, duplicate struct maintenance, or unit drift across process boundaries:

- **`Types.hpp` (Canonical Physics Types):** Defines all core SI-unit structures (`Vector3`, `EulerAngles`, `Matrix3`, `Quaternion`, `Pose`, `ForceTorque`, `RelativeState`, `VdeState`, `SpacecraftState`) and `ErrorCode` values once.
- **`Protocol.hpp` (Binary Wire Contracts):** Includes `Types.hpp` directly to define `#pragma pack(push, 1)` little-endian UDP datagrams (`RunConfigPacket`, `StatePacket`, `HardwareCommandPacket`, `HardwareTelemetryPacket`) and verifies exact byte sizes at compile time with `static_assert`.
- **`MathUtils.hpp` & `Client.hpp` (UI Reuse):** `vde_sim` (`Client.hpp`) directly includes `Protocol.hpp` and `MathUtils.hpp` (`quatToEuler`, `eulerToQuat`), ensuring live UDP telemetry and offline CSV replay share the exact same types, packet layout, and rotation conversions.

![Single Source of Truth - Header Chain](./images/single-source-of-truth.jpg)

---

## 3. Core Subsystems (What Each Program Does)

### Dynamics Engine (`space_vde/` -> `physics_engine`, `1000 Hz`)
`physics_engine` is the simulation brain. Every `1 ms`, it calculates where both spacecraft are, handles hardware contact forces, updates the UI, and records the trajectory:

- **`dynamics_engine_main.cpp` (Main Loop & UDP Sockets):** Manages the exact `1 ms` timing loop, checks UDP port `:5001` for UI commands (`START`, `RESET`, `RELOAD XML`), reads hardware feedback on UDP `:5005`, sends commanded poses back to hardware on `:5006` at `500 Hz`, and broadcasts UI state snapshots on `:5002` at `125 Hz`.
- **`DynamicsEngine`:** Coordinates the whole physics step in order — gathers forces for Chaser and Target, moves both spacecraft (`SpacecraftDynamics`), applies hardware encoder offsets (`SpacecraftPoseComputation`), calculates relative docking separation (`RelativeKinematics`), and hands each row to `CsvLogger`.
- **`XmlConfigLoader` & `DefaultConfig`:** Reads `simulation_config.xml` on startup/reload and verifies `default.xml` against built-in defaults so factory reset settings are never lost or corrupted.

### 3D Visualizer & Operator Console (`ui-space-docking-system-refactored/` -> `vde_sim`, `120 Hz`)
`vde_sim` is the interactive desktop application used to watch, inspect, configure, and replay runs:

- **Live UDP Link (`VisualizationClient` & `AppState`):** Listens on UDP `:5002` and drains older queued packets so the screen always draws the newest snapshot from `physics_engine`, while sending button clicks and config edits back to `:5001`.
- **3D Rendering (`Renderer`):** Draws two interactive 3D OpenGL scenes — the **VDE View** (showing the 6-legged Stewart platform moving vertically between floor base `B_sp` and the overhead gantry) and the **Spacecraft View** (showing Chaser approaching Target).
- **Panels, Live Plots & Tools (`UiWindows`):** Displays live numbers and a 12-graph **Analysis** window (`30 s` rolling history), provides `EDIT XML` for changing parameters in-app, `STORE RUN` for saving `simulation_trajectory.csv` under a custom name, and offline `REPLAY` (via `ReplayPlayer`) to play back saved CSV files even when `physics_engine` is closed.

---

## 4. Multi-Rate Loop Coupling

| Process / Stream | Rate | Period | Why This Rate |
|---|---|---|---|
| `physics_engine` main loop | `1000 Hz` | `1.0 ms` | Small integration step keeps Symplectic Euler error small and prevents stiff contact overshoot. |
| HIL Hardware UDP link (`:5005`/`:5006`) | `500 Hz` | `2.0 ms` | Matches VDE Stewart platform servo rate (`tickCount % 2 == 0`). |
| `StatePacket` broadcast (`:5002`) | `125 Hz` | `8.0 ms` | Exact `8:1` divisor of `1000 Hz`, slightly above screen refresh rate. |
| `vde_sim` render & ImGui loop | `120 Hz` | `8.33 ms` | Smooth interactive 3D rendering and live plotting. |

---

## 5. End-to-End Runtime Flow

1. **Idle Ready (`T = 0.0 s`):** `physics_engine` loads XML, clears `simulation_trajectory.csv` and writes headers, binds UDP ports, and holds paused at `T = 0.0 s` while streaming initial `StatePacket` frames (`125 Hz`).
2. **Active Docking (`START SIM`):** Clicking `START SIM` starts `DynamicsEngine::step(0.001)`. Every millisecond, physics updates spacecraft positions/orientations and enqueues a telemetry row to `CsvLogger` (written to disk by a background thread).
3. **Contact & Closed-Loop Response:** While `contactActive == 0`, pre-contact sensor noise is displayed in UI plots without affecting motion. When physical VDE load cells report `contactActive == 1`, contact forces enter `DynamicsEngine::step()`, decelerating and rebounding the Chaser.
4. **Archiving & Offline Playback:** Clicking **`STORE RUN`** copies `simulation_trajectory.csv` to a named file inside `space_vde/logs/`. Clicking **`REPLAY`** lets `vde_sim` animate and plot any saved CSV offline via `ReplayPlayer` without needing `physics_engine` running.
