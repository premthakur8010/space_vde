# System Overview

The Space Docking System splits simulation physics, 3D visualization, and physical hardware control into **decoupled processes** connected over non-blocking IPv4 UDP sockets.

This separation ensures:
1. **Deterministic Physics Timing:** OpenGL frame rendering, ImGui dialogs, and disk logging never block the `1000 Hz` (`1 ms`) physics loop.
2. **Hardware-in-the-Loop (HIL) Transparency:** `physics_engine` runs the exact same closed-loop interface regardless of whether physical VDE laboratory hardware is streaming telemetry on UDP `:5005` (`HIL` mode) or running standalone in pure software (`SIL` mode).
3. **Single Source of Truth:** Data structures, math utilities, and binary UDP datagrams are defined once in `space_vde/` and compiled directly into `vde_sim`.

---

## 1. System Block Diagram

```text
+------------------------------------------+   UDP :5001 (RunConfigPacket, 261 B, on UI actions)   +------------------------------------------+
|        3D Visualizer & Console           | ------------------------------------------------------> |             Dynamics Engine              |
|               (vde_sim)                  |                                                         |             (physics_engine)             |
|   OpenGL 4.5 + Dear ImGui/ImPlot @ 120Hz | <------------------------------------------------------ |         Master Loop @ 1000 Hz            |
|  - VDE Window (3D hexapod + load cells)  |   UDP :5002 (StatePacket, 1049 B @ 125 Hz)              |  - 6-DOF Symplectic Euler integrator     |
|  - Spacecraft Window & Analysis (12 plot)|                                                         |  - Contact gating & HIL pose blending    |
|  - STORE RUN / REPLAY / EDIT XML         |                                                         |  - simulation.log + async CSV logger     |
+------------------------------------------+                                                         +------------------------------------------+
         |                                                                                             |                                    ^
         | (Offline CSV playback from space_vde/logs/*.csv)                                            | UDP :5006                          | UDP :5005
         v                                                                                             | HardwareCommandPacket              | HardwareTelemetryPacket
  [space_vde/logs/*.csv]                                                                               | (105 B @ 500 Hz)                   | (225 B @ 500 Hz)
                                                                                                       v                                    |
                                                                                                     +------------------------------------------+
                                                                                                     |          Physical VDE Hardware           |
                                                                                                     |            (500 Hz Controller)           |
                                                                                                     +------------------------------------------+
```

*(For local testing without physical lab hardware, `run_simulation_with_emulator` substitutes a loopback emulator process on the `:5005`/`:5006` UDP ports.)*

---

## 2. Single Source of Truth Header Chain

```text
space_vde/include/space_docking/dynamics_engine/Types.hpp
  |   Vector3, Quaternion, Matrix3, EulerAngles, Pose, ForceTorque,
  |   BodyState, RelativeState, VdeState, SpacecraftState, ErrorCode, kMinQuatNormSq
  v
space_vde/include/space_docking/network/Protocol.hpp
  |   #pragma pack(push, 1) UDP datagrams + static_assert byte-size checks
  v
ui-space-docking-system-refactored/include/Client.hpp
      Includes Protocol.hpp & MathUtils.hpp directly (zero duplicated structs)
```

---

## 3. Core Subsystems

### Dynamics Engine (`space_vde/` -> `physics_engine`, `1000 Hz`)
- **`DynamicsEngine`:** Coordinates `SpacecraftDynamics` (Chaser & Target bodies), `RelativeKinematics`, `SpacecraftPoseComputation`, `TelemetryAccumulator`, and `CsvLogger`.
- **`dynamics_engine_main.cpp`:** Owns the `1000 Hz` hybrid yield/spin-wait loop, non-blocking UDP sockets (`:5001`, `:5002`, `:5005`, `:5006`), `VdeState` workspace mapping, and `contactActive` load-cell gating.
- **`XmlConfigLoader` & `DefaultConfig`:** Loads `simulation_config.xml` and protects `default.xml` against accidental edits.

### 3D Visualizer & Telemetry Console (`ui-space-docking-system-refactored/` -> `vde_sim`, `120 Hz`)
- **`VisualizationClient` & `AppState` (`Client.hpp/.cpp`):** Non-blocking UDP client (drains stale packets, keeps newest), plottable `ParameterRegistry`, `ReplayPlayer`, and UI command queue.
- **`Renderer` (`Renderer.hpp/.cpp`):** OpenGL 4.5 `4x` MSAA off-screen framebuffers rendered into Dear ImGui windows (`VDE View`, `Spacecraft View`).
- **`UiWindows` (`UiWindows.hpp/.cpp`):** Hosts the two 3D viewports, 12-chart live `Analysis` window (`30 s` rolling plots), `EDIT XML`, `STORE RUN`, and offline `REPLAY`.

---

## 4. Multi-Rate Loop Coupling

| Process / Stream | Rate | Period | Why This Rate |
|---|---|---|---|
| `physics_engine` main loop | `1000 Hz` | `1.0 ms` | Small integration step bounds Symplectic Euler error and prevents stiff contact overshoot. |
| HIL Hardware UDP link (`:5005`/`:5006`) | `500 Hz` | `2.0 ms` | Matches VDE Stewart platform servo rate (`tickCount % 2 == 0`). |
| `StatePacket` broadcast (`:5002`) | `125 Hz` | `8.0 ms` | Exact `8:1` divisor of `1000 Hz`, slightly above display refresh rate. |
| `vde_sim` render & ImGui loop | `120 Hz` | `8.33 ms` | Smooth interactive 3D rendering and live plotting. |

---

## 5. End-to-End Runtime Flow

1. **Idle Ready (`T = 0.0 s`):** `physics_engine` loads XML, clears `simulation_trajectory.csv` and writes headers, binds UDP ports, and holds paused at `T = 0.0 s` while streaming initial `StatePacket` frames (`125 Hz`).
2. **Active Docking (`START SIM`):** Clicking `START SIM` starts `DynamicsEngine::step(0.001)`. Every millisecond, physics updates spacecraft positions/orientations and enqueues a telemetry row to `CsvLogger` (written to disk by a background thread).
3. **Contact & Closed-Loop Response:** While `contactActive == 0`, pre-contact sensor noise is displayed in UI plots without affecting motion. When physical VDE load cells report `contactActive == 1`, contact forces enter `DynamicsEngine::step()`, decelerating and rebounding the Chaser.
4. **Archiving & Offline Playback:** Clicking **`STORE RUN`** copies `simulation_trajectory.csv` to a named file inside `space_vde/logs/`. Clicking **`REPLAY`** lets `vde_sim` animate and plot any saved CSV offline via `ReplayPlayer` without needing `physics_engine` running.
