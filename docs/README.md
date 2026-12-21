# Virtual Docking Environment (VDE) — Technical Documentation

Engineering documentation for the **Space Docking System / Virtual Docking Environment (VDE)**.

The system consists of a deterministic `1000 Hz` 6-DOF Dynamics Engine (`physics_engine` in `space_vde/`) and a `120 Hz` OpenGL 4.5 3D visualizer and replay console (`vde_sim` in `ui-space-docking-system-refactored/`), communicating over non-blocking UDP with each other and with the physical VDE Stewart platform hardware (`500 Hz`).

---

## Documentation Index

| Document | Focus |
|---|---|
| **[getting-started.md](./getting-started.md)** | Prerequisites, Windows/Linux CMake builds, CTest verification, and launching simulations. |
| **[system-overview.md](./system-overview.md)** | Decoupled process architecture, Single Source of Truth headers (`Types.hpp` -> `Protocol.hpp` -> `Client.hpp`), loop rates, and runtime dataflow. |
| **[data-model-and-coordinate-frames.md](./data-model-and-coordinate-frames.md)** | Canonical `Types.hpp` structs, SI vs. XML units, Chaser/Target/Relative docking frames, VDE `B_sp -> P_sp` workspace mapping, and rotation rules. |
| **[dynamics-engine.md](./dynamics-engine.md)** | `1000 Hz` physics loop call tree, Newton-Euler & Symplectic Euler equations with C++ code, quaternion kinematics, HIL pose blending, contact gating, and `1 ms` timing. |
| **[ui-visualizer.md](./ui-visualizer.md)** | `120 Hz` OpenGL 4.5 + Dear ImGui/ImPlot UI architecture: startup & frame pacing, `AppState` command queue, 4x MSAA rendering pipeline, `DockLayout`, scrolling plots, and modal dialogs. |
| **[network-communication.md](./network-communication.md)** | UDP ports (`5001`, `5002`, `5005`, `5006`), binary packet contracts (`RunConfigPacket`, `StatePacket`, `HardwareCommandPacket`, `HardwareTelemetryPacket`), and lab hardware integration. |
| **[telemetry-and-logging.md](./telemetry-and-logging.md)** | Diagnostic log (`simulation.log`), asynchronous off-thread CSV logger (`CsvLogger`), loop-timing metrics, and `STORE RUN` archiving. |
| **[error-codes.md](./error-codes.md)** | `ErrorCode` (`Types.hpp`), `DefaultFileStatus` (`DefaultConfig.hpp`), and UI socket status codes (`Client.hpp`). |
| **[csv-format-reference.md](./csv-format-reference.md)** | 28-column CSV trajectory schema, units, numeric precision, and `ReplayPlayer` compatibility rules. |
| **[replay-system.md](./replay-system.md)** | Offline CSV parsing, `O(log N)` frame lookup, linear + shortest-arc quaternion interpolation, workspace mapping, and transport bar controls. |
| **[configuration-reference.md](./configuration-reference.md)** | `simulation_config.xml` parameters, `default.xml` tamper protection, runtime reload (`EDIT XML` / `RELOAD XML`), and `physics_engine` CLI flags. |
| **[user-manual.md](./user-manual.md)** | Operator guide covering UI usage, launching, and stopping *(to be added)*. |
| **[faq.md](./faq.md)** | Frequently asked questions and troubleshooting *(to be added)*. |
| **[glossary.md](./glossary.md)** | Definitions of core system, coordinate, physics, and logging terms. |

---

## Repository Structure

```text
.
├── docs/                                    # Engineering documentation and architecture diagrams (docs/images/)
├── space_vde/                               # 1000 Hz Dynamics Engine & Core C++ Libraries
│   ├── config/                              # simulation_config.xml & auto-verified default.xml
│   ├── include/space_docking/               # Canonical Types, Engine, Protocol, Socket, Logger, Math headers
│   ├── src/                                 # Engine implementation, XML loader, CSV writer, main loop
│   └── tests/unit/                          # CTest C++ unit tests
├── ui-space-docking-system-refactored/      # 120 Hz OpenGL 4.5 + Dear ImGui / ImPlot UI (vde_sim)
│   ├── assets/models/                       # Wavefront .obj / .mtl spacecraft and platform meshes
│   ├── include/ & src/                      # UDP client, ReplayPlayer, MSAA renderer, panels & dialogs
├── run_simulation.bat / .sh                 # Primary 2-process launcher (physics_engine + vde_sim)
└── run_simulation_with_emulator.bat / .sh   # Standalone test launcher including loopback HIL emulator
```
