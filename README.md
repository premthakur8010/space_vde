# Space Docking System — Virtual Docking Environment (VDE)

A real-time 6-DOF spacecraft docking simulator and Hardware-in-the-Loop (HIL) testbed framework written in ISO C++20.

The system connects **three independent real-time processes** over non-blocking UDP datagrams:
- **`physics_engine` (`space_vde/`, 1000 Hz):** Authoritative simulation server that integrates 6-DOF Chaser and Target rigid-body dynamics, computes relative docking states and Stewart platform coordinates, closes the force-feedback loop with hardware, and logs every millisecond asynchronously to CSV.
- **`vde_sim` (`ui-space-docking-system-refactored/`, 120 Hz):** OpenGL 4.5 3D visualizer and operator console with live time-series plots, runtime XML editing, run archiving (`STORE RUN`), and offline CSV playback (`REPLAY`).
- **`HardwareEmulator` (`hardware_emulator/`, 500 Hz):** Benchtop 6-actuator Stewart platform emulator (inverse kinematics, overdamped motor ODE, Newton-Raphson forward kinematics, and hexagonal load-cell contact/friction physics) that drops directly into the physical VDE hardware interface for end-to-end testing.

```text
  +-----------------------------+    UDP :5001 (Config & Control, 261 B)     +----------------------------------+
  |      3D Visualizer UI       | -----------------------------------------> |         Dynamics Engine          |
  |         (vde_sim)           |                                            |         (physics_engine)         |
  |           120 Hz            | <----------------------------------------- |         1000 Hz (Master)         |
  +-----------------------------+    UDP :5002 (State Snapshot, 1049 B)      +----------------------------------+
                                                   @ 125 Hz                        |                    ^
                                                                     UDP :5006     |                    | UDP :5005
                                                                  Command (105 B)  |                    | Telemetry (225 B)
                                                                        @ 500 Hz   v                    | @ 500 Hz
                                                                             +----------------------------------+
                                                                             |        Hardware Emulator         |
                                                                             |       (HardwareEmulator)         |
                                                                             |             500 Hz               |
                                                                             +----------------------------------+
```

---

## Repository Structure

```text
.
├── docs/                                    # Technical documentation (start at docs/README.md)
│   ├── README.md                            # Documentation index
│   ├── getting-started.md                   # Prerequisites, build & first simulation run
│   ├── system-overview.md                   # Architecture & process interaction
│   ├── data-model-and-coordinate-frames.md  # Types, frames, axes & units
│   ├── dynamics-engine.md                   # 6-DOF physics, equations & contact rebound
│   ├── network-communication.md             # UDP wire protocol & hardware cutover
│   ├── telemetry-and-logging.md             # Diagnostic logs & async CSV writer
│   ├── error-codes.md                       # ErrorCode & socket status reference
│   ├── csv-format-reference.md              # 28-column CSV trajectory specification
│   ├── replay-system.md                     # Offline CSV playback & interpolation
│   ├── configuration-reference.md           # simulation_config.xml, defaults & CLI flags
│   ├── user-manual.md                       # Operator guide (UI, launch, stop)
│   ├── faq.md                               # Frequently asked questions
│   └── glossary.md                          # Project terminology reference
├── space_vde/                               # Core 1000 Hz Dynamics Engine
│   ├── config/                              # simulation_config.xml & auto-verified factory default.xml
│   ├── include/space_docking/               # Headers: dynamics_engine, network, utils
│   ├── src/                                 # Engine implementation, XML loader, CSV logger & main loop
│   └── tests/unit/                          # Unit tests (MathUtils, Protocol, DynamicsEngineBase, CsvLogger)
├── ui-space-docking-system-refactored/      # OpenGL 4.5 + Dear ImGui / ImPlot UI client
│   ├── assets/models/                       # Wavefront .obj / .mtl scene meshes
│   └── include/ & src/                      # UDP client, renderer, panels & CSV replay player
├── hardware_emulator/                       # 500 Hz Stewart platform HIL Hardware Emulator
│   ├── include/UdpPackets.h                 # Authoritative VDE1 HIL wire contract mirror
│   └── src/                                 # HardwareEmulator, SimpleHardwareEmulator & math validations
├── run_simulation.bat / .sh                 # 2-process launcher (Dynamics Engine + UI)
└── run_simulation_with_emulator.bat / .sh   # 3-process HIL launcher (Emulator + Dynamics Engine + UI)
```

---

## Building From Source

### Prerequisites
- C++20 compiler (MinGW-W64 GCC or MSVC on Windows; GCC or Clang on Linux)
- CMake `>= 3.20` and Python 3 (used during build for GLAD header generation)
- OpenGL & windowing system libraries (`opengl32` / `ws2_32` / `winmm` / `comdlg32` on Windows; `libgl1-mesa-dev`, `libx11-dev`, `libxrandr-dev`, `libxinerama-dev`, `libxcursor-dev`, `libxi-dev`, `pthread` on Ubuntu/Linux)
- Internet access on initial configure for CMake `FetchContent` (`glm`, `glfw`, `eigen`, `glad`, `imgui`)

### Windows (MinGW-W64)

```powershell
# 1. Dynamics Engine -> space_vde/build_win/physics_engine.exe
cmake -B space_vde/build_win -S space_vde -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build space_vde/build_win -j 4

# 2. 3D UI Visualizer -> ui-space-docking-system-refactored/build_win/vde_sim.exe
cmake -B ui-space-docking-system-refactored/build_win -S ui-space-docking-system-refactored -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build ui-space-docking-system-refactored/build_win -j 4

# 3. Hardware Emulator -> hardware_emulator/build_win/HardwareEmulator.exe
cmake -B hardware_emulator/build_win -S hardware_emulator -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build hardware_emulator/build_win -j 4
```

### Ubuntu / Linux

```bash
# 1. Dynamics Engine -> space_vde/build/physics_engine
cmake -B space_vde/build -S space_vde -DCMAKE_BUILD_TYPE=Release
cmake --build space_vde/build -j

# 2. 3D UI Visualizer -> ui-space-docking-system-refactored/build/vde_sim
cmake -B ui-space-docking-system-refactored/build -S ui-space-docking-system-refactored -DCMAKE_BUILD_TYPE=Release
cmake --build ui-space-docking-system-refactored/build -j

# 3. Hardware Emulator -> hardware_emulator/build/HardwareEmulator
cmake -B hardware_emulator/build -S hardware_emulator -DCMAKE_BUILD_TYPE=Release
cmake --build hardware_emulator/build -j
```

*(Note: After building `space_vde`, `ctest --test-dir space_vde/build_win --output-on-failure` runs the C++ unit tests, and `KinematicsValidationTest` / `OverdampingValidationTest` in `hardware_emulator/` verify IK/FK and overdamped actuator behavior.)*

---

## Running the Simulation

- **Full 3-Process HIL Mode (with Hardware Emulator):**
  - Windows: `run_simulation_with_emulator.bat`
  - Linux: `./run_simulation_with_emulator.sh`
- **2-Process Mode (Pure Software or Physical VDE Hardware):**
  - Windows: `run_simulation.bat`
  - Linux: `./run_simulation.sh`

Once open, the simulation initializes and holds **ready at `T = 0.0 s`**. Click **`START SIM`** in `vde_sim` to begin the docking approach. Use **`STORE RUN`** to archive any recorded `simulation_trajectory.csv` under a custom name in `space_vde/logs/`, and **`REPLAY`** to play back stored runs at any time.

---

## Documentation Guide

See **[docs/README.md](docs/README.md)** for the full documentation index:

- **[docs/getting-started.md](docs/getting-started.md)** — Prerequisites, building on Windows/Linux, running tests, and first launch.
- **[docs/system-overview.md](docs/system-overview.md)** — Three-process architecture (`physics_engine`, `vde_sim`, `HardwareEmulator`) and rate coupling.
- **[docs/data-model-and-coordinate-frames.md](docs/data-model-and-coordinate-frames.md)** — Core structs, SI/XML units, `D_C`/`D_T`/`B_sp`/`P_sp` frames, and VDE axis mapping.
- **[docs/dynamics-engine.md](docs/dynamics-engine.md)** — 6-DOF equations of motion, Symplectic Euler integration, quaternion kinematics, `kMinQuatNormSq`, and contact rebound.
- **[docs/network-communication.md](docs/network-communication.md)** — UDP ports (`5001`, `5002`, `5005`, `5006`), binary packet layouts, and connecting real VDE hardware.
- **[docs/telemetry-and-logging.md](docs/telemetry-and-logging.md)** — Diagnostic `simulation.log`, non-blocking `CsvLogger` queue, timing verification, and `STORE RUN`.
- **[docs/error-codes.md](docs/error-codes.md)** — `ErrorCode` (`0` to `-71`), `DefaultFileStatus`, and UI socket status reference.
- **[docs/csv-format-reference.md](docs/csv-format-reference.md)** — Exact 28-column CSV layout, precision, units, and replay compatibility.
- **[docs/replay-system.md](docs/replay-system.md)** — Offline `ReplayPlayer` CSV loading, interpolation, playback speed, and scrubbing.
- **[docs/configuration-reference.md](docs/configuration-reference.md)** — Complete `simulation_config.xml` tag reference, `default.xml` protection, and CLI flags.
- **[docs/user-manual.md](docs/user-manual.md)** — Operator guide covering UI usage, launching, and stopping *(to be added)*.
- **[docs/faq.md](docs/faq.md)** — Frequently asked questions and troubleshooting *(to be added)*.
- **[docs/glossary.md](docs/glossary.md)** — Technical definitions (`VDE`, `HIL`, `SIL`, `6-DOF`, `GSP`/`FSP`, quaternion, frame mapping, etc.).
