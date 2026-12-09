# Space VDE — Digital Twin for the Augmented Vertical Docking Experiment

A Hardware-in-the-Loop (HIL) digital twin for spacecraft docking simulation and 3D visualization, consisting of two decoupled C++20 processes communicating over UDP:

1. **Dynamics Engine (`space_vde` → `physics_engine`)** — 1000 Hz (1 ms) 6-DOF rigid-body spacecraft dynamics (Newton-Euler + unit quaternion kinematics), XML configuration, asynchronous CSV trajectory logging, 125 Hz UI telemetry streaming, and 500 Hz HIL Stewart Platform interface.
2. **3D Visualizer (`ui-space-docking-system-refactored` → `vde_sim`)** — 120 FPS OpenGL 4.5 + Dear ImGui + ImPlot client with VDE Stewart platform view, orbital Spacecraft view, live scrolling plots, 12-chart Analysis window, interactive XML editor, run storage, and offline CSV replay.
3. **Optional Hardware / Emulator (3rd Process)** — Connects to `physics_engine` over UDP (`:5006` commands / `:5005` telemetry) to close the HIL contact-force loop.

---

## Repository Structure

```text
space_vde/
├── space_vde/                            # 1000 Hz C++20 Dynamics Engine
│   ├── config/
│   │   ├── simulation_config.xml         # Active run configuration (masses, positions, ports, logging)
│   │   └── default.xml                   # Factory defaults (auto-restored if tampered)
│   ├── include/ & src/                   # Core dynamics, UDP protocol, XML loader, CSV logger
│   ├── tests/                            # Unit test suite (CTest)
│   ├── CMakeLists.txt
│   └── build_win.bat                     # Windows (MinGW) build script for physics_engine
├── ui-space-docking-system-refactored/   # 120 FPS OpenGL / ImGui / ImPlot UI Client
│   ├── assets/models/                    # 3D .obj/.mtl models (Chaser, Target, Earth, Stewart Platform)
│   ├── include/ & src/                   # UDP client, renderer, ImGui workspaces & dialogs
│   ├── third_party/                      # Vendored GLAD, Dear ImGui, ImPlot
│   ├── CMakeLists.txt
│   └── build_win.bat                     # Windows (MinGW) build script for vde_sim
├── docs/                                 # Architecture, protocol, and technical guides
├── run_simulation.sh / .bat              # Launches Physics Engine + 3D UI
└── run_simulation_with_emulator.sh / .bat# Launches Hardware Emulator + Physics Engine + 3D UI
```

---

## Prerequisites

### Linux (Ubuntu / Debian)
- CMake 3.20+, GCC/G++ with C++20 support, Git, OpenGL & X11 dev libraries:
```bash
sudo apt update
sudo apt install build-essential cmake git pkg-config \
    libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev \
    libglfw3-dev libglm-dev
```
*(Internet access is required on the first CMake configure if `glm` or `glfw` needs to be fetched via `FetchContent`.)*

### Windows
- CMake 3.20+ and MinGW-w64 (MSYS2 at `C:\msys64\mingw64\bin` or WinLibs at `C:\tools\mingw64\bin`).

---

## Building

### Linux

Build both components from the repository root:

```bash
# 1. Build Physics Engine (outputs: space_vde/build/physics_engine)
cmake -B space_vde/build -S space_vde
cmake --build space_vde/build -j

# 2. Build 3D UI Visualizer (outputs: ui-space-docking-system-refactored/build/vde_sim)
cmake -B ui-space-docking-system-refactored/build -S ui-space-docking-system-refactored
cmake --build ui-space-docking-system-refactored/build -j
```

### Windows (MinGW)

Run the dedicated build scripts (outputs go to `build_win\`):

```bat
:: 1. Build Physics Engine (outputs: space_vde\build_win\physics_engine.exe)
space_vde\build_win.bat

:: 2. Build 3D UI Visualizer (outputs: ui-space-docking-system-refactored\build_win\vde_sim.exe)
ui-space-docking-system-refactored\build_win.bat
```

### Running Unit Tests

```bash
ctest --test-dir space_vde/build --output-on-failure
```

---

## Running the Simulation

### Standard Mode (Physics Engine + 3D UI)

- **Linux:**
  ```bash
  ./run_simulation.sh
  ```
- **Windows:**
  ```bat
  run_simulation.bat
  ```

Or launch manually in two separate terminals (Linux):
```bash
# Terminal 1 — Physics Engine
cd space_vde && ./build/physics_engine config/simulation_config.xml

# Terminal 2 — 3D UI Visualizer
cd ui-space-docking-system-refactored && ./build/vde_sim
```

### HIL Mode (With External Hardware Emulator)

The Hardware Emulator (`docking-twin-emulator` → `HardwareEmulator`) is maintained in a separate repository. HIL networking is enabled by default in `space_vde/config/simulation_config.xml`.

- **Using the 3-process launcher:** Place the built emulator at one of the default search paths checked by `run_simulation_with_emulator.sh` (e.g. `../docking-twin-emulator/build/HardwareEmulator` or `~/Desktop/emulator/docking-twin-emulator/build/HardwareEmulator`), then run:
  ```bash
  ./run_simulation_with_emulator.sh
  ```
- **Manual launch (from any location):** Start `HardwareEmulator` in one terminal and `./run_simulation.sh` in another. Once connected, `physics_engine` logs:
  ```text
  HIL link established with VDE Hardware/Emulator on port 5005
  ```

---

## Using the Simulator (Run / Stop / Store / Replay)

| Button | Behavior |
|---|---|
| **`START SIM`** | Starts 1000 Hz physics integration. If the previous run was stopped, automatically resets to `T = 0.0s` for a fresh run (no mid-run resume). |
| **`STOP SIM`** | Halts physics, flushes `simulation_trajectory.csv` cleanly to disk, sends `STOP_HOLD` to HIL hardware, and enables **`STORE RUN`**. |
| **`RESET (T=0)`** | Returns spacecraft and HIL hardware (`RESET_HOME`) to initial conditions (`READY` state) without starting physics. |
| **`RELOAD XML`** | Reloads `space_vde/config/simulation_config.xml` from disk and resets to `T = 0.0s`. |
| **`EDIT XML`** | Opens the in-app XML editor to modify masses, inertias, initial positions/velocities, frame mapping, network ports, and logging settings. |
| **`STORE RUN`** | Enabled after **`STOP SIM`**. Copies the flushed trajectory CSV into `space_vde/logs/<name>.csv` so it can be replayed later. |
| **`REPLAY`** | Opens saved CSV runs from `space_vde/logs/` (or any `.csv` path) with play/pause, timeline scrubbing, and 0.5x / 1x / 2x playback. Click **`EXIT REPLAY`** on the top toolbar to return to live telemetry. |

### Where CSV Logs Are Saved
All trajectory CSVs are stored in **`space_vde/logs/`**:
- `space_vde/logs/simulation_trajectory.csv` — Active run log (written asynchronously at the configured `<logdecimation>` rate; default `1` = every 1 ms).
- `space_vde/logs/<run_name>.csv` — Named snapshots saved via **`STORE RUN`**.

---

## Configuration & Network Protocol

All runtime settings live in `space_vde/config/simulation_config.xml`.

### Default UDP Endpoints (Little-Endian, 1-Byte Packed, SI Units)

| Direction | Packet | Size | Rate | Default Port |
|---|---|---|---|---|
| UI → Engine | `RunConfigPacket` | 261 bytes | On command / update | `5001` |
| Engine → UI | `StatePacket` | 1049 bytes | 125 Hz | `5002` |
| Engine → Hardware / Emulator | `HardwareCommandPacket` | 105 bytes | 500 Hz | `5006` |
| Hardware / Emulator → Engine | `HardwareTelemetryPacket` | 225 bytes | Up to 1 kHz | `5005` |

### Coordinate Frame Convention
- **XML `<spacecraft>` positions** are specified in **millimetres (mm)** along the spacecraft approach axis (`+X` forward docking axis; default Chaser at `100.0 mm`, Target at `650.0 mm` → `550 mm` docking stroke).
- **VDE Stewart Platform frame:** Spacecraft `+X` (approach) maps to VDE `+Z` (vertical lift above base `B_sp`), while spacecraft `+Y`/`+Z` map to VDE horizontal sway `+X`/`+Y` (clamped to `±100 mm`).
- **Quaternions** are scalar-first `q(w, x, y, z)`; **`ForceTorque`** structs store **torque first (`N·m`), then force (`N`)**.

---

## Documentation

Detailed technical documentation is available in [`docs/`](docs/):
- [`docs/DYNAMICS_ENGINE_FULL_EXPLAINER.md`](docs/DYNAMICS_ENGINE_FULL_EXPLAINER.md) — Physics equations, class breakdown, and 1 kHz loop architecture
- [`docs/UI_AND_TELEMETRY_EXPLAINED.md`](docs/UI_AND_TELEMETRY_EXPLAINED.md) — UI workspaces, telemetry channels, and rendering pipeline
- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — Visualization client architecture
- [`docs/INTEGRATION_GUIDE.md`](docs/INTEGRATION_GUIDE.md) & [`docs/INTEGRATION_AND_CHANGES_GUIDE.md`](docs/INTEGRATION_AND_CHANGES_GUIDE.md) — Decoupled UDP integration details
- [`docs/csv_telemetry_logging.md`](docs/csv_telemetry_logging.md) — Asynchronous CSV logger design and column schema
