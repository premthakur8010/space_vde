# `space_vde` — 1000 Hz 6-DOF Spacecraft Dynamics Engine

This directory contains the headless C++20 physics server (`physics_engine`) for the **Space VDE Digital Twin**.  
For full project setup, UI visualizer instructions, and launcher scripts, see the root [`README.md`](../README.md).

## Key Responsibilities
- **1000 Hz (1 ms) 6-DOF Rigid-Body Propagation:** Symplectic Euler translational dynamics (Newton's 2nd Law) and rotational dynamics (Euler's equations with unit quaternion kinematics `q(w, x, y, z)`) for both Chaser and Target spacecraft.
- **Relative Docking Kinematics:** Computes the 14-element relative state vector (relative position, relative quaternion, relative velocity, and quaternion derivative).
- **XML Configuration:** Loads masses, inertia tensors, initial positions (mm), velocities, frame mapping (`default` / `flipped`), UDP ports, and logging settings from [`config/simulation_config.xml`](config/simulation_config.xml) with automatic tamper recovery from [`config/default.xml`](config/default.xml).
- **UDP Telemetry & Control (`Protocol.hpp`):**
  - Receives `RunConfigPacket` (261 B) on UDP `:5001` (`Start`, `Stop`, `Reset`, `ReloadXml`, or live parameter updates).
  - Broadcasts `StatePacket` (1049 B) to the 3D UI client on UDP `:5002` at 125 Hz.
  - Exchanges `HardwareCommandPacket` (105 B, 500 Hz, `:5006`) and `HardwareTelemetryPacket` (225 B, `:5005`) with the VDE Hardware / Emulator when `<hardwareenabled>true</hardwareenabled>`.
- **Asynchronous CSV Telemetry Logging:** Writes trajectory rows and per-cycle 1 ms loop timing (`wall_time_s`, `cycle_period_us`, `cycle_overrun`) on a background thread to `logs/simulation_trajectory.csv` without stalling the 1 kHz loop.

## Build

### Linux
```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

### Windows (MinGW)
```bat
build_win.bat
```

## Run Standalone
```bash
# Linux (from space_vde/)
./build/physics_engine config/simulation_config.xml

# Windows (from space_vde/)
build_win\physics_engine.exe config\simulation_config.xml
```
*(Or launch both the physics engine and 3D UI together from the repo root with `./run_simulation.sh` / `run_simulation.bat`.)*

## Unit Tests
```bash
ctest --test-dir build --output-on-failure
```

## Documentation
All detailed technical documentation is consolidated in the top-level [`docs/`](../docs/) directory (see [`DYNAMICS_ENGINE_FULL_EXPLAINER.md`](../docs/DYNAMICS_ENGINE_FULL_EXPLAINER.md) and [`csv_telemetry_logging.md`](../docs/csv_telemetry_logging.md)).
