# Getting Started

This guide covers building the Dynamics Engine (`space_vde`) and 3D UI (`ui-space-docking-system-refactored`) on Windows and Ubuntu/Linux, running unit tests, launching a simulation, and replacing 3D `.obj` CAD meshes.

---

## 1. Prerequisites

- **C++20 Compiler:** MinGW-W64 GCC (`11+`) or MSVC on Windows; `g++` (`11+`) or `clang++` (`14+`) on Ubuntu/Linux.
- **CMake:** `>= 3.20`
- **Python 3:** Needed during UI configure to generate the OpenGL `glad` loader (`python3 -m glad`).
- **Git:** Needed on first configure so CMake `FetchContent` pulls dependencies (`glm`, `glfw`, `glad`, `imgui`, `implot`). Subsequent builds work offline.
- **Linux Development Headers (Ubuntu/Debian):**
  ```bash
  sudo apt update
  sudo apt install -y build-essential cmake python3 git \
    libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
  ```

---

## 2. Building From Source

Always build in **Release** mode so the `1000 Hz` real-time physics loop has full compiler optimizations.

### Windows (MinGW-W64)
Run from the repository root:

```powershell
# 1. Dynamics Engine -> space_vde/build_win/physics_engine.exe (+ generate_default_xml.exe + unit tests)
cmake -B space_vde/build_win -S space_vde -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build space_vde/build_win -j 4

# 2. 3D Visualizer -> ui-space-docking-system-refactored/build_win/vde_sim.exe
cmake -B ui-space-docking-system-refactored/build_win -S ui-space-docking-system-refactored -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build ui-space-docking-system-refactored/build_win -j 4
```

### Ubuntu / Linux
Run from the repository root:

```bash
# 1. Dynamics Engine -> space_vde/build/physics_engine
cmake -B space_vde/build -S space_vde -DCMAKE_BUILD_TYPE=Release
cmake --build space_vde/build -j

# 2. 3D Visualizer -> ui-space-docking-system-refactored/build/vde_sim
cmake -B ui-space-docking-system-refactored/build -S ui-space-docking-system-refactored -DCMAKE_BUILD_TYPE=Release
cmake --build ui-space-docking-system-refactored/build -j
```

Building `vde_sim` automatically copies fonts and 3D `.obj`/`.mtl` meshes into the executable's build output directory.

---

## 3. Running Unit Tests

Verify math utilities, packed UDP packet sizes, 6-DOF integration, and CSV logging using `CTest`:

```powershell
# Windows
ctest --test-dir space_vde/build_win --output-on-failure
```
```bash
# Linux
ctest --test-dir space_vde/build --output-on-failure
```

This runs four unit test suites (`MathUtilsTest`, `ProtocolTest`, `DynamicsEngineBaseTest`, `CsvLoggerTest`).

---

## 4. Launching a Simulation

Use the root launcher scripts:

- **Standard Launch (Software Simulation or Physical VDE Hardware):**
  - Windows: `.\run_simulation.bat`
  - Linux: `./run_simulation.sh`
  - Launches `physics_engine` and `vde_sim`. When connected to physical VDE hardware on UDP `:5005`/`:5006`, `physics_engine` runs in closed-loop HIL automatically; otherwise it runs cleanly in software-only mode (`SIL`).
- **Loopback Test Launch (Without Physical Hardware):**
  - Windows: `.\run_simulation_with_emulator.bat`
  - Linux: `./run_simulation_with_emulator.sh`
  - Also starts a standalone loopback hardware emulator in `hardware_emulator/` so HIL UDP connectivity can be exercised locally when lab hardware is unavailable.

### Startup Sequence
1. `physics_engine` validates `space_vde/config/default.xml`, loads `space_vde/config/simulation_config.xml`, opens `space_vde/logs/simulation_trajectory.csv`, and binds UDP ports `5001` and `5005`.
2. Physics initializes at `T = 0.000 s` (`Paused` unless `--auto-start` is passed) while streaming initial state (`125 Hz`) to `vde_sim`.
3. Click **`START SIM`** in `vde_sim` to begin the `1000 Hz` docking run.

---

## 5. Replacing 3D CAD Assets

To load updated spacecraft or platform `.obj` meshes in `vde_sim`:
1. Place triangulated Wavefront `.obj`/`.mtl` files (`chaser.obj`, `target.obj`, `vde_base.obj`, `vde_platform.obj`, `vde_gantry.obj`, `leg_joint.obj`, `leg_piston.obj`, `leg_sleeve.obj`, `materials.mtl`) inside `ui-space-docking-system-refactored/assets/models/`.
2. Rebuild `vde_sim` so CMake copies the updated meshes next to the executable.
3. Adjust mesh scale or origin transforms in `ui-space-docking-system-refactored/src/Renderer.cpp` if the CAD origin differs from the docking interface frame.
