# System Architecture

This guide explains how the Space Docking System is organized, what each program does, and how the physics engine calculates spacecraft motion and docking poses.

---

## 1. The Three Programs

Instead of putting physics, 3D graphics, and hardware control into one program, the simulator runs **three separate programs** that talk over local UDP network messages:

1. **Physics Engine (`space_vde/` -> `physics_engine`, runs at 1000 Hz)**
   - The "brain" of the system.
   - Moves the Chaser and Target spacecraft step by step every `1 ms`.
   - Reads load-cell forces and leg positions from hardware (or the emulator), calculates the spacecraft bounce when they touch, sends updated positions to the 3D window, and saves CSV trajectory logs.

2. **3D Visualizer (`ui-space-docking-system-refactored/` -> `vde_sim`, runs at 120 Hz)**
   - The interactive OpenGL 3D dashboard.
   - Draws the 6-legged VDE Stewart platform and the Chaser/Target spacecraft models, shows live graphs, lets you edit `simulation_config.xml`, save runs (`STORE RUN`), and replay saved CSV files (`REPLAY`).

3. **Hardware Emulator (`hardware_emulator/` -> `HardwareEmulator`, runs at 500 Hz)**
   - A virtual stand-in for the physical Stewart platform robot and its docking force sensors.
   - Moves 6 simulated actuator legs to follow commands from `physics_engine`, detects when the two docking rings touch, and sends simulated contact forces back.
   - When real laboratory hardware is connected, you simply point `simulation_config.xml` to the hardware controller instead of running `HardwareEmulator`.

Why run at different speeds (`1000 / 500 / 125 / 120 Hz`)?
- Physics needs tiny **1 ms (`1000 Hz`)** steps so collisions and orbital math stay accurate.
- Stewart platform hardware operates at **500 Hz** (`2 ms`), so commands and sensor feedback happen every 2 ms.
- A computer monitor only needs smooth visual updates around **120 Hz**, so the engine sends UI packets at **125 Hz** (`8 ms`) — slightly faster than the screen draws so the UI always has fresh data without wasting network bandwidth.

---

## 2. How Each 1 ms Physics Step Works

Every millisecond (`dt = 0.001 s`), `DynamicsEngine::step()` runs this sequence:

### Step 1: Assign Hardware Forces to Chaser and Target
Load-cell forces arrive from two platforms: the **Ground Stewart Platform (`GSP`, moving platform)** and the **Flight Stewart Platform (`FSP`, overhead gantry)**.
- In `DEFAULT` mapping (`simulation_config.xml`): `GSP` forces act on **Chaser**, `FSP` forces act on **Target**.
- In `FLIPPED` mapping: `FSP` forces act on **Chaser**, `GSP` forces act on **Target**.

Any guidance thruster forces (`ngcForces`) are added to the assigned contact forces to get the net force and torque on each spacecraft.

### Step 2: Move Both Spacecraft (`SpacecraftDynamics::move`)
Using Newton's Second Law and Euler's rotational equations (`Semi-Implicit Euler`):
- **Velocity & Position:** `acceleration = force / mass` -> update velocity -> update position using that new velocity.
- **Rotation & Attitude:** `torque` changes each body's spin rate (`omega`), which updates its 3D orientation quaternion `(w, x, y, z)`. Quaternions are re-normalized every step so numerical rounding never distorts rotations.

### Step 3: Pose Estimation & Hardware Blending (`SpacecraftPoseComputation::compute`)
Physical robot legs have slight servo lag compared to ideal math. To keep the simulation accurate in both software-only runs and real hardware runs:
- **Check if hardware is connected:** The engine compares the squared length of the incoming platform quaternion (`qNormSq = w^2 + x^2 + y^2 + z^2`) against `kMinQuatNormSq = 0.5` (`Types.hpp`, the midpoint between `0.0` disconnected and `1.0` unit quaternion).
- **Software-only mode (`qNormSq <= kMinQuatNormSq`):** No hardware packets have arrived, so the pure mathematically calculated poses are used untouched.
- **Hardware-connected mode (`qNormSq > kMinQuatNormSq`):** Live hardware feedback is arriving. The engine takes the difference between where it *told* the platform to go and where the platform's encoders say it *actually* is (`commandedPose - measuredPose`), and blends that real-world tracking offset into the Target pose.

### Step 4: Relative Docking State (`RelativeKinematics::compute`)
Docking alignment only cares about where the **Chaser is relative to the Target**:
- Relative position: `chaserPos - targetPos`
- Relative velocity: `chaserVel - targetVel`
- Relative orientation: `inverse(targetQuat) * chaserQuat`

### Step 5: Map Spacecraft Motion Onto the Physical VDE Platform
In space, the Chaser moves forward along **`+X`**. On the real laboratory testbed, the platform moves **vertically upward (`+Z_vde`)** from the floor base `(0, 0, 0)` toward the overhead gantry at `650 mm`. Before sending state to `vde_sim`, `dynamics_engine_main.cpp` maps relative space motion into the robot's safe travel range:
- **Approach (`+X`):** Mapped to vertical platform height `[0, 650] mm` (default run: `100 mm` start -> `650 mm` contact).
- **Sideways sway (`Y`, `Z`):** Clamped to `+/- 100 mm`.
- **Tilt & spin:** Roll and Pitch clamped to `+/- 5 deg`; Yaw clamped to `+/- 10 deg`.

---

## 3. Shared Rules & Conventions (`Types.hpp`)

All modules follow these rules so numbers never get mixed up:
- **Units:** Pure SI inside code: meters (`m`), kilograms (`kg`), seconds (`s`), Newtons (`N`), Newton-meters (`N*m`), radians (`rad`). (`simulation_config.xml` accepts initial positions in `mm` for convenience and converts on startup.)
- **Axes:** Right-handed (`+X` forward docking direction, `+Y` up, `+Z` right).
- **Quaternions:** Always scalar-first: `(w, x, y, z)`.
- **Force & Torque order (`ForceTorque`):** **`torque` is always first, `force` is always second**.

---

## 4. Where Each Part Lives in Code

| Folder | Main Files | Responsibility |
|---|---|---|
| `space_vde/` | `DynamicsEngine`, `SpacecraftDynamics`, `RelativeKinematics`, `SpacecraftPoseComputation`, `CsvLogger`, `XmlConfigLoader`, `DefaultConfig`, `dynamics_engine_main.cpp` | 1000 Hz physics loop, XML config, CSV logging, and UDP networking (`Protocol.hpp`, `UdpSocket`) |
| `ui-space-docking-system-refactored/` | `Client`, `Renderer`, `UiCore`, `UiWindows`, `main.cpp` | OpenGL 4.5 3D rendering, live plots, `STORE RUN`, and CSV `REPLAY` |
| `hardware_emulator/` | `HardwareEmulator.cpp`, `SimpleHardwareEmulator.cpp`, `UdpPackets.h`, validation tests | 500 Hz Stewart platform kinematics, overdamped legs, and contact load-cell simulation |
