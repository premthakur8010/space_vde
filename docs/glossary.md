# Glossary

Definitions for engineering terms, coordinate frames, and telemetry metrics used across the Space Docking System.

---

- **6-DOF (Six Degrees of Freedom):** Rigid-body motion in three linear translations (`X`, `Y`, `Z`) and three rotations (Roll `phi`, Pitch `theta`, Yaw `psi`).

- **`B_sp` (VDE Base Frame):** Fixed floor origin `(0, 0, 0)` of the physical Ground Stewart Platform in the laboratory testbed.

- **Body Frame:** Coordinate frame rigidly attached to a spacecraft (`D_C` for Chaser, `D_T` for Target) in which inertia tensor `J` and angular velocity `omega` are defined.

- **Chaser (`D_C`):** Active docking spacecraft approaching the Target (`100 mm` start position, `+0.05 m/s` approach velocity along `+X` by default).

- **`contactActive`:** Flag inside `HardwareTelemetryPacket` (`1` = physical docking contact active, `0` = free approach). `physics_engine` gates closed-loop load-cell forces on `contactActive != 0` so pre-contact noise never pushes the spacecraft.

- **Cycle Overrun (`cycle_overrun`):** CSV flag (`1` or `0`) marking cycles whose measured wall period `cycle_period_us` exceeded `1100.0 us` (`> 10%` above nominal `1000 us`).

- **Cycle Period (`cycle_period_us`):** Real-clock duration in microseconds (`steady_clock`) between consecutive `physics_engine` loop starts (`0.0` on cycle 1).

- **Decimation (`<logdecimation>`):** Physics ticks per CSV row (`1` = every `1 ms` / `1000 Hz`; `10` = every `10 ms` / `100 Hz`).

- **`DefaultConfig.hpp`:** Compiled-in factory default XML template used to detect and repair missing or edited `config/default.xml` files.

- **Dynamics Engine (`physics_engine`):** The `1000 Hz` physics server (`space_vde/`) handling 6-DOF integration, relative kinematics, HIL networking, and CSV logging.

- **Euler Angles (`EulerAngles` / `Rpy`):** Intrinsic `Z-Y-X` (Yaw -> Pitch -> Roll) angles derived on demand from quaternions for display and CSV output (`toEuler()`, `quatToEuler()`), never stored as continuous integration state.

- **`ForceTorque`:** 6-DOF wrench struct ordering **`torque` (`[N*m]`) first and `force` (`[N]`) second** everywhere in memory and UDP packets.

- **FSP (Flight Stewart Platform):** Overhead / Target-side gantry platform and load-cell channel (`fspForceTorque`) in the VDE testbed.

- **GSP (Ground Stewart Platform):** Floor-mounted 6-actuator hexapod moving platform (`P_sp` above `B_sp`) providing leg lengths, pose feedback (`GspFeedback`), and moving-platform loads (`gspForceTorque`).

- **HIL (Hardware-in-the-Loop):** Closed-loop execution where `physics_engine` commands poses to the physical VDE controller (`:5006`) and integrates measured poses and contact loads returned on `:5005`.

- **`kMinQuatNormSq`:** Threshold ($0.5$) in `Types.hpp` separating zero-initialized disconnected feedback ($\lVert q \rVert^2 = 0$) from valid unit quaternion hardware feedback ($\lVert q \rVert^2 \approx 1$).

- **NGC (Navigation, Guidance & Control):** Thruster wrenches (`ngcChaser`, `ngcTarget`), mode text, and fault indicator in `DynamicsEngine` / `StatePacket`.

- **`nlerpQuat`:** Shortest-arc normalized linear quaternion interpolation used by `ReplayPlayer` (flips sign when $q_a \cdot q_b < 0$ before blending and normalizing).

- **`P_sp` (Moving Platform Frame):** Coordinate frame rigidly fixed to the top moving plate of the Ground Stewart Platform (`B_sp -> P_sp`).

- **Quaternion (`q(w, x, y, z)`):** Gimbal-lock-free unit orientation vector stored **scalar-first** ($w$ before $x, y, z$) across all subsystems.

- **Relative State (`RelativeState`):** 14-element docking state $Y$ of Chaser relative to Target ($\vec{r}_{\text{rel}},\, q_{\text{rel}},\, \vec{v}_{\text{rel}},\, \dot{q}_{\text{rel}}$).

- **Semi-Implicit (Symplectic) Euler:** `1000 Hz` integration scheme updating velocity first ($\vec{v}_{n+1} = \vec{v}_n + \vec{a}_n\,dt$) and position with the new velocity ($\vec{r}_{n+1} = \vec{r}_n + \vec{v}_{n+1}\,dt$), preserving phase-space energy with $\mathcal{O}(dt^2)$ single-step error.

- **SIL (Software-in-the-Loop):** Pure mathematical run (`--no-hw` or no hardware responding on `:5005`) where simulated poses advance without physical hardware feedback.

- **Simulation Time (`timestamp_s`):** Accumulated physics clock (`stepCount * 0.001 s`).

- **Single Source of Truth:** Pattern sharing `Types.hpp` and `Protocol.hpp` directly between `physics_engine` and `vde_sim` to prevent struct divergence.

- **Target (`D_T`):** Stationary or passive target spacecraft placed at `650 mm` along `+X` by default.

- **`vde_sim`:** The `120 Hz` OpenGL 4.5 + Dear ImGui / ImPlot visualizer and offline replay client (`ui-space-docking-system-refactored/`).

- **Wall Time (`wall_time_s`):** Real-clock seconds (`steady_clock`) elapsed since `START SIM` or `RESET`.
