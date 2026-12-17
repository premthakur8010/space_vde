# Data Model and Coordinate Frames

All shared state structures and coordinate conventions live in `space_vde/include/space_docking/dynamics_engine/Types.hpp`. Defining one canonical model prevents axis swaps, unit mismatches, and quaternion ordering bugs across physics, UDP networking, CSV logging, and 3D rendering.

---

## 1. Canonical Data Structures (`Types.hpp`)

### 1.1 Mathematical Primitives

```cpp
struct Vector3     { double x{0.0}, y{0.0}, z{0.0}; };              // Cartesian vector (Vec3 alias)
struct Quaternion  { double w{1.0}, x{0.0}, y{0.0}, z{0.0}; };      // Scalar-first unit quaternion q(w,x,y,z)
struct Matrix3     { std::array<double, 9> m{1,0,0, 0,1,0, 0,0,1}; }; // Row-major 3x3 tensor / DCM (Mat3 alias)
struct EulerAngles { double roll{0.0}, pitch{0.0}, yaw{0.0}; };     // Intrinsic Z-Y-X angles in radians (Rpy alias)
```

Key design rules:
- **Quaternion-Only Attitude State:** Simulation dynamics integrate unit quaternions ($\lVert q \rVert = 1.0$) rather than Euler angles, eliminating gimbal lock at pitch $= \pm 90^\circ$. Euler angles are derived on demand via `RelativeState::toEuler()` or `quatToEuler()` strictly for human display and CSV diagnostics.
- **Scalar-First Quaternions:** $w = \cos(\theta / 2)$ is always stored before vector $(x, y, z) = \hat{u}\sin(\theta / 2)$.
- **Single Canonical `Pose`:** Position and orientation live together inside `Pose` so translation and rotation never desynchronize.

### 1.2 Pose, Wrench & Simulation States

```cpp
struct Pose {                      // 6-DOF spatial transform
    Vector3    position{};         // [m]
    Quaternion orientation{};      // Scalar-first q(w, x, y, z)
};

struct ForceTorque {               // 6-DOF wrench
    Vector3 torque{};              // [N*m] TORQUE FIRST
    Vector3 force{};               // [N]   FORCE SECOND
};
```

> **Wrench Layout Rule:** Across `Types.hpp`, `Protocol.hpp`, and `vde_sim`, `ForceTorque` always stores **`torque` first and `force` second**.

| Struct | Contents & Role |
|---|---|
| `BodyState` (`13` scalars) | Individual spacecraft state: `pose` (`r` [3], `q` [4]), linear `velocity` (`v` [3] `[m/s]`), body `angularRate` (`omega` [3] `[rad/s]`). |
| `RelativeState` (`14` scalars) | Chaser state relative to Target: `pose` (`r_rel` [3], `q_rel` [4]), `velocity` (`v_rel` [3] `[m/s]`), and `quaternionRate` (`qDot_rel` [4]). |
| `GspFeedback` | Physical testbed feedback: `legLengths[6]` (`[m]`) + measured `pose` tracking offset. |
| `Telemetry` | Hardware load-cell channels (`groundStewartPlatformForces`, `flightStewartPlatformForces`) and measured platform poses. |
| `VdeState` | Clamped VDE Stewart platform state (`positionM`, `linearRateMS`, `orientationRad`, `orientationRateRadS`) and moving/overhead load-cell wrenches for `vde_sim`. |
| `SpacecraftState` | Per-spacecraft telemetry container (`massKg`, `inertiaKgM2`, body rates, and display vectors transmitted in `StatePacket`). |

---

## 2. Units Policy

Internal physics computations, UDP binary packets, and CSV logs use **SI units exclusively**. Conversions occur only at the XML input and UI display boundaries (`MathUtils.hpp`, `Client.hpp`):

| Quantity | Engine / UDP / CSV | `simulation_config.xml` | `vde_sim` UI Display |
|---|---|---|---|
| Position / Separation | `m` | `mm` (converted `* 1e-3` on load) | `mm` (VDE), `m` / `km` (Spacecraft) |
| Linear Velocity | `m/s` | `m/s` | `mm/s` (VDE), `m/s` (Spacecraft) |
| Attitude | `Quaternion(w,x,y,z)` (`rad` Euler) | N/A | `deg` (`* 180 / pi`) |
| Angular Rate | `rad/s` | `rad/s` | `deg/s` (`* 180 / pi`) |
| Force / Torque | `N` / `N*m` | N/A | `N` / `N*m` |
| Mass / Inertia | `kg` / `kg*m^2` | `kg` / `kg*m^2` | `kg` / `kg*m^2` |

OpenGL 3D rendering in `vde_sim` uses `1 GL unit = 1 mm` (`kOpenGlUnitsPerMm = 1.0` in `MathUtils.hpp`).

---

## 3. Active Coordinate Frames

### 3.1 Simulation Docking Frame (Right-Handed)
All dynamics and HIL packets use one consistent right-handed frame:

```text
          +Y (Up)
           ^
           |
           +--------> +X (Forward Docking Axis: Chaser 100 mm ---> Target 650 mm)
          /
         v
        +Z (Right, completing X x Y = Z)
```

- **Chaser Initial Position (`D_C`):** Default $(0.100,\; 0.0,\; 0.0)\text{ m}$ (`100 mm`), moving along $+X$ at $+0.05\text{ m/s}$.
- **Target Initial Position (`D_T`):** Default $(0.650,\; 0.0,\; 0.0)\text{ m}$ (`650 mm`), stationary at $(0,\; 0,\; 0)\text{ m/s}$.
- **Relative Docking Frame (`RelativeState`):**
  - $\vec{r}_{\text{rel}} = \vec{r}_{\text{chaser}} - \vec{r}_{\text{target}}$ starts at $-0.550\text{ m}$ (`550 mm` gap) and reaches $0.000\text{ m}$ at docking contact. Positive $r_{\text{rel},x} > 0$ represents contact compression.
  - The UI Spacecraft View renders the Target centered at the origin $(0,\; 0,\; 0)$ and positions the Chaser using $\vec{r}_{\text{rel}}$.

*(An earlier intermediate 4-matrix `FrameTransformation` layer was retired because direct simulation-frame propagation plus VDE hardware mapping proved cleaner and eliminated redundant matrix passes.)*

---

### 3.2 Physical VDE Testbed Frame (`B_sp -> P_sp`)

In the physical laboratory VDE rig, the spacecraft horizontal docking axis ($+X$) corresponds to **vertical upward platform travel ($+Z_{\text{vde}}$)** from the fixed floor base `B_sp (0,0,0)` toward the overhead gantry `O_sp` (`P_sp` = moving top plate).

Before streaming `StatePacket.vde` to `vde_sim`, `dynamics_engine_main.cpp` maps and clamps relative motion into the mechanical travel envelope of the VDE hexapod:

$$
z_{\max,\text{vde}} = \begin{cases}
r_{\text{target},x}, & r_{\text{target},x} > 0 \\
0.650, & \text{otherwise}
\end{cases}, \qquad
z_{\text{raw,vde}} = \begin{cases}
r_{\text{chaser},x}, & r_{\text{target},x} > 0 \\
0.650 + r_{\text{rel},x}, & \text{otherwise}
\end{cases}
$$

$$x_{\text{vde}} = \text{clamp}(r_{\text{rel},y},\, -0.100,\, +0.100)\text{ m}, \quad y_{\text{vde}} = \text{clamp}(r_{\text{rel},z},\, -0.100,\, +0.100)\text{ m}, \quad z_{\text{vde}} = \text{clamp}(z_{\text{raw,vde}},\, 0.0,\, z_{\max,\text{vde}})\text{ m}$$

$$
\vec{v}_{\text{vde}} = \begin{bmatrix}
v_{\text{rel},y} \\
v_{\text{rel},z} \\
v_{\text{rel},x}
\end{bmatrix}, \qquad
\begin{bmatrix}
\phi_{\text{vde}} \\
\theta_{\text{vde}} \\
\psi_{\text{vde}}
\end{bmatrix} =
\begin{bmatrix}
\text{clamp}(\theta_{\text{rel}},\, -0.087,\, +0.087) \\
\text{clamp}(\psi_{\text{rel}},\, -0.087,\, +0.087) \\
\text{clamp}(\phi_{\text{rel}},\, -0.174,\, +0.174)
\end{bmatrix}\text{ rad}, \qquad
\dot{\vec{\Theta}}_{\text{vde}} = \begin{bmatrix}
\Delta\omega_y \\
\Delta\omega_z \\
\Delta\omega_x
\end{bmatrix}
$$

Mechanical clamp bounds correspond to $\pm 100\text{ mm}$ lateral sway, $[0,\, 650]\text{ mm}$ vertical approach, $\pm 5^\circ$ ($\pm 0.087\text{ rad}$) roll/pitch tilt, and $\pm 10^\circ$ ($\pm 0.174\text{ rad}$) yaw.

Under standard mounting (`<framemapping>default</framemapping>`), Ground Stewart Platform (`GSP`) load-cell forces act on Chaser and overhead (`FSP`) forces act on Target.

---

## 4. Rotation Conversions (`MathUtils.hpp`)

Quaternion $\leftrightarrow$ Euler conversions follow intrinsic $Z\text{-}Y\text{-}X$ order (Yaw $\psi$ $\to$ Pitch $\theta$ $\to$ Roll $\phi$):

**Quaternion $\to$ Euler (`quatToEuler`):**

$$\psi = \operatorname{atan2}\!\left(2(wz + xy),\; 1 - 2(y^2 + z^2)\right)$$

$$\theta = \arcsin\!\left(\text{clamp}\!\left(2(wy - zx),\; -1,\; +1\right)\right)$$

$$\phi = \operatorname{atan2}\!\left(2(wx + yz),\; 1 - 2(x^2 + y^2)\right)$$

**Euler $\to$ Quaternion (`eulerToQuat`, $q = q_{\psi} \otimes q_{\theta} \otimes q_{\phi}$):**

With $c_r = \cos(\phi/2),\; s_r = \sin(\phi/2),\; c_p = \cos(\theta/2),\; s_p = \sin(\theta/2),\; c_y = \cos(\psi/2),\; s_y = \sin(\psi/2)$:

$$
q = \begin{bmatrix}
w \\
x \\
y \\
z
\end{bmatrix} = \begin{bmatrix}
c_r c_p c_y + s_r s_p s_y \\
s_r c_p c_y - c_r s_p s_y \\
c_r s_p c_y + s_r c_p s_y \\
c_r c_p s_y - s_r s_p c_y
\end{bmatrix}
$$
