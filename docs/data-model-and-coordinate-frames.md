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
- **Quaternion-Only Attitude State:** Simulation dynamics integrate unit quaternions (`||q|| = 1.0`) rather than Euler angles, eliminating gimbal lock at `pitch = +/- 90 deg`. Euler angles are derived on demand via `RelativeState::toEuler()` or `quatToEuler()` strictly for human display and CSV diagnostics.
- **Scalar-First Quaternions:** Scalar `w = cos(theta / 2)` is always stored before vector `(x, y, z) = u * sin(theta / 2)`.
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

All dynamics equations, relative state vectors, and HIL packets use one consistent right-handed frame (`+X` forward along the docking axis, `+Y` up, `+Z` right):

![Simulation Docking Coordinate Frame](./images/simulation-frame.jpg)

- **Chaser Initial Position (`D_C`):** Default `(0.100, 0.0, 0.0) m` (`100 mm`), moving along `+X` at `+0.05 m/s`.
- **Target Initial Position (`D_T`):** Default `(0.650, 0.0, 0.0) m` (`650 mm`), stationary at `(0, 0, 0) m/s`.
- **Relative Docking Frame (`RelativeState`):**
  - `r_rel = r_chaser - r_target` starts at `-0.550 m` (`550 mm` gap) and reaches `0.000 m` at docking contact. Positive `r_rel,x > 0` represents contact compression.
  - The UI Spacecraft View renders the Target centered at the origin `(0, 0, 0)` and positions the Chaser using `r_rel`.

*(An earlier intermediate 4-matrix `FrameTransformation` layer was retired because direct simulation-frame propagation plus VDE hardware mapping proved cleaner and eliminated redundant matrix passes.)*

---

### 3.2 Physical VDE Testbed Frame (`B_sp -> P_sp`)

In the physical laboratory VDE rig, the spacecraft horizontal docking axis (`+X`) corresponds to **vertical upward platform travel (`+Z_vde`)** from the fixed floor base `B_sp (0, 0, 0)` toward the overhead gantry `O_sp` (`P_sp` = moving top plate):

![Physical VDE Testbed Frame Mapping (B_sp to P_sp)](./images/bsp-to-psp-frames.jpg)

Before streaming `StatePacket.vde` to `vde_sim`, `dynamics_engine_main.cpp` maps and clamps relative motion into the mechanical travel envelope of the VDE hexapod:

```math
z_{\max,\mathrm{vde}} = \begin{cases}
r_{\mathrm{target},x}, & r_{\mathrm{target},x} > 0 \\
0.650, & \mathrm{otherwise}
\end{cases}, \qquad
z_{\mathrm{raw,vde}} = \begin{cases}
r_{\mathrm{chaser},x}, & r_{\mathrm{target},x} > 0 \\
0.650 + r_{\mathrm{rel},x}, & \mathrm{otherwise}
\end{cases}
```

```math
x_{\mathrm{vde}} = \mathrm{clamp}(r_{\mathrm{rel},y},\, -0.100,\, +0.100)\ \mathrm{m}, \quad y_{\mathrm{vde}} = \mathrm{clamp}(r_{\mathrm{rel},z},\, -0.100,\, +0.100)\ \mathrm{m}, \quad z_{\mathrm{vde}} = \mathrm{clamp}(z_{\mathrm{raw,vde}},\, 0.0,\, z_{\max,\mathrm{vde}})\ \mathrm{m}
```

```math
\vec{v}_{\mathrm{vde}} = \begin{bmatrix}
v_{\mathrm{rel},y} \\
v_{\mathrm{rel},z} \\
v_{\mathrm{rel},x}
\end{bmatrix}, \qquad
\begin{bmatrix}
\phi_{\mathrm{vde}} \\
\theta_{\mathrm{vde}} \\
\psi_{\mathrm{vde}}
\end{bmatrix} =
\begin{bmatrix}
\mathrm{clamp}(\theta_{\mathrm{rel}},\, -0.087,\, +0.087) \\
\mathrm{clamp}(\psi_{\mathrm{rel}},\, -0.087,\, +0.087) \\
\mathrm{clamp}(\phi_{\mathrm{rel}},\, -0.174,\, +0.174)
\end{bmatrix}\ \mathrm{rad}, \qquad
\dot{\vec{\Theta}}_{\mathrm{vde}} = \begin{bmatrix}
\Delta\omega_y \\
\Delta\omega_z \\
\Delta\omega_x
\end{bmatrix}
```

Mechanical clamp bounds correspond to `+/- 100 mm` lateral sway, `[0, 650] mm` vertical approach, `+/- 5 deg` (`+/- 0.087 rad`) roll/pitch tilt, and `+/- 10 deg` (`+/- 0.174 rad`) yaw.

Under standard mounting (`<framemapping>default</framemapping>`), Ground Stewart Platform (`GSP`) load-cell forces act on Chaser and overhead (`FSP`) forces act on Target.

---

## 4. Rotation Conversions (`MathUtils.hpp`)

Quaternion <-> Euler conversions follow intrinsic `Z-Y-X` order (Yaw `psi` -> Pitch `theta` -> Roll `phi`):

**Quaternion to Euler (`quatToEuler`):**

```math
\psi = \mathrm{atan2}\left(2(wz + xy),\; 1 - 2(y^2 + z^2)\right)
```

```math
\theta = \arcsin\left(\mathrm{clamp}\left(2(wy - zx),\; -1,\; +1\right)\right)
```

```math
\phi = \mathrm{atan2}\left(2(wx + yz),\; 1 - 2(x^2 + y^2)\right)
```

**Euler to Quaternion (`eulerToQuat`, where `q = q_yaw * q_pitch * q_roll`):**

Using half-angles `c_r = cos(phi/2)`, `s_r = sin(phi/2)`, `c_p = cos(theta/2)`, `s_p = sin(theta/2)`, `c_y = cos(psi/2)`, and `s_y = sin(psi/2)`:

```math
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
```
