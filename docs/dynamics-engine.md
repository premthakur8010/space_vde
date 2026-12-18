# Dynamics Engine: Architecture, Equations & Code Guide

The Dynamics Engine (`space_vde/`) is the `1000 Hz` (`dt = 0.001 s`) real-time physics server (`physics_engine`). It receives UI control commands (sent once on UI connection and on operator actions), exchanges `500 Hz` closed-loop telemetry with physical VDE hardware, propagates 6-DOF rigid-body dynamics for both Chaser and Target spacecraft every millisecond, blends hardware encoder feedback when connected, computes relative docking kinematics, broadcasts UI state snapshots at `125 Hz`, and pushes telemetry rows to an off-thread CSV logger.

---

## 1. Execution Flow per 1 ms Cycle

Every iteration of the `1000 Hz` loop in `dynamics_engine_main.cpp` executes the sequence below:

![Dynamics Engine 1 ms Cycle Execution Flow](./images/dynamics-1ms-cycle.jpg)

1. **Poll UI Commands (`UDP :5001`):** Non-blocking read of `RunConfigPacket` (sent by `vde_sim` on startup and on user clicks like `START SIM`, `RESET`, `RELOAD XML`, or parameter edits).
2. **Drain VDE Hardware Telemetry (`UDP :5005`):** Keep only the newest valid `225 B` `HardwareTelemetryPacket`, compute platform tracking lag (`commanded - measured`), and gate load-cell wrenches on `contactActive != 0`.
3. **Advance Physics (`DynamicsEngine::step(0.001)`):** When running, sum forces/torques, propagate Chaser & Target 6-DOF states, compute poses and relative docking state, and push a row to `CsvLogger`.
4. **Broadcast Outputs:** Every `2 ms` (`500 Hz`), send `HardwareCommandPacket` to `:5006`. Every `8 ms` (`125 Hz`), send `StatePacket` to `vde_sim` on `:5002`.
5. **Hybrid 1 ms Wait Loop:** Yield CPU while `> 200 us` remain in the cycle, then spin-wait on `steady_clock` for the final `<= 200 us`.

---

## 2. Core Source Modules

| Header / Source (`space_vde/`) | Class & Primary Responsibility |
|---|---|
| `dynamics_engine/Types.hpp` | Canonical structs (`Pose`, `ForceTorque`, `BodyState`, `RelativeState`, `GspFeedback`), `ErrorCode`, and `kMinQuatNormSq = 0.5`. |
| `dynamics_engine/SpacecraftDynamics.hpp/.cpp` | 6-DOF translational & rotational propagation for a single rigid body (`setup()`, `move()`). |
| `dynamics_engine/RelativeKinematics.hpp/.cpp` | Computes relative position, velocity, quaternion attitude, and quaternion derivative between Chaser and Target. |
| `dynamics_engine/SpacecraftPoseComputation.hpp/.cpp` | Switches cleanly between software simulation (`SIL`) and hardware encoder blending (`HIL`). |
| `dynamics_engine/DynamicsEngine.hpp/.cpp` | Central coordinator owning `m_chaser`, `m_target`, kinematics, pose computation, and `CsvLogger`. |
| `dynamics_engine/XmlConfigLoader.hpp/.cpp`, `DefaultConfig.hpp` | Parses `simulation_config.xml` and verifies/repairs `default.xml` against compiled-in factory defaults. |
| `dynamics_engine/CsvLogger.hpp/.cpp` | Decimation accumulator and background writer thread for `simulation_trajectory.csv`. |
| `network/Protocol.hpp`, `UdpSocket.hpp/.cpp` | Packed binary wire contracts and non-blocking BSD/Winsock2 UDP sockets. |
| `utils/MathUtils.hpp`, `Logger.hpp/.cpp` | `quatToEuler()` / `eulerToQuat()`, tolerances, and thread-safe diagnostic logging (`simulation.log`). |

---

## 3. Physics Equations & Where Every Input Comes From

### 3.1 Net Force & Torque Summation (`DynamicsEngine.cpp`)

Before moving either spacecraft, `DynamicsEngine::step()` combines two inputs for each body (`i` = Chaser or Target):

- **Sensor contact loads (`F_sensor`, `tau_sensor`):** Read from `m_currentTelemetry`, which arrives over UDP `:5005` (`HardwareTelemetryPacket`, `225 B`) from the physical VDE load cells when `contactActive != 0`. Under standard mounting (`<framemapping>default</framemapping>`), Ground Stewart Platform (`GSP`) loads act on Chaser and Flight Stewart Platform (`FSP`) loads act on Target.
- **Guidance thruster loads (`F_ngc`, `tau_ngc`):** Read from `m_ngcForces[0]` (Chaser) and `m_ngcForces[1]` (Target), injected via `DynamicsEngine::setNgcForces()` (`0` during unforced approach).

```math
\vec{F}_{\mathrm{total},i} = \vec{F}_{\mathrm{sensor},i} + \vec{F}_{\mathrm{ngc},i}, \qquad \vec{\tau}_{\mathrm{total},i} = \vec{\tau}_{\mathrm{sensor},i} + \vec{\tau}_{\mathrm{ngc},i}
```

### 3.2 Translational Motion — Newton's 2nd Law (`SpacecraftDynamics.cpp`)

Inside `SpacecraftDynamics::move(const ForceTorque& w, double dt)` (called separately for `m_chaser` and `m_target`):
- **`m` (`m_mass`):** Loaded from `simulation_config.xml` (`<masskg>`, default `50.0 kg` Chaser / `100.0 kg` Target) via `setup()`, or updated live via UDP `RunConfigPacket`.
- **`F_total` (`w.force`):** Net force computed in Step 3.1.
- **`v(t)` and `r(t)` (`m_state.velocity`, `m_state.pose.position`):** Initialized from XML (`<initialvelocity>`, `<initialposition>` converted from `mm` to `m`) at `T = 0.0 s`, then carried forward step-to-step (`dt = 0.001 s`).

First, linear acceleration is computed using pre-inverted mass (`invMass = 1.0 / m_mass`), velocity is updated (`v(t + dt)`), and position immediately uses that **newly updated velocity** (**Semi-Implicit / Symplectic Euler**):

```math
\vec{a}(t) = \frac{\vec{F}_{\mathrm{total}}}{m}
```

```math
\vec{v}(t + dt) = \vec{v}(t) + \vec{a}(t)\,dt
```

```math
\vec{r}(t + dt) = \vec{r}(t) + \vec{v}(t + dt)\,dt
```

```cpp
// SpacecraftDynamics.cpp
const double invMass = 1.0 / m_mass;
const Vector3 linAcc{ w.force.x * invMass, w.force.y * invMass, w.force.z * invMass };

m_state.velocity.x += linAcc.x * dt;
m_state.velocity.y += linAcc.y * dt;
m_state.velocity.z += linAcc.z * dt;

m_state.pose.position.x += m_state.velocity.x * dt;
m_state.pose.position.y += m_state.velocity.y * dt;
m_state.pose.position.z += m_state.velocity.z * dt;
```

**Why Semi-Implicit (Symplectic) Euler at `1000 Hz` instead of Explicit Euler or RK4?**
- **Vs. Explicit Euler:** Explicit Euler uses the old velocity `v(t)` to update position, which injects artificial mechanical energy each tick and causes motion to drift/grow. Updating position with `v(t + dt)` conserves energy cleanly.
- **Vs. RK4:** RK4 needs 4 intermediate force evaluations inside one `1 ms` step, which cannot sub-sample discrete `500 Hz` external hardware packets mid-step. At `dt = 0.001 s`, single-step Symplectic Euler truncation error is already `O(dt^2) ~ 1e-6` while running in well under one microsecond.

### 3.3 Rotational Dynamics — Euler's Equations (`SpacecraftDynamics.cpp`)

Still inside `SpacecraftDynamics::move()`:
- **Inertia tensor `I` (`m_inertia`):** Principal diagonal moments `I_xx, I_yy, I_zz` (`m[0], m[4], m[8]`) loaded from `<inertia>` in `simulation_config.xml` (or updated via `RunConfigPacket`). Values `<= 1e-9` guard against division by zero.
- **Net torque `tau_total` (`w.torque`):** From Step 3.1 (`sensor + ngc`).
- **Angular velocity `omega` (`m_state.angularRate`):** Initialized from `<initialangularvelocity>` in XML (`wx, wy, wz` in `rad/s`, `0` by default) and propagated each step.

Euler's rigid-body rotational equation in the principal body frame accounts for both applied torque and gyroscopic cross-coupling (`omega x (I * omega)`):

```math
\vec{\tau}_{\mathrm{total}} = \mathbf{I}\dot{\vec{\omega}} + \vec{\omega} \times (\mathbf{I}\vec{\omega}) \implies \dot{\vec{\omega}} = \mathbf{I}^{-1}\left(\vec{\tau}_{\mathrm{total}} - \vec{\omega} \times (\mathbf{I}\vec{\omega})\right)
```

Expanding into individual `X, Y, Z` scalar axes gives angular accelerations `alpha_x, alpha_y, alpha_z`, which integrate directly into the new angular velocity `omega(t + dt)`:

```math
\begin{aligned}
\alpha_x &= \frac{\tau_x - (I_{zz} - I_{yy})\,\omega_y\,\omega_z}{I_{xx}} \\
\alpha_y &= \frac{\tau_y - (I_{xx} - I_{zz})\,\omega_z\,\omega_x}{I_{yy}} \\
\alpha_z &= \frac{\tau_z - (I_{yy} - I_{xx})\,\omega_x\,\omega_y}{I_{zz}}
\end{aligned}
```

```math
\vec{\omega}(t + dt) = \vec{\omega}(t) + \vec{\alpha}\,dt
```

```cpp
// SpacecraftDynamics.cpp
const double alphaX = (w.torque.x - (Izz - Iyy) * wy * wz) * invIxx;
const double alphaY = (w.torque.y - (Ixx - Izz) * wz * wx) * invIyy;
const double alphaZ = (w.torque.z - (Iyy - Ixx) * wx * wy) * invIzz;

m_state.angularRate.x += alphaX * dt;
m_state.angularRate.y += alphaY * dt;
m_state.angularRate.z += alphaZ * dt;
```

### 3.4 Attitude Kinematics & Re-Normalization (`SpacecraftDynamics.cpp`)

To track 3D orientation without Euler gimbal lock, `m_state.pose.orientation` holds unit quaternion `q = [w, x, y, z]^T` (initialized to identity `[1, 0, 0, 0]` at `T = 0.0 s`) and evolves from the body angular velocity `omega = [omega_x, omega_y, omega_z]^T` updated in Step 3.3:

```math
\dot{q} = \frac{1}{2}\,q \otimes \vec{\omega} = \frac{1}{2} \begin{bmatrix}
-x\omega_x - y\omega_y - z\omega_z \\
 w\omega_x + y\omega_z - z\omega_y \\
 w\omega_y - x\omega_z + z\omega_x \\
 w\omega_z + x\omega_y - y\omega_x
\end{bmatrix}
```

```math
q_{\mathrm{raw}} = q(t) + \dot{q}\,dt, \qquad q(t + dt) = \frac{q_{\mathrm{raw}}}{\lVert q_{\mathrm{raw}} \rVert} \quad (\mathrm{when}\ \lVert q_{\mathrm{raw}} \rVert > 10^{-12})
```

Normalizing `q_raw` after every millisecond ensures floating-point rounding over tens of thousands of steps never stretches or skews rotations.

---

## 4. Hardware Presence Detection & Pose Blending (`SpacecraftPoseComputation.cpp`)

`SpacecraftPoseComputation::compute(chaser, target, gspFeedback)` checks `m_latestGspFeedback` (populated from `HardwareTelemetryPacket.measuredRelativePose` in `applyHardwareTelemetry()`). It uses `kMinQuatNormSq = 0.5` (`Types.hpp`, halfway between `0.0` uninitialized feedback and `1.0` valid unit quaternion):

```math
\lVert q \rVert^2 = q_w^2 + q_x^2 + q_y^2 + q_z^2
```

- **Software Mode (`||q||^2 <= 0.5`):** No hardware telemetry has arrived; returns the pure mathematical poses `{c.pose, t.pose}`.
- **Hardware Mode (`||q||^2 > 0.5`):** Live unit-quaternion hardware telemetry is active. `applyHardwareTelemetry()` sets `f.pose.position` to the physical tracking offset (`commandedRelPos - measuredRelPos`), and `compute()` adds that offset to Target position so the output reflects real platform lag:

```cpp
// SpacecraftPoseComputation.cpp
if (qNormSq > kMinQuatNormSq) {
    Pose targetWithPlatform = t.pose;
    targetWithPlatform.position.x += f.pose.position.x;
    targetWithPlatform.position.y += f.pose.position.y;
    targetWithPlatform.position.z += f.pose.position.z;
    return std::array<Pose, 2>{c.pose, targetWithPlatform};
}
return std::array<Pose, 2>{c.pose, t.pose};
```

---

## 5. Relative Docking Kinematics (`RelativeKinematics.cpp`)

Using the updated `BodyState` objects from `m_chaser` and `m_target`, `RelativeKinematics::compute(chaser, target)` calculates the 14-element relative state `RelativeState` streamed out to hardware (`:5006`), UI (`:5002`), and CSV (`CsvLogger`):

```math
\vec{r}_{\mathrm{rel}} = \vec{r}_{\mathrm{chaser}} - \vec{r}_{\mathrm{target}}, \qquad \vec{v}_{\mathrm{rel}} = \vec{v}_{\mathrm{chaser}} - \vec{v}_{\mathrm{target}}
```

```math
q_{\mathrm{target}}^* = \begin{bmatrix} q_{t,w} & -q_{t,x} & -q_{t,y} & -q_{t,z} \end{bmatrix}^T, \qquad q_{\mathrm{rel}} = q_{\mathrm{target}}^* \otimes q_{\mathrm{chaser}}
```

```math
\vec{\omega}_{\mathrm{rel}} = \vec{\omega}_{\mathrm{chaser}} - \vec{\omega}_{\mathrm{target}}, \qquad \dot{q}_{\mathrm{rel}} = \frac{1}{2}\,q_{\mathrm{rel}} \otimes \begin{bmatrix}
0 \\
\vec{\omega}_{\mathrm{rel}}
\end{bmatrix}
```

```cpp
// RelativeKinematics.cpp
const Quaternion targetInv{
    target.pose.orientation.w,
    -target.pose.orientation.x,
    -target.pose.orientation.y,
    -target.pose.orientation.z
};
rel.pose.orientation = multiplyQuaternions(targetInv, chaser.pose.orientation);
```

---

## 6. Pre-Contact Noise Gating & Closed-Loop Contact Physics (`dynamics_engine_main.cpp`)

Physical VDE load-cell sensors carry small baseline measurement noise even in open space prior to mechanical docking. `applyHardwareTelemetry()` prevents that noise from drifting the approach trajectory:

```cpp
// dynamics_engine_main.cpp
outRawMoving   = hwPkt.gspForceTorque;      // Always forwarded to UI StatePacket gauges
outRawOverhead = hwPkt.fspForceTorque;

if (hwPkt.contactActive != 0) {
    telemetry.groundStewartPlatformForces = hwPkt.gspForceTorque;
    telemetry.flightStewartPlatformForces = hwPkt.fspForceTorque;
}
```

1. **Free Approach (`contactActive == 0`):** Raw load-cell noise is displayed live on `vde_sim` force gauges, while zero contact force enters `DynamicsEngine` so pre-contact motion remains unperturbed.
2. **Impact & Rebound (`contactActive != 0`):** When physical docking interfaces meet, `gspForceTorque` and `fspForceTorque` pass straight into `DynamicsEngine::step()`. Newton's 2nd law decelerates the Chaser, reverses approach velocity cleanly, and commands the hardware platform to retract on `:5006` until separation opens (`contactActive = 0`).

---

## 7. Deterministic `1000 Hz` Loop Timing

- **Windows OS Timer Precision:** Calls `timeBeginPeriod(1)` on startup and `timeEndPeriod(1)` on shutdown so thread yields wake at `1 ms` precision instead of the Windows default `15.6 ms` tick.
- **Hybrid Yield + Spin-Wait:** While `remaining = 1000 us - elapsed > 200 us`, the loop calls `std::this_thread::yield()` to leave CPU time for `vde_sim` and other OS tasks; for the final `<= 200 us`, it busy-spins on `std::chrono::steady_clock::now()`.
- **Measured Period Tracking:** Every running cycle's elapsed period (`cycle_period_us`) is logged to CSV and summarized at exit (`mean`, `min`, `max`, and overruns `> 1100.0 us`).
