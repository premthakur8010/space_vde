# Dynamics Engine: Architecture, Equations & Code Guide

The Dynamics Engine (`space_vde/`) is the `1000 Hz` ($dt = 0.001\text{ s}$) real-time physics server (`physics_engine`). It receives UI control commands (sent once on UI connection and on operator actions), exchanges `500 Hz` closed-loop telemetry with physical VDE hardware, propagates 6-DOF rigid-body dynamics for both Chaser and Target spacecraft every millisecond, blends hardware encoder feedback when connected, computes relative docking kinematics, broadcasts UI state snapshots at `125 Hz`, and pushes telemetry rows to an off-thread CSV logger.

---

## 1. Execution Call Graph per 1 ms Cycle

```text
dynamics_engine_main.cpp (1000 Hz while loop, steady_clock)
  |
  |-- [Step 1]  Poll UDP :5001 (configReceiver, non-blocking RunConfigPacket; sent on UI connect/actions)
  |               |-- Start / Pause / Reset / ReloadXml
  |               '-- Param update (SimCommand::None) -> DynamicsEngine::updateParameters()
  |
  |-- [Step 1b] Drain UDP :5005 (hwTelemetryReceiver, keep freshest HardwareTelemetryPacket)
  |               '-- applyHardwareTelemetry():
  |                     |-- Compute pose tracking offset (commandedRel - measuredRel) -> GspFeedback
  |                     |-- Gate load-cell forces on contactActive != 0 (raw forces retained for UI display)
  |                     '-- Inject telemetry and feedback into DynamicsEngine
  |
  |-- [Step 2]  If running: DynamicsEngine::step(0.001)
  |               |-- 2.1 Sum routed platform contact wrenches + NGC thruster wrenches
  |               |-- 2.2 m_chaser.move(chaserTotalFT, 0.001)    [Symplectic Euler 6-DOF + quat normalize]
  |               |-- 2.3 m_target.move(targetTotalFT, 0.001)    [Symplectic Euler 6-DOF + quat normalize]
  |               |-- 2.4 m_poseComputation.compute(chaser, target, gspFeedback)  [SIL vs HIL pose]
  |               |-- 2.5 m_relativeKinematics.compute(chaser, target)            [RelativeState Y]
  |               '-- 2.6 TelemetryAccumulator + CsvLogger::log(entry)            [Async disk queue]
  |
  |-- [Step 2b] Every 2 ticks (500 Hz): buildHardwareCommand(TRACK_POSE) -> UDP :5006
  |-- [Step 3]  Every 8 ticks (125 Hz): pack clamped VdeState + SpacecraftState -> UDP :5002
  |-- [Step 4]  Every 500 running steps (2 Hz): print position, closing rate, and yaw to stdout
  '-- [Step 5]  Hybrid wait: std::this_thread::yield() (>200 us left), spin-wait last <=200 us
```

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

## 3. Physics Equations & C++ Mapping

### 3.1 Net Wrench Summation (`DynamicsEngine.cpp`)

`DynamicsEngine::step()` sums incoming platform sensor loads (`GSP` for Chaser, `FSP` for Target under standard configuration) with active thruster/guidance commands (`m_ngcForces`):

$$\vec{F}_{\text{total},i} = \vec{F}_{\text{sensor},i} + \vec{F}_{\text{ngc},i}, \qquad \vec{\tau}_{\text{total},i} = \vec{\tau}_{\text{sensor},i} + \vec{\tau}_{\text{ngc},i} \qquad (i \in \{\text{Chaser}, \text{Target}\})$$

### 3.2 Translational Motion — Newton's 2nd Law (`SpacecraftDynamics.cpp`)

`SpacecraftDynamics::move(const ForceTorque& w, double dt)` validates $m > 0$ (`m_mass > 0.0`) and $dt > 0$, pre-computes $m^{-1}$ (`invMass = 1.0 / m_mass`), and integrates translation using **Semi-Implicit (Symplectic) Euler**:

$$\vec{a}(t) = \frac{\vec{F}_{\text{total}}}{m}$$

$$\vec{v}(t + dt) = \vec{v}(t) + \vec{a}(t)\,dt$$

$$\vec{r}(t + dt) = \vec{r}(t) + \vec{v}(t + dt)\,dt$$

Note that $\vec{r}(t + dt)$ uses the **newly updated velocity** $\vec{v}(t + dt)$, which makes the integrator symplectic.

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

**Why Semi-Implicit (Symplectic) Euler at `1000 Hz`?**
- **Vs. Explicit Euler:** Standard explicit Euler uses old velocity $\vec{v}(t)$ for position updates, injecting artificial mechanical energy on every tick and destabilizing oscillatory or orbital motion. Using $\vec{v}(t + dt)$ preserves phase-space volume and bounds energy drift cleanly.
- **Vs. RK4:** RK4 requires four sub-step force evaluations per tick and cannot sub-sample discrete `500 Hz` external hardware telemetry mid-step. At $dt = 0.001\text{ s}$, single-step Symplectic Euler truncation error is already $\mathcal{O}(dt^2) \approx 10^{-6}$ while running in sub-microsecond time inside the $1\text{ ms}$ cycle budget.

### 3.3 Rotational Dynamics — Euler's Equations (`SpacecraftDynamics.cpp`)

In each spacecraft's principal body frame with diagonal inertia tensor $\mathbf{I} = \text{diag}(I_{xx}, I_{yy}, I_{zz})$ (guarded for $I_* > 10^{-9}$) and body angular velocity $\vec{\omega} = [\omega_x, \omega_y, \omega_z]^T$:

$$\vec{\tau}_{\text{total}} = \mathbf{I}\dot{\vec{\omega}} + \vec{\omega} \times (\mathbf{I}\vec{\omega}) \implies \dot{\vec{\omega}} = \mathbf{I}^{-1}\left(\vec{\tau}_{\text{total}} - \vec{\omega} \times (\mathbf{I}\vec{\omega})\right)$$

Expanding component-wise gives the angular accelerations $(\alpha_x, \alpha_y, \alpha_z)$ and updated angular rate $\vec{\omega}(t + dt)$:

$$\alpha_x = \frac{\tau_x - (I_{zz} - I_{yy})\,\omega_y\,\omega_z}{I_{xx}}, \qquad \alpha_y = \frac{\tau_y - (I_{xx} - I_{zz})\,\omega_z\,\omega_x}{I_{yy}}, \qquad \alpha_z = \frac{\tau_z - (I_{yy} - I_{xx})\,\omega_x\,\omega_y}{I_{zz}}$$

$$\vec{\omega}(t + dt) = \vec{\omega}(t) + \vec{\alpha}\,dt$$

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

Unit quaternion $q = [w, x, y, z]^T$ updates from body angular velocity $\vec{\omega} = [\omega_x, \omega_y, \omega_z]^T$ without gimbal lock:

$$
\dot{q} = \frac{1}{2}\,q \otimes \vec{\omega} = \frac{1}{2} \begin{bmatrix}
-x\omega_x - y\omega_y - z\omega_z \\
 w\omega_x + y\omega_z - z\omega_y \\
 w\omega_y - x\omega_z + z\omega_x \\
 w\omega_z + x\omega_y - y\omega_x
\end{bmatrix}
$$

$$q_{\text{raw}} = q(t) + \dot{q}\,dt, \qquad q(t + dt) = \frac{q_{\text{raw}}}{\lVert q_{\text{raw}} \rVert} \quad (\text{when } \lVert q_{\text{raw}} \rVert > 10^{-12})$$

Re-normalizing every millisecond prevents floating-point drift from skewing rotation matrices over long runs.

---

## 4. Hardware Presence Detection & Pose Blending (`SpacecraftPoseComputation.cpp`)

`SpacecraftPoseComputation::compute(chaser, target, gspFeedback)` operates identically in standalone software runs (`SIL`) and live testbed runs (`HIL`) using `kMinQuatNormSq = 0.5` (`Types.hpp`, halfway between $0.0$ uninitialized feedback and $1.0$ unit quaternion):

$$\lVert q \rVert^2 = q_w^2 + q_x^2 + q_y^2 + q_z^2$$

- **Software Mode ($\lVert q \rVert^2 \le 0.5$):** No hardware telemetry present; returns pure integrated poses $\{c.\text{pose},\, t.\text{pose}\}$.
- **Hardware Mode ($\lVert q \rVert^2 > 0.5$):** `applyHardwareTelemetry()` computes tracking lag $\Delta\vec{p} = \vec{r}_{\text{rel,cmd}} - \vec{r}_{\text{rel,meas}}$ and `compute()` offsets Target position so kinematics and visualization track real platform response:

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

`RelativeKinematics::compute(chaser, target)` outputs the 14-element relative state `RelativeState` sent to hardware (`:5006`) and UI (`:5002`):

$$\vec{r}_{\text{rel}} = \vec{r}_{\text{chaser}} - \vec{r}_{\text{target}}, \qquad \vec{v}_{\text{rel}} = \vec{v}_{\text{chaser}} - \vec{v}_{\text{target}}$$

$$q_{\text{target}}^* = \begin{bmatrix} q_{t,w} & -q_{t,x} & -q_{t,y} & -q_{t,z} \end{bmatrix}^T, \qquad q_{\text{rel}} = q_{\text{target}}^* \otimes q_{\text{chaser}}$$

$$
\vec{\omega}_{\text{rel}} = \vec{\omega}_{\text{chaser}} - \vec{\omega}_{\text{target}}, \qquad \dot{q}_{\text{rel}} = \frac{1}{2}\,q_{\text{rel}} \otimes \begin{bmatrix}
0 \\
\vec{\omega}_{\text{rel}}
\end{bmatrix}
$$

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

Physical VDE load-cell sensors carry small baseline measurement noise even in open space prior to mechanical docking. `applyHardwareTelemetry()` handles this without corrupting approach trajectories:

```cpp
// dynamics_engine_main.cpp
outRawMoving   = hwPkt.gspForceTorque;      // Always forwarded to UI StatePacket gauges
outRawOverhead = hwPkt.fspForceTorque;

if (hwPkt.contactActive != 0) {
    telemetry.groundStewartPlatformForces = hwPkt.gspForceTorque;
    telemetry.flightStewartPlatformForces = hwPkt.fspForceTorque;
}
```

1. **Free Approach (`contactActive == 0`):** Raw load-cell noise is displayed live on `vde_sim` force gauges, while zero contact force is injected into `DynamicsEngine` so pre-contact motion stays unperturbed.
2. **Impact & Rebound (`contactActive != 0`):** When physical docking interfaces meet, `gspForceTorque` and `fspForceTorque` pass straight into `DynamicsEngine::step()`. Newton's 2nd law decelerates the Chaser, reverses approach velocity cleanly, and commands the hardware platform to retract on `:5006` until contact opens (`contactActive = 0`).

---

## 7. Deterministic `1000 Hz` Loop Timing

- **Windows OS Timer Precision:** Calls `timeBeginPeriod(1)` on startup and `timeEndPeriod(1)` on shutdown so thread yields wake at `1 ms` precision instead of the Windows default `15.6 ms` tick.
- **Hybrid Yield + Spin-Wait:** While `remaining = 1000 us - elapsed > 200 us`, the loop calls `std::this_thread::yield()` to leave CPU time for `vde_sim` and other OS tasks; for the final `<= 200 us`, it busy-spins on `std::chrono::steady_clock::now()`.
- **Measured Period Tracking:** Every running cycle's elapsed period (`cycle_period_us`) is logged to CSV and summarized at exit (`mean`, `min`, `max`, and overruns `> 1100.0 us`).
