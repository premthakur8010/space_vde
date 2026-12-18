# Network Communication

All process communication runs over **non-blocking IPv4 UDP datagrams** using `#pragma pack(push, 1)` little-endian binary structs. Sockets never block the `1000 Hz` physics loop or the `120 Hz` render loop, and receivers drain all queued datagrams each cycle so control and UI act strictly on the latest packet.

The authoritative wire contract lives in `space_vde/include/space_docking/network/Protocol.hpp` and is compiled directly into both `physics_engine` and `vde_sim` (`Client.hpp`).

---

## 1. UDP Channels & Packet Validation

This table summarizes all four UDP communication channels used across the system, showing which port each connection uses, which binary struct flows over it, how large the packet is, how fast it updates, and which XML tag overrides the port.

| Port | Direction | Packet Struct | Size | Rate | XML Override |
|---|---|---|---|---|---|
| **`5001`** | `vde_sim` -> `physics_engine` | `RunConfigPacket` | `261 B` | On connect & UI actions | `<configport>` |
| **`5002`** | `physics_engine` -> `vde_sim` | `StatePacket` | `1049 B` | `125 Hz` (`tick % 8 == 0`) | `<stateport>` |
| **`5005`** | VDE Hardware -> `physics_engine` | `HardwareTelemetryPacket` | `225 B` | `500 Hz` (`2 ms`) | `<hardwaretelemetryport>` |
| **`5006`** | `physics_engine` -> VDE Hardware | `HardwareCommandPacket` | `105 B` | `500 Hz` (`tick % 2 == 0`) | `<hardwarecommandport>` |

Every datagram must satisfy three checks on receipt:
1. `rxBytes == sizeof(PacketStruct)`
2. `magic == 0x56444531u` (`"VDE1"`)
3. `version == 1u`

Truncated or mismatched packets are ignored without affecting active state.

---

## 2. Socket Layer (`UdpSocket` & `VisualizationClient`)

- **`UdpSocket` (`space_vde/src/network/UdpSocket.cpp`):** Cross-platform wrapper using Winsock2 on Windows and POSIX `<sys/socket.h>` on Linux, configured with `FIONBIO`/`O_NONBLOCK` and `SO_REUSEADDR` (preventing bind errors after rapid restarts).
- **`VisualizationClient` (`ui-space-docking-system-refactored/src/Client.cpp`):** Connects to `host:configPort`, binds `statePort`, pushes initial `RunConfigPacket`, and drains `:5002` every render frame in `getLatestState()`.

---

## 3. Packet Specifications (`Protocol.hpp`)

All packets share pure SI units, scalar-first quaternions `q(w, x, y, z)`, and `ForceTorque` ordered **`torque` first, `force` second**.

### 3.1 `RunConfigPacket` (`261 B`, UI -> Engine `:5001`)

`RunConfigPacket` is sent by `vde_sim` to `physics_engine` whenever the UI starts up or the user performs a control action (such as clicking `START SIM`, `RESET`, `RELOAD XML`, or applying updated vehicle parameters).

| Field | Type | Meaning |
|---|---|---|
| `magic`, `version` | `uint32_t`, `uint32_t` | `"VDE1"` (`0x56444531`), `1` |
| `chaserMassKg`, `targetMassKg` | `double`, `double` | Spacecraft masses `[kg]` |
| `chaserInertia`, `targetInertia` | `Mat3`, `Mat3` | `3x3` row-major inertia tensors `[kg*m^2]` |
| `orbitRadiusM`, `inclinationRad`, `alongTrackSepM` | `double` x 3 | Orbital reference metadata |
| `frameMapping` | `int32_t` | `0` = `DEFAULT` (`GSP -> Chaser`, `FSP -> Target`) |
| `disturbancesOn` | `uint8_t` | `1` = on, `0` = off |
| `simCommand` | `uint8_t` | `0`=`None` (mid-run mass/inertia update), `1`=`Start`, `2`=`Pause`, `3`=`Reset`, `4`=`ReloadXml` |
| `ngcMode` | `char[63]` | Guidance mode label |

### 3.2 `StatePacket` (`1049 B`, Engine -> UI `:5002 @ 125 Hz`)

`StatePacket` is broadcast from `physics_engine` to `vde_sim` at `125 Hz` (every `8 ms`) so the 3D viewports, numeric panels, and live telemetry charts stay smoothly updated whether physics is paused or running.

| Field | Type | Meaning |
|---|---|---|
| `magic`, `version` | `uint32_t` x 2 | `"VDE1"`, `1` |
| `sequence`, `timeS` | `uint64_t`, `double` | Step count and elapsed simulation time `[s]` |
| `relative` | `RelativeState` (`112 B`) | `r_rel`, `q_rel`, `v_rel`, `qDot_rel` |
| `vde` | `VdeState` (`216 B`) | Clamped VDE pos (`m`), linear rate (`m/s`), Euler (`rad`), angular rate (`rad/s`), moving & overhead `ForceTorque` (`torque` first, `force` second) |
| `chaser`, `target` | `SpacecraftState` (`232 B` each) | Masses, inertias, body rates, and display vectors |
| `ngcChaser`, `ngcTarget` | `ForceTorque` (`48 B` each) | Commanded thruster wrenches |
| `disturbancesOn`, `simRunState` | `uint8_t` x 2 | Disturbances flag; run state (`0` = Paused, `1` = Running) |
| `ngcMode`, `ngcFailureCase` | `char[63]`, `char[64]` | Active mode and fault strings |

### 3.3 `HardwareCommandPacket` (`105 B`, Engine -> VDE Hardware `:5006 @ 500 Hz`)

`HardwareCommandPacket` carries the desired relative docking pose and velocity from `physics_engine` to the physical VDE hardware controller. It is sent immediately on startup (`TRACK_POSE`), every `2 ms` during operation (`tickCount % 2 == 0`), on `Reset` (`RESET_HOME`), and on clean shutdown (`STOP_HOLD`).

| Byte Offset | Field | Type | Size | Meaning |
|---|---|---|---|---|
| `0` | `magic` | `uint32_t` | `4 B` | `0x56444531` (`"VDE1"`) |
| `4` | `version` | `uint32_t` | `4 B` | `1` |
| `8` | `sequence` | `uint64_t` | `8 B` | Monotonic HIL command counter |
| `16` | `timeS` | `double` | `8 B` | Elapsed simulation time `[s]` |
| `24` | `commandMode` | `uint8_t` | `1 B` | `0` = `TRACK_POSE`, `1` = `STOP_HOLD`, `2` = `RESET_HOME` |
| `25` | `relativePose` | `Pose` | `56 B` | Commanded `relPos(x,y,z)` `[m]` + scalar-first `relQuat(w,x,y,z)` |
| `81` | `relativeVelocity` | `Vec3` | `24 B` | Commanded `relVel(x,y,z)` `[m/s]` |

### 3.4 `HardwareTelemetryPacket` (`225 B`, VDE Hardware -> Engine `:5005 @ 500 Hz`)

`HardwareTelemetryPacket` streams measured physical feedback back from the VDE hardware controller to `physics_engine` at `500 Hz`, supplying measured platform pose, the six actuator leg lengths, moving/overhead load-cell wrenches, and the `contactActive` contact flag.

| Byte Offset | Field | Type | Size | Meaning |
|---|---|---|---|---|
| `0` | `magic` | `uint32_t` | `4 B` | `0x56444531` (`"VDE1"`) |
| `4` | `version` | `uint32_t` | `4 B` | `1` |
| `8` | `sequence` | `uint64_t` | `8 B` | Monotonic hardware tick counter |
| `16` | `timeS` | `double` | `8 B` | Hardware clock `[s]` |
| `24` | `measuredRelativePose` | `Pose` | `56 B` | Measured relative pose in Simulation Frame (`m`, `q(w,x,y,z)`) |
| `80` | `legLengths[6]` | `double[6]` | `48 B` | 6 Stewart platform leg actuator lengths `[m]` |
| `128` | `gspForceTorque` | `ForceTorque` | `48 B` | Moving platform wrench: `torque (x,y,z)` `[N*m]` FIRST, `force (x,y,z)` `[N]` SECOND |
| `176` | `fspForceTorque` | `ForceTorque` | `48 B` | Overhead gantry wrench: `torque (x,y,z)` `[N*m]` FIRST, `force (x,y,z)` `[N]` SECOND |
| `224` | `contactActive` | `uint8_t` | `1 B` | `1` = docking contact active, `0` = free flight (gates closed-loop forces) |

---

## 4. Physical VDE Hardware Integration Checklist

When connecting the real ISRO Stewart platform controller instead of running software-only:
1. Update `<hardwarehost>` (and ports if non-default) in `space_vde/config/simulation_config.xml`, or pass `--hw-host`, `--hw-cmd-port`, and `--hw-tel-port` on the CLI.
2. Ensure the hardware controller transmits `225 B` `HardwareTelemetryPacket` with:
   - `#pragma pack(push, 1)` little-endian alignment, `magic = 0x56444531`, `version = 1`
   - Unit quaternion `measuredRelativePose.orientation` (`w` first, `||q||^2 ~ 1.0`)
   - `ForceTorque` ordered `torque` first (`[N*m]`), `force` second (`[N]`) in the canonical Simulation Frame
   - `contactActive = 0` during pre-contact approach and `contactActive = 1` upon physical plate contact
3. Verify firewall rules allow UDP ports `5001`, `5002`, `5005`, `5006` across workstations if `vde_sim`, `physics_engine`, and the hardware target run on separate hosts.
4. Launch via `run_simulation.bat` / `./run_simulation.sh` and confirm `HIL link established with VDE Hardware/Emulator on port 5005` appears in `simulation.log`.
