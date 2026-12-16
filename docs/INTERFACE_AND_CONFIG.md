# Network Protocol, XML Configuration & Operator Guide

Reference for UDP packet formats, `simulation_config.xml` options, command-line overrides, UI controls, 3D model replacement, and connecting physical VDE hardware.

---

## 1. UDP Ports & Packet Formats

All communication uses unconnected binary UDP sockets (`#pragma pack(push, 1)`, little-endian). Every packet starts with `magic = 0x56444531` (`"VDE1"`) and `version = 1`.

| Port | Direction | Packet | Size | Rate | XML Setting |
|---|---|---|---|---|---|
| **`5001`** | `vde_sim` -> `physics_engine` | `RunConfigPacket` | **261 B** | On UI actions | `<configport>` |
| **`5002`** | `physics_engine` -> `vde_sim` | `StatePacket` | **1049 B** | **125 Hz** | `<stateport>` |
| **`5005`** | `HardwareEmulator` -> `physics_engine` | `HardwareTelemetryPacket` | **225 B** | **500 Hz** | `<hardwaretelemetryport>` |
| **`5006`** | `physics_engine` -> `HardwareEmulator` | `HardwareCommandPacket` | **105 B** | **500 Hz** | `<hardwarecommandport>` |

### Packet Contents Summary (`Protocol.hpp` / `UdpPackets.h`)
- **`RunConfigPacket` (`261 B`):** `magic`, `version`, Chaser/Target masses (`kg`) and 3x3 inertias (`kg*m^2`), orbital parameters, `frameMapping` (`0` = Default, `1` = Flipped), `disturbancesOn`, `simCommand` (`0`=ParamUpdate, `1`=Start, `2`=Pause, `3`=Reset, `4`=ReloadXml), and `ngcMode` text.
- **`StatePacket` (`1049 B`):** `magic`, `version`, `sequence`, `timeS`, `relative` docking state, `vde` clamped pose/rates + `moving`/`overhead` load-cell wrenches (`torque` first, `force` second), `chaser`/`target` body & ECI states, `ngcChaser`/`ngcTarget` wrenches, `disturbancesOn`, `simRunState` (`0`=Paused, `1`=Running), and mode strings.
- **`HardwareCommandPacket` (`105 B`):** `magic`, `version`, `sequence`, `timeS`, `commandMode` (`0`=`TRACK_POSE`, `1`=`STOP_HOLD`, `2`=`RESET_HOME`), commanded `relativePose` (`position` in `m`, `q(w,x,y,z)`), and `relativeVelocity` (`m/s`).
- **`HardwareTelemetryPacket` (`225 B`):** `magic`, `version`, `sequence`, `timeS`, `measuredRelativePose` (`m`, `q(w,x,y,z)`), `legLengths[6]` (`m`), `gspForceTorque` (`torque` first in `N*m`, `force` second in `N`), `fspForceTorque`, and `contactActive` (`1` or `0`).

> **How the benchtop emulator adapts these packets:** `space_vde` always sends full-scale SI spacecraft distances (`550 mm` approach along `+X`). Inside `HardwareEmulator`, that `550 mm` gap is scaled down to fit the emulator's small virtual benchtop travel (`43.7 mm` vertical climb to contact, up to `15 mm` sensor squeeze), and its upward contact force is rotated back into `space_vde`'s `-X` direction before sending.

---

## 2. XML Configuration (`space_vde/config/simulation_config.xml`)

| Section | Tag | Units / Options | Meaning |
|---|---|---|---|
| `<chaser>` / `<target>` | `<masskg>` | `kg` (`> 0`) | Spacecraft mass. |
| | `<inertia>` | `kg*m^2` | Diagonal moments `<ixx>`, `<iyy>`, `<izz>`. |
| | `<initialposition>` | `mm` | `<x>`, `<y>`, `<z>` from VDE base `(0,0,0)` (defaults: Chaser `x=100`, Target `x=650`). |
| | `<initialvelocity>` | `m/s` | `<vx>`, `<vy>`, `<vz>` (default Chaser `vx=0.05`). |
| | `<initialangularvelocity>` | `rad/s` | `<wx>`, `<wy>`, `<wz>` body spin rate. |
| `<platform>` | `<framemapping>` | `default` \| `flipped` | Assigns GSP/FSP load-cell frames between Chaser and Target. |
| `<network>` | `<targethost>`, `<configport>`, `<stateport>` | IP, ports | UI destination IP (`127.0.0.1`) and ports (`5001`, `5002`). |
| | `<hardwareenabled>`, `<hardwarehost>`, `<hardwarecommandport>`, `<hardwaretelemetryport>` | bool, IP, ports | Enables HIL (`true`), hardware/emulator IP (`127.0.0.1`), and ports (`5006`, `5005`). |
| `<logging>` | `<enabled>`, `<logdirectory>`, `<logfilename>`, `<logdecimation>` | bool, path, `>= 1` | Enables `simulation.log` + CSV output (`logs/simulation_trajectory.csv`, `logdecimation=1` means 1 row every `1 ms`). |

### Factory Defaults Protection (`default.xml`)
Factory defaults live compiled inside `DefaultConfig.hpp`. Every launch or `RELOAD XML` verifies `config/default.xml` against this built-in copy and restores it automatically if missing or modified (ignoring Windows/Linux line-ending differences). Run `./space_vde/build_win/generate_default_xml.exe` to restore manually.

---

## 3. Command-Line Options (`physics_engine`)

```text
physics_engine [config_path] [options]
  --config <path>         Custom simulation_config.xml path
  --target-ip <host>      Override UI IP
  --state-port <port>     Override UI state port (default: 5002)
  --config-port <port>    Override UI config listen port (default: 5001)
  --hw-host <host>        Override Hardware/Emulator IP
  --hw-cmd-port <port>    Override Hardware command port (default: 5006)
  --hw-tel-port <port>    Override Hardware telemetry port (default: 5005)
  --no-hw                 Run software-only without opening hardware sockets
  --auto-start            Start 1000 Hz physics immediately (skip waiting for START SIM)
```

---

## 4. UI Controls, 3D Models & Physical Hardware Cutover

- **Toolbar Actions (`vde_sim`):**
  - **`START SIM`**: Starts 1000 Hz physics from `READY (PAUSED)` (hidden once running so active HIL runs cannot be paused mid-flight).
  - **`RESET (T=0)`**: Resets simulation to initial state, clears active CSV for a fresh run, and sends `RESET_HOME` to hardware.
  - **`RELOAD XML`**: Re-checks `default.xml`, reloads `simulation_config.xml`, and resets to `T = 0.0 s`.
  - **`STORE RUN`**: Prompts for a custom name and saves a copy of the active `simulation_trajectory.csv` inside `space_vde/logs/`.
  - **`EDIT XML`**: Edit parameters in-app with **`REVERT TO DEFAULT`** and **`SAVE & RELOAD`**.
  - **`REPLAY`**: Browse and play back any saved `.csv` in `space_vde/logs/` (works both before starting a live run and afterwards).
  - **`OPEN ANALYSIS`**: Opens rolling 30-second live plots for any telemetry channel.
- **Custom CAD `.obj` Models:** Drop updated `.obj` / `.mtl` files (`chaser.obj`, `target.obj`, `vde_base.obj`, `vde_gantry.obj`, `vde_platform.obj`, `leg_*.obj`) into `ui-space-docking-system-refactored/assets/models/`, rebuild `vde_sim` (assets auto-copy to `<exe_dir>/models/`), and adjust scale or origin transforms in `Renderer.cpp` if needed.
- **Switching to Physical VDE Hardware:** Update `<hardwarehost>` (and ports if needed) in `simulation_config.xml` to the hardware controller's IP and run the 2-process launcher (`run_simulation.bat` / `.sh`) instead of `HardwareEmulator`.
