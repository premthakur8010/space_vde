# Error Codes

Status and fault codes across the Dynamics Engine are unified in `space_docking::dynamics::ErrorCode` (`space_vde/include/space_docking/dynamics_engine/Types.hpp`), grouped by negative numerical band. When passed to `SD_LOG_ERROR(ec, msg)`, `errorCodeToString(ec)` prepends `[ENUM_NAME]` in both `stdout` and `simulation.log`.

---

## 1. Dynamics Engine `ErrorCode` Reference (`Types.hpp`)

| Range & Code | Name | Where Triggered & Behavior |
|---|---|---|
| **General** | | |
| `0` | `OK` | Operation succeeded cleanly. |
| `-1` | `UNKNOWN_ERROR` | Unclassified internal error (unknown codes render as `"UNKNOWN_ERROR_CODE"`). |
| `-2` | `INVALID_ARGUMENT` | Empty path passed to `CsvLogger::open("")`. |
| `-3` | `NOT_INITIALIZED` | `DynamicsEngine::step()` or `CsvLogger::log()` called before `initialize()` / `open()`, or `SpacecraftDynamics::move()` called with `mass <= 0`. Returns without stepping. |
| **XML Config** | | |
| `-10` | `CONFIG_FILE_NOT_FOUND` | XML config path could not be opened. Startup aborts (`exit 1`); `ReloadXml` keeps previous active config. |
| `-11` | `CONFIG_PARSE_ERROR` | Config file is empty after comment stripping. Startup aborts (`exit 1`). |
| `-12` | `CONFIG_MISSING_TAG` | Required `<chaser>` or `<target>` block is missing. Startup aborts (`exit 1`). |
| `-13` | `CONFIG_INVALID_VALUE` | Invalid `<framemapping>`, boolean flag, `<logdecimation>` (`0` or non-integer), or port outside `1..65535`. Startup aborts (`exit 1`). |
| **Physics Params** | | |
| `-20` | `INVALID_MASS` | Chaser or Target mass is `<= 0.0 kg`. Rejected in `XmlConfigLoader` and `SpacecraftDynamics::setup()` to prevent division by zero. |
| `-22` | `INVALID_TIMESTEP` | `dt <= 0.0 s` passed to `SpacecraftDynamics::move()`. Logs error and leaves state unchanged. |
| **Networking** | | |
| `-60` | `NETWORK_ERROR` | OS failed to create/open a UDP socket (`stateSender` or `hwCommandSender`). |
| `-61` | `SOCKET_BIND_FAILED` | Failed to bind UDP listening port (`5001` config or `5005` HIL telemetry) — typically means another `physics_engine` instance is already holding the port. |
| **File I/O** | | |
| `-70` | `FILE_OPEN_FAILED` | `CsvLogger::open()` failed to create directory or open destination CSV. `DynamicsEngine::initialize()` logs the error and runs without CSV output. |

*(Additional bands in `Types.hpp` reserve codes `-21` `INVALID_INERTIA`, `-30..-33` numerical integration guards, `-40..-43` corridor/platform limits, `-50..-51` `TIMEOUT` / `REALTIME_DEADLINE_MISSED`, and `-71` `LOG_WRITE_FAILED` for future GNC/safety modules.)*

---

## 2. Factory Defaults Check (`DefaultFileStatus`)

Defined in `space_vde/include/space_docking/dynamics_engine/DefaultConfig.hpp` and checked on startup by `physics_engine`, `vde_sim`, and `generate_default_xml`:

| Status | Meaning |
|---|---|
| `Intact` | `config/default.xml` matches compiled-in `kDefaultConfigXml` (line endings ignored). |
| `RestoredMissing` | `config/default.xml` was missing and was recreated automatically. |
| `RestoredTampered` | `config/default.xml` differed from factory defaults and was overwritten cleanly (`SD_LOG_WARN`). |
| `WriteFailed` | Filesystem denied permission to create/overwrite `default.xml` (`generate_default_xml` returns exit code `1`). |

---

## 3. UI Client Socket Errors (`vde::ErrorCode`)

Defined in `ui-space-docking-system-refactored/include/Client.hpp` for `VisualizationClient`:

| Value | Name | Cause |
|---|---|---|
| `0` | `Ok` | Non-blocking TX/RX sockets opened, UI receive port (`5002`) bound, and initial `RunConfigPacket` sent. |
| `1` | `SocketError` | UDP socket creation failed. |
| `2` | `BindError` | Failed to bind local UI receive port (`5002`) — check for another open `vde_sim` instance. |
| `3` | `SendError` | UDP `sendto()` failed when transmitting `RunConfigPacket`. |
| `4` | `InvalidConfig` | Invalid IPv4 host address passed to `VisualizationClient::connect()`. |
