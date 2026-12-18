# Configuration Reference

Simulation parameters, network endpoints, and logging behavior are defined in `space_vde/config/simulation_config.xml` (parsed by `XmlConfigLoader.cpp` using tag constants from `XmlTags.hpp`).

---

## 1. Path Lookup & `default.xml` Tamper Protection

- **Dynamic Discovery (`XmlConfigUtils::resolveConfigFilePath`):** Both `physics_engine` and `vde_sim` automatically locate `config/simulation_config.xml` (or `space_vde/config/simulation_config.xml`) by checking explicit CLI `--config` first and walking up up to 4 parent directories from the working directory and executable directory.
- **Compiled-In Factory Defaults (`DefaultConfig.hpp`):** The canonical default XML (`kDefaultConfigXml`) is compiled directly into `physics_engine`, `vde_sim`, and `generate_default_xml`. On every startup, `RELOAD XML`, and `EDIT XML` open, `ensureDefaultConfigNextTo()` checks `config/default.xml` (ignoring CRLF vs. LF differences) and restores it automatically if missing or modified, ensuring **`REVERT TO DEFAULT`** in the UI always restores known-good factory settings.
  Manual restore CLI: `.\space_vde\build_win\generate_default_xml.exe space_vde/config/default.xml`.

---

## 2. `simulation_config.xml` Parameters

Tag matching is case-insensitive (`<!-- ... -->` comments stripped); directory and file names under `<logging>` preserve case for Linux paths.

### `<spacecraft>` -> `<chaser>` and `<target>` (Both Required)

| Tag Path | Type | Units | Default (`chaser`) | Default (`target`) | Validation & Runtime Effect |
|---|---|---|---|---|---|
| `<masskg>` | `double` | `kg` | `50.0` | `100.0` | **Must be > 0.0**. `<= 0.0` returns `INVALID_MASS`. Controls translational acceleration `a = F / m`. |
| `<inertia><ixx>,<iyy>,<izz>` | `double` | `kg*m^2` | `5.0, 5.0, 10.0` | `10.0, 10.0, 20.0` | Diagonal inertia tensor entries (`m[0], m[4], m[8]`). |
| `<initialposition><x>,<y>,<z>` | `double` | `mm` | `100.0, 0.0, 0.0` | `650.0, 0.0, 0.0` | Converted `* 1e-3` to SI meters (`550 mm` initial separation). |
| `<initialvelocity><vx>,<vy>,<vz>` | `double` | `m/s` | `0.05, 0.0, 0.0` | `0.0, 0.0, 0.0` | Initial velocity (`+0.05 m/s` closes `550 mm` in `11.0 s`). |
| `<initialangularvelocity><wx>,<wy>,<wz>` | `double` | `rad/s` | `0.0, 0.0, 0.0` | `0.0, 0.0, 0.0` | Optional initial body spin rates (`0.0` if omitted). |

### `<platform>`

| Tag | Values | Default | Runtime Effect |
|---|---|---|---|
| `<framemapping>` | `default` \| `flipped` | `default` | Standard physical mounting uses `default` (`GSP` loads applied to Chaser, `FSP` to Target). Invalid strings fail with `CONFIG_INVALID_VALUE`. |

### `<network>`

| Tag | Type | Default | Runtime Effect |
|---|---|---|---|
| `<targethost>` | IPv4 string | `127.0.0.1` | Destination IP for `StatePacket` (`125 Hz`) sent to `vde_sim`. |
| `<configport>` | `uint16_t` | `5001` | Validated `1..65535`. Port receiving UI `RunConfigPacket`. |
| `<stateport>` | `uint16_t` | `5002` | Validated `1..65535`. Destination port for `StatePacket`. |
| `<hardwareenabled>` | bool (`true`/`false`) | `true` | Opens (`true`) or disables (`false`) HIL UDP sockets (`:5005` / `:5006`). |
| `<hardwarehost>` | IPv4 string | `127.0.0.1` | IP address of physical VDE controller (or loopback test host). |
| `<hardwarecommandport>` | `uint16_t` | `5006` | Validated `1..65535`. Outbound port for `HardwareCommandPacket` (`500 Hz`). |
| `<hardwaretelemetryport>` | `uint16_t` | `5005` | Validated `1..65535`. Inbound bind port for `HardwareTelemetryPacket` (`500 Hz`). |

### `<logging>`

| Tag | Type | Default | Runtime Effect |
|---|---|---|---|
| `<enabled>` | bool (`true`/`false`) | `true` | Enables/disables `simulation.log` and `CsvLogger` CSV recording. |
| `<logdirectory>` | `string` | `logs` | Output folder (created automatically if missing). |
| `<logfilename>` | `string` | `simulation_trajectory.csv` | Output CSV file name (truncated on initialize/reset). |
| `<logdecimation>` | `uint32_t` (`>= 1`) | `1` | Physics cycles per CSV row (`1` = `1000 Hz`, `10` = `100 Hz`). `0` returns `CONFIG_INVALID_VALUE`. |

---

## 3. Runtime Reload (`EDIT XML` / `RELOAD XML`) & CLI Overrides

- **`EDIT XML` / `RELOAD XML`:** Re-verifies `default.xml`, re-parses `simulation_config.xml`, resets physics cleanly to `T = 0.0 s` (`Paused`), and starts a fresh trajectory CSV.
- **CLI Flags (`physics_engine [config_path] [options]`):** Override XML values per launch without editing files on disk:
  - `--config <path>`
  - `--target-ip <host>`, `--state-port <port>`, `--config-port <port>`
  - `--hw-host <host>`, `--hw-cmd-port <port>`, `--hw-tel-port <port>`
  - `--no-hw` (disables HIL sockets for software-only run)
  - `--auto-start` (starts `1000 Hz` physics immediately without waiting for `START SIM`)
