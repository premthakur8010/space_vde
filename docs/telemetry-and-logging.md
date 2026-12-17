# Telemetry and Logging

The Dynamics Engine separates human-readable diagnostic events from high-rate numerical trajectory output into two files inside `<logdirectory>` (default `space_vde/logs/`):

1. **`simulation.log` (`space_docking::utils::Logger`):** Cold-path startup, UDP control commands, XML checks, and error messages.
2. **`simulation_trajectory.csv` (`space_docking::dynamics::CsvLogger`):** Asynchronous 28-column time-series trajectory and loop-timing proof.

---

## 1. Diagnostic Event Logging (`Logger`)

Operational events are routed through `Logger::getInstance()` (`Logger.hpp` / `Logger.cpp`) via `SD_LOG_INFO`, `SD_LOG_WARN`, and `SD_LOG_ERROR` (`LogMacros.hpp`):

- **Output Destinations:** Prints to `stdout` and appends to `<logdirectory>/simulation.log` whenever `<logging><enabled>` is `true`.
- **Severity Levels:** `Trace`, `Debug`, `Info` (default), `Warn`, `Error`.
- **Format & Crash Safety:** Each line includes a millisecond timestamp, severity tag, source file/line/function, and `[ERROR_CODE_STRING]` prefix for errors, and calls `flush()` immediately so logs persist on abnormal exit.

---

## 2. Asynchronous CSV Telemetry (`CsvLogger`)

### Why Logging Runs on a Background Thread
Performing synchronous disk writes inside the `1000 Hz` physics loop risks `5–50 ms` OS stalls from filesystem journaling, buffer flushes, or antivirus scanners. `CsvLogger` isolates the real-time loop using a **Producer-Consumer queue**:

```text
[1000 Hz Physics Thread]                           [Background Writer Thread]
DynamicsEngine::step(0.001)
  |-> TelemetryAccumulator::addSample(...)
  |-> When m_sampleCount >= logDecimation:
        CsvLogger::log(entry)  --[~50 ns push]-->  [std::queue<QueueItem> (cap = 20,000)]
                                                             |
                                                 Wakes via notify_one() or 20 ms timeout
                                                 Drains up to 128 rows per lock
                                                             |
                                                             v
                                                 Formats & flushes batch to disk
```

- **Decimation (`TelemetryAccumulator`):** Caches every `1 ms` step (`Chaser`, `Target`, `RelativeState`) and emits a `TelemetryLogEntry` snapshot every `<logdecimation>` ticks (`1` = `1000 Hz` default; `10` = `100 Hz`).
- **Bounded Memory (`kMaxQueueCapacity = 20000`):** Holds `20 s` of full `1 kHz` telemetry in RAM. If storage stalls longer, the oldest queued row is dropped so memory stays bounded.
- **Batched I/O (`workerLoop`):** Pops up to `128` queued entries per mutex lock, formats them outside the lock, and flushes cleanly. Stopping `physics_engine` (`Ctrl+C`) calls `engine.flushLogs()` and joins the worker thread so no queued rows are lost.

---

## 3. Loop-Timing Proof & Saving Runs

- **Real-Time Verification:** Each logged row includes `wall_time_s` (real clock since `START SIM`/`RESET`), `cycle_period_us` (elapsed microseconds between consecutive loop starts via `steady_clock`), and `cycle_overrun` (`1` if `cycle_period_us > 1100.0 us`). Every `500 ms` while running, `physics_engine` prints current relative state, and on exit prints mean/min/max loop period and total overruns.
- **Truncation Behavior:** `CsvLogger::open()` opens `simulation_trajectory.csv` in truncate mode, so each launch, `RESET (T=0)`, or `RELOAD XML` starts a clean recording.
- **Preserving Runs (`STORE RUN`):** Clicking **`STORE RUN`** in `vde_sim` checks that `simulation_trajectory.csv` contains at least one data row and copies it to a user-named `.csv` file inside `space_vde/logs/` so it stays available in **`REPLAY`**.
