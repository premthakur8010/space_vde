# Replay System

Offline trajectory playback is implemented by `ReplayPlayer` and `AppState` (`ui-space-docking-system-refactored/include/Client.hpp` & `src/Client.cpp`) alongside `ReplayDialog` and `drawReplayBar` (`src/UiWindows.cpp`). It animates 3D viewports and feeds the 12-chart **Analysis** window straight from recorded CSV files, without needing `physics_engine` running or modifying active runs.

---

## 1. Snapshot Routing (`AppState`)

`AppState` maintains `m_live` (latest UDP `StatePacket`) and `m_replay` (`ReplayPlayer`) side by side, routing each workspace cleanly via `ReplayTarget`:

```cpp
// Client.hpp
enum class ReplayTarget { VdeView = 0, SpacecraftView = 1, Both = 2 };

const SimSnapshot& vdeSnapshot() const        { return replayOnVde() ? m_replay : m_live; }
const SimSnapshot& spacecraftSnapshot() const { return replayOnSpacecraft() ? m_replay : m_live; }
const SimSnapshot& analysisSnapshot() const   { return m_replayActive ? m_replay : m_live; }
```

This lets operators inspect a recorded CSV on both 3D viewports together or replay one view while keeping the other live.

---

## 2. File Loading (`ReplayDialog` & `ReplayPlayer::open`)

1. **`ReplayDialog`** scans `space_vde/logs/*.csv` (runs archived via `STORE RUN` plus `simulation_trajectory.csv`) sorted alphabetically, and also provides a file browser (Windows) / path input (Linux) for external CSV files.
2. `ReplayPlayer::open(csvPath)` skips the header line, parses every row containing columns `0..24` into `std::vector<Frame>` (discarding malformed lines cleanly), reorders CSV Euler columns `(yaw, pitch, roll)` into `{roll, pitch, yaw}` radians, sets `m_duration = m_frames.back().timestampS`, and seeks to `m_frames.front().timestampS`.

---

## 3. Playback Stepping & Interpolation

### 3.1 Clock Advance (`ReplayPlayer::update`)

On every `120 Hz` render frame (`dt_frame ≈ 8.33 ms`, scaled by playback speed `s`), `ReplayPlayer` advances the playback timestamp:

```math
t_{\mathrm{play}} \leftarrow \min\left(t_{\mathrm{play}} + \Delta t_{\mathrm{frame}} \cdot s,\; T_{\mathrm{duration}}\right)
```

When `t_play >= T_duration`, playback pauses automatically at the end of the recording.

### 3.2 Frame Lookup & Why Interpolation Exists (`ReplayPlayer::snapshot`)

`ReplayPlayer::snapshot()` uses `std::lower_bound` (`O(log N)` binary search) on `m_frames` to find the recorded CSV row just before (`a`) and just after (`b`) the current render timestamp `t_play`, and blends between them using weight `alpha`:

```math
\alpha = \mathrm{clamp}\left(\frac{t_{\mathrm{play}} - t_a}{t_b - t_a},\; 0,\; 1\right)
```

**Why does `ReplayPlayer` interpolate between `a` and `b`?**
- **Display-rate mismatch:** `vde_sim` draws the screen at `120 Hz` (every `~8.333 ms`), so `t_play` rarely falls on an exact `1 ms` CSV timestamp (`t = 0.008000 s` vs. `0.008333 s`).
- **Variable playback speed & decimation:** When replaying at `0.5x` slow motion, or when a file was logged with `<logdecimation>10</logdecimation>` (`100 Hz`, one row every `10 ms`), stepping rigidly from row to row without blending causes choppy 3D motion on screen.
- **Exactness at default `1000 Hz` logging:** Because `simulation_config.xml` defaults to `<logdecimation>1</logdecimation>` (`1 ms` resolution), neighboring rows `a` and `b` are only `0.05 mm` apart at `0.05 m/s`. Blending across that sub-millisecond fraction keeps playback visually smooth at `120 Hz` while staying true to the recorded trajectory.

### 3.3 Interpolation Equations

For position, velocity, and Euler angle vectors (`chaserPosM`, `targetPosM`, `relPosM`, `relVelMS`, `relEulerRad`), values blend linearly from frame `a` to frame `b`:

```math
\vec{x}(\alpha) = \vec{x}_a + \alpha\left(\vec{x}_b - \vec{x}_a\right)
```

For attitude quaternions (`chaserQuat`, `targetQuat`), `ReplayPlayer` uses **shortest-arc normalized linear interpolation (`nlerpQuat`)**, flipping the sign of `q_b` if the dot product is negative so the mesh never spins more than `180 deg` around the sphere:

```math
\sigma = \begin{cases}
-1, & q_a \cdot q_b < 0 \\
+1, & \mathrm{otherwise}
\end{cases}
```

```math
q_{\mathrm{mix}} = q_a + \alpha\left(\sigma q_b - q_a\right), \qquad q(\alpha) = \frac{q_{\mathrm{mix}}}{\lVert q_{\mathrm{mix}} \rVert}
```

### 3.4 VDE Mapping Parity

`ReplayPlayer::snapshot()` applies the exact same `VdeState` clamp bounds (`[0, z_max]` vertical approach, `+/- 0.100 m` lateral sway, `+/- 0.087 rad` roll/pitch, `+/- 0.174 rad` yaw) used live in `dynamics_engine_main.cpp`.

---

## 4. Transport Controls (`drawReplayBar`)

- **`Play` / `Pause`:** Starts or freezes playback (`Play` automatically rewinds to `0.0 s` if already at `m_duration`).
- **Timeline Scrubber:** Seeks directly to any timestamp inside `[0.0, m_duration]` and refreshes both 3D viewports and plots immediately.
- **Speed Selector:** Switches playback speed between **`0.5x`**, **`1x`**, and **`2x`**.
- **`EXIT REPLAY`:** Clears `ReplayPlayer` buffers and switches active workspaces seamlessly back to live UDP state (`m_live`).
