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

On every `120 Hz` render frame (`AppState::update(frameDtS)`):

1. **Clock Advance (`ReplayPlayer::update`):**

   $$t_{\text{play}} \leftarrow \min\!\left(t_{\text{play}} + \Delta t_{\text{frame}} \cdot s,\; T_{\text{duration}}\right)$$

   When $t_{\text{play}} \ge T_{\text{duration}}$, playback pauses automatically at the end of the recording.

2. **$\mathcal{O}(\log N)$ Frame Lookup (`ReplayPlayer::snapshot`):**
   Uses `std::lower_bound` on `m_frames` to find bracketing frames $[a, b]$ around $t_{\text{play}}$ with normalized interpolation weight $\alpha$:

   $$\alpha = \text{clamp}\!\left(\frac{t_{\text{play}} - t_a}{t_b - t_a},\; 0,\; 1\right)$$

3. **Interpolation:**
   - **Vectors & Euler angles** (`chaserPosM`, `targetPosM`, `relPosM`, `relVelMS`, `relEulerRad`):

     $$\vec{x}(\alpha) = \vec{x}_a + \alpha\left(\vec{x}_b - \vec{x}_a\right)$$

   - **Quaternions (`chaserQuat`, `targetQuat`)** via **shortest-arc normalized linear interpolation (`nlerpQuat`)**, ensuring rotations never traverse $> 180^\circ$ across antipodal hemispheres:

     $$
   \sigma = \begin{cases} -1, & q_a \cdot q_b < 0 \\ +1, & \text{otherwise} \end{cases}, \qquad q_{\text{mix}} = q_a + \alpha\left(\sigma q_b - q_a\right), \qquad q(\alpha) = \frac{q_{\text{mix}}}{\|q_{\text{mix}}\|}
   $$

4. **VDE Mapping Parity:** Applies the exact same `VdeState` clamp bounds ($[0, z_{\max,\text{vde}}]$ vertical approach, $\pm 0.100\text{ m}$ lateral sway, $\pm 0.087\text{ rad}$ roll/pitch, $\pm 0.174\text{ rad}$ yaw) used live in `dynamics_engine_main.cpp`.

---

## 4. Transport Controls (`drawReplayBar`)

- **`Play` / `Pause`:** Starts or freezes playback (`Play` automatically rewinds to `0.0 s` if already at `m_duration`).
- **Timeline Scrubber:** Seeks directly to any timestamp inside `[0.0, m_duration]` and refreshes both 3D viewports and plots immediately.
- **Speed Selector:** Switches playback speed between **`0.5x`**, **`1x`**, and **`2x`**.
- **`EXIT REPLAY`:** Clears `ReplayPlayer` buffers and switches active workspaces seamlessly back to live UDP state (`m_live`).
