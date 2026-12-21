# 3D Visualizer & Operator Console (`vde_sim`): Architecture & Code Guide

The 3D Visualizer (`ui-space-docking-system-refactored/`) is the `120 Hz` (`8.333 ms` per frame) desktop operator console (`vde_sim`) built with **GLFW**, **OpenGL 4.5 Core (GLAD)**, **GLM**, **Dear ImGui** (docking + multi-viewports), and **ImPlot**. It communicates with `physics_engine` over non-blocking UDP, renders two interactive 4x MSAA 3D viewports (**VDE View** and **Spacecraft View**), plots live 30-second scrolling charts across up to 24 simultaneous graphs, edits `simulation_config.xml` in-app, archives runs, and plays back saved CSV trajectories offline.

---

## 1. Execution Flow per `120 Hz` Frame (`src/main.cpp`)

### Startup Sequence
Before entering the render loop, `main()` initializes the window, graphics context, and network link in order:

1. **Resolve Network Endpoints (`resolveNetworkOptions`):** Locates `simulation_config.xml` via `vde::resolveConfigPath()`, verifies/repairs the sibling `default.xml` (`ensureDefaultConfigNextTo`), reads `<network>` ports, and applies optional CLI overrides:
   - `--host <ip>`
   - `--config-port <port>`
   - `--state-port <port>`
   - `--config <path/to/xml>`
2. **Create OpenGL 4.5 Core Window (GLFW + GLAD):** Requests an OpenGL `4.5 Core` maximized window scaled by monitor DPI (`ImGui_ImplGlfw_GetContentScaleForMonitor`), disables VSync (`glfwSwapInterval(0)`) so frame pacing is controlled explicitly at `120 Hz`, and loads OpenGL function pointers with `gladLoadGL`.
3. **Initialize ImGui, ImPlot & Theme:** Enables keyboard navigation and docking (`ImGuiConfigFlags_DockingEnable`), enables OS multi-viewports on Windows/macOS (`#ifndef __linux__`), loads `Roboto-Medium.ttf` and `Cousine-Regular.ttf` via `setupTheme(dpiScale)`, and initializes GLFW/OpenGL3 backends (`#version 450 core`). On Windows, calls `timeBeginPeriod(1)` for `1 ms` scheduler resolution.
4. **Connect UDP Client & Build UI Controller:** Constructs `vde::AppState`, calls `app.connectClient(cli.host, cli.configPort, cli.statePort)` (which immediately sends an initial `RunConfigPacket` on `:5001`), and constructs `vde::ui::MainUi ui(app)`.

### Per-Frame Call Flow (`8.333 ms` Cycle)

```text
while (!glfwWindowShouldClose(window))
 ├── 1. glfwPollEvents()                 (if iconified -> sleep 10 ms & skip frame)
 ├── 2. ImGui_ImplOpenGL3/Glfw_NewFrame() -> ImGui::NewFrame()
 ├── 3. app.update(io.DeltaTime)         (flush Command queue -> drain UDP :5002 -> advance ReplayPlayer)
 ├── 4. ui.frame()                       (menu bar -> DockLayout -> VdeWindow -> SpacecraftWindow -> Analysis -> modals)
 │       └─ SceneView::draw()            (render IScene into 4x MSAA FBO -> resolve -> ImGui::Image + 2D labels)
 ├── 5. ImGui::Render()                  (composite ImGui draw lists onto default framebuffer)
 ├── 6. UpdatePlatformWindows()          (render detached OS pop-out viewports on Windows/macOS)
 ├── 7. glfwSwapBuffers(window)          (present + sync OS title bar to active workspace)
 └── 8. Hybrid 120 Hz Frame Limiter      (sleep_until(nextFrame - 1 ms) if > 2 ms left, then yield-spin)
```

---

## 2. Core Source Modules

| Header / Source (`ui-space-docking-system-refactored/`) | Classes & Primary Responsibility |
|---|---|
| `src/main.cpp` | CLI & XML endpoint resolution, GLFW/OpenGL 4.5/ImGui/ImPlot lifecycle, Win32 pop-out HWND parenting, and hybrid `120 Hz` frame pacing. |
| `include/Client.hpp`, `src/Client.cpp` | Single-Source-of-Truth type aliases (`Protocol.hpp`), SI-to-display unit constants, non-blocking UDP `VisualizationClient`, `ParameterRegistry`, `ReplayPlayer`, `Recorder`, deferred `Command` variants, and central `AppState`. |
| `include/Renderer.hpp`, `src/Renderer.cpp` | GLSL 450 `Shader`, Direct State Access (DSA) 4x MSAA `Framebuffer`, Wavefront `.obj`/`.mtl` `Mesh` loader, spherical Z-up `OrbitCamera`, immediate-mode `Painter`, `VdeScene`, and `SpacecraftScene`. |
| `include/UiCore.hpp`, `src/UiCore.cpp` | DPI-scaled light theme & fonts (`setupTheme`), read-only telemetry widgets, detached pop-out helpers, programmatic 2-level `DockLayout`, `drawToolbar`, interactive `SceneView`, and ring-buffered ImPlot `GraphWidget` / `GraphGrid`. |
| `include/UiWindows.hpp`, `src/UiWindows.cpp` | Pimpl `MainUi` controller, top menu bar with live FPS/UDP telemetry, VDE & Spacecraft telemetry panels, `ConfigXmlDialog` (`EDIT XML`), `StoreRunDialog` (`STORE RUN`), `ReplayDialog` & `drawReplayBar`, `VdeWindow`, `SpacecraftWindow`, and 12-plot `AnalysisWindow`. |

---

## 3. Application State, Command Queue & UDP Networking (`Client.hpp` / `Client.cpp`)

### 3.1 Single Source of Truth Types & Unit Scaling
`Client.hpp` includes `space_docking/network/Protocol.hpp` and `space_docking/utils/MathUtils.hpp` directly and aliases canonical engine types (`Vec3`, `Rpy`, `Mat3`, `ForceTorque`, `Quaternion`, `RelativeState`, `VdeState`, `SpacecraftState`, `FrameMapping`) into `namespace vde`. All internal `SimSnapshot` fields remain in **SI units** (`m`, `m/s`, `rad`, `rad/s`, `N`, `N·m`), and are scaled to operator display units (`mm`, `km`, `km/h`, `deg`, `deg/s`) only at render/plot time via `vde::units::scaled()`.

### 3.2 Non-Blocking UDP Client (`VisualizationClient`)
- **Cross-platform BSD sockets:** Uses native POSIX `<sys/socket.h>` (`O_NONBLOCK`) on Linux and Winsock2 (`FIONBIO`) on Windows behind a thin internal adapter.
- **Large receive buffer:** Enlarges `SO_RCVBUF` to `256 KB` on both sockets so bursts of `125 Hz` `StatePacket` datagrams do not drop between UI frames.
- **Drain-to-newest loop (`getLatestState`):** Loops `recvfrom()` until the OS queue is empty, validating `sizeof(StatePacket)`, `kProtocolMagic` (`"VDE1"`), and `kProtocolVersion` (`1`). Older sequence numbers are discarded unless a simulation reset is detected:

```cpp
// Client.cpp — VisualizationClient::getLatestState()
const bool isReset = (pkt.sequence < m_lastSequence && (pkt.sequence == 0 || pkt.timeS < m_latest.timeS));
if (!m_hasState || pkt.sequence >= m_lastSequence || isReset) {
    newest         = pkt;
    m_lastSequence = pkt.sequence;
    gotNew         = true;
}
```

### 3.3 Deferred `std::variant` Command Queue (`AppState`)
Widgets never mutate `AppState` or send UDP packets directly during `ui.frame()`. Instead, button clicks enqueue typed value commands via `app.submit(Command)` into `m_pending`:

| Command Struct | Triggered By | Action in `AppState::apply()` |
|---|---|---|
| `StartRunCmd` | Menu `Initialize Run`, `Flipped Frame Mapping`, `EDIT XML` save | Updates `m_runConfig` and transmits `RunConfigPacket` (`SimCommand::None`). |
| `SimControlCmd` | `START SIM`, `RESET (T=0)`, `RELOAD XML` | Transmits `RunConfigPacket` with `SimCommand::Start`, `Reset`, or `ReloadXml` (the latter two also call `m_client.resetSequence()`). |
| `StartReplayCmd` | `ReplayDialog` `START REPLAY` | Opens CSV in `ReplayPlayer`, stores `m_replayTarget`, seeks to `0.0 s`, and starts playback. |
| `StopReplayCmd` | `EXIT REPLAY` | Pauses and clears `ReplayPlayer`, returning workspaces to `m_live`. |
| `ReplayPlayCmd` / `ReplayPauseCmd` / `ReplaySeekCmd` / `ReplaySetSpeedCmd` | `drawReplayBar` controls | Updates `ReplayPlayer` transport state (`0.5x`, `1x`, `2x`, or scrubber timestamp). |
| `ToggleRecordingCmd` | Recording hook | Starts/stops per-view `Recorder` state (`m_vdeRecorder` / `m_scRecorder`). |

At the start of the next frame, `AppState::update(frameDtS)` swaps `m_pending` into a local vector, dispatches every command via `std::visit(Overloaded{...}, command)`, drains UDP into `m_live`, and advances `m_replayPlayer` into `m_replay` when active.

### 3.4 Snapshot Routing & `ParameterRegistry`
- **Per-workspace snapshot routing:** `vdeSnapshot()`, `spacecraftSnapshot()`, and `analysisSnapshot()` select `m_replay` or `m_live` based on `m_replayActive` and `m_replayTarget` (`VdeView`, `SpacecraftView`, `Both`). *(See [replay-system.md](./replay-system.md) for CSV parsing and interpolation math.)*
- **Plottable channel catalog (`ParameterRegistry`):** Registers every plottable scalar channel (VDE kinematics & platform wrenches, Chaser/Target mass, CG, linear/angular rates, ECI position/velocity/orientation, and NGC forces/torques) as `name -> (unit, getter lambda)` pairs so any graph dropdown can query any channel uniformly via `registry.value(name, snapshot)`.

---

## 4. OpenGL 4.5 3D Rendering Pipeline (`Renderer.hpp` / `Renderer.cpp`)

Each `SceneView` owns its own `IScene` (`VdeScene` or `SpacecraftScene`), `Painter`, `OrbitCamera`, and off-screen 4x MSAA `Framebuffer`.

### 4.1 4x MSAA Off-Screen `Framebuffer` (Direct State Access)
To embed anti-aliased 3D scenes cleanly inside Dear ImGui panes (and detached pop-out windows), `Framebuffer::resize()` allocates two OpenGL 4.5 DSA framebuffers whenever the ImGui pane size changes:
1. **`m_msaaFbo` (render target):** `4x` multisampled `GL_RGBA8` color renderbuffer + `4x` multisampled `GL_DEPTH24_STENCIL8` depth/stencil renderbuffer.
2. **`m_resolveFbo` + `m_texture` (display texture):** Single-sample `GL_RGBA8` `GL_TEXTURE_2D` (`GL_LINEAR`, `GL_CLAMP_TO_EDGE`).

After `m_scene->render()` finishes, `m_fbo.resolve()` runs `glBlitNamedFramebuffer()` from `m_msaaFbo` to `m_resolveFbo` and unbinds back to the default framebuffer (`0`). `SceneView::draw()` then displays `m_fbo.texture()` via `ImGui::Image()` with flipped vertical UVs (`ImVec2(0, 1)` to `ImVec2(1, 0)`) to account for OpenGL's bottom-left origin.

### 4.2 GLSL 450 Lighting Shader & Wavefront `.obj` Loader
- **Vertex format (`Mesh::upload`):** Interleaved 9-float stride (`36 B` per vertex) configured via DSA (`glVertexArrayAttribFormat`):
  - `location = 0`: `vec3 a_position`
  - `location = 1`: `vec3 a_normal`
  - `location = 2`: `vec3 a_color` (baked from `.mtl` `Kd` diffuse color per face)
- **Two-light fragment shader (`kFragment`):** Normalizes `v_normal`, flips normals facing away from `u_cameraPos` (two-sided lighting), and combines ambient (`0.38`), key light (`0.55` along `(0.4, -0.6, 0.8)`), and fill light (`0.22` along `(-0.6, 0.5, 0.3)`), tinted by `u_color`.
- **Asset loader (`Mesh::loadObj`):** Parses `mtllib`, `usemtl`, `v`, `vn`, and `f` directives (supporting negative indices and fan-triangulating N-gons, falling back to flat cross-product face normals when `vn` is absent). `Painter` loads all 10 `ModelId` assets once at construction via `resolveModelPath()` (`<exe>/models/`, `assets/models/`, repo fallback, or `VDE_MODEL_DIR`):
  - `chaser.obj`, `target.obj`, `earth.obj`
  - `vde_base.obj`, `vde_gantry.obj`, `vde_platform.obj`
  - `leg_sleeve.obj`, `leg_piston.obj`, `leg_joint.obj`, `axis_triad.obj`

### 4.3 Spherical Z-Up `OrbitCamera`
The camera orbits around `target` using Z-up spherical coordinates:

```math
\vec{p}_{\mathrm{cam}} = \vec{p}_{\mathrm{target}} + d \begin{bmatrix} \cos(\phi)\cos(\theta) \\ \cos(\phi)\sin(\theta) \\ \sin(\phi) \end{bmatrix}
```

- **LMB drag (`rotate`):** `0.3 deg/px` yaw and pitch, with pitch clamped to `[-89 deg, +89 deg]` to prevent gimbal flip at the poles.
- **RMB / MMB drag (`pan`):** Moves `target` along the camera's view-matrix `right` and `up` axes scaled by `2 * d * tan(fov/2) / viewportHeight`.
- **Mouse wheel (`zoom`):** Multiplies `distance` by `0.88^wheelSteps`, clamped to `[0.5 m, 400.0 m]`.

### 4.4 Scene Render Passes (`VdeScene` & `SpacecraftScene`)
Every 3D frame executes three passes:

1. **Pass 1 — Solid 3D Geometry:**
   - **`VdeScene::render()`:** Places static `VdeBase` (`B_sp` at `z = 0.12`) and `VdeGantry` (`O_sp` at `z = 2.89`), transforms `VdePlatform` (`P_sp`) to `bSp + (x, y, z + 1.00)` with intrinsic Z-Y-X (`yaw -> pitch -> roll`) rotation from `snap.vde`, and renders 6 telescoping Stewart platform legs connecting base anchors (radius `0.85`, paired at `120°·pair ± 14°`) to platform anchors (radius `0.52`, paired at `120°·pair ± 46°`, `z = -0.06`). Each leg is split at `55%` length into `LegSleeve` (`r = 0.050`) and `LegPiston` (`r = 0.032`) aligned via `Painter::alongSegment()`, capped with `LegJoint` spheres.
   - **`SpacecraftScene::render()`:** Draws `Earth` at `(0, 0, -75.0)`, positions `Target` (`bT`) at `+(targetSize.x/2 + 0.45)` and `Chaser` (`bC`) at `-(chaserSize.x/2 + 0.45 + gap)` with lateral offsets `(offsetY, offsetZ)` from `snap.relative.pose.position` (`gap = |relX|`, defaulting to `1.2` at idle `T = 0`), and rotates both meshes using `eciOrientationRad`.
2. **Pass 2 — Depth-Cleared Triad Overlay (`Painter::overlayPass()`):** Calls `glClear(GL_DEPTH_BUFFER_BIT)` and draws RGB coordinate-frame triads (`B_sp, P_sp, O_sp` in VDE View; `B_C, D_C, D_T, B_T` in Spacecraft View) so axes are never occluded by solid spacecraft or platform geometry.
3. **Pass 3 — Projected 2D HUD Labels (`SceneView::drawLabels()`):** Projects each queued `Label::world` anchor through `proj * view` into normalized device coordinates and draws directly onto the ImGui `ImDrawList` (clipped to the viewport rectangle): compact pill tags for `LabelKind::Frame`, and a dot + `70 px` DPI-scaled horizontal leader line + text for `LabelKind::Object`.

---

## 5. Layout, Widgets & Scrolling Plots (`UiCore.hpp` / `UiCore.cpp`)

### 5.1 Theme & DPI Scaling (`setupTheme`)
Loads `Roboto-Medium.ttf` (`15 px`) for UI text and `Cousine-Regular.ttf` (`14 px`) for clocks/XML tags from `<exe>/fonts/` (fallback `VDE_FONT_DIR`), configures a high-contrast light engineering palette (neutral `#F0F0F0` background, `#3B8EE8` primary blue accents, `#F28C28` replay/paused orange, `#2EA043` running green), scales all layout metrics via `s.ScaleAllSizes(dpiScale)`, and configures `ImPlot::StyleColorsLight`.

### 5.2 Two-Level Programmatic `DockLayout`
`DockLayout::beginFrame()` constructs (or resets via `View -> Reset layout`) a nested ImGui `DockBuilder` tree:

```text
VdeMainDock_v2 (Full Main Viewport — Outer Tabs)
 ├── Tab 1: "VDE Docking Simulator – VDE" (VdeInnerDock_v2)
 │    ├── Left   (<= 40% / 400 px * dpi): "Control Panel – VDE values"
 │    └── Right
 │         ├── Top    (<= 55% / 640 px * dpi): "VDE View"
 │         └── Bottom (remainder):             "Graphs###VdeGraphs" (6 plots, 3x2)
 └── Tab 2: "VDE Docking Simulator – Spacecraft" (ScInnerDock_v2)
      ├── Left   (<= 40% / 400 px * dpi): "Control Panel – Spacecraft values"
      └── Right
           ├── Top    (<= 55% / 640 px * dpi): "Spacecraft View"
           └── Bottom (remainder):             "Graphs###SpacecraftGraphs" (6 plots, 3x2)
```

- When one workspace tab is hidden, `DockLayout::submitInner()` passes `ImGuiDockNodeFlags_KeepAliveOnly` so its inner dock tree stays intact without losing layout proportions.
- **Pop-out OS windows (`poppedOutWindow` / `poppedOutPlaceholder`):** Any control panel, 3D viewport, or individual graph can detach into a standalone non-docking window (`ImGuiViewportFlags_NoAutoMerge` on Windows/macOS, parented to the main Win32 `HWND` via `keepPopOutsAboveMainWindow()`), while the original dock slot displays `"Shown in a separate window"` with a `"Dock back"` button.

### 5.3 Interactive `SceneView` Widget
In `SceneView::draw()`, the widget:
1. Resizes `m_fbo` to `availSize * FramebufferScale`, renders the 3D scene, and resolves MSAA.
2. Draws `m_fbo.texture()` with `ImGui::Image()`, then overlays an `ImGui::InvisibleButton("##sceneInput", size)` accepting LMB/RMB/MMB so `handleInput()` captures mouse drag/wheel without stealing clicks from HUD buttons.
3. Renders projected 2D labels, top-right `"Reset view"` and `"Pop out"`/`"Dock back"` buttons, an optional docked `bottomBar` (used to host `drawReplayBar()` during replay), and the bottom-left mouse/XYZ axis legend (`drawHint`).

### 5.4 Ring-Buffered Live Charts (`GraphWidget` & `GraphGrid`)
- **Storage:** Each `GraphWidget` holds parallel `m_times` and `m_values` buffers pre-reserved to `kCapacity = 8192` samples (over `68 s` at `120 Hz`), indexed circularly with `m_offset` passed directly to `ImPlotSpec::Offset`.
- **Sampling (`sample`):** Appends a sample whenever `snapshot.timeS > m_now`. If time rewinds (`t < m_now`, e.g., on `RESET (T=0)` or replay scrub backward), the ring buffer clears automatically so plots never draw backward connector lines.
- **Display (`drawPlot`):** Locks the X axis to a sliding `30.0 s` window `[max(0, now - 30), max(30, now)]` with `ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_RangeFit` on Y. The header provides a case-insensitive searchable combo box (`containsNoCase`) over `ParameterRegistry::parameters()` and a per-chart `"Pop out"` window (`75% × 70%` viewport size).
- **Grid layout (`GraphGrid`):** Evenly divides the pane into `m_columns` columns (`3×2` in `VdeWindow` and `SpacecraftWindow`, `4×3` in `AnalysisWindow`).

---

## 6. Workspaces, Toolbar & Modal Dialogs (`UiWindows.hpp` / `UiWindows.cpp`)

`MainUi` uses the **Pimpl idiom** (`struct MainUi::Impl`) so `UiWindows.hpp` stays minimal while `UiWindows.cpp` encapsulates every window and modal dialog:

### 6.1 Main Menu Bar (`MainUi::Impl::drawMenuBar`)
- **`Simulation` menu:** Opens `Edit XML Configuration...`, sends `Initialize Run (Send RunConfig)`, or toggles `Flipped Frame Mapping` (`FrameMapping::Default` vs. `Flipped`).
- **`View` menu:** `Reset layout` (calls `layout.requestReset()`).
- **Right-aligned live diagnostics:** Prints `FPS`, frame time (`ms`), target UDP host & ports (`:5001 / :5002`), latest `seq #`, and total received `pkts`.

### 6.2 Workspace Toolbar (`drawToolbar`)
- **Live mode buttons:** `START SIM` (shown while paused), `RESET (T=0)`, `RELOAD XML`, `STORE RUN`, `EDIT XML`, `REPLAY`, and `OPEN ANALYSIS`.
- **Replay mode:** Hides live engine control buttons and shows an orange `REPLAY MODE` status badge.
- **Right-aligned telemetry clock & status badge:** Monospace `T+ MM:SS.mmm · 120 Hz` alongside color-coded state (`Status: WAITING FOR ENGINE`, orange `Status: READY (PAUSED)`, green `Status: LIVE (RUNNING)`, or orange `REPLAY MODE`).

### 6.3 Workspaces & Telemetry Panels
- **`VdeWindow`:** Hosts `drawVdeValuesPanel` (`B_sp -> P_sp` position in `mm`, linear rate in `mm/s`, orientation in `deg`, orientation rate in `deg/s`, moving/overhead platform forces & torques, and workspace limits), `VdeScene`, and 6 live graphs.
- **`SpacecraftWindow`:** Hosts `drawSpacecraftValuesPanel` with a **Chaser / Target** toggle and three tabs:
  - **`Properties`:** Frame (`D_C` / `D_T`), mass (`kg`), CG (`m`), `3×3` inertia matrix (`kg·m²`), linear rate (`m/s`), orientation rate (`deg/s`).
  - **`Orbit`:** ECI position (`km`), velocity (`km/h`), orientation (`deg`), orientation rate (`deg/s`).
  - **`NGC`:** Mode string, failure case, Chaser/Target commanded forces (`N`) & torques (`N·m`), and disturbances flag.
- **`AnalysisWindow`:** Standalone floating window (`ImGuiViewportFlags_NoAutoMerge`) displaying a `4×3` grid of **12** simultaneous `GraphWidget` instances fed by `app.analysisSnapshot()` (sampled continuously every frame even when closed so history is immediately populated on open).

### 6.4 Modal Dialogs
1. **`ConfigXmlDialog` (`EDIT XML`):**
   - Loads `simulation_config.xml` into grouped tag input boxes (`<chaser>`, `<target>`, `<platform>`, `<network>`, `<logging>`).
   - **`SAVE XML & RESTART`:** Performs surgical in-place tag replacements (`updateXmlBlock` / `updateXmlSubBlock`) to preserve XML comments/formatting, writes `simulation_config.xml` to disk, updates `AppState::m_runConfig`, and dispatches `StartRunCmd` + `ReloadXml` over UDP.
   - **`RELOAD FROM DISK`:** Re-reads `simulation_config.xml` into the form and sends `ReloadXml` to `physics_engine`.
   - **`REVERT TO DEFAULT`:** Calls `ensureDefaultConfigNextTo()` (restoring `default.xml` if tampered with) and resets all dialog boxes to compiled-in factory defaults (`kDefaultConfigXml`).
2. **`StoreRunDialog` (`STORE RUN`):**
   - Sanitizes the operator's filename, appends `.csv` if missing, verifies `space_vde/logs/simulation_trajectory.csv` exists and contains at least one data row beyond the header, and copies it to `space_vde/logs/<name>.csv`.
3. **`ReplayDialog` & `drawReplayBar` (`REPLAY`):**
   - Selects target views (`VDE View`, `Spacecraft View`, or `Both`), scans `space_vde/logs/*.csv` alphabetically, and provides a native Win32 file picker (`GetOpenFileNameA`) on Windows or path text input on Linux.
   - While replay is active, `drawReplayBar()` docks into the bottom of each active `SceneView` with `Play`/`Pause`, timeline slider, `MM:SS.mmm / MM:SS.mmm` clock, speed combo (`0.5x`, `1x`, `2x`), filename, and `EXIT REPLAY`.
