# Specification: `rac-rs` — 3D Robotic Arm Simulator & MELFA-BASIC Emulator

## 1. Objective

`rac-rs` (**R**obotic **A**rm & **C**ontroller in **R**u**s**t) is a native desktop 3D serial-manipulator simulator, CAD link calibration studio, pure-Rust TRAC-IK inverse kinematics engine, and Mitsubishi MELFA-BASIC script emulator built on Bevy `0.19.1` and `bevy_egui` / `egui_dock`.

It adapts the existing multi-camera docking shell in this repository into an interactive robotics workbench where engineers and students can:
1. Define or edit arbitrary $N$-DOF serial manipulators row-by-row using **Standard** or **Modified (Craig)** Denavit-Hartenberg (DH) parameter tables.
2. Upload real `.stl` or `.glb`/`.gltf` CAD link meshes (including open-source industrial robot meshes downloaded from ROS-Industrial / manufacturer repositories) and align each link's CAD origin to its DH frame via live local `(X, Y, Z, Roll, Pitch, Yaw, Scale)` offsets.
3. Jog joints or drag an interactive 6-DOF 3D gizmo target solved in real time by a **100% pure-Rust concurrent TRAC-IK** engine (`KDL-RR` pseudoinverse + active-set box-constrained non-linear optimizer).
4. Write, step through, and execute **MELFA-BASIC** robot programs (`MOV`, `MVS`, `SPD`, `OVRD`, `DLY`, `HOPEN`/`HCLOSE`, `*LABEL`/`GOTO`, `FOR`/`NEXT`) deterministically inside Bevy's `FixedUpdate` loop, while inspecting real-time motion telemetry and saving full robot packages & workspace layouts to standard desktop storage.

### Scope Constraint (Current Phase)
- **Native Desktop Only:** Exclusively target native desktop (`cargo check`, `cargo test`, `cargo run`, `cargo build --release`). Omit all WebAssembly (`Trunk.toml`, `index.html`, `wasm32-unknown-unknown` configs, and WASM thread fallbacks) until after the native simulator is complete.
- **100% Pure-Rust Dependencies:** Never introduce C/C++ FFI crates (`nlopt-sys`, `orocos_kdl`, `bindgen`, or native BLAS/LAPACK) so future portability remains clean.

---

## 2. Tech Stack

| Layer | Crate / Version | Role |
| :--- | :--- | :--- |
| Language / Edition | Rust `1.98+` (`edition = "2024"`) | Core language |
| 3D Engine & ECS | `bevy = "0.19.1"`, `bevy_camera`, `bevy_window`, `bevy_reflect` | 3D PBR rendering, ECS, glTF loader (`bevy_gltf`), `EmbeddedAssetRegistry`, `MeshPickingPlugin` |
| UI & Docking | `bevy_egui = "0.40.1"`, `egui = "0.34.3"`, `egui_dock = { version = "0.19.0", features = ["serde"] }`, `egui_plot = "0.35.0"` | Native IDE-style dockable panels, tables, code editor, and real-time motion telemetry plots |
| 3D Transform Gizmo | `transform-gizmo-bevy = "0.11.0"` | Interactive 6-DOF translate + rotate gizmo for the end-effector IK target |
| ECS Debug UI | `bevy-inspector-egui = "0.37.0"` | Optional scene hierarchy & component inspector tabs |
| Frame Pacing | `bevy_framepace = "0.22.0"` | Smooth VSync frame pacing without starving `FixedUpdate` |
| Linear Algebra | `nalgebra = { version = "0.33", features = ["serde-serialize"] }` | `f64` $SE(3)$ isometries, DH matrices, $6 \times N$ Geometric Jacobians, SVD pseudoinverse, active-set box optimizer |
| CAD Loading | `stl_io = "0.8"`, `rfd = "0.17"` | In-memory binary/ASCII `.stl` parsing and non-blocking native file dialogs (`AsyncFileDialog`) |
| Persistence & Config | `serde = { version = "1.0", features = ["derive"] }`, `ron = "0.12"`, `toml = "0.8"`, `directories = "6.0"` | Idiomatic Rust `robot.toml` manifests, `app_state.ron` UI/session persistence, OS-standard app directories |
| Utilities & Telemetry | `rand = "0.10.2"`, `web-time = "1.1"`, `sysinfo = "0.39.6"`, `thiserror = "2.0.20"`, `anyhow = "1.0.104"`, `tracing = "0.1.44"` | Random restarts, monotonic solver timers, CPU/RAM status metrics, structured errors |

---

## 3. Commands

```bash
# Type-check native workspace
cargo check

# Run full unit & integration test suite
cargo test

# Run specific module tests (e.g., kinematics, ik, melfa)
cargo test kinematics::
cargo test ik::
cargo test melfa::

# Lint strictly with Clippy
cargo clippy --all-targets -- -D warnings

# Launch interactive desktop simulator (dev)
cargo run

# Build optimized native desktop binary
cargo build --release
```

---

## 4. Project Structure & Desktop App Storage

### Repository Layout
```text
rac-rs/
├── Cargo.toml                   # Package name: "rac-rs", pure-Rust dependencies
├── SPEC.md                      # Canonical system & UI specification (this file)
├── tasks/
│   ├── plan.md                  # Technical implementation plan, dependency graph & checkpoints
│   └── todo.md                  # Ordered checklist of S/M-sized tasks with verification gates
├── assets/
│   └── robots/                  # Bundled & downloaded real industrial robot packages
│       ├── rv6s/                # Mitsubishi MELFA RV-series 6-DOF (robot.toml + meshes/*.stl + programs/*.mb)
│       ├── ur5/                 # Universal Robots UR5 6-DOF (robot.toml + meshes/*.glb|*.stl + programs/*.mb)
│       ├── puma560/             # Unimation PUMA 560 6-DOF
│       ├── scara/               # 4-DOF RRPR SCARA manipulator
│       └── stanford/            # 6-DOF RRPRRR Stanford arm
├── src/
│   ├── main.rs                  # App bootstrap, FixedUpdate (120 Hz), plugins, continuous/reactive loop control
│   ├── storage/
│   │   ├── mod.rs               # StoragePlugin, OS ProjectDirs resolution, recent-projects & autosave state
│   │   ├── package.rs           # RobotPackage (.rac folder: robot.toml + meshes/ + programs/*.mb) load/save
│   │   └── app_state.rs         # Persistent UI DockState, viewport preferences, last open robot/script (app_state.ron)
│   ├── kinematics/
│   │   ├── mod.rs               # KinematicsPlugin, ActiveRobot resource, dynamic entity chain rebuild & FK sync
│   │   ├── dh.rs                # DhConvention (Standard/Modified), JointType, DhRow, forward kinematics
│   │   ├── jacobian.rs          # Base-frame 6xN Geometric Jacobian (convention-aware z-axis indexing)
│   │   └── presets.rs           # Built-in robot definitions & bundled package discovery
│   ├── ik/
│   │   ├── mod.rs               # IkPlugin, IkTargetState, gizmo/UI solve triggers, telemetry
│   │   ├── error.rs             # 6D SE(3) pose residual, quaternion log-map, TwistBounds deadzone
│   │   ├── kdl_rr.rs            # Solver A: Singularity-damped SVD/DLS pseudoinverse + 2pi wrap + random restarts
│   │   ├── nl_opt.rs            # Solver B: Active-set box-constrained Gauss-Newton/L-BFGS-B + Armijo + restarts
│   │   ├── metrics.rs           # Distance norm, Tsai joint-limit penalty, Singular-value Manip1/Manip2/Manip3
│   │   └── trac_ik.rs           # std::thread::scope dual-solver race, AtomicBool abort, candidate ranking
│   ├── cad_loader/
│   │   ├── mod.rs               # CadLoaderPlugin, IoTaskPool AsyncFileDialog tasks, CadMeshCalibration component
│   │   ├── stl.rs               # stl_io byte slice -> Bevy Mesh (TriangleList + normals)
│   │   └── glb.rs               # Raw bytes -> EmbeddedAssetRegistry ("embedded://") -> Gltf Scene(0)
│   ├── melfa/
│   │   ├── mod.rs               # MelfaPlugin, PoseRegisters (P1..Pn), GripperState, telemetry ring buffer
│   │   ├── ast.rs               # Line-mapped instructions (MOV, MVS, SPD, OVRD, DLY, HOPEN/HCLOSE, GOTO, FOR/NEXT)
│   │   ├── parser.rs            # Lexer & parser with 1-based line diagnostics
│   │   ├── trajectory.rs        # Trapezoidal velocity profile s(tau) with live OVRD time-scaling
│   │   └── runner.rs            # FixedUpdate (120 Hz) deterministic executor & fault handler
│   ├── scene/
│   │   ├── mod.rs               # ScenePlugin, Z-up RobotBase spawner, meter grid, picking rules
│   │   ├── camera.rs            # PanOrbitCamera & egui_dock viewport clipping (adapted from existing repo)
│   │   └── visuals.rs           # Procedural joint cylinders/links, RGB frame axes, gripper jaws, IkTargetMarker, trail
│   └── ui/
│       ├── mod.rs               # UiPlugin
│       ├── dock.rs              # DockArea host & TabViewer
│       ├── menubar.rs           # File / Presets / Panels / View / Help menus
│       ├── ribbon.rs            # Compact robotics & MELFA transport toolbar
│       ├── statusbar.rs         # CPU/RAM/FPS + active robot + IK latency + MELFA runner state
│       └── tabs/
│           ├── mod.rs           # Tab enum (serde-enabled for DockState persistence) & default layout
│           ├── viewport.rs      # 3D Perspective View + Robotics Z-up orientation triad
│           ├── dh_panel.rs      # Editable row-by-row DH table (+ Add / Reorder / Delete joints, Standard/Modified)
│           ├── cad_panel.rs     # Per-link .stl/.glb upload & live (X, Y, Z, R, P, Y, Scale) calibration
│           ├── jog_ik_panel.rs  # Joint Jog sliders, Tool Center Point readout, Interactive IK controls
│           ├── pose_panel.rs    # MELFA Pose Registers (P1..Pn) editor & "Teach Current Pose"
│           ├── melfa_editor.rs  # Code editor with line numbers, active/fault line highlight, execution console
│           ├── plot.rs          # Motion Telemetry Plot (Joint Angles, Velocities, Tool Center Point Speed vs time)
│           ├── hierarchy.rs     # ECS Hierarchy (reused)
│           └── inspector.rs     # ECS Component Inspector (reused)
├── legacy/                      # Archived Python visualizer (read-only historical archive; not used at runtime)
└── trac_ik/                     # Reference C++ TRAC-IK source (read-only porting reference; not compiled)
```

### Desktop Application State & Robot Package Storage (`src/storage/`)
Instead of flat legacy JSON files, `rac-rs` follows standard native desktop conventions via `directories::ProjectDirs::from("io", "rac", "rac-rs")`:
1. **OS Config & State Directory** (e.g., `~/Library/Application Support/io.rac.rac-rs/` on macOS, `~/.config/rac-rs/` on Linux, `%APPDATA%\rac\rac-rs\` on Windows):
   - `app_state.ron`: Persists window/dock layout (`DockState<Tab>`), viewport overlay toggles (`show_grid`, `show_axes`, `show_skeleton`, `show_cad`, `show_trail`), solver settings, recent robot package paths, and the unsaved scratchpad MELFA script so reopening the app restores the user's exact workspace.
   - `library/<robot_slug>/`: User-saved custom robots available directly from the Robot Picker.
2. **Self-Contained Robot Package Format (Directory with `robot.toml`):**
   - Saving or exporting a robot writes a clean, self-contained package folder:
     ```text
     my_robot/
     ├── robot.toml           # Human-readable metadata, DhConvention, TCP offset, DhRow list + CAD calibration offsets
     ├── meshes/              # Copied .stl / .glb link files referenced relatively by robot.toml (never broken paths!)
     │   ├── base.stl
     │   ├── link_1.stl
     │   └── ...
     └── programs/            # Associated MELFA-BASIC (.mb) scripts & saved PoseRegisters (poses.toml)
         └── main.mb
     ```
   - Users can open/save robot packages anywhere on disk via `rfd::AsyncFileDialog` (`pick_folder` / `pick_file` on `robot.toml`) or save directly into their local `rac-rs` Robot Library.

---

## 5. System Architecture

### 5.1 Reuse vs. Replace Summary
- **Reused & Adapted:** [src/main.rs](file:///Users/anis/robot/src/main.rs) plugin bootstrap (fixing `WinitSettings` so active `FixedUpdate` motion runs continuously without requiring mouse movement), [src/scene/camera.rs](file:///Users/anis/robot/src/scene/camera.rs) (`PanOrbitCamera` + `egui_dock` viewport clipping), [src/ui/dock.rs](file:///Users/anis/robot/src/ui/dock.rs), [src/ui/menubar.rs](file:///Users/anis/robot/src/ui/menubar.rs), [src/ui/statusbar.rs](file:///Users/anis/robot/src/ui/statusbar.rs) (`sysinfo` metrics), [src/ui/tabs/hierarchy.rs](file:///Users/anis/robot/src/ui/tabs/hierarchy.rs), and [src/ui/tabs/inspector.rs](file:///Users/anis/robot/src/ui/tabs/inspector.rs).
- **Removed:** `src/engine/` (`fdtd/mod.rs`, `probes.rs`), FDTD dielectric/cavity placeholder meshes in [src/scene/mod.rs](file:///Users/anis/robot/src/scene/mod.rs), and Lumerical photonics menus in [src/ui/ribbon.rs](file:///Users/anis/robot/src/ui/ribbon.rs).

### 5.2 Coordinate Frame Isolation (Z-Up Robotics vs. Y-Up Bevy)
- **Strict Z-Up Domain Core:** All `nalgebra` kinematics (`Isometry3<f64>`), DH parameters, Jacobians, IK targets, MELFA poses `(X, Y, Z, A, B, C)`, and UI readouts use **right-handed Z-up** coordinates.
- **Single Root Rotation:** `RobotBase` carries `Transform::from_rotation(Quat::from_rotation_x(-FRAC_PI_2))` ($R_x(-90^\circ)$), mapping Robotics $+\hat{x} \to +\text{Bevy } X$, $+\hat{y} \to -\text{Bevy } Z$, and $+\hat{z} \to +\text{Bevy } Y$ (vertical).
- **Zero Per-Link Axis Swapping:** Every child `RobotLink(i)` is spawned under `RobotLink(i-1)` (with `RobotLink(0)` under `RobotBase` and `BaseCadContainer` under `RobotBase`). Each link's local `Transform` receives the direct conversion of $T_i^{i-1}(q_i) \in SE(3)$.
- **Top-Level `IkTargetMarker`:** Because `transform-gizmo-bevy` transforms root entities in Bevy world space, `IkTargetMarker` is spawned at world root and bridged via $W_{\text{bevy}} = R_x(-90^\circ)\,F_{\text{zup}}$ and $F_{\text{zup}} = R_x(+90^\circ)\,W_{\text{bevy}}$ with `GizmoOrientation::Local` and `GizmoMode::all_translate() | GizmoMode::all_rotate()`.

### 5.3 Forward Kinematics, DH Conventions & Geometric Jacobian
- **Standard DH (`DhConvention::Standard`):**
  $$T_i^{i-1} = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)$$
  Joint $i$ actuates along/about $\hat{z}_{i-1}$ at frame origin $p_{i-1}$.
- **Modified DH / Craig (`DhConvention::Modified`):**
  $$T_i^{i-1} = R_x(\alpha_{i-1})\,T_x(a_{i-1})\,R_z(\theta_i)\,T_z(d_i)$$
  Joint $i$ actuates along/about $\hat{z}_i$ at frame origin $p_i$. A configurable `tcp_offset: Isometry3<f64>` ($T_{\text{tcp}}^n$) attaches the Tool Center Point frame `TcpFrameEntity` to the final link.
- **Joint Actuation:** Revolute ($\theta_i = \theta_{i,0} + q_i$) and Prismatic ($d_i = d_{i,0} + q_i$), clamped to `[q_min, q_max]`.
- **$6 \times N$ Geometric Jacobian in Base Frame $F_0$:**
  - Revolute joint $i$: $J_{v,i} = \hat{z}_{\text{axis},i} \times (p_{\text{tcp}} - p_{\text{axis},i})$, $J_{\omega,i} = \hat{z}_{\text{axis},i}$
  - Prismatic joint $i$: $J_{v,i} = \hat{z}_{\text{axis},i}$, $J_{\omega,i} = \vec{0}$
  where $(\hat{z}_{\text{axis},i}, p_{\text{axis},i}) = (\hat{z}_{i-1}, p_{i-1})$ for Standard DH and $(\hat{z}_i, p_i)$ for Modified DH.

### 5.4 CAD Mesh Loading & Local Offset Calibration
Each link (`Base` + `Link 1..N`) owns two child entities: `JointFrameVisual` (procedural cylinder/capsule skeleton + RGB coordinate triad) and `CadMeshContainer`:
- **`.stl` Upload:** Loaded asynchronously via `rfd::AsyncFileDialog` (or from `RobotPackage` bytes), parsed in memory via `stl_io::read_stl(&mut Cursor::new(&bytes))` into a `PrimitiveTopology::TriangleList` Bevy `Mesh` with computed normals.
- **`.glb` / `.gltf` Upload:** Inserted as `Vec<u8>` into Bevy's `EmbeddedAssetRegistry` (`embedded://cad/link_{idx}_v{gen}.glb`) and spawned via `asset_server.load(GltfAssetLabel::Scene(0).from_asset(...))`.
- **Calibration Transform:** `CadMeshContainer` applies local `offset_xyz` (meters), `offset_rpy` (degrees, extrinsic XYZ), and `scale` (`1.0` for `m`, `0.001` for `mm`), independent of the parent DH joint transform.

### 5.5 Pure-Rust TRAC-IK Dual-Solver Engine (`src/ik/`)
Concurrent port of [trac_ik.cpp](file:///Users/anis/robot/trac_ik/trac_ik_lib/src/trac_ik.cpp), [kdl_tl.cpp](file:///Users/anis/robot/trac_ik/trac_ik_lib/src/kdl_tl.cpp), and [nlopt_ik.cpp](file:///Users/anis/robot/trac_ik/trac_ik_lib/src/nlopt_ik.cpp) using `std::thread::scope`, shared `AtomicBool` (`abort`), `web_time::Instant`, and `Mutex<Vec<CandidateSolution>>`:
1. **Solver A (`KdlRrSolver`):** Singularity-damped SVD / Damped Least Squares step $\Delta q = J^T(JJ^T + \lambda^2 I_6)^{-1}\vec{e}$, $2\pi$ revolute limit wrapping + hard `[q_min, q_max]` clamping, stall detection ($\|q_{\text{next}} - q\|_2 < 10^{-6}$ while $\|\vec{e}\|_\infty > \varepsilon$), and uniform random restarts in `[q_min, q_max]`.
2. **Solver B (`NonlinearBoxOptimizer`):** Minimizes $\Phi(q) = \frac{1}{2}(\|\vec{e}_p(q)\|^2 + w_\omega \|\vec{e}_\omega(q)\|^2)$ on artificial box bounds $[lb_{\text{art}}, ub_{\text{art}}]$ via Active-Set Subspace Gauss-Newton / L-BFGS-B (masking active bound columns $\mathcal{A}(q)$ so joints slide cleanly along limits) + Projected Armijo Backtracking Line Search + random restarts on local-minimum stall.
3. **Solve Modes:**
   - `Speed`: First valid candidate (`||e_rel||_inf <= eps`, default `1e-5`) signals `abort = true` and returns immediately.
   - `Distance`: Collects deduplicated candidates (`||q_a - q_b||_inf >= 1e-4`) until `timeout`, normalizes revolute angles near `q_seed`, and returns $\arg\min \|q - q_{\text{seed}}\|_2^2$.
   - `Manip1` (Yoshikawa $\prod \sigma_k$), `Manip2` ($\sigma_{\min}/\sigma_{\max}$), `Manip3` ($\sigma_{\min}$): Multiplies by Tsai's joint-limit boundary penalty and returns $\arg\max$ over the timeout budget.

### 5.6 MELFA-BASIC Parser & `FixedUpdate` (120 Hz) Motion Runner
- **Grammar:** Optional line numbers (`10 MOV P1`), `' / REM` comments, pose literals `P1 = (X, Y, Z, A, B, C)` (`mm` and `deg`, Z-up RPY $R = R_z(C)R_y(B)R_x(A)$), `P1 = P_CURR`, `MOV <Pose>`, `MVS <Pose>`, `SPD <mm_s>`, `OVRD <1..100>`, `DLY <secs>`, `HOPEN <id>` / `HCLOSE <id>`, `*LABEL`, `GOTO *LABEL`, `FOR <var> = <start> TO <end> [STEP <s >]` / `NEXT`, `END`.
- **`FixedUpdate` Execution (`dt = 1/120 s`):**
  - `MOV`: Solves TRAC-IK **once** at instruction start (`Distance` mode seeded with $q_{\text{start}}$) and interpolates joint-space linearly along a trapezoidal velocity profile $s(\tau) \in [0, 1]$ scaled live by `OVRD`.
  - `MVS`: Evaluates $\vec{p}(s) = (1-s)\vec{p}_0 + s\vec{p}_1$ and $Q(s) = Q_0.\text{slerp}(Q_1, s)$ at **every `FixedUpdate` tick**, solving TRAC-IK warm-seeded from `q_prev`. Halts immediately into `RunnerStatus::Fault { source_line, reason }` if IK fails or jumps across a singularity branch ($\|q - q_{\text{prev}}\|_\infty > \Delta q_{\text{jump\_max}}$).
  - Tight-loop guard caps consecutive zero-time instructions to `64` per tick to prevent UI freezes on empty `GOTO` loops.

---

## 6. UI & Dockable Panel Specification

All panels live inside `egui_dock` (user-rearrangeable and persisted to `app_state.ron`).

### Default Workspace Layout
```text
┌──────────────────────────────────────────────────────────────────────────────────┐
│ Menu Bar:  File   Presets   Panels   View   Help                                 │
├──────────────────────────────────────────────────────────────────────────────────┤
│ Ribbon: [Robot: RV-6S ▾] [Std|Mod DH] | [Grid][Axes][Skel][CAD][Gizmo][Trail]    │
│         | IK:[Distance ▾] | MELFA: [▶ Run][⏸ Pause][⏭ Step][⏹ Stop] OVRD:[100%] │
├─────────────────────────────────────────────────┬────────────────────────────────┤
│                                                 │ [Joint Jog & IK] [Poses] [ECS] │
│                                                 │  J1 Waist   [-180 ━━●━━ 180°]  │
│              3D Perspective Viewport            │  J2 Should. [ -90 ━━●━━ 120°]  │
│   [Iso][Top XY][Front XZ][Side YZ][Frame (F)]   │  ...                           │
│                                                 │  Tool Center Point (Z-Up):     │
│        (Robot + CAD Meshes + RGB Frames         │   X: 420.5 mm   A:  180.0°     │
│          + 6-DOF Interactive IK Gizmo           │   Y:   0.0 mm   B:    0.0°     │
│          + Tool Center Point Path Trail)        │   Z: 510.2 mm   C:    0.0°     │
│                                                 │  IK Target & Solver Status     │
│  [Z-Up Triad]                                   ├────────────────────────────────┤
├─────────────────────────────────────────────────┤ [MELFA-BASIC IDE]              │
│ [DH Parameters] [CAD Link Meshes] [Motion Plot] │  10 OVRD 80                    │
│  Conv: (•) Standard ( ) Modified  [+ Add Joint] │  20 SPD 300                    │
│  # | Name     | Type | θ₀(°) | d₀(m) | a(m) | α │▶ 30 MOV P1                     │
│  1 | Waist    | Rev  |  0.0  | 0.40  | 0.00 |90 │  40 MVS P2                     │
│  2 | Shoulder | Rev  |  0.0  | 0.00  | 0.45 | 0 │  50 HCLOSE 1                   │
│  ...                          [↑] [↓] [⧉] [✕]  │ [Console / Fault Diagnostics]  │
├─────────────────────────────────────────────────┴────────────────────────────────┤
│ Status: Ready | Robot: RV-6S (6-DOF Std DH) | IK: 38 µs | Grip: OPEN | 120 FPS   │
└──────────────────────────────────────────────────────────────────────────────────┘
```

### Detailed Panel Specifications

1. **`DH Parameters` Panel (`src/ui/tabs/dh_panel.rs`):**
   - **Header Controls:** `DH Convention` segmented radio (`Standard DH` vs. `Modified (Craig) DH`), `+ Add Joint Row` button (appends a sensible default revolute link and immediately spawns its 3D entity), `Reset All Joints to Home`, and collapsible `Tool Center Point (TCP) Flange Offset` (`X, Y, Z` in `m`, `R, P, Y` in `deg`).
   - **Editable Row Table (`1 .. N`):**
     - `Joint #`: `J1 .. JN` badge with color swatch.
     - `Link Name`: Inline `TextEdit` (`"Base"`, `"Shoulder"`, etc.).
     - `Type`: `ComboBox` (`Revolute` / `Prismatic`). Switching updates limit units (`deg` $\leftrightarrow$ `m`).
     - `θ₀ (deg)`: `DragValue` (`0.1°` speed) — home/offset angle.
     - `d₀ (m)`: `DragValue` (`0.005 m` speed) — link offset along $Z$.
     - `a (m)`: `DragValue` (`0.005 m` speed) — link length along $X$ (column header dynamically shows `a_i (m)` in Standard DH and `a_{i-1} (m)` in Modified DH).
     - `α (deg)`: `DragValue` (`1.0°` speed) — link twist about $X$ (header dynamically shows `α_i (°)` vs. `α_{i-1} (°)`).
     - `Min` / `Max`: `DragValue` joint bounds (`deg` or `m`), auto-enforcing `min <= max` and clamping `q_i`.
     - `Row Actions`: `↑` Move Up, `↓` Move Down, `⧉` Duplicate Row, `✕` Delete Row. Any structural row edit triggers an immediate, glitch-free rebuild of the Bevy `RobotLink` hierarchy while preserving unaffected CAD meshes.

2. **`CAD Link Meshes` Panel (`src/ui/tabs/cad_panel.rs`):**
   - Lists `Base (Frame 0)` followed by `Link 1 .. Link N`.
   - Per row:
     - `Upload Mesh...` button (`rfd::AsyncFileDialog` for `.stl`, `.glb`, `.gltf`), current filename pill, `Clear` button, and `Show Mesh` toggle.
     - `Scale` preset selector (`Meters 1.0x`, `Millimeters 0.001x`, `Inches 0.0254x`, or custom `DragValue`).
     - Quick-align buttons: `+90° X (Y-up -> Z-up)`, `-90° X`, `Zero Offsets`.
     - 6 live `DragValue` sliders/scrubbers: `Offset X, Y, Z (m)` and `Offset Roll, Pitch, Yaw (deg)` mutating `CadMeshContainer`'s local `Transform` in real time.

3. **`Joint Jog & IK` Panel (`src/ui/tabs/jog_ik_panel.rs`):**
   - **Joint Sliders:** Per-joint `Slider` in `deg` (Revolute) or `m` (Prismatic) bounded to `[min, max]`, home `0` button, and color warning when within `5%` of hard joint limits.
   - **Tool Center Point (End-Effector Tip) Readout:** Live Z-up position `(X, Y, Z)` in `mm` and orientation `(A/Roll, B/Pitch, C/Yaw)` in `deg`, plus manual `Gripper: [Open] [Close]` toggle.
   - **IK Target Control:** Editable target `(X, Y, Z, A, B, C)`, `"Sync Target <- Current Pose"` button, `"Live Drag 3D Gizmo"` toggle, `"Solve IK"` button, `Timeout (ms)` control (`1..50 ms`, default `5 ms`), and solver telemetry badge (`Solved in 42 µs | Mode: Distance | Error: 0.0004 mm` or red `Unreachable / Out of Workspace`).

4. **`Pose Registers` Panel (`src/ui/tabs/pose_panel.rs`):**
   - Spreadsheet of MELFA pose variables (`P1`, `P2`, ...) with `(X, Y, Z, A, B, C)` (`mm`, `deg`).
   - Buttons per row: `Teach (Capture Current)` (sets `Pn = P_CURR`), `MOV Here`, `MVS Here`, `✕` Delete, plus `+ New Pose Register`.

5. **`MELFA-BASIC IDE` Panel (`src/ui/tabs/melfa_editor.rs`):**
   - Built-in example program selector, `Verify Syntax` button, transport buttons (`▶ Run`, `⏸ Pause`, `⏭ Step`, `⏹ Stop`), monospace code editor with line numbers, **green highlight on current executing line**, **red highlight + plain-language banner on syntax or IK fault line**, and live variable/loop watch (`PC`, `SPD`, `OVRD`, active `FOR` counters, `DLY` timer).

6. **`Motion Telemetry Plot` Panel (`src/ui/tabs/plot.rs`):**
   - Uses `egui_plot` to graph real-time rolling history (`last 15 s` during jogging or MELFA execution) selectable across three signals:
     1. **Joint Positions** ($q_1 \dots q_n$ in `deg` / `mm` vs. time `s`)
     2. **Joint Velocities** ($\dot{q}_1 \dots \dot{q}_n$ in `deg/s` / `mm/s` vs. time `s`)
     3. **Tool Center Point Speed** (linear speed $\|\dot{\vec{p}}_{\text{tcp}}\|$ of the robot's end-effector tip in `mm/s` vs. time `s`, making trapezoidal `MOV`/`MVS` acceleration & cruise profiles directly visible).

---

## 7. Code Style & Architectural Conventions

- Keep domain math (`kinematics`, `ik`, `melfa`) decoupled from Bevy rendering types (`f64` `nalgebra` in domain logic; convert to `f32` Bevy `Transform` strictly at `scene` system boundaries).
- Use typed `thiserror` error enums across `kinematics`, `ik`, `cad_loader`, `melfa`, and `storage` — never `unwrap()` on user files, CAD meshes, scripts, or IK solves.

```rust
use bevy::prelude::*;
use nalgebra::{Isometry3, Translation3, UnitQuaternion};

/// Single coordinate-system boundary between Z-up robotics math (f64)
/// and Bevy's Y-up world space (f32) for root-level entities like `IkTargetMarker`.
pub fn zup_to_bevy_world(iso_zup: &Isometry3<f64>) -> Transform {
    let root_rot = Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2);
    let local = isometry_to_transform(iso_zup);
    Transform {
        translation: root_rot * local.translation,
        rotation: (root_rot * local.rotation).normalize(),
        scale: Vec3::ONE,
    }
}

/// Converts a child DH link transform T_i^{i-1} directly into a local Bevy Transform
/// (no axis swapping because parent `RobotBase` already carries R_x(-90°)).
pub fn isometry_to_transform(iso: &Isometry3<f64>) -> Transform {
    let t = iso.translation.vector;
    let q = iso.rotation.quaternion();
    Transform {
        translation: Vec3::new(t.x as f32, t.y as f32, t.z as f32),
        rotation: Quat::from_xyzw(q.i as f32, q.j as f32, q.k as f32, q.w as f32).normalize(),
        scale: Vec3::ONE,
    }
}

pub fn melfa_rpy_deg_to_isometry(x_mm: f64, y_mm: f64, z_mm: f64, a_deg: f64, b_deg: f64, c_deg: f64) -> Isometry3<f64> {
    let trans = Translation3::new(x_mm * 1e-3, y_mm * 1e-3, z_mm * 1e-3);
    let rot = UnitQuaternion::from_euler_angles(
        a_deg.to_radians(),
        b_deg.to_radians(),
        c_deg.to_radians(),
    );
    Isometry3::from_parts(trans, rot)
}
```

---

## 8. Testing Strategy

1. **Kinematics Unit Tests (`src/kinematics/`):**
   - Analytical FK verification against closed-form reference poses for 2-DOF planar, 4-DOF SCARA (prismatic), PUMA 560, and UR5 in both `Standard` and `Modified` DH conventions.
   - Central finite-difference verification of the $6 \times N$ Geometric Jacobian ($\|J_{\text{analytical}} - J_{\text{fd}}\|_\infty < 10^{-7}$) for mixed Revolute + Prismatic chains in both `Standard` and `Modified` DH.
2. **CAD & Storage Tests (`src/cad_loader/`, `src/storage/`):**
   - Binary and ASCII `.stl` in-memory parsing, triangle normal generation, and real downloaded industrial robot `.stl`/`.glb` mesh loading tests.
   - `RobotPackage` (`robot.toml` + `meshes/` + `programs/`) round-trip serialization and `app_state.ron` persistence tests using temporary directories.
3. **TRAC-IK Solver Tests (`src/ik/`):**
   - 100+ randomized reachable pose round-trips on 6-DOF PUMA 560, UR5, and RV-6S (`>99%` convergence within `5 ms`, pose residual `< 1e-5`, strict `[q_min, q_max]` adherence).
   - Mode behavior tests (`Speed` early-abort, `Distance` minimum joint displacement from seed, `Manip1..3` singular-value maximization) and clean `IkError::Unreachable` return on out-of-reach targets.
4. **MELFA-BASIC & `FixedUpdate` Motion Tests (`src/melfa/`):**
   - Lexer/parser coverage for numbered/unnumbered lines, pose assignments, `P_CURR`, `FOR`/`NEXT` nesting, `*LABEL`/`GOTO`, and line-accurate syntax errors.
   - Headless state-machine simulation verifying `MOV` single-IK trapezoidal joint interpolation, `MVS` straight-line Cartesian collinearity (cross-track deviation `< 0.1 mm`) + quaternion `slerp`, `DLY` dwell timing, `HOPEN`/`HCLOSE`, tight-loop guard, and deterministic fault halting on mid-line unreachable `MVS` segments.

---

## 9. Boundaries

- **Always do:**
  - Keep 100% of kinematics, Jacobians, IK, MELFA poses, and UI coordinates in Z-up, isolating Bevy's Y-up world strictly to `RobotBase` ($R_x(-90^\circ)$) and the `IkTargetMarker` world boundary helpers.
  - Run `cargo check` and `cargo test` after every slice before advancing.
  - Use non-blocking `rfd::AsyncFileDialog` for user file/folder pickers and standard OS `ProjectDirs` for desktop app state.
  - Keep `legacy/` and `trac_ik/` untouched as read-only reference directories.
- **Ask first:**
  - Adding major external dependencies not listed in Section 2.
  - Introducing URDF/Xacro XML parser scope beyond our `robot.toml` package system and `.stl`/`.glb` mesh loaders.
  - Starting WebAssembly (`Trunk.toml` / `wasm32`) packaging prior to completing all 5 native milestones.
- **Never do:**
  - Depend on C/C++ FFI crates (`nlopt-sys`, `orocos_kdl`, `bindgen`).
  - Tie MELFA motion interpolation to variable rendering frame delta (`Update`) instead of `FixedUpdate`.
  - Panic (`unwrap()` / `expect()`) on malformed CAD files, invalid MELFA syntax, or unreachable IK targets.

---

## 10. Success Criteria

- [ ] `cargo build --release`, `cargo test`, and `cargo clippy --all-targets -- -D warnings` pass cleanly on native desktop with zero C/C++ FFI dependencies.
- [ ] Users can dynamically add, edit, reorder, and delete DH joint rows, switch between `Standard` and `Modified` DH, and jog Revolute/Prismatic joints with real-time 3D frame updates.
- [ ] Real downloaded industrial robot `.stl`/`.glb` meshes (e.g., Mitsubishi MELFA RV-series and Universal Robots UR5) load cleanly with calibrated per-link `(X, Y, Z, R, P, Y, Scale)` offsets and persist inside `RobotPackage` folders + OS `app_state.ron`.
- [ ] Dragging the 3D `transform-gizmo-bevy` target solves pure-Rust dual-thread TRAC-IK in real time across `Speed`, `Distance`, and `Manip1..3` modes.
- [ ] Multi-line MELFA-BASIC scripts execute `MOV`, `MVS`, `SPD`, `OVRD`, `DLY`, `HOPEN`/`HCLOSE`, `GOTO`, and `FOR`/`NEXT` inside `FixedUpdate`, highlighting active/faulting lines and streaming joint & Tool Center Point telemetry to the plot panel.
