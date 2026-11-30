# Task Breakdown: `rac-rs` — 3D Robotic Arm Simulator & MELFA-BASIC Emulator

Canonical architecture & UI spec: [SPEC.md](file:///Users/anis/robot/SPEC.md) | Technical plan: [tasks/plan.md](file:///Users/anis/robot/tasks/plan.md)

---

## Milestone 1: Scaffold, Standard/Modified DH Kinematics & Interactive DH Table

## Task 1: Rename crate to `rac-rs`, add pure-Rust dependencies, and remove FDTD stubs

**Description:** Update `Cargo.toml` to name the package `rac-rs` and add `nalgebra`, `stl_io`, `rfd`, `serde`, `ron`, `toml`, `directories`, and `web-time` (plus `egui_dock` `serde` feature) with zero C/C++ FFI crates. Delete `src/engine/` FDTD electromagnetic stubs, configure `Time::<Fixed>::from_hz(120.0)` in `src/main.rs`, and ensure `WinitSettings` runs continuously when active simulation/tasks require it.

**Acceptance criteria:**
- [x] `Cargo.toml` defines `name = "rac-rs"` with 100% pure-Rust dependencies and no WASM or C/C++ FFI targets.
- [x] `src/engine/` FDTD files (`mod.rs`, `fdtd/mod.rs`, `probes.rs`) and photonics dielectric blocks in `src/scene/mod.rs` are removed cleanly.
- [x] `src/main.rs` sets window title `"rac-rs — 3D Robotic Arm & MELFA-BASIC Simulator"` and `Time::<Fixed>::from_hz(120.0)`.

**Verification:**
- [x] Tests pass: `cargo test`
- [x] Build succeeds: `cargo check`
- [x] Manual check: `cargo run` launches the empty docking shell with meter-scale ground grid and zero compiler warnings.

**Dependencies:** None

**Files likely touched:**
- `Cargo.toml`
- `src/main.rs`
- `src/scene/mod.rs`
- `src/engine/` (removed)

**Estimated scope:** Medium: 4 files

---

## Task 2: Implement Standard & Modified DH forward kinematics and Geometric Jacobian

**Description:** Create `src/kinematics/` supporting `DhConvention::Standard` and `DhConvention::Modified` (Craig), `JointType::Revolute` and `JointType::Prismatic` with `[q_min, q_max]` clamping, configurable Tool Center Point flange offset `tcp_offset`, analytical $6 \times N$ base-frame Geometric Jacobian (using $\hat{z}_{i-1}$ for Standard DH and $\hat{z}_i$ for Modified DH), and core built-in presets (`2dof_planar`, `3dof_spatial`, `scara`, `puma560`, `ur5`, `stanford`, `rv6s`).

**Acceptance criteria:**
- [x] Forward kinematics computes exact cumulative Z-up transforms $T_k^0$ and Tool Center Point pose `(X, Y, Z, A, B, C)` under both `Standard` and `Modified` DH.
- [x] Revolute and Prismatic joint variables clamp strictly to `[q_min, q_max]`.
- [x] Analytical $6 \times N$ Geometric Jacobian matches central finite-difference Jacobians within `1e-7` across mixed Revolute + Prismatic chains in both conventions.

**Verification:**
- [x] Tests pass: `cargo test kinematics::`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Inspect test output confirming analytical FKposes for PUMA 560, UR5, and SCARA match reference coordinates.

**Dependencies:** Task 1

**Files likely touched:**
- `src/kinematics/mod.rs`
- `src/kinematics/dh.rs`
- `src/kinematics/jacobian.rs`
- `src/kinematics/presets.rs`

**Estimated scope:** Medium: 4 files

---

## Task 3: Spawn Z-up `RobotBase`, hierarchical `RobotLink` skeleton, and Z-up viewport triad

**Description:** Wire `KinematicsPlugin` and `ScenePlugin` so `RobotBase` applies the single `R_x(-90°)` Z-up $\to$ Y-up root rotation and dynamically spawns/rebuilds child `RobotLink(i)` entities (`JointFrameVisual` procedural cylinders/capsules + toggleable RGB coordinate axes + empty `CadMeshContainer`) plus `TcpFrameEntity`. Update `viewport.rs` and `camera.rs` so the corner 3D orientation triad and camera view presets (`Top XY`, `Front XZ`, `Side YZ`) reflect Robotics Z-up axes (`X=Red`, `Y=Green`, `Z=Blue`).

**Acceptance criteria:**
- [x] `RobotBase` uses `Quat::from_rotation_x(-FRAC_PI_2)` and child `RobotLink` entities inherit forward kinematics directly via Bevy's `Transform` hierarchy.
- [x] Adding, reordering, or deleting DH rows dynamically rebuilds the `RobotLink` entity chain without panics or orphaned entities.
- [x] Viewport orientation triad, ground grid axes, and joint RGB gizmos all display $+Z$ pointing vertically upward.

**Verification:**
- [x] Tests pass: `cargo test`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Launch `cargo run` and verify the default 6-DOF robot stands upright on the ground grid with RGB joint triads aligned to Z-up.

**Dependencies:** Task 2

**Files likely touched:**
- `src/scene/mod.rs`
- `src/scene/visuals.rs`
- `src/scene/camera.rs`
- `src/ui/tabs/viewport.rs`

**Estimated scope:** Medium: 4 files

---

## Task 4: Build interactive `DH Parameters` row editor and `Joint Jog` panels

**Description:** Create the dockable `DH Parameters` panel (`dh_panel.rs`) with a `Standard` / `Modified` DH switch, `+ Add Joint Row`, inline editable columns (`Name`, `Revolute`/`Prismatic`, `θ₀`, `d₀`, `a`, `α`, `Min`, `Max`), and row reorder/duplicate/delete buttons, alongside the initial `Joint Jog & IK` panel (`jog_ik_panel.rs`) featuring bounded joint sliders and live Z-up Tool Center Point `(X, Y, Z, A, B, C)` readout, plus updated Robotics Ribbon controls.

**Acceptance criteria:**
- [x] Users can add, edit, reorder, duplicate, and delete DH joint rows in the table and immediately see the 3D manipulator update.
- [x] Switching a row between `Revolute` and `Prismatic` updates slider units (`deg` vs `m`) and joint actuation behavior.
- [x] Jogging any joint slider updates the 3D links and live Z-up Tool Center Point `(mm, deg)` readout in real time.

**Verification:**
- [x] Tests pass: `cargo test`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Switch presets in the Ribbon, add a 7th joint row, toggle `Standard`/`Modified` DH, and jog all joints across their limits.

**Dependencies:** Task 3

**Files likely touched:**
- `src/ui/tabs/dh_panel.rs`
- `src/ui/tabs/jog_ik_panel.rs`
- `src/ui/tabs/mod.rs`
- `src/ui/ribbon.rs`
- `src/ui/dock.rs`

**Estimated scope:** Medium: 5 files

---

## Checkpoint: Milestone 1 (Forward Kinematics & Interactive DH Table)
- [x] `cargo check` and `cargo test` pass with zero errors
- [x] Standard & Modified DH FK and analytical Geometric Jacobians verified against finite differences
- [x] Interactive DH row table and joint jog sliders drive the Z-up 3D manipulator cleanly

---

## Milestone 2: `.stl` / `.glb` CAD Upload, Calibration & Real Robot Assets

## Task 5: Implement in-memory `.stl` and `.glb` CAD mesh loaders with `rfd::AsyncFileDialog`

**Description:** Implement `src/cad_loader/` using `IoTaskPool` + `rfd::AsyncFileDialog` to pick `.stl`, `.glb`, and `.gltf` files asynchronously without blocking the UI thread. Parse `.stl` bytes in memory via `stl_io` into a Bevy `Mesh` (`PrimitiveTopology::TriangleList` with vertex positions and flat/smooth normals), and load `.glb`/`.gltf` raw bytes via Bevy's `EmbeddedAssetRegistry` (`embedded://`) and `GltfAssetLabel::Scene(0)`.

**Acceptance criteria:**
- [x] Binary and ASCII `.stl` byte buffers parse into valid Bevy `Mesh` assets with computed normals and graceful error reporting on corrupt data.
- [x] `.glb` byte buffers register in `EmbeddedAssetRegistry` and spawn under the target link's `CadMeshContainer` without `std::fs` path assumptions in the mesh builder.
- [x] File selection uses `rfd::AsyncFileDialog` asynchronously without freezing rendering.

**Verification:**
- [x] Tests pass: `cargo test cad_loader::`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Verify unit tests parse sample binary/ASCII STL buffers and reject malformed byte slices cleanly.

**Dependencies:** Task 3

**Files likely touched:**
- `src/cad_loader/mod.rs`
- `src/cad_loader/stl.rs`
- `src/cad_loader/glb.rs`
- `src/main.rs`

**Estimated scope:** Medium: 4 files

---

## Task 6: Build `CAD Link Meshes` calibration panel

**Description:** Create `src/ui/tabs/cad_panel.rs` listing `Base (Link 0)` through `Link N`, allowing per-link `.stl`/`.glb` upload/clear, visibility toggles (for individual CAD meshes and the procedural skeleton), unit scale presets (`m 1.0x`, `mm 0.001x`, custom), quick orientation helpers (`+90° X`, `Zero Offset`), and live `(X, Y, Z)` (`m`) + `(Roll, Pitch, Yaw)` (`deg`) scrubbers updating `CadMeshContainer`'s local `Transform`.

**Acceptance criteria:**
- [x] Each robot link (`Base` + `1..N`) can independently attach, hide, replace, or clear an `.stl` or `.glb` mesh.
- [x] Editing `(X, Y, Z, R, P, Y, Scale)` updates `CadMeshContainer`'s local `Transform` immediately without altering DH joint poses or TCP FK math.
- [x] Toggling procedural skeleton visibility allows viewing pure CAD meshes with optional joint RGB axes overlaid.

**Verification:**
- [x] Tests pass: `cargo test`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Upload an `.stl` and `.glb` onto two links, adjust `mm -> m` scale and RPY offsets, and jog joints to confirm meshes move rigidly with their links.

**Dependencies:** Task 4, Task 5

**Files likely touched:**
- `src/ui/tabs/cad_panel.rs`
- `src/ui/tabs/mod.rs`
- `src/ui/dock.rs`
- `src/scene/visuals.rs`

**Estimated scope:** Medium: 4 files

---

## Task 7: Download real industrial robot `.stl`/`.glb` link meshes and calibrate presets

**Description:** Download open-source industrial manipulator link meshes (Universal Robots UR5 and a 6-DOF Mitsubishi MELFA RV-series arm from permissive ROS-Industrial / manufacturer description repositories) into `assets/robots/`, configure their exact DH tables and per-link CAD calibration offsets, and add integration tests verifying every link mesh loads cleanly.

**Acceptance criteria:**
- [x] Real multi-link `.stl`/`.glb` meshes for at least two industrial 6-DOF manipulators (UR5 and Mitsubishi RV-series) are stored under `assets/robots/` with license attribution.
- [x] Loading these presets attaches all base + 6 link CAD meshes aligned accurately to their DH frames.
- [x] Automated test verifies every bundled `.stl`/`.glb` mesh file parses without error and produces non-empty triangle geometry.

**Verification:**
- [x] Tests pass: `cargo test`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Select UR5 and Mitsubishi RV presets in `cargo run` and jog all 6 joints to visually confirm seamless mechanical articulation at every joint axis.

**Dependencies:** Task 6

**Files likely touched:**
- `assets/robots/` (downloaded `.stl`/`.glb` link meshes)
- `src/kinematics/presets.rs`
- `src/cad_loader/mod.rs`

**Estimated scope:** Medium: 3–5 files (+ asset meshes)

---

## Checkpoint: Milestone 2 (CAD Mesh Upload & Real Robot Calibration)
- [x] `cargo check` and `cargo test` pass
- [x] `.stl` and `.glb` uploads work via `rfd::AsyncFileDialog` with live `(X, Y, Z, R, P, Y, Scale)` calibration
- [x] Downloaded real industrial robot meshes (UR5 & Mitsubishi RV-series) load and articulate accurately

---

## Milestone 3: Pure-Rust TRAC-IK & Interactive 3D Target Gizmo

## Task 8: Implement 6D pose error math and Solver A (`KdlRrSolver`)

**Description:** Create `src/ik/error.rs` (Z-up $SE(3)$ base-frame twist residual via shortest-arc quaternion $\log_{SO(3)}$, target-relative `diffRelative` convergence check, and `TwistBounds`) and `src/ik/kdl_rr.rs` implementing singularity-damped SVD / Damped Least Squares pseudoinverse stepping, $2\pi$ revolute limit wrapping + `[q_min, q_max]` clamping, local-minimum stall detection, and uniform random restarts.

**Acceptance criteria:**
- [x] 6D pose residual handles antipodal quaternions ($q$ vs $-q$) smoothly without $2\pi$ sign-flip discontinuities.
- [x] `KdlRrSolver` escapes joint-limit stalls via uniform random restarts inside `[q_min, q_max]` and respects an `&AtomicBool` abort signal and deadline.
- [x] Unit tests solve reachable 6-DOF targets within `1e-5` pose tolerance while respecting hard joint bounds.

**Verification:**
- [x] Tests pass: `cargo test ik::`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Inspect test logs confirming zero NaNs near kinematic singularities (e.g., fully outstretched arm $\theta_3 = 0$).

**Dependencies:** Task 2

**Files likely touched:**
- `src/ik/mod.rs`
- `src/ik/error.rs`
- `src/ik/kdl_rr.rs`

**Estimated scope:** Medium: 3 files

---

## Task 9: Implement Solver B (`NonlinearBoxOptimizer`), secondary metrics, and concurrent `TracIkSolver`

**Description:** Create `src/ik/nl_opt.rs` (active-set subspace Gauss-Newton / L-BFGS-B minimizing $\frac{1}{2}\|\vec{e}\|_W^2$ over artificial box bounds with projected Armijo backtracking line search and random restarts), `src/ik/metrics.rs` (`Distance` squared joint displacement and Tsai-penalized singular-value `Manip1`, `Manip2`, `Manip3`), and `src/ik/trac_ik.rs` running Solver A and Solver B concurrently in `std::thread::scope` with shared `AtomicBool` early exit and deduplicated candidate ranking.

**Acceptance criteria:**
- [x] `TracIkSolver` runs `KdlRrSolver` and `NonlinearBoxOptimizer` concurrently via `std::thread::scope`, aborting early in `Speed` mode and collecting optimal candidates until timeout in `Distance` and `Manip1..3` modes.
- [x] Randomized 100-pose FK $\to$ IK benchmark on 6-DOF UR5, PUMA 560, and RV-6S achieves `>99%` solve rate within `5 ms` per pose with pose residual `< 1e-5`.
- [x] Unreachable targets (`2x` robot reach) terminate cleanly at timeout returning `Err(IkError::Unreachable)` without modifying joints.

**Verification:**
- [x] Tests pass: `cargo test ik:: -- --nocapture`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Review benchmark test summary (solve rate % and median microsecond solve time).

**Dependencies:** Task 8

**Files likely touched:**
- `src/ik/nl_opt.rs`
- `src/ik/metrics.rs`
- `src/ik/trac_ik.rs`
- `src/ik/mod.rs`

**Estimated scope:** Medium: 4 files

---

## Task 10: Wire interactive 3D `IkTargetMarker` gizmo and UI IK controls

**Description:** Spawn top-level `IkTargetMarker` in Bevy world space bridged via `zup_to_bevy_world` / `bevy_world_to_zup`, attach `GizmoTarget` (`transform-gizmo-bevy` translate + rotate modes, `GizmoOrientation::Local`), restrict viewport click-picking so only `IkTargetMarker` receives `GizmoTarget`, and connect live gizmo dragging + numeric IK target inputs + solver telemetry (`µs` latency, mode, status) into `jog_ik_panel.rs` and `statusbar.rs`.

**Acceptance criteria:**
- [x] Dragging `IkTargetMarker` translation arrows or rotation rings smoothly drives the 3D robot's end-effector to follow in real time via `TracIkSolver`.
- [x] Dragging the gizmo outside workspace reach tints the target indicator red and reports `Unreachable` in the UI without panicking or corrupting joint angles.
- [x] Clicking `"Sync Target <- Current Pose"` snaps the 3D gizmo cleanly onto the current Tool Center Point frame.

**Verification:**
- [x] Tests pass: `cargo test`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Drag and rotate the 3D target gizmo across the workspace in `Speed`, `Distance`, and `Manip1` modes while monitoring microsecond solve latency in the status bar.

**Dependencies:** Task 4, Task 9

**Files likely touched:**
- `src/ik/mod.rs`
- `src/scene/mod.rs`
- `src/scene/visuals.rs`
- `src/ui/tabs/jog_ik_panel.rs`
- `src/ui/statusbar.rs`

**Estimated scope:** Medium: 5 files

---

## Checkpoint: Milestone 3 (Pure-Rust TRAC-IK & Interactive 3D Gizmo)
- [x] `cargo check` and `cargo test` pass (`>99%` 6-DOF benchmark convergence)
- [x] Dual-thread pure-Rust TRAC-IK supports `Speed`, `Distance`, and `Manip1..3`
- [x] 3D `transform-gizmo-bevy` target manipulation solves IK smoothly at interactive frame rates

---

## Milestone 4: MELFA-BASIC Parser, `FixedUpdate` Runner & Motion Telemetry

## Task 11: Implement MELFA-BASIC AST and line-mapped parser

**Description:** Create `src/melfa/ast.rs` and `src/melfa/parser.rs` parsing line-numbered or unnumbered MELFA-BASIC scripts supporting `' / REM` comments, pose literal definitions `P1 = (X, Y, Z, A, B, C)` (`mm`, `deg` Z-up RPY), `P1 = P_CURR`, `MOV <Pose>`, `MVS <Pose>`, `SPD <mm_s>`, `OVRD <1..100>`, `DLY <secs>`, `HOPEN <id>` / `HCLOSE <id>`, `*LABEL`, `GOTO *LABEL`, `FOR <var> = <start> TO <end> [STEP <s >]` / `NEXT`, and `END`, preserving 1-based editor line numbers on all statements and diagnostics.

**Acceptance criteria:**
- [x] Valid numbered and unnumbered MELFA-BASIC programs parse into an indexed AST with pre-resolved `*LABEL` jump targets and matched `FOR`/`NEXT` pairs.
- [x] Malformed syntax, unknown labels, or unmatched `FOR`/`NEXT` blocks return structured `ParseError { line, message }` without panicking.
- [x] Pose literals accurately map `(X, Y, Z)` (`mm` $\to$ `m`) and `(A, B, C)` (`deg` $\to$ `rad` extrinsic XYZ / intrinsic ZYX).

**Verification:**
- [x] Tests pass: `cargo test melfa::parser`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Verify error messages cite exact 1-based line numbers and clear remediation hints.

**Dependencies:** Task 2

**Files likely touched:**
- `src/melfa/mod.rs`
- `src/melfa/ast.rs`
- `src/melfa/parser.rs`

**Estimated scope:** Medium: 3 files

---

## Task 12: Implement trapezoidal trajectory generator and 120 Hz `FixedUpdate` `MelfaRunner`

**Description:** Create `src/melfa/trajectory.rs` (normalized trapezoidal/triangular velocity profile $s(\tau) \in [0, 1]$ supporting live `OVRD` time-scaling) and `src/melfa/runner.rs` executing programs inside Bevy's `FixedUpdate` (`120 Hz`): `MOV` solves TRAC-IK once on entry and interpolates joints; `MVS` interpolates $\vec{p}(s)$ linearly and $Q(s)$ via quaternion `slerp` every tick with warm-seeded TRAC-IK and singularity jump detection; `DLY` counts down `dt`; `HOPEN`/`HCLOSE` updates `GripperState`; tight-loop guard caps consecutive zero-time instructions to `64` per tick.

**Acceptance criteria:**
- [x] `MOV` resolves target joints once via `Distance` TRAC-IK and follows a smooth trapezoidal joint velocity profile scaled by `OVRD`.
- [x] `MVS` maintains Cartesian straight-line collinearity (`cross-track error < 0.1 mm`) and smooth `slerp` orientation at every `FixedUpdate` step, halting immediately into `RunnerStatus::Fault { line, reason }` if IK fails or jumps across a singularity.
- [x] Empty infinite `GOTO *LOOP` programs trigger the per-tick instruction budget guard instead of hanging the app.

**Verification:**
- [x] Tests pass: `cargo test melfa::`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Inspect headless trajectory test verifying zero velocity jumps at segment boundaries and exact Cartesian linearity during `MVS`.

**Dependencies:** Task 9, Task 11

**Files likely touched:**
- `src/melfa/trajectory.rs`
- `src/melfa/runner.rs`
- `src/melfa/mod.rs`
- `src/main.rs`

**Estimated scope:** Medium: 4 files

---

## Task 13: Build `MELFA-BASIC IDE`, `Pose Registers`, gripper/trail visuals, and `Motion Telemetry Plot`

**Description:** Build `src/ui/tabs/melfa_editor.rs` (code editor with line numbers, green active-line highlight, red fault-line highlight + diagnostic banner, sample script picker, transport buttons) and `src/ui/tabs/pose_panel.rs` (`P1..Pn` register editor + `"Teach Current Pose"`), add 3D `GripperVisual` jaws (`HOPEN`/`HCLOSE`) and Tool Center Point path trail in `visuals.rs`, and adapt `src/ui/tabs/plot.rs` into the real-time `Motion Telemetry Plot` graphing Joint Positions, Joint Velocities, and Tool Center Point linear speed (`mm/s`).

**Acceptance criteria:**
- [x] Running, pausing, single-stepping, and stopping a MELFA script from the IDE or Ribbon animates the 3D arm, gripper jaws, and Tool Center Point trail smoothly even when the mouse cursor is untouched.
- [x] Active executing lines highlight in green and runtime IK / syntax errors highlight the exact faulting line in red with an actionable message.
- [x] `Motion Telemetry Plot` plots rolling Joint Angles, Joint Velocities, and Tool Center Point speed (`mm/s`) live via `egui_plot`.

**Verification:**
- [x] Tests pass: `cargo test`
- [x] Build succeeds: `cargo check`
- [x] Manual check: Teach 3 poses into `P1..P3`, run a `FOR` loop mixing `MOV`, `MVS`, `DLY`, `HCLOSE 1`, and `HOPEN 1`, adjust `OVRD` mid-flight, and verify the telemetry plot and 3D trail.

**Dependencies:** Task 10, Task 12

**Files likely touched:**
- `src/ui/tabs/melfa_editor.rs`
- `src/ui/tabs/pose_panel.rs`
- `src/ui/tabs/plot.rs`
- `src/ui/tabs/mod.rs`
- `src/scene/visuals.rs`

**Estimated scope:** Medium: 5 files

---

## Checkpoint: Milestone 4 (MELFA-BASIC Emulator & Motion Telemetry)
- [x] `cargo check` and `cargo test` pass
- [x] `MOV`, `MVS`, `SPD`, `OVRD`, `DLY`, `HOPEN`/`HCLOSE`, `GOTO`, and `FOR`/`NEXT` execute deterministically in `FixedUpdate`
- [x] Active/faulting script lines, Pose Registers, 3D gripper/trail, and `Motion Telemetry Plot` work end-to-end

---

## Milestone 5: Desktop App Storage, Presets, Polish & Native Release Build

## Task 14: Implement OS desktop state persistence and self-contained `RobotPackage` storage

**Description:** Implement `src/storage/` using `directories::ProjectDirs::from("io", "rac", "rac-rs")` to persist `app_state.ron` (`DockState<Tab>`, viewport overlay toggles, IK settings, recent robot packages, scratchpad script) automatically across sessions, and implement self-contained `RobotPackage` directories (`robot.toml` + `meshes/*.stl|*.glb` + `programs/*.mb`) opened and saved asynchronously via `rfd::AsyncFileDialog`.

**Acceptance criteria:**
- [ ] Rearranging `egui_dock` tabs, changing viewport toggles, or editing the scratchpad script persists to `<ProjectDirs>/app_state.ron` on exit and restores cleanly on next launch (falling back safely to defaults if corrupt).
- [ ] Saving a custom robot with uploaded `.stl`/`.glb` link meshes writes `robot.toml`, copies mesh files into `meshes/`, and reloads identically from any directory.
- [ ] Round-trip unit tests verify `RobotPackage` and `AppState` serialization in temporary directories.

**Verification:**
- [ ] Tests pass: `cargo test storage::`
- [ ] Build succeeds: `cargo check`
- [ ] Manual check: Customize DH rows + CAD offsets + dock layout, save a Robot Package, restart `rac-rs`, and confirm workspace state and recent robots restore intact.

**Dependencies:** Task 7, Task 13

**Files likely touched:**
- `src/storage/mod.rs`
- `src/storage/package.rs`
- `src/storage/app_state.rs`
- `src/ui/menubar.rs`
- `src/main.rs`

**Estimated scope:** Medium: 5 files

---

## Task 15: Bundle complete robot preset library and sample MELFA-BASIC programs

**Description:** Finalize the built-in robot preset catalog (`Mitsubishi RV-6S`, `Universal Robots UR5`, `Unimation PUMA 560`, `4-DOF SCARA`, `6-DOF Stanford Arm`, `3-DOF Spatial`, `2-DOF Planar`) with curated home poses, realistic joint velocity/angle limits, auto-framed camera distances, and ready-to-run MELFA-BASIC demo programs (`Pick & Place Cycle`, `Linear Square MVS Trace`, `Palletizing Grid FOR Loop`) wired into the `Presets` and `File` menus.

**Acceptance criteria:**
- [ ] Selecting any built-in robot preset loads its DH convention/rows, calibrated CAD meshes (where bundled), sample poses `P1..Pn`, sample MELFA script, and frames the 3D camera appropriately.
- [ ] Every bundled sample MELFA-BASIC program executes from start to completion with zero IK faults on its paired robot preset.
- [ ] Automated integration test runs each preset's default demo script headlessly through `MelfaRunner` to completion.

**Verification:**
- [ ] Tests pass: `cargo test`
- [ ] Build succeeds: `cargo check`
- [ ] Manual check: Switch through all 7 presets in `cargo run` and run each preset's bundled MELFA demo program.

**Dependencies:** Task 14

**Files likely touched:**
- `src/kinematics/presets.rs`
- `assets/robots/`
- `src/ui/menubar.rs`
- `src/ui/ribbon.rs`

**Estimated scope:** Medium: 4 files

---

## Task 16: UX polish, keyboard shortcuts, Clippy gate, and native release build

**Description:** Add ergonomic viewport/IDE shortcuts (`F` to frame active robot, `Space` to toggle MELFA Run/Pause when not typing in an input widget, `G`/`R`/`Esc` gizmo hints in status bar), refine empty states and error banners, resolve all `cargo clippy --all-targets -- -D warnings` diagnostics, and verify the optimized native `cargo build --release` binary.

**Acceptance criteria:**
- [ ] Keyboard shortcuts (`F`, `Space`, `G`, `R`, `Esc`) respect `egui::Context::wants_keyboard_input()` so typing in DH cells or the MELFA code editor never triggers viewport hotkeys.
- [ ] `cargo clippy --all-targets -- -D warnings` reports zero warnings across the entire workspace.
- [ ] `cargo build --release` and `cargo test --release` succeed cleanly.

**Verification:**
- [ ] Tests pass: `cargo test --release`
- [ ] Build succeeds: `cargo clippy --all-targets -- -D warnings && cargo build --release`
- [ ] Manual check: Run `./target/release/rac-rs` and perform a full end-to-end smoke check (DH edit, CAD calibration, 3D IK gizmo drag, MELFA playback, package save/load).

**Dependencies:** Task 15

**Files likely touched:**
- `src/ui/statusbar.rs`
- `src/ui/dock.rs`
- `src/scene/camera.rs`
- `Cargo.toml`

**Estimated scope:** Medium: 4 files

---

## Checkpoint: Milestone 5 (Complete Native Release)
- [ ] All 16 tasks checked off and verified
- [ ] `cargo test --release` passes 100%
- [ ] `cargo clippy --all-targets -- -D warnings` passes with zero warnings
- [ ] Native release binary builds cleanly via `cargo build --release` and satisfies all success criteria in [SPEC.md](file:///Users/anis/robot/SPEC.md)
