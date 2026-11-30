# Implementation Plan: `rac-rs` — 3D Robotic Arm Simulator & MELFA-BASIC Emulator

## Overview

Adapt the existing Bevy `0.19.1` + `bevy_egui` + `egui_dock` desktop shell into `rac-rs`: a 100% pure-Rust native 3D serial-manipulator simulator, `.stl`/`.glb` CAD link calibration studio, concurrent dual-solver TRAC-IK engine, and `FixedUpdate` (120 Hz) MELFA-BASIC script emulator, backed by standard desktop OS storage (`directories::ProjectDirs`) and self-contained `robot.toml` robot packages. Full requirements and panel specifications live in [SPEC.md](file:///Users/anis/robot/SPEC.md).

---

## Dependency Graph

Implementation proceeds bottom-up along strict module boundaries so every task compiles and passes tests independently:

```text
Cargo.toml (rac-rs + pure-Rust crates) & FDTD Cleanup
    │
    ├── kinematics/ (Standard & Modified DH, Revolute/Prismatic FK, 6xN Geometric Jacobian, Presets)
    │       │
    │       ├── scene/ (RobotBase R_x(-90°) Z-up isolation, dynamic RobotLink tree, RGB frames, camera)
    │       │       │
    │       │       ├── ui/tabs/dh_panel.rs & jog_ik_panel.rs (Row-by-row DH table + Joint Jog sliders)
    │       │       │
    │       │       ├── cad_loader/ (.stl via stl_io + .glb via EmbeddedAssetRegistry + CadMeshContainer)
    │       │       │       │
    │       │       │       └── ui/tabs/cad_panel.rs + Downloaded Real Robot Meshes (RV-series, UR5)
    │       │       │
    │       │       └── IkTargetMarker (Top-level Bevy world <-> Z-up bridge for transform-gizmo-bevy)
    │       │
    │       └── ik/ (6D twist error, KdlRrSolver, NonlinearBoxOptimizer, Tsai Manip1..3, std::thread::scope)
    │               │
    │               ├── Interactive 3D Gizmo & UI IK Integration
    │               │
    │               └── melfa/ (AST, Parser, PoseRegisters, Trapezoidal Profile, 120 Hz FixedUpdate Runner)
    │                       │
    │                       └── ui/tabs/melfa_editor.rs, pose_panel.rs & plot.rs (Motion Telemetry Plot)
    │
    └── storage/ (OS ProjectDirs, app_state.ron DockState persistence, RobotPackage robot.toml + meshes/)
```

---

## Architecture Decisions

1. **Package Naming (`rac-rs`) & Native-Only Scope:** Rename the Cargo package to `rac-rs` and remove `src/engine/` FDTD stubs while reusing `camera.rs`, `dock.rs`, `menubar.rs`, `statusbar.rs`, `hierarchy.rs`, and `inspector.rs`. Omit all WASM configs (`Trunk.toml`, `index.html`, `wasm32` targets) while keeping every dependency 100% pure-Rust.
2. **Standard Desktop Storage & Self-Contained Robot Packages (`src/storage/`):** Replace the archived legacy flat JSON loader with:
   - OS-native app directories via `directories::ProjectDirs::from("io", "rac", "rac-rs")` storing `app_state.ron` (persisting `DockState<Tab>`, viewport settings, recent packages, and scratchpad script) and user library robots.
   - Self-contained **Robot Package** folders (`robot.toml` + `meshes/*.stl|*.glb` + `programs/*.mb`) so uploaded CAD meshes and calibration offsets travel reliably without broken external paths.
3. **Real Industrial Robot Assets Downloaded for Verification:** Download open-source industrial manipulator `.stl`/`.glb` link meshes (e.g., Universal Robots UR5 and Mitsubishi MELFA RV-series from permissive ROS-Industrial / manufacturer description repositories) into `assets/robots/` to verify multi-link CAD loading, scale/origin calibration, IK, and MELFA scripts against real geometry.
4. **Coordinate Frame Isolation:** Keep 100% of `nalgebra` (`f64`) math, DH tables, IK, MELFA poses, and UI displays in right-handed **Z-up**. Apply a single `R_x(-90°)` rotation on `RobotBase`, pass child `T_i^{i-1}` transforms directly to `RobotLink` entities, and map the top-level `IkTargetMarker` across `R_x(±90°)` so `transform-gizmo-bevy` operates cleanly in world space.
5. **Pure-Rust Dual-Thread TRAC-IK (`std::thread::scope`):** Run `KdlRrSolver` (DLS/SVD pseudoinverse + $2\pi$ wrapping + stall random restarts) concurrently against `NonlinearBoxOptimizer` (`nalgebra`-native active-set subspace Gauss-Newton/L-BFGS-B + projected Armijo line search + random restarts) sharing an `AtomicBool` early-exit flag and `Mutex<Vec<CandidateSolution>>` across `Speed`, `Distance`, and `Manip1..3` modes.
6. **Deterministic `FixedUpdate` (120 Hz) MELFA Runner & Continuous Loop Handling:** Tick `MelfaRunner` exclusively in `FixedUpdate`, fix `WinitSettings` so active playback runs continuously even when the mouse is idle, and stream joint angles, velocities, and Tool Center Point speed to the `Motion Telemetry Plot` tab.

---

## Task Index & Milestone Phases

Detailed task specifications, file lists, and verification commands are tracked in [tasks/todo.md](file:///Users/anis/robot/tasks/todo.md).

### Milestone 1: Scaffold, Standard/Modified DH Kinematics & Interactive DH Table
- [x] **Task 1:** Rename crate to `rac-rs`, add pure-Rust dependencies, remove FDTD stubs, and configure continuous/reactive loop & `FixedUpdate` (120 Hz)
- [x] **Task 2:** Implement `kinematics/` core (Standard & Modified DH FK, Revolute/Prismatic limits, $6 \times N$ Geometric Jacobian, built-in presets) + finite-difference unit tests
- [x] **Task 3:** Build Z-up `RobotBase` & dynamic `RobotLink` hierarchy, procedural joint/link skeleton, RGB frame gizmos, and Z-up viewport orientation triad
- [x] **Task 4:** Build dockable `DH Parameters` row-editor panel (add/reorder/delete joints, Standard/Modified switch) and `Joint Jog` + Tool Center Point readout panel
- **Checkpoint 1:** [x] `cargo check` + `cargo test` green; adding/editing DH rows and jogging Revolute/Prismatic joints updates the 3D robot and Z-up Tool Center Point readout live.

### Milestone 2: `.stl` / `.glb` CAD Mesh Upload, Calibration & Real Robot Assets
- [x] **Task 5:** Implement `cad_loader/` (`stl_io` in-memory `.stl` mesh builder + `EmbeddedAssetRegistry` `.glb` loader + async `rfd::AsyncFileDialog` task)
- [x] **Task 6:** Build `CAD Link Meshes` panel with per-link upload/clear, unit scale (`m`/`mm`), and live `(X, Y, Z, R, P, Y)` `CadMeshContainer` calibration
- [x] **Task 7:** Download real open-source industrial robot `.stl`/`.glb` link meshes (UR5 & Mitsubishi RV-series) into `assets/robots/` and calibrate link offsets
- **Checkpoint 2:** [x] `cargo check` + `cargo test` green; real industrial `.stl`/`.glb` robot links render cleanly aligned to DH frames and articulate accurately when jogged.

### Milestone 3: Pure-Rust TRAC-IK & Interactive 3D Target Gizmo
- [x] **Task 8:** Implement `ik/error.rs` & `ik/kdl_rr.rs` (6D pose twist error, SVD/DLS pseudoinverse, $2\pi$ limit wrapping, stall detection & random restarts)
- [x] **Task 9:** Implement `ik/nl_opt.rs`, `ik/metrics.rs` & `ik/trac_ik.rs` (active-set box optimizer, Tsai-penalized `Manip1..3`, concurrent `std::thread::scope` dual-solver race) + 100-pose benchmark tests
- [x] **Task 10:** Spawn top-level `IkTargetMarker` with `transform-gizmo-bevy` 6-DOF handles and wire live IK solving + telemetry into `Joint Jog & IK` and `statusbar.rs`
- **Checkpoint 3:** [x] `cargo check` + `cargo test` green (`>99%` 6-DOF solve rate); dragging the 3D target gizmo articulates the arm smoothly across `Speed`, `Distance`, and `Manip1..3` modes.

### Milestone 4: MELFA-BASIC Parser, `FixedUpdate` Runner & Motion Telemetry
- [x] **Task 11:** Implement `melfa/ast.rs` & `melfa/parser.rs` (line-mapped lexer/parser for poses, `P_CURR`, `MOV`, `MVS`, `SPD`, `OVRD`, `DLY`, `HOPEN`/`HCLOSE`, `*LABEL`/`GOTO`, `FOR`/`NEXT`) + parser unit tests
- [x] **Task 12:** Implement `melfa/trajectory.rs` & `melfa/runner.rs` (trapezoidal velocity profile with live `OVRD` scaling, 1-shot IK `MOV`, per-tick `slerp`+IK `MVS` with singularity/reach fault halting) + headless motion tests
- [x] **Task 13:** Build `MELFA-BASIC IDE` (line numbers, green active / red fault highlights), `Pose Registers` (`Teach Current Pose`), 3D gripper/trail visuals, and `Motion Telemetry Plot` (`egui_plot`)
- **Checkpoint 4:** [x] `cargo check` + `cargo test` green; multi-line MELFA pick-and-place programs execute smoothly in `FixedUpdate` with accurate linear `MVS` paths, gripper visual updates, fault highlighting, and live motion telemetry graphs.

### Milestone 5: Desktop App Storage, Robot Packages, Polish & Release Build
- [x] **Task 14:** Implement `storage/` (`directories::ProjectDirs`, `app_state.ron` `DockState` & session persistence, self-contained `RobotPackage` `robot.toml` + `meshes/` + `programs/` load/save)
- [x] **Task 15:** Bundle complete industrial presets & sample MELFA programs (`rv6s`, `ur5`, `puma560`, `scara`, `stanford`, `3dof_spatial`, `2dof_planar`) + wire `File` / `Presets` / `Recent` menus
- [x] **Task 16:** Final UX polish, keyboard shortcuts (`F` frame robot, `Space` run/pause), Clippy zero-warnings audit, and `cargo build --release` verification
- **Checkpoint 5 (Complete):** [x] All unit/integration tests pass, `cargo clippy --all-targets -- -D warnings` is clean, and `cargo build --release` produces a polished native desktop binary.

---

## Parallelization Opportunities

- **Independent Domain Modules (After Task 2):**
  - `cad_loader/` (Task 5), `ik/` math engine (Tasks 8–9), `melfa/parser.rs` (Task 11), and `storage/package.rs` schema (Task 14) depend only on `kinematics/` data structures and `nalgebra`, allowing parallel implementation or isolated TDD before wiring into Bevy UI systems.
- **Sequential Critical Path:**
  - `DockLayout` / `Tab` enum wiring (Tasks 4, 6, 10, 13, 14) touches `src/ui/tabs/mod.rs` and should land sequentially per milestone slice.

---

## Risks and Mitigations

| Risk | Impact | Mitigation |
| :--- | :--- | :--- |
| **`WinitSettings::desktop_app()` freezes `FixedUpdate` when cursor is idle** | High | Switch `WinitSettings` dynamically to continuous `UpdateMode::Continuous` whenever `MelfaRunner` is running, a gizmo drag is active, or an async dialog task is pending; rely on `FramepacePlugin` to cap idle/active GPU usage cleanly. |
| **`transform-gizmo-bevy` ignores parent `GlobalTransform`** | High | Spawn `IkTargetMarker` as a root Bevy entity and translate across $R_x(\mp 90^\circ)$ via `zup_to_bevy_world` / `bevy_world_to_zup` verified by round-trip unit tests. |
| **Downloaded CAD meshes use varying units (`mm` vs `m`) or glTF `Y-up` vs STL `Z-up`** | Medium | Provide explicit `scale` (`1.0`, `0.001`) and `offset_rpy` (`+90° X` preset) in `CadMeshContainer` and `robot.toml`, verified against downloaded UR5 and RV-series meshes in Task 7. |
| **`MVS` linear path crosses wrist/elbow singularity causing sudden joint flip** | High | Seed per-tick TRAC-IK with `q_prev` (`Distance` mode) and enforce a maximum per-tick joint step threshold ($\|\Delta q\|_\infty \le \Delta q_{\text{jump\_max}}$); halt into `RunnerStatus::Fault` and highlight the offending MELFA line rather than snapping violently. |
| **Infinite empty `GOTO *LOOP` freezes UI thread in `FixedUpdate`** | Medium | Cap consecutive zero-duration control-flow instructions to `64` per `FixedUpdate` tick and fault with a clear diagnostic if exceeded. |
