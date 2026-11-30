---
name: melfa-basic-emulator
description: Defines the MELFA-BASIC scripting grammar, pose variable storage, and FixedUpdate motion interpolation (MOV joint-space vs MVS Cartesian linear). Use whenever building or modifying the robot script parser, interpreter, or playback controls.
---

# MELFA-BASIC Emulator Rules

## 1. Supported Language Subset
Parse line-numbered or unnumbered MELFA-BASIC programs supporting:
- **Pose definitions:** `P1 = (X, Y, Z, A, B, C)` (mm and degrees, Z-up Euler ZYX/RPY) and `P_CURR` readback.
- **Motion commands:**
  - `MOV <Pose>` (Joint-interpolated point-to-point motion)
  - `MVS <Pose>` (Linear Cartesian straight-line motion)
- **Speed & Timing:**
  - `SPD <value>` (linear TCP speed in mm/s)
  - `OVRD <1..100>` (global speed override percentage)
  - `DLY <seconds>` (non-blocking dwell timer)
- **Gripper & Control Flow:**
  - `HOPEN 1` / `HCLOSE 1` (updates end-effector gripper state)
  - Labels (`*LOOP`), `GOTO *LOOP`, and `FOR <var> = <start> TO <end>` / `NEXT`.

## 2. Motion Execution & Interpolation (`FixedUpdate`)
- Run the script executor as a state machine ticked inside Bevy's `FixedUpdate` schedule (`dt` fixed timestep), never tied to variable rendering FPS.
- **`MOV` Execution:** Call the TRAC-IK solver **once** at the start of the instruction to resolve target joint angles $q_{\text{target}}$ (picking the solution closest to current $q_{\text{start}}$). Interpolate joints smoothly from $q_{\text{start}}$ to $q_{\text{target}}$ using a trapezoidal velocity profile scaled by `OVRD`.
- **`MVS` Execution:** Interpolate Cartesian position linearly ($\vec{p}(s) = (1-s)\vec{p}_0 + s\vec{p}_1$) and orientation via quaternion `slerp` at each `FixedUpdate` step, solving TRAC-IK at every tick using the previous tick's $q$ as the seed. If IK fails mid-line (singularity or out-of-reach), halt execution and highlight the faulting line in the UI.