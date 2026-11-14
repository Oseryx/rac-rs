# Implementation Plan: Dead Simple Denavit-Hartenberg (DH) Robot Visualizer

## Overview
A lightweight, dead-simple Python application that takes a list of Denavit-Hartenberg (DH) parameters (representing any serial robotic arm), computes forward kinematics, and renders an interactive 3D visualization. The interface features real-time sliders for adjusting joint parameters (joint angles $\theta_i$, link offsets $d_i$, link lengths $a_i$, link twists $\alpha_i$), coordinate frames at each joint, and 3D camera controls (orbit/zoom/pan).

## Architecture Decisions
- **Kinematics Engine**: Implement Standard Denavit-Hartenberg transformation matrices ($T = R_z(\theta) \cdot T_z(d) \cdot T_x(a) \cdot R_x(\alpha)$) to compute global transformations $T_0^i$ for each link. Extract joint coordinates and orientation axes $(x, y, z)$.
- **GUI & 3D Visualization**: Use `matplotlib` 3D (`mplot3d`) with built-in interactive widgets (`matplotlib.widgets.Slider`). This guarantees native mouse 3D rotation, panning, and zooming without requiring heavyweight external game engines or complex GUI event loop boilerplate.
- **Pure Math / NumPy Fallback**: Implement matrix operations cleanly with `numpy` (and provide a pure-Python fallback if desired) to ensure fast real-time 60fps slider updates.
- **Flexible DH Parameter Input**: Support defining arms via Python list of dicts/tuples, CLI args, or JSON, along with standard presets (e.g. 2-DOF planar arm, 3-DOF RRR arm, 6-DOF industrial arm like PUMA 560 / UR5).
- **Environment & Execution**: Provide a standard `requirements.txt` and a simple launcher script (`run.py` or `python dh_visualizer.py`) that sets up dependencies seamlessly.

## Task List

### Phase 1: Foundation & Kinematics Core
- [x] Task 1: Kinematics Engine and DH Parameter Specification
- [x] Task 2: Standard Robot Arm Presets & Input Formats

### Checkpoint: Foundation
- [x] Forward kinematics verified with analytical test cases (known arm configurations).

### Phase 2: 3D Visualization & Interactive GUI
- [x] Task 3: Interactive 3D Plotting & Coordinate Frames
- [x] Task 4: Dynamic Joint Sliders & Real-Time Parameter Adjustment

### Checkpoint: Core Features
- [x] Visualizer window opens, displays arm structure with links and coordinate frames, and sliders smoothly manipulate joints in 3D.

### Phase 3: Presets, CLI, and User Experience Polish
- [x] Task 5: Robot Selection, Presets (Planar, 3-DOF, 6-DOF), and Launcher Entrypoint
- [x] Task 6: Documentation and Quickstart Guide

### Checkpoint: Complete
- [x] All acceptance criteria met, standalone single-command execution tested.

## Risks and Mitigations
| Risk | Impact | Mitigation |
|------|--------|------------|
| System Python 3.14 lacks pre-installed `numpy` / `matplotlib` | High | Provide a self-configuring virtualenv setup (`setup.sh` / `run.sh` / clear instructions) or automatic venv launcher. |
| DH convention confusion (Standard vs. Modified Craig) | Medium | Use Standard DH by default with clear parameter definitions ($a, \alpha, d, \theta$), and document parameter ordering explicitly. |
| Slider latency during continuous mouse drag | Low | Optimize plot updates by modifying existing Line3D data points (`set_data_3d`) instead of redrawing the entire axes canvas. |

## Open Questions
- None blocking. Plan defaults to Standard DH with sliders for $\theta$ (revolute) and optional toggles for prismatic ($d$) joints.
