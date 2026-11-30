---
name: bevy-robotics-and-cad
description: Enforces Z-up robotics to Y-up Bevy coordinate conversion, hierarchical joint entity transforms, and cross-platform STL/GLB CAD mesh uploading with local offset calibration. Use whenever editing Bevy 3D scene setup, robot entities, gizmos, or mesh loaders.
---

# Bevy Robotics Scene & CAD Loader Rules

## 1. Coordinate System Isolation (Z-Up vs. Y-Up)
- Industrial robotics, DH frames, and MELFA coordinates are strictly **right-handed Z-up**.
- Bevy rendering is **right-handed Y-up**.
- **Rule:** Keep 100% of `nalgebra` kinematics, DH matrices, IK targets, and UI XYZ/RPY displays in **Z-up**. Apply a single `-90°` X-axis rotation (`Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)`) on the root `RobotBase` entity so the entire robot renders upright on Bevy's XZ ground plane.

## 2. Kinematic Entity Hierarchy
- Spawn each link $i$ as a child entity of link $i-1$ so Bevy's `Transform` -> `GlobalTransform` propagation mirrors the forward kinematics chain.
- Give every link two child nodes:
  1. `JointFrameVisual`: Coordinate axes gizmo (`X=Red, Y=Green, Z=Blue`) and default procedural link cylinder/capsule (visible even before any CAD mesh is uploaded).
  2. `CadMeshContainer`: Holds the user-uploaded `.stl` or `.glb` mesh with an editable local calibration `Transform` (`offset_xyz` in meters, `offset_rpy` in degrees) so users can align misaligned CAD origins to the DH frame.

## 3. Cross-Platform CAD File Uploading
- Use `rfd::AsyncFileDialog` (never blocking `std::fs` dialogs) so file selection works identically on desktop and browser WASM.
- Parse `.stl` bytes in memory using `stl_io` and convert triangles + flat/smooth normals into a Bevy `Mesh` (`PrimitiveTopology::TriangleList`).
- Support `.glb` / `.gltf` uploads from raw bytes via Bevy's asset loader.