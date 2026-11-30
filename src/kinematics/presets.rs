//! Built-in industrial and educational manipulator presets in Z-up DH coordinates.

use nalgebra::{Isometry3, Translation3, UnitQuaternion};
use serde::{Deserialize, Serialize};

use crate::cad_loader::CadCalibration;
use crate::kinematics::dh::{DhConvention, DhJoint, KinematicChain, TcpOffset};

/// Bundled CAD mesh specification for a single link (`0 = Base`, `1..=N = Links`).
#[derive(Clone)]
pub struct BundledLinkMesh {
    pub file_name: &'static str,
    pub bytes: &'static [u8],
    pub calibration: CadCalibration,
    pub color_srgb: [f32; 3],
}

/// Catalog of built-in serial manipulators.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum BuiltinPreset {
    #[default]
    Rv4fl,
    Ur5,
    Puma560,
    Scara,
    Stanford,
    Spatial3Dof,
    Planar2Dof,
}

impl BuiltinPreset {
    pub const ALL: [Self; 7] = [
        Self::Rv4fl,
        Self::Ur5,
        Self::Puma560,
        Self::Scara,
        Self::Stanford,
        Self::Spatial3Dof,
        Self::Planar2Dof,
    ];

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Rv4fl => "Mitsubishi MELFA RV-4FL (6-DOF CAD)",
            Self::Ur5 => "Universal Robots UR5 (6-DOF CAD)",
            Self::Puma560 => "Unimation PUMA 560 (6-DOF)",
            Self::Scara => "SCARA Manipulator (4-DOF RRPR)",
            Self::Stanford => "Stanford Arm (6-DOF RRPRRR)",
            Self::Spatial3Dof => "Anthropomorphic Arm (3-DOF)",
            Self::Planar2Dof => "Planar Arm (2-DOF)",
        }
    }

    /// Default home joint configuration (`radians` / `meters`) avoiding wrist singularities on startup.
    pub fn home_joints(self) -> Vec<f64> {
        match self {
            Self::Rv4fl => vec![
                0.0,
                15.0_f64.to_radians(),
                75.0_f64.to_radians(),
                0.0,
                45.0_f64.to_radians(),
                0.0,
            ],
            Self::Ur5 => vec![
                0.0,
                -90.0_f64.to_radians(),
                90.0_f64.to_radians(),
                -90.0_f64.to_radians(),
                -90.0_f64.to_radians(),
                0.0,
            ],
            Self::Puma560 => vec![
                0.0,
                -25.0_f64.to_radians(),
                25.0_f64.to_radians(),
                0.0,
                35.0_f64.to_radians(),
                0.0,
            ],
            Self::Scara => vec![25.0_f64.to_radians(), -45.0_f64.to_radians(), 0.12, 0.0],
            Self::Stanford => vec![0.0, -45.0_f64.to_radians(), 0.35, 0.0, 45.0_f64.to_radians(), 0.0],
            Self::Spatial3Dof => vec![0.0, 35.0_f64.to_radians(), -55.0_f64.to_radians()],
            Self::Planar2Dof => vec![30.0_f64.to_radians(), -45.0_f64.to_radians()],
        }
    }

    /// Recommended orbit camera `(focus_height_m, radius_m)` for framing this manipulator.
    pub fn camera_framing(self) -> (f32, f32) {
        match self {
            Self::Rv4fl => (0.45, 1.65),
            Self::Ur5 => (0.35, 1.85),
            Self::Puma560 => (0.45, 2.0),
            Self::Scara => (0.25, 1.6),
            Self::Stanford => (0.35, 1.8),
            Self::Spatial3Dof => (0.50, 2.6),
            Self::Planar2Dof => (0.10, 2.8),
        }
    }

    pub fn build_chain(self) -> KinematicChain {
        match self {
            Self::Rv4fl => KinematicChain {
                name: "Mitsubishi MELFA RV-4FL".into(),
                description: "6-DOF Mitsubishi industrial articulated arm matching official RV-4FL URDF".into(),
                convention: DhConvention::Standard,
                joints: vec![
                    DhJoint::revolute_deg("J1 Waist", 0.0, 0.350, 0.0, -90.0, -240.0, 240.0),
                    DhJoint::revolute_deg("J2 Shoulder", -90.0, 0.0, 0.310, 0.0, -110.0, 130.0),
                    DhJoint::revolute_deg("J3 Elbow", -90.0, 0.0, 0.050, -90.0, 0.0, 162.0),
                    DhJoint::revolute_deg("J4 Forearm Roll", 180.0, 0.335, 0.0, -90.0, -200.0, 200.0),
                    DhJoint::revolute_deg("J5 Wrist Pitch", 0.0, 0.0, 0.0, 90.0, -120.0, 120.0),
                    DhJoint::revolute_deg("J6 Tool Flange", 0.0, 0.125, 0.0, 0.0, -360.0, 360.0),
                ],
                tcp_offset: TcpOffset::default(),
            },
            Self::Ur5 => KinematicChain {
                name: "Universal Robots UR5".into(),
                description: "6-DOF collaborative manipulator (Standard DH)".into(),
                convention: DhConvention::Standard,
                joints: vec![
                    DhJoint::revolute_deg("J1 Base", 0.0, 0.089_159, 0.0, 90.0, -360.0, 360.0),
                    DhJoint::revolute_deg("J2 Shoulder", 0.0, 0.0, -0.425, 0.0, -360.0, 360.0),
                    DhJoint::revolute_deg("J3 Elbow", 0.0, 0.0, -0.392_25, 0.0, -360.0, 360.0),
                    DhJoint::revolute_deg("J4 Wrist 1", 0.0, 0.109_15, 0.0, 90.0, -360.0, 360.0),
                    DhJoint::revolute_deg("J5 Wrist 2", 0.0, 0.094_65, 0.0, -90.0, -360.0, 360.0),
                    DhJoint::revolute_deg("J6 Wrist 3", 0.0, 0.082_3, 0.0, 0.0, -360.0, 360.0),
                ],
                tcp_offset: TcpOffset::default(),
            },
            Self::Puma560 => KinematicChain {
                name: "Unimation PUMA 560".into(),
                description: "Classic 6-DOF industrial manipulator with shoulder/elbow offset".into(),
                convention: DhConvention::Standard,
                joints: vec![
                    DhJoint::revolute_deg("J1 Waist", 0.0, 0.6718, 0.0, 90.0, -160.0, 160.0),
                    DhJoint::revolute_deg("J2 Shoulder", 0.0, 0.0, 0.4318, 0.0, -225.0, 45.0),
                    DhJoint::revolute_deg("J3 Elbow", 0.0, 0.150_05, 0.0203, -90.0, -45.0, 225.0),
                    DhJoint::revolute_deg("J4 Wrist 1", 0.0, 0.4318, 0.0, 90.0, -110.0, 170.0),
                    DhJoint::revolute_deg("J5 Wrist 2", 0.0, 0.0, 0.0, -90.0, -100.0, 100.0),
                    DhJoint::revolute_deg("J6 Flange", 0.0, 0.0565, 0.0, 0.0, -266.0, 266.0),
                ],
                tcp_offset: TcpOffset::default(),
            },
            Self::Scara => KinematicChain {
                name: "4-DOF SCARA".into(),
                description: "Selective Compliance Assembly Robot Arm (RRPR)".into(),
                convention: DhConvention::Standard,
                joints: vec![
                    DhJoint::revolute_deg("J1 Arm 1", 0.0, 0.40, 0.45, 0.0, -135.0, 135.0),
                    DhJoint::revolute_deg("J2 Arm 2", 0.0, 0.0, 0.35, 180.0, -150.0, 150.0),
                    DhJoint::prismatic_m("J3 Quill Z", 0.0, 0.05, 0.0, 0.0, 0.0, 0.30),
                    DhJoint::revolute_deg("J4 Tool Roll", 0.0, 0.0, 0.0, 0.0, -360.0, 360.0),
                ],
                tcp_offset: TcpOffset::default(),
            },
            Self::Stanford => KinematicChain {
                name: "Stanford Arm".into(),
                description: "6-DOF RRPRRR manipulator with prismatic boom and spherical wrist".into(),
                convention: DhConvention::Standard,
                joints: vec![
                    DhJoint::revolute_deg("J1 Waist", 0.0, 0.412, 0.0, -90.0, -170.0, 170.0),
                    DhJoint::revolute_deg("J2 Shoulder", 0.0, 0.154, 0.0, 90.0, -135.0, 135.0),
                    DhJoint::prismatic_m("J3 Boom", 0.0, 0.25, 0.0, 0.0, 0.0, 0.65),
                    DhJoint::revolute_deg("J4 Wrist Roll", 0.0, 0.0, 0.0, -90.0, -170.0, 170.0),
                    DhJoint::revolute_deg("J5 Wrist Pitch", 0.0, 0.0, 0.0, 90.0, -120.0, 120.0),
                    DhJoint::revolute_deg("J6 Wrist Yaw", 0.0, 0.10, 0.0, 0.0, -360.0, 360.0),
                ],
                tcp_offset: TcpOffset::default(),
            },
            Self::Spatial3Dof => KinematicChain {
                name: "3-DOF Spatial Arm".into(),
                description: "Waist-shoulder-elbow anthropomorphic manipulator".into(),
                convention: DhConvention::Standard,
                joints: vec![
                    DhJoint::revolute_deg("J1 Waist", 0.0, 0.45, 0.0, 90.0, -180.0, 180.0),
                    DhJoint::revolute_deg("J2 Shoulder", 0.0, 0.0, 0.75, 0.0, -120.0, 120.0),
                    DhJoint::revolute_deg("J3 Elbow", 0.0, 0.0, 0.65, 0.0, -150.0, 150.0),
                ],
                tcp_offset: TcpOffset::default(),
            },
            Self::Planar2Dof => KinematicChain {
                name: "2-DOF Planar Arm".into(),
                description: "Two-link horizontal RR manipulator in the Z=0 plane".into(),
                convention: DhConvention::Standard,
                joints: vec![
                    DhJoint::revolute_deg("J1 Shoulder", 0.0, 0.0, 0.80, 0.0, -180.0, 180.0),
                    DhJoint::revolute_deg("J2 Elbow", 0.0, 0.0, 0.65, 0.0, -180.0, 180.0),
                ],
                tcp_offset: TcpOffset::default(),
            },
        }
    }

    /// Returns bundled `.stl` link meshes and exact URDF-derived DH frame calibrations (`0..=dof`)
    /// when real CAD geometry is shipped under `assets/robots/`.
    pub fn bundled_cad_meshes(self) -> Option<Vec<BundledLinkMesh>> {
        match self {
            Self::Rv4fl => Some(rv4fl_bundled_meshes(&self.build_chain())),
            Self::Ur5 => Some(ur5_bundled_meshes(&self.build_chain())),
            _ => None,
        }
    }

    /// Returns a curated MELFA-BASIC V demo program tailored to this manipulator's workspace and DOF manifold.
    pub fn default_demo_program(self) -> &'static str {
        match self {
            Self::Rv4fl => include_str!("../../assets/robots/rv4fl/programs/pick_and_place.mb"),
            Self::Ur5 => include_str!("../../assets/robots/ur5/programs/palletizing.mb"),
            Self::Puma560 => {
                r#"' Unimation PUMA 560 — Precision Linear MVS Perimeter Trace
SERVO ON
OVRD 100
SPD 240
MOV P1
DLY 0.15
MVS P1 + (0, 80, 0, 0, 0, 0)
MVS P1 + (0, 80, -70, 0, 0, 0)
MVS P1 + (0, 0, -70, 0, 0, 0)
MVS P1
END
"#
            }
            Self::Scara => {
                r#"' 4-DOF SCARA — High-Speed Vertical Z-Quill Assembly Cycle
SERVO ON
OVRD 100
SPD 260
HOPEN 1
MOV P1
MVS P1 + (0, 0, -75, 0, 0, 0)   ' Plunge vertical Z-quill
HCLOSE 1
DLY 0.15
MVS P1                          ' Retract quill
MOV P2
MVS P2 + (0, 0, -75, 0, 0, 0)   ' Insert at station P2
HOPEN 1
DLY 0.15
MVS P2
END
"#
            }
            Self::Stanford => {
                r#"' 6-DOF Stanford Arm — Prismatic Boom & Spherical Wrist Cycle
SERVO ON
OVRD 100
SPD 230
HOPEN 1
MOV P1
DLY 0.15
MVS P1, -35
HCLOSE 1
DLY 0.15
MOV P2
HOPEN 1
DLY 0.15
MOV P3
END
"#
            }
            Self::Spatial3Dof => {
                r#"' 3-DOF Spatial Arm — Multi-Waypoint Joint-Interpolated Cycle
SERVO ON
OVRD 100
JOVRD 85
FOR M1 = 1 TO 2 STEP 1
    MOV P1
    DLY 0.12
    MOV P2
    HCLOSE 1
    DLY 0.12
    MOV P3
    HOPEN 1
NEXT M1
MOV P4
END
"#
            }
            Self::Planar2Dof => {
                r#"' 2-DOF Planar Arm — Horizontal Sweep & Gripper Cycle
SERVO ON
OVRD 100
JOVRD 90
HOPEN 1
MOV P1
DLY 0.12
HCLOSE 1
MOV P2
DLY 0.12
MOV P3
HOPEN 1
MOV P4
END
"#
            }
        }
    }
}

fn iso_xyz_rpy_rad(xyz: [f64; 3], rpy: [f64; 3]) -> Isometry3<f64> {
    Isometry3::from_parts(
        Translation3::new(xyz[0], xyz[1], xyz[2]),
        UnitQuaternion::from_euler_angles(rpy[0], rpy[1], rpy[2]),
    )
}

/// Computes exact per-link `CadCalibration` ($T_{\text{cal},i} = (T_{\text{dh},i}^0(0))^{-1} T_{\text{urdf\_mesh},i}^0(0)$)
/// aligning official `tork-a/melfa_robot` RV-4FL `.stl` meshes to our Standard DH frames.
fn rv4fl_bundled_meshes(chain: &KinematicChain) -> Vec<BundledLinkMesh> {
    use std::f64::consts::PI;

    let fk_zero = chain.forward_kinematics(&[0.0; 6]);

    // Official rv4fl.xacro joint origins (at q = 0) and visual mesh origins:
    let joint_origins = [
        iso_xyz_rpy_rad([0.0, 0.0, 0.350], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, 0.0, 0.310], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([-0.050, 0.0, 0.335], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, 0.0, 0.125], [0.0, 0.0, 0.0]),
    ];
    let visual_origins = [
        iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, PI]),
        iso_xyz_rpy_rad([0.0, 0.0, -0.350], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, 0.0, -0.350], [0.0, 0.0, PI]),
        iso_xyz_rpy_rad([0.0, 0.0, -0.660], [0.0, 0.0, PI]),
        iso_xyz_rpy_rad([-0.050, 0.0, -0.995], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([-0.050, 0.0, -0.995], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([-0.050, 0.0, -1.120], [0.0, 0.0, 0.0]),
    ];
    let files: [(&str, &[u8], [f32; 3]); 7] = [
        (
            "L0.stl",
            include_bytes!("../../assets/robots/rv4fl/meshes/L0.stl"),
            [0.24, 0.26, 0.30],
        ),
        (
            "L1.stl",
            include_bytes!("../../assets/robots/rv4fl/meshes/L1.stl"),
            [0.91, 0.92, 0.94],
        ),
        (
            "L2.stl",
            include_bytes!("../../assets/robots/rv4fl/meshes/L2.stl"),
            [0.91, 0.92, 0.94],
        ),
        (
            "L3.stl",
            include_bytes!("../../assets/robots/rv4fl/meshes/L3.stl"),
            [0.86, 0.88, 0.91],
        ),
        (
            "L4.stl",
            include_bytes!("../../assets/robots/rv4fl/meshes/L4.stl"),
            [0.91, 0.92, 0.94],
        ),
        (
            "L5.stl",
            include_bytes!("../../assets/robots/rv4fl/meshes/L5.stl"),
            [0.78, 0.81, 0.85],
        ),
        (
            "L6.stl",
            include_bytes!("../../assets/robots/rv4fl/meshes/L6.stl"),
            [0.22, 0.24, 0.28],
        ),
    ];

    let mut urdf_link = Isometry3::identity();
    let mut out = Vec::with_capacity(7);

    for i in 0..7 {
        if i > 0 {
            urdf_link *= joint_origins[i - 1];
        }
        let urdf_mesh_in_base = urdf_link * visual_origins[i];
        let dh_frame_in_base = fk_zero.base_transforms[i];
        let t_cal = dh_frame_in_base.inverse() * urdf_mesh_in_base;

        out.push(BundledLinkMesh {
            file_name: files[i].0,
            bytes: files[i].1,
            calibration: CadCalibration::from_isometry(&t_cal, 1.0),
            color_srgb: files[i].2,
        });
    }

    out
}

/// Computes exact per-link `CadCalibration` aligning official `Universal_Robots_ROS2_Description`
/// UR5 `.stl` meshes (`default_kinematics.yaml` + `visual_parameters.yaml`) to our Standard DH frames.
fn ur5_bundled_meshes(chain: &KinematicChain) -> Vec<BundledLinkMesh> {
    use std::f64::consts::{FRAC_PI_2, PI};

    let fk_zero = chain.forward_kinematics(&[0.0; 6]);

    let joint_origins = [
        iso_xyz_rpy_rad([0.0, 0.0, 0.089_159], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, 0.0, 0.0], [FRAC_PI_2, 0.0, 0.0]),
        iso_xyz_rpy_rad([-0.425, 0.0, 0.0], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([-0.392_25, 0.0, 0.109_15], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, -0.094_65, 0.0], [FRAC_PI_2, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, 0.082_3, 0.0], [FRAC_PI_2, PI, PI]),
    ];
    let visual_origins = [
        iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, PI]),
        iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, PI]),
        iso_xyz_rpy_rad([0.0, 0.0, 0.135_85], [FRAC_PI_2, 0.0, -FRAC_PI_2]),
        iso_xyz_rpy_rad([0.0, 0.0, 0.016_5], [FRAC_PI_2, 0.0, -FRAC_PI_2]),
        iso_xyz_rpy_rad([0.0, 0.0, -0.093], [FRAC_PI_2, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, 0.0, -0.095], [0.0, 0.0, 0.0]),
        iso_xyz_rpy_rad([0.0, 0.0, -0.081_8], [FRAC_PI_2, 0.0, 0.0]),
    ];
    let ur_silver = [0.79, 0.81, 0.84];
    let ur_blue = [0.34, 0.66, 0.88];
    let files: [(&str, &[u8], [f32; 3]); 7] = [
        (
            "base.stl",
            include_bytes!("../../assets/robots/ur5/meshes/base.stl"),
            [0.28, 0.30, 0.34],
        ),
        (
            "shoulder.stl",
            include_bytes!("../../assets/robots/ur5/meshes/shoulder.stl"),
            ur_blue,
        ),
        (
            "upperarm.stl",
            include_bytes!("../../assets/robots/ur5/meshes/upperarm.stl"),
            ur_silver,
        ),
        (
            "forearm.stl",
            include_bytes!("../../assets/robots/ur5/meshes/forearm.stl"),
            ur_silver,
        ),
        (
            "wrist1.stl",
            include_bytes!("../../assets/robots/ur5/meshes/wrist1.stl"),
            ur_blue,
        ),
        (
            "wrist2.stl",
            include_bytes!("../../assets/robots/ur5/meshes/wrist2.stl"),
            ur_blue,
        ),
        (
            "wrist3.stl",
            include_bytes!("../../assets/robots/ur5/meshes/wrist3.stl"),
            ur_silver,
        ),
    ];

    let mut urdf_link = Isometry3::identity();
    let mut out = Vec::with_capacity(7);

    for i in 0..7 {
        if i > 0 {
            urdf_link *= joint_origins[i - 1];
        }
        let urdf_mesh_in_base = urdf_link * visual_origins[i];
        let dh_frame_in_base = fk_zero.base_transforms[i];
        let t_cal = dh_frame_in_base.inverse() * urdf_mesh_in_base;

        out.push(BundledLinkMesh {
            file_name: files[i].0,
            bytes: files[i].1,
            calibration: CadCalibration::from_isometry(&t_cal, 1.0),
            color_srgb: files[i].2,
        });
    }

    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Vector3;

    #[test]
    fn rv4fl_dh_plus_calibration_matches_official_urdf_across_arbitrary_joint_angles() {
        use std::f64::consts::PI;

        let chain = BuiltinPreset::Rv4fl.build_chain();
        let bundled = BuiltinPreset::Rv4fl.bundled_cad_meshes().unwrap();
        let q = [0.45, -0.38, 0.92, -1.15, 0.64, -1.35];
        let fk = chain.forward_kinematics(&q);

        let joint_origins = [
            (iso_xyz_rpy_rad([0.0, 0.0, 0.350], [0.0, 0.0, 0.0]), Vector3::z_axis()),
            (iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]), Vector3::y_axis()),
            (iso_xyz_rpy_rad([0.0, 0.0, 0.310], [0.0, 0.0, 0.0]), Vector3::y_axis()),
            (iso_xyz_rpy_rad([-0.050, 0.0, 0.335], [0.0, 0.0, 0.0]), Vector3::z_axis()),
            (iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]), Vector3::y_axis()),
            (iso_xyz_rpy_rad([0.0, 0.0, 0.125], [0.0, 0.0, 0.0]), Vector3::z_axis()),
        ];
        let visual_origins = [
            iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, PI]),
            iso_xyz_rpy_rad([0.0, 0.0, -0.350], [0.0, 0.0, 0.0]),
            iso_xyz_rpy_rad([0.0, 0.0, -0.350], [0.0, 0.0, PI]),
            iso_xyz_rpy_rad([0.0, 0.0, -0.660], [0.0, 0.0, PI]),
            iso_xyz_rpy_rad([-0.050, 0.0, -0.995], [0.0, 0.0, 0.0]),
            iso_xyz_rpy_rad([-0.050, 0.0, -0.995], [0.0, 0.0, 0.0]),
            iso_xyz_rpy_rad([-0.050, 0.0, -1.120], [0.0, 0.0, 0.0]),
        ];

        let mut urdf_link = Isometry3::identity();
        for i in 0..7 {
            if i > 0 {
                let (origin, axis) = joint_origins[i - 1];
                urdf_link = urdf_link * origin * Isometry3::from_parts(
                    Translation3::identity(),
                    UnitQuaternion::from_axis_angle(&axis, q[i - 1]),
                );
            }
            let expected_mesh_pose = urdf_link * visual_origins[i];
            let actual_mesh_pose = fk.base_transforms[i] * bundled[i].calibration.to_isometry();

            let pos_err = (expected_mesh_pose.translation.vector - actual_mesh_pose.translation.vector).norm();
            let rot_err = (expected_mesh_pose.rotation.inverse() * actual_mesh_pose.rotation).angle();
            assert!(pos_err < 1e-10, "RV-4FL link {i} position mismatch at q: {pos_err:.3e}");
            assert!(rot_err < 1e-10, "RV-4FL link {i} rotation mismatch at q: {rot_err:.3e}");
        }
    }

    #[test]
    fn ur5_dh_plus_calibration_matches_official_urdf_across_arbitrary_joint_angles() {
        use std::f64::consts::{FRAC_PI_2, PI};

        let chain = BuiltinPreset::Ur5.build_chain();
        let bundled = BuiltinPreset::Ur5.bundled_cad_meshes().unwrap();
        let q = [-0.55, -1.20, 1.45, -0.80, 1.10, -2.10];
        let fk = chain.forward_kinematics(&q);

        let joint_origins = [
            iso_xyz_rpy_rad([0.0, 0.0, 0.089_159], [0.0, 0.0, 0.0]),
            iso_xyz_rpy_rad([0.0, 0.0, 0.0], [FRAC_PI_2, 0.0, 0.0]),
            iso_xyz_rpy_rad([-0.425, 0.0, 0.0], [0.0, 0.0, 0.0]),
            iso_xyz_rpy_rad([-0.392_25, 0.0, 0.109_15], [0.0, 0.0, 0.0]),
            iso_xyz_rpy_rad([0.0, -0.094_65, 0.0], [FRAC_PI_2, 0.0, 0.0]),
            iso_xyz_rpy_rad([0.0, 0.082_3, 0.0], [FRAC_PI_2, PI, PI]),
        ];
        let visual_origins = [
            iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, PI]),
            iso_xyz_rpy_rad([0.0, 0.0, 0.0], [0.0, 0.0, PI]),
            iso_xyz_rpy_rad([0.0, 0.0, 0.135_85], [FRAC_PI_2, 0.0, -FRAC_PI_2]),
            iso_xyz_rpy_rad([0.0, 0.0, 0.016_5], [FRAC_PI_2, 0.0, -FRAC_PI_2]),
            iso_xyz_rpy_rad([0.0, 0.0, -0.093], [FRAC_PI_2, 0.0, 0.0]),
            iso_xyz_rpy_rad([0.0, 0.0, -0.095], [0.0, 0.0, 0.0]),
            iso_xyz_rpy_rad([0.0, 0.0, -0.081_8], [FRAC_PI_2, 0.0, 0.0]),
        ];

        let mut urdf_link = Isometry3::identity();
        for i in 0..7 {
            if i > 0 {
                urdf_link = urdf_link * joint_origins[i - 1] * Isometry3::from_parts(
                    Translation3::identity(),
                    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), q[i - 1]),
                );
            }
            let expected_mesh_pose = urdf_link * visual_origins[i];
            let actual_mesh_pose = fk.base_transforms[i] * bundled[i].calibration.to_isometry();

            let pos_err = (expected_mesh_pose.translation.vector - actual_mesh_pose.translation.vector).norm();
            let rot_err = (expected_mesh_pose.rotation.inverse() * actual_mesh_pose.rotation).angle();
            assert!(pos_err < 1e-10, "UR5 link {i} position mismatch at q: {pos_err:.3e}");
            assert!(rot_err < 1e-10, "UR5 link {i} rotation mismatch at q: {rot_err:.3e}");
        }
    }
}
