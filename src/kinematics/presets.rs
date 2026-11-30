//! Built-in industrial and educational manipulator presets in Z-up DH coordinates.

use serde::{Deserialize, Serialize};

use crate::kinematics::dh::{DhConvention, DhJoint, KinematicChain, TcpOffset};

/// Catalog of built-in serial manipulators.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum BuiltinPreset {
    #[default]
    Rv6s,
    Ur5,
    Puma560,
    Scara,
    Stanford,
    Spatial3Dof,
    Planar2Dof,
}

impl BuiltinPreset {
    pub const ALL: [Self; 7] = [
        Self::Rv6s,
        Self::Ur5,
        Self::Puma560,
        Self::Scara,
        Self::Stanford,
        Self::Spatial3Dof,
        Self::Planar2Dof,
    ];

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Rv6s => "Mitsubishi RV-6S (6-DOF)",
            Self::Ur5 => "Universal Robots UR5 (6-DOF)",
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
            Self::Rv6s => vec![
                0.0,
                0.0,
                90.0_f64.to_radians(),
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
                45.0_f64.to_radians(),
                -90.0_f64.to_radians(),
                0.0,
                45.0_f64.to_radians(),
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
            Self::Rv6s => (0.45, 1.8),
            Self::Ur5 => (0.35, 1.9),
            Self::Puma560 => (0.45, 2.0),
            Self::Scara => (0.25, 1.6),
            Self::Stanford => (0.35, 1.8),
            Self::Spatial3Dof => (0.50, 2.6),
            Self::Planar2Dof => (0.10, 2.8),
        }
    }

    pub fn build_chain(self) -> KinematicChain {
        match self {
            Self::Rv6s => KinematicChain {
                name: "Mitsubishi RV-6S".into(),
                description: "6-DOF industrial articulated arm with spherical wrist".into(),
                convention: DhConvention::Standard,
                joints: vec![
                    DhJoint::revolute_deg("J1 Waist", 0.0, 0.350, 0.085, -90.0, -170.0, 170.0),
                    DhJoint::revolute_deg("J2 Shoulder", -90.0, 0.0, 0.380, 0.0, -92.0, 135.0),
                    DhJoint::revolute_deg("J3 Elbow", -90.0, 0.0, 0.100, -90.0, -107.0, 166.0),
                    DhJoint::revolute_deg("J4 Forearm Roll", 0.0, 0.425, 0.0, 90.0, -160.0, 160.0),
                    DhJoint::revolute_deg("J5 Wrist Pitch", 0.0, 0.0, 0.0, -90.0, -120.0, 120.0),
                    DhJoint::revolute_deg("J6 Tool Flange", 0.0, 0.085, 0.0, 0.0, -360.0, 360.0),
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
}
