//! Standard and Modified (Craig) Denavit-Hartenberg forward kinematics in right-handed Z-up space.
//!
//! All internal lengths are in **meters** (`f64`) and all angles are in **radians** (`f64`).
//! Conversions to UI/MELFA units (`mm` and `degrees`, extrinsic XYZ / intrinsic ZYX Euler RPY)
//! are provided via [`CartesianPose`].

use nalgebra::{Isometry3, Matrix4, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

/// Denavit-Hartenberg frame attachment convention for an entire serial chain.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum DhConvention {
    /// Classic Denavit-Hartenberg:
    /// $T_i^{i-1} = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)$,
    /// where joint $i$ actuates along/about $\hat{z}_{i-1}$.
    #[default]
    Standard,
    /// Craig's Modified Denavit-Hartenberg:
    /// $T_i^{i-1} = R_x(\alpha_{i-1})\,T_x(a_{i-1})\,R_z(\theta_i)\,T_z(d_i)$,
    /// where row $i$ stores $(a_{i-1}, \alpha_{i-1})$ and joint $i$ actuates along/about $\hat{z}_i$.
    Modified,
}

impl DhConvention {
    pub fn label(self) -> &'static str {
        match self {
            Self::Standard => "Standard DH",
            Self::Modified => "Modified DH (Craig)",
        }
    }
}

/// Actuation mode of a single serial joint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum JointType {
    /// Rotates about the active $Z$ axis: $\theta_i = \theta_{i,0} + q_i$ (`q` in radians).
    #[default]
    Revolute,
    /// Translates along the active $Z$ axis: $d_i = d_{i,0} + q_i$ (`q` in meters).
    Prismatic,
}

impl JointType {
    pub fn short_label(self) -> &'static str {
        match self {
            Self::Revolute => "Revolute",
            Self::Prismatic => "Prismatic",
        }
    }
}

/// Parameters and hard travel bounds for a single DH link/joint row.
///
/// Under [`DhConvention::Standard`], `(a_m, alpha_rad)` represent $(a_i, \alpha_i)$.
/// Under [`DhConvention::Modified`], `(a_m, alpha_rad)` represent $(a_{i-1}, \alpha_{i-1})$.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DhJoint {
    pub name: String,
    pub joint_type: JointType,
    pub theta_offset_rad: f64,
    pub d_offset_m: f64,
    pub a_m: f64,
    pub alpha_rad: f64,
    pub q_min: f64,
    pub q_max: f64,
}

impl DhJoint {
    /// Construct a revolute joint with angular parameters specified in degrees and linear offsets in meters.
    pub fn revolute_deg(
        name: impl Into<String>,
        theta_deg: f64,
        d_m: f64,
        a_m: f64,
        alpha_deg: f64,
        min_deg: f64,
        max_deg: f64,
    ) -> Self {
        let (lo, hi) = if min_deg <= max_deg {
            (min_deg, max_deg)
        } else {
            (max_deg, min_deg)
        };
        Self {
            name: name.into(),
            joint_type: JointType::Revolute,
            theta_offset_rad: theta_deg.to_radians(),
            d_offset_m: d_m,
            a_m,
            alpha_rad: alpha_deg.to_radians(),
            q_min: lo.to_radians(),
            q_max: hi.to_radians(),
        }
    }

    /// Construct a prismatic joint with angular parameters in degrees and linear offsets/bounds in meters.
    pub fn prismatic_m(
        name: impl Into<String>,
        theta_deg: f64,
        d_m: f64,
        a_m: f64,
        alpha_deg: f64,
        min_m: f64,
        max_m: f64,
    ) -> Self {
        let (lo, hi) = if min_m <= max_m {
            (min_m, max_m)
        } else {
            (max_m, min_m)
        };
        Self {
            name: name.into(),
            joint_type: JointType::Prismatic,
            theta_offset_rad: theta_deg.to_radians(),
            d_offset_m: d_m,
            a_m,
            alpha_rad: alpha_deg.to_radians(),
            q_min: lo,
            q_max: hi,
        }
    }

    /// Clamps a joint coordinate `q` (radians or meters) into `[q_min, q_max]`.
    #[inline]
    pub fn clamp_q(&self, q: f64) -> f64 {
        let (lo, hi) = if self.q_min <= self.q_max {
            (self.q_min, self.q_max)
        } else {
            (self.q_max, self.q_min)
        };
        q.clamp(lo, hi)
    }

    /// Switches joint actuation type and assigns sensible default travel bounds for the new unit domain.
    pub fn switch_joint_type(&mut self, new_type: JointType) -> f64 {
        if self.joint_type == new_type {
            return 0.0;
        }
        self.joint_type = new_type;
        match new_type {
            JointType::Revolute => {
                self.q_min = -std::f64::consts::PI;
                self.q_max = std::f64::consts::PI;
                0.0
            }
            JointType::Prismatic => {
                self.q_min = 0.0;
                self.q_max = 0.4;
                0.0
            }
        }
    }

    /// Computes relative link transform $T_i^{i-1}(q_i)$ after clamping `q` to `[q_min, q_max]`.
    pub fn local_transform(&self, convention: DhConvention, q: f64) -> Isometry3<f64> {
        let q_clamped = self.clamp_q(q);
        let (theta, d) = match self.joint_type {
            JointType::Revolute => (self.theta_offset_rad + q_clamped, self.d_offset_m),
            JointType::Prismatic => (self.theta_offset_rad, self.d_offset_m + q_clamped),
        };

        let rz = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), theta);
        let rx = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), self.alpha_rad);

        match convention {
            DhConvention::Standard => {
                // T_i^{i-1} = R_z(theta) * T_z(d) * T_x(a) * R_x(alpha)
                let (st, ct) = theta.sin_cos();
                let trans = Translation3::new(self.a_m * ct, self.a_m * st, d);
                Isometry3::from_parts(trans, rz * rx)
            }
            DhConvention::Modified => {
                // T_i^{i-1} = R_x(alpha_{i-1}) * T_x(a_{i-1}) * R_z(theta) * T_z(d)
                let (sa, ca) = self.alpha_rad.sin_cos();
                let trans = Translation3::new(self.a_m, -d * sa, d * ca);
                Isometry3::from_parts(trans, rx * rz)
            }
        }
    }
}

/// Fixed Tool Center Point (end-effector tip) offset $T_{\text{tcp}}^n$ relative to the final DH frame $F_n$.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TcpOffset {
    pub xyz_m: [f64; 3],
    /// Extrinsic XYZ (intrinsic ZYX) Roll-Pitch-Yaw in radians: $R = R_z(\text{yaw})\,R_y(\text{pitch})\,R_x(\text{roll})$.
    pub rpy_rad: [f64; 3],
}

impl Default for TcpOffset {
    fn default() -> Self {
        Self {
            xyz_m: [0.0, 0.0, 0.0],
            rpy_rad: [0.0, 0.0, 0.0],
        }
    }
}

impl TcpOffset {
    pub fn to_isometry(self) -> Isometry3<f64> {
        let trans = Translation3::new(self.xyz_m[0], self.xyz_m[1], self.xyz_m[2]);
        let rot = UnitQuaternion::from_euler_angles(
            self.rpy_rad[0],
            self.rpy_rad[1],
            self.rpy_rad[2],
        );
        Isometry3::from_parts(trans, rot)
    }
}

/// Z-up Cartesian pose in human/MELFA units (`mm` and `degrees`, extrinsic XYZ / intrinsic ZYX RPY).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CartesianPose {
    pub xyz_mm: [f64; 3],
    /// `[A (Roll about X), B (Pitch about Y), C (Yaw about Z)]` in degrees.
    pub abc_deg: [f64; 3],
}

impl CartesianPose {
    pub fn from_isometry(iso: &Isometry3<f64>) -> Self {
        let t = iso.translation.vector;
        let (roll, pitch, yaw) = iso.rotation.euler_angles();
        Self {
            xyz_mm: [t.x * 1_000.0, t.y * 1_000.0, t.z * 1_000.0],
            abc_deg: [roll.to_degrees(), pitch.to_degrees(), yaw.to_degrees()],
        }
    }

    pub fn to_isometry(&self) -> Isometry3<f64> {
        let trans = Translation3::new(
            self.xyz_mm[0] * 1e-3,
            self.xyz_mm[1] * 1e-3,
            self.xyz_mm[2] * 1e-3,
        );
        let rot = UnitQuaternion::from_euler_angles(
            self.abc_deg[0].to_radians(),
            self.abc_deg[1].to_radians(),
            self.abc_deg[2].to_radians(),
        );
        Isometry3::from_parts(trans, rot)
    }
}

/// Complete forward-kinematics snapshot of an $N$-DOF serial chain.
#[derive(Debug, Clone)]
pub struct FkChainResult {
    /// Clamped joint coordinates used to evaluate this snapshot.
    pub clamped_q: Vec<f64>,
    /// Parent-relative transforms $[T_1^0, T_2^1, \dots, T_n^{n-1}]$ of length $N$.
    pub local_transforms: Vec<Isometry3<f64>>,
    /// Base-frame cumulative transforms $[T_0^0 = I, T_1^0, \dots, T_n^0]$ of length $N + 1$.
    pub base_transforms: Vec<Isometry3<f64>>,
    /// Final Tool Center Point pose $T_{\text{tcp}}^0 = T_n^0 \cdot T_{\text{tcp}}^n$ in Base Frame $F_0$.
    pub tcp_transform: Isometry3<f64>,
}

/// Complete kinematic definition of a serial manipulator.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KinematicChain {
    pub name: String,
    pub description: String,
    pub convention: DhConvention,
    pub joints: Vec<DhJoint>,
    pub tcp_offset: TcpOffset,
}

impl KinematicChain {
    pub fn dof(&self) -> usize {
        self.joints.len()
    }

    /// Clamps every entry of `q` into the corresponding joint's `[q_min, q_max]`, padding missing entries with `0.0`.
    pub fn clamp_joints(&self, q: &[f64]) -> Vec<f64> {
        self.joints
            .iter()
            .enumerate()
            .map(|(i, joint)| joint.clamp_q(q.get(i).copied().unwrap_or(0.0)))
            .collect()
    }

    /// Evaluates forward kinematics across all joints and appends `tcp_offset`.
    pub fn forward_kinematics(&self, q: &[f64]) -> FkChainResult {
        let clamped_q = self.clamp_joints(q);
        let dof = self.joints.len();

        let mut local_transforms = Vec::with_capacity(dof);
        let mut base_transforms = Vec::with_capacity(dof + 1);
        let mut current = Isometry3::identity();
        base_transforms.push(current);

        for (joint, &qi) in self.joints.iter().zip(clamped_q.iter()) {
            let local = joint.local_transform(self.convention, qi);
            current *= local;
            local_transforms.push(local);
            base_transforms.push(current);
        }

        let tcp_transform = current * self.tcp_offset.to_isometry();

        FkChainResult {
            clamped_q,
            local_transforms,
            base_transforms,
            tcp_transform,
        }
    }
}

/// Builds the exact closed-form $4 \times 4$ Standard DH matrix for test/reference comparison.
pub fn standard_dh_matrix(theta: f64, d: f64, a: f64, alpha: f64) -> Matrix4<f64> {
    let (st, ct) = theta.sin_cos();
    let (sa, ca) = alpha.sin_cos();
    Matrix4::new(
        ct, -st * ca, st * sa, a * ct,
        st, ct * ca, -ct * sa, a * st,
        0.0, sa, ca, d,
        0.0, 0.0, 0.0, 1.0,
    )
}

/// Builds the exact closed-form $4 \times 4$ Modified (Craig) DH matrix for test/reference comparison.
pub fn modified_dh_matrix(theta: f64, d: f64, a_prev: f64, alpha_prev: f64) -> Matrix4<f64> {
    let (st, ct) = theta.sin_cos();
    let (sa, ca) = alpha_prev.sin_cos();
    Matrix4::new(
        ct, -st, 0.0, a_prev,
        st * ca, ct * ca, -sa, -d * sa,
        st * sa, ct * sa, ca, d * ca,
        0.0, 0.0, 0.0, 1.0,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn standard_and_modified_local_transforms_match_closed_form_matrices() {
        let j = DhJoint::revolute_deg("J1", 15.0, 0.35, 0.42, -65.0, -180.0, 180.0);
        let q = 0.48;

        let iso_std = j.local_transform(DhConvention::Standard, q);
        let expected_std = standard_dh_matrix(j.theta_offset_rad + q, j.d_offset_m, j.a_m, j.alpha_rad);
        assert!((iso_std.to_homogeneous() - expected_std).amax() < 1e-14);

        let iso_mod = j.local_transform(DhConvention::Modified, q);
        let expected_mod = modified_dh_matrix(j.theta_offset_rad + q, j.d_offset_m, j.a_m, j.alpha_rad);
        assert!((iso_mod.to_homogeneous() - expected_mod).amax() < 1e-14);
    }

    #[test]
    fn two_dof_planar_arm_reaches_expected_analytical_tip() {
        let chain = KinematicChain {
            name: "2-DOF Planar".into(),
            description: String::new(),
            convention: DhConvention::Standard,
            joints: vec![
                DhJoint::revolute_deg("J1", 0.0, 0.0, 1.0, 0.0, -180.0, 180.0),
                DhJoint::revolute_deg("J2", 0.0, 0.0, 0.8, 0.0, -180.0, 180.0),
            ],
            tcp_offset: TcpOffset::default(),
        };

        // At q = [90°, -90°], link 1 points +Y (1.0 m) and link 2 points +X (0.8 m).
        let fk = chain.forward_kinematics(&[FRAC_PI_2, -FRAC_PI_2]);
        let p = fk.tcp_transform.translation.vector;
        assert!((p - Vector3::new(0.8, 1.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn prismatic_and_revolute_joints_clamp_to_configured_limits() {
        let chain = KinematicChain {
            name: "SCARA Clamp Test".into(),
            description: String::new(),
            convention: DhConvention::Standard,
            joints: vec![
                DhJoint::revolute_deg("Shoulder", 0.0, 0.4, 0.5, 0.0, -90.0, 90.0),
                DhJoint::prismatic_m("Quill Z", 0.0, 0.1, 0.0, 0.0, 0.0, 0.35),
            ],
            tcp_offset: TcpOffset::default(),
        };

        // Request 180° (clamped to +90°) and +0.9 m (clamped to +0.35 m).
        let fk = chain.forward_kinematics(&[std::f64::consts::PI, 0.9]);
        assert!((fk.clamped_q[0] - FRAC_PI_2).abs() < 1e-12);
        assert!((fk.clamped_q[1] - 0.35).abs() < 1e-12);

        let p = fk.tcp_transform.translation.vector;
        assert!((p - Vector3::new(0.0, 0.5, 0.4 + 0.1 + 0.35)).norm() < 1e-12);
    }

    #[test]
    fn cartesian_pose_round_trips_mm_and_zyx_euler_angles() {
        let original = CartesianPose {
            xyz_mm: [425.5, -180.25, 610.0],
            abc_deg: [35.0, -25.0, 140.0],
        };
        let iso = original.to_isometry();
        let recovered = CartesianPose::from_isometry(&iso);

        for i in 0..3 {
            assert!((original.xyz_mm[i] - recovered.xyz_mm[i]).abs() < 1e-9);
            assert!((original.abc_deg[i] - recovered.abc_deg[i]).abs() < 1e-9);
        }
    }

    #[test]
    fn puma560_and_ur5_zero_poses_match_analytical_dh_sums() {
        use crate::kinematics::presets::BuiltinPreset;

        // PUMA 560 at q = [0; 6]:
        // x = a2 + a3 = 0.4318 + 0.0203 = 0.4521 m
        // y = -d3 = -0.15005 m (since J1 has alpha1 = +90°, +z1 points along -Y0, wait: R_x(+90°)*z = (0, -1, 0), so +d3 along z2 with alpha1=+90°, theta2=0, alpha2=0 -> z2 = (0, -1, 0) -> y = -0.15005 m!)
        // Wait: also J3 has alpha3 = -90°, so z3 = R_x(90°)*R_x(-90°)*z = +Z0 -> d4 + d6 = 0.4318 + 0.0565 along +Z0!
        // Total z = d1 + d4 + d6 = 0.6718 + 0.4318 + 0.0565 = 1.1601 m.
        let puma = BuiltinPreset::Puma560.build_chain();
        let fk_puma = puma.forward_kinematics(&[0.0; 6]);
        let p_puma = fk_puma.tcp_transform.translation.vector;
        assert!((p_puma - Vector3::new(0.4521, -0.15005, 1.1601)).norm() < 1e-12);

        // UR5 at q = [0; 6]:
        // x = a2 + a3 = -0.425 - 0.39225 = -0.81725 m
        // y = -d4 - d6 = -0.10915 - 0.0823 = -0.19145 m
        // z = d1 - d5 = 0.089159 - 0.09465 = -0.005491 m
        let ur5 = BuiltinPreset::Ur5.build_chain();
        let fk_ur5 = ur5.forward_kinematics(&[0.0; 6]);
        let p_ur5 = fk_ur5.tcp_transform.translation.vector;
        assert!((p_ur5 - Vector3::new(-0.81725, -0.19145, -0.005491)).norm() < 1e-12);
    }
}
