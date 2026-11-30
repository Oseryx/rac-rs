//! Base-frame $6 \times N$ Geometric Jacobian computation for Standard and Modified DH chains.
//!
//! Row layout: rows `0..3` are linear velocity sensitivity $J_v$ (`m/rad` or `m/m`),
//! and rows `3..6` are spatial angular velocity sensitivity $J_\omega$ (`rad/rad` or `0`)
//! expressed in Base Frame $F_0$.

use nalgebra::{DMatrix, Vector3};

use crate::kinematics::dh::{DhConvention, FkChainResult, JointType, KinematicChain};

/// Computes the $6 \times N$ Geometric Jacobian in Base Frame $F_0$ from a precomputed [`FkChainResult`].
///
/// Axis alignment strictly follows the active convention:
/// - [`DhConvention::Standard`]: joint $i$ ($1$-indexed) actuates along/about $\hat{z}_{i-1}$ at origin $p_{i-1}$.
/// - [`DhConvention::Modified`]: joint $i$ ($1$-indexed) actuates along/about $\hat{z}_i$ at origin $p_i$.
pub fn geometric_jacobian_from_fk(chain: &KinematicChain, fk: &FkChainResult) -> DMatrix<f64> {
    let dof = chain.dof();
    let mut jac = DMatrix::zeros(6, dof);
    let p_ee = fk.tcp_transform.translation.vector;

    for (col, joint) in chain.joints.iter().enumerate() {
        let axis_frame_idx = match chain.convention {
            DhConvention::Standard => col,
            DhConvention::Modified => col + 1,
        };

        let axis_iso = &fk.base_transforms[axis_frame_idx];
        let p_axis = axis_iso.translation.vector;
        let z_axis = axis_iso.rotation * Vector3::z();

        match joint.joint_type {
            JointType::Revolute => {
                let j_v = z_axis.cross(&(p_ee - p_axis));
                jac.fixed_view_mut::<3, 1>(0, col).copy_from(&j_v);
                jac.fixed_view_mut::<3, 1>(3, col).copy_from(&z_axis);
            }
            JointType::Prismatic => {
                jac.fixed_view_mut::<3, 1>(0, col).copy_from(&z_axis);
            }
        }
    }

    jac
}

/// Convenience wrapper evaluating FK and the $6 \times N$ Geometric Jacobian at `q`.
pub fn geometric_jacobian(chain: &KinematicChain, q: &[f64]) -> DMatrix<f64> {
    let fk = chain.forward_kinematics(q);
    geometric_jacobian_from_fk(chain, &fk)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::dh::{DhJoint, TcpOffset};
    use crate::kinematics::presets::BuiltinPreset;

    /// Computes a numerical $6 \times N$ base-frame spatial Jacobian via central finite differences.
    fn numerical_jacobian(chain: &KinematicChain, q: &[f64], eps: f64) -> DMatrix<f64> {
        let n = chain.dof();
        let mut j_num = DMatrix::zeros(6, n);
        let base_q = chain.clamp_joints(q);

        for col in 0..n {
            let mut q_plus = base_q.clone();
            let mut q_minus = base_q.clone();
            q_plus[col] += eps;
            q_minus[col] -= eps;

            let fk_plus = chain.forward_kinematics(&q_plus);
            let fk_minus = chain.forward_kinematics(&q_minus);

            let dp = (fk_plus.tcp_transform.translation.vector
                - fk_minus.tcp_transform.translation.vector)
                / (2.0 * eps);

            // Spatial angular velocity in F_0 using UnitQuaternion::scaled_axis (atan2-based,
            // avoiding Rotation3 trace acos catastrophic cancellation for small angles).
            let q_diff = fk_plus.tcp_transform.rotation * fk_minus.tcp_transform.rotation.inverse();
            let dw = q_diff.scaled_axis() / (2.0 * eps);

            j_num.fixed_view_mut::<3, 1>(0, col).copy_from(&dp);
            j_num.fixed_view_mut::<3, 1>(3, col).copy_from(&dw);
        }

        j_num
    }

    #[test]
    fn standard_dh_jacobian_matches_finite_differences_on_6dof_arm_with_tcp_offset() {
        let mut chain = BuiltinPreset::Rv4fl.build_chain();
        chain.tcp_offset = TcpOffset {
            xyz_m: [0.03, -0.02, 0.11],
            rpy_rad: [0.2, -0.35, 0.5],
        };
        let q = [0.35, -0.42, 0.61, -0.75, 0.52, -1.1];

        let j_ana = geometric_jacobian(&chain, &q);
        let j_num = numerical_jacobian(&chain, &q, 1e-7);

        let max_err = (&j_ana - &j_num).amax();
        assert!(
            max_err < 1e-7,
            "Standard DH Jacobian mismatch: max_err = {max_err:.3e}\nanalytical:\n{j_ana}\nnumerical:\n{j_num}"
        );
    }

    #[test]
    fn standard_dh_jacobian_matches_finite_differences_with_prismatic_joints() {
        let chain = BuiltinPreset::Stanford.build_chain();
        let q = [0.4, -0.55, 0.42, 0.65, -0.35, 0.8];

        let j_ana = geometric_jacobian(&chain, &q);
        let j_num = numerical_jacobian(&chain, &q, 1e-7);

        let max_err = (&j_ana - &j_num).amax();
        assert!(
            max_err < 1e-7,
            "Stanford RRPRRR Jacobian mismatch: max_err = {max_err:.3e}"
        );
    }

    #[test]
    fn modified_dh_jacobian_matches_finite_differences_for_mixed_revolute_prismatic_chain() {
        let chain = KinematicChain {
            name: "Modified Mixed 5-DOF".into(),
            description: String::new(),
            convention: DhConvention::Modified,
            joints: vec![
                DhJoint::revolute_deg("J1", 0.0, 0.30, 0.00, 0.0, -180.0, 180.0),
                DhJoint::revolute_deg("J2", -90.0, 0.12, 0.08, -90.0, -180.0, 180.0),
                DhJoint::prismatic_m("J3_Ext", 0.0, 0.25, 0.45, 90.0, -0.2, 0.5),
                DhJoint::revolute_deg("J4", 15.0, 0.18, 0.05, -90.0, -180.0, 180.0),
                DhJoint::revolute_deg("J5", 0.0, 0.09, 0.00, 90.0, -180.0, 180.0),
            ],
            tcp_offset: TcpOffset {
                xyz_m: [0.02, 0.04, 0.12],
                rpy_rad: [-0.25, 0.4, 0.15],
            },
        };
        let q = [0.5, -0.3, 0.17, 0.85, -0.6];

        let j_ana = geometric_jacobian(&chain, &q);
        let j_num = numerical_jacobian(&chain, &q, 1e-7);

        let max_err = (&j_ana - &j_num).amax();
        assert!(
            max_err < 1e-7,
            "Modified DH Jacobian mismatch: max_err = {max_err:.3e}\nanalytical:\n{j_ana}\nnumerical:\n{j_num}"
        );
    }
}
