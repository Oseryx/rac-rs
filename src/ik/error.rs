//! 6D $SE(3)$ pose residual math, shortest-arc $SO(3)$ logarithm, and per-axis tolerance deadzones.

use nalgebra::{Isometry3, Matrix3, Vector3, Vector6};
use serde::{Deserialize, Serialize};

/// Optional symmetric deadzone tolerances around the target pose (`meters` and `radians` in the target frame).
///
/// Mirrors `KDL::Twist bounds` in C++ TRAC-IK: any relative error component within `±bound` is treated as zero.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct TwistBounds {
    pub linear_m: [f64; 3],
    pub angular_rad: [f64; 3],
}

impl TwistBounds {
    pub fn as_array(&self) -> [f64; 6] {
        [
            self.linear_m[0].abs(),
            self.linear_m[1].abs(),
            self.linear_m[2].abs(),
            self.angular_rad[0].abs(),
            self.angular_rad[1].abs(),
            self.angular_rad[2].abs(),
        ]
    }

    pub fn is_all_zero(&self) -> bool {
        self.linear_m.iter().all(|&v| v == 0.0) && self.angular_rad.iter().all(|&v| v == 0.0)
    }

    /// Selects physically appropriate pose-error deadzones for underactuated (`< 6`-DOF) manipulators
    /// while keeping strict 6-DOF pose tracking for `>= 6`-DOF arms.
    pub fn auto_for_dof(dof: usize) -> Self {
        match dof {
            0..=3 => Self {
                linear_m: [0.0; 3],
                angular_rad: [10.0, 10.0, 10.0],
            },
            4..=5 => Self {
                linear_m: [0.0; 3],
                angular_rad: [10.0, 10.0, 0.0],
            },
            _ => Self::default(),
        }
    }
}

/// Computes the spatial rotation error vector $\vec{e}_\omega = \log_{SO(3)}(R_{\text{target}} R_{\text{curr}}^T)$
/// in Base Frame $F_0$ using the shortest-arc quaternion hemisphere ($w \ge 0$) and `atan2`.
///
/// Using `atan2(||v||, w)` avoids catastrophic `acos((trace - 1)/2)` precision loss near zero angle
/// and prevents $2\pi$ sign-flip discontinuities on antipodal quaternions ($q$ vs $-q$).
pub fn so3_log_error(
    target_rot: &nalgebra::UnitQuaternion<f64>,
    curr_rot: &nalgebra::UnitQuaternion<f64>,
) -> Vector3<f64> {
    let q_rel = target_rot * curr_rot.inverse();
    let q = q_rel.quaternion();

    // Enforce w >= 0 shortest-arc hemisphere on SU(2) double cover.
    let (w, v) = if q.w < 0.0 {
        (-q.w, Vector3::new(-q.i, -q.j, -q.k))
    } else {
        (q.w, Vector3::new(q.i, q.j, q.k))
    };

    let v_norm = v.norm();
    if v_norm < 1e-12 {
        // Small-angle Taylor limit: 2 * atan2(||v||, w) / ||v|| -> 2 / w
        let scale = if w.abs() > 1e-12 { 2.0 / w } else { 2.0 };
        v * scale
    } else {
        let angle = 2.0 * v_norm.atan2(w);
        v * (angle / v_norm)
    }
}

/// Computes target-frame relative error (`KDL::diffRelative(target, current)`) deadzoned by `bounds`,
/// alongside the corresponding base-frame 6D twist vector `[e_px, e_py, e_pz, e_wx, e_wy, e_wz]` that
/// drives the base-frame Geometric Jacobian.
pub fn compute_pose_error_twists(
    current: &Isometry3<f64>,
    target: &Isometry3<f64>,
    bounds: &TwistBounds,
) -> (Vector6<f64>, Vector6<f64>) {
    let dp_base = target.translation.vector - current.translation.vector;
    let dw_base = so3_log_error(&target.rotation, &current.rotation);

    let r_target_inv: Matrix3<f64> = target.rotation.inverse().to_rotation_matrix().into_inner();
    let dp_rel = r_target_inv * dp_base;
    let dw_rel = r_target_inv * dw_base;

    let mut rel = Vector6::new(dp_rel.x, dp_rel.y, dp_rel.z, dw_rel.x, dw_rel.y, dw_rel.z);
    let b = bounds.as_array();
    let mut any_clamped = false;
    for k in 0..6 {
        if b[k] > 0.0 && rel[k].abs() <= b[k] {
            rel[k] = 0.0;
            any_clamped = true;
        }
    }

    let base = if any_clamped {
        let r_target: Matrix3<f64> = target.rotation.to_rotation_matrix().into_inner();
        let p_b = r_target * rel.fixed_rows::<3>(0);
        let w_b = r_target * rel.fixed_rows::<3>(3);
        Vector6::new(p_b.x, p_b.y, p_b.z, w_b.x, w_b.y, w_b.z)
    } else {
        Vector6::new(
            dp_base.x, dp_base.y, dp_base.z, dw_base.x, dw_base.y, dw_base.z,
        )
    };

    (base, rel)
}

/// Returns `true` when every target-relative error component is within `eps` (`||e_rel||_inf <= eps`).
#[inline]
pub fn is_pose_converged(rel_error: &Vector6<f64>, eps: f64) -> bool {
    rel_error.amax() <= eps
}

/// Projects out unconstrained target-frame rows (`bound >= pi` for rotation or `>= 10 m` for position)
/// from `jac` so underactuated (`< 6`-DOF) manipulators do not waste degrees of freedom holding
/// relaxed orientation/position axes stationary during Jacobian steps.
pub fn mask_unconstrained_jacobian_rows(
    jac: &mut crate::kinematics::jacobian::StackJacobian,
    target: &Isometry3<f64>,
    bounds: &TwistBounds,
) {
    if bounds.is_all_zero() {
        return;
    }

    let lin_mask = Vector3::new(
        if bounds.linear_m[0].abs() >= 10.0 { 0.0 } else { 1.0 },
        if bounds.linear_m[1].abs() >= 10.0 { 0.0 } else { 1.0 },
        if bounds.linear_m[2].abs() >= 10.0 { 0.0 } else { 1.0 },
    );
    let ang_mask = Vector3::new(
        if bounds.angular_rad[0].abs() >= std::f64::consts::PI { 0.0 } else { 1.0 },
        if bounds.angular_rad[1].abs() >= std::f64::consts::PI { 0.0 } else { 1.0 },
        if bounds.angular_rad[2].abs() >= std::f64::consts::PI { 0.0 } else { 1.0 },
    );

    if lin_mask == Vector3::new(1.0, 1.0, 1.0) && ang_mask == Vector3::new(1.0, 1.0, 1.0) {
        return;
    }

    let r_t: Matrix3<f64> = target.rotation.to_rotation_matrix().into_inner();
    let r_t_inv = r_t.transpose();

    for col in 0..jac.dof {
        if lin_mask != Vector3::new(1.0, 1.0, 1.0) {
            let v = Vector3::new(jac.cols[col][0], jac.cols[col][1], jac.cols[col][2]);
            let v_rel = (r_t_inv * v).component_mul(&lin_mask);
            let v_proj = r_t * v_rel;
            jac.cols[col][0] = v_proj.x;
            jac.cols[col][1] = v_proj.y;
            jac.cols[col][2] = v_proj.z;
        }
        if ang_mask != Vector3::new(1.0, 1.0, 1.0) {
            let w = Vector3::new(jac.cols[col][3], jac.cols[col][4], jac.cols[col][5]);
            let w_rel = (r_t_inv * w).component_mul(&ang_mask);
            let w_proj = r_t * w_rel;
            jac.cols[col][3] = w_proj.x;
            jac.cols[col][4] = w_proj.y;
            jac.cols[col][5] = w_proj.z;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Quaternion, Translation3, UnitQuaternion};

    #[test]
    fn antipodal_quaternions_yield_zero_orientation_residual() {
        let q_pos = UnitQuaternion::from_euler_angles(0.6, -0.4, 1.2);
        let raw = q_pos.quaternion();
        let q_neg = UnitQuaternion::new_unchecked(Quaternion::new(-raw.w, -raw.i, -raw.j, -raw.k));

        let err = so3_log_error(&q_pos, &q_neg);
        assert!(err.norm() < 1e-14, "Antipodal quaternion must produce zero error, got {err:?}");
    }

    #[test]
    fn twist_bounds_deadzone_relaxed_target_axes() {
        let current = Isometry3::identity();
        let target = Isometry3::from_parts(
            Translation3::new(0.002, 0.0, 0.05),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.25),
        );
        // Relax X translation by 5 mm and Z tool-axis yaw by 0.5 rad:
        let bounds = TwistBounds {
            linear_m: [0.005, 0.0, 0.0],
            angular_rad: [0.0, 0.0, 0.5],
        };
        let (_, rel) = compute_pose_error_twists(&current, &target, &bounds);
        assert_eq!(rel[0], 0.0);
        assert!((rel[2] - 0.05).abs() < 1e-12);
        assert_eq!(rel[5], 0.0);
    }
}
