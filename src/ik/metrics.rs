//! Candidate solution normalization and secondary TRAC-IK optimality metrics (`Distance` & Tsai `Manip1..3`).

use serde::{Deserialize, Serialize};

use crate::kinematics::{
    dh::{DhJoint, JointType, KinematicChain},
    jacobian::geometric_jacobian,
};

/// Secondary optimality criterion used by [`crate::ik::trac_ik::TracIkSolver`], matching C++ `TRAC_IK::SolveType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum TracIkSolveType {
    /// Return the very first valid IK solution found by either thread.
    Speed,
    /// Collect valid solutions until timeout and return the one minimizing $\sum_i (q_i - q_{\text{seed},i})^2$.
    #[default]
    Distance,
    /// Maximize Tsai-penalized Yoshikawa manipulability $\prod_k \sigma_k(J)$.
    Manip1,
    /// Maximize Tsai-penalized inverse condition number $\sigma_{\min}(J) / \sigma_{\max}(J)$.
    Manip2,
    /// Maximize Tsai-penalized minimum singular value $\sigma_{\min}(J)$.
    Manip3,
}

impl TracIkSolveType {
    pub const ALL: [Self; 5] = [
        Self::Speed,
        Self::Distance,
        Self::Manip1,
        Self::Manip2,
        Self::Manip3,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Speed => "Speed (First Valid)",
            Self::Distance => "Distance (Closest to Seed)",
            Self::Manip1 => "Manip1 (Yoshikawa Det)",
            Self::Manip2 => "Manip2 (Inv Condition)",
            Self::Manip3 => "Manip3 (Min Singular Val)",
        }
    }

    pub fn is_manipulability(self) -> bool {
        matches!(self, Self::Manip1 | Self::Manip2 | Self::Manip3)
    }
}

fn normalize_angle_into_range(val: &mut f64, min: f64, max: f64) {
    const TAU: f64 = std::f64::consts::TAU;
    if *val > max {
        let diff = (*val - max) % TAU;
        let candidate = max + diff - TAU;
        if candidate >= min {
            *val = candidate;
        }
    }
    if *val < min {
        let diff = (min - *val) % TAU;
        let candidate = min - diff + TAU;
        if candidate <= max {
            *val = candidate;
        }
    }
}

/// Normalizes revolute solution angles to lie within $\pm\pi$ of `seed` when permitted by `[q_min, q_max]`
/// (`TRAC_IK::normalize_seed`).
pub fn normalize_to_seed(joints: &[DhJoint], seed: &[f64], sol: &mut [f64]) {
    use std::f64::consts::PI;
    for (i, joint) in joints.iter().enumerate() {
        if joint.joint_type == JointType::Prismatic {
            continue;
        }
        let target = seed.get(i).copied().unwrap_or(0.0);
        normalize_angle_into_range(&mut sol[i], target - PI, target + PI);
        normalize_angle_into_range(&mut sol[i], joint.q_min, joint.q_max);
        sol[i] = joint.clamp_q(sol[i]);
    }
}

/// Normalizes revolute solution angles toward the midpoint of `[q_min, q_max]` (`TRAC_IK::normalize_limits`).
pub fn normalize_to_limits(joints: &[DhJoint], sol: &mut [f64]) {
    use std::f64::consts::PI;
    for (i, joint) in joints.iter().enumerate() {
        if joint.joint_type == JointType::Prismatic {
            continue;
        }
        let mid = 0.5 * (joint.q_min + joint.q_max);
        normalize_angle_into_range(&mut sol[i], mid - PI, mid + PI);
        normalize_angle_into_range(&mut sol[i], joint.q_min, joint.q_max);
        sol[i] = joint.clamp_q(sol[i]);
    }
}

/// Squared Euclidean joint-space distance $\sum_i (q_i - q_{\text{seed},i})^2$ (`TRAC_IK::JointErr`).
pub fn squared_joint_distance(q_a: &[f64], q_b: &[f64]) -> f64 {
    q_a.iter()
        .zip(q_b.iter())
        .map(|(a, b)| {
            let d = a - b;
            d * d
        })
        .sum()
}

/// Returns `true` if `q_a` and `q_b` agree within `tol` on every joint (`TRAC_IK::myEqual`).
pub fn solutions_equal(q_a: &[f64], q_b: &[f64], tol: f64) -> bool {
    q_a.len() == q_b.len()
        && q_a
            .iter()
            .zip(q_b.iter())
            .all(|(a, b)| (a - b).abs() <= tol)
}

/// Tsai (1986) joint-limit boundary penalty from `TRAC_IK::manipPenalty`:
/// vanishes at hard limits and approaches $1 - e^{-4^{-n}}$ when every joint sits near its range midpoint.
pub fn tsai_joint_limit_penalty(joints: &[DhJoint], q: &[f64]) -> f64 {
    let mut prod = 1.0_f64;
    for (joint, &qi) in joints.iter().zip(q.iter()) {
        let range = (joint.q_max - joint.q_min).abs();
        if range < 1e-9 || range >= 1e5 {
            continue;
        }
        let num = (qi - joint.q_min).max(0.0) * (joint.q_max - qi).max(0.0);
        prod *= num / (range * range);
    }
    (1.0 - (-prod).exp()).max(0.0)
}

/// Evaluates the penalized manipulability score (`Manip1`, `Manip2`, or `Manip3`) at `q`.
pub fn manipulability_score(
    chain: &KinematicChain,
    q: &[f64],
    mode: TracIkSolveType,
) -> f64 {
    let penalty = tsai_joint_limit_penalty(&chain.joints, q);
    if penalty <= 0.0 {
        return 0.0;
    }

    let jac = geometric_jacobian(chain, q);
    let svd = jac.svd(false, false);
    let sv = &svd.singular_values;
    if sv.is_empty() {
        return 0.0;
    }

    let metric = match mode {
        TracIkSolveType::Manip1 => sv.iter().copied().product::<f64>(),
        TracIkSolveType::Manip2 => {
            let s_max = sv.amax();
            let s_min = sv.amin();
            if s_max > 1e-12 { s_min / s_max } else { 0.0 }
        }
        TracIkSolveType::Manip3 => sv.amin(),
        TracIkSolveType::Speed | TracIkSolveType::Distance => 1.0,
    };

    penalty * metric
}
