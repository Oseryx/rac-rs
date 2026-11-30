//! Solver A (`KdlRrSolver`): Singularity-damped Jacobian pseudoinverse with $2\pi$ joint-limit
//! wrapping, local-minimum stall detection, and uniform random restarts (`KDL::ChainIkSolverPos_TL`).

use std::sync::atomic::{AtomicBool, Ordering};

use nalgebra::Isometry3;
use rand::RngExt;
use web_time::Instant;

use crate::ik::error::{
    TwistBounds, compute_pose_error_twists, is_pose_converged, mask_unconstrained_jacobian_rows,
};
use crate::kinematics::{
    dh::{DhJoint, JointType, KinematicChain},
    jacobian::{StackJacobian, evaluate_tcp_and_stack_jacobian},
};

/// Maximum single-step infinity norm (`radians` or `meters`) preventing wild linear-Jacobian overshoots.
const MAX_DELTA_Q_INF: f64 = 0.45;
/// Base Levenberg-style damping floor ensuring $J J^T + \lambda^2 I_6$ stays positive-definite at singularities.
const MIN_LAMBDA_SQ: f64 = 1e-9;
/// Consecutive non-improving iterations before triggering a random restart.
const STAGNATION_RESTART_ITERS: usize = 14;
/// Maximum iterations spent on a single seed basin before trying a fresh random restart.
const MAX_ITERS_PER_SEED: usize = 40;

/// Applies joint limits with optional $2\pi$ modular angle wrapping (`kdl_tl.cpp` `try_jl_wrap = true`).
pub fn apply_joint_limits_with_wrap(joints: &[DhJoint], raw_q: &mut [f64]) {
    const TAU: f64 = std::f64::consts::TAU;

    for (joint, val) in joints.iter().zip(raw_q.iter_mut()) {
        let (lo, hi) = if joint.q_min <= joint.q_max {
            (joint.q_min, joint.q_max)
        } else {
            (joint.q_max, joint.q_min)
        };

        if joint.joint_type == JointType::Prismatic {
            *val = val.clamp(lo, hi);
            continue;
        }

        if *val < lo {
            let diff = (lo - *val) % TAU;
            let wrapped = lo - diff + TAU;
            *val = if wrapped <= hi { wrapped } else { lo };
        } else if *val > hi {
            let diff = (*val - hi) % TAU;
            let wrapped = hi + diff - TAU;
            *val = if wrapped >= lo { wrapped } else { hi };
        }
    }
}

/// Samples a uniform random configuration covering one full $2\pi$ period centered in `[q_min, q_max]`.
///
/// For wide-range revolute joints (e.g. `[-360°, +360°]` on UR5), sampling inside the central `2π` window
/// still spans 100% of physical $SO(2)$ orientations while leaving `±180°` of unobstructed travel away from hard stops.
pub fn random_joint_seed(joints: &[DhJoint], rng: &mut impl rand::Rng) -> Vec<f64> {
    const TAU: f64 = std::f64::consts::TAU;
    joints
        .iter()
        .map(|j| {
            let (lo, hi) = if j.q_min <= j.q_max {
                (j.q_min, j.q_max)
            } else {
                (j.q_max, j.q_min)
            };
            let span = hi - lo;
            if span < 1e-12 {
                lo
            } else if j.joint_type == JointType::Revolute && span > TAU {
                let mid = 0.5 * (lo + hi);
                rng.random_range((mid - std::f64::consts::PI)..=(mid + std::f64::consts::PI))
            } else {
                rng.random_range(lo..=hi)
            }
        })
        .collect()
}

/// Attempts a single KDL-RR solve starting from `q_seed`, performing random restarts on local-minimum
/// stalls until a solution within `eps` is found, `abort` is signaled, or `deadline` is reached.
pub fn solve_kdl_rr_once(
    chain: &KinematicChain,
    q_seed: &[f64],
    target: &Isometry3<f64>,
    bounds: &TwistBounds,
    eps: f64,
    deadline: Instant,
    abort: &AtomicBool,
) -> Option<Vec<f64>> {
    let dof = chain.dof();
    if dof == 0 {
        return None;
    }

    let mut q = chain.clamp_joints(q_seed);
    let mut q_next = vec![0.0; dof];
    let mut delta_q = [0.0_f64; StackJacobian::MAX_DOF];
    let mut jac = StackJacobian::zeros(dof);
    let mut rng = rand::rng();
    let mut best_err_sq = f64::INFINITY;
    let mut stagnant_iters = 0usize;
    let mut seed_iters = 0usize;
    let mut total_iters = 0usize;

    while !abort.load(Ordering::Relaxed) {
        if (total_iters & 7) == 0 && Instant::now() >= deadline {
            break;
        }
        total_iters += 1;
        let tcp_iso = evaluate_tcp_and_stack_jacobian(chain, &q, Some(&mut jac));
        let (e_base, e_rel) = compute_pose_error_twists(&tcp_iso, target, bounds);

        if is_pose_converged(&e_rel, eps) {
            return Some(q);
        }
        mask_unconstrained_jacobian_rows(&mut jac, target, bounds);

        seed_iters += 1;
        let err_sq = e_base.norm_squared();
        if err_sq < best_err_sq * 0.98 {
            best_err_sq = err_sq;
            stagnant_iters = 0;
        } else {
            stagnant_iters += 1;
        }

        let lambda_sq = (5e-4 * err_sq).clamp(MIN_LAMBDA_SQ, 2.5e-2);
        let jjt = jac.jjt_damped(lambda_sq);

        let Some(chol) = jjt.cholesky() else {
            q = random_joint_seed(&chain.joints, &mut rng);
            best_err_sq = f64::INFINITY;
            stagnant_iters = 0;
            seed_iters = 0;
            continue;
        };

        let y = chol.solve(&e_base);
        jac.mul_t_vec6(&y, &mut delta_q[..dof]);

        let max_comp = delta_q[..dof]
            .iter()
            .fold(0.0_f64, |acc, &v| acc.max(v.abs()));
        let scale = if max_comp > MAX_DELTA_Q_INF {
            MAX_DELTA_Q_INF / max_comp
        } else {
            1.0
        };

        for j in 0..dof {
            q_next[j] = q[j] + delta_q[j] * scale;
        }
        apply_joint_limits_with_wrap(&chain.joints, &mut q_next);

        let step_sq: f64 = q
            .iter()
            .zip(q_next.iter())
            .map(|(a, b)| (b - a) * (b - a))
            .sum();

        if step_sq < 1e-12
            || stagnant_iters >= STAGNATION_RESTART_ITERS
            || seed_iters >= MAX_ITERS_PER_SEED
        {
            q = random_joint_seed(&chain.joints, &mut rng);
            best_err_sq = f64::INFINITY;
            stagnant_iters = 0;
            seed_iters = 0;
        } else {
            q.copy_from_slice(&q_next);
        }
    }

    None
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;
    use crate::kinematics::presets::BuiltinPreset;

    #[test]
    fn kdl_rr_solves_6dof_reachable_poses_even_from_distant_or_singular_seed() {
        let chain = BuiltinPreset::Rv4fl.build_chain();
        let q_true = [0.65, -0.45, 1.10, -0.85, 0.70, -1.25];
        let target = chain.forward_kinematics(&q_true).tcp_transform;

        // Start from all-zeros (elbow outstretched singularity)
        let abort = AtomicBool::new(false);
        let sol = solve_kdl_rr_once(
            &chain,
            &[0.0; 6],
            &target,
            &TwistBounds::default(),
            1e-5,
            Instant::now() + Duration::from_millis(25),
            &abort,
        )
        .expect("KDL-RR must converge on reachable RV-4FL pose");

        for (j, &val) in chain.joints.iter().zip(sol.iter()) {
            assert!(val >= j.q_min - 1e-9 && val <= j.q_max + 1e-9);
        }

        let achieved = chain.forward_kinematics(&sol).tcp_transform;
        let (_, rel_err) = compute_pose_error_twists(&achieved, &target, &TwistBounds::default());
        assert!(rel_err.amax() <= 1e-5, "Residual exceeded tolerance: {rel_err:?}");
    }
}
