//! Solver B (`NonlinearBoxOptimizer`): Pure-Rust port of `NLOPT_IK` (`SumSq` 6D pose residual)
//! using an Active-Set Box-Constrained Subspace Levenberg-Marquardt solver with exact $SO(3)$
//! right-Jacobian analytical gradients, Projected Armijo Line Search, and random restarts.

use std::sync::atomic::{AtomicBool, Ordering};

use nalgebra::{DMatrix, Isometry3, Matrix3, Vector3, Vector6};
use web_time::Instant;

use crate::ik::{
    error::{
        TwistBounds, compute_pose_error_twists, is_pose_converged, mask_unconstrained_jacobian_rows,
    },
    kdl_rr::random_joint_seed,
};
use crate::kinematics::{
    dh::{DhJoint, JointType, KinematicChain},
    jacobian::{StackJacobian, evaluate_tcp_and_stack_jacobian, geometric_jacobian_from_fk},
};

/// Computes the inverse right Jacobian of $SO(3)$, $J_r^{-1}(\vec{w})$, so that
/// $\frac{\partial}{\partial q} \log_{SO(3)}(R_{\text{target}} R(q)^T) = -J_r^{-1}(\vec{e}_\omega) J_\omega(q)$
/// holds **exactly** even for large rotation errors up to $\pi$.
pub fn so3_right_jacobian_inv(w: &Vector3<f64>) -> Matrix3<f64> {
    let theta_sq = w.norm_squared();
    let skew = Matrix3::new(0.0, -w.z, w.y, w.z, 0.0, -w.x, -w.y, w.x, 0.0);

    let coeff = if theta_sq < 1e-8 {
        (1.0 / 12.0) + theta_sq / 720.0
    } else {
        let theta = theta_sq.sqrt();
        let (s, c) = theta.sin_cos();
        if s.abs() < 1e-9 {
            1.0 / 12.0
        } else {
            (1.0 / theta_sq) - (1.0 + c) / (2.0 * theta * s)
        }
    };

    Matrix3::identity() + skew * 0.5 + (skew * skew) * coeff
}

/// Computes artificial local box bounds around `seed` (`nlopt_ik.cpp` lines 541-563):
/// revolute joints clamp to `[max(q_min, seed - 2pi), min(q_max, seed + 2pi)]`.
fn artificial_bounds(joints: &[DhJoint], seed: &[f64]) -> (Vec<f64>, Vec<f64>) {
    const TAU: f64 = std::f64::consts::TAU;
    let mut lb = Vec::with_capacity(joints.len());
    let mut ub = Vec::with_capacity(joints.len());

    for (j, &s) in joints.iter().zip(seed.iter()) {
        let (lo, hi) = if j.q_min <= j.q_max {
            (j.q_min, j.q_max)
        } else {
            (j.q_max, j.q_min)
        };
        match j.joint_type {
            JointType::Prismatic => {
                lb.push(lo);
                ub.push(hi);
            }
            JointType::Revolute => {
                lb.push(lo.max(s - TAU));
                ub.push(hi.min(s + TAU));
            }
        }
    }

    (lb, ub)
}

/// Normalizes an initial seed into `[q_min, q_max]` using $2\pi$ wrapping or midpoint fallback (`nlopt_ik.cpp` lines 515-536).
fn sanitize_seed(joints: &[DhJoint], q_init: &[f64]) -> Vec<f64> {
    const TAU: f64 = std::f64::consts::TAU;
    joints
        .iter()
        .enumerate()
        .map(|(i, j)| {
            let mut x = q_init.get(i).copied().unwrap_or(0.0);
            let (lo, hi) = if j.q_min <= j.q_max {
                (j.q_min, j.q_max)
            } else {
                (j.q_max, j.q_min)
            };
            if j.joint_type == JointType::Prismatic {
                return x.clamp(lo, hi);
            }
            if x > hi {
                let diff = (x - hi) % TAU;
                x = hi + diff - TAU;
            }
            if x < lo {
                let diff = (lo - x) % TAU;
                x = lo - diff + TAU;
            }
            if x < lo || x > hi {
                0.5 * (lo + hi)
            } else {
                x
            }
        })
        .collect()
}

fn cost_and_stack_jacobian(
    chain: &KinematicChain,
    q: &[f64],
    target: &Isometry3<f64>,
    bounds: &TwistBounds,
    jac_out: &mut StackJacobian,
) -> (f64, Vector6<f64>, Vector6<f64>) {
    let tcp_iso = evaluate_tcp_and_stack_jacobian(chain, q, Some(jac_out));
    let (e_base, e_rel) = compute_pose_error_twists(&tcp_iso, target, bounds);
    let cost = 0.5 * e_base.norm_squared();

    let e_w = Vector3::new(e_base[3], e_base[4], e_base[5]);
    let jr_inv = so3_right_jacobian_inv(&e_w);

    for col in 0..jac_out.dof {
        let c = &mut jac_out.cols[col];
        let jw = Vector3::new(c[3], c[4], c[5]);
        let corr = jr_inv * jw;
        c[3] = corr.x;
        c[4] = corr.y;
        c[5] = corr.z;
    }

    (cost, e_base, e_rel)
}

/// Evaluates $\Phi(q) = \frac{1}{2}\|\vec{e}_{\text{base}}(q)\|^2$ and its exact analytical residual Jacobian
/// $J_{\text{err}}(q) = -\frac{\partial \vec{e}_{\text{base}}}{\partial q}$ so $\nabla \Phi(q) = -J_{\text{err}}^T \vec{e}_{\text{base}}$.
pub fn cost_and_error_jacobian(
    chain: &KinematicChain,
    q: &[f64],
    target: &Isometry3<f64>,
    bounds: &TwistBounds,
) -> (f64, Vector6<f64>, Vector6<f64>, DMatrix<f64>) {
    let fk = chain.forward_kinematics(q);
    let (e_base, e_rel) = compute_pose_error_twists(&fk.tcp_transform, target, bounds);
    let cost = 0.5 * e_base.norm_squared();
    let mut jac = geometric_jacobian_from_fk(chain, &fk);
    let e_w = Vector3::new(e_base[3], e_base[4], e_base[5]);
    let jr_inv = so3_right_jacobian_inv(&e_w);
    for col in 0..chain.dof() {
        let jw = jac.fixed_view::<3, 1>(3, col).into_owned();
        let corrected = jr_inv * jw;
        jac.fixed_view_mut::<3, 1>(3, col).copy_from(&corrected);
    }
    (cost, e_base, e_rel, jac)
}

/// Minimizes squared 6D pose error subject to `[q_min, q_max]` box constraints, restarting uniformly
/// on non-zero local minima until `eps` convergence, `abort`, or `deadline`.
pub fn solve_nl_opt_once(
    chain: &KinematicChain,
    q_seed: &[f64],
    target: &Isometry3<f64>,
    bounds: &TwistBounds,
    eps: f64,
    deadline: Instant,
    abort: &AtomicBool,
) -> Option<Vec<f64>> {
    let dof = chain.dof();
    if dof == 0 || dof > StackJacobian::MAX_DOF {
        return None;
    }

    let mut q = sanitize_seed(&chain.joints, q_seed);
    let (mut lb, mut ub) = artificial_bounds(&chain.joints, &q);
    let mut q_trial = vec![0.0; dof];
    let mut jac_err = StackJacobian::zeros(dof);
    let mut neg_grad = [0.0_f64; StackJacobian::MAX_DOF];
    let mut dir = [0.0_f64; StackJacobian::MAX_DOF];
    let mut mu = 1e-5_f64;
    let mut rng = rand::rng();
    let mut best_seed_cost = f64::INFINITY;
    let mut stagnant_iters = 0usize;
    let mut seed_iters = 0usize;
    let mut total_iters = 0usize;

    const LINE_ALPHAS: [f64; 6] = [1.0, 0.5, 0.25, 0.1, 0.025, 0.005];

    while !abort.load(Ordering::Relaxed) {
        if (total_iters & 7) == 0 && Instant::now() >= deadline {
            break;
        }
        total_iters += 1;
        let (cost, e_base, e_rel) =
            cost_and_stack_jacobian(chain, &q, target, bounds, &mut jac_err);
        if is_pose_converged(&e_rel, eps) {
            return Some(q);
        }
        mask_unconstrained_jacobian_rows(&mut jac_err, target, bounds);

        seed_iters += 1;
        if cost < best_seed_cost * 0.95 {
            best_seed_cost = cost;
            stagnant_iters = 0;
        } else {
            stagnant_iters += 1;
        }

        // Exact steepest descent vector -grad = +J_err^T * e_base (so grad[i] = -neg_grad[i]).
        jac_err.mul_t_vec6(&e_base, &mut neg_grad[..dof]);

        let mut pg_inf = 0.0_f64;
        for i in 0..dof {
            let proj = (q[i] + neg_grad[i]).clamp(lb[i], ub[i]);
            pg_inf = pg_inf.max((proj - q[i]).abs());
        }
        if pg_inf < 1e-7 || stagnant_iters >= 12 || seed_iters >= 40 {
            q = random_joint_seed(&chain.joints, &mut rng);
            (lb, ub) = artificial_bounds(&chain.joints, &q);
            mu = 1e-5;
            best_seed_cost = f64::INFINITY;
            stagnant_iters = 0;
            seed_iters = 0;
            continue;
        }

        // Mask active bound columns where steepest descent (-grad = neg_grad) points outside [lb, ub].
        let mut jac_free = jac_err;
        for i in 0..dof {
            let pinned_lo = q[i] <= lb[i] + 1e-11 && neg_grad[i] <= 0.0;
            let pinned_hi = q[i] >= ub[i] - 1e-11 && neg_grad[i] >= 0.0;
            if pinned_lo || pinned_hi {
                jac_free.cols[i] = [0.0; 6];
            }
        }

        let reg = (mu * cost.max(1e-6)).clamp(1e-10, 1.0);
        let jjt = jac_free.jjt_damped(reg);

        if let Some(chol) = jjt.cholesky() {
            let y = chol.solve(&e_base);
            jac_free.mul_t_vec6(&y, &mut dir[..dof]);
        } else {
            dir[..dof].copy_from_slice(&neg_grad[..dof]);
        }

        let neg_grad_dot_dir: f64 = neg_grad[..dof]
            .iter()
            .zip(dir[..dof].iter())
            .map(|(ng, d)| ng * d)
            .sum();
        if neg_grad_dot_dir <= 1e-15 {
            dir[..dof].copy_from_slice(&neg_grad[..dof]);
        }

        let max_step = dir[..dof]
            .iter()
            .fold(0.0_f64, |acc, &v| acc.max(v.abs()));
        let step_scale = if max_step > 0.6 { 0.6 / max_step } else { 1.0 };

        let mut accepted = false;
        for &alpha in &LINE_ALPHAS {
            let s = alpha * step_scale;
            let mut directional_deriv = 0.0;
            let mut step_sq = 0.0;
            for i in 0..dof {
                q_trial[i] = (q[i] + s * dir[i]).clamp(lb[i], ub[i]);
                let dq = q_trial[i] - q[i];
                directional_deriv -= neg_grad[i] * dq;
                step_sq += dq * dq;
            }
            if step_sq < 1e-20 {
                continue;
            }

            let tcp_trial = evaluate_tcp_and_stack_jacobian(chain, &q_trial, None);
            let (e_trial_base, e_trial_rel) =
                compute_pose_error_twists(&tcp_trial, target, bounds);
            if is_pose_converged(&e_trial_rel, eps) {
                return Some(q_trial);
            }

            let trial_cost = 0.5 * e_trial_base.norm_squared();
            if trial_cost <= cost + 1e-4 * directional_deriv {
                q.copy_from_slice(&q_trial);
                mu = if alpha >= 0.99 {
                    (mu * 0.4).max(1e-8)
                } else {
                    (mu * 2.5).min(1.0)
                };
                accepted = true;
                break;
            }
        }

        if !accepted {
            q = random_joint_seed(&chain.joints, &mut rng);
            (lb, ub) = artificial_bounds(&chain.joints, &q);
            mu = 1e-5;
            best_seed_cost = f64::INFINITY;
            stagnant_iters = 0;
            seed_iters = 0;
        }
    }

    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::presets::BuiltinPreset;
    use nalgebra::DVector;

    #[test]
    fn analytical_cost_gradient_matches_central_finite_differences_for_large_rotation_error() {
        let chain = BuiltinPreset::Ur5.build_chain();
        let q = [0.4, -1.1, 1.3, -0.7, 0.9, -0.5];
        let q_target = [-0.8, -0.5, 0.7, 0.9, -1.1, 1.2];
        let target = chain.forward_kinematics(&q_target).tcp_transform;
        let bounds = TwistBounds::default();

        let (_, e_base, _, jac_err) = cost_and_error_jacobian(&chain, &q, &target, &bounds);
        let grad_ana: DVector<f64> = -jac_err.transpose() * e_base;

        let h = 1e-7;
        for i in 0..chain.dof() {
            let mut qp = q;
            let mut qm = q;
            qp[i] += h;
            qm[i] -= h;
            let (cp, _, _, _) = cost_and_error_jacobian(&chain, &qp, &target, &bounds);
            let (cm, _, _, _) = cost_and_error_jacobian(&chain, &qm, &target, &bounds);
            let grad_num = (cp - cm) / (2.0 * h);
            assert!(
                (grad_ana[i] - grad_num).abs() < 1e-6,
                "Gradient mismatch on joint {i}: ana={} vs num={}",
                grad_ana[i],
                grad_num
            );
        }
    }

    #[test]
    fn nl_opt_solves_tightly_bounded_pose_within_joint_limits() {
        let chain = BuiltinPreset::Rv4fl.build_chain();
        let q_true = [1.2, -0.8, 1.8, -1.5, 0.9, 2.1];
        let target = chain.forward_kinematics(&q_true).tcp_transform;

        let abort = AtomicBool::new(false);
        let sol = solve_nl_opt_once(
            &chain,
            &[0.0, 0.1, 0.2, 0.0, 0.1, 0.0],
            &target,
            &TwistBounds::default(),
            1e-5,
            Instant::now() + std::time::Duration::from_millis(25),
            &abort,
        )
        .expect("NonlinearBoxOptimizer must converge on reachable RV-4FL pose");

        for (j, &val) in chain.joints.iter().zip(sol.iter()) {
            assert!(val >= j.q_min - 1e-9 && val <= j.q_max + 1e-9);
        }
    }
}
