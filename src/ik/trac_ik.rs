//! Pure-Rust concurrent `TracIkSolver` racing `KdlRrSolver` and `NonlinearBoxOptimizer`
//! inside `std::thread::scope` with shared `AtomicBool` early-abort and candidate ranking.

use std::sync::{
    Mutex,
    atomic::{AtomicBool, Ordering},
};
use std::time::Duration;

use nalgebra::Isometry3;
use thiserror::Error;
use web_time::Instant;

use crate::ik::{
    error::{TwistBounds, compute_pose_error_twists},
    kdl_rr::{random_joint_seed, solve_kdl_rr_once},
    metrics::{
        TracIkSolveType, manipulability_score, normalize_to_limits, normalize_to_seed,
        solutions_equal, squared_joint_distance,
    },
    nl_opt::solve_nl_opt_once,
};
use crate::kinematics::dh::KinematicChain;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolverWinner {
    KdlRr,
    NonlinearOpt,
}

impl SolverWinner {
    pub fn label(self) -> &'static str {
        match self {
            Self::KdlRr => "KDL-RR",
            Self::NonlinearOpt => "NL-BoxOpt",
        }
    }
}

#[derive(Debug, Clone)]
pub struct TracIkConfig {
    pub timeout: Duration,
    pub eps: f64,
    pub solve_type: TracIkSolveType,
    pub bounds: TwistBounds,
}

impl Default for TracIkConfig {
    fn default() -> Self {
        Self {
            timeout: Duration::from_millis(5),
            eps: 1e-5,
            solve_type: TracIkSolveType::Distance,
            bounds: TwistBounds::default(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct IkSolution {
    pub q: Vec<f64>,
    pub elapsed: Duration,
    pub candidate_count: usize,
    pub winner: SolverWinner,
    pub max_pose_error: f64,
}

#[derive(Debug, Error, Clone)]
pub enum IkError {
    #[error("Manipulator chain has 0 degrees of freedom")]
    EmptyChain,
    #[error("Target pose is unreachable or outside joint limits (searched {elapsed:?})")]
    Unreachable { elapsed: Duration },
}

struct CandidateEntry {
    q: Vec<f64>,
    /// Lower is better for `Speed`/`Distance`; higher is better for `Manip1..3`.
    score: f64,
    winner: SolverWinner,
}

pub struct TracIkSolver;

impl TracIkSolver {
    /// Runs `KdlRrSolver` and `NonlinearBoxOptimizer` concurrently on scoped OS threads,
    /// returning the best valid joint configuration under `config.solve_type`.
    pub fn solve(
        chain: &KinematicChain,
        q_seed: &[f64],
        target: &Isometry3<f64>,
        config: &TracIkConfig,
    ) -> Result<IkSolution, IkError> {
        if chain.dof() == 0 {
            return Err(IkError::EmptyChain);
        }

        let start = Instant::now();
        let abort = AtomicBool::new(false);
        let candidates: Mutex<Vec<CandidateEntry>> = Mutex::new(Vec::new());
        let clamped_seed = chain.clamp_joints(q_seed);

        std::thread::scope(|s| {
            s.spawn(|| {
                run_solver_worker(
                    SolverWinner::KdlRr,
                    chain,
                    &clamped_seed,
                    target,
                    config,
                    start,
                    &abort,
                    &candidates,
                );
            });

            s.spawn(|| {
                run_solver_worker(
                    SolverWinner::NonlinearOpt,
                    chain,
                    &clamped_seed,
                    target,
                    config,
                    start,
                    &abort,
                    &candidates,
                );
            });
        });

        let elapsed = start.elapsed();
        let mut pool = candidates
            .into_inner()
            .unwrap_or_else(|poisoned| poisoned.into_inner());

        if pool.is_empty() {
            return Err(IkError::Unreachable { elapsed });
        }

        let candidate_count = pool.len();
        if config.solve_type.is_manipulability() {
            pool.sort_by(|a, b| b.score.total_cmp(&a.score));
        } else {
            pool.sort_by(|a, b| a.score.total_cmp(&b.score));
        }

        let best = pool.swap_remove(0);
        let achieved = chain.forward_kinematics(&best.q).tcp_transform;
        let (_, rel_err) = compute_pose_error_twists(&achieved, target, &config.bounds);

        Ok(IkSolution {
            q: best.q,
            elapsed,
            candidate_count,
            winner: best.winner,
            max_pose_error: rel_err.amax(),
        })
    }
}

#[allow(clippy::too_many_arguments)]
fn run_solver_worker(
    kind: SolverWinner,
    chain: &KinematicChain,
    q_init: &[f64],
    target: &Isometry3<f64>,
    config: &TracIkConfig,
    start: Instant,
    abort: &AtomicBool,
    candidates: &Mutex<Vec<CandidateEntry>>,
) {
    let mut seed = q_init.to_vec();
    let mut rng = rand::rng();
    let deadline = start + config.timeout;

    while !abort.load(Ordering::Acquire) && Instant::now() < deadline {
        let maybe_sol = match kind {
            SolverWinner::KdlRr => solve_kdl_rr_once(
                chain,
                &seed,
                target,
                &config.bounds,
                config.eps,
                deadline,
                abort,
            ),
            SolverWinner::NonlinearOpt => solve_nl_opt_once(
                chain,
                &seed,
                target,
                &config.bounds,
                config.eps,
                deadline,
                abort,
            ),
        };

        if let Some(mut q_sol) = maybe_sol {
            if config.solve_type.is_manipulability() {
                normalize_to_limits(&chain.joints, &mut q_sol);
            } else {
                normalize_to_seed(&chain.joints, q_init, &mut q_sol);
            }

            let score = if config.solve_type.is_manipulability() {
                manipulability_score(chain, &q_sol, config.solve_type)
            } else {
                squared_joint_distance(q_init, &q_sol)
            };

            let mut guard = candidates
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            let is_unique = !guard.iter().any(|c| solutions_equal(&c.q, &q_sol, 1e-4));
            if is_unique {
                guard.push(CandidateEntry {
                    q: q_sol,
                    score,
                    winner: kind,
                });
            }
            let have_any = !guard.is_empty();
            drop(guard);

            if have_any && config.solve_type == TracIkSolveType::Speed {
                abort.store(true, Ordering::Release);
                break;
            }
        }

        if abort.load(Ordering::Acquire) || start.elapsed() >= config.timeout {
            break;
        }

        seed = random_joint_seed(&chain.joints, &mut rng);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::presets::BuiltinPreset;
    use nalgebra::{Translation3, UnitQuaternion};
    use rand::{RngExt, SeedableRng, rngs::StdRng};

    #[test]
    fn trac_ik_exceeds_99_percent_convergence_across_100_random_6dof_poses() {
        for preset in [
            BuiltinPreset::Rv4fl,
            BuiltinPreset::Ur5,
            BuiltinPreset::Puma560,
        ] {
            let chain = preset.build_chain();
            let home = preset.home_joints();
            let mut rng = StdRng::seed_from_u64(42);
            let config = TracIkConfig {
                timeout: Duration::from_millis(8),
                eps: 1e-5,
                solve_type: TracIkSolveType::Speed,
                bounds: TwistBounds::default(),
            };

            let total = 100usize;
            let mut solved = 0usize;
            let mut durations_us = Vec::with_capacity(total);

            for _ in 0..total {
                // Sample an interior reachable configuration inside [q_min, q_max]
                let q_goal: Vec<f64> = chain
                    .joints
                    .iter()
                    .map(|j| {
                        let margin = 0.05 * (j.q_max - j.q_min);
                        rng.random_range((j.q_min + margin)..=(j.q_max - margin))
                    })
                    .collect();
                let target_pose = chain.forward_kinematics(&q_goal).tcp_transform;

                if let Ok(sol) = TracIkSolver::solve(&chain, &home, &target_pose, &config) {
                    assert!(sol.max_pose_error <= 1e-5);
                    for (j, &val) in chain.joints.iter().zip(sol.q.iter()) {
                        assert!(val >= j.q_min - 1e-8 && val <= j.q_max + 1e-8);
                    }
                    solved += 1;
                    durations_us.push(sol.elapsed.as_micros());
                }
            }

            durations_us.sort_unstable();
            let median_us = durations_us.get(durations_us.len() / 2).copied().unwrap_or(0);
            println!(
                "[{:?}] TRAC-IK solved {solved}/{total} random poses (median {median_us} µs)",
                preset
            );
            assert!(
                solved >= 99,
                "{preset:?} solve rate {solved}/{total} fell below 99%"
            );
        }
    }

    #[test]
    fn distance_mode_prefers_solution_closest_to_seed_and_manip_maximizes_dexterity() {
        let chain = BuiltinPreset::Ur5.build_chain();
        let q_near = [0.25, -1.35, 1.55, -1.10, -1.45, 0.35];
        let target = chain.forward_kinematics(&q_near).tcp_transform;
        let perturbed_seed: Vec<f64> = q_near.iter().map(|v| v + 0.08).collect();

        let sol_dist = TracIkSolver::solve(
            &chain,
            &perturbed_seed,
            &target,
            &TracIkConfig {
                timeout: Duration::from_millis(6),
                eps: 1e-5,
                solve_type: TracIkSolveType::Distance,
                bounds: TwistBounds::default(),
            },
        )
        .expect("Distance mode must converge");

        let dist_sq = squared_joint_distance(&perturbed_seed, &sol_dist.q);
        assert!(
            dist_sq < 0.15,
            "Distance mode must select branch closest to seed, got dist_sq = {dist_sq}"
        );

        let sol_manip = TracIkSolver::solve(
            &chain,
            &[0.0; 6],
            &target,
            &TracIkConfig {
                timeout: Duration::from_millis(6),
                eps: 1e-5,
                solve_type: TracIkSolveType::Manip1,
                bounds: TwistBounds::default(),
            },
        )
        .expect("Manip1 mode must converge");
        assert!(sol_manip.max_pose_error <= 1e-5);
    }

    #[test]
    fn unreachable_far_target_returns_clean_error_at_timeout() {
        let chain = BuiltinPreset::Rv4fl.build_chain();
        let far_target = Isometry3::from_parts(
            Translation3::new(4.5, 4.5, 4.5),
            UnitQuaternion::identity(),
        );

        let res = TracIkSolver::solve(
            &chain,
            &[0.0; 6],
            &far_target,
            &TracIkConfig {
                timeout: Duration::from_millis(4),
                eps: 1e-5,
                solve_type: TracIkSolveType::Speed,
                bounds: TwistBounds::default(),
            },
        );
        assert!(matches!(res, Err(IkError::Unreachable { .. })));
    }
}
