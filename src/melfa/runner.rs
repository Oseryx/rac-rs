//! Deterministic 120 Hz `FixedUpdate` state-machine runner for MELFA-BASIC V programs.

use std::collections::BTreeMap;
use std::sync::atomic::AtomicBool;
use std::time::Duration;

use bevy::prelude::*;
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use web_time::Instant;

use crate::ik::{
    error::TwistBounds,
    kdl_rr::solve_kdl_rr_once,
    metrics::TracIkSolveType,
    trac_ik::{TracIkConfig, TracIkSolver},
};
use crate::kinematics::{
    RobotState,
    dh::{CartesianPose, JointType, KinematicChain},
};
use crate::melfa::{
    GripperState, PoseRegisters,
    ast::{
        BinOp, CmpOp, Condition, JointAssignRhs, MovTarget, PoseExpr, Program, ScalarExpr, Stmt,
    },
    parser::parse_program,
    trajectory::{CircularArc3d, TrapezoidalProfile, slerp_shortest},
};

/// Maximum consecutive zero-duration control-flow instructions per `FixedUpdate` tick before halting.
pub const MAX_ZERO_TIME_STEPS_PER_TICK: usize = 64;

/// Maximum per-tick single-joint jump (`radians` or `meters`) permitted during Cartesian `MVS`/`MVR`
/// tracking before faulting on a kinematic singularity / posture branch flip.
const MAX_CARTESIAN_TICK_JOINT_JUMP: f64 = 0.45;

/// Nominal 100% joint cruise rate (`rad/s`) and acceleration (`rad/s²`) for `MOV` point-to-point motion.
const NOMINAL_JOINT_VEL_RAD_S: f64 = 2.2;
const NOMINAL_JOINT_ACCEL_RAD_S2: f64 = 6.5;

/// Nominal 100% Cartesian linear acceleration (`m/s²`) for `MVS` / `MVR` interpolation.
const NOMINAL_CARTESIAN_ACCEL_M_S2: f64 = 1.5;

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum RunnerStatus {
    #[default]
    Stopped,
    Running,
    Paused,
    /// Executes a single instruction (including its motion/`DLY` profile) and returns to `Paused`.
    Stepping,
    Completed,
    Fault {
        line: usize,
        message: String,
    },
}

impl RunnerStatus {
    pub fn is_active(&self) -> bool {
        matches!(self, Self::Running | Self::Stepping)
    }

    pub fn label(&self) -> &'static str {
        match self {
            Self::Stopped => "Stopped",
            Self::Running => "Running",
            Self::Paused => "Paused",
            Self::Stepping => "Step",
            Self::Completed => "Completed",
            Self::Fault { .. } => "FAULT",
        }
    }
}

#[derive(Debug, Clone)]
pub struct ForFrame {
    pub var: String,
    pub end: f64,
    pub step: f64,
    pub body_pc: usize,
    pub after_next_pc: usize,
}

#[derive(Debug, Clone)]
pub enum ActiveAction {
    Dwell {
        remaining_s: f64,
    },
    JointMove {
        q_start: Vec<f64>,
        q_end: Vec<f64>,
        profile: TrapezoidalProfile,
        tau: f64,
    },
    LinearMove {
        p0: Vector3<f64>,
        q0_rot: UnitQuaternion<f64>,
        p1: Vector3<f64>,
        q1_rot: UnitQuaternion<f64>,
        profile: TrapezoidalProfile,
        tau: f64,
    },
    CircularMove {
        arc: CircularArc3d,
        profile: TrapezoidalProfile,
        tau: f64,
    },
}

/// Resource owning the compiled MELFA-BASIC V program, controller registers, and execution cursor.
#[derive(Resource, Debug, Clone)]
pub struct MelfaRunner {
    pub source_code: String,
    pub program: Program,
    pub status: RunnerStatus,
    pub pc: usize,
    pub active_line: Option<usize>,
    /// Linear Cartesian speed (`SPD`) in `mm/s`.
    pub spd_mm_s: f64,
    /// Global override (`OVRD`) in `[1.0, 100.0] %`.
    pub ovrd_pct: f64,
    /// Joint-interpolated override (`JOVRD`) in `[1.0, 100.0] %`.
    pub jovrd_pct: f64,
    pub accel_pct: f64,
    pub decel_pct: f64,
    pub servo_on: bool,
    pub cnt_enabled: bool,
    pub num_vars: BTreeMap<String, f64>,
    pub joint_vars: BTreeMap<String, Vec<f64>>,
    /// Virtual 16-bit digital inputs `M_IN(1..16)` (bit `b - 1`).
    pub m_in_bits: u16,
    /// Virtual 16-bit digital outputs `M_OUT(1..16)` (bit `b - 1`).
    pub m_out_bits: u16,
    pub for_stack: Vec<ForFrame>,
    pub call_stack: Vec<usize>,
    pub active_action: Option<ActiveAction>,
    pub console_log: Vec<String>,
}

impl Default for MelfaRunner {
    fn default() -> Self {
        let default_src = crate::melfa::SampleProgram::PickAndPlace.source().to_string();
        let program = parse_program(&default_src).unwrap_or_default();
        Self {
            source_code: default_src,
            program,
            status: RunnerStatus::Stopped,
            pc: 0,
            active_line: None,
            spd_mm_s: 250.0,
            ovrd_pct: 100.0,
            jovrd_pct: 100.0,
            accel_pct: 100.0,
            decel_pct: 100.0,
            servo_on: true,
            cnt_enabled: false,
            num_vars: BTreeMap::new(),
            joint_vars: BTreeMap::new(),
            m_in_bits: 0,
            m_out_bits: 0,
            for_stack: Vec::new(),
            call_stack: Vec::new(),
            active_action: None,
            console_log: vec!["Controller ready (120 Hz FixedUpdate).".into()],
        }
    }
}

impl MelfaRunner {
    pub fn with_source(source: impl Into<String>) -> Self {
        let source_code = source.into();
        let program = parse_program(&source_code).unwrap_or_default();
        Self {
            source_code,
            program,
            ..Default::default()
        }
    }

    pub fn is_cartesian_linear_motion(&self) -> bool {
        matches!(
            self.active_action,
            Some(ActiveAction::LinearMove { .. } | ActiveAction::CircularMove { .. })
        )
    }

    pub fn m_in(&self, bit_1_based: usize) -> bool {
        if !(1..=16).contains(&bit_1_based) {
            return false;
        }
        ((self.m_in_bits >> (bit_1_based - 1)) & 1) != 0
    }

    pub fn set_m_in(&mut self, bit_1_based: usize, high: bool) {
        if (1..=16).contains(&bit_1_based) {
            let mask = 1u16 << (bit_1_based - 1);
            if high {
                self.m_in_bits |= mask;
            } else {
                self.m_in_bits &= !mask;
            }
        }
    }

    pub fn m_out(&self, bit_1_based: usize) -> bool {
        if !(1..=16).contains(&bit_1_based) {
            return false;
        }
        ((self.m_out_bits >> (bit_1_based - 1)) & 1) != 0
    }

    fn set_m_out(&mut self, bit_1_based: usize, high: bool) {
        if (1..=16).contains(&bit_1_based) {
            let mask = 1u16 << (bit_1_based - 1);
            if high {
                self.m_out_bits |= mask;
            } else {
                self.m_out_bits &= !mask;
            }
        }
    }

    fn log(&mut self, msg: impl Into<String>) {
        if self.console_log.len() >= 120 {
            self.console_log.remove(0);
        }
        self.console_log.push(msg.into());
    }

    /// Re-parses `self.source_code`, resetting the execution cursor on success or entering `Fault` on syntax error.
    pub fn compile_source(&mut self) -> bool {
        match parse_program(&self.source_code) {
            Ok(prog) => {
                let count = prog.instructions.len();
                self.program = prog;
                self.reset_cursor();
                self.log(format!("Compiled OK ({count} instructions)."));
                true
            }
            Err(err) => {
                self.program = Program::default();
                self.active_action = None;
                self.active_line = Some(err.line);
                self.status = RunnerStatus::Fault {
                    line: err.line,
                    message: err.message.clone(),
                };
                self.log(format!("Syntax error on line {}: {}", err.line, err.message));
                false
            }
        }
    }

    /// Resets `pc`, stacks, and active motion while preserving `ovrd_pct` and `source_code`.
    pub fn reset_cursor(&mut self) {
        self.pc = 0;
        self.active_line = self.program.instructions.first().map(|i| i.source_line);
        self.active_action = None;
        self.for_stack.clear();
        self.call_stack.clear();
        self.num_vars.clear();
        self.servo_on = true;
        self.status = RunnerStatus::Stopped;
    }

    /// Compiles (if Stopped/Completed/Fault) and starts continuous execution.
    pub fn start_or_resume(&mut self) {
        match self.status {
            RunnerStatus::Paused => {
                self.status = RunnerStatus::Running;
                self.log("Resumed execution.");
            }
            RunnerStatus::Running => {}
            RunnerStatus::Stepping => {
                self.status = RunnerStatus::Running;
            }
            RunnerStatus::Stopped | RunnerStatus::Completed | RunnerStatus::Fault { .. } => {
                if self.compile_source() {
                    if self.program.is_empty() {
                        self.status = RunnerStatus::Completed;
                    } else {
                        self.status = RunnerStatus::Running;
                        self.log("Started MELFA program.");
                    }
                }
            }
        }
    }

    pub fn pause(&mut self) {
        if matches!(self.status, RunnerStatus::Running | RunnerStatus::Stepping) {
            self.status = RunnerStatus::Paused;
            self.log("Paused.");
        }
    }

    /// Executes a single logical statement (or finishes the in-progress motion) then pauses.
    pub fn step_once(&mut self) {
        if matches!(
            self.status,
            RunnerStatus::Stopped | RunnerStatus::Completed | RunnerStatus::Fault { .. }
        ) && !self.compile_source()
        {
            return;
        }
        if self.program.is_empty() {
            self.status = RunnerStatus::Completed;
            return;
        }
        self.status = RunnerStatus::Stepping;
    }

    /// Runs a one-off interactive `MOV <pose>` or `MVS <pose>` command (e.g. from the Pose Registers panel).
    pub fn run_immediate_snippet(&mut self, snippet: &str) {
        match parse_program(snippet) {
            Ok(prog) => {
                self.program = prog;
                self.pc = 0;
                self.active_action = None;
                self.for_stack.clear();
                self.call_stack.clear();
                self.servo_on = true;
                self.status = RunnerStatus::Running;
                self.log(format!("Executing immediate command: {snippet}"));
            }
            Err(err) => {
                self.status = RunnerStatus::Fault {
                    line: err.line,
                    message: err.message,
                };
            }
        }
    }

    fn fault(&mut self, line: usize, message: impl Into<String>) {
        let msg = message.into();
        self.active_action = None;
        self.active_line = Some(line);
        self.log(format!("FAULT (Line {line}): {msg}"));
        self.status = RunnerStatus::Fault { line, message: msg };
    }

    /// Advances the MELFA state machine by one deterministic `dt` (`FixedUpdate` step, e.g. `1/120 s`).
    pub fn tick(
        &mut self,
        dt: f64,
        robot: &mut RobotState,
        poses: &mut PoseRegisters,
        gripper: &mut GripperState,
    ) {
        if !self.status.is_active() {
            return;
        }

        // 1. If a motion or dwell is currently in flight, advance it by `dt`.
        if self.active_action.is_some() {
            self.advance_active_action(dt, robot);
            return;
        }

        // 2. Otherwise dispatch control-flow / register instructions up to the tight-loop budget.
        let mut zero_time_steps = 0usize;

        while self.status.is_active() && self.active_action.is_none() {
            if self.pc >= self.program.instructions.len() {
                self.status = RunnerStatus::Completed;
                self.active_line = None;
                self.log("Program completed.");
                return;
            }

            if zero_time_steps >= MAX_ZERO_TIME_STEPS_PER_TICK {
                let line = self.program.instructions[self.pc].source_line;
                self.fault(
                    line,
                    format!(
                        "Tight-loop guard triggered: exceeded {MAX_ZERO_TIME_STEPS_PER_TICK} consecutive control-flow steps in one tick without motion, DLY, or END."
                    ),
                );
                return;
            }

            let inst = self.program.instructions[self.pc].clone();
            let line = inst.source_line;
            self.active_line = Some(line);

            match self.execute_instruction(&inst.stmt, line, robot, poses, gripper) {
                Ok(StepYield::ContinueImmediate) => {
                    zero_time_steps += 1;
                    if self.status == RunnerStatus::Stepping && self.active_action.is_none() {
                        // Single-stepped a non-motion instruction: pause on the newly reached line.
                        self.active_line = self
                            .program
                            .instructions
                            .get(self.pc)
                            .map(|next_i| next_i.source_line);
                        self.status = RunnerStatus::Paused;
                        return;
                    }
                }
                Ok(StepYield::WaitNextTick) => {
                    // `WAIT <cond>` is false on this tick; yield cleanly until next FixedUpdate tick.
                    return;
                }
                Ok(StepYield::StartedAction) => {
                    // Immediately advance the newly initialized motion/dwell by this tick's `dt`.
                    self.advance_active_action(dt, robot);
                    return;
                }
                Ok(StepYield::Halted) => {
                    self.status = RunnerStatus::Completed;
                    self.active_line = None;
                    self.log("Program ended.");
                    return;
                }
                Err(msg) => {
                    self.fault(line, msg);
                    return;
                }
            }
        }
    }

    fn advance_active_action(&mut self, dt: f64, robot: &mut RobotState) {
        let Some(mut action) = self.active_action.take() else {
            return;
        };
        let line = self.active_line.unwrap_or(1);
        let ovrd_scale = (self.ovrd_pct / 100.0).clamp(0.01, 1.0);

        let finished = match &mut action {
            ActiveAction::Dwell { remaining_s } => {
                *remaining_s -= dt;
                *remaining_s <= 1e-9
            }
            ActiveAction::JointMove {
                q_start,
                q_end,
                profile,
                tau,
            } => {
                *tau += dt * ovrd_scale;
                let sample = profile.sample(*tau);
                for ((dst, &qs), &qe) in robot
                    .joint_positions
                    .iter_mut()
                    .zip(q_start.iter())
                    .zip(q_end.iter())
                {
                    *dst = (1.0 - sample.s) * qs + sample.s * qe;
                }
                robot.refresh_kinematics();
                sample.finished
            }
            ActiveAction::LinearMove {
                p0,
                q0_rot,
                p1,
                q1_rot,
                profile,
                tau,
            } => {
                *tau += dt * ovrd_scale;
                let sample = profile.sample(*tau);
                let p_interp = (1.0 - sample.s) * (*p0) + sample.s * (*p1);
                let r_interp = slerp_shortest(q0_rot, q1_rot, sample.s);
                let target_iso = Isometry3::from_parts(Translation3::from(p_interp), r_interp);

                match solve_cartesian_step_ik(&robot.chain, &robot.joint_positions, &target_iso) {
                    Ok(q_next) => {
                        robot.joint_positions = q_next;
                        robot.refresh_kinematics();
                        sample.finished
                    }
                    Err(reason) => {
                        self.fault(line, reason);
                        return;
                    }
                }
            }
            ActiveAction::CircularMove { arc, profile, tau } => {
                *tau += dt * ovrd_scale;
                let sample = profile.sample(*tau);
                let target_iso = arc.sample_pose(sample.s);

                match solve_cartesian_step_ik(&robot.chain, &robot.joint_positions, &target_iso) {
                    Ok(q_next) => {
                        robot.joint_positions = q_next;
                        robot.refresh_kinematics();
                        sample.finished
                    }
                    Err(reason) => {
                        self.fault(line, reason);
                        return;
                    }
                }
            }
        };

        if finished {
            self.pc += 1;
            if self.status == RunnerStatus::Stepping {
                if self.pc >= self.program.instructions.len() {
                    self.status = RunnerStatus::Completed;
                    self.active_line = None;
                } else {
                    self.active_line = Some(self.program.instructions[self.pc].source_line);
                    self.status = RunnerStatus::Paused;
                }
            } else if self.pc >= self.program.instructions.len() {
                self.status = RunnerStatus::Completed;
                self.active_line = None;
                self.log("Program completed.");
            } else {
                self.active_line = Some(self.program.instructions[self.pc].source_line);
            }
        } else {
            self.active_action = Some(action);
        }
    }

    fn execute_instruction(
        &mut self,
        stmt: &Stmt,
        _line: usize,
        robot: &mut RobotState,
        poses: &mut PoseRegisters,
        gripper: &mut GripperState,
    ) -> Result<StepYield, String> {
        match stmt {
            Stmt::DefPos(names) => {
                for name in names {
                    poses.poses.entry(name.clone()).or_insert(robot.tcp_pose);
                }
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::DefNum(names) => {
                for name in names {
                    self.num_vars.entry(name.clone()).or_insert(0.0);
                }
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::DefChar(_) | Stmt::DefIo { .. } | Stmt::Torq { .. } | Stmt::Label(_) => {
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Cnt { enabled } => {
                let v = self.eval_scalar(enabled)?;
                self.cnt_enabled = v.abs() > 0.5;
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::AssignPose { name, expr } => {
                let val = self.eval_pose(expr, robot, poses)?;
                poses.poses.insert(name.clone(), val);
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::AssignJoint { name, rhs } => {
                let rads = match rhs {
                    JointAssignRhs::CurrentJoints => robot.joint_positions.clone(),
                    JointAssignRhs::Degrees(exprs) => {
                        let mut out = Vec::with_capacity(robot.chain.dof());
                        for (idx, joint) in robot.chain.joints.iter().enumerate() {
                            let raw = if let Some(ex) = exprs.get(idx) {
                                self.eval_scalar(ex)?
                            } else {
                                0.0
                            };
                            let val = match joint.joint_type {
                                JointType::Revolute => raw.to_radians(),
                                JointType::Prismatic => raw * 1e-3,
                            };
                            out.push(joint.clamp_q(val));
                        }
                        out
                    }
                };
                self.joint_vars.insert(name.clone(), rads);
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::AssignNum { name, expr } => {
                let v = self.eval_scalar(expr)?;
                self.num_vars.insert(name.clone(), v);
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::AssignOut { bit, expr } => {
                let v = self.eval_scalar(expr)?;
                self.set_m_out(*bit, v.abs() > 0.5);
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Spd(expr) => {
                let v = self.eval_scalar(expr)?;
                if v <= 0.0 {
                    return Err(format!("SPD must be > 0 mm/s (got {v:.2})."));
                }
                self.spd_mm_s = v.clamp(1.0, 5000.0);
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Ovrd(expr) => {
                let v = self.eval_scalar(expr)?;
                self.ovrd_pct = v.clamp(1.0, 100.0);
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Jovrd(expr) => {
                let v = self.eval_scalar(expr)?;
                self.jovrd_pct = v.clamp(1.0, 100.0);
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Accel {
                accel_pct,
                decel_pct,
            } => {
                let a = self.eval_scalar(accel_pct)?.clamp(1.0, 100.0);
                let d = match decel_pct {
                    Some(ex) => self.eval_scalar(ex)?.clamp(1.0, 100.0),
                    None => a,
                };
                self.accel_pct = a;
                self.decel_pct = d;
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Servo(on) => {
                self.servo_on = *on;
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Dly(expr) => {
                let secs = self.eval_scalar(expr)?;
                if secs <= 1e-9 {
                    self.pc += 1;
                    Ok(StepYield::ContinueImmediate)
                } else {
                    self.active_action = Some(ActiveAction::Dwell { remaining_s: secs });
                    Ok(StepYield::StartedAction)
                }
            }
            Stmt::HOpen(hand) => {
                gripper.set_open(*hand, true);
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::HClose(hand) => {
                gripper.set_open(*hand, false);
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Mov {
                target,
                tool_z_offset_mm,
            } => {
                if !self.servo_on {
                    return Err("Cannot execute MOV while SERVO is OFF (execute 'SERVO ON' first).".into());
                }
                let q_start = robot.joint_positions.clone();
                let q_end = match target {
                    MovTarget::JointVar(jname) => {
                        let Some(jvec) = self.joint_vars.get(jname) else {
                            return Err(format!("Undefined joint variable '{jname}'."));
                        };
                        if tool_z_offset_mm.is_some() {
                            return Err("TOOL-Z offset is only supported on Cartesian poses, not joint variables.".into());
                        }
                        robot.chain.clamp_joints(jvec)
                    }
                    MovTarget::Pose(pexpr) => {
                        let base_pose = self.eval_pose(pexpr, robot, poses)?;
                        let target_iso = self.apply_tool_z_offset(base_pose.to_isometry(), tool_z_offset_mm)?;
                        let config = TracIkConfig {
                            timeout: Duration::from_millis(12),
                            eps: 1e-5,
                            solve_type: TracIkSolveType::Distance,
                            bounds: TwistBounds::auto_for_dof(robot.chain.dof()),
                        };
                        TracIkSolver::solve(&robot.chain, &q_start, &target_iso, &config)
                            .map(|sol| sol.q)
                            .map_err(|_| {
                                let p = CartesianPose::from_isometry(&target_iso);
                                format!(
                                    "MOV target ({:.1}, {:.1}, {:.1}) mm is unreachable or exceeds joint limits.",
                                    p.xyz_mm[0], p.xyz_mm[1], p.xyz_mm[2]
                                )
                            })?
                    }
                };

                let max_dq = q_start
                    .iter()
                    .zip(q_end.iter())
                    .fold(0.0_f64, |acc, (a, b)| acc.max((b - a).abs()));
                let jovrd_scale = (self.jovrd_pct / 100.0).clamp(0.01, 1.0);
                let v_nom = NOMINAL_JOINT_VEL_RAD_S * jovrd_scale;
                let a_nom = NOMINAL_JOINT_ACCEL_RAD_S2 * (self.accel_pct / 100.0).clamp(0.05, 1.0);
                let d_nom = NOMINAL_JOINT_ACCEL_RAD_S2 * (self.decel_pct / 100.0).clamp(0.05, 1.0);
                let profile = TrapezoidalProfile::new(max_dq, v_nom, a_nom, d_nom);

                self.active_action = Some(ActiveAction::JointMove {
                    q_start,
                    q_end,
                    profile,
                    tau: 0.0,
                });
                Ok(StepYield::StartedAction)
            }
            Stmt::Mvs {
                target,
                tool_z_offset_mm,
            } => {
                if !self.servo_on {
                    return Err("Cannot execute MVS while SERVO is OFF (execute 'SERVO ON' first).".into());
                }
                let start_iso = robot.fk_cache.tcp_transform;
                let base_pose = self.eval_pose(target, robot, poses)?;
                let end_iso = self.apply_tool_z_offset(base_pose.to_isometry(), tool_z_offset_mm)?;

                let p0 = start_iso.translation.vector;
                let p1 = end_iso.translation.vector;
                let linear_dist_m = (p1 - p0).norm();
                let rot_angle_rad = slerp_angle(&start_iso.rotation, &end_iso.rotation);
                // Equivalent metric distance so pure-orientation MVS reorientations still take finite time
                let effective_dist_m = linear_dist_m.max(rot_angle_rad * 0.12);

                let v_nom_m_s = (self.spd_mm_s * 1e-3).max(1e-3);
                let a_nom = NOMINAL_CARTESIAN_ACCEL_M_S2 * (self.accel_pct / 100.0).clamp(0.05, 1.0);
                let d_nom = NOMINAL_CARTESIAN_ACCEL_M_S2 * (self.decel_pct / 100.0).clamp(0.05, 1.0);
                let profile = TrapezoidalProfile::new(effective_dist_m, v_nom_m_s, a_nom, d_nom);

                self.active_action = Some(ActiveAction::LinearMove {
                    p0,
                    q0_rot: start_iso.rotation,
                    p1,
                    q1_rot: end_iso.rotation,
                    profile,
                    tau: 0.0,
                });
                Ok(StepYield::StartedAction)
            }
            Stmt::Mvr { p1, p2, p3 } => {
                if !self.servo_on {
                    return Err("Cannot execute MVR while SERVO is OFF (execute 'SERVO ON' first).".into());
                }
                let iso1 = self.eval_pose(p1, robot, poses)?.to_isometry();
                let iso2 = self.eval_pose(p2, robot, poses)?.to_isometry();
                let iso3 = self.eval_pose(p3, robot, poses)?.to_isometry();
                let arc = CircularArc3d::from_three_poses(&iso1, &iso2, &iso3)
                    .map_err(|e| e.to_string())?;

                let v_nom_m_s = (self.spd_mm_s * 1e-3).max(1e-3);
                let a_nom = NOMINAL_CARTESIAN_ACCEL_M_S2 * (self.accel_pct / 100.0).clamp(0.05, 1.0);
                let d_nom = NOMINAL_CARTESIAN_ACCEL_M_S2 * (self.decel_pct / 100.0).clamp(0.05, 1.0);
                let profile = TrapezoidalProfile::new(arc.arc_length_m, v_nom_m_s, a_nom, d_nom);

                self.active_action = Some(ActiveAction::CircularMove {
                    arc,
                    profile,
                    tau: 0.0,
                });
                Ok(StepYield::StartedAction)
            }
            Stmt::Goto { target_pc, .. } => {
                self.pc = *target_pc;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Gosub { target_pc, .. } => {
                if self.call_stack.len() >= 32 {
                    return Err("GOSUB call stack overflow (>32 nested subroutines).".into());
                }
                self.call_stack.push(self.pc + 1);
                self.pc = *target_pc;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Return => {
                let Some(ret_pc) = self.call_stack.pop() else {
                    return Err("RETURN executed without an active GOSUB call.".into());
                };
                self.pc = ret_pc;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::IfThen { cond, false_pc } => {
                if self.eval_condition(cond)? {
                    self.pc += 1;
                } else {
                    self.pc = *false_pc;
                }
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Else { endif_pc } => {
                self.pc = *endif_pc;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::EndIf => {
                self.pc += 1;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::For {
                var,
                start,
                end,
                step,
                after_next_pc,
            } => {
                let s_val = self.eval_scalar(start)?;
                let e_val = self.eval_scalar(end)?;
                let step_val = self.eval_scalar(step)?;
                if step_val.abs() < 1e-12 {
                    return Err(format!("FOR '{var}' STEP cannot be 0."));
                }
                self.num_vars.insert(var.clone(), s_val);

                let in_bounds = if step_val > 0.0 {
                    s_val <= e_val + 1e-9
                } else {
                    s_val >= e_val - 1e-9
                };

                if in_bounds {
                    // Replace any stale frame for the same variable (if jumped out of earlier)
                    self.for_stack.retain(|f| &f.var != var);
                    self.for_stack.push(ForFrame {
                        var: var.clone(),
                        end: e_val,
                        step: step_val,
                        body_pc: self.pc + 1,
                        after_next_pc: *after_next_pc,
                    });
                    self.pc += 1;
                } else {
                    self.pc = *after_next_pc;
                }
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Next { .. } => {
                let Some(mut frame) = self.for_stack.pop() else {
                    return Err("NEXT executed without an active FOR loop.".into());
                };
                let cur = self.num_vars.get(&frame.var).copied().unwrap_or(0.0);
                let next_val = cur + frame.step;
                self.num_vars.insert(frame.var.clone(), next_val);

                let keep_looping = if frame.step > 0.0 {
                    next_val <= frame.end + 1e-9
                } else {
                    next_val >= frame.end - 1e-9
                };

                if keep_looping {
                    let body = frame.body_pc;
                    // Refresh `frame.end` untouched and push back onto loop stack
                    let _ = &mut frame;
                    self.for_stack.push(frame);
                    self.pc = body;
                } else {
                    self.pc = frame.after_next_pc;
                }
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::While {
                cond,
                after_wend_pc,
            } => {
                if self.eval_condition(cond)? {
                    self.pc += 1;
                } else {
                    self.pc = *after_wend_pc;
                }
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Wend { while_pc } => {
                self.pc = *while_pc;
                Ok(StepYield::ContinueImmediate)
            }
            Stmt::Wait { cond } => {
                if self.eval_condition(cond)? {
                    self.pc += 1;
                    Ok(StepYield::ContinueImmediate)
                } else {
                    Ok(StepYield::WaitNextTick)
                }
            }
            Stmt::End => Ok(StepYield::Halted),
        }
    }

    fn apply_tool_z_offset(
        &self,
        iso: Isometry3<f64>,
        tool_z_offset_mm: &Option<ScalarExpr>,
    ) -> Result<Isometry3<f64>, String> {
        match tool_z_offset_mm {
            Some(ex) => {
                let z_mm = self.eval_scalar(ex)?;
                Ok(iso * Isometry3::translation(0.0, 0.0, z_mm * 1e-3))
            }
            None => Ok(iso),
        }
    }

    pub fn eval_pose(
        &self,
        expr: &PoseExpr,
        robot: &RobotState,
        poses: &PoseRegisters,
    ) -> Result<CartesianPose, String> {
        match expr {
            PoseExpr::Var(name) => poses
                .poses
                .get(name)
                .copied()
                .ok_or_else(|| format!("Undefined pose variable '{name}' (define or teach it first).")),
            PoseExpr::CurrentPose => Ok(robot.tcp_pose),
            PoseExpr::Literal(coords) => {
                let x = self.eval_scalar(&coords[0])?;
                let y = self.eval_scalar(&coords[1])?;
                let z = self.eval_scalar(&coords[2])?;
                let a = self.eval_scalar(&coords[3])?;
                let b = self.eval_scalar(&coords[4])?;
                let c = self.eval_scalar(&coords[5])?;
                Ok(CartesianPose {
                    xyz_mm: [x, y, z],
                    abc_deg: [a, b, c],
                })
            }
            PoseExpr::WorldAdd(lhs, rhs) => {
                let a = self.eval_pose(lhs, robot, poses)?;
                let b = self.eval_pose(rhs, robot, poses)?;
                Ok(CartesianPose {
                    xyz_mm: [
                        a.xyz_mm[0] + b.xyz_mm[0],
                        a.xyz_mm[1] + b.xyz_mm[1],
                        a.xyz_mm[2] + b.xyz_mm[2],
                    ],
                    abc_deg: [
                        a.abc_deg[0] + b.abc_deg[0],
                        a.abc_deg[1] + b.abc_deg[1],
                        a.abc_deg[2] + b.abc_deg[2],
                    ],
                })
            }
            PoseExpr::WorldSub(lhs, rhs) => {
                let a = self.eval_pose(lhs, robot, poses)?;
                let b = self.eval_pose(rhs, robot, poses)?;
                Ok(CartesianPose {
                    xyz_mm: [
                        a.xyz_mm[0] - b.xyz_mm[0],
                        a.xyz_mm[1] - b.xyz_mm[1],
                        a.xyz_mm[2] - b.xyz_mm[2],
                    ],
                    abc_deg: [
                        a.abc_deg[0] - b.abc_deg[0],
                        a.abc_deg[1] - b.abc_deg[1],
                        a.abc_deg[2] - b.abc_deg[2],
                    ],
                })
            }
            PoseExpr::ToolMul(lhs, rhs) => {
                let iso_a = self.eval_pose(lhs, robot, poses)?.to_isometry();
                let iso_b = self.eval_pose(rhs, robot, poses)?.to_isometry();
                Ok(CartesianPose::from_isometry(&(iso_a * iso_b)))
            }
        }
    }

    pub fn eval_condition(&self, cond: &Condition) -> Result<bool, String> {
        let l = self.eval_scalar(&cond.lhs)?;
        let r = self.eval_scalar(&cond.rhs)?;
        let ok = match cond.op {
            CmpOp::Eq => (l - r).abs() <= 1e-7,
            CmpOp::Ne => (l - r).abs() > 1e-7,
            CmpOp::Lt => l < r - 1e-9,
            CmpOp::Le => l <= r + 1e-9,
            CmpOp::Gt => l > r + 1e-9,
            CmpOp::Ge => l >= r - 1e-9,
        };
        Ok(ok)
    }

    pub fn eval_scalar(&self, expr: &ScalarExpr) -> Result<f64, String> {
        match expr {
            ScalarExpr::Number(v) => Ok(*v),
            ScalarExpr::Var(name) => self
                .num_vars
                .get(name)
                .copied()
                .ok_or_else(|| format!("Undefined numeric variable '{name}'.")),
            ScalarExpr::DigitalIn(bit) => Ok(if self.m_in(*bit) { 1.0 } else { 0.0 }),
            ScalarExpr::Neg(inner) => Ok(-self.eval_scalar(inner)?),
            ScalarExpr::Binary { op, lhs, rhs } => {
                let a = self.eval_scalar(lhs)?;
                let b = self.eval_scalar(rhs)?;
                match op {
                    BinOp::Add => Ok(a + b),
                    BinOp::Sub => Ok(a - b),
                    BinOp::Mul => Ok(a * b),
                    BinOp::Div => {
                        if b.abs() < 1e-12 {
                            Err("Division by zero in MELFA expression.".into())
                        } else {
                            Ok(a / b)
                        }
                    }
                }
            }
        }
    }
}

enum StepYield {
    ContinueImmediate,
    WaitNextTick,
    StartedAction,
    Halted,
}

fn slerp_angle(q0: &UnitQuaternion<f64>, q1: &UnitQuaternion<f64>) -> f64 {
    let dot = q0.coords.dot(&q1.coords).abs().clamp(0.0, 1.0);
    2.0 * dot.acos()
}

/// Solves a differential Cartesian step (`MVS` / `MVR`) seeded from `q_prev` while enforcing
/// posture-branch continuity (`||q_next - q_prev||_inf <= MAX_CARTESIAN_TICK_JOINT_JUMP`).
fn solve_cartesian_step_ik(
    chain: &KinematicChain,
    q_prev: &[f64],
    target_iso: &Isometry3<f64>,
) -> Result<Vec<f64>, String> {
    let bounds = TwistBounds::auto_for_dof(chain.dof());
    // Fast local damped-Jacobian tracking (~5-15 µs) keeps `MVS` strictly on the current posture branch.
    let abort = AtomicBool::new(false);
    let fast_deadline = Instant::now() + Duration::from_micros(450);
    if let Some(mut q_fast) = solve_kdl_rr_once(
        chain,
        q_prev,
        target_iso,
        &bounds,
        1e-5,
        fast_deadline,
        &abort,
    ) {
        normalize_near_prev(chain, q_prev, &mut q_fast);
        let max_jump = max_abs_diff(q_prev, &q_fast);
        if max_jump <= MAX_CARTESIAN_TICK_JOINT_JUMP {
            return Ok(q_fast);
        }
    }

    // Fallback to concurrent Distance TRAC-IK if a joint slid along a box limit.
    let config = TracIkConfig {
        timeout: Duration::from_millis(4),
        eps: 1e-5,
        solve_type: TracIkSolveType::Distance,
        bounds,
    };

    match TracIkSolver::solve(chain, q_prev, target_iso, &config) {
        Ok(sol) => {
            let max_jump = max_abs_diff(q_prev, &sol.q);
            if max_jump > MAX_CARTESIAN_TICK_JOINT_JUMP {
                Err(format!(
                    "Cartesian path crossed a kinematic singularity or joint limit (joint jump {:.1}° exceeds safe step limit).",
                    max_jump.to_degrees()
                ))
            } else {
                Ok(sol.q)
            }
        }
        Err(_) => {
            let p = CartesianPose::from_isometry(target_iso);
            Err(format!(
                "Cartesian path left workspace reach at ({:.1}, {:.1}, {:.1}) mm.",
                p.xyz_mm[0], p.xyz_mm[1], p.xyz_mm[2]
            ))
        }
    }
}

fn normalize_near_prev(chain: &KinematicChain, q_prev: &[f64], q_sol: &mut [f64]) {
    const TAU: f64 = std::f64::consts::TAU;
    for ((j, &prev), val) in chain.joints.iter().zip(q_prev.iter()).zip(q_sol.iter_mut()) {
        if j.joint_type == JointType::Revolute {
            let diff = *val - prev;
            let cand = prev + (diff - (diff / TAU).round() * TAU);
            if cand >= j.q_min && cand <= j.q_max {
                *val = cand;
            }
        }
    }
}

fn max_abs_diff(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b.iter())
        .fold(0.0_f64, |acc, (x, y)| acc.max((y - x).abs()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::presets::BuiltinPreset;

    #[test]
    fn mvs_maintains_sub_tenth_millimeter_straight_line_collinearity_and_updates_gripper() {
        let mut robot = RobotState::from_preset(BuiltinPreset::Rv4fl);
        let mut poses = PoseRegisters::from_preset_robot(&robot);
        let mut gripper = GripperState::default();
        // Define two well-separated interior workspace poses on RV-4FL
        let mut runner = MelfaRunner::with_source(
            r#"
            SERVO ON
            OVRD 100
            SPD 240
            P1 = (320.0, -90.0, 380.0, 180.0, 0.0, 180.0)
            P2 = (360.0,  90.0, 320.0, 180.0, 0.0, 180.0)
            MOV P1
            HCLOSE 1
            DLY 0.05
            MVS P2
            HOPEN 1
            END
        "#,
        );

        runner.start_or_resume();
        let dt = 1.0 / 120.0;
        let p1_m = Vector3::new(0.320, -0.090, 0.380);
        let p2_m = Vector3::new(0.360, 0.090, 0.320);
        let seg = p2_m - p1_m;
        let seg_len = seg.norm();
        let seg_dir = seg / seg_len;

        let mut saw_closed_gripper = false;
        let mut mvs_samples = 0usize;
        let mut max_cross_track_mm = 0.0_f64;

        for _ in 0..1200 {
            let was_linear = runner.is_cartesian_linear_motion();
            runner.tick(dt, &mut robot, &mut poses, &mut gripper);
            if !gripper.is_open(1) {
                saw_closed_gripper = true;
            }
            if was_linear || runner.is_cartesian_linear_motion() {
                let p = robot.fk_cache.tcp_transform.translation.vector;
                let rel = p - p1_m;
                let proj = rel.dot(&seg_dir).clamp(0.0, seg_len);
                let closest = p1_m + proj * seg_dir;
                let cross_mm = (p - closest).norm() * 1e3;
                max_cross_track_mm = max_cross_track_mm.max(cross_mm);
                mvs_samples += 1;
            }
            if runner.status == RunnerStatus::Completed {
                break;
            }
            if let RunnerStatus::Fault { line, message } = &runner.status {
                panic!("Unexpected fault on line {line}: {message}");
            }
        }

        assert_eq!(runner.status, RunnerStatus::Completed);
        assert!(saw_closed_gripper, "HCLOSE 1 must close hand 1 mid-program");
        assert!(gripper.is_open(1), "HOPEN 1 must reopen hand 1 at end");
        assert!(mvs_samples > 20, "MVS must span multiple FixedUpdate ticks");
        assert!(
            max_cross_track_mm < 0.1,
            "MVS cross-track error {max_cross_track_mm:.5} mm exceeded 0.1 mm spec"
        );
    }

    #[test]
    fn tight_infinite_goto_loop_triggers_instruction_budget_fault_without_hanging() {
        let mut robot = RobotState::from_preset(BuiltinPreset::Ur5);
        let mut poses = PoseRegisters::from_preset_robot(&robot);
        let mut gripper = GripperState::default();
        let mut runner = MelfaRunner::with_source("*SPIN\nGOTO *SPIN\nEND");

        runner.start_or_resume();
        runner.tick(1.0 / 120.0, &mut robot, &mut poses, &mut gripper);

        match &runner.status {
            RunnerStatus::Fault { line, message } => {
                assert!(*line == 1 || *line == 2);
                assert!(message.contains("Tight-loop guard"));
            }
            other => panic!("Expected Fault from tight GOTO loop, got {other:?}"),
        }
    }

    #[test]
    fn unreachable_mid_line_mvs_halts_into_fault_on_exact_source_line() {
        let mut robot = RobotState::from_preset(BuiltinPreset::Rv4fl);
        let mut poses = PoseRegisters::from_preset_robot(&robot);
        let mut gripper = GripperState::default();
        let mut runner = MelfaRunner::with_source(
            "10 P1 = P_CURR\n20 P_FAR = (4000, 0, 4000, 180, 0, 0)\n30 MVS P_FAR\n40 END",
        );

        runner.start_or_resume();

        for _ in 0..300 {
            runner.tick(1.0 / 120.0, &mut robot, &mut poses, &mut gripper);
            if matches!(runner.status, RunnerStatus::Fault { .. }) {
                break;
            }
        }

        match &runner.status {
            RunnerStatus::Fault { line, .. } => assert_eq!(*line, 3),
            other => panic!("Expected Fault on line 3, got {other:?}"),
        }
    }

    #[test]
    fn for_next_loop_with_world_and_tool_pose_offsets_executes_deterministically() {
        let mut robot = RobotState::from_preset(BuiltinPreset::Ur5);
        let mut poses = PoseRegisters::from_preset_robot(&robot);
        let mut gripper = GripperState::default();
        let mut runner = MelfaRunner::with_source(
            r#"
            DEF INTE count
            count = 0
            P_BASE = P_CURR
            FOR M1 = 0 TO 2 STEP 1
                P_STEP = P_BASE + (M1 * 20, 0, 0, 0, 0, 0)
                MVS P_STEP, -15
                count = count + 1
            NEXT M1
            END
        "#,
        );

        runner.start_or_resume();
        for _ in 0..1000 {
            runner.tick(1.0 / 120.0, &mut robot, &mut poses, &mut gripper);
            if runner.status == RunnerStatus::Completed {
                break;
            }
        }

        assert_eq!(runner.status, RunnerStatus::Completed);
        assert_eq!(runner.num_vars.get("COUNT").copied(), Some(3.0));
    }
}
