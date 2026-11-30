//! Mitsubishi MELFA-BASIC V script parser, pose register bank, trajectory profiler,
//! deterministic 120 Hz `FixedUpdate` execution engine, and rolling motion telemetry.

pub mod ast;
pub mod parser;
pub mod runner;
pub mod trajectory;

use std::collections::{BTreeMap, VecDeque};

use bevy::prelude::*;
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use self::runner::MelfaRunner;
use crate::ik::IkTargetState;
use crate::kinematics::{RobotState, dh::CartesianPose};

pub struct MelfaPlugin;

impl Plugin for MelfaPlugin {
    fn build(&self, app: &mut App) {
        let default_robot = RobotState::default();
        let initial_poses = PoseRegisters::from_preset_robot(&default_robot);

        app.insert_resource(initial_poses)
            .init_resource::<GripperState>()
            .init_resource::<MelfaRunner>()
            .init_resource::<MotionTelemetry>()
            .init_resource::<TcpTrail>()
            .add_systems(
                FixedUpdate,
                (
                    tick_melfa_runner_fixed,
                    sample_motion_telemetry_and_trail_fixed,
                )
                    .chain(),
            );
    }
}

/// Named MELFA pose register table (`P1`, `P2`, `PHELP`, ...) in Z-up `(mm, deg)`.
#[derive(Resource, Debug, Clone, Default, Serialize, Deserialize)]
pub struct PoseRegisters {
    pub poses: BTreeMap<String, CartesianPose>,
}

impl PoseRegisters {
    /// Seeds four guaranteed-reachable workspace poses (`P1..P4`) computed via FK around the
    /// active robot's home joint configuration so sample programs run cleanly on any manipulator.
    pub fn from_preset_robot(robot: &RobotState) -> Self {
        let mut poses = BTreeMap::new();
        let dof = robot.chain.dof();
        if dof == 0 {
            return Self { poses };
        }

        let base_q = &robot.joint_positions;
        let offsets: [(&str, [f64; 6]); 4] = [
            ("P1", [0.32, 0.12, 0.15, 0.0, 0.10, 0.0]),
            ("P2", [-0.32, 0.18, 0.10, 0.0, 0.15, 0.0]),
            ("P3", [-0.28, 0.05, 0.25, 0.0, -0.10, 0.0]),
            ("P4", [0.28, 0.05, 0.25, 0.0, -0.10, 0.0]),
        ];

        for (name, delta) in offsets {
            let q_cand: Vec<f64> = (0..dof)
                .map(|i| {
                    let j = &robot.chain.joints[i];
                    let dq = delta.get(i).copied().unwrap_or(0.0);
                    let scaled = match j.joint_type {
                        crate::kinematics::dh::JointType::Revolute => dq,
                        crate::kinematics::dh::JointType::Prismatic => dq * 0.15,
                    };
                    j.clamp_q(base_q.get(i).copied().unwrap_or(0.0) + scaled)
                })
                .collect();
            let fk = robot.chain.forward_kinematics(&q_cand);
            poses.insert(name.to_string(), CartesianPose::from_isometry(&fk.tcp_transform));
        }

        Self { poses }
    }

    pub fn next_available_name(&self) -> String {
        for idx in 1..=999 {
            let key = format!("P{idx}");
            if !self.poses.contains_key(&key) {
                return key;
            }
        }
        "PCUSTOM".to_string()
    }
}

/// End-effector pneumatic gripper states (`HOPEN 1..8` / `HCLOSE 1..8`) plus smooth jaw animation progress.
#[derive(Resource, Debug, Clone)]
pub struct GripperState {
    /// Bit `i - 1` is `1` when hand `i` (`1..=8`) is open.
    pub open_mask: u8,
    /// Smoothly interpolated visual aperture in `[0.0 (closed), 1.0 (open)]` for Hand 1.
    pub visual_aperture: f32,
}

impl Default for GripperState {
    fn default() -> Self {
        Self {
            open_mask: 0xFF,
            visual_aperture: 1.0,
        }
    }
}

impl GripperState {
    pub fn is_open(&self, hand_1_based: usize) -> bool {
        if !(1..=8).contains(&hand_1_based) {
            return true;
        }
        ((self.open_mask >> (hand_1_based - 1)) & 1) != 0
    }

    pub fn set_open(&mut self, hand_1_based: usize, open: bool) {
        if (1..=8).contains(&hand_1_based) {
            let bit = 1u8 << (hand_1_based - 1);
            if open {
                self.open_mask |= bit;
            } else {
                self.open_mask &= !bit;
            }
        }
    }
}

/// Single 120 Hz telemetry frame for `Motion Telemetry Plot`.
#[derive(Debug, Clone)]
pub struct TelemetrySample {
    pub time_s: f64,
    /// Joint values in display units (`deg` for Revolute, `mm` for Prismatic).
    pub joint_pos_display: Vec<f64>,
    /// Joint velocities in display units (`deg/s` for Revolute, `mm/s` for Prismatic).
    pub joint_vel_display: Vec<f64>,
    /// Linear speed of the Tool Center Point in `mm/s`.
    pub tcp_speed_mm_s: f64,
}

/// Rolling `15.0 s` telemetry history updated deterministically inside `FixedUpdate`.
#[derive(Resource, Debug, Clone)]
pub struct MotionTelemetry {
    pub paused: bool,
    pub elapsed_s: f64,
    pub window_seconds: f64,
    pub samples: VecDeque<TelemetrySample>,
    prev_joints: Vec<f64>,
    prev_tcp_m: Option<Vector3<f64>>,
}

impl Default for MotionTelemetry {
    fn default() -> Self {
        Self {
            paused: false,
            elapsed_s: 0.0,
            window_seconds: 15.0,
            samples: VecDeque::with_capacity(1850),
            prev_joints: Vec::new(),
            prev_tcp_m: None,
        }
    }
}

impl MotionTelemetry {
    pub fn clear(&mut self) {
        self.samples.clear();
        self.elapsed_s = 0.0;
        self.prev_joints.clear();
        self.prev_tcp_m = None;
    }
}

#[derive(Debug, Clone, Copy)]
pub struct TrailVertex {
    /// Z-up Base Frame coordinates in meters.
    pub pos_zup_m: Vec3,
    pub is_linear_mvs: bool,
}

/// Rolling 3D Tool Center Point path trail rendered in the viewport.
#[derive(Resource, Debug, Clone)]
pub struct TcpTrail {
    pub vertices: VecDeque<TrailVertex>,
    pub max_vertices: usize,
}

impl Default for TcpTrail {
    fn default() -> Self {
        Self {
            vertices: VecDeque::with_capacity(900),
            max_vertices: 900,
        }
    }
}

impl TcpTrail {
    pub fn clear(&mut self) {
        self.vertices.clear();
    }
}

/// Curated sample MELFA-BASIC V programs grounded in the Mitsubishi / Festo handbook.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleProgram {
    PickAndPlace,
    LinearSquareMvs,
    PalletizingGridForLoop,
    CircularArcMvr,
}

impl SampleProgram {
    pub const ALL: [Self; 4] = [
        Self::PickAndPlace,
        Self::LinearSquareMvs,
        Self::PalletizingGridForLoop,
        Self::CircularArcMvr,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::PickAndPlace => "1. Pick & Place (TOOL-Z Approach + Gripper)",
            Self::LinearSquareMvs => "2. Linear MVS Perimeter Trace",
            Self::PalletizingGridForLoop => "3. Palletizing FOR Loop (WORLD Offsets)",
            Self::CircularArcMvr => "4. 3-Point Circular Arc (MVR)",
        }
    }

    pub fn source(self) -> &'static str {
        match self {
            Self::PickAndPlace => {
                r#"' Pick & Place Cycle (MELFA-BASIC V Handbook p. 4-6)
10 SERVO ON
20 OVRD 100
30 JOVRD 80
40 SPD 240
50 HOPEN 1
60 MOV P1, -45        ' Approach 45 mm back along TOOL-Z
70 MVS P1             ' Linear plunge to pick pose P1
80 DLY 0.20
90 HCLOSE 1           ' Grasp part
100 DLY 0.25
110 MVS P1, -55       ' Retract linearly along TOOL-Z
120 MOV P2, -45       ' Joint move above place pose P2
130 MVS P2            ' Linear descent to place pose P2
140 DLY 0.20
150 HOPEN 1           ' Release part
160 DLY 0.20
170 MVS P2, -55       ' Retract cleanly
180 END
"#
            }
            Self::LinearSquareMvs => {
                r#"' Precision Linear MVS Box Trace around P1
SERVO ON
OVRD 100
SPD 220
DEF POS P_CORNER
MOV P1
MVS P1 + (0, 80, 0, 0, 0, 0)
MVS P1 + (0, 80, -70, 0, 0, 0)
MVS P1 + (0, 0, -70, 0, 0, 0)
MVS P1
END
"#
            }
            Self::PalletizingGridForLoop => {
                r#"' 3-Slot Palletizing Loop using FOR/NEXT & WORLD Pose Addition
SERVO ON
OVRD 100
SPD 260
HOPEN 1
FOR M1 = 0 TO 2 STEP 1
    ' Pick at P1
    MOV P1, -40
    MVS P1
    HCLOSE 1
    DLY 0.15
    MVS P1, -50
    ' Place at P2 shifted along WORLD Y by M1 * 45 mm
    P_DROP = P2 + (0, M1 * 45, 0, 0, 0, 0)
    MOV P_DROP, -40
    MVS P_DROP
    HOPEN 1
    DLY 0.15
    MVS P_DROP, -50
NEXT M1
END
"#
            }
            Self::CircularArcMvr => {
                r#"' 3-Point Circular Interpolation (MVR P_START, P_MID, P_END)
SERVO ON
OVRD 100
SPD 200
P_START = P1
P_MID   = P1 + (40, 60, 30, 0, 0, 0)
P_END   = P1 + (0, 120, 0, 0, 0, 0)
MOV P_START
DLY 0.15
MVR P_START, P_MID, P_END
DLY 0.15
MVS P_START
END
"#
            }
        }
    }
}

fn tick_melfa_runner_fixed(
    time: Res<Time<Fixed>>,
    mut runner: ResMut<MelfaRunner>,
    mut robot: ResMut<RobotState>,
    mut poses: ResMut<PoseRegisters>,
    mut gripper: ResMut<GripperState>,
    mut ik_target: Option<ResMut<IkTargetState>>,
) {
    let dt = time.delta_secs_f64();
    let was_active = runner.status.is_active();
    runner.tick(dt, &mut robot, &mut poses, &mut gripper);

    // Keep the 3D IK target gizmo synced with the robot's live TCP while a MELFA script drives motion
    if was_active
        && let Some(ref mut ik) = ik_target
    {
        ik.target_pose = robot.tcp_pose;
    }
}

fn sample_motion_telemetry_and_trail_fixed(
    time: Res<Time<Fixed>>,
    robot: Res<RobotState>,
    runner: Res<MelfaRunner>,
    mut telemetry: ResMut<MotionTelemetry>,
    mut trail: ResMut<TcpTrail>,
) {
    let dt = time.delta_secs_f64().max(1e-6);
    let tcp_vec = robot.fk_cache.tcp_transform.translation.vector;

    // 1. Update 3D Tool Center Point path trail whenever TCP moves by > 1.5 mm
    let cur_zup = Vec3::new(tcp_vec.x as f32, tcp_vec.y as f32, tcp_vec.z as f32);
    let append_trail = match trail.vertices.back() {
        Some(last) => {
            let dist = (cur_zup - last.pos_zup_m).length();
            // Clear/break jump on huge preset-switch teleports (> 0.6 m in a single 8.33 ms tick)
            if dist > 0.6 {
                trail.vertices.clear();
                true
            } else {
                dist > 0.0015
            }
        }
        None => true,
    };

    if append_trail {
        if trail.vertices.len() >= trail.max_vertices {
            trail.vertices.pop_front();
        }
        trail.vertices.push_back(TrailVertex {
            pos_zup_m: cur_zup,
            is_linear_mvs: runner.is_cartesian_linear_motion(),
        });
    }

    // 2. Sample rolling telemetry when not paused
    if telemetry.paused {
        telemetry.prev_joints.clone_from(&robot.fk_cache.clamped_q);
        telemetry.prev_tcp_m = Some(tcp_vec);
        return;
    }

    let dof = robot.chain.dof();
    if telemetry.prev_joints.len() != dof {
        telemetry.prev_joints.clone_from(&robot.fk_cache.clamped_q);
        telemetry.prev_tcp_m = Some(tcp_vec);
    }

    let mut pos_disp = Vec::with_capacity(dof);
    let mut vel_disp = Vec::with_capacity(dof);
    let mut any_motion = runner.status.is_active();

    for i in 0..dof {
        let q = robot.fk_cache.clamped_q[i];
        let q_prev = telemetry.prev_joints[i];
        let dq_dt = (q - q_prev) / dt;
        if (q - q_prev).abs() > 1e-6 {
            any_motion = true;
        }
        match robot.chain.joints[i].joint_type {
            crate::kinematics::dh::JointType::Revolute => {
                pos_disp.push(q.to_degrees());
                vel_disp.push(dq_dt.to_degrees());
            }
            crate::kinematics::dh::JointType::Prismatic => {
                pos_disp.push(q * 1e3);
                vel_disp.push(dq_dt * 1e3);
            }
        }
    }

    let tcp_speed_mm_s = telemetry
        .prev_tcp_m
        .map(|prev| ((tcp_vec - prev).norm() / dt) * 1e3)
        .unwrap_or(0.0);

    telemetry.prev_joints.clone_from(&robot.fk_cache.clamped_q);
    telemetry.prev_tcp_m = Some(tcp_vec);

    // Record samples whenever the arm moves, a program is running, or the buffer is still empty
    if any_motion || tcp_speed_mm_s > 0.05 || telemetry.samples.is_empty() {
        telemetry.elapsed_s += dt;
        let t_now = telemetry.elapsed_s;
        let cutoff = t_now - telemetry.window_seconds;
        while telemetry
            .samples
            .front()
            .is_some_and(|front| front.time_s < cutoff)
        {
            telemetry.samples.pop_front();
        }
        telemetry.samples.push_back(TelemetrySample {
            time_s: t_now,
            joint_pos_display: pos_disp,
            joint_vel_display: vel_disp,
            tcp_speed_mm_s,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::presets::BuiltinPreset;
    use crate::melfa::runner::RunnerStatus;

    #[test]
    fn all_bundled_sample_programs_complete_cleanly_on_rv4fl_and_ur5() {
        for preset in [BuiltinPreset::Rv4fl, BuiltinPreset::Ur5] {
            for sample in SampleProgram::ALL {
                let mut robot = RobotState::from_preset(preset);
                let mut poses = PoseRegisters::from_preset_robot(&robot);
                let mut gripper = GripperState::default();
                let mut runner = MelfaRunner::with_source(sample.source());

                runner.start_or_resume();

                let dt = 1.0 / 120.0;
                for _ in 0..3600 {
                    runner.tick(dt, &mut robot, &mut poses, &mut gripper);
                    if runner.status == RunnerStatus::Completed {
                        break;
                    }
                    if let RunnerStatus::Fault { line, message } = &runner.status {
                        panic!(
                            "Sample {:?} faulted on {:?} at line {line}: {message}",
                            sample, preset
                        );
                    }
                }

                assert_eq!(
                    runner.status,
                    RunnerStatus::Completed,
                    "Sample {:?} on {:?} did not finish within 30 simulated seconds",
                    sample,
                    preset
                );
            }
        }
    }

    #[test]
    fn all_seven_presets_complete_their_paired_default_melfa_demo() {
        for preset in BuiltinPreset::ALL {
            let mut robot = RobotState::from_preset(preset);
            let mut poses = PoseRegisters::from_preset_robot(&robot);
            let mut gripper = GripperState::default();
            let mut runner = MelfaRunner::with_source(preset.default_demo_program());

            runner.start_or_resume();

            let dt = 1.0 / 120.0;
            for _ in 0..3600 {
                runner.tick(dt, &mut robot, &mut poses, &mut gripper);
                if runner.status == RunnerStatus::Completed {
                    break;
                }
                if let RunnerStatus::Fault { line, message } = &runner.status {
                    panic!(
                        "Default demo program for {preset:?} faulted at line {line}: {message}"
                    );
                }
            }

            assert_eq!(
                runner.status,
                RunnerStatus::Completed,
                "Default demo program for {preset:?} did not complete within 30 simulated seconds"
            );
        }
    }
}
