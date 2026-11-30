//! Bevy resource and plugin managing the active manipulator's DH chain and forward kinematics.

pub mod dh;
pub mod jacobian;
pub mod presets;

use bevy::prelude::*;

use self::dh::{CartesianPose, DhJoint, FkChainResult, KinematicChain};
use self::presets::BuiltinPreset;

pub struct KinematicsPlugin;

impl Plugin for KinematicsPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<RobotState>()
            .add_systems(Update, recompute_fk_on_change);
    }
}

/// Authoritative Z-up kinematic state of the active serial manipulator.
///
/// Structural mutations (adding/removing/reordering DH rows or loading a preset) bump
/// `structure_generation` so the 3D scene rebuilds its entity hierarchy cleanly.
#[derive(Resource)]
pub struct RobotState {
    pub active_preset: Option<BuiltinPreset>,
    pub chain: KinematicChain,
    pub joint_positions: Vec<f64>,
    pub fk_cache: FkChainResult,
    pub tcp_pose: CartesianPose,
    pub structure_generation: u64,
}

impl Default for RobotState {
    fn default() -> Self {
        Self::from_preset(BuiltinPreset::Rv4fl)
    }
}

impl RobotState {
    pub fn from_preset(preset: BuiltinPreset) -> Self {
        let chain = preset.build_chain();
        let joint_positions = chain.clamp_joints(&preset.home_joints());
        let fk_cache = chain.forward_kinematics(&joint_positions);
        let tcp_pose = CartesianPose::from_isometry(&fk_cache.tcp_transform);
        Self {
            active_preset: Some(preset),
            chain,
            joint_positions,
            fk_cache,
            tcp_pose,
            structure_generation: 1,
        }
    }

    pub fn load_preset(&mut self, preset: BuiltinPreset) {
        let next = Self::from_preset(preset);
        let next_gen = self.structure_generation.wrapping_add(1);
        *self = next;
        self.structure_generation = next_gen;
    }

    /// Re-clamps joint positions and refreshes cached FK transforms and Tool Center Point pose.
    pub fn refresh_kinematics(&mut self) {
        self.joint_positions = self.chain.clamp_joints(&self.joint_positions);
        self.fk_cache = self.chain.forward_kinematics(&self.joint_positions);
        self.tcp_pose = CartesianPose::from_isometry(&self.fk_cache.tcp_transform);
    }

    pub fn reset_home(&mut self) {
        if let Some(preset) = self.active_preset
            && preset.build_chain().dof() == self.chain.dof()
        {
            self.joint_positions = self.chain.clamp_joints(&preset.home_joints());
        } else {
            self.joint_positions = self.chain.clamp_joints(&vec![0.0; self.chain.dof()]);
        }
        self.refresh_kinematics();
    }

    pub fn add_joint_row(&mut self) {
        let idx = self.chain.dof() + 1;
        self.chain.joints.push(DhJoint::revolute_deg(
            format!("J{idx} Link"),
            0.0,
            0.0,
            0.25,
            0.0,
            -180.0,
            180.0,
        ));
        self.joint_positions.push(0.0);
        self.active_preset = None;
        self.structure_generation = self.structure_generation.wrapping_add(1);
        self.refresh_kinematics();
    }

    pub fn duplicate_joint_row(&mut self, index: usize) {
        if let Some(row) = self.chain.joints.get(index).cloned() {
            let q = self.joint_positions.get(index).copied().unwrap_or(0.0);
            let mut copy = row;
            copy.name = format!("{} Copy", copy.name);
            self.chain.joints.insert(index + 1, copy);
            self.joint_positions.insert(index + 1, q);
            self.active_preset = None;
            self.structure_generation = self.structure_generation.wrapping_add(1);
            self.refresh_kinematics();
        }
    }

    pub fn remove_joint_row(&mut self, index: usize) {
        if index < self.chain.joints.len() {
            self.chain.joints.remove(index);
            if index < self.joint_positions.len() {
                self.joint_positions.remove(index);
            }
            self.active_preset = None;
            self.structure_generation = self.structure_generation.wrapping_add(1);
            self.refresh_kinematics();
        }
    }

    pub fn move_joint_row(&mut self, from: usize, to: usize) {
        let len = self.chain.joints.len();
        if from < len && to < len && from != to {
            self.chain.joints.swap(from, to);
            if from < self.joint_positions.len() && to < self.joint_positions.len() {
                self.joint_positions.swap(from, to);
            }
            self.active_preset = None;
            self.structure_generation = self.structure_generation.wrapping_add(1);
            self.refresh_kinematics();
        }
    }
}

fn recompute_fk_on_change(mut robot: ResMut<RobotState>) {
    if robot.is_changed() {
        robot.refresh_kinematics();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn row_mutations_update_dof_joint_positions_and_structure_generation() {
        let mut state = RobotState::from_preset(BuiltinPreset::Planar2Dof);
        assert_eq!(state.chain.dof(), 2);
        let gen0 = state.structure_generation;

        state.add_joint_row();
        assert_eq!(state.chain.dof(), 3);
        assert_eq!(state.joint_positions.len(), 3);
        assert_eq!(state.fk_cache.local_transforms.len(), 3);
        assert!(state.structure_generation > gen0);
        assert!(state.active_preset.is_none());

        let gen1 = state.structure_generation;
        state.duplicate_joint_row(0);
        assert_eq!(state.chain.dof(), 4);
        assert!(state.chain.joints[1].name.contains("Copy"));
        assert!(state.structure_generation > gen1);

        state.move_joint_row(1, 0);
        assert!(state.chain.joints[0].name.contains("Copy"));

        state.remove_joint_row(0);
        assert_eq!(state.chain.dof(), 3);
        assert_eq!(state.joint_positions.len(), 3);
    }

    #[test]
    fn all_builtin_presets_construct_valid_home_fk() {
        for preset in BuiltinPreset::ALL {
            let state = RobotState::from_preset(preset);
            assert_eq!(state.joint_positions.len(), state.chain.dof());
            assert_eq!(state.fk_cache.base_transforms.len(), state.chain.dof() + 1);
            assert!(state.tcp_pose.xyz_mm.iter().all(|v| v.is_finite()));
            assert!(state.tcp_pose.abc_deg.iter().all(|v| v.is_finite()));
        }
    }
}
