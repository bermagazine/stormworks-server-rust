//! Built without the feature `bullet`: no space is ever stepped by Bullet
//! ([`super::backend`]), and these are never reached.

use rapier3d_f64::prelude::*;

use super::{backend, BodyId, BondSpec, JointSpec, Overlap, Part, RayHit, Space};

/// Nothing: a space without Bullet.
pub(super) enum Side {}

/// No compound is ever made ahead without Bullet.
pub(crate) enum Made {}

/// Nor a mesh.
#[derive(Debug)]
pub(crate) enum MeshMade {}

#[allow(unused_variables)]
pub(super) fn mesh_made(corners: &[[f64; 3]], wide: bool) -> Option<MeshMade> {
    None
}

impl Side {
    pub(super) fn chosen(_: &std::sync::Arc<super::flight::Flight>) -> Option<Box<Side>> {
        assert!(backend::backend() != backend::Backend::Bullet, "sw-core was built without the `bullet` feature");
        None
    }
}

#[allow(unused_variables)]
impl Space {
    pub(super) fn bullet_ground(&mut self, mesh: Option<MeshMade>, frame: Option<([f64; 3], [[f64; 3]; 3])>, front: bool, friction: f64) {}
    pub(super) fn bullet_ground_at(&mut self, mesh: Option<MeshMade>, frame: ([f64; 3], [[f64; 3]; 3]), friction: f64) {}
    pub(super) fn bullet_ground_piece(&mut self, handle: ColliderHandle, mesh: Option<MeshMade>, friction: f64) {}
    pub(super) fn bullet_place_ground_piece(&mut self, handle: ColliderHandle, rotation: [f64; 4], translation: [f64; 3]) {}
    #[allow(clippy::too_many_arguments)]
    pub(super) fn bullet_piece(&mut self, handle: RigidBodyHandle, children: &[(Pose, SharedShape)], cores: &[([f64; 3], f64)], mass: f64, inertia: [f64; 3], fixed: bool, made: Option<Made>) {}
    pub(super) fn bullet_part(&mut self, handle: RigidBodyHandle, part: &Part) {}
    pub(super) fn bullet_forget_pairs(&mut self, bodies: &[BodyId]) {}
    pub(super) fn bullet_remove(&mut self, handle: RigidBodyHandle) {}
    #[allow(clippy::too_many_arguments)]
    pub(super) fn bullet_add_rope(&mut self, id: u32, ends: [BodyId; 2], anchors: [[f64; 3]; 2], line: [[f64; 3]; 2], res: u32, mass: f64, length: f64) {}
    pub(super) fn bullet_add_line(&mut self, id: u32, held: &[(u32, BodyId, [f64; 3])], line: [[f64; 3]; 2], res: u32, mass: f64, length: f64) -> bool {
        false
    }
    pub(super) fn bullet_rope_velocity(&mut self, id: u32, node: u32, velocity: [f64; 3]) {}
    pub(super) fn bullet_rope_length(&mut self, id: u32, length: f64) {}
    pub(super) fn bullet_rope_force(&mut self, id: u32, node: u32, force: [f64; 3]) {}
    pub(super) fn bullet_rope_damping(&mut self, id: u32, damping: f64) {}
    pub(super) fn bullet_rope_anchor_impulse(&self, id: u32, anchor: u32) -> Option<[f64; 3]> {
        None
    }
    pub(super) fn bullet_rope_nodes(&self, id: u32) -> Vec<[f64; 3]> {
        Vec::new()
    }
    pub(super) fn bullet_remove_rope(&mut self, id: u32) {}
    pub(super) fn bullet_joint(&mut self, id: ImpulseJointHandle, a: BodyId, b: BodyId, spec: &JointSpec) {}
    pub(super) fn bullet_bond(&mut self, id: ImpulseJointHandle, a: BodyId, b: BodyId, spec: &BondSpec) {}
    pub(super) fn bullet_remove_joint(&mut self, id: ImpulseJointHandle) {}
    pub(super) fn bullet_anchor(&mut self, handle: RigidBodyHandle) {}
    pub(super) fn bullet_rod(&mut self, op: super::rods::RodOp) {}
    pub(super) fn bullet_character(&mut self, op: super::characters::CharacterOp) {}
    pub(super) fn bullet_creature_ghost(&mut self, trunk: BodyId, position: [f64; 3], turn: [f64; 4], lies: bool) {}
    pub(super) fn bullet_npc_ghosts(&mut self, bodies: super::characters::CharacterBodies, upper: ([f64; 3], [f64; 4]), foot: [f64; 3]) {}
    pub(super) fn bullet_seat_holds(&self, body: BodyId) -> bool {
        false
    }
    pub(super) fn bullet_npc_body(&self, body: BodyId) -> Option<super::npcs::NpcBody> {
        None
    }
    pub(super) fn bullet_movable(&mut self, op: super::movables::MovableOp) {}
    pub(super) fn bullet_trees(&mut self, op: super::trees::TreeOp) {}
    pub(super) fn bullet_trees_felled(&self) -> Vec<(u32, u32)> {
        Vec::new()
    }
    pub(super) fn bullet_tree_bodies(&self) -> usize {
        0
    }
    pub(super) fn bullet_owner(&mut self, _: BodyId, _: u32) {}
    pub(super) fn bullet_owned_by(&self, _: BodyId) -> u32 {
        0
    }
    pub(super) fn bullet_wide_bounds(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        None
    }
    pub(super) fn bullet_body_state(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        None
    }
    pub(super) fn bullet_body_pose(&self, body: BodyId) -> Option<([f64; 3], [f64; 4], [f64; 3])> {
        None
    }
    pub(super) fn bullet_mass(&self, body: BodyId) -> Option<(f64, [f64; 3])> {
        None
    }
    pub(super) fn bullet_drive_signed(&mut self, id: ImpulseJointHandle, on: bool, force: f64, target: f64) {}
    pub(super) fn bullet_drive(&mut self, id: ImpulseJointHandle, on: bool, strength: f64, target: f64) {}
    pub(super) fn bullet_turn(&mut self, id: ImpulseJointHandle, axes: [[f64; 3]; 3]) {}
    pub(super) fn bullet_joint_position(&self, id: ImpulseJointHandle) -> Option<f64> {
        None
    }
    pub(super) fn bullet_ray(&self, from: [f64; 3], direction: [f64; 3], length: f64, skip: &[BodyId]) -> Option<RayHit> {
        None
    }
    pub(super) fn bullet_ray_all(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<super::AllHit> {
        Vec::new()
    }
    pub(super) fn bullet_ray_solid(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<super::AllHit> {
        Vec::new()
    }
    pub(super) fn bullet_pad_ray(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<(super::AllHit, Option<super::GroundObject>)> {
        Vec::new()
    }
    pub(super) fn bullet_sphere_overlaps(&mut self, centre: [f64; 3], radius: f64, group: i32, mask: i32) -> Vec<Option<BodyId>> {
        Vec::new()
    }
    pub(super) fn bullet_bounds(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        None
    }
    pub(super) fn bullet_reaches(&self, _body: BodyId, _below: f64, _above: f64) -> Option<(bool, bool)> {
        None
    }
    pub(super) fn bullet_motor_state(&self, _id: ImpulseJointHandle) -> Option<[f64; 7]> {
        None
    }
    pub(super) fn bullet_contact_sum(&self, _body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        None
    }
    pub(super) fn bullet_contact_forces(&self, _body: BodyId) -> Vec<([f64; 3], [f64; 3], Option<BodyId>)> {
        Vec::new()
    }
    pub fn bullet_contact_points(&self, body: BodyId) -> Vec<([f64; 3], i32, i32, bool, f64, [f64; 3])> {
        Vec::new()
    }
    pub(super) fn bullet_touching(&self, body: BodyId) -> Vec<(bool, bool, [f64; 3], [f64; 3])> {
        Vec::new()
    }
    pub(super) fn bullet_overlaps(&self) -> Vec<Overlap> {
        Vec::new()
    }
    pub(super) fn bullet_launch(&mut self) {}
    pub(super) fn bullet_finish(&mut self) {}
    pub(super) fn bullet_running(&self) -> bool {
        false
    }
    pub(super) fn bullet_wheel_ray(&self, from: [f64; 3], direction: [f64; 3], length: f64) -> Option<(RayHit, Option<super::GroundObject>)> {
        None
    }
    pub(super) fn bullet_place(&mut self, handle: RigidBodyHandle, centre: [f64; 3]) {}
    pub(super) fn bullet_set_frame(&mut self, handle: RigidBodyHandle, centre: [f64; 3], rotation: [f64; 4], velocity: [f64; 3], spin: [f64; 3]) {}
    pub(super) fn bullet_hinge_frame(&mut self, id: ImpulseJointHandle, origin: [f64; 3], axes: [[f64; 3]; 3]) {}
    pub(super) fn bullet_add_ghost(&mut self, owner: RigidBodyHandle, slot: u32, radius: f64, centre: [f64; 3], ignore: &[BodyId]) -> Option<super::Ghost> {
        None
    }
    pub(super) fn bullet_point_anchor(&mut self, handle: RigidBodyHandle) {}
    pub(super) fn bullet_feedback(&mut self, id: ImpulseJointHandle, on: bool) {}
    pub(super) fn bullet_applied_impulse(&self, id: ImpulseJointHandle) -> Option<f64> {
        None
    }
    pub(super) fn bullet_ghost_place(&mut self, ghost: super::Ghost, centre: [f64; 3]) {}
    pub(super) fn bullet_ghost_touches(&self, ghost: super::Ghost) -> Vec<super::GhostTouch> {
        Vec::new()
    }
    pub(super) fn bullet_hard_contacts(&self) -> Vec<super::HardContact> {
        Vec::new()
    }
    pub fn bullet_spent(&self) -> Option<std::time::Duration> {
        None
    }
    pub fn set_bullet_rate(&mut self, rate: u32) {}
    pub fn stepped_by(&self) -> backend::Backend {
        backend::Backend::Rapier
    }
}
