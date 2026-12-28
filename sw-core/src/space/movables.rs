//! Loose objects' bodies in the world ([`crate::movable`]): a box of the
//! movable's sizes and mass, in its groups, with continuous collision for
//! the small ones (`sub_1404012F0`, `sub_1400F5670` -> `sub_1400F0000`:
//! a `btBoxShape` of half the sizes, Bullet's inertia of it; event_set_ccd
//! `sub_1400F1BC0`).

use rapier3d_f64::prelude::*;

use super::{BodyId, Space};
use crate::movable::{self, Shape, Wet};

/// What the Bullet side is asked to do (`bullet::bullet_movable`).
#[derive(Debug, Clone, Copy)]
pub(super) enum MovableOp {
    Body { handle: RigidBodyHandle, half: [f64; 3], mass: f64, groups: (i32, i32), ccd: Option<f64> },
    Velocity { handle: RigidBodyHandle, velocity: [f64; 3] },
    Flags { handle: RigidBodyHandle, flags: i32 },
}

/// Bullet's `m_collisionFlags` as `event_set_collision_flags`
/// (`sub_140102B90`, v1.15.33) writes them on a bomb: it stands where it
/// is, and it touches nothing while rays and overlaps still find it.
pub const STANDS: i32 = 1;
pub const TOUCHES_NOTHING: i32 = 4;

/// Bullet's default friction (`btRigidBodyConstructionInfo`).
const FRICTION: f64 = 0.5;

fn groups(group: i32, mask: i32) -> InteractionGroups {
    InteractionGroups::new(Group::from_bits_truncate(group as u32), Group::from_bits_truncate(mask as u32), InteractionTestMode::And)
}

impl Space {
    /// Puts a loose object's movable of `kind` at `scale` into the world:
    /// at `position`, turned by `rotation` (x, y, z, w), moving at
    /// `velocity` when that is not nought (`sub_140441C80`: then the body
    /// is roused and given it).
    pub fn add_movable(&mut self, kind: u32, scale: f32, position: [f64; 3], rotation: [f64; 4], velocity: [f32; 3]) -> (BodyId, Shape) {
        let shape = movable::shape(kind, scale);
        let half = shape.size.map(|s| f64::from(s * 0.5));
        let (group, mask) = movable::groups(kind);
        let turn = Rotation::from_xyzw(rotation[0], rotation[1], rotation[2], rotation[3]).normalize();
        let body = RigidBodyBuilder::dynamic().pose(Pose::from_parts(Vector::new(position[0], position[1], position[2]), turn));
        let collider = ColliderBuilder::cuboid(half[0], half[1], half[2]).collision_groups(groups(group, mask)).friction(FRICTION).mass(f64::from(shape.mass));
        let (handle, _) = self.world.insert(body, collider);
        if self.bullet.is_some() {
            self.bullet_movable(MovableOp::Body { handle, half, mass: f64::from(shape.mass), groups: (group, mask), ccd: shape.ccd.map(f64::from) });
        }
        self.body_seen(handle);
        let moving = ((velocity[0] * velocity[0]) + (velocity[1] * velocity[1])) + (velocity[2] * velocity[2]) > 0.00000011920929;
        if moving {
            let v = velocity.map(f64::from);
            if let Some(rigid) = self.world.bodies.get_mut(handle) {
                rigid.set_linvel(Vector::new(v[0], v[1], v[2]), true);
            }
            if self.bullet.is_some() {
                self.bullet_movable(MovableOp::Velocity { handle, velocity: v });
            }
        }
        (BodyId(handle), shape)
    }

    /// The host's tick of a movable (`sub_140405430`), before the step:
    /// the water's push and drag at its point, and its damping set again.
    /// `within`: the height of the water in the closed compartment of a
    /// vehicle its point is in, and how fast that goes there
    /// (`sub_14039FDE0`), asked for with the point; the sea's when it is in
    /// none.
    pub fn movable_tick(&mut self, body: BodyId, kind: u32, shape: Shape, damping: f32, wet: &mut Wet, within: impl FnOnce([f64; 3]) -> Option<(f32, [f32; 3])>) {
        // What was pushed on it lasts one step (the library keeps a body's
        // forces until they are taken off; Bullet clears its own after
        // each step).
        let Some(rigid) = self.world.bodies.get_mut(body.0) else { return };
        rigid.reset_forces(false);
        rigid.reset_torques(false);
        let Some(rigid) = self.world.bodies.get(body.0) else { return };
        let t = rigid.translation();
        let q = *rigid.rotation();
        let rows = [Vector::X, Vector::Y, Vector::Z].map(|a| {
            let v = q * a;
            [v.x, v.y, v.z]
        });
        let v = rigid.linvel();
        let velocity = [v.x as f32, v.y as f32, v.z as f32];
        let centre = [t.x, t.y, t.z];
        let k5 = if kind == 167 { 0.050000001f64 } else { 0.0 };
        let point = [centre[0] + k5 * rows[1][0], centre[1] + k5 * rows[1][1], centre[2] + k5 * rows[1][2]];
        let water = within(point).or_else(|| self.sea().map(|ocean| ocean.water(point)).map(|w| (w.height, w.velocity))).unwrap_or_default();
        let soak = movable::water(kind, shape.size, shape.mass, damping, rows, centre, velocity, water, wet);
        if let Some((force, at)) = soak.force {
            let at = [centre[0] + at[0], centre[1] + at[1], centre[2] + at[2]];
            self.push(body, force.map(f64::from), at, super::Wake::Always);
        }
        // Bullet's damping, as the step hands it on from the library's.
        if let Some(rigid) = self.world.bodies.get_mut(body.0) {
            rigid.set_linear_damping(super::per_second(f64::from(soak.damping.0)));
            rigid.set_angular_damping(super::per_second(f64::from(soak.damping.1)));
        }
    }

    /// A movable's collision flags ([`STANDS`], [`TOUCHES_NOTHING`]). One
    /// that no longer stands is roused.
    pub fn set_movable_flags(&mut self, body: BodyId, flags: i32) {
        let Some(rigid) = self.world.bodies.get_mut(body.0) else { return };
        let stands = flags & STANDS != 0;
        rigid.set_body_type(if stands { RigidBodyType::Fixed } else { RigidBodyType::Dynamic }, !stands);
        for collider in rigid.colliders().to_vec() {
            if let Some(c) = self.world.colliders.get_mut(collider) {
                c.set_sensor(flags & TOUCHES_NOTHING != 0);
            }
        }
        if self.bullet.is_some() {
            self.bullet_movable(MovableOp::Flags { handle: body.0, flags });
        }
        if !stands {
            self.wake(body);
        }
    }

    /// A movable's damping, over what [`Space::movable_tick`] set.
    pub fn set_movable_damping(&mut self, body: BodyId, linear: f32, angular: f32) {
        if let Some(rigid) = self.world.bodies.get_mut(body.0) {
            rigid.set_linear_damping(super::per_second(f64::from(linear)));
            rigid.set_angular_damping(super::per_second(f64::from(angular)));
        }
    }
}
