//! The bodies a vehicle's moving parts have of their own beside the
//! vehicle's pieces: the balls of the older wheels
//! ([`crate::drive::disc`]), the leaves of doors ([`crate::door`]), and
//! the ropes of winches ([`crate::rope`]).
//!
//! Each is put in turned as the piece it hangs on is, at the moment it is
//! made: right after the piece, so that the directions given (the
//! vehicle's grid's) are the piece's own.

use rapier3d_f64::prelude::*;

use super::{per_second, BodyId, JointId, JointSpec, RopeId, Space, CORE_FRICTION, FRICTION};

/// The damping of a rope's nodes (`kDP`, set by `sub_1400EEDE0`: 0.01 as
/// a float, `0x3F847AE140000000`).
pub const ROPE_DAMPING: f64 = 0.009_999_999_776_482_582;
/// The rounds of its position solver (`piterations`, 5).
pub const ROPE_ITERATIONS: u32 = 5;

/// A rope: two bodies, the points of each it hangs from (from the body's
/// centre of mass, in its own directions), its nodes; under Bullet a soft
/// body, under rapier a distance limit between the two points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct SoftRope {
    pub ends: [BodyId; 2],
    pub anchors: [[f64; 3]; 2],
    pub nodes: u32,
    /// Bullet's soft body (else rapier's stand-in, with its joint when the
    /// ends are two bodies).
    pub bullet: bool,
    pub joint: Option<JointId>,
}

/// What tells a winch's rope apart (`user_data` of the joint).
pub(super) const ROPE: u128 = 4;

/// A rigid body of its own for a part, and its joint to the piece.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    /// Its middle, from the piece's centre of mass in the piece's own
    /// directions.
    pub centre: [f64; 3],
    pub shape: Shape,
    pub mass: f64,
    /// Its centre of mass (from its middle), principal moments of inertia
    /// and their axes (in the piece's directions) when they are given
    /// rather than taken from its shape: a rotor's blades have Bullet's
    /// inertia of a compound (`crate::flight::rotor::RotorBlades::inertia`).
    pub inertia: Option<([f64; 3], [f64; 3], [[f64; 3]; 3])>,
    /// The share of gravity it gets ([`crate::space::Weight::gravity`]).
    pub gravity: f64,
    pub friction: f64,
    /// How much of its spin it loses in a second.
    pub spin_loss: f64,
    /// The joint: the frame on the piece (origin from the piece's centre
    /// of mass) and the frame on the part (origin from the part's middle),
    /// in the piece's directions.
    pub joint: JointSpec,
    /// The collision group it is in and those it meets, as Bullet's
    /// (`btBroadphaseProxy`) bits; `None` for everything.
    pub groups: Option<(u32, u32)>,
}

/// The shape of a part.
#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    Ball { radius: f64 },
    /// A box of these half sizes along these axes (in the piece's
    /// directions, each of length one).
    Box { half: [f64; 3], axes: [[f64; 3]; 3] },
    /// Boxes, each with its middle from the part's middle, its half sizes
    /// and its axes (a rotor's blades).
    Boxes(Vec<([f64; 3], [f64; 3], [[f64; 3]; 3])>),
    /// Balls, each with its middle from the part's middle (in the part's
    /// own frame) and its radius: a compound of spheres (a ski's,
    /// `crate::drive::ski`).
    Balls(Vec<([f64; 3], f64)>),
}

impl Space {
    /// Puts a part in, held to `piece` by its joint (contacts between the
    /// two off, as [`Space::add_joint`] makes every joint); its motor is
    /// off until [`Space::drive_joint`]. None when the piece is not in the
    /// world.
    pub fn add_part(&mut self, piece: BodyId, part: &Part) -> Option<(BodyId, JointId)> {
        self.add_part_with_rotation(piece, part, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    /// As add_part, with the part turned in its piece's frame. The centre
    /// remains at part.centre; this is the initial body transform used by
    /// class-41 wheel balls (sub_1402BC300).
    pub fn add_part_with_rotation(&mut self, piece: BodyId, part: &Part, axes: [[f64; 3]; 3]) -> Option<(BodyId, JointId)> {
        let rigid = self.world.bodies.get(piece.0)?;
        let (at, parent_turn) = (rigid.translation(), *rigid.rotation());
        let v = |p: [f64; 3]| Vector::new(p[0], p[1], p[2]);
        let centre = at + parent_turn * v(part.centre);
        let [x, y, z] = axes.map(v);
        let turn = parent_turn * Rotation::from_mat3(&Matrix::from_cols(x, y, z)).normalize();
        let mut body = RigidBodyBuilder::dynamic().pose(Pose::from_parts(centre, turn)).angular_damping(per_second(part.spin_loss));
        if part.gravity != 1.0 {
            body = body.gravity_scale(part.gravity);
        }
        if rigid.is_sleeping() {
            body = body.sleeping(true);
        }
        let collider = match &part.shape {
            Shape::Ball { radius } => ColliderBuilder::ball(*radius),
            Shape::Box { half, axes } => {
                let [x, y, z] = axes.map(v);
                let rotation = Rotation::from_mat3(&Matrix::from_cols(x, y, z)).normalize();
                ColliderBuilder::cuboid(half[0], half[1], half[2]).position(Pose::from_parts(Vector::ZERO, rotation))
            }
            Shape::Boxes(boxes) => {
                let children: Vec<(Pose, SharedShape)> = boxes
                    .iter()
                    .map(|(at, half, axes)| {
                        let [x, y, z] = axes.map(v);
                        let rotation = Rotation::from_mat3(&Matrix::from_cols(x, y, z)).normalize();
                        (Pose::from_parts(v(*at), rotation), SharedShape::cuboid(half[0], half[1], half[2]))
                    })
                    .collect();
                ColliderBuilder::compound(children)
            }
            Shape::Balls(balls) => {
                let children: Vec<(Pose, SharedShape)> = balls.iter().map(|(at, radius)| (Pose::from_parts(v(*at), Rotation::IDENTITY), SharedShape::ball(*radius))).collect();
                ColliderBuilder::compound(children)
            }
        };
        let collider = match part.groups {
            Some((member, filter)) => collider.collision_groups(InteractionGroups::new(
                Group::from_bits_truncate(member),
                Group::from_bits_truncate(filter),
                InteractionTestMode::And,
            )),
            None => collider,
        };
        let friction = if part.friction.is_finite() { part.friction.max(CORE_FRICTION) } else { FRICTION };
        let collider = collider.friction(friction).friction_combine_rule(CoefficientCombineRule::Multiply);
        let (body, collider) = match part.inertia {
            Some((com, moments, axes)) => {
                let [x, y, z] = axes.map(v);
                let frame = Rotation::from_mat3(&Matrix::from_cols(x, y, z)).normalize();
                let given = MassProperties::with_principal_inertia_frame(v(com), part.mass.max(1e-3), v(moments), frame);
                (body.additional_mass_properties(given), collider.density(0.0))
            }
            None => (body, collider.mass(part.mass.max(1e-3))),
        };
        let (handle, _) = self.world.insert(body, collider);
        if self.bullet.is_some() {
            self.bullet_part(handle, part);
        }
        self.body_seen(handle);
        let joint = self.add_joint(piece, BodyId(handle), &part.joint);
        Some((BodyId(handle), joint))
    }

    /// Turns the frame a hinge has on its first body: its X, Y and Z, in
    /// that body's directions (a wheel's steering).
    pub fn turn_joint(&mut self, joint: JointId, axes: [[f64; 3]; 3]) {
        let Some(j) = self.world.impulse_joints.get_mut(joint.0, false) else { return };
        let [x, y, z] = axes.map(|p| Vector::new(p[0], p[1], p[2]));
        // As `add_joint`: the library's hinge turns about its X.
        let rotation = Rotation::from_mat3(&Matrix::from_cols(z, x, y)).normalize();
        let mut frame = j.data.local_frame1;
        if frame.rotation.angle_between(rotation) < 1e-6 {
            return;
        }
        frame.rotation = rotation;
        j.data.set_local_frame1(frame);
        if self.bullet.is_some() {
            self.bullet_turn(joint.0, axes);
        }
    }

    /// A winch's rope between two bodies: the two anchors (from each
    /// body's centre of mass, in its own directions) kept no farther apart
    /// than `length`; the bodies still meet.
    pub fn add_rope(&mut self, a: BodyId, b: BodyId, anchors: [[f64; 3]; 2], length: f64) -> Option<JointId> {
        self.world.bodies.get(a.0)?;
        self.world.bodies.get(b.0)?;
        let v = |p: [f64; 3]| Vector::new(p[0], p[1], p[2]);
        let rope = RopeJointBuilder::new(length.max(1e-3)).local_anchor1(v(anchors[0])).local_anchor2(v(anchors[1])).contacts_enabled(true).build();
        let mut joint: GenericJoint = rope.into();
        joint.user_data = ROPE;
        Some(JointId(self.world.insert_impulse_joint(a.0, b.0, joint)))
    }

    /// Lets a rope out or takes it in; the two bodies are roused when it
    /// changes.
    pub fn set_rope(&mut self, joint: JointId, length: f64) {
        let Some(j) = self.world.impulse_joints.get(joint.0) else { return };
        let length = if length.is_finite() { length.max(1e-3) } else { return };
        if j.data.limits(JointAxis::LinX).is_some_and(|l| (l.max - length).abs() < 1e-6) {
            return;
        }
        let (b1, b2) = (j.body1(), j.body2());
        if let Some(j) = self.world.impulse_joints.get_mut(joint.0, false) {
            j.data.set_limits(JointAxis::LinX, [0.0, length]);
        }
        self.world.wake_up(b1, true);
        self.world.wake_up(b2, true);
    }

    /// A rope as the original makes one (`sub_1400EEDE0`): `res + 2` nodes
    /// in a line from `line[0]` to `line[1]` (in the world), `mass` in all,
    /// its first node held to the point `anchors[0]` of `ends[0]` and its
    /// last to `anchors[1]` of `ends[1]` (each from the body's centre of
    /// mass, in its own directions; the original keeps them as floats),
    /// every link `length / (res + 1)` long. Under Bullet the soft body
    /// (`sw_bullet::World::add_rope`); under rapier, a stand-in, the
    /// distance limit of [`Space::add_rope`] between the two points.
    pub fn add_soft_rope(&mut self, ends: [BodyId; 2], anchors: [[f64; 3]; 2], line: [[f64; 3]; 2], res: u32, mass: f64, length: f64) -> Option<RopeId> {
        self.world.bodies.get(ends[0].0)?;
        self.world.bodies.get(ends[1].0)?;
        let anchors = anchors.map(|a| a.map(|v| f64::from(v as f32)));
        let bullet = self.bullet.is_some();
        let joint = if bullet {
            self.bullet_add_rope(self.ropes.len() as u32, ends, anchors, line, res, mass, length);
            None
        } else if ends[0] != ends[1] {
            Some(self.add_rope(ends[0], ends[1], anchors, length)?)
        } else {
            None
        };
        self.ropes.push(Some(SoftRope { ends, anchors, nodes: res + 2, bullet, joint }));
        Some(RopeId(self.ropes.len() as u32 - 1))
    }

    /// A soft rope held at more than its two ends, as a fishing line is
    /// (`sub_14047C830` of v1.15.33): `held` has the node, the body and the
    /// point of each hold, the first and the last those of the rope's ends.
    /// Under Bullet only.
    pub fn add_soft_line(&mut self, held: &[(u32, BodyId, [f64; 3])], res: u32, mass: f64, length: f64) -> Option<RopeId> {
        let (first, last) = (held.first()?, held.last()?);
        let line = [self.world_point(first.1, first.2)?, self.world_point(last.1, last.2)?];
        if !self.bullet_add_line(self.ropes.len() as u32, held, line, res, mass, length) {
            return None;
        }
        self.ropes.push(Some(SoftRope { ends: [first.1, last.1], anchors: [first.2, last.2], nodes: res + 2, bullet: true, joint: None }));
        Some(RopeId(self.ropes.len() as u32 - 1))
    }

    /// How fast one node of a rope goes from now on
    /// (`event_set_object_rope_node_velocity`). Nothing under rapier.
    pub fn set_soft_rope_velocity(&mut self, rope: RopeId, node: u32, velocity: [f64; 3]) {
        if self.ropes.get(rope.0 as usize).is_some_and(|r| r.is_some_and(|r| r.bullet)) {
            self.bullet_rope_velocity(rope.0, node, velocity);
        }
    }

    /// Where a rope's nodes are and how fast each goes, first to last.
    /// None under rapier, whose rope has no nodes.
    pub fn soft_rope_motion(&self, rope: RopeId) -> Vec<[f64; 6]> {
        match self.ropes.get(rope.0 as usize) {
            Some(Some(r)) if r.bullet => self.bullet_rope_motion(rope.0),
            _ => Vec::new(),
        }
    }

    /// Puts a rope's nodes where [`Space::soft_rope_motion`] had them.
    pub fn place_soft_rope(&mut self, rope: RopeId, nodes: &[[f64; 6]]) {
        let Some(Some(r)) = self.ropes.get(rope.0 as usize) else { return };
        if r.bullet && nodes.len() == r.nodes as usize && nodes.iter().flatten().all(|v| v.is_finite()) {
            self.bullet_place_rope(rope.0, nodes);
        }
    }

    /// Every link of a rope `length / links` long, from the next step
    /// (`event_set_object_rope_rest_length`, `sub_1400F8A80`).
    pub fn set_soft_rope_length(&mut self, rope: RopeId, length: f64) {
        let Some(Some(r)) = self.ropes.get(rope.0 as usize).copied() else { return };
        if r.bullet {
            self.bullet_rope_length(rope.0, length);
        } else if let Some(joint) = r.joint {
            self.set_rope(joint, length);
        }
    }

    /// A rope's damping from now on (`event_set_softbody_damping`,
    /// `sub_1400F7E90`: the soft body's `kDP`). Nothing under rapier.
    pub fn set_soft_rope_damping(&mut self, rope: RopeId, damping: f64) {
        if let Some(Some(r)) = self.ropes.get(rope.0 as usize) {
            if r.bullet {
                self.bullet_rope_damping(rope.0, damping);
            }
        }
    }

    /// A force on one node of a rope for the next step
    /// (`event_set_object_rope_node_impulse`, `sub_1400F8B30`). Nothing
    /// under rapier, whose rope has no nodes.
    pub fn soft_rope_force(&mut self, rope: RopeId, node: u32, force: [f64; 3]) {
        if let Some(Some(r)) = self.ropes.get(rope.0 as usize) {
            if r.bullet && force.iter().all(|f| f.is_finite()) {
                self.bullet_rope_force(rope.0, node, force);
            }
        }
    }

    /// Where a rope's nodes are, first to last. Under rapier, evenly along
    /// the line between its two points.
    pub fn soft_rope_nodes(&self, rope: RopeId) -> Vec<[f64; 3]> {
        let Some(Some(r)) = self.ropes.get(rope.0 as usize) else { return Vec::new() };
        if r.bullet {
            return self.bullet_rope_nodes(rope.0);
        }
        let Some([a, b]) = self.soft_rope_ends(rope) else { return Vec::new() };
        let last = f64::from(r.nodes.max(2) - 1);
        (0..r.nodes).map(|i| [0, 1, 2].map(|k| (b[k] - a[k]) * (f64::from(i) / last) + a[k])).collect()
    }

    /// The impulse of the last anchor pass at a rope's end `end` (0 its
    /// first, 1 its last; the game's `anchor+208`, what a pulley weighs its
    /// ropes by, `sub_1404376F0`). `None` under rapier, whose rope has no
    /// anchors.
    pub fn soft_rope_anchor_impulse(&self, rope: RopeId, end: u32) -> Option<[f64; 3]> {
        let r = self.ropes.get(rope.0 as usize)?.as_ref()?;
        if !r.bullet {
            return None;
        }
        self.bullet_rope_anchor_impulse(rope.0, end)
    }

    /// The two points a rope hangs from, in the world now.
    pub fn soft_rope_ends(&self, rope: RopeId) -> Option<[[f64; 3]; 2]> {
        let r = self.ropes.get(rope.0 as usize)?.as_ref()?;
        let end = |i: usize| -> Option<[f64; 3]> {
            let rigid = self.world.bodies.get(r.ends[i].0)?;
            let a = r.anchors[i];
            let p = rigid.translation() + *rigid.rotation() * Vector::new(a[0], a[1], a[2]);
            Some([p.x, p.y, p.z])
        };
        Some([end(0)?, end(1)?])
    }

    /// A point of a body (from its centre of mass, in its own directions)
    /// in the world now.
    pub fn world_point(&self, body: BodyId, local: [f64; 3]) -> Option<[f64; 3]> {
        let rigid = self.world.bodies.get(body.0)?;
        let p = rigid.translation() + *rigid.rotation() * Vector::new(local[0], local[1], local[2]);
        Some([p.x, p.y, p.z])
    }

    /// The bodies a rope hangs between.
    pub fn soft_rope_bodies(&self, rope: RopeId) -> Option<[BodyId; 2]> {
        Some(self.ropes.get(rope.0 as usize)?.as_ref()?.ends)
    }

    /// Takes a rope out of the world.
    pub fn remove_soft_rope(&mut self, rope: RopeId) {
        let Some(slot) = self.ropes.get_mut(rope.0 as usize) else { return };
        let Some(r) = slot.take() else { return };
        if r.bullet {
            self.bullet_remove_rope(rope.0);
        } else if let Some(joint) = r.joint {
            self.remove_joint(joint);
        }
    }

    /// How far apart a rope's two anchors are now.
    pub fn rope_span(&self, joint: JointId) -> Option<f64> {
        let j = self.world.impulse_joints.get(joint.0)?;
        let (b1, b2) = (self.world.bodies.get(j.body1())?, self.world.bodies.get(j.body2())?);
        let a1 = b1.translation() + *b1.rotation() * j.data.local_frame1.translation;
        let a2 = b2.translation() + *b2.rotation() * j.data.local_frame2.translation;
        Some((a2 - a1).length())
    }

    /// The body a joint to the world is made to: the original scene's
    /// static box at the origin (`PS+480`; `sub_1400F4150` makes it with
    /// half sizes 0.5, mass 0, in group 2 meeting 125), made the first time
    /// it is wanted. The rails' sliders of trains hang on it
    /// (`sub_1403D90A0`).
    pub fn world_anchor(&mut self) -> BodyId {
        if let Some(anchor) = self.anchor {
            return anchor;
        }
        let collider = ColliderBuilder::cuboid(0.5, 0.5, 0.5)
            .collision_groups(InteractionGroups::new(Group::from_bits_truncate(2), Group::from_bits_truncate(125), InteractionTestMode::And))
            .friction(FRICTION)
            .friction_combine_rule(CoefficientCombineRule::Multiply);
        let (handle, _) = self.world.insert(RigidBodyBuilder::fixed(), collider);
        if self.bullet.is_some() {
            self.bullet_anchor(handle);
        }
        self.body_seen(handle);
        self.anchor = Some(BodyId(handle));
        BodyId(handle)
    }

    /// A slider's motor as the original commands it (`sub_1400F8FB0`):
    /// on, the force as given - Bullet takes a force below nought as it
    /// is (its solver then bounds the row from both ends the wrong way
    /// round); the library only its size - and the speed.
    pub fn drive_slider(&mut self, joint: JointId, on: bool, force: f64, target: f64) {
        let Some(current) = self.world.impulse_joints.get(joint.0) else { return };
        let (force_lib, speed) = if on && force.is_finite() && target.is_finite() { (force.abs(), target) } else { (0.0, 0.0) };
        let same = current.data.motor(JointAxis::LinX).is_some_and(|m| (m.max_force - force_lib).abs() <= 1e-6 * force_lib.max(1.0) && (m.target_vel - speed).abs() <= 1e-4);
        if !same {
            if let Some(changed) = self.world.impulse_joints.get_mut(joint.0, false) {
                changed.data.set_motor_velocity(JointAxis::LinX, speed, super::MOTOR_FACTOR);
                changed.data.set_motor_max_force(JointAxis::LinX, force_lib);
            }
        }
        if self.bullet.is_some() {
            self.bullet_drive_signed(joint.0, on, force, target);
        }
    }

    /// Where a body's centre of mass is, and its speed.
    pub fn centre_of(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        let rigid = self.world.bodies.get(body.0)?;
        let (at, v) = (rigid.translation(), rigid.linvel());
        Some(([at.x, at.y, at.z], [v.x, v.y, v.z]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mass::{BodyMass, Solid};

    /// A plank of 2 x 0.5 x 6 m (1000 kg, 354 kg m2 about its length),
    /// and a propeller's blades of 10 kg on a hinge along its length, the
    /// motor brought up to `speed` rad/s over a second; free in the air.
    /// Returns the spins of the two about the hinge after 1, 2, 3, 4 s.
    fn spun(speed: f64, spin_inertia: f64) -> Vec<(f64, f64)> {
        let mut solid = Vec::new();
        for x in 0..8 {
            for y in 0..2 {
                for z in 0..24 {
                    solid.push(Solid { position: [x, y, z], shape: 0 });
                }
            }
        }
        let hull = crate::hull::Hull::of(&[BodyMass { mass: 1000.0, centre: [0.875, 0.125, 2.875], solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap();
        let mut space = Space::new();
        let plank = space.add_vehicle(&hull, [0.0, 1000.0, 0.0], [0.0, 0.0, 0.0, 1.0], false);
        let (x, axis, z) = ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]);
        let boxes = (0..4)
            .map(|i| {
                let a = std::f64::consts::FRAC_PI_2 * f64::from(i);
                let out = [a.cos(), -a.sin(), 0.0];
                // out x axis: a rotation, not a reflection.
                let across = [out[1], -out[0], 0.0];
                ([-0.875 * out[0], -0.875 * out[1], 0.0], [0.625, 0.0625, 0.25], [out, axis, across])
            })
            .collect();
        let frame = [x, [0.0, 1.0, 0.0], axis];
        let part = Part {
            centre: [0.0, 0.0, 3.5],
            shape: Shape::Boxes(boxes),
            mass: 10.0,
            inertia: Some(([0.0; 3], [7.5, spin_inertia, 7.5], [x, axis, z])),
            gravity: 1.0,
            friction: f64::NAN,
            spin_loss: 0.0,
            joint: JointSpec { slider: false, origins: [[0.0, 0.0, 3.25], [0.0, 0.0, -0.25]], axes: [frame, frame], limits: None },
            groups: Some((8, 119)),
        };
        let (blades, joint) = space.add_part(plank, &part).unwrap();
        let mut seen = Vec::new();
        for tick in 1..=240 {
            space.drive_joint(joint, true, 1000.0, (speed * f64::from(tick) / 60.0).min(speed), true);
            space.step();
            if tick % 60 == 0 {
                seen.push((space.frame(plank).unwrap().spin[2], space.frame(blades).unwrap().spin[2]));
            }
        }
        seen
    }

    /// The library keeps every body under a quarter turn a step
    /// (`MAX_ROTATION` of its solver, 47.1 rad/s at 60 steps a second):
    /// blades driven faster are held there, and the hinge's motor turns
    /// the vehicle the other way to make up the difference - a spin from
    /// nothing. Below it, what the blades gain the plank loses (the plank,
    /// a vehicle's body, then loses a tenth of its spin a second to the
    /// air; the blades nothing).
    #[test]
    fn blades_on_a_hinge_keep_the_spin_they_are_given() {
        // Written for rapier's quarter-turn cap and the given inertia; Bullet has no cap and takes the compound's own inertia; pinned to rapier so that
        // `SW_PHYSICS=bullet` does not choose for it.
        crate::space::with_backend(crate::space::Backend::Rapier, blades_on_a_hinge_keep_the_spin_they_are_given_on_rapier);
    }

    fn blades_on_a_hinge_keep_the_spin_they_are_given_on_rapier() {
        let slow = spun(58.0 / 3.0, 45.0);
        let fast = spun(58.0, 15.0);
        println!("physics: blades on a hinge, (plank, blades) rad/s at 1-4 s: driven at 19.3 rad/s with 45 kg m2 {slow:.2?}; at 58 rad/s with 15 kg m2 {fast:.2?}");
        let (plank, blades) = slow[0];
        assert!((plank * 1000.0 / 12.0 * 4.25 + blades * 45.0).abs() < 0.08 * blades.abs() * 45.0, "{slow:?}");
        for (plank, blades) in &slow {
            assert!((plank - blades).abs() > 19.0 && (plank - blades).abs() < 19.6, "{slow:?}");
        }
        assert!(fast[3].1.abs() < 47.3 && fast[3].0.abs() > 5.0, "{fast:?}");
    }
}
