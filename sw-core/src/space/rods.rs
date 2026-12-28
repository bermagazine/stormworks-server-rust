//! Drill rods in the physics (`reference/notes/oil.md`): the world's
//! objects of type 73 (`sub_140408130`, `sub_1404012F0`, `sub_1400F58A0`;
//! the apply `sub_1400F0270` -> `sub_1400ECFF0` with axis 3) and the
//! constraints the class-59 oil rig's parts hold them with (`sub_140367370`:
//! a slider, a hinge, a fixed constraint, a ball socket; the helpers
//! `sub_1400F6FE0`, `sub_1400F71D0`, `sub_1400F6A80`, `sub_1400F8E30`,
//! `sub_1400F8EF0`, `sub_1400F8FB0`, `sub_1400F9070`, `sub_1400F89D0`,
//! `sub_1400F8910`, `sub_1400F7B90`).
//!
//! A rod is a cylinder about its own Z: radius 0.125, 10 m a segment, 100 kg
//! a segment, in collision group 33 meeting everything; Bullet's defaults
//! for the rest (no damping, friction 0.5). The frames of the constraints
//! are given as the original builds them: on each body, from its centre of
//! mass, an origin and three axes in the body's own directions (the game's
//! rows; `sub_1400EC3D0` turns them into Bullet's columns).

use rapier3d_f64::prelude::*;

use super::{BodyId, JointId, Space};

/// A rod's radius (`min(0.25, 0.25) * 0.5`), the length of one segment and
/// its mass (`sub_140407320` case 163: density 100).
pub const RADIUS: f64 = 0.125;
pub const SEGMENT: f64 = 10.0;
pub const SEGMENT_MASS: f64 = 100.0;
/// The collision group and mask a rod is made with on the server
/// (`byte_140AB0E39`), and the mask a well head gives the rod it holds
/// (`sub_1400F89D0(.., 33, -3)`).
pub const GROUP: i32 = 33;
pub const MASK: i32 = -1;
pub const WELL_HEAD_MASK: i32 = -3;
/// Bullet's default friction (`btRigidBodyConstructionInfo`).
const FRICTION: f64 = 0.5;

/// What tells a rod's joint apart (`user_data`): a rod's slider is read
/// back as the vehicles' sliders are ([`Space::joint_position`]).
const ROD_SLIDER: u128 = super::SLIDER;
const ROD_OTHER: u128 = 7;

/// A frame on a body: its origin from the body's centre of mass and its
/// X, Y and Z axes in the body's directions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RodFrame {
    pub origin: [f64; 3],
    pub axes: [[f64; 3]; 3],
}

impl RodFrame {
    /// A frame of the game's 4x4 (rows: the axes, then the origin).
    pub fn of(m: &[f64; 16]) -> RodFrame {
        RodFrame { origin: [m[12], m[13], m[14]], axes: [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]] }
    }

    fn pose(&self) -> Pose {
        let v = |p: [f64; 3]| Vector::new(p[0], p[1], p[2]);
        let [x, y, z] = self.axes.map(v);
        Pose::from_parts(v(self.origin), Rotation::from_mat3(&Matrix::from_cols(x, y, z)).normalize())
    }
}

/// The kinds of constraint a part holds a rod with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RodJoint {
    /// `btSliderConstraint(A, B, FA, FB, true)`: slides along, and turns
    /// about, the frames' X; linear limits as given, the angular ones (1,
    /// -1): free.
    Slider { frames: [RodFrame; 2], limits: [f64; 2] },
    /// `btHingeConstraint(A, B, FA, FB, false)`, turning about the frames'
    /// Z, the two bodies not colliding.
    Hinge { frames: [RodFrame; 2] },
    /// `btFixedConstraint(A, B, FA, FB)`, not colliding.
    Fixed { frames: [RodFrame; 2] },
    /// `btPoint2PointConstraint(A, B, pA, pB)`, colliding.
    Ball { pivots: [[f64; 3]; 2] },
}

/// What the Bullet side is asked to do (`bullet::bullet_rod`).
#[derive(Debug, Clone, Copy)]
pub(super) enum RodOp {
    Body { handle: RigidBodyHandle, half: [f64; 3], mass: f64 },
    Resize { handle: RigidBodyHandle, half: [f64; 3], mass: f64 },
    Groups { handle: RigidBodyHandle, group: i32, mask: i32 },
    Ignore { a: RigidBodyHandle, b: RigidBodyHandle, ignore: bool },
    Velocity { handle: RigidBodyHandle, velocity: [f64; 3], spin: [f64; 3] },
    Pose { handle: RigidBodyHandle, position: [f64; 3], rotation: [f64; 4] },
    Joint { id: ImpulseJointHandle, a: RigidBodyHandle, b: RigidBodyHandle, joint: RodJoint },
    SliderLimits { id: ImpulseJointHandle, linear: [f64; 2] },
    Spin { id: ImpulseJointHandle, max_force: f64, target: f64 },
}

/// The half extents of a rod of `segments`.
pub fn half_extents(segments: i32) -> [f64; 3] {
    [RADIUS, RADIUS, SEGMENT * 0.5 * f64::from(segments)]
}

fn groups(group: i32, mask: i32) -> InteractionGroups {
    InteractionGroups::new(Group::from_bits_truncate(group as u32), Group::from_bits_truncate(mask as u32), InteractionTestMode::And)
}

impl Space {
    /// Puts a rod of `segments` into the world, its middle at `position`,
    /// turned by `rotation` (x, y, z, w), moving at `velocity`: mass `100
    /// n`, a `btCylinderShapeZ` of half extents (0.125, 0.125, 5 n).
    pub fn add_rod(&mut self, position: [f64; 3], rotation: [f64; 4], segments: i32, velocity: [f64; 3]) -> BodyId {
        let half = half_extents(segments);
        let mass = SEGMENT_MASS * f64::from(segments);
        let turn = Rotation::from_xyzw(rotation[0], rotation[1], rotation[2], rotation[3]).normalize();
        let body = RigidBodyBuilder::dynamic().pose(Pose::from_parts(Vector::new(position[0], position[1], position[2]), turn)).linvel(Vector::new(velocity[0], velocity[1], velocity[2]));
        // The library's cylinder stands on its Y: turned onto Z.
        let collider = ColliderBuilder::cylinder(half[2], RADIUS)
            .position(Pose::from_parts(Vector::ZERO, Rotation::from_rotation_arc(Vector::Y, Vector::Z)))
            .collision_groups(groups(GROUP, MASK))
            .friction(FRICTION)
            .mass(mass);
        let (handle, _) = self.world.insert(body, collider);
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::Body { handle, half, mass });
            if velocity != [0.0; 3] {
                self.bullet_rod(RodOp::Velocity { handle, velocity, spin: [0.0; 3] });
            }
        }
        self.body_seen(handle);
        BodyId(handle)
    }

    /// A rod's new length (`sub_140449630` -> `sub_1404016B0`): the
    /// cylinder's half length `5 n`, and the mass `100` whatever its
    /// length (`sub_1400F8860` with `100 * scale^3`, not times `n`, as the
    /// original sets it).
    pub fn resize_rod(&mut self, rod: BodyId, segments: i32) {
        let half = half_extents(segments);
        let mass = SEGMENT_MASS;
        let Some(rigid) = self.world.bodies.get(rod.0) else { return };
        let colliders: Vec<ColliderHandle> = rigid.colliders().to_vec();
        for c in colliders {
            if let Some(collider) = self.world.colliders.get_mut(c) {
                collider.set_shape(SharedShape::cylinder(half[2], RADIUS));
                collider.set_mass(mass);
            }
        }
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::Resize { handle: rod.0, half, mass });
        }
        self.body_seen(rod.0);
        self.wake(rod);
    }

    /// A body taken out and put back into another collision group, meeting
    /// another mask (`sub_1400F89D0`).
    pub fn set_collision_groups(&mut self, body: BodyId, group: i32, mask: i32) {
        let Some(rigid) = self.world.bodies.get(body.0) else { return };
        let colliders: Vec<ColliderHandle> = rigid.colliders().to_vec();
        for c in colliders {
            if let Some(collider) = self.world.colliders.get_mut(c) {
                collider.set_collision_groups(groups(group, mask));
            }
        }
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::Groups { handle: body.0, group, mask });
        }
    }

    /// Two bodies that do not meet (`sub_1400F8910`,
    /// `btCollisionObject::setIgnoreCollisionCheck`). In the library a
    /// joint without contacts between the two stands for it.
    pub fn ignore_pair(&mut self, a: BodyId, b: BodyId) {
        if self.world.bodies.get(a.0).is_none() || self.world.bodies.get(b.0).is_none() {
            return;
        }
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::Ignore { a: a.0, b: b.0, ignore: true });
        }
    }

    /// The two meet again (`sub_1400F8910(.., 0)`).
    pub fn ignore_pair_off(&mut self, a: BodyId, b: BodyId) {
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::Ignore { a: a.0, b: b.0, ignore: false });
        }
    }

    /// Sets a body's spin (`sub_1400F7B90`: the angular velocity, the body
    /// roused).
    pub fn set_spin(&mut self, body: BodyId, spin: [f64; 3]) {
        let Some(rigid) = self.world.bodies.get_mut(body.0) else { return };
        rigid.set_angvel(Vector::new(spin[0], spin[1], spin[2]), true);
        let v = rigid.linvel();
        let velocity = [v.x, v.y, v.z];
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::Velocity { handle: body.0, velocity, spin });
        }
    }

    /// Puts a body elsewhere, turned (`sub_1400F7460`, set_transform).
    pub fn set_pose(&mut self, body: BodyId, position: [f64; 3], rotation: [f64; 4]) {
        let Some(rigid) = self.world.bodies.get_mut(body.0) else { return };
        let turn = Rotation::from_xyzw(rotation[0], rotation[1], rotation[2], rotation[3]).normalize();
        rigid.set_position(Pose::from_parts(Vector::new(position[0], position[1], position[2]), turn), true);
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::Pose { handle: body.0, position, rotation });
        }
        self.body_seen(body.0);
    }

    /// Joins a rod and a body as an oil rig's part does ([`RodJoint`]);
    /// `a` is the constraint's first body (the rod for a slider, the
    /// vehicle's for the others, as the original passes them).
    pub fn add_rod_joint(&mut self, a: BodyId, b: BodyId, joint: RodJoint) -> Option<JointId> {
        self.world.bodies.get(a.0)?;
        self.world.bodies.get(b.0)?;
        let built = match joint {
            RodJoint::Slider { frames, limits } => {
                let locked = JointAxesMask::LIN_Y | JointAxesMask::LIN_Z | JointAxesMask::ANG_Y | JointAxesMask::ANG_Z;
                let mut j = GenericJointBuilder::new(locked)
                    .local_frame1(frames[0].pose())
                    .local_frame2(frames[1].pose())
                    .contacts_enabled(false)
                    .motor_velocity(JointAxis::LinX, 0.0, super::MOTOR_FACTOR)
                    .motor_max_force(JointAxis::LinX, 0.0)
                    .user_data(ROD_SLIDER)
                    .build();
                j.set_limits(JointAxis::LinX, [limits[0].min(limits[1]), limits[0].max(limits[1])]);
                j
            }
            RodJoint::Hinge { frames } => {
                // The library's hinge turns about its frames' X: Z onto it.
                let turn = |f: RodFrame| {
                    let mut p = f.pose();
                    p.rotation *= Rotation::from_rotation_arc(Vector::X, Vector::Z);
                    p
                };
                GenericJointBuilder::new(JointAxesMask::LOCKED_REVOLUTE_AXES)
                    .local_frame1(turn(frames[0]))
                    .local_frame2(turn(frames[1]))
                    .contacts_enabled(false)
                    .user_data(ROD_OTHER)
                    .build()
            }
            RodJoint::Fixed { frames } => GenericJointBuilder::new(JointAxesMask::LOCKED_FIXED_AXES)
                .local_frame1(frames[0].pose())
                .local_frame2(frames[1].pose())
                .contacts_enabled(false)
                .user_data(ROD_OTHER)
                .build(),
            RodJoint::Ball { pivots } => {
                let v = |p: [f64; 3]| Vector::new(p[0], p[1], p[2]);
                GenericJointBuilder::new(JointAxesMask::LOCKED_SPHERICAL_AXES)
                    .local_frame1(Pose::from_parts(v(pivots[0]), Rotation::IDENTITY))
                    .local_frame2(Pose::from_parts(v(pivots[1]), Rotation::IDENTITY))
                    .contacts_enabled(true)
                    .user_data(ROD_OTHER)
                    .build()
            }
        };
        let id = self.world.insert_impulse_joint(a.0, b.0, built);
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::Joint { id, a: a.0, b: b.0, joint });
        }
        self.wake(a);
        self.wake(b);
        Some(JointId(id))
    }

    /// A rod's slider's linear limits (`sub_1400F8E30`).
    pub fn set_rod_slider_limits(&mut self, joint: JointId, low: f64, high: f64) {
        if let Some(j) = self.world.impulse_joints.get_mut(joint.0, false) {
            j.data.set_limits(JointAxis::LinX, [low.min(high), low.max(high)]);
        }
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::SliderLimits { id: joint.0, linear: [low, high] });
        }
    }

    /// A rod's slider's turning motor (`sub_1400F9070`): always on, this
    /// strong, at this speed (radians a second about the frames' X).
    pub fn spin_rod_slider(&mut self, joint: JointId, max_force: f64, target: f64) {
        let Some(current) = self.world.impulse_joints.get(joint.0) else { return };
        let same = current.data.motor(JointAxis::AngX).is_some_and(|m| (m.max_force - max_force).abs() <= 1e-6 * max_force.max(1.0) && (m.target_vel - target).abs() <= 1e-4);
        if !same {
            if let Some(j) = self.world.impulse_joints.get_mut(joint.0, false) {
                j.data.set_motor_velocity(JointAxis::AngX, target, super::MOTOR_FACTOR);
                j.data.set_motor_max_force(JointAxis::AngX, max_force.abs());
            }
        }
        if self.bullet.is_some() {
            self.bullet_rod(RodOp::Spin { id: joint.0, max_force, target });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A rod of two segments let fall onto the sea floor's plane comes to
    /// lie on it: its middle a radius above it, its length still 20 m.
    #[test]
    fn a_rod_falls_and_lies() {
        // Written for rapier's cylinder: under Bullet (btCylinderShapeZ with its margin) the rod lies 0.05 m lower; pinned to rapier so that
        // `SW_PHYSICS=bullet` does not choose for it.
        crate::space::with_backend(crate::space::Backend::Rapier, a_rod_falls_and_lies_on_rapier);
    }

    fn a_rod_falls_and_lies_on_rapier() {
        let mut space = Space::new();
        let rod = space.add_rod([0.0, super::super::SEA_FLOOR + 2.0, 0.0], [0.0, 0.0, 0.0, 1.0], 2, [0.0; 3]);
        assert!((space.frame(rod).unwrap().mass - 200.0).abs() < 1e-9);
        for _ in 0..240 {
            space.step();
        }
        let f = space.frame(rod).unwrap();
        assert!((f.centre[1] - (super::super::SEA_FLOOR + RADIUS)).abs() < 0.05, "{f:?}");
    }

    /// A rod on a slider to a fixed body: free to slide within its limits
    /// and to turn about its length, and the turning motor turns it.
    #[test]
    fn a_rod_on_a_slider_turns_with_its_motor_and_stops_at_its_limit() {
        let mut space = Space::new();
        let anchor = space.world_anchor();
        // The rod stands upright 50 m up; the slider's axis its length.
        let up = [std::f64::consts::FRAC_1_SQRT_2 * -1.0, 0.0, 0.0, std::f64::consts::FRAC_1_SQRT_2];
        let rod = space.add_rod([0.0, 50.0, 0.0], up, 1, [0.0; 3]);
        let along_z = RodFrame { origin: [0.0; 3], axes: [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]] };
        let at_anchor = RodFrame { origin: [0.0, 50.0, 0.0], axes: [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]] };
        let joint = space.add_rod_joint(rod, anchor, RodJoint::Slider { frames: [along_z, at_anchor], limits: [-2.0, 2.0] }).unwrap();
        space.spin_rod_slider(joint, 10000.0, 3.0);
        for _ in 0..120 {
            space.step();
        }
        let f = space.frame(rod).unwrap();
        // It fell to its limit, 2 m, and turns about the world's up.
        assert!((f.centre[1] - 48.0).abs() < 0.1, "{f:?}");
        assert!(f.spin[1].abs() > 2.5 && f.spin[0].abs() < 0.1 && f.spin[2].abs() < 0.1, "{f:?}");
    }
}
