//! What the wheels ask of the world beyond what any part asks
//! (`reference/notes/read_wheels.md`): the ray of a ray-cast wheel as the
//! original casts it, a body put elsewhere without touching its motion
//! (the ball of a ray-cast wheel, moved every tick), a hinge's frame on its
//! first body moved and turned, and the ghost sphere of a class-4 wheel.
//!
//! Under Bullet each is the original's; under rapier the ray is the one
//! every part casts (the vehicle's own pieces passed through) and there is
//! no ghost: the class-4 wheel's slip spring and the ray-cast wheel's real
//! ball exist under Bullet only.

use rapier3d_f64::prelude::*;

use super::{BodyId, JointId, RayHit, Space};

/// Bullet's collision group and mask of the ball of a ray-cast wheel on
/// the host (`sub_1402BC300`: `create_sphere(.., 0x220, -1, 0)`) and of a
/// class-4 wheel's ghost (`sub_1402B7DB0`, `sub_1400F6930(.., 0x220, -1)`).
pub const WHEEL_BALL_GROUPS: (u32, u32) = (0x220, u32::MAX);

/// A ghost of the world: a sphere that collides with nothing and tells
/// what it overlaps.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Ghost(pub(super) RigidBodyHandle, pub(super) u32);

/// One point of what a ghost overlapped in the last step
/// (`sub_1400EF780`): on the other thing, with the normal out of it toward
/// the ghost.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GhostTouch {
    pub at: [f64; 3],
    pub normal: [f64; 3],
    /// The body of the world it is; `None` for the ground.
    pub body: Option<BodyId>,
    /// Whether it is a rigid body: not another ghost (`obj+184 != 0`).
    pub rigid: bool,
    /// For the ground: which object of it (each mesh is one, as each of
    /// the original's tile meshes and sea-floor patches is a collision
    /// object of its own), with its frame.
    pub ground: Option<GroundObject>,
}

/// One object of the ground: what [`Space::add_ground_at`] put in, with
/// the frame the original gives that object (`obj+24`): a tile mesh's
/// transform on its tile (`sub_1404797B0`, `set_transform`), a sea-floor
/// patch's middle (`sub_1401D9070`). The wheels hold on to points fixed in
/// it (class 4 `record+92`, class 41 `comp+1960`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundObject {
    /// Which one: 1 and up in the order they were put in; 0 is the floor
    /// under all.
    pub id: u32,
    /// Its frame's origin, in the world.
    pub origin: [f64; 3],
    /// Its frame's x, y and z in the world (the columns of its matrix).
    pub axes: [[f64; 3]; 3],
}

impl GroundObject {
    /// The floor under all, and ground put in without a frame.
    pub const PLAIN: GroundObject = GroundObject { id: 0, origin: [0.0; 3], axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] };

    /// Its turn as a quaternion (x, y, z, w), for a frame whose axes are
    /// at right angles.
    pub fn rotation(&self) -> [f64; 4] {
        let [x, y, z] = self.axes.map(|a| Vector::new(a[0], a[1], a[2]));
        let r = Rotation::from_mat3(&Matrix::from_cols(x, y, z)).normalize();
        [r.x, r.y, r.z, r.w]
    }
}

impl Space {
    /// The ray of a ray-cast wheel (`sub_1400F4BF0` as `sub_1402BD050`
    /// casts it: group 127, mask 255, triangles met from their front only,
    /// the nearest hit that is no wheel's ball). Under Bullet the bodies of
    /// the wheel's own vehicle are met as anything else (2.3.7), and a hit
    /// on the ground says which object of it; under rapier `own` is passed
    /// through, as every ray of a part, and the ground is one.
    pub fn wheel_ray(&self, from: [f64; 3], direction: [f64; 3], length: f64, own: &[BodyId]) -> Option<(RayHit, Option<GroundObject>)> {
        if self.bullet.is_some() {
            return self.bullet_wheel_ray(from, direction, length);
        }
        self.cast_ray_past(from, direction, length, own).map(|hit| (hit, None))
    }

    /// Adds ground as one object of the world with a frame of its own
    /// ([`GroundObject`]): triangles, three corners each, in the world.
    /// Returns how many triangles were taken.
    pub fn add_ground_at(&mut self, corners: &[[f64; 3]], origin: [f64; 3], axes: [[f64; 3]; 3]) -> usize {
        self.add_ground_object(corners, Some((origin, axes)), true, super::FRICTION)
    }

    /// Puts a body's centre of mass at `centre` in the world and changes
    /// nothing else of it - not its turn, its velocities or its sleep: the
    /// original's `event_set_transform` (`sub_1400F1C00`) with the turn read
    /// back from the body, as the ray-cast wheel moves its ball
    /// (`sub_1402BD050`, 0x1402BF6E9).
    pub fn place_body(&mut self, body: BodyId, centre: [f64; 3]) {
        if !centre.iter().all(|v| v.is_finite()) {
            return;
        }
        let Some(rigid) = self.world.bodies.get_mut(body.0) else { return };
        let mut pose = *rigid.position();
        // The library keeps the body's origin; its centre of mass is the
        // one asked for.
        let offset = rigid.center_of_mass() - pose.translation;
        pose.translation = Vector::new(centre[0], centre[1], centre[2]) - offset;
        rigid.set_position(pose, false);
        if self.bullet.is_some() {
            self.bullet_place(body.0, centre);
        }
        self.body_seen(body.0);
    }

    /// Sets the frame a hinge has on its first body: its origin (from the
    /// body's centre of mass) and its X, Y and Z, in that body's
    /// directions; the frame on the second body is kept
    /// (`set_constraint_hinge_set_frames`, `sub_1400F96C0`).
    pub fn set_hinge_frame(&mut self, joint: JointId, origin: [f64; 3], axes: [[f64; 3]; 3]) {
        let Some(j) = self.world.impulse_joints.get_mut(joint.0, false) else { return };
        let [x, y, z] = axes.map(|p| Vector::new(p[0], p[1], p[2]));
        // As `add_joint`: the library's hinge turns about its X.
        let rotation = Rotation::from_mat3(&Matrix::from_cols(z, x, y)).normalize();
        let frame = Pose::from_parts(Vector::new(origin[0], origin[1], origin[2]), rotation);
        let old = j.data.local_frame1;
        if (old.translation - frame.translation).length() < 1e-9 && old.rotation.angle_between(rotation) < 1e-9 {
            return;
        }
        j.data.set_local_frame1(frame);
        if self.bullet.is_some() {
            self.bullet_hinge_frame(joint.0, origin, axes);
        }
    }

    /// A ghost sphere of `radius` with its middle at `centre`, in the
    /// collision group and mask of a class-4 wheel's ([`WHEEL_BALL_GROUPS`]),
    /// told to ignore the bodies `ignore` (`sub_1402B7DB0`: the wheel's
    /// ball and the vehicle's body). The last of `ignore` is the vehicle's
    /// body: the ghost has its owner record (v1.15.33 `sub_14030C610`,
    /// `ghost+192 = body+192`), by which a radar's ray passes it. It goes
    /// when `owner` goes. `None` under rapier.
    pub fn add_ghost(&mut self, owner: BodyId, radius: f64, centre: [f64; 3], ignore: &[BodyId]) -> Option<Ghost> {
        if self.bullet.is_none() || !(radius > 0.0) {
            return None;
        }
        self.bullet_add_ghost(owner.0, 0, radius, centre, ignore)
    }

    /// The same, one of several a body owns (`slot` 1 and up; 0 is
    /// [`Space::add_ghost`]'s): the ghost of a Mag-All (`sub_1402F07B0`:
    /// a sphere of 0.125, `sub_1400F6930(.., 544, -1)`, its own body
    /// ignored by `sub_1400F8CB0`).
    pub fn add_owned_ghost(&mut self, owner: BodyId, slot: u32, radius: f64, centre: [f64; 3], ignore: &[BodyId]) -> Option<Ghost> {
        if self.bullet.is_none() || !(radius > 0.0) {
            return None;
        }
        self.bullet_add_ghost(owner.0, slot, radius, centre, ignore)
    }

    /// Where a ghost is from the next step on (`sub_1400F7750`, the
    /// world transform alone).
    pub fn set_ghost_place(&mut self, ghost: Ghost, centre: [f64; 3]) {
        if self.bullet.is_some() && centre.iter().all(|v| v.is_finite()) {
            self.bullet_ghost_place(ghost, centre);
        }
    }

    /// What a ghost overlapped in the last step, every point of every
    /// manifold of its pairs, in the order Bullet has them.
    pub fn ghost_touches(&self, ghost: Ghost) -> Vec<GhostTouch> {
        if self.bullet.is_none() {
            return Vec::new();
        }
        self.bullet_ghost_touches(ghost)
    }
}
