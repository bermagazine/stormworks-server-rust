//! Bullet 2.87 in double precision, the library the original game server
//! simulates with, set up as the original sets it up
//! (`reference/notes/bullet_solver.md`, B; `physics_overview.md`, 1.3):
//!
//! * a `btDiscreteDynamicsWorld` (with the steps `btSoftRigidDynamicsWorld`
//!   adds for soft bodies: ropes, [`World::add_rope`]) over `btDbvtBroadphase`,
//!   `btCollisionDispatcher` and the stock
//!   `btSequentialImpulseConstraintSolver`;
//! * 10 iterations, ERP 0.2 for joints and contacts, CFM 0, split impulse
//!   on below -0.04 with a turn ERP of 0.1, warm starting 0.85, solver mode
//!   `0x104` (warm starting + SIMD: one friction direction, no random
//!   order), `m_linearSlop` 0.05, restitution 0;
//! * every body with the implicit gyroscopic torque (flag 8), sleeping
//!   thresholds 0.4 m/s and 0.5 rad/s, 2 s to sleep (`gDeactivationTime`),
//!   friction combined by product;
//! * one tick = `stepSimulation(1/60, 1000, 1/rate)`, rate 60, 120 or 180.
//!
//! The library is vendored unmodified (`vendor/bullet-2.87`, zlib licence)
//! and reached through a small C ABI (`src/shim.cpp`). The game's three
//! patches to Bullet (`bullet_solver.md`, A) touch only bodies of a client
//! process (collision flag 0x800) and are not applied.
//!
//! [`World`] owns everything made in it; [`Body`] and [`Joint`] are plain
//! handles that stay invalid once what they name is removed.

use std::collections::HashMap;
use std::ffi::c_int;

mod ffi {
    use std::ffi::c_int;

    #[repr(C)]
    pub struct SwWorld {
        _private: [u8; 0],
    }
    #[repr(C)]
    pub struct SwShape {
        _private: [u8; 0],
    }
    #[repr(C)]
    pub struct SwBody {
        _private: [u8; 0],
    }
    #[repr(C)]
    pub struct SwMesh {
        _private: [u8; 0],
    }
    #[repr(C)]
    pub struct SwJoint {
        _private: [u8; 0],
    }
    #[repr(C)]
    pub struct SwRope {
        _private: [u8; 0],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    pub struct SwContact {
        pub user0: u64,
        pub user1: u64,
        pub child0: i32,
        pub child1: i32,
        pub a: [f64; 3],
        pub b: [f64; 3],
        pub local_a: [f64; 3],
        pub local_b: [f64; 3],
        pub normal: [f64; 3],
        pub distance: f64,
        pub impulse: f64,
        pub friction: [f64; 3],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    pub struct SwHard {
        pub user0: u64,
        pub user1: u64,
        pub step: i32,
        pub unused: i32,
        pub impulse: f64,
        pub local0: [f64; 3],
        pub local1: [f64; 3],
        pub inv_mass0: f64,
        pub inv_mass1: f64,
    }

    extern "C" {
        pub fn swb_hard_contacts(w: *const SwWorld, out: *mut SwHard, capacity: c_int) -> c_int;
        pub fn swb_trees_leans(w: *mut SwWorld, rows: *const f64);
        pub fn swb_trees_add(w: *mut SwWorld, cell: u32, x: c_int, z: c_int, trees: *const f64, count: c_int);
        pub fn swb_trees_free(w: *mut SwWorld, cell: u32);
        pub fn swb_tree_remove(w: *mut SwWorld, tree: u64);
        pub fn swb_tree_place(w: *const SwWorld, tree: u64, centre: *mut f64) -> c_int;
        pub fn swb_trees_bodies(w: *const SwWorld) -> c_int;
        pub fn swb_trees_felled(w: *const SwWorld, out: *mut u64, capacity: c_int) -> c_int;
        pub fn swb_world_new(rate: c_int) -> *mut SwWorld;
        pub fn swb_world_free(w: *mut SwWorld);
        pub fn swb_world_set_rate(w: *mut SwWorld, rate: c_int);
        pub fn swb_world_set_oriented_ground(w: *mut SwWorld, on: c_int);
        pub fn swb_world_set_fast_contacts(w: *mut SwWorld, threshold: f64);
        pub fn swb_world_fast_count(w: *const SwWorld) -> i64;
        pub fn swb_world_fast_pairs(w: *const SwWorld) -> i64;
        #[cfg(test)]
        pub fn swb_world_stock_compound_pairs(w: *mut SwWorld);
        #[cfg(test)]
        pub fn swb_world_stock_mesh_pairs(w: *mut SwWorld);
        #[cfg(test)]
        pub fn swb_world_stock_solver(w: *mut SwWorld);
        pub fn swb_world_children(w: *mut SwWorld) -> i64;
        #[cfg(test)]
        pub fn swb_world_most_children(w: *mut SwWorld, most: c_int);
        #[cfg(test)]
        pub fn swb_world_children_looked_for(w: *mut SwWorld) -> i64;
        #[cfg(test)]
        pub fn swb_world_shared_pairs(w: *mut SwWorld) -> c_int;
        pub fn swb_set_stock_mesh(on: c_int);
        pub fn swb_world_set_collision_threads(w: *mut SwWorld, threads: c_int);
        pub fn swb_world_step(w: *mut SwWorld) -> c_int;
        pub fn swb_profile_text(out: *mut u8, capacity: usize) -> usize;
        pub fn swb_profile_reset();
        pub fn swb_profile_enable(on: c_int);

        pub fn swb_compound_new() -> *mut SwShape;
        pub fn swb_compound_box(s: *mut SwShape, pose: *const f64, half: *const f64, tag: c_int);
        pub fn swb_compound_sphere(s: *mut SwShape, pose: *const f64, radius: f64, tag: c_int);
        pub fn swb_compound_cylinder(s: *mut SwShape, pose: *const f64, radius: f64, half_height: f64, tag: c_int);
        pub fn swb_compound_hull(s: *mut SwShape, pose: *const f64, points: *const f64, count: c_int, margin: f64, tag: c_int);
        pub fn swb_compound_count(s: *const SwShape) -> c_int;
        pub fn swb_compound_free(s: *mut SwShape);

        pub fn swb_body_compound(
            w: *mut SwWorld,
            s: *mut SwShape,
            mass: f64,
            inertia: *const f64,
            pose: *const f64,
            group: c_int,
            mask: c_int,
            friction: f64,
            user: u64,
        ) -> *mut SwBody;
        pub fn swb_body_mesh(w: *mut SwWorld, corners: *const f64, triangles: c_int, group: c_int, mask: c_int, friction: f64, user: u64) -> *mut SwBody;
        pub fn swb_body_mesh_at(w: *mut SwWorld, corners: *const f64, triangles: c_int, frame: *const f64, group: c_int, mask: c_int, friction: f64, user: u64) -> *mut SwBody;
        pub fn swb_mesh_new(corners: *const f64, triangles: c_int, wide: c_int) -> *mut SwMesh;
        pub fn swb_mesh_free(m: *mut SwMesh);
        pub fn swb_body_mesh_made(w: *mut SwWorld, m: *mut SwMesh, frame: *const f64, group: c_int, mask: c_int, friction: f64, user: u64) -> *mut SwBody;
        pub fn swb_body_plane(w: *mut SwWorld, normal: *const f64, constant: f64, friction: f64, user: u64) -> *mut SwBody;
        pub fn swb_body_free(w: *mut SwWorld, b: *mut SwBody);
        pub fn swb_world_forget_pairs(w: *mut SwWorld, bodies: *const *mut SwBody, count: c_int);
        pub fn swb_body_cylinder_z(w: *mut SwWorld, half: *const f64, mass: f64, pose: *const f64, group: c_int, mask: c_int, friction: f64, user: u64) -> *mut SwBody;
        pub fn swb_body_set_cylinder(w: *mut SwWorld, b: *mut SwBody, half: *const f64, mass: f64);
        pub fn swb_body_capsule(w: *mut SwWorld, radius: f64, height: f64, mass: f64, pose: *const f64, group: c_int, mask: c_int, friction: f64, user: u64, no_sleep: c_int) -> *mut SwBody;
        pub fn swb_body_sphere(w: *mut SwWorld, radius: f64, mass: f64, pose: *const f64, group: c_int, mask: c_int, friction: f64, user: u64, no_sleep: c_int) -> *mut SwBody;
        pub fn swb_body_set_collision_flags(b: *mut SwBody, flags: c_int);
        pub fn swb_body_box(w: *mut SwWorld, half: *const f64, mass: f64, pose: *const f64, group: c_int, mask: c_int, friction: f64, user: u64) -> *mut SwBody;
        pub fn swb_body_set_ccd(b: *mut SwBody, threshold: f64, radius: f64);
        pub fn swb_body_set_angular_factor(b: *mut SwBody, factor: f64);
        pub fn swb_body_set_angular_factor_axes(b: *mut SwBody, factor: *const f64);
        pub fn swb_body_capsule_z(w: *mut SwWorld, radius: f64, height: f64, mass: f64, pose: *const f64, group: c_int, mask: c_int, friction: f64, user: u64) -> *mut SwBody;
        pub fn swb_body_set_mass(b: *mut SwBody, mass: f64);
        pub fn swb_body_set_friction(b: *mut SwBody, friction: f64);
        pub fn swb_body_set_world_transform(b: *mut SwBody, pose: *const f64);
        pub fn swb_body_set_groups(w: *mut SwWorld, b: *mut SwBody, group: c_int, mask: c_int);
        pub fn swb_body_state(b: *const SwBody, out: *mut f64);
        pub fn swb_body_activation(b: *const SwBody) -> c_int;
        pub fn swb_body_owner(b: *mut SwBody, owner: c_int);
        pub fn swb_body_owned_by(b: *const SwBody) -> c_int;
        pub fn swb_body_activate(b: *mut SwBody);
        pub fn swb_body_set_gravity(b: *mut SwBody, g: *const f64);
        pub fn swb_body_set_damping(b: *mut SwBody, linear: f64, angular: f64);
        pub fn swb_body_set_sleeping_thresholds(b: *mut SwBody, linear: f64, angular: f64);
        pub fn swb_body_set_idle(b: *mut SwBody, seconds: f64);
        pub fn swb_body_set_velocity(b: *mut SwBody, v: *const f64, w: *const f64);
        pub fn swb_body_set_pose(b: *mut SwBody, pose: *const f64);
        pub fn swb_body_place_static(w: *mut SwWorld, b: *mut SwBody, pose: *const f64);
        pub fn swb_body_force(b: *mut SwBody, force: *const f64, torque: *const f64);
        pub fn swb_body_force_at(b: *mut SwBody, force: *const f64, at: *const f64);
        pub fn swb_body_impulse(b: *mut SwBody, impulse: *const f64, at: *const f64);
        pub fn swb_body_mass(b: *const SwBody, out: *mut f64);
        pub fn swb_body_ignore(w: *mut SwWorld, a: *mut SwBody, b: *mut SwBody, ignore: c_int);
        pub fn swb_body_aabb(b: *const SwBody, skip: c_int, out: *mut f64) -> c_int;
        pub fn swb_body_reaches(b: *const SwBody, skip: c_int, below: f64, above: f64) -> c_int;
        pub fn swb_body_wide_aabb(b: *const SwBody, out: *mut f64);
        pub fn swb_body_child(b: *const SwBody, index: c_int, pose: *mut f64, kind: *mut c_int, tag: *mut c_int) -> c_int;

        pub fn swb_hinge(w: *mut SwWorld, a: *mut SwBody, b: *mut SwBody, fa: *const f64, fb: *const f64, nocollide: c_int) -> *mut SwJoint;
        pub fn swb_hinge_limit(j: *mut SwJoint, low: f64, high: f64, softness: f64, bias: f64, relaxation: f64);
        pub fn swb_hinge_motor(j: *mut SwJoint, on: c_int, target: f64, max_impulse: f64);
        pub fn swb_hinge_angle(j: *mut SwJoint) -> f64;
        pub fn swb_joint_feedback(j: *mut SwJoint, on: c_int);
        pub fn swb_joint_applied_impulse(j: *mut SwJoint) -> f64;
        pub fn swb_hinge_frames(j: *mut SwJoint, fa: *const f64, fb: *const f64);
        pub fn swb_slider(w: *mut SwWorld, a: *mut SwBody, b: *mut SwBody, fa: *const f64, fb: *const f64, nocollide: c_int) -> *mut SwJoint;
        pub fn swb_slider_limits(j: *mut SwJoint, lin_low: f64, lin_high: f64, ang_low: f64, ang_high: f64);
        pub fn swb_slider_motor(j: *mut SwJoint, on: c_int, target: f64, max_force: f64);
        pub fn swb_slider_position(j: *mut SwJoint) -> f64;
        pub fn swb_slider_angular_motor(j: *mut SwJoint, target: f64, max_force: f64);
        pub fn swb_slider_frames(j: *mut SwJoint, fa: *const f64, fb: *const f64);
        pub fn swb_fixed(w: *mut SwWorld, a: *mut SwBody, b: *mut SwBody, fa: *const f64, fb: *const f64) -> *mut SwJoint;
        pub fn swb_point(w: *mut SwWorld, a: *mut SwBody, b: *mut SwBody, pa: *const f64, pb: *const f64, nocollide: c_int) -> *mut SwJoint;
        pub fn swb_fixed_frames(j: *mut SwJoint, fa: *const f64, fb: *const f64);
        pub fn swb_point_pivot(j: *mut SwJoint, pa: *const f64);
        pub fn swb_cone_twist(w: *mut SwWorld, a: *mut SwBody, b: *mut SwBody, fa: *const f64, fb: *const f64) -> *mut SwJoint;
        pub fn swb_cone_twist_limit(j: *mut SwJoint, swing1: f64, swing2: f64, twist: f64, softness: f64, bias: f64, relaxation: f64);
        pub fn swb_cone_twist_damping(j: *mut SwJoint, damping: f64);
        pub fn swb_joint_relink(w: *mut SwWorld, j: *mut SwJoint, nocollide: c_int);
        pub fn swb_contact_sums(w: *const SwWorld, users: *mut u64, sums: *mut f64, capacity: c_int) -> c_int;
        pub fn swb_set_sum_contacts(on: c_int);
        pub fn swb_hinge_motor_state(j: *const SwJoint, out: *mut f64);
        pub fn swb_joint_free(w: *mut SwWorld, j: *mut SwJoint);

        pub fn swb_rope_new(w: *mut SwWorld, from: *const f64, to: *const f64, res: c_int, mass: f64, damping: f64, iterations: c_int) -> *mut SwRope;
        pub fn swb_rope_anchor(r: *mut SwRope, node: c_int, b: *mut SwBody, local: *const f64);
        pub fn swb_rope_rest_length(r: *mut SwRope, length: f64);
        pub fn swb_rope_force(r: *mut SwRope, node: c_int, f: *const f64);
        pub fn swb_rope_velocity(r: *mut SwRope, node: c_int, v: *const f64);
        pub fn swb_rope_anchor_impulse(r: *const SwRope, i: c_int, out: *mut f64) -> c_int;
        pub fn swb_rope_damping(r: *mut SwRope, damping: f64);
        pub fn swb_rope_nodes(r: *const SwRope, out: *mut f64, capacity: c_int) -> c_int;
        pub fn swb_ropes_set_gravity(w: *mut SwWorld, gy: f64);
        pub fn swb_rope_motion(r: *const SwRope, out: *mut f64, capacity: c_int) -> c_int;
        pub fn swb_rope_place(r: *mut SwRope, node: c_int, motion: *const f64);
        pub fn swb_rope_head(r: *const SwRope, out: *mut f64) -> c_int;
        pub fn swb_rope_free(w: *mut SwWorld, r: *mut SwRope);

        pub fn swb_ray(
            w: *mut SwWorld,
            from: *const f64,
            to: *const f64,
            skip: *const *const SwBody,
            count: c_int,
            tag: c_int,
            out: *mut f64,
            user: *mut u64,
        ) -> c_int;
        pub fn swb_contacts(w: *const SwWorld, out: *mut SwContact, capacity: c_int) -> c_int;

        // Wheels.
        pub fn swb_wheel_ray(w: *mut SwWorld, from: *const f64, to: *const f64, ball: c_int, own: *const SwBody, out: *mut f64, user: *mut u64) -> c_int;
        pub fn swb_body_move(b: *mut SwBody, position: *const f64);
        pub fn swb_ghost_sphere(w: *mut SwWorld, radius: f64, pose: *const f64, group: c_int, mask: c_int, number: c_int) -> *mut SwGhost;
        pub fn swb_ghost_capsule(w: *mut SwWorld, radius: f64, height: f64, pose: *const f64, group: c_int, mask: c_int, user: u64) -> *mut SwGhost;
        pub fn swb_ghost_free(w: *mut SwWorld, g: *mut SwGhost);
        pub fn swb_ghost_set_pose(g: *mut SwGhost, pose: *const f64);
        pub fn swb_ghost_ignore(w: *mut SwWorld, g: *mut SwGhost, b: *mut SwBody, ignore: c_int);
        pub fn swb_ghost_contacts(w: *mut SwWorld, g: *mut SwGhost, out: *mut SwGhostContact, capacity: c_int) -> c_int;
        pub fn swb_ray_all(w: *mut SwWorld, from: *const f64, to: *const f64, group: c_int, mask: c_int, out: *mut SwRayHit, capacity: c_int) -> c_int;
        pub fn swb_ray_solid(w: *mut SwWorld, from: *const f64, to: *const f64, group: c_int, mask: c_int, out: *mut SwRayHit, capacity: c_int) -> c_int;
        pub fn swb_sphere_overlaps(w: *mut SwWorld, centre: *const f64, radius: f64, group: c_int, mask: c_int, out: *mut u64, capacity: c_int) -> c_int;
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    pub struct SwRayHit {
        pub user: u64,
        pub child: i32,
        pub ghost: i32,
        pub fraction: f64,
        pub point: [f64; 3],
        pub normal: [f64; 3],
    }

    #[repr(C)]
    pub struct SwGhost {
        _private: [u8; 0],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    pub struct SwGhostContact {
        pub user: u64,
        pub rigid: i32,
        pub pad: i32,
        pub at: [f64; 3],
        pub normal: [f64; 3],
    }
}

/// Bullet's sub-steps a second, the original's `physics_timestep`: 60, 120
/// or 180 (1, 2 or 3 sub-steps a tick).
pub const RATES: [u32; 3] = [60, 120, 180];
/// The tag of a compound child that is the ball inside a ray-cast wheel:
/// rays may pass through it, and it touches with a friction of 0.001.
pub const TAG_CORE: i32 = 1;
/// Bullet's collision groups (`btBroadphaseProxy`). A body added without
/// groups gets the game's defaults, which differ from stock Bullet's: its
/// `AllFilter` is 127, so dynamic 1 / 127, static 2 / 125
/// (`read_collisions.md` 1.1).
pub const DEFAULT_FILTER: i32 = 1;
pub const STATIC_FILTER: i32 = 2;
pub const ALL_FILTER: i32 = -1;

/// A place and a turn: position, then the rotation as x, y, z, w.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub position: [f64; 3],
    pub rotation: [f64; 4],
}

impl Pose {
    pub const IDENTITY: Pose = Pose { position: [0.0; 3], rotation: [0.0, 0.0, 0.0, 1.0] };

    pub fn at(position: [f64; 3]) -> Pose {
        Pose { position, rotation: [0.0, 0.0, 0.0, 1.0] }
    }

    fn raw(&self) -> [f64; 7] {
        let [x, y, z] = self.position;
        let [a, b, c, d] = self.rotation;
        [x, y, z, a, b, c, d]
    }
}

/// A constraint's frame on a body: its origin from the body's centre of
/// mass and its X, Y and Z axes, in the body's own directions. A hinge
/// turns about Z, a slider slides along X.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub origin: [f64; 3],
    pub axes: [[f64; 3]; 3],
}

impl Frame {
    pub fn at(origin: [f64; 3]) -> Frame {
        Frame { origin, axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] }
    }

    fn raw(&self) -> [f64; 12] {
        let mut out = [0.0; 12];
        out[..3].copy_from_slice(&self.origin);
        for (i, axis) in self.axes.iter().enumerate() {
            out[3 + 3 * i..6 + 3 * i].copy_from_slice(axis);
        }
        out
    }
}

/// A body's place and motion: its centre of mass, turn, velocity and
/// spin (radians a second about the world's axes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct State {
    pub position: [f64; 3],
    pub rotation: [f64; 4],
    pub velocity: [f64; 3],
    pub spin: [f64; 3],
}

/// Bullet's activation states.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Activation {
    Active,
    Sleeping,
    WantsSleep,
    AlwaysActive,
    Disabled,
}

/// A child of a compound, as [`World::child`] tells it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Child {
    pub pose: Pose,
    pub kind: ChildKind,
    pub tag: i32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChildKind {
    Box,
    Hull,
    Sphere,
    Cylinder,
    Other,
}

/// What a ray met first.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    /// Of the way from the start to the end, 0 to 1.
    pub fraction: f64,
    pub normal: [f64; 3],
    pub point: [f64; 3],
    /// The user value of what was hit.
    pub user: u64,
}

/// One hit of [`World::ray_all`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RayAllHit {
    pub user: u64,
    pub child: i32,
    /// Which of [`World::add_ghost`]'s spheres was hit.
    pub ghost: Option<Ghost>,
    pub fraction: f64,
    pub point: [f64; 3],
    pub normal: [f64; 3],
}

fn all_hit(h: &ffi::SwRayHit) -> RayAllHit {
    RayAllHit { user: h.user, child: h.child, ghost: u32::try_from(h.ghost).ok().map(Ghost), fraction: h.fraction, point: h.point, normal: h.normal }
}

/// One point of a contact manifold after a step. Bullet's normal points
/// from the second object to the first; the impulse (N s, of the last
/// sub-step) pushes the first along it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Contact {
    pub users: [u64; 2],
    /// The compound child (or triangle) of each side.
    pub children: [i32; 2],
    pub points: [[f64; 3]; 2],
    /// In each object's own frame (from its centre of mass).
    pub local: [[f64; 3]; 2],
    pub normal: [f64; 3],
    pub distance: f64,
    pub impulse: f64,
    /// The friction impulse on the first object, in the world.
    pub friction: [f64; 3],
}

/// The strongest point of a pair of objects in one sub-step of the last
/// step, when its applied impulse was above 500 N s: what the original's
/// contact callback (`sub_1404F70F0`, installed as Bullet's internal tick
/// callback) works out a vehicle's collision damage from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HardContact {
    pub users: [u64; 2],
    /// Which sub-step of the step, from 0.
    pub step: u32,
    pub impulse: f64,
    /// The point on the first object, moved 0.05 m along the normal into
    /// each side, in that side's own frame.
    pub local: [[f64; 3]; 2],
    /// Each side's inverse mass; 0 for what does not move.
    pub inverse_mass: [f64; 2],
}

/// A rigid body of a [`World`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Body(u32);

/// A constraint of a [`World`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Joint(u32);

/// A rope of a [`World`]: a soft body of nodes in a line, each two joined
/// by a link, its nodes held to bodies by anchors ([`World::add_rope`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Rope(u32);

/// A ghost of a [`World`]: a sphere that collides with nothing and tells
/// what it overlaps ([`World::add_ghost`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Ghost(u32);

/// Bullet's collision group of the ball inside a ray-cast wheel and of a
/// wheel's ghost (`sub_1402BC300`, `sub_1402B7DB0`: 0x220, mask -1).
pub const WHEEL_FILTER: i32 = 0x220;

/// One point of what a ghost overlaps: on the other thing, with the normal
/// out of it toward the ghost.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GhostContact {
    /// The other thing's user value.
    pub user: u64,
    /// Whether it is a rigid body (not another ghost).
    pub rigid: bool,
    pub at: [f64; 3],
    pub normal: [f64; 3],
}

/// The shape of a body being made: a `btCompoundShape` with its children.
pub struct Compound {
    raw: *mut ffi::SwShape,
}

// SAFETY: a compound being made is a shape of its own on the heap, in no
// world and shared with nothing (`SwShape`: the `btCompoundShape` and its
// children; Bullet keeps no state of its shapes elsewhere): it may be made
// on one thread and given to a world on another. It is never used from two
// threads at once (no `Sync`).
unsafe impl Send for Compound {}

impl Default for Compound {
    fn default() -> Self {
        Compound::new()
    }
}

impl Compound {
    pub fn new() -> Compound {
        Compound { raw: unsafe { ffi::swb_compound_new() } }
    }

    /// A `btBoxShape` of these half sizes (its margin inside them).
    pub fn add_box(&mut self, pose: Pose, half: [f64; 3], tag: i32) {
        unsafe { ffi::swb_compound_box(self.raw, pose.raw().as_ptr(), half.as_ptr(), tag) }
    }

    pub fn add_sphere(&mut self, pose: Pose, radius: f64, tag: i32) {
        unsafe { ffi::swb_compound_sphere(self.raw, pose.raw().as_ptr(), radius, tag) }
    }

    /// A `btCylinderShape` along the child's Y axis.
    pub fn add_cylinder(&mut self, pose: Pose, radius: f64, half_height: f64, tag: i32) {
        unsafe { ffi::swb_compound_cylinder(self.raw, pose.raw().as_ptr(), radius, half_height, tag) }
    }

    /// A `btConvexHullShape` of these points with the collision margin
    /// `margin` (negative: Bullet's own 0.04), its polyhedral features made
    /// as the original makes them (`initializePolyhedralFeatures(0)`).
    pub fn add_hull(&mut self, pose: Pose, points: &[[f64; 3]], margin: f64, tag: i32) {
        if points.is_empty() {
            return;
        }
        let flat: Vec<f64> = points.iter().flatten().copied().collect();
        unsafe { ffi::swb_compound_hull(self.raw, pose.raw().as_ptr(), flat.as_ptr(), points.len() as c_int, margin, tag) }
    }

    pub fn len(&self) -> usize {
        unsafe { ffi::swb_compound_count(self.raw) as usize }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    fn take(mut self) -> *mut ffi::SwShape {
        std::mem::replace(&mut self.raw, std::ptr::null_mut())
    }
}

impl Drop for Compound {
    fn drop(&mut self) {
        if !self.raw.is_null() {
            unsafe { ffi::swb_compound_free(self.raw) }
        }
    }
}

/// The shape of a static mesh made ahead, in no world: the triangles and
/// the BVH over them (`btBvhTriangleMeshShape`) that [`World::add_mesh`]
/// (`wide`: 32-bit indices) or [`World::add_mesh_at`] (16-bit) would make of
/// the same corners, made the same way; [`World::add_mesh_made`] puts it in.
pub struct MeshShape {
    raw: *mut ffi::SwMesh,
}

// SAFETY: as a `Compound` being made: a shape of its own on the heap (the
// `btTriangleMesh` and the `btBvhTriangleMeshShape` over it), in no world
// and shared with nothing; made on one thread, given to a world on another,
// never used from two at once (no `Sync`).
unsafe impl Send for MeshShape {}

impl MeshShape {
    /// Triangles, three corners each; `None` when there is not one.
    pub fn new(corners: &[[f64; 3]], wide: bool) -> Option<MeshShape> {
        let count = corners.len() / 3;
        if count == 0 {
            return None;
        }
        let flat: Vec<f64> = corners[..count * 3].iter().flatten().copied().collect();
        Some(MeshShape { raw: unsafe { ffi::swb_mesh_new(flat.as_ptr(), count as c_int, c_int::from(wide)) } })
    }

    fn take(mut self) -> *mut ffi::SwMesh {
        std::mem::replace(&mut self.raw, std::ptr::null_mut())
    }
}

impl Drop for MeshShape {
    fn drop(&mut self) {
        if !self.raw.is_null() {
            unsafe { ffi::swb_mesh_free(self.raw) }
        }
    }
}

impl std::fmt::Debug for MeshShape {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("MeshShape")
    }
}

/// What Bullet's own profile (btQuickprof) has of this thread since it was
/// last reset: its zones, indented by depth, with milliseconds and calls.
pub fn profile_text() -> String {
    let mut buffer = vec![0u8; 1 << 16];
    // SAFETY: writes at most the buffer's length.
    let length = unsafe { ffi::swb_profile_text(buffer.as_mut_ptr(), buffer.len()) };
    buffer.truncate(length.min(buffer.len()));
    String::from_utf8_lossy(&buffer).into_owned()
}

/// Bullet's own profile kept from now on, or not. Off by default: its zones
/// cost the step time (two clock reads and a walk of the profile's tree at
/// each pair of children of two compounds) and change nothing it computes.
pub fn profile_enable(on: bool) {
    // SAFETY: sets Bullet's two profile hooks.
    unsafe { ffi::swb_profile_enable(c_int::from(on)) }
}

/// Worlds made from now on collide bodies with meshes by the
/// configuration's own algorithms (on), or by mesh.cpp's copies of them that
/// compute the same with fewer repeats (off, the default); on also has every
/// compound's children's poses computed each time they are asked for, as
/// Bullet does, instead of kept while the body has not moved: for timing.
pub fn set_stock_mesh(on: bool) {
    // SAFETY: sets a flag read when a world is made.
    unsafe { ffi::swb_set_stock_mesh(c_int::from(on)) }
}

/// Starts Bullet's profile of this thread again from nothing.
pub fn profile_reset() {
    // SAFETY: no arguments; Bullet's own bookkeeping.
    unsafe { ffi::swb_profile_reset() }
}

/// A Bullet world. Not for use from two threads at once; it may move
/// between them.
pub struct World {
    raw: *mut ffi::SwWorld,
    bodies: Vec<*mut ffi::SwBody>,
    joints: Vec<(*mut ffi::SwJoint, Body, Body)>,
    /// The joints of each body that has any.
    jointed: HashMap<u32, Vec<u32>>,
    ghosts: Vec<*mut ffi::SwGhost>,
    ropes: Vec<*mut ffi::SwRope>,
    rate: u32,
}

// The world owns all it points to, and nothing in Bullet is tied to the
// thread that made it.
unsafe impl Send for World {}

impl Drop for World {
    fn drop(&mut self) {
        unsafe {
            for ghost in self.ghosts.drain(..) {
                if !ghost.is_null() {
                    ffi::swb_ghost_free(self.raw, ghost);
                }
            }
            for (joint, _, _) in self.joints.drain(..) {
                if !joint.is_null() {
                    ffi::swb_joint_free(self.raw, joint);
                }
            }
            for body in self.bodies.drain(..) {
                if !body.is_null() {
                    ffi::swb_body_free(self.raw, body);
                }
            }
            ffi::swb_world_free(self.raw);
        }
    }
}

impl std::fmt::Debug for World {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Bullet world at {} Hz with {} bodies", self.rate, self.bodies.iter().filter(|b| !b.is_null()).count())
    }
}

/// A tree's bit of a user value.
const TREE: u64 = 1 << 61;

/// The user value of a tree: its cell's number and its place in the cell
/// (below 2^20).
pub fn tree_user(cell: u32, tree: u32) -> u64 {
    TREE | u64::from(cell) << 20 | u64::from(tree)
}

/// The tree a user value is, `(cell, tree)`.
pub fn tree_of(user: u64) -> Option<(u32, u32)> {
    (user >> 61 == 1).then(|| (((user & !TREE) >> 20) as u32, (user & 0xF_FFFF) as u32))
}

fn filter(groups: Option<(i32, i32)>) -> (c_int, c_int) {
    groups.unwrap_or((0, 0))
}

impl World {
    /// An empty world stepping at `rate` sub-steps a second (one of
    /// [`RATES`]; anything else is taken as 180).
    pub fn new(rate: u32) -> World {
        let rate = if RATES.contains(&rate) { rate } else { 180 };
        World { raw: unsafe { ffi::swb_world_new(rate as c_int) }, bodies: Vec::new(), joints: Vec::new(), jointed: HashMap::new(), ghosts: Vec::new(), ropes: Vec::new(), rate }
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }

    pub fn set_rate(&mut self, rate: u32) {
        self.rate = if RATES.contains(&rate) { rate } else { 180 };
        unsafe { ffi::swb_world_set_rate(self.raw, self.rate as c_int) }
    }

    /// Whether the meshes added from now on get the game's own contact
    /// callback for its tile meshes (`sub_1400F3F20`,
    /// `read_collisions.md` 2.1): when the mesh is the second object and
    /// the contact normal points against the triangle's face (by its
    /// winding), it is reflected about the triangle's plane. Off (the
    /// default of a new world): plain two-sided triangles.
    /// How many threads collide a step's pairs (the narrow phase,
    /// `dispatchAllCollisionPairs`), the stepping one included; 1 (as made)
    /// goes through them one after the other, as Bullet. Any number gives
    /// the same results (parallel.cpp); with Bullet's own profile on, one
    /// is used.
    pub fn set_collision_threads(&mut self, threads: usize) {
        // SAFETY: sets a number the world's next steps read.
        unsafe { ffi::swb_world_set_collision_threads(self.raw, threads.clamp(1, 64) as c_int) }
    }

    pub fn set_oriented_ground(&mut self, on: bool) {
        unsafe { ffi::swb_world_set_oriented_ground(self.raw, c_int::from(on)) }
    }

    /// **Not the original's** (off in a new world, as the original): two
    /// moving bodies closing by more than `threshold` m within a sub-step
    /// are swept against each other along their relative motion, and when
    /// they would meet inside it both are moved only up to the meeting, so
    /// that the next sub-step finds them face to face instead of past or
    /// deep inside each other (`shim.cpp`, `SwDynamicsWorld::fast_meet`;
    /// `reference/notes/fast_crossing.md`). 0 turns it off.
    pub fn set_fast_contacts(&mut self, threshold: f64) {
        unsafe { ffi::swb_world_set_fast_contacts(self.raw, threshold) }
    }

    /// How many times [`World::set_fast_contacts`] held a body back.
    pub fn fast_count(&self) -> u64 {
        unsafe { ffi::swb_world_fast_count(self.raw) as u64 }
    }

    /// How many pairs of pieces of two compounds were collided in the last
    /// sub-step. Above 8000 bodies that lie in each other pass through each
    /// other until they are apart, above twice that any, always those of who
    /// has the most (`parallel.cpp`, `thin_crowd`).
    pub fn children_met(&self) -> u64 {
        unsafe { ffi::swb_world_children(self.raw) as u64 }
    }

    /// How many pairs of bodies were looked at for it.
    pub fn fast_pairs(&self) -> u64 {
        unsafe { ffi::swb_world_fast_pairs(self.raw) as u64 }
    }

    /// One tick: 1/60 s in sub-steps of 1/rate. Returns the sub-steps
    /// made.
    pub fn step(&mut self) -> usize {
        unsafe { ffi::swb_world_step(self.raw) as usize }
    }

    /// The eight ways a tree leans, a matrix each (rows; its columns are
    /// the tree's axes). For the cells added after it.
    pub fn set_tree_leans(&mut self, leans: &[[f64; 9]; 8]) {
        // SAFETY: 72 numbers, read before it returns.
        unsafe { ffi::swb_trees_leans(self.raw, leans.as_flattened().as_ptr()) }
    }

    /// The trees of a cell are solid from now on (`trees.h`): static
    /// capsules of radius 0.5 about their axis, `(middle, height of the
    /// cylinder)` each, in their order; no height for one that is not there.
    /// `at` is the cell's place in steps of 500 m. Their user values are
    /// [`tree_user`]'s.
    pub fn add_trees(&mut self, cell: u32, at: (i32, i32), trees: &[[f64; 4]]) {
        // SAFETY: four numbers a tree, read before it returns.
        unsafe { ffi::swb_trees_add(self.raw, cell, at.0, at.1, trees.as_flattened().as_ptr(), trees.len() as c_int) }
    }

    /// The trees of a cell are no longer solid.
    pub fn remove_trees(&mut self, cell: u32) {
        // SAFETY: an unknown cell is passed over.
        unsafe { ffi::swb_trees_free(self.raw, cell) }
    }

    /// One tree is gone.
    pub fn remove_tree(&mut self, cell: u32, tree: u32) {
        // SAFETY: an unknown tree is passed over.
        unsafe { ffi::swb_tree_remove(self.raw, tree_user(cell, tree)) }
    }

    /// Where a tree's capsule has its middle.
    pub fn tree_place(&self, cell: u32, tree: u32) -> Option<[f64; 3]> {
        let mut centre = [0.0; 3];
        // SAFETY: room for the three numbers.
        (unsafe { ffi::swb_tree_place(self.raw, tree_user(cell, tree), centre.as_mut_ptr()) } != 0).then_some(centre)
    }

    /// How many of the trees have a body now: those near something that
    /// moves.
    pub fn tree_bodies(&self) -> usize {
        // SAFETY: reads a number.
        unsafe { ffi::swb_trees_bodies(self.raw) as usize }
    }

    /// The trees the last step hit hard enough to fell (a contact point of
    /// more than 10000 N s), `(cell, tree)`. They are solid until
    /// [`World::remove_tree`].
    pub fn trees_felled(&self) -> Vec<(u32, u32)> {
        // SAFETY: with no room it only counts; then there is room.
        let n = unsafe { ffi::swb_trees_felled(self.raw, std::ptr::null_mut(), 0) };
        let mut out = vec![0u64; n as usize];
        if n > 0 {
            unsafe { ffi::swb_trees_felled(self.raw, out.as_mut_ptr(), n) };
        }
        out.into_iter().filter_map(tree_of).collect()
    }

    fn body(&self, body: Body) -> Option<*mut ffi::SwBody> {
        self.bodies.get(body.0 as usize).copied().filter(|b| !b.is_null())
    }

    fn joint(&self, joint: Joint) -> Option<*mut ffi::SwJoint> {
        self.joints.get(joint.0 as usize).map(|j| j.0).filter(|j| !j.is_null())
    }

    fn keep(&mut self, raw: *mut ffi::SwBody) -> Body {
        self.bodies.push(raw);
        Body(self.bodies.len() as u32 - 1)
    }

    fn keep_joint(&mut self, raw: *mut ffi::SwJoint, a: Body, b: Body) -> Option<Joint> {
        if raw.is_null() {
            return None;
        }
        let joint = self.joints.len() as u32;
        self.joints.push((raw, a, b));
        self.jointed.entry(a.0).or_default().push(joint);
        if a != b {
            self.jointed.entry(b.0).or_default().push(joint);
        }
        Some(Joint(joint))
    }

    /// A rigid body of a compound. Mass 0 makes it static. `inertia` is the
    /// diagonal of the inertia in the body's frame; `None` takes Bullet's
    /// (`btCompoundShape::calculateLocalInertia`, the box of its AABB).
    /// `groups` is (group, mask); `None` for Bullet's defaults.
    pub fn add_compound(&mut self, shape: Compound, mass: f64, inertia: Option<[f64; 3]>, pose: Pose, groups: Option<(i32, i32)>, friction: f64, user: u64) -> Body {
        let (group, mask) = filter(groups);
        let inertia_ptr = inertia.as_ref().map_or(std::ptr::null(), |i| i.as_ptr());
        let raw = unsafe { ffi::swb_body_compound(self.raw, shape.take(), mass.max(0.0), inertia_ptr, pose.raw().as_ptr(), group, mask, friction, user) };
        self.keep(raw)
    }

    /// A drill rod: a `btCylinderShapeZ` of these half extents, Bullet's
    /// inertia of it.
    pub fn add_cylinder_z(&mut self, half: [f64; 3], mass: f64, pose: Pose, groups: Option<(i32, i32)>, friction: f64, user: u64) -> Body {
        let (group, mask) = filter(groups);
        let raw = unsafe { ffi::swb_body_cylinder_z(self.raw, half.as_ptr(), mass.max(0.0), pose.raw().as_ptr(), group, mask, friction, user) };
        self.keep(raw)
    }

    /// A `btCapsuleShape` about Y of this radius and cylinder height,
    /// Bullet's inertia of it; never put to sleep with `no_sleep`.
    #[allow(clippy::too_many_arguments)]
    pub fn add_capsule(&mut self, radius: f64, height: f64, mass: f64, pose: Pose, groups: Option<(i32, i32)>, friction: f64, user: u64, no_sleep: bool) -> Body {
        let (group, mask) = filter(groups);
        let raw = unsafe { ffi::swb_body_capsule(self.raw, radius, height, mass.max(0.0), pose.raw().as_ptr(), group, mask, friction, user, c_int::from(no_sleep)) };
        self.keep(raw)
    }

    /// The same along Z.
    #[allow(clippy::too_many_arguments)]
    pub fn add_capsule_z(&mut self, radius: f64, height: f64, mass: f64, pose: Pose, groups: Option<(i32, i32)>, friction: f64, user: u64) -> Body {
        let (group, mask) = filter(groups);
        let raw = unsafe { ffi::swb_body_capsule_z(self.raw, radius, height, mass.max(0.0), pose.raw().as_ptr(), group, mask, friction, user) };
        self.keep(raw)
    }

    /// A `btSphereShape`, Bullet's inertia of it; never put to sleep with
    /// `no_sleep`. The mass is taken as it is, as the original's
    /// `event_create_sphere` (`sub_1400F5A50`) takes it: the body set-up
    /// `sub_1400EC950` computes an inertia only for a mass above 0, so a
    /// sphere of mass 0 is a static body and one of a negative mass (a
    /// ray-cast wheel's ball whose `wheel_size` makes its radius negative)
    /// has an inverse mass below 0 and no inverse inertia: it never turns.
    #[allow(clippy::too_many_arguments)]
    pub fn add_sphere(&mut self, radius: f64, mass: f64, pose: Pose, groups: Option<(i32, i32)>, friction: f64, user: u64, no_sleep: bool) -> Body {
        let (group, mask) = filter(groups);
        let mass = if mass.is_finite() { mass } else { 0.0 };
        let raw = unsafe { ffi::swb_body_sphere(self.raw, radius, mass, pose.raw().as_ptr(), group, mask, friction, user, c_int::from(no_sleep)) };
        self.keep(raw)
    }

    /// A `btBoxShape` of these half extents, Bullet's inertia of it.
    pub fn add_box(&mut self, half: [f64; 3], mass: f64, pose: Pose, groups: Option<(i32, i32)>, friction: f64, user: u64) -> Body {
        let (group, mask) = filter(groups);
        let raw = unsafe { ffi::swb_body_box(self.raw, half.as_ptr(), mass.max(0.0), pose.raw().as_ptr(), group, mask, friction, user) };
        self.keep(raw)
    }

    /// Continuous collision: the motion threshold and the swept sphere.
    pub fn set_ccd(&mut self, body: Body, threshold: f64, radius: f64) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_ccd(raw, threshold, radius) }
        }
    }

    /// A body's collision flags written as they are (Bullet's
    /// `CF_KINEMATIC_OBJECT` 2, `CF_NO_CONTACT_RESPONSE` 4, ...).
    pub fn set_collision_flags(&mut self, body: Body, flags: i32) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_collision_flags(raw, flags) }
        }
    }

    /// `event_set_mass` (`sub_1400F8860`): the shape's inertia for the
    /// mass and `setMassProps`.
    pub fn set_mass(&mut self, body: Body, mass: f64) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_mass(raw, mass) }
        }
    }

    /// The same angular factor on the three axes.
    pub fn set_angular_factor(&mut self, body: Body, factor: f64) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_angular_factor(raw, factor) }
        }
    }

    /// An angular factor for each axis.
    pub fn set_angular_factor_axes(&mut self, body: Body, factor: [f64; 3]) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_angular_factor_axes(raw, factor.as_ptr()) }
        }
    }

    pub fn set_friction(&mut self, body: Body, friction: f64) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_friction(raw, friction) }
        }
    }

    /// The body's world transform alone, as the game's `set_transform`
    /// does for a body with mass: its interpolation transform and its
    /// activation are left as they were.
    pub fn set_world_transform(&mut self, body: Body, pose: Pose) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_world_transform(raw, pose.raw().as_ptr()) }
        }
    }

    /// A body of [`World::add_cylinder_z`] given other half extents and
    /// another mass.
    pub fn set_cylinder(&mut self, body: Body, half: [f64; 3], mass: f64) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_cylinder(self.raw, raw, half.as_ptr(), mass) }
        }
    }

    /// A body taken out of the world and put back in another collision
    /// group, meeting another mask.
    pub fn set_groups(&mut self, body: Body, group: i32, mask: i32) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_groups(self.raw, raw, group, mask) }
        }
    }

    /// Static triangles, three corners each, in the world.
    pub fn add_mesh(&mut self, corners: &[[f64; 3]], groups: Option<(i32, i32)>, friction: f64, user: u64) -> Option<Body> {
        let count = corners.len() / 3;
        if count == 0 {
            return None;
        }
        let flat: Vec<f64> = corners[..count * 3].iter().flatten().copied().collect();
        let (group, mask) = filter(groups);
        let raw = unsafe { ffi::swb_body_mesh(self.raw, flat.as_ptr(), count as c_int, group, mask, friction, user) };
        Some(self.keep(raw))
    }

    /// Static triangles, three corners each, in a frame of their own
    /// (`origin` and the frame's x, y and z in the world): one sub-mesh of a
    /// tile's collision mesh as the original makes it (`sub_1401C2420`,
    /// `sub_1400EE7E0`), its BVH over these corners alone.
    pub fn add_mesh_at(&mut self, corners: &[[f64; 3]], origin: [f64; 3], axes: [[f64; 3]; 3], groups: Option<(i32, i32)>, friction: f64, user: u64) -> Option<Body> {
        let count = corners.len() / 3;
        if count == 0 {
            return None;
        }
        let flat: Vec<f64> = corners[..count * 3].iter().flatten().copied().collect();
        let frame: Vec<f64> = origin.iter().chain(axes.iter().flatten()).copied().collect();
        let (group, mask) = filter(groups);
        let raw = unsafe { ffi::swb_body_mesh_at(self.raw, flat.as_ptr(), count as c_int, frame.as_ptr(), group, mask, friction, user) };
        Some(self.keep(raw))
    }

    /// A static mesh made ahead ([`MeshShape`]) into the world: as
    /// [`World::add_mesh`] puts its triangles in (`frame` `None`) or as
    /// [`World::add_mesh_at`] does (`origin` and the frame's x, y and z).
    pub fn add_mesh_made(&mut self, mesh: MeshShape, frame: Option<([f64; 3], [[f64; 3]; 3])>, groups: Option<(i32, i32)>, friction: f64, user: u64) -> Body {
        let frame: Option<Vec<f64>> = frame.map(|(origin, axes)| origin.iter().chain(axes.iter().flatten()).copied().collect());
        let at = frame.as_ref().map_or(std::ptr::null(), |f| f.as_ptr());
        let (group, mask) = filter(groups);
        let raw = unsafe { ffi::swb_body_mesh_made(self.raw, mesh.take(), at, group, mask, friction, user) };
        self.keep(raw)
    }

    /// A static plane `normal . p = constant`.
    pub fn add_plane(&mut self, normal: [f64; 3], constant: f64, friction: f64, user: u64) -> Body {
        let raw = unsafe { ffi::swb_body_plane(self.raw, normal.as_ptr(), constant, friction, user) };
        self.keep(raw)
    }

    /// Takes a body out, with every constraint on it; returns those.
    pub fn remove_body(&mut self, body: Body) -> Vec<Joint> {
        let Some(raw) = self.body(body) else { return Vec::new() };
        let attached: Vec<Joint> = self.jointed.get(&body.0).map_or_else(Vec::new, |own| own.iter().map(|j| Joint(*j)).collect());
        for joint in &attached {
            self.remove_joint(*joint);
        }
        unsafe { ffi::swb_body_free(self.raw, raw) };
        self.bodies[body.0 as usize] = std::ptr::null_mut();
        attached
    }

    /// Before many bodies are removed: what each of them does goes through
    /// all the pairs there are, and has none of its own left to look for.
    pub fn forget_pairs(&mut self, bodies: &[Body]) {
        let raw: Vec<*mut ffi::SwBody> = bodies.iter().filter_map(|body| self.body(*body)).collect();
        unsafe { ffi::swb_world_forget_pairs(self.raw, raw.as_ptr(), raw.len() as c_int) }
    }

    pub fn contains(&self, body: Body) -> bool {
        self.body(body).is_some()
    }

    pub fn state(&self, body: Body) -> Option<State> {
        let raw = self.body(body)?;
        let mut out = [0.0; 13];
        unsafe { ffi::swb_body_state(raw, out.as_mut_ptr()) };
        Some(State {
            position: [out[0], out[1], out[2]],
            rotation: [out[3], out[4], out[5], out[6]],
            velocity: [out[7], out[8], out[9]],
            spin: [out[10], out[11], out[12]],
        })
    }

    pub fn activation(&self, body: Body) -> Option<Activation> {
        let raw = self.body(body)?;
        Some(match unsafe { ffi::swb_body_activation(raw) } {
            2 => Activation::Sleeping,
            3 => Activation::WantsSleep,
            4 => Activation::AlwaysActive,
            5 => Activation::Disabled,
            _ => Activation::Active,
        })
    }

    pub fn is_sleeping(&self, body: Body) -> bool {
        self.activation(body) == Some(Activation::Sleeping)
    }

    /// Wakes a body (`activate(true)`): its island wakes with it in the
    /// next step.
    pub fn activate(&mut self, body: Body) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_activate(raw) }
        }
    }

    /// Whose the body is: what there is an end to in a step (crowds,
    /// [`World::children_met`]; fast contacts) is shared out by owner, one
    /// who has no more than others last. 0: nobody's, by itself.
    pub fn set_owner(&mut self, body: Body, owner: u32) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_owner(raw, (owner & 0x7FFF_FFFF) as c_int) }
        }
    }

    /// The same as it was set, 0 for nobody's.
    pub fn owner(&self, body: Body) -> u32 {
        self.body(body).map_or(0, |raw| unsafe { ffi::swb_body_owned_by(raw) }.max(0) as u32)
    }

    pub fn set_gravity(&mut self, body: Body, gravity: [f64; 3]) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_gravity(raw, gravity.as_ptr()) }
        }
    }

    /// Bullet's damping: per sub-step of `h` seconds the speed times
    /// `(1 - linear)^h`, the spin times `(1 - angular)^h`; both clamped to
    /// 0..1 by Bullet.
    pub fn set_damping(&mut self, body: Body, linear: f64, angular: f64) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_damping(raw, linear, angular) }
        }
    }

    /// `setSleepingThresholds(linear, angular)` (`sub_1400F8090`).
    pub fn set_sleeping_thresholds(&mut self, body: Body, linear: f64, angular: f64) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_sleeping_thresholds(raw, linear, angular) }
        }
    }

    /// `setDeactivationTime` (`sub_1401089D0`): as if it had been at rest
    /// for so long.
    pub fn set_idle(&mut self, body: Body, seconds: f64) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_idle(raw, seconds) }
        }
    }

    pub fn set_velocity(&mut self, body: Body, velocity: [f64; 3], spin: [f64; 3]) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_velocity(raw, velocity.as_ptr(), spin.as_ptr()) }
        }
    }

    pub fn set_pose(&mut self, body: Body, pose: Pose) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_set_pose(raw, pose.raw().as_ptr()) }
        }
    }

    /// Puts a static body (ground) elsewhere, its box in the broadphase
    /// made again: what the original does to a tile's collision mesh that
    /// moves with a door.
    pub fn place_static(&mut self, body: Body, pose: Pose) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_place_static(self.raw, raw, pose.raw().as_ptr()) }
        }
    }

    /// A force through the centre of mass and a torque, both in the world,
    /// for the next step (all its sub-steps).
    pub fn apply_force(&mut self, body: Body, force: [f64; 3], torque: [f64; 3]) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_force(raw, force.as_ptr(), torque.as_ptr()) }
        }
    }

    /// A force at a point given from the centre of mass in the world's
    /// directions, for the next step.
    pub fn apply_force_at(&mut self, body: Body, force: [f64; 3], at: [f64; 3]) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_force_at(raw, force.as_ptr(), at.as_ptr()) }
        }
    }

    pub fn apply_impulse(&mut self, body: Body, impulse: [f64; 3], at: [f64; 3]) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_impulse(raw, impulse.as_ptr(), at.as_ptr()) }
        }
    }

    /// The mass and the diagonal of the inertia.
    pub fn mass(&self, body: Body) -> Option<(f64, [f64; 3])> {
        let raw = self.body(body)?;
        let mut out = [0.0; 4];
        unsafe { ffi::swb_body_mass(raw, out.as_mut_ptr()) };
        Some((out[0], [out[1], out[2], out[3]]))
    }

    /// Whether two bodies are kept from colliding with each other.
    pub fn ignore(&mut self, a: Body, b: Body, ignore: bool) {
        if let (Some(ra), Some(rb)) = (self.body(a), self.body(b)) {
            unsafe { ffi::swb_body_ignore(self.raw, ra, rb, c_int::from(ignore)) }
        }
    }

    /// The box in the world of a body's shape, the children tagged `skip`
    /// left out (0 leaves none out).
    pub fn aabb(&self, body: Body, skip: i32) -> Option<([f64; 3], [f64; 3])> {
        let raw = self.body(body)?;
        let mut out = [0.0; 6];
        let skip = if skip == 0 { i32::MIN } else { skip };
        (unsafe { ffi::swb_body_aabb(raw, skip, out.as_mut_ptr()) } != 0).then(|| ([out[0], out[1], out[2]], [out[3], out[4], out[5]]))
    }

    /// Whether the box of [`World::aabb`] goes below `below` and above
    /// `above`, had without going through a large compound's children.
    pub fn reaches(&self, body: Body, skip: i32, below: f64, above: f64) -> Option<(bool, bool)> {
        let raw = self.body(body)?;
        let skip = if skip == 0 { i32::MIN } else { skip };
        let sides = unsafe { ffi::swb_body_reaches(raw, skip, below, above) };
        (sides >= 0).then_some((sides & 1 != 0, sides & 2 != 0))
    }

    /// The box about the box of a body's shape, turned with it: never
    /// smaller than [`World::aabb`], and had at once for any compound.
    pub fn wide_aabb(&self, body: Body) -> Option<([f64; 3], [f64; 3])> {
        let raw = self.body(body)?;
        let mut out = [0.0; 6];
        // SAFETY: room for the six numbers.
        unsafe { ffi::swb_body_wide_aabb(raw, out.as_mut_ptr()) };
        Some(([out[0], out[1], out[2]], [out[3], out[4], out[5]]))
    }

    pub fn child(&self, body: Body, index: usize) -> Option<Child> {
        let raw = self.body(body)?;
        let (mut pose, mut kind, mut tag) = ([0.0; 7], 0, 0);
        if unsafe { ffi::swb_body_child(raw, index as c_int, pose.as_mut_ptr(), &mut kind, &mut tag) } == 0 {
            return None;
        }
        let kind = match kind {
            0 => ChildKind::Box,
            1 => ChildKind::Hull,
            2 => ChildKind::Sphere,
            3 => ChildKind::Cylinder,
            _ => ChildKind::Other,
        };
        Some(Child { pose: Pose { position: [pose[0], pose[1], pose[2]], rotation: [pose[3], pose[4], pose[5], pose[6]] }, kind, tag })
    }

    /// A `btHingeConstraint` (turning about the frames' Z), no limit, motor
    /// off; `nocollide` keeps the two bodies from colliding.
    pub fn add_hinge(&mut self, a: Body, b: Body, frames: [Frame; 2], nocollide: bool) -> Option<Joint> {
        let (ra, rb) = (self.body(a)?, self.body(b)?);
        let raw = unsafe { ffi::swb_hinge(self.raw, ra, rb, frames[0].raw().as_ptr(), frames[1].raw().as_ptr(), c_int::from(nocollide)) };
        self.keep_joint(raw, a, b)
    }

    /// `setLimit(low, high, softness, bias, relaxation)`; the original's
    /// are 0.9, 0.3, 1.0.
    pub fn hinge_limit(&mut self, joint: Joint, low: f64, high: f64, softness: f64, bias: f64, relaxation: f64) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_hinge_limit(raw, low, high, softness, bias, relaxation) }
        }
    }

    /// `enableAngularMotor`: the target in radians a second of the angle
    /// Bullet reads back, the bound an impulse per sub-step (N m s).
    /// For prints: a hinge's motor (on, target, bound), its axis in the
    /// world and the relative spin about it.
    pub fn hinge_motor_state(&self, joint: Joint) -> Option<[f64; 7]> {
        let raw = self.joint(joint)?;
        let mut out = [0.0; 7];
        unsafe { ffi::swb_hinge_motor_state(raw, out.as_mut_ptr()) };
        Some(out)
    }

    pub fn hinge_motor(&mut self, joint: Joint, on: bool, target: f64, max_impulse: f64) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_hinge_motor(raw, c_int::from(on), target, max_impulse) }
        }
    }

    /// A constraint's feedback (`enableFeedback`, `sub_1400F9490`).
    pub fn set_feedback(&mut self, joint: Joint, on: bool) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_joint_feedback(raw, c_int::from(on)) }
        }
    }

    /// What a constraint's last solver row applied in the last sub-step
    /// (`getAppliedImpulse`, N s).
    pub fn applied_impulse(&self, joint: Joint) -> Option<f64> {
        let raw = self.joint(joint)?;
        Some(unsafe { ffi::swb_joint_applied_impulse(raw) })
    }

    pub fn hinge_angle(&self, joint: Joint) -> Option<f64> {
        let raw = self.joint(joint)?;
        Some(unsafe { ffi::swb_hinge_angle(raw) })
    }

    pub fn hinge_frames(&mut self, joint: Joint, frames: [Frame; 2]) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_hinge_frames(raw, frames[0].raw().as_ptr(), frames[1].raw().as_ptr()) }
        }
    }

    /// A `btSliderConstraint` (sliding along the frames' X) with Bullet's
    /// defaults: free along, locked about its axis.
    pub fn add_slider(&mut self, a: Body, b: Body, frames: [Frame; 2], nocollide: bool) -> Option<Joint> {
        let (ra, rb) = (self.body(a)?, self.body(b)?);
        let raw = unsafe { ffi::swb_slider(self.raw, ra, rb, frames[0].raw().as_ptr(), frames[1].raw().as_ptr(), c_int::from(nocollide)) };
        self.keep_joint(raw, a, b)
    }

    pub fn slider_limits(&mut self, joint: Joint, linear: [f64; 2], angular: [f64; 2]) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_slider_limits(raw, linear[0], linear[1], angular[0], angular[1]) }
        }
    }

    /// The linear motor: target in metres a second, its force in N.
    pub fn slider_motor(&mut self, joint: Joint, on: bool, target: f64, max_force: f64) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_slider_motor(raw, c_int::from(on), target, max_force) }
        }
    }

    /// The angular motor, on: target in radians a second, its force.
    pub fn slider_angular_motor(&mut self, joint: Joint, target: f64, max_force: f64) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_slider_angular_motor(raw, target, max_force) }
        }
    }

    /// `m_linPos` as the last sub-step left it; 0 before the first one, as
    /// the original's read-back (`J+288`) is made.
    pub fn slider_position(&self, joint: Joint) -> Option<f64> {
        let raw = self.joint(joint)?;
        Some(unsafe { ffi::swb_slider_position(raw) })
    }

    pub fn slider_frames(&mut self, joint: Joint, frames: [Frame; 2]) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_slider_frames(raw, frames[0].raw().as_ptr(), frames[1].raw().as_ptr()) }
        }
    }

    /// A `btFixedConstraint`, the two bodies not colliding.
    pub fn add_fixed(&mut self, a: Body, b: Body, frames: [Frame; 2]) -> Option<Joint> {
        let (ra, rb) = (self.body(a)?, self.body(b)?);
        let raw = unsafe { ffi::swb_fixed(self.raw, ra, rb, frames[0].raw().as_ptr(), frames[1].raw().as_ptr()) };
        self.keep_joint(raw, a, b)
    }

    /// A `btPoint2PointConstraint` between two pivots (from each centre of
    /// mass, in the body's directions).
    pub fn add_point(&mut self, a: Body, b: Body, pivots: [[f64; 3]; 2], nocollide: bool) -> Option<Joint> {
        let (ra, rb) = (self.body(a)?, self.body(b)?);
        let raw = unsafe { ffi::swb_point(self.raw, ra, rb, pivots[0].as_ptr(), pivots[1].as_ptr(), c_int::from(nocollide)) };
        self.keep_joint(raw, a, b)
    }

    /// A fixed constraint's two frames, given anew.
    pub fn fixed_frames(&mut self, joint: Joint, frames: [Frame; 2]) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_fixed_frames(raw, frames[0].raw().as_ptr(), frames[1].raw().as_ptr()) }
        }
    }

    /// Where a ball socket sits on its first body, given anew.
    pub fn point_pivot(&mut self, joint: Joint, pivot: [f64; 3]) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_point_pivot(raw, pivot.as_ptr()) }
        }
    }

    /// A `btConeTwistConstraint` (Bullet 2.87's own: the cone about the
    /// frames' X axis, the twist about it), the two bodies not colliding,
    /// no limits until [`World::cone_twist_limit`].
    pub fn add_cone_twist(&mut self, a: Body, b: Body, frames: [Frame; 2]) -> Option<Joint> {
        let (ra, rb) = (self.body(a)?, self.body(b)?);
        let raw = unsafe { ffi::swb_cone_twist(self.raw, ra, rb, frames[0].raw().as_ptr(), frames[1].raw().as_ptr()) };
        self.keep_joint(raw, a, b)
    }

    /// `setLimit(swingSpan1, swingSpan2, twistSpan, softness, bias,
    /// relaxation)` of a cone twist.
    #[allow(clippy::too_many_arguments)]
    pub fn cone_twist_limit(&mut self, joint: Joint, swing1: f64, swing2: f64, twist: f64, softness: f64, bias: f64, relaxation: f64) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_cone_twist_limit(raw, swing1, swing2, twist, softness, bias, relaxation) }
        }
    }

    /// `setDamping` of a cone twist.
    pub fn cone_twist_damping(&mut self, joint: Joint, damping: f64) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_cone_twist_damping(raw, damping) }
        }
    }

    /// Whether the two bodies of a constraint collide with each other
    /// (`addConstraint(c, disableCollisionsBetweenLinkedBodies)` again).
    pub fn relink(&mut self, joint: Joint, nocollide: bool) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_joint_relink(self.raw, raw, c_int::from(nocollide)) }
        }
    }

    pub fn joint_bodies(&self, joint: Joint) -> Option<[Body; 2]> {
        self.joints.get(joint.0 as usize).filter(|j| !j.0.is_null()).map(|j| [j.1, j.2])
    }

    pub fn remove_joint(&mut self, joint: Joint) {
        if let Some(raw) = self.joint(joint) {
            unsafe { ffi::swb_joint_free(self.raw, raw) };
            let (slot, a, b) = &mut self.joints[joint.0 as usize];
            *slot = std::ptr::null_mut();
            for body in [a.0, b.0] {
                if let Some(own) = self.jointed.get_mut(&body) {
                    own.retain(|j| *j != joint.0);
                    if own.is_empty() {
                        self.jointed.remove(&body);
                    }
                }
            }
        }
    }

    /// The first thing a ray from `from` to `to` meets, the bodies `skip`
    /// passed through and so every compound child tagged `tag` (0: none).
    pub fn ray(&self, from: [f64; 3], to: [f64; 3], skip: &[Body], tag: i32) -> Option<Hit> {
        let skipped: Vec<*const ffi::SwBody> = skip.iter().filter_map(|b| self.body(*b)).map(|b| b as *const ffi::SwBody).collect();
        let (mut out, mut user) = ([0.0; 7], 0u64);
        let hit = unsafe { ffi::swb_ray(self.raw, from.as_ptr(), to.as_ptr(), skipped.as_ptr(), skipped.len() as c_int, tag, out.as_mut_ptr(), &mut user) };
        (hit != 0).then(|| Hit { fraction: out[0], normal: [out[1], out[2], out[3]], point: [out[4], out[5], out[6]], user })
    }

    /// Every hit of a segment the group and mask let through
    /// (`btCollisionWorld::AllHitsRayResultCallback`, as `sub_1400F4BF0`
    /// casts its projectiles' rays), in Bullet's order: the user value,
    /// the compound child (-1 for none), which ghost sphere it is, the
    /// fraction, point and normal.
    pub fn ray_all(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<RayAllHit> {
        let mut buffer = vec![ffi::SwRayHit::default(); 16];
        loop {
            let n = unsafe { ffi::swb_ray_all(self.raw, from.as_ptr(), to.as_ptr(), group, mask, buffer.as_mut_ptr(), buffer.len() as c_int) } as usize;
            if n <= buffer.len() {
                buffer.truncate(n);
                break;
            }
            buffer = vec![ffi::SwRayHit::default(); n];
        }
        buffer.iter().map(all_hit).collect()
    }

    /// [`World::ray_all`] by the game's own callback (v1.15.33
    /// 0x140105980): without what has no contact response, the ghosts and
    /// what is of group 0x1000.
    pub fn ray_solid(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<RayAllHit> {
        let mut buffer = [ffi::SwRayHit::default(); 16];
        let mut more = Vec::new();
        let n = unsafe { ffi::swb_ray_solid(self.raw, from.as_ptr(), to.as_ptr(), group, mask, buffer.as_mut_ptr(), buffer.len() as c_int) } as usize;
        let hits = if n <= buffer.len() {
            &buffer[..n]
        } else {
            more.resize(n, ffi::SwRayHit::default());
            unsafe { ffi::swb_ray_solid(self.raw, from.as_ptr(), to.as_ptr(), group, mask, more.as_mut_ptr(), n as c_int) };
            &more[..]
        };
        hits.iter().map(all_hit).collect()
    }

    /// The user values of the objects a sphere's box meets in the
    /// broadphase (`sub_1400F5410`: a `btGhostObject` added with the group
    /// and mask, its overlapping objects read and the ghost taken out).
    pub fn sphere_overlaps(&mut self, centre: [f64; 3], radius: f64, group: i32, mask: i32) -> Vec<u64> {
        let mut buffer = vec![0u64; 64];
        loop {
            let n = unsafe { ffi::swb_sphere_overlaps(self.raw, centre.as_ptr(), radius, group, mask, buffer.as_mut_ptr(), buffer.len() as c_int) } as usize;
            if n <= buffer.len() {
                buffer.truncate(n);
                return buffer;
            }
            buffer = vec![0u64; n];
        }
    }

    /// The hard contacts of the last step's sub-steps ([`HardContact`]).
    pub fn hard_contacts(&self) -> Vec<HardContact> {
        let n = unsafe { ffi::swb_hard_contacts(self.raw, std::ptr::null_mut(), 0) } as usize;
        if n == 0 {
            return Vec::new();
        }
        let mut buffer = vec![ffi::SwHard::default(); n];
        let n = unsafe { ffi::swb_hard_contacts(self.raw, buffer.as_mut_ptr(), buffer.len() as c_int) } as usize;
        buffer.truncate(n);
        buffer
            .iter()
            .map(|h| HardContact {
                users: [h.user0, h.user1],
                step: h.step as u32,
                impulse: h.impulse,
                local: [h.local0, h.local1],
                inverse_mass: [h.inv_mass0, h.inv_mass1],
            })
            .collect()
    }

    /// Every contact point the last step left.
    /// Whether every world keeps [`World::contact_sums`] (off unless asked:
    /// it walks every contact after every sub-step).
    pub fn set_sum_contacts(on: bool) {
        unsafe { ffi::swb_set_sum_contacts(c_int::from(on)) }
    }

    /// What every object's contacts gave it over the last step's
    /// sub-steps: its user, the summed impulse (N s) and its moment about
    /// the world's origin. For prints.
    pub fn contact_sums(&self) -> Vec<(u64, [f64; 3], [f64; 3])> {
        let mut cap = 64usize;
        loop {
            let (mut users, mut sums) = (vec![0u64; cap], vec![0.0f64; 6 * cap]);
            let n = unsafe { ffi::swb_contact_sums(self.raw, users.as_mut_ptr(), sums.as_mut_ptr(), cap as c_int) } as usize;
            if n <= cap {
                return (0..n).map(|i| (users[i], [sums[6 * i], sums[6 * i + 1], sums[6 * i + 2]], [sums[6 * i + 3], sums[6 * i + 4], sums[6 * i + 5]])).collect();
            }
            cap = n;
        }
    }

    pub fn contacts(&self) -> Vec<Contact> {
        let mut buffer = vec![ffi::SwContact::default(); 256];
        loop {
            let n = unsafe { ffi::swb_contacts(self.raw, buffer.as_mut_ptr(), buffer.len() as c_int) } as usize;
            if n <= buffer.len() {
                buffer.truncate(n);
                break;
            }
            buffer = vec![ffi::SwContact::default(); n];
        }
        buffer
            .iter()
            .map(|c| Contact {
                users: [c.user0, c.user1],
                children: [c.child0, c.child1],
                points: [c.a, c.b],
                local: [c.local_a, c.local_b],
                normal: c.normal,
                distance: c.distance,
                impulse: c.impulse,
                friction: c.friction,
            })
            .collect()
    }
}

/// Wheels (`reference/notes/read_wheels.md`).
impl World {
    /// The ray of a ray-cast wheel as the original casts it
    /// (`sub_1400F4BF0` from `sub_1402BD050`): group 127 against mask 255,
    /// triangles met from their front only, and of what it meets the
    /// nearest that is a rigid body and no wheel's ball (group
    /// [`WHEEL_FILTER`]) - the bodies of the wheel's own vehicle are met
    /// like any other.
    pub fn wheel_ray(&self, from: [f64; 3], to: [f64; 3]) -> Option<Hit> {
        let (mut out, mut user) = ([0.0; 7], 0u64);
        let hit = unsafe { ffi::swb_wheel_ray(self.raw, from.as_ptr(), to.as_ptr(), WHEEL_FILTER, std::ptr::null(), out.as_mut_ptr(), &mut user) };
        (hit != 0).then(|| Hit { fraction: out[0], normal: [out[1], out[2], out[3]], point: [out[4], out[5], out[6]], user })
    }

    /// Puts a body's centre of mass elsewhere and changes nothing else of
    /// it: not its turn, its velocities or its sleep (the original's
    /// `event_set_transform`).
    pub fn move_body(&mut self, body: Body, position: [f64; 3]) {
        if let Some(raw) = self.body(body) {
            unsafe { ffi::swb_body_move(raw, position.as_ptr()) }
        }
    }

    /// A `btPairCachingGhostObject` with a sphere, in `groups` (group,
    /// mask), that never collides with the bodies `ignore`.
    pub fn add_ghost(&mut self, radius: f64, pose: Pose, groups: (i32, i32), ignore: &[Body]) -> Ghost {
        let raw = unsafe { ffi::swb_ghost_sphere(self.raw, radius, pose.raw().as_ptr(), groups.0, groups.1, self.ghosts.len() as c_int) };
        for body in ignore {
            if let Some(b) = self.body(*body) {
                unsafe { ffi::swb_ghost_ignore(self.raw, raw, b, 1) }
            }
        }
        self.ghosts.push(raw);
        Ghost(self.ghosts.len() as u32 - 1)
    }

    /// A `btPairCachingGhostObject` with a capsule about Y, in `groups`
    /// (group, mask), with a user value: what overlaps tell of it.
    pub fn add_capsule_ghost(&mut self, radius: f64, height: f64, pose: Pose, groups: (i32, i32), user: u64) -> Ghost {
        let raw = unsafe { ffi::swb_ghost_capsule(self.raw, radius, height, pose.raw().as_ptr(), groups.0, groups.1, user) };
        self.ghosts.push(raw);
        Ghost(self.ghosts.len() as u32 - 1)
    }

    /// A ghost does not see a body, or does again.
    pub fn ghost_ignores(&mut self, ghost: Ghost, body: Body, on: bool) {
        if let (Some(raw), Some(b)) = (self.ghost(ghost), self.body(body)) {
            unsafe { ffi::swb_ghost_ignore(self.raw, raw, b, c_int::from(on)) }
        }
    }

    fn ghost(&self, ghost: Ghost) -> Option<*mut ffi::SwGhost> {
        self.ghosts.get(ghost.0 as usize).copied().filter(|g| !g.is_null())
    }

    pub fn remove_ghost(&mut self, ghost: Ghost) {
        if let Some(raw) = self.ghost(ghost) {
            unsafe { ffi::swb_ghost_free(self.raw, raw) };
            self.ghosts[ghost.0 as usize] = std::ptr::null_mut();
        }
    }

    /// Where a ghost is from the next step on.
    pub fn set_ghost_pose(&mut self, ghost: Ghost, pose: Pose) {
        if let Some(raw) = self.ghost(ghost) {
            unsafe { ffi::swb_ghost_set_pose(raw, pose.raw().as_ptr()) }
        }
    }

    /// What a ghost overlapped in the last step: every point of the
    /// manifolds of its pairs, in their order.
    pub fn ghost_contacts(&self, ghost: Ghost) -> Vec<GhostContact> {
        let Some(raw) = self.ghost(ghost) else { return Vec::new() };
        let mut buffer = vec![ffi::SwGhostContact::default(); 32];
        loop {
            let n = unsafe { ffi::swb_ghost_contacts(self.raw, raw, buffer.as_mut_ptr(), buffer.len() as c_int) } as usize;
            if n <= buffer.len() {
                buffer.truncate(n);
                break;
            }
            buffer = vec![ffi::SwGhostContact::default(); n];
        }
        buffer.iter().map(|c| GhostContact { user: c.user, rigid: c.rigid != 0, at: c.at, normal: c.normal }).collect()
    }

    fn rope(&self, rope: Rope) -> Option<*mut ffi::SwRope> {
        self.ropes.get(rope.0 as usize).copied().filter(|r| !r.is_null())
    }

    /// A rope of `res + 2` nodes in a line from `from` to `to`, of `mass`
    /// in all, as the original makes one (`btSoftBodyHelpers::CreateRope`
    /// and `setTotalMass`, then its settings: `piterations = iterations`,
    /// `kDP = damping`), with the anchors `(node, body, point in the
    /// body's frame)` and every link `length / links` long. Bodies
    /// anchored to it are kept awake; it meets nothing (the original's
    /// collision configuration has no soft-body algorithms).
    #[allow(clippy::too_many_arguments)]
    pub fn add_rope(&mut self, from: [f64; 3], to: [f64; 3], res: u32, mass: f64, damping: f64, iterations: u32, anchors: &[(u32, Body, [f64; 3])], length: f64) -> Rope {
        let raw = unsafe { ffi::swb_rope_new(self.raw, from.as_ptr(), to.as_ptr(), res as c_int, mass, damping, iterations as c_int) };
        for (node, body, local) in anchors {
            if let Some(b) = self.body(*body) {
                unsafe { ffi::swb_rope_anchor(raw, *node as c_int, b, local.as_ptr()) };
            }
        }
        unsafe { ffi::swb_rope_rest_length(raw, length) };
        self.ropes.push(raw);
        Rope(self.ropes.len() as u32 - 1)
    }

    /// Every link of the rope `length / links` long (the game's own
    /// setter, `sub_1407DDF30`).
    pub fn set_rope_length(&mut self, rope: Rope, length: f64) {
        if let Some(raw) = self.rope(rope) {
            unsafe { ffi::swb_rope_rest_length(raw, length) }
        }
    }

    /// The rope's `kDP` from now on (the game's
    /// `event_set_softbody_damping`, `sub_1400F7E90`).
    pub fn set_rope_damping(&mut self, rope: Rope, damping: f64) {
        if let Some(raw) = self.rope(rope) {
            unsafe { ffi::swb_rope_damping(raw, damping) }
        }
    }

    /// A force on a node for the next step (`btSoftBody::addForce`; none
    /// on a node without mass).
    pub fn rope_force(&mut self, rope: Rope, node: u32, force: [f64; 3]) {
        if let Some(raw) = self.rope(rope) {
            unsafe { ffi::swb_rope_force(raw, node as c_int, force.as_ptr()) }
        }
    }

    /// How fast a node goes from now on.
    pub fn set_rope_velocity(&mut self, rope: Rope, node: u32, velocity: [f64; 3]) {
        if let Some(raw) = self.rope(rope) {
            unsafe { ffi::swb_rope_velocity(raw, node as c_int, velocity.as_ptr()) }
        }
    }

    /// The impulse of the last anchor pass at the rope's anchor `i` (the
    /// order they were given in): the game's `anchor+208`.
    pub fn rope_anchor_impulse(&self, rope: Rope, i: u32) -> Option<[f64; 3]> {
        let raw = self.rope(rope)?;
        let mut out = [0.0; 3];
        (unsafe { ffi::swb_rope_anchor_impulse(raw, i as c_int, out.as_mut_ptr()) } != 0).then_some(out)
    }

    /// Where the rope's nodes are and how fast each goes, first to last.
    pub fn rope_motion(&self, rope: Rope) -> Vec<[f64; 6]> {
        let Some(raw) = self.rope(rope) else { return Vec::new() };
        let n = unsafe { ffi::swb_rope_motion(raw, std::ptr::null_mut(), 0) } as usize;
        let mut out = vec![[0.0f64; 6]; n];
        unsafe { ffi::swb_rope_motion(raw, out.as_mut_ptr().cast(), n as c_int) };
        out
    }

    /// Puts a node of the rope at a place, going as told.
    pub fn place_rope_node(&mut self, rope: Rope, node: u32, motion: [f64; 6]) {
        if let Some(raw) = self.rope(rope) {
            unsafe { ffi::swb_rope_place(raw, node as c_int, motion.as_ptr()) }
        }
    }

    /// Where the rope's nodes are, from its first to its last.
    /// Every rope's gravity (Bullet's soft bodies share one), downward
    /// negative.
    pub fn set_ropes_gravity(&mut self, gy: f64) {
        unsafe { ffi::swb_ropes_set_gravity(self.raw, gy) }
    }

    /// Where a rope's first node is and how fast it goes.
    pub fn rope_head(&self, rope: Rope) -> Option<([f64; 3], [f64; 3])> {
        let raw = self.rope(rope)?;
        let mut out = [0.0; 6];
        (unsafe { ffi::swb_rope_head(raw, out.as_mut_ptr()) } != 0).then(|| ([out[0], out[1], out[2]], [out[3], out[4], out[5]]))
    }

    pub fn rope_nodes(&self, rope: Rope) -> Vec<[f64; 3]> {
        let Some(raw) = self.rope(rope) else { return Vec::new() };
        let mut out = vec![0.0; 3 * 64];
        let mut n = unsafe { ffi::swb_rope_nodes(raw, out.as_mut_ptr(), 64) } as usize;
        if n > 64 {
            out = vec![0.0; 3 * n];
            n = unsafe { ffi::swb_rope_nodes(raw, out.as_mut_ptr(), n as c_int) } as usize;
        }
        out.chunks_exact(3).take(n).map(|c| [c[0], c[1], c[2]]).collect()
    }

    pub fn remove_rope(&mut self, rope: Rope) {
        if let Some(raw) = self.rope(rope) {
            unsafe { ffi::swb_rope_free(self.raw, raw) };
            self.ropes[rope.0 as usize] = std::ptr::null_mut();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A floor of two triangles, 40 m square, at y = 0.
    const FLOOR: [[f64; 3]; 6] =
        [[-20.0, 0.0, -20.0], [-20.0, 0.0, 20.0], [20.0, 0.0, 20.0], [-20.0, 0.0, -20.0], [20.0, 0.0, 20.0], [20.0, 0.0, -20.0]];
    const GROUND: u64 = 1;

    fn one_box(half: [f64; 3]) -> Compound {
        let mut shape = Compound::new();
        shape.add_box(Pose::IDENTITY, half, 0);
        shape
    }

    fn box_inertia(mass: f64, size: [f64; 3]) -> [f64; 3] {
        let [x, y, z] = size;
        [mass / 12.0 * (y * y + z * z), mass / 12.0 * (x * x + z * z), mass / 12.0 * (x * x + y * y)]
    }

    /// Not the original's fast contacts leave alone bodies that constraints
    /// join: a box with a box and a plate each held to it by a fixed
    /// constraint, the box and the plate 5 cm apart, all turning about the
    /// middle box at 30 rad/s, so that the two outer ones close by 0.7 m a
    /// sub-step along their relative motion. Joined, nothing is held back;
    /// the same three free, the box and the plate are.
    #[test]
    fn fast_contacts_leave_bodies_constraints_join_alone() {
        let held = |joined: bool| {
            let mut world = World::new(60);
            world.set_fast_contacts(0.25);
            let spin = [0.0, -30.0, 0.0];
            // The velocity of a point turning with `spin` about the origin.
            let at = |p: [f64; 3]| [spin[1] * p[2], 0.0, -spin[1] * p[0]];
            let parts = [([0.0, 10.0, 0.0], [0.5; 3]), ([1.0, 10.0, 0.0], [0.5; 3]), ([0.0, 10.0, 1.05], [2.0, 0.5, 0.5])];
            let bodies: Vec<Body> = parts
                .iter()
                .map(|&(p, half)| {
                    let size = half.map(|h| 2.0 * h);
                    let b = world.add_compound(one_box(half), 100.0, Some(box_inertia(100.0, size)), Pose::at(p), None, 0.8, 0);
                    world.set_velocity(b, at([p[0], 0.0, p[2]]), spin);
                    b
                })
                .collect();
            if joined {
                for k in 1..3 {
                    let d = parts[k].0;
                    world.add_fixed(bodies[0], bodies[k], [Frame::at([d[0], 0.0, d[2]]), Frame::at([0.0; 3])]).unwrap();
                }
            }
            world.step();
            world.fast_count()
        };
        let (joined, free) = (held(true), held(false));
        assert!(joined == 0 && free > 0, "held back joined {joined}, free {free}");
    }

    /// `side` by `side` trees 5 m apart, the first at (0, 5, 0), as if of one
    /// cell.
    fn grove(world: &mut World, side: usize) {
        let upright = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        world.set_tree_leans(&[upright; 8]);
        let trees: Vec<[f64; 4]> = (0..side * side).map(|i| [(i % side) as f64 * 5.0, 5.0, (i / side) as f64 * 5.0, 10.0]).collect();
        world.add_trees(3, (0, 0), &trees);
    }

    /// What is no number, or far out of the world, in a client's request, a
    /// vehicle's document or a script.
    const WILD: [f64; 9] = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e13, -1e14, 3.4e38, -3.4e38, f64::MAX, f64::MIN];

    /// A ray may end or begin anywhere.
    #[test]
    fn a_ray_of_wild_numbers_ends() {
        let mut world = World::new(60);
        grove(&mut world, 40);
        world.add_mesh(&FLOOR, None, 0.8, GROUND).unwrap();
        world.add_compound(one_box([0.5; 3]), 10.0, None, Pose::at([2.5, 5.0, 2.5]), None, 0.8, 7);
        world.step();
        let near = [2.0, 5.0, 0.0];
        for bad in WILD {
            for which in 1..8 {
                let far = [0, 1, 2].map(|k| if which >> k & 1 == 1 { bad } else { near[k] });
                for (from, to) in [(near, far), (far, near), (far, far)] {
                    world.ray(from, to, &[], 0);
                    world.wheel_ray(from, to);
                    world.ray_all(from, to, -1, -1);
                    world.ray_solid(from, to, -1, -1);
                }
                if !bad.is_finite() {
                    assert!(world.ray(near, far, &[], 0).is_none());
                }
            }
            world.sphere_overlaps([bad, 5.0, 0.0], 1.0, -1, -1);
            world.sphere_overlaps(near, bad, -1, -1);
        }
        // And meets on its way what one of a sound length meets.
        for far in [60.0, 1e6, 1e13] {
            let hit = world.ray(near, [far, 5.0, 0.0], &[], 0).unwrap_or_else(|| panic!("nothing on the way to {far}"));
            assert!((hit.point[0] - 4.5).abs() < 0.02 && tree_of(hit.user) == Some((3, 1)), "{far}: {hit:?}");
        }
    }

    /// A body given a place, a speed or a push that is no number keeps what
    /// it had; so do those it touches and is joined to; and one so fast that
    /// it is past every tree does not call each of them up.
    #[test]
    fn wild_numbers_stay_out_of_the_world() {
        let mut world = World::new(60);
        grove(&mut world, 90);
        let hit = world.add_compound(one_box([0.5; 3]), 10.0, None, Pose::at([2.5, 5.0, 2.5]), None, 0.8, 7);
        let beside = world.add_compound(one_box([0.5; 3]), 10.0, None, Pose::at([3.4, 5.0, 2.5]), None, 0.8, 8);
        let held = world.add_compound(one_box([0.5; 3]), 10.0, None, Pose::at([2.5, 6.0, 2.5]), None, 0.8, 9);
        let hinge = world.add_hinge(hit, held, [Frame::at([0.0, 0.5, 0.0]), Frame::at([0.0, -0.5, 0.0])], true).unwrap();
        for bad in WILD.into_iter().filter(|v| !v.is_finite()) {
            for k in 0..3 {
                let mut v = [0.0; 3];
                v[k] = bad;
                world.set_velocity(hit, v, [0.0; 3]);
                world.set_velocity(hit, [0.0; 3], v);
                world.apply_impulse(hit, v, [0.0; 3]);
                world.apply_force(hit, v, v);
                world.set_pose(hit, Pose::at(v));
                world.set_pose(hit, Pose { position: [0.0; 3], rotation: [v[0], v[1], v[2], 1.0] });
                world.set_world_transform(hit, Pose::at(v));
                world.hinge_motor(hinge, true, bad, 10.0);
                world.hinge_motor(hinge, true, 1.0, bad);
                world.step();
            }
        }
        // A place that is no number for a new body.
        let made = world.add_compound(one_box([0.5; 3]), 10.0, None, Pose { position: [f64::NAN; 3], rotation: [0.0; 4] }, None, 0.8, 10);
        world.step();
        // Past what a speed can be.
        world.set_velocity(hit, [1e200, 0.0, -1e300], [1e160, 0.0, 0.0]);
        world.step();
        for body in [hit, beside, held, made] {
            let state = world.state(body).unwrap();
            let all = [&state.position[..], &state.rotation, &state.velocity, &state.spin].concat();
            assert!(all.iter().all(|v| v.is_finite()) && state.position.iter().all(|v| v.abs() < 1000.0), "{state:?}");
        }
        let before = world.tree_bodies();
        let flung = world.add_compound(one_box([0.5; 3]), 10.0, None, Pose::at([222.5, 5.0, 222.5]), None, 0.8, 11);
        world.set_velocity(flung, [1e7, 0.0, 0.0], [0.0; 3]);
        world.step();
        assert!(world.tree_bodies() - before < 2500, "{} of 8100 trees", world.tree_bodies());
    }

    /// What the fast contacts look at grows with the bodies and not with
    /// their square, one that is thrown out of the world among them or not,
    /// and has an end.
    #[test]
    fn fast_contacts_look_at_what_is_near() {
        // Balls 3 m apart that fly apart from each other at 60 m/s and more.
        let looked = |count: usize, thrown: f64| {
            let mut world = World::new(60);
            world.set_fast_contacts(0.25);
            let side = (count as f64).sqrt().ceil() as usize;
            for i in 0..count {
                let ball = world.add_sphere(0.1, 1.0, Pose::at([(i % side) as f64 * 3.0, 100.0, (i / side) as f64 * 3.0]), None, 0.5, 5 + i as u64, false);
                let v = if i == 0 { thrown } else { 60.0 + (i % 7) as f64 };
                world.set_velocity(ball, [v, (i % 5) as f64, (i % 3) as f64], [0.0; 3]);
            }
            for _ in 0..3 {
                world.step();
            }
            world.fast_pairs()
        };
        for thrown in [60.0, 2000.0, 20_000.0, 2e6] {
            let (few, many) = (looked(200, thrown), looked(800, thrown));
            assert!(few > 0 && many < few * 6 && many < 800 * 3 * 20, "one at {thrown} m/s: {few} pairs of 200 bodies, {many} of 800");
        }
        // All in one place, passing through each other.
        let mut world = World::new(60);
        world.set_fast_contacts(0.25);
        for i in 0..1500 {
            let ball = world.add_sphere(0.1, 1.0, Pose::at([0.0, 100.0, 0.0]), Some((1, 2)), 0.5, 5 + i, false);
            world.set_velocity(ball, [100.0 + i as f64, 0.0, 0.0], [0.0; 3]);
        }
        world.step();
        assert!(world.fast_pairs() < 60_000, "{} pairs", world.fast_pairs());
    }

    /// Bodies whose pairs were forgotten before they were removed leave the
    /// others as those removed one by one do: of two boxes one on the other
    /// the lower goes, or the upper.
    #[test]
    fn many_bodies_go_at_once_as_one_by_one() {
        let run = |at_once: bool| {
            let mut world = World::new(180);
            world.add_mesh(&FLOOR, None, 0.8, GROUND).unwrap();
            let bodies: Vec<Body> = (0..200)
                .map(|i| world.add_compound(one_box([0.2; 3]), 5.0, None, Pose::at([(i / 2 % 10) as f64, 0.2 + (i % 2) as f64 * 0.41, (i / 20) as f64]), None, 0.8, 1 + i as u64))
                .collect();
            for _ in 0..30 {
                world.step();
            }
            let (gone, left): (Vec<(usize, Body)>, Vec<(usize, Body)>) = bodies.into_iter().enumerate().partition(|(i, _)| (i / 2 + i) % 2 == 0);
            let [gone, left] = [gone, left].map(|some| some.into_iter().map(|(_, b)| b).collect::<Vec<Body>>());
            if at_once {
                world.forget_pairs(&gone);
            }
            gone.iter().for_each(|b| drop(world.remove_body(*b)));
            for _ in 0..60 {
                world.step();
            }
            assert!(gone.iter().all(|b| !world.contains(*b)));
            left.iter().map(|b| world.state(*b).unwrap().position).collect::<Vec<_>>()
        };
        let (at_once, one_by_one) = (run(true), run(false));
        assert_eq!(at_once.len(), 100);
        for (a, b) in at_once.iter().zip(&one_by_one) {
            assert!(a[1] < 0.25 && (0..3).all(|i| (a[i] - b[i]).abs() < 0.01), "{a:?} {b:?}");
        }
    }

    /// Bodies of single blocks, every other cell of a cube, in the same
    /// place: most of them pass through each other, and nothing else does.
    #[test]
    fn a_crowd_in_one_place_is_thinned_out() {
        let build = |most: Option<c_int>, crowd: usize, threads: usize| {
            let mut world = World::new(180);
            world.set_collision_threads(threads);
            if let Some(most) = most {
                // SAFETY: the world lives.
                unsafe { ffi::swb_world_most_children(world.raw, most) };
            }
            world.add_mesh(&FLOOR, None, 0.8, GROUND).unwrap();
            // A table under the crowd, and a box on another one far from it.
            let table = |world: &mut World, x: f64| {
                let mut shape = Compound::new();
                for i in 0..16 {
                    shape.add_box(Pose::at([(i % 4) as f64 - 1.5, 0.0, (i / 4) as f64 - 1.5]), [0.5, 0.25, 0.5], 0);
                }
                world.add_compound(shape, 4000.0, None, Pose::at([x, 0.3, 0.0]), None, 0.8, 2)
            };
            table(&mut world, 0.0);
            table(&mut world, 10.0);
            let honest = world.add_compound(one_box([0.4; 3]), 50.0, None, Pose::at([10.0, 1.0, 0.0]), None, 0.8, 3);
            let bodies: Vec<Body> = (0..crowd)
                .map(|i| {
                    let mut shape = Compound::new();
                    for c in (0..216).filter(|c| (c % 6 + c / 6 % 6 + c / 36) % 2 == 0) {
                        shape.add_box(Pose::at([c % 6, c / 6 % 6, c / 36].map(|k| k as f64 * 0.25 - 0.625)), [0.125; 3], 0);
                    }
                    world.add_compound(shape, 100.0, None, Pose::at([0.0, 1.6, 0.0]), None, 0.8, 10 + i as u64)
                })
                .collect();
            (world, honest, bodies)
        };
        let (mut free, _, _) = build(Some(c_int::MAX), 10, 1);
        free.step();
        assert!(free.children_met() > 20_000, "{}", free.children_met());
        let run = |threads: usize| {
            let (mut world, honest, bodies) = build(None, 10, threads);
            let mut most = 0;
            for _ in 0..90 {
                world.step();
                most = most.max(world.children_met());
            }
            assert!((2000..=8000).contains(&most), "{most}");
            let state = world.state(honest).unwrap();
            // (Each lies 5 cm in the other, `m_linearSlop`.)
            assert!((state.position[1] - 0.8).abs() < 0.02, "the box on the other table: {state:?}");
            // The table or the floor carries each.
            let states: Vec<State> = bodies.iter().map(|b| world.state(*b).unwrap()).collect();
            assert!(states.iter().all(|s| s.position[1] > 0.5), "{states:?}");
            format!("{states:?}")
        };
        assert_eq!(run(1), run(4));
        // Two of them are no crowd.
        let states = [None, Some(c_int::MAX)].map(|most| {
            let (mut world, _, bodies) = build(most, 2, 1);
            for _ in 0..30 {
                world.step();
            }
            format!("{:?}", bodies.iter().map(|b| world.state(*b)).collect::<Vec<_>>())
        });
        assert_eq!(states[0], states[1]);
    }

    /// `n` by `m` blocks of a quarter metre, `layers` high.
    fn slab(n: usize, m: usize, layers: usize) -> Compound {
        let mut shape = Compound::new();
        for i in 0..n * m * layers {
            let at = [i % n, i / (n * m), i / n % m];
            let middle = [n, layers, m].map(|k| (k as f64 - 1.0) * 0.125);
            shape.add_box(Pose::at([0, 1, 2].map(|k| at[k] as f64 * 0.25 - middle[k])), [0.125; 3], 0);
        }
        shape
    }

    /// A bed of 9 by 9 blocks on the ground and a load of 7 by 7 on it: 196
    /// pairs of blocks. The load, which lies at 0.275 when it is carried.
    fn load_on_a_bed(world: &mut World, x: f64, z: f64, owner: u32) -> Body {
        let bed = world.add_compound(slab(9, 9, 1), 800.0, None, Pose::at([x, 0.13, z]), None, 0.8, 2);
        let load = world.add_compound(slab(7, 7, 1), 500.0, None, Pose::at([x, 0.39, z]), None, 0.8, 3);
        for body in [bed, load] {
            world.set_owner(body, owner);
        }
        load
    }

    fn wide_floor(world: &mut World) {
        world.add_mesh(&FLOOR.map(|c| c.map(|v| v * 500.0)), None, 0.8, GROUND).unwrap();
    }

    /// Many builds, each with something on it, are no crowd, all of one
    /// player or not.
    #[test]
    fn many_loads_far_from_each_other_all_stay() {
        for owners in [1, 2, 61] {
            let mut world = World::new(180);
            wide_floor(&mut world);
            let loads: Vec<Body> = (0..60).map(|i| load_on_a_bed(&mut world, (i % 10) as f64 * 50.0, (i / 10) as f64 * 50.0, i % owners + u32::from(owners < 3))).collect();
            let mut most = 0;
            for _ in 0..60 {
                world.step();
                most = most.max(world.children_met());
            }
            assert!(most > 8000, "{most}");
            let low = loads.iter().filter(|b| world.state(**b).unwrap().position[1] < 0.2).count();
            assert_eq!(low, 0, "of 60 loads, {owners} owners");
        }
    }

    /// A pile of bodies with far more to collide than there is time for is
    /// thinned out, and nothing else: not a load at the pile's foot, nor any
    /// far from it.
    #[test]
    fn a_pile_is_thinned_out_and_not_what_stands_elsewhere() {
        for owned in [false, true] {
            let mut world = World::new(180);
            wide_floor(&mut world);
            let mut loads: Vec<Body> = (0..5).map(|i| load_on_a_bed(&mut world, 5000.0 + i as f64 * 50.0, 0.0, if owned { 2 + i } else { 0 })).collect();
            if owned {
                loads.push(load_on_a_bed(&mut world, -1.2, 0.0, 7));
            }
            for i in 0..512 {
                let at = [i % 8, i / 64, i / 8 % 8].map(|k| k as f64 * 0.75);
                let body = world.add_compound(slab(3, 3, 3), 50.0, None, Pose::at([at[0] + 0.4, at[1] + 0.4, at[2] - 2.6]), None, 0.8, 100 + i as u64);
                world.set_owner(body, u32::from(owned));
            }
            for _ in 0..60 {
                world.step();
                assert!(world.children_met() <= 16_000, "{}", world.children_met());
            }
            for (i, load) in loads.iter().enumerate() {
                let y = world.state(*load).unwrap().position[1];
                assert!(y > 0.2, "load {i} fell to {y}, {owned}");
            }
        }
    }

    /// What another puts at the edge of a deck does not make the deck's own
    /// loads fall through it, nor a third one's that stand there: the bodies
    /// that are too many do.
    #[test]
    fn what_stands_on_a_deck_does_not_pay_for_what_another_puts_there() {
        for (rows, wide) in [(200, 2), (20, 14)] {
            let mut world = World::new(180);
            wide_floor(&mut world);
            let deck = world.add_compound(slab(40, 40, 1), 5000.0, None, Pose::at([0.0, 0.13, 0.0]), None, 0.8, 2);
            world.set_owner(deck, 1);
            let loads: Vec<Body> = [[0.0, 0.0], [-3.0, -3.0], [-3.0, 3.0], [2.0, -3.0], [2.0, 3.0]]
                .iter()
                .enumerate()
                .map(|(i, [x, z])| {
                    let load = world.add_compound(slab(7, 7, 1), 500.0, None, Pose::at([*x, 0.39, *z]), None, 0.8, 3 + i as u64);
                    world.set_owner(load, [1, 1, 1, 3, 3][i]);
                    load
                })
                .collect();
            for i in 0..rows {
                let row = world.add_compound(slab(wide, 40, 1), 50.0, None, Pose::at([5.0, 0.39, 0.0]), None, 0.8, 100 + i as u64);
                world.set_owner(row, 2);
            }
            let mut most = 0;
            for _ in 0..40 {
                world.step();
                most = most.max(world.children_met());
            }
            assert!(most > 8000 && most <= 16_000, "{most}");
            let low = loads.iter().map(|load| world.state(*load).unwrap().position[1]).filter(|y| *y < 0.2).count();
            assert_eq!(low, 0, "of 5 loads, {rows} rows of {wide}, at most {most}");
        }
    }

    /// Nor does finding out how thick a crowd is take long: hundreds of bodies
    /// that have just been put in one place are tens of thousands of new pairs
    /// of bodies, with millions of pairs of blocks.
    #[test]
    fn looking_for_a_crowd_has_an_end() {
        let mut world = World::new(180);
        wide_floor(&mut world);
        for i in 0..400 {
            world.add_compound(slab(3, 3, 3), 50.0, None, Pose::at([(i % 7) as f64 * 0.01, 2.0 + (i / 7) as f64 * 0.001, 0.0]), None, 0.8, 100 + i as u64);
        }
        let load = load_on_a_bed(&mut world, 100.0, 0.0, 0);
        world.step();
        // SAFETY: the world lives.
        let looked_for = unsafe { ffi::swb_world_children_looked_for(world.raw) };
        assert!((100_000..1_000_000).contains(&looked_for), "{looked_for}");
        for _ in 0..30 {
            world.step();
        }
        assert!(world.state(load).unwrap().position[1] > 0.2);
    }

    /// One heap of bodies flying through each other does not use up what is
    /// looked at of fast ones: two of others that meet are held back.
    #[test]
    fn a_heap_of_fast_bodies_leaves_the_others_theirs() {
        for heap in [0, 1500] {
            let mut world = World::new(60);
            world.set_fast_contacts(0.25);
            for i in 0..heap {
                let ball = world.add_sphere(0.1, 1.0, Pose::at([0.0, 100.0, 0.0]), Some((1, 2)), 0.5, 5 + i, false);
                world.set_velocity(ball, [100.0 + i as f64 * 0.1, 0.0, 0.0], [0.0; 3]);
                world.set_owner(ball, 1);
            }
            let two = [-1.0, 1.0].map(|side| {
                let body = world.add_compound(one_box([0.25; 3]), 100.0, None, Pose::at([1000.0 + side, 100.0, 0.0]), None, 0.5, 4);
                world.set_velocity(body, [-side * 70.0, 0.0, 0.0], [0.0; 3]);
                body
            });
            world.step();
            let [a, b] = two.map(|body| world.state(body).unwrap().position[0]);
            assert!(world.fast_count() == 2 && a < b, "with a heap of {heap}: {a} {b}, {} held back", world.fast_count());
        }
    }

    /// Boxes thrown at each other from all sides are held back at the same
    /// places as when every pair of them was looked at.
    #[test]
    fn fast_contacts_hold_back_the_same_bodies() {
        let mut state = 0x2545_F491_4F6C_DD1Du64;
        let mut next = |low: f64, high: f64| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            low + (high - low) * (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut held, mut sum) = (0, 0u64);
        for _ in 0..40 {
            let mut world = World::new(60);
            world.set_fast_contacts(0.25);
            let bodies: Vec<Body> = (0..24)
                .map(|i| {
                    let at = [next(-8.0, 8.0), next(92.0, 108.0), next(-8.0, 8.0)];
                    let half = [next(0.1, 0.6), next(0.1, 0.6), next(0.1, 2.0)];
                    let mut shape = Compound::new();
                    shape.add_box(Pose::IDENTITY, half, 0);
                    if i % 3 == 0 {
                        shape.add_box(Pose::at([0.0, half[1], 0.0]), [0.2; 3], 0);
                    }
                    let body = world.add_compound(shape, 100.0, None, Pose::at(at), None, 0.8, 5 + i);
                    let speed = if i % 4 == 0 { 0.0 } else { next(1.0, 40.0) };
                    let v = [0, 1, 2].map(|k| -(at[k] - if k == 1 { 100.0 } else { 0.0 }) * speed);
                    world.set_velocity(body, v, [next(-5.0, 5.0), 0.0, 0.0]);
                    body
                })
                .collect();
            for k in 0..4 {
                world.add_fixed(bodies[k], bodies[k + 8], [Frame::at([0.0; 3]), Frame::at([1.0, 0.0, 0.0])]).unwrap();
            }
            for _ in 0..4 {
                world.step();
            }
            held += world.fast_count();
            for body in bodies {
                let state = world.state(body).unwrap();
                for v in [&state.position[..], &state.rotation, &state.velocity, &state.spin].concat() {
                    sum = (sum ^ v.to_bits()).wrapping_mul(0x0000_0100_0000_01B3).rotate_left(23);
                }
            }
        }
        eprintln!("held back {held}, the places {sum:#x}");
        assert!(held > 100, "{held}");
    }

    /// `sub_1400F4BF0`'s rays filter back faces (`m_flags` 1): the floor,
    /// whose triangles face up, is met from above and not from below.
    #[test]
    fn a_ray_of_every_hit_passes_a_mesh_from_behind() {
        let mut world = World::new(180);
        world.add_mesh(&FLOOR, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
        world.step();
        let down = world.ray_all([1.0, 5.0, 6.0], [1.0, -5.0, 6.0], 127, -1);
        assert_eq!(down.len(), 1, "{down:?}");
        assert!((down[0].point[1]).abs() < 1e-9 && down[0].user == GROUND);
        let up = world.ray_all([1.0, -5.0, 6.0], [1.0, 5.0, 6.0], 127, -1);
        assert!(up.is_empty(), "{up:?}");
    }

    #[test]
    fn a_box_falls_lands_without_bouncing_and_rests_as_deep_as_the_slop() {
        let mut world = World::new(180);
        world.add_mesh(&FLOOR, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
        // A 1 m cube of 100 kg, its bottom a metre above the floor.
        let body = world.add_compound(one_box([0.5; 3]), 100.0, Some(box_inertia(100.0, [1.0; 3])), Pose::at([0.0, 1.5, 0.0]), None, 0.8, 7);
        assert_eq!(world.mass(body).map(|m| m.0), Some(100.0));
        // From rest, 1/60 s in three sub-steps: 10 h^2 k (k + 1) / 2 after
        // k = 15 sub-steps (5 ticks).
        for _ in 0..5 {
            assert_eq!(world.step(), 3);
        }
        let fallen = 1.5 - world.state(body).unwrap().position[1];
        let h = f64::from(1.0f32 / 180.0f32);
        assert!((fallen - 10.0 * h * h * 15.0 * 16.0 / 2.0).abs() < 1e-6, "{fallen}");
        let (mut lowest, mut landed, mut highest_after) = (f64::MAX, None, f64::MIN);
        let mut asleep_at = None;
        for tick in 5..600 {
            world.step();
            let y = world.state(body).unwrap().position[1];
            if y < lowest - 1e-6 {
                lowest = y;
            } else if landed.is_none() && lowest < 0.6 {
                landed = Some(tick);
            }
            if landed.is_some() {
                highest_after = highest_after.max(y);
            }
            if asleep_at.is_none() && world.is_sleeping(body) {
                asleep_at = Some(tick);
            }
        }
        let rest = world.state(body).unwrap();
        eprintln!(
            "physics: bullet box rests at y {:.4} (lowest {:.4}, up again by {:.4} after landing at tick {:?}), asleep from tick {:?}",
            rest.position[1],
            lowest,
            highest_after - lowest,
            landed,
            asleep_at
        );
        // m_linearSlop: an overlap of 5 cm is never pushed out.
        assert!((rest.position[1] - (0.5 - 0.05)).abs() < 0.005, "{rest:?}");
        // Restitution 0: it does not come up again.
        assert!(highest_after - lowest < 0.01, "{highest_after} {lowest}");
        assert!(rest.velocity.iter().chain(&rest.spin).all(|v| v.abs() < 1e-6), "{rest:?}");
        // Asleep after 2 s below the thresholds.
        assert!(asleep_at.is_some_and(|t| t < 400));
        // Four points on the floor, 5 cm in, carrying its weight: in each
        // sub-step an impulse of m g h.
        let contacts = world.contacts();
        assert_eq!(contacts.len(), 4, "{contacts:?}");
        let carried: f64 = contacts.iter().map(|c| c.impulse).sum();
        eprintln!("physics: bullet box contacts {:?}", contacts.iter().map(|c| (c.distance, c.impulse)).collect::<Vec<_>>());
        assert!(contacts.iter().all(|c| (c.distance + 0.05).abs() < 0.005 && c.users.contains(&GROUND) && c.users.contains(&7)));
        assert!((carried - 100.0 * 10.0 * h).abs() < 0.05 * 100.0 * 10.0 * h, "{carried}");
        // A ray down meets its top.
        let hit = world.ray([0.1, 5.0, 0.1], [0.1, -5.0, 0.1], &[], 0).unwrap();
        assert_eq!(hit.user, 7);
        assert!((hit.point[1] - (rest.position[1] + 0.5)).abs() < 1e-6 && hit.normal[1] > 0.999, "{hit:?}");
        // Through it, to the floor.
        let hit = world.ray([0.1, 5.0, 0.1], [0.1, -5.0, 0.1], &[body], 0).unwrap();
        assert!(hit.user == GROUND && hit.point[1].abs() < 1e-9, "{hit:?}");
        // Woken and pushed, it moves.
        world.activate(body);
        world.apply_force(body, [5000.0, 0.0, 0.0], [0.0; 3]);
        world.step();
        assert!(world.state(body).unwrap().velocity[0] > 0.1);
        assert!(world.remove_body(body).is_empty());
        assert!(world.state(body).is_none());
    }

    /// A ray-cast wheel's ball of a negative radius (`wheel_size` edited
    /// below what the editor allows: `r = 0.225 - 0.125 * 2 = -0.025` m for
    /// `wheel_advanced_3`, ball `0.65 r` m and `20 r` = -0.5 kg) is made as
    /// the original makes it (`sub_1400EC950`: inertia only for a mass above
    /// 0): its inverse inertia is 0, so it never turns, and its hinge holds
    /// its body's tilt about the two axes across the hinge. A body spun
    /// about x and z stops at once; about the hinge (y) it keeps turning.
    #[test]
    fn a_ball_of_negative_mass_on_a_hinge_keeps_its_body_from_tilting() {
        let run = |ball_mass: f64| {
            let mut world = World::new(180);
            let body = world.add_compound(one_box([1.0, 0.25, 2.0]), 600.0, Some(box_inertia(600.0, [2.0, 0.5, 4.0])), Pose::at([0.0, 50.0, 0.0]), None, 0.8, 1);
            let ball = world.add_sphere(-0.01625, ball_mass, Pose::at([0.0, 50.25, -1.0]), Some((0x220, -1)), 0.001, 2, false);
            world.set_gravity(ball, [0.0, -10.0, 0.0]);
            // The hinge turns about the frames' z: here the body's y.
            let axes = [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];
            let frames = [Frame { origin: [0.0, 0.25, -1.0], axes }, Frame { origin: [0.0; 3], axes }];
            world.add_hinge(body, ball, frames, true).unwrap();
            world.set_velocity(body, [0.0; 3], [1.0, 2.0, 1.0]);
            for _ in 0..60 {
                world.step();
            }
            world.state(body).unwrap()
        };
        let held = run(-0.5);
        let [x, y, z, w] = held.rotation;
        // Turned about y only: the body's y is still the world's.
        let up_y = 1.0 - 2.0 * (x * x + z * z);
        assert!(up_y > 0.9999, "{held:?}");
        assert!(held.spin[0].abs() < 1e-6 && held.spin[2].abs() < 1e-6 && held.spin[1] > 1.5, "{held:?}");
        assert!(w.abs() < 0.9 && y.abs() > 0.4, "it turned about y: {held:?}");
        // Not a static ball (mass 0) that would pin the body: it falls.
        assert!(held.position[1] < 46.0, "{held:?}");
        // A ball that may turn (the rewrite clamped its mass to a gram)
        // lets the body tilt.
        let free = run(1e-3);
        let [x, _, z, _] = free.rotation;
        assert!(1.0 - 2.0 * (x * x + z * z) < 0.9, "{free:?}");
    }

    #[test]
    fn the_sub_steps_follow_the_rate() {
        for (rate, steps) in [(60, 1), (120, 2), (180, 3)] {
            let mut world = World::new(rate);
            let body = world.add_compound(one_box([0.5; 3]), 1.0, None, Pose::at([0.0, 100.0, 0.0]), None, 0.8, 1);
            for _ in 0..600 {
                assert_eq!(world.step(), steps);
            }
            // Ten seconds of free fall: 10 h^2 k (k + 1) / 2, k sub-steps.
            let k = 600.0 * steps as f64;
            let h = f64::from(1.0f32 / rate as f32);
            let y = world.state(body).unwrap().position[1];
            assert!((100.0 - y - 10.0 * h * h * k * (k + 1.0) / 2.0).abs() < 1e-6, "{rate}: {y}");
        }
    }

    /// A body put in turned has the inertia of the unturned one until its
    /// first sub-step has moved it (`add_body`): a long box a quarter turn
    /// about, twisted about its long axis.
    #[test]
    fn the_first_sub_step_takes_the_inertia_of_the_unturned_body() {
        let mut world = World::new(60);
        let quarter = std::f64::consts::FRAC_1_SQRT_2;
        let inertia = box_inertia(12.0, [1.0, 1.0, 5.0]);
        let body = world.add_compound(one_box([0.5, 0.5, 2.5]), 12.0, Some(inertia), Pose { position: [0.0, 10.0, 0.0], rotation: [0.0, quarter, 0.0, quarter] }, None, 0.8, 1);
        let mut spin = 0.0;
        for moment in [inertia[0], inertia[2]] {
            world.apply_force(body, [0.0; 3], [1.0, 0.0, 0.0]);
            world.step();
            let now = world.state(body).unwrap().spin[0];
            assert!((now - spin - 1.0 / 60.0 / moment).abs() < 1e-6, "{now} {spin} {moment}");
            spin = now;
        }
    }

    /// A box on a hinge about the world's Y axis, on a static post.
    fn turntable(world: &mut World, mass: f64) -> (Body, Joint) {
        let post = world.add_compound(one_box([0.1; 3]), 0.0, None, Pose::at([0.0, 5.0, 0.0]), None, 0.8, 1);
        let plate = world.add_compound(one_box([1.0, 0.1, 0.5]), mass, Some(box_inertia(mass, [2.0, 0.2, 1.0])), Pose::at([0.0, 5.5, 0.0]), None, 0.8, 2);
        world.set_gravity(plate, [0.0; 3]);
        // Z of the frames along the world's Y.
        let axes = [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];
        let frames = [Frame { origin: [0.0, 0.25, 0.0], axes }, Frame { origin: [0.0, -0.25, 0.0], axes }];
        let hinge = world.add_hinge(post, plate, frames, true).unwrap();
        (plate, hinge)
    }

    #[test]
    fn a_hinge_motor_holds_its_speed_and_is_bounded_by_an_impulse_per_sub_step() {
        // Strong: the plate turns at the target.
        let mut world = World::new(180);
        let (plate, hinge) = turntable(&mut world, 50.0);
        world.hinge_motor(hinge, true, 2.0, 1000.0);
        let before = world.hinge_angle(hinge).unwrap();
        for _ in 0..30 {
            world.step();
        }
        let spin = world.state(plate).unwrap().spin;
        let angle = world.hinge_angle(hinge).unwrap();
        eprintln!("physics: bullet hinge at 2 rad/s: spin {spin:?}, angle {before:.3} -> {angle:.3}");
        assert!((spin[1].abs() - 2.0).abs() < 0.01 && spin[0].abs() < 1e-6 && spin[2].abs() < 1e-6, "{spin:?}");
        // The angle Bullet reads goes the way of the target (it is read
        // a sub-step behind).
        assert!((angle - before - 1.0).abs() < 0.03, "{before} {angle}");
        // Weak: 0.01 N m s per sub-step is 1.8 N m at 180 Hz; on 50 kg
        // turning about y (I = 50/12 (4 + 1)) for half a second.
        for (rate, torque) in [(60u32, 0.6), (180, 1.8)] {
            let mut world = World::new(rate);
            let (plate, hinge) = turntable(&mut world, 50.0);
            world.hinge_motor(hinge, true, 100.0, 0.01);
            for _ in 0..30 {
                world.step();
            }
            let spin = world.state(plate).unwrap().spin[1].abs();
            let expected = torque / (50.0 / 12.0 * 5.0) * 0.5;
            eprintln!("physics: bullet hinge at {rate} Hz bounded by 0.01: spin {spin:.4}, as a torque of {torque} N m {expected:.4}");
            assert!((spin - expected).abs() < 0.02 * expected, "{rate}: {spin} {expected}");
        }
    }

    #[test]
    fn a_hinge_stops_at_its_limit() {
        let mut world = World::new(180);
        let (_, hinge) = turntable(&mut world, 50.0);
        world.hinge_limit(hinge, -0.5, 0.5, 0.9, 0.3, 1.0);
        world.hinge_motor(hinge, true, 3.0, 1000.0);
        for _ in 0..120 {
            world.step();
        }
        let angle = world.hinge_angle(hinge).unwrap();
        eprintln!("physics: bullet hinge driven into its limit 0.5 stands at {angle:.4}");
        assert!((angle - 0.5).abs() < 0.03, "{angle}");
    }

    #[test]
    fn a_slider_motor_drives_to_its_limit() {
        let mut world = World::new(180);
        let base = world.add_compound(one_box([0.1; 3]), 0.0, None, Pose::at([0.0, 5.0, 0.0]), None, 0.8, 1);
        let carriage = world.add_compound(one_box([0.2; 3]), 20.0, None, Pose::at([0.0, 5.0, 0.0]), None, 0.8, 2);
        world.set_gravity(carriage, [0.0; 3]);
        let slider = world.add_slider(base, carriage, [Frame::at([0.0; 3]), Frame::at([0.0; 3])], true).unwrap();
        world.slider_limits(slider, [-0.5, 0.5], [0.0, 0.0]);
        world.slider_motor(slider, true, 1.0, 1.0e5);
        for _ in 0..15 {
            world.step();
        }
        // A quarter of a second at 1 m/s along X.
        let moving = world.state(carriage).unwrap();
        eprintln!("physics: bullet slider after 0.25 s: {:?} at {:?}", moving.velocity, moving.position);
        assert!((moving.velocity[0] - 1.0).abs() < 0.01 && (moving.position[0] - 0.25).abs() < 0.02, "{moving:?}");
        for _ in 0..105 {
            world.step();
        }
        let stopped = world.state(carriage).unwrap();
        let reading = world.slider_position(slider).unwrap();
        eprintln!("physics: bullet slider at its limit: x {:.4}, reads {reading:.4}", stopped.position[0]);
        assert!((stopped.position[0] - 0.5).abs() < 0.03 && (reading - 0.5).abs() < 0.03, "{stopped:?}");
        // A weak motor pushes with its force: 100 N on 20 kg, the other
        // way, for half a second from rest.
        world.slider_motor(slider, true, -10.0, 100.0);
        world.set_velocity(carriage, [0.0; 3], [0.0; 3]);
        for _ in 0..30 {
            world.step();
        }
        let v = world.state(carriage).unwrap().velocity[0];
        assert!((v + 2.5).abs() < 0.05, "{v}");
    }

    /// A slider made and not yet stepped reads 0, whatever its memory held:
    /// Bullet's constructor leaves `m_linPos` as the heap gives it, here
    /// mostly the 3 m of a slider just freed. An oil rig's clamp reads its
    /// slider in the tick it makes it; a NaN there became its motor's
    /// target and then the rod's place.
    #[test]
    fn a_new_slider_reads_nought_before_its_first_step() {
        let mut world = World::new(180);
        let base = world.add_compound(one_box([0.1; 3]), 0.0, None, Pose::at([0.0, 5.0, 0.0]), None, 0.8, 1);
        let carriage = world.add_compound(one_box([0.2; 3]), 20.0, None, Pose::at([3.0, 5.0, 0.0]), None, 0.8, 2);
        world.set_gravity(carriage, [0.0; 3]);
        let mut wrong = Vec::new();
        for _ in 0..200 {
            let slider = world.add_slider(base, carriage, [Frame::at([0.0; 3]), Frame::at([0.0; 3])], true).unwrap();
            let fresh = world.slider_position(slider).unwrap();
            if fresh != 0.0 {
                wrong.push(fresh);
            }
            world.activate(carriage);
            world.step();
            let stepped = world.slider_position(slider).unwrap();
            assert!((stepped - 3.0).abs() < 1e-6, "{stepped}");
            world.remove_joint(slider);
        }
        assert!(wrong.is_empty(), "{} of 200 new sliders read something else than 0: {:?}", wrong.len(), &wrong[..wrong.len().min(5)]);
    }

    #[test]
    fn a_compound_rests_on_its_children_and_takes_the_given_inertia() {
        let mut world = World::new(180);
        world.add_mesh(&FLOOR, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
        // A dumbbell: two cubes of 0.5 m a metre either side of a bar.
        let mut shape = Compound::new();
        shape.add_box(Pose::at([-1.0, 0.0, 0.0]), [0.25; 3], 0);
        shape.add_box(Pose::at([1.0, 0.0, 0.0]), [0.25; 3], 0);
        shape.add_box(Pose::at([0.0, 0.0, 0.0]), [0.75, 0.05, 0.05], 0);
        shape.add_sphere(Pose::at([0.0, -0.1, 0.0]), 0.1, TAG_CORE);
        assert_eq!(shape.len(), 4);
        let given = [10.0, 20.0, 30.0];
        let body = world.add_compound(shape, 60.0, Some(given), Pose::at([0.0, 1.0, 0.0]), None, 0.8, 3);
        assert_eq!(world.mass(body), Some((60.0, given)));
        // Bullet's own, for comparison: the box of the AABB.
        let own = world.add_compound(one_box([1.0, 0.5, 0.25]), 12.0, None, Pose::at([10.0, 10.0, 10.0]), None, 0.8, 4);
        let (_, inertia) = world.mass(own).unwrap();
        let expected = box_inertia(12.0, [2.0, 1.0, 0.5]);
        assert!((0..3).all(|i| (inertia[i] - expected[i]).abs() < 1e-9), "{inertia:?} {expected:?}");
        for _ in 0..240 {
            world.step();
        }
        let rest = world.state(body).unwrap();
        eprintln!("physics: bullet dumbbell rests at {:?}, turned {:?}", rest.position, rest.rotation);
        assert!((rest.position[1] - (0.25 - 0.05)).abs() < 0.01 && rest.rotation[3].abs() > 0.9999, "{rest:?}");
        assert_eq!(world.child(body, 3).map(|c| (c.kind, c.tag)), Some((ChildKind::Sphere, TAG_CORE)));
        // The ball inside is left out of the box when asked; rays pass it.
        let (low, high) = world.aabb(body, TAG_CORE).unwrap();
        assert!((high[0] - low[0] - 2.5).abs() < 1e-3 && (high[1] - low[1] - 0.5).abs() < 1e-3, "{low:?} {high:?}");
        let through = world.ray([0.0, rest.position[1], 2.0], [0.0, rest.position[1] - 0.12, -2.0], &[], TAG_CORE);
        let met = world.ray([0.0, rest.position[1] - 0.1, 2.0], [0.0, rest.position[1] - 0.1, -2.0], &[], 0);
        assert!(through.is_none_or(|h| h.user != 3) && met.is_some_and(|h| h.user == 3), "{through:?} {met:?}");
    }

    /// [`World::reaches`] says of a compound's box what [`World::aabb`]
    /// does, however it is turned and wherever it is.
    #[test]
    fn a_compound_reaches_as_low_and_high_as_its_box() {
        let mut world = World::new(180);
        let mut shape = Compound::new();
        for i in 0..40 {
            let at = f64::from(i);
            shape.add_box(Pose::at([at * 0.25 - 5.0, (at * 1.7).sin(), (at * 0.9).cos() * 2.0]), [0.125, 0.25, 0.4], if i % 7 == 0 { TAG_CORE } else { 0 });
        }
        let long = world.add_compound(shape, 60.0, None, Pose::at([0.0; 3]), None, 0.8, 1);
        let core = world.add_compound({
            let mut ball = Compound::new();
            ball.add_sphere(Pose::at([0.0; 3]), 0.1, TAG_CORE);
            ball
        }, 60.0, None, Pose::at([0.0; 3]), None, 0.8, 2);
        let single = world.add_box([0.4, 0.25, 0.3], 1.0, Pose::at([0.0; 3]), None, 0.6, 3);
        let mut seen = [0; 4];
        for k in 0..4000 {
            let k = f64::from(k);
            let half = [(k * 0.37).sin(), (k * 0.11).cos(), (k * 0.23).sin(), (k * 0.05).cos() + 1.1];
            let length = half.iter().map(|v| v * v).sum::<f64>().sqrt();
            let pose = Pose { position: [k, (k * 0.013).sin() * 9.0, -k], rotation: half.map(|v| v / length) };
            for body in [long, core, single] {
                world.set_pose(body, pose);
                for skip in [0, TAG_CORE] {
                    let wanted = world.aabb(body, skip).map(|(low, high)| (low[1] < -1.0, high[1] > 1.0));
                    assert_eq!(world.reaches(body, skip, -1.0, 1.0), wanted, "{k} {skip}");
                    if let Some((under, over)) = wanted {
                        seen[usize::from(under) * 2 + usize::from(over)] += 1;
                    }
                }
            }
        }
        assert!(seen.iter().all(|&n| n > 100), "{seen:?}");
        assert_eq!(world.reaches(core, TAG_CORE, -1.0, 1.0), None);
    }

    #[test]
    fn joined_bodies_collide_or_not_as_the_constraint_says() {
        // Two boxes in each other on a fixed post's hinge: with collisions
        // between them on, the contacts push; off, nothing does.
        for nocollide in [true, false] {
            let mut world = World::new(180);
            let a = world.add_compound(one_box([0.5; 3]), 0.0, None, Pose::at([0.0, 5.0, 0.0]), None, 0.8, 1);
            let b = world.add_compound(one_box([0.5; 3]), 10.0, None, Pose::at([0.0, 5.8, 0.0]), None, 0.8, 2);
            world.set_gravity(b, [0.0; 3]);
            let frames = [Frame::at([0.0, 0.4, 0.0]), Frame::at([0.0, -0.4, 0.0])];
            let joint = world.add_point(a, b, frames.map(|f| f.origin), nocollide).unwrap();
            world.step();
            let touching = world.contacts().len();
            assert_eq!(touching > 0, !nocollide, "{nocollide}: {touching}");
            world.relink(joint, !nocollide);
            world.step();
            world.step();
            assert_eq!(world.contacts().iter().filter(|c| c.distance < 0.0).count() > 0, nocollide);
            world.ignore(a, b, true);
            world.step();
            world.step();
            assert_eq!(world.contacts().len(), 0);
        }
    }

    /// A rope free of anchors falls as one: per sub-step of `h` its nodes
    /// take `g h`, move by their speed, and keep `(1 - kDP)` of what they
    /// moved as their speed (`btSoftBody::predictMotion`, then
    /// `solveConstraints`: the links are as long as they should be, so
    /// nothing is corrected).
    #[test]
    fn a_free_rope_falls_with_its_damping() {
        let mut world = World::new(180);
        let rope = world.add_rope([0.0, 50.0, 0.0], [15.0, 50.0, 0.0], 14, 20.0, 0.01, 5, &[], 15.0);
        assert_eq!(world.rope_nodes(rope).len(), 16);
        world.step();
        let h = f64::from(1.0f32 / 180.0);
        let (mut v, mut y) = (0.0f64, 50.0f64);
        for _ in 0..3 {
            let q = y;
            v += -10.0 * h;
            y += v * h;
            v = (y - q) * (1.0 / h * (1.0 - 0.01));
        }
        for node in world.rope_nodes(rope) {
            assert!((node[1] - y).abs() < 1e-9, "{node:?} {y}");
        }
        // A force on one node pushes it only for the next step.
        world.rope_force(rope, 0, [0.0, 2000.0, 0.0]);
        world.step();
        let nodes = world.rope_nodes(rope);
        assert!(nodes[0][1] > nodes[8][1] + 0.01, "{nodes:?}");
        world.remove_rope(rope);
        assert!(world.rope_nodes(rope).is_empty());
    }

    /// A rope between two fixed points 10 m apart, 12 m long, sags under
    /// its own weight; a box hung from a fixed point hangs about a rope's
    /// length under it and is kept awake.
    #[test]
    fn a_rope_sags_between_its_anchors_and_holds_a_weight() {
        let mut world = World::new(180);
        let post = world.add_compound(one_box([0.5; 3]), 0.0, None, Pose::at([0.0, 20.0, 0.0]), None, 0.8, 1);
        let other = world.add_compound(one_box([0.5; 3]), 0.0, None, Pose::at([10.0, 20.0, 0.0]), None, 0.8, 2);
        let sag = world.add_rope([0.0, 20.0, 0.0], [10.0, 20.0, 0.0], 14, 20.0, 0.01, 5, &[(0, post, [0.0; 3]), (15, other, [0.0; 3])], 12.0);
        let weight = world.add_compound(one_box([0.25; 3]), 50.0, Some(box_inertia(50.0, [0.5; 3])), Pose::at([0.0, 15.0, 5.0]), None, 0.8, 3);
        let hang = world.add_rope([0.0, 20.0, 5.0], [0.0, 15.25, 5.0], 14, 20.0, 0.01, 5, &[(0, post, [0.0, 0.0, 5.0]), (15, weight, [0.0, 0.25, 0.0])], 4.75);
        // The first step takes the links' lengths from where the nodes are
        // (`updateConstants` after `setTotalMass`); the game gives the
        // length again every tick.
        for _ in 0..600 {
            world.set_rope_length(sag, 12.0);
            world.set_rope_length(hang, 4.75);
            world.step();
        }
        let nodes = world.rope_nodes(sag);
        let low = nodes.iter().map(|n| n[1]).fold(f64::INFINITY, f64::min);
        // Ends held, the middle lowest, well under the line.
        assert!((nodes[0][1] - 20.0).abs() < 0.05 && (nodes[15][1] - 20.0).abs() < 0.05, "{nodes:?}");
        assert!(low < 18.5 && (nodes[7][1] - low).abs() < 0.2, "{nodes:?}");
        let state = world.state(weight).unwrap();
        let below = 20.0 - (state.position[1] + 0.25);
        assert!(below > 4.5 && below < 7.0 && state.position[0].abs() < 0.1, "{state:?} {below}");
        assert!(!world.is_sleeping(weight));
        assert_eq!(world.rope_nodes(hang).len(), 16);
        // A body that goes takes the rope's hold with it.
        world.remove_body(weight);
        world.step();
    }

    /// A capsule hung from a fixed one by a cone twist whose cone is 0.3
    /// rad about the frames' X (pointing down): let go 1 rad aside, it
    /// swings back inside the cone and stays on its pivot.
    #[test]
    fn a_cone_twist_keeps_a_limb_on_its_pivot_and_inside_its_cone() {
        let mut world = World::new(180);
        let anchor = world.add_capsule(0.1, 0.5, 0.0, Pose::at([0.0, 10.0, 0.0]), None, 0.5, 1, false);
        // The limb's centre 0.5 m below the pivot (0, 9.5, 0), tilted 1 rad
        // about Z.
        let (s, c) = (0.5f64.sin(), 0.5f64.cos());
        let tilt = Pose { position: [0.5 * 1f64.sin(), 9.5 - 0.5 * 1f64.cos(), 0.0], rotation: [0.0, 0.0, s, c] };
        let limb = world.add_capsule(0.1, 0.6, 12.5, tilt, None, 0.5, 2, true);
        // Both frames' X along -Y: the cone is about it.
        let down = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
        let frames = [Frame { origin: [0.0, -0.5, 0.0], axes: down }, Frame { origin: [0.0, 0.5, 0.0], axes: down }];
        let joint = world.add_cone_twist(anchor, limb, frames).unwrap();
        world.cone_twist_limit(joint, 0.3, 0.3, 0.2, 0.6, 0.2, 1.0);
        world.cone_twist_damping(joint, 1.0);
        world.set_damping(limb, 0.05, 0.85);
        world.set_sleeping_thresholds(limb, 1.6, 2.5);
        for _ in 0..600 {
            world.step();
        }
        let state = world.state(limb).unwrap();
        // The limb's top end (its pivot) at the anchor's.
        let [x, y, z, w] = state.rotation;
        let up = [2.0 * (x * y - w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + w * x)];
        let top = [0, 1, 2].map(|i| state.position[i] + 0.5 * up[i]);
        assert!(top[0].abs() < 0.02 && (top[1] - 9.5).abs() < 0.02 && top[2].abs() < 0.02, "{state:?} {top:?}");
        let angle = up[1].clamp(-1.0, 1.0).acos();
        assert!(angle < 0.33, "{angle} {state:?}");
    }

    /// compound.cpp's walk of two compounds' trees against Bullet's own
    /// btCompoundCompoundCollisionAlgorithm: a tub of 1-voxel boxes with a
    /// load of boxes, wedges and balls inside it and a lid of them falling
    /// in, stepped 4 s; every body's state and every contact the same to
    /// the last bit, tick after tick.
    #[test]
    fn the_cheaper_compound_walk_computes_what_bullets_own_does() {
        fn scene(stock: bool) -> (World, Vec<Body>) {
            let mut world = World::new(180);
            if stock {
                unsafe { ffi::swb_world_stock_compound_pairs(world.raw) };
            }
            world.add_mesh(&FLOOR, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
            let voxel = |shape: &mut Compound, p: [i32; 3], origin: [f64; 3]| {
                let at = [0, 1, 2].map(|i| f64::from(p[i]) * 0.25 - origin[i]);
                shape.add_box(Pose::at(at), [0.123; 3], 0);
            };
            // The tub: 12 x 6 x 12 voxels, walls and floor one voxel thick.
            let mut tub = Compound::new();
            for x in 0..12 {
                for y in 0..6 {
                    for z in 0..12 {
                        if y == 0 || x == 0 || x == 11 || z == 0 || z == 11 {
                            voxel(&mut tub, [x, y, z], [1.375, 0.625, 1.375]);
                        }
                    }
                }
            }
            let mut bodies = vec![world.add_compound(tub, 400.0, None, Pose::at([0.0, 0.8, 0.0]), None, 0.8, 10)];
            // The load: three blocks of voxels, wedges and a ball, inside.
            for (k, at) in [[-0.6, 1.2, -0.5], [0.5, 1.3, 0.4], [0.0, 1.9, 0.1]].into_iter().enumerate() {
                let mut load = Compound::new();
                for x in 0..3 {
                    for y in 0..2 {
                        for z in 0..3 {
                            voxel(&mut load, [x, y, z], [0.25, 0.125, 0.25]);
                        }
                    }
                }
                let wedge = [[-0.125, 0.0, -0.125], [0.125, 0.0, -0.125], [-0.125, 0.0, 0.125], [0.125, 0.0, 0.125], [-0.125, 0.25, -0.125], [0.125, 0.25, -0.125]];
                load.add_hull(Pose::at([0.0, 0.25, 0.0]), &wedge, 0.0, 0);
                load.add_sphere(Pose::at([0.25, 0.3, 0.25]), 0.12, 0);
                let turn = (0.2 * k as f64 + 0.1) / 2.0;
                bodies.push(world.add_compound(load, 30.0, None, Pose { position: at, rotation: [0.0, turn.sin(), 0.0, turn.cos()] }, None, 0.6, 20 + k as u64));
            }
            // The lid: a plate of voxels, tilted, falling onto the rim.
            let mut lid = Compound::new();
            for x in 0..10 {
                for z in 0..10 {
                    voxel(&mut lid, [x, 0, z], [1.125, 0.0, 1.125]);
                }
            }
            let (s, c) = (0.15f64.sin(), 0.15f64.cos());
            bodies.push(world.add_compound(lid, 80.0, None, Pose { position: [0.2, 3.0, -0.1], rotation: [s, 0.0, 0.0, c] }, None, 0.8, 30));
            (world, bodies)
        }
        // On one thread and, the pairs side by side (parallel.cpp), on four.
        for threads in [1, 4] {
            let (mut ours, bodies) = scene(false);
            ours.set_collision_threads(threads);
            let (mut stock, _) = scene(true);
            let mut touching = 0;
            for tick in 0..240 {
                ours.step();
                stock.step();
                for &b in &bodies {
                    assert_eq!(format!("{:?}", ours.state(b)), format!("{:?}", stock.state(b)), "{threads} thread(s), tick {tick}");
                }
                let (a, b) = (ours.contacts(), stock.contacts());
                assert_eq!(format!("{a:?}"), format!("{b:?}"), "{threads} thread(s), tick {tick}");
                touching += a.iter().filter(|c| c.users[0] != GROUND && c.users[1] != GROUND).count();
            }
            // The compounds did meet each other.
            assert!(touching > 1000, "{touching}");
        }
    }

    /// islands.cpp against Bullet's own loop over the islands: machines of
    /// six boxes on hinges with motors, a slider, a point and a fixed joint
    /// (some hung from a post that stands), stacks and single boxes, dropped
    /// so that islands meet, part and fall asleep, for 6 s; every body's
    /// state, contact and joint's impulse the same to the last bit, tick
    /// after tick. And again with a kinematic plate under some of them.
    #[test]
    fn islands_solved_side_by_side_are_solved_as_bullet_does() {
        fn scene(plate: bool) -> (World, Vec<Body>, Vec<Joint>) {
            let mut world = World::new(180);
            world.add_mesh(&FLOOR, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
            let (mut bodies, mut joints) = (Vec::new(), Vec::new());
            if plate {
                let plate = world.add_box([6.0, 0.25, 6.0], 500.0, Pose::at([0.0, 0.25, 0.0]), Some((STATIC_FILTER, ALL_FILTER)), 0.8, 2);
                world.set_collision_flags(plate, 2);
            }
            let axis = |origin: [f64; 3]| Frame::at(origin);
            let mut post = None;
            for k in 0..24u32 {
                let (x, z) = (f64::from(k % 6) * 5.0 - 13.0, f64::from(k / 6) * 6.0 - 9.0);
                let lift = 1.0 + f64::from(k % 5) * 0.4;
                let box_at = |world: &mut World, p: [f64; 3], mass: f64| world.add_box([0.4, 0.25, 0.3], mass, Pose::at(p), None, 0.6, 100 + u64::from(k));
                let parts: Vec<Body> = (0..6).map(|i| box_at(&mut world, [x + f64::from(i % 3), lift + 0.6 * f64::from(i / 3), z], 20.0 + 3.0 * f64::from(i))).collect();
                match k % 4 {
                    // Loose: two rows of a stack.
                    0 => {}
                    kind => {
                        let near = [axis([0.5, 0.0, 0.0]), axis([-0.5, 0.0, 0.0])];
                        let over = [axis([0.0, 0.3, 0.0]), axis([0.0, -0.3, 0.0])];
                        let hinge = world.add_hinge(parts[0], parts[1], near, true).unwrap();
                        world.hinge_motor(hinge, true, 2.0 - f64::from(k) * 0.2, 5.0);
                        world.set_feedback(hinge, true);
                        let slider = world.add_slider(parts[1], parts[2], near, true).unwrap();
                        world.slider_limits(slider, [-0.1, 0.3], [0.0, 0.0]);
                        world.slider_motor(slider, true, 0.5, 200.0);
                        joints.extend([hinge, slider]);
                        joints.push(world.add_fixed(parts[0], parts[3], over).unwrap());
                        joints.push(world.add_point(parts[1], parts[4], [[0.0, 0.3, 0.0], [0.0, -0.3, 0.0]], true).unwrap());
                        // One on a standing post; one on a kinematic one,
                        // which every second such machine has in common with
                        // the one before.
                        if kind != 1 {
                            let new = kind == 3 || k % 8 == 2;
                            let (on, at) = post.filter(|_| !new).unwrap_or_else(|| {
                                let at = [x + 2.0, lift + 1.5, z];
                                let body = world.add_box([0.1; 3], if kind == 3 { 0.0 } else { 12.5 }, Pose::at(at), Some((STATIC_FILTER, ALL_FILTER)), 0.8, 3);
                                world.set_collision_flags(body, if kind == 3 { 1 } else { 6 });
                                (body, at)
                            });
                            joints.push(world.add_hinge(on, parts[5], [axis([x + 2.0 - at[0], lift + 1.0 - at[1], z - at[2]]), axis([0.0, 0.4, 0.0])], true).unwrap());
                            if kind == 2 {
                                post = Some((on, at));
                            }
                        }
                    }
                }
                // One of them thrown at the next.
                world.set_velocity(parts[k as usize % 6], [if k % 3 == 0 { 6.0 } else { 0.0 }, 0.0, if k % 5 == 0 { -5.0 } else { 0.0 }], [0.0, f64::from(k), 0.0]);
                bodies.extend(parts);
            }
            (world, bodies, joints)
        }
        for (threads, plate) in [(1, false), (4, false), (4, true)] {
            let (mut ours, bodies, joints) = scene(plate);
            ours.set_collision_threads(threads);
            let (mut stock, _, _) = scene(plate);
            unsafe { ffi::swb_world_stock_solver(stock.raw) };
            let (mut touching, mut slept) = (0, 0);
            for tick in 0..360 {
                ours.step();
                stock.step();
                for &b in &bodies {
                    assert_eq!(format!("{:?}", ours.state(b)), format!("{:?}", stock.state(b)), "{threads} thread(s), plate {plate}, tick {tick}");
                    assert_eq!(ours.is_sleeping(b), stock.is_sleeping(b));
                    slept += usize::from(ours.is_sleeping(b));
                }
                for &j in &joints {
                    assert_eq!(format!("{:?}", ours.applied_impulse(j)), format!("{:?}", stock.applied_impulse(j)), "{threads} thread(s), plate {plate}, tick {tick}");
                }
                let (a, b) = (ours.contacts(), stock.contacts());
                assert_eq!(format!("{a:?}"), format!("{b:?}"), "{threads} thread(s), plate {plate}, tick {tick}");
                touching += a.iter().filter(|c| c.users.iter().all(|&u| u >= 100)).count();
            }
            // They met each other, and some came to rest.
            assert!(touching > 1000 && slept > 0, "{touching} {slept}");
        }
    }

    /// Two islands far apart in their order, each joined to the same body
    /// that stands and has a mass (a bomb put on nothing, with two put on
    /// it, and others put down between them): the solver writes to that
    /// body, so both go on one thread.
    #[test]
    fn islands_joined_to_one_standing_body_with_a_mass_are_solved_as_bullet_does() {
        let run = |threads: usize| {
            let mut world = World::new(180);
            world.set_collision_threads(threads);
            let mut watched = Vec::new();
            let bomb = |world: &mut World, at: [f64; 3], flags: i32| {
                let body = world.add_box([0.15, 0.1, 0.1], 1.0, Pose::at(at), None, 0.5, 1);
                world.set_collision_flags(body, flags);
                body
            };
            let stands = bomb(&mut world, [0.0, 900.0, 0.0], 5);
            for side in [0.3, -0.3] {
                let hung = bomb(&mut world, [side, 900.0, 0.0], 4);
                world.add_fixed(hung, stands, [Frame::at([0.0; 3]), Frame::at([side, 0.0, 0.0])]).unwrap();
                watched.push(hung);
                for k in 0..200u32 {
                    let at = [10.0 + 3.0 * f64::from(k % 20), 900.0, side.signum() * (3.0 + 3.0 * f64::from(k / 20))];
                    let pair = [0.0, 0.5].map(|x| world.add_box([0.2; 3], 20.0, Pose::at([at[0] + x, at[1], at[2]]), None, 0.5, 10));
                    world.add_hinge(pair[0], pair[1], [Frame::at([0.25, 0.0, 0.0]), Frame::at([-0.25, 0.0, 0.0])], true).unwrap();
                    watched.extend(pair);
                }
            }
            watched.push(stands);
            (0..200)
                .map(|_| {
                    world.step();
                    format!("{:?}", watched.iter().map(|&b| world.state(b)).collect::<Vec<_>>())
                })
                .collect::<Vec<_>>()
        };
        let one = run(1);
        for threads in [2, 4, 8] {
            let many = run(threads);
            assert_eq!(one.iter().zip(&many).filter(|(a, b)| a != b).count(), 0, "{threads} threads");
        }
    }

    /// What a body or a ghost was told to pass through is forgotten with
    /// it: of the many made after it, one of which gets its address, none
    /// falls through the plate, and the ghost meets all of them.
    #[test]
    fn a_body_made_later_is_not_ignored_for_one_that_is_gone() {
        for ghostly in [false, true] {
            let mut world = World::new(180);
            let plate = world.add_box([100.0, 0.5, 100.0], 0.0, Pose::at([0.0; 3]), None, 0.5, 1);
            let ghost = world.add_ghost(60.0, Pose::at([0.0; 3]), (32, ALL_FILTER), &[]);
            let first = world.add_box([0.25; 3], 10.0, Pose::at([0.0, 5.0, 0.0]), None, 0.5, 2);
            // As often as it was told, and one time told otherwise.
            for on in [true, true, false, true] {
                if ghostly {
                    world.ghost_ignores(ghost, first, on);
                } else {
                    world.ignore(plate, first, on);
                }
            }
            world.step();
            world.remove_body(first);
            let place = |k: u32| [f64::from(k % 20) * 2.0 - 20.0, 0.76, f64::from(k / 20) * 2.0 - 20.0];
            let made: Vec<Body> = (0..400u32).map(|k| world.add_box([0.25; 3], 10.0, Pose::at(place(k)), None, 0.5, 100 + u64::from(k))).collect();
            world.step();
            let met: std::collections::BTreeSet<u64> = world.ghost_contacts(ghost).iter().map(|c| c.user).filter(|u| *u >= 100).collect();
            assert_eq!(met.len(), made.len(), "ghost {ghostly}");
            for _ in 0..60 {
                world.step();
            }
            assert_eq!(made.iter().filter(|&&b| world.state(b).unwrap().position[1] < 0.5).count(), 0, "ghost {ghostly}");
        }
        // Told otherwise as often, or the one that ignores gone: as before.
        let mut world = World::new(180);
        let [a, b, c] = [0.0, 0.1, 0.2].map(|x| world.add_box([0.5; 3], 10.0, Pose::at([x, 5.0, 0.0]), None, 0.5, 1));
        let touching = |world: &mut World| {
            world.step();
            world.contacts().len()
        };
        for (one, other) in [(a, b), (b, c), (a, c), (a, b)] {
            world.ignore(one, other, true);
        }
        assert_eq!(touching(&mut world), 0);
        world.ignore(b, a, false);
        assert_eq!(touching(&mut world), 0);
        world.remove_body(c);
        assert_eq!(touching(&mut world), 0);
        world.ignore(a, b, false);
        assert!(touching(&mut world) > 0);
    }

    /// Two bodies that no force moves, found apart in a sub-step, are looked
    /// at again in the next when one of them may have been pushed: a plate
    /// with a mass, kinematic or standing, some cm over the ground, and a
    /// heavy box deep in it from above. The same for ghosts on ground that turns
    /// its contacts' normals, where a sub-step may drop all points of the
    /// tick before and only the next find the new ones.
    #[test]
    fn pairs_that_may_meet_within_a_step_are_not_left_out() {
        for (flags, k) in [1, 2].into_iter().flat_map(|flags| (0..16).map(move |k| (flags, k))) {
            let over = 0.003 * f64::from(k);
            let run = |threads: usize| {
                let mut world = World::new(180);
                world.set_collision_threads(threads);
                world.add_mesh(&FLOOR, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
                let plate = world.add_box([2.0, 0.25, 2.0], 5.0, Pose::at([0.0, 0.29 + over, 0.0]), Some((STATIC_FILTER, ALL_FILTER)), 0.8, 2);
                world.set_collision_flags(plate, flags);
                world.add_box([0.5; 3], 5000.0, Pose::at([0.0, 0.84 + over, 0.0]), None, 0.8, 3);
                (0..10)
                    .map(|_| {
                        world.step();
                        (format!("{:?} {:?}", world.state(plate), world.contacts()), world.contacts().iter().any(|c| c.users == [GROUND, 2] || c.users == [2, GROUND]))
                    })
                    .collect::<Vec<_>>()
            };
            let (one, four) = (run(1), run(4));
            assert!(one.iter().any(|(_, met)| *met), "flags {flags}");
            assert_eq!(one, four, "flags {flags}, {over} m");
        }

        let height = |x: f64, z: f64| 0.25 * (0.7 * x).sin() * (0.5 * z).cos();
        let mut corners = Vec::new();
        for i in 0..64 {
            for j in 0..64 {
                let (x, z) = (f64::from(i) - 32.0, f64::from(j) - 32.0);
                let p = |x: f64, z: f64| [x, height(x, z), z];
                corners.extend([p(x, z), p(x, z + 1.0), p(x + 1.0, z + 1.0), p(x, z), p(x + 1.0, z + 1.0), p(x + 1.0, z)]);
            }
        }
        let scene = |threads: usize| {
            let mut world = World::new(180);
            world.set_collision_threads(threads);
            world.set_oriented_ground(true);
            world.add_mesh(&corners, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
            let ghosts: Vec<Ghost> = (0..40)
                .map(|k| {
                    if k % 2 == 0 {
                        world.add_capsule_ghost(0.2, 1.0, Pose::IDENTITY, (0x220, 0x9F), 300 + k)
                    } else {
                        world.add_ghost(0.25, Pose::IDENTITY, (0x220, 0x9F), &[])
                    }
                })
                .collect();
            (world, ghosts)
        };
        let ((mut one, ghosts), (mut four, _)) = (scene(1), scene(4));
        let mut seen = 0;
        for tick in 0..3000 {
            for (k, &ghost) in ghosts.iter().enumerate() {
                let (t, c) = (f64::from(tick), k as f64);
                let (x, z) = ((t * 0.002 + c).sin() * 30.0, (t * 0.0014 + 2.0 * c).cos() * 30.0);
                let over = if k % 2 == 0 { 0.6 } else { 0.15 };
                let pose = Pose::at([x, height(x, z) + over + 0.12 * (t * 0.03 + c).sin(), z]);
                one.set_ghost_pose(ghost, pose);
                four.set_ghost_pose(ghost, pose);
            }
            one.step();
            four.step();
            for &ghost in &ghosts {
                let (a, b) = (one.ghost_contacts(ghost), four.ghost_contacts(ghost));
                assert_eq!(format!("{a:?}"), format!("{b:?}"), "tick {tick}, {ghost:?}");
                seen += a.len();
            }
        }
        assert!(seen > 1000, "{seen}");
    }

    /// Pairs gone through by several threads (parallel.cpp: the longest
    /// first, and those of two bodies that do not move within a step left
    /// out once they were found apart in it) against one thread's: players'
    /// kinematic capsules and ghosts, walked over the ground, into it and
    /// out of it, among boxes that fall and are run into.
    #[test]
    fn pairs_collided_side_by_side_are_collided_as_by_one_thread() {
        let scene = |threads: usize| {
            let mut world = World::new(180);
            world.set_collision_threads(threads);
            for k in 0..6 {
                let floor = FLOOR.map(|p| [p[0] * 0.2 + f64::from(k) * 3.0 - 7.0, f64::from(k % 2) * 0.1, p[2] * 0.2]);
                world.add_mesh(&floor, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
            }
            let walkers: Vec<Body> = (0..12)
                .map(|k| {
                    let body = world.add_box([0.2, 0.6, 0.2], 12.5, Pose::at([0.0, 3.0, f64::from(k)]), Some((STATIC_FILTER, ALL_FILTER)), 0.5, 200 + k as u64);
                    world.set_collision_flags(body, if k % 2 == 0 { 6 } else { 2 });
                    body
                })
                .collect();
            let boxes: Vec<Body> = (0..12).map(|k| world.add_box([0.3; 3], 5.0, Pose::at([f64::from(k) - 6.0, 2.0 + f64::from(k % 3), 0.5]), None, 0.6, 100 + k as u64)).collect();
            (world, walkers, boxes)
        };
        let (mut one, walkers, boxes) = scene(1);
        let (mut four, _, _) = scene(4);
        let mut touched = 0;
        for tick in 0..600 {
            let t = f64::from(tick);
            for (k, &walker) in walkers.iter().enumerate() {
                // Some stand still for a while.
                let t = if (tick / 50 + k as i32) % 4 == 0 { f64::from(tick / 50) * 50.0 } else { t };
                let k = k as f64;
                let pose = Pose::at([(t * 0.02 + k).sin() * 7.0, 0.65 + (t * 0.05 + k).sin() * 0.3, (t * 0.013 + 2.0 * k).cos() * 3.0]);
                one.set_pose(walker, pose);
                four.set_pose(walker, pose);
            }
            one.step();
            four.step();
            for &b in boxes.iter().chain(&walkers) {
                assert_eq!(format!("{:?}", one.state(b)), format!("{:?}", four.state(b)), "tick {tick}");
            }
            let (a, b) = (one.contacts(), four.contacts());
            assert_eq!(format!("{a:?}"), format!("{b:?}"), "tick {tick}");
            touched += a.iter().filter(|c| c.users.iter().any(|&u| u >= 200)).count();
        }
        assert!(touched > 500, "{touched}");
    }

    /// A large hull that slides over bumpy ground, its children shared out
    /// between threads, against one thread's: every state and every contact
    /// the same to the last bit, in the same order.
    #[test]
    fn the_children_of_one_large_hull_are_collided_side_by_side() {
        let scene = |threads: usize| {
            let mut world = World::new(180);
            world.set_collision_threads(threads);
            let mut corners = Vec::new();
            for i in 0..40 {
                for j in 0..40 {
                    let (x, z) = (f64::from(i) * 0.5 - 10.0, f64::from(j) * 0.5 - 10.0);
                    let p = |x: f64, z: f64| [x, 0.12 * (1.3 * x).sin() * (0.9 * z).cos(), z];
                    let (x1, z1) = (x + 0.5, z + 0.5);
                    corners.extend([p(x, z), p(x, z1), p(x1, z1), p(x, z), p(x1, z1), p(x1, z)]);
                }
            }
            world.add_mesh(&corners, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
            let mut hull = Compound::new();
            for x in 0..32 {
                for z in 0..24 {
                    hull.add_box(Pose::at([f64::from(x) * 0.25 - 3.875, 0.0, f64::from(z) * 0.25 - 2.875]), [0.123; 3], 0);
                }
            }
            let body = world.add_compound(hull, 4000.0, None, Pose { position: [0.0, 0.7, 0.0], rotation: [0.02, 0.1, 0.03, 0.994] }, None, 0.4, 10);
            world.set_velocity(body, [2.0, 0.0, -0.7], [0.1, 0.6, 0.0]);
            (world, body)
        };
        let (mut one, body) = scene(1);
        let (mut four, _) = scene(4);
        let mut touched = 0;
        for tick in 0..180 {
            one.step();
            four.step();
            assert_eq!(format!("{:?}", one.state(body)), format!("{:?}", four.state(body)), "tick {tick}");
            let (a, b) = (one.contacts(), four.contacts());
            assert_eq!(format!("{a:?}"), format!("{b:?}"), "tick {tick}");
            touched += a.len();
        }
        assert!(touched > 1000, "{touched}");
        // SAFETY: the world lives.
        let shared = unsafe { (ffi::swb_world_shared_pairs(one.raw), ffi::swb_world_shared_pairs(four.raw)) };
        assert!(shared.0 == 0 && shared.1 > 100, "{shared:?}");
    }

    /// mesh.cpp's convex-concave and compound-mesh algorithms against
    /// Bullet's own: a hull of boxes, wedges, balls and wheels, single
    /// boxes, balls and hulls dropped onto bumpy ground made of two
    /// sub-meshes in frames of their own (the game's tiles, oriented),
    /// sliding and settling for 4 s; every body's state and every contact
    /// the same to the last bit, tick after tick.
    #[test]
    fn the_cheaper_mesh_walk_computes_what_bullets_own_does() {
        fn ground(n: usize, phase: f64) -> Vec<[f64; 3]> {
            let h = |x: f64, z: f64| 0.3 * (0.7 * x + phase).sin() * (0.5 * z).cos() + 0.05 * x;
            let mut corners = Vec::new();
            for i in 0..n {
                for j in 0..n {
                    let (x0, z0) = (i as f64 * 0.75 - 9.0, j as f64 * 0.75 - 9.0);
                    let (x1, z1) = (x0 + 0.75, z0 + 0.75);
                    let p = |x: f64, z: f64| [x, h(x, z), z];
                    corners.extend([p(x0, z0), p(x0, z1), p(x1, z1), p(x0, z0), p(x1, z1), p(x1, z0)]);
                }
            }
            corners
        }
        fn scene(stock: bool) -> (World, Vec<Body>) {
            let mut world = World::new(180);
            if stock {
                unsafe { ffi::swb_world_stock_mesh_pairs(world.raw) };
            }
            world.set_oriented_ground(true);
            let (s, c) = (0.3f64.sin(), 0.3f64.cos());
            let axes = [[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]];
            world.add_mesh_at(&ground(24, 0.0), [-6.0, 0.0, 0.0], axes, Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
            world.add_mesh_at(&ground(24, 1.3), [7.0, -0.2, 1.0], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
            world.add_mesh(&FLOOR.map(|[x, y, z]| [x * 2.0, y - 3.0, z * 2.0]), Some((STATIC_FILTER, ALL_FILTER)), 0.8, GROUND).unwrap();
            // The hull: 16 x 2 x 6 voxels, its keel of wedges, balls and
            // wheels under it.
            let mut hull = Compound::new();
            for x in 0..16 {
                for y in 0..2 {
                    for z in 0..6 {
                        hull.add_box(Pose::at([f64::from(x) * 0.25 - 1.875, f64::from(y) * 0.25, f64::from(z) * 0.25 - 0.625]), [0.123; 3], 0);
                    }
                }
            }
            let wedge = [[-0.125, 0.0, -0.125], [0.125, 0.0, -0.125], [-0.125, 0.0, 0.125], [0.125, 0.0, 0.125], [0.0, -0.25, -0.125], [0.0, -0.25, 0.125]];
            for x in 0..8 {
                hull.add_hull(Pose::at([f64::from(x) * 0.5 - 1.75, -0.125, 0.0]), &wedge, 0.0, 0);
            }
            hull.add_sphere(Pose::at([1.5, -0.2, 0.6]), 0.15, 0);
            hull.add_cylinder(Pose::at([-1.5, -0.2, -0.6]), 0.2, 0.1, 0);
            let mut bodies = vec![world.add_compound(hull, 900.0, None, Pose { position: [-4.0, 2.5, 0.5], rotation: [0.05, 0.1, 0.02, 0.993] }, None, 0.7, 10)];
            bodies.push(world.add_box([0.4, 0.3, 0.5], 20.0, Pose::at([3.0, 2.0, -2.0]), None, 0.6, 20));
            bodies.push(world.add_sphere(0.35, 5.0, Pose::at([5.0, 1.5, 3.0]), None, 0.5, 21, false));
            let mut lump = Compound::new();
            lump.add_hull(Pose::IDENTITY, &[[-0.3, 0.0, -0.3], [0.3, 0.0, -0.3], [0.0, 0.0, 0.4], [0.0, 0.5, 0.0], [0.1, -0.2, 0.0]], 0.04, 0);
            bodies.push(world.add_compound(lump, 12.0, None, Pose::at([8.0, 2.0, -1.0]), None, 0.8, 22));
            bodies.push(world.add_capsule(0.2, 0.6, 8.0, Pose { position: [10.0, 1.8, 2.0], rotation: [0.0, 0.0, 0.38, 0.925] }, None, 0.6, 23, false));
            for &b in &bodies {
                world.set_velocity(b, [1.5, 0.0, -0.4], [0.2, 0.5, -0.1]);
            }
            (world, bodies)
        }
        // On one thread and, the pairs side by side (parallel.cpp), on four.
        for threads in [1, 4] {
            let (mut ours, bodies) = scene(false);
            ours.set_collision_threads(threads);
            let (mut stock, _) = scene(true);
            let mut grounded = 0;
            for tick in 0..240 {
                ours.step();
                stock.step();
                for &b in &bodies {
                    assert_eq!(format!("{:?}", ours.state(b)), format!("{:?}", stock.state(b)), "{threads} thread(s), tick {tick}");
                }
                let (a, b) = (ours.contacts(), stock.contacts());
                assert_eq!(format!("{a:?}"), format!("{b:?}"), "{threads} thread(s), tick {tick}");
                grounded += a.iter().filter(|c| c.users[0] == GROUND || c.users[1] == GROUND).count();
            }
            // The bodies did lie on the ground.
            assert!(grounded > 1000, "{grounded}");
        }
    }

    /// A mesh made ahead on another thread ([`MeshShape`]) and put in with
    /// [`World::add_mesh_made`] is the mesh [`World::add_mesh`] and
    /// [`World::add_mesh_at`] make: boxes tumbling over a bumpy ground of
    /// each end where they do, to the bit, with the game's oriented
    /// contacts and without.
    #[test]
    fn a_mesh_made_ahead_is_the_mesh_made_in_the_world() {
        // 16 x 16 cells of 2 m, bumps of up to 0.4 m.
        let height = |i: i32, k: i32| 0.4 * ((i as f64 * 1.3).sin() * (k as f64 * 0.7).cos());
        let mut corners = Vec::new();
        for i in -8..8 {
            for k in -8..8 {
                let p = |a: i32, b: i32| [2.0 * a as f64, height(a, b), 2.0 * b as f64];
                corners.extend([p(i, k), p(i, k + 1), p(i + 1, k + 1), p(i, k), p(i + 1, k + 1), p(i + 1, k)]);
            }
        }
        let axes = [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]];
        let origin = [0.5, -0.2, 0.25];
        let run = |ahead: bool, at: bool, oriented: bool| -> Vec<u64> {
            let mut world = World::new(180);
            world.set_oriented_ground(oriented);
            let groups = Some((STATIC_FILTER, ALL_FILTER));
            if ahead {
                let made = std::thread::scope(|s| s.spawn(|| MeshShape::new(&corners, !at)).join().unwrap()).unwrap();
                world.add_mesh_made(made, at.then_some((origin, axes)), groups, 0.5, GROUND);
            } else if at {
                world.add_mesh_at(&corners, origin, axes, groups, 0.5, GROUND).unwrap();
            } else {
                world.add_mesh(&corners, groups, 0.5, GROUND).unwrap();
            }
            let boxes: Vec<Body> = (0..6u64)
                .map(|n| {
                    let f = n as f64;
                    let turned = Pose { position: [f * 2.1 - 6.0, 1.5 + 0.3 * f, 0.7 * f - 2.0], rotation: [0.2, 0.1 * f, 0.3, 0.9] };
                    world.add_compound(one_box([0.5, 0.3, 0.7]), 50.0, None, turned, None, 0.8, 10 + n)
                })
                .collect();
            for _ in 0..240 {
                world.step();
            }
            // They fell onto it and stay on it.
            for b in &boxes {
                let y = world.state(*b).unwrap().position[1];
                assert!((-1.0..1.2).contains(&y), "{y}");
            }
            boxes
                .iter()
                .flat_map(|b| {
                    let s = world.state(*b).unwrap();
                    s.position.into_iter().chain(s.rotation).chain(s.velocity).chain(s.spin).map(f64::to_bits).collect::<Vec<_>>()
                })
                .collect()
        };
        for at in [false, true] {
            for oriented in [false, true] {
                let made = run(false, at, oriented);
                assert_eq!(run(true, at, oriented), made, "at {at}, oriented {oriented}");
            }
        }
        // Fewer than three corners make no mesh.
        assert!(MeshShape::new(&corners[..2], true).is_none());
    }
}
