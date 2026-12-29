//! The space stepped by Bullet 2.87 ([`super::backend`]).
//!
//! What maps to what:
//!
//! * a vehicle's piece: a `btCompoundShape` of its boxes (`btBoxShape`,
//!   margin inside), its slopes (`btConvexHullShape` of the points drawn in
//!   by 0.042 with the stock margin 0.04), its wheel
//!   discs (`btCylinderShape`) and the balls of ray-cast wheels (spheres,
//!   tagged [`sw_bullet::TAG_CORE`]: rays pass, friction 0.001 by Bullet's
//!   contact callback); mass and inertia as ours (the original's own rule,
//!   `physics_overview.md` 2.4), Bullet's default collision groups, friction
//!   0.8; a fixed piece is a static body (mass 0);
//! * a part (wheel ball, door leaf, blades): its own shape, mass as given and
//!   Bullet's own inertia for it (`calculateLocalInertia`, as the original's
//!   `create_box` / sphere / compound), its groups as given;
//! * the ground: `btBvhTriangleMeshShape`, plain two-sided triangles, group
//!   2 mask -1, one object per mesh; friction as the original gives each
//!   kind (a tile's physics meshes and the sea floor Bullet's default 0.5,
//!   its physics objects 0.8: `crate::ground::MESH_FRICTION`); the floor
//!   under all a `btStaticPlaneShape`;
//! * a joint: `btHingeConstraint` / `btSliderConstraint` on the frames as
//!   given, limits as the original sets them (hinge softness 0.9, bias 0.3,
//!   relaxation 1.0), motors in the original's own units (a hinge's strength
//!   an impulse per sub-step, a slider's a force); between the pieces of a
//!   vehicle collisions on as in the original ([`super::JOINED_COLLIDE`]),
//!   off for parts;
//! * connectors' bonds: `btFixedConstraint` (collisions off),
//!   `btPoint2PointConstraint` and `btHingeConstraint` (collisions on);
//! * damping as Bullet's `(1 - d)^h` from what the shadow body was given
//!   (the inverse of `per_second`); gravity per body; forces for one step.
//!
//! * a rope ([`super::Space::add_soft_rope`]): the soft body of the
//!   original (`sw_bullet::World::add_rope`), anchored to its two bodies.

use crate::hash::{HashMap, HashSet};
use std::sync::atomic::Ordering::Relaxed;

use rapier3d_f64::prelude::*;
use sw_bullet::{Compound, Frame, World, TAG_CORE};

use super::flight::{Flight, Held, Sent};
use super::{backend, BodyId, BondSpec, JointSpec, Overlap, Part, RayHit, Shape, Space, CORE_FRICTION, FRICTION, GRAVITY, SET_COLLIDES, STEP};

/// A piece's compound made ahead ([`super::PieceShapes`]).
pub(crate) type Made = Compound;

/// The triangles of an object of the ground made, its BVH built
/// ([`super::GroundMade`]).
pub(crate) type MeshMade = sw_bullet::MeshShape;

/// What Bullet makes of the ground's triangles `corners`: those without
/// area left out (rapier's DELETE_DEGENERATE_TRIANGLES: Bullet would make
/// no normal of them), the rest with their BVH, as the world's own
/// `add_mesh` (`wide`, 32-bit indices) or `add_mesh_at` (16-bit) makes
/// them; none when no triangle is left. Any thread.
pub(super) fn mesh_made(corners: &[[f64; 3]], wide: bool) -> Option<MeshMade> {
    let kept: Vec<[f64; 3]> = corners
        .chunks_exact(3)
        .filter(|t| {
            let (a, b, c) = (Vector::from(t[0]), Vector::from(t[1]), Vector::from(t[2]));
            (b - a).cross(c - a).length_squared() > 1e-20
        })
        .flatten()
        .copied()
        .collect();
    sw_bullet::MeshShape::new(&kept, wide)
}

/// The `btCompoundShape` of a piece: its children in their order, then the
/// balls of its wheels' cores ([`Space::bullet_piece`]).
pub(super) fn compound(children: &[(Pose, SharedShape)], cores: &[([f64; 3], f64)]) -> Compound {
    let mut shape = Compound::new();
    for (pose, child) in children {
        let at = pose_of(pose);
        if let Some(cuboid) = child.as_cuboid() {
            shape.add_box(at, array(cuboid.half_extents), 0);
        } else if let Some(round) = child.as_round_convex_polyhedron() {
            // A slope as the original's hull: the drawn-in points and
            // the stock margin (`crate::shape::HULL_MARGIN`) as the
            // border.
            let points: Vec<[f64; 3]> = round.inner_shape.points().iter().map(|p| array(*p)).collect();
            shape.add_hull(at, &points, round.border_radius, 0);
        } else if let Some(hull) = child.as_convex_polyhedron() {
            let points: Vec<[f64; 3]> = hull.points().iter().map(|p| array(*p)).collect();
            shape.add_hull(at, &points, 0.0, 0);
        } else if let Some(cylinder) = child.as_cylinder() {
            shape.add_cylinder(at, cylinder.radius, cylinder.half_height, 0);
        } else if let Some(ball) = child.as_ball() {
            shape.add_sphere(at, ball.radius, 0);
        }
    }
    for (at, radius) in cores {
        shape.add_sphere(sw_bullet::Pose::at(*at), *radius, TAG_CORE);
    }
    shape
}
/// What tells the ground apart in Bullet (user value 0: the floor under
/// all; the objects of [`Space::add_ground_at`] have this bit and their
/// number).
const GROUND: u64 = 0;
const GROUND_OBJECT: u64 = 1 << 62;
/// The groups of a land animal's bodies (`sub_14046E230`).
const CREATURE_GROUP: i32 = 2368;
const CREATURE_MASK: i32 = 223;
const CREATURE_GHOST_GROUP: i32 = 576;

/// A capsule along Y lies along Z when it is turned about X.
fn ghost_pose(position: [f64; 3], turn: [f64; 4], lies: bool) -> sw_bullet::Pose {
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let [x, y, z, w] = turn;
    let rotation = if lies { [(w + x) * half, (y + z) * half, (z - y) * half, (w - x) * half] } else { turn };
    sw_bullet::Pose { position, rotation }
}
/// From here on [`super::GroundObject::id`] is that of a standing tree.
const GROUND_TREE: u32 = 0x4000_0000;

fn is_ground(user: u64) -> bool {
    user == GROUND || (user & GROUND_OBJECT != 0 && user != u64::MAX) || sw_bullet::tree_of(user).is_some()
}

/// The Bullet side of a space.
pub(super) struct Side {
    /// Held while a step is in the air ([`super::flight`]): every use waits
    /// for it to land.
    world: Held<World>,
    /// A step was launched and not yet taken back ([`Space::bullet_finish`]).
    launched: bool,
    /// How long the tick's thread waited for the last step to land.
    pub(super) waited: std::time::Duration,
    /// The Bullet body of each shadow body.
    bodies: HashMap<RigidBodyHandle, sw_bullet::Body>,
    /// The bodies of parts: their joints never collide.
    parts: HashSet<RigidBodyHandle>,
    joints: HashMap<ImpulseJointHandle, Joined>,
    /// [`SET_COLLIDES`] as last applied, and how many bodies the sets had.
    sets_applied: (bool, usize),
    /// How long Bullet's own step took the last time.
    pub(super) stepped: std::time::Duration,
    /// The ghosts of class-4 wheels, by the body that owns each (its
    /// ball): they go with it.
    ghosts: HashMap<(RigidBodyHandle, u32), sw_bullet::Ghost>,
    /// The body whose owner record each ghost sphere carries.
    ghost_records: HashMap<sw_bullet::Ghost, RigidBodyHandle>,
    /// The objects of the ground, by their number less one.
    grounds: Vec<super::GroundObject>,
    /// The ground's pieces that move (`super::moving_ground`).
    ground_pieces: HashMap<ColliderHandle, sw_bullet::Body>,
    /// The soft bodies of ropes, by the space's number of each.
    ropes: HashMap<u32, sw_bullet::Rope>,
    /// The fixed constraint of each seated character (`seat+344`), by its
    /// standing body.
    seats: HashMap<RigidBodyHandle, sw_bullet::Joint>,
    /// The ball socket and the fixed constraint of a character, by its
    /// standing body (`super::npcs`).
    limbs: HashMap<RigidBodyHandle, [sw_bullet::Joint; 2]>,
}

struct Joined {
    joint: sw_bullet::Joint,
    kind: Kind,
    frames: [Frame; 2],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Hinge,
    Slider,
    Other,
}

fn user_of(handle: RigidBodyHandle) -> u64 {
    let (index, generation) = handle.into_raw_parts();
    ((u64::from(generation) << 32) | u64::from(index)) + 1
}

fn handle_of(user: u64) -> Option<RigidBodyHandle> {
    if is_ground(user) {
        return None;
    }
    let raw = user.checked_sub(1)?;
    Some(RigidBodyHandle::from_raw_parts(raw as u32, (raw >> 32) as u32))
}

/// A hit of a ray, of a wheel's ghost sphere the body whose it is.
fn all_hit(side: &Side, h: sw_bullet::RayAllHit) -> super::AllHit {
    let body = match h.ghost {
        Some(ghost) => side.ghost_records.get(&ghost).copied(),
        None => handle_of(h.user),
    };
    super::AllHit { body: body.map(BodyId), ground: is_ground(h.user), child: h.child, fraction: h.fraction, point: h.point, normal: h.normal }
}

fn pose_of(pose: &Pose) -> sw_bullet::Pose {
    let (t, r) = (pose.translation, pose.rotation);
    sw_bullet::Pose { position: [t.x, t.y, t.z], rotation: [r.x, r.y, r.z, r.w] }
}

fn array(v: Vector) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The share of its speed a body loses in a second for the damping the
/// library was given (the inverse of [`super::per_second`]): Bullet's `d`.
fn lost(damping: f64) -> f64 {
    if !(damping > 0.0) {
        return 0.0;
    }
    (1.0 - (1.0 + STEP * damping).powf(-1.0 / STEP)).clamp(0.0, 1.0)
}

impl Side {
    /// A Bullet side for a new space when Bullet is chosen.
    pub(super) fn chosen(flight: &std::sync::Arc<Flight>) -> Option<Box<Side>> {
        if backend::backend() != backend::Backend::Bullet {
            return None;
        }
        let mut world = World::new(backend::bullet_rate());
        world.set_oriented_ground(backend::bullet_oriented_ground());
        // Not the original's, and off unless asked for (`--fast-contacts`).
        let fast = backend::fast_contacts();
        if fast > 0.0 {
            world.set_fast_contacts(fast);
        }
        // No plane under everything: the original has none (no
        // btStaticPlaneShape is linked into server64.exe; its world,
        // sub_1400F4150, gets only the scene's box at the origin), its sea
        // floor is the patches under each tile (`Physics::want_sea_floor`).
        // A plane's box is infinite, so every compound met it in the
        // broadphase and every child of every vehicle was tested against
        // it, each with a manifold of its own, every sub-step: most of a
        // heavy step.
        Some(Box::new(Side {
            world: Held::new(world, flight.clone()),
            launched: false,
            waited: std::time::Duration::ZERO,
            bodies: HashMap::default(),
            parts: HashSet::default(),
            joints: HashMap::default(),
            sets_applied: (true, 0),
            stepped: std::time::Duration::ZERO,
            ghosts: HashMap::default(),
            ghost_records: HashMap::default(),
            grounds: Vec::new(),
            ground_pieces: HashMap::default(),
            ropes: HashMap::default(),
            seats: HashMap::default(),
            limbs: HashMap::default(),
        }))
    }
}

impl Side {
    /// The object of the ground a Bullet user value is, if it is one.
    fn ground_object(&self, user: u64) -> Option<super::GroundObject> {
        if user == GROUND {
            return Some(super::GroundObject::PLAIN);
        }
        if !is_ground(user) {
            return None;
        }
        // A standing tree is an object of its own; what is held on to on
        // it stays where it is, whichever way its axes point.
        if let Some((cell, tree)) = sw_bullet::tree_of(user) {
            let origin = self.world.tree_place(cell, tree)?;
            return Some(super::GroundObject { id: GROUND_TREE | (cell << 16 | tree) & (GROUND_TREE - 1), origin, axes: super::GroundObject::PLAIN.axes });
        }
        let id = (user & !GROUND_OBJECT) as u32;
        self.grounds.get(id.checked_sub(1)? as usize).copied()
    }
}

impl Space {
    fn side(&mut self) -> Option<&mut Side> {
        self.bullet.as_deref_mut()
    }

    /// How many times fast bodies were held back to meet (not the
    /// original's: [`backend::FAST_CONTACTS`]); 0 when off or not Bullet.
    pub fn fast_count(&self) -> u64 {
        self.bullet.as_deref().map_or(0, |s| s.world.fast_count())
    }

    /// The ground's triangles: one object of the world, with its frame
    /// (none: the identity at the world's origin); `front` for a tile's
    /// mesh, whose contacts the game's callback turns to the triangle's
    /// front; its friction. `mesh` is its triangles made
    /// ([`mesh_made`], wide); none when no triangle was kept.
    pub(super) fn bullet_ground(&mut self, mesh: Option<MeshMade>, frame: Option<([f64; 3], [[f64; 3]; 3])>, front: bool, friction: f64) {
        if let Some(side) = self.side() {
            let id = side.grounds.len() as u32 + 1;
            let (origin, axes) = frame.unwrap_or((super::GroundObject::PLAIN.origin, super::GroundObject::PLAIN.axes));
            side.grounds.push(super::GroundObject { id, origin, axes });
            // The tile meshes get the game's contact callback (flags 0x28),
            // the sea floor and the tiles' objects not (flags set to 1).
            side.world.set_oriented_ground(front && backend::bullet_oriented_ground());
            if let Some(mesh) = mesh {
                side.world.add_mesh_made(mesh, None, Some((sw_bullet::STATIC_FILTER, sw_bullet::ALL_FILTER)), friction, GROUND_OBJECT | u64::from(id));
            }
            side.world.set_oriented_ground(backend::bullet_oriented_ground());
        }
    }

    /// One sub-mesh of a tile's collision mesh: its triangles in the mesh's
    /// own frame (`mesh`, [`mesh_made`] narrow), the object at `frame`
    /// ([`Space::add_ground_meshes`]).
    pub(super) fn bullet_ground_at(&mut self, mesh: Option<MeshMade>, frame: ([f64; 3], [[f64; 3]; 3]), friction: f64) {
        if let Some(side) = self.side() {
            let id = side.grounds.len() as u32 + 1;
            let (origin, axes) = frame;
            side.grounds.push(super::GroundObject { id, origin, axes });
            side.world.set_oriented_ground(false);
            if let Some(mesh) = mesh {
                side.world.add_mesh_made(mesh, Some((origin, axes)), Some((sw_bullet::STATIC_FILTER, sw_bullet::ALL_FILTER)), friction, GROUND_OBJECT | u64::from(id));
            }
            side.world.set_oriented_ground(backend::bullet_oriented_ground());
        }
    }

    /// A piece of the ground that moves, made in the shadow as `handle`:
    /// its triangles as [`Space::bullet_ground`] takes them (`mesh`), contacts
    /// taken as they come (a tile's physics mesh, flags 1).
    pub(super) fn bullet_ground_piece(&mut self, handle: ColliderHandle, mesh: Option<MeshMade>, friction: f64) {
        if let Some(side) = self.side() {
            side.world.set_oriented_ground(false);
            let made = mesh.map(|mesh| side.world.add_mesh_made(mesh, None, Some((sw_bullet::STATIC_FILTER, sw_bullet::ALL_FILTER)), friction, GROUND));
            side.world.set_oriented_ground(backend::bullet_oriented_ground());
            if let Some(body) = made {
                side.ground_pieces.insert(handle, body);
            }
        }
    }

    /// Puts such a piece elsewhere: turned by `rotation` (x, y, z, w) and
    /// moved by `translation`, from where its triangles were given.
    pub(super) fn bullet_place_ground_piece(&mut self, handle: ColliderHandle, rotation: [f64; 4], translation: [f64; 3]) {
        if let Some(side) = self.side() {
            if let Some(&body) = side.ground_pieces.get(&handle) {
                side.world.place_static(body, sw_bullet::Pose { position: translation, rotation });
            }
        }
    }

    /// A vehicle's piece, made in the shadow as `handle`: its children
    /// (boxes, slopes, discs) and the balls of its ray-cast wheels (middle,
    /// radius), from its centre of mass.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn bullet_piece(&mut self, handle: RigidBodyHandle, children: &[(Pose, SharedShape)], cores: &[([f64; 3], f64)], mass: f64, inertia: [f64; 3], fixed: bool, made: Option<Made>) {
        let making = crate::prof::zone(crate::prof::Zone::PieceCompound);
        // Made ahead of the same children and cores ([`super::PieceShapes`]),
        // or here.
        let shape = made.unwrap_or_else(|| compound(children, cores));
        // Bullet's own `btCompoundShape::calculateLocalInertia` (the box of
        // the compound's AABB at the final mass), as the original: unless
        // the compound holds what the original's has not - wheel discs and
        // cores, bodies of their own there - when ours, worked out the same
        // way without them, stands in.
        let own = cores.is_empty() && children.iter().all(|(_, c)| c.as_cylinder().is_none());
        drop(making);
        let _z = crate::prof::zone(crate::prof::Zone::PieceBody);
        self.bullet_body(handle, shape, if fixed { 0.0 } else { mass }, if own { None } else { Some(inertia) }, None, f64::from(crate::constants::get().vehicle_friction));
    }

    /// A static body without a shape, in a group nothing collides with
    /// ([`super::Space::add_anchor`]).
    pub(super) fn bullet_point_anchor(&mut self, handle: RigidBodyHandle) {
        // A small ball, so that its bounds are some (an empty compound's
        // are not); with a mask of 0 it meets nothing.
        let mut shape = Compound::new();
        shape.add_sphere(sw_bullet::Pose::at([0.0; 3]), 0.01, 0);
        self.bullet_body(handle, shape, 0.0, None, Some((1, 0)), FRICTION);
    }

    /// A ball socket's or other constraint's feedback (`sub_1400F9490`)
    /// and what it last applied (`c+80` from `sub_1400F44D0`).
    pub(super) fn bullet_feedback(&mut self, id: ImpulseJointHandle, on: bool) {
        let Some(side) = self.side() else { return };
        if let Some(j) = side.joints.get(&id) {
            let joint = j.joint;
            side.world.set_feedback(joint, on);
        }
    }

    pub(super) fn bullet_applied_impulse(&self, id: ImpulseJointHandle) -> Option<f64> {
        let side = self.bullet.as_deref()?;
        side.world.applied_impulse(side.joints.get(&id)?.joint)
    }

    /// A part's body, made in the shadow as `handle`.
    pub(super) fn bullet_part(&mut self, handle: RigidBodyHandle, part: &Part) {
        let mut shape = Compound::new();
        let turned = |axes: &[[f64; 3]; 3]| {
            let [x, y, z] = (*axes).map(Vector::from);
            let r = Rotation::from_mat3(&Matrix::from_cols(x, y, z)).normalize();
            [r.x, r.y, r.z, r.w]
        };
        match &part.shape {
            // Made below as a sphere of its own.
            Shape::Ball { .. } => {}
            Shape::Box { half, axes } => shape.add_box(sw_bullet::Pose { position: [0.0; 3], rotation: turned(axes) }, *half, 0),
            Shape::Boxes(boxes) => {
                for (at, half, axes) in boxes {
                    shape.add_box(sw_bullet::Pose { position: *at, rotation: turned(axes) }, *half, 0);
                }
            }
            Shape::Balls(balls) => {
                for (at, radius) in balls {
                    shape.add_sphere(sw_bullet::Pose::at(*at), *radius, 0);
                }
            }
        }
        let friction = if part.friction.is_finite() { part.friction.max(CORE_FRICTION) } else { FRICTION };
        let groups = part.groups.map(|(member, filter)| (member as i32, filter as i32));
        let mass = part.mass.max(1e-3);
        match &part.shape {
            // A ball is a body of a plain `btSphereShape` in the original
            // (`event_create_sphere` `sub_1400F5A50`, applied by
            // `sub_1400F0430`: `btSphereShape(r)` straight to the body
            // set-up `sub_1400EC950`, no compound): Bullet's inertia of it
            // (`0.4 m r^2`), and the contact breaking threshold of its
            // manifolds `0.02 * sqrt(3) r`, from the sphere itself.
            // Its mass as given, even 0 or below (a ray-cast wheel's ball
            // of a `wheel_size` that makes its radius 0 or negative,
            // `sub_1402BC300`: `20 r` kg, `0.65 r` m): the original makes
            // that body as it is, a static one or one that never turns
            // ([`sw_bullet::World::add_sphere`]).
            Shape::Ball { radius } => self.bullet_sphere(handle, *radius, part.mass, groups, friction),
            _ => self.bullet_body(handle, shape, mass, None, groups, friction),
        }
        if let Some(side) = self.side() {
            side.parts.insert(handle);
        }
    }

    fn bullet_sphere(&mut self, handle: RigidBodyHandle, radius: f64, mass: f64, groups: Option<(i32, i32)>, friction: f64) {
        let world = &mut *self.world;
        let Some(rigid) = world.bodies.get_mut(handle) else { return };
        rigid.recompute_mass_properties_from_colliders(&world.colliders);
        let pose = pose_of(rigid.position());
        let gravity = rigid.gravity_scale();
        let Some(side) = self.bullet.as_deref_mut() else { return };
        let body = side.world.add_sphere(radius, mass, pose, groups, friction, user_of(handle), false);
        side.world.set_gravity(body, [0.0, -GRAVITY * gravity, 0.0]);
        side.bodies.insert(handle, body);
    }

    fn bullet_body(&mut self, handle: RigidBodyHandle, shape: Compound, mass: f64, inertia: Option<[f64; 3]>, groups: Option<(i32, i32)>, friction: f64) {
        let world = &mut *self.world;
        let Some(rigid) = world.bodies.get_mut(handle) else { return };
        // The shadow's mass as the library would have it after a step.
        rigid.recompute_mass_properties_from_colliders(&world.colliders);
        let pose = pose_of(rigid.position());
        let gravity = rigid.gravity_scale();
        let Some(side) = self.bullet.as_deref_mut() else { return };
        let body = side.world.add_compound(shape, mass, inertia, pose, groups, friction, user_of(handle));
        side.world.set_gravity(body, [0.0, -GRAVITY * gravity, 0.0]);
        side.bodies.insert(handle, body);
    }

    /// A rope's soft body ([`Space::add_soft_rope`]): its first node held to
    /// the first body, its last to the second.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn bullet_add_rope(&mut self, id: u32, ends: [BodyId; 2], anchors: [[f64; 3]; 2], line: [[f64; 3]; 2], res: u32, mass: f64, length: f64) {
        let Some(side) = self.side() else { return };
        let (Some(&a), Some(&b)) = (side.bodies.get(&ends[0].0), side.bodies.get(&ends[1].0)) else { return };
        let held = [(0, a, anchors[0]), (res + 1, b, anchors[1])];
        let rope = side.world.add_rope(line[0], line[1], res, mass, super::parts::ROPE_DAMPING, super::parts::ROPE_ITERATIONS, &held, length);
        side.ropes.insert(id, rope);
    }

    pub(super) fn bullet_add_line(&mut self, id: u32, held: &[(u32, BodyId, [f64; 3])], line: [[f64; 3]; 2], res: u32, mass: f64, length: f64) -> bool {
        let Some(side) = self.side() else { return false };
        let held: Option<Vec<_>> = held.iter().map(|&(node, body, at)| Some((node, *side.bodies.get(&body.0)?, at))).collect();
        let Some(held) = held else { return false };
        let rope = side.world.add_rope(line[0], line[1], res, mass, 0.0, super::parts::ROPE_ITERATIONS, &held, length);
        side.ropes.insert(id, rope);
        true
    }

    pub(super) fn bullet_rope_velocity(&mut self, id: u32, node: u32, velocity: [f64; 3]) {
        let Some(side) = self.side() else { return };
        if let Some(&rope) = side.ropes.get(&id) {
            side.world.set_rope_velocity(rope, node, velocity);
        }
    }

    pub(super) fn bullet_rope_motion(&self, id: u32) -> Vec<[f64; 6]> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        side.ropes.get(&id).map_or_else(Vec::new, |&rope| side.world.rope_motion(rope))
    }

    pub(super) fn bullet_place_rope(&mut self, id: u32, nodes: &[[f64; 6]]) {
        let Some(side) = self.bullet.as_deref_mut() else { return };
        if let Some(&rope) = side.ropes.get(&id) {
            nodes.iter().enumerate().for_each(|(node, motion)| side.world.place_rope_node(rope, node as u32, *motion));
        }
    }

    pub(super) fn bullet_rope_length(&mut self, id: u32, length: f64) {
        let Some(side) = self.side() else { return };
        if let Some(&rope) = side.ropes.get(&id) {
            side.world.set_rope_length(rope, length);
        }
    }

    pub(super) fn bullet_rope_damping(&mut self, id: u32, damping: f64) {
        let Some(side) = self.side() else { return };
        if let Some(&rope) = side.ropes.get(&id) {
            side.world.set_rope_damping(rope, damping);
        }
    }

    pub(super) fn bullet_rope_force(&mut self, id: u32, node: u32, force: [f64; 3]) {
        let Some(side) = self.side() else { return };
        if let Some(&rope) = side.ropes.get(&id) {
            side.world.rope_force(rope, node, force);
        }
    }

    pub(super) fn bullet_rope_anchor_impulse(&self, id: u32, anchor: u32) -> Option<[f64; 3]> {
        let side = self.bullet.as_deref()?;
        side.world.rope_anchor_impulse(*side.ropes.get(&id)?, anchor)
    }

    pub(super) fn bullet_rope_nodes(&self, id: u32) -> Vec<[f64; 3]> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        side.ropes.get(&id).map_or_else(Vec::new, |&rope| side.world.rope_nodes(rope))
    }

    pub(super) fn bullet_remove_rope(&mut self, id: u32) {
        let Some(side) = self.side() else { return };
        if let Some(rope) = side.ropes.remove(&id) {
            side.world.remove_rope(rope);
        }
    }

    pub(super) fn bullet_forget_pairs(&mut self, bodies: &[BodyId]) {
        let Some(side) = self.side() else { return };
        let bodies: Vec<_> = bodies.iter().filter_map(|b| side.bodies.get(&b.0).copied()).collect();
        side.world.forget_pairs(&bodies);
    }

    pub(super) fn bullet_remove(&mut self, handle: RigidBodyHandle) {
        let Some(side) = self.side() else { return };
        side.parts.remove(&handle);
        let owned: Vec<(RigidBodyHandle, u32)> = side.ghosts.keys().filter(|(owner, _)| *owner == handle).copied().collect();
        for key in owned {
            if let Some(ghost) = side.ghosts.remove(&key) {
                side.ghost_records.remove(&ghost);
                side.world.remove_ghost(ghost);
            }
        }
        if let Some(body) = side.bodies.remove(&handle) {
            let gone = side.world.remove_body(body);
            if !gone.is_empty() {
                side.joints.retain(|_, j| !gone.contains(&j.joint));
                side.seats.retain(|_, j| !gone.contains(j));
            }
            side.limbs.remove(&handle);
        }
    }

    /// A vehicle's joint or a part's, made in the shadow as `id`.
    pub(super) fn bullet_joint(&mut self, id: ImpulseJointHandle, a: BodyId, b: BodyId, spec: &JointSpec) {
        let Some(side) = self.side() else { return };
        let (Some(&ba), Some(&bb)) = (side.bodies.get(&a.0), side.bodies.get(&b.0)) else { return };
        let frames = [0, 1].map(|i| Frame { origin: spec.origins[i], axes: spec.axes[i] });
        let part = side.parts.contains(&a.0) || side.parts.contains(&b.0);
        let nocollide = part || !backend::joined_collide();
        let (joint, kind) = if spec.slider {
            let Some(joint) = side.world.add_slider(ba, bb, frames, nocollide) else { return };
            if let Some([low, high]) = spec.limits {
                side.world.slider_limits(joint, [low, high], [0.0, 0.0]);
            }
            (joint, Kind::Slider)
        } else {
            let Some(joint) = side.world.add_hinge(ba, bb, frames, nocollide) else { return };
            if let Some([low, high]) = spec.limits {
                // sub_1400F9540: `setLimit(lo, hi, 0.9, 0.3, 1.0)`.
                side.world.hinge_limit(joint, low, high, 0.9, 0.3, 1.0);
            }
            (joint, Kind::Hinge)
        };
        side.joints.insert(id, Joined { joint, kind, frames });
    }

    /// A connector's bond, made in the shadow as `id` (its frames read from
    /// there).
    pub(super) fn bullet_bond(&mut self, id: ImpulseJointHandle, a: BodyId, b: BodyId, spec: &BondSpec) {
        let Some(j) = self.world.impulse_joints.get(id) else { return };
        let (f1, f2) = (j.data.local_frame1, j.data.local_frame2);
        let Some(side) = self.bullet.as_deref_mut() else { return };
        let (Some(&ba), Some(&bb)) = (side.bodies.get(&a.0), side.bodies.get(&b.0)) else { return };
        let frame = |f: &Pose, hinge: bool| {
            let r = f.rotation;
            // The library's hinge turns about X, Bullet's about Z.
            let axes = if hinge { [r * Vector::Y, r * Vector::Z, r * Vector::X] } else { [r * Vector::X, r * Vector::Y, r * Vector::Z] };
            Frame { origin: array(f.translation), axes: axes.map(array) }
        };
        let (joint, kind, frames) = match spec {
            BondSpec::Fixed { .. } | BondSpec::Weld { .. } | BondSpec::Frames { .. } => {
                let frames = [frame(&f1, false), frame(&f2, false)];
                (side.world.add_fixed(ba, bb, frames), Kind::Other, frames)
            }
            BondSpec::Ball { .. } => {
                let frames = [frame(&f1, false), frame(&f2, false)];
                (side.world.add_point(ba, bb, [frames[0].origin, frames[1].origin], false), Kind::Other, frames)
            }
            BondSpec::Hinge { .. } => {
                let frames = [frame(&f1, true), frame(&f2, true)];
                (side.world.add_hinge(ba, bb, frames, false), Kind::Hinge, frames)
            }
        };
        if let Some(joint) = joint {
            side.joints.insert(id, Joined { joint, kind, frames });
        }
    }

    /// A drill rod's body and constraints in Bullet (`super::rods`).
    pub(super) fn bullet_rod(&mut self, op: super::rods::RodOp) {
        use super::rods::{RodJoint, RodOp};
        let frame = |f: &super::rods::RodFrame| Frame { origin: f.origin, axes: f.axes };
        match op {
            RodOp::Body { handle, half, mass } => {
                let Some(rigid) = self.world.bodies.get(handle) else { return };
                let pose = pose_of(rigid.position());
                let Some(side) = self.bullet.as_deref_mut() else { return };
                let body = side.world.add_cylinder_z(half, mass, pose, Some((super::rods::GROUP, super::rods::MASK)), 0.5, user_of(handle));
                side.world.set_gravity(body, [0.0, -GRAVITY, 0.0]);
                side.bodies.insert(handle, body);
            }
            RodOp::Resize { handle, half, mass } => {
                let Some(side) = self.side() else { return };
                if let Some(&body) = side.bodies.get(&handle) {
                    side.world.set_cylinder(body, half, mass);
                    side.world.activate(body);
                }
            }
            RodOp::Groups { handle, group, mask } => {
                let Some(side) = self.side() else { return };
                if let Some(&body) = side.bodies.get(&handle) {
                    side.world.set_groups(body, group, mask);
                }
            }
            RodOp::Ignore { a, b, ignore } => {
                let Some(side) = self.side() else { return };
                if let (Some(&ba), Some(&bb)) = (side.bodies.get(&a), side.bodies.get(&b)) {
                    side.world.ignore(ba, bb, ignore);
                }
            }
            RodOp::Velocity { handle, velocity, spin } => {
                let Some(side) = self.side() else { return };
                if let Some(&body) = side.bodies.get(&handle) {
                    side.world.set_velocity(body, velocity, spin);
                    side.world.activate(body);
                }
            }
            RodOp::Pose { handle, position, rotation } => {
                let Some(side) = self.side() else { return };
                if let Some(&body) = side.bodies.get(&handle) {
                    side.world.set_pose(body, sw_bullet::Pose { position, rotation });
                    side.world.activate(body);
                }
            }
            RodOp::Joint { id, a, b, joint } => {
                let Some(side) = self.side() else { return };
                let (Some(&ba), Some(&bb)) = (side.bodies.get(&a), side.bodies.get(&b)) else { return };
                let (made, kind, frames) = match joint {
                    RodJoint::Slider { frames, limits } => {
                        let frames = [frame(&frames[0]), frame(&frames[1])];
                        // sub_1400F6FE0 with nocollide 1; sub_1400F8EF0(1, -1).
                        let made = side.world.add_slider(ba, bb, frames, true);
                        if let Some(j) = made {
                            side.world.slider_limits(j, limits, [1.0, -1.0]);
                        }
                        (made, Kind::Slider, frames)
                    }
                    RodJoint::Hinge { frames } => {
                        let frames = [frame(&frames[0]), frame(&frames[1])];
                        (side.world.add_hinge(ba, bb, frames, true), Kind::Hinge, frames)
                    }
                    RodJoint::Fixed { frames } => {
                        let frames = [frame(&frames[0]), frame(&frames[1])];
                        (side.world.add_fixed(ba, bb, frames), Kind::Other, frames)
                    }
                    RodJoint::Ball { pivots } => {
                        let frames = [Frame::at(pivots[0]), Frame::at(pivots[1])];
                        (side.world.add_point(ba, bb, pivots, false), Kind::Other, frames)
                    }
                };
                if let Some(joint) = made {
                    side.joints.insert(id, Joined { joint, kind, frames });
                }
            }
            RodOp::SliderLimits { id, linear } => {
                let Some(side) = self.side() else { return };
                if let Some(j) = side.joints.get(&id) {
                    side.world.slider_limits(j.joint, linear, [1.0, -1.0]);
                }
            }
            RodOp::Spin { id, max_force, target } => {
                let Some(side) = self.side() else { return };
                if let Some(j) = side.joints.get(&id) {
                    side.world.slider_angular_motor(j.joint, target, max_force);
                }
            }
        }
    }

    /// A character's bodies, ghosts and constraints, or their new places
    /// ([`super::characters`]).
    pub(super) fn bullet_character(&mut self, op: super::characters::CharacterOp) {
        use super::characters::*;
        let pose = |(position, rotation): ([f64; 3], [f64; 4])| sw_bullet::Pose { position, rotation };
        let Some(side) = self.bullet.as_deref_mut() else { return };
        match op {
            CharacterOp::Make { bodies, poses, still } => {
                let groups = Some((GROUP, MASK));
                let (r, standing_h, crouched_h) = (f64::from(RADIUS), f64::from(STANDING_HEIGHT), f64::from(CROUCHED_HEIGHT));
                let mass = f64::from(CAPSULE_MASS);
                // sub_1403ED840: each body made, then its angular factor and
                // friction set (friction 0 for the capsules, 10 for the foot).
                let standing = side.world.add_capsule(r, standing_h, mass, pose(poses.standing), groups, 0.5, user_of(bodies.standing.0), true);
                side.world.set_angular_factor(standing, 0.0);
                side.world.set_friction(standing, 0.0);
                let crouched = side.world.add_capsule(r, crouched_h, mass, pose(poses.crouched), groups, 0.5, user_of(bodies.crouched.0), true);
                side.world.set_angular_factor(crouched, 0.0);
                side.world.set_friction(crouched, 0.0);
                let foot = side.world.add_sphere(f64::from(FOOT_RADIUS), f64::from(FOOT_MASS), pose(poses.foot), groups, 0.5, user_of(bodies.foot.0), false);
                side.world.set_friction(foot, f64::from(FOOT_FRICTION));
                side.world.ignore(foot, crouched, true);
                // The ball socket at (0, -0.64, 0) on the standing capsule and
                // the foot's centre, the two not colliding; the fixed
                // constraint at (0, 0.45, 0) on the crouched one and the
                // standing one's centre.
                let ball = side.world.add_point(standing, foot, [[0.0, -f64::from(FOOT_DROP), 0.0], [0.0; 3]], true);
                let frames = [Frame::at([0.0, f64::from(0.45f32), 0.0]), Frame::at([0.0; 3])];
                let fixed = side.world.add_fixed(crouched, standing, frames);
                if let (Some(ball), Some(fixed)) = (ball, fixed) {
                    side.limbs.insert(bodies.standing.0, [ball, fixed]);
                }
                // The two ghosts with the entity's user data.
                let user = user_of(bodies.standing.0);
                let (gr, gh) = UPPER_GHOST;
                let upper = side.world.add_capsule_ghost(f64::from(gr), f64::from(gh), pose(poses.upper_ghost), (GHOST_GROUP, GHOST_MASK), user);
                let (gr, gh) = FOOT_GHOST;
                let lower = side.world.add_capsule_ghost(f64::from(gr), f64::from(gh), sw_bullet::Pose::at(poses.foot_ghost), (GHOST_GROUP, GHOST_MASK), user);
                // keep_still: the capsules' angular factor and spin 0 again,
                // then the collision flags of the three (sub_1403EFC20).
                // An NPC's stay dynamic: its flags are the session's to set
                // (`Space::npc_flags`).
                if still {
                    for body in [standing, crouched] {
                        side.world.set_angular_factor(body, 0.0);
                        let v = side.world.state(body).map_or([0.0; 3], |s| s.velocity);
                        side.world.set_velocity(body, v, [0.0; 3]);
                    }
                    for body in [standing, crouched, foot] {
                        side.world.set_collision_flags(body, REMOTE_FLAGS);
                    }
                }
                side.bodies.insert(bodies.standing.0, standing);
                side.bodies.insert(bodies.crouched.0, crouched);
                side.bodies.insert(bodies.foot.0, foot);
                side.ghosts.insert((bodies.standing.0, UPPER_GHOST_SLOT), upper);
                side.ghosts.insert((bodies.standing.0, FOOT_GHOST_SLOT), lower);
            }
            CharacterOp::Place { bodies, poses, stop } => {
                for (handle, at) in [(bodies.standing.0, poses.standing), (bodies.crouched.0, poses.crouched), (bodies.foot.0, poses.foot)] {
                    if let Some(&body) = side.bodies.get(&handle) {
                        side.world.set_world_transform(body, pose(at));
                    }
                }
                if let Some(&g) = side.ghosts.get(&(bodies.standing.0, UPPER_GHOST_SLOT)) {
                    side.world.set_ghost_pose(g, pose(poses.upper_ghost));
                }
                if let Some(&g) = side.ghosts.get(&(bodies.standing.0, FOOT_GHOST_SLOT)) {
                    side.world.set_ghost_pose(g, sw_bullet::Pose::at(poses.foot_ghost));
                }
                if !stop {
                    return;
                }
                // sub_1403F04F0: velocity and spin 0, standing, foot, crouched.
                for handle in [bodies.standing.0, bodies.foot.0, bodies.crouched.0] {
                    if let Some(&body) = side.bodies.get(&handle) {
                        side.world.set_velocity(body, [0.0; 3], [0.0; 3]);
                    }
                }
            }
            CharacterOp::Hitbox { stand_in, radius, height, pose: at } => {
                let ghost = side.world.add_capsule_ghost(radius, height, pose(at), (HITBOX_GROUP, HITBOX_MASK), user_of(stand_in.0));
                if let Some(old) = side.ghosts.insert((stand_in.0, HITBOX_SLOT), ghost) {
                    side.world.remove_ghost(old);
                }
            }
            CharacterOp::PlaceHitbox { stand_in, pose: at } => {
                if let Some(&g) = side.ghosts.get(&(stand_in.0, HITBOX_SLOT)) {
                    side.world.set_ghost_pose(g, pose(at));
                }
            }
            CharacterOp::RagdollBone { stand_in, make, radius, height, made_at, pose: at, velocity } => {
                // sub_1403EEF40: made at the entity unturned, a character's
                // never put to sleep (the capsule maker's a9, as the
                // standing capsule's), then the events in its order.
                let body = side.world.add_capsule(radius, height, f64::from(make.mass), sw_bullet::Pose::at(made_at), make.groups, 0.5, user_of(stand_in.0), make.wakeful);
                side.world.set_world_transform(body, pose(at));
                side.world.set_damping(body, f64::from(make.damping.0), f64::from(make.damping.1));
                side.world.set_idle(body, f64::from(RAGDOLL_IDLE));
                side.world.set_sleeping_thresholds(body, f64::from(RAGDOLL_SLEEP.0), f64::from(RAGDOLL_SLEEP.1));
                let spin = side.world.state(body).map_or([0.0; 3], |s| s.spin);
                side.world.set_velocity(body, velocity, spin);
                side.world.activate(body);
                if let Some(old) = side.bodies.insert(stand_in.0, body) {
                    side.world.remove_body(old);
                }
            }
            CharacterOp::RagdollJoint { parent, child, frames, swing, twist } => {
                let (Some(&a), Some(&b)) = (side.bodies.get(&parent.0), side.bodies.get(&child.0)) else { return };
                let frame = |m: &Mat64| Frame { origin: [m[12], m[13], m[14]], axes: [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]] };
                let Some(joint) = side.world.add_cone_twist(a, b, [frame(&frames[0]), frame(&frames[1])]) else { return };
                side.world.cone_twist_limit(joint, swing, swing, twist, f64::from(RAGDOLL_SOFTNESS), f64::from(RAGDOLL_BIAS), 1.0);
                side.world.cone_twist_damping(joint, f64::from(RAGDOLL_JOINT_DAMPING));
            }
            CharacterOp::Apart { a, b } => {
                if let (Some(&a), Some(&b)) = (side.bodies.get(&a.0), side.bodies.get(&b.0)) {
                    side.world.ignore(a, b, true);
                }
            }
            CharacterOp::RagdollForce { stand_in, force } => {
                if let Some(&body) = side.bodies.get(&stand_in.0) {
                    side.world.apply_force(body, force, [0.0; 3]);
                }
            }
            CharacterOp::PlaceRagdollBone { stand_in, pose: at } => {
                if let Some(&body) = side.bodies.get(&stand_in.0) {
                    side.world.set_world_transform(body, pose(at));
                }
            }
            CharacterOp::Seat { bodies, on } => {
                let found = [bodies.standing, bodies.crouched, bodies.foot].map(|b| side.bodies.get(&b.0).copied());
                let [Some(standing), Some(crouched), Some(foot)] = found else { return };
                // sub_140449740, in its order: the masses, the flags, the
                // angular factors, then (after the mover) the constraint.
                side.world.set_mass(standing, f64::from(SEATED_MASS));
                side.world.set_mass(crouched, f64::from(SEATED_OTHER_MASS));
                side.world.set_mass(foot, f64::from(SEATED_OTHER_MASS));
                for body in [standing, crouched, foot] {
                    side.world.set_collision_flags(body, SEATED_FLAGS);
                }
                side.world.set_angular_factor(standing, 1.0);
                side.world.set_angular_factor(crouched, 1.0);
                if let Some(old) = side.seats.remove(&bodies.standing.0) {
                    side.world.remove_joint(old);
                }
                if let Some((vehicle, frame)) = on.and_then(|(on, frame)| Some((*side.bodies.get(&on.0)?, frame))) {
                    let a = Frame { origin: [frame[12], frame[13], frame[14]], axes: [[frame[0], frame[1], frame[2]], [frame[4], frame[5], frame[6]], [frame[8], frame[9], frame[10]]] };
                    if let Some(joint) = side.world.add_fixed(vehicle, standing, [a, Frame::at([0.0; 3])]) {
                        side.seats.insert(bodies.standing.0, joint);
                    }
                }
                // sub_1403F04F0: velocities and spins 0 on the three.
                for body in [standing, foot, crouched] {
                    side.world.set_velocity(body, [0.0; 3], [0.0; 3]);
                }
            }
            CharacterOp::Unseat { bodies } => {
                if let Some(joint) = side.seats.remove(&bodies.standing.0) {
                    side.world.remove_joint(joint);
                }
                let found = [bodies.standing, bodies.crouched, bodies.foot].map(|b| side.bodies.get(&b.0).copied());
                let [Some(standing), Some(crouched), Some(foot)] = found else { return };
                // sub_1403ED700(.., 1): 12.5, 12.5, 25; then, a remote
                // player's, +1448 = 1: angular factor and spin 0, flags 6.
                side.world.set_mass(standing, f64::from(CAPSULE_MASS));
                side.world.set_mass(crouched, f64::from(CAPSULE_MASS));
                side.world.set_mass(foot, f64::from(FOOT_MASS));
                Self::hold_still(side, [standing, crouched, foot]);
            }
            CharacterOp::Still { bodies } => {
                let found = [bodies.standing, bodies.crouched, bodies.foot].map(|b| side.bodies.get(&b.0).copied());
                let [Some(standing), Some(crouched), Some(foot)] = found else { return };
                Self::hold_still(side, [standing, crouched, foot]);
            }
            CharacterOp::Npc(op) => Self::npc_op(side, op),
            CharacterOp::Ghosts { bodies, upper, foot } => {
                if let Some(&g) = side.ghosts.get(&(bodies.standing.0, UPPER_GHOST_SLOT)) {
                    side.world.set_ghost_pose(g, pose(upper));
                }
                if let Some(&g) = side.ghosts.get(&(bodies.standing.0, FOOT_GHOST_SLOT)) {
                    side.world.set_ghost_pose(g, sw_bullet::Pose::at(foot));
                }
            }
            CharacterOp::Water { bodies, force, spin_damping } => {
                let Some(&standing) = side.bodies.get(&bodies.standing.0) else { return };
                if force != [0.0; 3] {
                    side.world.apply_force(standing, force, [0.0; 3]);
                    side.world.activate(standing);
                }
                side.world.set_damping(standing, 0.0, spin_damping);
            }
        }
    }

    /// `+1448 = 1` and `sub_1403EFC20`: the two capsules' angular factor
    /// and spin 0, the three bodies' flags 6.
    fn hold_still(side: &mut Side, [standing, crouched, foot]: [sw_bullet::Body; 3]) {
        use super::characters::REMOTE_FLAGS;
        Self::upright(side, [standing, crouched]);
        for body in [standing, crouched, foot] {
            side.world.set_collision_flags(body, REMOTE_FLAGS);
        }
    }

    /// What an NPC's bodies are asked ([`super::npcs`]).
    #[allow(clippy::too_many_lines)]
    fn npc_op(side: &mut Side, op: super::npcs::NpcOp) {
        use super::characters::*;
        use super::npcs::{Form, NpcOp};
        let three = |side: &Side, b: CharacterBodies| {
            let [a, c, f] = [b.standing, b.crouched, b.foot].map(|b| side.bodies.get(&b.0).copied());
            Some([a?, c?, f?])
        };
        match op {
            NpcOp::Flags { bodies, flags } => {
                let Some(three) = three(side, bodies) else { return };
                for (body, flags) in three.into_iter().zip(flags) {
                    side.world.set_collision_flags(body, flags);
                }
            }
            NpcOp::Masses { bodies, masses } => {
                let Some(three) = three(side, bodies) else { return };
                for (body, mass) in three.into_iter().zip(masses) {
                    side.world.set_mass(body, mass);
                }
            }
            NpcOp::HoldUpright { bodies } => {
                let Some([standing, crouched, _]) = three(side, bodies) else { return };
                Self::upright(side, [standing, crouched]);
            }
            NpcOp::Velocity { body, velocity } => {
                let Some(&body) = side.bodies.get(&body.0) else { return };
                let spin = side.world.state(body).map_or([0.0; 3], |s| s.spin);
                side.world.set_velocity(body, velocity, spin);
            }
            NpcOp::Spin { body, spin, factor } => {
                let Some(&body) = side.bodies.get(&body.0) else { return };
                let velocity = side.world.state(body).map_or([0.0; 3], |s| s.velocity);
                side.world.set_velocity(body, velocity, spin);
                side.world.set_angular_factor(body, factor);
                side.world.activate(body);
            }
            NpcOp::Damping { body, linear, angular } => {
                if let Some(&body) = side.bodies.get(&body.0) {
                    side.world.set_damping(body, linear, angular);
                }
            }
            NpcOp::Limbs { bodies, crouched, foot } => {
                let Some(&[ball, fixed]) = side.limbs.get(&bodies.standing.0) else { return };
                side.world.fixed_frames(fixed, [Frame::at([0.0, crouched, 0.0]), Frame::at([0.0; 3])]);
                side.world.point_pivot(ball, [0.0, foot, 0.0]);
            }
            NpcOp::Unseat { bodies } => {
                if let Some(joint) = side.seats.remove(&bodies.standing.0) {
                    side.world.remove_joint(joint);
                }
                let Some([standing, crouched, foot]) = three(side, bodies) else { return };
                side.world.set_mass(standing, f64::from(CAPSULE_MASS));
                side.world.set_mass(crouched, f64::from(CAPSULE_MASS));
                side.world.set_mass(foot, f64::from(FOOT_MASS));
                Self::upright(side, [standing, crouched]);
            }
            NpcOp::Force { body, force } => {
                if let Some(&body) = side.bodies.get(&body.0) {
                    side.world.apply_force(body, force, [0.0; 3]);
                }
            }
            NpcOp::Carry { bodies, by } => {
                if let Some(old) = side.seats.remove(&bodies.standing.0) {
                    side.world.remove_joint(old);
                }
                let (Some(&carrier), Some(&carried)) = (side.bodies.get(&by.standing.0), side.bodies.get(&bodies.standing.0)) else { return };
                if let Some(joint) = side.world.add_fixed(carrier, carried, [Frame::at([0.0; 3]), Frame::at([0.0; 3])]) {
                    side.seats.insert(bodies.standing.0, joint);
                }
            }
            NpcOp::HoldAhead { bodies, ahead } => {
                if let Some(&joint) = side.seats.get(&bodies.standing.0) {
                    side.world.fixed_frames(joint, [Frame::at(ahead), Frame::at([0.0; 3])]);
                }
            }
            NpcOp::PutDown { bodies } => {
                if let Some(joint) = side.seats.remove(&bodies.standing.0) {
                    side.world.remove_joint(joint);
                }
            }
            NpcOp::Animal { stand_in, form, mass, groups, position, rotation } => {
                let (at, user) = (sw_bullet::Pose::at(position), user_of(stand_in.0));
                let body = match form {
                    Form::Capsule { radius, length } => side.world.add_capsule(radius, length, mass, at, groups, 0.5, user, false),
                    Form::Box { half } => side.world.add_box(half, mass, at, groups, 0.5, user),
                };
                side.world.set_world_transform(body, sw_bullet::Pose { position, rotation });
                if let Some(old) = side.bodies.insert(stand_in.0, body) {
                    side.world.remove_body(old);
                }
            }
            NpcOp::Creature { bodies, build, position, rotation } => {
                let groups = Some((CREATURE_GROUP, CREATURE_MASK));
                let at = sw_bullet::Pose { position, rotation };
                let (radius, length, mass) = (f64::from(build.radius), f64::from(build.length), f64::from(build.mass));
                let user = user_of(bodies.trunk.0);
                let trunk = if build.lies {
                    side.world.add_capsule_z(radius, length, mass, at, groups, 0.5, user)
                } else {
                    side.world.add_capsule(radius, length, mass, at, groups, 0.5, user, false)
                };
                side.world.set_angular_factor_axes(trunk, [0.0, 1.0, 0.0]);
                side.world.set_damping(trunk, 0.1, 0.95);
                let feet = bodies.feet.map(|foot| {
                    let ball = side.world.add_sphere(f64::from(build.radius - build.radius * 0.05), f64::from(build.mass * 0.1), at, groups, 2.5, user_of(foot.0), false);
                    side.bodies.insert(foot.0, ball);
                    ball
                });
                side.bodies.insert(bodies.trunk.0, trunk);
                for (ball, end) in feet.into_iter().zip([-1.0, 1.0]) {
                    let hip = [0.0, -f64::from(build.under), end * f64::from(build.apart)];
                    side.world.add_point(trunk, ball, [hip, [0.0; 3]], true);
                }
                side.world.ignore(feet[0], feet[1], true);
                // What tells whether it stands: a trunk somewhat smaller,
                // under it. A capsule along Z is one along Y turned over.
                let (r, h) = (f64::from(build.radius - 0.03), f64::from(build.length - 0.050_000_001));
                let ghost = side.world.add_capsule_ghost(r, h, ghost_pose(position, rotation, build.lies), (CREATURE_GHOST_GROUP, CREATURE_MASK), user);
                for body in [trunk, feet[0], feet[1]] {
                    side.world.ghost_ignores(ghost, body, true);
                }
                side.ghosts.insert((bodies.trunk.0, super::characters::FOOT_GHOST_SLOT), ghost);
            }
            NpcOp::TurnBy { body, spin, factor } => {
                let Some(&body) = side.bodies.get(&body.0) else { return };
                let velocity = side.world.state(body).map_or([0.0; 3], |s| s.velocity);
                side.world.set_angular_factor_axes(body, factor);
                side.world.set_velocity(body, velocity, spin);
            }
            NpcOp::Slacken { bodies, flags, masses } => {
                for (body, mass) in [bodies.trunk, bodies.feet[0], bodies.feet[1]].into_iter().zip(masses) {
                    let Some(&body) = side.bodies.get(&body.0) else { continue };
                    let velocity = side.world.state(body).map_or([0.0; 3], |s| s.velocity);
                    side.world.set_angular_factor(body, 0.0);
                    side.world.set_velocity(body, velocity, [0.0; 3]);
                    side.world.set_collision_flags(body, flags);
                    side.world.set_mass(body, mass);
                }
            }
            NpcOp::Place { body, position, rotation } => {
                if let Some(&body) = side.bodies.get(&body.0) {
                    side.world.set_world_transform(body, sw_bullet::Pose { position, rotation });
                    side.world.activate(body);
                }
            }
            NpcOp::ForceAt { body, force, at } => {
                if let Some(&body) = side.bodies.get(&body.0) {
                    side.world.apply_force_at(body, force, at);
                }
            }
            NpcOp::Tie { body, to, frames } => {
                if let Some(old) = side.seats.remove(&body.0) {
                    side.world.remove_joint(old);
                }
                let (Some(&a), Some(&b)) = (side.bodies.get(&body.0), side.bodies.get(&to.0)) else { return };
                let frames = frames.map(|m| Frame { origin: [m[12], m[13], m[14]], axes: [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]] });
                if let Some(joint) = side.world.add_fixed(a, b, frames) {
                    side.seats.insert(body.0, joint);
                }
            }
            NpcOp::Hang { body, on, pivots } => {
                if let Some(old) = side.seats.remove(&body.0) {
                    side.world.remove_joint(old);
                }
                let (Some(&a), Some(&b)) = (side.bodies.get(&on.0), side.bodies.get(&body.0)) else { return };
                if let Some(joint) = side.world.add_point(a, b, pivots, true) {
                    side.seats.insert(body.0, joint);
                }
            }
            NpcOp::Untie { body } => {
                if let Some(joint) = side.seats.remove(&body.0) {
                    side.world.remove_joint(joint);
                }
            }
            NpcOp::GhostIgnores { trunk, body, on } => {
                let ghost = side.ghosts.get(&(trunk.0, super::characters::FOOT_GHOST_SLOT)).copied();
                if let (Some(ghost), Some(&body)) = (ghost, side.bodies.get(&body.0)) {
                    side.world.ghost_ignores(ghost, body, on);
                }
            }
            NpcOp::Still { body } => {
                if let Some(&body) = side.bodies.get(&body.0) {
                    side.world.set_collision_flags(body, super::characters::REMOTE_FLAGS);
                }
            }
            NpcOp::Rouse { body } => {
                if let Some(&body) = side.bodies.get(&body.0) {
                    side.world.activate(body);
                }
            }
        }
    }

    /// Two capsules' angular factor and spin 0.
    fn upright(side: &mut Side, capsules: [sw_bullet::Body; 2]) {
        for body in capsules {
            side.world.set_angular_factor(body, 0.0);
            let v = side.world.state(body).map_or([0.0; 3], |s| s.velocity);
            side.world.set_velocity(body, v, [0.0; 3]);
        }
    }

    /// Whether a seat's constraint holds a character.
    pub(super) fn bullet_seat_holds(&self, body: super::BodyId) -> bool {
        self.bullet.as_deref().is_some_and(|side| side.seats.contains_key(&body.0))
    }

    /// The two ghosts of a character to their places.
    pub(super) fn bullet_npc_ghosts(&mut self, bodies: super::characters::CharacterBodies, upper: ([f64; 3], [f64; 4]), foot: [f64; 3]) {
        use super::characters::{FOOT_GHOST_SLOT, UPPER_GHOST_SLOT};
        let Some(side) = self.bullet.as_deref_mut() else { return };
        if let Some(&g) = side.ghosts.get(&(bodies.standing.0, UPPER_GHOST_SLOT)) {
            side.world.set_ghost_pose(g, sw_bullet::Pose { position: upper.0, rotation: upper.1 });
        }
        if let Some(&g) = side.ghosts.get(&(bodies.standing.0, FOOT_GHOST_SLOT)) {
            side.world.set_ghost_pose(g, sw_bullet::Pose::at(foot));
        }
    }

    /// The ghost under a creature's trunk to a place.
    pub(super) fn bullet_creature_ghost(&mut self, trunk: BodyId, position: [f64; 3], turn: [f64; 4], lies: bool) {
        let Some(side) = self.bullet.as_deref_mut() else { return };
        if let Some(&g) = side.ghosts.get(&(trunk.0, super::characters::FOOT_GHOST_SLOT)) {
            side.world.set_ghost_pose(g, ghost_pose(position, turn, lies));
        }
    }

    /// A character's body as Bullet left it.
    pub(super) fn bullet_npc_body(&self, body: BodyId) -> Option<super::npcs::NpcBody> {
        let side = self.bullet.as_deref()?;
        let s = side.world.state(*side.bodies.get(&body.0)?)?;
        Some(super::npcs::NpcBody { position: s.position, turn: s.rotation, velocity: s.velocity, spin: s.spin })
    }

    /// A body's place, turn and velocity as Bullet left them.
    pub(super) fn bullet_body_pose(&self, body: BodyId) -> Option<([f64; 3], [f64; 4], [f64; 3])> {
        let side = self.bullet.as_deref()?;
        let state = side.world.state(*side.bodies.get(&body.0)?)?;
        Some((state.position, state.rotation, state.velocity))
    }

    /// A loose object's body ([`super::movables`]).
    pub(super) fn bullet_movable(&mut self, op: super::movables::MovableOp) {
        use super::movables::MovableOp;
        match op {
            MovableOp::Body { handle, half, mass, groups, ccd } => {
                let Some(rigid) = self.world.bodies.get(handle) else { return };
                let pose = pose_of(rigid.position());
                let Some(side) = self.bullet.as_deref_mut() else { return };
                let body = side.world.add_box(half, mass, pose, Some(groups), 0.5, user_of(handle));
                side.world.set_gravity(body, [0.0, -GRAVITY, 0.0]);
                if let Some(radius) = ccd {
                    side.world.set_ccd(body, f64::from(crate::movable::CCD_THRESHOLD), radius);
                }
                side.bodies.insert(handle, body);
            }
            MovableOp::Velocity { handle, velocity } => {
                let Some(side) = self.side() else { return };
                if let Some(&body) = side.bodies.get(&handle) {
                    side.world.activate(body);
                    side.world.set_velocity(body, velocity, [0.0; 3]);
                }
            }
            MovableOp::Flags { handle, flags } => {
                let Some(side) = self.side() else { return };
                if let Some(&body) = side.bodies.get(&handle) {
                    side.world.set_collision_flags(body, flags);
                }
            }
        }
    }

    /// The trees' bodies ([`super::trees`]).
    pub(super) fn bullet_trees(&mut self, op: super::trees::TreeOp) {
        use super::trees::TreeOp;
        if let TreeOp::Trunk { handle, half, up, mass } = op {
            let mut shape = Compound::new();
            shape.add_box(sw_bullet::Pose::at([0.0, up, 0.0]), half, 0);
            self.bullet_body(handle, shape, mass, None, None, 0.5);
            return;
        }
        let Some(side) = self.side() else { return };
        match op {
            TreeOp::Leans(leans) => side.world.set_tree_leans(leans),
            TreeOp::Add { cell, at, trees } => side.world.add_trees(cell, at, trees),
            TreeOp::Remove { cell } => side.world.remove_trees(cell),
            TreeOp::Fell { cell, tree } => side.world.remove_tree(cell, tree),
            TreeOp::Trunk { .. } => {}
        }
    }

    pub(super) fn bullet_trees_felled(&self) -> Vec<(u32, u32)> {
        self.bullet.as_deref().map_or_else(Vec::new, |side| side.world.trees_felled())
    }

    pub(super) fn bullet_tree_bodies(&self) -> usize {
        self.bullet.as_deref().map_or(0, |side| side.world.tree_bodies())
    }

    pub(super) fn bullet_owner(&mut self, body: BodyId, owner: u32) {
        let Some(side) = self.bullet.as_deref_mut() else { return };
        if let Some(&body) = side.bodies.get(&body.0) {
            side.world.set_owner(body, owner);
        }
    }

    pub(super) fn bullet_owned_by(&self, body: BodyId) -> u32 {
        self.bullet.as_deref().and_then(|side| Some(side.world.owner(*side.bodies.get(&body.0)?))).unwrap_or(0)
    }

    pub(super) fn bullet_wide_bounds(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        let side = self.bullet.as_deref()?;
        side.world.wide_aabb(*side.bodies.get(&body.0)?)
    }

    /// A body's place and velocity as Bullet holds them.
    pub(super) fn bullet_body_state(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        let side = self.bullet.as_deref()?;
        let state = side.world.state(*side.bodies.get(&body.0)?)?;
        Some((state.position, state.velocity))
    }

    /// The scene's box at the origin ([`Space::world_anchor`]): static.
    pub(super) fn bullet_anchor(&mut self, handle: RigidBodyHandle) {
        let mut shape = Compound::new();
        shape.add_box(sw_bullet::Pose::IDENTITY, [0.5; 3], 0);
        self.bullet_body(handle, shape, 0.0, None, Some((2, 125)), FRICTION);
    }

    /// A slider's motor with the force as the original gives it, sign and
    /// all ([`Space::drive_slider`]).
    pub(super) fn bullet_drive_signed(&mut self, id: ImpulseJointHandle, on: bool, force: f64, target: f64) {
        let Some(side) = self.side() else { return };
        let Some(j) = side.joints.get(&id) else { return };
        if let Kind::Slider = j.kind {
            side.world.slider_motor(j.joint, on, target, force);
        }
    }

    pub(super) fn bullet_remove_joint(&mut self, id: ImpulseJointHandle) {
        let Some(side) = self.side() else { return };
        if let Some(j) = side.joints.remove(&id) {
            side.world.remove_joint(j.joint);
        }
    }

    /// A motor's command in the original's units and sense.
    pub(super) fn bullet_drive(&mut self, id: ImpulseJointHandle, on: bool, strength: f64, target: f64) {
        let Some(side) = self.side() else { return };
        let Some(j) = side.joints.get(&id) else { return };
        let on = on && strength.is_finite() && target.is_finite();
        let (strength, target) = if on { (strength.max(0.0), target) } else { (0.0, 0.0) };
        match j.kind {
            Kind::Hinge => side.world.hinge_motor(j.joint, on, target, strength),
            Kind::Slider => side.world.slider_motor(j.joint, on, target, strength),
            Kind::Other => {}
        }
    }

    /// A hinge's frame on its first body turned (a wheel's steering).
    pub(super) fn bullet_turn(&mut self, id: ImpulseJointHandle, axes: [[f64; 3]; 3]) {
        let Some(side) = self.side() else { return };
        let Some(j) = side.joints.get_mut(&id) else { return };
        j.frames[0].axes = axes;
        let frames = j.frames;
        match j.kind {
            Kind::Hinge => side.world.hinge_frames(j.joint, frames),
            Kind::Slider => side.world.slider_frames(j.joint, frames),
            Kind::Other => {}
        }
    }

    /// Where a joint is as Bullet reads it back: the hinge's angle
    /// (`getHingeAngle`), the slider's `m_linPos`.
    pub(super) fn bullet_joint_position(&self, id: ImpulseJointHandle) -> Option<f64> {
        let side = self.bullet.as_deref()?;
        let j = side.joints.get(&id)?;
        match j.kind {
            Kind::Hinge => side.world.hinge_angle(j.joint),
            Kind::Slider => side.world.slider_position(j.joint),
            Kind::Other => None,
        }
    }

    /// A body's mass and the diagonal of its inertia as Bullet holds them
    /// (diagnostics).
    pub(super) fn bullet_mass(&self, body: BodyId) -> Option<(f64, [f64; 3])> {
        let side = self.bullet.as_deref()?;
        side.world.mass(*side.bodies.get(&body.0)?)
    }

    /// [`Space::cast_ray_past`] in Bullet's world.
    pub(super) fn bullet_ray(&self, from: [f64; 3], direction: [f64; 3], length: f64, skip: &[BodyId]) -> Option<RayHit> {
        let side = self.bullet.as_deref()?;
        let (start, along) = (Vector::from(from), Vector::from(direction));
        let size = along.length();
        if !(size > 0.0 && size.is_finite() && length > 0.0 && start.is_finite()) {
            return None;
        }
        let end = start + along / size * length;
        let skipped: Vec<sw_bullet::Body> = skip.iter().filter_map(|b| side.bodies.get(&b.0).copied()).collect();
        let hit = side.world.ray(from, array(end), &skipped, TAG_CORE)?;
        Some(RayHit { distance: hit.fraction * length, normal: hit.normal, body: handle_of(hit.user).map(BodyId) })
    }

    pub(super) fn bullet_ray_all(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<super::AllHit> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        side.world.ray_all(from, to, group, mask).into_iter().map(|h| all_hit(side, h)).collect()
    }

    pub(super) fn bullet_ray_solid(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<super::AllHit> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        side.world.ray_solid(from, to, group, mask).into_iter().map(|h| all_hit(side, h)).collect()
    }

    /// The object of the ground beside each hit ([`Space::pad_ray`]). A
    /// wheel's ghost is no hit: it is no rigid body (0x140316F40: `+184`).
    pub(super) fn bullet_pad_ray(&self, from: [f64; 3], to: [f64; 3], group: i32, mask: i32) -> Vec<(super::AllHit, Option<super::GroundObject>)> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        let hits = side.world.ray_all(from, to, group, mask);
        hits.into_iter()
            .filter(|h| h.ghost.is_none())
            .map(|h| {
                let hit = super::AllHit { body: handle_of(h.user).map(BodyId), ground: is_ground(h.user), child: h.child, fraction: h.fraction, point: h.point, normal: h.normal };
                (hit, side.ground_object(h.user))
            })
            .collect()
    }

    pub(super) fn bullet_sphere_overlaps(&mut self, centre: [f64; 3], radius: f64, group: i32, mask: i32) -> Vec<Option<BodyId>> {
        let Some(side) = self.bullet.as_deref_mut() else { return Vec::new() };
        side.world.sphere_overlaps(centre, radius, group, mask).into_iter().map(|user| handle_of(user).map(BodyId)).collect()
    }

    pub(super) fn bullet_bounds(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        let side = self.bullet.as_deref()?;
        side.world.aabb(*side.bodies.get(&body.0)?, TAG_CORE)
    }

    /// [`Space::reaches`] under Bullet.
    pub(super) fn bullet_reaches(&self, body: BodyId, below: f64, above: f64) -> Option<(bool, bool)> {
        let side = self.bullet.as_deref()?;
        side.world.reaches(*side.bodies.get(&body.0)?, TAG_CORE, below, above)
    }

    /// For prints: each contact point of a body under Bullet - the point on
    /// the body, world; the compound child of the body and of the other
    /// side (the triangle for a mesh); whether the other side is ground;
    /// the impulse of the last sub-step, N s; the contact's normal, turned
    /// to push this body.
    pub fn bullet_contact_points(&self, body: BodyId) -> Vec<([f64; 3], i32, i32, bool, f64, [f64; 3])> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        let user = user_of(body.0);
        side.world
            .contacts()
            .into_iter()
            .filter_map(|c| {
                let which = if c.users[0] == user { 0 } else if c.users[1] == user { 1 } else { return None };
                // The normal as it pushes this body.
                let sign = if which == 0 { 1.0 } else { -1.0 };
                Some((c.points[which], c.children[which], c.children[1 - which], is_ground(c.users[1 - which]), c.impulse, c.normal.map(|n| n * sign)))
            })
            .collect()
    }

    /// [`Space::touching`] from Bullet's manifolds: per kind of child (core
    /// or not) and per thing touched, the impulse this body gave it in the
    /// last sub-step (N s), and the deepest point.
    pub(super) fn bullet_motor_state(&self, id: ImpulseJointHandle) -> Option<[f64; 7]> {
        let side = self.bullet.as_deref()?;
        side.world.hinge_motor_state(side.joints.get(&id)?.joint)
    }

    pub(super) fn bullet_contact_sum(&self, body: BodyId) -> Option<([f64; 3], [f64; 3])> {
        let side = self.bullet.as_deref()?;
        let user = user_of(body.0);
        side.world.contact_sums().into_iter().find(|s| s.0 == user).map(|s| (s.1, s.2))
    }

    pub(super) fn bullet_contact_forces(&self, body: BodyId) -> Vec<([f64; 3], [f64; 3], Option<BodyId>)> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        let user = user_of(body.0);
        let mut out = Vec::new();
        for c in side.world.contacts() {
            let which = match c.users {
                [u, _] if u == user => 0,
                [_, u] if u == user => 1,
                _ => continue,
            };
            // On the first object: the normal impulse along the normal
            // (from the second to the first), the friction as given.
            let sign = if which == 0 { 1.0 } else { -1.0 };
            let on = [0, 1, 2].map(|i| (c.normal[i] * c.impulse + c.friction[i]) * sign);
            out.push((c.points[which], on, handle_of(c.users[1 - which]).map(BodyId)));
        }
        out
    }

    pub(super) fn bullet_touching(&self, body: BodyId) -> Vec<(bool, bool, [f64; 3], [f64; 3])> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        let Some(&me) = side.bodies.get(&body.0) else { return Vec::new() };
        let user = user_of(body.0);
        let mut found: Vec<((bool, u64), [f64; 3], f64, [f64; 3])> = Vec::new();
        for c in side.world.contacts() {
            let which = match c.users {
                [u, _] if u == user => 0,
                [_, u] if u == user => 1,
                _ => continue,
            };
            let core = side.world.child(me, c.children[which].max(0) as usize).is_some_and(|child| child.tag == TAG_CORE);
            // All the ground as one.
            let other = if is_ground(c.users[1 - which]) { GROUND } else { c.users[1 - which] };
            // Bullet's normal points from the second object to the first,
            // and pushes the first along it.
            let sign = if which == 0 { -1.0 } else { 1.0 };
            let given = c.normal.map(|n| n * c.impulse * sign);
            match found.iter_mut().find(|f| f.0 == (core, other)) {
                Some(f) => {
                    f.1 = [0, 1, 2].map(|i| f.1[i] + given[i]);
                    if c.distance < f.2 {
                        f.2 = c.distance;
                        f.3 = c.local[which];
                    }
                }
                None => found.push(((core, other), given, c.distance, c.local[which])),
            }
        }
        found.into_iter().map(|((core, other), i, _, at)| (core, other != GROUND, i, at)).collect()
    }

    /// [`Space::hard_contacts`] from Bullet's internal tick callback.
    pub(super) fn bullet_hard_contacts(&self) -> Vec<super::HardContact> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        let body = |user: u64| handle_of(user).filter(|h| side.bodies.contains_key(h)).map(BodyId);
        side.world
            .hard_contacts()
            .into_iter()
            .map(|h| super::HardContact {
                bodies: [body(h.users[0]), body(h.users[1])],
                step: h.step,
                impulse: h.impulse,
                local: h.local,
                inverse_mass: h.inverse_mass,
            })
            .collect()
    }

    /// [`Space::overlaps`] from Bullet's manifolds.
    pub(super) fn bullet_overlaps(&self) -> Vec<Overlap> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        let mut found: Vec<Overlap> = Vec::new();
        for c in side.world.contacts() {
            if c.distance >= 0.0 {
                continue;
            }
            let (Some(h1), Some(h2)) = (handle_of(c.users[0]), handle_of(c.users[1])) else { continue };
            let part = |h: RigidBodyHandle, index: i32| {
                let child = side.bodies.get(&h).and_then(|b| side.world.child(*b, index.max(0) as usize));
                child.map_or((false, [f64::NAN; 3]), |c| (c.kind == sw_bullet::ChildKind::Hull, c.pose.position))
            };
            let (s1, a1) = part(h1, c.children[0]);
            let (s2, a2) = part(h2, c.children[1]);
            let bodies = [BodyId(h1), BodyId(h2)];
            match found.iter_mut().find(|o| o.bodies == bodies && o.parts == [a1, a2]) {
                Some(o) => o.depth = o.depth.max(-c.distance),
                None => found.push(Overlap { bodies, depth: -c.distance, sloped: [s1, s2], parts: [a1, a2] }),
            }
        }
        found.sort_by(|a, b| b.depth.total_cmp(&a.depth));
        found
    }

    /// The first half of Bullet's step: what the shadow bodies were
    /// given goes to Bullet, and Bullet starts its step on the space's step
    /// thread (the original's end of the scene tick, `physics_overview.md`
    /// 1.4 (c)); there, once stepped, where it left the bodies is put into
    /// the shadow bodies (`sub_1400F44D0`). Until that has landed, the
    /// tick's thread waits at its first touch of either ([`super::flight`]).
    pub(super) fn bullet_launch(&mut self) {
        self.bullet_send();
        let Some(side) = self.bullet.as_deref_mut() else { return };
        // The narrow phase on as many threads as the water and the air on
        // the bodies (`--physics-threads`): the same results.
        side.world.set_collision_threads(crate::workers::threads());
        // The shadow bodies Bullet's step comes back to, in the order the
        // tick's thread walked them.
        let bodies: Vec<(RigidBodyHandle, sw_bullet::Body)> = side.bodies.iter().map(|(h, b)| (*h, *b)).collect();
        let (bullet, shadow) = (Sent(side.world.as_ptr()), Sent(self.world.as_ptr()));
        let job = Box::new(move || {
            let (bullet, shadow) = (bullet, shadow);
            // SAFETY: both are behind `Held`s of this flight: the tick's
            // thread does not reach them until the job has landed.
            let (world, shadow) = unsafe { (&mut *bullet.0, &mut *shadow.0) };
            let started = std::time::Instant::now();
            world.step();
            let took = started.elapsed();
            take_back(world, shadow, &bodies);
            took
        });
        // SAFETY: see above.
        unsafe { self.world.flight().launch(job) };
    }

    /// Whether a step of Bullet is in the air.
    pub(super) fn bullet_running(&self) -> bool {
        self.bullet.is_some() && self.world.flight().running()
    }

    /// The second half of Bullet's step: waits for the step to
    /// land, and notes how long it took and how long it was waited for.
    /// Does nothing when no step was launched since the last.
    pub(super) fn bullet_finish(&mut self) {
        let flight = self.world.flight().clone();
        let Some(side) = self.bullet.as_deref_mut() else { return };
        if !std::mem::take(&mut side.launched) {
            return;
        }
        let _timed = crate::prof::zone(crate::prof::Zone::BulletStep);
        let waited = std::time::Instant::now();
        flight.wait();
        side.waited = waited.elapsed();
        side.stepped = flight.last();
    }

    /// What the shadow bodies were given, into Bullet (the original's
    /// command queue applied before the step starts).
    fn bullet_send(&mut self) {
        let timed = crate::prof::zone(crate::prof::Zone::BulletIn);
        self.bullet_sets();
        let Some(side) = self.bullet.as_deref_mut() else { return };
        for (handle, &body) in &side.bodies {
            let Some(rigid) = self.world.bodies.get(*handle) else { continue };
            if !rigid.is_dynamic() {
                continue;
            }
            // Roused since the last step: a strong wake resets the timer the
            // last step left at 1 (below), a weak one the sleep alone.
            let activation = rigid.activation();
            if !activation.sleeping && (activation.time_since_can_sleep == 0.0 || side.world.is_sleeping(body)) {
                side.world.activate(body);
            }
            // A vehicle's body has the gravity of its height in its scale
            // already (the floating pass); every other body with a mass -
            // a part's ball, door, disc, a loose object - gets it here, as
            // `sub_1404F67E0` gives it to every object of the scene:
            // `(f32)(G(y, v) / 10) * obj.gravity`, from where the last step
            // left its centre and its speed (`flight.md` 1.2).
            let gravity = if super::AIR_FOR_EVERY_BODY && !self.floating.contains_key(handle) {
                let (at, v) = (rigid.center_of_mass(), rigid.linvel());
                f64::from(crate::flight::air::body_gravity(at.y, [v.x as f32, v.y as f32, v.z as f32], (GRAVITY * rigid.gravity_scale()) as f32))
            } else {
                GRAVITY * rigid.gravity_scale()
            };
            side.world.set_gravity(body, [0.0, -gravity, 0.0]);
            side.world.set_damping(body, lost(rigid.linear_damping()), lost(rigid.angular_damping()));
            let (force, torque) = (rigid.user_force(), rigid.user_torque());
            if force != Vector::ZERO || torque != Vector::ZERO {
                // The library's torque is about its centre of mass, Bullet's
                // about the body's origin.
                let offset = rigid.center_of_mass() - rigid.translation();
                side.world.apply_force(body, array(force), array(torque + offset.cross(force)));
            }
        }
        // The ropes' gravity, of a rope's height (`sub_1404F67E0`'s last
        // loop: the soft bodies' shared world info, each rope in turn, the
        // last one's left). The point it is taken at - the rope's first
        // node here - is [I]: the original reads it from the rope's record.
        let mut ropes: Vec<(&u32, &sw_bullet::Rope)> = side.ropes.iter().collect();
        ropes.sort_by_key(|(id, _)| **id);
        if let Some((at, v)) = ropes.last().filter(|_| super::AIR_FOR_EVERY_BODY).and_then(|(_, &rope)| side.world.rope_head(rope)) {
            let g = crate::flight::air::gravity(at[1], [v[0] as f32, v[1] as f32, v[2] as f32]);
            side.world.set_ropes_gravity(-g);
        }
        drop(timed);
        side.launched = true;
    }

    /// [`SET_COLLIDES`] for Bullet: the pieces of one vehicle that no joint
    /// joins kept from colliding by Bullet's per-pair ignore, when it is
    /// off.
    fn bullet_sets(&mut self) {
        let on = SET_COLLIDES.load(Relaxed);
        let count = self.sets.len();
        let Some(side) = self.bullet.as_deref_mut() else { return };
        if side.sets_applied == (on, count) || (on && side.sets_applied.0) {
            side.sets_applied = (on, count);
            return;
        }
        let mut by_set: HashMap<u32, Vec<sw_bullet::Body>> = HashMap::default();
        for (handle, set) in &self.sets {
            if let Some(body) = side.bodies.get(handle) {
                by_set.entry(*set).or_default().push(*body);
            }
        }
        for bodies in by_set.values() {
            for (i, a) in bodies.iter().enumerate() {
                for b in &bodies[i + 1..] {
                    side.world.ignore(*a, *b, !on);
                }
            }
        }
        side.sets_applied = (on, count);
    }

    /// [`Space::wheel_ray`] in Bullet's world.
    pub(super) fn bullet_wheel_ray(&self, from: [f64; 3], direction: [f64; 3], length: f64) -> Option<(RayHit, Option<super::GroundObject>)> {
        let side = self.bullet.as_deref()?;
        let (start, along) = (Vector::from(from), Vector::from(direction));
        let size = along.length();
        if !(size > 0.0 && size.is_finite() && length > 0.0 && start.is_finite()) {
            return None;
        }
        let end = start + along / size * length;
        let hit = side.world.wheel_ray(from, array(end))?;
        Some((RayHit { distance: hit.fraction * length, normal: hit.normal, body: handle_of(hit.user).map(BodyId) }, side.ground_object(hit.user)))
    }

    /// [`Space::place_body`] in Bullet's world.
    pub(super) fn bullet_place(&mut self, handle: RigidBodyHandle, centre: [f64; 3]) {
        let Some(side) = self.side() else { return };
        if let Some(&body) = side.bodies.get(&handle) {
            side.world.move_body(body, centre);
        }
    }

    /// [`Space::set_frame`] in Bullet's world: its transform (and the
    /// interpolation one) and its speeds, roused.
    pub(super) fn bullet_set_frame(&mut self, handle: RigidBodyHandle, centre: [f64; 3], rotation: [f64; 4], velocity: [f64; 3], spin: [f64; 3]) {
        let Some(side) = self.side() else { return };
        let Some(&body) = side.bodies.get(&handle) else { return };
        side.world.set_pose(body, sw_bullet::Pose { position: centre, rotation });
        side.world.set_velocity(body, velocity, spin);
        side.world.activate(body);
    }

    /// [`Space::set_hinge_frame`] in Bullet's world.
    pub(super) fn bullet_hinge_frame(&mut self, id: ImpulseJointHandle, origin: [f64; 3], axes: [[f64; 3]; 3]) {
        let Some(side) = self.side() else { return };
        let Some(j) = side.joints.get_mut(&id) else { return };
        j.frames[0] = Frame { origin, axes };
        let frames = j.frames;
        if j.kind == Kind::Hinge {
            side.world.hinge_frames(j.joint, frames);
        }
    }

    /// [`Space::add_ghost`] in Bullet's world.
    pub(super) fn bullet_add_ghost(&mut self, owner: RigidBodyHandle, slot: u32, radius: f64, centre: [f64; 3], ignore: &[BodyId]) -> Option<super::Ghost> {
        let side = self.bullet.as_deref_mut()?;
        let ignored: Vec<sw_bullet::Body> = ignore.iter().filter_map(|b| side.bodies.get(&b.0).copied()).collect();
        let (group, mask) = super::WHEEL_BALL_GROUPS;
        let ghost = side.world.add_ghost(radius, sw_bullet::Pose::at(centre), (group as i32, mask as i32), &ignored);
        side.ghost_records.insert(ghost, ignore.last().map_or(owner, |b| b.0));
        if let Some(old) = side.ghosts.insert((owner, slot), ghost) {
            side.ghost_records.remove(&old);
            side.world.remove_ghost(old);
        }
        Some(super::Ghost(owner, slot))
    }

    pub(super) fn bullet_ghost_place(&mut self, ghost: super::Ghost, centre: [f64; 3]) {
        let Some(side) = self.side() else { return };
        if let Some(&g) = side.ghosts.get(&(ghost.0, ghost.1)) {
            side.world.set_ghost_pose(g, sw_bullet::Pose::at(centre));
        }
    }

    pub(super) fn bullet_ghost_touches(&self, ghost: super::Ghost) -> Vec<super::GhostTouch> {
        let Some(side) = self.bullet.as_deref() else { return Vec::new() };
        let Some(&g) = side.ghosts.get(&(ghost.0, ghost.1)) else { return Vec::new() };
        side.world
            .ghost_contacts(g)
            .into_iter()
            .map(|c| super::GhostTouch {
                at: c.at,
                normal: c.normal,
                body: handle_of(c.user).filter(|_| c.user != u64::MAX).map(BodyId),
                rigid: c.rigid,
                ground: side.ground_object(c.user),
            })
            .collect()
    }

    /// How long Bullet's own step took the last time.
    pub fn bullet_spent(&self) -> Option<std::time::Duration> {
        self.bullet.as_deref().map(|side| side.stepped)
    }

    /// Bullet's sub-steps a second for this space (60, 120 or 180); nothing
    /// under rapier.
    pub fn set_bullet_rate(&mut self, rate: u32) {
        if let Some(side) = self.side() {
            side.world.set_rate(rate);
        }
    }

    /// Which library steps this space.
    pub fn stepped_by(&self) -> backend::Backend {
        if self.bullet.is_some() { backend::Backend::Bullet } else { backend::Backend::Rapier }
    }
}

/// Where Bullet's step left the bodies, into the shadow bodies
/// (`sub_1400F44D0`, `sub_14070A2D0` per object): on the step thread,
/// right after the step ([`Space::bullet_launch`]).
fn take_back(world: &World, shadow: &mut PhysicsWorld, bodies: &[(RigidBodyHandle, sw_bullet::Body)]) {
    for &(handle, body) in bodies {
        let Some(rigid) = shadow.bodies.get_mut(handle) else { continue };
        if !rigid.is_dynamic() {
            continue;
        }
        let Some(state) = world.state(body) else { continue };
        let [x, y, z, w] = state.rotation;
        let turn = Rotation::from_xyzw(x, y, z, w);
        rigid.set_position(Pose::from_parts(Vector::from(state.position), turn), false);
        let spin = Vector::from(state.spin);
        let offset = turn * rigid.local_center_of_mass();
        rigid.set_linvel(Vector::from(state.velocity) + spin.cross(offset), false);
        rigid.set_angvel(spin, false);
        let sleeping = world.is_sleeping(body);
        let activation = rigid.activation_mut();
        activation.sleeping = sleeping;
        activation.time_since_can_sleep = 1.0;
    }
}

#[cfg(test)]
mod tests;
