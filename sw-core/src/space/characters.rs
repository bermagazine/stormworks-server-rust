//! A character in the physics (`reference/notes/read_characters_objects.md`
//! 1, 2.7): the bodies `sub_1403ED840` makes for every character entity of
//! the scene, and what the host does with them for a player's character,
//! which its client moves (`sub_1403EBC50`, `sub_1403F04F0`).
//!
//! The bodies, in the game's order, each with the entity's user data
//! (`+192 = entity+1456`, type 2):
//!
//! * `+1144` standing: a `btCapsuleShape` of radius 0.22 and cylinder 1.16
//!   about Y (`sub_1400F5C80`), 12.5 kg, centred on the entity, group 0x120
//!   meeting 0x9F, never put to sleep, angular factor 0, friction 0;
//! * `+1152` crouched: radius 0.22, cylinder 0.26, 12.5 kg, 0.45 m lower,
//!   the same groups, never asleep, angular factor 0, friction 0;
//! * `+1160` foot: a `btSphereShape` of 0.19 (`sub_1400F5A50`), 25 kg,
//!   at creation at the entity itself (0.64 m lower once moved), the same groups,
//!   friction 10; it may sleep; the foot and the crouched capsule do not
//!   meet (`sub_1400F8910`);
//! * `+1504` a ball socket (`sub_1400F6C60`) from the standing capsule at
//!   (0, -0.64, 0) to the foot's centre, the two not colliding;
//! * `+1512` a fixed constraint (`sub_1400F6A80`) from the crouched capsule
//!   at (0, 0.45, 0) to the standing one's centre;
//! * `+1168` a ghost (`sub_1400F11E0`, flags 0x220 meeting 159): a capsule
//!   of 0.22 and 0.94, 0.22 m above the standing capsule's centre, with the
//!   entity's user data;
//! * `+1176` a ghost of 0.126 and 0.19 at the foot, with the user data;
//! * `+1184` a ghost of 1.26 and 1.9 at the foot (0x1220 meeting 159), with
//!   no user data: not made here, as nothing that reads what it meets
//!   takes an object without user data.
//!
//! A character whose client moves it (a remote player's on the host:
//! `sub_140441680` passes `keep_still = !npc && !local`) then has its two
//! capsules' angular factor and spin set to 0 again and the three bodies'
//! collision flags set to 6, kinematic and without contact response
//! (`sub_1403EFC20` with `+1448`): it pushes nothing and nothing pushes
//! it. The bone hit boxes (`sub_1403EE2A0`: a capsule ghost per bone of
//! the skeleton that has one, 0x820 meeting 0x20, posed by the animation,
//! `crate::skeleton`) are made by [`Space::add_hitbox`]: each on a
//! stand-in of its own, so that what a ray meets says which bone it is.
//!
//! Only Bullet holds the bodies: the space's own (the library's) are
//! kinematic stand-ins without colliders that keep where they are.

use rapier3d_f64::prelude::*;

use super::{BodyId, Space};

/// The collision group and mask of a character's bodies (288, 159).
pub const GROUP: i32 = 0x120;
pub const MASK: i32 = 0x9F;
/// The group and mask of its two ghosts with user data (544, 159).
pub const GHOST_GROUP: i32 = 0x220;
pub const GHOST_MASK: i32 = 0x9F;
/// The group and mask of a bone's hit box (`sub_1403EE2A0`: 2080, 32).
pub const HITBOX_GROUP: i32 = 0x820;
pub const HITBOX_MASK: i32 = 0x20;
/// The slot of a hit box's ghost among those its stand-in owns.
pub(super) const HITBOX_SLOT: u32 = 1192;
/// Bullet's collision flags of a character its client moves:
/// `CF_KINEMATIC_OBJECT | CF_NO_CONTACT_RESPONSE`.
pub const REMOTE_FLAGS: i32 = 6;

/// The game's constants, `f32` as the calls pass them.
pub const RADIUS: f32 = 0.22;
pub const STANDING_HEIGHT: f32 = 1.16;
pub const CROUCHED_HEIGHT: f32 = 0.26;
pub const CAPSULE_MASS: f32 = 12.5;
pub const FOOT_RADIUS: f32 = 0.19;
pub const FOOT_MASS: f32 = 25.0;
pub const FOOT_FRICTION: f32 = 10.0;
/// How far below the entity the crouched capsule and the foot are put
/// (`sub_1403EBC50`).
pub const CROUCHED_DROP: f32 = 0.45;
pub const FOOT_DROP: f32 = 0.64;
/// The ghosts' shapes and the first one's place above the standing
/// capsule at creation (`xmmword` (0, 0.22, 0)).
pub const UPPER_GHOST: (f32, f32) = (0.22, 0.94);
pub const UPPER_GHOST_RISE: f32 = 0.22;
pub const FOOT_GHOST: (f32, f32) = (0.126, 0.19);

/// The slots of a character's ghosts among those its standing body owns.
pub(super) const UPPER_GHOST_SLOT: u32 = 1168;
pub(super) const FOOT_GHOST_SLOT: u32 = 1176;

/// A character's three bodies.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CharacterBodies {
    pub standing: BodyId,
    pub crouched: BodyId,
    pub foot: BodyId,
}

impl CharacterBodies {
    /// Whether a body is one of them.
    pub fn holds(&self, body: BodyId) -> bool {
        body == self.standing || body == self.crouched || body == self.foot
    }
}

/// Where each of a character's bodies and ghosts goes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Poses {
    pub standing: ([f64; 3], [f64; 4]),
    pub crouched: ([f64; 3], [f64; 4]),
    pub foot: ([f64; 3], [f64; 4]),
    pub upper_ghost: ([f64; 3], [f64; 4]),
    pub foot_ghost: [f64; 3],
}

/// What the Bullet side is asked to do (`bullet::bullet_character`).
#[derive(Debug, Clone, Copy)]
pub(super) enum CharacterOp {
    Make { bodies: CharacterBodies, poses: Poses, still: bool },
    /// `stop`: the velocities and spins 0 after the move.
    Place { bodies: CharacterBodies, poses: Poses, stop: bool },
    Hitbox { stand_in: BodyId, radius: f64, height: f64, pose: ([f64; 3], [f64; 4]) },
    PlaceHitbox { stand_in: BodyId, pose: ([f64; 3], [f64; 4]) },
    RagdollBone { stand_in: BodyId, make: RagdollMake, radius: f64, height: f64, made_at: [f64; 3], pose: ([f64; 3], [f64; 4]), velocity: [f64; 3] },
    RagdollJoint { parent: BodyId, child: BodyId, frames: [Mat64; 2], swing: f64, twist: f64 },
    Apart { a: BodyId, b: BodyId },
    RagdollForce { stand_in: BodyId, force: [f64; 3] },
    PlaceRagdollBone { stand_in: BodyId, pose: ([f64; 3], [f64; 4]) },
    Seat { bodies: CharacterBodies, on: Option<(BodyId, Mat64)> },
    Unseat { bodies: CharacterBodies },
    Still { bodies: CharacterBodies },
    /// A character the server moves itself ([`super::npcs`]).
    Npc(super::npcs::NpcOp),
    Water { bodies: CharacterBodies, force: [f64; 3], spin_damping: f64 },
    Ghosts { bodies: CharacterBodies, upper: ([f64; 3], [f64; 4]), foot: [f64; 3] },
}

/// The masses `sub_140449740` gives a character's bodies when it sits
/// down (`sub_1400F8860`: 2.5 kg the standing capsule, 1e-8 the crouched
/// one and the foot), and Bullet's flags then (`sub_1403EFC20` with
/// `+1448` 0 and `+1449` 0: `CF_NO_CONTACT_RESPONSE`, dynamic).
pub const SEATED_MASS: f32 = 2.5;
pub const SEATED_OTHER_MASS: f32 = 0.000_000_01;
pub const SEATED_FLAGS: i32 = 4;

/// A world matrix of the skeleton's kind (doubles, by columns).
pub type Mat64 = [f64; 16];

/// The group and mask of a ragdoll's bodies (`sub_1403EE960`: 1056,
/// -1057): they meet everything but one another.
pub const RAGDOLL_GROUP: i32 = 0x420;
pub const RAGDOLL_MASK: i32 = -1057;
/// A ragdoll body's mass, damping (linear, angular), how long it counts as
/// having been at rest (`sub_1401089D0`, no friction: 0x1401030A0 writes
/// the deactivation time) and sleeping thresholds (linear, angular), as
/// `sub_1403EEF40` gives them.
pub const RAGDOLL_MASS: f32 = 12.5;
pub const RAGDOLL_DAMPING: (f32, f32) = (0.050_000_001, 0.850_000_02);
pub const RAGDOLL_IDLE: f32 = 0.800_000_01;
pub const RAGDOLL_SLEEP: (f32, f32) = (1.6, 2.5);
/// The cone twists' softness and bias (`sub_1400F9130`'s last two: the
/// floats 0x3F19999A, 0x3E4CCCCD; the relaxation stays 1) and damping
/// (`sub_1400F9210`).
pub const RAGDOLL_SOFTNESS: f32 = 0.6;
pub const RAGDOLL_BIAS: f32 = 0.2;
pub const RAGDOLL_JOINT_DAMPING: f32 = 1.0;

/// What a ragdoll's body is made of: a character's, a creature's or a
/// kraken's.
#[derive(Debug, Clone, Copy)]
pub(super) struct RagdollMake {
    pub mass: f32,
    /// Its filter group and mask, if it has its own.
    pub groups: Option<(i32, i32)>,
    pub damping: (f32, f32),
    /// It never sleeps.
    pub wakeful: bool,
}

/// A world matrix (by columns) as a place and a turn (x, y, z, w).
pub fn pose_of_matrix(m: &[f64; 16]) -> ([f64; 3], [f64; 4]) {
    let (m00, m10, m20, m01, m11, m21, m02, m12, m22) = (m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]);
    let trace = m00 + m11 + m22;
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s]
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        [0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s]
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        [(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s]
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        [(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s]
    };
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    ([m[12], m[13], m[14]], q.map(|v| v / n))
}

/// A place and a turn (x, y, z, w) as a world matrix by columns.
pub fn matrix_of_pose(at: [f64; 3], q: [f64; 4]) -> Mat64 {
    let [x, y, z, w] = q;
    [
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y + w * z),
        2.0 * (x * z - w * y),
        0.0,
        2.0 * (x * y - w * z),
        1.0 - 2.0 * (x * x + z * z),
        2.0 * (y * z + w * x),
        0.0,
        2.0 * (x * z + w * y),
        2.0 * (y * z - w * x),
        1.0 - 2.0 * (x * x + y * y),
        0.0,
        at[0],
        at[1],
        at[2],
        1.0,
    ]
}

/// `m`'s row `r` (the game's axes: X, Y, Z) of a rotation (x, y, z, w).
pub(super) fn axis(q: [f64; 4], r: usize) -> [f64; 3] {
    let turn = Rotation::from_xyzw(q[0], q[1], q[2], q[3]);
    let v = turn * [Vector::X, Vector::Y, Vector::Z][r];
    [v.x, v.y, v.z]
}

fn along(at: [f64; 3], dir: [f64; 3], by: f64) -> [f64; 3] {
    [at[0] + dir[0] * by, at[1] + dir[1] * by, at[2] + dir[2] * by]
}

impl Space {
    /// Puts a character's bodies into the world (`sub_1403ED840` with
    /// `keep_still`, for a character its client moves), the entity at
    /// `position`. The game makes each body at a position alone (its turn
    /// the identity): the standing capsule and the foot at the entity, the
    /// crouched capsule 0.45 below, the upper ghost 0.22 above the standing
    /// capsule, the foot's ghost at the foot.
    pub fn add_character(&mut self, position: [f64; 3]) -> CharacterBodies {
        self.make_character(position, true)
    }

    /// [`Space::add_character`]'s bodies, `still` for one a client moves.
    pub(super) fn make_character(&mut self, position: [f64; 3], still: bool) -> CharacterBodies {
        let mut make = |at: [f64; 3]| {
            let body = RigidBodyBuilder::kinematic_position_based().translation(Vector::new(at[0], at[1], at[2]));
            BodyId(self.world.bodies.insert(body))
        };
        let crouched_at = [position[0], position[1] - f64::from(CROUCHED_DROP), position[2]];
        let bodies = CharacterBodies { standing: make(position), crouched: make(crouched_at), foot: make(position) };
        let unturned = [0.0, 0.0, 0.0, 1.0];
        let poses = Poses {
            standing: (position, unturned),
            crouched: (crouched_at, unturned),
            foot: (position, unturned),
            upper_ghost: ([position[0], position[1] + f64::from(UPPER_GHOST_RISE), position[2]], unturned),
            foot_ghost: position,
        };
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::Make { bodies, poses, still });
        }
        bodies
    }

    /// The mover `sub_1403EBC50` and `sub_1403F04F0` for a character its
    /// client moves: the entity is now at `position`, turned by `rotation`;
    /// the standing capsule goes there, the crouched one 0.45 and the foot
    /// 0.64 below along the entity's Y, the upper ghost to the entity, the
    /// foot's ghosts to where the foot is now plus its velocity for a tick
    /// (unturned); then the three bodies' velocities and spins are 0.
    pub fn place_character(&mut self, bodies: CharacterBodies, position: [f64; 3], rotation: [f64; 4]) {
        self.put_character(bodies, position, rotation, true);
    }

    /// [`Space::place_character`]; without `stop` the mover alone
    /// (`sub_1403EBC50`), the bodies' velocities kept.
    pub(super) fn put_character(&mut self, bodies: CharacterBodies, position: [f64; 3], rotation: [f64; 4], stop: bool) {
        let up = axis(rotation, 1);
        let foot_now = self.character_foot(bodies);
        let poses = Poses {
            standing: (position, rotation),
            crouched: (along(position, up, -f64::from(CROUCHED_DROP)), rotation),
            foot: (along(position, up, -f64::from(FOOT_DROP)), rotation),
            upper_ghost: (position, rotation),
            // The wrapper keeps the velocity as `f32`: a tick of it is
            // `f32` too, added to the place in doubles.
            foot_ghost: foot_now.map_or(position, |(at, v)| [0, 1, 2].map(|i| at[i] + f64::from(v[i] as f32 / 60.0))),
        };
        for (body, (at, turn)) in [(bodies.standing, poses.standing), (bodies.crouched, poses.crouched), (bodies.foot, poses.foot)] {
            if let Some(rigid) = self.world.bodies.get_mut(body.0) {
                let q = Rotation::from_xyzw(turn[0], turn[1], turn[2], turn[3]).normalize();
                rigid.set_position(Pose::from_parts(Vector::new(at[0], at[1], at[2]), q), false);
            }
        }
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::Place { bodies, poses, stop });
        }
    }

    /// A character its client moves sits down (`sub_140449740` for a
    /// remote player on the host, after the mover has put its bodies at
    /// the seat): the standing capsule 2.5 kg, the crouched one and the
    /// foot 1e-8 (`sub_1400F8860`), the three dynamic without contact
    /// response (flags 4, `sub_1403EFC20` with `+1448` 0), both capsules'
    /// angular factor 1 (`sub_1400F8650`), and a fixed constraint
    /// (`sub_1400F6A80`, kept at `seat+344`) from the vehicle's body `on`
    /// to the standing capsule: the frame in the body's frame, the
    /// capsule's the identity. The capsule then rides the vehicle with its
    /// weight. Without the body in the world (`*(seat+40)+1816` none) the
    /// masses and flags are set all the same and no constraint is made:
    /// the capsule falls, meeting nothing (the original's). Under Bullet
    /// only.
    pub fn seat_character(&mut self, bodies: CharacterBodies, on: Option<(BodyId, Mat64)>) {
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::Seat { bodies, on });
        }
    }

    /// Getting up (`sub_14044A400` for a remote player on the host): the
    /// seat's constraint removed (`sub_1400F6BC0`), the masses 12.5, 12.5
    /// and 25 again (`sub_1403ED700(.., 1)`), the capsules' angular factor
    /// and spin 0 and the three kinematic without contact response again
    /// (`+1448 = 1`, flags 6). Nothing is moved: the next tick's mover puts
    /// the bodies at the relayed place.
    pub fn unseat_character(&mut self, bodies: CharacterBodies) {
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::Unseat { bodies });
        }
    }

    /// `+1448 = 1` as death sets it (`sub_1403EE960`): both capsules'
    /// angular factor and spin 0, the three kinematic without contact
    /// response (flags 6); masses and constraints stay.
    pub fn still_character(&mut self, bodies: CharacterBodies) {
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::Still { bodies });
        }
    }

    /// What the entity tick of a character that sits puts on its standing
    /// capsule for the next step (0x1403E8AE0.. of `sub_1403E6FA0`): the
    /// water's push at its centre (`sub_1400F7C60`, which wakes it unless
    /// the push is nothing) and its damping, 0 and `spin_damping`
    /// (`sub_1400F7D20`). The seat's constraint hands it on to the vehicle.
    /// On the kinematic capsule of one that stands it does nothing.
    pub fn water_on_character(&mut self, bodies: CharacterBodies, force: [f32; 3], spin_damping: f32) {
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::Water { bodies, force: force.map(f64::from), spin_damping: f64::from(spin_damping) });
        }
    }

    /// A seated character's ghosts after a step (`sub_1403ECB20`): the
    /// upper one to the standing capsule, the foot's to where the foot will
    /// be a tick on. Returned is the capsule's matrix and that way of the
    /// foot; `None` where the world has no such bodies.
    pub fn follow_character(&mut self, bodies: CharacterBodies) -> Option<(Mat64, [f64; 3])> {
        let (at, turn, _) = self.bullet_body_pose(bodies.standing)?;
        let (foot, v) = self.character_foot(bodies)?;
        let ahead = v.map(|v| f64::from(v as f32 / 60.0));
        self.bullet_character(CharacterOp::Ghosts { bodies, upper: (at, turn), foot: [0, 1, 2].map(|k| foot[k] + ahead[k]) });
        Some((matrix_of_pose(at, turn), ahead))
    }

    /// Where the foot is and how fast it goes, as the game's wrapper of it
    /// holds them after the last step (`+120`, `+152`): Bullet's own,
    /// which for a kinematic body is how far it was moved over the last
    /// step's time.
    pub fn character_foot(&self, bodies: CharacterBodies) -> Option<([f64; 3], [f64; 3])> {
        if self.bullet.is_some() {
            return self.bullet_body_state(bodies.foot);
        }
        let rigid = self.world.bodies.get(bodies.foot.0)?;
        let at = rigid.translation();
        Some(([at.x, at.y, at.z], [0.0; 3]))
    }

    /// A bone's hit box (`sub_1403EE2A0`): a capsule ghost of `radius` and
    /// `height` (along its Y) at the world matrix `at`, group 0x820 meeting
    /// 0x20, with the user data of a stand-in of its own. The stand-in's id
    /// is what a ray reports.
    pub fn add_hitbox(&mut self, radius: f32, height: f32, at: &[f64; 16]) -> BodyId {
        let (p, _) = pose_of_matrix(at);
        let body = RigidBodyBuilder::kinematic_position_based().translation(Vector::new(p[0], p[1], p[2]));
        let stand_in = BodyId(self.world.bodies.insert(body));
        if self.bullet.is_some() {
            let pose = pose_of_matrix(at);
            self.bullet_character(CharacterOp::Hitbox { stand_in, radius: f64::from(radius), height: f64::from(height), pose });
        }
        stand_in
    }

    /// A hit box to its new place (`sub_1400F7750`, the ghost's world
    /// transform).
    pub fn place_hitbox(&mut self, stand_in: BodyId, at: &[f64; 16]) {
        let (p, q) = pose_of_matrix(at);
        if let Some(rigid) = self.world.bodies.get_mut(stand_in.0) {
            let q = Rotation::from_xyzw(q[0], q[1], q[2], q[3]).normalize();
            rigid.set_position(Pose::from_parts(Vector::new(p[0], p[1], p[2]), q), false);
        }
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::PlaceHitbox { stand_in, pose: pose_of_matrix(at) });
        }
    }

    /// A body of a dead character's ragdoll (`sub_1403EEF40`): a capsule
    /// of `radius` and `height` made at `made_at` unturned
    /// (`sub_1400F5C80(.., 12.5, 0x420, -1057, 0, 1, 0)`, with the
    /// entity's user data: a stand-in of its own here, which is what a ray
    /// reports), then put at the matrix `at` (`sub_1400F7460`), damping
    /// 0.05 / 0.85, friction 0.8, sleeping thresholds 1.6 / 2.5, given
    /// `velocity` (`sub_1400F7AC0`) and roused. Bullet simulates it; none
    /// without Bullet.
    pub fn add_ragdoll_bone(&mut self, radius: f32, height: f32, made_at: [f64; 3], at: &Mat64, velocity: [f32; 3]) -> BodyId {
        let make = RagdollMake { mass: RAGDOLL_MASS, groups: Some((RAGDOLL_GROUP, RAGDOLL_MASK)), damping: RAGDOLL_DAMPING, wakeful: true };
        self.add_limb(make, radius, height, made_at, at, velocity)
    }

    /// The same for a creature (`sub_1404317B0`): 1088 / -1089, by its
    /// weight, damping 0.1 / 0.95, and it may sleep.
    pub fn add_creature_limb(&mut self, limb: &crate::creature::model::Limb, made_at: [f64; 3], velocity: [f32; 3]) -> BodyId {
        let make = RagdollMake { mass: limb.mass, groups: Some((0x440, -1089)), damping: (0.1, 0.949_999_99), wakeful: false };
        self.add_limb(make, limb.radius, limb.height, made_at, &limb.pose, velocity)
    }

    /// One of a kraken's bodies (`sub_140449B00`): it meets all but the one
    /// it hangs on ([`Space::keep_apart`]) and never sleeps.
    pub fn add_kraken_limb(&mut self, limb: &crate::creature::model::Limb, made_at: [f64; 3]) -> BodyId {
        let make = RagdollMake { mass: limb.mass, groups: None, damping: (0.1, 0.949_999_99), wakeful: true };
        self.add_limb(make, limb.radius, limb.height, made_at, &limb.pose, [0.0; 3])
    }

    /// Two bodies no longer meet each other (`sub_140109300`).
    pub fn keep_apart(&mut self, a: BodyId, b: BodyId) {
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::Apart { a, b });
        }
    }

    fn add_limb(&mut self, make: RagdollMake, radius: f32, height: f32, made_at: [f64; 3], at: &Mat64, velocity: [f32; 3]) -> BodyId {
        let (p, _) = pose_of_matrix(at);
        let body = RigidBodyBuilder::kinematic_position_based().translation(Vector::new(p[0], p[1], p[2]));
        let stand_in = BodyId(self.world.bodies.insert(body));
        if self.bullet.is_some() {
            let op = CharacterOp::RagdollBone {
                stand_in,
                make,
                radius: f64::from(radius),
                height: f64::from(height),
                made_at,
                pose: pose_of_matrix(at),
                velocity: velocity.map(f64::from),
            };
            self.bullet_character(op);
        }
        stand_in
    }

    /// The cone twist between two bodies of a ragdoll (`sub_1400F6E00`:
    /// the parent's body first; the frames each in its body's frame),
    /// its limits (`swing` for both spans, `twist`; softness 0.6, bias
    /// 0.2) and its damping 1.
    pub fn add_ragdoll_joint(&mut self, parent: BodyId, child: BodyId, frames: [Mat64; 2], swing: f32, twist: f32) {
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::RagdollJoint { parent, child, frames, swing: f64::from(swing), twist: f64::from(twist) });
        }
    }

    /// A force on a ragdoll's body at its centre for the next step
    /// (`sub_1400F7C60` with a relative place of 0).
    pub fn push_ragdoll_bone(&mut self, stand_in: BodyId, force: [f32; 3]) {
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::RagdollForce { stand_in, force: force.map(f64::from) });
        }
    }

    /// A ragdoll's body to a new world matrix (`sub_1400F7460`: the world
    /// transform alone, its velocity kept).
    pub fn place_ragdoll_bone(&mut self, stand_in: BodyId, at: &Mat64) {
        if self.bullet.is_some() {
            self.bullet_character(CharacterOp::PlaceRagdollBone { stand_in, pose: pose_of_matrix(at) });
        }
    }

    /// Where a ragdoll's body is (its world matrix, by columns) and how
    /// fast it goes, as Bullet left it.
    pub fn ragdoll_bone(&self, stand_in: BodyId) -> Option<(Mat64, [f64; 3])> {
        let (at, turn, velocity) = self.bullet_body_pose(stand_in)?;
        Some((matrix_of_pose(at, turn), velocity))
    }

    /// Whether the foot's ghost (`+1176`) touched anything in the last
    /// step: the entity's `+1801` (its list of points not empty).
    pub fn character_grounded(&self, bodies: CharacterBodies) -> bool {
        !self.ghost_touches(super::Ghost(bodies.standing.0, FOOT_GHOST_SLOT)).is_empty()
    }

    /// The body the foot's ghost touches, the first that is one (what
    /// `+1808..+1816` are read from).
    pub fn character_stands_on(&self, bodies: CharacterBodies) -> Option<BodyId> {
        self.ghost_touches(super::Ghost(bodies.standing.0, FOOT_GHOST_SLOT)).iter().find_map(|t| t.body)
    }

    /// A character's body's velocity as its wrapper holds it after the
    /// last step (`+152`): Bullet's; none without Bullet.
    pub fn character_velocity(&self, body: BodyId) -> [f64; 3] {
        if self.bullet.is_some() {
            return self.bullet_body_state(body).map_or([0.0; 3], |s| s.1);
        }
        [0.0; 3]
    }

    /// Takes a character's bodies and ghosts out (`sub_1403EE0E0`).
    pub fn remove_character(&mut self, bodies: CharacterBodies) {
        self.remove(bodies.foot);
        self.remove(bodies.crouched);
        self.remove(bodies.standing);
    }
}
