//! The bodies of a character the server moves itself (an NPC on the host:
//! `sub_140495200` makes its entity without `keep_still`). They are those
//! of `super::characters`, but dynamic: gravity, the ground and what
//! stands on it move them, the entity follows its standing capsule after
//! every step (`sub_1404408A0`), and the entity's tick (`sub_14043AC90`)
//! pushes them. Addresses are those of v1.15.33.
//!
//! Which of the three meets things is by Bullet's collision flags
//! (`sub_1404439A0`): standing and dry, the standing capsule and the foot;
//! crouched or wet, the crouched capsule and the foot; seated or carried,
//! none (flags 4). Under Bullet only.

use super::characters::{axis, CharacterBodies, Mat64};
use super::{BodyId, Space};

/// An animal's or a fish's shape.
#[derive(Debug, Clone, Copy)]
pub(super) enum Form {
    Capsule { radius: f64, length: f64 },
    Box { half: [f64; 3] },
}

/// What the Bullet side is asked to do.
#[derive(Debug, Clone, Copy)]
pub(super) enum NpcOp {
    Flags { bodies: CharacterBodies, flags: [i32; 3] },
    Masses { bodies: CharacterBodies, masses: [f64; 3] },
    HoldUpright { bodies: CharacterBodies },
    Velocity { body: BodyId, velocity: [f64; 3] },
    Spin { body: BodyId, spin: [f64; 3], factor: f64 },
    Damping { body: BodyId, linear: f64, angular: f64 },
    Limbs { bodies: CharacterBodies, crouched: f64, foot: f64 },
    Unseat { bodies: CharacterBodies },
    Force { body: BodyId, force: [f64; 3] },
    Rouse { body: BodyId },
    Carry { bodies: CharacterBodies, by: CharacterBodies },
    HoldAhead { bodies: CharacterBodies, ahead: [f64; 3] },
    PutDown { bodies: CharacterBodies },
    Animal { stand_in: BodyId, form: Form, mass: f64, groups: Option<(i32, i32)>, position: [f64; 3], rotation: [f64; 4] },
    ForceAt { body: BodyId, force: [f64; 3], at: [f64; 3] },
    Tie { body: BodyId, to: BodyId, frames: [Mat64; 2] },
    Creature { bodies: CreatureBodies, build: Build, position: [f64; 3], rotation: [f64; 4] },
    TurnBy { body: BodyId, spin: [f64; 3], factor: [f64; 3] },
    Slacken { bodies: CreatureBodies, flags: i32, masses: [f64; 3] },
    Place { body: BodyId, position: [f64; 3], rotation: [f64; 4] },
    Hang { body: BodyId, on: BodyId, pivots: [[f64; 3]; 2] },
    Untie { body: BodyId },
    Still { body: BodyId },
    GhostIgnores { trunk: BodyId, body: BodyId, on: bool },
}

/// A creature's bodies: its trunk and the two balls it rolls on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreatureBodies {
    pub trunk: BodyId,
    pub feet: [BodyId; 2],
}

/// How a creature is built (`sub_14046E230`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Build {
    pub radius: f32,
    pub length: f32,
    pub mass: f32,
    /// How far under the trunk's middle the balls' middles are, and how far
    /// before and behind it.
    pub under: f32,
    pub apart: f32,
    /// Its trunk lies along Z.
    pub lies: bool,
}

/// Bullet's flag of a body that pushes nothing and is not pushed.
pub const NO_RESPONSE: i32 = 4;

/// Where a body of a character is, how it is turned, and how it moves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NpcBody {
    pub position: [f64; 3],
    /// x, y, z, w.
    pub turn: [f64; 4],
    pub velocity: [f64; 3],
    pub spin: [f64; 3],
}

/// What the trunk of a creature weighs that is dead or that somebody has:
/// 0.05 of what one of size 1 does (`sub_14046F120`).
pub const SLACK: f32 = 20.0 * 0.05;

impl NpcBody {
    /// Its world matrix, by columns.
    pub fn matrix(&self) -> Mat64 {
        super::characters::matrix_of_pose(self.position, self.turn)
    }
}

impl Space {
    fn npc(&mut self, op: NpcOp) {
        if self.bullet.is_some() {
            self.bullet_character(super::characters::CharacterOp::Npc(op));
        }
    }

    /// The bodies of an NPC with its entity at `position`
    /// (`sub_1404415C0`), dynamic. What they meet is
    /// [`Space::npc_flags`]'s to set.
    pub fn add_npc(&mut self, position: [f64; 3]) -> CharacterBodies {
        self.make_character(position, false)
    }

    /// The mover `sub_14043F9D0`: the bodies to an entity at `position`
    /// turned by `rotation`; with `stop` (vt+296, `sub_14043F980`) their
    /// velocities and spins 0 after it.
    pub fn move_npc(&mut self, bodies: CharacterBodies, position: [f64; 3], rotation: [f64; 4], stop: bool) {
        self.put_character(bodies, position, rotation, stop);
    }

    /// The ghosts after the bodies, as the entity follows them after a
    /// step (`sub_1404408A0`): the upper one to the standing capsule, the
    /// foot's to where the foot will be in a tick, unturned.
    pub fn npc_ghosts_follow(&mut self, bodies: CharacterBodies, standing: &NpcBody) {
        let foot = self.character_foot(bodies).map_or(standing.position, |(at, v)| [0, 1, 2].map(|i| at[i] + f64::from(v[i] as f32 / 60.0)));
        self.bullet_npc_ghosts(bodies, (standing.position, standing.turn), foot);
    }

    /// The collision flags of the three bodies (`sub_1404439A0`), standing,
    /// crouched, foot.
    pub fn npc_flags(&mut self, bodies: CharacterBodies, flags: [i32; 3]) {
        self.npc(NpcOp::Flags { bodies, flags });
    }

    /// Their masses (`sub_140441480`), in the same order.
    pub fn npc_masses(&mut self, bodies: CharacterBodies, masses: [f32; 3]) {
        self.npc(NpcOp::Masses { bodies, masses: masses.map(f64::from) });
    }

    /// The two capsules' angular factor and spin 0 (`sub_140441480(.., 1)`).
    pub fn npc_upright(&mut self, bodies: CharacterBodies) {
        self.npc(NpcOp::HoldUpright { bodies });
    }

    /// A body's velocity (`sub_1401084B0`), its spin kept.
    pub fn npc_velocity(&mut self, body: BodyId, velocity: [f32; 3]) {
        self.npc(NpcOp::Velocity { body, velocity: velocity.map(f64::from) });
    }

    /// The foot's spin and angular factor (`sub_140108580`,
    /// `sub_140109040`), and it is roused: how a character walks.
    pub fn npc_roll_foot(&mut self, foot: BodyId, spin: [f32; 3], factor: f32) {
        self.npc(NpcOp::Spin { body: foot, spin: spin.map(f64::from), factor: f64::from(factor) });
    }

    /// A body's damping (`sub_140108710`).
    pub fn npc_damping(&mut self, body: BodyId, linear: f32, angular: f32) {
        self.npc(NpcOp::Damping { body, linear: f64::from(linear), angular: f64::from(angular) });
    }

    /// A force at a body's centre for the next step (`sub_140108650`).
    pub fn npc_push(&mut self, body: BodyId, force: [f32; 3]) {
        self.npc(NpcOp::Force { body, force: force.map(f64::from) });
    }

    /// The body of an animal of the sea on the host (`sub_14044E0C0`): a
    /// capsule along its Y in Bullet's own groups, made at its place and
    /// then turned.
    pub fn add_animal(&mut self, radius: f32, length: f32, mass: f32, at: &Mat64) -> BodyId {
        self.add_living(Form::Capsule { radius: f64::from(radius), length: f64::from(length) }, mass, None, at)
    }

    /// A fish's body on the host (`sub_140478660`): a capsule along its Y,
    /// or a crab's box by its half sizes; both weigh 10, in groups 1 / 7.
    pub fn add_fish(&mut self, body: Result<(f32, f32), [f32; 3]>, at: &Mat64) -> BodyId {
        let form = match body {
            Ok((radius, length)) => Form::Capsule { radius: f64::from(radius), length: f64::from(length) },
            Err(half) => Form::Box { half: half.map(f64::from) },
        };
        self.add_living(form, 10.0, Some((1, 7)), at)
    }

    fn add_living(&mut self, form: Form, mass: f32, groups: Option<(i32, i32)>, at: &Mat64) -> BodyId {
        let (position, rotation) = super::characters::pose_of_matrix(at);
        let body = rapier3d_f64::prelude::RigidBodyBuilder::kinematic_position_based().translation(rapier3d_f64::prelude::Vector::new(position[0], position[1], position[2]));
        let stand_in = BodyId(self.world.bodies.insert(body));
        self.npc(NpcOp::Animal { stand_in, form, mass: f64::from(mass), groups, position, rotation });
        stand_in
    }

    /// A creature's bodies on the host (`sub_14046E230`): the trunk, groups
    /// 2368 / 223, on two balls of 0.95 of its radius and a tenth of its
    /// mass with friction 2.5, hung under it by their middles; none meets
    /// another.
    pub fn add_creature(&mut self, build: Build, at: &Mat64) -> CreatureBodies {
        let (position, rotation) = super::characters::pose_of_matrix(at);
        let mut stand_in = || {
            let body = rapier3d_f64::prelude::RigidBodyBuilder::kinematic_position_based().translation(rapier3d_f64::prelude::Vector::new(position[0], position[1], position[2]));
            BodyId(self.world.bodies.insert(body))
        };
        let bodies = CreatureBodies { trunk: stand_in(), feet: [stand_in(), stand_in()] };
        self.npc(NpcOp::Creature { bodies, build, position, rotation });
        bodies
    }

    /// They go.
    pub fn remove_creature(&mut self, bodies: CreatureBodies) {
        for body in [bodies.feet[0], bodies.feet[1], bodies.trunk] {
            self.remove(body);
        }
    }

    /// The mover `sub_14046DC50`: the trunk there, and the balls under it,
    /// before and behind along the world's Z however it is turned.
    pub fn move_creature(&mut self, bodies: CreatureBodies, build: Build, at: &Mat64) {
        let (position, rotation) = super::characters::pose_of_matrix(at);
        self.npc(NpcOp::Place { body: bodies.trunk, position, rotation });
        for (foot, side) in bodies.feet.into_iter().zip([-1.0, 1.0]) {
            // The original leaves the balls' own 0.05 of its radius out.
            let under = f64::from(build.under - build.radius * 0.05);
            let position = [position[0], position[1] - under, position[2] + side * f64::from(build.length * 0.5)];
            self.npc(NpcOp::Place { body: foot, position, rotation });
        }
    }

    /// The ghost that tells whether it stands goes with its trunk
    /// (`sub_14046EAF0`), after every step.
    pub fn creature_ghost_follows(&mut self, bodies: CreatureBodies, build: Build) {
        let Some(b) = self.npc_body(bodies.trunk) else { return };
        let leg = (build.under - build.radius * 0.05) - 0.059_999_999;
        let at = [b.position[0], b.position[1] + f64::from(-leg - 0.150_000_01), b.position[2]];
        self.bullet_creature_ghost(bodies.trunk, at, b.turn, build.lies);
    }

    /// Whether that touched anything in the last step (`+1032`).
    pub fn creature_grounded(&self, bodies: CreatureBodies) -> bool {
        !self.ghost_touches(super::Ghost(bodies.trunk.0, super::characters::FOOT_GHOST_SLOT)).is_empty()
    }

    /// The first body it touched (what `+1036..+1064` are read from).
    pub fn creature_stands_on(&self, bodies: CreatureBodies) -> Option<BodyId> {
        self.ghost_touches(super::Ghost(bodies.trunk.0, super::characters::FOOT_GHOST_SLOT)).iter().find_map(|t| t.body)
    }

    /// Whether something in its mouth is nothing to a creature's bodies
    /// (`sub_1404A2CE0`, `sub_1404A4520`).
    pub fn creature_ignores(&mut self, bodies: CreatureBodies, body: BodyId, on: bool) {
        for own in [bodies.trunk, bodies.feet[0], bodies.feet[1]] {
            if on {
                self.ignore_pair(own, body);
            } else {
                self.ignore_pair_off(own, body);
            }
        }
        self.npc(NpcOp::GhostIgnores { trunk: bodies.trunk, body, on });
    }

    /// A dead creature's own bodies (`sub_14046F120(.., 4)`): light, the
    /// trunk where it is put, and in nobody's way.
    pub fn lay_creature(&mut self, bodies: CreatureBodies) {
        self.npc(NpcOp::Slacken { bodies, flags: NO_RESPONSE, masses: [f64::from(SLACK), 1e-8, 1e-8] });
        self.npc(NpcOp::Still { body: bodies.trunk });
    }

    /// A creature that is carried (`slack`) or is let go of
    /// (`sub_14046F120`): what its bodies weigh, whether they push.
    pub fn slacken_creature(&mut self, bodies: CreatureBodies, build: Build, slack: bool) {
        let (flags, masses) = if slack {
            (NO_RESPONSE, [f64::from(SLACK), 1e-8, 1e-8])
        } else {
            (0, [build.mass, build.mass * 0.1, build.mass * 0.1].map(f64::from))
        };
        self.npc(NpcOp::Slacken { bodies, flags, masses });
    }

    /// The trunk's spin and its angular factor by axis (`sub_140108580`,
    /// `sub_1401090F0`).
    pub fn turn_creature(&mut self, trunk: BodyId, spin: [f32; 3], factor: [f32; 3]) {
        self.npc(NpcOp::TurnBy { body: trunk, spin: spin.map(f64::from), factor: factor.map(f64::from) });
    }

    /// A force for the next step at a point counted from a body's centre
    /// (`sub_140108650`, `sub_140108CB0`).
    pub fn npc_push_at(&mut self, body: BodyId, force: [f32; 3], at: [f32; 3]) {
        self.npc(NpcOp::ForceAt { body, force: force.map(f64::from), at: at.map(f64::from) });
    }

    /// Holds `to` fast on an animal's body (`sub_140107400`): a frame of
    /// each on the other's. One at a time.
    pub fn tie_animal(&mut self, body: BodyId, to: BodyId, frames: [Mat64; 2]) {
        self.npc(NpcOp::Tie { body, to, frames });
    }

    /// Hangs a fish on a hook by a ball joint (`sub_140107600`), a point of
    /// the hook's body on one of the fish's; [`Space::untie_animal`] of the
    /// fish's body takes it off.
    pub fn hang_fish(&mut self, body: BodyId, on: BodyId, pivots: [[f64; 3]; 2]) {
        self.npc(NpcOp::Hang { body, on, pivots });
    }

    /// `sub_140107560`.
    pub fn untie_animal(&mut self, body: BodyId) {
        self.npc(NpcOp::Untie { body });
    }

    /// `sub_140108B40`.
    pub fn npc_rouse(&mut self, body: BodyId) {
        self.npc(NpcOp::Rouse { body });
    }

    /// How far along its Y the crouched capsule holds the standing one
    /// (`+1512`, `sub_140109CB0`) and where on the standing one the foot
    /// hangs (`+1504`, `sub_140109DD0`): a swimmer's legs come up.
    pub fn npc_limbs(&mut self, bodies: CharacterBodies, crouched: f64, foot: f64) {
        self.npc(NpcOp::Limbs { bodies, crouched, foot });
    }

    /// The seat's constraint gone, the masses 12.5, 12.5, 25 and the
    /// capsules upright again (`sub_14049E010` with `sub_140441480(.., 1)`).
    /// The flags are the caller's.
    pub fn unseat_npc(&mut self, bodies: CharacterBodies) {
        self.npc(NpcOp::Unseat { bodies });
    }

    /// It is carried (`sub_1404A0B50`): its standing capsule fixed on the
    /// carrier's, place on place; its weight is the caller's to take off.
    pub fn carry_npc(&mut self, bodies: CharacterBodies, by: CharacterBodies) {
        self.npc(NpcOp::Carry { bodies, by });
    }

    /// Where before its carrier it is held (`sub_140443A90`).
    pub fn hold_npc_ahead(&mut self, bodies: CharacterBodies, ahead: [f32; 3]) {
        self.npc(NpcOp::HoldAhead { bodies, ahead: ahead.map(f64::from) });
    }

    /// The carrier's hold gone (`+8496`).
    pub fn put_npc_down(&mut self, bodies: CharacterBodies) {
        self.npc(NpcOp::PutDown { bodies });
    }

    /// Whether the constraint of a seat holds it: none does once the
    /// body it was on is gone.
    pub fn npc_seat_holds(&self, bodies: CharacterBodies) -> bool {
        self.is_tied(bodies.standing)
    }

    /// Whether [`Space::tie_animal`] or a seat holds a body.
    pub fn is_tied(&self, body: BodyId) -> bool {
        self.bullet_seat_holds(body)
    }

    /// A body as its wrapper holds it after the last step. `None` without
    /// Bullet.
    pub fn npc_body(&self, body: BodyId) -> Option<NpcBody> {
        self.bullet_npc_body(body)
    }

    /// Whether the ghost above the standing capsule (`+1168`) touches
    /// anything: no room to stand up.
    pub fn npc_head_blocked(&self, bodies: CharacterBodies) -> bool {
        !self.ghost_touches(super::Ghost(bodies.standing.0, super::characters::UPPER_GHOST_SLOT)).is_empty()
    }

    /// The way a turn's Y points.
    pub fn up_of(turn: [f64; 4]) -> [f64; 3] {
        axis(turn, 1)
    }
}
