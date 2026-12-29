//! The players' characters in the host's physics
//! (`reference/notes/read_characters_objects.md` 1, 2.7, 6, 7, 8; `sw_core::space::characters`).
//!
//! The host makes the bodies of a character's entity for every player in
//! the game (`sub_140441680` -> `sub_1403ED840` with `keep_still`: a
//! remote player's are kinematic and meet nothing) and moves them where
//! its client says it is: the event `set_peer_transform` (11) the host
//! relays every 10 ticks reaches its own peer too, whose apply (case 0xB
//! of `sub_1406A2AD0`) keeps the entity's last place as the one before
//! (`+536..+564`), the new one (`+568..+596`: a place and the vehicle and
//! body it is given in, 0 for the world), and starts a count (`+9116 = 0`,
//! of `+9112 = 10` ticks, `game+840572`). Each tick of the game
//! (`sub_1405BF0C0` -> `sub_1405DB6B0`) then, for a character that is no
//! NPC (`+648`) and not this peer's own (`+9144`), counts one more, puts
//! both places in the world by the current transforms of their bodies
//! (`c_vehicle_local_container` vt+0, `sub_140459200`: the rigid of a
//! loaded vehicle's body), and when both are found and the entity is not
//! in state 6 nor seated (`+8448`), moves it to `a + (b - a) t`, `t =
//! clamp(count / 10, 0, 1)` (vt+296 = `sub_1403EBC00`: `sub_1403EBC50`,
//! then the bodies' velocities 0).
//!
//! An entity is made with both places at its object's place and a count
//! of 1 tick (`sub_1403E1700`: `+9112 = 1`; `sub_140441680`: `+536 =
//! +568 =` the object matrix's translation): until its client's first
//! transform comes, the host keeps a character where it was made.
//!
//! The entity's matrix is turned only by sitting down (vt+312 =
//! `sub_1403EC9D0` from `sub_140449740`); getting up on the host leaves
//! that turn (`sub_14044A400` turns it back only for NPCs and the peer's
//! own).
//!
//! The bones' hit boxes (`read_characters_objects.md` 7,
//! `sw_core::skeleton`): the entity's skeleton is read from the game's
//! `meshes/survivor_male.anim` or `survivor_female.anim` (`sub_1403E44C0`);
//! `sub_1403ED840` makes a capsule ghost per bone that has a hit box
//! (`sub_1403EE2A0`), posed with the clips the controller plays, and the
//! mover poses them again each time it moves the entity
//! (`sub_1403EBC50`). The entity tick (`sub_1403E6FA0`) binds the clips
//! on its first run, keeps the facing within a radian of where the client
//! says its player looks (event 7) and plays the clips of the state its
//! client says (event 12, case 0xC of `sub_1406A2AD0`). A seated
//! character (`+8448`) is not moved by the host's mover after it was put
//! at the seat (`sub_140449740`): its standing capsule hangs on the
//! vehicle by the seat's constraint, and after every step the entity, its
//! ghosts and its hit boxes are put where the capsule is
//! (`sub_1403ECB20`).
//!
//! A dead character (`read_characters_objects.md` 8): event 100 on the
//! host's own copy (`sub_1405F8100`), or a health of 0 or less seen by
//! `sub_1405DB6B0` for one that does not sit, makes its ragdoll
//! (`sub_1403EE960`): the hit boxes go, and each bone that had one gets a
//! dynamic capsule of 12.5 kg (`sub_1403EEF40`) hung from the one above
//! by a cone twist, simulated by the host's Bullet. Rays and blasts meet
//! its capsules, so a dead body is still hit. The mover drags it after
//! the place the client keeps sending (horizontally, and vertically past
//! 0.8 m); the water lifts it (`sub_1403EB6E0`). Nothing of it is sent:
//! each peer has its own. Respawning (event 99, `sub_1405F7E20` ->
//! `sub_1403EE800`) takes it away and makes the hit boxes again.
//!
//! The characters that are no player's move by the host's physics: [`npc`].

mod company;
mod npc;

use std::collections::HashMap;
use std::sync::Arc;

use sw_core::hash::IdMap;
use sw_core::projectile::CharacterAt;
use sw_core::skeleton::{self, Animator, Mat64, Skeleton};
use sw_core::space::characters::{CAPSULE_MASS, FOOT_MASS};
use sw_core::space::{BodyId, CharacterBodies};

use super::{Physics, Vehicle};
use crate::sensing::{SonarBody, CAPSULES, SPHERES};

pub(in crate::physics) mod persons;

/// A place as event 11 gives it: in the world, or in a body of a vehicle.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub(crate) struct Place {
    pub position: [f64; 3],
    pub vehicle: u32,
    pub body: u32,
}

/// The ticks a relayed place is moved to over (`game+840572`).
const PERIOD: i32 = 10;

/// A seat as `sub_140449740` takes it: where its component is in its
/// body's grid (`seat+24..+32`), how the component is turned (`seat+48`,
/// three columns), and its definition's `seat_offset`, `seat_front`,
/// `seat_up`, `seat_render` (def+2000..+2056) and `seat_camera`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct SeatAt {
    pub vehicle: u32,
    pub body: u32,
    pub voxel: [i32; 3],
    pub rotation: [i32; 9],
    pub offset: [f32; 3],
    pub front: [f32; 3],
    pub up: [f32; 3],
    pub render: [f32; 3],
    /// `seat_camera`, `seat_pose` (4 is the harness) and
    /// `seat_health_per_sec`.
    pub camera: [f32; 3],
    pub pose: u32,
    pub heal: f32,
    /// Whether it takes its occupant's keys ([`has_controls`]).
    pub controls: bool,
}

/// Whether a seat takes the keys of who sits in it, so that they do not
/// swim (v1.15.33 0x140445A90: `seat+416` or `seat+864` is there, the
/// third number and the third on/off its component gives, 0x1402ADC70). The
/// passenger seats, the beds and the stretcher have neither.
fn has_controls(def: &sw_core::definition::ComponentDefinition) -> bool {
    let gives = |kind: u32| def.nodes.iter().filter(|n| n.is_output && n.kind == kind).count();
    gives(1) > 2 || gives(0) > 2
}

/// The seat at a voxel of a body of a vehicle as `sub_140449740` reads
/// it: the component of that body whose place (or one of whose cells) is
/// the voxel, how it is turned, and its definition's seat fields.
pub(crate) fn seat_at_of(vehicle: &Vehicle, body: u32, voxel: [i32; 3], catalog: &mut sw_core::definition::Catalog) -> Option<SeatAt> {
    let plans = vehicle.definition.component_plans.get(body as usize)?;
    let mut found = plans.iter().find(|c| c.position == voxel).and_then(|c| Some((c, catalog.get(&c.definition).ok()?)));
    if found.is_none() {
        found = plans.iter().find_map(|c| {
            let def = catalog.get(&c.definition).ok()?;
            def.voxels.iter().any(|v| c.place(v.position) == voxel).then_some((c, def))
        });
    }
    let (plan, def) = found?;
    Some(SeatAt {
        vehicle: vehicle.id,
        body,
        voxel: plan.position,
        rotation: plan.rotation,
        offset: def.seat_offset,
        front: def.seat_front,
        up: def.seat_up,
        render: def.seat_render,
        camera: def.seat_camera,
        pose: def.seat_pose,
        controls: has_controls(&def),
        heal: def.seat_health_per_sec,
    })
}

/// A character's entity on the host, as far as its bodies go.
#[derive(Debug, Clone)]
struct Entity {
    /// The character's object id.
    id: u32,
    bodies: CharacterBodies,
    /// `+104`: where the entity is; `+8..+104` its matrix's turn (by
    /// columns).
    position: [f64; 3],
    turn: [f64; 9],
    /// `+536`, `+568`: the place before and the last one heard.
    before: Place,
    last: Place,
    /// `+9116` of `+9112`.
    count: i32,
    period: i32,
    /// A place heard since the last tick, applied at the next.
    heard: Option<Place>,
    /// The skeleton (none without the game's file), the controller,
    /// `+2152` the facing, `+9072` / `+9076` the look (yaw, pitch), the
    /// hit boxes by bone with their stand-ins, the head's bone
    /// (`entity+5560`), and whether it sits (`+8448`), with the seat's
    /// `seat_render` when it sat down where the host knows the seat.
    skeleton: Option<Arc<Skeleton>>,
    /// The first byte of the looks the skeleton was last read for.
    male: bool,
    animator: Animator,
    facing: [f32; 3],
    look: [f32; 2],
    hitboxes: Vec<(usize, BodyId)>,
    head: usize,
    seated: bool,
    seat_render: Option<[f32; 3]>,
    /// The seat it sat down in (`+8448`), as the host knows it.
    seat: Option<SeatAt>,
    /// `+1612`: the standing capsule's velocity as the entity tick last
    /// read it, `+1600` the one before.
    velocity: [f32; 3],
    velocity_before: [f32; 3],
    /// The object's health is 0 or less (`object+1012`).
    dead: bool,
    /// The ragdoll's bodies by bone (`+8424` ring, `+8440` its count), the
    /// root's first.
    ragdoll: Vec<(usize, BodyId)>,
    /// `+1548` how deep in the water, `+1556` the water's height, and the
    /// water's flow there as the water block keeps it (`v294`).
    wet: f32,
    water_height: f32,
    flow: [f32; 3],
    /// `+608`: afloat at the surface (1 when the entity is made,
    /// `sub_1403E1700`); what its player holds down.
    afloat: bool,
    keys: Keys,
    outfit: u32,
    /// `+1624`: how much it swims, 0 to 1, and as its legs show it.
    swim: npc::Ease,
    swim_shown: f32,
    /// What one the server moves itself has besides.
    npc: Option<Box<npc::Npc>>,
    /// What its bodies weigh to a radar.
    weight: persons::Weight,
    tread: Tread,
}

/// What its feet make heard ([`Physics::heard`]).
#[derive(Debug, Clone, Default)]
struct Tread {
    /// `+8832`: ticks it walked since its last step.
    walked: u32,
    /// `+9016`, `+9020`: ticks since it was heard to jump and to land;
    /// `+9024`: those it was in the air; `+9000`: whether it stood.
    jumped: u32,
    landed: u32,
    air: u32,
    stood: bool,
    /// `+1496`: ticks until it may jump again.
    rests: u32,
}

/// How far a step, and a jump or a landing, are heard.
const STEP_HEARD: f32 = 5.0;
const JUMP_HEARD: f32 = 10.0;

/// What the session knows of a character with a live entity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Live {
    pub id: u32,
    /// Where its object is.
    pub position: [f64; 3],
    /// The first byte of its looks: which skeleton it has.
    pub male: bool,
    /// Where its client says it looks (yaw, pitch; event 7).
    pub look: [f32; 2],
    /// Whether it sits in a seat.
    pub seated: bool,
    /// Its object's health is 0 or less.
    pub dead: bool,
    /// What its player holds down (event 7 into the entity's input block,
    /// `+8992`).
    pub keys: Keys,
    /// `special_outfit_mesh` of its looks.
    pub outfit: u32,
    /// It is no player's (`object+296` not 0): the server moves it.
    pub npc: bool,
}

/// Of a character's input block (`+8992..`), what its walk reads: the
/// first word of buttons, the walking stick (`+9040`) and whether it is
/// analog (`+9056`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub(crate) struct Keys {
    pub buttons: u64,
    pub stick: [f32; 2],
    pub analog: bool,
    /// They go to the handheld remote control (`+10496`, v1.15.33
    /// `sub_140445A90`): the character walks not, as in a seat.
    pub taken: bool,
}

/// What the hands ask of their character: the first word of its buttons,
/// whether it sits, and whether it crouches (`+609`; UNVERIFIED: taken as
/// its client says, event 12, where the host works it out of the key).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct HandsOf {
    pub buttons: u64,
    /// The keys go to its remote control ([`Keys::taken`]).
    pub taken: bool,
    pub seated: bool,
    pub crouched: bool,
}

/// The facing `sub_140441680` gives a player's character after its bodies
/// are made: the way its object's matrix looks, (0, 0, -1) at a spawn.
const SPAWN_FACING: [f32; 3] = [0.0, 0.0, -1.0];

/// `entity+9264`: how far the facing may lag the look (1 rad).
const LAG: f32 = 1.0;

/// How far up or down the ragdoll may be from the entity before the mover
/// drags it (`sub_1403EBC50`, 0.800000011920929).
const RAGDOLL_SLACK: f64 = 0.800_000_011_920_929;

const IDENTITY3: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// The characters with bodies in the world.
#[derive(Debug, Default)]
pub(crate) struct Characters {
    list: Vec<Entity>,
    /// Where each is in the list.
    at: IdMap<usize>,
    /// Who carries whom, and who follows whom (`company`).
    carries: Vec<company::Carry>,
    trails: HashMap<u32, company::Trail>,
    /// The two skeletons as read from the game's files (woman, man), once.
    skeletons: [Option<Option<Arc<Skeleton>>>; 2],
}

impl Characters {
    fn index(&self, id: u32) -> Option<usize> {
        self.at.get(&id).copied()
    }

    fn get(&self, id: u32) -> Option<&Entity> {
        self.index(id).map(|i| &self.list[i])
    }

    fn get_mut(&mut self, id: u32) -> Option<&mut Entity> {
        self.index(id).map(|i| &mut self.list[i])
    }

    /// Their bodies as a sonar's ping meets them, but for those that sit
    /// (`sub_140326670`: an owner of kind 2 whose entity's `+8448` is set):
    /// two capsules and the foot's ball, and the capsules of a ragdoll.
    pub(super) fn sonar_bodies(&self, lists: &mut [Vec<SonarBody>; 6]) {
        for e in self.list.iter().filter(|e| !e.seated) {
            lists[CAPSULES].extend([e.bodies.standing, e.bodies.crouched].map(|id| SonarBody::Living(id, CAPSULE_MASS)));
            lists[SPHERES].push(SonarBody::Living(e.bodies.foot, FOOT_MASS));
            lists[CAPSULES].extend(e.ragdoll.iter().map(|(_, id)| SonarBody::Living(*id, CAPSULE_MASS)));
        }
    }

    /// `sub_1403E44C0`: `meshes/survivor_male.anim` for a man, else
    /// `survivor_female.anim`, from the game's `rom`.
    fn skeleton(&mut self, rom: Option<&std::path::Path>, male: bool) -> Option<Arc<Skeleton>> {
        let slot = &mut self.skeletons[usize::from(male)];
        slot.get_or_insert_with(|| {
            let name = if male { "meshes/survivor_male.anim" } else { "meshes/survivor_female.anim" };
            let data = std::fs::read(sw_core::mods::file(rom?, name)).ok()?;
            Skeleton::parse(&data).map(Arc::new)
        })
        .clone()
    }
}

/// The skeleton read again over the one an entity has, as the original
/// does when its looks change (`sub_1405F79C0` -> `sub_1403E44C0`: the
/// other sex's file, `sub_1401B50D0`): the bone records are reallocated
/// only when their count differs (`sub_1406EA330`), and the hit box loop
/// writes the boxes of the bones the new file has, so a bone of the same
/// index that had a box keeps it (`bone+168`, `+176..+388` untouched): a
/// man made a woman keeps the man's elbow boxes on her elbows. The
/// ghosts are not made again (`sub_1403EE2A0` runs at the entity's birth
/// only): the old ones are posed by the new bones. The clips stay bound
/// to the old file's animation indices (`+9145`). Without the new file the
/// old skeleton stays.
fn reread_skeleton(old: Option<&Skeleton>, fresh: Option<Arc<Skeleton>>) -> Option<Arc<Skeleton>> {
    let Some(fresh) = fresh else { return old.cloned().map(Arc::new) };
    let Some(old) = old.filter(|o| o.bones.len() == fresh.bones.len()) else { return Some(fresh) };
    let mut merged = (*fresh).clone();
    for (bone, before) in merged.bones.iter_mut().zip(&old.bones) {
        if bone.hitbox.is_none() {
            bone.hitbox = before.hitbox.clone();
        }
    }
    Some(Arc::new(merged))
}

/// `v` turned by the rotation `q` (x, y, z, w), in doubles.
pub(super) fn turn64(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = q;
    let t = [2.0 * (y * v[2] - z * v[1]), 2.0 * (z * v[0] - x * v[2]), 2.0 * (x * v[1] - y * v[0])];
    [v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]), v[2] + w * t[2] + (x * t[1] - y * t[0])]
}

/// `a b` of two 3 x 3 by columns in floats (`sub_1400CA430`, its order of
/// sums).
pub(super) fn mul3(a: &[f32; 9], b: &[f32; 9]) -> [f32; 9] {
    std::array::from_fn(|k| {
        let (i, j) = (k / 3, k % 3);
        (b[3 * i + 1] * a[3 + j] + b[3 * i] * a[j]) + b[3 * i + 2] * a[6 + j]
    })
}

/// The 3 x 3 (by columns) of a turn (x, y, z, w).
fn matrix3(q: [f64; 4]) -> [f64; 9] {
    let m = sw_core::space::characters::matrix_of_pose([0.0; 3], q);
    [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]]
}

/// An entity's matrix by columns.
fn entity_matrix(turn: &[f64; 9], at: [f64; 3]) -> Mat64 {
    [turn[0], turn[1], turn[2], 0.0, turn[3], turn[4], turn[5], 0.0, turn[6], turn[7], turn[8], 0.0, at[0], at[1], at[2], 1.0]
}

/// The skeleton's frame for a seated character (`sub_1403E3910`, `+8448`
/// set): the standing capsule's matrix times a half turn about Y (cos and
/// sin of `(f64)(f32)pi`), moved by the seat's `seat_render` along the
/// capsule's axes.
fn seated_root(capsule: &Mat64, render: [f32; 3]) -> Mat64 {
    let (c, s) = (3.141_592_741_012_573f64.cos(), 3.141_592_741_012_573f64.sin());
    let mut half = skeleton::IDENTITY64;
    half[0] = c;
    half[2] = -s;
    half[8] = s;
    half[10] = c;
    let mut m = skeleton::mul64(capsule, &half);
    let r = render.map(f64::from);
    m[12] += (r[1] * capsule[4] + r[0] * capsule[0]) + r[2] * capsule[8];
    m[13] += (r[1] * capsule[5] + r[0] * capsule[1]) + r[2] * capsule[9];
    m[14] += (capsule[6] * r[1] + capsule[2] * r[0]) + capsule[10] * r[2];
    m
}

/// `sub_14044FCB0` for a seat that is no harness on a rope: the
/// occupant's place in the component (`seat_offset`) and its turn, three
/// columns: `up x front`, `up`, `front`, both unit long.
pub(super) fn seat_frame(seat: &SeatAt) -> ([f32; 3], [f32; 9]) {
    let u = skeleton::normalized(seat.up);
    let f = skeleton::normalized(seat.front);
    let side = [f[2] * u[1] - f[1] * u[2], f[0] * u[2] - f[2] * u[0], f[1] * u[0] - f[0] * u[1]];
    (seat.offset, [side[0], side[1], side[2], u[0], u[1], u[2], f[0], f[1], f[2]])
}

/// Where a character sits: 0.45 m along the seat's up.
const LIFTED: [f32; 3] = [0.0, 0.449_999_99, 0.0];

/// `entity+9320`: how far a tick of walking nudges the facing (0.1).
const TURN: f32 = 0.1;

/// The look as a 3 x 3 by columns (`sub_1403EB540` with `+9072`, `+9076`:
/// `RotY(yaw) RotX(pitch)`, `sub_1400CA430`).
fn look_matrix(look: [f32; 2]) -> [f32; 9] {
    let (cy, sy) = (look[0].cos(), look[0].sin());
    let (cp, sp) = (look[1].cos(), look[1].sin());
    let yaw = [cy, 0.0, -sy, 0.0, 1.0, 0.0, sy, 0.0, cy];
    let pitch = [1.0, 0.0, 0.0, 0.0, cp, sp, 0.0, -sp, cp];
    mul3(&yaw, &pitch)
}

/// `(x, z)` unit long in the plane, or (1, 0).
fn flat2(x: f32, z: f32) -> [f32; 2] {
    let l = (z * z + x * x).sqrt();
    if l <= 0.0 {
        [1.0, 0.0]
    } else {
        [x / l, z / l]
    }
}

impl Entity {
    /// The body of its ragdoll the entity goes with (`+8424`, `+8544`).
    fn trunk(&self) -> Option<BodyId> {
        let which = self.npc.as_ref().map_or(0, |n| n.hangs_by);
        self.ragdoll.get(which).or(self.ragdoll.first()).map(|&(_, b)| b)
    }

    /// `sub_1403F1D10` for a remote player as far as the facing and the
    /// pace need it: the way its keys walk it (`+1532`, built afresh each
    /// tick: the analog stick, then the four walking keys, each through
    /// `sub_1403F32E0`; the jump key in the air adds 1 down) made unit
    /// long, and whether it walks at all (`+1520`, 0.13 of it times the
    /// pace, not 0). In a seat with controls it walks not (the seat takes
    /// the keys, `sub_1403F2780`). The jump key in the water sets it afloat
    /// (`+608`).
    fn walk(&mut self, grounded: bool) -> ([f32; 3], bool) {
        let b = self.keys.buttons;
        if b & 0x20 != 0 && self.wet > 0.0 && !self.afloat {
            self.afloat = true;
        }
        if self.keys_elsewhere() {
            return ([0.0; 3], false);
        }
        let mut w = [0.0f32; 3];
        if self.keys.analog {
            self.step_walk(&mut w, self.keys.stick, grounded);
        }
        let x = ((if b & 1 != 0 { -1.0 } else { 0.0 }) + 0.0) + if b & 2 != 0 { 1.0 } else { 0.0 };
        let y = ((if b & 8 != 0 { 1.0 } else { 0.0 }) + 0.0) + if b & 4 != 0 { -1.0 } else { 0.0 };
        self.step_walk(&mut w, [x, y], grounded);
        let under = self.animator.state == 6 && self.animator.under;
        if b & 0x20 != 0 && !grounded && !(self.afloat && under) {
            w = [w[0] + 0.0, w[1] - 1.0, w[2] + 0.0];
        }
        if (w[0] * w[0] + w[1] * w[1]) + w[2] * w[2] > 0.0 {
            w = skeleton::normalized(w);
        }
        // The pace (at least 0.2) and 0.13 keep the way; none walks not.
        (w, w.iter().any(|c| *c != 0.0))
    }

    /// Whether its keys go to its remote control or its seat, and it goes
    /// nowhere by them. In a seat without controls they are still its own.
    fn keys_elsewhere(&self) -> bool {
        self.keys.taken || self.seated && !(self.ragdoll.is_empty() && self.seat.is_some_and(|s| !s.controls))
    }

    /// How fast it goes the way it walks (v1.15.33 0x140445A90): the slow
    /// key before the fast one, by what it wears, 0.2 at least.
    fn pace(&self, grounded: bool) -> f32 {
        let b = self.keys.buttons;
        let outfit = match self.outfit {
            0xD | 0xE => 0.85,
            0x11 | 0x12 => 0.5,
            0x14 | 0x15 => 0.7,
            _ => 1.0,
        };
        let keys = if b & npc::SLOW != 0 {
            npc::CREEP
        } else if b & (npc::FAST | npc::BACK) == npc::FAST {
            if self.afloat || !grounded { npc::RUN_AFLOAT } else { npc::RUN }
        } else {
            1.0
        };
        f32::max(0.2, keys * outfit)
    }

    /// `sub_1403F32E0(entity, stick)` off a ladder: the stick through the
    /// look (`+1532 += L (x, 0, -y)`, `-y` no more than 0 in the water),
    /// flat when on the ground or deep in the water, along the look in
    /// the air, afloat under water or above 40 km.
    fn step_walk(&self, w: &mut [f32; 3], stick: [f32; 2], grounded: bool) {
        let [x, y] = stick;
        let ahead = if self.wet == 0.0 { y } else { y.min(0.0) };
        let deep = self.wet > 0.0 && !self.afloat;
        let swimming = self.afloat && self.animator.state == 6 && self.animator.under;
        let free = swimming || (!deep && !grounded) || self.position[1] > 40000.0;
        let l = look_matrix(self.look);
        let up = (l[1] * x + l[4] * 0.0) + -ahead * l[7];
        w[0] += (x * l[0] + l[3] * 0.0) + -ahead * l[6];
        w[1] += if free { up } else { up * 0.0 };
        w[2] += (l[2] * x + l[5] * 0.0) + -ahead * l[8];
    }
}

impl Physics {
    /// The characters that have a live entity now, by object id, with
    /// where each object is: one new here gets its bodies at that place
    /// (its entity is made there), one no longer listed loses them.
    pub(crate) fn keep_characters(&mut self, live: &[Live]) {
        let here: IdMap<()> = live.iter().map(|l| (l.id, ())).collect();
        if self.characters.list.iter().any(|e| !here.contains_key(&e.id)) {
            self.company_gone(live);
            // A rope a leaving character holds goes first, with the body it
            // hangs from (`ropes::Ropes::character_gone`).
            for e in self.characters.list.iter().filter(|e| !here.contains_key(&e.id)) {
                self.ropes.character_gone(e.id, &mut self.space);
            }
            let space = &mut self.space;
            self.characters.list.retain(|e| {
                let keep = here.contains_key(&e.id);
                if !keep {
                    // sub_1403EE0E0 -> sub_1403EE800: the ragdoll goes too.
                    for &(_, h) in e.hitboxes.iter().chain(&e.ragdoll) {
                        space.remove(h);
                    }
                    space.remove_character(e.bodies);
                }
                keep
            });
            self.characters.at = self.characters.list.iter().enumerate().map(|(i, e)| (e.id, i)).collect();
        }
        for l in live {
            if let Some(i) = self.characters.index(l.id).filter(|&i| self.characters.list[i].male != l.male) {
                let fresh = self.characters.skeleton(self.rom.as_deref(), l.male);
                let e = &mut self.characters.list[i];
                e.male = l.male;
                e.skeleton = reread_skeleton(e.skeleton.as_deref(), fresh);
                e.head = e.skeleton.as_ref().map_or(0, |s| s.bone("head") as usize);
            }
            if let Some(e) = self.characters.get_mut(l.id) {
                e.outfit = l.outfit;
                // Where it looks, its seat and its keys are the server's own.
                if e.npc.is_some() {
                    e.dead = l.dead;
                    continue;
                }
                e.look = l.look;
                if !l.seated {
                    // Got up (`sub_14044A400`): the seat's constraint goes.
                    if e.seated {
                        self.space.unseat_character(e.bodies);
                        e.weight.got_up();
                    }
                    e.seat_render = None;
                    e.seat = None;
                }
                e.seated = l.seated;
                e.dead = l.dead;
                e.keys = l.keys;
                continue;
            }
            if l.npc {
                self.want_ground(l.position);
            }
            let bodies = if l.npc { self.space.add_npc(l.position) } else { self.space.add_character(l.position) };
            let skeleton = self.characters.skeleton(self.rom.as_deref(), l.male);
            let head = skeleton.as_ref().map_or(0, |s| s.bone("head") as usize);
            let made = Place { position: l.position, vehicle: 0, body: 0 };
            let mut e = Entity {
                id: l.id,
                bodies,
                position: l.position,
                turn: IDENTITY3,
                before: made,
                last: made,
                count: 0,
                period: 1,
                heard: None,
                skeleton,
                male: l.male,
                animator: Animator::default(),
                facing: [0.0; 3],
                look: [0.0; 2],
                hitboxes: Vec::new(),
                head,
                seated: false,
                seat_render: None,
                seat: None,
                velocity: [0.0; 3],
                velocity_before: [0.0; 3],
                dead: l.dead,
                ragdoll: Vec::new(),
                wet: 0.0,
                water_height: 0.0,
                flow: [0.0; 3],
                afloat: true,
                keys: l.keys,
                outfit: l.outfit,
                swim: npc::Ease::default(),
                swim_shown: 0.0,
                npc: l.npc.then(|| Box::new(npc::Npc::new(l.look))),
                weight: Default::default(),
                tread: Tread::default(),
            };
            // sub_1403EE2A0, before the facing is set: the facing of
            // nothing, the clips not bound (animation 0 at 0).
            if let Some(s) = e.skeleton.clone() {
                let root = skeleton::root(e.position, skeleton::yaw_of(e.facing));
                for (bone, at, radius, height) in skeleton::hitboxes(&s, &e.animator, &root) {
                    e.hitboxes.push((bone, self.space.add_hitbox(radius, height, &at)));
                }
            }
            e.facing = SPAWN_FACING;
            e.look = l.look;
            e.seated = l.seated && !l.npc;
            self.characters.at.insert(l.id, self.characters.list.len());
            self.characters.list.push(e);
        }
    }

    /// Event 12 on the host's own copy: the state a character's client
    /// says its character is in, applied to its controller at once
    /// (`sub_1406A2AD0` case 0xC).
    pub(crate) fn hear_animation(&mut self, id: u32, state: u16, moving: u16, flags: [bool; 4]) {
        if let Some(e) = self.characters.get_mut(id) {
            e.animator.hear(state, moving, flags[0], flags[1], flags[2], flags[3]);
        }
    }

    /// Event 11 on the host's own copy: where a character's client says it
    /// is, from the next tick on.
    pub(crate) fn hear_character(&mut self, id: u32, place: Place) {
        if !place.position.iter().all(|v| v.is_finite()) {
            return;
        }
        if let Some(e) = self.characters.get_mut(id) {
            e.heard = Some(place);
        }
    }

    /// Event 100 `kill_character` on the host's own copy (`sub_1405F8100`):
    /// the health 0, and a character with no ragdoll yet that is not
    /// carried gets one (`sub_1403EE960`) - seated or not. A seated one's
    /// is made from its capsule as it rides the vehicle on the seat's
    /// fixed constraint (`seat+344`, 8.3), from the seated root of
    /// `sub_1403E3910`; the capsule is made kinematic again with the
    /// constraint left on it until the character gets up.
    pub(crate) fn kill_character(&mut self, vehicles: &[Vehicle], id: u32) {
        let Some(i) = self.characters.index(id) else { return };
        self.characters.list[i].dead = true;
        if !self.characters.list[i].ragdoll.is_empty() {
            return;
        }
        let _ = vehicles;
        self.make_ragdoll(i);
    }

    /// Event 99 `respawn_character` on the host's own copy
    /// (`sub_1405F7E20` -> `sub_1403EE800`): a ragdoll's bones go and the
    /// hit boxes are made again where the entity is.
    pub(crate) fn revive_character(&mut self, id: u32) {
        let Some(i) = self.characters.index(id) else { return };
        self.characters.list[i].dead = false;
        if self.characters.list[i].ragdoll.is_empty() {
            return;
        }
        let root = self.root_of(i);
        let e = &mut self.characters.list[i];
        if let Some(s) = e.skeleton.clone() {
            for (bone, at, radius, height) in skeleton::hitboxes(&s, &e.animator, &root) {
                e.hitboxes.push((bone, self.space.add_hitbox(radius, height, &at)));
            }
        }
        for (_, b) in std::mem::take(&mut e.ragdoll) {
            self.space.remove(b);
        }
    }

    /// Event 20 on the host's own copy, `sub_140449740`: the character
    /// sits down. Its entity is turned as the seat (the body's turn, the
    /// component's, the seat's own: `v103`) and moved to the seat's place
    /// lifted 0.45 m along the seat's up (vt+312, vt+296); the mover then
    /// poses its hit boxes once from the capsule's matrix (the seated
    /// branch of `sub_1403E3910`). Not where the host has not the
    /// vehicle's body in the world (the original's
    /// `*(seat+40)+1816` test).
    pub(crate) fn seat_character(&mut self, vehicles: &[Vehicle], id: u32, seat: &SeatAt) {
        let Some(i) = self.characters.index(id) else { return };
        let bodies = self.characters.list[i].bodies;
        // Getting up from a seat it sat in first (`sub_14044A400`).
        if self.characters.list[i].npc.is_some() {
            self.npc_gets_up(vehicles, id);
        } else if self.characters.list[i].seated {
            self.space.unseat_character(bodies);
        }
        self.characters.list[i].seated = true;
        let Some((turn, at)) = self.seat_place(vehicles, seat) else {
            // No rigid of the seat's body: the masses and flags only.
            self.space.seat_character(bodies, None);
            self.npc_sat_down(i);
            return;
        };
        let e = &mut self.characters.list[i];
        e.turn = turn;
        e.seat_render = Some(seat.render);
        e.seat = Some(*seat);
        self.mover(i, at);
        let on = self.seat_constraint(vehicles, seat);
        self.space.seat_character(bodies, on);
        self.npc_sat_down(i);
    }

    /// The seat's fixed constraint as `sub_140449740` makes it (`seat+344`,
    /// `sub_1400F6A80`): on the rigid of the seat's body, its frame turned
    /// as the component and the seat (`Orient R`, `sub_1400CA430`), at the
    /// seat's place lifted 0.45 m along its up, from the body's centre
    /// (`body+1824`) in floats as the original sums them; here in the
    /// frame of the piece the body is part of.
    fn seat_constraint(&self, vehicles: &[Vehicle], seat: &SeatAt) -> Option<(BodyId, Mat64)> {
        self.seat_frame_on(vehicles, seat, LIFTED, &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
    }

    /// The same for whoever sits `by` to the seat's side, up and front from
    /// its place, turned by `own_turn` in it.
    pub(in crate::physics) fn seat_frame_on(&self, vehicles: &[Vehicle], seat: &SeatAt, by: [f32; 3], own_turn: &[f32; 9]) -> Option<(BodyId, Mat64)> {
        let v = vehicles.iter().find(|v| v.id == seat.vehicle)?;
        let centre = *v.definition.centres.get(seat.body as usize)?;
        let b = self.places.of(seat.vehicle).map(|at| &self.bodies[at])?;
        let p = b.pieces.get(*b.piece_of.get(seat.body as usize)?)?;
        let (offset, own) = seat_frame(seat);
        let orient = seat.rotation.map(|v| v as f32);
        let rot = mul3(&mul3(&orient, &own), own_turn);
        let q = [0, 1, 2].map(|k| ((own[3 + k] * by[1] + own[k] * by[0]) + own[6 + k] * by[2]) + offset[k]);
        let local = [0, 1, 2].map(|k| ((q[1] * orient[3 + k] + q[0] * orient[k]) + q[2] * orient[6 + k]) + (seat.voxel[k] as f32 * 0.25 - centre[k]));
        let origin = [0, 1, 2].map(|k| f64::from(local[k]) + (f64::from(centre[k]) - p.centre[k]));
        let r = rot.map(f64::from);
        Some((p.id, [r[0], r[1], r[2], 0.0, r[3], r[4], r[5], 0.0, r[6], r[7], r[8], 0.0, origin[0], origin[1], origin[2], 1.0]))
    }

    /// Where `sub_140449740` puts a character that sits in `seat` (vt+312,
    /// vt+296): turned as the body, the component and the seat's own
    /// frame (`v103`), at the seat's place lifted 0.45 m along its up, in
    /// the world by the body's rigid as it is now.
    fn seat_place(&self, vehicles: &[Vehicle], seat: &SeatAt) -> Option<([f64; 9], [f64; 3])> {
        self.place_in_seat(vehicles, seat, LIFTED)
    }

    /// The same `by` to the seat's side, up and front from its place.
    pub(in crate::physics) fn place_in_seat(&self, vehicles: &[Vehicle], seat: &SeatAt, by: [f32; 3]) -> Option<([f64; 9], [f64; 3])> {
        let (origin, body_turn) = self.body_frame(vehicles, seat.vehicle, seat.body)?;
        let (offset, own) = seat_frame(seat);
        let orient = seat.rotation.map(|v| v as f32);
        let r = matrix3(body_turn).map(|v| v as f32);
        let turn = mul3(&mul3(&r, &orient), &own);
        // v55..v57: the seat's place lifted along its up (`own`'s second
        // column).
        let p = [0, 1, 2].map(|k| ((own[3 + k] * by[1] + own[k] * by[0]) + own[6 + k] * by[2]) + offset[k]);
        let g = [0, 1, 2].map(|k| ((p[1] * orient[3 + k] + p[0] * orient[k]) + p[2] * orient[6 + k]) + seat.voxel[k] as f32 * 0.25);
        let v = vehicles.iter().find(|v| v.id == seat.vehicle);
        let centre = v.and_then(|v| v.definition.centres.get(seat.body as usize)).copied().unwrap_or([0.0; 3]);
        let local = [0, 1, 2].map(|k| f64::from(g[k] - centre[k]));
        let w = turn64(body_turn, local);
        let at = [0, 1, 2].map(|k| origin[k] + w[k]);
        Some((turn.map(f64::from), at))
    }

    /// Where a body of a vehicle has its centre (the original's rigid's
    /// origin, `body+1824` of its grid) and how it is turned.
    fn body_frame(&self, vehicles: &[Vehicle], vehicle: u32, body: u32) -> Option<([f64; 3], [f64; 4])> {
        let v = vehicles.iter().find(|v| v.id == vehicle)?;
        let centre = *v.definition.centres.get(body as usize)?;
        let b = self.places.of(vehicle).map(|at| &self.bodies[at])?;
        let p = b.pieces.get(*b.piece_of.get(body as usize)?)?;
        let (at, turn) = self.space.pose64(p.id)?;
        let w = turn64(turn, [0, 1, 2].map(|k| f64::from(centre[k]) - p.centre[k]));
        Some(([0, 1, 2].map(|k| at[k] + w[k]), turn))
    }

    /// The tick's pass over the characters (`sub_1405DB6B0`'s part for a
    /// remote player): each is moved on toward its last place, and one
    /// whose health is gone and that does not sit falls as a ragdoll.
    pub(crate) fn move_characters(&mut self, vehicles: &[Vehicle]) {
        if self.characters.list.is_empty() {
            return;
        }
        let rooms = self.rooms(vehicles);
        for i in 0..self.characters.list.len() {
            if self.characters.list[i].npc.is_some() {
                self.npc_tick(i, vehicles, &rooms);
                let e = &self.characters.list[i];
                if e.dead && e.ragdoll.is_empty() && !e.seated && !e.npc.as_ref().is_some_and(|n| n.carried) {
                    self.make_ragdoll(i);
                }
                continue;
            }
            let inside = rooms.around(vehicles, self.head_of(i), self.characters.list[i].position);
            self.character_tick(i, inside.map(|room| (room.height, room.flow)));
            if let Some(place) = self.characters.list[i].heard.take() {
                let e = &mut self.characters.list[i];
                e.before = e.last;
                e.last = place;
                e.count = 0;
                e.period = PERIOD;
            }
            self.characters.list[i].count += 1;
            let e = self.characters.list[i].clone();
            let a = self.place_in_world(vehicles, e.before);
            let b = self.place_in_world(vehicles, e.last);
            if let (Some(a), Some(b), false) = (a, b, e.seated) {
                let t = f64::from((e.count as f32 / e.period as f32).max(0.0).min(1.0));
                let at = [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t);
                self.mover(i, at);
            }
            // The death test after the move (state 4 carried, 1 seated).
            let e = &self.characters.list[i];
            if e.dead && e.ragdoll.is_empty() && !e.seated {
                self.make_ragdoll(i);
            }
        }
        self.throws();
    }

    /// The mover `sub_1403EBC50` (and `sub_1403F04F0`): the entity to
    /// `at` (a place that is not finite leaves it), its bodies and ghosts
    /// after it, its hit boxes posed, and a ragdoll dragged after it when
    /// its root's body is further than a centimetre from the entity
    /// beyond 0.8 m up or down.
    fn mover(&mut self, i: usize, at: [f64; 3]) {
        if !at.iter().all(|v| v.is_finite()) {
            return;
        }
        let e = &mut self.characters.list[i];
        e.position = at;
        let (_, q) = sw_core::space::characters::pose_of_matrix(&entity_matrix(&e.turn, at));
        let bodies = e.bodies;
        self.space.place_character(bodies, at, q);
        self.pose_hitboxes(i);
        let e = &self.characters.list[i];
        let Some(root) = e.trunk() else { return };
        let Some((m, _)) = self.space.ragdoll_bone(root) else { return };
        let mut dy = e.position[1] - m[13];
        let dx = e.position[0] - m[12];
        let dz = e.position[2] - m[14];
        if dy < 0.0 {
            dy = (dy + RAGDOLL_SLACK).min(0.0);
        } else if dy > 0.0 {
            dy = (dy - RAGDOLL_SLACK).max(0.0);
        }
        if dx * dx + dy * dy + dz * dz <= 0.000_099_999_997_473_787_52 {
            return;
        }
        for &(_, b) in &e.ragdoll.clone() {
            if let Some((mut m, _)) = self.space.ragdoll_bone(b) {
                m[12] += dx;
                m[13] += dy;
                m[14] += dz;
                self.space.place_ragdoll_bone(b, &m);
            }
        }
    }

    /// The skeleton's frame as `sub_1403E3910(entity, .., 1, 1)` gives it
    /// for a remote player: from the standing capsule's matrix and the
    /// seat's `seat_render` when it sits, else at the entity turned by the
    /// facing's yaw.
    /// The standing capsule's matrix (its wrapper's `+24`) as Bullet left
    /// it: while seated it rides the vehicle on the seat's constraint;
    /// else (and without Bullet) where the mover last put it.
    fn capsule_matrix(&self, i: usize) -> Mat64 {
        let e = &self.characters.list[i];
        match self.space.ragdoll_bone(e.bodies.standing) {
            Some((m, _)) if e.seated => m,
            _ => entity_matrix(&e.turn, e.position),
        }
    }

    fn root_of(&self, i: usize) -> Mat64 {
        let e = &self.characters.list[i];
        match e.seat_render {
            Some(render) if e.seated => seated_root(&self.capsule_matrix(i), render),
            // Swimming under water (`+2164`, set when the entity is made,
            // `+608`, clip state 6, `+1141`): the entity's matrix turned
            // by the facing's yaw and pitch.
            _ if e.afloat && e.animator.state == 6 && e.animator.under => {
                let (yaw, pitch) = skeleton::yaw_pitch_of(e.facing);
                let r = look_matrix([yaw, pitch]).map(f64::from);
                let mut m = entity_matrix(&e.turn, e.position);
                for (k, at) in [0, 1, 2, 4, 5, 6, 8, 9, 10].into_iter().enumerate() {
                    m[at] = r[k];
                }
                m
            }
            _ => skeleton::root(e.position, skeleton::yaw_of(e.facing)),
        }
    }

    /// `sub_1403EE960`: the hit boxes go, and the ragdoll is made from the
    /// pose the controller plays now (`sub_1403EEF40`): the root bone's
    /// capsule with the entity's velocity of this tick (`+1612`), every
    /// other with that of the tick before (`+1600`), each hung from its
    /// parent's by a cone twist. Nothing without a skeleton whose root
    /// bone has a hit box.
    fn make_ragdoll(&mut self, i: usize) {
        let root = self.root_of(i);
        let e = &mut self.characters.list[i];
        for (_, h) in std::mem::take(&mut e.hitboxes) {
            self.space.remove(h);
        }
        // `+1448 = 1`, the capsules' angular factor and spin 0, flags 6 on
        // the three (`sub_1403EFC20`): a seated one's capsule is kinematic
        // again with the seat's constraint still on it (`seat+344` stays
        // until it gets up), which holds the vehicle where it is (the
        // original's).
        self.space.still_character(e.bodies);
        self.npc_fell(i);
        let e = &self.characters.list[i];
        let Some(s) = e.skeleton.clone() else { return };
        let bones = skeleton::ragdoll(&s, &e.animator, &root);
        let (made_at, now, before) = (e.position, e.velocity, e.velocity_before);
        let mut made: Vec<(usize, BodyId)> = Vec::with_capacity(bones.len());
        for (k, b) in bones.iter().enumerate() {
            let velocity = if k == 0 { now } else { before };
            let body = self.space.add_ragdoll_bone(b.radius, b.height, made_at, &b.pose, velocity);
            if let (Some(parent), Some(frames)) = (b.parent, b.frames) {
                self.space.add_ragdoll_joint(made[parent].1, body, frames, b.swing, b.twist);
            }
            made.push((b.bone, body));
        }
        self.characters.list[i].ragdoll = made;
    }

    /// The entity tick's part for a remote player (`sub_1403E6FA0`): the
    /// standing capsule's velocity kept (`+1600 = +1612`, `+1612 =` the
    /// wrapper's); the walk its keys ask for (`sub_1403F1D10`, below); the
    /// facing nudged by it (0x1403E9236..: afloat, toward the swim or the
    /// look; seated, the capsule's back, `-0.5` its Z; walking, back from
    /// the way it walks by `+9320` (0.1), the other way when that is more
    /// than 1.7278761 rad from the look: walking backward), then on its
    /// feet kept within `+9264` (1 rad) of the look; the controller's tick
    /// with the velocity (`sub_1401BA220`), the pace eased toward 1, or -1
    /// on the ground walking backward (`entity+1088 += (v - s) / 4`), the
    /// clips bound on the first tick the skeleton has animations
    /// (`sub_1401B7020`), the facing unit long, flat and 0.5 long when dry
    /// (`+1548` of the tick before), then the water (below). Returned is the
    /// way it goes by its keys, times its pace (`+1532`).
    fn character_tick(&mut self, i: usize, inside: Option<(f32, [f32; 3])>) -> [f32; 3] {
        let standing = self.characters.list[i].bodies.standing;
        let v = self.space.character_velocity(standing).map(|v| v as f32);
        let grounded = self.space.character_grounded(self.characters.list[i].bodies);
        let capsule = self.capsule_matrix(i);
        let e = &mut self.characters.list[i];
        e.velocity_before = e.velocity;
        e.velocity = v;
        let (walk, walking) = e.walk(grounded);
        // The end of `sub_140445A90`: its pace, and in the water it is held
        // back while it holds no key. A player on his feet is where his
        // client says.
        let pace = e.pace(grounded);
        let way = walk.map(|w| pace * w);
        if !walking && e.wet > 0.0 && (e.seated || e.npc.is_some()) && !e.keys_elsewhere() {
            self.space.npc_velocity(standing, v.map(|v| v * 0.899_999_98));
        }
        e.weight.tick(grounded && !e.seated && !e.keys.taken && !e.dead && e.keys.buttons & 0x50 == 0x10);
        let look = look_matrix(e.look);
        let mut facing = e.facing;
        let mut backward = false;
        if e.afloat {
            let still = (walk[0] * walk[0] + walk[1] * walk[1]) + walk[2] * walk[2] <= 0.009_999_999_8;
            let d = skeleton::normalized(if still { [look[6], look[7], look[8]] } else { walk });
            facing = [0, 1, 2].map(|k| facing[k] - TURN * d[k]);
        } else if e.seated {
            let c = capsule;
            facing = [0, 1, 2].map(|k| ((c[4 + k] * 0.0 + c[k] * 0.0) - c[8 + k] * 0.5) as f32);
        } else if walking && (walk[1] * walk[1] + walk[0] * walk[0]) + walk[2] * walk[2] > 0.000_000_119_209_29 {
            let d = skeleton::normalized(walk);
            let along = flat2(walk[0], walk[2]);
            let ahead = flat2((look[0] * 0.0 + look[3] * 0.0) + look[6], (look[5] * 0.0 + look[2] * 0.0) + look[8]);
            let mut j = skeleton::angle(along, ahead);
            while j >= std::f32::consts::PI {
                j += -6.283_185_5;
            }
            while j < -std::f32::consts::PI {
                j += 6.283_185_5;
            }
            let sign = if j < -1.727_876_1 || j > 1.727_876_1 {
                backward = true;
                -1.0
            } else {
                1.0
            };
            facing = [0, 1, 2].map(|k| facing[k] - (TURN * d[k]) * sign);
        }
        e.animator.tick(v);
        let pace = if e.animator.state != 4 || !backward { 1.0 } else { -1.0 };
        e.animator.speed = (pace - e.animator.speed) * 0.25 + e.animator.speed;
        if !e.animator.bound {
            if let Some(s) = e.skeleton.as_ref().filter(|s| !s.animations.is_empty()) {
                e.animator.bind(s, skeleton::RUN_FACTOR);
            }
        }
        let dry = e.wet == 0.0;
        if !e.seated {
            facing = skeleton::turn_facing(facing, e.look, LAG, dry);
        } else {
            let f = facing;
            let n = skeleton::normalized(if (f[1] * f[1] + f[0] * f[0]) + f[2] * f[2] < 0.000_099_999_997 { [0.0, 1.0, 0.0] } else { f });
            let (scale, y) = if dry { (0.5, 0.0) } else { (1.0, n[1]) };
            facing = [scale * n[0], scale * y, scale * n[2]];
        }
        e.facing = facing;
        self.water_tick(i, inside, way);
        self.tread(i, grounded, (walk[0] * walk[0] + walk[2] * walk[2]).sqrt() > 0.01);
        way
    }

    /// The end of `sub_14043AC90`: a step every half second it walks on dry
    /// ground, every quarter when it runs, and a landing after more than a
    /// third of a second in the air; and the jump (`sub_140447370`). Of a
    /// player only (`+648` is 0): nobody hears an NPC.
    fn tread(&mut self, i: usize, grounded: bool, walks: bool) {
        let e = &mut self.characters.list[i];
        if !e.ragdoll.is_empty() || e.npc.is_some() {
            return;
        }
        let at = e.position;
        let (buttons, t) = (e.keys.buttons, &mut e.tread);
        if walks && grounded && !e.seated && e.wet < 0.25 {
            t.walked += 1;
            let every = match (e.animator.crouched, buttons & npc::FAST != 0) {
                (true, _) => 50,
                (_, true) => 15,
                _ => 30,
            };
            if t.walked >= every {
                t.walked = 0;
                self.heard.push((at, STEP_HEARD));
            }
        }
        t.jumped += 1;
        t.landed += 1;
        let deep = e.wet > 0.5;
        if grounded {
            if !t.stood && t.landed > 5 && t.jumped > 5 && t.air > 20 {
                if !e.seated {
                    self.heard.push((at, JUMP_HEARD));
                }
                t.landed = 0;
            }
        } else if !deep {
            t.air += 1;
        }
        if t.stood || deep {
            t.air = 0;
        }
        t.stood = grounded;
        t.rests = t.rests.saturating_sub(1);
        if !e.keys.taken && buttons & npc::JUMP_UP != 0 && grounded && !e.seated && t.rests == 0 {
            (t.rests, t.jumped) = (30, 0);
            self.heard.push((at, JUMP_HEARD));
        }
    }

    /// The water block of the entity tick (0x1403E86E6..): how deep the
    /// entity's place is (`sub_1403EBAB0`: `+1548 = clamp(-((y - h) - 0.2)
    /// / 0.4, 0, 1)`), the water's height at its head (`+1556`), and the
    /// water's flow there times how deep the head is and `clamp(1 - (h -
    /// y) / 10, 0, 1)`. `inside`: the height of the water in the
    /// compartment the head is in (`sub_14039FDE0`) and how fast that
    /// compartment's body moves at the entity's place, in the sea's stead.
    ///
    /// Then, for a ragdoll, its lift (`sub_1403EB6E0`): each bone's capsule
    /// `k = clamp(0.5 - (y_i - h), 0, 1)` under, pushed at its centre by
    /// `(8 d.x, 8 d.y + 26, 8 d.z) k / n` times 60, `d` the flow less the
    /// root's velocity, `n` the bones. For any other the push on the
    /// standing capsule, `(2 k d.x, 2 k d.y + 12 k, 2 k d.z)` times 60 (9 k
    /// when afloat), and its damping; more than 0.25 deep the way it swims
    /// (`way`, its pace in it) pushes it too. An NPC's capsule feels that,
    /// and a seated one's with its vehicle: a driver under water in an open
    /// seat slows it. A player's on his feet does not, nor that of one
    /// somebody carries (`+652` 4); one that is dragged (6) does not swim.
    fn water_tick(&mut self, i: usize, inside: Option<(f32, [f32; 3])>, way: [f32; 3]) {
        let head = self.head_of(i)[1];
        let e = &self.characters.list[i];
        let y = e.position[1];
        let (under, h, flow) = match (inside, self.space.sea()) {
            (Some((h, flow)), _) => (h, h, flow),
            (None, Some(sea)) => {
                let w = sea.water(self.head_of(i));
                let k = clamp01(-((head - f64::from(w.height)) as f32 - 0.2) / 0.4);
                let fade = clamp01((1.0 - (f64::from(w.height) - head) / 10.0) as f32);
                (sea.water(e.position).height, w.height, w.velocity.map(|f| (fade * k) * f))
            }
            (None, None) => (0.0, 0.0, [0.0; 3]),
        };
        let k = clamp01(-((y - f64::from(under)) as f32 - 0.2) / 0.4);
        // How deep the head is, less steeply: its capsule's spin damping.
        let still = clamp01(-(((head - f64::from(h)) as f32 - 1.0) - 0.800_000_01) / 1.6);
        let e = &mut self.characters.list[i];
        let lift = if e.afloat { 9.0 } else { 12.0 } * k;
        e.wet = k;
        e.water_height = h;
        e.flow = flow;
        // LABEL_228: no longer afloat under 0.9 deep.
        if e.afloat && k < 0.899_999_98 {
            e.afloat = false;
        }
        // In the water, whoever it is, on his feet or not, its legs come up
        // over half a second, and go down again after it: a seated one's
        // foot is then off what it stood on.
        e.swim.to(if k > 0.0 { 1.0 } else { 0.0 });
        e.swim.step();
        let swim = e.swim.value;
        if swim != std::mem::replace(&mut e.swim_shown, swim) {
            self.space.npc_limbs(e.bodies, f64::from((0.449_999_988_079_071 - f64::from(swim) * 0.681_999_981_403_350_8) as f32), f64::from(swim * 0.639_999_99 - 0.639_999_99));
        }
        let (bodies, whole) = (e.bodies, e.ragdoll.is_empty());
        let (carried, dragged, cold) = e.npc.as_ref().map_or((false, false, 0.0), |n| (n.carried, n.dragged, n.harm.cold));
        if (e.seated || e.npc.is_some()) && !carried {
            if whole {
                let (v, drag) = (self.space.character_velocity(bodies.standing).map(|v| v as f32), k + k);
                let force = [
                    ((flow[0] - v[0]) * drag + 0.0) * 60.0,
                    (lift + (flow[1] - v[1]) * drag) * 60.0,
                    ((flow[2] - v[2]) * drag + 0.0) * 60.0,
                ];
                self.space.water_on_character(bodies, force, still * 0.899_999_98 + 0.050_000_001);
            }
            if k > 0.25 && !dragged && way != [0.0; 3] {
                // Less when cold (`+1796`), which the host does not have of
                // a player.
                let strength = (1.0 - cold) * 0.75 + 0.25;
                let force = [((way[0] * 3.5) * strength) * 60.0, ((way[1] * 12.0) * strength) * 60.0, ((way[2] * 3.5) * strength) * 60.0];
                self.space.npc_push(bodies.standing, force);
            }
        }
        if whole {
            return;
        }
        let ragdoll = e.ragdoll.clone();
        let Some((_, v)) = self.space.ragdoll_bone(ragdoll[0].1) else { return };
        let v = v.map(|c| c as f32);
        let d = [flow[0] - v[0], flow[1] - v[1], flow[2] - v[2]];
        let n = ragdoll.len() as f32;
        let (fx, fy, fz) = (d[0] * 8.0 + 0.0, d[1] * 8.0 + 26.0, d[2] * 8.0 + 0.0);
        for &(_, b) in &ragdoll {
            let Some((m, _)) = self.space.ragdoll_bone(b) else { continue };
            let under = -(((m[13] - f64::from(h)) as f32) - 0.5);
            let under = if under > 0.0 { under.min(1.0) } else { 0.0 };
            let force = [((fx * under) / n) * 60.0, ((fy * under) / n) * 60.0, ((fz * under) / n) * 60.0];
            self.space.push_ragdoll_bone(b, force);
        }
    }

    /// After the world's step (`sub_1404F67E0` -> `sub_140453980` ->
    /// `sub_1403ECB20`, `sub_1404408A0` of v1.15.33, which does it for every
    /// entity): the entity takes its standing capsule's matrix, and its
    /// ghosts and hit boxes go to where they will be a tick on by the
    /// foot's velocity. A player on his feet is where the mover put his
    /// capsule already; one that sits rides its vehicle; an NPC is where
    /// the step took it.
    pub(super) fn characters_follow(&mut self) {
        for i in 0..self.characters.list.len() {
            let e = &mut self.characters.list[i];
            if e.npc.is_some() {
                self.npc_after_step(i);
                continue;
            }
            if !e.seated {
                continue;
            }
            let Some((m, ahead)) = self.space.follow_character(e.bodies) else { continue };
            e.position = [m[12], m[13], m[14]];
            e.turn = [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]];
            self.pose_hitboxes_ahead(i, ahead);
        }
    }

    /// The hit boxes to where the mover leaves the entity
    /// (`sub_1403EBC50`): the skeleton's frame (`sub_1403E3910(.., 1, 1)`)
    /// times each bone's, times its box's offset.
    fn pose_hitboxes(&mut self, i: usize) {
        self.pose_hitboxes_ahead(i, [0.0; 3]);
    }

    fn pose_hitboxes_ahead(&mut self, i: usize, ahead: [f64; 3]) {
        let mut root = self.root_of(i);
        for k in 0..3 {
            root[12 + k] += ahead[k];
        }
        let e = &self.characters.list[i];
        let Some(s) = e.skeleton.as_ref() else { return };
        for (bone, at, _, _) in skeleton::hitboxes(s, &e.animator, &root) {
            if let Some(&(_, h)) = e.hitboxes.iter().find(|(b, _)| *b == bone) {
                self.space.place_hitbox(h, &at);
            }
        }
    }

    /// The character, and whether it is its head, whose hit box or
    /// ragdoll body a body id is (the head's hit box: `entity[149 + head
    /// bone]`, case 2 of `sub_1404A0A70`; a ragdoll's body is never the
    /// head's).
    pub(crate) fn hitbox_of(&self, body: BodyId) -> Option<(u32, bool)> {
        self.characters.list.iter().find_map(|e| {
            let hit = e.hitboxes.iter().find(|(_, h)| *h == body).map(|&(bone, _)| (e.id, bone == e.head));
            hit.or_else(|| e.ragdoll.iter().any(|(_, h)| *h == body).then_some((e.id, false)))
        })
    }

    /// Where each of a character's hit boxes is now (bone, centre), as
    /// they were last posed.
    #[cfg(test)]
    pub(crate) fn hitbox_centres(&self, id: u32) -> Vec<(usize, [f64; 3])> {
        let Some(e) = self.characters.get(id) else { return Vec::new() };
        e.hitboxes.iter().filter_map(|&(b, h)| Some((b, self.space.frame(h)?.centre))).collect()
    }

    /// Where each body of a character's ragdoll is now (bone, centre).
    #[cfg(test)]
    pub(crate) fn ragdoll_centres(&self, id: u32) -> Vec<(usize, [f64; 3])> {
        let Some(e) = self.characters.get(id) else { return Vec::new() };
        e.ragdoll.iter().filter_map(|&(b, h)| self.space.ragdoll_bone(h).map(|(m, _)| (b, [m[12], m[13], m[14]]))).collect()
    }

    /// Where a character's standing capsule is as Bullet has it.
    #[cfg(test)]
    pub(crate) fn capsule_centre(&self, id: u32) -> Option<[f64; 3]> {
        let e = self.characters.get(id)?;
        self.space.ragdoll_bone(e.bodies.standing).map(|(m, _)| [m[12], m[13], m[14]])
    }

    /// A character's facing (`+2152`) and pace (`+1088`).
    #[cfg(test)]
    pub(crate) fn facing_and_pace(&self, id: u32) -> Option<([f32; 3], f32)> {
        self.characters.get(id).map(|e| (e.facing, e.animator.speed))
    }

    /// The bone index of a character's head.
    #[cfg(test)]
    pub(crate) fn head_bone(&self, id: u32) -> Option<usize> {
        self.characters.get(id).map(|e| e.head)
    }

    /// A place in the world: as it is for the world (vehicle 0), else by
    /// the rigid of the vehicle's body, which must be in the world.
    pub(crate) fn place_in_world(&self, vehicles: &[Vehicle], place: Place) -> Option<[f64; 3]> {
        if place.vehicle == 0 {
            return Some(place.position);
        }
        let v = vehicles.iter().find(|v| v.id == place.vehicle)?;
        let centre = *v.definition.centres.get(place.body as usize)?;
        let b = self.places.of(place.vehicle).map(|at| &self.bodies[at])?;
        let p = b.pieces.get(*b.piece_of.get(place.body as usize)?)?;
        let (at, turn) = self.space.pose64(p.id)?;
        let grid = [0, 1, 2].map(|k| place.position[k] + f64::from(centre[k]) - p.centre[k]);
        let w = turn64(turn, grid);
        Some([0, 1, 2].map(|k| at[k] + w[k]))
    }

    /// `sub_140451120` from `sub_140451B20`: the rope a character holds
    /// (`+16392`) let go - its soft rope destroyed, its hooks let go at the
    /// next tick (`ropes::Ropes::character_gone`).
    pub(crate) fn character_lets_go_of_ropes(&mut self, id: u32) {
        self.ropes.character_gone(id, &mut self.space);
    }

    /// Where a character is and which way it faces.
    pub(super) fn stands_turned(&self, id: u32) -> Option<([f64; 3], [f64; 9])> {
        self.characters.get(id).map(|e| (e.position, e.turn))
    }

    /// How a character moves (`+1128`) and in what state it is (`+1132`).
    pub(crate) fn moves_as(&self, id: u32) -> Option<(u32, u32)> {
        self.characters.get(id).map(|e| (e.animator.moving, e.animator.state))
    }

    /// What it has in its hand, dropped (`sub_1406393D0`): at its right
    /// hand's bone (`+8040`), a tenth of a metre further the way it looks.
    /// UNVERIFIED: of one that lies down the original may take the hand of
    /// the ragdoll; here the hand of the clip it plays.
    pub(crate) fn hand_ahead(&self, id: u32) -> Option<Mat64> {
        let i = self.characters.index(id)?;
        let e = &self.characters.list[i];
        let mut m = skeleton::bone_at(e.skeleton.as_ref()?, &e.animator, &self.root_of(i), "right_hand")?;
        let look = look_matrix(e.look);
        for k in 0..3 {
            m[12 + k] += f64::from(look[6 + k] * 0.1);
        }
        Some(m)
    }

    /// How fast a character goes (`+1612`).
    pub(crate) fn character_goes(&self, id: u32) -> [f32; 3] {
        self.characters.get(id).map_or([0.0; 3], |e| e.velocity)
    }

    /// A character as its hands know it (`physics::carrying`), and what
    /// of its state they ask for.
    pub(super) fn hands_of(&self, id: u32) -> Option<(sw_core::carry::Hands, HandsOf)> {
        let e = self.characters.get(id)?;
        let hands = sw_core::carry::Hands { position: e.position, velocity: e.velocity, yaw: e.look[0], pitch: e.look[1] };
        Some((hands, HandsOf { buttons: e.keys.buttons, taken: e.keys.taken, seated: e.seated, crouched: e.animator.crouched }))
    }

    /// The standing body of a character's entity (`entity+1144`), what a
    /// rope it holds hangs from.
    pub(crate) fn character_standing(&self, id: u32) -> Option<BodyId> {
        self.characters.get(id).map(|e| e.bodies.standing)
    }

    /// A place given in body `body` of vehicle `vehicle`, in the world
    /// (`c_vehicle_local_container` vt+0 = `sub_140459200` and the body's
    /// matrix): what the original makes each peer's `+64` of when its
    /// client stands or sits in a vehicle (`sub_1406AC6E0`).
    pub(crate) fn body_point(&self, vehicles: &[Vehicle], vehicle: u32, body: u32, at: [f64; 3]) -> Option<[f64; 3]> {
        if vehicle == 0 {
            return None;
        }
        self.place_in_world(vehicles, Place { position: at, vehicle, body })
    }

    /// The mover `sub_1403EBC50` called on its own, as fast travel does on
    /// the host's copy (0x14069AED1): the entity and its bodies and hit
    /// boxes there at once. The places it was relayed stay, so the next
    /// tick moves it on toward the last of them, as before.
    pub(crate) fn move_character(&mut self, id: u32, at: [f64; 3]) {
        if !at.iter().all(|v| v.is_finite()) {
            return;
        }
        let Some(i) = self.characters.index(id) else { return };
        let bodies = self.characters.list[i].bodies;
        self.characters.list[i].position = at;
        self.space.place_character(bodies, at, [0.0, 0.0, 0.0, 1.0]);
        self.pose_hitboxes(i);
    }

    /// Event 85 `teleport_player` (or 99, which ends in it) applied by the
    /// host's own peer (`sub_1405FB620`): the entity moved there (vt+296,
    /// the mover with the velocities 0) and both places it was relayed
    /// (`+536`, `+568`) made that place in the world, so that it stays.
    /// Getting it out of its seat is the caller's (`sub_140451B20`).
    pub(crate) fn teleport_character(&mut self, id: u32, at: [f64; 3]) {
        self.move_character(id, at);
        if let Some(e) = self.characters.get_mut(id) {
            let place = Place { position: at, vehicle: 0, body: 0 };
            e.before = place;
            e.last = place;
        }
    }

    /// The character whose bodies, ghosts or ragdoll a body id is.
    pub(crate) fn character_of_body(&self, body: BodyId) -> Option<u32> {
        self.characters
            .list
            .iter()
            .find(|e| e.bodies.holds(body) || e.hitboxes.iter().chain(&e.ragdoll).any(|(_, h)| *h == body))
            .map(|e| e.id)
    }

    /// A character with bodies, as a blast or a round finds it.
    pub(crate) fn character_at(&self, id: u32, hurt: bool) -> Option<CharacterAt> {
        let e = self.characters.get(id)?;
        let f = self.space.frame(e.bodies.standing)?;
        // A seated one's capsule rides its seat (Bullet's place of it) and
        // weighs 2.5 kg (`sub_140449740`).
        // An NPC's is where the step left it.
        if let Some((m, _)) = self.space.ragdoll_bone(e.bodies.standing).filter(|_| e.seated || e.npc.is_some()) {
            let (capsule, q) = sw_core::space::characters::pose_of_matrix(&m);
            let turn = q.map(|v| v as f32);
            let mass = e.npc.as_ref().map_or(sw_core::space::characters::SEATED_MASS, |npc| npc.masses[0]);
            return Some(CharacterAt { position: e.position, capsule, turn, mass, hurt });
        }
        Some(CharacterAt { position: e.position, capsule: f.centre, turn: f.rotation, mass: CAPSULE_MASS, hurt })
    }

    /// The ids of the characters with bodies, in their order.
    pub(crate) fn character_ids(&self) -> Vec<u32> {
        self.characters.list.iter().map(|e| e.id).collect()
    }

    /// A line about a character for tools: its controller's state and
    /// pose, its facing, and where its hit boxes are.
    #[cfg(test)]
    pub(crate) fn character_summary(&self, id: u32) -> String {
        let Some(e) = self.characters.get(id) else { return String::new() };
        let boxes: Vec<String> = e
            .hitboxes
            .iter()
            .filter_map(|&(b, h)| {
                let c = self.space.frame(h)?.centre;
                Some(format!("{b}:({:.3},{:.3},{:.3})", c[0] - e.position[0], c[1] - e.position[1], c[2] - e.position[2]))
            })
            .collect();
        format!(
            "state {} moving {} pose {:?} facing {:?} look {:?} seated {} dead {} boxes {}",
            e.animator.state,
            e.animator.moving,
            e.animator.pose(),
            e.facing,
            e.look,
            e.seated,
            e.dead,
            boxes.join(" ")
        )
    }

    /// [`extinguisher`] of a character that is in the world.
    pub(crate) fn extinguisher(&self, id: u32) -> Option<([f64; 3], [f32; 3])> {
        self.characters.list.iter().find(|e| e.id == id).map(|e| extinguisher(e.look, e.velocity_before, e.position))
    }

    /// What an extinguisher that is on pushes who holds it back with
    /// (0x14063F630): 200 N, but by how high they are, of 40 km, where the
    /// thinning of the air must have been meant: near the ground next to
    /// nothing. A player's body goes by its client.
    pub(crate) fn extinguisher_kicks(&mut self, id: u32) {
        let Some(e) = self.characters.get(id).filter(|e| e.npc.is_some()) else { return };
        let (standing, force) = (e.bodies.standing, kick(e.look, e.position[1]));
        self.space.npc_push(standing, force);
    }

    /// Where a character's entity is (`+104`).
    pub(crate) fn character_position(&self, id: u32) -> Option<[f64; 3]> {
        self.characters.get(id).map(|e| e.position)
    }

    /// A force on a character's standing capsule for the next step, at a
    /// world point (`sub_1400F7C60`). A remote player's capsule is
    /// kinematic: Bullet moves it by nothing it is pushed with. An NPC's
    /// is dynamic.
    pub(crate) fn push_character(&mut self, id: u32, force: [f32; 3], at: [f64; 3]) {
        let Some(e) = self.characters.get(id) else { return };
        if e.npc.is_some() {
            let Some(body) = self.space.npc_body(e.bodies.standing) else { return };
            let from = [0, 1, 2].map(|k| (at[k] - body.position[k]) as f32);
            self.space.npc_push_at(e.bodies.standing, force, from);
            return;
        }
        self.space.push(e.bodies.standing, force.map(f64::from), at, sw_core::space::Wake::Never);
    }
}

/// Where a character's fire extinguisher throws from and how fast, metres
/// a tick (v1.15.33 `sub_14063F630`, item 10): its look tilted up by half a
/// radian, half a metre before the entity and a little up and to the side;
/// the character's own speed (`+1600`) is added to half a metre a tick, and
/// moves the mouth by its share along the throw (the original multiplies by
/// the dot of the two directions).
pub(crate) fn extinguisher(look: [f32; 2], v: [f32; 3], position: [f64; 3]) -> ([f64; 3], [f32; 3]) {
    let (m, along) = nozzle(look);
    let way = sw_core::projectile::normalized(v);
    let share = way[1] * along[1] + way[0] * along[0] + way[2] * along[2];
    let at = [0, 1, 2].map(|k| {
        f64::from(v[k] / 60.0) * f64::from(share) + f64::from(m[3 + k]) * 0.2 - f64::from(m[k]) * 0.15 + f64::from(m[6 + k]) * 0.5 + position[k]
    });
    (at, [0, 1, 2].map(|k| v[k] / 30.0 + along[k] * 0.5))
}

fn kick(look: [f32; 2], y: f64) -> [f32; 3] {
    let low = (1.0 - (y / 40_000.0) as f32).max(0.0).min(1.0);
    nozzle(look).1.map(|v| v * -200.0 * (1.0 - low))
}

/// The turn of an extinguisher held by who looks so, and the way it throws.
fn nozzle(look: [f32; 2]) -> ([f32; 9], [f32; 3]) {
    let (s, c) = (-0.5f32).sin_cos();
    let m = mul3(&look_matrix(look), &[1.0, 0.0, 0.0, 0.0, c, s, 0.0, -s, c]);
    (m, sw_core::projectile::normalized([m[6], m[7], m[8]]))
}

/// The game's clamp to 0..1 as the water block writes it: what is not
/// above 0 is 0, what is not below 1 is 1.
fn clamp01(v: f32) -> f32 {
    if v > 0.0 {
        if v >= 1.0 {
            1.0
        } else {
            v
        }
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::super::weapons::{Field, Range};
    use super::super::Physics;
    use super::{Live, Place};
    use sw_core::projectile::{Effect, Projectile, Projectiles, Target, NO_OWNER};

    /// What an extinguisher kicks with grows with the height: on the
    /// original server an NPC that sprayed for 400 ticks at 25 m stood where
    /// it had stood to the millimetre.
    #[test]
    fn an_extinguisher_kicks_only_high_up() {
        let size = |f: [f32; 3]| f.iter().map(|v| v * v).sum::<f32>().sqrt();
        assert!((size(super::kick([0.5, 0.1], 25.0)) - 0.125).abs() < 0.001);
        let (kick, thrown) = (super::kick([0.5, 0.1], 1e5), super::nozzle([0.5, 0.1]).1);
        assert!((0..3).all(|k| (kick[k] + thrown[k] * 200.0).abs() < 0.001), "{kick:?} {thrown:?}");
    }

    fn someone(id: u32, position: [f64; 3]) -> Live {
        Live { id, position, male: true, look: [0.0; 2], seated: false, dead: false, keys: super::Keys::default(), outfit: 0, npc: false }
    }

    /// The game's `rom` when it has the survivor's skeleton
    /// (`SW_GAME_ROM`); the tests that need it say so and pass without.
    fn rom_with_skeleton() -> Option<std::path::PathBuf> {
        let rom = std::path::PathBuf::from(std::env::var("SW_GAME_ROM").ok()?);
        if rom.join("meshes/survivor_male.anim").exists() {
            return Some(rom);
        }
        println!("physics: characters: no meshes/survivor_male.anim under SW_GAME_ROM, skipped");
        None
    }

    /// A round of ammunition 6 (kinetic, 0.1) at 800 m/s from `from`
    /// along `along`: what its ray met and the effects of its impact.
    fn shoot(physics: &mut Physics, from: [f64; 3], along: [f64; 3]) -> (Option<Target>, f32, Vec<Effect>) {
        let mut shots = Projectiles::default();
        let v = along.map(|c| (c * 800.0) as f32);
        shots.spawn(Projectile::new(6, 0, from, v, along.map(|c| c as f32), 0.0, NO_OWNER));
        for _ in 0..2 {
            let range = Range { physics: &*physics, vehicles: &[], weather: None };
            shots.fly(&range);
        }
        let first = shots.impacts.first().copied();
        let mut seed = 1;
        let mut out = Vec::new();
        let mut field = Field { physics, vehicles: &[], vehicle_damage: true, player_damage: true, npc_damage: true, seed: &mut seed, boxes: Default::default() };
        shots.process(&mut field, true, |_| false, &mut out);
        (first.and_then(|i| i.hit), first.map_or(0.0, |i| i.energy), out)
    }

    /// A player standing where its client says, its bones' hit boxes
    /// posed by the game's skeleton: a round at the height of its stomach
    /// hits it in the body, one at its head's in the head, each with
    /// `250 E` (case 2 of `sub_1404A0A70`); one beside it meets nothing.
    #[test]
    fn a_round_hits_a_standing_player_in_the_body_and_in_the_head() {
        use sw_core::space::{with_backend, Backend};
        let Some(rom) = rom_with_skeleton() else { return };
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(Some(rom), Vec::new());
            let at = [10.0, 50.0, 30.0];
            physics.keep_characters(&[someone(7, at)]);
            physics.hear_character(7, Place { position: at, vehicle: 0, body: 0 });
            for _ in 0..40 {
                physics.move_characters(&[]);
                physics.step(&mut [], 1);
            }
            let boxes = physics.hitbox_centres(7);
            assert_eq!(boxes.len(), 11, "{boxes:?}");
            let head = physics.head_bone(7).unwrap();
            let head_at = boxes.iter().find(|b| b.0 == head).unwrap().1;
            let stomach_at = boxes.iter().find(|b| b.0 == 1).unwrap().1;
            println!("physics: characters: head hit box at {head_at:?}, stomach at {stomach_at:?}");
            assert!(head_at[1] > at[1] + 0.5 && head_at[1] < at[1] + 0.9, "{head_at:?}");
            for (aim, head_shot) in [(stomach_at, false), (head_at, true)] {
                let (hit, energy, out) = shoot(&mut physics, [aim[0] - 5.0, aim[1], aim[2]], [1.0, 0.0, 0.0]);
                assert_eq!(hit, Some(Target::Character { id: 7, head: head_shot }), "{aim:?}");
                let hurt = out.iter().find_map(|e| match e {
                    Effect::HurtCharacter { id: 7, amount, head, explosive: false, .. } => Some((*amount, *head)),
                    _ => None,
                });
                println!("physics: characters: round at {aim:?}: energy {energy}, effects {out:?}");
                assert_eq!(hurt, Some((energy * 250.0, head_shot)));
                assert!((energy - 0.08).abs() < 0.002, "{energy}");
            }
            let (hit, _, _) = shoot(&mut physics, [at[0] - 5.0, at[1], at[2] + 1.0], [1.0, 0.0, 0.0]);
            assert_eq!(hit, None);
        });
    }

    /// The skeleton read again when the looks change (`sub_1403E44C0` from
    /// `sub_1405F79C0`): with as many bones, a bone the new file gives no
    /// box keeps the old one (the records are not made again); with
    /// another count, the new file's alone.
    #[test]
    fn a_skeleton_read_again_keeps_the_old_boxes_of_bones_the_new_has_none_on() {
        use sw_core::skeleton::{Bone, HitBox, Skeleton, IDENTITY, IDENTITY64};
        let bx = |r: f32| HitBox { offset: IDENTITY64, radius: r, height: 0.1, joint: [[0.0; 9]; 2], limits: [0.0; 2] };
        let bone = |name: &str, hitbox: Option<HitBox>| Bone { name: name.into(), local: IDENTITY, parent: u32::MAX, children: Vec::new(), hitbox };
        let man = Skeleton { bones: vec![bone("root", Some(bx(0.1))), bone("elbow", Some(bx(0.2)))], animations: Vec::new() };
        let woman = Skeleton { bones: vec![bone("root", Some(bx(0.3))), bone("elbow", None)], animations: Vec::new() };
        let made = super::reread_skeleton(Some(&man), Some(std::sync::Arc::new(woman.clone()))).unwrap();
        assert_eq!(made.bones[0].hitbox.as_ref().map(|h| h.radius), Some(0.3));
        assert_eq!(made.bones[1].hitbox.as_ref().map(|h| h.radius), Some(0.2), "the man's elbow box stays");
        let longer = Skeleton { bones: vec![bone("root", None), bone("elbow", None), bone("hand", None)], animations: Vec::new() };
        let made = super::reread_skeleton(Some(&man), Some(std::sync::Arc::new(longer))).unwrap();
        assert!(made.bones.iter().all(|b| b.hitbox.is_none()));
        let kept = super::reread_skeleton(Some(&woman), None).unwrap();
        assert_eq!(*kept, woman);
    }

    /// The original's weapons recording (`damage_weapons.md` 4.9): its
    /// character a woman (the first byte of her looks 0) whose client sent
    /// no state (event 12 with the peer's zeros: state 0, `seated_idle`
    /// on the standing root), rounds along x at her height + 0.5 from 3 m:
    /// the original met her head at local x 0.115 from +x and -0.109 from
    /// -x (event 102, head 1). With the game's woman the same, within a
    /// centimetre; a man is not met in the head there.
    #[test]
    fn rounds_meet_the_head_where_the_originals_did() {
        use sw_core::space::{with_backend, Backend};
        let Some(rom) = rom_with_skeleton() else { return };
        let at = [-56.565155, 24.946033, -0.520383];
        let shot = |male: bool| {
            with_backend(Backend::Bullet, || {
                let mut physics = Physics::new(Some(rom.clone()), Vec::new());
                let her = Live { male, ..someone(7, at) };
                for tick in 0..300 {
                    physics.keep_characters(&[her]);
                    if tick % 10 == 0 {
                        physics.hear_character(7, Place { position: at, vehicle: 0, body: 0 });
                        physics.hear_animation(7, 0, 0, [false; 4]);
                    }
                    physics.move_characters(&[]);
                    physics.step(&mut [], 1);
                }
                [1.0, -1.0].map(|side: f64| {
                    let from = [at[0] + 3.0 * side, at[1] + 0.5, at[2]];
                    let mut shots = Projectiles::default();
                    shots.spawn(Projectile::new(4, 0, from, [(-300.0 * side) as f32, 0.0, 0.0], [-side as f32, 0.0, 0.0], 0.0, NO_OWNER));
                    for _ in 0..2 {
                        let range = Range { physics: &physics, vehicles: &[], weather: None };
                        shots.fly(&range);
                    }
                    shots.impacts.first().map(|i| (i.hit, i.position[0] - at[0]))
                })
            })
        };
        let woman = shot(false);
        println!("physics: characters: the recording's rounds at a woman: {woman:?}");
        for (got, want) in woman.iter().zip([0.115, -0.109]) {
            let Some((hit, x)) = got else { panic!("{woman:?}") };
            assert_eq!(*hit, Some(Target::Character { id: 7, head: true }), "{woman:?}");
            assert!((x - want).abs() < 0.01, "{woman:?}");
        }
        let man = shot(true);
        println!("physics: characters: the same at a man: {man:?}");
        assert!(man.iter().all(|m| m.map_or(true, |(hit, _)| hit != Some(Target::Character { id: 7, head: true }))), "{man:?}");
    }

    /// Under Bullet with the game's skeleton: a player killed (event 100 on
    /// the host, `sub_1405F8100` -> `sub_1403EE960`) loses its hit boxes
    /// and gets a ragdoll of 11 capsules that falls, held together by its
    /// cone twists; the mover keeps it within 0.8 m below the place the
    /// client keeps sending and drags it after a new one; rounds meet its
    /// capsules (a body shot even at the head's: no ragdoll body is the
    /// head's hit box); respawning (event 99) takes it away and brings
    /// the hit boxes back.
    #[test]
    fn a_dead_player_falls_as_a_ragdoll_and_is_still_hit() {
        use sw_core::space::{with_backend, Backend};
        let Some(rom) = rom_with_skeleton() else { return };
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(Some(rom), Vec::new());
            let at = [0.0, 50.0, 0.0];
            physics.keep_characters(&[someone(7, at)]);
            physics.hear_character(7, Place { position: at, vehicle: 0, body: 0 });
            for _ in 0..20 {
                physics.move_characters(&[]);
                physics.step(&mut [], 1);
            }
            assert_eq!(physics.hitbox_centres(7).len(), 11);
            physics.kill_character(&[], 7);
            assert!(physics.hitbox_centres(7).is_empty());
            let start = physics.ragdoll_centres(7);
            assert_eq!(start.len(), 11, "{start:?}");
            assert_eq!(start[0].0, 0);
            // Dead for everybody: the server's health is 0 too.
            let dead = Live { dead: true, ..someone(7, at) };
            let mut lowest = f64::INFINITY;
            for _ in 0..12 {
                physics.keep_characters(&[dead]);
                physics.move_characters(&[]);
                physics.step(&mut [], 1);
                lowest = lowest.min(physics.ragdoll_centres(7)[0].1[1]);
            }
            println!("physics: characters: ragdoll root from {:.3} to {lowest:.3} in 12 ticks", start[0].1[1]);
            assert!(lowest < start[0].1[1] - 0.15, "{lowest} {start:?}");
            let gap = |r: &[(usize, [f64; 3])], a: usize, b: usize| {
                let (p, q) = (r[a].1, r[b].1);
                ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt()
            };
            for _ in 0..80 {
                physics.keep_characters(&[dead]);
                physics.move_characters(&[]);
                physics.step(&mut [], 1);
            }
            let now = physics.ragdoll_centres(7);
            println!("physics: characters: ragdoll after 1.5 s: {now:?}");
            // Held within 0.8 m below the entity, and a tick's fall: in the
            // air it keeps its speed (15 m/s after 1.5 s), the mover moves
            // it back up each tick.
            assert!(now[0].1[1] > at[1] - 0.8 - 0.3 && now[0].1[1] < at[1] + 0.01, "{now:?}");
            for k in 1..now.len() {
                for j in 0..k {
                    assert!((gap(&now, j, k) - gap(&start, j, k)).abs() < 0.6, "{j} {k} {now:?} {start:?}");
                }
            }
            // The client says it lies 6 m lower and 3 m aside.
            let lower = [3.0, 44.0, 0.0];
            for _ in 0..30 {
                physics.keep_characters(&[dead]);
                physics.hear_character(7, Place { position: lower, vehicle: 0, body: 0 });
                physics.move_characters(&[]);
                physics.step(&mut [], 1);
            }
            let now = physics.ragdoll_centres(7);
            assert!((now[0].1[0] - lower[0]).abs() < 0.05 && now[0].1[1] < lower[1] + 0.01 && now[0].1[1] > lower[1] - 0.8 - 0.4, "{now:?}");
            let head = physics.head_bone(7).unwrap();
            for (bone, aim) in [(0, now[0].1), (head, now.iter().find(|b| b.0 == head).unwrap().1)] {
                let (hit, energy, out) = shoot(&mut physics, [aim[0], aim[1], aim[2] - 5.0], [0.0, 0.0, 1.0]);
                println!("physics: characters: round at the ragdoll's bone {bone} ({aim:?}): {hit:?}, energy {energy}");
                assert_eq!(hit, Some(Target::Character { id: 7, head: false }), "{aim:?}");
                assert!(out.iter().any(|e| matches!(e, Effect::HurtCharacter { id: 7, head: false, .. })), "{out:?}");
            }
            physics.revive_character(7);
            assert!(physics.ragdoll_centres(7).is_empty());
            assert_eq!(physics.hitbox_centres(7).len(), 11);
        });
    }

    /// The water's push on the capsule of a player who sits is carried by
    /// the vehicle: under water it lifts a light craft until the drag holds
    /// it, also when they got in dry; in a dry cabin there is none however
    /// deep it is. In a seat without controls they swim with it, and hold it
    /// back while they hold no key; an NPC does as a player.
    #[test]
    fn the_water_pushes_a_vehicle_by_who_sits_in_it() {
        use super::super::Vehicle;
        use super::SeatAt;
        use sw_core::definition::{Catalog, ComponentDefinition, Surface, Voxel};
        use sw_core::space::{with_backend, Backend};
        use sw_proto::Transform;
        let mut catalog = Catalog::empty();
        let cell = || vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: cell(), buoyancy: Surface::squares([0; 3]), ..Default::default() });
        catalog.insert("weight", ComponentDefinition { class: 0, mass: 9.0, voxels: cell(), ..Default::default() });
        let part = |name: &str, [x, y, z]: [i32; 3]| format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        let shell: String = (-3i32..=3).flat_map(|x| (-1..=9).flat_map(move |y| (-3i32..=3).map(move |z| [x, y, z]))).filter(|c| c[0].abs() == 3 || c[2].abs() == 3 || c[1] == -1 || c[1] == 9).map(|c| part("01_block", c)).collect();
        let mut sit = |parts: &str, at: f64, controls: bool, npc: bool| {
            let text = format!("<vehicle><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies></vehicle>");
            let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
            let logic = definition.logic.take();
            let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, at, 0.0], ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(5) }];
            let mut physics = with_backend(Backend::Bullet, || Physics::new(None, Vec::new()));
            assert!(physics.add(&mut vehicles[0]));
            // On dry land before: not afloat.
            physics.keep_characters(&[Live { npc, ..someone(3, [0.0, 100.0, 0.0]) }]);
            physics.move_characters(&vehicles);
            let seat = SeatAt { vehicle: 5, body: 0, voxel: [0; 3], rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1], offset: [0.0; 3], front: [0.0, 0.0, 1.0], up: [0.0, 1.0, 0.0], render: [0.0; 3], camera: [0.0; 3], pose: 0, heal: 0.0, controls };
            physics.seat_character(&vehicles, 3, &seat);
            (physics, vehicles)
        };
        // How fast it goes up two seconds after it was put at -60.
        let mut climb = |at: f64| {
            let (mut physics, mut vehicles) = sit(&part("weight", [0; 3]), at, true, false);
            let id = physics.bodies[0].pieces[0].id;
            for tick in 0..120 {
                physics.move_characters(&vehicles);
                physics.step(&mut vehicles, tick);
            }
            let capsule = physics.characters.list[0].bodies.standing;
            (physics.space.character_velocity(capsule)[1], physics.space.mass_centre(id).unwrap()[1])
        };
        let (wet, dry, air) = (climb(-60.0), climb(3.0), climb(200.0));
        println!("physics: characters: got in under water {wet:?}, over it {dry:?}, in the air {air:?}");
        // 11.5 kg: 12 * 60 N less its weight over 2 * 60 a metre a second,
        // and the block's own drag.
        let up = (720.0 - 115.0) / 120.0;
        assert!(wet.0 > up - 0.3 && wet.0 < up, "{wet:?}");
        assert!(dry.1 > -2.0 && dry.1 < 0.5, "{dry:?}");
        assert!(air.0 < -10.0, "{air:?}");

        let (mut physics, vehicles) = sit(&shell, -60.0, true, false);
        physics.move_characters(&vehicles);
        assert_eq!(physics.characters.list[0].wet, 0.0);

        // Two seconds with the keys held, looking along +z: how fast the
        // capsule goes, and by what share the next tick without them slows
        // it at once.
        let mut swim_as = |npc: bool, controls: bool, buttons: u64, outfit: u32| {
            let (mut physics, mut vehicles) = sit(&part("weight", [0; 3]), -60.0, controls, npc);
            let capsule = physics.characters.list[0].bodies.standing;
            let hold = |physics: &mut super::Physics, buttons: u64| {
                let keys = super::Keys { buttons, ..Default::default() };
                physics.keep_characters(&[Live { seated: true, keys, outfit, npc, ..someone(3, [0.0; 3]) }]);
                if npc {
                    *physics.npc_input(0) = keys;
                }
            };
            for tick in 0..120 {
                hold(&mut physics, buttons);
                physics.move_characters(&vehicles);
                physics.step(&mut vehicles, tick);
            }
            let v = physics.space.character_velocity(capsule);
            hold(&mut physics, 0);
            physics.move_characters(&vehicles);
            (v, physics.space.character_velocity(capsule)[1] / v[1])
        };
        for (controls, buttons, outfit) in [(true, 1 << 2, 0), (false, 1 << 2 | 1 << 7, 0), (false, 1 << 2, 0x11)] {
            let (npc, player) = (swim_as(true, controls, buttons, outfit), swim_as(false, controls, buttons, outfit));
            println!("physics: characters: in a seat under water, an NPC {npc:?}, a player {player:?}");
            assert!((0..3).all(|k| (npc.0[k] - player.0[k]).abs() < 0.01) && (npc.1 - player.1).abs() < 1e-6, "{npc:?} {player:?}");
        }
        let mut swim = |controls: bool, buttons: u64, outfit: u32| swim_as(false, controls, buttons, outfit);
        let (driver, passenger) = (swim(true, 1 << 2, 0), swim(false, 1 << 2, 0));
        println!("physics: characters: ahead under water, a driver {driver:?}, a passenger {passenger:?}");
        assert!(driver.0[2].abs() < 0.05 && driver.1 == 1.0, "{driver:?}");
        // 3.5 against a drag of 2.
        assert!((passenger.0[2] - 1.75).abs() < 0.1 && (passenger.1 - 0.9).abs() < 1e-6, "{passenger:?}");
        let (slow, fast, suit) = (swim(false, 1 << 2 | 1 << 8, 0), swim(false, 1 << 2 | 1 << 7, 0), swim(false, 1 << 2, 0x11));
        println!("physics: characters: slowly {slow:?}, fast {fast:?}, in a diving suit {suit:?}");
        // Its legs are up and its foot on nothing: fast as one afloat.
        for (got, share) in [(slow, 0.2), (fast, 1.05), (suit, 0.5)] {
            assert!((got.0[2] / passenger.0[2] - share).abs() < 0.03, "{got:?} {share}");
        }
    }

    /// A player sits down (event 20 on the host, `sub_140449740`): its
    /// entity goes to the seat's place lifted 0.45 m along the seat's up,
    /// turned as the seat, and its hit boxes are posed once from the
    /// capsule's matrix and the seat's `seat_render` (`sub_1403E3910`);
    /// the vehicle then falls away and the entity and its hit boxes with it
    /// (`sub_1403ECB20`), so a round hits it where it is now.
    #[test]
    fn a_seated_players_hit_boxes_are_put_on_the_seat_and_go_with_it() {
        use super::super::Vehicle;
        use super::SeatAt;
        use sw_core::definition::{Catalog, ComponentDefinition, Voxel};
        use sw_core::space::{with_backend, Backend};
        use sw_proto::Transform;
        let Some(rom) = rom_with_skeleton() else { return };
        with_backend(Backend::Bullet, || {
            let cell = || vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
            let mut catalog = Catalog::empty();
            catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: cell(), ..Default::default() });
            catalog.insert("seat", ComponentDefinition { class: 0, mass: 1.0, voxels: cell(), ..Default::default() });
            // The seat turned a quarter about Y: its front, z, goes to +x.
            let text = "<vehicle><bodies><body unique_id=\"1\"><components><c><o r=\"1,0,0,0,1,0,0,0,1\"/></c>\
                        <c d=\"seat\"><o r=\"0,0,-1,0,1,0,1,0,0\"><vp x=\"2\" y=\"1\"/></o></c></components></body></bodies></vehicle>";
            let definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
            let transform = Transform { pos: [0.0, 20.0, 0.0], ..Transform::default() };
            let mut vehicles = vec![Vehicle { transform, definition, ..crate::vehicle::tests::small(5) }];
            let mut physics = Physics::new(Some(rom), Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            let start = [30.0, 50.0, 0.0];
            physics.keep_characters(&[someone(3, start)]);
            physics.hear_character(3, Place { position: start, vehicle: 0, body: 0 });
            for _ in 0..5 {
                physics.move_characters(&vehicles);
                physics.step(&mut vehicles, 1);
            }
            let seat = SeatAt {
                vehicle: 5,
                body: 0,
                voxel: [2, 1, 0],
                rotation: [0, 0, -1, 0, 1, 0, 1, 0, 0],
                offset: [0.0, 0.75, 0.0],
                front: [0.0, 0.0, 1.0],
                up: [0.0, 1.0, 0.0],
                render: [0.0, -0.85, -0.22],
                camera: [0.0; 3],
                pose: 0,
                controls: true,
                heal: 0.0,
            };
            physics.seat_character(&vehicles, 3, &seat);
            let sat = physics.character_position(3).unwrap();
            // The seat's cell (0.5, 0.25, 0) of the grid, 1.2 m up.
            let want = physics.place_in_world(&vehicles, Place { position: [0.5 - f64::from(vehicles[0].definition.centres[0][0]), 1.45 - f64::from(vehicles[0].definition.centres[0][1]), -f64::from(vehicles[0].definition.centres[0][2])], vehicle: 5, body: 0 }).unwrap();
            println!("physics: characters: sat down at {sat:?} (the seat's place {want:?})");
            assert!((0..3).all(|k| (sat[k] - want[k]).abs() < 1e-4), "{sat:?} {want:?}");
            let boxes = physics.hitbox_centres(3);
            assert_eq!(boxes.len(), 11);
            println!("physics: characters: seated hit boxes {boxes:?}");
            // The body is drawn 0.22 m behind the seat's front (-x now) and
            // 0.85 m down from the capsule: every box near the seat.
            for (_, c) in &boxes {
                let d = ((c[0] - (sat[0] - 0.22)).powi(2) + (c[1] - (sat[1] - 0.85)).powi(2) + (c[2] - sat[2]).powi(2)).sqrt();
                assert!(d < 1.6, "{c:?} {sat:?}");
            }
            let stomach = boxes.iter().find(|b| b.0 == 1).unwrap().1;
            // It sits: its client's places on the vehicle are not taken,
            // and the vehicle falls.
            let seated = Live { seated: true, ..someone(3, sat) };
            for _ in 0..60 {
                physics.keep_characters(&[seated]);
                physics.hear_character(3, Place { position: [0.5, 1.45, 0.0], vehicle: 5, body: 0 });
                physics.move_characters(&vehicles);
                physics.step(&mut vehicles, 1);
            }
            let fallen = physics.place_in_world(&vehicles, Place { position: [0.0; 3], vehicle: 5, body: 0 }).unwrap();
            println!("physics: characters: the vehicle's body is now at {fallen:?}");
            assert!(fallen[1] < want[1] - 2.0, "{fallen:?}");
            // The capsule rides the seat on its fixed constraint
            // (`seat+344`), 2.5 kg on the vehicle.
            let seat_now = physics.place_in_world(&vehicles, Place { position: [0.5 - f64::from(vehicles[0].definition.centres[0][0]), 1.45 - f64::from(vehicles[0].definition.centres[0][1]), -f64::from(vehicles[0].definition.centres[0][2])], vehicle: 5, body: 0 }).unwrap();
            let capsule = physics.capsule_centre(3).unwrap();
            println!("physics: characters: the seated capsule at {capsule:?}, the seat at {seat_now:?}");
            assert!((0..3).all(|k| (capsule[k] - seat_now[k]).abs() < 0.05), "{capsule:?} {seat_now:?}");
            // The entity is where the capsule is, the hit boxes a tick
            // ahead of it: some 10 m/s down after a second of falling.
            assert_eq!(physics.character_position(3), Some(capsule));
            let gone = capsule[1] - sat[1];
            for ((_, was), (_, is)) in boxes.iter().zip(physics.hitbox_centres(3)) {
                let lag = [is[0] - was[0], is[1] - was[1] - gone, is[2] - was[2]];
                assert!(lag[0].abs() < 0.05 && lag[2].abs() < 0.05 && lag[1] > -0.22 && lag[1] < -0.1, "{lag:?}");
            }
            let (hit, _, _) = shoot(&mut physics, [stomach[0], stomach[1], stomach[2] - 5.0], [0.0, 0.0, 1.0]);
            assert_eq!(hit, None);
            let (hit, _, _) = shoot(&mut physics, [stomach[0], stomach[1] + gone, stomach[2] - 5.0], [0.0, 0.0, 1.0]);
            assert_eq!(hit, Some(Target::Character { id: 3, head: false }));
            // Killed in the seat (event 100): the ragdoll is made where the
            // seat is now, not where it sat down.
            let seat_now = physics.place_in_world(&vehicles, Place { position: [0.5 - f64::from(vehicles[0].definition.centres[0][0]), 1.45 - f64::from(vehicles[0].definition.centres[0][1]), -f64::from(vehicles[0].definition.centres[0][2])], vehicle: 5, body: 0 }).unwrap();
            physics.kill_character(&vehicles, 3);
            assert!(physics.hitbox_centres(3).is_empty());
            let bones = physics.ragdoll_centres(3);
            assert_eq!(bones.len(), 11);
            println!("physics: characters: killed in the seat at {seat_now:?}: ragdoll {bones:?}");
            for (_, c) in &bones {
                let d = ((c[0] - (seat_now[0] - 0.22)).powi(2) + (c[1] - (seat_now[1] - 0.85)).powi(2) + (c[2] - seat_now[2]).powi(2)).sqrt();
                assert!(d < 1.6, "{c:?} {seat_now:?}");
            }
        });
    }

    /// The walk's nudges (`sub_1403F1D10`, `sub_1403F32E0`, the facing
    /// block of `sub_1403E6FA0`): looking along +z (yaw 0), holding the
    /// forward key (bit 2) keeps the facing (the way behind, -z) and the
    /// pace at 1; the backward key (bit 3) walks against the look, more
    /// than 1.7278761 rad from it, so in state 4 the pace eases to -1 and
    /// the facing stays; the right key (bit 1) walks along +x and turns
    /// the facing from it toward -x, as far as 1 rad from the look.
    #[test]
    fn walking_nudges_the_facing_and_backward_turns_the_pace() {
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            let at = [0.0, 50.0, 0.0];
            let with = |buttons: u64| Live { keys: super::Keys { buttons, ..Default::default() }, ..someone(4, at) };
            physics.keep_characters(&[with(0)]);
            physics.hear_animation(4, 4, 1, [false, false, true, false]);
            let run = |physics: &mut Physics, buttons: u64, ticks: usize| {
                for _ in 0..ticks {
                    physics.keep_characters(&[with(buttons)]);
                    physics.move_characters(&[]);
                    physics.step(&mut [], 1);
                }
                physics.facing_and_pace(4).unwrap()
            };
            let (f, pace) = run(&mut physics, 1 << 2, 30);
            println!("physics: characters: forward: facing {f:?}, pace {pace}");
            assert!((f[2] + 0.5).abs() < 1e-4 && f[0].abs() < 1e-4 && (pace - 1.0).abs() < 1e-3, "{f:?} {pace}");
            let (f, pace) = run(&mut physics, 1 << 3, 30);
            println!("physics: characters: backward: facing {f:?}, pace {pace}");
            assert!((f[2] + 0.5).abs() < 1e-4 && (pace + 1.0).abs() < 1e-3, "{f:?} {pace}");
            let (f, pace) = run(&mut physics, 1 << 1, 60);
            let turned = f[0].atan2(-f[2]);
            println!("physics: characters: right: facing {f:?} ({turned} rad from -z), pace {pace}");
            assert!(f[0] < 0.0 && (turned.abs() - 1.0).abs() < 1e-3 && (pace - 1.0).abs() < 1e-3, "{f:?} {pace}");
        });
    }

    /// A seated player (`+8448`) is not moved by the host's mover
    /// (`sub_1405DB6B0`), and neither are its hit boxes: the places its
    /// client keeps sending leave them on the capsule, here one whose seat
    /// the host does not know.
    #[test]
    fn a_seated_players_hit_boxes_stay_where_it_sat_down() {
        use sw_core::space::{with_backend, Backend};
        let Some(rom) = rom_with_skeleton() else { return };
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(Some(rom), Vec::new());
            let at = [0.0, 50.0, 0.0];
            physics.keep_characters(&[someone(3, at)]);
            physics.hear_character(3, Place { position: at, vehicle: 0, body: 0 });
            for _ in 0..20 {
                physics.move_characters(&[]);
                physics.step(&mut [], 1);
            }
            let before = physics.hitbox_centres(3);
            physics.keep_characters(&[Live { seated: true, ..someone(3, at) }]);
            let moved = [20.0, 50.0, 0.0];
            for _ in 0..20 {
                physics.hear_character(3, Place { position: moved, vehicle: 0, body: 0 });
                physics.move_characters(&[]);
                physics.step(&mut [], 1);
            }
            // Its clips play on.
            for ((_, was), (_, is)) in before.iter().zip(physics.hitbox_centres(3)) {
                assert!((0..3).all(|k| (is[k] - was[k]).abs() < 0.02), "{was:?} {is:?}");
            }
            assert_eq!(physics.character_position(3), Some(at));
            let stomach = before.iter().find(|b| b.0 == 1).unwrap().1;
            let (hit, _, _) = shoot(&mut physics, [stomach[0] - 5.0, stomach[1], stomach[2]], [1.0, 0.0, 0.0]);
            assert_eq!(hit, Some(Target::Character { id: 3, head: false }));
            let (hit, _, _) = shoot(&mut physics, [moved[0] - 5.0, stomach[1], 0.0], [1.0, 0.0, 0.0]);
            assert_eq!(hit, None);
        });
    }

    /// Under Bullet: a character's entity starts at its object's place and
    /// stays there until its first place is heard (`sub_140441680` puts
    /// both places there, `sub_1403E1700` a count of 1), then moves toward
    /// each place heard over 10 ticks, its capsule with it, and is not
    /// moved by the steps between (kinematic, no contact response); a
    /// blast's overlap meets it.
    #[test]
    fn a_players_character_follows_what_its_client_says() {
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            physics.keep_characters(&[someone(7, [10.0, 20.0, 30.0])]);
            assert_eq!(physics.character_position(7), Some([10.0, 20.0, 30.0]));
            physics.move_characters(&[]);
            assert_eq!(physics.character_position(7), Some([10.0, 20.0, 30.0]));
            physics.hear_character(7, Place { position: [10.0, 30.0, 30.0], vehicle: 0, body: 0 });
            physics.move_characters(&[]);
            // The first tick after: a tenth of the way from where it was.
            let p = physics.character_position(7).unwrap();
            assert!((p[1] - 21.0).abs() < 1e-6, "{p:?}");
            physics.hear_character(7, Place { position: [10.0, 20.0, 30.0], vehicle: 0, body: 0 });
            for _ in 0..12 {
                physics.step(&mut [], 1);
                physics.move_characters(&[]);
            }
            assert_eq!(physics.character_position(7), Some([10.0, 20.0, 30.0]));
            physics.step(&mut [], 1);
            let at = physics.character_at(7, true).unwrap();
            assert_eq!(at.capsule, [10.0, 20.0, 30.0]);
            // The blast's ghost (group 127, mask 255) meets its capsule's
            // box and its ghosts; the projectile's ray (mask 3215) passes.
            let met = physics.space.sphere_overlaps([10.0, 22.0, 30.0], 1.5, 127, 255);
            assert!(met.iter().flatten().any(|b| physics.character_of_body(*b) == Some(7)), "{met:?}");
            let rays = physics.space.ray_all([0.0, 20.0, 30.0], [20.0, 20.0, 30.0], 127, 3215);
            assert!(rays.iter().all(|h| h.body.and_then(|b| physics.character_of_body(b)).is_none()), "{rays:?}");
            // Gone with its entity.
            physics.keep_characters(&[]);
            assert_eq!(physics.character_position(7), None);
            let met = physics.space.sphere_overlaps([10.0, 20.0, 30.0], 1.5, 127, 255);
            assert!(met.iter().flatten().all(|b| physics.character_of_body(*b).is_none()));
        });
    }
}

#[cfg(test)]
impl Characters {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        vec![
            ("Characters.list", self.list.len()),
            ("Characters.carries", self.carries.len()),
            ("Characters.trails", self.trails.len()),
        ]
    }
}
