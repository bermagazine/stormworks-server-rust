//! The characters the server moves itself: every one that is no player's
//! (`object+296` 1 or 2), on the host. Addresses are those of v1.15.33.
//!
//! Their bodies are dynamic (`sw_core::space::npcs`): the world's step
//! moves them - they fall, stand, and are carried by what they stand on,
//! as the foot's ball grips it - and after each step the entity goes where
//! its standing capsule went ([`Physics::characters_follow`], `sub_1404408A0`).
//! Before the next step the entity's tick (`sub_14043AC90`) does, in this
//! order: the walk its input asks for (`sub_140445A90`; the input is the
//! NPC's own block `+1944`, filled by who drives it and emptied each
//! tick), the facing and the clips (`Physics::character_tick`, the same
//! for all), the water - the sea's, or that of the compartment of a
//! vehicle it is in -, the swimmer's pose, crouching, and the roll of the
//! foot that walks it.
//!
//! What is not here: ladders (nothing puts an NPC on one but its
//! following a player up it), a tornado's pull on a character, and the
//! splashes.

use sw_core::gunman::Stance;
use sw_core::vitals::{Around, Compartment, Harm};
use sw_core::space::characters::{FOOT_MASS, SEATED_MASS, SEATED_OTHER_MASS};

use super::*;
use crate::physics::rooms::{shares, RoomId, Rooms};

/// `c_math_blend_value<float>` easing out by the square (types 2, 0) over
/// 30 ticks: a value on its way to a target.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub(super) struct Ease {
    target: f32,
    pub(super) value: f32,
    time: f32,
    from: f32,
    by: f32,
}

impl Ease {
    const TICKS: f32 = 30.0;

    pub(super) fn to(&mut self, target: f32) {
        if self.target == target {
            return;
        }
        if (target - self.target).abs() > 0.1 {
            self.time = 0.0;
        }
        self.target = target;
        self.from = self.value;
        self.by = target - self.value;
    }

    /// A tick of it (`sub_140742230`).
    pub(super) fn step(&mut self) {
        if self.by.abs() <= 0.001 || Self::TICKS < self.time {
            self.settle();
            return;
        }
        if self.time != 0.0 {
            let t = self.time / Self::TICKS;
            self.value = self.from - (t * self.by) * (t - 2.0);
        }
        self.time += 1.0;
    }

    fn settle(&mut self) {
        (self.value, self.from, self.by, self.time) = (self.target, self.target, 0.0, 0.0);
    }
}

/// What the entity of an NPC keeps besides what every character's does.
#[derive(Debug, Clone, Copy)]
pub(super) struct Npc {
    /// `+1944`: what it "holds down", for the next tick alone.
    pub input: Keys,
    /// `+1932`, `+1936`: where it means to look (yaw, pitch).
    pub aim: [f32; 2],
    /// `+1448`: its bodies held still (it is a ragdoll); `+1449`: they
    /// meet things (not seated nor carried).
    still: bool,
    meets: bool,
    /// `+609` crouched, `+612` wants to be, `+624` ticks before it may
    /// stand up.
    crouched: bool,
    crouch_wait: u32,
    /// `+9288`: how far its head is lowered.
    head: Ease,
    /// `+1552`: how deep its head is, 0 to 1.
    pub head_wet: f32,
    /// `+1564..+1576`: the compartment it is in.
    pub inside: Option<RoomId>,
    /// `+1496`: how long it has been in the air.
    air: u32,
    /// `+9280`: the ticks since it jumped, `+9284` set from the tenth to
    /// the twentieth: its foot weighs nothing then. The original does not
    /// set the counter when it makes a character: of eleven measured
    /// (v1.15.33) most began at 0, as here, some far past it.
    age: u32,
    light_foot: bool,
    /// What its bodies weigh: standing, crouched, foot.
    pub masses: [f32; 3],
    /// `+1768..+1796`.
    pub harm: Harm,
    /// `+652` 5: it follows a player.
    pub following: bool,
    /// `+652` 4: somebody carries it; 6: an animal or a creature drags it.
    pub carried: bool,
    pub dragged: bool,
    /// `+8544`: the body of its ragdoll it is where: the first, or the one
    /// a creature has it by.
    pub hangs_by: usize,
}

impl Npc {
    pub(super) fn new(look: [f32; 2]) -> Npc {
        Npc {
            input: Keys::default(),
            aim: look,
            still: false,
            meets: true,
            crouched: false,
            crouch_wait: 0,
            head: Ease::default(),
            head_wet: 0.0,
            inside: None,
            air: 0,
            age: 0,
            light_foot: false,
            masses: [CAPSULE_MASS, CAPSULE_MASS, FOOT_MASS],
            harm: Harm::default(),
            following: false,
            carried: false,
            dragged: false,
            hangs_by: 0,
        }
    }

    /// `sub_1404439A0`: Bullet's flags of the standing capsule, the
    /// crouched one and the foot.
    fn flags(&self, wet: f32) -> [i32; 3] {
        use sw_core::space::characters::{REMOTE_FLAGS, SEATED_FLAGS};
        use sw_core::space::npcs::NO_RESPONSE;
        if self.still {
            return [REMOTE_FLAGS; 3];
        }
        if !self.meets {
            return [SEATED_FLAGS; 3];
        }
        let foot = if self.light_foot { NO_RESPONSE } else { 0 };
        if self.crouched || wet > 0.0 {
            [NO_RESPONSE, 0, foot]
        } else {
            [0, NO_RESPONSE, foot]
        }
    }
}

/// `entity+2168`, `+2172`, `+2176`: running, running in the water or the
/// air, and creeping, against a walk.
pub(super) const RUN: f32 = 1.7;
pub(super) const RUN_AFLOAT: f32 = 1.05;
pub(super) const CREEP: f32 = 0.2;
/// The buttons `sub_140445A90` reads.
pub(super) const FORWARD: u64 = 0x4;
pub(super) const JUMP_UP: u64 = 0x10;
const JUMP: u64 = 0x20;
pub(super) const FAST: u64 = 0x80;
pub(super) const SLOW: u64 = 0x100;
pub(super) const BACK: u64 = 0x8;

impl Physics {
    /// Whose a body is, a hit box or one it stands on.
    pub(crate) fn character_of(&self, body: BodyId) -> Option<u32> {
        let stands = || self.characters.list.iter().find(|e| [e.bodies.standing, e.bodies.crouched, e.bodies.foot].contains(&body)).map(|e| e.id);
        self.hitbox_of(body).map(|(id, _)| id).or_else(stands)
    }

    /// Whether a character is moved by the host's physics.
    pub(in crate::physics) fn moves_npc(&self, id: u32) -> bool {
        self.characters.get(id).is_some_and(|e| e.npc.is_some())
    }

    /// The bodies of a character's ragdoll, in the order they were made.
    pub(crate) fn ragdoll_of(&self, id: u32) -> Vec<BodyId> {
        self.characters.get(id).map(|e| e.ragdoll.iter().map(|(_, b)| *b).collect()).unwrap_or_default()
    }

    /// How deep in the water a character is, 0 to 1 (`entity+1548`), and
    /// whether somebody carries it (`+652` 4).
    pub(crate) fn wetness(&self, id: u32) -> Option<(f32, bool)> {
        let e = self.characters.get(id)?;
        Some((e.wet, e.npc.as_ref().is_some_and(|n| n.carried)))
    }

    /// As those of the original whose counter began past the twentieth
    /// tick.
    #[cfg(test)]
    pub(crate) fn npc_long_landed(&mut self, id: u32) {
        if let Some(npc) = self.characters.get_mut(id).and_then(|e| e.npc.as_mut()) {
            npc.age = 30;
        }
    }

    /// Where a character's entity is and how fast it moves.
    pub(crate) fn character_moves(&self, id: u32) -> Option<([f64; 3], [f64; 3])> {
        self.characters.get(id).map(|e| (e.position, e.velocity.map(f64::from)))
    }

    /// How a character stands who may use a gun; `None` when it is led or
    /// carried (`+652`).
    pub(crate) fn stance(&self, id: u32) -> Option<Stance> {
        let e = self.characters.get(id)?;
        if e.npc.as_ref().is_some_and(|n| n.following || n.carried) {
            return None;
        }
        Some(Stance { at: e.position, velocity: e.velocity, look: e.look, axes: look_matrix(e.look), runs: e.animator.moving == 3 })
    }

    /// Where a gun is aimed at a character: its stomach's hit box
    /// (`+5576`), or where it is without one.
    pub(crate) fn stomach(&self, id: u32) -> Option<[f64; 3]> {
        let e = self.characters.get(id)?;
        let bone = e.skeleton.as_ref().map(|s| s.bone("stomach") as usize);
        let hit_box = bone.and_then(|b| e.hitboxes.iter().find(|(at, _)| *at == b));
        Some(hit_box.and_then(|&(_, h)| self.space.frame(h)).map_or(e.position, |f| f.centre))
    }

    /// [`Physics::characters_follow`] for an NPC. One whose capsule is
    /// nowhere is put back where its entity was.
    pub(super) fn npc_after_step(&mut self, i: usize) {
        let e = &self.characters.list[i];
        let bodies = e.bodies;
        let Some(b) = self.space.npc_body(bodies.standing) else { return };
        if b.position.iter().chain(&b.velocity).all(|v| v.is_finite()) {
            let e = &mut self.characters.list[i];
            e.position = b.position;
            e.turn = matrix3(b.turn);
            self.space.npc_ghosts_follow(bodies, &b);
        } else {
            let (_, q) = sw_core::space::characters::pose_of_matrix(&entity_matrix(&e.turn, e.position));
            let at = e.position;
            self.space.move_npc(bodies, at, q, true);
        }
        let ahead = self.space.character_velocity(bodies.foot).map(|v| f64::from(v as f32 / 60.0));
        self.pose_hitboxes_ahead(i, ahead);
    }

    /// One tick of an NPC's entity before the step.
    pub(super) fn npc_tick(&mut self, i: usize, vehicles: &[Vehicle], rooms: &Rooms) {
        // A dead one goes with its ragdoll (0x14043AC90's start): flat with
        // the root's body, and up or down past 0.8 m.
        let e = &self.characters.list[i];
        let bodies = e.bodies;
        if let Some((m, _)) = e.trunk().and_then(|root| self.space.ragdoll_bone(root)) {
            let y = e.position[1];
            let y = if m[13] - y < -0.800_000_011_920_929 {
                m[13] + 0.800_000_011_920_929
            } else if m[13] - y > 0.800_000_011_920_929 {
                m[13] - 0.800_000_011_920_929
            } else {
                y
            };
            self.put_npc(i, [m[12], y, m[14]], false);
        }
        self.npc_seated_again(i, vehicles);
        self.npc_looks(i);
        let e = &mut self.characters.list[i];
        let Some(npc) = e.npc.as_mut() else { return };
        e.keys = std::mem::take(&mut npc.input);
        npc.head.step();
        // `+9280`, `+9284`: the foot's weight goes for ten ticks after a
        // jump (`sub_140441480` with `+1449` as it is).
        let may_jump = npc.age >= 30;
        npc.age = npc.age.saturating_add(1);
        let light = npc.age.wrapping_sub(10) <= 10;
        if light != npc.light_foot {
            npc.light_foot = light;
            npc.still = false;
            let flags = npc.flags(e.wet);
            self.npc_weigh(i);
            self.space.npc_flags(bodies, flags);
        }
        let grounded = self.space.character_grounded(bodies);
        // `sub_140447370`: the jump: 5 m/s up on what the foot has, and for
        // the standing capsule 5 more on that.
        let e = &mut self.characters.list[i];
        if e.keys.buttons & JUMP_UP != 0 && may_jump && grounded && !e.seated {
            if let Some(npc) = e.npc.as_mut().filter(|n| !n.carried) {
                (npc.age, npc.air) = (0, 30);
                e.tread.jumped = 0;
                self.heard.push((e.position, JUMP_HEARD));
                let v = self.space.character_velocity(bodies.foot).map(|v| v as f32);
                let v = [v[0] + 0.0, v[1] + 5.0, v[2] + 0.0];
                self.space.npc_velocity(bodies.foot, v);
                self.space.npc_velocity(bodies.standing, [v[0] + 0.0, v[1] + 5.0, v[2] + 0.0]);
            }
        }
        let e = &self.characters.list[i];
        let (was_wet, b) = (e.wet > 0.0, e.keys.buttons);
        let inside = rooms.around(vehicles, self.head_of(i), e.position);
        // The way it goes (`+1532`), and 0.13 of it (`+1520`).
        let way = self.character_tick(i, inside.map(|room| (room.height, room.flow)));
        let walk = way.map(|v| v * 0.13);
        self.npc_in_water(i, inside.map(|room| room.place), was_wet);
        self.npc_stands(i, way, walk, b, grounded);
        self.npc_clip(i, way, walk, grounded);
        self.space.npc_rouse(bodies.standing);
    }

    /// The eyes go to where it means to look (`sub_1404776A0`): a tenth of
    /// the way a tick, half when it follows a player; not when it sits.
    fn npc_looks(&mut self, i: usize) {
        let e = &mut self.characters.list[i];
        let Some(npc) = e.npc.as_ref().filter(|n| !e.seated && !n.carried) else { return };
        let by = if npc.following { 0.5 } else { 0.1 };
        for k in 0..2 {
            e.look[k] = (npc.aim[k] - e.look[k]) * by + e.look[k];
        }
    }

    /// The masses `sub_140441480` gives the three bodies.
    fn npc_weigh(&mut self, i: usize) {
        let e = &mut self.characters.list[i];
        let Some(npc) = e.npc.as_mut() else { return };
        npc.masses = match (npc.meets, npc.light_foot) {
            (true, false) => [CAPSULE_MASS, CAPSULE_MASS, FOOT_MASS],
            (true, true) => [CAPSULE_MASS, CAPSULE_MASS, SEATED_OTHER_MASS],
            _ => [SEATED_MASS, SEATED_OTHER_MASS, SEATED_OTHER_MASS],
        };
        self.space.npc_masses(e.bodies, npc.masses);
        if npc.meets {
            self.space.npc_upright(e.bodies);
        }
    }

    /// Where its head is (`sub_1404452C0`): over the standing capsule's
    /// centre by `(1.2 r + h) / 2`, lower when it crouches, and by the
    /// seat's `seat_camera`.
    pub(super) fn head_of(&self, i: usize) -> [f64; 3] {
        use sw_core::space::characters::{RADIUS, STANDING_HEIGHT};
        let e = &self.characters.list[i];
        let lowered = e.npc.as_ref().map_or(0.0, |n| n.head.value);
        let mut up = ((RADIUS * 1.2 + STANDING_HEIGHT) * 0.5) + lowered;
        let (mut side, mut ahead) = (0.0f32, 0.0f32);
        if let Some(seat) = e.seat.filter(|_| e.seated) {
            up += seat.camera[1];
            side = seat.camera[0] + 0.0;
            ahead = seat.camera[2] + 0.0;
        }
        let m = self.capsule_matrix(i);
        let (x, y, z) = (f64::from(side), f64::from(up), f64::from(ahead));
        [0, 1, 2].map(|k| y * m[4 + k] + x * m[k] + z * m[8 + k] + m[12 + k])
    }

    /// The water on an NPC after `water_tick` found how deep it is and
    /// pushed it: what it meets changes as it goes in and out.
    fn npc_in_water(&mut self, i: usize, inside: Option<RoomId>, was_wet: bool) {
        let head = self.head_of(i);
        let e = &mut self.characters.list[i];
        let bodies = e.bodies;
        let wet = e.wet;
        let Some(npc) = e.npc.as_mut() else { return };
        npc.inside = inside;
        let over = (head[1] - f64::from(e.water_height)) as f32;
        npc.head_wet = clamp01(-(over - 0.2) / 0.400_000_01);
        let flags = ((wet > 0.0) != was_wet).then(|| npc.flags(wet));
        if let Some(flags) = flags {
            self.space.npc_flags(bodies, flags);
        }
    }

    /// Crouching and walking (0x14043AC90 past its water): down at once,
    /// up again after three ticks with room over the head; then the foot
    /// is rolled the way it walks, and in the air it is pushed.
    fn npc_stands(&mut self, i: usize, way: [f32; 3], walk: [f32; 3], buttons: u64, grounded: bool) {
        let bodies = self.characters.list[i].bodies;
        let blocked = self.space.npc_head_blocked(bodies);
        let e = &mut self.characters.list[i];
        let (wet, afloat, seated) = (e.wet, e.afloat, e.seated);
        let height = e.position[1];
        let Some(npc) = e.npc.as_mut() else { return };
        let _ = way;
        // `+612`: the key, dry and on its own feet, or the water.
        let held = seated || npc.carried || npc.dragged;
        let wants = (buttons & JUMP != 0 && !held && wet == 0.0) || wet > 0.0;
        let was = npc.crouched;
        npc.head.to(if was && wet <= 0.0 {
            use sw_core::space::characters::{RADIUS, STANDING_HEIGHT};
            -((RADIUS + RADIUS) + STANDING_HEIGHT) * 0.600_000_02
        } else {
            0.0
        });
        if wants {
            if !was {
                npc.crouched = true;
                npc.crouch_wait = 3;
            }
        } else if npc.crouch_wait != 0 {
            npc.crouch_wait -= 1;
        } else if was && !blocked && !(afloat && wet >= 0.949_999_99) {
            npc.crouched = false;
        }
        let flags = (npc.crouched != was).then(|| npc.flags(wet));
        let damp = npc.harm.damp;
        if let Some(flags) = flags {
            self.space.npc_flags(bodies, flags);
        }
        // States 1 (seated), 4 and 6 do not walk.
        if held {
            return;
        }
        let strength = (1.0 - damp) * 0.25 + 0.75;
        let rise = self.space.character_velocity(bodies.foot)[1] as f32;
        let c = 1.0 / (rise.max(0.0) * 0.600_000_02 + 1.0);
        let (x, z) = ((strength * walk[0]) * c, (strength * walk[2]) * c);
        // The walk crossed with up.
        let roll = [0.0 - z, 0.0, x - 0.0];
        let turning = (roll[2] * roll[2] + roll[0] * roll[0]) >= 0.000_000_1;
        self.space.npc_roll_foot(bodies.foot, roll.map(|v| v * -200.0), if turning { 1.0 } else { 0.000_099_999_997 });
        let steered = (walk[0] * walk[0] + walk[1] * walk[1]) + walk[2] * walk[2] > 0.000_000_1;
        if (!grounded || height > 40_000.0) && steered {
            let pace = if buttons & FAST != 0 && buttons & BACK == 0 { RUN_AFLOAT } else { 1.0 } * 5.0;
            let d = skeleton::normalized(walk);
            let thick = if height <= 40_000.0 { (1.0 - (height as f32 - 0.0) * 0.000_022_413_793).powf(5.359_502_3) } else { 0.0 };
            let push = (thick * 0.600_000_02).max(0.059_999_999) * pace;
            let up = if wet > 0.0 && !afloat { (push * d[1]) * 0.0 } else { push * d[1] };
            self.space.npc_push(bodies.foot, [(push * d[0]) * 60.0, up * 60.0, (push * d[2]) * 60.0]);
            self.space.npc_rouse(bodies.foot);
        }
    }

    /// The clip state of an NPC (`+1128..+1141`, `sub_140447730`): how fast
    /// it walks, and whether it sits (each `seat_pose` its own), swims,
    /// falls (past half a second in the air) or stands.
    fn npc_clip(&mut self, i: usize, way: [f32; 3], walk: [f32; 3], grounded: bool) {
        let e = &mut self.characters.list[i];
        // As the brake left it, where `+1612` is from before that.
        let v = self.space.character_velocity(e.bodies.standing).map(|v| v as f32);
        let Some(npc) = e.npc.as_mut() else { return };
        npc.air = if !grounded && e.wet == 0.0 { npc.air.saturating_add(1) } else { 0 };
        let moving = if e.wet == 0.0 {
            if walk[2] * walk[2] + walk[0] * walk[0] <= 0.000_099_999_997 {
                0
            } else {
                let l = (way[0] * way[0] + way[1] * way[1]) + way[2] * way[2];
                if l >= 0.600_000_02 {
                    2 + u16::from(l > 1.75)
                } else {
                    1
                }
            }
        } else if v[2] * v[2] + v[0] * v[0] > 3.0 || (walk[0] * walk[0] + walk[1] * walk[1]) + walk[2] * walk[2] > 0.009_999_999_8 {
            2
        } else {
            0
        };
        let state = if e.seated {
            match e.seat.map_or(0, |s| s.pose) {
                1 => 1,
                p @ 2..=8 => p as u16 + 7,
                _ => 0,
            }
        } else if npc.carried {
            7
        } else if e.wet > 0.0 {
            6
        } else if npc.air > 30 {
            2
        } else {
            4
        };
        let (crouched, under) = (npc.crouched, e.wet == 1.0);
        e.animator.hear(state, moving, crouched, under, grounded, false);
    }

    /// The mover on an NPC (`sub_14043F9D0`): its entity and bodies to
    /// `at`; with `stop` their velocities 0, and what it was knocked by
    /// forgotten.
    pub(super) fn put_npc(&mut self, i: usize, at: [f64; 3], stop: bool) {
        if !at.iter().all(|v| v.is_finite()) {
            return;
        }
        let e = &mut self.characters.list[i];
        e.position = at;
        if stop {
            (e.velocity, e.velocity_before) = ([0.0; 3], [0.0; 3]);
        }
        let (_, q) = sw_core::space::characters::pose_of_matrix(&entity_matrix(&e.turn, at));
        self.space.move_npc(e.bodies, at, q, stop);
        self.pose_hitboxes(i);
    }

    /// Where they are, for the ground under them.
    pub(in crate::physics) fn npc_places(&self) -> impl Iterator<Item = [f64; 3]> + '_ {
        self.characters.list.iter().filter(|e| e.npc.is_some()).map(|e| e.position)
    }

    /// Whether a character is one the server moves.
    pub(crate) fn is_npc(&self, id: u32) -> bool {
        self.npc_index(id).is_some()
    }

    pub(super) fn npc_index(&self, id: u32) -> Option<usize> {
        self.characters.index(id).filter(|&i| self.characters.list[i].npc.is_some())
    }

    /// It sits: its bodies meet nothing (`sub_14049D350`'s part that is
    /// an NPC's: `+1449 = 0`, no knock for 20 ticks, the look ahead).
    pub(super) fn npc_sat_down(&mut self, i: usize) {
        let e = &mut self.characters.list[i];
        let Some(npc) = e.npc.as_mut() else { return };
        npc.meets = false;
        npc.still = false;
        npc.harm.impact_wait = 20;
        e.look = [0.0; 2];
        (e.velocity, e.velocity_before) = ([0.0; 3], [0.0; 3]);
    }

    /// Not the original's, whose bodies outlive a teleport and a break:
    /// where the bodies of its vehicle were made anew, the seat's
    /// constraint is on the new one.
    fn npc_seated_again(&mut self, i: usize, vehicles: &[Vehicle]) {
        let e = &self.characters.list[i];
        let (bodies, Some(seat), true) = (e.bodies, e.seat, e.seated) else { return };
        if self.space.npc_seat_holds(bodies) {
            return;
        }
        let (Some((turn, at)), Some(on)) = (self.seat_place(vehicles, &seat), self.seat_constraint(vehicles, &seat)) else { return };
        self.characters.list[i].turn = turn;
        self.put_npc(i, at, true);
        self.space.seat_character(bodies, Some(on));
    }

    /// It gets up (`sub_14049E010` for an NPC on the host): off the
    /// seat's constraint, its own weight again, crouched for three ticks,
    /// where its crouched capsule is and 0.45 m over that (0.4 more out of
    /// a harness), upright, and with the speed of the seat.
    pub(crate) fn npc_gets_up(&mut self, vehicles: &[Vehicle], id: u32) {
        let Some(i) = self.npc_index(id) else { return };
        if !self.characters.list[i].seated {
            return;
        }
        let bodies = self.characters.list[i].bodies;
        let seat = self.characters.list[i].seat;
        let speed = seat.and_then(|s| self.seat_velocity(vehicles, &s)).unwrap_or([0.0; 3]);
        let e = &mut self.characters.list[i];
        let ragdoll = !e.ragdoll.is_empty();
        let wet = e.wet;
        let Some(npc) = e.npc.as_mut() else { return };
        npc.harm.impact_wait = 20;
        npc.meets = true;
        npc.still = false;
        if !ragdoll {
            npc.crouched = true;
            npc.crouch_wait = 3;
            npc.head.settle();
        }
        let flags = npc.flags(wet);
        (e.seated, e.seat, e.seat_render) = (false, None, None);
        self.space.unseat_npc(bodies);
        if !ragdoll {
            if let Some(b) = self.space.npc_body(bodies.crouched) {
                let up = speed[1] / 60.0 + if seat.is_some_and(|s| s.pose == 4) { 0.4 } else { 0.0 };
                self.characters.list[i].turn = IDENTITY3;
                let at = [
                    f64::from(speed[0] / 60.0) + (b.position[0] + 0.0),
                    f64::from(up) + (b.position[1] + 0.449_999_988_079_071),
                    f64::from(speed[2] / 60.0) + (b.position[2] + 0.0),
                ];
                self.put_npc(i, at, false);
            }
        }
        self.npc_weigh(i);
        self.space.npc_flags(bodies, flags);
        for body in [bodies.standing, bodies.crouched, bodies.foot] {
            self.space.npc_velocity(body, speed);
        }
    }

    /// How fast the seat goes: its body's velocity at the seat's voxel.
    pub(in crate::physics) fn seat_velocity(&self, vehicles: &[Vehicle], seat: &SeatAt) -> Option<[f32; 3]> {
        let at = seat.voxel.map(|v| f64::from(v as f32 * 0.25));
        let at = self.place_in_world(vehicles, Place { position: at, vehicle: seat.vehicle, body: seat.body })?;
        let b = self.places.of(seat.vehicle).map(|at| &self.bodies[at])?;
        let p = b.pieces.get(*b.piece_of.get(seat.body as usize)?)?;
        self.space.velocity_at(p.id, at).map(|v| v.map(|v| v as f32))
    }

    /// An NPC's bodies held still as it falls apart (`+1448 = 1`).
    pub(super) fn npc_fell(&mut self, i: usize) {
        if let Some(npc) = self.characters.list[i].npc.as_mut() {
            npc.still = true;
        }
    }

    /// The ragdoll gone and the bodies its own again (`sub_140442580`),
    /// as event 101 with its flag does it on the host's own copy.
    pub(crate) fn npc_revived(&mut self, id: u32) {
        let Some(i) = self.npc_index(id) else { return };
        self.revive_character(id);
        let e = &mut self.characters.list[i];
        let (bodies, wet) = (e.bodies, e.wet);
        let Some(npc) = e.npc.as_mut() else { return };
        npc.still = false;
        npc.meets = true;
        let flags = npc.flags(wet);
        self.space.npc_upright(bodies);
        self.space.npc_flags(bodies, flags);
    }

    /// Whether something keeps the rain off a character (`+9411`,
    /// 0x140613750 past the drivers): a ray to it from 10 km up the way
    /// the rain falls meets anything first.
    pub(crate) fn sheltered(&self, id: u32, wind: [f32; 3]) -> bool {
        let Some(e) = self.characters.get(id) else { return false };
        let l = ((wind[0] * wind[0] + 1.0) + wind[2] * wind[2]).sqrt();
        let down = [wind[0] / l, -1.0 / l, wind[2] / l];
        let from = [0, 1, 2].map(|k| e.position[k] - f64::from(down[k] * 10_000.0));
        let to = [0, 1, 2].map(|k| e.position[k] - from[k]);
        let length = (to[1] * to[1] + to[0] * to[0] + to[2] * to[2]).sqrt();
        let own: Vec<BodyId> = [e.bodies.standing, e.bodies.crouched, e.bodies.foot].into_iter().chain(e.hitboxes.iter().chain(&e.ragdoll).map(|(_, b)| *b)).collect();
        self.space.cast_ray_past(from, to.map(|v| v / length), length, &own).is_some()
    }

    /// The `seat_pose` of the seat a character sits in.
    pub(crate) fn seat_pose_of(&self, id: u32) -> Option<u32> {
        self.characters.get(id).filter(|e| e.seated)?.seat.map(|s| s.pose)
    }

    /// The way an NPC faces (`+2152`).
    pub(crate) fn npc_facing(&self, id: u32) -> Option<[f32; 3]> {
        Some(self.characters.list[self.npc_index(id)?].facing)
    }

    /// Event 86 on the host's own copy: an NPC to a place at once (vt+296).
    pub(crate) fn teleport_npc(&mut self, id: u32, at: [f64; 3]) {
        if let Some(i) = self.npc_index(id) {
            self.put_npc(i, at, true);
        }
    }

    /// Where an NPC's entity is, its matrix by columns.
    pub(crate) fn npc_transform(&self, id: u32) -> Option<[f64; 16]> {
        let e = &self.characters.list[self.npc_index(id)?];
        Some(entity_matrix(&e.turn, e.position))
    }

    /// Where an NPC looks (`+9200`, `+9204`).
    pub(crate) fn npc_look(&self, id: u32) -> Option<[f32; 2]> {
        Some(self.characters.list[self.npc_index(id)?].look)
    }

    /// What harms an NPC this tick, for whoever hurts it.
    pub(crate) fn npc_harm(&mut self, id: u32) -> Option<&mut Harm> {
        let i = self.npc_index(id)?;
        self.characters.list[i].npc.as_mut().map(|n| &mut n.harm)
    }

    /// Where an NPC means to look (`+1932`), and whether it follows.
    pub(crate) fn npc_aims(&mut self, id: u32, aim: [f32; 2]) {
        if let Some(npc) = self.npc_index(id).and_then(|i| self.characters.list[i].npc.as_mut()) {
            npc.aim = aim;
        }
    }

    /// The body of an NPC's ragdoll something has it by (`+8544`).
    pub(in crate::physics) fn npc_hangs_by(&mut self, id: u32, which: usize) {
        if let Some(npc) = self.npc_index(id).and_then(|i| self.characters.list[i].npc.as_mut()) {
            npc.hangs_by = which;
        }
    }

    pub(crate) fn npc_follows(&mut self, id: u32, following: bool) {
        if let Some(npc) = self.npc_index(id).and_then(|i| self.characters.list[i].npc.as_mut()) {
            npc.following = following;
        }
    }

    /// What the NPC `i` holds down in its next tick (`+1944`).
    pub(super) fn npc_input(&mut self, i: usize) -> &mut Keys {
        &mut self.characters.list[i].npc.as_mut().expect("an NPC").input
    }

    /// Somebody takes it up (`sub_1404A0B50`): its bodies meet nothing and
    /// weigh nothing.
    pub(super) fn npc_taken_up(&mut self, i: usize) {
        let e = &mut self.characters.list[i];
        let (bodies, wet) = (e.bodies, e.wet);
        let Some(npc) = e.npc.as_mut() else { return };
        (npc.carried, npc.meets, npc.still) = (true, false, false);
        npc.harm.impact_wait = 10;
        npc.masses = [SEATED_OTHER_MASS; 3];
        let (flags, masses) = (npc.flags(wet), npc.masses);
        self.space.npc_flags(bodies, flags);
        self.space.npc_masses(bodies, masses);
    }

    /// It is thrown (`sub_140443A90`): its standing capsule meets things.
    pub(super) fn npc_thrown(&mut self, i: usize, wait: u32) {
        let e = &mut self.characters.list[i];
        let bodies = e.bodies;
        if let Some(npc) = e.npc.as_mut() {
            npc.harm.impact_wait = wait;
        }
        self.space.npc_flags(bodies, [0, sw_core::space::npcs::NO_RESPONSE, sw_core::space::npcs::NO_RESPONSE]);
    }

    /// Nobody carries it any more: its own weight again
    /// (`sub_140441480(.., 1)`).
    pub(super) fn npc_let_go_of(&mut self, i: usize, wait: Option<u32>) {
        let e = &mut self.characters.list[i];
        let (bodies, wet) = (e.bodies, e.wet);
        let Some(npc) = e.npc.as_mut() else { return };
        (npc.carried, npc.meets, npc.still) = (false, true, false);
        if let Some(wait) = wait {
            npc.harm.impact_wait = wait;
        }
        let flags = npc.flags(wet);
        self.npc_weigh(i);
        self.space.npc_flags(bodies, flags);
    }

    /// What of its surroundings the vitals of an NPC go by
    /// (`sub_140634760`), as far as the bodies tell; the heat, the rain and
    /// the radiation are the session's to add.
    pub(crate) fn npc_around(&self, vehicles: &[Vehicle], id: u32) -> Option<Around> {
        let i = self.npc_index(id)?;
        let e = &self.characters.list[i];
        let npc = e.npc.as_ref()?;
        let compartment = npc.inside.and_then(|room| {
            let v = room.contents(vehicles)?;
            let [oxygen, carbon] = shares(v);
            Some(Compartment { oxygen, carbon, pressure: v.level() })
        });
        Some(Around {
            seconds: 1.0 / 60.0,
            height: e.position[1],
            head: self.head_of(i)[1],
            wet: e.wet,
            head_wet: npc.head_wet,
            water: e.water_height,
            velocity_before: e.velocity_before,
            velocity: e.velocity,
            held: e.seated,
            bed: e.seat.filter(|_| e.seated).map(|s| s.heal),
            heat: 0.0,
            rain: 0.0,
            radiation: 0.0,
            compartment,
        })
    }

    /// The temperature and the radiation (`+140`) of the compartment an NPC
    /// is in.
    pub(crate) fn npc_compartment_air(&self, vehicles: &[Vehicle], id: u32) -> Option<(sw_core::hazards::Room, f32, f32)> {
        let room = self.characters.list[self.npc_index(id)?].npc.as_ref()?.inside?;
        room.contents(vehicles).map(|v| ((room.vehicle, room.index as u32), v.temp, v.rad))
    }

    /// Whether an NPC is in a compartment other than its body's first: the
    /// original knows it by that number (`+1576`), and 0 is also what one in
    /// none has.
    pub(crate) fn npc_sheltered(&self, vehicles: &[Vehicle], id: u32) -> bool {
        let Some(room) = self.npc_index(id).and_then(|i| self.characters.list[i].npc.as_ref()?.inside) else { return false };
        let Some(logic) = vehicles.iter().find(|v| v.id == room.vehicle).and_then(|v| v.logic.as_ref()) else { return false };
        let all = &logic.drive().fluids.compartments;
        all.get(room.index).is_some_and(|own| all[..room.index].iter().any(|c| c.body == own.body))
    }

    /// It breathes the air of the compartment it is in.
    pub(crate) fn npc_breathes(&self, vehicles: &mut [Vehicle], id: u32) {
        let Some(npc) = self.npc_index(id).and_then(|i| self.characters.list[i].npc.as_ref()) else { return };
        if let Some(room) = npc.inside.filter(|_| npc.head_wet <= 0.95) {
            room.breathe(vehicles);
        }
    }

    /// Whether an animal or a creature drags an NPC (`+652` 6).
    pub(in crate::physics) fn npc_dragged(&mut self, id: u32, dragged: bool) {
        if let Some(npc) = self.characters.get_mut(id).and_then(|e| e.npc.as_mut()) {
            npc.dragged = dragged;
        }
    }

    /// Event 80 `sync_object_physics` of a character (`sub_1404A7E50`):
    /// its health, what it holds on to, and its three bodies: the standing
    /// capsule, the crouched one, the foot.
    pub(crate) fn npc_blob(&self, id: u32, health: f32, attach: &[u8]) -> Option<Vec<u8>> {
        let e = &self.characters.list[self.npc_index(id)?];
        let mut out = Vec::with_capacity(4 + attach.len() + 3 * 64);
        out.extend(health.to_le_bytes());
        out.extend(attach);
        for body in [e.bodies.standing, e.bodies.crouched, e.bodies.foot] {
            let b = self.space.npc_body(body)?;
            out.extend(b.position.iter().flat_map(|v| v.to_le_bytes()));
            for v in b.turn.iter().chain(&b.velocity).chain(&b.spin) {
                out.extend((*v as f32).to_le_bytes());
            }
        }
        Some(out)
    }
}
