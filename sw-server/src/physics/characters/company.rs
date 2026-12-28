//! Characters with one another, on the host: one carried by another
//! (request 19, `sub_1404A0B50` / `sub_1404A3A60`), and NPCs that follow
//! somebody (request 20, `sub_14064C230`, `sub_140637340`). Addresses are
//! those of v1.15.33.
//!
//! Who follows walks after the one before it. A player drops crumbs a
//! quarter of a metre apart where he stands, on the ground or on a
//! vehicle, and where he jumps (`sub_140630780`); the follower goes from
//! one to the next and hands each to whoever follows it. It is lost when
//! it is over 8 m behind after having been near, or walked four seconds
//! without reaching anything.
//!
//! What is not here: crumbs of ladders (kinds 3 and 4), so it does not
//! climb after its leader; a carried player's bodies (only an NPC is
//! carried, its carrier may be anybody).

use std::collections::VecDeque;

use super::npc::{FAST, FORWARD, JUMP_UP};
use super::*;

/// One character carrying another (`+8464`, `+8456`, `+8496`).
#[derive(Debug, Clone, Copy)]
pub(super) struct Carry {
    carrier: u32,
    carried: u32,
    /// `+8504`, `+8508`: thrown, and the ticks it is still held.
    thrown: Option<u32>,
}

/// A crumb (136 bytes): where somebody stood, or jumped, on the ground or
/// on a body of a vehicle (then the place is that body's).
#[derive(Debug, Clone, Copy)]
struct Crumb {
    jump: bool,
    place: Place,
    /// `+112`: where that is in the world now.
    at: [f64; 3],
}

/// What a follower keeps (`+1832..+1941`, `+2016`).
#[derive(Debug, Default)]
pub(super) struct Trail {
    leader: Option<u32>,
    crumbs: VecDeque<Crumb>,
    /// Ticks it walks without reaching a crumb.
    stuck: u32,
    /// `+1941`: it has not been near its leader yet.
    far: bool,
}

/// Ticks a thrown one is still held before its carrier, and how far.
const THROW_TICKS: u32 = 6;
const THROW_REACH: f32 = 0.5;
/// Ticks without a crumb reached after which a follower is lost.
const STUCK: u32 = 0xF0;

fn distance(a: [f64; 3], b: [f64; 3]) -> f32 {
    let d = [0, 1, 2].map(|k| a[k] - b[k]);
    (d[1] * d[1] + d[0] * d[0] + d[2] * d[2]).sqrt() as f32
}

fn flat(a: [f64; 3], b: [f64; 3]) -> f32 {
    let (x, z) = ((a[0] - b[0]) as f32, (a[2] - b[2]) as f32);
    (z * z + x * x).sqrt()
}

impl Physics {
    fn character_index(&self, id: u32) -> Option<usize> {
        self.characters.index(id)
    }

    /// Who carries somebody or something or is in something's jaws.
    pub(crate) fn tied(&self) -> Vec<u32> {
        let carriers = self.characters.carries.iter().map(|c| c.carrier).chain(self.creatures.iter().filter_map(|c| c.carrier));
        let held = self.animals.iter().filter_map(|a| a.animal.holds).chain(self.creatures.iter().filter_map(|c| c.creature.holds));
        carriers.chain(held).chain(self.object_carriers()).collect()
    }

    /// Whether whom a character carries is thrown already (`+8504`).
    pub(crate) fn throwing(&self, id: u32) -> bool {
        self.characters.carries.iter().any(|c| c.carrier == id && c.thrown.is_some())
    }

    /// The standing capsule of a character, the way it looks and where it
    /// is.
    pub(in crate::physics) fn stands(&self, id: u32) -> Option<(sw_core::space::BodyId, f32, [f64; 3])> {
        let e = &self.characters.list[self.character_index(id)?];
        Some((e.bodies.standing, e.look[0], e.position))
    }

    /// Whether a character goes after another (`object+940`).
    pub(crate) fn follows(&self, id: u32) -> bool {
        self.characters.trails.get(&id).is_some_and(|t| t.leader.is_some())
    }

    /// Whom a character carries.
    pub(crate) fn carrying(&self, id: u32) -> Option<u32> {
        self.characters.carries.iter().find(|c| c.carrier == id).map(|c| c.carried)
    }

    /// Who carries a character.
    pub(crate) fn carrier_of(&self, id: u32) -> Option<u32> {
        self.characters.carries.iter().find(|c| c.carried == id).map(|c| c.carrier)
    }

    /// `sub_1404A0B50`: `carrier`, on its own feet and carrying nobody,
    /// takes the NPC `carried` up, a ragdoll put together again first
    /// (`sub_14064BE90`). Whether it did.
    pub(crate) fn carry(&mut self, carrier: u32, carried: u32) -> bool {
        let (Some(c), Some(i)) = (self.character_index(carrier), self.npc_index(carried)) else { return false };
        let busy = self.characters.list[c].seated || self.pulls(carrier) || self.carrying(carrier).is_some() || self.carrier_of(carrier).is_some() || self.characters.trails.contains_key(&carrier);
        if carrier == carried || busy || self.carrier_of(carried).is_some() || self.characters.list[i].seated {
            return false;
        }
        let dead = self.characters.list[i].dead;
        self.npc_revived(carried);
        self.characters.list[i].dead = dead;
        self.stop_following(carried);
        self.characters.carries.push(Carry { carrier, carried, thrown: None });
        let (at, by) = (self.characters.list[c].position, self.characters.list[c].bodies);
        self.put_npc(i, at, true);
        self.npc_taken_up(i);
        self.space.carry_npc(self.characters.list[i].bodies, by);
        true
    }

    /// `sub_1404A3A60`: whom `carrier` carries is put down half a metre
    /// before it, or thrown: held there six ticks more, then let go with
    /// the speed that gave it. Whether it carried anybody.
    pub(crate) fn put_down(&mut self, carrier: u32, throw: bool) -> bool {
        let Some(k) = self.characters.carries.iter().position(|c| c.carrier == carrier) else { return false };
        let carried = self.characters.carries[k].carried;
        let yaw = self.character_index(carrier).map_or(0.0, |c| self.characters.list[c].look[0]);
        let ahead = [yaw.sin() * THROW_REACH, 0.0, yaw.cos() * THROW_REACH];
        let Some(i) = self.npc_index(carried) else {
            self.characters.carries.remove(k);
            return true;
        };
        if throw {
            if self.characters.carries[k].thrown.is_none() {
                self.characters.carries[k].thrown = Some(THROW_TICKS);
                self.npc_thrown(i, THROW_TICKS + 10);
                self.space.hold_npc_ahead(self.characters.list[i].bodies, ahead);
            }
            return true;
        }
        self.characters.carries.remove(k);
        let e = &self.characters.list[i];
        let at = [0, 1, 2].map(|k| e.position[k] + f64::from(ahead[k]));
        self.space.put_npc_down(e.bodies);
        self.put_npc(i, at, true);
        self.npc_let_go_of(i, Some(10));
        true
    }

    /// The end of a carrier's tick (0x14043AC90 past the water): a thrown
    /// one is let go when its ticks are over.
    pub(super) fn throws(&mut self) {
        let mut k = 0;
        while k < self.characters.carries.len() {
            match self.characters.carries[k].thrown {
                Some(0) => {
                    let c = self.characters.carries.remove(k);
                    if let Some(i) = self.npc_index(c.carried) {
                        self.space.put_npc_down(self.characters.list[i].bodies);
                        self.npc_let_go_of(i, None);
                    }
                    continue;
                }
                Some(n) => self.characters.carries[k].thrown = Some(n - 1),
                None => {}
            }
            k += 1;
        }
    }

    /// Characters that are no more: nobody carries them or is carried by
    /// them.
    pub(super) fn company_gone(&mut self, live: &[Live]) {
        let here = |id: u32| live.iter().any(|l| l.id == id);
        let gone: Vec<u32> = self.characters.carries.iter().filter(|c| !here(c.carrier) || !here(c.carried)).map(|c| c.carrier).collect();
        for carrier in gone {
            self.put_down(carrier, false);
        }
        let gone: Vec<u32> = self.characters.trails.keys().copied().filter(|id| !here(*id)).collect();
        for id in gone {
            self.stop_following(id);
        }
    }

    /// Request 20 on the host (`sub_14064C230`): `follower`, an NPC on its
    /// own feet, goes after `leader`, before whoever followed that one
    /// already; one that follows somebody stops.
    pub(crate) fn follow(&mut self, leader: u32, follower: u32) {
        let Some(i) = self.npc_index(follower) else { return };
        if leader == follower || self.character_index(leader).is_none() {
            return;
        }
        if self.characters.trails.contains_key(&follower) {
            self.stop_following(follower);
            return;
        }
        if self.characters.list[i].seated || self.carrier_of(follower).is_some() || self.carrying(follower).is_some() {
            return;
        }
        if let Some(next) = self.follower_of(leader) {
            let t = self.characters.trails.get_mut(&next).expect("a follower");
            (t.leader, t.stuck) = (Some(follower), 0);
        }
        self.characters.trails.insert(follower, Trail { leader: Some(leader), far: true, ..Trail::default() });
        self.npc_follows(follower, true);
    }

    /// The crumbs before a follower.
    #[cfg(test)]
    pub(crate) fn crumbs(&self, follower: u32) -> usize {
        self.characters.trails.get(&follower).map_or(0, |t| t.crumbs.len())
    }

    pub(crate) fn follower_of(&self, leader: u32) -> Option<u32> {
        self.characters.trails.iter().find(|(_, t)| t.leader == Some(leader)).map(|(id, _)| *id)
    }

    /// `sub_1404A4D70`: it stops; whoever followed it follows the one it
    /// did, with the crumbs it had left.
    pub(crate) fn stop_following(&mut self, follower: u32) {
        let next = self.follower_of(follower);
        let Some(trail) = self.characters.trails.remove(&follower) else { return };
        self.npc_follows(follower, false);
        if let Some(t) = next.and_then(|next| self.characters.trails.get_mut(&next)) {
            (t.leader, t.stuck) = (trail.leader, 0);
            t.crumbs.extend(trail.crumbs);
        }
    }

    /// The part of the pass over the characters (`sub_140630780`) that is
    /// about following: for each in turn, the crumb it drops for the one
    /// behind it when it is a player, then its own way after the one before
    /// it when it `walks`: only a `char_type` of 1 does (LABEL_79), the
    /// other kind stays where it is and follows nobody.
    pub(crate) fn company(&mut self, vehicles: &[Vehicle], walks: impl Fn(u32) -> bool) {
        if self.characters.trails.is_empty() {
            return;
        }
        let mut trails = std::mem::take(&mut self.characters.trails);
        for t in trails.values_mut() {
            for c in &mut t.crumbs {
                if let Some(at) = self.place_in_world(vehicles, c.place) {
                    c.at = at;
                }
            }
        }
        let mut lost = Vec::new();
        for i in 0..self.characters.list.len() {
            let id = self.characters.list[i].id;
            // `if (*v12) goto LABEL_79`: an NPC leaves none of its own, whoever
            // is behind it gets those it reached.
            if self.characters.list[i].npc.is_none() {
                if let Some(t) = trails.values_mut().find(|t| t.leader == Some(id)) {
                    self.drop_crumb(i, t);
                }
            }
            if !trails.contains_key(&id) || !walks(id) {
                continue;
            }
            if let Some(mut t) = trails.remove(&id) {
                let (stays, reached) = self.goes_after(i, &mut t);
                if !stays {
                    lost.push(id);
                }
                for c in reached {
                    if let Some(next) = trails.values_mut().find(|n| n.leader == Some(id)) {
                        next.crumbs.push_back(c);
                    }
                }
                trails.insert(id, t);
            }
        }
        self.characters.trails = trails;
        for id in lost {
            self.stop_following(id);
        }
    }

    /// A crumb where a player is now, unless the last is within a quarter
    /// of a metre: where he jumped, or where he stands dry on the ground -
    /// no loose thing, `+1816` - or on a vehicle.
    fn drop_crumb(&self, i: usize, t: &mut Trail) {
        let e = &self.characters.list[i];
        if t.crumbs.back().is_some_and(|c| {
            let d = [0, 1, 2].map(|k| e.position[k] - c.at[k]);
            ((d[1] * d[1] + d[0] * d[0] + d[2] * d[2]) as f32) <= 0.0625
        }) {
            return;
        }
        let grounded = self.space.character_grounded(e.bodies);
        let jump = e.keys.buttons & JUMP_UP != 0 && grounded;
        // The vehicle he stands on, as his client says it.
        let on = e.last.vehicle != 0;
        if !jump && !on && (!grounded || e.wet > 0.0 || self.on_something_loose(e.bodies)) {
            return;
        }
        let place = if on { e.last } else { Place { position: e.position, vehicle: 0, body: 0 } };
        t.crumbs.push_back(Crumb { jump, place, at: e.position });
    }

    /// What a character leaves for a creature that goes after it
    /// (0x140631D90): a crumb where it jumps, on the vehicle it stands on,
    /// or on dry ground, a quarter of a metre from the last.
    pub(in crate::physics) fn leaves_crumb(&self, id: u32, last: Option<[f64; 3]>) -> Option<(bool, Option<Place>, [f64; 3])> {
        let e = &self.characters.list[self.character_index(id)?];
        if last.is_some_and(|last| {
            let d = [0, 1, 2].map(|k| e.position[k] - last[k]);
            ((d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) as f32) <= 0.0625
        }) {
            return None;
        }
        let grounded = self.space.character_grounded(e.bodies);
        let jump = e.keys.buttons & JUMP_UP != 0 && grounded;
        let on = (e.last.vehicle != 0).then_some(e.last);
        (jump || on.is_some() || grounded && e.wet <= 0.0).then_some((jump, on, e.position))
    }

    /// A place on a vehicle's body, in the world.
    pub(crate) fn on_vehicle(&self, vehicles: &[Vehicle], (vehicle, body): (u32, u32), position: [f64; 3]) -> Option<[f64; 3]> {
        self.place_in_world(vehicles, Place { position, vehicle, body })
    }

    /// Where a character's head is, as others look at it.
    pub(crate) fn head_at(&self, id: u32) -> Option<[f64; 3]> {
        Some(self.head_of(self.character_index(id)?))
    }

    /// Whether the first body the foot touches is a loose object's.
    fn on_something_loose(&self, bodies: CharacterBodies) -> bool {
        self.space.character_stands_on(bodies).is_some_and(|b| self.movable_of_body(b).is_some())
    }

    /// `sub_140637340`: the follower `i` goes toward its next crumb, or
    /// its leader. Whether it still follows, and the crumbs it reached.
    fn goes_after(&mut self, i: usize, t: &mut Trail) -> (bool, Vec<Crumb>) {
        let mut reached = Vec::new();
        let Some(leader) = t.leader.and_then(|l| self.character_index(l)) else { return (false, reached) };
        if t.stuck > STUCK {
            return (false, reached);
        }
        let (me, wet) = (self.characters.list[i].position, self.characters.list[i].wet);
        let (at, leader_wet) = (self.characters.list[leader].position, self.characters.list[leader].wet);
        let far = distance(at, me);
        let left = t.crumbs.len();
        let (walks, runs, tries) = if left > 0 {
            let walks = left > 4 || far > 1.5;
            (walks, (walks && left > 8) || far > 2.5, walks)
        } else {
            let walks = far > 1.5;
            (walks, far > 2.5, walks && (wet <= 0.0 || leader_wet <= 0.0))
        };
        t.stuck = if tries { t.stuck + 1 } else { 0 };
        let next = t.crumbs.front().copied();
        let to_next = next.map(|c| distance(c.at, me));
        let level = flat(at, me);
        if to_next.map_or(level, |d| level.min(d)) <= 8.0 {
            t.far = false;
        } else if !t.far {
            return (false, reached);
        }
        if walks {
            self.walk_toward(i, next.map_or(at, |c| c.at), runs);
        }
        let grounded = self.space.character_grounded(self.characters.list[i].bodies);
        if let (Some(c), Some(d)) = (next, to_next) {
            if d < 0.5 && (!c.jump || grounded) {
                t.stuck = 0;
                if c.jump {
                    self.npc_input(i).buttons |= JUMP_UP;
                }
                reached.push(c);
                t.crumbs.pop_front();
            }
        }
        // Of those it is at already, up to the first jump, the last.
        let mut k = 0;
        while k < t.crumbs.len() && !t.crumbs[k].jump {
            if k > 0 && distance(t.crumbs[k].at, me) < 0.5 {
                t.crumbs.drain(..k);
                k = 0;
            }
            k += 1;
        }
        (true, reached)
    }

    /// `sub_140445610`: an NPC means to look at a place and to walk, or
    /// run, that way in its next tick.
    pub(super) fn walk_toward(&mut self, i: usize, to: [f64; 3], runs: bool) {
        let e = &self.characters.list[i];
        let d = [0, 1, 2].map(|k| (to[k] - e.position[k]) as f32);
        let l = ((d[1] * d[1] + d[0] * d[0]) + d[2] * d[2]).sqrt();
        let d = d.map(|v| v / l);
        let m = look_matrix(e.look);
        let yaw = skeleton::angle([d[0], d[2]], [m[6], m[8]]) + e.look[0];
        let up = ((m[4] * d[1] + m[3] * d[0]) + m[5] * d[2]).max(-1.0).min(1.0);
        let pitch = (up.acos() - 1.570_796_4) + e.look[1];
        let id = e.id;
        self.npc_aims(id, [yaw, pitch]);
        let keys = self.npc_input(i);
        keys.buttons |= FORWARD;
        if runs {
            keys.buttons |= FAST;
        } else {
            keys.buttons &= !FAST;
        }
    }
}
