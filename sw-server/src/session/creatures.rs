//! The land animals near a player, on the host (`sw_core::creature`,
//! `physics::creatures`): what they see, how they fare, what they do and
//! what the players are told. Addresses are those of v1.15.33.
//!
//! The pass over the objects comes first (`sub_140631D90`: whom each sees,
//! and its health), then each one's own tick (`sub_14046C410`: the water,
//! its mind, its legs). Event 170 `sync_creature_state` tells what it is up
//! to, 171 `play_creature_sfx` its voice, 103 how it fares, and 102 and 109
//! what it does to others; where it is, `session::object_motion`.

use super::*;
use sw_core::creature::{Around, Creature, Crumb, Deed, Land, Other, Thing, Told, What};
use sw_proto::object::SceneAttachment;

/// Event 170 `sync_creature_state` (`sub_1401B2E60`).
fn sync_creature_state(id: u32, told: &Told) -> PoolItem {
    let mut body = Vec::with_capacity(52);
    body.extend(id.to_le_bytes());
    body.extend(told.state.to_le_bytes());
    body.extend(told.ticks.to_le_bytes());
    for v in told.goal {
        body.extend(v.to_le_bytes());
    }
    body.extend(told.timer.to_le_bytes());
    body.extend(told.rng.to_le_bytes());
    body.extend(told.target.to_le_bytes());
    body.extend(told.fetches.to_le_bytes());
    PoolItem { type_id: 170, body }
}

/// Event 171 `play_creature_sfx` (`sub_1401B2F70`).
fn play_creature_sfx(id: u32, group: u8, clip: u8) -> PoolItem {
    let mut body = id.to_le_bytes().to_vec();
    body.extend([group, clip]);
    PoolItem { type_id: 171, body }
}

/// What a dog runs after (0x140631D90): the flares that do not burn, a
/// large item somebody has just let go of, and the objects 67 and 71.
fn is_fetched(object: &Object) -> bool {
    match object.kind() {
        57 | 62 | 63 => matches!(object.flare_state, 1 | 4),
        67 | 71 => true,
        _ => matches!(&object.body, Body::Item(item) if crate::character::is_large(item.item)) && object.time_alive < 120,
    }
}

/// The world as a creature sees it.
struct Fields<'a> {
    s: &'a Sessions,
    seed: u32,
}

impl Fields<'_> {
    fn seen(&self, object: &Object) -> Option<Other> {
        let id = object.id as u32;
        let physics = self.s.physics.as_ref()?;
        match &object.body {
            Body::Character { vitals, character } => Some(Other {
                id,
                at: physics.character_position(id)?,
                what: What::Character { kind: character.char_type },
                health: vitals.health,
                follows: physics.follows(id),
            }),
            Body::Creature { vitals, .. } => {
                let ways = physics.creatures.of(id)?.creature.breed.ways;
                Some(Other { id, at: object.position(), what: What::Creature { ways }, health: vitals.health, follows: false })
            }
            _ => None,
        }
    }

    fn objects(&self) -> impl Iterator<Item = &Object> {
        let players = self.s.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| p.character.as_ref());
        players.chain(&self.s.loose)
    }
}

impl Land for Fields<'_> {
    fn rand(&mut self) -> i32 {
        draw(&mut self.seed)
    }

    fn aggressive(&self) -> bool {
        self.s.world.as_ref().and_then(World::settings).is_some_and(|s| s.sharks)
    }

    fn others(&self, id: u32) -> Vec<Other> {
        let mut others: Vec<Other> = self.objects().filter(|o| o.id as u32 != id).filter_map(|o| self.seen(o)).collect();
        others.sort_by_key(|o| o.id);
        others
    }

    fn other(&self, id: u32) -> Option<Other> {
        self.seen(self.s.loaded_object(id)?)
    }

    fn seen_first(&self, from: [f64; 3], to: [f64; 3]) -> Option<u32> {
        self.s.physics.as_ref()?.looks_at(from, to)
    }

    fn between(&self, from: [f64; 3], to: [f64; 3]) -> Vec<(u32, [f64; 3], f32)> {
        self.s.physics.as_ref().map(|p| p.living_between(from, to)).unwrap_or_default()
    }

    fn head(&self, id: u32) -> Option<[f64; 3]> {
        self.s.physics.as_ref()?.head_at(id)
    }

    fn thrown(&self, near: [f64; 3]) -> Vec<u32> {
        let Some(physics) = self.s.physics.as_ref() else { return Vec::new() };
        let close = |o: &Object| {
            let (at, mut far) = (o.position(), 0.0);
            (0..3).for_each(|k| far += (at[k] - near[k]) * (at[k] - near[k]));
            far < 100.0
        };
        let free = |id: u32| physics.movable_at(id).is_some() && !physics.object_is_held(id);
        let mut ids: Vec<u32> = self.s.loose.iter().filter(|o| is_fetched(o) && close(o) && free(o.id as u32)).map(|o| o.id as u32).collect();
        ids.sort_unstable();
        ids
    }

    fn thing(&self, id: u32) -> Option<Thing> {
        let physics = self.s.physics.as_ref()?;
        Some(Thing { at: physics.movable_at(id)?.0, held: physics.object_is_held(id) })
    }

    fn crumb(&mut self, of: u32, last: Option<[f64; 3]>) -> Option<Crumb> {
        self.s.physics.as_ref()?.crumb_of(of, last)
    }

    fn on_vehicle(&self, on: (u32, u32), place: [f64; 3]) -> Option<[f64; 3]> {
        self.s.physics.as_ref()?.on_vehicle(self.s.world.as_ref()?.spawned(), on, place)
    }

    fn noise(&self, at: [f64; 3]) -> Option<([f64; 3], f32)> {
        self.s.noises.nearest(at)
    }
}

/// The C library's `rand()`.
fn draw(seed: &mut u32) -> i32 {
    *seed = seed.wrapping_mul(214_013).wrapping_add(2_531_011);
    ((*seed >> 16) & 0x7FFF) as i32
}

impl Sessions {
    pub(super) fn creature_mind(&mut self, id: u32) -> Option<&mut Creature> {
        self.physics.as_mut()?.creatures.of_mut(id).map(|c| &mut c.creature)
    }

    /// The creatures' tick, before the step.
    pub(super) fn creature_pass(&mut self, tick: u32) {
        let Some(physics) = self.physics.as_mut() else { return };
        for (at, reach) in std::mem::take(&mut physics.heard) {
            self.noises.make(at, reach);
        }
        physics.keep_creatures(&self.loose);
        if physics.creatures.is_empty() {
            return;
        }
        let ids: Vec<u32> = physics.creatures.iter().map(|c| c.id).collect();
        // What it had in its mouth is gone from the world.
        let mouths: Vec<(u32, u32)> = physics.creatures.iter().filter_map(|c| Some((c.id, c.creature.carries?))).collect();
        for (id, object) in mouths {
            if self.loose_ref(object).is_none() {
                self.creature_carries(id, None);
            }
        }
        // `logic+3192`, counted down by the NPCs before.
        let due = self.npc_due == 0;
        // `logic+1164`: every 301 ticks all who are in a compartment breathe.
        let breathes = tick % 301 == 0;
        for &id in &ids {
            self.creature_holds_again(id);
            self.npc_attachments(id);
            self.creature_thinks(id, |c, frame, _, land, deeds| c.sense(frame, tick, land, deeds));
            self.creature_fares(id, tick, due, breathes);
        }
        let (Some(physics), Some(world)) = (self.physics.as_mut(), self.world.as_ref()) else { return };
        physics.creatures_seated_again(world.spawned());
        let rooms = physics.creature_rooms(world.spawned());
        for id in ids {
            let (Some(physics), Some(world)) = (self.physics.as_mut(), self.world.as_ref()) else { return };
            let Some(at) = physics.creatures.place(id) else { continue };
            let mut walker = physics.creatures[at].clone();
            physics.creature_lies(&mut walker);
            physics.wet_creature(world.spawned(), &rooms, &mut walker);
            let bodies = walker.bodies;
            physics.creatures[at] = walker;
            let mut strides = None;
            self.creature_thinks(id, |c, frame, held, land, deeds| strides = c.live(frame, held, land, deeds));
            if let Some(physics) = self.physics.as_mut() {
                if let Some(strides) = strides {
                    physics.walk_creature(bodies, &strides);
                }
                physics.creature_gait(id);
            }
        }
    }

    /// Something a creature works out from what is around it, and what
    /// comes of it.
    fn creature_thinks(&mut self, id: u32, mut thinks: impl FnMut(&mut Creature, &sw_core::animal::Frame, bool, &mut dyn Land, &mut Vec<Deed>)) {
        let Some(physics) = self.physics.as_ref() else { return };
        let Some(at) = physics.creatures.place(id) else { return };
        let (trunk, held) = (physics.creatures[at].bodies.trunk, physics.creatures[at].held());
        let Some(frame) = physics.animal_frame(trunk) else { return };
        // A copy, so that its looks still know whose body is whose.
        let mut creature = physics.creatures[at].creature.clone();
        let mut deeds = Vec::new();
        let mut fields = Fields { s: self, seed: self.host_seed };
        thinks(&mut creature, &frame, held, &mut fields, &mut deeds);
        self.host_seed = fields.seed;
        if let Some(known) = self.creature_mind(id) {
            *known = creature;
        }
        for deed in deeds {
            self.creature_does(id, deed);
        }
    }

    fn creature_does(&mut self, id: u32, deed: Deed) {
        match deed {
            Deed::Tell(told) => self.tell_everyone_item(&sync_creature_state(id, &told)),
            Deed::Sound { group, clip } => self.tell_everyone_item(&play_creature_sfx(id, group, clip)),
            Deed::Bite { target, amount } => {
                self.tell_everyone_item(&weapons::damage_character(target, amount, false, false, [0.0; 3]));
                self.npc_struck(target, sw_core::vitals::Blow { amount, head: false, explosive: false, fire: false });
                self.struck(target, amount);
            }
            Deed::Shove { target, force, at } => {
                let Some(physics) = self.physics.as_mut() else { return };
                if let Some(place) = physics.character_position(target) {
                    physics.push_character(target, force, [0, 1, 2].map(|i| place[i] + f64::from(at[i])));
                } else if let Some(trunk) = physics.creatures.of(target).map(|c| c.bodies.trunk) {
                    physics.push_creature(trunk, force, at);
                }
            }
            Deed::Take(object) => {
                // Request 6, passed on as event 23 `pickup_movable_object`.
                let mut body: Vec<u8> = [id, object].iter().flat_map(|v| v.to_le_bytes()).collect();
                body.push(1);
                body.extend([0u8; 12]);
                self.tell_everyone_item(&PoolItem { type_id: 23, body });
                self.creature_carries(id, Some(object));
            }
            Deed::Jump => {
                if let Some(physics) = self.physics.as_mut() {
                    physics.creature_jumps(id);
                }
            }
            Deed::Seize(other) => {
                self.tell_everyone_item(&animals::set_animal_dragging(id, other, true));
                self.creature_seizes(id, other);
            }
            Deed::LetGo => {
                self.tell_everyone_item(&animals::set_animal_dragging(id, 0, false));
                // Event 109 with its flag off puts it on what is under or
                // in it (0x140647850).
                let held = self.creature_mind(id).and_then(|c| c.holds);
                let ground = held.and_then(|held| self.physics.as_ref()?.ground_at_middle(held));
                self.creature_lets_go(id);
                if let (Some(held), Some(at), Some(physics)) = (held, ground, self.physics.as_mut()) {
                    physics.teleport_npc(held, at);
                }
            }
        }
    }

    /// Its health for a tick (the second half of `sub_140631D90`).
    fn creature_fares(&mut self, id: u32, tick: u32, due: bool, breathes: bool) {
        if let (true, Some(physics), Some(world)) = (breathes, self.physics.as_ref(), self.world.as_mut()) {
            physics.creature_breathes(world.spawned_mut(), id);
        }
        let Some(physics) = self.physics.as_ref() else { return };
        let Some(walker) = physics.creatures.of(id) else { return };
        let Some(frame) = physics.animal_frame(walker.bodies.trunk) else { return };
        let fires = ((id ^ tick) & 0x3F == 0).then(|| {
            // A tree right beside it burns it, and the cells of a vehicle
            // that burn.
            let tree = self.trees_heat(frame.at, 60.0);
            let tree = if tree > 0.9 { (tree - 0.9) * 10.0 * -20.0 } else { 0.0 };
            let least = tree.min(physics.board().hazards.burns(frame.at) * -20.0);
            self.world_fires.fires.iter().fold(least, |least, f| {
                let d = [0, 1, 2].map(|k| f.position[k] - frame.at[k]);
                let far = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
                let reach = f64::from(f.size.max(1.0) * f.size.max(1.0));
                if reach > far {
                    least.min((1.0 - (far / reach) as f32) * f.magnitude * -20.0)
                } else {
                    least
                }
            })
        });
        let inside = self.world.as_ref().and_then(|w| physics.creature_air(w.spawned(), id));
        let radiation = self.radiation_at(frame.at, inside.map(|(room, _)| room));
        let around = Around { seconds: 1.0 / 60.0, height: frame.at[1], velocity: frame.velocity, seated: walker.seat.is_some(), bed: walker.seat.map(|s| s.heal), air: inside.map(|(_, air)| air), radiation, fires };
        let mut creature = walker.creature.clone();
        let Some(at) = self.loose_at.find(&self.loose, id) else { return };
        let Body::Creature { vitals, .. } = &mut self.loose[at].body else { return };
        let mut body = npc::body_of(vitals, (creature.last_health, 0.0));
        let mut deeds = Vec::new();
        let mut seed = self.host_seed;
        let fared = creature.fare(&mut body, &around, &mut || draw(&mut seed), &mut deeds, due);
        creature.last_health = body.last_health;
        npc::put_back(vitals, &body);
        let told = fared.tell.then(|| npc::sync_character_health(id, vitals));
        self.host_seed = seed;
        if let Some(known) = self.creature_mind(id) {
            *known = creature;
        }
        for deed in deeds {
            self.creature_does(id, deed);
        }
        if let Some(event) = told {
            self.tell_everyone_item(&event);
        }
        // Event 103 of a dead one does it again on the host's own copy
        // (`sub_14064E080`): nobody carries a dead creature for long.
        if fared.died || fared.tell && !self.creature_mind(id).is_some_and(|c| c.alive) {
            self.creature_let_go_of(id);
        }
        if fared.lost {
            // `object+5`: it goes when the streamer lets it go.
            if let Some(object) = self.loose_mut(id) {
                object.is_discard = true;
            }
        }
    }

    /// Event 23 about a creature (`sub_14064BA50`): it takes the object up
    /// with its mouth, or lets go of what it has there. Its object says so,
    /// for who joins.
    pub(super) fn creature_carries(&mut self, id: u32, object: Option<u32>) {
        let Some(physics) = self.physics.as_mut() else { return };
        let attached = match object {
            Some(object) => {
                if !physics.creature_takes(id, object) {
                    return;
                }
                SceneAttachment { scene_object_id: object as i32, is_attached: true }
            }
            None => {
                if physics.creature_drops(id).is_none() {
                    return;
                }
                SceneAttachment::default()
            }
        };
        if let Some(creature) = self.creature_mind(id).filter(|_| object.is_some()) {
            creature.harm.knocked = true;
        }
        if let Some(Body::Creature { vitals, .. }) = self.loose_mut(id).map(|o| &mut o.body) {
            vitals.attach.carrying_object = attached;
        }
    }

    /// What its object says it has in its mouth, it has (`sub_140638130`):
    /// one of the two was away.
    fn creature_holds_again(&mut self, id: u32) {
        let Some(Body::Creature { vitals, .. }) = self.loose_ref(id).map(|o| &o.body) else { return };
        let says = vitals.attach.carrying_object;
        let has = self.physics.as_ref().and_then(|p| p.creatures.of(id)).is_some_and(|c| c.creature.carries.is_some());
        let object = says.scene_object_id as u32;
        match (says.is_attached, has) {
            (false, true) => self.creature_carries(id, None),
            (true, false) if self.loose_ref(object).is_some() => self.creature_carries(id, Some(object)),
            _ => {}
        }
    }

    /// An object that unloads: a creature leaves what it had in its mouth
    /// but goes on saying so (`sub_1404A5D80`), and a thing in a mouth is
    /// forgotten.
    pub(super) fn mouth_empties(&mut self, id: u32) {
        let Some(physics) = self.physics.as_mut() else { return };
        if let Some(find) = physics.creature_drops(id) {
            self.streamer.finds.retain(|(_, creature)| *creature != id);
            self.streamer.finds.push((find, id));
        } else if let Some(creature) = physics.mouth_with(id) {
            self.creature_carries(creature, None);
        }
    }

    /// `sub_1404A5820`: it gets up, whoever carries it puts it down, and it
    /// lets go of whom or what it has.
    pub(super) fn creature_let_go_of(&mut self, id: u32) {
        if self.creature_mind(id).is_some() && self.seats.seat_of(id).is_some() {
            self.gets_up(id);
        }
        self.creature_put_down(id);
        self.creature_lets_go(id);
        self.creature_carries(id, None);
    }

    /// Event 109 on the host's own copies (`sub_140647850`,
    /// `sub_1404A3100`).
    pub(super) fn creature_seizes(&mut self, id: u32, other: u32) {
        if self.any_character(other).is_none() {
            return;
        }
        self.let_go_of_all(other);
        self.creature_lets_go(id);
        if let Some(creature) = self.creature_mind(id) {
            creature.harm.knocked = true;
        }
        if self.npc_object(other).is_some() {
            self.npc_falls(other);
        }
        if let Some(Body::Character { vitals, .. }) = self.any_character(other).map(|o| &mut o.body) {
            vitals.attach.animal = SceneAttachment { scene_object_id: id as i32, is_attached: true };
        }
        if let Some(physics) = self.physics.as_mut() {
            physics.tie_creature_to_character(id, other);
        }
    }

    /// `sub_1404A36B0`: the character is free, one that lives stands up,
    /// and the creature has nothing in mind.
    pub(super) fn creature_lets_go(&mut self, id: u32) {
        let Some(held) = self.physics.as_mut().and_then(|p| p.untie_creature(id)) else { return };
        let mut lives = false;
        if let Some(Body::Character { vitals, .. }) = self.any_character(held).map(|o| &mut o.body) {
            vitals.attach.animal = SceneAttachment::default();
            lives = vitals.health > 0.0;
        }
        if let (true, Some(physics)) = (lives, self.physics.as_mut()) {
            physics.npc_revived(held);
        }
        if let Some(creature) = self.creature_mind(id) {
            creature.set_state(sw_core::creature::state::IDLE);
        }
    }

    /// Request 19 `attach_character_to_character` about a creature: it is
    /// carried. Whether it is one.
    pub(super) fn creature_picked_up(&mut self, carrier: u32, id: u32) -> bool {
        if !self.object_ref(id).is_some_and(|o| matches!(o.body, Body::Creature { .. })) {
            return false;
        }
        // Out of its seat, and the addons told (`sub_14064BE90`).
        if let Some(place) = self.seats.seat_of(id).map(|s| s.place) {
            self.addon_seat(id, &place, false);
        }
        self.creature_let_go_of(id);
        if let Some(physics) = self.physics.as_mut() {
            physics.gather_creature(id);
        }
        if self.physics.as_mut().is_some_and(|p| p.carry_creature(carrier, id)) {
            if let Some(creature) = self.creature_mind(id) {
                creature.harm.knocked = true;
            }
            self.says_it_carries(carrier, Some(id));
        }
        true
    }

    /// Event 101 on the host's own copy (`sub_14064D1C0`): one that lies
    /// dead comes back with 10 health, one that lives is healed.
    pub(super) fn creature_recovered(&mut self, id: u32, amount: f32, revive: bool) {
        let Some(Body::Creature { vitals, .. }) = self.loose_mut(id).map(|o| &mut o.body) else { return };
        if vitals.health > 0.0 {
            vitals.health_factor += amount;
        } else if revive && vitals.incapacitated_ticks as i32 > 0 {
            (vitals.health, vitals.incapacitated_ticks) = (10.0, crate::character::FULL_TICKS);
            self.creature_let_go_of(id);
            if let Some(creature) = self.creature_mind(id) {
                creature.alive = true;
            }
        }
    }

    /// Whatever creature a character carries is put down.
    pub(super) fn creature_dropped_by(&mut self, carrier: u32) {
        if let Some(id) = self.physics.as_ref().and_then(|p| p.creature_on(carrier)) {
            self.creature_put_down(id);
        }
    }

    pub(super) fn creature_put_down(&mut self, id: u32) {
        if let Some(carrier) = self.physics.as_mut().and_then(|p| p.put_creature_down(id)) {
            self.says_it_carries(carrier, None);
        }
    }

    /// Request 103 `pet_creature` {u32 character, u32 creature}
    /// (`sub_1406EF370` case 0x67).
    pub(super) fn pet_creature(&mut self, body: &[u8]) {
        let word = |at: usize| body.get(at..at + 4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
        let (Some(by), Some(id)) = (word(0), word(4)) else { return };
        let Some(told) = self.creature_mind(id).map(|c| c.petted(by)) else { return };
        self.tell_everyone_item(&sync_creature_state(id, &told));
    }

    /// `setCreatureMoveTarget` (state 2, no word to the players but the
    /// creature's own next tick).
    pub(crate) fn send_creature(&mut self, id: u32, to: [f64; 3]) {
        if let Some(creature) = self.creature_mind(id) {
            creature.set_state(sw_core::creature::state::GO);
            creature.goal = to;
        }
    }

    /// Event 86 on the host's own copy.
    pub(super) fn creature_put(&mut self, id: u32) {
        let Some(at) = self.loose_ref(id).filter(|o| matches!(o.body, Body::Creature { .. })).map(|o| o.transform) else { return };
        if let Some(physics) = self.physics.as_mut() {
            physics.put_creature(id, &at);
        }
    }

    /// The creatures' objects are where their trunks went.
    pub(super) fn creatures_moved(&mut self) {
        let Some(physics) = self.physics.as_mut().filter(|p| !p.creatures.is_empty()) else { return };
        physics.creatures_stepped();
        for object in self.loose.iter_mut().filter(|o| matches!(o.body, Body::Creature { .. })) {
            if let Some(transform) = physics.creature_transform(object.id as u32) {
                object.transform = transform;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::lab::Lab;
    use super::*;
    use sw_core::space::{with_backend, Backend};

    fn word(item: &PoolItem, at: usize) -> u32 {
        u32::from_le_bytes(item.body[at..at + 4].try_into().unwrap())
    }

    fn lab(script: &str) -> Option<Lab> {
        let mut lab = Lab::new(script, &[])?;
        // The arid DLC, for the addon.
        lab.s.addons.as_mut().unwrap().with_arid_dlc();
        Some(lab)
    }

    /// A goat is sent some metres off, walks there on its own legs, and the
    /// players hear what it is about. (The original's
    /// creatures could not be measured: they need the arid DLC.)
    #[test]
    fn a_creature_walks_where_it_is_sent() {
        with_backend(Backend::Bullet, || {
            let script = "function act(t) if t == 0 then who.goat = server.spawnCreature(at(4, 0.4, -7), 40, 1) goat = who.goat end\n\
                if t == 120 then server.setCreatureMoveTarget(who.goat, at(14, 0, -4)) end end";
            let Some(mut lab) = lab(script) else { return };
            lab.until(119);
            let (id, start) = (lab.id("goat"), lab.at(lab.id("goat")));
            println!("rests {start:?}");
            let mut heard = Vec::new();
            for t in (150..=720).step_by(30) {
                heard.extend(lab.hear(t, &[170, 171, 80, 86]));
                println!("{t} {:.3?} {:?}", lab.at(id), lab.s.creature_mind(id).map(|m| m.state));
            }
            let end = lab.at(id);
            assert!((start[0] - end[0]).hypot(start[2] - end[2]) > 6.0, "{start:?} {end:?}");
            let states: Vec<u32> = heard.iter().filter(|(_, i)| i.type_id == 170 && word(i, 0) == id).map(|(_, i)| word(i, 4)).collect();
            assert_eq!(states.first(), Some(&sw_core::creature::state::GO));
            assert!(heard.iter().all(|(_, i)| i.type_id != 170 || i.body.len() == 52));
            assert!(!heard.iter().any(|(_, i)| [80, 86].contains(&i.type_id) && word(i, 0) == id));
        });
    }

    /// Hurt by an addon's fire it is told as event 103, killed it lies
    /// there; petted (request 103) it stands still and the players hear so.
    #[test]
    fn a_creature_is_petted_and_dies() {
        with_backend(Backend::Bullet, || {
            let script = "function act(t) if t == 0 then who.goat = server.spawnCreature(at(1.5, 1, 0), 40, 1) goat = who.goat end\n\
                if t == 200 then server.killCharacter(who.goat) end end";
            let Some(mut lab) = lab(script) else { return };
            lab.until(100);
            let id = lab.id("goat");
            let mut request = 7u32.to_le_bytes().to_vec();
            request.extend(id.to_le_bytes());
            lab.ask(103, request);
            assert_eq!(lab.s.creature_mind(id).unwrap().state, sw_core::creature::state::PETTED);
            assert!(lab.told.iter().any(|i| i.type_id == 170 && (word(i, 0), word(i, 4)) == (id, 8)), "{:?}", lab.told);
            let heard = lab.hear(210, &[100, 103]);
            assert!(heard.iter().any(|(_, i)| i.type_id == 100 && word(i, 0) == id));
            assert!(!lab.s.creature_mind(id).unwrap().alive);
        });
    }
}
