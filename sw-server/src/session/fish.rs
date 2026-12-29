//! The world's fish on the server (`sw_core::fish`, `reference/notes/fish.md`):
//! the wildlife manager's tick as the host runs it (`sub_1404992E0` ->
//! `sub_14049A740`) - new fish near the players (event 104), fish far from
//! everyone gone (105), one fish a tick told how it behaves (106) - the
//! motion of every fish told to each player by distance (132,
//! `sub_1405C7680`), what the lobster pots did (195, and request 39 put to
//! the server itself), and the requests about fish: 39 `spawn_fish`
//! (`sub_140498D60` on the host's apply), 79 `collect_fish`
//! (`sub_140604CF0`), 112 `load_fish` (`sub_140605680`).
//!
//! Each fish swims a physics body (`sw_core::fish::swim`,
//! `physics::fishes`), from what scares it and the lures of request 109.

use super::*;
use crate::character as ch;
use sw_core::fish::swim::{Hook, Lure, Scare, Word};
use sw_core::fish::{self, Change, Fish, Hotspot, Sea, Wildlife};
use sw_proto::object::Item;

/// Read a `u32` of a body.
fn word(body: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(body.get(at..at + 4)?.try_into().ok()?))
}

/// What the world answers the population step: the sea's surface of the
/// physics (`sub_1401D2B30`) and the floor of the islands of event 67
/// (`sub_1401D8DA0`).
struct Waters<'a> {
    physics: Option<&'a crate::physics::Physics>,
    world: Option<&'a World>,
}

impl Sea for Waters<'_> {
    fn surface(&self, at: [f64; 3]) -> f32 {
        self.physics.map_or(0.0, |p| p.water_height(at[0], at[2]) as f32)
    }

    fn floor(&self, x: f64, z: f64) -> f32 {
        self.world.and_then(|w| w.sea_floor_height_at(x, z)).unwrap_or(0.0)
    }
}

/// The ticks a fish's motion is told no more often than (`age > 10`), and
/// how near it is told that often (`d < 25`).
const MOTION_MIN_AGE: u32 = 10;
const MOTION_NEAR: f32 = 25.0;
/// How near (beyond its radius) a fish is told how it behaves (`< 50.0`).
const SYNC_NEAR: f32 = 50.0;
/// How far the round robin's two probes look ahead of the fish (4 m) at
/// +-0.2 rad (`sub_14049A740` 0x14049B6xx).
const PROBE: f64 = 4.0;
const PROBE_TURN: f64 = 0.2;

impl Sessions {
    /// Takes in the world's fish from what the world gives a joining
    /// client: event 65's third blob (`fish_uid`, the fish, the hotspots,
    /// `sub_140737AF0`) and event 164 (whether the world has wildlife).
    pub(super) fn wildlife_from_world(&mut self) {
        let mut wildlife = Wildlife::new();
        if let Some(world) = &self.world {
            if let Some(Event::LoadEnvState { blobs }) = world.recorded(65).and_then(|b| Event::decode_body(65, &mut sw_proto::Reader::new(b))) {
                if let Some((uid, hotspots)) = read_wildlife_blob(&blobs[2]) {
                    wildlife.next_id = uid;
                    wildlife.hotspots = hotspots;
                }
            }
            wildlife.enabled = match world.recorded(164).and_then(|b| Event::decode_body(164, &mut sw_proto::Reader::new(b))) {
                Some(Event::SetWildlifeEnabled { on }) => on,
                // A world that does not tell its clients that it has
                // wildlife (event 164 sets their manager's `+1860`) has
                // none: their managers would not take fish either.
                _ => false,
            };
        }
        self.wildlife = wildlife;
    }

    /// Where a peer sees from (`P+64`).
    fn view_of(p: &Peer) -> Option<[f64; 3]> {
        p.view_or_character()
    }

    /// One tick of the world's fish, after the vehicles' (the order of
    /// `sub_1404F34E0`): 132 first (the scene tick's emitter), then the
    /// manager.
    pub(super) fn fish_tick(&mut self, tick: u32) {
        if !self.wildlife.enabled {
            return;
        }
        if let Some(physics) = &self.physics {
            physics.fish_moved(&mut self.wildlife.fish);
        }
        self.tell_fish_motion(tick);
        // The characters of the peers, in the order of the peer list.
        let players: Vec<[f64; 3]> = self.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(Self::view_of).collect();
        let in_game = self.peers.iter().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()).count();
        let sea = Waters { physics: self.physics.as_ref(), world: self.world.as_ref() };
        // The host's own peer is one of the list: one heading more.
        let changes = self.wildlife.populate(&players, in_game + 1, &sea);
        for change in changes {
            match change {
                Change::Spawned { kind, at, headings } => {
                    // The host's apply of its own event 104 (`sub_140498D60`).
                    self.wildlife.add(kind, 0, at, headings[0], 1.0);
                    let mut rest = headings.into_iter().skip(1);
                    for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
                        let direction = rest.next().unwrap_or([0.0, -0.0, 1.0]);
                        let event = Event::SpawnFish { dword_10: kind, dword_14: 0, position: at, direction, float_3c: 1.0 };
                        send_event(p, &event, &mut self.log);
                    }
                }
                Change::Despawned { id } => self.tell_everyone(&Event::DespawnFish { fish_id: id }),
            }
        }
        // A hooked one pulls away from where its angler is now
        // (0x1404EE9B0: `+496` from the character `+488`).
        let anglers: Vec<(u32, [f64; 3])> = self.wildlife.fish.iter().filter_map(|f| Some((f.id, self.loaded_object(f.swim.hook?.character)?.position()))).collect();
        for (id, at) in anglers {
            if let Some(hook) = self.wildlife.fish.iter_mut().find(|f| f.id == id).and_then(|f| f.swim.hook.as_mut()) {
                hook.at = at;
            }
        }
        let scares = self.fish_scares();
        self.fish_lures.retain(|l| l.ticks > 0);
        if let Some(physics) = &mut self.physics {
            let vehicles = self.world.as_ref().map_or(&[][..], |w| w.spawned());
            let told = physics.fish_swim(vehicles, &mut self.wildlife.fish, &scares, &mut self.fish_lures);
            for (id, word) in told {
                self.fish_says(id, word);
            }
        }
        self.probe_and_sync();
    }

    /// What scares fish and crabs this tick (`sub_1404ED550`): every
    /// character, whatever fell into the water, and the lures fish took.
    /// A noise scares them as far as a quarter of its reach, 40 m at most.
    fn fish_scares(&mut self) -> Vec<Scare> {
        let players = self.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| p.character.as_ref());
        let people = players.chain(&self.loose).filter(|o| matches!(o.body, Body::Character { .. }));
        let mut went = HashMap::default();
        let mut scares = Vec::new();
        for o in people {
            let (id, at) = (o.id as u32, o.position());
            let before = self.fish_saw.get(&id).copied().unwrap_or(at);
            let d = [0, 1, 2].map(|k| before[k] - at[k]);
            scares.push(Scare { at, radius: 5.0, quick: Some((d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) as f32) });
            went.insert(id, at);
        }
        self.fish_saw = went;
        for id in self.physics.iter().flat_map(|p| p.splashes()) {
            if let Some(o) = self.loose.iter().find(|o| o.id as u32 == id) {
                scares.push(Scare { at: o.position(), radius: 10.0, quick: None });
            }
        }
        scares.extend(self.noises.iter().map(|n| Scare { at: n.at, radius: (n.reach * 0.25).min(40.0), quick: None }));
        for lure in &mut self.fish_lures {
            lure.ticks -= 1;
            if lure.taken {
                scares.push(Scare { at: lure.at, radius: 10.0, quick: None });
            }
        }
        scares
    }

    /// Event 106 `sync_fish` of a fish as it is now.
    fn sync_fish(fish: &Fish) -> Event {
        Event::SyncFish {
            fish_id: fish.id,
            state: fish.state,
            float_18: fish.steer[0],
            float_1c: fish.steer[1],
            heading: fish.heading,
            timers: fish.timers.map(|t| t as u16),
        }
    }

    /// What a fish's tick had to tell: to every peer, the host's own copy
    /// too.
    fn fish_says(&mut self, id: u32, word: Word) {
        match word {
            Word::Behaves => {
                if let Some(event) = self.wildlife.get(id).map(Self::sync_fish) {
                    self.tell_everyone(&event);
                }
            }
            Word::Hooks { lure, kind, from } => {
                let mut body = Vec::with_capacity(84);
                for v in [lure.character, lure.float, lure.hook, id, kind] {
                    body.extend(v.to_le_bytes());
                }
                for v in from {
                    body.extend(v.to_le_bytes());
                }
                self.hook_fish(&body);
                self.tell_everyone_item(&PoolItem { type_id: 179, body });
            }
        }
    }

    /// Event 179 `hook_fish` on the host's own copy: the character, the
    /// float, the hook, the fish, what happens (0 it is on the hook, 1 off,
    /// 2 it only bit, 3 it tears itself off), and the fish's matrix as seen
    /// from the lure.
    pub(super) fn hook_fish(&mut self, body: &[u8]) {
        let (Some(character), Some(float), Some(hook), Some(id), Some(kind)) = (word(body, 0), word(body, 4), word(body, 8), word(body, 12), word(body, 16)) else { return };
        let Some(angler) = self.character_by_id(character).map(|c| c.position()) else { return };
        let taken = self.wildlife.fish.iter().any(|f| f.swim.hook.is_some_and(|h| h.hook == hook));
        let lure = self.fish_lures.iter().find(|l| l.hook == hook).map(|l| l.at);
        let Some(physics) = self.physics.as_mut() else { return };
        let Some((mut hooked, _, _)) = physics.movable_state(hook) else { return };
        let Some(floats) = physics.movable_state(float).map(|(m, _, _)| [m[12], m[13], m[14]]) else { return };
        let Some(fish) = self.wildlife.fish.iter_mut().find(|f| f.id == id) else { return };
        match kind {
            0 if fish.swim.hook.is_none() && !taken => {
                let from: Option<Vec<f32>> = body.get(20..84).map(|b| b.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().expect("4 bytes"))).collect());
                let Some(from) = from.filter(|m| m.iter().all(|v| v.abs() < 1e6)) else { return };
                // The hook goes where the angler said the lure is.
                if let Some(lure) = lure {
                    hooked[12..15].copy_from_slice(&lure);
                    physics.put_movable(hook, &hooked);
                }
                let at = [hooked[12], hooked[13], hooked[14]];
                fish.transform = std::array::from_fn(|k| f64::from(from[k]) + if (12..15).contains(&k) { at[k - 12] } else { 0.0 });
                if physics.hang_fish(fish, hook) {
                    fish.swim.hook = Some(Hook { character, float, hook, at: angler });
                    fish.swim.hung = 0;
                }
                physics.push_movable(float, [0.0, -2000.0, 0.0], floats);
            }
            2 => physics.push_movable(float, [0.0, -1000.0, 0.0], floats),
            1 => {
                fish.swim.hook = None;
                physics.unhang_fish(id);
            }
            3 if fish.swim.hook.is_some_and(|h| h.hook == hook) => {
                if fish.swim.wet > 0.5 {
                    physics.push_movable(float, [0.0, -2000.0, 0.0], floats);
                }
                fish.breaks_free();
                physics.unhang_fish(id);
            }
            _ => {}
        }
    }

    /// The fish on a hook that goes is off it (`sub_1404A45C0`).
    pub(super) fn fish_off(&mut self, hook: u32) {
        for fish in self.wildlife.fish.iter_mut().filter(|f| f.swim.hook.is_some_and(|h| h.hook == hook)) {
            fish.swim.hook = None;
            if let Some(physics) = self.physics.as_mut() {
                physics.unhang_fish(fish.id);
            }
        }
    }

    /// Request 109 `update_fishing_lure` (`sub_1404ECEB0`): where an
    /// angler's lure is, kept for 90 ticks. Not the original's: only of a
    /// character there is, and one lure of each, so that a client cannot
    /// make the list longer than the characters are many.
    pub(super) fn update_fishing_lure(&mut self, body: &[u8]) {
        let (Some(character), Some(float), Some(hook)) = (word(body, 0), word(body, 4), word(body, 8)) else { return };
        if body.len() < 36 {
            return;
        }
        let at = std::array::from_fn(|k| f64::from_le_bytes(body[12 + 8 * k..20 + 8 * k].try_into().expect("8 bytes")));
        if !crate::physics::placeable(at) || self.character_by_id(character).is_none() {
            return;
        }
        let lure = Lure { at, taken: false, character, float, hook, ticks: 90 };
        let Some(known) = self.fish_lures.iter().rposition(|l| l.character == character || l.float == float || l.hook == hook) else {
            return self.fish_lures.push(lure);
        };
        self.fish_lures[known] = lure;
        let mut at = 0..;
        self.fish_lures.retain(|l| at.next() == Some(known) || l.character != character);
    }

    /// Event 131 for every fish and every peer, by distance
    /// (`sub_1405C7680`): a fish `d` metres away (less its radius) is told
    /// every `trunc(10 d) + 1` ticks, never more often than every 11, and
    /// every 11 within 25 m. A peer's record of a fish starts at tick 0.
    fn tell_fish_motion(&mut self, tick: u32) {
        let fish = &self.wildlife.fish;
        if self.fish_told.len() > self.peers.len() {
            let peers = &self.peers;
            self.fish_told.retain(|id, _| peers.iter().any(|p| p.peer_id == *id));
        }
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            let Some(view) = Self::view_of(p) else { continue };
            let told = self.fish_told.entry(p.peer_id).or_default();
            // Fish came or went since.
            if told.len() != fish.len() || told.iter().zip(fish).any(|(t, f)| t.0 != f.id) {
                let known: sw_core::hash::IdMap<u32> = told.drain(..).collect();
                told.extend(fish.iter().map(|f| (f.id, known.get(&f.id).copied().unwrap_or(0))));
            }
            for (f, (_, last)) in fish.iter().zip(told) {
                let age = tick.wrapping_sub(*last);
                if age <= MOTION_MIN_AGE {
                    continue;
                }
                let (id, at, radius) = (f.id, f.position(), f.scale);
                let d = (at[0] - view[0]) * (at[0] - view[0]) + (at[1] - view[1]) * (at[1] - view[1]) + (at[2] - view[2]) * (at[2] - view[2]);
                let d = (d.sqrt() as f32).abs() - radius;
                if d < MOTION_NEAR || age > (d * 10.0) as i32 as u32 {
                    *last = tick;
                    let rotation = sw_core::tile_scene::quaternion_of(&f.transform);
                    send_event(p, &Event::SetWildlifeMotionState { fish_id: id, tick, position: at, rotation }, &mut self.log);
                }
            }
        }
    }

    /// The end of `sub_14049A740`: one fish a tick, round robin, looks 4 m
    /// ahead at +-0.2 rad (`sub_1400F4A50`); with something within 8 m in
    /// both together it turns away (`turn_factor` +-0.01) and `door_stuck`
    /// grows. Then every peer within 50 m (beyond its radius) is told how
    /// it behaves (event 106).
    fn probe_and_sync(&mut self) {
        let physics = self.physics.as_ref();
        let Some(fish) = self.wildlife.next_synced().cloned() else { return };
        let m = &fish.transform;
        let at = fish.position();
        let ahead = |angle: f64| -> [f64; 3] {
            let (c, s) = (angle.cos(), angle.sin());
            let (a, b) = (c * 0.0 - s, s * 0.0 + c);
            [a * m[0] + b * m[4] + m[8] * 0.0, a * m[1] + b * m[5] + m[9] * 0.0, a * m[2] + b * m[6] + m[10] * 0.0]
        };
        let reach = |dir: [f64; 3]| -> f32 {
            let hit = physics.and_then(|p| p.ray_distance(at, dir, PROBE));
            hit.map_or(PROBE as f32, |d| d as f32)
        };
        let (first, second) = (reach(ahead(-PROBE_TURN)), reach(ahead(PROBE_TURN)));
        let mut steer = fish.steer;
        if second + first < 8.0 {
            let (a, b) = (first * 0.25, second * 0.25);
            steer[0] = if (1.0 - a) <= (1.0 - b) { -0.01 } else { 0.01 };
            let push = ((((1.0 - b) + (1.0 - a)) - 1.5) + (((1.0 - b) + (1.0 - a)) - 1.5)).clamp(0.0, 1.0);
            steer[1] += push * 0.01;
        }
        if let Some(f) = self.wildlife.fish.iter_mut().find(|f| f.id == fish.id) {
            f.steer = steer;
        }
        let event = Self::sync_fish(&Fish { steer, ..fish.clone() });
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            let Some(view) = Self::view_of(p) else { continue };
            let d = ((at[0] - view[0]).powi(2) + (at[1] - view[1]).powi(2) + (at[2] - view[2]).powi(2)).sqrt().abs() as f32;
            if d - fish.scale < SYNC_NEAR {
                send_event(p, &event, &mut self.log);
            }
        }
    }

    /// Request 39 `spawn_fish`: passed on to everybody as event 104 (see
    /// `relay`), whose apply on the host makes the fish (`sub_1405F9370`
    /// -> `sub_140498D60`): kind, state, place, heading, scale. False when
    /// nothing can be at that place: nobody is told of it.
    pub(super) fn spawn_fish_request(&mut self, body: &[u8]) -> bool {
        let Some(Event::SpawnFish { dword_10, dword_14, position, direction, float_3c }) = Event::decode_body(104, &mut sw_proto::Reader::new(body)) else { return true };
        // Not the original's: nor one as large as a town, which touches
        // everything there is.
        if !crate::physics::placeable(position) || !direction.iter().all(|v| v.is_finite()) || !(float_3c.abs() < 100.0) {
            return false;
        }
        self.wildlife.add(dword_10, dword_14, position, direction, float_3c);
        true
    }

    /// A fish item let go into the world (`sub_140604400`): items 82 to
    /// 124 swim off in state 2 (3 when its `uses` is 0 or less), items 125
    /// to 148 in state 0 (3 likewise), headed along the transform's z
    /// axis; event 104 to everybody and the host's own fish.
    pub(super) fn fish_let_go(&mut self, item: &Item, transform: &[f64; 16]) {
        let kind = fish::kind_of_item(item.item);
        let state = match (item.item, item.uses as i32 > 0) {
            (82..=124, true) => 2,
            (82..=124, false) | (_, false) => 3,
            (_, true) => 0,
        };
        let at = [transform[12], transform[13], transform[14]];
        let direction = [
            (transform[4] * 0.0 + transform[0] * 0.0 + transform[8]) as f32,
            (transform[5] * 0.0 + transform[1] * 0.0 + transform[9]) as f32,
            (transform[6] * 0.0 + transform[2] * 0.0 + transform[10]) as f32,
        ];
        let event = Event::SpawnFish { dword_10: kind, dword_14: state, position: at, direction, float_3c: 1.0 };
        self.tell_everyone(&event);
        self.wildlife.add(kind, state, at, direction, 1.0);
    }

    /// Request 79 `collect_fish` (`sub_140604CF0`): the slot, what the
    /// slot holds, the character, the fish, then a value and an item for
    /// event 40. With the fish there and the slot empty the fish becomes
    /// its item in the slot (`uses` its `out_of_water_timer`, 0 when
    /// caught): event 105 to everybody, 38 and 39 for the slot.
    pub(super) fn collect_fish(&mut self, index: usize, body: &[u8]) {
        let (Some(slot), Some(held), Some(character), Some(fish_id), Some(value), Some(mut used)) =
            (word(body, 0), body.get(4..).and_then(ch::read_item), word(body, 26), word(body, 30), word(body, 34), body.get(38..).and_then(ch::read_item))
        else {
            return;
        };
        if self.character_by_id(character).is_none() {
            return;
        }
        let Some(fish) = self.wildlife.get(fish_id).cloned() else { return };
        let Some(kind_item) = fish::item_of_kind(fish.kind) else { return };
        let uses = if fish.state == 3 { 0 } else { fish.timers[2] as u32 };
        let caught = Item { item: kind_item, uses, ..Item::EMPTY };
        if !ch::keeps_switch(used.item) {
            used.is_active = false;
        }
        if slot != 0 {
            self.tell_everyone_item(&ch::on_use_inventory_equipment(character, value, &used));
        }
        if held.item != 0 {
            return;
        }
        // `sub_1404DBE20`: onEquipmentPickup(character_id, 0, the item).
        self.addon_event(
            "onEquipmentPickup",
            vec![sw_script::addon::Arg::Int(i64::from(character)), sw_script::addon::Arg::Int(0), sw_script::addon::Arg::Int(i64::from(kind_item))],
        );
        self.tell_everyone(&Event::DespawnFish { fish_id });
        self.wildlife.remove(fish_id);
        if let Some(c) = self.character_by_id(character) {
            ch::set_slot(c, slot, caught);
            ch::set_active(c, slot);
        }
        self.tell_everyone_item(&ch::set_inventory_item(character, slot, &caught, true));
        self.tell_everyone_item(&ch::set_active_inventory_slot(character, slot));
        let label = self.peers[index].label();
        self.info(format!("{label} caught fish {fish_id} (kind {}) into slot {slot}", fish.kind));
    }

    /// Request 112 `load_fish` (passed on as event 193): what its apply
    /// (`sub_140605680`) does to the server's copy - a crab put into, or
    /// the scarcest kind taken out of, the lobster pot in that cell - and
    /// the sender's slot set to the hand afterwards, or to the item the
    /// request names when nothing happened. The body: vehicle, body, cell,
    /// slot, the item in hand, whether it takes out.
    pub(super) fn load_fish(&mut self, index: usize, body: &[u8]) {
        let (Some(vehicle_id), Some(body_index), Some(x), Some(y), Some(z), Some(slot)) =
            (word(body, 0), word(body, 4), word(body, 8), word(body, 12), word(body, 16), word(body, 20))
        else {
            return;
        };
        let (Some(claimed), Some(&take)) = (body.get(24..).and_then(ch::read_item), body.get(46)) else { return };
        if self.peers[index].character.is_none() {
            return;
        }
        let cell = [x as i32, y as i32, z as i32];
        let logic = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)).and_then(|v| v.logic.as_mut());
        let Some(done) = logic.and_then(|l| l.load_fish(body_index, cell, claimed.item, take != 0)) else { return };
        let hand = match done {
            Some(item) => Item { item, ..Item::EMPTY },
            None => claimed,
        };
        if let Some(character) = self.peers[index].character.as_mut() {
            ch::set_slot(character, slot, hand);
        }
        let label = self.peers[index].label();
        let what = match (done, take != 0) {
            (None, _) => "could not use",
            (Some(_), true) => "took a catch out of",
            (Some(_), false) => "put a catch into",
        };
        self.info(format!("{label} {what} the lobster pot of vehicle {vehicle_id} (body {body_index}, cell {cell:?})"));
    }

    /// What the vehicles' lobster pots did this tick: event 194 to every
    /// peer but the host for a catch, and a release as the request
    /// `spawn_fish` the pot puts to the server itself (`a23+832`).
    pub(super) fn lobster_catches(&mut self, catches: Vec<(u32, sw_core::logic::misc::Catch)>) {
        use sw_core::logic::misc::Catch;
        for (vehicle_id, catch) in catches {
            match catch {
                Catch::Caught { body, voxel, kind } => {
                    for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
                        let event = Event::GenerateFish { peer_id: p.peer_id, vehicle_id, body_id: body, voxel, kind };
                        send_event(p, &event, &mut self.log);
                    }
                }
                Catch::Released { kind, at, heading } => {
                    let event = Event::SpawnFish { dword_10: kind, dword_14: 0, position: at, direction: heading, float_3c: 1.0 };
                    self.tell_everyone(&event);
                    self.wildlife.add(kind, 0, at, heading, 1.0);
                }
            }
        }
    }
}

/// The third blob of event 65 ([`Wildlife::write_blob`]): `u32 fish_uid`,
/// the fish (`u16` count, 332 bytes each; skipped: a recorded world's fish
/// are not taken over), the hotspots (`u16` count and 40 bytes each).
pub fn read_wildlife_blob(blob: &[u8]) -> Option<(u32, Vec<Hotspot>)> {
    let uid = word(blob, 0)?;
    let fish = u16::from_le_bytes(blob.get(4..6)?.try_into().ok()?) as usize;
    let at = 6 + 332 * fish;
    let count = u16::from_le_bytes(blob.get(at..at + 2)?.try_into().ok()?) as usize;
    let hotspots = (0..count).map(|i| Hotspot::read(blob.get(at + 2 + 40 * i..)?)).collect::<Option<Vec<_>>>()?;
    Some((uid, hotspots))
}

/// Event 65 as the world recorded it with its third blob made from the
/// fish there are now, for a client that joins: it numbers the fish it is
/// told of later from `fish_uid` on, as the host does.
pub(super) fn env_with_wildlife(world: &World, wildlife: &Wildlife) -> Option<PoolItem> {
    let Some(Event::LoadEnvState { mut blobs }) = world.recorded(65).and_then(|b| Event::decode_body(65, &mut sw_proto::Reader::new(b))) else {
        return None;
    };
    blobs[2] = wildlife.write_blob();
    Event::LoadEnvState { blobs }.to_item().ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::handshake::tests::{good_handshake, AnyTicket};
    use sw_proto::{ClientRequest, Requests};

    fn tick(s: &mut Sessions, cfg: &ServerConfig, msgs: &[Message]) -> Vec<Event> {
        let now = (s.network_tick() as u64 + 1) * 16;
        s.begin_tick(now, 16);
        let mut out = if msgs.is_empty() { Vec::new() } else { s.handle_packet(cfg, &AnyTicket, 1, 42, &sw_proto::encode(msgs).unwrap()) };
        out.extend(s.end_tick());
        let mut events = Vec::new();
        for o in out.iter().filter(|o| o.peer_id == 1) {
            for m in &o.messages {
                if let Message::Update(u) = m {
                    if let Pool::Items(items) = &u.events {
                        events.extend(items.iter().filter_map(|i| Event::decode_body(i.type_id, &mut sw_proto::Reader::new(&i.body))));
                    }
                }
            }
        }
        events
    }

    /// A player in the game has fish spawned around it, one a tick, up to
    /// 24, each one told by event 104 and then by 131 and 106; a fish it
    /// catches is gone for everybody (105) and in its slot.
    #[test]
    fn fish_come_one_a_tick_to_a_player_and_one_caught_is_its_item() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.wildlife.enabled = true;
        tick(&mut s, &cfg, &[Message::Handshake(good_handshake())]);
        // (The world's tick after the request already spawns the first fish.)
        let mut spawned = 0;
        let mut motion = 0;
        for k in 0..41 {
            let msgs = if k == 0 { vec![Message::SetLoaded] } else { Vec::new() };
            for e in tick(&mut s, &cfg, &msgs) {
                match e {
                    Event::SpawnFish { dword_10, float_3c, .. } => {
                        assert!(dword_10 < 43);
                        assert_eq!(float_3c, 1.0);
                        spawned += 1;
                    }
                    Event::SetWildlifeMotionState { .. } => motion += 1,
                    _ => {}
                }
            }
        }
        assert!(s.peers[0].character.is_some());
        assert_eq!(spawned, 24);
        assert_eq!(s.wildlife.fish.len(), 24);
        // A fish 50..140 m away is told every 10 d ticks, the first time
        // once the tick passes 10 d.
        for _ in 0..1500 {
            motion += tick(&mut s, &cfg, &[]).iter().filter(|e| matches!(e, Event::SetWildlifeMotionState { .. })).count();
        }
        assert!(motion >= 24, "{motion}");
        // Catch fish 3 into slot 2 of the player's character.
        let character = s.peers[0].character.as_ref().unwrap().id as u32;
        let kind = s.wildlife.get(3).unwrap().kind;
        let mut body = Vec::new();
        body.extend(2u32.to_le_bytes());
        body.extend([0u8; 22]);
        body.extend(character.to_le_bytes());
        body.extend(3u32.to_le_bytes());
        body.extend(0u32.to_le_bytes());
        body.extend([0u8; 22]);
        let ask = Message::Request(ClientRequest { peer_id: 1, requests: Requests { items: vec![Request::Other { type_id: 79, body }], rest: None } });
        let events = tick(&mut s, &cfg, &[ask]);
        assert!(events.contains(&Event::DespawnFish { fish_id: 3 }));
        assert!(s.wildlife.get(3).is_none());
        let held = ch::slot(s.peers[0].character.as_ref().unwrap(), 2).unwrap();
        assert_eq!(held.item, kind + 82);
    }

    /// When each fish was last told of stays with it as others come and go:
    /// near a player it is every 11 ticks, whichever goes in between.
    #[test]
    fn a_fish_that_goes_takes_nobodys_turn() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.set_physics(None);
        s.wildlife.enabled = true;
        tick(&mut s, &cfg, &[Message::Handshake(good_handshake())]);
        tick(&mut s, &cfg, &[Message::SetLoaded]);
        let at = s.peers[0].character.as_ref().unwrap().position();
        s.wildlife.fish.clear();
        let ids: Vec<u32> = (0..12).map(|k| s.wildlife.add(3, 0, [at[0] + f64::from(k) * 0.5, at[1], at[2]], [0.0, 0.0, 1.0], 1.0)).collect();
        let mut told: HashMap<u32, Vec<u32>> = HashMap::default();
        for t in 0..60u32 {
            // The odd ones go one after the other.
            if t % 5 == 4 {
                let gone = ids.get(t as usize / 5 * 2 + 1).copied();
                s.wildlife.fish.retain(|f| Some(f.id) != gone);
            }
            for e in tick(&mut s, &cfg, &[]) {
                if let Event::SetWildlifeMotionState { fish_id, .. } = e {
                    told.entry(fish_id).or_default().push(t);
                }
            }
        }
        for id in ids.iter().step_by(2) {
            let when = &told[id];
            assert!(when.len() >= 4 && when.windows(2).all(|w| w[1] - w[0] == 11), "{id}: {when:?}");
        }
    }

    /// `wildlife_enabled = false` in the configuration (event 164 put off
    /// in the world, `World::set_wildlife_enabled`) leaves the server
    /// without fish: none spawn around a player. On, they do.
    #[test]
    fn the_configuration_turns_the_worlds_fish_off() {
        let cfg = ServerConfig::default();
        for on in [true, false] {
            let mut world = crate::world::tests::sample();
            world.replace_or_add_recorded(Event::SetWildlifeEnabled { on: true }.to_item().unwrap());
            world.set_wildlife_enabled(on).unwrap();
            let mut s = Sessions::new();
            s.set_world(world);
            assert_eq!(s.wildlife.enabled, on);
            tick(&mut s, &cfg, &[Message::Handshake(good_handshake())]);
            let mut spawned = 0;
            for k in 0..30 {
                let msgs = if k == 0 { vec![Message::SetLoaded] } else { Vec::new() };
                spawned += tick(&mut s, &cfg, &msgs).iter().filter(|e| matches!(e, Event::SpawnFish { .. })).count();
            }
            assert_eq!(spawned > 0, on, "{spawned} fish spawned with wildlife {on}");
        }
    }

    /// A halibut put where one was on the original server v1.15.33 swims
    /// off as that one did (1.3 m/s, at its depth), and the player, 60 m
    /// away, is told where it went with event 131.
    #[test]
    fn a_fish_swims_and_the_player_hears_where() {
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            let Some(mut lab) = lab::Lab::new("function act(t) end", &[]) else { return };
            lab.s.wildlife.enabled = true;
            lab.s.wildlife.add(31, 0, [-113.034, -8.199, -5.831], [0.9981, 0.0, 0.0618], 1.0);
            let id = lab.s.wildlife.fish.last().unwrap().id;
            let mut told = Vec::new();
            for (t, item) in lab.hear(1500, &[131]) {
                if let Some(Event::SetWildlifeMotionState { fish_id, position, .. }) = Event::decode_body(131, &mut sw_proto::Reader::new(&item.body)) {
                    if fish_id == id {
                        told.push((t, position));
                    }
                }
            }
            println!("{told:.3?}");
            let (first, last) = (told[0], told[told.len() - 1]);
            let ticks = f64::from(last.0 - first.0);
            let far = (last.1[0] - first.1[0]).hypot(last.1[2] - first.1[2]);
            assert!(told.len() >= 2 && (0.8..1.6).contains(&(far / ticks * 60.0)), "{told:?}");
            assert!((-12.0..-2.0).contains(&last.1[1]), "{told:?}");
            assert_eq!(lab.s.physics.as_ref().unwrap().fishes.len(), lab.s.wildlife.fish.len());
        });
    }

    #[test]
    fn the_recorded_wildlife_blob_gives_the_uid_and_65_hotspots() {
        let mut blob = vec![0u8; 8];
        blob[6] = 2;
        for kind in [1u32, 7] {
            Hotspot { at: [23141.4, -245.7, 1759.8], weight: 4.0, radius: 2000.0, depth: 60.0, kind }.write(&mut blob);
        }
        let (uid, hotspots) = read_wildlife_blob(&blob).unwrap();
        assert_eq!((uid, hotspots.len(), hotspots[1].kind, hotspots[0].radius), (0, 2, 7, 2000.0));
    }
}
