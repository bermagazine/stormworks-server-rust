//! The characters that are no player's, on the host: how they fare, die,
//! come back and what the players are told of it. Their bodies are
//! `physics::characters::npc`'s; the arithmetic of their health is
//! `sw_core::vitals`. Addresses are those of v1.15.33.
//!
//! The pass over the characters (`sub_140630780`) comes after their
//! entities' ticks: what an object says it holds on to and its entity
//! does not is set right (`sub_1406363A0`), then with the setting
//! `npc_damage` the vitals of each (`sub_140634760`): event 103
//! `sync_character_health` to every peer when they change, event 100
//! `kill_character` when the health is gone. Whoever lies down has ten
//! minutes, counted here for all.

use super::*;
use crate::character as ch;
use sw_core::vitals::{self, Blow};
use sw_proto::object::{Item, SceneAttachment, VehicleAttachment, Vitals};

/// The ticks an object must have been there for its vitals to be worked
/// out (`object+1060`, 0x140634760's start).
const SETTLING: i32 = 60;

/// An object's vitals as `sw_core::vitals` takes them, with the two
/// numbers of it that are not in the object's record.
pub(super) fn body_of(v: &Vitals, (last_health, air_temperature): (f32, f32)) -> vitals::Body {
    vitals::Body {
        health: v.health,
        max_health: v.max_health,
        last_health,
        healing: v.health_factor,
        oxygen: v.oxygen,
        temperature: v.temperature,
        air_temperature,
        dryness: v.dryness,
        radiation: v.radiation,
        incapacitated: v.incapacitated_ticks as i32,
        damaged: v.damaged,
        debuffs: v.debuffs as u32,
    }
}

pub(super) fn put_back(v: &mut Vitals, b: &vitals::Body) {
    v.health = b.health;
    v.health_factor = b.healing;
    v.oxygen = b.oxygen;
    v.temperature = b.temperature;
    v.dryness = b.dryness;
    v.radiation = b.radiation;
    v.incapacitated_ticks = b.incapacitated as u32;
    v.damaged = b.damaged;
    v.debuffs = b.debuffs as i32;
}

/// Event 103 `sync_character_health`.
pub(super) fn sync_character_health(id: u32, v: &Vitals) -> PoolItem {
    let mut body = Vec::with_capacity(21);
    body.extend(id.to_le_bytes());
    body.push(u8::from(v.damaged));
    body.extend(v.health.to_le_bytes());
    body.extend(v.incapacitated_ticks.to_le_bytes());
    body.extend(v.oxygen.to_le_bytes());
    body.extend(v.temperature.to_le_bytes());
    PoolItem { type_id: 103, body }
}

impl Sessions {
    /// A loaded character that is no player's.
    pub(super) fn npc_object(&mut self, id: u32) -> Option<&mut Object> {
        self.loose_mut(id).filter(|o| matches!(o.body, Body::Character { .. }))
    }

    /// The pass over the characters that are no player's, after their
    /// entities' ticks (`sub_140630780`).
    pub(super) fn npc_pass(&mut self, tick: u32) {
        let ids: Vec<u32> = self.loose.iter().filter(|o| matches!(o.body, Body::Character { .. })).map(|o| o.id as u32).collect();
        let tied = self.physics.as_ref().map(|p| p.tied()).unwrap_or_default();
        let players: Vec<u32> = self.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| p.character.as_ref()).map(|c| c.id as u32).collect();
        for id in players {
            self.holds_again(id, tied.contains(&id));
        }
        if ids.is_empty() {
            return;
        }
        self.keep_below(&ids);
        if let (Some(physics), Some(world)) = (self.physics.as_mut(), self.world.as_ref()) {
            let (loose, at) = (&self.loose, &self.loose_at);
            let walks = |id: u32| at.find(loose, id).is_some_and(|i| matches!(&loose[i].body, Body::Character { character, .. } if character.char_type == 1));
            physics.company(world.spawned(), walks);
        }
        let hurts = self.world.as_ref().and_then(World::settings).is_some_and(|s| s.npc_damage);
        // `logic+1164`: every 301 ticks all who are in a compartment breathe.
        let breathes = tick % 301 == 0;
        for id in ids {
            self.holds_again(id, tied.contains(&id));
            self.npc_attachments(id);
            // Event 103 comes back to the host as to every peer and sets
            // the object's time to what the vitals made of it
            // (`sub_14064E080`), so the tick counted after them is undone:
            // the original server v1.15.33 told -2 a tick of one lying in
            // a fire of 10 a second and -1 of one at 4.15, not -3 and -2.
            let told = hurts && self.npc_vitals(id, breathes);
            // `logic+3192`, 60 down to 0: one count for them all, by each
            // (0x140630780, past the vitals).
            self.npc_due = self.npc_due.checked_sub(1).unwrap_or(60);
            if !told {
                self.npc_lies_down(id);
            }
        }
    }

    /// Without the space DLC nobody stays over 20 km: he goes down by 500 m
    /// at a time until he is not (0x140613750, `sub_1401E3E10`). A player's
    /// own client does it to him.
    fn keep_below(&mut self, ids: &[u32]) {
        const MOST: f64 = 20_000.0;
        const STEP: f64 = 500.0;
        if self.space_dlc {
            return;
        }
        for &id in ids {
            let Some(at) = self.physics.as_ref().and_then(|p| p.character_position(id)).filter(|at| at[1] > MOST) else { continue };
            let at = [at[0], at[1] - ((at[1] - MOST) / STEP).ceil() * STEP, at[2]];
            if let Some(physics) = self.physics.as_mut() {
                physics.teleport_npc(id, at);
            }
            if let Some(object) = self.npc_object(id) {
                object.transform[12..15].copy_from_slice(&at);
            }
        }
    }

    /// `sub_1406363A0` for the seat, and `sub_140638130` for a creature's: an object that says it sits and does
    /// not sits down once the vehicle is there, asked for every tick and
    /// without a word when there is no such seat; one that sits and says it
    /// does not gets up.
    pub(super) fn npc_attachments(&mut self, id: u32) {
        let Some(Body::Character { vitals, .. } | Body::Creature { vitals, .. }) = self.loose_ref(id).map(|o| &o.body) else { return };
        let seat = vitals.attach.vehicle_seat;
        match (seat.is_attached, self.seats.seat_of(id).is_some()) {
            (true, false) => {
                let place = crate::seat::SeatPlace { vehicle: seat.vehicle_id as u32, body: seat.body_index as u32, voxel: seat.voxel_position };
                let vehicle = self.world.as_ref().and_then(|w| w.spawned().iter().find(|v| v.id == place.vehicle));
                if vehicle.and_then(|v| v.logic.as_ref()).and_then(|l| l.seat_at(place.body, place.voxel)).is_none() {
                    return;
                }
                if self.seats.occupant(place).is_some() {
                    // Somebody else has it: it says so no more
                    // (`sub_14049D350`).
                    self.npc_sits(id, None);
                } else {
                    let words = [id, place.vehicle, place.body, place.voxel[0] as u32, place.voxel[1] as u32, place.voxel[2] as u32];
                    let request: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
                    self.seat_request(crate::seat::ATTACH_TO_SEAT, None, &request);
                }
            }
            (false, true) => self.gets_up(id),
            _ => {}
        }
    }

    /// The same for what a character, a player's too, says it carries and is
    /// held by; `tied`: it carries somebody or is held now.
    fn holds_again(&mut self, id: u32, tied: bool) {
        let Some(Body::Character { vitals, .. }) = self.any_character(id).map(|o| &o.body) else { return };
        let (carries, holder) = (vitals.attach.carrying_object, vitals.attach.animal);
        if tied || carries.is_attached || holder.is_attached {
            self.carries_again(id, carries);
            self.held_again(id, holder);
        }
    }

    /// Whom or what a character's object says it carries, it does: one of
    /// the two was away.
    fn carries_again(&mut self, id: u32, carries: SceneAttachment) {
        let Some(physics) = self.physics.as_ref() else { return };
        let does = physics.carrying(id).or_else(|| physics.creature_on(id));
        let other = carries.scene_object_id as u32;
        if !carries.is_attached {
            if does.is_some() && !physics.throwing(id) {
                self.creature_dropped_by(id);
                self.npc_put_down(id, false);
            }
            self.put_down(id);
        } else if does.or_else(|| physics.carried_by(id)).is_none() {
            let Some(i) = self.loose_at.find(&self.loose, other) else { return };
            let object = &self.loose[i];
            let Some(physics) = self.physics.as_mut() else { return };
            match object.body {
                Body::Character { .. } => _ = physics.carry(id, other),
                Body::Creature { .. } => _ = physics.carry_creature(id, other),
                // By its middle: the record keeps no point (`sub_1404A0FB0`).
                Body::Drill { segments } => _ = physics.take_object(id, other, &object.transform, Some(segments), [0.0; 3]),
                _ if crate::physics::has_movable(object) => _ = physics.take_object(id, other, &object.transform, None, [0.0; 3]),
                _ => {}
            }
        }
    }

    /// The animal or the creature a character's object says has it.
    fn held_again(&mut self, id: u32, holder: SceneAttachment) {
        if !holder.is_attached {
            self.freed_by_holder(id);
        } else if self.holder_of(id).is_none() {
            let by = holder.scene_object_id as u32;
            match self.loose_ref(by).map(|o| &o.body) {
                Some(Body::Animal { .. }) => self.animal_ties(by, id),
                Some(Body::Creature { .. }) => self.creature_seizes(by, id),
                _ => {}
            }
        }
    }

    /// The animal of the sea (`+8528`) or the creature (`+8536`) that has a
    /// character.
    fn holder_of(&self, id: u32) -> Option<u32> {
        let physics = self.physics.as_ref()?;
        let animal = physics.animals.iter().find(|a| a.animal.holds == Some(id)).map(|a| a.id);
        animal.or_else(|| physics.creatures.iter().find(|c| c.creature.holds == Some(id)).map(|c| c.id))
    }

    /// Whichever has the character lets go of it (`sub_1404A4860`,
    /// `sub_1404A36B0`).
    pub(super) fn freed_by_holder(&mut self, id: u32) {
        while let Some(by) = self.holder_of(id) {
            self.animal_lets_go(by);
            self.creature_lets_go(by);
        }
    }

    /// An object that goes, for good or only unloaded, lets go of whom it
    /// has in its jaws (`sub_1404A5D80`; of a creature that unloads the
    /// original leaves its victim tied to nothing) or on its hook
    /// (`sub_1404A45C0`).
    pub(super) fn frees_its_prey(&mut self, id: u32) {
        self.animal_lets_go(id);
        self.creature_lets_go(id);
        self.fish_off(id);
    }

    /// A character that unloads is out of the jaws it was in; its object
    /// goes on saying whose.
    pub(super) fn unheld(&mut self, id: u32) {
        if let (Some(by), Some(physics)) = (self.holder_of(id), self.physics.as_mut()) {
            physics.untie_animal(by);
            physics.untie_creature(by);
        }
    }

    /// What the object of an NPC or a creature says of its seat
    /// (`object+1104..+1124`).
    pub(super) fn npc_sits(&mut self, id: u32, place: Option<crate::seat::SeatPlace>) {
        if let Some(Body::Character { vitals, .. } | Body::Creature { vitals, .. }) = self.loose_mut(id).map(|o| &mut o.body) {
            vitals.attach.vehicle_seat = place.map_or_else(VehicleAttachment::default, |p| VehicleAttachment {
                vehicle_id: p.vehicle as i32,
                body_index: p.body as i32,
                voxel_position: p.voxel,
                is_attached: true,
            });
        }
    }

    /// The object of a character, a player's (the ghost's too) or not.
    pub(super) fn any_character(&mut self, id: u32) -> Option<&mut Object> {
        let ghost = self.ghost.iter_mut().filter(|g| g.present).map(|g| &mut g.character);
        let player = self.peers.iter_mut().filter_map(|p| p.character.as_mut()).chain(ghost).find(|o| o.id as u32 == id);
        let object = match player {
            Some(player) => player,
            None => {
                let at = self.loose_at.find(&self.loose, id)?;
                &mut self.loose[at]
            }
        };
        matches!(object.body, Body::Character { .. }).then_some(object)
    }

    /// What a character's object says it carries (`object+1080`, `+1084`).
    pub(super) fn says_it_carries(&mut self, id: u32, carried: Option<u32>) {
        if let Some(Body::Character { vitals, .. }) = self.any_character(id).map(|o| &mut o.body) {
            vitals.attach.carrying_object = SceneAttachment { scene_object_id: carried.unwrap_or(0) as i32, is_attached: carried.is_some() };
        }
    }

    /// The requests of characters about one another: 19
    /// `attach_character_to_character`, 20 `character_follow_character`,
    /// and 6 `pickup_movable_object` with its flag off, which lets go of
    /// what is held. Whether the request is passed on.
    pub(super) fn company_request(&mut self, type_id: u32, body: &[u8]) -> bool {
        let word = |at: usize| body.get(at..at + 4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
        let (Some(one), Some(other)) = (word(0), word(4)) else { return true };
        match type_id {
            19 => {
                // The addons have heard of it (`Sessions::picks_up`).
                if !self.creature_picked_up(one, other) {
                    self.npc_picked_up(one, other);
                }
            }
            20 => {
                if let Some(physics) = self.physics.as_mut() {
                    physics.follow(one, other);
                }
            }
            // `sub_14064BA50`.
            6 if body.get(8) == Some(&0) => {
                self.creature_dropped_by(one);
                self.npc_put_down(one, true);
            }
            _ => {}
        }
        true
    }

    /// Event 14 on the host's own copies (`sub_14064BE90`): the carried
    /// one gets up from its seat first, the addons told.
    fn npc_picked_up(&mut self, carrier: u32, carried: u32) {
        if self.npc_object(carried).is_none() || self.any_character(carrier).is_none() || carrier == carried {
            return;
        }
        if self.physics.as_ref().is_none_or(|p| p.carrier_of(carried).is_some()) {
            return;
        }
        if let Some(place) = self.seats.seat_of(carried).map(|s| s.place) {
            self.addon_seat(carried, &place, false);
            self.let_go_of_all(carried);
        }
        if self.physics.as_mut().is_some_and(|p| p.carry(carrier, carried)) {
            self.says_it_carries(carrier, Some(carried));
        }
    }

    /// Whom `carrier` carries is put down before it, or thrown.
    pub(super) fn npc_put_down(&mut self, carrier: u32, throw: bool) {
        if self.physics.as_mut().is_some_and(|p| p.put_down(carrier, throw)) {
            self.says_it_carries(carrier, None);
        }
    }

    /// The heat at a place (`sub_140278100`): the weather's or that of the
    /// compartment it is in, with what the rooms, the stoves, the fuel rods
    /// and the flares there add to it, and then toward 400 degrees by the
    /// nearest fire ([`sw_core::hazards::Hazards::heat`]). The board has the
    /// burning trees only now and then; here they are the forest's own.
    pub(super) fn heat_at(&self, at: [f64; 3], compartment: Option<(sw_core::hazards::Room, f32)>) -> f32 {
        let Some(physics) = &self.physics else { return 20.0 };
        let base = compartment.map_or_else(|| sw_core::logic::sensor::temperature(self.sky.weather.field(at[0], at[2]), physics.water_height(at[0], at[2]), at), |(_, temperature)| temperature);
        let (add, fire) = physics.board().hazards.heat(at, compartment.map(|(room, _)| room));
        sw_core::hazards::heated(base, (add, fire.max(self.trees_heat(at, sw_core::hazards::TREE_REACH))))
    }

    /// How near a burning tree is ([`sw_core::forest::Forest::heat`]).
    pub(super) fn trees_heat(&self, at: [f64; 3], reach: f32) -> f32 {
        self.woods.forest.heat(at, reach)
    }

    /// The radiation at a place (`sub_140277D50`), in a compartment with its
    /// air's or in none: the desert's of the arid DLC, the fuel rods' and,
    /// in no compartment, that of the contaminated places
    /// ([`sw_core::hazards`]).
    pub(super) fn radiation_at(&self, at: [f64; 3], room: Option<(sw_core::hazards::Room, f32)>) -> f32 {
        let Some(physics) = &self.physics else { return 0.0 };
        // The contaminated places are lent to the physics for its tick alone.
        let rods = physics.board().hazards.radiation(at, room);
        if room.is_some() {
            return rods;
        }
        sw_core::hazards::contaminated(rods, &self.contamination, at)
    }

    /// `sub_140634760` for an NPC; whether the peers were told of it.
    fn npc_vitals(&mut self, id: u32, breathes: bool) -> bool {
        let Some(object) = self.loose_ref(id) else { return false };
        let Body::Character { vitals, .. } = &object.body else { return false };
        if object.time_alive <= SETTLING {
            // LABEL_274: what it takes then does not count later.
            let health = vitals.health;
            if let Some(harm) = self.physics.as_mut().and_then(|p| p.npc_harm(id)) {
                (harm.cut, harm.burn, harm.other, harm.blow) = (0.0, 0.0, 0.0, 0.0);
            }
            self.npc_kept.entry(id).or_insert((health, 0.0)).0 = health;
            return false;
        }
        if breathes && vitals.incapacitated_ticks as i32 > 0 {
            if let (Some(physics), Some(world)) = (&self.physics, self.world.as_mut()) {
                physics.npc_breathes(world.spawned_mut(), id);
            }
        }
        self.seat_airs(id);
        let (Some(physics), Some(world)) = (&self.physics, &self.world) else { return false };
        let Some(mut around) = physics.npc_around(world.spawned(), id) else { return false };
        let Some(at) = physics.character_position(id) else { return false };
        let air = physics.npc_compartment_air(world.spawned(), id);
        around.heat = self.heat_at(at, air.map(|(room, temperature, _)| (room, temperature)));
        around.radiation = self.radiation_at(at, air.map(|(room, _, radiation)| (room, radiation)));
        let sample = self.sky.weather.sample(at);
        let depth = (-(at[1] - physics.water_height(at[0], at[2])) as f32).clamp(0.0, 5.0);
        let rain = (1.0 - depth / 5.0) * sample.field[1];
        if rain > 0.1 && !physics.sheltered(id, sample.wind) {
            around.rain = rain;
        }
        let kept = self.npc_kept.get(&id).copied();
        let due = self.npc_due == 0;
        let Some(harm) = self.physics.as_mut().and_then(|p| p.npc_harm(id)) else { return false };
        let Some(at) = self.loose_at.find(&self.loose, id) else { return false };
        let Body::Character { vitals, character } = &mut self.loose[at].body else { return false };
        let outfit = &mut character.inventory.items[ch::OUTFIT_SLOT as usize - 1];
        let mut body = body_of(vitals, kept.unwrap_or((vitals.health, 0.0)));
        let tell = vitals::tick(&mut body, harm, outfit.item, &mut outfit.oxygen, &around, due);
        let (dying, was) = (body.health <= 0.0, body.last_health);
        vitals::close(&mut body, harm);
        put_back(vitals, &body);
        self.npc_kept.insert(id, (body.last_health, body.air_temperature));
        if tell {
            let event = sync_character_health(id, vitals);
            self.tell_everyone_item(&event);
        }
        // Whoever lies in a bed (`seat_pose` 3) or is carried dies there,
        // no ragdoll.
        if dying && self.physics.as_ref().is_some_and(|p| p.seat_pose_of(id) != Some(3) && p.carrier_of(id).is_none()) {
            self.npc_falls(id);
            if was > 0.0 {
                if let Some(place) = self.seats.seat_of(id).map(|s| s.place) {
                    self.addon_seat(id, &place, false);
                }
                self.let_go_of_all(id);
                self.tell_everyone(&Event::KillCharacter { object_id: id });
            }
        }
        tell
    }

    /// A space seat (`seat_pose` 7) fills the outfit of who sits in it with
    /// the oxygen it is piped to (0x140634760).
    fn seat_airs(&mut self, id: u32) {
        const SPACE_SEAT: u32 = 7;
        if self.physics.as_ref().and_then(|p| p.seat_pose_of(id)) != Some(SPACE_SEAT) {
            return;
        }
        let Some(place) = self.seats.seat_of(id).map(|s| s.place) else { return };
        let Some(at) = self.loose_at.find(&self.loose, id) else { return };
        let Body::Character { character, .. } = &mut self.loose[at].body else { return };
        let vehicle = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == place.vehicle));
        let Some(logic) = vehicle.and_then(|v| v.logic.as_mut()) else { return };
        let Some(seat) = logic.seat_at(place.body, place.voxel) else { return };
        let outfit = &mut character.inventory.items[ch::OUTFIT_SLOT as usize - 1];
        let mut filled = ch::to_core(*outfit);
        logic.seat_fills(seat, &mut filled);
        outfit.oxygen = filled.oxygen;
    }

    pub(super) fn npc_falls(&mut self, id: u32) {
        if let Some(physics) = self.physics.as_mut() {
            let vehicles = self.world.as_ref().map_or(&[][..], |w| w.spawned());
            physics.kill_character(vehicles, id);
        }
    }

    /// `object+1048`: it gains back a tick of its ten minutes for each it
    /// lives and loses one for each it lies down; when none is left what it
    /// carries in slots 0 to 9 falls, as fast as it moves, what it has in
    /// its hand from there (`sub_1406393D0`).
    fn npc_lies_down(&mut self, id: u32) {
        let Some(object) = self.npc_object(id) else { return };
        let transform = object.transform;
        let Body::Character { vitals, character } = &mut object.body else { return };
        let left = vitals.incapacitated_ticks as i32;
        let mut lost = false;
        let now = if vitals.health > 0.0 {
            left + 1
        } else if left > 0 {
            lost = left == 1;
            left - 1
        } else {
            left
        };
        vitals.incapacitated_ticks = now.clamp(0, ch::FULL_TICKS as i32) as u32;
        if !lost {
            return;
        }
        let in_hand = character.inventory.active_item_index as u32;
        let mut carried: Vec<(u32, Item)> = (1..ch::OUTFIT_SLOT).map(|s| (s, character.inventory.items[s as usize - 1])).collect();
        carried.extend(self.npc_guns.get_mut(&id).map(|f| (0, f.empties_hand())));
        carried.sort_by_key(|(slot, _)| *slot);
        let (velocity, hand) = self.physics.as_ref().map_or(([0.0; 3], None), |p| (p.character_goes(id), p.hand_ahead(id)));
        for (slot, item) in carried.into_iter().filter(|(_, i)| i.item != 0) {
            let from = hand.filter(|_| slot == in_hand).unwrap_or(transform);
            self.drop_item(id, slot, item, from, velocity);
        }
    }

    /// Event 100 on the host's own copy (`sub_14064D070`): the health gone,
    /// a ragdoll, everything let go. Whether it was an NPC with its entity.
    pub(super) fn npc_killed(&mut self, id: u32) -> bool {
        let Some(object) = self.npc_object(id) else { return false };
        ch::kill(object);
        self.npc_falls(id);
        self.let_go_of_all(id);
        true
    }

    /// Event 101 on the host's own copy (`sub_14064D1C0`): with the flag one
    /// that lies down and has time left stands again, in the seat it had or
    /// 0.8 m over where it lay, with 10 health; one that lives is healed by
    /// `amount`, a twentieth of what is left of it a tick.
    pub(super) fn npc_recovered(&mut self, id: u32, amount: f32, revive: bool) -> bool {
        self.creature_recovered(id, amount, revive);
        let Some(object) = self.npc_object(id) else { return false };
        let at = object.position();
        let Body::Character { vitals, .. } = &mut object.body else { return false };
        if revive && vitals.health <= 0.0 && vitals.incapacitated_ticks as i32 > 0 {
            vitals.health = ch::REVIVED_HEALTH;
            vitals.incapacitated_ticks = ch::FULL_TICKS;
            object.time_alive = 0;
            if let Some(physics) = self.physics.as_mut() {
                physics.npc_revived(id);
            }
            let sat = self.seats.seat_of(id).copied();
            self.let_go_of_all(id);
            if let Some(sat) = sat {
                let words = [id, sat.place.vehicle, sat.place.body, sat.place.voxel[0] as u32, sat.place.voxel[1] as u32, sat.place.voxel[2] as u32];
                let request: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
                self.seat_request(crate::seat::ATTACH_TO_SEAT, None, &request);
            } else {
                let at = [at[0] + 0.0, at[1] + 0.800_000_011_920_929, at[2] + 0.0];
                if let Some(physics) = self.physics.as_mut() {
                    physics.teleport_npc(id, at);
                }
                if let Some(object) = self.npc_object(id) {
                    object.transform[12..15].copy_from_slice(&at);
                }
            }
        } else if vitals.health > 0.0 {
            vitals.health_factor += amount;
        }
        true
    }

    /// Event 102 on the host's own copy (`sub_14064D5A0`).
    pub(super) fn npc_struck(&mut self, id: u32, blow: Blow) {
        if !self.world.as_ref().and_then(World::settings).is_some_and(|s| s.npc_damage) {
            return;
        }
        let Some(outfit) = self.npc_object(id).and_then(|o| ch::slot(o, ch::OUTFIT_SLOT)) else { return };
        if let Some(harm) = self.physics.as_mut().and_then(|p| p.npc_harm(id)) {
            vitals::strike(harm, outfit.item, blow);
        }
    }

    /// Event 86 on the host's own copy (`sub_140606F50`): an NPC lets go of
    /// everything and is there at once, with its settling time again.
    pub(super) fn npc_put(&mut self, id: u32, at: [f64; 3]) {
        if self.npc_object(id).is_none() {
            return;
        }
        self.let_go_of_all(id);
        if let Some(object) = self.npc_object(id) {
            object.time_alive = 0;
        }
        if let Some(physics) = self.physics.as_mut() {
            physics.teleport_npc(id, at);
        }
    }

    /// The objects of the NPCs are where their entities went, and look
    /// where they look (`sub_14049BFF0`).
    pub(super) fn npcs_moved(&mut self) {
        let Some(physics) = &self.physics else { return };
        for object in &mut self.loose {
            let id = object.id as u32;
            let Body::Character { character, .. } = &mut object.body else { continue };
            let (Some(transform), Some(look), Some(facing)) = (physics.npc_transform(id), physics.npc_look(id), physics.npc_facing(id)) else { continue };
            object.transform = transform;
            character.orientation = look;
            character.tail_offset = facing;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::lab::Lab;
    use super::*;
    use sw_core::space::{with_backend, Backend};

    /// Prints what an addon says on this server, to be held against what it
    /// said on the original: `SW_LAB_ADDON` its folder, `SW_LAB_TICKS`,
    /// `SW_LAB_ALSO` folders of the game's data, by commas.
    #[test]
    fn an_addon_says() {
        let Some(folder) = std::env::var_os("SW_LAB_ADDON") else { return };
        let ticks = std::env::var("SW_LAB_TICKS").ok().and_then(|t| t.parse().ok()).unwrap_or(1200);
        let also = std::env::var("SW_LAB_ALSO").unwrap_or_default();
        with_backend(Backend::Bullet, || {
            let also: Vec<&str> = also.split(',').filter(|p| !p.is_empty()).collect();
            let Some(mut lab) = Lab::of_folder(std::path::Path::new(&folder), &also) else { return };
            for _ in 0..ticks {
                lab.step();
                for line in lab.said() {
                    println!("{line}");
                }
            }
        });
    }

    /// Characters an addon put on the island and into the sea of the
    /// original server v1.15.33, damage on: where its script saw them and
    /// with what health. They fall and are hurt by it, burn beside a fire,
    /// float, are killed, revived and moved. This server's come two ticks
    /// later.
    #[test]
    fn characters_fall_burn_float_die_and_rise_as_on_the_original() {
        const SEEN: [(i32, &str, [f64; 3], f32); 33] = [
            (40, "d30", [-58.5700, 55.0294, -0.5200], 100.0),
            (60, "d30", [-58.5700, 53.7436, -0.5200], 100.0),
            (70, "stand", [-55.4401, 25.0070, -0.1487], 100.0),
            (80, "d30", [-58.5700, 51.3477, -0.5200], 100.0),
            (80, "burn", [-50.5704, 24.6924, 2.4805], 100.0),
            (80, "d5", [-53.5806, 27.6805, -0.5094], 100.0),
            (80, "sea", [0.0000, -0.5901, 1000.0000], 100.0),
            (100, "d9", [-56.5573, 28.3683, 1.4673], 100.0),
            (100, "d30", [-58.5700, 47.8416, -0.5200], 100.0),
            (100, "burn", [-50.5704, 24.6924, 2.4805], 97.833),
            (100, "sea", [-0.0141, -1.7339, 999.9711], 100.0),
            (100, "deep", [10.0000, -29.8367, 1000.0000], 100.0),
            (150, "d14", [-56.5903, 28.3743, -2.4970], 81.0),
            (150, "sea", [-0.0663, -1.2028, 999.8645], 100.0),
            (200, "d30", [-58.5549, 28.3716, -0.5351], 36.0),
            (200, "sea", [0.0205, -0.2578, 1000.0199], 100.0),
            (200, "deep", [10.0000, -29.4712, 1000.0000], 100.0),
            (240, "burn", [-50.5704, 24.6924, 2.4805], 74.500),
            (240, "d5", [-53.5806, 27.6805, -0.5094], 89.411),
            (299, "stand", [-55.4401, 25.0070, -0.1487], 100.0),
            (302, "stand", [-55.4362, 25.0070, -0.0894], 0.0),
            (300, "deep", [10.0000, -29.1118, 1000.0000], 100.0),
            (300, "sea", [0.0362, -0.1690, 1000.0426], 100.0),
            (480, "stand", [-55.7836, 24.8136, 0.2410], 0.0),
            (480, "burn", [-50.5704, 24.6924, 2.4805], 34.500),
            (480, "d5", [-53.5806, 27.6805, -0.5094], 72.803),
            (484, "stand", [-55.7835, 25.6071, 0.2409], 10.0),
            (504, "stand", [-55.7835, 24.9315, 0.2409], 10.0),
            (560, "stand", [-55.7835, 24.7050, 0.2409], 10.0),
            (600, "stand", [-55.0700, 27.9500, -0.5200], 10.0),
            (640, "stand", [-54.8038, 27.9577, -0.7865], 10.0),
            (640, "burn", [-50.5704, 24.6924, 2.4805], 7.834),
            (640, "d5", [-53.5806, 27.6805, -0.5094], 61.733),
        ];
        with_backend(Backend::Bullet, || {
            let script = "function act(t) if t == 0 then\n\
                man('stand', at(1.5, 0.5, 0)) man('d5', at(3, 5, 0)) man('d9', at(0, 9, 2)) man('d14', at(0, 14, -2), 2)\n\
                man('d30', at(-2, 30, 0), 2) man('burn', at(6, 0.5, 3)) man('sea', matrix.translation(0, 3, 1000)) man('deep', matrix.translation(10, -30, 1000)) end\n\
                if t == 60 then server.spawnFire(at(6, 0, 5), 3, 2, true, false, 0, 0) end\n\
                if t == 300 then server.killCharacter(who.stand) end\n\
                if t == 480 then server.reviveCharacter(who.stand) end\n\
                if t == 600 then server.setObjectPos(who.stand, at(1.5, 3, 0)) end end";
            let Some(mut lab) = Lab::new(script, &[]) else { return };
            let mut wrong = Vec::new();
            let mut told: HashMap<u32, usize> = HashMap::default();
            for _ in 0..=644 {
                lab.step();
                if lab.t == 30 {
                    for name in ["d30", "sea", "deep"] {
                        let id = lab.id(name);
                        lab.s.physics.as_mut().unwrap().npc_long_landed(id);
                    }
                }
                for item in &lab.told {
                    *told.entry(item.type_id).or_default() += 1;
                }
                // What a script does shows in the same tick on both.
                for (_, name, at, health) in SEEN.iter().filter(|s| s.0 + if s.0 < 299 { 2 } else { 0 } == lab.t) {
                    let id = lab.id(name);
                    let (here, now) = (lab.object(id).position(), lab.vitals(id).health);
                    let far = [0, 1, 2].map(|k| (here[k] - at[k]).powi(2)).iter().sum::<f64>().sqrt();
                    println!("{} {name} {here:.4?} {far:.4} health {now:.3} {health:.3}", lab.t);
                    // The waves are at another place of theirs, and no two
                    // ragdolls fall alike.
                    let near = if *name == "sea" { 0.35 } else if lab.t >= 480 && *name == "stand" { 0.25 } else { 0.15 };
                    // 3.4 m off the fire the air counts, and its was warmer.
                    let hurt = if *name == "d5" { 1.6 } else { 0.6 };
                    if far > near || (now - health).abs() > hurt {
                        wrong.push(format!("{} {name}: {here:.4?} {now} and not {at:?} {health}", lab.t));
                    }
                }
            }
            println!("told {told:?}");
            assert!(wrong.is_empty(), "{wrong:#?}");
        });
    }

    /// What a second beside a fire costs, times 40: the heat a character
    /// feels. On the original server v1.15.33 it was 245.4 at 3 m (up, down
    /// and to every side alike) from a fire of size 1 and magnitude 1 and 5 m
    /// from one of size 3, 322.7 at 2 m, 168.1 at 4 m, and none at all was
    /// felt under 150: `400 k + 13.5 (1 - k)`. Its air may be some degrees
    /// colder than this world's.
    #[test]
    fn a_fire_burns_by_its_distance_as_on_the_original() {
        const FELT: [([f64; 3], f32, f32); 6] =
            [([3.0, 0.0, 0.0], 1.0, 245.4), ([0.0, 3.0, 0.0], 1.0, 245.4), ([0.0, 0.0, -2.0], 1.0, 322.7), ([4.0, 0.0, 0.0], 1.0, 168.1), ([0.0, 0.0, 5.0], 3.0, 245.4), ([0.0, 0.0, 6.0], 1.0, 0.0)];
        with_backend(Backend::Bullet, || {
            let fires: String = FELT.iter().map(|(at, size, _)| format!("{{{},{},{},{size}}},", at[0], at[1], at[2])).collect();
            let script = format!(
                "F = {{{fires}}} function act(t) if t == 0 then man('burn', at(24, -9.4, 3)) end\n\
                 if t >= 100 and t % 100 == 0 then if fire then server.despawnObject(fire, true) fire = nil end\n\
                 server.setCharacterData(burn, 100, true, false) local f, x, y, z = F[t // 100], matrix.position((server.getObjectPos(burn)))\n\
                 if f then fire = server.spawnFire(matrix.translation(x + f[1], y + f[2], z + f[3]), f[4], 1, true, false, 0, 0) end end end"
            );
            let Some(mut lab) = Lab::new(&script, &[]) else { return };
            for (i, (at, size, felt)) in FELT.iter().enumerate() {
                lab.until(100 * (i as i32 + 1) + 70);
                let before = lab.vitals(lab.id("burn")).health;
                lab.until(lab.t + 20);
                let heat = (before - lab.vitals(lab.id("burn")).health) / 20.0 * 2400.0;
                println!("{at:?} size {size}: {heat:.1}, the original's {felt}");
                assert!(if *felt == 0.0 { heat == 0.0 } else { (heat - felt).abs() < 6.0 }, "{at:?} {heat} {felt}");
            }
        });
    }
}
