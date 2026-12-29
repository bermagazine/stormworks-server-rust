//! What players do with their characters' things and lives: the requests
//! about the inventory, damage, death and respawning, applied to the
//! server's own copy of each character as the original's hidden peer
//! applies the events they become (`reference/notes/player_characters.md`).
//! Who joins later is sent the characters as they are now, and the items
//! that were dropped and still lie in the world.
//!
//! Nothing here was checked against a real client.

use super::*;
use crate::character as ch;
use sw_proto::object::Item;
use sw_script::addon::Arg;

/// A request's `u32` at `at`.
fn word(body: &[u8], at: usize) -> Option<u32> {
    body.get(at..at + 4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")))
}

fn float(body: &[u8], at: usize) -> Option<f32> {
    word(body, at).map(f32::from_bits)
}

impl Sessions {
    /// The character with this object id: a player's, or one whose
    /// player has left.
    pub(super) fn character_by_id(&mut self, object_id: u32) -> Option<&mut Object> {
        let playing = self.peers.iter_mut().filter_map(|p| p.character.as_mut());
        let left = self.departed.iter_mut().map(|(_, c)| c);
        playing.chain(left).find(|c| c.id as u32 == object_id)
    }

    fn own_character(&mut self, index: usize) -> Option<&mut Object> {
        self.peers[index].character.as_mut()
    }

    /// Requests about a character the server keeps track of. Returns
    /// whether the request is dealt with entirely here; when not, it is
    /// also passed on as before (`relay`).
    pub(super) fn character_request(&mut self, index: usize, type_id: u32, body: &[u8]) -> bool {
        match type_id {
            // sync_item_slot: event 38 for everybody, whose apply sets the
            // slot of the character the request names.
            76 => {
                if let (Some(object_id), Some(slot), Some(item)) = (word(body, 0), word(body, 4), body.get(8..).and_then(ch::read_item)) {
                    if let Some(character) = self.character_by_id(object_id) {
                        ch::set_slot(character, slot, item);
                    } else if let Some(npc) = self.npc_object(object_id) {
                        ch::set_slot(npc, slot, item);
                    }
                }
                false
            }
            // set_active_inventory_slot: event 39 for the others.
            80 => {
                if let (Some(slot), Some(character)) = (word(body, 0), self.own_character(index)) {
                    ch::set_active(character, slot);
                }
                false
            }
            // on_use_inventory_equipment: event 40 for the others, whose
            // apply puts the item as its user has it now, switched on or
            // off, into the slot; a rope, hose or cable switched off lets
            // go of the rope in the hand, a radio or a remote control goes as
            // it says (v1.15.33 `sub_14063BB90` -> `sub_14049CF90`).
            81 => {
                if let (Some(slot), Some(item), Some(character)) = (word(body, 0), body.get(4..).and_then(ch::read_item), self.own_character(index)) {
                    let id = character.id as u32;
                    ch::use_equipment(character, slot, item);
                    self.equipment_used(id, &item);
                    if matches!(item.item, 7 | 16 | 22) && !item.is_active {
                        if let Some(physics) = self.physics.as_mut() {
                            physics.character_lets_go_of_ropes(id);
                        }
                    }
                }
                false
            }
            // recover_character: event 101.
            56 => {
                if let (Some(object_id), Some(amount), Some(&revive)) = (word(body, 0), float(body, 4), body.get(8)) {
                    if let Some(character) = self.character_by_id(object_id) {
                        ch::recover(character, amount, revive != 0);
                    } else {
                        self.npc_recovered(object_id, amount, revive != 0);
                    }
                }
                false
            }
            // sync_character_health: event 103, what the owner's client
            // worked out.
            57 => {
                let fields = (word(body, 0), body.get(4), float(body, 5), word(body, 9), float(body, 13), float(body, 17));
                if let (Some(object_id), Some(&damaged), Some(health), Some(ticks), Some(oxygen), Some(temperature)) = fields {
                    if let Some(character) = self.character_by_id(object_id) {
                        ch::sync_health(character, damaged != 0, health, ticks, oxygen, temperature);
                    }
                }
                false
            }
            // damage_player: the sender's own character, nothing told.
            90 => {
                let label = self.peers[index].label();
                if let (Some(amount), Some(character)) = (float(body, 0), self.own_character(index)) {
                    if let Some(health) = ch::damage(character, amount) {
                        self.info(format!("{label} took {amount} damage; health {health}"));
                    }
                }
                true
            }
            77 => {
                self.collect_item(index, body);
                true
            }
            78 => {
                self.discard_item(index, body);
                true
            }
            _ => false,
        }
    }

    /// `collect_dynamic_item` (`sub_140604080`): the player picks up an
    /// item lying in the world into a slot. Into an empty slot the item
    /// goes whole and the object is gone; onto the same kind of item, as
    /// much as the stack takes moves over, and the object goes when it is
    /// empty. The body: the slot, what the client has in it, the object,
    /// then a value and an item for `on_use_inventory_equipment`.
    fn collect_item(&mut self, index: usize, body: &[u8]) {
        let label = self.peers[index].label();
        let fields = (word(body, 0), body.get(4..).and_then(ch::read_item), word(body, 26), word(body, 30), body.get(34..).and_then(ch::read_item));
        let (Some(slot), Some(in_slot), Some(object_id), Some(value), Some(mut shown)) = fields else { return };
        let Some(character) = self.peers[index].character.as_ref().map(|c| c.id as u32) else { return };
        // One that goes when it is unloaded (`+5`) is picked up all the same:
        // only `+4`, being deleted, is looked at (v1.15.33 `sub_1406591D0`).
        let pickable = |o: &Object| matches!(o.kind(), 65 | 66);
        let mut object = match self.loose.iter().position(|o| o.id as u32 == object_id && pickable(o)) {
            Some(i) => self.loose.remove(i),
            None => match self.world.as_mut().and_then(|w| w.take_object(object_id, pickable)) {
                Some(object) => object,
                None => {
                    self.info(format!("{label} reached for object {object_id}, which is not an item lying in the world"));
                    return;
                }
            },
        };
        if !ch::keeps_switch(shown.item) {
            shown.is_active = false;
        }
        if slot != 0 {
            self.equipment_used(character, &shown);
            self.tell_everyone_item(&ch::on_use_inventory_equipment(character, value, &shown));
        }
        let lying = ch::carried_item(&mut object).map(|i| *i).unwrap_or(Item::EMPTY);
        let (now, gone) = if lying.item == 0 {
            (None, false)
        } else if in_slot.item == 0 {
            (Some(lying), true)
        } else if in_slot.item == lying.item {
            // The stack is filled from the object's (one at a time in the
            // original: from -2^31 on that takes it seconds).
            let stack = sw_core::item::kind(lying.item as i32).map_or(0, |k| k.stack);
            let (mut hand, mut left) = (in_slot, lying);
            let mut gone = false;
            if stack > 0 {
                let moved = (i64::from(stack) - i64::from(hand.uses as i32)).min(i64::from(left.uses as i32)).max(0) as u32;
                hand.uses = hand.uses.wrapping_add(moved);
                left.uses = left.uses.wrapping_sub(moved);
                gone = left.uses as i32 <= 0;
            }
            if let Some(item) = ch::carried_item(&mut object) {
                *item = left;
            }
            (Some(hand), gone)
        } else {
            (None, false)
        };
        if let Some(item) = now {
            if let Some(c) = self.character_by_id(character) {
                ch::set_slot(c, slot, item);
                ch::set_active(c, slot);
            }
            self.tell_everyone_item(&ch::set_inventory_item(character, slot, &item, true));
            self.tell_everyone_item(&ch::set_active_inventory_slot(character, slot));
        }
        if gone {
            // `sub_1404DBE20`: onEquipmentPickup(character_id,
            // equipment_object_id, equipment_id), before the events.
            self.addon_event("onEquipmentPickup", vec![Arg::Int(i64::from(character)), Arg::Int(i64::from(object_id)), Arg::Int(i64::from(lying.item))]);
            self.info(format!("{label} picked up item {} (object {object_id}) into slot {slot}", lying.item));
            self.tell_everyone(&Event::RemoveObject { object_id });
        } else {
            self.loose.push(object);
        }
    }

    /// `discard_inventory_item` (`sub_140604400`): the slot, the item, the
    /// character, where the item is let go (a 4x4 matrix of `f64`) and how
    /// fast it moves (3 `f32`).
    fn discard_item(&mut self, index: usize, body: &[u8]) {
        let fields = (word(body, 0), body.get(4..).and_then(ch::read_item), word(body, 26), body.get(30..158), body.get(158..170));
        let (Some(slot), Some(item), Some(character), Some(matrix), Some(speed)) = fields else { return };
        let transform: [f64; 16] = std::array::from_fn(|i| f64::from_le_bytes(matrix[i * 8..i * 8 + 8].try_into().expect("8 bytes")));
        let velocity: [f32; 3] = std::array::from_fn(|i| f32::from_le_bytes(speed[i * 4..i * 4 + 4].try_into().expect("4 bytes")));
        let sound = crate::physics::placeable_as(&transform) && crate::physics::throwable(velocity);
        if item.item == 0 || !sound || self.character_by_id(character).is_none() {
            return;
        }
        let label = self.peers[index].label();
        self.info(format!("{label} dropped item {} from slot {slot}", item.item));
        self.drop_item(character, slot, item, transform, velocity);
    }

    /// An item leaves a character's slot for the world: everybody is told
    /// that it was used, the item lies in the world as an object of its
    /// own, and the slot is empty. A fish swims off again (event 104,
    /// `session::fish`).
    pub(super) fn drop_item(&mut self, character: u32, slot: u32, mut item: Item, transform: [f64; 16], velocity: [f32; 3]) {
        if !ch::keeps_switch(item.item) {
            item.is_active = false;
        }
        if slot != 0 {
            self.equipment_used(character, &item);
            self.tell_everyone_item(&ch::on_use_inventory_equipment(character, slot, &item));
        }
        // The object the item became, 0 for a fish (`sub_140604400`).
        let mut object_id = 0;
        if ch::is_fish(item.item) {
            self.fish_let_go(&item, &transform);
        } else {
            if let Some(world) = self.world.as_mut() {
                let object = ch::dropped_item(world.new_object_id(), item, transform, velocity);
                object_id = object.id as u32;
                match object.encode() {
                    Ok(data) => self.tell_everyone(&Event::AddObject { object_id: object.id as u32, data }),
                    Err(e) => self.warn(format!("could not encode dropped item {}: {e}", item.item)),
                }
                self.loose.push(object);
            }
        }
        // `sub_1404DBFE0`: onEquipmentDrop(character_id,
        // equipment_object_id, equipment_id), a respawn's drops too.
        self.addon_event("onEquipmentDrop", vec![Arg::Int(i64::from(character)), Arg::Int(i64::from(object_id)), Arg::Int(i64::from(item.item))]);
        if object_id != 0 {
            self.object_made(object_id);
        }
        if slot != 0 {
            if let Some(c) = self.character_by_id(character) {
                ch::set_slot(c, slot, Item::EMPTY);
            } else if let Some(c) = self.npc_object(character) {
                ch::set_slot(c, slot, Item::EMPTY);
            }
            self.tell_everyone_item(&ch::set_inventory_item(character, slot, &Item::EMPTY, true));
        }
    }

    /// Request 19 `attach_character_to_character` (v1.15.33
    /// `sub_1406EF370` case 0x13): who carries and what is carried. Without
    /// the one carried in the world nothing comes of it; else the addons
    /// hear `onCreaturePickup(carrier, creature, creature_type)` or
    /// `onCharacterPickup(carrier, character)`, and the request is passed
    /// on (event 14, `relay`).
    pub(super) fn picks_up(&mut self, body: &[u8]) -> bool {
        let (Some(carrier), Some(carried)) = (word(body, 0), word(body, 4)) else { return false };
        let of_world = || self.world.as_ref()?.recorded_objects().into_iter().map(|(o, _)| o).find(|o| o.id as u32 == carried);
        let Some(kind) = self.object_ref(carried).map(|o| o.body.clone()).or_else(|| of_world().map(|o| o.body)) else { return false };
        let ids = [carrier, carried].map(|id| Arg::Int(i64::from(id)));
        match kind {
            Body::Creature { creature_type, .. } => {
                let args = ids.into_iter().chain([Arg::Int(i64::from(creature_type))]).collect();
                self.addon_event("onCreaturePickup", args);
            }
            _ => self.addon_event("onCharacterPickup", ids.into()),
        }
        true
    }

    /// Every tick loose objects age; one that has a lifespan and is older
    /// is taken out of the world (the end of the object's tick
    /// `sub_14049BFF0`, v1.15.33: `+1064` not 0 and, as unsigned numbers,
    /// `+1060` above it).
    pub(super) fn age_loose_items(&mut self) {
        let mut expired = Vec::new();
        self.loose.retain_mut(|o| {
            o.time_alive = o.time_alive.saturating_add(1);
            let keep = o.lifespan == 0 || o.time_alive as u32 <= o.lifespan as u32;
            if !keep {
                expired.push(o.id as u32);
            }
            keep
        });
        for object_id in expired {
            self.tell_everyone(&Event::RemoveObject { object_id });
        }
    }

    /// `notify_dead`: the character is dead for everybody, its health 0
    /// on the server too (`sub_140603D90`, `sub_1405F8100`).
    pub(super) fn player_died(&mut self, index: usize) {
        let label = self.peers[index].label();
        let Some(character) = self.own_character(index) else { return };
        ch::kill(character);
        let object_id = character.id as u32;
        // The dead hold nothing and leave their seat (event 100's apply,
        // v1.15.33 `sub_14064D070`).
        self.let_go_of_all(object_id);
        // Event 100 on the host's own copy too (`sub_1405F8100`): its
        // character falls as a ragdoll.
        if let Some(physics) = self.physics.as_mut() {
            let vehicles = self.world.as_ref().map_or(&[][..], |w| w.spawned());
            physics.kill_character(vehicles, object_id);
        }
        self.info(format!("{label} died"));
        // `sub_140603D90`: the player of the character is told to the
        // addons, `onPlayerDie(steam_id, name, peer_id, is_admin, is_auth)`
        // (`sub_1404DB7F0`), then everybody the kill.
        let args = super::addon::player_args(&self.peers[index]);
        self.addon_event("onPlayerDie", args);
        self.tell_everyone(&Event::KillCharacter { object_id });
    }

    /// `respawn_player` (the handler at 0x14069C872): what the character
    /// carried in slots 1 to 9 is dropped where it is, the outfit taken
    /// off, and - when the setting `respawning` allows it - the character
    /// stands at the nearest place the players own (`session::respawn`)
    /// whole again and everybody is told where. For a second afterwards the
    /// client's own reports of where it is are not taken, as in the
    /// original, so that an old one cannot undo this.
    pub(super) fn respawn(&mut self, index: usize) {
        let label = self.peers[index].label();
        let Some(character) = self.peers[index].character.as_ref() else { return };
        let (object_id, mut transform) = (character.id as u32, character.transform);
        // The object goes with its entity in the original, also in a
        // vehicle; here the peer's place is the one that does.
        let lay = self.peers[index].view_or_character().unwrap_or(character.position());
        transform[12..15].copy_from_slice(&lay);
        let carried: Vec<(u32, Item)> = (1..ch::OUTFIT_SLOT).filter_map(|s| Some((s, ch::slot(character, s)?))).filter(|(_, i)| i.item != 0).collect();
        // They lie where he was, without a velocity (measured on the
        // original v1.15.33, a player at rest).
        for (slot, item) in carried {
            self.drop_item(object_id, slot, item, transform, [0.0; 3]);
        }
        if let Some(c) = self.own_character(index) {
            ch::set_slot(c, ch::OUTFIT_SLOT, Item::EMPTY);
        }
        self.tell_everyone_item(&ch::set_inventory_item(object_id, ch::OUTFIT_SLOT, &Item::EMPTY, true));
        if self.no_respawning {
            self.info(format!("{label} asked to respawn, which the setting respawning does not allow"));
            return;
        }
        let Some(position) = self.respawn_place(lay) else { return };
        let p = &mut self.peers[index];
        let Some(character) = p.character.as_mut() else { return };
        ch::respawned(character, position);
        // sub_140658AB0: the object and the peer there.
        p.put_at(position);
        let peer_id = p.peer_id;
        self.info(format!("{label} respawned"));
        // Event 99 on the host's own copy (`sub_1405F7E20`): it lets go of
        // its seat (`sub_140451B20`, before the teleport, so no Lua
        // callback), the ragdoll goes and the hit boxes come back
        // (`sub_1403EE800`), then the teleport of event 85
        // (`sub_1405FB620`).
        self.let_go_of_all(object_id);
        if let Some(physics) = self.physics.as_mut() {
            physics.revive_character(object_id);
        }
        self.host_teleport(peer_id, position);
        self.tell_everyone(&Event::RespawnCharacter { peer_id, position });
    }

    /// `use_vehicle_inventory`: a player took an item out of a holder of
    /// equipment on a vehicle, or put one in. The original only passes it
    /// on, to everybody and to its own hidden peer, and each applies it to
    /// its own copy of the vehicle and of the character (`sub_1405F4A30`):
    /// so does the server here, to the vehicle's state and to the
    /// character, which is what a player who comes later is given. An item
    /// put in is the one the request says; a stack is topped up in the
    /// server's copy of the slot, and only when that holds the holder's
    /// kind. The body: the slot of the player's inventory, the vehicle,
    /// the body, the cell of the holder, then the item in hand
    /// (`reference/notes/vehicle_slots.md`).
    pub(super) fn use_holder(&mut self, index: usize, label: &str, body: &[u8]) {
        let w = |at: usize| word(body, at);
        let (Some(slot), Some(vehicle_id), Some(body_index), Some(x), Some(y), Some(z)) = (w(0), w(4), w(8), w(12), w(16), w(20)) else { return };
        let Some(claimed) = body.get(24..).and_then(sw_core::item::Item::read) else { return };
        let in_slot = self.peers[index].character.as_ref().and_then(|c| ch::slot(c, slot)).map(ch::to_core);
        let voxel = [x as i32, y as i32, z as i32];
        let vehicle = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id));
        let Some(state) = vehicle.and_then(|v| v.state.as_mut()) else { return };
        let Some(before) = state.held(body_index, voxel) else { return };
        let topping_up = before.item != 0 && claimed.item == before.item;
        let carried = match (topping_up, in_slot) {
            (false, _) => claimed,
            (true, Some(hand)) if hand.item == before.item => hand,
            // The server's slot holds something else: nothing happens.
            (true, _) => return,
        };
        let Some(now) = state.use_holder(body_index, voxel, carried) else { return };
        let hand = match (before.item, claimed.item) {
            (_, 0) => Some(before),
            (0, _) => Some(sw_core::item::Item::EMPTY),
            _ => in_slot.map(|hand| {
                let left = if now.item == 0 { 0 } else { now.uses };
                sw_core::item::Item { uses: hand.uses.wrapping_add(before.uses.wrapping_sub(left)), ..hand }
            }),
        };
        if let (Some(hand), Some(character)) = (hand, self.own_character(index)) {
            ch::set_slot(character, slot, ch::from_core(hand));
        }
        let what = match (before.item, now.item) {
            (0, item) => format!("put item {item} into"),
            (item, 0) if claimed.item == 0 => format!("took item {item} out of"),
            (item, _) => format!("took some of item {item} out of"),
        };
        self.info(format!("{label} {what} a holder of vehicle {vehicle_id} (body {body_index}, cell {voxel:?})"));
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::super::*;
    use crate::character as ch;
    use crate::handshake::tests::{good_handshake, AnyTicket};
    use sw_proto::object::{translation, Item};
    use sw_proto::{ClientRequest, Requests};

    pub(crate) fn request(peer_id: PeerId, items: Vec<Request>) -> Message {
        Message::Request(ClientRequest { peer_id, requests: Requests { items, rest: None } })
    }

    pub(crate) fn other(peer_id: PeerId, type_id: u32, body: Vec<u8>) -> Message {
        request(peer_id, vec![Request::Other { type_id, body }])
    }

    pub(crate) fn tick(s: &mut Sessions, cfg: &ServerConfig, peer: PeerId, account: u64, msgs: &[Message]) -> Vec<Outgoing> {
        let now = (s.network_tick() as u64 + 1) * 16;
        s.begin_tick(now, 16);
        let mut out = if msgs.is_empty() {
            Vec::new()
        } else {
            s.handle_packet(cfg, &AnyTicket, peer, account, &sw_proto::encode(msgs).unwrap())
        };
        out.extend(s.end_tick());
        out
    }

    pub(crate) fn named(name: &str) -> Message {
        let mut hs = good_handshake();
        hs.name = name.as_bytes().to_vec();
        Message::Handshake(hs)
    }

    /// Alice (peer 1, object 3133) and Bob (peer 2, object 3134) in the
    /// miniature world.
    pub(crate) fn two_in_the_world() -> (Sessions, ServerConfig) {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        for (peer, account, name) in [(1, 42, "alice"), (2, 43, "bob")] {
            tick(&mut s, &cfg, peer, account, &[named(name)]);
        }
        for (peer, account) in [(1, 42), (2, 43)] {
            tick(&mut s, &cfg, peer, account, &[Message::SetLoaded]);
        }
        s.take_log();
        (s, cfg)
    }

    /// The events of one type a peer was sent in a tick.
    pub(crate) fn of_type(out: &[Outgoing], peer: PeerId, type_id: u32) -> Vec<Vec<u8>> {
        let o = out.iter().find(|o| o.peer_id == peer).unwrap();
        let Some(Message::Update(u)) = o.messages.iter().find(|m| matches!(m, Message::Update(_))) else { panic!("got {:?}", o.messages) };
        let Pool::Items(items) = &u.events else { panic!() };
        items.iter().filter(|i| i.type_id == type_id).map(|i| i.body.clone()).collect()
    }

    /// The types of the events about characters and items a peer was sent
    /// in a tick, in order.
    fn types(out: &[Outgoing], peer: PeerId) -> Vec<u32> {
        let o = out.iter().find(|o| o.peer_id == peer).unwrap();
        let Some(Message::Update(u)) = o.messages.iter().find(|m| matches!(m, Message::Update(_))) else { panic!() };
        let Pool::Items(items) = &u.events else { panic!() };
        let ours = [38, 39, 40, 77, 79, 99, 100, 101, 103];
        items.iter().map(|i| i.type_id).filter(|t| ours.contains(t)).collect()
    }

    fn texts(s: &mut Sessions) -> Vec<String> {
        s.take_log().into_iter().map(|e| format!("{} {}", e.level, e.text)).collect()
    }

    /// The character a newcomer (Carol, peer 3) is sent for `object_id`,
    /// with spawn_player or add_object, and the objects she is sent.
    fn as_carol_sees_it(s: &mut Sessions, cfg: &ServerConfig, object_id: u32) -> (Object, Vec<Object>) {
        tick(s, cfg, 3, 44, &[named("carol")]);
        let out = tick(s, cfg, 3, 44, &[Message::SetLoaded]);
        let to_carol = out.iter().find(|o| o.peer_id == 3).unwrap();
        let Some(Message::Update(u)) = to_carol.messages.iter().find(|m| matches!(m, Message::Update(_))) else { panic!() };
        let Pool::Items(items) = &u.events else { panic!() };
        let mut found = None;
        let mut objects = Vec::new();
        for item in items {
            match Event::decode_body(item.type_id, &mut sw_proto::Reader::new(&item.body)) {
                Some(Event::SpawnPlayer { object_id: id, data, .. }) if id == object_id => found = Object::decode(&data),
                Some(Event::AddObject { object_id: id, data }) => {
                    let o = Object::decode(&data).unwrap();
                    if id == object_id {
                        found = Some(o.clone());
                    }
                    objects.push(o);
                }
                _ => {}
            }
        }
        (found.expect("the character"), objects)
    }

    fn item_bytes(item: Item) -> [u8; 22] {
        ch::to_core(item).bytes()
    }

    fn sync_item_slot(character: u32, slot: u32, item: Item) -> Vec<u8> {
        [&character.to_le_bytes()[..], &slot.to_le_bytes(), &item_bytes(item)].concat()
    }

    fn discard(slot: u32, item: Item, character: u32, at: [f64; 3]) -> Vec<u8> {
        let matrix: Vec<u8> = translation(at).iter().flat_map(|v| v.to_le_bytes()).collect();
        let speed: Vec<u8> = [0.0f32, 1.0, 0.0].iter().flat_map(|v| v.to_le_bytes()).collect();
        [&slot.to_le_bytes()[..], &item_bytes(item), &character.to_le_bytes(), &matrix, &speed].concat()
    }

    fn collect(slot: u32, in_slot: Item, object_id: u32, item: Item) -> Vec<u8> {
        [&slot.to_le_bytes()[..], &item_bytes(in_slot), &object_id.to_le_bytes(), &slot.to_le_bytes(), &item_bytes(item)].concat()
    }

    #[test]
    fn what_a_player_puts_in_a_slot_is_seen_in_its_hand_by_who_comes_later() {
        let (mut s, cfg) = two_in_the_world();
        let pistol = Item { item: 35, uses: 17, ..Item::EMPTY };
        // Bob puts a pistol in slot 4 and takes it in hand.
        let out = tick(&mut s, &cfg, 2, 43, &[
            other(2, 76, sync_item_slot(3134, 4, pistol)),
            other(2, 80, 4u32.to_le_bytes().to_vec()),
        ]);
        // Everybody is told of the slot, the others of the hand.
        assert_eq!((of_type(&out, 1, 38).len(), of_type(&out, 2, 38).len()), (1, 1));
        assert_eq!((of_type(&out, 1, 39).len(), of_type(&out, 2, 39).len()), (1, 0));
        // Carol, who joins now, is given Bob with the pistol out.
        let (bob, _) = as_carol_sees_it(&mut s, &cfg, 3134);
        let Body::Character { character, .. } = bob.body else { panic!() };
        assert_eq!((character.inventory.items[3], character.inventory.active_item_index), (pistol, 4));
    }

    /// Switching an item on in the hand (request 81) reaches the server's
    /// own copy, which runs the transponder locator.
    #[test]
    fn an_item_switched_on_is_on_here_too() {
        let (mut s, cfg) = two_in_the_world();
        let locator = Item { item: 20, oxygen: 100.0, ..Item::EMPTY };
        tick(&mut s, &cfg, 2, 43, &[other(2, 76, sync_item_slot(3134, 4, locator))]);
        let on = Item { is_active: true, ..locator };
        tick(&mut s, &cfg, 2, 43, &[other(2, 81, [&4u32.to_le_bytes()[..], &item_bytes(on), &[0; 12]].concat())]);
        assert_eq!(ch::slot(s.peer(2).unwrap().character().unwrap(), 4), Some(on));
    }

    #[test]
    fn a_dropped_item_lies_in_the_world_until_somebody_picks_it_up() {
        let (mut s, cfg) = two_in_the_world();
        // Bob drops his flashlight (slot 2) in front of him.
        let flashlight = ch::slot(s.peer(2).unwrap().character().unwrap(), 2).unwrap();
        assert_eq!(flashlight.item, 15);
        let out = tick(&mut s, &cfg, 2, 43, &[other(2, 78, discard(2, flashlight, 3134, [1.0, 25.0, 2.0]))]);
        // Everybody: it was used, it lies there, the slot is empty.
        assert_eq!(types(&out, 1), [40, 77, 38]);
        let [added] = &of_type(&out, 1, 77)[..] else { panic!() };
        let Some(Event::AddObject { object_id, data }) = Event::decode_body(77, &mut sw_proto::Reader::new(added)) else { panic!() };
        let lying = Object::decode(&data).unwrap();
        assert_eq!((lying.kind(), lying.position(), lying.lifespan, &lying.body), (65, [1.0, 25.0, 2.0], 36000, &Body::Item(flashlight)));
        assert_eq!(ch::slot(s.peer(2).unwrap().character().unwrap(), 2), Some(Item::EMPTY));

        // Carol, who joins now, sees it lying there.
        let (_, objects) = as_carol_sees_it(&mut s, &cfg, 3134);
        assert!(objects.iter().any(|o| o.id as u32 == object_id && o.kind() == 65));

        // Alice picks it up into her slot 5: it is hers and in her hand,
        // and gone from the world.
        let out = tick(&mut s, &cfg, 1, 42, &[other(1, 77, collect(5, Item::EMPTY, object_id, flashlight))]);
        assert_eq!(types(&out, 2), [40, 38, 39, 79]);
        assert_eq!(of_type(&out, 2, 79), [object_id.to_le_bytes().to_vec()]);
        let alice = s.peer(1).unwrap().character().unwrap();
        assert_eq!(ch::slot(alice, 5), Some(flashlight));
        // A second reach finds nothing.
        let out = tick(&mut s, &cfg, 1, 42, &[other(1, 77, collect(6, Item::EMPTY, object_id, flashlight))]);
        assert!(types(&out, 2).is_empty());
        let log = texts(&mut s);
        assert!(log.contains(&"INFO peer 2 \"bob\" dropped item 15 from slot 2".to_owned()), "{log:?}");
        assert!(log.iter().any(|l| l.contains("reached for object")), "{log:?}");
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    #[test]
    fn addons_are_told_of_equipment_dropped_and_picked_up() {
        let (mut s, cfg) = two_in_the_world();
        s.set_addons(&cfg, vec![("Watch".into(), "missions/watch".into(), b"seen = ''
            function onEquipmentDrop(c, o, e) seen = seen .. 'drop ' .. c .. ' ' .. o .. ' ' .. e .. ';' end
            function onEquipmentPickup(c, o, e) seen = seen .. 'pick ' .. c .. ' ' .. o .. ' ' .. e .. ';' end".to_vec())]);
        let flashlight = ch::slot(s.peer(2).unwrap().character().unwrap(), 2).unwrap();
        let out = tick(&mut s, &cfg, 2, 43, &[other(2, 78, discard(2, flashlight, 3134, [1.0, 25.0, 2.0]))]);
        let [added] = &of_type(&out, 1, 77)[..] else { panic!() };
        let Some(Event::AddObject { object_id, .. }) = Event::decode_body(77, &mut sw_proto::Reader::new(added)) else { panic!() };
        tick(&mut s, &cfg, 1, 42, &[other(1, 77, collect(5, Item::EMPTY, object_id, flashlight))]);
        let seen = s.addons().unwrap().list()[0].global("seen").unwrap();
        let sw_script::mlua::Value::String(seen) = seen else { panic!("{seen:?}") };
        assert_eq!(seen.to_str().unwrap(), format!("drop 3134 {object_id} 15;pick 3133 {object_id} 15;"));
    }

    #[test]
    fn addons_are_told_who_picks_up_whom_and_a_missing_one_is_not_passed_on() {
        let (mut s, cfg) = two_in_the_world();
        s.set_addons(&cfg, vec![("Watch".into(), "missions/watch".into(), b"seen = ''
            function onCharacterPickup(a, b) seen = seen .. a .. ' carries ' .. b .. ';' end
            function onCreaturePickup(a, b, t) seen = seen .. a .. ' carries creature ' .. b .. ' ' .. t .. ';' end".to_vec())]);
        let creature = Body::Creature { vitals: Default::default(), creature_type: 28, scale: 1.0 };
        s.add_loose(Object::new(9000, creature, translation([1.0, 25.0, 2.0])));
        let pick = |carried: u32| other(1, 19, [3133u32.to_le_bytes(), carried.to_le_bytes()].concat());
        // Bob, then a sheep: the addons are told and event 14 goes out.
        for carried in [3134u32, 9000] {
            let out = tick(&mut s, &cfg, 1, 42, &[pick(carried)]);
            assert_eq!(of_type(&out, 2, 14), [[&1u16.to_le_bytes()[..], &3133u32.to_le_bytes(), &carried.to_le_bytes()].concat()]);
        }
        // Nobody with that id: nothing at all.
        let out = tick(&mut s, &cfg, 1, 42, &[pick(777)]);
        assert!(of_type(&out, 2, 14).is_empty());
        let seen = s.addons().unwrap().list()[0].global("seen").unwrap();
        let sw_script::mlua::Value::String(seen) = seen else { panic!("{seen:?}") };
        assert_eq!(seen.to_str().unwrap(), "3133 carries 3134;3133 carries creature 9000 28;");
    }

    #[test]
    fn addons_are_told_that_a_dropped_item_is_in_the_world() {
        let (mut s, cfg) = two_in_the_world();
        s.set_addons(&cfg, vec![("Watch".into(), "missions/watch".into(), b"seen = ''
            function onEquipmentDrop(c, o, e) seen = seen .. 'drop ' .. o .. ';' end
            function onObjectLoad(o) seen = seen .. 'load ' .. o .. ';' end".to_vec())]);
        let flashlight = ch::slot(s.peer(2).unwrap().character().unwrap(), 2).unwrap();
        tick(&mut s, &cfg, 2, 43, &[other(2, 78, discard(2, flashlight, 3134, [1.0, 25.0, 2.0]))]);
        let id = s.loose[0].id;
        let seen = s.addons().unwrap().list()[0].global("seen").unwrap();
        let sw_script::mlua::Value::String(seen) = seen else { panic!("{seen:?}") };
        assert_eq!(seen.to_str().unwrap(), format!("drop {id};load {id};"));
    }

    #[test]
    fn a_dropped_item_goes_when_its_time_is_up() {
        let (mut s, cfg) = two_in_the_world();
        let flashlight = ch::slot(s.peer(2).unwrap().character().unwrap(), 2).unwrap();
        tick(&mut s, &cfg, 2, 43, &[other(2, 78, discard(2, flashlight, 3134, [1.0, 25.0, 2.0]))]);
        // Its 36000 ticks are not up until it is older (`sub_14049BFF0`).
        s.loose[0].time_alive = 35_999;
        let out = tick(&mut s, &cfg, 2, 43, &[]);
        assert!(of_type(&out, 1, 79).is_empty());
        let out = tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!(of_type(&out, 1, 79).len(), 1);
        assert!(s.loose.is_empty());
    }

    #[test]
    fn damage_takes_health_and_death_and_respawn_are_told_to_everyone() {
        let (mut s, cfg) = two_in_the_world();
        let health = |s: &Sessions| ch::health(s.peer(2).unwrap().character().unwrap()).unwrap();
        // Bob is hurt: the server's copy loses health, nobody is told.
        let out = tick(&mut s, &cfg, 2, 43, &[other(2, 90, 40.0f32.to_le_bytes().to_vec())]);
        assert!(types(&out, 1).is_empty());
        assert_eq!(health(&s), 60.0);
        // His client says how he is now: everybody is told, the server keeps it.
        let sync: Vec<u8> = [&3134u32.to_le_bytes()[..], &[1], &25.0f32.to_le_bytes(), &500u32.to_le_bytes(), &30.0f32.to_le_bytes(), &4.0f32.to_le_bytes()].concat();
        let out = tick(&mut s, &cfg, 2, 43, &[other(2, 57, sync)]);
        assert_eq!(of_type(&out, 1, 103).len(), 1);
        assert_eq!(health(&s), 25.0);
        // He dies: everybody is told, health is 0.
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::NotifyDead])]);
        assert_eq!(of_type(&out, 1, 100), [3134u32.to_le_bytes().to_vec()]);
        assert_eq!(health(&s), 0.0);
        // Who joins now sees him dead.
        let (bob, _) = as_carol_sees_it(&mut s, &cfg, 3134);
        assert_eq!(ch::health(&bob), Some(0.0));

        // He respawns: what he carried (flashlight, binoculars) is dropped
        // where he lay, the outfit slot emptied, and he stands at the spawn
        // point, whole.
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::RespawnPlayer])]);
        assert_eq!(types(&out, 1), [40, 77, 38, 40, 77, 38, 38, 99]);
        let bob = s.peer(2).unwrap().character().unwrap();
        assert_eq!((ch::health(bob), bob.position()), (Some(100.0), [-56.5, 25.0, -0.5]));
        assert!((1..=10).all(|slot| ch::slot(bob, slot) == Some(Item::EMPTY)));
        let Body::Character { vitals, .. } = &bob.body else { panic!() };
        assert_eq!((vitals.oxygen, vitals.temperature), (100.0, 15.0));
        let log = texts(&mut s);
        assert!(log.contains(&"INFO peer 2 \"bob\" took 40 damage; health 60".to_owned()), "{log:?}");
        assert!(log.contains(&"INFO peer 2 \"bob\" respawned".to_owned()), "{log:?}");

        // With respawning off, the things are still dropped, but nobody is moved.
        s.no_respawning = true;
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::RespawnPlayer])]);
        assert!(of_type(&out, 2, 99).is_empty());
        assert_eq!(of_type(&out, 2, 77).len(), 2);
    }

    #[test]
    fn a_player_who_leaves_and_comes_back_has_its_things_and_its_health() {
        let (mut s, cfg) = two_in_the_world();
        let pistol = Item { item: 35, uses: 9, ..Item::EMPTY };
        tick(&mut s, &cfg, 1, 42, &[other(1, 76, sync_item_slot(3133, 4, pistol)), other(1, 90, 30.0f32.to_le_bytes().to_vec())]);
        // Alice leaves: Bob is told, her character stays as it was.
        let out = tick(&mut s, &cfg, 1, 42, &[Message::Disconnect]);
        assert_eq!(of_type(&out, 2, 4), [1u16.to_le_bytes().to_vec()]);
        assert!(of_type(&out, 2, 79).is_empty());
        // Carol, who joins meanwhile, is given it with the pistol.
        let (kept, _) = as_carol_sees_it(&mut s, &cfg, 3133);
        assert_eq!((ch::slot(&kept, 4), ch::health(&kept)), (Some(pistol), Some(70.0)));
        // Alice comes back to the same character, pistol, wound and all.
        tick(&mut s, &cfg, 7, 42, &[named("alice")]);
        let out = tick(&mut s, &cfg, 7, 42, &[Message::SetLoaded]);
        let [spawn] = &of_type(&out, 2, 6)[..] else { panic!() };
        let Some(Event::SpawnPlayer { object_id: 3133, data, .. }) = Event::decode_body(6, &mut sw_proto::Reader::new(spawn)) else { panic!() };
        let back = Object::decode(&data).unwrap();
        assert_eq!((ch::slot(&back, 4), ch::health(&back)), (Some(pistol), Some(70.0)));
    }
}
