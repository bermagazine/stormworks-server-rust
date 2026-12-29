//! NOT the original's (`--scripts-near`): one client may know a vehicle by
//! a number of its own.
//!
//! A client takes a vehicle's document (message 12) only into a container
//! it has just made (`sub_140455FA0`: the first container with the id, and
//! only in state 1), so a copy cannot be made over: the vehicle has to be
//! dropped and taken again, and it is not seen while it loads. To swap one
//! without a gap, the new copy is told under a new number while the old one
//! stays; when the client says the new one has loaded (request 41 with the
//! new number), the old one is dropped (event 44). From then on that client
//! knows the vehicle by the new number, and what goes to it and comes from
//! it is translated here:
//!
//! * going out, every event of its update ([`outgoing`]), message 18
//!   ([`outgoing_stream`]) and message 12 ([`outgoing_bulk`]): the events the server makes (decoded, the numbers
//!   put in, encoded again) and the requests passed on as events (the
//!   number at its place in the body, [`RAW_EVENTS`]); while a swap is under
//!   way the old copy keeps being told where the vehicle is (message 18);
//! * coming in, its requests ([`request_to_real`], [`RAW_REQUESTS`]).
//!
//! What a client is told once and never again of a vehicle, it is told again
//! for the new copy: its ropes, nets and sails right behind the event 43,
//! for they are made when the vehicle comes into the client's world; and
//! when it has loaded, before the old copy goes, who sits in it
//! (`Sessions::request`), its team, and the popups and the marks on the map
//! that hang on it ([`Kept`]). Until then those, and the characters that
//! have to do with the vehicle, stay with the copy that is seen.
//!
//! The map's vehicles (events 55 - 57, request 89) keep their own numbers.

use std::collections::HashMap;
use std::sync::Mutex;

use sw_proto::object::{Body, Object};
use sw_proto::{Event, Message, PoolItem, Request, TransformStream, VehicleMotion};

/// The numbers given to swapped copies start here, far from the server's.
const FIRST_ALIAS: u32 = 0x4000_0000;

/// Events passed on from requests (`crate::relay::RELAYS`), with where the
/// vehicle's number is in their body: the request's place after what the
/// relay puts in front of it.
pub const RAW_EVENTS: &[(u32, usize)] = &[
    (25, 2),   // repair_vehicle (9), peer first
    (26, 2),   // use_vehicle_button (10)
    (27, 2),   // set_vehicle_button_float_input (11)
    (20, 6),   // attach_character_to_seat (12): character, peer, vehicle
    (15, 6),   // attach_to_ladder (14): peer, character, vehicle or -1
    (17, 2),   // attach_to_handle (16)
    (18, 2),   // attach_to_scope (17)
    (34, 2),   // use_rope_hook (83)
    (35, 2),   // reload_ammo_belt (84)
    (36, 2),   // load_coal (85)
    (145, 2),  // set_manual_door (86)
    (152, 0),  // extinguish_vehicle_body_fire (91), the body as it is
    (193, 2),  // load_fish (112)
    (32, 28),  // use_vehicle_inventory (53): peer, slot, item, vehicle
    (183, 2),  // snap_rope (111)
    // Built by hand (`sw_proto::damage`, `crate::addon`), not by `Event`:
    (52, 4),   // vehicle contact: kind, vehicle
    (53, 0),   // vehicle damage
    (51, 0),   // handle_force
    (157, 63), // projectile impact: the vehicle it hit
    (165, 0),  // vehicle_weapon_detonate
    (28, 2),   // set_vehicle_tank_level (0xFFFF, vehicle, ...)
    (30, 2),   // set_vehicle_battery_level
    (31, 2),   // set_vehicle_gun
    (151, 0),  // set_vehicle_team
    (148, 0),  // activate_radar_detector
    (150, 0),  // set_vehicle_flag
    (181, 0),  // offset_vehicle
    (58, 56),  // add_map_object: two kinds, two places, vehicle
];

/// `set_popup`: the vehicle it hangs on is the last number but one, after
/// two texts.
const SET_POPUP: u32 = 142;
/// `add_map_object`, and what takes it off: event 59 with its ui id alone.
const ADD_MAP_OBJECT: u32 = 58;
const REMOVE_MAP_OBJECT: u32 = 59;
const REMOVE_POPUP: u32 = 143;
const SET_VEHICLE_TEAM: u32 = 151;
const REMOVE_VEHICLE: u32 = 44;
/// Events of [`RAW_EVENTS`] that tie something else to a vehicle: what it is
/// tied to is the copy that is seen ([`Book::seen`]).
const TIES: &[u32] = &[20, 15, 17, 18, ADD_MAP_OBJECT];
/// `update_object`: an object's id and its blob, as in `add_object`.
const UPDATE_OBJECT: u32 = 78;

/// Where in the attach state of event 80 of a character (after its health)
/// the vehicles are: seat, ladder, both hands, scope.
const ATTACHED: [usize; 5] = [14, 35, 56, 77, 103];
/// The size of that event's data: health, attach state, three bodies.
const CHARACTER_SYNC: usize = 4 + 120 + 3 * 64;

/// Requests with where the vehicle's number is in their body
/// (`c2s_requests.md`; the notes count from the item's start, 16 bytes
/// before the body).
pub const RAW_REQUESTS: &[(u32, usize)] = &[
    (9, 0),
    (10, 0),
    (11, 0),
    (12, 4),
    (14, 4),
    (16, 0),
    (17, 0),
    (28, 0),
    (29, 0),
    (53, 4),
    (83, 0),
    (84, 0),
    (85, 0),
    (86, 0),
    (91, 0),
    (92, 0),
    (107, 0),
    (111, 0),
    (112, 0),
];

#[derive(Default)]
struct Book {
    /// (peer, vehicle) -> the number the peer knows it by, when not its own.
    current: HashMap<(u16, u32), u32>,
    /// (peer, vehicle) -> (the new copy's number, the old copy's number)
    /// while the new one loads.
    pending: HashMap<(u16, u32), (u32, u32)>,
    /// (peer, the peer's number) -> the vehicle.
    back: HashMap<(u16, u32), u32>,
    /// The events that begin a swap, which go to the peer as they are ahead
    /// of the tick's others: these are under the new number already.
    begun: HashMap<u16, Vec<PoolItem>>,
    /// The swaps that are over: (the vehicle, the old copy's number).
    done: HashMap<u16, Vec<(u32, u32)>>,
    kept: HashMap<u16, Kept>,
    next: u32,
}

/// What a peer was told last of what may hang on a vehicle, under the
/// server's numbers.
#[derive(Default)]
struct Kept {
    /// The marks on the map (event 58) by their ui id, which several may
    /// have.
    marks: HashMap<u32, Vec<PoolItem>>,
    count: usize,
    /// The popups (event 142) that hang on a vehicle, by their ui id.
    popups: HashMap<u32, PoolItem>,
    /// The vehicles' teams (event 151).
    teams: HashMap<u32, PoolItem>,
}

/// Marks kept for one peer: past that an addon adds them without end.
const MARKS: usize = 10_000;

impl Kept {
    fn note(&mut self, item: &PoolItem) {
        let body = &item.body;
        let from_end = |n: usize| body.len().checked_sub(n).and_then(|at| word(body, at));
        match item.type_id {
            ADD_MAP_OBJECT => {
                if let (Some(ui), true) = (from_end(8), self.count < MARKS) {
                    self.marks.entry(ui).or_default().push(item.clone());
                    self.count += 1;
                }
            }
            REMOVE_MAP_OBJECT => {
                let gone = word(body, 0).and_then(|ui| self.marks.remove(&ui));
                self.count -= gone.map_or(0, |marks| marks.len());
            }
            SET_POPUP => match (from_end(12), from_end(8)) {
                (Some(ui), Some(0)) => drop(self.popups.remove(&ui)),
                (Some(ui), Some(_)) => drop(self.popups.insert(ui, item.clone())),
                _ => {}
            },
            REMOVE_POPUP => drop(word(body, 0).and_then(|ui| self.popups.remove(&ui))),
            SET_VEHICLE_TEAM => drop(word(body, 0).map(|vehicle| self.teams.insert(vehicle, item.clone()))),
            REMOVE_VEHICLE => drop(word(body, 0).and_then(|vehicle| self.teams.remove(&vehicle))),
            _ => {}
        }
    }

    /// What to tell of the vehicle `real` again. Marks are only ever added,
    /// so all of a ui id are taken off first.
    fn again(&self, real: u32) -> Vec<PoolItem> {
        let mut uis: Vec<u32> = self.marks.iter().filter(|(_, marks)| marks.iter().any(|m| word(&m.body, 56) == Some(real))).map(|(ui, _)| *ui).collect();
        uis.sort_unstable();
        let mut out = Vec::new();
        for ui in uis {
            out.push(PoolItem { type_id: REMOVE_MAP_OBJECT, body: ui.to_le_bytes().to_vec() });
            out.extend(self.marks[&ui].iter().cloned());
        }
        let mut popups: Vec<_> = self.popups.iter().filter(|(_, p)| word(&p.body, p.body.len() - 8) == Some(real)).collect();
        popups.sort_unstable_by_key(|(ui, _)| **ui);
        out.extend(popups.into_iter().map(|(_, popup)| popup.clone()));
        out.extend(self.teams.get(&real).cloned());
        out
    }
}

impl Book {
    fn has(&self, peer: u16) -> bool {
        self.current.keys().any(|(p, _)| *p == peer) || self.pending.keys().any(|(p, _)| *p == peer) || self.done.contains_key(&peer)
    }

    /// The number the peer is to be told for the vehicle `real`.
    fn told(&self, peer: u16, real: u32) -> u32 {
        if let Some((new, _)) = self.pending.get(&(peer, real)) {
            return *new;
        }
        self.current.get(&(peer, real)).copied().unwrap_or(real)
    }

    /// The number of the copy the peer sees: while a swap is under way, the
    /// old one's.
    fn seen(&self, peer: u16, real: u32) -> u32 {
        self.pending.get(&(peer, real)).map_or_else(|| self.told(peer, real), |(_, old)| *old)
    }

    /// Every number the peer holds a copy of the vehicle under.
    fn all(&self, peer: u16, real: u32) -> Vec<u32> {
        match self.pending.get(&(peer, real)) {
            Some((new, old)) => vec![*old, *new],
            None => vec![self.told(peer, real)],
        }
    }

    fn forget(&mut self, peer: u16, real: u32) {
        for id in self.all(peer, real) {
            if id != real {
                self.back.remove(&(peer, id));
            }
        }
        self.current.remove(&(peer, real));
        self.pending.remove(&(peer, real));
    }
}

static BOOK: Mutex<Option<Book>> = Mutex::new(None);

fn with<T>(f: impl FnOnce(&mut Book) -> T) -> T {
    let mut guard = BOOK.lock().unwrap_or_else(|e| e.into_inner());
    f(guard.get_or_insert_with(Book::default))
}

/// Starts swapping the peer's copy of the vehicle `real`: `added` (its
/// event 43) goes to the peer under a new number, whereupon its client asks
/// for the vehicle's data (request 27) under it; `ropes` are the events of
/// the ropes, nets and sails that hang on it (184, 187, 191). `None` when a
/// swap of it is already under way.
pub fn begin_swap(peer: u16, real: u32, added: Event, ropes: &[Event]) -> Option<u32> {
    let Event::AddVehicle(mut add) = added else { return None };
    with(|b| {
        if b.pending.contains_key(&(peer, real)) {
            return None;
        }
        let new = FIRST_ALIAS + b.next;
        b.next = b.next.wrapping_add(1);
        let old = b.told(peer, real);
        add.vehicle_id = new;
        let item = Event::AddVehicle(add).to_item().ok()?;
        b.pending.insert((peer, real), (new, old));
        b.back.insert((peer, new), real);
        let mut begun = vec![item];
        ropes.iter().filter_map(|e| e.to_item().ok()).for_each(|e| translate(b, peer, e, &mut begun));
        b.begun.entry(peer).or_default().extend(begun);
        Some(new)
    })
}

/// The peer asked for the state of the vehicle it knows as `id`
/// (request 41: its copy has loaded). When that is the new copy of a swap,
/// the old copy is dropped after this tick's answer, and which vehicle it is
/// is returned.
pub fn loaded(peer: u16, id: u32) -> Option<u32> {
    with(|b| {
        let real = *b.back.get(&(peer, id))?;
        let (new, old) = *b.pending.get(&(peer, real))?;
        if new != id {
            return None;
        }
        b.pending.remove(&(peer, real));
        if old != real {
            b.back.remove(&(peer, old));
        }
        b.current.insert((peer, real), new);
        b.done.entry(peer).or_default().push((real, old));
        Some(real)
    })
}

/// The peer has left: its numbers go.
pub fn forget_peer(peer: u16) {
    with(|b| {
        b.current.retain(|(p, _), _| *p != peer);
        b.pending.retain(|(p, _), _| *p != peer);
        b.back.retain(|(p, _), _| *p != peer);
        b.begun.remove(&peer);
        b.done.remove(&peer);
        b.kept.remove(&peer);
    })
}

fn word(body: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(body.get(at..at + 4)?.try_into().ok()?))
}

fn put(body: &mut [u8], at: usize, value: u32) {
    if let Some(slot) = body.get_mut(at..at + 4) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

/// The vehicle numbers in an event the server makes. Every event is named
/// here, so that a new one does not compile before it is said which it has.
pub(crate) fn ids(event: &mut Event) -> Vec<&mut u32> {
    match event {
        Event::SetVehicleHopperLevel { vehicle_id, .. }
        | Event::RemoveVehicle { vehicle_id }
        | Event::SetInitialVehicleState { vehicle_id, .. }
        | Event::DeltaUpdateVehicleState { vehicle_id, .. }
        | Event::SyncVehiclePhysics { vehicle_id, .. }
        | Event::DestroyConnection { vehicle_id, .. }
        | Event::SetTrainConnectorState { vehicle_id, .. }
        | Event::PurchaseFuelFromVehicle { vehicle_id, .. }
        | Event::ComponentDrillRodConstraint { vehicle_id, .. }
        | Event::GenerateFish { vehicle_id, .. }
        | Event::SetVehicleBodyMotionState { vehicle_id, .. }
        | Event::SetDynamicMotionStateGroundedVehicle { vehicle_id, .. }
        | Event::UpdateDoorSealState { vehicle_id, .. }
        | Event::UpdateMagallState { vehicle_id, .. }
        | Event::UpdateTransponderLocator { vehicle_id, .. }
        | Event::SetVehicleTooltip { vehicle_id, .. } => vec![vehicle_id],
        Event::AddVehicle(add) => vec![&mut add.vehicle_id],
        Event::CreateConnection { vehicle_a, vehicle_b, .. }
        | Event::CreateRope { vehicle_a, vehicle_b, .. }
        | Event::SyncRope { vehicle_a, vehicle_b, .. } => vec![vehicle_a, vehicle_b],
        Event::DestroyRope { ends, .. } => ends.iter_mut().map(|c| &mut c.vehicle).collect(),
        Event::CreateNet { corners } | Event::CreateSail { corners, .. } | Event::SyncNet { corners, .. } | Event::SyncSail { corners, .. } => {
            corners.iter_mut().map(|c| &mut c.vehicle).collect()
        }
        Event::SetPeerTransform { parent_ids, .. } => vec![&mut parent_ids[0]],
        // The map's vehicles keep their own numbers; those in an object's
        // blob are `object_ids`; the ropes of `load_env_state` go to a
        // client that has no copies yet.
        Event::AddMapVehicle { .. } | Event::RemoveMapVehicle { .. } | Event::UpdateMapVehicle { .. } => Vec::new(),
        Event::SpawnPlayer { .. } | Event::AddObject { .. } | Event::SyncObjectPhysics { .. } | Event::LoadEnvState { .. } => Vec::new(),
        Event::ChatMessage { .. }
        | Event::VoiceMessage { .. }
        | Event::PlayerConnected { .. }
        | Event::PlayerDisconnected { .. }
        | Event::SetNetStats(_)
        | Event::NotifyReadyToSpawn
        | Event::SetSleep { .. }
        | Event::SetAnimationState { .. }
        | Event::LoadTreeStates { .. }
        | Event::LoadOilSpillStates { .. }
        | Event::InitialiseIslandPositions { .. }
        | Event::InitTile { .. }
        | Event::AddTile { .. }
        | Event::RemoveTile { .. }
        | Event::UpdateTileState { .. }
        | Event::InitialiseMapData { .. }
        | Event::RevealTile { .. }
        | Event::RemoveObject { .. }
        | Event::SetTimeOfDay { .. }
        | Event::SetGameDate { .. }
        | Event::SetTimeOfDayStepping { .. }
        | Event::SetWeatherParameters { .. }
        | Event::SetWeatherStepping { .. }
        | Event::UseWardrobe { .. }
        | Event::LeaveWardrobe { .. }
        | Event::SetCurrency { .. }
        | Event::RespawnCharacter { .. }
        | Event::KillCharacter { .. }
        | Event::SpawnFish { .. }
        | Event::SyncFish { .. }
        | Event::DespawnFish { .. }
        | Event::SyncMineralDeposit { .. }
        | Event::UpdateDrillRodConstraints { .. }
        | Event::RemoveDrillRodData { .. }
        | Event::TransponderLocatorPulse { .. }
        | Event::UpdateTree { .. }
        | Event::SyncTreeVelocity { .. }
        | Event::SpawnRogueWave(_)
        | Event::SetUnlockedResearch { .. }
        | Event::AddHudNotification { .. }
        | Event::GiveRewards { .. }
        | Event::AddLocalResearch { .. }
        | Event::RemoveLocalResearch { .. }
        | Event::UnlockResearch { .. }
        | Event::SetInventory { .. }
        | Event::SetDynamicMotionState { .. }
        | Event::SetWildlifeMotionState { .. }
        | Event::SyncCreativeMenuSettings(_)
        | Event::SetOceanWaveParams { .. }
        | Event::UpdateMapAddonZone { .. }
        | Event::SetWildlifeEnabled { .. }
        | Event::UpdateWorkbenchInventory { .. } => Vec::new(),
    }
}

/// The vehicle numbers in an object's blob: what a character sits in or
/// holds on to, the vehicle a bomb is on, the one a fire belongs to.
fn object_ids(object: &mut Object) -> Vec<&mut i32> {
    let mut out = vec![&mut object.fire_vehicle_parent_id];
    match &mut object.body {
        Body::Character { vitals, .. } | Body::Animal { vitals, .. } | Body::Creature { vitals, .. } => {
            let a = &mut vitals.attach;
            for place in [&mut a.vehicle_seat, &mut a.vehicle_ladder, &mut a.vehicle_handle_left, &mut a.vehicle_handle_right, &mut a.vehicle_scope] {
                out.push(&mut place.vehicle_id);
            }
        }
        Body::Bomb { bomb, .. } => out.push(&mut bomb.vehicle_id),
        _ => {}
    }
    out
}

/// An object's blob under the peer's numbers; `None` when none is in it.
fn object_told(b: &Book, peer: u16, blob: &[u8]) -> Option<Vec<u8>> {
    let mut object = Object::decode(blob)?;
    let mut changed = false;
    for id in object_ids(&mut object) {
        let told = b.seen(peer, *id as u32) as i32;
        changed |= told != *id;
        *id = told;
    }
    if !changed {
        return None;
    }
    object.encode().ok()
}

/// Event 80 of a character under the peer's numbers.
fn sync_told(b: &Book, peer: u16, data: &mut [u8]) -> bool {
    let mut changed = false;
    if data.len() == CHARACTER_SYNC {
        for at in ATTACHED {
            let Some(real) = word(data, at) else { continue };
            let told = b.seen(peer, real);
            changed |= told != real;
            put(data, at, told);
        }
    }
    changed
}

fn translate(b: &Book, peer: u16, item: PoolItem, out: &mut Vec<PoolItem>) {
    // Passed-on requests: the number at its place.
    if let Some(&(_, at)) = RAW_EVENTS.iter().find(|(t, _)| *t == item.type_id) {
        let mut item = item;
        if let Some(real) = word(&item.body, at) {
            let told = if TIES.contains(&item.type_id) { b.seen(peer, real) } else { b.told(peer, real) };
            put(&mut item.body, at, told);
        }
        out.push(item);
        return;
    }
    let mut item = item;
    match item.type_id {
        SET_POPUP => {
            let at = item.body.len().saturating_sub(8);
            if let Some(real) = word(&item.body, at) {
                put(&mut item.body, at, b.seen(peer, real));
            }
            out.push(item);
            return;
        }
        UPDATE_OBJECT => {
            if let Some(blob) = item.body.get(8..).and_then(|blob| object_told(b, peer, blob)) {
                item.body.splice(8.., blob);
            }
            out.push(item);
            return;
        }
        _ => {}
    }
    let Some(mut event) = Event::decode_body(item.type_id, &mut sw_proto::Reader::new(&item.body)) else {
        out.push(item);
        return;
    };
    let mut changed = false;
    match &mut event {
        // Gone: every copy the peer holds goes, and its numbers.
        Event::RemoveVehicle { vehicle_id } => {
            let real = *vehicle_id;
            for id in b.all(peer, real) {
                if let Ok(i) = (Event::RemoveVehicle { vehicle_id: id }).to_item() {
                    out.push(i);
                }
            }
            return;
        }
        Event::SpawnPlayer { data, .. } | Event::AddObject { data, .. } => {
            if let Some(blob) = object_told(b, peer, data) {
                *data = blob;
                changed = true;
            }
        }
        Event::SyncObjectPhysics { data, .. } => changed = sync_told(b, peer, data),
        _ => {}
    }
    let stands = matches!(event, Event::SetPeerTransform { .. } | Event::SetDynamicMotionStateGroundedVehicle { .. });
    for id in ids(&mut event) {
        let told = if stands { b.seen(peer, *id) } else { b.told(peer, *id) };
        if told != *id {
            *id = told;
            changed = true;
        }
    }
    if !changed {
        out.push(item);
        return;
    }
    match event.to_item() {
        Ok(i) => out.push(i),
        Err(_) => out.push(item),
    }
}

/// The peer's events of this tick as it is to be told them.
pub fn outgoing(peer: u16, items: Vec<PoolItem>) -> Vec<PoolItem> {
    #[cfg(test)]
    tests::all_known(&items);
    let out = with(|b| {
        if cfg!(test) || crate::sparse::scripts_near() > 0.0 {
            let kept = b.kept.entry(peer).or_default();
            items.iter().for_each(|item| kept.note(item));
        }
        let mut out = b.begun.remove(&peer).unwrap_or_default();
        if !b.has(peer) {
            out.extend(items);
            return out;
        }
        out.reserve(items.len());
        for item in items {
            let gone = if item.type_id == REMOVE_VEHICLE { word(&item.body, 0) } else { None };
            translate(b, peer, item, &mut out);
            if let Some(real) = gone {
                b.forget(peer, real);
            }
        }
        for (real, old) in b.done.remove(&peer).unwrap_or_default() {
            if b.current.contains_key(&(peer, real)) {
                let again = b.kept.get(&peer).map_or_else(Vec::new, |kept| kept.again(real));
                again.into_iter().for_each(|item| translate(b, peer, item, &mut out));
            }
            out.extend((Event::RemoveVehicle { vehicle_id: old }).to_item());
        }
        out
    });
    count_events(&out);
    #[cfg(test)]
    tap(|| (peer, Heard::Items(out.clone())));
    out
}

/// The peer's message 18 under its numbers. While a swap is under way the
/// old copy keeps moving too: the vehicle is told under both.
pub fn outgoing_stream(peer: u16, stream: TransformStream) -> TransformStream {
    let out = stream_for(peer, stream);
    #[cfg(test)]
    tap(|| (peer, Heard::Stream(out.clone())));
    out
}

fn stream_for(peer: u16, stream: TransformStream) -> TransformStream {
    with(|b| {
        if !b.has(peer) {
            return stream;
        }
        let vehicles = stream.vehicles.into_iter().flat_map(|v| {
            let ids = b.all(peer, v.vehicle_id);
            ids.into_iter().map(move |vehicle_id| VehicleMotion { vehicle_id, ..v.clone() })
        });
        TransformStream { tick: stream.tick, vehicles: vehicles.collect() }
    })
}

/// The peer's messages for the second queue: message 12 under its number.
pub fn outgoing_bulk(peer: u16, bulk: Vec<Message>) -> Vec<Message> {
    with(|b| {
        if !b.has(peer) {
            return bulk;
        }
        bulk.into_iter()
            .map(|m| match m {
                Message::SetVehicleData(mut data) => {
                    data.vehicle_id = b.told(peer, data.vehicle_id);
                    Message::SetVehicleData(data)
                }
                other => other,
            })
            .collect()
    })
}

/// A request from the peer with its numbers turned back into the server's.
pub fn request_to_real(peer: u16, request: Request) -> Request {
    with(|b| {
        if !b.back.keys().any(|(p, _)| *p == peer) {
            return request;
        }
        let real = |id: u32| b.back.get(&(peer, id)).copied().unwrap_or(id);
        match request {
            Request::GetVehicleData { vehicle_id } => Request::GetVehicleData { vehicle_id: real(vehicle_id) },
            Request::GetVehicleState { vehicle_id } => Request::GetVehicleState { vehicle_id: real(vehicle_id) },
            Request::SetAuthoritativeTransform { position, vec_28, mut parent_ids } => {
                if parent_ids[0] != 0 {
                    parent_ids[0] = real(parent_ids[0]);
                }
                Request::SetAuthoritativeTransform { position, vec_28, parent_ids }
            }
            Request::Other { type_id, mut body } => {
                if let Some(&(_, at)) = RAW_REQUESTS.iter().find(|(t, _)| *t == type_id) {
                    if let Some(id) = word(&body, at) {
                        put(&mut body, at, real(id));
                    }
                }
                Request::Other { type_id, body }
            }
            other => other,
        }
    })
}

/// Diagnostics: events sent to the players since the status line last took
/// them, by type: how many and how many bytes.
static SENT: Mutex<Option<HashMap<u32, (u64, u64)>>> = Mutex::new(None);

fn count_events(items: &[PoolItem]) {
    let mut guard = SENT.lock().unwrap_or_else(|e| e.into_inner());
    let sent = guard.get_or_insert_with(HashMap::new);
    for item in items {
        let e = sent.entry(item.type_id).or_insert((0, 0));
        e.0 += 1;
        e.1 += item.body.len() as u64;
    }
}

/// The ten event types sent most (by bytes) since the last call, for the
/// status line: "type xcount (KB)".
pub fn take_event_counts_line() -> String {
    let mut guard = SENT.lock().unwrap_or_else(|e| e.into_inner());
    let Some(sent) = guard.take() else { return String::new() };
    let mut all: Vec<(u32, (u64, u64))> = sent.into_iter().collect();
    all.sort_by_key(|(_, (_, bytes))| std::cmp::Reverse(*bytes));
    let top: Vec<String> = all.iter().take(10).map(|(t, (n, b))| format!("{t} x{n} ({} KB)", b / 1024)).collect();
    format!("; events sent: {}", top.join(", "))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::relay::{self, To};
    use sw_proto::object::{translation, Bomb, Item, VehicleAttachment, Vitals};
    use sw_proto::ropes::Corner;
    use sw_proto::world::{AddVehicle, BodyMotion};

    /// Raw events without a vehicle's number, or with one that is the map's
    /// own. A type that is neither here nor in [`RAW_EVENTS`] fails the
    /// first test that sends one ([`all_known`]).
    const WITHOUT: &[u32] = &[
        7, 13, 14, 16, 19, 21, 22, 23, 24, 33, 38, 39, 40, 41, 42, 59, 60, 61, 64, 74, 75, 76, 82, 84, 85, 86, 92, 94, 95, 101, 102, 103, 108, 109, 111, 112, 113, 114, 115,
        116, 117, 118, 119, 120, 136, 137, 139, 141, 143, 144, 146, 147, 154, 155, 156, 158, 159, 160, 162, 166, 167, 168, 170, 171, 174, 178, 179, 180, 182, 195,
    ];

    fn typed(type_id: u32) -> Option<Event> {
        Event::decode_body(type_id, &mut sw_proto::Reader::new(&[0; 512]))
    }

    /// Every test that sends events to a client asks this of them: that it
    /// has been said of their type which vehicles it names.
    pub(super) fn all_known(items: &[PoolItem]) {
        for item in items {
            let t = item.type_id;
            let raw = RAW_EVENTS.iter().any(|(r, _)| *r == t) || [SET_POPUP, UPDATE_OBJECT].contains(&t) || WITHOUT.contains(&t);
            assert!(raw || typed(t).is_some(), "event {t}: say in alias.rs where its vehicle is, or that it has none");
        }
    }

    const REAL: u32 = 0x00C0_FFEE;
    /// A vehicle the peer knows by the server's number.
    const OTHER: u32 = 0x0077_1234;

    /// A peer that knows [`REAL`] by another number, which is given back.
    fn swapped(peer: u16) -> u32 {
        forget_peer(peer);
        let new = begin_swap(peer, REAL, Event::AddVehicle(AddVehicle { vehicle_id: REAL, ..AddVehicle::default() }), &[]).unwrap();
        loaded(peer, new);
        // Its event 43 and the old copy's 44.
        assert_eq!(outgoing(peer, Vec::new()).iter().map(|i| i.type_id).collect::<Vec<_>>(), [43, 44]);
        new
    }

    /// `body` with one vehicle's number for another wherever it is.
    fn renamed(body: &[u8], from: u32, to: u32) -> Vec<u8> {
        let (from, to) = (from.to_le_bytes(), to.to_le_bytes());
        let mut out = body.to_vec();
        let mut at = 0;
        while at + 4 <= out.len() {
            if out[at..at + 4] == from {
                out[at..at + 4].copy_from_slice(&to);
                at += 4;
            } else {
                at += 1;
            }
        }
        out
    }

    fn sent(peer: u16, item: PoolItem) -> PoolItem {
        let mut out = outgoing(peer, vec![item]);
        assert_eq!(out.len(), 1);
        out.remove(0)
    }

    /// One of every event the server makes that names a vehicle, each of
    /// its vehicles [`REAL`].
    fn made() -> Vec<Event> {
        let (vehicle_id, body_id, voxel) = (REAL, 5, [1, 2, 3]);
        let corner = Corner { vehicle: REAL, body: 5, voxel };
        let attached = VehicleAttachment { vehicle_id: REAL as i32, body_index: 5, voxel_position: voxel, is_attached: true };
        let mut vitals = Vitals::default();
        let a = &mut vitals.attach;
        for place in [&mut a.vehicle_seat, &mut a.vehicle_ladder, &mut a.vehicle_handle_left, &mut a.vehicle_handle_right, &mut a.vehicle_scope] {
            *place = attached;
        }
        let at = translation([1.0, 2.0, 3.0]);
        let mut person = Object::new_player(7, 2, 42, b"Ann", [1.0, 2.0, 3.0], true);
        if let Body::Character { vitals: of, .. } = &mut person.body {
            *of = vitals;
        }
        let bomb = Bomb { vehicle_id: REAL as i32, body_id: 5, unique_id: 1, body_offset: [0.0; 3], component: true, component_voxel: voxel };
        let bomb = Object::new(8, Body::Bomb { item: Item::EMPTY, bomb }, at);
        let mut fire = Object::new(9, Body::Other(58), at);
        fire.fire_vehicle_parent_id = REAL as i32;
        let [person, bomb, fire] = [person, bomb, fire].map(|o| o.encode().unwrap());
        // Health, the attach state, three bodies.
        let sync = [&100.0f32.to_le_bytes()[..], &vitals.attach.bytes(), &[0; 3 * 64]].concat();
        vec![
            Event::SetVehicleHopperLevel { word_10: 0, vehicle_id, body_index: 5, voxel, level: 1.0, item_kind: 2 },
            Event::AddVehicle(AddVehicle { vehicle_id, ..AddVehicle::default() }),
            Event::SetInitialVehicleState { vehicle_id, delta: vec![1, 2] },
            Event::DeltaUpdateVehicleState { vehicle_id, delta: vec![1, 2] },
            Event::SyncVehiclePhysics { vehicle_id, data: vec![1, 2] },
            Event::CreateConnection { vehicle_a: REAL, voxel_a: voxel, vehicle_b: REAL, voxel_b: voxel },
            Event::DestroyConnection { vehicle_id, voxel },
            Event::SetTrainConnectorState { vehicle_id, voxel, position: [1.0; 3], axis: [1.0; 3], attached: true },
            Event::PurchaseFuelFromVehicle { vehicle_id, body_index: 5, compartment: 1, amount: 1.0, price: 2, fluid: 1, position: [1.0; 3] },
            Event::ComponentDrillRodConstraint { kind: 1, rod_id: 2, vehicle_id, body_id, voxel, flip: false },
            Event::GenerateFish { peer_id: 1, vehicle_id, body_id, voxel, kind: 3 },
            Event::SetVehicleBodyMotionState { vehicle_id, due_tick: 9, bodies: vec![BodyMotion::Unchanged { kind: 0 }] },
            Event::SetDynamicMotionStateGroundedVehicle { object_id: 7, tick: 9, position: [1.0; 3], rotation: [0.0, 0.0, 0.0, 1.0], vehicle_id, body_id, local: [1.0; 3] },
            Event::UpdateDoorSealState { door: 3, vehicle_id, body_id, welded: true, open: false },
            Event::UpdateMagallState { voxel, vehicle_id, body_id, attached: true, force: 4 },
            Event::UpdateTransponderLocator { voxel, vehicle_id, body_id },
            Event::SetVehicleTooltip { vehicle_id, text: b"a boat".to_vec() },
            Event::CreateRope { vehicle_a: REAL, body_a: 5, voxel_a: voxel, vehicle_b: REAL, body_b: 6, voxel_b: voxel, kind: 1, flags: [true; 4] },
            Event::SyncRope { vehicle_a: REAL, body_a: 5, voxel_a: voxel, vehicle_b: REAL, body_b: 6, voxel_b: voxel, length: 4.0 },
            Event::DestroyRope { ends: [corner; 2], destroy: true },
            Event::CreateNet { corners: [corner; 4] },
            Event::CreateSail { corners: [corner; 4], color: [1, 2, 3, 4] },
            Event::SyncNet { corners: [corner; 4], lengths: [1.0; 4] },
            Event::SyncSail { corners: [corner; 4], lengths: [1.0; 4] },
            Event::SetPeerTransform { peer_id: 2, position: [1.0; 3], parent_ids: [REAL, 0] },
            Event::SpawnPlayer { peer_id: 2, object_id: 7, data: person.clone() },
            Event::AddObject { object_id: 7, data: person },
            Event::AddObject { object_id: 8, data: bomb },
            Event::AddObject { object_id: 9, data: fire },
            Event::SyncObjectPhysics { object_id: 7, data: sync },
        ]
    }

    /// What a client is told once of a vehicle it is told again for its new
    /// copy, under the new number: the ropes behind the event 43, the rest
    /// when the copy has loaded and before the old one goes.
    #[test]
    fn what_is_told_once_is_told_again_for_a_new_copy() {
        let peer = 61_004;
        forget_peer(peer);
        let item = |type_id, body: Vec<u8>| PoolItem { type_id, body };
        // Two marks of one ui id, only one of them on the vehicle.
        let mark = |vehicle: u32, ui: u32| item(ADD_MAP_OBJECT, [&[0; 56][..], &vehicle.to_le_bytes(), &[0; 12], &ui.to_le_bytes(), &[1; 4]].concat());
        let popup = |vehicle: u32, ui: u32| item(SET_POPUP, [&[0; 24][..], &ui.to_le_bytes(), &vehicle.to_le_bytes(), &[0; 4]].concat());
        let team = |vehicle: u32| item(SET_VEHICLE_TEAM, [vehicle, 3].map(u32::to_le_bytes).concat());
        let off = |type_id, ui: u32| item(type_id, ui.to_le_bytes().to_vec());
        let once = vec![
            mark(REAL, 5), mark(0, 5), mark(OTHER, 6), mark(REAL, 7), off(REMOVE_MAP_OBJECT, 7),
            popup(REAL, 5), popup(OTHER, 6), popup(REAL, 7), off(REMOVE_POPUP, 7), popup(REAL, 8), popup(0, 8),
            team(REAL), team(OTHER),
        ];
        assert_eq!(outgoing(peer, once.clone()), once);

        let ropes: Vec<Event> = made().into_iter().filter(|e| matches!(e, Event::CreateRope { .. } | Event::CreateNet { .. } | Event::CreateSail { .. })).collect();
        let added = Event::AddVehicle(AddVehicle { vehicle_id: REAL, ..AddVehicle::default() });
        let new = begin_swap(peer, REAL, added.clone(), &ropes).unwrap();
        // The tick's own events come behind that which makes the new number
        // known; a seat, a mark and a popup stay with the copy that is seen.
        let sits = item(20, [&[0; 6][..], &REAL.to_le_bytes(), &[0; 16]].concat());
        let state = Event::SetInitialVehicleState { vehicle_id: REAL, delta: vec![1, 2] }.to_item().unwrap();
        let told = outgoing(peer, vec![state.clone(), sits.clone(), popup(REAL, 9)]);
        let expected = std::iter::once(&added).chain(&ropes).map(|e| e.to_item().unwrap()).chain([state]);
        let mut expected: Vec<PoolItem> = expected.map(|i| item(i.type_id, renamed(&i.body, REAL, new))).collect();
        expected.extend([sits, popup(REAL, 9)]);
        assert_eq!(told, expected);

        assert_eq!((loaded(peer, REAL), loaded(peer, new), loaded(peer, new)), (None, Some(REAL), None));
        // What is taken off in the same tick is not brought back.
        let gone = Event::RemoveVehicle { vehicle_id: REAL }.to_item().unwrap();
        let expected = vec![off(REMOVE_POPUP, 9), off(REMOVE_MAP_OBJECT, 5), mark(new, 5), mark(0, 5), popup(new, 5), team(new), gone];
        assert_eq!(outgoing(peer, vec![off(REMOVE_POPUP, 9)]), expected);
        forget_peer(peer);
    }

    /// A vehicle that goes and comes back in one tick is known by the
    /// server's number again.
    #[test]
    fn a_vehicle_let_go_and_loaded_again_in_one_tick_has_its_own_number() {
        let peer = 61_005;
        let new = swapped(peer);
        let gone = |vehicle_id| Event::RemoveVehicle { vehicle_id }.to_item().unwrap();
        let added = Event::AddVehicle(AddVehicle { vehicle_id: REAL, ..AddVehicle::default() }).to_item().unwrap();
        assert_eq!(outgoing(peer, vec![gone(REAL), added.clone()]), [gone(new), added]);
        forget_peer(peer);
    }

    /// Every event that names a vehicle goes to a peer under the number the
    /// peer has for it, all else in it as it was, and to another peer as it
    /// is; the vehicle's going away takes every copy.
    #[test]
    fn every_event_names_a_vehicle_by_the_peers_own_number() {
        let (peer, stranger) = (61_001, 61_002);
        let new = swapped(peer);
        let made = made();
        for t in 0..=255 {
            let named = typed(t).is_some_and(|mut e| !ids(&mut e).is_empty());
            assert!(!named || t == 44 || made.iter().any(|e| e.type_id() == t), "event {t} names a vehicle and is not walked here");
        }
        let mut items: Vec<PoolItem> = made.iter().map(|e| e.to_item().unwrap()).collect();
        for &(type_id, at) in RAW_EVENTS {
            assert!(!WITHOUT.contains(&type_id) && typed(type_id).is_none(), "event {type_id}");
            let mut body = vec![0u8; at + 20];
            put(&mut body, at, REAL);
            items.push(PoolItem { type_id, body });
        }
        // Two texts, then the vehicle and the object it hangs on.
        items.push(PoolItem { type_id: SET_POPUP, body: [&[2, 0, b'h', b'i'][..], &[9; 30], &REAL.to_le_bytes(), &[0; 4]].concat() });
        let Some(Event::AddObject { data, .. }) = made.iter().find(|e| matches!(e, Event::AddObject { .. })) else { unreachable!() };
        items.push(PoolItem { type_id: UPDATE_OBJECT, body: [&7u32.to_le_bytes()[..], &(data.len() as u32).to_le_bytes(), data].concat() });
        for item in items {
            let told = renamed(&item.body, REAL, new);
            assert_ne!(told, item.body, "event {} has no vehicle in this test", item.type_id);
            assert_eq!(sent(peer, item.clone()).body, told, "event {}", item.type_id);
            assert_eq!(sent(stranger, item.clone()), item);
            let other = PoolItem { type_id: item.type_id, body: renamed(&item.body, REAL, OTHER) };
            assert_eq!(sent(peer, other.clone()), other);
        }
        let gone = sent(peer, Event::RemoveVehicle { vehicle_id: REAL }.to_item().unwrap());
        assert_eq!(gone, Event::RemoveVehicle { vehicle_id: new }.to_item().unwrap());
        let again = Event::RemoveVehicle { vehicle_id: REAL }.to_item().unwrap();
        assert_eq!(sent(peer, again.clone()), again, "its number is forgotten");
        forget_peer(peer);
    }

    /// Requests come in under the peer's numbers and mean the server's; what
    /// is only passed on goes back out to that peer as it was sent.
    #[test]
    fn every_request_that_names_a_vehicle_means_the_servers() {
        let peer = 61_003;
        let new = swapped(peer);
        let none = [1, 5, 6, 8, 13, 15, 18, 19, 20, 24, 39, 45, 56, 57, 66, 68, 76, 80, 81, 82, 94, 98, 100, 101, 102, 108, 110];
        for (request, event, ..) in relay::RELAYS {
            let named = RAW_REQUESTS.iter().any(|(r, _)| r == request);
            assert!(named != none.contains(request), "request {request}: say whether it names a vehicle");
            assert_eq!(named, RAW_EVENTS.iter().any(|(e, _)| e == event), "request {request} and its event {event}");
        }
        for &(type_id, at) in RAW_REQUESTS {
            let mut body = vec![0u8; at + 60];
            put(&mut body, at, new);
            let real = request_to_real(peer, Request::Other { type_id, body: body.clone() });
            assert_eq!(real, Request::Other { type_id, body: renamed(&body, new, REAL) });
            let Request::Other { body: real, .. } = real else { unreachable!() };
            if let Some((item, To::All | To::Others)) = relay::event(type_id, peer, Some(7), &real) {
                assert_eq!(sent(peer, item).body, relay::event(type_id, peer, Some(7), &body).unwrap().0.body, "request {type_id}");
            }
        }
        for (told, real) in [(new, REAL), (OTHER, OTHER)] {
            assert_eq!(request_to_real(peer, Request::GetVehicleData { vehicle_id: told }), Request::GetVehicleData { vehicle_id: real });
            assert_eq!(request_to_real(peer, Request::GetVehicleState { vehicle_id: told }), Request::GetVehicleState { vehicle_id: real });
            let stand = |id| Request::SetAuthoritativeTransform { position: [1.0; 3], vec_28: [1.0; 3], parent_ids: [id, 0] };
            assert_eq!(request_to_real(peer, stand(told)), stand(real));
        }
        forget_peer(peer);
    }
}

/// How many things each list has, for the long run.
#[cfg(test)]
pub(crate) fn sizes() -> Vec<(&'static str, usize)> {
    with(|b| vec![("alias.current", b.current.len()), ("alias.pending", b.pending.len()), ("alias.back", b.back.len()), ("alias.begun", b.begun.len()), ("alias.done", b.done.len()), ("alias.kept", b.kept.len())])
}

#[cfg(test)]
pub(crate) fn told_as(peer: u16, real: u32) -> Vec<u32> {
    with(|b| b.all(peer, real))
}

/// What the peers are told, for the long run's players: raw events do not
/// say their length, so they cannot be read back out of a packet.
#[cfg(test)]
pub(crate) enum Heard {
    Items(Vec<PoolItem>),
    Stream(TransformStream),
}
#[cfg(test)]
pub(crate) static TAP: Mutex<Option<Vec<(u16, Heard)>>> = Mutex::new(None);
#[cfg(test)]
fn tap(what: impl FnOnce() -> (u16, Heard)) {
    if let Some(list) = TAP.lock().unwrap_or_else(|e| e.into_inner()).as_mut() {
        list.push(what());
    }
}
