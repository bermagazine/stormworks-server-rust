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
//! The map's vehicles (events 55 - 57, request 89) keep their own numbers.

use std::collections::HashMap;
use std::sync::Mutex;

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
];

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
    (83, 0),
    (84, 0),
    (85, 0),
    (86, 0),
    (91, 0),
    (92, 0),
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
    /// Events for a peer that go as they are, after its translated ones.
    raw: HashMap<u16, Vec<PoolItem>>,
    next: u32,
}

impl Book {
    fn has(&self, peer: u16) -> bool {
        self.current.keys().any(|(p, _)| *p == peer) || self.pending.keys().any(|(p, _)| *p == peer)
    }

    /// The number the peer is to be told for the vehicle `real`.
    fn told(&self, peer: u16, real: u32) -> u32 {
        if let Some((new, _)) = self.pending.get(&(peer, real)) {
            return *new;
        }
        self.current.get(&(peer, real)).copied().unwrap_or(real)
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
/// for the vehicle's data (request 27) under it. `None` when a swap of it is
/// already under way.
pub fn begin_swap(peer: u16, real: u32, added: Event) -> Option<u32> {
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
        b.raw.entry(peer).or_default().push(item);
        Some(new)
    })
}

/// The peer asked for the state of the vehicle it knows as `id`
/// (request 41: its copy has loaded). When that is the new copy of a swap,
/// the old copy is dropped after this tick's answer.
pub fn loaded(peer: u16, id: u32) {
    with(|b| {
        let Some(&real) = b.back.get(&(peer, id)) else { return };
        let Some(&(new, old)) = b.pending.get(&(peer, real)) else { return };
        if new != id {
            return;
        }
        b.pending.remove(&(peer, real));
        if old != real {
            b.back.remove(&(peer, old));
        }
        b.current.insert((peer, real), new);
        if let Ok(item) = (Event::RemoveVehicle { vehicle_id: old }).to_item() {
            b.raw.entry(peer).or_default().push(item);
        }
        crate::log_info!("scripts near: peer {peer} swapped vehicle {real} without a gap (copy {old} -> {new})");
    })
}

/// The peer has left: its numbers go.
pub fn forget_peer(peer: u16) {
    with(|b| {
        b.current.retain(|(p, _), _| *p != peer);
        b.pending.retain(|(p, _), _| *p != peer);
        b.back.retain(|(p, _), _| *p != peer);
        b.raw.remove(&peer);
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

/// The vehicle numbers in an event the server makes.
fn ids(event: &mut Event) -> Vec<&mut u32> {
    match event {
        Event::SetVehicleHopperLevel { vehicle_id, .. }
        | Event::SetInitialVehicleState { vehicle_id, .. }
        | Event::DeltaUpdateVehicleState { vehicle_id, .. }
        | Event::SyncVehiclePhysics { vehicle_id, .. }
        | Event::DestroyConnection { vehicle_id, .. }
        | Event::SetTrainConnectorState { vehicle_id, .. }
        | Event::ComponentDrillRodConstraint { vehicle_id, .. }
        | Event::GenerateFish { vehicle_id, .. }
        | Event::SetDynamicMotionStateGroundedVehicle { vehicle_id, .. }
        | Event::UpdateDoorSealState { vehicle_id, .. }
        | Event::UpdateMagallState { vehicle_id, .. }
        | Event::SetVehicleTooltip { vehicle_id, .. } => vec![vehicle_id],
        Event::AddVehicle(add) => vec![&mut add.vehicle_id],
        Event::CreateConnection { vehicle_a, vehicle_b, .. }
        | Event::CreateRope { vehicle_a, vehicle_b, .. }
        | Event::SyncRope { vehicle_a, vehicle_b, .. } => vec![vehicle_a, vehicle_b],
        Event::UpdateTransponderLocator { vehicle_id, .. } => vec![vehicle_id],
        Event::DestroyRope { ends, .. } => ends.iter_mut().map(|c| &mut c.vehicle).collect(),
        Event::CreateNet { corners } | Event::CreateSail { corners, .. } | Event::SyncNet { corners, .. } | Event::SyncSail { corners, .. } => {
            corners.iter_mut().map(|c| &mut c.vehicle).collect()
        }
        Event::SetPeerTransform { parent_ids, .. } if parent_ids[0] != 0 => vec![&mut parent_ids[0]],
        _ => Vec::new(),
    }
}

fn translate(b: &Book, peer: u16, item: PoolItem, out: &mut Vec<PoolItem>) {
    // Passed-on requests: the number at its place.
    if let Some(&(_, at)) = RAW_EVENTS.iter().find(|(t, _)| *t == item.type_id) {
        let mut item = item;
        if let Some(real) = word(&item.body, at) {
            put(&mut item.body, at, b.told(peer, real));
        }
        out.push(item);
        return;
    }
    let Some(mut event) = Event::decode_body(item.type_id, &mut sw_proto::Reader::new(&item.body)) else {
        out.push(item);
        return;
    };
    match &event {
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
        _ => {}
    }
    let mut changed = false;
    for id in ids(&mut event) {
        let told = b.told(peer, *id);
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

/// The peer's events of this tick as it is to be told them, then the ones
/// that go as they are.
pub fn outgoing(peer: u16, items: Vec<PoolItem>) -> Vec<PoolItem> {
    let removed: Vec<u32>;
    let result = with(|b| {
        let raw = b.raw.remove(&peer).unwrap_or_default();
        if !b.has(peer) {
            let mut items = items;
            items.extend(raw);
            return (items, Vec::new());
        }
        let mut out = Vec::with_capacity(items.len() + raw.len());
        let mut gone = Vec::new();
        for item in items {
            if item.type_id == 44 {
                if let Some(real) = word(&item.body, 0) {
                    gone.push(real);
                }
            }
            translate(b, peer, item, &mut out);
        }
        out.extend(raw);
        (out, gone)
    });
    let (out, gone) = result;
    removed = gone;
    if !removed.is_empty() {
        with(|b| {
            for real in removed {
                b.forget(peer, real);
            }
        });
    }
    count_events(&out);
    out
}

/// The peer's message 18 under its numbers. While a swap is under way the
/// old copy keeps moving too: the vehicle is told under both.
pub fn outgoing_stream(peer: u16, stream: TransformStream) -> TransformStream {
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
