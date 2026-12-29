//! Days of the whole server in hours: `Server` as `main` starts it, on a
//! link in memory, with scripted players that join, walk, fly, drive,
//! spawn, shoot, crash, leave and come back, as fast as the ticks go. Each
//! player keeps what a client would (the vehicles, objects and tiles it was
//! given) and says when it is told of a thing it does not have, or keeps one
//! the server no longer has.
//!
//! ```text
//! SW_GAME_ROM=<rom> SW_LONG_TICKS=225000 [SW_LONG_SEED=1] [SW_LONG_PLAYERS=6]
//!   [SW_LONG_OPTS="guard,near=100,draw=15,fast=0.25,live,logic=4,physics=4,free,nohttp"]
//!   [SW_LONG_SET="vehicle_damage=true physics_timestep=60 ..."] [SW_LONG_ADDONS=stock|none|a,b]
//!   [SW_LONG_WORLD=<recording>] [SW_LONG_SAVE=<folder>] [SW_LONG_EVERY=3750]
//!   [SW_LONG_BUILDS=<xml or recording>;..] [SW_LONG_STAY=1] [SW_LONG_CALM=1] [SW_LONG_DO=spawn,sit,..]
//!   [SW_LONG_CHURN=1: only put vehicles down and take them away]
//!   [SW_LONG_THROWN=1: tells what goes over 100 m in a tick]
//!     <test program> session::long_run::days_of_running --exact --ignored --nocapture
//! ```

use super::*;
use crate::handshake::tests::{good_handshake, AnyTicket};
use crate::server::Server;
use std::collections::{BTreeMap, HashMap as Map, HashSet as Set};
use std::time::{Duration, Instant};
use sw_net::memory::MemoryLink;
use crate::soak::{alone, doing, idle, live, longer, number, os, var, watch, Rng};
use sw_net::{control, CONTROL_CHANNEL};
use sw_proto::{ClientRequest, Requests};

fn bytes(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}
fn place(at: [f64; 3]) -> Vec<u8> {
    at.iter().flat_map(|v| v.to_le_bytes()).collect()
}
fn floats(v: &[f32]) -> Vec<u8> {
    v.iter().flat_map(|v| v.to_le_bytes()).collect()
}
fn other(type_id: u32, body: Vec<u8>) -> Request {
    Request::Other { type_id, body }
}
fn matrix(at: [f64; 3]) -> Vec<u8> {
    let mut m = [0.0f64; 16];
    (m[0], m[5], m[10], m[15]) = (1.0, 1.0, 1.0, 1.0);
    m[12..15].copy_from_slice(&at);
    m.iter().flat_map(|v| v.to_le_bytes()).collect()
}
/// An item as it travels: 22 bytes.
fn item(id: u32, charge: f32, uses: u32, on: bool) -> Vec<u8> {
    [&bytes(&[id])[..], &floats(&[charge]), &bytes(&[uses]), &[u8::from(on), 255, 255, 255, 255], &bytes(&[0]), &[0]].concat()
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Phase {
    Away(u64),
    Joining(u64),
    Loading(u64),
    Playing(u64),
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Doing {
    Stand,
    Walk([f64; 3]),
    Fly([f64; 3], f64),
    Drive { vehicle: u32, keys: u64 },
}

#[derive(Default, Clone)]
struct Copy_ {
    since: u64,
    /// Where message 18 last put it.
    at: Option<[f64; 3]>,
    told: u64,
    data: bool,
    state: bool,
}

struct Bot {
    account: u64,
    phase: Phase,
    peer: u16,
    character: u32,
    at: [f64; 3],
    doing: Doing,
    until: u64,
    recv: [sw_net::frame::Reassembler; sw_net::DATA_CHANNELS],
    vehicles: Map<u32, Copy_>,
    /// When the copies it no longer has went.
    gone: Map<u32, u64>,
    /// Each with its type and when it came.
    objects: Map<u32, (u32, u64)>,
    objects_gone: Map<u32, u64>,
    /// Where event 129 or 130 last put one of them.
    objects_at: Map<u32, [f64; 3]>,
    /// The vehicle each character sits in, as it knows.
    seats: Map<u32, u32>,
    kinds: Map<u32, u32>,
    people: Set<u16>,
    tiles: Set<(i32, i32)>,
    map: Set<u32>,
    asks: Vec<(u64, Request)>,
    sent: u64,
    joined: u64,
    /// What it had amiss at the last look, for what stays amiss.
    amiss: Set<String>,
    quiet: bool,
}

impl Bot {
    fn new(k: u64) -> Bot {
        Bot {
            account: 76_561_198_000_000_000 + k,
            phase: Phase::Away(k * 40),
            peer: 0,
            character: 0,
            at: [0.0; 3],
            doing: Doing::Stand,
            until: 0,
            recv: Default::default(),
            vehicles: Map::new(),
            gone: Map::new(),
            objects: Map::new(),
            objects_gone: Map::new(),
            objects_at: Map::new(),
            seats: Map::new(),
            kinds: Map::new(),
            people: Set::new(),
            tiles: Set::new(),
            map: Set::new(),
            asks: Vec::new(),
            sent: 0,
            joined: 0,
            amiss: Set::new(),
            quiet: false,
        }
    }
    fn forget(&mut self) {
        let fresh = Bot::new(0);
        *self = Bot { account: self.account, phase: self.phase, sent: self.sent, at: self.at, ..fresh };
    }
}

/// What was wrong, how often, and the first of it.
#[derive(Default)]
struct Wrongs(BTreeMap<String, (u64, String)>);
impl Wrongs {
    fn note(&mut self, what: String, first: impl FnOnce() -> String) {
        self.0.entry(what).or_insert_with(|| (0, first())).0 += 1;
    }
}

fn word(body: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(body.get(at..at + 4)?.try_into().ok()?))
}

impl Bot {
    fn has(&self, id: u32) -> bool {
        self.vehicles.contains_key(&id)
    }

    /// Its message 18.
    fn moved(&mut self, stream: &sw_proto::TransformStream, t: u64, wrongs: &mut Wrongs) {
        for v in &stream.vehicles {
            if v.place.1.iter().any(|p| !p.is_finite()) || v.place.0.iter().any(|p| !p.is_finite()) {
                wrongs.note(format!("message 18 with {NO_NUMBER}"), || format!("t {t} vehicle {}", v.vehicle_id));
            }
            if let Some(c) = self.vehicles.get_mut(&v.vehicle_id) {
                (c.at, c.told) = (Some(v.place.1), t);
            } else {
                let gone = self.gone.get(&v.vehicle_id).copied();
                let how = match gone {
                    Some(at) if at == t => "gone this tick",
                    Some(_) => "gone",
                    None => "never had",
                };
                wrongs.note(format!("message 18 of a vehicle {how}"), || format!("t {t} peer {} vehicle {:#x} gone at {gone:?}", self.peer, v.vehicle_id));
            }
        }
    }

    /// The seat a character's object says it sits in.
    fn sees_seat(&mut self, id: u32, data: &[u8]) {
        let seat = Object::decode(data).and_then(|mut o| crate::session::streamer::vitals_mut(&mut o).map(|v| v.attach.vehicle_seat));
        match seat.filter(|s| s.is_attached) {
            Some(seat) => drop(self.seats.insert(id, seat.vehicle_id as u32)),
            None => drop(self.seats.remove(&id)),
        }
    }

    /// One event of its update, as a client takes it.
    fn hear(&mut self, item: &PoolItem, t: u64, wrongs: &mut Wrongs, shapes: &mut Map<u32, (u64, u64)>) {
        let e = shapes.entry(item.type_id).or_default();
        *e = (e.0 + 1, e.1 + item.body.len() as u64);
        let mut named: Vec<u32> = Vec::new();
        if let Some(&(_, at)) = crate::alias::RAW_EVENTS.iter().find(|(k, _)| *k == item.type_id) {
            named.extend(word(&item.body, at));
            if item.type_id == 20 {
                if let (Some(character), Some(vehicle)) = (word(&item.body, 0), word(&item.body, at)) {
                    self.seats.insert(character, vehicle);
                }
            }
        } else if item.type_id == 142 {
            named.extend(word(&item.body, item.body.len().saturating_sub(8)));
        } else if let Some(mut event) = Event::decode_body(item.type_id, &mut sw_proto::Reader::new(&item.body)) {
            match &event {
                Event::AddVehicle(add) => {
                    if self.vehicles.contains_key(&add.vehicle_id) {
                        wrongs.note("add_vehicle of one it has".into(), || format!("t {t} peer {} vehicle {}", self.peer, add.vehicle_id));
                    }
                    self.gone.remove(&add.vehicle_id);
                    self.vehicles.insert(add.vehicle_id, Copy_ { since: t, ..Default::default() });
                    self.asks.push((t + 1, Request::GetVehicleData { vehicle_id: add.vehicle_id }));
                    return;
                }
                Event::RemoveVehicle { vehicle_id } => {
                    if self.vehicles.remove(vehicle_id).is_none() {
                        wrongs.note("remove_vehicle of one it has not".into(), || format!("t {t} peer {} vehicle {vehicle_id}", self.peer));
                    }
                    self.gone.insert(*vehicle_id, t);
                    return;
                }
                Event::SetInitialVehicleState { vehicle_id, .. } => {
                    if let Some(c) = self.vehicles.get_mut(vehicle_id) {
                        c.state = true;
                    }
                }
                Event::DeltaUpdateVehicleState { vehicle_id, .. } => {
                    if self.vehicles.get(vehicle_id).is_some_and(|c| !c.state) {
                        wrongs.note("state change before the state".into(), || format!("t {t} peer {} vehicle {vehicle_id}", self.peer));
                    }
                }
                Event::AddObject { object_id, data } => {
                    let kind = Object::decode(data).map_or(999, |o| o.kind());
                    self.objects_at.extend(Object::decode(data).map(|o| (*object_id, o.position())));
                    self.sees_seat(*object_id, data);
                    self.objects.insert(*object_id, (kind, t));
                    self.kinds.insert(*object_id, kind);
                    self.objects_gone.remove(object_id);
                }
                Event::SpawnPlayer { peer_id, object_id, data } => {
                    self.objects.insert(*object_id, (1, t));
                    self.sees_seat(*object_id, data);
                    self.people.insert(*peer_id);
                    if *peer_id == self.peer {
                        self.character = *object_id;
                    }
                }
                Event::RemoveObject { object_id } => {
                    if self.objects.remove(object_id).is_none() {
                        wrongs.note("remove_object of one it has not".into(), || format!("t {t} peer {} object {object_id}, gone at {:?}", self.peer, self.objects_gone.get(object_id)));
                    }
                    self.objects_gone.insert(*object_id, t);
                }
                Event::SyncObjectPhysics { object_id, data } if data.len() == 316 && self.objects.contains_key(object_id) => {
                    if data[34] != 0 {
                        self.seats.insert(*object_id, word(data, 14).unwrap());
                    } else {
                        self.seats.remove(object_id);
                    }
                }
                Event::SetDynamicMotionState { object_id, position, .. } | Event::SetDynamicMotionStateGroundedVehicle { object_id, position, .. } if self.objects.contains_key(object_id) => {
                    self.objects_at.insert(*object_id, *position);
                }
                Event::SyncObjectPhysics { object_id, .. } | Event::SetDynamicMotionState { object_id, .. } | Event::SetDynamicMotionStateGroundedVehicle { object_id, .. } => {
                    if !self.objects.contains_key(object_id) {
                        let how = if self.objects_gone.contains_key(object_id) { "gone" } else { "never had" };
                        wrongs.note(format!("event {} of an object {how}, type {:?}", item.type_id, self.kinds.get(object_id)), || format!("t {t} peer {} object {object_id} gone at {:?}", self.peer, self.objects_gone.get(object_id)));
                    }
                }
                Event::AddTile { x, y, .. } => {
                    self.tiles.insert((*x, *y));
                    self.asks.push((t + 2, Request::UpdateTileState { x: *x, y: *y }));
                }
                Event::RemoveTile { x, y, .. } => {
                    self.tiles.remove(&(*x, *y));
                }
                Event::AddMapVehicle { .. } => {
                    self.map.extend(word(&item.body, 0));
                }
                Event::RemoveMapVehicle { vehicle_id } => {
                    if !self.map.remove(vehicle_id) {
                        wrongs.note("remove_map_vehicle of one it has not".into(), || format!("t {t} peer {} vehicle {vehicle_id}", self.peer));
                    }
                }
                Event::PlayerDisconnected { peer_id } => {
                    self.people.remove(peer_id);
                }
                _ => {}
            }
            named.extend(crate::alias::ids(&mut event).into_iter().map(|id| *id));
        } else if item.type_id == 155 {
            // A grenade that goes off: a client's copy deletes itself.
            if let Some(id) = word(&item.body, 0) {
                self.objects.remove(&id);
                self.objects_gone.insert(id, t);
            }
        } else if item.type_id == 85 {
            // teleport_player: peer, place.
            if item.body.get(..2) == Some(&self.peer.to_le_bytes()[..]) && item.body.len() >= 26 {
                let at: [f64; 3] = std::array::from_fn(|k| f64::from_le_bytes(item.body[2 + k * 8..10 + k * 8].try_into().unwrap()));
                self.at = at;
                self.doing = Doing::Stand;
            }
        }
        for id in named.into_iter().filter(|id| *id != 0 && *id != u32::MAX) {
            if !self.has(id) {
                let how = match self.gone.get(&id) {
                    Some(at) if *at == t => "gone this tick".to_owned(),
                    Some(_) => "gone".to_owned(),
                    None if id >= 0x4000_0000 => "of an alias never had".to_owned(),
                    None => "never had".to_owned(),
                };
                wrongs.note(format!("event {} names a vehicle {how}", item.type_id), || {
                    format!("t {t} peer {} (in since {}) vehicle {id:#x} gone at {:?}, body {}", self.peer, self.joined, self.gone.get(&id), hex(&item.body, 40))
                });
            }
        }
    }
}

fn stock(rom: &std::path::Path) -> Vec<String> {
    let mut all: Vec<String> = std::fs::read_dir(rom.join("data/missions")).unwrap().flatten().map(|d| d.path().to_string_lossy().into_owned()).collect();
    all.sort();
    all
}

/// A line of the log without its numbers.
fn kind_of(line: &str) -> String {
    let mut out = String::new();
    let mut digits = false;
    for c in line.chars().take(260) {
        if c.is_ascii_digit() {
            if !digits {
                out.push('#');
            }
            digits = true;
        } else if !(digits && c == '.') {
            digits = false;
            out.push(c);
        }
    }
    out
}

fn sizes(s: &Sessions) -> Vec<(&'static str, usize)> {
    let mut out = vec![
        ("host_queue", s.host_queue.len()),
        ("connections", s.connections.len()),
        ("unknown_request_types", s.unknown_request_types.len()),
        ("departed", s.departed.len()),
        ("loose", s.loose.len()),
        ("projectiles", s.projectiles.list.len()),
        ("projectile impacts", s.projectiles.impacts.len()),
        ("projectile noises", s.projectiles.noises.len()),
        ("fuses", s.projectiles.fuses.len()),
        ("tile_definitions", s.tile_definitions.len()),
        ("seats", s.seats.sitting().len()),
        ("owned", s.owned.len()),
        ("meteors", s.meteors.len()),
        ("fires", s.world_fires.fires.len()),
        ("chaff", s.world_fires.chaff.len()),
        ("npc_kept", s.npc_kept.len()),
        ("anglers", s.anglers.len()),
        ("npc_orders", s.npc_orders.len()),
        ("npc_guns", s.npc_guns.len()),
        ("spray bodies", s.spraying.bodies.len()),
        ("forest fires", s.woods.tracked.fires().len()),
        ("contact_tally", s.contact_tally.len()),
        ("touches", s.touches.len()),
        ("damaged_blocks", s.damaged_blocks.len()),
        ("kicks", s.kicks.len()),
        ("fish", s.wildlife.fish.len()),
        ("fish_told", s.fish_told.values().map(Vec::len).sum()),
        ("fish_told peers", s.fish_told.len()),
        ("fish_lures", s.fish_lures.len()),
        ("fish_saw", s.fish_saw.len()),
        ("contamination", s.contamination.len()),
        ("volcanoes", s.volcanoes.len()),
        ("health_echoes", s.health_echoes.len()),
        ("scheduler told", s.scheduler.told_len()),
        ("log", s.log.len()),
    ];
    out.extend(s.streamer.sizes());
    if let Some(w) = &s.world {
        out.push(("vehicles loaded", w.spawned().len()));
        out.push(("vehicles unloaded", w.unloaded().len()));
        out.push(("vehicle told", w.records().map(|v| v.told.told_len()).sum()));
    }
    if let Some(a) = &s.addons {
        out.extend(a.sizes());
    }
    if let Some(t) = &s.tiles {
        out.extend(t.sizes());
    }
    if let Some(p) = &s.physics {
        out.extend(p.sizes());
    }
    out.extend(crate::sparse::sizes());
    out.extend(crate::alias::sizes());
    out
}

/// What a run may not come to: the rest of what is noted is told only, as
/// some of it is the original's own (creatures are flung out of the world,
/// events name what a client was not told of).
const NO_NUMBER: &str = "a place that is no number";

/// What of the world is no number, or nowhere.
fn odd_places(s: &Sessions, t: u64, wrongs: &mut Wrongs) {
    let fine = |p: [f64; 3]| p.iter().all(|v| v.abs() < 1e9);
    let none = |p: &[f64], q: &[f32]| p.iter().any(|v| !v.is_finite()) || q.iter().any(|v| !v.is_finite());
    if let Some(w) = &s.world {
        for v in w.spawned() {
            if none(&v.transform.pos, &v.transform.rot) || v.poses.iter().any(|p| none(&p.0, &p.1)) {
                wrongs.note(format!("a vehicle at {NO_NUMBER}"), || format!("t {t} vehicle {} {:?} at {:?}", v.id, v.name, v.transform));
            } else if !fine(v.transform.pos) || v.poses.iter().any(|p| !fine(p.0)) {
                wrongs.note("a vehicle is nowhere".into(), || format!("t {t} vehicle {} {:?} at {:?}", v.id, v.name, v.transform));
            }
        }
    }
    for o in s.loose.iter().chain(s.streamer.away.iter()).chain(s.departed.iter().map(|d| &d.1)).chain(s.peers.iter().filter_map(|p| p.character.as_ref())) {
        if o.transform.iter().any(|v| !v.is_finite()) {
            wrongs.note(format!("an object of type {} at {NO_NUMBER}", o.kind()), || format!("t {t} object {} at {:?}", o.id, o.transform));
        } else if !fine(o.position()) {
            wrongs.note(format!("an object of type {} is nowhere", o.kind()), || format!("t {t} object {} at {:?}", o.id, o.position()));
        }
    }
}

/// Who is thrown: further in one tick than anything goes by itself, and
/// what was near. `was`: where everything was a tick ago.
fn thrown(s: &Sessions, was: &mut Map<(bool, u32), [f64; 3]>, t: u64, wrongs: &mut Wrongs) {
    let d = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt();
    let vehicles = s.world.iter().flat_map(|w| w.spawned()).map(|v| ((true, v.id), format!("{:?}", v.name), v.transform.pos));
    let objects = s.loose.iter().map(|o| ((false, o.id as u32), format!("type {}", o.kind()), o.position()));
    let now: Vec<_> = vehicles.chain(objects).collect();
    for (key, name, at) in &now {
        let Some(from) = was.get(key).filter(|from| d(**from, *at) > 100.0) else { continue };
        let mut near: Vec<_> = now.iter().filter(|n| n.0 != *key).filter_map(|n| Some((d(*was.get(&n.0)?, *from), n))).filter(|n| n.0 < 60.0).collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let near: Vec<String> = near.iter().take(6).map(|(far, n)| format!("{} {} {far:.0} m off", n.0 .1, n.1)).collect();
        let what = if key.0 { "vehicle".to_owned() } else { format!("object of {name}") };
        wrongs.note(format!("{what} thrown"), || format!("t {t} {} {name} from {from:.1?} to {at:.1?}; near it {near:?}", key.1));
    }
    *was = now.into_iter().map(|(key, _, at)| (key, at)).collect();
}

/// What the player's client has against what the server has.
fn compare(s: &Sessions, b: &mut Bot, t: u64, wrongs: &mut Wrongs) {
    let Some(w) = &s.world else { return };
    let mut amiss = Set::new();
    let mut far_off: Map<String, String> = Map::new();
    let s_ = s;
    let mut should: Set<u32> = Set::new();
    let recorded: Set<u32> = w.contents().iter().filter(|i| i.type_id == 43).filter_map(|i| word(&i.body, 0)).collect();
    for v in w.spawned() {
        for id in crate::alias::told_as(b.peer, v.id) {
            should.insert(id);
            match b.vehicles.get(&id) {
                None => drop(amiss.insert(format!("vehicle missing {id:#x}"))),
                Some(c) if t > c.since + 600 && !c.data => drop(amiss.insert(format!("vehicle without data {id:#x}"))),
                Some(c) if t > c.since + 900 && !c.state => drop(amiss.insert(format!("vehicle without state {id:#x}"))),
                _ => {}
            }
            // Where it is there, a tenth of the way to him or 25 m off at
            // most (the bodies of the vehicle are told by the first), or
            // told just now of one that goes too fast for that.
            if let Some((told, when)) = b.vehicles.get(&id).filter(|c| t > c.since + 900).and_then(|c| Some((c.at?, c.told))) {
                let d = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt();
                let off = v.motion_poses(0, &[]).bodies.iter().map(|b| d(b.at, told)).fold(f64::MAX, f64::min);
                if off > 25.0f64.max(d(told, b.at) / 10.0) && t > when + 10 {
                    let line = format!("vehicle elsewhere {id:#x}");
                    far_off.insert(line.clone(), format!("{:?}: at {:.0?}, told {told:.0?} at t {when}, he is at {:.0?}", v.name, v.transform.pos, b.at));
                    amiss.insert(line);
                }
            }
        }
    }
    for s in s.seats.sitting() {
        let there = crate::alias::told_as(b.peer, s.place.vehicle);
        if b.objects.contains_key(&s.character) && !b.seats.get(&s.character).is_some_and(|v| there.contains(v)) {
            far_off.insert(format!("sitter not-in-his-seat {} of {:#x}, there in {:x?}", s.character, s.place.vehicle, b.seats.get(&s.character)), format!("a player's: {}, his copies now {there:x?}", s_.peers.iter().any(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == s.character))));
            amiss.insert(format!("sitter not-in-his-seat {} of {:#x}, there in {:x?}", s.character, s.place.vehicle, b.seats.get(&s.character)));
        }
    }
    if let Some(p) = &s.physics {
        for (id, place) in p.animals.iter().filter_map(|a| Some((a.id, p.animal_transform(a.id)?))).chain(p.creatures.iter().filter_map(|c| Some((c.id, p.creature_transform(c.id)?)))) {
            let d = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt();
            let at = [place[12], place[13], place[14]];
            if b.objects_at.get(&id).is_some_and(|told| d(at, *told) > 25.0f64.max(d(at, b.at) / 10.0)) {
                far_off.insert(format!("animal elsewhere {id}"), format!("{}: at {at:.0?}, told {:.0?}, he is at {:.0?}", p.creatures.of(id).map_or("a sea animal".to_owned(), |c| format!("creature, carrier {:?}, seat {}", c.carrier, c.seat.is_some())), b.objects_at[&id], b.at));
                amiss.insert(format!("animal elsewhere {id}"));
            }
        }
    }
    for id in b.vehicles.keys().filter(|id| !should.contains(id) && !recorded.contains(id)) {
        amiss.insert(format!("vehicle left over {id:#x}"));
    }
    let mut objects: Set<u32> = w.contents().iter().filter(|i| i.type_id == 77).filter_map(|i| word(&i.body, 0)).collect();
    objects.extend(s.loose.iter().map(|o| o.id as u32));
    objects.extend(s.departed.iter().map(|o| o.1.id as u32));
    objects.extend(s.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| p.character.as_ref()).map(|c| c.id as u32));
    for id in &objects {
        if !b.objects.contains_key(id) {
            let kind = s.loose.iter().find(|o| o.id as u32 == *id).map(|o| o.kind());
            amiss.insert(format!("object missing-of-type-{kind:?} {id}, gone at {:?}", b.objects_gone.get(id)));
        }
    }
    for (id, (kind, since)) in b.objects.iter().filter(|(id, _)| !objects.contains(id)) {
        let away = s.streamer.away.iter().any(|o| o.id as u32 == *id);
        amiss.insert(format!("object left-over-of-type-{kind} {id} since {since} away {away}"));
    }
    let on_map: Set<u32> = w.records().filter(|v| v.record.on_map).map(|v| v.id).collect();
    for id in on_map.symmetric_difference(&b.map) {
        amiss.insert(format!("map vehicle {} {id}", if on_map.contains(id) { "missing" } else { "left over" }));
    }
    for line in amiss.intersection(&b.amiss) {
        let what: String = line.split_whitespace().take(2).collect::<Vec<_>>().join(" ");
        wrongs.note(format!("client: {what}"), || format!("t {t} peer {} (in since {}): {line} {}", b.peer, b.joined, far_off.get(line).cloned().unwrap_or_default()));
    }
    b.amiss = amiss;
}

/// One of the builds after the other put down and sent back 60 ticks later,
/// for ever: nothing may be left of them.
fn churn(b: &mut Bot, s: &Sessions, t: u64, builds: &[(String, Vec<u8>)], start: [f64; 3], out: &mut Vec<Message>) -> Vec<Request> {
    let since = t - b.joined;
    (b.doing, b.at) = (Doing::Stand, start);
    if since % 100 == 20 {
        let transform = Transform { pos: [start[0] + 25.0, start[1] + 3.0, start[2]], ..Default::default() };
        let build = &builds[(since / 100) as usize % builds.len()];
        out.push(Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle { transform, blob_90: build.1.clone(), str_c0: b"churn".to_vec(), ..Default::default() }));
    }
    if since % 100 != 80 {
        return Vec::new();
    }
    let there = s.world.iter().flat_map(|w| w.spawned()).filter(|v| v.name.starts_with("churn")).map(|v| v.id);
    there.map(|id| other(29, [bytes(&[id]), vec![1]].concat())).collect()
}

struct Played {
    builds: Vec<(String, Vec<u8>)>,
    homes: Vec<[f64; 3]>,
    may: Vec<String>,
    stay: bool,
    calm: bool,
    dangerous: bool,
    most: usize,
}

impl Played {
    fn may(&self, what: &str) -> bool {
        self.may.is_empty() || self.may.iter().any(|m| m == what)
    }

    /// What a player does in this tick, besides saying where he is.
    fn act(&self, b: &mut Bot, s: &Sessions, rng: &mut Rng, t: u64, spawned: &mut Vec<Message>) -> Vec<Request> {
        let mut out = Vec::new();
        let near = |r: f64, rng: &mut Rng, at: [f64; 3]| [at[0] + rng.between(-r, r), at[1] + rng.between(0.5, 3.0), at[2] + rng.between(-r, r)];
        if t >= b.until {
            if let Doing::Drive { .. } = b.doing {
                out.push(other(100, vec![0; 16]));
                out.push(other(13, bytes(&[b.character])));
            }
            b.until = t + rng.between(300.0, 4000.0) as u64;
            let home = self.homes[rng.below(self.homes.len())];
            b.doing = match rng.below(10) {
                0 | 1 => Doing::Stand,
                2 | 3 => Doing::Walk([b.at[0] + rng.between(-120.0, 120.0), b.at[1], b.at[2] + rng.between(-120.0, 120.0)]),
                4 | 5 if self.may("fly") => Doing::Fly([home[0], home[1].max(5.0), home[2]], rng.between(0.3, 4.0)),
                6 if self.may("travel") => {
                    out.push(other(34, [place([home[0], home[1] + 1.0, home[2]]), vec![0]].concat()));
                    Doing::Stand
                }
                _ if self.may("sit") => {
                    // Into a seat of a vehicle near by.
                    let world = s.world.as_ref().unwrap();
                    let close = world.spawned().iter().filter(|v| (0..3).map(|k| (v.transform.pos[k] - b.at[k]).powi(2)).sum::<f64>() < 4.0e4 && v.streamed.loading.is_none());
                    let mut seats: Vec<(u32, u32, [i32; 3])> = Vec::new();
                    for v in close {
                        let Some(logic) = v.logic.as_ref().filter(|l| !l.drive().seats.is_empty()) else { continue };
                        for (body, plans) in v.definition.component_plans.iter().enumerate() {
                            seats.extend(plans.iter().filter(|c| logic.seat_at(body as u32, c.position).is_some()).map(|c| (v.id, body as u32, c.position)));
                        }
                    }
                    if seats.is_empty() {
                        Doing::Stand
                    } else {
                        let (v, body, at) = seats[rng.below(seats.len())];
                        let id = *crate::alias::told_as(b.peer, v).last().unwrap();
                        out.push(other(12, bytes(&[b.character, id, body, at[0] as u32, at[1] as u32, at[2] as u32])));
                        let keys = [1u64 << 0, 1 << 1, 0xF, rng.next() & 0xFFFF_FFFF][rng.below(4)];
                        Doing::Drive { vehicle: v, keys }
                    }
                }
                _ => Doing::Stand,
            };
        }
        if let Doing::Drive { keys, vehicle } = b.doing {
            if t % 97 == 0 {
                out.push(other(100, [keys.to_le_bytes(), (rng.next() & 0xFF).to_le_bytes()].concat()));
                out.push(other(101, [vec![rng.below(8) as u8], floats(&[rng.between(-1.0, 1.0) as f32])].concat()));
                out.push(other(102, floats(&[rng.between(-1.0, 1.0) as f32, 1.0, rng.between(-3.0, 3.0) as f32, rng.between(-1.0, 1.0) as f32])));
            }
            if let Some(v) = s.world.as_ref().unwrap().spawned().iter().find(|v| v.id == vehicle) {
                b.at = v.transform.pos;
                // A button of it.
                if t % 211 == 0 && self.may("press") {
                    let (body, plans) = (0u32, &v.definition.component_plans[0]);
                    if !plans.is_empty() {
                        let at = plans[rng.below(plans.len())].position;
                        let id = *crate::alias::told_as(b.peer, vehicle).last().unwrap();
                        let on = rng.chance(0.7);
                        out.push(other(10, [&bytes(&[id, body, at[0] as u32, at[1] as u32, at[2] as u32])[..], &[u8::from(on)], &floats(&[0.0; 3]), &[0, 0, 0]].concat()));
                    }
                }
            } else {
                b.until = 0;
            }
        }
        // Now and then something else.
        if !rng.chance(0.02) {
            return out;
        }
        let at = near(6.0, rng, b.at);
        let all: [(&str, u32); 40] = [
            ("spawn", 30), ("despawn", 12), ("chat", 4), ("voice", 20), ("wardrobe", 2), ("item", 30), ("use", 30), ("drop", 10), ("throw", 6), ("grenade", 4),
            ("flare", 6), ("bomb", 4), ("shot", 40), ("coal", 3), ("fish", 4), ("menu", 10), ("disaster", 6), ("die", 3), ("health", 5), ("sleep", 2),
            ("map", 6), ("carry", 12), ("lure", 8), ("emote", 3), ("parachute", 2), ("creature", 2), ("character", 2), ("animal", 2), ("ladder", 4), ("handle", 4),
            ("workbench", 4), ("home", 3), ("rope", 8), ("door", 4), ("extinguish", 4), ("ray", 3), ("clear", 1), ("command", 4), ("repair", 4), ("research", 1),
        ];
        let sum: u32 = all.iter().map(|a| a.1).sum();
        let mut pick = rng.below(sum as usize) as u32;
        let what = all.iter().find(|a| { if pick < a.1 { true } else { pick -= a.1; false } }).unwrap().0;
        if !self.may(what) {
            return out;
        }
        let vehicle_near = |b: &Bot, rng: &mut Rng| {
            let list: Vec<&crate::vehicle::Vehicle> = s.world.as_ref().unwrap().spawned().iter().filter(|v| (0..3).map(|k| (v.transform.pos[k] - b.at[k]).powi(2)).sum::<f64>() < 1.0e4 && v.streamed.loading.is_none()).collect();
            (!list.is_empty()).then(|| {
                let v = list[rng.below(list.len())];
                let body = rng.below(v.definition.component_plans.len());
                let plans = &v.definition.component_plans[body];
                let at = if plans.is_empty() { [0; 3] } else { plans[rng.below(plans.len())].position };
                (*crate::alias::told_as(b.peer, v.id).last().unwrap(), body as u32, at, v.id)
            })
        };
        match what {
            "spawn" => {
                let vehicles = s.world.as_ref().unwrap().records().filter(|v| v.record.player_created).count();
                if vehicles < self.most {
                    let (name, build) = &self.builds[rng.below(self.builds.len())];
                    let transform = Transform { pos: [at[0] + 8.0, at[1] + 3.0, at[2]], ..Default::default() };
                    spawned.push(Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle { transform, blob_90: build.clone(), str_c0: name.clone().into_bytes(), ..Default::default() }));
                }
            }
            "despawn" => {
                let ids: Vec<u32> = s.world.as_ref().unwrap().records().filter(|v| v.record.player_created).map(|v| v.id).collect();
                if !ids.is_empty() {
                    out.push(other(29, [bytes(&[ids[rng.below(ids.len())]]), vec![1]].concat()));
                    out.push(Request::SendChatMessage { text: format!("?despawn {}", ids[rng.below(ids.len())]).into_bytes() });
                }
            }
            "chat" => out.push(Request::SendChatMessage { text: b"hello there".to_vec() }),
            "voice" => {
                out.push(Request::UpdateVoiceState { active: rng.chance(0.5) });
                out.push(other(3, [&bytes(&[60])[..], &[7; 60], &bytes(&[24000])].concat()));
            }
            "wardrobe" => out.push(Request::UseWardrobe),
            "item" => out.push(other(76, [bytes(&[b.character, rng.below(10) as u32]), item(rng.below(150) as u32, 100.0, 8, false)].concat())),
            "use" => {
                let slot = rng.below(10) as u32;
                out.push(other(80, bytes(&[slot])));
                out.push(other(81, [bytes(&[slot]), item(rng.below(150) as u32, 100.0, 8, rng.chance(0.6)), floats(&[at[0] as f32, at[1] as f32, at[2] as f32])].concat()));
            }
            "drop" => out.push(other(78, [bytes(&[rng.below(10) as u32]), item(1 + rng.below(149) as u32, 100.0, 3, false), bytes(&[b.character]), matrix(at), floats(&[0.0, 1.0, 2.0])].concat())),
            "throw" => out.push(other(8, vec![u8::from(rng.chance(0.5))])),
            "grenade" => out.push(other(95, [place(at), floats(&[2.0, 4.0, 1.0])].concat())),
            "flare" => out.push(if rng.chance(0.7) { other(87, [place(at), floats(&[1.0, 9.0, 1.0, 30.0]), bytes(&[0]), vec![0; 6]].concat()) } else { other(88, [place(at), floats(&[1.0, 2.0, 1.0]), bytes(&[3])].concat()) }),
            "bomb" => {
                if let Some((id, body, _, _)) = vehicle_near(b, rng) {
                    out.push(other(92, [&bytes(&[id, body])[..], &floats(&[0.0; 3]), &[1], &bytes(&[31]), &matrix(at)].concat()));
                }
                out.push(other(93, bytes(&[0])));
            }
            "shot" => {
                for k in 0..5 {
                    let v = [rng.between(-1.0, 1.0) as f32, 0.1, rng.between(-1.0, 1.0) as f32].map(|v| v * 300.0);
                    out.push(other(94, [bytes(&[b.character, k % 7]), place(at), floats(&v), floats(&[0.0; 3]), floats(&[1.0]), bytes(&[0])].concat()));
                }
            }
            "coal" => out.push(other(96, [place(at), floats(&[0.0, 1.0, 0.0]), bytes(&[rng.below(5) as u32])].concat())),
            "fish" => out.push(other(39, [bytes(&[rng.below(60) as u32, 0]), place([at[0], -3.0, at[2]]), floats(&[0.0, 0.0, 1.0, 1.0])].concat())),
            "menu" => out.push(match rng.below(7) {
                0 => other(30, bytes(&[rng.below(108_000) as u32])),
                1 => other(42, floats(&[rng.unit() as f32, rng.unit() as f32, rng.unit() as f32])),
                2 => other(44, vec![u8::from(rng.chance(0.7))]),
                3 => other(50, vec![1]),
                4 => other(73, floats(&[rng.unit() as f32])),
                5 => other(74, vec![1]),
                _ => other(49, floats(&[rng.unit() as f32])),
            }),
            "disaster" if !self.calm => out.push(match rng.below(7) {
                0 => other(58, [place(at), floats(&[rng.unit() as f32])].concat()),
                1 => other(60, [place([at[0], 0.0, at[2]]), floats(&[rng.unit() as f32])].concat()),
                2 => other(61, place(at)),
                3 => other(63, [place([at[0] + 300.0, 0.0, at[2]]), floats(&[rng.unit() as f32])].concat()),
                4 => other(64, place(at)),
                5 => other(65, [place(at), bytes(&[60]), floats(&[20.0, 60.0])].concat()),
                _ => other(67, Vec::new()),
            }),
            "die" => {
                out.push(Request::NotifyDead);
                out.push(Request::RespawnPlayer);
            }
            "health" => out.push(other(57, [&bytes(&[b.character])[..], &[0], &floats(&[rng.between(20.0, 100.0) as f32]), &bytes(&[0]), &floats(&[100.0, 25.0])].concat())),
            "sleep" => out.push(other(51, vec![u8::from(rng.chance(0.5))])),
            "map" => {
                out.push(other(69, vec![1]));
                out.push(other(89, bytes(&[*b.map.iter().next().unwrap_or(&0)])));
            }
            "carry" => {
                let things: Vec<u32> = s.loose.iter().filter(|o| (0..3).map(|k| (o.position()[k] - b.at[k]).powi(2)).sum::<f64>() < 400.0).map(|o| o.id as u32).collect();
                if !things.is_empty() {
                    let id = things[rng.below(things.len())];
                    out.push(match rng.below(4) {
                        0 => other(6, [&bytes(&[b.character, id])[..], &[u8::from(rng.chance(0.6))], &floats(&[0.0; 3])].concat()),
                        1 => other(5, [bytes(&[id]), vec![1]].concat()),
                        2 => other(19, bytes(&[b.character, id])),
                        _ => other(20, bytes(&[id, b.character])),
                    });
                }
            }
            "lure" => {
                out.push(other(108, [bytes(&[rng.below(4) as u32]), floats(&[0.4, 0.1, 0.4])].concat()));
                out.push(other(109, [bytes(&[b.character, 0, 0]), place([at[0], -1.0, at[2]])].concat()));
            }
            "emote" => out.push(other(45, bytes(&[rng.below(8) as u32]))),
            "parachute" => out.push(other(68, vec![1])),
            "creature" => out.push(other(38, [matrix(at), bytes(&[rng.below(60) as u32]), floats(&[1.0])].concat())),
            "animal" => out.push(other(37, [matrix(at), bytes(&[rng.below(5) as u32]), floats(&[1.0])].concat())),
            "character" => out.push(other(36, [matrix(at), vec![0; 21]].concat())),
            "ladder" => {
                if let Some((id, body, v, _)) = vehicle_near(b, rng) {
                    out.push(other(14, bytes(&[b.character, id, body, v[0] as u32, v[1] as u32, v[2] as u32, 0])));
                }
            }
            "handle" => {
                if let Some((id, body, v, _)) = vehicle_near(b, rng) {
                    out.push(other(16, [&bytes(&[id, body, v[0] as u32, v[1] as u32, v[2] as u32])[..], &[1, 1, 0]].concat()));
                }
            }
            "workbench" => out.push(other(21, bytes(&[rng.below(4) as u32]))),
            "home" => {
                if let Some((id, ..)) = vehicle_near(b, rng) {
                    out.push(other(29, [bytes(&[id]), vec![1]].concat()));
                }
            }
            "rope" => {
                if let Some((id, body, v, _)) = vehicle_near(b, rng) {
                    out.push(other(83, [&bytes(&[id, body, v[0] as u32, v[1] as u32, v[2] as u32, 1])[..], &item([7, 16, 22][rng.below(3)], 100.0, 1, true), &[1], &floats(&[0.0; 3])].concat()));
                }
            }
            "door" => {
                if let Some((id, body, v, _)) = vehicle_near(b, rng) {
                    out.push(other(86, [&bytes(&[id, body, v[0] as u32, v[1] as u32, v[2] as u32])[..], &[1, 0]].concat()));
                }
            }
            "extinguish" => {
                if let Some((id, body, ..)) = vehicle_near(b, rng) {
                    out.push(other(91, bytes(&[id, body])));
                }
            }
            "ray" => out.push(other(99, [place([at[0], at[1] + 5.0, at[2]]), place([at[0], at[1] - 5.0, at[2]]), floats(&[10.0])].concat())),
            "clear" => out.push(other(33, Vec::new())),
            "command" => out.push(Request::SendChatMessage { text: [&b"?help"[..], b"?impwep", b"?reload_scripts", b"?save"][if self.dangerous { rng.below(4) } else { rng.below(2) }].to_vec() }),
            "repair" => {
                if let Some((id, body, v, _)) = vehicle_near(b, rng) {
                    out.push(other(9, [bytes(&[id, body, v[0] as u32, v[1] as u32, v[2] as u32]), place(at), floats(&[1.0])].concat()));
                }
            }
            _ => out.push(other(70, [bytes(&[1, 1]), vec![1, 0, b'a']].concat())),
        }
        out
    }
}

#[test]
#[ignore = "one long run, its settings in the environment"]
fn days_of_running() {
    let Some(rom) = var("SW_GAME_ROM").map(std::path::PathBuf::from) else { return };
    let ticks = number("SW_LONG_TICKS", 5000);
    crate::soak::count();
    // On the stack the server has.
    std::thread::Builder::new().name("server".to_owned()).stack_size(sw_script::addon::STACK).spawn(move || run(rom, ticks)).unwrap().join().unwrap();
}

/// Some seconds of play as on the public server.
#[test]
fn players_come_play_and_go() {
    const LIVE: &str = "guard,near=100,draw=15,fast=0.25,live,logic=4,physics=2,nohttp";
    let run = |seed: u64, ticks: u64, players: u64, addons: &str| {
        alone("session::long_run::days_of_running", &[("SW_LONG_SEED", seed.to_string()), ("SW_LONG_TICKS", ticks.to_string()), ("SW_LONG_PLAYERS", players.to_string()), ("SW_LONG_ADDONS", addons.into()), ("SW_LONG_OPTS", LIVE.into())])
    };
    run(1, 1500, 4, "none");
    for k in 0..longer() {
        run(100 + k, 20_000, 6, if k % 2 == 0 { "stock" } else { "none" });
    }
}

fn run(rom: std::path::PathBuf, ticks: u64) {
    use std::sync::atomic::Ordering::Relaxed;
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    sw_core::logic::screens::DRAW_NEAR.store(sw_core::logic::screens::NEAR, Relaxed);
    let mut http = true;
    for opt in var("SW_LONG_OPTS").unwrap_or_default().split(',') {
        let (name, v) = opt.split_once('=').unwrap_or((opt, "0"));
        match name {
            "guard" => {
                sw_script::TIME_LIMIT_MS.store(50, Relaxed);
                sw_core::chip::LUA_GUARD.store(true, Relaxed);
            }
            "near" => crate::sparse::SCRIPTS_NEAR.store(v.parse().unwrap(), Relaxed),
            "draw" => sw_core::logic::screens::DRAW_NEAR.store(v.parse().unwrap(), Relaxed),
            "fast" => sw_core::space::backend::FAST_CONTACTS.store(v.parse::<f64>().unwrap().to_bits(), Relaxed),
            "live" => crate::motion::LIVE_VIDEO.store(true, Relaxed),
            "logic" => crate::physics::LOGIC_THREADS.store(v.parse().unwrap(), Relaxed),
            "physics" => sw_core::workers::THREADS.store(v.parse().unwrap(), Relaxed),
            "free" => sw_core::drive::power::FREE_POWER.store(true, Relaxed),
            "stripped" => crate::vehicle::CLIENT_NO_SCRIPTS.store(true, Relaxed),
            "nohttp" => http = false,
            "" => {}
            other => panic!("SW_LONG_OPTS: {other}"),
        }
    }
    if http {
        crate::http::serve_scripts();
    }
    let players = number("SW_LONG_PLAYERS", 6);
    let mut rng = Rng(number("SW_LONG_SEED", 1u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let mut xml = String::from("<server_data seed=\"5\" dlc_weapons=\"true\" dlc_arid=\"true\" dlc_space=\"true\" infinite_money=\"true\" settings_menu=\"true\" settings_menu_lock=\"false\" sharks=\"true\" aggressive_animals=\"true\" megalodon=\"true\" sea_monsters=\"true\" lightning=\"true\" ceasefire=\"false\" vehicle_damage=\"true\" player_damage=\"true\" npc_damage=\"true\"");
    for (k, v) in var("SW_LONG_SET").unwrap_or_default().split_whitespace().filter_map(|w| w.split_once('=')) {
        if let Some(at) = xml.find(&format!(" {k}=\"")) {
            let end = at + 1 + xml[at + 1..].find("\" ").map_or(xml.len() - at - 1, |n| n + 1);
            xml.replace_range(at..end, "");
        }
        xml.push_str(&format!(" {k}=\"{v}\""));
    }
    xml.push_str("/>");
    let mut cfg = ServerConfig::from_xml(&xml).unwrap_or_else(|e| panic!("{xml}: {e}"));
    cfg.admins = (0..players + 200).map(|k| 76_561_198_000_000_000 + k).collect();
    cfg.playlists = match var("SW_LONG_ADDONS").as_deref() {
        None | Some("stock") => stock(&rom),
        Some("none") => Vec::new(),
        Some(list) => list.split(',').map(|n| if n.contains(['/', '\\']) { n.to_owned() } else { rom.join("data/missions").join(n).to_string_lossy().into_owned() }).collect(),
    };
    println!("long run: {} addon(s), {xml}", cfg.playlists.len());

    // As `main` starts.
    let flags = crate::config::event_flags(std::time::SystemTime::now());
    let mut catalog = Catalog::new(rom.join("data/definitions"));
    let began = Instant::now();
    let recorded = var("SW_LONG_WORLD");
    let mut world = match &recorded {
        Some(path) => World::from_replay(&crate::replay::Replay::load(std::path::Path::new(path)).unwrap()).unwrap(),
        None => crate::generate::generate(&rom, &crate::generate::Plan::of(&cfg, flags)).unwrap(),
    };
    world.set_settings(&cfg.game_settings(flags)).unwrap();
    world.set_starting_currency(cfg.starting_currency);
    world.set_wildlife_enabled(cfg.wildlife_enabled).unwrap();
    let saves = var("SW_LONG_SAVE").map(std::path::PathBuf::from);
    let menu = world.recorded(135).map(<[u8]>::to_vec);
    if let Some(dir) = &saves {
        std::fs::create_dir_all(dir).unwrap();
        if let Ok(Some((saved, unreadable))) = crate::save::load_world(&dir.join("world.bin")) {
            let done = saved.restore(&mut world, Some(&mut catalog), menu.as_deref());
            println!("long run: a save of {} vehicle(s), {unreadable} unreadable, {:?}", done.vehicles.len(), done.notes);
        }
    }
    if recorded.is_some() {
        let (adopted, notes) = world.adopt_recorded(&mut catalog);
        println!("long run: {adopted} recorded vehicle(s) taken over, {notes:?}");
    }
    let start = world.spawn_position();
    let mut server = Server::new(cfg.clone(), MemoryLink::new(), AnyTicket);
    server.set_event_flags(flags);
    server.set_definitions(catalog);
    server.prepare_off_tick(2);
    server.set_world(world);
    server.set_game(Some(&rom));
    server.set_physics(Some(rom.clone()));
    if !cfg.playlists.is_empty() {
        server.load_addons(std::path::Path::new(""));
    }
    println!("long run: started in {:.1} s at {start:?}", began.elapsed().as_secs_f64());

    let mut builds: Vec<(String, Vec<u8>)> = Vec::new();
    let list = var("SW_LONG_BUILDS").unwrap_or_else(|| {
        let mut files: Vec<String> = std::fs::read_dir(rom.join("data/preset_vehicles_advanced")).unwrap().flatten().map(|f| f.path().to_string_lossy().into_owned()).filter(|f| f.ends_with(".xml")).collect();
        files.sort();
        files.join(";")
    });
    for path in list.split(';') {
        for (_, r) in crate::spawn_tests::recorded_spawns(path) {
            builds.push((format!("build {}", builds.len()), r.blob_90));
        }
    }
    let mut homes: Vec<[f64; 3]> = vec![start, [start[0] + 60.0, 2.0, start[2] + 900.0]];
    homes.extend(server.sessions().spawn_places.iter().map(|p| p.1));
    println!("long run: {} build(s), {} place(s)", builds.len(), homes.len());
    let play = Played {
        builds,
        homes,
        may: var("SW_LONG_DO").map_or_else(Vec::new, |v| v.split(',').map(str::to_owned).collect()),
        stay: var("SW_LONG_STAY").is_some(),
        calm: var("SW_LONG_CALM").is_some(),
        dangerous: var("SW_LONG_RELOAD").is_some(),
        most: number("SW_LONG_MOST", 12) as usize,
    };
    let mut bots: Vec<Bot> = (0..players).map(Bot::new).collect();
    let mut strangers = players;
    let (mut wrongs, mut kinds) = (Wrongs::default(), BTreeMap::<String, (u64, u64, String)>::new());
    let (throws, mut was) = (var("SW_LONG_THROWN").is_some(), Map::new());
    let mut shapes: Map<u32, (u64, u64)> = Map::new();
    let every = number("SW_LONG_EVERY", 3750);
    let mut took: Vec<f32> = Vec::new();
    let mut last_sent = 0u64;
    let mut slow = 0;
    let churns = var("SW_LONG_CHURN").is_some();
    let mut spent_in: BTreeMap<&'static str, Duration> = BTreeMap::new();
    let mut saver = saves.as_ref().map(|dir| crate::save::Saver::new(dir.join("world.bin")));
    sw_core::prof::set_on(true);
    watch(Duration::from_secs(60));
    let wall = Instant::now();
    *crate::alias::TAP.lock().unwrap() = Some(Vec::new());
    let mut first_sizes: BTreeMap<&'static str, usize> = BTreeMap::new();
    println!("run: tick hours(game) players ticks/s mean p99 worst | working private heap blocks MB | handles | loaded unloaded loose away departed | KB/s all | rate");
    for t in 0..ticks {
        // What the players send.
        for b in &mut bots {
            let mut messages = Vec::new();
            match b.phase {
                Phase::Away(until) if t >= until => {
                    b.forget();
                    server.link_mut().deliver(b.account, CONTROL_CHANNEL, &[control::CONNECT]);
                    let mut hs = good_handshake();
                    hs.name = format!("bot {}", b.account % 1000).into_bytes();
                    hs.dlc_flags = 7;
                    messages.push(Message::Handshake(hs));
                    b.phase = Phase::Joining(t);
                }
                Phase::Joining(since) if t > since + 600 => {
                    wrongs.note("a player was not let in".into(), || format!("t {t} account {}", b.account));
                    b.phase = Phase::Away(t + 100);
                }
                Phase::Loading(until) if t >= until => {
                    messages.push(Message::SetLoaded);
                    messages.push(Message::Request(ClientRequest { peer_id: u32::from(b.peer) as _, requests: Requests { items: vec![Request::NotifyWaitingToSpawn], rest: None } }));
                    b.joined = t;
                    b.phase = Phase::Playing(if play.stay { u64::MAX } else { t + rng.between(2_000.0, 60_000.0) as u64 });
                }
                Phase::Playing(until) if t >= until => {
                    match rng.below(4) {
                        0 => server.link_mut().deliver(b.account, CONTROL_CHANNEL, &[control::DISCONNECT]),
                        1 => messages.push(Message::Disconnect),
                        // It crashed, or its line went dead.
                        2 => b.quiet = true,
                        _ => {
                            server.link_mut().dead.push(b.account);
                            b.quiet = true;
                        }
                    }
                    b.phase = Phase::Away(t + 4_000 + rng.below(20_000) as u64);
                    // Now and then somebody new comes.
                    if rng.chance(0.3) {
                        strangers += 1;
                        let (k, quiet, account) = (strangers, b.quiet, b.account);
                        if !quiet {
                            if let Some(m) = messages.pop() {
                                server.link_mut().deliver_buffer(account, 0, &sw_proto::encode(&[m]).unwrap());
                            }
                            b.account = 76_561_198_000_000_000 + players + k % 190;
                        }
                    }
                }
                Phase::Playing(_) if !b.quiet => {
                    let s = server.sessions();
                    let mut requests: Vec<Request> = Vec::new();
                    if b.character != 0 && t > b.joined + 60 {
                        if t % 5 == 0 {
                            match b.doing {
                                Doing::Walk(to) | Doing::Fly(to, _) => {
                                    let step = if let Doing::Fly(_, v) = b.doing { 5.0 * v } else { 0.4 };
                                    let d: f64 = (0..3).map(|k| (to[k] - b.at[k]).powi(2)).sum::<f64>().sqrt();
                                    if d > step {
                                        let up = if matches!(b.doing, Doing::Fly(..)) && d > 200.0 { 0.2 * step } else { 0.0 };
                                        for k in 0..3 {
                                            b.at[k] += (to[k] - b.at[k]) / d * step;
                                        }
                                        b.at[1] = (b.at[1] + up).min(600.0);
                                    } else {
                                        b.doing = Doing::Stand;
                                    }
                                }
                                _ => {}
                            }
                            let at = b.at;
                            requests.push(match b.doing {
                                Doing::Drive { vehicle, .. } => {
                                    let id = *crate::alias::told_as(b.peer, vehicle).last().unwrap();
                                    Request::SetAuthoritativeTransform { position: [0.0, 1.0, 0.0], vec_28: at, parent_ids: [id, 0] }
                                }
                                _ => Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] },
                            });
                            requests.push(Request::SetAnimationState { word_10: 1, word_12: 0, flags: [false; 4] });
                        }
                        if t % 21 == 0 {
                            requests.push(Request::SetNetStats { qword_10: t, dword_18: 60, dword_1c: 0, dword_20: 0 });
                        }
                        if churns {
                            requests.extend(churn(b, s, t, &play.builds, start, &mut messages));
                        } else {
                            requests.extend(play.act(b, s, &mut rng, t, &mut messages));
                        }
                    }
                    let asks = std::mem::take(&mut b.asks);
                    for (at, r) in asks {
                        if at <= t {
                            requests.push(r);
                        } else {
                            b.asks.push((at, r));
                        }
                    }
                    messages.push(Message::Request(ClientRequest { peer_id: b.peer as _, requests: Requests { items: requests, rest: None } }));
                }
                _ => {}
            }
            if !messages.is_empty() {
                let packet = sw_proto::encode(&messages).unwrap();
                server.link_mut().deliver_buffer(b.account, 0, &packet);
            }
        }
        doing(&format!("tick {t}"));
        let started = Instant::now();
        server.tick(t * 16);
        let spent = started.elapsed();
        idle();
        server.paced(spent.saturating_sub(Duration::from_millis(16)));
        let zones = sw_core::prof::take();
        let ms = spent.as_secs_f32() * 1000.0;
        took.push(ms);
        for z in &zones {
            *spent_in.entry(z.0).or_default() += z.1;
        }
        if ms > 100.0 && slow < 400 {
            slow += 1;
            let mut zones: Vec<_> = zones.into_iter().filter(|z| z.1.as_micros() > 3000).collect();
            zones.sort_by_key(|z| std::cmp::Reverse(z.1));
            println!("slow: t {t}: {ms:.0} ms: {}", zones.iter().take(5).map(|z| format!("{:.0} {} x{}", z.1.as_secs_f64() * 1000.0, z.0.trim(), z.2)).collect::<Vec<_>>().join("; "));
        }
        // What came to them.
        let heard = crate::alias::TAP.lock().unwrap().replace(Vec::new()).unwrap_or_default();
        for streams in [false, true] {
            for (peer, what) in &heard {
                let Some(b) = bots.iter_mut().find(|b| b.peer == *peer && !b.quiet && matches!(b.phase, Phase::Loading(_) | Phase::Playing(_))) else { continue };
                match what {
                    crate::alias::Heard::Items(items) if !streams => items.iter().for_each(|i| b.hear(i, t, &mut wrongs, &mut shapes)),
                    crate::alias::Heard::Stream(stream) if streams => b.moved(stream, t, &mut wrongs),
                    _ => {}
                }
            }
        }
        let link = server.link_mut();
        link.closed.clear();
        let sent = link.take_sent();
        for m in sent {
            let Some(b) = bots.iter_mut().find(|b| b.account == m.account) else { continue };
            if m.channel == CONTROL_CHANNEL {
                if m.data.contains(&control::DISCONNECT) {
                    server.link_mut().dead.retain(|a| *a != b.account);
                    if !matches!(b.phase, Phase::Away(_)) {
                        wrongs.note("a player was thrown out".into(), || format!("t {t} peer {} {:?}", b.peer, b.phase));
                        b.phase = Phase::Away(t + 300);
                    }
                }
                continue;
            }
            b.sent += m.data.len() as u64;
            let Some(packet) = b.recv[m.channel as usize].push(&m.data) else { continue };
            if b.quiet || matches!(b.phase, Phase::Away(_)) {
                continue;
            }
            let decoded = sw_proto::decode(&packet);
            for message in decoded.messages {
                match message {
                    Message::ServerHandshake(h) => {
                        b.peer = h.peer_id as u16;
                        b.phase = Phase::Loading(t + rng.between(5.0, 900.0f64.min(ticks as f64 / 20.0)) as u64);
                        b.at = start;
                    }
                    Message::FailHandshake(f) => {
                        wrongs.note(format!("refused {}", f.reason), || format!("t {t} account {}", b.account));
                        b.phase = Phase::Away(t + 500);
                    }
                    // Its events and message 18 came through the tap.
                    Message::Update(_) | Message::TransformStream(_) => {}
                    Message::SetVehicleData(d) => {
                        match b.vehicles.get_mut(&d.vehicle_id) {
                            Some(c) => c.data = true,
                            None => {
                                let gone = b.gone.get(&d.vehicle_id).copied();
                                wrongs.note(format!("message 12 of a vehicle {}", if gone.is_some() { "gone" } else { "never had" }), || format!("t {t} peer {} vehicle {:#x} gone at {gone:?}", b.peer, d.vehicle_id));
                            }
                        }
                        b.asks.push((t + 1 + rng.below(120) as u64, Request::GetVehicleState { vehicle_id: d.vehicle_id }));
                    }
                    _ => {}
                }
            }
        }
        // A client asks for a state only of a copy it still has.
        for b in &mut bots {
            let have = &b.vehicles;
            b.asks.retain(|(_, r)| match r {
                Request::GetVehicleState { vehicle_id } | Request::GetVehicleData { vehicle_id } => have.contains_key(vehicle_id),
                _ => true,
            });
        }
        for e in server.take_log() {
            let kind = format!("{} {}", e.level, kind_of(&e.text));
            let k = kinds.entry(kind).or_insert_with(|| (0, t, e.text.chars().take(300).collect()));
            k.0 += 1;
            if k.0 == 1 && matches!(e.level, Level::Error | Level::Warn) {
                println!("log: t {t} {} {}", e.level, e.text.chars().take(400).collect::<String>());
            }
        }
        if throws {
            thrown(server.sessions(), &mut was, t, &mut wrongs);
        }
        if t % 60 == 0 {
            odd_places(server.sessions(), t, &mut wrongs);
        }
        if t % 300 == 299 {
            for b in bots.iter_mut().filter(|b| matches!(b.phase, Phase::Playing(_)) && !b.quiet && b.character != 0 && t > b.joined + 1200) {
                compare(server.sessions(), b, t, &mut wrongs);
            }
        }
        if let Some(saver) = saver.as_mut() {
            if t % 37_500 == 37_499 {
                let save = server.world_to_keep(menu.as_deref(), &[]).unwrap();
                let dir = saves.as_ref().unwrap();
                let addons = server.sessions().addons.is_some().then(|| server.addon_savedata());
                let beside = crate::save::Beside { addons, players: Some(server.characters_to_keep()), lock: None };
                saver.start(save, &dir.join("world.bin"), beside);
            }
            if let Some(done) = saver.finished() {
                match done {
                    Ok(w) => println!("save: t {t} {} vehicle(s) {} byte(s) {:.0} + {:.0} ms", w.vehicles, w.bytes, w.encode_ms, w.write_ms),
                    Err(e) => println!("save: t {t} {e}"),
                }
            }
        }
        if (t + 1) % every == 0 {
            let s = server.sessions();
            let mut sorted = std::mem::take(&mut took);
            let mean = sorted.iter().sum::<f32>() / sorted.len() as f32;
            sorted.sort_by(f32::total_cmp);
            let mb = |n: usize| n as f64 / 1048576.0;
            let (working, private, handles) = os::now();
            let w = s.world.as_ref().unwrap();
            let all: u64 = bots.iter().map(|b| b.sent).sum();
            println!(
                "run: {} {:.2} {} {:.0} {mean:.2} {:.1} {:.0} | {:.0} {:.0} {:.1} {} | {handles} | {} {} {} {} {} | {:.0} | {}",
                t + 1,
                (t + 1) as f64 * 0.016 / 3600.0,
                server.player_count(),
                (t + 1) as f64 / wall.elapsed().as_secs_f64(),
                sorted[sorted.len() * 99 / 100],
                sorted[sorted.len() - 1],
                mb(working),
                mb(private),
                mb(live().0),
                live().1,
                w.spawned().len(),
                w.unloaded().len(),
                s.loose.len(),
                s.streamer.away.len(),
                s.departed.len(),
                (all - last_sent) as f64 / 1024.0 / (every as f64 * 0.016),
                s.physics.as_ref().map_or(0, |p| p.rate())
            );
            last_sent = all;
            let (given, held) = os::heap();
            let mut top: Vec<_> = std::mem::take(&mut spent_in).into_iter().collect();
            top.sort_by_key(|z| std::cmp::Reverse(z.1));
            let top: Vec<String> = top.iter().take(9).map(|z| format!("{:.2} {}", z.1.as_secs_f64() * 1000.0 / every as f64, z.0.trim().split(" (").next().unwrap())).collect();
            println!("heap: {} not Rust's {:.1} MB, given out {:.1}, held {:.1} | ms a tick: {}", t + 1, mb(given.saturating_sub(live().0)), mb(given), mb(held), top.join("; "));
            let every_sizes = (t + 1) % (every * 10) == 0 || t + 1 == every;
            if every_sizes {
                let now = sizes(s);
                if first_sizes.is_empty() {
                    first_sizes = now.iter().copied().collect();
                }
                let line: Vec<String> = now.iter().filter(|(_, n)| *n > 0).map(|(k, n)| format!("{k} {n}")).collect();
                println!("sizes: t {} {}", t + 1, line.join(", "));
            }
            if every_sizes {
                for (what, (n, first)) in &wrongs.0 {
                    println!("wrong: x{n} {what}: {first}");
                }
            }
            use std::io::Write as _;
            let _ = std::io::stdout().flush();
        }
    }
    println!("== events sent, by bytes");
    let mut all: Vec<_> = shapes.into_iter().collect();
    all.sort_by_key(|a| std::cmp::Reverse(a.1 .1));
    for (k, (n, b)) in all.iter().take(30) {
        println!("event {k} {:?}: x{n}, {} KB", Event::type_name(*k), b / 1024);
    }
    println!("== kinds of log lines");
    let mut lines: Vec<_> = kinds.into_iter().collect();
    lines.sort_by_key(|a| std::cmp::Reverse(a.1 .0));
    for (k, (n, first, example)) in lines.iter().take(120) {
        println!("line x{n} (first at {first}): {} | {example}", k.chars().take(20).collect::<String>());
    }
    println!("== at the end, in {:.0} s: {}", wall.elapsed().as_secs_f64(), server.status());
    for (what, (n, first)) in &wrongs.0 {
        println!("wrong: x{n} {what}: {first}");
    }
    let bad: Vec<_> = wrongs.0.iter().filter(|(what, _)| what.contains(NO_NUMBER)).collect();
    assert!(bad.is_empty(), "{bad:#?}");
}
