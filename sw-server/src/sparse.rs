//! When clients are told the vehicles' states and the objects' physics:
//! the original's scheduler `sub_1404E9220` (`reference/notes/
//! client_simulation.md` 3, `s2c_stream_events.md` 1.2), run once a tick
//! by the dedicated server.
//!
//! One countdown for the whole world. When it has run out, every object
//! and every vehicle within sight of a player is scored - ticks since it
//! was last told, times a weight by how near the nearest player is - and
//! the one with the highest score (strictly higher: the first of equal
//! scores, objects before vehicles) is told:
//!
//! * an object: its physics (event 80 `sync_object_physics`) to every
//!   player, wherever he is;
//! * a vehicle: its whole state block as the server has it now, as a
//!   change (event 46 `delta_update_vehicle_state`) against what each
//!   player within 1000 m who asked for the state (request 41) was last
//!   told, which that player was told from then on - even when nothing
//!   changed (`00 len`). A player further off keeps his baseline.
//!
//! The countdown then starts again at `max(5, 60 * told / 512)`, `told`
//! being the length of the object's blob or of the first change sent;
//! 5 when nothing was. The recordings of the original agree with it run
//! for run (`the_recorded_runs_of_the_original_follow`).

use std::collections::HashMap;

use sw_proto::Event;

use crate::log::{brief, Entry, Level};
use crate::vehicle::Vehicle;

/// Where a player is who may be told: its peer and its place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Watcher {
    pub peer: u16,
    pub at: [f64; 3],
}

/// An object of the world the scheduler tells of: its id, type, a
/// character's `char_type` (`O+296`; 0 for anything else), where it is
/// and its `sync_object_physics`. `event` is `None` for an object that has
/// none of the entities the original tells (`H[0]`, `H[3]`, `H[1]`,
/// `H[4]`): picked, it is told nothing and stays untold (0x1404E9667).
#[derive(Debug, Clone, PartialEq)]
pub struct Synced {
    pub id: u32,
    pub kind: u32,
    pub char_type: u32,
    pub at: [f64; 3],
    pub event: Option<Event>,
}

/// Players further than this (1000 m, squared) are not told a vehicle;
/// their baseline stays, and their next change covers everything since.
pub const REACH_SQUARED: f64 = 1.0e6;
/// The least countdown after a run: a run every 6 ticks at most.
pub const LEAST_COUNTDOWN: u32 = 5;

/// The original's weight for a vehicle whose nearest player is `d2`
/// (squared metres, as `f32`) away: 50, 100, 200, 400 m.
pub fn weight(d2: f32) -> u32 {
    match d2 {
        d if d < 2500.0 => 5,
        d if d < 1.0e4 => 4,
        d if d < 4.0e4 => 3,
        d if d < 1.6e5 => 2,
        _ => 1,
    }
}

/// The weight for an object: 25, 100, 400 m.
pub fn object_weight(d2: f32) -> u32 {
    match d2 {
        d if d < 625.0 => 4,
        d if d < 1.0e4 => 3,
        d if d < 1.6e5 => 2,
        _ => 1,
    }
}

/// The countdown after a run that told `len` bytes.
pub fn countdown(len: usize) -> u32 {
    LEAST_COUNTDOWN.max(60u32.wrapping_mul(len as u32) >> 9)
}

/// Where a vehicle is, for how far the players are from it: its first
/// body when the bodies move each on their own.
pub fn place(vehicle: &Vehicle) -> [f64; 3] {
    vehicle.poses.first().map_or(vehicle.transform.pos, |pose| pose.0)
}

fn distance_squared(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2])
}

/// The nearest player's distance, squared, as the original keeps it: an
/// `f32` minimum starting at `f32::MAX`. `None` when nobody is there.
fn nearest(at: [f64; 3], watchers: &[Watcher]) -> Option<f32> {
    let d2 = watchers.iter().fold(f32::MAX, |m, w| m.min(distance_squared(at, w.at) as f32));
    (d2 < f32::MAX).then_some(d2)
}

/// Whether an object is one the original scores (0x1404E92D9..0x1404E92F6):
/// not a player's character (type 1 with `char_type` 0) - a character
/// kept without its player or an NPC (`char_type` 1 or 2) is - and not
/// types 72 to 75. The original also passes over an object whose movable
/// has its byte `+889` set (0x1404E92C3): one a hand holds, which the
/// session leaves out (`physics::carrying`).
pub fn scored(kind: u32, char_type: u32) -> bool {
    !(kind == 1 && char_type == 0) && !(72..=75).contains(&kind)
}

/// The world's one countdown, and when each object was last told
/// (`O+1248`; a vehicle keeps its own, `S+56`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Scheduler {
    countdown: u32,
    objects_told: sw_core::hash::HashMap<u32, u32>,
    /// The vehicle the last run picked, for the notification after it
    /// (`(*(ctx+168))->vt+40(ctx+168, server, id)` at the end of
    /// `sub_1404E9220`: `ctx+168` is the net tick's 25th argument, the
    /// scene's rope manager, and slot 5 `sub_14042EC20` tells event 185
    /// of its ropes).
    picked: Option<u32>,
}

impl Scheduler {
    /// One tick. Returns who is to be told what.
    pub fn run(&mut self, tick: u32, vehicles: &mut [Vehicle], objects: &[Synced], watchers: &[Watcher]) -> Vec<(u16, Event)> {
        self.picked = None;
        if self.countdown > 0 {
            self.countdown -= 1;
            return Vec::new();
        }
        enum Pick {
            Object(usize),
            Vehicle(usize),
        }
        let mut best = 0u32;
        let mut pick = None;
        for (index, object) in objects.iter().enumerate().filter(|(_, o)| scored(o.kind, o.char_type)) {
            let Some(d2) = nearest(object.at, watchers) else { continue };
            let told = self.objects_told.get(&object.id).copied().unwrap_or(0);
            let score = tick.wrapping_sub(told).wrapping_mul(object_weight(d2));
            if score > best {
                (best, pick) = (score, Some(Pick::Object(index)));
            }
        }
        for (index, vehicle) in vehicles.iter().enumerate() {
            let Some(state) = &vehicle.state else { continue };
            let Some(d2) = nearest(place(vehicle), watchers) else { continue };
            let score = tick.wrapping_sub(state.last_told).wrapping_mul(weight(d2));
            if score > best {
                (best, pick) = (score, Some(Pick::Vehicle(index)));
            }
        }
        let mut out = Vec::new();
        let mut told = 0;
        match pick {
            // Without an entity to tell, nothing: not even when it was told
            // (0x1404E9667), and the countdown is the least.
            Some(Pick::Object(index)) => {
                let object = &objects[index];
                if let Some(event) = &object.event {
                    self.objects_told.insert(object.id, tick);
                    if let Event::SyncObjectPhysics { data, .. } = event {
                        told = data.len();
                    }
                    out.extend(watchers.iter().map(|w| (w.peer, event.clone())));
                }
            }
            Some(Pick::Vehicle(index)) => {
                let vehicle = &mut vehicles[index];
                let (id, at) = (vehicle.id, place(vehicle));
                vehicle.write_state();
                self.picked = Some(id);
                let state = vehicle.state.as_mut().expect("picked with a state");
                state.last_told = tick;
                for w in watchers.iter().filter(|w| distance_squared(w.at, at) < REACH_SQUARED) {
                    if let Some(delta) = state.change_for(w.peer) {
                        if told == 0 {
                            told = delta.len();
                        }
                        if !delta.is_empty() {
                            out.push((w.peer, Event::DeltaUpdateVehicleState { vehicle_id: id, delta }));
                        }
                    }
                }
            }
            None => {}
        }
        self.countdown = countdown(told);
        out
    }

    /// The vehicle this tick's run picked (whether or not a peer was told
    /// of it): the original then has the rope manager tell every peer of
    /// that vehicle's ropes (`sub_14042EC20`).
    pub fn picked(&self) -> Option<u32> {
        self.picked
    }

    /// Ticks until the next run.
    pub fn countdown(&self) -> u32 {
        self.countdown
    }
}

/// NOT the original's, with `--client-no-scripts` only (an experiment):
/// a vehicle whose clients were sent it without its Lua scripts is told
/// its whole state (event 46, a change against what each player was last
/// told, as the scheduler does) to the players within 1000 m who asked for
/// it. A client overwrites the vehicle's whole state with each block
/// (`client_simulation.md` 0.2), slot values included, and with no script
/// of its own nothing moves the scripts' outputs between blocks: what the
/// server's scripts compute reaches the clients at this pass's rate.
///
/// A client reads each block back into the whole vehicle, which costs it
/// in proportion to the block, so for each player on his own:
/// * a block that did not change since he was last told is not sent;
/// * how often a vehicle is due goes by how far he is from it
///   ([`script_period`]): within 200 m every tick for a small block
///   (8 KB at most) and every second tick for a bigger one, three times
///   less often to 500 m, every 15 ticks beyond;
/// * `SW_SCRIPT_STATE_BUDGET` KB (24) of blocks a tick, saved up to eight
///   ticks' worth; the most overdue go first.
///
/// * the vehicle a player sits in (`seated`: peer, vehicle) goes to him
///   every `SW_SCRIPT_STATE_SEATED` ticks (2), first and outside his budget:
///   what he works with (a camera's zoom, its turn) follows his hands.
///
/// At most [`MAX_WRITES`] vehicles' states are written a tick. What it
/// sends is counted for the status line ([`take_script_state_sent`]).
pub fn script_driven(tick: u32, vehicles: &mut [Vehicle], watchers: &[Watcher], seated: &[(u16, u32)]) -> Vec<(u16, Event)> {
    let budget = script_state_budget();
    let cap = budget * 8;
    let mut guard = SCRIPT_STATE_BOOK.lock().unwrap_or_else(|e| e.into_inner());
    let book = guard.get_or_insert_with(Book::default);
    book.tokens.retain(|peer, _| watchers.iter().any(|w| w.peer == *peer));
    for w in watchers {
        let tokens = book.tokens.entry(w.peer).or_insert(0);
        *tokens = (*tokens + budget).min(cap);
    }
    let mut out = Vec::new();
    if watchers.is_empty() {
        return out;
    }
    // How overdue (in sixteenths of its period), the vehicle, the player.
    let mut due: Vec<(u32, usize, u16)> = Vec::new();
    for (index, v) in vehicles.iter().enumerate() {
        if !v.scripts_stripped() {
            continue;
        }
        let Some(state) = &v.state else { continue };
        let (at, len) = (place(v), state.block_len());
        for w in watchers {
            let d2 = distance_squared(w.at, at);
            if d2 >= REACH_SQUARED {
                continue;
            }
            let sits = seated.contains(&(w.peer, v.id));
            let period = if sits { script_state_seated() } else { script_period(d2, len) };
            let since = tick.wrapping_sub(book.last.get(&(v.id, w.peer)).copied().unwrap_or(0));
            if since >= period {
                // The seated vehicle goes before anything else.
                let overdue = if sits { u32::MAX } else { since.saturating_mul(16) / period };
                due.push((overdue, index, w.peer));
            }
        }
    }
    due.sort_by_key(|(overdue, _, _)| std::cmp::Reverse(*overdue));
    let mut written: Vec<usize> = Vec::new();
    let mut bytes = 0u64;
    // Players whose most overdue block is not affordable yet: nothing else
    // goes to them this tick, so that their savings grow until it goes (a
    // big vehicle is not starved by the small ones).
    let mut saving: Vec<u16> = Vec::new();
    for (_, index, peer) in due {
        let sits = seated.contains(&(peer, vehicles[index].id));
        if saving.contains(&peer) && !sits {
            continue;
        }
        let len = vehicles[index].state.as_ref().map_or(0, |s| s.block_len()) as i64;
        let tokens = book.tokens.get(&peer).copied().unwrap_or(0);
        // A block bigger than the savings goes once they are full.
        if !sits && len > tokens && tokens < cap {
            saving.push(peer);
            continue;
        }
        if !written.contains(&index) {
            if written.len() >= MAX_WRITES && !sits {
                continue;
            }
            vehicles[index].write_state();
            written.push(index);
        }
        let vehicle = &mut vehicles[index];
        let id = vehicle.id;
        book.last.insert((id, peer), tick);
        let state = vehicle.state.as_mut().expect("due with a state");
        if !state.differs_for(peer) {
            continue;
        }
        if let Some(delta) = state.change_for(peer) {
            state.last_told = tick;
            if !sits {
                *book.tokens.entry(peer).or_insert(0) -= len;
            }
            bytes += delta.len() as u64;
            book.sent.entry((id, peer)).and_modify(|n| *n += 1).or_insert(1);
            out.push((peer, Event::DeltaUpdateVehicleState { vehicle_id: id, delta }));
        }
    }
    if book.last.len() > 20_000 {
        let ids: std::collections::HashSet<u32> = vehicles.iter().map(|v| v.id).collect();
        book.last.retain(|(id, _), _| ids.contains(id));
    }
    if tick % 60 == 0 && std::env::var_os("SW_SEAT_TRACE").is_some() {
        for v in vehicles.iter() {
            let at = place(v);
            let Some(nearest) = watchers.iter().map(|w| distance_squared(w.at, at).sqrt()).reduce(f64::min) else { continue };
            if nearest > 300.0 {
                continue;
            }
            let len = v.state.as_ref().map(|s| s.block_len());
            let sent: Vec<String> = watchers.iter().map(|w| format!("peer {}: {}", w.peer, book.sent.get(&(v.id, w.peer)).copied().unwrap_or(0))).collect();
            crate::log_info!("send trace: vehicle {} ({:?}) {:.0} m: stripped {}, state {:?} bytes, sent last 60 ticks [{}]", v.id, v.name, nearest, v.scripts_stripped(), len, sent.join(", "));
        }
        book.sent.clear();
    }
    SCRIPT_STATE_SENT.0.fetch_add(out.len() as u64, std::sync::atomic::Ordering::Relaxed);
    SCRIPT_STATE_SENT.1.fetch_add(bytes, std::sync::atomic::Ordering::Relaxed);
    out
}

/// At most this many vehicles' states are written by [`script_driven`] a tick.
pub const MAX_WRITES: usize = 8;

/// Every how many ticks a vehicle with a block of `len` bytes is due for a
/// player `d2` (squared metres) away.
pub fn script_period(d2: f64, len: usize) -> u32 {
    let near = if len <= 8 * 1024 { 1 } else { 2 };
    if d2 < 200.0 * 200.0 {
        near
    } else if d2 < 500.0 * 500.0 {
        near * 3
    } else {
        15
    }
}

/// Each player's savings (bytes of blocks) and when each vehicle was last
/// looked at for him.
#[derive(Default)]
struct Book {
    tokens: std::collections::HashMap<u16, i64>,
    last: std::collections::HashMap<(u32, u16), u32>,
    /// Diagnostics (`SW_SEAT_TRACE`): blocks sent since the last trace.
    sent: std::collections::HashMap<(u32, u16), u32>,
}

static SCRIPT_STATE_BOOK: std::sync::Mutex<Option<Book>> = std::sync::Mutex::new(None);

/// `SW_SCRIPT_STATE_SEATED` (ticks, at least 1), 2 when unset: how often the
/// vehicle a player sits in goes to him.
fn script_state_seated() -> u32 {
    static EVERY: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *EVERY.get_or_init(|| std::env::var("SW_SCRIPT_STATE_SEATED").ok().and_then(|v| v.parse::<u32>().ok()).filter(|v| *v > 0).unwrap_or(2))
}

/// `SW_SCRIPT_STATE_BUDGET` (KB of blocks a tick for each player, at least
/// 1), 24 when unset, in bytes.
fn script_state_budget() -> i64 {
    static BUDGET: std::sync::OnceLock<i64> = std::sync::OnceLock::new();
    *BUDGET.get_or_init(|| std::env::var("SW_SCRIPT_STATE_BUDGET").ok().and_then(|v| v.parse::<i64>().ok()).filter(|v| *v > 0).unwrap_or(24) * 1024)
}

/// The scripts of the vehicles' microprocessors whose stopping has been
/// written down: (microprocessor, script), by vehicle.
#[derive(Debug, Default)]
pub struct Stopped(HashMap<u32, Vec<(usize, usize)>>);

/// Stopped scripts of one vehicle that are written down.
const STOPPED_SHOWN: usize = 10;

impl Stopped {
    /// A line for each script that has stopped on an error since the last
    /// time (a Lua error or the 1000 ms limit latches it, and `onTick` is
    /// never called again for that script), with the vehicle and the
    /// message: with `--client-no-scripts` the server's run is the only one.
    pub fn look(&mut self, vehicles: &[Vehicle]) -> Vec<Entry> {
        let mut lines = Vec::new();
        if self.0.len() > 4096 {
            self.0.retain(|id, _| vehicles.iter().any(|v| v.id == *id));
        }
        for v in vehicles {
            let Some(logic) = &v.logic else { continue };
            let stopped = logic.chips().iter().enumerate().flat_map(|(c, chip)| {
                chip.scripts().iter().enumerate().filter_map(move |(s, script)| Some((c, s, script.error()?)))
            });
            for (c, s, error) in stopped {
                let known = self.0.entry(v.id).or_default();
                if known.len() > STOPPED_SHOWN {
                    break;
                }
                if known.contains(&(c, s)) {
                    continue;
                }
                known.push((c, s));
                let name = brief(v.name.as_bytes(), 64);
                lines.push(Entry::new(Level::Warn, if known.len() > STOPPED_SHOWN {
                    format!("vehicle {} ({name}): more of its scripts stopped", v.id)
                } else {
                    let error: String = error.chars().take(300).collect();
                    format!("vehicle {} ({name}): script {s} of microprocessor {c} stopped: {error}", v.id)
                }));
            }
        }
        lines
    }
}

/// `--scripts-near <m>` (not the original's; 0 = off): a vehicle's Lua
/// scripts go only to the players within that many metres of it.
pub static SCRIPTS_NEAR: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// [`SCRIPTS_NEAR`] in metres; 0 when off.
pub fn scripts_near() -> f64 {
    f64::from(SCRIPTS_NEAR.load(std::sync::atomic::Ordering::Relaxed))
}

/// Which kind of a vehicle with scripts each peer was given: (vehicle,
/// peer) -> with its scripts.
static GIVEN: std::sync::Mutex<Option<std::collections::HashMap<(u32, u16), bool>>> = std::sync::Mutex::new(None);

/// A peer was given a vehicle that has scripts, `full` with them.
pub fn note_given(vehicle: u32, peer: u16, full: bool) {
    let mut guard = GIVEN.lock().unwrap_or_else(|e| e.into_inner());
    guard.get_or_insert_with(Default::default).insert((vehicle, peer), full);
}

/// Who spawned each vehicle from a workbench (vehicle -> peer): with
/// `--scripts-near` he gets it with its scripts wherever he is, so that a
/// drone or a missile works for its pilot however far it flies.
static OWNERS: std::sync::Mutex<Option<std::collections::HashMap<u32, u64>>> = std::sync::Mutex::new(None);

/// The account of each peer online, so a vehicle stays its spawner's when he
/// rejoins under another peer number.
static ACCOUNTS: std::sync::Mutex<Option<std::collections::HashMap<u16, u64>>> = std::sync::Mutex::new(None);

pub fn note_account(peer: u16, account: u64) {
    let mut guard = ACCOUNTS.lock().unwrap_or_else(|e| e.into_inner());
    guard.get_or_insert_with(Default::default).insert(peer, account);
}

fn account_of(peer: u16) -> Option<u64> {
    let guard = ACCOUNTS.lock().unwrap_or_else(|e| e.into_inner());
    guard.as_ref().and_then(|a| a.get(&peer).copied())
}

/// Who spawned the vehicle (every grid of the build): he gets it whole
/// wherever he is (`--scripts-near`).
pub fn note_owner(vehicle: u32, peer: u16) {
    let Some(account) = account_of(peer) else { return };
    let mut guard = OWNERS.lock().unwrap_or_else(|e| e.into_inner());
    let owners = guard.get_or_insert_with(Default::default);
    if owners.len() > 50_000 {
        owners.clear();
    }
    owners.insert(vehicle, account);
}

/// Whether the build is small enough for its spawner to keep it whole
/// wherever he is: any size unless `SW_OWNER_WHOLE_KB` sets a limit.
pub fn small_for_owner(len: usize) -> bool {
    static MAX: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    len < *MAX.get_or_init(|| std::env::var("SW_OWNER_WHOLE_KB").ok().and_then(|v| v.parse::<usize>().ok()).map_or(usize::MAX, |kb| kb * 1024))
}

/// Whether the peer spawned the vehicle (by his account, when this run knows).
pub fn owned_by(vehicle: u32, peer: u16) -> bool {
    let Some(account) = account_of(peer) else { return false };
    let guard = OWNERS.lock().unwrap_or_else(|e| e.into_inner());
    guard.as_ref().and_then(|o| o.get(&vehicle)).is_some_and(|a| *a == account)
}

/// The players who hold the vehicle without its scripts (`--scripts-near`).
pub fn stripped_for(vehicle: u32) -> Vec<u16> {
    let guard = GIVEN.lock().unwrap_or_else(|e| e.into_inner());
    guard.as_ref().map_or_else(Vec::new, |g| g.iter().filter(|((v, _), full)| *v == vehicle && !**full).map(|((_, p), _)| *p).collect())
}

/// With `--scripts-near`, every 30 ticks: a player who holds a vehicle
/// without its scripts and has come within the distance, or holds it with
/// them and has gone beyond twice the distance, is given another copy of it
/// (`crate::alias::begin_swap`); his client asks for its data (request 27,
/// [`Vehicle::data_for_at`]) and gets the kind that fits. `ropes` gives the
/// events of the ropes, nets and sails on a vehicle. What is to be logged of
/// it is returned, with the peer it is about.
pub fn reload_by_distance(tick: u32, vehicles: &[Vehicle], watchers: &[Watcher], ropes: impl Fn(u32) -> Vec<Event>) -> Vec<(u16, Entry)> {
    let near = scripts_near();
    let mut lines = Vec::new();
    if near <= 0.0 || tick % 30 != 0 || watchers.is_empty() {
        return lines;
    }
    let far = near * 2.0;
    let mut guard = GIVEN.lock().unwrap_or_else(|e| e.into_inner());
    let given = guard.get_or_insert_with(Default::default);
    for v in vehicles.iter().filter(|v| v.has_far_copy()) {
        let at = place(v);
        for w in watchers {
            let Some(&full) = given.get(&(v.id, w.peer)) else { continue };
            // Its spawner keeps a small one whole wherever he goes.
            if owned_by(v.id, w.peer) && small_for_owner(v.state.as_ref().map_or(0, |s| s.block_len())) {
                continue;
            }
            let d = distance_squared(w.at, at).sqrt();
            if (!full && d < near) || (full && d > far) {
                // The new copy loads under a number of its own while the
                // old one stays (`crate::alias`).
                if crate::alias::begin_swap(w.peer, v.id, v.added(false), &ropes(v.id)).is_none() {
                    continue;
                }
                given.remove(&(v.id, w.peer));
                let kind = if full { "without" } else { "with" };
                let text = format!("scripts near: vehicle {} goes to peer {} {kind} its scripts ({d:.0} m)", v.id, w.peer);
                lines.push((w.peer, Entry::new(Level::Info, text)));
            }
        }
    }
    if given.len() > 10_000 {
        let ids: std::collections::HashSet<u32> = vehicles.iter().map(|v| v.id).collect();
        given.retain(|(id, _), _| ids.contains(id));
    }
    lines
}

/// Blocks and bytes [`script_driven`] has sent since this was last taken.
static SCRIPT_STATE_SENT: (std::sync::atomic::AtomicU64, std::sync::atomic::AtomicU64) =
    (std::sync::atomic::AtomicU64::new(0), std::sync::atomic::AtomicU64::new(0));

/// Blocks and bytes the script-state pass sent since the last call.
pub fn take_script_state_sent() -> (u64, u64) {
    (
        SCRIPT_STATE_SENT.0.swap(0, std::sync::atomic::Ordering::Relaxed),
        SCRIPT_STATE_SENT.1.swap(0, std::sync::atomic::Ordering::Relaxed),
    )
}

#[cfg(test)]
mod recorded;

#[cfg(test)]
mod tests {
    use super::*;

    /// A vehicle at `at` with a state of `len` zero bytes, given to
    /// `peers` (request 41).
    fn vehicle(id: u32, at: [f64; 3], len: usize, peers: &[u16]) -> Vehicle {
        let mut v = crate::vehicle::tests::small(id);
        v.transform.pos = at;
        let mut state = crate::vehicle::VehicleState::for_tests(len);
        for peer in peers {
            state.given(*peer);
        }
        v.state = Some(state);
        v
    }

    /// The scripts of a vehicle that stop are written down once, and not
    /// all of them when they are many: a document of 15 MB has thousands.
    #[test]
    fn the_first_scripts_that_stop_are_written_down_once() {
        use sw_core::definition::{ComponentDefinition, Voxel, CLASS_MICROPROCESSOR};
        let mut catalog = sw_core::definition::Catalog::empty();
        let voxels = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("microprocessor", ComponentDefinition { class: CLASS_MICROPROCESSOR, voxels, ..Default::default() });
        let mut with = |id: u32, scripts: u32| {
            let parts: String = (0..scripts).map(|k| format!("<c type=\"56\"><object id=\"{}\" script=\"nothing.at = {k}\"/></c>", 10 + k)).collect();
            let text = format!(
                "<vehicle><bodies><body><components><c d=\"microprocessor\"><o r=\"1,0,0,0,1,0,0,0,1\"><microprocessor_definition width=\"1\" length=\"1\"><nodes/>\
                 <group><components>{parts}</components><components_bridge/></group></microprocessor_definition><vp/></o></c></components></body></bodies><logic_node_links/></vehicle>"
            );
            let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
            let logic = definition.logic.take();
            Vehicle { definition, logic, name: "x".repeat(8000), ..crate::vehicle::tests::small(id) }
        };
        let mut vehicles = vec![with(1, 2), with(2, 30)];
        let mut stopped = Stopped::default();
        let lines = stopped.look(&vehicles);
        assert_eq!(lines.len(), 2 + STOPPED_SHOWN + 1, "{lines:?}");
        assert!(lines[1].text.contains("script 1 of microprocessor 0 stopped: "), "{lines:?}");
        assert!(lines.last().unwrap().text.ends_with(": more of its scripts stopped"));
        assert!(lines.iter().all(|line| line.text.len() < 500));
        assert!(stopped.look(&vehicles).is_empty());
        vehicles.push(with(3, 1));
        assert_eq!(stopped.look(&vehicles).len(), 1);
    }

    /// Sets the first `n` bytes of a vehicle's block to `value`.
    fn change(v: &mut Vehicle, n: usize, value: u8) {
        v.state.as_mut().unwrap().block_mut()[..n].fill(value);
    }

    fn near(peer: u16) -> Watcher {
        Watcher { peer, at: [10.0, 0.0, 0.0] }
    }

    fn deltas(told: &[(u16, Event)]) -> Vec<(u16, u32, Vec<u8>)> {
        told.iter()
            .map(|(peer, e)| match e {
                Event::DeltaUpdateVehicleState { vehicle_id, delta } => (*peer, *vehicle_id, delta.clone()),
                other => panic!("{other:?}"),
            })
            .collect()
    }

    #[test]
    fn a_vehicle_is_told_even_unchanged_and_the_countdown_follows_what_was_told() {
        let mut vehicles = vec![vehicle(1, [0.0; 3], 446, &[7])];
        let mut s = Scheduler::default();
        // Nobody there: an empty run, 5 ticks without.
        assert!(s.run(100, &mut vehicles, &[], &[]).is_empty());
        assert_eq!((s.countdown(), s.picked()), (5, None));
        for tick in 101..106 {
            assert!(s.run(tick, &mut vehicles, &[], &[near(7)]).is_empty());
            assert_eq!(s.picked(), None);
        }
        // Unchanged: "446 bytes as they were", as the recordings have it;
        // the vehicle picked is what the rope manager is told of
        // (`sub_14042EC20`), on this tick only.
        let told = s.run(106, &mut vehicles, &[], &[near(7)]);
        assert_eq!(deltas(&told), [(7, 1, vec![0, 0xBE, 1, 0, 0])]);
        assert_eq!((s.countdown(), s.picked()), (5, Some(1)));
        assert!(s.run(107, &mut vehicles, &[], &[near(7)]).is_empty());
        assert_eq!(s.picked(), None);
        // The first 300 bytes changed: a change of 310 bytes, 36 ticks
        // without.
        change(&mut vehicles[0], 300, 9);
        for tick in 108..112 {
            assert!(s.run(tick, &mut vehicles, &[], &[near(7)]).is_empty());
        }
        let told = s.run(112, &mut vehicles, &[], &[near(7)]);
        assert_eq!(told.len(), 1);
        assert_eq!((deltas(&told)[0].2.len(), s.countdown()), (310, 36));
        // The same tick a second time scores 0 and is never picked.
        let mut again = Scheduler::default();
        assert!(again.run(112, &mut vehicles, &[], &[near(7)]).is_empty());
    }

    #[test]
    fn the_nearer_and_the_longer_untold_go_first() {
        // Equally long untold: the one within 50 m before the one 300 m off.
        let mut vehicles = vec![vehicle(1, [300.0, 0.0, 0.0], 10, &[7]), vehicle(2, [0.0; 3], 10, &[7])];
        let mut s = Scheduler::default();
        let told = s.run(600, &mut vehicles, &[], &[near(7)]);
        assert_eq!(deltas(&told)[0].1, 2);
        // Told at 600, the near one scores 5 x 6 at 606 against the far
        // one's 2 x 606: the far one goes.
        for tick in 601..606 {
            assert!(s.run(tick, &mut vehicles, &[], &[near(7)]).is_empty());
        }
        let told = s.run(606, &mut vehicles, &[], &[near(7)]);
        assert_eq!(deltas(&told)[0].1, 1);
        // Equal scores: the first in the list.
        let mut vehicles = vec![vehicle(1, [0.0; 3], 10, &[7]), vehicle(2, [0.0; 3], 10, &[7])];
        let told = Scheduler::default().run(50, &mut vehicles, &[], &[near(7)]);
        assert_eq!(deltas(&told)[0].1, 1);
    }

    #[test]
    fn only_who_asked_and_is_within_1000_m_is_told_and_the_others_keep_their_baseline() {
        // 7 and 8 asked, 9 did not; 8 is 1.2 km off.
        let mut vehicles = vec![vehicle(1, [0.0; 3], 100, &[7, 8])];
        let far = Watcher { peer: 8, at: [1200.0, 0.0, 0.0] };
        let mut s = Scheduler::default();
        change(&mut vehicles[0], 1, 1);
        let told = s.run(10, &mut vehicles, &[], &[near(7), far, near(9)]);
        assert_eq!(told.iter().map(|t| t.0).collect::<Vec<_>>(), [7]);
        // 8 comes near: it is told the first change with the second.
        change(&mut vehicles[0], 2, 3);
        for tick in 11..16 {
            s.run(tick, &mut vehicles, &[], &[]);
        }
        let told = deltas(&s.run(16, &mut vehicles, &[], &[near(7), near(8), near(9)]));
        assert_eq!(told.iter().map(|d| d.0).collect::<Vec<_>>(), [7, 8]);
        let zero = vec![0u8; 100];
        let mut once = zero.clone();
        once[0] = 1;
        let seven = sw_proto::delta::apply(&once, &told[0].2).unwrap();
        let eight = sw_proto::delta::apply(&zero, &told[1].2).unwrap();
        assert_eq!((seven.clone(), &seven[..3]), (eight, &[3u8, 3, 0][..]));
    }

    #[test]
    fn a_change_covers_the_whole_block_a_client_holds() {
        // What a client changed on its own copy (a holder it used) is in
        // the server's block too, and reaches the others with the next
        // change: the original compares whole blocks.
        let mut vehicles = vec![vehicle(1, [0.0; 3], 20, &[7])];
        vehicles[0].state.as_mut().unwrap().block_mut()[15] = 4;
        let told = deltas(&Scheduler::default().run(10, &mut vehicles, &[], &[near(7)]));
        assert_eq!(told[0].2, [&[0u8, 15, 0, 0, 0][..], &[1, 1, 0, 0, 0, 4], &[0, 4, 0, 0, 0]].concat());
    }

    fn object(id: u32, kind: u32, at: [f64; 3]) -> Synced {
        Synced { id, kind, char_type: 0, at, event: Some(Event::SyncObjectPhysics { object_id: id, data: vec![id as u8; 64] }) }
    }

    #[test]
    fn characters_without_a_player_are_told_and_an_object_with_nothing_to_tell_holds_the_runs() {
        // A player's character (char_type 0) is passed over, one kept
        // without its player (1) is told.
        assert!(!scored(1, 0) && scored(1, 1) && scored(1, 2) && scored(0, 0) && !scored(72, 0) && !scored(75, 1) && scored(76, 0));
        let kept = Synced { char_type: 1, ..object(5, 1, [0.0; 3]) };
        let told = Scheduler::default().run(100, &mut [], &[object(4, 1, [0.0; 3]), kept], &[near(7)]);
        assert!(matches!(&told[..], [(7, Event::SyncObjectPhysics { object_id: 5, .. })]), "{told:?}");
        // An object with none of the entities that are told: picked, it is
        // told nothing and stays untold, so it is picked at every run, 6
        // ticks apart, and the vehicle beside it is never told.
        let mute = Synced { event: None, ..object(6, 0, [0.0; 3]) };
        // (The vehicle was told at 99: 5 x (t - 99) stays below the
        // object's 4 x t until long after 200.)
        let mut vehicles = vec![vehicle(1, [0.0; 3], 10, &[7])];
        vehicles[0].state.as_mut().unwrap().last_told = 99;
        let mut s = Scheduler::default();
        for tick in 100..200 {
            assert!(s.run(tick, &mut vehicles, std::slice::from_ref(&mute), &[near(7)]).is_empty(), "at {tick}");
        }
        // Without it the vehicle is told at the next run.
        let runs = (200..206).map(|tick| s.run(tick, &mut vehicles, &[], &[near(7)]).len()).sum::<usize>();
        assert_eq!(runs, 1);
    }

    #[test]
    fn objects_compete_and_are_told_to_everybody() {
        let objects = [object(1, 1, [0.0; 3]), object(2, 72, [0.0; 3]), object(3, 0, [5000.0, 0.0, 0.0]), object(4, 24, [0.0; 3])];
        let mut vehicles = vec![vehicle(9, [0.0; 3], 10, &[7])];
        let watchers = [near(7), Watcher { peer: 8, at: [3000.0, 0.0, 0.0] }];
        let mut s = Scheduler::default();
        // At 100 the near object (4 x 100) loses to the vehicle (5 x 100).
        let told = s.run(100, &mut vehicles, &objects, &watchers);
        assert!(matches!(&told[..], [(7, Event::DeltaUpdateVehicleState { vehicle_id: 9, .. })]), "{told:?}");
        for tick in 101..106 {
            s.run(tick, &mut vehicles, &objects, &watchers);
        }
        // Then object 4 (4 x 106 against 5 x 6), to both players, 64 bytes:
        // the next run 8 ticks later.
        let told = s.run(106, &mut vehicles, &objects, &watchers);
        assert_eq!(told.iter().map(|t| t.0).collect::<Vec<_>>(), [7, 8]);
        assert!(told.iter().all(|t| matches!(t.1, Event::SyncObjectPhysics { object_id: 4, .. })));
        assert_eq!(s.countdown(), 7);
        // Characters and types 72..75 are never picked; the far object (1
        // x 114) goes before the vehicle (5 x 14) and object 4 (4 x 8).
        for tick in 107..114 {
            assert!(s.run(tick, &mut vehicles, &objects, &watchers).is_empty());
        }
        let told = s.run(114, &mut vehicles, &objects, &watchers);
        assert!(matches!(told[0].1, Event::SyncObjectPhysics { object_id: 3, .. }), "{told:?}");
    }

    /// Tells a vehicle whose block changes so that each change is as long
    /// as the original's were, and checks the ticks it is told in against
    /// the original's.
    fn replay(recorded: &[(u32, usize)]) {
        let len = 14_067;
        let mut vehicles = vec![vehicle(1, [0.0; 3], len, &[7])];
        let mut s = Scheduler::default();
        let (first, last) = (recorded[0].0, recorded[recorded.len() - 1].0);
        let mut next = 0;
        let mut value = 1u8;
        for tick in first..=last {
            // The change the original sent next: n bytes in the middle
            // of the block make a change of n + 15 bytes; nothing
            // changed, 5.
            if next < recorded.len() && recorded[next].1 > 5 {
                let n = recorded[next].1 - 15;
                vehicles[0].state.as_mut().unwrap().block_mut()[100..100 + n].fill(value);
            }
            let told = s.run(tick, &mut vehicles, &[], &[near(7)]);
            if told.is_empty() {
                continue;
            }
            let [(7, Event::DeltaUpdateVehicleState { delta, .. })] = &told[..] else { panic!("{told:?}") };
            assert_eq!((tick, delta.len()), recorded[next], "told at {tick}");
            next += 1;
            value = value.wrapping_add(1).max(1);
        }
        assert_eq!(next, recorded.len());
    }

    #[test]
    fn the_recorded_runs_of_the_original_follow() {
        // The tractor driven (preset_tractor_drive2, 2026-11-17): event 46
        // tick and length, between the runs in which objects were told.
        replay(&[(2956, 1627), (3147, 1630), (3339, 1688), (3537, 1744), (3742, 1720), (3944, 1725)]);
        replay(&[(4155, 1513), (4333, 1511), (4511, 1750), (4717, 1644), (4910, 1647)]);
        // The winch (preset_tractor_winch2).
        replay(&[(18585, 1474), (18758, 1412), (18924, 1449), (19094, 1449), (19264, 1445)]);
        // A mission vehicle (mission_locations_vehicle_536_drive2).
        replay(&[(6776, 627), (6850, 623), (6924, 623), (6998, 623)]);
        // The sailboat afloat (preset_sailboat_float, the `state` lines of
        // the 10:40 run): three to four kilobytes, every 6 to 7 seconds.
        replay(&[(15394, 3451), (15799, 3299), (16186, 3302), (16573, 3306), (16961, 3213)]);
        // An AI vehicle alone near the player (weapons_ai_vehicle_401_drive,
        // 12:21): one changed byte or two every 6 ticks, and when its
        // driven parts' state is told whole, a pause as long as that.
        replay(&[
            (21261, 16), (21267, 16), (21273, 16), (21279, 16), (21285, 16), (21291, 16), (21297, 16), (21303, 2438), (21589, 16), (21595, 16), (21601, 16),
            (21607, 17), (21613, 17), (21619, 17), (21625, 17), (21631, 17), (21637, 2599), (21942, 16), (21948, 16), (21954, 16), (21960, 17), (21966, 17),
            (21972, 17), (21978, 17), (21984, 17), (21990, 2718), (22309, 16), (22315, 16), (22321, 16), (22327, 16), (22333, 16), (22339, 16), (22345, 16),
            (22351, 16), (22357, 2718), (22676, 18), (22682, 18), (22688, 18), (22694, 18), (22700, 18), (22706, 18), (22712, 18), (22718, 18), (22724, 3029),
        ]);
    }

    #[test]
    fn the_countdown_and_the_weights_are_the_originals() {
        assert_eq!((countdown(0), countdown(5), countdown(64), countdown(512), countdown(2048)), (5, 5, 7, 60, 240));
        // 50, 100, 200, 400 m.
        let weights = [0.0, 2499.0, 2500.0, 9999.0, 39999.0, 1.59e5, 1.6e5, 1.0e7].map(weight);
        assert_eq!(weights, [5, 5, 4, 4, 3, 2, 1, 1]);
        let weights = [0.0, 624.0, 625.0, 9999.0, 1.0e4, 1.59e5, 1.6e5].map(object_weight);
        assert_eq!(weights, [4, 4, 3, 3, 2, 2, 1]);
    }
}

/// How many things each list has, for the long run.
#[cfg(test)]
pub(crate) fn sizes() -> Vec<(&'static str, usize)> {
    vec![
        ("sparse.GIVEN", GIVEN.lock().unwrap().as_ref().map_or(0, |g| g.len())),
        ("sparse.OWNERS", OWNERS.lock().unwrap().as_ref().map_or(0, |g| g.len())),
        ("sparse.ACCOUNTS", ACCOUNTS.lock().unwrap().as_ref().map_or(0, |g| g.len())),
    ]
}

#[cfg(test)]
impl Scheduler {
    pub(crate) fn told_len(&self) -> usize {
        self.objects_told.len()
    }
}
