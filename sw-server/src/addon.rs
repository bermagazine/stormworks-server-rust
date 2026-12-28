//! Addons on the server: the `script.lua` of each playlist, run with the
//! `server.*` functions (`reference/notes/addon_lua.md`).
//!
//! The scripts themselves are [`sw_script::addon`]; this is the game they
//! see. A part of [`Sessions`], as a module of its own: what happens in the
//! game is noted where it happens (`addon_event` and the like), and the
//! callbacks run at the end of the tick, in order, before the tick's
//! packets go out - `onTick(1)` among them. What an addon does there acts at
//! once: a vehicle it spawns is there for the next line of its script, and
//! the `onVehicleSpawn` that follows is called in the same pass.
//!
//! What the game does not have yet, the functions of `server` do not do;
//! they answer as the original answers when it fails.

use std::collections::VecDeque;
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

use sw_script::addon::{Access, AiRecord, AiSet, TileInventory};
use sw_script::addon::{AddonInfo, Addons, Arg, VehicleComponents, ComponentData, ComponentKey, ComponentList, ComponentSpawn, ComponentValues, VehicleSet, FishHotspot, FishKind, Host, Matrix, VehicleFlag, Note, Player, Setting, SeatControls, SpawnedComponent, Tile, Told, VehicleButtonValue, VehicleData, ObjectData, Volcano};
use sw_script::playlist::Component;

use super::{send_event, Peer, PeerState, Sessions};
use crate::config::ServerConfig;
use sw_proto::{Event, Object, PoolItem, Transform};

/// Callbacks run in one tick at most, beyond `onTick`; what is left waits
/// for the next tick (an addon that spawns a vehicle in each
/// `onVehicleSpawn` must not hold the tick up for ever).
const CALLBACKS_PER_TICK: usize = 256;

type Callback = (&'static str, Vec<Arg>);

/// The callbacks to call, each kind in the order it happened. v1.15.33
/// calls most of them at once, and queues others (`world+416`) for one round
/// right before the `onTick`s (`sub_14052E1D0`, from `sub_140613750` line
/// 1418), so after all of those: loads and unloads, and the teleports and
/// spawns of `server.setVehiclePos`, `spawnVehicle` and the like. Which it
/// is hangs on who calls, not on the callback: a workbench's and an addon
/// component's spawn (`sub_140654240`, `sub_140600D70`) and a vehicle sent
/// back to its workbench (`sub_140657B70`) are told at once.
/// Measured: a respawn's two drops, `onPlayerRespawn`, then `onObjectLoad`
/// twice.
#[derive(Default)]
struct Waiting {
    at_once: VecDeque<Callback>,
    queued: VecDeque<Callback>,
}

impl Waiting {
    fn next(&mut self) -> Option<Callback> {
        self.at_once.pop_front().or_else(|| self.queued.pop_front())
    }

    fn len(&self) -> usize {
        self.at_once.len() + self.queued.len()
    }
}

/// Scene slot +656: sub_1405B0EC0 -> sub_140483230 (1.15.27).
/// The two original grids are 256x256 at (0,0,0) and 96x96 at
/// (200,80000,0); lookup chooses the grid from the query X.
fn nearest_tile_transform(
    tiles: impl IntoIterator<Item = (i32, i32, String)>,
    at: [f64; 3],
    name: &str,
    range: f32,
) -> Option<[f64; 3]> {
    let cx = (at[0] * 0.001 + 0.5).floor() as i32;
    let cz = (at[2] * 0.001 + 0.5).floor() as i32;
    let upper = (i64::from(cx) * 1000) as f32 > 156_000.0;
    let (min_x, max_x, min_z, max_z, y) = if upper {
        (152, 247, -48, 47, 80_000.0)
    } else {
        (-128, 127, -128, 127, 0.0)
    };
    let radius = ((f64::from(range) / 1000.0).abs() as i64).min(i64::from(i32::MAX));
    let (cx, cz) = (i64::from(cx), i64::from(cz));
    let mut best: Option<(f32, i32, i32)> = None;
    for (x, z, tile_name) in tiles {
        let (ix, iz) = (i64::from(x), i64::from(z));
        if tile_name != name
            || x < min_x || x > max_x || z < min_z || z > max_z
            || (ix - cx).abs() > radius || (iz - cz).abs() > radius
        {
            continue;
        }
        let dx = (at[0] - f64::from((x as f32) * 1000.0)) as f32;
        let dz = (at[2] - f64::from((z as f32) * 1000.0)) as f32;
        let distance = dx * dx + dz * dz;
        // The original scans X ascending, Z ascending, replacing only for
        // a strictly smaller f32 distance.
        if distance < f32::MAX
            && best.is_none_or(|(d, bx, bz)| distance < d || (distance == d && (x, z) < (bx, bz)))
        {
            best = Some((distance, x, z));
        }
    }
    best.map(|(_, x, z)| [f64::from(x) * 1000.0, y, f64::from(z) * 1000.0])
}

/// Where `server.setVehiclePos` and its kin put a vehicle that was at
/// `old` (`sub_1405A8710` set, `sub_1405A7BB0` move): without the space DLC
/// x and z kept within 128 km and the height within -1000 and 10000; for a
/// `Safe` one, for every other vehicle (in the ring's order) within 100 m
/// of where it is going (an f32 squared distance), 100 m further along the
/// line from that vehicle's place to the old place's other side - the
/// direction from `old` to it, taken away. The sums are in each
/// function's order.
fn placed_matrix(at: Matrix, old: [f64; 3], id: u32, others: impl Iterator<Item = (u32, [f64; 3])>, space: bool, moving: bool, safe: bool) -> Matrix {
    let mut m = at;
    if !space {
        m[12] = m[12].max(-128_000.0).min(128_000.0);
        m[13] = m[13].max(-1000.0).min(10_000.0);
        m[14] = m[14].max(-128_000.0).min(128_000.0);
    }
    if safe {
        for (other, p) in others {
            if other == id {
                continue;
            }
            let (x, y, z) = (m[12], m[13], m[14]);
            let near = if moving {
                ((p[1] - y) * (p[1] - y) + (p[0] - x) * (p[0] - x)) + (p[2] - z) * (p[2] - z)
            } else {
                ((p[0] - x) * (p[0] - x) + (p[1] - y) * (p[1] - y)) + (p[2] - z) * (p[2] - z)
            };
            if (near as f32) >= 10_000.0 {
                continue;
            }
            let d = [p[0] - old[0], p[1] - old[1], p[2] - old[2]];
            let squared = if moving { (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2] } else { (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2] };
            let length = squared.sqrt();
            let unit = if length <= 0.0 { [1.0, 0.0, 0.0] } else { [d[0] / length, d[1] / length, d[2] / length] };
            m[12] = x - unit[0] * 100.0;
            m[13] = y - unit[1] * 100.0;
            m[14] = z - unit[2] * 100.0;
        }
    }
    m
}

/// The name of a peer-ring record whose join has not been accepted
/// (`sub_140172150`).
const UNNAMED_CLIENT: &str = "unnamed client";
/// The name of the server's own peer 0 (`sub_140171740`).
const OWN_PEER: &str = "Server";
/// What follows each message of an addon's failure (`sub_1404FAE30`).
const RELOAD_HINT: &[u8] = b"If your game has recently updated; ?reload_scripts may fix errors in the default scripts!";

/// A peer's admin and auth flags as the original's record holds them
/// (`peer+162`, `peer+163`): set from the lists only at `c2s_set_loaded`
/// (`sub_1406961B0`), false while the client loads.
fn ring_flags(p: &Peer) -> (bool, bool) {
    if p.state == PeerState::Loaded {
        (p.is_admin, p.is_auth)
    } else {
        (false, false)
    }
}

/// The arguments of `onPlayerJoin`, `onPlayerLeave` and `onPlayerDie`:
/// steam_id, name, peer_id, is_admin, is_auth (`sub_1404C3B40`).
pub(super) fn player_args(p: &Peer) -> Vec<Arg> {
    let (admin, auth) = ring_flags(p);
    vec![
        Arg::Int(p.account_id as i64),
        Arg::Text(String::from_utf8_lossy(&p.name).into_owned()),
        Arg::Int(i64::from(p.peer_id)),
        Arg::Bool(admin),
        Arg::Bool(auth),
    ]
}

/// The addons of a server and what their functions keep.
pub struct AddonHost {
    addons: Addons,
    state: State,
}

impl AddonHost {
    /// The settings' `day_length` (`S+0`) changed: `getGameSettings` reads
    /// it for `day_length` and, as the original does (0x1404B7A89), for
    /// `night_length` too.
    pub(super) fn set_day_length(&mut self, minutes: u32) {
        for (key, value) in &mut self.state.settings {
            if matches!(*key, "day_length" | "night_length") {
                *value = Setting::Number(f64::from(minutes));
            }
        }
    }
}

impl std::fmt::Debug for AddonHost {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "AddonHost {{ {} addon(s), {} callback(s) waiting }}", self.addons.len(), self.state.pending.len())
    }
}

struct State {
    pending: Waiting,
    map_ids: i64,
    settings: Vec<(&'static str, Setting)>,
    dlc: [bool; 3],
    started: Instant,
    /// The zones of the world (`game+763032`).
    zones: Arc<Vec<sw_script::playlist::Zone>>,
    /// The path nodes the environment locations placed (`grid+264`), and
    /// the graph made of them after the `onCreate`s (`sub_140613030`).
    nodes: Arc<Vec<sw_core::path_graph::PlacedNode>>,
    paths: Option<sw_core::path_graph::PathGraph>,
    /// A tick has passed: the volcanoes have found their tiles (`+144`,
    /// 0x140547AD0) and `getVolcanos` lists them.
    volcanoes_found: bool,
    /// Ticks until the server's own peer joins; 0 once it has.
    own_join_in: u8,
    /// What the vehicle setters queued (the ring at `game+496`), in order.
    sets: Vec<QueuedSet>,
    /// The `network_name` (`obj+1224`) of the objects addons spawned
    /// that have one (the display name of an object component).
    object_names: sw_core::hash::HashMap<u32, String>,
    /// The AI fields scripts set on objects (`obj+944..+988`), by id;
    /// an object not here has the constructor's.
    ai: sw_core::hash::HashMap<u32, AiRecord>,
    /// `server.httpGet`'s requests (`game+440`).
    http: crate::http::Requests,
    /// The last reply to each polled request ([`POLLED`]), by port and
    /// request: one that is the same again is not logged.
    polled: sw_core::hash::HashMap<(u32, Vec<u8>), Vec<u8>>,
    /// The places `setCreatureMoveTarget` gave creatures (their AI's
    /// `+984..+1000`), by object id; nothing walks there (the creatures'
    /// AI is not ported).
    creature_targets: sw_core::hash::HashMap<u32, [f64; 3]>,
    /// The teams `setAIVehicleTeam` gave vehicle records (`V+352`), by id.
    vehicle_teams: sw_core::hash::HashMap<u32, u32>,
}

/// Requests an addon sends every few seconds (a server's manager asks
/// `/api/tasks/get/<server>` every 2 s): logged only when their reply
/// changes.
const POLLED: &[u8] = b"/api/tasks/get/";

/// How much of an http reply the log shows.
const HTTP_REPLY_SHOWN: usize = 200;

fn polled(request: &[u8]) -> bool {
    request.windows(POLLED.len()).any(|w| w == POLLED)
}

/// Bytes for the log: as text, cut at `most` bytes, escaped.
fn shown(bytes: &[u8], most: usize) -> String {
    let text = String::from_utf8_lossy(&bytes[..bytes.len().min(most)]);
    let more = if bytes.len() > most { "..." } else { "" };
    format!("{text:?}{more}")
}

/// What an addon's admin function changed of the configuration's lists,
/// for the server to apply (`sub_140170010` saves them with the
/// configuration).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccessChange {
    Ban(u64),
    AddAdmin(u64),
    RemoveAdmin(u64),
    AddAuth(u64),
    RemoveAuth(u64),
}

/// The key of a tile's record (`sub_1405B1020`, `sub_1405B1270`): the
/// cells of x (low half) and z (high half), each `floor(v * 0.001 + 0.5)`
/// taken back through `floor(c * 1000 / 1000 + 0.5)`.
fn tile_key(at: [f64; 3]) -> u64 {
    let cell = |v: f64| {
        let c = (v * 0.001 + 0.5).floor();
        (c * 1000.0 / 1000.0 + 0.5).floor() as i32 as u32
    };
    u64::from(cell(at[0])) | (u64::from(cell(at[2])) << 32)
}

/// One record of the ring at `game+496` (36 bytes, `sub_1406D1DE0`): the
/// component's voxel, the vehicle, its age in ticks, what to do.
#[derive(Debug, Clone, Copy, PartialEq)]
struct QueuedSet {
    voxel: [i32; 3],
    vehicle: u32,
    age: u32,
    set: VehicleSet,
}

/// The class lists of a vehicle object (`sub_1403DCFF0`): each component
/// is in the one its class's vtable cast picks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Listed {
    Seat,
    Button,
    Dial,
    Water,
    Battery,
    Sign,
    Steam,
    Weapon,
    RopeHook,
}

impl Listed {
    /// Every list, in the order `sub_1403DCFF0` asks a component for them.
    const ALL: [Listed; 9] =
        [Listed::Seat, Listed::Button, Listed::Dial, Listed::Water, Listed::Battery, Listed::Sign, Listed::Steam, Listed::Weapon, Listed::RopeHook];

    fn of(list: ComponentList) -> Listed {
        match list {
            ComponentList::Seat => Listed::Seat,
            ComponentList::Button => Listed::Button,
            ComponentList::Sign => Listed::Sign,
            ComponentList::Dial => Listed::Dial,
            ComponentList::Tank => Listed::Water,
            ComponentList::Battery => Listed::Battery,
            ComponentList::Hopper => Listed::Steam,
            ComponentList::Weapon => Listed::Weapon,
            ComponentList::RopeHook => Listed::RopeHook,
        }
    }

    /// Whether a definition's components are in this list: class 1, 8,
    /// 21, 24, 31 with `electric_type` 2 (`def+5104`), 28, 53, 44.
    fn takes(self, d: &sw_core::definition::ComponentDefinition) -> bool {
        match self {
            Listed::Seat => d.class == 1,
            Listed::Button => d.class == 8,
            Listed::Dial => d.class == 21,
            Listed::Water => d.class == 24,
            Listed::Battery => d.class == 31 && d.drive.electric_type == 2,
            Listed::Sign => d.class == 28,
            Listed::Steam => d.class == 53,
            Listed::Weapon => d.class == 44,
            // vt+368 [I: the rope hook, class 48, by its damage setter].
            Listed::RopeHook => d.class == 48,
        }
    }
}

/// The first component of the list with that custom name (the bytes of
/// `comp+168`, so "" finds the first without one) or origin voxel (on any
/// body): its body and its index in the body.
fn find_listed(catalog: &mut sw_core::definition::Catalog, definition: &crate::vehicle::Definition, list: Listed, key: &ComponentKey) -> Option<(u32, usize)> {
    for (body, components) in definition.component_plans.iter().enumerate() {
        for (index, plan) in components.iter().enumerate() {
            let hit = match key {
                ComponentKey::Name(wanted) => plan.custom_name.as_deref().unwrap_or("").as_bytes() == wanted.as_slice(),
                ComponentKey::Voxel(voxel) => plan.position == *voxel,
            };
            if hit && catalog.get(&plan.definition).is_ok_and(|d| list.takes(&d)) {
                return Some((body as u32, index));
            }
        }
    }
    None
}

/// The name a component's table gives (vt+672 `sub_14023D580`): its
/// custom name when it shows one (vt+688), else its definition's
/// localized name (`sub_140231470`: the English text of
/// `def_<file>_name`, the definition's `name`, with " (Deprecated)" for
/// flag bit 29).
fn component_name(plan: &sw_core::blueprint::ComponentPlan, d: &sw_core::definition::ComponentDefinition) -> String {
    match plan.custom_name.as_deref().filter(|n| !n.is_empty()) {
        Some(name) => name.to_owned(),
        None if d.flags & 0x2000_0000 != 0 => format!("{} (Deprecated)", d.name),
        None => d.name.clone(),
    }
}

/// A component's table (its class's vt+1176): the name, its origin voxel
/// and the class's values: those of a new component where this server has
/// none of its own for it.
fn component_data(
    catalog: &mut sw_core::definition::Catalog,
    vehicle: &crate::vehicle::Vehicle,
    seats: &crate::seat::Seats,
    peers: &[Peer],
    list: Listed,
    body: u32,
    index: usize,
) -> Option<ComponentData> {
    let plan = vehicle.definition.component_plans.get(body as usize)?.get(index)?;
    let d = catalog.get(&plan.definition).ok()?;
    let name = component_name(plan, &d);
    let position = plan.position;
    let vehicle_id = vehicle.id;
    let logic = vehicle.logic.as_ref();
    let part = |logic: &sw_core::logic::Logic| logic.parts().iter().find(|p| p.body == body && p.component as usize == index).map(|p| p.kind);
    let values = match list {
        Listed::Seat => {
            let seated = seats.occupant(crate::seat::SeatPlace { vehicle: vehicle_id, body, voxel: position });
            let peer = seated.and_then(|c| peers.iter().find(|p| p.character.as_ref().is_some_and(|o| o.id as u32 == c)).map(|p| p.peer_id));
            ComponentValues::Seat { seated_id: seated.unwrap_or(u32::MAX), seated_peer_id: peer.filter(|p| *p != u16::MAX) }
        }
        Listed::Sign => ComponentValues::Sign,
        Listed::RopeHook => ComponentValues::Plain,
        // `sub_140271940`: by the definition's `button_type` (`def+3444`).
        Listed::Button => {
            let (on, value, value2) = match logic.and_then(part) {
                Some(sw_core::logic::Kind::Button(b)) => (b.button_is_on, b.output_float, b.output_float_2),
                _ => (false, 0.0, 0.0),
            };
            ComponentValues::Button(match d.button_type {
                5 => VehicleButtonValue::Value(value),
                6 => VehicleButtonValue::Values(value, value2),
                _ => VehicleButtonValue::On(on),
            })
        }
        Listed::Dial => match logic.and_then(part) {
            Some(sw_core::logic::Kind::Indicator { value_f32, value_f32_2, .. }) => ComponentValues::Dial(value_f32, value_f32_2),
            _ => ComponentValues::Dial(0.0, 0.0),
        },
        Listed::Water => {
            // `sub_14030C9B0`: litres are the units times 10; a gas slot
            // 60 times more.
            let (v, fluid_type) = match logic.and_then(|l| l.drive().fluids.tank(body, index as u32)) {
                Some((v, fluid_type)) => (*v, fluid_type),
                None => (sw_core::fluid::Volume::empty(0.0), 0),
            };
            const GAS: [bool; 13] = [false, false, false, true, true, false, false, true, false, false, true, true, true];
            let values = std::array::from_fn(|k| if GAS[k] { v.vol[k] * 60.0 * 10.0 } else { v.vol[k] * 10.0 });
            ComponentValues::Tank { value: v.total * 10.0, values, capacity: v.cap * 10.0, fluid_type }
        }
        Listed::Battery => {
            let slot = logic.and_then(|logic| {
                let sw_core::logic::Kind::Cell { cell } = part(logic)? else { return None };
                let drive = logic.drive();
                drive.power.slots.get(drive.cells.get(cell as usize)?.a as usize)
            });
            // `sub_1403151B0`: the charge over (capacity - 10) / capacity,
            // at most 1, and 0 for what is not above 0.
            let charge = slot.map_or(0.0, |slot| slot.p_charge / ((slot.p_capacity - 10.0) / slot.p_capacity));
            ComponentValues::Battery(if charge > 0.0 { charge.min(1.0) } else { 0.0 })
        }
        Listed::Steam => {
            let c = logic.map(|l| l.steam()).and_then(|steam| steam.at(body, position).and_then(|p| steam.parts.get(p as usize)).and_then(|p| steam.c.get(p.c as usize)));
            ComponentValues::Hopper(c.map(|c| (c.counts, c.capacity)))
        }
        Listed::Weapon => {
            let (ammo, capacity) = logic.and_then(|l| l.weapons().ammo_of(body, index as u32)).unwrap_or_default();
            ComponentValues::Weapon(ammo, capacity)
        }
    };
    Some(ComponentData { name, position, values })
}

/// The head of the events of the setters' applies: u16 0xFFFF, u32
/// vehicle, u32 body, the voxel.
fn set_event_head(vehicle: u32, body: u32, voxel: [i32; 3]) -> Vec<u8> {
    let mut b = Vec::with_capacity(40);
    b.extend_from_slice(&0xFFFFu16.to_le_bytes());
    b.extend_from_slice(&vehicle.to_le_bytes());
    b.extend_from_slice(&body.to_le_bytes());
    for v in voxel {
        b.extend_from_slice(&v.to_le_bytes());
    }
    b
}

/// The game as an addon's functions see it.
pub(super) struct Game<'a> {
    pub(super) s: &'a mut Sessions,
}

/// The CRT's `rand()`.
fn rand(seed: &mut u32) -> u32 {
    *seed = seed.wrapping_mul(214_013).wrapping_add(2_531_011);
    (*seed >> 16) & 0x7FFF
}

/// The name in a playlist's `playlist.xml` (`<playlist ... name="...">`).
fn playlist_name(xml: &[u8]) -> Option<String> {
    let head = String::from_utf8_lossy(&xml[..xml.len().min(4096)]);
    let tag = &head[head.find("<playlist")?..];
    let tag = &tag[..tag.find('>')?];
    let at = tag.find(" name=\"")? + 7;
    Some(tag[at..at + tag[at..].find('"')?].to_owned())
}

/// A matrix of where a vehicle is and how it is turned.
fn matrix_of(t: &Transform) -> Matrix {
    let mut m = [0.0; 16];
    for axis in 0..3 {
        let mut unit = [0.0; 3];
        unit[axis] = 1.0;
        let turned = crate::vehicle::rotate(t.rot, unit);
        m[axis * 4..axis * 4 + 3].copy_from_slice(&turned);
    }
    m[12..15].copy_from_slice(&t.pos);
    m[15] = 1.0;
    m
}

/// The player direction in `sub_1404C2400` (`sub_1403EB540`,
/// `sub_1400CA430`, then `sub_1400C8770`). The client angles are yaw, pitch.
fn player_look_direction(look: [f32; 2]) -> [f32; 3] {
    let (yaw_cos, yaw_sin) = (look[0].cos(), look[0].sin());
    let (pitch_cos, pitch_sin) = (look[1].cos(), look[1].sin());
    let yaw = [yaw_cos, 0.0, -yaw_sin, 0.0, 1.0, 0.0, yaw_sin, 0.0, yaw_cos];
    let pitch = [1.0, 0.0, 0.0, 0.0, pitch_cos, pitch_sin, 0.0, -pitch_sin, pitch_cos];
    // The original multiply gives Ry(yaw) * Rx(pitch) in this column-major layout.
    let matrix = [
        ((pitch[1] * yaw[3]) + (pitch[0] * yaw[0])) + (pitch[2] * yaw[6]),
        ((pitch[1] * yaw[4]) + (pitch[0] * yaw[1])) + (pitch[2] * yaw[7]),
        ((pitch[1] * yaw[5]) + (pitch[0] * yaw[2])) + (pitch[2] * yaw[8]),
        ((pitch[4] * yaw[3]) + (pitch[3] * yaw[0])) + (pitch[5] * yaw[6]),
        ((pitch[4] * yaw[4]) + (pitch[3] * yaw[1])) + (pitch[5] * yaw[7]),
        ((pitch[4] * yaw[5]) + (pitch[3] * yaw[2])) + (pitch[5] * yaw[8]),
        ((pitch[7] * yaw[3]) + (pitch[6] * yaw[0])) + (pitch[8] * yaw[6]),
        ((pitch[7] * yaw[4]) + (pitch[6] * yaw[1])) + (pitch[8] * yaw[7]),
        ((pitch[7] * yaw[5]) + (pitch[6] * yaw[2])) + (pitch[8] * yaw[8]),
    ];
    // sub_1404C2400 multiplies this matrix by (0, 0, 1) with these zero
    // terms before normalizing; preserve the f32 order, NaNs and signed zeros.
    let mut direction = [
        ((matrix[3] * 0.0) + (matrix[0] * 0.0)) + matrix[6],
        ((matrix[4] * 0.0) + (matrix[1] * 0.0)) + matrix[7],
        ((matrix[5] * 0.0) + (matrix[2] * 0.0)) + matrix[8],
    ];
    let length_squared = (direction[0] * direction[0] + direction[1] * direction[1])
        + direction[2] * direction[2];
    let length = length_squared.sqrt();
    if length <= 0.0 {
        [1.0, 0.0, 0.0]
    } else {
        direction.iter_mut().for_each(|v| *v /= length);
        direction
    }
}

/// The place and rotation a matrix stands for (its scale is let go).
pub(super) fn transform_of(m: &Matrix) -> Transform {
    let column = |c: usize| {
        let v = [m[c * 4], m[c * 4 + 1], m[c * 4 + 2]];
        let length = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if length > 1e-9 {
            v.map(|x| x / length)
        } else {
            let mut unit = [0.0; 3];
            unit[c] = 1.0;
            unit
        }
    };
    let (x, y, z) = (column(0), column(1), column(2));
    // r[row][col]
    let (m00, m11, m22) = (x[0], y[1], z[2]);
    let trace = m00 + m11 + m22;
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [(y[2] - z[1]) / s, (z[0] - x[2]) / s, (x[1] - y[0]) / s, 0.25 * s]
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        [0.25 * s, (y[0] + x[1]) / s, (z[0] + x[2]) / s, (y[2] - z[1]) / s]
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        [(y[0] + x[1]) / s, 0.25 * s, (z[1] + y[2]) / s, (z[0] - x[2]) / s]
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        [(z[0] + x[2]) / s, (z[1] + y[2]) / s, 0.25 * s, (x[1] - y[0]) / s]
    };
    let q = if q.iter().all(|v| v.is_finite()) { q } else { [0.0, 0.0, 0.0, 1.0] };
    Transform { pos: [m[12], m[13], m[14]], rot: q.map(|v| v as f32) }
}

fn settings(cfg: &ServerConfig) -> Vec<(&'static str, Setting)> {
    use Setting::{Bool, Number};
    // `night_length` is read from where `day_length` is, as the original
    // does.
    vec![
        ("third_person", Bool(cfg.third_person)),
        ("third_person_vehicle", Bool(cfg.third_person_vehicle)),
        ("vehicle_damage", Bool(cfg.vehicle_damage)),
        ("player_damage", Bool(cfg.player_damage)),
        ("npc_damage", Bool(cfg.npc_damage)),
        ("sharks", Bool(cfg.sharks)),
        ("fast_travel", Bool(cfg.fast_travel)),
        ("teleport_vehicle", Bool(cfg.teleport_vehicle)),
        ("rogue_mode", Bool(false)),
        ("megalodon", Bool(cfg.megalodon)),
        ("lightning", Bool(cfg.lightning)),
        ("map_show_players", Bool(cfg.map_show_players)),
        ("map_show_vehicles", Bool(cfg.map_show_vehicles)),
        ("show_3d_waypoints", Bool(cfg.show_3d_waypoints)),
        ("show_name_plates", Bool(cfg.show_name_plates)),
        ("day_length", Number(f64::from(cfg.day_length))),
        ("night_length", Number(f64::from(cfg.day_length))),
        ("infinite_money", Bool(cfg.infinite_money)),
        ("settings_menu", Bool(cfg.settings_menu)),
        ("unlock_all_islands", Bool(cfg.unlock_all_islands)),
        ("infinite_batteries", Bool(cfg.infinite_batteries)),
        ("infinite_fuel", Bool(cfg.infinite_fuel)),
        ("engine_overheating", Bool(cfg.engine_overheating)),
        ("ceasefire", Bool(cfg.ceasefire)),
        ("infinite_ammo", Bool(cfg.infinite_ammo)),
        ("no_clip", Bool(cfg.no_clip)),
        ("map_teleport", Bool(cfg.map_teleport)),
        ("cleanup_vehicle", Bool(cfg.cleanup_vehicle)),
        ("clear_fow", Bool(cfg.clear_fow)),
        ("vehicle_spawning", Bool(cfg.vehicle_spawn)),
        ("photo_mode", Bool(cfg.photo_mode)),
        ("respawning", Bool(cfg.respawning)),
        ("settings_menu_lock", Bool(cfg.settings_menu_lock)),
        ("despawn_on_leave", Bool(cfg.despawn_on_leave)),
        ("unlock_all_components", Bool(cfg.unlock_components)),
        ("override_weather", Bool(cfg.override_weather)),
    ]
}

/// The records of the vehicles an addon's vehicle component spawns
/// (`sub_1404D7C80` case 3, `sub_1405A3F60`): every one is the mission's
/// (`+216`) and no player's (`+209`), with the component's editable (`+214`), invulnerable (`+215`)
/// and show-on-map (`+208`) flags; only the first gets the component's
/// tags (`+288`) and, when the component has one, the vehicle transponder
/// (`V+328`, sending).
fn component_records(component: &Component, count: usize) -> Vec<crate::vehicle::Record> {
    let [_, editable, invulnerable, on_map, transponder, ..] = component.vehicle_flags;
    (0..count)
        .map(|k| crate::vehicle::Record {
            on_map,
            player_created: false,
            editable,
            invulnerable,
            mission: true,
            render: true,
            tags_full: if k == 0 { component.name.clone() } else { String::new() },
            bounds: component.bounds,
            transponder: (k == 0 && transponder).then_some(true),
        })
        .collect()
}

/// `sub_1400C9700(hue, 1, 1)`: a flare's colour, hue to red, green, blue
/// in the original's sextants and f32 sums, alpha 255.
fn hue_colour(hue: f32, saturation: f32, value: f32) -> [u8; 4] {
    let clamp = |v: f32| if v > 0.0 { if v >= 1.0 { 1.0 } else { v } } else { 0.0 };
    let (h, s, v) = (clamp(hue), clamp(saturation), clamp(value));
    let c = s * v;
    let m = v - c;
    let x = (1.0 - ((h / 0.166_666_67) % 2.0 - 1.0).abs()) * c;
    let (mut r, mut g, mut b) = (0.0, 0.0, 0.0);
    if (0.0..0.166_666_67).contains(&h) {
        (r, g) = (c, x);
    } else if (0.166_666_67..0.333_333_34).contains(&h) {
        (r, g) = (x, c);
    } else if (0.333_333_34..0.5).contains(&h) {
        (g, b) = (c, x);
    } else if (0.5..0.666_666_7).contains(&h) {
        (g, b) = (x, c);
    } else if (0.666_666_7..0.833_333_3).contains(&h) {
        (r, b) = (x, c);
    } else if h >= 0.833_333_3 {
        (r, b) = (c, x);
    }
    [((r + m) * 255.0) as i32 as u8, ((g + m) * 255.0) as i32 as u8, ((b + m) * 255.0) as i32 as u8, 255]
}

/// The creature definitions' `+56` (health per unit of scale, a hundredth
/// of it) as f32 bits and `+72` flags, by creature type: the 105 records
/// `sub_140409340` builds with `sub_140417E90` (its 8th and 11th
/// arguments), in the order of their index.
const CREATURES: [(u32, u32); 105] = [
    (1056964608, 129), (1077936128, 48), (0x40000000, 48), (1080033280, 48), (1045220557, 1025), (1045220557, 1025),
    (1045220557, 1025), (1045220557, 1025), (0x40000000, 1024), (0x40000000, 1024), (0x40000000, 1024), (0x40000000, 1024),
    (0x40000000, 256), (0x40000000, 256), (1065353216, 128), (1065353216, 128), (1065353216, 128), (1065353216, 128),
    (1056964608, 1103), (1056964608, 1103), (1056964608, 1103), (1056964608, 1103), (1056964608, 1103), (1056964608, 1103),
    (1056964608, 1103), (1056964608, 1103), (1056964608, 1103), (1056964608, 1103), (1056964608, 1103), (1056964608, 1103),
    (1056964608, 1103), (1056964608, 1103), (1056964608, 1103), (1056964608, 1103), (1056964608, 1103), (1056964608, 1103),
    (1056964608, 129), (1056964608, 129), (1065353216, 1025), (1065353216, 1025), (1065353216, 1025), (1065353216, 1025),
    (1048576000, 129), (1048576000, 129), (1048576000, 129), (0x40000000, 1024), (0x40000000, 1024), (0x40000000, 1024),
    (0x40000000, 1024), (1056964608, 129), (1056964608, 129), (1048576000, 640), (1056964608, 1025), (1056964608, 1025),
    (1056964608, 1025), (1056964608, 1025), (1065353216, 640), (1065353216, 1025), (1065353216, 1025), (1065353216, 1025),
    (1065353216, 1025), (0x40000000, 48), (0x40000000, 48), (0x40000000, 48), (1065353216, 2048), (1065353216, 2048),
    (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048),
    (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048),
    (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048),
    (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048),
    (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048), (1065353216, 2048),
    (1065353216, 2048), (0x40000000, 0), (1065353216, 0), (1036831949, 129), (1069547520, 48), (0x40000000, 48),
    (1060320051, 128), (1036831949, 128), (1050253722, 1),
];

/// Of each creature definition, as f32 bits: `+52` (the 7th argument of
/// `sub_140417E90`) and the first and third of `+8..+16` (its 4th): what
/// a creature component is raised by (`sub_1404D7C80` case 12).
const CREATURE_SIZES: [(u32, u32, u32); 105] = [
    (1065353216, 1041865114, 1022739087), (1077936128, 1041865114, 1040522936), (1073741824, 1041865114, 1040522936), (1082130432, 1041865114, 1040522936),
    (1065353216, 1042536202, 1022739087), (1065353216, 1042536202, 1022739087), (1065353216, 1042536202, 1022739087), (1065353216, 1042536202, 1022739087),
    (1082130432, 1041194025, 1041865114), (1082130432, 1041194025, 1041865114), (1082130432, 1041194025, 1041865114), (1082130432, 1041194025, 1041865114),
    (1069547520, 1051931443, 1055286886), (1069547520, 1051931443, 1055286886), (1076677837, 1041865114, 1045220557), (1077516698, 1041865114, 1045220557),
    (1076677837, 1041865114, 1045220557), (1077516698, 1041865114, 1045220557), (1065353216, 1048576000, 1025758986), (1067869798, 1048576000, 1025758986),
    (1070386381, 1048576000, 1025758986), (1061997773, 1045220557, 1017370378), (1061997773, 1045220557, 3156465418), (1067030938, 1048576000, 1025758986),
    (1067869798, 1048576000, 1025758986), (1067869798, 1048576000, 1025758986), (1067030938, 1048576000, 1025758986), (1060320051, 1048576000, 1025758986),
    (1067869798, 1048576000, 1025758986), (1070386381, 1048576000, 1025758986), (1061997773, 1048576000, 0), (1061997773, 1048576000, 1022739087),
    (1068708659, 1048576000, 1025758986), (1069547520, 1048576000, 1025758986), (1067030938, 1048576000, 1025758986), (1058642330, 1048576000, 1025758986),
    (1065353216, 1046562734, 1031127695), (1065353216, 1046562734, 1031127695), (1072064102, 1042536202, 1041194025), (1072064102, 1042536202, 1041194025),
    (1072064102, 1042536202, 1041194025), (1072064102, 1042536202, 1041194025), (1061997773, 1050253722, 0), (1061997773, 1050253722, 0),
    (1061997773, 1050253722, 0), (1083179008, 1041865114, 1042536202), (1082130432, 1041865114, 1042536202), (1082130432, 1041865114, 1042536202),
    (1082130432, 1041865114, 1042536202), (1065353216, 1045220557, 1036831949), (1065353216, 1045220557, 1036831949), (1080033280, 1031127695, 1025758986),
    (1067030938, 1045220557, 1028443341), (1067030938, 1045220557, 1028443341), (1067030938, 1045220557, 1028443341), (1067030938, 1045220557, 1028443341),
    (1069547520, 1043878380, 0), (1070386381, 1045220557, 1035489772), (1070386381, 1045220557, 1035489772), (1070386381, 1045220557, 1035489772),
    (1065353216, 1045220557, 1032805417), (1073741824, 1045220557, 1039516303), (1073741824, 1045220557, 1039516303), (1073741824, 1045220557, 1039516303),
    (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886),
    (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886),
    (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886),
    (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886),
    (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886),
    (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886),
    (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886),
    (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886), (1065353216, 1051931443, 1055286886),
    (1065353216, 1051931443, 1055286886), (1080662426, 1045220557, 1035489772), (1075838976, 1045220557, 1042536202), (1065353216, 1045220557, 0),
    (1075419546, 1045220557, 1028443341), (1076887552, 1043207291, 0), (1069547520, 1048576000, 1017370378), (1065353216, 1045220557, 0),
    (1065353216, 1048576000, 0),
];

/// How far a creature component is put above its place (`sub_1404D7C80`
/// case 12): `+52 * +16 + +52 * +8 + 0.06`, in f32.
fn creature_raise(kind: u32) -> f32 {
    let (k, x, z) = CREATURE_SIZES[kind as usize];
    let (k, x, z) = (f32::from_bits(k), f32::from_bits(x), f32::from_bits(z));
    (k * z + k * x) + 0.06
}

/// A character as the object constructor (`sub_140443120`) makes one:
/// `+288` outfit and `+292` colour seed 0, `+296` character type 1, the
/// orientation and tail offset 0, the looks of `sub_14019B8D0` with
/// `+320 = 1` (male), the empty inventory of `sub_140193460`, render mode 1,
/// the fishing ids -1, no name, team 0.
fn constructed_character() -> sw_proto::object::Character {
    sw_proto::object::Character {
        outfit: 0,
        color_seed: 0,
        tail_offset: [0.0; 3],
        visual: sw_proto::object::VisualData::new_character(true),
        orientation: [0.0, 0.0],
        char_type: 1,
        inventory: sw_proto::object::Inventory::default(),
        render_mode: 1,
        is_parachute_open: false,
        is_parachute_active: false,
        parachute_factor: 0.0,
        is_flashlight: false,
        network_name: Vec::new(),
        is_ai: false,
        survivor_discovered: false,
        fishing_float_movable_id: -1,
        fishing_hook_movable_id: -1,
        ai_team: 0,
        ai_target_teams: 0,
    }
}

/// An animal's health (`sub_140452F20`): `+1012`, `+1016` and `+1020`, of
/// its kind and scale - kept as the original's f32 of a double product.
fn animal_health(kind: u32, scale: f32) -> f32 {
    let scale = f64::from(scale);
    match kind {
        1 => (scale * 5000.0) as f32,
        4 => (scale * 40000.0) as f32,
        _ => {
            let health = (scale * 500.0) as f32;
            if kind == 0 && scale > 10.0 {
                (f64::from(health) * 5.0) as f32
            } else {
                health
            }
        }
    }
}

/// A creature's health (`sub_140453060`): the definition's `+56` times
/// 100 (a double, cut to f32), times the scale; and its team (`+976`): 29,
/// 28 for a definition with flag 0x10, 27 with 0x800.
fn creature_health_and_team(kind: u32, scale: f32) -> (f32, u32) {
    let (factor, flags) = CREATURES[kind as usize];
    let health = ((f64::from(f32::from_bits(factor)) * 100.0) as f32) * scale;
    let mut team = 29;
    if flags & 0x10 != 0 {
        team = 28;
    }
    if flags & 0x800 != 0 {
        team = 27;
    }
    (health, team)
}

/// The object an addon's component of type 1 (object), 4 (flare), 5
/// (fire) or 6 (loot) is (`sub_1404D7C80`: `sub_140452B50` with the
/// object type `dynamic_object_type`, 57, 58 or 24); every one is the
/// mission's (`+1416`) and has the component's bounds (`+1424`). `None`
/// for an object type whose own block this server does not make.
fn component_object(id: i32, component: &Component, at: Matrix) -> Option<Object> {
    use sw_proto::object::{kind, Body};
    let body = match component.kind {
        1 => match component.dynamic_object_type as u32 {
            kind::LOOT => Body::Loot { loot_type: 0 },
            kind::CHARACTER | kind::ANIMAL | kind::CARTRIDGE | kind::ITEM | kind::BOMB | kind::CREATURE | kind::DRILL => return None,
            other => Body::Other(other),
        },
        4 => Body::Other(57),
        5 => Body::Other(58),
        6 => Body::Loot { loot_type: component.loot_type as u32 },
        _ => return None,
    };
    let mut object = Object::new(id, body, at);
    object.is_mission = true;
    object.bounds = component.bounds.map(|v| v as f32);
    match component.kind {
        // `+184 = is_flare_lit + 1`, `+176 = sub_1400C9700(flare_hue, 1, 1)`.
        4 => {
            object.flare_state = u32::from(component.flare_lit) + 1;
            object.flare_color = hue_colour(component.flare_hue, 1.0, 1.0);
        }
        // The fire's size is the component's `+260` (the zone radius),
        // lit and explosion its own, the ignition point 1, the magnitude,
        // the parent vehicle and its frame (`+1308..+1392`).
        5 => {
            object.fire_size = component.zone_radius;
            object.is_fire_lit = component.fire_lit;
            object.is_explosion = component.explosion;
            object.explosion_ignition_point = 1.0;
            object.explosion_magnitude = component.explosion_magnitude;
            object.fire_vehicle_parent_id = component.vehicle_parent_id as i32;
            object.parent_relative_transform = component.parent_transform;
        }
        _ => {}
    }
    Some(object)
}

impl Sessions {
    /// The host's `rand()` (MSVC's), the one its weapons draw from.
    fn host_rand(&mut self) -> u32 {
        rand(&mut self.host_seed)
    }

    /// The vehicles of an addon's vehicle component, from its file, at
    /// `at`, with the component's records (`component_records`): their
    /// ids and group, or `None` when the file does not load.
    fn spawn_component_vehicles(&mut self, addon: usize, component: &Component, file: &Path, at: Matrix) -> Option<(Vec<u32>, u32)> {
        let text = match std::fs::read_to_string(file) {
            Ok(text) => text,
            Err(e) => {
                self.info(format!("addon {addon}: vehicle component {}: {}: {e}", component.id, file.display()));
                return None;
            }
        };
        let mut definitions = match crate::vehicle::Definition::cut(&text, self.catalog.as_mut()) {
            Ok(definitions) => definitions,
            Err(e) => {
                self.info(format!("addon {addon}: vehicle component {}: {}: {e}", component.id, file.display()));
                return None;
            }
        };
        // `V+210 = vehicle_is_static` of the first vehicle; its container
        // is static, and `G.structure or V.is_static` (`sub_1404DFCE0`).
        // UNVERIFIED here: the definition was weighed and assembled with
        // the file's own `is_static`.
        if let Some(first) = definitions.first_mut() {
            first.is_static = component.vehicle_flags[0];
            first.structure |= first.is_static;
        }
        let records = component_records(component, definitions.len());
        let name = file.file_stem().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        let ids = self.spawn_vehicles_with(&name, definitions, transform_of(&at), &records)?;
        let group = self.world.as_ref()?.record(ids[0]).map_or(ids[0], |v| v.group_id);
        Some((ids, group))
    }

    /// Loads the `script.lua` of every playlist of the configuration, each
    /// folder taken from `server_dir`, runs it and calls its `onCreate`.
    /// Playlists without a script are left out. Returns how many addons
    /// there are.
    pub fn load_playlists(&mut self, cfg: &ServerConfig, server_dir: &Path) -> usize {
        let list = self.read_playlists(cfg, server_dir);
        self.set_playlists(cfg, list)
    }

    /// `?reload_scripts` (1.15.33: `sub_140613750`): every addon's
    /// `onDestroy`, then the playlists read anew from their folders and run
    /// with the `g_savedata` they had before it, `onCreate(false)`. What
    /// they made in the world stays. The callbacks waiting that the original
    /// calls at once are the old scripts' still, those it queues itself the
    /// new ones' ([`Waiting`]).
    pub fn reload_playlists(&mut self, cfg: &ServerConfig, server_dir: &Path) -> usize {
        for _ in 0..CALLBACKS_PER_TICK {
            let Some(pending) = self.addons.as_mut().map(|h| &mut h.state.pending) else { return 0 };
            let Some((callback, args)) = pending.at_once.pop_front() else { break };
            let notes = self.with_addons(|addons, game| addons.fire(game, callback, &args));
            self.addon_notes(notes);
        }
        let Some(saved) = self.addons.as_ref().map(|h| h.addons.savedata()) else { return 0 };
        self.stop_addons();
        let list = self.read_playlists(cfg, server_dir);
        let mut addons = Addons::new();
        for (info, source) in list {
            addons.add_playlist(info, &source);
        }
        addons.set_saved(saved);
        if let Some(host) = self.addons.as_mut() {
            host.addons = addons;
            host.state.http = crate::http::Requests::default();
        }
        self.run_loaded(false, None)
    }

    /// Runs the addons' texts, makes the environment locations of a world
    /// that has none yet (with `new`), calls the addons' `onCreate` and
    /// makes the path graph, in this order (`sub_140613030`, 1.15.33; seen
    /// on it: a text finds no zone, `onCreate` all of them and no graph).
    /// Returns how many addons there are.
    fn run_loaded(&mut self, is_world_create: bool, new: Option<&ServerConfig>) -> usize {
        let notes = self.with_addons(|addons, game| addons.run_texts(game));
        self.addon_notes(notes);
        if let Some(cfg) = new {
            self.environment(cfg);
        }
        let notes = self.with_addons(|addons, game| addons.create(game, is_world_create));
        self.addon_notes(notes);
        self.make_paths();
        let host = self.addons.as_ref().map(|h| (&h.addons, h.state.zones.len()));
        let (count, off, zones) = host.map_or((0, 0, 0), |(a, z)| (a.len(), a.list().iter().filter(|a| a.off().is_some()).count(), z));
        self.info(format!("addons: {count} loaded, {} running, {zones} zone(s) in the world", count - off));
        count
    }

    /// The playlists of the configuration, each with its script's text.
    fn read_playlists(&mut self, cfg: &ServerConfig, server_dir: &Path) -> Vec<(AddonInfo, Vec<u8>)> {
        let mut list = Vec::new();
        for path in &cfg.playlists {
            let folder = server_dir.join(path);
            // Every playlist of the world is an addon of the original's
            // ring, with or without a script: missions find the zones and
            // locations of those that have none.
            let playlist = match std::fs::read_to_string(folder.join("playlist.xml")) {
                Ok(xml) => crate::playlist::parse(&xml).unwrap_or_else(|e| {
                    self.info(format!("playlist {path:?}: playlist.xml is not read: {e}"));
                    crate::playlist::Playlist::default()
                }),
                Err(e) => {
                    self.info(format!("playlist {path:?}: no playlist.xml in {}: {e}", folder.display()));
                    crate::playlist::Playlist::default()
                }
            };
            let source = std::fs::read(folder.join("script.lua")).unwrap_or_default();
            let name = playlist.name.clone().unwrap_or_else(|| path.clone());
            // Store 3 is a path as it is (`sub_140531DF0`, 1.15.33).
            let info = AddonInfo { name, path: path.replace('\\', "/"), file_store: 3, locations: playlist.locations, folder: Some(folder.clone()) };
            list.push((info, source));
        }
        list
    }

    /// Runs these addons - name, folder, the text of `script.lua` - with
    /// their `onCreate`, as on a new world. Returns how many there are.
    pub fn set_addons(&mut self, cfg: &ServerConfig, list: Vec<(String, String, Vec<u8>)>) -> usize {
        let list = list.into_iter().map(|(name, path, source)| (AddonInfo { name, path, file_store: 0, locations: Vec::new(), folder: None }, source)).collect();
        self.set_playlists(cfg, list)
    }

    /// Makes a world's addons of these playlists and runs them
    /// ([`Sessions::run_loaded`]). Returns how many addons there are.
    pub fn set_playlists(&mut self, cfg: &ServerConfig, list: Vec<(AddonInfo, Vec<u8>)>) -> usize {
        self.initialize_currency(cfg.starting_currency);
        let mut addons = Addons::new();
        // A saved world's zones and path nodes are the save's, and its
        // environment locations are not spawned again (`sub_140613030`); a
        // save of before they were kept has none, and they are made anew.
        let kept = self.addon_world.take();
        let new = kept.is_none().then_some(cfg);
        if let Some(kept) = &kept {
            self.info(format!("addons: {} zone(s) and {} path node(s) as saved; environment locations are only made in a new world", kept.zones.len(), kept.nodes.len()));
        }
        let crate::save::AddonWorld { map_ids, zones, nodes, .. } = kept.unwrap_or_default();
        for (info, source) in list {
            addons.add_playlist(info, &source);
        }
        let state = State {
            pending: Waiting::default(),
            map_ids,
            settings: settings(cfg),
            dlc: [cfg.dlc_weapons, cfg.dlc_arid, cfg.dlc_space],
            started: Instant::now(),
            zones,
            nodes,
            paths: None,
            volcanoes_found: false,
            own_join_in: 3,
            sets: Vec::new(),
            object_names: sw_core::hash::HashMap::default(),
            ai: sw_core::hash::HashMap::default(),
            http: crate::http::Requests::default(),
            polled: sw_core::hash::HashMap::default(),
            creature_targets: sw_core::hash::HashMap::default(),
            vehicle_teams: sw_core::hash::HashMap::default(),
        };
        self.access_lists = (cfg.admins.clone(), cfg.authorized.clone());
        // A saved world's addons get their `g_savedata` back after their
        // text ran, and `onCreate(false)`.
        let saved = self.addon_saved.take();
        let is_world_create = saved.is_none();
        match saved {
            Some(saved) => addons.set_saved(saved),
            None => addons.number_as_new(),
        }
        self.addons = Some(Box::new(AddonHost { addons, state }));
        self.run_loaded(is_world_create, new)
    }

    /// Spawns the environment locations of the addons' playlists
    /// (`sub_1405446B0`, 1.15.33). Of each component every addon is told at
    /// once, `onSpawnAddonComponent` with the id 0 of what is no object
    /// (`sub_14052C080`).
    fn environment(&mut self, cfg: &ServerConfig) {
        let Some(host) = &self.addons else { return };
        let mut made = crate::playlist::Environment::default();
        let mut seed = self.host_seed;
        let tiles = self.world.as_ref().map_or_else(Vec::new, |w| w.tiles());
        let mut left = Vec::new();
        for addon in host.addons.list() {
            let floor = |x: f64, z: f64| self.world.as_ref().and_then(|w| w.sea_floor_height_at(x, z));
            made.spawn(&addon.info, addon.place(), &tiles, [cfg.dlc_arid, cfg.dlc_space], &floor, &mut || rand(&mut seed));
            if made.left > 0 {
                left.push((addon.info.name.clone(), made.left));
            }
        }
        self.host_seed = seed;
        for (name, left) in left {
            self.info(format!("addon {name:?}: {left} component(s) of its environment locations are not spawned (only their zones and path nodes are)"));
        }
        if let Some(host) = &mut self.addons {
            host.state.nodes = Arc::new(made.nodes);
        }
        let mut zones = made.zones.into_iter();
        for (kind, name, place) in made.told {
            if let (10, Some(host)) = (kind, &mut self.addons) {
                Arc::make_mut(&mut host.state.zones).extend(zones.next());
            }
            let args = [Arg::Int(0), Arg::Text(name), Arg::Text(sw_script::playlist::component_type_name(kind).to_owned()), Arg::Int(place as i64)];
            let notes = self.with_addons(|addons, game| addons.fire(game, "onSpawnAddonComponent", &args));
            self.addon_notes(notes);
        }
    }

    /// The path graph of the first grid (`sub_1404D8A00`), 256 x 256 cells
    /// about the origin, once for a world.
    fn make_paths(&mut self) {
        let Some(host) = self.addons.as_mut().filter(|h| h.state.paths.is_none()) else { return };
        let tiles = self.world.as_ref().map_or_else(Default::default, |w| w.tiles().into_iter().filter(|t| on_first_grid(t.0, t.1)).map(|t| (t.0, t.1)).collect());
        host.state.paths = Some(sw_core::path_graph::PathGraph::new(&host.state.nodes, &tiles, (0, 0), (256, 256)));
    }

    /// The addons' part of a saved world (zones, path nodes, the map id
    /// counter), before the addons are loaded.
    pub fn set_addon_world(&mut self, saved: crate::save::AddonWorld) {
        self.addon_world = Some(saved);
    }

    /// The addons' part of the world for the save: what the loaded addons
    /// have, else what an earlier save had. `leave_out` are the vehicles
    /// that are not saved.
    pub(super) fn addon_world_to_keep(&self, leave_out: &[u32]) -> Option<crate::save::AddonWorld> {
        let mut vehicles: Vec<u32> = self.world.as_ref()?.records().map(|v| v.id).filter(|id| !leave_out.contains(id)).collect();
        vehicles.sort_unstable();
        let Some(host) = &self.addons else {
            return self.addon_world.clone().map(|kept| crate::save::AddonWorld { vehicles, ..kept });
        };
        Some(crate::save::AddonWorld { map_ids: host.state.map_ids, zones: host.state.zones.clone(), nodes: host.state.nodes.clone(), vehicles })
    }

    /// The addons' `g_savedata` of a saved world: the addons loaded next
    /// get it back and are told `onCreate(false)`.
    pub fn set_addon_savedata(&mut self, saved: Vec<(String, sw_script::savedata::Saved)>) {
        self.addon_saved = Some(saved);
    }

    /// Every running addon's `g_savedata`, by its path, as the save keeps
    /// it (`sub_1404A5FF0`).
    pub fn addon_savedata(&self) -> Vec<(String, sw_script::savedata::Saved)> {
        self.addons.as_ref().map_or_else(Vec::new, |h| h.addons.savedata())
    }

    /// The addons, if any run.
    pub fn addons(&self) -> Option<&Addons> {
        self.addons.as_ref().map(|h| &h.addons)
    }

    /// What a player's spawn at a workbench takes of the money, before the
    /// vehicle is built (`sub_1405FE700`, 0x1405FE7A0 ..; `sub_140653720`
    /// of v1.15.33). A bill of more than 2^31 - 1 in all is refused whatever
    /// the settings (new in v1.15.33). Without
    /// `unlock_all_components` (`S+0x31`) each entry of the bill whose
    /// definition there is (`sub_140381130`: its `+600` name, both lowered)
    /// adds its `value` (`def+644`) times its count to a sum, and one that is
    /// locked (`def+636 != 37` and not `def+576`, `session::research`)
    /// refuses the spawn. Without `infinite_money` (`S+8`) a sum above the
    /// money - 0 when every component is unlocked, the money an `i32` -
    /// refuses it too (`None`: the original then does nothing at all).
    /// Then, without `infinite_money`, the money is lowered entry by entry,
    /// whatever `unlock_all_components` (a u32 that wraps: with every
    /// component unlocked nothing is checked first). The cost the addons are
    /// told is the money before less the money after (`a7 - game+838160`).
    /// The money is the session's shared one (`Sessions::money`).
    pub(super) fn charge_spawn(&mut self, bill: &[sw_proto::NamedValue]) -> Option<i32> {
        let settings = self.world.as_ref().and_then(|w| w.settings());
        let free = settings.as_ref().is_some_and(|s| s.infinite_money);
        let unlocked = settings.as_ref().is_none_or(|s| s.unlock_all_components);
        let before = self.money;
        let mut prices = Vec::with_capacity(bill.len());
        let flags = if unlocked { None } else { self.world.as_ref().map(super::research::Unlocked::of) };
        let mut locked = false;
        let mut all = 0u64;
        for entry in bill {
            let name = String::from_utf8_lossy(&entry.name).to_ascii_lowercase();
            let definition = self.catalog.as_mut().and_then(|c| c.get(&name).ok());
            if let (Some(flags), Some(definition)) = (&flags, &definition) {
                locked |= definition.class != 37 && !flags.component(&name, definition);
            }
            all = all.saturating_add(definition.as_ref().map_or(0, |d| u64::from(d.value) * u64::from(entry.value)));
            prices.push(definition.map(|d| d.value.wrapping_mul(entry.value)));
        }
        let sum = i32::try_from(all).ok()?;
        if locked || (!free && if unlocked { 0 } else { sum } > before as i32) {
            return None;
        }
        let mut after = before;
        if !free {
            for price in prices.iter().flatten() {
                after = after.wrapping_sub(*price);
            }
        }
        self.set_currency(i64::from(after), None);
        Some(before.wrapping_sub(after) as i32)
    }

    /// An object gone for good: the name an addon gave it is forgotten.
    pub(crate) fn forget_object_name(&mut self, object_id: u32) {
        if let Some(h) = self.addons.as_mut() {
            h.state.object_names.remove(&object_id);
        }
    }

    /// Whether a running addon has `callback`.
    pub(super) fn addons_handle(&self, callback: &str) -> bool {
        self.addons.as_ref().is_some_and(|h| h.addons.handles(callback))
    }

    /// Notes a callback for the addons, one the original calls at once
    /// ([`Waiting`]).
    pub(super) fn addon_event(&mut self, callback: &'static str, args: Vec<Arg>) {
        if let Some(host) = &mut self.addons {
            host.state.pending.at_once.push_back((callback, args));
        }
    }

    /// Notes one the original queues ([`Waiting`]).
    pub(super) fn addon_queue(&mut self, callback: &'static str, args: Vec<Arg>) {
        if let Some(host) = &mut self.addons {
            host.state.pending.queued.push_back((callback, args));
        }
    }

    /// `onPlayerJoin` or `onPlayerLeave` of a player:
    /// steam_id, name, peer_id, is_admin, is_auth.
    pub(super) fn addon_player(&mut self, callback: &'static str, p: &Peer) {
        self.addon_event(callback, player_args(p));
    }

    /// `onPlayerLeave` of a connection that never had its join accepted:
    /// its record is still "unnamed client", without flags.
    pub(super) fn addon_unjoined_leave(&mut self, peer_id: u16, account: u64) {
        let args = vec![
            Arg::Int(account as i64),
            Arg::Text(UNNAMED_CLIENT.to_owned()),
            Arg::Int(i64::from(peer_id)),
            Arg::Bool(false),
            Arg::Bool(false),
        ];
        self.addon_event("onPlayerLeave", args);
    }

    /// `onPlayerSit` / `onPlayerUnsit` of the player whose character it is,
    /// then `onCharacterSit` / `onCharacterUnsit` of the character, each
    /// `(id, vehicle_id, seat_name)`: `sub_1405E2C30` and `sub_1405E29E0`
    /// give the seat's name as "" (`String1`), and the player callback only
    /// for a character of a player (`entity+648 == 0`). Characters here are
    /// all players' (those left by players who went are not: no peer).
    pub(super) fn addon_seat(&mut self, character: u32, vehicle_id: u32, sits: bool) {
        if self.addons.is_none() {
            return;
        }
        let peer = self.peers.iter().find(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == character)).map(|p| p.peer_id);
        let (player, other) = if sits { ("onPlayerSit", "onCharacterSit") } else { ("onPlayerUnsit", "onCharacterUnsit") };
        if let Some(peer) = peer {
            self.addon_event(player, vec![Arg::Int(i64::from(peer)), Arg::Int(i64::from(vehicle_id)), Arg::Text(String::new())]);
        }
        self.addon_event(other, vec![Arg::Int(i64::from(character)), Arg::Int(i64::from(vehicle_id)), Arg::Text(String::new())]);
    }

    /// A chat line that is no command: `onChatMessage(peer_id, name, text)`.
    pub(super) fn addon_chat(&mut self, index: usize, line: &str) {
        let p = &self.peers[index];
        let args = vec![Arg::Int(i64::from(p.peer_id)), Arg::Text(String::from_utf8_lossy(&p.name).into_owned()), Arg::Text(line.to_owned())];
        self.addon_event("onChatMessage", args);
    }

    /// A command the server's own do not take, for the addons:
    /// `onCustomCommand(full_message, peer_id, is_admin, is_auth, command,
    /// arg1, ...)`, one argument a word. Whether there are addons to take it.
    pub(super) fn addon_command(&mut self, index: usize, line: &str) -> bool {
        if self.addons.is_none() {
            return false;
        }
        let p = &self.peers[index];
        let mut args = vec![Arg::Text(line.to_owned()), Arg::Int(i64::from(p.peer_id)), Arg::Bool(p.is_admin), Arg::Bool(p.is_auth)];
        // `sub_140698FF0` case 2 (decompile line 1055862): the line cut at
        // every " " by `sub_1400CF520`, the empty words kept, as
        // `server.command` cuts its own.
        args.extend(line.split(' ').map(|w| Arg::Text(w.to_owned())));
        self.addon_event("onCustomCommand", args);
        true
    }

    /// A command of the server's own: from peer -1 (`server.command`) or
    /// its peer 0.
    fn own_addon_command(&mut self, text: &str, peer: i64) {
        let mut args = vec![Arg::Text(text.to_owned()), Arg::Int(peer), Arg::Bool(true), Arg::Bool(true)];
        args.extend(text.split(' ').map(|w| Arg::Text(w.to_owned())));
        self.addon_event("onCustomCommand", args);
    }

    /// `onVehicleSpawn(vehicle_id, peer_id, x, y, z, cost, group_id)`; the
    /// peer is -1 when no player spawned it. The cost is what the spawn
    /// took of the money ([`Sessions::charge_spawn`]), a number (`(double)`
    /// of an int, `sub_1404C3D10`); 0 for every spawn but a player's.
    pub(super) fn addon_vehicle_spawned(&mut self, vehicle_id: u32, peer: Option<u16>, cost: i32) {
        if let Some(args) = self.vehicle_spawn_args(vehicle_id, peer, cost) {
            self.addon_event("onVehicleSpawn", args);
        }
    }

    fn vehicle_spawn_args(&self, vehicle_id: u32, peer: Option<u16>, cost: i32) -> Option<Vec<Arg>> {
        self.addons.as_ref()?;
        let v = self.world.as_ref()?.record(vehicle_id)?;
        let [x, y, z] = v.transform.pos;
        Some(vec![
            Arg::Int(i64::from(vehicle_id)),
            Arg::Int(peer.map_or(-1, i64::from)),
            Arg::Num(x),
            Arg::Num(y),
            Arg::Num(z),
            Arg::Num(f64::from(cost)),
            Arg::Int(i64::from(v.group_id)),
        ])
    }

    /// `onGroupSpawn(group_id, peer_id, x, y, z, cost)` for the group
    /// `vehicle_id` is in, after the `onVehicleSpawn` of each of its
    /// vehicles (`sub_1405FF0A0` 4), with the same cost
    /// (`sub_1404DB9A0`).
    pub(super) fn addon_group_spawned(&mut self, vehicle_id: u32, peer: Option<u16>, cost: i32) {
        self.addon_group_event(vehicle_id, peer, cost);
        let group = self.world.as_ref().and_then(|w| w.record(vehicle_id)).map(|v| v.group_id);
        if let Some(group) = group {
            self.addon_group_loaded(group);
        }
    }

    /// What `server.spawnVehicle` and `spawnAddonVehicle` made: here the
    /// group's callback is the first, and all are queued (`sub_1405F8290`,
    /// `sub_1405F84D0`, 1.15.33).
    fn addon_host_spawned(&mut self, ids: &[u32], group: u32) {
        if let Some(args) = self.group_spawn_args(ids[0], None, 0) {
            self.addon_queue("onGroupSpawn", args);
        }
        for one in ids {
            if let Some(args) = self.vehicle_spawn_args(*one, None, 0) {
                self.addon_queue("onVehicleSpawn", args);
            }
        }
        self.addon_group_loaded(group);
    }

    fn addon_group_event(&mut self, vehicle_id: u32, peer: Option<u16>, cost: i32) {
        if let Some(args) = self.group_spawn_args(vehicle_id, peer, cost) {
            self.addon_event("onGroupSpawn", args);
        }
    }

    fn group_spawn_args(&self, vehicle_id: u32, peer: Option<u16>, cost: i32) -> Option<Vec<Arg>> {
        self.addons.as_ref()?;
        let v = self.world.as_ref()?.record(vehicle_id)?;
        let [x, y, z] = v.transform.pos;
        Some(vec![Arg::Int(i64::from(v.group_id)), Arg::Int(peer.map_or(-1, i64::from)), Arg::Num(x), Arg::Num(y), Arg::Num(z), Arg::Num(f64::from(cost))])
    }

    fn addon_group_loaded(&mut self, group: u32) {
        if self.addons.is_none() {
            return;
        }
        // The original queues `onVehicleLoad(vehicle_id)` (type 1,
        // `sub_1404D9DD0`) when its own load of a vehicle is done
        // (`sub_1404E45B0`), which the streamer starts for vehicles near a
        // player; here the vehicles near one are loaded as they are
        // spawned, the others when one comes (`session::streamer`).
        let ids: Vec<u32> = self.world.as_ref().map_or_else(Vec::new, |w| w.spawned().iter().filter(|v| v.group_id == group).map(|v| v.id).collect());
        for id in ids {
            self.addon_queue("onVehicleLoad", vec![Arg::Int(i64::from(id))]);
        }
    }

    /// The addons' part of the tick: what happened since the last, then
    /// `onTick` with the rate of the world's clock in this tick (v1.15.33
    /// `sub_140613750` line 1440 asks `sub_14060ACB0`, `world+766160`: 1,
    /// or 400 while everybody sleeps; measured), then what that brought
    /// about.
    pub(super) fn run_addons(&mut self) {
        if self.addons.is_none() {
            return;
        }
        self.own_peer_joins();
        self.drain_addon_events();
        let players = self.peer_ring().count();
        let rate = i64::from(self.clock_went);
        let mut told = Vec::new();
        let notes = self.with_addons(|addons, game| {
            let (notes, lines) = addons.tick(game, players, rate);
            told = lines;
            notes
        });
        self.addon_notes(notes);
        if let Some(host) = &mut self.addons {
            host.state.volcanoes_found = true;
        }
        for Told { path, messages } in told {
            for message in messages {
                self.tell_everyone(&Event::ChatMessage { text: message.into_bytes(), sender: path.clone().into_bytes() });
                self.tell_everyone(&Event::ChatMessage { text: RELOAD_HINT.to_vec(), sender: b"[Server]".to_vec() });
            }
        }
        // `sub_1404A3530`: the http requests, between the `onTick`s and
        // the setters' records; each answer to every addon at once.
        let answers = self.addons.as_mut().map_or_else(Vec::new, |h| h.state.http.tick());
        for (port, request, reply) in answers {
            self.log_http_reply(port, &request, &reply);
            let args = [Arg::Int(i64::from(port)), Arg::Bytes(request), Arg::Bytes(reply)];
            let notes = self.with_addons(|addons, game| addons.fire(game, "httpReply", &args));
            self.addon_notes(notes);
        }
        self.vehicle_sets();
        self.drain_addon_events();
        self.addon_logs();
    }

    /// What the addons said for the log this tick (`debug.log`,
    /// `server.announce`, `server.notify`), as INFO lines `addon "<name>"
    /// debug.log: <text>` and the like; past
    /// [`sw_script::addon::LOG_LINES_PER_TICK`] lines of one addon, how many
    /// were left out.
    pub(super) fn addon_logs(&mut self) {
        let Some(logs) = self.addons.as_mut().map(|host| host.addons.take_log()) else { return };
        for log in logs {
            for line in log.lines {
                self.info(format!("addon {:?} {line}", log.name));
            }
            if log.dropped > 0 {
                self.info(format!("addon {:?}: {} more line(s) of its log this tick left out", log.name, log.dropped));
            }
        }
    }

    /// An http reply, at DEBUG: the port, the request, the reply's length
    /// and its start. A polled request's ([`POLLED`]) only when its reply
    /// is not the last one's.
    fn log_http_reply(&mut self, port: u32, request: &[u8], reply: &[u8]) {
        if polled(request) {
            let Some(host) = self.addons.as_mut() else { return };
            let key = (port, request.to_vec());
            if host.state.polled.get(&key).is_some_and(|last| last == reply) {
                return;
            }
            host.state.polled.insert(key, reply.to_vec());
        }
        let text = format!(
            "addons: httpGet port {port} {}: reply of {} byte(s): {}",
            shown(request, sw_script::addon::LOG_TEXT_BYTES),
            reply.len(),
            shown(reply, HTTP_REPLY_SHOWN)
        );
        self.log.push(crate::log::Entry::new(crate::log::Level::Debug, text));
    }

    /// The vehicle setters' records (`sub_1404A3910`, right after every
    /// addon's `onTick`): a new one is applied; each ages a tick; at six
    /// it goes, a press let go first.
    fn vehicle_sets(&mut self) {
        let Some(host) = self.addons.as_mut() else { return };
        let mut sets = std::mem::take(&mut host.state.sets);
        let mut kept = Vec::with_capacity(sets.len());
        for mut record in sets.drain(..) {
            if record.age == 6 {
                if record.set == VehicleSet::Press {
                    self.apply_set(&record, false);
                }
                continue;
            }
            if record.age == 0 {
                self.apply_set(&record, true);
            }
            record.age += 1;
            kept.push(record);
        }
        if let Some(host) = self.addons.as_mut() {
            kept.append(&mut host.state.sets);
            host.state.sets = kept;
        }
    }

    /// One record applied (vt+848, +864, +880, +896, +912, +928 of the
    /// game: `sub_1405B41D0`, `sub_1405B4630`, `sub_1405B4A10`,
    /// `sub_1405B5000`, `sub_1405B4D20`, `sub_1405B52C0`): the component
    /// looked up by its voxel, an event to every peer, which the server's
    /// own copy takes as a client takes it.
    fn apply_set(&mut self, record: &QueuedSet, pressed: bool) {
        let list = match record.set {
            VehicleSet::Press | VehicleSet::Keypad(..) => Listed::Button,
            VehicleSet::Tank(..) => Listed::Water,
            VehicleSet::Battery(_) => Listed::Battery,
            VehicleSet::Hopper(..) => Listed::Steam,
            VehicleSet::Weapon(_) => Listed::Weapon,
        };
        let (Some(world), Some(catalog)) = (self.world.as_mut(), self.catalog.as_mut()) else { return };
        let Some(vehicle) = world.spawned_mut().iter_mut().find(|v| v.id == record.vehicle) else { return };
        let Some((body, index)) = find_listed(catalog, &vehicle.definition, list, &ComponentKey::Voxel(record.voxel)) else { return };
        let voxel = record.voxel;
        let mut items = Vec::new();
        match record.set {
            // Event 26 `use_vehicle_button`: pressed, the point 0, not
            // letting go of everything.
            VehicleSet::Press => {
                let mut b = set_event_head(record.vehicle, body, voxel);
                b.push(u8::from(pressed));
                b.extend_from_slice(&[0; 12]);
                b.push(0);
                items.push(PoolItem { type_id: 26, body: b });
                if let Some(logic) = vehicle.logic.as_mut() {
                    logic.press_on(body, voxel, [0.0; 3], pressed, false);
                }
            }
            // Event 27 `set_vehicle_button_float_input` (`sub_14015DC20`)
            // for a lever or keypad (`button_type` 4 to 6) whose values are
            // not these already; a type 6 a second for value2.
            VehicleSet::Keypad(value, value2) => {
                let button = vehicle.logic.as_ref().and_then(|l| {
                    l.parts().iter().find(|p| p.body == body && p.component as usize == index).and_then(|p| match p.kind {
                        sw_core::logic::Kind::Button(b) => Some(b),
                        _ => None,
                    })
                });
                let Some(button) = button else { return };
                if !(4..=6).contains(&button.kind) || (button.output_float == value && button.output_float_2 == value2) {
                    return;
                }
                let mut told = vec![(value, 0u32)];
                if button.kind == 6 {
                    told.push((value2, 1));
                }
                for (v, which) in told {
                    let mut b = set_event_head(record.vehicle, body, voxel);
                    b.extend_from_slice(&v.to_le_bytes());
                    b.extend_from_slice(&which.to_le_bytes());
                    items.push(PoolItem { type_id: 27, body: b });
                    if let Some(logic) = vehicle.logic.as_mut() {
                        logic.set_float_input_on(body, voxel, v, which);
                    }
                }
            }
            // Event 28 `set_vehicle_tank_level` (`sub_14015DD10`): the
            // litres times 0.1, the fluid (`sub_1405F51F0` applies it).
            VehicleSet::Tank(amount, kind) => {
                let level = amount * 0.1;
                let mut b = set_event_head(record.vehicle, body, voxel);
                b.extend_from_slice(&level.to_le_bytes());
                b.extend_from_slice(&kind.to_le_bytes());
                items.push(PoolItem { type_id: 28, body: b });
                if let Some(logic) = vehicle.logic.as_mut() {
                    logic.drive_mut().fluids.set_tank_level(body, index as u32, level, kind);
                }
            }
            // Event 30 `set_vehicle_battery_level`: `sub_1405F5700` writes
            // the charge of a battery (`electric_type` 2) as it is.
            VehicleSet::Battery(charge) => {
                let mut b = set_event_head(record.vehicle, body, voxel);
                b.extend_from_slice(&charge.to_le_bytes());
                items.push(PoolItem { type_id: 30, body: b });
                if let Some(logic) = vehicle.logic.as_mut() {
                    let cell = logic.parts().iter().find(|p| p.body == body && p.component as usize == index).and_then(|p| match p.kind {
                        sw_core::logic::Kind::Cell { cell } => Some(cell),
                        _ => None,
                    });
                    let drive = logic.drive_mut();
                    if let Some(slot) = cell.and_then(|c| drive.cells.get(c as usize)).map(|c| c.a) {
                        if let Some(slot) = drive.power.slots.get_mut(slot as usize) {
                            slot.p_charge = charge;
                        }
                    }
                }
            }
            // Event 29 `set_vehicle_hopper_level`: the amount cut to a
            // whole number (`cvttss2si`).
            VehicleSet::Hopper(amount, kind) => {
                let level = amount as i32;
                let event = Event::SetVehicleHopperLevel { word_10: 0xFFFF, vehicle_id: record.vehicle, body_index: body, voxel, level: level as f32, item_kind: kind };
                if let Ok(item) = event.to_item() {
                    items.push(item);
                }
                if let Some(logic) = vehicle.logic.as_mut() {
                    logic.steam_mut().apply_level(body, voxel, level, kind);
                }
            }
            // Event 31 `set_vehicle_gun`: the count cut to a whole number.
            VehicleSet::Weapon(amount) => {
                let ammo = amount as i32;
                let mut b = set_event_head(record.vehicle, body, voxel);
                b.extend_from_slice(&ammo.to_le_bytes());
                items.push(PoolItem { type_id: 31, body: b });
                vehicle.set_ammo(body, index as u32, ammo);
            }
        }
        for item in items {
            self.tell_everyone_item(&item);
        }
    }

    fn drain_addon_events(&mut self) {
        for _ in 0..CALLBACKS_PER_TICK {
            let Some((callback, args)) = self.addons.as_mut().and_then(|h| h.state.pending.next()) else { return };
            let notes = self.with_addons(|addons, game| addons.fire(game, callback, &args));
            self.addon_notes(notes);
        }
    }

    /// The addons' `onDestroy`, when the server stops.
    pub fn stop_addons(&mut self) {
        let notes = self.with_addons(|addons, game| addons.fire(game, "onDestroy", &[]));
        self.addon_notes(notes);
    }

    /// Lends the game to the addons for one round of calls.
    fn with_addons(&mut self, call: impl FnOnce(&mut Addons, &mut Game) -> Vec<Note>) -> Vec<Note> {
        let Some(host) = self.addons.as_mut() else { return Vec::new() };
        let mut addons = std::mem::take(&mut host.addons);
        let notes = call(&mut addons, &mut Game { s: self });
        if let Some(host) = self.addons.as_mut() {
            host.addons = addons;
        }
        notes
    }

    /// The server's own peer joins in the third tick: `onPlayerJoin` with
    /// steam id 0, "Server", peer 0, an admin (seen on the original).
    fn own_peer_joins(&mut self) {
        let Some(host) = self.addons.as_mut() else { return };
        if host.state.own_join_in == 0 {
            return;
        }
        host.state.own_join_in -= 1;
        if host.state.own_join_in == 0 {
            let args = [Arg::Int(0), Arg::Text(OWN_PEER.to_owned()), Arg::Int(0), Arg::Bool(true), Arg::Bool(true)];
            let notes = self.with_addons(|addons, game| addons.fire(game, "onPlayerJoin", &args));
            self.addon_notes(notes);
        }
    }

    /// What went wrong in the addons goes to the log, the first error of
    /// each callback of an addon only.
    fn addon_notes(&mut self, notes: Vec<Note>) {
        for note in notes {
            let text = format!("addon {:?}: {}", note.name, note.text);
            if note.switched_off {
                self.warn(text);
            } else if note.first {
                self.info(text);
            }
        }
    }
}

impl Game<'_> {
    /// Request 72 as the host's own with the menu's switches as they are
    /// (the world's event 135, put back into the request's order: its
    /// 20th byte is the event's 24th), `change` written into it.
    /// UNVERIFIED: the switches are the last event 135, not the settings
    /// themselves (this server keeps none apart).
    fn host_switches(&mut self, change: Option<(usize, bool)>) {
        let Some(event) = self.s.world.as_ref().and_then(|w| w.recorded(135)).filter(|e| e.len() == 33).map(|e| e.to_vec()) else {
            self.s.info("addons: server.setGameSetting: there are no switches of the menu to send".to_owned());
            return;
        };
        let mut request = [&event[..19], &event[23..24], &event[19..23], &event[24..]].concat();
        if let Some((at, on)) = change {
            request[at] = u8::from(on);
        }
        self.s.menu_from(None, 72, &request);
    }

    fn state(&mut self) -> &mut State {
        &mut self.s.addons.as_mut().expect("the addons are there while they run").state
    }

    fn loaded(&mut self, peer: Option<u16>) -> impl Iterator<Item = &mut Peer> {
        self.s.peers.iter_mut().filter(move |p| p.state == PeerState::Loaded && p.update_at.is_some() && peer.map_or(true, |id| id == p.peer_id))
    }

    fn tell(&mut self, peer: Option<u16>, event: &Event) {
        let mut log = Vec::new();
        for p in self.loaded(peer) {
            send_event(p, event, &mut log);
        }
        self.s.log.extend(log);
    }
}

impl Host for Game<'_> {
    /// `sub_1404A89C0` (and getPlayerName, getPlayerPos,
    /// getPlayerCharacterID): the peer ring `game+1040`, which is
    /// `server+400` - every open connection from the moment it opened, in
    /// that order, loading or not. Before its join is accepted a record is
    /// "unnamed client" with the connection's steam id; the flags and the
    /// character come at `c2s_set_loaded`.
    fn players(&self) -> Vec<Player> {
        // The server's own peer is the first (seen on the original): an
        // admin without a character, at the origin.
        let own = Player { name: OWN_PEER.to_owned(), admin: true, auth: true, position: Some([0.0; 3]), ..Player::default() };
        let others = self
            .s
            .peer_ring()
            .map(|(peer_id, steam_id, peer)| match peer {
                Some(p) => {
                    let (admin, auth) = ring_flags(p);
                    Player {
                        peer_id,
                        name: String::from_utf8_lossy(&p.name).into_owned(),
                        steam_id,
                        admin,
                        auth,
                        object_id: p.character.as_ref().map(|c| c.id as u32),
                        // getPlayerPos (sub_1404A9110): peer +0x18, the place in the
                        // world the client last reported or the server put it.
                        position: p.world_at.or_else(|| p.character.as_ref().map(Object::position)),
                    }
                }
                None => Player { peer_id, name: UNNAMED_CLIENT.to_owned(), steam_id, ..Player::default() },
            });
        std::iter::once(own).chain(others).collect()
    }

    fn player_look_direction(&self, peer: u16) -> Option<[f32; 3]> {
        let player = self
            .s
            .peers
            .iter()
            .find(|p| p.peer_id == peer && p.state == PeerState::Loaded)?;
        let object = player.character.as_ref()?;
        let sw_proto::object::Body::Character { character, .. } = &object.body else {
            return None;
        };
        Some(player_look_direction(character.orientation))
    }

    fn character_vehicle(&self, object_id: u32) -> Option<u32> {
        // sub_1405B1B40 finds the object in the ring (`game+21224`), then
        // its runtime entity (`obj+144`, a loaded one) and entity+8448
        // seat; seat+5444 is the vehicle ID.
        let exists = self
            .s
            .peers
            .iter()
            .filter_map(|p| p.character.as_ref())
            .chain(self.s.departed.iter().map(|(_, character)| character))
            .any(|character| character.id as u32 == object_id)
            || self.s.loose.iter().any(|o| o.id as u32 == object_id);
        if !exists {
            return None;
        }
        self.s.seats.seat_of(object_id).map(|sitting| sitting.place.vehicle)
    }

    fn revive_character(&mut self, object_id: u32) {
        // sub_1404A9890 queues sub_140160280 (event 101) to every player,
        // even if the object ID is absent. It does not mutate the server copy.
        let mut body = Vec::with_capacity(9);
        body.extend_from_slice(&object_id.to_le_bytes());
        body.extend_from_slice(&10.0f32.to_le_bytes());
        body.push(1);
        self.s.tell_everyone_item(&PoolItem { type_id: 101, body });
    }

    fn announce(&mut self, name: &str, message: &str, peer: Option<u16>) {
        self.tell(peer, &Event::ChatMessage { text: message.as_bytes().to_vec(), sender: name.as_bytes().to_vec() });
    }

    fn notify(&mut self, peer: Option<u16>, title: &str, text: &str, kind: i64) {
        self.tell(peer, &Event::AddHudNotification { title: title.as_bytes().to_vec(), text: text.as_bytes().to_vec(), kind: kind as u32 });
    }

    /// `sub_1404A93D0`: event 85 `teleport_player(peer, at, false)` to
    /// every peer in the game whether that peer is one of them or not, the
    /// host's own included, which moves its copy of the character
    /// (`Sessions::host_teleport`); nothing of the peer is changed - its
    /// client is moved by the event and reports where it is then. Whether
    /// the peer was found.
    fn set_player_pos(&mut self, peer: u16, at: [f64; 3]) -> bool {
        let found = self.s.peers.iter().any(|p| p.peer_id == peer && p.state == PeerState::Loaded);
        let body: Vec<u8> = peer.to_le_bytes().into_iter().chain(at.iter().flat_map(|v| v.to_le_bytes())).chain([0]).collect();
        self.s.tell_everyone_item(&PoolItem { type_id: 85, body });
        self.s.host_teleport(peer, at);
        found
    }

    fn vehicle_transform(&self, vehicle_id: u32) -> Option<Matrix> {
        // The record's transform, loaded or not (`sub_1405AA0D0`).
        self.s.world.as_ref()?.record(vehicle_id).map(|v| matrix_of(&v.transform))
    }

    fn vehicle_streamed(&self, vehicle_id: u32) -> Option<(bool, bool)> {
        self.s.vehicle_streamed(vehicle_id)
    }

    fn set_vehicle_tooltip(&mut self, vehicle_id: u32, text: &[u8]) -> bool {
        // sub_1404BF980 calls the live/map record setter, then sends event
        // 150 to every peer even when this vehicle id was not found.
        let found = self.s.world.as_mut().is_some_and(|world| world.set_vehicle_tooltip(vehicle_id, text));
        self.s.tell_everyone(&Event::SetVehicleTooltip { vehicle_id, text: text.to_vec() });
        found
    }

    fn set_vehicle_seat(&mut self, vehicle_id: u32, key: ComponentKey, controls: SeatControls) {
        // `sub_140606AA0` by name, `sub_140606CC0` by voxel: a loaded
        // vehicle's seat gets its inputs at once - its first two axes are
        // the second and the first given - and keeps them until somebody
        // else writes them.
        let s = &mut *self.s;
        let (Some(world), Some(catalog)) = (s.world.as_mut(), s.catalog.as_mut()) else { return };
        let Some(vehicle) = world.spawned_mut().iter_mut().find(|v| v.id == vehicle_id) else { return };
        let Some((body, index)) = find_listed(catalog, &vehicle.definition, Listed::Seat, &key) else { return };
        let voxel = vehicle.definition.component_plans[body as usize][index].position;
        let Some(logic) = vehicle.logic.as_mut() else { return };
        let Some(seat) = logic.seat_at(body, voxel) else { return };
        let [first, second, third, fourth] = controls.axes;
        let hotkeys = controls.buttons.iter().enumerate().fold(0, |keys, (k, held)| keys | u64::from(*held) << k);
        logic.set_seat_controls(seat, [second, first, third, fourth], hotkeys, controls.trigger);
    }

    fn spawn_vehicle_rope(&mut self, a: (u32, [i32; 3]), b: (u32, [i32; 3]), length: f32, kind: u32) {
        // `sub_140609990`: both vehicles must be; loaded or not.
        let s = &mut *self.s;
        let Some(world) = s.world.as_mut() else { return };
        if world.record(a.0).is_none() || world.record(b.0).is_none() {
            return;
        }
        let hung = s.physics.as_mut().is_some_and(|p| p.script_rope(world.spawned_mut(), [a, b], length, kind));
        if !hung {
            // The record as it is made (`create_rope`): no bodies.
            s.tell_everyone(&Event::CreateRope { vehicle_a: a.0, body_a: 0, voxel_a: a.1, vehicle_b: b.0, body_b: 0, voxel_b: b.1, kind, flags: [false; 4] });
        }
    }

    fn oil_spill(&self, at: [f64; 3]) -> f32 {
        self.s.oil_spill().at(at)
    }

    fn set_oil_spill(&mut self, at: [f64; 3], amount: f32) {
        self.s.oil_spill_mut().set(at, amount);
    }

    fn volcanos(&self) -> Vec<Volcano> {
        // None before the first tick's end, not in its `onTick` either
        // (seen on 1.15.33).
        if self.s.volcanoes().is_empty() || !self.s.addons.as_ref().is_some_and(|h| h.state.volcanoes_found) {
            return Vec::new();
        }
        let tiles = self.s.world.as_ref().map_or_else(Vec::new, |w| w.tiles());
        let name = |tile: (i32, i32)| tiles.iter().find(|t| (t.0, t.1) == tile).map(|t| t.2.clone()).unwrap_or_default();
        self.s.volcanoes().iter().map(|v| Volcano { tile_name: name(v.tile), at: v.position, tile: v.tile }).collect()
    }

    fn spawn_volcano(&mut self, at: &Matrix) -> bool {
        self.s.spawn_volcano(at)
    }

    fn path(&mut self, from: [f32; 2], to: [f32; 2], required: &[String], avoided: &[String]) -> Vec<[f32; 2]> {
        // `sub_140606F20`: over the first grid's graph; before it is made
        // over one without nodes.
        let Some(host) = self.s.addons.take() else { return Vec::new() };
        let (s, none) = (&mut *self.s, Default::default());
        let way = host.state.paths.as_ref().unwrap_or(&none).path(from, to, required, avoided, || s.host_rand());
        self.s.addons = Some(host);
        way
    }

    fn set_vehicle_transform(&mut self, vehicle_id: u32, at: Matrix) -> bool {
        // A vehicle let go is its record: moved there (`sub_1405A8710`
        // writes `V+16`), its bodies put there as they were when it is
        // loaded again (`sub_1404E45B0` 0x1404E4FB0, `Physics::restore`).
        if let Some(vehicle) = self.s.world.as_mut().and_then(|w| w.unloaded_mut().iter_mut().find(|v| v.id == vehicle_id)) {
            vehicle.transform = transform_of(&at);
            vehicle.circles = None;
            return true;
        }
        let Some(vehicle) = self.s.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)) else { return false };
        // As a vehicle sent back to its workbench: put there as built, at
        // rest, and everybody told.
        vehicle.transform = transform_of(&at);
        vehicle.circles = None;
        vehicle.poses.clear();
        if let Some(physics) = &mut self.s.physics {
            physics.remove(vehicle_id);
            physics.add(vehicle);
        }
        // Everybody is told where it is in the emitter's next pass
        // (`Sessions::tell_motion`), its records started again as for a
        // vehicle sent back to its workbench.
        vehicle.told = Default::default();
        true
    }

    fn place_vehicle(&mut self, vehicle_id: u32, at: Matrix, moving: bool, safe: bool) -> Option<Matrix> {
        let space = self.dlc()[2];
        let world = self.s.world.as_ref()?;
        // Loaded or not: the records (`M+32`).
        let old = world.record(vehicle_id)?.transform.pos;
        let m = placed_matrix(at, old, vehicle_id, world.records().map(|v| (v.id, v.transform.pos)), space, moving, safe);
        if moving {
            // `sub_1405A7BB0` moves the record by the difference and keeps
            // its rotation; no `onVehicleTeleport`.
            // UNVERIFIED here: the original offsets the loaded bodies
            // (keeping their speed) and tells clients event 181
            // `offset_vehicle`; this puts the vehicle there at rest.
            let mut kept = self.vehicle_transform(vehicle_id)?;
            kept[12..15].copy_from_slice(&m[12..15]);
            // Its bodies are not made anew: it stays as old as it was.
            let age = self.s.physics.as_ref().map_or(0, |p| p.age(vehicle_id));
            self.set_vehicle_transform(vehicle_id, kept);
            if let Some(physics) = &mut self.s.physics {
                physics.set_age(vehicle_id, age);
            }
        } else {
            // `sub_1405A8710` queues the teleport (type 3) with where the
            // vehicle was, for `onVehicleTeleport(vehicle_id, peer_id, x,
            // y, z)` (`sub_1404DBA40`); a script's call has peer -1.
            self.s.addon_queue("onVehicleTeleport", vec![Arg::Int(i64::from(vehicle_id)), Arg::Int(-1), Arg::Num(old[0]), Arg::Num(old[1]), Arg::Num(old[2])]);
            // Its ropes to vehicles of other spawns go (`sub_1405FCC70` of
            // v1.15.33, event 186), and those between its spawn's other
            // vehicles; its own within the spawn stay: here the vehicle is
            // moved without leaving the players' worlds.
            let group = self.s.world.as_ref().map_or_else(Vec::new, |w| w.group_of(vehicle_id));
            self.s.part_ropes(&group, &[vehicle_id], false);
            self.set_vehicle_transform(vehicle_id, m);
        }
        Some(m)
    }

    fn group_vehicles(&self, group_id: u32) -> Vec<u32> {
        self.s.world.as_ref().map_or_else(Vec::new, |w| {
            let mut ids: Vec<u32> = w.records().filter(|v| v.group_id == group_id).map(|v| v.id).collect();
            ids.sort_unstable();
            ids
        })
    }

    fn spawn_vehicle(&mut self, addon: usize, name: &str, at: Matrix) -> Option<(u32, u32)> {
        let s = &mut *self.s;
        let definitions = match s.library.as_ref()?.load(name, s.catalog.as_mut()) {
            Ok(definitions) => definitions,
            Err(reason) => {
                s.info(format!("addon {addon}: server.spawnVehicle({name:?}): {reason}"));
                return None;
            }
        };
        // The vehicles the document is cut into, one group; the first's id
        // is the answer.
        let ids = s.spawn_vehicles(name, definitions, transform_of(&at))?;
        let id = ids[0];
        let group = s.world.as_ref()?.record(id).map_or(id, |v| v.group_id);
        s.addon_host_spawned(&ids, group);
        Some((id, group))
    }

    fn spawn_addon_vehicle(&mut self, addon: usize, component: &Component, file: &std::path::Path, at: Matrix) -> Option<(Vec<u32>, u32)> {
        let (ids, group) = self.s.spawn_component_vehicles(addon, component, file, at)?;
        self.s.addon_host_spawned(&ids, group);
        Some((ids, group))
    }

    fn vehicle_data(&self, vehicle_id: u32) -> Option<VehicleData> {
        // The record, loaded or not; whether it is simulated from the
        // streamer (3.4).
        let v = self.s.world.as_ref()?.record(vehicle_id)?;
        let simulating = self.s.vehicle_streamed(vehicle_id).is_some_and(|(_, simulating)| simulating);
        Some(VehicleData {
            group_id: v.group_id,
            simulating,
            transform: matrix_of(&v.transform),
            tags_full: v.record.tags_full.clone(),
            editable: v.record.editable,
            invulnerable: v.record.invulnerable,
            is_static: v.definition.is_static,
            // `V+192`.
            name: Some(record_name(v).to_owned()),
            // `V+168`: the document's authors.
            authors: v.definition.authors.clone(),
        })
    }

    fn set_vehicle_flag(&mut self, vehicle_id: u32, flag: VehicleFlag, on: bool) -> bool {
        let exists = self.vehicle_transform(vehicle_id).is_some();
        let kind: u32 = match flag {
            VehicleFlag::Editable => 0,
            VehicleFlag::ShowOnMap => 1,
            VehicleFlag::Invulnerable => 2,
        };
        if let Some(vehicle) = self.s.world.as_mut().and_then(|w| w.record_mut(vehicle_id)) {
            match flag {
                // `sub_1405A6E20`: `V+214` (and the container's `+71`).
                VehicleFlag::Editable | VehicleFlag::ShowOnMap => vehicle.record.editable = on,
                // `sub_1405A6ED0`: `V+215` (and `S+72`).
                VehicleFlag::Invulnerable => vehicle.record.invulnerable = on,
            }
            // The host's own handler of event 150 (decompile line 1063936)
            // writes kind 1 to `V+208` [I: the host's peer is among those
            // told].
            if flag == VehicleFlag::ShowOnMap {
                vehicle.record.on_map = on;
            }
        }
        // `sub_1401620A0`, serializer `sub_1401570C0`: u32 vehicle, u32
        // kind, u8 value, to every peer, the vehicle there or not.
        let mut body = Vec::with_capacity(9);
        body.extend_from_slice(&vehicle_id.to_le_bytes());
        body.extend_from_slice(&kind.to_le_bytes());
        body.push(u8::from(on));
        self.s.tell_everyone_item(&PoolItem { type_id: 150, body });
        exists
    }

    fn vehicle_boxes(&self) -> Vec<[f64; 6]> {
        self.s.world.as_ref().map_or_else(Vec::new, |w| w.records().map(|v| sw_script::addon::world_box(&matrix_of(&v.transform), v.record.bounds)).collect())
    }

    fn object(&self, object_id: u32) -> Option<ObjectData> {
        let s = &*self.s;
        let object = s
            .peers
            .iter()
            .filter_map(|p| p.character.as_ref())
            .chain(s.departed.iter().map(|(_, c)| c))
            .chain(&s.loose)
            .chain(s.streamer.loading.iter().flat_map(|p| &p.objects))
            .find(|o| o.id as u32 == object_id)
            .or_else(|| s.streamer.away.get(object_id))?;
        // Loaded (`obj+0 == 4`): every one but those the streamer keeps
        // away or is loading.
        let simulating = s.streamer.away.get(object_id).is_none() && !s.streamer.loading.iter().flat_map(|p| &p.objects).any(|o| o.id as u32 == object_id);
        // What the constructor (`sub_140443120`) leaves an object without
        // a character's or creature's block of its own.
        let mut data = ObjectData {
            transform: object.transform,
            kind: object.kind(),
            hp: 100.0,
            incapacitated_ticks: 36_000,
            character_type: 1,
            ai: false,
            name: s.addons.as_ref().and_then(|h| h.state.object_names.get(&object_id).cloned()).unwrap_or_default(),
            creature_type: 28,
            scale: 1.0,
            simulating,
        };
        match &object.body {
            sw_proto::object::Body::Character { vitals, character } => {
                data.hp = vitals.health;
                data.incapacitated_ticks = vitals.incapacitated_ticks;
                data.character_type = character.char_type;
                data.ai = character.is_ai;
                data.name = String::from_utf8_lossy(&character.network_name).into_owned();
            }
            sw_proto::object::Body::Creature { vitals, creature_type, scale } => {
                data.hp = vitals.health;
                data.incapacitated_ticks = vitals.incapacitated_ticks;
                data.creature_type = *creature_type as i32;
                data.scale = *scale;
            }
            sw_proto::object::Body::Animal { vitals, .. } => {
                data.hp = vitals.health;
                data.incapacitated_ticks = vitals.incapacitated_ticks;
            }
            _ => {}
        }
        Some(data)
    }

    fn despawn_object(&mut self, object_id: u32, instant: bool) -> bool {
        // Only the world's loose objects can go: a player's character
        // (type 1, character type 0) cannot.
        // One not loaded (state 0) goes without a word at the end of the
        // manager's tick (`sub_1404E45B0`: `+4`, or `+5` with state 0),
        // whether at once or not; one being loaded is loaded first.
        if self.s.streamer.away.take(object_id).is_some() {
            self.s.object_removed(object_id);
            if let Some(h) = self.s.addons.as_mut() {
                h.state.object_names.remove(&object_id);
            }
            return true;
        }
        if let Some(o) = self.s.streamer.loading.iter_mut().flat_map(|p| p.objects.iter_mut()).find(|o| o.id as u32 == object_id) {
            o.is_discard = true;
            return true;
        }
        let Some(index) = self.s.loose.iter().position(|o| o.id as u32 == object_id) else { return self.object(object_id).is_some() };
        if instant {
            // `obj+4`: taken out at once.
            self.s.loose.remove(index);
            self.s.object_removed(object_id);
            self.s.tell_everyone(&Event::RemoveObject { object_id });
            if let Some(h) = self.s.addons.as_mut() {
                h.state.object_names.remove(&object_id);
            }
        } else {
            // `obj+5` `is_discard`: it goes when the streamer lets it go
            // (`session::streamer`).
            self.s.loose[index].is_discard = true;
        }
        true
    }

    fn set_object_pos(&mut self, object_id: u32, at: [f64; 3]) -> bool {
        // One not loaded is where it is put, untold (UNVERIFIED: whether
        // the original puts it into the tree again there).
        let crate::streamer::Streamer { away, loading, .. } = &mut self.s.streamer;
        if let Some(object) = away.get_mut(object_id).or_else(|| loading.iter_mut().flat_map(|p| p.objects.iter_mut()).find(|o| o.id as u32 == object_id)) {
            object.transform[12..15].copy_from_slice(&at);
            return true;
        }
        let Some(object) = self.s.loose.iter_mut().find(|o| o.id as u32 == object_id) else { return self.object(object_id).is_some() };
        object.transform[12..15].copy_from_slice(&at);
        // The host's own peer applies the event too: its body goes there.
        if let Some(physics) = self.s.physics.as_mut() {
            physics.place_movable(object_id, at);
        }
        // A simulating object (`obj+0 == 4`, every one here) is told as
        // event 86 `teleport_dynamic_object` to the peers that are not
        // the host's: u32 id, the place, a false byte.
        let mut body = Vec::with_capacity(29);
        body.extend_from_slice(&object_id.to_le_bytes());
        for v in at {
            body.extend_from_slice(&v.to_le_bytes());
        }
        body.push(0);
        self.s.tell_everyone_item(&PoolItem { type_id: 86, body });
        true
    }

    fn set_vehicle_component(&mut self, vehicle_id: u32, key: ComponentKey, set: VehicleSet) {
        let voxel = match &key {
            ComponentKey::Voxel(voxel) => *voxel,
            // By name the voxel is found now (`sub_14073F930` and its kin);
            // none, nothing queued.
            ComponentKey::Name(_) => {
                let list = match set {
                    VehicleSet::Press | VehicleSet::Keypad(..) => Listed::Button,
                    VehicleSet::Tank(..) => Listed::Water,
                    VehicleSet::Battery(_) => Listed::Battery,
                    VehicleSet::Hopper(..) => Listed::Steam,
                    VehicleSet::Weapon(_) => Listed::Weapon,
                };
                let s = &mut *self.s;
                let (Some(world), Some(catalog)) = (s.world.as_ref(), s.catalog.as_mut()) else { return };
                let Some(vehicle) = world.spawned().iter().find(|v| v.id == vehicle_id) else { return };
                let Some((body, index)) = find_listed(catalog, &vehicle.definition, list, &key) else { return };
                vehicle.definition.component_plans[body as usize][index].position
            }
        };
        self.state().sets.push(QueuedSet { voxel, vehicle: vehicle_id, age: 0, set });
    }

    fn vehicle_component(&mut self, vehicle_id: u32, list: ComponentList, key: ComponentKey) -> Option<ComponentData> {
        let s = &mut *self.s;
        let vehicle = s.world.as_ref()?.spawned().iter().find(|v| v.id == vehicle_id)?;
        let catalog = s.catalog.as_mut()?;
        let (body, index) = find_listed(catalog, &vehicle.definition, Listed::of(list), &key)?;
        component_data(catalog, vehicle, &s.seats, &s.peers, Listed::of(list), body, index)
    }

    fn reset_vehicle_state(&mut self, vehicle_id: u32) -> bool {
        // `sub_1405A7030`: of the record there is - `onVehicleTeleport(id,
        // -1, x, y, z)` with where it is (the type-3 record of `game+416`),
        // a first spawn again (`V+212`); a loaded one let go of
        // (`sub_140451D00`) and its container flagged to unload (`S+0`,
        // `S+69`): the next manager tick takes it off every client (event
        // 44), deletes its state file, and the next pass loads it again
        // as spawned, where it was. The original takes the place from its
        // first body less that body's centre-of-mass offset turned with it
        // (`body+1824`), which is where this server keeps a vehicle's
        // place already. Its ropes to vehicles of other spawns go (event
        // 186), those within its spawn wait for it. UNVERIFIED here: one
        // not loaded keeps its state file.
        let Some(world) = self.s.world.as_mut() else { return false };
        let loaded = world.spawned().iter().any(|v| v.id == vehicle_id);
        let Some(vehicle) = world.record_mut(vehicle_id) else { return false };
        let [x, y, z] = vehicle.transform.pos;
        vehicle.first_spawn = true;
        if loaded && vehicle.streamed.loading.is_none() {
            vehicle.poses.clear();
            vehicle.streamed.saved = None;
            vehicle.streamed.unload_now = true;
            vehicle.streamed.fresh = true;
            self.s.empty_seats(vehicle_id);
        }
        let group = self.s.world.as_ref().map_or_else(Vec::new, |w| w.group_of(vehicle_id));
        self.s.part_ropes(&group, &[vehicle_id], true);
        self.s.addon_queue("onVehicleTeleport", vec![Arg::Int(i64::from(vehicle_id)), Arg::Int(-1), Arg::Num(x), Arg::Num(y), Arg::Num(z)]);
        true
    }

    fn http_get(&mut self, port: u32, request: Vec<u8>) {
        // Logged as asked, but a polled one only with its reply, when that
        // changes (`Sessions::log_http_reply`).
        if !polled(&request) {
            let text = format!("addons: httpGet port {port} {}: asked", shown(&request, sw_script::addon::LOG_TEXT_BYTES));
            self.s.log.push(crate::log::Entry::new(crate::log::Level::Debug, text));
        }
        self.state().http.add(port, request);
    }

    fn vehicle_components(&mut self, vehicle_id: u32) -> Option<VehicleComponents> {
        // `sub_1405AAE20`: a loaded vehicle's class lists (`sub_1403DCFF0`
        // fills them body by body, each body's functional ring in order),
        // each component's table by its class (vt+1176).
        let s = &mut *self.s;
        let vehicle = s.world.as_ref()?.spawned().iter().find(|v| v.id == vehicle_id)?;
        let mut out = VehicleComponents { voxels: vehicle.definition.voxels, mass: vehicle.definition.total_mass, ..Default::default() };
        let Some(catalog) = s.catalog.as_mut() else { return Some(out) };
        for (body, plans) in vehicle.definition.component_plans.iter().enumerate() {
            for (index, plan) in plans.iter().enumerate() {
                let Ok(d) = catalog.get(&plan.definition) else { continue };
                let Some(list) = Listed::ALL.iter().copied().find(|l| l.takes(&d)) else { continue };
                let Some(data) = component_data(catalog, vehicle, &s.seats, &s.peers, list, body as u32, index) else { continue };
                if let ComponentValues::Seat { seated_id, .. } = data.values {
                    // `seat+328` / `+336`: someone sits there.
                    if seated_id != u32::MAX {
                        out.characters.push(seated_id);
                    }
                }
                match list {
                    Listed::Sign => &mut out.signs,
                    Listed::Button => &mut out.buttons,
                    Listed::Seat => &mut out.seats,
                    Listed::Dial => &mut out.dials,
                    Listed::Water => &mut out.tanks,
                    Listed::Battery => &mut out.batteries,
                    Listed::Steam => &mut out.hoppers,
                    Listed::Weapon => &mut out.guns,
                    Listed::RopeHook => &mut out.rope_hooks,
                }
                .push(data);
            }
        }
        Some(out)
    }

    fn set_vehicle_transponder(&mut self, vehicle_id: u32, on: bool) -> bool {
        // `sub_1405FFF10` (v1.15.33): the first call for a vehicle gives
        // it a transponder where it is, which sends whatever `on` is (no
        // locator reads the flag) until the vehicle is loaded; a later
        // call only sets the flag. Not here: the one tick a loaded
        // vehicle's is heard before the main loop drops it.
        let Some(world) = self.s.world.as_mut() else { return false };
        let loaded = world.spawned().iter().any(|v| v.id == vehicle_id);
        let Some(vehicle) = world.record_mut(vehicle_id) else { return false };
        let first = vehicle.record.transponder.replace(on).is_none();
        let at = vehicle.transform.pos;
        if let (true, false, Some(physics)) = (first, loaded, self.s.physics.as_mut()) {
            physics.board_mut().put_beacon(vehicle_id, at);
        }
        true
    }

    fn fish_kinds(&self) -> Vec<FishKind> {
        sw_core::fish::SPECIES
            .iter()
            .zip(sw_core::fish::NAMES)
            .map(|(s, name)| FishKind { resource_type: s.k4, name: name.to_owned(), price: s.f52, equipment_type: s.item, net_catchable: s.b73 })
            .collect()
    }

    fn fish_hotspots(&self) -> Vec<FishHotspot> {
        self.s
            .wildlife
            .hotspots
            .iter()
            .map(|h| FishHotspot { at: h.at, resource_type: sw_core::fish::SPECIES.get(h.kind as usize).map_or(0, |s| s.k4), radius: h.radius })
            .collect()
    }

    fn random_free_cell(&mut self, from: [f64; 3], min: f32, max: f32) -> Option<[f64; 3]> {
        let world = self.s.world.as_ref()?;
        let tiles = world.tiles().into_iter().filter(|(_, _, name)| !name.is_empty()).map(|(x, z, _)| (x, z)).collect();
        let (x, z) = crate::playlist::random_free_cell(&tiles, from, min, max, &[], || self.s.host_rand())?;
        Some([f64::from(x) * 1000.0, 0.0, f64::from(z) * 1000.0])
    }

    fn spawn_component(&mut self, spawn: &ComponentSpawn) -> Option<SpawnedComponent> {
        let component = spawn.component;
        let mut spawned = SpawnedComponent::default();
        let parent = (spawn.parent_vehicle != 0 && self.vehicle_transform(spawn.parent_vehicle).is_some()).then_some(spawn.parent_vehicle);
        match component.kind {
            0 | 10 => {
                let mut zone = sw_script::playlist::Zone::at(component, spawn.at);
                if let Some(parent) = parent {
                    zone.parent_vehicle_id = parent;
                }
                Arc::make_mut(&mut self.state().zones).push(zone);
            }
            3 => {
                let file = spawn.vehicle_file.as_ref()?;
                // No vehicle: the record stays, the table has none and no
                // callback follows (`sub_1404D7C80`, `LABEL_100`).
                let Some((ids, group)) = self.s.spawn_component_vehicles(spawn.addon, component, file, spawn.at) else { return Some(spawned) };
                // `sub_140600D70` (1.15.33), before the component's own.
                for one in &ids {
                    self.s.addon_vehicle_spawned(*one, None, 0);
                }
                self.s.addon_group_event(ids[0], None, 0);
                spawned = SpawnedComponent { id: ids[0], group_id: group, vehicle_ids: ids };
            }
            1 | 4 | 5 | 6 => {
                let id = self.s.world.as_mut()?.new_object_id();
                let mut object = component_object(id, component, spawn.at)?;
                if let (5, Some(parent)) = (component.kind, parent) {
                    object.fire_vehicle_parent_id = parent as i32;
                }
                spawned.id = id as u32;
                // `+1224` gets the display name for an object (`LABEL_50`).
                if component.kind == 1 {
                    self.state().object_names.insert(id as u32, component.display_name.clone());
                }
                // Into the tree of objects not loaded (`sub_140452B50`,
                // `sub_140452F20`): the streamer's next pass loads it when
                // a player is within 1900 m (`onObjectLoad`, event 77).
                self.s.add_away(object);
            }
            // A button keeps its vehicle button's name; a path node is
            // nothing to spawn.
            7 | 11 => {}
            // A character, an animal, a creature (`sub_1404D7C80` cases 2,
            // 8, 12): made, then the component's bounds (`+1424`), the
            // display name (`+1224`) and `is_mission` (`+1416`), into the
            // tree of objects not loaded.
            2 | 8 | 12 => {
                let mut object = match component.kind {
                    2 => self.s.component_npc(component, spawn.at)?,
                    8 => {
                        let (kind, scale) = component_animal(component.animal_type);
                        self.s.new_animal(spawn.at, kind, scale)?
                    }
                    _ => {
                        // Raised by its definition's size (the place's x
                        // and z each `+ 0.0`); none without the arid DLC.
                        let kind = component.creature_type as u32;
                        if kind as usize >= CREATURE_SIZES.len() {
                            return None;
                        }
                        let mut at = spawn.at;
                        at[12] += 0.0;
                        at[13] += f64::from(creature_raise(kind));
                        at[14] += 0.0;
                        self.s.new_creature(at, kind, 1.0)?
                    }
                };
                object.is_mission = true;
                object.bounds = component.bounds.map(|v| v as f32);
                spawned.id = object.id as u32;
                if component.kind != 2 {
                    self.state().object_names.insert(spawned.id, component.display_name.clone());
                }
                self.s.add_away(object);
            }
            _ => return None,
        }
        let args = vec![
            Arg::Int(i64::from(spawned.id)),
            Arg::Text(component.display_name.clone()),
            Arg::Text(sw_script::playlist::component_type_name(component.kind).to_owned()),
            Arg::Int(spawn.addon as i64),
        ];
        self.s.addon_event("onSpawnAddonComponent", args);
        if component.kind == 3 {
            self.s.addon_group_loaded(spawned.group_id);
        }
        Some(spawned)
    }

    fn fix_to_vehicle(&mut self, component_id: u32, kind: i32, object_id: u32, vehicle_id: u32) {
        match kind {
            0 | 10 => {
                if let Some(zone) = Arc::make_mut(&mut self.state().zones).iter_mut().rev().find(|z| z.component_id == component_id) {
                    zone.parent_vehicle_id = vehicle_id;
                }
            }
            // A fire not loaded yet is told with its parent when it is;
            // UNVERIFIED: one already told keeps the parent it was told
            // with.
            5 => {
                let s = &mut *self.s;
                let crate::streamer::Streamer { away, loading, .. } = &mut s.streamer;
                let fire = s.loose.iter_mut().chain(loading.iter_mut().flat_map(|p| p.objects.iter_mut())).find(|o| o.id as u32 == object_id).or_else(|| away.get_mut(object_id));
                if let Some(fire) = fire {
                    fire.fire_vehicle_parent_id = vehicle_id as i32;
                }
            }
            _ => {}
        }
    }

    fn despawn_vehicle(&mut self, vehicle_id: u32, instant: bool) -> bool {
        // `sub_1405AA020`: at once (`V+0`, the despawn callback now), or
        // discarded (`V+1`: a loaded one when it is let go).
        if instant {
            self.s.despawn_vehicle(vehicle_id)
        } else {
            self.s.discard_vehicle(vehicle_id)
        }
    }

    fn currency(&self) -> (i64, i64) {
        (i64::from(self.s.money as i32), i64::from(self.s.research as i32))
    }

    fn set_currency(&mut self, money: i64, research: Option<i64>) {
        let event = self.s.set_currency(money, research);
        self.tell(None, &event);
    }

    fn time_of_day(&self) -> (u32, u32) {
        (self.s.time_of_day, self.s.day_ticks)
    }

    fn ocean_floor(&self, at: [f64; 3]) -> Option<f32> {
        self.s.world.as_ref()?.sea_floor_height_at(at[0], at[2])
    }

    fn tile(&self, at: [f64; 3]) -> Option<Tile> {
        let cell = ((at[0] / sw_core::ground::TILE).round() as i32, (at[2] / sw_core::ground::TILE).round() as i32);
        let (x, y, name) = self.s.world.as_ref()?.tiles().into_iter().find(|(x, y, _)| (*x, *y) == cell)?;
        let (sea_floor, cost) = self.s.tile_facts.get(&(x, y)).copied().unwrap_or((-6.0, 0));
        Some(Tile { name, sea_floor, cost, purchased: self.s.owned.contains(&(x, y)) })
    }

    fn tile_transform(&self, at: [f64; 3], name: &str, range: f32) -> Option<[f64; 3]> {
        nearest_tile_transform(self.s.world.as_ref()?.tiles(), at, name, range)
    }

    fn start_tile(&self) -> Option<(String, [f64; 3])> {
        let at = self.s.world.as_ref()?.spawn_position();
        Some((self.tile(at).map_or_else(String::new, |t| t.name), at))
    }

    fn settings(&self) -> Vec<(&'static str, Setting)> {
        self.s.addons.as_ref().map_or_else(Vec::new, |h| h.state.settings.clone())
    }

    fn dlc(&self) -> [bool; 3] {
        self.s.addons.as_ref().map_or([false; 3], |h| h.state.dlc)
    }

    fn seasonal_event(&self) -> u32 {
        self.s.event_flags
    }

    fn game_date(&self) -> (i32, i32, i32) {
        self.s.game_date()
    }

    fn addon_weather(&self, at: [f64; 3]) -> [f32; 5] {
        if self.s.sky.weather.has_noise() {
            self.s.sky.weather.addon_values(at)
        } else {
            [0.0; 5]
        }
    }

    fn millis(&self) -> i64 {
        self.s.addons.as_ref().map_or(0, |h| h.state.started.elapsed().as_millis() as i64)
    }

    fn new_map_id(&mut self) -> i64 {
        let state = self.state();
        state.map_ids += 1;
        state.map_ids
    }

    fn spawn_explosion(&mut self, at: [f64; 3], magnitude: f32) {
        self.s.spawn_explosion(at, magnitude);
    }

    fn spawn_fire(&mut self, at: &sw_script::addon::Matrix, size: f32, magnitude: f32, lit: bool, explosive: bool, parent: u32, explosion: f32) -> Option<i64> {
        // `sub_1404AF510` (0x1404AF734..): an explosive fire starts at 0
        // and goes off at `0.4 + 0.4 * rand / 32767`, any other at 0.5.
        let (magnitude, ignition) = if explosive {
            (0.0, (sw_core::fish::crt_rand() & 0x7FFF) as f32 / 32767.0 * 0.4 + 0.4)
        } else {
            (magnitude, 0.5)
        };
        self.s.spawn_fire(*at, size, magnitude, lit, explosive, parent, ignition, explosion).map(i64::from)
    }

    fn set_fire_data(&mut self, id: u32, lit: bool, explode: bool) {
        self.s.set_fire_data(id as i32, lit, explode);
    }

    fn fire_data(&self, id: u32) -> Option<bool> {
        // `sub_1405ACB50` looks in the whole object ring: an object that
        // is no loose one (a character, one kept away) answers its own
        // `+1316`, which the constructor sets for every object.
        self.s.fire_data(id as i32).or_else(|| self.s.object_ref(id).map(|o| o.is_fire_lit))
    }

    fn spawn_special_wave(&mut self, whirlpool: bool, at: &sw_script::addon::Matrix, magnitude: f32) -> bool {
        self.s.spawn_special_wave(whirlpool, at, magnitude)
    }

    fn cancel_special_wave(&mut self) {
        self.s.cancel_special();
    }

    fn spawn_tornado(&mut self, at: &sw_script::addon::Matrix) -> bool {
        self.s.spawn_tornado(at)
    }

    fn spawn_meteor(&mut self, shower: bool, at: &sw_script::addon::Matrix, magnitude: f32, tsunami: bool) -> bool {
        self.s.spawn_meteor(shower, at, magnitude, tsunami)
    }

    fn add_damage(&mut self, vehicle_id: u32, amount: f32, radius: f32, voxel: [i32; 3]) -> bool {
        self.s.add_damage(vehicle_id, amount, radius, voxel)
    }

    fn tell_item(&mut self, peer: Option<u16>, type_id: u32, body: Vec<u8>) {
        // clearRadiation (0x140513530): the host is one of those it tells.
        if type_id == 159 && peer.is_none() {
            self.s.contamination.clear();
        }
        // The original queues it on each in-game peer's connection that
        // matches (`peer+128`), 0xFFFF for every one.
        let item = PoolItem { type_id, body };
        for p in self.loaded(peer) {
            p.events.push(item.clone());
        }
    }

    fn zones(&self) -> &[sw_script::playlist::Zone] {
        self.s.addons.as_ref().map_or(&[], |h| &h.state.zones)
    }

    fn custom_command(&mut self, text: &str) {
        // `sub_1405A3BD0`: the words cut at every " ", empty ones kept
        // (`sub_1400CF520`), then `sub_1404DAD50(.., 0xFFFF, 1, 1)`.
        // The original calls every addon at once, the calling one too;
        // here they are told after the call, with the tick's callbacks.
        self.s.own_addon_command(text, -1);
    }

    fn kill_character(&mut self, object_id: u32) {
        // `sub_1404A9650`: for an object there is (vt+72), the peer whose
        // character it is (`obj+1068`) to vt+528 `sub_1405A3D10` ->
        // `sub_1404DB7F0` (`onPlayerDie`; nothing for no peer); then event
        // 100 to every peer in the game, the host's own copy too
        // (`sub_1405F8100`). The original calls `onPlayerDie` at once.
        let s = &mut *self.s;
        if let Some(object) = s.object_mut(object_id) {
            crate::character::kill(object);
            let peer = s.peers.iter().find(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == object_id)).cloned();
            if let Some(peer) = peer {
                s.addon_player("onPlayerDie", &peer);
            }
        }
        s.tell_everyone(&Event::KillCharacter { object_id });
    }

    fn set_weather(&mut self, fog: f32, rain: f32, wind: f32) {
        // `sub_1401D7DC0`: `W+148` fog, `+156` rain, `+164` wind; event 90
        // (`sub_14015F570`: rain, fog, wind, direction) to the peers in the
        // game.
        self.s.sky.weather.set_targets(rain, fog, wind);
        let body = self.s.sky.event_90();
        self.s.tell_everyone_item(&PoolItem { type_id: 90, body });
    }

    fn set_character_data(&mut self, object_id: u32, hp: f32, interactable: bool, ai: bool) -> bool {
        // `sub_1405A6960`: `obj+1012` health; a character that is no
        // player's (`+296` not 0) gets `+296 = interactable ? 1 : 2` and
        // `+941 = ai`. Then event 42 `set_character_data` {u32 id, f32 hp,
        // u8 interactable, u8 ai} to every peer, as the script gave them.
        let s = &mut *self.s;
        let Some(object) = s.object_mut(object_id) else { return false };
        match &mut object.body {
            sw_proto::object::Body::Character { vitals, character } => {
                vitals.health = hp;
                if character.char_type != 0 {
                    character.char_type = if interactable { 1 } else { 2 };
                    character.is_ai = ai;
                }
            }
            sw_proto::object::Body::Creature { vitals, .. } | sw_proto::object::Body::Animal { vitals, .. } => vitals.health = hp,
            _ => {}
        }
        let mut body = Vec::with_capacity(10);
        body.extend_from_slice(&object_id.to_le_bytes());
        body.extend_from_slice(&hp.to_le_bytes());
        body.push(u8::from(interactable));
        body.push(u8::from(ai));
        s.tell_everyone_item(&PoolItem { type_id: 42, body });
        true
    }

    fn set_character_item(&mut self, object_id: u32, slot: u32, item: u32, active: bool, int_value: u32, float_value: f32) -> bool {
        // `sub_1405A6BA0`: for an object there is, an id below 155 and a
        // slot not 0, and an item of the slot's kind - an outfit only in
        // 10, a large one only in 1, a small one in 2 to 9; item 0 empties
        // any slot (`qword_140AB7690[25 * item]`): {type, float, int,
        // active, colour -1, 0, 0} into the slot (`sub_140449380`), then
        // event 38 with "equipped" set to every peer.
        let fits = slot != 0
            && item < 155
            && (item == 0
                || match sw_core::item::slot_kind(item) {
                    Some(3) => slot == 10,
                    Some(2) => slot == 1,
                    Some(1) => (2..=9).contains(&slot),
                    _ => false,
                });
        let s = &mut *self.s;
        let Some(object) = s.object_mut(object_id) else { return false };
        if !fits {
            return false;
        }
        let item = sw_proto::object::Item { item, oxygen: float_value, uses: int_value, is_active: active, ..sw_proto::object::Item::EMPTY };
        crate::character::set_slot(object, slot, item);
        let event = crate::character::set_inventory_item(object_id, slot, &item, true);
        s.tell_everyone_item(&event);
        true
    }

    fn character_item(&self, object_id: u32, slot: u32) -> Option<u32> {
        // `obj + 28 * (slot + 21)`: the type in a slot of the inventory;
        // the original reads whatever is there for any slot and object,
        // here 0 for what is not a slot of a character (slot 0, the
        // unsent one, is never filled).
        let object = self.s.object_ref(object_id)?;
        Some(crate::character::slot(object, slot).map_or(0, |i| i.item))
    }

    fn oil_deposits(&self) -> Vec<(usize, [f64; 3], f32, f32)> {
        // UNVERIFIED: the original keeps a freed deposit's entry in its
        // list (the keys skip it); here the list closes up.
        self.s.oil.deposits.iter().enumerate().map(|(k, d)| (k + 1, d.position, d.radius, d.oil)).collect()
    }

    fn player_access(&mut self, peer: u16, change: Access) {
        self.s.player_access(peer, change);
    }

    fn save(&mut self, name: Option<&str>) {
        // `sub_140515620`: "?save", or "?save " and the name, as the host's
        // own chat line (`game+1472`), so that a name with a space in it is
        // no save but a command for the addons.
        match name {
            Some(name) if name.contains(' ') => self.s.own_addon_command(&format!("?save {name}"), 0),
            name => self.s.ask_for_save(name),
        }
    }

    fn tile_inventory(&mut self, at: [f64; 3]) -> TileInventory {
        // The first lookup makes the original's initialized row in the
        // shared world warehouse.
        let key = tile_key(at);
        let tile = (key as u32 as i32, (key >> 32) as u32 as i32);
        self.s.world.as_mut().map_or_else(TileInventory::default, |world| world.tile_inventory(tile))
    }

    fn set_tile_inventory(&mut self, at: [f64; 3], inventory: TileInventory) {
        // `sub_1405B1270`; event 169 `update_workbench_inventory` to every
        // peer, using the same row first-spawn fuel consumes.
        let key = tile_key(at);
        let tile = (key as u32 as i32, (key >> 32) as u32 as i32);
        if let Some(world) = self.s.world.as_mut() {
            world.set_tile_inventory(tile, inventory);
            let item = crate::world::World::tile_inventory_item(tile, inventory);
            self.s.tell_everyone_item(&item);
        }
    }

    fn clean_vehicles(&mut self) {
        // `sub_140600110`: every record with `V+209 player_created` (1 when
        // made, 0 for an addon component's vehicle and the map's) goes,
        // with `onVehicleDespawn(id, -1)`.
        let mut ids: Vec<u32> = self.s.world.as_ref().map_or_else(Vec::new, |w| w.records().filter(|v| v.record.player_created).map(|v| v.id).collect());
        ids.sort_unstable();
        for id in ids {
            self.s.despawn_vehicle(id);
        }
    }

    fn spawn_object(&mut self, at: Matrix, kind: u32) -> Option<u32> {
        // `sub_140452B50`: the counter at `game+21216`, the constructor
        // `sub_140443120` with that type, into the ring; whatever the type
        // (no DLC is looked at). The blocks are the constructor's: a
        // character of type 1 (`constructed_character`), an animal of type
        // 0 and a creature of type 28 at scale 1, health 100; an empty item
        // (`+192`), a bomb fixed to nothing (`+232`, `+236`, `+240` -1), a
        // drill of 1 segment (`+276`). A cartridge (64) is not made: the
        // constructor leaves its `+224` type as the heap had it.
        // `sub_1404525C0` puts it into the tree of objects not loaded: the
        // streamer's next pass loads it (`onObjectLoad`, the add for the
        // clients) when a player is near, as a component's object.
        use sw_proto::object::{kind as k, Body, Bomb, Item, Vitals};
        let body = match kind {
            k::LOOT => Body::Loot { loot_type: 0 },
            k::CHARACTER => Body::Character { vitals: Vitals::default(), character: constructed_character() },
            k::ANIMAL => Body::Animal { vitals: Vitals::default(), animal_type: 0, scale: 1.0, is_perch: false },
            k::CREATURE => Body::Creature { vitals: Vitals::default(), creature_type: 28, scale: 1.0 },
            k::ITEM => Body::Item(Item::EMPTY),
            k::BOMB => Body::Bomb {
                item: Item::EMPTY,
                bomb: Bomb { vehicle_id: -1, body_id: -1, unique_id: -1, body_offset: [0.0; 3], component: false, component_voxel: [0; 3] },
            },
            k::DRILL => Body::Drill { segments: 1 },
            k::CARTRIDGE => return None,
            other => Body::Other(other),
        };
        let id = self.s.world.as_mut()?.new_object_id();
        self.s.add_away(Object::new(id, body, at));
        // A creature without the arid DLC: its serializer, writing it for
        // the clients or a save, sets `obj+4` (`object_serialization.md`
        // 4.1), and the manager takes it out. UNVERIFIED: here it goes at
        // once, before it is loaded, so no client is told of it; the
        // original may tell its add before its removal.
        if kind == k::CREATURE && !self.dlc()[1] {
            self.despawn_object(id as u32, true);
        }
        Some(id as u32)
    }

    fn rand(&mut self) -> u32 {
        self.s.host_rand()
    }

    fn spawn_character(&mut self, at: Matrix, outfit: u32) -> Option<u32> {
        // `sub_1405A4820`: `rand()` for the colour seed, then
        // `sub_140452D80` with character type 1.
        let seed = self.s.host_rand() as i32;
        let object = self.s.new_npc(at, 1, outfit, seed)?;
        let id = object.id as u32;
        self.s.add_away(object);
        Some(id)
    }

    fn spawn_animal(&mut self, at: Matrix, kind: u32, scale: f32) -> Option<u32> {
        let object = self.s.new_animal(at, kind, scale)?;
        let id = object.id as u32;
        self.s.add_away(object);
        Some(id)
    }

    fn spawn_creature(&mut self, at: Matrix, kind: u32, scale: f32) -> Option<u32> {
        let object = self.s.new_creature(at, kind, scale)?;
        let id = object.id as u32;
        self.s.add_away(object);
        Some(id)
    }

    fn set_creature_move_target(&mut self, object_id: u32, at: [f64; 3]) {
        // `sub_1405A4BC0`: through the object's `+144` and its `+16`, the
        // creature's AI, which a loaded creature has: `+984..+1000` the
        // place; on the host it also goes to state 2 (walk there), the
        // state before kept, its ticks and path reset. Kept here for a
        // creature (type 72) only: what the original writes through
        // another type's `+144` is not a creature's AI.
        let is_creature = self.s.object_ref(object_id).is_some_and(|o| o.kind() == sw_proto::object::kind::CREATURE);
        if is_creature {
            self.state().creature_targets.insert(object_id, at);
        }
    }

    fn vehicles_by_name(&self, name: &[u8]) -> Vec<u32> {
        // `sub_1405AA570`: every record of the ring at `game+48`, in its
        // order, whose `V+192` has exactly those bytes (its length, then
        // `memcmp`). `V+192` as `getVehicleData` has it: a workbench
        // spawn's map icon name or empty. The ring's order is the one they
        // were made in, loaded or not (seen on the original); its map's own
        // vehicles are among them, which have no record here.
        let mut ids: Vec<u32> = self.s.world.as_ref().map_or_else(Vec::new, |w| w.records().filter(|v| record_name(v).as_bytes() == name).map(|v| v.id).collect());
        ids.sort_unstable();
        ids
    }

    fn ai(&self, object_id: u32) -> Option<AiRecord> {
        self.s.object_ref(object_id)?;
        Some(self.s.addons.as_ref().and_then(|h| h.state.ai.get(&object_id).copied()).unwrap_or_default())
    }

    fn set_ai(&mut self, object_id: u32, set: AiSet) -> bool {
        // Kept for `getAITarget`; nothing here acts on them (NPCs' AI is
        // not ported).
        if self.s.object_ref(object_id).is_none() {
            return false;
        }
        self.state().ai.entry(object_id).or_default().apply(set);
        true
    }

    fn set_ai_vehicle_team(&mut self, vehicle_id: u32, team: u32) -> bool {
        // vt+80 `sub_1405A6820`: the first record of the ring at `game+48`
        // with that id gets `V+352` (its AI's team), and every peer of the
        // game event 151 `set_vehicle_team` {u32 vehicle, u32 team};
        // whether there was the record. Kept here; no vehicle AI reads it.
        if self.s.world.as_ref().and_then(|w| w.record(vehicle_id)).is_none() {
            return false;
        }
        self.state().vehicle_teams.insert(vehicle_id, team);
        let mut body = vehicle_id.to_le_bytes().to_vec();
        body.extend_from_slice(&team.to_le_bytes());
        self.s.tell_everyone_item(&PoolItem { type_id: 151, body });
        true
    }

    fn set_object_name(&mut self, object_id: u32, name: &[u8]) -> bool {
        // `obj+1224`, kept with the object and sent with it to whoever
        // loads it later; nothing is told now.
        let text = String::from_utf8_lossy(name).into_owned();
        let Some(object) = self.s.object_mut(object_id) else { return false };
        if let sw_proto::object::Body::Character { character, .. } = &mut object.body {
            if character.char_type == 0 {
                return false;
            }
            character.network_name = name.to_vec();
            return true;
        }
        self.state().object_names.insert(object_id, text);
        true
    }

    fn set_game_setting(&mut self, name: &[u8], on: bool, number: i32) {
        // `sub_1404B8230`: the field of the settings (`sub_1401B2F70`) of
        // that name; `starting_currency` gets the boolean (the original's
        // slip), `day_length` the number with request 75, an
        // `unlock_all_islands` switched on request 26; then request 72
        // (`sub_140168B90`) with the 33 switches in its order, which the
        // host takes as it takes a player's. An unknown name changes
        // nothing and still sends 72.
        let Ok(name) = std::str::from_utf8(name) else { return self.host_switches(None) };
        let state = self.state();
        let mut set = |key: &str, value: Setting| {
            if let Some(entry) = state.settings.iter_mut().find(|(k, _)| *k == key) {
                entry.1 = value;
            }
        };
        match name {
            "day_length" => {
                set("day_length", Setting::Number(f64::from(number)));
                set("night_length", Setting::Number(f64::from(number)));
            }
            // Not one `getGameSettings` lists.
            "starting_currency" | "night_length" => {}
            other => set(other, Setting::Bool(on)),
        }
        if name == "day_length" {
            // `sub_1404B8230` writes the field at once (`*(u32 *)settings =
            // value`, then request 75 from it), so the host's day is the
            // new one before the request's event 139 comes back.
            self.s.set_day_length(number as u32);
            self.s.menu_from(None, 75, &number.to_le_bytes());
        }
        if name == "unlock_all_islands" && on {
            self.s.menu_from(None, 26, &[]);
        }
        // Where each setting is in request 72 (the arguments of
        // `sub_140168B90`: `+50 +74 +76 +75 +77 +78 +79 +83 +8 +51 +52 +53
        // +54 +55 +88 +89 +90 +72 +73 +91 +56 +57 +81 +80 +61 +62 +58 +59
        // +60 +63 +64 +65 +10` of the settings).
        let at = match name {
            "settings_menu_lock" => Some(0),
            "vehicle_damage" => Some(1),
            "npc_damage" => Some(2),
            "player_damage" => Some(3),
            "sharks" => Some(4),
            "megalodon" => Some(5),
            "lightning" => Some(6),
            "infinite_money" => Some(8),
            "infinite_batteries" => Some(9),
            "infinite_fuel" => Some(10),
            "engine_overheating" => Some(11),
            "ceasefire" => Some(12),
            "infinite_ammo" => Some(13),
            "map_show_players" => Some(14),
            "map_show_vehicles" => Some(15),
            "show_3d_waypoints" => Some(16),
            "third_person" => Some(17),
            "third_person_vehicle" => Some(18),
            "show_name_plates" => Some(19),
            "no_clip" => Some(20),
            "map_teleport" => Some(21),
            "fast_travel" => Some(22),
            "teleport_vehicle" => Some(23),
            "cleanup_vehicle" => Some(24),
            "clear_fow" => Some(25),
            "vehicle_spawning" => Some(26),
            "photo_mode" => Some(27),
            "respawning" => Some(28),
            "override_weather" => Some(29),
            "settings_menu" => Some(32),
            _ => None,
        };
        self.host_switches(at.map(|at| (at, on)));
    }

    fn vehicle_fire_count(&self, vehicle_id: u32) -> u32 {
        // The loaded vehicle's bodies in order, each body's fire set
        // (`body+4632`) counted, summed as u32.
        let Some(vehicle) = self.s.world.as_ref().and_then(|w| w.spawned().iter().find(|v| v.id == vehicle_id)) else { return 0 };
        let Some(logic) = vehicle.logic.as_ref() else { return 0 };
        let fires = logic.fires();
        (0..).map_while(|body| fires.body(body)).fold(0u32, |n, f| n.wrapping_add(f.count()))
    }

    fn set_character_seated(&mut self, object_id: u32, vehicle_id: u32, seat: ComponentKey) {
        // A character with its entity (UNVERIFIED: every character object
        // here is taken to have one; creatures, the other branch, are not
        // made here); the vehicle loaded; the seat by `sub_14073FCA0`
        // (custom name) or its origin voxel, in the seats' list; free or
        // already the character's (the name branch also wants no creature
        // there). Then request 12 {character, vehicle, body, voxel} into
        // the host's queue (`game+640+832`): sat as a player's request,
        // and told as event 20 from peer 0.
        let s = &mut *self.s;
        if !matches!(s.object_ref(object_id).map(|o| &o.body), Some(sw_proto::object::Body::Character { .. })) {
            return;
        }
        let (Some(world), Some(catalog)) = (s.world.as_ref(), s.catalog.as_mut()) else { return };
        let Some(vehicle) = world.spawned().iter().find(|v| v.id == vehicle_id) else { return };
        let Some((body, index)) = find_listed(catalog, &vehicle.definition, Listed::Seat, &seat) else { return };
        let voxel = vehicle.definition.component_plans[body as usize][index].position;
        let place = crate::seat::SeatPlace { vehicle: vehicle_id, body, voxel };
        if s.seats.occupant(place).is_some_and(|by| by != object_id) {
            return;
        }
        let mut request = Vec::with_capacity(24);
        for word in [object_id, vehicle_id, body, voxel[0] as u32, voxel[1] as u32, voxel[2] as u32] {
            request.extend_from_slice(&word.to_le_bytes());
        }
        // A request object into the host's queue (`sub_1405B1C20`:
        // `c_client_to_server_request_attach_character_to_seat`,
        // `sub_1401686F0(+832)`), taken in at the start of the next tick
        // ([`Sessions::host_requests`]): the seat, `onPlayerSit` and event 20
        // come then, not within this `onTick`.
        s.host_queue.push((crate::seat::ATTACH_TO_SEAT, request));
    }

    fn clear_oil_spill(&mut self) {
        // `sub_140605780`; every addon's `onClearOilSpill`, after this call
        // rather than at once.
        self.s.oil_spill_mut().clear();
        self.s.addon_event("onClearOilSpill", Vec::new());
    }

    fn spawn_equipment(&mut self, at: Matrix, item: i32, int_value: i32, float_value: f32) -> Option<u32> {
        let item = item as u32;
        if item.wrapping_sub(82) <= 42 || item.wrapping_sub(125) <= 23 {
            // A fish: event 104 `spawn_fish` to every peer - the species
            // (`sub_1401F0C70`: items 83 to 148 are 1 to 66, any other 0),
            // the size (the int value, at most 3), the place, the matrix's
            // third column, 1.0 - and 0 for the id.
            let species: u32 = if (83..=148).contains(&item) { item - 82 } else { 0 };
            let size = if int_value >= 4 { 3 } else { int_value } as u32;
            let direction = [
                (at[4] * 0.0 + at[0] * 0.0 + at[8]) as f32,
                (at[5] * 0.0 + at[1] * 0.0 + at[9]) as f32,
                (at[6] * 0.0 + at[2] * 0.0 + at[10]) as f32,
            ];
            let event = Event::SpawnFish { dword_10: species, dword_14: size, position: [at[12], at[13], at[14]], direction, float_3c: 1.0 };
            self.s.tell_everyone(&event);
            return Some(0);
        }
        // A dropped item (type 65): {type, the float, the int, off,
        // colour white} (`+192..`).
        let id = self.s.world.as_mut()?.new_object_id();
        let carried = sw_proto::object::Item { item, oxygen: float_value, uses: int_value as u32, ..sw_proto::object::Item::EMPTY };
        self.s.add_loose(Object::new(id, sw_proto::object::Body::Item(carried), at));
        Some(id as u32)
    }
}

/// A vehicle record's `V+192` name: a workbench spawn's is its map icon's
/// custom name or empty (`sub_140654240`, 1.15.33), the only place that
/// writes it: any other vehicle has none.
fn record_name(v: &crate::vehicle::Vehicle) -> &str {
    if v.workbench.is_some() {
        &v.definition.icon_name
    } else {
        ""
    }
}

/// Whether a cell is on the main world's grid.
fn on_first_grid(x: i32, z: i32) -> bool {
    (-128..128).contains(&x) && (-128..128).contains(&z)
}

/// The animal of an animal component's `animal_type` (`sub_1404D7C80`
/// case 8): 0 and 1 are themselves, 4 a shark (0) of scale 11, 5 type 4,
/// any other type 3; the scale 1 but for 4.
fn component_animal(animal_type: i32) -> (u32, f32) {
    match animal_type {
        4 => (0, 11.0),
        0 => (0, 1.0),
        1 => (1, 1.0),
        5 => (4, 1.0),
        _ => (3, 1.0),
    }
}

impl Sessions {
    /// A character component (`sub_1404D7C80` case 2): at the placement
    /// with its rotation made the identity (`+152..+232`, the place and
    /// the fourth row kept); its `character_type` when 1 or 2, else 2;
    /// the seed `rand() % 0xFFFF` drawn before `sub_140452D80`; the display
    /// name as its name (`+1224`); a `character_special_outfit` other than
    /// 0 put into slot 10 (`sub_140449380`) as a new one of its kind - its
    /// charge and uses from the item table (`byte_140AB76A0`,
    /// `qword_140AB76A8`) - of a colour: for 79 and 80 orange or, on a
    /// `(u16)(rand() % 2)` not 0, white; else `sub_1400C9700(hue, sat, 1)`
    /// of two draws, the first the saturation.
    /// The original also writes the 2 back into the component's
    /// definition; not kept here (the next spawn makes it 2 the same).
    fn component_npc(&mut self, component: &Component, at: Matrix) -> Option<Object> {
        let mut at = at;
        for (k, v) in [(0, 1.0), (1, 0.0), (2, 0.0), (4, 0.0), (5, 1.0), (6, 0.0), (8, 0.0), (9, 0.0), (10, 1.0)] {
            at[k] = v;
        }
        let char_type = match component.character_type as u32 {
            t @ (1 | 2) => t,
            _ => 2,
        };
        let seed = i32::from((self.host_rand() % 0xFFFF) as u16);
        let mut object = self.new_npc(at, char_type, component.outfit as u32, seed)?;
        if let sw_proto::object::Body::Character { character, .. } = &mut object.body {
            character.network_name = component.display_name.as_bytes().to_vec();
        }
        let special = component.special_outfit;
        if special != 0 {
            let color = if (special as u32).wrapping_sub(79) <= 1 {
                if (self.host_rand() % 2) as u16 != 0 { [0xFF; 4] } else { (-16_756_737i32).to_le_bytes() }
            } else {
                let saturation = (f64::from(self.host_rand() & 0x7FFF) / 32767.0) as f32 + 0.0;
                let hue = (f64::from(self.host_rand() & 0x7FFF) / 32767.0) as f32 + 0.0;
                hue_colour(hue, saturation, 1.0)
            };
            let kind = sw_core::item::kind(special).unwrap_or(sw_core::item::ItemKind { uses: 0, stack: 0, charge: 0.0 });
            let item = sw_proto::object::Item { item: special as u32, oxygen: kind.charge, uses: kind.uses as u32, color, ..sw_proto::object::Item::EMPTY };
            crate::character::set_slot(&mut object, 10, item);
        }
        Some(object)
    }

    /// `sub_140452D80`: a character of the constructor (an id of the
    /// counter at `game+21216`), `+296` the character type, `+300` the
    /// orientation 0, `+288` the outfit, `+292` the seed, `+320` (is_male)
    /// `(u16)(rand() % 2) == 1` drawn now, and the tail offset `+308` the
    /// matrix's third column turned back, computed as the original does.
    /// `None` without a world. The caller puts it into the ring.
    fn new_npc(&mut self, at: Matrix, char_type: u32, outfit: u32, seed: i32) -> Option<Object> {
        use sw_proto::object::{Body, Vitals};
        let id = self.world.as_mut()?.new_object_id();
        let mut character = constructed_character();
        character.char_type = char_type;
        character.outfit = outfit;
        character.color_seed = seed;
        character.visual.is_male = (self.host_rand() % 2) as u16 == 1;
        character.tail_offset = [
            (at[4] * 0.0 + at[0] * 0.0 - at[8] * 1.0) as f32,
            (at[5] * 0.0 + at[1] * 0.0 - at[9] * 1.0) as f32,
            (at[6] * 0.0 + at[2] * 0.0 - at[10] * 1.0) as f32,
        ];
        Some(Object::new(id, Body::Character { vitals: Vitals::default(), character }, at))
    }

    /// `sub_140452F20`: an animal (type 59) of the constructor, the health
    /// of its kind and scale, `+1396` the kind, `+1400` the scale.
    fn new_animal(&mut self, at: Matrix, kind: u32, scale: f32) -> Option<Object> {
        use sw_proto::object::{Body, Vitals};
        let id = self.world.as_mut()?.new_object_id();
        let health = animal_health(kind, scale);
        let vitals = Vitals { health, max_health: health, ..Vitals::default() };
        Some(Object::new(id, Body::Animal { vitals, animal_type: kind, scale, is_perch: false }, at))
    }

    /// `sub_140453060`: nothing without the arid DLC; else a creature (type
    /// 72) of the constructor, the health and team of its definition
    /// (`sub_14041C7C0`), `+1408` the kind, `+1412` the scale. The team is
    /// the AI's (`+976`), kept with the addons' AI fields, not sent.
    fn new_creature(&mut self, at: Matrix, kind: u32, scale: f32) -> Option<Object> {
        use sw_proto::object::{Body, Vitals};
        let arid = self.addons.as_ref().is_some_and(|h| h.state.dlc[1]);
        if !arid || kind as usize >= CREATURES.len() {
            return None;
        }
        let id = self.world.as_mut()?.new_object_id();
        let (health, team) = creature_health_and_team(kind, scale);
        let vitals = Vitals { health, max_health: health, ..Vitals::default() };
        if let Some(h) = self.addons.as_mut() {
            h.state.ai.entry(id as u32).or_default().team = team;
        }
        Some(Object::new(id, Body::Creature { vitals, creature_type: kind, scale }, at))
    }

    /// An object of the ring `game+21224` by id: a player's character, a
    /// character a player left, a loose object, or one the streamer keeps
    /// away or is loading (the ring has them all, loaded or not).
    pub(super) fn object_ref(&self, object_id: u32) -> Option<&Object> {
        self.peers
            .iter()
            .filter_map(|p| p.character.as_ref())
            .chain(self.departed.iter().map(|(_, c)| c))
            .chain(&self.loose)
            .chain(self.streamer.loading.iter().flat_map(|p| &p.objects))
            .find(|o| o.id as u32 == object_id)
            .or_else(|| self.streamer.away.get(object_id))
    }

    fn object_mut(&mut self, object_id: u32) -> Option<&mut Object> {
        let crate::streamer::Streamer { away, loading, .. } = &mut self.streamer;
        self.peers
            .iter_mut()
            .filter_map(|p| p.character.as_mut())
            .chain(self.departed.iter_mut().map(|(_, c)| c))
            .chain(self.loose.iter_mut())
            .chain(loading.iter_mut().flat_map(|p| p.objects.iter_mut()))
            .find(|o| o.id as u32 == object_id)
            .or_else(|| away.get_mut(object_id))
    }

    /// The admin functions of addons (`sub_140173580` kick, `sub_1401737A0`
    /// ban, `sub_140173A20` / `sub_140173C30` admin, `sub_140173EE0` /
    /// `sub_140174160` auth) on the peer of that id, if there is one.
    pub(super) fn player_access(&mut self, peer_id: u16, change: Access) {
        let Some(index) = self.peers.iter().position(|p| p.peer_id == peer_id) else { return };
        let account = self.peers[index].account_id;
        let name = String::from_utf8_lossy(&self.peers[index].name).into_owned();
        let in_admins = |s: &Sessions| s.access_lists.0.contains(&account);
        let in_auth = |s: &Sessions| in_admins(s) || s.access_lists.1.contains(&account);
        let text = match change {
            // An admin of the list is neither kicked nor banned.
            Access::Kick | Access::Ban if in_admins(self) => return,
            Access::Kick => {
                self.kicks.push(peer_id);
                format!("Kicked {name}")
            }
            Access::Ban => {
                self.kicks.push(peer_id);
                self.access_changes.push(AccessChange::Ban(account));
                format!("[Server] Banned {name}")
            }
            Access::AddAdmin => {
                self.peers[index].is_admin = true;
                if !in_admins(self) {
                    self.access_lists.0.push(account);
                }
                self.access_changes.push(AccessChange::AddAdmin(account));
                self.tell_peer_data(peer_id, true, in_auth(self));
                format!("Admin {name}")
            }
            Access::RemoveAdmin => {
                self.peers[index].is_admin = false;
                self.access_lists.0.retain(|a| *a != account);
                self.access_changes.push(AccessChange::RemoveAdmin(account));
                self.tell_peer_data(peer_id, false, in_auth(self));
                format!("De-Admin {name}")
            }
            Access::AddAuth => {
                self.peers[index].is_auth = true;
                if !in_auth(self) {
                    self.access_lists.1.push(account);
                    self.access_changes.push(AccessChange::AddAuth(account));
                }
                self.tell_peer_data(peer_id, in_admins(self), true);
                format!("Authed {name}")
            }
            Access::RemoveAuth => {
                self.peers[index].is_auth = false;
                self.access_lists.1.retain(|a| *a != account);
                self.access_changes.push(AccessChange::RemoveAuth(account));
                self.tell_peer_data(peer_id, in_admins(self), false);
                format!("De-Authed {name}")
            }
        };
        self.info(format!("access: {text}"));
        self.tell_everyone(&Event::ChatMessage { text: text.into_bytes(), sender: b"[Server]".to_vec() });
    }

    /// Event 141 `update_peer_data` (`sub_14015D030`): u16 peer, u8 admin,
    /// u8 auth, to every peer.
    fn tell_peer_data(&mut self, peer_id: u16, admin: bool, auth: bool) {
        let mut body = peer_id.to_le_bytes().to_vec();
        body.push(u8::from(admin));
        body.push(u8::from(auth));
        self.tell_everyone_item(&PoolItem { type_id: 141, body });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::handshake::tests::{good_handshake, AnyTicket};
    use crate::session::{Outgoing, PeerId};
    use sw_proto::{ClientRequest, Message, Pool, PoolItem, Request, Requests};

    #[test]
    fn player_look_direction_uses_yaw_pitch_and_the_characters_current_angles() {
        use std::f32::consts::{FRAC_PI_2, FRAC_PI_6};

        let forward = player_look_direction([0.0, 0.0]);
        assert!(
            forward[0].abs() < 1e-6
                && forward[1].abs() < 1e-6
                && (forward[2] - 1.0).abs() < 1e-6
        );
        let down = player_look_direction([0.0, FRAC_PI_2]);
        assert!(
            down[0].abs() < 1e-6 && (down[1] + 1.0).abs() < 1e-6 && down[2].abs() < 1e-6
        );

        assert_eq!(forward[1].to_bits(), 0.0f32.to_bits());
        assert!(player_look_direction([f32::NAN, 0.0]).iter().all(|v| v.is_nan()));

        let mut s = Sessions::new();
        let character = Object::new_player(40, 1, 42, b"alice", [0.0; 3], true);
        s.peers.push(Peer {
            peer_id: 1,
            account_id: 42,
            name: b"alice".to_vec(),
            state: PeerState::Loaded,
            is_admin: false,
            is_auth: false,
            waiting_since_ms: None,
            packets: 0,
            last_packet_ms: 0,
            silent: false,
            queue: Vec::new(),
            bulk: Vec::new(),
            update_at: None,
            events: Vec::new(),
            raw: Vec::new(),
            cursor: None,
            character: Some(character),
            stats: super::super::NetStats { peer_id: 1, ..super::super::NetStats::default() },
            transform: None,
            world_at: None,
            view: None,
            animation: super::super::Animation::default(),
            hold_off_ticks: 0,
            workbench: None,
            map_vehicles: Default::default(),
            scope: None,
            talking: false,
            asleep: false,
        });
        let initial = Game { s: &mut s }.player_look_direction(1).unwrap();
        assert!(
            initial[0].abs() < 1e-6 && initial[1].abs() < 1e-6 && (initial[2] - 1.0).abs() < 1e-6
        );

        let look = [0.0f32, 0.0, FRAC_PI_2, FRAC_PI_6];
        let body: Vec<u8> = look.iter().flat_map(|v| v.to_le_bytes()).collect();
        s.seat_request(crate::seat::SET_INPUT_MOVE, Some(40), &body);
        let direction = Game { s: &mut s }.player_look_direction(1).unwrap();
        assert!((direction[0] - 0.8660254).abs() < 1e-6);
        assert!((direction[1] + 0.5).abs() < 1e-6);
        assert!(direction[2].abs() < 1e-6);
        assert!(Game { s: &mut s }.player_look_direction(2).is_none());
        s.peers[0].character = None;
        assert!(Game { s: &mut s }.player_look_direction(1).is_none());
    }

    #[test]
    fn tile_transform_uses_original_grid_layer_radius_and_tie_order() {
        let tiles = vec![
            (1, 0, "data/tiles/a.xml".to_owned()),
            (0, 0, "data/tiles/a.xml".to_owned()),
            (156, 0, "data/tiles/a.xml".to_owned()),
        ];
        let find = |at, name, range| nearest_tile_transform(tiles.clone(), at, name, range);
        assert_eq!(find([500.0, 0.0, 0.0], "data/tiles/a.xml", 1000.0), Some([0.0, 0.0, 0.0]));
        assert_eq!(find([500.0, 0.0, 0.0], "data/tiles/a.xml", 999.0), Some([1000.0, 0.0, 0.0]));
        assert_eq!(find([-500.0, 0.0, 0.0], "data/tiles/a.xml", 0.0), Some([0.0, 0.0, 0.0]));
        assert_eq!(find([156_500.0, 0.0, 0.0], "data/tiles/a.xml", 1000.0), Some([156_000.0, 80_000.0, 0.0]));
        assert_eq!(find([156_000.0, 0.0, 0.0], "data/tiles/a.xml", 1000.0), None);
        assert_eq!(find([500.0, 0.0, 0.0], "data/tiles/A.xml", 1000.0), None);
        assert_eq!(find([f64::NAN, 0.0, 0.0], "data/tiles/a.xml", 1000.0), None);
    }

    fn tick(s: &mut Sessions, cfg: &ServerConfig, peer: PeerId, account: u64, msgs: &[Message]) -> Vec<Outgoing> {
        let now = (u64::from(s.network_tick()) + 1) * 16;
        s.begin_tick(now, 16);
        let mut out = if msgs.is_empty() { Vec::new() } else { s.handle_packet(cfg, &AnyTicket, peer, account, &sw_proto::encode(msgs).unwrap()) };
        out.extend(s.end_tick());
        out
    }

    fn named(name: &str) -> Message {
        let mut hs = good_handshake();
        hs.name = name.as_bytes().to_vec();
        Message::Handshake(hs)
    }

    fn say(peer_id: PeerId, text: &str) -> Message {
        let items = vec![Request::SendChatMessage { text: text.as_bytes().to_vec() }];
        Message::Request(ClientRequest { peer_id, requests: Requests { items, rest: None } })
    }

    /// The events of this tick's update to `peer`.
    fn items_to(out: &[Outgoing], peer: PeerId) -> Vec<PoolItem> {
        let messages = out.iter().filter(|o| o.peer_id == peer).flat_map(|o| &o.messages);
        messages
            .filter_map(|m| match m {
                Message::Update(u) => match &u.events {
                    Pool::Items(items) => Some(items.clone()),
                    _ => None,
                },
                _ => None,
            })
            .flatten()
            .collect()
    }

    fn global_number(s: &Sessions, name: &str) -> f64 {
        s.addons().unwrap().list()[0].global_number(name).unwrap_or_else(|| panic!("{name} is no number"))
    }

    fn global_text(s: &Sessions, name: &str) -> Option<String> {
        match s.addons().unwrap().list()[0].global(name)? {
            sw_script::mlua::Value::String(t) => Some(t.to_string_lossy()),
            _ => None,
        }
    }

    /// `sub_1404A89C0` reads the peer ring `game+1040` (= `server+400`):
    /// a connection is in it from the moment it opens ("unnamed client"
    /// until its join is accepted), in the order the connections opened;
    /// the flags come at `c2s_set_loaded` (`sub_1406961B0`).
    #[test]
    fn get_players_lists_every_connection_in_the_order_it_opened() {
        let cfg = ServerConfig { admins: vec![42], ..ServerConfig::default() };
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        let listed = |s: &mut Sessions| {
            let mut all = Game { s }.players();
            // The server's own peer is always the first.
            let own = all.remove(0);
            assert_eq!((own.peer_id, own.name.as_str(), own.steam_id, own.admin, own.auth), (0, "Server", 0, true, true));
            assert_eq!((own.position, own.object_id), (Some([0.0; 3]), None));
            all.into_iter().map(|p| (p.peer_id, p.name, p.steam_id, p.admin, p.auth)).collect::<Vec<_>>()
        };

        s.connection_opened(1, 42);
        s.connection_opened(2, 43);
        assert_eq!(listed(&mut s), [(1, "unnamed client".into(), 42, false, false), (2, "unnamed client".into(), 43, false, false)]);

        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        assert_eq!(s.peer(1).unwrap().state, PeerState::Handshaken);
        assert_eq!(listed(&mut s), [(1, "alice".into(), 42, false, false), (2, "bob".into(), 43, false, false)]);
        assert_eq!(Game { s: &mut s }.players()[1].object_id, None);

        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        assert_eq!(listed(&mut s), [(1, "alice".into(), 42, true, true), (2, "bob".into(), 43, false, false)]);
        assert!(Game { s: &mut s }.players()[1].object_id.is_some());

        assert!(s.connection_closed(2, &AnyTicket, sw_net::DisconnectReason::Timeout));
        s.connection_opened(3, 44);
        assert_eq!(listed(&mut s), [(1, "alice".into(), 42, true, true), (3, "unnamed client".into(), 44, false, false)]);
        assert!(!s.connection_closed(3, &AnyTicket, sw_net::DisconnectReason::Timeout));
        assert_eq!(listed(&mut s).len(), 1);
    }

    /// The server's own peer is told to the addons as a player that joins
    /// in the third tick, once (seen on the original).
    #[test]
    fn the_servers_own_peer_joins_in_the_third_tick() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        let script = b"ticks = 0 joins = 0 function onTick() ticks = ticks + 1 end\n\
            function onPlayerJoin(steam, name, peer, admin, auth) joins = joins + 1 at = ticks\n\
              who = name .. steam .. peer .. tostring(admin) .. tostring(auth)\n\
              pos, found = server.getPlayerPos(0) found = found and pos[1] == 1 and pos[13] == 0 and 1 or 0\n\
              character = server.getPlayerCharacterID(0) end";
        s.set_addons(&cfg, vec![("Own".into(), "missions/own".into(), script.to_vec())]);
        for _ in 0..6 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        assert_eq!(["joins", "at", "found", "character", "ticks"].map(|n| global_number(&s, n)), [1.0, 2.0, 1.0, -1.0, 6.0]);
        assert_eq!(global_text(&s, "who").as_deref(), Some("Server00truetrue"));
    }

    /// Everybody in the game reads why an addon's `onTick` ended, once.
    #[test]
    fn a_failed_on_tick_is_told_in_the_chat() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.set_addons(&cfg, vec![("Bad".into(), "missions/bad".into(), b"function onChatMessage() bad = 1 end function onTick() if bad then server.getPlayerName() end end".to_vec())]);
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let lines = |out: &[Outgoing]| -> Vec<(String, String)> {
            let chat = items_to(out, 1).into_iter().filter(|i| i.type_id == 1).collect();
            let text = |t: Vec<u8>| String::from_utf8(t).unwrap();
            Pool::Items(chat).events().unwrap().into_iter().filter_map(|e| if let Event::ChatMessage { text: t, sender } = e { Some((text(sender), text(t))) } else { None }).collect()
        };
        let mut heard = Vec::new();
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "now")]);
        heard.extend(lines(&out));
        for _ in 0..4 {
            heard.extend(lines(&tick(&mut s, &cfg, 1, 42, &[])));
        }
        heard.retain(|(sender, _)| sender != "alice");
        let hint = String::from_utf8(RELOAD_HINT.to_vec()).unwrap();
        assert_eq!(heard, [("missions/bad".to_owned(), " 1: Wrong number of args".to_owned()), ("[Server]".to_owned(), hint)]);
    }

    /// An addon of a PvP server: its onTick takes every player of
    /// getPlayers into its table, and its onPlayerJoin wants the joining one
    /// there. In the original the client is listed long before
    /// `c2s_set_loaded`, whose `onPlayerJoin` (`sub_1404C2DE0`, called at
    /// once in `sub_140694E20`) comes before that tick's `onTick`s.
    #[test]
    fn on_player_join_finds_the_player_its_on_tick_already_fetched() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        let script = "players = {} fetched = -1 order = ''
            function onTick() order = order .. 't' for _, p in pairs(server.getPlayers()) do
              if p.steam_id ~= 0 and players[p.id] == nil then players[p.id] = p.name end end end
            function onPlayerJoin(steam_id, name, peer_id, admin, auth) order = order .. 'j'
              fetched = players[peer_id] == nil and 0 or 1 end
            function onPlayerLeave(steam_id, name, peer_id) order = order .. 'l' left = name end";
        assert_eq!(s.set_addons(&cfg, vec![("Manager".into(), "missions/manager".into(), script.as_bytes().to_vec())]), 1);
        s.connection_opened(1, 42);
        tick(&mut s, &cfg, 1, 42, &[]);
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        assert_eq!(global_number(&s, "fetched"), 1.0);
        // The server's own peer joins before the third.
        assert_eq!(global_text(&s, "order").as_deref(), Some("ttjtjt"));

        // A client that goes before it has loaded is told of as it leaves.
        s.connection_opened(2, 43);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        s.connection_closed(2, &AnyTicket, sw_net::DisconnectReason::Timeout);
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(global_text(&s, "left").as_deref(), Some("bob"));
        s.connection_opened(3, 44);
        s.connection_closed(3, &AnyTicket, sw_net::DisconnectReason::Timeout);
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(global_text(&s, "left").as_deref(), Some("unnamed client"));
    }

    #[test]
    fn character_vehicle_requires_an_existing_character_and_its_current_seat() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let character = s.peer(1).unwrap().character().unwrap().id as u32;
        let place = crate::seat::SeatPlace { vehicle: 77, body: 0, voxel: [0; 3] };
        assert_eq!(Game { s: &mut s }.character_vehicle(character), None);
        s.seats.attach(character, place, 4);
        assert_eq!(Game { s: &mut s }.character_vehicle(character), Some(77));
        assert_eq!(Game { s: &mut s }.character_vehicle(character + 1), None);
        s.seats.detach(character);
        assert_eq!(Game { s: &mut s }.character_vehicle(character), None);
    }

    /// A seat is free again when its character is despawned
    /// (`sub_1404A5D80`) and when its vehicle is reset (`sub_1405A7030` lets
    /// go of it, `sub_1404A58C0`).
    #[test]
    fn a_despawned_character_and_a_reset_vehicle_leave_the_seat_free() {
        let (mut s, _) = super::super::tests::two_in_the_world();
        let mut catalog = super::super::tests::driving();
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = vec![("01_block", 0, "", [0, 0, 0], ""), ("seat", 0, "", [1, 0, 0], "")];
        let definition = crate::vehicle::Definition::parse(&super::super::tests::built(&parts, &[]), Some(&mut catalog)).unwrap();
        s.set_definitions(catalog);
        let id = s.spawn_vehicle("seat", definition, Transform::default()).unwrap();
        s.stream_now();
        let place = crate::seat::SeatPlace { vehicle: id, body: 0, voxel: [1, 0, 0] };
        s.loose.push(Object::new_player(900, 0xFFFF, 0, b"survivor", [0.0; 3], false));
        s.seats.attach(900, place, 0);
        assert!(Game { s: &mut s }.despawn_object(900, true));
        assert_eq!(s.seats.occupant(place), None);
        let bob = s.peer(2).unwrap().character().unwrap().id as u32;
        s.seats.attach(bob, place, 0);
        assert!(Game { s: &mut s }.reset_vehicle_state(id));
        assert_eq!(s.seats.occupant(place), None);
    }

    #[test]
    fn addon_tooltip_sends_event_150_even_for_an_unknown_vehicle() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample_with_contents());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        s.set_addons(&cfg, vec![("Tooltip".into(), "missions/tooltip".into(),
            b"function onTick() found = server.setVehicleTooltip(7, 'Cabin'); missing = server.setVehicleTooltip(3133, 'Gone') end".to_vec())]);
        let out = tick(&mut s, &cfg, 1, 42, &[]);
        assert!(items_to(&out, 1).contains(&Event::SetVehicleTooltip { vehicle_id: 7, text: b"Cabin".to_vec() }.to_item().unwrap()));
        assert!(items_to(&out, 1).contains(&Event::SetVehicleTooltip { vehicle_id: 3133, text: b"Gone".to_vec() }.to_item().unwrap()));
        let item = s.world.as_ref().unwrap().contents().iter().find(|item| item.type_id == 43).unwrap();
        let Some(Event::AddVehicle(vehicle)) = Event::decode_body(43, &mut sw_proto::Reader::new(&item.body)) else {
            panic!("recorded vehicle");
        };
        assert_eq!(vehicle.custom_tooltip, b"Cabin");
    }

    #[test]
    fn revive_character_sends_event_101_without_requiring_an_object() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        s.set_addons(&cfg, vec![("Revive".into(), "missions/revive".into(),
            b"function onTick() server.reviveCharacter(3133) end".to_vec())]);
        let out = tick(&mut s, &cfg, 1, 42, &[]);
        let mut body = 3133u32.to_le_bytes().to_vec();
        body.extend_from_slice(&10.0f32.to_le_bytes());
        body.push(1);
        assert!(items_to(&out, 1).contains(&PoolItem { type_id: 101, body }));
        assert!(!s.addons().unwrap().list()[0].stubs.contains_key("reviveCharacter"));
    }

    #[test]
    fn seasonal_event_api_matches_the_settings_flags() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.event_flags = 2;
        s.set_addons(
            &cfg,
            vec![(
                "Season test".into(),
                "missions/season_test".into(),
                b"first = server.getSeasonalEvent(); second = server.getSeasonalEvent(1)".to_vec(),
            )],
        );
        assert_eq!(global_number(&s, "first"), 2.0);
        assert_eq!(global_number(&s, "second"), 2.0);
        assert!(!s.addons().unwrap().list()[0].stubs.contains_key("getSeasonalEvent"));
    }

    #[test]
    fn date_api_matches_the_recorded_world_calendar() {
        let cfg = ServerConfig::default();
        let mut world = crate::world::tests::sample();
        let date = Event::SetGameDate { dword_10: 2, dword_14: 5, dword_18: 2032 }.to_item().unwrap();
        if world.recorded(88).is_some() {
            world.replace_recorded(date);
        } else {
            crate::world::tests::add_recorded(&mut world, date);
        }
        let mut s = Sessions::new();
        s.set_world(world);
        s.set_game(None, false, 30);
        s.set_addons(
            &cfg,
            vec![(
                "Date test".into(),
                "missions/date_test".into(),
                b"day, month, year = server.getDate(); serial = server.getDateValue()".to_vec(),
            )],
        );
        assert_eq!(global_number(&s, "day"), 2.0);
        assert_eq!(global_number(&s, "month"), 5.0);
        assert_eq!(global_number(&s, "year"), 2032.0);
        assert_eq!(global_number(&s, "serial"), 2.0);
        let addon = &s.addons().unwrap().list()[0];
        assert!(!addon.stubs.contains_key("getDate"));
        assert!(!addon.stubs.contains_key("getDateValue"));
    }

    #[test]
    fn an_addon_greets_who_joins_takes_a_command_and_counts_ticks() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        let script = "ticks = 0 joined = 0\n\
            function onTick(game_ticks) ticks = ticks + game_ticks end\n\
            function onPlayerJoin(steam_id, name, peer_id, is_admin, is_auth)\n\
              joined = joined + 1\n\
              server.announce('[Server]', name .. ' joined after ' .. ticks .. ' ticks')\n\
            end\n\
            function onCustomCommand(full_message, peer_id, is_admin, is_auth, command, x, y, z)\n\
              if command == '?tp' then\n\
                server.setPlayerPos(peer_id, matrix.translation(tonumber(x), tonumber(y), tonumber(z)))\n\
                server.notify(peer_id, 'Teleported', full_message, 1)\n\
              end\n\
            end";
        assert_eq!(s.set_addons(&cfg, vec![("Greeter".into(), "missions/greeter".into(), script.as_bytes().to_vec())]), 1);
        for _ in 0..5 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        let out = tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        // The greeting goes out in the tick the player loaded, after the
        // seven ticks counted so far (onTick runs after the callbacks of
        // what happened in the tick).
        let greeting = Event::ChatMessage { text: b"alice joined after 6 ticks".to_vec(), sender: b"[Server]".to_vec() };
        assert!(items_to(&out, 1).contains(&greeting.to_item().unwrap()), "{:?}", items_to(&out, 1));
        // And the server's own peer.
        assert_eq!(global_number(&s, "joined"), 2.0);
        // A command the server does not have goes to the addon, and is not
        // answered as unknown.
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?tp 10 20 30")]);
        let items = items_to(&out, 1);
        // setPlayerPos (sub_1404A93D0): event 85 teleport_player to every
        // peer, the one moved too.
        let travel: Vec<u8> = 1u16.to_le_bytes().into_iter().chain([10.0f64, 20.0, 30.0].iter().flat_map(|v| v.to_le_bytes())).chain([0]).collect();
        assert!(items.contains(&PoolItem { type_id: 85, body: travel }), "{items:?}");
        let note = Event::AddHudNotification { title: b"Teleported".to_vec(), text: b"?tp 10 20 30".to_vec(), kind: 1 };
        assert!(items.contains(&note.to_item().unwrap()), "{items:?}");
        assert!(!items.iter().any(|i| i.type_id == 1 && String::from_utf8_lossy(&i.body).contains("not supported")));
        assert_eq!(s.peer(1).and_then(|p| p.character()).map(Object::position), Some([10.0, 20.0, 30.0]));
        assert_eq!(global_number(&s, "ticks"), 8.0);
        // An addon that fails in onTick is told of in chat once, under its
        // folder's name and with the server's hint, and its onTick is not
        // called again.
        let failing = "n = 0 function onTick() n = n + 1 local x = nil .. 'x' end";
        s.set_addons(&cfg, vec![("Broken".into(), "missions/broken".into(), failing.as_bytes().to_vec())]);
        let out = tick(&mut s, &cfg, 1, 42, &[]);
        let told: Vec<PoolItem> = items_to(&out, 1).into_iter().filter(|i| i.type_id == Event::ChatMessage { text: vec![], sender: vec![] }.to_item().unwrap().type_id).collect();
        assert_eq!(told.len(), 2, "{told:?}");
        assert!(String::from_utf8_lossy(&told[0].body).contains("missions/broken"));
        assert!(String::from_utf8_lossy(&told[1].body).contains("?reload_scripts"));
        for _ in 0..3 {
            assert!(items_to(&tick(&mut s, &cfg, 1, 42, &[]), 1).iter().all(|i| i.type_id != told[0].type_id));
        }
        assert_eq!(global_number(&s, "n"), 1.0);
    }

    /// The game's own addons (`SW_GAME_ROM/data/missions/*/script.lua`):
    /// how many load and run 600 ticks without an error, and which
    /// functions they call that do nothing here.
    #[test]
    fn the_games_default_addons_load_and_tick() {
        let Some(rom) = std::env::var_os("SW_GAME_ROM").map(std::path::PathBuf::from) else {
            println!("vehicle addons: SW_GAME_ROM not set, the game's addons are not tried");
            return;
        };
        // A copy of the game's scripts next to the crate, where the host's
        // `rom` has none (`sw-server/game-missions`, not in the repository).
        let copy = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("game-missions");
        // A folder that has scripts: the host's `rom` may hold only the
        // vehicle files of some missions (for the ground truth).
        let scripted = |dir: &std::path::PathBuf| std::fs::read_dir(dir).is_ok_and(|mut entries| entries.any(|e| e.is_ok_and(|e| e.path().join("script.lua").is_file())));
        let missions = [rom.join("data").join("missions"), copy].into_iter().find(scripted);
        let Some(folders) = missions.and_then(|dir| std::fs::read_dir(dir).ok()) else {
            println!("vehicle addons: no data/missions in {}, the game's addons are not tried", rom.display());
            return;
        };
        let mut list = Vec::new();
        let mut folders: Vec<_> = folders.filter_map(Result::ok).map(|e| e.path()).collect();
        folders.sort();
        for folder in folders {
            // Every playlist, as a world that has them all: those without a
            // script hold the zones and locations of the others.
            let source = std::fs::read(folder.join("script.lua")).unwrap_or_default();
            let folder_name = folder.file_name().unwrap().to_string_lossy().into_owned();
            let playlist = std::fs::read_to_string(folder.join("playlist.xml")).ok().and_then(|x| crate::playlist::parse(&x).ok()).unwrap_or_default();
            let name = playlist.name.clone().unwrap_or(folder_name.clone());
            list.push((AddonInfo { name, path: folder_name, file_store: playlist.file_store, locations: playlist.locations, folder: Some(folder.clone()) }, source));
        }
        let cfg = ServerConfig { dlc_arid: true, dlc_space: true, dlc_weapons: true, ..ServerConfig::default() };
        let mut s = Sessions::new();
        let mut world = crate::world::tests::sample();
        // The whole map, as the original's 1.15.27 recordings have it.
        let map = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/world_tiles.txt")).unwrap();
        for line in map.lines() {
            let mut words = line.split_whitespace();
            if let (Some("tile"), Some(x), Some(y), Some(name)) = (words.next(), words.next(), words.next(), words.next()) {
                let tile = Event::InitTile { x: x.parse().unwrap(), y: y.parse().unwrap(), name: name.as_bytes().to_vec(), flag: false };
                crate::world::tests::add_recorded(&mut world, tile.to_item().unwrap());
            }
        }
        s.set_world(world);
        // The game's world has fish hotspots (65 in the recorded one, event
        // 65's wildlife blob); the sample has none, so two stand for them.
        for kind in [1u32, 7] {
            s.wildlife.hotspots.push(sw_core::fish::Hotspot { at: [23141.4, -245.7, 1759.8], weight: 4.0, radius: 2000.0, depth: 60.0, kind });
        }
        let count = s.set_playlists(&cfg, list);
        let zones = s.addons.as_ref().map_or(0, |h| h.state.zones.len());
        println!("vehicle addons: {zones} zone(s) in the world");
        let started = Instant::now();
        for t in 0..600u32 {
            match t {
                10 => drop(tick(&mut s, &cfg, 1, 42, &[named("alice")])),
                11 => drop(tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded])),
                12 => drop(tick(&mut s, &cfg, 1, 42, &[say(1, "hello"), say(1, "?help")])),
                _ => drop(tick(&mut s, &cfg, 1, 42, &[])),
            }
        }
        let took = started.elapsed();
        let addons = s.addons().unwrap();
        let mut clean = 0;
        let mut stubs: std::collections::BTreeMap<&str, u64> = std::collections::BTreeMap::new();
        for addon in addons.list() {
            let errors: Vec<String> = addon.errors().iter().map(|(callback, n)| format!("{callback} x{n}: {}", addon.first_errors().get(callback).map_or("", String::as_str))).collect();
            let state = match (addon.off(), addon.tick_stopped(), errors.is_empty()) {
                (Some(why), _, _) => format!("OFF ({why})"),
                (None, true, _) => "onTick stopped".to_owned(),
                (None, false, true) => {
                    clean += 1;
                    "runs".to_owned()
                }
                (None, false, false) => "runs with errors".to_owned(),
            };
            let mut used: Vec<(&&str, &u64)> = addon.stubs.iter().collect();
            used.sort_by(|a, b| b.1.cmp(a.1));
            let used: Vec<String> = used.iter().take(6).map(|(name, n)| format!("{name} x{n}")).collect();
            for (name, n) in &addon.stubs {
                *stubs.entry(name).or_default() += n;
            }
            println!("vehicle addon {:?}: {state}; {} call(s); errors: [{}]; stubs: [{}]", addon.info.name, addon.calls, errors.join(", "), used.join(", "));
        }
        let mut most: Vec<(&&str, &u64)> = stubs.iter().collect();
        most.sort_by(|a, b| b.1.cmp(a.1));
        let most: Vec<String> = most.iter().take(12).map(|(name, n)| format!("{name} x{n}")).collect();
        println!(
            "vehicle addons: {count} with a script, {clean} ran 600 ticks without an error, in {:.2} s; {} stub(s) called, most: {}",
            took.as_secs_f64(),
            stubs.len(),
            most.join(", ")
        );
        assert!(count > 0);
    }

    fn requests(peer_id: PeerId, items: Vec<Request>) -> Message {
        Message::Request(ClientRequest { peer_id, requests: Requests { items, rest: None } })
    }

    fn log_of(s: &Sessions) -> Vec<String> {
        let Some(sw_script::mlua::Value::Table(log)) = s.addons().unwrap().list()[0].global("log") else { panic!("no log") };
        log.sequence_values::<String>().map(Result::unwrap).collect()
    }

    /// The callbacks of what players do, with the original's arguments
    /// (`sub_140698FF0` cases 0xA, 0x36, 0x37, 0x45; `sub_1405E2C30`).
    #[test]
    fn what_players_do_reaches_the_addons_as_the_original_tells_it() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let script = "log = {}\n\
            local function note(t) log[#log + 1] = t end\n\
            function onToggleMap(p, open) note('map ' .. p .. ' ' .. tostring(open)) end\n\
            function onPlayerRespawn(p) note('respawn ' .. p) end\n\
            function onPlayerDie(steam, name, p, admin, auth) note('die ' .. steam .. ' ' .. name .. ' ' .. p .. ' ' .. tostring(admin)) end\n\
            function onButtonPress(v, p, name, pressed) note('button ' .. v .. ' ' .. p .. ' ' .. name .. ' ' .. tostring(pressed)) end\n\
            function onPlayerSit(p, v, seat) note('sit ' .. p .. ' ' .. v .. ' [' .. seat .. ']') end\n\
            function onCharacterSit(o, v, seat) note('character sits ' .. v) end\n\
            function onPlayerUnsit(p, v, seat) note('unsit ' .. p .. ' ' .. v) end\n\
            function onCharacterUnsit(o, v, seat) note('character gets up ' .. v) end";
        s.set_addons(&cfg, vec![("Watcher".into(), "missions/watcher".into(), script.as_bytes().to_vec())]);
        let mut press = Vec::new();
        for word in [7u32, 0, 1, 2, 3] {
            press.extend_from_slice(&word.to_le_bytes());
        }
        press.push(1);
        press.extend_from_slice(&[0; 12]);
        press.push(0);
        let mut named_press = press.clone();
        named_press.extend_from_slice(&4u16.to_le_bytes());
        named_press.extend_from_slice(b"Horn");
        let mut let_go = press.clone();
        *let_go.last_mut().unwrap() = 1;
        let_go.extend_from_slice(&0u16.to_le_bytes());
        tick(&mut s, &cfg, 1, 42, &[requests(1, vec![Request::Other { type_id: 69, body: vec![1] }])]);
        tick(&mut s, &cfg, 1, 42, &[requests(1, vec![Request::NotifyDead])]);
        tick(&mut s, &cfg, 1, 42, &[requests(1, vec![Request::RespawnPlayer])]);
        tick(&mut s, &cfg, 1, 42, &[requests(1, vec![Request::Other { type_id: 10, body: named_press }, Request::Other { type_id: 10, body: let_go }])]);
        let character = s.peer(1).unwrap().character().unwrap().id as u32;
        s.addon_seat(character, 77, true);
        s.addon_seat(character, 77, false);
        s.addon_seat(character + 1, 78, true);
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(
            log_of(&s),
            [
                "map 1 true",
                "die 42 alice 1 false",
                "respawn 1",
                "button 7 1 Horn true",
                "sit 1 77 []",
                "character sits 77",
                "unsit 1 77",
                "character gets up 77",
                "character sits 78",
            ]
        );
    }

    /// The `Safe` kind of `server.setVehiclePos` keeps 100 m from the
    /// others; without the space DLC the place is kept on the map.
    #[test]
    fn a_placed_vehicle_keeps_clear_and_tells_where_it_was() {
        let at = sw_script::addon::translation([10.0, 0.0, 0.0]);
        // Nothing near: where it was asked to go.
        let others = [(1, [500.0, 0.0, 0.0]), (2, [0.0, 0.0, 0.0])];
        assert_eq!(placed_matrix(at, [0.0, 0.0, 0.0], 2, others.into_iter(), false, false, true), at);
        // A vehicle 10 m from the target, 10 m from where this one was in
        // x: 100 m back along that line.
        let others = [(1, [20.0, 0.0, 0.0]), (2, [10.0, 0.0, 0.0])];
        let m = placed_matrix(at, [10.0, 0.0, 0.0], 2, others.into_iter(), false, false, true);
        assert_eq!([m[12], m[13], m[14]], [-90.0, 0.0, 0.0]);
        // Without the space DLC, the height is kept within -1000 and 10000.
        let high = sw_script::addon::translation([200_000.0, 15_000.0, 0.0]);
        let m = placed_matrix(high, [0.0; 3], 2, std::iter::empty(), false, false, false);
        assert_eq!([m[12], m[13]], [128_000.0, 10_000.0]);
        assert_eq!(placed_matrix(high, [0.0; 3], 2, std::iter::empty(), true, false, false), high);

    }

    /// The game's own zone playlists make the world's zones before any
    /// `onCreate`, as `sub_1404F0FC0` spawns them.
    #[test]
    fn the_zones_of_the_world_are_there_in_on_create() {
        let xml = r#"<playlist folder_path="data/missions/z" file_store="4" name="Zones"><locations><locations>
            <l id="1" tile="data/tiles/test_tile.xml" name="BASE" is_env_mod="true" env_mod_spawn_num="1"><components>
            <c component_type="10" id="3" cargo_zone_import_cargo_type="type=mission_zone,size=small" display_name="at base">
            <spawn_transform 30="5" 31="1" 32="-5"/><spawn_bounds><min x="-2" y="-2" z="-2"/><max x="2" y="2" z="2"/></spawn_bounds></c>
            </components></l></locations></locations></playlist>"#;
        let playlist = crate::playlist::parse(xml).unwrap();
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        let mut world = crate::world::tests::sample();
        for (x, y) in [(3, 0), (0, 1)] {
            let tile = Event::InitTile { x, y, name: b"data/tiles/test_tile.xml".to_vec(), flag: false };
            crate::world::tests::add_recorded(&mut world, tile.to_item().unwrap());
        }
        s.set_world(world);
        let zones = (AddonInfo { name: "Zones".into(), path: "z".into(), file_store: 4, locations: playlist.locations, folder: None }, Vec::new());
        let mission = (
            AddonInfo { name: "Mission".into(), path: "m".into(), file_store: 4, locations: Vec::new(), folder: None },
            b"function onCreate(is_world_create) local z = server.getZones('type=mission_zone') n = #z x = z[1].transform[13] inside = server.isInZone(matrix.translation(5, 1, 995), 'at base') end".to_vec(),
        );
        s.set_playlists(&cfg, vec![zones, mission]);
        let addon = &s.addons().unwrap().list()[1];
        assert_eq!((addon.global_number("n"), addon.global_number("x")), (Some(1.0), Some(5.0)));
        assert_eq!(addon.global("inside"), Some(sw_script::mlua::Value::Boolean(true)));
        assert_eq!(s.addons().unwrap().len(), 2);
    }

    /// `server.spawnAddonVehicle` spawns `<folder>/vehicle_<id>.xml` of a
    /// type-3 component, moved by its local offset, and tells the addons.
    #[test]
    fn an_addon_vehicle_is_spawned_from_its_folder() {
        let folder = std::env::temp_dir().join(format!("sw-addon-vehicle-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = vec![("01_block", 0, "", [0, 0, 0], "")];
        std::fs::write(folder.join("vehicle_5.xml"), super::super::tests::built(&parts, &[])).unwrap();
        let component = sw_script::playlist::Component { kind: 3, id: 5, local_offset: [0.0, 1.0, 0.0], ..Default::default() };
        let location = sw_script::playlist::Location { name: "dock".into(), components: vec![component], ..Default::default() };
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.catalog = Some(super::super::tests::driving());
        let info = AddonInfo { name: "Dock".into(), path: "d".into(), file_store: 4, locations: vec![location], folder: Some(folder.clone()) };
        let script = b"log = {}\n\
            function onVehicleLoad(v) log[#log + 1] = 'load ' .. v end\n\
            function onVehicleSpawn(v) made = (made or '') .. 'vehicle ' end\n\
            function onGroupSpawn(g) made = (made or '') .. 'group ' end\n\
            function onCreate() id, ok, ids, group = server.spawnAddonVehicle(matrix.translation(10, 20, 30), 0, 5)\n\
              bad, bad_ok, bad_ids, bad_group = server.spawnAddonVehicle(matrix.translation(0, 0, 0), 0, 6)\n\
              n = #ids end";
        s.set_playlists(&cfg, vec![(info, script.to_vec())]);
        let addon = &s.addons().unwrap().list()[0];
        let id = addon.global_number("id").unwrap();
        assert!(id >= 1.0, "{:?}", addon.first_errors());
        assert_eq!(addon.global("ok"), Some(sw_script::mlua::Value::Boolean(true)));
        assert_eq!((addon.global_number("n"), addon.global_number("bad"), addon.global("bad_ok")), (Some(1.0), Some(-1.0), Some(sw_script::mlua::Value::Boolean(false))));
        let at = s.world.as_ref().unwrap().record(id as u32).unwrap().transform.pos;
        assert_eq!(at, [10.0, 21.0, 30.0]);
        // Nobody is in the game: the vehicle is not loaded, and there is no
        // `onVehicleLoad` until a player comes near (`crate::streamer`).
        tick(&mut s, &cfg, 1, 42, &[]);
        assert!(log_of(&s).is_empty());
        // The group is told first here, as the original does.
        assert_eq!(global_text(&s, "made").as_deref(), Some("group vehicle "));
        let _ = std::fs::remove_dir_all(&folder);
    }

    /// A location of every kind of component this server spawns, in a
    /// folder of its own with the vehicle file of its vehicle component.
    fn component_playlist(tag: &str) -> (AddonInfo, std::path::PathBuf) {
        let folder = std::env::temp_dir().join(format!("sw-addon-components-{tag}-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = vec![("01_block", 0, "", [0, 0, 0], "")];
        std::fs::write(folder.join("vehicle_5.xml"), super::super::tests::built(&parts, &[])).unwrap();
        let xml = r#"<playlist folder_path="data/missions/c" file_store="4" name="Components"><locations><locations>
            <l id="1" tile="data/tiles/test_tile.xml" name="CAMP"><components>
            <c component_type="10" id="3" cargo_zone_import_cargo_type="type=camp,size=small" display_name="camp zone" vehicle_parent_id="5">
              <spawn_transform 30="5"/><spawn_bounds><min x="-2" y="-2" z="-2"/><max x="2" y="2" z="2"/></spawn_bounds></c>
            <c component_type="5" id="4" display_name="camp fire" zone_radius="3" explosion_magnitude="2" is_fire_lit="false"/>
            <c component_type="3" id="5" name="boat,mission" display_name="the boat" vehicle_is_editable="false" vehicle_is_invulnerable="true" vehicle_is_show_on_map="true">
              <spawn_transform 30="10"/><spawn_bounds><min x="-1" y="-1" z="-1"/><max x="1" y="1" z="1"/></spawn_bounds></c>
            <c component_type="6" id="6" display_name="loot" loot_type="3"/>
            <c component_type="4" id="7" display_name="flare" flare_hue="0.5"/>
            <c component_type="2" id="8" display_name="survivor" character_outfit_category="3" character_type="7" character_special_outfit="4">
              <spawn_bounds><min x="-1" y="-1" z="-1"/><max x="1" y="1" z="1"/></spawn_bounds></c>
            <c component_type="8" id="9" display_name="big shark" animal_type="4"/>
            <c component_type="12" id="10" display_name="dog" creature_type="18"/>
            </components></l></locations></locations></playlist>"#;
        let playlist = crate::playlist::parse(xml).unwrap();
        (AddonInfo { name: "Components".into(), path: "c".into(), file_store: 4, locations: playlist.locations, folder: Some(folder.clone()) }, folder)
    }

    /// `server.spawnAddonComponent` (`sub_1405AE120`): each kind of
    /// component made at the matrix as it is, the original's table, the
    /// failures, and `onSpawnAddonComponent` before the vehicle's own
    /// callbacks.
    #[test]
    fn spawn_addon_component_makes_zones_objects_and_vehicles() {
        let (info, folder) = component_playlist("one");
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.catalog = Some(super::super::tests::driving());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let script = b"log = {}\n\
            local function note(t) log[#log + 1] = t end\n\
            function onSpawnAddonComponent(id, name, kind, addon) note('component ' .. id .. ' ' .. name .. ' ' .. kind .. ' ' .. addon) end\n\
            function onVehicleSpawn(v) note('vehicle ' .. v) end\n\
            function onTick() if done then return end done = true\n\
              local m = matrix.translation(100, 2, 300)\n\
              zone = server.spawnAddonComponent(m, 0, 0, 0)\n\
              fire = server.spawnAddonComponent(m, 0, 0, 1, 777)\n\
              boat, boat_ok = server.spawnAddonComponent(m, 0, 0, 2, -1)\n\
              loot = server.spawnAddonComponent(m, 0, 0, 3)\n\
              flare = server.spawnAddonComponent(m, 0, 0, 4)\n\
              survivor, survivor_ok = server.spawnAddonComponent(m, 0, 0, 5)\n\
              shark = server.spawnAddonComponent(m, 0, 0, 6)\n\
              dog, dog_ok = server.spawnAddonComponent(m, 0, 0, 7)\n\
              none, none_ok = server.spawnAddonComponent(m, 0, 0, 9)\n\
              zones = #server.getZones('type=camp')\n\
              data, data_ok = server.getVehicleData(boat.vehicle_ids[1])\n\
              on_boat = server.isLocationClear(matrix.translation(100, 2, 300), 1, 1, 1)\n\
              beside = server.isLocationClear(matrix.translation(110, 2, 300), 1, 1, 1)\n\
              touching = server.isLocationClear(matrix.translation(110, 2, 300), 18, 1, 1)\n\
              missing, missing_ok = server.getVehicleData(31337)\n\
            end";
        s.set_playlists(&cfg, vec![(info, script.to_vec())]);
        // The vehicle and the objects are loaded by the streamer's next pass
        // (the player stands within 1900 m), the vehicle's batch the tick
        // after.
        let mut items = Vec::new();
        for _ in 0..70 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            items.extend(items_to(&out, 1));
        }
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        let get = |t: &str, k: &str| match addon.global(t) {
            Some(sw_script::mlua::Value::Table(t)) => t.get::<sw_script::mlua::Value>(k).unwrap(),
            other => panic!("{t}: {other:?}"),
        };
        use sw_script::mlua::Value::{Boolean, Integer, Nil};
        // A zone: the record's id is 0; it is in the world's zones with the
        // matrix as it is (not times the component's spawn transform).
        assert_eq!((field_text(addon, "zone", "type"), get("zone", "id")), ("zone".to_owned(), Integer(0)));
        assert_eq!(addon.global_number("zones"), Some(1.0));
        let zone = s.addons.as_ref().unwrap().state.zones.last().unwrap().clone();
        assert_eq!([zone.transform[12], zone.transform[13], zone.transform[14]], [100.0, 2.0, 300.0]);
        // The vehicle: its first id twice, the group, the component's flags.
        let Integer(vehicle) = get("boat", "id") else { panic!() };
        assert_eq!(get("boat", "object_id"), Integer(vehicle));
        assert_eq!(addon.global("boat_ok"), Some(Boolean(true)));
        let v = s.world.as_ref().unwrap().records().find(|v| i64::from(v.id) == vehicle).unwrap();
        assert_eq!((v.record.editable, v.record.invulnerable, v.record.on_map, v.record.mission, v.record.tags_full.as_str()), (false, true, true, true, "boat,mission"));
        assert!(!v.record.player_created && !v.data().player_created);
        assert_eq!(v.transform.pos, [100.0, 2.0, 300.0]);
        let added = items.iter().filter(|i| i.type_id == 43).find_map(|i| match Event::decode_body(43, &mut sw_proto::Reader::new(&i.body)) {
            Some(Event::AddVehicle(a)) if i64::from(a.vehicle_id) == vehicle => Some(a),
            _ => None,
        });
        let added = added.expect("add_vehicle of the boat");
        assert_eq!((added.is_editable, added.is_invulnerable, added.map_code), (false, true, 2));
        assert_eq!(field_text(addon, "data", "tags_full"), "boat,mission");
        assert_eq!((get("data", "editable"), get("data", "invulnerable")), (Boolean(false), Boolean(true)));
        // The boat's bounds about its place (`V+232` through `V+16`); a box
        // that touches them is not clear.
        assert_eq!(["on_boat", "beside", "touching"].map(|k| addon.global(k)), [false, true, false].map(|b| Some(Boolean(b))));
        // A missing vehicle: the argument back, then false.
        assert_eq!((addon.global_number("missing"), addon.global("missing_ok")), (Some(31337.0), Some(Boolean(false))));
        // The objects: told as event 77, the mission's, with the
        // component's values.
        let objects: Vec<Object> = items
            .iter()
            .filter(|i| i.type_id == 77)
            .filter_map(|i| match Event::decode_body(77, &mut sw_proto::Reader::new(&i.body)) {
                Some(Event::AddObject { data, .. }) => Object::decode(&data),
                _ => None,
            })
            .collect();
        let Integer(fire) = get("fire", "object_id") else { panic!() };
        let fire = objects.iter().find(|o| i64::from(o.id) == fire).expect("the fire is told");
        assert_eq!((fire.kind(), fire.fire_size, fire.is_fire_lit, fire.explosion_magnitude, fire.is_mission), (58, 3.0, false, 2.0, true));
        // A parent that is no vehicle is not taken.
        assert_eq!(fire.fire_vehicle_parent_id, 0);
        let Integer(loot) = get("loot", "id") else { panic!() };
        let loot = objects.iter().find(|o| i64::from(o.id) == loot).unwrap();
        assert_eq!(loot.body, sw_proto::object::Body::Loot { loot_type: 3 });
        let Integer(flare) = get("flare", "id") else { panic!() };
        let flare = objects.iter().find(|o| i64::from(o.id) == flare).unwrap();
        assert_eq!((flare.kind(), flare.flare_state, flare.flare_color), (57, 2, [0, 255, 255, 255]));
        // A character: at the place with no rotation, its name the
        // component's, a character type that is not 1 or 2 made 2, the
        // special outfit in slot 10; a shark of scale 11 for animal type 4;
        // no creature without the arid DLC; a component that is not there
        // fails.
        assert_eq!(addon.global("survivor_ok"), Some(Boolean(true)));
        let Integer(survivor) = get("survivor", "object_id") else { panic!() };
        let survivor = objects.iter().find(|o| i64::from(o.id) == survivor).expect("the survivor is told");
        let sw_proto::object::Body::Character { character, .. } = &survivor.body else { panic!("{:?}", survivor.body) };
        assert_eq!((character.outfit, character.char_type, character.network_name.as_slice(), character.inventory.items[9].item), (3, 2, &b"survivor"[..], 4));
        assert_eq!((survivor.is_mission, survivor.bounds, survivor.position()), (true, [-1.0, -1.0, -1.0, 1.0, 1.0, 1.0], [100.0, 2.0, 300.0]));
        assert_eq!(&survivor.transform[..11], &sw_script::addon::IDENTITY[..11]);
        let Integer(shark) = get("shark", "object_id") else { panic!() };
        let shark = objects.iter().find(|o| i64::from(o.id) == shark).expect("the shark is told");
        assert!(matches!(shark.body, sw_proto::object::Body::Animal { animal_type: 0, scale: 11.0, .. }), "{:?}", shark.body);
        assert_eq!((addon.global("dog"), addon.global("dog_ok")), (Some(Nil), Some(Boolean(false))));
        assert_eq!((addon.global("none"), addon.global("none_ok")), (Some(Nil), Some(Boolean(false))));
        tick(&mut s, &cfg, 1, 42, &[]);
        let log = log_of(&s);
        let component = log.iter().position(|l| l == &format!("component {vehicle} the boat vehicle 0")).expect("the vehicle's component callback");
        assert!(log.iter().position(|l| l == &format!("vehicle {vehicle}")).unwrap() < component, "{log:?}");
        assert_eq!(log[0], "component 0 camp zone zone 0");
        let _ = std::fs::remove_dir_all(&folder);
    }

    fn field_text(addon: &sw_script::addon::Addon, table: &str, key: &str) -> String {
        let Some(sw_script::mlua::Value::Table(t)) = addon.global(table) else { panic!("{table}") };
        t.get::<sw_script::mlua::String>(key).unwrap().to_string_lossy()
    }

    /// `server.spawnAddonLocation` (`sub_1405AEEB0`): an identity matrix
    /// puts the location on its tile; every component goes to the
    /// placement times its spawn transform; the zone fixed to the
    /// location's vehicle hangs on it.
    #[test]
    fn spawn_addon_location_places_on_the_tile_and_fixes_to_its_vehicle() {
        let (info, folder) = component_playlist("location");
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        let mut world = crate::world::tests::sample();
        for (x, y) in [(3, 0), (0, 1)] {
            let tile = Event::InitTile { x, y, name: b"data/tiles/test_tile.xml".to_vec(), flag: false };
            crate::world::tests::add_recorded(&mut world, tile.to_item().unwrap());
        }
        s.set_world(world);
        s.catalog = Some(super::super::tests::driving());
        let script = b"function onCreate() placed, ok = server.spawnAddonLocation(matrix.identity(), 0, 0) x = placed[13] z = placed[15]\n\
            bad, bad_ok = server.spawnAddonLocation(matrix.identity(), 0, 7)\n\
            named = server.spawnThisAddonLocation('CAMP') unknown = server.spawnThisAddonLocation('NOPE') end";
        s.set_playlists(&cfg, vec![(info, script.to_vec())]);
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        use sw_script::mlua::Value::Boolean;
        // The nearest of the two tiles to the origin.
        assert_eq!((addon.global_number("x"), addon.global_number("z"), addon.global("ok")), (Some(0.0), Some(1000.0), Some(Boolean(true))));
        assert_eq!(addon.global("bad_ok"), Some(Boolean(false)));
        assert_eq!((addon.global("named"), addon.global("unknown")), (Some(Boolean(true)), Some(Boolean(false))));
        let zones = &s.addons.as_ref().unwrap().state.zones;
        assert_eq!(zones.len(), 2);
        assert_eq!([zones[0].transform[12], zones[0].transform[14]], [5.0, 1000.0]);
        // Nobody is in the game: the boat is a record only.
        let boat = s.world.as_ref().unwrap().unloaded()[0].id;
        assert_eq!(zones[0].parent_vehicle_id, boat);
        assert_eq!(s.world.as_ref().unwrap().unloaded()[0].transform.pos, [10.0, 0.0, 1000.0]);
        let _ = std::fs::remove_dir_all(&folder);
    }

    /// `server.getFishData` / `getFishHotspots` (`sub_1405B6860`,
    /// `sub_140499BC0`).
    #[test]
    fn fish_data_lists_every_kind_by_its_resource_type_and_the_hotspots() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.wildlife.hotspots.push(sw_core::fish::Hotspot { at: [1.0, -2.0, 3.0], weight: 4.0, radius: 2000.0, depth: 60.0, kind: 1 });
        let script = b"local d = server.getFishData() n = 0 for _ in pairs(d) do n = n + 1 end\n\
            name = d[13].name price = d[13].price net = d[14].is_net_catchable item = d[13].equipment_type\n\
            local h = server.getFishHotspots() spots = #h kind = h[1].resource_type r = h[1].r y = h[1].y";
        s.set_addons(&cfg, vec![("Fish".into(), "missions/fish".into(), script.to_vec())]);
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        assert_eq!(addon.global_number("n"), Some(67.0));
        assert_eq!(addon_global_string(addon, "name"), "Anchovy");
        assert_eq!((addon.global_number("price"), addon.global_number("net"), addon.global_number("item")), (Some(125.0), Some(1.0), Some(82.0)));
        assert_eq!((addon.global_number("spots"), addon.global_number("kind"), addon.global_number("r"), addon.global_number("y")), (Some(1.0), Some(14.0), Some(2000.0), Some(-2.0)));
    }

    /// The vehicle setters and getters on the game's own resource port
    /// (`default_resource_storage/vehicle_3.xml`, whose tanks, keypads
    /// and hopper have custom names): the getters read the server's copy;
    /// a setter is applied after `onTick` (event 28 with the litres times
    /// 0.1, 27 for a keypad, 29 for a hopper), so a getter in the same
    /// `onTick` still reads the old value, the next tick the new one.
    #[test]
    fn vehicle_setters_queue_and_getters_read_the_resource_port() {
        let Some(rom) = std::env::var_os("SW_GAME_ROM").map(std::path::PathBuf::from) else {
            eprintln!("SW_GAME_ROM is not set: the resource port is not tried");
            return;
        };
        let folder = rom.join("data/missions/default_resource_storage");
        let Ok(text) = std::fs::read_to_string(folder.join("vehicle_3.xml")) else {
            eprintln!("no default_resource_storage/vehicle_3.xml in the rom");
            return;
        };
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.catalog = Some(sw_core::definition::Catalog::new(rom.join("data/definitions")));
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let definitions = crate::vehicle::Definition::cut(&text, s.catalog.as_mut()).unwrap();
        let id = s.spawn_vehicles("port", definitions, Transform { pos: [0.0, 5.0, 0.0], rot: [0.0, 0.0, 0.0, 1.0] }).unwrap()[0];
        s.stream_now();
        let script = format!(
            "t = 0 function onTick() t = t + 1\n\
              if t == 1 then local d, ok = server.getVehicleTank({id}, 'diesel_out') cap = d.capacity kind = d.fluid_type before = d.value ok1 = ok\n\
                server.setVehicleTank({id}, 'diesel_out', 100, 1) same = server.getVehicleTank({id}, 'diesel_out').value\n\
                server.setVehicleKeypad({id}, 'diesel_level', 42)\n\
                local h, hok = server.getVehicleHopper({id}, 'minerals_in') hopper_ok = hok hopper_cap = h.capacity\n\
                server.setVehicleHopper({id}, 'minerals_in', 3.9, 2)\n\
                none, none_ok = server.getVehicleTank({id}, 'nothing')\n\
                server.setVehicleTank({id}, 'nothing', 1, 1)\n\
              elseif t == 2 then after = server.getVehicleTank({id}, 'diesel_out').value diesel = server.getVehicleTank({id}, 'diesel_out').values[1]\n\
                coal = server.getVehicleHopper({id}, 'minerals_in').values[2] end end"
        );
        s.set_addons(&cfg, vec![("Port".into(), "missions/port".into(), script.into_bytes())]);
        let first = tick(&mut s, &cfg, 1, 42, &[]);
        // The server's copy right after the apply: diesel only among the
        // liquids, 10 units (100 L).
        {
            let vehicle = s.world.as_ref().unwrap().spawned().iter().find(|v| v.id == id).unwrap();
            let (body, index) = find_listed(s.catalog.as_mut().unwrap(), &vehicle.definition, Listed::Water, &ComponentKey::Name(b"diesel_out".to_vec())).unwrap();
            let (v, _) = vehicle.logic.as_ref().unwrap().drive().fluids.tank(body, index as u32).unwrap();
            assert_eq!([v.vol[0], v.vol[1], v.vol[2], v.vol[5], v.vol[6], v.vol[8], v.vol[9]], [0.0, 10.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        }
        tick(&mut s, &cfg, 1, 42, &[]);
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        use sw_script::mlua::Value::{Boolean, Nil};
        assert_eq!(addon.global("ok1"), Some(Boolean(true)));
        let cap = addon.global_number("cap").unwrap();
        assert!(cap > 100.0, "capacity {cap}");
        assert_eq!(addon.global_number("same"), addon.global_number("before"));
        // A tick of the vehicle later the pipes have moved some.
        assert!((addon.global_number("after").unwrap() - 100.0).abs() < 5.0, "{:?}", addon.global_number("after"));
        assert!((addon.global_number("diesel").unwrap() - 100.0).abs() < 5.0);
        assert_eq!((addon.global("none"), addon.global("none_ok")), (Some(Nil), Some(Boolean(false))));
        assert_eq!(addon.global("hopper_ok"), Some(Boolean(true)));
        assert_eq!(addon.global_number("coal"), Some(3.0));
        // What the peers were told, after the onTick that asked.
        let items = items_to(&first, 1);
        let tank: Vec<&PoolItem> = items.iter().filter(|i| i.type_id == 28).collect();
        assert_eq!(tank.len(), 1, "one event 28: the unnamed tank queues nothing");
        let body = &tank[0].body;
        assert_eq!((&body[0..2], u32::from_le_bytes(body[2..6].try_into().unwrap())), (&[0xFF, 0xFF][..], id));
        assert_eq!((f32::from_le_bytes(body[22..26].try_into().unwrap()), u32::from_le_bytes(body[26..30].try_into().unwrap())), (10.0, 1));
        assert!(items.iter().any(|i| i.type_id == 29));
        let keypad_events = items.iter().filter(|i| i.type_id == 27).count();
        assert!(keypad_events >= 1, "{keypad_events}");
    }

    /// `setVehicleWeapon` on a drum of the game: the count asked for, as
    /// the original has it some ticks later too (event 31).
    #[test]
    fn a_drums_ammunition_is_what_a_script_set() {
        let Some(rom) = std::env::var_os("SW_GAME_ROM").map(std::path::PathBuf::from) else {
            eprintln!("SW_GAME_ROM is not set: the drum is not tried");
            return;
        };
        let text = r#"<vehicle data_version="3" bodies_id="2"><authors/><bodies><body unique_id="1"><components>
            <c><o r="1,0,0,0,1,0,0,0,1" sc="6"><vp x="0"/></o></c><c><o r="1,0,0,0,1,0,0,0,1" sc="6"><vp x="1"/></o></c>
            <c d="gun_drum_xsmall"><o r="1,0,0,0,1,0,0,0,1" sc="6" custom_name="Ammo" property_ammo_type="6"><vp y="1"/><logic_slots><slot/><slot/><slot/><slot/><slot/></logic_slots></o></c>
            </components></body></bodies><logic_node_links/></vehicle>"#;
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.catalog = Some(sw_core::definition::Catalog::new(rom.join("data/definitions")));
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let definitions = crate::vehicle::Definition::cut(text, s.catalog.as_mut()).unwrap();
        let id = s.spawn_vehicles("drum", definitions, Transform { pos: [0.0, 5.0, 0.0], rot: [0.0, 0.0, 0.0, 1.0] }).unwrap()[0];
        s.stream_now();
        let script = format!(
            "t = 0 function onTick() t = t + 1 local w = server.getVehicleWeapon({id}, 'Ammo')\n\
              if t == 1 then full, capacity = w.ammo, w.capacity server.setVehicleWeapon({id}, 'Ammo', 7) end\n\
              if t == 2 then next = w.ammo end if t == 20 then later = w.ammo end end"
        );
        s.set_addons(&cfg, vec![("Drum".into(), "missions/drum".into(), script.into_bytes())]);
        for _ in 0..20 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        assert_eq!(["full", "capacity", "next", "later"].map(|n| global_number(&s, n)), [100.0, 100.0, 7.0, 7.0]);
    }

    /// `httpGet` (`sub_1404C14E0` -> `sub_1405B0600`): the request goes to
    /// the local port off the tick; its answer is every addon's
    /// `httpReply(port, request, reply)` in a later tick, after the
    /// `onTick`s; a port nobody listens on answers with Winsock's text.
    #[test]
    fn http_get_is_answered_to_every_addon_by_http_reply() {
        use std::io::{Read, Write};
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let mut got = Vec::new();
            let mut buf = [0u8; 512];
            while !got.ends_with(b"\r\n\r\n") {
                let n = s.read(&mut buf).unwrap();
                got.extend_from_slice(&buf[..n]);
            }
            s.write_all(b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n4\r\nok\x00!\r\n0\r\n\r\n").unwrap();
            got
        });
        let closed = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let nobody = closed.local_addr().unwrap().port();
        drop(closed);
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        let asker = format!(
            "replies = {{}} ticks = 0\n\
             function onCreate() server.httpGet({port}, '/api/x?a=1') server.httpGet({nobody}.0, '/none') end\n\
             function onTick() ticks = ticks + 1 end\n\
             function httpReply(port, request, reply) replies[#replies + 1] = port .. ' ' .. request .. ' ' .. reply .. ' at ' .. ticks end"
        );
        let other = "seen = 0 function httpReply(port, request, reply) seen = seen + 1 end";
        s.set_addons(&cfg, vec![("Asker".into(), "a".into(), asker.into_bytes()), ("Other".into(), "b".into(), other.as_bytes().to_vec())]);
        // Up to about 10 s: Windows takes some 2 s to refuse a connection
        // to a closed local port (it tries the SYN again); Linux at once.
        for _ in 0..2000 {
            tick(&mut s, &cfg, 1, 42, &[]);
            let done = s.addons().unwrap().list()[1].global_number("seen") == Some(2.0);
            if done {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let sent = server.join().unwrap();
        assert!(sent.starts_with(b"GET /api/x?a=1 HTTP/1.1\r\nHost: 127.0.0.1\r\n"), "{}", String::from_utf8_lossy(&sent));
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        assert!(!addon.stubs.contains_key("httpGet"));
        let Some(sw_script::mlua::Value::Table(replies)) = addon.global("replies") else { panic!() };
        let replies: Vec<Vec<u8>> = replies.sequence_values::<sw_script::mlua::String>().map(|r| r.unwrap().as_bytes().to_vec()).collect();
        assert_eq!(replies.len(), 2);
        // The body's bytes as they came, a NUL among them; after at least
        // one onTick (the request is set off in the tick's http pass).
        let first = String::from_utf8_lossy(&replies[0]).into_owned();
        assert!(first.starts_with(&format!("{port} /api/x?a=1 ok\u{0}! at ")), "{first:?}");
        assert!(!first.ends_with(" at 0"), "{first:?}");
        assert_eq!(String::from_utf8_lossy(&replies[1]).split(" at ").next().unwrap(), format!("{nobody} /none connect(): Connection refused"));
        assert_eq!(s.addons().unwrap().list()[1].global_number("seen"), Some(2.0));
    }

    /// What the addons say goes into the server's log: `debug.log`,
    /// `server.announce` and `server.notify` at INFO under the addon's
    /// name; each `httpGet` and its reply at DEBUG, except a polled
    /// `/api/tasks/get/` whose reply is the same as the last.
    #[test]
    fn what_the_addons_say_and_ask_is_logged() {
        use std::io::{Read, Write};
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = std::thread::spawn(move || {
            let mut polls = ["none", "none", "job 7"].into_iter();
            for _ in 0..4 {
                let (mut s, _) = listener.accept().unwrap();
                let mut got = Vec::new();
                let mut buf = [0u8; 512];
                while !got.ends_with(b"\r\n\r\n") {
                    let n = s.read(&mut buf).unwrap();
                    got.extend_from_slice(&buf[..n]);
                }
                let body = if got.starts_with(b"GET /api/tasks/get/") { polls.next().unwrap() } else { "logged" };
                write!(s, "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n{:x}\r\n{body}\r\n0\r\n\r\n", body.len()).unwrap();
            }
        });
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        let script = format!(
            "polls = 0\n\
             function onCreate() server.httpGet({port}, '/api/log/x') server.httpGet({port}, '/api/tasks/get/srv')\n\
               debug.log('hello ' .. 3) server.announce('Title', 'said') server.announce('', '') server.notify(-1, 'N', 'note', 1) end\n\
             function onTick() if polls == 3 then for i = 1, 60 do debug.log(string.rep('x', 600)) end polls = 4 end end\n\
             function httpReply(port, request, reply)\n\
               if string.find(request, 'tasks', 1, true) then polls = polls + 1 if polls < 3 then server.httpGet(port, request) end end end"
        );
        s.set_addons(&cfg, vec![("Talker".into(), "a".into(), script.into_bytes())]);
        let mut log = Vec::new();
        for _ in 0..400 {
            tick(&mut s, &cfg, 1, 42, &[]);
            log.extend(s.take_log());
            if s.addons().unwrap().list()[0].global_number("polls") == Some(4.0) {
                tick(&mut s, &cfg, 1, 42, &[]);
                log.extend(s.take_log());
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        server.join().unwrap();
        let lines: Vec<String> = log.iter().filter(|e| e.text.contains("addon")).map(|e| format!("{} {}", e.level, e.text)).collect();
        let has = |line: &str| lines.iter().any(|l| l == line);
        assert!(has("INFO addon \"Talker\" debug.log: hello 3"), "{lines:#?}");
        assert!(has("INFO addon \"Talker\" announce to everybody: [Title] said"), "{lines:#?}");
        assert!(has("INFO addon \"Talker\" notify to everybody (type 1): [N] note"), "{lines:#?}");
        assert!(!lines.iter().any(|l| l.contains("[] ")), "an empty announcement is not logged: {lines:#?}");
        assert!(has(&format!("DEBUG addons: httpGet port {port} \"/api/log/x\": asked")), "{lines:#?}");
        assert!(has(&format!("DEBUG addons: httpGet port {port} \"/api/log/x\": reply of 6 byte(s): \"logged\"")), "{lines:#?}");
        // The polls: asked three times, "none" twice: logged twice.
        let polled: Vec<&String> = lines.iter().filter(|l| l.contains("/api/tasks/get/")).collect();
        assert_eq!(
            polled,
            [
                &format!("DEBUG addons: httpGet port {port} \"/api/tasks/get/srv\": reply of 4 byte(s): \"none\""),
                &format!("DEBUG addons: httpGet port {port} \"/api/tasks/get/srv\": reply of 5 byte(s): \"job 7\""),
            ]
        );
        // Sixty long lines in one tick: fifty, each cut, and a note.
        let long: Vec<&String> = lines.iter().filter(|l| l.contains("debug.log: xxx")).collect();
        assert_eq!(long.len(), 50);
        assert!(long[0].ends_with("x... (600 bytes)") && long[0].len() < 560, "{}", long[0]);
        assert!(has("INFO addon \"Talker\": 10 more line(s) of its log this tick left out"), "{lines:#?}");
    }

    /// `getVehicleComponents` (`sub_1404AB370` -> `sub_1405AAE20`): of a
    /// loaded vehicle the voxel count, the class lists with each
    /// component's table (a seat without a custom name is called by its
    /// definition's `name`, one with flag bit 29 "(Deprecated)" after it),
    /// the seated characters and the mass; of one there is not, the
    /// script's own argument and false.
    #[test]
    fn vehicle_components_list_a_loaded_vehicles_parts() {
        use sw_core::definition::ComponentDefinition;
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        let def = |attributes: &str, voxels: &str| {
            let text = format!("<definition {attributes}><voxels>{voxels}</voxels></definition>");
            ComponentDefinition::parse(&text).unwrap()
        };
        let one = "<voxel flags=\"1\"><position/></voxel>";
        let two = "<voxel flags=\"1\"><position/></voxel><voxel><position x=\"1\"/></voxel>";
        let mut catalog = sw_core::definition::Catalog::empty();
        catalog.insert("01_block", def("name=\"Block\" type=\"0\" mass=\"1\"", one));
        catalog.insert("long", def("name=\"Long\" type=\"0\" mass=\"3\"", two));
        catalog.insert("seat", def("name=\"Pilot Seat\" type=\"1\" mass=\"10\"", one));
        catalog.insert("old_seat", def("name=\"Old Seat\" type=\"1\" mass=\"5\" flags=\"536870912\"", one));
        s.catalog = Some(catalog);
        let [x, y, z] = s.world.as_ref().unwrap().spawn_position();
        // The long one at 2 overlaps the block at 3 there: it is dropped
        // before it enters anything; the one at 5 enters both of its cells.
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = vec![
            ("01_block", 0, "", [0, 0, 0], ""),
            ("01_block", 0, "", [3, 0, 0], ""),
            ("long", 0, "", [2, 0, 0], ""),
            ("long", 0, "", [5, 0, 0], ""),
            ("seat", 0, "", [0, 1, 0], ""),
            ("old_seat", 0, "", [1, 1, 0], ""),
        ];
        let dir = std::env::temp_dir().join(format!("sw-addon-components-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("small.xml"), super::super::tests::built(&parts, &[])).unwrap();
        s.set_vehicle_library(crate::vehicle::Library::new(&dir));
        let script = format!(
            "function onCreate() id = server.spawnVehicle(matrix.translation({x}, {y}, {}), 'small') end\n\
             function onVehicleLoad(v)\n\
               local c, ok = server.getVehicleComponents(v)\n\
               got = ok voxels = c.voxels mass = c.mass seats = #c.components.seats\n\
               first = c.components.seats[1].name old = c.components.seats[2].name\n\
               sx = c.components.seats[2].pos.x signs = #c.components.signs\n\
               voxel_type = math.type(c.voxels) mass_type = math.type(c.mass)\n\
               nobody = next(c.characters) == nil\n\
               none, none_ok = server.getVehicleComponents(4321)\n\
             end",
            z + 10.0
        );
        let info = AddonInfo { name: "Components".into(), path: "c".into(), file_store: 4, locations: Vec::new(), folder: None };
        s.set_playlists(&cfg, vec![(info, script.into_bytes())]);
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        for _ in 0..64 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        assert!(!addon.stubs.contains_key("getVehicleComponents"));
        use sw_script::mlua::Value::Boolean;
        let text = |name: &str| match addon.global(name) {
            Some(sw_script::mlua::Value::String(t)) => t.to_string_lossy(),
            other => panic!("{name}: {other:?}"),
        };
        assert_eq!(addon.global("got"), Some(Boolean(true)));
        // 1 + 1 + 0 + 2 + 1 + 1 cells entered.
        assert_eq!(addon.global_number("voxels"), Some(6.0));
        assert_eq!(text("voxel_type"), "integer");
        // The raw masses of the components the body kept (1 + 1 + 3 + 10
        // + 5): the dropped one is in no ring.
        assert_eq!(addon.global_number("mass"), Some(20.0));
        assert_eq!(text("mass_type"), "float");
        assert_eq!(addon.global_number("seats"), Some(2.0));
        assert_eq!(text("first"), "Pilot Seat");
        assert_eq!(text("old"), "Old Seat (Deprecated)");
        assert_eq!(addon.global_number("sx"), Some(1.0));
        assert_eq!(addon.global_number("signs"), Some(0.0));
        assert_eq!(addon.global("nobody"), Some(Boolean(true)));
        assert_eq!((addon.global_number("none"), addon.global("none_ok")), (Some(4321.0), Some(Boolean(false))));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// `setVehicleEditable` / `Invulnerable` / `ShowOnMap` (`sub_1404AB570`,
    /// `sub_1404AB7C0`, `sub_1404ABA10`): the record set, event 150 told
    /// even for a vehicle that is not there; `ShowOnMap` sets editable (it
    /// calls the editable setter) and, through its event, on_map.
    #[test]
    fn vehicle_flags_are_set_and_told_as_event_151() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample_with_contents());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = vec![("01_block", 0, "", [0, 0, 0], "")];
        let definition = crate::vehicle::Definition::parse(&super::super::tests::built(&parts, &[]), None).unwrap();
        let id = s.spawn_vehicle("block", definition, Transform::default()).unwrap();
        s.stream_now();
        let script = format!(
            "function onTick() if done then return end done = true\n\
              a = server.setVehicleInvulnerable({id}, true) b = server.setVehicleShowOnMap({id}, false)\n\
              c = server.setVehicleEditable(31337, true) d = server.setVehicleTransponder({id}, true) e = server.setVehicleTransponder(31337, true) end"
        );
        // The player's map has it (`sync_map`, on the physics' tick).
        s.begin_tick((u64::from(s.network_tick()) + 1) * 16, 16);
        s.sync_map(false);
        s.end_tick();
        assert!(s.peer(1).unwrap().map_vehicles.contains(&id));
        s.set_addons(&cfg, vec![("Flags".into(), "missions/flags".into(), script.into_bytes())]);
        let out = tick(&mut s, &cfg, 1, 42, &[]);
        let addon = &s.addons().unwrap().list()[0];
        use sw_script::mlua::Value::Boolean;
        assert_eq!(["a", "b", "c", "d", "e"].map(|k| addon.global(k)), [true, true, false, true, false].map(|b| Some(Boolean(b))));
        let record = &s.world.as_ref().unwrap().spawned().iter().find(|v| v.id == id).unwrap().record;
        assert_eq!((record.invulnerable, record.editable, record.on_map, record.transponder), (true, false, false, Some(true)));
        let told: Vec<Vec<u8>> = items_to(&out, 1).into_iter().filter(|i| i.type_id == 150).map(|i| i.body).collect();
        let event = |v: u32, kind: u32, on: u8| [&v.to_le_bytes()[..], &kind.to_le_bytes()[..], &[on]].concat();
        assert_eq!(told, [event(id, 2, 1), event(id, 1, 0), event(31337, 0, 1)]);
        // Off the map: event 56 to who has it there.
        // (The map is kept with the physics' tick; the test has none.)
        s.begin_tick((u64::from(s.network_tick()) + 1) * 16, 16);
        s.sync_map(false);
        let mut later = items_to(&s.end_tick(), 1);
        for _ in 0..3 {
            later.extend(items_to(&tick(&mut s, &cfg, 1, 42, &[]), 1));
        }
        assert!(later.iter().any(|i| i.type_id == 56 && i.body == id.to_le_bytes()));
    }

    /// The object functions on an addon's fire and a player's character:
    /// `getObjectPos`, `getObjectData` (`sub_1404463E0`), `setObjectPos`
    /// (event 86), `despawnObject` (at once: event 79; not: kept, marked).
    #[test]
    fn objects_are_read_moved_and_despawned() {
        let (info, folder) = component_playlist("objects");
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        // Made into the tree of objects not loaded, they are loaded by the
        // streamer's next pass (the player stands within 1900 m):
        // `onObjectLoad`, event 77; then read, moved and despawned.
        let script = b"loaded = 0 function onObjectLoad(id) loaded = loaded + 1 end\n\
            function onTick() if not made then made = true\n\
              fire = server.spawnAddonComponent(matrix.translation(1, 2, 3), 0, 0, 1).object_id\n\
              loot = server.spawnAddonComponent(matrix.translation(4, 5, 6), 0, 0, 3).object_id\n\
              away_sim, away_ok = server.getObjectSimulating(fire) return end\n\
              if done or loaded < 2 then return end done = true\n\
              sim, sim_ok = server.getObjectSimulating(fire)\n\
              local m, ok = server.getObjectPos(fire) fx = m[13] fok = ok\n\
              local d = server.getObjectData(fire) kind = d.object_type hp = d.hp incap = d.incapacitated dead = d.dead\n\
              local me = server.getPlayerCharacterID(1) player = server.getObjectData(me).name\n\
              moved = server.setObjectPos(fire, matrix.translation(7, 30000, 9)) local m2 = server.getObjectPos(fire) fy = m2[14]\n\
              gone = server.despawnObject(fire, true) local _, still = server.getObjectPos(fire) still_there = still\n\
              kept = server.despawnObject(loot, false) local _, lok = server.getObjectPos(loot) loot_there = lok\n\
              mine = server.despawnObject(me, true) none = server.getObjectData(31337) end";
        s.set_playlists(&cfg, vec![(info, script.to_vec())]);
        let mut items = Vec::new();
        for _ in 0..70 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            items.extend(items_to(&out, 1));
        }
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        use sw_script::mlua::Value::{Boolean, Nil};
        assert_eq!((addon.global("away_sim"), addon.global("away_ok")), (Some(Boolean(false)), Some(Boolean(true))));
        assert_eq!((addon.global("sim"), addon.global("sim_ok")), (Some(Boolean(true)), Some(Boolean(true))));
        assert_eq!(items.iter().filter(|i| i.type_id == 77).count(), 2, "both told when loaded");
        assert_eq!((addon.global_number("fx"), addon.global("fok")), (Some(1.0), Some(Boolean(true))));
        assert_eq!((addon.global_number("kind"), addon.global_number("hp")), (Some(58.0), Some(100.0)));
        assert_eq!((addon.global("incap"), addon.global("dead")), (Some(Boolean(false)), Some(Boolean(false))));
        assert_eq!(addon_global_string(addon, "player"), "alice");
        assert_eq!((addon.global("moved"), addon.global_number("fy")), (Some(Boolean(true)), Some(20_000.0)));
        assert_eq!((addon.global("gone"), addon.global("still_there")), (Some(Boolean(true)), Some(Boolean(false))));
        assert_eq!((addon.global("kept"), addon.global("loot_there")), (Some(Boolean(true)), Some(Boolean(true))));
        // A player's character is there, and stays.
        assert_eq!(addon.global("mine"), Some(Boolean(true)));
        assert!(s.peer(1).unwrap().character().is_some());
        assert_eq!(addon.global("none"), Some(Nil));
        let fire = addon.global_number("fire").unwrap() as u32;
        let mut moved = fire.to_le_bytes().to_vec();
        for v in [7.0f64, 20_000.0, 9.0] {
            moved.extend_from_slice(&v.to_le_bytes());
        }
        moved.push(0);
        assert!(items.contains(&PoolItem { type_id: 86, body: moved }));
        assert!(items.contains(&Event::RemoveObject { object_id: fire }.to_item().unwrap()));
        let _ = std::fs::remove_dir_all(&folder);
    }

    /// `spawnCharacter`, `spawnAnimal`, `spawnCreature` and `spawnObject`
    /// make the objects the original's constructors make, into the tree of
    /// objects not loaded; the streamer loads them and tells the clients.
    #[test]
    fn living_objects_are_made_as_the_constructors_make_them() {
        use sw_proto::object::{Body, Vitals};
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let script = b"loaded = 0 function onObjectLoad(id) loaded = loaded + 1 end\n\
            function onTick() if made then return end made = true\n\
              man, man_ok = server.spawnCharacter(matrix.translation(1, 2, 3), 3)\n\
              shark = server.spawnAnimal(matrix.translation(2, 2, 2), 0, 12)\n\
              whale = server.spawnAnimal(matrix.translation(3, 2, 2), 1, 0.5)\n\
              dog, dog_ok = server.spawnCreature(matrix.translation(4, 2, 2), 18, 0.8)\n\
              wolf = server.spawnCreature(matrix.translation(5, 2, 2), 61, 1)\n\
              zombie = server.spawnCreature(matrix.translation(6, 2, 2), 64, 1)\n\
              npc = server.spawnObject(matrix.translation(7, 2, 2), 1)\n\
              beast = server.spawnObject(matrix.translation(8, 2, 2), 72)\n\
              moved = server.setCreatureMoveTarget(dog, matrix.translation(9, 9, 9))\n\
              local d = server.getObjectData(dog) dog_hp, dog_type, dog_scale = d.hp, d.creature_type, d.scale end";
        s.set_addons(&cfg, vec![("Living".into(), "missions/living".into(), script.to_vec())]);
        // The arid DLC for the addons (a client without it is not let in
        // by a configuration that has it).
        s.addons.as_mut().unwrap().state.dlc[1] = true;
        let mut items = Vec::new();
        for _ in 0..70 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            items.extend(items_to(&out, 1));
        }
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        use sw_script::mlua::Value::Boolean;
        let id = |name: &str| addon.global_number(name).unwrap() as u32;
        assert_eq!((addon.global("man_ok"), addon.global("dog_ok"), addon.global("moved")), (Some(Boolean(true)), Some(Boolean(true)), Some(Boolean(true))));
        assert_eq!(addon.global_number("loaded"), Some(8.0), "all eight loaded by the streamer");
        let dog_hp = (f64::from(0.5f32) * 100.0) as f32 * 0.8;
        assert_eq!((addon.global_number("dog_hp"), addon.global_number("dog_type"), addon.global_number("dog_scale")), (Some(f64::from(dog_hp)), Some(18.0), Some(f64::from(0.8f32))));
        // What the clients were told of each.
        let mut added = sw_core::hash::HashMap::default();
        for item in &items {
            for event in Pool::Items(vec![item.clone()]).events().unwrap_or_default() {
                if let Event::AddObject { object_id, data } = event {
                    added.insert(object_id, Object::decode(&data).unwrap());
                }
            }
        }
        let man = &added[&id("man")];
        let Body::Character { vitals, character } = &man.body else { panic!("{:?}", man.body) };
        assert_eq!((vitals.health, character.outfit, character.char_type, character.tail_offset), (100.0, 3, 1, [0.0, 0.0, -1.0]));
        assert_eq!((character.render_mode, character.fishing_float_movable_id, character.network_name.len()), (1, -1, 0));
        assert_eq!(man.position(), [1.0, 2.0, 3.0]);
        let animal = |name: &str| match &added[&id(name)].body {
            Body::Animal { vitals, animal_type, scale, .. } => (vitals.health, vitals.max_health, *animal_type, *scale),
            other => panic!("{other:?}"),
        };
        // A shark over scale 10 has five times as much.
        assert_eq!(animal("shark"), (30_000.0, 30_000.0, 0, 12.0));
        assert_eq!(animal("whale"), (2_500.0, 2_500.0, 1, 0.5));
        let creature = |name: &str| match &added[&id(name)].body {
            Body::Creature { vitals, creature_type, scale } => (vitals.health, *creature_type, *scale),
            other => panic!("{other:?}"),
        };
        assert_eq!(creature("dog"), (dog_hp, 18, 0.8));
        assert_eq!(creature("wolf"), (200.0, 61, 1.0));
        // The constructor's: type 28, scale 1, health 100.
        assert_eq!(creature("beast"), (100.0, 28, 1.0));
        let Body::Character { character, vitals } = &added[&id("npc")].body else { panic!() };
        assert_eq!((character.outfit, character.color_seed, character.char_type, character.tail_offset, character.visual.is_male, vitals.clone()), (0, 0, 1, [0.0; 3], true, Vitals::default()));
        // The teams of their definitions, the place the dog walks to.
        let state = &s.addons.as_ref().unwrap().state;
        assert_eq!([state.ai[&id("dog")].team, state.ai[&id("wolf")].team, state.ai[&id("zombie")].team], [29, 28, 27]);
        assert_eq!(state.creature_targets[&id("dog")], [9.0, 9.0, 9.0]);
    }

    /// `setAIVehicleTeam` (`sub_1405A6820`): the record's team and event
    /// 152 to every peer; false, and nothing told, for no record.
    #[test]
    fn a_vehicles_team_is_kept_and_told_as_event_152() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample_with_contents());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = vec![("01_block", 0, "", [0, 0, 0], "")];
        let definition = crate::vehicle::Definition::parse(&super::super::tests::built(&parts, &[]), None).unwrap();
        let id = s.spawn_vehicle("block", definition, Transform::default()).unwrap();
        let script = format!("function onTick() if done then return end done = true set = server.setAIVehicleTeam({id}, 7) unset = server.setAIVehicleTeam(31337, 7) end");
        s.set_addons(&cfg, vec![("Team".into(), "missions/team".into(), script.into_bytes())]);
        let out = tick(&mut s, &cfg, 1, 42, &[]);
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        use sw_script::mlua::Value::Boolean;
        assert_eq!((addon.global("set"), addon.global("unset")), (Some(Boolean(true)), Some(Boolean(false))));
        let told: Vec<PoolItem> = items_to(&out, 1).into_iter().filter(|i| i.type_id == 151).collect();
        assert_eq!(told, [PoolItem { type_id: 151, body: [id.to_le_bytes(), 7u32.to_le_bytes()].concat() }]);
        assert_eq!(s.addons.as_ref().unwrap().state.vehicle_teams[&id], 7);
    }

    /// Without the arid DLC there is no creature, and `spawnObject` of one
    /// goes at once.
    #[test]
    fn creatures_need_the_arid_dlc() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let script = b"dog, dog_ok = server.spawnCreature(matrix.translation(4, 2, 2), 18, 0.8)\n\
            beast, beast_ok = server.spawnObject(matrix.translation(8, 2, 2), 72)\n\
            local _, there = server.getObjectPos(beast) beast_there = there";
        s.set_addons(&cfg, vec![("Living".into(), "missions/living".into(), script.to_vec())]);
        tick(&mut s, &cfg, 1, 42, &[]);
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        use sw_script::mlua::Value::Boolean;
        assert_eq!((addon.global_number("dog"), addon.global("dog_ok")), (Some(-1.0), Some(Boolean(false))));
        assert_eq!((addon.global("beast_ok"), addon.global("beast_there")), (Some(Boolean(true)), Some(Boolean(false))));
    }

    /// `server.getOceanTransform` (`sub_1405B0E20` -> `sub_140483620`): a
    /// cell with no tile between the two distances, chosen by the host's
    /// `rand`; none, the identity and false.
    #[test]
    fn ocean_transform_is_a_free_cell_in_the_ring() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        let mut world = crate::world::tests::sample();
        for x in -1..=1 {
            for y in -1..=1 {
                if (x, y) != (1, 1) {
                    let tile = Event::InitTile { x, y, name: b"data/tiles/test_tile.xml".to_vec(), flag: false };
                    crate::world::tests::add_recorded(&mut world, tile.to_item().unwrap());
                }
            }
        }
        s.set_world(world);
        let script = b"local m, ok = server.getOceanTransform(matrix.translation(0, 50, 0), 0, 1500) x = m[13] y = m[14] z = m[15] found = ok\n\
            local m2, ok2 = server.getOceanTransform(matrix.translation(0, 50, 0), 0, 500) none = ok2 nx = m2[13]";
        s.set_addons(&cfg, vec![("Ocean".into(), "missions/ocean".into(), script.to_vec())]);
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        use sw_script::mlua::Value::Boolean;
        assert_eq!((addon.global_number("x"), addon.global_number("y"), addon.global_number("z"), addon.global("found")), (Some(1000.0), Some(0.0), Some(1000.0), Some(Boolean(true))));
        assert_eq!((addon.global("none"), addon.global_number("nx")), (Some(Boolean(false)), Some(0.0)));
    }

    fn addon_global_string(addon: &sw_script::addon::Addon, name: &str) -> String {
        match addon.global(name) {
            Some(sw_script::mlua::Value::String(s)) => s.to_string_lossy(),
            other => panic!("{name}: {other:?}"),
        }
    }

    /// `onVehicleLoad` / `onVehicleUnload` and what `getVehicleSimulating`
    /// and `getVehicleLocal` say, as the streamer loads and lets go a
    /// vehicle an addon spawned before any player was there; the one made
    /// before it, far away and never loaded, stays the first of the list.
    #[test]
    fn an_addons_vehicle_is_loaded_when_a_player_comes_and_let_go_when_he_leaves() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.catalog = Some(super::super::tests::driving());
        let [x, y, z] = s.world.as_ref().unwrap().spawn_position();
        let info = AddonInfo { name: "Watch".into(), path: "w".into(), file_store: 4, locations: Vec::new(), folder: None };
        let script = format!(
            "log = {{}}\n\
             function onVehicleLoad(v) log[#log + 1] = 'load ' .. v end\n\
             function onVehicleUnload(v) log[#log + 1] = 'unload ' .. v end\n\
             function onCreate() server.spawnVehicle(matrix.translation({x}, {y}, {}), 'small')\n\
               id = server.spawnVehicle(matrix.translation({x}, {y}, {}), 'small') end\n\
             function onTick() sim, found = server.getVehicleSimulating(id) here = server.getVehicleLocal(id) end",
            z + 9000.0,
            z + 10.0
        );
        let dir = std::env::temp_dir().join(format!("sw-addon-streamed-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = vec![("01_block", 0, "", [0, 0, 0], "")];
        std::fs::write(dir.join("small.xml"), super::super::tests::built(&parts, &[])).unwrap();
        s.set_vehicle_library(crate::vehicle::Library::new(&dir));
        s.set_playlists(&cfg, vec![(info, script.into_bytes())]);
        let global = |s: &Sessions, name: &str| s.addons().unwrap().list()[0].global(name);
        let yes = Some(sw_script::mlua::Value::Boolean(true));
        let no = Some(sw_script::mlua::Value::Boolean(false));
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!((global(&s, "sim"), global(&s, "found"), global(&s, "here")), (no.clone(), yes.clone(), no.clone()));
        // Alice joins beside it: within a pass it is loaded.
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        for _ in 0..64 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        assert_eq!(log_of(&s), ["load 2"]);
        assert_eq!((global(&s, "sim"), global(&s, "here")), (yes.clone(), yes.clone()));
        assert_eq!(Game { s: &mut s }.vehicles_by_name(b""), [1, 2]);
        // She goes 3 km off: it is let go.
        let away = [x + 3000.0, y, z];
        let stand = requests(1, vec![Request::SetAuthoritativeTransform { position: away, vec_28: away, parent_ids: [0, 0] }]);
        tick(&mut s, &cfg, 1, 42, &[stand]);
        for _ in 0..62 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        assert_eq!(log_of(&s), ["load 2", "unload 2"]);
        assert_eq!((global(&s, "sim"), global(&s, "found"), global(&s, "here")), (no.clone(), yes, no));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_playlist_is_named_as_its_file_names_it() {
        let xml = br#"<?xml version="1.0" encoding="UTF-8"?>
<playlist folder_path="data/missions/default_dock_bollards" file_store="4" name="Default Dock Bollards">
	<locations location_id_counter="36"/></playlist>"#;
        assert_eq!(playlist_name(xml).as_deref(), Some("Default Dock Bollards"));
        assert_eq!(playlist_name(b"<other/>"), None);
    }

    #[test]
    fn currency_is_shared_with_addons_and_recorded_in_the_world() {
        let cfg = ServerConfig { starting_currency: 20_000, ..ServerConfig::default() };
        let mut world = crate::world::tests::sample();
        world.replace_recorded(Event::SetCurrency { dword_10: 123, dword_14: 456 }.to_item().unwrap());
        let mut s = Sessions::new();
        s.set_world(world);
        s.set_playlists(&cfg, Vec::new());

        let mut game = Game { s: &mut s };
        assert_eq!(Host::currency(&game), (123, 456));
        Host::set_currency(&mut game, 900, Some(12));
        let body = game.s.world.as_ref().unwrap().recorded(98).unwrap().to_vec();
        assert_eq!(body, [900u32.to_le_bytes(), 12u32.to_le_bytes()].concat());
        let saved = game.s.world_to_keep(None, &[]).unwrap();
        assert!(saved.events.iter().any(|event| event.type_id == 98 && event.body == body));

        // What the original's server v1.15.33 made of the same calls: no
        // bounds, the low 32 bits as an `i32`, and with one argument the
        // research points stay.
        for (money, research, left) in [
            (-20, Some(-3), (-20, -3)),
            (3_000_000_000, Some(5), (-1_294_967_296, 5)),
            (2_000_000_000, Some(2_000_000_000), (2_000_000_000, 2_000_000_000)),
            (4_294_968_296, Some(7), (1000, 7)),
            (500, None, (500, 7)),
        ] {
            Host::set_currency(&mut game, money, research);
            assert_eq!(Host::currency(&game), left);
        }
    }

    #[test]
    fn a_vehicles_place_goes_to_a_matrix_and_back() {
        let half = std::f32::consts::FRAC_1_SQRT_2;
        for rot in [[0.0, 0.0, 0.0, 1.0], [0.0, half, 0.0, half], [half, 0.0, 0.0, -half], [0.5, 0.5, -0.5, 0.5]] {
            let t = Transform { pos: [1.0, -2.0, 300.5], rot };
            let back = transform_of(&matrix_of(&t));
            assert_eq!(back.pos, t.pos);
            let same = back.rot.iter().zip(&rot).all(|(a, b)| (a - b).abs() < 1e-5);
            let opposite = back.rot.iter().zip(&rot).all(|(a, b)| (a + b).abs() < 1e-5);
            assert!(same || opposite, "{rot:?} came back as {:?}", back.rot);
        }
        // A quarter turn about y takes x to -z, as the matrices of the
        // game's scripts do (matrix.rotationY).
        let m = matrix_of(&Transform { pos: [0.0; 3], rot: [0.0, half, 0.0, half] });
        let r = sw_script::addon::rotation(1, std::f64::consts::FRAC_PI_2);
        assert!(m.iter().zip(&r).all(|(a, b)| (a - b).abs() < 1e-6), "{m:?} {r:?}");
    }

    /// `server.setSeated` (`sub_1405B1C20`, `sub_1405B2090`): a character
    /// into a free seat of a loaded vehicle by its name or voxel, as the
    /// host's own request 12 (event 20 from peer 0); a seat taken by
    /// another is left as it is.
    #[test]
    fn set_seated_puts_a_character_into_a_free_seat_as_the_hosts_request() {
        let Some(rom) = std::env::var_os("SW_GAME_ROM").map(std::path::PathBuf::from) else {
            eprintln!("SW_GAME_ROM is not set: no seats to sit in");
            return;
        };
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.catalog = Some(sw_core::definition::Catalog::new(rom.join("data/definitions")));
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = vec![("seat", 0, "", [0, 0, 0], "custom_name=\"Pilot\""), ("seat", 0, "", [3, 0, 0], "")];
        let text = super::super::tests::built(&parts, &[]);
        let definitions = crate::vehicle::Definition::cut(&text, s.catalog.as_mut()).unwrap();
        let id = s.spawn_vehicles("seats", definitions, Transform { pos: [0.0, 5.0, 0.0], rot: [0.0, 0.0, 0.0, 1.0] }).unwrap()[0];
        // A record until the streamer's next pass loads it (a player is
        // near): the seats need a loaded vehicle.
        s.streamer.pass_next_tick();
        tick(&mut s, &cfg, 1, 42, &[]);
        let script = format!(
            "function onTick() if done then return end done = true\n\
              local a = server.getPlayerCharacterID(1) local b = server.getPlayerCharacterID(2)\n\
              server.setSeated(a, {id}, 'Pilot') server.setCharacterSeated(b, {id}, 'Pilot')\n\
              server.setCharacterSeated(b, {id}, 3, 0, 0) server.setSeated(a, {id}, 'Nobody') end\n\
              function onPlayerSit(peer, vehicle, name) sat = (sat or 0) + 1 end"
        );
        // The streamer finishes the load in its next tick, after the addons'
        // `onTick` of that tick (as the original's manager runs in (b), after
        // `onTick`): one more tick before the addon looks for the vehicle.
        tick(&mut s, &cfg, 1, 42, &[]);
        s.set_addons(&cfg, vec![("Seats".into(), "missions/seats".into(), script.into_bytes())]);
        // The requests go into the host's queue in `onTick` and are taken in
        // at the start of the next tick, as the original's.
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(s.addons().unwrap().list()[0].global_number("sat"), None);
        let out = tick(&mut s, &cfg, 1, 42, &[]);
        let a = s.peer(1).unwrap().character().unwrap().id as u32;
        let b = s.peer(2).unwrap().character().unwrap().id as u32;
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        assert_eq!(addon.global_number("sat"), Some(2.0));
        assert_eq!(s.seats.seat_of(a).map(|x| x.place.voxel), Some([0, 0, 0]));
        assert_eq!(s.seats.seat_of(b).map(|x| x.place.voxel), Some([3, 0, 0]));
        // Event 20: the character, peer 0, then the seat.
        let mut sit = a.to_le_bytes().to_vec();
        sit.extend_from_slice(&0u16.to_le_bytes());
        for word in [id, 0, 0, 0, 0] {
            sit.extend_from_slice(&word.to_le_bytes());
        }
        assert!(items_to(&out, 2).contains(&PoolItem { type_id: 20, body: sit }));
    }

    /// The functions ported 2026-11-22 against the server's own copy:
    /// characters' items and data, fires, a kill, the admin functions, the
    /// weather, the audio mood, the tiles' stores, `command` and
    /// `cleanVehicles`, with the events the original sends.
    #[test]
    fn players_items_fires_and_admin_functions_act_as_the_original() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample_with_contents());
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = vec![("01_block", 0, "", [0, 0, 0], "")];
        let definition = crate::vehicle::Definition::parse(&super::super::tests::built(&parts, &[]), None).unwrap();
        s.spawn_vehicle("block", definition, Transform::default()).unwrap();
        let vehicles = s.world.as_ref().unwrap().records().count();
        assert!(vehicles > 0);
        s.contamination = vec![sw_core::hazards::Contamination { at: [0.0; 3], radius: 200.0, amount: 1.0 }];
        let script = b"function onTick() if done then return end done = true\n\
              local a = server.getPlayerCharacterID(1) local b = server.getPlayerCharacterID(2)\n\
              given = server.setCharacterItem(a, 2, 15, true, 3, 50)\n\
              wrong_slot = server.setCharacterItem(a, 1, 15, true)\n\
              outfit = server.setCharacterItem(a, 10, 4, false)\n\
              nobody = server.setCharacterItem(31337, 2, 15, true)\n\
              item = server.getCharacterItem(a, 2) outfit_item = server.getCharacterItem(a, 10)\n\
              server.setCharacterData(a, 33, false, true)\n\
              fire = server.spawnFire(matrix.translation(1, 2, 3), 2, 3, true, false, 0, 1)\n\
              lit = server.getFireData(fire) server.setFireData(fire, false, false) unlit = server.getFireData(fire)\n\
              server.killCharacter(b)\n\
              server.addAdmin(2) server.kickPlayer(2) server.kickPlayer(1)\n\
              server.setAudioMood(2, 3) server.clearRadiation() server.setWeather(0.25, 0.5, 0.75)\n\
              server.setTileInventory(matrix.translation(1200, 0, -800), 1, 2, 30, 40, 5)\n\
              coal, uranium, diesel = server.getTileInventory(matrix.translation(800, 0, -1200))\n\
              server.command('?hello world') server.cleanVehicles()\n\
              torch = server.spawnEquipment(matrix.translation(0, 1, 0), 15, 2, 100)\n\
              fish, fish_ok = server.spawnEquipment(matrix.identity(), 90, 9, 0)\n\
              crate = server.spawnObject(matrix.translation(5, 5, 5), 2)\n\
              server.setGameSetting('third_person', true) third = server.getGameSettings().third_person\n\
              server.setGameSetting('day_length', 30) night = server.getGameSettings().night_length end\n\
              function onPlayerDie(steam_id, name, peer_id) died = peer_id end\n\
              function onCustomCommand(full, peer_id, admin, auth, cmd, arg) heard = cmd .. ' ' .. arg heard_peer = peer_id end";
        s.set_addons(&cfg, vec![("Wave".into(), "missions/wave".into(), script.to_vec())]);
        let out = tick(&mut s, &cfg, 1, 42, &[]);
        let addon = &s.addons().unwrap().list()[0];
        assert!(addon.first_errors().is_empty(), "{:?}", addon.first_errors());
        use sw_script::mlua::Value::Boolean;
        let yes = |name: &str| addon.global(name) == Some(Boolean(true));
        assert!(yes("given") && !yes("wrong_slot") && yes("outfit") && !yes("nobody"));
        assert_eq!((addon.global_number("item"), addon.global_number("outfit_item")), (Some(15.0), Some(4.0)));
        assert!(yes("lit") && !yes("unlit"));
        assert_eq!(addon.global_number("died"), Some(2.0));
        assert_eq!(addon_global_string(addon, "heard"), "?hello world");
        assert_eq!(addon.global_number("heard_peer"), Some(-1.0));
        assert_eq!([addon.global_number("coal"), addon.global_number("uranium"), addon.global_number("diesel")], [Some(1.0), Some(2.0), Some(f64::from(30.0f32 * 0.1 * 10.0))]);
        let fire = addon.global_number("fire").unwrap() as u32;
        assert_eq!((addon.global_number("fish"), yes("fish_ok")), (Some(0.0), true));
        assert!(yes("third"));
        assert_eq!(addon.global_number("night"), Some(30.0));
        let torch = addon.global_number("torch").unwrap() as u32;
        let crate_id = addon.global_number("crate").unwrap() as u32;
        let loose = |id: u32| s.loose.iter().find(|o| o.id as u32 == id).map(|o| o.body.clone());
        assert_eq!(loose(torch), Some(sw_proto::object::Body::Item(sw_proto::object::Item { item: 15, oxygen: 100.0, uses: 2, ..sw_proto::object::Item::EMPTY })));
        // An object `spawnObject` makes waits for the streamer, not loaded.
        assert_eq!(s.streamer.away.iter().find(|o| o.id as u32 == crate_id).map(|o| o.body.clone()), Some(sw_proto::object::Body::Other(2)));
        let alice = s.peer(1).unwrap().character().unwrap();
        let a = alice.id as u32;
        assert_eq!(crate::character::slot(alice, 2).map(|i| (i.item, i.uses, i.oxygen, i.is_active)), Some((15, 3, 50.0, true)));
        // A player's character keeps its type: only the health is set.
        assert_eq!(crate::character::health(alice), Some(33.0));
        let b = s.peer(2).unwrap().character().unwrap();
        assert_eq!(crate::character::health(b), Some(0.0));
        let b = b.id as u32;
        // bob is an admin now, and so not kicked; alice is.
        assert!(s.peer(2).unwrap().is_admin);
        assert_eq!(s.take_kicks(), [1]);
        assert_eq!(s.take_access_changes(), [AccessChange::AddAdmin(43)]);
        assert_eq!(s.world.as_ref().unwrap().records().count(), 0, "every vehicle not an addon component's goes");
        let to_alice = items_to(&out, 1);
        let to_bob = items_to(&out, 2);
        let mut data = a.to_le_bytes().to_vec();
        data.extend_from_slice(&33.0f32.to_le_bytes());
        data.extend_from_slice(&[0, 1]);
        assert!(to_alice.contains(&PoolItem { type_id: 42, body: data }));
        assert!(to_alice.contains(&crate::character::set_inventory_item(a, 2, &sw_proto::object::Item { item: 15, oxygen: 50.0, uses: 3, is_active: true, ..sw_proto::object::Item::EMPTY }, true)));
        assert!(to_alice.contains(&PoolItem { type_id: 82, body: [fire.to_le_bytes().as_slice(), &[0]].concat() }));
        assert!(to_alice.contains(&Event::KillCharacter { object_id: b }.to_item().unwrap()));
        assert!(to_alice.contains(&PoolItem { type_id: 141, body: vec![2, 0, 1, 1] }));
        assert!(to_alice.contains(&PoolItem { type_id: 159, body: Vec::new() }));
        assert!(s.contamination.is_empty(), "the server's own as well");
        assert!(to_alice.iter().any(|i| i.type_id == 90 && i.body[..12] == [0.5f32, 0.25, 0.75].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>()[..]));
        assert!(to_alice.iter().any(|i| i.type_id == 169 && i.body[..8] == (1u64 | (u64::from(-1i32 as u32) << 32)).to_le_bytes()));
        let fish = Event::SpawnFish { dword_10: 8, dword_14: 3, position: [0.0; 3], direction: [0.0, 0.0, 1.0], float_3c: 1.0 };
        assert!(to_alice.contains(&fish.to_item().unwrap()));
        // The mood only to bob.
        assert!(!to_alice.iter().any(|i| i.type_id == 174));
        assert!(to_bob.contains(&PoolItem { type_id: 174, body: 3i32.to_le_bytes().to_vec() }));
        let chat = |text: &str| Event::ChatMessage { text: text.as_bytes().to_vec(), sender: b"[Server]".to_vec() }.to_item().unwrap();
        assert!(to_alice.contains(&chat("Admin bob")) && to_alice.contains(&chat("Kicked alice")));
        assert!(!to_alice.contains(&chat("Kicked bob")));
        // The configuration takes the change.
        let mut kept = ServerConfig::default();
        kept.apply_access(AccessChange::AddAdmin(43));
        kept.apply_access(AccessChange::Ban(9));
        kept.apply_access(AccessChange::AddAdmin(43));
        assert_eq!((kept.admins.as_slice(), kept.blacklist.as_slice()), (&[43][..], &[9][..]));
    }

    /// The zones, the map id counter and the path nodes go into the save
    /// and come back; the environment locations are not made again. In a new
    /// world they come between the scripts' texts and `onCreate`, each
    /// component told of at once, and there is no way over the nodes before
    /// `onCreate` is done (seen on 1.15.33).
    #[test]
    fn what_addons_made_of_the_world_comes_back_from_a_save() {
        let xml = r#"<playlist folder_path="data/missions/z" file_store="4" name="Zones"><locations><locations>
            <l id="1" tile="data/tiles/island12.xml" name="BASE" is_env_mod="true" env_mod_spawn_num="1"><components>
            <c component_type="10" id="3" display_name="Env" cargo_zone_import_cargo_type="env"><spawn_transform 30="5"/></c>
            <c component_type="11" id="4" name="way"><spawn_transform 30="100"/><graph_links><l value="5"/></graph_links></c>
            <c component_type="11" id="5" name="way"><spawn_transform 30="200"/></c>
            </components></l>
            <l id="2" tile="data/tiles/island12.xml" name="more"><components><c component_type="0" id="6" name="made"/></components></l>
            </locations></locations></playlist>"#;
        let script = b"text = #server.getZones() heard = ''\n\
            function onSpawnAddonComponent(id, name, kind, index) heard = heard .. id .. name .. kind .. index .. '/' .. #server.getZones() .. ' ' end\n\
            function way() return #server.pathfind(matrix.translation(90, 0, 0), matrix.translation(210, 0, 0), 'way', 'none') end\n\
            function onCreate(new) is_new = new and 1 or 0 zones = #server.getZones() id = server.getMapID() early = way() before = heard\n\
            if new then server.spawnThisAddonLocation('more', matrix.translation(50, 0, 0)) end after = #server.getZones() end\n\
            function onTick() ways = way() end";
        let cfg = ServerConfig::default();
        let list = || {
            let locations = crate::playlist::parse(xml).unwrap().locations;
            vec![(AddonInfo { name: "Zones".into(), path: "z".into(), file_store: 4, locations, folder: None }, script.to_vec())]
        };
        let read = |s: &Sessions, name: &str| s.addons().unwrap().list()[0].global_number(name);
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.set_playlists(&cfg, list());
        assert!(s.addons().unwrap().list()[0].first_errors().is_empty(), "{:?}", s.addons().unwrap().list()[0].first_errors());
        s.run_addons();
        assert_eq!(["text", "is_new", "zones", "after", "early", "ways"].map(|n| read(&s, n)), [0.0, 1.0, 1.0, 2.0, 1.0, 2.0].map(Some));
        let told = |s: &Sessions, name: &str| addon_global_string(&s.addons().unwrap().list()[0], name);
        assert_eq!(told(&s, "before"), "0Envzone0/1 0zone0/1 0zone0/1 ");
        assert_eq!(told(&s, "heard"), "0Envzone0/1 0zone0/1 0zone0/1 0zone0/2 ");
        let first = read(&s, "id").unwrap();
        let kept = s.world_to_keep(None, &[]).unwrap();
        let (kept, _) = crate::save::WorldSave::decode(&kept.encode()).unwrap();

        let mut world = crate::world::tests::sample();
        let back = kept.restore(&mut world, None, None);
        let mut s = Sessions::new();
        s.set_world(world);
        s.set_addon_world(back.addon_world.unwrap());
        // Without addons a save keeps them for later.
        assert_eq!(s.world_to_keep(None, &[]).unwrap().addon_world.unwrap().zones.len(), 2);
        s.set_addon_savedata(Vec::new());
        s.set_playlists(&cfg, list());
        s.run_addons();
        assert_eq!(["is_new", "zones", "after", "early", "ways"].map(|n| read(&s, n)), [0.0, 2.0, 2.0, 1.0, 2.0].map(Some));
        assert_eq!(told(&s, "heard"), "");
        assert_eq!(read(&s, "id"), Some(first + 1.0));
    }

    /// What the original queues is told after all it calls at once, right
    /// before `onTick` (`sub_14052E1D0`), by where it comes from and not by
    /// the callback's name.
    #[test]
    fn what_the_original_queues_is_told_last() {
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        let script = b"heard = '' local function hear(what) heard = heard .. what .. ';' end\n\
            function onVehicleSpawn(id) hear('spawn ' .. id) end function onVehicleLoad(id) hear('load ' .. id) end\n\
            function onToggleMap() hear('map') end function onTick(ticks) hear('tick ' .. ticks) end";
        s.set_addons(&ServerConfig::default(), vec![("Order".into(), "missions/order".into(), script.to_vec())]);
        s.begin_tick(16, 16);
        s.addon_queue("onVehicleSpawn", vec![Arg::Int(5)]);
        s.addon_queue("onVehicleLoad", vec![Arg::Int(5)]);
        s.addon_event("onToggleMap", vec![Arg::Int(1), Arg::Bool(true)]);
        s.addon_event("onVehicleSpawn", vec![Arg::Int(6)]);
        s.run_addons();
        assert_eq!(global_text(&s, "heard").as_deref(), Some("map;spawn 6;spawn 5;load 5;tick 1;"));
    }

    /// `?reload_scripts`: the text read again from its folder, with the
    /// addon's `g_savedata` as it was before `onDestroy` and the zones there
    /// were. Of the callbacks waiting the old text hears what the original
    /// calls at once, the new one what it queues (`sub_14052E1D0`).
    #[test]
    fn the_scripts_are_read_again_from_their_folders() {
        let folder = std::env::temp_dir().join(format!("sw-reload-{}", std::process::id()));
        std::fs::create_dir_all(folder.join("one")).unwrap();
        let write = |text: &str| std::fs::write(folder.join("one/script.lua"), text).unwrap();
        write(
            "g_savedata = {n = 1} function onCreate(new) g_savedata.n = 7 server.spawnThisAddonLocation('a', matrix.translation(1, 0, 0)) end\n\
             function onToggleMap() g_savedata.map = 1 end function onVehicleLoad() g_savedata.map = 2 end function onDestroy() g_savedata.n = 9 end",
        );
        std::fs::write(
            folder.join("one/playlist.xml"),
            r#"<playlist name="One" file_store="4"><locations><locations><l id="1" name="a"><components><c component_type="0" id="2" name="here"/></components></l></locations></locations></playlist>"#,
        )
        .unwrap();
        let cfg = ServerConfig { playlists: vec!["one".into()], ..ServerConfig::default() };
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        assert_eq!(s.load_playlists(&cfg, &folder), 1);
        assert_eq!(s.addons.as_ref().unwrap().state.zones.len(), 1);
        write(
            "g_savedata = {n = 2} function onCreate(new) again = new and 0 or 1 n = g_savedata.n map = g_savedata.map end\n\
             function onToggleMap() late = 1 end function onVehicleLoad(id) loaded = id end",
        );
        s.addon_queue("onVehicleLoad", vec![Arg::Int(5)]);
        s.addon_event("onToggleMap", vec![Arg::Int(1), Arg::Bool(true)]);
        assert_eq!(s.reload_playlists(&cfg, &folder), 1);
        s.run_addons();
        let addon = &s.addons().unwrap().list()[0];
        assert_eq!(["again", "n", "map", "loaded", "late"].map(|n| addon.global_number(n)), [Some(1.0), Some(7.0), Some(1.0), Some(5.0), None]);
        assert_eq!(s.addons.as_ref().unwrap().state.zones.len(), 1);
        std::fs::remove_dir_all(&folder).unwrap();
    }

    /// The oil and the volcanoes of the world: what addons do to them is
    /// told to who joins later and is in the save.
    #[test]
    fn oil_and_volcanoes_are_the_worlds() {
        use sw_core::volcano::Volcano;
        let cfg = ServerConfig { admins: vec![42], ..ServerConfig::default() };
        let mut world = crate::world::tests::sample();
        let volcano = Volcano { tile: (3, 4), position: [3000.0, 90.0, 4000.0], capable: true, ..Volcano::default() };
        let blobs = [vec![0, 0], vec![0; 12], vec![0], Volcano::write_blob(&[volcano]), vec![], vec![]];
        crate::world::tests::add_recorded(&mut world, Event::LoadEnvState { blobs }.to_item().unwrap());
        for (x, y, name) in [(3, 4, "data/tiles/lava.xml"), (0, 1, "")] {
            crate::world::tests::add_recorded(&mut world, Event::InitTile { x, y, name: name.into(), flag: false }.to_item().unwrap());
        }
        let mut s = Sessions::new();
        s.set_world(world);
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let script = b"heard = 0 function onVolcano(at) heard = heard + at[13] end\n\
            ticks = 0 early = server.getVolcanos()['data/tiles/lava.xml'] and 1 or 0\n\
            function onTick() ticks = ticks + 1 local v = server.getVolcanos()['data/tiles/lava.xml']\n\
            if v then first = first or ticks x, tile = v.x, v.tile_z end end\n\
            server.setOilSpill(matrix.translation(20000, 0, 20000), 50) oil = server.getOilSpill(matrix.translation(20000, 0, 20000))\n\
            woke = server.spawnVolcano(matrix.translation(2500, 0, 2500)) and 1 or 0\n\
            function onCustomCommand() woke = server.spawnVolcano(matrix.translation(2500, 0, 2500)) and 1 or 0 end";
        s.set_addons(&cfg, vec![("Nature".into(), "missions/nature".into(), script.to_vec())]);
        // Its tile is not loaded: nobody is near.
        assert_eq!((global_number(&s, "woke"), s.volcanoes()[0].triggered), (0.0, false));
        s.tiles = None;
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?wake")]);
        assert_eq!(["oil", "woke", "heard"].map(|n| global_number(&s, n)), [50.0, 1.0, 2500.0]);
        let body: Vec<u8> = [3i32, 4].iter().flat_map(|v| v.to_le_bytes()).collect();
        assert!(items_to(&out, 1).contains(&PoolItem { type_id: 115, body }));
        assert!(s.volcanoes()[0].triggered);
        // They are listed from the second `onTick` on, as seen on 1.15.33.
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!(["early", "first", "x", "tile"].map(|n| global_number(&s, n)), [0.0, 2.0, 3000.0, 4.0]);
        // No script here hears of the oil: nothing waits for one.
        s.nature_step();
        assert!(s.addons.as_ref().unwrap().state.pending.len() == 0);
        // Who joins now is told of both as they are.
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        let out = tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        let items = items_to(&out, 2);
        let mut later = Sessions::new();
        let mut world = crate::world::tests::sample();
        for item in items.into_iter().filter(|i| matches!(i.type_id, 65 | 66)) {
            crate::world::tests::add_recorded(&mut world, item);
        }
        later.set_world(world);
        assert!(later.volcanoes()[0].triggered);
        assert!(later.oil_spill().at([20_000.0, 0.0, 20_000.0]) > 0.0);
        // And so is a world started from the save.
        let kept = s.world_to_keep(None, &[]).unwrap();
        let mut world = crate::world::tests::sample();
        kept.restore(&mut world, None, None);
        let mut later = Sessions::new();
        later.set_world(world);
        assert!(later.oil_spill().at([20_000.0, 0.0, 20_000.0]) > 0.0);
        // The menu's request 64 wakes one too; not for who may not.
        s.menu_locked = true;
        s.volcanoes[0].triggered = false;
        let place: Vec<u8> = [2500.0f64, 0.0, 2500.0].iter().flat_map(|v| v.to_le_bytes()).collect();
        let wake = |peer| requests(peer, vec![Request::Other { type_id: 64, body: place.clone() }]);
        tick(&mut s, &cfg, 2, 43, &[wake(2)]);
        assert!(!s.volcanoes()[0].triggered);
        tick(&mut s, &cfg, 1, 42, &[wake(1)]);
        assert!(s.volcanoes()[0].triggered);
        // The addons hear of it with the volcano's place, not the asked one.
        assert_eq!(global_number(&s, "heard"), 2500.0 + 3000.0);
        // Bob was told of the oil: cleared since, whoever joins next is told
        // that there is none.
        s.oil_spill_mut().clear();
        tick(&mut s, &cfg, 3, 44, &[named("carol")]);
        let out = tick(&mut s, &cfg, 3, 44, &[Message::SetLoaded]);
        let oil: Vec<PoolItem> = items_to(&out, 3).into_iter().filter(|i| i.type_id == 66).collect();
        assert_eq!(oil.len(), 1);
        assert!(oil[0].body[4..].iter().all(|b| *b == 0));
    }

    /// `server.save()` is `?save` (`sub_140515620`): the server's own save;
    /// with a name, that one too, an empty one being `autosave_server`; two
    /// words are none.
    #[test]
    fn a_script_asks_for_a_save() {
        let cfg = ServerConfig::default();
        for (call, asked) in [
            ("server.save()", Some(None)),
            ("server.save('other')", Some(Some("other"))),
            ("server.save('')", Some(Some("autosave_server"))),
            ("server.save('two words')", None),
        ] {
            let mut s = Sessions::new();
            s.set_world(crate::world::tests::sample());
            tick(&mut s, &cfg, 1, 42, &[named("alice")]);
            tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
            s.set_addons(&cfg, vec![("Saver".into(), "missions/saver".into(), format!("function onChatMessage() {call} end").into_bytes())]);
            tick(&mut s, &cfg, 1, 42, &[say(1, "now")]);
            assert_eq!(s.take_save_request(), asked.map(|name| name.map(str::to_owned)), "{call}");
        }
    }

    /// `server.spawnVehicleRope` between two records without bodies is told
    /// to everybody as it is; to a vehicle that is not, nothing happens.
    /// `server.setVehicleSeat` reaches the seat's inputs.
    #[test]
    fn a_script_hangs_ropes_and_moves_a_seats_controls() {
        let Some(rom) = std::env::var_os("SW_GAME_ROM").map(std::path::PathBuf::from) else {
            eprintln!("SW_GAME_ROM is not set: no seats");
            return;
        };
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s.catalog = Some(sw_core::definition::Catalog::new(rom.join("data/definitions")));
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let text = super::super::tests::built(&[("seat", 0, "", [0, 0, 0], "custom_name=\"Pilot\"")], &[]);
        let spawn = |s: &mut Sessions, x: f64| {
            let definitions = crate::vehicle::Definition::cut(&text, s.catalog.as_mut()).unwrap();
            s.spawn_vehicles("seats", definitions, Transform { pos: [x, 5.0, 0.0], rot: [0.0, 0.0, 0.0, 1.0] }).unwrap()[0]
        };
        let (a, b) = (spawn(&mut s, 0.0), spawn(&mut s, 5.0));
        s.streamer.pass_next_tick();
        for _ in 0..3 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        let script = format!(
            "function onCustomCommand() server.spawnVehicleRope({a}, 0, 0, 0, {b}, 1, 0, 0, 12, 3) server.spawnVehicleRope({a}, 0, 0, 0, 999, 0, 0, 0, 12, 3)\n\
             server.setVehicleSeat({a}, 'Pilot', 0.25, 0.5, -0.75, 2, true, false, false, false, false, false, true) end"
        );
        s.set_addons(&cfg, vec![("Ropes".into(), "missions/ropes".into(), script.into_bytes())]);
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?hang")]);
        assert!(s.addons().unwrap().list()[0].first_errors().is_empty(), "{:?}", s.addons().unwrap().list()[0].first_errors());
        let rope = Event::CreateRope { vehicle_a: a, body_a: 0, voxel_a: [0, 0, 0], vehicle_b: b, body_b: 0, voxel_b: [1, 0, 0], kind: 3, flags: [false; 4] };
        let ropes: Vec<PoolItem> = items_to(&out, 1).into_iter().filter(|i| i.type_id == 184).collect();
        assert_eq!(ropes, [rope.to_item().unwrap()]);
        let vehicle = s.world().unwrap().spawned().iter().find(|v| v.id == a).unwrap();
        let logic = vehicle.logic.as_ref().unwrap();
        let seat = logic.seat_at(0, [0, 0, 0]).unwrap();
        assert_eq!(logic.drive().seats[seat as usize].state.input.axis_input[..4], [0.5, 0.25, -0.75, 1.0]);
    }
}
