//! The smaller classes whose state was laid out but that did nothing
//! (`reference/notes/misc_classes.md`): what each one's tick does on the
//! server, read in the original (`server64.exe` v1.15.26).
//!
//! Worked out here: the heater (39, `sub_1403005D0`), the sign (28,
//! `sub_140312340`), the tool (58, `sub_14035F210`), the handle (22,
//! `sub_1402E2A90`, held by the characters of request 16; hands also take
//! connectors and Mag-Alls, [`Hold`]). The sonar (57) is [`super::sonar`]'s.
//! The fish finder (62, `sub_14036A530`) and the lobster pot (63,
//! `sub_14036BF20`) ask the world's fish ([`crate::fish`]).
//! The Mag-All (27, `sub_1402F0C90`) and the custom doors' controller (30,
//! `sub_1402E96E0`) are worked out here with the world's side in
//! `sw-server` (`physics::magall`, `physics::welds`). Other classes here
//! need the world (ski's own body, train's rails). The data logger has no
//! tick (vt+848/+856/+864 are `sub_1400C5150`).
//!
//! Class 57 reads its own component damage. Other misc classes' damage
//! behavior is only implemented where noted below.

use crate::hash::HashMap;

use super::{COMPOSITE, NUMBER, ON_OFF};
use crate::chip::Composite;
use crate::definition::ComponentDefinition;
use crate::drive::power::{self, Grid};
use crate::drive::{BodyFrame, Mount};
use crate::logic::sensor::{Hit, Sensing};
use crate::logic::sonar::Sonar;

pub const CLASS_HANDLE: u32 = 22;
pub const CLASS_MAGALL: u32 = 27;
pub const CLASS_SIGN: u32 = 28;
pub const CLASS_DOOR_CUSTOM: u32 = 30;
pub const CLASS_TRAIN: u32 = 36;
pub const CLASS_HEATER: u32 = 39;
/// The ski is a moving part (`super::moving`, `crate::drive::ski`).
pub const CLASS_SKI: u32 = crate::drive::ski::CLASS_SKI;
pub const CLASS_SONAR: u32 = 57;
pub const CLASS_TOOL: u32 = 58;
pub const CLASS_DATA_LOGGER: u32 = 61;
pub const CLASS_FISH_FINDER: u32 = 62;
pub const CLASS_LOBSTER_POT: u32 = 63;
pub const CLASS_OIL_RIG: u32 = 59;
/// The oil rig's drill driver (`oil_component_type` 3).
const OIL_DRIVER: u32 = 3;
const OIL_WELL_HEAD: u32 = 5;
const OIL_SWIVEL: u32 = 4;

/// A sign of this flag (`sign_na`) has no slot and no state but its
/// damage (`sub_140310D00`).
const SIGN_UNLIT: u64 = 0x400000;

/// What a heater, a sign and a tool ask of their electric slot each tick
/// they are on (`sub_140203BB0` at 0x14030068F, 0x14031236E, 0x14035F6FD).
pub const HEATER_DRAW: f32 = 0.001;
pub const SIGN_DRAW: f32 = 0.0001;
pub const TOOL_DRAW: f32 = 0.5;
/// Mag-All search draw in sub_1402F0C90, prior to overlap scanning.
pub const MAGALL_DRAW: f32 = 0.000_099_999_997;
/// How fast a heater warms up and cools down, a tick (0x1403006B8).
const HEATER_UP: f32 = 0.003_333_333_4;
const HEATER_DOWN: f32 = -0.000_833_333_35;
/// How warm it has to be to warm what is around it (0x140354490).
const HEATER_WARM: f32 = 0.009_999_999_8;
/// The ticks a tool of `tool_type` 0 waits after it acted (0x14035F743).
const TOOL_COOLDOWN: u32 = 60;
/// The power a fish finder needs (`>= 0.0099999998`, 0x14036A603) and
/// what it then draws: `def+11388 * 0.0099999998 / 1000`.
const FINDER_LEVEL: f32 = 0.009_999_999_8;
/// How many ticks apart a fish finder looks (`+616`, set to 60 by its
/// constructor `sub_14036A180`; `+620`, the countdown, starts at 1).
const FINDER_INTERVAL: u32 = 60;
/// A lobster pot's period (`+688`, 14400 ticks) and how long it is open
/// before it lets a catch go (`+692`, 30), from its constructor
/// `sub_14036B030`.
const POT_PERIOD: u32 = 14_400;
const POT_RELEASE: u32 = 30;
/// How far below a lobster pot it looks for the floor (`- 5.0`), and how
/// deep it must be (`+ 10.0`) to catch.
const POT_PROBE: f64 = 5.0;
const POT_DEPTH: f64 = 10.0;
/// How far above its origin a released catch starts, along the pot's up
/// axis (`* 0.625`).
const POT_EXIT: f32 = 0.625;

/// The slots of a class of this module, in the order its nodes are bound
/// (`classes.in`); `None` for a class that is none of them, and for a
/// sign without any.
pub fn slots(class: u32, flags: u64) -> Option<&'static [(bool, u32)]> {
    Some(match class {
        CLASS_HANDLE => &[(true, ON_OFF)],
        CLASS_MAGALL => &[(false, ON_OFF), (true, ON_OFF), (true, NUMBER)],
        CLASS_SIGN if flags & SIGN_UNLIT == 0 => &[(false, ON_OFF)],
        CLASS_DOOR_CUSTOM => &[(false, ON_OFF), (true, ON_OFF)],
        // `input_float`, `output_bool`, `input_bool`.
        CLASS_TRAIN => &[(false, NUMBER), (true, ON_OFF), (false, ON_OFF)],
        CLASS_HEATER => &[(false, ON_OFF)],
        CLASS_SONAR => &[(false, ON_OFF), (false, ON_OFF), (true, COMPOSITE), (true, COMPOSITE)],
        CLASS_TOOL => &[(false, ON_OFF), (false, NUMBER)],
        CLASS_DATA_LOGGER => &[(false, ON_OFF), (false, NUMBER)],
        CLASS_FISH_FINDER => &[(false, ON_OFF), (true, COMPOSITE)],
        CLASS_LOBSTER_POT => &[(false, ON_OFF), (true, NUMBER)],
        // `sub_1403602E0`: on/off in 0, 1; out 0, 1; number in 0; out 0, 1
        // (the fluid and torque slots are not logic).
        CLASS_OIL_RIG => &[(false, ON_OFF), (false, ON_OFF), (true, ON_OFF), (true, ON_OFF), (false, NUMBER), (true, NUMBER), (true, NUMBER)],
        _ => return None,
    })
}

/// Where in a class's state (after the four bytes of `damage`, counted
/// from the state's start) each of its slots is, in the order of
/// [`slots`]; where its first electric slot is; and how long the state
/// is (`vehicle_state_layout.md` 3.3 and 12.1).
fn layout(class: u32) -> (&'static [usize], Option<usize>, usize) {
    match class {
        CLASS_HANDLE => (&[4], None, 9),
        CLASS_MAGALL => (&[4, 9, 14], Some(22), 39),
        CLASS_SIGN => (&[4], Some(9), 26),
        CLASS_DOOR_CUSTOM => (&[4, 9], None, 14),
        // The torque slot (4..28) first.
        CLASS_TRAIN => (&[28, 36, 41], Some(46), 66),
        CLASS_HEATER => (&[4], Some(9), 34),
        CLASS_SONAR => (&[4, 9, 30, 166], Some(14), 302),
        CLASS_TOOL => (&[4, 9], Some(17), 33),
        CLASS_DATA_LOGGER => (&[4, 9], None, 17),
        CLASS_FISH_FINDER => (&[4, 25], Some(9), 161),
        // `last_active_tick`, `current_tick` first.
        CLASS_LOBSTER_POT => (&[12, 17], None, 121),
        _ => (&[], None, 0),
    }
}

/// What a part of this module does each tick.
#[derive(Debug, Clone, PartialEq)]
pub enum Work {
    /// Its slots only.
    Slots,
    /// `heat_factor` (+448) and `value_bool` (+328).
    Heater { heat_factor: f32, value_bool: bool },
    /// `value_bool` (+328).
    Sign { value_bool: bool },
    /// `tool_type` (def+11424 [I]), the ticks it waits (+536) and whether
    /// it acted this tick (its record's byte +96); what the world's pass
    /// over the records (`sub_1405E7B70`) keeps in the record: the byte
    /// it last saw (+97) and the component it holds pressed (+0, with the
    /// point of the press at +8).
    Tool { tool_type: u32, cooldown: u32, active: bool, seen: bool, held: Option<ToolHeld> },
    /// Class 27 (`sub_1402F0C90`): see [`Magall`].
    Magall(Magall),
    /// The sonar ([`super::sonar`]).
    Sonar(Box<Sonar>),
    /// Class 30: the custom frame's door object a controller was given
    /// (`+328`, by its place in [`Parts::seals`]), if any.
    DoorController { seal: Option<u32> },
    /// The characters' hands on it (ring +328, count +344): the peer of
    /// each, and whether it is the first hand (`ch+8568`) or the second
    /// (`ch+8576`).
    Handle { holders: Vec<(u16, bool)> },
    /// A train wheel assembly (class 36): its place in the logic's
    /// [`super::rail_wheels::RailWheels`], which ticks it.
    Train { wheel: u32 },
    /// Class 62: the ticks to its next look (`+620`, saved as
    /// `current_tick`), the period (`+616`), its range (`def+11388`) and
    /// whether this tick's step looks ([`Parts::tick_fishing`]).
    FishFinder { countdown: u32, interval: u32, range: f32, looks: bool },
    /// Class 63.
    LobsterPot(Box<Pot>),
    /// Class 59: its `oil_component_type`, `rps` (`+796`), torque slot
    /// (`+648`, an index into the drive's net), and what the world's pass
    /// over the drill rods keeps of it ([`Rig`]).
    OilRig { kind: u32, rps: f32, torque: u32, rig: Box<Rig> },
}

/// What an oil rig's part (class 59) has to do with the world's drill rods
/// (`sw-server`'s pass, the rod parts of `sub_1403623D0` and
/// `sub_140365460`): what of its definition and settings the pass needs,
/// and what it found, which the part's tick puts on its outputs and its
/// state carries.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Rig {
    /// `magnet_offset` (`def+3664`, voxels), `connector_up` (`def+3692`)
    /// and the definition's flags (`def+64`).
    pub magnet: [f32; 3],
    pub up: [f32; 3],
    pub flags: u64,
    /// A storage's `spawn_rod` (`+816`).
    pub spawn_rod: bool,
    /// `+416`: it holds a rod (a well head: it is anchored); `+472`: a
    /// connector's rod lines up with another; `+560` and `+616`: a well
    /// head's depth below the rod's end and its bore.
    pub held: bool,
    pub aligned: bool,
    pub depth: f32,
    pub bore: f32,
    /// `+792`: a clamp's slider's place it is driven to (the state's
    /// `slider_pos`).
    pub slider: f32,
    /// A well head's `+817` and the transform it was anchored at (`+824`).
    pub anchored: bool,
    pub anchor: [f64; 16],
    /// Its two volumes (`+976`, `+1052`; 200 each for a well head, 20 for
    /// the others, `sub_1403602E0`): a well head's slurry (amounts 8 and 9)
    /// and the oil it draws (amount 5).
    pub volumes: [crate::steam::Volume; 2],
    /// Its two fluid connections (`+1128`, `+1184`) in the vehicle's
    /// fluid networks.
    pub pipes: [u32; 2],
    /// A swivel's well head on the same rod, on this vehicle (the rod's
    /// `+96` / `+104`), which the world's pass finds.
    pub partner: Option<u32>,
    /// The two volumes of a swivel's well head on another vehicle, which
    /// the world's pass lends it for the vehicle's tick.
    pub lent: Option<Box<[crate::steam::Volume; 2]>>,
    /// The pump jack coupled to a swivel (its coupling's `+744`), by its
    /// place in [`crate::drive::train::Train::jacks`].
    pub jack: Option<u32>,
}

/// The component a tool holds pressed (`record+0`): the vehicle's id, the
/// body's place in it and the component's `vp`, as the request names it,
/// and the point of the press in the component (`record+8`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToolHeld {
    pub vehicle: u32,
    pub body: u32,
    pub voxel: [i32; 3],
    pub point: [f32; 3],
}

/// A tool's record as the world's pass reads it ([`Parts::tools`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToolRecord {
    /// Its place in [`Parts::list`].
    pub index: u32,
    pub tool_type: u32,
    pub body: u32,
    pub voxel: [i32; 3],
    /// Its ray in its body's grid, metres: from 0.25 m off its origin
    /// along the definition's up axis (mirrored), 0.75 m long
    /// (`sub_14035F210`, 0x14035F5B6..0x14035F6C6).
    pub start: [f32; 3],
    pub end: [f32; 3],
    pub active: bool,
    pub seen: bool,
    pub held: Option<ToolHeld>,
}

/// A lobster pot's own state (`sub_14036B030`).
#[derive(Debug, Clone, PartialEq)]
pub struct Pot {
    /// Whether its state was taken from its vehicle's ([`Parts::seed`]).
    pub seeded: bool,
    /// `+684` `last_active_tick`: the clock (`CL+4`) of its last tick, -1
    /// before the first.
    pub last: u32,
    /// `+700` `current_tick`: the ticks counted since it last caught or let
    /// go.
    pub ticks: u32,
    /// `+416`: how many of each kind it holds; kinds 43..66 are the
    /// state's `c_bc` .. `c_st`.
    pub counts: [i32; crate::fish::KINDS],
    /// `+720`: whether its last period caught.
    pub catching: bool,
    /// `def+11452`.
    pub capacity: i32,
}

impl Pot {
    /// `sub_14036D620`.
    pub fn held(&self) -> i32 {
        self.counts.iter().fold(0i32, |a, c| a.wrapping_add(*c))
    }

    /// The kind held fewest of, first on a tie (`< 99999`), as the pot's
    /// tick and the hand's apply (`sub_140605680`) choose it.
    pub fn scarcest(&self) -> Option<usize> {
        let mut best = (99_999, None);
        for (kind, &n) in self.counts.iter().enumerate() {
            if n > 0 && n < best.0 {
                best = (n, Some(kind));
            }
        }
        best.1
    }
}

/// What a lobster pot did that the world has to carry out.
#[derive(Debug, Clone, PartialEq)]
pub enum Catch {
    /// It caught a fish of `kind`: event 194 `generate_fish` to every peer
    /// but the host (vehicle, the body, the component's voxel, the kind).
    Caught { body: u32, voxel: [i32; 3], kind: u32 },
    /// It let a fish of `kind` go at `at`, headed along `heading`: the
    /// request `spawn_fish` (39) it puts to the server (`a23+832`), which
    /// becomes event 104 to everybody and a fish of the host's.
    Released { kind: u32, at: [f64; 3], heading: [f32; 3] },
}

/// What a fish finder reads of a fish at `fish` (0x14036A8A0..0x14036AA6E):
/// the fish in the component's own frame (the inverse, `sub_1400CBE20`, of
/// the body's transform times the component's: its rotation times its
/// mirror, `sub_1400CDAE0`), then `x` and `z` give the bearing (`acos(z /
/// d) / 2 pi`, negative for `x < 0`) and the distance `d`, `-y` the depth.
fn finder_reading(frame: &BodyFrame, mount: &Mount, at: [f64; 3], fish: [f64; 3]) -> [f32; 3] {
    let d = [fish[0] - at[0], fish[1] - at[1], fish[2] - at[2]];
    let b: [f64; 3] = std::array::from_fn(|i| {
        let a = frame.axes[i];
        f64::from(a[0]) * d[0] + f64::from(a[1]) * d[1] + f64::from(a[2]) * d[2]
    });
    let (r, s) = (&mount.rotation, mount.signs());
    let c: [f32; 3] = std::array::from_fn(|j| {
        (f64::from(s[j]) * (f64::from(r[3 * j]) * b[0] + f64::from(r[3 * j + 1]) * b[1] + f64::from(r[3 * j + 2]) * b[2])) as f32
    });
    let (x, y, z) = (c[0], c[1], c[2]);
    let squared = ((x * x) + 0.0) + (z * z);
    let distance = squared.sqrt();
    let (nx, n0, nz) = if distance <= 0.0 { (1.0, 0.0, 0.0) } else { (x / distance, 0.0 / distance, z / distance) };
    let k = n0 * 0.0;
    let mut bearing = (((nx * 0.0) + k) + nz).max(-1.0).min(1.0).acos() / 6.283_185_5;
    if ((nx + k) + (nz * 0.0)) < 0.0 {
        bearing *= -1.0;
    }
    [bearing, distance, -y]
}

/// The turn a lobster pot gives the fish it lets go (0x14036C6F0..):
/// three angles in `[-pi, pi]` drawn from `rand`, handed to
/// `sub_1400C9F60` the other way round.
fn released_turn() -> [f32; 9] {
    let angle = || ((crate::fish::crt_rand() & 0x7FFF) as f32 / 32767.0) * 6.283_185_5 - std::f32::consts::PI;
    let (first, second, third) = (angle(), angle(), angle());
    crate::fish::euler(third, second, first)
}

/// Whether a class asks the world in its tick and so needs its mount.
fn needs_mount(class: u32) -> bool {
    matches!(class, CLASS_SONAR | CLASS_FISH_FINDER | CLASS_LOBSTER_POT | CLASS_OIL_RIG)
}

/// The identity transform, rows.
const IDENTITY4: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// The names of the oil rig's logic slots in the class table, in the
/// order of [`slots`].
const OIL_SLOTS: [&str; 7] = ["input_on_off", "input_on_off_2", "output_on_off", "output_on_off_2", "input_float", "output_float", "output_float_2"];

/// How long a class's state is, damage included, by the class table.
fn state_len(class: u32) -> usize {
    crate::classes::state_fields(class).map_or(0, |fields| 4 + fields.iter().map(|f| f.kind.size()).sum::<usize>())
}

/// Where a field of a class's state is, counted from the state's start
/// (after the four bytes of `damage`), by the class table (`classes.in`).
pub(crate) fn field_at(class: u32, name: &str) -> Option<usize> {
    let mut at = 4;
    for field in crate::classes::state_fields(class)? {
        if field.name == name {
            return Some(at);
        }
        at += field.kind.size();
    }
    None
}

/// A Mag-All (class 27) as its tick `sub_1402F0C90` keeps it; the world
/// (`sw-server` `physics::magall`) holds its ghost (`+624`) and ball
/// socket (`+632`), tells it before the tick what the ghost overlaps and
/// what the socket last applied, and does after the tick what it asks.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Magall {
    /// `+913`: the input while undamaged.
    pub is_attracting: bool,
    /// `+916`: ticks before it may take hold again.
    pub cooldown: u32,
    /// `+632 != 0`: it holds something; `+912`: what clients were last
    /// told of that (event 133).
    pub attached: bool,
    pub told: bool,
    /// `+520`: `|c+80|`, the socket's applied impulse as last read.
    pub force: f32,
    /// The face point's offset from the component's voxel in the grid,
    /// metres: `0.25 * R * magnet_offset` (`def+3664`), summed in the
    /// original's order, without the mirror.
    pub face: [f32; 3],
    pub voxel: [i32; 3],
    /// The body of the vehicle's document it is on.
    pub body: u32,
    /// From the world before the tick: whether the ghost overlaps
    /// something it can take hold of (static, or a vehicle's body), and
    /// the socket's applied impulse (`c+80`, written after every step by
    /// `sub_1400F44D0`).
    pub can_hold: bool,
    pub impulse: f32,
    /// For the world after the tick: take hold of what the ghost
    /// overlapped (`Some(true)`, `event_create_constraint_ball_socket`) or
    /// let go (`Some(false)`, `sub_1402F1670`); and event 133 to send
    /// (attached, `(int) +520`).
    pub request: Option<bool>,
    pub announce: Option<(bool, i32)>,
}

/// The cooldown after the socket gave way (0x1402F1046).
pub const MAGALL_COOLDOWN: u32 = 30;
/// The impulse a Mag-All holds against, times its power (0x1402F1034).
pub const MAGALL_HOLD: f32 = 200.0;

/// A part of this module.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    pub class: u32,
    /// Its slots' places in the logic's lists of values, in the order of
    /// [`slots`].
    pub places: Vec<u32>,
    /// Its first electric slot ([`power::NONE`] for none).
    pub electric: u32,
    pub work: Work,
    /// Heater +440: serialized damage flicker counter. Its +444 phase is
    /// derived from the component voxel at bind, not from random state.
    damage_counter: u32,
    flicker_phase: u32,
    /// Cv linked through the heater's vt+456 accessor, or NONE.
    compartment: u32,
    /// The component's grid mount, needed by those that look into the world.
    pub mount: Option<Mount>,
    /// The body it is on and its voxel (`+24..+32`).
    pub body: u32,
    pub voxel: [i32; 3],
}

/// What a hand can take: a component whose `vt+160` is not the common
/// `sub_1400C5160` (`return 0`) but `sub_1400C5170` (`return this`), so
/// that `sub_1405F63D0` (0x1405F65D3) hands it to `sub_14044CBC0` /
/// `sub_14044CD90`. Three classes have it: the handle (22, vtable
/// 0x14099EE78), the connector (17, 0x14093C300: 0x14093C3A0) and the
/// Mag-All (27, 0x14098AAC8: 0x14098AB68). Only the handle's tick reads
/// the hands it has (`sub_1402E2A90`); the connector's (`sub_1402E6C20`)
/// and the Mag-All's (`sub_1402F0C90`) do not, so taking one of those
/// only makes the hand let go of what it held before.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Hold {
    /// A handle, by its index in [`Parts::list`].
    Handle(u32),
    /// A connector, by its index in the logic's connectors.
    Connector(u32),
    Magall,
}

/// The parts of this module of one vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Parts {
    pub list: Vec<Part>,
    /// What a hand can take, by the cells of the components, body by body.
    holds: HashMap<(u32, [i32; 3]), Hold>,
    /// The custom frames' door objects of the vehicle's hull
    /// (`crate::custom_door`), which their controllers drive and the host
    /// welds.
    pub seals: Vec<crate::custom_door::Seal>,
    /// What the lobster pots did this tick, for the world.
    pub catches: Vec<Catch>,
    /// The lobster pots by the cells of their components, body by body
    /// (what event 193 points at, `sub_1403BB080`).
    pots: HashMap<(u32, [i32; 3]), u32>,
}

impl Parts {
    /// Takes a component in; its index in [`Parts::list`].
    pub fn add(&mut self, definition: &ComponentDefinition, body: u32, voxel: [i32; 3], cells: impl Iterator<Item = [i32; 3]>, places: &[u32], electric: u32) -> u32 {
        let index = self.list.len() as u32;
        let cells: Vec<[i32; 3]> = cells.collect();
        if definition.class == CLASS_LOBSTER_POT {
            for &cell in &cells {
                self.pots.entry((body, cell)).or_insert(index);
            }
        }
        let cells = cells.into_iter();
        let work = match definition.class {
            CLASS_HEATER => Work::Heater { heat_factor: 0.0, value_bool: false },
            CLASS_SIGN => Work::Sign { value_bool: false },
            CLASS_TOOL => Work::Tool { tool_type: definition.tool_type, cooldown: 0, active: false, seen: false, held: None },
            CLASS_SONAR => Work::Sonar(Box::new(Sonar::new(definition.radar_range))),
            CLASS_HANDLE => {
                self.hold(body, cells, Hold::Handle(index));
                Work::Handle { holders: Vec::new() }
            }
            CLASS_DOOR_CUSTOM => Work::DoorController { seal: None },
            CLASS_MAGALL => {
                self.hold(body, cells, Hold::Magall);
                Work::Magall(Magall { body, ..Magall::default() })
            }
            CLASS_OIL_RIG => Work::OilRig {
                kind: definition.oil_component_type,
                rps: 0.0,
                torque: u32::MAX,
                rig: Box::new(Rig {
                    magnet: definition.connector.magnet_offset,
                    up: definition.connector.up,
                    flags: definition.flags,
                    spawn_rod: true,
                    anchor: IDENTITY4,
                    volumes: [crate::steam::Volume::empty(if definition.oil_component_type == OIL_WELL_HEAD { 200.0 } else { 20.0 }); 2],
                    pipes: [u32::MAX; 2],
                    ..Rig::default()
                }),
            },
            CLASS_FISH_FINDER => Work::FishFinder { countdown: 1, interval: FINDER_INTERVAL, range: definition.radar_range, looks: false },
            CLASS_LOBSTER_POT => Work::LobsterPot(Box::new(Pot {
                seeded: false,
                last: u32::MAX,
                ticks: 1,
                counts: [0; crate::fish::KINDS],
                catching: false,
                capacity: definition.max_item_capacity,
            })),
            _ => Work::Slots,
        };
        // sub_1402FFE50: the heater's deterministic damage phase. The
        // original keeps the sum as u32 before its unsigned remainder.
        let phase_sum = (7i32.wrapping_mul(voxel[0]))
            .wrapping_add(11i32.wrapping_mul(voxel[1]))
            .wrapping_add(13i32.wrapping_mul(voxel[2]))
            .wrapping_add(31744);
        self.list.push(Part {
            class: definition.class,
            places: places.to_vec(),
            electric,
            work,
            damage_counter: 0,
            flicker_phase: (phase_sum as u32) % 30,
            compartment: u32::MAX,
            mount: None,
            body,
            voxel,
        });
        index
    }

    /// Attach a heater to the compartment found by the hull generator.
    pub fn bind_heater(&mut self, index: u32, compartment: u32) {
        if let Some(part) = self.list.get_mut(index as usize).filter(|part| part.class == CLASS_HEATER) {
            part.compartment = compartment;
        }
    }

    /// Gives a Mag-All where its face is: the voxel of its component, its
    /// rotation (rows the axes, `comp+48`) and `magnet_offset`.
    pub fn set_magall_face(&mut self, index: u32, voxel: [i32; 3], rotation: [i32; 9], offset: [f32; 3]) {
        if let Some(Work::Magall(m)) = self.list.get_mut(index as usize).map(|p| &mut p.work) {
            let r = rotation.map(|v| v as f32);
            // `((o.x r0 + o.y r3) + o.z r6) * 0.25` (0x1402F0CF4..).
            m.face = [0, 1, 2].map(|i| (offset[0] * r[i] + offset[1] * r[3 + i] + offset[2] * r[6 + i]) * 0.25);
            m.voxel = voxel;
        }
    }

    /// The Mag-Alls, by their place in [`Parts::list`].
    pub fn magalls(&self) -> impl Iterator<Item = (u32, &Magall)> + '_ {
        self.list.iter().enumerate().filter_map(|(i, p)| match &p.work {
            Work::Magall(m) => Some((i as u32, m)),
            _ => None,
        })
    }

    /// A Mag-All, for the world to tell or ask.
    pub fn magall_mut(&mut self, index: u32) -> Option<&mut Magall> {
        match self.list.get_mut(index as usize).map(|p| &mut p.work) {
            Some(Work::Magall(m)) => Some(m),
            _ => None,
        }
    }

    /// Takes in the custom frames' door objects and gives each to its
    /// controller (`part_of` finds the misc part of a body's component).
    pub fn bind_seals(&mut self, seals: &[crate::custom_door::Seal], part_of: impl Fn(u32, u32) -> Option<u32>) {
        self.seals = seals.to_vec();
        for (index, seal) in seals.iter().enumerate() {
            let Some(controller) = seal.controller else { continue };
            if let Some(part) = part_of(seal.body, controller).and_then(|p| self.list.get_mut(p as usize)) {
                if let Work::DoorController { seal } = &mut part.work {
                    *seal = Some(index as u32);
                }
            }
        }
    }

    /// The heater's linked compartment and its post-tick heat factor.
    pub fn heater_heat(&self, index: u32) -> Option<(u32, f32)> {
        let part = self.list.get(index as usize)?;
        let Work::Heater { heat_factor, .. } = &part.work else { return None };
        (part.compartment != u32::MAX).then_some((part.compartment, *heat_factor))
    }

    /// The heaters that are warm: body, voxel, compartment (`u32::MAX` for
    /// none), and how warm.
    pub fn warm(&self) -> impl Iterator<Item = (u32, [i32; 3], u32, f32)> + '_ {
        self.list.iter().filter_map(|part| match part.work {
            Work::Heater { heat_factor, .. } if heat_factor > HEATER_WARM => Some((part.body, part.voxel, part.compartment, heat_factor)),
            _ => None,
        })
    }

    /// Gives a sonar, a fish finder or a lobster pot the grid pose of its
    /// component.
    pub fn set_mount(&mut self, index: u32, mount: Mount) {
        if let Some(part) = self.list.get_mut(index as usize).filter(|part| needs_mount(part.class) || part.class == CLASS_TOOL) {
            part.mount = Some(mount);
        }
    }

    /// The tools' records, in the order of the list (`sub_14035F210` adds
    /// each to the world's list at its first tick, in the order the parts
    /// tick).
    pub fn tools(&self) -> Vec<ToolRecord> {
        let mut out = Vec::new();
        for (index, part) in self.list.iter().enumerate() {
            let Work::Tool { tool_type, active, seen, held, .. } = &part.work else { continue };
            let Some(mount) = part.mount.as_ref() else { continue };
            // The definition's y axis, mirrored by bit 1 of its `t`
            // (0x14035F4F7..0x14035F52A), turned by `r`.
            let y = if mount.mirror & 2 != 0 { -1.0 } else { 1.0 };
            let d = mount.turn([0.0, y, 0.0]);
            let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            let d = if length > 0.0 { d.map(|v| v / length) } else { [1.0, 0.0, 0.0] };
            let origin = part.voxel.map(|v| v as f32 * crate::definition::VOXEL);
            let start = [0, 1, 2].map(|i| d[i] * 0.25 + origin[i]);
            let end = [0, 1, 2].map(|i| start[i] + d[i] * 0.75);
            out.push(ToolRecord { index: index as u32, tool_type: *tool_type, body: part.body, voxel: part.voxel, start, end, active: *active, seen: *seen, held: *held });
        }
        out
    }

    /// What the world's pass leaves in a tool's record.
    pub fn set_tool(&mut self, index: u32, seen: bool, held: Option<ToolHeld>) {
        if let Some(Part { work: Work::Tool { seen: s, held: h, .. }, .. }) = self.list.get_mut(index as usize) {
            *s = seen;
            *h = held;
        }
    }

    /// Whether any of them looks into the world in its tick (sonars, fish
    /// finders, lobster pots): the vehicle's frame has to be worked out
    /// every tick.
    pub fn looks(&self) -> bool {
        self.list.iter().any(|p| needs_mount(p.class))
    }

    /// Whether any of them draws electricity now, or is still on its
    /// way: the vehicle's electricity then has to be worked out
    /// ([`super::Logic::drive_due`]).
    pub fn due(&self, bools: &[bool]) -> bool {
        self.list.iter().any(|p| match &p.work {
            Work::Heater { heat_factor, .. } => bools[p.places[0] as usize] || *heat_factor > 0.0,
            Work::Sign { .. } | Work::Tool { .. } | Work::Sonar(_) | Work::FishFinder { .. } => bools[p.places[0] as usize],
            Work::Magall(m) => bools[p.places[0] as usize] || m.attached || m.told || m.cooldown > 0 || m.is_attracting,
            Work::DoorController { seal: Some(s) } => {
                let seal = &self.seals[*s as usize];
                bools[p.places[0] as usize] != seal.input || bools[p.places[1] as usize] == seal.open
            }
            _ => false,
        })
    }

    /// One part's tick, in the order of the vehicle's parts. Whether what
    /// it gives, or what of it the state carries, changed: the original
    /// writes `value_bool` and `heat_factor` every tick and serializes
    /// them, so a change of either has to reach the state.
    pub fn tick(&mut self, index: u32, bools: &mut [bool], power: &mut Grid, damage: u32) -> bool {
        self.tick_inner(index, bools, power, damage, None)
    }

    /// The vehicle tick, which also gives sonar the output composites it
    /// must clear on an invalid step-B path.
    pub fn tick_with_composites(
        &mut self,
        index: u32,
        bools: &mut [bool],
        power: &mut Grid,
        damage: u32,
        composites: &mut [Composite],
    ) -> bool {
        self.tick_inner(index, bools, power, damage, Some(composites))
    }

    fn tick_inner(
        &mut self,
        index: u32,
        bools: &mut [bool],
        power: &mut Grid,
        damage: u32,
        mut composites: Option<&mut [Composite]>,
    ) -> bool {
        let p = &mut self.list[index as usize];
        match &mut p.work {
            Work::Slots | Work::DoorController { seal: None } => false,
            // `sub_1402E96E0`: with a door object (and `custom_door_type`
            // 4, which only a controller is given one as): its input is
            // the weld's (`D+123`), its output whether the panel sits shut
            // (`D+122 == 0`).
            Work::DoorController { seal: Some(s) } => {
                let out = p.places[1] as usize;
                let before = bools[out];
                bools[out] = self.seals[*s as usize].control(bools[p.places[0] as usize]);
                before != bools[out]
            }
            // sub_1403005D0: damage 1 advances +440 and flickers by the
            // deterministic +444 phase; damage above 1 forces the switch
            // off. The counter persists across undamaged ticks and is sent
            // in the state after value_bool.
            Work::Heater { heat_factor, value_bool } => {
                let before = (*heat_factor, *value_bool, p.damage_counter);
                let mut flicker_off = false;
                if damage == 1 {
                    p.damage_counter = p.damage_counter.wrapping_add(1);
                    let phase = p.flicker_phase;
                    flicker_off = p.damage_counter > phase + 5;
                    let cycle = phase + 4 * (phase % 5 + 2) + phase % 5 + 2;
                    if p.damage_counter > cycle {
                        p.damage_counter = 0;
                    }
                }
                let on = damage <= 1 && !flicker_off && bools[p.places[0] as usize];
                *value_bool = on;
                let target = if on { power.consume(p.electric, HEATER_DRAW) } else { 0.0 };
                *heat_factor = (*heat_factor + (target - *heat_factor).clamp(HEATER_DOWN, HEATER_UP)).clamp(0.0, 1.0);
                before != (*heat_factor, *value_bool, p.damage_counter)
            }
            // `sub_1402F0C90` in its order. The ghost was moved with the
            // body by the world (0x1402F0E9B).
            Work::Magall(m) => {
                let before = m.is_attracting;
                m.is_attracting = damage == 0 && bools[p.places[0] as usize];
                m.request = None;
                m.announce = None;
                // Host: clients are told when the hold changed
                // (0x1402F0EB4..0x1402F0FCF), with the force as last read.
                if m.told != m.attached {
                    m.announce = Some((m.attached, m.force as i32));
                }
                m.told = m.attached;
                let output = p.places[1] as usize;
                if m.attached || !m.is_attracting || m.cooldown != 0 {
                    if m.attached && !m.is_attracting {
                        m.attached = false;
                        m.request = Some(false);
                        bools[output] = false;
                    }
                } else {
                    power.consume(p.electric, MAGALL_DRAW);
                    // The power test, then the ghost's overlaps: the first
                    // that is static or a vehicle's body gets the socket
                    // (0x1402F1103..0x1402F14A1), whose record starts at
                    // `+80 = 0`.
                    if power.level(p.electric) > 0.0 && m.can_hold {
                        m.attached = true;
                        m.request = Some(true);
                        m.impulse = 0.0;
                        bools[output] = true;
                    }
                }
                // What the socket applied; it gives way above `200 *
                // power` (0x1402F1000..0x1402F1046).
                if m.attached {
                    m.force = m.impulse.abs();
                    if m.force > power.level(p.electric) * MAGALL_HOLD {
                        m.attached = false;
                        m.request = Some(false);
                        bools[output] = false;
                        m.cooldown = MAGALL_COOLDOWN;
                    }
                } else {
                    m.force = 0.0;
                }
                m.cooldown = m.cooldown.saturating_sub(1);
                before != m.is_attracting || m.announce.is_some() || m.request.is_some()
            }
            // `sub_140312340`: lit with its input, whatever it was given;
            // damaged, it is dark (`sub_140366310` of v1.15.33).
            Work::Sign { value_bool } => {
                let before = *value_bool;
                *value_bool = damage == 0 && bools[p.places[0] as usize];
                if *value_bool {
                    power.consume(p.electric, SIGN_DRAW);
                }
                before != *value_bool
            }
            // `sub_14035F210`: on with its input when its slot had power
            // as of step A (or infinite batteries); then it draws and acts
            // once every 61 ticks (type 0) or every tick (type 1). Damaged,
            // it is off (`sub_1403B32D0` of v1.15.33).
            Work::Tool { tool_type, cooldown, active, .. } => {
                let on = damage == 0 && bools[p.places[0] as usize] && power.held_level(p.electric) != 0.0;
                *active = false;
                if on {
                    power.consume(p.electric, TOOL_DRAW);
                    if *cooldown > 0 {
                        *cooldown -= 1;
                    } else {
                        *active = true;
                        match tool_type {
                            0 => *cooldown = TOOL_COOLDOWN,
                            1 => *cooldown = 0,
                            _ => {}
                        }
                    }
                }
                false
            }
            // The beginning of `sub_140326670`: it works while undamaged,
            // switched on and powered, and then draws; else both its
            // composites are zero. The rest is
            // [`Parts::tick_sonar_outputs`]'s.
            Work::Sonar(sonar) => {
                let before = sonar.active;
                let on = damage == 0 && bools[p.places[0] as usize] && !(power.level(p.electric) < 0.01);
                sonar.begin(on, bools[p.places[1] as usize]);
                let mut changed = before != sonar.active;
                if on {
                    power.consume(p.electric, (sonar.range * 0.009_999_999_8) / 1000.0);
                } else {
                    sonar.clear();
                    if let Some(outputs) = composites.as_deref_mut() {
                        for place in &p.places[2..4] {
                            if let Some(output) = outputs.get_mut(*place as usize) {
                                changed |= *output != Composite::default();
                                *output = Composite::default();
                            }
                        }
                    }
                }
                changed
            }
            // `sub_14036A530`, its power: on with its input while
            // undamaged (`!comp+8`) and with power as of step A (`>=
            // 0.0099999998`); then it draws `range * 0.0099999998 / 1000`
            // and counts down to its next look. Off, its composite is
            // cleared (+456..+588).
            Work::FishFinder { countdown, interval, range, looks } => {
                let on = damage == 0 && bools[p.places[0] as usize];
                *looks = false;
                let out = p.places[1] as usize;
                let mut clear = true;
                if power.held_level(p.electric) >= FINDER_LEVEL && on {
                    power.consume(p.electric, (*range * FINDER_LEVEL) / 1000.0);
                    if *countdown == 1 {
                        // Cleared before it looks; what it finds is
                        // written by `tick_fishing`.
                        *looks = true;
                        *countdown = *interval;
                    } else {
                        *countdown = countdown.wrapping_sub(1);
                        clear = false;
                    }
                }
                let mut changed = false;
                if clear {
                    if let Some(slot) = composites.as_deref_mut().and_then(|c| c.get_mut(out)) {
                        changed = *slot != Composite::default();
                        *slot = Composite::default();
                    }
                }
                changed
            }
            // Its tick needs the world ([`Parts::tick_fishing`]); the oil
            // rig's needs the torque net ([`Parts::tick_oil`]).
            Work::LobsterPot(_) | Work::OilRig { .. } => false,
            // `sub_1402E2A90`: on while a hand holds it.
            Work::Handle { holders } => {
                let held = !holders.is_empty();
                let at = p.places[0] as usize;
                let changed = bools[at] != held;
                bools[at] = held;
                changed
            }
            Work::Train { .. } => false,
        }
    }

    /// Makes a part a train wheel assembly, the `wheel` of the logic's
    /// [`super::rail_wheels::RailWheels`].
    pub fn set_train(&mut self, index: u32, wheel: u32) {
        if let Some(part) = self.list.get_mut(index as usize).filter(|part| part.class == CLASS_TRAIN) {
            part.work = Work::Train { wheel };
        }
    }

    /// The train wheel a part is, if it is one.
    pub fn train(&self, index: u32) -> Option<u32> {
        match self.list.get(index as usize)?.work {
            Work::Train { wheel } => Some(wheel),
            _ => None,
        }
    }

    /// The rest of a sonar's step, after [`Parts::tick`], when it works:
    /// what it hears and tracks, into its two composites. Whether either
    /// changed.
    pub fn tick_sonar_outputs(&mut self, index: u32, frame: &BodyFrame, world: &dyn Sensing, composites: &mut [Composite]) -> bool {
        let Some(Part { work: Work::Sonar(sonar), mount: Some(mount), places, .. }) = self.list.get_mut(index as usize) else { return false };
        if !sonar.on() {
            return false;
        }
        let outputs = sonar.listen(frame, mount, world);
        let mut changed = false;
        for (place, output) in places[2..4].iter().zip(outputs) {
            if let Some(slot) = composites.get_mut(*place as usize) {
                changed |= *slot != output;
                *slot = output;
            }
        }
        changed
    }

    /// What a fish finder or a lobster pot does with the world, after
    /// [`Parts::tick`] (the rest of `sub_14036A530`, all of
    /// `sub_14036BF20`). `own` is the vehicle's id (`body+612`, which the
    /// pot's floor probe passes). Whether a value the state carries
    /// changed.
    pub fn tick_fishing(
        &mut self,
        index: u32,
        frame: &BodyFrame,
        world: &dyn Sensing,
        bools: &[bool],
        numbers: &mut [f32],
        composites: &mut [Composite],
    ) -> bool {
        let Some(part) = self.list.get_mut(index as usize) else { return false };
        let Some(mount) = part.mount else { return false };
        // The component's origin in the world: `vp * 0.25 - com` through
        // the body's transform (`sub_1400CD240(.., a5 + 24, ..)`).
        let at = frame.point(frame.turn(mount.position));
        match &mut part.work {
            Work::FishFinder { range, looks: true, .. } => {
                let water = world.water_height(at[0], at[2]);
                let depth = (at[1] - water) as f32;
                let wet = ((0.25 - depth) + (0.25 - depth)).max(0.0).min(1.0);
                if !(wet >= 0.1) {
                    return false;
                }
                let found = world.fish_near(at, *range);
                if found.is_empty() {
                    return false;
                }
                let tick = world.clock().elapsed;
                let pick = (tick / FINDER_INTERVAL) % found.len() as u32;
                let Some(fish) = world.fish_position(found[pick as usize]) else { return false };
                let [bearing, distance, depth] = finder_reading(frame, &mount, at, fish);
                let Some(slot) = composites.get_mut(part.places[1] as usize) else { return false };
                slot.bools |= 1;
                slot.numbers[0] = bearing;
                slot.numbers[1] = distance;
                slot.numbers[2] = depth;
                true
            }
            Work::LobsterPot(pot) => {
                let clock = world.clock().elapsed;
                if pot.last == u32::MAX {
                    pot.last = clock;
                    return true;
                }
                pot.ticks = pot.ticks.wrapping_add(clock).wrapping_sub(pot.last);
                let out = part.places[1] as usize;
                let mut changed = true;
                if bools[part.places[0] as usize] {
                    // Open: what it holds goes, one a period of 30 ticks.
                    if pot.ticks > POT_RELEASE {
                        pot.catching = false;
                        if pot.held() > 0 {
                            let exit = mount.turn([0.0, POT_EXIT * mount.signs()[1], 0.0]);
                            let local = [mount.position[0] + exit[0], mount.position[1] + exit[1], mount.position[2] + exit[2]];
                            let from = frame.point(frame.turn(local));
                            let turn = released_turn();
                            if let Some(kind) = pot.scarcest() {
                                pot.counts[kind] -= 1;
                                self.catches.push(Catch::Released { kind: kind as u32, at: from, heading: [turn[6], turn[7], turn[8]] });
                                if let Some(n) = numbers.get_mut(out) {
                                    *n = pot.held() as f32;
                                }
                            }
                        }
                        pot.ticks = 1;
                    }
                } else if pot.ticks > POT_PERIOD {
                    // Closed: a period on the floor, deep enough and
                    // with room, catches a crab of the place.
                    let water = world.water_height(at[0], at[2]);
                    let floor = world.ray(at, [0.0, -1.0, 0.0], POT_PROBE);
                    // The first thing under it that is not its own vehicle
                    // must be standing still (`obj+8 == 0.0`, 0x14036C49D);
                    // nothing at all within 5 m does not catch either.
                    let blocked = !matches!(floor, Some(Hit { vehicle: None, .. }));
                    while pot.ticks > POT_PERIOD {
                        if pot.held() >= pot.capacity || blocked || !(water > at[1] + POT_DEPTH) {
                            pot.catching = false;
                        } else {
                            pot.catching = true;
                            if let Some(kind) = crate::fish::crab_kind_at(at[2]) {
                                self.catches.push(Catch::Caught { body: part.body, voxel: part.voxel, kind });
                                if pot.held() < pot.capacity {
                                    pot.counts[kind as usize] += 1;
                                    if let Some(n) = numbers.get_mut(out) {
                                        *n = pot.held() as f32;
                                    }
                                }
                            }
                        }
                        pot.ticks -= POT_PERIOD;
                    }
                } else {
                    changed = pot.last != clock;
                }
                pot.last = clock;
                changed
            }
            _ => false,
        }
    }

    /// Gives an oil rig part its torque slot.
    pub fn set_torque(&mut self, index: u32, slot: u32) {
        if let Some(Work::OilRig { torque, .. }) = self.list.get_mut(index as usize).map(|p| &mut p.work) {
            *torque = slot;
        }
    }

    /// An oil rig part's own tick (`sub_1403623D0`; `fish.md` 5): what the
    /// world's pass over the drill rods found ([`Rig`]) goes out on its
    /// outputs - whether it holds a rod (a well head: whether it is
    /// anchored), whether a connector's rod lines up; a well head's depth
    /// and bore. The drill driver (type 3): `rps *= 0.99` (0.9 damaged),
    /// its torque slot proposes `rps` with weight 5000 and takes the
    /// shaft's speed back, `rps` clamped to +-5 is its output (`+560`); the
    /// world's pass turns the rod by it after this tick and, before it,
    /// holds `rps` to what the rod turns. Whether a value the state carries
    /// changed.
    pub fn tick_oil(&mut self, index: u32, bools: &mut [bool], numbers: &mut [f32], net: &mut crate::drive::torque::Net, damage: u32) -> bool {
        let Some(p) = self.list.get_mut(index as usize) else { return false };
        let Work::OilRig { kind, rps, torque, rig } = &mut p.work else { return false };
        let before = *rps;
        let mut changed = false;
        for (&at, value) in p.places[2..4].iter().zip([rig.held, rig.aligned]) {
            changed |= std::mem::replace(&mut bools[at as usize], value) != value;
        }
        let mut outputs = [0.0f32; 2];
        if *kind == OIL_DRIVER {
            *rps *= if damage != 0 { 0.9 } else { 0.99 };
            if let Some(slot) = net.slots.get_mut(*torque as usize) {
                *rps = slot.exchange(5000.0, *rps);
            }
            *rps = rps.clamp(-5.0, 5.0);
            outputs[0] = *rps;
        }
        if *kind == OIL_WELL_HEAD {
            outputs = [rig.depth, rig.bore];
        }
        for (&at, value) in p.places[5..7].iter().zip(outputs) {
            changed |= numbers[at as usize] != value;
            numbers[at as usize] = value;
        }
        changed || before != *rps
    }

    /// A swivel's fluids (`sub_1403623D0` case 4) **[D]**: with a well head
    /// on its rod, its first connection lets into the well head's first
    /// volume only (`sub_1402015F0(slot, V1, 0, 1, no_back)`) and its
    /// second lets out of it only (`(.., 0, 0.25, no_fwd)`); without, the
    /// two are a one-way pipe from the first to the second
    /// (`sub_1402027B0(a, b, 0, 1, 1)`), when both are on networks. The
    /// blowout is the world's pass's. The pump jack coupled to it, with the
    /// volume it is to take oil from (the well head's second), for
    /// [`crate::drive::train::Train::lift_oil`].
    pub fn tick_oil_fluids<P: crate::steam::Pipes>(&mut self, index: u32, pipes: &mut P) -> Option<(u32, &mut crate::steam::Volume)> {
        let p = self.list.get(index as usize)?;
        let Work::OilRig { kind: OIL_SWIVEL, rig, .. } = &p.work else { return None };
        let jack = rig.jack;
        let ([a, b], partner) = (rig.pipes, rig.partner);
        let head = partner.filter(|w| matches!(self.list.get(*w as usize).map(|p| &p.work), Some(Work::OilRig { kind: OIL_WELL_HEAD, .. })));
        let Work::OilRig { rig, .. } = &mut self.list[head.unwrap_or(index) as usize].work else { return None };
        let volumes = if head.is_some() { Some(&mut rig.volumes) } else { rig.lent.as_deref_mut() };
        match volumes {
            Some([first, second]) => {
                let mut v1 = *first;
                if pipes.joined(a) {
                    pipes.to_volume(a, &mut v1, 0.0, 1.0, true, false, u32::MAX);
                }
                if pipes.joined(b) {
                    pipes.to_volume(b, &mut v1, 0.0, 0.25, false, true, u32::MAX);
                }
                *first = v1;
                jack.map(|jack| (jack, second))
            }
            None => {
                if pipes.joined(a) && pipes.joined(b) {
                    pipes.between(a, b, 0.0, 1.0, true, u32::MAX);
                }
                None
            }
        }
    }

    /// The oil rig parts, for the world's pass over the drill rods: each
    /// part's place, the part, its type, its speed and what the pass keeps.
    pub fn rigs(&self) -> impl Iterator<Item = (u32, &Part, u32, f32, &Rig)> + '_ {
        self.list.iter().enumerate().filter_map(|(i, p)| match &p.work {
            Work::OilRig { kind, rps, rig, .. } => Some((i as u32, p, *kind, *rps, &**rig)),
            _ => None,
        })
    }

    /// An oil rig part's speed and what the world's pass keeps of it.
    pub fn rig_mut(&mut self, index: u32) -> Option<(&mut f32, &mut Rig)> {
        match &mut self.list.get_mut(index as usize)?.work {
            Work::OilRig { rps, rig, .. } => Some((rps, &mut **rig)),
            _ => None,
        }
    }

    /// An oil rig part's torque slot into its state (`input_torque`).
    pub fn write_torque(&self, index: u32, state: &mut [u8], net: &crate::drive::torque::Net) {
        let Some(Work::OilRig { torque, .. }) = self.list.get(index as usize).map(|p| &p.work) else { return };
        let (Some(at), Some(slot)) = (field_at(CLASS_OIL_RIG, "input_torque"), net.slots.get(*torque as usize)) else { return };
        if state.len() == state_len(CLASS_OIL_RIG) {
            crate::drive::train::write_slot(state, at, slot);
        }
    }

    /// An oil rig part's two fluid slots (`fluid`, `fluid_2`), which stand
    /// before its torque slot in the state.
    pub fn write_pipes(&self, index: u32, state: &mut [u8], fluids: &crate::fluid::net::Fluids) {
        let Some(Work::OilRig { rig, .. }) = self.list.get(index as usize).map(|p| &p.work) else { return };
        if let Some(torque) = field_at(CLASS_OIL_RIG, "input_torque").filter(|_| state.len() == state_len(CLASS_OIL_RIG)) {
            for (slot, at) in rig.pipes.iter().zip([torque - 24, torque - 12]) {
                crate::fluid::net::Fluids::write_slot_state(state, at, fluids.slots.get(*slot as usize));
            }
        }
    }

    /// The lobster pot with a voxel in that cell of that body.
    pub fn pot_at(&self, body: u32, cell: [i32; 3]) -> Option<u32> {
        self.pots.get(&(body, cell)).copied()
    }

    /// How many fish a lobster pot holds.
    pub fn held(&self, index: u32) -> Option<i32> {
        match &self.list.get(index as usize)?.work {
            Work::LobsterPot(pot) => Some(pot.held()),
            _ => None,
        }
    }

    /// A hand at a lobster pot (`sub_140605680`): taking out with an empty
    /// hand from a pot that holds something gives the kind held fewest of
    /// (first on a tie) as its item (`+8` of the kind's entry); putting in
    /// a crab or lobster (items 125 to 148) while there is room holds one
    /// more of its kind (`sub_1401F0C70`) and empties the hand. The item
    /// the hand holds afterwards; `None` when nothing happened.
    pub fn load_fish(&mut self, index: u32, item: u32, take: bool) -> Option<u32> {
        let Some(Work::LobsterPot(pot)) = self.list.get_mut(index as usize).map(|p| &mut p.work) else { return None };
        if take {
            if item != 0 || pot.held() <= 0 {
                return None;
            }
            let kind = pot.scarcest()?;
            pot.counts[kind] -= 1;
            crate::fish::item_of_kind(kind as u32)
        } else {
            if pot.held() >= pot.capacity || !(125..=148).contains(&item) {
                return None;
            }
            pot.counts[crate::fish::kind_of_item(item) as usize] += 1;
            Some(0)
        }
    }

    /// Takes a lobster pot's ticks and counts from the state its vehicle
    /// came with, the first time only.
    pub fn seed(&mut self, index: u32, state: &[u8]) {
        let Some(part) = self.list.get_mut(index as usize) else { return };
        let Work::LobsterPot(pot) = &mut part.work else { return };
        if std::mem::replace(&mut pot.seeded, true) {
            return;
        }
        let word = |at: Option<usize>| {
            let at = at?;
            Some(u32::from_le_bytes(state.get(at..at + 4)?.try_into().ok()?))
        };
        if let (Some(last), Some(ticks)) = (word(field_at(CLASS_LOBSTER_POT, "last_active_tick")), word(field_at(CLASS_LOBSTER_POT, "current_tick"))) {
            pot.last = last;
            pot.ticks = ticks;
        }
        if let Some(first) = field_at(CLASS_LOBSTER_POT, "c_bc") {
            for (i, count) in pot.counts[crate::fish::FIRST_CRAB as usize..].iter_mut().enumerate() {
                if let Some(n) = word(Some(first + 4 * i)) {
                    *count = n as i32;
                }
            }
        }
    }

    /// Makes the cells of a component something a hand can take.
    pub fn hold(&mut self, body: u32, cells: impl Iterator<Item = [i32; 3]>, what: Hold) {
        for cell in cells {
            self.holds.entry((body, cell)).or_insert(what);
        }
    }

    /// What a hand can take at that cell of that body (the component the
    /// voxel lookup `sub_1403BB080` finds, any of its voxels).
    pub fn held_at(&self, body: u32, cell: [i32; 3]) -> Option<Hold> {
        self.holds.get(&(body, cell)).copied()
    }

    /// A character's hand takes what is at a cell (`sub_14044CBC0`): its
    /// other hand lets go of it if it held it, and a handle counts the
    /// hand (`sub_1402E2AB0`). The caller has let go of whatever that
    /// hand held before ([`Parts::let_go`]). What is there.
    pub fn grab(&mut self, body: u32, cell: [i32; 3], peer: u16, first: bool) -> Option<Hold> {
        let what = self.held_at(body, cell)?;
        if let Hold::Handle(index) = what {
            if let Work::Handle { holders } = &mut self.list[index as usize].work {
                holders.retain(|h| *h != (peer, !first));
                holders.retain(|h| *h != (peer, first));
                holders.push((peer, first));
            }
        }
        Some(what)
    }

    /// A character's hand lets go of whatever handle it holds
    /// (`sub_14044CD10` / `sub_14044CEE0` -> `sub_1402E2B70`); `None` for
    /// both hands (a character that leaves, `sub_140451D00`).
    pub fn let_go(&mut self, peer: u16, first: Option<bool>) {
        for p in &mut self.list {
            if let Work::Handle { holders } = &mut p.work {
                holders.retain(|&(who, hand)| who != peer || first.is_some_and(|f| f != hand));
            }
        }
    }

    /// A part's state, at the places its class has it; a state of another
    /// length is left alone.
    pub fn write_state(&self, index: u32, state: &mut [u8], bools: &[bool], numbers: &[f32], composites: &[Composite], power: &Grid) {
        let p = &self.list[index as usize];
        // The oil rig's places come from the class table.
        let oil: [usize; 7];
        let (at, electric, len): (&[usize], Option<usize>, usize) = if p.class == CLASS_OIL_RIG {
            oil = OIL_SLOTS.map(|name| field_at(CLASS_OIL_RIG, name).unwrap_or(usize::MAX));
            (&oil[..], None, state_len(CLASS_OIL_RIG))
        } else {
            layout(p.class)
        };
        if state.len() != len || at.len() != p.places.len() {
            return;
        }
        for ((&at, &place), &(_, kind)) in at.iter().zip(&p.places).zip(slots(p.class, 0).unwrap_or(&[])) {
            let value = at + 4;
            match kind {
                ON_OFF => state[value] = u8::from(bools[place as usize]),
                NUMBER => state[value..value + 4].copy_from_slice(&numbers[place as usize].to_le_bytes()),
                _ => {
                    let c = &composites[place as usize];
                    state[value..value + 4].copy_from_slice(&c.bools.to_le_bytes());
                    for (channel, n) in c.numbers.iter().enumerate() {
                        state[value + 4 + 4 * channel..value + 8 + 4 * channel].copy_from_slice(&n.to_le_bytes());
                    }
                }
            }
        }
        if let Some(at) = electric {
            power::write_slot(state, at, power.slots.get(p.electric as usize));
        }
        match &p.work {
            // sub_1402FFEE0: heat_factor, value_bool, damage_counter.
            Work::Heater { heat_factor, value_bool } => {
                state[25..29].copy_from_slice(&heat_factor.to_le_bytes());
                state[29] = u8::from(*value_bool);
                state[30..34].copy_from_slice(&p.damage_counter.to_le_bytes());
            }
            Work::Sign { value_bool } => state[25] = u8::from(*value_bool),
            // The last byte follows the electric slot in sub_1402F19E0.
            Work::Magall(m) => state[38] = u8::from(m.is_attracting),
            // sub_140360D60, flag 4: after the slots, slider_pos and rps,
            // its two volumes (`sub_140200600`, right after `rps`), whether a
            // well head is anchored, where, and its bore.
            Work::OilRig { rps, rig, .. } => {
                let mut put = |name: &str, bytes: &[u8]| {
                    if let Some(at) = field_at(CLASS_OIL_RIG, name).filter(|at| at + bytes.len() <= state.len()) {
                        state[at..at + bytes.len()].copy_from_slice(bytes);
                    }
                };
                put("slider_pos", &rig.slider.to_le_bytes());
                put("rps", &rps.to_le_bytes());
                put("well_head_anchored", &[u8::from(rig.anchored)]);
                let anchor: Vec<u8> = rig.anchor.iter().flat_map(|v| v.to_le_bytes()).collect();
                put("well_head_constraint_transform", &anchor);
                put("well_head_bore_depth", &rig.bore.to_le_bytes());
                if let Some(at) = field_at(CLASS_OIL_RIG, "rps").map(|at| at + 4).filter(|at| at + 128 <= state.len()) {
                    for (k, v) in rig.volumes.iter().enumerate() {
                        crate::steam::write_volume(v, false, &mut state[at + 64 * k..at + 64 * (k + 1)]);
                    }
                }
            }
            // sub_14036B130, flag 4: last_active_tick, current_tick, the
            // slots, then kinds 43..66 (`+588..+680`).
            Work::LobsterPot(pot) => {
                let mut put = |at: Option<usize>, v: u32| {
                    if let Some(at) = at.filter(|at| at + 4 <= state.len()) {
                        state[at..at + 4].copy_from_slice(&v.to_le_bytes());
                    }
                };
                put(field_at(CLASS_LOBSTER_POT, "last_active_tick"), pot.last);
                put(field_at(CLASS_LOBSTER_POT, "current_tick"), pot.ticks);
                if let Some(first) = field_at(CLASS_LOBSTER_POT, "c_bc") {
                    for (i, count) in pot.counts[crate::fish::FIRST_CRAB as usize..].iter().enumerate() {
                        put(Some(first + 4 * i), *count as u32);
                    }
                }
            }
            _ => {}
        }
    }

    /// The other way about: [`Parts::write_state`], [`Parts::write_torque`]
    /// and [`Parts::write_pipes`].
    #[allow(clippy::too_many_arguments)]
    pub fn read_state(&mut self, index: u32, state: &[u8], bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite], power: &mut Grid, net: &mut crate::drive::torque::Net, fluids: &mut crate::fluid::net::Fluids) {
        use crate::state::{f32_at, f64_at, u32_at};
        self.seed(index, state);
        let Some(p) = self.list.get_mut(index as usize) else { return };
        let oil: [usize; 7];
        let (at, electric, len): (&[usize], Option<usize>, usize) = if p.class == CLASS_OIL_RIG {
            oil = OIL_SLOTS.map(|name| field_at(CLASS_OIL_RIG, name).unwrap_or(usize::MAX));
            (&oil[..], None, state_len(CLASS_OIL_RIG))
        } else {
            layout(p.class)
        };
        if state.len() != len || at.len() != p.places.len() {
            return;
        }
        for ((&at, &place), &(_, kind)) in at.iter().zip(&p.places).zip(slots(p.class, 0).unwrap_or(&[])) {
            match kind {
                ON_OFF => bools[place as usize] = state[at + 4] != 0,
                NUMBER => numbers[place as usize] = f32_at(state, at + 4),
                _ => composites[place as usize] = crate::state::composite_at(state, at + 4),
            }
        }
        if let Some(at) = electric {
            power::read_slot(state, at, power.slots.get_mut(p.electric as usize));
        }
        match &mut p.work {
            Work::Heater { heat_factor, value_bool } => {
                *heat_factor = f32_at(state, 25);
                *value_bool = state[29] != 0;
                p.damage_counter = u32_at(state, 30);
            }
            Work::Sign { value_bool } => *value_bool = state[25] != 0,
            Work::Magall(m) => m.is_attracting = state[38] != 0,
            Work::OilRig { rps, rig, torque, .. } => {
                let place = |name: &str| field_at(CLASS_OIL_RIG, name).filter(|at| *at < state.len());
                let number = |name: &str| place(name).map(|at| f32_at(state, at));
                rig.slider = number("slider_pos").unwrap_or(rig.slider);
                *rps = number("rps").unwrap_or(*rps);
                rig.bore = number("well_head_bore_depth").unwrap_or(rig.bore);
                if let Some(at) = place("well_head_anchored") {
                    rig.anchored = state[at] != 0;
                }
                if let Some(at) = place("well_head_constraint_transform") {
                    for (k, v) in rig.anchor.iter_mut().enumerate() {
                        *v = f64_at(state, at + 8 * k);
                    }
                }
                if let Some(at) = place("rps").map(|at| at + 4) {
                    for (k, v) in rig.volumes.iter_mut().enumerate() {
                        crate::steam::read_volume(v, state.get(at + 64 * k..at + 64 * (k + 1)));
                    }
                }
                if let Some(at) = place("input_torque") {
                    crate::drive::train::read_slot(state, at, net.slots.get_mut(*torque as usize));
                    for (slot, at) in rig.pipes.iter().zip([at - 24, at - 12]) {
                        crate::fluid::net::Fluids::read_slot_state(state, at, fluids.slots.get_mut(*slot as usize));
                    }
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{Catalog, LogicNode, Voxel};
    use crate::drive::{BodyFrame, Surroundings};
    use crate::logic::sensor::{Hit, Sensing, SonarSource};
    use crate::logic::{Kind, Logic};

    fn node(is_output: bool, kind: u32, position: [i32; 3]) -> LogicNode {
        LogicNode { is_output, kind, position }
    }

    fn one(class: u32, nodes: Vec<LogicNode>) -> ComponentDefinition {
        let orientations = vec![0; nodes.len()];
        ComponentDefinition { class, mass: 1.0, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], nodes, node_orientations: orientations, ..Default::default() }
    }

    /// A vehicle of a button (toggle) at x = 3 linked to the part at the
    /// origin, which is of definition `part`.
    fn with_button(catalog: &mut Catalog) -> Logic {
        catalog.insert("button", ComponentDefinition { button_type: 1, ..one(8, vec![node(true, ON_OFF, [0; 3])]) });
        let plan = crate::blueprint::Blueprint::parse(
            "<vehicle><bodies><body><components>\
             <c d=\"part\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c>\
             <c d=\"button\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"3\"/></o></c></components></body></bodies>\
             <logic_node_links><logic_node_link type=\"0\"><voxel_pos_0 x=\"3\"/><voxel_pos_1/></logic_node_link></logic_node_links></vehicle>",
        )
        .unwrap();
        Logic::of(&plan, catalog)
    }

    /// A vehicle of the part alone, its first input set on from outside:
    /// a button takes presses only with electricity (`sub_14026EC20`), so
    /// a part without power is given its input so.
    fn alone_and_on(catalog: &mut Catalog) -> Logic {
        let plan = crate::blueprint::Blueprint::parse("<vehicle><bodies><body><components><c d=\"part\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body></bodies></vehicle>").unwrap();
        let mut logic = Logic::of(&plan, catalog);
        let input = logic.misc().list[0].places[0];
        logic.values_mut().0[input as usize] = true;
        logic
    }

    fn work(logic: &Logic) -> Work {
        let misc = logic.parts().iter().find_map(|p| match p.kind {
            Kind::Misc { misc } => Some(misc),
            _ => None,
        });
        logic.misc().list[misc.unwrap() as usize].work.clone()
    }

    #[derive(Default)]
    struct SonarWorld {
        sources: Vec<SonarSource>,
        blocked: bool,
    }

    impl Sensing for SonarWorld {
        fn water_height(&self, _x: f64, _z: f64) -> f64 {
            0.0
        }

        fn ray(&self, _from: [f64; 3], _direction: [f64; 3], _length: f64) -> Option<Hit> {
            self.blocked.then_some(Hit { distance: 1.0, vehicle: None })
        }

        fn sonar_sources(&self) -> &[SonarSource] {
            &self.sources
        }
    }

    impl Surroundings for SonarWorld {
        fn ray(&self, _from: [f64; 3], _direction: [f32; 3], _length: f32) -> Option<crate::drive::wheel::Contact> {
            None
        }

        fn water(&self, _x: f64, _z: f64) -> f64 {
            0.0
        }

        fn sensing(&self) -> &dyn Sensing {
            self
        }
    }

    /// `sub_140326670` keeps +885 through invalid ticks and resets +888
    /// only when the second input raises the active-mode latch.
    #[test]
    fn a_sonars_active_mode_latches_only_on_a_valid_tick() {
        let mut catalog = Catalog::empty();
        let mut sonar = one(CLASS_SONAR, vec![
            node(false, ON_OFF, [0, 0, 0]),
            node(false, ON_OFF, [1, 0, 0]),
            node(true, COMPOSITE, [2, 0, 0]),
            node(true, COMPOSITE, [3, 0, 0]),
        ]);
        sonar.radar_range = 750.0;
        catalog.insert("part", sonar);
        let mut logic = alone_and_on(&mut catalog);
        let inputs = logic.misc().list[0].places.clone();
        logic.values_mut().0[inputs[1] as usize] = true;
        assert_eq!(logic.acoustic_sources().count(), 0);
        logic.tick();
        assert!(matches!(work(&logic), Work::Sonar(s) if !s.active && s.ticks == 1), "no power");

        logic.set_infinite_batteries(true);
        logic.tick();
        assert!(matches!(work(&logic), Work::Sonar(s) if s.active && s.ticks == 0));
        assert_eq!(logic.acoustic_sources().map(|noise| noise.strength.to_bits()).collect::<Vec<_>>(), [235.0f32.to_bits()]);

        logic.values_mut().0[inputs[0] as usize] = false;
        logic.values_mut().0[inputs[1] as usize] = false;
        logic.tick();
        assert!(matches!(work(&logic), Work::Sonar(s) if s.active && s.ticks == 1), "invalid input leaves +885");
        assert_eq!(logic.acoustic_sources().count(), 1);

        logic.values_mut().0[inputs[0] as usize] = true;
        logic.damage_mut().set(0, 0, 1);
        logic.tick();
        assert!(matches!(work(&logic), Work::Sonar(s) if s.active && s.ticks == 2), "damage leaves +885");
        logic.damage_mut().set(0, 0, 0);
        logic.tick();
        assert!(matches!(work(&logic), Work::Sonar(s) if !s.active && s.ticks == 3), "valid falling edge preserves counter");
        assert_eq!(logic.acoustic_sources().count(), 0);
        logic.values_mut().0[inputs[1] as usize] = true;
        logic.tick();
        assert!(matches!(work(&logic), Work::Sonar(s) if s.active && s.ticks == 0), "valid rising edge resets counter");
    }

    #[test]
    fn a_heater_warms_at_a_three_hundredth_a_tick_and_cools_at_a_twelve_hundredth() {
        let mut catalog = Catalog::empty();
        catalog.insert("part", one(CLASS_HEATER, vec![node(false, ON_OFF, [0; 3])]));
        let mut logic = with_button(&mut catalog);
        logic.set_infinite_batteries(true);
        logic.press([3, 0, 0], [0.0; 3], true, false);
        // The button turns on and the link carries it; then the heater
        // warms, one step a tick.
        logic.tick();
        for _ in 0..10 {
            logic.tick();
        }
        let Work::Heater { heat_factor, value_bool } = work(&logic) else { panic!() };
        assert!(value_bool);
        assert!((heat_factor - 10.0 * HEATER_UP).abs() < 1e-6, "{heat_factor}");
        logic.press([3, 0, 0], [0.0; 3], true, false);
        for _ in 0..2 {
            logic.tick();
        }
        let Work::Heater { heat_factor: before, .. } = work(&logic) else { panic!() };
        logic.tick();
        let Work::Heater { heat_factor: after, value_bool } = work(&logic) else { panic!() };
        assert!(!value_bool);
        assert!((before - after + HEATER_DOWN).abs() < 1e-7, "{before} -> {after}");
    }

    #[test]
    fn a_warming_heater_and_a_sign_that_lights_are_changes_of_the_vehicle() {
        let mut catalog = Catalog::empty();
        catalog.insert("part", one(CLASS_HEATER, vec![node(false, ON_OFF, [0; 3])]));
        let mut logic = with_button(&mut catalog);
        logic.set_infinite_batteries(true);
        logic.press([3, 0, 0], [0.0; 3], true, false);
        logic.tick();
        logic.tick();
        // Every tick it warms is a change, for its state to be written.
        for _ in 0..5 {
            assert!(logic.tick());
        }
        let mut catalog = Catalog::empty();
        catalog.insert("part", one(CLASS_SIGN, vec![node(false, ON_OFF, [0; 3])]));
        let mut logic = with_button(&mut catalog);
        logic.set_infinite_batteries(true);
        logic.press([3, 0, 0], [0.0; 3], true, false);
        logic.tick();
        // The link carried it last tick; the sign takes it now.
        assert!(logic.tick());
        assert_eq!(work(&logic), Work::Sign { value_bool: true });
    }

    #[test]
    fn a_heater_without_power_stays_cold_but_says_it_is_on() {
        let mut catalog = Catalog::empty();
        catalog.insert("part", one(CLASS_HEATER, vec![node(false, ON_OFF, [0; 3])]));
        let mut logic = alone_and_on(&mut catalog);
        for _ in 0..12 {
            logic.tick();
        }
        assert_eq!(work(&logic), Work::Heater { heat_factor: 0.0, value_bool: true });
    }

    #[test]
    fn a_tool_of_type_0_acts_once_in_61_ticks_and_only_with_power() {
        let mut catalog = Catalog::empty();
        catalog.insert("part", one(CLASS_TOOL, vec![node(false, ON_OFF, [0; 3])]));
        let mut logic = alone_and_on(&mut catalog);
        for _ in 0..3 {
            logic.tick();
        }
        assert!(matches!(work(&logic), Work::Tool { active: false, cooldown: 0, .. }), "no power: off");
        logic.set_infinite_batteries(true);
        logic.tick();
        assert!(matches!(work(&logic), Work::Tool { active: true, cooldown: 60, .. }));
        let mut acted = 0;
        for _ in 0..122 {
            logic.tick();
            acted += usize::from(matches!(work(&logic), Work::Tool { active: true, .. }));
        }
        assert_eq!(acted, 2);
    }

    #[test]
    fn a_tool_record_looks_along_its_turned_up_axis_and_takes_buttons_but_keypads() {
        let mut catalog = Catalog::empty();
        catalog.insert("part", ComponentDefinition { tool_type: 1, ..one(CLASS_TOOL, vec![node(false, ON_OFF, [0; 3])]) });
        catalog.insert("push", ComponentDefinition { button_type: 0, ..one(8, vec![node(true, ON_OFF, [0; 3])]) });
        catalog.insert("keypad", ComponentDefinition { button_type: 5, ..one(8, vec![node(true, ON_OFF, [0; 3])]) });
        // `r` of a tool head: its up axis is the grid's +z.
        let plan = crate::blueprint::Blueprint::parse(
            "<vehicle><bodies><body><components>             <c d=\"part\"><o r=\"-1,0,0,0,0,1,0,1,0\"><vp x=\"-1\" y=\"-2\" z=\"32\"/></o></c>             <c d=\"push\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"-1\" y=\"-2\" z=\"34\"/></o></c>             <c d=\"keypad\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"4\"/></o></c></components></body></bodies></vehicle>",
        )
        .unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        let tools = logic.tools();
        assert_eq!(tools.len(), 1);
        let t = tools[0];
        assert_eq!((t.body, t.voxel, t.tool_type, t.active, t.seen, t.held), (0, [-1, -2, 32], 1, false, false, None));
        assert_eq!(t.start, [-0.25, -0.5, 8.25]);
        assert_eq!(t.end, [-0.25, -0.5, 9.0]);
        assert_eq!(logic.tool_target(0, [-1, -2, 34]), Some(true));
        assert_eq!(logic.tool_target(0, [4, 0, 0]), Some(false), "a keypad is held, not pressed");
        assert_eq!(logic.tool_target(0, [-1, -2, 32]), None);
        let held = ToolHeld { vehicle: 7, body: 0, voxel: [-1, -2, 34], point: [0.0; 3] };
        logic.set_tool(t.index, true, Some(held));
        assert_eq!((logic.tools()[0].seen, logic.tools()[0].held), (true, Some(held)));
    }

    #[test]
    fn a_handle_is_on_while_a_hand_holds_it() {
        let mut catalog = Catalog::empty();
        catalog.insert("part", one(CLASS_HANDLE, vec![node(true, ON_OFF, [0; 3])]));
        let mut logic = with_button(&mut catalog);
        let output = |logic: &Logic| logic.on_off(logic.misc().list[0].places[0]);
        assert!(!logic.grab(0, [1, 0, 0], 7, true, false), "no handle there");
        assert!(logic.grab(0, [0, 0, 0], 7, true, false));
        logic.tick();
        assert!(output(&logic));
        // The other hand takes it: the first lets go of it.
        assert!(logic.grab(0, [0, 0, 0], 7, false, false));
        assert_eq!(logic.misc().list[0].work, Work::Handle { holders: vec![(7, false)] });
        logic.let_go(7, Some(true));
        logic.tick();
        assert!(output(&logic), "the first hand held nothing");
        logic.let_go(7, None);
        logic.tick();
        assert!(!output(&logic));
    }

    #[test]
    fn a_hand_can_take_a_connector_or_a_mag_all_too_and_lets_go_of_the_handle() {
        use crate::logic::connector::{self, Attributes};
        let mut catalog = Catalog::empty();
        // A hardpoint body, cut to one voxel: Release, Launch.
        let hardpoint = ComponentDefinition {
            flags: connector::FLAG_RELEASE,
            connector: Attributes { connector_type: connector::types::HARDPOINT_BODY, magnet_offset: [0.0, 1.0, 0.0], ..Attributes::default() },
            ..one(connector::CLASS_CONNECTOR, vec![node(false, ON_OFF, [0; 3]), node(false, ON_OFF, [0; 3])])
        };
        catalog.insert("hp_a", hardpoint);
        catalog.insert("handle", one(CLASS_HANDLE, vec![node(true, ON_OFF, [0; 3])]));
        catalog.insert("magall", one(CLASS_MAGALL, vec![]));
        let plan = crate::blueprint::Blueprint::parse(
            "<vehicle><bodies><body><components>\
             <c d=\"handle\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c>\
             <c d=\"hp_a\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\"/></o></c>\
             <c d=\"magall\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"4\"/></o></c>\
             </components></body></bodies></vehicle>",
        )
        .unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        let handle = |logic: &Logic| logic.misc().list.iter().find(|p| p.class == CLASS_HANDLE).unwrap().work.clone();
        assert!(logic.handle_place(0, [2, 0, 0]).is_some() && logic.handle_place(0, [4, 0, 0]).is_some() && logic.handle_place(0, [6, 0, 0]).is_none());
        assert!(logic.grab(0, [0, 0, 0], 7, true, false));
        // The same hand takes the hardpoint: it lets go of the handle
        // first, as `sub_14044CBC0` does; without the event's flag the
        // hardpoint goes on attracting.
        logic.let_go(7, Some(true));
        assert!(logic.grab(0, [2, 0, 0], 7, true, false));
        assert_eq!(handle(&logic), Work::Handle { holders: vec![] });
        logic.tick();
        assert!(logic.connectors()[0].is_attracting);
        // With the flag it is blind for 120 ticks.
        logic.let_go(7, Some(true));
        assert!(logic.grab(0, [2, 0, 0], 7, true, true));
        let mut blind = 0;
        for _ in 0..130 {
            logic.tick();
            blind += usize::from(!logic.connectors()[0].is_attracting);
        }
        assert_eq!(blind, 120);
        // The Mag-All can be taken; nothing of it counts the hand.
        assert!(logic.grab(0, [4, 0, 0], 7, false, true));
    }

    #[test]
    fn a_mag_all_takes_hold_tells_of_it_gives_way_above_its_power_and_cools_down() {
        let mut catalog = Catalog::empty();
        let mut magall = one(CLASS_MAGALL, vec![node(false, ON_OFF, [0; 3]), node(true, ON_OFF, [0; 3]), node(true, NUMBER, [0; 3])]);
        magall.connector.magnet_offset = [0.0, 1.0, 0.0];
        catalog.insert("part", magall);
        // Its input set from outside (no link to overwrite it).
        let mut logic = alone_and_on(&mut catalog);
        logic.set_infinite_batteries(true);
        let index = logic.misc().magalls().next().unwrap().0;
        let places = logic.misc().list[index as usize].places.clone();
        let m = |logic: &Logic| *logic.misc().magalls().next().unwrap().1;
        assert_eq!(m(&logic).face, [0.0, 0.25, 0.0]);
        // Nothing under it: on, but nothing held.
        logic.tick();
        assert!(m(&logic).is_attracting && !m(&logic).attached && m(&logic).request.is_none());
        // The ghost meets something: it takes hold, says so on its output
        // and, the tick after, tells the clients.
        logic.misc_mut().magall_mut(index).unwrap().can_hold = true;
        logic.tick();
        assert_eq!((m(&logic).attached, m(&logic).request, m(&logic).announce), (true, Some(true), None));
        assert!(logic.on_off(places[1]));
        logic.misc_mut().magall_mut(index).unwrap().impulse = -150.0;
        logic.tick();
        assert_eq!((m(&logic).announce, m(&logic).request, m(&logic).force), (Some((true, 0)), None, 150.0));
        // Above 200 x power: it lets go, 30 ticks of cooldown, counted
        // down in the same tick.
        logic.misc_mut().magall_mut(index).unwrap().impulse = 200.5;
        logic.tick();
        assert_eq!((m(&logic).attached, m(&logic).request, m(&logic).cooldown), (false, Some(false), 29));
        assert!(!logic.on_off(places[1]));
        logic.tick();
        assert_eq!((m(&logic).announce, m(&logic).force), (Some((false, 200)), 0.0), "told with the force it last read");
        let mut held_again = 0;
        for tick in 0..40 {
            logic.tick();
            if m(&logic).request == Some(true) {
                held_again = tick;
                break;
            }
        }
        assert_eq!(held_again, 28, "after the cooldown");
        // Input off: it lets go at once, no cooldown.
        logic.values_mut().0[places[0] as usize] = false;
        logic.tick();
        assert_eq!((m(&logic).attached, m(&logic).request, m(&logic).cooldown), (false, Some(false), 0));
    }

    #[test]
    fn a_sign_is_lit_with_its_input_and_writes_it() {
        let mut catalog = Catalog::empty();
        catalog.insert("part", one(CLASS_SIGN, vec![node(false, ON_OFF, [0; 3])]));
        let mut logic = with_button(&mut catalog);
        logic.set_infinite_batteries(true);
        logic.press([3, 0, 0], [0.0; 3], true, false);
        for _ in 0..2 {
            logic.tick();
        }
        assert_eq!(work(&logic), Work::Sign { value_bool: true });
        let mut state = [0u8; 26];
        logic.misc().write_state(0, &mut state, &logic.values().0, &logic.values().1, &logic.values().2, &logic.drive().power);
        assert_eq!((state[8], state[25]), (1, 1));
        // `sign_na` has no slot, so no part.
        let mut catalog = Catalog::empty();
        catalog.insert("part", ComponentDefinition { flags: SIGN_UNLIT, ..one(CLASS_SIGN, vec![]) });
        assert!(with_button(&mut catalog).misc().list.is_empty());
    }

    #[test]
    fn a_sonars_contacts_reach_its_slots_and_the_state_clients_draw_from() {
        let mut catalog = Catalog::empty();
        let mut sonar = one(
            CLASS_SONAR,
            vec![
                node(false, ON_OFF, [0, 0, 0]),
                node(false, ON_OFF, [1, 0, 0]),
                node(true, COMPOSITE, [2, 0, 0]),
                node(true, COMPOSITE, [3, 0, 0]),
            ],
        );
        sonar.radar_range = 750.0;
        catalog.insert("part", sonar);
        let plan = crate::blueprint::Blueprint::parse(
            r#"<vehicle><bodies><body><components><c d="part"><o r="1,0,0,0,1,0,0,0,1"/></c></components></body></bodies></vehicle>"#,
        )
        .unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        let places = logic.misc().list[0].places.clone();
        logic.values_mut().0[places[0] as usize] = true;
        logic.set_infinite_batteries(true);
        let mut world = SonarWorld {
            sources: vec![SonarSource { at: [0.0, 0.0, 10.0], strength: 235.0 }],
            blocked: false,
        };
        let frame = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);

        logic.tick_bodies(Some((&[frame], &world)), false);
        let echo = *logic.composite(places[2]);
        assert_eq!(echo.bools, 1);
        // Straight ahead, but for the noise.
        assert!(echo.numbers[..2].iter().all(|n| *n != 0.0 && n.abs() <= 0.001), "{:?}", echo.numbers);
        assert_eq!(*logic.composite(places[3]), Composite::default());
        // The record of `sub_140326670`'s class: 302 bytes, its two
        // composites' values at 34 and 170, behind their connected flags.
        let mut block = [0u8; 302];
        logic.write_state(&[(0, 302)], &mut block);
        assert_eq!(block[34..38], 1u32.to_le_bytes());
        assert_eq!(block[38..42], echo.numbers[0].to_le_bytes());
        assert_eq!(block[42..46], echo.numbers[1].to_le_bytes());
        assert!(block[170..302].iter().all(|b| *b == 0));

        world.blocked = true;
        logic.tick_bodies(Some((&[frame], &world)), false);
        assert_eq!(*logic.composite(places[2]), Composite::default(), "the ground is in the way");
    }

    /// What the parts that turn put into the acoustic list, in the bodies'
    /// order (vt+832 of their classes; `sub_140422A90` for the crank
    /// groups, before them all): a motor's force times its speed over 10,
    /// an engine's over 10000, a propeller's over 4000, with an eighth for
    /// each blade left when the definition has them count.
    #[test]
    fn what_turns_makes_noise() {
        use crate::drive::attributes::{CLASS_ELECTRIC, CLASS_ENGINE, CLASS_FORCE_EMITTER};
        let mut catalog = Catalog::empty();
        let mut insert = |name: &str, class: u32, flags: u64, set: &dyn Fn(&mut crate::drive::attributes::Attributes)| {
            let mut d = one(class, vec![node(false, NUMBER, [0; 3])]);
            d.flags = flags;
            set(&mut d.drive);
            catalog.insert(name, d);
        };
        insert("propeller", CLASS_FORCE_EMITTER, crate::drive::attributes::FLAG_WATER_PROPELLER, &|d| d.force_emitter_max_force = 1000.0);
        insert("pitched", CLASS_FORCE_EMITTER, crate::drive::attributes::FLAG_WATER_PROPELLER | crate::drive::attributes::FLAG_PITCH_INPUT, &|d| d.force_emitter_max_force = 1000.0);
        insert("engine", CLASS_ENGINE, 0, &|d| d.engine_max_force = 20000.0);
        insert("motor", CLASS_ELECTRIC, 0, &|d| (d.electric_type, d.force_emitter_max_force) = (0, 60.0));
        insert("battery", CLASS_ELECTRIC, 0, &|d| d.electric_type = 2);
        let c = |name: &str, x: i32, more: &str| format!("<c d=\"{name}\"><o {more} r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\"/></o></c>");
        let text = [
            "<vehicle><bodies><body><components>".to_string(),
            c("motor", 4, ""),
            c("propeller", 0, ""),
            c("battery", 9, ""),
            c("engine", 2, "max_force_scale=\"0.5\""),
            c("pitched", 6, "blade_count=\"6\""),
            "</components></body></bodies></vehicle>".to_string(),
        ]
        .concat();
        let plan = crate::blueprint::Blueprint::parse(&text).unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        assert!(!logic.sonars());
        let drive = logic.drive_mut();
        drive.motors[0].state.rotations_per_second = -5.0;
        drive.engines[0].state.rps = 8.0;
        drive.propellers[0].state.prop_vel = 2.0;
        drive.propellers[1].state.prop_vel = 2.0;
        let scale = drive.engines[0].params.size;
        let noises: Vec<_> = logic.acoustic_sources().map(|n| (n.at, n.strength, n.off_centre)).collect();
        let expected = [(1.0, 30.0), (0.0, 0.5), (0.5, scale * 8.0 / 10000.0), (1.5, 0.75 * 0.5)];
        assert_eq!(noises, expected.map(|(x, s)| ([x, 0.0, 0.0], s, false)));
        assert!(scale > 0.0);
    }

    #[test]
    fn an_invalid_sonar_step_b_clears_both_output_composites() {
        let mut catalog = Catalog::empty();
        catalog.insert(
            "part",
            one(
                CLASS_SONAR,
                vec![
                    node(false, ON_OFF, [0, 0, 0]),
                    node(false, ON_OFF, [1, 0, 0]),
                    node(true, COMPOSITE, [2, 0, 0]),
                    node(true, COMPOSITE, [3, 0, 0]),
                ],
            ),
        );
        let mut logic = alone_and_on(&mut catalog);
        let places = logic.misc().list[0].places.clone();
        {
            let composites = &mut logic.values_mut().2;
            composites[places[2] as usize] = Composite { bools: 0xA5, numbers: [17.0; 32] };
            composites[places[3] as usize] = Composite { bools: 0x5A, numbers: [-3.0; 32] };
        }

        assert!(logic.tick(), "clearing nonzero outputs reaches the client state");
        let composites = &logic.values().2;
        assert_eq!(composites[places[2] as usize], Composite::default());
        assert_eq!(composites[places[3] as usize], Composite::default());
    }

    /// A world of fish for the finder and the pot: still water at `water`,
    /// the floor `floor` metres below whatever asks (or none), fish at
    /// their places and the clock at `tick`.
    struct Pond {
        water: f64,
        floor: Option<Hit>,
        fish: Vec<(u32, [f64; 3])>,
        tick: u32,
    }

    impl Sensing for Pond {
        fn clock(&self) -> crate::logic::sensor::Clock {
            crate::logic::sensor::Clock { elapsed: self.tick, ..Default::default() }
        }
        fn water_height(&self, _x: f64, _z: f64) -> f64 {
            self.water
        }
        fn ray(&self, _from: [f64; 3], _direction: [f64; 3], length: f64) -> Option<Hit> {
            self.floor.filter(|h| h.distance <= length)
        }
        fn fish_near(&self, at: [f64; 3], radius: f32) -> Vec<u32> {
            let mut w = crate::fish::Wildlife::new();
            for (id, p) in &self.fish {
                w.next_id = *id;
                w.add(0, 0, *p, [0.0, 0.0, 1.0], 1.0);
            }
            w.near(at, radius)
        }
        fn fish_position(&self, id: u32) -> Option<[f64; 3]> {
            self.fish.iter().find(|(i, _)| *i == id).map(|(_, p)| *p)
        }
    }

    impl Surroundings for Pond {
        fn ray(&self, _from: [f64; 3], _direction: [f32; 3], _length: f32) -> Option<crate::drive::wheel::Contact> {
            None
        }

        fn water(&self, _x: f64, _z: f64) -> f64 {
            self.water
        }

        fn sensing(&self) -> &dyn Sensing {
            self
        }
    }

    fn finder(range: f32) -> (Logic, Vec<u32>) {
        let mut catalog = Catalog::empty();
        let mut def = one(CLASS_FISH_FINDER, vec![node(false, ON_OFF, [0; 3]), node(true, COMPOSITE, [0; 3])]);
        def.radar_range = range;
        catalog.insert("part", def);
        let mut logic = alone_and_on(&mut catalog);
        logic.set_infinite_batteries(true);
        let places = logic.misc().list[0].places.clone();
        (logic, places)
    }

    /// `sub_14036A530`: every 60 ticks the finder under water reads one
    /// fish within its range, picked by `(tick / 60) % count`: bearing
    /// `acos(z / d) / 2 pi` (negative to -x), the distance across and the
    /// depth below it.
    #[test]
    fn a_fish_finder_reads_bearing_distance_and_depth_of_a_fish_every_60_ticks() {
        let (mut logic, places) = finder(100.0);
        let frame = BodyFrame::new([0.0, -2.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        let mut pond = Pond { water: 0.0, floor: None, fish: vec![(7, [-3.0, -6.0, 4.0])], tick: 120 };
        logic.tick_bodies(Some((&[frame], &pond)), false);
        let c = logic.composite(places[1]).clone();
        assert_eq!(c.bools, 1);
        let expected = -(0.8f32.acos() / 6.283_185_5);
        assert!((c.numbers[0] - expected).abs() < 1e-6, "{}", c.numbers[0]);
        assert!((c.numbers[1] - 5.0).abs() < 1e-6);
        assert!((c.numbers[2] - 4.0).abs() < 1e-6);
        // It keeps what it read for 59 ticks, even with the fish gone.
        pond.fish.clear();
        for _ in 0..59 {
            pond.tick += 1;
            logic.tick_bodies(Some((&[frame], &pond)), false);
        }
        assert_eq!(logic.composite(places[1]).bools, 1);
        pond.tick += 1;
        logic.tick_bodies(Some((&[frame], &pond)), false);
        assert_eq!(*logic.composite(places[1]), Composite::default(), "the 61st tick looks again and finds none");
        // Out of the water it reads nothing (`2 (0.25 - depth) >= 0.1`).
        let dry = BodyFrame::new([0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        pond.fish = vec![(1, [0.0, -1.0, 5.0])];
        for _ in 0..60 {
            pond.tick += 1;
            logic.tick_bodies(Some((&[dry], &pond)), false);
        }
        assert_eq!(logic.composite(places[1]).bools, 0);
        // Off, it is cleared at once.
        logic.values_mut().0[places[0] as usize] = false;
        logic.tick_bodies(Some((&[frame], &pond)), false);
        assert_eq!(*logic.composite(places[1]), Composite::default());
    }

    #[test]
    fn a_fish_finder_draws_its_range_times_a_hundred_thousandth() {
        let (mut logic, places) = finder(100.0);
        logic.set_infinite_batteries(false);
        logic.tick();
        let Work::FishFinder { countdown, .. } = work(&logic) else { panic!() };
        assert_eq!(countdown, 1, "no power: it does not count down");
        assert_eq!(logic.composite(places[1]).bools, 0);
        logic.set_infinite_batteries(true);
        logic.tick();
        assert!(matches!(work(&logic), Work::FishFinder { countdown: 60, looks: true, .. }));
        logic.tick();
        assert!(matches!(work(&logic), Work::FishFinder { countdown: 59, looks: false, .. }));
    }

    fn pot() -> (Logic, Vec<u32>) {
        let mut catalog = Catalog::empty();
        let mut def = one(CLASS_LOBSTER_POT, vec![node(false, ON_OFF, [0; 3]), node(true, NUMBER, [0; 3])]);
        def.max_item_capacity = 16;
        catalog.insert("part", def);
        let plan = crate::blueprint::Blueprint::parse("<vehicle><bodies><body><components><c d=\"part\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body></bodies></vehicle>").unwrap();
        let logic = Logic::of(&plan, &mut catalog);
        let places = logic.misc().list[0].places.clone();
        (logic, places)
    }

    fn pot_of(logic: &Logic) -> Pot {
        let Work::LobsterPot(pot) = work(logic) else { panic!() };
        *pot
    }

    /// `sub_14036BF20`, closed: a pot 10 m or more under water and with
    /// the floor within 5 m below catches a crab of its place every 14400
    /// ticks, one more of its kind and event 194 for the clients.
    #[test]
    fn a_closed_pot_on_the_floor_catches_a_crab_every_14400_ticks() {
        let (mut logic, places) = pot();
        let frame = BodyFrame::new([0.0, -20.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        let mut pond = Pond { water: 0.0, floor: Some(Hit { distance: 1.0, vehicle: None }), fish: vec![], tick: 1000 };
        logic.tick_bodies(Some((&[frame], &pond)), false);
        assert_eq!(pot_of(&logic).last, 1000, "the first tick only notes the clock");
        pond.tick += 14_400;
        logic.tick_bodies(Some((&[frame], &pond)), false);
        let p = pot_of(&logic);
        assert_eq!((p.held(), p.ticks, p.catching), (1, 1, true));
        let catches = logic.take_catches();
        let [Catch::Caught { body: 0, voxel: [0, 0, 0], kind }] = catches[..] else { panic!("{catches:?}") };
        assert!((crate::fish::FIRST_CRAB..67).contains(&kind));
        assert_eq!(p.counts[kind as usize], 1);
        assert_eq!(logic.number(places[1]), 1.0);
        // Shallow, or with a vehicle under it, it catches nothing.
        let shallow = BodyFrame::new([0.0, -5.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        pond.tick += 14_401;
        logic.tick_bodies(Some((&[shallow], &pond)), false);
        assert!(!pot_of(&logic).catching);
        pond.floor = Some(Hit { distance: 1.0, vehicle: Some(9) });
        pond.tick += 14_401;
        logic.tick_bodies(Some((&[frame], &pond)), false);
        assert!(!pot_of(&logic).catching);
        assert_eq!(pot_of(&logic).held(), 1);
        assert!(logic.take_catches().is_empty());
        // Its state: last_active_tick, current_tick, the slots, the counts.
        let mut state = vec![0u8; 121];
        logic.misc().write_state(0, &mut state, &logic.values().0, &logic.values().1, &logic.values().2, &logic.drive().power);
        assert_eq!(u32::from_le_bytes(state[4..8].try_into().unwrap()), pond.tick);
        assert_eq!(&state[21..25], &1.0f32.to_le_bytes());
        let at = 25 + 4 * (kind as usize - 43);
        assert_eq!(u32::from_le_bytes(state[at..at + 4].try_into().unwrap()), 1);
    }

    /// Open, after 30 ticks it lets the kind it holds fewest of go, 0.625
    /// above its origin, as the request `spawn_fish`.
    #[test]
    fn an_open_pot_lets_one_go_every_30_ticks() {
        let (mut logic, places) = pot();
        let mut state = vec![0u8; 121];
        state[4..8].copy_from_slice(&5u32.to_le_bytes());
        state[8..12].copy_from_slice(&1u32.to_le_bytes());
        state[25 + 4 * 2..25 + 4 * 3].copy_from_slice(&3u32.to_le_bytes());
        state[25 + 4 * 5..25 + 4 * 6].copy_from_slice(&1u32.to_le_bytes());
        logic.seed_misc(&[(0, 121)], &state);
        assert_eq!(pot_of(&logic).held(), 4);
        logic.values_mut().0[places[0] as usize] = true;
        let frame = BodyFrame::new([10.0, -20.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        let mut pond = Pond { water: 0.0, floor: None, fish: vec![], tick: 5 + 29 };
        logic.tick_bodies(Some((&[frame], &pond)), false);
        assert!(logic.take_catches().is_empty(), "30 is not past 30");
        pond.tick += 1;
        logic.tick_bodies(Some((&[frame], &pond)), false);
        let catches = logic.take_catches();
        let [Catch::Released { kind: 48, at, heading }] = catches[..] else { panic!("{catches:?}") };
        assert_eq!(at, [10.0, -19.375, 0.0]);
        let len = heading.iter().map(|v| v * v).sum::<f32>();
        assert!((len - 1.0).abs() < 1e-5);
        assert_eq!(pot_of(&logic).held(), 3);
        assert_eq!(logic.number(places[1]), 3.0);
    }

    /// `sub_140605680`: a hand takes the scarcest kind out as its item and
    /// puts crabs and lobsters in while there is room.
    #[test]
    fn a_hand_takes_the_scarcest_out_of_a_pot_and_puts_crabs_in() {
        let (mut logic, places) = pot();
        assert_eq!(logic.load_fish(0, [0, 0, 0], 0, true), Some(None), "an empty pot gives nothing");
        assert_eq!(logic.load_fish(0, [0, 0, 0], 100, false), Some(None), "a fish is no crab");
        assert_eq!(logic.load_fish(0, [0, 0, 0], 130, false), Some(Some(0)));
        assert_eq!(logic.load_fish(0, [0, 0, 0], 130, false), Some(Some(0)));
        assert_eq!(logic.load_fish(0, [0, 0, 0], 126, false), Some(Some(0)));
        assert_eq!(logic.number(places[1]), 3.0);
        assert_eq!(logic.load_fish(0, [0, 0, 0], 5, true), Some(None), "a full hand takes nothing");
        assert_eq!(logic.load_fish(0, [0, 0, 0], 0, true), Some(Some(126)));
        assert_eq!(logic.load_fish(0, [0, 0, 0], 0, true), Some(Some(130)));
        assert_eq!(logic.load_fish(1, [0, 0, 0], 0, true), None, "no pot on that body");
        for _ in 0..15 {
            logic.load_fish(0, [0, 0, 0], 125, false);
        }
        assert_eq!(pot_of(&logic).held(), 16);
        assert_eq!(logic.load_fish(0, [0, 0, 0], 125, false), Some(None), "full");
    }

    #[test]
    fn the_pots_fields_are_where_the_class_table_has_them() {
        assert_eq!(field_at(CLASS_LOBSTER_POT, "last_active_tick"), Some(4));
        assert_eq!(field_at(CLASS_LOBSTER_POT, "current_tick"), Some(8));
        assert_eq!(field_at(CLASS_LOBSTER_POT, "c_bc"), Some(25));
        assert_eq!(field_at(CLASS_LOBSTER_POT, "c_st"), Some(117));
    }

    /// `sub_1403623D0`, drill driver without a rod: its speed decays by
    /// 0.99 a tick, is the shaft's when a shaft is joined, clamped to +-5,
    /// and is its output; nothing is clamped or anchored.
    #[test]
    fn an_oil_rig_driver_turns_with_its_shaft_and_nothing_holds_a_rod() {
        let mut catalog = Catalog::empty();
        let nodes = vec![
            node(false, ON_OFF, [0; 3]),
            node(false, ON_OFF, [0; 3]),
            node(true, ON_OFF, [0; 3]),
            node(true, ON_OFF, [0; 3]),
            node(false, NUMBER, [0; 3]),
            node(true, NUMBER, [0; 3]),
            node(true, NUMBER, [0; 3]),
        ];
        catalog.insert("part", ComponentDefinition { oil_component_type: 3, ..one(CLASS_OIL_RIG, nodes) });
        let plan = crate::blueprint::Blueprint::parse("<vehicle><bodies><body><components><c d=\"part\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body></bodies></vehicle>").unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        let places = logic.misc().list[0].places.clone();
        assert_eq!(places.len(), 7);
        logic.values_mut().0[places[2] as usize] = true;
        let mut net = crate::drive::torque::Net::new(&[0], 1);
        let mut parts = logic.misc().clone();
        parts.set_torque(0, 0);
        if let Work::OilRig { rps, .. } = &mut parts.list[0].work {
            *rps = 10.0;
        }
        let (bools, numbers, _) = logic.values_mut();
        // Joined to nothing it keeps its own speed: 10 * 0.99, clamped.
        net.slots[0].island = crate::drive::torque::NONE;
        parts.tick_oil(0, bools, numbers, &mut net, 0);
        assert_eq!(numbers[places[5] as usize], 5.0);
        assert!(!bools[places[2] as usize], "nothing is clamped");
        // On a shaft it proposes its speed with weight 5000 and takes the
        // shaft's.
        net.slots[0].island = 0;
        net.slots[0].flow = 2.5;
        parts.tick_oil(0, bools, numbers, &mut net, 0);
        assert_eq!((net.slots[0].mass, net.slots[0].demand), (5000.0, 5.0f32 * 0.99));
        assert_eq!(numbers[places[5] as usize], 2.5);
        // Damaged it slows by 0.9.
        net.slots[0].island = crate::drive::torque::NONE;
        parts.tick_oil(0, bools, numbers, &mut net, 1);
        assert_eq!(numbers[places[5] as usize], 2.5 * 0.9);
        assert_eq!(state_len(CLASS_OIL_RIG), 365);
        assert_eq!(field_at(CLASS_OIL_RIG, "rps"), Some(100));
    }

    #[test]
    fn a_data_logger_writes_what_its_links_carry() {
        let mut catalog = Catalog::empty();
        catalog.insert("part", one(CLASS_DATA_LOGGER, vec![node(false, ON_OFF, [0; 3]), node(false, NUMBER, [0; 3])]));
        let mut logic = with_button(&mut catalog);
        assert_eq!(logic.loose_links, 0);
        logic.set_infinite_batteries(true);
        logic.press([3, 0, 0], [0.0; 3], true, false);
        for _ in 0..2 {
            logic.tick();
        }
        let mut state = [0u8; 17];
        logic.misc().write_state(0, &mut state, &logic.values().0, &logic.values().1, &logic.values().2, &logic.drive().power);
        assert_eq!(state[8], 1);
    }
}
