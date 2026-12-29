//! Steam engines: class 53 (`c_scene_vehicle_component_steam`, vtable
//! 0x140997D70), one class for boilers, condensers, turbines, pistons,
//! fireboxes, furnaces, the coal hoppers, ducts and funnels, the mineral
//! parts and the water extractor (`steam_component_type`, def+11412).
//! `reference/notes/steam.md` has what was read.
//!
//! * The binder (`sub_14031E9E0`, vt+24) gives each part five fluid
//!   connections (`comp+456`, `+512`, `+568`, `+624`, `+680`), three number
//!   outputs (`+736`, `+792`, `+848`), an on/off input (`+896`), an
//!   electric connection (`+936`), two torque connections (`+1008`,
//!   `+1088`) and six volumes of fluid (`+1328`, `+1404`, `+1480`, `+1556`,
//!   `+1632`, `+1708`), whose capacities depend on the type.
//! * The loader joins the parts into two kinds of networks
//!   (`sub_1403C5570`): those that hold coal and ore ([`CIsland`], through
//!   `coal` couplings; `sub_1403C58F0`) and the pistons ([`PIsland`],
//!   through `steam_piston` couplings; `sub_1403C5A40`).
//! * At the spawn the boiler and the condenser are filled with water
//!   (`sub_1403C85E0`, [`Part::fill`]).
//! * Each tick every part does what its type does (vt+856,
//!   `sub_14031F410`, [`Steam::tick`]); afterwards the pistons' networks
//!   turn (`sub_1403DC680`, [`Steam::settle`]).
//!
//! What moves fluid between a part's volumes and the vehicle's pipes is
//! the fluid networks' (`sub_1402015F0`, `sub_1402027B0`), which this
//! module asks through [`Pipes`]. [`crate::fluid::net::SteamPipes`] binds
//! the five ports to the vehicle's fluid islands.
//!
//! The parts that take in or hand out objects of the world leave that to
//! `sw-server`: a funnel's pieces ([`Steam::requests`]), a vacuum's sensor
//! ([`VacuumSensor`], the world's pass), a hopper's intake box
//! ([`Part::intake`]), a drill's sensor ([`Steam::drills`],
//! `crate::minerals`). Not ported (see the note): a drill's contact object, the train piston 10's attached-part tick
//! (its bind capacities are modeled), and the sounds, particles and the
//! fire a damaged firebox starts.

use crate::hash::HashMap;
use std::sync::Arc;

use crate::blueprint::{BodyPlan, Blueprint, ComponentPlan};
use crate::definition::{Catalog, ComponentDefinition};
use crate::drive::torque;
use crate::drive::{BodyFrame, Electricity, Push};
use crate::space::Wake;

pub const CLASS_STEAM: u32 = 53;

/// `steam_component_type`s (`rom/data/definitions`).
pub const BOILER: u32 = 0;
pub const CONDENSER: u32 = 1;
pub const TURBINE: u32 = 2;
pub const PISTON: u32 = 3;
pub const FIREBOX: u32 = 4;
pub const HOPPER: u32 = 5;
pub const FUNNEL: u32 = 6;
pub const DUCT: u32 = 7;
pub const CONVERTER: u32 = 8;
pub const TRAIN_PISTON: u32 = 10;
pub const VACUUM: u32 = 13;
pub const DRILL: u32 = 9;
pub const FURNACE_ELECTRIC: u32 = 11;
pub const FURNACE_INDUSTRIAL: u32 = 12;
pub const EXTRACTOR: u32 = 15;

/// No connection, no network.
pub const NONE: u32 = u32::MAX;

/// Kinds of fluid (`vehicle_state_layout.md` 1.1).
pub const FLUIDS: usize = 13;
pub const WATER: usize = 0;
pub const DIESEL: usize = 1;
pub const CO2: usize = 4;
pub const STEAM: usize = 7;
pub const OXYGEN: usize = 10;
/// Which kinds are liquid (`sub_140200490`).
const LIQUID: [bool; FLUIDS] = [true, true, true, false, false, true, true, false, true, true, false, false, false];
/// The masks of fluids a connection moves (`sub_1400CE230` / `sub_1400CE270`).
pub const ALL: u32 = u32::MAX;
pub const ONLY_WATER: u32 = 1 << WATER;
pub const ONLY_STEAM: u32 = 1 << STEAM;
/// The level and the room of the pressure rule (`sub_140200310`,
/// `sub_1402003B0`).
const TOP: f32 = 60.0;
const ROOM: f32 = 8.0;

/// A body of fluid: the original's volume object (`V+8` capacity, `V+12`
/// thirteen amounts, `V+64` total, `V+68` temperature, `V+72` radiation).
///
/// BOUNDARY: the same as `fluid::Volume` of the fluid networks' port
/// (branch `pkg-fluids`), field for field and method for method; once that
/// is in, this type is to become `pub use crate::fluid::Volume`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Volume {
    pub cap: f32,
    pub vol: [f32; FLUIDS],
    pub total: f32,
    pub temp: f32,
    pub rad: f32,
}

impl Default for Volume {
    fn default() -> Volume {
        Volume::empty(0.0)
    }
}

impl Volume {
    /// Empty, at 20 degrees, as every volume is made.
    pub const fn empty(cap: f32) -> Volume {
        Volume { cap, vol: [0.0; FLUIDS], total: 0.0, temp: 20.0, rad: 0.0 }
    }

    /// The liquids in it (`sub_140200490`).
    pub fn liquid(&self) -> f32 {
        (0..FLUIDS).filter(|i| LIQUID[*i]).fold(0.0, |sum, i| sum + self.vol[i])
    }

    /// The gases in it (`sub_140200510`).
    pub fn gas(&self) -> f32 {
        (0..FLUIDS).filter(|i| !LIQUID[*i]).fold(0.0, |sum, i| sum + self.vol[i])
    }

    /// The total anew from the amounts, in their order (`sub_140200590`).
    pub fn recount(&mut self) {
        self.total = self.vol.iter().fold(0.0, |sum, v| sum + v);
    }

    /// `P(V)` (`sub_140200310`).
    pub fn push(&self) -> f32 {
        if self.cap <= ROOM {
            return self.total;
        }
        let (liquid, gas) = (self.liquid(), self.gas());
        gas * (ROOM / (self.cap - liquid)).min(1.0) + ((liquid * 0.5 * ROOM) / (self.cap * TOP)).max(liquid - (self.cap - ROOM))
    }

    /// `h(V)` (`sub_1402003B0`): the pressure in atmospheres.
    pub fn level(&self) -> f32 {
        if self.cap > ROOM {
            self.push() * TOP * 0.125
        } else {
            self.total * TOP / self.cap
        }
    }

    /// Water boils above 100 degrees and steam condenses below
    /// (`sub_140200200`) **[D]**: a tenth of the steam at most, and a
    /// thousandth of the degrees under 100, turns to water and warms the
    /// volume; above 100 the water (fresh and sea, by their shares) turns to
    /// steam by a thousandth of the degrees over and cools it. The total
    /// stays as it was.
    pub fn boil(&mut self) {
        let t = self.temp;
        if t < 100.0 {
            let steam = self.vol[STEAM];
            if steam > 0.0 {
                let x = (steam * 0.1).min((100.0 - t) * 0.001);
                self.vol[STEAM] = steam - x;
                self.vol[WATER] += x;
                self.temp = (x / self.total) * 0.01 + t;
            }
        } else {
            let (water, sea) = (self.vol[WATER], self.vol[6]);
            if water > 0.0 || sea > 0.0 {
                let x = (sea + water).min((t - 100.0) * 0.001);
                self.vol[STEAM] += x;
                self.vol[6] = sea - (1.0 - water / (sea + water)) * x;
                self.temp = t - (x / self.total) * 0.01;
                self.vol[WATER] = water - (water / (sea + water)) * x;
            }
        }
    }
}

/// Moves `rate` of every fluid but `keep` from `from` into `to`, as far as
/// `to` has room (`sub_140200C90`) **[D]**: fluid after fluid, in their
/// order, each taking from what room is left.
pub fn convert(from: &mut Volume, to: &mut Volume, keep: usize, rate: f32) {
    let mut room = to.cap - to.total;
    for i in (0..FLUIDS).filter(|i| *i != keep) {
        let x = room.min(rate * from.vol[i]);
        room -= x;
        to.vol[i] += x;
        from.vol[i] -= x;
    }
    to.recount();
    from.recount();
}

/// The vehicle's fluid networks, as a part's tick sees them. Slots are
/// the places of fluid connections in the vehicle's list of them.
///
/// [`crate::fluid::net::SteamPipes`] delegates to `fluid::to_volume` and
/// `fluid::between` over the vehicle's islands and slots.
pub trait Pipes {
    /// Whether the connection is on a network (`sub_140201070`: `slot+32`).
    fn joined(&self, slot: u32) -> bool;
    /// The connection's network and a volume of the part
    /// (`sub_1402015F0(slot, w, head, opening, no_back, no_fwd, mask)`):
    /// what moved.
    fn to_volume(&mut self, slot: u32, w: &mut Volume, head: f32, opening: f32, no_back: bool, no_fwd: bool, mask: u32) -> Volume;
    /// Two of the part's connections, as a pump or a valve
    /// (`sub_1402027B0(a, b, head, opening, one_way, mask)`): what moved.
    fn between(&mut self, a: u32, b: u32, head: f32, opening: f32, one_way: bool, mask: u32) -> Volume;
}

/// No fluid networks: nothing is joined, nothing moves.
#[derive(Debug, Clone, Copy, Default)]
pub struct Dry;

impl Pipes for Dry {
    fn joined(&self, _slot: u32) -> bool {
        false
    }
    fn to_volume(&mut self, _slot: u32, _w: &mut Volume, _head: f32, _opening: f32, _no_back: bool, _no_fwd: bool, _mask: u32) -> Volume {
        Volume::default()
    }
    fn between(&mut self, _a: u32, _b: u32, _head: f32, _opening: f32, _one_way: bool, _mask: u32) -> Volume {
        Volume::default()
    }
}

/// The parts that hold coal and ore, joined by their chutes (0x148 bytes;
/// `vehicle_state_layout.md` 2.5): how much they hold together
/// (`+0`: the voxels of the hoppers and ducts, 10 for each firebox;
/// `sub_1403C58F0`) and how many pieces of each of 81 kinds they hold
/// (`+4..`; the first coal, the last ice), which the vehicle's state has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CIsland {
    pub capacity: i32,
    pub counts: [i32; 81],
}

impl CIsland {
    /// Every piece (`sub_14031B1D0`).
    pub fn pieces(&self) -> i32 {
        self.counts.iter().fold(0i32, |sum, c| sum.wrapping_add(*c))
    }

    /// The pieces of the first twelve kinds (`sub_14031B360`), what a
    /// hopper shows as its fill.
    pub fn solid(&self) -> i32 {
        self.counts[..12].iter().fold(0i32, |sum, c| sum.wrapping_add(*c))
    }
}

/// Coal (`+4`), and ice (`+324`), which the water extractor melts.
pub const COAL: usize = 0;
pub const ICE: usize = 80;

/// Pistons coupled to each other (12 bytes, `p_island_%u`): where in its
/// turn the crank is (0 to 1), its turns a second, and the push gathered
/// this tick.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PIsland {
    pub phase: f32,
    pub rps: f32,
    pub force: f32,
}

impl PIsland {
    /// After every part's tick (`sub_1403DC680`, its last loop) **[D]**.
    pub fn settle(&mut self) {
        let rps = ((self.force + self.rps) * 0.99).max(-10.0).min(10.0);
        self.rps = rps;
        self.force = 0.0;
        let phase = (rps / 60.0 + self.phase) - 0.0;
        self.phase = (phase - phase.floor()) + 0.0;
    }
}

/// The temperature a part drifts toward: the air around it, looked at
/// every 16 ticks and blended in over 16 (`sub_1406EB6F0`,
/// `sub_1406EB740`; `world_sensors.md` 3.1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blend {
    pub current: f32,
    target: f32,
    start: f32,
    delta: f32,
    count: u32,
}

impl Default for Blend {
    fn default() -> Blend {
        Blend { current: 20.0, target: 20.0, start: 20.0, delta: 0.0, count: 0 }
    }
}

impl Blend {
    pub fn set(&mut self, v: f32) {
        if v != self.target {
            if (v - self.target).abs() > 0.1 {
                self.count = 0;
            }
            self.target = v;
            self.start = self.current;
            self.delta = v - self.current;
        }
    }

    pub fn update(&mut self) {
        if self.delta.abs() > 0.001 && self.count <= 16 {
            if self.count != 0 {
                self.current = self.start + self.count as f32 * self.delta / 16.0;
            }
            self.count += 1;
        } else {
            self.current = self.target;
            self.delta = 0.0;
            self.count = 0;
        }
    }
}

/// `sub_14070A2B0`: `a + (b - a) * t`.
fn lerp(a: f32, b: f32, t: f32) -> f32 {
    (b - a) * t + a
}

/// `sub_140708430(x, low, high)`: `fminf(fmaxf(x, low), high)`.
fn bounded(x: f32, low: f32, high: f32) -> f32 {
    x.max(low).min(high)
}

/// The original's 0..1 bound of the damage factor
/// (`if d > 0 { if d >= 1 {1} else {d} } else {0}`).
fn opened(d: f32) -> f32 {
    if d > 0.0 {
        if d >= 1.0 { 1.0 } else { d }
    } else {
        0.0
    }
}

/// One part of a steam engine.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    pub kind: u32,
    /// `def+184`.
    pub voxels: u32,
    /// `comp+8`, as the vehicle's damage hands it on.
    pub damage: u32,
    /// Its fluid connections in the vehicle's list of them; [`NONE`] until
    /// the fluid networks give them.
    pub fluid: [u32; 5],
    /// The places of its on/off input and number outputs in the vehicle's
    /// lists of values.
    pub bool_in: u32,
    pub outputs: [u32; 3],
    /// Its torque connections in the vehicle's torque net, its electric
    /// connection in the vehicle's grid.
    pub torque: [u32; 2],
    pub electric: u32,
    /// `comp+1328`, `+1404`, `+1480`, `+1556`, `+1632`, `+1708`.
    pub v: [Volume; 6],
    /// Its networks, [`NONE`] for none.
    pub c: u32,
    pub p: u32,
    /// `fluid_fill` (`comp+1320`), `starting_rotation` (`comp+2784`).
    pub fluid_fill: f32,
    pub starting_rotation: f32,
    /// The other settings the builder gives (`sub_140325660`, flag 1)
    /// **[D]**: `coal_fill` (`comp+1868`, 1 when left out, bounded to
    /// 0..1; nothing was found that reads it), `ore_filter` and
    /// `ore_filter_1` (`+1840`, `+1848`, all bits when left out: the
    /// kinds a hopper's intake and a funnel let through), `convert_type`
    /// (`+1856`, the mineral converter's recipe).
    pub coal_fill: f32,
    pub ore_filter: [u64; 2],
    pub convert_type: u32,
    /// `comp+1864`: recipe timer, incremented to at most 32000 while
    /// its coal/ore island is nonempty.
    pub convert_timer: u32,
    /// The raw component voxel and its place in the blueprint; event 29
    /// names the voxel, not the metric `position`.
    pub body_index: u32,
    pub component_index: u32,
    pub voxel_position: [i32; 3],
    /// `comp+1968`: set when a firebox or furnace hotter than 150 degrees
    /// is damaged, cleared with the fire when it is repaired
    /// ([`Part::set_damage`]); its step C clears it and puts the part on
    /// the list of what catches fire (`Logic::gather_ignitions`).
    pub hot_damage: bool,
    /// The state's writer bounds both volumes' temperatures after it has
    /// written them ([`write_volume`]): set by a write, the bound is put
    /// on the live part before its next tick.
    clamp_due: std::cell::Cell<bool>,
    /// `fluid_spawner_pending` (`comp+1324`).
    pub spawner_pending: bool,
    /// `coal_render_level` (`+1808`), `coal_life` (`+1860`),
    /// `ignition_counter` (`+1876`), `temperature` (`+1880`), `fire`
    /// (`+1969`).
    pub coal_render_level: f32,
    pub coal_life: f32,
    pub ignition: u32,
    pub temperature: f32,
    pub fire: bool,
    /// A turbine's speed (`+1784`).
    pub speed: f32,
    /// What it drifts toward (`+1920`).
    pub blend: Blend,
    /// Where it is, from the origin of the vehicle's grid.
    pub position: [f32; 3],
    /// The vehicle's compartment it is in (`comp+440` of v1.15.33),
    /// [`NONE`] for none.
    pub compartment: u32,
    /// A train piston's (type 10) island of wheels (`+2792`,
    /// `crate::logic::rail_wheels::Island`), [`NONE`] for none; its two
    /// phase latches (`+2800`, `+2801`) and its definition's
    /// `force_emitter_max_force` (`def+2072`).
    pub train: u32,
    pub train_latch: [bool; 2],
    pub train_force: f32,
    /// How it sits in its body (its rotation and mirror bits): what its
    /// own axes are in the body.
    pub mount: crate::drive::Mount,
    /// A funnel's "in" coupling: something joined there, a steam part
    /// joined there ([`Steam::fed`]).
    pub fed: (bool, bool),
    /// A funnel's countdown to its next piece (`comp+1824`), how open it is
    /// (`+1828`) and its mix of ore over fish (`+1832`).
    pub funnel_timer: f32,
    pub funnel_open: f32,
    pub funnel_mix: f32,
    /// A coal vacuum's sensor in the world (`comp+2808`, 0x48 bytes,
    /// `sub_1403246A0`), while it works.
    pub vacuum: Option<VacuumSensor>,
    /// A hopper's intake box (its trigger zone, `sub_140223140`, made in
    /// case 5), in metres in the vehicle's grid: the layer of one voxel on
    /// top of its definition's bounds (`voxel_min - 0.5 .. voxel_max +
    /// 0.5` across, `voxel_max.y + 0.5 .. + 1.5` up), turned as it sits.
    pub intake: Option<[[f32; 3]; 2]>,
    /// `def+2072` (`force_emitter_max_force` in the ROM): the weight a
    /// drill turns its shaft with.
    pub weight: f32,
    /// A drill's sensor (`comp+1264`): its segment in the world (`+8`),
    /// whether its tip was in a deposit (`+56`), and how far the bit has
    /// turned (`comp+1872`).
    pub drill_tip: Option<([f64; 3], [f64; 3])>,
    /// When its sensor was made, among all vehicles' drills (its place in
    /// the world's ring `game+761640`, which the original appends to).
    pub drill_serial: u64,
    pub drill_hit: bool,
    pub drill_turn: f32,
}

/// A working coal vacuum's mouth, which the world's pass looks through
/// ([`VacuumSensor`] is what the original keeps in its list `a16+816`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VacuumSensor {
    /// When it was made, among all vehicles' (the place in the world's
    /// list, which the original appends to).
    pub serial: u64,
    /// The segment it looks along, in the world: from half a metre out of
    /// the vacuum along its own up to three quarters (`+0`, `+24`).
    pub start: [f64; 3],
    pub end: [f64; 3],
    /// `+68`: the last piece it took in was ore or coal (below 13).
    pub small: bool,
}

/// The drills' sensors' serials, across vehicles.
static DRILL_SERIAL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// The sensors' serials, across vehicles.
static VACUUM_SERIAL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

impl Part {
    /// A part as bound (`sub_14031E9E0`) **[D]**: the capacities of its
    /// volumes by its type.
    pub fn new(definition: &ComponentDefinition, fluid_fill: f32, starting_rotation: f32) -> Part {
        let kind = definition.steam_component_type;
        let voxels = definition.voxels.len() as u32;
        let n = voxels as i32 as f32;
        let mut caps = [0.0f32; 6];
        match kind {
            0 | 1 | 8 => {
                caps[0] = n * 0.1;
                caps[1] = n;
            }
            3 => {
                caps[0] = n * 0.0015;
                caps[1] = n * 0.0015;
            }
            4 | 11 | 12 => {
                caps[0] = 4.0;
                caps[1] = 4.0;
                caps[4] = 4.0;
                caps[5] = 4.0;
            }
            TRAIN_PISTON => {
                // sub_14031E9E0 scales the four train-piston volumes by
                // def+2072, the definition's force_emitter_max_force.
                let scale = definition.drive.force_emitter_max_force;
                caps[0] = n * 0.03 * scale;
                caps[1] = n * 0.12 * scale;
                caps[2] = n * 0.03 * scale;
                caps[3] = n * 0.12 * scale;
            }
            15 => caps[0] = n * 0.1,
            _ => {}
        }
        Part {
            kind,
            voxels,
            damage: 0,
            fluid: [NONE; 5],
            bool_in: NONE,
            outputs: [NONE; 3],
            torque: [NONE; 2],
            electric: NONE,
            v: caps.map(Volume::empty),
            c: NONE,
            p: NONE,
            // The reader bounds them to 0..1 (`sub_140325660`).
            fluid_fill: bounded(fluid_fill, 0.0, 1.0),
            starting_rotation,
            coal_fill: 1.0,
            ore_filter: [u64::MAX; 2],
            convert_type: 0,
            convert_timer: 0,
            body_index: 0,
            component_index: 0,
            voxel_position: [0; 3],
            hot_damage: false,
            clamp_due: std::cell::Cell::new(false),
            spawner_pending: true,
            coal_render_level: 0.0,
            coal_life: 0.0,
            ignition: 0,
            temperature: 20.0,
            fire: false,
            speed: 0.0,
            blend: Blend::default(),
            position: [0.0; 3],
            compartment: NONE,
            train: NONE,
            train_latch: [false; 2],
            train_force: definition.drive.force_emitter_max_force,
            mount: crate::drive::Mount::new([0; 3], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]),
            fed: (false, false),
            funnel_timer: 0.0,
            funnel_open: 0.0,
            funnel_mix: 0.0,
            vacuum: None,
            intake: None,
            weight: definition.drive.force_emitter_max_force,
            drill_tip: None,
            drill_serial: 0,
            drill_hit: false,
            drill_turn: 0.0,
        }
    }

    /// The spawn's fill (`sub_1403C85E0`, its class-53 part) **[D]**: a
    /// boiler's drum with `fluid_fill` of water and its hot side full; a
    /// condenser's hot side full.
    pub fn fill(&mut self) {
        if !self.spawner_pending {
            return;
        }
        match self.kind {
            BOILER => {
                let water = self.v[0].cap * self.fluid_fill;
                self.v[0].vol[WATER] = water;
                self.v[0].total = water;
            }
            CONDENSER => {}
            _ => return,
        }
        let cap = self.v[1].cap;
        self.v[1].vol[WATER] = cap;
        self.v[1].total += cap;
        self.spawner_pending = false;
    }

    /// The damage model sets a part's damage (vt+32, `sub_14031F270`)
    /// **[D]**: at most 50. A firebox or furnace (4, 11, 12) hotter than
    /// 150 degrees marks [`Part::hot_damage`] when damaged; one set to no
    /// damage loses that mark and its fire.
    pub fn set_damage(&mut self, damage: u32) {
        if self.burns() {
            if damage != 0 {
                if self.temperature > 150.0 {
                    self.hot_damage = true;
                }
            } else {
                self.hot_damage = false;
                self.fire = false;
            }
        }
        self.damage = damage.min(50);
    }

    /// Whether it is a firebox or a furnace.
    pub fn burns(&self) -> bool {
        matches!(self.kind, FIREBOX | FURNACE_ELECTRIC | FURNACE_INDUSTRIAL)
    }

    /// The bound the state's writer leaves on the live volumes.
    fn settle_clamps(&mut self) {
        if self.clamp_due.replace(false) {
            for v in &mut self.v[..2] {
                v.temp = bounded_temperature(v.temp);
            }
        }
    }
}

/// `sub_140200600` after it has written a volume (0x1402007AC..0x1402007E3)
/// **[D]**: an infinite temperature (`_fdclass == 1`) becomes 0, any other
/// is bounded to -273..100000 by `fminf` then `fmaxf` (so NaN becomes
/// 100000).
pub fn bounded_temperature(t: f32) -> f32 {
    if t.is_infinite() {
        0.0
    } else {
        t.min(100000.0).max(-273.0)
    }
}

/// What a part's tick works with besides itself.
pub struct Around<'a, P: Pipes, E: Electricity> {
    pub bools: &'a [bool],
    pub numbers: &'a mut [f32],
    pub net: &'a mut torque::Net,
    pub electricity: E,
    pub pipes: &'a mut P,
    /// The game's settings: `infinite_fuel` (+52), `engine_overheating`
    /// (+53), `vehicle_damage` (+74).
    pub infinite_fuel: bool,
    pub overheating: bool,
    pub vehicle_damage: bool,
    /// The temperature around the part, when it is a tick to look
    /// (`elapsed & 0xF == 0`, `sub_140224EA0`); `None` otherwise.
    pub ambient: Option<f32>,
    /// Where its body is in the world, when it is in one: what a funnel
    /// throws its pieces from.
    pub frame: Option<&'a BodyFrame>,
}

/// An event-29 level report (`set_vehicle_hopper_level`, built by
/// `sub_14015DE00`): the new count of one kind in the coal network of the
/// part at `voxel` of body `body`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HopperLevel {
    /// The body's place in the vehicle (`comp+336` in case 8, the tick's
    /// `a14` in case 6: what the apply `sub_1405F5490` indexes the bodies
    /// with).
    pub body: u32,
    pub voxel: [i32; 3],
    pub level: f32,
    pub item_kind: u32,
    /// The event's first word, which the apply does not read.
    pub word_10: u16,
    /// Whether the server's own peer is among those told and so applies it
    /// to its copy ([`Steam::apply_level`]): the converter's loop over the
    /// peers (case 8) does not leave it out, the funnel's (case 6) does
    /// (`peer+160`).
    pub to_host: bool,
}

/// What a part asks of the world: the requests the original queues on the
/// server's own request queue (`a23+832`), which it then handles as the
/// host's, and the sound it tells the peers of.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Request {
    /// Request 96 `spawn_coal` (`sub_140169010`): a piece of `kind` at `at`
    /// (the world), moving at `velocity`.
    Coal { at: [f64; 3], velocity: [f32; 3], kind: u32 },
    /// Request 39 `spawn_fish` (`sub_140168A30(queue, item, 3, at,
    /// velocity, 1.0)`): a fish of type `fish`.
    Fish { fish: u32, at: [f64; 3], velocity: [f32; 3] },
    /// Event 162 `play_sfx` to every peer (`sub_140162550(queue, 136 +
    /// rand() % 3, at, 2.0, 15.0, 1.0, rand(0.8, 1.0), 0.5)`): the sound and
    /// its pitch are drawn for each peer.
    Splash { at: [f64; 3] },
}

/// The steam engines of one vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Steam {
    pub c: Vec<CIsland>,
    pub p: Vec<PIsland>,
    pub parts: Vec<Part>,
    /// Event-29 level reports produced by converter ticks, drained after
    /// the vehicle's component pass.
    pub hopper_levels: Vec<HopperLevel>,
    /// What the parts ask of the world this tick (a funnel's pieces and
    /// fish), drained after the vehicle's component pass.
    pub requests: Vec<Request>,
    /// The state of the `rand` the funnel draws from: MSVC's recurrence.
    /// The original shares one `rand` with everything else it draws, so
    /// the numbers are not those it would draw (UNVERIFIED and not to be:
    /// they are random there too).
    rand_state: u32,
    /// Which networks each component is in (coal, piston).
    of: HashMap<(usize, usize), (u32, u32)>,
    /// For each funnel: whether something is joined at its "in" coupling,
    /// and whether that is a steam part.
    fed: HashMap<(usize, usize), (bool, bool)>,
    /// Which part is in a cell of a body.
    pub cells: HashMap<(u32, [i32; 3]), u32>,
}

/// The item a piece of coal or ore is in a hand or in the world (its
/// `uses` the kind).
pub const PIECE: u32 = 28;

/// Of the kinds a filter lets through (bit k of the 128), the one a
/// network holds the fewest of but some (`sub_14032EC30`) **[D]**: the
/// first such kind on a tie.
pub fn pick(c: &CIsland, filter: [u64; 2]) -> Option<usize> {
    let mut best = (99_999, None);
    for k in 0..81 {
        let on = if k < 64 { filter[0] >> k & 1 != 0 } else { filter[1] >> (k - 64) & 1 != 0 };
        let n = c.counts[k];
        if on && n > 0 && n < best.0 {
            best = (n, Some(k));
        }
    }
    best.1
}

fn facing(orientation: u32) -> [i32; 3] {
    match orientation {
        1 => [-1, 0, 0],
        2 => [0, 1, 0],
        3 => [0, -1, 0],
        4 => [0, 0, 1],
        5 => [0, 0, -1],
        _ => [1, 0, 0],
    }
}

fn turned(component: &ComponentPlan, direction: [i32; 3]) -> [i32; 3] {
    component.turn(direction)
}

/// Which component each coupling of a body's components is joined to, by
/// component and coupling: couplings that face each other and fit are
/// joined, each once (as `state::Grid::engines` and `drive::modular` join
/// them; the loader's matcher `sub_1403C41F0`). `kinds` are the
/// components' definitions, in the body's order.
pub(crate) fn joined_couplings(body: &BodyPlan, kinds: &[Option<Arc<ComponentDefinition>>]) -> Vec<Vec<Option<usize>>> {
    joined_coupling_pairs(body, kinds).into_iter().map(|c| c.into_iter().map(|j| j.map(|(other, _)| other)).collect()).collect()
}

/// [`joined_couplings`] with the other side's coupling: (component,
/// coupling) for each coupling that is joined.
pub(crate) fn joined_coupling_pairs(body: &BodyPlan, kinds: &[Option<Arc<ComponentDefinition>>]) -> Vec<Vec<Option<(usize, usize)>>> {
    let class = |i: usize| kinds[i].as_ref().map_or(0, |k| k.class);
    let mut cells: HashMap<[i32; 3], usize> = HashMap::default();
    for (i, (component, kind)) in body.components.iter().zip(kinds).enumerate() {
        for voxel in kind.iter().flat_map(|k| &k.voxels) {
            cells.entry(component.place(voxel.position)).or_insert(i);
        }
    }
    let couplings = |i: usize| kinds[i].as_ref().map_or(&[][..], |k| &k.couplings[..]);
    let reach = |i: usize, k: usize| {
        let (component, c) = (&body.components[i], &couplings(i)[k]);
        let at = component.place(c.position);
        let aligned = if c.alignment_required { turned(component, facing(c.alignment)) } else { [0; 3] };
        let d = turned(component, facing(c.orientation));
        (at, crate::blueprint::next_cell(at, d), aligned)
    };
    let mut joined: Vec<Vec<Option<(usize, usize)>>> = (0..kinds.len()).map(|i| vec![None; couplings(i).len()]).collect();
    for i in 0..kinds.len() {
        if matches!(class(i), 0 | 9) {
            continue;
        }
        for k in 0..couplings(i).len() {
            if joined[i][k].is_some() {
                continue;
            }
            let (at, into, aligned) = reach(i, k);
            let Some(&other) = cells.get(&into) else { continue };
            if other == i || matches!(class(other), 0 | 9) {
                continue;
            }
            let mine = &couplings(i)[k];
            let fits = (0..couplings(other).len()).find(|&t| {
                let c = &couplings(other)[t];
                let (their_at, their_into, their_aligned) = reach(other, t);
                let turned_right = match (mine.alignment_required || c.alignment_required, mine.allow_bipolar_alignment || c.allow_bipolar_alignment) {
                    (false, _) => true,
                    (true, false) => their_aligned == aligned,
                    (true, true) => their_aligned == aligned || their_aligned == aligned.map(i32::wrapping_neg),
                };
                joined[other][t].is_none()
                    && c.kind == mine.kind
                    && matches!((c.gender, mine.gender), (0, _) | (_, 0) | (1, 2) | (2, 1))
                    && their_at == into
                    && their_into == at
                    && turned_right
            });
            if let Some(t) = fits {
                joined[i][k] = Some((other, t));
                joined[other][t] = Some((i, k));
            }
        }
    }
    joined
}

impl Steam {
    /// Returns stored coal, uranium and solid resources to the tile's
    /// workbench warehouse (`sub_1405FD1D0`, only without `infinite_money`):
    /// for each hopper or duct (steam type 5 or 7), in the components'
    /// order, the counts of its coal network at CIsland +4, +48 and +52
    /// (`counts[0]`, `[11]`, `[12]`) are added as they are (signed, 32-bit
    /// wrapping) and zeroed. A network reached by two of them is so counted
    /// once; one with no hopper or duct is not visited.
    pub fn take_warehouse_resources(&mut self) -> [u32; 3] {
        let mut returned = [0u32; 3];
        for part in self.parts.iter().filter(|p| matches!(p.kind, HOPPER | DUCT)) {
            let Some(island) = self.c.get_mut(part.c as usize) else { continue };
            for (slot, index) in [0usize, 11, 12].into_iter().enumerate() {
                returned[slot] = returned[slot].wrapping_add(island.counts[index] as u32);
                island.counts[index] = 0;
            }
        }
        returned
    }

    /// The first-spawn coal of [`Steam::fill_coal`] for a player's
    /// workbench spawn that pays (`sub_1404E45B0` with its stock gate):
    /// each hopper or duct takes `min(stock, n)` (signed) of the tile's
    /// coal, `n = (int)(voxels * coal_fill)`, and the stock is drawn down
    /// by it. Returns whether any part asked for more than was left.
    pub fn fill_coal_from(&mut self, stock: &mut u32) -> bool {
        let mut short = false;
        for part in self.parts.iter().filter(|p| matches!(p.kind, HOPPER | DUCT)) {
            let n = (part.voxels as i32 as f32 * part.coal_fill) as i32;
            let mut take = *stock as i32;
            if take < n {
                short = true;
            }
            if take > n {
                take = n;
            }
            if take != 0 {
                if let Some(c) = self.c.get_mut(part.c as usize) {
                    c.counts[COAL] = c.counts[COAL].wrapping_add(take);
                }
                *stock = (*stock as i32).wrapping_sub(take) as u32;
            }
        }
        short
    }

    /// The networks of a vehicle's steam engines as the loader makes them
    /// (`sub_1403C5570`): per body, in the components' order, a part that
    /// holds coal (types 4 to 9, 13 to 15) and is in no network starts one
    /// of coal, which takes in every steam part its `coal` couplings reach;
    /// then a piston in none starts one of pistons through `steam_piston`
    /// couplings. The same rule `state::Layout` counts them by.
    pub fn of(plan: &Blueprint, catalog: &mut Catalog) -> Steam {
        let mut steam = Steam::default();
        for (b, body) in plan.bodies.iter().enumerate() {
            let kinds: Vec<Option<Arc<ComponentDefinition>>> = body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect();
            if !kinds.iter().flatten().any(|k| k.class == CLASS_STEAM) {
                continue;
            }
            let couplings = |i: usize| kinds[i].as_ref().map_or(&[][..], |k| &k.couplings[..]);
            let joined = joined_couplings(body, &kinds);
            let steam_type = |i: usize| kinds[i].as_ref().filter(|k| k.class == CLASS_STEAM).map(|k| k.steam_component_type);
            let flood = |taken: &mut [bool], from: usize, through: &str| -> Vec<usize> {
                let mut members = vec![from];
                taken[from] = true;
                let mut next = 0;
                while let Some(&i) = members.get(next) {
                    next += 1;
                    for (k, other) in joined[i].iter().enumerate() {
                        let Some(other) = *other else { continue };
                        if couplings(i)[k].kind == through && steam_type(other).is_some() && !taken[other] {
                            taken[other] = true;
                            members.push(other);
                        }
                    }
                }
                members
            };
            let mut groups: Vec<(u32, u32)> = vec![(NONE, NONE); kinds.len()];
            let (mut coaled, mut pushed) = (vec![false; kinds.len()], vec![false; kinds.len()]);
            for i in 0..kinds.len() {
                let Some(t) = steam_type(i) else { continue };
                if ((4..=9).contains(&t) || (13..=15).contains(&t)) && !coaled[i] {
                    let members = flood(&mut coaled, i, "coal");
                    let mut capacity = 0i32;
                    for &m in &members {
                        groups[m].0 = steam.c.len() as u32;
                        let kind = kinds[m].as_ref().expect("a steam part");
                        if matches!(kind.steam_component_type, HOPPER | DUCT) {
                            capacity = capacity.wrapping_add(kind.voxels.len() as i32);
                        }
                        if kind.steam_component_type == FIREBOX {
                            capacity = capacity.wrapping_add(10);
                        }
                    }
                    steam.c.push(CIsland { capacity, counts: [0; 81] });
                }
                if t == PISTON && !pushed[i] {
                    for m in flood(&mut pushed, i, "steam_piston") {
                        groups[m].1 = steam.p.len() as u32;
                    }
                    steam.p.push(PIsland::default());
                }
            }
            for (i, group) in groups.into_iter().enumerate() {
                if steam_type(i).is_some() {
                    steam.of.insert((b, i), group);
                }
                // A funnel's first coupling entry (`comp+1216`, built by
                // `sub_14031B880` case 6) is its coupling named "in": what is
                // joined there, and whether that is a steam part (vt+416).
                if steam_type(i) == Some(FUNNEL) {
                    let fed = couplings(i).iter().position(|c| c.name == "in" && c.kind == "coal").and_then(|k| joined[i][k]);
                    steam.fed.insert((b, i), (fed.is_some(), fed.is_some_and(|other| steam_type(other).is_some())));
                }
            }
        }
        steam
    }

    /// The networks a component is in: coal, pistons.
    pub fn groups(&self, body: usize, component: usize) -> (u32, u32) {
        self.of.get(&(body, component)).copied().unwrap_or((NONE, NONE))
    }

    /// For a funnel: whether something is joined at its "in" coupling, and
    /// whether that is a steam part.
    pub fn fed(&self, body: usize, component: usize) -> (bool, bool) {
        self.fed.get(&(body, component)).copied().unwrap_or((false, false))
    }

    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
    }

    /// The host-only weight of coal and ore in a hopper, duct, or mineral
    /// converter (sub_14031F410 cases 5, 7, 8). The source uses the
    /// definition's voxel count, the whole shared CIsland count and
    /// capacity, and the component's world altitude. Its set_impulse
    /// command has wake=0 and acceleration cap 100.
    pub fn cargo_force(&self, index: u32, frame: &BodyFrame) -> Option<Push> {
        let part = self.parts.get(index as usize)?;
        // Case 9, the drill, issues the same force too (the same scalar,
        // its own world height, `sub_1400F82C0(.., 0, 100.0, ..)`).
        if !matches!(part.kind, HOPPER | DUCT | CONVERTER | DRILL) {
            return None;
        }
        let coal = self.c.get(part.c as usize)?;
        let pieces = coal.pieces();
        if pieces <= 0 {
            return None;
        }
        // sub_1400CBD90 rotates the COM-relative component point in f64;
        // the current BodyFrame keeps axes as f32. The resulting relative
        // point is f32-rounded for the physics command.
        let rel = frame.turn(part.position);
        let at = frame.point(rel);
        // sub_1401CE030: cast y/40000 to f32, subtract from one, then
        // clamp with the source's branch order.
        let remaining = 1.0f32 - (at[1] / 40000.0) as f32;
        let altitude = if remaining > 0.0 {
            if remaining < 1.0 { remaining } else { 1.0 }
        } else {
            0.0
        };
        let force_y = (((part.voxels as i32 as f32) * ((pieces as f32) * -10.0))
            / coal.capacity as f32) * altitude;
        // sub_1400F82C0 divides by group mass, normalizes only above
        // 100 m/s^2, then multiplies by group mass. Keep the per-axis
        // operations even for zero mass, as the source does.
        let mut acceleration = [0.0f32 / frame.mass, force_y / frame.mass, 0.0f32 / frame.mass];
        let squared = ((acceleration[0] * acceleration[0])
            + (acceleration[1] * acceleration[1]))
            + (acceleration[2] * acceleration[2]);
        if squared > 100.0f32 * 100.0f32 {
            let length = squared.sqrt();
            if length <= 0.0 {
                acceleration = [1.0, 0.0, 0.0];
            } else {
                acceleration = acceleration.map(|axis| axis / length);
            }
            acceleration = acceleration.map(|axis| axis * 100.0);
        }
        let force = acceleration.map(|axis| axis * frame.mass);
        Some(Push { force, at, wake: Wake::Never })
    }

    /// The part in a cell of a body.
    pub fn at(&self, body: u32, cell: [i32; 3]) -> Option<u32> {
        self.cells.get(&(body, cell)).copied()
    }

    /// A hand at a part (event 36 `load_coal`, its apply `sub_1405F4160`)
    /// **[D]**: only fireboxes, hoppers and ducts take it (vt+1040,
    /// `sub_14032A290`: types 4, 5, 7), with a network. Putting in, the
    /// hand holds a piece (item 28 of a kind up to 80) or a fish (items 82
    /// to 148, kinds 13 to 79), and the network has room: one more of that
    /// kind, the hand is empty. Taking out, with an empty hand from a
    /// network that holds something: one less of the kind it holds the
    /// fewest of, which is the hand's - as a piece, or as the fish it is.
    /// Returns what the hand holds afterwards, `(item, uses)`; `None` when
    /// nothing happened.
    pub fn load(&mut self, part: u32, item: u32, uses: u32, unload: bool) -> Option<(u32, u32)> {
        let p = self.parts.get(part as usize)?;
        if !matches!(p.kind, FIREBOX | HOPPER | DUCT) {
            return None;
        }
        let c = self.c.get_mut(p.c as usize)?;
        if unload {
            if item != 0 || c.pieces() <= 0 {
                return None;
            }
            let kind = pick(c, [u64::MAX; 2])?;
            c.counts[kind] -= 1;
            return Some(if !(13..=79).contains(&kind) {
                (PIECE, kind as u32)
            } else {
                (if kind + 69 >= 155 { 0 } else { kind as u32 + 69 }, 0)
            });
        }
        if c.pieces() >= c.capacity {
            return None;
        }
        let kind = match item {
            PIECE if uses <= 80 => uses as usize,
            82..=148 => (item as usize - 69).min(81),
            _ => return None,
        };
        // Kind 81 would be past the counts; no item comes to it.
        *c.counts.get_mut(kind)? += 1;
        Some((0, 0))
    }

    /// Event 29's apply (`sub_1405F5490`) **[D]**, which runs on the
    /// server's own peer for the reports it is among the recipients of: the
    /// steam part in the cell, with a coal network, has the count of `kind`
    /// (below 81) set to `level`, bounded to 0 and the network's capacity
    /// (`v9 = 0; if level > 0 { v9 = level }; min(v9, capacity)`). `level`
    /// is the event's float cast to an integer.
    pub fn apply_level(&mut self, body: u32, voxel: [i32; 3], level: i32, kind: u32) {
        let Some(part) = self.at(body, voxel).and_then(|p| self.parts.get(p as usize)) else { return };
        let Some(c) = self.c.get_mut(part.c as usize) else { return };
        if kind < 81 {
            let wanted = if level > 0 { level } else { 0 };
            c.counts[kind as usize] = if wanted < c.capacity { wanted } else { c.capacity };
        }
    }

    /// The coal a vehicle's first spawn puts in (the hopper and duct branch
    /// of `sub_1404E45B0`) **[D]**: for each hopper and duct, in the
    /// components' order, `n = (int)(voxels x coal_fill)`, and when it is
    /// not 0 the network's coal (kind 0) gains `n`, its capacity not looked
    /// at. The original takes `n` from the workbench tile's stock when the
    /// vehicle is spawned from a workbench with `infinite_money` off; the
    /// rewrite has no tile stocks, so it always fills.
    pub fn fill_coal(&mut self) {
        for part in self.parts.iter().filter(|p| matches!(p.kind, HOPPER | DUCT)) {
            let n = (part.voxels as i32 as f32 * part.coal_fill) as i32;
            if n == 0 {
                continue;
            }
            if let Some(c) = self.c.get_mut(part.c as usize) {
                c.counts[COAL] = c.counts[COAL].wrapping_add(n);
            }
        }
    }

    /// The working coal vacuums' sensors, by their parts.
    pub fn vacuums(&self) -> impl Iterator<Item = (u32, VacuumSensor)> + '_ {
        self.parts.iter().enumerate().filter_map(|(i, p)| Some((i as u32, p.vacuum?)))
    }

    /// The mineral drills' sensors for the world's pass over the deposits
    /// (`sub_1405E73A0`): each drill with a sensor, the sensor's serial,
    /// and the sensor as the pass sees it (the speed `comp+1784`, whether
    /// the drill's coal network `*(comp+1800)` is full). A drill in no
    /// network is left out.
    pub fn drills(&self) -> impl Iterator<Item = (u32, u64, crate::minerals::Sensor)> + '_ {
        self.parts.iter().enumerate().filter(|(_, p)| p.kind == DRILL).filter_map(|(i, p)| {
            let (start, tip) = p.drill_tip?;
            let c = self.c.get(p.c as usize)?;
            Some((i as u32, p.drill_serial, crate::minerals::Sensor { start, tip, speed: p.speed, full: c.pieces() >= c.capacity }))
        })
    }

    /// The pass found a drill's tip in a deposit (`sensor+56 = 1`).
    pub fn set_drill_hit(&mut self, part: u32) {
        if let Some(p) = self.parts.get_mut(part as usize) {
            p.drill_hit = true;
        }
    }

    /// How many of `kind` the coal network of a part holds.
    pub fn held(&self, part: u32, kind: usize) -> Option<i32> {
        self.c.get(self.parts.get(part as usize)?.c as usize)?.counts.get(kind).copied()
    }

    /// The vacuum pass records the kind of the vacuum's last piece.
    pub fn set_vacuum_small(&mut self, part: u32, small: bool) {
        if let Some(s) = self.parts.get_mut(part as usize).and_then(|p| p.vacuum.as_mut()) {
            s.small = small;
        }
    }

    /// The coal network a part is in, as the vacuum pass compares them.
    pub fn network(&self, part: u32) -> u32 {
        self.parts.get(part as usize).map_or(NONE, |p| p.c)
    }

    /// Whether a vacuum looks for pieces (`sub_1405E7B70`): a vacuum with a
    /// network that has room, undamaged.
    pub fn vacuum_wants(&self, part: u32) -> Option<[u64; 2]> {
        let p = self.parts.get(part as usize).filter(|p| p.kind == VACUUM && p.damage == 0)?;
        let c = self.c.get(p.c as usize)?;
        (c.pieces() < c.capacity).then_some(p.ore_filter)
    }

    /// A piece leaves a part's network for a vacuum's: of the kinds the
    /// vacuum's filter lets through, the one the network holds the fewest of
    /// (`sub_14032EC30` on the candidate), from a network that holds some.
    /// Returns the kind and the count it came to.
    pub fn give_up_piece(&mut self, part: u32, filter: [u64; 2]) -> Option<(usize, i32)> {
        let c = self.c.get_mut(self.parts.get(part as usize)?.c as usize)?;
        if c.pieces() <= 0 {
            return None;
        }
        let kind = pick(c, filter)?;
        if c.counts[kind] <= 0 {
            return None;
        }
        c.counts[kind] -= 1;
        Some((kind, c.counts[kind]))
    }

    /// A piece of `kind` comes into a part's network; the count it came
    /// to.
    pub fn take_in_piece(&mut self, part: u32, kind: usize) -> Option<i32> {
        let c = self.c.get_mut(self.parts.get(part as usize)?.c as usize)?;
        c.counts[kind] = c.counts[kind].wrapping_add(1);
        Some(c.counts[kind])
    }

    /// The cells of a body that steam parts are in, with the parts.
    pub fn cells_of(&self, body: u32) -> impl Iterator<Item = ([i32; 3], u32)> + '_ {
        self.cells.iter().filter(move |((b, _), _)| *b == body).map(|((_, cell), part)| (*cell, *part))
    }

    /// The pistons' networks turn, after every part's tick.
    pub fn settle(&mut self) {
        for p in &mut self.p {
            p.settle();
        }
    }

    /// One part's tick (`sub_14031F410`) by its type.
    pub fn tick<P: Pipes, E: Electricity>(&mut self, index: u32, around: &mut Around<'_, P, E>) {
        let Some(part) = self.parts.get_mut(index as usize) else { return };
        part.settle_clamps();
        let c = self.c.get_mut(part.c as usize);
        let p = self.p.get_mut(part.p as usize);
        match part.kind {
            BOILER => boiler(part, around),
            CONDENSER => condenser(part, around),
            TURBINE => turbine(part, around),
            PISTON => {
                if let Some(p) = p {
                    piston(part, p, around);
                }
            }
            FIREBOX | FURNACE_ELECTRIC | FURNACE_INDUSTRIAL => burner(part, c, around),
            HOPPER | DUCT => store(part, c, around),
            FUNNEL => funnel(part, c, around, &mut self.hopper_levels, &mut self.requests, &mut self.rand_state),
            CONVERTER => converter(part, c.as_deref(), around, &mut self.hopper_levels),
            VACUUM => vacuum(part, around),
            DRILL => {
                let weight = part.weight;
                drill(part, around, weight);
            }
            EXTRACTOR => extractor(part, c, around),
            _ => {}
        }
    }

    /// Writes a part's state (`sub_140325660`, flag 4): 266 bytes with the
    /// damage, laid out as `classes.in` has class 53. The caller writes
    /// the first two fluid connections; the rope is left as it was.
    pub fn write_state(&self, index: u32, numbers: &[f32], net: &torque::Net, power: &crate::drive::power::Grid, state: &mut [u8]) {
        let Some(part) = self.parts.get(index as usize) else { return };
        if state.len() != 266 {
            return;
        }
        for (k, at) in [8usize, 16, 24].into_iter().enumerate() {
            if let Some(v) = numbers.get(part.outputs[k] as usize) {
                state[at..at + 4].copy_from_slice(&v.to_le_bytes());
            }
        }
        crate::drive::power::write_slot(state, 52, power.slots.get(part.electric as usize));
        for (k, at) in [68usize, 92].into_iter().enumerate() {
            if let Some(slot) = net.slots.get(part.torque[k] as usize) {
                crate::drive::train::write_slot(state, at, slot);
            }
        }
        state[120] = u8::from(part.spawner_pending);
        // What an earlier write left bounded is written bounded.
        let due = part.clamp_due.replace(true);
        write_volume(&part.v[0], due, &mut state[121..185]);
        write_volume(&part.v[1], due, &mut state[185..249]);
        state[249..253].copy_from_slice(&part.coal_render_level.to_le_bytes());
        state[253..257].copy_from_slice(&part.coal_life.to_le_bytes());
        state[257..261].copy_from_slice(&part.ignition.to_le_bytes());
        state[261..265].copy_from_slice(&part.temperature.to_le_bytes());
        state[265] = u8::from(part.fire);
    }

    /// Writes the networks into the vehicle's state: `coal` the places of
    /// the coal networks (324 bytes: the 81 counts), `pistons` those of the
    /// pistons' (12: phase, speed, push), each in the networks' order.
    pub fn write_islands(&self, coal: &[usize], pistons: &[usize], block: &mut [u8]) {
        for (c, &at) in self.c.iter().zip(coal) {
            if let Some(place) = block.get_mut(at..at + 324) {
                for (k, count) in c.counts.iter().enumerate() {
                    place[4 * k..4 * k + 4].copy_from_slice(&count.to_le_bytes());
                }
            }
        }
        for (p, &at) in self.p.iter().zip(pistons) {
            if let Some(place) = block.get_mut(at..at + 12) {
                place[0..4].copy_from_slice(&p.phase.to_le_bytes());
                place[4..8].copy_from_slice(&p.rps.to_le_bytes());
                place[8..12].copy_from_slice(&p.force.to_le_bytes());
            }
        }
    }

    /// The other way about: [`Steam::write_state`].
    pub fn read_state(&mut self, index: u32, numbers: &mut [f32], net: &mut torque::Net, power: &mut crate::drive::power::Grid, state: &[u8]) {
        use crate::state::{f32_at, u32_at};
        let Some(part) = self.parts.get_mut(index as usize).filter(|_| state.len() == 266) else { return };
        for (k, at) in [8usize, 16, 24].into_iter().enumerate() {
            if let Some(v) = numbers.get_mut(part.outputs[k] as usize) {
                *v = f32_at(state, at);
            }
        }
        crate::drive::power::read_slot(state, 52, power.slots.get_mut(part.electric as usize));
        for (k, at) in [68usize, 92].into_iter().enumerate() {
            crate::drive::train::read_slot(state, at, net.slots.get_mut(part.torque[k] as usize));
        }
        part.spawner_pending = state[120] != 0;
        read_volume(&mut part.v[0], state.get(121..185));
        read_volume(&mut part.v[1], state.get(185..249));
        (part.coal_render_level, part.coal_life, part.ignition, part.temperature) = (f32_at(state, 249), f32_at(state, 253), u32_at(state, 257), f32_at(state, 261));
        part.fire = state[265] != 0;
    }

    /// The other way about: [`Steam::write_islands`].
    pub fn read_islands(&mut self, coal: &[usize], pistons: &[usize], block: &[u8]) {
        use crate::state::{f32_at, u32_at};
        for (c, &at) in self.c.iter_mut().zip(coal) {
            for (k, count) in c.counts.iter_mut().enumerate() {
                *count = u32_at(block, at + 4 * k) as _;
            }
        }
        for (p, &at) in self.p.iter_mut().zip(pistons) {
            (p.phase, p.rps, p.force) = (f32_at(block, at), f32_at(block, at + 4), f32_at(block, at + 8));
        }
    }
}

/// A volume as a vehicle's state has it: total, temperature, radiation,
/// the thirteen amounts (`sub_140200600`, flag 4). The temperature goes
/// out as it is and is bounded afterwards ([`bounded_temperature`]);
/// `bounded` says that an earlier write has already bounded it.
pub(crate) fn write_volume(v: &Volume, bounded: bool, record: &mut [u8]) {
    let mut put = |at: usize, value: f32| record[at..at + 4].copy_from_slice(&value.to_le_bytes());
    put(0, v.total);
    put(4, if bounded { bounded_temperature(v.temp) } else { v.temp });
    put(8, v.rad);
    for (i, x) in v.vol.iter().enumerate() {
        put(12 + 4 * i, *x);
    }
}

/// The other way about; its capacity is the part's and stays.
pub(crate) fn read_volume(v: &mut Volume, record: Option<&[u8]>) {
    use crate::state::f32_at;
    let Some(record) = record.filter(|r| r.len() == 64) else { return };
    (v.total, v.temp, v.rad) = (f32_at(record, 0), f32_at(record, 4), f32_at(record, 8));
    for (i, x) in v.vol.iter_mut().enumerate() {
        *x = f32_at(record, 12 + 4 * i);
    }
}

fn set(numbers: &mut [f32], place: u32, value: f32) {
    if let Some(n) = numbers.get_mut(place as usize) {
        *n = value;
    }
}

/// The train piston (case 0xA, 0x14031FC.. in `sub_14031F410`) **[D]**,
/// only while it is coupled to wheels (`+2792`): two cylinders a quarter
/// turn apart at the wheels' phase (its `starting_rotation` added). Each
/// half turn a cylinder's steam is let over from its inlet volume to its
/// outlet volume as far as there is room; the inlets take from the first
/// and second connections (no flow back), the outlets give to the third
/// and fourth (no flow forward); from 10 damage the connections are joined
/// straight through instead. The cylinders push by `|sin|` of where they
/// are times the steam in the inlet less what does not fit in the outlet
/// (the first's ten times), never backwards; reversed by the on/off input.
/// The push, times `force_emitter_max_force x 0.8` (0.6 of it damaged) and
/// at most `16 / speed^2` (at least 0.05), goes into the island's force.
pub fn train_piston<P: Pipes>(part: &mut Part, island: &mut crate::logic::rail_wheels::Island, bools: &[bool], pipes: &mut P) {
    let wrap = |x: f32| (x - 0.0) - ((x - 0.0) / (1.0 - 0.0)).floor() * (1.0 - 0.0) + 0.0;
    let tau = |x: f32| (x * std::f32::consts::PI + x * std::f32::consts::PI).sin();
    let phase = wrap(island.phase + part.starting_rotation);
    let s0 = tau(phase);
    let first = part.v[0].vol[STEAM] * 10.0;
    let spill = 0.0f32.max((part.v[1].vol[STEAM] - part.v[1].cap) + part.v[0].cap) * 10.0;
    if part.damage < 10 {
        if part.train_latch[0] != (phase < 0.5) {
            part.train_latch[0] = phase < 0.5;
            let moved = (part.v[1].cap - part.v[1].vol[STEAM]).min(part.v[0].vol[STEAM]);
            part.v[1].vol[STEAM] += moved;
            part.v[0].vol[STEAM] -= moved;
            part.v[1].recount();
            part.v[0].recount();
            part.v[1].temp = part.v[0].temp;
        }
        if joined(pipes, part.fluid[0]) {
            pipes.to_volume(part.fluid[0], &mut part.v[0], 0.0, 1.0, true, false, ALL);
        }
        if joined(pipes, part.fluid[2]) {
            pipes.to_volume(part.fluid[2], &mut part.v[1], 0.0, 1.0, false, true, ALL);
        }
    } else {
        pipes.between(part.fluid[0], part.fluid[2], 0.0, 1.0, false, ALL);
    }
    let v421 = s0.abs() * (first - spill);
    let phase2 = wrap((island.phase + part.starting_rotation) + 0.25);
    let s1 = tau(phase2);
    let second = part.v[2].vol[STEAM];
    let spill2 = 0.0f32.max((part.v[3].vol[STEAM] - part.v[3].cap) + part.v[2].cap);
    if part.damage < 10 {
        if part.train_latch[1] != (phase2 < 0.5) {
            part.train_latch[1] = phase2 < 0.5;
            let moved = (part.v[3].cap - part.v[3].vol[STEAM]).min(part.v[2].vol[STEAM]);
            part.v[3].vol[STEAM] += moved;
            part.v[2].vol[STEAM] -= moved;
            part.v[3].recount();
            part.v[2].recount();
        }
        if joined(pipes, part.fluid[1]) {
            pipes.to_volume(part.fluid[1], &mut part.v[2], 0.0, 1.0, true, false, ALL);
        }
        if joined(pipes, part.fluid[3]) {
            pipes.to_volume(part.fluid[3], &mut part.v[3], 0.0, 1.0, false, true, ALL);
        }
    } else {
        pipes.between(part.fluid[1], part.fluid[3], 0.0, 1.0, false, ALL);
    }
    let v430 = s1.abs();
    let mut push = 0.0f32.max((v430 * (second - spill2) + v430 * (second - spill2)) + v421);
    if on(bools, part.bool_in) {
        push *= -1.0;
    }
    let speed2 = island.speed * island.speed;
    let share = 0.050_000_001f32.max(1.0f32.min(16.0 / speed2.abs()));
    if part.damage < 10 {
        let mut f = (push * part.train_force) * 0.800_000_01;
        if part.damage != 0 {
            f *= 0.600_000_02;
        }
        island.force += f * share;
    }
}

fn on(bools: &[bool], place: u32) -> bool {
    bools.get(place as usize).copied().unwrap_or(false)
}

fn joined<P: Pipes>(pipes: &P, slot: u32) -> bool {
    slot != NONE && pipes.joined(slot)
}

/// The damage factor: a tenth of the damage, 0 to 1.
fn damage_factor(part: &Part) -> f32 {
    opened(part.damage as i32 as f32 * 0.1)
}

/// The blend looks around every 16 ticks and moves every tick.
fn look_around<P: Pipes, E: Electricity>(part: &mut Part, around: &Around<'_, P, E>) {
    if let Some(t) = around.ambient {
        part.blend.set(t);
    }
    part.blend.update();
}

/// Mineral converter type 8 (sub_14031F410 case 8): first fill V0
/// through fluid port 0, then advance a timer only while its CIsland
/// has pieces. Successful recipes queue level reports, without directly
/// changing the CIsland counts in this source branch.
fn converter<P: Pipes, E: Electricity>(part: &mut Part, coal: Option<&CIsland>, around: &mut Around<'_, P, E>, levels: &mut Vec<HopperLevel>) {
    around.pipes.to_volume(part.fluid[0], &mut part.v[0], -10.0, 1.0, true, false, ALL);
    part.v[0].recount();
    let Some(coal) = coal else { return };
    if coal.pieces() <= 0 {
        return;
    }
    let timer = if part.convert_timer < 32000 {
        part.convert_timer + 1
    } else {
        part.convert_timer
    };
    part.convert_timer = timer;
    let counts = &coal.counts;
    let mut changed = Vec::new();
    match part.convert_type {
        0 if timer > 300 && counts[1] >= 10 => {
            changed.push((1, counts[1] - 10));
            changed.push((6, counts[6].wrapping_add(1)));
        }
        1 if timer > 300 && counts[2] >= 10 => {
            changed.push((2, counts[2] - 10));
            changed.push((8, counts[8].wrapping_add(1)));
        }
        2 if timer > 300 && counts[4] >= 10 => {
            changed.push((4, counts[4] - 10));
            changed.push((3, counts[3].wrapping_add(1)));
        }
        3 if timer > 300 && counts[3] >= 10 => {
            changed.push((3, counts[3] - 10));
            changed.push((9, counts[9].wrapping_add(1)));
        }
        4 if timer > 600 && counts[9] >= 10 => {
            changed.push((9, counts[9] - 10));
            changed.push((10, counts[10].wrapping_add(1)));
        }
        5 if timer > 1800 && counts[5] >= 25 => {
            changed.push((5, counts[5] - 25));
            changed.push((11, counts[11].wrapping_add(1)));
        }
        6 if timer > 300 && counts[0] >= 10 && counts[6] >= 1 => {
            changed.push((0, counts[0] - 10));
            changed.push((6, counts[6] - 1));
            changed.push((7, counts[7].wrapping_add(1)));
        }
        7 if timer > 300 && counts[8] >= 1 && part.v[0].vol[WATER] >= 1.0 => {
            part.v[0].vol[WATER] -= 1.0;
            // The source does not recount V0 after this subtraction.
            changed.push((8, counts[8] - 1));
            changed.push((12, counts[12].wrapping_add(1)));
        }
        _ => {}
    }
    if !changed.is_empty() {
        part.convert_timer = 0;
        for (item_kind, new_count) in changed {
            levels.push(HopperLevel {
                body: part.body_index,
                voxel: part.voxel_position,
                level: new_count as f32,
                item_kind,
                word_10: 0xFFFF,
                to_host: true,
            });
        }
    }
}

/// The boiler (case 0, 0x14031F520) **[D]**: its drum (volume 0) takes in
/// water through its third connection, boils, and lets steam out of its
/// fourth, pushed by `2.5 x` the steam it holds over its capacity; the hot
/// side (volume 1) runs between its first two connections and warms the
/// drum. Outputs: the water in the drum in litres, its temperature. A
/// damaged boiler passes less through its hot side and leaks steam.
fn boiler<P: Pipes, E: Electricity>(part: &mut Part, around: &mut Around<'_, P, E>) {
    set(around.numbers, part.outputs[0], part.v[0].liquid() * 10.0);
    set(around.numbers, part.outputs[1], part.v[0].temp);
    let d = damage_factor(part);
    let open = 1.0 - d;
    if joined(around.pipes, part.fluid[0]) && joined(around.pipes, part.fluid[1]) {
        around.pipes.to_volume(part.fluid[0], &mut part.v[1], 0.0, open, false, false, ALL);
        around.pipes.to_volume(part.fluid[1], &mut part.v[1], 0.0, open, false, false, ALL);
    }
    part.v[0].boil();
    let head = (part.v[0].vol[STEAM] * 2.5) / part.v[0].cap;
    if joined(around.pipes, part.fluid[2]) {
        around.pipes.to_volume(part.fluid[2], &mut part.v[0], -60.0, 1.0, true, false, ONLY_WATER);
    }
    let (drum, hot) = (part.v[0].liquid(), part.v[1].liquid());
    let sum = hot + drum;
    if sum > 0.001 {
        let (t0, t1) = (part.v[0].temp, part.v[1].temp);
        let k = open * 0.1;
        part.v[0].temp = (t1 - t0) * ((k * hot) / sum) + t0;
        part.v[1].temp = (t0 - t1) * ((k * drum) / sum) + t1;
    }
    if d > 0.0 {
        // Steam leaks out (and shows as particles).
        let leak = (part.v[0].vol[STEAM] * d) * 0.1;
        part.v[0].vol[STEAM] -= leak;
        part.v[0].recount();
    }
    if joined(around.pipes, part.fluid[3]) {
        around.pipes.to_volume(part.fluid[3], &mut part.v[0], head, 1.0, false, true, ONLY_STEAM);
    }
    look_around(part, around);
    let t = part.blend.current;
    part.v[0].temp += (t - part.v[0].temp) * 0.0001;
    part.v[1].temp += (t - part.v[1].temp) * 0.0001;
}

/// The condenser (case 1) **[D]**: steam comes into its volume 0 through
/// its third connection, condenses as its cold side (volume 1, between its
/// first two connections) cools it, and the water leaves through its
/// fourth. Outputs as the boiler's.
fn condenser<P: Pipes, E: Electricity>(part: &mut Part, around: &mut Around<'_, P, E>) {
    set(around.numbers, part.outputs[0], part.v[0].liquid() * 10.0);
    set(around.numbers, part.outputs[1], part.v[0].temp);
    let d = damage_factor(part);
    let open = 1.0 - d;
    if joined(around.pipes, part.fluid[0]) && joined(around.pipes, part.fluid[1]) {
        around.pipes.to_volume(part.fluid[0], &mut part.v[1], 0.0, open, false, false, ALL);
        around.pipes.to_volume(part.fluid[1], &mut part.v[1], 0.0, open, false, false, ALL);
    }
    part.v[0].boil();
    if joined(around.pipes, part.fluid[2]) {
        around.pipes.to_volume(part.fluid[2], &mut part.v[0], 0.0, 1.0, true, false, ONLY_STEAM);
    }
    let (inside, cold) = (part.v[0].total, part.v[1].liquid());
    let sum = cold + inside;
    if sum > 0.001 {
        let (t0, t1) = (part.v[0].temp, part.v[1].temp);
        let k = open * 0.1;
        part.v[0].temp = ((k * cold) / sum) * (t1 - t0) + t0;
        part.v[1].temp = ((k * inside) / sum) * (t0 - t1) + t1;
    }
    if joined(around.pipes, part.fluid[3]) {
        around.pipes.to_volume(part.fluid[3], &mut part.v[0], 0.0, 1.0, false, true, ONLY_WATER);
    }
    look_around(part, around);
    let t = part.blend.current;
    part.v[0].temp = lerp(part.v[0].temp, t, 0.0001);
    part.v[1].temp = lerp(part.v[1].temp, t, 0.0001);
}

/// The turbine (case 2) **[D]**: steam passes from its first connection to
/// its second, one way, through an opening of 0.0025; what passed speeds it
/// up (100 x the steam's litres, 60 % of that when damaged, nothing from
/// 20 damage on), it loses 1.5 % a tick, and it turns both its shafts with
/// a weight of 65.
fn turbine<P: Pipes, E: Electricity>(part: &mut Part, around: &mut Around<'_, P, E>) {
    let moved = around.pipes.between(part.fluid[0], part.fluid[1], 0.0, 0.0025, true, ALL);
    let steam = moved.vol[STEAM] * 10.0;
    if steam > 0.0 && part.damage < 20 {
        let push = steam * 100.0;
        part.speed = if part.damage != 0 { push * 0.6 + part.speed } else { part.speed + push };
    }
    part.speed *= 0.985;
    for slot in part.torque {
        if let Some(s) = around.net.slots.get_mut(slot as usize) {
            part.speed = s.exchange(65.0, part.speed);
        }
    }
}

/// The piston (case 3) **[D]**: by where its network's crank is (its own
/// `starting_rotation` added), one side of it lets steam in from its first
/// connection and out through its second, the other side the other way;
/// the pressure of the steam on each side pushes the crank by the sine of
/// where it is. From 10 damage on its valves stand open. It turns its
/// shafts with a weight of 20 per voxel. Outputs: the network's speed,
/// where the crank is.
fn piston<P: Pipes, E: Electricity>(part: &mut Part, p: &mut PIsland, around: &mut Around<'_, P, E>) {
    let mut phase = part.starting_rotation + p.phase;
    if phase > 1.0 {
        phase += -1.0;
    } else if phase < 0.0 {
        phase += 1.0;
    }
    let sine = (phase * std::f32::consts::PI + phase * std::f32::consts::PI).sin();
    let mut ha = part.v[0].level();
    let mut hb = part.v[1].level();
    if part.v[0].total > 0.0 {
        ha *= part.v[0].vol[STEAM] / part.v[0].total;
    }
    if part.v[1].total > 0.0 {
        hb *= part.v[1].vol[STEAM] / part.v[1].total;
    }
    if part.damage < 10 {
        let (a, b) = if phase < 0.5 { (0.0, 1.0) } else { (1.0, 0.0) };
        let moves = [(0usize, 0usize, a), (1, 0, b), (2, 1, b), (3, 1, a)];
        for (slot, v, opening) in moves {
            if joined(around.pipes, part.fluid[slot]) {
                around.pipes.to_volume(part.fluid[slot], &mut part.v[v], 0.0, opening, false, false, ALL);
            }
        }
    } else {
        around.pipes.between(part.fluid[0], part.fluid[2], 0.0, 1.0, false, ALL);
        around.pipes.between(part.fluid[1], part.fluid[3], 0.0, 1.0, false, ALL);
    }
    let force = ((hb - ha) * sine) * 0.01;
    if part.damage < 10 {
        let push = force * 0.2;
        p.force = if part.damage != 0 { push * 0.6 + p.force } else { p.force + push };
    }
    let weight = part.voxels as f32 * 20.0;
    for slot in part.torque {
        if let Some(s) = around.net.slots.get_mut(slot as usize) {
            p.rps = s.exchange(weight, p.rps);
        }
    }
    set(around.numbers, part.outputs[0], p.rps);
    set(around.numbers, part.outputs[1], phase);
}

/// Burns `amount` of fuel with the air of volume 4 into volume 5 (the
/// firebox's and the industrial furnace's shared steps, 0x140320A0B and
/// 0x140321033) **[D]**: `per` is the air a unit of fuel wants; the share
/// of volume 4 that moves is what that air is of it, bounded by the
/// pressure from volume 4 over volume 5; the oxygen in it turns to CO2, and
/// the fuel that burns is bounded by the oxygen there was. Volume 5 warms
/// toward ten times the fire's temperature; the air comes in through the
/// third connection and the exhaust leaves through the fourth. Returns what
/// burnt.
fn breathe<P: Pipes>(part: &mut Part, pipes: &mut P, amount: f32, per: f32) -> f32 {
    let q = (amount * per) / 60.0;
    let mut share = bounded(q / part.v[4].total, 0.0, 1.0);
    let lift = bounded((part.v[4].level() - 1.0) - part.v[5].level(), 0.0, 1.0);
    share *= lift;
    let breath = bounded((share * part.v[4].vol[OXYGEN]) / (q * 0.21), 0.0, 1.0);
    let (low, high) = part.v.split_at_mut(5);
    let (air, exhaust) = (&mut low[4], &mut high[0]);
    for i in 0..FLUIDS {
        let x = share * air.vol[i];
        air.vol[i] -= x;
        // Oxygen goes out as CO2.
        let to = if i == OXYGEN { CO2 } else { i };
        exhaust.vol[to] += x;
    }
    air.recount();
    exhaust.recount();
    let burnt = amount * breath;
    exhaust.temp = lerp(exhaust.temp, part.temperature * 10.0, breath * 0.1);
    pipes_air(part, pipes);
    burnt
}

/// The air in, the exhaust out (the original calls the transfer whether or
/// not the connection is on a network; it does nothing when it is not).
fn pipes_air<P: Pipes>(part: &mut Part, pipes: &mut P) {
    if joined(pipes, part.fluid[2]) {
        pipes.to_volume(part.fluid[2], &mut part.v[4], -10.0, 1.0, false, false, ALL);
    }
    if joined(pipes, part.fluid[3]) {
        pipes.to_volume(part.fluid[3], &mut part.v[5], 10.0, 1.0, false, false, ALL);
    }
}

/// The firebox (4), the electric furnace (11) and the industrial furnace
/// (12) (cases 4, 0xB, 0xC) **[D]**. All three heat their volume 0, which
/// their first two connections pass water through (pushed harder the
/// hotter they are), and cool toward the air around them.
///
/// * Firebox: switched on, it lights (`ignition_counter` 3600) with a
///   piece of coal from its network; while it is lit or hotter than 150
///   degrees it takes a piece whenever the last is burnt, and burns
///   `clamp((600 - T) / 400, 0, 1) x 0.00002 x voxels` of it a tick with
///   the air, 200 degrees for each unit. With the game's infinite fuel no
///   coal and no air is needed. Outputs: the coal in its network, its
///   temperature.
/// * Electric furnace: switched on, it draws 1.5 and heats by
///   `clamp((600 - T) / 400, 0, 1) x 0.01 x voxels x` what it got.
///   Output: its temperature.
/// * Industrial furnace: takes diesel into volume 1 through its fifth
///   connection, lights with 0.0005 of it and burns
///   `min(clamp((600 - T) / 200, 0, 1) x 0.0004, diesel)` a tick, 600
///   degrees for each unit. Outputs: its diesel in litres, its
///   temperature.
fn burner<P: Pipes, E: Electricity>(part: &mut Part, c: Option<&mut CIsland>, around: &mut Around<'_, P, E>) {
    let mut d = opened(part.damage as i32 as f32 * 0.1);
    // A damaged one catches fire, when the game lets it.
    if !part.fire && around.overheating && around.vehicle_damage && part.damage >= 2 {
        part.fire = true;
    }
    if joined(around.pipes, part.fluid[0]) && joined(around.pipes, part.fluid[1]) {
        let head = bounded(part.temperature - 50.0, 0.0, 10.0);
        around.pipes.to_volume(part.fluid[0], &mut part.v[0], -head, 1.0, false, false, ALL);
        around.pipes.to_volume(part.fluid[1], &mut part.v[0], 0.0, 1.0, false, false, ALL);
    }
    let mut c = c;
    match part.kind {
        FIREBOX => {
            let coal = c.as_ref().map_or(0, |c| c.counts[COAL]);
            part.coal_render_level = c.as_ref().map_or(0.0, |c| coal as f32 / c.capacity as f32);
            set(around.numbers, part.outputs[0], coal as f32);
            set(around.numbers, part.outputs[1], part.temperature);
            let switched = on(around.bools, part.bool_in);
            if switched && part.ignition == 0 {
                if around.infinite_fuel {
                    part.ignition = 3600;
                } else if let Some(c) = c.as_deref_mut() {
                    if c.counts[COAL] > 0 {
                        c.counts[COAL] -= 1;
                        part.ignition = 3600;
                    }
                }
            }
            if around.infinite_fuel {
                part.coal_render_level = 1.0;
            }
            let lit = part.ignition != 0 || part.temperature > 150.0;
            if part.coal_life <= 0.0 && lit {
                if let Some(c) = c.as_deref_mut() {
                    if around.infinite_fuel {
                        part.coal_life += 1.0;
                    } else if c.counts[COAL] > 0 {
                        c.counts[COAL] -= 1;
                        part.coal_life += 1.0;
                    }
                }
            }
            if part.coal_life > 0.0 && lit {
                let f = bounded((600.0 - part.temperature) / 400.0, 0.0, 1.0);
                let mut burnt = (f * 0.00002) * part.voxels as f32;
                if !around.infinite_fuel {
                    burnt = breathe(part, around.pipes, burnt, 200.0);
                    part.coal_life -= burnt;
                }
                part.temperature += burnt * 200.0;
            }
            d *= 0.7;
        }
        FURNACE_ELECTRIC => {
            let switched = on(around.bools, part.bool_in);
            if switched {
                let got = around.electricity.consume(1.5);
                if got > 0.0 {
                    let f = bounded((600.0 - part.temperature) / 400.0, 0.0, 1.0);
                    part.temperature += ((f * 0.01) * part.voxels as f32) * got;
                }
            }
            set(around.numbers, part.outputs[0], part.temperature);
        }
        _ => {
            // The industrial furnace.
            if joined(around.pipes, part.fluid[4]) {
                around.pipes.to_volume(part.fluid[4], &mut part.v[1], -10.0, 1.0, false, false, ALL);
                let (low, high) = part.v.split_at_mut(5);
                convert(&mut low[1], &mut high[0], DIESEL, 0.001);
            }
            let switched = on(around.bools, part.bool_in);
            if switched && part.ignition == 0 {
                if around.infinite_fuel {
                    part.ignition = 3600;
                } else if part.v[1].vol[DIESEL] > 0.0005 {
                    part.v[1].vol[DIESEL] -= 0.0005;
                    part.ignition = 3600;
                }
            }
            let f = bounded((600.0 - part.temperature) / 200.0, 0.0, 1.0);
            let mut fuel = (f * 0.0004).min(part.v[1].vol[DIESEL]);
            let fuelled = around.infinite_fuel || fuel > 0.0;
            let lit = part.ignition != 0 || part.temperature > 210.0;
            if lit && fuelled {
                if !around.infinite_fuel {
                    part.v[1].vol[DIESEL] -= fuel;
                    part.v[1].recount();
                    fuel = breathe(part, around.pipes, fuel, 1500.0);
                }
                part.temperature += (fuel * 2000.0) * 0.3;
            } else {
                d = bounded(d, 0.3, 1.0);
            }
            set(around.numbers, part.outputs[0], part.v[1].vol[DIESEL] * 10.0);
            set(around.numbers, part.outputs[1], part.temperature);
        }
    }
    look_around(part, around);
    let k = lerp(0.001, 0.01, d);
    part.temperature = lerp(part.temperature, part.blend.current, k);
    // Heat passes between it and the water in it.
    let held = part.v[0].total;
    if held > 0.1 {
        let sum = held + 400.0;
        let k = part.voxels as f32 * 0.0008;
        let (t, w) = (part.temperature, part.v[0].temp);
        part.temperature = lerp(t, w, (held / sum) * k);
        part.v[0].temp = lerp(w, t, (400.0 / sum) * k);
    }
}

/// Hoppers (5) and ducts (7) (cases 5, 7) **[D]**: their first output is
/// every piece their network holds; a hopper's `coal_render_level` is the
/// share of the network's room its first twelve kinds fill. What falls into
/// a hopper (its intake zone, `sub_140223140`) is not ported.
fn store<P: Pipes, E: Electricity>(part: &mut Part, c: Option<&mut CIsland>, around: &mut Around<'_, P, E>) {
    let pieces = c.as_ref().map_or(0, |c| c.pieces());
    if part.kind == HOPPER {
        part.coal_render_level = c.as_ref().map_or(0.0, |c| c.solid() as f32 / c.capacity as f32);
    }
    set(around.numbers, part.outputs[0], pieces as f32);
}

/// MSVC's `rand`: `state = state * 214013 + 2531011`, the high bits.
fn rand(state: &mut u32) -> u32 {
    *state = state.wrapping_mul(214_013).wrapping_add(2_531_011);
    (*state >> 16) & 0x7FFF
}

/// `sub_1400C7DF0(low, high)`.
fn rand_between(state: &mut u32, low: f32, high: f32) -> f32 {
    ((rand(state) & 0x7FFF) as f32 / 32767.0) * (high - low) + low
}

/// The funnel (case 6 of `sub_14031F410`) **[D]**: with something
/// joined at its "in" coupling, it hands out, of the kinds its
/// `ore_filter` lets through, the one its network holds the fewest of
/// (`sub_14032EC30`). It opens by 0.01 a tick while it is undamaged,
/// switched on, a steam part is joined at "in" and the network holds that
/// kind, else it closes by 0.01; its mix moves by 0.02 toward ore (kinds
/// below 13) or fish. Open, it counts down by how open it is; at the end
/// one piece leaves the network (event 29 to every peer but the host, the
/// count it came to), the countdown starts again at `rand(10, 30)`, and the
/// piece goes into the world: an ore or coal piece (request 96) at `0.3` up
/// from the funnel's place, less a tick of its motion, thrown up by how
/// open it is times `rand(0.25, 0.75)` with its body's motion there; a fish
/// (request 39, type `min(kind - 13, 67)`) at `0.1875` up, moving up at 1
/// m/s, with a splash to every peer. The particles and sounds of the
/// opening are the client's.
fn funnel<P: Pipes, E: Electricity>(
    part: &mut Part,
    c: Option<&mut CIsland>,
    around: &mut Around<'_, P, E>,
    levels: &mut Vec<HopperLevel>,
    requests: &mut Vec<Request>,
    rand_state: &mut u32,
) {
    let switched = on(around.bools, part.bool_in);
    let (joined, steam_joined) = part.fed;
    if !joined {
        return;
    }
    let Some(c) = c else { return };
    let Some(kind) = pick(c, part.ore_filter) else {
        part.funnel_open = 0.0;
        part.funnel_mix = 0.0;
        return;
    };
    let opens = part.damage == 0 && switched && steam_joined && c.counts[kind] > 0;
    part.funnel_open = bounded(if opens { part.funnel_open + 0.01 } else { part.funnel_open - 0.01 }, 0.0, 1.0);
    part.funnel_mix = bounded(if kind >= 13 { part.funnel_mix - 0.02 } else { part.funnel_mix + 0.02 }, 0.0, 1.0);
    let open = part.funnel_open;
    if open <= 0.0 {
        return;
    }
    // Where it is and how it moves (`sub_1400CD1A0`, `sub_1400CBD90`,
    // `sub_1400ECED0`; the sums `sub_1400C9300`, the difference
    // `sub_1400C9340`): its place in the world,
    // its own up (the definition's y, with the mirror) in the world, and
    // its body's motion at its place. A part in no world throws nothing.
    let Some(frame) = around.frame else { return };
    let rel = frame.turn(part.position);
    let at = frame.point(rel);
    let signs = part.mount.signs();
    let up = frame.turn(part.mount.turn([0.0, signs[1], 0.0]));
    let motion = frame.velocity_at(rel);
    if c.counts[kind] <= 0 {
        return;
    }
    if part.funnel_timer > 0.0 {
        part.funnel_timer -= open;
        return;
    }
    c.counts[kind] -= 1;
    levels.push(HopperLevel { body: part.body_index, voxel: part.voxel_position, level: c.counts[kind] as f32, item_kind: kind as u32, word_10: 0xFFFF, to_host: false });
    part.funnel_timer = rand_between(rand_state, 10.0, 30.0);
    let back = motion.map(|v| v / 60.0);
    let place = |height: f32| [0, 1, 2].map(|i| (at[i] + f64::from(up[i] * height)) - f64::from(back[i]));
    if kind < 13 {
        let r = rand_between(rand_state, 0.25, 0.75);
        let velocity = [0, 1, 2].map(|i| motion[i] + (up[i] * open) * r);
        requests.push(Request::Coal { at: place(0.3), velocity, kind: kind as u32 });
    } else {
        let fish = (kind as u32 - 13).min(67);
        requests.push(Request::Fish { fish, at: place(0.1875), velocity: up });
        requests.push(Request::Splash { at });
    }
}

/// The coal vacuum (case 0xD of `sub_14031F410`) **[D]**: switched on,
/// undamaged and given a hundredth of what it asks of its electricity
/// (`sub_140203BB0(slot, 0.01) >= 0.01`), it keeps a sensor in the world,
/// made when it starts to work (`sub_1403246A0`, appended to the world's
/// list) and dropped as soon as it stops; each tick the sensor's segment
/// is put from half a metre out of the vacuum along its own up (its
/// definition's y, with the mirror, normalised: `sub_1400C90B0`) to three
/// quarters. What it takes in is the world's pass (`sub_1405E7B70`,
/// `sw-server`). Its suction (`+1828`) moves by 0.2 a tick toward working
/// and its rattle (`+1832`) by 0.02 toward the sensor's last piece being
/// ore or coal: the sounds', bounded to 0..1.
fn vacuum<P: Pipes, E: Electricity>(part: &mut Part, around: &mut Around<'_, P, E>) {
    let mut working = on(around.bools, part.bool_in) && part.damage == 0;
    if working && around.electricity.consume(0.01) < 0.01 {
        working = false;
    }
    match (working, around.frame) {
        (true, Some(frame)) => {
            let rel = frame.turn(part.position);
            let at = frame.point(rel);
            let signs = part.mount.signs();
            let up = frame.turn(part.mount.turn([0.0, signs[1], 0.0])).map(f64::from);
            let length = (up[0] * up[0] + up[1] * up[1] + up[2] * up[2]).sqrt();
            let up = if length <= 0.0 { [1.0, 0.0, 0.0] } else { up.map(|v| v / length) };
            let start = [0, 1, 2].map(|i| at[i] + up[i] * 0.5);
            let end = [0, 1, 2].map(|i| start[i] + up[i] * 0.25);
            let sensor = part.vacuum.get_or_insert_with(|| VacuumSensor {
                serial: sw_script::turn::ordered(|| VACUUM_SERIAL.fetch_add(1, std::sync::atomic::Ordering::Relaxed)),
                start,
                end,
                small: false,
            });
            sensor.start = start;
            sensor.end = end;
        }
        // Working but in no world: it has no place to look from.
        (true, None) => {}
        (false, _) => part.vacuum = None,
    }
    part.funnel_open = bounded(if working { part.funnel_open + 0.2 } else { part.funnel_open - 0.2 }, 0.0, 1.0);
    let small = part.vacuum.is_some_and(|s| s.small);
    part.funnel_mix = bounded(if small { part.funnel_mix + 0.02 } else { part.funnel_mix - 0.02 }, 0.0, 1.0);
}

/// The mineral drill (case 9 of `sub_14031F410`) **[D]**, its own part:
/// its shaft (`comp+1008`) is turned with a weight of `def+2072` and gives
/// its speed (`+1784`, `sub_140203600`); the bit drags by `min(0.025,
/// |speed| / 560)` after the speed loses 1 %, by 0.01 more (at most 0.035)
/// in a tick its sensor's tip is in a deposit (`sensor+56`, which the
/// world's pass `sub_1405E73A0` sets and this clears), and it turns by
/// `speed / 60` (`+1872`). Its sensor's segment runs from a quarter metre
/// out along its own up to a metre and a quarter. What it digs out of the
/// world's deposits is the world's pass (`sub_1405E73A0`,
/// `crate::minerals`, run by the server after the physics step). The
/// contact object it puts into its body's physics (`sub_140324710`,
/// `sub_140324C30`: a 1 m ghost box that, while the drill turns faster
/// than 1, hurts the characters it touches by 1.92 a tick) is not
/// ported.
fn drill<P: Pipes, E: Electricity>(part: &mut Part, around: &mut Around<'_, P, E>, weight: f32) {
    if let Some(frame) = around.frame {
        let rel = frame.turn(part.position);
        let at = frame.point(rel);
        let signs = part.mount.signs();
        let up = frame.turn(part.mount.turn([0.0, signs[1], 0.0])).map(f64::from);
        let length = (up[0] * up[0] + up[1] * up[1] + up[2] * up[2]).sqrt();
        let up = if length <= 0.0 { [1.0, 0.0, 0.0] } else { up.map(|v| v / length) };
        let start = [0, 1, 2].map(|i| at[i] + up[i] * 0.25);
        let end = [0, 1, 2].map(|i| start[i] + up[i]);
        if part.drill_tip.is_none() {
            part.drill_serial = sw_script::turn::ordered(|| DRILL_SERIAL.fetch_add(1, std::sync::atomic::Ordering::Relaxed));
        }
        part.drill_tip = Some((start, end));
    }
    if let Some(s) = around.net.slots.get_mut(part.torque[0] as usize) {
        part.speed = s.exchange(weight, part.speed);
    }
    let mut drag = 0.025f32.min(part.speed.abs() / 560.0);
    part.speed *= 0.99;
    if std::mem::take(&mut part.drill_hit) {
        drag = bounded(drag + 0.01, 0.0, 0.035);
    }
    part.speed *= 1.0 - drag;
    part.drill_turn += part.speed / 60.0;
}

/// The water extractor (case 0xF) **[D]**: switched on, it melts a piece
/// of ice from its network (none needed with infinite fuel) and lets it
/// into its volume as water, at most `0.001 x` the electricity it gets of
/// 0.01 a tick; the water leaves through its first connection.
fn extractor<P: Pipes, E: Electricity>(part: &mut Part, c: Option<&mut CIsland>, around: &mut Around<'_, P, E>) {
    if on(around.bools, part.bool_in) {
        if part.coal_life <= 0.0 {
            if let Some(c) = c {
                if around.infinite_fuel {
                    part.coal_life += 1.0;
                } else if c.counts[ICE] > 0 {
                    c.counts[ICE] -= 1;
                    part.coal_life += 1.0;
                }
            }
        }
        if part.coal_life > 0.0 {
            let water = around.electricity.consume(0.01) * 0.001;
            if part.v[0].cap - part.v[0].total >= water {
                part.coal_life -= water;
                part.v[0].vol[WATER] += water;
                part.v[0].recount();
            }
        }
    }
    if joined(around.pipes, part.fluid[0]) {
        around.pipes.to_volume(part.fluid[0], &mut part.v[0], 0.0, 1.0, false, true, ONLY_WATER);
    }
}

#[cfg(test)]
mod tests;
