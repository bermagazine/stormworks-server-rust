//! The fluids of one vehicle: its fluid islands, the fluid parts (class
//! 24 tanks, ports, valves, manual pumps, measures, nozzles, and
//! spawners; class 25 electric pumps; fluid connections of the other parts
//! (engines); and the
//! spaces its hull closes in, built once at the spawn into flat lists, and
//! their tick (`reference/notes/fluids.md`, 3, 5 and 7).
//!
//! * Islands (`vehicle_state_layout.md` 2.2): fluid nodes (kind 3) with a
//!   round face that passes fluid (`trans_type` 2) at their place, joined
//!   face to face or by pipe pieces (class 6), body by body, as
//!   [`crate::state`] counts them. Links of kind 3 join nothing: the
//!   loader's link pass (`sub_1403DBC10`) has cases for kinds 4 and 8
//!   only.
//! * Every component with fluid nodes gets a [`Slot`] for each, in the
//!   order of its definition's nodes of kind 3 (`sub_1402368E0` counts them
//!   whatever their direction): class 24 `comp+328`, `comp+384`, ..; an
//!   engine's six ([`Fluids::pipes`]).
//! * Compartments are the volumes of [`crate::state`]'s hull generator,
//!   given to the vehicle with its state's layout ([`Fluids::fit`]): a
//!   vehicle whose state cannot be laid out has none.
//! * A tick (the drive's, [`crate::drive::train::Train`]): step A solves
//!   the islands ([`super::solve`]), then each part in component order
//!   moves what was granted, then the compartments weigh.
//! * What the tanks weigh (`sub_140200040`, host only) is handed to the
//!   world as the weights its bodies carry ([`Fluids::weights`]), where the
//!   spawn's estimate (`crate::mass`) stood.
//!
//! Costs: a vehicle without fluid parts has empty lists and is never due
//! for them; otherwise O(slots + parts + compartments) a tick, nothing
//! allocated.

use std::collections::VecDeque;
use crate::hash::HashMap;
use std::sync::Arc;

use super::{
    air_temperature, between, compartment_force, outside, sea_temperature, solve, spawn_into, tank_at_spawn, to_volume, Blend,
    Slot, Volume, ALL, CO2, DIESEL, HYDROGEN, ISLAND_CAPACITY, JET_FUEL, NITROGEN, NONE, OXYGEN, PER_CELL, WATER,
};
use crate::blueprint::Blueprint;
use crate::chip::Composite;
use crate::definition::{Catalog, ComponentDefinition, CLASS_MICROPROCESSOR};
use crate::drive::power::{Grid, Wiring};
use crate::drive::{add, cross, dot, limited, scale, BodyFrame, Mount, Push, Surroundings};
use crate::space::Wake;
use crate::spray::{Barrel, Sprayed};

/// The class of tanks, ports, valves and the like, and of electric pumps.
pub const CLASS_FLUID: u32 = 24;
pub const CLASS_PUMP: u32 = 25;
/// Class 24 slots in the order of the original class descriptor in
/// `classes.in`: two number outputs, an on/off input, three number
/// inputs, a composite input and a composite output. The n-th slot of
/// each direction and kind takes the n-th matching node.
pub const FLUID_SLOTS: [(bool, u32); 8] = [(true, 1), (true, 1), (false, 0), (false, 1), (false, 1), (false, 1), (false, 5), (true, 5)];
/// Of class 25: "On/Off" in, "Flow Rate" out.
pub const PUMP_SLOTS: [(bool, u32); 2] = [(false, 0), (true, 1)];

/// Diesel and jet fuel are deferred from the loader and filled in the
/// single first-spawn pass (`Fluids::initialize_air`), where the tile's
/// warehouse can limit the amount by the original's `infinite_money` rule.
pub const FUEL_AT_SPAWN: bool = false;
/// A part whose document states no `fluid_filter` lets no fluid through
/// its valve: the constructor's -1 (0x140301493) is overwritten by the
/// reader's default 0 when the attribute is absent (`sub_140308C70`
/// 0x140308DF7 -> `sub_140709450`, `*a4 = a5` at 0x14070952A), and the
/// writer leaves the attribute out only when it is 0. Every valve type
/// passes comp+1428 as the mask (0x1403050C2).
pub const FILTER_WHEN_ABSENT: u32 = 0;
/// A tank's and a radiator's contents follow the temperature around them
/// by this share of the difference a tick (0x1403064CB: 0.001; a
/// radiator's times its cooling factor 1..3, 0x140306770: 0.003).
const TANK_DRIFT: f32 = 0.001;
const RADIATOR_DRIFT: f32 = 0.003;
/// The temperature around is looked at when the world's clock is a
/// multiple of 16 (`sub_1401CEF90(a11) & 0xF`, 0x14030645A).
const LOOK_PERIOD: u32 = 16;
/// A radiator's fan: what it draws (0x140306533: 0.001), the level it
/// cools by at most (0x140306522: 2.0) and the air speed that counts as
/// one (0x1403065BD: 40.0).
const FAN_DRAW: f32 = 0.001;
const FAN_MOST: f32 = 2.0;
const AIR_SPEED: f32 = 40.0;
/// Below this many degrees between a tank's contents and what they follow
/// the fluids may rest (the rewrite's rest rule; the original ticks every
/// tick).
const TEMPERATURE_REST: f32 = 0.001;
/// Below this many litres a tick, and requests below this many units, the
/// fluids are at rest and need no tick.
const AT_REST: f32 = 1e-4;
/// A tank's weight is handed to the world again when it changed by more
/// than this many newtons.
const WEIGHT_STEP: f32 = 0.01;
/// What a valve of type 4 draws to switch (0x140304EDE: 0.099999994), and
/// one of type 5 to change (0x140304F3F: 0.01).
const SWITCH: f32 = 0.099_999_994;
const CHANGE: f32 = 0.009_999_999_8;

/// The `water_component_type`s (`def+3740`).
const PORT_TYPES: [u32; 4] = [0, 12, 15, 23];
const SCOOP: u32 = 15;
const MEASURE: u32 = 1;
const PRESSURE_SENSOR: u32 = 6;
const BAROMETER: u32 = 30;
const RELIEF_VALVE: u32 = 32;
const FILTER_V2: u32 = 27;
const DISTILLATION_TRAY: u32 = 26;
const FUEL_CELL: u32 = 34;
const CRYO_COOLER: u32 = 33;
/// `sub_140200400` classifications used by type 32 at `sub_140302340`.
const RELIEF_GAS: u32 = 0x1c98;
const RELIEF_LIQUID: u32 = 0x0367;
const NOZZLE: u32 = 2;
/// Water jet, class 24 type 11 (sub_140302340, case 0xB).
pub const WATER_JET: u32 = 11;
/// Impeller pump (small and large), class 24 type 14.
pub const IMPELLER_PUMP: u32 = 14;
/// Centrifugal separator, class 24 type 28 (sub_140302340, case 0x1C).
pub const CENTRIFUGAL_SEPARATOR: u32 = 28;
/// Reaction control thruster, class 24 type 29 (sub_140302340 case 0x1D).
pub const RCS: u32 = 29;
const RCS_XZ: f32 = 0.894_427_18;
const RCS_Y: f32 = -0.447_213_59;
const RCS_FORCE: f32 = 380.0;
const SPAWNER: u32 = 7;
const TANK: u32 = 8;
const RADIATOR: u32 = 9;
const COMPRESSED: u32 = 20;
const VALVE_TYPES: [u32; 5] = [3, 4, 5, 10, 21];
const WHISTLE: u32 = 23;
/// `sub_140302340` case 0x18, one tick of sea-water conversion.
const DESAL_STEP: f32 = 0.000_300_000_01;
/// sub_140302340 case 0x19: slurry cleaned and fresh water consumed each tick.
const SLURRY_STEP: f32 = 0.004_999_999_9;
const FILTER_WATER_STEP: f32 = 0.001;

/// What a fluid part is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    /// A tank (types 8 and 20): its contents, its two fluid slots, and the
    /// temperature around it as it follows it (`comp+1664`). `compressed`
    /// for type 20: the workbench return (`sub_1405FD1D0`) takes from
    /// type 8 only.
    Tank { v: Volume, slots: [u32; 2], weighs: bool, around: Blend, fluid_type: u32, spawn_fuel: Option<(u32, f32)>, compressed: bool },
    /// A radiator (type 9): moves only with both its slots in islands
    /// (0x140306618); its fan (`comp+1208`, on with power and its on/off
    /// input) and the air going past cool it faster.
    Radiator { v: Volume, slots: [u32; 2], fan: bool, around: Blend, electric: u32 },
    /// Type 13: slot 0 flows into its half-voxel buffer, slot 1 flows out,
    /// and CO2 decays by 3% each tick (sub_140302340, case 0xD).
    CatalyticConverter { v: Volume },
    /// Type 24: slot 0 admits any fluid, 0.0003 units of sea water become
    /// fresh water per tick, and slot 1 releases only fresh water.
    Desalinator { v: Volume },
    /// Type 25: water and slurry have separate 0.05-per-voxel buffers.
    /// Water is consumed to desaturate slurry before the filtered outlet.
    SlurryFilter { primary: Volume, secondary: Volume },
    /// Type 26: a compartment outlet passing species 5, 1, or 2 according
    /// to the component's height above that compartment's world AABB floor.
    DistillationTray { slot: u32 },
    /// Type 28: slot 0 fills the primary buffer, slot 1 drains it, and
    /// slot 2 drains the dense-fluid buffer. Both buffers have capacity 4.
    CentrifugalSeparator { primary: Volume, secondary: Volume, speed: f32 },
    /// Type 31: when space DLC is active, Enable and power consume
    /// compartment water into a half-voxel buffer, then output filtered
    /// oxygen and hydrogen (sub_140302340 case 0x1F).
    Electrolyser { v: Volume, secondary: Volume, activate: bool, electric: u32 },
    /// Type 34: oxygen and hydrogen react into water and charge an
    /// electric island, with three half-voxel internal volumes.
    FuelCell { primary: Volume, secondary: Volume, tertiary: Volume, electric: u32 },
    /// Type 33: two fluid buffers and an electric heat pump.
    CryoCooler { primary: Volume, secondary: Volume, activate: bool, electric: u32, around: Blend },
    /// Types 16, 17, 18: two half-voxel buffers with two fluid slots each;
    /// type 18 exchanges gas in the first with liquid in the second.
    HeatExchanger { primary: Volume, secondary: Volume, kind: u32, around: Blend },
    /// A port (types 0, 12, 15, 23): to the sea or the air, or into the
    /// compartment its mouth is in. A whistle (23) keeps its on/off input
    /// as `comp+1208` (0x140302A88).
    Port { slot: u32, kind: u32, activate: bool },
    /// A nozzle or water cannon (type 2): its pivot and pitch inputs
    /// latch in input_rotation after an electric draw when they change;
    /// fluid can leave through slot 0 but cannot enter it.
    /// What leaves is sprayed ([`crate::spray`]): `barrel` is where from.
    Nozzle { slot: u32, rotation: [f32; 2], has_pitch: bool, pivot_negative: bool, pitch_positive: bool, mouth: Option<[f32; 3]>, barrel: Option<Barrel> },
    /// Type 11: damped RPS, outside intake, powered deflectors and three
    /// host force events (sub_140302340, case 0xB). Spray and audio
    /// effects remain open.
    WaterJet { speed: f32, deflectors: [f32; 2], intake: Option<[f32; 3]>, mount: Option<Mount> },
    /// Four RCS nozzles in the body's axes. The body centre is the same
    /// mass model as the physics body's; without it, torque commands and
    /// force placement cannot be reconstructed (sub_140302340 case 0x1D).
    Rcs { thrust: f32, threshold: f32, nozzle: [[f32; 3]; 4], centre: Option<[f32; 3]> },
    /// Type 14: torque-driven fluid head from absolute RPS.
    ImpellerPump { a: u32, b: u32, pressure: f32 },
    /// A manual pump (class 24, type 22): held input, pump pressure, and
    /// the 60-tick handle opening blend (sub_140302340 case 0x16).
    ManualPump { a: u32, b: u32, pressure: f32, pressed: bool, opening: Blend },
    /// A valve (types 3, 4, 5, 10, 21) between its two slots: `activate`
    /// is `comp+1208` (`input_activate`, the switched state of type 4 and
    /// what a damaged valve of any type goes by), `pressed` the manual
    /// valve's `comp+2357` (`input_interactive`), `wanted` the variable
    /// valve's `comp+1312` (`input_rotation`).
    Valve { a: u32, b: u32, kind: u32, activate: bool, pressed: bool, wanted: f32, filter: u32, electric: u32 },
    /// An electric pump (class 25): `pump_pressure`, the document's
    /// `max_force_scale` and whether it ran (`is_on`, `comp+608`).
    Pump { a: u32, b: u32, pressure: f32, scale: f32, electric: u32, on: bool },
    /// A measure (type 1) of liquid, or of gas.
    Measure { gas: bool },
    /// Type 6: the pressure of the connected fluid island.
    PressureSensor { slot: u32 },
    /// Type 30: pressure in its compartment, or atmospheric pressure at
    /// its world height; zero when damaged (`sub_140302340`, case 0x1E).
    Barometer,
    /// Type 32: gas or liquid mask between two islands, flow of the
    /// second slot on its first numeric output. Damage is ignored here.
    ReliefValve { a: u32, b: u32, mask: u32 },
    /// Type 27: the document filter selects gas with bit 3 and liquid
    /// with bit 0; the tick passes only those selected fluids.
    FilterV2 { a: u32, b: u32, mask: u32 },
    /// A spawner (type 7): what it fills its compartment with, once.
    Spawner { fluid: u32, fill: f32 },
    /// Anything else of the two classes: its slots take part in islands,
    /// but its tick is not modeled (UNVERIFIED: other converters,
    /// exchangers and the rest of fluids.md 3.5).
    Idle,
}

/// A fluid part of the vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Part {
    pub body: u32,
    pub component: u32,
    pub kind: Kind,
    /// Where it is: its origin voxel (`comp+24`, what the original takes
    /// the tank's weight and a port's place at), metres from the origin of
    /// the vehicle's grid.
    pub at: [f32; 3],
    /// The compartment its mouth is in, for ports, measures and
    /// spawners; [`NONE`] otherwise.
    pub compartment: u32,
    /// Its logic slots: on/off in, number in; number out, number out.
    pub inputs: [u32; 2],
    pub outputs: [u32; 2],
    /// All eight logic slots in the order of class 24's descriptor.
    pub state_slots: [u32; 8],
    /// Its first electric slot, serialized at offset 68 (class 24) or
    /// 33 (class 25).
    pub electric: u32,
    /// The torque slot of a water jet's RPS input; NONE for other parts.
    /// Logic registers this alongside the class-24 tick.
    pub torque_slot: u32,
    /// Where its `contained_volume` is in the vehicle's state, and its two
    /// fluid slots (`fluid_1`, `fluid_2`; a pump's `input_water`,
    /// `output_water`).
    pub state: usize,
    pub secondary_state: usize,
    pub tertiary_state: usize,
    pub fluid_slots: [u32; 4],
    pub slot_state: [usize; 2],
    /// Where its pressed state is (`input_interactive`, `comp+2357`).
    pub interactive: usize,
    /// Where its `input_activate` (`comp+1208`) is, and a variable
    /// valve's `input_rotation` (`comp+1312`); a pump's `is_on`.
    pub activate: usize,
    pub rotation: usize,
    /// Its composite output (`comp+1008`), a place in the vehicle's list.
    pub composite: u32,
    /// Its voxels (`def+184`) and, for a port, its own x axis in the
    /// vehicle's grid, mirrored as the component is (`sub_140236DD0` of
    /// `def+64`, turned by `comp+48`): what a scoop faces.
    pub voxels: f32,
    pub facing: [f32; 3],
    /// Whether its component is broken (`sub_140239AE0`); handed from
    /// `Logic::damage` before the part ticks.
    pub damaged: bool,
}

/// A space the hull of a body closes in (`Cv` of fluids.md).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Compartment {
    pub body: u32,
    pub v: Volume,
    /// Ambient sample smoothed by the original 16-tick blend at Cv+248.
    pub around: Blend,
    /// Where its weight acts: the middle of its cells, metres from the
    /// origin of the vehicle's grid.
    pub centre: [f32; 3],
    /// The lowest and highest of its cells. The heights the steam parts,
    /// the heaters and the fires take from it go by these; the original's by
    /// `walls`.
    pub low: [i32; 3],
    pub high: [i32; 3],
    /// The lowest and highest of the cells its faces are on, its walls: the
    /// box `Cv+0..20` its water stands in ([`crate::logic::flooding`]).
    pub walls: [[i32; 3]; 2],
    /// Where its record is in the vehicle's state.
    pub state: usize,
}

/// The fluids of a vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Fluids {
    pub islands: Vec<Volume>,
    pub slots: Vec<Slot>,
    pub parts: Vec<Part>,
    pub compartments: Vec<Compartment>,
    /// Each body's cells in its compartments ([`crate::state::Layout::inside`]).
    inside: Vec<std::sync::Arc<crate::state::Inside>>,
    /// Where each island's record is in the state; empty when the
    /// layout's islands are not these.
    island_state: Vec<usize>,
    /// Which part a component is.
    index: HashMap<(u32, u32), u32>,
    /// The first slot and how many of every component with fluid nodes.
    first_slot: HashMap<(u32, u32), (u32, u32)>,
    sums: Vec<[f32; 2]>,
    /// The compartments' pushes of the last tick, by body.
    pushes: Vec<(u32, Push)>,
    /// What the tanks weighed when last handed to the world, newtons.
    weighed: Vec<f32>,
    /// What moved in the last tick, litres, and whether anything was
    /// asked.
    moved: f32,
    asked: bool,
    /// What the nozzles threw out in the last tick, for the drops.
    sprayed: Vec<Sprayed>,
    /// Whether it has nozzles or fluid cannons.
    nozzles: bool,
    fitted: bool,
    /// The tile's warehouse has given what the coming load would fill in,
    /// which passes over its own fill once.
    air_initialized: bool,
}

/// Steam blocks use the same fluid slots and island transfer routines as
/// tanks and pumps. Keep their internal volume's fields in the original
/// order when crossing the two modules' volume types.
pub struct SteamPipes<'a> {
    fluids: &'a mut Fluids,
}

impl<'a> SteamPipes<'a> {
    pub fn new(fluids: &'a mut Fluids) -> Self {
        Self { fluids }
    }
}

fn from_steam(v: crate::steam::Volume) -> Volume {
    Volume { cap: v.cap, vol: v.vol, total: v.total, temp: v.temp, rad: v.rad }
}

fn to_steam(v: Volume) -> crate::steam::Volume {
    crate::steam::Volume { cap: v.cap, vol: v.vol, total: v.total, temp: v.temp, rad: v.rad }
}

impl crate::steam::Pipes for SteamPipes<'_> {
    fn joined(&self, slot: u32) -> bool {
        self.fluids.slots.get(slot as usize)
            .is_some_and(|s| (s.island as usize) < self.fluids.islands.len())
    }

    fn to_volume(&mut self, slot: u32, w: &mut crate::steam::Volume, head: f32, opening: f32, no_back: bool, no_fwd: bool, mask: u32) -> crate::steam::Volume {
        let Some(slot) = self.fluids.slots.get_mut(slot as usize) else { return crate::steam::Volume::default() };
        let Some(island) = self.fluids.islands.get_mut(slot.island as usize) else { return crate::steam::Volume::default() };
        let mut volume = from_steam(*w);
        let moved = super::to_volume(slot, island, &mut volume, head, opening, no_back, no_fwd, mask);
        *w = to_steam(volume);
        self.fluids.moved += moved.vol.iter().fold(0.0f32, |sum, amount| sum + amount.abs());
        to_steam(moved)
    }

    fn between(&mut self, a: u32, b: u32, head: f32, opening: f32, one_way: bool, mask: u32) -> crate::steam::Volume {
        let moved = super::between(&mut self.fluids.slots, &mut self.fluids.islands, a, b, head, opening, one_way, mask);
        self.fluids.moved += moved.vol.iter().fold(0.0f32, |sum, amount| sum + amount.abs());
        to_steam(moved)
    }
}

/// The two target values of class-24 type 2 after the original clamps
/// and mirror signs (sub_140302340, case 2).
fn nozzle_target(pivot: f32, pitch: f32, has_pitch: bool, pivot_negative: bool, pitch_positive: bool) -> [f32; 2] {
    if has_pitch {
        [
            super::bounded(pivot, -1.0, 1.0) * if pivot_negative { -1.570_796_4 } else { 1.570_796_4 },
            super::bounded(pitch, -1.0, 1.0) * if pitch_positive { 1.0 } else { -1.0 },
        ]
    } else {
        [super::bounded(pivot, 0.0, 1.0), 0.0]
    }
}

/// sub_1400CA3A0: rotate a mirrored definition direction through the
/// component matrix, retaining the source's f32 addition order.
fn waterjet_component_turn(mount: &Mount, v: [f32; 3]) -> [f32; 3] {
    let r = &mount.rotation;
    let [x, y, z] = v;
    [
        (y * r[3] + x * r[0]) + z * r[6],
        (x * r[1] + y * r[4]) + z * r[7],
        (x * r[2] + y * r[5]) + z * r[8],
    ]
}

/// sub_1400CBD90 followed by sub_1400C92D0: the original multiplies a
/// f64 body rotation by the f64 cast of a local f32 direction, then
/// rounds the result back to f32. BodyFrame currently stores its axes
/// as f32, so the original's f64 matrix precision is still unavailable.
fn waterjet_body_turn(frame: &BodyFrame, v: [f32; 3]) -> [f32; 3] {
    let v = v.map(f64::from);
    [0, 1, 2].map(|i| {
        ((v[1] * f64::from(frame.axes[1][i]) + v[0] * f64::from(frame.axes[0][i]))
            + v[2] * f64::from(frame.axes[2][i])) as f32
    })
}

/// sub_1400CD1A0: transform the intake to its world point without the
/// f32 rounding used for the separate force event's relative lever.
fn waterjet_world_point(frame: &BodyFrame, v: [f32; 3]) -> [f64; 3] {
    let v = v.map(f64::from);
    [0, 1, 2].map(|i| {
        ((v[0] * f64::from(frame.axes[0][i]) + v[1] * f64::from(frame.axes[1][i]))
            + v[2] * f64::from(frame.axes[2][i])) + frame.centre[i]
    })
}

/// sub_1400F8460: the host force event divides by the body's group
/// mass, caps the acceleration vector at 100, then multiplies by mass.
fn waterjet_limited(force: [f32; 3], mass: f32) -> [f32; 3] {
    let mut v = force.map(|f| f / mass);
    let squared = (v[1] * v[1] + v[0] * v[0]) + v[2] * v[2];
    if squared > 100.0 * 100.0 {
        let length = ((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]).sqrt();
        v = if length <= 0.0 {
            [1.0, 0.0, 0.0]
        } else {
            v.map(|f| f / length)
        };
        v = v.map(|f| f * 100.0);
    }
    v.map(|f| f * mass)
}

/// Puts a number into a logic slot, if the part has it; whether it
/// changed.
fn set(numbers: &mut [f32], place: u32, value: f32) -> bool {
    match numbers.get_mut(place as usize) {
        Some(n) if n.to_bits() != value.to_bits() => {
            *n = value;
            true
        }
        _ => false,
    }
}

/// Puts a number into a composite's channel; whether it changed.
fn put_number(n: &mut f32, value: f32) -> bool {
    let changed = n.to_bits() != value.to_bits();
    *n = value;
    changed
}

/// How many channels of its composite a measure fills (`comp+1036..1084`).
const MEASURED: usize = 13;

/// What a measure says of one fluid (`sub_1401FFFC0`): ten times the
/// amount, gases sixty times that again.
fn measured(v: &Volume, fluid: usize) -> f32 {
    if super::LIQUID[fluid] {
        v.vol[fluid] * 10.0
    } else {
        (v.vol[fluid] * 60.0) * 10.0
    }
}

/// `sub_14070A2B0(a, b, k)`: `(b - a) * k + a`.
fn lerp(a: f32, b: f32, k: f32) -> f32 {
    (b - a) * k + a
}

/// Whether a slot is in one of `count` islands.
fn in_island(slots: &[Slot], count: usize, slot: u32) -> bool {
    slots.get(slot as usize).is_some_and(|s| (s.island as usize) < count)
}

/// Cv+36 from sub_14039C300 / sub_1400D74B0: transform all eight corners
/// of the compartment cell box, then narrow the minimum world Y to f32.
/// The original converts each cell to f32, multiplies by 0.25f, and widens
/// to f64 before the matrix multiply. BodyFrame holds the same transform
/// geometrically, though its axes have only f32 precision.
fn compartment_min_y(frame: &BodyFrame, low: [i32; 3], high: [i32; 3]) -> f32 {
    let metres = |cell: i32| f64::from((cell as f32) * 0.25);
    let mut min_y = f64::INFINITY;
    for x in [low[0], high[0]] {
        for y in [low[1], high[1]] {
            for z in [low[2], high[2]] {
                let (x, y, z) = (metres(x), metres(y), metres(z));
                // Source order for each corner's Y: y*M11 + x*M01 + z*M21 + Ty.
                let world_y = y * f64::from(frame.axes[1][1])
                    + x * f64::from(frame.axes[0][1])
                    + z * f64::from(frame.axes[2][1])
                    + frame.centre[1];
                min_y = min_y.min(world_y);
            }
        }
    }
    min_y as f32
}

/// Cv+36 and Cv+40 (`sub_14039C300` 0x14039CAF3.., `sub_1400D74B0`): the
/// lowest and highest world height of the eight corners of the
/// compartment's cell box, each `f32(cell) * 0.25`, through the body's grid
/// matrix (`body+2440`; the frame's centre is the grid's origin).
pub fn compartment_heights(frame: &BodyFrame, low: [i32; 3], high: [i32; 3]) -> (f32, f32) {
    let metres = |cell: i32| f64::from((cell as f32) * 0.25);
    let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);
    for x in [low[0], high[0]] {
        for y in [low[1], high[1]] {
            for z in [low[2], high[2]] {
                let (x, y, z) = (metres(x), metres(y), metres(z));
                let world_y = y * f64::from(frame.axes[1][1]) + x * f64::from(frame.axes[0][1]) + z * f64::from(frame.axes[2][1]) + frame.centre[1];
                min_y = min_y.min(world_y);
                max_y = max_y.max(world_y);
            }
        }
    }
    (min_y as f32, max_y as f32)
}

/// A direction of the definition, by `orientation`.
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

/// The fluid islands of a vehicle (`sub_1403B1F70`, pass 2; the same walk
/// as `crate::state`'s count): for each body, which fluid node (component,
/// its rank among the component's nodes of kind 3) is in which island;
/// and how many there are.
fn islands(plan: &Blueprint, kinds: &[Vec<Option<Arc<ComponentDefinition>>>]) -> (usize, HashMap<(u32, u32, u32), u32>) {
    const FLUID_FACE: u32 = 2;
    const FLUID_NODE: u32 = 3;
    const ROUND: u32 = 3;
    const PIPE: u32 = 6;
    let mut count = 0;
    let mut joined = HashMap::default();
    for (b, body) in plan.bodies.iter().enumerate() {
        let kinds = &kinds[b];
        let turned = |c: usize, d: [i32; 3]| body.components[c].turn(d);
        let mut cells: HashMap<[i32; 3], u32> = HashMap::default();
        for (index, (component, kind)) in body.components.iter().zip(kinds).enumerate() {
            let Some(kind) = kind else { continue };
            if kind.class == CLASS_MICROPROCESSOR {
                let [width, length] = component.chip.unwrap_or([1, 1]).map(|n| n.clamp(1, 64) as i32);
                for x in 0..width {
                    for z in 0..length {
                        cells.entry(component.place([x, 0, z])).or_insert(index as u32);
                    }
                }
            } else {
                for voxel in &kind.voxels {
                    cells.entry(component.place(voxel.position)).or_insert(index as u32);
                }
            }
        }
        let mut ports: Vec<([i32; 3], [i32; 3], u32, u32)> = Vec::new();
        for (index, (component, kind)) in body.components.iter().zip(kinds).enumerate() {
            let Some(kind) = kind else { continue };
            if matches!(kind.class, 0 | 9 | 3 | 6 | 19) {
                continue;
            }
            for surface in kind.surfaces.iter().filter(|s| s.shape == ROUND && s.trans_type == FLUID_FACE) {
                let towards = turned(index, facing(surface.orientation));
                let (mut found, mut other, mut rank) = (None, false, 0);
                for (node, orientation) in kind.nodes.iter().zip(&kind.node_orientations) {
                    let here = node.position == surface.position && turned(index, facing(*orientation)) == towards;
                    if node.kind == FLUID_NODE {
                        if here {
                            found = Some(rank);
                        }
                        rank += 1;
                    } else if here && node.kind == 2 {
                        other = true;
                    }
                }
                match found {
                    _ if other => {}
                    Some(rank) if matches!(kind.class, 7 | 20) && rank >= 1 => {}
                    Some(rank) if !(kind.class == CLASS_FLUID && rank >= 4) => ports.push((component.place(surface.position), towards, index as u32, rank)),
                    _ => {}
                }
            }
        }
        let mut waiting: VecDeque<usize> = (0..ports.len()).collect();
        let mut search: VecDeque<([i32; 3], [i32; 3])> = VecDeque::new();
        let mut pipes: Vec<u32> = Vec::new();
        let mut members: Vec<usize> = Vec::new();
        while let Some(first) = waiting.pop_front() {
            members.clear();
            members.push(first);
            search.clear();
            pipes.clear();
            search.push_back((ports[first].0, ports[first].1));
            while let Some((from, towards)) = search.pop_front() {
                let cell = crate::blueprint::next_cell(from, towards);
                let against = towards.map(i32::wrapping_neg);
                let Some(&index) = cells.get(&cell) else { continue };
                let Some(kind) = &kinds[index as usize] else { continue };
                if kind.class == PIPE {
                    if pipes.contains(&index) {
                        continue;
                    }
                    pipes.push(index);
                    let round = || kind.surfaces.iter().enumerate().filter(|(_, s)| s.shape == ROUND);
                    if let Some((entry, _)) = round().find(|(_, s)| turned(index as usize, facing(s.orientation)) == against) {
                        search.extend(round().filter(|(i, _)| *i != entry).map(|(_, s)| (cell, turned(index as usize, facing(s.orientation)))));
                    }
                } else if let Some(place) = waiting.iter().position(|p| (ports[*p].0, ports[*p].1) == (cell, against)) {
                    members.push(waiting.remove(place).expect("just found"));
                }
            }
            if members.len() >= 2 {
                for &port in &members {
                    joined.insert((b as u32, ports[port].2, ports[port].3), count as u32);
                }
                count += 1;
            }
        }
    }
    (count, joined)
}

fn take_tile_fuel(stock: &mut f32, requested: f32) -> (f32, bool) {
    if requested <= 0.0 {
        return (0.0, false);
    }
    let insufficient = requested > *stock;
    let amount = requested.min(*stock);
    *stock -= amount;
    (amount, insufficient)
}

/// The outside at a place where the water stands at `water`
/// (`sub_14027A370`): the weather's temperatures, the radiation, the oil on
/// the sea.
fn outside_at(world: &dyn crate::logic::sensor::Sensing, at: [f64; 3], water: f64) -> Volume {
    let field = world.weather_field(at[0], at[2]);
    let spilt = if water <= at[1] { 0.0 } else { world.oil_spill(at) };
    let mut w = outside(at[1], water, air_temperature(field, at[1]), sea_temperature(field, at[1]), spilt);
    w.rad = world.radiation(at);
    w
}

/// The oil, diesel and jet fuel of what went out of a pipe are oil on the
/// sea, on land too; what came in is taken from it (`sub_1403561D0`,
/// types 3 and 11 outside a compartment).
fn spill(world: &dyn crate::logic::sensor::Sensing, at: [f64; 3], went: &Volume) {
    let oil = (went.vol[super::DIESEL] + went.vol[super::OIL]) + went.vol[super::JET_FUEL];
    if oil != 0.0 {
        world.spill_oil(at, oil);
    }
}

impl Fluids {
    /// Returns diesel and jet fuel held by a vehicle to its tile warehouse
    /// (`sub_1405FD1D0`, run only without `infinite_money`): of every hull
    /// compartment of every body (`body+3968`, vol[1] and vol[2] at +64 and
    /// +68) and of every type-8 tank (`comp+1448` / `+1452`), whatever the
    /// tank was set to hold. Each such volume is then emptied whole: its 13
    /// fluids and its total (`+60..+116` and `comp+1444..+1500` zeroed), not
    /// just the fuel. Pipe islands are not visited, nor tanks of type 20.
    pub fn take_warehouse_fuel(&mut self) -> [f32; 2] {
        let mut returned = [0.0f32; 2];
        let take = |volume: &mut Volume, returned: &mut [f32; 2]| {
            returned[0] = volume.vol[crate::fluid::DIESEL] + returned[0];
            returned[1] = volume.vol[crate::fluid::JET_FUEL] + returned[1];
            volume.vol = [0.0; crate::fluid::FLUIDS];
            volume.total = 0.0;
        };
        for compartment in &mut self.compartments {
            take(&mut compartment.v, &mut returned);
        }
        for part in &mut self.parts {
            if let Kind::Tank { v, compressed: false, .. } = &mut part.kind {
                take(v, &mut returned);
            }
        }
        returned
    }

    /// The fluids of a vehicle as built: islands, a slot for every fluid
    /// node of every component, and a part for every component of class
    /// 24 or 25 (with what it holds at the spawn). `electric` gives pumps
    /// and valves their electric slot.
    pub fn of(plan: &Blueprint, catalog: &mut Catalog, electric: &Wiring) -> Fluids {
        let kinds: Vec<Vec<Option<Arc<ComponentDefinition>>>> =
            plan.bodies.iter().map(|body| body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect()).collect();
        let mut fluids = Fluids::default();
        let has_fluid = kinds.iter().flatten().flatten().any(|k| matches!(k.class, CLASS_FLUID | CLASS_PUMP) || k.nodes.iter().any(|n| n.kind == 3));
        if !has_fluid {
            return fluids;
        }
        // The original receives a6, the body's centre of mass, for RCS
        // hold velocity and the type-2 nozzle's and type-11 water jet's
        // fluid sampling points.
        // Reuse the mass calculation that supplies the physics body.
        let body_centres: Vec<_> = plan.bodies.iter().enumerate().map(|(b, body)| {
            if kinds[b].iter().flatten().any(|k| k.class == CLASS_FLUID && matches!(k.water_component_type, RCS | NOZZLE | WATER_JET)) {
                crate::mass::BodyMass::of(body, catalog).ok().map(|mass| mass.centre)
            } else {
                None
            }
        }).collect();
        let (count, joined) = islands(plan, &kinds);
        fluids.islands = vec![Volume::empty(ISLAND_CAPACITY); count];
        for (b, body) in plan.bodies.iter().enumerate() {
            for (c, component) in body.components.iter().enumerate() {
                let Some(kind) = &kinds[b][c] else { continue };
                let is_part = matches!(kind.class, CLASS_FLUID | CLASS_PUMP);
                let nodes = kind.nodes.iter().filter(|n| n.kind == 3).count() as u32;
                if nodes == 0 && !is_part {
                    continue;
                }
                // A slot for each fluid node, in their order (class 24:
                // `sub_140301A70`; a pump's "Fluid In", "Fluid Out"; an
                // engine's six). A part of the two classes has two at least.
                let first = fluids.slots.len() as u32;
                let made = if is_part { nodes.max(2) } else { nodes };
                for rank in 0..made {
                    let island = joined.get(&(b as u32, c as u32, rank)).copied().unwrap_or(NONE);
                    fluids.slots.push(Slot { island, ..Slot::default() });
                }
                fluids.first_slot.insert((b as u32, c as u32), (first, made));
                if !is_part {
                    continue;
                }
                let settings = plan.drive(b, c);
                let [s0, s1] = [first, first + 1];
                let at = component.position.map(|v| v as f32 * crate::definition::VOXEL);
                let filter = settings.fluid_filter.unwrap_or(FILTER_WHEN_ABSENT);
                let wire = electric.slot(b, c, 0);
                let fluid_type = settings.fluid_type.unwrap_or(1);
                let fill = settings.fluid_fill.unwrap_or(1.0).clamp(0.0, 1.0);
                let part_kind = if kind.class == CLASS_PUMP {
                    // `max_force_scale` 0.0 when the vehicle leaves it out
                    // (`sub_14030FD00`, 0x14030FD6A).
                    Kind::Pump { a: s0, b: s1, pressure: kind.drive.pump_pressure, scale: settings.max_force_scale.unwrap_or(0.0), electric: wire, on: false }
                } else {
                    match kind.water_component_type {
                        t @ (TANK | COMPRESSED) => {
                            let cap = PER_CELL * kind.voxels.len() as f32;
                            // A gas tank that says nothing holds air, as
                            // `crate::state` fills it.
                            let fluid = if t == COMPRESSED && fluid_type == super::DIESEL as u32 { super::AIR as u32 } else { fluid_type };
                            // `comp+1416` keeps the attribute as written (1 when
                            // left out), whatever the tank was filled with.
                            let spawn_fuel = (t == TANK && matches!(fluid as usize, DIESEL | JET_FUEL)).then_some((fluid, fill));
                            Kind::Tank {
                                v: tank_at_spawn(cap, fluid, fill, t == COMPRESSED, FUEL_AT_SPAWN),
                                slots: [s0, s1],
                                weighs: true,
                                around: Blend::AROUND,
                                fluid_type,
                                spawn_fuel,
                                compressed: t == COMPRESSED,
                            }
                        }
                        RADIATOR => {
                            // Full of fresh water at the spawn (the load
                            // fill, `sub_1403C85E0` 0x1403C88C5: vol_0 =
                            // cap). UNVERIFIED: the capacity, one unit a
                            // voxel (the writer of comp+1440 not found).
                            let mut v = Volume::empty(kind.voxels.len() as f32);
                            v.vol[super::WATER] = v.cap;
                            v.total = v.cap;
                            Kind::Radiator { v, slots: [s0, s1], fan: false, around: Blend::AROUND, electric: wire }
                        }
                        13 => Kind::CatalyticConverter { v: Volume::empty(kind.voxels.len() as f32 * 0.5) },
                        24 => Kind::Desalinator { v: Volume::empty(kind.voxels.len() as f32) },
                        25 => {
                            let cap = kind.voxels.len() as f32 * 0.050_000_001;
                            Kind::SlurryFilter { primary: Volume::empty(cap), secondary: Volume::empty(cap) }
                        },
                        DISTILLATION_TRAY => Kind::DistillationTray { slot: s0 },
                        CENTRIFUGAL_SEPARATOR => Kind::CentrifugalSeparator {
                            // sub_140301EC0 case 0x1C writes f32 bits 0x40800000
                            // to both capacities, independent of voxel count.
                            primary: Volume::empty(4.0),
                            secondary: Volume::empty(4.0),
                            speed: 0.0,
                        },
                        31 => {
                            let cap = kind.voxels.len() as f32 * 0.5;
                            Kind::Electrolyser { v: Volume::empty(cap), secondary: Volume::empty(cap), activate: false, electric: wire }
                        },
                        FUEL_CELL => {
                            let cap = kind.voxels.len() as f32 * 0.5;
                            Kind::FuelCell { primary: Volume::empty(cap), secondary: Volume::empty(cap), tertiary: Volume::empty(cap), electric: wire }
                        },
                        CRYO_COOLER => {
                            let cap = kind.voxels.len() as f32 * 0.5;
                            Kind::CryoCooler { primary: Volume::empty(cap), secondary: Volume::empty(cap), activate: false, electric: wire, around: Blend::AROUND }
                        },
                        t @ (16 | 17 | 18) => {
                            let cap = kind.voxels.len() as f32 * 0.5;
                            Kind::HeatExchanger { primary: Volume::empty(cap), secondary: Volume::empty(cap), kind: t, around: Blend::AROUND }
                        },
                        t if PORT_TYPES.contains(&t) => Kind::Port { slot: s0, kind: t, activate: false },
                        NOZZLE => {
                            // sub_140301A70 binds the second numeric input
                            // at +1264 when the definition has that node.
                            // Mirrored definition flags at +64 choose both
                            // signs of the two-rotation variant.
                            let mirror = component.mirror;
                            Kind::Nozzle {
                                slot: s0,
                                rotation: [0.0; 2],
                                has_pitch: kind.nodes.iter().filter(|n| n.kind == 1 && !n.is_output).nth(1).is_some(),
                                pivot_negative: (mirror & 4 != 0) ^ (mirror & 1 != 0),
                                pitch_positive: (mirror & 4 != 0) ^ (mirror & 2 != 0),
                                mouth: body_centres[b].map(|centre| {
                                    let mount = Mount::new(component.position, component.rotation, mirror, centre);
                                    add(mount.position, mount.turn([0.0, 0.5, 0.0]))
                                }),
                                barrel: body_centres[b].map(|centre| Barrel {
                                    mount: Mount::new(component.position, component.rotation, mirror, centre),
                                    pivot: kind.dynamic_body_position.map(|v| v as f32 * crate::definition::VOXEL),
                                }),
                            }
                        },
                        WATER_JET => Kind::WaterJet {
                            speed: 0.0,
                            deflectors: [0.0; 2],
                            mount: body_centres[b].map(|centre| {
                                Mount::new(component.position, component.rotation, component.mirror, centre)
                            }),
                            // def+3604 is rotated in integer voxel space,
                            // added to comp+24, scaled by 0.25f and offset
                            // by the body centre of mass (sub_140302340).
                            intake: body_centres[b].map(|centre| {
                                let voxel = component.place(kind.dynamic_body_position);
                                [0, 1, 2].map(|i| voxel[i] as f32 * crate::definition::VOXEL - centre[i])
                            }),
                        },
                        RCS => {
                            // sub_140302340 case 0x1D: def+64 mirror signs,
                            // then comp+48 rotation, with a shared -Y slope.
                            let sx = if component.mirror & 1 == 0 { 1.0 } else { -1.0 };
                            let sy = if component.mirror & 2 == 0 { 1.0 } else { -1.0 };
                            let sz = if component.mirror & 4 == 0 { 1.0 } else { -1.0 };
                            let r = component.rotation.map(|v| v as f32);
                            let turn = |v: [f32; 3]| [
                                (v[0] * r[0] + v[1] * r[3]) + v[2] * r[6],
                                (v[0] * r[1] + v[1] * r[4]) + v[2] * r[7],
                                (v[0] * r[2] + v[1] * r[5]) + v[2] * r[8],
                            ];
                            let y = sy * RCS_Y;
                            let nozzle = [
                                turn([sx * RCS_XZ, y, 0.0]),
                                turn([-sx * RCS_XZ, y, 0.0]),
                                turn([0.0, y, sz * RCS_XZ]),
                                turn([0.0, y, -sz * RCS_XZ]),
                            ];
                            Kind::Rcs {
                                thrust: super::bounded(settings.rcs_thrust.unwrap_or(1.0), 0.0, 1.0),
                                threshold: settings.rcs_threshold.unwrap_or(0.1),
                                nozzle,
                                centre: body_centres[b],
                            }
                        },
                        IMPELLER_PUMP => Kind::ImpellerPump { a: s0, b: s1, pressure: kind.drive.pump_pressure },
                        22 => Kind::ManualPump {
                            a: s0,
                            b: s1,
                            pressure: kind.drive.pump_pressure,
                            pressed: settings.interactive_default_state,
                            opening: Blend::MANUAL_PUMP,
                        },
                        t if VALVE_TYPES.contains(&t) => {
                            // `input_activate` 0 and `input_interactive` as
                            // the builder set it until the state says
                            // otherwise ([`Fluids::fit`]).
                            let pressed = t == 21 && settings.interactive_default_state;
                            Kind::Valve { a: s0, b: s1, kind: t, activate: false, pressed, wanted: 0.0, filter, electric: wire }
                        }
                        MEASURE => Kind::Measure { gas: kind.logic_gate_subtype == 1 },
                        PRESSURE_SENSOR => Kind::PressureSensor { slot: s0 },
                        BAROMETER => Kind::Barometer,
                        RELIEF_VALVE => Kind::ReliefValve { a: s0, b: s1, mask: if kind.logic_gate_subtype == 1 { RELIEF_GAS } else { RELIEF_LIQUID } },
                        FILTER_V2 => Kind::FilterV2 {
                            a: s0, b: s1,
                            mask: (if filter & (1 << 3) != 0 { RELIEF_GAS } else { 0 })
                                | (if filter & 1 != 0 { RELIEF_LIQUID } else { 0 }),
                        },
                        SPAWNER => Kind::Spawner { fluid: fluid_type, fill },
                        _ => Kind::Idle,
                    }
                };
                fluids.index.insert((b as u32, c as u32), fluids.parts.len() as u32);
                let facing = component.turn([1, 0, 0]).map(|v| v as f32);
                fluids.parts.push(Part {
                    body: b as u32,
                    component: c as u32,
                    kind: part_kind,
                    at,
                    compartment: NONE,
                    inputs: [NONE; 2],
                    outputs: [NONE; 2],
                    state_slots: [NONE; 8],
                    electric: wire,
                    torque_slot: NONE,
                    state: usize::MAX,
                    secondary_state: usize::MAX,
                    tertiary_state: usize::MAX,
                    fluid_slots: [s0, s1, if made > 2 { first + 2 } else { NONE }, if made > 3 { first + 3 } else { NONE }],
                    slot_state: [usize::MAX; 2],
                    interactive: usize::MAX,
                    activate: usize::MAX,
                    rotation: usize::MAX,
                    composite: NONE,
                    voxels: kind.voxels.len() as f32,
                    facing,
                    damaged: false,
                });
            }
        }
        fluids.sums.reserve(count);
        // A first tick, for the tanks' outputs and weight.
        fluids.moved = if fluids.parts.is_empty() { 0.0 } else { 1.0 };
        fluids.nozzles = fluids.parts.iter().any(|p| matches!(p.kind, Kind::Nozzle { .. }));
        fluids
    }

    pub fn is_empty(&self) -> bool {
        self.parts.is_empty() && self.compartments.is_empty() && self.slots.is_empty()
    }

    /// The six fluid connections of an engine of class 5, as
    /// [`crate::drive::engine::Pipes`] has them: [`NONE`] for those its
    /// definition lacks.
    pub fn pipes(&self, body: usize, component: usize) -> [u32; 6] {
        let mut at = [NONE; 6];
        if let Some(&(first, count)) = self.first_slot.get(&(body as u32, component as u32)) {
            for (rank, slot) in at.iter_mut().enumerate().take(count as usize) {
                *slot = first + rank as u32;
            }
        }
        at
    }

    /// The connections of a component: the first and how many follow it.
    pub fn connections(&self, body: usize, component: usize) -> std::ops::Range<u32> {
        self.first_slot.get(&(body as u32, component as u32)).map_or(0..0, |&(first, count)| first..first + count)
    }

    /// A tank's contents and its `fluid_type` attribute (`comp+1416`), for
    /// `server.getVehicleTank` (`sub_14030C9B0`).
    pub fn tank(&self, body: u32, component: u32) -> Option<(&Volume, u32)> {
        let index = *self.index.get(&(body, component))?;
        match &self.parts.get(index as usize)?.kind {
            Kind::Tank { v, fluid_type, .. } => Some((v, *fluid_type)),
            _ => None,
        }
    }

    /// Event 28 `set_vehicle_tank_level`'s apply (`sub_1405F51F0`) on a
    /// tank (types 8 and 20): `level` (in the tank's units, a tenth of a
    /// litre) kept within 0 and the capacity; a `kind` of 0 to 12 empties
    /// every slot of its phase - liquids 0, 1, 2, 5, 6, 8, 9, gases 3, 4,
    /// 7, 10, 11, 12 - then gets the level, and the total is the sum of
    /// the 13 (not kept within the capacity: the other phase stays). Any
    /// other kind changes nothing.
    pub fn set_tank_level(&mut self, body: u32, component: u32, level: f32, kind: u32) -> bool {
        let Some(&index) = self.index.get(&(body, component)) else { return false };
        let Some(Kind::Tank { v, .. }) = self.parts.get_mut(index as usize).map(|p| &mut p.kind) else { return false };
        let a = if level > 0.0 { level } else { 0.0 };
        let a = if a < v.cap { a } else { v.cap };
        if kind > 12 {
            return false;
        }
        const GAS: [bool; super::FLUIDS] = [false, false, false, true, true, false, false, true, false, false, true, true, true];
        let gas = GAS[kind as usize];
        for (slot, is_gas) in GAS.iter().enumerate() {
            if *is_gas == gas {
                v.vol[slot] = 0.0;
            }
        }
        v.vol[kind as usize] += a;
        v.total = v.vol.iter().fold(0.0, |sum, x| sum + x);
        true
    }

    /// The part a component is, given its logic slots (as
    /// [`FLUID_SLOTS`] or [`PUMP_SLOTS`] have them).
    pub fn bind(&mut self, body: usize, component: usize, places: &[u32]) -> Option<u32> {
        let index = *self.index.get(&(body as u32, component as u32))?;
        let part = &mut self.parts[index as usize];
        match places.len() {
            8 => {
                part.state_slots.copy_from_slice(places);
                part.inputs = [places[2], places[3]];
                part.outputs = [places[0], places[1]];
                part.composite = places[7];
            }
            2 => {
                part.state_slots[..2].copy_from_slice(places);
                part.inputs = [places[0], NONE];
                part.outputs = [places[1], NONE];
            }
            _ => {}
        }
        Some(index)
    }

    /// Takes in what the vehicle's state layout knows: where each
    /// volume's record is, the compartments of the bodies and which one
    /// each port's mouth is in. Tanks start with what the block holds,
    /// save the fuel the loader does not give ([`FUEL_AT_SPAWN`]);
    /// spawners then fill their compartments (`sub_1403C85E0`, in
    /// component order). Done once.
    pub fn fit(&mut self, layout: &crate::state::Layout) {
        if self.fitted {
            return;
        }
        self.fitted = true;
        let fluid_islands: Vec<usize> = layout.islands.iter().filter(|i| i.kind == crate::state::Network::Fluid).map(|i| i.at).collect();
        if fluid_islands.len() == self.islands.len() {
            self.island_state = fluid_islands;
        }
        self.compartments = layout
            .compartments
            .iter()
            .map(|c| Compartment { body: c.body, v: Volume::empty(c.capacity()), around: Blend::COMPARTMENT, centre: c.centre, low: c.low, high: c.high, walls: c.walls, state: c.at })
            .collect();
        self.inside.clone_from(&layout.inside);
        self.pushes.reserve(self.compartments.len()
            + self.parts.iter().filter(|p| matches!(p.kind, Kind::Rcs { .. })).count());
        for (body, component, compartment) in &layout.mouths {
            if let Some(&index) = self.index.get(&(*body, *component)) {
                self.parts[index as usize].compartment = *compartment;
            }
        }
        for part in &mut self.parts {
            if let Some(index) = layout.part(part.body, part.component) {
                if let Some((at, _)) = layout.field(index, "contained_volume") {
                    part.state = at;
                    // What the block was laid out with, where the rule
                    // above gave nothing else (fuel).
                    match &mut part.kind {
                        Kind::Tank { v, .. } | Kind::Radiator { v, .. } => {
                            let mut held = Volume::empty(v.cap);
                            held.read(&layout.block[at..at + 64]);
                            if held.total > 0.0 {
                                *v = held;
                            }
                        }
                        Kind::CatalyticConverter { v } | Kind::Desalinator { v } | Kind::Electrolyser { v, .. } => v.read(&layout.block[at..at + 64]),
                        Kind::HeatExchanger { primary, .. } | Kind::SlurryFilter { primary, .. } | Kind::FuelCell { primary, .. } | Kind::CentrifugalSeparator { primary, .. } | Kind::CryoCooler { primary, .. } => primary.read(&layout.block[at..at + 64]),
                        _ => {}
                    }
                }
                let names: [&str; 2] = if matches!(part.kind, Kind::Pump { .. }) { ["input_water", "output_water"] } else { ["fluid_1", "fluid_2"] };
                for (k, name) in names.iter().enumerate() {
                    if let Some((at, _)) = layout.field(index, name) {
                        part.slot_state[k] = at;
                    }
                }
                if let Some((at, _)) = layout.field(index, "contained_volume_secondary") {
                    part.secondary_state = at;
                    if let Kind::HeatExchanger { secondary, .. } | Kind::SlurryFilter { secondary, .. } | Kind::Electrolyser { secondary, .. } | Kind::FuelCell { secondary, .. } | Kind::CentrifugalSeparator { secondary, .. } | Kind::CryoCooler { secondary, .. } = &mut part.kind {
                        secondary.read(&layout.block[at..at + 64]);
                    }
                }
                if let Some((at, _)) = layout.field(index, "contained_volume_tertiary") {
                    part.tertiary_state = at;
                    if let Kind::FuelCell { tertiary, .. } = &mut part.kind {
                        tertiary.read(&layout.block[at..at + 64]);
                    }
                }
                let byte = |name: &str| layout.field(index, name).map(|(at, _)| at);
                if let Some(at) = byte("input_interactive") {
                    part.interactive = at;
                    match &mut part.kind {
                        Kind::Valve { kind: 21, pressed, .. } | Kind::ManualPump { pressed, .. } => {
                            *pressed = layout.block[at] != 0;
                        }
                        _ => {}
                    }
                }
                // `input_activate` (`comp+1208`) and a pump's `is_on`
                // (`comp+608`) as the state has them.
                if let Some(at) = byte(if matches!(part.kind, Kind::Pump { .. }) { "is_on" } else { "input_activate" }) {
                    part.activate = at;
                    let set = layout.block[at] != 0;
                    match &mut part.kind {
                        Kind::Valve { activate, .. } | Kind::Port { activate, .. } => *activate = set,
                        Kind::Radiator { fan, .. } => *fan = set,
                        Kind::Electrolyser { activate, .. } | Kind::CryoCooler { activate, .. } => *activate = set,
                        Kind::Pump { on, .. } => *on = set,
                        _ => {}
                    }
                }
                // A variable valve's opening (`input_rotation`, `comp+1312`).
                if let Some(at) = byte("input_rotation") {
                    part.rotation = at;
                    if let (Kind::Valve { kind: 5, wanted, .. }, Some(b)) = (&mut part.kind, layout.block.get(at..at + 4)) {
                        *wanted = f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                    }
                    if let (Kind::WaterJet { deflectors, .. } | Kind::Nozzle { rotation: deflectors, .. }, Some(b)) = (&mut part.kind, layout.block.get(at..at + 8)) {
                        deflectors[0] = f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                        deflectors[1] = f32::from_le_bytes([b[4], b[5], b[6], b[7]]);
                    }
                }
            }
            if let (Kind::Spawner { fluid, fill }, Some(c)) = (part.kind, self.compartments.get_mut(part.compartment as usize)) {
                spawn_into(&mut c.v, fluid, fill);
            }
        }
        if !self.compartments.is_empty() {
            self.moved = 1.0;
        }
    }

    /// The sole first-spawn path of `sub_1404E45B0`, body by body and
    /// component by component: type-7 fuel spawners fill their compartment,
    /// type-8 fuel tanks fill their volume, then compartments without gas
    /// get the original placeholder atmosphere. When `stock` is present,
    /// it is diesel and jet fuel from the spawn tile's warehouse and each
    /// component takes only what remains; without it, the caller has the
    /// original's unlimited-fuel path. A later body tick separates air into
    /// N2/O2/CO2. Returns whether any fill exceeded the stock.
    ///
    /// Every load that is a first spawn does it, onto what the state file
    /// had (0x140538AF0: `S+69` alone is asked): a vehicle that only
    /// batches load, whose `V+212` stays, is fuelled again each time.
    pub fn initialize_air(&mut self, mut block: Option<&mut [u8]>, mut stock: Option<&mut [f32; 2]>) -> bool {
        if std::mem::take(&mut self.air_initialized) {
            return false;
        }
        self.air_initialized = stock.is_some();
        let mut unlimited = [f32::INFINITY; 2];
        let stock: &mut [f32; 2] = match stock.as_deref_mut() {
            Some(stock) => stock,
            None => &mut unlimited,
        };
        let mut short = false;
        let mut bodies: Vec<u32> = self.compartments.iter().map(|c| c.body).chain(self.parts.iter().map(|p| p.body)).collect();
        bodies.sort_unstable();
        bodies.dedup();
        let (parts, compartments) = (&mut self.parts, &mut self.compartments);
        for body in bodies {
            for part in parts.iter_mut().filter(|p| p.body == body) {
                match &mut part.kind {
                    Kind::Spawner { fluid, fill } if matches!(*fluid as usize, DIESEL | JET_FUEL) => {
                        let Some(compartment) = compartments.get_mut(part.compartment as usize) else { continue };
                        let requested = (compartment.v.cap - compartment.v.total).min(compartment.v.cap * *fill * 0.990_000_01);
                        let slot = if *fluid as usize == DIESEL { 0 } else { 1 };
                        let (amount, insufficient) = take_tile_fuel(&mut stock[slot], requested);
                        short |= insufficient;
                        if amount > 0.0 {
                            compartment.v.vol[*fluid as usize] += amount;
                            compartment.v.total += amount;
                        }
                    }
                    Kind::Tank { v, spawn_fuel: Some((fluid, fill)), .. } => {
                        let requested = v.cap * *fill * 0.990_000_01;
                        let slot = if *fluid as usize == DIESEL { 0 } else { 1 };
                        let (amount, insufficient) = take_tile_fuel(&mut stock[slot], requested);
                        short |= insufficient;
                        if amount > 0.0 {
                            v.vol[*fluid as usize] += amount;
                            v.total += amount;
                        }
                    }
                    _ => {}
                }
            }
            for compartment in compartments.iter_mut().filter(|c| c.body == body) {
                let v = &mut compartment.v;
                if v.total <= 0.0 || v.gas() == 0.0 {
                    let air = v.cap / 60.0;
                    v.vol[super::AIR] = air;
                    v.total = air;
                }
            }
        }
        if let Some(block) = block.as_deref_mut() {
            for compartment in compartments.iter() {
                if let Some(bytes) = block.get_mut(compartment.state..compartment.state + 64) {
                    compartment.v.write(bytes);
                }
            }
        }
        short
    }

    /// Per-body step B before its components (`sub_1403AE9C0`). Every
    /// compartment samples the ambient at its cell centre on ticks divisible
    /// by 16, advances its blend, and relaxes its volume temperature.
    pub fn tick_compartments<W: Surroundings>(&mut self, body: u32, place: Option<(&BodyFrame, &W)>) {
        let Some((frame, world)) = place else { return };
        let look = world.sensing().clock().elapsed & 0xF == 0;
        for compartment in self.compartments.iter_mut().filter(|c| c.body == body) {
            if look {
                let at = frame.point(frame.turn(compartment.centre));
                compartment.around.set(crate::drive::train::ambient(world.sensing(), at));
            }
            compartment.around.step();
            compartment.v.temp = ((compartment.around.current - compartment.v.temp) * 0.000_009_999_999_7) + compartment.v.temp;
            compartment.v.react();
        }
        // Then every class-24 component of the body (its vt+192), each of
        // its three volumes (comp+1432, +1508, +1584; 0x1403AF1E0..
        // 0x1403AF290): the air split and the fuel and oil reaction of
        // `sub_140200120`, before any component ticks.
        for part in self.parts.iter_mut().filter(|p| p.body == body) {
            match &mut part.kind {
                Kind::Tank { v, .. } | Kind::Radiator { v, .. } | Kind::CatalyticConverter { v } | Kind::Desalinator { v } => v.react(),
                Kind::HeatExchanger { primary, secondary, .. }
                | Kind::SlurryFilter { primary, secondary }
                | Kind::CentrifugalSeparator { primary, secondary, .. }
                | Kind::CryoCooler { primary, secondary, .. } => {
                    primary.react();
                    secondary.react();
                }
                Kind::Electrolyser { v, secondary, .. } => {
                    v.react();
                    secondary.react();
                }
                Kind::FuelCell { primary, secondary, tertiary, .. } => {
                    primary.react();
                    secondary.react();
                    tertiary.react();
                }
                _ => {}
            }
        }
    }

    /// The compartment a fuel trade marker of a tile fills or empties
    /// (`sub_1404D1D20` of v1.15.33): the first of those with the largest
    /// capacity (`+76`), over all the bodies. Its body, its place in the
    /// body's list, its capacity and what it holds (`+132`).
    pub fn largest_compartment(&self) -> Option<(u32, u32, f32, f32)> {
        let mut best: Option<(u32, u32, f32, f32)> = None;
        let (mut body, mut nth) = (u32::MAX, 0);
        for c in &self.compartments {
            nth = if c.body == body { nth + 1 } else { 0 };
            body = c.body;
            if best.is_none_or(|b| c.v.cap > b.2) {
                best = Some((body, nth, c.v.cap, c.v.total));
            }
        }
        best
    }

    /// What event 54 does to a compartment (`sub_14064FEA0` of v1.15.33):
    /// the amount added to its total and to the fluid's own, unchecked;
    /// nothing for a compartment there is not or a fluid past the thirteen.
    pub fn trade(&mut self, body: u32, nth: u32, fluid: u32, amount: f32) -> bool {
        let Some(c) = self.compartments.iter_mut().filter(|c| c.body == body).nth(nth as usize) else { return false };
        let Some(held) = c.v.vol.get_mut(fluid as usize) else { return false };
        *held += amount;
        c.v.total += amount;
        self.moved = 1.0;
        true
    }

    /// Class-39 heater step B (v1.15.33 0x140354490): after its local heat
    /// factor has moved, warm the attached compartment toward 40 C. Preserve
    /// the source's f32 subtraction/addition sequence. What slows it down is
    /// how much is in the compartment (Cv+132, before the temperature at
    /// +136), not what fits: a room of air closes a 500th of the way each
    /// tick (measured).
    pub fn heat_compartment(&mut self, index: u32, heat: f32) -> bool {
        let Some(compartment) = self.compartments.get_mut(index as usize) else { return false };
        if !(heat > 0.0) || !(compartment.v.total > 0.0) {
            return false;
        }
        let before = compartment.v.temp;
        let delta = (((40.0 - before) * heat) + before) - before;
        let scale = ((100.0 / compartment.v.total).max(0.001).min(2.0)) * 0.001;
        compartment.v.temp = delta * scale + before;
        compartment.v.temp.to_bits() != before.to_bits()
    }

    /// At load the original samples the ambient temperature once at each
    /// body's world origin, then gives it to all three volumes of every
    /// class-24 component and to any compartment attached to it
    /// (`sub_1403C8E40`, 0x1403C8FCB). The sample itself is the caller's
    /// `sub_1402251E0` result, so every part of one body gets the same f32.
    pub fn initialize_temperature(&mut self, by_body: &[f32], mut block: Option<&mut [u8]>) {
        let mut put = |at: usize, temp: f32| {
            if let Some(bytes) = block.as_deref_mut().and_then(|b| at.checked_add(4).and_then(|from| b.get_mut(from..from + 4))) {
                bytes.copy_from_slice(&temp.to_le_bytes());
            }
        };
        for part in &mut self.parts {
            let Some(&temp) = by_body.get(part.body as usize) else { continue };
            for at in [part.state, part.secondary_state, part.tertiary_state] {
                if at != usize::MAX {
                    put(at, temp);
                }
            }
            match &mut part.kind {
                Kind::Tank { v, .. } | Kind::Radiator { v, .. } | Kind::CatalyticConverter { v } | Kind::Desalinator { v } => v.temp = temp,
                Kind::HeatExchanger { primary, secondary, .. } | Kind::SlurryFilter { primary, secondary } | Kind::CentrifugalSeparator { primary, secondary, .. } | Kind::CryoCooler { primary, secondary, .. } => {
                    primary.temp = temp;
                    secondary.temp = temp;
                }
                Kind::Electrolyser { v, secondary, .. } => {
                    v.temp = temp;
                    secondary.temp = temp;
                }
                Kind::FuelCell { primary, secondary, tertiary, .. } => {
                    primary.temp = temp;
                    secondary.temp = temp;
                    tertiary.temp = temp;
                }
                _ => {}
            }
            if let Some(compartment) = self.compartments.get_mut(part.compartment as usize) {
                compartment.v.temp = temp;
                put(compartment.state, temp);
            }
        }
    }

    /// Writes internal buffers, fluid slots, compartments, and islands
    /// into the vehicle's state.
    pub fn write(&self, block: &mut [u8]) {
        let mut put = |at: usize, v: &Volume| {
            if let Some(record) = block.get_mut(at..at.saturating_add(64)) {
                v.write(record);
            }
        };
        for part in &self.parts {
            match &part.kind {
                Kind::Tank { v, .. } | Kind::Radiator { v, .. } | Kind::CatalyticConverter { v } | Kind::Desalinator { v } => {
                    if part.state != usize::MAX { put(part.state, v); }
                }
                Kind::HeatExchanger { primary, secondary, .. } | Kind::SlurryFilter { primary, secondary } | Kind::CentrifugalSeparator { primary, secondary, .. } | Kind::CryoCooler { primary, secondary, .. } => {
                    if part.state != usize::MAX { put(part.state, primary); }
                    if part.secondary_state != usize::MAX { put(part.secondary_state, secondary); }
                }
                Kind::Electrolyser { v, secondary, .. } => {
                    if part.state != usize::MAX { put(part.state, v); }
                    if part.secondary_state != usize::MAX { put(part.secondary_state, secondary); }
                }
                Kind::FuelCell { primary, secondary, tertiary, .. } => {
                    if part.state != usize::MAX { put(part.state, primary); }
                    if part.secondary_state != usize::MAX { put(part.secondary_state, secondary); }
                    if part.tertiary_state != usize::MAX { put(part.tertiary_state, tertiary); }
                }
                _ => {}
            };
        }
        for c in &self.compartments {
            put(c.state, &c.v);
        }
        for (v, &at) in self.islands.iter().zip(&self.island_state) {
            put(at, v);
        }
        // Manual valve and pump pressed state (`input_interactive`), the
        // byte at `comp+1208` (`input_activate`; a class-25 pump's `is_on`),
        // and a variable valve's opening (`input_rotation`, its first number).
        for part in &self.parts {
            let pressed = match part.kind {
                Kind::Valve { kind: 21, pressed, .. } | Kind::ManualPump { pressed, .. } => Some(pressed),
                _ => None,
            };
            if let (Some(pressed), Some(byte)) = (pressed, block.get_mut(part.interactive)) {
                *byte = u8::from(pressed);
            }
            let set = match part.kind {
                Kind::Valve { activate, .. } | Kind::Port { activate, .. } => Some(activate),
                Kind::Radiator { fan, .. } => Some(fan),
                Kind::Pump { on, .. } => Some(on),
                Kind::Electrolyser { activate, .. } | Kind::CryoCooler { activate, .. } => Some(activate),
                _ => None,
            };
            if let (Some(set), Some(byte)) = (set, block.get_mut(part.activate)) {
                *byte = u8::from(set);
            }
            if let (Kind::Valve { kind: 5, wanted, .. }, Some(field)) = (part.kind, block.get_mut(part.rotation..part.rotation.saturating_add(4))) {
                field.copy_from_slice(&wanted.to_le_bytes());
            }
            if let (Kind::WaterJet { deflectors, .. } | Kind::Nozzle { rotation: deflectors, .. }, Some(field)) = (part.kind, block.get_mut(part.rotation..part.rotation.saturating_add(8))) {
                field[..4].copy_from_slice(&deflectors[0].to_le_bytes());
                field[4..].copy_from_slice(&deflectors[1].to_le_bytes());
            }
        }
        // The original serializes both fluid slots for every class 24
        // component (sub_14071A320, called for fluid_1 and fluid_2),
        // including component kinds whose simulation is not modeled here.
        // editor_connected is already in the layout; the two f32 values
        // are the slot's demand and granted flow (vehicle_state_layout.md 1).
        for part in &self.parts {
            for (slot, at) in part.fluid_slots.iter().take(2).zip(part.slot_state) {
                Self::write_slot_state(block, at, self.slots.get(*slot as usize));
            }
        }
    }

    /// Writes the part of a fluid-slot state record that changes while the
    /// vehicle runs. The original slot is 12 bytes: `editor_connected`, then
    /// `demand` and `flow` (`sub_14071A320`; vehicle_state_layout.md 1).
    /// Keep the first four bytes from the layout.
    pub(crate) fn write_slot_state(state: &mut [u8], at: usize, slot: Option<&Slot>) {
        let (Some(slot), Some(field)) = (slot, state.get_mut(at..at.saturating_add(12))) else { return };
        field[4..8].copy_from_slice(&slot.request.to_le_bytes());
        field[8..12].copy_from_slice(&slot.granted.to_le_bytes());
    }

    /// The other way about.
    pub(crate) fn read_slot_state(state: &[u8], at: usize, slot: Option<&mut Slot>) {
        let (Some(slot), Some(field)) = (slot, state.get(at..at.saturating_add(12))) else { return };
        slot.request = crate::state::f32_at(field, 4);
        slot.granted = crate::state::f32_at(field, 8);
    }

    /// Takes everything [`Fluids::write`] writes from a block of the same
    /// layout.
    pub fn read(&mut self, block: &[u8]) {
        let get = |at: usize, v: &mut Volume| {
            if let Some(record) = block.get(at..at.saturating_add(64)) {
                v.read(record);
            }
        };
        let on = |at: usize| block.get(at).map(|b| *b != 0);
        for part in &mut self.parts {
            match &mut part.kind {
                Kind::Tank { v, .. } | Kind::Radiator { v, .. } | Kind::CatalyticConverter { v } | Kind::Desalinator { v } => get(part.state, v),
                Kind::HeatExchanger { primary, secondary, .. }
                | Kind::SlurryFilter { primary, secondary }
                | Kind::CentrifugalSeparator { primary, secondary, .. }
                | Kind::CryoCooler { primary, secondary, .. }
                | Kind::Electrolyser { v: primary, secondary, .. } => {
                    get(part.state, primary);
                    get(part.secondary_state, secondary);
                }
                Kind::FuelCell { primary, secondary, tertiary, .. } => {
                    get(part.state, primary);
                    get(part.secondary_state, secondary);
                    get(part.tertiary_state, tertiary);
                }
                _ => {}
            }
            if let (Kind::Valve { kind: 21, pressed, .. } | Kind::ManualPump { pressed, .. }, Some(set)) = (&mut part.kind, on(part.interactive)) {
                *pressed = set;
            }
            if let (
                Kind::Valve { activate: is, .. }
                | Kind::Port { activate: is, .. }
                | Kind::Radiator { fan: is, .. }
                | Kind::Pump { on: is, .. }
                | Kind::Electrolyser { activate: is, .. }
                | Kind::CryoCooler { activate: is, .. },
                Some(set),
            ) = (&mut part.kind, on(part.activate))
            {
                *is = set;
            }
            if let Some(field) = block.get(part.rotation..part.rotation.saturating_add(4)) {
                let first = crate::state::f32_at(field, 0);
                match &mut part.kind {
                    Kind::Valve { kind: 5, wanted, .. } => *wanted = first,
                    Kind::WaterJet { deflectors, .. } | Kind::Nozzle { rotation: deflectors, .. } => {
                        *deflectors = [first, crate::state::f32_at(block, part.rotation + 4)];
                    }
                    _ => {}
                }
            }
            for (slot, at) in part.fluid_slots.iter().take(2).zip(part.slot_state) {
                Self::read_slot_state(block, at, self.slots.get_mut(*slot as usize));
            }
        }
        for c in &mut self.compartments {
            get(c.state, &mut c.v);
        }
        for (v, &at) in self.islands.iter_mut().zip(&self.island_state) {
            get(at, v);
        }
    }

    /// Manual valves toggle; the manual pump holds its pressed state.
    /// These are class-24 input_interactive actions consumed by their
    /// respective component ticks (sub_14030B300, sub_140302340).
    pub fn set_pressed(&mut self, body: usize, component: usize, pressed: bool, release_all: bool) -> bool {
        let Some(&index) = self.index.get(&(body as u32, component as u32)) else { return false };
        let damaged = self.parts[index as usize].damaged;
        match &mut self.parts[index as usize].kind {
            Kind::Valve { kind: 21, pressed: was, .. } => {
                // sub_14030B300: each press toggles; release does not.
                // sub_14030B2F0: releasing all hands clears the state.
                let now = if release_all { false } else if pressed { !*was } else { *was };
                if *was != now {
                    *was = now;
                    self.moved = 1.0;
                }
                true
            }
            Kind::ManualPump { pressed: was, .. } => {
                // Type 22 uses held input_interactive in case 0x16.
                // Damaged, it stays as it is until all is let go of
                // (`sub_14035F1C0` of v1.15.33).
                let now = if damaged && !release_all { *was } else { pressed && !release_all };
                if *was != now {
                    *was = now;
                    self.moved = 1.0;
                }
                true
            }
            _ => false,
        }
    }

    /// Whether the fluids need a tick: something moved or was asked for
    /// in the last, or an input can change a pump, valve, or electrolyser.
    pub fn is_due(&self, bools: &[bool], numbers: &[f32]) -> bool {
        self.is_due_with_space_dlc(bools, numbers, false)
    }

    /// Whether class-24 work is due with the server's space-DLC rule.
    pub fn is_due_with_space_dlc(&self, bools: &[bool], numbers: &[f32], space_dlc: bool) -> bool {
        self.is_due_with_power(bools, numbers, space_dlc, None)
    }

    /// Also wake a powered nozzle when its requested angle changes.
    pub fn is_due_with_power(&self, bools: &[bool], numbers: &[f32], space_dlc: bool, power: Option<&Grid>) -> bool {
        if self.is_empty() {
            return false;
        }
        if self.moved > AT_REST || self.asked {
            return true;
        }
        let input = |p: &Part| bools.get(p.inputs[0] as usize).copied().unwrap_or(false);
        self.parts.iter().any(|p| match p.kind {
            Kind::Pump { on, .. } => input(p) || on,
            Kind::ManualPump { pressed, opening, .. } => pressed || !opening.settled(),
            Kind::Electrolyser { v, activate, .. } => input(p) || activate
                || (space_dlc && (v.vol[OXYGEN] > 0.0 || v.vol[HYDROGEN] > 0.0)),
            Kind::Valve { kind: 4, activate, .. } => input(p) != activate,
            Kind::Valve { kind: 5, wanted, .. } => numbers.get(p.inputs[1] as usize).is_some_and(|n| *n != wanted),
            Kind::Port { kind: WHISTLE, activate, .. } => input(p) != activate,
            // Contents still following the temperature around them.
            Kind::Radiator { fan, v, around, slots, .. } => {
                let connected = slots.iter().all(|s| self.slots.get(*s as usize).is_some_and(|s| (s.island as usize) < self.islands.len()));
                input(p) != fan || (connected && (!around.settled() || (around.current - v.temp).abs() > TEMPERATURE_REST))
            }
            Kind::Tank { v, around, .. } => !around.settled() || (around.current - v.temp).abs() > TEMPERATURE_REST,
            Kind::Desalinator { v } => v.vol[super::SEA_WATER] >= DESAL_STEP,
            Kind::SlurryFilter { primary, secondary } => primary.vol[super::SATURATED_SLURRY] >= SLURRY_STEP
                && secondary.vol[super::WATER] >= FILTER_WATER_STEP,
            Kind::CryoCooler { activate, primary, secondary, around, .. } => input(p) || activate
                || !around.settled() || (around.current - primary.temp).abs() > TEMPERATURE_REST
                || (around.current - secondary.temp).abs() > TEMPERATURE_REST,
            Kind::FuelCell { primary, secondary, tertiary, .. } => space_dlc
                && (primary.vol[HYDROGEN] > 0.0 || (primary.vol[OXYGEN] >= 0.000_165
                    && tertiary.vol[HYDROGEN] >= 0.000_330_000_01
                    && secondary.cap - secondary.total >= 0.029_999_999)),
            Kind::CentrifugalSeparator { speed, .. } => speed != 0.0,
            Kind::WaterJet { speed, deflectors, .. } => speed != 0.0
                || [4, 5].iter().enumerate().any(|(i, slot)| numbers.get(p.state_slots[*slot] as usize).is_some_and(|n| *n != deflectors[i])),
            Kind::Nozzle { rotation, has_pitch, pivot_negative, pitch_positive, .. } => {
                let powered = !p.damaged && power.is_some_and(|grid| grid.held_level(p.electric) > 0.0);
                let value = |rank: usize| numbers.get(p.state_slots[rank] as usize).copied().unwrap_or(0.0);
                let target = nozzle_target(
                    if powered { value(3) } else { 0.0 },
                    if powered { value(4) } else { 0.0 },
                    has_pitch, pivot_negative, pitch_positive,
                );
                if has_pitch {
                    !((rotation[0] - target[0]).abs() <= 0.001
                        && (rotation[1] - target[1]).abs() <= 0.001)
                } else {
                    rotation[0].to_bits() != target[0].to_bits()
                        || rotation[1].to_bits() != 0.0f32.to_bits()
                }
            }
            // Hold modes react to body velocity even with unchanged wires.
            Kind::Rcs { .. } => true,
            _ => false,
        })
    }

    /// A connection's fluid: the slot `mine` of these fluids against the
    /// slot `theirs` of `other` (another vehicle's), or of these when
    /// `other` is `None`, as the end that made the connection moves it
    /// (`sub_1402E6C20` 0x1402E6F2B: `sub_1402027B0(mine, partner, 0,
    /// 0.5, both ways, all)`): nothing when either slot has no island.
    /// What it asks makes both vehicles' fluids due for their next tick,
    /// whose solve grants it.
    pub fn exchange(&mut self, mine: u32, other: Option<&mut Fluids>, theirs: u32, opening: f32) -> Volume {
        let island = |f: &Fluids, s: u32| f.slots.get(s as usize).map(|s| s.island).filter(|i| (*i as usize) < f.islands.len());
        let moved = match other {
            None => between(&mut self.slots, &mut self.islands, mine, theirs, 0.0, opening, false, ALL),
            Some(other) => {
                let (Some(ia), Some(ib)) = (island(self, mine), island(other, theirs)) else { return Volume::empty(0.0) };
                let (sa, va) = (&mut self.slots[mine as usize], &mut self.islands[ia as usize]);
                let (sb, vb) = (&mut other.slots[theirs as usize], &mut other.islands[ib as usize]);
                let moved = super::between_volumes(sa, sb, va, vb, 0.0, opening, false, ALL);
                if other.slots[theirs as usize].request.abs() > AT_REST {
                    other.asked = true;
                }
                moved
            }
        };
        if self.slots.get(mine as usize).is_some_and(|s| s.request.abs() > AT_REST) {
            self.asked = true;
        }
        moved
    }

    /// A seat's own volume filled with the oxygen of the network its slot
    /// is on (`sub_1402AE500`), nothing given back.
    pub(crate) fn breathe_in(&mut self, slot: u32, air: &mut Volume) {
        let Some(slot) = self.slots.get_mut(slot as usize) else { return };
        let Some(island) = self.islands.get_mut(slot.island as usize) else { return };
        let moved = super::to_volume(slot, island, air, -10.0, 1.0, true, false, 1 << OXYGEN);
        self.moved += moved.vol[OXYGEN].abs();
    }

    /// Whether a pipe of it ends outside, a port or a water jet.
    pub fn opens_outside(&self) -> bool {
        self.parts.iter().any(|p| matches!(p.kind, Kind::Port { .. } | Kind::WaterJet { .. }))
    }

    /// The liquid a hose lets out at its end (v1.15.33 `sub_14063F630`,
    /// `sub_140254750(slot, outside, 0, 1, one way, all)`): out of the
    /// island of the slot `mine` into `outside`. What went; asked again
    /// next tick as [`Fluids::exchange`] is.
    pub fn let_out(&mut self, mine: u32, outside: &mut Volume) -> Option<Volume> {
        let slot = self.slots.get_mut(mine as usize)?;
        let island = self.islands.get_mut(slot.island as usize)?;
        let went = to_volume(slot, island, outside, 0.0, 1.0, true, false, ALL);
        if slot.request.abs() > AT_REST {
            self.asked = true;
        }
        Some(went)
    }

    /// The compartment a cell of a body is in (v1.15.33 `sub_1403F3700`),
    /// as an index into [`Fluids::compartments`].
    pub fn compartment_at(&self, body: u32, cell: [i32; 3]) -> Option<usize> {
        let of_body = usize::try_from(self.inside.get(body as usize)?.at(cell)?).ok()?;
        Some(self.compartments.iter().position(|c| c.body == body)? + of_body)
    }

    /// The pressure in the island of a slot, 0 without one.
    pub fn pressure(&self, slot: u32) -> f32 {
        self.slots.get(slot as usize).and_then(|s| self.islands.get(s.island as usize)).map_or(0.0, Volume::level)
    }

    /// Whether something here sprays: a nozzle lets its liquid out where
    /// its body is.
    pub fn sprays(&self) -> bool {
        self.nozzles
    }

    /// What the nozzles threw out since it was last taken.
    pub fn take_sprayed(&mut self) -> Vec<Sprayed> {
        std::mem::take(&mut self.sprayed)
    }

    /// Something from outside the parts' ticks changed what is held, by
    /// `amount`: the vehicle's weights are to be worked out again.
    pub(crate) fn stir(&mut self, amount: f32) {
        self.moved += amount;
    }

    /// Whether nothing moved in the last tick.
    pub fn at_rest(&self) -> bool {
        self.moved <= AT_REST && !self.asked
    }

    /// Step A: the islands' grants.
    pub fn begin(&mut self) {
        self.moved = 0.0;
        self.asked = false;
        self.pushes.clear();
        self.sprayed.clear();
        if !self.slots.is_empty() {
            solve(&self.islands, &mut self.slots, &mut self.sums);
        }
    }

    /// A part's tick (class 24 `sub_140302340`, class 25
    /// `sub_14030F810`). Whether one of its outputs changed.
    #[allow(clippy::too_many_arguments)]
    pub fn tick<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], composites: &mut [Composite], power: &mut Grid, torque: &mut crate::drive::torque::Net, place: Option<(&BodyFrame, &W)>) -> bool {
        self.tick_with_rules(index, bools, numbers, composites, power, torque, false, false, place)
    }

    /// The part tick with the server's space-DLC flag (sub_1401931C0).
    #[allow(clippy::too_many_arguments)]
    pub fn tick_with_space_dlc<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], composites: &mut [Composite], power: &mut Grid, torque: &mut crate::drive::torque::Net, space_dlc: bool, place: Option<(&BodyFrame, &W)>) -> bool {
        self.tick_with_rules(index, bools, numbers, composites, power, torque, space_dlc, false, place)
    }

    /// The class-24 tick with the two server flags consumed by RCS:
    /// Space DLC (sub_1401931C0) and infinite fuel (settings+52).
    #[allow(clippy::too_many_arguments)]
    pub fn tick_with_rules<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], composites: &mut [Composite], power: &mut Grid, torque: &mut crate::drive::torque::Net, space_dlc: bool, infinite_fuel: bool, place: Option<(&BodyFrame, &W)>) -> bool {
        let Some(part) = self.parts.get_mut(index as usize) else { return false };
        let (slots, islands, compartments, pushes) = (&mut self.slots, &mut self.islands, &mut self.compartments, &mut self.pushes);
        // Where it is in the world (its origin voxel, `comp+24`) and the
        // water there.
        let here = place.map(|(frame, world)| {
            let p = frame.point(frame.turn(part.at));
            (p, world.water(p[0], p[2]))
        });
        let input = bools.get(part.inputs[0] as usize).copied().unwrap_or(false);
        // The outside a port opens into (`sub_140227060`): the sea below its
        // surface at the sea's temperature (`sub_1401D7FA0`, 0x140227172),
        // the air above at the air's (`sub_1401D8090(.., 1)`, 0x140227236),
        // with the radiation there (`sub_140224B00`, 0x1402272E6).
        let outside_here = || match (here, place) {
            (Some((at, water)), Some((_, world))) => outside_at(world.sensing(), at, water),
            _ => outside(0.0, f64::NEG_INFINITY, 20.0, 20.0, 0.0),
        };
        // The temperature around a tank or radiator when it is looked at
        // (`sub_140224EA0(.., 1, comp+1200)`): its compartment's (`C+116`,
        // 0x140224F0D), or the weather's at its place; looked at when the
        // world's clock is a multiple of 16.
        let looked = match (here, place) {
            (Some((at, _)), Some((_, world))) if world.sensing().clock().elapsed % LOOK_PERIOD == 0 => Some(match compartments.get(part.compartment as usize) {
                Some(c) => world.sensing().ambient(at, Some((part.compartment, c.v.temp))),
                None => crate::drive::train::ambient(world.sensing(), at),
            }),
            _ => None,
        };
        // How fast the air or water goes past it (`sub_1400ECED0` less the
        // wind at its body, `a10`).
        let through = place.map(|(frame, world)| {
            let (moving, wind) = (frame.velocity_at(frame.turn(part.at)), frame.wind(world.sensing()));
            [moving[0] - wind[0], moving[1] - wind[1], moving[2] - wind[2]]
        });
        let mut changed = false;
        let mut flow = 0.0f32;
        let moved = |rec: &Volume| rec.vol.iter().fold(0.0f32, |s, v| s + v.abs());
        match &mut part.kind {
            Kind::Tank { v, slots: [s0, s1], around, .. } => {
                // Each slot that is in an island (0x1403062D1, 0x14030632F).
                for s in [*s0, *s1] {
                    let Some(slot) = slots.get_mut(s as usize) else { continue };
                    if let Some(island) = islands.get_mut(slot.island as usize) {
                        flow += moved(&to_volume(slot, island, v, 0.0, 1.0, false, false, ALL));
                    }
                }
                // Written every tick (0x14030637B..0x1403063AE).
                changed |= set(numbers, part.outputs[0], 10.0 * v.total);
                changed |= set(numbers, part.outputs[1], v.level());
                // The contents follow the temperature around them
                // (0x14030645A..0x1403064DF).
                if let Some(t) = looked {
                    around.set(t);
                }
                around.step();
                v.temp = lerp(v.temp, around.current, TANK_DRIFT);
            }
            Kind::Radiator { v, slots: [s0, s1], fan, around, electric } => {
                // The fan (`comp+1208`): off, then its input while there is
                // power (0x1403064ED..0x140306518); on, it draws 0.001 and
                // cools by twice the power left (0x140306533..0x140306559).
                *fan = false;
                if power.level(*electric) > 0.0 {
                    *fan = input;
                }
                let mut cooling = 0.0f32;
                if *fan {
                    power.consume(*electric, FAN_DRAW);
                    cooling = power.level(*electric) * FAN_MOST;
                }
                // Outside a compartment the air going past cools it as well,
                // the larger of the two (0x140306579..0x1403065D3).
                if part.compartment as usize >= compartments.len() {
                    if let Some(t) = through {
                        cooling = cooling.max(((t[0] * t[0] + t[1] * t[1]) + t[2] * t[2]).sqrt() / AIR_SPEED);
                    }
                }
                let factor = super::bounded(cooling, 0.0, FAN_MOST) + 1.0;
                // Only with both slots in islands (0x140306618).
                if in_island(slots, islands.len(), *s0) && in_island(slots, islands.len(), *s1) {
                    for s in [*s0, *s1] {
                        let Some(slot) = slots.get_mut(s as usize) else { continue };
                        if let Some(island) = islands.get_mut(slot.island as usize) {
                            flow += moved(&to_volume(slot, island, v, 0.0, 1.0, false, false, ALL));
                        }
                    }
                    if let Some(t) = looked {
                        around.set(t);
                    }
                    around.step();
                    v.temp = lerp(v.temp, around.current, factor * RADIATOR_DRIFT);
                }
                // `sub_140302340`, case 9, writes comp+1500 through
                // LABEL_434 even when no fluid transfer ran.
                changed |= set(numbers, part.outputs[0], v.temp);
            }
            Kind::Electrolyser { v, activate, electric, .. } => {
                // Case 0x1F first resets input_activate and copies Enable
                // only when its electric slot has a positive level.
                *activate = false;
                if power.level(*electric) > 0.0 {
                    *activate = input;
                }
                if space_dlc {
                    if *activate {
                        if let Some(compartment) = compartments.get_mut(part.compartment as usize) {
                            if compartment.v.vol[WATER] >= 0.03 && v.level() < 10.0 {
                                let supplied = power.consume(*electric, 2.0);
                                if supplied > 0.0 {
                                    compartment.v.vol[WATER] -= supplied * 0.029999999;
                                    v.vol[OXYGEN] += (supplied * 0.029_999_999 * 0.33000001) / 60.0;
                                    v.vol[HYDROGEN] += (supplied * 0.029_999_999 * 0.66000003) / 60.0;
                                    v.recount();
                                }
                            }
                        }
                    }
                    // Slot 0 is Oxygen Out (mask 10); slot 1 is Hydrogen
                    // Out (mask 12), both one-way from the internal volume.
                    for (slot_index, fluid) in [(part.fluid_slots[0], OXYGEN), (part.fluid_slots[1], HYDROGEN)] {
                        if in_island(slots, islands.len(), slot_index) {
                            let at = slot_index as usize;
                            let island_index = slots[at].island as usize;
                            flow += moved(&to_volume(&mut slots[at], &mut islands[island_index], v, 0.0, 1.0, false, true, 1 << fluid));
                        }
                    }
                }
            }
            Kind::CryoCooler { primary, secondary, activate, electric, around } => {
                // sub_140302340 case 0x21: exchange a side only when both
                // of that side's ports are joined.
                let [a_in, a_out, b_in, b_out] = part.fluid_slots;
                if in_island(slots, islands.len(), a_in) && in_island(slots, islands.len(), a_out) {
                    for slot_index in [a_in, a_out] {
                        let at = slot_index as usize;
                        let island_index = slots[at].island as usize;
                        flow += moved(&to_volume(&mut slots[at], &mut islands[island_index], primary, 0.0, 1.0, false, false, ALL));
                    }
                }
                if in_island(slots, islands.len(), b_in) && in_island(slots, islands.len(), b_out) {
                    let at = b_in as usize;
                    let island_index = slots[at].island as usize;
                    flow += moved(&to_volume(&mut slots[at], &mut islands[island_index], secondary, 0.0, 1.0, false, false, ALL));
                    let at = b_out as usize;
                    let island_index = slots[at].island as usize;
                    flow += moved(&to_volume(&mut slots[at], &mut islands[island_index], secondary, 0.0, secondary.total * 0.5, false, false, ALL));
                }
                *activate = false;
                if power.level(*electric) > 0.0 {
                    *activate = input;
                }
                if *activate && power.consume(*electric, 0.001) > 0.1 {
                    let a_liquid = primary.liquid();
                    let b_liquid = secondary.liquid();
                    let sum = b_liquid + a_liquid;
                    if sum > 0.001 {
                        primary.temp -= (b_liquid * 0.029_999_999) / sum;
                        secondary.temp += (a_liquid * 0.029_999_999) / sum;
                    }
                }
                if let Some(t) = looked {
                    around.set(t);
                }
                around.step();
                primary.temp = lerp(primary.temp, around.current, 0.001);
                secondary.temp = lerp(secondary.temp, around.current, 0.001);
                changed |= set(numbers, part.outputs[0], primary.temp);
                changed |= set(numbers, part.outputs[1], secondary.temp);
            }
            Kind::FuelCell { primary, secondary, tertiary, electric } => {
                // sub_140302340 case 0x22 is wholly gated by space DLC.
                if space_dlc {
                    // Move every residual H2 unit out of the first volume
                    // before the fluid ports or reaction run.
                    let residual = primary.vol[HYDROGEN];
                    if residual > 0.0 {
                        tertiary.vol[HYDROGEN] += residual;
                        primary.vol[HYDROGEN] = 0.0;
                        primary.recount();
                        tertiary.recount();
                    }
                    // The paired O2/H2 intakes run only when BOTH ports
                    // belong to fluid islands.
                    let [oxygen_in, hydrogen_in, water_out, _] = part.fluid_slots;
                    if in_island(slots, islands.len(), oxygen_in) && in_island(slots, islands.len(), hydrogen_in) {
                        let at = oxygen_in as usize;
                        let island_index = slots[at].island as usize;
                        flow += moved(&to_volume(&mut slots[at], &mut islands[island_index], primary, 0.0, 1.0, true, false, 1 << OXYGEN));
                        let at = hydrogen_in as usize;
                        let island_index = slots[at].island as usize;
                        flow += moved(&to_volume(&mut slots[at], &mut islands[island_index], tertiary, 0.0, 1.0, true, false, 1 << HYDROGEN));
                    }
                    if !part.damaged {
                        let oxygen = primary.vol[OXYGEN];
                        let hydrogen = tertiary.vol[HYDROGEN];
                        if oxygen >= 0.000_165
                            && hydrogen >= 0.000_330_000_01
                            && secondary.cap - secondary.total >= 0.029_999_999
                        {
                            primary.vol[OXYGEN] = oxygen - 0.000_165;
                            primary.recount();
                            tertiary.vol[HYDROGEN] = hydrogen - 0.000_330_000_01;
                            tertiary.recount();
                            secondary.vol[WATER] += 0.029_999_999;
                            secondary.recount();
                            power.add(*electric, 1.0);
                        }
                    }
                    if in_island(slots, islands.len(), water_out) {
                        let at = water_out as usize;
                        let island_index = slots[at].island as usize;
                        flow += moved(&to_volume(&mut slots[at], &mut islands[island_index], secondary, 0.0, 1.0, false, true, 1 << WATER));
                    }
                }
            }
            Kind::HeatExchanger { primary, secondary, kind, around } => {
                let [s0, s1, s2, s3] = part.fluid_slots;
                if in_island(slots, islands.len(), s0) && in_island(slots, islands.len(), s1) {
                    for slot_index in [s0, s1] {
                        let at = slot_index as usize;
                        let island_index = slots[at].island as usize;
                        let rec = to_volume(&mut slots[at], &mut islands[island_index], primary, 0.0, 1.0, false, false, ALL);
                        flow += moved(&rec);
                    }
                }
                if in_island(slots, islands.len(), s2) && in_island(slots, islands.len(), s3) {
                    let at = s2 as usize;
                    let island_index = slots[at].island as usize;
                    let rec = to_volume(&mut slots[at], &mut islands[island_index], secondary, 0.0, 1.0, false, false, ALL);
                    flow += moved(&rec);
                    let at = s3 as usize;
                    let island_index = slots[at].island as usize;
                    let rec = to_volume(&mut slots[at], &mut islands[island_index], secondary, 0.0, secondary.total * 0.5, false, false, ALL);
                    flow += moved(&rec);
                }
                let (primary_amount, secondary_amount) = match *kind {
                    16 => (primary.liquid(), secondary.liquid()),
                    17 => (primary.gas(), secondary.gas()),
                    18 => (primary.gas(), secondary.liquid()),
                    _ => unreachable!(),
                };
                let sum = secondary_amount + primary_amount;
                if sum > 0.001 {
                    let (old_primary, old_secondary) = (primary.temp, secondary.temp);
                    primary.temp = lerp(old_primary, old_secondary, (secondary_amount * 0.03) / sum);
                    secondary.temp = lerp(old_secondary, old_primary, (primary_amount * 0.03) / sum);
                }
                if let Some(t) = looked {
                    around.set(t);
                }
                around.step();
                primary.temp = lerp(primary.temp, around.current, 0.001);
                secondary.temp = lerp(secondary.temp, around.current, 0.001);
                changed |= set(numbers, part.outputs[0], primary.temp);
                changed |= set(numbers, part.outputs[1], secondary.temp);
            }
            Kind::CatalyticConverter { v } => {
                // Source tick: slot 0 admits fluid into contained_volume;
                // consume 3% of its CO2, then slot 1 releases from it.
                let first = part.fluid_slots[0] as usize;
                if let Some(island_index) = slots.get(first).map(|slot| slot.island as usize).filter(|i| *i < islands.len()) {
                    let slot = &mut slots[first];
                    flow += moved(&to_volume(slot, &mut islands[island_index], v, 0.0, 1.0, true, false, ALL));
                }
                v.vol[CO2] = v.vol[CO2] - v.vol[CO2] * 0.03;
                let second = part.fluid_slots[1] as usize;
                if let Some(island_index) = slots.get(second).map(|slot| slot.island as usize).filter(|i| *i < islands.len()) {
                    let slot = &mut slots[second];
                    flow += moved(&to_volume(slot, &mut islands[island_index], v, 0.0, 1.0, false, true, ALL));
                }
            }
            Kind::Desalinator { v } => {
                // sub_140302340 case 0x18: intake, conversion, filtered output.
                let first = part.fluid_slots[0] as usize;
                if let Some(island_index) = slots.get(first).map(|slot| slot.island as usize).filter(|i| *i < islands.len()) {
                    let slot = &mut slots[first];
                    flow += moved(&to_volume(slot, &mut islands[island_index], v, 0.0, 1.0, true, false, ALL));
                }
                let seawater = v.vol[super::SEA_WATER];
                if seawater >= DESAL_STEP {
                    v.vol[super::WATER] += DESAL_STEP;
                    v.vol[super::SEA_WATER] = seawater - DESAL_STEP;
                    v.recount();
                }
                let second = part.fluid_slots[1] as usize;
                if let Some(island_index) = slots.get(second).map(|slot| slot.island as usize).filter(|i| *i < islands.len()) {
                    let slot = &mut slots[second];
                    flow += moved(&to_volume(slot, &mut islands[island_index], v, 0.0, 1.0, false, true, 1 << super::WATER));
                }
            }
            Kind::CentrifugalSeparator { primary, secondary, speed } => {
                // sub_140302340 case 0x1C. The original uses signed RPS
                // here: reverse rotation yields a zero separation factor.
                *speed *= 0.990_000_01;
                if let Some(slot) = torque.slots.get_mut(part.torque_slot as usize) {
                    if slot.joined() {
                        *speed = slot.exchange(150.0, *speed);
                    }
                }
                let [inlet, outlet, dense_outlet, _] = part.fluid_slots;
                if let Some(slot) = slots.get_mut(inlet as usize) {
                    if let Some(island) = islands.get_mut(slot.island as usize) {
                        flow += moved(&to_volume(slot, island, primary, 0.0, 1.0, true, false, ALL));
                    }
                }

                if in_island(slots, islands.len(), outlet) && in_island(slots, islands.len(), dense_outlet) {
                    // The source counts positive species and updates its
                    // chosen index/rank in this exact order. A later fluid
                    // can replace an earlier one at equal rank.
                    let mut present = if primary.vol[0] > 0.0 { 1 } else { 0 };
                    let mut rank = if primary.vol[0] > 0.0 { 3 } else { 0 };
                    let mut dense = 0usize;
                    if primary.vol[1] > 0.0 {
                        present += 1;
                        if rank <= 2 { dense = 1; rank = 2; }
                    }
                    if primary.vol[2] > 0.0 {
                        present += 1;
                        if rank <= 2 { dense = 2; rank = 2; }
                    }
                    if primary.vol[3] > 0.0 {
                        present += 1;
                        if rank == 0 { dense = 3; rank = 0; }
                    }
                    if primary.vol[4] > 0.0 {
                        present += 1;
                        if rank == 0 { dense = 4; rank = 0; }
                    }
                    if primary.vol[5] > 0.0 {
                        present += 1;
                        if rank <= 2 { dense = 5; rank = 2; }
                    }
                    if primary.vol[6] > 0.0 {
                        present += 1;
                        dense = 6;
                        rank = 3;
                    }
                    if primary.vol[7] > 0.0 {
                        present += 1;
                        if rank == 0 { dense = 7; rank = 0; }
                    }
                    if primary.vol[8] > 0.0 {
                        present += 1;
                        dense = 8;
                        rank = 4;
                    }
                    if primary.vol[9] > 0.0 {
                        present += 1;
                        dense = 9;
                        rank = 5;
                    }
                    if primary.vol[10] > 0.0 {
                        present += 1;
                        if rank == 0 { dense = 10; rank = 0; }
                    }
                    if primary.vol[11] > 0.0 {
                        present += 1;
                        if rank == 0 { dense = 11; rank = 0; }
                    }
                    if primary.vol[12] > 0.0 {
                        present += 1;
                        if rank == 0 { dense = 12; }
                    }
                    if present > 1 {
                        let factor = super::bounded(*speed / 25.0, 0.0, 1.0);
                        let amount = primary.vol[dense] * factor;
                        primary.vol[dense] -= amount;
                        secondary.vol[dense] = amount + secondary.vol[dense];
                        secondary.recount();
                        primary.recount();
                    }
                    let at = outlet as usize;
                    let island_index = slots[at].island as usize;
                    flow += moved(&to_volume(&mut slots[at], &mut islands[island_index], primary, 0.0, 1.0, false, true, ALL));
                    let at = dense_outlet as usize;
                    let island_index = slots[at].island as usize;
                    flow += moved(&to_volume(&mut slots[at], &mut islands[island_index], secondary, 0.0, 1.0, false, true, ALL));
                } else if let Some(slot) = slots.get_mut(outlet as usize) {
                    if let Some(island) = islands.get_mut(slot.island as usize) {
                        flow += moved(&to_volume(slot, island, primary, 0.0, 1.0, false, true, ALL));
                    }
                }
            }
            Kind::SlurryFilter { primary, secondary } => {
                // sub_140302340 case 0x19, in this order: two water ports
                // exchange with the secondary buffer; the slurry intake
                // fills the primary buffer only; then the conversion runs;
                // finally the outlet releases everything except saturated
                // slurry. sub_1402005E0 only clears the temporary move
                // record between port calls.
                let [water_in, water_out, slurry_in, slurry_out] = part.fluid_slots;
                for index in [water_in, water_out] {
                    if let Some(slot) = slots.get_mut(index as usize) {
                        if let Some(island) = islands.get_mut(slot.island as usize) {
                            flow += moved(&to_volume(slot, island, secondary, 0.0, 1.0, false, false, ALL));
                        }
                    }
                }
                if let Some(slot) = slots.get_mut(slurry_in as usize) {
                    if let Some(island) = islands.get_mut(slot.island as usize) {
                        flow += moved(&to_volume(slot, island, primary, 0.0, 1.0, true, false, ALL));
                    }
                }
                let saturated = primary.vol[super::SATURATED_SLURRY];
                if saturated >= SLURRY_STEP {
                    let water = secondary.vol[super::WATER];
                    if water >= FILTER_WATER_STEP {
                        primary.vol[super::SLURRY] += SLURRY_STEP;
                        primary.vol[super::SATURATED_SLURRY] = saturated - SLURRY_STEP;
                        secondary.vol[super::WATER] = water - FILTER_WATER_STEP;
                        secondary.recount();
                        primary.recount();
                    }
                }
                if let Some(slot) = slots.get_mut(slurry_out as usize) {
                    if let Some(island) = islands.get_mut(slot.island as usize) {
                        flow += moved(&to_volume(slot, island, primary, 0.0, 1.0, false, true, ALL & !(1 << super::SATURATED_SLURRY)));
                    }
                }
            }
            Kind::DistillationTray { slot } => {
                // sub_140302340 case 0x1A: a joined slot and a compartment
                // are required. Without a body transform there is no valid
                // height-derived mask, so leave the slot untouched.
                if let (Some((frame, _)), Some(compartment), Some(slot)) =
                    (place, compartments.get_mut(part.compartment as usize), slots.get_mut(*slot as usize))
                {
                    if let Some(island) = islands.get_mut(slot.island as usize) {
                        let floor = compartment_min_y(frame, compartment.low, compartment.high);
                        // sub_1400CD1A0 uses x*M01 + y*M11 + z*M21 + Ty.
                        let at = part.at;
                        let y = (f64::from(at[0]) * f64::from(frame.axes[0][1])
                            + f64::from(at[1]) * f64::from(frame.axes[1][1])
                            + f64::from(at[2]) * f64::from(frame.axes[2][1])
                            + frame.centre[1]) as f32;
                        let above = y - floor;
                        let fluid = if above <= 1.9 { 5 } else if above <= 7.900_000_1 { 1 } else { 2 };
                        let mask = 1 << fluid;
                        flow += moved(&to_volume(slot, island, &mut compartment.v, 1.0, 0.2, false, true, mask));
                    }
                }
            }
            Kind::Port { slot, kind, activate } => {
                // Nothing without an island (0x140302747).
                if let Some(slot) = slots.get_mut(*slot as usize) {
                    if let Some(island) = islands.get_mut(slot.island as usize) {
                        let compartment = compartments.get_mut(part.compartment as usize);
                        // A scoop (15) outside a compartment pushes by the
                        // speed along its axis (0x1403029AB..0x140302A5F).
                        let mut head = 0.0f32;
                        if *kind == SCOOP && compartment.is_none() {
                            if let (Some((frame, _)), Some(t)) = (place, through) {
                                let axis = frame.turn(part.facing);
                                head = (((axis[0] * t[0] + axis[1] * t[1]) + axis[2] * t[2]) * 0.1) * part.voxels + 0.0;
                            }
                        }
                        let head = super::bounded(head, -10.0, 10.0);
                        // A whistle keeps its input as `comp+1208` and blows
                        // while it is set, 0.2 open, nothing back
                        // (0x140302A80..0x140302AB9). A port in a
                        // volcano's smoke is nearly shut
                        // (`sub_14027A370`, `sub_140276580`).
                        if *kind == WHISTLE {
                            *activate = input;
                        }
                        if *kind != WHISTLE || *activate {
                            let (opening, no_back) = if *kind == WHISTLE {
                                (0.2, true)
                            } else {
                                let smoke = match (here, place) {
                                    (Some((at, water)), Some((_, world))) if compartment.is_none() && !(water > at[1]) => world.sensing().smoke(at),
                                    _ => 0.0,
                                };
                                ((1.0 - smoke).max(0.01), false)
                            };
                            let rec = match compartment {
                                Some(c) => to_volume(slot, island, &mut c.v, head, opening, no_back, false, ALL),
                                None => {
                                    let rec = to_volume(slot, island, &mut outside_here(), head, opening, no_back, false, ALL);
                                    if let (Some((at, _)), Some((_, world))) = (here, place) {
                                        spill(world.sensing(), at, &rec);
                                    }
                                    rec
                                }
                            };
                            flow += moved(&rec);
                        }
                    }
                }
            }
            Kind::Nozzle { slot, rotation, has_pitch, pivot_negative, pitch_positive, mouth, barrel } => {
                // sub_140302340 case 2: first read both axes only with
                // power and no damage. The second numeric node selects
                // the -1..1 two-axis mount; the single-axis mount takes
                // only input_pivot in 0..1 and always zeros the second
                // state value. A change beyond 0.001 draws 0.001 power
                // once, then both state values latch regardless of draw.
                let (mut pivot, mut pitch) = (0.0f32, 0.0f32);
                if !part.damaged && power.held_level(part.electric) > 0.0 {
                    pivot = numbers.get(part.state_slots[3] as usize).copied().unwrap_or(0.0);
                    pitch = numbers.get(part.state_slots[4] as usize).copied().unwrap_or(0.0);
                }
                let target = nozzle_target(pivot, pitch, *has_pitch, *pivot_negative, *pitch_positive);
                let set_rotation = if *has_pitch {
                    // Both axes inside the deadband jump directly to the
                    // fluid path, preserving the previous two floats.
                    !((rotation[0] - target[0]).abs() <= 0.001
                        && (rotation[1] - target[1]).abs() <= 0.001)
                } else {
                    // The single-axis branch always writes x and clears y,
                    // drawing only when x crosses its deadband.
                    if (rotation[0] - target[0]).abs() > 0.001 {
                        power.consume(part.electric, 0.001);
                    }
                    true
                };
                if set_rotation {
                    if *has_pitch {
                        power.consume(part.electric, 0.001);
                    }
                    changed |= rotation[0].to_bits() != target[0].to_bits()
                        || rotation[1].to_bits() != target[1].to_bits();
                    *rotation = target;
                }
                if let Some(slot) = slots.get_mut(*slot as usize) {
                    if let Some(island) = islands.get_mut(slot.island as usize) {
                        let rec = match compartments.get_mut(part.compartment as usize) {
                            Some(c) => to_volume(slot, island, &mut c.v, 0.0, 1.0, true, false, ALL),
                            None => {
                                // LABEL_174: sample the world at origin +
                                // component rotation * (0, 0.5, 0), with
                                // the body's COM removed first. A body
                                // without a computable COM has no inferred
                                // world sampling point.
                                let outside = match (place, *mouth) {
                                    (Some((frame, world)), Some(mouth)) => {
                                        let at = frame.point(frame.turn(mouth));
                                        Some(outside_at(world.sensing(), at, world.water(at[0], at[2])))
                                    }
                                    (None, _) => Some(outside_here()),
                                    _ => None,
                                };
                                if let Some(mut outside) = outside {
                                    to_volume(slot, island, &mut outside, 0.0, 1.0, true, false, ALL)
                                } else {
                                    Volume::default()
                                }
                            }
                        };
                        flow += moved(&rec);
                        // The spray (v1.15.33 `sub_1403561D0`, case 2): any
                        // liquid that left is thrown out of the mouth.
                        if let (Some((frame, _)), Some(barrel)) = (place, barrel.as_ref()) {
                            let liquid = if rec.total > 0.0 { rec.liquid() } else { 0.0 };
                            self.sprayed.extend(barrel.spray(part.body, part.component, frame, *rotation, *has_pitch, liquid));
                        }
                    }
                }
            }
            Kind::Rcs { thrust, threshold, nozzle, centre } => {
                // sub_140302340 case 0x1D, from 0x14030393E.
                // The source uses the body COM for the moment arm and reads
                // channels 0..17 of comp+872, in that order.
                if let Some(centre) = *centre {
                    let bits = composites.get(part.state_slots[6] as usize).map_or(0, |c| c.bools);
                    let bit = |n: usize| bits & (1u32 << n) != 0;
                    let axis = |n: usize| f32::from(bit(n) as u8) - f32::from(bit(n + 1) as u8);
                    let mut translation = [axis(6), axis(8), axis(10)];
                    let mut rotation = [axis(12), axis(14), axis(16)];
                    if let Some((frame, _)) = place {
                        let local = |v| frame.axes.map(|axis| dot(axis, v));
                        if bit(4) {
                            // obj+152 is velocity at its centre of mass, not
                            // at the vehicle grid origin supplied in frame.
                            let velocity = local(frame.velocity_at(frame.turn(centre)));
                            if dot(velocity, velocity) > *threshold * *threshold {
                                translation = crate::drive::sub(translation, velocity);
                            }
                        }
                        if bit(5) {
                            let spin = local(frame.spin);
                            let half = *threshold * 0.5;
                            if dot(spin, spin) > half * half {
                                rotation = crate::drive::sub(rotation, spin);
                            }
                        }
                    }
                    let arm = crate::drive::sub(part.at, centre);
                    let mut sum = [0.0; 3];
                    for i in 0..4 {
                        if part.damaged || bit(i) || dot(nozzle[i], translation) > 0.0
                            || dot(cross(arm, nozzle[i]), rotation) > 0.0
                        {
                            sum = add(sum, nozzle[i]);
                        }
                    }
                    if dot(sum, sum) > 0.0 {
                        // v516 is a fresh fluid volume whose capacity (+8)
                        // is thrust*0.01; v522 records what moved. The gas
                        // draw precedes the Space DLC gate in the original.
                        let demand = *thrust * 0.009_999_999_8;
                        let mut sink = Volume::empty(demand);
                        let head = here.map_or(0.0, |(at, water)| {
                            if water > at[1] {
                                let depth = ((water - at[1]) as f32).max(0.0);
                                29.0 / (-1.0 - depth * 0.001) + 30.0
                            } else {
                                0.0
                            }
                        });
                        let mut fraction = 0.0;
                        if let Some(slot) = slots.get_mut(part.fluid_slots[0] as usize) {
                            if let Some(island) = islands.get_mut(slot.island as usize) {
                                let rec = to_volume(slot, island, &mut sink, head, 1.0, true, false, ALL);
                                flow += moved(&rec);
                                fraction = super::bounded((rec.gas() * 16.0) / demand, 0.0, 1.0);
                            }
                        }
                        if space_dlc && (fraction > 0.2 || infinite_fuel) {
                            let strength = if infinite_fuel { *thrust } else { fraction * *thrust };
                            if let Some((frame, _)) = place {
                                let force = limited(scale(frame.turn(sum), RCS_FORCE * strength), 100.0, frame.mass);
                                if dot(force, force) > 0.0 {
                                    pushes.push((part.body, Push {
                                        force,
                                        at: frame.point(frame.turn(part.at)),
                                        wake: Wake::OnChange,
                                    }));
                                }
                            }
                        }
                    }
                }
            }
            Kind::WaterJet { speed, deflectors, intake, mount } => {
                // Type 11 case 0xB damps comp+1720, then exchanges RPS
                // through the torque slot at comp+768 (sub_140203600,
                // weight 50).
                *speed *= 0.990_000_01;
                if let Some(slot) = torque.slots.get_mut(part.torque_slot as usize) {
                    if slot.joined() {
                        *speed = slot.exchange(50.0, *speed);
                    }
                }
                // With a fluid island and outside the body compartment, the
                // intake uses head=-10*opening, where opening is absolute
                // RPS / 20 clamped to [0, 1] (sub_140302340 ->
                // sub_1402015F0).
                if part.compartment == NONE {
                    let opening = (speed.abs() / 20.0).clamp(0.0, 1.0);
                    if let Some(slot) = slots.get_mut(part.fluid_slots[0] as usize) {
                        if let Some(island) = islands.get_mut(slot.island as usize) {
                            // The outside volume is sampled at def+3604
                            // transformed through comp+48/comp+24 and the
                            // body's COM, not at the component origin.
                            let outside = match (place, *intake) {
                                (Some((frame, world)), Some(intake)) => {
                                    let at = waterjet_world_point(frame, intake);
                                    Some(outside_at(world.sensing(), at, world.water(at[0], at[2])))
                                }
                                (None, _) => Some(outside_here()),
                                _ => None,
                            };
                            let rec = if let Some(mut outside) = outside {
                                let rec = to_volume(slot, island, &mut outside, -10.0 * opening, opening, false, false, ALL);
                                if let (Some((frame, world)), Some(intake)) = (place, *intake) {
                                    spill(world.sensing(), waterjet_world_point(frame, intake), &rec);
                                }
                                rec
                            } else {
                                Volume::default()
                            };
                            flow += moved(&rec);
                            // v521 is the scratch move record's fluid 6,
                            // sea water: the load and thrust are zero
                            // without real water at the intake.
                            let water = super::bounded(rec.vol[super::SEA_WATER] / 0.002_000_000_1, 0.0, 1.0);
                            let mut thrust = 0.0;
                            if *speed > 0.0 {
                                thrust = super::bounded((speed.abs() * 0.045_000_002) * water, 0.0, 6.0);
                            }
                            *speed -= thrust * 2.0;
                            // The trim is a local clamped input. When at
                            // least 10% of 0.001 electric draw is supplied,
                            // the two deflector angles latch their number
                            // inputs into comp+1312 and comp+1316.
                            let trim = super::bounded(numbers.get(part.state_slots[3] as usize).copied().unwrap_or(0.0), -1.0, 1.0);
                            if power.consume(part.electric, 0.001) > 0.1 {
                                for (i, slot) in [4, 5].iter().enumerate() {
                                    let asked = numbers.get(part.state_slots[*slot] as usize).copied().unwrap_or(0.0);
                                    deflectors[i] = super::bounded(asked, 0.0, 1.0);
                                }
                            }
                            // sub_140302340 case 0xB creates three
                            // set_impulse_threshold events under the host
                            // physics gate, even when the resulting force
                            // is zero. Each acts at the same transformed
                            // dynamic_body_position point.
                            if let (Some((frame, _)), Some(intake), Some(mount)) = (place, *intake, *mount) {
                                let at = frame.point(waterjet_body_turn(frame, intake));
                                let signs = mount.signs();
                                let directions = [
                                    [0.0, 1.0, trim * 0.5],
                                    [-0.800_000_01, -0.400_000_01, 0.0],
                                    [0.800_000_01, -0.400_000_01, 0.0],
                                ];
                                let weights = [
                                    ((1.0 - deflectors[1]) + (1.0 - deflectors[0])) * 0.5,
                                    deflectors[0] * 0.5,
                                    deflectors[1] * 0.5,
                                ];
                                let strength = thrust * -180_000.0;
                                for (local, weight) in directions.into_iter().zip(weights) {
                                    let mirrored = [0, 1, 2].map(|i| signs[i] * local[i]);
                                    let body = waterjet_component_turn(&mount, mirrored);
                                    let world = waterjet_body_turn(frame, body);
                                    let force = world.map(|v| (strength * v) * weight);
                                    let force = waterjet_limited(force, frame.mass);
                                    pushes.push((part.body, Push { force, at, wake: Wake::OnChange }));
                                }
                            }
                        }
                    }
                }
            }
            Kind::ImpellerPump { a, b, pressure } => {
                // sub_140302340 case 0xE: local RPS starts at zero and
                // the torque slot exchanges weight=pump_pressure*0.1.
                // Absolute RPS drives head=abs(RPS)*4*pump_pressure;
                // the transfer permits flow in both directions.
                let mut speed = 0.0;
                if let Some(slot) = torque.slots.get_mut(part.torque_slot as usize) {
                    if slot.joined() {
                        speed = slot.exchange(*pressure * 0.1, 0.0);
                    }
                }
                let rec = between(slots, islands, *a, *b, (speed.abs() * 4.0) * *pressure, 1.0, false, ALL);
                flow += moved(&rec);
                // LABEL_207 writes output_measure=0 and the second number
                // output as the first slot's flow times 60.
                // sub_1401FF110(comp+552, 0) writes comp+576: the same, only output.
                changed |= set(numbers, part.outputs[0], slots.get(*a as usize).map_or(0.0, |slot| slot.flow) * 60.0);
            }
            Kind::ManualPump { a, b, pressure, pressed, opening } => {
                // sub_140302340 case 0x16 clears input_interactive on damage,
                // holds the 0/1 target, and steps comp+2360 every tick.
                if part.damaged {
                    *pressed = false;
                }
                opening.set(if *pressed { 1.0 } else { 0.0 });
                opening.step();
                let amount = opening.current;
                // The source uses zero head/opening below 0.01; otherwise it
                // pumps at definition pump_pressure, one way, all fluids.
                let (head, open) = if amount > 0.01 { (*pressure, amount) } else { (0.0, 0.0) };
                let rec = between(slots, islands, *a, *b, head, open, true, ALL);
                flow += moved(&rec);
                // sub_1401FF110(comp+552, 0) writes comp+576: the same, only output.
                changed |= set(numbers, part.outputs[0], slots.get(*a as usize).map_or(0.0, |slot| slot.flow) * 60.0);
            }
            Kind::Valve { a, b, kind, activate, pressed, wanted, filter, electric } => {
                // Open as `comp+1208`, fully (0x140304E7D, 0x140304E85); so it
                // stays when damaged (0x140304E97). Otherwise: type 4 switches
                // `comp+1208` to its input with power; 5 opens by the cube of
                // its number; 21 as pressed (`comp+2357`); 3 and 10 open
                // (0x140304F82).
                let mut opening = 1.0;
                let mut open = *activate;
                if !part.damaged {
                    match *kind {
                        4 => {
                            if input != *activate && power.consume(*electric, SWITCH) > 0.009_999_999_8 {
                                *activate = input;
                            }
                            open = *activate;
                        }
                        5 => {
                            let number = numbers.get(part.inputs[1] as usize).copied().unwrap_or(0.0);
                            if number != *wanted && power.consume(*electric, CHANGE) > 0.009_999_999_8 {
                                *wanted = number;
                            }
                            opening = super::bounded((*wanted * *wanted) * *wanted, 0.0, 1.0);
                            open = true;
                        }
                        21 => open = *pressed,
                        _ => open = true,
                    }
                }
                let rec = between(slots, islands, *a, *b, 0.0, if open { opening } else { 0.0 }, *kind == 3, *filter);
                flow += moved(&rec);
                // sub_1401FF110(comp+552, 0) writes comp+576: the same, only output.
                changed |= set(numbers, part.outputs[0], slots.get(*a as usize).map_or(0.0, |s| s.flow) * 60.0);
            }
            Kind::Pump { a, b, pressure, scale, electric, on } => {
                // `is_on` is the input, 0 when damaged (0x14030F853..0x14030F85B).
                *on = input && !part.damaged;
                let rec = if *on {
                    let e = power.level(*electric);
                    let rec = between(slots, islands, *a, *b, (e * *pressure) * *scale, 1.0, true, ALL);
                    power.consume(*electric, 0.001 * *scale);
                    rec
                } else {
                    between(slots, islands, *a, *b, 0.0, 0.0, true, ALL)
                };
                flow += moved(&rec);
                changed |= set(numbers, part.outputs[0], slots.get(*a as usize).map_or(0.0, |s| s.flow) * 60.0);
            }
            Kind::PressureSensor { slot } => {
                // `sub_140302340`, case 6: damaged => zero; no island =>
                // leave the previous output; connected => island pressure
                // (`sub_140201080`).
                if part.damaged {
                    changed |= set(numbers, part.outputs[0], 0.0);
                } else if let Some(island) = slots.get(*slot as usize).and_then(|slot| islands.get(slot.island as usize)) {
                    changed |= set(numbers, part.outputs[0], island.level());
                }
            }
            Kind::FilterV2 { a, b, mask } => {
                // sub_140302340 case 0x1B: no damage gate, head 0,
                // opening 1, both transfer directions, selected fluids.
                let rec = between(slots, islands, *a, *b, 0.0, 1.0, false, *mask);
                flow += moved(&rec);
            }
            Kind::ReliefValve { a, b, mask } => {
                // `sub_140302340` case 0x20: the source explicitly calls
                // the damage getter but does not branch on its result.
                let rec = between(slots, islands, *a, *b, 0.0, 1.0, false, *mask);
                flow += moved(&rec);
                // sub_1401FF110(comp+552, 0) writes comp+576: the same, only output.
                changed |= set(numbers, part.outputs[0], slots.get(*b as usize).map_or(0.0, |slot| slot.flow) * 60.0);
            }
            Kind::Barometer => {
                // Original case 0x1E: compartment volume pressure takes
                // precedence over world-height air pressure. Damage is 0.
                let pressure = if part.damaged {
                    Some(0.0)
                } else if let Some(compartment) = compartments.get(part.compartment as usize) {
                    Some(compartment.v.level())
                } else {
                    here.map(|(at, _)| super::air_pressure(at[1]))
                };
                if let Some(pressure) = pressure {
                    changed |= set(numbers, part.outputs[0], pressure);
                }
            }
            Kind::Measure { gas } => {
                // 0x1403036F2..0x303932: damaged (`comp+8`), its two outputs
                // and the thirteen channels of its composite 0; in a
                // compartment its contents (gas as litres at one
                // atmosphere) and capacity, and per fluid what the
                // compartment holds (`sub_1401FFFC0`): a liquid measure the
                // liquids (channels 0, 1, 2, 5, 6, 8, 9), a gas measure the
                // gases (3 = oxygen + CO2 + nitrogen, 4, 7, 10, 11, 12); a
                // liquid measure outside says its depth, a gas measure
                // outside nothing new.
                let out = composites.get_mut(part.composite as usize);
                if part.damaged {
                    changed |= set(numbers, part.outputs[0], 0.0);
                    changed |= set(numbers, part.outputs[1], 0.0);
                    if let Some(out) = out {
                        for n in &mut out.numbers[..MEASURED] {
                            changed |= put_number(n, 0.0);
                        }
                    }
                } else {
                    match (compartments.get(part.compartment as usize), here) {
                        (Some(c), _) => {
                            changed |= set(numbers, part.outputs[0], if *gas { (c.v.gas() * 10.0) * 60.0 } else { c.v.liquid() * 10.0 });
                            changed |= set(numbers, part.outputs[1], c.v.cap * 10.0);
                            if let Some(out) = out {
                                for (i, n) in out.numbers[..MEASURED].iter_mut().enumerate() {
                                    let value = match (i, *gas) {
                                        (3, true) => measured(&c.v, NITROGEN) + (measured(&c.v, CO2) + measured(&c.v, OXYGEN)),
                                        (4 | 7 | 10 | 11 | 12, true) | (0 | 1 | 2 | 5 | 6 | 8 | 9, false) => measured(&c.v, i),
                                        _ => continue,
                                    };
                                    changed |= put_number(n, value);
                                }
                            }
                        }
                        (None, Some((at, water))) if !*gas => {
                            changed |= set(numbers, part.outputs[0], (water - at[1]) as f32);
                            changed |= set(numbers, part.outputs[1], 0.0);
                        }
                        _ => {}
                    }
                }
            }
            Kind::Spawner { .. } | Kind::Idle => {}
        }
        self.moved += flow;
        changed
    }

    /// After the parts: whether anything is still asked, and the
    /// compartments' weight on their bodies (fluids.md 5.2), for each the
    /// body it is of. `frames` has the frame of each body of the vehicle.
    pub fn end(&mut self, frames: Option<&[BodyFrame]>) -> &[(u32, Push)] {
        self.asked = self.slots.iter().any(|s| s.request.abs() > AT_REST);
        let Some(frames) = frames.filter(|f| !f.is_empty()) else { return &self.pushes };
        for c in &self.compartments {
            let frame = frames.get(c.body as usize).unwrap_or(&frames[0]);
            // `k` from the body's own mass (`B+2376 = obj+8`), times the
            // body's own gravity (`-B+2380`, the compartments' loop of `sub_14039C300` after 0x14039CAF3).
            let f = compartment_force(c.v.liquid(), c.v.gas(), c.v.cap, frame.body_mass, frame.gravity);
            if f < 0.0 {
                let at = frame.point(frame.turn(c.centre));
                self.pushes.push((c.body, Push { force: [0.0, f, 0.0], at, wake: Wake::OnChange }));
            }
        }
        &self.pushes
    }

    /// What the tanks weigh now, when that changed since it was last
    /// asked: for each tank of type 8 or 20, its body, its place in the
    /// vehicle's grid and its weight in newtons at sea level (10 a unit,
    /// liquid and gas alike; the world fades it with height,
    /// `sub_140200040`). `None` when nothing changed.
    pub fn weights(&mut self) -> Option<Vec<(u32, [f32; 3], f32)>> {
        let tanks = || {
            self.parts.iter().filter_map(|p| match p.kind {
                Kind::Tank { v, weighs: true, .. } => Some((p.body, p.at, (v.liquid() + v.gas()) * 10.0)),
                _ => None,
            })
        };
        let mut count = 0;
        let mut same = true;
        for (k, tank) in tanks().enumerate() {
            count += 1;
            same &= self.weighed.get(k).is_some_and(|w| (tank.2 - w).abs() <= WEIGHT_STEP);
        }
        if same && count == self.weighed.len() {
            return None;
        }
        let now: Vec<(u32, [f32; 3], f32)> = tanks().collect();
        self.weighed = now.iter().map(|n| n.2).collect();
        Some(now)
    }
}
