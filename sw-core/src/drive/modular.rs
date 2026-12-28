//! Modular engines (class 52): crankshafts, cylinders, manifolds, starter,
//! clutch and alternator put together on a vehicle
//! (`reference/notes/power_fluids_engines.md`, part C).
//!
//! When the vehicle is built ([`Engines::of`], the loader's
//! `sub_1403C4A30`) the parts are grouped by their couplings, body by
//! body, in two ways: a *crank group* ("e_island") of everything a
//! crankshaft reaches through crankshaft, belt and cylinder couplings -
//! one speed and one inertia - and a *manifold group* ("m_island") of the
//! cylinders and the manifolds they reach - throttle and temperature.
//! Each tick every part works in its turn among the vehicle's parts
//! ([`Engines::tick`], `sub_14035BD80`) and then the groups settle
//! ([`Engines::settle`], `sub_1403DC680`).
//!
//! Fluids ([`Fluid`]): the manifolds' buffers fill and empty through
//! their connections, the coolant manifolds join their group's coolant,
//! the fluid pump pushes with its own speed, and step C trades heat
//! between a group and its coolant, piped to a radiator or not. With the
//! game's "infinite fuel" a cylinder burns at an air-fuel ratio of exactly
//! 14 whatever its manifolds hold (the original's infinite-fuel branch);
//! without it, it burns what they hold ([`Engines::tick_with`]).
//! [`COOLED_AT`] is no longer applied.

use crate::hash::HashMap;
use std::sync::Arc;

use super::power::{Grid, Tap, NONE};
use super::torque::Net;
use super::Electricity;
use crate::blueprint::{Blueprint, ComponentPlan};
use crate::fluid::{Slot, Volume};
use crate::chip::Composite;
use crate::definition::{Catalog, ComponentDefinition};

pub const CLASS_MODULAR: u32 = 52;

/// `engine_module_type`s, as the binder `sub_140353F10` switches on them.
pub const CRANKSHAFTS: [u32; 4] = [0, 18, 19, 25];
/// The parts whose step C writes the crank group's speed out: the
/// crankshafts and flywheels, and the converters (20, 24)
/// (`sub_14035D950` 0x14035D989).
pub const RPS_OUT: [u32; 6] = [0, 18, 19, 20, 24, 25];
pub const CYLINDERS: [u32; 4] = [1, 2, 22, 27];
pub const CLUTCHES: [u32; 3] = [3, 21, 26];
pub const ALTERNATOR: u32 = 5;
pub const PUMP: u32 = 6;
pub const STARTER: u32 = 7;
pub const COOLANT: u32 = 8;
pub const INTAKE: u32 = 9;
pub const AIR: u32 = 28;
pub const SENSOR: u32 = 16;
/// What counts toward a crank group's inertia: crankshafts and flywheels,
/// cylinders, belts and the power manifolds and converters.
const INERTIA: [u32; 13] = [0, 1, 2, 4, 17, 18, 19, 20, 22, 23, 24, 25, 27];
/// The couplings a crank group grows through.
const DRIVES: [&str; 7] = ["crankshaft", "belt", "cylinder", "cylinder_3", "cylinder_5", "crankshaft_3", "crankshaft_5"];

/// Above this a cylinder gets no fuel (0x1409ADF78).
pub const REV_LIMIT: f32 = 60.0;
/// Below this a cylinder does not fire (2.0).
pub const FIRES_FROM: f32 = 2.0;
/// Fuel per tick at full throttle, per turn a second and voxel
/// (0x1409AD22C).
const FUEL: f32 = 4e-6;
/// The air the infinite-fuel branch gives with it: an air-fuel ratio of
/// 14 (1.4 @0x1409AD890, x 600 / 60).
const AIR_PER_FUEL: f32 = 1.4;
const NO_FUEL: f32 = 1e-8;
/// The best mixture within the window (0x1409AD634).
const BEST_MIX: f32 = 0.6;
/// Heat per unit of fuel burnt (0x1409AE090).
const HEAT: f32 = 6000.0;
/// Speed per unit of fuel burnt, against the group's inertia; a damaged
/// cylinder half (0x1409AE10C, 0x1409AE0EC).
const PUSH: f32 = 80000.0;
/// The speed a starter spins toward (0x1409ADD38), what it keeps of its
/// own speed (0x1409AD784), and the draw per unit of pull.
const STARTER_TARGET: f32 = 5.0;
const KEEP: f32 = 0.99;
const DRAW: f32 = 0.1;
/// What a crank group loses a tick, less what of it is flywheel.
const FRICTION: f32 = 0.01;
/// How fast a clutch's engagement follows its input, a tick.
const CLUTCH_STEP: f32 = 0.1;
/// Degrees, everything at spawn.
pub const SPAWN_TEMPERATURE: f32 = 20.0;
/// How fast the engine's temperature drifts toward the air's, a tick.
const AMBIENT_DRIFT: f32 = 1e-5;
/// The air around an engine before it was first looked at: the
/// temperature everything spawns at. The original asks the world every 16
/// ticks (`sub_140224EA0`, `read_drive_logic.md` 3.2): the weather's air,
/// blended toward the sea's below the surface ([`Engines::look_around`]).
pub const AMBIENT: f32 = 20.0;
/// The cylinder kind that has no tick (`sub_14035BD80` has no case for
/// it; its binder only binds a composite), though it counts as a cylinder
/// where the groups are made.
pub const SILENT_CYLINDER: u32 = 2;
/// UNVERIFIED (assumption, infinite-fuel port): the highest an engine's
/// temperature comes to, standing for a coolant loop that is not
/// simulated - under the 115 degrees of overheating damage, and at the
/// top of the note's window (`T = clamp(temp / 100, 0, 1)` is 1 there,
/// where an air-fuel ratio of 14 is the best mixture).
pub const COOLED_AT: f32 = 100.0;

/// A crank group: what turns as one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EIsland {
    /// Turns a second (`Eg+596`).
    pub rps: f32,
    /// `1 + engine_max_force` of its members that count (`Eg+600`).
    pub inertia: f32,
    /// Of that, flywheel (`Eg+604`): free of friction.
    pub frictionless: f32,
    /// The hottest of its manifold groups (`Eg+608`).
    pub temp: f32,
    /// Whether a cylinder of it fired in the last tick.
    pub fired: bool,
    /// Its manifold groups: a run of [`Engines::e_ms`].
    ms: (u32, u32),
}

/// A manifold group: throttles and temperature.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MIsland {
    /// The throttles a cylinder uses this tick, and those being gathered
    /// for the next (`Mg+136..148`).
    pub thr_fuel: f32,
    pub thr_air: f32,
    pub latch_fuel: f32,
    pub latch_air: f32,
    /// Degrees (`Mg+236`).
    pub temp: f32,
    /// `1 + 40 x` the cylinders' voxels (`Mg+240`).
    pub heatcap: f32,
    /// The temperature of the air around it, as last looked at.
    pub ambient: f32,
}

/// A part of a modular engine, with its places in the vehicle's lists
/// of values.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Module {
    /// `engine_module_type`.
    pub kind: u32,
    /// Its crank group and manifold group, [`NONE`] for none.
    pub e: u32,
    pub m: u32,
    /// A starter's, alternator's or pump's own speed (`comp+1600`).
    pub own: f32,
    /// How far a clutch is in (`comp+1704`).
    pub clutch: f32,
    /// Voxels (`def+184`), `engine_max_force` (its inertia), and the draw
    /// or yield of a starter or alternator (`electric_magnitude *
    /// engine_max_force * 0.1`; `electric_magnitude *
    /// force_emitter_max_force * 0.01`).
    pub voxels: f32,
    pub inertia: f32,
    pub scale: f32,
    /// Its electric slot in [`Grid`], its torque slot in [`Net`].
    pub electric: u32,
    pub torque: u32,
    /// All six fluid slots in the order of the class-52 state record.
    pub fluid_slots: [u32; 6],
    /// Its one on/off input, number input, number output, composite
    /// output, as places in the vehicle's lists of values (each there
    /// whether or not the definition has the node).
    pub bool_in: u32,
    pub float_in: u32,
    pub float_out: u32,
    pub composite: u32,
    /// A cylinder's air-fuel ratio, and whether it fired, in its last
    /// tick.
    pub afr: f32,
    pub fired: bool,
    /// Persistent component fire flag (`comp+1701`), distinct from combustion.
    pub fire: bool,
    /// Hot-cylinder damage counter (`comp+1736`), modulo 300.
    pub heat_damage_cycle: u32,
    /// Where it is, from the origin of the vehicle's grid.
    pub position: super::V3,
    /// Its damage level (`comp+8`), supplied by the vehicle damage setter.
    pub damage: u32,
}

/// The modular engines of one vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Engines {
    pub e: Vec<EIsland>,
    pub m: Vec<MIsland>,
    /// In the vehicle's parts' order.
    pub modules: Vec<Module>,
    e_ms: Vec<u32>,
    /// Which groups each part is in.
    of: HashMap<(usize, usize), (u32, u32)>,
    /// The fluids of the parts and groups ([`Fluid`]).
    pub fluid: Fluid,
    /// The parts (in [`Engines::modules`]' order) that the last step C
    /// put on the list of what catches fire (`sub_1402396A0`, the list
    /// `sub_1403AAAE0` hands to vt+864), which the logic sets alight.
    pub queued: Vec<u32>,
}

/// The fluid side of the modular engines (`power_fluids_engines.md` B.3,
/// C.2, C.3; `sub_14035BD80`, `sub_1403DC680`, the binder
/// `sub_140353F10`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Fluid {
    /// Per part, in [`Engines::modules`]' order: its two fluid connections
    /// (`slot_fluid_0`, `slot_fluid_1` at `comp+328`, `comp+384`) in the
    /// vehicle's fluid slots, and its manifold buffer (`comp+1620`).
    pub pipes: Vec<[u32; 2]>,
    pub buffers: Vec<Volume>,
    /// Per manifold group: its coolant (`Mg+152`), its wear (`Mg+228`) and
    /// how many coolant manifolds it has (`Mg+88`).
    pub coolant: Vec<Volume>,
    pub wear: Vec<f32>,
    pub coolers: Vec<u32>,
    /// Per manifold group, whether its coolant boiled over and was
    /// reported, until it cools below 200 degrees (`Mg+232`, [`boil`]).
    pub boiled: Vec<bool>,
    /// Per manifold group, the parts that are its intake, air and exhaust
    /// manifolds (`Mg+0`, `Mg+24`, `Mg+48`), in the parts' order; made at
    /// the first tick.
    lists: Vec<[Vec<u32>; 3]>,
}

/// The code `sub_1402368E0` gives a node's facing, for a definition of
/// `flags` (`def+64`): what the binder picks a module's fluid nodes by.
pub fn node_code(orientation: u32, flags: u32) -> u32 {
    let (flip_a, flip_b) = (flags & 2 != 0, flags & 4 != 0);
    let v27: i32 = if flags & 1 == 0 { 2 } else { 0 };
    let mut v16 = v27 - 1;
    let (mut v18, mut v19): (i32, i32);
    let tail = |v18: i32, v19: i32| match (v18, v19) {
        (1, _) => 2,
        (-1, _) => 3,
        (_, 1) => 4,
        (_, -1) => 5,
        _ => 1,
    };
    match orientation {
        1 | 0 | 6.. => {
            if orientation == 1 {
                v16 = 1 - v27;
            }
            v18 = 0;
            v19 = 0;
            if flip_a {
                v18 = 0;
            }
            if flip_b {
                v19 = 0;
            }
            match v16 {
                1 => 0,
                -1 => 1,
                _ => tail(v18, v19),
            }
        }
        2 => {
            v18 = if flip_a { -1 } else { 1 };
            v19 = 0;
            if flip_b {
                v19 = 0;
            }
            tail(v18, v19)
        }
        _ => {
            (v18, v19) = match orientation {
                3 => (-1, 0),
                4 => (0, 1),
                _ => (0, -1),
            };
            if flip_a {
                v18 = -v18;
            }
            if flip_b {
                v19 = -v19;
            }
            tail(v18, v19)
        }
    }
}

/// The node codes the binder takes a part's two fluid connections at, by
/// its `engine_module_type` (`sub_140353F10`, 0x14035B126..0x14035B9EE,
/// 0x14035B759).
pub fn pipe_codes(kind: u32) -> [Option<u32>; 2] {
    match kind {
        PUMP => [Some(5), Some(0)],
        COOLANT => [Some(4), Some(5)],
        INTAKE | AIR => [Some(4), None],
        10 => [Some(5), None],
        11 => [Some(2), None],
        12 => [Some(5), Some(4)],
        _ => [None, None],
    }
}

/// A manifold's buffer: 4 for an intake (0x14035B5C0), a third for an
/// exhaust (0x14035B8D6), a sixth for an air manifold (0x14035B760).
pub fn buffer_capacity(kind: u32) -> f32 {
    match kind {
        INTAKE => 4.0,
        10..=12 => 0.333_333_34,
        AIR => 0.166_666_67,
        _ => 0.0,
    }
}

/// `sub_14035D360`: the buffers of some parts summed into one volume, at
/// 20 degrees.
fn summed(buffers: &[Volume], members: &[u32]) -> Volume {
    let mut v = Volume::empty(0.0);
    for &m in members {
        let b = &buffers[m as usize];
        v.cap += b.cap;
        for i in 0..crate::fluid::FLUIDS {
            v.vol[i] += b.vol[i];
        }
        v.total += b.total;
    }
    v
}

/// `sub_14035D610`: a sum shared out again, fluid by fluid, evenly.
fn share_out(v: &Volume, buffers: &mut [Volume], members: &[u32]) {
    let n = members.len() as f32;
    for &m in members {
        let b = &mut buffers[m as usize];
        for i in 0..crate::fluid::FLUIDS {
            b.vol[i] = v.vol[i] / n;
        }
        b.recount();
    }
}

/// `sub_140200A00(from, to, amount)`: as much of `amount` as `to` has room
/// for and `from` holds moves, every fluid by its share.
fn pour(from: &mut Volume, to: &mut Volume, amount: f32) {
    let room = (to.cap - to.total).max(0.0);
    let x = amount.min(room).min(from.total);
    if x > 0.0 {
        let share = x / from.total;
        for i in 0..crate::fluid::FLUIDS {
            let m = share * from.vol[i];
            to.vol[i] += m;
            from.vol[i] -= m;
        }
        to.recount();
        from.recount();
    }
}

/// One fluid connection of a part with its island and a volume
/// (`sub_1402015F0(slot, w, head, 1, 0, 0, -1)`).
fn exchange(pipes: &mut Option<(&mut [Slot], &mut [Volume])>, slot: u32, w: &mut Volume, head: f32) {
    let Some((slots, islands)) = pipes.as_mut() else { return };
    let Some(slot) = slots.get_mut(slot as usize) else { return };
    let Some(island) = islands.get_mut(slot.island as usize) else { return };
    crate::fluid::to_volume(slot, island, w, head, 1.0, false, false, crate::fluid::ALL);
}

/// Two fluid connections of a part with each other (`sub_1402027B0`).
fn pass(pipes: &mut Option<(&mut [Slot], &mut [Volume])>, a: u32, b: u32, head: f32, one_way: bool) {
    let Some((slots, islands)) = pipes.as_mut() else { return };
    crate::fluid::between(slots, islands, a, b, head, 1.0, one_way, crate::fluid::ALL);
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
    let (to, from) = (component.place(direction), component.position);
    [to[0] - from[0], to[1] - from[1], to[2] - from[2]]
}

impl Engines {
    /// The groups of a vehicle's modular engines, as the loader makes them
    /// (`vehicle_state_layout.md`, 2.3 and 2.4; the same rule as the
    /// state's layout counts them by): per body, first the manifold
    /// groups, seeded by cylinders, then the crank groups, seeded by
    /// crankshafts; in the components' order.
    pub fn of(plan: &Blueprint, catalog: &mut Catalog) -> Engines {
        let mut engines = Engines::default();
        for (b, body) in plan.bodies.iter().enumerate() {
            let kinds: Vec<Option<Arc<ComponentDefinition>>> = body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect();
            if !kinds.iter().flatten().any(|k| k.class == CLASS_MODULAR) {
                continue;
            }
            let class = |i: usize| kinds[i].as_ref().map_or(0, |k| k.class);
            let mut cells: HashMap<[i32; 3], usize> = HashMap::default();
            for (i, (component, kind)) in body.components.iter().zip(&kinds).enumerate() {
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
                (at, [at[0] + d[0], at[1] + d[1], at[2] + d[2]], aligned)
            };
            // Couplings that face each other and fit are joined, each once.
            let mut joined: Vec<Vec<Option<usize>>> = (0..kinds.len()).map(|i| vec![None; couplings(i).len()]).collect();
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
                            (true, true) => their_aligned == aligned || their_aligned == aligned.map(|v| -v),
                        };
                        joined[other][t].is_none()
                            && c.kind == mine.kind
                            && matches!((c.gender, mine.gender), (0, _) | (_, 0) | (1, 2) | (2, 1))
                            && their_at == into
                            && their_into == at
                            && turned_right
                    });
                    if let Some(t) = fits {
                        joined[i][k] = Some(other);
                        joined[other][t] = Some(i);
                    }
                }
            }
            let module = |i: usize| kinds[i].as_ref().filter(|k| k.class == CLASS_MODULAR).map(|k| k.engine_module_type);
            let flood = |taken: &mut [bool], from: usize, through: &dyn Fn(&str) -> bool| -> Vec<usize> {
                let mut members = vec![from];
                taken[from] = true;
                let mut next = 0;
                while let Some(&i) = members.get(next) {
                    next += 1;
                    for (k, other) in joined[i].iter().enumerate() {
                        let Some(other) = *other else { continue };
                        if through(&couplings(i)[k].kind) && module(other).is_some() && !taken[other] {
                            taken[other] = true;
                            members.push(other);
                        }
                    }
                }
                members
            };
            let mut groups: Vec<(u32, u32)> = vec![(NONE, NONE); kinds.len()];
            let mut taken = vec![false; kinds.len()];
            for i in 0..kinds.len() {
                if module(i).is_some_and(|t| CYLINDERS.contains(&t)) && !taken[i] {
                    let members = flood(&mut taken, i, &|kind| kind == "manifold");
                    let cells: usize = members.iter().filter(|m| module(**m).is_some_and(|t| CYLINDERS.contains(&t))).map(|m| kinds[*m].as_ref().map_or(0, |k| k.voxels.len())).sum();
                    for m in &members {
                        groups[*m].1 = engines.m.len() as u32;
                    }
                    // A unit of coolant for each coolant manifold and a
                    // hundredth of the heat capacity, at 20 degrees, as the
                    // state lays it out (`vehicle_state_layout.md` 2.4).
                    let coolers = members.iter().filter(|m| module(**m) == Some(COOLANT)).count() as u32;
                    let held = coolers as f32 + 0.01 * (1.0 + 40.0 * cells as f32);
                    let mut coolant = Volume::empty(held);
                    coolant.vol[crate::fluid::WATER] = held;
                    coolant.total = held;
                    engines.fluid.coolant.push(coolant);
                    engines.fluid.wear.push(0.0);
                    engines.fluid.coolers.push(coolers);
                    engines.fluid.boiled.push(false);
                    engines.m.push(MIsland {
                        thr_fuel: 0.0,
                        thr_air: 0.0,
                        latch_fuel: 0.0,
                        latch_air: 0.0,
                        temp: SPAWN_TEMPERATURE,
                        heatcap: 1.0 + 40.0 * cells as f32,
                        ambient: AMBIENT,
                    });
                }
            }
            let mut taken = vec![false; kinds.len()];
            for i in 0..kinds.len() {
                if module(i).is_some_and(|t| CRANKSHAFTS.contains(&t)) && !taken[i] {
                    let members = flood(&mut taken, i, &|kind| DRIVES.contains(&kind));
                    let (mut inertia, mut frictionless) = (1.0f32, 0.0f32);
                    let first = engines.e_ms.len() as u32;
                    for &m in &members {
                        groups[m].0 = engines.e.len() as u32;
                        let kind = kinds[m].as_ref().expect("a module");
                        if INERTIA.contains(&kind.engine_module_type) {
                            inertia += kind.drive.engine_max_force;
                            frictionless += kind.drive.engine_frictionless_force;
                        }
                        let mg = groups[m].1;
                        if mg != NONE && !engines.e_ms[first as usize..].contains(&mg) {
                            engines.e_ms.push(mg);
                        }
                    }
                    let count = engines.e_ms.len() as u32 - first;
                    let temp = if count > 0 { SPAWN_TEMPERATURE } else { 0.0 };
                    engines.e.push(EIsland { rps: 0.0, inertia, frictionless, temp, fired: false, ms: (first, count) });
                }
            }
            for (i, group) in groups.into_iter().enumerate() {
                if module(i).is_some() {
                    engines.of.insert((b, i), group);
                }
            }
        }
        engines
    }

    /// The groups a component is in: crank group, manifold group.
    pub fn groups(&self, body: usize, component: usize) -> (u32, u32) {
        self.of.get(&(body, component)).copied().unwrap_or((NONE, NONE))
    }

    pub fn is_empty(&self) -> bool {
        self.modules.is_empty()
    }

    /// Whether anything is asked of an engine that stands: a starter held.
    pub fn is_due(&self, bools: &[bool]) -> bool {
        self.modules.iter().any(|m| m.kind == STARTER && bools[m.bool_in as usize])
    }

    /// Whether anything of it turns.
    pub fn turns(&self, least: f32) -> bool {
        self.e.iter().any(|e| e.rps.abs() > least) || self.modules.iter().any(|m| m.own.abs() > least)
    }

    /// The manifold groups of a crank group.
    pub fn ms_of(&self, e: u32) -> &[u32] {
        let (first, count) = self.e[e as usize].ms;
        &self.e_ms[first as usize..(first + count) as usize]
    }

    /// One part's tick (step B, `sub_14035BD80`) with infinite fuel and
    /// no fluid connections.
    pub fn tick(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], composites: &mut [Composite], net: &mut Net, power: &mut Grid) {
        self.tick_with(index, bools, numbers, composites, net, power, None, true, false);
    }

    /// The parts that are each manifold group's intake, air and exhaust
    /// manifolds, once.
    fn index_lists(&mut self) {
        if self.fluid.lists.len() == self.m.len() {
            return;
        }
        self.fluid.lists = vec![Default::default(); self.m.len()];
        for (i, module) in self.modules.iter().enumerate() {
            let which = match module.kind {
                INTAKE => 0,
                AIR => 1,
                10..=12 => 2,
                _ => continue,
            };
            if let Some(lists) = self.fluid.lists.get_mut(module.m as usize) {
                lists[which].push(i as u32);
            }
        }
    }

    /// One part's tick (step B, `sub_14035BD80`): `pipes` are the
    /// vehicle's fluid slots and islands, `infinite` the game's
    /// `infinite_fuel`, and `fire_allowed` is settings +53 and +74 together.
    #[allow(clippy::too_many_arguments)]
    pub fn tick_with(
        &mut self,
        index: u32,
        bools: &[bool],
        numbers: &mut [f32],
        composites: &mut [Composite],
        net: &mut Net,
        power: &mut Grid,
        mut pipes: Option<(&mut [Slot], &mut [Volume])>,
        infinite: bool,
        fire_allowed: bool,
    ) {
        let mut m = self.modules[index as usize];
        let float_in = numbers[m.float_in as usize];
        let has_e = m.e != NONE;
        let fluid = self.fluid.pipes.get(index as usize).copied();
        match m.kind {
            SILENT_CYLINDER => {}
            k if CYLINDERS.contains(&k) => {
                if has_e && m.m != NONE && !infinite && self.fluid.coolant.len() == self.m.len() && self.fluid.buffers.len() == self.modules.len() {
                    self.index_lists();
                    let (e, mg) = (&mut self.e[m.e as usize], &mut self.m[m.m as usize]);
                    let lists = &self.fluid.lists[m.m as usize];
                    let (afr, fired, air, fuel, push) = fuelled(e, mg, m.voxels, m.damage, lists, &mut self.fluid.buffers, &self.fluid.pipes, &pipes);
                    m.afr = afr;
                    m.fired = fired;
                    e.fired |= fired;
                    let out = &mut composites[m.composite as usize];
                    out.numbers[0] = air * 6000.0;
                    out.numbers[1] = fuel * 10.0;
                    out.numbers[2] = mg.temp;
                    finish_cylinder(e, mg, &mut m, push, fire_allowed);
                } else if has_e && m.m != NONE {
                    let (e, mg) = (&mut self.e[m.e as usize], &mut self.m[m.m as usize]);
                    let (air, fuel) = flows(e, mg, m.voxels);
                    let (afr, fired, push) = cylinder_burn(e, mg, m.voxels);
                    m.afr = afr;
                    m.fired = fired;
                    e.fired |= fired;
                    // Its composite "Composite Data" (`comp+1428..1436`,
                    // written at 0x14035C896): the air it took times 6000,
                    // the fuel times 10, the manifold group's temperature -
                    // what an engine's controller divides one by the other.
                    let out = &mut composites[m.composite as usize];
                    out.numbers[0] = air * 6000.0;
                    out.numbers[1] = fuel * 10.0;
                    out.numbers[2] = mg.temp;
                    finish_cylinder(e, mg, &mut m, push, fire_allowed);
                }
            }
            INTAKE | AIR => {
                if m.m != NONE {
                    let mg = &mut self.m[m.m as usize];
                    let latch = if m.kind == INTAKE { &mut mg.latch_fuel } else { &mut mg.latch_air };
                    *latch = latch.max(super::bounded(float_in, 0.0, 1.0));
                }
                // Its buffer pulls from its connection (head -10), infinite
                // fuel or not, and keeps only diesel - or only oxygen
                // (0x14035CFC1.., 0x14035D115..).
                if let (Some([s0, _]), Some(buffer)) = (fluid, self.fluid.buffers.get_mut(index as usize)) {
                    exchange(&mut pipes, s0, buffer, -10.0);
                    let kept = if m.kind == INTAKE { crate::fluid::DIESEL } else { crate::fluid::OXYGEN };
                    let held = buffer.vol[kept];
                    buffer.vol = [0.0; crate::fluid::FLUIDS];
                    buffer.vol[kept] = held;
                    buffer.recount();
                }
            }
            10..=12 => {
                if let (Some([s0, _]), Some(buffer)) = (fluid, self.fluid.buffers.get_mut(index as usize)) {
                    exchange(&mut pipes, s0, buffer, 10.0);
                }
            }
            // Its group's coolant, through both its connections, or with
            // no group the two connections joined (0x14035CE80..).
            COOLANT => {
                if let Some([s0, s1]) = fluid {
                    match (self.fluid.coolant.get_mut(m.m as usize), self.m.get(m.m as usize)) {
                        (Some(coolant), Some(mg)) => {
                            coolant.cap = mg.heatcap * 0.009_999_999_8 + self.fluid.coolers[m.m as usize] as f32;
                            exchange(&mut pipes, s0, coolant, 0.0);
                            exchange(&mut pipes, s1, coolant, 0.0);
                        }
                        _ => pass(&mut pipes, s0, s1, 0.0, false),
                    }
                }
            }
            // Only on a crank group (0x14035C8D3): one without keeps how far
            // it is in.
            k if CLUTCHES.contains(&k) && has_e => {
                // `if t > 0 { min(t, 1) } else { 0 }` (0x14035C8D9): no number is 0.
                let t = super::bounded(float_in, 0.0, 1.0);
                // `powf(t, 3) - clutch`, within 0.1 either way (0x14035C913).
                m.clutch += (t.powf(3.0) - m.clutch).clamp(-CLUTCH_STEP, CLUTCH_STEP);
                if let Some(slot) = net.slots.get_mut(m.torque as usize) {
                    if slot.joined() {
                        let e = &mut self.e[m.e as usize];
                        slot.mass = m.clutch * e.inertia;
                        slot.demand = e.rps;
                        e.rps += (slot.flow - e.rps) * m.clutch;
                    }
                }
            }
            // The starter, alternator and pump work only on a crank group
            // (`read_drive_logic.md` 3.14); without one nothing of them
            // runs, and the temperature sensor leaves its output as it is.
            // Starter and pump read again [D] (cases 7 and 6, 0x14035CC21..
            // 0x14035CD0D, 0x14035CB00..0x14035CB97): the same coupling,
            // `own *= 0.99` after. The starter's flag on its crank group
            // (`Eg+592 |= powered`) is not used here [?]; the pump's fluid
            // (`sub_1402027B0`) is the fluids'.
            STARTER if has_e => {
                // Damaged, it is as let go (`sub_1403AFE50`, line 607).
                let (on, slot) = (bools[m.bool_in as usize] && m.damage == 0, m.electric);
                starter(&mut self.e[m.e as usize], &mut m, on, &mut Tap { grid: power, slot });
            }
            ALTERNATOR if has_e => {
                couple(&mut self.e[m.e as usize], &mut m.own, m.inertia, super::bounded(float_in, 0.0, 1.0));
                // Read again [D] `sub_14035BD80` case 5 (0x14035C9A1..
                // 0x14035CAC4): coupled by the bounded "Charge" input, then
                // `fminf(0.25, |own| / 560)` of its speed made into
                // `((((mag * F) * 0.1) * 0.1) * |own|) * k`, added only when
                // above 0.
                // Damaged, it takes its share of the speed and makes
                // nothing (`sub_1403AFE50`, line 559).
                let (charge, own) = super::power::generate(m.scale, m.own, m.damage != 0);
                m.own = own;
                if charge > 0.0 {
                    power.add(m.electric, charge);
                }
            }
            // The pump pushes with its own speed (0x14035CBC9); without a
            // crank group, or damaged, one way with no head, and its speed
            // stays (`sub_1403AFE50`, lines 579..601).
            PUMP if has_e && m.damage == 0 => {
                couple(&mut self.e[m.e as usize], &mut m.own, m.inertia, super::bounded(float_in, 0.0, 1.0));
                if let Some([s0, s1]) = fluid {
                    pass(&mut pipes, s0, s1, m.own, true);
                }
                m.own *= KEEP;
            }
            PUMP => {
                if let Some([s0, s1]) = fluid {
                    pass(&mut pipes, s0, s1, 0.0, true);
                }
            }
            // A crankshaft's "RPS" is written in step C ([`Engines::post`]).
            SENSOR if has_e => {
                numbers[m.float_out as usize] = self.e[m.e as usize].temp;
            }
            _ => {}
        }
        self.modules[index as usize] = m;
    }

    /// The parts' own step C (vt+864 `sub_14035D950`, from
    /// `sub_1403CBF60` before `sub_1403DC680`): crankshafts, flywheels
    /// and crankshaft converters (types 0, 18, 19, 20, 24, 25) put their
    /// crank group's speed on their "RPS" output (`comp+1368 =
    /// Eg+596`, 0x14035D9A1) - after every part's step B, before the
    /// group's friction - and one without a group leaves it as it is [D].
    ///
    /// A coolant manifold (type 8) watches its group's coolant there
    /// (0x14035DA0D..): see [`Engines::boil`]. `damage_rule` is the
    /// game's `vehicle_damage` (settings +74, which `sub_1402396A0`
    /// asks before it queues).
    pub fn post(&mut self, numbers: &mut [f32], damage_rule: bool) {
        self.queued.clear();
        for (i, m) in self.modules.iter().enumerate() {
            if RPS_OUT.contains(&m.kind) && m.e != NONE {
                numbers[m.float_out as usize] = self.e[m.e as usize].rps;
            }
            if m.kind == COOLANT && m.m != NONE {
                let (Some(coolant), Some(latch)) = (self.fluid.coolant.get(m.m as usize), self.fluid.boiled.get_mut(m.m as usize)) else { continue };
                if boil(coolant, latch) && damage_rule {
                    self.queued.push(i as u32);
                }
            }
        }
    }

    /// Step C (`sub_1403DC680`): friction, the hottest manifold group,
    /// the throttles gathered become those used, the coolant trades heat
    /// with the group and the temperature drifts toward the air's.
    pub fn settle(&mut self) {
        for i in 0..self.e.len() {
            let e = self.e[i];
            let mut temp = e.temp;
            let (first, count) = e.ms;
            if count > 0 {
                temp = self.e_ms[first as usize..(first + count) as usize].iter().map(|m| self.m[*m as usize].temp).fold(f32::MIN, f32::max);
            }
            let e = &mut self.e[i];
            e.rps *= 1.0 - FRICTION * (1.0 - e.frictionless / e.inertia);
            e.temp = temp;
        }
        for (i, mg) in self.m.iter_mut().enumerate() {
            mg.thr_fuel = mg.latch_fuel;
            mg.latch_fuel = 0.0;
            mg.thr_air = mg.latch_air;
            mg.latch_air = 0.0;
            // The coolant (0x1403DCCB0..0x1403DCD78): sea water in it wears
            // the engine above 100 degrees, and the two trade heat by how
            // much of it is liquid, less with wear.
            if let (Some(coolant), Some(wear)) = (self.fluid.coolant.get_mut(i), self.fluid.wear.get_mut(i)) {
                let t = mg.temp;
                let over = super::bounded((t - 100.0) / 100.0, 0.0, 1.0);
                *wear = super::bounded((coolant.vol[crate::fluid::SEA_WATER] * 0.000_009_999_999_7) * over + *wear, 0.0, 1.0);
                let worn = 1.0 - *wear * 0.8;
                let worn = worn * (worn * worn);
                let share = if coolant.total <= 0.0 { 0.0 } else { coolant.liquid() / coolant.total };
                let k = (share * 0.039_999_999) * worn;
                let c = coolant.temp;
                mg.temp = (((coolant.vol[crate::fluid::SEA_WATER] + coolant.vol[crate::fluid::WATER]) / mg.heatcap) * k) * (c - t) + t;
                coolant.temp = (t - c) * k + c;
            }
            mg.temp += (mg.ambient - mg.temp) * AMBIENT_DRIFT;
        }
    }

    /// The air around a part's manifold group, looked at from where the
    /// part is: what the group's temperature drifts toward.
    pub fn look_around(&mut self, index: u32, ambient: f32) {
        let m = self.modules[index as usize].m;
        if let Some(mg) = self.m.get_mut(m as usize) {
            mg.ambient = ambient;
        }
    }

    /// Forgets which cylinders fired, before a tick.
    pub fn begin(&mut self) {
        for e in &mut self.e {
            e.fired = false;
        }
    }
}

/// A coolant manifold's step C (`sub_14035D950` case 8) on its manifold
/// group's coolant (`Mg+152`) and the group's latch (`Mg+232`): above
/// 210 degrees, unlatched, when `((p - water) - sea water) / p > 0.2`
/// with `p` the coolant's liquid share (`sub_140200490(Mg+152) /
/// Mg+216`), the component goes on the vehicle's damage list
/// (`sub_1402396A0`) and the latch is set; it is cleared below 200
/// degrees. Whether it went on the list.
pub fn boil(coolant: &Volume, latch: &mut bool) -> bool {
    let temp = coolant.temp;
    if *latch || temp <= 210.0 {
        if temp < 200.0 {
            *latch = false;
        }
        return false;
    }
    let total = coolant.total;
    let p = if total <= 0.0 { 0.0 } else { coolant.liquid() / total };
    if ((p - coolant.vol[crate::fluid::WATER]) - coolant.vol[crate::fluid::SEA_WATER]) / p > 0.2 {
        *latch = true;
        return true;
    }
    false
}

/// `own` and the crank group's speed pulled toward each other by `c`, each
/// by the other's share of the inertia: a starter, alternator or pump on
/// its belt, of inertia `ip`.
pub fn couple(e: &mut EIsland, own: &mut f32, ip: f32, c: f32) {
    let (ie, old) = (e.inertia, e.rps);
    e.rps += ip / (ie + ip) * c * (*own - e.rps);
    *own += ie / (ie + ip) * c * (old - *own);
}

/// What a cylinder takes in a tick with infinite fuel, before it fires:
/// its air and its fuel (`sub_14035BD80`, the infinite-fuel branch), from
/// the crank group's speed and the throttle its manifold group was given.
pub fn flows(e: &EIsland, mg: &MIsland, voxels: f32) -> (f32, f32) {
    let r = e.rps;
    let thr = if r > REV_LIMIT { 0.0 } else { mg.thr_fuel };
    let most = r * FUEL * voxels;
    (most * AIR_PER_FUEL * thr / 60.0, most * thr)
}

/// A cylinder's tick with infinite fuel: its air-fuel ratio, and whether
/// it fired. It burns the largest throttle its manifold group was given
/// the tick before, heats the group and speeds up the crank group. This
/// standalone helper has no world settings; step B uses `cylinder_burn`
/// and applies overheating damage before `cylinder_torque`.
pub fn cylinder(e: &mut EIsland, mg: &mut MIsland, voxels: f32, damage: u32) -> (f32, bool) {
    let (afr, fired, push) = cylinder_burn(e, mg, voxels);
    cylinder_torque(e, push, damage);
    (afr, fired)
}

fn cylinder_burn(e: &EIsland, mg: &mut MIsland, voxels: f32) -> (f32, bool, f32) {
    let r = e.rps;
    let t = (mg.temp / 100.0).clamp(0.0, 1.0);
    let thr = if r > REV_LIMIT { 0.0 } else { mg.thr_fuel };
    let most = r * FUEL * voxels;
    let fuel = most * thr;
    let air = most * AIR_PER_FUEL * thr / 60.0;
    let afr = air * 600.0 / fuel.max(NO_FUEL);
    let (lean, rich) = (16.0 + 4.0 * t, 12.0 - 2.0 * t);
    let x = (lean - afr) / (lean - rich);
    let fired = (0.0..=1.0).contains(&x) && r > FIRES_FROM;
    let x = x.clamp(0.0, 1.0);
    let eff = 1.0 - 2.0 * (x - BEST_MIX) * (x - BEST_MIX);
    let s = 0.02 * r;
    let curve = (4.0 * (s + 0.5) / ((s + 1.0) * (s + 1.0)) - 1.0).clamp(0.0, 1.0);
    let power = curve * eff;
    let q = if fired { fuel } else { 0.0 };
    mg.temp += q * HEAT / mg.heatcap;
    (afr, fired, q * power)
}

/// The common tail of `sub_14035BD80` (1.15.26 and 1.15.27), after
/// the manifold was heated and before its torque changes the crank.
fn finish_cylinder(e: &mut EIsland, mg: &MIsland, m: &mut Module, push: f32, damage_enabled: bool) {
    if damage_enabled && mg.temp > 115.0 {
        if m.heat_damage_cycle == 0 {
            m.damage = m.damage.saturating_add(1).min(50);
        }
        m.heat_damage_cycle = (m.heat_damage_cycle + 1) % 300;
    }
    if damage_enabled && m.damage >= 2 {
        m.fire = true;
    }
    cylinder_torque(e, push, m.damage);
}

fn cylinder_torque(e: &mut EIsland, push: f32, damage: u32) {
    // `v22 > 2`, damage 1..19 halves v61*80000; level 20 adds none.
    if e.rps > FIRES_FROM && damage < 20 {
        let force = if damage == 0 { PUSH } else { PUSH * 0.5 };
        e.rps += (push * force) / e.inertia;
    }
}

/// A cylinder's tick without infinite fuel (`sub_14035BD80`,
/// 0x14035C0AD..0x14035C8BE): its fuel from what its group's intake
/// manifolds hold, its oxygen from its air manifolds, boosted by their
/// islands' pressure, what burns pushed into the exhaust manifolds as far
/// as they have room - the burn's share - and every buffer of the group
/// evened out again. Its air-fuel ratio, whether it fired, its air and its
/// fuel. A damaged cylinder heats its exhausts toward twelve times the
/// group's temperature (0x14035C2D1..0x14035C2D7).
#[allow(clippy::too_many_arguments)]
fn fuelled(e: &EIsland, mg: &mut MIsland, voxels: f32, damage: u32, lists: &[Vec<u32>; 3], buffers: &mut [Volume], connections: &[[u32; 2]], pipes: &Option<(&mut [Slot], &mut [Volume])>) -> (f32, bool, f32, f32, f32) {
    let r = e.rps;
    let t = super::bounded(mg.temp / 100.0, 0.0, 1.0);
    let mut thr = mg.thr_fuel;
    if r > REV_LIMIT {
        thr = 0.0;
    }
    let most = (r * 0.000_004) * voxels;
    let air_most = ((r * 0.000_002_799_999_9) * voxels) / 60.0;
    let mut fuel = most * thr;
    let [intakes, airs, exhausts] = lists;
    let mut fuel_sum = summed(buffers, intakes);
    fuel = fuel.min(fuel_sum.vol[crate::fluid::DIESEL]);
    // The mean pressure of the air manifolds' islands.
    let mut mean = 0.0f32;
    if !airs.is_empty() {
        for &a in airs.iter() {
            let island = pipes.as_ref().and_then(|(slots, islands)| {
                let slot = slots.get(connections.get(a as usize)?[0] as usize)?;
                islands.get(slot.island as usize)
            });
            mean += island.map_or(0.0, |i| i.level());
        }
        mean /= airs.len() as f32;
    }
    let boost = mean * 0.009_999_999_8 + 1.0;
    let boost = if boost > 1.0 { boost.min(2.0) } else { 1.0 };
    let mut air_sum = summed(buffers, airs);
    let air = ((air_most * mg.thr_air) * boost).min(air_sum.vol[crate::fluid::OXYGEN]);
    let mut exhaust_sum = summed(buffers, exhausts);
    let share = fuel / most;
    let afr = ((air * 10.0) * 60.0) / NO_FUEL.max(fuel);
    let (lean, rich) = (t * 4.0 + 16.0, 12.0 - t * 2.0);
    let x = (lean - afr) / (lean - rich);
    let fired = !(x < 0.0 || x > 1.0 || r <= FIRES_FROM);
    let x = super::bounded(x, 0.0, 1.0);
    let eff = 1.0 - ((x - BEST_MIX) * (x - BEST_MIX) + (x - BEST_MIX) * (x - BEST_MIX));
    let mut burn = 0.0f32;
    if fired {
        let full = (fuel * 20.0) / 60.0;
        let hot = if damage != 0 { mg.temp * 12.0 } else { mg.temp };
        let moved = full.min(exhaust_sum.cap - exhaust_sum.total);
        pour(&mut fuel_sum, &mut exhaust_sum, fuel);
        pour(&mut air_sum, &mut exhaust_sum, air);
        // The oxygen burnt is forty times its CO2; the diesel is gone.
        exhaust_sum.vol[crate::fluid::CO2] += exhaust_sum.vol[crate::fluid::OXYGEN] * 40.0;
        exhaust_sum.vol[crate::fluid::DIESEL] = 0.0;
        exhaust_sum.vol[crate::fluid::OXYGEN] = 0.0;
        exhaust_sum.recount();
        if moved > 0.0 {
            for &x in exhausts.iter() {
                let b = &mut buffers[x as usize];
                b.temp += (hot - b.temp) * (share * 0.1);
            }
        }
        let moved = moved + 0.0;
        if moved > 0.0 {
            burn = super::bounded(moved / full + burn, 0.0, 1.0);
        }
    }
    share_out(&fuel_sum, buffers, intakes);
    share_out(&air_sum, buffers, airs);
    share_out(&exhaust_sum, buffers, exhausts);
    let s = r * 0.02;
    let curve = super::bounded(((s + 0.5) / ((s + 1.0) * (s + 1.0))) * 4.0 - 1.0, 0.0, 1.0);
    let power = curve * eff;
    let q = (if fired { 1.0 } else { 0.0 } * burn) * fuel;
    mg.temp += (q * HEAT) / mg.heatcap;
    (afr, fired, air, fuel, q * power)
}

/// A starter's tick: held, it spins itself toward 5 turns a second on
/// electricity and is coupled fully to the crank group; let go, it only
/// runs down.
pub fn starter(e: &mut EIsland, m: &mut Module, on: bool, electricity: &mut impl Electricity) {
    if on {
        let s = (STARTER_TARGET - e.rps).max(0.0);
        if s > 0.0 {
            m.own += electricity.consume(s * m.scale) * s;
        }
        couple(e, &mut m.own, m.inertia, 1.0);
    }
    m.own *= KEEP;
}

impl Module {
    /// A part as its definition makes it, in its groups.
    pub fn new(definition: &ComponentDefinition, (e, m): (u32, u32)) -> Module {
        let d = &definition.drive;
        let kind = definition.engine_module_type;
        let scale = match kind {
            ALTERNATOR => d.electric_magnitude * d.force_emitter_max_force * DRAW * DRAW,
            _ => d.electric_magnitude * d.engine_max_force * DRAW,
        };
        Module {
            kind,
            e,
            m,
            own: 0.0,
            clutch: 0.0,
            voxels: definition.voxels.len() as f32,
            inertia: d.engine_max_force,
            scale,
            electric: NONE,
            torque: NONE,
            fluid_slots: [NONE; 6],
            bool_in: 0,
            float_in: 0,
            float_out: 0,
            composite: 0,
            afr: 0.0,
            fired: false,
            fire: false,
            heat_damage_cycle: 0,
            position: [0.0; 3],
            damage: 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::Infinite;
    use super::*;

    /// Engine E1 of the note (C.4): one crankshaft and four
    /// `cylinder_straight`, at 20 degrees.
    fn e1() -> (EIsland, MIsland) {
        let e = EIsland { rps: 0.0, inertia: 1.0 + 0.7 + 4.0 * 0.6, frictionless: 0.0, temp: 20.0, fired: false, ms: (0, 1) };
        let m = MIsland { thr_fuel: 0.0, thr_air: 0.0, latch_fuel: 0.0, latch_air: 0.0, temp: 20.0, heatcap: 1.0 + 40.0 * 4.0, ambient: AMBIENT };
        (e, m)
    }

    fn starter_module() -> Module {
        Module { kind: STARTER, scale: 0.2 * 0.5 * 0.1, inertia: 0.5, ..Module::new(&ComponentDefinition::default(), (0, NONE)) }
    }

    fn friction(e: &mut EIsland) {
        e.rps *= 1.0 - FRICTION * (1.0 - e.frictionless / e.inertia);
    }

    /// `sub_14035BD80`: a starter, alternator, pump or temperature sensor
    /// without a crank group does nothing (the sensor leaves its output);
    /// a cylinder of type 2 has no tick; the manifold group drifts toward
    /// the air it was told of.
    #[test]
    fn parts_without_a_crank_group_and_the_silent_cylinder_do_nothing() {
        let mut engines = Engines::default();
        let (e, mg) = e1();
        engines.e.push(EIsland { rps: 10.0, ms: (0, 0), ..e });
        engines.m.push(MIsland { thr_fuel: 1.0, ..mg });
        let module = |kind: u32, e: u32, m: u32, at: u32| Module { kind, own: 3.0, float_out: at, ..Module::new(&ComponentDefinition::default(), (e, m)) };
        engines.modules = vec![module(STARTER, NONE, NONE, 0), module(ALTERNATOR, NONE, NONE, 0), module(PUMP, NONE, NONE, 0), module(SENSOR, NONE, NONE, 0), module(SILENT_CYLINDER, 0, 0, 0)];
        let (mut net, mut power) = (Net::default(), Grid::default());
        let mut numbers = [7.0f32; 2];
        let mut composites = [Composite::default(); 1];
        for i in 0..5 {
            engines.tick(i, &[true], &mut numbers, &mut composites, &mut net, &mut power);
        }
        assert!(engines.modules[..3].iter().all(|m| m.own == 3.0), "{:?}", engines.modules);
        assert_eq!((numbers[0], engines.e[0].rps, engines.m[0].temp), (7.0, 10.0, 20.0));
        engines.look_around(4, -10.0);
        engines.settle();
        assert!((engines.m[0].temp - (20.0 - 30.0 * AMBIENT_DRIFT)).abs() < 1e-5, "{}", engines.m[0].temp);
    }

    /// `sub_14035D950` writes all six original module types after their
    /// step B and before `sub_1403DC680` applies crank friction. A converter
    /// without a crank group leaves its output unchanged; the temperature
    /// sensor still writes in B.
    #[test]
    fn crankshafts_and_converters_tell_the_speed_in_step_c_before_friction() {
        let mut engines = Engines::default();
        let (e, _) = e1();
        engines.e.push(EIsland { rps: 12.5, inertia: 1.0, frictionless: 0.0, temp: 88.0, ms: (0, 0), ..e });
        let module = |kind: u32, e: u32, at: u32| Module { kind, float_out: at, ..Module::new(&ComponentDefinition::default(), (e, NONE)) };
        engines.modules = [0, 18, 19, 20, 24, 25].into_iter().enumerate().map(|(at, kind)| module(kind, 0, at as u32)).collect();
        engines.modules.push(module(25, NONE, 6));
        engines.modules.push(module(SENSOR, 0, 7));
        let mut numbers = [7.0f32; 8];
        let (mut net, mut power, mut composites) = (Net::default(), Grid::default(), [Composite::default(); 1]);
        for i in 0..engines.modules.len() as u32 {
            engines.tick(i, &[false], &mut numbers, &mut composites, &mut net, &mut power);
        }
        assert_eq!(&numbers[..6], &[7.0; 6], "RPS outputs are not written during step B");
        assert_eq!(numbers[7], 88.0, "the temperature sensor writes during step B");
        engines.post(&mut numbers, false);
        assert_eq!(&numbers[..7], &[12.5; 6].into_iter().chain([7.0]).collect::<Vec<_>>());
        engines.settle();
        assert_eq!(engines.e[0].rps, 12.375, "step C friction follows the component outputs");
        assert_eq!(&numbers[..6], &[12.5; 6], "the output retains the pre-friction speed");
    }

    /// Class-52 clutch step B: ramp engagement by at most 0.1, report the
    /// engine speed as demand, then pull the crank toward the speed settled
    /// on the torque island in step A (`sub_14035BD80`, case 3).
    #[test]
    fn a_modular_clutch_ramps_and_reads_the_solved_shaft_speed() {
        let mut engines = Engines::default();
        let (e, _) = e1();
        engines.e.push(EIsland { rps: 1.0, inertia: 4.1, ms: (0, 0), ..e });
        engines.modules.push(Module {
            kind: CLUTCHES[0],
            e: 0,
            torque: 0,
            float_in: 0,
            ..Module::new(&ComponentDefinition::default(), (0, NONE))
        });
        let mut net = Net::new(&[0], 1);
        net.islands[0].rps = 2.5;
        net.solve();
        assert_eq!(net.slots[0].flow, 2.5);
        let (mut numbers, mut composites, mut power) = ([0.5], [Composite::default(); 1], Grid::default());
        engines.tick(0, &[false], &mut numbers, &mut composites, &mut net, &mut power);
        assert_eq!(engines.modules[0].clutch, 0.1);
        assert_eq!(net.slots[0].mass, 0.41);
        assert_eq!(net.slots[0].demand, 1.0);
        assert_eq!(engines.e[0].rps, 1.15);
    }

    /// A cylinder's composite as the original writes it: air times 6000,
    /// fuel times 10 - their ratio the air-fuel ratio, 14 with infinite
    /// fuel - and the temperature; nothing while the crank stands.
    #[test]
    fn a_cylinder_tells_its_air_and_fuel() {
        let (mut e, mut mg) = e1();
        assert_eq!(flows(&e, &mg, 1.0), (0.0, 0.0));
        e.rps = 10.0;
        mg.thr_fuel = 0.5;
        let (air, fuel) = flows(&e, &mg, 1.0);
        assert!((fuel - 10.0 * FUEL * 0.5).abs() < 1e-9);
        assert!((air * 6000.0 / (fuel * 10.0) - 14.0).abs() < 1e-3, "{air} {fuel}");
    }

    /// `sub_14035D950` case 8: a coolant manifold reports its group's
    /// coolant once when it is over 210 degrees and mostly not water,
    /// and again only after it has been below 200.
    #[test]
    fn a_coolant_manifold_reports_boiled_coolant_once_until_it_cools() {
        let mut oil = Volume::empty(2.0);
        oil.vol[crate::fluid::OIL] = 1.0;
        oil.recount();
        oil.temp = 211.0;
        let mut latch = false;
        assert!(boil(&oil, &mut latch) && latch);
        assert!(!boil(&oil, &mut latch) && latch, "latched");
        oil.temp = 205.0;
        assert!(!boil(&oil, &mut latch) && latch, "not below 200 yet");
        oil.temp = 199.0;
        assert!(!boil(&oil, &mut latch) && !latch);
        // Water in it: `(1 - 1) / 1` is not above 0.2.
        let mut water = Volume::empty(2.0);
        water.vol[crate::fluid::WATER] = 1.0;
        water.recount();
        water.temp = 250.0;
        assert!(!boil(&water, &mut latch) && !latch);
        // At 210 exactly nothing happens.
        oil.temp = 210.0;
        assert!(!boil(&oil, &mut latch));
        // Through step C: queued with `vehicle_damage` only.
        let mut engines = Engines::default();
        engines.m.push(MIsland { thr_fuel: 0.0, thr_air: 0.0, latch_fuel: 0.0, latch_air: 0.0, temp: 20.0, heatcap: 1.0, ambient: 20.0 });
        oil.temp = 230.0;
        engines.fluid.coolant.push(oil);
        engines.fluid.boiled.push(false);
        engines.modules.push(Module::new(&ComponentDefinition { engine_module_type: COOLANT, ..Default::default() }, (NONE, 0)));
        engines.post(&mut [0.0], false);
        assert!(engines.queued.is_empty() && engines.fluid.boiled[0]);
        engines.fluid.boiled[0] = false;
        engines.post(&mut [0.0], true);
        assert_eq!(engines.queued, [0]);
    }

    /// The generic manifolds (13 corner, 14 straight, 15 T) have no case in
    /// step B (`sub_14035BD80`, `default: return`) nor step C
    /// (`sub_14035D950`); their binder only takes their `manifold_a/b/c`
    /// couplings, through which manifold groups grow.
    #[test]
    fn the_generic_manifolds_have_no_tick() {
        let mut engines = Engines::default();
        engines.m.push(MIsland { thr_fuel: 0.5, thr_air: 0.5, latch_fuel: 0.0, latch_air: 0.0, temp: 20.0, heatcap: 1.0, ambient: 20.0 });
        for kind in [13, 14, 15] {
            engines.modules.push(Module { float_out: 0, ..Module::new(&ComponentDefinition { engine_module_type: kind, ..Default::default() }, (NONE, 0)) });
        }
        let before = engines.clone();
        let (mut net, mut power, mut composites, mut numbers) = (Net::default(), Grid::default(), [Composite::default(); 1], [3.0f32; 1]);
        for i in 0..3 {
            engines.tick(i, &[true], &mut numbers, &mut composites, &mut net, &mut power);
        }
        engines.post(&mut numbers, true);
        assert_eq!((engines, numbers), (before, [3.0]));
    }

    #[test]
    fn a_starter_alone_turns_engine_e1_as_the_note_works_out() {
        let (mut e, _) = e1();
        let mut m = starter_module();
        // C.4, 1: tick 1 draws 0.05, the crank group is at 0.5435 and the
        // starter at 0.538; after step C the group too.
        struct Count(f32);
        impl Electricity for Count {
            fn consume(&mut self, amount: f32) -> f32 {
                self.0 += amount;
                1.0
            }
        }
        let mut drawn = Count(0.0);
        starter(&mut e, &mut m, true, &mut drawn);
        assert!((drawn.0 - 0.05).abs() < 1e-6 && (e.rps - 0.5435).abs() < 1e-4 && (m.own - 0.538).abs() < 1e-3, "{} {} {}", drawn.0, e.rps, m.own);
        friction(&mut e);
        assert!((e.rps - 0.538).abs() < 1e-3, "{}", e.rps);
        let mut seen = vec![e.rps];
        for _ in 0..2000 {
            starter(&mut e, &mut m, true, &mut Infinite);
            friction(&mut e);
            seen.push(e.rps);
        }
        eprintln!("physics: starter alone on engine E1: {:.3} rps after a tick (note 0.538), {:.3?} after ticks 2 - 5 (note 1.02 1.45 1.82 2.15), levelling at {:.3} (note 4.58)", seen[0], &seen[1..5], seen[2000]);
        // The note's are from its rounded recurrence; the exact one gives
        // 1.013, 1.432, 1.801, 2.128.
        for (got, note) in seen[1..5].iter().zip([1.02, 1.45, 1.82, 2.15]) {
            assert!((got - note).abs() < 0.03, "{seen:?}");
        }
        assert!((seen[2000] - 4.58).abs() < 0.02, "{}", seen[2000]);
        // Without electricity it does nothing.
        let (mut e, _) = e1();
        let mut m = starter_module();
        starter(&mut e, &mut m, true, &mut super::super::Unpowered);
        assert_eq!((e.rps, m.own), (0.0, 0.0));
    }

    #[test]
    fn four_cylinders_at_full_throttle_add_what_the_note_gives() {
        // C.4, 2: at 10 rps, full throttle, 20 degrees: +0.732 each.
        let (mut e, mut mg) = e1();
        e.rps = 10.0;
        mg.thr_fuel = 1.0;
        let mut steps = Vec::new();
        for _ in 0..4 {
            let before = e.rps;
            let (afr, fired) = cylinder(&mut e, &mut mg, 1.0, 0);
            assert!(fired && (afr - 14.0).abs() < 1e-3, "{afr}");
            steps.push(e.rps - before);
        }
        eprintln!("physics: four cylinders at 10 rps, full throttle: +{:.4?} rps (note 0.732 each)", steps);
        // Each takes the speed the one before left: the first adds the
        // note's 0.732, the later ones more (the note's +2.93 for four is
        // 4 x 0.732; one after the other they add 3.22).
        assert!((steps[0] - 0.732).abs() < 1e-3, "{steps:?}");
        assert!(steps.windows(2).all(|w| w[1] > w[0]) && (steps.iter().sum::<f32>() - 3.22).abs() < 0.01, "{steps:?}");
        // No fire below 2 rps, nor without a throttle; nothing above 60.
        for (rps, thr) in [(1.9, 1.0), (10.0, 0.0), (60.5, 1.0)] {
            let (mut e, mut mg) = e1();
            e.rps = rps;
            mg.thr_fuel = thr;
            let (_, fired) = cylinder(&mut e, &mut mg, 1.0, 0);
            assert!(!fired && e.rps == rps && mg.temp == 20.0, "{rps} {thr}");
        }
        // C.4, 3: heat at 60 rps, full throttle: +0.0358 degrees a tick
        // for four.
        let (mut e, mut mg) = e1();
        mg.thr_fuel = 1.0;
        for _ in 0..4 {
            e.rps = 60.0;
            cylinder(&mut e, &mut mg, 1.0, 0);
        }
        eprintln!("physics: four cylinders at 60 rps: {:.4} degrees a tick (note 0.0358)", mg.temp - 20.0);
        assert!((mg.temp - 20.0 - 0.0358).abs() < 2e-4, "{}", mg.temp);
    }

    /// `sub_14035BD80` (1.15.26) / the matching 1.15.27 cylinder tick:
    /// damage 1..19 halves combustion torque; at 20 it adds none.  The
    /// fire-state field is independent of successful combustion.
    #[test]
    fn cylinder_damage_halves_then_stops_its_crank_torque() {
        let run = |damage| {
            let mut engines = Engines::default();
            let (e, mg) = e1();
            engines.e.push(EIsland { rps: 10.0, ..e });
            engines.m.push(MIsland { thr_fuel: 1.0, ..mg });
            engines.modules.push(Module { kind: CYLINDERS[0], voxels: 1.0, damage,
                ..Module::new(&ComponentDefinition::default(), (0, 0)) });
            let (mut net, mut power) = (Net::default(), Grid::default());
            let mut composites = [Composite::default(); 1];
            engines.tick(0, &[false], &mut [0.0], &mut composites, &mut net, &mut power);
            assert!(engines.modules[0].fired);
            engines.e[0].rps
        };
        let healthy = run(0);
        let damaged = run(1);
        let nearly_broken = run(19);
        let broken = run(20);
        assert!(healthy > damaged && damaged > 10.0, "{healthy} {damaged}");
        assert_eq!(damaged, nearly_broken);
        assert_eq!(broken, 10.0);
        assert!(((healthy - 10.0) - 2.0 * (damaged - 10.0)).abs() < 0.000_002);
    }

    #[test]
    fn damaged_cylinder_latches_fire_only_when_both_rules_allow_it() {
        let run = |damage, fire_allowed| {
            let mut engines = Engines::default();
            let (e, mg) = e1();
            engines.e.push(EIsland { rps: 10.0, ..e });
            engines.m.push(MIsland { thr_fuel: 1.0, ..mg });
            engines.modules.push(Module { kind: CYLINDERS[0], voxels: 1.0, damage,
                ..Module::new(&ComponentDefinition::default(), (0, 0)) });
            let (mut net, mut power) = (Net::default(), Grid::default());
            let mut composites = [Composite::default(); 1];
            engines.tick_with(0, &[false], &mut [0.0], &mut composites,
                &mut net, &mut power, None, true, fire_allowed);
            engines.modules[0]
        };
        assert!(!run(1, true).fire);
        assert!(!run(2, false).fire);
        let burning = run(2, true);
        assert!(burning.fire && burning.fired);
    }

    /// 1.15.27 `sub_14035BD80`: a hot manifold increments cylinder
    /// damage at counter 0, then once every 300 eligible ticks. At level
    /// 2 its separate fire flag latches, even with no combustion.
    #[test]
    fn hot_cylinder_accumulates_damage_before_its_fire_flag() {
        let mut engines = Engines::default();
        let (e, mg) = e1();
        engines.e.push(e);
        engines.m.push(MIsland { temp: 120.0, ..mg });
        engines.modules.push(Module { kind: CYLINDERS[0], voxels: 1.0,
            ..Module::new(&ComponentDefinition::default(), (0, 0)) });
        let (mut net, mut power) = (Net::default(), Grid::default());
        let mut composites = [Composite::default(); 1];
        let mut tick = |engines: &mut Engines, allowed| {
            engines.tick_with(0, &[false], &mut [0.0], &mut composites,
                &mut net, &mut power, None, true, allowed);
        };
        tick(&mut engines, false);
        assert_eq!(engines.modules[0].damage, 0);
        tick(&mut engines, true);
        assert_eq!((engines.modules[0].damage, engines.modules[0].heat_damage_cycle,
            engines.modules[0].fire, engines.modules[0].fired), (1, 1, false, false));
        for _ in 0..299 {
            tick(&mut engines, true);
        }
        assert_eq!((engines.modules[0].damage, engines.modules[0].heat_damage_cycle), (1, 0));
        tick(&mut engines, true);
        assert_eq!((engines.modules[0].damage, engines.modules[0].heat_damage_cycle,
            engines.modules[0].fire), (2, 1, true));
    }

    #[test]
    fn an_alternator_charges_by_its_own_speed() {
        // D.2: alternator (0.05, 100) at 20 turns a second: 0.0357 a tick.
        let scale = 0.05 * 100.0 * 0.1 * 0.1;
        let (charge, _) = crate::drive::power::generate(scale, 20.0, false);
        eprintln!("physics: alternator at 20 rps: {charge:.4} a tick (note 0.0357)");
        assert!((charge - 0.05 * 20.0 * (20.0 / 560.0)).abs() < 1e-6);
        // At clutch 1 it is pulled toward the crank group's speed.
        let (mut e, _) = e1();
        e.rps = 20.0;
        let mut own = 0.0;
        couple(&mut e, &mut own, 0.5, 1.0);
        assert!(own > 17.0 && e.rps < 20.0, "{own} {}", e.rps);
    }

    /// `sub_1403AFE50` (v1.15.33): a damaged starter does not turn the
    /// engine, a damaged alternator takes its speed and charges nothing, a
    /// damaged pump is no longer driven.
    #[test]
    fn a_damaged_starter_alternator_and_pump_do_nothing_for_the_engine() {
        for damage in [0, 1] {
            let (e, m) = e1();
            let mut engines = Engines { e: vec![e], m: vec![m], ..Engines::default() };
            let alternator = Module { kind: ALTERNATOR, scale: 0.05, own: 20.0, ..starter_module() };
            let pump = Module { kind: PUMP, own: 3.0, ..starter_module() };
            engines.modules = vec![starter_module(), alternator, pump];
            let mut power = Grid::default();
            let (battery, wire) = (power.add_slot(true, 0.0, 100.0), power.add_slot(false, 0.0, 0.0));
            power.wire(&[(battery, wire)]);
            power.infinite = true;
            engines.modules[1].electric = wire;
            for module in &mut engines.modules {
                module.damage = damage;
            }
            power.begin();
            for i in 0..3 {
                engines.tick(i, &[true], &mut [0.0], &mut [Composite::default()], &mut Net::default(), &mut power);
            }
            let [starter, alternator, pump] = [0, 1, 2].map(|i| engines.modules[i].own);
            let charge = power.store(battery).unwrap().charge;
            assert_eq!((starter > 0.0, charge > 0.0, pump != 3.0), (damage == 0, damage == 0, damage == 0), "{damage}: {starter} {charge} {pump}");
            assert!(alternator < 20.0, "it turns slower either way");
        }
    }

    #[test]
    fn an_unloaded_engine_runs_up_to_its_rev_limit_and_hunts_there() {
        let (mut e, mut mg) = e1();
        let mut m = starter_module();
        let mut most: f32 = 0.0;
        for tick in 0..1200 {
            mg.latch_fuel = 1.0;
            starter(&mut e, &mut m, tick < 120, &mut Infinite);
            for _ in 0..4 {
                cylinder(&mut e, &mut mg, 1.0, 0);
            }
            friction(&mut e);
            mg.thr_fuel = mg.latch_fuel;
            most = most.max(e.rps);
        }
        eprintln!("physics: engine E1 run up at full throttle: at most {most:.2} rps, now {:.2}, {:.1} degrees", e.rps, mg.temp);
        assert!(most > 60.0 && most < 66.0 && e.rps > 55.0, "{most} {}", e.rps);
    }

    /// Without infinite fuel (`sub_14035BD80`, 0x14035C0AD..): a cylinder
    /// takes its diesel from its intake manifolds and its oxygen from its
    /// air manifolds, boosted by their islands' pressure (60 atm: 1.6), and
    /// at 100 degrees (window 10 .. 20) an air-fuel ratio of 11.2 fires;
    /// what burns is CO2 in the exhaust. With nothing in the intake it does
    /// not fire.
    #[test]
    fn a_cylinder_burns_what_its_manifolds_hold() {
        let run = |diesel: f32, damage: u32| {
            let mut engines = Engines::default();
            let (e, mg) = e1();
            engines.e.push(EIsland { rps: 10.0, ..e });
            engines.m.push(MIsland { thr_fuel: 1.0, thr_air: 1.0, temp: 100.0, ..mg });
            let mut coolant = Volume::empty(10.0);
            coolant.vol[crate::fluid::WATER] = 10.0;
            coolant.total = 10.0;
            engines.fluid.coolant.push(coolant);
            engines.fluid.wear.push(0.0);
            engines.fluid.coolers.push(0);
            let module = |kind: u32| Module { kind, voxels: 1.0, ..Module::new(&ComponentDefinition::default(), (0, 0)) };
            engines.modules = vec![module(INTAKE), module(AIR), module(10), module(1)];
            engines.modules[3].damage = damage;
            let mut buffers: Vec<Volume> = [INTAKE, AIR, 10, 1].iter().map(|k| Volume::empty(buffer_capacity(*k))).collect();
            buffers[0].vol[crate::fluid::DIESEL] = diesel;
            buffers[1].vol[crate::fluid::OXYGEN] = 0.1;
            buffers.iter_mut().for_each(|b| b.recount());
            engines.fluid.buffers = buffers;
            engines.fluid.pipes = vec![[NONE; 2], [0, NONE], [NONE; 2], [NONE; 2]];
            let mut island = Volume::empty(4.0);
            island.vol[crate::fluid::OXYGEN] = 4.0;
            island.total = 4.0;
            let (mut slots, mut islands) = (vec![crate::fluid::Slot { island: 0, ..Default::default() }], vec![island]);
            let (mut net, mut power) = (Net::default(), Grid::default());
            let mut composites = [Composite::default(); 1];
            engines.tick_with(3, &[false], &mut [0.0; 1], &mut composites, &mut net, &mut power, Some((&mut slots[..], &mut islands[..])), false, false);
            engines
        };
        let fed = run(1.0, 0);
        let (fuel, air) = (10.0 * 4e-6, 10.0 * 2.8e-6 / 60.0 * 1.6);
        let m = fed.modules[3];
        eprintln!("physics: cylinder on its manifolds: fired {}, air-fuel {:.3} (11.2), intake {:.7}, exhaust CO2 {:.8} ({:.8})", m.fired, m.afr, fed.fluid.buffers[0].vol[1], fed.fluid.buffers[2].vol[4], 40.0 * air);
        assert!(m.fired && (m.afr - 11.2).abs() < 1e-3, "{m:?}");
        assert!((fed.fluid.buffers[0].vol[crate::fluid::DIESEL] - (1.0 - fuel)).abs() < 1e-6);
        assert!((fed.fluid.buffers[1].vol[crate::fluid::OXYGEN] - (0.1 - air)).abs() < 1e-7);
        assert!((fed.fluid.buffers[2].vol[crate::fluid::CO2] - 40.0 * air).abs() < 1e-7 && fed.fluid.buffers[2].vol[crate::fluid::DIESEL] == 0.0);
        assert!(fed.e[0].rps > 10.0 && fed.m[0].temp > 100.0);
        let hurt = run(1.0, 1);
        let broken = run(1.0, 20);
        assert!(fed.e[0].rps > hurt.e[0].rps && hurt.e[0].rps > 10.0);
        assert_eq!(broken.e[0].rps, 10.0);
        assert!(hurt.modules[3].fired && broken.modules[3].fired);
        let dry = run(0.0, 0);
        assert!(!dry.modules[3].fired && dry.e[0].rps == 10.0);
    }

    /// Step C (`sub_1403DC680`): the coolant, ten units of water at 20
    /// degrees, takes 4 % of the difference a tick and the group gives up
    /// `10 / heatcap` of that.
    #[test]
    fn the_coolant_trades_heat_with_the_group() {
        let mut engines = Engines::default();
        let (e, mg) = e1();
        engines.e.push(EIsland { ms: (0, 0), ..e });
        engines.m.push(MIsland { temp: 120.0, ambient: 120.0, ..mg });
        let mut coolant = Volume::empty(10.0);
        coolant.vol[crate::fluid::WATER] = 10.0;
        coolant.total = 10.0;
        engines.fluid.coolant.push(coolant);
        engines.fluid.wear.push(0.0);
        engines.fluid.coolers.push(0);
        engines.settle();
        let k = 0.04f32;
        assert!((engines.m[0].temp - (120.0 - 10.0 / 161.0 * k * 100.0)).abs() < 1e-3, "{}", engines.m[0].temp);
        assert!((engines.fluid.coolant[0].temp - (20.0 + k * 100.0)).abs() < 1e-4, "{}", engines.fluid.coolant[0].temp);
    }

    /// The facing codes of `sub_1402368E0`: a definition without mirror
    /// flags gives each orientation its own code.
    #[test]
    fn node_codes_follow_the_orientation() {
        assert_eq!((0..6).map(|o| node_code(o, 0)).collect::<Vec<_>>(), [0, 1, 2, 3, 4, 5]);
        assert_eq!(node_code(4, 4), 5);
        assert_eq!(node_code(2, 2), 3);
    }

    /// Fluid port facings selected by the type-3 node lookups in
    /// `sub_140353F10` (cases 6, 8, 9, 10, 11, 12 and 28).
    #[test]
    fn modular_fluid_ports_match_the_class_52_binder() {
        let cases = [
            (PUMP, [Some(5), Some(0)]),
            (COOLANT, [Some(4), Some(5)]),
            (INTAKE, [Some(4), None]),
            (AIR, [Some(4), None]),
            (10, [Some(5), None]),
            (11, [Some(2), None]),
            (12, [Some(5), Some(4)]),
        ];
        for (kind, expected) in cases {
            assert_eq!(pipe_codes(kind), expected, "module type {kind}");
        }
    }
}
