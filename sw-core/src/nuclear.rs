//! Reactors: class 54 (`c_scene_vehicle_component_nuclear`, vtable
//! 0x14095A610), one class for the fuel assembly, the fuel rod and the
//! control rod (`nuclear_component_type`, def+11416: 0, 1, 2).
//! `reference/notes/steam.md` 4 has what was read.
//!
//! * The binder (`sub_14032FFF0`, vt+24) gives each part two number
//!   outputs (`comp+328`, value `+352`; `+384`), an on/off input (`+440`,
//!   value `+464`: an assembly's "Release Fuel Rod") and a number input
//!   (`+472`, value `+496`: a control rod's "Insertion Target").
//! * Each tick every part does what its type does (vt+856,
//!   `sub_140330460`, [`Nuclear::tick`]); afterwards an assembly hands its
//!   rod the reaction it worked out (vt+864, `sub_140331580`,
//!   [`Nuclear::after`]).
//!
//! An assembly works only on the part it holds (`comp+1176`, both ways).
//! Every class-54 part is a connector of the vehicle manager's scan
//! (`sub_14045B0D0`, its second half): free parts that grip (`+1240`)
//! lock together when their connector points and four side points meet,
//! and an assembly that stops gripping lets go. The world's side of that
//! is `sw-server`'s (`physics/connection.rs`); here are what the scan reads
//! ([`Part::mount`], [`Part::grip`]) and what a lock or a release does
//! ([`Nuclear::lock`], [`Nuclear::release`], `sub_140331650`,
//! `sub_140457270`). A part that is held by one of another vehicle is not
//! worked out (the parts' links are places in one vehicle's list).
//! At a vehicle's first spawn a fuel rod gets its fuel from `fuel_spawn`
//! ([`Nuclear::fill_fuel`], `sub_1404E45B0`).
//! A part's hull compartment (`comp+1056`, the volume the hull generator
//! finds at its voxel plus its +y, vt+424) is seeded at the first spawn
//! with its body's sample (`sub_1403C8E40`), is what a fuel rod's air
//! drifts toward, and shares heat with an assembly's rod through the
//! liquid in it ([`Room`]).
//! What a fuel rod does to the world around it, its heat zone, its
//! radiation and the contamination its damage leaves, is
//! [`crate::hazards`]. Not ported: the fire it starts, and the sounds.

use std::cell::Cell;
use crate::hash::HashMap;
use std::sync::Arc;

use crate::blueprint::Blueprint;
use crate::definition::{Catalog, ComponentDefinition};
use crate::drive::BodyFrame;
use crate::fluid::Volume;
use crate::steam::Blend;

pub const CLASS_NUCLEAR: u32 = 54;

/// `nuclear_component_type`s (`rom/data/definitions`).
pub const ASSEMBLY: u32 = 0;
pub const FUEL_ROD: u32 = 1;
pub const CONTROL_ROD: u32 = 2;

/// No place, no part.
pub const NONE: u32 = u32::MAX;

/// One part of a reactor.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    pub kind: u32,
    /// `def+184`.
    pub voxels: u32,
    /// `comp+8`, 0 to 50 ([`Part::set_damage`]).
    pub damage: u32,
    /// `fuel_spawn` (`comp+1048`, 1 when left out, bounded to 0..1 by the
    /// reader). What reads it was not found.
    pub fuel_spawn: f32,
    /// The places of its two number outputs, its on/off input and its
    /// number input in the vehicle's lists of values.
    pub outputs: [u32; 2],
    pub release: u32,
    pub target: u32,
    /// `temp` (+1064), `react` (+1068), `react_next` (+1072), `insert`
    /// (+1076), `fuel_factor` (+1080), `fire` (+1105): the state's.
    pub temp: f32,
    pub react: f32,
    pub react_next: f32,
    pub insert: f32,
    pub fuel_factor: f32,
    pub fire: bool,
    /// `comp+1104`: set when it is first damaged, cleared with the fire
    /// when it is repaired; its step C clears it and puts the part on the
    /// list of what catches fire (`Logic::gather_ignitions`).
    pub damaged: bool,
    /// `comp+1108`: ticks over 1500 degrees, counted to 300.
    pub overheat: u32,
    /// `comp+1240`: whether it takes part in the scan as a free end. The
    /// constructor sets it (`sub_1403721B0`); only an
    /// assembly's tick changes it (undamaged and not told to release its
    /// rod), so rods and control rods keep it.
    pub grip: bool,
    /// Its connector as the scan sees it: the point `magnet_offset`, the
    /// four side points of `connector_type` 0 and the axes, in the grid
    /// (`crate::logic::connector::Connector::new`). `None` for a part made
    /// without its component.
    pub mount: Option<crate::logic::connector::Connector>,
    /// What it drifts toward (`+1128`).
    pub blend: Blend,
    /// `comp+1176`: an assembly's rod, a rod's assembly, as places in
    /// [`Nuclear::parts`]; [`NONE`] for none.
    pub core: u32,
    /// The parts its `control_rod` couplings are joined to, in its
    /// couplings' order (`comp+504`, 24-byte entries, the part at `+16`).
    pub neighbours: Vec<u32>,
    /// Where it is, from the origin of the vehicle's grid.
    pub position: [f32; 3],
    /// Its voxel (`comp+24..32`) and its +y in the body (`comp+60..68`,
    /// the rotation's second column, not mirrored).
    pub voxel: [i32; 3],
    pub up: [i32; 3],
    /// Its body in the vehicle's document.
    pub body: u32,
    /// What its damage left at its place and [`crate::hazards`] has not
    /// taken yet.
    pub spilt: f32,
    /// Its body's centre of mass from the origin of the grid
    /// ([`Nuclear::set_centre`]): what its places are taken from.
    pub centre: [f32; 3],
    /// Its hull compartment (`comp+1056`): an index into the vehicle's
    /// compartments, [`NONE`] for none.
    pub compartment: u32,
    /// A stand-in for a part of another vehicle that a part of this one
    /// holds ([`Nuclear::add_guest`]): it is not ticked, and the world keeps
    /// it and the part it stands for alike.
    pub guest: bool,
    /// The state's writer bounds the five numbers after it has written
    /// them (`sub_140332560`, 0x140332974..0x140332A92); set by a write,
    /// the bound is put on the live part before its next tick.
    clamp_due: Cell<bool>,
}

impl Part {
    /// The world height of the point `n` voxels up its +y from its voxel
    /// (0x1403312A8..0x1403313D6): `(voxel + n up) 0.25 - com` in f32,
    /// through the body's matrix in f64, narrowed to f32. The frame is
    /// about the grid's origin: the centre of mass is added back in f64.
    fn end_height(&self, frame: &BodyFrame, n: i32) -> f32 {
        let p: [f64; 3] = [0, 1, 2].map(|i| f64::from((self.voxel[i] + n * self.up[i]) as f32 * 0.25 - self.centre[i]) + f64::from(self.centre[i]));
        let a = &frame.axes;
        (((p[0] * f64::from(a[0][1]) + p[1] * f64::from(a[1][1])) + p[2] * f64::from(a[2][1])) + frame.centre[1]) as f32
    }

    /// Where it is in the world (the fuel rod's `v139`, 0x14033070A..):
    /// `0.25 voxel - com` through the body's matrix.
    pub fn world(&self, frame: &BodyFrame) -> [f64; 3] {
        let p: [f64; 3] = [0, 1, 2].map(|i| f64::from(self.voxel[i] as f32 * 0.25 - self.centre[i]) + f64::from(self.centre[i]));
        let a = &frame.axes;
        [0, 1, 2].map(|k| ((p[0] * f64::from(a[0][k]) + p[1] * f64::from(a[1][k])) + p[2] * f64::from(a[2][k])) + frame.centre[k])
    }

    /// A part as bound: everything 0 but the blend, which starts at 20
    /// degrees as the steam parts' does **[I]**, and the grip, which the
    /// constructor sets.
    pub fn new(definition: &ComponentDefinition, fuel_spawn: f32) -> Part {
        Part {
            kind: definition.nuclear_component_type,
            voxels: definition.voxels.len() as u32,
            damage: 0,
            fuel_spawn: fuel_spawn.max(0.0).min(1.0),
            outputs: [NONE; 2],
            release: NONE,
            target: NONE,
            temp: 0.0,
            react: 0.0,
            react_next: 0.0,
            insert: 0.0,
            fuel_factor: 0.0,
            fire: false,
            damaged: false,
            overheat: 0,
            grip: true,
            mount: None,
            blend: Blend::default(),
            core: NONE,
            neighbours: Vec::new(),
            position: [0.0; 3],
            voxel: [0; 3],
            up: [0; 3],
            body: 0,
            spilt: 0.0,
            centre: [0.0; 3],
            compartment: NONE,
            guest: false,
            clamp_due: Cell::new(false),
        }
    }

    /// The damage model sets a part's damage (vt+32, `sub_140330420`)
    /// **[D]**: at most 50; first damaged, it is marked; set to none, it
    /// loses the mark and its fire.
    pub fn set_damage(&mut self, damage: u32) {
        if damage == 0 {
            self.damaged = false;
            self.fire = false;
        } else if self.damage == 0 {
            self.damaged = true;
        }
        self.damage = damage.min(50);
    }

    fn settle_clamps(&mut self) {
        if self.clamp_due.replace(false) {
            self.bound();
        }
    }

    /// `sub_140332560` after it has written the state **[D]**: an infinite
    /// value (`_fdclass == 1`) becomes 0, any other is bounded by `fminf`
    /// then `fmaxf` (NaN goes to the top).
    fn bound(&mut self) {
        let b = |x: f32, low: f32, high: f32| if x.is_infinite() { 0.0 } else { x.min(high).max(low) };
        self.temp = b(self.temp, -273.0, 100000.0);
        self.react = b(self.react, 0.0, 50.0);
        self.react_next = b(self.react_next, 0.0, 50.0);
        self.insert = b(self.insert, 0.0, 1.0);
        self.fuel_factor = b(self.fuel_factor, 0.0, 1.0);
    }
}

/// What a part's tick works with besides the parts.
pub struct Around<'a> {
    pub bools: &'a [bool],
    pub numbers: &'a mut [f32],
    /// The game's settings: `engine_overheating` (+53), `vehicle_damage`
    /// (+74).
    pub overheating: bool,
    pub vehicle_damage: bool,
    /// The temperature around the part, when it is a tick to look
    /// (`elapsed & 0xF == 0`, `sub_140224EA0`); `None` otherwise.
    pub ambient: Option<f32>,
    /// Its body's place in the world (`a5`), when it has one.
    pub frame: Option<&'a BodyFrame>,
    /// The hull compartment of the part that ticks, when it has one.
    pub room: Option<Room<'a>>,
}

/// A hull compartment as a reactor part sees it (`Cv`): its volume
/// (`Cv+48`: `+56` the capacity, `+112` the total, `+116` the temperature,
/// `+120` the radiation) and the world heights of its cell box (`Cv+36`,
/// `Cv+40`, which the body's buoyancy writes every tick, `sub_14039C300`).
pub struct Room<'a> {
    pub v: &'a mut Volume,
    pub floor: f32,
    pub top: f32,
}

/// What a stand-in of a part of another vehicle is given before its
/// holder's vehicle ticks ([`Nuclear::add_guest`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GuestState {
    pub kind: u32,
    pub temp: f32,
    pub react: f32,
    pub react_next: f32,
    pub insert: f32,
    pub fuel_factor: f32,
}

/// The reactors of one vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Nuclear {
    pub parts: Vec<Part>,
    /// A rod's own tick damaged it: the vehicle's damage is to be told.
    pub struck: bool,
    /// Which part a component of a body is.
    of: HashMap<(usize, usize), u32>,
}

fn set(numbers: &mut [f32], place: u32, value: f32) {
    if let Some(n) = numbers.get_mut(place as usize) {
        *n = value;
    }
}

fn clamp(x: f32, low: f32, high: f32) -> f32 {
    x.max(low).min(high)
}

impl Nuclear {
    /// The fuel rods' uranium a workbench return gives the tile
    /// (`sub_1405FD1D0`, only without `infinite_money`): each rod (nuclear
    /// type 1) adds `(int)ceilf(voxels * fuel_factor)`, signed. The rods
    /// are left as they are: the original clears nothing of them.
    pub fn take_warehouse_uranium(&mut self) -> u32 {
        self.parts.iter().filter(|part| part.kind == FUEL_ROD && !part.guest).fold(0u32, |sum, part| {
            let fuel = (part.voxels as i32 as f32 * part.fuel_factor).ceil() as i32;
            sum.wrapping_add(fuel as u32)
        })
    }

    /// The first-spawn fuel of [`Nuclear::fill_fuel`] for a player's
    /// workbench spawn that pays (`sub_1404E45B0` with its stock gate):
    /// each rod takes `min(stock, n)` (signed) of the tile's uranium
    /// (`+52`), `n = (int)(voxels * fuel_spawn)`, its `fuel_factor` set to
    /// what it got over its voxels when that is not 0. Returns whether any
    /// rod asked for more than was left.
    pub fn fill_fuel_from(&mut self, stock: &mut u32) -> bool {
        let mut short = false;
        for part in self.parts.iter_mut().filter(|p| p.kind == FUEL_ROD && !p.guest) {
            let voxels = part.voxels as i32;
            let n = (voxels as f32 * part.fuel_spawn) as i32;
            let mut take = *stock as i32;
            if take < n {
                short = true;
            }
            if take > n {
                take = n;
            }
            if take != 0 {
                part.fuel_factor = take as f32 / voxels as f32;
                *stock = (*stock as i32).wrapping_sub(take) as u32;
            }
        }
        short
    }

    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
    }

    /// Adds a part made for the component `component` of body `body`.
    pub fn push(&mut self, body: usize, component: usize, mut part: Part) -> u32 {
        part.body = body as u32;
        self.parts.push(part);
        let index = self.parts.len() as u32 - 1;
        self.of.insert((body, component), index);
        index
    }

    /// Gives the parts of a body its centre of mass from the origin of the
    /// grid.
    pub fn set_centre(&mut self, body: usize, centre: [f32; 3]) {
        for (&(b, _), &at) in &self.of {
            if b == body {
                if let Some(p) = self.parts.get_mut(at as usize) {
                    p.centre = centre;
                }
            }
        }
    }

    /// Links the part made for a component to its hull compartment.
    pub fn bind_compartment(&mut self, body: usize, component: usize, compartment: u32) {
        if let Some(&at) = self.of.get(&(body, component)) {
            self.parts[at as usize].compartment = compartment;
        }
    }

    /// Joins every part to the parts its couplings reach, in its
    /// couplings' order, once all are there.
    pub fn join(&mut self, plan: &Blueprint, catalog: &mut Catalog) {
        if self.parts.is_empty() {
            return;
        }
        for (b, body) in plan.bodies.iter().enumerate() {
            if !(0..body.components.len()).any(|c| self.of.contains_key(&(b, c))) {
                continue;
            }
            let kinds: Vec<Option<Arc<ComponentDefinition>>> = body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect();
            let joined = crate::steam::joined_couplings(body, &kinds);
            for (c, couplings) in joined.iter().enumerate() {
                let Some(&me) = self.of.get(&(b, c)) else { continue };
                let neighbours = couplings.iter().flatten().filter_map(|other| self.of.get(&(b, *other)).copied()).collect();
                self.parts[me as usize].neighbours = neighbours;
            }
        }
    }

    /// Two parts lock (`sub_140331650`, its start) **[D]**:
    /// when `a` holds nothing, it holds `b` and `b` holds `a` - whatever
    /// their types. Returns whether they locked. The constraint the host
    /// makes between their bodies is the caller's.
    pub fn lock(&mut self, a: u32, b: u32) -> bool {
        if a == b || self.parts.get(a as usize).map_or(true, |p| p.core != NONE) || b as usize >= self.parts.len() {
            return false;
        }
        self.parts[a as usize].core = b;
        self.parts[b as usize].core = a;
        true
    }

    /// A part lets go of what it holds, and that of it (the class-54 branch
    /// of `sub_140457270`) **[D]**. Returns the
    /// part it held.
    pub fn release(&mut self, a: u32) -> Option<u32> {
        let core = self.parts.get(a as usize)?.core;
        let other = self.parts.get_mut(core as usize)?;
        other.core = NONE;
        self.parts[a as usize].core = NONE;
        Some(core)
    }

    /// A part of this vehicle, `holder`, locks with a part of another
    /// vehicle: a stand-in for that one is made (or a stand-in that is no
    /// longer used is taken again), `holder` holds it and it holds
    /// `holder`. The original's two parts point at each other across the
    /// vehicles; here the world copies the other part into the stand-in
    /// before this vehicle ticks and copies back what this vehicle's ticks
    /// wrote into it ([`Nuclear::guest_state`], [`Nuclear::set_guest`]).
    /// Returns the stand-in's place, `None` when `holder` holds something.
    pub fn add_guest(&mut self, holder: u32, other: &Part) -> Option<u32> {
        if self.parts.get(holder as usize)?.core != NONE {
            return None;
        }
        let mut stand_in = other.clone();
        stand_in.guest = true;
        stand_in.core = holder;
        stand_in.neighbours.clear();
        stand_in.mount = None;
        let at = match self.parts.iter().position(|p| p.guest && p.core == NONE) {
            Some(free) => {
                self.parts[free] = stand_in;
                free as u32
            }
            None => {
                self.parts.push(stand_in);
                self.parts.len() as u32 - 1
            }
        };
        self.parts[holder as usize].core = at;
        Some(at)
    }

    /// What the world copies of a part into its stand-in in another
    /// vehicle: everything the holder's tick reads of it.
    pub fn guest_state(&self, part: u32) -> Option<GuestState> {
        let p = self.parts.get(part as usize)?;
        Some(GuestState { kind: p.kind, temp: p.temp, react: p.react, react_next: p.react_next, insert: p.insert, fuel_factor: p.fuel_factor })
    }

    /// Puts what the world copied into a stand-in.
    pub fn set_guest(&mut self, at: u32, state: GuestState) {
        if let Some(p) = self.parts.get_mut(at as usize).filter(|p| p.guest) {
            (p.kind, p.temp, p.react, p.react_next, p.insert, p.fuel_factor) =
                (state.kind, state.temp, state.react, state.react_next, state.insert, state.fuel_factor);
        }
    }

    /// What a holder's tick (an assembly's, case 0) writes into the part it
    /// holds: `react_next` (+1072, 0x14033112F..0x1403312A5) and, when it
    /// shares heat with its compartment, `temp` (+1064, 0x1403314C1),
    /// which the world copies back to that part. Its `react` the original
    /// sets only in the assembly's vt+864, after every vehicle's tick: that
    /// is the stand-in of the assembly in the part's own vehicle
    /// ([`Nuclear::after`]).
    pub fn written(&self, at: u32) -> Option<(f32, f32)> {
        self.parts.get(at as usize).map(|p| (p.react_next, p.temp))
    }

    /// The world puts back what another vehicle's holder wrote.
    pub fn put_written(&mut self, part: u32, (react_next, temp): (f32, f32)) {
        if let Some(p) = self.parts.get_mut(part as usize) {
            p.react_next = react_next;
            p.temp = temp;
        }
    }

    /// A part lets go of the stand-in it holds: the stand-in is free to
    /// be taken again.
    pub fn drop_guest(&mut self, holder: u32) {
        let Some(at) = self.parts.get(holder as usize).map(|p| p.core) else { return };
        if self.parts.get(at as usize).is_some_and(|p| p.guest) {
            self.parts[at as usize].core = NONE;
            self.parts[holder as usize].core = NONE;
        }
    }

    /// The fuel a fuel rod gets at its vehicle's first spawn (the class-54
    /// branch of `sub_1404E45B0`) **[D]**: `n =
    /// (int)(voxels x fuel_spawn)`, and when it is not 0, `fuel_factor = n /
    /// voxels`. The original takes `n` from the workbench tile's stock when
    /// the vehicle is spawned from a workbench with `infinite_money` off
    /// (`v117`); the rewrite has no tile stocks, so it always fills.
    pub fn fill_fuel(&mut self) {
        for part in self.parts.iter_mut().filter(|p| p.kind == FUEL_ROD && !p.guest) {
            let voxels = part.voxels as i32;
            let n = (voxels as f32 * part.fuel_spawn) as i32;
            if n != 0 {
                part.fuel_factor = n as f32 / voxels as f32;
            }
        }
    }

    /// One part's tick (`sub_140330460`) by its type **[D]**.
    pub fn tick(&mut self, index: u32, around: &mut Around<'_>) {
        let i = index as usize;
        let Some(part) = self.parts.get_mut(i) else { return };
        part.settle_clamps();
        match part.kind {
            ASSEMBLY => self.assembly(i, around),
            FUEL_ROD => {
                let before = part.damage;
                fuel_rod(part, around);
                self.struck |= part.damage != before;
            }
            // Undamaged, it moves toward its target by at most 0.005 a
            // tick (0x140330501..0x14033054B).
            CONTROL_ROD if part.damage == 0 => {
                let target = clamp(around.numbers.get(part.target as usize).copied().unwrap_or(0.0), 0.0, 1.0);
                let step = clamp(target - part.insert, -0.005, 0.005);
                part.insert += step;
                set(around.numbers, part.outputs[0], part.insert);
            }
            _ => {}
        }
    }

    /// The assembly (case 0, 0x14033112F..0x14033151D) **[D]**: it grips
    /// while undamaged and not told to release. With a rod, the rod's next
    /// reaction is its own carried on, pulled toward the reactions of the
    /// rods in the assemblies its couplings join and held back by the
    /// control rods they join (a quarter of each one's insertion, 4 % for
    /// each whole). In a compartment of more than 1 unit of fluid, its rod
    /// and the compartment share heat ([`share_heat`]). Its output is its
    /// rod's temperature, 0 without one.
    fn assembly(&mut self, i: usize, around: &mut Around<'_>) {
        let part = &self.parts[i];
        let grip = part.damage == 0 && !around.bools.get(part.release as usize).copied().unwrap_or(false);
        let core = part.core as usize;
        if core < self.parts.len() {
            let (mut r, mut inserted) = (0.0f32, 0.0f32);
            for &n in &part.neighbours {
                let Some(other) = self.parts.get(n as usize) else { continue };
                match other.kind {
                    ASSEMBLY => {
                        if let Some(rod) = self.parts.get(other.core as usize) {
                            r += rod.react;
                        }
                    }
                    CONTROL_ROD => inserted += other.insert * 0.25,
                    _ => {}
                }
            }
            let ends = around.frame.map(|frame| (part.end_height(frame, 11), part.end_height(frame, 2)));
            let rod = &mut self.parts[core];
            let ff = rod.fuel_factor * 0.1;
            rod.react_next = (rod.react - ff) * 0.999 + ff;
            rod.react_next = (rod.react_next - r) * 0.998 + r;
            let ff = rod.fuel_factor * 0.1;
            rod.react_next = (1.0 - inserted * 0.04) * (rod.react_next - ff) + ff;
            if let (Some(room), Some((high, low))) = (around.room.as_mut(), ends) {
                share_heat(rod, room, high, low);
            }
        }
        let out = self.parts.get(core).map_or(0.0, |rod| rod.temp);
        let part = &mut self.parts[i];
        part.grip = grip;
        set(around.numbers, part.outputs[0], out);
    }

    /// After every part's tick (vt+864, `sub_140331580`) **[D]**: an
    /// assembly's rod takes on the reaction worked out for it. The
    /// original does it in step C, after every vehicle's step B: a rod of
    /// this vehicle held by an assembly of another takes it here, through
    /// the stand-in of that assembly, once its own tick has carried
    /// `react_next` on (the rod's `react` equals `react_next` in every state
    /// the original sends).
    pub fn after(&mut self) {
        for i in 0..self.parts.len() {
            if self.parts[i].kind != ASSEMBLY {
                continue;
            }
            if self.parts[i].guest && self.parts.get(self.parts[i].core as usize).is_some_and(|p| p.guest) {
                continue;
            }
            let core = self.parts[i].core as usize;
            if let Some(rod) = self.parts.get_mut(core) {
                rod.react = rod.react_next;
            }
        }
    }

    /// Writes a part's state (`sub_140332560`, flag 4): 41 bytes with the
    /// damage, laid out as `classes.in` has class 54.
    pub fn write_state(&self, index: u32, numbers: &[f32], state: &mut [u8]) {
        let Some(part) = self.parts.get(index as usize) else { return };
        if state.len() != 41 {
            return;
        }
        for (k, at) in [8usize, 16].into_iter().enumerate() {
            if let Some(v) = numbers.get(part.outputs[k] as usize) {
                state[at..at + 4].copy_from_slice(&v.to_le_bytes());
            }
        }
        // What an earlier write left bounded is written bounded.
        let mut shown = part.clone();
        if part.clamp_due.replace(true) {
            shown.bound();
        }
        for (at, value) in [(20usize, shown.temp), (24, shown.react), (28, shown.react_next), (32, shown.insert), (36, shown.fuel_factor)] {
            state[at..at + 4].copy_from_slice(&value.to_le_bytes());
        }
        state[40] = u8::from(part.fire);
    }

    /// The other way about.
    pub fn read_state(&mut self, index: u32, numbers: &mut [f32], state: &[u8]) {
        use crate::state::f32_at;
        let Some(part) = self.parts.get_mut(index as usize).filter(|_| state.len() == 41) else { return };
        for (k, at) in [8usize, 16].into_iter().enumerate() {
            if let Some(v) = numbers.get_mut(part.outputs[k] as usize) {
                *v = f32_at(state, at);
            }
        }
        (part.temp, part.react, part.react_next, part.insert, part.fuel_factor) =
            (f32_at(state, 20), f32_at(state, 24), f32_at(state, 28), f32_at(state, 32), f32_at(state, 36));
        part.fire = state[40] != 0;
    }
}

/// An assembly's rod and its compartment share heat (case 0,
/// 0x140331288..0x1403314FD, read from the disassembly) **[D]**: when the
/// compartment holds more than 1 (`Cv+112 > 1`). `high` and `low` are the
/// world heights of the assembly's points 11 and 2 voxels up its +y
/// (either order). The liquid's level in the compartment (its share of the
/// capacity between `Cv+36` and `Cv+40`) gives how much of that span is
/// under it; with the liquid's share of the total that makes `k`. The
/// compartment's temperature moves `k` of the way to the rod's (as it was),
/// the rod's `clamp(liquid / 100 k, 0, 0.5)` of the way to the
/// compartment's (as it was); the compartment's radiation (`Cv+120`) gains
/// `0.001 react_next / total`. Hex-Rays left the compartment's new
/// temperature (`v136`, `xmm4` from 0x14033148B) and the divisor `v129`
/// (`xmm5` = `Cv+112`) unresolved.
pub fn share_heat(rod: &mut Part, room: &mut Room<'_>, high: f32, low: f32) {
    let v = &mut *room.v;
    if !(v.total > 1.0) {
        return;
    }
    let (high, low) = if low > high { (low, high) } else { (high, low) };
    let total = v.total;
    let fill = if total > 0.0 { v.liquid() / v.cap } else { 0.0 };
    let level = (room.top - room.floor) * fill + room.floor;
    let under = clamp_nan_low((level - low) / ((high + 0.00015) - low), 0.0, 1.0);
    let share = if total > 0.0 { v.liquid() / total } else { 0.0 };
    let k = (share * 0.001) * under;
    let (rod_t, room_t) = (rod.temp, v.temp);
    let room_next = (rod_t - room_t) * k + room_t;
    let w = clamp_nan_low((v.liquid() / 100.0) * k, 0.0, 0.5);
    rod.temp = w * (room_t - rod_t) + rod_t;
    v.temp = room_next;
    v.rad = (rod.react_next * 0.001) / v.total + v.rad;
}

/// `minss(maxss(x, low), high)`: a NaN becomes `low`.
fn clamp_nan_low(x: f32, low: f32, high: f32) -> f32 {
    let x = if x > low { x } else { low };
    if x < high { x } else { high }
}

/// The fuel rod (case 1, 0x1403306E7..0x140331112) **[D]**: without an
/// assembly it carries its own reaction on (`react` takes `react_next`,
/// which loses 0.1 %); the reaction settles toward a tenth of its fuel and
/// is bounded to 0..50; it heats by a tenth of it, burns its fuel by 1e-8
/// of it, and drifts toward the air around it by 0.1 % a tick. Over 1500
/// degrees it takes one more damage every 300 ticks; damaged, it catches
/// fire when the game lets it, and loses 1e-4 of its fuel for each tenth of
/// damage while it has more than that.
fn fuel_rod(part: &mut Part, around: &mut Around<'_>) {
    let mut next = part.react_next;
    if part.core == NONE {
        part.react = next;
        next *= 0.999;
    }
    let ff = part.fuel_factor;
    let next = clamp((next - ff * 0.1) * 0.999 + ff * 0.1, 0.0, 50.0);
    part.react_next = next;
    part.temp += next * 0.1;
    part.fuel_factor = clamp(ff - next * 0.00000001, 0.0, 1.0);
    if let Some(t) = around.ambient {
        part.blend.set(t);
    }
    part.blend.update();
    part.temp += (part.blend.current - part.temp) * 0.001;
    if part.temp > 1500.0 {
        if part.overheat == 0 {
            part.set_damage((part.damage + 1).min(50));
        }
        part.overheat = (part.overheat + 1) % 300;
    }
    // The fire it starts (`sub_140217DC0`, its size `powf(voxels / 24,
    // 0.6)`) is the world's; only the flag is kept here.
    if !part.fire && around.overheating && around.vehicle_damage && part.damage >= 2 {
        part.fire = true;
    }
    let d = clamp(part.damage as i32 as f32 * 0.1, 0.0, 1.0);
    if d > 0.0 {
        let lost = d * 0.0001;
        if part.fuel_factor > lost {
            part.fuel_factor = clamp(part.fuel_factor - lost, 0.0, 1.0);
            part.spilt += lost * 10.0;
        }
    }
}

#[cfg(test)]
mod tests;
