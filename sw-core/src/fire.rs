//! Fire in the bodies of vehicles (`reference/notes/damage_weapons.md`,
//! 2; 1.15.27 code, the same addresses as 1.15.26).
//!
//! A body's fire burns on the faces of its hull - the 58 types of face of
//! the hull generator (`crate::state::volumes`, `vehicle_state_layout.md`
//! 9.3) - not on its voxels. Every body has a fire set (`body+4632`): one
//! record of burning cells for each of its volumes (compartments,
//! `+0`, 104 bytes each, count `+8`), one for the outside (`+16`), the list
//! of the fires that are still to spread (`+120`, count `+136`) and the
//! count of burning cells of the last tick (`+232`). A burning cell (40
//! bytes: its fires `+0`, the cell `+24`, its compartment `+36`, -1 for
//! the outside) has one fire (24 bytes: type `+0`, age `+4`, its cell `+8`,
//! still spreading `+16`) for each type of face that burns there.
//!
//! * Lit (`sub_1403A3A80`): a face of a type in a cell is the first
//!   compartment's whose own faces (`vol+128`) have it, else the
//!   outside's; one fire of a type per cell and record. A spot set alight
//!   (`sub_1403B01A0`: an incendiary hit, event 53 with its first flag; a
//!   contact with a burning body, event 52's flag, `sub_1403AF550`) lights
//!   every type of face its cell has in the face grid (`B+1632`). A whole
//!   component (`sub_1403A22E0`) lights the other side of each of its
//!   faces.
//! * Each tick (`sub_1403A29E0`, from the body's tick on every peer): the
//!   outside goes out above 40 km or where the air is under half as thick;
//!   a compartment whose oxygen would not feed its cells (1/60000 a cell)
//!   or is under 15 % of its gas goes out, else burns that much oxygen into
//!   CO2; a fire 300 ticks old spreads (three a tick at most) over each of
//!   its edges to the first face in the table's order (`sub_140205780`,
//!   the last - the other side of the same sheet - left out) that is in
//!   the face grid and not a door's; a shut door's face stops it and
//!   starts its count again; then the component in its cell is set burning
//!   (with `vehicle_damage`), and a joint's half takes its other half with
//!   it; the fire is done spreading. When the count of burning cells falls
//!   to 0 the peer asks the server to put the body out (request 91).
//! * The body's tick then gives every burning component of damage 0 the
//!   damage 1 (`sub_1403AAAE0`): fire does no more damage than that.
//! * After the body's tick (`sub_1403CBF60`): burning cells under the sea
//!   (`sub_1403A4580`) or under the water of their compartment
//!   (`sub_1403A4920`) go out, and the fires around them spread again
//!   (`sub_1403A40B0`).
//!
//! The original's own ways are kept: the spread reads the face grid of
//! the whole body, so a fire goes from a compartment to faces of the
//! outside and back; the CO2 that burning makes is not added to the
//! volume's total; the tests of the water take the middle of an octree
//! node of cells `(c + 0.5) * 0.25` m, half a voxel off the cell's own
//! middle, and test a whole node at its middle's column.

use std::collections::BTreeMap;

use crate::fluid::{Volume, CO2, OXYGEN};

pub type Cell = [i32; 3];

/// Ticks a fire burns before it spreads (`0x12C`).
pub const SPREAD_AGE: u32 = 300;
/// Fires that spread in one tick, at most.
pub const SPREADS_PER_TICK: u32 = 3;
/// The oxygen a burning cell takes in a tick (`n * 0.000016666667`).
pub const OXYGEN_PER_CELL: f32 = 0.000_016_666_667;
/// Under this share of oxygen in its gas a compartment's fire goes out.
pub const OXYGEN_SHARE: f32 = 0.150_000_01;
/// Above this height the outside's fire goes out.
pub const CEILING: f64 = 40_000.0;
/// How many types of face there are.
pub const TYPES: u8 = 58;

/// What the fires of a body go by, from its hull generator: which faces
/// each cell has (`B+1632`, the first word of each node), which of them
/// are doors' (`B+1704`) and of which door object (`B+1952`), the faces
/// of each volume (`vol+128`), and the other sides of each component's
/// faces (what `sub_1403A22E0` lights).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Geometry {
    faces: Vec<(Cell, u64)>,
    doors: Vec<(Cell, u64)>,
    door_faces: Vec<(u32, Cell, u8)>,
    volumes: Vec<Vec<(Cell, u64)>>,
    sides: Vec<(u32, Cell, u8)>,
    /// The volume of each cell inside one (`B+2144`), sorted by cell.
    inside: Vec<(Cell, u32)>,
}

fn word(list: &[(Cell, u64)], cell: Cell) -> Option<u64> {
    list.binary_search_by(|(c, _)| c.cmp(&cell)).ok().map(|i| list[i].1)
}

impl Geometry {
    /// From what the hull generator left (`crate::state::volumes`).
    pub(crate) fn new(mut faces: Vec<(Cell, u64)>, mut doors: Vec<(Cell, u64)>, door_faces: Vec<(u32, Cell, u8)>, volumes: Vec<Vec<(Cell, u64)>>, sides: Vec<(u32, Cell, u8)>) -> Geometry {
        faces.sort_unstable_by_key(|(c, _)| *c);
        doors.sort_unstable_by_key(|(c, _)| *c);
        let volumes = volumes
            .into_iter()
            .map(|mut v| {
                v.sort_unstable_by_key(|(c, _)| *c);
                v
            })
            .collect();
        Geometry { faces, doors, door_faces, volumes, sides, inside: Vec::new() }
    }

    /// With the volumes' cells, sorted.
    pub(crate) fn with_inside(self, inside: Vec<(Cell, u32)>) -> Geometry {
        Geometry { inside, ..self }
    }

    /// The compartment of this body a cell is in, by its number there
    /// (0x1403F3700).
    pub fn volume_of(&self, cell: Cell) -> Option<usize> {
        self.inside.binary_search_by(|(c, _)| c.cmp(&cell)).ok().map(|i| self.inside[i].1 as usize)
    }

    /// The faces a cell has (`B+1632`), 0 for none.
    pub fn faces_at(&self, cell: Cell) -> u64 {
        word(&self.faces, cell).unwrap_or(0)
    }

    /// How many volumes the body has.
    pub fn volumes(&self) -> usize {
        self.volumes.len()
    }

    /// Whether the body has any face to burn.
    pub fn is_empty(&self) -> bool {
        self.faces.is_empty()
    }
}

/// One fire: a type of face burning in a cell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Fire {
    kind: u8,
    age: u32,
    /// Still on the list of fires to spread (`+16`); only the effects
    /// read it (`sub_1403A3510`).
    #[allow(dead_code)]
    active: bool,
}

/// A burning cell (40 bytes).
#[derive(Debug, Clone, PartialEq, Eq)]
struct Burning {
    cell: Cell,
    /// Its compartment, -1 for the outside (`+36`).
    compartment: i32,
    fires: Vec<Fire>,
}

/// A record of burning cells by where the octree has them: its order is
/// the order a walk of the original's octree meets them.
type Record = BTreeMap<u64, Burning>;

/// Where a cell lies in a walk of an octree 1024 cells wide (child
/// `x + 2y + 4z`) whose loops take x outermost and z innermost
/// (`sub_1406D6C30`, `sub_1403A4430`).
fn morton(cell: Cell) -> u64 {
    let u = cell.map(|v| (v.wrapping_add(512) as u32 & 1023) as u64);
    let mut key = 0;
    for bit in (0..10).rev() {
        key = key << 3 | (u[0] >> bit & 1) << 2 | (u[1] >> bit & 1) << 1 | (u[2] >> bit & 1);
    }
    key
}

/// A fire still to spread: its record (-1 the outside), cell and type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Live {
    record: i32,
    key: u64,
    kind: u8,
}

/// The water a body's burning cells are tested against.
pub trait Water {
    /// The lowest and highest height of the water about the body (the
    /// patch's `+40`, `+44`).
    fn range(&self) -> (f32, f32);
    /// The height of the water at a place (`sub_14020A530`, 0 outside its
    /// patch).
    fn height(&self, x: f64, z: f64) -> f32;
}

/// A level sea: the water the original leaves a body with no patch of
/// its own about it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flat(pub f32);

impl Water for Flat {
    fn range(&self) -> (f32, f32) {
        (self.0, self.0)
    }
    fn height(&self, _: f64, _: f64) -> f32 {
        self.0
    }
}

/// A body's patch of the sea (`body+3832`): its lowest and highest
/// sampled height, and the height of the plane of a triangle.
impl Water for crate::waves::Patch {
    fn range(&self) -> (f32, f32) {
        (self.low, self.high)
    }
    fn height(&self, x: f64, z: f64) -> f32 {
        crate::waves::Patch::height(self, x, z) as f32
    }
}

/// Where a body is: a point of its grid (metres) in the world.
pub trait Place {
    fn world(&self, at: [f64; 3]) -> [f64; 3];
}

impl Place for crate::drive::BodyFrame {
    fn world(&self, at: [f64; 3]) -> [f64; 3] {
        let a = self.axes;
        [0, 1, 2].map(|i| self.centre[i] + at[0] * f64::from(a[0][i]) + at[1] * f64::from(a[1][i]) + at[2] * f64::from(a[2][i]))
    }
}

/// A compartment as the test of its water reads it: its volume and its
/// lowest and highest world height (`Cv+36`, `Cv+40`).
#[derive(Debug, Clone, Copy)]
pub struct Tank<'a> {
    pub volume: &'a Volume,
    pub low: f32,
    pub high: f32,
}

/// What a body's tick asks of its vehicle.
pub struct Around<'a> {
    /// The body's place among the vehicle's.
    pub body: u32,
    /// The height of its rigid body in the world (`rigid+128`).
    pub height: f64,
    /// The setting `vehicle_damage` (settings+74).
    pub vehicle_damage: bool,
    /// Whether a door object of the body is open (`D+122`).
    pub open: &'a dyn Fn(u32) -> bool,
    /// The component with a voxel in a cell (`body+936`).
    pub component_at: &'a dyn Fn(Cell) -> Option<u32>,
    /// The other half of a joint's half: its body and component.
    pub partner: &'a dyn Fn(u32) -> Option<(u32, u32)>,
}

/// What a body's tick of fire leaves to its vehicle.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Burnt {
    /// The components set burning (`body+4800`), by body and component,
    /// in order; one may come more than once.
    pub burning: Vec<(u32, u32)>,
    /// Joint halves the fire reached through their other half, to be set
    /// alight whole by the vehicles' tick (`sub_140458460`: the list at
    /// `+112`, `sub_1403A22E0`).
    pub alight: Vec<(u32, u32)>,
    /// The body's fire went out: request 91 (`extinguish_vehicle_body_fire`).
    pub out: bool,
}

/// The fire set of a body (`body+4632`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BodyFire {
    compartments: Vec<Record>,
    outer: Record,
    live: Vec<Live>,
    /// The burning cells of the last tick (`+232`).
    previous: u32,
}

impl BodyFire {
    /// The fire set of a body with `volumes` volumes, nothing burning.
    pub fn new(volumes: usize) -> BodyFire {
        BodyFire { compartments: vec![Record::new(); volumes], ..BodyFire::default() }
    }

    fn record(&self, record: i32) -> Option<&Record> {
        if record < 0 { Some(&self.outer) } else { self.compartments.get(record as usize) }
    }

    fn record_mut(&mut self, record: i32) -> Option<&mut Record> {
        if record < 0 { Some(&mut self.outer) } else { self.compartments.get_mut(record as usize) }
    }

    /// The burning cells of every record (`sub_1403A2150`).
    pub fn count(&self) -> u32 {
        self.compartments.iter().fold(self.outer.len() as u32, |n, r| n.wrapping_add(r.len() as u32))
    }

    /// Nothing burns and nothing did in the last tick: its tick would do
    /// nothing.
    pub fn is_quiet(&self) -> bool {
        self.previous == 0 && self.live.is_empty() && self.outer.is_empty() && self.compartments.iter().all(Record::is_empty)
    }

    /// The burning cells, record by record (the outside -1 first), in the
    /// octree's order: what is written of the body's fire.
    pub fn cells(&self) -> impl Iterator<Item = (i32, Cell)> + '_ {
        let outer = self.outer.values().map(|b| (b.compartment, b.cell));
        outer.chain(self.compartments.iter().flat_map(|r| r.values().map(|b| (b.compartment, b.cell))))
    }

    /// A type of face set alight in a cell (`sub_1403A3A80`): of the first
    /// compartment whose own faces have it there, else of the outside.
    /// Whether a fire was lit.
    pub fn add(&mut self, geometry: &Geometry, cell: Cell, kind: u8) -> bool {
        let key = morton(cell);
        let mut burning = false;
        for (index, own) in geometry.volumes.iter().enumerate() {
            let Some(word) = self::word(own, crate::state::fold_cell(cell)) else { continue };
            if word >> kind & 1 == 0 {
                continue;
            }
            let Some(record) = self.compartments.get_mut(index) else { continue };
            let at = record.entry(key).or_insert_with(|| Burning { cell, compartment: index as i32, fires: Vec::new() });
            if at.fires.iter().any(|f| f.kind == kind) {
                burning = true;
                continue;
            }
            at.fires.push(Fire { kind, age: 0, active: true });
            self.live.push(Live { record: index as i32, key, kind });
            return true;
        }
        if burning {
            return false;
        }
        let at = self.outer.entry(key).or_insert_with(|| Burning { cell, compartment: -1, fires: Vec::new() });
        if at.fires.iter().any(|f| f.kind == kind) {
            return false;
        }
        at.fires.push(Fire { kind, age: 0, active: true });
        self.live.push(Live { record: -1, key, kind });
        true
    }

    /// A spot set alight (`sub_1403B01A0`): every type of face its cell
    /// has, in the order of the types.
    pub fn ignite(&mut self, geometry: &Geometry, cell: Cell) {
        let faces = geometry.faces_at(cell);
        for kind in 0..TYPES {
            if faces >> kind & 1 != 0 {
                self.add(geometry, cell, kind);
            }
        }
    }

    /// A component set alight whole (`sub_1403A22E0`): the other side of
    /// each of its faces.
    pub fn ignite_component(&mut self, geometry: &Geometry, component: u32) {
        let sides: Vec<(Cell, u8)> = geometry.sides.iter().filter(|(c, _, _)| *c == component).map(|(_, cell, t)| (*cell, *t)).collect();
        for (cell, kind) in sides {
            self.add(geometry, cell, kind);
        }
    }

    /// Whether a cell within one of `cell` burns (`sub_1403A53C0`): the
    /// test of event 52's flag.
    pub fn near(&self, cell: Cell) -> bool {
        let close = |b: &Burning| (0..3).all(|i| (b.cell[i] - cell[i]).abs() <= 1);
        self.compartments.iter().chain(std::iter::once(&self.outer)).any(|r| r.values().any(close))
    }

    /// Everything put out (`sub_1403B9040`: event 152, a workbench, a
    /// teleport).
    pub fn clear(&mut self) {
        self.outer.clear();
        for record in &mut self.compartments {
            record.clear();
        }
        self.live.clear();
    }

    /// The fires of a record that are still to spread taken off the list,
    /// and the record emptied.
    fn put_out(&mut self, record: i32) {
        self.live.retain(|l| l.record != record);
        if let Some(r) = self.record_mut(record) {
            r.clear();
        }
    }

    /// The age of a live fire.
    fn fire_mut(&mut self, live: Live) -> Option<&mut Fire> {
        self.record_mut(live.record)?.get_mut(&live.key)?.fires.iter_mut().find(|f| f.kind == live.kind)
    }

    /// One tick of the body's fire (`sub_1403A29E0`).
    /// `volumes` are the body's compartments in the order of its volumes.
    pub fn tick(&mut self, geometry: &Geometry, around: &Around<'_>, volumes: &mut [&mut Volume]) -> Burnt {
        let mut burnt = Burnt::default();
        // The outside, too high up.
        if !self.outer.is_empty() {
            let y = around.height;
            let thin = || (1.0f32 - (y as f32 - 0.0) * 0.000_022_413_793).powf(5.359_502_3) < 0.5;
            if y > CEILING || thin() {
                self.live.retain(|l| l.record != -1);
                self.outer.clear();
            }
        }
        // The compartments' oxygen.
        for j in 0..self.compartments.len() {
            let n = self.compartments[j].len() as u32;
            if n == 0 {
                continue;
            }
            let Some(v) = volumes.get_mut(j) else { continue };
            let share = v.vol[OXYGEN] / v.gas();
            let using = n as f32 * OXYGEN_PER_CELL;
            if v.vol[OXYGEN] <= using || share < OXYGEN_SHARE {
                self.put_out(j as i32);
            } else {
                v.vol[OXYGEN] -= using;
                v.vol[CO2] += using;
            }
        }
        let count = self.count();
        if self.previous > count && count == 0 {
            burnt.out = true;
        }
        // The fires that spread.
        let mut spread = 0;
        let mut i = 0;
        while i < self.live.len() {
            let live = self.live[i];
            let Some(fire) = self.fire_mut(live) else {
                i += 1;
                continue;
            };
            if fire.age < SPREAD_AGE {
                fire.age += 1;
                if fire.age < SPREAD_AGE {
                    i += 1;
                    continue;
                }
            }
            if spread >= SPREADS_PER_TICK {
                i += 1;
                continue;
            }
            spread += 1;
            let Some(cell) = self.record(live.record).and_then(|r| r.get(&live.key)).map(|b| b.cell) else {
                i += 1;
                continue;
            };
            for row in crate::state::spread_rows(live.kind) {
                // The last way on is the other side of the same sheet.
                let Some(ways) = row.len().checked_sub(1) else { continue };
                for (offset, _, kind) in &row[..ways] {
                    let next = [cell[0] + offset[0], cell[1] + offset[1], cell[2] + offset[2]];
                    let Some(faces) = word(&geometry.faces, next) else { continue };
                    if faces >> kind & 1 == 0 {
                        continue;
                    }
                    let door = word(&geometry.doors, next).is_some_and(|w| w >> kind & 1 != 0);
                    if !door {
                        self.add(geometry, next, *kind);
                        break;
                    }
                    // A door's face: a shut door stops the fire, which
                    // starts its count again.
                    let shut = geometry.door_faces.iter().any(|(object, c, t)| *c == next && t == kind && !(around.open)(*object));
                    if shut {
                        if let Some(fire) = self.fire_mut(live) {
                            fire.age = 0;
                        }
                        break;
                    }
                    if self.fire_mut(live).is_none_or(|f| f.age == 0) {
                        break;
                    }
                }
            }
            // The component in its cell burns.
            if around.vehicle_damage {
                if let Some(component) = (around.component_at)(cell) {
                    burnt.burning.push((around.body, component));
                    if let Some(other) = (around.partner)(component) {
                        burnt.alight.push(other);
                        burnt.burning.push(other);
                    }
                }
            }
            let age = self.fire_mut(live).map_or(0, |f| f.age);
            if age != 0 {
                if let Some(fire) = self.fire_mut(live) {
                    fire.active = false;
                }
                self.live.remove(i);
            } else {
                i += 1;
            }
        }
        self.previous = count;
        burnt
    }

    /// A burning cell put out (`sub_1403A40B0`, v1.15.33 `sub_1403F79F0`):
    /// its fires leave the list, the cell leaves its record, and the cells
    /// about it that were done spreading spread again.
    fn quench(&mut self, record: i32, cell: Cell) {
        let Some(r) = self.record(record) else { return };
        let near: Vec<(u64, bool)> = r.iter().filter(|(_, b)| (0..3).all(|i| (b.cell[i] - cell[i]).abs() <= 1)).map(|(k, b)| (*k, b.cell == cell)).collect();
        self.put_out_cells(record, &near);
    }

    /// What a drop of a spray does where it meets the body (v1.15.33
    /// `sub_1403F85A0`, the end of the vehicles' tick `sub_1404AC420` and
    /// the world step `sub_140547AD0`): in every compartment, then outside,
    /// the burning cells within 8 of `cell` along each axis go out, and
    /// those at 9 spread again.
    pub fn put_out_near(&mut self, cell: Cell) {
        for record in (0..self.compartments.len() as i32).chain([-1]) {
            let Some(r) = self.record(record).filter(|r| !r.is_empty()) else { continue };
            let within = |b: &Burning, reach: i32| (0..3).all(|i| (b.cell[i] - cell[i]).abs() <= reach);
            let near: Vec<(u64, bool)> = r.iter().filter(|(_, b)| within(b, 9)).map(|(k, b)| (*k, within(b, 8))).collect();
            self.put_out_cells(record, &near);
        }
    }

    /// Of cells of a record, in the octree's order: those marked go out;
    /// each other one none of whose fires is on the list has its first put
    /// back there (the original asks for every fire of the cell whether
    /// one of the cell's is on the list, and the first then is).
    fn put_out_cells(&mut self, record: i32, cells: &[(u64, bool)]) {
        let out = |key: u64| cells.binary_search_by_key(&key, |(k, _)| *k).is_ok_and(|i| cells[i].1);
        self.live.retain(|l| l.record != record || !out(l.key));
        for &(key, goes) in cells {
            if goes {
                if let Some(r) = self.record_mut(record) {
                    r.remove(&key);
                }
                continue;
            }
            if self.live.iter().any(|l| l.record == record && l.key == key) {
                continue;
            }
            let Some(fire) = self.record_mut(record).and_then(|r| r.get_mut(&key)).and_then(|b| b.fires.first_mut()) else { continue };
            fire.active = true;
            fire.age = 0;
            let kind = fire.kind;
            self.live.push(Live { record, key, kind });
        }
    }

    /// After the body's tick (`sub_1403CBF60`): the burning cells of the
    /// outside under the sea (`sub_1403A4580`) and of each compartment
    /// under its water (`sub_1403A4920`) go out.
    pub fn drown(&mut self, place: &dyn Place, sea: &dyn Water, tanks: &[Tank<'_>]) {
        if self.is_quiet() {
            return;
        }
        let mut wet = Vec::new();
        let cells: Vec<Cell> = self.outer.values().map(|b| b.cell).collect();
        if !cells.is_empty() {
            let (low, high) = sea.range();
            let test = |at: [f64; 3], half: f32, leaf: bool| -> Verdict {
                let y = at[1];
                let half = f64::from(half);
                if f64::from(low - 10.0) > y + half {
                    return Verdict::All;
                }
                if y - half > f64::from(high) {
                    return Verdict::None;
                }
                let level = sea.height(at[0], at[2]);
                if leaf {
                    let share = ((f64::from(level) - y + half) as f32) / (half as f32 + half as f32);
                    return if share <= 0.0 { Verdict::None } else { Verdict::All };
                }
                if f64::from(level) <= y + half {
                    return if y - half <= f64::from(level) { Verdict::Down } else { Verdict::None };
                }
                Verdict::All
            };
            node(&cells, [-512; 3], 1024, place, &test, &mut wet);
            for cell in wet.drain(..) {
                self.quench(-1, cell);
            }
        }
        for j in 0..self.compartments.len() {
            let cells: Vec<Cell> = self.compartments[j].values().map(|b| b.cell).collect();
            let Some(tank) = tanks.get(j).filter(|_| !cells.is_empty()) else { continue };
            let test = |at: [f64; 3], half: f32, leaf: bool| -> Verdict {
                let y = at[1];
                let top = f64::from(half) + y;
                if f64::from(tank.low) > top {
                    return Verdict::All;
                }
                let bottom = y - f64::from(half);
                if bottom > f64::from(tank.high) {
                    return Verdict::None;
                }
                let full = if tank.volume.total <= 0.0 { 0.0 } else { tank.volume.liquid() / tank.volume.cap };
                let level = (tank.high - tank.low) * full + tank.low;
                if leaf {
                    let share = ((f64::from(level) - y + f64::from(half)) as f32) / (half + half);
                    return if share <= 0.0 || (share < 1.0 && share <= 0.001) { Verdict::None } else { Verdict::All };
                }
                if f64::from(level) <= top {
                    return if bottom <= f64::from(level) { Verdict::Down } else { Verdict::None };
                }
                Verdict::All
            };
            node(&cells, [-512; 3], 1024, place, &test, &mut wet);
            for cell in wet.drain(..) {
                self.quench(j as i32, cell);
            }
        }
    }
}

/// The records of a body's fire as a vehicle document has them: what a
/// player who joins is sent (`sub_140600E10` prints the vehicle with the
/// flags 5, whose `[4]` part of a body, `sub_1403BEB10`, writes the
/// outside's record and the compartments' list).
///
/// A record (`sub_1403A1940`): its burning cells in the octree's order
/// (`sub_1406D6C30`), each (`sub_1403A1860`) its fires (`sub_140724C70`:
/// type, age `timer`, still spreading `active`, `sub_1403A16B0`) and then
/// its cell. Text: `count` and one `active_fire<i>` per cell, holding
/// `<nodes>` of `<f type timer active/>` and `<pos x y z/>`, what equals
/// its default (0, false) left out, an element with nothing in it left
/// out (`sub_1407253F0`); the compartments' list (`sub_140725630`) is
/// `<compartment_fires size>` of one `<f>` a volume, each with its
/// record, named `f` too, inside. Binary: `u32 count`, per cell `u16`
/// fires, each `u32 type, u32 timer, u8 active`, then the cell's three
/// `i32`; the list is `u16 size` and the records.
///
/// A reader (`sub_1403A1940`, reading) puts every cell in compartment 0
/// and, after the body (`sub_1403BEB10`), puts the fires marked active
/// back on the list of those that spread (`sub_1403A1F60`), in the
/// octree's order of each record, the outside's first.
impl BodyFire {
    /// Whether a cell of the body burns.
    pub fn burns(&self) -> bool {
        self.count() != 0
    }

    /// The `[4]` part of a body in a vehicle document's text.
    pub fn to_xml(&self) -> String {
        let mut x = record_xml(&self.outer, "outer_compartment_fires");
        if self.compartments.is_empty() {
            x += "<compartment_fires/>";
            return x;
        }
        let _ = std::fmt::Write::write_fmt(&mut x, format_args!("<compartment_fires size=\"{}\">", self.compartments.len()));
        for r in &self.compartments {
            let inner = record_xml(r, "f");
            if inner.is_empty() {
                x += "<f/>";
            } else {
                x += "<f>";
                x += &inner;
                x += "</f>";
            }
        }
        x += "</compartment_fires>";
        x
    }

    /// The `[4]` part of a body in a vehicle document's binary form.
    pub fn to_binary(&self, out: &mut Vec<u8>) {
        record_binary(&self.outer, out);
        out.extend_from_slice(&(self.compartments.len() as u16).to_le_bytes());
        for r in &self.compartments {
            record_binary(r, out);
        }
    }

    /// The `[4]` part of a body read from a vehicle document's binary
    /// form, as the game reads it; with the bytes it took. `None` for
    /// bytes that end too soon.
    pub fn from_binary(data: &[u8]) -> Option<(BodyFire, usize)> {
        let mut c = Cursor { data, at: 0 };
        let outer = c.record()?;
        let size = c.u16()?;
        let mut compartments = Vec::with_capacity(size as usize);
        for _ in 0..size {
            compartments.push(c.record()?);
        }
        let mut fire = BodyFire { compartments, outer, live: Vec::new(), previous: 0 };
        fire.relist();
        Some((fire, c.at))
    }

    /// The fires marked active put back on the list of those that spread
    /// (`sub_1403A1F60` over the outside's record, then each
    /// compartment's).
    fn relist(&mut self) {
        self.live.clear();
        let records = std::iter::once((-1, &self.outer)).chain(self.compartments.iter().enumerate().map(|(i, r)| (i as i32, r)));
        for (record, r) in records {
            for (key, b) in r {
                for f in b.fires.iter().filter(|f| f.active) {
                    self.live.push(Live { record, key: *key, kind: f.kind });
                }
            }
        }
    }
}

/// Reads the binary form of fire records.
struct Cursor<'a> {
    data: &'a [u8],
    at: usize,
}

impl Cursor<'_> {
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let s = self.data.get(self.at..self.at + N)?;
        self.at += N;
        Some(s.try_into().expect("N bytes"))
    }
    fn u16(&mut self) -> Option<u16> {
        self.take::<2>().map(u16::from_le_bytes)
    }
    fn u32(&mut self) -> Option<u32> {
        self.take::<4>().map(u32::from_le_bytes)
    }
    /// A record (`sub_1403A1940`, reading): every cell in compartment 0.
    fn record(&mut self) -> Option<Record> {
        let count = self.u32()?;
        let mut r = Record::new();
        for _ in 0..count {
            let n = self.u16()?;
            let mut fires = Vec::with_capacity(n as usize);
            for _ in 0..n {
                let kind = self.u32()?;
                let age = self.u32()?;
                let active = self.take::<1>()?[0] == 1;
                fires.push(Fire { kind: kind as u8, age, active });
            }
            let cell = [self.u32()? as i32, self.u32()? as i32, self.u32()? as i32];
            // A cell met twice keeps the first (`sub_1406D6EB0` puts it in
            // the octree).
            r.entry(morton(cell)).or_insert(Burning { cell, compartment: 0, fires });
        }
        Some(r)
    }
}

/// One record in text (`sub_1407253F0` -> `sub_1403A1940`): nothing for
/// an empty one, whose element the writer takes out again.
fn record_xml(r: &Record, name: &str) -> String {
    use std::fmt::Write as _;
    if r.is_empty() {
        return String::new();
    }
    let mut x = String::new();
    let _ = write!(x, "<{name} count=\"{}\">", r.len());
    for (i, b) in r.values().enumerate() {
        let _ = write!(x, "<active_fire{i}><nodes>");
        for f in &b.fires {
            x += "<f";
            if f.kind != 0 {
                let _ = write!(x, " type=\"{}\"", f.kind);
            }
            if f.age != 0 {
                let _ = write!(x, " timer=\"{}\"", f.age);
            }
            if f.active {
                x += " active=\"true\"";
            }
            x += "/>";
        }
        x += "</nodes>";
        if b.cell != [0; 3] {
            x += "<pos";
            for (axis, v) in ["x", "y", "z"].iter().zip(b.cell) {
                if v != 0 {
                    let _ = write!(x, " {axis}=\"{v}\"");
                }
            }
            x += "/>";
        }
        let _ = write!(x, "</active_fire{i}>");
    }
    let _ = write!(x, "</{name}>");
    x
}

/// One record in binary (`sub_1403A1940`, `sub_1403A1860`,
/// `sub_140724C70`, `sub_1403A16B0`).
fn record_binary(r: &Record, out: &mut Vec<u8>) {
    out.extend_from_slice(&(r.len() as u32).to_le_bytes());
    for b in r.values() {
        out.extend_from_slice(&(b.fires.len() as u16).to_le_bytes());
        for f in &b.fires {
            out.extend_from_slice(&u32::from(f.kind).to_le_bytes());
            out.extend_from_slice(&f.age.to_le_bytes());
            out.push(u8::from(f.active));
        }
        for v in b.cell {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
}

/// What a test of the water makes of an octree node.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Verdict {
    /// Every cell in it goes out.
    All,
    /// None does.
    None,
    /// Its eight children are tested.
    Down,
}

/// A node of the octree of a record: the cells from `low`, `size` wide on
/// each axis, of which `cells` are those burning. Its middle is
/// `(low + size / 2) * 0.25` m of the body's grid, its half width
/// `size * 0.125` m; a node one cell wide is a leaf.
fn node(cells: &[Cell], low: Cell, size: i32, place: &dyn Place, test: &dyn Fn([f64; 3], f32, bool) -> Verdict, out: &mut Vec<Cell>) {
    let inside: Vec<Cell> = cells.iter().copied().filter(|c| (0..3).all(|i| c[i] >= low[i] && c[i] < low[i] + size)).collect();
    if inside.is_empty() {
        return;
    }
    let middle = low.map(|v| f64::from((v as f32 + size as f32 * 0.5) * 0.25));
    let at = place.world(middle);
    let half = size as f32 * 0.125;
    match test(at, half, size <= 1) {
        Verdict::None => {}
        Verdict::All => {
            let mut all = inside;
            all.sort_by_key(|c| morton(*c));
            out.extend(all);
        }
        Verdict::Down => {
            let s = size / 2;
            for x in 0..2 {
                for y in 0..2 {
                    for z in 0..2 {
                        node(&inside, [low[0] + x * s, low[1] + y * s, low[2] + z * s], s, place, test, out);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests;
