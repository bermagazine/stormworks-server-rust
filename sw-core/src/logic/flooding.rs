//! The water and gas that go through a vehicle's open doors and through
//! the holes damage made in its hull, as its logic works them out each tick
//! ([`crate::fluid::flood`] has the exchange itself).
//!
//! The original (v1.15.33) does it on every peer: the doors in the body's
//! water task `sub_1403F0640`, before the vehicles' ticks - every
//! compartment's pressure anew ([`Pressure::settle`]), then each door of
//! the body whose door object is open (`D+122`) - and the holes at the end
//! of the body's tick (`sub_140402010`). Here [`Logic::flood_doors`] runs
//! ahead of a vehicle's parts and [`Logic::flood_breaches`] after them.
//!
//! A vehicle without doors to a compartment and without holes does nothing
//! here. With doors it settles its compartments' pressures each tick, as
//! the original does for every vehicle; the rest only while one is open.
//!
//! What goes out takes its oil to the sea and, through a door, its
//! radiation to the world ([`crate::logic::sensor::Sensing::spill_oil`],
//! [`crate::logic::sensor::Sensing::contaminate`]).
//!
//! Not here: the records a flow leaves (`scene+864`), by which the game's
//! tick pulls the people and loose things in the two rooms, or near the
//! opening outside, along (`sub_140613750`), and the effects a client makes
//! of them (`sub_1403FEF30`).

use super::Logic;
use crate::drive::{train, BodyFrame, Surroundings, Waters};
use crate::fluid::flood::{door_areas, exchange, older, End, Outside, Passed, Pressure, HOLE_AREA, HOLE_MIXING};
use crate::fluid::net::{compartment_heights, Compartment};

/// Whose a way's door object is, for whether it is open (`D+122`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Gate {
    /// A custom frame's: its place in the seals.
    Seal(u32),
    /// A door that is one component: its place in [`super::moving::Moving::doors`].
    Door(u32),
    /// A turret ring's, which nothing shuts.
    Ring,
}

/// A door between two compartments or one and the outside
/// ([`crate::state::Portal`]), with the compartments counted over the
/// vehicle's bodies.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Way {
    body: u32,
    a: Option<u32>,
    b: Option<u32>,
    gate: Gate,
    corners: [[f32; 3]; 4],
    /// For the flow and for the mixing.
    areas: [f32; 2],
}

/// What a vehicle's flooding goes by.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Flooding {
    /// Body after body.
    ways: Vec<Way>,
    /// For each compartment what the exchange keeps, the lowest and highest
    /// height of its box when last looked at, and the liquid and gas it had
    /// when its weight was last worked out.
    kept: Vec<Pressure>,
    heights: Vec<(f32, f32)>,
    weighed: Vec<[f32; 2]>,
    /// Each body's first compartment and the one after its last.
    rooms: Vec<(u32, u32)>,
    /// The corners of each body's box in its grid, in metres (`B+280`).
    boxes: Vec<Option<[[f32; 3]; 2]>>,
    /// Some room's pressure is still above its gas' after the last opening
    /// was mended.
    pressed: bool,
    /// Its doors go by v1.15.26's rule ([`Logic::flood_as_before`]).
    older: bool,
}

/// Two different ones of a list.
fn two<T>(list: &mut [T], a: usize, b: usize) -> (&mut T, &mut T) {
    if a < b {
        let (low, high) = list.split_at_mut(b);
        (&mut low[a], &mut high[0])
    } else {
        let (low, high) = list.split_at_mut(a);
        (&mut high[0], &mut low[b])
    }
}

impl Gate {
    /// Whether it is open (`D+122`).
    fn is_open(self, seals: &[crate::custom_door::Seal], doors: &[super::moving::Door]) -> bool {
        match self {
            Gate::Ring => true,
            Gate::Seal(s) => seals.get(s as usize).is_some_and(|s| s.open),
            Gate::Door(d) => doors.get(d as usize).is_some_and(|d| d.open_to_water()),
        }
    }

    /// Whether it is a dock door's that is docked: the way through it leads
    /// to the other dock ([`flood_docks`]).
    fn is_docked(self, doors: &[super::moving::Door]) -> bool {
        matches!(self, Gate::Door(d) if doors.get(d as usize).and_then(|d| d.dock).is_some_and(|k| k.partner))
    }
}

/// The compartments of a vehicle with what is kept of them.
struct Rooms<'a> {
    list: &'a mut [Compartment],
    kept: &'a mut [Pressure],
    heights: &'a [(f32, f32)],
}

impl Rooms<'_> {
    fn end(&mut self, i: u32) -> End<'_> {
        let i = i as usize;
        End::room(&mut self.list[i].v, &mut self.kept[i], self.heights[i])
    }

    /// An opening between two of them, or one and the outside; the oil of it
    /// is what goes out.
    fn exchange(&mut self, a: Option<u32>, b: Option<u32>, outside: &mut Option<Outside>, [low, high]: [f32; 2], [area, mixing]: [f32; 2]) -> Passed {
        match (a, b) {
            (Some(a), Some(b)) if a != b => {
                let (i, j) = (a as usize, b as usize);
                let (heights, (la, lb), (ka, kb)) = (self.heights, two(self.list, i, j), two(self.kept, i, j));
                let mut a = End::room(&mut la.v, ka, heights[i]);
                let mut b = End::room(&mut lb.v, kb, heights[j]);
                Passed { oil: 0.0, ..exchange(&mut a, &mut b, low, high, area, mixing) }
            }
            (Some(a), None) => {
                let Some(outside) = outside else { return Passed::default() };
                exchange(&mut self.end(a), &mut outside.end(), low, high, area, mixing)
            }
            (None, Some(b)) => {
                let Some(outside) = outside else { return Passed::default() };
                let passed = exchange(&mut outside.end(), &mut self.end(b), low, high, area, mixing);
                Passed { oil: -passed.oil, ..passed }
            }
            // The same on both sides: nothing goes anywhere.
            _ => Passed::default(),
        }
    }

    /// The same through a door by v1.15.26's rule.
    fn exchange_as_before(&mut self, a: Option<u32>, b: Option<u32>, outside: &mut Option<Outside>, [low, high]: [f32; 2], area: f32, openings: [f32; 2]) -> Passed {
        match (a, b, outside) {
            (Some(a), Some(b), _) if a != b => {
                let (i, j) = (a as usize, b as usize);
                let (heights, (la, lb), (ka, kb)) = (self.heights, two(self.list, i, j), two(self.kept, i, j));
                older::exchange(&mut End::room(&mut la.v, ka, heights[i]), &mut End::room(&mut lb.v, kb, heights[j]), low, high, area, openings)
            }
            (Some(a), None, Some(outside)) => older::exchange(&mut self.end(a), &mut outside.end(), low, high, area, openings),
            (None, Some(b), Some(outside)) => older::exchange(&mut outside.end(), &mut self.end(b), low, high, area, openings),
            _ => Passed::default(),
        }
    }
}

/// A place of a body's grid in the world, as the original's f64 matrix has
/// it.
fn world(frame: &BodyFrame, at: [f32; 3]) -> [f64; 3] {
    let at = at.map(f64::from);
    [0, 1, 2].map(|i| at[1] * f64::from(frame.axes[1][i]) + at[0] * f64::from(frame.axes[0][i]) + at[2] * f64::from(frame.axes[2][i]) + frame.centre[i])
}

/// The outside at an opening, with the height of the water there.
fn outside<W: Surroundings>(world: &W, at: [f64; 3], low: f32, high: f32, water: f32) -> Outside {
    let sensing = world.sensing();
    let spill = if water > low { sensing.oil_spill(at) } else { 0.0 };
    Outside::at(at, low, high, water, sensing.weather_field(at[0], at[2]), sensing.radiation(at), spill)
}

/// What went through a door leaves in the world: the oil on the sea
/// (`sub_140278B00`), and radiation when the outside there took more than
/// this of it (0x1403F0640, `sub_140277AD0`).
fn leave<W: Surroundings>(world: &W, at: [f64; 3], passed: &Passed, clean: f32, outside: &Outside) {
    let more = outside.v.rad - clean;
    if more > 0.0001 {
        world.sensing().contaminate(at, more);
    }
    if passed.oil != 0.0 {
        world.sensing().spill_oil(at, passed.oil);
    }
}

/// The water at the doors of a body (`B+1984`, made each tick by
/// `sub_1403EFF20`), looked up by `sub_14025D540`: the sea's patch over the
/// body's box and past that the sea itself, or the level of the compartment
/// it is carried in. The holes go by the sea alone (`sub_140402010`).
struct Shoreline<'a, W> {
    world: &'a W,
    patch: Option<crate::waves::Patch>,
    level: Option<f32>,
}

impl<'a, W: Surroundings> Shoreline<'a, W> {
    fn of(around: &'a W, frame: &BodyFrame, bounds: Option<[[f32; 3]; 2]>) -> Shoreline<'a, W> {
        let patch = bounds.filter(|_| frame.waters == Waters::Patch).and_then(|bounds| {
            let (low, high) = around_box(frame, bounds);
            around.sea(low, high)
        });
        let level = if let Waters::Level(level) = frame.waters { Some(level) } else { None };
        Shoreline { world: around, patch, level }
    }

    fn outside(&self, at: [f64; 3], [low, high]: [f32; 2]) -> Outside {
        let water = self.level.or_else(|| self.patch.as_ref()?.water(at[0], at[2]).map(|(height, _)| height as f32));
        outside(self.world, at, low, high, water.unwrap_or_else(|| self.world.water(at[0], at[2]) as f32))
    }
}

/// Where a door's opening is: its middle, and from what height to what
/// height it reaches, an eighth of a metre more either way (0x1403F0640).
fn opening(frame: &BodyFrame, corners: &[[f32; 3]; 4]) -> ([f64; 3], [f32; 2]) {
    let corners = corners.map(|corner| world(frame, corner));
    let low = corners.iter().fold(f64::INFINITY, |low, c| low.min(c[1] - 0.125));
    let high = corners.iter().fold(f64::NEG_INFINITY, |high, c| high.max(c[1] + 0.125)).max(low + 0.100_000_001_490_116_1);
    let middle = [0, 1, 2].map(|i| corners.iter().map(|c| c[i]).sum::<f64>() * 0.25);
    (middle, [low as f32, high as f32])
}

impl Flooding {
    /// What the layout knows of the bodies' doors and compartments.
    /// `gate` finds a seal, or a door that is a component, `partner` the
    /// other half of a turret ring.
    fn of(layout: &crate::state::Layout, door: impl Fn(u32, u32) -> Option<u32>, partner: impl Fn(u32, u32) -> Option<(u32, u32)>) -> Flooding {
        let count = layout.compartments.len();
        let mut flooding = Flooding { kept: vec![Pressure::default(); count], heights: vec![(0.0, 0.0); count], weighed: vec![[0.0; 2]; count], ..Flooding::default() };
        let mut first = 0;
        flooding.boxes = layout.inside.iter().map(|i| i.skin.map(|(low, high)| [low.map(|v| v as f32 * 0.25 - 0.125), high.map(|v| v as f32 * 0.25 + 0.125)])).collect();
        for body in 0..layout.portals.len() as u32 {
            let own = layout.compartments[first as usize..].iter().take_while(|c| c.body == body).count() as u32;
            flooding.rooms.push((first, first + own));
            first += own;
        }
        for (b, portals) in layout.portals.iter().enumerate() {
            let body = b as u32;
            let room = |body: u32, of: Option<u32>| of.map(|v| flooding.rooms[body as usize].0 + v);
            for portal in portals {
                let object = &layout.door_objects[b][portal.door as usize];
                let (mut a, mut b) = (room(body, portal.a), room(body, portal.b));
                let areas = door_areas(portal.side_dist, portal.up_dist);
                // One a single cell wide lets nothing through or mix.
                if (a.is_none() && b.is_none()) || areas == [0.0; 2] {
                    continue;
                }
                let gate = match (object.door, object.ring) {
                    (Some(c), _) => door(body, c as u32).map(Gate::Door),
                    (_, Some(c)) => {
                        // The two halves of a ring (`D+112`): each half's
                        // own compartment against the other's.
                        let other = partner(body, c as u32).and_then(|(b2, c2)| {
                            let index = layout.door_objects.get(b2 as usize)?.iter().position(|o| o.ring == Some(c2 as usize))?;
                            Some((b2, index as u32))
                        });
                        if let Some((b2, index)) = other {
                            a = a.or(b);
                            // The last one made of a door object is its own
                            // (`D+16`).
                            let far = layout.portals[b2 as usize].iter().rev().find(|p| p.door == index);
                            b = far.and_then(|p| room(b2, p.a.or(p.b)));
                        }
                        Some(Gate::Ring)
                    }
                    _ => layout.door_seals.iter().position(|s| s.body == body && s.index == portal.door).map(|s| Gate::Seal(s as u32)),
                };
                if let Some(gate) = gate {
                    flooding.ways.push(Way { body, a, b, gate, corners: portal.corners, areas });
                }
            }
        }
        flooding
    }

    /// How much the liquid or gas of some compartment differs from when its
    /// weight was last worked out, at most.
    fn unweighed(&self, compartments: &[Compartment]) -> f32 {
        compartments.iter().zip(&self.weighed).fold(0.0, |most, (c, was)| most.max((c.v.liquid() - was[0]).abs()).max((c.v.gas() - was[1]).abs()))
    }

    /// How much the openings changed: that after something went through
    /// them, or the most that the mixing did.
    fn after(&self, passed: Passed, compartments: &[Compartment]) -> f32 {
        if passed.flowed <= 0.0 {
            return passed.mixed;
        }
        passed.mixed.max(self.unweighed(compartments))
    }
}

/// Two exchanges' together.
fn both(a: Passed, b: Passed) -> Passed {
    Passed { flowed: a.flowed + b.flowed, mixed: a.mixed.max(b.mixed), oil: a.oil + b.oil }
}

impl Logic {
    /// The doors of the vehicle's hull and the holes in it.
    pub(super) fn fit_flooding(&mut self, layout: &crate::state::Layout) {
        self.damage.fit(layout);
        let doors = &self.moving.doors;
        let fires = &self.fires;
        self.flooding = Flooding::of(
            layout,
            |body, component| doors.iter().position(|d| d.body == body && d.component == component).map(|d| d as u32),
            |body, component| fires.partner(body, component),
        );
    }

    /// The exchange through the open doors of the vehicle's bodies for a
    /// tick (`sub_1403F0640` from its second loop over the compartments
    /// on). Returns how far a compartment's contents are from what its
    /// weight was last worked out from, or how much of them was replaced.
    pub(super) fn flood_doors<W: Surroundings>(&mut self, place: Option<(&[BodyFrame], &W)>) -> f32 {
        let Some((frames, around)) = place else { return 0.0 };
        let shut = self.flooding.ways.is_empty() && !self.damage.is_breached();
        if self.drive.fluids.compartments.is_empty() || (shut && !self.flooding.pressed) {
            return 0.0;
        }
        let _timed = crate::prof::zone(crate::prof::Zone::Flooding);
        let (seals, doors) = (&self.misc.seals, &self.moving.doors);
        let looked = self.damage.is_breached() || self.flooding.ways.iter().any(|way| way.gate.is_open(seals, doors));
        let Flooding { ways, kept, heights, rooms, boxes, pressed, older: before, .. } = &mut self.flooding;
        let list = &mut self.drive.fluids.compartments;
        let mut all = Passed::default();
        let mut at = 0;
        for (body, &(first, end)) in rooms.iter().enumerate() {
            let frame = train::frame(frames, body as u32);
            for i in first as usize..end as usize {
                if looked {
                    heights[i] = compartment_heights(frame, list[i].walls[0], list[i].walls[1]);
                }
                kept[i].settle(&list[i].v);
            }
            let mut shore = None;
            while let Some(way) = ways.get(at).filter(|way| way.body == body as u32) {
                at += 1;
                if !way.gate.is_open(seals, doors) || way.gate.is_docked(doors) {
                    continue;
                }
                let (middle, reach) = opening(frame, &way.corners);
                let mut beyond = (way.a.is_none() || way.b.is_none()).then(|| shore.get_or_insert_with(|| Shoreline::of(around, frame, boxes[body])).outside(middle, reach));
                let clean = beyond.map_or(0.0, |beyond| beyond.v.rad);
                let mut rooms = Rooms { list: &mut list[..], kept: &mut kept[..], heights: &heights[..] };
                let passed = if *before {
                    let openings = |room: Option<u32>| ways.iter().filter(|w| room.is_some() && (w.a == room || w.b == room)).count() as f32;
                    rooms.exchange_as_before(way.a, way.b, &mut beyond, reach, way.areas[1], [openings(way.a), openings(way.b)])
                } else {
                    rooms.exchange(way.a, way.b, &mut beyond, reach, way.areas)
                };
                if let Some(beyond) = &beyond {
                    leave(around, middle, &passed, clean, beyond);
                }
                all = both(all, passed);
            }
        }
        *pressed = !shut || kept.iter().any(|kept| kept.over > 0.000_001);
        self.flooding.after(all, &self.drive.fluids.compartments)
    }

    /// The exchange through the holes in the vehicle's bodies for a tick
    /// (`sub_140402010`, `sub_140401C40`), after its parts. Returns as
    /// [`Logic::flood_doors`].
    pub(super) fn flood_breaches<W: Surroundings>(&mut self, place: Option<(&[BodyFrame], &W)>) -> f32 {
        let Some((frames, around)) = place.filter(|_| self.damage.is_breached()) else { return 0.0 };
        let _timed = crate::prof::zone(crate::prof::Zone::Flooding);
        let Flooding { kept, heights, rooms: of_bodies, .. } = &mut self.flooding;
        let mut rooms = Rooms { list: &mut self.drive.fluids.compartments, kept, heights };
        let mut all = Passed::default();
        for (body, &(first, _)) in of_bodies.iter().enumerate() {
            let frame = train::frame(frames, body as u32);
            for hole in self.damage.breaches(body as u32) {
                // Its cells by their middles.
                let (low, high) = around_box(frame, [hole.low, hole.high].map(|cell| cell.map(|v| v as f32 * 0.25)));
                let reach = [low[1] as f32, (high[1] as f32).max(low[1] as f32 + 0.1)];
                // One outside for all of its sides, changed by each, and the
                // sea's height also in a compartment of another vehicle.
                let mut beyond = Some(outside(around, low, reach[0], reach[1], around.water(low[0], low[2]) as f32));
                let room = |side: &crate::damage::Shore| u32::try_from(side.room).ok().map(|r| first + r);
                for (i, a) in hole.sides.iter().enumerate() {
                    for b in &hole.sides[i + 1..] {
                        let area = a.count.min(b.count) as f32 * HOLE_AREA;
                        let passed = rooms.exchange(room(a), room(b), &mut beyond, reach, [area, HOLE_MIXING * hole.times as f32]);
                        if passed.oil != 0.0 {
                            around.sensing().spill_oil(low, passed.oil);
                        }
                        all = both(all, passed);
                    }
                }
            }
        }
        self.flooding.after(all, &self.drive.fluids.compartments)
    }

    /// The same for what the world moved ([`flood_docks`]).
    fn stir_flooded(&mut self, passed: Passed) {
        let by = self.flooding.after(passed, &self.drive.fluids.compartments);
        self.drive.fluids.stir(by);
    }

    /// How high the water stands in a compartment (`room`, counted within
    /// `body`), for a body that is carried in it: far below its floor while
    /// there is next to none (`sub_1403F3700`).
    pub fn compartment_level(&self, body: u32, room: u32, frame: &BodyFrame) -> Option<f32> {
        let (first, end) = *self.flooding.rooms.get(body as usize)?;
        self.level_of((first + room) as usize, frame).filter(|_| first + room < end)
    }

    /// [`Logic::compartment_level`] of a compartment by its place among all
    /// of the vehicle's.
    pub fn level_of(&self, index: usize, frame: &BodyFrame) -> Option<f32> {
        let c = self.drive.fluids.compartments.get(index)?;
        let (low, high) = compartment_heights(frame, c.walls[0], c.walls[1]);
        let share = if c.v.total > 0.0 { c.v.liquid() / c.v.cap } else { 0.0 };
        Some(if share < 0.001 { low - 10.0 } else { (high - low) * share + low })
    }

    /// Leaves the vehicle without its doors' ways, for the tests that
    /// compare it with itself.
    #[doc(hidden)]
    pub fn forget_openings(&mut self) {
        self.flooding.ways.clear();
    }

    /// Its doors let water through as v1.15.26 and 27 had it, for the
    /// comparison with recordings of those versions.
    #[doc(hidden)]
    pub fn flood_as_before(&mut self) {
        self.flooding.older = true;
    }

    /// The compartments' weights were worked out from what they hold now.
    pub(super) fn flooding_weighed(&mut self) {
        if self.flooding.ways.is_empty() && !self.damage.is_breached() {
            return;
        }
        for (was, c) in self.flooding.weighed.iter_mut().zip(&self.drive.fluids.compartments) {
            *was = [c.v.liquid(), c.v.gas()];
        }
    }
}

/// The corners in the world, the lowest and the highest each way, of the box
/// around a box of a body's grid (`sub_1400E7D30`).
fn around_box(frame: &BodyFrame, corners: [[f32; 3]; 2]) -> ([f64; 3], [f64; 3]) {
    let (mut least, mut most) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for corner in 0..8 {
        let at = world(frame, [0, 1, 2].map(|i| corners[corner >> i & 1][i]));
        for i in 0..3 {
            least[i] = least[i].min(at[i]);
            most[i] = most[i].max(at[i]);
        }
    }
    (least, most)
}

/// The exchange through two docked dock doors, one of each vehicle (or both
/// of `a` when `b` is `None`), each a [`super::moving::Moving::doors`] place
/// with the frames of its vehicle: when both are open, each door's own
/// opening once, between its compartment and the one behind the other
/// (`D+112`, 0x1403F0640). The original does each in its own body's turn.
pub fn flood_docks<W: Surroundings>(a: (&mut Logic, u32, &[BodyFrame]), b: (Option<&mut Logic>, u32, &[BodyFrame]), around: &W) {
    let (logic, door) = (a.0, a.1);
    let (mut other, other_door) = (b.0, b.1);
    let is_open = |logic: &Logic, door: u32| Gate::Door(door).is_open(&[], &logic.moving.doors);
    if !is_open(logic, door) || !is_open(other.as_deref().unwrap_or(logic), other_door) {
        return;
    }
    let way = |logic: &Logic, door: u32| logic.flooding.ways.iter().rev().find(|w| w.gate == Gate::Door(door)).copied();
    let (own, far) = (way(logic, door), way(other.as_deref().unwrap_or(logic), other_door));
    for (own, far, swapped) in [(own, far, false), (far, own, true)] {
        let Some(own) = own else { continue };
        let (frames, far_frames) = if swapped { (b.2, a.2) } else { (a.2, b.2) };
        let frame = train::frame(frames, own.body);
        let (middle, reach) = opening(frame, &own.corners);
        let (near, beyond) = (own.a.or(own.b), far.and_then(|w| w.a.or(w.b)));
        // Where the two compartments stand, for these frames.
        let measure = |logic: &mut Logic, i: u32, frames: &[BodyFrame]| {
            let c = &logic.drive.fluids.compartments[i as usize];
            logic.flooding.heights[i as usize] = compartment_heights(train::frame(frames, c.body), c.walls[0], c.walls[1]);
        };
        // Which vehicle each compartment is of.
        let (one, two) = match (&mut other, swapped) {
            (None, _) => (&mut *logic, None),
            (Some(other), false) => (&mut *logic, Some(&mut **other)),
            (Some(other), true) => (&mut **other, Some(&mut *logic)),
        };
        let mut air = beyond.is_none().then(|| Shoreline::of(around, frame, one.flooding.boxes[own.body as usize]).outside(middle, reach));
        let clean = air.map_or(0.0, |air| air.v.rad);
        let passed = match (beyond, two) {
            (Some(j), Some(two)) => {
                let i = near.expect("a way has a compartment");
                measure(one, i, frames);
                measure(two, j, far_frames);
                let (first, second) = (&mut one.drive.fluids.compartments[i as usize], &mut two.drive.fluids.compartments[j as usize]);
                let mut near = End::room(&mut first.v, &mut one.flooding.kept[i as usize], one.flooding.heights[i as usize]);
                let mut far = End::room(&mut second.v, &mut two.flooding.kept[j as usize], two.flooding.heights[j as usize]);
                let passed = exchange(&mut near, &mut far, reach[0], reach[1], own.areas[0], own.areas[1]);
                two.stir_flooded(passed);
                passed
            }
            (beyond, _) => {
                for (i, frames) in [(near, frames), (beyond, far_frames)] {
                    if let Some(i) = i {
                        measure(one, i, frames);
                    }
                }
                let Flooding { kept, heights, .. } = &mut one.flooding;
                let mut rooms = Rooms { list: &mut one.drive.fluids.compartments, kept, heights };
                rooms.exchange(near, beyond, &mut air, reach, own.areas)
            }
        };
        if let Some(air) = &air {
            leave(around, middle, &passed, clean, air);
        }
        one.stir_flooded(passed);
    }
}

#[cfg(test)]
pub(super) mod tests;
