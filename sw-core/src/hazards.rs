//! What reactors and fires add to the temperature and the radiation of a
//! place (v1.15.33: temperature 0x140278100, radiation 0x140277D50; the
//! sensor manager's lists of heat zones `M+32`, radiation sources `M+272`
//! and contaminated places `M+320`).
//!
//! * A hot fuel rod is a round heat zone, for the places of its own
//!   compartment (0x140384450; the zone's shape 0x140274050). So are a warm
//!   heater (0x140354490) and a firebox or furnace of more than 100 degrees
//!   (0x140373450). The tiles' heated rooms are boxes of 40 degrees, for the
//!   places in no compartment (0x1404C4350), and so is what a mod's script
//!   gives out, a ball or a box (0x14029FF90 makes it and never names a
//!   compartment).
//! * A reacting one is a radiation source, which to another compartment
//!   counts 200 m further away.
//! * A damaged one that loses fuel contaminates its place, for as long as
//!   nobody clears the radiation (request 97, event 159). Every tick each
//!   place loses a ten thousandth, and one left with less than 0.001 is
//!   gone (0x1404532C0). One rod loses at most that much in a tick, so its
//!   place reads what the last tick lost and nothing once it is mended (as
//!   measured); two within 100 m of each other add up.
//! * A fire draws the temperature near it toward 400 degrees: the world's
//!   fires, and the cells of vehicles that burn (0x1404AD2B0,
//!   0x1403F60E0, 0x1403F78C0).
//!
//! The rods' and the burning cells' are as the last tick left them, as the
//! original's lists are for whoever ticks before the rod. So does a burning
//! tree, up to 16 m around it (0x1404B98B0).
//! * What smokes on the effects' list `+4568` warms any place within 5 m of
//!   it, in whatever compartment, by up to 40 degrees: a flare from its fuse
//!   on (0x1402732A0, which puts itself there, 0x1402737B0) and an explosive
//!   fire about to go off (0x1404532C0).
//!
//! Left out: that a vehicle's fire counts only within 6 m of the box about
//! its bodies.

use crate::drive::BodyFrame;
use crate::nuclear::{Nuclear, Part, FUEL_ROD, NONE};

/// A compartment: its vehicle's id and its place among the vehicle's.
pub type Room = (u32, u32);

/// A heat zone (`+104`, `+264`, `+276`, `+280`, `+288`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeatZone {
    pub at: [f64; 3],
    pub radius: f32,
    pub intensity: f32,
    pub heat: f32,
    pub room: Option<Room>,
}

/// A heated room of a tile: a zone whose shape byte is 1 (0x1402742D0).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hall {
    /// `+136`: the world in the box's own axes.
    inverse: crate::tile_scene::Matrix,
    /// `+264`: how long its sides are.
    size: [f32; 3],
}

impl Hall {
    pub fn new(world: &crate::tile_scene::Matrix, size: [f32; 3]) -> Hall {
        Hall { inverse: crate::tile_scene::inverse(world), size }
    }

    /// 0x140274050, the first half: how far a place is from the box along
    /// the furthest of its axes.
    fn far(&self, at: [f64; 3]) -> f32 {
        let m = &self.inverse;
        (0..3).fold(0.0f32, |far, k| {
            let along = at[0] * m[k] + at[1] * m[4 + k] + at[2] * m[8 + k] + m[12 + k];
            far.max(along.abs() as f32 - self.size[k] * 0.5)
        })
    }

    /// How many degrees it adds at a place.
    pub fn heat(&self, at: [f64; 3]) -> f32 {
        left(self.far(at), ZONE_HEAT) * ZONE_HEAT
    }
}

/// Where a script's heat is (0x1402A1E40, 0x1402A1F40).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    Ball { at: [f64; 3], radius: f32 },
    Box(Hall),
}

/// The heat a mod's script gives out (`+1688` of its part): it stays in the
/// world where the script last put it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScriptHeat {
    pub shape: Shape,
    /// `+276` and `+280`: `heaterSetFactor`'s first number, its second is
    /// not read (0x1402A1FD0); `heaterSetTemperature`'s (0x1402A1FB0).
    pub factor: f32,
    pub heat: f32,
}

impl Default for ScriptHeat {
    /// 0x140275FC0.
    fn default() -> Self {
        ScriptHeat { shape: Shape::Ball { at: [0.0; 3], radius: 0.0 }, factor: 0.0, heat: ZONE_HEAT }
    }
}

/// A fuel rod's radiation (source `+0`, `+24`, `+32`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Source {
    pub at: [f64; 3],
    pub strength: f32,
    pub room: Option<Room>,
    /// No assembly of its vehicle holds it: its room is the compartment, of
    /// any vehicle, its place is in (0x1404532C0), which is for the caller
    /// of [`Hazards::take_rods`] to find.
    pub loose: bool,
}

/// A contaminated place (`+0`, `+24`, `+32`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Contamination {
    pub at: [f64; 3],
    /// 200 for one made here ([`Hazards::contaminate`]).
    pub radius: f32,
    pub amount: f32,
}

impl Contamination {
    /// Whether a place is in the box the octree keeps it by.
    fn holds(&self, at: [f64; 3]) -> bool {
        (0..3).all(|k| (at[k] - self.at[k]).abs() <= f64::from(self.radius))
    }
}

/// A fire of the world (`M+8`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flame {
    pub at: [f64; 3],
    pub size: f32,
    pub magnitude: f32,
}

/// What smokes on the effects' list (`+56`, `+148`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Smoke {
    pub at: [f64; 3],
    pub strength: f32,
}

/// The burning cells of a vehicle's body.
#[derive(Debug, Clone, PartialEq)]
pub struct Burning {
    pub frame: BodyFrame,
    pub cells: Vec<[i32; 3]>,
}

/// The radiation of a place in no compartment with what the contaminated
/// places add to it.
pub fn contaminated(radiation: f32, spots: &[Contamination], at: [f64; 3]) -> f32 {
    // Not held above 0: past its radius, in the corners of its box, one
    // takes away. The original's.
    spots.iter().filter(|spot| spot.holds(at)).fold(radiation, |sum, spot| sum + (1.0 - squared(at, spot.at).sqrt() as f32 / spot.radius) * spot.amount)
}

/// How wide a contaminated place is (0x140277AD0).
const CONTAMINATION_RADIUS: f32 = 200.0;
/// What a contaminated place keeps each tick, and the least there is of one
/// (0x1404532C0).
const CONTAMINATION_KEPT: f32 = 0.99989998;
const CONTAMINATION_LEAST: f32 = 0.001;
/// How far a tree that burns wholly warms (the argument 0x1404B98B0 gives to
/// 0x1404BCBF0).
pub const TREE_REACH: f32 = 16.0;
/// How far from a burning cell, in voxels, it is felt (0x1403F78C0).
const BURNING_REACH: i32 = 24;
/// How wide a heater's zone is (0x140354490).
const HEATER_RADIUS: f32 = 0.699_999_99;
/// The degrees a zone is made with (0x140275FC0), which the heaters' and the
/// tiles' keep.
const ZONE_HEAT: f32 = 40.0;
/// The Arid DLC's hot spot.
const HOT_SPOT: [f64; 3] = [-15978.5, 10.0, -25631.5];

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Hazards {
    /// Whether the hot spot of the Arid DLC is there.
    pub arid: bool,
    pub zones: Vec<HeatZone>,
    /// The heated rooms of the active tiles.
    pub halls: Vec<Hall>,
    /// What the scripts of mods' parts give out.
    pub scripts: Vec<ScriptHeat>,
    pub sources: Vec<Source>,
    pub flames: Vec<Flame>,
    pub smokes: Vec<Smoke>,
    /// The burning trees, while the parts look at the temperature.
    pub groves: Vec<crate::forest::Grove>,
    pub burning: Vec<Burning>,
    /// The contaminated places, which stay from tick to tick: the session's,
    /// lent for the tick as the oil deposits are.
    pub contamination: Vec<Contamination>,
}

/// Where the contaminated places are in event 65's first blob: the count's
/// place and the end of the records (32 bytes each, 0x140274940: place,
/// radius, amount), after the meteors and before the oil deposits.
fn span(blob: &[u8]) -> Option<(usize, usize)> {
    let count = |at: usize| Some(usize::from(u16::from_le_bytes(blob.get(at..at + 2)?.try_into().ok()?)));
    let at = 2 + crate::oil::METEOR * count(0)?;
    let end = at + 2 + crate::oil::FALLOUT * count(at)?;
    (end <= blob.len()).then_some((at, end))
}

/// The contaminated places of event 65's first blob; `None` when it does
/// not read.
pub fn read_blob(blob: &[u8]) -> Option<Vec<Contamination>> {
    let (at, end) = span(blob)?;
    let f64_at = |r: &[u8], o: usize| f64::from_le_bytes(r[o..o + 8].try_into().expect("8 bytes"));
    let f32_at = |r: &[u8], o: usize| f32::from_le_bytes(r[o..o + 4].try_into().expect("4 bytes"));
    let records = blob[at + 2..end].chunks_exact(crate::oil::FALLOUT);
    Some(records.map(|r| Contamination { at: [f64_at(r, 0), f64_at(r, 8), f64_at(r, 16)], radius: f32_at(r, 24), amount: f32_at(r, 28) }).collect())
}

/// Event 65's first blob with the contaminated places as they are now;
/// `None` when the blob does not read.
pub fn write_blob(blob: &[u8], spots: &[Contamination]) -> Option<Vec<u8>> {
    let (at, end) = span(blob)?;
    let mut out = blob[..at].to_vec();
    out.extend((spots.len().min(usize::from(u16::MAX)) as u16).to_le_bytes());
    for spot in &spots[..spots.len().min(usize::from(u16::MAX))] {
        for v in spot.at {
            out.extend(v.to_le_bytes());
        }
        out.extend(spot.radius.to_le_bytes());
        out.extend(spot.amount.to_le_bytes());
    }
    out.extend(&blob[end..]);
    Some(out)
}

fn squared(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [0, 1, 2].map(|k| a[k] - b[k]);
    d[0] * d[0] + d[1] * d[1] + d[2] * d[2]
}

fn unit(x: f32) -> f32 {
    x.max(0.0).min(1.0)
}

/// What is left of a zone of so many degrees so far from it (0x140274050).
fn left(far: f32, heat: f32) -> f32 {
    1.0 - unit(far / (heat * 0.125))
}

/// What `heat` ([`Hazards::heat`]) makes of a place's temperature (the last
/// line of 0x140278100).
pub fn heated(base: f32, (add, fire): (f32, f32)) -> f32 {
    let base = base + add;
    (400.0f32.min(base + 400.0) - base) * fire + base
}

impl Hazards {
    /// What is added to the temperature of a place in `room` or in no
    /// compartment, and how near a fire is, 0 to 1.
    pub fn heat(&self, at: [f64; 3], room: Option<Room>) -> (f32, f32) {
        let mut add = 0.0f32;
        for zone in self.zones.iter().filter(|z| z.room == room) {
            let far = squared(at, zone.at).sqrt() as f32 - zone.radius;
            add = add.max(left(far, zone.heat) * zone.intensity * zone.heat);
        }
        if room.is_none() {
            add = self.halls.iter().fold(add, |add, hall| add.max(hall.heat(at)));
            for script in &self.scripts {
                let far = match &script.shape {
                    Shape::Ball { at: middle, radius } => squared(at, *middle).sqrt() as f32 - radius,
                    Shape::Box(hall) => hall.far(at),
                };
                add = add.max(left(far, script.heat) * script.factor * script.heat);
            }
        }
        for smoke in &self.smokes {
            add = add.max((1.0 - unit(squared(at, smoke.at).sqrt() as f32 / 5.0)) * smoke.strength * ZONE_HEAT);
        }
        let mut fire = 0.0f32;
        for flame in &self.flames {
            let far = squared(at, flame.at).sqrt() as f32 - flame.size;
            fire = fire.max((1.0 - unit(far / 5.0)) * flame.magnitude);
        }
        fire = self.groves.iter().fold(fire, |fire, grove| fire.max(grove.heat(at, TREE_REACH)));
        (add, fire.max(self.burns(at)))
    }

    /// How near the burning cells of the vehicles are, 0 to 1 (0x1403F60E0,
    /// 0x1403F78C0).
    pub fn burns(&self, at: [f64; 3]) -> f32 {
        let mut fire = 0.0f32;
        for body in &self.burning {
            let d = [0, 1, 2].map(|k| at[k] - body.frame.centre[k]);
            let cell = body.frame.axes.map(|a| {
                let along = d[0] * f64::from(a[0]) + d[1] * f64::from(a[1]) + d[2] * f64::from(a[2]);
                (f64::from(along as f32 * 4.0) + 0.5).floor() as i32
            });
            for burning in &body.cells {
                let d = [0, 1, 2].map(|k| i64::from(burning[k]) - i64::from(cell[k]));
                if d.iter().all(|v| v.abs() <= i64::from(BURNING_REACH)) {
                    let far = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
                    fire = fire.max((20.0 / far as f32).min(1.0));
                }
            }
        }
        fire
    }

    /// The radiation at a place, in a compartment with its own (`+140`) or
    /// in none.
    pub fn radiation(&self, at: [f64; 3], room: Option<(Room, f32)>) -> f32 {
        let mut sum = 0.0f32;
        if self.arid {
            let d2 = squared(at, HOT_SPOT);
            if d2 < 40000.0 {
                sum = (1.0 - unit(d2.sqrt() as f32 / 200.0)) * 3.0;
            }
        }
        for source in &self.sources {
            let mut reach = source.strength * 10.0;
            if source.room != room.map(|(room, _)| room) {
                reach -= 200.0;
            }
            if reach <= 0.0 {
                continue;
            }
            let d2 = squared(at, source.at);
            if f64::from(reach * reach) > d2 {
                sum += (1.0 - unit(d2.sqrt() as f32 / reach)) * source.strength;
            }
        }
        match room {
            Some((_, own)) => sum + own,
            None => contaminated(sum, &self.contamination, at),
        }
    }

    /// 0x140277AD0: what is left within 100 m of a contaminated place adds
    /// to the nearest; else the place is a new one.
    pub fn contaminate(&mut self, at: [f64; 3], amount: f32) {
        let mut nearest: Option<(f64, usize)> = None;
        for (i, spot) in self.contamination.iter().enumerate() {
            let d2 = squared(at, spot.at);
            if spot.holds(at) && d2 < nearest.map_or(10000.0, |(d2, _)| d2) {
                nearest = Some((d2, i));
            }
        }
        match nearest {
            Some((_, i)) => self.contamination[i].amount += amount,
            None => self.contamination.push(Contamination { at, radius: CONTAMINATION_RADIUS, amount }),
        }
    }

    /// A new tick: what the vehicles gave the last one is gone, and the
    /// contaminated places fade.
    pub fn turn(&mut self) {
        self.zones.clear();
        self.scripts.clear();
        self.sources.clear();
        self.burning.clear();
        self.contamination.retain_mut(|spot| {
            spot.amount *= CONTAMINATION_KEPT;
            !(spot.amount < CONTAMINATION_LEAST)
        });
    }

    /// The zones of a vehicle's heaters (0x140354490), and of its fireboxes
    /// and furnaces (0x140373450). `frame` gives the frame of a body.
    pub fn take_stoves<'a>(&mut self, vehicle: u32, logic: &crate::logic::Logic, frame: impl Fn(u32) -> &'a BodyFrame) {
        let room = |index: u32| (index != NONE).then_some((vehicle, index));
        for (body, voxel, compartment, heat) in logic.misc().warm() {
            let frame = frame(body);
            let at = frame.point(frame.turn(voxel.map(|v| v as f32 * 0.25)));
            self.zones.push(HeatZone { at, radius: HEATER_RADIUS, intensity: heat, heat: ZONE_HEAT, room: room(compartment) });
        }
        for part in logic.steam().parts.iter().filter(|part| part.burns() && part.temperature > 100.0) {
            let frame = frame(part.body_index);
            let at = frame.point(frame.turn(part.position));
            let radius = if part.kind == crate::steam::FURNACE_ELECTRIC { 1.0 } else { 3.0 };
            self.zones.push(HeatZone { at, radius, intensity: unit((part.temperature - 100.0) / 150.0), heat: part.temperature * 0.25, room: room(part.compartment) });
        }
    }

    /// The zones, the sources and the contamination of a vehicle's fuel
    /// rods (0x140384450). `frame` gives the frame of a body.
    pub fn take_rods<'a>(&mut self, vehicle: u32, nuclear: &mut Nuclear, frame: impl Fn(u32) -> &'a BodyFrame) {
        let room = |part: &Part| (part.compartment != NONE).then_some((vehicle, part.compartment));
        for i in 0..nuclear.parts.len() {
            let part = &nuclear.parts[i];
            if part.kind != FUEL_ROD || part.guest {
                continue;
            }
            let at = part.world(frame(part.body));
            if part.temp > 50.0 {
                self.zones.push(HeatZone { at, radius: part.temp * 0.01, intensity: unit(part.temp * 0.001), heat: 500.0f32.min(part.temp - 50.0) * 0.25, room: room(part) });
            }
            if part.react_next > 0.001 {
                // An assembly's that holds it. One held by another
                // vehicle's assembly goes by its place as well, which is the
                // assembly's.
                let holder = nuclear.parts.get(part.core as usize).filter(|p| !p.guest);
                self.sources.push(Source { at, strength: part.react_next * 0.1, room: holder.and_then(room), loose: holder.is_none() });
            }
            let spilt = std::mem::take(&mut nuclear.parts[i].spilt);
            if spilt > 0.0 {
                self.contaminate(at, spilt);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-3
    }

    #[test]
    fn a_fire_draws_toward_400_degrees() {
        // Measured on the original: a fire of size 1 and magnitude 1 in air
        // of 17.05 degrees read 400 at 0.56 m, 390.96 at 1.118, 243.65 at
        // 3.041 and nothing at 6 m.
        let mut h = Hazards { flames: vec![Flame { at: [0.0; 3], size: 1.0, magnitude: 1.0 }], ..Default::default() };
        let at = |h: &Hazards, d: f64| heated(17.05, h.heat([0.0, d, 0.0], None));
        assert!(close(at(&h, 0.56), 400.0) && (at(&h, 1.118) - 390.96).abs() < 0.02 && (at(&h, 3.041) - 243.65).abs() < 0.1 && close(at(&h, 6.0), 17.05));
        // Half of it, half as much; a fire is felt in any compartment.
        h.flames[0].magnitude = 0.5;
        assert!(close(h.heat([0.0; 3], Some((1, 0))).1, 0.5));
    }

    /// 0x140278100's list `+4568`: a flare 2.5 m off is 20 degrees, in a
    /// compartment too, and the warmest of all counts, not their sum.
    #[test]
    fn a_flare_warms_any_place_within_5_m() {
        let zone = HeatZone { at: [0.0; 3], radius: 1.0, intensity: 0.25, heat: 40.0, room: Some((1, 0)) };
        let h = Hazards { zones: vec![zone], smokes: vec![Smoke { at: [0.0; 3], strength: 1.0 }], ..Default::default() };
        assert!(close(heated(17.0, h.heat([0.0, 2.5, 0.0], None)), 37.0));
        assert!(close(h.heat([0.0, 0.5, 0.0], Some((1, 0))).0, 36.0));
        assert_eq!(h.heat([0.0, 5.0, 0.0], None), (0.0, 0.0));
    }

    #[test]
    fn burning_cells_are_felt_by_their_distance_in_voxels() {
        // A body turned a quarter about y at (100, 5, 0): its x is -z.
        let half = std::f32::consts::FRAC_1_SQRT_2;
        let frame = BodyFrame::new([100.0, 5.0, 0.0], [0.0, half, 0.0, half], [0.0; 3], [0.0; 3], 1.0);
        let h = Hazards { burning: vec![Burning { frame, cells: vec![[8, 0, 0]] }], ..Default::default() };
        let near = |x: f64, z: f64| h.heat([x, 5.0, z], None).1;
        assert_eq!(near(100.0, -2.0), 1.0);
        assert_eq!(near(100.0, -1.0), 1.0, "4 voxels: 20 / 16");
        assert!(close(near(100.0, 0.0), 20.0 / 64.0));
        assert!(close(near(100.0, 4.0), 20.0 / 576.0), "24 voxels");
        assert_eq!(near(100.0, 4.25), 0.0);
    }

    #[test]
    fn heat_zones_warm_their_own_compartment() {
        let zone = HeatZone { at: [0.0; 3], radius: 6.0, intensity: 0.6, heat: 125.0, room: Some((1, 2)) };
        let h = Hazards { zones: vec![zone], ..Default::default() };
        assert!(close(h.heat([0.0, 5.0, 0.0], Some((1, 2))).0, 75.0));
        // (13.8125 - 6) / 15.625 is a half.
        assert!(close(h.heat([0.0, 13.8125, 0.0], Some((1, 2))).0, 37.5));
        assert_eq!(h.heat([0.0; 3], Some((1, 1))).0, 0.0);
        assert_eq!(h.heat([0.0; 3], None).0, 0.0);
    }

    #[test]
    fn a_tiles_heated_room_is_a_box_of_40_degrees() {
        // Turned a quarter about y: its long side is along the world's z.
        let world = [0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 100.0, 10.0, -50.0, 1.0];
        let h = Hazards { halls: vec![Hall::new(&world, [20.0, 4.0, 6.0])], ..Default::default() };
        let add = |x: f64, y: f64, z: f64| h.heat([100.0 + x, 10.0 + y, -50.0 + z], None).0;
        assert_eq!([add(0.0, 0.0, 0.0), add(0.0, 0.0, 9.9), add(2.9, -1.9, -9.9)], [40.0; 3]);
        // Half of it 2.5 m off a side, the furthest side counting.
        assert!(close(add(0.0, 0.0, 12.5), 20.0) && close(add(5.5, 3.0, 0.0), 20.0));
        assert_eq!([add(8.0, 0.0, 0.0), add(0.0, 7.1, 0.0)], [0.0; 2]);
        // A vehicle's room is not in it.
        assert_eq!(h.heat([100.0, 10.0, -50.0], Some((1, 0))).0, 0.0);
    }

    #[test]
    fn radiation_of_sources_rooms_and_contamination() {
        let source = Source { at: [0.0; 3], strength: 2.0, room: Some((1, 0)), loose: false };
        let mut h = Hazards { sources: vec![source], ..Default::default() };
        // In the source's compartment: a line to nothing at 20 m, and the
        // compartment's own on top.
        assert!(close(h.radiation([5.0, 0.0, 0.0], Some(((1, 0), 0.25))), 1.75));
        assert_eq!(h.radiation([20.0, 0.0, 0.0], Some(((1, 0), 0.0))), 0.0);
        // Elsewhere it counts 200 m further: nothing.
        assert_eq!(h.radiation([1.0, 0.0, 0.0], None), 0.0);
        assert_eq!(h.radiation([1.0, 0.0, 0.0], Some(((2, 0), 0.5))), 0.5);
        // Contamination counts outside only, adds up within 100 m, and past
        // 200 m in the corners of its box takes away.
        h.contaminate([0.0; 3], 1.0);
        h.contaminate([0.0, 60.0, 0.0], 1.0);
        assert_eq!(h.contamination.len(), 1);
        h.contaminate([0.0, 0.0, 150.0], 0.5);
        assert_eq!(h.contamination.len(), 2);
        assert!(close(h.radiation([-100.0, 0.0, 0.0], None), 1.0 + 0.5 * (1.0 - 180.27756 / 200.0)));
        assert_eq!(h.radiation([-100.0, 0.0, 0.0], Some(((2, 0), 0.0))), 0.0);
        assert!(h.radiation([190.0, 190.0, -60.0], None) < 0.0);
        // The sources are each tick's, the contamination stays.
        h.turn();
        assert!(h.sources.is_empty());
        assert!(close(h.radiation([-100.0, 0.0, 0.0], None), 0.9999 * (1.0 + 0.5 * (1.0 - 180.27756 / 200.0))));
        h.contamination.clear();
        assert_eq!(h.radiation([0.0; 3], None), 0.0);
        // The hot spot, with the Arid DLC.
        let spot = [HOT_SPOT[0] + 100.0, HOT_SPOT[1], HOT_SPOT[2]];
        assert_eq!(h.radiation(spot, None), 0.0);
        h.arid = true;
        assert!(close(h.radiation(spot, None), 1.5));
    }

    #[test]
    fn a_place_fades_and_what_one_rod_loses_is_gone_the_next_tick() {
        // A rod of damage 10 loses 0.0001 of its fuel, ten times that here.
        let lost = 0.0001f32 * 10.0;
        let mut h = Hazards::default();
        for _ in 0..100 {
            h.turn();
            assert!(h.contamination.is_empty());
            h.contaminate([0.0; 3], lost);
            assert_eq!(h.radiation([0.0; 3], None), lost);
        }
        // Two half as damaged lose as much together, and read the same
        // (measured).
        for _ in 0..100 {
            h.turn();
            assert!(h.contamination.is_empty());
            h.contaminate([0.0; 3], lost * 0.5);
            h.contaminate([0.0, 1.0, 0.0], lost * 0.5);
        }
        // Two of damage 10 add up, toward 10000 times what they lose in a
        // tick, and it is there long after they are mended (measured 2 m
        // away: 1.1494 after 598 ticks, 1.1229 250 ticks after the end).
        let mut before = 0.0;
        for tick in 1..=1000 {
            h.turn();
            h.contaminate([0.0; 3], lost);
            h.contaminate([0.0, 5.0, 0.0], lost);
            let now = h.radiation([0.0; 3], None);
            assert!(now > before, "tick {tick}");
            before = now;
        }
        assert!((before - 20.0 * (1.0 - 0.9999f32.powi(1000))).abs() < 0.01, "{before}");
        for _ in 0..1000 {
            h.turn();
        }
        assert!((h.radiation([0.0; 3], None) - before * 0.9999f32.powi(1000)).abs() < 0.01);
    }

    #[test]
    fn the_contamination_goes_through_event_65s_first_blob() {
        let deposit = crate::oil::Deposit { position: [1.0, 2.0, 3.0], radius: 4.0, oil: 5.0, oil_max: 6.0 };
        let oil = crate::oil::Oil { deposits: vec![deposit] };
        // One meteor, no contamination, one deposit.
        let mut blob = vec![1, 0];
        blob.extend([7u8; 53]);
        blob.extend([0, 0, 0, 0]);
        let blob = oil.write_blob(&blob).unwrap();
        assert_eq!(read_blob(&blob), Some(Vec::new()));
        let spots = [Contamination { at: [-1.0, 2.5, 1e5], radius: 200.0, amount: 3.5 }, Contamination { at: [0.0; 3], radius: 100.0, amount: 0.5 }];
        let told = write_blob(&blob, &spots).unwrap();
        assert_eq!(told.len(), blob.len() + 64);
        assert_eq!(read_blob(&told).as_deref(), Some(&spots[..]));
        assert_eq!(crate::oil::Oil::read_blob(&told), Some(oil));
        assert_eq!(write_blob(&told, &[]), Some(blob.clone()));
        // One cut short is not read.
        assert_eq!(read_blob(&told[..60]), None);
        assert_eq!(read_blob(&[]), None);
    }
}
