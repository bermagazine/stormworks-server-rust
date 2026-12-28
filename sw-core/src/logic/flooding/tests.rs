//! Tests of [`super`], with a box of made-up blocks and doors; the server's
//! `flood_tests.rs` has hulls of the game's and the original's numbers.

use std::cell::Cell;

use super::*;
use crate::blueprint::Blueprint;
use crate::damage::HOLES_KEPT;
use crate::definition::{Catalog, ComponentDefinition};
use crate::fluid::{NITROGEN, OIL, OXYGEN, SEA_WATER};
use crate::logic::sensor::Sensing;

/// A sea that stands at a height.
struct Calm(f64);

/// One with oil on it, and what is let out into it.
#[derive(Default)]
struct Foul {
    sea: f64,
    spill: Cell<f32>,
    radiation: Cell<f32>,
}

impl Sensing for Foul {
    fn oil_spill(&self, _: [f64; 3]) -> f32 {
        self.spill.get()
    }

    fn spill_oil(&self, _: [f64; 3], amount: f32) {
        self.spill.set((self.spill.get() + amount).max(0.0));
    }

    fn contaminate(&self, _: [f64; 3], amount: f32) {
        self.radiation.set(self.radiation.get() + amount);
    }
}

impl Surroundings for Foul {
    fn ray(&self, _: [f64; 3], _: [f32; 3], _: f32) -> Option<crate::drive::wheel::Contact> {
        None
    }

    fn water(&self, _: f64, _: f64) -> f64 {
        self.sea
    }

    fn sensing(&self) -> &dyn Sensing {
        self
    }
}

impl Surroundings for Calm {
    fn ray(&self, _: [f64; 3], _: [f32; 3], _: f32) -> Option<crate::drive::wheel::Contact> {
        None
    }

    fn water(&self, _: f64, _: f64) -> f64 {
        self.0
    }
}

const FRAME: BodyFrame = BodyFrame {
    centre: [0.0; 3],
    axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    velocity: [0.0; 3],
    spin: [0.0; 3],
    mass: 1000.0,
    body_mass: 1000.0,
    gravity: 10.0,
    carried: false,
    waters: crate::drive::Waters::Patch,
    mass_centre: [0.0; 3],
};

/// A box of blocks from the origin, `long` by 7 by 7, with a wall across at
/// each of `walls`, and in each of those (and in the side at x = 0) a door
/// of `wide` by `wide` cells around y = z = 3 - or, without one, a wall that
/// is whole.
fn boxed(long: i32, walls: &[i32], wide: Option<i32>) -> Logic {
    built(long, walls, wide).0
}

pub(in crate::logic) fn built(long: i32, walls: &[i32], wide: Option<i32>) -> (Logic, crate::state::Layout) {
    let faces: String = [(5, 0), (1, 0), (4, 0), (2, 0), (0, 0), (3, 0)]
        .map(|(orientation, rotation)| format!("<surface orientation=\"{orientation}\" rotation=\"{rotation}\" shape=\"1\"><position x=\"0\" y=\"0\" z=\"0\"/></surface>"))
        .concat();
    let mut catalog = Catalog::empty();
    let solid = "<voxels><voxel flags=\"1\"><position/></voxel></voxels>";
    catalog.insert("block", ComponentDefinition::parse(&format!("<definition type=\"0\"><buoyancy_surfaces>{faces}</buoyancy_surfaces>{solid}</definition>")).unwrap());
    // One that is no plain block, as heavy as one.
    catalog.insert("lamp", ComponentDefinition::parse(&format!("<definition type=\"9\"><buoyancy_surfaces>{faces}</buoyancy_surfaces>{solid}</definition>")).unwrap());
    let half = wide.unwrap_or(1) / 2;
    let free: String = (-half..=half).flat_map(|y| (-half..=half).map(move |z| format!("<voxel flags=\"4\"><position x=\"0\" y=\"{y}\" z=\"{z}\"/></voxel>"))).collect();
    let (dist, base) = (2 * half, -half);
    let door = format!(
        "<definition type=\"13\" door_side_dist=\"{dist}\" door_up_dist=\"{dist}\"><voxels>{free}</voxels>\
         <logic_nodes><logic_node mode=\"1\" type=\"0\"><position/></logic_node><logic_node mode=\"1\" type=\"4\"><position/></logic_node></logic_nodes>\
         <door_size x=\"0.5\" y=\"0.9\" z=\"0.9\"/><door_normal x=\"-1\" y=\"0\" z=\"0\"/><door_side x=\"0\" y=\"0\" z=\"1\"/><door_up x=\"0\" y=\"1\" z=\"0\"/><door_base_pos x=\"0\" y=\"{base}\" z=\"{base}\"/></definition>"
    );
    catalog.insert("door", ComponentDefinition::parse(&door).unwrap());
    let mut parts = String::new();
    let mut put = |d: &str, [x, y, z]: [i32; 3]| parts.push_str(&format!("<c d=\"{d}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>"));
    for x in 0..long {
        let across = x == 0 || walls.contains(&x);
        for y in 0..7i32 {
            for z in 0..7i32 {
                let through = across && wide.is_some() && (y - 3).abs() <= half && (z - 3).abs() <= half;
                if (across || x == long - 1 || y % 6 == 0 || z % 6 == 0) && !through {
                    put(if [x, y, z] == [2, 0, 2] { "lamp" } else { "block" }, [x, y, z]);
                }
            }
        }
        if across && wide.is_some() {
            put("door", [x, 3, 3]);
        }
    }
    let text = format!("<vehicle><bodies><body><components>{parts}</components></body></bodies></vehicle>");
    let plan = Blueprint::parse(&text).unwrap();
    let layout = crate::state::Layout::of(&text, &plan, &mut catalog).unwrap();
    let mut logic = Logic::of(&plan, &mut catalog);
    logic.fit_state(&layout);
    logic.drive.fluids.initialize_air(None, Some(&mut [5000.0, 5000.0]));
    (logic, layout)
}

pub(in crate::logic) fn open(logic: &mut Logic, open: bool) {
    for door in &mut logic.moving.doors {
        door.params.limits = [0.0, 1.0];
        door.state.reading = f64::from(u8::from(open));
    }
}

/// Runs the exchange alone, `ticks` times; how much water is in each room.
fn flow(logic: &mut Logic, sea: f64, ticks: u32) -> Vec<f32> {
    for _ in 0..ticks {
        let place = Some((std::slice::from_ref(&FRAME), &Calm(sea)));
        logic.flood_doors(place);
        logic.flood_breaches(place);
    }
    logic.drive.fluids.compartments.iter().map(|c| c.v.liquid()).collect()
}

fn contents(logic: &Logic) -> Vec<crate::fluid::Volume> {
    logic.drive.fluids.compartments.iter().map(|c| c.v).collect()
}

#[test]
fn a_door_lets_the_sea_in_while_it_is_open_and_under_water() {
    let mut logic = boxed(7, &[], Some(3));
    assert_eq!(logic.drive.fluids.compartments.len(), 1);
    assert_eq!(logic.flooding.ways.len(), 1);
    let way = logic.flooding.ways[0];
    assert_eq!((way.a.xor(way.b), way.areas), (Some(0), [0.03125, 62.5 / 60.0]));
    // Its water stands between its walls (`Cv+0..20`).
    let walls = logic.drive.fluids.compartments[0].walls;
    assert_eq!((walls[0][1], walls[1][1]), (0, 6));
    open(&mut logic, false);
    let before = contents(&logic);
    assert_eq!(flow(&mut logic, 1.0, 100), [0.0]);
    assert!(contents(&logic) == before, "a shut door is a wall");
    // The opening reaches down to 0.375 m, and an eighth more.
    open(&mut logic, true);
    assert_eq!(flow(&mut logic, 0.24, 100), [0.0]);
    let some = flow(&mut logic, 1.0, 60)[0];
    let more = flow(&mut logic, 1.0, 60)[0];
    assert!(some > 0.5 && more > some, "{some} {more}");
    open(&mut logic, false);
    assert_eq!(flow(&mut logic, 1.0, 60), [more]);
    // The sea gone, what stands above the sill runs out.
    open(&mut logic, true);
    let deep = flow(&mut logic, 8.0, 3000)[0];
    let left = flow(&mut logic, -5.0, 6000)[0];
    assert!(deep > more && left < 0.8 * deep && left > 0.0, "{left} of {deep}");
}

#[test]
fn a_door_one_cell_wide_lets_nothing_through() {
    let logic = boxed(7, &[], Some(1));
    assert_eq!(logic.moving.doors.len(), 1);
    assert!(logic.flooding.ways.is_empty());
}

#[test]
fn a_door_between_two_rooms_joins_them() {
    let mut logic = boxed(13, &[6], Some(3));
    assert_eq!((logic.drive.fluids.compartments.len(), logic.flooding.ways.len()), (2, 2));
    open(&mut logic, true);
    let water = flow(&mut logic, 1.2, 3000);
    assert!(water.iter().all(|w| *w > 1.0), "{water:?}");
    // The two rooms stand level, but for what their walls differ.
    let total: f32 = water.iter().sum();
    assert!((water[0] - water[1]).abs() < 0.2 * total, "{water:?}");
}

/// A hit on the hull's side from within: a side of the hole for the room
/// and one for the outside, by the blocks that are damaged; mended, it is
/// gone.
#[test]
fn damage_to_a_wall_is_a_hole_until_it_is_mended() {
    let mut logic = boxed(7, &[], None);
    assert!(logic.flooding.ways.is_empty() && !logic.damage.is_breached());
    let before = contents(&logic);
    assert_eq!(flow(&mut logic, 5.0, 60), [0.0]);
    assert!(contents(&logic) == before);
    assert!(logic.damage.apply(0, [0.0, 0.75, 0.75], 2000.0, 0.25, &mut Vec::new()));
    let hole = logic.damage.breaches(0)[0].clone();
    let mut rooms: Vec<i32> = hole.sides.iter().map(|side| side.room).collect();
    rooms.sort_unstable();
    assert_eq!(rooms, [-1, 0]);
    assert!(hole.sides.iter().all(|side| side.count > 0), "{hole:?}");
    assert!((hole.low[0], hole.high[0]) == (0, 0), "{hole:?}");
    let water = flow(&mut logic, 5.0, 60)[0];
    assert!(water > 0.0);
    logic.repair_damage(0, [0, 3, 3], 1_000_000, 1.0, &mut Vec::new());
    assert!(logic.damage.breaches(0).is_empty() && !logic.damage.is_breached());
    assert_eq!(flow(&mut logic, 5.0, 60), [water]);
}

/// Only plain blocks let water through (`def+684`), and a sphere that
/// reaches no compartment makes no hole.
#[test]
fn a_part_that_is_no_block_is_no_hole() {
    let mut logic = boxed(7, &[], None);
    assert!(logic.damage.apply(0, [0.5, 0.0, 0.5], 0.0, 0.0, &mut Vec::new()));
    assert!(!logic.damage.is_breached(), "{:?}", logic.damage.breaches(0));
}

/// Every sphere of damage makes a hole, but those of a hull that grinds are
/// not kept one by one: the same one grows, and past [`HOLES_KEPT`] between
/// the same rooms the nearest does. None is lost, and all go when mended.
#[test]
fn a_grinding_hull_does_not_gather_holes_without_end() {
    let area = |logic: &mut Logic| logic.damage.breaches(0).iter().map(|hole| u64::from(hole.sides.iter().map(|side| side.count).min().unwrap())).sum::<u64>();
    let mut logic = boxed(7, &[], None);
    let hit = |logic: &mut Logic, at: [f32; 3]| logic.damage.contact(0, at, 200_000.0, 0.25, &mut Vec::new());
    assert!(hit(&mut logic, [0.0, 0.75, 0.75]));
    let one = area(&mut logic);
    for _ in 1..100 {
        assert!(hit(&mut logic, [0.0, 0.75, 0.75]), "a hole also where nothing is damaged further");
    }
    assert_eq!((logic.damage.breaches(0).len(), logic.damage.breaches(0)[0].times), (1, 100));
    assert_eq!(area(&mut logic), 100 * one);
    let mut logic = boxed(200, &[], None);
    let mut most = 0;
    for x in 1..198 {
        assert!(hit(&mut logic, [x as f32 * 0.25, 0.0, 0.75]));
        most += u64::from(logic.damage.sides_by_cells(0, [x, 0, 3], 2).iter().map(|side| side.1).min().unwrap());
    }
    assert_eq!(logic.damage.breaches(0).len(), HOLES_KEPT);
    assert!(logic.damage.breaches(0).iter().map(|hole| hole.times).sum::<u32>() == 197);
    let kept = area(&mut logic);
    assert!(kept > most * 9 / 10, "{kept} of {most}");
    for x in 0..200 {
        logic.repair_damage(0, [x, 0, 3], 1_000_000, 2.0, &mut Vec::new());
    }
    assert!(!logic.damage.breaches(0).iter().any(|_| true) && !logic.damage.is_breached());
}

/// The sides of the holes of spheres of all sizes, all over a hull with two
/// rooms, are those the original finds cell by cell, in its order.
#[test]
fn the_sides_of_a_hole_are_those_found_cell_by_cell() {
    let mut holes = 0;
    for at in 0..15 * 9 * 9 {
        let centre = [at / 81 - 1, at / 9 % 9 - 1, at % 9 - 1];
        let radius = [0.25, 0.5, 0.75, 1.5][at as usize % 4];
        let mut logic = boxed(13, &[6], Some(3));
        let place = centre.map(|v| v as f32 * 0.25);
        logic.damage.apply(0, place, 3000.0, radius, &mut Vec::new());
        let expected = logic.damage.sides_by_cells(0, centre, crate::damage::radius_voxels(radius));
        let found: Vec<(i32, u32)> = logic.damage.breaches(0).first().map_or(Vec::new(), |hole| hole.sides.iter().map(|side| (side.room, side.count)).collect());
        assert_eq!(found, if expected.len() > 1 { expected } else { Vec::new() }, "{centre:?} {radius}");
        holes += usize::from(!found.is_empty());
    }
    assert!(holes > 300, "{holes}");
}

/// In a compartment of another body the doors open on that one's water
/// (`B+2008`), whatever the sea does outside; the holes on the sea, as the
/// original's do (`sub_140402010`).
#[test]
fn a_carried_hull_has_the_water_of_its_hold_at_its_doors_and_the_sea_at_its_holes() {
    let mut logic = boxed(7, &[], Some(3));
    open(&mut logic, true);
    let mut run = |waters: Waters, sea: f64, ticks: u32| {
        let frame = [BodyFrame { carried: waters != Waters::Sea, waters, ..FRAME }];
        for _ in 0..ticks {
            let place = Some((&frame[..], &Calm(sea)));
            logic.flood_doors(place);
            logic.flood_breaches(place);
        }
        logic.drive.fluids.compartments[0].v.liquid()
    };
    assert_eq!(run(Waters::Level(-5.0), 8.0, 60), 0.0);
    assert!(run(Waters::Level(1.0), -5.0, 60) > 0.5);
    let before = run(Waters::Sea, 1.0, 1);
    assert!(run(Waters::Sea, 1.0, 60) > before, "a body without a patch asks the sea");
    let mut logic = boxed(7, &[], None);
    logic.damage.apply(0, [0.0, 0.75, 0.75], 2000.0, 0.25, &mut Vec::new());
    let frame = [BodyFrame { carried: true, waters: Waters::Level(-5.0), ..FRAME }];
    logic.flood_breaches(Some((&frame[..], &Calm(5.0))));
    assert!(logic.drive.fluids.compartments[0].v.liquid() > 0.0);
}

/// `sub_1403F3700`: the level between the compartment's walls by its share
/// of liquid, and ten metres under them while that is below a thousandth.
#[test]
fn the_level_in_a_compartment_is_by_its_share_of_liquid() {
    let mut logic = boxed(7, &[], None);
    let frame = BodyFrame { centre: [0.0, 100.0, 0.0], ..FRAME };
    assert_eq!(logic.compartment_level(0, 0, &frame), Some(90.0));
    let v = &mut logic.drive.fluids.compartments[0].v;
    v.vol[SEA_WATER] = v.cap * 0.5;
    v.recount();
    assert_eq!(logic.compartment_level(0, 0, &frame), Some(100.75));
    assert_eq!((logic.compartment_level(0, 1, &frame), logic.compartment_level(1, 0, &frame)), (None, None));
}

/// Oil that runs out is on the sea, and comes in again with its water; what
/// a door lets out takes its radiation to the world, a hole only its oil
/// (0x1403F0640, `sub_140401C40`).
#[test]
fn oil_that_runs_out_floats_on_the_sea_and_radiation_goes_with_it() {
    let fill = |logic: &mut Logic, fluid: usize| {
        let v = &mut logic.drive.fluids.compartments[0].v;
        v.vol[fluid] = v.cap * 0.9;
        v.rad = 50.0;
        v.recount();
        v.vol[fluid]
    };
    for (door, fluid) in [(true, OIL), (false, OIL), (true, crate::fluid::DIESEL), (true, SEA_WATER)] {
        let mut logic = boxed(7, &[], door.then_some(3));
        open(&mut logic, true);
        if !door {
            logic.damage.apply(0, [0.0, 0.75, 0.75], 2000.0, 0.25, &mut Vec::new());
        }
        let had = fill(&mut logic, fluid);
        // Under the sill: what comes out falls on a sea that cannot come in.
        let world = Foul { sea: -5.0, ..Foul::default() };
        for _ in 0..200 {
            let place = Some((std::slice::from_ref(&FRAME), &world));
            logic.flood_doors(place);
            logic.flood_breaches(place);
        }
        let out = had - logic.drive.fluids.compartments[0].v.vol[fluid];
        assert!(out > 0.1, "{out}");
        let spilt = if fluid == SEA_WATER { 0.0 } else { out };
        assert!((world.spill.get() - spilt).abs() < 0.01 * out, "{} of {out}", world.spill.get());
        assert_eq!(world.radiation.get() > 0.0, door);
        // The sea with the oil on it, higher.
        if door && fluid == OIL {
            let world = Foul { sea: 1.4, ..world };
            let (oil, before) = (logic.drive.fluids.compartments[0].v.vol[OIL], world.spill.get());
            let v = &mut logic.drive.fluids.compartments[0].v;
            v.vol[OIL] = 0.0;
            v.recount();
            for _ in 0..200 {
                logic.flood_doors(Some((std::slice::from_ref(&FRAME), &world)));
            }
            let taken = logic.drive.fluids.compartments[0].v.vol[OIL];
            assert!(oil > 0.0 && taken > 0.0 && world.spill.get() < before, "{taken}, {} of {before}", world.spill.get());
        }
    }
}

/// Two gases that mix through an open door change what meters show, though
/// next to nothing flows: the drive is told, until they are the same.
#[test]
fn a_room_whose_air_mixes_with_the_one_beyond_is_not_at_rest() {
    let mut logic = boxed(13, &[6], Some(3));
    open(&mut logic, true);
    let flow = |logic: &mut Logic, ticks: u32| (0..ticks).fold(0.0, |_, _| logic.flood_doors(Some((std::slice::from_ref(&FRAME), &Calm(-5.0)))));
    flow(&mut logic, 2000);
    logic.flooding_weighed();
    assert!(flow(&mut logic, 1) <= 1e-4);
    let v = &mut logic.drive.fluids.compartments[0].v;
    (v.vol[OXYGEN], v.vol[NITROGEN]) = (v.vol[NITROGEN], v.vol[OXYGEN]);
    v.recount();
    logic.flooding_weighed();
    assert!(flow(&mut logic, 1) > 0.01);
    flow(&mut logic, 5000);
    logic.flooding_weighed();
    assert!(flow(&mut logic, 1) <= 1e-4);
    let [a, b] = [0, 1].map(|i| logic.drive.fluids.compartments[i].v);
    assert!((a.vol[OXYGEN] / a.gas() - b.vol[OXYGEN] / b.gas()).abs() < 0.001);
}

/// What the flows left of a full room's pressure above its gas' goes on
/// settling after the last hole is mended (the second loop over the
/// compartments of `sub_1403F0640` runs for every vehicle).
#[test]
fn a_rooms_pressure_settles_on_after_its_hole_is_mended() {
    let mut logic = boxed(7, &[], None);
    logic.damage.apply(0, [0.0, 0.75, 0.75], 2000.0, 0.25, &mut Vec::new());
    flow(&mut logic, 5.0, 2);
    logic.flooding.kept[0].over = 0.5;
    logic.repair_damage(0, [0, 3, 3], 1_000_000, 1.0, &mut Vec::new());
    assert!(!logic.damage.breaches(0).iter().any(|_| true));
    flow(&mut logic, 5.0, 1);
    assert_eq!(logic.flooding.kept[0].over, 0.5 * 0.95);
    flow(&mut logic, 5.0, 400);
    assert!(logic.flooding.kept[0].over <= 0.000_001 && !logic.flooding.pressed);
}
