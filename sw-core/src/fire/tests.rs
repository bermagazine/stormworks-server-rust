use std::collections::{BTreeMap, BTreeSet};

use super::*;
use crate::fluid::{FLUIDS, NITROGEN, WATER};

fn bits(types: &[u8]) -> u64 {
    types.iter().fold(0, |w, t| w | 1 << t)
}

/// Faces by cell, merged.
fn faces(list: &[(Cell, u8)]) -> Vec<(Cell, u64)> {
    let mut map: BTreeMap<Cell, u64> = BTreeMap::new();
    for (cell, t) in list {
        *map.entry(*cell).or_default() |= 1 << t;
    }
    map.into_iter().collect()
}

fn plain(list: &[(Cell, u8)]) -> Geometry {
    Geometry::new(faces(list), Vec::new(), Vec::new(), Vec::new(), Vec::new())
}

fn burning(fire: &BodyFire) -> BTreeSet<(i32, Cell, u8)> {
    let mut all = BTreeSet::new();
    for (record, r) in std::iter::once((-1, &fire.outer)).chain(fire.compartments.iter().enumerate().map(|(i, r)| (i as i32, r))) {
        for b in r.values() {
            for f in &b.fires {
                all.insert((record, b.cell, f.kind));
            }
        }
    }
    all
}

fn shut(_: u32) -> bool {
    false
}
fn nothing(_: Cell) -> Option<u32> {
    None
}
fn alone(_: u32) -> Option<(u32, u32)> {
    None
}

fn still<'a>() -> Around<'a> {
    Around { body: 0, height: 0.0, vehicle_damage: true, open: &shut, component_at: &nothing, partner: &alone }
}

fn ticks(fire: &mut BodyFire, geometry: &Geometry, around: &Around<'_>, n: u32) -> Vec<Burnt> {
    (0..n).map(|_| fire.tick(geometry, around, &mut [])).collect()
}

/// The first face of each edge of a type that the grid has, as the
/// original's table orders them (the last of each row left out).
fn first_faces(kind: u8, from: Cell, grid: &[(Cell, u8)]) -> Vec<(Cell, u8)> {
    let mut found = Vec::new();
    for row in crate::state::spread_rows(kind) {
        for (offset, _, t) in &row[..row.len() - 1] {
            let cell = [from[0] + offset[0], from[1] + offset[1], from[2] + offset[2]];
            if grid.contains(&(cell, *t)) {
                found.push((cell, *t));
                break;
            }
        }
    }
    found
}

#[test]
fn a_spot_set_alight_lights_every_face_of_its_cell_once() {
    let g = plain(&[([0, 0, 0], 0), ([0, 0, 0], 2), ([0, 0, 0], 5), ([1, 0, 0], 1)]);
    let mut fire = BodyFire::new(0);
    fire.ignite(&g, [0, 0, 0]);
    assert_eq!(burning(&fire), BTreeSet::from([(-1, [0, 0, 0], 0), (-1, [0, 0, 0], 2), (-1, [0, 0, 0], 5)]));
    assert_eq!(fire.count(), 1);
    assert_eq!(fire.live.len(), 3);
    assert!(!fire.add(&g, [0, 0, 0], 2));
    // A cell without faces takes no fire.
    fire.ignite(&g, [5, 5, 5]);
    assert_eq!(fire.count(), 1);
    assert!(fire.near([1, 1, -1]) && !fire.near([2, 0, 0]));
}

#[test]
fn a_face_of_a_volume_burns_in_its_compartment_and_any_other_outside() {
    let g = Geometry::new(faces(&[([0, 0, 0], 0), ([0, 0, 0], 2)]), Vec::new(), Vec::new(), vec![faces(&[([0, 0, 0], 0)])], Vec::new());
    let mut fire = BodyFire::new(1);
    fire.ignite(&g, [0, 0, 0]);
    assert_eq!(burning(&fire), BTreeSet::from([(0, [0, 0, 0], 0), (-1, [0, 0, 0], 2)]));
    assert_eq!(fire.count(), 2);
    assert_eq!(fire.compartments[0][&morton([0, 0, 0])].compartment, 0);
    assert_eq!(fire.outer[&morton([0, 0, 0])].compartment, -1);
}

#[test]
fn a_fire_spreads_after_300_ticks_to_the_first_face_on_each_edge() {
    let row: Vec<_> = crate::state::spread_rows(0).next().unwrap().to_vec();
    let at = |k: usize| ([row[k].0[0], row[k].0[1], row[k].0[2]], row[k].2);
    let grid = vec![([0, 0, 0], 0), at(2), at(5)];
    let g = plain(&grid);
    let mut fire = BodyFire::new(0);
    assert!(fire.add(&g, [0, 0, 0], 0));
    let around = still();
    let before = burning(&fire);
    ticks(&mut fire, &g, &around, 299);
    assert_eq!(burning(&fire), before, "nothing spreads before 300 ticks");
    ticks(&mut fire, &g, &around, 1);
    let lit: BTreeSet<_> = burning(&fire).into_iter().map(|(_, c, t)| (c, t)).collect();
    let mut expected: BTreeSet<_> = first_faces(0, [0, 0, 0], &grid).into_iter().collect();
    expected.insert(([0, 0, 0], 0));
    assert!(expected.contains(&at(2)), "the earlier face on the first edge");
    assert_eq!(lit, expected);
    // The fire that spread is done; those it lit are not yet.
    assert!(fire.live.iter().all(|l| !(l.key == morton([0, 0, 0]) && l.kind == 0)));
}

#[test]
fn a_shut_door_stops_the_fire_and_starts_its_count_again() {
    let row: Vec<_> = crate::state::spread_rows(0).next().unwrap().to_vec();
    let at = |k: usize| ([row[k].0[0], row[k].0[1], row[k].0[2]], row[k].2);
    let grid = vec![([0, 0, 0], 0), at(2), at(5)];
    let (door, door_type) = at(2);
    let g = Geometry::new(faces(&grid), faces(&[at(2)]), vec![(7, door, door_type)], Vec::new(), Vec::new());
    for open in [false, true] {
        let is_open = move |object: u32| object == 7 && open;
        let around = Around { open: &is_open, ..still() };
        let mut fire = BodyFire::new(0);
        fire.add(&g, [0, 0, 0], 0);
        ticks(&mut fire, &g, &around, 300);
        let lit: BTreeSet<_> = burning(&fire).into_iter().map(|(_, c, t)| (c, t)).collect();
        assert!(!lit.contains(&at(2)), "a door's face never burns");
        if open {
            assert!(lit.contains(&at(5)), "an open door lets it on to the next face");
        } else {
            // Its count began again: it is still on the list, at 0.
            let live = fire.live.iter().find(|l| l.key == morton([0, 0, 0]) && l.kind == 0).copied().unwrap();
            assert_eq!(fire.fire_mut(live).unwrap().age, 0);
            ticks(&mut fire, &g, &around, 300);
            assert_eq!(fire.fire_mut(live).unwrap().age, 0);
        }
    }
}

#[test]
fn three_fires_spread_in_a_tick_at_most() {
    let cells: Vec<Cell> = (0..5).map(|i| [10 * i, 0, 0]).collect();
    let g = plain(&cells.iter().map(|c| (*c, 0)).collect::<Vec<_>>());
    let mut fire = BodyFire::new(0);
    for c in &cells {
        fire.add(&g, *c, 0);
    }
    let around = still();
    ticks(&mut fire, &g, &around, 300);
    assert_eq!(fire.live.len(), 2);
    ticks(&mut fire, &g, &around, 1);
    assert!(fire.live.is_empty());
    assert_eq!(fire.count(), 5, "a cell burns on after it has spread");
}

#[test]
fn a_compartment_burns_its_oxygen_and_goes_out_without_it() {
    let g = Geometry::new(faces(&[([0, 0, 0], 0), ([1, 0, 0], 0)]), Vec::new(), Vec::new(), vec![faces(&[([0, 0, 0], 0), ([1, 0, 0], 0)])], Vec::new());
    let mut v = Volume::empty(100.0);
    v.vol[OXYGEN] = 1.0;
    v.vol[NITROGEN] = 4.0;
    v.recount();
    let mut fire = BodyFire::new(1);
    fire.add(&g, [0, 0, 0], 0);
    fire.add(&g, [1, 0, 0], 0);
    let around = still();
    let burnt = fire.tick(&g, &around, &mut [&mut v]);
    assert!(!burnt.out);
    let used = 2.0 * OXYGEN_PER_CELL;
    assert_eq!(v.vol[OXYGEN], 1.0 - used);
    assert_eq!(v.vol[crate::fluid::CO2], used);
    assert_eq!(v.total, 5.0, "the original leaves the total as it was");
    // Under 15 % of the gas: out, and the server is asked to put it out.
    v.vol[OXYGEN] = 0.7;
    v.vol[NITROGEN] = 4.3;
    let burnt = fire.tick(&g, &around, &mut [&mut v]);
    assert!(burnt.out);
    assert_eq!(fire.count(), 0);
    assert!(fire.live.is_empty());
    let burnt = fire.tick(&g, &around, &mut [&mut v]);
    assert!(!burnt.out && fire.is_quiet());
    // No gas at all: out too.
    let mut empty = Volume::empty(100.0);
    empty.vol[WATER] = 0.0;
    fire.add(&g, [0, 0, 0], 0);
    fire.tick(&g, &around, &mut [&mut empty]);
    assert_eq!(fire.count(), 0);
    assert_eq!(empty.vol, [0.0; FLUIDS]);
}

#[test]
fn the_outside_goes_out_where_the_air_is_thin() {
    let g = plain(&[([0, 0, 0], 0)]);
    for (height, burns) in [(5000.0, true), (6000.0, false), (50_000.0, false)] {
        let mut fire = BodyFire::new(0);
        fire.add(&g, [0, 0, 0], 0);
        let around = Around { height, ..still() };
        fire.tick(&g, &around, &mut []);
        assert_eq!(fire.count() == 1, burns, "{height}");
    }
}

#[test]
fn what_a_spreading_fire_reaches_burns_with_vehicle_damage_only() {
    let g = plain(&[([0, 0, 0], 0)]);
    let at = |_: Cell| Some(4);
    let other = |c: u32| (c == 4).then_some((1, 9));
    for damage in [true, false] {
        let around = Around { vehicle_damage: damage, component_at: &at, partner: &other, ..still() };
        let mut fire = BodyFire::new(0);
        fire.add(&g, [0, 0, 0], 0);
        let burnt = ticks(&mut fire, &g, &around, 300).pop().unwrap();
        if damage {
            assert_eq!(burnt.burning, [(0, 4), (1, 9)]);
            assert_eq!(burnt.alight, [(1, 9)]);
        } else {
            assert!(burnt.burning.is_empty() && burnt.alight.is_empty());
        }
    }
}

struct Still;
impl Place for Still {
    fn world(&self, at: [f64; 3]) -> [f64; 3] {
        at
    }
}

struct Level(f32);
impl Water for Level {
    fn range(&self) -> (f32, f32) {
        (self.0, self.0)
    }
    fn height(&self, _: f64, _: f64) -> f32 {
        self.0
    }
}

#[test]
fn cells_under_the_sea_go_out_and_their_neighbours_spread_again() {
    let grid = [([0, 0, 0], 0), ([1, 0, 0], 0), ([0, 8, 0], 0)];
    let g = plain(&grid);
    let mut fire = BodyFire::new(0);
    for (c, t) in grid {
        fire.add(&g, c, t);
    }
    // Every fire has spread (nothing to spread to) and left the list.
    ticks(&mut fire, &g, &still(), 301);
    assert!(fire.live.is_empty());
    // The middle of the octree's leaf of the cell (0, 0, 0) is 0.125 m up.
    fire.drown(&Still, &Level(0.0), &[]);
    assert_eq!(fire.count(), 3, "water just under the middle of a cell leaves it");
    fire.drown(&Still, &Level(0.01), &[]);
    assert_eq!(burning(&fire), BTreeSet::from([(-1, [0, 8, 0], 0)]));
    // (1, 0, 0) was under too; (0, 8, 0) is not near.
    assert!(fire.live.is_empty());
    let mut fire = BodyFire::new(0);
    for (c, t) in grid {
        fire.add(&g, c, t);
    }
    ticks(&mut fire, &g, &still(), 301);
    // A sea over the first cell and not over the second: (1, 0, 0)
    // stays, and spreads again.
    struct Slope;
    impl Water for Slope {
        fn range(&self) -> (f32, f32) {
            (-1.0, 1.0)
        }
        fn height(&self, x: f64, _: f64) -> f32 {
            // Low only over the middle of the leaf of (1, 0, 0): every
            // node above it is tested at a middle elsewhere.
            if (0.3..0.4).contains(&x) { -1.0 } else { 0.5 }
        }
    }
    fire.drown(&Still, &Slope, &[]);
    assert_eq!(burning(&fire), BTreeSet::from([(-1, [1, 0, 0], 0), (-1, [0, 8, 0], 0)]));
    assert_eq!(fire.live, [Live { record: -1, key: morton([1, 0, 0]), kind: 0 }]);
    assert_eq!(fire.fire_mut(fire.live[0]).unwrap().age, 0);
}

/// `sub_1403F85A0`: a drop puts out what burns within 8 cells along each
/// axis, in every record; a cell at 9 spreads again, by its first fire
/// only; one farther is left alone.
#[test]
fn a_drop_puts_out_what_burns_within_eight_cells() {
    let grid = [([0, 0, 0], 0), ([8, -8, 8], 0), ([9, 0, 0], 0), ([9, 0, 0], 3), ([10, 0, 0], 0), ([0, 2, 0], 1)];
    let g = Geometry::new(faces(&grid), Vec::new(), Vec::new(), vec![faces(&[([0, 2, 0], 1)])], Vec::new());
    let mut fire = BodyFire::new(1);
    for (c, t) in grid {
        fire.add(&g, c, t);
    }
    let mut air = Volume::empty(100.0);
    air.add(crate::fluid::AIR, 100.0);
    for _ in 0..301 {
        fire.tick(&g, &still(), &mut [&mut air]);
    }
    assert_eq!(fire.count(), 5);
    fire.live.clear();
    fire.put_out_near([0, 0, 0]);
    assert_eq!(burning(&fire), BTreeSet::from([(-1, [9, 0, 0], 0), (-1, [9, 0, 0], 3), (-1, [10, 0, 0], 0)]));
    assert_eq!(fire.live, [Live { record: -1, key: morton([9, 0, 0]), kind: 0 }]);
    // What is left goes out with the next, and the tick after asks for
    // event 152.
    fire.put_out_near([10, 5, 0]);
    assert_eq!(fire.count(), 0);
    assert!(fire.live.is_empty() && !fire.is_quiet());
    assert!(fire.tick(&g, &still(), &mut [&mut air]).out);
    assert!(fire.is_quiet());
}

#[test]
fn cells_under_the_water_of_their_compartment_go_out() {
    let grid = [([0, 0, 0], 0), ([0, 3, 0], 0)];
    let g = Geometry::new(faces(&grid), Vec::new(), Vec::new(), vec![faces(&grid)], Vec::new());
    let mut fire = BodyFire::new(1);
    for (c, t) in grid {
        fire.add(&g, c, t);
    }
    let mut v = Volume::empty(10.0);
    v.vol[WATER] = 5.0;
    v.recount();
    fire.drown(&Still, &Level(-100.0), &[Tank { volume: &v, low: 0.0, high: 1.0 }]);
    assert_eq!(burning(&fire), BTreeSet::from([(0, [0, 3, 0], 0)]));
}

#[test]
fn a_component_set_alight_lights_the_other_sides_of_its_faces() {
    let g = Geometry::new(faces(&[([-1, 0, 0], 0), ([0, 1, 0], 3)]), Vec::new(), Vec::new(), Vec::new(), vec![(2, [-1, 0, 0], 0), (2, [0, 1, 0], 3), (3, [9, 9, 9], 1)]);
    let mut fire = BodyFire::new(0);
    fire.ignite_component(&g, 2);
    assert_eq!(burning(&fire), BTreeSet::from([(-1, [-1, 0, 0], 0), (-1, [0, 1, 0], 3)]));
    fire.clear();
    assert!(fire.count() == 0 && fire.live.is_empty());
}

#[test]
fn the_octree_order_takes_x_outermost() {
    assert!(morton([-1, 5, 5]) < morton([0, -5, -5]));
    assert!(morton([0, -1, 5]) < morton([0, 0, -5]));
    assert!(morton([0, 0, -1]) < morton([0, 0, 0]));
}

/// What a joiner is sent of a body's fire (`sub_1403A1940` and the
/// lists about it): cells in the octree's order, their fires with what is
/// not the default, the compartments' list one `<f>` a volume.
#[test]
fn the_records_are_written_as_the_vehicle_document_has_them() {
    let quiet = BodyFire::new(2);
    assert!(!quiet.burns());
    assert_eq!(quiet.to_xml(), "<compartment_fires size=\"2\"><f/><f/></compartment_fires>");
    assert_eq!(BodyFire::new(0).to_xml(), "<compartment_fires/>");
    let mut none = Vec::new();
    BodyFire::new(0).to_binary(&mut none);
    assert_eq!(none, [0, 0, 0, 0, 0, 0]);

    let g = Geometry::new(
        faces(&[([0, 0, 0], 0), ([0, 0, 0], 2), ([-1, 2, 0], 4), ([3, 0, 1], 0)]),
        Vec::new(),
        Vec::new(),
        vec![Vec::new(), faces(&[([3, 0, 1], 0)])],
        Vec::new(),
    );
    let mut fire = BodyFire::new(2);
    fire.ignite(&g, [3, 0, 1]);
    fire.ignite(&g, [0, 0, 0]);
    fire.ignite(&g, [-1, 2, 0]);
    // The first fire is done spreading.
    let first = fire.live[0];
    let f = fire.fire_mut(first).unwrap();
    f.age = 300;
    f.active = false;
    fire.live.remove(0);
    let next = fire.live[0];
    fire.fire_mut(next).unwrap().age = 17;
    assert!(fire.burns());
    assert_eq!(
        fire.to_xml(),
        concat!(
            "<outer_compartment_fires count=\"2\">",
            "<active_fire0><nodes><f type=\"4\" active=\"true\"/></nodes><pos x=\"-1\" y=\"2\"/></active_fire0>",
            "<active_fire1><nodes><f timer=\"17\" active=\"true\"/><f type=\"2\" active=\"true\"/></nodes></active_fire1>",
            "</outer_compartment_fires>",
            "<compartment_fires size=\"2\"><f/><f><f count=\"1\">",
            "<active_fire0><nodes><f timer=\"300\"/></nodes><pos x=\"3\" z=\"1\"/></active_fire0>",
            "</f></f></compartment_fires>",
        )
    );
    let mut bytes = Vec::new();
    fire.to_binary(&mut bytes);
    bytes.extend_from_slice(b"rest");
    let (read, used) = BodyFire::from_binary(&bytes).unwrap();
    assert_eq!(&bytes[used..], b"rest");
    // The reader's: every cell in compartment 0, the active fires back on
    // the list, the outside's first.
    assert_eq!(read.count(), 3);
    assert!(read.outer.values().chain(read.compartments[1].values()).all(|b| b.compartment == 0));
    let live: Vec<_> = read.live.iter().map(|l| (l.record, l.kind)).collect();
    assert_eq!(live, [(-1, 4), (-1, 0), (-1, 2)]);
    let mut again = Vec::new();
    read.to_binary(&mut again);
    assert_eq!(again, bytes[..used]);
    assert!(BodyFire::from_binary(&bytes[..used - 1]).is_none());
}
