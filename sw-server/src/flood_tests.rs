//! Water through doors and holes on the server, end to end
//! (`sw_core::logic::flooding`), with hulls built of the game's definitions
//! (`SW_GAME_ROM`): afloat on a flat sea, and against what the same hulls
//! did on the original server v1.15.33 (`fluids.md` 4.2.4).

use sw_core::drive::{BodyFrame, Surroundings};
use sw_core::fluid::Volume;
use sw_core::logic::Logic;
use sw_core::waves::{Ocean, Patch, WaveScale};
use sw_proto::Transform;

use crate::physics::Physics;
use crate::vehicle::Vehicle;

const UP: &str = "1,0,0,0,1,0,0,0,1";
/// A hatch lying flat: its way through (its x) up and down.
const FLAT: &str = "0,1,0,-1,0,0,0,0,1";

/// A sliding hatch in a hull: its middle, how it is turned, and the name of
/// its button, which stands on the roof.
#[derive(Debug, Clone, Copy)]
struct Hatch {
    at: [i32; 3],
    flat: bool,
    name: &'static str,
}

impl Hatch {
    /// The cells it takes: three by six, the opening over the last three
    /// along z.
    fn cells(&self) -> impl Iterator<Item = [i32; 3]> + '_ {
        (-1..=1).flat_map(move |a| (-2..=3).map(move |z| if self.flat { [self.at[0] - a, self.at[1], self.at[2] + z] } else { [self.at[0], self.at[1] + a, self.at[2] + z] }))
    }
}

/// A vehicle's document as it is put together.
#[derive(Default)]
struct Plan {
    /// Each body's components, and the links.
    bodies: Vec<String>,
    links: String,
    fixed: bool,
}

impl Plan {
    /// A component; `more` goes into its `<o>`, `inner` between its tags.
    fn put_with(&mut self, body: usize, d: &str, r: &str, [x, y, z]: [i32; 3], more: &str, inner: &str) {
        self.bodies.resize(self.bodies.len().max(body + 1), String::new());
        self.bodies[body].push_str(&format!("<c d=\"{d}\"><o r=\"{r}\"{more}><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/>{inner}</o></c>"));
    }

    fn put(&mut self, body: usize, d: &str, r: &str, at: [i32; 3], more: &str) {
        self.put_with(body, d, r, at, more, "");
    }

    fn link(&mut self, kind: u32, from: [i32; 3], to: [i32; 3]) {
        let voxel = |n: u32, [x, y, z]: [i32; 3]| format!("<voxel_pos_{n} x=\"{x}\" y=\"{y}\" z=\"{z}\"/>");
        self.links.push_str(&format!("<logic_node_link type=\"{kind}\">{}{}</logic_node_link>", voxel(0, from), voxel(1, to)));
    }

    /// The walls of a box of blocks, without the cells `taken`.
    fn shell(&mut self, body: usize, low: [i32; 3], high: [i32; 3], taken: &[[i32; 3]], heavy: impl Fn([i32; 3]) -> bool) {
        for x in low[0]..=high[0] {
            for y in low[1]..=high[1] {
                for z in low[2]..=high[2] {
                    let at = [x, y, z];
                    if (0..3).any(|i| at[i] == low[i] || at[i] == high[i]) && !taken.contains(&at) {
                        self.put(body, if heavy(at) { "01_block_weight" } else { "01_block" }, UP, at, "");
                    }
                }
            }
        }
    }

    /// A fluid meter, a gas meter and a barometer (as many as `count`) from
    /// `at` on along x, with a dial each from `dial` on ("w1", "g1", "p1", in
    /// the second room "w2" ...), by which an addon reads the original's
    /// compartments every tick.
    fn meters(&mut self, body: usize, room: u32, at: [i32; 3], dial: [i32; 3], count: usize) {
        for (i, (d, name)) in (0..).zip([("water_measure", 'w'), ("gas_measure", 'g'), ("barometer", 'p')].into_iter().take(count)) {
            let along = |[x, y, z]: [i32; 3]| [x + i, y, z];
            self.put(body, d, UP, along(at), "");
            self.put(body, "dial", UP, along(dial), &format!(" custom_name=\"{name}{room}\""));
            self.link(1, along(at), along(dial));
        }
    }

    fn text(self) -> String {
        let bodies: String = self.bodies.iter().zip(1..).map(|(parts, id)| format!("<body unique_id=\"{id}\"><components>{parts}</components></body>")).collect();
        let fixed = if self.fixed { " is_static=\"true\"" } else { "" };
        format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<vehicle data_version=\"3\" bodies_id=\"{}\"{fixed}><authors/><bodies>{bodies}</bodies><logic_node_links>{}</logic_node_links></vehicle>\n",
            self.bodies.len(),
            self.links
        )
    }
}

/// The button `k` of a hull, on its roof.
fn button(k: usize) -> [i32; 3] {
    [6 - 2 * k as i32, 8, -4]
}

/// A box of blocks 17 x 9 x 11, its floor of weight blocks out to `ballast`
/// from the keel, with a wall between two rooms at x = 0 when `rooms`. In
/// each room stand meters, their dials on the roof.
fn hull(ballast: i32, rooms: bool, hatches: &[Hatch]) -> String {
    hull_with(Plan::default(), ballast, rooms, hatches, &[], &[]).text()
}

/// The same with room for other things, the cells `taken`, and buttons for
/// them after the hatches'.
fn hull_with(mut plan: Plan, ballast: i32, rooms: bool, hatches: &[Hatch], taken: &[[i32; 3]], buttons: &[&str]) -> Plan {
    let names: Vec<&str> = hatches.iter().map(|h| h.name).chain(buttons.iter().copied()).collect();
    let dials: &[i32] = if rooms { &[4, -6] } else { &[4] };
    let mut taken = taken.to_vec();
    taken.extend(hatches.iter().flat_map(|h| h.cells().collect::<Vec<_>>()));
    taken.extend((0..names.len()).map(button));
    taken.extend(dials.iter().flat_map(|x| (0..3).map(move |i| [x + i, 8, 4])));
    let heavy = |[_, y, z]: [i32; 3]| y == 0 && z.abs() <= ballast;
    plan.shell(0, [-8, 0, -5], [8, 8, 5], &taken, heavy);
    if rooms {
        for (y, z) in (1..8).flat_map(|y| (-4..5).map(move |z| (y, z))).filter(|(y, z)| !taken.contains(&[0, *y, *z])) {
            plan.put(0, "01_block", UP, [0, y, z], "");
        }
    }
    for (k, hatch) in hatches.iter().enumerate() {
        plan.put(0, "hatch", if hatch.flat { FLAT } else { UP }, hatch.at, "");
        plan.link(0, button(k), hatch.at);
    }
    for (k, name) in names.iter().enumerate() {
        plan.put(0, "button_toggle", UP, button(k), &format!(" custom_name=\"{name}\""));
    }
    for (x, room) in dials.iter().zip(1..) {
        plan.meters(0, room, [*x, 1, 4], [*x, 8, 4], 3);
    }
    plan
}

/// The hatch in a hull's side.
const SIDE: Hatch = Hatch { at: [-8, 3, -1], flat: false, name: "side" };

/// A hull with a custom door in its side: a frame of 7 x 6 cells with a
/// hinge in its lower edge, and a panel on the hinge as a body of its own.
/// The button "door" turns it a fifth of a turn out, "lock" goes to the
/// frame's controller.
fn with_a_custom_door() -> String {
    const Z: i32 = -5;
    let (bottom_right, bottom_left, top_left, top_right) = (UP, "0,-1,0,1,0,0,0,0,1", "-1,0,0,0,-1,0,0,0,1", "0,1,0,-1,0,0,0,0,1");
    let hinge = "0,0,1,0,1,0,-1,0,0";
    let mut taken: Vec<[i32; 3]> = (-3..=3).flat_map(|x| (2..=7).map(move |y| [x, y, Z])).collect();
    taken.extend((-1..=1).map(|x| [x, 1, Z]));
    let mut plan = hull_with(Plan::default(), 2, false, &[], &taken, &["door", "lock"]);
    for (r, x, y) in [(bottom_right, 3, 2), (bottom_left, -3, 2), (top_left, -3, 7), (top_right, 3, 7)] {
        plan.put(0, "door_frame_corner", r, [x, y, Z], "");
    }
    for (x, y) in [(-3, 4), (-3, 5), (3, 4), (3, 5)] {
        plan.put(0, "door_frame_straight", bottom_left, [x, y, Z], "");
    }
    plan.put(0, "door_frame_straight", UP, [1, 7, Z], "");
    plan.put(0, "door_frame_controller", UP, [0, 7, Z], "");
    plan.put(0, "multibody_door_hinge_a", hinge, [0, 1, Z], " gear_ratio=\"2\" input_velocity=\"1\"");
    plan.put(1, "multibody_door_hinge_b", hinge, [0, 3, Z], " gear_ratio=\"2\" input_velocity=\"1\"");
    for (r, x, y) in [(bottom_right, 2, 3), (bottom_left, -2, 3), (top_left, -2, 6), (top_right, 2, 6)] {
        plan.put(1, "door_panel_corner", r, [x, y, Z], "");
    }
    for x in -1..=1 {
        plan.put(1, "door_panel_straight", UP, [x, 6, Z], "");
        (4..=5).for_each(|y| plan.put(1, "01_block", UP, [x, y, Z], ""));
    }
    for (x, y) in [(-2, 4), (-2, 5), (2, 4), (2, 5)] {
        plan.put(1, "door_panel_straight", bottom_left, [x, y, Z], "");
    }
    plan.put_with(0, "gate_float_constant", UP, [-6, 1, -3], "", "<property_output_float_val text=\"0.2\" value=\"0.2\"/>");
    plan.put(0, "gate_float_switch", UP, [-4, 1, -3], "");
    plan.link(0, button(0), [-4, 1, -2]);
    plan.link(1, [-6, 1, -3], [-3, 1, -2]);
    plan.link(1, [-4, 1, -3], [0, 1, Z]);
    plan.link(0, button(1), [0, 7, Z]);
    plan.text()
}

/// A hull with a turret ring in its floor and a box of its own under that.
fn with_a_turret_ring() -> String {
    let down = "1,0,0,0,-1,0,0,0,-1";
    let floor: Vec<[i32; 3]> = (-3..=3).flat_map(|x| (-3..=3).map(move |z| [x, 0, z])).collect();
    let mut plan = hull_with(Plan::default(), 2, false, &[SIDE], &floor, &[]);
    plan.put(0, "multibody_turret_medium_a", down, [0, 0, 3], "");
    plan.put(1, "multibody_turret_medium_b", down, [0, -1, 3], "");
    let rim: Vec<[i32; 3]> = (-2..=2).flat_map(|x| (-2..=2).map(move |z| [x, -2, z])).collect();
    plan.shell(1, [-3, -6, -3], [3, -2, 3], &rim, |at| at[1] == -6);
    plan.meters(1, 2, [-2, -5, 2], [-2, -5, -2], 3);
    plan.text()
}

/// A hull with a dock door in one end that always pulls: the first of a pair
/// with a hatch for the sea in its side as well.
fn with_a_dock(first: bool, fixed: bool) -> String {
    let z = if first { 5 } else { -5 };
    let around: Vec<[i32; 3]> = (-2..=2).flat_map(|x| (2..=6).map(move |y| [x, y, z])).collect();
    let hatches: &[Hatch] = if first { &[SIDE] } else { &[] };
    let mut plan = hull_with(Plan { fixed, ..Plan::default() }, 2, false, hatches, &around, &["dock"]);
    plan.put(0, "door_dock_small", if first { UP } else { "-1,0,0,0,1,0,0,0,-1" }, [0, 4, z], "");
    plan.link(0, button(hatches.len()), [0, 5, z]);
    plan.put(0, "gate_bool_constant", UP, [-6, 1, 0], "");
    plan.link(0, [-6, 1, 0], [0, 6, z]);
    plan.text()
}

/// A box of 5 x 4 x 5 cells that floats in the hull "hold".
fn boat() -> String {
    let mut plan = Plan::default();
    plan.shell(0, [-2, 0, -2], [2, 3, 2], &[], |_| false);
    plan.meters(0, 1, [-1, 1, 1], [-1, 1, -1], 2);
    plan.text()
}

/// The hulls of the original's second run: their names, documents, the names
/// of their buttons, and where they were put.
fn more_hulls() -> Vec<(&'static str, String, &'static [&'static str], [f64; 3])> {
    let fixed = || Plan { fixed: true, ..Plan::default() };
    vec![
        ("panel", with_a_custom_door(), &["door", "lock"], [-556.0, 0.0, -60.0]),
        ("ring", with_a_turret_ring(), &["side"], [-556.0, 0.0, -30.0]),
        ("docka", with_a_dock(true, true), &["side", "dock"], [-556.0, -1.5, 0.0]),
        ("dockb", with_a_dock(false, true), &["dock"], [-556.0, -1.5, 2.75]),
        ("floata", with_a_dock(true, false), &["side", "dock"], [-556.0, 0.0, 30.0]),
        ("floatb", with_a_dock(false, false), &["dock"], [-556.0, 0.0, 32.85]),
        ("hold", hull_with(fixed(), 2, false, &[SIDE], &[], &[]).text(), &["side"], [-556.0, -1.0, 60.0]),
        ("boat", boat(), &[], [-557.0, -0.74, 60.0]),
        ("holed", boat(), &[], [-555.0, -0.74, 60.0]),
        ("oil", full_of_oil(), &["side"], [-556.0, -1.5, 90.0]),
    ]
}

/// A static hull with a hatch in its side, three fifths full of oil.
pub(crate) fn full_of_oil() -> String {
    let mut plan = hull_with(Plan { fixed: true, ..Plan::default() }, 2, false, &[SIDE], &[], &[]);
    plan.put(0, "water_spawner", UP, [-3, 1, 0], " fluid_type=\"5\" fluid_fill=\"0.6\"");
    plan.text()
}

/// The hulls the original server was asked about, each with the names of its
/// hatches.
fn hulls() -> Vec<(&'static str, String, &'static [&'static str])> {
    let roof = Hatch { at: [-4, 8, -1], flat: true, name: "roof" };
    let bottom = Hatch { at: [-4, 0, -1], flat: true, name: "bottom" };
    let inner = Hatch { at: [0, 4, -1], flat: false, name: "inner" };
    vec![
        ("whole", hull(2, false, &[]), &[]),
        ("side", hull(2, false, &[SIDE]), &["side"]),
        ("roof", hull(2, false, &[roof]), &["roof"]),
        ("bottom", hull(2, false, &[bottom, roof]), &["bottom", "roof"]),
        ("rooms", hull(2, true, &[SIDE, inner]), &["side", "inner"]),
    ]
}

/// The hull of that name.
fn of_name(name: &str) -> String {
    hulls().into_iter().find(|h| h.0 == name).unwrap().1
}

fn rom() -> Option<std::path::PathBuf> {
    let rom = std::env::var("SW_GAME_ROM").ok().map(std::path::PathBuf::from);
    if rom.is_none() {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
    }
    rom
}

/// A hull read, its compartments full of air, and its logic.
fn read(text: &str, rom: &std::path::Path) -> (crate::vehicle::Definition, Logic) {
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let mut definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
    assert!(definition.hull.is_some() && definition.stateless.is_none(), "{:?} {:?}", definition.unweighed, definition.stateless);
    let mut logic = definition.logic.take().unwrap();
    logic.set_infinite_batteries(true);
    // The harness bypasses the session's tile-stock pass.
    logic.drive_mut().fluids.initialize_air(None, Some(&mut [5000.0, 5000.0]));
    (definition, logic)
}

/// The litres of water and of gas in a vehicle's compartments, the one the
/// farthest to +x first: "w1", "g1", "w2" ...
fn litres(logic: &Logic) -> Vec<[f64; 2]> {
    let mut rooms: Vec<_> = logic.drive().fluids.compartments.iter().map(|c| (c.centre[0], [f64::from(c.v.liquid()) * 10.0, f64::from(c.v.gas()) * 600.0])).collect();
    rooms.sort_by(|a, b| b.0.total_cmp(&a.0));
    rooms.into_iter().map(|(_, held)| held).collect()
}

/// A hull afloat.
struct Sea {
    physics: Physics,
    vehicles: Vec<Vehicle>,
    tick: u32,
}

impl Sea {
    fn launch(text: &str, physics: Physics, pos: [f64; 3]) -> Option<Sea> {
        let mut sea = Sea { physics, vehicles: Vec::new(), tick: 0 };
        sea.add(text, &rom()?, pos);
        Some(sea)
    }

    /// Another hull, its number the next.
    fn add(&mut self, text: &str, rom: &std::path::Path, pos: [f64; 3]) {
        let (definition, logic) = read(text, rom);
        let state = crate::vehicle::VehicleState::new(definition.state.clone().unwrap(), Some(&logic));
        let transform = Transform { pos, ..Transform::default() };
        self.vehicles.push(Vehicle { transform, definition, logic: Some(logic), state: Some(state), ..crate::vehicle::tests::small(self.vehicles.len() as u32 + 1) });
        assert!(self.physics.add(self.vehicles.last_mut().unwrap()));
    }

    /// One of [`hulls`] at rest on a flat sea.
    fn calm(name: &str) -> Option<Sea> {
        let y = [("whole", -1.32), ("side", -1.34), ("roof", -1.35), ("bottom", -0.89), ("rooms", -1.46)].iter().find(|h| h.0 == name).unwrap().1;
        let mut sea = Sea::launch(&of_name(name), Physics::new(None, Vec::new()), [0.0, y, 0.0])?;
        // It bobs a long while.
        for _ in 0..20 {
            sea.run(300);
            if sea.physics.asleep(1).iter().all(|asleep| *asleep) {
                break;
            }
        }
        Some(sea)
    }

    fn run(&mut self, ticks: u32) {
        for _ in 0..ticks {
            self.tick += 1;
            self.physics.board_mut().spill.tick();
            self.physics.tick_logic(&mut self.vehicles, self.tick);
            let board = self.physics.board_mut();
            board.spill = board.give_back_spill();
            self.physics.step(&mut self.vehicles, self.tick);
        }
    }

    fn logic(&mut self) -> &mut Logic {
        self.vehicles[0].logic.as_mut().unwrap()
    }

    /// Presses the button of the hatch `k`.
    fn press(&mut self, k: usize) {
        press(self.logic(), k);
    }

    /// The hole of the hull "whole" ([`harm`]), and its repair.
    fn harm(&mut self, given: bool) {
        harm(self.logic(), given);
    }

    /// The litres of water in its rooms.
    fn water(&mut self) -> Vec<f64> {
        litres(self.logic()).into_iter().map(|held| held[0]).collect()
    }

    fn height(&self) -> f64 {
        self.vehicles[0].transform.pos[1]
    }

    /// The first body of a hull, and how high its centre of mass is.
    fn frame(&mut self, k: usize) -> BodyFrame {
        self.physics.frames_of(self.vehicles[k].id).unwrap()[0]
    }

    fn middle(&mut self, k: usize) -> f64 {
        let centre = self.vehicles[k].definition.centres[0].map(f64::from);
        sw_core::fire::Place::world(&self.frame(k), centre)[1]
    }
}

/// Presses the button `k` of a hull.
fn press(logic: &mut Logic, k: usize) {
    for pressed in [true, false] {
        assert!(logic.press(button(k), [0.0; 3], pressed, false).is_some(), "nothing to press at {:?}", button(k));
    }
}

/// What the original was told: `server.addDamage(id, 100, 8, 2, 0, 0.25)`
/// in the side of the hull "whole", and the same mended.
fn harm(logic: &mut Logic, given: bool) {
    if given {
        logic.damage_mut().contact(0, [2.0, 0.5, 0.0], 80000.0, 0.25, &mut Vec::new());
    } else {
        logic.repair_damage(0, [8, 2, 0], 80000, 0.5, &mut Vec::new());
    }
}

/// A hatch below the waterline lets the sea in while it is open, and only
/// then: the hull wakes, lies deeper by what it holds, and floats on when
/// it is shut in time.
#[test]
fn an_open_hatch_under_water_floods_the_hull_until_it_is_shut() {
    let Some(mut sea) = Sea::calm("side") else { return };
    let (afloat, air) = (sea.height(), litres(sea.logic())[0][1]);
    assert_eq!(sea.water(), [0.0]);
    assert!(sea.physics.asleep(1).iter().all(|asleep| *asleep), "a hull on a flat sea comes to rest");
    sea.press(0);
    sea.run(4);
    assert_eq!(sea.water(), [0.0], "the leaf still covers the opening");
    sea.run(296);
    let first = sea.water()[0];
    assert!(first > 500.0, "{first}");
    sea.run(300);
    let second = sea.water()[0];
    assert!(second > first + 300.0, "{first} {second}");
    let deeper = sea.height();
    assert!(deeper < afloat - 0.1, "{deeper} after {afloat}");
    sea.press(0);
    sea.run(60);
    let (shut, gas) = (sea.water(), litres(sea.logic())[0][1]);
    sea.run(600);
    assert_eq!(sea.water(), shut, "nothing goes through a shut hatch");
    assert!(shut[0] < 5000.0 && gas <= air, "{shut:?} {gas}");
    assert!((sea.height() - afloat).abs() < 1.0, "it floats: {}", sea.height());
}

/// A hatch above the water lets nothing in; one in the bottom with the one
/// in the roof open sinks the hull.
#[test]
fn a_hatch_in_the_roof_stays_dry_and_one_in_the_bottom_sinks_the_hull() {
    let Some(mut sea) = Sea::calm("roof") else { return };
    let afloat = sea.height();
    sea.press(0);
    sea.run(900);
    assert_eq!(sea.water(), [0.0]);
    assert!((sea.height() - afloat).abs() < 0.2, "{} after {afloat}", sea.height());
    let Some(mut sea) = Sea::calm("bottom") else { return };
    sea.press(0);
    sea.run(600);
    // The air it cannot let out keeps it afloat.
    let trapped = sea.water()[0];
    assert!(trapped > 100.0 && sea.height() > -3.0, "{trapped} at {}", sea.height());
    sea.press(1);
    sea.run(1800);
    assert!(sea.water()[0] > 3.0 * trapped && sea.height() < -10.0, "{:?} at {}", sea.water(), sea.height());
}

/// A room fills through the other: the outer one alone while the door
/// between them is shut.
#[test]
fn a_bulkhead_door_keeps_the_water_in_one_room() {
    let Some(mut sea) = Sea::calm("rooms") else { return };
    sea.press(0);
    sea.run(900);
    let outer = sea.water();
    assert!(outer[0] == 0.0 && outer[1] > 1000.0, "{outer:?}");
    sea.press(1);
    sea.run(3000);
    let both = sea.water();
    assert!(both[0] > 10.0 && both[1] > outer[1], "{both:?}");
}

/// Damage to a block under water lets the sea in until it is mended. The
/// hull sleeps on while the water is too little to wake it, as the
/// original's did while 240 l ran in.
#[test]
fn a_hole_floods_the_hull_until_it_is_mended() {
    let Some(mut sea) = Sea::calm("whole") else { return };
    let afloat = sea.height();
    sea.harm(true);
    assert!(sea.logic().damage().is_breached());
    sea.run(600);
    let first = sea.water()[0];
    sea.run(3000);
    let second = sea.water()[0];
    assert!(first > 50.0 && second > first + 50.0, "{first} {second}");
    assert_eq!(sea.height(), afloat);
    sea.harm(false);
    sea.run(1);
    assert!(!sea.logic().damage().is_breached());
    let mended = sea.water();
    sea.run(600);
    assert_eq!(sea.water(), mended);
}

/// Water that weighs enough wakes a hull that rests, and it goes down
/// (`sub_1400F8460`'s rule: 0.837 m/s2 of its mass, 2 N a litre).
#[test]
fn a_hull_at_rest_wakes_when_enough_water_is_in_it() {
    for (litres, wakes) in [(400.0, false), (900.0, true)] {
        let Some(mut sea) = Sea::calm("whole") else { return };
        let afloat = sea.height();
        assert_eq!(sea.physics.asleep(1), [true]);
        sea.harm(true);
        let room = &mut sea.logic().drive_mut().fluids.compartments[0].v;
        room.vol[sw_core::fluid::SEA_WATER] = litres / 10.0;
        room.recount();
        sea.run(30);
        assert_eq!(sea.physics.asleep(1), [!wakes], "{litres} l");
        assert_eq!(sea.height() < afloat - 0.05, wakes, "{} after {afloat} with {litres} l", sea.height());
    }
}

/// A body is in the water of the compartment that carries it, a static hold's
/// as a ship's (`sub_1403EFF20`, `sub_1404AC420`): the boat lies on the floor
/// of the dry hold and floats in the flooded one, as high as the original's
/// did with that much in it. A hole in it lets in the sea all the same
/// (`sub_140402010`), its water's damping is the water's, and the static hull
/// has no patch of the sea of its own (`body+5152`).
#[test]
fn a_boat_floats_in_a_flooded_hold() {
    use sw_core::drive::Waters;
    let Some(rom) = rom() else { return };
    let hulls = more_hulls();
    let mut sea = Sea { physics: Physics::new(None, Vec::new()), vehicles: Vec::new(), tick: 0 };
    for name in ["hold", "boat", "holed"] {
        let hull = hulls.iter().find(|hull| hull.0 == name).unwrap();
        sea.add(&hull.1, &rom, hull.3);
    }
    hole_in_the_boat(&mut sea.vehicles[2]);
    sea.run(300);
    let water = |sea: &Sea, k: usize| litres(sea.vehicles[k].logic.as_ref().unwrap())[0][0];
    assert_eq!(sea.frame(0).waters, Waters::Sea);
    assert_eq!(water(&sea, 0), 0.0);
    let around = sea.frame(1).waters;
    assert!(matches!(around, Waters::Level(level) if level < -10.0), "{around:?}");
    let y = sea.middle(1);
    assert!((y + 0.43481).abs() < 0.01, "{y}");
    assert!(water(&sea, 2) > 20.0, "{}", water(&sea, 2));
    // The hold's litres and the boat's height each 100 ticks, as the
    // original's hold filled: the boat rises by steps, asleep between them.
    let filled = [
        (4567.5, -0.43481),
        (4755.1, -0.41633),
        (4947.0, -0.41633),
        (5115.5, -0.35154),
        (5281.1, -0.34766),
        (5450.2, -0.34766),
        (5623.6, -0.32620),
        (5749.2, -0.26871),
        (5907.2, -0.26057),
        (6044.5, -0.26057),
        (6174.3, -0.22516),
        (6305.0, -0.20416),
        (6424.7, -0.20416),
    ];
    // At which height it falls asleep is the solver's: only Bullet's is the
    // original's to the centimetre.
    let within = if sea.physics.is_bullet() { 0.035 } else { 0.065 };
    let mut from = 4374.1;
    for (to, height) in filled {
        for tick in 1..=100 {
            let litres = from + (to - from) * tick as f32 / 100.0;
            room_of(&mut sea, 0).vol[sw_core::fluid::SEA_WATER] = litres / 10.0;
            room_of(&mut sea, 0).recount();
            sea.run(1);
        }
        from = to;
        let y = sea.middle(1);
        assert!((y - height).abs() < within, "{to} l: {y}, the original's {height}");
    }
    // The water gone, it lies on the floor again.
    room_of(&mut sea, 0).vol[sw_core::fluid::SEA_WATER] = 0.0;
    room_of(&mut sea, 0).recount();
    sea.run(300);
    let y = sea.middle(1);
    assert!((y + 0.43481).abs() < 0.02, "{y}");
}

/// Radiation that goes out of a room through an open hatch contaminates the
/// place of the opening (0x1403F0640, 0x140277AD0), where whoever is outside
/// reads it; through a hole none does.
#[test]
fn radiation_that_goes_out_through_a_hatch_stays_there() {
    for (name, hatch) in [("side", true), ("whole", false)] {
        let text = of_name(name).replacen("<vehicle ", "<vehicle is_static=\"true\" ", 1);
        let Some(mut sea) = Sea::launch(&text, Physics::new(None, Vec::new()), [0.0, 50.0, 0.0]) else { return };
        // Enough for the little that mixes with the air outside to last.
        room_of(&mut sea, 0).rad = 100_000.0;
        sea.run(5);
        assert!(sea.physics.board_mut().hazards.contamination.is_empty(), "{name}, shut and whole");
        if hatch {
            sea.press(0);
        } else {
            sea.harm(true);
        }
        sea.run(300);
        let gas = litres(sea.logic())[0][1];
        let spots = sea.physics.board_mut().hazards.contamination.clone();
        println!("{name}: {gas} l of gas, {spots:?}");
        if !hatch {
            assert!(spots.is_empty(), "{spots:?}");
            continue;
        }
        let [spot] = spots[..] else { panic!("{spots:?}") };
        let middle = [-2.0, 50.75, 0.25];
        assert!((0..3).all(|k| (spot.at[k] - middle[k]).abs() < 0.3), "{:?}", spot.at);
        assert!(spot.amount > 0.1, "{}", spot.amount);
        assert_eq!(sea.physics.board_mut().hazards.radiation(spot.at, None), spot.amount);
    }
}

/// What the original was told: `server.addDamage(id, 100, 2, 1, 0, 0.25)`.
fn hole_in_the_boat(vehicle: &mut Vehicle) {
    vehicle.logic.as_mut().unwrap().damage_mut().contact(0, [0.5, 0.25, 0.0], 80000.0, 0.25, &mut Vec::new());
}

/// The first compartment of a vehicle.
fn room_of(sea: &mut Sea, k: usize) -> &mut Volume {
    &mut sea.vehicles[k].logic.as_mut().unwrap().drive_mut().fluids.compartments[0].v
}

/// The water of a hull at rest is looked at too (`sub_1403F0200` gives it its
/// forces every tick): waves that rise wake it.
#[test]
fn waves_wake_a_hull_that_rests() {
    let Some(mut sea) = Sea::calm("whole") else { return };
    assert_eq!(sea.physics.asleep(1), [true]);
    let afloat = sea.height();
    sea.physics.set_sea(5, [-0.5, 0.67, 0.0005]);
    for tick in 1..=600 {
        sea.physics.sea_step([-0.5, 0.67, 0.0005], tick);
        sea.run(1);
        if !sea.physics.asleep(1)[0] && (sea.height() - afloat).abs() > 0.02 {
            return;
        }
    }
    panic!("it slept on through the waves at {}", sea.height());
}

/// A hull whose hatches stay shut is, to the bit, where and what it is
/// without any of this.
#[test]
fn a_shut_and_whole_hull_is_as_it_was_before_there_was_flooding() {
    let Some(rom) = rom() else { return };
    let run = |without: bool| {
        let mut sea = Sea::launch(&of_name("rooms"), Physics::new(None, Vec::new()), [0.0, 0.5, 0.0]).unwrap();
        // Waves, so that it moves all the while.
        sea.physics.set_sea(5, [-0.05, 0.067, 0.00005]);
        if without {
            sea.logic().forget_openings();
        }
        let mut seen: Vec<(Transform, Vec<Volume>)> = Vec::new();
        for tick in 1..=900 {
            sea.physics.sea_step([-0.05, 0.067, 0.00005], tick);
            sea.run(1);
            let rooms = sea.logic().drive().fluids.compartments.iter().map(|c| c.v).collect();
            seen.push((sea.vehicles[0].transform, rooms));
        }
        seen
    };
    assert!(rom.exists());
    let (with, without) = (run(false), run(true));
    assert!(with.iter().map(|(at, _)| at.pos[1].to_bits()).collect::<std::collections::HashSet<_>>().len() > 300, "it moves");
    assert!(with == without);
}

/// A client that has the vehicle's state is told what its rooms hold: the
/// change of the block brings its copy to the server's water.
#[test]
fn a_client_is_told_the_water_in_the_rooms() {
    let Some(mut sea) = Sea::calm("side") else { return };
    sea.vehicles[0].write_state();
    let state = sea.vehicles[0].state.as_mut().unwrap();
    let mut copy = state.give(2);
    copy = sw_proto::delta::apply(&copy, &state.ask(2)).unwrap();
    let at = sea.vehicles[0].definition.state.as_ref().unwrap().compartments[0].at + 12 + 4 * sw_core::fluid::SEA_WATER;
    let held = |copy: &[u8]| f32::from_le_bytes(copy[at..at + 4].try_into().unwrap());
    assert_eq!(held(&copy), 0.0);
    sea.press(0);
    let mut last = 0.0;
    for _ in 0..4 {
        sea.run(150);
        sea.vehicles[0].write_state();
        let change = sea.vehicles[0].state.as_mut().unwrap().change_for(2).unwrap();
        copy = sw_proto::delta::apply(&copy, &change).unwrap();
        let water = sea.logic().drive().fluids.compartments[0].v.vol[sw_core::fluid::SEA_WATER];
        assert!(water > last && held(&copy) == water, "{water} after {last}, told {}", held(&copy));
        last = water;
    }
}

/// Two docked vehicles, a room behind each dock door: with both doors open
/// the water of one runs into the other, with one of them shut it stays.
#[test]
fn water_goes_through_two_docked_doors_that_are_both_open() {
    let Some(rom) = rom() else { return };
    let boxed = |dock: i32, far: i32, turn: &str| {
        let mut parts = format!("<c d=\"door_dock_small\"><o r=\"{turn}\"><vp x=\"0\" y=\"0\" z=\"{dock}\"/></o></c>");
        for x in -3i32..=3 {
            for y in -3i32..=3 {
                for z in dock.min(far)..=dock.max(far) {
                    let through = z == dock && x.abs() < 3 && y.abs() < 3;
                    if (x.abs() == 3 || y.abs() == 3 || z == dock || z == far) && !through {
                        parts.push_str(&format!("<c d=\"01_block\"><o r=\"{UP}\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>"));
                    }
                }
            }
        }
        format!("<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies></vehicle>")
    };
    let mut physics = Physics::new(None, Vec::new());
    let mut vehicles: Vec<Vehicle> = [boxed(0, -6, UP), boxed(1, 7, "-1,0,0,0,1,0,0,0,-1")]
        .iter()
        .zip(5..)
        .map(|(text, id)| {
            let (definition, logic) = read(text, &rom);
            assert_eq!(logic.drive().fluids.compartments.len(), 1);
            Vehicle { transform: Transform { pos: [0.0, 20.0, 0.0], ..Transform::default() }, definition, logic: Some(logic), ..crate::vehicle::tests::small(id) }
        })
        .collect();
    vehicles.iter_mut().for_each(|v| assert!(physics.add(v)));
    let mut tick = 0;
    let mut run = |vehicles: &mut Vec<Vehicle>, open: [bool; 2], ticks: u32| {
        for _ in 0..ticks {
            tick += 1;
            for (v, open) in vehicles.iter_mut().zip(open) {
                let logic = v.logic.as_mut().unwrap();
                let door = logic.moving().doors[0];
                logic.values_mut().0[door.dock.unwrap().attract as usize] = true;
                logic.values_mut().0[door.input as usize] = open;
            }
            physics.tick_logic(vehicles, tick);
            physics.step(vehicles, tick);
        }
        [0, 1].map(|i: usize| litres(vehicles[i].logic.as_ref().unwrap())[0][0])
    };
    run(&mut vehicles, [false; 2], 5);
    assert!(vehicles.iter().all(|v| v.logic.as_ref().unwrap().moving().doors[0].dock.unwrap().partner), "docked");
    let room = &mut vehicles[0].logic.as_mut().unwrap().drive_mut().fluids.compartments[0].v;
    room.vol[sw_core::fluid::SEA_WATER] = room.cap * 0.6;
    room.recount();
    let full = f64::from(room.liquid()) * 10.0;
    assert_eq!(run(&mut vehicles, [true, false], 300), [full, 0.0]);
    let [first, second] = run(&mut vehicles, [true, true], 600);
    assert!(second > 100.0 && (first + second - full).abs() < 1.0, "{first} {second} of {full}");
    let shut = run(&mut vehicles, [false, true], 120);
    assert_eq!(run(&mut vehicles, [false, true], 120), shut);
}

/// The frame of a hull's one body from what `server.getVehiclePos` told:
/// where its centre of mass (`weight`, in the grid) is, and m2, m6, m10, m1
/// and m3 of its matrix.
fn frame(at: [f64; 3], m: [f64; 5], weight: [f32; 3]) -> BodyFrame {
    let [a2, b2, c2, a1, a3] = m;
    // The other two of the y axis, square to the x axis with the z axis'
    // height (z = x cross y).
    let square = a1 * a1 + a3 * a3;
    let (dot, cross) = (-b2 * a2, c2);
    let (b1, b3) = ((a1 * dot + a3 * cross) / square, (a3 * dot - a1 * cross) / square);
    let c = [a2 * b3 - a3 * b2, c2, a1 * b2 - a2 * b1];
    let axes = [[a1, a2, a3], [b1, b2, b3], c].map(|axis| axis.map(|v| v as f32));
    let centre = [0, 1, 2].map(|i| at[i] - (0..3).map(|k| f64::from(axes[k][i] * weight[k])).sum::<f64>());
    BodyFrame { centre, axes, velocity: [0.0; 3], spin: [0.0; 3], mass: 1500.0, body_mass: 1500.0, gravity: 10.0, carried: false, waters: sw_core::drive::Waters::Patch, mass_centre: [0.0; 3] }
}

/// The sea alone, around a hull held where the original's was.
struct Swell(Ocean);

impl Surroundings for Swell {
    fn ray(&self, _: [f64; 3], _: [f32; 3], _: f32) -> Option<sw_core::drive::wheel::Contact> {
        None
    }

    fn water(&self, x: f64, z: f64) -> f64 {
        self.0.height(x, z)
    }

    fn sea(&self, low: [f64; 3], high: [f64; 3]) -> Option<Patch> {
        (low[1] <= self.0.highest()).then(|| self.0.patch(low, high))
    }
}

/// A hull held, whose rooms alone go on.
struct Held {
    logic: Logic,
    weight: [f32; 3],
}

impl Held {
    fn of(text: &str, rom: &std::path::Path) -> Held {
        let (definition, logic) = read(text, rom);
        Held { logic, weight: definition.centres[0] }
    }

    /// Puts the leaves of its hatches where they are to be.
    fn set(&mut self, open: impl Fn(usize) -> bool) {
        for (hatch, door) in self.logic.moving_mut().doors.iter_mut().enumerate() {
            door.state.reading = f64::from(door.params.limits[usize::from(open(hatch))]);
        }
    }

    /// Puts litres of water and of gas into its rooms, in [`litres`]' order.
    fn fill(&mut self, rooms: &[[f64; 2]]) {
        let list = &mut self.logic.drive_mut().fluids.compartments;
        let mut order: Vec<usize> = (0..list.len()).collect();
        order.sort_by(|a, b| list[*b].centre[0].total_cmp(&list[*a].centre[0]));
        for (i, [water, gas]) in order.into_iter().zip(rooms) {
            let v = &mut list[i].v;
            let (gas, temp) = ((gas / 600.0) as f32, v.temp);
            *v = Volume::empty(v.cap);
            v.temp = temp;
            v.vol[sw_core::fluid::SEA_WATER] = (water / 10.0) as f32;
            (v.vol[sw_core::fluid::NITROGEN], v.vol[sw_core::fluid::OXYGEN], v.vol[sw_core::fluid::CO2]) = (gas * 0.7896, gas * 0.21, gas * 0.0004);
            v.recount();
        }
    }

    fn tick(&mut self, at: [f64; 3], m: [f64; 5], sea: &Swell) {
        let frames = [frame(at, m, self.weight)];
        self.logic.tick_bodies(Some((&frames, sea)), true);
    }
}

/// The original's meters and dials show what was in a room two ticks ago.
const LAG: u32 = 2;
/// Its hulls' ticks were this many behind the world's.
const WORLD: u32 = 683;

/// A stretch of the original's run in which a hull's body rested (it slept
/// while water went in): where it was, what its rooms held at first, and
/// what they held later, as its meters told: litres of water and gas.
struct Rest {
    hull: &'static str,
    open: bool,
    at: [f64; 3],
    m: [f64; 5],
    from: (u32, &'static [[f64; 2]]),
    then: &'static [(u32, &'static [[f64; 2]])],
}

const RESTS: [Rest; 5] = [
    // The hole, made at the first tick.
    Rest {
        hull: "whole",
        open: false,
        at: [-555.60688, -0.69391, -60.60921],
        m: [0.03702, 0.99750, -0.06013, 0.99931, 0.00091],
        from: (901, &[[0.0, 14718.75]]),
        then: &[(962, &[[23.7230, 14718.75]]), (1202, &[[110.2413, 14718.75]]), (1502, &[[190.2853, 14715.2930]]), (1802, &[[243.8979, 14693.5684]])],
    },
    // The hatch in the side, half under water.
    Rest {
        hull: "side",
        open: true,
        at: [-555.24026, -1.09091, -30.83095],
        m: [0.02341, 0.99626, -0.08319, 0.99923, -0.03163],
        from: (2161, &[[1867.7024, 13258.3555]]),
        then: &[(2222, &[[2038.2867, 13116.7344]]), (2282, &[[2192.1399, 12971.2734]]), (2402, &[[2483.8765, 12641.2588]]), (2500, &[[2739.5129, 12405.9004]])],
    },
    // Both hatches, the outer room's water coming to the inner door's sill.
    Rest {
        hull: "rooms",
        open: true,
        at: [-555.50625, -1.16112, 59.30569],
        m: [0.28025, 0.95992, 0.00419, 0.95761, 0.06669],
        from: (2001, &[[0.0, 7224.5728], [2667.3193, 4468.2871]]),
        then: &[
            (2122, &[[0.0, 7222.8452], [2796.5735, 4331.9253]]),
            (2362, &[[0.0, 7215.3799], [2987.4380, 4129.5737]]),
            (2602, &[[2.4531, 7211.5171], [3115.8313, 3995.0679]]),
            (2980, &[[27.3022, 7172.1396], [3210.8257, 3888.8735]]),
        ],
    },
    // The same with the outer hatch shut: from room to room alone.
    Rest {
        hull: "rooms",
        open: false,
        at: [-555.52654, -1.33020, 59.29893],
        m: [0.32418, 0.94599, 0.00165, 0.94367, 0.06621],
        from: (3241, &[[33.8782, 7213.1743], [3286.4673, 3837.5974]]),
        then: &[(3302, &[[36.2858, 7210.6729], [3284.0603, 3840.0962]]), (3482, &[[42.9116, 7203.7979], [3277.4343, 3846.9780]]), (3722, &[[50.7607, 7195.6455], [3269.5864, 3855.1272]])],
    },
    // On the ground 22 m down, both hatches under water, nearly full.
    Rest {
        hull: "bottom",
        open: true,
        at: [-555.75942, -22.52757, 30.21929],
        m: [0.04670, 0.99878, 0.01596, 0.94195, -0.33249],
        from: (3164, &[[11756.6133, 4972.3984]]),
        then: &[(3222, &[[11959.3477, 4645.0659]]), (3282, &[[12161.2314, 4328.2651]]), (3332, &[[12323.1436, 4063.5891]])],
    },
];

/// The wind of the original's waves in that run (event 138), by the world's
/// tick, straight between these; their amplitude was 0.00005, their seed 5.
const WIND: [(u32, f32, f32); 13] = [
    (0, -0.06674, 0.05941),
    (449, -0.06625, 0.05956),
    (569, -0.06378, 0.06026),
    (1048, -0.05678, 0.06438),
    (1512, -0.04986, 0.06761),
    (1796, -0.04557, 0.0692),
    (2263, -0.03796, 0.06912),
    (2741, -0.0309, 0.06833),
    (2997, -0.02743, 0.06766),
    (3211, -0.0276, 0.06463),
    (3276, -0.02787, 0.06421),
    (4197, -0.0333, 0.06157),
    (4325, -0.03374, 0.06133),
];

/// The waves' numbers at a tick of such a table.
fn wind(table: &[(u32, f32, f32)], world: u32) -> [f32; 3] {
    let next = table.iter().position(|w| w.0 > world).unwrap_or(table.len() - 1);
    let (a, b) = (table[next - 1], table[next]);
    let part = ((world - a.0) as f32 / (b.0 - a.0) as f32).min(1.0);
    [a.1 + (b.1 - a.1) * part, a.2 + (b.2 - a.2) * part, 0.00005]
}

/// The same of the second run ([`more_hulls`]), whose hulls' ticks were this
/// many behind the world's.
const WIND_2: [(u32, f32, f32); 10] = [
    (0, -0.06723, 0.05925),
    (425, -0.06674, 0.05941),
    (688, -0.06205, 0.06135),
    (1637, -0.04798, 0.06836),
    (1947, -0.04304, 0.06926),
    (2923, -0.02841, 0.06787),
    (3036, -0.02741, 0.06715),
    (3276, -0.02787, 0.06421),
    (4325, -0.03374, 0.06133),
    (4913, -0.03548, 0.06034),
];
const WORLD_2: u32 = 651;

/// When the buttons of that run's hulls were pressed, which were put in the sea
/// every tenth tick from the fifth on, and the litres of water and gas their
/// meters told.
const PRESSED: [(u32, &str, usize); 15] = [
    (400, "panel", 0),
    (400, "ring", 0),
    (400, "docka", 0),
    (400, "floata", 0),
    (400, "oil", 0),
    (1000, "docka", 1),
    (1000, "floata", 1),
    (1000, "hold", 0),
    (1000, "panel", 0),
    (1500, "dockb", 0),
    (1500, "floatb", 0),
    (1800, "panel", 1),
    (2400, "dockb", 0),
    (2400, "panel", 0),
    (2400, "ring", 0),
];
const TOLD_2: [(&str, &[(u32, [f64; 2])], f64); 6] = [
    // A custom door, open from 400 to 1000; the hull floats.
    ("panel", &[(400, [0.0, 14718.7500]), (600, [1349.4055, 13407.1660]), (998, [4892.9683, 10211.2871]), (1500, [5070.3413, 10020.2686])], 120.0),
    // The box under a turret ring, on the ground 21 m down.
    ("ring", &[(800, [1549.8512, 504.7726]), (1500, [1641.3464, 354.2676]), (2398, [1678.6143, 293.8384])], 25.0),
    // Two docked hulls that do not move: a hatch from 400, the dock doors'
    // way from 1500 to 2400.
    ("docka", &[(400, [0.0, 15000.0]), (998, [1585.2721, 13631.2168]), (1600, [3185.0662, 12020.6074]), (2398, [4846.3472, 10335.8789])], 10.0),
    ("dockb", &[(1500, [0.0, 14859.3750]), (1600, [0.0, 15115.9072]), (2000, [7.7879, 15123.3574]), (2398, [143.8856, 14979.9033]), (2600, [201.7921, 14899.8682])], 10.0),
    // A static hull with two boats in it.
    ("hold", &[(1052, [110.9164, 14797.5176]), (1500, [1115.7355, 13803.8838]), (2400, [3134.4790, 11798.6680])], 15.0),
    // Oil and air at first, sea water in the end; it does not move either.
    ("oil", &[(420, [8258.6201, 14673.7988]), (600, [5097.8027, 10616.5283]), (900, [5402.5342, 9612.3545]), (1200, [5937.7695, 9033.1387])], 40.0),
];
/// What `server.getOilSpill` told of the sea there: the oil that ran out, and
/// ran with the water into every hull that was open.
const OIL_2: [(u32, f32); 7] = [(360, 0.0), (420, 51.516), (480, 190.788), (600, 262.693), (900, 98.460), (1140, 0.49953), (1260, 0.00237)];

/// A custom door, a turret ring and two docked dock doors let through what the
/// original's did, and the oil of a hull goes onto the sea as its did.
#[test]
fn a_custom_door_a_ring_and_docks_fill_as_the_originals_meters_told() {
    let Some(rom) = rom() else { return };
    let hulls = more_hulls();
    let of = |name: &str| hulls.iter().position(|hull| hull.0 == name).unwrap();
    let mut physics = Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/island12.xml".to_owned())]);
    physics.set_sea(5, wind(&WIND_2, 0));
    let mut sea = Sea { physics, vehicles: Vec::new(), tick: 0 };
    for world in 1..=2600 - LAG + WORLD_2 {
        sea.physics.sea_step(wind(&WIND_2, world), world);
        sea.run(1);
        let Some(t) = world.checked_sub(WORLD_2) else { continue };
        if let Some(hull) = hulls.get(t as usize / 10).filter(|_| t % 10 == 5) {
            sea.add(&hull.1, &rom, hull.3);
        }
        if t == 400 {
            hole_in_the_boat(&mut sea.vehicles[of("holed")]);
        }
        for (_, name, k) in PRESSED.iter().filter(|pressed| pressed.0 == t) {
            press(sea.vehicles[of(name)].logic.as_mut().unwrap(), *k);
        }
        for (name, told, within) in TOLD_2 {
            let Some((_, there)) = told.iter().find(|told| told.0 == t + LAG) else { continue };
            // How fast a motor shuts a leaf against its weight, to the
            // tenth, only Bullet's solver gives.
            if name == "dockb" && t > 2400 && !sea.physics.is_bullet() {
                continue;
            }
            let here = litres(sea.vehicles[of(name)].logic.as_ref().unwrap())[0];
            eprintln!("physics: flood: {name} at {t}: {there:?} there, {here:.4?} here");
            assert!((0..2).all(|i| (there[i] - here[i]).abs() < within), "{name} at {t}: {there:?} there, {here:?} here");
        }
        if let Some((_, there)) = OIL_2.iter().find(|told| told.0 == t + LAG) {
            let here = sea.physics.board_mut().spill.at([-556.0, 0.0, 90.0]);
            eprintln!("physics: flood: oil on the sea at {t}: {there} there, {here} here");
            // Two of the hulls that take it in float free, each on its own way.
            assert!((there - here).abs() < 12.0, "oil on the sea at {t}: {there} there, {here} here");
        }
    }
}

/// The rooms of hulls held where the original's rested, on its waves, fill
/// as the original's meters told, to a few litres.
#[test]
fn the_rooms_fill_as_the_originals_meters_told() {
    let Some(rom) = rom() else { return };
    let mut sea = Swell(Ocean::new(5));
    // The one island near.
    sea.0.set_scale(Some(std::sync::Arc::new(WaveScale::of_host([(0, 0)]))));
    let mut held: Vec<Held> = RESTS.iter().map(|rest| Held::of(&of_name(rest.hull), &rom)).collect();
    let last = RESTS.iter().map(|rest| rest.then.last().unwrap().0).max().unwrap();
    for world in 1..=last - LAG + WORLD {
        sea.0.set_params(wind(&WIND, world));
        sea.0.advance(world);
        for (rest, held) in RESTS.iter().zip(&mut held) {
            let (from, first) = rest.from;
            let (begin, end) = (from - LAG + 1, rest.then.last().unwrap().0 - LAG);
            let Some(t) = world.checked_sub(WORLD).filter(|t| (begin..=end).contains(t)) else { continue };
            if t == begin {
                held.fill(first);
                if rest.hull == "whole" {
                    harm(&mut held.logic, true);
                }
            }
            // The second hatch of "rooms", the inner one, is open in both.
            held.set(|hatch| rest.open || hatch == 1);
            held.tick(rest.at, rest.m, &sea);
            if let Some((t, told)) = rest.then.iter().find(|r| r.0 == t + LAG) {
                let here = litres(&held.logic);
                for (there, here) in told.iter().zip(&here) {
                    let apart = [0, 1].map(|i| (there[i] - here[i]).abs());
                    assert!(apart[0] < 6.0 && apart[1] < 6.0, "{} at {t}: {there:?} there, {here:?} here", rest.hull);
                }
                eprintln!("physics: flood: {} at {t}: {told:?} there, {here:.4?} here", rest.hull);
            }
        }
    }
}

/// A recording of the lab's of hulls on the original server, a line each:
/// `tile X Y FILE`, `wave TICK X Z A`, `TICK at HULL T X Y Z M2 M6 M10 M1 M3
/// W1 G1 P1 ...`, `TICK press HULL BUTTON T`, `TICK hole ...` and `TICK
/// mended ...`; of [`hulls`] by their numbers (`SW_FLOOD_TRUTH`), and of
/// [`more_hulls`] by their names, with `TICK spawned HULL ID OK T` and `TICK
/// oil T AMOUNT` (`SW_FLOOD_TRUTH_2`).
struct Truth {
    rom: std::path::PathBuf,
    tiles: Vec<(i32, i32, String)>,
    waves: Vec<(u32, [f32; 3])>,
    /// By the world's tick; the words after it.
    told: Vec<(u32, Vec<String>)>,
}

/// What it told of a hull in a tick: the world's tick, the hull's, its
/// place and matrix, its meters.
struct Told {
    world: u32,
    t: u32,
    numbers: Vec<f64>,
}

impl Told {
    fn frame(&self, weight: [f32; 3]) -> BodyFrame {
        let n = &self.numbers;
        frame([n[0], n[1], n[2]], [n[3], n[4], n[5], n[6], n[7]], weight)
    }

    fn litres(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        self.numbers[8..].chunks(3).map(|m| [m[0], m[1]])
    }
}

impl Truth {
    fn read(variable: &str) -> Option<Truth> {
        let Ok(path) = std::env::var(variable) else {
            eprintln!("{variable} is not set: there is no recording of the original server, nothing checked");
            return None;
        };
        let text = std::fs::read_to_string(path).unwrap();
        let mut truth = Truth { rom: rom()?, tiles: Vec::new(), waves: Vec::new(), told: Vec::new() };
        for line in text.lines() {
            let words: Vec<&str> = line.split(' ').collect();
            match words[0] {
                "tile" => truth.tiles.push((words[1].parse().unwrap(), words[2].parse().unwrap(), words[3].to_owned())),
                "wave" => truth.waves.push((words[1].parse().unwrap(), [2, 3, 4].map(|i| words[i].parse().unwrap()))),
                tick => truth.told.push((tick.parse().unwrap(), words[1..].iter().map(|w| (*w).to_owned()).collect())),
            }
        }
        Some(truth)
    }

    fn physics(&self) -> Physics {
        let mut physics = Physics::new(Some(self.rom.clone()), self.tiles.clone());
        physics.set_sea(5, self.waves[0].1);
        physics
    }

    fn step_sea(&self, physics: &mut Physics, tick: u32) {
        let params = self.waves.iter().take_while(|w| w.0 <= tick).last().unwrap_or(&self.waves[0]).1;
        physics.sea_step(params, tick);
    }

    fn of_hull(&self, name: &str) -> Vec<Told> {
        let number = |w: &String| w.parse().unwrap_or(f64::NAN);
        self.told
            .iter()
            .filter(|(_, w)| w[0] == "at" && w[1] == name)
            .map(|(world, w)| Told { world: *world, t: w[2].parse().unwrap(), numbers: w[3..].iter().map(number).collect() })
            .collect()
    }

    /// Which of a hull's hatches was pressed in a tick, and whether the
    /// hole was made (`true`) or mended.
    fn done(&self, world: u32, name: &str, hatches: &[&str]) -> (Vec<usize>, Option<bool>) {
        let mut done = (Vec::new(), None);
        for (_, w) in self.told.iter().filter(|(at, _)| *at == world) {
            match w[0].as_str() {
                "press" if w[1] == name => done.0.extend(hatches.iter().position(|h| *h == w[2])),
                "hole" | "mended" if name == "whole" => done.1 = Some(w[0] == "hole"),
                _ => {}
            }
        }
        done
    }
}

/// The hulls held, tick by tick, where the original's were and on its
/// waves, their hatches opened and their damage done when its were: how far
/// the water and gas of every room are from what its meters showed.
#[test]
fn the_rooms_fill_as_the_originals_did_tick_by_tick() {
    let Some(truth) = Truth::read("SW_FLOOD_TRUTH") else { return };
    // How long after its button the leaf of a hatch lets water through, and
    // no more: as measured, for the leaves are not moved here.
    const OPENS: u32 = 8;
    const SHUTS: u32 = 43;
    for (k, (name, hull, hatches)) in hulls().into_iter().enumerate() {
        let told = truth.of_hull(&(k + 1).to_string());
        let mut physics = truth.physics();
        let mut held = Held::of(&hull, &truth.rom);
        let (mut tick, mut ours) = (0, Vec::new());
        let mut pressed: Vec<(u32, usize)> = Vec::new();
        for now in &told {
            while tick < now.world {
                tick += 1;
                truth.step_sea(&mut physics, tick);
            }
            let (hatch, hole) = truth.done(now.world, name, hatches);
            pressed.extend(hatch.into_iter().map(|h| (now.t, h)));
            if let Some(given) = hole {
                harm(&mut held.logic, given);
            }
            held.set(|hatch| pressed.iter().filter(|p| p.1 == hatch).enumerate().filter(|(n, p)| now.t >= p.0 + if n % 2 == 0 { OPENS } else { SHUTS }).count() % 2 == 1);
            let frames = [now.frame(held.weight)];
            held.logic.tick_bodies(Some((&frames, &OnlySea(&physics))), true);
            ours.push(litres(&held.logic));
        }
        for room in 0..ours[0].len() {
            for (i, of) in ["water", "gas"].into_iter().enumerate() {
                let apart = told.iter().skip(LAG as usize).zip(&ours).map(|(now, ours)| (now.t, (now.litres().nth(room).unwrap()[i] - ours[room][i]).abs()));
                let (t, most) = apart.fold((0, 0.0), |most, now| if now.1 > most.1 { now } else { most });
                let (there, here) = (told.last().unwrap().litres().nth(room).unwrap()[i], ours[ours.len() - 1 - LAG as usize][room][i]);
                eprintln!("physics: flood truth: {name}: {of} of room {}: {most:.4} l apart at most (at tick {t}), at the end {there} there and {here:.4} here", room + 1);
                assert!(most < 15.0, "{name}: {of} of room {}", room + 1);
            }
        }
    }
}

/// The sea of a world, and nothing else of it.
struct OnlySea<'a>(&'a Physics);

impl Surroundings for OnlySea<'_> {
    fn ray(&self, _: [f64; 3], _: [f32; 3], _: f32) -> Option<sw_core::drive::wheel::Contact> {
        None
    }

    fn water(&self, x: f64, z: f64) -> f64 {
        self.0.water_height(x, z)
    }

    fn sea(&self, low: [f64; 3], high: [f64; 3]) -> Option<Patch> {
        self.0.sea_patch(low, high)
    }
}

/// The hulls let go on the original's waves where its were dropped, their
/// buttons pressed and their damage done when its were: how high they float
/// and what is in them, beside what the original told.
#[test]
fn the_hulls_float_and_sink_as_the_originals_did() {
    let Some(truth) = Truth::read("SW_FLOOD_TRUTH") else { return };
    for (k, (name, hull, hatches)) in hulls().into_iter().enumerate() {
        let told = truth.of_hull(&(k + 1).to_string());
        let weight = read(&hull, &truth.rom).0.centres[0];
        let mut sea = Sea::launch(&hull, truth.physics(), told[0].frame(weight).centre).unwrap();
        sea.tick = told[0].world - 1;
        let mut most = [0.0f64; 2];
        // For how many ticks each lay still, asleep.
        let (mut slept, mut before) = ([0u32; 2], None);
        for now in &told {
            while sea.tick < now.world {
                truth.step_sea(&mut sea.physics, sea.tick + 1);
                sea.run(1);
            }
            let (pressed, hole) = truth.done(now.world, name, hatches);
            pressed.into_iter().for_each(|hatch| sea.press(hatch));
            if let Some(given) = hole {
                sea.harm(given);
            }
            let ticks = now.t - before.map_or(now.t, |before: &Told| before.t);
            if before.is_some_and(|before| before.numbers[..8] == now.numbers[..8]) {
                slept[0] += ticks;
            }
            slept[1] += if sea.physics.asleep(1)[0] { ticks } else { 0 };
            before = Some(now);
            if now.t >= 840 && now.t % 120 == 0 {
                // The height of the middle of its mass, near enough for a
                // hull that lies nearly level.
                let (there, here) = (now.numbers[1], sea.height() + f64::from(weight[1]));
                let (water, ours) = (now.litres().map(|held| held[0]).collect::<Vec<_>>(), sea.water());
                eprintln!("physics: flood truth: {name} {}: y {there:.3} there, {here:.3} here; water {water:.1?} there, {ours:.1?} here", now.t);
                // Under the surface it goes down 4 m a second.
                if there > -2.0 || there < -22.0 {
                    most[0] = most[0].max((here - there).abs());
                }
                most[1] = water.iter().zip(&ours).fold(most[1], |most, (a, b)| most.max((a - b).abs()));
            }
        }
        eprintln!("physics: flood truth: {name}: at most {:.3} m and {:.1} l apart; asleep for {} ticks there, {} here", most[0], most[1], slept[0], slept[1]);
        assert!(most[0] < 0.5 && most[1] < 300.0, "{name}: {most:?}");
    }
}

/// The second run's hulls - a custom door, a turret ring, two pairs of docks,
/// a hold with two boats in it, one with oil - put in the sea where and when
/// the original's were and worked as they were.
#[test]
fn doors_rings_docks_and_holds_do_as_the_originals_did() {
    let Some(truth) = Truth::read("SW_FLOOD_TRUTH_2") else { return };
    let hulls = more_hulls();
    let told: Vec<Vec<Told>> = hulls.iter().map(|hull| truth.of_hull(hull.0)).collect();
    let mut sea = Sea { physics: truth.physics(), vehicles: Vec::new(), tick: 0 };
    let mut most = vec![[0.0f64; 3]; hulls.len()];
    // The oil on the sea now and in the two ticks before.
    let (mut oil, mut spilt) = ([0.0f32; 1 + LAG as usize], 0.0f32);
    let last = truth.told.last().unwrap().0;
    let mut said = truth.told.iter().peekable();
    while sea.tick < last {
        truth.step_sea(&mut sea.physics, sea.tick + 1);
        sea.run(1);
        oil.rotate_left(1);
        oil[LAG as usize] = sea.physics.board_mut().spill.at([-556.0, 0.0, 90.0]);
        while let Some((_, w)) = said.next_if(|(at, _)| *at <= sea.tick) {
            let of = |name: &str| hulls.iter().position(|hull| hull.0 == name).unwrap();
            match w[0].as_str() {
                "spawned" => {
                    let hull = &hulls[of(&w[1])];
                    sea.add(&hull.1, &truth.rom, hull.3);
                }
                "press" => {
                    let k = of(&w[1]);
                    press(sea.vehicles[k].logic.as_mut().unwrap(), hulls[k].2.iter().position(|b| *b == w[2]).unwrap());
                }
                "oil" => {
                    let there: f32 = w[2].parse().unwrap();
                    spilt = spilt.max((there - oil[0]).abs());
                }
                "hole" => hole_in_the_boat(&mut sea.vehicles[of("holed")]),
                _ => {}
            }
        }
        for (k, hull) in hulls.iter().enumerate() {
            let Ok(i) = told[k].binary_search_by_key(&sea.tick, |now| now.world) else { continue };
            // The dials show what was in the rooms at the last line; the box
            // under the ring has the only compartment there.
            let (now, Some(shown)) = (&told[k][i], told[k].get(i + 1)) else { continue };
            let Some(there) = shown.litres().filter(|held| !held[0].is_nan()).nth(usize::from(hull.0 == "ring")).filter(|_| now.t >= 200) else { continue };
            let here = litres(sea.vehicles[k].logic.as_ref().unwrap())[0];
            let up = sea.middle(k);
            for (most, apart) in most[k].iter_mut().zip([now.numbers[1] - up, there[0] - here[0], there[1] - here[1]]) {
                *most = most.max(apart.abs());
            }
            if now.t % 200 == 0 {
                eprintln!("physics: flood truth: {} {}: y {:.3} there, {up:.3} here; {there:.1?} there, {here:.1?} here", hull.0, now.t, now.numbers[1]);
            }
        }
    }
    eprintln!("physics: flood truth: the oil on the sea: at most {spilt:.2} l apart");
    assert!(spilt < 12.0, "{spilt}");
    for (hull, most) in hulls.iter().zip(&most) {
        eprintln!("physics: flood truth: {}: at most {:.3} m, {:.1} l of water and {:.1} l of gas apart", hull.0, most[0], most[1], most[2]);
        // Those that float free roll on their own; the one with the custom
        // door goes down at the end.
        let within = match hull.0 {
            "panel" => [5.0, 800.0],
            "floata" | "floatb" => [2.0, 400.0],
            "ring" => [1.5, 60.0],
            _ => [0.1, 60.0],
        };
        assert!(most[0] < within[0] && most[1].max(most[2]) < within[1], "{}: {most:?}", hull.0);
    }
}

/// Writes the hulls' files into the folder `SW_FLOOD_HULLS`, for the
/// original server.
#[test]
fn the_hulls_for_the_original_server() {
    let Ok(folder) = std::env::var("SW_FLOOD_HULLS") else { return };
    for (name, text) in hulls().into_iter().map(|h| (h.0, h.1)).chain(more_hulls().into_iter().map(|h| (h.0, h.1))) {
        std::fs::write(std::path::Path::new(&folder).join(format!("{name}.xml")), text).unwrap();
    }
}

/// What the openings of a large ship cost a tick: the vehicle file
/// `SW_FLOOD_VEHICLE` held in the sea with every door shut, with every door
/// open, on the water and a few metres under it, and with holes.
#[test]
#[ignore = "a measurement"]
fn what_the_openings_of_a_ship_cost() {
    let (Some(rom), Ok(path)) = (rom(), std::env::var("SW_FLOOD_VEHICLE")) else { return };
    let mut held = Held::of(&std::fs::read_to_string(path).unwrap(), &rom);
    let mut sea = Swell(Ocean::new(5));
    sea.0.set_scale(Some(std::sync::Arc::new(WaveScale::of_host([(0, 0)]))));
    let level = [0.0, 1.0, 0.0, 1.0, 0.0];
    let mut tick = 0;
    let mut measure = |held: &mut Held, open: bool, y: f64, what: &str| {
        sw_core::prof::set_on(true);
        sw_core::prof::take();
        let mut whole = std::time::Duration::ZERO;
        for _ in 0..600 {
            tick += 1;
            sea.0.set_params([-0.05, 0.067, 0.00005]);
            sea.0.advance(tick);
            // The mesh under the ship is there: its own water asks for it.
            for at in 0..1024 {
                sea.0.height(-615.0 + f64::from(at % 32) * 3.9, -120.0 + f64::from(at / 32) * 3.9);
            }
            held.set(|_| open);
            let began = std::time::Instant::now();
            held.tick([-555.0, y, -60.0], level, &sea);
            whole += began.elapsed();
        }
        let flooding = sw_core::prof::take()[sw_core::prof::Zone::Flooding as usize].1;
        sw_core::prof::set_on(false);
        let water: f64 = litres(&held.logic).iter().map(|held| held[0]).sum();
        eprintln!("physics: flood cost: {what}: {:.1} us a tick of {:.1}; {water:.0} l in it", flooding.as_secs_f64() / 600.0 * 1e6, whole.as_secs_f64() / 600.0 * 1e6);
    };
    let (rooms, doors) = (held.logic.drive().fluids.compartments.len(), held.logic.moving().doors.len());
    eprintln!("physics: flood cost: {rooms} compartments, {doors} doors");
    measure(&mut held, false, 0.0, "shut");
    measure(&mut held, true, 0.0, "open");
    measure(&mut held, true, -4.0, "open, 4 m lower");
    let boxes: Vec<_> = held.logic.drive().fluids.compartments.iter().map(|c| (c.body, c.walls)).collect();
    for (body, [low, high]) in boxes {
        let at = [low[0], (low[1] + high[1]) / 2, (low[2] + high[2]) / 2].map(|v| v as f32 * 0.25);
        held.logic.damage_mut().contact(body, at, 80000.0, 0.5, &mut Vec::new());
    }
    measure(&mut held, false, -4.0, "shut, a hole in each room's side");
}
