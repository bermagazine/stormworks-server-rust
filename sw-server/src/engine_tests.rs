//! End-to-end tests of electricity and modular engines on the server: a
//! car built of the game's definitions (`SW_GAME_ROM`) whose one driven
//! wheel is turned by a modular engine through its clutch, started by its
//! starter on a battery.

use sw_proto::Transform;

use crate::physics::Physics;
use crate::vehicle::Vehicle;

/// Rotations as a vehicle states them (what the definition's x, y and z
/// become). `RIGHT`: the definition's y along +x, its z down - the
/// engine's crank axis, and a wheel's axle, across the car. `LEFT` the
/// same with y along -x (the game's default). `UP` plain.
const RIGHT: &str = "0,0,-1,1,0,0,0,-1,0";
const LEFT: &str = "0,0,1,-1,0,0,0,-1,0";
const UP: &str = "1,0,0,0,1,0,0,0,1";
/// The starter: its belt coupling down, its alignment (its z) along -x,
/// as the drive belt's alignment (its y, turned by `LEFT`).
const STARTER: &str = "0,0,1,0,1,0,-1,0,0";
/// The fuel manifold: its coupling (its -y) toward -z, onto the side of
/// the cylinder.
const INTAKE: &str = "-1,0,0,0,0,1,0,1,0";

/// The car's document: a chassis of blocks, four `wheel_advanced_5`, the
/// front right one on the clutch's shaft; the engine - a drive belt with
/// the starter on it, two crankshafts with a cylinder each, the clutch -
/// across the front; a fuel manifold on the second cylinder; a battery
/// that starts at `charge`; a push button on the starter, a lever at full
/// on the throttle, a lever (from 0) on the clutch.
fn car(charge: f32) -> String {
    let mut parts = String::new();
    let mut put = |d: &str, r: &str, [x, y, z]: [i32; 3], more: &str, inside: &str| {
        parts.push_str(&format!("<c d=\"{d}\"><o r=\"{r}\"{more}><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/>{inside}</o></c>"));
    };
    for x in -3..=2 {
        for z in -10..=0 {
            put("01_block", UP, [x, -1, z], "", "");
        }
    }
    put("wheel_advanced_5", RIGHT, [2, 0, 0], "", "");
    put("wheel_advanced_5", LEFT, [-3, 0, 0], "", "");
    put("wheel_advanced_5", RIGHT, [2, 0, -10], "", "");
    put("wheel_advanced_5", LEFT, [-3, 0, -10], "", "");
    put("modular_engine_drive_belt", LEFT, [-2, 0, 0], "", "");
    put("modular_engine_starter", STARTER, [-2, 1, 0], "", "");
    put("modular_engine_crankshaft", RIGHT, [-1, 0, 0], "", "");
    put("modular_engine_crankshaft", RIGHT, [0, 0, 0], "", "");
    put("modular_engine_clutch", RIGHT, [1, 0, 0], "", "");
    put("modular_engine_cylinder_straight", UP, [-1, 1, 0], "", "");
    put("modular_engine_cylinder_straight", UP, [0, 1, 0], "", "");
    put("modular_engine_intake_manifold", INTAKE, [0, 1, 1], "", "");
    put("battery_small", UP, [0, 0, -5], &format!(" spawn_charge=\"{charge}\""), "");
    put("button_push", UP, [-3, 0, -8], "", "");
    let full = "<max_lever_value text=\"1\" value=\"1\"/><starting_lever_value text=\"1\" value=\"1\"/>";
    put("button_throttle_lever", UP, [-1, 0, -8], " sensitivity=\"0.5\"", full);
    put("button_throttle_lever", UP, [1, 0, -8], " sensitivity=\"0.5\"", "<max_lever_value text=\"1\" value=\"1\"/>");
    let link = |kind: u32, [a, b, c]: [i32; 3], [d, e, f]: [i32; 3]| {
        format!("<logic_node_link type=\"{kind}\"><voxel_pos_0 x=\"{a}\" y=\"{b}\" z=\"{c}\"/><voxel_pos_1 x=\"{d}\" y=\"{e}\" z=\"{f}\"/></logic_node_link>")
    };
    let links = [
        // Battery to starter; button to starter; levers to the fuel
        // manifold's "Throttle" and the clutch's "Clutch Pressure".
        link(4, [0, 0, -5], [-2, 1, 0]),
        // The button and the levers draw from the battery too: without
        // electricity they take no press (`sub_14026EC20`).
        link(4, [0, 0, -5], [-3, 0, -8]),
        link(4, [0, 0, -5], [-1, 0, -8]),
        link(4, [0, 0, -5], [1, 0, -8]),
        link(0, [-3, 0, -8], [-2, 1, 0]),
        link(1, [-1, 0, -8], [0, 1, 1]),
        link(1, [1, 0, -8], [1, 0, 0]),
    ]
    .concat();
    format!("<vehicle><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies><logic_node_links>{links}</logic_node_links></vehicle>")
}

/// What one run came to: the engine's highest speed, the battery at the
/// end, how far the car went.
struct Run {
    most_rps: f32,
    charge: f32,
    moved: f64,
}

fn run(rom: &std::path::Path, floor: &std::path::Path, charge: f32) -> Run {
    let text = car(charge);
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
    assert!(definition.hull.is_some() && definition.stateless.is_none(), "{:?} {:?}", definition.unweighed, definition.stateless);
    let logic = definition.logic.take();
    let transform = Transform { pos: [0.0, 20.62, 0.0], ..Transform::default() };
    let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(11) }];
    let mut physics = Physics::new(Some(floor.to_path_buf()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
    assert!(physics.add(&mut vehicles[0]));
    let drive = vehicles[0].logic.as_ref().unwrap().drive();
    let engines = &drive.modular;
    eprintln!(
        "physics: car (battery {charge}): {} module(s) in {} crank group(s) {:?} and {} manifold group(s); {} electric network(s); {} wheel(s), torque islands {:?}",
        engines.modules.len(),
        engines.e.len(),
        engines.e.iter().map(|e| e.inertia).collect::<Vec<_>>(),
        engines.m.len(),
        drive.power.nets(),
        drive.wheels.len(),
        drive.wheels.iter().map(|w| drive.net.slots[w.slot as usize].island).collect::<Vec<_>>()
    );
    assert_eq!((engines.modules.len(), engines.e.len(), engines.m.len()), (8, 1, 1));
    // Everything but the fuel manifold turns with the crank; the manifold
    // and the cylinders are the manifold group.
    let groups: Vec<(u32, u32, u32)> = engines.modules.iter().map(|m| (m.kind, m.e, m.m)).collect();
    assert!(engines.modules.iter().all(|m| (m.e == 0) == (m.kind != 9) && (m.m == 0) == (m.kind == 9 || m.kind == 1)), "{groups:?}");
    assert!((engines.e[0].inertia - (1.0 + 0.6 + 2.0 * 0.7 + 2.0 * 0.6)).abs() < 1e-5, "{}", engines.e[0].inertia);
    let clutch = engines.modules.iter().find(|m| m.kind == 3).unwrap();
    assert_eq!(drive.net.slots[clutch.torque as usize].island, drive.net.slots[drive.wheels[0].slot as usize].island, "the clutch turns the front right wheel");
    let (mut from, mut most_rps, mut last) = ([0.0; 3], 0.0f32, [0.0f64; 3]);
    for tick in 1..=1200u32 {
        let logic = vehicles[0].logic.as_mut().unwrap();
        // A second to settle; the starter from the first second to the
        // fifth; the clutch lever up from the sixth, for two seconds.
        match tick {
            60 => _ = logic.press([-3, 0, -8], [0.0; 3], true, false),
            300 => _ = logic.press([-3, 0, -8], [0.0; 3], false, false),
            360 => _ = logic.press([1, 0, -8], [0.5, 0.0, 0.0], true, false),
            480 => _ = logic.press([1, 0, -8], [0.5, 0.0, 0.0], false, false),
            _ => {}
        }
        physics.tick_logic(&mut vehicles, tick);
        physics.step(&mut vehicles, tick);
        let pos = vehicles[0].transform.pos;
        if tick == 60 {
            from = pos;
        }
        let drive = vehicles[0].logic.as_ref().unwrap().drive();
        let rps = drive.modular.e[0].rps;
        most_rps = most_rps.max(rps);
        if tick % 60 == 0 {
            let speed = [0, 1, 2].map(|i| (pos[i] - last[i]) * 60.0);
            let battery = drive.power.slots.iter().find(|s| s.p_capacity == 1600.0).map_or(0.0, |s| s.p_charge);
            let starter = drive.modular.modules.iter().find(|m| m.kind == 7).unwrap();
            eprintln!(
                "physics: car (battery {charge}) t {:>2} s: engine {:6.2} rps, starter {:5.2} rps, clutch {:.2}, {:.1} degrees; battery {:.5}; wheel {:6.2} rps; {:.2} m from where it stood, {:.2} m/s",
                tick / 60,
                rps,
                starter.own,
                clutch_of(drive),
                drive.modular.e[0].temp,
                battery,
                drive.wheels[0].state.rotation_speed,
                horizontal(pos, from),
                (speed[0] * speed[0] + speed[2] * speed[2]).sqrt()
            );
        }
        last = pos;
    }
    assert!(vehicles[0].transform.pos.iter().all(|v| v.is_finite()));
    let drive = vehicles[0].logic.as_ref().unwrap().drive();
    let charge = drive.power.slots.iter().find(|s| s.p_capacity == 1600.0).map_or(0.0, |s| s.p_charge);
    Run { most_rps, charge, moved: horizontal(vehicles[0].transform.pos, from) }
}

fn horizontal(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn clutch_of(drive: &sw_core::drive::train::Train) -> f32 {
    drive.modular.modules.iter().find(|m| m.kind == 3).map_or(0.0, |m| m.clutch)
}

/// Starter held -> the engine runs; clutch in -> the car moves. With an
/// empty battery the starter does not turn the engine, and the car stays.
#[test]
fn a_built_car_starts_its_modular_engine_and_drives_off_on_the_clutch() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
        return;
    };
    let rom = std::path::PathBuf::from(rom);
    let floor = crate::physics::tests::floored("modular-car", 20.0);
    let charged = run(&rom, &floor, 1.0);
    let empty = run(&rom, &floor, 0.0);
    std::fs::remove_dir_all(&floor).unwrap();
    eprintln!(
        "physics: car: charged: engine up to {:.1} rps, battery {:.5} at the end, moved {:.2} m; empty: engine up to {:.2} rps, moved {:.2} m",
        charged.most_rps, charged.charge, charged.moved, empty.most_rps, empty.moved
    );
    assert!(charged.most_rps > 50.0, "the engine ran up: {}", charged.most_rps);
    assert!(charged.charge < 1.0 && charged.charge > 0.99, "the starter drew a little: {}", charged.charge);
    assert!(charged.moved > 3.0, "the car drove off: {:.2} m", charged.moved);
    assert!(empty.most_rps < 0.01 && empty.moved < 0.2, "an empty battery starts nothing: {} rps, {:.2} m", empty.most_rps, empty.moved);
}

/// How far a plate of 5 x 5 blocks is tipped after 5 s, in degrees, let
/// go 1.5 m over a floor tilted by 20 degrees about z, with a
/// `wheel_advanced_3` on top whose axle is up (so it never looks for
/// ground, `comp+1122` clear), mirrored in x, with the attributes `more`.
fn tilt_after_a_drop(rom: &std::path::Path, floor: &std::path::Path, more: &str) -> f64 {
    let mut parts = String::new();
    for x in -2..=2 {
        for z in -2..=2 {
            parts.push_str(&format!("<c><o r=\"{UP}\"><vp x=\"{x}\" z=\"{z}\"/></o></c>"));
        }
    }
    parts.push_str(&format!("<c d=\"wheel_advanced_3\" t=\"1\"><o r=\"-1,0,0,0,1,0,0,0,-1\"{more}><vp y=\"1\"/></o></c>"));
    let text = format!("<vehicle><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies></vehicle>");
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
    let logic = definition.logic.take();
    let half = 10f32.to_radians();
    let transform = Transform { pos: [0.0, 21.5, 0.0], rot: [0.0, 0.0, half.sin(), half.cos()] };
    let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(11) }];
    let mut physics = Physics::new(Some(floor.to_path_buf()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
    assert!(physics.add(&mut vehicles[0]));
    for tick in 1..=300u32 {
        physics.tick_logic(&mut vehicles, tick);
        physics.step(&mut vehicles, tick);
    }
    let up = crate::vehicle::rotate(vehicles[0].transform.rot, [0.0, 1.0, 0.0]);
    up[1].clamp(-1.0, 1.0).acos().to_degrees()
}

/// The "wheel stabiliser" players make by editing a wheel's XML (the
/// player's vehicle, 2026-11-22): a ray-cast wheel whose
/// `wheel_size` (-2, below the editor's range) makes its radius
/// `0.225 - 0.25 = -0.025` m. Its ball is made of `20 r` = -0.5 kg
/// (`sub_1402BC300`, `sub_1400F5A50`), and a body of a mass not above 0
/// gets no inertia (`sub_1400EC950`): the ball never turns, and its hinge
/// (about the wheel's axle) holds the body's tilt across the axle. With the
/// axle up the build keeps level, turning only about the vertical - here it
/// keeps the tilt it was let go with, standing on an edge. The same wheel
/// as the editor makes it lets the plate fall flat.
#[test]
fn a_wheel_edited_to_a_negative_size_keeps_its_build_from_tilting() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
        return;
    };
    if !sw_core::space::Space::new().is_bullet() {
        eprintln!("not under Bullet (SW_PHYSICS=bullet): the stabiliser is not checked");
        return;
    }
    let rom = std::path::PathBuf::from(rom);
    let floor = crate::physics::tests::floored("wheel-stabiliser", 20.0);
    let edited = tilt_after_a_drop(&rom, &floor, " wheel_size=\"-2\"");
    let plain = tilt_after_a_drop(&rom, &floor, "");
    std::fs::remove_dir_all(&floor).unwrap();
    eprintln!("physics: wheel stabiliser: tilt after the drop {edited:.2} deg with wheel_size -2, {plain:.2} deg with the editor's wheel");
    assert!((edited - 20.0).abs() < 1.0, "the edited wheel holds the tilt: {edited:.2}");
    assert!(plain < 2.0, "the plain wheel lets the plate fall flat: {plain:.2}");
}
