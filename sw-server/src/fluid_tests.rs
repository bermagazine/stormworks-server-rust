//! End-to-end tests of fluids on the server (`sw_core::fluid`), with
//! vehicles built of the game's definitions (`SW_GAME_ROM`) on the open
//! sea: a hull whose sealed compartment takes on ballast through a pump
//! and gives it back through another, and a raft with a full tank on one
//! side.

use sw_core::fluid::net::Kind;
use sw_proto::Transform;

use crate::physics::Physics;
use crate::vehicle::Vehicle;

const UP: &str = "1,0,0,0,1,0,0,0,1";
/// A port turned over: its mouth (its +y) down, its fluid face up.
const OVER: &str = "1,0,0,0,-1,0,0,0,-1";
/// A pump standing up, "Fluid In" (its -x) at the bottom looking down.
const PUMP_UP: &str = "0,1,0,-1,0,0,0,0,1";
/// A pump standing on its head, "Fluid In" at the top looking up.
const PUMP_DOWN: &str = "0,-1,0,1,0,0,0,0,1";

fn document(parts: &str) -> String {
    format!("<vehicle><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies><logic_node_links/></vehicle>")
}

fn put(parts: &mut String, d: &str, r: &str, [x, y, z]: [i32; 3], more: &str) {
    parts.push_str(&format!("<c d=\"{d}\"><o r=\"{r}\"{more}><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>"));
}

/// The ballast hull: a closed box of blocks, 9 x 7 x 9 voxels, empty
/// inside. In its floor at x = -2 a port to the sea, a pump standing on
/// it, and a port on the pump whose mouth is in the box: the pump fills
/// the box. At x = +2 the same the other way round: it empties it. In
/// the roof a port to the air over one inside, so the box breathes.
fn ballast_hull() -> String {
    let mut parts = String::new();
    let special = [[-2, 0, 0], [2, 0, 0], [0, 6, 2]];
    for x in -4i32..=4 {
        for y in 0..=6 {
            for z in -4i32..=4 {
                let shell = x.abs() == 4 || z.abs() == 4 || y == 0 || y == 6;
                if shell && !special.contains(&[x, y, z]) {
                    put(&mut parts, "01_block", UP, [x, y, z], "");
                }
            }
        }
    }
    // Filling: sea port, pump (in at the bottom), port into the box.
    put(&mut parts, "water_inlet", OVER, [-2, 0, 0], "");
    put(&mut parts, "water_pump", PUMP_UP, [-2, 2, 0], " max_force_scale=\"1\"");
    put(&mut parts, "water_inlet", UP, [-2, 4, 0], "");
    // Emptying: sea port, pump (in at the top), port into the box.
    put(&mut parts, "water_inlet", OVER, [2, 0, 0], "");
    put(&mut parts, "water_pump", PUMP_DOWN, [2, 2, 0], " max_force_scale=\"1\"");
    put(&mut parts, "water_inlet", UP, [2, 4, 0], "");
    // The vent: a port to the air in the roof, one into the box under it.
    put(&mut parts, "water_inlet", UP, [0, 6, 2], "");
    put(&mut parts, "water_inlet", OVER, [0, 5, 2], "");
    document(&parts)
}

/// A raft of blocks, 17 x 3 x 9, with a `fluid_tank_large` on it 1.5 m
/// to the side (+x), full of water or empty.
fn raft(fill: f32) -> String {
    let mut parts = String::new();
    for x in -8..=8 {
        for y in 0..=2 {
            for z in -4..=4 {
                put(&mut parts, "01_block", UP, [x, y, z], "");
            }
        }
    }
    put(&mut parts, "fluid_tank_large", UP, [6, 5, 0], &format!(" fluid_type=\"0\" fluid_fill=\"{fill}\""));
    document(&parts)
}

fn launched(text: &str, rom: &std::path::Path, y: f64, id: u32) -> (Physics, Vec<Vehicle>) {
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let mut definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
    assert!(definition.hull.is_some() && definition.stateless.is_none(), "{:?} {:?}", definition.unweighed, definition.stateless);
    let mut logic = definition.logic.take();
    if let Some(logic) = logic.as_mut() {
        logic.set_infinite_batteries(true);
        // The direct physics harness bypasses Session's tile-stock pass.
        logic.drive_mut().fluids.initialize_air(None, Some(&mut [500.0, 200.0]));
    }
    let transform = Transform { pos: [0.0, y, 0.0], ..Transform::default() };
    let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(id) }];
    let mut physics = Physics::new(None, Vec::new());
    assert!(physics.add(&mut vehicles[0]));
    (physics, vehicles)
}

/// Oil on the sea keeps a vehicle at rest awake where it can come to its
/// ports, and nowhere else.
#[test]
fn oil_wakes_only_a_vehicle_it_can_reach() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let rom = std::path::PathBuf::from(rom);
    for (text, y, own, far) in [(ballast_hull(), 0.0, true, false), (ballast_hull(), 500.0, false, false), (raft(0.0), 0.0, false, false)] {
        let (mut physics, vehicles) = launched(&text, &rom, y, 7);
        physics.set_sea(1, [0.0, 0.07, 5.0e-5]);
        let reaches = |physics: &Physics| physics.oil_reaches(&vehicles[0], vehicles[0].logic.as_ref().unwrap());
        assert!(!reaches(&physics), "no oil at all");
        physics.board_mut().spill.set([30_000.0, 0.0, 30_000.0], 100.0);
        assert_eq!(reaches(&physics), far, "oil 42 km away, at {y} m");
        physics.board_mut().spill.set([0.0; 3], 100.0);
        assert_eq!(reaches(&physics), own, "oil under it, at {y} m");
    }
}

/// The class-24 load path (`sub_1403C8E40`) gives every volume of a
/// body's parts one ambient sample. The two physics flooders in the game's
/// container trace have the same value in all six temperature words.
/// A synthetic diesel tank returns its live contents once and its
/// serialized class-24 volume is emptied (`sub_1405FD1D0`).
#[test]
fn a_synthetic_workbench_tank_returns_fuel_once_and_clears_state() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let rom = std::path::PathBuf::from(rom);
    let text = raft(0.5).replace("fluid_type=\"0\"", "fluid_type=\"1\"");
    let (_physics, mut vehicles) = launched(&text, &rom, 0.0, 71);
    let mut vehicle = vehicles.remove(0);
    let layout = vehicle.definition.state.clone().expect("tank state layout");
    vehicle.state = Some(crate::vehicle::VehicleState::new(layout.clone(), vehicle.logic.as_ref()));
    let amount = |vehicle: &Vehicle| {
        let fluids = &vehicle.logic.as_ref().unwrap().drive().fluids;
        let mut fuel = [0.0f32; 2];
        for compartment in &fluids.compartments {
            fuel[0] += compartment.v.vol[sw_core::fluid::DIESEL];
            fuel[1] += compartment.v.vol[sw_core::fluid::JET_FUEL];
        }
        for part in &fluids.parts {
            if let Kind::Tank { v, compressed: false, .. } = &part.kind {
                fuel[0] += v.vol[sw_core::fluid::DIESEL];
                fuel[1] += v.vol[sw_core::fluid::JET_FUEL];
            }
        }
        fuel
    };
    let before = amount(&vehicle);
    assert!(before[0] > 0.0, "the synthetic tank starts with diesel: {before:?}");
    let (returned, money) = vehicle.take_workbench_resources();
    assert_eq!(money, 0);
    assert_eq!(returned.diesel.to_bits(), before[0].to_bits());
    assert_eq!(returned.jet.to_bits(), before[1].to_bits());
    assert_eq!(amount(&vehicle), [0.0, 0.0]);
    for (index, _part) in layout.components.iter().enumerate().filter(|(_, part)| part.class == 24) {
        for (_, at, _) in layout.fields(index).filter(|(name, _, _)| name.starts_with("contained_volume")) {
            let state = vehicle.state.as_ref().unwrap().block();
            for fluid in [sw_core::fluid::DIESEL, sw_core::fluid::JET_FUEL] {
                let field = at + 12 + 4 * fluid;
                assert_eq!(f32::from_le_bytes(state[field..field + 4].try_into().unwrap()), 0.0);
            }
        }
    }
    assert_eq!(vehicle.take_workbench_resources(), (sw_script::addon::TileInventory::default(), 0));
}

#[test]
fn class24_volumes_receive_the_body_ambient_at_load() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let rom = std::path::PathBuf::from(rom);
    let text = raft(0.0).replace(
        "</components>",
        "<c d=\"physics_flooder\"><o><vp x=\"-1\" y=\"4\"/></o></c><c d=\"physics_flooder\"><o><vp x=\"1\" y=\"4\"/></o></c></components>",
    );
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
    let layout = definition.state.clone().unwrap();
    let places: Vec<[usize; 3]> = layout.components.iter().enumerate().filter(|(_, part)| part.class == 24).map(|(part, _)| {
        ["contained_volume", "contained_volume_secondary", "contained_volume_tertiary"].map(|name| layout.field(part, name).unwrap().0)
    }).collect();
    assert_eq!(places.len(), 3); // one tank, two flooders
    let logic = definition.logic.take();
    let state = crate::vehicle::VehicleState::new(layout, logic.as_ref());
    let mut vehicle = Vehicle {
        transform: Transform { pos: [0.0, 80.0, 0.0], ..Transform::default() },
        definition,
        logic,
        state: Some(state),
        ..crate::vehicle::tests::small(42)
    };
    let mut physics = Physics::new(None, Vec::new());
    assert!(physics.add(&mut vehicle));
    let expected = sw_core::logic::sensor::temperature(sw_core::weather::CALM_FIELD, f64::NEG_INFINITY, [0.0, 80.0, 0.0]);
    assert_ne!(expected, 20.0);
    let words: Vec<usize> = places.into_iter().flatten().collect();
    let read = |vehicle: &Vehicle, at: usize| {
        let block = vehicle.state.as_ref().unwrap().bytes();
        f32::from_le_bytes(block[at + 4..at + 8].try_into().unwrap())
    };
    for &at in &words {
        assert_eq!(read(&vehicle, at).to_bits(), expected.to_bits(), "class-24 volume temperature at byte {at}");
    }
    assert!(!vehicle.first_spawn, "the original clears is_first_spawn after the first load");

    // Sending the same vehicle back to its workbench removes and adds its
    // physics again. The original has already cleared is_first_spawn, so
    // this second add must preserve all three volume temperatures.
    physics.remove(vehicle.id);
    vehicle.transform.pos[1] = 800.0;
    assert!(physics.add(&mut vehicle));
    for &at in &words {
        assert_eq!(read(&vehicle, at).to_bits(), expected.to_bits(), "temperature reseeded at byte {at}");
    }
}

/// `sub_1403AE9C0` ticks a fixed body's compartment before its parts,
/// even if that body has no sensors and nothing is driving it.
#[test]
fn a_fixed_compartment_splits_air_without_sensors() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let rom = std::path::PathBuf::from(rom);
    let text = ballast_hull().replacen("<vehicle>", "<vehicle is_static=\"true\">", 1);
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
    assert!(definition.is_static);
    let layout = definition.state.clone().unwrap();
    let compartment = *layout.compartments.first().expect("the hull has an enclosed volume");
    let air = compartment.capacity() / 60.0;
    let logic = definition.logic.take();
    assert!(!logic.as_ref().unwrap().senses());
    let state = crate::vehicle::VehicleState::new(layout, logic.as_ref());
    let mut vehicle = Vehicle {
        transform: Transform { pos: [0.0, 80.0, 0.0], ..Transform::default() },
        definition,
        logic,
        state: Some(state),
        ..crate::vehicle::tests::small(43)
    };
    let mut physics = Physics::new(None, Vec::new());
    assert!(physics.add(&mut vehicle));
    let before = vehicle.logic.as_ref().unwrap().drive().fluids.compartments[0].v;
    assert_eq!(before.total.to_bits(), air.to_bits());
    assert_eq!(before.vol[sw_core::fluid::AIR].to_bits(), air.to_bits());
    let block = vehicle.state.as_ref().unwrap().bytes();
    for at in [compartment.at, compartment.at + 12 + 4 * sw_core::fluid::AIR] {
        assert_eq!(f32::from_le_bytes(block[at..at + 4].try_into().unwrap()).to_bits(), air.to_bits());
    }
    assert!(before.temp < 20.0);
    let mut vehicles = vec![vehicle];
    physics.tick_logic(&mut vehicles, 1);
    let after = vehicle_compartment(&vehicles[0]);
    assert_eq!(after.vol[sw_core::fluid::AIR], 0.0);
    assert_eq!(after.vol[sw_core::fluid::NITROGEN].to_bits(), (air * 0.7896_f32).to_bits());
    assert_eq!(after.vol[sw_core::fluid::OXYGEN].to_bits(), (air * 0.21_f32).to_bits());
    assert_eq!(after.vol[sw_core::fluid::CO2].to_bits(), (air * 0.0004_f32).to_bits());
    assert!(after.temp > before.temp, "the compartment's 20 C blend must advance on this tick");
    vehicles[0].write_state();
    let block = vehicles[0].state.as_ref().unwrap().bytes();
    let n_at = compartment.at + 12 + 4 * sw_core::fluid::NITROGEN;
    assert_eq!(f32::from_le_bytes(block[n_at..n_at + 4].try_into().unwrap()).to_bits(), after.vol[sw_core::fluid::NITROGEN].to_bits());
}

fn vehicle_compartment(vehicle: &Vehicle) -> sw_core::fluid::Volume {
    vehicle.logic.as_ref().unwrap().drive().fluids.compartments[0].v
}

/// How far a vehicle leans about its z axis, radians; positive when its
/// +x side is up.
fn roll(rot: [f32; 4]) -> f64 {
    2.0 * f64::from(rot[2]).atan2(f64::from(rot[3]))
}

/// The ballast hull floats; pump one on: sea water fills the box and the
/// hull sits deeper; pump one off and pump two on: the water goes back to
/// the sea and the hull rises.
#[test]
fn a_hull_takes_on_ballast_through_a_pump_and_gives_it_back() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
        return;
    };
    let rom = std::path::PathBuf::from(rom);
    let (mut physics, mut vehicles) = launched(&ballast_hull(), &rom, -0.5, 21);
    let fluids = &vehicles[0].logic.as_ref().unwrap().drive().fluids;
    let pumps: Vec<u32> = fluids.parts.iter().filter(|p| matches!(p.kind, Kind::Pump { .. })).map(|p| p.inputs[0]).collect();
    let mouths: Vec<u32> = fluids.parts.iter().map(|p| p.compartment).collect();
    eprintln!(
        "physics: ballast hull: {} kg, {} compartment(s) of {:?} units, {} island(s), {} part(s), mouths in {:?}, pumps' switches {:?}",
        vehicles[0].definition.mass,
        fluids.compartments.len(),
        fluids.compartments.iter().map(|c| c.v.cap).collect::<Vec<_>>(),
        fluids.islands.len(),
        fluids.parts.len(),
        mouths,
        pumps
    );
    assert_eq!((fluids.compartments.len(), fluids.islands.len(), pumps.len()), (1, 5, 2));
    let mut tick = 0u32;
    let mut run = |physics: &mut Physics, vehicles: &mut Vec<Vehicle>, ticks: u32, on: [bool; 2], until: &dyn Fn(f32) -> bool| {
        for _ in 0..ticks {
            tick += 1;
            {
                let logic = vehicles[0].logic.as_mut().unwrap();
                let (bools, _, _) = logic.values_mut();
                for (place, on) in pumps.iter().zip(on) {
                    bools[*place as usize] = on;
                }
            }
            physics.tick_logic(vehicles, tick);
            physics.step(vehicles, tick);
            let water = vehicles[0].logic.as_ref().unwrap().drive().fluids.compartments[0].v.liquid();
            if tick % 300 == 0 {
                let c = &vehicles[0].logic.as_ref().unwrap().drive().fluids.compartments[0].v;
                eprintln!(
                    "physics: ballast t {:>3} s: pumps {on:?}, hull at {:.3} m, compartment {:.1} l of water and {:.3} units of gas at {:.3} atm",
                    tick / 60,
                    vehicles[0].transform.pos[1],
                    10.0 * c.liquid(),
                    c.gas(),
                    c.level()
                );
            }
            if until(water) {
                break;
            }
        }
        (vehicles[0].transform.pos[1], vehicles[0].logic.as_ref().unwrap().drive().fluids.compartments[0].v.liquid())
    };
    let (empty, _) = run(&mut physics, &mut vehicles, 900, [false, false], &|_| false);
    run(&mut physics, &mut vehicles, 7200, [true, false], &|water| water >= 80.0);
    let (flooded, held) = run(&mut physics, &mut vehicles, 900, [false, false], &|_| false);
    run(&mut physics, &mut vehicles, 9000, [false, true], &|water| water <= 2.0);
    let (pumped, left) = run(&mut physics, &mut vehicles, 900, [false, false], &|_| false);
    eprintln!(
        "physics: ballast hull: empty at {empty:.3} m; with {:.0} l of ballast at {flooded:.3} m ({:+.3}); pumped out to {:.0} l at {pumped:.3} m ({:+.3})",
        10.0 * held,
        flooded - empty,
        10.0 * left,
        pumped - flooded
    );
    assert!(held > 10.0, "the pump took on {:.1} l", 10.0 * held);
    assert!(flooded < empty - 0.05, "flooded the hull sits deeper: {empty:.3} -> {flooded:.3}");
    assert!(left < held && pumped > flooded + 0.05, "pumped out it rises: {flooded:.3} -> {pumped:.3}, {:.1} l left", 10.0 * left);
}

/// The raft with a full tank on its +x side leans toward it; with the
/// same tank empty it leans by the tank's own weight only.
#[test]
fn a_raft_lists_toward_a_full_tank() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
        return;
    };
    let rom = std::path::PathBuf::from(rom);
    let mut lean = Vec::new();
    for fill in [0.0f32, 1.0] {
        let (mut physics, mut vehicles) = launched(&raft(fill), &rom, -0.5, 22);
        let tank = vehicles[0].logic.as_ref().unwrap().drive().fluids.parts.iter().find_map(|p| match p.kind {
            Kind::Tank { v, .. } => Some(v),
            _ => None,
        });
        for tick in 1..=1800 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let angle = roll(vehicles[0].transform.rot);
        eprintln!(
            "physics: raft, tank fill {fill}: {:.1} l in the tank, {} kg, rests at {:.3} m leaning {:+.4} rad about z",
            tank.map_or(0.0, |v| 10.0 * v.total),
            vehicles[0].definition.mass,
            vehicles[0].transform.pos[1],
            angle
        );
        lean.push(angle);
    }
    // The +x side down is a turn about z the negative way.
    assert!(lean[1] < lean[0] - 0.02, "the full tank leans the raft further toward it: {lean:?}");
}

/// Turned so that a part's -y looks along the world's -z (its +y along
/// +z, its +z down): a tank's, a port's fluid face turned to an engine's
/// fluid faces, which look along +z.
const TO_ENGINE: &str = "1,0,0,0,0,1,0,-1,0";

/// A raft with an `engine` (class 5) on it at `[0, 3, 0]`: its fuel face
/// (its first fluid node, `[-1, 1, 1]` looking +z) against a
/// `fluid_tank_small` of diesel, its air face (`[0, 2, 1]`) against an
/// `air_filter`, its exhaust face (`[1, 1, 1]`) against a
/// `fluid_exhaust`; its coolant faces left open.
fn diesel_boat(fill: f32) -> String {
    let mut parts = String::new();
    for x in -8..=8 {
        for y in 0..=2 {
            for z in -4..=4 {
                put(&mut parts, "01_block", UP, [x, y, z], "");
            }
        }
    }
    put(&mut parts, "engine", UP, [0, 3, 0], " max_force_scale=\"1\" rps_limit=\"10\"");
    put(&mut parts, "fluid_tank_small", TO_ENGINE, [-1, 4, 2], &format!(" fluid_type=\"1\" fluid_fill=\"{fill}\""));
    put(&mut parts, "air_filter", TO_ENGINE, [0, 5, 2], "");
    put(&mut parts, "fluid_exhaust", TO_ENGINE, [1, 4, 2], "");
    document(&parts)
}

/// The boat's engine, started and at full throttle without infinite fuel,
/// draws diesel out of its tank through the island between them, air in
/// through the filter and its exhaust out (`sub_14025F950`); with the
/// game's infinite fuel it runs as well and the tank keeps its diesel.
#[test]
fn a_boat_burns_diesel_from_its_tank() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
        return;
    };
    let rom = std::path::PathBuf::from(rom);
    let run = |infinite: bool| {
        let (mut physics, mut vehicles) = launched(&diesel_boat(1.0), &rom, -0.5, 23);
        physics.board_mut().rules.infinite_fuel = infinite;
        let (islands, pipes, axis, starter) = {
            let drive = vehicles[0].logic.as_ref().unwrap().drive();
            let e = &drive.engines[0];
            (drive.fluids.islands.len(), e.pipes, e.axis, e.starter)
        };
        // All the diesel there is: in the tank, the islands and the
        // engine's fuel buffer.
        let diesel = |vehicles: &Vec<Vehicle>| {
            let drive = vehicles[0].logic.as_ref().unwrap().drive();
            let tank = drive.fluids.parts.iter().find_map(|p| match p.kind {
                Kind::Tank { v, .. } => Some(v.vol[sw_core::fluid::DIESEL]),
                _ => None,
            });
            let islands: f32 = drive.fluids.islands.iter().map(|i| i.vol[sw_core::fluid::DIESEL]).sum();
            tank.map(|t| t + islands + drive.engines[0].state.fuel.vol[sw_core::fluid::DIESEL])
        };
        let first = diesel(&vehicles).unwrap();
        let mut most = 0.0f32;
        for tick in 1..=1200u32 {
            {
                let (bools, numbers, _) = vehicles[0].logic.as_mut().unwrap().values_mut();
                bools[starter as usize] = tick <= 120;
                numbers[axis as usize] = 1.0;
            }
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            most = most.max(vehicles[0].logic.as_ref().unwrap().drive().engines[0].state.rps);
        }
        let drive = vehicles[0].logic.as_ref().unwrap().drive();
        let e = &drive.engines[0].state;
        let last = diesel(&vehicles).unwrap();
        eprintln!(
            "physics: diesel boat (infinite fuel {infinite}): {islands} island(s), pipes {pipes:?}; engine at most {most:.2} rps, now {:.2} rps, throttle {:.3}, {:.2} degrees; diesel {first:.4} -> {last:.4} units; buffers fuel {:.5} air O2 {:.5} exhaust CO2 {:.5}",
            e.rps, e.throttle, e.temperature, e.fuel.vol[1], e.air.vol[10], e.exhaust.vol[4]
        );
        (islands, most, e.rps, first, last, e.fuel.vol[1])
    };
    let (islands, most, rps, first, last, _) = run(false);
    assert_eq!(islands, 3, "fuel, air and exhaust each an island of two");
    assert!(first > 3.0, "the tank starts full of diesel: {first}");
    // The starter alone turns it at 5 at most; firing, it runs up to its
    // limit of 10 (it has no load) and stays about it.
    assert!(most > 6.0 && rps > 6.0, "the engine fires on its tank's diesel: at most {most} rps, now {rps}");
    assert!(last < first - 1e-3, "the diesel is burnt: {first} -> {last}");
    // With infinite fuel the engine's fuel connection moves nothing and
    // nothing is burnt.
    let (_, most, _, first, last, buffer) = run(true);
    assert!(most > 6.0 && buffer == 0.0 && (first - last).abs() < 1e-4, "with infinite fuel it runs on nothing: at most {most} rps, buffer {buffer}, diesel {first} -> {last}");
}
