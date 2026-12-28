//! The sensors that look at each other, at people, at reactors and fires.

use super::tests::{catalog, gate, radio_of, signal_catalog, vehicle};
use crate::physics::Physics;
use crate::vehicle::Vehicle;
use sw_core::blueprint::Blueprint;
use sw_core::chip::Composite;
use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Surface, Voxel};

fn node(is_output: bool, kind: u32) -> LogicNode {
    LogicNode { is_output, kind, position: [0; 3] }
}

fn insert(catalog: &mut Catalog, name: &str, class: u32, logic_gate_type: u32, nodes: Vec<LogicNode>, set: impl FnOnce(&mut ComponentDefinition)) {
    let voxels = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
    let mut d = ComponentDefinition { class, logic_gate_type, mass: 1.0, voxels, node_orientations: vec![0; nodes.len()], nodes, ..Default::default() };
    set(&mut d);
    catalog.insert(name, d);
}

const UP: &str = "1,0,0,0,1,0,0,0,1";
const DOWN: &str = "1,0,0,0,-1,0,0,0,-1";

fn part(name: &str, r: &str, [x, y, z]: [i32; 3]) -> String {
    format!("<c d=\"{name}\"><o r=\"{r}\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>")
}

fn number(v: &Vehicle, gate_type: u8) -> f32 {
    let logic = v.logic.as_ref().unwrap();
    logic.number(gate(logic, gate_type).numbers + 3)
}

/// A laser distance sensor lights a spot on a plate below it, and a laser
/// point sensor of another vehicle sees it in the same tick (0x140330300
/// after everybody's step B). A block of its own before it hides the spot;
/// so does a person in the line, but not one it passes at 0.4 m: a person's
/// widest ghost, 1.26 m, is met by no ray (measured with an advanced radar,
/// whose rays have the same filter).
#[test]
fn a_laser_spot_is_seen_in_its_own_tick_unless_something_is_between() {
    let mut catalog = catalog();
    insert(&mut catalog, "laser", 16, 23, vec![node(false, 0), node(false, 1), node(true, 1), node(false, 5)], |d| d.flags = 0x0800_0000);
    insert(&mut catalog, "point", 16, 48, vec![node(true, 5), node(false, 1)], |_| {});
    let mut physics = Physics::new(None, Vec::new());
    // The line to the spot from 3 m along z passes this block.
    let hidden = part("point", DOWN, [0, -1, 0]) + &part("01_block", UP, [0, -5, -1]);
    let mut vehicles = vec![
        vehicle(&mut catalog, 1, [0.0, 520.0, 0.0], true, &part("laser", DOWN, [0, -1, 0])),
        vehicle(&mut catalog, 2, [0.0, 510.0, 0.0], true, ""),
        vehicle(&mut catalog, 3, [3.0, 520.0, 0.0], true, &part("point", DOWN, [0, -1, 0])),
        vehicle(&mut catalog, 4, [0.0, 520.0, 3.0], true, &hidden),
    ];
    for v in &mut vehicles {
        assert!(physics.add(v));
    }
    let laser = gate(vehicles[0].logic.as_ref().unwrap(), 23);
    assert!(laser.sensor.laser);
    vehicles[0].logic.as_mut().unwrap().values_mut().0[laser.bools as usize] = true;
    let sees = |v: &Vehicle| {
        let logic = v.logic.as_ref().unwrap();
        *logic.composite(gate(logic, 48).composites + 1)
    };
    physics.tick_logic(&mut vehicles, 1);
    let (seen, behind) = (sees(&vehicles[2]), sees(&vehicles[3]));
    // The spot at (0, 510.22, 0), the sensor's middle at (3, 519.25, 0):
    // x is its x.
    let x = -3.0 / (3.0f32 * 3.0 + 9.02 * 9.02).sqrt() / 0.87758255;
    assert!(seen.bools & 1 == 1 && (seen.numbers[0] - x).abs() < 0.003 && seen.numbers[1].abs() < 0.001, "{:?}, not {x}", &seen.numbers[..2]);
    assert_eq!((behind.bools & 1, behind.numbers[0]), (0, 0.0), "its own block is in the way");
    // The beam off: gone in the same tick.
    vehicles[0].logic.as_mut().unwrap().values_mut().0[laser.bools as usize] = false;
    physics.tick_logic(&mut vehicles, 2);
    assert_eq!(sees(&vehicles[2]).bools & 1, 0);
    vehicles[0].logic.as_mut().unwrap().values_mut().0[laser.bools as usize] = true;
    if !physics.is_bullet() {
        return;
    }
    physics.stand(1, [1.5, 514.7, 0.0]);
    physics.tick_logic(&mut vehicles, 3);
    assert_eq!(sees(&vehicles[2]).bools & 1, 0);
    physics.stand(1, [1.5, 514.7, 0.4]);
    physics.tick_logic(&mut vehicles, 4);
    assert_eq!(sees(&vehicles[2]).bools & 1, 1);
}

/// Radars see people on foot (owner kind 2, not seated: 0x1407778A0,
/// 0x140777CF0), by the standing capsule, which weighs 2.5 kg: measured 3 m
/// from a player, 3.0000 m and a strength of 0.8333 by the class-16 radar,
/// 3.00 by the advanced one, and with a block beside and behind both. Once
/// up from a seat all three bodies have their full weight.
#[test]
fn radars_see_people_on_foot() {
    let advanced = format!("<c d=\"radar_advanced\"><o r=\"{UP}\" m_fov_x=\"0.1\" m_fov_y=\"0.1\" m_sweep_mode=\"0\"><vp y=\"1\"/></o></c>");
    let plain = format!("<c d=\"radar\"><o r=\"{UP}\" radar_fov=\"0.1\"><vp y=\"1\"/></o></c>");
    for radar in [advanced, plain] {
        let mut catalog = signal_catalog();
        let mut physics = Physics::new(None, Vec::new());
        // The plate that comes before the radar (fixed: no target itself),
        // and the one that a radar can see, both far away at first.
        let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 520.0, 0.0], true, &radar)];
        assert!(physics.add(&mut vehicles[0]));
        if !physics.is_bullet() {
            return;
        }
        let own = vehicles[0].logic.as_ref().unwrap().signals().iter().find_map(|s| if let sw_core::logic::signal::Signal::Radar(r) = s { Some(*r) } else { None });
        if let Some(r) = own {
            vehicles[0].logic.as_mut().unwrap().values_mut().0[r.active as usize] = true;
        }
        let mut tick = 0;
        // The distances and strengths of what it sees.
        let mut look = |physics: &mut Physics, vehicles: &mut Vec<Vehicle>| -> Vec<[f32; 2]> {
            for _ in 0..20 {
                tick += 1;
                physics.tick_logic(vehicles, tick);
            }
            let logic = vehicles[0].logic.as_ref().unwrap();
            let Some(r) = own else {
                let g = gate(logic, 50);
                return logic.on_off(g.bools + 2).then(|| [3, 4].map(|k| logic.number(g.numbers + k))).into_iter().collect();
            };
            let c = logic.composite(r.data);
            (0..8).filter(|k| c.bools >> k & 1 != 0).map(|k| [c.numbers[4 * k], c.numbers[4 * k + 1]]).collect()
        };
        assert!(look(&mut physics, &mut vehicles).is_empty());
        let at = [0.0, 520.25, 5.0];
        physics.put_person(1, at, false);
        let seen = look(&mut physics, &mut vehicles);
        assert!(seen.len() == 1 && (seen[0][0] - 5.0).abs() < 0.15, "{seen:?}");
        if own.is_none() {
            assert!((seen[0][1] - 0.5).abs() < 0.001, "{seen:?}");
        }
        assert!(physics.board_mut().take_reports().is_empty(), "nobody's radar detector is told");
        physics.put_person(1, at, true);
        assert!(look(&mut physics, &mut vehicles).is_empty(), "sitting");
        // Up again: the foot, 0.64 m lower, is the heaviest.
        physics.seat_person(1, at, false);
        physics.move_characters(&[]);
        let seen = look(&mut physics, &mut vehicles);
        if own.is_some() {
            assert_eq!(seen.len(), 3, "{seen:?}");
        } else {
            assert!((seen[0][0] - 5.041).abs() < 0.002 && (seen[0][1] - 4.96).abs() < 0.01, "{seen:?}");
        }
        // An NPC, whose bodies the server moves, weighs what they do.
        physics.stand_npc(2, at);
        let seen = look(&mut physics, &mut vehicles);
        if own.is_some() {
            assert_eq!(seen.len(), 3, "{seen:?}");
        } else {
            assert!((seen[0][0] - 5.041).abs() < 0.002 && (seen[0][1] - 4.96).abs() < 0.01, "{seen:?}");
        }
        let heights = |physics: &mut Physics| physics.board_mut().targets.iter().filter(|t| t.vehicle == 0).map(|t| t.centre[1]).collect::<Vec<_>>();
        let stood = heights(&mut physics);
        for tick in 100..110 {
            physics.step(&mut vehicles, tick);
        }
        look(&mut physics, &mut vehicles);
        let fell = heights(&mut physics);
        assert!(stood.len() == 3 && stood.iter().zip(&fell).all(|(a, b)| a - b > 0.05), "{stood:?} {fell:?}");
        physics.put_person(1, at, false);
        if own.is_some() {
            let mut beside = vehicle(&mut catalog, 2, [0.9, 520.25, 6.2], false, "");
            assert!(physics.add(&mut beside));
            vehicles.push(beside);
            assert_eq!(look(&mut physics, &mut vehicles).len(), 2);
        }
        let mut before = vehicle(&mut catalog, 3, [0.0, 520.25, 2.5], true, "");
        assert!(physics.add(&mut before));
        vehicles.push(before);
        let hidden = look(&mut physics, &mut vehicles);
        assert!(hidden.iter().all(|d| (d[0] - 5.0).abs() > 0.5), "{hidden:?}");
    }
}

/// A radio hears what its transmitter's data input holds in the same tick,
/// and a relay hands it on the next: each hop costs one tick, as on the
/// original (one hop two ticks after the script that sends it, two hops
/// three).
#[test]
fn a_radio_hears_in_the_same_tick_and_each_hop_costs_one() {
    let mut catalog = signal_catalog();
    let radio = part("radio", UP, [0, 1, 0]);
    let relay = part("radio", UP, [-1, 1, 0]) + &part("radio", UP, [1, 1, 0]);
    let mut vehicles = vec![
        vehicle(&mut catalog, 1, [0.0, 520.0, 0.0], true, &radio),
        vehicle(&mut catalog, 2, [30.0, 520.0, 0.0], true, &relay),
        vehicle(&mut catalog, 3, [60.0, 520.0, 0.0], true, &radio),
    ];
    let mut physics = Physics::new(None, Vec::new());
    for v in &mut vehicles {
        assert!(physics.add(v));
    }
    let second = vehicles[1].logic.as_ref().unwrap().signals().iter().filter_map(|s| if let sw_core::logic::signal::Signal::Radio(r) = s { Some(*r) } else { None }).nth(1).unwrap();
    let (first, relayed, last) = (radio_of(&vehicles[0]), radio_of(&vehicles[1]), radio_of(&vehicles[2]));
    for (v, r, frequency, sends) in [(0, first, 1.0, true), (1, relayed, 1.0, false), (1, second, 2.0, true), (2, last, 2.0, false)] {
        let (bools, numbers, _) = vehicles[v].logic.as_mut().unwrap().values_mut();
        numbers[r.numbers[0] as usize] = frequency;
        bools[r.transmit as usize] = sends;
    }
    for tick in 1..=6 {
        let mut data = Composite::default();
        data.numbers[0] = tick as f32;
        vehicles[0].logic.as_mut().unwrap().values_mut().2[first.data_in as usize] = data;
        // The relay's link, which its tick carries at its end: what the
        // receiver got before this tick is what is sent in it.
        let logic = vehicles[1].logic.as_mut().unwrap();
        let got = *logic.composite(relayed.data_out);
        logic.values_mut().2[second.data_in as usize] = got;
        physics.tick_logic(&mut vehicles, tick);
        let heard = |v: usize, at: u32| vehicles[v].logic.as_ref().unwrap().composite(at).numbers[0];
        assert_eq!(heard(1, relayed.data_out), tick as f32);
        assert_eq!(heard(2, last.data_out), tick as f32 - 1.0);
    }
}

/// A fixed hull of blocks around a room of ten voxels a side, its lowest
/// corner at the voxel 0, with `parts` in it.
fn hollow(catalog: &mut Catalog, id: u32, parts: &str) -> Vehicle {
    let mut text = String::from("<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>");
    for (x, y, z) in (0..12).flat_map(|x| (0..12).flat_map(move |y| (0..12).map(move |z| (x, y, z)))) {
        if [x, y, z].iter().any(|v| [0, 11].contains(v)) {
            text += &format!("<c><o r=\"{UP}\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        }
    }
    text += parts;
    text += "</components></body></bodies></vehicle>";
    let mut definition = crate::vehicle::Definition::parse(&text, Some(catalog)).unwrap();
    let mut logic = definition.logic.take().unwrap();
    let layout = sw_core::state::Layout::of(&text, &Blueprint::parse(&text).unwrap(), catalog).unwrap();
    logic.fit_state(&layout);
    let transform = sw_proto::Transform { pos: [0.0, 500.0, 0.0], ..Default::default() };
    Vehicle { transform, definition, logic: Some(logic), ..crate::vehicle::tests::small(id) }
}

/// A player sensor in a closed room counts who is in the room and one on
/// its outside does not, however near (0x140630780, the key of
/// 0x14043AC90; the original counted 1 and 0 with a player in the room).
#[test]
fn a_player_sensor_counts_the_people_of_its_room() {
    let mut catalog = Catalog::empty();
    insert(&mut catalog, "01_block", 0, 0, Vec::new(), |d| (d.mass, d.buoyancy) = (10.0, Surface::squares([0; 3])));
    // As the game's: it is in the room its upper cell is in.
    insert(&mut catalog, "player_sensor", 16, 47, vec![node(true, 1), node(true, 0)], |d| d.drive.compartment_sample_pos = [0.0, 1.0, 0.0]);
    let sensor = |x| format!("<c d=\"player_sensor\"><o r=\"{UP}\" sensor_mode=\"0\"><vp x=\"{x}\" y=\"1\" z=\"5\"/></o></c>");
    let mut vehicles = vec![hollow(&mut catalog, 1, &(sensor(2) + &sensor(-1)))];
    let logic = vehicles[0].logic.as_ref().unwrap();
    let sensors: Vec<_> = logic.gates().iter().filter(|g| g.gate_type == 47).copied().collect();
    assert_eq!(sensors.iter().map(|s| s.sensor.compartment).collect::<Vec<_>>(), [Some(0), None]);
    let mut physics = Physics::new(None, Vec::new());
    assert!(physics.add(&mut vehicles[0]));
    let frame = physics.frames_of(1).unwrap()[0];
    let mut counts = |physics: &mut Physics, voxel: [f32; 3], tick: u32| {
        physics.stand(1, frame.point(frame.turn(voxel.map(|v| v * 0.25))));
        physics.tick_logic(&mut vehicles, tick);
        let logic = vehicles[0].logic.as_ref().unwrap();
        [0, 1].map(|k| logic.number(sensors[k].numbers + 3))
    };
    assert_eq!(counts(&mut physics, [5.0, 5.0, 5.0], 1), [1.0, 0.0], "in the room");
    assert_eq!(counts(&mut physics, [-6.0, 5.0, 5.0], 2), [0.0, 1.0], "outside");
}

/// An NPC is pushed as its body is, from where it is (`sub_1400F7C60`,
/// `sub_14049E9D0`); a player's capsule stays with its client.
#[test]
fn a_blow_moves_an_npc_and_no_player() {
    for npc in [true, false] {
        let mut physics = Physics::new(None, Vec::new());
        if !physics.is_bullet() {
            return;
        }
        let from = [0.0, 501.0, 0.0];
        if npc {
            physics.stand_npc(1, from);
        } else {
            physics.stand(1, from);
        }
        for tick in 0..20 {
            physics.step(&mut [], tick);
        }
        let at = physics.character_at(1, true).unwrap();
        assert_eq!((at.mass, at.capsule[1] < from[1] - 0.2), (12.5, npc));
        // 1500 N for a tick on 12.5 kg with the other two bodies' 37.5 on it:
        // half a metre a second.
        physics.push_character(1, [1500.0, 0.0, 0.0], at.capsule);
        for tick in 20..25 {
            physics.step(&mut [], tick);
        }
        let moved = physics.character_at(1, true).unwrap().capsule[0];
        assert!(if npc { (moved - 0.5 * 5.0 / 60.0).abs() < 0.01 } else { moved == 0.0 }, "{npc}: {moved}");
    }
}

/// `sensor_type` (`+2152`): 0 counts everybody, 1 the players, 2 the NPCs
/// (0x140630780, `character+648`).
#[test]
fn a_player_sensor_tells_players_from_npcs() {
    let mut catalog = signal_catalog();
    insert(&mut catalog, "player_sensor", 16, 47, vec![node(true, 1), node(true, 0)], |_| {});
    let sensor = |x: i32, kind: i32| format!("<c d=\"player_sensor\"><o r=\"{UP}\" sensor_mode=\"0\" sensor_type=\"{kind}\"><vp x=\"{x}\" y=\"1\" z=\"0\"/></o></c>");
    let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 500.0, 0.0], true, &(sensor(-1, 0) + &sensor(0, 1) + &sensor(1, 2)))];
    let sensors: Vec<_> = vehicles[0].logic.as_ref().unwrap().gates().iter().filter(|g| g.gate_type == 47).copied().collect();
    let mut physics = Physics::new(None, Vec::new());
    assert!(physics.add(&mut vehicles[0]));
    let mut counts = |physics: &mut Physics, tick: u32| {
        physics.tick_logic(&mut vehicles, tick);
        let logic = vehicles[0].logic.as_ref().unwrap();
        [0, 1, 2].map(|k| logic.number(sensors[k].numbers + 3))
    };
    physics.stand(1, [0.0, 501.0, 0.5]);
    assert_eq!(counts(&mut physics, 1), [1.0, 1.0, 0.0]);
    physics.stand_npc(2, [0.0, 501.0, 0.5]);
    assert_eq!(counts(&mut physics, 2), [1.0, 0.0, 1.0]);
}

/// Beside a damaged fuel rod a radiation detector reads what the rod loses in
/// a tick, and nothing once it is mended (measured: 0.00099 at 2 m, 0.00090
/// at 20 m, for as long as the rod was damaged); a reacting one it feels
/// near; a temperature probe near a fire goes up over its sixteen ticks.
#[test]
fn detectors_feel_rods_and_fires() {
    let mut catalog = catalog();
    insert(&mut catalog, "rod", 54, 0, vec![node(true, 1), node(true, 1), node(false, 0), node(false, 1)], |d| d.nuclear_component_type = 1);
    insert(&mut catalog, "detector", 16, 59, vec![node(true, 1)], |_| {});
    insert(&mut catalog, "probe", 16, 53, vec![node(true, 1)], |_| {});
    let both = part("detector", UP, [0, 1, 0]) + &part("probe", UP, [1, 1, 0]);
    let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 500.0, 0.0], true, &part("rod", UP, [0, 1, 0])), vehicle(&mut catalog, 2, [4.0, 500.0, 0.0], true, &both)];
    let mut physics = Physics::new(None, Vec::new());
    for v in &mut vehicles {
        assert!(physics.add(v));
    }
    physics.tick_logic(&mut vehicles, 1);
    assert_eq!(number(&vehicles[1], 59), 0.0);
    let rod = |vehicles: &mut Vec<Vehicle>, set: fn(&mut sw_core::nuclear::Part)| set(&mut vehicles[0].logic.as_mut().unwrap().nuclear_mut().parts[0]);
    // Reacting at 20: a source of 2 with a reach of 20 m, 4 m away.
    rod(&mut vehicles, |p| p.react_next = 20.0);
    physics.tick_logic(&mut vehicles, 2);
    let near = number(&vehicles[1], 59);
    assert!((near - 2.0 * (1.0 - 4.0 / 20.0)).abs() < 0.01, "{near}");
    rod(&mut vehicles, |p| (p.react_next, p.fuel_factor) = (0.0, 0.0));
    physics.tick_logic(&mut vehicles, 3);
    assert_eq!(number(&vehicles[1], 59), 0.0);
    // Damaged by 10 it loses 1e-4 of its fuel a tick, ten times that is
    // left at its place for the next tick.
    rod(&mut vehicles, |p| {
        p.fuel_factor = 1.0;
        p.set_damage(10);
    });
    for tick in 4..=104 {
        physics.tick_logic(&mut vehicles, tick);
    }
    let left = number(&vehicles[1], 59);
    assert!((left - 0.001 * (1.0 - 4.0 / 200.0)).abs() < 5e-6, "{left}");
    rod(&mut vehicles, |p| p.set_damage(0));
    physics.tick_logic(&mut vehicles, 105);
    physics.tick_logic(&mut vehicles, 106);
    assert_eq!(number(&vehicles[1], 59), 0.0);
    // A fire beside the probe.
    let before = number(&vehicles[1], 53);
    physics.board_mut().hazards.flames = vec![sw_core::hazards::Flame { at: [4.25, 501.0, 0.0], size: 1.0, magnitude: 1.0 }];
    for tick in 108..=111 {
        physics.tick_logic(&mut vehicles, tick);
    }
    assert_eq!(number(&vehicles[1], 53), before, "it looks every sixteenth tick");
    for tick in 112..=130 {
        physics.tick_logic(&mut vehicles, tick);
    }
    let hot = number(&vehicles[1], 53);
    assert!((hot - 400.0).abs() < 0.01, "{before} -> {hot}");
}

/// A rod that no assembly of its vehicle holds is in the room its place is
/// in, of whatever vehicle (0x1404532C0): one detector is in the room with
/// it, the other on its outside.
#[test]
fn a_loose_rod_is_in_the_room_of_the_hull_around_it() {
    let mut catalog = catalog();
    insert(&mut catalog, "01_block", 0, 0, Vec::new(), |d| (d.mass, d.buoyancy) = (10.0, Surface::squares([0; 3])));
    insert(&mut catalog, "rod", 54, 0, vec![node(true, 1), node(true, 1), node(false, 0), node(false, 1)], |d| d.nuclear_component_type = 1);
    insert(&mut catalog, "detector", 16, 59, vec![node(true, 1)], |d| d.drive.compartment_sample_pos = [0.0, 1.0, 0.0]);
    let hull = hollow(&mut catalog, 1, &(part("detector", UP, [2, 1, 5]) + &part("detector", UP, [-1, 1, 5])));
    let mut vehicles = vec![hull, vehicle(&mut catalog, 2, [0.0, 540.0, 0.0], true, &part("rod", UP, [0, 1, 0]))];
    let mut physics = Physics::new(None, Vec::new());
    for v in &mut vehicles {
        assert!(physics.add(v));
    }
    let detectors: Vec<_> = vehicles[0].logic.as_ref().unwrap().gates().iter().filter(|g| g.gate_type == 59).copied().collect();
    assert_eq!(detectors.iter().map(|s| s.sensor.compartment).collect::<Vec<_>>(), [Some(0), None]);
    let read = |vehicles: &[Vehicle]| [0, 1].map(|k| vehicles[0].logic.as_ref().unwrap().number(detectors[k].numbers + 3));
    vehicles[1].logic.as_mut().unwrap().nuclear_mut().parts[0].react_next = 20.0;
    physics.tick_logic(&mut vehicles, 1);
    assert_eq!(read(&vehicles), [0.0, 0.0], "far above both");
    // The other vehicle moved so that its rod is in the hull's middle.
    let hull = physics.frames_of(1).unwrap()[0];
    let middle = hull.point(hull.turn([1.25; 3]));
    let rod = |physics: &mut Physics, vehicles: &[Vehicle]| vehicles[1].logic.as_ref().unwrap().nuclear().parts[0].world(&physics.frames_of(2).unwrap()[0]);
    let from = rod(&mut physics, &vehicles);
    let mut moved = vehicle(&mut catalog, 2, [0, 1, 2].map(|k| [0.0, 540.0, 0.0][k] + middle[k] - from[k]), true, &part("rod", UP, [0, 1, 0]));
    physics.remove(2);
    assert!(physics.add(&mut moved));
    moved.logic.as_mut().unwrap().nuclear_mut().parts[0].react_next = 20.0;
    vehicles[1] = moved;
    let at = rod(&mut physics, &vehicles);
    assert!((0..3).all(|k| (at[k] - middle[k]).abs() < 0.01), "{at:?} {middle:?}");
    physics.tick_logic(&mut vehicles, 2);
    let [inside, outside] = read(&vehicles);
    assert!(inside > 1.8 && inside < 2.0, "{inside}");
    assert_eq!(outside, 0.0, "a wall is 200 m");
}

/// Two damaged rods near each other keep the place they contaminate above
/// what is dropped, and it stays when both are mended (0x1404532C0).
#[test]
fn two_damaged_rods_contaminate_their_place_for_long() {
    let mut catalog = catalog();
    insert(&mut catalog, "rod", 54, 0, vec![node(true, 1), node(true, 1), node(false, 0), node(false, 1)], |d| d.nuclear_component_type = 1);
    insert(&mut catalog, "detector", 16, 59, vec![node(true, 1)], |_| {});
    let rods = part("rod", UP, [0, 1, 0]) + &part("rod", UP, [0, 1, 1]);
    let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 500.0, 0.0], true, &rods), vehicle(&mut catalog, 2, [4.0, 500.0, 0.0], true, &part("detector", UP, [0, 1, 0]))];
    let mut physics = Physics::new(None, Vec::new());
    for v in &mut vehicles {
        assert!(physics.add(v));
    }
    let damage = |vehicles: &mut Vec<Vehicle>, damage: u32| vehicles[0].logic.as_mut().unwrap().nuclear_mut().parts.iter_mut().for_each(|p| p.set_damage(damage));
    damage(&mut vehicles, 10);
    for tick in 1..=500 {
        physics.tick_logic(&mut vehicles, tick);
    }
    let full = number(&vehicles[1], 59);
    assert!(full > 0.8 && full < 1.0, "{full}");
    damage(&mut vehicles, 0);
    for tick in 501..=600 {
        physics.tick_logic(&mut vehicles, tick);
    }
    let after = number(&vehicles[1], 59);
    assert!((after / full - 0.99).abs() < 0.003, "{full} -> {after}");
    assert_eq!(physics.board_mut().hazards.contamination.len(), 1);
    physics.board_mut().hazards.contamination.clear();
    physics.tick_logic(&mut vehicles, 601);
    assert_eq!(number(&vehicles[1], 59), 0.0);
}

/// A warm heater warms the places of its own room (0x140354490), a hot
/// furnace those of its own (0x140373450); a steam part drifts toward the
/// temperature of the room it is in, not of the air outside.
#[test]
fn heaters_and_furnaces_warm_their_room() {
    let mut catalog = catalog();
    insert(&mut catalog, "01_block", 0, 0, Vec::new(), |d| (d.mass, d.buoyancy) = (10.0, Surface::squares([0; 3])));
    insert(&mut catalog, "heater", 39, 0, vec![node(false, 0), node(false, 4)], |_| {});
    let over = |d: &mut ComponentDefinition| d.drive.compartment_sample_pos = [0.0, 1.0, 0.0];
    insert(&mut catalog, "furnace", 53, 0, vec![node(false, 0), node(true, 1)], |d| {
        d.steam_component_type = sw_core::steam::FURNACE_ELECTRIC;
        over(d);
    });
    insert(&mut catalog, "probe", 16, 53, vec![node(true, 1)], over);
    let probes = part("probe", UP, [2, 1, 5]) + &part("probe", UP, [-1, 1, 5]);
    for stove in ["heater", "furnace"] {
        let mut vehicles = vec![hollow(&mut catalog, 1, &(part(stove, UP, [4, 1, 5]) + &probes))];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let logic = vehicles[0].logic.as_mut().unwrap();
        assert!(logic.has_stoves());
        logic.set_infinite_batteries(true);
        let probes: Vec<_> = logic.gates().iter().filter(|g| g.gate_type == 53).copied().collect();
        let read = |vehicles: &[Vehicle]| [0, 1].map(|k| vehicles[0].logic.as_ref().unwrap().number(probes[k].numbers + 3));
        for tick in 1..=40 {
            physics.tick_logic(&mut vehicles, tick);
        }
        let cold = read(&vehicles);
        let logic = vehicles[0].logic.as_mut().unwrap();
        let heat = if stove == "heater" {
            let switch = logic.misc().list[0].places[0] as usize;
            logic.values_mut().0[switch] = true;
            // The zone's 40, and the room's own air a 500th of the way to
            // 40 degrees a tick: 66.1 after 350 ticks from 20 (measured).
            40.0 + 20.0 * (1.0 - (-0.421f32).exp())
        } else {
            assert_eq!(logic.steam().parts[0].compartment, 0);
            logic.steam_mut().parts[0].temperature = 300.0;
            75.0
        };
        for tick in 41..=400 {
            if stove == "furnace" {
                vehicles[0].logic.as_mut().unwrap().steam_mut().parts[0].temperature = 300.0;
            }
            physics.tick_logic(&mut vehicles, tick);
        }
        let warm = read(&vehicles);
        assert!((warm[0] - cold[0] - heat).abs() < 1.5, "{stove}: {cold:?} -> {warm:?}");
        assert!((warm[1] - cold[1]).abs() < 0.5, "{stove}, outside: {cold:?} -> {warm:?}");
        if stove == "furnace" {
            let felt = vehicles[0].logic.as_ref().unwrap().steam().parts[0].blend.current;
            assert!((felt - warm[0]).abs() < 1.0, "{felt}, not {warm:?}");
        }
    }
}

/// A camera's ray passes the body it is on, and stops at another of its own
/// vehicle (0x1402C99E0).
#[test]
fn a_camera_looks_through_its_own_body_only() {
    let mut catalog = catalog();
    let slots = [(false, 0), (false, 0), (false, 0), (false, 0), (false, 1), (false, 1), (false, 1), (false, 1), (false, 5), (true, 1), (true, 5)];
    insert(&mut catalog, "camera", 42, 0, slots.map(|(is_output, kind)| node(is_output, kind)).to_vec(), |_| {});
    let block = |y: i32| format!("<c><o r=\"{UP}\"><vp y=\"{y}\"/></o></c>");
    let own = part("camera", UP, [0, 1, 0]) + &block(6);
    let two = own.clone() + "</components></body><body unique_id=\"2\"><components>" + &block(12);
    let mut physics = Physics::new(None, Vec::new());
    if !physics.is_bullet() {
        return;
    }
    let mut vehicles = vec![vehicle(&mut catalog, 1, [0.0, 520.0, 0.0], true, &own), vehicle(&mut catalog, 2, [30.0, 520.0, 0.0], true, &two)];
    let read = |v: &mut Vehicle, set: Option<bool>| {
        let logic = v.logic.as_mut().unwrap();
        let camera = logic.signals().iter().find_map(|s| if let sw_core::logic::signal::Signal::Camera(c) = s { Some(*c) } else { None }).unwrap();
        if let Some(on) = set {
            logic.values_mut().0[camera.bools as usize + 1] = on;
        }
        logic.number(camera.distance)
    };
    for v in &mut vehicles {
        assert!(physics.add(v));
        read(v, Some(true));
    }
    physics.tick_logic(&mut vehicles, 1);
    let [alone, other] = [0, 1].map(|k| read(&mut vehicles[k], None));
    assert_eq!(alone, 500.0, "its own block, 1.1 m away, is passed");
    assert!((other - 2.625).abs() < 0.15, "{other}");
}
