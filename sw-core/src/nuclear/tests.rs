use super::*;
use crate::definition::{Coupling, LogicNode, Voxel};

fn part(kind: u32) -> Part {
    let definition = ComponentDefinition { class: CLASS_NUCLEAR, nuclear_component_type: kind, voxels: vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }], ..Default::default() };
    let mut p = Part::new(&definition, 1.0);
    p.outputs = [0, 1];
    p.release = 0;
    p.target = 2;
    p
}

fn around<'a>(bools: &'a [bool], numbers: &'a mut [f32]) -> Around<'a> {
    Around { bools, numbers, overheating: true, vehicle_damage: true, ambient: None, frame: None, room: None }
}

#[test]
fn a_control_rod_moves_toward_its_target_by_at_most_0_005() {
    let mut n = Nuclear::default();
    n.parts.push(part(CONTROL_ROD));
    let bools = [false];
    let mut numbers = [0.0, 0.0, 2.0];
    n.tick(0, &mut around(&bools, &mut numbers));
    assert_eq!((n.parts[0].insert, numbers[0]), (0.005, 0.005));
    // The target is bounded to 0..1; NaN counts as 0.
    numbers[2] = f32::NAN;
    n.tick(0, &mut around(&bools, &mut numbers));
    assert_eq!(n.parts[0].insert, 0.0);
    numbers[2] = 0.002;
    n.tick(0, &mut around(&bools, &mut numbers));
    assert_eq!(n.parts[0].insert, 0.002);
    // A damaged one stays where it is and tells nothing.
    n.parts[0].set_damage(1);
    numbers = [9.0, 0.0, 1.0];
    n.tick(0, &mut around(&bools, &mut numbers));
    assert_eq!((n.parts[0].insert, numbers[0]), (0.002, 9.0));
}

#[test]
fn a_lone_fuel_rod_reacts_on_its_fuel_and_heats() {
    let mut n = Nuclear::default();
    n.parts.push(part(FUEL_ROD));
    n.parts[0].fuel_factor = 1.0;
    let bools = [false];
    let mut numbers = [0.0; 3];
    n.tick(0, &mut around(&bools, &mut numbers));
    let rod = &n.parts[0];
    // From rest: (0 - 0.1) x 0.999 + 0.1.
    let next = (0.0f32 - 0.1) * 0.999 + 0.1;
    assert_eq!((rod.react, rod.react_next), (0.0, next));
    // Heated by a tenth of it, then 0.1 % of the way to the blend's 20.
    let t = next * 0.1;
    assert_eq!(rod.temp, (20.0 - t) * 0.001 + t);
    assert_eq!(rod.fuel_factor, 1.0 - next * 0.00000001);
    // It settles near a tenth of its fuel, never above 50.
    for _ in 0..20000 {
        n.tick(0, &mut around(&bools, &mut numbers));
    }
    assert!(n.parts[0].react_next > 0.04 && n.parts[0].react_next <= 50.0, "{}", n.parts[0].react_next);
    assert!(!n.parts[0].fire);
}

#[test]
fn a_fuel_rod_over_1500_degrees_is_damaged_every_300_ticks_and_burns() {
    let mut n = Nuclear::default();
    n.parts.push(part(FUEL_ROD));
    n.parts[0].temp = 5000.0;
    n.parts[0].fuel_factor = 0.5;
    let bools = [false];
    let mut numbers = [0.0; 3];
    n.tick(0, &mut around(&bools, &mut numbers));
    assert_eq!((n.parts[0].damage, n.parts[0].overheat, n.parts[0].damaged), (1, 1, true));
    for _ in 0..299 {
        n.tick(0, &mut around(&bools, &mut numbers));
    }
    assert_eq!((n.parts[0].damage, n.parts[0].overheat), (1, 0));
    assert!(!n.parts[0].fire);
    n.tick(0, &mut around(&bools, &mut numbers));
    // From two damage on it catches fire in the same tick, when the game
    // lets it.
    assert_eq!(n.parts[0].damage, 2);
    assert!(n.parts[0].fire);
    // Repaired, it loses the fire and the mark.
    n.parts[0].set_damage(0);
    assert!(!n.parts[0].fire && !n.parts[0].damaged);
    // Damage burns 1e-4 of fuel for each tenth.
    let mut p = part(FUEL_ROD);
    p.set_damage(10);
    p.fuel_factor = 0.5;
    n.parts[0] = p;
    n.tick(0, &mut around(&bools, &mut numbers));
    let next = n.parts[0].react_next;
    assert_eq!(n.parts[0].fuel_factor, (0.5 - next * 0.00000001) - 0.0001);
}

#[test]
fn an_assembly_works_its_rods_reaction_out_from_its_neighbours() {
    let mut n = Nuclear::default();
    // 0: the assembly holding rod 1; 2: a neighbouring assembly holding
    // rod 3; 4: a control rod fully in.
    for kind in [ASSEMBLY, FUEL_ROD, ASSEMBLY, FUEL_ROD, CONTROL_ROD] {
        n.parts.push(part(kind));
    }
    (n.parts[0].core, n.parts[1].core, n.parts[2].core, n.parts[3].core) = (1, 0, 3, 2);
    n.parts[0].neighbours = vec![2, 4];
    n.parts[1].react = 10.0;
    n.parts[1].fuel_factor = 1.0;
    n.parts[1].temp = 321.0;
    n.parts[3].react = 4.0;
    n.parts[4].insert = 1.0;
    let bools = [false];
    let mut numbers = [0.0; 3];
    n.tick(0, &mut around(&bools, &mut numbers));
    let mut next = (10.0f32 - 0.1) * 0.999 + 0.1;
    next = (next - 4.0) * 0.998 + 4.0;
    next = (1.0 - 0.25 * 0.04) * (next - 0.1) + 0.1;
    assert_eq!(n.parts[1].react_next, next);
    assert_eq!(numbers[0], 321.0);
    assert!(n.parts[0].grip);
    // After the tick the rod takes it on.
    n.after();
    assert_eq!(n.parts[1].react, next);
    // Told to release, it no longer grips; without a rod it reads 0.
    n.parts[0].core = NONE;
    n.tick(0, &mut around(&[true], &mut numbers));
    assert!(!n.parts[0].grip);
    assert_eq!(numbers[0], 0.0);
}

#[test]
fn the_state_is_written_then_bounded() {
    let mut n = Nuclear::default();
    n.parts.push(part(FUEL_ROD));
    n.parts[0].temp = f32::INFINITY;
    n.parts[0].react = 70.0;
    n.parts[0].fire = true;
    let mut state = [0u8; 41];
    n.write_state(0, &[1.5, 2.5], &mut state);
    let at = |s: &[u8], i: usize| f32::from_le_bytes(s[i..i + 4].try_into().unwrap());
    assert_eq!((at(&state, 8), at(&state, 16)), (1.5, 2.5));
    // Written as they were...
    assert_eq!((at(&state, 20), at(&state, 24), state[40]), (f32::INFINITY, 70.0, 1));
    // ...a second write shows them bounded, as the live part is before
    // its next tick.
    n.write_state(0, &[1.5, 2.5], &mut state);
    assert_eq!((at(&state, 20), at(&state, 24)), (0.0, 50.0));
    n.parts[0].settle_clamps();
    assert_eq!((n.parts[0].temp, n.parts[0].react), (0.0, 50.0));
}

#[test]
fn a_vehicle_joins_its_reactor_parts_by_their_control_rod_couplings() {
    let coupling = |orientation| Coupling {
        position: [0, 0, 0],
        orientation,
        alignment: 0,
        kind: "control_rod".into(),
        name: String::new(),
        gender: 0,
        alignment_required: false,
        allow_bipolar_alignment: false,
    };
    let mut catalog = Catalog::empty();
    let nodes = vec![
        LogicNode { is_output: false, kind: 1, position: [0, 0, 0] },
        LogicNode { is_output: true, kind: 1, position: [0, 0, 0] },
    ];
    let definition = |kind| ComponentDefinition {
        class: CLASS_NUCLEAR,
        nuclear_component_type: kind,
        voxels: vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }],
        couplings: vec![coupling(0), coupling(1)],
        nodes: nodes.clone(),
        ..Default::default()
    };
    catalog.insert("assembly", definition(ASSEMBLY));
    catalog.insert("control", definition(CONTROL_ROD));
    let at = |name: &str, x: i32| format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\"/></o></c>");
    let text = format!("<vehicle><bodies><body><components>{}{}{}</components></body></bodies></vehicle>", at("assembly", 0), at("control", 1), at("control", 5));
    let plan = Blueprint::parse(&text).unwrap();
    let mut logic = crate::logic::Logic::of(&plan, &mut catalog);
    assert!(matches!(logic.parts()[1].kind, crate::logic::Kind::Nuclear { nuclear: 1 }));
    // The assembly and the control rod beside it are joined; the far one
    // is alone.
    let joined: Vec<Vec<u32>> = logic.nuclear().parts.iter().map(|p| p.neighbours.clone()).collect();
    assert_eq!(joined, [vec![1], vec![0], vec![]]);
    // The control rod's target is its number input; it moves and tells.
    let (_, numbers, _) = logic.values_mut();
    numbers.iter_mut().for_each(|n| *n = 1.0);
    logic.tick();
    let mut block = vec![0u8; 41 * 3];
    logic.write_state(&[(0, 41), (41, 41), (82, 41)], &mut block);
    let f32_at = |at: usize| f32::from_le_bytes(block[at..at + 4].try_into().unwrap());
    assert_eq!((f32_at(41 + 32), f32_at(41 + 8)), (0.005, 0.005));
}

#[test]
fn parts_lock_both_ways_and_let_go_together() {
    let mut n = Nuclear::default();
    n.parts.extend([part(ASSEMBLY), part(FUEL_ROD), part(CONTROL_ROD)]);
    // Every part grips from the start; only an assembly's tick changes it.
    assert!(n.parts.iter().all(|p| p.grip));
    assert!(n.lock(0, 1));
    assert_eq!((n.parts[0].core, n.parts[1].core), (1, 0));
    // One that holds something takes nothing more.
    assert!(!n.lock(0, 2));
    assert_eq!(n.release(1), Some(0));
    assert_eq!((n.parts[0].core, n.parts[1].core), (NONE, NONE));
    assert_eq!(n.release(1), None);
}

#[test]
fn a_rod_of_another_vehicle_is_held_through_a_stand_in() {
    let mut n = Nuclear::default();
    n.parts.push(part(ASSEMBLY));
    let mut rod = part(FUEL_ROD);
    rod.fuel_factor = 1.0;
    rod.react = 2.0;
    let at = n.add_guest(0, &rod).unwrap();
    assert_eq!((at, n.parts[0].core, n.parts[1].core, n.parts[1].guest), (1, 1, 0, true));
    // The assembly works the stand-in as it would the rod; the world takes
    // back what it wrote.
    let bools = [false];
    let mut numbers = [0.0, 0.0, 0.0];
    n.tick(0, &mut around(&bools, &mut numbers));
    n.after();
    let ff = 1.0f32 * 0.1;
    let mut expected = (2.0f32 - ff) * 0.999 + ff;
    expected = (expected - 0.0) * 0.998 + 0.0;
    expected = (1.0 - 0.0f32 * 0.04) * (expected - ff) + ff;
    assert_eq!(n.written(1).map(|w| w.0), Some(expected));
    // A stand-in is never ticked or filled by itself; let go, it is taken
    // again by the next.
    n.drop_guest(0);
    assert_eq!(n.parts[0].core, NONE);
    assert_eq!(n.add_guest(0, &rod), Some(1));
    assert_eq!(n.parts.len(), 2);
}

#[test]
fn a_rod_held_from_another_vehicle_takes_its_reaction_after_its_own_tick() {
    // The rod's vehicle: the rod and the stand-in of the assembly that
    // holds it from the other vehicle.
    let mut n = Nuclear::default();
    let mut rod = part(FUEL_ROD);
    rod.fuel_factor = 1.0;
    rod.react = 0.5;
    n.parts.push(rod);
    let at = n.add_guest(0, &part(ASSEMBLY)).unwrap();
    assert_eq!((n.parts[0].core, n.parts[at as usize].core), (at, 0));
    // What the assembly wrote, put before this vehicle ticks: only
    // `react_next`.
    n.put_written(0, (0.7, 0.0));
    assert_eq!((n.parts[0].react, n.parts[0].react_next), (0.5, 0.7));
    let bools = [false];
    let mut numbers = [0.0, 0.0, 0.0];
    n.tick(0, &mut around(&bools, &mut numbers));
    let ff = 0.1f32;
    let next = ((0.7f32 - ff) * 0.999 + ff).clamp(0.0, 50.0);
    assert_eq!(n.parts[0].react_next, next);
    assert_eq!(n.parts[0].react, 0.5, "a held rod does not take its reaction itself");
    n.after();
    assert_eq!((n.parts[0].react, n.parts[0].react_next), (next, next));
}

#[test]
fn a_fuel_rod_is_fuelled_at_the_first_spawn_by_fuel_spawn() {
    let definition = ComponentDefinition {
        class: CLASS_NUCLEAR,
        nuclear_component_type: FUEL_ROD,
        voxels: (0..9).map(|y| Voxel { position: [0, y, 0], flags: 1, shape: 0 }).collect(),
        ..Default::default()
    };
    let mut n = Nuclear::default();
    n.parts.push(Part::new(&definition, 0.5));
    n.parts.push(Part::new(&definition, 0.05));
    n.parts.push(Part::new(&definition, 1.0));
    n.parts[2].kind = ASSEMBLY;
    n.fill_fuel();
    // (int)(9 x 0.5) = 4, of 9; (int)(0.45) = 0 leaves it as it was.
    assert_eq!(n.parts[0].fuel_factor, 4.0 / 9.0);
    assert_eq!((n.parts[1].fuel_factor, n.parts[2].fuel_factor), (0.0, 0.0));
}

fn upright() -> BodyFrame {
    BodyFrame::new([0.0, 10.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0)
}

#[test]
fn an_assembly_shares_its_rods_heat_with_the_water_of_its_compartment() {
    // 0x140331288..0x1403314FD: an upright assembly at voxel (0, 0, 0) with
    // the centre of mass at the origin: its points are 0.5 m and 2.75 m
    // up, world heights 10.5 and 12.75; the compartment spans 10..14 and
    // is half full of water (level 12).
    let mut n = Nuclear::default();
    for kind in [ASSEMBLY, FUEL_ROD] {
        n.parts.push(part(kind));
    }
    (n.parts[0].core, n.parts[1].core) = (1, 0);
    n.parts[0].up = [0, 1, 0];
    n.parts[1].temp = 300.0;
    n.parts[1].fuel_factor = 1.0;
    let mut v = Volume { cap: 400.0, temp: 20.0, ..Default::default() };
    v.vol[crate::fluid::WATER] = 200.0;
    v.recount();
    let frame = upright();
    let bools = [false];
    let mut numbers = [0.0; 3];
    let mut a = around(&bools, &mut numbers);
    a.frame = Some(&frame);
    a.room = Some(Room { v: &mut v, floor: 10.0, top: 14.0 });
    n.tick(0, &mut a);
    let under = ((((14.0f32 - 10.0) * (200.0 / 400.0) + 10.0) - 10.5) / ((12.75 + 0.00015) - 10.5)).clamp(0.0, 1.0);
    let k = (200.0f32 / 200.0) * 0.001 * under;
    let w = ((200.0f32 / 100.0) * k).clamp(0.0, 0.5);
    let rod = (w * (20.0 - 300.0f32)) + 300.0;
    assert_eq!(n.parts[1].temp, rod);
    assert_eq!(v.temp, (300.0 - 20.0f32) * k + 20.0);
    assert_eq!(v.rad, (n.parts[1].react_next * 0.001) / 200.0);
    assert_eq!(numbers[0], rod, "its output is the rod's temperature after the exchange");
}

#[test]
fn no_heat_is_shared_with_a_compartment_of_one_unit_or_less() {
    let mut n = Nuclear::default();
    for kind in [ASSEMBLY, FUEL_ROD] {
        n.parts.push(part(kind));
    }
    (n.parts[0].core, n.parts[1].core) = (1, 0);
    n.parts[0].up = [0, 1, 0];
    n.parts[1].temp = 300.0;
    let mut v = Volume { cap: 400.0, temp: 20.0, ..Default::default() };
    v.vol[crate::fluid::WATER] = 1.0;
    v.recount();
    let frame = upright();
    let bools = [false];
    let mut numbers = [0.0; 3];
    let mut a = around(&bools, &mut numbers);
    a.frame = Some(&frame);
    a.room = Some(Room { v: &mut v, floor: 10.0, top: 14.0 });
    n.tick(0, &mut a);
    assert_eq!((n.parts[1].temp, v.temp, v.rad), (300.0, 20.0, 0.0));
}

#[test]
fn a_dry_compartment_takes_no_heat_but_gains_radiation() {
    // Air only: no liquid, so k is 0 - but over 1 unit the radiation is
    // still added.
    let mut n = Nuclear::default();
    for kind in [ASSEMBLY, FUEL_ROD] {
        n.parts.push(part(kind));
    }
    (n.parts[0].core, n.parts[1].core) = (1, 0);
    n.parts[0].up = [0, 1, 0];
    n.parts[1].temp = 300.0;
    n.parts[1].react = 2.0;
    let mut v = Volume { cap: 400.0, temp: 20.0, ..Default::default() };
    v.vol[crate::fluid::OXYGEN] = 50.0;
    v.recount();
    let frame = upright();
    let bools = [false];
    let mut numbers = [0.0; 3];
    let mut a = around(&bools, &mut numbers);
    a.frame = Some(&frame);
    a.room = Some(Room { v: &mut v, floor: 10.0, top: 14.0 });
    n.tick(0, &mut a);
    assert_eq!((n.parts[1].temp, v.temp), (300.0, 20.0));
    assert_eq!(v.rad, (n.parts[1].react_next * 0.001) / 50.0);
}

#[test]
fn a_paying_workbench_spawn_fuels_rods_from_the_tile_and_a_return_counts_them() {
    let definition = ComponentDefinition {
        class: CLASS_NUCLEAR,
        nuclear_component_type: FUEL_ROD,
        voxels: (0..9).map(|y| Voxel { position: [0, y, 0], flags: 1, shape: 0 }).collect(),
        ..Default::default()
    };
    let mut n = Nuclear::default();
    n.parts.push(Part::new(&definition, 1.0));
    n.parts.push(Part::new(&definition, 1.0));
    // 9 wanted by each, 12 in the stock: 9, then 3 of 9.
    let mut stock = 12;
    assert!(n.fill_fuel_from(&mut stock));
    assert_eq!((n.parts[0].fuel_factor, n.parts[1].fuel_factor, stock), (1.0, 3.0 / 9.0, 0));
    // The return: ceil(voxels x fuel_factor) each, the rods left as they are.
    assert_eq!(n.take_warehouse_uranium(), 12);
    assert_eq!(n.parts[1].fuel_factor, 3.0 / 9.0);
}
