use super::*;
use crate::definition::{Coupling, Voxel};
use crate::drive::{Infinite, Unpowered};

fn cells(n: i32) -> Vec<Voxel> {
    (0..n).map(|x| Voxel { position: [x, 0, 0], flags: 1, shape: 0 }).collect()
}

fn part(kind: u32, voxels: i32) -> Part {
    let definition = ComponentDefinition { class: CLASS_STEAM, steam_component_type: kind, voxels: cells(voxels), ..Default::default() };
    let mut p = Part::new(&definition, 1.0, 0.0);
    p.bool_in = 0;
    p.outputs = [0, 1, 2];
    p
}

/// Pipes that hand over a fixed move for `between`, and count the calls.
#[derive(Default)]
struct Fixed {
    moved: Volume,
    calls: Vec<(u32, f32, f32, bool, bool, u32)>,
}

impl Pipes for Fixed {
    fn joined(&self, _slot: u32) -> bool {
        true
    }
    fn to_volume(&mut self, slot: u32, _w: &mut Volume, head: f32, opening: f32, no_back: bool, no_fwd: bool, mask: u32) -> Volume {
        self.calls.push((slot, head, opening, no_back, no_fwd, mask));
        Volume::default()
    }
    fn between(&mut self, _a: u32, _b: u32, _head: f32, _opening: f32, _one_way: bool, _mask: u32) -> Volume {
        self.moved
    }
}

fn tick<P: Pipes, E: Electricity>(steam: &mut Steam, index: u32, bools: &[bool], numbers: &mut [f32], net: &mut torque::Net, electricity: E, pipes: &mut P, infinite_fuel: bool) {
    let mut around = Around { bools, numbers, net, electricity, pipes, infinite_fuel, overheating: true, vehicle_damage: false, ambient: None, frame: None };
    steam.tick(index, &mut around);
}

#[test]
fn water_boils_over_100_degrees_and_steam_condenses_under() {
    let mut v = Volume::empty(1.0);
    v.vol[WATER] = 1.0;
    v.total = 1.0;
    v.temp = 120.0;
    v.boil();
    // A thousandth of the 20 degrees over turns to steam.
    let x = (120.0f32 - 100.0) * 0.001;
    assert_eq!((v.vol[STEAM], v.vol[WATER], v.total), (x, 1.0 - x, 1.0));
    assert_eq!(v.temp, 120.0 - x * 0.01);
    let mut v = Volume::empty(1.0);
    v.vol[STEAM] = 1.0;
    v.total = 1.0;
    v.temp = 50.0;
    v.boil();
    // A tenth of the steam at most; here the 50 degrees under bound it.
    assert_eq!((v.vol[STEAM], v.vol[WATER]), (0.95, 0.05));
    assert_eq!(v.temp, 0.05 * 0.01 + 50.0);
}

#[test]
fn convert_moves_all_but_the_kept_fluid_as_far_as_there_is_room() {
    let mut from = Volume::empty(4.0);
    from.vol[WATER] = 1000.0;
    from.vol[DIESEL] = 1000.0;
    from.recount();
    let mut to = Volume::empty(0.5);
    convert(&mut from, &mut to, DIESEL, 0.001);
    assert_eq!((to.vol[WATER], to.vol[DIESEL], from.vol[DIESEL]), (0.5, 0.0, 1000.0));
    assert_eq!((to.total, from.vol[WATER]), (0.5, 999.5));
}

#[test]
fn a_piston_network_turns_by_what_it_gathered() {
    let mut p = PIsland { phase: 0.9, rps: 9.0, force: 2.0 };
    p.settle();
    // 11 x 0.99 is over the bound of 10 turns a second.
    assert_eq!((p.rps, p.force), (10.0, 0.0));
    assert!((p.phase - (0.9 + 10.0 / 60.0 - 1.0)).abs() < 1e-6);
}

#[test]
fn a_boiler_is_filled_at_the_spawn() {
    let mut boiler = part(BOILER, 10);
    assert_eq!((boiler.v[0].cap, boiler.v[1].cap), (1.0, 10.0));
    boiler.fluid_fill = 0.5;
    boiler.fill();
    assert_eq!((boiler.v[0].vol[WATER], boiler.v[0].total, boiler.v[1].vol[WATER], boiler.v[1].total), (0.5, 0.5, 10.0, 10.0));
    assert!(!boiler.spawner_pending);
    // Once.
    boiler.fill();
    assert_eq!(boiler.v[1].total, 10.0);
    // A turbine is not filled and stays pending.
    let mut turbine = part(TURBINE, 4);
    turbine.fill();
    assert!(turbine.spawner_pending && turbine.v[0].total == 0.0);
}

#[test]
fn train_piston_binder_scales_all_four_volumes_by_definition_force() {
    let mut definition = ComponentDefinition {
        class: CLASS_STEAM,
        steam_component_type: TRAIN_PISTON,
        voxels: cells(10),
        ..Default::default()
    };
    definition.drive.force_emitter_max_force = 2.0;
    let piston = Part::new(&definition, 1.0, 0.0);
    assert_eq!(
        piston.v.map(|volume| volume.cap),
        [
            10.0 * 0.03 * 2.0,
            10.0 * 0.12 * 2.0,
            10.0 * 0.03 * 2.0,
            10.0 * 0.12 * 2.0,
            0.0,
            0.0,
        ]
    );
}

#[test]
fn stock_train_piston_definitions_bind_their_rom_scales() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
    for (name, scale) in [
        ("train_wheels_piston", 2.0),
        ("train_wheels_piston_mid", 3.0),
        ("train_wheels_piston_large", 4.0),
    ] {
        let definition = catalog.get(name).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(
            (definition.class, definition.steam_component_type, definition.drive.force_emitter_max_force),
            (CLASS_STEAM, TRAIN_PISTON, scale),
            "{name}"
        );
        let piston = Part::new(definition.as_ref(), 1.0, 0.0);
        let voxels = definition.voxels.len() as f32;
        assert_eq!(
            piston.v.map(|volume| volume.cap),
            [
                voxels * 0.03 * scale,
                voxels * 0.12 * scale,
                voxels * 0.03 * scale,
                voxels * 0.12 * scale,
                0.0,
                0.0,
            ],
            "{name}"
        );
    }
}

#[test]
fn a_boiler_shows_its_water_and_temperature() {
    let mut steam = Steam { parts: vec![part(BOILER, 10)], ..Default::default() };
    steam.parts[0].fill();
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, true);
    assert_eq!(numbers[..2], [10.0, 20.0]);
}

#[test]
fn a_firebox_with_infinite_fuel_lights_and_heats() {
    let mut steam = Steam { c: vec![CIsland { capacity: 10, counts: [0; 81] }], parts: vec![part(FIREBOX, 8)], ..Default::default() };
    steam.parts[0].c = 0;
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[true], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, true);
    let f = &steam.parts[0];
    assert_eq!((f.ignition, f.coal_life, f.coal_render_level), (3600, 1.0, 1.0));
    // (600 - 20) / 400 is bounded to 1: 0.00002 x 8 voxels, 200 degrees
    // a unit; then a thousandth of the way back to the air's 20.
    let hot = 20.0 + 0.00002 * 8.0 * 200.0;
    assert_eq!(f.temperature, lerp(hot, 20.0, 0.001));
    // Infinite fuel burns no coal_life.
    assert_eq!(f.coal_life, 1.0);
}

#[test]
fn a_firebox_without_coal_does_not_light() {
    let mut steam = Steam { c: vec![CIsland { capacity: 10, counts: [0; 81] }], parts: vec![part(FIREBOX, 8)], ..Default::default() };
    steam.parts[0].c = 0;
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[true], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, false);
    assert_eq!((steam.parts[0].ignition, steam.parts[0].temperature), (0, 20.0));
    // With two pieces it lights with one and burns the other; without air
    // nothing burns.
    steam.c[0].counts[COAL] = 2;
    tick(&mut steam, 0, &[true], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, false);
    let f = &steam.parts[0];
    assert_eq!((f.ignition, f.coal_life, steam.c[0].counts[COAL]), (3600, 1.0, 0));
    assert_eq!(f.coal_render_level, 0.2);
    assert_eq!(numbers[0], 2.0);
    assert_eq!(f.temperature, 20.0);
}

#[test]
fn an_electric_furnace_heats_by_what_it_draws() {
    let mut steam = Steam { parts: vec![part(FURNACE_ELECTRIC, 9)], ..Default::default() };
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[true], &mut numbers, &mut torque::Net::default(), Infinite, &mut Dry, false);
    let hot = 20.0 + 0.01 * 9.0;
    assert_eq!(numbers[0], hot);
    assert_eq!(steam.parts[0].temperature, lerp(hot, 20.0, 0.001));
    tick(&mut steam, 0, &[true], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, false);
    assert_eq!(numbers[0], lerp(hot, 20.0, 0.001));
}

#[test]
fn a_turbine_speeds_up_by_the_steam_through_it() {
    let mut steam = Steam { parts: vec![part(TURBINE, 4)], ..Default::default() };
    let mut pipes = Fixed::default();
    pipes.moved.vol[STEAM] = 0.001;
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut pipes, false);
    assert_eq!(steam.parts[0].speed, (0.001f32 * 10.0 * 100.0) * 0.985);
    // Damaged it gets 60 %; from 20 damage on, nothing.
    steam.parts[0].speed = 0.0;
    steam.parts[0].damage = 1;
    tick(&mut steam, 0, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut pipes, false);
    assert_eq!(steam.parts[0].speed, ((0.001f32 * 10.0 * 100.0) * 0.6) * 0.985);
    steam.parts[0].speed = 0.0;
    steam.parts[0].damage = 20;
    tick(&mut steam, 0, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut pipes, false);
    assert_eq!(steam.parts[0].speed, 0.0);
}

#[test]
fn a_piston_opens_its_valves_by_the_crank_and_is_pushed_by_the_pressure() {
    let mut steam = Steam { p: vec![PIsland { phase: 0.25, rps: 0.0, force: 0.0 }], parts: vec![part(PISTON, 9)], ..Default::default() };
    let piston = &mut steam.parts[0];
    piston.p = 0;
    piston.fluid = [10, 11, 12, 13, NONE];
    // Steam on side 1 (volume 1) only.
    piston.v[1].vol[STEAM] = piston.v[1].cap;
    piston.v[1].total = piston.v[1].cap;
    let mut pipes = Fixed::default();
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut pipes, false);
    // Under half a turn: the first and the fourth closed, the second and
    // the third open.
    let openings: Vec<(u32, f32)> = pipes.calls.iter().map(|c| (c.0, c.2)).collect();
    assert_eq!(openings, [(10, 0.0), (11, 1.0), (12, 1.0), (13, 0.0)]);
    // h of a full volume is 60; sin(pi / 2) = 1; a fifth of a hundredth.
    assert!((steam.p[0].force - 60.0 * 0.01 * 0.2).abs() < 1e-5);
    assert_eq!(numbers[1], 0.25);
}

#[test]
fn the_water_extractor_melts_ice_into_water() {
    let mut steam = Steam { c: vec![CIsland { capacity: 10, counts: [0; 81] }], parts: vec![part(EXTRACTOR, 10)], ..Default::default() };
    steam.parts[0].c = 0;
    steam.c[0].counts[ICE] = 1;
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[true], &mut numbers, &mut torque::Net::default(), Infinite, &mut Dry, false);
    let x = &steam.parts[0];
    assert_eq!((steam.c[0].counts[ICE], x.v[0].vol[WATER]), (0, 0.001));
    assert_eq!(x.coal_life, 1.0 - 0.001);
}

#[test]
fn hoppers_show_what_their_network_holds() {
    let mut c = CIsland { capacity: 20, counts: [0; 81] };
    c.counts[COAL] = 4;
    c.counts[40] = 6;
    let mut steam = Steam { c: vec![c], parts: vec![part(HOPPER, 4), part(DUCT, 2)], ..Default::default() };
    steam.parts[0].c = 0;
    steam.parts[1].c = 0;
    steam.parts[1].outputs = [1, 2, 2];
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, false);
    tick(&mut steam, 1, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, false);
    assert_eq!(numbers[..2], [10.0, 10.0]);
    // Only the first twelve kinds fill the hopper's picture.
    assert_eq!(steam.parts[0].coal_render_level, 0.2);
}

#[test]
fn networks_follow_coal_and_piston_couplings() {
    let coupling = |kind: &str, orientation| Coupling {
        position: [0, 0, 0],
        orientation,
        alignment: 0,
        kind: kind.into(),
        name: String::new(),
        gender: 0,
        alignment_required: false,
        allow_bipolar_alignment: false,
    };
    let mut catalog = Catalog::empty();
    let both = |kind: u32, name: &str, n: i32| ComponentDefinition {
        class: CLASS_STEAM,
        steam_component_type: kind,
        voxels: cells(1).into_iter().chain((1..n).map(|y| Voxel { position: [0, y, 0], flags: 1, shape: 0 })).collect(),
        couplings: vec![coupling(name, 0), coupling(name, 1)],
        ..Default::default()
    };
    catalog.insert("firebox", both(FIREBOX, "coal", 1));
    catalog.insert("hopper", both(HOPPER, "coal", 3));
    catalog.insert("piston", both(PISTON, "steam_piston", 1));
    let at = |name: &str, x: i32| format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\"/></o></c>");
    let text = format!(
        "<vehicle><bodies><body><components>{}{}{}{}{}</components></body></bodies></vehicle>",
        at("firebox", 0),
        at("hopper", 1),
        at("firebox", 5),
        at("piston", 10),
        at("piston", 11)
    );
    let plan = Blueprint::parse(&text).unwrap();
    let steam = Steam::of(&plan, &mut catalog);
    // The firebox and the hopper beside it: 10 and three voxels; the lone
    // firebox: 10. The two pistons are one network.
    assert_eq!(steam.c.iter().map(|c| c.capacity).collect::<Vec<_>>(), [13, 10]);
    assert_eq!(steam.p.len(), 1);
    assert_eq!([steam.groups(0, 0), steam.groups(0, 1), steam.groups(0, 2), steam.groups(0, 3), steam.groups(0, 4)], [(0, NONE), (0, NONE), (1, NONE), (NONE, 0), (NONE, 0)]);
}

#[test]
fn a_vehicle_lights_its_firebox_and_tells_its_state() {
    use crate::definition::LogicNode;
    let mut catalog = Catalog::empty();
    let definition = ComponentDefinition {
        class: CLASS_STEAM,
        steam_component_type: FIREBOX,
        voxels: cells(1),
        nodes: vec![
            LogicNode { is_output: false, kind: 0, position: [0, 0, 0] },
            LogicNode { is_output: true, kind: 1, position: [0, 0, 0] },
            LogicNode { is_output: true, kind: 1, position: [0, 0, 0] },
        ],
        ..Default::default()
    };
    catalog.insert("firebox", definition);
    let text = "<vehicle><bodies><body><components><c d=\"firebox\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body></bodies></vehicle>";
    let plan = Blueprint::parse(text).unwrap();
    let mut logic = crate::logic::Logic::of(&plan, &mut catalog);
    assert!(matches!(logic.parts()[0].kind, crate::logic::Kind::Steam { steam: 0 }));
    // Switched on, with the game's infinite fuel (the default rules).
    logic.values_mut().0[0] = true;
    logic.tick();
    let mut block = vec![0u8; 266];
    logic.write_state(&[(0, 266)], &mut block);
    let f32_at = |at: usize| f32::from_le_bytes(block[at..at + 4].try_into().unwrap());
    // Its coal output, its temperature output; then the state's own.
    assert_eq!((f32_at(8), f32_at(16)), (0.0, 20.0));
    assert_eq!(u32::from_le_bytes(block[257..261].try_into().unwrap()), 3600);
    assert!(f32_at(261) > 20.0);
    assert_eq!((f32_at(249), f32_at(253)), (1.0, 1.0));
}

#[test]
fn a_hand_puts_coal_and_fish_in_and_takes_the_scarcest_out() {
    let mut steam = Steam { c: vec![CIsland { capacity: 2, counts: [0; 81] }], parts: vec![part(HOPPER, 2), part(BOILER, 1)], ..Default::default() };
    steam.parts[0].c = 0;
    // A boiler takes nothing.
    assert_eq!(steam.load(1, PIECE, 0, false), None);
    // A piece of coal (kind 0), then a fish (item 90: kind 21).
    assert_eq!(steam.load(0, PIECE, 0, false), Some((0, 0)));
    assert_eq!(steam.load(0, 90, 0, false), Some((0, 0)));
    assert_eq!((steam.c[0].counts[COAL], steam.c[0].counts[21]), (1, 1));
    // Full; and a hammer is no piece.
    assert_eq!(steam.load(0, PIECE, 0, false), None);
    steam.c[0].capacity = 10;
    assert_eq!(steam.load(0, 5, 0, false), None);
    assert_eq!(steam.load(0, PIECE, 81, false), None);
    // Taking out needs an empty hand; the first of the scarcest comes.
    assert_eq!(steam.load(0, PIECE, 0, true), None);
    assert_eq!(steam.load(0, 0, 0, true), Some((PIECE, 0)));
    assert_eq!(steam.load(0, 0, 0, true), Some((90, 0)));
    assert_eq!(steam.load(0, 0, 0, true), None);
}

#[test]
fn pick_takes_the_kind_held_fewest_among_the_filter() {
    let mut c = CIsland { capacity: 99, counts: [0; 81] };
    c.counts[3] = 5;
    c.counts[70] = 2;
    c.counts[71] = 2;
    assert_eq!(pick(&c, [u64::MAX; 2]), Some(70));
    assert_eq!(pick(&c, [u64::MAX, 0]), Some(3));
    assert_eq!(pick(&c, [0, 0]), None);
}

#[test]
fn a_turbines_two_shafts_are_bridged_and_the_settings_are_read() {
    use crate::definition::LogicNode;
    let mut catalog = Catalog::empty();
    let shaft = |x| LogicNode { is_output: false, kind: 2, position: [x, 0, 0] };
    catalog.insert("turbine", ComponentDefinition { class: CLASS_STEAM, steam_component_type: TURBINE, voxels: cells(2), nodes: vec![shaft(0), shaft(1)], ..Default::default() });
    catalog.insert("hopper", ComponentDefinition { class: CLASS_STEAM, steam_component_type: HOPPER, voxels: cells(1), ..Default::default() });
    let text = "<vehicle><bodies><body><components>\
        <c d=\"turbine\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c>\
        <c d=\"hopper\"><o r=\"1,0,0,0,1,0,0,0,1\" coal_fill=\"3\" ore_filter=\"5\" convert_type=\"2\"><vp x=\"5\"/></o></c>\
        </components></body></bodies></vehicle>";
    let plan = Blueprint::parse(text).unwrap();
    let logic = crate::logic::Logic::of(&plan, &mut catalog);
    let net = &logic.drive().net;
    // 0x14031EBC1..0x14031EBE8: each the other's partner, one to one.
    assert_eq!((net.slots[0].partner, net.slots[1].partner), (1, 0));
    assert_eq!((net.slots[0].ratio, net.slots[1].ratio), (1.0, 1.0));
    let settings = plan.drive(0, 1);
    assert_eq!((settings.coal_fill, settings.ore_filter, settings.convert_type), (Some(3.0), [Some(5), None], Some(2)));
}

#[test]
fn damage_marks_a_hot_firebox_and_repair_puts_its_fire_out() {
    let mut p = part(FIREBOX, 1);
    p.temperature = 100.0;
    p.set_damage(3);
    assert!(!p.hot_damage);
    p.temperature = 151.0;
    p.set_damage(80);
    assert_eq!((p.damage, p.hot_damage), (50, true));
    p.fire = true;
    p.set_damage(0);
    assert_eq!((p.damage, p.hot_damage, p.fire), (0, false, false));
    // A boiler only takes the number.
    let mut b = part(BOILER, 1);
    b.fire = true;
    b.set_damage(0);
    assert!(b.fire);
}

#[test]
fn the_volumes_temperatures_are_written_then_bounded() {
    let mut steam = Steam { parts: vec![part(BOILER, 1)], ..Default::default() };
    steam.parts[0].v[0].temp = f32::INFINITY;
    steam.parts[0].v[1].temp = 200000.0;
    let (net, power) = (torque::Net::default(), crate::drive::power::Grid::default());
    let mut state = [0u8; 266];
    let at = |s: &[u8], i: usize| f32::from_le_bytes(s[i..i + 4].try_into().unwrap());
    steam.write_state(0, &[0.0; 3], &net, &power, &mut state);
    assert_eq!((at(&state, 125), at(&state, 189)), (f32::INFINITY, 200000.0));
    steam.write_state(0, &[0.0; 3], &net, &power, &mut state);
    assert_eq!((at(&state, 125), at(&state, 189)), (0.0, 100000.0));
    steam.parts[0].settle_clamps();
    assert_eq!((steam.parts[0].v[0].temp, steam.parts[0].v[1].temp), (0.0, 100000.0));
    assert_eq!((bounded_temperature(f32::NAN), bounded_temperature(-300.0)), (100000.0, -273.0));
}

/// A train piston (case 0xA) of 2 voxels with `force_emitter_max_force`
/// 10, its first cylinder at the bottom of its stroke and its second a
/// quarter turn on: only the second pushes, by twice its steam (the
/// latch's hand-over to the outlet comes after the push is taken); the
/// pipes are asked with the original's ways.
#[test]
fn a_train_piston_drives_its_wheels_island_by_the_steam_in_its_cylinders() {
    let definition = ComponentDefinition { class: CLASS_STEAM, steam_component_type: TRAIN_PISTON, voxels: cells(2), drive: crate::drive::attributes::Attributes { force_emitter_max_force: 10.0, ..Default::default() }, ..Default::default() };
    let mut p = Part::new(&definition, 1.0, 0.0);
    p.bool_in = 0;
    p.fluid = [10, 11, 12, 13, NONE];
    p.v[2].vol[STEAM] = 1.0;
    p.v[2].recount();
    let mut island = crate::logic::rail_wheels::Island { count: 2, ..Default::default() };
    let mut pipes = Fixed::default();
    train_piston(&mut p, &mut island, &[false], &mut pipes);
    // 16 / 0 -> at most 1.
    assert_eq!(island.force, ((2.0f32 * 1.0 + 0.0) * 10.0) * 0.800_000_01);
    // The second cylinder's latch went over: its steam is in its outlet.
    assert_eq!((p.train_latch, p.v[2].vol[STEAM], p.v[3].vol[STEAM]), ([true, true], 0.0, 1.0));
    let ways: Vec<(u32, bool, bool)> = pipes.calls.iter().map(|c| (c.0, c.3, c.4)).collect();
    assert_eq!(ways, [(10, true, false), (12, false, true), (11, true, false), (13, false, true)]);
    // Reversed by its input; damaged it pushes 0.6 as hard.
    island.force = 0.0;
    p.v[2].vol[STEAM] = 1.0;
    p.v[2].recount();
    p.v[3] = Volume::empty(p.v[3].cap);
    p.damage = 1;
    train_piston(&mut p, &mut island, &[true], &mut Fixed::default());
    assert_eq!(island.force, (((2.0f32 * -1.0) * 10.0) * 0.800_000_01) * 0.600_000_02);
}

#[test]
fn event_29_sets_a_count_bounded_by_zero_and_the_capacity() {
    let mut steam = Steam { c: vec![CIsland { capacity: 20, counts: [0; 81] }], parts: vec![part(HOPPER, 4)], ..Default::default() };
    steam.parts[0].c = 0;
    steam.cells.insert((1, [3, 0, 0]), 0);
    steam.apply_level(1, [3, 0, 0], 7, 6);
    assert_eq!(steam.c[0].counts[6], 7);
    steam.apply_level(1, [3, 0, 0], 99, 6);
    assert_eq!(steam.c[0].counts[6], 20);
    steam.apply_level(1, [3, 0, 0], -4, 6);
    assert_eq!(steam.c[0].counts[6], 0);
    // Kind 81 and beyond, another body, an empty cell: nothing.
    steam.apply_level(1, [3, 0, 0], 5, 81);
    steam.apply_level(0, [3, 0, 0], 5, 6);
    steam.apply_level(1, [4, 0, 0], 5, 6);
    assert_eq!(steam.c[0].counts.iter().sum::<i32>(), 0);
}

#[test]
fn a_converters_recipe_reports_the_new_levels_for_the_host_too() {
    let mut c = CIsland { capacity: 100, counts: [0; 81] };
    c.counts[1] = 12;
    let mut steam = Steam { c: vec![c], parts: vec![part(CONVERTER, 4)], ..Default::default() };
    steam.parts[0].c = 0;
    steam.parts[0].body_index = 2;
    steam.parts[0].voxel_position = [1, 2, 3];
    steam.parts[0].convert_timer = 300;
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, false);
    let levels = std::mem::take(&mut steam.hopper_levels);
    assert_eq!(levels.len(), 2);
    assert!(levels.iter().all(|l| l.to_host && l.body == 2 && l.voxel == [1, 2, 3] && l.word_10 == 0xFFFF));
    assert_eq!(levels.iter().map(|l| (l.item_kind, l.level)).collect::<Vec<_>>(), [(1, 2.0), (6, 1.0)]);
    // The tick itself leaves the network as it was; the server's own peer
    // applies the reports.
    assert_eq!(steam.c[0].counts[1], 12);
    steam.cells.insert((2, [1, 2, 3]), 0);
    for l in levels {
        steam.apply_level(l.body, l.voxel, l.level as i32, l.item_kind);
    }
    assert_eq!((steam.c[0].counts[1], steam.c[0].counts[6]), (2, 1));
}

#[test]
fn the_first_spawn_fills_hoppers_and_ducts_with_coal() {
    let mut steam = Steam { c: vec![CIsland { capacity: 6, counts: [0; 81] }], parts: vec![part(HOPPER, 4), part(DUCT, 3), part(FIREBOX, 2)], ..Default::default() };
    for p in &mut steam.parts {
        p.c = 0;
    }
    steam.parts[1].coal_fill = 0.5;
    steam.fill_coal();
    // 4 + (int)(3 x 0.5); the firebox none; the capacity not looked at.
    assert_eq!(steam.c[0].counts[COAL], 5);
    steam.fill_coal();
    assert_eq!(steam.c[0].counts[COAL], 10);
}

#[test]
fn a_funnel_opens_counts_down_and_throws_the_scarcest_kind() {
    let mut c = CIsland { capacity: 50, counts: [0; 81] };
    c.counts[COAL] = 5;
    c.counts[3] = 2;
    let mut steam = Steam { c: vec![c], parts: vec![part(FUNNEL, 9)], ..Default::default() };
    steam.parts[0].c = 0;
    steam.parts[0].body_index = 1;
    steam.parts[0].fed = (true, true);
    let frame = BodyFrame::new([10.0, 20.0, 30.0], [0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 6.0], [0.0; 3], 100.0);
    let mut numbers = [0.0; 3];
    let mut run = |steam: &mut Steam, on: bool| {
        let bools = [on];
        let mut net = torque::Net::default();
        let mut around = Around { bools: &bools, numbers: &mut numbers, net: &mut net, electricity: Unpowered, pipes: &mut Dry, infinite_fuel: false, overheating: false, vehicle_damage: false, ambient: None, frame: Some(&frame) };
        steam.tick(0, &mut around);
    };
    // Off, it stays shut; the mix leans toward ore.
    run(&mut steam, false);
    assert_eq!((steam.parts[0].funnel_open, steam.parts[0].funnel_mix), (0.0, 0.02));
    // On: it opens, and at once (no countdown yet) throws kind 3, of which
    // there are fewest.
    run(&mut steam, true);
    assert_eq!(steam.parts[0].funnel_open, 0.01);
    assert_eq!(steam.c[0].counts[3], 1);
    let level = steam.hopper_levels[0];
    assert!(!level.to_host && level.item_kind == 3 && level.level == 1.0 && level.body == 1);
    let Request::Coal { at, velocity, kind } = steam.requests[0] else { panic!("{:?}", steam.requests) };
    assert_eq!(kind, 3);
    // 0.3 up from its place, less a tick of its motion; thrown up by how
    // open it is.
    assert!((at[1] - 20.3).abs() < 1e-6 && (at[2] - 29.9).abs() < 1e-6, "{at:?}");
    assert!(velocity[1] > 0.0025 - 1e-6 && velocity[1] < 0.0075 + 1e-6 && velocity[2] == 6.0, "{velocity:?}");
    // Then it counts down from 10 to 30 by its opening.
    let t = steam.parts[0].funnel_timer;
    assert!((10.0..=30.0).contains(&t));
    run(&mut steam, true);
    assert_eq!(steam.parts[0].funnel_timer, t - 0.02);
    assert_eq!(steam.requests.len(), 1);
    // Nothing joined at "in": it does nothing at all.
    steam.parts[0].fed = (false, false);
    run(&mut steam, false);
    assert_eq!(steam.parts[0].funnel_open, 0.02);
    // A fish is thrown as one, with a splash.
    steam.parts[0].fed = (true, true);
    steam.c[0].counts = [0; 81];
    steam.c[0].counts[20] = 1;
    steam.parts[0].funnel_timer = 0.0;
    run(&mut steam, true);
    assert!(matches!(steam.requests[1], Request::Fish { fish: 7, .. }), "{:?}", steam.requests);
    assert!(matches!(steam.requests[2], Request::Splash { .. }));
}

#[test]
fn a_vacuum_keeps_a_sensor_while_it_works() {
    let mut steam = Steam { parts: vec![part(VACUUM, 9)], ..Default::default() };
    let frame = BodyFrame::new([0.0, 10.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 100.0);
    let mut numbers = [0.0; 3];
    let mut run = |steam: &mut Steam, on: bool, powered: bool| {
        let bools = [on];
        let mut net = torque::Net::default();
        if powered {
            let mut around = Around { bools: &bools, numbers: &mut numbers, net: &mut net, electricity: Infinite, pipes: &mut Dry, infinite_fuel: false, overheating: false, vehicle_damage: false, ambient: None, frame: Some(&frame) };
            steam.tick(0, &mut around);
        } else {
            let mut around = Around { bools: &bools, numbers: &mut numbers, net: &mut net, electricity: Unpowered, pipes: &mut Dry, infinite_fuel: false, overheating: false, vehicle_damage: false, ambient: None, frame: Some(&frame) };
            steam.tick(0, &mut around);
        }
    };
    run(&mut steam, true, true);
    let s = steam.parts[0].vacuum.expect("a sensor");
    assert_eq!((s.start, s.end), ([0.0, 10.5, 0.0], [0.0, 10.75, 0.0]));
    assert_eq!(steam.parts[0].funnel_open, 0.2);
    // The same sensor while it works.
    run(&mut steam, true, true);
    assert_eq!(steam.parts[0].vacuum.unwrap().serial, s.serial);
    // Without electricity, or switched off, it has none.
    run(&mut steam, true, false);
    assert!(steam.parts[0].vacuum.is_none());
    assert_eq!(steam.parts[0].funnel_open, 0.2);
    run(&mut steam, true, true);
    assert_ne!(steam.parts[0].vacuum.unwrap().serial, s.serial);
    run(&mut steam, false, true);
    assert!(steam.parts[0].vacuum.is_none());
}

#[test]
fn a_drill_drags_its_speed_and_turns() {
    let mut steam = Steam { parts: vec![part(DRILL, 9)], ..Default::default() };
    steam.parts[0].speed = 10.0;
    let mut numbers = [0.0; 3];
    tick(&mut steam, 0, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, false);
    // min(0.025, 10 / 560) = 0.017857..; 10 x 0.99 x (1 - that).
    let drag = 0.025f32.min(10.0 / 560.0);
    let speed = (10.0f32 * 0.99) * (1.0 - drag);
    assert_eq!(steam.parts[0].speed, speed);
    assert_eq!(steam.parts[0].drill_turn, speed / 60.0);
    // In a deposit it drags 0.01 more, once.
    steam.parts[0].drill_hit = true;
    tick(&mut steam, 0, &[false], &mut numbers, &mut torque::Net::default(), Unpowered, &mut Dry, false);
    let drag2 = (0.025f32.min(speed / 560.0) + 0.01).max(0.0).min(0.035);
    assert_eq!(steam.parts[0].speed, (speed * 0.99) * (1.0 - drag2));
    assert!(!steam.parts[0].drill_hit);
}

#[test]
fn a_paying_workbench_spawn_takes_coal_from_the_tile_and_a_return_gives_it_back() {
    // sub_1404E45B0's stock gate: min(stock, n) per hopper or duct, the
    // stock drawn down; sub_1405FD1D0: a network's +4/+48/+52 counts once
    // per hopper or duct that reaches it, then zeroed.
    let mut steam = Steam { c: vec![CIsland { capacity: 60, counts: [0; 81] }], parts: vec![part(HOPPER, 4), part(DUCT, 30), part(FIREBOX, 2)], ..Default::default() };
    for p in &mut steam.parts {
        p.c = 0;
    }
    let mut stock = 10;
    assert!(steam.fill_coal_from(&mut stock), "the duct wanted 30 of the 6 left");
    assert_eq!((steam.c[0].counts[COAL], stock), (10, 0));
    steam.c[0].counts[11] = 3;
    steam.c[0].counts[12] = -2;
    assert_eq!(steam.take_warehouse_resources(), [10, 3, (-2i32) as u32]);
    assert_eq!((steam.c[0].counts[COAL], steam.c[0].counts[11], steam.c[0].counts[12]), (0, 0, 0));
    // A network with no hopper or duct is not visited.
    steam.parts.truncate(0);
    steam.parts.push(part(FIREBOX, 2));
    steam.parts[0].c = 0;
    steam.c[0].counts[COAL] = 7;
    assert_eq!(steam.take_warehouse_resources(), [0, 0, 0]);
}
