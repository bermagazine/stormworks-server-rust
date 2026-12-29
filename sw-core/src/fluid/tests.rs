//! The worked numbers of `reference/notes/fluids.md` (sections 1, 2, 4, 5
//! and 7).

use super::*;

fn near(a: f32, b: f32, tolerance: f32) -> bool {
    (a - b).abs() <= tolerance
}

/// The force of a compartment's contents on a body of `mass`.
fn force(v: &Volume, mass: f32, gravity: f32) -> f32 {
    compartment_force(v.liquid(), v.gas(), v.cap, mass, gravity)
}

/// `sub_140200120` tests the outer temperature branch before either
/// reaction. NaN takes its high-temperature branch; a failed low-temperature
/// reactant test never does.
#[test]
fn compartment_reaction_keeps_the_original_temperature_branch() {
    let mut low = Volume::empty(1.0);
    low.temp = 300.0;
    low.vol[JET_FUEL] = 0.009;
    low.vol[DIESEL] = 0.009;
    low.vol[OIL] = 0.02;
    low.react();
    assert_eq!([low.vol[JET_FUEL], low.vol[DIESEL], low.vol[OIL]], [0.009, 0.009, 0.02]);

    let mut high = low;
    high.temp = f32::NAN;
    high.react();
    assert_eq!(high.vol[OIL], 0.0);
    assert_eq!(high.vol[JET_FUEL].to_bits(), (0.009_f32 + 0.009_999_999_8).to_bits());
    assert_eq!(high.vol[DIESEL].to_bits(), (0.009_f32 + 0.009_999_999_8).to_bits());
    assert_eq!(high.total, 0.0, "the original does not recount the cached total here");

    let mut ready = Volume::empty(1.0);
    ready.temp = 300.0;
    ready.vol[JET_FUEL] = 0.01;
    ready.vol[DIESEL] = 0.01;
    ready.react();
    assert_eq!(ready.vol[OIL].to_bits(), 0.02_f32.to_bits());
    assert_eq!([ready.vol[JET_FUEL], ready.vol[DIESEL]], [0.0, 0.0]);
}

/// The recorded tractor's `fluid_tank_medium`: diesel 14.298 and gases
/// 0.241 read 28.42 atm and 145.39 l (fluids.md 1.2;
/// `output_measure_2` 28.417801 in the recording).
#[test]
fn the_tractors_tank_reads_as_recorded() {
    let mut v = Volume::empty(18.75);
    v.add(DIESEL, 14.298);
    v.add(AIR, 0.241);
    eprintln!("physics: tractor tank pressure {:.4} atm (recorded 28.417801), content {:.2} l (recorded 145.39)", v.level(), 10.0 * v.total);
    assert!(near(v.level(), 28.4178, 0.01), "{}", v.level());
    assert!(near(10.0 * v.total, 145.39, 0.01));
}

/// fluids.md 7.1, tests 1 and 2: a medium tank of water, and of diesel.
#[test]
fn a_tank_is_filled_at_the_spawn_and_weighs_a_newton_a_litre() {
    let v = tank_at_spawn(PER_CELL * 12.0, 0, 1.0, false, false);
    assert!(near(v.vol[WATER], 18.5625, 1e-4));
    assert!(near(v.vol[NITROGEN], 0.24675, 1e-6) && near(v.vol[OXYGEN], 0.065625, 1e-6) && near(v.vol[CO2], 0.000125, 1e-7));
    assert!(near(v.total, 18.875, 1e-4));
    assert!(near(tank_weight(&v, 0.0), -188.75, 1e-3));
    assert!(near(tank_weight(&v, 20_000.0), -94.375, 1e-3));
    assert_eq!(tank_weight(&v, 40_000.0), 0.0);
    // Diesel joins the tile-stock pass after the loader; its tank still
    // starts with the same one-atmosphere air volume.
    let diesel = tank_at_spawn(18.75, DIESEL as u32, 1.0, false, true);
    assert!(near(tank_weight(&diesel, 0.0), -188.75, 1e-3));
    let empty_diesel = tank_at_spawn(18.75, DIESEL as u32, 1.0, false, false);
    assert_eq!(empty_diesel.vol[DIESEL], 0.0);
    assert!(near(empty_diesel.total, 18.75 / 60.0, 1e-6));
    assert!(near(empty_diesel.vol[NITROGEN], 0.24675, 1e-6));
    // Half full; a gas tank of air: an atmosphere, or sixty compressed.
    assert!(near(tank_at_spawn(18.75, 0, 0.5, false, false).vol[WATER], 9.28125, 1e-4));
    assert!(near(tank_at_spawn(18.75, 3, 1.0, false, false).total, 18.75 * 0.99 / 60.0, 1e-5));
    let compressed = tank_at_spawn(18.75, 3, 1.0, true, false);
    assert!(near(compressed.total, 18.5625, 1e-4) && near(compressed.level(), 60.0, 1.0));
    eprintln!("physics: medium tank of water {:.4} units, weight {:.2} N; compressed air at {:.1} atm", v.total, tank_weight(&v, 0.0), compressed.level());
}

#[test]
fn first_spawn_limits_fuel_spawners_and_tanks_to_tile_stock() {
    use net::{Compartment, Fluids, Kind, Part};

    let make_part = |kind, compartment| Part {
        body: 0,
        component: 0,
        kind,
        at: [0.0; 3],
        compartment,
        inputs: [NONE; 2],
        outputs: [NONE; 2],
        state_slots: [NONE; 8],
        electric: NONE,
        torque_slot: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        fluid_slots: [NONE; 4],
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    };

    let mut fluids = Fluids::default();
    let compartment = Volume::empty(100.0);
    let air = compartment.cap / 60.0;
    fluids.compartments.push(Compartment {
        body: 0,
        v: compartment,
        around: Blend::COMPARTMENT,
        centre: [0.0; 3],
        low: [0; 3],
        high: [0; 3],
        walls: [[0; 3]; 2],
        state: usize::MAX,
    });
    fluids.parts.push(make_part(Kind::Spawner { fluid: DIESEL as u32, fill: 1.0 }, 0));
    let empty_tank = tank_at_spawn(50.0, JET_FUEL as u32, 1.0, false, false);
    fluids.parts.push(make_part(
        Kind::Tank {
            v: empty_tank,
            slots: [NONE; 2],
            weighs: true,
            around: Blend::AROUND,
            fluid_type: JET_FUEL as u32,
            spawn_fuel: Some((JET_FUEL as u32, 1.0)),
            compressed: false,
        },
        NONE,
    ));

    let mut stock = [20.0, 10.0];
    assert!(fluids.initialize_air(None, Some(&mut stock)));
    assert_eq!(stock, [0.0, 0.0]);
    let filled = &fluids.compartments[0].v;
    assert!(near(filled.vol[DIESEL], 20.0, 1e-6));
    assert!(near(filled.total, air, 1e-6));
    assert!(near(filled.vol[AIR], air, 1e-6));
    assert_eq!(filled.vol[NITROGEN], 0.0);
    let tank = match fluids.parts[1].kind {
        Kind::Tank { v, .. } => v,
        _ => panic!("a class-24 type-8 tank"),
    };
    assert!(near(tank.vol[JET_FUEL], 10.0, 1e-6));
    assert!(near(tank.total, 50.0 / 60.0 + 10.0, 1e-6));
    // The load itself passes over its fill once; the next one that is a
    // first spawn (one of a batch leaves `V+212` set) fills again, on top.
    for expected in [10.0, 10.0 + 49.5] {
        fluids.initialize_air(None, None);
        assert!(matches!(fluids.parts[1].kind, Kind::Tank { v, .. } if near(v.vol[JET_FUEL], expected, 1e-4)));
    }
}

/// fluids.md 7.1, test 3: a spawner fills 1000 cells; what the water
/// weighs on a light and on a heavy body.
#[test]
fn a_spawner_fills_its_compartment_and_the_water_weighs_on_the_hull() {
    let mut c = Volume::empty(1562.5);
    spawn_into(&mut c, 0, 1.0);
    assert!(near(c.vol[WATER], 1546.875, 1e-2));
    assert!(near(force(&c, 1000.0, 10.0), -30_937.5, 0.5));
    assert!(near(force(&c, 125_000.0, 10.0), -15_468.75, 0.5));
    // Diesel and jet fuel are never spawned this way; an empty
    // compartment, or one of an atmosphere of air, weighs nothing.
    let mut fuel = Volume::empty(1562.5);
    spawn_into(&mut fuel, 1, 1.0);
    spawn_into(&mut fuel, 2, 1.0);
    assert_eq!(fuel.total, 0.0);
    fuel.add(AIR, 1562.5 / 60.0);
    assert!(near(force(&fuel, 1000.0, 10.0), 0.0, 0.01));
    // They come on the first spawn instead (`sub_1404E45B0`): r3-5's
    // 303.125-unit compartment, recorded at 292.96 diesel and 4.87 of air
    // 4.2 s after its spawn (its pipes and engines took the rest).
    let mut tank = Volume::empty(303.125);
    super::spawn_fuel_into(&mut tank, 1, 1.0);
    assert!(near(tank.vol[1], 300.093_75, 1e-3) && near(tank.total, 300.093_75, 1e-3));
    super::spawn_fuel_into(&mut tank, 0, 1.0);
    assert!(near(tank.total, 300.093_75, 1e-3));
    let mut full = Volume::empty(303.125);
    full.add(WATER, 302.0);
    super::spawn_fuel_into(&mut full, 2, 1.0);
    assert!(near(full.vol[2], 1.125, 1e-3));
    // 300 units of liquid on a 2.3 t body: about 5.9 kN.
    assert!(near(force(&tank, 2326.0, 10.0), -5_917.0, 5.0));
    // 1000 l in a compartment (fluids.md 5.3): 2000, 1333, 1000 N.
    let mut ton = Volume::empty(1562.5);
    ton.add(WATER, 100.0);
    let forces = [1000.0, 13_500.0, 125_000.0].map(|m| force(&ton, m, 10.0));
    eprintln!("physics: 1000 l in a compartment weighs {:.0} / {:.0} / {:.0} N on 1 t / 13.5 t / 125 t", -forces[0], -forces[1], -forces[2]);
    assert!(near(forces[0], -2000.0, 0.1) && near(forces[1], -1333.3, 0.5) && near(forces[2], -1000.0, 0.1));
}

/// A player's heavy ship: a spawner of jet fuel (`fluid_type` 2,
/// `fluid_fill` 0.4) in a compartment of 51 951.6. The original's state
/// at the spawn (`client-20261121-222636`, the hull alone, tick 2097) holds
/// 20 573 of jet fuel there and a total of 866: the fuel, then an
/// atmosphere of air that sets the total to itself (`sub_1404E45B0`).
#[test]
fn a_fuel_spawner_fills_its_compartment_at_the_first_spawn() {
    let mut v = Volume::empty(51_951.6);
    spawn_fuel_into(&mut v, 2, 0.4);
    assert!(near(v.vol[2], 20_572.8, 0.5) && near(v.total, 20_572.8, 0.5), "{v:?}");
    // The air of `net::Fluids::initialize_air`: no gas, so an atmosphere,
    // the total set to it.
    assert!(v.gas() == 0.0);
    v.vol[AIR] = v.cap / 60.0;
    v.total = v.cap / 60.0;
    assert!(near(v.total, 865.86, 0.01), "{v:?}");
    // It weighs as liquid: 2 x 1000 x 13.79 x 205.7 / 20 N on the hull of
    // that ship (its own gravity by the mass-ratio rule), at the
    // compartment's middle.
    let f = compartment_force(v.liquid(), v.gas(), v.cap, 73_883.0, 13.79);
    assert!(near(f, -283_700.0, 300.0), "{f}");
    // Other fluids are the loader's.
    let mut water = Volume::empty(10.0);
    spawn_fuel_into(&mut water, 0, 1.0);
    assert_eq!(water.total, 0.0);
}

/// A water spawner's original definition has no fluid node. The class
/// itself must still create a part so load-time compartment filling runs.
#[test]
fn a_spawner_without_fluid_nodes_is_built() {
    use crate::blueprint::Blueprint;
    use crate::definition::{Catalog, ComponentDefinition};
    use crate::drive::power::Wiring;
    let definition = ComponentDefinition::parse(r#"<definition type="24" water_component_type="7" mass="1"><voxels><voxel flags="1"><position/></voxel></voxels></definition>"#).unwrap();
    let mut catalog = Catalog::empty();
    catalog.insert("spawner", definition);
    let plan = Blueprint::parse(r#"<vehicle><bodies><body><components><c d="spawner"><o r="1,0,0,0,1,0,0,0,1"><vp/></o></c></components></body></bodies></vehicle>"#).unwrap();
    let electric = Wiring::of(&plan, &mut catalog);
    let fluids = net::Fluids::of(&plan, &mut catalog, &electric);
    assert_eq!(fluids.parts.len(), 1);
    assert!(matches!(fluids.parts[0].kind, net::Kind::Spawner { .. }));
}

/// The first spawn (`sub_1404E45B0`) fills the compartment of a spawner
/// of diesel (the default `fluid_type`) or jet fuel, which the loader
/// passed over: 0.99 of the compartment by its `fluid_fill`, no more than
/// the room it has; then the body's compartments without gas get an
/// atmosphere of air, the total set to that air. Recorded (a vehicle's
/// drone, a spawner of diesel in a hull tank): diesel 278.5008 and air
/// 4.6886 (split into its gases), 0.99 and 1/60 of one capacity.
#[test]
fn the_first_spawn_fills_a_spawners_compartment_with_fuel() {
    use crate::blueprint::Blueprint;
    use crate::definition::{Catalog, ComponentDefinition};
    use crate::drive::power::Wiring;
    assert!(near(278.5008 / 0.99, 4.6886 * 60.0, 0.1), "one capacity for both");
    let definition = ComponentDefinition::parse(r#"<definition type="24" water_component_type="7" mass="1"><voxels><voxel flags="1"><position/></voxel></voxels></definition>"#).unwrap();
    for (attributes, fluid, wanted) in [("", DIESEL, 0.99 * 281.25), (r#" fluid_type="2" fluid_fill="0.5""#, JET_FUEL, 0.495 * 281.25), (r#" fluid_type="0""#, WATER, 0.0)] {
        let mut catalog = Catalog::empty();
        catalog.insert("spawner", definition.clone());
        let plan = Blueprint::parse(&format!(r#"<vehicle><bodies><body><components><c d="spawner"><o r="1,0,0,0,1,0,0,0,1"{attributes}><vp/></o></c></components></body></bodies></vehicle>"#)).unwrap();
        let electric = Wiring::of(&plan, &mut catalog);
        let mut fluids = net::Fluids::of(&plan, &mut catalog, &electric);
        fluids.compartments.push(net::Compartment { body: 0, v: Volume::empty(281.25), around: Blend::COMPARTMENT, centre: [0.0; 3], low: [0; 3], high: [0; 3], walls: [[0; 3]; 2], state: 0 });
        fluids.parts[0].compartment = 0;
        let mut block = vec![0u8; 64];
        fluids.initialize_air(Some(&mut block), None);
        let v = fluids.compartments[0].v;
        assert!(near(v.vol[fluid], wanted, 1e-3), "{attributes}: {:?}", v.vol);
        assert!(near(v.vol[AIR], 281.25 / 60.0, 1e-5) && near(v.total, 281.25 / 60.0, 1e-5), "{attributes}: {v:?}");
        let mut written = Volume::empty(281.25);
        written.read(&block);
        assert_eq!(written.vol, v.vol, "the block has what the compartment holds");
    }
    // No more than the room left.
    let mut full = Volume::empty(10.0);
    full.add(WATER, 9.0);
    spawn_fuel_into(&mut full, 1, 1.0);
    assert!(near(full.vol[DIESEL], 1.0, 1e-6) && near(full.total, 10.0, 1e-6));
    spawn_fuel_into(&mut full, 1, 1.0);
    assert!(near(full.vol[DIESEL], 1.0, 1e-6));
}

/// The sea and the air a port opens into have the pressure of where it
/// is (fluids.md 1.2, 3.3).
#[test]
fn the_outside_has_the_pressure_of_its_place() {
    assert!(near(sea_pressure(0.0), 1.0, 1e-6) && near(sea_pressure(1.0), 1.029, 1e-3) && near(sea_pressure(10.0), 1.28, 0.01));
    for depth in [0.0, 1.0, 2.0, 10.0, 1000.0] {
        assert!(near(sea(depth, 20.0, 0.0).level(), sea_pressure(depth), 1e-3), "{depth}");
    }
    assert!(near(air(0.0, 20.0).level(), 1.0, 1e-4));
    assert!(near(air(1000.0, 20.0).level(), air_pressure(1000.0), 1e-4) && air_pressure(1000.0) < 0.9);
    assert!(near(outside(-2.0, 0.0, 20.0, 20.0, 0.0).level(), 1.058, 1e-3) && near(outside(2.0, 0.0, 20.0, 20.0, 0.0).level(), 1.0, 1e-3));
    // The binary's constants (0x140227201..0x140227231): N2 0x417CAC08,
    // O2 0x40866666, CO2 0x3C03126E (not 0.008's 0x3C03126F); total 20.
    let a = air(0.0, 20.0);
    assert_eq!((a.vol[NITROGEN].to_bits(), a.vol[OXYGEN].to_bits(), a.vol[CO2].to_bits(), a.total), (0x417C_AC08, 0x4086_6666, 0x3C03_126E, 20.0));
}

/// `sub_1401CE060` narrows the height and scaled product before
/// `powf`; it also lets NaN pass the `> 40000` guard. The base words
/// here are calculated from the original expression before libm runs.
#[test]
fn air_pressure_keeps_the_original_float_rounding_and_nan_branch() {
    assert_eq!(air_pressure_base(39_999.9).to_bits(), 0x3dd3dde0);
    assert_eq!(air_pressure_base(40_000.0).to_bits(), 0x3dd3dcb0);
    assert!(air_pressure(f64::NAN).is_nan());
    assert_eq!(air_pressure(40_000.1), 0.0);
}

/// Two equal requests on an island share it; requests beyond what it
/// holds are scaled (fluids.md B.2).
#[test]
fn the_island_solve_grants_by_the_square_of_each_request() {
    let mut island = Volume::empty(ISLAND_CAPACITY);
    island.add(WATER, 1.0);
    let mut slots = [Slot { island: 0, request: 0.4, ..Slot::default() }, Slot { island: 0, request: 0.4, ..Slot::default() }];
    let mut sums = Vec::new();
    solve(&[island], &mut slots, &mut sums);
    assert!(near(slots[0].granted, 0.2, 1e-6) && near(slots[1].granted, 0.2, 1e-6) && slots[0].request == 0.0);
    // Asking 2 of an island of 1: each gets a quarter of its square.
    let mut slots = [Slot { island: 0, request: 1.0, ..Slot::default() }, Slot { island: 0, request: 1.0, ..Slot::default() }];
    solve(&[island], &mut slots, &mut sums);
    assert!(near(slots[0].granted, 0.25, 1e-6));
    // Putting in: limited by the room.
    let mut slots = [Slot { island: 0, request: -4.0, ..Slot::default() }];
    solve(&[island], &mut slots, &mut sums);
    assert!(near(slots[0].granted, -3.0, 1e-6));
}

/// One tick of a set of ports, tanks and pumps on islands: step A, then
/// each in turn.
struct Rig {
    islands: Vec<Volume>,
    slots: Vec<Slot>,
    sums: Vec<[f32; 2]>,
}

impl Rig {
    fn new(islands: usize, slots: &[u32]) -> Rig {
        Rig {
            islands: vec![Volume::empty(ISLAND_CAPACITY); islands],
            slots: slots.iter().map(|island| Slot { island: *island, ..Slot::default() }).collect(),
            sums: Vec::new(),
        }
    }
    fn begin(&mut self) {
        solve(&self.islands, &mut self.slots, &mut self.sums);
    }
    fn port(&mut self, slot: usize, w: &mut Volume) -> f32 {
        let island = self.slots[slot].island as usize;
        litres(&to_volume(&mut self.slots[slot], &mut self.islands[island], w, 0.0, 1.0, false, false, ALL), 1.0)
    }
}

/// fluids.md 7.2, test 1: a port 2 m down fills an empty tank on its
/// island until the tank's pressure is the sea's there; a sealed, empty
/// compartment on it fills nearly full, its liquid at that pressure.
#[test]
fn a_port_under_water_fills_a_tank_and_a_vacuum_compartment() {
    let p = sea_pressure(2.0);
    let mut tank = Volume::empty(18.75);
    let mut room = Volume::empty(156.25);
    let mut rig = Rig::new(1, &[0, 0, 0]);
    let mut first = None;
    for tick in 0..40_000 {
        rig.begin();
        let mut sea_there = sea(2.0, 20.0, 0.0);
        let came = rig.port(0, &mut sea_there);
        first.get_or_insert((tick, came));
        rig.port(1, &mut tank);
        rig.port(2, &mut room);
    }
    let full = room.cap - 8.0 + 8.0 * p / 60.0;
    eprintln!(
        "physics: port 2 m down (p {p:.4}): island {:.4} atm, tank {:.4} atm with {:.3} units, compartment {:.4} atm with {:.3} of {full:.3} units",
        rig.islands[0].level(),
        tank.level(),
        tank.total,
        room.level(),
        room.total
    );
    // The first tick only asks.
    assert_eq!(first, Some((0, 0.0)));
    assert!(near(rig.islands[0].level(), p, 0.01) && near(tank.level(), p, 0.01));
    assert!(near(room.level(), p, 0.01) && near(room.total, full, 0.1));
}

/// fluids.md 7.2, test 2: a `water_pump` at full charge from a port 1 m
/// down into a sealed compartment of air raises it to 10 atm over the
/// sea; off, it lets nothing through.
#[test]
fn a_pump_fills_a_sealed_compartment_to_its_head() {
    // Islands: 0 the sea port and the pump's in, 1 its out and the port
    // into the compartment.
    let run = |on: bool| {
        let mut room = Volume::empty(156.25);
        room.add(AIR, room.cap / 60.0);
        let mut rig = Rig::new(2, &[0, 0, 1, 1]);
        for _ in 0..40_000 {
            rig.begin();
            let mut sea_there = sea(1.0, 20.0, 0.0);
            rig.port(0, &mut sea_there);
            let (head, opening) = if on { (10.0, 1.0) } else { (0.0, 0.0) };
            between(&mut rig.slots, &mut rig.islands, 1, 2, head, opening, true, ALL);
            rig.port(3, &mut room);
        }
        room
    };
    let room = run(true);
    let free = (room.cap - room.liquid()) / room.cap;
    eprintln!("physics: pump head 10 into a sealed compartment of air: {:.3} atm (note: 11.03), {:.1} % full, free / cap {:.3} (note: about 0.094)", room.level(), 100.0 * room.liquid() / room.cap, free);
    assert!(near(room.level(), sea_pressure(1.0) + 10.0, 0.1), "{}", room.level());
    assert!(near(free, 0.094, 0.01));
    let off = run(false);
    assert_eq!(off.liquid(), 0.0);
}

/// fluids.md 7.2, test 3: a valve closed lets nothing through, open it
/// evens the two islands out; one way (type 3) it lets nothing back.
#[test]
fn a_valve_closed_holds_and_open_evens_out() {
    let mut full = Volume::empty(18.75);
    full.add(WATER, 15.0);
    // Tank `a` on island 0, the valve from island 0 to 1, tank `b` on 1.
    let run = |opening: f32, one_way: bool, mut a: Volume, mut b: Volume| {
        let mut rig = Rig::new(2, &[0, 0, 1, 1]);
        for _ in 0..5000 {
            rig.begin();
            rig.port(0, &mut a);
            between(&mut rig.slots, &mut rig.islands, 1, 2, 0.0, opening, one_way, ALL);
            rig.port(3, &mut b);
        }
        (a, b, rig.islands)
    };
    let empty = Volume::empty(18.75);
    let (a, b, islands) = run(0.0, false, full, empty);
    assert!(near(a.total + islands[0].total, 15.0, 0.01) && b.total == 0.0 && islands[1].total == 0.0);
    let (a, b, _) = run(1.0, false, full, empty);
    eprintln!("physics: valve open between a tank of 150 l and an empty one: {:.3} / {:.3} atm, {:.2} / {:.2} units", a.level(), b.level(), a.total, b.total);
    assert!(near(a.level(), b.level(), 0.05) && b.total > 5.0);
    // One way, the full tank on the far side: nothing comes back.
    let (a, _, islands) = run(1.0, true, empty, full);
    assert_eq!(a.total + islands[0].total, 0.0);
}

/// The rooms of a scene of openings: capacity, lowest and highest height,
/// temperature, and what is in it beside its air (units of it).
type Room = (f32, [f32; 2], f32, f32, &'static [(usize, f32)]);

/// Openings worked for some ticks as the logic works them: every room's
/// pressure, then each opening (its two rooms, `None` the outside; from
/// what height to what; the two areas).
fn worked(rooms: &[Room], openings: &[(Option<usize>, Option<usize>, [f32; 2], [f32; 2])], water: f32, ticks: u32) -> Vec<(flood::Pressure, Volume)> {
    use flood::{exchange, End, Outside, Pressure};
    let mut held: Vec<(Pressure, Volume)> = rooms
        .iter()
        .map(|&(cap, _, temp, air, more)| {
            let mut v = Volume::empty(cap);
            let x = f64::from(air) / 60.0;
            for (fluid, share) in [(CO2, 0.0004), (OXYGEN, 0.21), (NITROGEN, 0.7896)] {
                v.vol[fluid] = (x * share) as f32;
            }
            for &(fluid, amount) in more {
                v.vol[fluid] = amount;
            }
            v.temp = temp;
            v.recount();
            (Pressure::default(), v)
        })
        .collect();
    for _ in 0..ticks {
        for (kept, v) in &mut held {
            kept.settle(v);
        }
        for &(a, b, [low, high], [area, mixing]) in openings {
            // The air at 15 degrees, the sea at 8.
            let mut out = Outside::at([0.0; 3], low, high, water, [0.0; 5], 0.0, 0.0);
            out.v.temp = if water > low { 8.0 } else { 15.0 };
            let take = |i: Option<usize>, held: &Vec<(Pressure, Volume)>| i.map(|i| held[i]);
            let (mut ra, mut rb) = (take(a, &held), take(b, &held));
            let height = |i: Option<usize>| i.map_or((0.0, 0.0), |i| (rooms[i].1[0], rooms[i].1[1]));
            let mut out_b = out;
            let mut ea = match &mut ra {
                Some((kept, v)) => End::room(v, kept, height(a)),
                None => out.end(),
            };
            let mut eb = match &mut rb {
                Some((kept, v)) => End::room(v, kept, height(b)),
                None => out_b.end(),
            };
            exchange(&mut ea, &mut eb, low, high, area, mixing);
            for (i, r) in [(a, ra), (b, rb)] {
                if let (Some(i), Some(r)) = (i, r) {
                    held[i] = r;
                }
            }
        }
    }
    held
}

/// The exchange through openings against the decompiled code transcribed
/// on its own, line by line, and run on the same scenes: each room's
/// pressure (`Cv+48`, `Cv+52`), total, liquid, temperature, fresh water,
/// sea water, oxygen and nitrogen.
#[test]
fn the_exchange_through_openings_gives_the_originals_numbers() {
    const AIR_ALONE: &[(usize, f32)] = &[];
    let areas = |cells: f64| [(0.0078125 * cells) as f32, (15.625 * cells / 60.0) as f32];
    let cases: [(&str, Vec<(flood::Pressure, Volume)>, &[[u32; 9]]); 5] = [
        (
            "a door under water, one tick",
            worked(&[(500.0, [-2.0, 0.0], 20.0, 500.0, AIR_ALONE)], &[(Some(0), None, [-1.6, -0.6], areas(9.0))], 0.0, 1),
            &[[0x3f7fffff, 0, 0x4121eaa2, 0x3fe4aa65, 0x419fa831, 0, 0x3fe4aa65, 0x3fe00000, 0x40d28f5c]],
        ),
        (
            "a door under water, five seconds",
            worked(&[(500.0, [-2.0, 0.0], 20.0, 500.0, AIR_ALONE)], &[(Some(0), None, [-1.6, -0.6], areas(9.0))], 0.0, 300),
            &[[0x3f8383c2, 0, 0x433b3c19, 0x4335c91e, 0x41775420, 0, 0x4335c91e, 0x3f92791a, 0x4089af49]],
        ),
        (
            "a door at the waterline",
            worked(&[(500.0, [-1.0, 1.0], 20.0, 500.0, AIR_ALONE)], &[(None, Some(0), [-0.6, 0.6], areas(9.0))], 0.0, 300),
            &[[0x3f802416, 0, 0x43054520, 0x42fe1837, 0x4148a18e, 0, 0x42fe1837, 0x3fa74454, 0x409d3b1a]],
        ),
        (
            "two rooms",
            worked(
                &[(500.0, [0.0, 2.0], 30.0, 200.0, &[(WATER, 300.0)]), (700.0, [0.5, 2.5], 10.0, 900.0, AIR_ALONE)],
                &[(Some(0), Some(1), [0.6, 1.6], areas(6.0))],
                -50.0,
                120,
            ),
            &[
                [0x3f9c49c6, 0, 0x438a16bf, 0x4387c39f, 0x41d86e46, 0x4387c39f, 0, 0x3f79f3ee, 0x406af4a8],
                [0x3f9c7f61, 0, 0x42289f5c, 0x41e3c610, 0x414c1ea8, 0x41e3c610, 0, 0x4037e96c, 0x412ce08a],
            ],
        ),
        (
            "a full room under one with air, a hole in the full one",
            worked(
                &[(200.0, [-9.0, -8.0], 8.0, 1.0, &[(SEA_WATER, 199.0)]), (300.0, [-8.0, -7.0], 8.0, 300.0, &[(SEA_WATER, 20.0)])],
                &[(Some(0), Some(1), [-8.4, -7.6], areas(4.0)), (Some(0), None, [-9.1, -8.0], [0.00225, 0.1])],
                0.0,
                60,
            ),
            &[
                [0x3f890bb1, 0x3f81115b, 0x43480000, 0x4347fd60, 0x41000000, 0, 0x4347fd60, 0x3b0d2318, 0x3c04ab38],
                [0x3f88d5a7, 0, 0x41c02f3b, 0x41982218, 0x41000000, 0, 0x41982218, 0x3f86928a, 0x407cfeff],
            ],
        ),
    ];
    for (name, held, expected) in cases {
        for ((kept, v), expected) in held.iter().zip(expected) {
            let got = [kept.now, kept.over, v.total, v.liquid(), v.temp, v.vol[WATER], v.vol[SEA_WATER], v.vol[OXYGEN], v.vol[NITROGEN]];
            for (got, bits) in got.iter().zip(expected) {
                let want = f32::from_bits(*bits);
                // To the bit where `powf` is that of the original's run-time
                // library, else as near as another's makes it.
                let same = if cfg!(windows) { got.to_bits() == *bits } else { (got - want).abs() <= want.abs() * 1e-4 + 1e-5 };
                assert!(same, "{name}: {got} instead of {want}");
            }
        }
    }
}

/// `c_math_blend_value<float>` with plain easing (`sub_1406EB6F0`,
/// `sub_1406EB740`): a new target more than 0.1 away starts the count;
/// the first step stays, then a fifteenth of the way a tick, then it
/// snaps and settles.
#[test]
fn a_blend_goes_to_its_target_over_fifteen_ticks() {
    let mut b = Blend::AROUND;
    assert!(b.settled());
    b.set(5.0);
    b.step();
    assert_eq!(b.current, 20.0);
    b.step();
    assert_eq!(b.current, 19.0);
    for _ in 0..14 {
        b.step();
    }
    assert_eq!(b.current, 5.0);
    assert!(!b.settled());
    b.step();
    assert!(b.settled() && b.current == 5.0);
}

/// The air's and the sea's temperatures a port's outside takes
/// (`sub_1401D8090(.., 1)`, `sub_1401D7FA0`) are the two ends of the
/// temperature sensor's blend: high in the air the one, deep down the other.
#[test]
fn the_outside_takes_the_airs_and_the_seas_own_temperature() {
    use crate::logic::sensor::temperature;
    let field = [0.3, 0.7, 0.0, 0.0, 0.0];
    let (air, sea) = (air_temperature(field, 100.0), sea_temperature(field, -50.0));
    assert!(near(air, temperature(field, 0.0, [0.0, 100.0, 0.0]), 1e-4), "{air}");
    assert!(near(sea, temperature(field, 0.0, [0.0, -50.0, 0.0]), 1e-4), "{sea}");
    assert!(air != sea);
    // Under water the outside is the sea, at the sea's temperature.
    assert_eq!(outside(-50.0, 0.0, air, sea, 0.0).temp, sea);
    assert_eq!(outside(100.0, 0.0, air, sea, 0.0).temp, air);
}

/// A valve between a full island and an empty one, ticked thirty times;
/// what reached the empty one.
fn through_valve(kind: u32, activate: bool, filter: u32, damaged: bool) -> f32 {
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Nowhere};
    use net::{Fluids, Kind, Part};
    let mut f = Fluids::default();
    let mut full = Volume::empty(ISLAND_CAPACITY);
    full.vol[WATER] = 3.0;
    full.total = 3.0;
    f.islands = vec![full, Volume::empty(ISLAND_CAPACITY)];
    f.slots = vec![Slot { island: 0, ..Slot::default() }, Slot { island: 1, ..Slot::default() }];
    f.parts.push(Part {
        torque_slot: NONE,
        body: 0,
        component: 0,
        fluid_slots: [0, 1, NONE, NONE],
        kind: Kind::Valve { a: 0, b: 1, kind, activate, pressed: false, wanted: 0.0, filter, electric: NONE },
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [NONE; 2],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged,
    });
    let mut power = Grid::default();
    power.infinite = true;
    for _ in 0..30 {
        f.begin();
        f.tick(0, &[], &mut [], &mut [], &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
    }
    f.islands[1].total
}

/// The valve's open flag (0x140304E85..0x140304FDA): `comp+1208` when
/// damaged, open for check valves and filters otherwise; the mask is the
/// part's `fluid_filter`, 0 (nothing passes) when the document leaves it
/// out.
#[test]
fn a_damaged_valve_goes_by_its_activate_byte_and_an_unstated_filter_passes_nothing() {
    assert!(through_valve(3, false, ALL, false) > 0.1);
    assert!(through_valve(10, false, ALL, false) > 0.1);
    assert_eq!(through_valve(3, false, ALL, true), 0.0);
    assert!(through_valve(3, true, ALL, true) > 0.1);
    assert_eq!(through_valve(10, false, net::FILTER_WHEN_ABSENT, false), 0.0);
    // Fresh water only: the mask's bit 0.
    assert!(through_valve(10, false, 1, false) > 0.1);
    assert_eq!(through_valve(10, false, 1 << DIESEL, false), 0.0);
}

/// A nozzle on a body: a full island is let out into the open air and
/// thrown out of the mouth, up its own axis (v1.15.33 `sub_1403561D0`);
/// an empty one throws nothing, and what is not taken does not pile up. A
/// hose lets its island out in the same way.
#[test]
fn what_leaves_a_nozzle_is_sprayed() {
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Mount, Nowhere};
    use net::{Fluids, Kind, Part};
    let mut f = Fluids::default();
    f.islands = vec![Volume::empty(ISLAND_CAPACITY)];
    f.slots = vec![Slot { island: 0, ..Slot::default() }];
    let mount = Mount::new([0; 3], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]);
    f.parts.push(Part {
        torque_slot: NONE,
        body: 0,
        component: 4,
        fluid_slots: [0, NONE, NONE, NONE],
        kind: Kind::Nozzle {
            slot: 0,
            rotation: [0.0; 2],
            has_pitch: false,
            pivot_negative: false,
            pitch_positive: false,
            mouth: Some([0.0; 3]),
            barrel: Some(crate::spray::Barrel { mount, pivot: [0.0; 3] }),
        },
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [NONE; 2],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    });
    let frame = BodyFrame::new([100.0, 10.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0);
    let mut power = Grid::default();
    let mut tick = |f: &mut Fluids| {
        f.begin();
        f.tick(0, &[], &mut [], &mut [], &mut power, &mut crate::drive::torque::Net::default(), Some((&frame, &Nowhere)));
    };
    tick(&mut f);
    assert!(f.take_sprayed().is_empty(), "nothing in it");
    let fill = |f: &mut Fluids| {
        f.islands[0] = Volume::empty(ISLAND_CAPACITY);
        f.islands[0].vol[WATER] = ISLAND_CAPACITY * 2.0;
        f.islands[0].recount();
    };
    for _ in 0..5 {
        fill(&mut f);
        tick(&mut f);
    }
    assert!(f.islands[0].total < ISLAND_CAPACITY * 2.0);
    let sprayed = f.take_sprayed();
    assert_eq!(sprayed.len(), 1);
    assert_eq!((sprayed[0].body, sprayed[0].component, sprayed[0].at), (0, 4, [100.0, 10.0, 0.0]));
    let v = sprayed[0].velocity(&mut || panic!("a closed nozzle draws nothing"));
    assert!(v[0] == 0.0 && v[1] > 0.0 && v[2] == 0.0, "{v:?}");
    assert!(f.take_sprayed().is_empty());

    f.parts.clear();
    let mut around = outside(1.0, -100.0, 20.0, 10.0, 0.0);
    let mut out = 0.0;
    for _ in 0..5 {
        fill(&mut f);
        f.begin();
        out = f.let_out(0, &mut around).unwrap().liquid();
    }
    assert!(out > 0.0 && f.pressure(0) > 1.0);
    assert!(f.let_out(1, &mut around).is_none());
    assert_eq!(f.pressure(1), 0.0);
}

/// A measure in a compartment fills the channels of its composite with
/// what the compartment holds (0x140303798..0x1403038B8): a liquid one the
/// liquids, ten a unit; a gas one the gases, six hundred a unit, channel 3
/// being oxygen, CO2 and nitrogen together.
#[test]
fn a_measure_tells_each_fluid_of_its_compartment_on_its_composite() {
    use crate::chip::Composite;
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Nowhere};
    use net::{Compartment, Fluids, Kind, Part};
    let run = |gas: bool| {
        let mut f = Fluids::default();
        let mut v = Volume::empty(10.0);
        v.vol[WATER] = 2.0;
        v.vol[SEA_WATER] = 1.0;
        v.add(AIR, 0.5);
        f.compartments.push(Compartment { body: 0, v, around: Blend::COMPARTMENT, centre: [0.0; 3], low: [0; 3], high: [0; 3], walls: [[0; 3]; 2], state: usize::MAX });
        f.parts.push(Part {
            torque_slot: NONE,
            body: 0,
            component: 0,
            fluid_slots: [NONE; 4],
            kind: Kind::Measure { gas },
            at: [0.0; 3],
            compartment: 0,
            inputs: [NONE; 2],
            outputs: [0, 1],
            state_slots: [NONE; 8],
            electric: NONE,
            state: usize::MAX,
            secondary_state: usize::MAX,
            tertiary_state: usize::MAX,
            slot_state: [usize::MAX; 2],
            interactive: usize::MAX,
            activate: usize::MAX,
            rotation: usize::MAX,
            composite: 0,
            voxels: 1.0,
            facing: [1.0, 0.0, 0.0],
            damaged: false,
        });
        let mut composites = vec![Composite::default()];
        composites[0].numbers[3] = -1.0;
        composites[0].numbers[0] = -1.0;
        let mut numbers = [0.0f32; 2];
        f.tick(0, &[], &mut numbers, &mut composites, &mut Grid::default(), &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
        (numbers, composites[0].numbers)
    };
    let (out, liquid) = run(false);
    assert_eq!(out, [30.0, 100.0]);
    assert_eq!((liquid[0], liquid[6], liquid[3]), (20.0, 10.0, -1.0));
    let (out, gas) = run(true);
    let o2 = (0.5f32 * 0.21 * 60.0) * 10.0;
    assert!(near(out[0], 0.5 * 600.0, 1e-3), "{}", out[0]);
    assert_eq!(gas[0], -1.0);
    assert!(near(gas[10], o2, 1e-4) && near(gas[3], 0.5 * 600.0, 1e-2), "{} {}", gas[10], gas[3]);
}


/// The original class 24 serializer writes both fluid-slot records even for
/// kinds whose tick is not modeled (sub_14071A320, class 24 serializer).
#[test]
fn an_unmodelled_fluid_part_writes_both_state_slots() {
    use net::{Fluids, Kind, Part};

    let mut fluids = Fluids::default();
    fluids.slots = vec![
        Slot { request: 0.25, granted: -0.5, ..Slot::default() },
        Slot { request: 1.5, granted: 2.0, ..Slot::default() },
    ];
    fluids.parts.push(Part {
        torque_slot: NONE,
        body: 0,
        component: 0,
        fluid_slots: [0, 1, NONE, NONE],
        kind: Kind::Idle,
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [NONE; 2],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [0, 12],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    });
    let mut block = [0xFF; 24];

    fluids.write(&mut block);

    assert_eq!(&block[0..4], &[0xFF; 4]);
    assert_eq!(&block[4..8], &0.25f32.to_le_bytes());
    assert_eq!(&block[8..12], &(-0.5f32).to_le_bytes());
    assert_eq!(&block[12..16], &[0xFF; 4]);
    assert_eq!(&block[16..20], &1.5f32.to_le_bytes());
    assert_eq!(&block[20..24], &2.0f32.to_le_bytes());
}


/// `sub_140302340`, case 6: damaged outputs zero, a disconnected
/// sensor leaves its previous output, and a connected one reports the
/// pressure of its fluid island (`sub_140201080`).
#[test]
fn a_pressure_sensor_reports_its_island_and_retains_a_disconnected_output() {
    use crate::chip::Composite;
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Nowhere};
    use net::{Fluids, Kind, Part};

    let mut fluids = Fluids::default();
    let mut island = Volume::empty(ISLAND_CAPACITY);
    island.total = 1.0;
    fluids.islands.push(island);
    fluids.slots.push(Slot { island: 0, ..Slot::default() });
    fluids.parts.push(Part {
        torque_slot: NONE,
        body: 0,
        component: 0,
        fluid_slots: [0, NONE, NONE, NONE],
        kind: Kind::PressureSensor { slot: 0 },
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [0, NONE],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    });
    let mut numbers = [0.0];
    let mut composites: [Composite; 0] = [];
    let mut power = Grid::default();
    fluids.tick(0, &[], &mut numbers, &mut composites, &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
    assert_eq!(numbers[0].to_bits(), 15.0f32.to_bits());
    fluids.parts[0].damaged = true;
    numbers[0] = 2.0;
    fluids.tick(0, &[], &mut numbers, &mut composites, &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
    assert_eq!(numbers[0], 0.0);
    fluids.parts[0].damaged = false;
    fluids.slots[0].island = NONE;
    numbers[0] = 3.0;
    fluids.tick(0, &[], &mut numbers, &mut composites, &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
    assert_eq!(numbers[0], 3.0);
}

/// `sub_140302340`, case 9, writes comp+1500 to output_measure
/// even when it skips both fluid transfers. The original semi-trailer
/// records 0x4162c222 at fluid_heat_sink component 421 in that case.
#[test]
fn a_radiator_reports_temperature_without_fluid_islands() {
    use crate::chip::Composite;
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Nowhere};
    use net::{Fluids, Kind, Part};

    let mut fluids = Fluids::default();
    let mut v = Volume::empty(1.0);
    v.temp = f32::from_bits(0x4162c222);
    fluids.parts.push(Part {
        torque_slot: NONE,
        body: 0,
        component: 421,
        fluid_slots: [0, 1, NONE, NONE],
        kind: Kind::Radiator { v, slots: [0, 1], fan: false, around: Blend::AROUND, electric: NONE },
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [0, NONE],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    });
    let mut numbers = [0.0];
    let mut composites: [Composite; 0] = [];
    let mut power = Grid::default();
    fluids.tick(0, &[], &mut numbers, &mut composites, &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
    assert_eq!(numbers[0].to_bits(), 0x4162c222);
}

/// The converter's state and flow follow its source tick: input slot, 3%
/// CO2 loss, then output slot (sub_140302340, case 0xD).
#[test]
fn a_catalytic_converter_reduces_its_co2_buffer_by_three_percent_per_tick() {
    use crate::chip::Composite;
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Nowhere};
    use net::{Fluids, Kind, Part};

    let mut fluids = Fluids::default();
    let mut v = Volume::empty(0.5);
    v.add(CO2, 1.0);
    fluids.parts.push(Part {
        torque_slot: NONE,
        body: 0,
        component: 0,
        fluid_slots: [0, 1, NONE, NONE],
        kind: Kind::CatalyticConverter { v },
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [NONE; 2],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    });
    let mut numbers = [];
    let mut composites: [Composite; 0] = [];
    let mut power = Grid::default();

    fluids.tick(0, &[], &mut numbers, &mut composites, &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);

    let Kind::CatalyticConverter { v } = fluids.parts[0].kind else { panic!("not a catalytic converter") };
    assert_eq!(v.vol[CO2], 0.97);
    // The source leaves total alone after the decay unless a later slot
    // operation moves fluid and recounts it.
    assert_eq!(v.total, 1.0);
}


/// Fitting a class-24 exchanger takes both buffers from the spawned state block.
#[test]
fn fitting_an_exchanger_reads_both_spawned_buffers() {
    use crate::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
    use crate::blueprint::Blueprint;
    use crate::drive::power::Wiring;
    use crate::state::Layout;
    use net::{Fluids, Kind};

    let mut catalog = Catalog::empty();
    catalog.insert(
        "air_exchanger",
        ComponentDefinition {
            class: 24,
            water_component_type: 18,
            voxels: vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }],
            nodes: (0..4).map(|_| LogicNode { is_output: false, kind: 3, position: [0, 0, 0] }).collect(),
            ..Default::default()
        },
    );
    let text = "<vehicle><bodies><body><components><c d=\"air_exchanger\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body></bodies><logic_node_links/></vehicle>";
    let plan = Blueprint::parse(text).unwrap();
    let mut layout = Layout::of(text, &plan, &mut catalog).unwrap();

    let mut primary = Volume::empty(0.5);
    primary.add(CO2, 0.125);
    primary.temp = 41.0;
    let at = layout.field(0, "contained_volume").unwrap().0;
    primary.write(&mut layout.block[at..at + 64]);
    let mut secondary = Volume::empty(0.5);
    secondary.add(WATER, 0.25);
    secondary.temp = 7.0;
    let at = layout.field(0, "contained_volume_secondary").unwrap().0;
    secondary.write(&mut layout.block[at..at + 64]);

    let mut fluids = Fluids::of(&plan, &mut catalog, &Wiring::default());
    fluids.fit(&layout);
    let Kind::HeatExchanger { primary: got_primary, secondary: got_secondary, .. } = fluids.parts[0].kind else {
        panic!("not a heat exchanger")
    };
    assert_eq!(got_primary, primary);
    assert_eq!(got_secondary, secondary);
}

/// Type 18 uses gas from its first buffer and liquid from its second to
/// exchange heat, then both temperatures drift toward ambient (case 0x12).
#[test]
fn an_air_exchanger_shares_heat_between_its_gas_and_liquid_buffers() {
    use crate::chip::Composite;
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Nowhere};
    use net::{Fluids, Kind, Part};

    let mut primary = Volume::empty(0.5);
    primary.add(CO2, 1.0);
    primary.temp = 40.0;
    let mut secondary = Volume::empty(0.5);
    secondary.add(WATER, 1.0);
    secondary.temp = 20.0;
    let mut fluids = Fluids::default();
    fluids.parts.push(Part {
        torque_slot: NONE,
        body: 0,
        component: 0,
        fluid_slots: [NONE; 4],
        kind: Kind::HeatExchanger { primary, secondary, kind: 18, around: crate::fluid::Blend::AROUND },
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [0, 1],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    });
    let mut numbers = [0.0; 2];
    let mut composites: [Composite; 0] = [];
    let mut power = Grid::default();

    fluids.tick(0, &[], &mut numbers, &mut composites, &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);

    let Kind::HeatExchanger { primary, secondary, .. } = fluids.parts[0].kind else { panic!("not an air exchanger") };
    assert!(near(primary.temp, 39.6803, 1e-4), "{}", primary.temp);
    assert!(near(secondary.temp, 20.2997, 1e-4), "{}", secondary.temp);
    assert_eq!(numbers, [primary.temp, secondary.temp]);
}

/// `sub_140301A70` gives type 24 one unit of capacity per voxel.
#[test]
fn the_desalinator_has_the_original_voxel_capacity() {
    use crate::blueprint::Blueprint;
    use crate::definition::{Catalog, ComponentDefinition};
    use crate::drive::power::Wiring;
    let definition = ComponentDefinition::parse(r#"<definition type="24" water_component_type="24" mass="1"><voxels><voxel flags="1"><position/></voxel><voxel flags="1"><position x="1"/></voxel></voxels></definition>"#).unwrap();
    let mut catalog = Catalog::empty();
    catalog.insert("desalinator", definition);
    let plan = Blueprint::parse(r#"<vehicle><bodies><body><components><c d="desalinator"><o r="1,0,0,0,1,0,0,0,1"><vp/></o></c></components></body></bodies></vehicle>"#).unwrap();
    let electric = Wiring::of(&plan, &mut catalog);
    let fluids = net::Fluids::of(&plan, &mut catalog, &electric);
    assert_eq!(fluids.parts.len(), 1);
    let net::Kind::Desalinator { v } = fluids.parts[0].kind else { panic!("type 24 is not a desalinator") };
    assert_eq!(v.cap.to_bits(), 2.0f32.to_bits());
}

/// `sub_140302340` case 0x18 converts 0.0003 units each tick even when
/// both slots are disconnected, then lets only fresh water out of slot 1.
#[test]
fn the_desalinator_converts_seawater_and_filters_its_output() {
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Nowhere};
    use net::{Fluids, Kind, Part};
    let mut fluids = Fluids::default();
    let mut v = Volume::empty(2.0);
    v.vol[SEA_WATER] = 0.6;
    v.vol[WATER] = 0.5;
    v.recount();
    fluids.parts.push(Part {
        torque_slot: NONE,
        body: 0,
        component: 0,
        fluid_slots: [NONE, 0, NONE, NONE],
        kind: Kind::Desalinator { v },
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [NONE; 2],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 2.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    });
    fluids.islands.push(Volume::empty(ISLAND_CAPACITY));
    fluids.slots.push(Slot { island: 0, ..Slot::default() });
    let mut power = Grid::default();
    fluids.tick(0, &[], &mut [], &mut [], &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
    let Kind::Desalinator { v } = fluids.parts[0].kind else { unreachable!() };
    assert_eq!(v.vol[WATER].to_bits(), (0.5_f32 + 0.000_300_000_01).to_bits());
    assert_eq!(v.vol[SEA_WATER].to_bits(), (0.6_f32 - 0.000_300_000_01).to_bits());
    assert_eq!(v.total.to_bits(), (v.vol[WATER] + v.vol[SEA_WATER]).to_bits());
    for _ in 0..20 {
        fluids.begin();
        fluids.tick(0, &[], &mut [], &mut [], &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
    }
    assert!(fluids.islands[0].vol[WATER] > 0.0);
    assert_eq!(fluids.islands[0].vol[SEA_WATER], 0.0);

    let Kind::Desalinator { mut v } = fluids.parts[0].kind else { unreachable!() };
    v.vol[SEA_WATER] = 0.000_299;
    v.recount();
    fluids.parts[0].kind = Kind::Desalinator { v };
    fluids.slots[0].island = NONE;
    fluids.begin();
    assert!(!fluids.is_due(&[], &[]));
    fluids.tick(0, &[], &mut [], &mut [], &mut power, &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
    let Kind::Desalinator { v } = fluids.parts[0].kind else { unreachable!() };
    assert_eq!(v.vol[SEA_WATER].to_bits(), 0.000_299_f32.to_bits());
    let mut v = v;
    v.vol[SEA_WATER] = 0.000_6;
    v.recount();
    fluids.parts[0].kind = Kind::Desalinator { v };
    assert!(fluids.is_due(&[], &[]));
}

/// `sub_140302340` case 0x1E reads compartment pressure first, otherwise
/// air pressure at world height, and writes zero when the part is damaged.
#[test]
fn the_barometer_uses_compartment_or_world_air_pressure_and_damage_zero() {
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Nowhere};
    use net::{Compartment, Fluids, Kind, Part};
    let mut fluids = Fluids::default();
    fluids.parts.push(Part {
        torque_slot: NONE,
        body: 0,
        component: 0,
        fluid_slots: [NONE; 4],
        kind: Kind::Barometer,
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [0, NONE],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    });
    let frame = BodyFrame::new([0.0, 100.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
    let mut output = [-1.0];
    let mut power = Grid::default();
    fluids.tick(0, &[], &mut output, &mut [], &mut power, &mut crate::drive::torque::Net::default(), Some((&frame, &Nowhere)));
    assert_eq!(output[0].to_bits(), air_pressure(100.0).to_bits());

    let mut held = Volume::empty(2.0);
    held.total = 0.05;
    fluids.compartments.push(Compartment {
        body: 0,
        v: held,
        around: Blend::AROUND,
        centre: [0.0; 3],
        low: [0; 3],
        high: [0; 3],
        walls: [[0; 3]; 2],
        state: usize::MAX,
    });
    fluids.parts[0].compartment = 0;
    fluids.tick(0, &[], &mut output, &mut [], &mut power, &mut crate::drive::torque::Net::default(), Some((&frame, &Nowhere)));
    assert_eq!(output[0].to_bits(), 1.5f32.to_bits());

    fluids.parts[0].damaged = true;
    fluids.tick(0, &[], &mut output, &mut [], &mut power, &mut crate::drive::torque::Net::default(), Some((&frame, &Nowhere)));
    assert_eq!(output[0].to_bits(), 0.0f32.to_bits());
}

/// `sub_140302340` case 0x20 selects the same gas and liquid masks as
/// `sub_140200400`, transfers between two islands, and reports slot B flow.
#[test]
fn relief_valves_filter_gas_or_liquid_and_report_the_second_slots_flow() {
    use crate::blueprint::Blueprint;
    use crate::definition::{Catalog, ComponentDefinition};
    use crate::drive::power::{Grid, Wiring};
    use crate::drive::{BodyFrame, Nowhere};
    use net::{Fluids, Kind, Part};

    let mask_of = |subtype: Option<u32>| {
        let attr = subtype.map_or(String::new(), |value| format!(r#" logic_gate_subtype="{value}""#));
        let definition = ComponentDefinition::parse(&format!(r#"<definition type="24" water_component_type="32"{attr} mass="1"><voxels><voxel flags="1"><position/></voxel></voxels></definition>"#)).unwrap();
        let mut catalog = Catalog::empty();
        catalog.insert("relief", definition);
        let plan = Blueprint::parse(r#"<vehicle><bodies><body><components><c d="relief"><o r="1,0,0,0,1,0,0,0,1"><vp/></o></c></components></body></bodies></vehicle>"#).unwrap();
        let electric = Wiring::of(&plan, &mut catalog);
        let fluids = Fluids::of(&plan, &mut catalog, &electric);
        let Kind::ReliefValve { mask, .. } = fluids.parts[0].kind else { panic!("type 32 is not a relief valve") };
        mask
    };
    let gas = mask_of(Some(1));
    let liquid = mask_of(None);
    assert_eq!(gas, 0x1c98);
    assert_eq!(liquid, 0x0367);

    let pass = |mask: u32, damaged: bool| {
        let mut fluids = Fluids::default();
        let mut source = Volume::empty(ISLAND_CAPACITY);
        source.vol[WATER] = 1.0;
        source.vol[SEA_WATER] = 0.2;
        source.vol[CO2] = 0.1;
        source.recount();
        fluids.islands = vec![source, Volume::empty(ISLAND_CAPACITY)];
        fluids.slots = vec![
            Slot { island: 0, granted: 1.0, ..Slot::default() },
            Slot { island: 1, granted: -1.0, ..Slot::default() },
        ];
        fluids.parts.push(Part {
            torque_slot: NONE,
            body: 0,
            component: 0,
            fluid_slots: [0, 1, NONE, NONE],
            kind: Kind::ReliefValve { a: 0, b: 1, mask },
            at: [0.0; 3],
            compartment: NONE,
            inputs: [NONE; 2],
            outputs: [0, NONE],
            state_slots: [NONE; 8],
            electric: NONE,
            state: usize::MAX,
            secondary_state: usize::MAX,
            tertiary_state: usize::MAX,
            slot_state: [usize::MAX; 2],
            interactive: usize::MAX,
            activate: usize::MAX,
            rotation: usize::MAX,
            composite: NONE,
            voxels: 1.0,
            facing: [1.0, 0.0, 0.0],
            damaged,
        });
        let mut output = [0.0];
        fluids.tick(0, &[], &mut output, &mut [], &mut Grid::default(), &mut crate::drive::torque::Net::default(), None::<(&BodyFrame, &Nowhere)>);
        (fluids.islands[1], output[0], fluids.slots[1].flow)
    };
    let (gas_out, gas_value, gas_flow) = pass(gas, false);
    assert!(gas_out.vol[CO2] > 0.0);
    assert_eq!(gas_out.vol[WATER], 0.0);
    assert_eq!(gas_out.vol[SEA_WATER], 0.0);
    assert_eq!(gas_value.to_bits(), (gas_flow * 60.0).to_bits());
    assert!(gas_value < 0.0);

    let (liquid_out, liquid_value, liquid_flow) = pass(liquid, false);
    assert!(liquid_out.vol[WATER] > 0.0 && liquid_out.vol[SEA_WATER] > 0.0);
    assert_eq!(liquid_out.vol[CO2], 0.0);
    assert_eq!(liquid_value.to_bits(), (liquid_flow * 60.0).to_bits());
    assert!(liquid_value < 0.0);
    assert_eq!(pass(gas, true), (gas_out, gas_value, gas_flow));
}

/// `sub_140200490`/`sub_140200510` return zero before reading any element
/// when the cached total at Volume+64 is nonpositive.
#[test]
fn volumes_with_nonpositive_total_have_no_liquid_or_gas_in_the_original() {
    let mut v = Volume::empty(10.0);
    v.vol[WATER] = 1.0;
    v.vol[CO2] = 0.5;
    assert_eq!(v.total.to_bits(), 0.0f32.to_bits());
    assert_eq!(v.liquid().to_bits(), 0.0f32.to_bits());
    assert_eq!(v.gas().to_bits(), 0.0f32.to_bits());
    assert_eq!(v.push().to_bits(), 0.0f32.to_bits());
    v.total = -1.0;
    assert_eq!(v.liquid().to_bits(), 0.0f32.to_bits());
    assert_eq!(v.gas().to_bits(), 0.0f32.to_bits());
    v.recount();
    assert_eq!(v.liquid().to_bits(), 1.0f32.to_bits());
    assert_eq!(v.gas().to_bits(), 0.5f32.to_bits());
}

/// A connection's fluid (`sub_1402E6C20` 0x1402E6F2B: `sub_1402027B0(mine,
/// partner, 0, 0.5, both ways, all)`): between the islands of two vehicles
/// it moves just what it moves between two islands of one, ticked as the
/// vehicles tick (each tick's solve grants what the last asked), and the
/// two come level with nothing lost.
#[test]
fn a_connection_evens_out_two_vehicles_fluid_as_two_islands_of_one() {
    use crate::fluid::net::Fluids;
    let island = |water: f32| {
        let mut v = Volume::empty(ISLAND_CAPACITY);
        v.vol[WATER] = water;
        v.total = water;
        v
    };
    let slot = |island: u32| Slot { island, ..Slot::default() };
    let (mut a, mut b, mut one) = (Fluids::default(), Fluids::default(), Fluids::default());
    a.islands.push(island(ISLAND_CAPACITY * 0.8));
    b.islands.push(island(0.0));
    a.slots.push(slot(0));
    b.slots.push(slot(0));
    one.islands.extend([island(ISLAND_CAPACITY * 0.8), island(0.0)]);
    one.slots.extend([slot(0), slot(1)]);
    for _ in 0..600 {
        a.exchange(0, Some(&mut b), 0, 0.5);
        one.exchange(0, None, 1, 0.5);
        for f in [&mut a, &mut b, &mut one] {
            // What it asks keeps the vehicle's fluids ticking.
            assert!(f.is_due(&[], &[]) || f.slots[0].request.abs() <= 1e-4);
            f.begin();
        }
    }
    assert_eq!((a.islands[0].total.to_bits(), b.islands[0].total.to_bits()), (one.islands[0].total.to_bits(), one.islands[1].total.to_bits()));
    let (x, y) = (a.islands[0].total, b.islands[0].total);
    assert!(near(x + y, ISLAND_CAPACITY * 0.8, 1e-4) && near(x, y, 0.01 * ISLAND_CAPACITY), "{x} {y}");
    // An end with no island moves nothing.
    let mut c = Fluids::default();
    c.slots.push(slot(NONE));
    assert_eq!(a.exchange(0, Some(&mut c), 0, 0.5).total, 0.0);
}

/// A pipe open to the sea lets its fuel out into it, which is oil on the
/// sea there; oil on the sea comes in with the water, and is taken from it
/// (`sub_1403561D0`, `sub_14027A370`).
#[test]
fn a_pipe_in_the_sea_lets_oil_out_and_takes_it_in() {
    use crate::drive::power::Grid;
    use crate::drive::{BodyFrame, Surroundings};
    use crate::logic::sensor::Sensing;
    use net::{Fluids, Kind, Part};
    use std::cell::RefCell;

    #[derive(Default)]
    struct Sea(RefCell<crate::oil_spill::OilSpill>);
    impl Sensing for Sea {
        fn oil_spill(&self, at: [f64; 3]) -> f32 {
            self.0.borrow().at(at)
        }
        fn spill_oil(&self, at: [f64; 3], amount: f32) {
            self.0.borrow_mut().add(at, amount, 3);
        }
    }
    impl Surroundings for Sea {
        fn ray(&self, _: [f64; 3], _: [f32; 3], _: f32) -> Option<crate::drive::wheel::Contact> {
            None
        }
        fn water(&self, _: f64, _: f64) -> f64 {
            0.0
        }
        fn sensing(&self) -> &dyn Sensing {
            self
        }
    }

    let port = |slot| Part {
        torque_slot: NONE,
        body: 0,
        component: 0,
        fluid_slots: [NONE; 4],
        kind: Kind::Port { slot, kind: 3, activate: false },
        at: [0.0; 3],
        compartment: NONE,
        inputs: [NONE; 2],
        outputs: [NONE; 2],
        state_slots: [NONE; 8],
        electric: NONE,
        state: usize::MAX,
        secondary_state: usize::MAX,
        tertiary_state: usize::MAX,
        slot_state: [usize::MAX; 2],
        interactive: usize::MAX,
        activate: usize::MAX,
        rotation: usize::MAX,
        composite: NONE,
        voxels: 1.0,
        facing: [1.0, 0.0, 0.0],
        damaged: false,
    };
    let run = |island: Volume, sea: &Sea, ticks: usize| -> Volume {
        let mut fluids = Fluids::default();
        fluids.islands.push(island);
        fluids.slots.push(Slot { island: 0, ..Slot::default() });
        fluids.parts.push(port(0));
        assert!(fluids.opens_outside());
        let frame = BodyFrame::new([500.0, -1.0, 500.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        for _ in 0..ticks {
            fluids.begin();
            fluids.tick(0, &[], &mut [], &mut [], &mut Grid::default(), &mut crate::drive::torque::Net::default(), Some((&frame, sea)));
        }
        fluids.islands[0]
    };
    // Diesel and jet fuel under pressure.
    let mut fuel = Volume::empty(ISLAND_CAPACITY);
    fuel.add(DIESEL, 0.6 * ISLAND_CAPACITY);
    fuel.add(JET_FUEL, 0.3 * ISLAND_CAPACITY);
    let sea = Sea::default();
    let left = run(fuel, &sea, 200);
    let spilt = sea.0.borrow().at([500.0, 0.0, 500.0]);
    let gone = (fuel.vol[DIESEL] - left.vol[DIESEL]) + (fuel.vol[JET_FUEL] - left.vol[JET_FUEL]) - left.vol[OIL];
    // What the pipe and the sea mix besides (`sub_140202270`) is not
    // counted, the original's way.
    assert!(gone > 3.5 && spilt < gone && spilt > 0.95 * gone, "{spilt} {gone} {left:?}");
    assert!(sea.0.borrow_mut().tick().iter().all(|c| c.cell == (0, 0) && c.vehicle == 3 && c.delta > 0.0));
    // An empty pipe under an oily sea.
    let sea = Sea::default();
    sea.0.borrow_mut().set([500.0, 0.0, 500.0], 20.0);
    let filled = run(Volume::empty(ISLAND_CAPACITY), &sea, 200);
    let taken = 20.0 - sea.0.borrow().at([500.0, 0.0, 500.0]);
    assert!(taken > 0.0 && (taken / filled.vol[OIL] - 1.0).abs() < 0.05, "{taken} {filled:?}");
    assert!((filled.vol[OIL] / filled.vol[SEA_WATER] - 1.0).abs() < 0.1, "half oil: {filled:?}");
}

/// What a tile's fluid trade marker looks for and does (`sub_1404D1D20`,
/// `sub_14064FEA0` of v1.15.33).
#[test]
fn a_fluid_trade_takes_the_first_largest_compartment_and_its_one_fluid() {
    use net::{Compartment, Fluids};
    let mut fluids = Fluids::default();
    assert_eq!(fluids.largest_compartment(), None);
    for (body, cap) in [(0, 50.0), (0, 100.0), (1, 80.0), (1, 100.0)] {
        fluids.compartments.push(Compartment { body, v: Volume::empty(cap), around: Blend::COMPARTMENT, centre: [0.0; 3], low: [0; 3], high: [0; 3], walls: [[0; 3]; 2], state: usize::MAX });
    }
    let held = fluids.compartments[1].v.total;
    assert_eq!(fluids.largest_compartment(), Some((0, 1, 100.0, held)));
    let before = fluids.compartments[1].v.vol[DIESEL];
    assert!(!fluids.is_due(&[], &[]));
    assert!(fluids.trade(0, 1, DIESEL as u32, 0.1));
    let v = &fluids.compartments[1].v;
    assert_eq!((v.vol[DIESEL], v.total), (before + 0.1, held + 0.1));
    // Something moved: the vehicle's fluids tick again.
    assert!(fluids.is_due(&[], &[]));
    // No such fluid, compartment or body: nothing.
    let same = fluids.clone();
    assert!(!fluids.trade(0, 1, 13, 0.1) && !fluids.trade(0, 2, 1, 0.1) && !fluids.trade(2, 0, 1, 0.1));
    assert_eq!(fluids, same);
}

/// What a mod's script names for the record of a flow is not emptied first
/// (v1.15.33 `sub_140254750`): the litre of diesel in it counts as moved.
#[test]
fn a_record_that_holds_something_counts_with_what_moves() {
    let flow = |opening: f32, record: Option<&mut Volume>| {
        let (mut island, mut w) = (Volume::empty(8.0), Volume::empty(8.0));
        island.add(WATER, 4.0);
        island.temp = 80.0;
        let mut slot = Slot { granted: 0.5, ..Slot::default() };
        match record {
            Some(record) => to_volume_noted(&mut slot, &mut island, &mut w, 0.0, opening, false, false, 1 << WATER, record),
            None => to_volume_noted_in_itself(&mut slot, &mut island, &mut w, 0.0, opening, true, false, 1 << WATER),
        }
        (slot.flow, island, w)
    };
    let mut record = Volume::empty(8.0);
    let (litres, _, w) = flow(1.0, Some(&mut record));
    assert_eq!((litres, w.temp, record.vol[WATER], record.temp), (5.0, 50.0, 0.5, 80.0));
    let mut record = Volume::empty(8.0);
    record.add(DIESEL, 1.0);
    let (litres, island, w) = flow(1.0, Some(&mut record));
    assert_eq!((record.vol[WATER], record.vol[DIESEL], record.total, record.temp), (0.5, 1.0, 1.5, 80.0));
    assert_eq!((litres, island.vol[WATER], w.vol[WATER]), (15.0, 3.5, 0.5));
    assert_eq!(w.temp, (1.5 * 80.0 + 0.5 * 20.0) / 2.0);
    // Nothing moves: the record stays, and is taken for what did.
    assert_eq!(flow(0.0, Some(&mut record)).0, 15.0);
    // Named for the record of its own flow, a volume holds what came twice.
    let (litres, island, w) = flow(1.0, None);
    assert_eq!((litres, island.vol[WATER], w.vol[WATER], w.total, w.temp), (10.0, 3.5, 1.0, 1.0, 80.0));
}

/// A heater goes by what is in its compartment (`+132`), not by what fits:
/// a room of air comes a 500th of the way to 40 degrees each tick, one of
/// 1000 units of water a 10000th, an empty one not at all (0x140354490).
#[test]
fn a_heater_warms_its_room_by_what_is_in_it() {
    use net::{Compartment, Fluids};
    let warmed = |total: f32, heat: f32| {
        let v = Volume { total, temp: 20.0, ..Volume::empty(1500.0) };
        let mut f = Fluids::default();
        f.compartments.push(Compartment { body: 0, v, around: Blend::COMPARTMENT, centre: [0.0; 3], low: [0; 3], high: [0; 3], walls: [[0; 3]; 2], state: usize::MAX });
        f.heat_compartment(0, heat);
        f.compartments[0].v.temp - 20.0
    };
    for (total, heat, by) in [(25.0, 1.0, 0.04), (50.0, 0.5, 0.02), (1000.0, 1.0, 0.002), (0.0, 1.0, 0.0), (25.0, 0.0, 0.0)] {
        let got = warmed(total, heat);
        assert!((got - by).abs() < 1e-5, "{total} units, {heat}: {got}");
    }
}
