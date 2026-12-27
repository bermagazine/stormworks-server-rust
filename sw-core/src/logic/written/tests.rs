//! A test per class of what [`super::write`] and the arms of
//! `Logic::write_state` it goes with write: each against the places the
//! layout (`crate::state::Layout`) gives the fields by name.

use super::super::{Kind, Logic, COMPOSITE, NUMBER, ON_OFF};
use crate::blueprint::Blueprint;
use crate::chip::Composite;
use crate::definition::{Catalog, ComponentDefinition};
use crate::logic::signal::Signal;
use crate::state::Layout;

const TORQUE: u32 = 2;
const FLUID: u32 = 3;
const ELECTRIC: u32 = 4;
const IN: u32 = 1;
const OUT: u32 = 0;

/// A definition of one voxel with these attributes and nodes (mode,
/// type), each node a cell further up.
fn definition(attributes: &str, nodes: &[(u32, u32)]) -> ComponentDefinition {
    let nodes: String = nodes
        .iter()
        .enumerate()
        .map(|(i, (mode, kind))| format!("<logic_node orientation=\"0\" mode=\"{mode}\" type=\"{kind}\"><position y=\"{i}\"/></logic_node>"))
        .collect();
    let text = format!("<definition {attributes}><logic_nodes>{nodes}</logic_nodes><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>");
    ComponentDefinition::parse(&text).unwrap()
}

/// A vehicle of one body: components by name and what the vehicle says
/// of each, ten cells apart.
fn document(components: &[(&str, &str)]) -> String {
    let mut text = String::from("<vehicle><bodies><body><components>");
    for (i, (name, more)) in components.iter().enumerate() {
        text += &format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\" {more}><vp x=\"{}\"/></o></c>", 10 * i);
    }
    text + "</components></body></bodies></vehicle>"
}

/// The parts of a vehicle, their inputs set by `set`, after a tick: its
/// logic, the layout of its state and the block written.
struct Run {
    logic: Logic,
    layout: Layout,
    block: Vec<u8>,
    places: Vec<(usize, usize)>,
}

impl Run {
    fn new(catalog: &mut Catalog, components: &[(&str, &str)], set: impl FnOnce(&mut Logic)) -> Run {
        let text = document(components);
        let plan = Blueprint::parse(&text).unwrap();
        let layout = Layout::of(&text, &plan, catalog).unwrap();
        let mut logic = Logic::of(&plan, catalog);
        set(&mut logic);
        logic.tick();
        let places: Vec<(usize, usize)> = logic
            .parts()
            .iter()
            .map(|p| layout.part(p.body, p.component).map_or((usize::MAX, 0), |i| (layout.components[i].at, layout.components[i].len)))
            .collect();
        let mut block = layout.block.clone();
        logic.write_state(&places, &mut block);
        Run { logic, layout, block, places }
    }

    /// Where a field of a part is in the block.
    fn at(&self, part: usize, name: &str) -> usize {
        let p = &self.logic.parts()[part];
        let index = self.layout.part(p.body, p.component).unwrap();
        self.layout.field(index, name).unwrap_or_else(|| panic!("no {name}")).0
    }

    fn f32(&self, part: usize, name: &str, more: usize) -> f32 {
        let at = self.at(part, name) + more;
        f32::from_le_bytes(self.block[at..at + 4].try_into().unwrap())
    }

    fn u32(&self, part: usize, name: &str) -> u32 {
        let at = self.at(part, name);
        u32::from_le_bytes(self.block[at..at + 4].try_into().unwrap())
    }

    fn byte(&self, part: usize, name: &str, more: usize) -> u8 {
        self.block[self.at(part, name) + more]
    }

    /// A composite slot's value.
    fn composite(&self, part: usize, name: &str) -> Composite {
        let at = self.at(part, name);
        let mut c = Composite { bools: u32::from_le_bytes(self.block[at + 4..at + 8].try_into().unwrap()), ..Composite::default() };
        for k in 0..32 {
            c.numbers[k] = self.f32(part, name, 8 + 4 * k);
        }
        c
    }
}

fn numbers(logic: &mut Logic, first: u32, values: &[f32]) {
    logic.values_mut().1[first as usize..first as usize + values.len()].copy_from_slice(values);
}

/// The old engine (class 5, `sub_14025F950`): `is_on` and `is_starting`
/// are its on/off input, `startup` 0, `temp` and `throttle` its own.
#[test]
fn an_engine_tells_its_starter_its_throttle_and_its_temperature() {
    let mut catalog = Catalog::empty();
    let nodes = [(IN, NUMBER), (IN, ON_OFF), (OUT, NUMBER), (OUT, NUMBER), (IN, TORQUE), (IN, ELECTRIC)];
    catalog.insert("engine", definition("type=\"5\" mass=\"10\" engine_max_force=\"20000\" electric_magnitude=\"1\"", &nodes));
    let run = Run::new(&mut catalog, &[("engine", "")], |logic| {
        let (axis, starter) = (logic.drive().engines[0].axis, logic.drive().engines[0].starter);
        numbers(logic, axis, &[0.5]);
        logic.values_mut().0[starter as usize] = true;
        logic.drive_mut().engines[0].state.temperature = 31.5;
    });
    let e = &run.logic.drive().engines[0];
    assert_eq!(run.places[0].1, 80);
    assert_eq!((run.byte(0, "is_on", 0), run.byte(0, "is_starting", 0), run.u32(0, "startup")), (1, 1, 0));
    assert_eq!((run.f32(0, "throttle_value", 0), run.f32(0, "throttle", 0), run.f32(0, "input_1_axis", 4)), (e.state.throttle, e.state.throttle, 0.5));
    assert_eq!((run.f32(0, "rps", 0), run.f32(0, "temp", 0), run.byte(0, "fire", 0)), (e.state.rps, e.state.temperature, 0));
    assert!(e.state.temperature != 0.0);
}

/// The document's `temp` is read over the constructor's 20 degrees, and
/// one that has none starts the engine at 0.0 (`sub_140262490` with
/// `sub_140709B70`'s default): what the original's engines of the game's
/// vehicle files hold before their coolant warms them.
#[test]
fn an_engine_starts_at_the_temperature_its_document_gives() {
    let nodes = [(IN, NUMBER), (IN, ON_OFF), (OUT, NUMBER), (OUT, NUMBER), (IN, TORQUE), (IN, ELECTRIC)];
    for (attributes, start) in [("", 0.0f32), ("temp=\"41.5\"", 41.5)] {
        let mut catalog = Catalog::empty();
        catalog.insert("engine", definition("type=\"5\" mass=\"10\" engine_max_force=\"20000\" electric_magnitude=\"1\"", &nodes));
        let text = document(&[("engine", attributes)]);
        let logic = Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog);
        assert_eq!(logic.drive().engines[0].state.temperature, start, "{attributes:?}");
    }
}

/// A water propeller without a pitch input (class 2, flag 2):
/// `input_value` is its first two inputs bounded, `collective` its third;
/// the slots' values; `folded` 0.
#[test]
fn a_water_propeller_tells_its_inputs_and_how_it_turns() {
    let mut catalog = Catalog::empty();
    let nodes = [(IN, NUMBER), (IN, NUMBER), (IN, NUMBER), (IN, TORQUE)];
    catalog.insert("propeller", definition("type=\"2\" mass=\"10\" flags=\"524291\" force_emitter_max_force=\"20000\" force_emitter_rotation_speed=\"3\"", &nodes));
    let run = Run::new(&mut catalog, &[("propeller", "")], |logic| {
        let p = logic.drive().propellers[0].inputs;
        numbers(logic, p, &[2.0, -0.25, 0.5]);
    });
    let p = &run.logic.drive().propellers[0];
    assert!(matches!(run.logic.parts()[0].kind, Kind::Propeller { .. }) && p.pitch.is_none());
    assert_eq!((run.f32(0, "input_value", 0), run.f32(0, "input_value", 4), run.f32(0, "collective", 0)), (1.0, -0.25, 0.5));
    assert_eq!((p.state.collective, run.f32(0, "x_axis_value", 4), run.f32(0, "y_axis_value", 4)), (0.5, 2.0, -0.25));
    assert_eq!((run.byte(0, "folded", 0), run.f32(0, "prop_rot", 0), run.u32(0, "active_rotors")), (0, p.state.prop_rot, u32::MAX));
}

/// An instrument panel (class 38 with four instruments): its composite
/// input and output, where the layout has them.
#[test]
fn an_instrument_panel_tells_its_composites() {
    let mut catalog = Catalog::empty();
    let nodes = [(IN, COMPOSITE), (OUT, COMPOSITE), (IN, ON_OFF)];
    catalog.insert("panel", definition("type=\"38\" mass=\"1\" composite_type=\"2\"", &nodes));
    let run = Run::new(&mut catalog, &[("panel", "")], |logic| {
        let Kind::Panel { input, backlight, .. } = logic.parts()[0].kind else { panic!() };
        let given = Composite { bools: 0b101, numbers: std::array::from_fn(|k| k as f32 * 0.5) };
        logic.composites[input as usize] = given;
        logic.values_mut().0[backlight as usize] = true;
    });
    let Kind::Panel { input, output, .. } = run.logic.parts()[0].kind else { panic!() };
    assert_eq!(run.places[0].1, 338);
    assert_eq!(run.composite(0, "input_value"), run.logic.composites[input as usize]);
    assert_eq!(run.composite(0, "output_value"), run.logic.composites[output as usize]);
    assert_eq!((run.composite(0, "input_value").bools, run.composite(0, "output_value").numbers[3]), (0b101, 1.5));
    assert_eq!(run.byte(0, "input_bool", 4), 1);
}

/// Both halves of a class-7 joint serialize their fluid demand and flow
/// slots (sub_14026C930 and sub_14071A320).
#[test]
fn a_joint_serializes_each_fluid_slot() {
    let mut catalog = Catalog::empty();
    let nodes = [(IN, NUMBER), (IN, ON_OFF), (IN, ON_OFF), (OUT, NUMBER), (IN, FLUID)];
    let mut a = definition("type=\"7\" mass=\"10\"", &nodes);
    a.flags |= crate::joint::FLAG_A;
    a.voxel_location_child = [0, 1, 0];
    let mut b = definition("type=\"7\" mass=\"10\"", &nodes);
    b.flags |= crate::joint::FLAG_B;
    catalog.insert("joint_a", a);
    catalog.insert("joint_b", b);
    let text = String::from("<vehicle><bodies><body><components><c d=\"joint_a\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"0\" y=\"0\" z=\"0\"/></o></c></components></body><body><components><c d=\"joint_b\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"0\" y=\"1\" z=\"0\"/></o></c></components></body></bodies></vehicle>");
    let plan = Blueprint::parse(&text).unwrap();
    let layout = Layout::of(&text, &plan, &mut catalog).unwrap();
    let mut logic = Logic::of(&plan, &mut catalog);
    logic.tick();
    let slots = [logic.drive().fluids.pipes(0, 0)[0], logic.drive().fluids.pipes(1, 0)[0]];
    assert!(slots.iter().all(|slot| *slot != crate::fluid::NONE));
    for (i, slot) in slots.into_iter().enumerate() {
        logic.drive_mut().fluids.slots[slot as usize].request = 1.25 + i as f32;
        logic.drive_mut().fluids.slots[slot as usize].granted = 0.75 + i as f32;
    }
    logic.fit_state(&layout);
    let places: Vec<(usize, usize)> = logic.parts().iter().map(|part| {
        let index = layout.part(part.body, part.component).unwrap();
        (layout.components[index].at, layout.components[index].len)
    }).collect();
    let mut block = layout.block.clone();
    logic.write_state(&places, &mut block);
    for (i, body) in [0usize, 1].into_iter().enumerate() {
        let index = layout.part(body as u32, 0).unwrap();
        let at = layout.field(index, "fluid").unwrap().0;
        let demand = f32::from_le_bytes(block[at + 4..at + 8].try_into().unwrap());
        let flow = f32::from_le_bytes(block[at + 8..at + 12].try_into().unwrap());
        assert_eq!((demand, flow), (1.25 + i as f32, 0.75 + i as f32));
    }
}

/// A rotor (class 2 on air): `folded` and the values of its first two
/// slots, besides what was written before.
#[test]
fn a_rotor_tells_its_slots() {
    let mut catalog = Catalog::empty();
    let nodes = [(IN, NUMBER), (IN, NUMBER), (IN, NUMBER), (IN, TORQUE)];
    catalog.insert("rotor", definition("type=\"2\" mass=\"10\" flags=\"524288\" force_emitter_max_force=\"20000\"", &nodes));
    let run = Run::new(&mut catalog, &[("rotor", "")], |logic| {
        let r = logic.drive().rotors[0].inputs;
        numbers(logic, r, &[0.25, -0.5, 0.75]);
    });
    let r = &run.logic.drive().rotors[0];
    assert!(matches!(run.logic.parts()[0].kind, Kind::Rotor { .. }));
    assert_eq!((run.byte(0, "folded", 0), run.f32(0, "x_axis_value", 4), run.f32(0, "y_axis_value", 4)), (0, 0.25, -0.5));
    assert_eq!((run.f32(0, "collective", 0), run.u32(0, "active_rotors"), run.u32(0, "rotor_repair_ticks")), (r.state.collective, u32::MAX, 0));
}

/// A gyro (class 14, `sub_1402C4A30`): its four inputs and outputs,
/// auto-hover, `axis_value`, `vel_value`, `damage_counter`.
#[test]
fn a_gyro_tells_what_it_took_and_gave() {
    let mut catalog = Catalog::empty();
    let mut nodes = vec![(IN, NUMBER); 4];
    nodes.push((IN, ON_OFF));
    nodes.extend([(OUT, NUMBER); 4]);
    catalog.insert("gyro", definition("type=\"14\" mass=\"1\"", &nodes));
    let run = Run::new(&mut catalog, &[("gyro", "")], |logic| {
        let (inputs, hover) = (logic.drive().gyros[0].inputs, logic.drive().gyros[0].hover);
        numbers(logic, inputs, &[0.1, 0.2, 0.3, 0.4]);
        logic.values_mut().0[hover as usize] = true;
    });
    let g = &run.logic.drive().gyros[0];
    assert_eq!(run.places[0].1, 121);
    let ins = ["input_x_value", "input_y_value", "input_z_value", "input_w_value"].map(|n| run.f32(0, n, 4));
    let outs = ["output_x_value", "output_y_value", "output_z_value", "output_w_value"].map(|n| run.f32(0, n, 4));
    assert_eq!((ins, outs), ([0.1, 0.2, 0.3, 0.4], g.state.outputs));
    assert_eq!(run.byte(0, "input_bool_value", 4), 1);
    let axis = [0, 4, 8, 12].map(|k| run.f32(0, "axis_value", k));
    let vel = [0, 4, 8].map(|k| run.f32(0, "vel_value", k));
    assert_eq!((axis, vel, run.u32(0, "damage_counter")), (g.state.axis_value, g.state.vel_value, g.state.damage_counter));
    assert!(axis != [0.0; 4]);
}

/// A part of a jet (class 34): its slots and its own fields.
#[test]
fn a_jet_part_tells_its_slots_and_its_air() {
    let mut catalog = Catalog::empty();
    let nodes = [(IN, ON_OFF), (IN, NUMBER), (IN, NUMBER), (OUT, NUMBER), (OUT, NUMBER), (OUT, NUMBER), (IN, TORQUE), (IN, FLUID)];
    catalog.insert("jet_compressor", definition("type=\"34\" mass=\"10\" jet_engine_component_type=\"1\"", &nodes));
    let mut run = Run::new(&mut catalog, &[("jet_compressor", "")], |logic| {
        let (value, on) = (logic.drive().jet_parts[0].value, logic.drive().jet_parts[0].on);
        numbers(logic, value, &[0.75, -0.5]);
        logic.values_mut().0[on as usize] = true;
    });
    let j = run.logic.drive().jet_parts[0];
    let fuel = j.fuel as usize;
    run.logic.drive_mut().fluids.slots[fuel].request = 3.25;
    run.logic.drive_mut().fluids.slots[fuel].granted = 2.5;
    run.logic.write_state(&run.places, &mut run.block);
    let part = run.logic.drive().jets[j.chain as usize].parts[j.part as usize];
    assert_eq!(run.places[0].1, 130);
    assert_eq!((run.f32(0, "input_f32", 4), run.f32(0, "input_f32_2", 4), run.byte(0, "input_bool", 4)), (0.75, -0.5, 1));
    assert_eq!((run.f32(0, "input_fluid", 4), run.f32(0, "input_fluid", 8)), (3.25, 2.5));
    assert_eq!(["output_f32_1", "output_f32_2", "output_f32_3"].map(|n| run.f32(0, n, 4)), part.outputs);
    let own = ["air_in", "air_out", "temp_in", "temp_out", "rps", "rps_prev", "prop_rotation"].map(|n| run.f32(0, n, 0));
    assert_eq!(own, [part.air_in, part.air_out, part.temp_in, part.temp_out, part.rps, part.rps_prev, part.prop_rotation]);
    assert_eq!(run.byte(0, "fire", 0), 0);
}

/// A keel keeps its velocity in the final float of the rudder state
/// (sub_1402F2580, keel_vel).
#[test]
fn a_keel_serializes_its_velocity() {
    let mut catalog = Catalog::empty();
    let nodes = [(IN, NUMBER), (IN, ELECTRIC)];
    catalog.insert("keel", definition("type=\"18\" mass=\"10\" rudder_type=\"2\"", &nodes));
    let mut run = Run::new(&mut catalog, &[("keel", "")], |_| {});
    run.logic.drive_mut().rudders[0].state.keel_speed = 7.25;
    run.logic.write_state(&run.places, &mut run.block);
    assert_eq!(run.places[0].1, 40);
    assert_eq!(run.f32(0, "keel_vel", 0), 7.25);
}

/// A solid rocket's nozzle (class 47): its slots, `triggered` once its
/// trigger was on, and its island (`r_island`, `sub_140348640`).
#[test]
fn a_rocket_tells_its_slots_that_it_was_lit_and_its_island() {
    let mut catalog = Catalog::empty();
    let nodes = [(IN, ON_OFF), (OUT, NUMBER), (IN, COMPOSITE), (IN, NUMBER), (IN, NUMBER), (IN, NUMBER)];
    catalog.insert("nozzle", definition("type=\"47\" mass=\"10\" rocket_type=\"0\" door_side_dist=\"2\" door_up_dist=\"3\"", &nodes));
    let run = Run::new(&mut catalog, &[("nozzle", "")], |logic| {
        let r = &logic.drive().rockets[0];
        let (trigger, inputs, composite) = (r.trigger, r.inputs, r.composite);
        logic.values_mut().0[trigger as usize] = true;
        numbers(logic, inputs, &[0.25, 0.5, 0.75]);
        let c = &mut logic.values_mut().2[composite as usize];
        c.bools = 0b101;
        c.numbers[31] = 9.0;
    });
    let r = &run.logic.drive().rockets[0];
    assert_eq!(run.places[0].1, 346);
    assert!(matches!(r.kind, crate::drive::train::RocketKind::Nozzle { state, .. } if state.triggered));
    assert_eq!((run.byte(0, "input_bool", 4), run.byte(0, "triggered", 0), run.f32(0, "output_float_1", 4)), (1, 1, run.logic.number(r.output)));
    assert_eq!(["input_x", "input_z", "throttle"].map(|n| run.f32(0, n, 4)), [0.25, 0.5, 0.75]);
    let c = run.composite(0, "input_composite");
    assert_eq!((c.bools, c.numbers[31]), (0b101, 9.0));
    // The island, where the layout has it.
    let islands: Vec<usize> = run.layout.islands.iter().filter(|i| i.kind == crate::state::Network::Rocket).map(|i| i.at).collect();
    assert_eq!(islands.len(), 1);
    let mut block = run.block.clone();
    run.logic.write_islands(&islands, &mut block);
    let island = run.logic.drive().islands[0];
    let word = |k: usize| u32::from_le_bytes(block[islands[0] + 4 * k..][..4].try_into().unwrap());
    assert_eq!((f32::from_bits(word(0)), word(1), word(2), word(3)), (island.fuel_factor, island.fuel_capacity, island.fuel_count, island.fuel_burned));
    assert_eq!(island.fuel_count, 2 * 3 * 2);
}

/// A tank (class 24, type 8): its two outputs.
#[test]
fn a_tank_tells_its_outputs() {
    let mut catalog = Catalog::empty();
    catalog.insert("tank", definition("type=\"24\" mass=\"1\" water_component_type=\"8\"", &[(OUT, NUMBER), (OUT, NUMBER), (IN, FLUID)]));
    let run = Run::new(&mut catalog, &[("tank", "fluid_type=\"1\"")], |_| {});
    let Kind::Fluid { part } = run.logic.parts()[0].kind else { panic!("a tank") };
    let fluid = &run.logic.drive().fluids.parts[part as usize];
    assert!(matches!(fluid.kind, crate::fluid::net::Kind::Tank { .. }));
    let values = fluid.outputs.map(|slot| run.logic.number(slot));
    assert_eq!(run.places[0].1, 583);
    assert!(values[0] > 0.0);
    assert_eq!((run.f32(0, "output_measure", 4), run.f32(0, "output_measure_2", 4)), (values[0], values[1]));
}

/// The class-24 serializer sends every connected logic slot in the
/// descriptor order (classes.in, class 24), including inputs and both
/// composite directions.
#[test]
fn a_fluid_part_tells_all_of_its_logic_slots() {
    let mut catalog = Catalog::empty();
    let nodes = [
        (OUT, NUMBER), (OUT, NUMBER), (IN, ON_OFF),
        (IN, NUMBER), (IN, NUMBER), (IN, NUMBER),
        (IN, COMPOSITE), (OUT, COMPOSITE), (IN, FLUID),
    ];
    catalog.insert("measure", definition(r#"type="24" mass="1" water_component_type="1""#, &nodes));
    let run = Run::new(&mut catalog, &[("measure", "")], |logic| {
        let Kind::Fluid { part } = logic.parts()[0].kind else { panic!("a fluid part") };
        let slots = logic.drive().fluids.parts[part as usize].state_slots;
        let (_, numbers, composites) = logic.values_mut();
        for (slot, value) in slots[3..6].iter().zip([0.25, -1.5, 2.75]) {
            numbers[*slot as usize] = value;
        }
        composites[slots[6] as usize].bools = 0x123;
        composites[slots[6] as usize].numbers[0] = 7.0;
        composites[slots[7] as usize].bools = 0x45;
        composites[slots[7] as usize].numbers[31] = 9.0;
    });
    assert_eq!(run.places[0].1, 583);
    assert_eq!(["input_pivot", "input_pitch", "input_pitch_2"].map(|name| run.f32(0, name, 4)), [0.25, -1.5, 2.75]);
    let input = run.composite(0, "slot_composite");
    let output = run.composite(0, "slot_composite_out");
    assert_eq!((input.bools, input.numbers[0]), (0x123, 7.0));
    assert_eq!((output.bools, output.numbers[31]), (0x45, 9.0));
}

/// A modular engine's class-52 fluid slots carry the next demand and
/// last grant in the state record, just as class-24 slots do.
#[test]
fn a_modular_part_tells_its_fluid_slot_demand_and_flow() {
    let mut catalog = Catalog::empty();
    catalog.insert("coolant", definition(r#"type="52" engine_module_type="8" mass="1""#, &[(IN, FLUID), (IN, FLUID)]));
    let mut run = Run::new(&mut catalog, &[("coolant", "")], |logic| {
        assert!(matches!(logic.parts()[0].kind, Kind::Module { .. }));
    });
    assert_eq!(run.logic.drive().fluids.slots.len(), 2);
    run.logic.drive_mut().fluids.slots[0].request = 0.125;
    run.logic.drive_mut().fluids.slots[0].granted = -0.25;
    run.logic.drive_mut().fluids.slots[1].request = 0.5;
    run.logic.drive_mut().fluids.slots[1].granted = -1.0;
    let mut block = run.layout.block.clone();
    run.logic.write_state(&run.places, &mut block);
    for (name, demand, flow) in [("slot_fluid_0", 0.125, -0.25), ("slot_fluid_1", 0.5, -1.0)] {
        let at = run.at(0, name);
        assert_eq!(f32::from_le_bytes(block[at + 4..at + 8].try_into().unwrap()), demand);
        assert_eq!(f32::from_le_bytes(block[at + 8..at + 12].try_into().unwrap()), flow);
    }
}

/// Class 52's `fire` is the persistent component flag at +1701, not
/// whether its cylinder burnt mixture in this tick (`sub_14035DED0`).
#[test]
fn modular_fire_state_is_independent_of_cylinder_combustion() {
    let mut catalog = Catalog::empty();
    catalog.insert("cylinder", definition(r#"type="52" engine_module_type="1" mass="1""#, &[]));
    let mut run = Run::new(&mut catalog, &[("cylinder", "")], |_| {});
    run.logic.drive_mut().modular.modules[0].fired = true;
    let mut block = run.layout.block.clone();
    run.logic.write_state(&run.places, &mut block);
    assert_eq!(block[run.at(0, "fire")], 0);
    // The setter changes the component flag immediately, before step B
    // copies it into Module. The state must show both ignition and repair.
    run.logic.damage_mut().set(0, 0, 2);
    run.logic.damage_mut().set_flag(0, 0, 1, true);
    run.logic.write_state(&run.places, &mut block);
    assert_eq!(block[run.at(0, "fire")], 1);
    run.logic.damage_mut().set(0, 0, 0);
    run.logic.write_state(&run.places, &mut block);
    assert_eq!(block[run.at(0, "fire")], 0);
}

/// The class-25 pump's on/off logic input, power slot and is_on flag
/// occupy different fields in the original 50-byte record.
#[test]
fn a_pump_tells_its_on_off_input() {
    let mut catalog = Catalog::empty();
    catalog.insert("pump", definition(r#"type="25" mass="1" pump_pressure="10""#, &[(IN, ON_OFF), (IN, FLUID), (OUT, FLUID)]));
    let run = Run::new(&mut catalog, &[("pump", "")], |logic| {
        let Kind::Fluid { part } = logic.parts()[0].kind else { panic!("a pump") };
        let slot = logic.drive().fluids.parts[part as usize].state_slots[0];
        logic.values_mut().0[slot as usize] = true;
    });
    assert_eq!(run.places[0].1, 50);
    assert_eq!(run.byte(0, "input_on_off", 4), 1);
}

/// The signal parts: camera, monitor, radio, flare launcher, advanced
/// radar, scope.
#[test]
fn the_signal_parts_tell_their_slots_and_what_they_keep() {
    let mut catalog = Catalog::empty();
    let mut camera = vec![(IN, ON_OFF); 4];
    camera.extend([(IN, NUMBER); 4]);
    camera.extend([(IN, COMPOSITE), (OUT, NUMBER), (OUT, COMPOSITE)]);
    // A gimbal camera (0x100) that pivots (0x40000).
    catalog.insert("camera", definition("type=\"42\" mass=\"1\" flags=\"262400\"", &camera));
    catalog.insert("monitor", definition("type=\"43\" mass=\"1\"", &[(OUT, COMPOSITE), (IN, ON_OFF)]));
    // A radio that sends (0x2000000) and receives (0x1000000).
    let radio = [(IN, COMPOSITE), (OUT, COMPOSITE), (IN, NUMBER), (IN, NUMBER), (IN, NUMBER), (OUT, NUMBER), (IN, ON_OFF)];
    catalog.insert("radio", definition("type=\"45\" mass=\"1\" flags=\"50331648\" rx_range=\"1000\"", &radio));
    catalog.insert("flare", definition("type=\"49\" mass=\"1\"", &[(IN, ON_OFF), (OUT, ON_OFF)]));
    let radar = [(IN, ON_OFF), (OUT, COMPOSITE), (OUT, COMPOSITE), (OUT, NUMBER), (IN, COMPOSITE), (IN, NUMBER)];
    catalog.insert("radar", definition("type=\"56\" mass=\"1\" radar_range=\"60000\" radar_speed=\"0.04\"", &radar));
    catalog.insert("scope", definition("type=\"64\" mass=\"1\"", &[(OUT, ON_OFF)]));
    let parts = [("camera", ""), ("monitor", ""), ("radio", ""), ("flare", ""), ("radar", ""), ("scope", "")];
    let run = Run::new(&mut catalog, &parts, |logic| {
        // The signal parts work only with electricity (`sub_140275100`,
        // `sub_140278DB0`, `sub_140346850`, `sub_1402CCBE0`): the game's
        // `infinite_batteries` gives it to a vehicle without a battery.
        logic.set_infinite_batteries(true);
        let signals = logic.signals.clone();
        for signal in signals {
            match signal {
                Signal::Camera(c) => {
                    logic.values_mut().0[(c.bools + 2) as usize] = true;
                    numbers(logic, c.numbers, &[0.5, 0.25, -0.5, 7.0]);
                    logic.values_mut().2[(c.out - 1) as usize].numbers[..2].copy_from_slice(&[3.0, -0.5]);
                }
                Signal::Monitor(m) => logic.values_mut().0[m.power as usize] = true,
                Signal::Radio(r) => numbers(logic, r.numbers[0], &[12.0, 34.0, 0.5]),
                Signal::Flare { input, .. } => logic.values_mut().0[input as usize] = true,
                Signal::Radar(r) => {
                    logic.values_mut().0[r.active as usize] = true;
                    numbers(logic, r.rotation + 1, &[5.0]);
                    logic.values_mut().2[r.gimbal as usize].numbers[0] = 0.125;
                }
                _ => {}
            }
        }
    });
    assert_eq!(run.places.iter().map(|p| p.1).collect::<Vec<_>>(), [372, 165, 52, 15, 462, 29]);
    let signal = |part: usize| match run.logic.parts()[part].kind {
        Kind::Signal { signal } => run.logic.signals[signal as usize],
        _ => panic!("a signal part"),
    };
    // The camera: its inputs, its gimbal's yaw and pitch, where it pivots,
    // its outputs.
    let Signal::Camera(c) = signal(0) else { panic!("a camera") };
    assert_eq!(["ir", "laser", "stabilized", "tracking"].map(|n| run.byte(0, n, 4)), [0, 0, 1, 0]);
    assert_eq!(["fov", "rot_y", "rot_x", "wavelength"].map(|n| run.f32(0, n, 4)), [0.5, 0.25, -0.5, 7.0]);
    assert_eq!((run.f32(0, "rot_y_internal", 0), run.f32(0, "rot_x_internal", 0)), (c.yaw, c.pitch));
    assert!(c.yaw != 0.0 && c.pitch != 0.0 && c.pivots);
    assert_eq!((run.f32(0, "pivot", 0), run.f32(0, "pivot", 4)), (1.0, -0.5));
    assert_eq!(run.composite(0, "composite_in").numbers[0], 3.0);
    assert_eq!((run.composite(0, "composite_out"), run.f32(0, "dist", 4)), (*run.logic.composite(c.out), run.logic.number(c.distance)));
    // The monitor: on, and its touch composite.
    let Signal::Monitor(m) = signal(1) else { panic!("a monitor") };
    assert_eq!((run.byte(1, "active", 4), run.composite(1, "composite")), (1, *run.logic.composite(m.touch)));
    assert!(run.composite(1, "composite").numbers[0] > 0.0);
    // The radio: a sender's `input_channel` is its second number input,
    // `output_channel` its first.
    let Signal::Radio(r) = signal(2) else { panic!("a radio") };
    assert_eq!((run.f32(2, "input_channel", 4), run.f32(2, "output_channel", 4)), (34.0, 12.0));
    assert_eq!((run.f32(2, "signal_strength", 4), run.f32(2, "pitch", 0), run.f32(2, "yaw", 0)), (r.strength, r.pitch, r.yaw));
    // The flare launcher: launched.
    assert_eq!((run.byte(3, "input_bool", 4), run.byte(3, "is_launched", 0)), (1, 1));
    // The radar: its counters and slots.
    let Signal::Radar(d) = signal(4) else { panic!("a radar") };
    let kept = (run.u32(4, "m_interval_counter"), run.f32(4, "m_sweep_angle", 0), run.byte(4, "m_sweeping_clockwise", 0), run.u32(4, "m_sweep_mode"));
    assert_eq!(kept, (d.counter, d.angle, u8::from(d.clockwise), 1));
    assert_eq!((run.byte(4, "input_on_off", 4), run.f32(4, "input_float", 4), run.f32(4, "input_float_2", 4)), (1, run.logic.number(d.rotation), 5.0));
    assert_eq!(run.composite(4, "input_composite").numbers[0], 0.125);
    assert_eq!((run.composite(4, "output_composite"), run.composite(4, "output_composite_2")), (*run.logic.composite(d.data), *run.logic.composite(d.missile)));
    // The scope: nobody looks through it.
    assert_eq!(run.byte(5, "is_occupied", 4), 0);
}

/// Every vehicle of the game's `rom` (`SW_GAME_ROM`): each part of these
/// classes has the length its writer goes by, so that none is skipped,
/// and writing after half a second of ticks stays within it. Prints how
/// many of each there were. Without the variable nothing is checked.
#[test]
fn the_games_parts_have_the_lengths_written() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
        return;
    };
    let rom = std::path::Path::new(&rom);
    let mut catalog = Catalog::new(rom.join("data/definitions"));
    fn documents(folder: &std::path::Path, found: &mut Vec<std::path::PathBuf>) {
        for entry in std::fs::read_dir(folder).into_iter().flatten().flatten() {
            let path = entry.path();
            if path.is_dir() {
                if !path.ends_with("definitions") {
                    documents(&path, found);
                }
            } else if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("xml")) {
                found.push(path);
            }
        }
    }
    let mut files = Vec::new();
    documents(&rom.join("data"), &mut files);
    files.sort();
    let mut seen: std::collections::BTreeMap<&str, usize> = Default::default();
    let mut wrong = Vec::new();
    for file in &files {
        let text = String::from_utf8_lossy(&std::fs::read(file).unwrap()).into_owned();
        if !text.contains("<vehicle") {
            continue;
        }
        let Ok(plan) = Blueprint::parse(&text) else { continue };
        let Ok(layout) = Layout::of(&text, &plan, &mut catalog) else { continue };
        let mut logic = Logic::of(&plan, &mut catalog);
        let places: Vec<(usize, usize)> = logic
            .parts()
            .iter()
            .map(|p| layout.part(p.body, p.component).map_or((usize::MAX, 0), |i| (layout.components[i].at, layout.components[i].len)))
            .collect();
        for (part, &(_, len)) in logic.parts().iter().zip(&places) {
            let wanted = match part.kind {
                Kind::Engine { .. } => ("engine", 80),
                Kind::Rotor { .. } => ("rotor", 101),
                Kind::Propeller { .. } => ("propeller", 101),
                Kind::Gyro { .. } => ("gyro", 121),
                Kind::Jet { .. } => ("jet", 130),
                Kind::Rocket { .. } => ("rocket", 346),
                Kind::Tank { .. } => ("tank", 583),
                Kind::Fluid { .. } if len == 583 => ("tank", 583),
                Kind::Signal { signal } => match logic.signals[signal as usize] {
                    Signal::Camera(_) => ("camera", 372),
                    Signal::Monitor(_) => ("monitor", 165),
                    Signal::Radio(_) => ("radio", 52),
                    Signal::Flare { .. } => ("flare", 15),
                    Signal::Radar(_) => ("radar", 462),
                    Signal::Scope { .. } => ("scope", 29),
                    Signal::Tool => continue,
                },
                _ => continue,
            };
            *seen.entry(wanted.0).or_default() += 1;
            if len != wanted.1 {
                wrong.push(format!("{}: a {} of {len} bytes", file.display(), wanted.0));
            }
        }
        let mut block = layout.block.clone();
        for _ in 0..30 {
            logic.tick();
            logic.write_state(&places, &mut block);
        }
        // The solid rockets' islands: as many in the layout as in the
        // logic, with the same fuel.
        let rockets: Vec<usize> = layout.islands.iter().filter(|i| i.kind == crate::state::Network::Rocket).map(|i| i.at).collect();
        *seen.entry("rocket island").or_default() += rockets.len();
        let counts: Vec<u32> = rockets.iter().map(|at| u32::from_le_bytes(layout.block[at + 8..at + 12].try_into().unwrap())).collect();
        let theirs: Vec<u32> = logic.drive().islands.iter().map(|i| i.fuel_count).collect();
        if counts != theirs {
            wrong.push(format!("{}: rocket islands of fuel {counts:?} laid out, {theirs:?} in the logic", file.display()));
        }
    }
    eprintln!("vehicle parts written by class, in the game's vehicles: {seen:?}");
    assert!(wrong.is_empty(), "{wrong:#?}");
}
