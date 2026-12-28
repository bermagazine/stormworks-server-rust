//! What damage does to each class of part, asked of a whole vehicle: one
//! component of the class, damaged through [`Logic::damage_mut`] as the
//! events do.

use crate::blueprint::Blueprint;
use crate::definition::{Catalog, ComponentDefinition, Surface, Voxel, Wheel};
use crate::drive::{BodyFrame, Nowhere};
use crate::logic::{moving::Which, signal::Signal, Kind, Logic};
use crate::state::Layout;

/// A vehicle of one body with these, one cell each with a square on each
/// of its faces, three cells apart along x, and infinite batteries.
fn vehicle(definitions: Vec<ComponentDefinition>) -> Logic {
    let mut catalog = Catalog::empty();
    let mut components = String::new();
    for (i, definition) in definitions.into_iter().enumerate() {
        let voxels = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        let (surfaces, buoyancy) = (Surface::squares([0; 3]), Surface::squares([0; 3]));
        catalog.insert(&format!("part_{i}"), ComponentDefinition { mass: 1.0, voxels, surfaces, buoyancy, ..definition });
        components += &format!("<c d=\"part_{i}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{}\"/></o></c>", 3 * i);
    }
    let text = format!("<vehicle><bodies><body><components>{components}</components></body></bodies></vehicle>");
    let plan = Blueprint::parse(&text).unwrap();
    let mut logic = Logic::of(&plan, &mut catalog);
    if let Ok(layout) = Layout::of(&text, &plan, &mut catalog) {
        logic.fit_state(&layout);
    }
    logic.set_infinite_batteries(true);
    logic
}

/// A definition of the class.
fn of(class: u32) -> ComponentDefinition {
    ComponentDefinition { class, ..Default::default() }
}

/// Damages the vehicle's component and ticks.
fn hit(logic: &mut Logic, component: u32, damage: u32) {
    logic.damage_mut().set(0, component, damage);
    logic.tick();
}

/// `sub_1402C34C0`: a damaged button takes no press, a push button lets
/// go, a toggle keeps what it was; a crank stays as it is
/// (`sub_140362690`); a manual pump lets go and takes no press
/// (`sub_14035F1C0`), a manual valve turns as ever.
#[test]
fn a_damaged_button_crank_or_pump_takes_no_press() {
    let button = |button_type| ComponentDefinition { button_type, ..of(crate::logic::CLASS_BUTTON) };
    let mut crank = of(crate::drive::attributes::CLASS_TORQUE);
    crank.drive.torque_component_type = 3;
    let fluid = |water_component_type| ComponentDefinition { water_component_type, ..of(crate::fluid::net::CLASS_FLUID) };
    let mut logic = vehicle(vec![button(0), button(1), crank, fluid(22), fluid(21)]);
    let on = |logic: &Logic, part: usize| match logic.parts()[part].kind {
        Kind::Button(b) => b.button_is_on,
        _ => panic!(),
    };
    let turned = |logic: &Logic, component: u32| {
        let part = logic.drive.fluids.parts.iter().find(|p| p.component == component).unwrap();
        match part.kind {
            crate::fluid::net::Kind::ManualPump { pressed, .. } | crate::fluid::net::Kind::Valve { pressed, .. } => pressed,
            _ => panic!(),
        }
    };
    let press = |logic: &mut Logic, component: i32, down: bool| {
        logic.press([3 * component, 0, 0], [0.0; 3], down, false);
        logic.tick();
    };
    press(&mut logic, 0, true);
    press(&mut logic, 1, true);
    press(&mut logic, 1, false);
    press(&mut logic, 2, true);
    press(&mut logic, 3, true);
    assert!(on(&logic, 0) && on(&logic, 1) && logic.drive.gears[0].crank.pressed && turned(&logic, 3));
    for component in 0..5 {
        logic.damage_mut().set(0, component, 1);
    }
    logic.tick();
    assert!(!on(&logic, 0), "a push button lets go");
    assert!(on(&logic, 1), "a toggle stays");
    press(&mut logic, 1, true);
    press(&mut logic, 1, false);
    press(&mut logic, 2, false);
    assert!(on(&logic, 1) && logic.drive.gears[0].crank.pressed && !turned(&logic, 3));
    for pressed in [3, 4] {
        logic.press([3 * pressed, 0, 0], [0.0; 3], true, false);
    }
    assert!(!turned(&logic, 3) && turned(&logic, 4));
    // Repaired, they work again.
    for component in 0..5 {
        logic.damage_mut().set(0, component, 0);
    }
    logic.tick();
    press(&mut logic, 1, true);
    press(&mut logic, 2, false);
    press(&mut logic, 3, true);
    assert!(!on(&logic, 1) && !logic.drive.gears[0].crank.pressed && turned(&logic, 3));
}

/// A lamp with damage 1 flickers by its cell's phase and its counter goes
/// into the state; with more it is dark - an indicator then is not
/// (`sub_14034CA80`), but its dials stand.
#[test]
fn a_damaged_lamp_flickers_and_then_goes_dark() {
    use crate::logic::parts::CLASS_LIGHT_DYNAMIC;
    let mut logic = vehicle(vec![of(crate::logic::CLASS_LIGHT), of(CLASS_LIGHT_DYNAMIC), of(crate::logic::CLASS_INDICATOR)]);
    let lit = |logic: &Logic| {
        [0, 1, 2].map(|part: usize| match &logic.parts()[part].kind {
            Kind::Light { light_is_on, .. } => *light_is_on,
            Kind::LightDynamic(l) => l.light_is_on,
            Kind::Indicator { value_bool, .. } => *value_bool,
            _ => panic!(),
        })
    };
    logic.bools.fill(true);
    logic.numbers.fill(0.5);
    logic.tick();
    assert_eq!(lit(&logic), [true; 3]);
    let places = [(0, 166), (166, 178), (344, 58)];
    let counters = |logic: &Logic| {
        let mut block = vec![0u8; 402];
        logic.write_state(&places, &mut block);
        [162, 328, 398].map(|at| u32::from_le_bytes(block[at..at + 4].try_into().unwrap()))
    };
    assert_eq!(counters(&logic), [0; 3]);
    for component in 0..3 {
        logic.damage_mut().set(0, component, 1);
    }
    let phases = [0, 3, 6].map(|x| crate::logic::gate::flicker_phase([x, 0, 0]));
    let mut seen = [0u32; 3];
    logic.numbers.fill(0.25);
    for tick in 1..=200u32 {
        logic.tick();
        let now = lit(&logic);
        for i in 0..3 {
            let phase = phases[i];
            let cycle = phase + 5 * (phase % 5 + 2) + 1;
            let count = (tick - 1) % cycle + 1;
            assert_eq!(now[i], count <= phase + 5, "lamp {i}, tick {tick}");
            seen[i] += u32::from(now[i]);
        }
    }
    assert!(seen.iter().all(|&n| n > 0 && n < 200), "{seen:?}");
    assert!(counters(&logic).iter().any(|&c| c != 0));
    let Kind::Indicator { value_f32, .. } = logic.parts()[2].kind else { panic!() };
    assert_eq!(value_f32, 0.5, "its dial stands");
    for component in 0..3 {
        logic.damage_mut().set(0, component, 2);
    }
    logic.tick();
    assert_eq!(lit(&logic), [false, false, true]);
    for component in 0..3 {
        logic.damage_mut().set(0, component, 0);
    }
    logic.tick();
    assert_eq!(lit(&logic), [true; 3]);
}

/// An instrument panel (`sub_140307230`) and a sign (`sub_140366310`) are
/// dark; a panel's composite does not pass.
#[test]
fn a_damaged_panel_and_sign_are_dark() {
    let mut logic = vehicle(vec![ComponentDefinition { composite_type: 2, ..of(crate::logic::CLASS_PANEL) }, of(crate::logic::misc::CLASS_SIGN)]);
    logic.bools.fill(true);
    let lit = |logic: &Logic| {
        let Kind::Panel { light_is_on, .. } = logic.parts()[0].kind else { panic!() };
        let crate::logic::misc::Work::Sign { value_bool } = logic.misc().list[0].work else { panic!() };
        (light_is_on, value_bool)
    };
    logic.tick();
    assert_eq!(lit(&logic), (true, true));
    hit(&mut logic, 0, 1);
    hit(&mut logic, 1, 1);
    assert_eq!(lit(&logic), (false, false));
    hit(&mut logic, 0, 0);
    hit(&mut logic, 1, 0);
    assert_eq!(lit(&logic), (true, true));
}

/// A hatch is driven open (`sub_14033E940`), a door moved by hand is not
/// locked (`sub_140343930`), a class-4 wheel does not brake and holds its
/// steering; a vehicle at rest ticks for it.
#[test]
fn damage_reaches_doors_wheels_and_joints_at_rest() {
    let mut hatch = of(crate::door::CLASS_DOOR);
    hatch.moving.size = [0.5, 2.9, 2.9];
    (hatch.moving.lower, hatch.moving.upper) = (-2.0, 0.9);
    let sliding = ComponentDefinition { class: crate::door::CLASS_MANUAL_SLIDING, ..hatch.clone() };
    let wheel = || ComponentDefinition { wheel: Some(Wheel { radius: 0.5, width: 0.5, centre: [0.0, 0.45, 0.0] }), ..of(crate::drive::disc::CLASS_WHEEL) };
    let mut logic = vehicle(vec![hatch, sliding, wheel()]);
    let place = |logic: &Logic, component: u32| logic.parts().iter().find(|p| p.component == component).map(|p| p.kind.clone()).unwrap();
    let (Kind::Moving(Which::Door(0)), Kind::Moving(Which::Door(1)), Kind::Moving(Which::Disc(0))) = (place(&logic, 0), place(&logic, 1), place(&logic, 2)) else { panic!() };
    let lock = logic.moving().doors[1].input as usize;
    let brake = logic.moving().discs[0].brake as usize;
    logic.bools[lock] = true;
    logic.bools[brake] = true;
    for _ in 0..3 {
        logic.tick();
    }
    assert_eq!((logic.moving().doors[0].state.command.target, logic.moving().doors[0].state.is_on), (-1.0, false));
    assert!(logic.moving().doors[1].state.is_on && logic.moving().discs[0].state.is_on);
    for component in 0..3 {
        logic.damage_mut().set(0, component, 1);
    }
    logic.tick();
    assert_eq!((logic.moving().doors[0].state.command.target, logic.moving().doors[0].state.is_on), (1.0, true));
    assert!(!logic.moving().doors[1].state.is_on && !logic.moving().discs[0].state.is_on);
    for component in 0..3 {
        logic.damage_mut().set(0, component, 0);
    }
    logic.tick();
    assert_eq!(logic.moving().doors[0].state.command.target, -1.0);
    assert!(logic.moving().doors[1].state.is_on && logic.moving().discs[0].state.is_on);

    // The doors wait for their leaves here; a wheel alone rests, until it
    // is damaged.
    let mut logic = vehicle(vec![wheel()]);
    for _ in 0..3 {
        logic.tick();
    }
    assert!(!logic.drive_due(false));
    logic.damage_mut().set(0, 0, 1);
    assert!(logic.drive_due(false), "a vehicle at rest ticks when it is damaged");
}

/// A hinge of two bodies: its half is handed its damage and gives way.
#[test]
fn a_damaged_joint_goes_limp() {
    let mut catalog = Catalog::empty();
    let cell = || vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
    let half = |flags, child| ComponentDefinition { class: 7, flags, mass: 1.0, voxels: cell(), voxel_location_child: child, ..Default::default() };
    catalog.insert("hinge_a", half(0x40, [0, 1, 0]));
    catalog.insert("hinge_b", half(0x80, [0; 3]));
    let plan = Blueprint::parse(
        "<vehicle><bodies><body><components><c d=\"hinge_a\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body>\
         <body><components><c d=\"hinge_b\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"1\"/></o></c></components></body></bodies></vehicle>",
    )
    .unwrap();
    let mut logic = Logic::of(&plan, &mut catalog);
    logic.set_infinite_batteries(true);
    assert_eq!(logic.drive.joints.len(), 1);
    logic.tick();
    assert_eq!(logic.drive.joints[0].state.damage, 0);
    logic.damage_mut().set(0, 0, 3);
    logic.tick();
    assert_eq!(logic.drive.joints[0].state.damage, 3);
    logic.damage_mut().set(0, 0, 0);
    logic.tick();
    assert_eq!(logic.drive.joints[0].state.damage, 0);
}

/// A radar is switched off (`sub_140320DF0`), a camera's composite is
/// cleared (`sub_1402C99E0`), a radio goes on with the last power it had
/// (`sub_14039A8A0`).
#[test]
fn a_damaged_radar_camera_and_radio() {
    use crate::logic::signal::{CLASS_CAMERA, CLASS_RADAR, CLASS_RADIO};
    let mut sweeping = of(CLASS_RADAR);
    (sweeping.radar_range, sweeping.signal.radar_speed) = (1000.0, 0.1);
    let mut logic = vehicle(vec![sweeping, of(CLASS_CAMERA), of(CLASS_RADIO)]);
    logic.bools.fill(true);
    let radar = |logic: &Logic| match logic.signals()[0] {
        Signal::Radar(r) => r,
        _ => panic!(),
    };
    let camera = |logic: &Logic| match logic.signals()[1] {
        Signal::Camera(c) => logic.composites[c.out as usize],
        _ => panic!(),
    };
    let radio = |logic: &Logic| match logic.signals()[2] {
        Signal::Radio(r) => r.power,
        _ => panic!(),
    };
    let frame = BodyFrame::new([0.0, 100.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0);
    let look = |logic: &mut Logic| logic.tick_in(Some((&frame, &Nowhere)), true);
    look(&mut logic);
    let angle = radar(&logic).angle;
    look(&mut logic);
    assert!(radar(&logic).angle != angle, "it turns");
    let angle = radar(&logic).angle;
    assert_eq!(radio(&logic), 1.0);
    let Signal::Camera(c) = logic.signals()[1] else { panic!() };
    logic.composites[c.out as usize].numbers[5] = 4.0;
    for component in 0..3 {
        logic.damage_mut().set(0, component, 1);
    }
    look(&mut logic);
    logic.set_infinite_batteries(false);
    look(&mut logic);
    assert_eq!(radar(&logic).angle, angle, "it stands");
    assert_eq!(camera(&logic), Default::default());
    assert_eq!(radio(&logic), 1.0, "it keeps the power it had");
    hit(&mut logic, 2, 0);
    assert_eq!(radio(&logic), 0.0, "whole again, it reads that it has none");
}

/// A holder charges and fills nothing (`sub_1402FDDB0`).
#[test]
fn a_damaged_holder_is_told() {
    let mut logic = vehicle(vec![of(crate::state::CLASS_HOLDER)]);
    let damaged = |logic: &Logic| matches!(logic.parts()[0].kind, Kind::Holder { damaged: true, .. });
    logic.tick();
    assert!(!damaged(&logic));
    hit(&mut logic, 0, 1);
    assert!(damaged(&logic));
    hit(&mut logic, 0, 0);
    assert!(!damaged(&logic));
}

/// A damaged parachute closes, whatever its input (`sub_1402ABEE0`), and a
/// damaged reaction wheel pushes nothing (`sub_140319A20`).
#[test]
fn a_damaged_parachute_closes_and_a_reaction_wheel_rests() {
    let mut wheel = of(crate::logic::parts::CLASS_STABILIZER);
    wheel.drive.force_emitter_max_force = 10.0;
    let mut logic = vehicle(vec![of(crate::logic::parts::CLASS_PARACHUTE), wheel]);
    logic.drive.rules.space_dlc = true;
    logic.bools.fill(true);
    logic.numbers.fill(1.0);
    let frame = BodyFrame::new([0.0, 100.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0, -30.0, 0.0], [0.0; 3], 1000.0);
    let tick = |logic: &mut Logic| {
        logic.tick_in(Some((&frame, &Nowhere)), true);
        (logic.drive.parachutes[0].state.is_open, logic.drive.pushes().len())
    };
    let (open, pushes) = (0..3).map(|_| tick(&mut logic)).last().unwrap();
    assert!(open && pushes >= 3, "{pushes}");
    logic.damage_mut().set(0, 0, 1);
    logic.damage_mut().set(0, 1, 1);
    let (open, pushes) = tick(&mut logic);
    assert!(!open && pushes <= 1, "{pushes}");
}

/// A rope hook wishes to let go once for each hit that does not mend it
/// (`sub_14031CFF0`, `sub_1402C8E10`).
#[test]
fn a_damaged_hook_lets_go_once() {
    let mut logic = vehicle(vec![of(crate::logic::hook::CLASS_ROPE_HOOK)]);
    logic.tick();
    assert!(!logic.hooks[0].detach);
    hit(&mut logic, 0, 2);
    assert!(std::mem::take(&mut logic.hooks[0].detach), "damaged, it lets go");
    logic.tick();
    logic.tick();
    assert!(!logic.hooks[0].detach, "and may be tied again");
    hit(&mut logic, 0, 2);
    assert!(std::mem::take(&mut logic.hooks[0].detach), "a hit at the same damage does it again");
    hit(&mut logic, 0, 1);
    assert!(!logic.hooks[0].detach, "a repair does not");
}

/// The engines, a cylinder, a battery and a reactor's part catch fire when
/// they are first damaged, a firebox when it is hot and damaged; no motor,
/// no part of an invulnerable vehicle and none without `vehicle_damage`.
#[test]
fn what_breaks_catches_fire() {
    use crate::drive::attributes::{CLASS_ELECTRIC, CLASS_ENGINE};
    let electric = |electric_type| {
        let mut d = of(CLASS_ELECTRIC);
        d.drive.electric_type = electric_type;
        d.drive.electric_charge_capacity = 100.0;
        d
    };
    let parts = || {
        vec![
            of(CLASS_ENGINE),
            ComponentDefinition { engine_module_type: 1, ..of(crate::drive::modular::CLASS_MODULAR) },
            electric(2),
            of(crate::nuclear::CLASS_NUCLEAR),
            ComponentDefinition { steam_component_type: crate::steam::FIREBOX, ..of(crate::steam::CLASS_STEAM) },
            electric(0),
            of(0),
        ]
    };
    let lit = |logic: &Logic| {
        let mut on: Vec<u32> = logic.fires.about_to_burn().iter().map(|&(_, c)| c).collect();
        on.sort_unstable();
        on
    };
    let damage_all = |logic: &mut Logic, damage: u32| {
        for component in 0..7 {
            logic.damage_mut().set(0, component, damage);
        }
        logic.tick();
    };
    let mut logic = vehicle(parts());
    logic.tick();
    assert_eq!(lit(&logic), []);
    // The firebox is cold: not it.
    damage_all(&mut logic, 1);
    assert_eq!(lit(&logic), [0, 1, 2, 3]);
    assert!(logic.fires().any());
    logic.spare_from_fire();
    // Damaged more, only a hot firebox does, each time.
    logic.steam.parts[0].temperature = 200.0;
    damage_all(&mut logic, 2);
    assert_eq!(lit(&logic), [4]);
    logic.spare_from_fire();
    logic.steam.parts[0].temperature = 200.0;
    logic.damage_mut().set(0, 4, 2);
    logic.tick();
    assert_eq!(lit(&logic), [4], "its setter was called, its damage the same");
    logic.spare_from_fire();
    logic.tick();
    assert_eq!(lit(&logic), []);
    // Mended and broken again.
    damage_all(&mut logic, 0);
    damage_all(&mut logic, 1);
    assert_eq!(lit(&logic), [0, 1, 2, 3, 4]);

    // The next tick of the fires sets them alight, or does not.
    let frame = [BodyFrame::new([0.0, 100.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0)];
    let burns = |vehicle_damage: bool, invulnerable: bool| {
        let mut logic = vehicle(parts());
        damage_all(&mut logic, 1);
        if invulnerable {
            logic.spare_from_fire();
        }
        logic.fire_tick(&frame, &[[0.0; 3]], vehicle_damage, &mut |_, _| Box::new(crate::fire::Flat(f32::MIN)));
        assert_eq!(lit(&logic), []);
        [0, 1, 2, 5].map(|c| logic.fire_near(0, [0.75 * c as f32, 0.0, 0.0]))
    };
    assert_eq!(burns(true, false), [true, true, true, false]);
    assert_eq!(burns(false, false), [false; 4]);
    assert_eq!(burns(true, true), [false; 4]);
}

/// An engine whose coolant boils - over 210 degrees, a fifth of it not
/// water - catches fire once until it has cooled (`sub_1402B5BF0`).
#[test]
fn an_engine_that_boils_over_catches_fire_once() {
    let mut logic = vehicle(vec![of(crate::drive::attributes::CLASS_ENGINE)]);
    let mut oil = crate::fluid::Volume::empty(10.0);
    oil.vol[1] = 5.0;
    oil.total = 10.0;
    let heat = |logic: &mut Logic, temp: f32| {
        logic.drive.engines[0].state.coolant = crate::fluid::Volume { temp, ..oil };
        logic.spare_from_fire();
        logic.drive.engines[0].state.temperature = temp;
        logic.bools.fill(true);
        logic.tick();
        logic.fires.about_to_burn().len()
    };
    assert_eq!(heat(&mut logic, 150.0), 0);
    assert_eq!(heat(&mut logic, 400.0), 1);
    assert_eq!(heat(&mut logic, 400.0), 0);
    assert_eq!(heat(&mut logic, 100.0), 0);
    assert_eq!(heat(&mut logic, 400.0), 1);
}

/// A steam part and a reactor's part are handed their damage, and what a
/// fuel rod's own heat does to it goes back to the vehicle.
#[test]
fn damage_goes_to_steam_and_nuclear_parts_and_comes_back_from_the_rods() {
    let rod = ComponentDefinition { nuclear_component_type: 1, ..of(crate::nuclear::CLASS_NUCLEAR) };
    let mut logic = vehicle(vec![of(crate::steam::CLASS_STEAM), rod]);
    hit(&mut logic, 0, 7);
    hit(&mut logic, 1, 9);
    assert_eq!((logic.steam.parts[0].damage, logic.nuclear.parts[0].damage), (7, 9));
    assert!(!logic.nuclear.struck, "nothing to take back");
    logic.nuclear.parts[0].temp = 2000.0;
    logic.tick();
    assert_eq!(logic.damage().value(0, 1), 10);
    // Repaired and damaged again between two ticks, it is marked anew.
    logic.spare_from_fire();
    logic.nuclear.parts[0].temp = 0.0;
    logic.damage_mut().set(0, 1, 0);
    hit(&mut logic, 1, 3);
    assert_eq!((logic.nuclear.parts[0].damage, logic.fires.about_to_burn()), (3, &[(0, 1)][..]));
    logic.spare_from_fire();
    logic.tick();
    assert!(logic.fires.about_to_burn().is_empty(), "once");
    hit(&mut logic, 0, 0);
    hit(&mut logic, 1, 0);
    assert_eq!((logic.steam.parts[0].damage, logic.nuclear.parts[0].damage, logic.damage().value(0, 1)), (0, 0, 0));
}

/// A world that is all water below 0.
struct Sea;

impl crate::drive::Surroundings for Sea {
    fn ray(&self, _: [f64; 3], _: [f32; 3], _: f32) -> Option<crate::drive::wheel::Contact> {
        None
    }
    fn water(&self, _: f64, _: f64) -> f64 {
        0.0
    }
}

/// A jet of an intake, a chamber and an exhaust, and a compressor that is
/// not joined to them (`sub_1402B8DC0`): over 200 turns a second the
/// chamber blows up and the whole engine is damaged, once; an exhaust
/// damaged twice blows up alone; an intake that takes in water breaks the
/// engine. Only with the settings that let it.
#[test]
fn a_jet_breaks_from_over_revving_and_from_water() {
    use crate::flight::attributes::{CLASS_JET, JET_CHAMBER, JET_COMPRESSOR, JET_EXHAUST, JET_INTAKE};
    let jet = || {
        let part = |kind| {
            let mut d = of(CLASS_JET);
            d.flight.jet_engine_component_type = kind;
            d
        };
        let mut logic = vehicle(vec![part(JET_INTAKE), part(JET_CHAMBER), part(JET_EXHAUST), part(JET_COMPRESSOR)]);
        assert_eq!(logic.drive.jet_parts.len(), 4);
        // One chain with the first three joined, whatever their surfaces.
        let kinds: Vec<_> = logic.drive.jet_parts.iter().map(|j| logic.drive.jets[j.chain as usize].params[j.part as usize]).collect();
        logic.drive.jets = vec![crate::flight::jet::Chain::new(kinds, &[(0, 1), (1, 2)])];
        for (i, j) in logic.drive.jet_parts.iter_mut().enumerate() {
            (j.chain, j.part) = (0, i as u32);
        }
        logic.drive.rules.vehicle_damage = true;
        logic.drive.rules.engine_overheating = true;
        logic
    };
    let at = |y: f64| BodyFrame::new([0.0, y, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0);
    let run = |logic: &mut Logic, rps: f32, y: f64| {
        for part in &mut logic.drive.jets[0].parts[..3] {
            (part.rps, part.rps_prev) = (rps, rps);
        }
        logic.tick_in(Some((&at(y), &Sea)), true);
        [0, 1, 2, 3].map(|c| logic.damage().value(0, c))
    };
    let fires = |logic: &Logic| [0, 1, 2, 3].map(|i: usize| logic.drive.jet_parts[i].fire);

    let mut logic = jet();
    assert_eq!(run(&mut logic, 150.0, 10.0), [0; 4]);
    assert_eq!(run(&mut logic, 260.0, 10.0), [1, 1, 1, 0]);
    assert_eq!(fires(&logic), [false, true, false, false]);
    assert_eq!(run(&mut logic, 260.0, 10.0), [1, 1, 1, 0], "once");
    logic.damage_mut().set(0, 2, 2);
    assert_eq!(run(&mut logic, 0.0, 10.0), [1, 1, 2, 0]);
    assert_eq!(fires(&logic), [false, true, true, false]);
    for component in 0..3 {
        logic.damage_mut().set(0, component, 0);
    }
    assert_eq!(run(&mut logic, 0.0, 10.0), [0; 4]);
    assert_eq!(fires(&logic), [false; 4], "a repair clears it");
    assert_eq!(run(&mut logic, 260.0, 10.0), [1, 1, 1, 0], "and it can blow up again");

    let mut logic = jet();
    logic.drive.rules.engine_overheating = false;
    assert_eq!(run(&mut logic, 260.0, 10.0), [0; 4]);

    let mut logic = jet();
    assert_eq!(run(&mut logic, 0.4, -10.0), [0; 4], "too slow to break");
    assert_eq!(run(&mut logic, 20.0, -10.0), [1, 1, 1, 0]);
    assert_eq!(run(&mut logic, 20.0, -10.0), [1, 1, 1, 0], "a damaged intake does it no more");
    let mut logic = jet();
    logic.drive.rules.vehicle_damage = false;
    assert_eq!(run(&mut logic, 20.0, -10.0), [0; 4]);
}

/// A laser point sensor with damage 1 sees no spot, with more its
/// composite stands (`sub_140330300`).
#[test]
fn a_damaged_laser_point_sensor() {
    let frame = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0);
    let mut logic = vehicle(vec![ComponentDefinition { logic_gate_type: 48, ..of(crate::logic::gate::CLASS_GATE) }]);
    let out = logic.gates()[0].composites as usize + 1;
    logic.composites[out].numbers[..3].copy_from_slice(&[1.0, 2.0, 3.0]);
    logic.composites[out].bools = 1;
    let look = |logic: &mut Logic, damage: u32| {
        hit(logic, 0, damage);
        logic.look_late(std::slice::from_ref(&frame), &crate::logic::sensor::Quiet);
    };
    look(&mut logic, 2);
    assert_eq!((logic.composites[out].numbers[0], logic.composites[out].bools), (1.0, 1));
    look(&mut logic, 1);
    assert_eq!((&logic.composites[out].numbers[..3], logic.composites[out].bools), (&[0.0, 0.0, 3.0][..], 0));
}

/// A world with radiation in it, and nothing for a ray to meet.
struct Hot;

impl crate::logic::sensor::Sensing for Hot {
    fn radiation_in(&self, _: [f64; 3], _: Option<(u32, f32)>) -> f32 {
        3.0
    }
}

impl crate::drive::Surroundings for Hot {
    fn ray(&self, _: [f64; 3], _: [f32; 3], _: f32) -> Option<crate::drive::wheel::Contact> {
        None
    }
    fn water(&self, _: f64, _: f64) -> f64 {
        f64::NEG_INFINITY
    }
    fn sensing(&self) -> &dyn crate::logic::sensor::Sensing {
        self
    }
}

/// A distance and a radiation sensor with any damage give 0, also in the
/// ticks their flicker lets them work, and the distance sensor's pivot
/// stands (`sub_14032B9B0`, lines 1021, 1060 and 2108).
#[test]
fn a_damaged_distance_or_radiation_sensor_reads_nothing() {
    use crate::logic::sensor::{types, FLAG_PIVOT};
    let sensor = |kind: u8| ComponentDefinition { logic_gate_type: u32::from(kind), ..of(crate::logic::gate::CLASS_GATE) };
    let mut logic = vehicle(vec![ComponentDefinition { flags: FLAG_PIVOT, ..sensor(types::DISTANCE) }, sensor(types::RADIATION)]);
    let read = |logic: &Logic| [0, 1].map(|i: usize| logic.numbers[logic.gates()[i].numbers as usize + 3]);
    let frame = BodyFrame::new([0.0, 100.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0);
    let look = |logic: &mut Logic| logic.tick_in(Some((&frame, &Hot)), true);
    look(&mut logic);
    assert_eq!(read(&logic), [500.0, 3.0]);
    let pivot = logic.gates()[0].composites as usize;
    logic.composites[pivot].numbers[0] = 0.5;
    for component in 0..2 {
        logic.damage_mut().set(0, component, 1);
    }
    for _ in 0..100 {
        look(&mut logic);
        assert_eq!(read(&logic), [0.0; 2]);
    }
    assert_eq!(logic.gates()[0].memory[0], 0.0, "it does not turn");
    for component in 0..2 {
        logic.damage_mut().set(0, component, 0);
    }
    look(&mut logic);
    assert_eq!((read(&logic), logic.gates()[0].memory[0]), ([500.0, 3.0], 0.5));
}

/// The box about a body's voxels, their cells whole.
#[test]
fn the_extent_of_a_body() {
    let logic = vehicle(vec![of(0), of(0)]);
    assert_eq!(logic.damage().extent(0), Some([[-0.125; 3], [0.875, 0.125, 0.125]]));
    assert_eq!(logic.damage().extent(1), None);
}
