use super::*;
use crate::blueprint::Blueprint;
use crate::definition::{Catalog, ComponentDefinition};
use crate::drive::torque::Net;
use crate::rail::{Rails, Track};

/// A train wheel definition as the game's `train_wheels_dynamic_x1`
/// states its numbers (radius 0.5, suspension 0.25, weight 10).
fn train_definition(couplings: &str) -> ComponentDefinition {
    ComponentDefinition::parse(&format!(
        "<definition name=\"t\" type=\"36\" mass=\"200\" flags=\"1\" force_emitter_max_force=\"10\" wheel_radius=\"0.5\" wheel_suspension_height=\"0.25\">\
         <logic_nodes><logic_node label=\"Brakes\" mode=\"1\" type=\"1\"><position/></logic_node>\
         <logic_node label=\"RPS\" mode=\"1\" type=\"2\"><position/></logic_node>\
         <logic_node label=\"Wheel Slip\"><position y=\"1\"/></logic_node>\
         <logic_node label=\"Wheel Release\" mode=\"1\"><position y=\"2\"/></logic_node></logic_nodes>\
         <couplings>{couplings}</couplings><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>"
    ))
    .unwrap()
}

/// The rotation of a wheel whose x runs along the vehicle's z and whose y
/// points down, as a player's trains have theirs (`r="0,0,1,0,-1,0,1,0,0"`).
const ALONG_Z: [i32; 9] = [0, 0, 1, 0, -1, 0, 1, 0, 0];

fn params(voxel: [i32; 3]) -> Params {
    Params { radius: 0.5, suspension: 0.25, weight: 10.0, rotation: ALONG_Z, mirror: 0, voxel, com: [0.0; 3] }
}

fn still() -> BodyFrame {
    BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0)
}

#[test]
fn the_wheels_furthest_forward_and_back_are_the_bogies_and_the_first_owns_them_all() {
    let mut catalog = Catalog::empty();
    catalog.insert("t", train_definition(""));
    let text = "<vehicle><bodies><body><components>\
        <c d=\"t\"><o r=\"0,0,1,0,-1,0,1,0,0\"><vp z=\"0\"/></o></c>\
        <c d=\"t\"><o r=\"0,0,1,0,-1,0,1,0,0\"><vp z=\"8\"/></o></c>\
        <c d=\"t\"><o r=\"0,0,1,0,-1,0,1,0,0\"><vp z=\"-8\"/></o></c>\
        <c d=\"t\"><o r=\"0,0,1,0,-1,0,1,0,0\"><vp x=\"4\" z=\"8\"/></o></c>\
        </components></body></bodies></vehicle>";
    let plan = Blueprint::parse(text).unwrap();
    let kinds: Vec<_> = plan.bodies[0].components.iter().map(|c| catalog.get(&c.definition).ok()).collect();
    let mut wheels = RailWheels::default();
    for (c, comp) in plan.bodies[0].components.iter().enumerate() {
        wheels.add(Params::of(kinds[c].as_ref().unwrap(), comp), 0, c as u32, [0, 1, 2], NONE);
    }
    assert!(wheels.finish_body(0, &plan.bodies[0], &kinds, |_| None).is_empty());
    // z 8 first (the later wheel at z 8 is not further), z -8 last.
    assert_eq!(wheels.wheels.iter().map(|w| w.bogie).collect::<Vec<_>>(), [false, true, true, false]);
    assert!(wheels.wheels.iter().all(|w| w.owner == 1));
    // Not coupled: an island each, of one wheel.
    assert_eq!(wheels.islands.iter().map(|i| i.count).collect::<Vec<_>>(), [1, 1, 1, 1]);
    assert_eq!((wheels.wheels[0].params.radius, wheels.wheels[0].params.suspension, wheels.wheels[0].params.weight), (0.5, 0.25, 10.0));
}

#[test]
fn train_couplings_join_wheels_into_an_island_and_hand_it_to_a_train_piston() {
    // Two wheels and a piston in a row along x, each coupled to the next
    // by `train` couplings named alike.
    let mut catalog = Catalog::empty();
    let both = "<coupling orientation=\"0\" coupling_type=\"train\" coupling_name=\"1\"><position/></coupling>\
                <coupling orientation=\"1\" coupling_type=\"train\" coupling_name=\"1\"><position/></coupling>";
    catalog.insert("t", train_definition(both));
    let mut piston = ComponentDefinition::parse(&format!(
        "<definition name=\"p\" type=\"53\" mass=\"1\" steam_component_type=\"10\" force_emitter_max_force=\"10\"><couplings>{both}</couplings><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>"
    ))
    .unwrap();
    piston.class = crate::steam::CLASS_STEAM;
    catalog.insert("p", piston);
    let text = "<vehicle><bodies><body><components>\
        <c d=\"t\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"0\"/></o></c>\
        <c d=\"t\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"1\"/></o></c>\
        <c d=\"p\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\"/></o></c>\
        <c d=\"t\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"9\"/></o></c>\
        </components></body></bodies></vehicle>";
    let plan = Blueprint::parse(text).unwrap();
    let kinds: Vec<_> = plan.bodies[0].components.iter().map(|c| catalog.get(&c.definition).ok()).collect();
    let mut wheels = RailWheels::default();
    for c in [0usize, 1, 3] {
        wheels.add(Params::of(kinds[c].as_ref().unwrap(), &plan.bodies[0].components[c]), 0, c as u32, [0, 1, 2], NONE);
    }
    let coupled = wheels.finish_body(0, &plan.bodies[0], &kinds, |c| (c == 2).then_some(7));
    assert_eq!(wheels.wheels.iter().map(|w| w.island).collect::<Vec<_>>(), [0, 0, 1]);
    assert_eq!(wheels.islands.iter().map(|i| (i.count, i.first)).collect::<Vec<_>>(), [(2, 0), (1, 2)]);
    assert_eq!(coupled, [(7, 0)]);
}

/// One wheel that owns itself, on a rail along the world's z, its body
/// moving along it.
fn on_a_rail() -> RailWheels {
    let mut wheels = RailWheels::default();
    wheels.add(params([0; 3]), 0, 0, [0, 0, 1], NONE);
    let w = &mut wheels.wheels[0];
    w.owner = 0;
    w.bogie = true;
    w.state.attached = true;
    w.state.axis = [0.0, 0.0, 1.0];
    wheels
}

#[test]
fn a_wheel_turns_by_the_speed_along_its_owners_rail_and_gathers_almost_nothing_rolling_free() {
    let mut wheels = on_a_rail();
    let (numbers, mut bools, mut net) = ([0.0f32], [false, false], Net::default());
    let frame = BodyFrame { velocity: [0.0, 0.0, 2.0], ..still() };
    let push = wheels.step_b(0, &numbers, &mut bools, &mut net, Some(&frame));
    // rps = -(v . axis) * sign / (2 pi r): the wheel's x and the owner's
    // are the same, sign 1.
    let v24 = -(2.0f32 * 1.0) / (0.5 * 6.283_185_5);
    let s = wheels.wheels[0].state;
    assert_eq!(s.rps, v24 * 0.995);
    let gathered = ((v24 * 0.995 - v24).abs() / 3.0) * 1.0;
    let v19 = 0.5f32 * 6.283_185_5;
    assert_eq!(s.gathered, [gathered, ((gathered * ((v24 * 0.995) * v19)) * 1.0) * 1.0]);
    assert!(push.is_none() && !s.slip && s.anchor == [0.0; 3]);
    // Step C: the slider's motor at their mean speed along the rail.
    wheels.step_c(&numbers);
    let (force, target, wake) = wheels.wheels[0].state.motor.unwrap();
    assert!(wake && (force - 60000.0 * gathered).abs() < 1e-3 && (target - v24 * 0.995 * 0.5 * 6.283_185_5).abs() < 1e-5, "{force} {target}");
}

#[test]
fn a_braked_wheel_pulls_its_body_back_to_an_anchor_that_slips() {
    let mut wheels = on_a_rail();
    let (mut bools, mut net) = ([false, false], Net::default());
    // Released brake: the anchor is where the component is.
    wheels.step_b(0, &[0.0], &mut bools, &mut net, Some(&still()));
    assert_eq!(wheels.wheels[0].state.anchor, [0.0; 3]);
    // Full brake with the body 0.1 m on along z, moving at 1 m/s: the
    // spring on the squared distance back to the anchor, less a damper.
    let frame = BodyFrame { centre: [0.0, 0.0, 0.1], velocity: [0.0, 0.0, 1.0], ..still() };
    let push = wheels.step_b(0, &[1.0], &mut bools, &mut net, Some(&frame)).unwrap();
    let q = 0.1f64 * 0.1;
    let f = (((-1.0f32) * q as f32) * 6000.0) * 1.0 - ((1.0f32 * 1.0) * 6000.0) * 1.0;
    assert_eq!(push.force, [0.0, 0.0, f]);
    assert_eq!(push.at, [0.0, 0.0, 0.1]);
    // 0.1 m is within a quarter: the anchor stays.
    assert_eq!(wheels.wheels[0].state.anchor, [0.0; 3]);
    let frame = BodyFrame { centre: [0.0, 0.0, 0.5], ..still() };
    wheels.step_b(0, &[1.0], &mut bools, &mut net, Some(&frame));
    assert!((wheels.wheels[0].state.anchor[2] - 0.25).abs() < 1e-12, "{:?}", wheels.wheels[0].state.anchor);
    // Step C with the brake on: no force.
    wheels.step_c(&[1.0]);
    assert_eq!(wheels.wheels[0].state.motor.map(|m| m.0), Some(0.0));
}

#[test]
fn a_wheel_on_a_torque_island_spins_with_it_and_slips_when_far_from_the_rails_speed() {
    let mut wheels = on_a_rail();
    let mut net = Net::default();
    net.set_islands(1);
    let slot = net.add_slot(0) as u32;
    wheels.wheels[0].slot = slot;
    net.slots[slot as usize].flow = 10.0;
    let mut bools = [false, false];
    wheels.step_b(0, &[0.0], &mut bools, &mut net, Some(&still()));
    let s = wheels.wheels[0].state;
    assert_eq!((net.slots[slot as usize].mass, net.slots[slot as usize].demand), (10.0, 0.0));
    assert_eq!(s.rps, 10.0 * 0.995);
    assert!(s.slip && bools[0], "a speed 9.95 from the rail's 0 slips");
    // A quarter of the share: |9.95| / 3 > 1 -> 1, times 0.25.
    assert_eq!(s.gathered[0], 0.25 * 1.0);
}

#[test]
fn wheel_release_takes_the_bogie_off_its_rail_as_it_is_pressed() {
    let mut wheels = on_a_rail();
    let (mut bools, mut net) = ([false, true], Net::default());
    wheels.step_b(0, &[0.0], &mut bools, &mut net, Some(&still()));
    assert!(!wheels.wheels[0].state.attached && wheels.wheels[0].state.released);
}

#[test]
fn an_island_turns_by_the_bodys_speed_along_the_rail_and_its_pistons_force() {
    let mut wheels = on_a_rail();
    wheels.islands.push(Island { count: 2, force: 3.0, phase: 0.9, first: 0, ..Island::default() });
    let frame = BodyFrame { velocity: [0.0, 0.0, -2.0], ..still() };
    wheels.settle(Some(&[frame]));
    let i = wheels.islands[0];
    let v39 = 2.0f32;
    let speed = (0.050_000_001f32.max(2.0 / 5.0) * (3.0 * 100.0)) / ((2.0 * 10.0) * 1.4) + v39 / (0.5 * 6.283_185_5);
    assert_eq!((i.force_before, i.force, i.speed), (3.0, 0.0, speed));
    assert_eq!(i.phase, (0.9 + speed / 60.0).fract());
}

/// Rails: a stem along z from (0, 0, 0) to (0, 0, 100), then two ways from
/// it, to (-10, 0, 200) and (10, 0, 200).
fn a_y() -> Rails {
    let track = |id: &str, p: [f64; 3], links: &[&str]| Track { id: id.into(), position: p, links: links.iter().map(|l| (*l).into()).collect() };
    let mut rails = Rails::default();
    rails.add_tile(0, 0, &[
        track("s", [0.0, 0.0, 0.0], &["j"]),
        track("j", [0.0, 0.0, 100.0], &["s", "l", "r"]),
        track("l", [-10.0, 0.0, 200.0], &["j"]),
        track("r", [10.0, 0.0, 200.0], &["j"]),
    ]);
    rails.finish();
    rails
}

struct Fake {
    bogie: BogiePose,
    angle: Option<f32>,
}

impl RailWorld for Fake {
    fn bogie(&self, _wheel: usize) -> Option<BogiePose> {
        Some(self.bogie)
    }
    fn body(&self, _body: u32) -> Option<BodyFrame> {
        Some(still())
    }
    fn hinge_angle(&self, _wheel: usize) -> Option<f32> {
        self.angle
    }
}

/// The box of a bogie turned as [`ALONG_Z`], its middle at `at`.
fn bogie_at(at: [f64; 3]) -> BogiePose {
    BogiePose { origin: at, axes: [[0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]], velocity: [0.0; 3] }
}

#[test]
fn an_upright_bogie_over_a_rail_is_put_on_it_along_its_own_x() {
    let rails = a_y();
    let mut wheels = RailWheels::default();
    wheels.add(params([0; 3]), 0, 0, [0, 0, 1], NONE);
    wheels.wheels[0].bogie = true;
    wheels.wheels[0].owner = 0;
    // The rail 0.25 below the box's middle (its y points down).
    let world = Fake { bogie: bogie_at([0.0, 0.25, 50.0]), angle: None };
    let told = wheels.rail_tick(&rails, &world, true);
    assert_eq!(told, [Told { wheel: 0, position: [0.0; 3], axis: [0.0, 0.0, 1.0], attached: true }]);
    let s = wheels.wheels[0].state;
    assert_eq!((s.attached, s.link, s.made), (true, Some((0, 1)), 1));
    // Upside down it looks for none.
    let mut wheels2 = RailWheels::default();
    wheels2.add(params([0; 3]), 0, 0, [0, 0, 1], NONE);
    wheels2.wheels[0].bogie = true;
    let upside = Fake { bogie: BogiePose { axes: [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]], ..bogie_at([0.0, -0.25, 50.0]) }, angle: None };
    assert!(wheels2.rail_tick(&rails, &upside, true).is_empty());
}

#[test]
fn a_bogie_rolls_through_a_junction_the_way_its_switch_says_and_off_a_dead_end() {
    for switch in [false, true] {
        let mut rails = a_y();
        rails.set_switch(1, switch);
        let mut wheels = on_a_rail();
        wheels.wheels[0].state.link = Some((0, 1));
        let told = wheels.rail_tick(&rails, &Fake { bogie: bogie_at([0.0, 0.25, 100.5]), angle: None }, true);
        // Off: the way to the +x side ((10, 0, 200), node 3); on: the other.
        let (to, dx) = if switch { (2, -10.0f32) } else { (3, 10.0) };
        let length = (dx * dx + 100.0 * 100.0).sqrt();
        let dir = [dx / length, 0.0, 100.0 / length];
        assert_eq!(wheels.wheels[0].state.link, Some((1, to)), "switch {switch}");
        assert_eq!(told.len(), 1);
        assert!((told[0].axis[0] - dir[0]).abs() < 1e-6 && (told[0].axis[2] - dir[2]).abs() < 1e-6 && told[0].position == [0.0, 0.0, 100.0], "{told:?}");
        // Past the end of that way: nothing goes on, it comes off.
        let end = if switch { [-10.5, 0.25, 205.0] } else { [10.5, 0.25, 205.0] };
        let told = wheels.rail_tick(&rails, &Fake { bogie: bogie_at(end), angle: None }, true);
        assert_eq!(told, [Told { wheel: 0, position: [0.0; 3], axis: [0.0, 0.0, 1.0], attached: false }]);
        assert!(!wheels.wheels[0].state.attached);
    }
}

#[test]
fn a_bogie_rolling_back_past_its_rails_first_node_turns_onto_the_link_before() {
    let rails = a_y();
    let mut wheels = on_a_rail();
    // On the way to the +x side, rolled back past the junction.
    wheels.wheels[0].state.link = Some((1, 3));
    let told = wheels.rail_tick(&rails, &Fake { bogie: bogie_at([0.0, 0.25, 99.0]), angle: None }, true);
    // From the stem's first node to the junction, along +z.
    assert_eq!(wheels.wheels[0].state.link, Some((0, 1)));
    assert_eq!(told, [Told { wheel: 0, position: [0.0; 3], axis: [0.0, 0.0, 1.0], attached: true }]);
}

#[test]
fn a_bogie_turned_too_far_on_its_hinge_for_its_speed_derails_and_waits() {
    let rails = a_y();
    let mut wheels = on_a_rail();
    wheels.wheels[0].state.link = Some((0, 1));
    // At 40 m/s along the rail the hinge may turn 0.5 x 0.4712 rad.
    let fast = |angle| Fake { bogie: BogiePose { velocity: [0.0, 0.0, 40.0], ..bogie_at([0.0, 0.25, 50.0]) }, angle: Some(angle) };
    assert!(wheels.rail_tick(&rails, &fast(0.23), true).is_empty());
    assert!(wheels.rail_tick(&rails, &fast(0.3), false).is_empty(), "without vehicle damage nothing derails");
    let told = wheels.rail_tick(&rails, &fast(0.3), true);
    assert_eq!(told, [Told { wheel: 0, position: [0.0; 3], axis: [0.0, 0.0, 1.0], attached: false }]);
    assert_eq!(wheels.wheels[0].state.cooldown, 120);
    // It waits 120 ticks before it looks for a rail again.
    for _ in 0..120 {
        assert!(wheels.rail_tick(&rails, &fast(0.0), true).is_empty());
    }
    assert_eq!(wheels.wheels[0].state.cooldown, 0);
    assert_eq!(wheels.rail_tick(&rails, &fast(0.0), true).len(), 1);
}

#[test]
fn a_bogies_box_sits_its_radius_along_its_y_and_its_slider_holds_it_its_suspension_above_the_rail() {
    let mut wheels = RailWheels::default();
    wheels.add(Params { voxel: [0, -6, -84], ..params([0; 3]) }, 0, 0, [0, 0, 1], NONE);
    wheels.wheels[0].bogie = true;
    let b = wheels.bogie(0).unwrap();
    // y points down: the middle 0.5 below the component's origin.
    assert_eq!(b.centre, [0.0, -1.5 - 0.5, -21.0]);
    assert_eq!(b.axes, [[0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]]);
    // The hinge turns about the component's y on both sides.
    let z = b.hinge_body[2];
    assert!((z[1] - 1.0).abs() < 1e-6 && z[0].abs() < 1e-6 && z[2].abs() < 1e-6, "{z:?}");
    assert!((b.hinge_box[2][1] + 1.0).abs() < 1e-6, "{:?}", b.hinge_box);
    let (origin, on_box, at, world) = wheels.slider(0, [5.0, 6.0, 7.0], [0.0, 0.0, 1.0]).unwrap();
    assert_eq!((origin, at), ([0.0, 0.25, 0.0], [5.0, 6.0, 7.0]));
    assert_eq!(world[0], [0.0, 0.0, 1.0]);
    // The world's frame: z the rail's side, y up.
    assert_eq!(world[2], [-1.0, 0.0, 0.0]);
    assert_eq!(world[1], [0.0, 1.0, 0.0]);
    assert!((on_box[1][1] + 1.0).abs() < 1e-12 && (on_box[2][2] + 1.0).abs() < 1e-12);
}

/// The layout of the game's train wheels puts the torque slot and
/// `rotation_speed` where [`RailWheels::write_state`] writes them. Needs
/// `SW_GAME_ROM`.
#[test]
fn train_wheels_write_where_the_layout_says() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
        return;
    };
    let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
    let text = "<vehicle><bodies><body><components><c d=\"train_wheels_dynamic_x1\"><o r=\"0,0,1,0,-1,0,1,0,0\"/></c></components></body></bodies></vehicle>";
    let plan = Blueprint::parse(text).unwrap();
    let layout = crate::state::Layout::of(text, &plan, &mut catalog).unwrap();
    let i = layout.part(0, 0).unwrap();
    let (at, len) = (layout.components[i].at, layout.components[i].len);
    let place = |field: &str| layout.field(i, field).map(|(p, _)| p - at);
    assert_eq!((len, place("rotation_speed")), (STATE_LEN, Some(ROTATION_SPEED_AT)));
    assert_eq!(place("input_torque"), Some(TORQUE_AT));
}

