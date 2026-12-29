//! Train wheel assemblies in the world (`sw_core::logic::rail_wheels`):
//! each bogie's box on its hinge to the body it hangs from
//! (`sub_140315CB0`), the slider that holds it to the world's rails
//! (`sub_1403D90A0`), the slider's motor (`sub_1403180B0`), and the rail
//! tick that runs after every vehicle's logic (`sub_1403D7990`).
//!
//! The box is a part of the vehicle (`super::parts::Placed`): 1000 kg, half
//! sizes (1.6, 0.225, 1.25), in collision group 1 with the mask 0 - it
//! meets nothing - on a hinge (collisions off) with limits of +-0.314 rad.
//! The slider joins it to the scene's static box at the origin
//! ([`Space::world_anchor`]), the world's frame at the rail's node.
//!
//! Clients are told of each change of a bogie's rail (event 50), and of
//! every bogie on a rail in the answer to `get_vehicle_state`. The bogie's
//! rigid-body record of event 47 (`sub_140315A00`, flag 2, "body") is not
//! sent, as for the other parts' bodies.

use sw_core::drive::BodyFrame;
use sw_core::logic::rail_wheels::{BogiePose, RailWheels, RailWorld, Told, BOGIE_GROUPS, BOGIE_HALF, BOGIE_LIMIT, BOGIE_MASS};
use sw_core::rail::Rails;
use sw_core::space::{BodyId, JointId, JointSpec, Part, Shape, Space};
use sw_proto::Event;

use super::Piece;

/// A bogie's box spins freely but for its hinge (the original sets no
/// damping on it).
const BOGIE_SPIN_LOSS: f64 = 0.0;

/// What of a vehicle's train wheels is in the world, wheel by wheel: the
/// box and hinge of a bogie, and the slider it has to a rail with the
/// [`sw_core::logic::rail_wheels::State::made`] it was made for.
#[derive(Debug, Default)]
pub(super) struct Bogies {
    pub(super) boxes: Vec<Option<(BodyId, JointId)>>,
    pub(super) sliders: Vec<Option<(JointId, u32)>>,
}

impl Bogies {
    pub(super) fn is_empty(&self) -> bool {
        self.boxes.iter().all(Option::is_none)
    }

    pub(super) fn body(&self, wheel: usize) -> Option<BodyId> {
        self.boxes.get(wheel).copied().flatten().map(|(body, _)| body)
    }

    pub(super) fn bodies(&self) -> impl Iterator<Item = BodyId> + '_ {
        self.boxes.iter().flatten().map(|(body, _)| *body)
    }
}

fn f64s(v: [f32; 3]) -> [f64; 3] {
    v.map(f64::from)
}

/// The boxes and hinges of a vehicle's bogies (`sub_140315CB0`, host).
pub(super) fn place(space: &mut Space, pieces: &[Piece], piece_of: &[usize], wheels: &RailWheels) -> Bogies {
    let mut placed = Bogies { boxes: Vec::new(), sliders: vec![None; wheels.wheels.len()] };
    for (i, w) in wheels.wheels.iter().enumerate() {
        let made = wheels.bogie(i as u32).and_then(|b| {
            let on = piece_of.get(w.body as usize).and_then(|p| pieces.get(*p))?;
            let centre = [0, 1, 2].map(|k| b.centre[k] - on.centre[k]);
            let part = Part {
                centre,
                shape: Shape::Box { half: f64s(BOGIE_HALF), axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] },
                mass: f64::from(BOGIE_MASS),
                inertia: None,
                gravity: 1.0,
                friction: f64::NAN,
                spin_loss: BOGIE_SPIN_LOSS,
                joint: JointSpec {
                    slider: false,
                    origins: [centre, [0.0; 3]],
                    axes: [b.hinge_body, b.hinge_box],
                    limits: Some([-f64::from(BOGIE_LIMIT), f64::from(BOGIE_LIMIT)]),
                },
                groups: Some(BOGIE_GROUPS),
            };
            space.add_part_with_rotation(on.id, &part, b.axes)
        });
        placed.boxes.push(made);
    }
    placed
}

/// What the rail tick sees of the world.
struct Seen<'a> {
    space: &'a Space,
    bogies: &'a Bogies,
    frames: &'a [BodyFrame],
}

impl RailWorld for Seen<'_> {
    fn bogie(&self, wheel: usize) -> Option<BogiePose> {
        let (body, _) = (*self.bogies.boxes.get(wheel)?)?;
        let f = self.space.frame(body)?;
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|v| crate::vehicle::rotate(f.rotation, v));
        Some(BogiePose { origin: f.centre, axes, velocity: f.velocity.map(|v| v as f32) })
    }

    fn body(&self, body: u32) -> Option<BodyFrame> {
        self.frames.get(body as usize).copied()
    }

    fn hinge_angle(&self, wheel: usize) -> Option<f32> {
        let (_, hinge) = (*self.bogies.boxes.get(wheel)?)?;
        self.space.joint_position(hinge).map(|a| a as f32)
    }
}

/// One tick of a vehicle's wheels on the rails, after every vehicle's
/// logic: the owners' step-C commands to their sliders, the rail tick, and
/// the sliders made and taken away as it left the wheels. Returns what the
/// clients are told (event 50, to everyone).
#[allow(clippy::too_many_arguments)]
pub(super) fn tick(
    space: &mut Space,
    bogies: &mut Bogies,
    pieces: &[Piece],
    piece_of: &[usize],
    frames: &[BodyFrame],
    wheels: &mut RailWheels,
    rails: &Rails,
    vehicle_damage: bool,
    vehicle_id: u32,
) -> Vec<(Vec<u16>, Event)> {
    if bogies.sliders.len() != wheels.wheels.len() {
        bogies.sliders.resize(wheels.wheels.len(), None);
    }
    // Step C: the motor of a slider that is there, the vehicle's body and
    // the box roused for it (`sub_1400F8150`).
    for (i, w) in wheels.wheels.iter().enumerate() {
        let (Some((force, target, wake)), Some((joint, _))) = (w.state.motor, bogies.sliders[i]) else { continue };
        space.drive_slider(joint, true, f64::from(force), f64::from(target));
        if wake {
            if let Some(on) = piece_of.get(w.body as usize).and_then(|p| pieces.get(*p)) {
                space.wake(on.id);
            }
            if let Some(Some((body, _))) = bogies.boxes.get(i) {
                space.wake(*body);
            }
        }
    }
    let told = {
        let seen = Seen { space: &*space, bogies: &*bogies, frames };
        wheels.rail_tick(rails, &seen, vehicle_damage)
    };
    // The sliders as the wheels now have them.
    for (i, w) in wheels.wheels.iter().enumerate() {
        let want = w.state.attached.then_some(w.state.made);
        let have = bogies.sliders[i].map(|(_, made)| made);
        if want == have {
            continue;
        }
        if let Some((joint, _)) = bogies.sliders[i].take() {
            space.remove_joint(joint);
        }
        let (Some(made), Some(Some((bogie, _)))) = (want, bogies.boxes.get(i)) else { continue };
        let Some((on_box, box_axes, at, world_axes)) = wheels.slider(i as u32, w.state.position, w.state.axis) else { continue };
        let anchor = space.world_anchor();
        let spec = JointSpec { slider: true, origins: [on_box, at], axes: [box_axes, world_axes], limits: None };
        let joint = space.add_joint(*bogie, anchor, &spec);
        bogies.sliders[i] = Some((joint, made));
    }
    told.into_iter().map(|t| (Vec::new(), told_event(vehicle_id, wheels, &t))).collect()
}

fn told_event(vehicle_id: u32, wheels: &RailWheels, t: &Told) -> Event {
    let voxel = wheels.wheels.get(t.wheel as usize).map_or([0; 3], |w| w.params.voxel);
    Event::SetTrainConnectorState { vehicle_id, voxel, position: t.position, axis: t.axis, attached: t.attached }
}

/// The events 50 of the answer to `get_vehicle_state` (the handler at
/// 0x14069B298): one for each wheel with a slider to a rail, at its place
/// and axis as last made.
pub fn state_events(vehicle_id: u32, wheels: &RailWheels) -> Vec<Event> {
    wheels
        .wheels
        .iter()
        .filter(|w| w.state.attached)
        .map(|w| Event::SetTrainConnectorState { vehicle_id, voxel: w.params.voxel, position: w.state.position, axis: w.state.axis, attached: true })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::super::Physics;
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
    use sw_core::drive::attributes::Attributes;
    use sw_core::rail::{Rails, Track};
    use sw_proto::{Event, Transform};

    fn cell(position: [i32; 3]) -> Voxel {
        Voxel { position, flags: 1, shape: 0 }
    }

    /// Blocks, and a train wheel with the numbers of the game's
    /// `train_wheels_dynamic_x1`: radius 0.5, suspension 0.25, weight 10;
    /// "Brakes", "RPS", "Wheel Slip", "Wheel Release".
    fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        catalog.insert("heavy", ComponentDefinition { class: 0, mass: 50.0, voxels: vec![cell([0; 3])], ..Default::default() });
        let node = |is_output, kind| LogicNode { is_output, kind, position: [0; 3] };
        catalog.insert(
            "train",
            ComponentDefinition {
                class: 36,
                mass: 200.0,
                flags: 1,
                voxels: vec![cell([0; 3])],
                nodes: vec![node(false, 1), node(false, 2), node(true, 0), node(false, 0)],
                node_orientations: vec![0, 3, 0, 0],
                drive: Attributes { force_emitter_max_force: 10.0, wheel_radius: 0.5, wheel_suspension_height: 0.25, ..Attributes::default() },
                ..Default::default()
            },
        );
        catalog
    }

    /// A flat car 3 wide and 13 long, a train wheel under each end, each
    /// turned so that its x runs along the car and its y points down (as
    /// players build them: `r="0,0,1,0,-1,0,1,0,0"`).
    fn car() -> String {
        let mut c = String::new();
        for x in -1i32..=1 {
            for z in -6i32..=6 {
                c += &format!("<c d=\"heavy\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"1\" z=\"{z}\"/></o></c>");
            }
        }
        for z in [-6, 6] {
            c += &format!("<c d=\"train\"><o r=\"0,0,1,0,-1,0,1,0,0\"><vp z=\"{z}\"/></o></c>");
        }
        format!("<vehicle><bodies><body unique_id=\"1\"><components>{c}</components></body></bodies></vehicle>")
    }

    fn vehicle(text: &str, catalog: &mut Catalog, id: u32, pos: [f64; 3]) -> Vehicle {
        let mut definition = Definition::parse(text, Some(catalog)).unwrap();
        let mut logic = definition.logic.take();
        if let Some(logic) = logic.as_mut() {
            logic.set_infinite_batteries(true);
        }
        Vehicle { transform: Transform { pos, ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(id) }
    }

    /// A straight rail along z at the height 100, a kilometre long.
    fn straight() -> Rails {
        let track = |id: &str, z: f64, to: &str| Track { id: id.into(), position: [0.0, 100.0, z], links: vec![to.into()] };
        let mut rails = Rails::default();
        rails.add_tile(0, 0, &[track("a", -500.0, "b"), track("b", 500.0, "a")]);
        rails.finish();
        rails
    }

    /// A car put over a rail: its bogies are put on it in the first tick
    /// (two events 50 to everyone), and it hangs on it by their sliders
    /// instead of falling; pushed along the rail, it runs along it, the
    /// wheels turning by its speed.
    #[test]
    fn a_car_over_a_rail_is_put_on_it_and_runs_along_it() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, a_car_runs_on_a_rail);
    }

    #[test]
    fn a_car_over_a_rail_is_put_on_it_and_runs_along_it_under_rapier() {
        sw_core::space::with_backend(sw_core::space::Backend::Rapier, a_car_runs_on_a_rail);
    }

    fn a_car_runs_on_a_rail() {
        let mut catalog = catalog();
        // The wheels' components at the grid's y 0: their bogies' middles
        // 0.5 below, the rail 0.25 below that.
        let mut vehicles = vec![vehicle(&car(), &mut catalog, 1, [0.0, 100.75, 0.0])];
        let wheels = vehicles[0].logic.as_ref().unwrap().rail_wheels();
        assert_eq!(wheels.wheels.iter().map(|w| (w.bogie, w.owner)).collect::<Vec<_>>(), [(true, 1), (true, 1)]);
        let mut physics = Physics::new(None, Vec::new());
        physics.set_rails(straight());
        assert!(physics.add(&mut vehicles[0]));
        let mut told = Vec::new();
        for tick in 1..=120 {
            told.extend(physics.tick_logic(&mut vehicles, tick).into_iter().map(|(_, e)| (tick, e)));
            physics.step(&mut vehicles, tick);
        }
        let rails: Vec<_> = told.iter().filter(|(_, e)| matches!(e, Event::SetTrainConnectorState { .. })).collect();
        eprintln!("rails: told {rails:?}; the car at {:?}", vehicles[0].transform.pos);
        assert_eq!(rails.len(), 2, "{rails:?}");
        for (tick, e) in &rails {
            let Event::SetTrainConnectorState { vehicle_id, position, axis, attached, .. } = e else { unreachable!() };
            assert_eq!((*tick, *vehicle_id, *position, *axis, *attached), (1, 1, [0.0, 100.0, -500.0], [0.0, 0.0, 1.0], true));
        }
        let y = vehicles[0].transform.pos[1];
        assert!((y - 100.75).abs() < 0.2, "it hangs on the rail: {y}");
        // Pushed along the rail for a second, it runs along it.
        let body = physics.bodies[0].pieces[0].id;
        for tick in 121..=240 {
            physics.tick_logic(&mut vehicles, tick);
            if tick <= 180 {
                physics.space.push(body, [0.0, 0.0, 20000.0], physics.space.frame(body).unwrap().centre, sw_core::space::Wake::Always);
            }
            physics.step(&mut vehicles, tick);
        }
        let p = vehicles[0].transform.pos;
        let rps = vehicles[0].logic.as_ref().unwrap().rail_wheels().wheels[0].state.rps;
        eprintln!("rails: pushed, the car at {p:?}, its wheels at {rps} turns a second");
        assert!(p[2] > 1.0 && p[0].abs() < 0.1 && (p[1] - 100.75).abs() < 0.2, "{p:?}");
        assert!(rps < 0.0, "the wheels turn by the speed along the rail: {rps}");
    }

}
