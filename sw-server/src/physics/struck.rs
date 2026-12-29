//! Tests of who is damaged when a vehicle's parts of their own - wheels,
//! skis, pressure plates, blades - are met by the ground, by a round or by
//! a blast, and of what an invulnerable vehicle is spared. Under Bullet,
//! as the server runs.

use super::damage::{unturn, Met, QUIET_TICKS};
use super::weapons::{Field, Range};
use super::Physics;
use crate::vehicle::{Definition, Vehicle};
use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Voxel, Wheel};
use sw_core::projectile::{Blast, Effect, Projectile, Projectiles, Target, NO_OWNER};
use sw_core::space::{with_backend, Backend};
use sw_proto::Transform;

const PLAIN: &str = "1,0,0,0,1,0,0,0,1";

fn cell() -> Vec<Voxel> {
    vec![Voxel { position: [0; 3], flags: 1, shape: 0 }]
}

/// Blocks of 1 kg and of 80, a class-4 wheel (its axle along its y), a
/// ski, a pressure plate and a rotor whose blades reach 2.5 m; as the
/// game's rotors', its voxels are the whole disc they sweep, at their
/// height.
pub(crate) fn catalog() -> Catalog {
    let node = |is_output, kind| LogicNode { is_output, kind, position: [0; 3] };
    let mut catalog = Catalog::empty();
    for (name, mass) in [("01_block", 1.0), ("heavy", 80.0)] {
        catalog.insert(name, ComponentDefinition { class: 0, mass, voxels: cell(), buoyancy: sw_core::definition::Surface::squares([0; 3]), ..Default::default() });
    }
    let mut wheel = ComponentDefinition { class: 4, mass: 5.0, voxels: cell(), nodes: vec![node(false, 0)], node_orientations: vec![0], wheel: Some(Wheel { radius: 0.58, width: 0.58, centre: [0.0, 0.45, 0.0] }), ..Default::default() };
    wheel.drive.constraint_axis = 1;
    wheel.drive.constraint_pos_parent = [0.0, 0.45, 0.0];
    catalog.insert("wheel_small", wheel);
    let mut ski = ComponentDefinition { class: 40, mass: 12.0, voxels: cell(), nodes: vec![node(false, 1)], node_orientations: vec![0], wheel_radius: 0.25, ..Default::default() };
    ski.drive.constraint_pos_parent = [0.0, 0.25, 0.0];
    catalog.insert("ski", ski);
    catalog.insert("plate", ComponentDefinition { class: 16, logic_gate_type: 58, mass: 1.0, voxels: cell(), nodes: vec![node(true, 0)], node_orientations: vec![0], ..Default::default() });
    let mut swept = cell();
    for x in -10i32..=10 {
        for z in -10i32..=10 {
            if x * x + z * z <= 100 {
                swept.push(Voxel { position: [x, 1, z], flags: 2, shape: 0 });
            }
        }
    }
    let mut rotor = ComponentDefinition { class: 2, mass: 10.0, voxels: swept, ..Default::default() };
    rotor.drive.force_dir = [0.0, 1.0, 0.0];
    rotor.drive.force_emitter_blade_physics_length = 2.5;
    rotor.drive.force_emitter_blade_height = 0.25;
    rotor.drive.force_emitter_rotation_speed = 3.0;
    catalog.insert("rotor", rotor);
    catalog
}

/// A vehicle of one body: a slab of `block`s 5 by 5 at y 0, and these at
/// their cells, turned so.
fn vehicle(block: &str, parts: &[(&str, &str, [i32; 3])], pos: [f64; 3]) -> Vehicle {
    let mut c = String::new();
    let mut put = |name: &str, r: &str, [x, y, z]: [i32; 3]| c += &format!("<c d=\"{name}\"><o r=\"{r}\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
    for x in -2..=2 {
        for z in -2..=2 {
            put(block, PLAIN, [x, 0, z]);
        }
    }
    for (name, r, at) in parts {
        put(name, r, *at);
    }
    let text = format!("<vehicle><bodies><body unique_id=\"1\"><components>{c}</components></body></bodies></vehicle>");
    let mut definition = Definition::parse(&text, Some(&mut catalog())).unwrap();
    let logic = definition.logic.take();
    Vehicle { transform: Transform { pos, ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(1) }
}

impl Physics {
    /// Makes a vehicle old enough to be damaged by what it meets.
    pub(crate) fn grow_old(&mut self, vehicle: u32) {
        self.set_age(vehicle, 10 * QUIET_TICKS);
    }

    /// Where the first blades of a vehicle turn.
    pub(crate) fn hub_of(&self, vehicle: u32) -> Option<[f64; 3]> {
        let body = self.places.of(vehicle).map(|at| &self.bodies[at])?;
        let (_, _, blades) = body.parts.blade_bodies().next()?;
        Some(self.space.frame(blades)?.centre)
    }
}

/// Physics with flat ground at 100 and this vehicle, old enough to be
/// damaged.
fn standing(vehicle: &mut Vehicle) -> Physics {
    let mut physics = Physics::new(None, Vec::new());
    let flat = |x: f64, z: f64| [x, 100.0, z];
    physics.space.add_ground(&[flat(-50.0, -50.0), flat(50.0, 50.0), flat(50.0, -50.0), flat(-50.0, -50.0), flat(-50.0, 50.0), flat(50.0, 50.0)]);
    assert!(physics.add(vehicle));
    physics.grow_old(1);
    physics
}

/// The rotation that turns a component's y onto the grid's -y.
const DOWN: &str = "1,0,0,0,-1,0,0,0,-1";

/// Rounds fired at a class-4 wheel's ball, a ski's and a pressure plate's
/// sphere from below hit the body they belong to (type 1 of
/// `sub_1404F4E10`), and a blast there gives a hit for each of them; one
/// at a rotor's blades is of type 5, and strikes them.
#[test]
fn rounds_and_blasts_find_the_body_of_wheels_skis_and_plates() {
    with_backend(Backend::Bullet, || {
        let mut vehicles = vec![vehicle("heavy", &[("wheel_small", DOWN, [-6, -1, 0]), ("ski", DOWN, [0, -1, 0]), ("plate", DOWN, [6, -1, 0]), ("rotor", PLAIN, [0, 1, 0])], [0.0, 150.0, 0.0])];
        let mut physics = standing(&mut vehicles[0]);
        physics.step(&mut vehicles, 1);
        let parts = &physics.bodies[0].parts;
        let blades: Vec<_> = parts.blade_bodies().map(|(_, _, id)| id).collect();
        let owned: Vec<_> = parts.bodies().filter(|id| !blades.contains(id)).collect();
        assert_eq!((owned.len(), blades.len()), (3, 1));
        let fire = |at: [f64; 3], from: [f64; 3], ammo: u32| {
            let mut shots = Projectiles::default();
            let direction = [0, 1, 2].map(|i| if at[i] == from[i] { 0.0 } else { (at[i] - from[i]).signum() as f32 });
            shots.spawn(Projectile::new(ammo, 0, from, direction.map(|v| v * 600.0), direction, 0.0, NO_OWNER));
            for _ in 0..4 {
                shots.fly(&Range { physics: &physics, vehicles: &vehicles, weather: None });
            }
            shots.impacts.first().and_then(|i| i.hit.map(|hit| (hit, i.object)))
        };
        for id in &owned {
            let at = physics.space.frame(*id).unwrap().centre;
            // A ski is two balls, a metre either side of its middle.
            let hits: Vec<_> = [0.0, 1.0].into_iter().filter_map(|z| fire([at[0], at[1], at[2] + z], [at[0], at[1] - 10.0, at[2] + z], 7)).collect();
            assert!(hits.contains(&(Target::Body { vehicle: 1, body: 0 }, id.key())), "{} {hits:?}", id.key());
        }
        // A blade, 1.5 m out from the hub, from above.
        let hub = physics.space.frame(blades[0]).unwrap().centre;
        let hit = [[1.5, 0.0], [0.0, 1.5]].into_iter().find_map(|[x, z]| fire([hub[0] + x, hub[1], hub[2] + z], [hub[0] + x, hub[1] + 10.0, hub[2] + z], 7));
        assert_eq!(hit, Some((Target::Part { vehicle: 1, body: 0 }, blades[0].key())));
        let local = physics.blade_local(&vehicles, 1, blades[0].key(), [hub[0] + 1.5, hub[1], hub[2]]).unwrap();
        assert!((local.iter().map(|v| v * v).sum::<f32>() - 2.25).abs() < 1e-3 && local[1].abs() < 1e-3, "{local:?}");

        // The round's effects: the body is pushed, the blades struck, with
        // half the damage for a small one (0.5 of 5000 E).
        let mut shots = Projectiles::default();
        shots.push_impact(5, 0, hub, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0], 0.1, false, None);
        shots.impacts[0].hit = Some(Target::Part { vehicle: 1, body: 0 });
        shots.impacts[0].object = blades[0].key();
        let mut out = Vec::new();
        let mut seed = 1;
        let effects = |vehicles: &[Vehicle], physics: &mut Physics, shots: &mut Projectiles, out: &mut Vec<Effect>, seed: &mut u32| {
            let mut field = Field { physics, vehicles, vehicle_damage: true, player_damage: true, npc_damage: true, seed, boxes: Default::default() };
            shots.process(&mut field, true, |_| false, out);
        };
        effects(&vehicles, &mut physics, &mut shots, &mut out, &mut seed);
        assert!(matches!(out[0], Effect::Push { vehicle: 1, body: 0, .. }), "{out:?}");
        assert!(matches!(out[1], Effect::Strike { vehicle: 1, body: 0, object, amount, .. } if object == blades[0].key() && (amount - 250.0).abs() < 0.1), "{out:?}");

        // A blast under the slab reaches the hull and each of the three.
        let hits = |out: &[Effect]| out.iter().filter(|e| matches!(e, Effect::Damage { vehicle: 1, body: 0, effects: true, .. })).count();
        let mut shots = Projectiles::default();
        shots.push_impact(12, 1, [0.0, 149.0, 0.0], [0.0; 3], [0.0; 3], 1.0, false, None);
        out.clear();
        effects(&vehicles, &mut physics, &mut shots, &mut out, &mut seed);
        assert_eq!(hits(&out), 4, "{out:?}");

        // An invulnerable vehicle takes nothing of either, but is pushed by
        // a round (`rec+72`).
        vehicles[0].record.invulnerable = true;
        let mut shots = Projectiles::default();
        shots.push_impact(12, 1, [0.0, 149.0, 0.0], [0.0; 3], [0.0; 3], 1.0, true, None);
        shots.push_impact(5, 0, hub, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0], 0.1, false, None);
        shots.impacts[1].hit = Some(Target::Part { vehicle: 1, body: 0 });
        out.clear();
        effects(&vehicles, &mut physics, &mut shots, &mut out, &mut seed);
        assert!(matches!(out[..], [Effect::Push { .. }]), "{out:?}");
        let mut voxels = Vec::new();
        use sw_core::projectile::Flight;
        assert!(!Range { physics: &physics, vehicles: &vehicles, weather: None }.passed_voxels(1, [0.0, 152.0, 0.0], [0.0, 148.0, 0.0], &mut voxels));
        vehicles[0].record.invulnerable = false;
        assert!(Range { physics: &physics, vehicles: &vehicles, weather: None }.passed_voxels(1, [0.0, 152.0, 0.0], [0.0, 148.0, 0.0], &mut voxels) && !voxels.is_empty());
    });
}

/// A slab let fall onto its class-4 wheels: the hard contacts of the
/// wheels' balls are its body's, at where the ground was met, under the
/// wheels, in its own grid.
#[test]
fn a_hard_landing_on_old_wheels_damages_the_vehicle() {
    with_backend(Backend::Bullet, || {
        let wheels = [[-2, -1, -2], [2, -1, -2], [-2, -1, 2], [2, -1, 2]].map(|at| ("wheel_small", DOWN, at));
        let mut vehicles = vec![vehicle("heavy", &wheels, [0.0, 160.0, 0.0])];
        let mut physics = standing(&mut vehicles[0]);
        let hull = physics.bodies[0].pieces[0].id;
        let mut by_wheels = Vec::new();
        for tick in 1..=300 {
            physics.step(&mut vehicles, tick);
            let hard = physics.space.hard_contacts();
            for c in physics.collisions(true) {
                if hard[c.pair].bodies[c.side] != Some(hull) {
                    by_wheels.push(c);
                }
            }
        }
        println!("physics: a slab on old wheels fallen 60 m: {} contact(s) of its wheels, first {:?}", by_wheels.len(), by_wheels.first());
        assert!(by_wheels.iter().any(|c| matches!(c.met, Met::Hard(a) if a > 0.0)), "{by_wheels:?}");
        for c in &by_wheels {
            assert_eq!((c.at.vehicle_id, &c.at.bodies[..]), (1, &[0][..]));
        }
        // The first is met below the slab, at a wheel.
        let at = by_wheels[0].at.grid;
        assert!(at[1] < -0.4 && at[0].abs() < 1.3 && at[2].abs() < 1.3, "{at:?}");
    });
}

/// A slab upside down on its rotor's blades: every contact of the blades
/// above 500 N s takes a strike of `(0.01 J - 5)` times the lighter mass,
/// also those that change its speed by less than 5 m/s, at the rotor's
/// cell from the centre of mass.
#[test]
fn blades_are_struck_by_contacts_above_500_newton_seconds() {
    with_backend(Backend::Bullet, || {
        let mut soft = 0;
        for height in [1.0, 2.0, 4.0, 8.0, 16.0] {
            let mut vehicles = vec![vehicle("heavy", &[("rotor", DOWN, [2, -1, 1])], [0.0, 101.0 + height, 0.0])];
            let mut physics = standing(&mut vehicles[0]);
            let (_, _, blades) = physics.bodies[0].parts.blade_bodies().next().unwrap();
            let centre = vehicles[0].definition.centres[0];
            for tick in 1..=240 {
                physics.step(&mut vehicles, tick);
                let hard = physics.space.hard_contacts();
                let ours: Vec<_> = hard.iter().filter(|c| c.bodies.contains(&Some(blades)) && !c.bodies.contains(&Some(physics.bodies[0].pieces[0].id))).collect();
                let strikes = physics.blade_strikes(&vehicles, true);
                assert_eq!(strikes.len(), ours.len());
                for (c, s) in ours.iter().zip(&strikes) {
                    let mass = (1.0 / c.inverse_mass[0].max(c.inverse_mass[1])) as f32;
                    let amount = (c.impulse as f32 * 0.01 - 5.0) * mass;
                    assert!((s.amount - amount).abs() <= 1e-3 * amount, "{} {amount}", s.amount);
                    let at = [0, 1, 2].map(|i| s.position[i] + centre[i]);
                    assert_eq!(sw_core::damage::voxel(at), [2, -1, 1]);
                    soft += u32::from(super::damage::collision_amounts(c.impulse, c.inverse_mass).is_none());
                }
                vehicles[0].record.invulnerable = true;
                assert!(physics.blade_strikes(&vehicles, true).is_empty());
                vehicles[0].record.invulnerable = false;
            }
        }
        println!("physics: {soft} contact(s) of blades that no hull would be damaged by");
        assert!(soft > 0);
    });
}

/// The blade a point is on is the one event 52 names, however the rotor is
/// turned in the vehicle: the point goes in the blades' own frame, which is
/// the part's (`sub_1404033B0` of v1.15.33 takes it as it comes).
#[test]
fn each_blade_of_a_turned_rotor_is_the_one_struck() {
    with_backend(Backend::Bullet, || {
        for (name, r) in [
            ("as it is", PLAIN),
            ("a quarter round", "0,0,1,0,1,0,-1,0,0"),
            ("half round", "-1,0,0,0,1,0,0,0,-1"),
            ("upside down", DOWN),
            ("tail rotor", "0,1,0,-1,0,0,0,0,1"),
            ("nose propeller", "1,0,0,0,0,1,0,-1,0"),
            ("the format's own", "0,0,1,-1,0,0,0,-1,0"),
        ] {
            let mut vehicles = vec![vehicle("heavy", &[("rotor", r, [8, 8, 8])], [0.0, 150.0, 0.0])];
            let mut physics = standing(&mut vehicles[0]);
            physics.step(&mut vehicles, 1);
            let id = physics.bodies[0].parts.blade_bodies().next().unwrap().2;
            let blades = vehicles[0].logic.as_ref().unwrap().drive().rotors[0].blades.unwrap();
            let hub = physics.space.frame(id).unwrap().centre;
            for (i, (at, _)) in blades.blades().enumerate() {
                let local = physics.blade_local(&vehicles, 1, id.key(), [0, 1, 2].map(|k| hub[k] + f64::from(at[k]))).unwrap();
                assert_eq!(blades.blade_at((1 << blades.count) - 1, local), Some(i as u32), "{name}: {local:?}");
            }
        }
        // And a contact's: the place on the ground it was met at, seen from
        // the blades (as they are at the end of the tick).
        let (mut strikes, mut out) = (0, 0);
        for (r, height) in [DOWN, "-1,0,0,0,-1,0,0,0,1", "0,0,1,0,-1,0,1,0,0"].iter().flat_map(|r| [4.0, 8.0, 16.0].map(|h| (*r, h))) {
            let mut vehicles = vec![vehicle("heavy", &[("rotor", r, [2, -1, 1])], [0.0, 101.0 + height, 0.0])];
            let mut physics = standing(&mut vehicles[0]);
            let (_, _, blades) = physics.bodies[0].parts.blade_bodies().next().unwrap();
            for tick in 1..=240 {
                physics.step(&mut vehicles, tick);
                let hard = physics.space.hard_contacts();
                let hull = physics.bodies[0].pieces[0].id;
                let ours = hard.iter().filter(|c| c.bodies.contains(&Some(blades)) && !c.bodies.contains(&Some(hull)));
                let f = physics.space.frame(blades).unwrap();
                for (c, s) in ours.zip(physics.blade_strikes(&vehicles, true)) {
                    let ground = c.local[usize::from(c.bodies[0] == Some(blades))];
                    let seen = unturn(f.rotation, [0, 1, 2].map(|k| ground[k] - f.centre[k]));
                    let apart = (0..3).map(|k| (seen[k] - f64::from(s.normal[k])).powi(2)).sum::<f64>().sqrt();
                    assert!(apart < 0.5, "{r}: {seen:?} {:?}", s.normal);
                    strikes += 1;
                    out += u32::from(seen[0].hypot(seen[2]) > 1.0);
                }
            }
        }
        println!("physics: {strikes} strike(s) on turned blades, {out} far out");
        assert!(out > 3);
    });
}

/// Contacts between the blades of one vehicle and the hull of another as
/// the original v1.15.33 told them, both sides of each (amounts of the
/// events 52 of kinds 1 and 0): both vehicles were 22510 kg with one
/// rotor. The hull's amount gives the impulse, the impulse the blades'.
#[test]
fn a_blade_takes_what_the_originals_does() {
    let (_, extras) = sw_core::joint::mass_ratio(&[Some(22510.0)], &[sw_core::joint::BLADE_MASS]);
    let blades = extras[0].0;
    for (blade, hull) in [
        (1847051.75, 183867.67),
        (1847411.75, 183903.69),
        (1848150.62, 183977.55),
        (1848330.0, 183995.48),
        (1785348.0, 177697.30),
        (1785131.62, 177675.66),
        (1785248.25, 177687.33),
        (1785034.75, 177665.95),
    ] {
        let impulse = (hull / blades + 5.0) / 0.001;
        let told = f64::from(super::damage::collision_amounts(impulse, [1.0 / blades, 1.0 / 22510.0]).unwrap());
        assert!((told - hull).abs() < 1e-5 * hull, "{told} {hull}");
        let struck = f64::from(super::damage::blade_amount(impulse as f32, blades as f32));
        assert!((struck - blade).abs() < 1e-5 * blade, "{struck} {blade}");
    }
}

/// A vehicle whose bodies are made anew, as a teleport makes them, takes no
/// contacts for 300 ticks more (`sub_140421620` writes `L+384` = 0).
#[test]
fn a_vehicle_made_anew_is_young_again() {
    with_backend(Backend::Bullet, || {
        for again in [false, true] {
            let mut vehicles = vec![vehicle("heavy", &[], [0.0, 120.0, 0.0])];
            let mut physics = standing(&mut vehicles[0]);
            assert!(physics.age(1) > QUIET_TICKS);
            if again {
                physics.remove(1);
                assert!(physics.add(&mut vehicles[0]));
                assert_eq!(physics.age(1), 0);
            }
            let mut told = 0;
            for tick in 1..=200 {
                physics.step(&mut vehicles, tick);
                told += physics.collisions(true).iter().filter(|c| matches!(c.met, Met::Hard(_))).count();
            }
            println!("physics: a landing from 20 m, made anew {again}: {told} contact(s)");
            assert_eq!(told == 0, again);
        }
    });
}

/// The box an explosion holds against a vehicle is the body's own: as
/// large whichever way it is turned (`sub_1404F6220`).
#[test]
fn a_vehicles_box_for_a_blast_does_not_go_by_its_heading() {
    with_backend(Backend::Bullet, || {
        let mut found = Vec::new();
        for half in [0.0f32, std::f32::consts::FRAC_PI_8] {
            let mut vehicles = vec![vehicle("heavy", &[("01_block", PLAIN, [0, 0, 3])], [0.0, 150.0, 0.0])];
            vehicles[0].transform.rot = [0.0, half.sin(), 0.0, half.cos()];
            let mut physics = standing(&mut vehicles[0]);
            let mut seed = 1;
            let field = Field { physics: &mut physics, vehicles: &vehicles, vehicle_damage: true, player_damage: true, npc_damage: true, seed: &mut seed, boxes: Default::default() };
            let at = Blast::vehicle(&field, 1).unwrap();
            assert!(!at.invulnerable);
            assert_eq!(at.bodies.len(), 1);
            found.push(at.bodies[0]);
        }
        // Six cells along z: 1.5 m, its middle half a cell off the origin.
        assert_eq!([found[0].1, found[1].1], [0.75; 2]);
        let turned = std::f64::consts::FRAC_1_SQRT_2 * 0.125;
        let off = |i: usize| [0, 1, 2].map(|k| found[i].0[k] - [0.0, 150.0, 0.0][k]);
        println!("physics: the middles of the box {:?} {:?}", off(0), off(1));
        assert!((off(0)[2] - 0.125).abs() < 1e-3 && off(0)[0].abs() < 1e-3);
        assert!((off(1)[2] - turned).abs() < 1e-3 && (off(1)[0] - turned).abs() < 1e-3);
    });
}
