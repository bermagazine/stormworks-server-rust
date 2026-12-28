//! Tests of what a vehicle takes from rounds, blasts, the ground and its own
//! broken parts, and of what everybody is told of it. Under Bullet, as the
//! server runs.

use super::*;
use crate::physics::struck::catalog;
use sw_core::projectile::{Projectile, NO_OWNER};
use sw_core::space::{with_backend, Backend};
use sw_proto::damage::VehicleContact;

/// Two peers in a world with `vehicle_damage`, flat ground at 100 and one
/// vehicle: 5 by 5 blocks of 80 kg with a rotor of four blades on top.
fn with_a_rotor(height: f64) -> (Sessions, ServerConfig) {
    let (mut s, cfg) = two_in_the_world();
    s.set_physics(None);
    let mut settings = cfg.game_settings(0);
    settings.vehicle_damage = true;
    s.world.as_mut().unwrap().set_settings(&settings).unwrap();
    s.physics.as_mut().unwrap().add_flat_ground([0.0, 0.0], 50.0, 100.0);
    let mut parts: Vec<(&str, u8, &str, [i32; 3], &str)> = (0..25).map(|i| ("heavy", 0, "", [i % 5 - 2, 0, i / 5 - 2], "")).collect();
    parts.push(("rotor", 0, "", [0, 1, 0], ""));
    let definition = Definition::parse(&built(&parts, &[]), Some(&mut catalog())).unwrap();
    s.spawn_vehicle("rotor", definition, Transform { pos: [0.0, 100.0 + height, 0.0], ..Transform::default() }).unwrap();
    s.stream_now();
    tick(&mut s, &cfg, 2, 43, &[]);
    s.physics.as_mut().unwrap().grow_old(1);
    (s, cfg)
}

fn contacts(out: &[Outgoing], peer: PeerId) -> Vec<VehicleContact> {
    of_type(out, peer, 52).iter().filter_map(|b| VehicleContact::read(b)).collect()
}

fn blades(s: &Sessions) -> u32 {
    s.world().unwrap().spawned()[0].logic.as_ref().unwrap().drive().rotors[0].blade_state.active_count(4)
}

fn whole(s: &Sessions) -> bool {
    s.world().unwrap().spawned()[0].logic.as_ref().unwrap().damage().values().all(|(_, _, d)| d == 0)
}

/// Fires a round down at the rotor on each of four sides, 1.5 m out, and
/// gives the contacts both peers were told.
fn shoot_the_rotor(s: &mut Sessions, cfg: &ServerConfig) -> Vec<VehicleContact> {
    let hub = s.physics.as_ref().unwrap().hub_of(1).unwrap();
    for [x, z] in [[1.5, 0.0], [0.0, 1.5], [-1.5, 0.0], [0.0, -1.5]] {
        s.projectiles.spawn(Projectile::new(5, 0, [hub[0] + x, hub[1] + 5.0, hub[2] + z], [0.0, -600.0, 0.0], [0.0, -1.0, 0.0], 0.0, NO_OWNER));
    }
    let mut told = Vec::new();
    for _ in 0..4 {
        let out = tick(s, cfg, 2, 43, &[]);
        assert_eq!(of_type(&out, 1, 52), of_type(&out, 2, 52));
        told.extend(contacts(&out, 1));
    }
    told
}

/// A round that hits a rotor's blades is told as event 52 of kind 1 and
/// takes a blade off the server's copy (`sub_1404F4E10` of v1.15.33, case
/// 5); one at an invulnerable vehicle's takes none.
#[test]
fn a_round_takes_a_blade_off_and_everybody_is_told() {
    with_backend(Backend::Bullet, || {
        let (mut s, cfg) = with_a_rotor(60.0);
        assert_eq!(blades(&s), 4);
        let told = shoot_the_rotor(&mut s, &cfg);
        let struck: Vec<_> = told.iter().filter(|c| c.kind == sw_core::damage::CONTACT_STRIKES_BLADE).collect();
        println!("a round at a rotor: {} strike(s) told, {} of 4 blades left", struck.len(), blades(&s));
        assert!(!struck.is_empty(), "{told:?}");
        for c in &struck {
            assert_eq!((c.vehicle_id, c.body), (1, 0));
            assert!((c.normal.iter().map(|v| v * v).sum::<f32>().sqrt() - 1.5).abs() < 0.3, "{c:?}");
        }
        assert!(blades(&s) < 4);

        let (mut s, cfg) = with_a_rotor(60.0);
        s.world.as_mut().unwrap().spawned_mut()[0].record.invulnerable = true;
        assert!(shoot_the_rotor(&mut s, &cfg).is_empty());
        assert_eq!(blades(&s), 4);
        assert!(whole(&s));
    });
}

/// A hard landing damages a vehicle and is told; an invulnerable one's is
/// neither (`!rec+72` in `sub_14054C180` and `sub_14054C4F0` of v1.15.33).
#[test]
fn an_invulnerable_vehicle_takes_no_landing() {
    with_backend(Backend::Bullet, || {
        for invulnerable in [false, true] {
            let (mut s, cfg) = with_a_rotor(120.0);
            s.world.as_mut().unwrap().spawned_mut()[0].record.invulnerable = invulnerable;
            let mut told = Vec::new();
            for _ in 0..400 {
                told.extend(contacts(&tick(&mut s, &cfg, 2, 43, &[]), 1));
            }
            println!("a landing from 120 m, invulnerable {invulnerable}: {} contact(s) told, first {:?}", told.len(), told.first());
            assert_eq!((told.is_empty(), whole(&s)), (invulnerable, invulnerable));
        }
    });
}

/// `server.setVehiclePos` makes a vehicle's bodies anew: it takes no
/// contacts for 300 ticks (measured on the original v1.15.33).
/// `server.moveVehicle` moves them (`sub_1405A7BB0`): it stays as old.
#[test]
fn a_teleport_makes_a_vehicle_young_and_a_move_does_not() {
    use sw_script::addon::{translation, Host};
    with_backend(Backend::Bullet, || {
        for moving in [false, true] {
            let (mut s, cfg) = with_a_rotor(60.0);
            let age = |s: &Sessions| s.physics.as_ref().unwrap().age(1);
            let before = age(&s);
            assert!(before > 300);
            let mut game = crate::session::addon::Game { s: &mut s };
            assert!(game.place_vehicle(1, translation([0.0, 130.0, 0.0]), moving, false).is_some());
            // The teleported one's bodies are let go and made where it is now
            // by the streamer's next passes.
            let there = |s: &Sessions| s.world.as_ref().unwrap().spawned().iter().any(|v| v.id == 1 && v.streamed.home.is_none());
            for _ in 0..200 {
                if there(&s) {
                    break;
                }
                tick(&mut s, &cfg, 2, 43, &[]);
            }
            assert!(there(&s));
            assert_eq!(age(&s) >= before, moving, "{} after {before}", age(&s));
            let mut told = 0;
            for _ in 0..200 {
                told += contacts(&tick(&mut s, &cfg, 2, 43, &[]), 1).len();
            }
            println!("a landing from 30 m, moved {moving}: {told} contact(s) told");
            assert_eq!(told > 0, moving);
        }
    });
}

/// A battery that breaks sets its faces alight in the same tick
/// (`sub_14028DA40`), but not in an invulnerable vehicle, nor without
/// `vehicle_damage`.
#[test]
fn a_broken_battery_burns_unless_the_vehicle_is_spared() {
    use sw_core::definition::{ComponentDefinition, Surface};
    for (vehicle_damage, invulnerable, burns) in [(true, false, true), (true, true, false), (false, false, false)] {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let mut settings = cfg.game_settings(0);
        settings.vehicle_damage = vehicle_damage;
        s.world.as_mut().unwrap().set_settings(&settings).unwrap();
        let mut parts = driving();
        let battery = ComponentDefinition { surfaces: Surface::squares([0; 3]), buoyancy: Surface::squares([0; 3]), ..(*parts.get("battery").unwrap()).clone() };
        parts.insert("battery", battery);
        let text = built(&[("weight", 0, "", [0, 0, 0], ""), ("battery", 0, "", [0, 1, 0], "")], &[]);
        s.spawn_vehicle("battery", Definition::parse(&text, Some(&mut parts)).unwrap(), Transform { pos: [0.0, 200.0, 0.0], ..Transform::default() }).unwrap();
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        let logic = |s: &mut Sessions| s.world.as_mut().unwrap().spawned_mut()[0].logic.take().unwrap();
        let mut broken = logic(&mut s);
        assert!(!broken.fires().any());
        broken.damage_mut().set(0, 1, 1);
        let vehicle = &mut s.world.as_mut().unwrap().spawned_mut()[0];
        vehicle.logic = Some(broken);
        vehicle.record.invulnerable = invulnerable;
        for _ in 0..3 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let fires = s.world().unwrap().spawned()[0].logic.as_ref().unwrap().fires().any();
        assert_eq!(fires, burns, "vehicle_damage {vehicle_damage}, invulnerable {invulnerable}");
    }
}
