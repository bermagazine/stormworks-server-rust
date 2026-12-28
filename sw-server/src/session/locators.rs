//! The transponder locator in a character's hands (item 20): the host works
//! out its pulses and tells them to the players (event 37), whose own
//! copies never beep by themselves (`sub_14063F630` case 20, lines
//! 1863-1960). The locators built into vehicles are gates
//! (`sw_core::logic::sensor`, event 134).

use sw_core::logic::sensor::noise;

use super::*;

const LOCATOR: u32 = 20;
/// The scene's count (`+3184`) at which a pulse is due.
const PULSE: f32 = 10.0;

impl Sessions {
    /// Each switched on locator adds to the one count of the scene, the
    /// more the nearer the nearest transponder is to its holder; the one
    /// that fills it beeps. The charge a locator uses up is its player's
    /// client's to count (the original's too: `+9272`, the machine's own
    /// character).
    pub(super) fn locators_step(&mut self) {
        let Some(physics) = &mut self.physics else { return };
        let board = physics.board_mut();
        let mut pulses: Vec<u16> = Vec::new();
        for peer in self.peers.iter().filter(|p| p.state == PeerState::Loaded) {
            let Some(object) = &peer.character else { continue };
            let Body::Character { character, .. } = &object.body else { continue };
            let on = character.inventory.items.iter().filter(|i| i.item == LOCATOR && i.is_active).count();
            for _ in 0..on {
                let at = object.position();
                let nearest = board.transponders().iter().fold(0.0f32, |a, t| {
                    let d = [0, 1, 2].map(|i| t[i] - at[i]);
                    let d = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() as f32;
                    a.max(1.0 / (d * 0.01 + 0.5))
                });
                let jitter = noise(board.clock.elapsed) * 0.0078125 * 0.1 + 1.0;
                self.locator_count += (jitter * nearest).max(0.0).min(1.0);
                if self.locator_count >= PULSE {
                    self.locator_count -= PULSE;
                    pulses.push(peer.peer_id);
                }
            }
        }
        for peer_id in pulses {
            self.tell_everyone(&Event::TransponderLocatorPulse { peer_id });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{built, driving, of_type, tick, two_in_the_world};
    use super::*;
    use sw_core::definition::{ComponentDefinition, LogicNode, Voxel};
    use sw_proto::object::Item;

    fn hold(s: &mut Sessions, item: Item) {
        let Body::Character { character, .. } = &mut s.peers[1].character.as_mut().unwrap().body else { panic!() };
        character.inventory.items[2] = item;
    }

    /// Ticks until the second player's locator has beeped `n` times.
    fn beeps(s: &mut Sessions, cfg: &ServerConfig, ticks: u32) -> Vec<u32> {
        (0..ticks)
            .filter(|_| {
                let told = of_type(&tick(s, cfg, 2, 43, &[]), 1, 37);
                assert!(told.iter().all(|b| b[..] == 2u16.to_le_bytes()), "{told:?}");
                !told.is_empty()
            })
            .collect()
    }

    /// A locator in hand beeps by how far the nearest beacon is: 100 m
    /// away `1 / (100 * 0.01 + 0.5)` of ten a tick; none switched off, and
    /// none with nothing sending.
    #[test]
    fn a_locator_in_hand_beeps_for_everybody() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        s.peers[1].character.as_mut().unwrap().transform[12..15].copy_from_slice(&[0.0, 50.0, 0.0]);
        let locator = Item { item: LOCATOR, oxygen: 100.0, is_active: true, ..Item::EMPTY };
        hold(&mut s, locator);
        assert!(beeps(&mut s, &cfg, 40).is_empty());
        s.physics.as_mut().unwrap().board_mut().put_beacon(77, [100.0, 50.0, 0.0]);
        let heard = beeps(&mut s, &cfg, 300);
        // Every 15 ticks, the jitter aside.
        assert!((17..=23).contains(&heard.len()), "{heard:?}");
        hold(&mut s, Item { is_active: false, ..locator });
        assert!(beeps(&mut s, &cfg, 40).is_empty());
        hold(&mut s, locator);
        s.physics.as_mut().unwrap().board_mut().drop_beacons(77);
        beeps(&mut s, &cfg, 1);
        assert!(beeps(&mut s, &cfg, 40).is_empty());
    }

    /// `server.setVehicleTransponder`: a vehicle that is not loaded sends
    /// from its place whatever the flag is, once however often it is
    /// called, and no more once it is loaded.
    #[test]
    fn a_vehicle_an_addon_marks_sends_until_it_is_loaded() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let definition = Definition::parse(&built(&[("01_block", 0, "", [0, 0, 0], "")], &[]), None).unwrap();
        let at = [9000.0, 300.0, 0.0];
        let id = s.spawn_vehicle("block", definition, Transform { pos: at, ..Transform::default() }).unwrap();
        let script = format!("function onTick() server.setVehicleTransponder({id}, false) end");
        s.set_addons(&cfg, vec![("Mark".into(), "missions/mark".into(), script.into_bytes())]);
        for _ in 0..3 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(s.world.as_ref().unwrap().spawned().is_empty());
        assert_eq!(s.physics.as_mut().unwrap().board_mut().transponders(), [at]);
        super::super::carrying::tests::stand(&mut s, at);
        s.stream_now();
        assert_eq!(s.world.as_ref().unwrap().spawned().len(), 1);
        for _ in 0..3 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(s.physics.as_mut().unwrap().board_mut().transponders().is_empty());
    }

    /// A locator block that hears a transponder block tells every pulse
    /// (event 134: cell, vehicle, body id), without which the players'
    /// copies never pulse. The transponder of a vehicle that is let go
    /// still sends from where it was, until the vehicle is no more.
    #[test]
    fn a_locator_block_tells_its_pulses() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        s.peers[1].character.as_mut().unwrap().transform[12..15].copy_from_slice(&[350.0, 300.0, 0.0]);
        let mut catalog = driving();
        let node = |is_output, kind| LogicNode { is_output, kind, position: [0; 3] };
        let mut gate = |name: &str, logic_gate_type: u32, nodes: Vec<LogicNode>| {
            let voxels = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
            catalog.insert(name, ComponentDefinition { class: 16, mass: 1.0, voxels, nodes, logic_gate_type, ..Default::default() });
        };
        gate("transponder", 54, vec![node(false, 0), node(false, 4)]);
        gate("transponder_locator", 55, vec![node(true, 0), node(false, 0), node(false, 4)]);
        let mut spawn = |s: &mut Sessions, part: &str, x: f64| {
            let parts = [("01_block", 0, "", [0, 0, 0], ""), ("battery", 0, "", [1, 0, 0], ""), (part, 0, "", [2, 0, 0], "")];
            let definition = Definition::parse(&built(&parts, &[(4, [1, 0, 0], [2, 0, 0])]), Some(&mut catalog)).unwrap();
            s.spawn_vehicle(part, definition, Transform { pos: [x, 300.0, 0.0], ..Transform::default() }).unwrap();
            s.stream_now();
        };
        spawn(&mut s, "transponder", 0.0);
        spawn(&mut s, "transponder_locator", 700.0);
        let on = |s: &mut Sessions| {
            for logic in s.world.as_mut().unwrap().spawned_mut().iter_mut().filter_map(|v| v.logic.as_mut()) {
                logic.set_infinite_batteries(true);
                let input = logic.gates()[0].bools as usize;
                logic.values_mut().0[input] = true;
            }
        };
        let pulses = |s: &mut Sessions, n: usize| {
            let mut told = Vec::new();
            for _ in 0..n {
                on(s);
                told.extend(of_type(&tick(s, &cfg, 2, 43, &[]), 1, 134));
            }
            told
        };
        // 700 m: 1 / (700 * 0.002 + 0.5) of ten a tick, a pulse in 19.
        let told = pulses(&mut s, 100);
        assert!((4..=6).contains(&told.len()), "{told:?}");
        let id = s.world.as_ref().unwrap().spawned()[1].definition.body_ids[0];
        let expected: Vec<u8> = [2u32, 0, 0, 2, id].iter().flat_map(|v| v.to_le_bytes()).collect();
        assert!(told.iter().all(|b| *b == expected), "{told:?}");
        s.physics.as_mut().unwrap().remove(1);
        s.world.as_mut().unwrap().despawn_vehicle(1).unwrap();
        assert!((4..=6).contains(&pulses(&mut s, 100).len()));
        s.physics.as_mut().unwrap().forget(1);
        pulses(&mut s, 1);
        assert!(pulses(&mut s, 40).is_empty());
    }
}
