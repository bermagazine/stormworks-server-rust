//! Hands on handles: request 16 `attach_to_handle`
//! (`reference/notes/relay_events.md`, "16 attach_to_handle"). The original
//! relays it to everybody as event 17 (done by `relay`), and every process,
//! the server's too, applies the event: the server's net tick
//! `sub_1406AC6E0` calls the event handler `sub_1406A2AD0` at 0x1406ACED3
//! (the other caller, `sub_1406AF050`, is the client's frame), whose case
//! calls `sub_1405F63D0` at 0x1406A40CE with the event's `+40` (which
//! hand), `+41` (attach) and `+42` (a flag) as its last three arguments
//! (bytes at 0x1406A4093..0x1406A40A9). A hand takes what a hand can take
//! at a cell of a vehicle's body - a handle, a connector or a Mag-All
//! (`sw_core::logic::misc::Hold`) - letting go of what it held
//! (`sub_14044CBC0`, `sub_14044CD90`), or lets go (`sub_14044CD10`,
//! `sub_14044CEE0`). A handle's output is on while any hand holds it
//! (`sub_1402E2A90`). What the hand holds is pulled toward it every tick,
//! by the flag stored at the character's `+610` / `+611` too
//! (`crate::physics::carrying`, v1.15.33 `sub_14062F410`), and who joins is
//! told in the character's `attach_state`.

use super::carrying::hand_of;
use super::*;
use sw_proto::object::VehicleAttachment;

impl Sessions {
    /// `u32` vehicle, `u32` body index, three `u32` voxel, `bool` attach,
    /// `bool` flag (the character's `+610` / `+611`), `bool` first hand.
    pub(super) fn attach_to_handle(&mut self, index: usize, body: &[u8]) {
        // The event is applied only for a peer with a character.
        if body.len() < 23 {
            return;
        }
        let Some(character) = self.peers[index].character.as_ref().map(|c| c.id as u32) else { return };
        let peer = self.peers[index].peer_id;
        let word = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("4 bytes"));
        let (vehicle_id, at) = (word(0), word(4));
        let voxel = [word(8) as i32, word(12) as i32, word(16) as i32];
        let (attach, flag, first) = (body[20] != 0, body[21] != 0, body[22] != 0);
        if !attach {
            return self.hands_off(character, Some(first));
        }
        // What the character holds is written down as the event says, part
        // or no part (v1.15.33 `sub_14064B340`).
        if let Some(attach) = self.attach_state(character) {
            *hand_of(attach, first) = VehicleAttachment { vehicle_id: vehicle_id as i32, body_index: at as i32, voxel_position: voxel, is_attached: true };
        }
        let Some(world) = self.world.as_mut() else { return };
        // Taking: nothing more happens unless a hand can take something
        // there, which is then held by its own cell (`sub_1404A07B0`).
        let Some(cell) = world.spawned().iter().find(|v| v.id == vehicle_id).and_then(|v| v.logic.as_ref()).and_then(|l| l.handle_place(at, voxel)) else { return };
        for vehicle in world.spawned_mut() {
            if let Some(logic) = vehicle.logic.as_mut() {
                logic.let_go(peer, Some(first));
                if vehicle.id == vehicle_id {
                    logic.grab(at, voxel, peer, first, flag);
                }
            }
        }
        if let Some(physics) = self.physics.as_mut() {
            physics.take_handle(character, first, vehicle_id, at, cell, flag);
        }
        if let Some(attach) = self.attach_state(character) {
            hand_of(attach, first).voxel_position = cell;
            // The other hand lets go of the same part.
            let mine = *hand_of(attach, first);
            if *hand_of(attach, !first) == mine {
                *hand_of(attach, !first) = VehicleAttachment::default();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::carrying::tests::stand;
    use super::super::tests::{built, driving, of_type, request, tick, two_in_the_world};
    use super::*;
    use sw_core::definition::{ComponentDefinition, Voxel};

    /// A hand on a vehicle's handle pulls the vehicle toward it, tells
    /// everybody of each push (event 51), and lets go out of reach.
    #[test]
    fn a_held_handle_pulls_its_vehicle() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let mut catalog = driving();
        let voxels = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("handle", ComponentDefinition { class: 22, mass: 1.0, voxels, ..Default::default() });
        let parts = [("01_block", 0, "", [0, 0, 0], ""), ("handle", 0, "", [1, 0, 0], "")];
        let definition = Definition::parse(&built(&parts, &[]), Some(&mut catalog)).unwrap();
        s.spawn_vehicle("raft", definition, Transform { pos: [0.0, 50.0, 0.0], ..Transform::default() }).unwrap();
        s.stream_now();
        let character = s.peers[1].character.as_mut().unwrap();
        character.transform[12..15].copy_from_slice(&[3.0, 50.0, 0.0]);
        let character = character.id as u32;
        tick(&mut s, &cfg, 2, 43, &[]);
        let ask = |attach: bool| {
            let mut body: Vec<u8> = [1u32, 0, 1, 0, 0].iter().flat_map(|v| v.to_le_bytes()).collect();
            body.extend([u8::from(attach), 0, 1]);
            request(2, vec![Request::Other { type_id: 16, body }])
        };
        let x = |s: &Sessions| s.world().unwrap().spawned()[0].transform.pos[0];
        let before = x(&s);
        let mut told: Vec<Vec<u8>> = of_type(&tick(&mut s, &cfg, 2, 43, &[ask(true)]), 1, 51);
        let hand = s.attach_state(character).unwrap().vehicle_handle_right;
        assert_eq!((hand.vehicle_id, hand.body_index, hand.voxel_position, hand.is_attached), (1, 0, [1, 0, 0], true));
        for _ in 0..20 {
            // The hand stays level with the falling vehicle.
            let y = s.world().unwrap().spawned()[0].transform.pos[1];
            stand(&mut s, [3.0, y, 0.0]);
            told.extend(of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 51));
        }
        assert!(told.len() >= 20, "{}", told.len());
        // Vehicle 1, body 0, and a force toward the hand (+x).
        assert_eq!(told[1][..8], [1, 0, 0, 0, 0, 0, 0, 0]);
        assert!(f32::from_le_bytes(told[1][8..12].try_into().unwrap()) > 0.0);
        assert!(x(&s) > before + 0.05, "{} from {before}", x(&s));
        // Let go: no more pushes.
        tick(&mut s, &cfg, 2, 43, &[ask(false)]);
        assert!(!s.attach_state(character).unwrap().vehicle_handle_right.is_attached);
        assert!(of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 51).is_empty());
        // Taken again, and out of reach: it lets go by itself.
        tick(&mut s, &cfg, 2, 43, &[ask(true)]);
        assert!(s.attach_state(character).unwrap().vehicle_handle_right.is_attached);
        let y = s.world().unwrap().spawned()[0].transform.pos[1];
        stand(&mut s, [13.0, y, 0.0]);
        (0..3).for_each(|_| drop(tick(&mut s, &cfg, 2, 43, &[])));
        assert!(!s.attach_state(character).unwrap().vehicle_handle_right.is_attached);
    }
}
