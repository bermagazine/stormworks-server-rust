//! Where the drill rods, the animals of the sea and the creatures are, as
//! the host tells its players after every tick (v1.15.33 `sub_14061C0F0`,
//! called behind the sender of message 18): event 129
//! `set_dynamic_motion_state`, or 130 of one that stands on a vehicle (of a
//! rod: that a part holds).
//!
//! The players' copies do not move by themselves. A creature's trunk is a
//! kinematic body there that meets nothing (`sub_14046E230`, the branch
//! without `byte_140B12689`): without these events it hangs where it was
//! made, whatever 170 says it is up to.

use super::*;

/// No more often than every 7 ticks.
const LEAST_AGE: u32 = 6;
/// Within this, metres, that often; farther every `d / 10 + 5` ticks.
const NEAR: f64 = 20.0;

/// One of them (the entity's record at `+632`, an animal's at `+648`).
struct Moving {
    id: u32,
    transform: [f64; 16],
    /// Its vehicle, body and place there.
    on: Option<(u32, u32, [f32; 3])>,
    /// An animal's scale (`+640`) is taken off its distance.
    size: f64,
}

impl Sessions {
    pub(super) fn tell_objects_motion(&mut self, tick: u32) {
        let Some(physics) = self.physics.as_ref() else { return };
        let rods = physics.rod_transforms().into_iter().map(|(id, transform, _)| Moving { id, transform, on: physics.rod_grounding(id), size: 0.0 });
        let animals = physics.animals.iter().filter_map(|a| Some(Moving { id: a.id, transform: physics.animal_transform(a.id)?, on: None, size: f64::from(a.animal.scale) }));
        let creatures = physics.creatures.iter().filter_map(|c| Some(Moving { id: c.id, transform: physics.creature_transform(c.id)?, on: physics.creature_stands_on(c), size: 0.0 }));
        let moving: Vec<Moving> = rods.chain(animals).chain(creatures).collect();
        if moving.is_empty() {
            self.motion_told.clear();
            return;
        }
        let views: Vec<(usize, u16, Option<[f64; 3]>)> =
            self.peers.iter().enumerate().filter(|(_, p)| p.state == PeerState::Loaded && p.update_at.is_some()).map(|(i, p)| (i, p.peer_id, p.view_or_character())).collect();
        // The records go with the entity and with the player.
        if self.motion_told.len() > moving.len() * views.len() {
            let here: std::collections::HashSet<u32> = moving.iter().map(|m| m.id).collect();
            self.motion_told.retain(|(id, peer), _| here.contains(id) && views.iter().any(|v| v.1 == *peer));
        }
        for Moving { id, transform: m, on, size } in moving {
            let position = [m[12], m[13], m[14]];
            let mut rotation = None;
            for &(i, peer, view) in &views {
                let age = tick.wrapping_sub(self.motion_told.get(&(id, peer)).copied().unwrap_or(0));
                let far = view.map_or(0.0, |v| [0, 1, 2].map(|k| (v[k] - position[k]).powi(2)).iter().sum::<f64>().sqrt()) - size;
                if age <= LEAST_AGE || far >= NEAR && age <= sw_script::addon::cvt64(far / 10.0).wrapping_add(5) {
                    continue;
                }
                self.motion_told.insert((id, peer), tick);
                let rotation = *rotation.get_or_insert_with(|| sw_core::tile_scene::quaternion_of(&m));
                let event = match on {
                    Some((vehicle_id, body_id, local)) if vehicle_id != 0 => {
                        Event::SetDynamicMotionStateGroundedVehicle { object_id: id, tick, position, rotation, vehicle_id, body_id, local }
                    }
                    _ => Event::SetDynamicMotionState { object_id: id, tick, position, rotation },
                };
                send_event(&mut self.peers[i], &event, &mut self.log);
            }
        }
    }
}
