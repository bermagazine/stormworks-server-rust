//! The fires of vehicles on the server's own copy
//! (`reference/notes/damage_weapons.md` 2, `sw_core::fire`).
//!
//! Every peer runs the fires of its copy of a vehicle from the same state;
//! the host's hidden peer is one of them. What the server's copy does
//! that others see: components that burn get the damage 1 (told to the
//! addons with `onVehicleDamaged`, written into the state), and when its
//! copy of a body stops burning it asks itself to put the body out
//! (request 91), which goes to everybody as event 152 and clears that
//! body's fire on every peer. A client that sees its copy go out sends
//! the same request; the server passes it on and clears its copy
//! (`extinguish_body_fire`).

use sw_core::fire::{Flat, Water};

use super::*;

impl Sessions {
    /// After the vehicles' logic: a tick of the fire of every body that
    /// burns (the end of the body's tick, `sub_1403AAAE0`, and what
    /// follows it, `sub_1403CBF60`).
    pub(super) fn fire_step(&mut self) {
        let vehicle_damage = self.world.as_ref().and_then(|w| w.settings()).is_some_and(|s| s.vehicle_damage);
        let (Some(world), Some(physics)) = (self.world.as_mut(), self.physics.as_mut()) else { return };
        let mut damaged = Vec::new();
        let mut out = Vec::new();
        for vehicle in world.spawned_mut() {
            let Some(logic) = vehicle.logic.as_mut() else { continue };
            // A broken part sets nothing alight in an invulnerable one.
            if vehicle.record.invulnerable {
                logic.spare_from_fire();
            }
            if !logic.fires().any() {
                continue;
            }
            let Some(frames) = physics.frames_of(vehicle.id) else { continue };
            let plans = &vehicle.definition.component_plans;
            let physics = &*physics;
            // The patch of the sea over the box of the body's components
            // (`body+3832`, made over the body's box by `sub_140209C70`).
            let mut sea = |body: u32, frame: &sw_core::drive::BodyFrame| -> Box<dyn Water> {
                let cells = plans.get(body as usize).map(|p| p.iter().map(|c| c.position).collect::<Vec<_>>()).unwrap_or_default();
                let (mut low, mut high) = ([f64::MAX; 3], [f64::MIN; 3]);
                for cell in cells {
                    for corner in 0..8 {
                        let at = [0, 1, 2].map(|i| (f64::from(cell[i]) + if corner >> i & 1 == 0 { -0.5 } else { 0.5 }) * 0.25);
                        let w = sw_core::fire::Place::world(frame, at);
                        for i in 0..3 {
                            low[i] = low[i].min(w[i]);
                            high[i] = high[i].max(w[i]);
                        }
                    }
                }
                match frame.waters {
                    sw_core::drive::Waters::Level(level) => return Box::new(Flat(level)),
                    sw_core::drive::Waters::Sea => return Box::new(Flat(0.0)),
                    sw_core::drive::Waters::Patch => {}
                }
                match physics.sea_patch(low, high) {
                    Some(patch) if low[0] <= high[0] => Box::new(patch),
                    _ => Box::new(Flat(0.0)),
                }
            };
            let tick = logic.fire_tick(&frames, &vehicle.definition.centres, vehicle_damage, &mut sea);
            if !tick.changed.is_empty() {
                damaged.push((vehicle.id, tick.changed));
            }
            for body in tick.out {
                out.push((vehicle.id, vehicle.definition.body_ids.get(body as usize).copied().unwrap_or(body)));
            }
        }
        for (vehicle_id, changed) in damaged {
            self.vehicle_damaged(vehicle_id, changed);
        }
        self.flush_damaged();
        // Request 91 from the server's own peer (0x1403A2BBA: onto the
        // peer's queue `a9+832`): event 152 to everybody, and its copy put
        // out.
        for (vehicle_id, body_id) in out {
            let mut body = vehicle_id.to_le_bytes().to_vec();
            body.extend_from_slice(&body_id.to_le_bytes());
            self.extinguish_body_fire(&body);
            if let Some((item, _)) = crate::relay::event(91, 0, None, &body) {
                self.tell_everyone_item(&item);
            }
        }
    }

    /// Event 152 `extinguish_vehicle_body_fire` on the server's copy
    /// (case 0x1406A86EF: the vehicle, the body whose `unique_id` it names,
    /// `sub_1403B9040`).
    pub(super) fn extinguish_body_fire(&mut self, body: &[u8]) {
        let Some(words) = body.get(..8) else { return };
        let vehicle_id = u32::from_le_bytes(words[..4].try_into().expect("4 bytes"));
        let body_id = u32::from_le_bytes(words[4..8].try_into().expect("4 bytes"));
        let Some(vehicle) = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)) else { return };
        let Some(index) = vehicle.definition.body_ids.iter().position(|id| *id == body_id) else { return };
        if let Some(logic) = vehicle.logic.as_mut() {
            logic.extinguish(index as u32);
        }
    }
}
