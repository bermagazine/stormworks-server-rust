//! The world's drill rods on the server (`crate::physics::oil_rig`,
//! `reference/notes/oil.md`): each rod an object of type 73 of the world
//! (`Body::Drill`, its `drill_segments`), kept among the loose objects so
//! that who joins is told of it (event 77), moved where its body is, and
//! the requests the oil rigs' parts put to the server's own queue (105
//! weld, 106 unweld, 107 a rod for a storage, `sub_140698FF0`) handled as
//! the server handles them, with what it tells of them: 77 / 78 / 79 for
//! the objects, 175, 176 and 177, and the clamps' sound (162).

use super::*;
use crate::physics::oil_rig::RodRequest;

/// How a rod's motion is told to a peer (`sub_1405C7060`): no more often
/// than every 7 ticks, every 7 within 20 m, farther every `d / 10 + 5`.
const MOTION_MIN_AGE: u32 = 6;
const MOTION_NEAR: f64 = 20.0;

impl Sessions {
    /// Once a tick, after the world stepped: the parts' requests and
    /// events, then where the rods are now.
    pub(super) fn rod_tick(&mut self, tick: u32) {
        let Some(physics) = self.physics.as_mut() else { return };
        let (requests, told, sounds) = physics.take_rod_news();
        for event in &told {
            self.tell_everyone(event);
        }
        for at in sounds {
            self.clamp_sound(at);
        }
        for request in requests {
            self.rod_request(request);
        }
        self.move_rods(tick);
    }

    /// Event 162 `play_sfx` of a clamp, a weld or an anchor to every peer
    /// (`sub_140162550(.., 150, at, 5.0, 20.0, 1.0, 1.0, 1.0)`).
    fn clamp_sound(&mut self, at: [f64; 3]) {
        let mut body: Vec<u8> = 150u32.to_le_bytes().to_vec();
        body.extend(at.iter().flat_map(|v| v.to_le_bytes()));
        for v in [5.0f32, 20.0, 1.0, 1.0, 1.0] {
            body.extend(v.to_le_bytes());
        }
        let item = PoolItem { type_id: 162, body };
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            p.events.push(item.clone());
        }
    }

    /// One request (`sub_140698FF0`), and what is told of it.
    fn rod_request(&mut self, request: RodRequest) {
        let (Some(physics), Some(world)) = (self.physics.as_mut(), self.world.as_mut()) else { return };
        // The id a rod made by the request gets; a request that makes none
        // leaves it unused.
        let spare = match request {
            RodRequest::Storage { .. } | RodRequest::Unweld { .. } => Some(world.new_object_id() as u32),
            RodRequest::Weld { .. } => None,
        };
        let mut ids = spare.into_iter();
        let mut new_id = || ids.next().unwrap_or(u32::MAX);
        let out = physics.handle_rod_request(request, world.spawned_mut(), &mut new_id);
        let placed: HashMap<u32, ([f64; 16], i32)> = physics.rod_transforms().into_iter().map(|(id, m, n)| (id, (m, n))).collect();
        for id in &out.removed {
            if let Some(at) = self.loose.iter().position(|o| o.id as u32 == *id && o.kind() == sw_proto::object::kind::DRILL) {
                self.loose.remove(at);
                self.tell_everyone(&Event::RemoveObject { object_id: *id });
            }
        }
        for id in &out.added {
            let Some(&(transform, segments)) = placed.get(id) else { continue };
            let object = Object { lifespan: 0, ..Object::new(*id as i32, Body::Drill { segments }, transform) };
            match object.encode() {
                Ok(data) => self.tell_everyone(&Event::AddObject { object_id: *id, data }),
                Err(e) => self.warn(format!("could not encode drill rod {id}: {e}")),
            }
            self.loose.push(object);
            self.object_made(*id);
        }
        for id in &out.updated {
            let Some(&(transform, segments)) = placed.get(id) else { continue };
            let Some(object) = self.loose.iter_mut().find(|o| o.id as u32 == *id) else { continue };
            object.transform = transform;
            object.body = Body::Drill { segments };
            // Event 78 `update_object` (serializer `sub_140151640`): the id
            // and the object's blob.
            if let Ok(data) = object.encode() {
                let mut body = id.to_le_bytes().to_vec();
                body.extend((data.len() as u32).to_le_bytes());
                body.extend(&data);
                let item = PoolItem { type_id: 78, body };
                self.tell_everyone_item(&item);
            }
        }
        for event in out.told.iter().chain(&out.everyone) {
            self.tell_everyone(event);
        }
    }

    /// The rods' objects where their bodies are, and their motion told to
    /// each peer by distance (event 129, or 131 for a rod a part holds).
    fn move_rods(&mut self, tick: u32) {
        let Some(physics) = self.physics.as_ref() else { return };
        let placed = physics.rod_transforms();
        if placed.is_empty() {
            return;
        }
        for (id, transform, segments) in &placed {
            if let Some(object) = self.loose.iter_mut().find(|o| o.id as u32 == *id) {
                object.transform = *transform;
                object.body = Body::Drill { segments: *segments };
            }
        }
        let views: Vec<(usize, Option<[f64; 3]>)> = self.peers.iter().enumerate().filter(|(_, p)| p.state == PeerState::Loaded && p.update_at.is_some()).map(|(i, p)| (i, Self::rod_view_of(p))).collect();
        for (id, m, _) in placed {
            let position = [m[12], m[13], m[14]];
            let rotation = sw_core::tile_scene::quaternion_of(&m);
            let grounded = physics.rod_grounding(id);
            for &(i, view) in &views {
                let peer_id = self.peers[i].peer_id;
                let last = self.rods_told.get(&(id, peer_id)).copied().unwrap_or(0);
                let age = tick.wrapping_sub(last);
                let d = view.map_or(0.0, |v| dist(v, position));
                if age > MOTION_MIN_AGE && (d < MOTION_NEAR || age as i64 > (d / 10.0) as i64 + 5) {
                    self.rods_told.insert((id, peer_id), tick);
                    // 131 when a part holds it (the motion record's
                    // vehicle `+136` set), 130 otherwise.
                    let event = match grounded {
                        Some((vehicle_id, body_id, local)) if vehicle_id != 0 => Event::SetDynamicMotionStateGroundedVehicle { object_id: id, tick, position, rotation, vehicle_id, body_id, local },
                        _ => Event::SetDynamicMotionState { object_id: id, tick, position, rotation },
                    };
                    send_event(&mut self.peers[i], &event, &mut self.log);
                }
            }
        }
    }

    fn rod_view_of(p: &Peer) -> Option<[f64; 3]> {
        p.view_or_character()
    }
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}
