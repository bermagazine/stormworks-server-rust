//! Request 28 `edit_vehicle` (`u32@16` vehicle id): a player asks to take
//! his vehicle back into the workbench it was spawned from and edit it
//! (`sub_140698FF0` case 0x1C -> `sub_1406018E0`, v1.15.27).
//!
//! The original, in its order:
//! * nothing unless the sender has a character, the vehicle has a record
//!   and a loaded container (state 5) with bodies, not marked for removal
//!   and not held (`sub_1403D7040`);
//! * nothing unless the record is editable (`V+214`) and its group keeps a
//!   workbench (`G+24` the area's name, not empty);
//! * the tile of the place the group keeps (`G+40`, `G+56`), the area of
//!   that name on it (an edit area); nothing without;
//! * nothing unless the area is larger than a quarter of the vehicle's
//!   voxel box on each axis (`sub_1403D00B0`; in voxels, so a quarter of
//!   them is metres) and the vehicle's record within 250 m of it in x and z
//!   (`(float)dz^2 + (float)dx^2 < 62500`);
//! * nothing if any vehicle of the group is held;
//! * every vehicle of the group: fires out (`sub_1403B9040`), its ropes
//!   (`sub_14042F3B0`), Lua `onVehicleDespawn(id, sender)`, marked for
//!   removal, paid back (`sub_1405FD1D0`), removed (`sub_1405E2E80`);
//! * the group's document, written in binary and packed;
//! * the first interactable of `interact_type` 2 of the tile that names
//!   the area: a metre off its side is where the player goes. Without one
//!   nothing more is sent - the vehicle is gone all the same (the
//!   original's);
//! * to every peer in the game: event 98 `set_currency` (not the host's
//!   own), `s2c_use_workbench` (message 13) to the sender with that place,
//!   the area's number and the document, and event 85
//!   `teleport_player(sender, place, false)` to everybody, the sender too.
//!
//! Held (`sub_1403D7040`): somebody sits in a seat of it (vtable +80 is a
//! seat's, `+328` / `+336` who) or is on one of its ladders (vtable +152,
//! `+184 -> +120`; not ported, see `Sessions::group_held`).
//!
//! Not ported: the ropes and the host's own keypad and popups (`a1+163`,
//! `+171`, `+172`). The document given back is the one the client spawned
//! the vehicle from, as the workbench port does.

use super::*;

/// How far the vehicle may be from its workbench's area, squared, in x and
/// z (`sub_1406018E0`: `< 62500.0` in f32).
const NEAR_SQUARED: f32 = 62500.0;

impl Sessions {
    pub(super) fn edit_vehicle(&mut self, index: usize, body: &[u8]) {
        let label = self.peers[index].label();
        // A body cut short reads as vehicle 0, which there is not.
        let id = body.get(..4).map_or(0, |b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
        if self.peers[index].character.is_none() {
            return;
        }
        let refused = |why: &str| format!("{label} asked to edit vehicle {id}: {why}");
        // The original looks at the vehicle here and at its whole group
        // below; nothing is answered either way.
        let group = self.world.as_ref().map_or_else(Vec::new, |world| world.group_of(id));
        if self.group_held(&group) {
            return self.info(refused("somebody sits in it"));
        }
        let Some(world) = &self.world else { return };
        let Some(vehicle) = world.spawned().iter().find(|v| v.id == id) else {
            // A client asks again until it is answered: one taken already
            // is no longer there.
            let text = refused("it is not loaded");
            return self.log.push(Entry::new(Level::Debug, text));
        };
        if vehicle.definition.bodies.is_empty() {
            return;
        }
        let Some(from) = vehicle.workbench.as_ref().filter(|w| vehicle.record.editable && !w.area.is_empty()) else {
            return self.info(refused("it is not editable or keeps no workbench"));
        };
        let (area, place) = (from.area.clone(), from.place);
        let bounds = vehicle.definition.voxel_bounds();
        let record_at = vehicle.frame().pos;
        let mut packed = from.packed.to_vec();
        let Some((bench_size, bench_at, bench_beside, bench_number)) = self
            .tiles
            .as_mut()
            .and_then(|tiles| tiles.workbench(place, &area))
            .map(|bench| (bench.size, bench.at, bench.beside, bench.number))
        else {
            let name = String::from_utf8_lossy(&area);
            return self.info(refused(&format!("its workbench {name:?} is not on a loaded tile")));
        };
        let fits = f64::from(bench_size[0]) > (bounds[3] - bounds[0]) * 0.25
            && f64::from(bench_size[1]) > (bounds[4] - bounds[1]) * 0.25
            && f64::from(bench_size[2]) > (bounds[5] - bounds[2]) * 0.25;
        if !fits {
            let [w, h, d] = [0, 1, 2].map(|k| bounds[3 + k] - bounds[k]);
            let [x, y, z] = bench_size;
            return self.info(refused(&format!("it is larger than its workbench (its voxels {w} x {h} x {d} apart, a quarter of them more than the area's {x} x {y} x {z})")));
        }
        let (dz, dx) = (bench_at[2] - record_at[2], bench_at[0] - record_at[0]);
        if (dz * dz) as f32 + (dx * dx) as f32 >= NEAR_SQUARED {
            return self.info(refused("it is more than 250 m from its workbench"));
        }
        let sender = self.peers[index].peer_id;
        let infinite_money = self.world.as_ref().and_then(World::settings).is_some_and(|settings| settings.infinite_money);
        let mut refund = 0u32;
        for &one in &group {
            match self.return_workbench_vehicle(one) {
                Ok((paid, returned)) => {
                    if !infinite_money {
                        refund = refund.wrapping_add(paid);
                    }
                    if one == id {
                        if let Some(returned) = returned {
                            packed = returned;
                        }
                    }
                }
                Err(error) => {
                    self.warn(format!("vehicle {one}: could not return its contents to the workbench: {error}"));
                    return;
                }
            }
        }
        for some in group.chunks(at_once(group.len())) {
            for &one in some {
                if let Some(logic) = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == one)).and_then(|v| v.logic.as_mut()) {
                    logic.extinguish_all();
                }
            }
            for one in self.despawn_vehicles(some, i64::from(sender)) {
                self.info(format!("{label} took vehicle {one} back into workbench {bench_number} to edit it"));
            }
        }
        let Some(beside) = bench_beside else {
            return self.info(format!("{label}: workbench {bench_number} has no workbench interactable: the editor is not opened"));
        };
        let currency = self.set_currency(i64::from(self.money.wrapping_add(refund)), None);
        let [x, y, z] = beside;
        self.info(format!("{label} is put beside workbench {bench_number} at ({x:.2}, {y:.2}, {z:.2})"));
        let teleport: Vec<u8> = [&sender.to_le_bytes()[..], &beside.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>(), &[0]].concat();
        let teleport = PoolItem { type_id: 85, body: teleport };
        let mut position = [0u8; 24];
        for (bytes, v) in position.chunks_exact_mut(8).zip(beside) {
            bytes.copy_from_slice(&v.to_le_bytes());
        }
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            send_event(p, &currency, &mut self.log);
            if p.peer_id == sender {
                p.queue.push(Message::UseWorkbench(UseWorkbench { peer_id: sender, position, zone_id: bench_number, vehicle: packed.clone() }));
            }
            p.events.push(teleport.clone());
        }
        // The host's own peer applies event 85 too (`sub_14015EF20` is
        // queued for every peer of the list, the host's among them).
        self.host_teleport(sender, beside);
    }
}
