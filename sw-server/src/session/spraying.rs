//! What sprays on the server (`sw_core::spray`): the nozzles and fluid
//! cannons of the vehicles, a swivel's blowout, the fire extinguishers and
//! hoses in the characters' hands, and the fires their drops put out.
//!
//! Every peer flies its own drops. A client puts out the fires of the
//! vehicles' bodies on its copy, and so does the server on its own; the
//! first copy to be out asks for event 152 for everybody (request 91,
//! `session::burning`). The fires of the world only the host puts out,
//! and tells everybody (event 84).
//!
//! The dedicated server never draws (its loop, v1.15.33 `main`, calls the
//! game's tick and not its drawing), and what a character has in its hand
//! gets its place only where it is drawn (`sub_1405B1300` writes
//! `entity+8040`): on the server that place stays the origin of the world.
//! So the server's copy of a hose sprays there, and a hose puts out
//! vehicles, by the clients' copies, but not fires of the world. A fire
//! extinguisher goes by the character's own place and look and does both.
//! Kept as it is.

use std::collections::BTreeMap;

use sw_core::fluid::{air_temperature, outside, sea_temperature, Volume};
use sw_core::hash::HashSet;
use sw_core::logic::hook;
use sw_core::prof::{zone, Zone};
use sw_core::spray::{Sprayed, Sprays, FARTHEST, LEAST};
use sw_script::addon::Arg;

use super::*;
use crate::character::{EXTINGUISHER, HOSE};
use crate::physics::{extinguisher, VehicleHit};
use crate::vehicle::Vehicle;

/// What sprays: each body's drops (`body+1576`) by vehicle and body, and
/// the scene's (`scene+25304`), whose mouths are the characters.
#[derive(Debug, Default)]
pub(super) struct Spraying {
    pub(super) bodies: BTreeMap<(u32, u32), Sprays>,
    pub(super) hands: Sprays,
}

/// Where the server's copy of a hose sprays from (a tenth of a metre
/// before the hand's place, the origin) and which way (its z).
const HOSE_MOUTH: [f64; 3] = [0.0, 0.0, 0.100_000_001_490_116_1];

/// What a compartment of a vehicle holds.
fn volume_of(vehicles: &mut [Vehicle], (vehicle, room): (u32, usize)) -> Option<&mut Volume> {
    let logic = vehicles.iter_mut().find(|v| v.id == vehicle)?.logic.as_mut()?;
    logic.drive_mut().fluids.compartments.get_mut(room).map(|c| &mut c.v)
}

impl Sessions {
    /// Where something burns that drops can put out: the lit fires of the
    /// world, the burning trees and the vehicles with a burning body.
    fn burning_places(&self) -> Vec<[f64; 3]> {
        let mut places: Vec<[f64; 3]> = self.world_fires.fires.iter().filter(|f| f.lit).map(|f| f.position).collect();
        let forest = &self.woods.forest;
        places.extend(forest.burning().flat_map(|c| c.alight.iter().map(|&t| c.stands(t))));
        places.extend(forest.felled().iter().filter(|f| f.state[0] != 0).map(|f| f.at));
        if let Some(world) = &self.world {
            places.extend(world.spawned().iter().filter(|v| v.logic.as_ref().is_some_and(|l| l.fires().any())).map(|v| v.transform.pos));
        }
        places
    }

    /// The hand-held drops fly, in the world step after the fire manager's
    /// tick (`sub_140269D30` on `scene+25304`), and what they met on a
    /// vehicle is put out.
    pub(super) fn hand_drops_step(&mut self) {
        if !self.spraying.hands.moves() {
            return;
        }
        let _z = zone(Zone::Drops);
        let places = self.burning_places();
        let Some(physics) = &self.physics else { return };
        let hands = &mut self.spraying.hands;
        let near = places.iter().any(|p| hands.within(*p, FARTHEST));
        let mut hits = Vec::new();
        hands.tick(near, &mut |from, to| physics.spray_ray(from, to), &mut hits);
        self.put_out_met(&hits);
    }

    /// The fires of the world after their tick: every drop near a lit one
    /// takes from it, the bodies' first; those that lost by it or are out
    /// are told to everybody (event 84 `sync_fire_magnitude`: the object,
    /// its magnitude, whether it is lit).
    pub(super) fn douse_world_fires(&mut self) {
        if self.world_fires.fires.is_empty() {
            return;
        }
        let _z = zone(Zone::Drops);
        let Spraying { bodies, hands } = &mut self.spraying;
        let mut out = Vec::new();
        let told = self.world_fires.douse(&mut |fire| {
            for sprays in bodies.values_mut().chain([&mut *hands]) {
                if sprays.douse(fire) {
                    out.push(fire.position);
                }
            }
        });
        for t in told {
            let mut body = (t.object as u32).to_le_bytes().to_vec();
            body.extend_from_slice(&t.magnitude.to_le_bytes());
            body.push(u8::from(t.lit));
            self.tell_everyone_item(&PoolItem { type_id: 84, body });
        }
        // `sub_140531170`: where drops took the last of a fire; one that
        // died down by itself is not told to the addons.
        for at in out {
            self.addon_event("onFireExtinguished", at.map(Arg::Num).to_vec());
        }
    }

    /// After the vehicles' logic: what their nozzles threw out goes into
    /// their bodies' drops, a nozzle that threw nothing leaves its stream,
    /// and the drops fly. What they met.
    pub(super) fn spray_step(&mut self) -> Vec<VehicleHit> {
        let _z = zone(Zone::Drops);
        let mut hits = Vec::new();
        let (Some(world), Some(physics)) = (self.world.as_mut(), self.physics.as_mut()) else { return hits };
        let gushes = physics.take_gushes();
        let mut thrown: Vec<(u32, Sprayed)> = Vec::new();
        for v in world.spawned_mut() {
            if let Some(logic) = v.logic.as_mut() {
                thrown.extend(logic.drive_mut().fluids.take_sprayed().into_iter().map(|s| (v.id, s)));
            }
        }
        let bodies = &mut self.spraying.bodies;
        if thrown.is_empty() && gushes.is_empty() && bodies.is_empty() {
            return hits;
        }
        let mut rand = sw_core::fish::crt_rand;
        for (vehicle, s) in &thrown {
            let velocity = s.velocity(&mut rand);
            bodies.entry((*vehicle, s.body)).or_default().emit(s.component, s.at, velocity, &mut rand);
        }
        for g in &gushes {
            // One more `rand()` for the colour.
            rand();
            bodies.entry((g.vehicle, g.body)).or_default().gush(g.mouth, g.at, g.velocity, &mut rand);
        }
        let throwing: HashSet<(u32, u32, u32)> = thrown.iter().map(|(v, s)| (*v, s.body, s.component)).chain(gushes.iter().map(|g| (g.vehicle, g.body, g.mouth))).collect();
        // A body's drops go with it.
        let world: &World = world;
        bodies.retain(|(vehicle, body), sprays| {
            sprays.stop(&|component| throwing.contains(&(*vehicle, *body, component)));
            !sprays.is_empty() && world.spawned().iter().any(|v| v.id == *vehicle)
        });
        if !bodies.values().any(Sprays::moves) {
            return hits;
        }
        let places = self.burning_places();
        let Some(physics) = &self.physics else { return hits };
        for sprays in self.spraying.bodies.values_mut().filter(|s| s.moves()) {
            let near = places.iter().any(|p| sprays.within(*p, FARTHEST));
            sprays.tick(near, &mut |from, to| physics.spray_ray(from, to), &mut hits);
        }
        hits
    }

    /// Where drops met vehicles, what burns there goes out (v1.15.33
    /// `sub_1403F85A0`).
    pub(super) fn put_out_met(&mut self, hits: &[VehicleHit]) {
        for hit in hits {
            let Some(place) = self.contact_place(hit) else { continue };
            let vehicle = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == hit.vehicle_id));
            if let Some(logic) = vehicle.and_then(|v| v.logic.as_mut()) {
                logic.put_out_near(place.body, hit.grid.map(|v| v as f32));
            }
        }
    }

    /// The tick of what the characters hold, as far as it sprays (v1.15.33
    /// `sub_14063F630`, for each of them - players or not - at the end of
    /// the game's tick, `sub_140613750`): a fire extinguisher that is on,
    /// in whatever slot, and a hose that is on, in the hand and on a rope.
    /// Its charge is its owner's client's to count. Who sprays nothing
    /// leaves the stream.
    pub(super) fn hand_spray_step(&mut self) {
        // Whose, whether it is a hose, and what an extinguisher throws.
        let mut holders = Vec::new();
        let players = self.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| p.character.as_ref());
        for c in players.chain(&self.loose) {
            let Body::Character { character, .. } = &c.body else { continue };
            let id = c.id as u32;
            for (i, item) in character.inventory.items.iter().enumerate().filter(|(_, item)| item.is_active) {
                match item.item {
                    // One without a body stands still where its object is.
                    EXTINGUISHER => {
                        let thrown = self.physics.as_ref().map(|p| p.extinguisher(id).unwrap_or_else(|| extinguisher(character.orientation, [0.0; 3], c.position())));
                        holders.push((id, false, thrown));
                    }
                    HOSE if item.uses != 0 && character.inventory.active_item_index == i as i32 + 1 => holders.push((id, true, None)),
                    _ => {}
                }
            }
        }
        if holders.is_empty() && !self.spraying.hands.moves() {
            return;
        }
        let mut rand = sw_core::fish::crt_rand;
        let mut spraying = Vec::new();
        for (id, hose, thrown) in holders {
            if let Some(physics) = self.physics.as_mut().filter(|_| !hose) {
                physics.extinguisher_kicks(id);
            }
            if let Some((at, velocity)) = if hose { self.hose_lets_out(id) } else { thrown } {
                self.spraying.hands.emit(id, at, velocity, &mut rand);
                spraying.push(id);
            }
        }
        self.spraying.hands.stop(&|id| spraying.contains(&id));
    }

    /// The compartment a place is in, of the first body in the world that
    /// has one there: the vehicle, and its index in the vehicle's fluids
    /// (v1.15.33 `sub_1404962A0`, each tick for every character, `+504`;
    /// `sub_1403F3700`).
    fn room_at(&self, place: [f64; 3]) -> Option<(u32, usize)> {
        for v in self.world.as_ref()?.spawned() {
            let Some(logic) = &v.logic else { continue };
            for (body, centre) in v.definition.centres.iter().enumerate() {
                let (at, [x, y, z, w]) = v.pose(body);
                let from = crate::vehicle::rotate([-x, -y, -z, w], [0, 1, 2].map(|k| place[k] - at[k]));
                let cell = sw_core::damage::voxel([0, 1, 2].map(|k| from[k] as f32 + centre[k]));
                if let Some(room) = logic.drive().fluids.compartment_at(body as u32, cell) {
                    return Some((v.id, room));
                }
            }
        }
        None
    }

    /// A tick of the hose in a character's hand: what its hook's island
    /// lets out, into the compartment its holder stands in or else the
    /// open, and the throw that gives: none for 0.001 of liquid or less,
    /// else the root of the liquid times up to 16 with the pressure.
    fn hose_lets_out(&mut self, character: u32) -> Option<([f64; 3], [f32; 3])> {
        let physics = self.physics.as_ref()?;
        let (vehicle, index) = physics.hose_of(character)?;
        let field = self.sky.weather.field(0.0, 0.0);
        let mut around = outside(0.0, physics.water_height(0.0, 0.0), air_temperature(field, 0.0), sea_temperature(field, 0.0), self.oil_spill.at([0.0; 3]));
        let room = physics.character_position(character).and_then(|at| self.room_at(at));
        let vehicles = self.world.as_mut()?.spawned_mut();
        if let Some(inside) = room.and_then(|room| volume_of(vehicles, room)) {
            around = *inside;
        }
        let logic = vehicles.iter_mut().find(|v| v.id == vehicle)?.logic.as_mut()?;
        let h = logic.hooks().get(index as usize)?;
        let [first, second] = h.fluid;
        let slot = if h.subtype == hook::subtypes::HOSE_PULLEY && h.partners[0].is_some() { second } else { first };
        let fluids = &mut logic.drive_mut().fluids;
        let went = fluids.let_out(slot, &mut around)?;
        let inner = fluids.pressure(first);
        if let Some(inside) = room.and_then(|room| volume_of(vehicles, room)) {
            *inside = around;
        }
        let liquid = if went.total > 0.0 { went.liquid() } else { 0.0 };
        if !(liquid > LEAST) {
            return None;
        }
        let hard = (liquid - LEAST).powf(0.5);
        let pressure = ((inner - around.level()) * 4.0).max(0.0).min(2.0);
        Some((HOSE_MOUTH, [0.0, 0.0, hard * pressure * 8.0]))
    }
}
