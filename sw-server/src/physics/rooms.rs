//! The closed compartments of the vehicles, as water is asked for: a place
//! in one has the compartment's own water, whatever the sea does outside.
//! The world's tick gathers the water objects (`body+1848`) of every body of
//! every vehicle (`sub_1404596F0`) and hands the list to the ropes, the
//! loose objects, the characters, the creatures and animals, the fish and
//! the shots; each asks them one by one (`sub_14039FDE0`, `sub_1403F3700` in
//! v1.15.33) and the sea only when none has the place. So a rope that hangs
//! in a dry hull does not float, however deep under the sea's surface the
//! hull is.

use super::Physics;
use crate::vehicle::Vehicle;
use sw_core::animal::Water;
use sw_core::drive::BodyFrame;
use sw_core::fluid::{Volume, CO2, OXYGEN};

/// One body with compartments: its vehicle's place in the world's list,
/// itself, where its grid is, and the box around its compartments' cells.
struct Hull {
    vehicle: usize,
    id: u32,
    body: u32,
    frame: BodyFrame,
    low: [i32; 3],
    high: [i32; 3],
    /// The square of a distance from the grid's origin that nothing of the
    /// box is beyond.
    reach: f64,
}

impl Hull {
    fn level(&self, vehicles: &[Vehicle], index: usize) -> Option<f32> {
        vehicles.get(self.vehicle)?.logic.as_ref()?.level_of(index, &self.frame)
    }
}

/// Which compartment: the vehicle and the compartment's place among all of
/// the vehicle's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct RoomId {
    pub vehicle: u32,
    pub index: usize,
}

impl RoomId {
    /// What is in it.
    pub(super) fn contents(self, vehicles: &[Vehicle]) -> Option<&Volume> {
        let logic = vehicles.iter().find(|v| v.id == self.vehicle)?.logic.as_ref()?;
        Some(&logic.drive().fluids.compartments.get(self.index)?.v)
    }

    /// The same, to be changed.
    pub(crate) fn contents_mut(self, vehicles: &mut [Vehicle]) -> Option<&mut Volume> {
        let logic = vehicles.iter_mut().find(|v| v.id == self.vehicle)?.logic.as_mut()?;
        logic.drive_mut().fluids.compartments.get_mut(self.index).map(|c| &mut c.v)
    }

    /// Somebody in it breathes ([`sw_core::vitals::breath`]).
    pub(super) fn breathe(self, vehicles: &mut [Vehicle]) {
        if let Some(v) = self.contents_mut(vehicles) {
            sw_core::vitals::breath(v);
        }
    }
}

/// The shares of oxygen and carbon dioxide in what is gas there
/// (`sub_140253670`).
pub(super) fn shares(v: &Volume) -> [f32; 2] {
    let gas = v.gas();
    [OXYGEN, CO2].map(|fluid| if gas > 0.0 { v.vol[fluid] / gas } else { 0.0 })
}

/// A compartment something is in: the height of its water, and how fast its
/// body moves there.
#[derive(Debug, Clone, Copy)]
pub(super) struct Room {
    pub place: RoomId,
    pub height: f32,
    pub flow: [f32; 3],
}

/// The bodies with compartments, in the world's order.
#[derive(Default)]
pub(crate) struct Rooms(Vec<Hull>);

impl Rooms {
    /// The height of the water at a place that is in a compartment; `None`
    /// for one that is in none, where the sea's counts.
    pub(super) fn water(&self, vehicles: &[Vehicle], at: [f64; 3]) -> Option<f32> {
        let (hull, index) = self.find(vehicles, at)?;
        hull.level(vehicles, index)
    }

    /// The compartment a place is in.
    pub(super) fn place(&self, vehicles: &[Vehicle], at: [f64; 3]) -> Option<RoomId> {
        self.find(vehicles, at).map(|(hull, index)| RoomId { vehicle: hull.id, index })
    }

    /// [`Rooms::water`] at a character's head, and how fast the body with
    /// the compartment moves at another place, the character's own.
    pub(super) fn around(&self, vehicles: &[Vehicle], head: [f64; 3], place: [f64; 3]) -> Option<Room> {
        let (hull, index) = self.find(vehicles, head)?;
        let height = hull.level(vehicles, index)?;
        let rel = [0, 1, 2].map(|k| (place[k] - hull.frame.centre[k]) as f32);
        Some(Room { place: RoomId { vehicle: hull.id, index }, height, flow: hull.frame.velocity_at(rel) })
    }

    fn find(&self, vehicles: &[Vehicle], at: [f64; 3]) -> Option<(&Hull, usize)> {
        self.0.iter().find_map(|hull| {
            let off = [0, 1, 2].map(|k| at[k] - hull.frame.centre[k]);
            // Most places are near no hull at all. (A place that is no
            // number goes on, as ever.)
            if off.iter().map(|v| v * v).sum::<f64>() > hull.reach {
                return None;
            }
            let local = hull.frame.axes.map(|axis| (0..3).map(|k| off[k] * f64::from(axis[k])).sum::<f64>());
            let cell = local.map(|v| (v * 4.0 + 0.5).floor());
            if (0..3).any(|k| cell[k] < f64::from(hull.low[k]) || cell[k] > f64::from(hull.high[k])) {
                return None;
            }
            let logic = vehicles.get(hull.vehicle)?.logic.as_ref()?;
            Some((hull, logic.compartment_at(hull.body, local)?))
        })
    }
}

impl Physics {
    /// The water where an animal, a creature or a fish is, and the
    /// compartment, if it is in one (0x14044D6A0, 0x140473A00,
    /// 0x14047B610): that compartment's, as fast as its body is there, or
    /// the sea's.
    pub(super) fn water_in(&self, vehicles: &[Vehicle], rooms: &Rooms, at: [f64; 3]) -> (Water, Option<RoomId>) {
        match rooms.around(vehicles, at, at) {
            Some(room) => (Water { height: room.height, flow: room.flow }, Some(room.place)),
            None => (self.sea_at(at), None),
        }
    }

    /// The compartment a character's place is in (`+504`, v1.15.33
    /// `sub_1404962A0`).
    pub(crate) fn room_of_character(&self, vehicles: &[Vehicle], id: u32) -> Option<RoomId> {
        self.rooms(vehicles).place(vehicles, self.character_position(id)?)
    }

    /// The compartments of the vehicles where they are now.
    pub(super) fn rooms(&self, vehicles: &[Vehicle]) -> Rooms {
        let mut hulls: Vec<Hull> = Vec::new();
        // The bodies come mostly in the vehicles' order: each is looked for
        // from the last one found on.
        let mut last = 0;
        for (index, vehicle) in vehicles.iter().enumerate() {
            let Some(logic) = vehicle.logic.as_ref().filter(|l| !l.drive().fluids.compartments.is_empty()) else { continue };
            let (before, after) = self.bodies.split_at(last);
            let Some(at) = after.iter().chain(before).position(|b| b.vehicle == vehicle.id) else { continue };
            last = (last + at) % self.bodies.len();
            let held = &self.bodies[last];
            for room in &logic.drive().fluids.compartments {
                match hulls.last_mut().filter(|h| h.vehicle == index && h.body == room.body) {
                    Some(hull) => {
                        for k in 0..3 {
                            hull.low[k] = hull.low[k].min(room.low[k]);
                            hull.high[k] = hull.high[k].max(room.high[k]);
                        }
                    }
                    None => {
                        let piece = held.piece_of.get(room.body as usize).and_then(|p| held.pieces.get(*p));
                        let Some(frame) = piece.and_then(|p| self.frame(p, p.group)) else { continue };
                        hulls.push(Hull { vehicle: index, id: vehicle.id, body: room.body, frame, low: room.low, high: room.high, reach: 0.0 });
                    }
                }
            }
        }
        for hull in &mut hulls {
            // A cell is a quarter of a metre about its middle; a cell more
            // on each side, for the axes' roundings.
            let far = |k: usize| f64::from(hull.low[k].abs().max(hull.high[k].abs())) * 0.25 + 0.5;
            hull.reach = (0..3).map(|k| far(k) * far(k)).sum();
        }
        Rooms(hulls)
    }
}
