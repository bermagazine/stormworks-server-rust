//! What the driver of the characters that are no players
//! (`sw_core::drive::ai`) sees of the world: the vehicle it steers, what is
//! ahead of it, and what it aims.

use sw_core::drive::ai::{Barrel, Craft, Met};
use sw_core::gunman::{Prey, Seen};
use sw_core::logic::crew::Aimed;
use sw_core::space::BodyId;

use super::Physics;
use crate::vehicle::{rotate as turn, Vehicle};

/// The filter group and mask of the driver's looks ahead.
const LOOKS: (i32, i32) = (127, 255);

/// The heaviest body of a vehicle; the first of a static one weighs
/// nothing.
fn main_body(vehicle: &Vehicle) -> Option<usize> {
    let masses = &vehicle.definition.body_masses;
    let weighs = |k: usize| k > 0 || !vehicle.definition.is_static;
    (0..masses.len()).filter(|k| weighs(*k)).reduce(|best, k| if masses[k] > masses[best] { k } else { best })
}

impl Physics {
    /// The frame of a vehicle's first body (`L+400`) and how its main one,
    /// the heaviest (`L+660`), moves. None without a main one: the first
    /// body of a static vehicle weighs nothing, so nobody drives a static
    /// vehicle of one body (seen on the original).
    pub(crate) fn craft(&self, vehicle: &Vehicle) -> Option<Craft> {
        let b = self.places.of(vehicle.id).map(|at| &self.bodies[at])?;
        let piece = |body: usize| b.pieces.get(*b.piece_of.get(body)?);
        let centre = |body: usize| self.body_world(vehicle.id, body as u32, *vehicle.definition.centres.get(body)?, [0.0; 3]);
        let first = self.space.frame(piece(0)?.id)?;
        let main = main_body(vehicle)?;
        let moving = self.space.frame(piece(main)?.id)?;
        let at = centre(main)?;
        // The piece may be several bodies held as one: this one's centre
        // goes round the piece's.
        let r = [0, 1, 2].map(|k| at[k] - moving.centre[k]);
        let (v, w) = (moving.velocity, moving.spin);
        let velocity = [v[0] + (w[1] * r[2] - w[2] * r[1]), v[1] + (w[2] * r[0] - w[0] * r[2]), v[2] + (w[0] * r[1] - w[1] * r[0])];
        Some(Craft {
            at: centre(0)?,
            axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|axis| turn(first.rotation, axis)),
            velocity: velocity.map(|v| v as f32),
            spin: w.map(|v| v as f32),
            centre: at,
            age: self.ages.get(&vehicle.id).copied().unwrap_or(0),
        })
    }

    /// The box in the world of a vehicle's main body.
    pub(crate) fn main_box(&self, vehicle: &Vehicle) -> Option<([f64; 3], [f64; 3])> {
        let b = self.places.of(vehicle.id).map(|at| &self.bodies[at])?;
        self.space.bounds(b.pieces.get(*b.piece_of.get(main_body(vehicle)?)?)?.id)
    }

    /// Whether what a segment from the character `own` to one it may fire
    /// at meets first, its own body apart, is that one (`sub_14060BF00`).
    pub(crate) fn plain_sight(&self, own: u32, from: [f64; 3], seen: &Seen) -> bool {
        let mut hits = self.space.ray_all(from, seen.at, LOOKS.0, LOOKS.1);
        hits.sort_by(|a, b| a.fraction.total_cmp(&b.fraction));
        for hit in hits {
            if hit.ground {
                return false;
            }
            let Some(body) = hit.body else { continue };
            let living = self.living(body);
            if living == Some(own) {
                continue;
            }
            return match seen.who {
                Prey::Living(id) => living == Some(id),
                Prey::Vehicle(id) => self.vehicle_of(body) == Some(id),
                Prey::None => false,
            };
        }
        false
    }

    fn vehicle_of(&self, body: BodyId) -> Option<u32> {
        let at = self.owner_of_part(body).map(|(at, _)| at).or_else(|| self.piece_of_id(body).map(|(at, _)| at));
        at.map(|at| self.bodies[at].vehicle)
    }

    /// What a segment meets that is no character, and no part of the
    /// vehicle `own`.
    pub(crate) fn met(&self, own: u32, from: [f64; 3], to: [f64; 3]) -> Vec<Met> {
        let ahead = |body: BodyId| self.vehicle_of(body) != Some(own) && self.character_of(body).is_none();
        let hits = self.space.ray_all(from, to, LOOKS.0, LOOKS.1).into_iter();
        hits.filter(|h| h.ground || h.body.is_some_and(ahead))
            .map(|h| {
                let way = [0, 1, 2].map(|k| h.point[k] - from[k]);
                Met { square: (way[1] * way[1] + way[0] * way[0] + way[2] * way[2]) as f32, height: h.point[1] }
            })
            .collect()
    }

    /// Where the part a seat aims is and the way it points.
    pub(crate) fn barrel(&self, vehicle: u32, aimed: &Aimed, kind: i32) -> Option<Barrel> {
        let at = self.body_world(vehicle, aimed.body, [0.0; 3], aimed.mount.position)?;
        let b = self.places.of(vehicle).map(|at| &self.bodies[at])?;
        let f = self.space.frame(b.pieces.get(*b.piece_of.get(aimed.body as usize)?)?.id)?;
        Some(Barrel { at, along: turn(f.rotation, aimed.mount.turn([0.0, 1.0, 0.0]).map(f64::from)), kind })
    }
}
