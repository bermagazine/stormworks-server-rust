//! What an erupting volcano's cloud reaches (`sub_1404C22F0` of v1.15.33,
//! `sw_core::volcano`).

use sw_core::space::{BodyId, Wake};

use super::weapons::cells;
use super::Physics;
use crate::vehicle::{rotate, Vehicle};

/// The group and the mask of the query (`sub_140105D90`).
const GROUP: i32 = 0x7F;
const MASK: i32 = 0xFF;

/// Whose a body is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Whose {
    /// A vehicle's, with the body of its document.
    Vehicle { vehicle: u32, body: u32 },
    Character(u32),
    /// An animal of the sea or a creature.
    Beast(u32),
    Other,
}

/// A body near a volcano that the world moves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Reached {
    pub body: BodyId,
    pub at: [f64; 3],
    pub whose: Whose,
}

impl Physics {
    /// The bodies the world moves whose boxes a sphere's meets, those of
    /// the host's own living things among them. A player's capsule is moved
    /// by the player and is not.
    pub(crate) fn reached(&mut self, centre: [f64; 3], radius: f32) -> Vec<Reached> {
        let mut found = Vec::new();
        for body in self.space.sphere_overlaps(centre, f64::from(radius), GROUP, MASK).into_iter().flatten() {
            if self.space.is_static(body) {
                let living = match self.character_of(body) {
                    Some(id) => self.moves_npc(id).then_some(Whose::Character(id)),
                    None => self.living(body).map(Whose::Beast),
                };
                // Their ghosts are met as well, and are no bodies.
                if let (Some(whose), Some(b)) = (living.filter(|_| found.iter().all(|r: &Reached| r.body != body)), self.space.npc_body(body)) {
                    found.push(Reached { body, at: b.position, whose });
                }
                continue;
            }
            let Some(frame) = self.space.frame(body) else { continue };
            let whose = if let Some(id) = self.character_of_body(body) {
                Whose::Character(id)
            } else if let Some((at, body)) = self.owner_of_part(body) {
                Whose::Vehicle { vehicle: self.bodies[at].vehicle, body }
            } else if let Some((at, piece)) = self.piece_of_id(body) {
                let first = self.bodies_of(at, piece).next().unwrap_or(0);
                Whose::Vehicle { vehicle: self.bodies[at].vehicle, body: first }
            } else {
                Whose::Other
            };
            found.push(Reached { body, at: frame.centre, whose });
        }
        found
    }

    /// The cloud's push on one of them, through its centre.
    pub(crate) fn sweep(&mut self, body: BodyId, at: [f64; 3], force: [f32; 3]) {
        if self.space.is_static(body) {
            self.space.npc_rouse(body);
            return self.space.npc_push(body, force);
        }
        self.space.push(body, force.map(f64::from), at, Wake::Always);
    }

    /// The first voxel of a vehicle a random line through it meets
    /// (`sub_1404C22F0`, `sub_1404251C0`): through a random point of its
    /// box, as long as the box's longest side, any way. `part` draws from
    /// 0 to 1, six times. The box is that of its voxels in its grid, as
    /// [`Vehicle::world_bounds`]. The original draws the point's z from the
    /// box's height, not its length (0x1404C29A6..0x1404C2A02): a long
    /// vehicle is hit about its grid's middle, a tall one often missed.
    pub(crate) fn struck(&self, vehicle: &Vehicle, mut part: impl FnMut() -> f32) -> Option<[i32; 3]> {
        let logic = vehicle.logic.as_ref()?;
        let at = self.bodies.iter().position(|b| b.vehicle == vehicle.id)?;
        let hull = vehicle.definition.hull.as_ref()?;
        let voxel = f64::from(sw_core::definition::VOXEL);
        let low = hull.bounds.0.map(|v| f64::from(v) * voxel - voxel / 2.0);
        let high = hull.bounds.1.map(|v| f64::from(v) * voxel + voxel / 2.0);
        let mut within = |k: usize| f64::from(part() * (high[k] - low[k]) as f32 + low[k] as f32);
        let (z, y, x) = (within(1), within(1), within(0));
        let turned = rotate(vehicle.transform.rot, [x, y, z]);
        let point = [0, 1, 2].map(|k| turned[k] + vehicle.transform.pos[k]);
        let most = f64::from((0..3).map(|k| high[k] - low[k]).fold(0.0, f64::max) as f32);
        let mut either = || {
            let v = part();
            f64::from(v + v - 1.0)
        };
        let (z, y, x) = (either(), either(), either());
        let l = (x * x + y * y + z * z).sqrt();
        let way = if l <= 0.0 { [1.0, 0.0, 0.0] } else { [x / l, y / l, z / l] };
        let end = |sign: f64| [0, 1, 2].map(|k| point[k] + sign * way[k] * most * 0.5);
        let (from, to) = (end(-1.0), end(1.0));
        let mut first: Option<(f64, [i32; 3])> = None;
        for piece in 0..self.bodies[at].pieces.len() {
            let (Some(a), Some(b)) = (self.grid_of(at, piece, from), self.grid_of(at, piece, to)) else { continue };
            let met = cells(a, b).into_iter().find(|(_, cell)| self.bodies_of(at, piece).any(|body| logic.damage().component_at(body, *cell).is_some()));
            if let Some((t, cell)) = met.filter(|(t, _)| first.is_none_or(|(best, _)| *t < best)) {
                first = Some((t, cell));
            }
        }
        first.map(|(_, cell)| cell)
    }
}

#[cfg(test)]
mod tests {
    use crate::physics::Physics;
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::definition::{Catalog, ComponentDefinition, Voxel};

    /// The line's point has its z from the box's height.
    #[test]
    fn a_line_through_a_vehicle_passes_its_grids_middle() {
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { mass: 100.0, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], ..Default::default() });
        let mut physics = Physics::new(None, []);
        let mut row = |id: u32, axis: &str| {
            let blocks: String = (0..=20).map(|i| format!("<c><o r=\"1,0,0,0,1,0,0,0,1\"><vp {axis}=\"{i}\"/></o></c>")).collect();
            let text = format!("<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{blocks}</components></body></bodies></vehicle>");
            let mut definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
            let logic = definition.logic.take();
            let transform = sw_proto::Transform { pos: [300.0, 20.0, -40.0 * f64::from(id)], ..Default::default() };
            let mut vehicle = Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(id) };
            assert!(physics.add(&mut vehicle));
            vehicle
        };
        let (long, tall) = (row(1, "z"), row(2, "y"));
        // The point's z, y and x; then the way, along x.
        let struck = |vehicle: &Vehicle, z: f32, y: f32| {
            let mut draws = [z, y, 0.5, 0.5, 0.5, 0.5].into_iter();
            physics.struck(vehicle, || draws.next().unwrap())
        };
        assert_eq!(struck(&long, 0.99, 0.5), Some([0, 0, 0]));
        assert_eq!(struck(&long, 0.01, 0.5), Some([0, 0, 0]));
        assert_eq!(struck(&tall, 0.01, 0.99), Some([0, 20, 0]));
        assert_eq!(struck(&tall, 0.5, 0.99), None);
    }
}
