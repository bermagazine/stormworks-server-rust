//! The trees in the world (`sw_core::forest`, `sw_core::space::trees`,
//! `reference/notes/damage_weapons.md` 2.12): the standing ones are solid
//! near the vehicles, and the fallen ones are bodies like any other. Under
//! Bullet only.

use sw_core::forest::{Axes, Forest, Solid};
use sw_core::space::{BodyId, Wake};

use super::Physics;

#[derive(Debug, Default)]
pub(crate) struct Trees {
    /// The bodies of the fallen ones, by their numbers.
    trunks: Vec<(u32, BodyId)>,
    /// The space knows how trees lean.
    leaning: bool,
    /// Kept from tick to tick for their room.
    boxes: Vec<([f64; 3], [f64; 3])>,
    changes: Vec<Solid>,
}

impl Trees {
    /// The bodies of the fallen ones.
    pub(super) fn trunks(&self) -> impl Iterator<Item = BodyId> + '_ {
        self.trunks.iter().map(|t| t.1)
    }
}

/// The axes a turn (x, y, z, w) gives.
fn axes_of(turn: [f64; 4]) -> Axes {
    sw_core::movable::rows_of_turn(turn)
}

impl Physics {
    /// What there is to be of the forest in the world for the step to come:
    /// the trees near the vehicles' bodies, and the fallen ones with what
    /// pushed them.
    pub(crate) fn keep_trees(&mut self, forest: &mut Forest) {
        if !self.space.is_bullet() || (forest.is_empty() && self.trees.trunks.is_empty()) {
            return;
        }
        let _timed = sw_core::prof::zone(sw_core::prof::Zone::Trees);
        let trees = &mut self.trees;
        if !std::mem::replace(&mut trees.leaning, true) {
            self.space.set_tree_leans(&sw_core::forest::leans().map(|[x, y, z]| [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]]));
        }
        trees.boxes.clear();
        trees.boxes.extend(self.bodies.iter().flat_map(|b| &b.pieces).filter_map(|p| self.space.wide_bounds(p.id)));
        forest.near(&trees.boxes, &mut trees.changes);
        for change in trees.changes.drain(..) {
            match change {
                Solid::Made(cell) => {
                    let c = &forest.cells()[cell as usize];
                    self.space.add_trees(cell, c.key, &c.capsules());
                }
                Solid::Gone(cell) => self.space.remove_trees(cell),
            }
        }
        for (cell, tree) in forest.take_fell() {
            self.space.remove_tree(cell, tree);
        }
        let space = &mut self.space;
        let before = trees.trunks.len();
        let mut changed = false;
        trees.trunks.retain(|&(id, body)| {
            let stays = forest.felled().iter().any(|f| f.id == id);
            if !stays {
                space.remove(body);
            }
            stays
        });
        for f in forest.felled() {
            if !trees.trunks.iter().any(|t| t.0 == f.id) {
                trees.trunks.push((f.id, space.add_trunk(f.origin(), f.axes, f.height())));
                changed = true;
            }
        }
        // The ground of the tiles that are loaded about a player is under
        // them (`physics::ground_ahead`); where none is, they fall out of
        // the world, as the original's.
        let moving: Vec<[f64; 3]> = self.trees.trunks.iter().filter_map(|t| self.space.frame(t.1)).filter(|f| !f.asleep).map(|f| f.centre).collect();
        for at in moving {
            let _ = self.ground_made(at);
        }
        let (trees, space) = (&self.trees, &mut self.space);
        for (id, force) in forest.take_pushes() {
            let Some(&(_, body)) = trees.trunks.iter().find(|t| t.0 == id) else { continue };
            let Some(centre) = space.mass_centre(body) else { continue };
            space.push(body, force.map(f64::from), centre, Wake::Always);
        }
        if changed || trees.trunks.len() != before {
            self.index_rigid();
        }
    }

    /// After the step: the trees it felled, and the fallen ones where their
    /// bodies went.
    pub(crate) fn trees_stepped(&mut self, forest: &mut Forest, rand: &mut dyn FnMut() -> u32) {
        if self.trees.trunks.is_empty() && !forest.is_solid() {
            return;
        }
        for f in forest.felled_mut() {
            let Some(&(_, body)) = self.trees.trunks.iter().find(|t| t.0 == f.id) else { continue };
            if let Some((at, turn)) = self.space.pose64(body) {
                f.put(at, axes_of(turn));
            }
        }
        for (cell, tree) in self.space.trees_felled() {
            forest.hit(cell, tree, rand);
        }
    }

    /// How fast a fallen tree turns, which is all the original tells of its
    /// speed (`sub_1400FDA50`: `wrapper+164`, the angular velocity
    /// `sub_1407602D0` reads back from the body's `+944`; the linear one is
    /// at `+152`).
    pub(crate) fn trunk_spin(&self, id: u32) -> Option<[f32; 3]> {
        self.trunk_frame(id).map(|f| f.spin.map(|v| v as f32))
    }

    fn trunk_frame(&self, id: u32) -> Option<sw_core::space::Frame> {
        let &(_, body) = self.trees.trunks.iter().find(|t| t.0 == id)?;
        self.space.frame(body)
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
impl Trees {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        vec![
            ("Trees.trunks", self.trunks.len()),
            ("Trees.boxes", self.boxes.len()),
            ("Trees.changes", self.changes.len()),
        ]
    }
}
