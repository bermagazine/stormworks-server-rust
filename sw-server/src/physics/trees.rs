//! The tiles' trees in the world of the vehicles (`sw_core::forest`,
//! v1.15.33): they stand in a vehicle's way, and one that is hit hard
//! falls.
//!
//! * Before each step the boxes of the loaded vehicles' bodies, 10 m wider
//!   on every side, are held against the cells of the forest
//!   (`sub_1404BA380`, from the host's scene tick `sub_140613750`): the
//!   trees of a cell whose box one meets get bodies, and keep them for ten
//!   ticks after the last (`cell+268`, `sub_1404BAE70`). The original also
//!   does it around its own player (`sub_1404BA010`), which a server
//!   without one has not. It makes a cell's bodies at once, up to 3500;
//!   here those a box is near are there at once and the others follow
//!   within some ticks, and as many go a tick when the cell is left:
//!   nothing that could touch one in between is near it.
//! * A contact point of more than 10,000 N s on a standing tree fells it
//!   (`sub_14054B7E0`:356-388 -> `sub_1404BC1E0` -> `sub_1404BDF30`): its
//!   body is replaced by a loose one of 2500 kg before the next step, that
//!   pair of the sub-step damages nothing, and every client but the host is
//!   told event 63 `update_tree` (`sub_1404BE7A0`: kind 0, the cell, the
//!   tree, the running number of the fallen tree, flags 0). Below that, a
//!   tree is a thing that does not move, as the ground is: it damages what
//!   hits it.
//! * At most 50 fallen trees have bodies, the oldest go first. A client has
//!   its own copy of each and asks for its speed by its number (request
//!   104, answered to it alone with event 173).
//!
//! * An explosion's shell fells one in ten of the trees within half of it,
//!   every tick, and pushes the fallen ones (`sub_1404BD3B0`).
//!
//! Not here: fires in the forest (`sub_1404BE860`), and that an explosion
//! lights trees.

use std::collections::VecDeque;

use sw_core::forest::{self, Forest};
use sw_core::hash::HashSet;
use sw_core::space::TreeBody;
use sw_proto::event::Event;

use super::Physics;

/// How far around a body's box trees are wanted, in metres.
const MARGIN: f64 = 10.0;
/// Trees this near to such a box are there in the same tick.
const AT_ONCE: f64 = 30.0;
/// How many more of a cell's trees come, and go, in a tick.
const A_TICK: usize = 100;
/// `cell+268`.
const KEPT_TICKS: i32 = 10;
/// N s (0x14054BE4B).
const FELLING: f64 = 10_000.0;
/// What an explosion of magnitude 1 pushes a fallen tree with, in N.
const PUSH: f32 = 200_000.0;
/// `sub_1404BDF30`: fewer than this many are there before one more falls.
const FALLEN: usize = 50;

/// A cell whose trees have bodies.
#[derive(Debug)]
struct Standing {
    cell: usize,
    /// Ticks they stay when no box is near.
    left: i32,
    /// By the tree's number; `None` for one that is down, or not there yet.
    bodies: Vec<Option<TreeBody>>,
    /// Those before this one were all looked at.
    filled: usize,
}

/// A tree that is down and has a body.
#[derive(Debug)]
struct Fallen {
    number: u32,
    body: TreeBody,
}

/// The forest and what of it is in the world.
#[derive(Debug, Default)]
pub(super) struct Trees {
    forest: Forest,
    /// The cells beside or with trees: a vehicle anywhere else is far from
    /// all of them.
    around: HashSet<[i32; 2]>,
    standing: Vec<Standing>,
    fallen: VecDeque<Fallen>,
    /// `+268`: how many have fallen.
    count: u32,
    /// Of the last step's hard contacts, those that felled a tree.
    spent: Vec<usize>,
    /// The eight turns the trees lean by; none: they stand upright.
    leans: Vec<[f64; 4]>,
    /// Which are down, for the forest when it is read.
    state: Option<Vec<u8>>,
}

const UPRIGHT: [f64; 4] = [0.0, 0.0, 0.0, 1.0];

/// The cell of a place, as [`forest`] counts them.
fn key_of(at: [f64; 3]) -> [i32; 2] {
    [at[0], at[2]].map(|v| (v * 0.002 + 0.5).floor() as i32)
}

impl Trees {
    fn lean(&self, tree: usize) -> [f64; 4] {
        self.leans.get(tree & 7).copied().unwrap_or(UPRIGHT)
    }

    /// The world's trees, once they are read.
    pub(super) fn set_forest(&mut self, forest: Forest) {
        self.around = forest.cells.iter().flat_map(|c| (-1..=1).flat_map(move |x| (-1..=1).map(move |z| [c.key[0] + x, c.key[1] + z]))).collect();
        self.forest = forest;
        if !self.forest.is_empty() {
            self.leans = forest::leans(sw_core::fish::crt_rand).to_vec();
        }
        if let Some(state) = self.state.take() {
            self.forest.set_state(&state);
        }
    }
}

/// Whether a tree's foot is within `margin` of a box, seen from above.
fn is_near(foot: [f64; 3], (low, high): &([f64; 3], [f64; 3]), margin: f64) -> bool {
    [0, 2].iter().all(|&k| foot[k] >= low[k] - margin && foot[k] <= high[k] + margin)
}

impl Physics {
    /// The forest as it stands, empty while it is not read.
    pub(crate) fn forest(&self) -> &Forest {
        &self.trees.forest
    }

    /// Which trees are down (`tree_state.bin`), as a save or a recorded
    /// world has it: before the forest is read.
    pub(crate) fn set_tree_state(&mut self, state: Vec<u8>) {
        self.trees.state = Some(state);
    }

    /// Puts the trees near the vehicles into the world before a step, and
    /// takes those out nothing was near for ten ticks.
    pub(super) fn trees_before_step(&mut self) {
        let trees = &mut self.trees;
        if trees.around.is_empty() {
            return;
        }
        let mut boxes: Vec<([f64; 3], [f64; 3])> = Vec::new();
        for body in &self.bodies {
            // A vehicle's bodies lie within a cell's side of the first.
            let at = body.pieces.first().and_then(|p| self.space.frame(p.id)).map(|f| f.centre);
            if !at.is_some_and(|at| trees.around.contains(&key_of(at))) {
                continue;
            }
            let bounds = body.pieces.iter().filter_map(|p| self.space.bounds(p.id));
            boxes.extend(bounds.map(|(low, high)| (low.map(|v| v - MARGIN), high.map(|v| v + MARGIN))));
        }
        for near in &boxes {
            for cell in trees.forest.met(near.0, near.1) {
                match trees.standing.iter_mut().find(|s| s.cell == cell) {
                    Some(s) => s.left = KEPT_TICKS,
                    None => trees.standing.push(Standing { cell, left: KEPT_TICKS, bodies: vec![None; trees.forest.cells[cell].trees.len()], filled: 0 }),
                }
            }
        }
        for s in &mut trees.standing {
            if s.left <= 0 {
                // They go, the last first: what is filled is always the front.
                let gone = s.bodies.iter_mut().rev().filter_map(Option::take).take(A_TICK);
                gone.for_each(|body| self.space.remove_tree(body));
                s.filled = 0;
                continue;
            }
            s.left -= 1;
            if s.filled >= s.bodies.len() {
                continue;
            }
            let cell = &trees.forest.cells[s.cell];
            let mut more = A_TICK;
            for tree in s.filled..s.bodies.len() {
                let near = |foot: [f64; 3]| boxes.iter().any(|b| is_near(foot, b, AT_ONCE));
                let Some((foot, height)) = cell.tree(tree).filter(|_| s.bodies[tree].is_none() && !cell.is_down(tree)) else { continue };
                let lean = trees.leans.get(tree & 7).copied().unwrap_or(UPRIGHT);
                if !near(foot) {
                    if more == 0 {
                        continue;
                    }
                    more -= 1;
                }
                s.bodies[tree] = self.space.add_tree(foot, height, lean, ((s.cell as u32) << 16) | tree as u32);
            }
            if more > 0 {
                s.filled = s.bodies.len();
            }
        }
        trees.standing.retain(|s| s.left > 0 || s.bodies.iter().any(Option::is_some));
    }

    /// The trees the last step's contacts felled: their loose bodies, for
    /// the next step, and event 63 of each.
    pub(super) fn fell_trees(&mut self) -> Vec<Event> {
        self.trees.spent.clear();
        if self.trees.standing.is_empty() {
            return Vec::new();
        }
        let mut told = Vec::new();
        for (index, contact) in self.space.hard_contacts().iter().enumerate() {
            let Some(number) = contact.trees[0].or(contact.trees[1]).filter(|_| contact.impulse > FELLING) else { continue };
            let (cell, tree) = ((number >> 16) as usize, (number & 0xFFFF) as usize);
            // Hit again in a later sub-step it is there still, a thing of
            // no kind (its owner is taken off it when it falls).
            if let Some(event) = self.fell(cell, tree) {
                self.trees.spent.push(index);
                told.push(event);
            }
        }
        told
    }

    /// The world's trees out of a tile file's text, upright, for the tests.
    #[cfg(test)]
    pub(crate) fn plant(&mut self, text: &str) {
        let mut forest = Forest::default();
        forest.add_tile(0, 0, text);
        self.trees.set_forest(forest);
        self.trees.leans.clear();
    }

    /// `sub_1404BC1E0`, `sub_1404BDF30`.
    pub(crate) fn fell(&mut self, cell: usize, tree: usize) -> Option<Event> {
        let trees = &mut self.trees;
        let of = trees.forest.cells.get_mut(cell)?;
        if of.is_down(tree) {
            return None;
        }
        let (foot, height) = of.tree(tree)?;
        of.flags[tree] |= forest::DOWN;
        let key = of.key;
        if let Some(body) = trees.standing.iter_mut().find(|s| s.cell == cell).and_then(|s| s.bodies[tree].take()) {
            self.space.remove_tree(body);
        }
        let lean = trees.lean(tree);
        while trees.fallen.len() >= FALLEN {
            let Some(oldest) = trees.fallen.pop_front() else { break };
            self.space.remove_tree(oldest.body);
        }
        let number = trees.count;
        trees.count = trees.count.wrapping_add(1);
        if let Some(body) = self.space.add_fallen_tree(foot, height, lean) {
            trees.fallen.push_back(Fallen { number, body });
            // Drawn and used for nothing (0x1404BDF30's end).
            sw_core::fish::crt_rand();
        }
        Some(Event::UpdateTree { kind: 0, cell: key, tree: tree as u32, value: number, flags: 0 })
    }

    /// An explosion's shell of `radius` about `at`, every tick of it
    /// (`sub_1404BD3B0`): one in ten of the trees within half of it falls,
    /// and the fallen ones within it are pushed away, through their
    /// centres. Event 63 of each that fell.
    pub(crate) fn blast_trees(&mut self, at: [f64; 3], radius: f32, magnitude: f32) -> Vec<Event> {
        let mut told = Vec::new();
        let half = (radius * 0.5) * (radius * 0.5);
        for cell in self.trees.forest.about(at, f64::from(radius)) {
            for tree in 0..self.trees.forest.cells[cell].trees.len() {
                let of = &self.trees.forest.cells[cell];
                let Some((foot, _)) = of.tree(tree).filter(|_| !of.is_down(tree)) else { continue };
                let d = [0, 1, 2].map(|k| (at[k] - foot[k]) as f32);
                if half > d[0] * d[0] + d[1] * d[1] + d[2] * d[2] && sw_core::fish::crt_rand() % 10 == 0 {
                    told.extend(self.fell(cell, tree));
                }
            }
        }
        for i in 0..self.trees.fallen.len() {
            let body = self.trees.fallen[i].body;
            let Some((centre, _)) = self.space.tree_motion(body) else { continue };
            let d = [0, 1, 2].map(|k| (centre[k] - at[k]) as f32);
            let length = (d[1] * d[1] + d[0] * d[0] + d[2] * d[2]).sqrt();
            if !(radius * radius > length * length) {
                continue;
            }
            let along = if length > 0.0 { d.map(|v| v / length) } else { [1.0, 0.0, 0.0] };
            self.space.push_tree(body, along.map(|v| f64::from(v * magnitude * PUSH)));
        }
        told
    }

    /// Whether a hard contact of the last step, by its place among them,
    /// felled a tree: it damages nothing.
    pub(super) fn felled_a_tree(&self, contact: usize) -> bool {
        self.trees.spent.contains(&contact)
    }

    /// How fast a fallen tree goes, for request 104 (`sub_1406EF370`).
    pub(crate) fn fallen_tree_velocity(&self, number: u32) -> Option<[f32; 3]> {
        let tree = self.trees.fallen.iter().find(|t| t.number == number)?;
        Some(self.space.tree_motion(tree.body)?.1.map(|v| v as f32))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::Vehicle;
    use sw_core::space::Backend;

    /// A tile with a tree ten metres high at (0, 30) and one of size 0.5
    /// at (0, 34), and a cell far away.
    const TREES: &str = "<Trees><T><p x=\"0\" y=\"0\" z=\"30\" w=\"1\"/></T><T><p x=\"0\" y=\"0\" z=\"34\" w=\"0.5\"/></T><T><p x=\"-400\" y=\"0\" z=\"-400\" w=\"1\"/></T></Trees>";

    /// A block of 5 x 5 x 5 cubes, five metres over the sea before the first
    /// tree, moving toward it.
    pub(crate) fn sledge(speed: f64) -> (Physics, Vec<Vehicle>) {
        let mut catalog = sw_core::definition::Catalog::empty();
        let cube = sw_core::definition::ComponentDefinition {
            mass: 20.0,
            voxels: vec![sw_core::definition::Voxel { position: [0; 3], flags: 1, shape: 0 }],
            ..Default::default()
        };
        catalog.insert("01_block", cube);
        let blocks: String = (0..125).map(|i| format!("<c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{}\" y=\"{}\" z=\"{}\"/></o></c>", i % 5, i / 5 % 5, i / 25)).collect();
        let text = format!("<vehicle><bodies><body unique_id=\"1\"><components>{blocks}</components></body></bodies></vehicle>");
        let transform = sw_proto::Transform { pos: [-0.5, 5.0, 26.0], ..Default::default() };
        let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
        let logic = definition.logic.take();
        let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(1) }];
        let mut physics = Physics::new(None, Vec::new());
        physics.plant(TREES);
        assert!(physics.add(&mut vehicles[0]));
        let id = physics.bodies[0].pieces[0].id;
        let f = physics.space.frame(id).unwrap();
        physics.space.set_frame(id, f.centre, f.rotation, [0.0, 0.0, speed], [0.0; 3]);
        (physics, vehicles)
    }

    fn standing(physics: &Physics) -> usize {
        physics.trees.standing.iter().map(|s| s.bodies.iter().flatten().count()).sum()
    }

    /// Slowly against a tree: it holds, and no event tells anything. The
    /// trees of a cell nobody is near have no bodies.
    #[test]
    fn a_tree_stops_a_vehicle() {
        sw_core::space::with_backend(Backend::Bullet, || {
            let (mut physics, mut vehicles) = sledge(3.0);
            let mut told = Vec::new();
            for tick in 1..60 {
                told.extend(physics.step(&mut vehicles, tick));
            }
            assert_eq!((physics.trees.standing.len(), standing(&physics)), (1, 2));
            let z = physics.space.frame(physics.bodies[0].pieces[0].id).unwrap().centre[2];
            // Its front is 0.6 m before its middle, the trunk's face at 29.5.
            assert!(z < 29.0, "{z}");
            assert!(!told.iter().any(|e| matches!(e, Event::UpdateTree { .. })), "{told:?}");
        });
    }

    /// Fast: the tree falls, everybody is told, the pair damages nothing;
    /// it stays down, and its body goes on loose.
    #[test]
    fn a_tree_hit_hard_falls_and_is_told() {
        sw_core::space::with_backend(Backend::Bullet, || {
            let (mut physics, mut vehicles) = sledge(30.0);
            let mut told = Vec::new();
            for tick in 1..30 {
                told.extend(physics.step(&mut vehicles, tick).into_iter().filter(|e| matches!(e, Event::UpdateTree { .. })));
            }
            let event = |tree, value| Event::UpdateTree { kind: 0, cell: [0, 0], tree, value, flags: 0 };
            assert_eq!(told.first(), Some(&event(0, 0)), "{told:?}");
            assert!(physics.forest().cells[0].is_down(0));
            let fallen = physics.trees.fallen.front().unwrap().body;
            assert_eq!(physics.trees.fallen.front().unwrap().number, 0);
            let (at, _) = physics.space.tree_motion(fallen).unwrap();
            // It falls from where its centre was, two metres over its foot:
            // no ground is under it here.
            assert!(at[1] < 1.9 && at[1] > -20.0, "{at:?}");
            assert!(physics.fallen_tree_velocity(0).is_some() && physics.fallen_tree_velocity(9).is_none());
            // The state who joins is given has it.
            let mut again = Forest::default();
            again.add_tile(0, 0, TREES);
            assert!(again.set_state(&physics.forest().state()));
            assert!(again.cells[0].is_down(0));
            // The vehicle is gone: ten ticks later no tree stands there.
            physics.remove(1);
            for tick in 30..45 {
                physics.step(&mut [], tick);
            }
            assert_eq!(standing(&physics), 0);
            assert!(physics.trees.standing.is_empty());
        });
    }

    /// A shell over the trees: those within half of it fall in time and
    /// are told, those outside stand, and what is down is thrown away
    /// from it.
    #[test]
    fn an_explosion_fells_trees_and_throws_them() {
        sw_core::space::with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            physics.plant(TREES);
            // The first tree is 10 m from it, the second 14, the third far.
            let at = [0.0, 2.0, 20.0];
            assert!(physics.blast_trees(at, 5.0, 10.0).is_empty());
            let mut told = Vec::new();
            for _ in 0..400 {
                told.extend(physics.blast_trees(at, 25.0, 10.0));
            }
            let event = Event::UpdateTree { kind: 0, cell: [0, 0], tree: 0, value: 0, flags: 0 };
            assert_eq!(told, [event], "the second is outside of half of it");
            assert!(!physics.forest().cells[0].is_down(1) && !physics.forest().cells[1].is_down(0));

            // A fresh one, pushed once: 2,000,000 N on 2500 kg for a tick.
            let mut physics = Physics::new(None, Vec::new());
            physics.plant(TREES);
            physics.fell(0, 0);
            physics.blast_trees(at, 10.5, 10.0);
            physics.step(&mut [], 1);
            let [x, _, z] = physics.fallen_tree_velocity(0).unwrap();
            assert!(x.abs() < 0.5 && z > 5.0 && z < 14.0, "{x} {z}");
            // Out of its reach, and from nowhere: nothing.
            let speed = physics.fallen_tree_velocity(0).unwrap()[2];
            physics.blast_trees([0.0, 2.0, -20.0], 10.0, 10.0);
            physics.blast_trees([f64::NAN; 3], 10.0, 10.0);
            physics.step(&mut [], 2);
            assert!((physics.fallen_tree_velocity(0).unwrap()[2] - speed).abs() < 0.2);
        });
    }

    /// The fifty-first takes the oldest's body.
    #[test]
    fn fifty_fallen_trees_have_bodies() {
        sw_core::space::with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            let text: String = (0..60).map(|i| format!("<p x=\"{}\" y=\"0\" z=\"0\" w=\"1\"/>", i * 4 - 120)).collect();
            physics.plant(&text);
            for tree in 0..60 {
                assert!(physics.fell(0, tree).is_some());
                assert!(physics.fell(0, tree).is_none(), "it is down");
            }
            assert_eq!(physics.trees.fallen.len(), 50);
            assert_eq!(physics.trees.fallen.front().unwrap().number, 10);
        });
    }
}
