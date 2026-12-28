//! A vehicle as the physics sees it: one rigid thing with a weight, a shape
//! to collide with and a volume to float on.
//!
//! This is the first, simple reading of `reference/notes/physics_overview.md`
//! (its section 7): the bodies of a vehicle are taken as one - what joins
//! them (pivots, pistons) holds them stiff.
//!
//! * The shape is the solid voxels: cubes merged into boxes, sloped voxels
//!   cut by their slopes and merged where they lie on one plane
//!   ([`crate::shape`]).
//! * The weight is that of the bodies, at their common centre of mass.
//! * What floats is what the original's hull generator finds inside each
//!   body (`sub_140398270`, cell pass `sub_140397A70`;
//!   [`crate::state::displacing`]): the cells within the outer skin of
//!   faces the components' `<buoyancy_surfaces>` make, a half cell where a
//!   slope cuts one. A body without such faces floats on nothing; a solid
//!   voxel outside the skin displaces nothing; a hold open to the sky is
//!   not inside. Each body floats on its own cells, as in the original,
//!   where every body has its own octree.
//! * Each body keeps its own water ([`BodyWater`]): its cells, its skin,
//!   its mass, as the original's water object of a body (`body+1848`,
//!   `read_water.md` 0, `read_volumes_fluids.md` 2.3). No cell is shared
//!   between bodies, even where several close a hull together. A body the
//!   generator cannot be run for has no cells (`crate::mass::weigh` says
//!   so); only a body made by hand, which never went through it, is filled
//!   by the earlier rule: its solid voxels and the cells the air around it
//!   cannot get to by going sideways or up.

use std::collections::VecDeque;
use crate::cells::CellGrid;
use crate::hash::HashSet;
use std::sync::Arc;

use crate::buoyancy::CellTree;
use crate::definition::VOXEL;
use crate::mass::{BodyMass, ExtraBox, WheelShape};
use crate::region::Region;
use crate::shape;
use crate::skin::Skin;

/// Above this many cells in the box around a vehicle the space it encloses
/// is not looked for: only its solid voxels float it.
const FILL_LIMIT: usize = 48_000_000;
/// How wide an opening has to be, in cells, for water to come in by it.
const OPENING: usize = 2;

/// A vehicle's weight, shape and volume. Places are in metres from the
/// origin of the vehicle's grid.
#[derive(Debug, Clone, PartialEq)]
pub struct Hull {
    /// In kilograms.
    pub mass: f64,
    /// The centre of mass.
    pub centre: [f64; 3],
    /// The collision pieces, body by body, as the original grows them
    /// ([`crate::region`]): boxes, and hulls where slopes are.
    pub regions: Vec<Region>,
    /// Those of them that are plain boxes: lowest and highest voxel, both
    /// included.
    pub boxes: Vec<([i32; 3], [i32; 3])>,
    /// The boxes components of some kinds add to the shape
    /// ([`BodyMass::boxes`]).
    pub extra: Vec<ExtraBox>,
    /// The centres of the cells that displace water, a voxel each.
    pub cells: Vec<[f32; 3]>,
    /// The share of a whole voxel each of [`Hull::cells`] displaces: 1, or
    /// 0.5 for a cell a slope cuts.
    pub shares: Vec<f32>,
    /// How many of [`Hull::cells`] are solid voxels (they come first); the
    /// rest is enclosed space.
    pub solid: usize,
    /// Whether the cells are the original's hull generator's for every
    /// body, and not the fallback's.
    pub generated: bool,
    /// What the tanks hold, as forces down ([`BodyMass::carried`]): where,
    /// in metres in the grid, and how many newtons.
    pub carried: Vec<([f32; 3], f32)>,
    /// The same cells grouped, for working out quickly how much of them is
    /// under water ([`crate::buoyancy`]).
    pub tree: Arc<CellTree>,
    /// The outer faces of the hull, for the water's and the air's drag and
    /// lift on them ([`crate::skin`]).
    pub skin: Arc<Skin>,
    /// Whether the generator entered a face that looks down (`B+1556`,
    /// `read_water.md` 7.3): without one, and without cells, the water
    /// does nothing to the hull but damp it (3.1). True for a hull made by
    /// hand.
    pub down: bool,
    /// The lowest and highest voxel of the vehicle.
    pub bounds: ([i32; 3], [i32; 3]),
    /// The wheels, which are no voxels: the vehicle stands on them.
    pub wheels: Vec<WheelShape>,
    /// The water of each of its bodies, in the order they were given.
    pub waters: Vec<BodyWater>,
}

/// One body's water object (`B` = `body+1848`, `read_water.md` 0-3): what
/// the water does to a hull is worked out body by body, each with its own
/// cells, skin, mass and gravity, and summed for the rigid body the hull
/// is ([`crate::space`]).
#[derive(Debug, Clone, PartialEq)]
pub struct BodyWater {
    /// Its place among the bodies the hull was made of.
    pub body: usize,
    /// Its own mass, kg, before the mass-ratio rule.
    pub mass: f64,
    /// Its centre of mass, in the grid, m.
    pub centre: [f64; 3],
    /// Its inside cells (`B+32`).
    pub tree: Arc<CellTree>,
    /// Its skin (`B+208`).
    pub skin: Arc<Skin>,
    /// Whether a face looking down was entered (`B+1556`).
    pub down: bool,
    /// Its closed compartments' cells, sorted, each with its compartment
    /// (`crate::state::Water`), and how many components it has.
    pub compartments: Arc<Vec<([i32; 3], u32)>>,
    pub components: usize,
    /// The lowest and highest of its solid voxels: its box (`body+1368`).
    pub bounds: Option<([i32; 3], [i32; 3])>,
}

impl BodyWater {
    /// Whether the water acts on it at all (`B+1556 && B+104`,
    /// `read_water.md` 2.1; whether it is carried is the world's to say).
    pub fn active(&self) -> bool {
        self.down && !self.tree.is_empty()
    }
}

/// What a hull takes of one body by itself ([`Hull::parts`]): the cells
/// it displaces, its water, and its collision pieces. The same for the
/// body in any hull it is part of, so made once for a vehicle's hull and
/// its pieces' ([`crate::joint::Assembly::pieces_of`]).
#[derive(Debug, Clone)]
pub struct BodyPart {
    own: Vec<([i32; 3], u8)>,
    /// Its water, its place among the bodies left at 0.
    water: BodyWater,
    regions: Vec<Region>,
}

/// From how many cells on two parts of a hull's making go side by side.
const WORTH_A_THREAD: usize = 2000;

impl BodyPart {
    fn of(body: &BodyMass) -> BodyPart {
        let at = |p: &[i32; 3]| p.map(|v| v as f32 * VOXEL);
        // Its own cells: the generator's, or for a body made by hand its
        // solid voxels and what they enclose by themselves.
        let own = own_cells(body);
        let places: Vec<[f32; 3]> = own.iter().map(|(c, _)| at(c)).collect();
        let halves: Vec<f32> = own.iter().map(|(_, h)| f32::from(*h) / 2.0).collect();
        // Its pieces grown into regions on their own, as each of the
        // original's bodies has its own (`sub_1403B9660`, `sub_14038F6D0`):
        // its solid voxels in order, then the cells the hull generator
        // adds whole (`sub_14038D3B0`, the flooders').
        let after: &[[i32; 3]] = body.skin.as_ref().map_or(&[], |w| &w.collision);
        // (Beside its cells' and faces' trees, with a thread to spare.)
        let (regions, (tree, skin)) = crate::par::join_if(
            body.solid.len() >= WORTH_A_THREAD,
            || crate::region::regions(&body.solid, &body.turns, after),
            || {
                let skin = match &body.skin {
                    // Only the faces the generator finds of the declared
                    // surfaces.
                    Some(water) => Skin::from_faces(&water.faces, water.entries),
                    // A body made by hand, of cells: their outer faces.
                    None => Skin::with_cuts(&places, &cuts(&body.solid)),
                };
                (CellTree::weighted(&places, &halves), skin)
            },
        );
        let own_bounds = bounds(body.solid.iter().map(|s| s.position));
        let water = BodyWater {
            body: 0,
            mass: f64::from(body.mass),
            centre: body.centre.map(f64::from),
            tree: Arc::new(tree),
            skin: Arc::new(skin),
            down: body.skin.as_ref().map_or(true, |w| w.down),
            compartments: Arc::new(body.skin.as_ref().map_or_else(Vec::new, |w| w.compartments.clone())),
            components: body.skin.as_ref().map_or(body.solid.len(), |w| w.components),
            bounds: (!body.solid.is_empty()).then_some(own_bounds),
        };
        BodyPart { own, water, regions }
    }
}

impl Hull {
    /// The hull of a vehicle whose bodies share its grid. `None` for one
    /// that weighs nothing or has nothing solid.
    pub fn of(bodies: &[BodyMass]) -> Option<Hull> {
        Hull::of_parts(bodies, &Hull::parts(bodies))
    }

    /// What a hull takes of each body by itself, body by body: side by
    /// side when there are threads to spare ([`crate::par`]), in their
    /// order.
    pub fn parts(bodies: &[BodyMass]) -> Vec<BodyPart> {
        crate::par::map(bodies.len(), || crate::par::largest_first(bodies.len(), |b| bodies[b].solid.len()), |b| BodyPart::of(&bodies[b]))
    }

    /// [`Hull::of`] with the bodies' [`Hull::parts`] made already.
    pub fn of_parts(bodies: &[BodyMass], parts: &[BodyPart]) -> Option<Hull> {
        Hull::with(&bodies.iter().collect::<Vec<_>>(), &parts.iter().collect::<Vec<_>>())
    }

    /// The hull of some of a vehicle's bodies, with their parts.
    pub fn of_some(bodies: &[&BodyMass], parts: &[&BodyPart]) -> Option<Hull> {
        Hull::with(bodies, parts)
    }

    /// The hulls of the pieces of one vehicle - the rigid bodies it is
    /// made of, each of one or more of its bodies, all in the vehicle's
    /// grid. Each body floats on its own cells, as in the original: what
    /// several bodies enclose together encloses nothing (`main` is no longer
    /// looked at).
    pub fn of_pieces(pieces: &[Vec<BodyMass>], _main: usize) -> Option<Vec<Hull>> {
        // Side by side when there are threads to spare, in their order.
        crate::par::map(pieces.len(), || crate::par::largest_first(pieces.len(), |p| pieces[p].iter().map(|b| b.solid.len()).sum()), |p| Hull::of(&pieces[p])).into_iter().collect()
    }

    fn with(bodies: &[&BodyMass], parts: &[&BodyPart]) -> Option<Hull> {
        let mass: f64 = bodies.iter().map(|b| f64::from(b.mass)).sum();
        let mut bounds = bounds(bodies.iter().flat_map(|b| &b.solid).map(|s| s.position));
        let mut solid = CellGrid::new(false);
        for s in bodies.iter().flat_map(|b| &b.solid) {
            solid.insert(s.position, true);
        }
        if mass <= 0.0 || solid.is_empty() {
            return None;
        }
        let mut centre = [0.0; 3];
        for body in bodies {
            for (sum, c) in centre.iter_mut().zip(body.centre) {
                *sum += f64::from(body.mass) * f64::from(c) / mass;
            }
        }
        let mut all: Vec<crate::mass::Solid> = bodies.iter().flat_map(|b| &b.solid).copied().collect();
        // sub_140398270 passes flooder whole cells through sub_14038D3B0
        // into the physics shape. They can replace an overlapping slope
        // with a cube and enlarge its collision bounds, but weigh nothing.
        for cell in bodies.iter().filter_map(|b| b.skin.as_ref()).flat_map(|water| &water.collision) {
            all.push(crate::mass::Solid { position: *cell, shape: 0 });
            for axis in 0..3 {
                bounds.0[axis] = bounds.0[axis].min(cell[axis]);
                bounds.1[axis] = bounds.1[axis].max(cell[axis]);
            }
        }
        let at = |p: &[i32; 3]| p.map(|v| v as f32 * VOXEL);
        let generated = bodies.iter().all(|b| b.displaced.is_some());
        // Each body's water, its own cells and regions ([`BodyPart`]).
        let waters: Vec<BodyWater> = parts.iter().enumerate().map(|(index, part)| BodyWater { body: index, ..part.water.clone() }).collect();
        // All of them together, solid voxels first: for what is shown of
        // the hull (a cell two bodies have counts for each).
        let (cells, shares, solid_count) = {
            let mut cells: Vec<([i32; 3], u8, bool)> = parts.iter().flat_map(|p| p.own.iter().map(|&(cell, halves)| (cell, halves, !solid.contains(cell)))).collect();
            cells.sort_unstable_by_key(|&(cell, _, beside)| (beside, cell));
            let solid_count = cells.iter().filter(|(_, _, beside)| !beside).count();
            (cells.iter().map(|(c, ..)| at(c)).collect::<Vec<_>>(), cells.iter().map(|(_, h, _)| f32::from(*h) / 2.0).collect::<Vec<_>>(), solid_count)
        };
        // Each body's pieces grown into regions on their own.
        let regions: Vec<Region> = parts.iter().flat_map(|p| p.regions.iter().cloned()).collect();
        let boxes = regions.iter().filter(|r| r.points.is_none()).map(|r| (r.lo, r.hi)).collect();
        let (tree, skin) = if waters.len() == 1 {
            (Arc::clone(&waters[0].tree), Arc::clone(&waters[0].skin))
        } else {
            crate::par::join_if(
                cells.len() >= WORTH_A_THREAD,
                || Arc::new(CellTree::weighted(&cells, &shares)),
                || {
                    Arc::new(match bodies.iter().map(|b| b.skin.as_ref()).collect::<Option<Vec<_>>>() {
                        // Only the faces the original's generator finds of
                        // the declared surfaces, of every body of the piece;
                        // a cell two bodies have faces in has both.
                        Some(waters) => {
                            let mut faces: Vec<([i32; 3], u64)> = waters.iter().flat_map(|w| &w.faces).copied().collect();
                            faces.sort_unstable_by_key(|(cell, _)| *cell);
                            faces.dedup_by(|next, kept| {
                                let same = next.0 == kept.0;
                                kept.1 |= if same { next.1 } else { 0 };
                                same
                            });
                            Skin::from_faces(&faces, waters.iter().map(|w| w.entries).sum())
                        }
                        // A hull made by hand, of cells: their outer faces.
                        None => Skin::with_cuts(&cells, &cuts(&all)),
                    })
                },
            )
        };
        Some(Hull {
            mass,
            centre,
            regions,
            boxes,
            extra: bodies.iter().flat_map(|b| &b.boxes).copied().collect(),
            tree,
            skin,
            down: bodies.iter().any(|b| b.skin.as_ref().map_or(true, |w| w.down)),
            waters,
            cells,
            shares,
            solid: solid_count,
            generated,
            carried: bodies.iter().flat_map(|b| &b.carried).copied().collect(),
            bounds,
            wheels: bodies.iter().flat_map(|b| &b.wheels).copied().collect(),
        })
    }

    /// The volume that displaces water, in cubic metres.
    pub fn volume(&self) -> f64 {
        self.shares.iter().map(|s| f64::from(*s)).sum::<f64>() * f64::from(VOXEL).powi(3)
    }
}

/// The cells one body displaces, with their halves: the generator's, or
/// for a body made by hand its solid voxels and the cells they enclose.
fn own_cells(body: &BodyMass) -> Vec<([i32; 3], u8)> {
    if let Some(displaced) = &body.displaced {
        return displaced.clone();
    }
    let (solid, walls, bounds) = walls_of(body);
    if solid.is_empty() {
        return Vec::new();
    }
    let mut cells: Vec<[i32; 3]> = solid.into_iter().collect();
    cells.sort_unstable();
    cells.extend(enclosed(&walls, bounds));
    cells.into_iter().map(|c| (c, 2)).collect()
}

/// The lowest and the highest of some cells.
fn bounds(cells: impl Iterator<Item = [i32; 3]>) -> ([i32; 3], [i32; 3]) {
    cells.fold(([i32::MAX; 3], [i32::MIN; 3]), |(low, high), p| ([0, 1, 2].map(|i| low[i].min(p[i])), [0, 1, 2].map(|i| high[i].max(p[i]))))
}

/// The solid voxels of a body, what keeps water out of them - the solid
/// voxels and the cells kept free for doors and the like - and the lowest
/// and highest solid voxel.
fn walls_of(body: &BodyMass) -> (HashSet<[i32; 3]>, HashSet<[i32; 3]>, ([i32; 3], [i32; 3])) {
    let solid: HashSet<[i32; 3]> = body.solid.iter().map(|s| s.position).collect();
    let bounds = bounds(solid.iter().copied());
    let mut walls = solid.clone();
    walls.extend(body.reserved.iter().copied());
    (solid, walls, bounds)
}

/// The cells a slope cuts, with the slope's outward normal (`shape::plane`);
/// a cell two different things share is left whole.
fn cuts(all: &[crate::mass::Solid]) -> crate::hash::HashMap<[i32; 3], [i32; 3]> {
    let mut cuts = crate::hash::HashMap::default();
    let mut whole = HashSet::default();
    for solid in all {
        match shape::plane(solid) {
            Some((normal, _)) => {
                if cuts.insert(solid.position, normal).is_some_and(|was| was != normal) {
                    whole.insert(solid.position);
                }
            }
            None => {
                whole.insert(solid.position);
            }
        }
    }
    cuts.retain(|cell, _| !whole.contains(cell));
    cuts
}

/// The cells within `bounds` that are not solid and that the air outside
/// does not reach when it may only go sideways and up.
///
/// The air is a block [`OPENING`] cells each way: a gap narrower than that
/// lets nothing through. Hulls of real vehicles are full of such gaps -
/// between slopes that meet at an edge, around parts that are not whole
/// voxels - and are tight all the same.
fn enclosed(walls: &HashSet<[i32; 3]>, bounds: ([i32; 3], [i32; 3])) -> Vec<[i32; 3]> {
    let m = OPENING;
    // Room for the block all around.
    let lo = bounds.0.map(|v| v - m as i32);
    let size = [0, 1, 2].map(|i| (bounds.1[i] - bounds.0[i] + 1) as usize + 2 * m);
    let count = size[0].saturating_mul(size[1]).saturating_mul(size[2]);
    if count > FILL_LIMIT {
        return Vec::new();
    }
    let index = |p: [usize; 3]| (p[1] * size[2] + p[2]) * size[0] + p[0];
    let cell = |p: [usize; 3]| [0, 1, 2].map(|i| p[i] as i32 + lo[i]);
    // One byte a cell for what is known of it (a large ship's box has tens
    // of millions of cells): whether it is free, whether the block was
    // there, whether the air reached it.
    const FREE: u8 = 1;
    const SEEN: u8 = 2;
    const REACHED: u8 = 4;
    let mut cells = vec![FREE; count];
    for wall in walls {
        let p = [0, 1, 2].map(|i| wall[i] - lo[i]);
        if (0..3).all(|i| p[i] >= 0 && (p[i] as usize) < size[i]) {
            cells[index(p.map(|v| v as usize))] &= !FREE;
        }
    }
    // The block by its lowest corner: where it fits, and how far it can go.
    let fits = |cells: &[u8], p: [usize; 3]| {
        (0..m).all(|x| (0..m).all(|y| (0..m).all(|z| cells[index([p[0] + x, p[1] + y, p[2] + z])] & FREE != 0)))
    };
    let last = size.map(|s| s - m);
    let mut queue = VecDeque::new();
    // The air starts on every face of the box but the bottom.
    for x in 0..=last[0] {
        for y in 0..=last[1] {
            for z in 0..=last[2] {
                let p = [x, y, z];
                let outer = x == 0 || z == 0 || x == last[0] || z == last[2] || y == last[1];
                if outer && fits(&cells, p) {
                    cells[index(p)] |= SEEN;
                    queue.push_back(p);
                }
            }
        }
    }
    while let Some(p) = queue.pop_front() {
        for x in 0..m {
            for y in 0..m {
                for z in 0..m {
                    cells[index([p[0] + x, p[1] + y, p[2] + z])] |= REACHED;
                }
            }
        }
        let steps: [[i32; 3]; 5] = [[1, 0, 0], [-1, 0, 0], [0, 0, 1], [0, 0, -1], [0, 1, 0]];
        for step in steps {
            let next = [0, 1, 2].map(|i| p[i] as i32 + step[i]);
            if (0..3).any(|i| next[i] < 0 || next[i] > last[i] as i32) {
                continue;
            }
            let next = next.map(|v| v as usize);
            if cells[index(next)] & SEEN == 0 && fits(&cells, next) {
                cells[index(next)] |= SEEN;
                queue.push_back(next);
            }
        }
    }
    let mut inside = Vec::new();
    for y in m..size[1] - m {
        for z in m..size[2] - m {
            for x in m..size[0] - m {
                let p = [x, y, z];
                if cells[index(p)] & (FREE | REACHED) == FREE {
                    inside.push(cell(p));
                }
            }
        }
    }
    inside
}

/// Voxels as boxes: rows along x, rows that match joined along z, and the
/// layers that match joined along y.
pub(crate) fn merge(solid: &HashSet<[i32; 3]>) -> Vec<([i32; 3], [i32; 3])> {
    let mut cells: Vec<[i32; 3]> = solid.iter().copied().collect();
    // By layer, then row, then along the row.
    cells.sort_unstable_by_key(|p| (p[1], p[2], p[0]));
    let mut rows: Vec<([i32; 3], [i32; 3])> = Vec::new();
    for p in cells {
        match rows.last_mut() {
            Some((lo, hi)) if lo[1] == p[1] && lo[2] == p[2] && hi[0] + 1 == p[0] => hi[0] = p[0],
            _ => rows.push((p, p)),
        }
    }
    // Rows of the same extent in x, next to each other in z; then the same
    // for the slabs that makes, in y.
    for axis in [2, 1] {
        let others: [usize; 2] = if axis == 2 { [1, 0] } else { [0, 2] };
        rows.sort_unstable_by_key(|(lo, hi)| (lo[others[0]], hi[others[0]], lo[others[1]], hi[others[1]], lo[axis]));
        let mut joined: Vec<([i32; 3], [i32; 3])> = Vec::new();
        for (lo, hi) in rows {
            match joined.last_mut() {
                Some((a, b))
                    if others.iter().all(|&o| a[o] == lo[o] && b[o] == hi[o]) && b[axis] + 1 == lo[axis] =>
                {
                    b[axis] = hi[axis]
                }
                _ => joined.push((lo, hi)),
            }
        }
        rows = joined;
    }
    rows
}

/// The cells of a box, lowest and highest included.
pub(crate) fn cells_of(lo: [i32; 3], hi: [i32; 3]) -> impl Iterator<Item = [i32; 3]> {
    (lo[0]..=hi[0]).flat_map(move |x| (lo[1]..=hi[1]).flat_map(move |y| (lo[2]..=hi[2]).map(move |z| [x, y, z])))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mass::Solid;

    fn body(mass: f32, centre: [f32; 3], cells: &[[i32; 3]]) -> BodyMass {
        BodyMass { mass, centre, solid: cells.iter().map(|&position| Solid { position, shape: 0 }).collect(), wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }
    }

    /// A box of voxels from `lo` to `hi`, hollow when `shell`, without a
    /// lid when `open`.
    fn tub(lo: [i32; 3], hi: [i32; 3], shell: bool, open: bool) -> Vec<[i32; 3]> {
        let mut cells = Vec::new();
        for x in lo[0]..=hi[0] {
            for y in lo[1]..=hi[1] {
                for z in lo[2]..=hi[2] {
                    let wall = x == lo[0] || x == hi[0] || z == lo[2] || z == hi[2] || y == lo[1];
                    let lid = y == hi[1];
                    if !shell || wall || (lid && !open) {
                        cells.push([x, y, z]);
                    }
                }
            }
        }
        cells
    }

    #[test]
    fn solid_voxels_become_few_boxes() {
        // A solid block is one box.
        let block = Hull::of(&[body(10.0, [0.5, 0.25, 0.0], &tub([0, 0, -1], [4, 2, 1], false, false))]).unwrap();
        assert_eq!(block.boxes, [([0, 0, -1], [4, 2, 1])]);
        assert_eq!((block.mass, block.centre, block.bounds), (10.0, [0.5, 0.25, 0.0], ([0, 0, -1], [4, 2, 1])));
        assert_eq!((block.cells.len(), block.solid), (45, 45));
        // An L: two boxes, and every voxel in exactly one of them.
        let mut cells = tub([0, 0, 0], [3, 0, 0], false, false);
        cells.extend(tub([0, 1, 0], [0, 2, 0], false, false));
        let l = Hull::of(&[body(1.0, [0.0; 3], &cells)]).unwrap();
        assert_eq!(l.boxes.len(), 2);
        let covered: usize = l.boxes.iter().map(|(lo, hi)| (0..3).map(|i| (hi[i] - lo[i] + 1) as usize).product::<usize>()).sum();
        assert_eq!(covered, cells.len());
        for c in &cells {
            assert_eq!(l.boxes.iter().filter(|(lo, hi)| (0..3).all(|i| lo[i] <= c[i] && c[i] <= hi[i])).count(), 1, "{c:?}");
        }
    }

    #[test]
    fn what_a_hull_encloses_floats_it() {
        // A closed box of 5 x 4 x 5 voxels with walls one voxel thick has
        // 3 x 2 x 3 cells of air in it; an open tub of the same size holds
        // 3 x 3 x 3 up to its rim.
        let closed = Hull::of(&[body(50.0, [0.0; 3], &tub([0, 0, 0], [4, 3, 4], true, false))]).unwrap();
        assert_eq!((closed.cells.len() - closed.solid, closed.solid), (18, 100 - 18));
        let open = Hull::of(&[body(50.0, [0.0; 3], &tub([0, 0, 0], [4, 3, 4], true, true))]).unwrap();
        assert_eq!(open.cells.len() - open.solid, 27);
        assert!((open.volume() - (open.solid + 27) as f64 / 64.0).abs() < 1e-12);
        // A gap of one voxel lets nothing in.
        let mut gap = tub([0, 0, 0], [4, 3, 4], true, true);
        gap.retain(|c| *c != [0, 2, 2]);
        let gap = Hull::of(&[body(50.0, [0.0; 3], &gap)]).unwrap();
        assert_eq!(gap.cells.len() - gap.solid, 27 + 1);
        // A hole in the side, two voxels each way, lets the air in down to
        // the hole: what is below it still holds.
        let mut holed = tub([0, 0, 0], [4, 3, 4], true, true);
        holed.retain(|c| !(c[0] == 0 && (2..=3).contains(&c[1]) && (1..=2).contains(&c[2])));
        let holed = Hull::of(&[body(50.0, [0.0; 3], &holed)]).unwrap();
        assert_eq!(holed.cells.len() - holed.solid, 9);
        // What components keep free for their doors is as tight as a wall.
        let mut door = body(50.0, [0.0; 3], &tub([0, 0, 0], [4, 3, 4], true, true));
        door.solid.retain(|s| !(s.position[0] == 0 && (2..=3).contains(&s.position[1]) && (1..=2).contains(&s.position[2])));
        door.reserved = vec![[0, 2, 1], [0, 2, 2], [0, 3, 1], [0, 3, 2]];
        let door = Hull::of(&[door]).unwrap();
        assert_eq!(door.cells.len() - door.solid, 27);
        // A plate encloses nothing.
        let plate = Hull::of(&[body(5.0, [0.0; 3], &tub([0, 0, 0], [6, 0, 6], false, false))]).unwrap();
        assert_eq!(plate.cells.len(), plate.solid);
    }

    #[test]
    fn a_hull_in_pieces_encloses_what_each_body_does() {
        // An open tub with a hole in its side, two voxels each way, and
        // the plate that shuts the hole as a piece of its own.
        let hole = |c: &[i32; 3]| c[0] == 0 && (2..=3).contains(&c[1]) && (1..=2).contains(&c[2]);
        let mut tub_cells = tub([0, 0, 0], [4, 3, 4], true, true);
        tub_cells.retain(|c| !hole(c));
        let plate: Vec<[i32; 3]> = tub([0, 0, 0], [4, 3, 4], true, true).into_iter().filter(hole).collect();
        let pieces = vec![vec![body(50.0, [0.0; 3], &tub_cells)], vec![body(1.0, [0.0; 3], &plate)]];
        // By itself the tub holds only what is below the hole.
        assert_eq!(Hull::of(&pieces[0]).map(|h| h.cells.len() - h.solid), Some(9));
        // As pieces of one vehicle each still floats on what it encloses by
        // itself: as in the original, what two bodies close together
        // encloses nothing (`read_volumes_fluids.md` 2.3).
        let hulls = Hull::of_pieces(&pieces, 0).unwrap();
        assert_eq!(hulls.iter().map(|h| (h.cells.len() - h.solid, h.solid)).collect::<Vec<_>>(), [(9, tub_cells.len()), (0, 4)]);
        let whole = Hull::of(&[pieces[0][0].clone(), pieces[1][0].clone()]).unwrap();
        assert_eq!(hulls.iter().map(|h| h.cells.len()).sum::<usize>(), whole.cells.len());
        assert_eq!((hulls[0].mass, hulls[1].mass, hulls[1].bounds), (50.0, 1.0, ([0, 2, 1], [0, 3, 2])));
        // A closed box hanging beside the tub carries what is in it itself,
        // whichever piece is the main one.
        let float = tub([8, 0, 0], [12, 3, 4], true, false);
        let pieces = vec![vec![body(50.0, [0.0; 3], &tub([0, 0, 0], [4, 3, 4], true, true))], vec![body(5.0, [0.0; 3], &float)]];
        for main in [0, 1] {
            let hulls = Hull::of_pieces(&pieces, main).unwrap();
            assert_eq!(hulls.iter().map(|h| h.cells.len() - h.solid).collect::<Vec<_>>(), [27, 18], "main {main}");
        }
        // A piece with nothing to weigh makes no hulls.
        assert_eq!(Hull::of_pieces(&[vec![body(5.0, [0.0; 3], &[[0, 0, 0]])], vec![body(0.0, [0.0; 3], &[[3, 0, 0]])]], 0), None);
    }

    #[test]
    fn what_the_generator_finds_is_what_floats() {
        // Three solid voxels, of which the generator found one whole and
        // one cut by a slope, and a cell of air: the third voxel, outside
        // the skin, floats nothing.
        let mut a = body(10.0, [0.0; 3], &[[0, 0, 0], [1, 0, 0], [5, 0, 0]]);
        a.displaced = Some(vec![([1, 0, 0], 1), ([0, 0, 0], 2), ([0, 1, 0], 2)]);
        a.carried = vec![([0.0, 0.25, 0.0], 100.0)];
        let hull = Hull::of(&[a.clone()]).unwrap();
        assert!(hull.generated);
        assert_eq!((hull.cells.len(), hull.solid), (3, 2));
        assert!((hull.volume() - 2.5 / 64.0).abs() < 1e-12);
        assert_eq!(hull.tree.amount(), 2.5);
        assert_eq!(hull.carried, [([0.0, 0.25, 0.0], 100.0)]);
        // In pieces, each body floats on its own cells.
        let mut b = body(5.0, [0.0; 3], &[[8, 0, 0]]);
        b.displaced = Some(vec![([8, 0, 0], 2)]);
        let hulls = Hull::of_pieces(&[vec![a.clone()], vec![b.clone()]], 0).unwrap();
        assert_eq!(hulls.iter().map(|h| h.volume() * 64.0).collect::<Vec<_>>(), [2.5, 1.0]);
        // A body the generator could not be run for: the old rule for all.
        b.displaced = None;
        assert!(!Hull::of(&[a, b]).unwrap().generated);
    }

    #[test]
    fn bodies_are_weighed_together() {
        let a = body(30.0, [0.0, 1.0, 0.0], &[[0, 4, 0]]);
        let b = body(10.0, [2.0, 1.0, -4.0], &[[8, 4, -16]]);
        let hull = Hull::of(&[a, b]).unwrap();
        assert_eq!((hull.mass, hull.centre), (40.0, [0.5, 1.0, -1.0]));
        assert_eq!(hull.boxes.len(), 2);
        // Nothing to weigh, nothing to make a hull of.
        assert_eq!(Hull::of(&[]), None);
        assert_eq!(Hull::of(&[body(0.0, [0.0; 3], &[[0, 0, 0]])]), None);
        assert_eq!(Hull::of(&[body(5.0, [0.0; 3], &[])]), None);
    }
}
