//! How much of a hull is under water, without looking at every cell of it
//! every tick.
//!
//! A hull floats on its cells, a voxel each ([`crate::hull::Hull::cells`]):
//! a cell pushes up with the share of its height that is under the
//! surface. Asking that of each of the 690 000 cells of a large ship every
//! tick costs more than the rest of its physics together. The original
//! keeps the cells in an octree and takes a node whole when it is wholly
//! under or wholly above the water (`reference/notes/physics_overview.md`,
//! 4.2); so does [`CellTree`]: the cells are grouped once, when the hull is
//! made, each group with how many cells it has, where their middle is and
//! the box around them, and a tick goes down only into the groups the
//! surface cuts through. A hull deep under the water or high above it costs
//! one look; one that floats costs what lies along its waterline.
//!
//! What comes out is what looking at every cell gives - the same amount
//! under water, the same point it pushes at - but for the order of the
//! sums.

use crate::definition::VOXEL;

/// At most this many cells in a group that is not divided further.
const LEAF: usize = 8;

/// Where the water's surface is.
pub trait Surface {
    /// How high the water stands at a place.
    fn height(&self, x: f64, z: f64) -> f64;
    /// The lowest and highest the water stands over a stretch, from `lo`
    /// to `hi` in x and z; a range that holds them is enough.
    fn range(&self, lo: [f64; 2], hi: [f64; 2]) -> (f64, f64);
}

/// Water that stands at one height everywhere, as the sea does here.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flat(pub f64);

impl Surface for Flat {
    #[inline]
    fn height(&self, _x: f64, _z: f64) -> f64 {
        self.0
    }
    #[inline]
    fn range(&self, _lo: [f64; 2], _hi: [f64; 2]) -> (f64, f64) {
        (self.0, self.0)
    }
}

/// What is under water of a hull.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Under {
    /// How many cells' worth: each cell counts with the share of its
    /// height that is under the surface, times its own share of a whole
    /// cell.
    pub cells: f64,
    /// The sum of the places of the cells in the world, each times its
    /// share: divided by `cells`, the point the water pushes at.
    pub moment: [f64; 3],
    /// How many groups were looked at, and how many cells one by one.
    pub groups: usize,
    pub visited: usize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Node {
    /// The box around the centres of its cells, in the hull's grid, metres.
    lo: [f32; 3],
    hi: [f32; 3],
    /// The sum of the centres of its cells, each times its share of a
    /// cell ([`CellTree::weighted`]).
    sum: [f64; 3],
    count: u32,
    /// How many cells' worth it has: the sum of their shares.
    amount: f64,
    /// For a group divided further, its first part among the nodes (its
    /// parts follow one another); otherwise its first cell.
    first: u32,
    /// How many parts it is divided into; 0 when it is not.
    parts: u8,
}

/// A hull's cells, grouped as an octree. See the module's description.
#[derive(Clone, Default, PartialEq)]
pub struct CellTree {
    /// The root first.
    nodes: Vec<Node>,
    /// The centres of the cells, in the hull's grid, in metres, in the
    /// order of the tree.
    cells: Vec<[f32; 3]>,
    /// The share of a whole cell each of them is, in the same order:
    /// the original's hull generator makes half cells where a slope cuts
    /// one (`crate::hull`).
    shares: Vec<f32>,
    /// The original's octree of the same cells (`B+32`, built by
    /// `sub_1406FF4F0` / `sub_1406FF2E0` / `sub_14020A760`), the root first,
    /// down to single cells or to the depth the walk can reach for this
    /// hull ([`CellTree::under_limited`]).
    cubes: Vec<Cube>,
}

/// A node of the original's octree. Its cube of cells is a power of two a
/// side, the root's centred on the origin of the grid (corner `-B+36`).
/// What the walk uses is not the cube: the middle is the cells' mean
/// place, the half size half the diagonal of the box around the cells
/// (0.125 m for a single cell), and the volume how many cells it holds.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Cube {
    centre: [f64; 3],
    half: f32,
    count: u32,
    /// How many whole cells' worth: half cells count half (the volume the
    /// original's cell pass gives each, `sub_140397A70`).
    volume: f64,
    first: u32,
    parts: u8,
}
impl std::fmt::Debug for CellTree {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "CellTree of {} cell(s) in {} group(s)", self.cells.len(), self.nodes.len())
    }
}

/// The bits of each of three numbers, taken in turn: cells near each other
/// come near each other in this order, and each group of an octree is a
/// run of it.
fn interleave(p: [u64; 3]) -> u64 {
    let spread = |v: u64| {
        let mut v = v & 0x1f_ffff;
        v = (v | v << 32) & 0x1f_0000_0000_ffff;
        v = (v | v << 16) & 0x1f_0000_ff00_00ff;
        v = (v | v << 8) & 0x100f_00f0_0f00_f00f;
        v = (v | v << 4) & 0x10c3_0c30_c30c_30c3;
        v = (v | v << 2) & 0x1249_2492_4924_9249;
        v
    };
    spread(p[0]) | spread(p[1]) << 1 | spread(p[2]) << 2
}

impl CellTree {
    /// Groups cells given by their centres in a hull's grid, in metres;
    /// they lie on the grid of voxels.
    pub fn new(cells: &[[f32; 3]]) -> CellTree {
        CellTree::weighted(cells, &vec![1.0; cells.len()])
    }

    /// The same, each cell counting with its share of a whole cell's
    /// volume (`shares`, as many as there are cells).
    pub fn weighted(cells: &[[f32; 3]], shares: &[f32]) -> CellTree {
        assert_eq!(cells.len(), shares.len(), "a share for every cell");
        if cells.is_empty() {
            return CellTree::default();
        }
        // As `round`, which is a call for each where the machine code may
        // not count on an instruction for it.
        let voxel = |c: f32| {
            let v = f64::from(c / VOXEL);
            (v + 0.5f64.copysign(v)) as i64
        };
        let mut low = [i64::MAX; 3];
        let mut high = [i64::MIN; 3];
        for c in cells {
            for i in 0..3 {
                low[i] = low[i].min(voxel(c[i]));
                high[i] = high[i].max(voxel(c[i]));
            }
        }
        let mut keyed: Vec<(u64, [f32; 3], f32)> =
            cells.iter().zip(shares).map(|(c, s)| (interleave([0, 1, 2].map(|i| (voxel(c[i]) - low[i]) as u64)), *c, *s)).collect();
        keyed.sort_unstable_by_key(|(key, _, _)| *key);
        let span = (0..3).map(|i| high[i] - low[i]).max().unwrap_or(0).max(1) as u64;
        let levels = (64 - span.leading_zeros()).min(21);
        let keys: Vec<u64> = keyed.iter().map(|(key, _, _)| *key).collect();
        let shares = keyed.iter().map(|(_, _, s)| *s).collect();
        let mut tree = CellTree { nodes: vec![EMPTY], cells: keyed.into_iter().map(|(_, c, _)| c).collect(), shares, cubes: Vec::new() };
        tree.build(0, &keys, 0, keys.len(), levels);
        // The original's octree, down to one level past the deepest the
        // walk goes for this hull lying square (turned, its box in the
        // world is at most 1.8 times as long: one halving more at most).
        // The root: 1024 cells centred on the grid's origin (`B+32`,
        // `sub_1403A9890` [D]; `crate::skin::ROOT_CELLS`).
        let (side, corner) = crate::skin::root(low, high);
        let cube_levels = side.trailing_zeros();
        let half_side = -corner;
        let mut placed: Vec<(u64, [i32; 3], f32)> = tree
            .cells
            .iter()
            .zip(&tree.shares)
            .map(|(c, s)| {
                let v = c.map(voxel);
                (interleave([0, 1, 2].map(|i| (v[i] + half_side) as u64)), [0, 1, 2].map(|i| v[i] as i32), *s)
            })
            .collect();
        placed.sort_unstable_by_key(|(key, _, _)| *key);
        let most = depth_limit((span + 1) as f64 * f64::from(VOXEL)).saturating_add(1).min(cube_levels);
        tree.cubes.push(Cube { centre: [0.0; 3], half: 0.0, count: 0, volume: 0.0, first: 0, parts: 0 });
        tree.build_cube(0, &placed, side as u32, cube_levels, 0, most);
        tree
    }

    /// Makes cube `at` of the cells `placed` (key, voxel), all in one cube
    /// of `size` cells, `level` bits of each axis left in their keys.
    fn build_cube(&mut self, at: usize, placed: &[(u64, [i32; 3], f32)], size: u32, level: u32, depth: u32, most: u32) {
        let volume = placed.iter().map(|(_, _, s)| f64::from(*s)).sum();
        let mut cube = Cube { centre: [0.0; 3], half: 0.125, count: placed.len() as u32, volume, first: 0, parts: 0 };
        // The mean of the cells' middles, and the box around the cells.
        let (mut low, mut high) = ([i32::MAX; 3], [i32::MIN; 3]);
        let mut sum = [0.0f64; 3];
        for (_, v, share) in placed {
            for i in 0..3 {
                sum[i] += f64::from(v[i] as f32 * VOXEL) * f64::from(*share);
                low[i] = low[i].min(v[i]);
                high[i] = high[i].max(v[i]);
            }
        }
        // Weighted by the cells' volumes (`sub_1406FF2E0`).
        cube.centre = sum.map(|s| if volume > 0.0 { s / volume } else { 0.0 });
        if size > 1 {
            let d = [0, 1, 2].map(|i| f64::from((high[i] - low[i] + 1) as f32 * VOXEL));
            cube.half = ((d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() * 0.5) as f32;
        }
        if size > 1 && level > 0 && depth < most {
            let shift = 3 * (level - 1);
            let mut runs = Vec::with_capacity(8);
            let mut from = 0;
            while from < placed.len() {
                let part = placed[from].0 >> shift & 7;
                let to = from + placed[from..].partition_point(|(k, _, _)| *k >> shift & 7 == part);
                runs.push((from, to));
                from = to;
            }
            let first = self.cubes.len();
            self.cubes.resize(first + runs.len(), cube);
            cube.first = first as u32;
            cube.parts = runs.len() as u8;
            for (i, (from, to)) in runs.into_iter().enumerate() {
                self.build_cube(first + i, &placed[from..to], size / 2, level - 1, depth + 1, most);
            }
        }
        self.cubes[at] = cube;
    }
    /// Makes node `at` of the cells from `start` to `end`, which share all
    /// bits of their keys above `level` times three.
    fn build(&mut self, at: usize, keys: &[u64], start: usize, end: usize, level: u32) {
        if end - start <= LEAF || level == 0 {
            let mut node = Node { first: start as u32, parts: 0, ..EMPTY };
            for (c, s) in self.cells[start..end].iter().zip(&self.shares[start..end]) {
                node.take(c, *s);
            }
            self.nodes[at] = node;
            return;
        }
        let shift = 3 * (level - 1);
        let mut runs = Vec::with_capacity(8);
        let mut from = start;
        while from < end {
            let part = keys[from] >> shift & 7;
            let to = from + keys[from..end].partition_point(|k| *k >> shift & 7 == part);
            runs.push((from, to));
            from = to;
        }
        if runs.len() == 1 {
            // All in one eighth: the same group, a level down.
            self.build(at, keys, start, end, level - 1);
            return;
        }
        let first = self.nodes.len();
        self.nodes.resize(first + runs.len(), EMPTY);
        let mut node = Node { first: first as u32, parts: runs.len() as u8, ..EMPTY };
        for (i, (from, to)) in runs.into_iter().enumerate() {
            self.build(first + i, keys, from, to, level - 1);
            node.join(&self.nodes[first + i]);
        }
        self.nodes[at] = node;
    }

    /// How many cells there are.
    pub fn len(&self) -> usize {
        self.cells.len()
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    /// How many whole cells' worth there are: the cells' shares together.
    pub fn amount(&self) -> f64 {
        self.nodes.first().map_or(0.0, |root| root.amount)
    }

    /// How many groups there are.
    pub fn groups(&self) -> usize {
        self.nodes.len()
    }

    /// The box in the world that the cells take up, cells whole, when the
    /// point `origin` of the grid is at `at` and the hull is turned by
    /// `turn` (as [`CellTree::under`] has them): a box that holds the
    /// turned box around them. `None` without cells.
    pub fn world_box(&self, origin: [f64; 3], at: [f64; 3], turn: [[f64; 3]; 3]) -> Option<([f64; 3], [f64; 3])> {
        let root = self.nodes.first().filter(|n| n.count > 0)?;
        let cell = f64::from(VOXEL) / 2.0;
        let middle = [0, 1, 2].map(|i| (f64::from(root.lo[i]) + f64::from(root.hi[i])) / 2.0 - origin[i]);
        let half = [0, 1, 2].map(|i| (f64::from(root.hi[i]) - f64::from(root.lo[i])) / 2.0 + cell);
        let world = [0, 1, 2].map(|i| at[i] + turn[i][0] * middle[0] + turn[i][1] * middle[1] + turn[i][2] * middle[2]);
        let reach = [0, 1, 2].map(|i| turn[i][0].abs() * half[0] + turn[i][1].abs() * half[1] + turn[i][2].abs() * half[2]);
        Some(([0, 1, 2].map(|i| world[i] - reach[i]), [0, 1, 2].map(|i| world[i] + reach[i])))
    }

    /// What is under water of the hull, when the point `origin` of its grid
    /// is at `at` in the world and the hull is turned by `turn` (a matrix
    /// of rows: a direction in the grid times it is that direction in the
    /// world). A cell counts with the share of its height, a voxel, that is
    /// under the surface over its centre.
    pub fn under(&self, origin: [f64; 3], at: [f64; 3], turn: [[f64; 3]; 3], water: &impl Surface) -> Under {
        let mut under = Under::default();
        let mut local = [0.0f64; 3];
        if let Some(root) = self.nodes.first().filter(|n| n.count > 0) {
            let reach = [0, 1, 2].map(|i| [0, 1, 2].map(|j| turn[i][j].abs()));
            let walk = Walk { tree: self, origin, at, turn, reach, half: f64::from(VOXEL) / 2.0 };
            walk.node(root, water, &mut under, &mut local);
        }
        // The cells' places in the world: `at` plus the turned places from
        // the origin, so the sum is `at` times the amount plus the turned sum.
        let turned = [0, 1, 2].map(|i| turn[i][0] * local[0] + turn[i][1] * local[1] + turn[i][2] * local[2]);
        under.moment = [0, 1, 2].map(|i| at[i] * under.cells + turned[i]);
        under
    }

    /// What is under water of the hull as the original works it out
    /// (`sub_140757470`): its octree walked down to `limit` levels
    /// ([`depth_limit`]), the water asked at a node's middle (its cells'
    /// mean place); a node whose sphere (half its box's diagonal) is under
    /// the water there counts all its cells, at its middle; one the surface
    /// cuts is opened, and at the limit (or at a single cell) counts the
    /// share of its sphere's height under the surface, at its middle; one
    /// above counts nothing. Arguments as for [`CellTree::under`].
    pub fn under_limited(&self, origin: [f64; 3], at: [f64; 3], turn: [[f64; 3]; 3], water: &impl Surface, limit: u32) -> Under {
        let mut under = Under::default();
        if let Some(root) = self.cubes.first().filter(|c| c.count > 0) {
            self.cube(root, 0, limit, origin, at, turn, water, &mut under);
        }
        under
    }

    #[allow(clippy::too_many_arguments)]
    fn cube(&self, cube: &Cube, depth: u32, limit: u32, origin: [f64; 3], at: [f64; 3], turn: [[f64; 3]; 3], water: &impl Surface, under: &mut Under) {
        under.groups += 1;
        let d = [0, 1, 2].map(|i| f64::from(cube.centre[i]) - origin[i]);
        let c = [0, 1, 2].map(|i| at[i] + turn[i][0] * d[0] + turn[i][1] * d[1] + turn[i][2] * d[2]);
        let half = f64::from(cube.half);
        // The original first takes a cube 100 m under the lowest water of
        // the patch whole without asking the water, and leaves one above
        // its highest without asking; asking the water at the cube's middle
        // comes to the same in both.
        let height = water.height(c[0], c[2]);
        let count = |share: f64, under: &mut Under| {
            let n = share * cube.volume;
            under.cells += n;
            for i in 0..3 {
                under.moment[i] += c[i] * n;
            }
        };
        if cube.parts == 0 || depth >= limit {
            under.visited += 1;
            let share = (height - c[1] + half) / (half + half);
            if share > 0.0 {
                count(share.min(1.0), under);
            }
        } else if height > half + c[1] {
            count(1.0, under);
        } else if c[1] - half <= height {
            let first = cube.first as usize;
            for part in &self.cubes[first..first + cube.parts as usize] {
                self.cube(part, depth + 1, limit, origin, at, turn, water, under);
            }
        }
    }
}

/// How deep the original's buoyancy walk goes for a body whose box in the
/// world has this largest side, in metres (`sub_14039C300`, 0x14039c4c7:
/// its 9th argument to `sub_140757470`, `r10d`): 10 levels, one less for
/// each halving of the side down to 8 m - with no floor, unlike the skin's
/// depths (`crate::skin::depths`). Read from the disassembly; the root
/// cube's place in the grid (here: from the lowest cell) was not.
pub fn depth_limit(largest: f64) -> u32 {
    let mut limit = 10i32;
    let mut side = largest as f32;
    // (Nothing below 0 tells it from -1, and an endless box ends here.)
    while side > 8.0 && limit >= 0 {
        side *= 0.5;
        limit -= 1;
    }
    // A negative limit is a huge one as the original compares it.
    if limit < 0 {
        u32::MAX
    } else {
        limit as u32
    }
}

const EMPTY: Node = Node { lo: [f32::MAX; 3], hi: [f32::MIN; 3], sum: [0.0; 3], count: 0, amount: 0.0, first: 0, parts: 0 };

impl Node {
    fn take(&mut self, c: &[f32; 3], share: f32) {
        for i in 0..3 {
            self.lo[i] = self.lo[i].min(c[i]);
            self.hi[i] = self.hi[i].max(c[i]);
            self.sum[i] += f64::from(c[i]) * f64::from(share);
        }
        self.count += 1;
        self.amount += f64::from(share);
    }

    fn join(&mut self, other: &Node) {
        for i in 0..3 {
            self.lo[i] = self.lo[i].min(other.lo[i]);
            self.hi[i] = self.hi[i].max(other.hi[i]);
            self.sum[i] += other.sum[i];
        }
        self.count += other.count;
        self.amount += other.amount;
    }
}

/// One look at a hull: what stays the same from group to group.
struct Walk<'a> {
    tree: &'a CellTree,
    origin: [f64; 3],
    at: [f64; 3],
    turn: [[f64; 3]; 3],
    /// The turn's numbers without their signs: how far a box reaches in
    /// the world along each axis.
    reach: [[f64; 3]; 3],
    /// Half a cell's height.
    half: f64,
}

impl Walk<'_> {
    /// Adds what is under water of a group: to `under.cells` the amount,
    /// to `local` the sum of the cells' places from the origin, in the grid,
    /// each times its share.
    fn node(&self, node: &Node, water: &impl Surface, under: &mut Under, local: &mut [f64; 3]) {
        under.groups += 1;
        // The box around the cells' centres, in the world.
        let middle = [0, 1, 2].map(|i| (f64::from(node.lo[i]) + f64::from(node.hi[i])) / 2.0 - self.origin[i]);
        let half = [0, 1, 2].map(|i| (f64::from(node.hi[i]) - f64::from(node.lo[i])) / 2.0);
        let world = [0, 1, 2].map(|i| self.at[i] + self.turn[i][0] * middle[0] + self.turn[i][1] * middle[1] + self.turn[i][2] * middle[2]);
        let reach = [0, 1, 2].map(|i| self.reach[i][0] * half[0] + self.reach[i][1] * half[1] + self.reach[i][2] * half[2]);
        let (low, high) = water.range([world[0] - reach[0], world[2] - reach[2]], [world[0] + reach[0], world[2] + reach[2]]);
        if world[1] + reach[1] <= low - self.half {
            // Every cell wholly under.
            let n = node.amount;
            under.cells += n;
            for i in 0..3 {
                local[i] += node.sum[i] - n * self.origin[i];
            }
            return;
        }
        if world[1] - reach[1] >= high + self.half {
            // Every cell wholly above.
            return;
        }
        let first = node.first as usize;
        if node.parts > 0 {
            for part in &self.tree.nodes[first..first + node.parts as usize] {
                self.node(part, water, under, local);
            }
            return;
        }
        let range = first..first + node.count as usize;
        for (c, share) in self.tree.cells[range.clone()].iter().zip(&self.tree.shares[range]) {
            under.visited += 1;
            let d = [0, 1, 2].map(|i| f64::from(c[i]) - self.origin[i]);
            let p = [0, 1, 2].map(|i| self.at[i] + self.turn[i][0] * d[0] + self.turn[i][1] * d[1] + self.turn[i][2] * d[2]);
            let depth = water.height(p[0], p[2]) - p[1];
            // How much of the cell's height is under the surface.
            let part = ((self.half + depth) / (2.0 * self.half)).clamp(0.0, 1.0) * f64::from(*share);
            if part > 0.0 {
                under.cells += part;
                for i in 0..3 {
                    local[i] += d[i] * part;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A turn about an axis, as a matrix of rows.
    fn turn(axis: [f64; 3], angle: f64) -> [[f64; 3]; 3] {
        let n = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        let [x, y, z] = axis.map(|v| v / n);
        let (s, c) = angle.sin_cos();
        let t = 1.0 - c;
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ]
    }

    /// Every cell by itself, as the water was worked out before there were
    /// groups: `cells` from the origin, `p = at + turn * c`, a share of
    /// `(half - p.y) / voxel`. With `narrow` the cells are first made `f32`
    /// from the origin, as they were kept then.
    /// Also returns how many cells are near the surface: partly under, or
    /// within a hundredth of a millimetre of being so.
    fn one_by_one(cells: &[[f32; 3]], origin: [f64; 3], at: [f64; 3], m: [[f64; 3]; 3], narrow: bool) -> (f64, [f64; 3], usize) {
        let cell = f64::from(VOXEL);
        let (mut under, mut moment, mut near) = (0.0, [0.0; 3], 0);
        for c in cells {
            let d: [f64; 3] = if narrow {
                [0, 1, 2].map(|i| f64::from(c[i] - origin[i] as f32))
            } else {
                [0, 1, 2].map(|i| f64::from(c[i]) - origin[i])
            };
            let p = [0, 1, 2].map(|i| at[i] + m[i][0] * d[0] + m[i][1] * d[1] + m[i][2] * d[2]);
            let part = ((cell / 2.0 - p[1]) / cell).clamp(0.0, 1.0);
            if p[1].abs() < cell / 2.0 + 1e-5 {
                near += 1;
            }
            if part > 0.0 {
                under += part;
                for i in 0..3 {
                    moment[i] += p[i] * part;
                }
            }
        }
        (under, moment, near)
    }

    /// A hull of some size and no simple shape: a hollow box, full of
    /// cells inside, with a keel and a tower off its middle, far from the
    /// grid's origin.
    fn ship() -> Vec<[f32; 3]> {
        let mut cells = Vec::new();
        for x in -60..60 {
            for y in -6..10 {
                for z in -14i32..14 {
                    let keel = y < -2 && z.abs() > 4 + (y + 6);
                    let tower = y > 5 && !(-10..10).contains(&x);
                    if !keel && !tower {
                        cells.push([x as f32 * VOXEL + 30.0, y as f32 * VOXEL, z as f32 * VOXEL - 12.5]);
                    }
                }
            }
        }
        cells
    }

    #[test]
    fn groups_give_what_every_cell_gives() {
        let cells = ship();
        let tree = CellTree::new(&cells);
        assert_eq!(tree.len(), cells.len());
        let origin = [30.1, 0.3, -12.6];
        let mut seen_deep = false;
        // The largest differences to the old way: in the amount, as a share,
        // and in the point pushed at, in metres.
        let (mut most_amount, mut most_point) = (0.0f64, 0.0f64);
        for (axis, angle) in [([1.0, 0.0, 0.0], 0.0), ([1.0, 0.0, 0.0], 0.3), ([0.0, 0.0, 1.0], -0.7), ([0.3, 1.0, 0.2], 1.1), ([1.0, 0.5, -0.4], 2.9)] {
            let m = turn(axis, angle);
            for y in [-40.0, -3.1, -1.0, 0.0, 0.07, 0.6, 1.9, 2.2, 40.0] {
                let at = [1000.25, y, -2000.5];
                let grouped = tree.under(origin, at, m, &Flat(0.0));
                let (cells_under, moment, _) = one_by_one(&cells, origin, at, m, false);
                let scale = cells.len() as f64;
                assert!((grouped.cells - cells_under).abs() <= 1e-9 * scale, "{axis:?} {angle} {y}: {} against {cells_under}", grouped.cells);
                for i in 0..3 {
                    // The sums are of the places in the world, some
                    // thousand metres from 0.
                    assert!((grouped.moment[i] - moment[i]).abs() <= 1e-9 * scale * 3000.0, "{axis:?} {angle} {y}: {:?} against {moment:?}", grouped.moment);
                }
                if cells_under > 0.0 {
                    // Against the old way, which kept the cells in f32 from
                    // the centre of mass: a cell is then off by up to two
                    // micrometres here, which moves a cell near the
                    // surface by up to a hundred-thousandth of its share.
                    let (old_under, old_moment, near) = one_by_one(&cells, origin, at, m, true);
                    let off = (grouped.cells - old_under).abs();
                    assert!(off <= 1e-5 * near as f64 + 1e-9, "{axis:?} {angle} {y}: {} against {old_under}, {near} near", grouped.cells);
                    most_amount = most_amount.max(off / old_under);
                    for i in 0..3 {
                        let apart = (grouped.moment[i] / grouped.cells - old_moment[i] / old_under).abs();
                        assert!(apart < 1e-3, "{axis:?} {angle} {y}: {apart}");
                        most_point = most_point.max(apart);
                    }
                }
                // Wholly under or wholly above: a single look.
                if y.abs() > 30.0 {
                    assert_eq!((grouped.groups, grouped.visited), (1, 0), "{y}");
                    seen_deep = true;
                } else {
                    assert!(grouped.visited < cells.len(), "{axis:?} {angle} {y}: {} of {}", grouped.visited, cells.len());
                }
            }
        }
        assert!(seen_deep);
        eprintln!("physics: grouped water against the old way: amount off by at most {most_amount:.1e} of it, the point by {most_point:.1e} m");
        // Level in the water, a ship looks at about the cells along its
        // waterline: some layers of them, not all sixteen.
        let level = tree.under(origin, [0.0, 0.07, 0.0], turn([1.0, 0.0, 0.0], 0.0), &Flat(0.0));
        assert!(level.visited * 4 < cells.len(), "{} of {}", level.visited, cells.len());
    }

    #[test]
    fn waves_are_followed_cell_by_cell() {
        // Water that is not flat: the groups are taken whole only where
        // the water over all of them is above or below them.
        struct Slope;
        impl Surface for Slope {
            fn height(&self, x: f64, _z: f64) -> f64 {
                x * 0.1
            }
            fn range(&self, lo: [f64; 2], hi: [f64; 2]) -> (f64, f64) {
                (lo[0] * 0.1, hi[0] * 0.1)
            }
        }
        let cells = ship();
        let tree = CellTree::new(&cells);
        let origin = [30.0, 0.0, -12.5];
        let m = turn([0.0, 1.0, 0.0], 0.4);
        let at = [0.0, 0.5, 0.0];
        let grouped = tree.under(origin, at, m, &Slope);
        let (mut amount, mut moment) = (0.0, [0.0; 3]);
        for c in &cells {
            let d = [0, 1, 2].map(|i| f64::from(c[i]) - origin[i]);
            let p = [0, 1, 2].map(|i| at[i] + m[i][0] * d[0] + m[i][1] * d[1] + m[i][2] * d[2]);
            let part = ((0.125 + p[0] * 0.1 - p[1]) / 0.25).clamp(0.0, 1.0);
            amount += part;
            for i in 0..3 {
                moment[i] += p[i] * part;
            }
        }
        assert!(amount > 100.0 && amount < cells.len() as f64 - 100.0);
        assert!((grouped.cells - amount).abs() < 1e-6, "{} against {amount}", grouped.cells);
        for i in 0..3 {
            assert!((grouped.moment[i] - moment[i]).abs() < 1e-4);
        }
    }

    #[test]
    fn the_original_walk_counts_cubes_down_to_its_limit() {
        assert_eq!((depth_limit(4.0), depth_limit(8.0), depth_limit(8.5), depth_limit(126.0), depth_limit(300.0)), (10, 10, 9, 6, 4));
        assert_eq!(depth_limit(8.0 * 2048.0), u32::MAX);
        assert_eq!((depth_limit(f64::INFINITY), depth_limit(1e300), depth_limit(f64::NAN)), (u32::MAX, u32::MAX, 10));
        // A box of 2 x 1 x 4 m (under 8 m: every cube down to a cell):
        // the same amount under water as cell by cell; the point pushed at
        // from cube middles.
        let mut small = Vec::new();
        for x in 0..8 {
            for y in 0..4 {
                for z in 0..16 {
                    small.push([x as f32 * VOXEL, y as f32 * VOXEL, z as f32 * VOXEL]);
                }
            }
        }
        let tree = CellTree::new(&small);
        let m = turn([1.0, 0.0, 0.2], 0.3);
        for y in [-3.0, -0.4, 0.1, 0.33, 3.0] {
            let at = [5.0, y, 2.0];
            let exact = tree.under([1.0, 0.5, 2.0], at, m, &Flat(0.0));
            let original = tree.under_limited([1.0, 0.5, 2.0], at, m, &Flat(0.0), depth_limit(4.0));
            assert!((exact.cells - original.cells).abs() < 1e-9, "{y}: {} {}", exact.cells, original.cells);
            if exact.cells > 0.0 {
                for i in 0..3 {
                    let apart = (exact.moment[i] / exact.cells - original.moment[i] / original.cells).abs();
                    assert!(apart < 1e-6, "{y}: {apart}");
                }
            }
        }
        // The ship of these tests, 30 m long, far from its grid's origin
        // (a root cube of 256 m): to depth 7, nodes of 2 m, as for a ship
        // of 60 m. The amount near what counting every cell gives, from
        // fewer looks.
        let cells = ship();
        let tree = CellTree::new(&cells);
        let at = [0.0, 0.07, 0.0];
        let exact = tree.under([30.0, 0.0, -12.5], at, turn([1.0, 0.0, 0.0], 0.05), &Flat(0.0));
        let coarse = tree.under_limited([30.0, 0.0, -12.5], at, turn([1.0, 0.0, 0.0], 0.05), &Flat(0.0), 7);
        println!(
            "physics: buoyancy of a ship of {} cells: {:.1} cells under cell by cell ({} groups, {} cells looked at), {:.1} by cubes to depth 7 ({} cubes)",
            cells.len(),
            exact.cells,
            exact.groups,
            exact.visited,
            coarse.cells,
            coarse.groups
        );
        assert!((exact.cells - coarse.cells).abs() < 0.1 * exact.cells && coarse.groups < exact.groups);
    }

    #[test]
    fn no_cells_nothing_under() {
        let tree = CellTree::new(&[]);
        assert_eq!(tree.under([0.0; 3], [0.0, -5.0, 0.0], turn([1.0, 0.0, 0.0], 0.0), &Flat(0.0)).cells, 0.0);
        let one = CellTree::new(&[[0.0, 0.0, 0.0]]);
        let half = one.under([0.0; 3], [0.0, 0.0, 0.0], turn([1.0, 0.0, 0.0], 0.0), &Flat(0.0));
        assert!((half.cells - 0.5).abs() < 1e-12);
        // A half cell counts half, whole or partly under.
        let shared = CellTree::weighted(&[[0.0, 0.0, 0.0], [0.25, 0.0, 0.0]], &[1.0, 0.5]);
        assert_eq!(shared.amount(), 1.5);
        let deep = shared.under([0.0; 3], [0.0, -5.0, 0.0], turn([1.0, 0.0, 0.0], 0.0), &Flat(0.0));
        assert!((deep.cells - 1.5).abs() < 1e-12 && (deep.moment[0] - 0.125).abs() < 1e-12, "{deep:?}");
        let level = shared.under([0.0; 3], [0.0, 0.0, 0.0], turn([1.0, 0.0, 0.0], 0.0), &Flat(0.0));
        assert!((level.cells - 0.75).abs() < 1e-12, "{level:?}");
    }
}
