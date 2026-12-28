//! What the water and the air do to a hull's skin: drag and lift on its
//! outer faces (`reference/notes/physics_overview.md` 4.3, `flight.md` 2.2).
//!
//! The original keeps the outer faces of a body in an octree (`B+208`):
//! each node holds, for each of its face directions, the faces' summed
//! area and their area-weighted mean place. Each tick a worker
//! (`sub_14039C300` -> `sub_1407577F0`) walks that tree against the body's
//! wave patch: a node wholly under the surface gets the water's forces
//! (`sub_14039E7E0` -> `sub_14039EAA0`) on all its directions at once, a
//! node wholly above it the air's (`sub_14039F600` -> `sub_14039F8A0`), and
//! only nodes the surface cuts are opened, down to a depth that shrinks as
//! the body grows. Every (node, direction) gives one force at its mean
//! place; all of them are summed into one force and one moment at the
//! centre of mass (`sub_14039BEC0`).
//!
//! [`Skin`] is that tree, built once with the hull (off the tick thread)
//! from its cells: every face of a cell with no cell beyond it, of a
//! sixteenth of a square metre, in one of six directions. The original has
//! 58 directions - slopes and their diagonals - from the definitions'
//! surfaces; here a slope is steps, as for floating.
//!
//! A tick costs one look per node the walk reaches: for a small boat
//! every face cell along and under the waterline, for a ship of 100 m
//! nodes of 4 m and more (the depth limits of [`depths`]).

use crate::buoyancy::Flat;
use crate::definition::VOXEL;
use crate::flight::air;
use crate::waves::Patch;

/// The side of the root cube of the original's skin and volume trees, in
/// cells, centred on the grid's origin: 1024 (256 m), with half 512
/// (`sub_1403A9890`: `B+32`/`B+36` and `B+200`/`B+204`, 0x1403a98b4,
/// 0x1403a9923 [D]; `read_water.md` 0). A node at depth `d` is `1024 >> d`
/// cells a side. A hull reaching further than 512 cells from its origin
/// (which the generator refuses) gets a larger root.
///
/// A node is tested as the original finishes them (`sub_1406FED20` ->
/// `sub_14020AA20` [D], `read_water.md` 1.4): a single cell at its centre
/// with half 0.125 m, any larger node at the middle of the box around its
/// cells' cubes with half the box's diagonal.
pub const ROOT_CELLS: u32 = 1024;
/// For fitting only: [`AIR_ON_FACES`] from now on.
#[doc(hidden)]
pub static FIT_AIR_FACES: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(AIR_ON_FACES);
pub fn air_on_faces() -> bool {
    FIT_AIR_FACES.load(std::sync::atomic::Ordering::Relaxed)
}
/// The side, in cells, and the lowest corner of the root cube that holds
/// cells from `low` to `high` ([`ROOT_CELLS`]).
pub(crate) fn root(low: [i64; 3], high: [i64; 3]) -> (u64, i64) {
    let reach = (0..3).map(|i| (-low[i]).max(high[i] + 1)).max().unwrap_or(1).max(1) as u64;
    let size = (2 * reach).next_power_of_two().max(u64::from(ROOT_CELLS));
    (size, -((size / 2) as i64))
}

/// The six directions of a face, outward.
pub const WAYS: [[i32; 3]; 6] = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];

/// The game's constants of the water's forces (`C`, `sub_1401B2DD0`;
/// `physics_overview.md` 4 has the table): `drag_factor_linear_pressure`,
/// `_quadratic_pressure`, `falloff_power_pressure`, and the same of
/// suction.
pub const PRESSURE_LINEAR: f32 = 15.0;
pub const PRESSURE_QUADRATIC: f32 = 17.0;
pub const PRESSURE_FALLOFF: f32 = 2.5;
pub const SUCTION_LINEAR: f32 = 12.0;
pub const SUCTION_QUADRATIC: f32 = 5.0;
pub const SUCTION_FALLOFF: f32 = 0.3;
/// `water_drag_factor` and `water_drag_weight_factor_multiplier`: the
/// factor of the viscous drag, 1 up to 2 t, rising to 5 at 25 t.
pub const WATER_DRAG_FACTOR: f32 = 1.0;
pub const WATER_DRAG_WEIGHT: f32 = 4.0;
/// `water_density` (the real one; buoyancy divides it, the skin does not).
pub const WATER_DENSITY: f32 = 1000.0;
/// `viscous_resistance_factor`.
pub const VISCOUS_RESISTANCE: f32 = 0.5;
/// `slamming_force_multiplier`.
pub const SLAMMING: f32 = 100.0;
/// `wave_velocity_factor` and `wave_velocity_factor_reverse`: the share of
/// the water's own motion taken off a face's, the second for water that
/// goes down.
pub const WAVE_VELOCITY: f32 = 0.5;
pub const WAVE_VELOCITY_REVERSE: f32 = 0.3;
/// For fitting only: factors on the water's pressure and suction, and on
/// its viscous drag (f32 bits; 1.0 is the original's).
#[doc(hidden)]
pub static FIT_PRESSURE: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x3f80_0000);
#[doc(hidden)]
pub static FIT_VISCOUS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x3f80_0000);
/// The slamming counts the speed into the surface up to this, m/s (5.0).
const SLAM_SPEED: f32 = 5.0;
/// A face's force is held to its speed times the body's mass times this:
/// at most half of the body's momentum at that speed in one tick
/// (`0.5 / 60`, 0x14039F51C).
const MOMENTUM_SHARE: f32 = 0.5 / 60.0;
/// The friction coefficient's terms: `(20 / (s * L * 1e6 + 10) + 1.5) *
/// 0.00075` in water, with 55248.621 in place of 1e6 in the air.
const FRICTION_SPEED_WATER: f32 = 1_000_000.0;
/// Deeper than this under the lowest of the patch's heights, a node is
/// taken as under a flat sea at 0 without asking the water.
const DEEP: f64 = 100.0;
/// A node's direction with no more area than this is skipped (1e-5).
const NO_AREA: f32 = 0.000_01;

/// Whether the air acts on the faces too, as it does in the original on
/// every host vehicle body above the water, unconditionally
/// (`sub_14039F600` / `sub_14039F8A0`, `read_aero.md` 2): nothing while the
/// body's centre of mass goes through the air slower than 15 m/s, then a
/// push against each face that meets the air, a lesser one along the
/// inward normal of each lee face, lift along the normal of faces looking
/// up, a viscous drag, no limit per face, all times the air's thickness at
/// the centre of mass ([`crate::flight::air::face`]). Held against the
/// original's recordings of five pilotless aircraft (`truth-air2`, 2026-11-17)
/// with the original's damping `D` of 0.1 out of the water (then a switch):
/// the elevator plane climbs at most 81.6 m/s with it and 67.7 without
/// (the original 86.4); the coaxial rotorcraft 14.7 and 13.9 (12.3); the
/// quadcopter alike either way.
pub const AIR_ON_FACES: bool = true;
/// The slamming term divides a face's area by `B+1944`, which the hull
/// generator fills with the summed area of the outer faces
/// (`sub_140396FB0`, `physics_overview.md` 4.2): the area of the whole
/// skin. False divides by 1 (for comparison only).
pub const SLAM_AREA_IS_SKIN: bool = true;
/// UNVERIFIED (as in `flight::air::face`): the length in the friction
/// term (`B+152 - B+128`, an extent of the hull) is taken as its extent
/// along z. Above a centimetre a second it changes the friction by less
/// than a thousandth.
pub const LENGTH_IS_Z: bool = true;
/// UNVERIFIED: the original's slamming test compares the speed into the
/// surface with the surface normal's height times (water height in the
/// world - the face's height from the centre of mass), mixing two frames;
/// kept as compiled when true.
pub const SLAM_TEST_AS_COMPILED: bool = true;

/// One direction of a node: the faces' area and their mean place, in the
/// hull's grid, metres.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Side {
    area: f32,
    at: [f32; 3],
}

#[derive(Debug, Clone, PartialEq)]
struct Node {
    /// The middle of its cube of cells, in the hull's grid, and half its
    /// side, metres.
    centre: [f32; 3],
    half: f32,
    /// The directions it has faces in (of the 58, [`dir`]), each once.
    sides: Vec<(u8, Side)>,
    /// Its parts, one after another, when it has any.
    first: u32,
    parts: u8,
}

/// A hull's outer faces as the original's tree. See the module's
/// description.
#[derive(Clone, Default, PartialEq)]
pub struct Skin {
    nodes: Vec<Node>,
    /// All of its area, m2.
    pub area: f32,
    /// The hull's extent along z, m ([`LENGTH_IS_Z`]).
    pub length: f32,
    /// How many faces it was made of.
    pub faces: usize,
    /// `n` of the damping's test (`B+1948`, `read_water.md` 3.1): the
    /// entries of the voxel lists of the components (non-solid voxels
    /// too); for a hull made by hand of cells, its cells.
    pub entries: usize,
}

impl std::fmt::Debug for Skin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Skin of {} face(s), {:.2} m2, in {} node(s)", self.faces, self.area, self.nodes.len())
    }
}

/// The depths of the walk for a body whose box in the world has this
/// largest side, in metres (`sub_14039C300`, 0x14039c4c7..): below the
/// first, nodes are opened whatever the water; beyond the second, none
/// is. 7 and 10 up to 8 m, one less for each doubling above, at least 2
/// and 4.
pub fn depths(largest: f64) -> (u32, u32) {
    let (mut least, mut most) = (7u32, 10u32);
    let mut side = largest;
    while side > 8.0 {
        side *= 0.5;
        if least > 2 {
            least -= 1;
        }
        if most > 4 {
            most -= 1;
        }
    }
    (least, most)
}

/// The bits of each of three numbers, taken in turn.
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

/// Whether the skin is only the faces the outside water reaches (true) or
/// every face with no cell beyond it (false, as first ported). The original
/// grows its skin from one face across the faces joined to it by an edge
/// (`sub_140396FB0` steps a front of loops, `sub_1403A0210` inserts each
/// face reached, read 2026-11-18 [D]), so the walls of a closed room inside
/// a hull, joined to no outer face, never become skin [I: that the seed is
/// an outer face].
pub const OUTER_ONLY: bool = true;
#[doc(hidden)]
pub static FIT_OUTER: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(OUTER_ONLY);
fn outer_only() -> bool {
    FIT_OUTER.load(std::sync::atomic::Ordering::Relaxed)
}

/// The empty cells of a hull's box (one cell larger each way) that join the
/// outside: a flood through the empty cells from a corner.
struct Outside {
    low: [i32; 3],
    size: [usize; 3],
    reached: Vec<bool>,
}

impl Outside {
    /// None when the box is too large to flood (every face then counts).
    fn new(set: &crate::hash::HashSet<[i32; 3]>, low: [i32; 3], high: [i32; 3]) -> Option<Outside> {
        let low = low.map(|v| v - 1);
        let size = [0, 1, 2].map(|i| (high[i] + 2 - low[i]) as usize);
        let cells = size[0].checked_mul(size[1])?.checked_mul(size[2])?;
        if cells > 64_000_000 {
            return None;
        }
        let index = |p: [usize; 3]| (p[0] * size[1] + p[1]) * size[2] + p[2];
        let mut solid = vec![false; cells];
        for c in set {
            solid[index([0, 1, 2].map(|i| (c[i] - low[i]) as usize))] = true;
        }
        let mut reached = vec![false; cells];
        let mut queue = vec![[0usize; 3]];
        reached[0] = true;
        while let Some(p) = queue.pop() {
            for step in WAYS {
                let q = [0, 1, 2].map(|i| p[i] as i64 + i64::from(step[i]));
                if (0..3).any(|i| q[i] < 0 || q[i] >= size[i] as i64) {
                    continue;
                }
                let q = q.map(|v| v as usize);
                let at = index(q);
                if !reached[at] && !solid[at] {
                    reached[at] = true;
                    queue.push(q);
                }
            }
        }
        Some(Outside { low, size, reached })
    }

    fn reaches(&self, c: [i32; 3]) -> bool {
        let p = [0, 1, 2].map(|i| c[i] - self.low[i]);
        if (0..3).any(|i| p[i] < 0 || p[i] as usize >= self.size[i]) {
            return true;
        }
        self.reached[(p[0] as usize * self.size[1] + p[1] as usize) * self.size[2] + p[2] as usize]
    }
}

/// One face while the tree is made: its cell, direction (of [`DIRS`]),
/// key, area (m2) and middle (m, in the hull's grid).
struct Raw {
    key: u64,
    cell: [i32; 3],
    way: usize,
    area: f32,
    at: [f32; 3],
}

/// Whether a sloped cell's faces are its own (true): those on the slope's
/// side cut away, those across it halved, and one face along the slope -
/// as the original's skin has diagonal directions (58 per node, areas
/// 0.0625 / 0.015625 / 0.125 / 0.0884, `sub_1402046E0` [D]; which shape
/// gives which of them, `buoyancy_surfaces` through `sub_140391D90`, is not
/// read, so the faces here come from the slope's plane, `shape::plane` [I]).
/// False takes every sloped cell as a cube.
pub const SLOPED_FACES: bool = false;

#[doc(hidden)]
pub static FIT_SLOPED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(SLOPED_FACES);
fn sloped_faces() -> bool {
    FIT_SLOPED.load(std::sync::atomic::Ordering::Relaxed)
}

/// The directions a node keeps: the original's 58 types of face (squares
/// 0..5 in the order of [`WAYS`], quarters, slopes; `crate::state`'s table
/// from `sub_140205780`).
pub const DIRECTIONS: usize = 58;

/// Which way the faces of a direction look.
fn dir(way: usize) -> [i32; 3] {
    crate::state::face_normal(way as u8)
}

fn unit(d: [i32; 3]) -> [f64; 3] {
    let d = d.map(f64::from);
    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    d.map(|v| v / l)
}

/// The first of the directions nearest to `n`.
fn nearest(n: [i32; 3]) -> usize {
    let n = unit(n);
    let mut best = (0, f64::MIN);
    for way in 0..DIRECTIONS {
        let d = unit(dir(way));
        let dot = d[0] * n[0] + d[1] * n[1] + d[2] * n[2];
        if dot > best.1 + 1e-9 {
            best = (way, dot);
        }
    }
    best.0
}

impl Skin {
    /// The skin of cells given by their centres in a hull's grid, metres
    /// (they lie on the grid of voxels): every face with no cell beyond it.
    pub fn new(cells: &[[f32; 3]]) -> Skin {
        Skin::with_cuts(cells, &crate::hash::HashMap::default())
    }

    /// [`Skin::new`], the cells in `cuts` cut by a slope whose outward
    /// normal is given (`shape::plane`, [`SLOPED_FACES`]).
    pub fn with_cuts(cells: &[[f32; 3]], cuts: &crate::hash::HashMap<[i32; 3], [i32; 3]>) -> Skin {
        let voxel = |c: f32| (c / VOXEL).round() as i32;
        let set: crate::hash::HashSet<[i32; 3]> = cells.iter().map(|c| c.map(voxel)).collect();
        if set.is_empty() {
            return Skin::default();
        }
        let (mut low, mut high) = ([i32::MAX; 3], [i32::MIN; 3]);
        for c in &set {
            for i in 0..3 {
                low[i] = low[i].min(c[i]);
                high[i] = high[i].max(c[i]);
            }
        }
        let span = (0..3).map(|i| (high[i] - low[i] + 1) as u32).max().unwrap_or(1);
        let (size, corner) = root(low.map(i64::from), high.map(i64::from));
        let (size, corner) = (size as u32, [corner as i32; 3]);
        let levels = size.trailing_zeros();
        // The deepest the walk goes for this hull lying level; turned, its
        // box is larger and the walk stops sooner.
        let extent = f64::from(span) * f64::from(VOXEL);
        let most = depths(extent).1.min(levels);
        let outside = if outer_only() { Outside::new(&set, low, high) } else { None };
        let sloped = sloped_faces();
        let one = VOXEL * VOXEL;
        let mut raw = Vec::new();
        for c in &set {
            let key = interleave([0, 1, 2].map(|i| (c[i] - corner[i]) as u64));
            let middle = c.map(|v| v as f32 * VOXEL);
            let cut = if sloped { cuts.get(c).copied() } else { None };
            for (way, step) in WAYS.iter().enumerate() {
                let beyond = [c[0] + step[0], c[1] + step[1], c[2] + step[2]];
                if set.contains(&beyond) || !outside.as_ref().map_or(true, |o| o.reaches(beyond)) {
                    continue;
                }
                // A face on the slope's side is cut away; one across it
                // is a triangle, half of the face.
                let share = match cut.map(|n| n[0] * step[0] + n[1] * step[1] + n[2] * step[2]) {
                    Some(s) if s > 0 => continue,
                    Some(0) => 0.5,
                    _ => 1.0,
                };
                let at = [0, 1, 2].map(|i| middle[i] + 0.5 * step[i] as f32 * VOXEL);
                raw.push(Raw { key, cell: *c, way, area: one * share, at });
            }
            // The slope's own face, when the water reaches it.
            if let Some(n) = cut {
                let open = (0..3).filter(|i| n[*i] != 0).any(|i| {
                    let mut beyond = *c;
                    beyond[i] += n[i].signum();
                    !set.contains(&beyond)
                });
                if open {
                    let long = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]) as f32;
                    let most = n.iter().map(|v| v.abs()).max().unwrap_or(1).max(1) as f32;
                    let corners = n.iter().filter(|v| **v != 0).count();
                    let area = one * long.sqrt() / most * if corners == 3 { 0.5 } else { 1.0 };
                    raw.push(Raw { key, cell: *c, way: nearest(n), area, at: middle });
                }
            }
        }
        raw.sort_unstable_by_key(|r| (r.key, r.way));
        let empty = Node { centre: [0.0; 3], half: 0.0, sides: Vec::new(), first: 0, parts: 0 };
        let mut skin = Skin {
            nodes: vec![empty],
            area: raw.iter().map(|r| r.area).sum(),
            length: (high[2] - low[2] + 1) as f32 * VOXEL,
            faces: raw.len(),
            entries: set.len(),
        };
        skin.build(0, &raw, corner, size, levels, 0, most);
        skin
    }

    /// The skin the original's hull generator finds (`crate::state::skin`;
    /// `read_water.md` 1.2-1.5): only the faces of the components'
    /// `<buoyancy_surfaces>` the walk of the outside comes to, by cell, a
    /// bit for each of the 58 types, with the original's areas
    /// (`crate::state::face_area`) - so its whole area is `B+1944`.
    /// `entries` is the count the damping's test takes (`B+1948`).
    pub fn from_faces(faces: &[([i32; 3], u64)], entries: usize) -> Skin {
        if faces.is_empty() {
            return Skin { entries, ..Skin::default() };
        }
        let (mut low, mut high) = ([i32::MAX; 3], [i32::MIN; 3]);
        for (c, _) in faces {
            for i in 0..3 {
                low[i] = low[i].min(c[i]);
                high[i] = high[i].max(c[i]);
            }
        }
        let span = (0..3).map(|i| (high[i] - low[i] + 1) as u32).max().unwrap_or(1);
        let (size, corner) = root(low.map(i64::from), high.map(i64::from));
        let (size, corner) = (size as u32, [corner as i32; 3]);
        let levels = size.trailing_zeros();
        let most = depths(f64::from(span) * f64::from(VOXEL)).1.min(levels);
        let mut raw = Vec::new();
        for (c, bits) in faces {
            let key = interleave([0, 1, 2].map(|i| (c[i] - corner[i]) as u64));
            let middle = c.map(|v| v as f32 * VOXEL);
            for t in 0..DIRECTIONS as u8 {
                if bits >> t & 1 == 0 {
                    continue;
                }
                let off = crate::state::face_middle(t);
                let at = [0, 1, 2].map(|i| middle[i] + off[i]);
                raw.push(Raw { key, cell: *c, way: t as usize, area: crate::state::face_area(t), at });
            }
        }
        raw.sort_unstable_by_key(|r| (r.key, r.way));
        let empty = Node { centre: [0.0; 3], half: 0.0, sides: Vec::new(), first: 0, parts: 0 };
        let mut skin = Skin {
            nodes: vec![empty],
            area: raw.iter().map(|r| r.area).sum(),
            length: (high[2] - low[2] + 1) as f32 * VOXEL,
            faces: raw.len(),
            entries,
        };
        skin.build(0, &raw, corner, size, levels, 0, most);
        skin
    }

    /// Makes node `at` of the faces `raw`, all in the cube of `size` cells
    /// from `corner`; `level` bits of each axis are left in their keys.
    #[allow(clippy::too_many_arguments)]
    fn build(&mut self, at: usize, raw: &[Raw], corner: [i32; 3], size: u32, level: u32, depth: u32, most: u32) {
        let half_cells = size as f32 / 2.0;
        let mut node = Node {
            centre: corner.map(|c| (c as f32 + half_cells - 0.5) * VOXEL),
            half: half_cells * VOXEL,
            sides: Vec::new(),
            first: 0,
            parts: 0,
        };
        let mut sides = [Side::default(); DIRECTIONS];
        let mut sums = [[0.0f64; 3]; DIRECTIONS];
        for r in raw {
            sides[r.way].area += r.area;
            for i in 0..3 {
                sums[r.way][i] += f64::from(r.at[i]) * f64::from(r.area);
            }
        }
        {
            // `sub_1406FED20` / `sub_14020AA20`: a single cell is its cube
            // (half 0.125 m); any larger node the box around its cells'
            // cubes, tested with half the box's diagonal.
            let (mut lo, mut hi) = ([i32::MAX; 3], [i32::MIN; 3]);
            for r in raw {
                for i in 0..3 {
                    lo[i] = lo[i].min(r.cell[i]);
                    hi[i] = hi[i].max(r.cell[i]);
                }
            }
            if !raw.is_empty() {
                node.centre = [0, 1, 2].map(|i| (lo[i] + hi[i]) as f32 * 0.5 * VOXEL);
                node.half = if size == 1 {
                    0.5 * VOXEL
                } else {
                    let d2: f32 = (0..3).map(|i| ((hi[i] - lo[i] + 1) as f32 * VOXEL).powi(2)).sum();
                    0.5 * d2.sqrt()
                };
            }
        }
        for (way, (side, sum)) in sides.iter_mut().zip(sums).enumerate() {
            if side.area > 0.0 {
                side.at = sum.map(|s| (s / f64::from(side.area)) as f32);
                node.sides.push((way as u8, *side));
            }
        }
        if size > 1 && depth < most && level > 0 {
            let shift = 3 * (level - 1);
            let mut runs = Vec::with_capacity(8);
            let mut from = 0;
            while from < raw.len() {
                let part = raw[from].key >> shift & 7;
                let to = from + raw[from..].partition_point(|r| r.key >> shift & 7 == part);
                runs.push((part, from, to));
                from = to;
            }
            let first = self.nodes.len();
            self.nodes.resize(first + runs.len(), node.clone());
            node.first = first as u32;
            node.parts = runs.len() as u8;
            let child = size / 2;
            for (i, (part, from, to)) in runs.into_iter().enumerate() {
                let offset = [part & 1, part >> 1 & 1, part >> 2 & 1].map(|b| b as i32 * child as i32);
                let corner = [0, 1, 2].map(|k| corner[k] + offset[k]);
                self.build(first + i, &raw[from..to], corner, child, level - 1, depth + 1, most);
            }
        }
        self.nodes[at] = node;
    }

    pub fn is_empty(&self) -> bool {
        self.faces == 0
    }

    /// How many nodes it has.
    pub fn nodes(&self) -> usize {
        self.nodes.len()
    }

    /// What the water and the air do to the skin of `body` this tick, on
    /// the water `sea` (its patch, or a flat sea), within the walk's
    /// depths ([`depths`]).
    pub fn forces(&self, body: &Moving, sea: &impl Sea, depths: (u32, u32)) -> Felt {
        let mut felt = Felt::default();
        if self.nodes.is_empty() || self.faces == 0 {
            return felt;
        }
        let moving = [0, 1, 2].map(|i| (body.velocity[i] - f64::from(body.wind[i])) as f32);
        let thick = air::air(body.centre[1]);
        let walk = Walk {
            skin: self,
            body,
            sea,
            low: sea.range().0,
            high: sea.range().1,
            depths,
            airborne: moving.iter().map(|v| v * v).sum::<f32>() >= air::AIR_SPEED_THRESHOLD * air::AIR_SPEED_THRESHOLD && thick > 0.0,
            thick,
            drag: WATER_DRAG_FACTOR + ((body.mass as f32 - 2000.0) / 23000.0).clamp(0.0, 1.0) * WATER_DRAG_WEIGHT,
            slam_area: if SLAM_AREA_IS_SKIN { self.area.max(NO_AREA) } else { 1.0 },
        };
        walk.node(&self.nodes[0], 0, &mut felt);
        felt
    }
}

/// A body as the walk sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Moving {
    /// The centre of mass in the world, and in the hull's grid.
    pub centre: [f64; 3],
    pub com: [f64; 3],
    /// A matrix of rows: a direction in the grid times it is that
    /// direction in the world.
    pub turn: [[f64; 3]; 3],
    /// m/s, rad/s, in the world.
    pub velocity: [f64; 3],
    pub spin: [f64; 3],
    /// kg: the body's (with the mass-ratio rule's raise).
    pub mass: f64,
    /// The wind at the body (`body+5248`): where the air moves to, m/s,
    /// `100 |v| air(y)` times what shelter leaves of it, nothing while the
    /// body is carried (`read_water.md` 6, 7.1). The faces' air takes it
    /// off their speed; below 15 m/s through the air, centre of mass
    /// against wind, no face of the body feels the air at all (the gate of
    /// `read_aero.md` 2.2), and above it only a face whose own speed
    /// through the air is more than 15 m/s.
    pub wind: [f32; 3],
}

/// What the skin felt: a force at the centre of mass and a moment about
/// it, in the world; how many nodes were looked at, how many got the
/// water's forces and how many the air's.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Felt {
    pub force: [f64; 3],
    pub torque: [f64; 3],
    pub nodes: usize,
    pub wet: usize,
    pub dry: usize,
}

/// The water as the skin asks it (`sub_14020A530`): height, the surface's
/// normal and the water's motion at a place; and the lowest and highest
/// height around the body.
pub trait Sea {
    fn surface(&self, x: f64, z: f64) -> (f64, [f32; 3], [f32; 3]);
    fn range(&self) -> (f64, f64);
}

/// A flat sea, at rest: what the original gives a body that lies in a
/// flat level of water (`body+5224`).
impl Sea for Flat {
    fn surface(&self, _x: f64, _z: f64) -> (f64, [f32; 3], [f32; 3]) {
        (self.0, [0.0, 1.0, 0.0], [0.0; 3])
    }
    fn range(&self) -> (f64, f64) {
        (self.0, self.0)
    }
}

impl Sea for Patch {
    fn surface(&self, x: f64, z: f64) -> (f64, [f32; 3], [f32; 3]) {
        Patch::surface(self, x, z)
    }
    fn range(&self) -> (f64, f64) {
        (f64::from(self.low), f64::from(self.high))
    }
}

struct Walk<'a, S: Sea> {
    skin: &'a Skin,
    body: &'a Moving,
    sea: &'a S,
    low: f64,
    high: f64,
    depths: (u32, u32),
    airborne: bool,
    thick: f32,
    drag: f32,
    slam_area: f32,
}

/// The water at a node: height, surface normal, motion, and the share
/// of the node under it (0 for a node taken whole).
struct Wet {
    height: f64,
    normal: [f32; 3],
    flow: [f32; 3],
    share: f32,
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn scale(a: [f32; 3], k: f32) -> [f32; 3] {
    a.map(|v| v * k)
}

fn add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// The water on one face (`sub_14039EAA0`), newtons: `normal` the way it
/// looks (out of the hull) and `area`, `velocity` how it moves, all in
/// the world; `water` the water there; `height` the face's height from
/// the centre of mass (for the slamming test, [`SLAM_TEST_AS_COMPILED`]);
/// `mass` the body's, `drag` the viscous drag's factor, `length` the
/// friction's, `skin` the area the slamming divides by.
///
/// ```text
/// w  = 0.5 * flow, its downward part times 0.3 ;  u = velocity - w ;  s = |u| ; c = (u / s) . n
/// F  = -(u / s) * 0.5 * 1000 * cf(s) * A * drag * s^2           cf = (20 / (s L 1e6 + 10) + 1.5) * 0.00075
/// c > 0:   F += -n * c^2.5 * (17 s^2 + 15 s) * A                pressure on a face that meets the water
///          slamming, partly wet only: d = -(N . n) > 0, q = -(N . u) > 0 and > N.y * (h - y):
///          F += N * d * (min(q, 5) / 5)^2 * mass * (2 A / skin) * 100
/// c <= 0:  F += +n * |c|^0.3 * (5 s^2 + 12 s) * A               suction: pulls a lee face out, against the motion
/// |F| <= s * mass * 0.5 / 60
/// ```
#[allow(clippy::too_many_arguments)]
pub fn water_face(normal: [f32; 3], area: f32, velocity: [f32; 3], water: (f64, [f32; 3], [f32; 3]), share: f32, height: f32, mass: f32, drag: f32, length: f32, skin: f32) -> [f32; 3] {
    let (surface, up, flow) = water;
    let mut w = scale(flow, WAVE_VELOCITY);
    if w[1] < 0.0 {
        w[1] *= WAVE_VELOCITY_REVERSE;
    }
    let u = [velocity[0] - w[0], velocity[1] - w[1], velocity[2] - w[2]];
    let s = dot(u, u).sqrt();
    if !(s > 0.0) {
        return [0.0; 3];
    }
    let along = scale(u, 1.0 / s);
    let c = dot(along, normal);
    let friction = (20.0 / (s * length * FRICTION_SPEED_WATER + 10.0) + 1.5) * 0.00075;
    let fit = |f: &std::sync::atomic::AtomicU32| f32::from_bits(f.load(std::sync::atomic::Ordering::Relaxed));
    let viscous = VISCOUS_RESISTANCE * WATER_DENSITY * friction * area * drag * s * s * fit(&FIT_VISCOUS);
    let mut force = scale(along, -viscous);
    if c > 0.0 {
        let pressure = c.powf(PRESSURE_FALLOFF) * -(s * s * PRESSURE_QUADRATIC + s * PRESSURE_LINEAR) * area * fit(&FIT_PRESSURE);
        force = add(force, scale(normal, pressure));
        if share > 0.0 && share < 1.0 {
            let facing = -dot(up, normal);
            if facing > 0.0 {
                let into = -dot(up, u);
                let level = if SLAM_TEST_AS_COMPILED { up[1] * (surface as f32 - height) } else { 0.0 };
                if into > 0.0 && into > level {
                    let g = into.clamp(0.0, SLAM_SPEED) / SLAM_SPEED;
                    force = add(force, scale(up, facing * g * g * mass * (area + area) / skin * SLAMMING));
                }
            }
        }
    } else {
        let suction = (-c).powf(SUCTION_FALLOFF) * (s * s * SUCTION_QUADRATIC + s * SUCTION_LINEAR) * area * fit(&FIT_PRESSURE);
        force = add(force, scale(normal, suction));
    }
    let size = dot(force, force).sqrt();
    let most = s * mass * MOMENTUM_SHARE;
    if size > most {
        force = scale(force, most / size);
    }
    force
}

impl<S: Sea> Walk<'_, S> {
    /// The node's middle in the world.
    fn place(&self, node: &Node) -> [f64; 3] {
        let d = [0, 1, 2].map(|i| f64::from(node.centre[i]) - self.body.com[i]);
        let t = &self.body.turn;
        [0, 1, 2].map(|i| self.body.centre[i] + t[i][0] * d[0] + t[i][1] * d[1] + t[i][2] * d[2])
    }

    /// `sub_1407577F0`.
    fn node(&self, node: &Node, depth: u32, felt: &mut Felt) {
        felt.nodes += 1;
        let (c, half) = (self.place(node), f64::from(node.half));
        let (least, most) = self.depths;
        if depth >= least {
            if c[1] + half < self.low - DEEP {
                self.water(node, Wet { height: 0.0, normal: [0.0, 1.0, 0.0], flow: [0.0; 3], share: 0.0 }, felt);
                return;
            }
            if c[1] - half > self.high {
                self.air(node, felt);
                return;
            }
        }
        let (height, normal, flow) = self.sea.surface(c[0], c[2]);
        if node.parts > 0 && depth < most {
            let open = depth < least || (height <= c[1] + half && c[1] - half <= height);
            if open {
                let first = node.first as usize;
                for part in &self.skin.nodes[first..first + node.parts as usize] {
                    self.node(part, depth + 1, felt);
                }
            } else if height > c[1] + half {
                self.water(node, Wet { height, normal, flow, share: 0.0 }, felt);
            } else {
                self.air(node, felt);
            }
            return;
        }
        let share = ((height - c[1] + half) / (half + half)) as f32;
        if share <= 0.0 {
            self.air(node, felt);
            return;
        }
        self.water(node, Wet { height, normal, flow, share: share.min(1.0) }, felt);
        if share < 1.0 {
            self.air(node, felt);
        }
    }

    /// Each direction of a node: where it is from the centre of mass and
    /// which way it looks, in the world, and how it moves.
    fn sides(&self, node: &Node, mut each: impl FnMut([f64; 3], [f32; 3], f32, [f32; 3])) {
        let t = &self.body.turn;
        let (v, w) = (self.body.velocity, self.body.spin);
        for (way, side) in &node.sides {
            let way = *way as usize;
            if side.area <= NO_AREA {
                continue;
            }
            let d = [0, 1, 2].map(|i| f64::from(side.at[i]) - self.body.com[i]);
            let rel = [0, 1, 2].map(|i| t[i][0] * d[0] + t[i][1] * d[1] + t[i][2] * d[2]);
            let n = unit(dir(way));
            let normal = [0, 1, 2].map(|i| (t[i][0] * n[0] + t[i][1] * n[1] + t[i][2] * n[2]) as f32);
            let moving = [
                (v[0] + w[1] * rel[2] - w[2] * rel[1]) as f32,
                (v[1] + w[2] * rel[0] - w[0] * rel[2]) as f32,
                (v[2] + w[0] * rel[1] - w[1] * rel[0]) as f32,
            ];
            each(rel, normal, side.area, moving);
        }
    }

    fn push(felt: &mut Felt, rel: [f64; 3], force: [f32; 3]) {
        let f = force.map(f64::from);
        for i in 0..3 {
            felt.force[i] += f[i];
        }
        felt.torque[0] += rel[1] * f[2] - rel[2] * f[1];
        felt.torque[1] += rel[2] * f[0] - rel[0] * f[2];
        felt.torque[2] += rel[0] * f[1] - rel[1] * f[0];
    }

    /// `sub_14039E7E0`.
    fn water(&self, node: &Node, wet: Wet, felt: &mut Felt) {
        felt.wet += 1;
        let (mass, length) = (self.body.mass as f32, self.skin.length);
        self.sides(node, |rel, normal, area, moving| {
            let f = water_face(normal, area, moving, (wet.height, wet.normal, wet.flow), wet.share, rel[1] as f32, mass, self.drag, length, self.slam_area);
            Self::push(felt, rel, f);
        });
    }

    /// `sub_14039F600`: nothing while the body goes through the air slower
    /// than 15 m/s; times the air's thickness at the centre of mass.
    fn air(&self, node: &Node, felt: &mut Felt) {
        if !(air_on_faces() || cfg!(test)) || !self.airborne {
            return;
        }
        felt.dry += 1;
        let (wind, length, thick) = (self.body.wind, self.skin.length, self.thick);
        self.sides(node, |rel, normal, area, moving| {
            let f = air::face(normal, area, [moving[0] - wind[0], moving[1] - wind[1], moving[2] - wind[2]], length);
            Self::push(felt, rel, scale(f, thick));
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The original takes a declared face to be twice as far from the
    /// middle of its cell as it is (`crate::state::face_middle`): a thin
    /// rod touching the water rolls twice as fast for it.
    #[test]
    fn a_declared_face_pushes_twice_as_far_out() {
        let skin = Skin::from_faces(&[([2, 0, 0], 0b11_1111)], 1);
        let leaf = skin.nodes.last().unwrap();
        for (way, side) in &leaf.sides {
            let n = dir(*way as usize);
            assert_eq!(side.at, [0.5 + 0.25 * n[0] as f32, 0.25 * n[1] as f32, 0.25 * n[2] as f32]);
        }
        assert_eq!((leaf.sides.len(), leaf.centre), (6, [0.5, 0.0, 0.0]));
    }

    /// A plate of `nx` x `nz` voxels, one thick, lying level.
    fn plate(nx: i32, nz: i32) -> Vec<[f32; 3]> {
        let mut cells = Vec::new();
        for x in 0..nx {
            for z in 0..nz {
                cells.push([x as f32 * VOXEL, 0.0, z as f32 * VOXEL]);
            }
        }
        cells
    }

    fn level() -> [[f64; 3]; 3] {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    }

    /// A box of the tractor's size and mass going straight down deep under
    /// water: how hard the water holds it back, and how much of that the
    /// per-face limit cuts off.
    #[test]
    fn a_sinking_box_is_held_back_by_its_faces() {
        let mut cells = Vec::new();
        for x in 0..6 {
            for y in 0..6 {
                for z in 0..10 {
                    cells.push([x as f32 * VOXEL, y as f32 * VOXEL, z as f32 * VOXEL]);
                }
            }
        }
        let skin = Skin::new(&cells);
        for speed in [5.0, 10.0, 19.0] {
            let body = Moving { centre: [0.0, -30.0, 0.0], com: [0.625, 0.625, 1.125], turn: level(), velocity: [0.0, -speed, 0.0], spin: [0.0; 3], mass: 576.0, wind: [0.0; 3] };
            let felt = skin.forces(&body, &Flat(0.0), depths(2.5));
            println!("physics: box of 1.5 x 1.5 x 2.5 m, 576 kg, going down at {speed} m/s under water: held back by {:.0} N ({} nodes)", felt.force[1], felt.nodes);
        }
    }

    #[test]
    fn the_depths_shrink_as_the_body_grows() {
        assert_eq!(depths(4.0), (7, 10));
        assert_eq!(depths(8.0), (7, 10));
        assert_eq!(depths(9.0), (6, 9));
        assert_eq!(depths(100.0), (3, 6));
        assert_eq!(depths(300.0), (2, 4));
        assert_eq!(depths(5000.0), (2, 4));
    }

    #[test]
    fn a_skin_is_the_outer_faces() {
        // A 2 x 2 m plate a voxel thick: 2 * 4 m2 of top and bottom, 4 * 2
        // * 0.25 m2 of edge.
        let skin = Skin::new(&plate(8, 8));
        assert!((skin.area - 10.0).abs() < 1e-5 && skin.faces == 160, "{skin:?}");
        let root = &skin.nodes[0];
        let side = |way: u8| root.sides.iter().find(|(w, _)| *w == way).map(|(_, s)| *s).unwrap_or_default();
        assert!((side(2).area - 4.0).abs() < 1e-5 && (side(2).at[1] - 0.125).abs() < 1e-6);
        assert!((side(3).at[1] + 0.125).abs() < 1e-6 && (side(0).at[0] - 1.875).abs() < 1e-6);
        // Every level holds the same area.
        let leaves: f32 = skin.nodes.iter().filter(|n| n.parts == 0).flat_map(|n| n.sides.iter().map(|(_, s)| s.area)).sum();
        assert!((leaves - 10.0).abs() < 1e-4);
        // Empty: nothing.
        assert!(Skin::new(&[]).is_empty());
    }

    /// A face dragged through still water by hand: 1 m2 meeting the water
    /// at 2 m/s, a body of 10 t (drag factor 4.48).
    #[test]
    fn a_face_in_water_gets_what_the_formula_gives_by_hand() {
        let (s, mass, drag) = (2.0f32, 10_000.0f32, 1.0 + 4.0 * 8000.0 / 23000.0);
        let still = (0.0, [0.0, 1.0, 0.0], [0.0; 3]);
        // Leading face (normal along the motion): pressure (17 * 4 + 15 *
        // 2) = 98 N, plus viscous 0.5 * 1000 * 0.001125... * 4.478 * 4.
        let cf = (20.0 / (s * 6.0 * 1e6 + 10.0) + 1.5) * 0.00075;
        let viscous = 0.5 * 1000.0 * cf * 1.0 * drag * s * s;
        let lead = water_face([0.0, 0.0, 1.0], 1.0, [0.0, 0.0, s], still, 0.0, -1.0, mass, drag, 6.0, 10.0);
        assert!((lead[2] + 98.0 + viscous).abs() < 0.01 && lead[0] == 0.0 && lead[1] == 0.0, "{lead:?} {viscous}");
        // Lee face: suction 5 * 4 + 12 * 2 = 44 N, also against the motion.
        let lee = water_face([0.0, 0.0, -1.0], 1.0, [0.0, 0.0, s], still, 0.0, -1.0, mass, drag, 6.0, 10.0);
        assert!((lee[2] + 44.0 + viscous).abs() < 0.01, "{lee:?}");
        // Along the face: the viscous drag alone (0^2.5 = 0 of pressure).
        let side = water_face([1.0, 0.0, 0.0], 1.0, [0.0, 0.0, s], still, 0.0, -1.0, mass, drag, 6.0, 10.0);
        assert!((side[2] + viscous).abs() < 1e-4 && side[0].abs() < 1e-6, "{side:?}");
        // At 45 degrees: 0.7071^2.5 of the pressure along -n.
        let k = std::f32::consts::FRAC_1_SQRT_2;
        let slant = water_face([k, 0.0, k], 1.0, [0.0, 0.0, s], still, 0.0, -1.0, mass, drag, 6.0, 10.0);
        let p = k.powf(2.5) * 98.0;
        assert!((slant[0] + p * k).abs() < 0.01 && (slant[2] + p * k + viscous).abs() < 0.01, "{slant:?}");
        // The water's own motion: half of it is taken off.
        let carried = water_face([0.0, 0.0, 1.0], 1.0, [0.0, 0.0, s], (0.0, [0.0, 1.0, 0.0], [0.0, 0.0, 2.0 * s]), 0.0, -1.0, mass, drag, 6.0, 10.0);
        assert!(carried.iter().all(|v| v.abs() < 1e-6), "{carried:?}");
        // A light body: held to half its momentum in a tick.
        let light = water_face([0.0, 0.0, 1.0], 1.0, [0.0, 0.0, s], still, 0.0, -1.0, 100.0, 1.0, 6.0, 10.0);
        assert!((light[2] + s * 100.0 * 0.5 / 60.0).abs() < 1e-4, "{light:?}");
    }

    /// A bottom slamming down into the water while partly wet.
    #[test]
    fn a_bottom_slams_into_the_water() {
        let still = (0.0, [0.0, 1.0, 0.0], [0.0; 3]);
        // 1 m2 of bottom of a 1 t body with 10 m2 of skin, falling at 2.5
        // m/s: (0.5)^2 * 1000 * 2 / 10 * 100 = 5000 N up, held to 2.5 *
        // 1000 / 120 = 20.8 N.
        let slam = water_face([0.0, -1.0, 0.0], 1.0, [0.0, -2.5, 0.0], still, 0.5, -1.0, 1000.0, 1.0, 6.0, 10.0);
        assert!((slam[1] - 2.5 * 1000.0 / 120.0).abs() < 1e-3, "{slam:?}");
        // Wholly wet: no slamming, the pressure alone (17 * 6.25 + 37.5).
        let wet = water_face([0.0, -1.0, 0.0], 1.0, [0.0, -2.5, 0.0], still, 0.0, -1.0, 1e6, 1.0, 6.0, 10.0);
        let viscous = 0.5 * 1000.0 * (20.0 / (2.5 * 6.0 * 1e6 + 10.0) + 1.5) * 0.00075 * 6.25;
        assert!((wet[1] - (17.0 * 6.25 + 15.0 * 2.5) - viscous).abs() < 0.01, "{wet:?}");
        let slammed = water_face([0.0, -1.0, 0.0], 1.0, [0.0, -2.5, 0.0], still, 0.5, -1.0, 1e6, 1.0, 6.0, 10.0);
        assert!(slammed[1] > wet[1] + 1000.0, "{slammed:?}");
    }

    /// The plate of `a_skin_is_the_outer_faces` pulled edgewise through
    /// the water, then through the air: the walk's sum against the faces
    /// by hand.
    #[test]
    fn a_plate_dragged_through_water_and_air() {
        let skin = Skin::new(&plate(8, 8));
        let com = [0.875, 0.0, 0.875];
        let body = |y: f64, v: f64| Moving { centre: [0.0, y, 0.0], com, turn: level(), velocity: [0.0, 0.0, v], spin: [0.0; 3], mass: 25_000.0, wind: [0.0; 3] };
        // Two metres under, at 1 m/s along z: the leading edge (0.5 m2)
        // has pressure (17 + 15) * 0.5, the trailing edge suction (5 + 12)
        // * 0.5, every face the viscous drag.
        let s = 1.0f32;
        let cf = (20.0 / (s * skin.length * 1e6 + 10.0) + 1.5) * 0.00075;
        // 25 t: the viscous drag's factor is 5, and no face meets the limit.
        let viscous = 0.5 * 1000.0 * cf * 10.0 * 5.0 * s * s;
        let want = -(32.0 * 0.5 + 17.0 * 0.5 + viscous);
        let under = skin.forces(&body(-2.0, 1.0), &Flat(0.0), depths(2.0));
        println!("physics: plate of 2 x 2 m edgewise at 1 m/s under water: {:.3} N against {want:.3} by hand; {} node(s)", under.force[2], under.nodes);
        assert!((under.force[2] as f32 - want).abs() < 0.01 * want.abs() && under.force[0].abs() < 1e-6 && under.force[1].abs() < 1e-3, "{under:?}");
        // In the air at 30 m/s (e = 15): the leading edge 0.5 * (0.1 * 225 +
        // 0.05 * 15), the trailing 0.5 * (0.05 * 225 + 0.025 * 15) forward,
        // the viscous drag on all 10 m2, and lift on the top: 4 * 225 *
        // 0.25.
        let e = 15.0f32;
        let cf = (20.0 / (e * skin.length * 55248.621 + 10.0) + 1.5) * 0.00075;
        let drag = 0.5 * (0.1 * e * e + 0.05 * e) - 0.5 * (0.05 * e * e + 0.025 * e) + 0.25 * 1.225 * cf * 10.0 * e * e * 0.2;
        let lift = 4.0 * e * e * 0.25;
        let high = skin.forces(&body(50.0, 30.0), &Flat(0.0), depths(2.0));
        let thick = air::air(50.0);
        println!(
            "physics: the same plate at 30 m/s in the air: drag {:.2} N against {:.2}, lift {:.2} N against {:.2} by hand",
            -high.force[2],
            drag * thick,
            high.force[1],
            lift * thick
        );
        assert!((-high.force[2] as f32 - drag * thick).abs() < 0.01 * drag && (high.force[1] as f32 - lift * thick).abs() < 0.01 * lift, "{high:?}");
        // Below 15 m/s the air does nothing; still water does nothing to a
        // plate at rest.
        assert_eq!(skin.forces(&body(50.0, 14.0), &Flat(0.0), depths(2.0)).force, [0.0; 3]);
        assert_eq!(skin.forces(&body(-2.0, 0.0), &Flat(0.0), depths(2.0)).force, [0.0; 3]);
    }

    /// The wind (`read_aero.md` 2.2, 3): a body at rest in an 8 m/s wind
    /// feels nothing of the air, one in a 40 m/s wind is pushed along it,
    /// and one moving with the wind feels nothing.
    #[test]
    fn the_wind_is_taken_off_the_faces_speed_above_the_gate() {
        let skin = Skin::new(&plate(8, 8));
        let com = [0.875, 0.0, 0.875];
        let body = |v: f64, wind: f32| Moving { centre: [0.0, 50.0, 0.0], com, turn: level(), velocity: [0.0, 0.0, v], spin: [0.0; 3], mass: 2000.0, wind: [0.0, 0.0, wind] };
        assert_eq!(skin.forces(&body(0.0, 8.0), &Flat(0.0), depths(2.0)).force, [0.0; 3]);
        let blown = skin.forces(&body(0.0, 40.0), &Flat(0.0), depths(2.0));
        assert!(blown.force[2] > 0.0, "{blown:?}");
        assert_eq!(skin.forces(&body(40.0, 40.0), &Flat(0.0), depths(2.0)).force, [0.0; 3]);
        // At 10 m/s into a 10 m/s wind: 20 m/s through the air, held back.
        assert!(skin.forces(&body(10.0, -10.0), &Flat(0.0), depths(2.0)).force[2] < 0.0);
    }

    /// Half in the water: only nodes along the surface are opened, and a
    /// node cut by it gets the water's forces and the air's.
    #[test]
    fn the_walk_opens_only_what_the_surface_cuts() {
        // A block 8 m long, 4 m high, 2 m wide, its middle at the surface;
        // the depths of a large body: nodes of 2 m and less are looked at
        // as wholes.
        let mut cells = Vec::new();
        for x in 0..32 {
            for y in 0..16 {
                for z in 0..8 {
                    cells.push([x as f32 * VOXEL, y as f32 * VOXEL, z as f32 * VOXEL]);
                }
            }
        }
        let skin = Skin::new(&cells);
        let com = [3.875, 1.875, 0.875];
        let body = Moving { centre: [0.0, 0.0, 0.0], com, turn: level(), velocity: [1.0, 0.0, 0.0], spin: [0.0; 3], mass: 1000.0, wind: [0.0; 3] };
        let felt = skin.forces(&body, &Flat(0.0), (2, 5));
        println!("physics: block of 8 x 4 x 2 m half in the water: {} of {} node(s) looked at, {} wet, {} dry, force {:.2?}", felt.nodes, skin.nodes(), felt.wet, felt.dry, felt.force);
        assert!(felt.nodes < skin.nodes() && felt.wet > 0 && felt.force[0] < 0.0, "{felt:?}");
        // With the depths of a small body every node is opened.
        let all = skin.forces(&body, &Flat(0.0), (10, 10));
        assert!(all.nodes == skin.nodes() && all.force[0] < 0.0, "{all:?}");
    }
}
