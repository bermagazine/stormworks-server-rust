//! The collision shapes of sloped voxels: wedges, pyramids, inverse
//! pyramids and the pieces of the longer slopes.
//!
//! What the original does (`reference/notes/physics_overview.md`, 2.5;
//! `sub_140382A60`, `sub_14038F6D0`, `sub_14038EE50`): every solid voxel
//! whose `physics_shape` is not 0 is its cell cut by one plane. The plane is
//! given per shape id by a normal `n` and a corner `c` of whole numbers (the
//! table [`SHAPES`]); the corner, halved, is a point of the plane in voxels
//! from the middle of the cell, and `n` points out of the solid. Both are
//! turned as the voxel's `physics_shape_rotation`, then mirrored and turned
//! as its component. Cells next to each other are put together into convex
//! regions, and each region becomes one convex shape: the box of the region
//! cut by the planes of its slopes.
//!
//! The regions themselves are grown as the original grows them in
//! [`crate::region`]; [`split`] and [`Shapes`] here are the older way
//! (slopes of one plane merged among themselves, cubes apart), kept for
//! what still asks for it.

use crate::hash::{HashMap, HashSet};

use rapier3d_f64::prelude::*;

use crate::mass::Solid;

/// The plane of each shape id: its normal, out of the solid, and a corner
/// of the cell (times two, in voxels from the cell's middle) that lies on
/// it. Read from `sub_140382A60` (the first two integer vectors of each
/// case of its switch); 0 is a whole cube. Every piece's own list of
/// corners in the same function agrees with the cell cut by this plane for
/// 33 of the 41 ids; for 16, 18, 19, 22, 23, 24, 34 and 37 the list has
/// repeated or missing corners, and is not what the collision shape is
/// made from (`sub_14038F6D0` makes it from the planes).
pub const SHAPES: [([i32; 3], [i32; 3]); 42] = [
    ([0, 0, 0], [0, 0, 0]),
    // 1 wedge, 2 pyramid, 3 inverse pyramid.
    ([0, 1, -1], [-1, -1, -1]),
    ([-1, 1, -1], [1, -1, -1]),
    ([-1, 1, -1], [-1, -1, -1]),
    // 4, 5: `05_wedge_2`; 6 to 9: `08_wedge_4`.
    ([0, 2, -1], [-1, -1, -3]),
    ([0, 2, -1], [-1, -1, -1]),
    ([0, 4, -1], [-1, -1, -7]),
    ([0, 4, -1], [-1, -1, -5]),
    ([0, 4, -1], [-1, -1, -3]),
    ([0, 4, -1], [-1, -1, -1]),
    // 10, 11: `06_pyramid_2`; 12 to 15: `09_pyramid_4`.
    ([-2, 2, -1], [1, -1, -3]),
    ([-2, 2, -1], [1, -1, -1]),
    ([-4, 4, -1], [1, -1, -7]),
    ([-4, 4, -1], [1, -1, -5]),
    ([-4, 4, -1], [1, -1, -3]),
    ([-4, 4, -1], [1, -1, -1]),
    // 16, 17: `11_pyramid_2x2`; 18 to 21: `12_pyramid_2x4`; 22 to 25:
    // `13_pyramid_4x4`.
    ([-1, 2, -1], [1, -1, -3]),
    ([-1, 2, -1], [1, -1, -1]),
    ([-2, 4, -1], [1, -1, -7]),
    ([-2, 4, -1], [1, -1, -5]),
    ([-2, 4, -1], [1, -1, -3]),
    ([-2, 4, -1], [1, -1, -1]),
    ([-1, 4, -1], [1, -1, -7]),
    ([-1, 4, -1], [1, -1, -5]),
    ([-1, 4, -1], [1, -1, -3]),
    ([-1, 4, -1], [1, -1, -1]),
    // 26, 27: `07_invpyramid_2`; 28 to 31: `10_invpyramid_4`.
    ([-2, 2, -1], [-1, -1, -3]),
    ([-2, 2, -1], [-1, -1, -1]),
    ([-4, 4, -1], [-1, -1, -7]),
    ([-4, 4, -1], [-1, -1, -5]),
    ([-4, 4, -1], [-1, -1, -3]),
    ([-4, 4, -1], [-1, -1, -1]),
    // 32, 33: `14_invpyramid_2x2`; 34 to 37: `15_invpyramid_2x4`; 38 to
    // 41: `16_invpyramid_4x4`.
    ([-1, 2, -1], [-1, -1, -3]),
    ([-1, 2, -1], [-1, -1, -1]),
    ([-2, 4, -1], [-1, -1, -7]),
    ([-2, 4, -1], [-1, -1, -5]),
    ([-2, 4, -1], [-1, -1, -3]),
    ([-2, 4, -1], [-1, -1, -1]),
    ([-1, 4, -1], [-1, -1, -7]),
    ([-1, 4, -1], [-1, -1, -5]),
    ([-1, 4, -1], [-1, -1, -3]),
    ([-1, 4, -1], [-1, -1, -1]),
];

/// The turns and mirrors a voxel can be in: the 48 matrices whose columns
/// are the grid's axes, each either way. 0 is the identity.
pub const ORIENTATIONS: u32 = 48;
/// A voxel whose orientation is none of those - one of a stretched or
/// sheared component: its cells collide as cubes.
pub const NO_ORIENTATION: u32 = 0xFF;
const PERMUTATIONS: [[usize; 3]; 6] = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];

/// Whether sloped voxels get their shapes; off, every solid voxel is a
/// cube, as before they had them. For comparing the two.
pub static SLOPES: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);

/// More convex pieces than this in one body, and the rest of its slopes
/// collide as cubes, as everything did before slopes had shapes.
pub const SLOPE_LIMIT: usize = 20_000;

/// The matrix of an orientation: three columns, the images of x, y and z
/// (as [`crate::blueprint::ComponentPlan::rotation`]).
pub fn matrix(orientation: u32) -> Option<[i32; 9]> {
    if orientation >= ORIENTATIONS {
        return None;
    }
    let (perm, signs) = (PERMUTATIONS[(orientation / 8) as usize], orientation % 8);
    let mut m = [0; 9];
    for (column, row) in perm.iter().enumerate() {
        m[3 * column + row] = if signs & (1 << column) != 0 { -1 } else { 1 };
    }
    Some(m)
}

/// The orientation of a matrix of three columns; `None` for one that only
/// turns and mirrors by whole quarters.
pub fn orientation(m: &[i32; 9]) -> Option<u32> {
    let mut rows = [0usize; 3];
    let mut signs = 0;
    for column in 0..3 {
        let c = &m[3 * column..3 * column + 3];
        let row = c.iter().position(|v| *v != 0)?;
        if c[row].unsigned_abs() != 1 || c.iter().filter(|v| **v != 0).count() != 1 {
            return None;
        }
        rows[column] = row;
        if c[row] < 0 {
            signs |= 1 << column;
        }
    }
    let perm = PERMUTATIONS.iter().position(|p| *p == rows)?;
    Some(perm as u32 * 8 + signs)
}

/// What [`Solid::shape`] holds: the shape id in its lowest byte, the
/// orientation in the next.
pub fn pack(shape: u32, orientation: u32) -> u32 {
    (shape & 0xFF) | ((orientation & 0xFF) << 8)
}

pub fn unpack(packed: u32) -> (u32, u32) {
    (packed & 0xFF, (packed >> 8) & 0xFF)
}

/// What [`Solid::shape`] holds for a sloped voxel whose whole turn - its
/// definition's, mirrored and turned by its component - is none of the
/// [`ORIENTATIONS`] (a stretched, squashed or flattened component): the
/// shape id, [`NO_ORIENTATION`], and in the upper half which of its body's
/// [`crate::mass::BodyMass::turns`] the turn is. Only the collision
/// pieces read the turn ([`crate::region`]); for everything else such a
/// voxel is a cube, as before.
pub fn pack_turn(shape: u32, turn: usize) -> u32 {
    match u16::try_from(turn + 1) {
        Ok(index) => pack(shape, NO_ORIENTATION) | (u32::from(index) << 16),
        Err(_) => pack(shape, NO_ORIENTATION),
    }
}

/// Which of its body's turns a voxel packed by [`pack_turn`] has.
pub fn turn_of(packed: u32) -> Option<usize> {
    let index = packed >> 16;
    (unpack(packed).1 == NO_ORIENTATION && index > 0).then(|| index as usize - 1)
}

fn apply(m: &[i32; 9], v: [i32; 3]) -> [i32; 3] {
    // Of a document's numbers, which may be any.
    [0, 1, 2].map(|i| (0..3).fold(0i32, |sum, k| sum.wrapping_add(m[3 * k + i].wrapping_mul(v[k]))))
}

/// The product of two matrices of columns: `a` after `b`.
pub fn compose(a: &[i32; 9], b: &[i32; 9]) -> [i32; 9] {
    let mut m = [0; 9];
    for column in 0..3 {
        let c = apply(a, [b[3 * column], b[3 * column + 1], b[3 * column + 2]]);
        m[3 * column..3 * column + 3].copy_from_slice(&c);
    }
    m
}

/// The plane that cuts a solid voxel, in the body's grid: the voxel is
/// what of its cell has `normal . 2p <= offset`, `p` in voxels (the middle
/// of cell `i` at `i`). `None` for a cube, and for a shape or orientation
/// that is not known - which collide as cubes.
pub fn plane(solid: &Solid) -> Option<([i32; 3], i32)> {
    let (id, orientation) = unpack(solid.shape);
    let &(normal, corner) = SHAPES.get(id as usize).filter(|_| id != 0)?;
    let m = matrix(orientation)?;
    let (n, c) = (apply(&m, normal), apply(&m, corner));
    Some((n, (0..3).fold(0i32, |sum, i| sum.wrapping_add(n[i].wrapping_mul(solid.position[i].wrapping_mul(2).wrapping_add(c[i]))))))
}

/// How far the original draws the faces of a sloped region in before it
/// makes its hull, in metres (`sub_14038F6D0`; `physics_overview.md`
/// 2.5.1, `read_body_build.md` 4.4): the six faces of the region's box and
/// the slope's plane, the plane only for the shapes [`inset`] says.
pub const HULL_INSET: f64 = 0.042;
/// The margin of the original's hull (`btConvexHullShape`, stock 0.04 set
/// by `btConvexInternalShape`'s constructor `sub_14077DE60`, `+96`), which
/// Bullet collides with around the hull: the faces drawn in by
/// [`HULL_INSET`] come back out to 2 mm inside the cell, as a box's do,
/// with rounded edges. Read 2026-11-17 [D]: the call after the hull is
/// made (`sub_14038EE50`, vtable slot +176 with 0) is
/// `initializePolyhedralFeatures(0)` (`sub_140775470`, slot 22 of the
/// game's hull vtable 0x14097CD10), not `setMargin` (slot +80,
/// `sub_1400E75D0`, which writes `+96`): the margin stays 0.04.
pub const HULL_MARGIN: f64 = 0.04;

/// Whether the original draws the slope plane of a shape id in by
/// [`HULL_INSET`]: all but the long slopes 6-9, 12-15, 18-25 and 28-31,
/// whose planes stay where they are (and so collide [`HULL_MARGIN`] out
/// from them).
pub fn inset(id: u32) -> bool {
    !matches!(id, 6..=9 | 12..=15 | 18..=25 | 28..=31)
}

/// Sloped voxels on one plane, merged into a box: the box's cells from
/// `lo` to `hi` (both included) cut by the plane `normal . 2p <= offset`
/// (see [`plane`]), the plane drawn in when `inset` ([`inset`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Slope {
    pub lo: [i32; 3],
    pub hi: [i32; 3],
    pub normal: [i32; 3],
    pub offset: i32,
    pub inset: bool,
}

/// The solid voxels of a body as the cells that collide as cubes and the
/// sloped pieces, merged. A cell that holds two different things (parts
/// of two components in one place) is a cube.
pub fn split(solid: &[Solid]) -> (HashSet<[i32; 3]>, Vec<Slope>) {
    let mut cells: HashMap<[i32; 3], Option<([i32; 3], i32, bool)>> = HashMap::with_capacity_and_hasher(solid.len(), Default::default());
    let slopes = SLOPES.load(std::sync::atomic::Ordering::Relaxed);
    for s in solid {
        let this = if slopes { plane(s).map(|(n, o)| (n, o, inset(unpack(s.shape).0))) } else { None };
        cells.entry(s.position).and_modify(|was| if *was != this { *was = None }).or_insert(this);
    }
    let mut cubes = HashSet::with_capacity_and_hasher(cells.len(), Default::default());
    let mut planes: HashMap<([i32; 3], i32, bool), HashSet<[i32; 3]>> = HashMap::default();
    for (cell, plane) in cells {
        match plane {
            Some(plane) => {
                planes.entry(plane).or_default().insert(cell);
            }
            None => {
                cubes.insert(cell);
            }
        }
    }
    let mut planes: Vec<_> = planes.into_iter().collect();
    planes.sort_unstable_by_key(|(plane, _)| *plane);
    let mut slopes = Vec::new();
    for ((normal, offset, inset), cells) in planes {
        for (lo, hi) in crate::hull::merge(&cells) {
            if slopes.len() < SLOPE_LIMIT {
                slopes.push(Slope { lo, hi, normal, offset, inset });
            } else {
                cubes.extend(crate::hull::cells_of(lo, hi));
            }
        }
    }
    (cubes, slopes)
}

impl Slope {
    /// The corners of the piece in metres in the body's grid, the faces
    /// of its box drawn in by `shrink` metres and its slope by `along`.
    pub fn vertices(&self, voxel: f64, shrink: f64, along: f64) -> Vec<[f64; 3]> {
        let lo = self.lo.map(|v| (f64::from(v) - 0.5) * voxel + shrink);
        let hi = self.hi.map(|v| (f64::from(v) + 0.5) * voxel - shrink);
        let n = self.normal.map(f64::from);
        let length = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        let limit = f64::from(self.offset) * voxel / 2.0 - along * length;
        let side = |p: [f64; 3]| n[0] * p[0] + n[1] * p[1] + n[2] * p[2] - limit;
        let corner = |k: usize| [0, 1, 2].map(|i| if k & (1 << i) != 0 { hi[i] } else { lo[i] });
        let tiny = 1e-9 * voxel;
        let mut points: Vec<[f64; 3]> = (0..8).map(corner).filter(|&p| side(p) <= tiny).collect();
        for k in 0..8 {
            for axis in 0..3 {
                if k & (1 << axis) != 0 {
                    continue;
                }
                let (a, b) = (corner(k), corner(k | (1 << axis)));
                let (fa, fb) = (side(a), side(b));
                if (fa < -tiny && fb > tiny) || (fb < -tiny && fa > tiny) {
                    let t = fa / (fa - fb);
                    points.push([0, 1, 2].map(|i| a[i] + t * (b[i] - a[i])));
                }
            }
        }
        points
    }
}

/// Makes the shapes of slopes, each once: the same piece in another place
/// is the same shape.
#[derive(Default)]
pub struct Shapes {
    made: HashMap<([i32; 3], [i32; 3], i32, bool), Option<SharedShape>>,
}

impl Shapes {
    pub fn new() -> Shapes {
        Shapes::default()
    }

    /// The shape of a slope about the middle of its box, and where that
    /// middle is in metres in the body's grid, as the original makes it:
    /// the hull of the region drawn in by [`HULL_INSET`] (the slope's
    /// plane only where [`Slope::inset`]), with a border of
    /// [`HULL_MARGIN`] around it. `None` when nothing is left of the piece.
    pub fn piece(&mut self, slope: &Slope, voxel: f64) -> Option<([f64; 3], SharedShape)> {
        let size = [0, 1, 2].map(|i| slope.hi[i] - slope.lo[i]);
        let offset = slope.offset - (0..3).map(|i| slope.normal[i] * 2 * slope.lo[i]).sum::<i32>();
        let middle = [0, 1, 2].map(|i| f64::from(slope.lo[i] + slope.hi[i]) * voxel / 2.0);
        let shape = self.made.entry((size, slope.normal, offset, slope.inset)).or_insert_with(|| {
            let at = Slope { lo: [0; 3], hi: size, ..*slope };
            let at = Slope { offset, ..at };
            let half = size.map(|v| f64::from(v) * voxel / 2.0);
            let along = if slope.inset { HULL_INSET } else { 0.0 };
            let points: Vec<Vector> =
                at.vertices(voxel, HULL_INSET, along).iter().map(|p| Vector::new(p[0] - half[0], p[1] - half[1], p[2] - half[2])).collect();
            if points.len() < 4 {
                return None;
            }
            SharedShape::round_convex_hull(&points, HULL_MARGIN)
        });
        shape.clone().map(|s| (middle, s))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wedge(position: [i32; 3], orientation: u32) -> Solid {
        Solid { position, shape: pack(1, orientation) }
    }

    /// The corners of one voxel of a shape, in voxels from its middle.
    fn corners(shape: u32, orientation: u32) -> Vec<[i32; 3]> {
        let slope = split(&[Solid { position: [0; 3], shape: pack(shape, orientation) }]).1[0];
        // In quarters of a voxel, which every corner of the game's pieces
        // falls on.
        let mut points: Vec<[i32; 3]> = slope.vertices(4.0, 0.0, 0.0).iter().map(|p| p.map(|v| v.round() as i32)).collect();
        points.sort_unstable();
        points.dedup();
        points
    }

    #[test]
    fn orientations_are_the_48_turns_and_mirrors() {
        assert_eq!(matrix(0), Some([1, 0, 0, 0, 1, 0, 0, 0, 1]));
        let all: HashSet<[i32; 9]> = (0..ORIENTATIONS).map(|o| matrix(o).unwrap()).collect();
        assert_eq!(all.len(), 48);
        for o in 0..ORIENTATIONS {
            assert_eq!(orientation(&matrix(o).unwrap()), Some(o));
        }
        assert_eq!(orientation(&[2, 0, 0, 0, 1, 0, 0, 0, 1]), None);
        assert_eq!(matrix(NO_ORIENTATION), None);
        assert_eq!(unpack(pack(41, 47)), (41, 47));
        // A quarter turn about y after a mirror of x.
        let turn = [0, 0, -1, 0, 1, 0, 1, 0, 0];
        assert_eq!(compose(&turn, &[-1, 0, 0, 0, 1, 0, 0, 0, 1]), [0, 0, 1, 0, 1, 0, 1, 0, 0]);
    }

    #[test]
    fn each_shape_is_its_cell_cut_as_the_original_cuts_it() {
        // Corners in quarters of a voxel: the cell runs from -2 to 2.
        let mut wedge = corners(1, 0);
        wedge.sort_unstable();
        // Full on its bottom (-y) and back (+z), the slope falling to -z.
        assert_eq!(wedge, [[-2, -2, -2], [-2, -2, 2], [-2, 2, 2], [2, -2, -2], [2, -2, 2], [2, 2, 2]]);
        // A pyramid: the corner at (+x, -y, +z) and the three next to it.
        assert_eq!(corners(2, 0), [[-2, -2, 2], [2, -2, -2], [2, -2, 2], [2, 2, 2]]);
        // An inverse pyramid: the cell without its corner at (-x, +y, -z).
        let inverse = corners(3, 0);
        assert_eq!(inverse.len(), 7);
        assert!(!inverse.contains(&[-2, 2, -2]));
        // The two halves of `05_wedge_2`: the slope rises one voxel in two.
        assert_eq!(corners(4, 0), [[-2, -2, -2], [-2, -2, 2], [-2, 0, -2], [-2, 2, 2], [2, -2, -2], [2, -2, 2], [2, 0, -2], [2, 2, 2]]);
        assert_eq!(corners(5, 0), [[-2, -2, -2], [-2, -2, 2], [-2, 0, 2], [2, -2, -2], [2, -2, 2], [2, 0, 2]]);
        // Every id in every orientation is a piece of its cell: at least a
        // corner off, never empty, the corners turned as the orientation.
        for id in 1..SHAPES.len() as u32 {
            let plain = corners(id, 0);
            assert!((4..=10).contains(&plain.len()), "{id}: {plain:?}");
            for o in 0..ORIENTATIONS {
                let m = matrix(o).unwrap();
                let mut turned: Vec<[i32; 3]> = plain.iter().map(|&p| apply(&m, p)).collect();
                turned.sort_unstable();
                assert_eq!(corners(id, o), turned, "shape {id}, orientation {o}");
            }
        }
    }

    #[test]
    fn slopes_on_one_plane_are_one_piece() {
        // Five wedges in a row along x: one prism. Two wedges facing the
        // other way stay apart; a cube and a wedge in one cell are a cube.
        let mut solid: Vec<Solid> = (0..5).map(|x| wedge([x, 0, 0], 0)).collect();
        let back = orientation(&[-1, 0, 0, 0, 1, 0, 0, 0, -1]).unwrap();
        solid.push(wedge([0, 0, 3], back));
        solid.push(wedge([2, 0, 3], back));
        solid.push(wedge([9, 9, 9], 0));
        solid.push(Solid { position: [9, 9, 9], shape: 0 });
        let (cubes, slopes) = split(&solid);
        assert_eq!(cubes.into_iter().collect::<Vec<_>>(), [[9, 9, 9]]);
        assert_eq!(slopes.len(), 3);
        assert!(slopes.contains(&Slope { lo: [0, 0, 0], hi: [4, 0, 0], normal: [0, 1, -1], offset: 0, inset: true }));
        // `05_wedge_2` as the game has it: its two voxels on one plane.
        let long = [Solid { position: [0, 0, 0], shape: pack(4, 0) }, Solid { position: [0, 0, -1], shape: pack(5, 0) }];
        assert_eq!(split(&long).1, [Slope { lo: [0, 0, -1], hi: [0, 0, 0], normal: [0, 2, -1], offset: 1, inset: true }]);
        // A slope of a stretched component, or of a shape not known, is a
        // cube.
        let odd = [Solid { position: [0; 3], shape: pack(1, NO_ORIENTATION) }, Solid { position: [1, 0, 0], shape: pack(99, 0) }];
        assert_eq!((split(&odd).0.len(), split(&odd).1.len()), (2, 0));
    }

    use crate::hull::Hull;
    use crate::mass::BodyMass;
    use crate::space::{Core, Space, Wake, Wheels, GRAVITY};

    const UPRIGHT: [f32; 4] = [0.0, 0.0, 0.0, 1.0];

    fn hull_of(mass: f32, solid: Vec<Solid>) -> Hull {
        let centre = crate::definition::centre(solid.iter().map(|s| s.position));
        Hull::of(&[BodyMass { mass, centre, solid, wheels: Vec::new(), reserved: Vec::new(), displaced: None, skin: None, carried: Vec::new(), boxes: Vec::new(), turns: Vec::new() }]).unwrap()
    }

    /// A ramp four voxels wide rising at 45 degrees towards +z, twelve
    /// voxels long: wedges on cubes, or cubes all through.
    fn ramp(sloped: bool) -> Hull {
        let mut solid = Vec::new();
        for x in 0..4 {
            for j in 0..12 {
                solid.push(Solid { position: [x, j, j], shape: if sloped { pack(1, 0) } else { 0 } });
                solid.extend((0..j).map(|y| Solid { position: [x, y, j], shape: 0 }));
            }
        }
        hull_of(500.0, solid)
    }

    /// How far down the ramp a slippery ball let go near its top gets in
    /// a second, along z. It starts half a metre off the slope, clear of
    /// the corners of a stair of cubes.
    fn ball_on(ramp: &Hull) -> f64 {
        let mut space = Space::new();
        space.add_vehicle(ramp, [0.0, 5.0, 0.0], UPRIGHT, true);
        // The slope runs through the middles of the wedges' cells: y = z.
        // The ball's own voxel lies well inside it.
        let ball = hull_of(1.0, vec![Solid { position: [0; 3], shape: 0 }]);
        let cores = [Core { centre: [0.0; 3], radius: 0.3 }];
        let off = 0.5 / std::f64::consts::SQRT_2;
        let start = [0.5, 5.0 + 2.5 + off, 2.5 - off];
        let body = space.add_vehicle_with(&ball, start, UPRIGHT, false, Wheels::Cores(&cores));
        for _ in 0..60 {
            space.step();
        }
        start[2] - space.frame(body).unwrap().centre[2]
    }

    #[test]
    fn a_ball_rolls_down_a_ramp_of_wedges() {
        // It drops onto the slope in a quarter of a second and slides down
        // it at g / sqrt(2): about 1.4 m along z in the second, on the
        // smooth slope and not from corner to corner. (A ball as large as
        // this one hops down a stair of cubes too, over the corners of its
        // steps: printed, not checked.)
        let down = ball_on(&ramp(true));
        assert!(down > 1.2, "{down}");
        let stair = ball_on(&ramp(false));
        eprintln!("physics: a ball on a ramp: {down:.2} m down it on wedges, {stair:.2} m on cubes");
    }

    /// Where a sled pushed towards -z over flat ground with a step of
    /// 0.1 m in its way gets in three seconds: its nose a row of wedges
    /// whose underside rises to the front, or of cubes. It is pushed with
    /// `push` times its weight (the friction on the 45 degree nose wants
    /// about 1.5 times) until its middle is past z = -3.5 m.
    fn sled_pushed(nose: bool, push: f64) -> f64 {
        let ground = 5.0;
        let floor = [[-30.0, ground, -30.0], [-30.0, ground, 30.0], [30.0, ground, 30.0], [-30.0, ground, -30.0], [30.0, ground, 30.0], [30.0, ground, -30.0]];
        let mut space = Space::new();
        space.add_ground(&floor);
        // The step: a row of cubes across the way, 0.1 m out of the ground.
        let step = hull_of(100.0, (-4..8).map(|x| Solid { position: [x, 0, 0], shape: 0 }).collect());
        space.add_vehicle(&step, [0.0, ground + 0.1 - 0.125, -2.0], UPRIGHT, true);
        // The sled: a plate of 4 x 8 voxels, one thick, and its nose at -z.
        let mirror_y = orientation(&[1, 0, 0, 0, -1, 0, 0, 0, 1]).unwrap();
        let mut solid: Vec<Solid> = (0..4).flat_map(|x| (0..8).map(move |z| Solid { position: [x, 0, z], shape: 0 })).collect();
        solid.extend((0..4).map(|x| Solid { position: [x, 0, -1], shape: if nose { pack(1, mirror_y) } else { 0 } }));
        let plate = hull_of(50.0, solid);
        let body = space.add_vehicle(&plate, [0.0, ground + 0.125 + 0.01, 0.0], UPRIGHT, false);
        for _ in 0..180 {
            let at = space.frame(body).unwrap().centre;
            if at[2] > -3.5 {
                space.push(body, [0.0, 0.0, -50.0 * GRAVITY * push], at, Wake::Always);
            }
            space.step();
        }
        space.frame(body).unwrap().centre[2]
    }

    #[test]
    fn a_sled_with_a_sloped_nose_rides_over_a_step() {
        // Written for rapier's contact with the nose's convex piece: under Bullet the sled stops at the step (z -1.05); pinned to rapier so that
        // `SW_PHYSICS=bullet` does not choose for it.
        crate::space::with_backend(crate::space::Backend::Rapier, a_sled_with_a_sloped_nose_rides_over_a_step_on_rapier);
    }

    fn a_sled_with_a_sloped_nose_rides_over_a_step_on_rapier() {
        // The step is at z = -2; the sled's middle starts at 0.875 m and its
        // nose at -0.375 m. With the original's hulls (drawn in, rounded
        // by the margin) the nose's edge can catch on the step's: pushed
        // with 1.5, 2 or 2.5 times its weight the sled stops with its
        // nose over the step, with 2.2 or 3 times it rides over. A square
        // nose never does. Printed; checked only that the wedge gets at
        // least as far.
        let pushes = [1.5, 2.0, 2.2, 2.5, 3.0];
        let mut said = Vec::new();
        for push in pushes {
            let (over, stopped) = (sled_pushed(true, push), sled_pushed(false, push));
            said.push(format!("x{push}: {over:.2} / {stopped:.2}"));
            assert!(over <= stopped + 1e-6 && stopped > -1.5, "{said:?}");
        }
        eprintln!("physics: a sled at a step of 0.1 m, its middle's z with a wedge nose / a square one: {}", said.join(", "));
    }

    #[test]
    fn a_piece_is_made_once_wherever_it_is() {
        let mut shapes = Shapes::new();
        let a = shapes.piece(&split(&[wedge([0, 0, 0], 0)]).1[0], 0.25).unwrap();
        let b = shapes.piece(&split(&[wedge([7, -3, 5], 0)]).1[0], 0.25).unwrap();
        assert_eq!(shapes.made.len(), 1);
        assert_eq!(a.0, [0.0; 3]);
        assert_eq!(b.0, [1.75, -0.75, 1.25]);
        // Drawn in by 0.042 on every face, the slope included, and given
        // back 0.04 by the hull's margin: the faces of the box 2 mm in, and
        // the top edge, where the slope meets the back, lower than the back
        // by the inset across the slope.
        let aabb = a.1.compute_local_aabb();
        let top = 0.125 - HULL_INSET - HULL_INSET * std::f64::consts::SQRT_2 + HULL_MARGIN;
        assert!((aabb.maxs.y - top).abs() < 1e-9 && (aabb.mins.z + top).abs() < 1e-9, "{aabb:?}");
        assert!((aabb.maxs.z - (0.125 - 0.002)).abs() < 1e-9 && (aabb.mins.y + 0.125 - 0.002).abs() < 1e-9, "{aabb:?}");
        // A long slope's plane is not drawn in: it collides the margin
        // beyond it.
        assert!(inset(1) && inset(5) && !inset(6) && !inset(25) && inset(26) && !inset(31) && inset(32));
    }
}
