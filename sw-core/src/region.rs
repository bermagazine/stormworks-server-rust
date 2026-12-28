//! The collision pieces of a body as the original makes them: one piece
//! per solid voxel (`sub_1403B9660` -> `sub_14038D7D0` -> `sub_140382A60`),
//! grown into regions (`sub_14038F6D0` with the grower `sub_14038DF80`),
//! each region a box or, where it holds slopes, the hull of its box cut by
//! their planes (`sub_14038EE50`). `read_body_build.md` 4.1-4.3, 10.1.
//!
//! Coordinates as the original's: a piece's cell `c` (body grid) has the
//! corners `c` and `c + 1`; a slope's plane is a corner point `p` of whole
//! numbers and a normal `n` of whole numbers out of the solid, the solid
//! side `n . (x - p) <= 0`.

use std::sync::Arc;

use crate::cells::CellGrid;
use crate::mass::Solid;
use crate::shape::{self, SHAPES};

/// How far the faces of a region with slopes are drawn in, metres
/// (`sub_14038F6D0`, `0.041999999f`).
const INSET: f32 = 0.042;

/// One of a body's regions, in the order the original makes them.
#[derive(Debug, Clone, PartialEq)]
pub struct Region {
    /// Its box of cells, both included.
    pub lo: [i32; 3],
    pub hi: [i32; 3],
    /// For a region with slopes, the points its hull is made of, in metres
    /// from [`Region::middle`]; `None` for a plain box.
    pub points: Option<Arc<Vec<[f64; 3]>>>,
}

impl Region {
    /// The middle of its box in metres in the body's grid, as the original
    /// works it out in floats (`(lo 0.25 - 0.125 + hi 0.25 + 0.125) / 2`).
    pub fn middle(&self) -> [f64; 3] {
        [0, 1, 2].map(|i| {
            let lo = self.lo[i] as f32 * 0.25 - 0.125;
            let hi = self.hi[i] as f32 * 0.25 + 0.125;
            f64::from((hi + lo) * 0.5)
        })
    }
}

#[derive(Debug, Clone)]
struct Piece {
    cell: [i32; 3],
    /// Its shape id (`P+40`), 0 for a cube.
    id: u32,
    /// `P+12`.
    sloped: bool,
    /// The plane: a corner point (`P+16`) and the normal (`P+28`).
    point: [i32; 3],
    normal: [i32; 3],
    /// The corners of the voxel, turned as it is, from the cell's middle in
    /// voxels (`P+44`, count `P+164`).
    corners: Vec<[f32; 3]>,
    /// `P+168`.
    used: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Plane {
    point: [i32; 3],
    normal: [i32; 3],
}

/// The corners each shape id's piece gets (`sub_140382A60`, the float
/// constants of each case, read 2026-11-21), from the cell's middle in
/// voxels, before the voxel's turn. Not the cell cut by the plane for
/// every id (16, 18, 19, 22-24, 34 and 37 repeat or leave out corners);
/// they are what the original counts against a plane.
#[rustfmt::skip]
const CORNERS: [&[[f32; 3]]; 42] = {
    const H: f32 = 0.5;
    const Q: f32 = 0.25;
    [
        &[],
        &[[-H,-H,-H],[-H,-H,H],[H,-H,H],[H,-H,-H],[-H,H,H],[H,H,H]],
        &[[-H,-H,H],[H,-H,H],[H,-H,-H],[H,H,H]],
        &[[-H,-H,-H],[-H,-H,H],[H,-H,H],[H,-H,-H],[-H,H,H],[H,H,H],[H,H,-H]],
        &[[-H,-H,H],[H,-H,H],[-H,-H,-H],[H,-H,-H],[-H,H,H],[H,H,H],[-H,0.0,-H],[H,0.0,-H]],
        &[[-H,-H,H],[H,-H,H],[-H,-H,-H],[H,-H,-H],[-H,0.0,H],[H,0.0,H]],
        &[[-H,-H,H],[H,-H,H],[-H,-H,-H],[H,-H,-H],[-H,H,H],[H,H,H],[-H,Q,-H],[H,Q,-H]],
        &[[-H,-H,H],[H,-H,H],[-H,-H,-H],[H,-H,-H],[-H,Q,H],[H,Q,H],[-H,0.0,-H],[H,0.0,-H]],
        &[[-H,-H,H],[H,-H,H],[-H,-H,-H],[H,-H,-H],[-H,0.0,H],[H,0.0,H],[-H,-Q,-H],[H,-Q,-H]],
        &[[-H,-H,H],[H,-H,H],[-H,-H,-H],[H,-H,-H],[-H,-Q,H],[H,-Q,H]],
        &[[H,-H,H],[-H,-H,H],[H,H,H],[H,-H,-H],[0.0,-H,-H],[H,0.0,-H]],
        &[[H,-H,H],[0.0,-H,H],[H,0.0,H],[H,-H,-H]],
        &[[H,-H,H],[-H,-H,H],[H,H,H],[H,-H,-H],[-Q,-H,-H],[H,Q,-H]],
        &[[H,-H,H],[-Q,-H,H],[H,Q,H],[H,-H,-H],[0.0,-H,-H],[H,0.0,-H]],
        &[[H,-H,H],[0.0,-H,H],[H,0.0,H],[H,-H,-H],[Q,-H,-H],[H,-Q,-H]],
        &[[H,-H,H],[Q,-H,H],[H,-Q,H],[H,-H,-H]],
        &[[H,-H,H],[-H,-H,H],[H,H,H],[H,-H,-H],[-H,0.0,H],[-H,0.0,H],[-H,-H,H]],
        &[[H,-H,H],[-H,-H,H],[H,0.0,H],[H,-H,-H]],
        &[[H,-H,H],[-H,-H,H],[H,Q,H],[H,-H,-H],[-H,-Q,H],[-H,0.0,H],[-H,-H,H],[-H,-Q,H]],
        &[[H,-H,H],[-H,-H,H],[H,Q,H],[H,-H,-H],[-H,-Q,H],[-H,0.0,H],[-H,-H,H]],
        &[[H,-H,H],[-H,-H,H],[H,0.0,H],[H,-H,-H],[0.0,-H,-H],[H,-Q,-H]],
        &[[H,-H,H],[0.0,-H,H],[H,-Q,H],[H,-H,-H]],
        &[[H,-H,H],[-H,-H,H],[H,H,H],[H,-H,-H],[-H,Q,H],[-H,Q,H],[-H,-H,H],[-H,0.0,H]],
        &[[H,-H,H],[-H,-H,H],[H,Q,H],[H,-H,-H],[-H,0.0,H],[-H,0.0,H],[-H,-H,H],[-H,-Q,H]],
        &[[H,-H,H],[-H,-H,H],[H,0.0,H],[H,-H,-H],[-H,-Q,H],[-H,-Q,H],[-H,-H,H]],
        &[[H,-H,H],[-H,-H,H],[H,-Q,H],[H,-H,-H]],
        &[[-H,-H,-H],[-H,-H,H],[H,-H,H],[H,-H,-H],[H,H,H],[H,H,-H],[-H,H,H],[0.0,H,-H],[-H,0.0,-H]],
        &[[-H,-H,-H],[-H,-H,H],[H,-H,H],[H,-H,-H],[H,H,H],[H,H,-H],[0.0,H,H],[-H,0.0,H]],
        &[[-H,-H,-H],[-H,-H,H],[H,-H,H],[H,-H,-H],[H,H,H],[H,H,-H],[-H,H,H],[-Q,H,-H],[-H,Q,-H]],
        &[[-H,-H,-H],[-H,-H,H],[H,-H,H],[H,-H,-H],[H,H,H],[H,H,-H],[-Q,H,H],[-H,Q,H],[0.0,H,-H],[-H,0.0,-H]],
        &[[-H,-H,-H],[-H,-H,H],[H,-H,H],[H,-H,-H],[H,H,H],[H,H,-H],[0.0,H,H],[-H,0.0,H],[Q,H,-H],[-H,-Q,-H]],
        &[[-H,-H,-H],[-H,-H,H],[H,-H,H],[H,-H,-H],[H,H,H],[H,H,-H],[Q,H,H],[-H,-Q,H]],
        &[[-H,-H,-H],[-H,-H,H],[-H,0.0,-H],[-H,H,H],[H,-H,-H],[H,-H,H],[H,H,-H],[H,H,H]],
        &[[-H,-H,-H],[-H,-H,H],[-H,0.0,H],[H,-H,-H],[H,-H,H],[H,0.0,-H],[H,H,H]],
        &[[-H,-H,-H],[-H,-H,H],[-H,Q,-H],[-H,H,H],[H,-H,-H],[H,-H,H],[H,H,-H],[H,H,H],[0.0,Q,-H]],
        &[[-H,-H,-H],[-H,-H,H],[-H,0.0,-H],[-H,Q,H],[H,-H,-H],[H,-H,H],[H,H,-H],[H,H,H],[0.0,H,H]],
        &[[-H,-H,-H],[-H,-H,H],[-H,-Q,-H],[-H,0.0,H],[H,-H,-H],[H,-H,H],[H,Q,-H],[H,H,H]],
        &[[-H,-H,H],[-H,H,-H],[-H,Q,H],[H,-H,-H],[H,-H,H],[H,0.0,-H],[H,Q,H]],
        &[[-H,-H,-H],[-H,-H,H],[-H,Q,-H],[-H,H,H],[H,-H,-H],[H,-H,H],[H,H,-H],[H,H,H]],
        &[[-H,-H,-H],[-H,-H,H],[-H,0.0,-H],[-H,Q,H],[H,-H,-H],[H,-H,H],[H,Q,-H],[H,H,H]],
        &[[-H,-H,-H],[-H,-H,H],[-H,-Q,-H],[-H,0.0,H],[H,-H,-H],[H,-H,H],[H,0.0,-H],[H,Q,H]],
        &[[-H,-H,-H],[-H,-H,H],[-H,-Q,H],[H,-H,-H],[H,-H,H],[H,-Q,-H],[H,0.0,H]],
    ]
};

/// `m v` in the original's 32-bit integers (`sub_1400CDA70`), which wrap
/// for the matrices of players' edited parts.
fn apply(m: &[i32; 9], v: [i32; 3]) -> [i32; 3] {
    [0, 1, 2].map(|i| m[i].wrapping_mul(v[0]).wrapping_add(m[3 + i].wrapping_mul(v[1])).wrapping_add(m[6 + i].wrapping_mul(v[2])))
}

/// `n . (a - p)` in 32-bit integers, as `sub_14038DEA0` and `sub_14038D950`
/// work it out: a normal of a flattened part's piece may be in the
/// millions, and the product wraps as the original's does.
fn dot_from(n: [i32; 3], a: [i32; 3], p: [i32; 3]) -> i32 {
    (0..3).fold(0i32, |sum, i| sum.wrapping_add(n[i].wrapping_mul(a[i].wrapping_sub(p[i]))))
}

fn apply_f(m: &[i32; 9], v: [f32; 3]) -> [f32; 3] {
    [0, 1, 2].map(|i| m[i] as f32 * v[0] + m[3 + i] as f32 * v[1] + m[6 + i] as f32 * v[2])
}

impl Piece {
    /// The piece of a solid voxel (`sub_140382A60`); a cube for an id or a
    /// turn that is not known, and for every voxel while slopes are off.
    /// `turns` are its body's whole turns that are none of the 48
    /// ([`crate::mass::BodyMass::turns`]).
    ///
    /// The plane is the shape's turned by the whole matrix `R M T` (the
    /// component's `r`, its mirror, the voxel's `physics_shape_rotation`)
    /// as it is: `r` of a part a player has edited to vanish, such as
    /// `0,0,0,0,1,0,0,0,0` on a wedge, flattens the normal onto one axis or
    /// to nothing, and the plane then leaves the whole cell or none of it
    /// (the original's exploit, kept: such a wedge has no collision).
    fn of(solid: &Solid, turns: &[[i32; 9]], slopes: bool) -> Piece {
        let (id, orientation) = shape::unpack(solid.shape);
        let cube = Piece { cell: solid.position, id: 0, sloped: false, point: [0; 3], normal: [0; 3], corners: Vec::new(), used: false };
        if !slopes || id == 0 {
            return cube;
        }
        let m = shape::matrix(orientation).or_else(|| shape::turn_of(solid.shape).and_then(|t| turns.get(t).copied()));
        let (Some(&(n, c)), Some(m)) = (SHAPES.get(id as usize), m) else { return cube };
        let (n, c) = (apply(&m, n), apply(&m, c));
        // `cell + (T c + 1) / 2`, the halving C's (towards 0): T c is odd
        // in every axis for a turn, anything for an edited part.
        let point = [0, 1, 2].map(|i| solid.position[i].wrapping_add(c[i].wrapping_add(1) / 2));
        let corners = CORNERS[id as usize].iter().map(|k| apply_f(&m, *k)).collect();
        Piece { cell: solid.position, id, sloped: true, point, normal: n, corners, used: false }
    }
}

/// Where a whole cell lies against a plane (`sub_14038DEA0`): 1 wholly
/// outside (the corner furthest in on the plane or beyond), -1 wholly
/// inside, 0 crossed.
fn cell_side(c: [i32; 3], p: [i32; 3], n: [i32; 3]) -> i32 {
    let near = [0, 1, 2].map(|i| if n[i] >= 0 { c[i] } else { c[i] + 1 });
    let far = [0, 1, 2].map(|i| if n[i] >= 0 { c[i] + 1 } else { c[i] });
    let dot = |a: [i32; 3]| dot_from(n, a, p);
    if dot(near) < 0 {
        i32::from(dot(far) > 0) - 1
    } else {
        1
    }
}

/// Whether a piece fits under a plane (`sub_14038D950`): -1 it does, 1 it
/// does not, 0 it lies on it.
fn piece_side(q: &Piece, p: [i32; 3], n: [i32; 3]) -> i32 {
    let c = q.cell;
    let near = [0, 1, 2].map(|i| if n[i] >= 0 { c[i] } else { c[i] + 1 });
    let far = [0, 1, 2].map(|i| if n[i] >= 0 { c[i] + 1 } else { c[i] });
    let dot = |a: [i32; 3]| dot_from(n, a, p);
    if dot(near) >= 0 {
        return 1;
    }
    let far = dot(far);
    if far < 0 {
        return -1;
    }
    if far == 0 {
        return if q.sloped { -1 } else { 0 };
    }
    if !q.sloped {
        return 1;
    }
    if q.normal == n {
        let d = dot(q.point);
        return if d > 0 {
            -1
        } else if d == 0 {
            0
        } else {
            1
        };
    }
    // The corners against the plane, in floats (`sub_1400C8770` normalises
    // the normal), 0.01 voxel either way counting as on it.
    let nf = n.map(|v| v as f32);
    let length = (nf[0] * nf[0] + nf[1] * nf[1] + nf[2] * nf[2]).sqrt();
    let nf = if length > 0.0 { nf.map(|v| v / length) } else { nf };
    let base = p.map(|v| v as f32 - 0.5);
    let (mut above, mut below, mut on) = (0usize, 0usize, 0usize);
    for k in &q.corners {
        let d = ((c[1] as f32 + k[1]) - base[1]) * nf[1] + ((c[0] as f32 + k[0]) - base[0]) * nf[0] + ((c[2] as f32 + k[2]) - base[2]) * nf[2];
        if d > 0.01 {
            above += 1;
        } else if d < -0.01 {
            below += 1;
        } else {
            on += 1;
        }
    }
    let k = match q.id {
        1 | 4..=10 | 12..=14 | 16 | 18..=20 | 22..=24 | 27 | 29..=31 | 33 | 35..=37 | 39..=41 => 4,
        2 | 3 | 11 | 15 | 17 | 21 | 25 | 26 | 28 | 32 | 34 | 38 => 3,
        _ => return -1,
    };
    if above == 0 {
        if below as isize > q.corners.len() as isize - k as isize {
            return -1;
        }
        if on == k {
            return 0;
        }
    }
    1
}

fn same_plane(a: &Plane, b: &Plane) -> bool {
    a.normal == b.normal && dot_from(a.normal, b.point, a.point) == 0
}

struct Body {
    pieces: Vec<Piece>,
    /// The first piece of each cell: its index, over [`SLOPED`] and [`USED`]
    /// as the piece has them.
    at: CellGrid<u32>,
}

/// What [`Body::at`] tells of a piece without a look at the piece.
const USED: u32 = 1;
const SLOPED: u32 = 2;

impl Body {
    fn put(&mut self, index: usize) {
        let piece = &self.pieces[index];
        self.at.insert(piece.cell, (index as u32) << 2 | if piece.sloped { SLOPED } else { 0 });
    }

    fn piece(&self, found: u32) -> &Piece {
        &self.pieces[(found >> 2) as usize]
    }

    fn find(&self, cell: [i32; 3]) -> Option<&Piece> {
        self.at.get(cell).map(|found| self.piece(found))
    }
}

/// The highest of `cell_side` over the region's planes; -1 without planes.
fn worst(cell: [i32; 3], planes: &[Plane]) -> i32 {
    planes.iter().fold(-1, |m, pl| m.max(cell_side(cell, pl.point, pl.normal)))
}

/// Grows a region from its first piece (`sub_14038DF80`): six directions
/// +x, +y, +z, -x, -y, -z in turn, again and again while one grows; a
/// direction is given up for good when a layer is refused or the grid ends
/// (-256 .. 255).
fn grow(body: &Body, lo: &mut [i32; 3], hi: &mut [i32; 3], planes: &mut Vec<Plane>) {
    let mut done = [false; 6];
    loop {
        let mut grew = false;
        for side in 0..6 {
            if done[side] {
                continue;
            }
            let (axis, up) = (side % 3, side < 3);
            if (up && hi[axis] >= 255) || (!up && lo[axis] <= -256) {
                done[side] = true;
                continue;
            }
            let at = if up { hi[axis] + 1 } else { lo[axis] - 1 };
            let (mut a, mut b) = (*lo, *hi);
            a[axis] = at;
            b[axis] = at;
            let layer = || crate::hull::cells_of(a, b);
            let mut pending: Vec<Plane> = Vec::new();
            let mut any = false;
            let mut refused = false;
            'cells: for cell in layer() {
                let w = worst(cell, planes);
                if w > 0 {
                    continue;
                }
                let Some(found) = body.at.get(cell).filter(|found| found & USED == 0) else {
                    refused = true;
                    break;
                };
                if found & SLOPED != 0 {
                    let q = body.piece(found);
                    let own = Plane { point: q.point, normal: q.normal };
                    if planes.iter().any(|pl| same_plane(pl, &own)) {
                        any = true;
                        continue;
                    }
                    let (mut on, mut out) = (false, false);
                    for pl in planes.iter() {
                        if cell_side(q.cell, pl.point, pl.normal) == 0 {
                            match piece_side(q, pl.point, pl.normal) {
                                0 => on = true,
                                r if r > 0 => out = true,
                                _ => {}
                            }
                        }
                    }
                    if out {
                        refused = true;
                        break;
                    }
                    if !on {
                        // A new plane: every cell of the region it does not
                        // leave wholly inside must hold a slope that fits
                        // under it.
                        for r in crate::hull::cells_of(*lo, *hi) {
                            if cell_side(r, own.point, own.normal) >= 0 {
                                if let Some(found) = body.at.get(r) {
                                    if found & SLOPED == 0 || piece_side(body.piece(found), own.point, own.normal) > 0 {
                                        refused = true;
                                        break 'cells;
                                    }
                                }
                            }
                        }
                        pending.push(own);
                    }
                    any = true;
                } else {
                    if w >= 0 {
                        refused = true;
                        break;
                    }
                    any = true;
                }
            }
            if refused {
                done[side] = true;
                continue;
            }
            if !any {
                continue;
            }
            if !pending.is_empty() {
                // The layer once more against the new planes: a cell one of
                // them crosses must hold a slope lying on one of the planes.
                for cell in layer() {
                    if !planes.is_empty() && worst(cell, planes) > 0 {
                        continue;
                    }
                    let Some(q) = body.find(cell) else { continue };
                    let mut crossed = false;
                    let mut lies = false;
                    for pl in &pending {
                        if cell_side(cell, pl.point, pl.normal) == 0 {
                            crossed = true;
                            if q.sloped && piece_side(q, pl.point, pl.normal) == 0 {
                                lies = true;
                            }
                        }
                    }
                    for pl in planes.iter() {
                        if cell_side(cell, pl.point, pl.normal) == 0 && q.sloped && piece_side(q, pl.point, pl.normal) == 0 {
                            lies = true;
                        }
                    }
                    if crossed && !lies {
                        refused = true;
                        break;
                    }
                }
                if refused {
                    done[side] = true;
                    continue;
                }
                for pl in pending {
                    if !planes.iter().any(|p| same_plane(p, &pl)) {
                        planes.push(pl);
                    }
                }
            }
            if up {
                hi[axis] += 1;
            } else {
                lo[axis] -= 1;
            }
            grew = true;
        }
        if !grew {
            break;
        }
    }
}

/// The hull points of a region with planes (`sub_14038F6D0` makes the
/// planes, `sub_14038EE50` the points): the six faces of its box and its
/// slopes' planes drawn in by 0.042 m (the slopes' only when the region's
/// first piece is not one of the long slopes), intersected three by three,
/// the points inside them all kept, near ones merged. `None` for fewer
/// than 4.
fn hull_points(region: &Region, start: u32, planes: &[Plane]) -> Option<Vec<[f64; 3]>> {
    let lo = region.lo.map(|v| v as f32 * 0.25 - 0.125);
    let hi = region.hi.map(|v| v as f32 * 0.25 + 0.125);
    let mid = [0, 1, 2].map(|i| (hi[i] + lo[i]) * 0.5);
    // (d, n): n . x <= d, x from the middle.
    let mut faces: Vec<(f64, [f32; 3])> = Vec::with_capacity(6 + planes.len());
    for axis in 0..3 {
        let mut n = [0.0f32; 3];
        n[axis] = -1.0;
        faces.push((f64::from(-(lo[axis] - mid[axis]) - INSET), n));
        n[axis] = 1.0;
        faces.push((f64::from((hi[axis] - mid[axis]) - INSET), n));
    }
    let along: f32 = if shape::inset(start) { 1.0 } else { 0.0 };
    for pl in planes {
        let nf = pl.normal.map(|v| v as f32);
        let length = (nf[0] * nf[0] + nf[1] * nf[1] + nf[2] * nf[2]).sqrt();
        let n = if length > 0.0 { nf.map(|v| v / length) } else { [1.0, 0.0, 0.0] };
        let term = |i: usize| ((pl.point[i] as f32 - 0.5) * 0.25 - mid[i]) - (n[i] * INSET) * along;
        let d = term(0) * n[0] + n[1] * term(1) + n[2] * term(2);
        faces.push((f64::from(d), n));
    }
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mut points: Vec<[f64; 3]> = Vec::new();
    let count = faces.len();
    for i in 0..count {
        for j in i + 1..count {
            for k in j + 1..count {
                let (a, b, c) = (faces[i].1, faces[j].1, faces[k].1);
                if dot(a, b).abs() >= 0.99 || dot(a, c).abs() >= 0.99 || dot(b, c).abs() >= 0.99 {
                    continue;
                }
                let m = [a, b, c].map(|v| v.map(f64::from));
                let d = [faces[i].0, faces[j].0, faces[k].0];
                let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
                if det.abs() < 1e-12 {
                    continue;
                }
                let solve = |col: usize| {
                    let mut t = m;
                    for r in 0..3 {
                        t[r][col] = d[r];
                    }
                    (t[0][0] * (t[1][1] * t[2][2] - t[1][2] * t[2][1]) - t[0][1] * (t[1][0] * t[2][2] - t[1][2] * t[2][0])
                        + t[0][2] * (t[1][0] * t[2][1] - t[1][1] * t[2][0]))
                        / det
                };
                points.push([solve(0), solve(1), solve(2)]);
            }
        }
    }
    points.retain(|p| faces.iter().all(|(d, n)| f64::from(n[0]) * p[0] + f64::from(n[1]) * p[1] + f64::from(n[2]) * p[2] <= d + 1e-5));
    let mut kept: Vec<[f64; 3]> = Vec::with_capacity(points.len());
    for p in points {
        if kept.iter().all(|q| ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)) as f32 >= 1e-5) {
            kept.push(p);
        }
    }
    (kept.len() >= 4).then_some(kept)
}

/// A body's regions from its solid voxels in the original's order (its
/// components in turn, each one's voxels in turn), and the cells the
/// hull generator adds as whole cubes after them (`sub_14038D3B0`: a
/// flooder's cells, a cube in place of what a cell held).
pub fn regions(solid: &[Solid], turns: &[[i32; 9]], cubes_after: &[[i32; 3]]) -> Vec<Region> {
    let slopes = shape::SLOPES.load(std::sync::atomic::Ordering::Relaxed);
    let mut body = Body { pieces: Vec::with_capacity(solid.len() + cubes_after.len()), at: CellGrid::new(u32::MAX) };
    for s in solid {
        let piece = Piece::of(s, turns, slopes);
        let first = !body.at.contains(piece.cell);
        body.pieces.push(piece);
        if first {
            body.put(body.pieces.len() - 1);
        }
    }
    for &cell in cubes_after {
        let cube = Piece::of(&Solid { position: cell, shape: 0 }, &[], false);
        let index = match body.at.get(cell) {
            Some(found) => {
                body.pieces[(found >> 2) as usize] = cube;
                (found >> 2) as usize
            }
            None => {
                body.pieces.push(cube);
                body.pieces.len() - 1
            }
        };
        body.put(index);
    }
    let mut out = Vec::new();
    for index in 0..body.pieces.len() {
        if body.pieces[index].used {
            continue;
        }
        let start = &body.pieces[index];
        let (mut lo, mut hi) = (start.cell, start.cell);
        let mut planes: Vec<Plane> = if start.sloped { vec![Plane { point: start.point, normal: start.normal }] } else { Vec::new() };
        let first = start.id;
        grow(&body, &mut lo, &mut hi, &mut planes);
        // The pieces of every cell the planes leave something of are taken.
        for cell in crate::hull::cells_of(lo, hi) {
            if worst(cell, &planes) <= 0 {
                if let Some(found) = body.at.get_mut(cell) {
                    *found |= USED;
                    body.pieces[(*found >> 2) as usize].used = true;
                }
            }
        }
        let mut region = Region { lo, hi, points: None };
        if !planes.is_empty() {
            match hull_points(&region, first, &planes) {
                Some(points) => region.points = Some(Arc::new(points)),
                // Nothing left of it: no child (`sub_14038EE50` makes no hull).
                None => continue,
            }
        }
        out.push(region);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(x: i32, y: i32, z: i32) -> Solid {
        Solid { position: [x, y, z], shape: 0 }
    }

    #[test]
    fn cubes_grow_into_one_box_and_a_wedge_row_joins_them() {
        // A 3 x 1 x 1 row of cubes and, on top, a row of wedges along x.
        let mut solid: Vec<Solid> = (0..3).map(|x| cube(x, 0, 0)).collect();
        assert_eq!(regions(&solid, &[], &[]), [Region { lo: [0, 0, 0], hi: [2, 0, 0], points: None }]);
        solid.extend((0..3).map(|x| Solid { position: [x, 1, 0], shape: shape::pack(1, 0) }));
        let made = regions(&solid, &[], &[]);
        // The cubes grow +x first, then +y over the wedges, whose plane
        // agrees all along: one hull.
        assert_eq!(made.len(), 1, "{made:?}");
        assert_eq!((made[0].lo, made[0].hi), ([0, 0, 0], [2, 1, 0]));
        let points = made[0].points.as_ref().unwrap();
        // Its top: the wedge's slope from (z -) up to (z +), drawn in.
        let top = points.iter().map(|p| p[1]).fold(f64::MIN, f64::max);
        assert!(top < 0.2 && top > 0.1, "{points:?}");
    }

    /// A wedge (`02_wedge`, shape 1) of a component with the matrix `r`, at
    /// `cell`, its definition's voxel turned by `own`, and the body's turns.
    fn edited_wedge(cell: [i32; 3], r: [i32; 9], own: [i32; 9], turns: &mut Vec<[i32; 9]>) -> Solid {
        let whole = shape::compose(&r, &own);
        let shape = match shape::orientation(&whole) {
            Some(o) => shape::pack(1, o),
            None => {
                turns.push(whole);
                shape::pack_turn(1, turns.len() - 1)
            }
        };
        Solid { position: cell, shape }
    }

    const IDENTITY: [i32; 9] = [1, 0, 0, 0, 1, 0, 0, 0, 1];

    #[test]
    fn a_wedge_edited_to_vanish_keeps_no_collision() {
        // `r="0,0,0,0,1,0,0,0,0"` as on the 1890 wedges of a recorded
        // player's vehicle: the plane (0, 1, -1) through (-1, -1, -1)
        // becomes y = the cell's bottom, normal up; nothing of the cell is
        // under it, and the region's hull has no point (`sub_14038EE50`
        // makes none, `sub_1403B9B70` adds no child).
        let mut turns = Vec::new();
        let flat = edited_wedge([4, 2, 0], [0, 0, 0, 0, 1, 0, 0, 0, 0], IDENTITY, &mut turns);
        assert_eq!(regions(&[flat], &turns, &[]), []);
        // Mirrored along y the same: the plane at the top, normal down.
        let mirrored = edited_wedge([4, 2, 0], [0, 0, 0, 0, -1, 0, 0, 0, 0], IDENTITY, &mut turns);
        assert_eq!(regions(&[mirrored], &turns, &[]), []);
        // A matrix that keeps only x leaves the normal nothing: the
        // original takes (1, 0, 0) for it, through the cell's low corner.
        let none = edited_wedge([4, 2, 0], [1, 0, 0, 0, 0, 0, 0, 0, 0], IDENTITY, &mut turns);
        assert_eq!(regions(&[none], &turns, &[]), []);
        // The rocket nozzles' kind of matrix, in the millions: the plane is
        // five million cells off, the cell wholly outside it.
        let huge = edited_wedge([4, 2, 0], [0, 0, 0, 0, 0, -10_000_000, 0, 0, 0], IDENTITY, &mut turns);
        assert_eq!(regions(&[huge], &turns, &[]), []);
        // The cube next to such a wedge keeps its box, and does not grow
        // into the wedge's cell.
        let block = Solid { position: [3, 2, 0], shape: 0 };
        assert_eq!(regions(&[block, flat], &turns, &[]), [Region { lo: [3, 2, 0], hi: [3, 2, 0], points: None }]);
    }

    #[test]
    fn a_flattened_wedge_turned_the_other_way_keeps_its_whole_cell() {
        // Its voxel turned so that the slope's normal is (0, 1, 1) through
        // (-1, 1, -1): flattened onto y the plane is the top of the cell,
        // normal up, and the whole cell is under it - a box drawn in by
        // 0.042 m, as the original makes it.
        let mut turns = Vec::new();
        let own = [1, 0, 0, 0, 0, 1, 0, -1, 0];
        let solid = edited_wedge([0, 0, 0], [0, 0, 0, 0, 1, 0, 0, 0, 0], own, &mut turns);
        let made = regions(&[solid], &turns, &[]);
        assert_eq!(made.len(), 1, "{made:?}");
        let points = made[0].points.as_ref().unwrap();
        let top = points.iter().map(|p| p[1]).fold(f64::MIN, f64::max);
        assert!((top - (0.125 - 0.042)).abs() < 1e-6, "{points:?}");
    }

    #[test]
    fn the_corner_lists_have_the_counts_the_original_gives() {
        let counts = [0, 6, 4, 7, 8, 6, 8, 8, 8, 6, 6, 4, 6, 6, 6, 4, 7, 4, 8, 7, 6, 4, 8, 8, 7, 4, 9, 8, 9, 10, 10, 8, 8, 7, 9, 9, 8, 7, 8, 8, 8, 7];
        assert_eq!(CORNERS.map(|c| c.len()), counts);
    }

    #[test]
    fn a_plane_test_of_a_cell() {
        // The plane y = 1 (corner coordinates), solid below.
        let (p, n) = ([0, 1, 0], [0, 1, 0]);
        assert_eq!(cell_side([0, 0, 0], p, n), -1);
        assert_eq!(cell_side([0, 1, 0], p, n), 1);
        assert_eq!(cell_side([0, 0, 0], [0, 0, 0], [0, 2, -1]), 0);
    }
}
