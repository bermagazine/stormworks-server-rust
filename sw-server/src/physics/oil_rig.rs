//! The world's drill rods and what the class-59 oil rig parts do with them
//! (`reference/notes/oil.md`): the rods' records (`E+840`, the
//! environment manager's list; each also an object of type 73 of the
//! world, which `session::rods` keeps), the parts' grip on them
//! (`sub_140365460` and the rod parts of `sub_1403623D0`; attach
//! `sub_140367370`, release `sub_140368A50` / `sub_140368DA0`), the
//! requests the parts put to the server itself (105 weld, 106 unweld, 107
//! a rod for a storage) and the well head's anchoring, drilling and oil.
//!
//! The pass runs in two halves around the vehicles' logic: before it what
//! the part's tick does before and without its own speed (the common
//! function, the clamps, the well head; a drill driver held to what its rod
//! turns), after it what follows from the speed the tick worked out (the
//! driver's motor). The original does both in the part's one tick, in the
//! same order.

use sw_core::hash::{HashMap, HashSet};

use sw_core::drive::Mount;
use sw_core::space::rods::{self, RodFrame, RodJoint};
use sw_core::space::{BodyId, JointId};
use sw_proto::Event;

use super::Physics;
use crate::vehicle::Vehicle;

/// The parts by `oil_component_type` (`def+11428`).
pub const GRABBER: u32 = 0;
pub const CONNECTOR: u32 = 1;
pub const STORAGE: u32 = 2;
pub const DRIVER: u32 = 3;
pub const SWIVEL: u32 = 4;
pub const WELL_HEAD: u32 = 5;
pub const GRABBER_END: u32 = 6;

/// A part of a vehicle: the vehicle's id, the part's place in its logic's
/// [`sw_core::logic::misc::Parts`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Holder {
    pub vehicle: u32,
    pub part: u32,
}

/// What holds a rod (a record's attachment, 32 bytes): the part's cell,
/// vehicle and body, which way round it holds it, whether it is a
/// storage's (`+21`), and the part when it is in the world (`+24`) with
/// its `oil_component_type` (the part's `def+11428`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attachment {
    pub voxel: [i32; 3],
    pub vehicle: u32,
    pub body: u32,
    pub flip: bool,
    pub storage: bool,
    pub part: Option<Holder>,
    pub kind: u32,
}

/// A drill rod (its record, 0x70 bytes, and its body).
#[derive(Debug, Clone, PartialEq)]
pub struct Rod {
    /// Its object's id (`+4`).
    pub id: u32,
    pub body: BodyId,
    /// `+56`, 10 m each.
    pub segments: i32,
    /// Its two ends (`+8`, `+32`): its middle less and plus `5 n` along its
    /// own Z.
    pub ends: [[f64; 3]; 2],
    pub attachments: Vec<Attachment>,
    /// The swivel and the well head on it (`+96`, `+104`).
    pub holders: [Option<Holder>; 2],
}

/// What a part holds and how (its `+760` fixed, `+768` slider, `+776`
/// hinge, `+784` ball socket, `+808` the rod), what it last read on its
/// second input (`+752`), and a well head's deposit (`+960`).
#[derive(Debug, Clone, Default)]
struct Grip {
    rod: Option<u32>,
    fixed: Option<JointId>,
    slider: Option<JointId>,
    hinge: Option<JointId>,
    ball: Option<JointId>,
    last_second: bool,
    angle: f32,
    deposit: Option<usize>,
    /// The frames its slider or hinge was made with, kept for when the rod
    /// changes its length (`sub_140369000` makes them anew), and the pieces
    /// it holds the rod to.
    slider_frames: Option<[RodFrame; 2]>,
    hinge_frames: Option<[RodFrame; 2]>,
    kind: u32,
    piece: Option<BodyId>,
    /// A swivel's own random numbers, for its blowout (`+1984`).
    seed: u32,
}

/// What a swivel throws in a tick of its deposit's blowout, for the drops
/// of its body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gush {
    pub vehicle: u32,
    pub body: u32,
    /// Its stream's mouth, which no component's index is.
    pub mouth: u32,
    pub at: [f64; 3],
    pub velocity: [f32; 3],
}

/// A request a part puts to the server's own queue (`a23+832`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RodRequest {
    /// 105 `weld_drill_rods`: rod `b` joins rod `a`, which takes both
    /// lengths (`+152`, `+153`).
    Weld { a: u32, b: u32, segments: [u8; 2] },
    /// 106 `unweld_drill_rods`: the rod is cut into `a` and `b` segments;
    /// `keep_plus` which end the first keeps.
    Unweld { rod: u32, keep_plus: bool, a: u8, b: u8 },
    /// 107 `spawn_drill_rod_storage`: a rod at a storage's cell.
    Storage { vehicle: u32, body: u32, voxel: [i32; 3] },
}

/// The world's drill rods and the parts' grips.
#[derive(Debug, Default)]
pub struct Rigs {
    /// In the order of the environment manager's list.
    pub rods: Vec<Rod>,
    grips: HashMap<Holder, Grip>,
    /// What the parts put to the server's own queue this tick.
    pub requests: Vec<RodRequest>,
    /// The swivels with a well head on another vehicle, and that: the
    /// swivel's vehicle works on a copy of the well head's volumes
    /// (`Rig::lent`), which goes back in the pass after it.
    lent: Vec<[Holder; 2]>,
    /// Events for the peers that are not the host (176), and for every
    /// peer (163 sounds: `sub_140162550(.., 150, at, 5.0, 20.0, 1, 1, 1)`).
    pub told: Vec<Event>,
    pub sounds: Vec<[f64; 3]>,
    pub gushes: Vec<Gush>,
}

/// A vehicle's piece as the pass sees it: its body in the physics, its
/// transform (rows: x, y, z, its centre of mass) and its centre of mass in
/// the vehicle's grid.
#[derive(Debug, Clone, Copy)]
struct Piece {
    id: BodyId,
    m: [f64; 16],
    com: [f32; 3],
}

/// The game's transform of a body (`body+24`): rows the body's axes in
/// the world, then its centre of mass.
fn matrix_of(centre: [f64; 3], q: [f64; 4]) -> [f64; 16] {
    let [x, y, z, w] = q;
    let r = [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + z * w), 2.0 * (x * z - y * w)],
        [2.0 * (x * y - z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + x * w)],
        [2.0 * (x * z + y * w), 2.0 * (y * z - x * w), 1.0 - 2.0 * (x * x + y * y)],
    ];
    let mut m = [0.0; 16];
    for (k, row) in r.iter().enumerate() {
        m[4 * k..4 * k + 3].copy_from_slice(row);
    }
    m[12..15].copy_from_slice(&centre);
    m[15] = 1.0;
    m
}

fn point(m: &[f64; 16], p: [f64; 3]) -> [f64; 3] {
    sw_core::minerals::point(m, p)
}

fn turn(m: &[f64; 16], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|c| v[0] * m[c] + v[1] * m[4 + c] + v[2] * m[8 + c])
}

fn dist2(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]) * (a[i] - b[i])).sum()
}

fn unit(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l <= 0.0 {
        [1.0, 0.0, 0.0]
    } else {
        v.map(|c| c / l)
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The quaternion (x, y, z, w) of a transform's rows.
fn quaternion_of(m: &[f64; 16]) -> [f64; 4] {
    let q = sw_core::tile_scene::quaternion_of(m);
    q.map(f64::from)
}

/// A 3x3 of rows, f32 (`sub_1400CA430(out, a, b)` gives `b a`).
type M3 = [f32; 9];

fn mul3(b: &M3, a: &M3) -> M3 {
    std::array::from_fn(|i| {
        let (r, c) = (i / 3, i % 3);
        (b[3 * r + 1] * a[3 + c] + b[3 * r] * a[c]) + b[3 * r + 2] * a[6 + c]
    })
}

const I3: M3 = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// `[c, 0, -s; 0, 1, 0; s, 0, c]` of `angle` (f32, as `cosf` / `sinf`).
fn about_y(angle: f32) -> M3 {
    let (c, s) = (angle.cos(), angle.sin());
    [c, 0.0, -s, 0.0, 1.0, 0.0, s, 0.0, c]
}

/// `[c, s, 0; -s, c, 0; 0, 0, 1]`.
fn about_z(angle: f32) -> M3 {
    let (c, s) = (angle.cos(), angle.sin());
    [c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0]
}

/// `[1, 0, 0; 0, c, s; 0, -s, c]`.
fn about_x(angle: f32) -> M3 {
    let (c, s) = (angle.cos(), angle.sin());
    [1.0, 0.0, 0.0, 0.0, c, s, 0.0, -s, c]
}

fn frame(r: &M3, origin: [f64; 3]) -> RodFrame {
    let row = |k: usize| [f64::from(r[3 * k]), f64::from(r[3 * k + 1]), f64::from(r[3 * k + 2])];
    RodFrame { origin, axes: [row(0), row(1), row(2)] }
}

const PI: f32 = 3.1415927;
const HALF_PI: f32 = 1.5707964;

/// Where a blowout's drop starts and how it is thrown, from the swivel's
/// frame `m` (v1.15.33 `sub_1403B6400`): within an eighth of a metre of it,
/// down its y by one to one and a half, a little to the sides, times twice
/// the pressure.
fn blowout(m: &[f64; 16], pressure: f32, seed: &mut u32) -> ([f64; 3], [f32; 3]) {
    let mut draw = |range: f32, less: f32| {
        *seed = seed.wrapping_mul(214_013).wrapping_add(2_531_011);
        (*seed >> 16 & 0x7FFF) as f32 / 32767.0 * range - less
    };
    let z = draw(0.2, 0.1);
    let y = -1.0 - draw(0.5, 0.0);
    let x = draw(0.2, 0.1);
    let velocity = turn(m, [x, y, z].map(f64::from)).map(|v| pressure * v as f32 * 2.0);
    let (oz, oy, ox) = (draw(0.25, 0.125), draw(0.25, 0.125), draw(0.25, 0.125));
    ([0, 1, 2].map(|k| f64::from([ox, oy, oz][k]) + m[12 + k]), velocity)
}

/// One part, placed: its mount (from the grid's origin) and its piece.
struct Place {
    mount: Mount,
    piece: Piece,
}

impl Place {
    /// A point of the part's definition (voxels) from the piece's centre of
    /// mass (`(vp * 0.25 - com) + 0.25 R d`, in f32 as the original).
    fn local(&self, d: [f32; 3]) -> [f32; 3] {
        let r = &self.mount.rotation;
        let t = [
            ((d[1] * r[3]) + (d[0] * r[0])) + (d[2] * r[6]),
            ((d[0] * r[1]) + (d[1] * r[4])) + (d[2] * r[7]),
            ((d[0] * r[2]) + (d[1] * r[5])) + (d[2] * r[8]),
        ];
        std::array::from_fn(|i| (self.mount.position[i] - self.piece.com[i]) + t[i] * 0.25)
    }

    fn world(&self, d: [f32; 3]) -> [f64; 3] {
        point(&self.piece.m, self.local(d).map(f64::from))
    }

    /// A direction of the definition in the world, of length one (f64).
    fn direction(&self, d: [f32; 3]) -> [f64; 3] {
        unit(turn(&self.piece.m, self.mount.turn(d).map(f64::from)))
    }

    /// The part's frame in the world (`sub_1400CD240(out, body, [R | o])`):
    /// its rotation's rows turned into the world, its origin (the
    /// component's cell) placed.
    fn frame(&self) -> [f64; 16] {
        let r = self.mount.rotation;
        let mut part = [0.0f64; 16];
        for k in 0..3 {
            for c in 0..3 {
                part[4 * k + c] = f64::from(r[3 * k + c]);
            }
        }
        let o = self.local([0.0; 3]);
        part[12..15].copy_from_slice(&o.map(f64::from));
        part[15] = 1.0;
        multiply(&part, &self.piece.m)
    }
}

/// `a b` of transforms in rows (a point through `a`, then `b`).
fn multiply(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    sw_core::tile_scene::mul(a, b)
}

/// The ray from `origin` along `along` (f32, of length one) against a ball
/// (`sub_1400D9A70`): whether it meets it at or ahead of its origin.
fn ray_meets_ball(origin: [f64; 3], along: [f32; 3], centre: [f64; 3], radius: f32) -> bool {
    let o = [0, 1, 2].map(|i| origin[i] - centre[i]);
    let a = (along[0] * along[0] + along[1] * along[1]) + along[2] * along[2];
    let d = along.map(f64::from);
    let b = (d[1] * o[1] + d[0] * o[0] + d[2] * o[2]) * 2.0;
    let c = o[1] * o[1] + o[0] * o[0] + o[2] * o[2] - f64::from(radius * radius);
    let disc = b * b - f64::from(a) * 4.0 * c;
    if disc < 0.0 {
        return false;
    }
    let root = disc.sqrt();
    let q = if b >= 0.0 { root - b } else { -b - root } * 0.5;
    let (mut near, mut far) = (q / f64::from(a), c / q);
    if near > far {
        std::mem::swap(&mut near, &mut far);
    }
    far >= 0.0
}

impl Rigs {
    fn rod(&self, id: u32) -> Option<&Rod> {
        self.rods.iter().find(|r| r.id == id)
    }

    fn rod_mut(&mut self, id: u32) -> Option<&mut Rod> {
        self.rods.iter_mut().find(|r| r.id == id)
    }

    /// The rods a vehicle's part holds, for its tests and prints.
    pub fn held_by(&self, holder: Holder) -> Option<u32> {
        self.grips.get(&holder).and_then(|g| g.rod)
    }
}

impl Physics {
    /// A rod in the world ([`Space::add_rod`]): of `segments` along the Z
    /// of `transform` (rows), moving at `velocity`. Its record is made at
    /// once, its ends from the transform.
    pub fn add_rod(&mut self, id: u32, transform: &[f64; 16], segments: i32, velocity: [f64; 3]) {
        let centre = [transform[12], transform[13], transform[14]];
        let body = self.space.add_rod(centre, quaternion_of(transform), segments, velocity);
        let mut rod = Rod { id, body, segments, ends: [centre; 2], attachments: Vec::new(), holders: [None; 2] };
        rod.ends = ends(transform, segments);
        self.rigs.rods.push(rod);
    }

    /// The rods among the loaded objects now: each has its body, made as the
    /// other loose objects' once the ground under it is there
    /// ([`Physics::keep_movables`]), at rest where the object is.
    pub(crate) fn keep_rods(&mut self, objects: &[sw_proto::Object]) {
        let mut there: Option<HashSet<u32>> = None;
        for object in objects {
            let sw_proto::object::Body::Drill { segments } = object.body else { continue };
            let id = object.id as u32;
            if there.get_or_insert_with(|| self.rigs.rods.iter().map(|r| r.id).collect()).contains(&id) {
                continue;
            }
            let sound = object.transform.iter().all(|v| v.is_finite()) && super::movables::placeable(object.position());
            if sound && self.ground_ready(object.position()) {
                self.add_rod(id, &object.transform, segments, [0.0; 3]);
            }
        }
    }

    /// A vehicle gone from the world: its parts let go of what they held.
    pub(super) fn rigs_forget(&mut self, vehicle: u32) {
        let holders: Vec<Holder> = self.rigs.grips.keys().filter(|h| h.vehicle == vehicle).copied().collect();
        for h in holders {
            self.rig_let_go(h);
            self.rigs.grips.remove(&h);
        }
    }

    /// A rod gone from the world (its object removed): what held it lets
    /// go (`sub_1404521B0`), its body leaves.
    pub fn remove_rod(&mut self, id: u32) {
        let holders: Vec<Holder> = self.rigs.grips.iter().filter(|(_, g)| g.rod == Some(id)).map(|(h, _)| *h).collect();
        for h in holders {
            self.rig_let_go(h);
        }
        if let Some(at) = self.rigs.rods.iter().position(|r| r.id == id) {
            let rod = self.rigs.rods.remove(at);
            self.space.remove(rod.body);
        }
    }

    /// Where each rod is now, as its object is (`sub_1404483E0`): its
    /// transform (rows) and its length.
    pub fn rod_transforms(&self) -> Vec<(u32, [f64; 16], i32)> {
        self.rigs
            .rods
            .iter()
            .filter_map(|r| {
                let (c, q) = self.space.pose64(r.body)?;
                Some((r.id, matrix_of(c, q), r.segments))
            })
            .collect()
    }

    /// What a rod is grounded on (`sub_1404483E0`, the type-73 object's
    /// tick on the host, kept in the movable's `+848..+864` and copied into
    /// its motion record `+768..+784` by `sub_140453980`): of its
    /// attachments with a part whose body is there, the one whose part's
    /// `oil_component_type` ranks highest (grabber and connector 3, storage
    /// 1, driver 2, swivel 4, the others 0; the later one on a tie), as its
    /// vehicle, its body and the rod's centre in that body's frame
    /// (`sub_1400CD3C0`: through the inverse of the body's 4x4, kept as
    /// f32). None makes event 129 of the rod's motion, Some event 130.
    pub fn rod_grounding(&self, id: u32) -> Option<(u32, u32, [f32; 3])> {
        let rod = self.rigs.rods.iter().find(|r| r.id == id)?;
        let mut best: Option<(&Attachment, Piece)> = None;
        let mut rank = 0;
        for a in &rod.attachments {
            if a.part.is_none() {
                continue;
            }
            let Some(piece) = self.piece_of(a.vehicle, a.body) else { continue };
            let r = match a.kind {
                GRABBER | CONNECTOR => 3,
                STORAGE => 1,
                DRIVER => 2,
                SWIVEL => 4,
                _ => 0,
            };
            if r >= rank {
                best = Some((a, piece));
                rank = r;
            }
        }
        let (a, piece) = best?;
        let (c, _) = self.space.pose64(rod.body)?;
        let m = sw_core::minerals::invert(&piece.m);
        let local = [
            (c[1] * m[4] + c[0] * m[0]) + c[2] * m[8] + m[12],
            c[0] * m[1] + c[1] * m[5] + c[2] * m[9] + m[13],
            c[0] * m[2] + c[1] * m[6] + c[2] * m[10] + m[14],
        ];
        Some((a.vehicle, a.body, local.map(|v| v as f32)))
    }

    /// The parts' requests and events of this tick.
    pub fn take_rod_news(&mut self) -> (Vec<RodRequest>, Vec<Event>, Vec<[f64; 3]>) {
        (std::mem::take(&mut self.rigs.requests), std::mem::take(&mut self.rigs.told), std::mem::take(&mut self.rigs.sounds))
    }

    /// The blowouts of this tick.
    pub fn take_gushes(&mut self) -> Vec<Gush> {
        std::mem::take(&mut self.rigs.gushes)
    }

    pub fn rods(&self) -> &[Rod] {
        &self.rigs.rods
    }

    /// The rods' ends from their bodies (the record's `p1`, `p2`, written in
    /// every object tick).
    pub(super) fn update_rods(&mut self) {
        for rod in &mut self.rigs.rods {
            if let Some((c, q)) = self.space.pose64(rod.body) {
                rod.ends = ends(&matrix_of(c, q), rod.segments);
            }
        }
    }

    /// A vehicle's piece that carries a body of it.
    fn piece_of(&self, vehicle: u32, body: u32) -> Option<Piece> {
        let at = self.places.of(vehicle)?;
        let b = &self.bodies[at];
        let piece = b.pieces.get(*b.piece_of.get(body as usize)?)?;
        let (c, q) = self.space.pose64(piece.id)?;
        Some(Piece { id: piece.id, m: matrix_of(c, q), com: piece.centre.map(|v| v as f32) })
    }

    /// The pass before the vehicles' logic: each oil rig part in turn.
    pub(super) fn rigs_before(&mut self, vehicles: &mut [Vehicle]) {
        for v in 0..vehicles.len() {
            let id = vehicles[v].id;
            let Some(logic) = vehicles[v].logic.as_ref() else { continue };
            // Most vehicles have none: their parts are not walked.
            if logic.misc().rigs().next().is_none() {
                continue;
            }
            let parts = logic.oil_rigs();
            for (index, inputs, number, damage) in parts {
                let holder = Holder { vehicle: id, part: index };
                self.rig_before(&mut vehicles[v], holder, inputs, number, damage);
            }
        }
        self.lend(vehicles);
    }

    /// Lends the swivels the volumes of their well heads on other vehicles.
    fn lend(&self, vehicles: &mut [Vehicle]) {
        for &[swivel, head] in &self.rigs.lent {
            let volumes = rig_among(vehicles, head).map(|rig| Box::new(rig.volumes));
            if let Some(rig) = rig_among(vehicles, swivel) {
                rig.lent = volumes;
            }
        }
    }

    /// Gives them back as the swivels' vehicles have left them.
    fn take_back(&mut self, vehicles: &mut [Vehicle]) {
        for [swivel, head] in std::mem::take(&mut self.rigs.lent) {
            let back = rig_among(vehicles, swivel).and_then(|rig| rig.lent.take());
            if let (Some(volumes), Some(rig)) = (back, rig_among(vehicles, head)) {
                rig.volumes = *volumes;
            }
        }
    }

    /// The pass after the vehicles' logic: a drill driver turns its rod.
    pub(super) fn rigs_after(&mut self, vehicles: &mut [Vehicle]) {
        self.take_back(vehicles);
        for vehicle in vehicles.iter_mut() {
            let id = vehicle.id;
            let Some(logic) = vehicle.logic.as_ref() else { continue };
            let drivers: Vec<(u32, f32, u64)> = logic.misc().rigs().filter(|r| r.2 == DRIVER).map(|(i, _, _, rps, rig)| (i, rps, rig.flags)).collect();
            for (index, rps, flags) in drivers {
                let Some(grip) = self.rigs.grips.get_mut(&Holder { vehicle: id, part: index }) else { continue };
                // sub_1403623D0 type 3, after the speed: `v176`.
                let mut dir = 2 * i32::from(flags & 1 == 0) - 1;
                if flags & 4 != 0 {
                    dir = 1 - 2 * i32::from(flags & 1 == 0);
                }
                let dir = dir as f32;
                if let Some(slider) = grip.slider {
                    let w = (-rps * dir) * PI + (-rps * dir) * PI;
                    self.space.spin_rod_slider(slider, 10000.0, f64::from(w));
                }
                let mut angle = ((dir * rps) * PI + (dir * rps) * PI) / 60.0 + grip.angle;
                if angle > 6.2831855 {
                    angle -= 6.2831855;
                } else if angle < -6.2831855 {
                    angle += 6.2831855;
                }
                grip.angle = angle;
            }
        }
    }

    /// One part's pass before its tick (`sub_1403623D0` up to the speed,
    /// with `sub_140365460` first).
    fn rig_before(&mut self, vehicle: &mut Vehicle, holder: Holder, inputs: [bool; 2], number: f32, damage: u32) {
        let Some(logic) = vehicle.logic.as_ref() else { return };
        let Some((_, part, kind, _, rig)) = logic.misc().rigs().find(|r| r.0 == holder.part) else { return };
        let (Some(mount), body, voxel) = (part.mount, part.body, part.voxel) else { return };
        let (magnet, up, flags) = (rig.magnet, rig.up, rig.flags);
        let Some(piece) = self.piece_of(holder.vehicle, body) else { return };
        let place = Place { mount, piece };
        let (on, second, number) = if damage != 0 { (false, false, 0.0) } else { (inputs[0], inputs[1], number) };
        self.rigs.grips.entry(holder).or_default();
        let at = (holder.vehicle, body, voxel);
        self.common(vehicle, holder, kind, &place, at, magnet, up, on, number);
        match kind {
            CONNECTOR => self.connector(vehicle, holder, &place, at, magnet, flags, second),
            SWIVEL => self.swivel(vehicle, holder, &place, body),
            DRIVER => self.driver_hold(vehicle, holder),
            WELL_HEAD => self.well_head(vehicle, holder, &place, at, on),
            _ => {}
        }
        if let Some(grip) = self.rigs.grips.get_mut(&holder) {
            grip.last_second = second;
        }
    }

    /// `sub_140365460`, the clamps: a rod taken when a part's input asks
    /// and one lies right, let go when it stops asking.
    #[allow(clippy::too_many_arguments)]
    fn common(&mut self, vehicle: &mut Vehicle, holder: Holder, kind: u32, place: &Place, at: (u32, u32, [i32; 3]), magnet: [f32; 3], up: [f32; 3], on: bool, number: f32) {
        // A well head anchored again after a release: its weld to the world.
        if kind == WELL_HEAD {
            let anchored = rig_of(vehicle, holder.part).is_some_and(|r| r.anchored);
            let grip = &self.rigs.grips[&holder];
            if anchored && grip.fixed.is_none() {
                let anchor = rig_of(vehicle, holder.part).map(|r| r.anchor).unwrap_or(IDENTITY);
                let world = self.space.world_anchor();
                let joint = self.space.add_rod_joint(place.piece.id, world, RodJoint::Fixed { frames: [RodFrame::of(&IDENTITY), RodFrame::of(&anchor)] });
                self.rigs.grips.get_mut(&holder).expect("grip").fixed = joint;
            }
        }
        if kind == STORAGE {
            self.storage(vehicle, holder, place, at, magnet);
        }
        if matches!(kind, GRABBER | CONNECTOR | DRIVER | WELL_HEAD) {
            let p = place.world(magnet);
            let grip = self.rigs.grips[&holder].clone();
            let wants = if kind == WELL_HEAD {
                let anchored = rig_of(vehicle, holder.part).is_some_and(|r| r.anchored);
                // Anchored, it holds the rod while the rod is within its
                // reach: `+-(5 n + 0.2)` along the slider.
                let out_of_reach = match (grip.slider, grip.rod.and_then(|r| self.rigs.rod(r))) {
                    (Some(slider), Some(rod)) => {
                        let at = self.space.joint_position(slider).unwrap_or(0.0) as f32;
                        let half = rod.segments as f32 * 10.0 * 0.5;
                        half + 0.2 <= at || at <= -half - 0.2
                    }
                    _ => false,
                };
                anchored && !out_of_reach
            } else {
                on
            };
            if wants && grip.slider.is_none() {
                let u = place.direction(up);
                let mut found = None;
                for (i, rod) in self.rigs.rods.iter().enumerate() {
                    let middle = [0, 1, 2].map(|k| (rod.ends[0][k] + rod.ends[1][k]) * 0.5 - p[k]);
                    let half = f64::from(rod.segments) * 5.0;
                    if half * half <= dot(middle, middle) {
                        continue;
                    }
                    let along = [0, 1, 2].map(|k| (rod.ends[1][k] - rod.ends[0][k]) as f32);
                    let l = ((along[0] * along[0] + along[1] * along[1]) + along[2] * along[2]).sqrt();
                    let along = if l > 0.0 { along.map(|c| c / l) } else { [1.0, 0.0, 0.0] };
                    if !ray_meets_ball(rod.ends[0], along, p, 0.125) {
                        continue;
                    }
                    let d = unit([0, 1, 2].map(|k| rod.ends[1][k] - rod.ends[0][k]));
                    let c = dot(u, d);
                    if c > 0.9995000000000001 {
                        found = Some((i, false));
                        break;
                    }
                    if c < -0.9995000000000001 {
                        found = Some((i, true));
                        break;
                    }
                }
                if let Some((i, flip)) = found {
                    let id = self.rigs.rods[i].id;
                    self.tell(1, id, at, flip);
                    self.attach(vehicle, holder, kind, place, at, magnet, i, flip);
                }
            }
            let grip = self.rigs.grips[&holder].clone();
            if !wants && grip.slider.is_some() {
                if let Some(rod) = grip.rod {
                    self.tell(2, rod, at, false);
                }
                self.rig_let_go(holder);
            }
            // A clamp's slider driven by its number: to `+792`, moved by
            // `0.02 x` the input a tick, at most 0.1 from where it is.
            if kind <= CONNECTOR {
                if let Some(slider) = self.rigs.grips[&holder].slider {
                    let at = self.space.joint_position(slider).unwrap_or(0.0) as f32;
                    if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
                        let wanted = number.clamp(-1.0, 1.0) * 0.02 + rig.slider;
                        let d = (wanted - at).clamp(-0.1, 0.1);
                        rig.slider = d + at;
                        self.space.drive_slider(slider, true, 10000.0, f64::from(d * 25.0));
                        rig.slider += (at - rig.slider) * 0.1;
                    }
                }
            }
            let grip = &self.rigs.grips[&holder];
            let held = grip.slider.is_some() && grip.rod.is_some();
            if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
                rig.held = held;
            }
        }
        if kind == SWIVEL || kind == GRABBER_END {
            let p = place.world(magnet);
            let grip = self.rigs.grips[&holder].clone();
            let holds = if kind == SWIVEL { grip.hinge.is_some() } else { grip.ball.is_some() };
            if on && !holds {
                let u = place.direction(up);
                let mut found = None;
                for (i, rod) in self.rigs.rods.iter().enumerate() {
                    if !(dist2(rod.ends[0], p) < 0.0625 || dist2(rod.ends[1], p) < 0.0625) {
                        continue;
                    }
                    if kind == GRABBER_END {
                        found = Some((i, false));
                        break;
                    }
                    let c = dot(u, unit([0, 1, 2].map(|k| rod.ends[1][k] - rod.ends[0][k])));
                    if c > 0.9995000000000001 {
                        found = Some((i, false));
                        break;
                    }
                    if c < -0.9995000000000001 {
                        found = Some((i, true));
                        break;
                    }
                }
                if let Some((i, flip)) = found {
                    let id = self.rigs.rods[i].id;
                    self.tell(1, id, at, flip);
                    self.attach(vehicle, holder, kind, place, at, magnet, i, flip);
                }
            }
            let grip = self.rigs.grips[&holder].clone();
            let holds = if kind == SWIVEL { grip.hinge.is_some() } else { grip.ball.is_some() };
            if !on && holds {
                if let Some(rod) = grip.rod {
                    self.tell(2, rod, at, false);
                }
                self.rig_let_go(holder);
            }
            let grip = &self.rigs.grips[&holder];
            let held = if kind == SWIVEL { grip.hinge.is_some() } else { grip.ball.is_some() && grip.rod.is_some() };
            if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
                rig.held = held;
            }
        }
    }

    /// The storage (type 2) of the common function: with nothing held and
    /// no weld, a lone rod of one segment whose ends lie at its two ends
    /// (5 m either way along its Z from its point, within 0.25 m) is
    /// taken; holding one, it lets go as soon as anything but a storage
    /// holds the rod too.
    fn storage(&mut self, vehicle: &mut Vehicle, holder: Holder, place: &Place, at: (u32, u32, [i32; 3]), magnet: [f32; 3]) {
        let grip = self.rigs.grips[&holder].clone();
        let lone = |r: &Rod| r.segments == 1 && r.attachments.is_empty();
        match grip.rod {
            None => {
                if grip.fixed.is_none() && self.rigs.rods.iter().any(lone) {
                    let a = place.world([magnet[0] + 0.0, magnet[1] + 0.0, magnet[2] + 20.0]);
                    let b = place.world([magnet[0] - 0.0, magnet[1] - 0.0, magnet[2] - 20.0]);
                    let found = self.rigs.rods.iter().enumerate().filter(|(_, r)| lone(r)).find_map(|(i, r)| {
                        if dist2(r.ends[0], a) < 0.0625 && dist2(r.ends[1], b) < 0.0625 {
                            Some((i, true))
                        } else if dist2(r.ends[0], b) < 0.0625 && dist2(r.ends[1], a) < 0.0625 {
                            Some((i, false))
                        } else {
                            None
                        }
                    });
                    if let Some((i, flip)) = found {
                        let id = self.rigs.rods[i].id;
                        self.tell(1, id, at, flip);
                        self.attach(vehicle, holder, STORAGE, place, at, magnet, i, flip);
                    }
                }
            }
            Some(rod) if grip.fixed.is_some() => {
                let others = self.rigs.rod(rod).is_some_and(|r| r.attachments.iter().any(|a| !a.storage));
                if others {
                    self.tell(2, rod, at, false);
                    self.rig_let_go(holder);
                }
            }
            Some(_) => {}
        }
        let grip = &self.rigs.grips[&holder];
        let held = grip.fixed.is_some() && grip.rod.is_some();
        if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
            rig.held = held;
        }
    }

    /// Event 175 to the peers that are not the host.
    fn tell(&mut self, kind: u32, rod: u32, at: (u32, u32, [i32; 3]), flip: bool) {
        self.rigs.told.push(Event::ComponentDrillRodConstraint { kind, rod_id: rod, vehicle_id: at.0, body_id: at.1, voxel: at.2, flip });
    }

    /// `sub_140367370`: a part takes rod `i` - its constraint by its type,
    /// the rod roused, the part in the rod's record.
    #[allow(clippy::too_many_arguments)]
    fn attach(&mut self, vehicle: &mut Vehicle, holder: Holder, kind: u32, place: &Place, at: (u32, u32, [i32; 3]), magnet: [f32; 3], i: usize, flip: bool) {
        let (rod_body, segments, rod_m) = {
            let rod = &self.rigs.rods[i];
            let Some((c, q)) = self.space.pose64(rod.body) else { return };
            (rod.body, rod.segments, matrix_of(c, q))
        };
        let flags = rig_of(vehicle, holder.part).map_or(0, |r| r.flags);
        let bore = rig_of(vehicle, holder.part).map_or(0.0, |r| r.bore);
        let p = place.local(magnet).map(f64::from);
        let world = place.world(magnet);
        let mc = place.mount.rotation;
        // Which end of the rod the part is at: its point in the rod's frame.
        let side = |n: i32| {
            let local = point(&sw_core::minerals::invert(&rod_m), world);
            if local[2] <= 0.0 {
                f64::from(n) * -5.0
            } else {
                f64::from(n) * 5.0
            }
        };
        let grip = self.rigs.grips.get(&holder).cloned().unwrap_or_default();
        match kind {
            STORAGE if grip.fixed.is_none() => {
                let mut r1 = about_y(HALF_PI);
                if flags & 2 != 0 {
                    r1 = mul3(&about_z(PI), &r1);
                }
                let r3 = if flip { about_z(PI) } else { I3 };
                let fa = mul3(&r3, &mul3(&r1, &mc));
                let joint = self.space.add_rod_joint(place.piece.id, rod_body, RodJoint::Fixed { frames: [frame(&fa, p), frame(&r1, [0.0; 3])] });
                self.rigs.grips.entry(holder).or_default().fixed = joint;
            }
            SWIVEL if grip.hinge.is_none() => {
                let r1 = about_x(-HALF_PI);
                let r2 = if flip { about_x(PI) } else { I3 };
                let fa = mul3(&r2, &mul3(&r1, &mc));
                let fb = frame(&I3, [0.0, 0.0, side(segments)]);
                let frames = [frame(&fa, p), fb];
                let joint = self.space.add_rod_joint(place.piece.id, rod_body, RodJoint::Hinge { frames });
                let grip = self.rigs.grips.entry(holder).or_default();
                grip.hinge = joint;
                grip.hinge_frames = Some(frames);
            }
            GRABBER_END if grip.ball.is_none() => {
                let joint = self.space.add_rod_joint(place.piece.id, rod_body, RodJoint::Ball { pivots: [p, [0.0, 0.0, side(segments)]] });
                self.rigs.grips.entry(holder).or_default().ball = joint;
            }
            GRABBER | CONNECTOR | DRIVER | WELL_HEAD if grip.slider.is_none() => {
                let mut r1 = I3;
                if kind <= CONNECTOR {
                    if flags & 4 != 0 {
                        r1 = about_y(PI);
                    }
                } else if flags & 2 != 0 {
                    r1 = about_z(PI);
                }
                let base = mul3(&r1, &mc);
                let r2 = if kind <= CONNECTOR { about_y(HALF_PI) } else { about_z(-HALF_PI) };
                let r3 = if flip { about_y(PI) } else { I3 };
                let fb = frame(&mul3(&r2, &base), p);
                let fa = frame(&mul3(&r3, &about_y(HALF_PI)), [0.0; 3]);
                let half = (segments as f32 * 10.0) * 0.5;
                let (low, high) = if kind == WELL_HEAD { (half - bore, half + 1.0) } else { (-half, half) };
                let joint = self.space.add_rod_joint(rod_body, place.piece.id, RodJoint::Slider { frames: [fa, fb], limits: [f64::from(low), f64::from(high)] });
                if let Some(j) = joint {
                    if kind != WELL_HEAD {
                        self.space.drive_slider(j, true, 10000.0, 0.0);
                    }
                }
                if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
                    rig.slider = 0.0;
                }
                if kind == WELL_HEAD {
                    self.space.set_collision_groups(rod_body, rods::GROUP, rods::WELL_HEAD_MASK);
                    self.space.ignore_pair(rod_body, place.piece.id);
                }
                let grip = self.rigs.grips.entry(holder).or_default();
                grip.slider = joint;
                grip.slider_frames = Some([fa, fb]);
            }
            _ => {}
        }
        self.space.wake(rod_body);
        let id = self.rigs.rods[i].id;
        let grip = self.rigs.grips.entry(holder).or_default();
        grip.rod = Some(id);
        grip.kind = kind;
        grip.piece = Some(place.piece.id);
        let rod = &mut self.rigs.rods[i];
        if kind == SWIVEL || kind == WELL_HEAD {
            if rod.holders[0].is_none() {
                rod.holders[0] = Some(holder);
            } else if rod.holders[1].is_none() {
                rod.holders[1] = Some(holder);
            }
        }
        match rod.attachments.iter_mut().find(|a| (a.vehicle, a.body, a.voxel) == at) {
            Some(a) => {
                a.part = Some(holder);
                a.kind = kind;
            }
            None => rod.attachments.push(Attachment { voxel: at.2, vehicle: at.0, body: at.1, flip, storage: kind == STORAGE, part: Some(holder), kind }),
        }
    }

    /// `sub_140368A50` with `sub_140368DA0`: a part lets go of its rod - the
    /// rod roused (a well head's rod meets everything again), the part's
    /// entry out of the rod's record, its constraints gone.
    fn rig_let_go(&mut self, holder: Holder) {
        let Some(grip) = self.rigs.grips.get(&holder).cloned() else { return };
        if let Some(id) = grip.rod {
            if let Some(rod) = self.rigs.rods.iter_mut().find(|r| r.id == id) {
                self.space.wake(rod.body);
                if grip.slider.is_some() && rod.holders.contains(&Some(holder)) {
                    // A well head's: only it is in `holders` with a slider.
                    self.space.set_collision_groups(rod.body, rods::GROUP, rods::MASK);
                    // The piece it is on, which `attach` had it pass through.
                    if let Some(piece) = grip.piece {
                        self.space.ignore_pair_off(rod.body, piece);
                    }
                }
                if let Some(at) = rod.attachments.iter().position(|a| a.part == Some(holder)) {
                    rod.attachments.remove(at);
                }
                for h in &mut rod.holders {
                    if *h == Some(holder) {
                        *h = None;
                    }
                }
            }
        }
        let grip = self.rigs.grips.entry(holder).or_default();
        for joint in [grip.fixed.take(), grip.slider.take(), grip.hinge.take(), grip.ball.take()].into_iter().flatten() {
            self.space.remove_joint(joint);
        }
        grip.rod = None;
    }

    /// Type 1, the connector (`sub_1403623D0` case 1): whether the rod it
    /// holds lines up with another, at one of the rod's own joints (every
    /// 10 m) or end to end with another rod, and on a rising second input
    /// the request to cut there (106) or to weld the two (105).
    #[allow(clippy::too_many_arguments)]
    fn connector(&mut self, vehicle: &mut Vehicle, holder: Holder, place: &Place, _at: (u32, u32, [i32; 3]), magnet: [f32; 3], flags: u64, second: bool) {
        let mut aligned = false;
        let grip = self.rigs.grips[&holder].clone();
        let rising = second && !grip.last_second;
        if let Some(own) = grip.rod.and_then(|r| self.rigs.rod(r)).cloned() {
            let base = place.world(magnet);
            let sx = (2 * i32::from(flags & 1 == 0) - 1) as f32 * 0.0;
            let sy = if flags & 2 != 0 { -1.0f32 } else { 1.0 };
            let sz = if flags & 4 != 0 { -1.0f32 } else { 1.0 };
            let q = place.world([sx, sy, sz + sz]);
            let Some((c, r)) = self.space.pose64(own.body) else { return };
            let m = matrix_of(c, r);
            let mut cut = false;
            if own.segments > 1 {
                let inv = sw_core::minerals::invert(&m);
                let z = point(&inv, q)[2];
                let half = own.segments as f32 as f64 * 5.0;
                let mut joint = 10.0 - half;
                let mut index = 1i32;
                let last = half - 5.0;
                while last > joint {
                    if (z - joint).abs() < 0.25 {
                        aligned = true;
                        break;
                    }
                    joint += 10.0;
                    index += 1;
                }
                if aligned && rising {
                    let zp = point(&inv, base)[2];
                    let keep_plus = zp > z;
                    let (a, b) = if keep_plus { (own.segments - index, index) } else { (index, own.segments - index) };
                    self.rigs.requests.push(RodRequest::Unweld { rod: own.id, keep_plus, a: a as u8, b: b as u8 });
                    self.rigs.sounds.push(q);
                    cut = true;
                }
            }
            if !cut && (dist2(own.ends[0], q) < 0.0625 || dist2(own.ends[1], q) < 0.0625) {
                let zs = [m[8], m[9], m[10]];
                for other in self.rigs.rods.iter().filter(|r| r.id != own.id) {
                    let Some((oc, oq)) = self.space.pose64(other.body) else { continue };
                    let om = matrix_of(oc, oq);
                    let n = f64::from(other.segments + own.segments) * 5.0 + 1.0;
                    if n * n <= dist2(oc, c) {
                        continue;
                    }
                    let zo = [om[8], om[9], om[10]];
                    let end = |m: &[f64; 16], z: [f64; 3], k: f64, s: i32| [0, 1, 2].map(|i| z[i] * f64::from(s) * k + m[12 + i]);
                    let (op, on) = (end(&om, zo, 5.0, other.segments), end(&om, zo, -5.0, other.segments));
                    let (sp, sn) = (end(&m, zs, 5.0, own.segments), end(&m, zs, -5.0, own.segments));
                    let mut near = dist2(on, sp) < 0.02 || dist2(op, sp) < 0.02;
                    if dist2(on, sn) < 0.02 {
                        near = true;
                    }
                    let parallel = dot(zs, zo).abs() > 0.9995000000000001;
                    if (dist2(op, sn) < 0.02 || near) && parallel {
                        aligned = true;
                        if rising {
                            self.rigs.requests.push(RodRequest::Weld { a: own.id, b: other.id, segments: [own.segments as u8, other.segments as u8] });
                            self.rigs.sounds.push(q);
                            break;
                        }
                    }
                }
            }
        }
        if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
            rig.aligned = aligned;
        }
    }

    /// Type 4, the swivel (`sub_1403623D0` case 4): with a well head on the
    /// same rod (the rod's `+96` / `+104`) its fluids go into and out of the
    /// well head's first volume ([`sw_core::logic::misc::Parts::tick_oil_fluids`]),
    /// whichever vehicle that is on, and past 97 % of what its
    /// deposit held at most the deposit blows out through it, one a tick,
    /// in drops thrown down its y (v1.15.33 `sub_1403B6400`).
    fn swivel(&mut self, vehicle: &mut Vehicle, holder: Holder, place: &Place, body: u32) {
        let partner = self.rigs.grips[&holder].rod.and_then(|r| self.rigs.rod(r)).and_then(|rod| match rod.holders {
            [Some(a), Some(b)] if a == holder => Some(b),
            [Some(a), Some(b)] if b == holder => Some(a),
            _ => None,
        });
        let head = partner.filter(|h| self.rigs.grips.get(h).is_some_and(|g| g.kind == WELL_HEAD));
        if let Some(d) = head.and_then(|h| self.rigs.grips.get(&h)).and_then(|g| g.deposit) {
            let pressure = self.oil.pressure(d);
            if pressure > 0.1 {
                self.oil.blow(d);
                let seed = &mut self.rigs.grips.entry(holder).or_default().seed;
                let (at, velocity) = blowout(&place.frame(), pressure, seed);
                self.rigs.gushes.push(Gush { vehicle: holder.vehicle, body, mouth: u32::MAX - holder.part, at, velocity });
            }
        }
        let same = head.filter(|h| h.vehicle == holder.vehicle).map(|h| h.part);
        if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
            rig.partner = same;
        }
        if let Some(head) = head.filter(|h| h.vehicle != holder.vehicle) {
            self.rigs.lent.push([holder, head]);
        }
    }

    /// Type 3 before its speed: the driver turns no faster than its rod
    /// does - its speed taken down to the rod's spin, or the rod's spin
    /// brought down to its speed - and the rod is roused.
    fn driver_hold(&mut self, vehicle: &mut Vehicle, holder: Holder) {
        let Some(rod) = self.rigs.grips[&holder].rod.and_then(|r| self.rigs.rod(r)).map(|r| r.body) else { return };
        let Some(f) = self.space.frame(rod) else { return };
        let w = f.spin.map(|v| v as f32);
        let s = ((w[1] * w[1]) + (w[0] * w[0])) + (w[2] * w[2]);
        let s = s.sqrt();
        let Some((rps, _)) = rig_mut(vehicle, holder.part) else { return };
        if s <= rps.abs() {
            *rps = s;
        } else {
            let l = s;
            let spin = w.map(|c| f64::from(c / l * *rps));
            self.space.set_spin(rod, spin);
        }
        self.space.wake(rod);
    }

    /// Type 5, the well head (`sub_1403623D0` case 5): it bores while its
    /// rod turns, it draws oil from the deposit at the bottom of its bore,
    /// it anchors to static ground under it when switched on, and lets go
    /// of the ground (and of its rod, when the rod's end is not below it)
    /// when switched off.
    fn well_head(&mut self, vehicle: &mut Vehicle, holder: Holder, place: &Place, at: (u32, u32, [i32; 3]), on: bool) {
        let m = place.frame();
        let grip = self.rigs.grips[&holder].clone();
        let mut depth = 0.0f32;
        let Some((_, rig)) = rig_mut(vehicle, holder.part) else { return };
        let mut bore = rig.bore;
        let [mut slurry, mut oil] = rig.volumes;
        let mut grip = grip;
        if let Some(rod) = grip.rod.and_then(|r| self.rigs.rod(r)).cloned() {
            if let Some(f) = self.space.frame(rod.body) {
                let w = f.spin.map(|v| v as f32);
                let s = (((w[1] * w[1]) + (w[0] * w[0])) + (w[2] * w[2])).sqrt();
                let turning = s.abs().min(5.0);
                let spin = (turning - 5.0) * 0.1 + 1.0;
                let inv = sw_core::minerals::invert(&m);
                let low = point(&inv, rod.ends[0])[1].min(point(&inv, rod.ends[1])[1]);
                depth = (-low - 2.0) as f32;
                if turning > 0.5 {
                    let used = spin * 0.0099999998;
                    if let Some(slider) = grip.slider {
                        if depth <= bore - 0.1 {
                            self.space.spin_rod_slider(slider, 1.0, 0.0);
                        } else if slurry.vol[8] <= used {
                            self.space.spin_rod_slider(slider, 6.0, 0.0);
                        } else {
                            bore += (spin * 1.0) * 0.001;
                            slurry.vol[8] -= used;
                            slurry.vol[9] += used;
                            let half = rod.segments as f32 * 5.0;
                            self.space.set_rod_slider_limits(slider, f64::from(half - bore), f64::from(half + 1.0));
                            self.space.spin_rod_slider(slider, 2.0, 0.0);
                        }
                    }
                }
            }
        }
        // The oil at the bottom of the bore (`pos - bore * up`).
        let bottom = point(&m, [0.0, f64::from(-bore), 0.0]);
        let room = (100.0f32 - oil.total).max(0.0);
        grip.deposit = self.oil.at(bottom);
        if let Some(d) = grip.deposit {
            let drawn = self.oil.draw(d, room);
            if drawn > 0.0 {
                oil.vol[5] += drawn;
                oil.recount();
            }
        }
        if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
            rig.volumes = [slurry, oil];
        }
        let anchored = rig_of(vehicle, holder.part).is_some_and(|r| r.anchored);
        let mut anchored_now = anchored;
        if on && !anchored {
            // Upright (its up within 30 degrees of the world's), and each of
            // five rays a metre down from 3 m below it meets the ground,
            // whatever else is in its way: every hit is looked at for the
            // collision flag 1 (`sub_1403B6400`, `sub_140105570`), which
            // the tiles' meshes and the sea floor alone are given
            // (`sub_140214F50`, `sub_1404CD4D0`). A static vehicle has none
            // and holds no well head.
            if m[5] > 0.866 {
                let points = [[-1.0, -3.0, 0.0], [1.0, -3.0, 0.0], [0.0, -3.0, -1.0], [0.0, -3.0, 1.0], [0.0, -3.0, 0.0]];
                let all = points.iter().all(|d| {
                    let from = point(&m, *d);
                    let to = point(&m, [d[0], d[1] - 1.0, d[2]]);
                    self.space.ray_all(from, to, 127, 255).iter().any(|hit| hit.ground)
                });
                if all {
                    let world = self.space.world_anchor();
                    let anchor = place.piece.m;
                    grip.fixed = self.space.add_rod_joint(place.piece.id, world, RodJoint::Fixed { frames: [RodFrame::of(&IDENTITY), RodFrame::of(&anchor)] });
                    if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
                        rig.anchor = anchor;
                        rig.anchored = true;
                    }
                    anchored_now = true;
                    self.rigs.sounds.push([m[12], m[13], m[14]]);
                }
            }
        } else if !on && anchored {
            let held = grip.slider.is_some() && grip.rod.is_some();
            if !(held && depth > 0.0) {
                if held {
                    if let Some(rod) = grip.rod {
                        self.tell(2, rod, at, false);
                    }
                    self.rigs.grips.insert(holder, grip.clone());
                    self.rig_let_go(holder);
                    grip = self.rigs.grips[&holder].clone();
                }
                if let Some(fixed) = grip.fixed.take() {
                    self.space.remove_joint(fixed);
                }
                if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
                    rig.anchored = false;
                    rig.anchor = IDENTITY;
                }
                anchored_now = false;
                self.rigs.sounds.push([m[12], m[13], m[14]]);
            }
        }
        self.rigs.grips.insert(holder, grip);
        if let Some((_, rig)) = rig_mut(vehicle, holder.part) {
            rig.bore = bore;
            rig.held = anchored_now;
            rig.depth = depth;
        }
    }
}

const IDENTITY: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// A rod's two ends from its transform: its middle less and plus `5 n`
/// along its Z.
fn ends(m: &[f64; 16], segments: i32) -> [[f64; 3]; 2] {
    let half = f64::from(segments) * 5.0;
    [[0, 1, 2].map(|i| m[12 + i] - m[8 + i] * half), [0, 1, 2].map(|i| m[12 + i] + m[8 + i] * half)]
}

fn rig_of(vehicle: &Vehicle, part: u32) -> Option<&sw_core::logic::misc::Rig> {
    vehicle.logic.as_ref()?.misc().rigs().find(|r| r.0 == part).map(|r| r.4)
}

fn rig_among(vehicles: &mut [Vehicle], holder: Holder) -> Option<&mut sw_core::logic::misc::Rig> {
    rig_mut(vehicles.iter_mut().find(|v| v.id == holder.vehicle)?, holder.part).map(|(_, rig)| rig)
}

fn rig_mut(vehicle: &mut Vehicle, part: u32) -> Option<(&mut f32, &mut sw_core::logic::misc::Rig)> {
    vehicle.logic.as_mut()?.misc_mut().rig_mut(part)
}

/// What handling a rod request did, for the session to tell: objects made
/// (77), changed (78) and gone (79), events for the peers that are not the
/// host (175, 176) and for every peer (176 of a storage's rod, 177).
#[derive(Debug, Default)]
pub struct RodOutcome {
    pub added: Vec<u32>,
    pub updated: Vec<u32>,
    pub removed: Vec<u32>,
    pub told: Vec<Event>,
    pub everyone: Vec<Event>,
}

impl Physics {
    /// A request the parts put to the server's own queue, handled as the
    /// server handles it (`sub_140698FF0` cases 105, 106, 107); `new_id`
    /// gives the id of an object made.
    pub fn handle_rod_request(&mut self, request: RodRequest, vehicles: &mut [Vehicle], new_id: &mut dyn FnMut() -> u32) -> RodOutcome {
        let mut out = RodOutcome::default();
        match request {
            RodRequest::Storage { vehicle, body, voxel } => self.storage_rod(vehicles, vehicle, body, voxel, new_id, &mut out),
            RodRequest::Weld { a, b, segments } => self.weld(vehicles, a, b, segments, &mut out),
            RodRequest::Unweld { rod, keep_plus, a, b } => self.unweld(vehicles, rod, keep_plus, a, b, new_id, &mut out),
        }
        out
    }

    /// Case 107: a rod of one segment at a storage's point, turned as the
    /// storage is (`mat = body * [R | (vp * 0.25 - com) + 0.25 R magnet]`);
    /// everyone is told with event 176 kind 0, the storage takes it in its
    /// next tick.
    fn storage_rod(&mut self, vehicles: &mut [Vehicle], vehicle: u32, body: u32, voxel: [i32; 3], new_id: &mut dyn FnMut() -> u32, out: &mut RodOutcome) {
        let Some(v) = vehicles.iter().find(|v| v.id == vehicle) else { return };
        let Some(logic) = v.logic.as_ref() else { return };
        let Some((_, part, _, _, rig)) = logic.misc().rigs().find(|r| r.1.body == body && r.1.voxel == voxel && r.2 == STORAGE) else { return };
        let (Some(mount), magnet) = (part.mount, rig.magnet) else { return };
        let Some(piece) = self.piece_of(vehicle, body) else { return };
        let place = Place { mount, piece };
        let mut part_m = [0.0f64; 16];
        for k in 0..3 {
            for c in 0..3 {
                part_m[4 * k + c] = f64::from(mount.rotation[3 * k + c]);
            }
        }
        part_m[12..15].copy_from_slice(&place.local(magnet).map(f64::from));
        part_m[15] = 1.0;
        let m = multiply(&part_m, &piece.m);
        let id = new_id();
        self.add_rod(id, &m, 1, [0.0; 3]);
        out.added.push(id);
        out.everyone.push(Event::ComponentDrillRodConstraint { kind: 0, rod_id: id, vehicle_id: vehicle, body_id: body, voxel, flip: false });
    }

    /// The parts that hold a rod whose length changed make their slider or
    /// hinge anew on the frames they had (`sub_1405F09C0` ->
    /// `sub_140369000`): a slider's limits `+-5 n` (a well head's `5 n -
    /// bore .. 5 n + 1`), its motor on again but for a well head's; a
    /// hinge's frame on the rod at `+-5 n` on the side it was.
    fn remake_grips(&mut self, vehicles: &[Vehicle], rod: u32) {
        let Some((body, segments)) = self.rigs.rod(rod).map(|r| (r.body, r.segments)) else { return };
        let holders: Vec<Holder> = self.rigs.grips.iter().filter(|(_, g)| g.rod == Some(rod)).map(|(h, _)| *h).collect();
        for h in holders {
            let bore = vehicles.iter().find(|v| v.id == h.vehicle).and_then(|v| rig_of(v, h.part)).map_or(0.0, |r| r.bore);
            let grip = self.rigs.grips.get_mut(&h).expect("grip");
            let half = segments as f32 * 10.0 * 0.5;
            if let (Some(slider), Some(frames), Some(piece)) = (grip.slider, grip.slider_frames, grip.piece) {
                self.space.remove_joint(slider);
                let (low, high) = if grip.kind == WELL_HEAD { (half - bore, half + 1.0) } else { (-half, half) };
                grip.slider = self.space.add_rod_joint(body, piece, RodJoint::Slider { frames, limits: [f64::from(low), f64::from(high)] });
                if let (Some(j), true) = (grip.slider, grip.kind != WELL_HEAD) {
                    self.space.drive_slider(j, true, 10000.0, 0.0);
                }
            }
            if let (Some(hinge), Some(mut frames), Some(piece)) = (grip.hinge, grip.hinge_frames, grip.piece) {
                self.space.remove_joint(hinge);
                let z = frames[1].origin[2];
                frames[1].origin[2] = if z < 0.0 { f64::from(segments) * -5.0 } else { f64::from(segments) * 5.0 };
                grip.hinge = self.space.add_rod_joint(piece, body, RodJoint::Hinge { frames });
                grip.hinge_frames = Some(frames);
            }
        }
    }

    /// Where along its rod a part holds it (`sub_140369430`): a slider's
    /// place times its frame's turn onto the rod's Z, a hinge's frame on
    /// the rod.
    fn place_along(&self, holder: Holder) -> f64 {
        let Some(grip) = self.rigs.grips.get(&holder) else { return 0.0 };
        if grip.rod.is_none() {
            return 0.0;
        }
        if let (Some(slider), Some(frames)) = (grip.slider, grip.slider_frames) {
            let at = self.space.joint_position(slider).unwrap_or(0.0) as f32;
            return f64::from(at) * frames[0].axes[0][2];
        }
        if let (true, Some(frames)) = (grip.kind == SWIVEL, grip.hinge_frames) {
            return frames[1].origin[2];
        }
        0.0
    }

    /// The parts of a rod's record that are in the world, and their places.
    fn holders_of(&self, rod: u32) -> Vec<(Attachment, Holder)> {
        self.rigs.rod(rod).map_or_else(Vec::new, |r| r.attachments.iter().filter_map(|a| Some((*a, a.part?))).collect())
    }

    /// A part holding `rod` again after the rod was cut or joined (event
    /// 176 kind 1's apply, `sub_1405F0B10` -> `sub_140367370`).
    fn hold_again(&mut self, vehicles: &mut [Vehicle], holder: Holder, at: (u32, u32, [i32; 3]), rod: u32, flip: bool) {
        let Some(i) = self.rigs.rods.iter().position(|r| r.id == rod) else { return };
        let Some(v) = vehicles.iter_mut().find(|v| v.id == holder.vehicle) else { return };
        let Some((kind, mount, body, magnet)) = v.logic.as_ref().and_then(|l| l.misc().rigs().find(|r| r.0 == holder.part).and_then(|(_, p, k, _, r)| Some((k, p.mount?, p.body, r.magnet)))) else { return };
        let Some(piece) = self.piece_of(holder.vehicle, body) else { return };
        let place = Place { mount, piece };
        self.attach(v, holder, kind, &place, at, magnet, i, flip);
    }

    /// Case 105: rod `b` is welded onto `a`. The parts holding `b` let go
    /// (176 kind 2), `b` leaves the world, `a` takes both lengths and
    /// moves `5 x b's segments` toward where `b` was; the parts that held
    /// `b` hold `a` again, each the way round its axis now lies along `a`.
    fn weld(&mut self, vehicles: &mut [Vehicle], a: u32, b: u32, segments: [u8; 2], out: &mut RodOutcome) {
        if a == b || self.rigs.rod(a).is_none() || self.rigs.rod(b).is_none() {
            return;
        }
        let mut moved = Vec::new();
        for (att, holder) in self.holders_of(b).into_iter().rev() {
            out.told.push(Event::ComponentDrillRodConstraint { kind: 2, rod_id: b, vehicle_id: att.vehicle, body_id: att.body, voxel: att.voxel, flip: att.flip });
            self.rig_let_go(holder);
            moved.push((att, holder));
        }
        let b_centre = self.rigs.rod(b).and_then(|r| self.space.pose64(r.body)).map(|(c, _)| c).unwrap_or([0.0; 3]);
        self.remove_rod(b);
        out.removed.push(b);
        out.everyone.push(Event::RemoveDrillRodData { record_id: b });
        let Some(body) = self.rigs.rod(a).map(|r| r.body) else { return };
        self.space.wake(body);
        let n = i32::from(segments[0]) + i32::from(segments[1]);
        self.space.resize_rod(body, n);
        if let Some(r) = self.rigs.rod_mut(a) {
            r.segments = n;
        }
        let Some((c, q)) = self.space.pose64(body) else { return };
        let mut m = matrix_of(c, q);
        let z = [m[8], m[9], m[10]];
        let s = if dot(z, [0, 1, 2].map(|i| b_centre[i] - c[i])) <= 0.0 { -5.0 } else { 5.0 };
        for i in 0..3 {
            m[12 + i] += z[i] * f64::from(segments[1]) * s;
        }
        self.space.set_pose(body, [m[12], m[13], m[14]], q);
        if let Some(r) = self.rigs.rod_mut(a) {
            r.ends = ends(&m, n);
        }
        let axis = self.rigs.rod(a).map(|r| unit([0, 1, 2].map(|i| r.ends[1][i] - r.ends[0][i]))).unwrap_or([0.0, 0.0, 1.0]);
        out.updated.push(a);
        out.told.push(Event::UpdateDrillRodConstraints { rod_id: a, position: [m[12], m[13], m[14]], rotation: q.map(|v| v as f32) });
        self.remake_grips(vehicles, a);
        for (att, holder) in moved {
            let up = vehicles.iter().find(|v| v.id == holder.vehicle).and_then(|v| {
                let (_, p, _, _, r) = v.logic.as_ref()?.misc().rigs().find(|r| r.0 == holder.part)?;
                let piece = self.piece_of(holder.vehicle, p.body)?;
                Some(Place { mount: p.mount?, piece }.direction(r.up))
            });
            let flip = up.is_some_and(|u| dot(u, axis) <= 0.0);
            out.told.push(Event::ComponentDrillRodConstraint { kind: 1, rod_id: a, vehicle_id: att.vehicle, body_id: att.body, voxel: att.voxel, flip });
            self.hold_again(vehicles, holder, (att.vehicle, att.body, att.voxel), a, flip);
        }
    }

    /// Case 106: a rod is cut into `a` segments, which stay, and `b`, a new
    /// rod beyond them (on the plus end with `keep_plus`, else the minus);
    /// the parts beyond the cut let go of the old and hold the new one.
    #[allow(clippy::too_many_arguments)]
    fn unweld(&mut self, vehicles: &mut [Vehicle], rod: u32, keep_plus: bool, a: u8, b: u8, new_id: &mut dyn FnMut() -> u32, out: &mut RodOutcome) {
        let Some((body, segments)) = self.rigs.rod(rod).map(|r| (r.body, r.segments)) else { return };
        let mut moved = Vec::new();
        let split = if keep_plus { f64::from(segments * 5 - i32::from(a) * 10) } else { f64::from(i32::from(a) * 10 - segments * 5) };
        for (att, holder) in self.holders_of(rod) {
            let t = self.place_along(holder);
            if if keep_plus { split > t } else { t > split } {
                out.told.push(Event::ComponentDrillRodConstraint { kind: 2, rod_id: rod, vehicle_id: att.vehicle, body_id: att.body, voxel: att.voxel, flip: att.flip });
                self.rig_let_go(holder);
                moved.push((att, holder));
            }
        }
        self.space.wake(body);
        self.space.resize_rod(body, i32::from(a));
        if let Some(r) = self.rigs.rod_mut(rod) {
            r.segments = i32::from(a);
        }
        let Some((c, q)) = self.space.pose64(body) else { return };
        let m = matrix_of(c, q);
        let z = [m[8], m[9], m[10]];
        let s = if keep_plus { 1.0 } else { -1.0 };
        let kept: [f64; 3] = std::array::from_fn(|i| c[i] + z[i] * f64::from(b) * 5.0 * s);
        let mut cut = m;
        for i in 0..3 {
            cut[12 + i] = c[i] - z[i] * f64::from(a) * 5.0 * s;
        }
        self.space.set_pose(body, kept, q);
        let mut kept_m = m;
        kept_m[12..15].copy_from_slice(&kept);
        if let Some(r) = self.rigs.rod_mut(rod) {
            r.ends = ends(&kept_m, i32::from(a));
        }
        let id = new_id();
        self.add_rod(id, &cut, i32::from(b), [0.0; 3]);
        out.updated.push(rod);
        out.added.push(id);
        out.told.push(Event::UpdateDrillRodConstraints { rod_id: rod, position: kept, rotation: q.map(|v| v as f32) });
        self.remake_grips(vehicles, rod);
        for (att, holder) in moved {
            out.told.push(Event::ComponentDrillRodConstraint { kind: 1, rod_id: id, vehicle_id: att.vehicle, body_id: att.body, voxel: att.voxel, flip: att.flip });
            self.hold_again(vehicles, holder, (att.vehicle, att.body, att.voxel), id, att.flip);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_proto::Transform;

    /// A piece of sea floor 40 m square at y = -400 under the origin (under
    /// Bullet there is no plane under the world, as in the original).
    fn sea_floor(physics: &mut Physics) {
        let (y, h) = (-400.0, 20.0);
        physics.space.add_ground(&[[-h, y, -h], [-h, y, h], [h, y, h], [-h, y, -h], [h, y, h], [h, y, -h]]);
    }

    /// A vehicle of the stock components named, each `(definition, x, y,
    /// z)` turned as its definition is, at `at`; `None` without the game's
    /// files.
    fn vehicle(parts: &[(&str, i32, i32, i32)], at: [f64; 3], fixed: bool) -> Option<Vehicle> {
        let rom = std::env::var("SW_GAME_ROM").ok()?;
        let mut text = format!("<vehicle is_static=\"{fixed}\"><bodies><body unique_id=\"1\"><components>");
        for (d, x, y, z) in parts {
            text.push_str(&format!("<c d=\"{d}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>"));
        }
        text.push_str("</components></body></bodies></vehicle>");
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
        let logic = definition.logic.take();
        Some(Vehicle { transform: Transform { pos: at, ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(5) })
    }

    fn ids() -> impl FnMut() -> u32 {
        let mut next = 100;
        move || {
            next += 1;
            next
        }
    }

    /// A rod storage put into the world asks for its rod (107); the rod is
    /// made at the storage's two ends, everybody is told (176 kind 0), and
    /// in its next tick the storage takes it (a weld, 176 kind 1) and its
    /// output says so; the rod then stays where the storage holds it.
    #[test]
    fn a_storage_spawns_its_rod_and_holds_it() {
        let Some(storage) = vehicle(&[("oil_rig_drill_storage", 0, 0, 0)], [0.0, 20.0, 0.0], true) else { return };
        let mut vehicles = vec![storage];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let (requests, _, _) = physics.take_rod_news();
        assert_eq!(requests, [RodRequest::Storage { vehicle: 5, body: 0, voxel: [0, 0, 0] }]);
        let mut next = ids();
        let out = physics.handle_rod_request(requests[0], &mut vehicles, &mut next);
        assert_eq!(out.added, [101]);
        assert_eq!(out.everyone, [Event::ComponentDrillRodConstraint { kind: 0, rod_id: 101, vehicle_id: 5, body_id: 0, voxel: [0, 0, 0], flip: false }]);
        let start = physics.rod_transforms()[0].1;
        // Along the storage's Z, 10 m long.
        assert!((start[10].abs() - 1.0).abs() < 1e-6, "{start:?}");
        // Nothing holds it yet: its motion goes as event 129.
        assert_eq!(physics.rod_grounding(101), None);
        for tick in 1..=60 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let (_, told, _) = physics.take_rod_news();
        assert_eq!(told.len(), 1, "{told:?}");
        assert!(matches!(told[0], Event::ComponentDrillRodConstraint { kind: 1, rod_id: 101, .. }));
        let held = vehicles[0].logic.as_ref().unwrap().misc().rigs().next().unwrap().4.held;
        assert!(held);
        let now = physics.rod_transforms()[0].1;
        assert!(dist2([start[12], start[13], start[14]], [now[12], now[13], now[14]]) < 0.01, "{start:?} {now:?}");
        // Held, it is grounded on the storage's vehicle and body (event
        // 131), at its centre in the body's frame.
        let (vehicle, body, local) = physics.rod_grounding(101).unwrap();
        assert_eq!((vehicle, body), (5, 0));
        let piece = physics.piece_of(5, 0).unwrap();
        let back = point(&piece.m, local.map(f64::from));
        assert!(dist2(back, [now[12], now[13], now[14]]) < 1e-6, "{back:?} {now:?}");
    }

    /// Two rods end to end welded (105): one rod of both lengths where the
    /// two were, the second gone (79, 178); cut again (106), two rods.
    #[test]
    fn rods_weld_and_cut() {
        let mut physics = Physics::new(None, Vec::new());
        let mut a = IDENTITY;
        a[12..15].copy_from_slice(&[0.0, 50.0, 0.0]);
        let mut b = IDENTITY;
        b[12..15].copy_from_slice(&[0.0, 50.0, 10.0]);
        physics.add_rod(1, &a, 1, [0.0; 3]);
        physics.add_rod(2, &b, 1, [0.0; 3]);
        let mut next = ids();
        let out = physics.handle_rod_request(RodRequest::Weld { a: 1, b: 2, segments: [1, 1] }, &mut [], &mut next);
        assert_eq!((out.removed.clone(), out.updated.clone()), (vec![2], vec![1]));
        assert_eq!(out.everyone, [Event::RemoveDrillRodData { record_id: 2 }]);
        let rods = physics.rod_transforms();
        assert_eq!(rods.len(), 1);
        let (id, m, n) = rods[0];
        assert_eq!((id, n), (1, 2));
        assert!((m[14] - 5.0).abs() < 1e-9 && (m[13] - 50.0).abs() < 1e-9, "{m:?}");
        assert!(matches!(out.told[0], Event::UpdateDrillRodConstraints { rod_id: 1, .. }));
        // Cut into one and one, the plus end kept.
        let out = physics.handle_rod_request(RodRequest::Unweld { rod: 1, keep_plus: true, a: 1, b: 1 }, &mut [], &mut next);
        assert_eq!(out.added, [101]);
        let mut rods = physics.rod_transforms();
        rods.sort_by_key(|r| r.0);
        assert_eq!(rods.iter().map(|r| (r.0, r.2)).collect::<Vec<_>>(), [(1, 1), (101, 1)]);
        assert!((rods[0].1[14] - 10.0).abs() < 1e-9 && rods[1].1[14].abs() < 1e-9, "{rods:?}");
    }

    /// A well head on the sea floor, switched on: five rays a metre long
    /// from 3 m below it meet the floor, and it is anchored (a weld to the
    /// world, its output on, the transform kept); switched off, it lets go.
    #[test]
    fn a_well_head_anchors_on_the_ground_under_it() {
        let Some(head) = vehicle(&[("oil_rig_well_head", 0, 0, 0)], [0.0, -400.0 + 3.5, 0.0], true) else { return };
        let mut vehicles = vec![head];
        let mut physics = Physics::new(None, Vec::new());
        sea_floor(&mut physics);
        assert!(physics.add(&mut vehicles[0]));
        fn input(vehicles: &mut [Vehicle], on: bool) {
            let logic = vehicles[0].logic.as_mut().unwrap();
            let at = logic.misc().rigs().next().unwrap().1.places[0] as usize;
            logic.values_mut().0[at] = on;
        }
        fn rig(vehicles: &[Vehicle]) -> sw_core::logic::misc::Rig {
            vehicles[0].logic.as_ref().unwrap().misc().rigs().next().unwrap().4.clone()
        }
        for tick in 1..=3 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        assert!(!rig(&vehicles).anchored);
        input(&mut vehicles, true);
        physics.tick_logic(&mut vehicles, 4);
        physics.step(&mut vehicles, 4);
        let r = rig(&vehicles);
        assert!(r.anchored && r.held, "{r:?}");
        let (_, _, sounds) = physics.take_rod_news();
        assert_eq!(sounds.len(), 1);
        input(&mut vehicles, false);
        physics.tick_logic(&mut vehicles, 5);
        let r = rig(&vehicles);
        assert!(!r.anchored && !r.held && r.anchor == IDENTITY, "{r:?}");
    }

    /// A static vehicle is no ground for a well head (measured on the
    /// original, v1.15.33: `oil.md` 4), but one that lies between it and
    /// the ground is not in the rays' way.
    #[test]
    fn a_well_head_does_not_anchor_on_a_static_vehicle() {
        let slab: Vec<(&str, i32, i32, i32)> = (-6..=6).flat_map(|x| (-6..=6).map(move |z| ("01_block", x, 0, z))).collect();
        for (under, holds) in [(-420.0, false), (-400.0, true)] {
            // The slab 3.5 m under the well head, the sea floor 0.3 m or
            // 20.3 m under the slab.
            let Some(mut head) = vehicle(&[("oil_rig_well_head", 0, 0, 0)], [0.0, -396.2, 0.0], true) else { return };
            let mut slab = vehicle(&slab, [0.0, -399.7, 0.0], true).unwrap();
            slab.id = 6;
            let logic = head.logic.as_mut().unwrap();
            let at = logic.misc().rigs().next().unwrap().1.places[0] as usize;
            logic.values_mut().0[at] = true;
            let mut vehicles = vec![head, slab];
            let mut physics = Physics::new(None, Vec::new());
            let h = 20.0;
            physics.space.add_ground(&[[-h, under, -h], [-h, under, h], [h, under, h], [-h, under, -h], [h, under, h], [h, under, -h]]);
            assert!(physics.add(&mut vehicles[0]) && physics.add(&mut vehicles[1]));
            let met = physics.space.cast_ray([0.0, -399.3, 0.0], [0.0, -1.0, 0.0], 1.0, None).unwrap();
            assert!(met.body.is_some(), "the slab is the first thing under the rays: {met:?}");
            for tick in 1..=3 {
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
            }
            let rig = vehicles[0].logic.as_ref().unwrap().misc().rigs().next().unwrap().4.clone();
            assert_eq!(rig.anchored, holds, "{rig:?}");
        }
    }

    /// A drill clamp on a fixed vehicle with a rod through its point along
    /// its `connector_up`: switched on it takes the rod (a slider, 176 kind
    /// 1, its output on) and holds it against gravity; its number drives
    /// the rod along at 0.02 a tick of its place, so the rod slides; off,
    /// it lets go (176 kind 2) and the rod falls.
    #[test]
    fn a_clamp_takes_a_rod_slides_it_and_lets_go() {
        let Some(clamp) = vehicle(&[("oil_rig_drill_grabber", 0, 0, 0)], [0.0, 20.0, 0.0], true) else { return };
        let mut vehicles = vec![clamp];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let (point, along) = {
            let logic = vehicles[0].logic.as_ref().unwrap();
            let (_, part, kind, _, rig) = logic.misc().rigs().next().unwrap();
            assert_eq!(kind, GRABBER);
            let place = Place { mount: part.mount.unwrap(), piece: physics.piece_of(5, 0).unwrap() };
            (place.world(rig.magnet), place.direction(rig.up))
        };
        let mut m = IDENTITY;
        // The rod's Z along the clamp's up, its middle at the clamp's point.
        let z = along;
        let x = if z[0].abs() < 0.9 { unit([0.0, -z[2], z[1]]) } else { unit([z[2], 0.0, -z[0]]) };
        let y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
        m[0..3].copy_from_slice(&x);
        m[4..7].copy_from_slice(&y);
        m[8..11].copy_from_slice(&z);
        m[12..15].copy_from_slice(&point);
        physics.add_rod(1, &m, 1, [0.0; 3]);
        let set = |vehicles: &mut [Vehicle], on: bool, number: f32| {
            let logic = vehicles[0].logic.as_mut().unwrap();
            let places = logic.misc().rigs().next().unwrap().1.places.clone();
            let (bools, numbers, _) = logic.values_mut();
            bools[places[0] as usize] = on;
            numbers[places[4] as usize] = number;
        };
        set(&mut vehicles, true, 0.0);
        for tick in 1..=30 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let (_, told, _) = physics.take_rod_news();
        assert!(matches!(told[..], [Event::ComponentDrillRodConstraint { kind: 1, rod_id: 1, .. }]), "{told:?}");
        assert!(vehicles[0].logic.as_ref().unwrap().misc().rigs().next().unwrap().4.held);
        let held = physics.rod_transforms()[0].1;
        assert!(dist2([held[12], held[13], held[14]], point) < 0.01, "{held:?} {point:?}");
        set(&mut vehicles, true, 1.0);
        for tick in 31..=90 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let slid = physics.rod_transforms()[0].1;
        let moved = dot([0, 1, 2].map(|i| slid[12 + i] - held[12 + i]), along);
        assert!(moved.abs() > 0.3 && moved.abs() < 2.0, "{moved}");
        // Held off its middle the rod droops a little on the slider's
        // turning rows (Bullet's softness); it does not fall.
        println!("physics: a clamp's rod slid {moved:.3} m, its middle {:.3} m lower", held[13] - slid[13]);
        assert!((slid[13] - held[13]).abs() < 0.3 || along[1].abs() > 0.5, "{slid:?}");
        set(&mut vehicles, false, 0.0);
        for tick in 91..=120 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let (_, told, _) = physics.take_rod_news();
        assert!(matches!(told[..], [Event::ComponentDrillRodConstraint { kind: 2, rod_id: 1, .. }]), "{told:?}");
        // Let go, it drops onto what is under it (the clamp's own cells,
        // which it meets again).
        assert!(!vehicles[0].logic.as_ref().unwrap().misc().rigs().next().unwrap().4.held);
        let fell = physics.rod_transforms()[0].1;
        assert!(fell[13] < slid[13] - 0.05, "{fell:?}");
    }

    /// An anchored well head takes a rod standing in it; while the rod
    /// turns and the well head has slurry, it bores (`0.001 k` a tick, the
    /// slurry used up), and draws oil from the deposit at the bottom of its
    /// bore into its second volume, the deposit losing as much.
    #[test]
    fn a_well_head_bores_and_draws_oil() {
        let Some(head) = vehicle(&[("oil_rig_well_head", 0, 0, 0)], [0.0, -400.0 + 3.5, 0.0], true) else { return };
        let mut vehicles = vec![head];
        let mut physics = Physics::new(None, Vec::new());
        sea_floor(&mut physics);
        assert!(physics.add(&mut vehicles[0]));
        let (point, up, origin) = {
            let logic = vehicles[0].logic.as_ref().unwrap();
            let (_, part, kind, _, rig) = logic.misc().rigs().next().unwrap();
            assert_eq!(kind, WELL_HEAD);
            let place = Place { mount: part.mount.unwrap(), piece: physics.piece_of(5, 0).unwrap() };
            (place.world(rig.magnet), place.direction(rig.up), place.world([0.0; 3]))
        };
        assert!(up[1] > 0.99, "{up:?}");
        {
            let logic = vehicles[0].logic.as_mut().unwrap();
            let at = logic.misc().rigs().next().unwrap().1.places[0] as usize;
            logic.values_mut().0[at] = true;
            logic.misc_mut().rig_mut(0).unwrap().1.volumes[0].vol[8] = 50.0;
        }
        physics.oil.deposits.push(sw_core::oil::Deposit { position: origin, radius: 30.0, oil: 1000.0, oil_max: 1000.0 });
        // A rod standing upright, its lower end at the well head's point.
        let mut m = IDENTITY;
        m[4..7].copy_from_slice(&[0.0, 0.0, -1.0]);
        m[8..11].copy_from_slice(&[0.0, 1.0, 0.0]);
        m[12..15].copy_from_slice(&[point[0], point[1] + 4.9, point[2]]);
        physics.add_rod(1, &m, 1, [0.0; 3]);
        for tick in 1..=60 {
            if let Some(rod) = physics.rigs.rods.first().map(|r| r.body) {
                physics.space.set_spin(rod, [0.0, 3.0, 0.0]);
            }
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let rig = vehicles[0].logic.as_ref().unwrap().misc().rigs().next().unwrap().4.clone();
        assert!(rig.anchored && rig.held, "{rig:?}");
        assert!(physics.rigs.held_by(Holder { vehicle: 5, part: 0 }) == Some(1));
        println!("physics: a well head bored {:.4} m in a second, slurry {:?}, oil {}", rig.bore, &rig.volumes[0].vol[8..10], rig.volumes[1].vol[5]);
        // It bores only while the rod's end is down within 0.1 of the
        // bore, and the rod hops: thrown up at about 2.9 m/s as it meets
        // the well head, it is in the air for some 35 ticks and bores in
        // the few it is down. How many of those fall within the 60 ticks
        // follows the flight's length to the tick: 20 with every body at
        // 10 m/s2, 11 with the gravity of 400 m under the sea (10.057,
        // `flight.md` 1.2).
        assert!(rig.bore > 0.005 && rig.bore < 0.07, "{rig:?}");
        assert!((rig.volumes[0].vol[8] + rig.volumes[0].vol[9] - 50.0).abs() < 1e-3 && rig.volumes[0].vol[9] > 0.0, "{rig:?}");
        let oil = rig.volumes[1].vol[5];
        assert!(oil > 0.0 && (physics.oil.deposits[0].oil + oil - 1000.0).abs() < 1e-2, "{oil} {:?}", physics.oil.deposits);
    }

    /// A well head that is not on its vehicle's first piece lets go: its rod
    /// meets that piece again.
    #[test]
    fn a_rod_let_go_meets_the_piece_it_was_held_on() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let Some(head) = vehicle(&[("oil_rig_well_head", 0, 0, 0)], [0.0, 60.0, 0.0], true) else { return };
            let slab: Vec<(&str, i32, i32, i32)> = (-6..=6).flat_map(|x| (-6..=6).map(move |z| ("01_block", x, 0, z))).collect();
            let mut slab = vehicle(&slab, [0.0, 20.0, 0.0], true).unwrap();
            slab.id = 6;
            let mut vehicles = vec![head, slab];
            let mut physics = Physics::new(None, Vec::new());
            assert!(vehicles.iter_mut().all(|v| physics.add(v)));
            let mut m = IDENTITY;
            m[12..15].copy_from_slice(&[0.0, 21.0, 0.0]);
            physics.add_rod(1, &m, 1, [0.0; 3]);
            // The slab in the place of a second piece of the well head's
            // vehicle.
            let holder = Holder { vehicle: 5, part: 0 };
            let place = Place { mount: Mount::new([0; 3], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]), piece: physics.piece_of(6, 0).unwrap() };
            physics.attach(&mut vehicles[0], holder, WELL_HEAD, &place, (5, 1, [0; 3]), [0.0; 3], 0, false);
            assert!(physics.rigs.grips[&holder].slider.is_some());
            physics.rig_let_go(holder);
            for tick in 1..=120 {
                physics.step(&mut vehicles, tick);
            }
            let rod = physics.rod_transforms()[0].1;
            assert!(rod[13] > 20.0, "it fell through the slab: {rod:?}");
        });
    }

    /// A swivel on one vehicle at the upper end of the rod that stands in
    /// a well head on another: what the swivel's vehicle makes of the well
    /// head's volumes in its tick is the well head's (`sub_1403B6400` case
    /// 4 asks the rod only, `+96` / `+104`).
    #[test]
    fn a_swivel_works_a_well_head_on_another_vehicle() {
        let Some(head) = vehicle(&[("oil_rig_well_head", 0, 0, 0)], [0.0, 20.0, 0.0], true) else { return };
        let mut swivel = vehicle(&[("oil_rig_drill_swivel", 0, 0, 0)], [0.0, 40.0, 0.0], true).unwrap();
        swivel.id = 6;
        let mut vehicles = vec![swivel, head];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]) && physics.add(&mut vehicles[1]));
        physics.add_rod(1, &IDENTITY, 1, [0.0; 3]);
        let [on, under] = [6, 5].map(|vehicle| Holder { vehicle, part: 0 });
        physics.rigs.rods[0].holders = [Some(under), Some(on)];
        for (holder, kind) in [(on, SWIVEL), (under, WELL_HEAD)] {
            physics.rigs.grips.insert(holder, Grip { rod: Some(1), kind, ..Grip::default() });
        }
        let piece = Piece { id: physics.rigs.rods[0].body, m: IDENTITY, com: [0.0; 3] };
        let place = Place { mount: Mount::new([0; 3], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]), piece };
        physics.swivel(&mut vehicles[0], on, &place, 0);
        assert_eq!(rig_among(&mut vehicles, on).unwrap().partner, None, "none on its own vehicle");
        assert_eq!(std::mem::take(&mut physics.rigs.lent), [[on, under]]);
        // Lent for the tick, and back after it.
        rig_among(&mut vehicles, under).unwrap().volumes[1].vol[5] = 14.0;
        physics.rigs.lent = vec![[on, under]];
        physics.lend(&mut vehicles);
        let lent = rig_among(&mut vehicles, on).unwrap().lent.as_mut().unwrap();
        assert_eq!(lent[1].vol[5], 14.0);
        lent[1].vol[5] = 9.0;
        physics.take_back(&mut vehicles);
        assert_eq!(rig_among(&mut vehicles, under).unwrap().volumes[1].vol[5], 9.0);
        assert!(rig_among(&mut vehicles, on).unwrap().lent.is_none() && physics.rigs.lent.is_empty());
    }

    /// A swivel over a well head with its deposit above 97 % of the most:
    /// each tick one of oil goes and a drop is thrown down its y, by its own
    /// random numbers (v1.15.33 `sub_1403B6400`); below that none is.
    #[test]
    fn a_full_deposit_blows_out_through_the_swivel() {
        let Some(mut v) = vehicle(&[("oil_rig_drill_storage", 0, 0, 0)], [0.0, 20.0, 0.0], true) else { return };
        let mut physics = Physics::new(None, Vec::new());
        physics.add_rod(9, &IDENTITY, 1, [0.0; 3]);
        let [swivel, head] = [7, 8].map(|part| Holder { vehicle: 5, part });
        physics.rigs.rods[0].holders = [Some(swivel), Some(head)];
        physics.rigs.grips.insert(swivel, Grip { rod: Some(9), kind: SWIVEL, ..Grip::default() });
        physics.rigs.grips.insert(head, Grip { rod: Some(9), kind: WELL_HEAD, deposit: Some(0), ..Grip::default() });
        physics.oil.deposits.push(sw_core::oil::Deposit { position: [0.0; 3], radius: 30.0, oil: 1000.0, oil_max: 1000.0 });
        let mut m = IDENTITY;
        m[12..15].copy_from_slice(&[10.0, 30.0, -5.0]);
        let piece = Piece { id: physics.rigs.rods[0].body, m, com: [0.0; 3] };
        let place = Place { mount: Mount::new([0; 3], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]), piece };
        physics.swivel(&mut v, swivel, &place, 2);
        assert_eq!(physics.oil.deposits[0].oil, 999.0);
        let gushes = physics.take_gushes();
        assert_eq!(gushes.iter().map(|g| (g.vehicle, g.body, g.mouth)).collect::<Vec<_>>(), [(5, 2, u32::MAX - 7)]);
        // The first six of `rand()` from 0: 38, 7719, 21238, 2437, 8855, 11797.
        let r = [38.0f32, 7719.0, 21238.0, 2437.0, 8855.0, 11797.0].map(|v| v / 32767.0);
        let velocity = [(r[2] * 0.2 - 0.1) * 2.0, (-1.0 - r[1] * 0.5) * 2.0, (r[0] * 0.2 - 0.1) * 2.0];
        let at = [r[5], r[4], r[3]].map(|v| f64::from(v * 0.25 - 0.125));
        for k in 0..3 {
            assert!((gushes[0].velocity[k] - velocity[k]).abs() < 1e-6, "{gushes:?} {velocity:?}");
            assert!((gushes[0].at[k] - m[12 + k] - at[k]).abs() < 1e-6, "{gushes:?} {at:?}");
        }
        physics.oil.deposits[0].oil = 972.0;
        physics.swivel(&mut v, swivel, &place, 2);
        assert_eq!((physics.oil.deposits[0].oil, physics.take_gushes().len()), (972.0, 0));
    }

    #[test]
    fn a_ray_meets_a_ball_ahead_of_it_only() {
        assert!(ray_meets_ball([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.1, 0.0, 5.0], 0.125));
        assert!(!ray_meets_ball([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.2, 0.0, 5.0], 0.125));
        assert!(!ray_meets_ball([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -5.0], 0.125));
    }
}

#[cfg(test)]
impl Rigs {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        vec![
            ("Rigs.rods", self.rods.len()),
            ("Rigs.grips", self.grips.len()),
            ("Rigs.requests", self.requests.len()),
            ("Rigs.lent", self.lent.len()),
            ("Rigs.told", self.told.len()),
            ("Rigs.sounds", self.sounds.len()),
            ("Rigs.gushes", self.gushes.len()),
        ]
    }
}
