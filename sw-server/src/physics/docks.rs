//! Dock doors (class 29) holding on to each other: the world's side of
//! `sw_core::logic::moving::Dock` (`reference/notes/misc_classes.md` 3,
//! read in IDA for this, v1.15.26).
//!
//! * The scan, `sub_14045B0D0` (its dock part, after the connectors'):
//!   pass 1 - a dock that attracts and has no partner is entered with its
//!   face point (`+1400`) and a box of +-10 m; one that no longer attracts
//!   and has a partner lets go (`sub_140457270`: both bodies roused,
//!   `sub_1402EDE20`) and everyone is told with event 49. Pass 2 - for
//!   each free attracting dock, each other one whose box holds its point,
//!   attracting, free, of the same definition and on another body: within
//!   10 m (squared 100) each becomes a target of the other's pull (the
//!   other's face point, the lighter body's mass - the heavier one's when
//!   the lighter weighs 0); within 5 m (25) the other's four corners
//!   (the definition's offset plus (0,1,0), (1,0,0), (0,-1,0), (-1,0,0),
//!   0x1409AED60..) are corner targets; within 0.25 m (0.0625), when each
//!   of its four corners has one of the other's within squared 0.0125,
//!   they connect (`sub_140456F30` -> `sub_1402EE020`) and everyone is
//!   told with event 48.
//! * The pull, step C `sub_1402ED360`, host only: toward each target
//!   within 1 m, `d * magnet_force * f * w / (|d|^2 + 1)` at the face,
//!   `f = clamp(1 - y / 40000, 0, 1)` then at least 0.2; toward each
//!   corner target from each of its own four corners (offsets (0,0,1),
//!   (1,0,0), (0,0,-1), (-1,0,0), 0x1409AED70) the same times 0.15
//!   (`event_set_impulse`, which applies a force for the step). Its lists
//!   are emptied after it: what the scan of a tick records pulls in the
//!   next step; here the pulls are pushed at the scan, before that step.
//! * The connection, `sub_1402EE020`: partners both ways; a fixed
//!   constraint (`sub_1400F6A80`, the bodies passing through each other)
//!   from frame A = the component's turn at its face point to frame B =
//!   the partner's turn snapped (`M R_B`) at its face point. `M`: by the
//!   two definitions' mirror bits a half turn about `connector_axis`,
//!   `connector_up` or their cross product `c`; then by `n = (axis_a .
//!   axis_b) * sx` (world directions): below -0.7 a half turn about `c`,
//!   above 0.7 nothing, between a quarter turn about `c` (+pi/2 when
//!   `((c_a x axis_a) . axis_b) * sx <= 0`, else -pi/2), but only for two
//!   square door objects - otherwise the partners are taken back and
//!   nothing is joined (event 48 was sent all the same).
//! * Two docked doors that are both open let water and gas through from
//!   the one hull into the other (`(+752)+112`, the hulls' door records
//!   paired by 0x140342200, v1.15.33): `sw_core::logic::flooding`.
//! * Each tick of a docked one, `sub_1402ECDD0`: "Connected", and the
//!   partner's received slots from its sent ones (`pass`), and the two
//!   electric slots linked (`+464` <-> `+416`): one network, as a closed
//!   relay (`connection::Connections::docks`).
//!
//! Not ported: the dock's sound (`+600..+644`, the state machine `+608`,
//! records in `a16+888`), which reaches no client from the server.

use sw_core::logic::flooding::flood_docks;
use sw_core::logic::moving::{Dock, DockSent};
use sw_core::space::{BodyId, BondSpec, Space, Wake};
use sw_proto::Event;

use super::connection::{logic_mut, logic_of, Link};
use super::welds::Placing;
use super::{Around, Looking, Physics};
use crate::vehicle::{rotate, Vehicle};

/// The corners the scan records (0x1409AED60, 0x1409AF120, 0x1409AE800)
/// and those step C pulls from (0x1409AED70, 0, 0x1409AE810), in cells
/// from the face.
const SCAN_CORNERS: [[f32; 3]; 4] = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [-1.0, 0.0, 0.0]];
const PULL_CORNERS: [[f32; 3]; 4] = [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]];
/// The scan's distances (squared): targets, corner targets, lock; and a
/// corner's match.
const TARGET: f64 = 100.0;
const CORNER_TARGET: f64 = 25.0;
const LOCK: f64 = 0.0625;
const CORNER_MATCH: f64 = 0.0125;
/// The box each free dock is entered with, and the pull's reach.
const BOX: f64 = 10.0;
const CORNER_PULL: f32 = 0.150_000_01;

/// `R v` for a component's rotation, rows the axes, summed as
/// `sub_1402ED360` sums it.
fn turned(m: &[i32; 9], v: [f32; 3]) -> [f32; 3] {
    let r = m.map(|x| x as f32);
    [0, 1, 2].map(|i| (v[0] * r[i] + v[1] * r[3 + i]) + v[2] * r[6 + i])
}

/// A point of a dock from its body's centre of mass: `(0.25 vp - com) +
/// 0.25 R (offset + extra)`.
fn local(k: &Dock, com: [f32; 3], extra: [f32; 3]) -> [f32; 3] {
    let t = turned(&k.rotation, [0, 1, 2].map(|i| k.offset[i] + extra[i]));
    [0, 1, 2].map(|i| (k.voxel[i] as f32 * 0.25 - com[i]) + t[i] * 0.25)
}

fn world(placing: &Placing, body: u32, l: [f32; 3]) -> Option<[f64; 3]> {
    let piece = placing.piece(body)?;
    let f = placing.space.frame(piece.id)?;
    let t = rotate(f.rotation, placing.from_piece(body, l.map(f64::from)));
    Some([0, 1, 2].map(|i| f.centre[i] + t[i]))
}

/// A dock of a vehicle in the world as the scan sees it.
#[derive(Debug, Clone, Copy)]
struct Seen {
    vehicle: u32,
    door: u32,
    body: u32,
    piece: BodyId,
    /// Its rotation in the world, and the place of its document body's
    /// grid frame (for the connection).
    turn: [f32; 4],
    mass: f64,
    point: [f64; 3],
    corners: [[f64; 3]; 4],
    pulls: [[f64; 3]; 4],
    dock: Dock,
    attract: bool,
    partner: bool,
}

/// The rows of `sub_1400CA0B0`'s turn by `angle` about `axis`.
fn axis_turn(angle: f32, a: [f32; 3]) -> [f32; 9] {
    let (c, s) = (angle.cos(), angle.sin());
    let (x, y, z) = (a[0], a[1], a[2]);
    let (xc, yc, zc) = (x * (1.0 - c), y * (1.0 - c), z * (1.0 - c));
    [xc * x + c, xc * y + z * s, xc * z - y * s, yc * x - z * s, yc * y + c, yc * z + x * s, zc * x + y * s, zc * y - x * s, zc * z + c]
}

/// `sub_1400CA430(out, a, b)`: `b a`, rows.
fn product(a: &[f32; 9], b: &[f32; 9]) -> [f32; 9] {
    let mut out = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            out[3 * i + j] = (b[3 * i + 1] * a[3 + j] + b[3 * i] * a[j]) + b[3 * i + 2] * a[6 + j];
        }
    }
    out
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// `sub_1402EE020`'s snap `M` (rows), or `None` where it gives up (a
/// quarter turn between two docks of which one is not square).
fn snap(a: &Seen, b: &Seen) -> Option<[f32; 9]> {
    let (ka, kb) = (&a.dock, &b.dock);
    let (u, w) = (ka.axis, ka.up);
    let c = cross(u, w);
    let world_dir = |turn: [f32; 4], v: [f32; 3]| rotate(turn, v.map(f64::from));
    let n_a = world_dir(a.turn, turned(&ka.rotation, c));
    let u_a = world_dir(a.turn, turned(&ka.rotation, u));
    let u_b = world_dir(b.turn, turned(&kb.rotation, kb.axis));
    let k = [n_a[1] * u_a[2] - n_a[2] * u_a[1], n_a[2] * u_a[0] - n_a[0] * u_a[2], n_a[0] * u_a[1] - n_a[1] * u_a[0]];
    let dot = (u_a[1] * u_b[1] + u_a[0] * u_b[0] + u_a[2] * u_b[2]) as f32;
    let sign = |bit: u8, mirror: u8| if mirror & bit == 0 { 1 } else { -1 };
    let [sx, sy, sz] = [1u8, 2, 4].map(|bit| sign(bit, ka.mirror) * sign(bit, kb.mirror));
    let pi = std::f32::consts::PI;
    let mut m = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    // 0x1402EE5E0..0x1402EE6B7.
    let half = match (sx == -1, sy == -1, sz == -1) {
        (true, true, true) | (false, false, true) => None,
        (true, true, false) | (false, false, false) => Some(u),
        (true, false, false) | (false, true, false) => Some(w),
        (true, false, true) | (false, true, true) => Some(c),
    };
    if let Some(axis) = half {
        m = axis_turn(pi, axis);
    }
    let n = dot * sx as f32;
    if n < -0.699_999_99 {
        m = product(&m, &axis_turn(pi, c));
    } else if n <= 0.699_999_99 {
        if !(ka.square && kb.square) {
            return None;
        }
        let lean = (k[1] * u_b[1] + k[0] * u_b[0] + k[2] * u_b[2]) as f32;
        let angle = if lean * sx as f32 <= 0.0 { std::f32::consts::FRAC_PI_2 } else { -std::f32::consts::FRAC_PI_2 };
        m = product(&m, &axis_turn(angle, c));
    }
    Some(m)
}

impl Physics {
    /// The docks' part of the scan (see the module): releases, pulls and
    /// connections. Returns what everyone is to be told.
    pub(super) fn scan_docks(&mut self, vehicles: &mut [Vehicle]) -> Vec<Event> {
        let mut told = Vec::new();
        let mut seen: Vec<Seen> = Vec::new();
        let mut next = 0;
        for vehicle in vehicles.iter() {
            let Some(at) = self.body_of(next, vehicle.id) else { continue };
            next = at + 1;
            let Some(logic) = vehicle.logic.as_ref() else { continue };
            let placing = Placing { space: &self.space, body: &self.bodies[at], centres: &vehicle.definition.centres };
            for (door, d) in logic.moving().doors.iter().enumerate() {
                let Some(k) = d.dock else { continue };
                let com = vehicle.definition.centres.get(d.body as usize).copied().unwrap_or([0.0; 3]);
                let (Some(piece), Some(point)) = (placing.piece(d.body), world(&placing, d.body, local(&k, com, [0.0; 3]))) else { continue };
                let Some(f) = self.space.frame(piece.id) else { continue };
                let corner = |extra: [f32; 3]| world(&placing, d.body, local(&k, com, extra)).unwrap_or(point);
                seen.push(Seen {
                    vehicle: vehicle.id,
                    door: door as u32,
                    body: d.body,
                    piece: piece.id,
                    turn: f.rotation,
                    mass: piece.mass,
                    point,
                    corners: SCAN_CORNERS.map(corner),
                    pulls: PULL_CORNERS.map(corner),
                    dock: k,
                    attract: k.is_attract,
                    partner: k.partner,
                });
            }
        }
        if seen.is_empty() {
            return told;
        }
        // Pass 1: a dock that no longer attracts lets go.
        let mut free = Vec::new();
        for (i, s) in seen.iter().enumerate() {
            if s.attract && !s.partner {
                free.push(i);
            } else if !s.attract && s.partner {
                if self.release_dock((s.vehicle, s.door), vehicles) {
                    told.push(Event::DestroyConnection { vehicle_id: s.vehicle, voxel: s.dock.voxel });
                }
            }
        }
        // Pass 2.
        let mut targets: Vec<Vec<([f64; 3], f64)>> = vec![Vec::new(); seen.len()];
        let mut corner_targets: Vec<Vec<([f64; 3], f64)>> = vec![Vec::new(); seen.len()];
        let mut partnered: Vec<bool> = seen.iter().map(|s| s.partner).collect();
        for &i in &free {
            if partnered[i] {
                // Taken in this pass: `+768` is set (0x14045D9C9).
                continue;
            }
            for &j in &free {
                let (a, b) = (&seen[i], &seen[j]);
                if i == j || partnered[j] || a.dock.definition != b.dock.definition || (a.vehicle == b.vehicle && a.body == b.body) {
                    continue;
                }
                if (0..3).any(|k| (a.point[k] - b.point[k]).abs() > BOX) {
                    continue;
                }
                let d2 = (b.point[1] - a.point[1]).powi(2) + (b.point[0] - a.point[0]).powi(2) + (b.point[2] - a.point[2]).powi(2);
                let lighter = {
                    let (ma, mb) = (a.mass as f32, b.mass as f32);
                    let m = ma.min(mb);
                    f64::from(if m == 0.0 { ma.max(mb) } else { m })
                };
                if d2 < TARGET {
                    targets[i].push((b.point, lighter));
                    targets[j].push((a.point, lighter));
                }
                if d2 < CORNER_TARGET {
                    for k in 0..4 {
                        corner_targets[i].push((b.corners[k], lighter));
                        corner_targets[j].push((a.corners[k], lighter));
                    }
                    let matched = a.corners.iter().all(|ca| b.corners.iter().any(|cb| (0..3).map(|k| (cb[k] - ca[k]).powi(2)).sum::<f64>() < CORNER_MATCH));
                    if d2 < LOCK && matched {
                        if self.connect_docks(a, b, vehicles) {
                            partnered[i] = true;
                            partnered[j] = true;
                        }
                        told.push(Event::CreateConnection { vehicle_a: a.vehicle, voxel_a: a.dock.voxel, vehicle_b: b.vehicle, voxel_b: b.dock.voxel });
                    }
                }
            }
        }
        // Step C's pulls (host).
        for (i, s) in seen.iter().enumerate() {
            if targets[i].is_empty() && corner_targets[i].is_empty() {
                continue;
            }
            pull(&mut self.space, s, &targets[i], &corner_targets[i]);
        }
        told
    }

    /// `sub_1402EE020` and the link: whether they were joined.
    fn connect_docks(&mut self, a: &Seen, b: &Seen, vehicles: &mut [Vehicle]) -> bool {
        let Some(m) = snap(a, b) else { return false };
        let centres = |vehicle: u32, body: u32| vehicles.iter().find(|v| v.id == vehicle).and_then(|v| v.definition.centres.get(body as usize).copied()).unwrap_or([0.0; 3]);
        let piece_centre = |id: BodyId| self.bodies.iter().flat_map(|b| &b.pieces).find(|p| p.id == id).map(|p| p.centre).unwrap_or([0.0; 3]);
        // Each face point from its piece's centre of mass.
        let origin = |s: &Seen| {
            let com = centres(s.vehicle, s.body);
            let l = local(&s.dock, com, [0.0; 3]);
            let pc = piece_centre(s.piece);
            [0, 1, 2].map(|i| f64::from(l[i]) + f64::from(com[i]) - pc[i])
        };
        let rows = |r: [f32; 9]| [[r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]].map(|v| v.map(f64::from));
        let frame_b = product(&b.dock.rotation.map(|v| v as f32), &m);
        let joint = if a.piece == b.piece {
            None
        } else {
            let spec = BondSpec::Frames { origins: [origin(a), origin(b)], rows: [rows(a.dock.rotation.map(|v| v as f32)), rows(frame_b)] };
            self.space.add_bond(a.piece, b.piece, &spec)
        };
        for (s, partner) in [(a, true), (b, true)] {
            if let Some(logic) = logic_mut(vehicles, s.vehicle) {
                logic.set_dock_partner(s.door, partner);
            }
        }
        let electric = self.connections.dock_electric(vehicles, (a.vehicle, a.door), (b.vehicle, b.door));
        self.connections.add_dock(Link::dock((a.vehicle, a.door), (b.vehicle, b.door), joint, electric));
        true
    }

    /// `sub_140457270` / `sub_1402EDE20` for a dock with a partner: both
    /// bodies roused, what each received and "Connected" cleared, the
    /// constraint and the electric link gone. Whether it had one.
    fn release_dock(&mut self, end: (u32, u32), vehicles: &mut [Vehicle]) -> bool {
        let Some(link) = self.connections.take_dock(end) else { return false };
        super::connection::Connections::dock_unlink(vehicles, link.a, link.b);
        if let Some(joint) = link.joint {
            self.space.remove_joint(joint);
        }
        for end in [link.a, link.b] {
            if let Some(logic) = logic_mut(vehicles, end.0) {
                logic.dock_receive(end.1, None);
                logic.set_dock_partner(end.1, false);
            }
        }
        true
    }

    /// Each docked dock is given what its partner sends
    /// (`sub_1402ECDD0`, 0x1402ED284..0x1402ED30B: during the sender's
    /// tick; here before the ticks, from the slots as the last tick left
    /// them, as for the connectors).
    pub(super) fn pass_docks(&mut self, vehicles: &mut [Vehicle]) {
        for (vehicle, door) in self.connections.take_dock_orphans() {
            if let Some(logic) = logic_mut(vehicles, vehicle) {
                logic.dock_receive(door, None);
                logic.set_dock_partner(door, false);
            }
        }
        for link in self.connections.docks() {
            let sends = |end: (u32, u32)| -> Option<DockSent> { logic_of(vehicles, end.0)?.dock_sends(end.1) };
            let (from_a, from_b) = (sends(link.a), sends(link.b));
            if let (Some(logic), Some(sent)) = (logic_mut(vehicles, link.b.0), from_a) {
                logic.dock_receive(link.b.1, Some(&sent));
            }
            if let (Some(logic), Some(sent)) = (logic_mut(vehicles, link.a.0), from_b) {
                logic.dock_receive(link.a.1, Some(&sent));
            }
            self.flood_docked(vehicles, link.a, link.b);
        }
    }

    /// The water and gas through two docked doors, when both are open.
    fn flood_docked(&mut self, vehicles: &mut [Vehicle], a: (u32, u32), b: (u32, u32)) {
        let open = |end: (u32, u32)| logic_of(vehicles, end.0).and_then(|logic| logic.moving().doors.get(end.1 as usize)).is_some_and(|door| door.open_to_water());
        if !open(a) || !open(b) {
            return;
        }
        let (Some(frames_a), Some(frames_b)) = (self.frames_of(a.0), self.frames_of(b.0)) else { return };
        let place = |id: u32| vehicles.iter().position(|v| v.id == id);
        let (Some(i), Some(j)) = (place(a.0), place(b.0)) else { return };
        let looking = Looking { space: &self.space, board: &self.board, own: &[], piece_of: &[], vehicle: a.0, wind_seen: Default::default(), out: Default::default() };
        let around = Around { space: &self.space, own: &[], bodies: &self.bodies, rigid: &self.rigid, places: &self.places, parts: &self.part_bodies, looking };
        if i == j {
            if let Some(logic) = vehicles[i].logic.as_mut() {
                flood_docks((logic, a.1, &frames_a), (None, b.1, &frames_b), &around);
            }
            self.board.take_in(around.looking.out);
            return;
        }
        let (low, high) = vehicles.split_at_mut(i.max(j));
        let (one, two) = (&mut low[i.min(j)], &mut high[0]);
        let (one, two) = if i < j { (one, two) } else { (two, one) };
        if let (Some(one), Some(two)) = (one.logic.as_mut(), two.logic.as_mut()) {
            flood_docks((one, a.1, &frames_a), (Some(two), b.1, &frames_b), &around);
        }
        self.board.take_in(around.looking.out);
    }
}

/// Step C (`sub_1402ED360`) of one dock.
fn pull(space: &mut Space, s: &Seen, targets: &[([f64; 3], f64)], corners: &[([f64; 3], f64)]) {
    let w = s.point;
    let mut f = (1.0 - (w[1] / 40000.0) as f32).clamp(0.0, 1.0);
    if f <= 0.2 {
        f = 0.2;
    }
    let force = s.dock.magnet_force;
    let mut push = |from: [f64; 3], to: [f64; 3], weight: f64, share: f32| {
        let d = [0, 1, 2].map(|i| (to[i] - from[i]) as f32);
        let r2 = (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2];
        if r2 < 1.0 {
            let scale = |c: f32| (c * force * f * weight as f32 * share) / (r2 + 1.0);
            let v = d.map(scale);
            if v.iter().any(|c| *c != 0.0) {
                space.push(s.piece, v.map(f64::from), from, Wake::Always);
            }
        }
    };
    for (p, weight) in targets {
        push(w, *p, *weight, 1.0);
    }
    for (p, weight) in corners {
        for c in s.pulls {
            push(c, *p, *weight, CORNER_PULL);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_proto::Transform;

    fn rom() -> Option<std::path::PathBuf> {
        match std::env::var("SW_GAME_ROM") {
            Ok(rom) => Some(rom.into()),
            Err(_) => {
                eprintln!("SW_GAME_ROM is not set: nothing checked");
                None
            }
        }
    }

    fn vehicle(text: &str, rom: &std::path::Path, pos: [f64; 3], id: u32) -> Vehicle {
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let mut definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
        assert!(definition.hull.is_some(), "not weighed: {:?}", definition.unweighed);
        let logic = definition.logic.take();
        Vehicle { transform: Transform { pos, ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(id) }
    }

    fn seen(dock: Dock, turn: [f32; 4], piece: BodyId) -> Seen {
        Seen { vehicle: 1, door: 0, body: 0, piece, turn, mass: 1.0, point: [0.0; 3], corners: [[0.0; 3]; 4], pulls: [[0.0; 3]; 4], dock, attract: true, partner: false }
    }

    #[test]
    fn the_snap_of_two_unmirrored_docks_face_to_face_is_a_half_turn_about_the_axis_then_about_its_cross() {
        let mut space = Space::new();
        let piece = space.add_anchor([0.0; 3]);
        let dock = Dock { axis: [0.0, 1.0, 0.0], up: [1.0, 0.0, 0.0], rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1], square: true, ..Dock::default() };
        // The second turned half round about x: its axis against the
        // first's (n = -1): `R(c, pi) R(u, pi)`, c = u x w = -z.
        let half_x = [1.0, 0.0, 0.0, 0.0];
        let m = snap(&seen(dock, [0.0, 0.0, 0.0, 1.0], piece), &seen(dock, half_x, piece)).unwrap();
        let expect = product(&axis_turn(std::f32::consts::PI, [0.0, 1.0, 0.0]), &axis_turn(std::f32::consts::PI, [0.0, 0.0, -1.0]));
        assert_eq!(m, expect);
        // Turned a quarter: square docks join, others do not.
        let quarter = [std::f32::consts::FRAC_1_SQRT_2, 0.0, 0.0, std::f32::consts::FRAC_1_SQRT_2];
        assert!(snap(&seen(dock, [0.0, 0.0, 0.0, 1.0], piece), &seen(dock, quarter, piece)).is_some());
        let oblong = Dock { square: false, ..dock };
        assert!(snap(&seen(oblong, [0.0, 0.0, 0.0, 1.0], piece), &seen(dock, quarter, piece)).is_none());
    }

    fn connections(events: Vec<Event>) -> Vec<Event> {
        events.into_iter().filter(|e| matches!(e, Event::CreateConnection { .. } | Event::DestroyConnection { .. })).collect()
    }

    /// Two fixed vehicles, each a small dock door, built face to face:
    /// with their "Magnet Toggle" on the first scan docks them (event 48),
    /// "Connected" says so, what one sends the other receives; one's
    /// toggle off lets go (event 49) and clears what each received.
    #[test]
    fn two_docks_face_to_face_dock_pass_their_values_and_let_go() {
        let Some(rom) = rom() else { return };
        let a = "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>\
                 <c d=\"door_dock_small\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body></bodies></vehicle>";
        let b = "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>\
                 <c d=\"door_dock_small\"><o r=\"-1,0,0,0,1,0,0,0,-1\"><vp z=\"1\"/></o></c></components></body></bodies></vehicle>";
        let mut vehicles = vec![vehicle(a, &rom, [0.0, 20.0, 0.0], 5), vehicle(b, &rom, [0.0, 20.0, 0.0], 6)];
        let mut physics = Physics::new(None, Vec::new());
        for v in vehicles.iter_mut() {
            v.logic.as_mut().unwrap().set_infinite_batteries(true);
            assert!(physics.add(v));
        }
        let dock = |v: &Vehicle| v.logic.as_ref().unwrap().moving().doors[0].dock.unwrap();
        for v in vehicles.iter_mut() {
            let k = dock(v);
            let id = v.id as f32;
            let logic = v.logic.as_mut().unwrap();
            logic.values_mut().0[k.attract as usize] = true;
            logic.values_mut().0[k.bool_in as usize] = true;
            logic.values_mut().1[k.number_in as usize] = id;
        }
        let mut events = Vec::new();
        for tick in 1..=5u32 {
            physics.tick_logic(&mut vehicles, tick);
            events.extend(connections(physics.step(&mut vehicles, tick)));
        }
        assert_eq!(events, [Event::CreateConnection { vehicle_a: 5, voxel_a: [0, 0, 0], vehicle_b: 6, voxel_b: [0, 0, 1] }]);
        for v in &vehicles {
            let (k, logic) = (dock(v), v.logic.as_ref().unwrap());
            assert!(k.partner && logic.on_off(k.connected) && logic.on_off(k.bool_out), "{k:?}");
            assert_eq!(logic.values().1[k.number_out as usize], if v.id == 5 { 6.0 } else { 5.0 });
        }
        assert_eq!(physics.connection_events(&vehicles, 6).len(), 1);
        let k = dock(&vehicles[0]);
        vehicles[0].logic.as_mut().unwrap().values_mut().0[k.attract as usize] = false;
        events.clear();
        for tick in 6..=8u32 {
            physics.tick_logic(&mut vehicles, tick);
            events.extend(connections(physics.step(&mut vehicles, tick)));
        }
        assert_eq!(events, [Event::DestroyConnection { vehicle_id: 5, voxel: [0, 0, 0] }]);
        for v in &vehicles {
            let (k, logic) = (dock(v), v.logic.as_ref().unwrap());
            assert!(!k.partner && !logic.on_off(k.connected) && !logic.on_off(k.bool_out), "{k:?}");
        }
    }
}
