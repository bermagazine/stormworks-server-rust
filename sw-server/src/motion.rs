//! Where the vehicles' bodies are, as the original tells its players since
//! v1.15.28: message 18, one a tick for a player at most, with every vehicle
//! that is due for him ([`sw_proto::motion`]; the sender `sub_14061B0B0` of
//! v1.15.33, called at the end of the world's tick). Up to v1.15.27 it was
//! event 129, a vehicle each.
//!
//! Every loaded vehicle keeps, for each player, the tick it was last told
//! to him and whether it was at rest then ([`Records`]). Each tick:
//!
//! * a vehicle is **at rest** (`sub_14061A570`) when none of its bodies is
//!   faster than the square root of 1e-5 m/s or rad/s, and its reference
//!   body has not moved by more than 5 cm since it last was not: the way of
//!   its centre, and of each axis' end at the furthest corner of its box;
//! * the vehicles not at rest make **groups**: those whose boxes, grown by
//!   0.3 m, touch are told together, so that a lorry and what it carries
//!   are never drawn from different ticks;
//! * a group is due for a player when one of its vehicles was never told to
//!   him, or [`interval`] ticks after its first vehicle was last told: 5
//!   ticks up to 100 m from its box (the furthest of the three axes), one
//!   more for every 10 m beyond, at most 720;
//! * a vehicle at rest is told by the same distance once, and from then on
//!   only every `0x4000 + (id & 0x3FF)` ticks (four and a half minutes).
//!
//! Unlike event 129, a vehicle that is not at rest is told whenever it is
//! due, however little it moved, and wheels are not told at all.

use sw_proto::motion::{VehicleMotion, STREAM_ROOM};
use sw_proto::world::BodyMotion;
use sw_proto::TransformStream;

/// A 4x4 transform as the game lays it out: rows 0-2 the images of the
/// axes, row 3 the position (`vehicle::matrix`).
pub type Matrix = [f64; 16];

const IDENTITY: Matrix = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// The longest interval of a vehicle that moves, in ticks (0x2D0).
pub const LONGEST: u32 = 720;
/// The shortest, within 100 m.
pub const SHORTEST: u32 = 5;
/// How long a vehicle at rest that was told so stays untold, at least.
const RESTING: u32 = 0x4000;
/// A body as fast as this (squared, m/s and rad/s) is not at rest.
const REST_SPEED_SQUARED: f32 = 1e-5;
/// A vehicle whose reference body moved further than this is not at rest.
const REST_DISTANCE: f64 = 0.05;
/// How much the boxes of vehicles are grown before they are grouped.
const GROUP_MARGIN: f64 = 0.3;

/// Not the original's (`--live-video`): every vehicle that moves is told to
/// every player as if it were near: every 5 ticks, without the distance
/// rule. The original tells a vehicle by its distance, so a drone whose
/// camera a player watches from 2 km is drawn from a pose up to 200 ticks
/// old and its picture lags. Vehicles at rest are still not told. No
/// mechanic changes; off, the output is the original's.
pub static LIVE_VIDEO: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// What a vehicle keeps of whom it was told to.
#[derive(Debug, Clone, PartialEq)]
pub struct Records {
    peers: Vec<Record>,
    /// Whether it is at rest (`+176`).
    resting: bool,
    /// Where its reference body was when it last was not (`+184`).
    stood: Matrix,
}

/// One player's record of a vehicle (24 bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Record {
    peer: u16,
    /// The tick it was last told in.
    last: Option<u32>,
    /// It was at rest then.
    resting: bool,
}

impl Default for Records {
    fn default() -> Records {
        Records { peers: Vec::new(), resting: false, stood: IDENTITY }
    }
}

impl Records {
    /// Drops one player's record (`sub_1404A98E0`, from request 41
    /// `get_vehicle_state`): the next pass tells him the vehicle again.
    pub fn forget(&mut self, peer: u16) {
        if let Some(at) = self.peers.iter().position(|r| r.peer == peer) {
            self.peers.remove(at);
        }
    }

    /// The player's record, a new one when there is none (`sub_1404A9810`).
    fn of(&mut self, peer: u16) -> &mut Record {
        let at = self.peers.iter().position(|r| r.peer == peer).unwrap_or_else(|| {
            self.peers.push(Record { peer, last: None, resting: false });
            self.peers.len() - 1
        });
        &mut self.peers[at]
    }

    /// Whether the vehicle is at rest now (`sub_14061A570`).
    fn settle(&mut self, poses: &Poses) {
        let Some(body) = poses.bodies.get(poses.reference_index()) else { return };
        let now = matrix_of(body.at, body.rotation);
        let long = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let moved = |row: usize| long([0, 1, 2].map(|k| now[4 * row + k] - self.stood[4 * row + k]));
        let reach = long(body.low.map(f64::from)).max(long(body.high.map(f64::from)));
        if poses.fast || moved(3) + (moved(0) + moved(1) + moved(2)) * reach > REST_DISTANCE {
            self.resting = false;
            self.stood = now;
        } else {
            self.resting = true;
        }
    }
}

/// One body of a vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    /// Its centre of mass in the world and how it is turned (the body's
    /// Bullet transform).
    pub at: [f64; 3],
    pub rotation: [f32; 4],
    /// The box around it in its own frame, from its centre of mass.
    pub low: [f32; 3],
    pub high: [f32; 3],
}

/// Where a vehicle's bodies and parts are now.
#[derive(Debug, Clone, PartialEq)]
pub struct Poses {
    pub bodies: Vec<Body>,
    /// Each ray-cast wheel's place in the world; `None` where it is not
    /// known. Players are not told of them; the comparisons with recordings
    /// of the older original are ([`Poses::motions`]).
    pub parts: Vec<Option<([f64; 3], [f32; 4])>>,
    /// The reference body (`unique_id == L+660`, the heaviest).
    pub reference: Option<usize>,
    /// A body moves or turns faster than one at rest may
    /// ([`Poses::is_fast`]).
    pub fast: bool,
}

impl Poses {
    /// The body the others are told from: the first when the vehicle has no
    /// reference body (a static vehicle of one body).
    pub fn reference_index(&self) -> usize {
        self.reference.filter(|r| *r < self.bodies.len()).unwrap_or(0)
    }

    /// Whether a body of these speeds is not at rest.
    pub fn is_fast(velocity: [f64; 3], spin: [f64; 3]) -> bool {
        let square = |v: [f64; 3]| v.iter().map(|v| (*v as f32) * (*v as f32)).sum::<f32>();
        square(velocity) >= REST_SPEED_SQUARED || square(spin) >= REST_SPEED_SQUARED
    }

    /// The box around all its bodies in the world (`sub_14061A450`).
    fn bounds(&self) -> Bounds {
        let mut all: Option<Bounds> = None;
        for body in &self.bodies {
            let m = matrix_of(body.at, body.rotation);
            let middle = [0, 1, 2].map(|k| f64::from(body.low[k] + body.high[k]) * 0.5);
            let half = [0, 1, 2].map(|k| f64::from(body.high[k] - body.low[k]) * 0.5);
            let centre = [0, 1, 2].map(|c| m[12 + c] + (0..3).map(|r| middle[r] * m[4 * r + c]).sum::<f64>());
            let reach = [0, 1, 2].map(|c| (0..3).map(|r| half[r] * m[4 * r + c].abs()).sum::<f64>());
            let one = Bounds { low: [0, 1, 2].map(|k| centre[k] - reach[k]), high: [0, 1, 2].map(|k| centre[k] + reach[k]) };
            all = Some(all.map_or(one, |a| a.with(&one)));
        }
        all.unwrap_or(Bounds { low: [0.0; 3], high: [0.0; 3] })
    }

    /// The vehicle as the message has it (`sub_14061ACE0`); `None` for one
    /// without bodies.
    pub fn told(&self, vehicle_id: u32) -> Option<VehicleMotion> {
        let r = self.reference_index();
        let base = self.bodies.get(r)?;
        let world = matrix_of(base.at, base.rotation);
        let back = inverse(&world);
        let others = self.bodies.iter().enumerate().filter(|(b, _)| *b != r).map(|(_, body)| {
            let m = product(&matrix_of(body.at, body.rotation), &back);
            (quaternion(&m), [m[12] as f32, m[13] as f32, m[14] as f32])
        });
        Some(VehicleMotion {
            vehicle_id,
            interval: 0,
            resting: false,
            reference: r as u16,
            place: (quaternion(&world), base.at),
            others: others.collect(),
        })
    }

    /// Where the bodies of a recorded vehicle are, by what the original told
    /// of it. Their boxes are not known.
    pub fn from_told(told: &VehicleMotion) -> Poses {
        let body = |at: [f64; 3], rotation: [f32; 4]| Body { at, rotation, low: [0.0; 3], high: [0.0; 3] };
        let (rotation, at) = told.place;
        let world = matrix_of(at, rotation);
        let mut bodies: Vec<Body> = told
            .others
            .iter()
            .map(|&(rotation, at)| {
                let m = product(&matrix_of(at.map(f64::from), rotation), &world);
                body([m[12], m[13], m[14]], quaternion(&m))
            })
            .collect();
        let reference = usize::from(told.reference).min(bodies.len());
        bodies.insert(reference, body(at, rotation));
        Poses { bodies, parts: Vec::new(), reference: Some(reference), fast: false }
    }

    /// Every body and part as somebody told of the vehicle for the first
    /// time is told it: the reference body in the world (kind 1),
    /// everything else in its frame (kind 2), in world coordinates when
    /// there is no reference; a part whose place is not known as
    /// unchanged.
    pub fn motions(&self) -> Vec<BodyMotion> {
        use crate::vehicle::{multiply, rotate};
        let base = self.reference.and_then(|r| self.bodies.get(r)).map(|body| (body.at, body.rotation));
        let relative = |at: [f64; 3], rotation: [f32; 4]| match base {
            Some((from, turn)) => {
                let back = [-turn[0], -turn[1], -turn[2], turn[3]];
                let local = rotate(back, [0, 1, 2].map(|i| at[i] - from[i]));
                BodyMotion::Relative { rotation: multiply(back, rotation), position: local.map(|v| v as f32) }
            }
            None => BodyMotion::Relative { rotation, position: at.map(|v| v as f32) },
        };
        let bodies = self.bodies.iter().enumerate().map(|(b, &Body { at, rotation, .. })| {
            if self.reference == Some(b) {
                BodyMotion::Absolute { rotation, position: at }
            } else {
                relative(at, rotation)
            }
        });
        let parts = self.parts.iter().map(|part| part.map_or(BodyMotion::Unchanged { kind: 0 }, |(at, rotation)| relative(at, rotation)));
        bodies.chain(parts).collect()
    }
}

/// The matrix of a place and a rotation (x, y, z, w).
pub fn matrix_of(at: [f64; 3], rotation: [f32; 4]) -> Matrix {
    crate::vehicle::matrix(&sw_proto::Transform { pos: at, rot: rotation })
}

/// `a * b` with the game's row vectors (`sub_1400CD240(out, b, a)`): first
/// `a`, then `b`.
fn product(a: &Matrix, b: &Matrix) -> Matrix {
    std::array::from_fn(|i| {
        let (r, c) = (i / 4, i % 4);
        a[4 * r] * b[c] + a[4 * r + 1] * b[4 + c] + a[4 * r + 2] * b[8 + c] + a[4 * r + 3] * b[12 + c]
    })
}

/// The inverse of a transform (`sub_1400CBE20`, a general 4x4 inverse; for
/// the rigid transforms it is given, the transposed rotation and the
/// position taken back through it).
fn inverse(m: &Matrix) -> Matrix {
    let mut out = IDENTITY;
    for r in 0..3 {
        for c in 0..3 {
            out[4 * r + c] = m[4 * c + r];
        }
    }
    for c in 0..3 {
        out[12 + c] = -(m[12] * out[c] + m[13] * out[4 + c] + m[14] * out[8 + c]);
    }
    out
}

/// The rotation of a matrix as the original reads it (`sub_140708B30`):
/// the largest of the trace and the three diagonal differences decides.
fn quaternion(m: &Matrix) -> [f32; 4] {
    let (m00, m11, m22) = (m[0], m[5], m[10]);
    let trace = m11 + m00 + m22;
    let dx = m00 - m11 - m22;
    let dy = m11 - m00 - m22;
    let dz = m22 - m00 - m11;
    let (mut best, mut which) = (trace, 0);
    if dx > best {
        (best, which) = (dx, 1);
    }
    if dy > best {
        (best, which) = (dy, 2);
    }
    if dz > best {
        (best, which) = (dz, 3);
    }
    let s = (best + 1.0).sqrt() * 0.5;
    let k = 0.25 / s;
    let q = match which {
        0 => [(m[6] - m[9]) * k, (m[8] - m[2]) * k, (m[1] - m[4]) * k, s],
        1 => [s, (m[4] + m[1]) * k, (m[8] + m[2]) * k, (m[6] - m[9]) * k],
        2 => [(m[4] + m[1]) * k, s, (m[9] + m[6]) * k, (m[8] - m[2]) * k],
        _ => [(m[8] + m[2]) * k, (m[9] + m[6]) * k, s, (m[1] - m[4]) * k],
    };
    q.map(|v| v as f32)
}

/// A box in the world.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Bounds {
    low: [f64; 3],
    high: [f64; 3],
}

impl Bounds {
    fn with(&self, o: &Bounds) -> Bounds {
        Bounds { low: [0, 1, 2].map(|k| self.low[k].min(o.low[k])), high: [0, 1, 2].map(|k| self.high[k].max(o.high[k])) }
    }

    fn grown(&self, by: f64) -> Bounds {
        Bounds { low: self.low.map(|v| v - by), high: self.high.map(|v| v + by) }
    }

    fn touches(&self, o: &Bounds) -> bool {
        (0..3).all(|k| self.low[k] <= o.high[k] && o.low[k] <= self.high[k])
    }

    /// How far outside the box a place is: the furthest of the three axes.
    fn away(&self, from: [f64; 3]) -> f64 {
        (0..3).fold(0.0f64, |d, k| d.max(self.low[k] - from[k]).max(from[k] - self.high[k]))
    }
}

/// The ticks until something `away` metres off is due again.
pub fn interval(away: f64) -> u32 {
    let beyond = (0.0f64.max(away - 100.0) / 10.0) as u32;
    beyond.saturating_add(SHORTEST).min(LONGEST)
}

/// One vehicle of a [`tell`] pass.
pub struct Candidate<'a> {
    pub vehicle_id: u32,
    pub poses: &'a Poses,
    pub records: &'a mut Records,
}

/// Which group each vehicle is in (`None` at rest), and the groups' boxes.
/// A vehicle joins the first group its box touches, and every later one
/// its grown box touches becomes part of that.
fn groups(moving: &[Option<Bounds>]) -> (Vec<Option<usize>>, Vec<Bounds>) {
    let mut of: Vec<Option<usize>> = vec![None; moving.len()];
    let mut boxes: Vec<(Bounds, bool)> = Vec::new();
    for (v, bounds) in moving.iter().enumerate() {
        let Some(bounds) = bounds else { continue };
        let mut mine = *bounds;
        let mut into = None;
        for g in 0..boxes.len() {
            let (other, live) = boxes[g];
            if !live || !other.touches(&mine) {
                continue;
            }
            let target = match into {
                None => g,
                Some(target) => {
                    for o in of.iter_mut().filter(|o| **o == Some(g)) {
                        *o = Some(target);
                    }
                    boxes[g].1 = false;
                    target
                }
            };
            mine = boxes[target].0.with(&other).with(&mine);
            boxes[target].0 = mine;
            into = Some(target);
        }
        of[v] = Some(into.unwrap_or_else(|| {
            boxes.push((mine, true));
            boxes.len() - 1
        }));
    }
    (of, boxes.into_iter().map(|(b, _)| b).collect())
}

/// One pass over the loaded vehicles, in list order, for the players in the
/// game (number and place): what each is told this tick, `None` for one
/// who is told nothing. The records are brought up to date. `live`:
/// [`LIVE_VIDEO`].
pub fn tell(vehicles: &mut [Candidate], players: &[(u16, [f64; 3])], tick: u32, live: bool) -> Vec<Option<TransformStream>> {
    for v in vehicles.iter_mut() {
        v.records.settle(v.poses);
        v.records.peers.retain(|r| players.iter().any(|(peer, _)| *peer == r.peer));
    }
    if players.is_empty() || vehicles.is_empty() {
        return vec![None; players.len()];
    }
    let bounds: Vec<Bounds> = vehicles.iter().map(|v| v.poses.bounds()).collect();
    let moving: Vec<Option<Bounds>> = vehicles.iter().zip(&bounds).map(|(v, b)| (!v.records.resting).then(|| b.grown(GROUP_MARGIN))).collect();
    let (group_of, boxes) = groups(&moving);
    // Each vehicle's own part is the same for every player.
    let mut worked: Vec<Option<VehicleMotion>> = vec![None; vehicles.len()];
    players
        .iter()
        .map(|&(peer, view)| {
            let every = |away: f64| if live { SHORTEST } else { interval(away) };
            // Which groups are due.
            let mut due: Vec<Option<(u32, bool)>> = vec![None; boxes.len()];
            for (v, g) in vehicles.iter_mut().zip(&group_of) {
                let Some(g) = *g else { continue };
                let last = v.records.of(peer).last;
                let (_, is) = due[g].get_or_insert_with(|| {
                    let every = every(boxes[g].away(view));
                    (every, last.map_or(true, |last| tick.wrapping_sub(last) >= every))
                });
                *is |= last.is_none();
            }
            let mut told = Vec::new();
            let mut room = STREAM_ROOM - 4;
            for (at, v) in vehicles.iter_mut().enumerate() {
                let bodies = v.poses.bodies.len();
                if bodies == 0 || room < VehicleMotion::room(bodies) {
                    continue;
                }
                let resting = v.records.resting;
                let record = v.records.of(peer);
                let (interval, again) = match group_of[at].and_then(|g| due[g]) {
                    Some((every, true)) => (every, false),
                    Some((_, false)) => continue,
                    None => {
                        let every = if record.resting { (v.vehicle_id & 0x3FF) + RESTING } else { every(bounds[at].away(view)) };
                        if record.last.is_some_and(|last| tick.wrapping_sub(last) < every) {
                            continue;
                        }
                        (every, record.last.is_some())
                    }
                };
                if worked[at].is_none() {
                    worked[at] = v.poses.told(v.vehicle_id);
                }
                let Some(motion) = &worked[at] else { continue };
                record.last = Some(tick);
                record.resting = resting;
                // A vehicle's head is 52 bytes, a body more 28.
                room -= 52 + 28 * (bodies - 1);
                told.push(VehicleMotion { interval: interval.min(0xFFFF) as u16, resting: again, ..motion.clone() });
            }
            (!told.is_empty()).then_some(TransformStream { tick, vehicles: told })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const LEVEL: [f32; 4] = [0.0, 0.0, 0.0, 1.0];

    fn body(at: [f64; 3]) -> Body {
        Body { at, rotation: LEVEL, low: [-1.0; 3], high: [1.0; 3] }
    }

    fn one(at: [f64; 3], fast: bool) -> Poses {
        Poses { bodies: vec![body(at)], parts: Vec::new(), reference: Some(0), fast }
    }

    /// One pass: (vehicle, interval, resting) told to each player.
    fn pass(vehicles: &mut [(u32, Poses, Records)], players: &[(u16, [f64; 3])], tick: u32, live: bool) -> Vec<Vec<(u32, u16, bool)>> {
        let mut candidates: Vec<Candidate> =
            vehicles.iter_mut().map(|(id, poses, records)| Candidate { vehicle_id: *id, poses, records }).collect();
        tell(&mut candidates, players, tick, live)
            .into_iter()
            .map(|s| s.map_or(Vec::new(), |s| s.vehicles.iter().map(|v| (v.vehicle_id, v.interval, v.resting)).collect()))
            .collect()
    }

    #[test]
    fn the_interval_grows_a_tick_for_every_ten_metres_beyond_a_hundred() {
        assert_eq!([0.0, 100.0, 109.9, 110.0, 951.0, 8000.0, f64::NAN].map(interval), [5, 5, 5, 6, 90, 720, 5]);
    }

    #[test]
    fn a_vehicle_at_rest_is_told_once_and_again_after_minutes() {
        let mut v = [(7, one([10.0, 2.0, 3.0], false), Records::default())];
        let me = [(1, [0.0; 3])];
        // Where it stands is new: it counts as moving for a tick.
        assert_eq!(pass(&mut v, &me, 100, false), [[(7, 5, false)]]);
        let mut told = Vec::new();
        for tick in 101..40_000 {
            told.extend(pass(&mut v, &me, tick, false).remove(0).into_iter().map(|t| (tick, t)));
        }
        let long = 0x4000 + 7;
        assert_eq!(told[0], (105, (7, 5, true)), "once more as resting, by its distance");
        assert_eq!(told[1], (105 + long, (7, long as u16, true)));
        assert_eq!(told.len(), 3);
    }

    #[test]
    fn a_moving_vehicle_is_told_every_five_ticks_and_a_far_player_less_often() {
        let mut v = [(1, one([0.0; 3], true), Records::default())];
        let players = [(3, [0.0; 3]), (4, [0.0, 0.0, 601.4])];
        let (mut near, mut far) = (Vec::new(), Vec::new());
        for tick in 0..200 {
            let mut told = pass(&mut v, &players, tick, false);
            far.extend(told.remove(1).into_iter().map(|t| (tick, t.1)));
            near.extend(told.remove(0).into_iter().map(|t| (tick, t.1)));
        }
        assert_eq!(near, (0..40).map(|i| (i * 5, 5)).collect::<Vec<_>>());
        // 600.1 m from its box grown by 0.3: 5 + 50 ticks.
        assert_eq!(far, [(0, 55), (55, 55), (110, 55), (165, 55)]);
    }

    #[test]
    fn live_a_far_vehicle_is_told_every_five_ticks() {
        let mut v = [(9, one([2000.0, 80.0, 0.0], true), Records::default())];
        let ticks: Vec<u32> = (0..1200).filter(|t| !pass(&mut v, &[(1, [0.0; 3])], *t, *t >= 600)[0].is_empty()).collect();
        let (before, after): (Vec<u32>, Vec<u32>) = ticks.iter().partition(|t| **t < 600);
        assert_eq!(before, [0, 194, 388, 582]);
        assert_eq!(after, (0..120).map(|i| 600 + 5 * i).collect::<Vec<_>>());
    }

    #[test]
    fn vehicles_that_touch_are_told_together() {
        // A row of three with the middle one last: the first two are apart
        // until it joins them; the fourth is far off, the fifth at rest.
        let mut v = [
            (1, one([0.0; 3], true), Records::default()),
            (2, one([5.0, 0.0, 0.0], true), Records::default()),
            (4, one([500.0, 0.0, 0.0], true), Records::default()),
            (3, one([2.5, 0.0, 0.0], true), Records::default()),
        ];
        let boxes: Vec<Option<Bounds>> = v.iter().map(|(_, p, _)| Some(p.bounds().grown(GROUP_MARGIN))).collect();
        assert_eq!(groups(&boxes).0, [Some(0), Some(0), Some(2), Some(0)]);
        let me = [(1, [0.0; 3])];
        assert_eq!(pass(&mut v, &me, 0, false)[0].iter().map(|t| t.0).collect::<Vec<_>>(), [1, 2, 4, 3]);
        // One of them has to be told anew: all three are, not the fourth.
        v[3].2.forget(1);
        assert_eq!(pass(&mut v, &me, 2, false)[0].iter().map(|t| t.0).collect::<Vec<_>>(), [1, 2, 3]);
        assert!(pass(&mut v, &me, 3, false)[0].is_empty());
    }

    #[test]
    fn a_slow_drift_is_not_rest_for_ever() {
        let mut r = Records::default();
        r.settle(&one([1.0, 0.0, 0.0], false));
        assert!(!r.resting);
        r.settle(&one([1.04, 0.0, 0.0], false));
        assert!(r.resting);
        r.settle(&one([1.06, 0.0, 0.0], false));
        assert!(!r.resting, "6 cm from where it last was not at rest");
        // Turned a little: 0.02 rad moves two axes by 0.02 at 1.73 m.
        let mut turned = one([1.06, 0.0, 0.0], false);
        turned.bodies[0].rotation = [0.0, 0.01, 0.0, 0.999_95];
        r.settle(&turned);
        assert!(!r.resting);
        assert!(Poses::is_fast([0.0, 0.0032, 0.0], [0.0; 3]) && !Poses::is_fast([0.0, 0.0031, 0.0], [0.0; 3]));
        assert!(Poses::is_fast([0.0; 3], [0.0, 0.0032, 0.0]));
    }

    #[test]
    fn the_bodies_are_told_from_the_reference() {
        let half = std::f32::consts::FRAC_1_SQRT_2;
        let poses = Poses {
            bodies: vec![body([5.0, 1.0, 0.0]), Body { rotation: [0.0, half, 0.0, half], ..body([1.0, 0.0, 0.0]) }],
            parts: vec![None],
            reference: Some(1),
            fast: true,
        };
        let told = poses.told(4).unwrap();
        assert_eq!((told.reference, told.bodies(), told.place.1), (1, 2, [1.0, 0.0, 0.0]));
        let (rotation, position) = told.others[0];
        // A quarter turn about y takes the reference's z to the world's x.
        assert!((position[0]).abs() < 1e-6 && (position[1] - 1.0).abs() < 1e-6 && (position[2] - 4.0).abs() < 1e-6, "{position:?}");
        assert!((rotation[1].abs() - half).abs() < 1e-6, "{rotation:?}");
        // And back, as a recording is read.
        for (a, b) in Poses::from_told(&told).bodies.iter().zip(&poses.bodies) {
            assert!((0..3).all(|k| (a.at[k] - b.at[k]).abs() < 1e-6) && (0..4).all(|k| (a.rotation[k] - b.rotation[k]).abs() < 1e-6), "{a:?}");
        }
        // Without a reference body, the first.
        assert_eq!(Poses { reference: None, ..poses }.told(4).unwrap().reference, 0);
    }

    #[test]
    fn a_player_who_left_is_forgotten_and_a_full_message_leaves_the_rest_for_later() {
        let mut v = [(1, one([0.0; 3], true), Records::default())];
        pass(&mut v, &[(1, [0.0; 3]), (2, [0.0; 3])], 0, false);
        assert_eq!(v[0].2.peers.len(), 2);
        pass(&mut v, &[(2, [0.0; 3])], 1, false);
        assert_eq!(v[0].2.peers.iter().map(|r| r.peer).collect::<Vec<_>>(), [2]);
        // 0x40000 bytes hold vehicles of 2000 bodies four times and not a
        // fifth: (2000 + 16) * 64 has to be free.
        let many = Poses { bodies: vec![body([0.0; 3]); 2000], ..one([0.0; 3], true) };
        let mut v: Vec<_> = (1..=5).map(|id| (id, many.clone(), Records::default())).collect();
        let first = pass(&mut v, &[(1, [0.0; 3])], 0, false).remove(0).len();
        let next = pass(&mut v, &[(1, [0.0; 3])], 1, false).remove(0);
        assert!(first < 5 && !next.is_empty(), "{first} then {next:?}");
    }

    #[test]
    fn the_rotation_is_read_back_from_the_matrix() {
        for q in [[0.0f32, 0.0, 0.0, 1.0], [0.0, 0.913_5, 0.0, -0.406_7], [0.6, 0.0, 0.8, 0.0], [0.5, 0.5, 0.5, 0.5], [0.0, 0.0, 1.0, 0.0]] {
            let n = q.iter().map(|v| v * v).sum::<f32>().sqrt();
            let q = q.map(|v| v / n);
            let back = quaternion(&matrix_of([0.0; 3], q));
            let dot: f32 = (0..4).map(|i| q[i] * back[i]).sum();
            assert!((dot.abs() - 1.0).abs() < 1e-5, "{q:?} -> {back:?}");
        }
        let m = matrix_of([1.0, 2.0, 3.0], [0.0, 0.707_106_8, 0.0, 0.707_106_8]);
        let i = product(&m, &inverse(&m));
        assert!(i.iter().zip(IDENTITY).all(|(a, b)| (a - b).abs() < 1e-6), "{i:?}");
    }
}

#[cfg(test)]
impl Records {
    pub(crate) fn told_len(&self) -> usize {
        self.peers.len()
    }
}
