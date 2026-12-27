//! The world's mineral deposits (`c_mineral_manager`, vtable 0x14097FD98,
//! at `game+762656`; `reference/notes/steam.md` 1.7) and what the class-53
//! mineral drills (type 9) dig out of them.
//!
//! * A deposit (`c_mineral_rock`, 152 bytes, `sub_1406D4A40`): its 4x4 f64
//!   transform (`+8`, rows: x, y (up), z, place), its ore kind (`+136`), the
//!   pieces left (`+140`, 100 when made) and a countdown to the next piece
//!   (`+144`, f32, 120 when made). The host makes them once, for a new
//!   world, from the tiles' `<mineral_rocks>` (`sub_14047B300`); clients are
//!   told them in the fifth blob of event 65 (the manager's serializer
//!   `sub_140728950` in binary mode: `u16` count, then per deposit the
//!   matrix, `i32` kind, `u32` count, `f32` countdown).
//! * Regrowth (`sub_1404F34E0`): every 18000 ticks every deposit below 100
//!   gets one piece back; each change is event 172 to the peers.
//! * The drills' pass (`sub_1405E73A0`, host only, after the physics step):
//!   every deposit the game's DLC lets be mined, against every drill's
//!   sensor whose tip lies in the deposit's box (`-3..3` across, `-1..1`
//!   up, in the deposit's frame): the sensor is marked (the drill drags
//!   harder in its next tick), and the countdown runs down by the drill's
//!   speed, at most 10 a tick; at 0.1 or less one piece comes out (event
//!   173), into the drill's coal network (event 29 to every peer, the host
//!   applying its own) or, when that is full, thrown out of the drill along
//!   the deposit's up (request 96 `spawn_coal`).

/// Ticks between two regrowths (`game+762688`, `sub_1404F34E0`).
pub const REGROWTH_TICKS: u32 = 18000;
/// The pieces a deposit is made with and grows back to.
pub const FULL: u32 = 100;
/// The countdown a deposit is made with and set to after each piece.
pub const COUNTDOWN: f32 = 120.0;
/// The bytes of one deposit in event 65's fifth blob.
const RECORD: usize = 128 + 12;

/// One deposit (`c_mineral_rock`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Deposit {
    /// Its transform, row by row: x, y (its up), z, its place.
    pub matrix: [f64; 16],
    pub kind: i32,
    pub count: u32,
    pub timer: f32,
}

/// A drill's sensor as the pass sees it (`sub_140324660`, 0x40 bytes, in
/// the ring `game+761640` in the order the drills made them).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sensor {
    /// The segment, in the world: where it starts (`+8`) and its tip
    /// (`+32`).
    pub start: [f64; 3],
    pub tip: [f64; 3],
    /// The drill's speed (`comp+1784`).
    pub speed: f32,
    /// Whether the drill's coal network is full (`sub_14031B1D0` of the
    /// network `>=` its capacity, both `i32`).
    pub full: bool,
}

/// What the pass did, in its order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Dug {
    /// The sensor's tip is in a deposit (`sensor+56 = 1`).
    Hit { sensor: usize },
    /// A deposit gave a piece: event 172 to the peers that are not the host.
    Count { index: u16, count: u32 },
    /// The piece goes into the sensor's drill's network: event 29 with one
    /// more of `kind` than the network holds, to every peer.
    Into { sensor: usize, kind: i32 },
    /// The network is full: request 96 `spawn_coal`, a piece of `kind` at
    /// `at` moving at `velocity`.
    Thrown { sensor: usize, at: [f64; 3], velocity: [f32; 3], kind: i32 },
}

/// The deposits of a world.
#[derive(Debug, Clone, PartialEq)]
pub struct Minerals {
    pub deposits: Vec<Deposit>,
    /// Ticks to the next regrowth (`game+762688`, 18000 when made; not
    /// saved).
    countdown: u32,
}

impl Default for Minerals {
    fn default() -> Self {
        Minerals::new(Vec::new())
    }
}

impl Minerals {
    pub fn new(deposits: Vec<Deposit>) -> Minerals {
        Minerals { deposits, countdown: REGROWTH_TICKS }
    }

    /// The deposits from event 65's fifth blob (`sub_140728950` reading:
    /// a count of 1 to 0x8000, anything else none).
    pub fn read_blob(blob: &[u8]) -> Option<Vec<Deposit>> {
        let n = u16::from_le_bytes(blob.get(0..2)?.try_into().ok()?) as usize;
        if !(1..=0x8000).contains(&n) {
            return Some(Vec::new());
        }
        (0..n)
            .map(|i| {
                let r = blob.get(2 + RECORD * i..2 + RECORD * (i + 1))?;
                let matrix = std::array::from_fn(|k| f64::from_le_bytes(r[8 * k..8 * k + 8].try_into().expect("8 bytes")));
                let word = |at: usize| <[u8; 4]>::try_from(&r[at..at + 4]).expect("4 bytes");
                Some(Deposit {
                    matrix,
                    kind: i32::from_le_bytes(word(128)),
                    count: u32::from_le_bytes(word(132)),
                    timer: f32::from_le_bytes(word(136)),
                })
            })
            .collect()
    }

    /// The fifth blob of event 65 as the deposits are now.
    pub fn write_blob(&self) -> Vec<u8> {
        let mut out = (self.deposits.len() as u16).to_le_bytes().to_vec();
        for d in &self.deposits {
            for v in d.matrix {
                out.extend(v.to_le_bytes());
            }
            out.extend(d.kind.to_le_bytes());
            out.extend(d.count.to_le_bytes());
            out.extend(d.timer.to_le_bytes());
        }
        out
    }

    /// One tick of the regrowth (`sub_1404F34E0`, its `game+762688` block)
    /// **[D]**: when the countdown runs out (`countdown-- == 1`) it starts
    /// again at 18000 and every deposit below 100 gets one piece; the
    /// deposits that changed and their counts (event 172).
    pub fn regrow(&mut self) -> Vec<(u16, u32)> {
        let due = self.countdown == 1;
        self.countdown = self.countdown.wrapping_sub(1);
        if !due {
            return Vec::new();
        }
        self.countdown = REGROWTH_TICKS;
        let mut changed = Vec::new();
        for (i, d) in self.deposits.iter_mut().enumerate() {
            if d.count < FULL {
                d.count += 1;
                changed.push((i as u16, d.count));
            }
        }
        changed
    }

    /// The drills' pass (`sub_1405E73A0`, its main loop) **[D]**. `arid`:
    /// the Arid DLC is there (`sub_1401931A0`); without it only kinds 0
    /// and 5 are mined. `rand` is the game's `rand()`, drawn for a thrown
    /// piece's speed.
    pub fn dig(&mut self, sensors: &[Sensor], arid: bool, mut rand: impl FnMut() -> u32) -> Vec<Dug> {
        let mut dug = Vec::new();
        for (index, d) in self.deposits.iter_mut().enumerate() {
            if !(arid || d.kind == 0 || d.kind == 5) {
                continue;
            }
            for (s, sensor) in sensors.iter().enumerate() {
                if d.count == 0 {
                    continue;
                }
                // sub_1400CD3C0 of the tip into the inverse (sub_1400CBE20)
                // of the deposit's transform; the box's corners
                // xmmword_1409AF220 / AEFE0 / AEFD0, bounds included.
                let l = point(&invert(&d.matrix), sensor.tip);
                if !((-3.0..=3.0).contains(&l[0]) && (-1.0..=1.0).contains(&l[1]) && (-3.0..=3.0).contains(&l[2])) {
                    continue;
                }
                dug.push(Dug::Hit { sensor: s });
                let t = d.timer;
                if f64::from(t) <= 0.1 {
                    d.count -= 1;
                    d.timer = COUNTDOWN;
                    dug.push(Dug::Count { index: index as u16, count: d.count });
                    if sensor.full {
                        let up = unit([d.matrix[4], d.matrix[5], d.matrix[6]]);
                        let dir = unit([0, 1, 2].map(|i| sensor.tip[i] - sensor.start[i]));
                        let speed = (rand() & 0x7FFF) as f32 / 32767.0 * 4.5 + 3.25;
                        let at = [0, 1, 2].map(|i| sensor.start[i] + dir[i] * 0.5);
                        let velocity = up.map(|v| v as f32 * speed);
                        dug.push(Dug::Thrown { sensor: s, at, velocity, kind: d.kind });
                    } else {
                        dug.push(Dug::Into { sensor: s, kind: d.kind });
                    }
                } else {
                    d.timer = t - sensor.speed.abs().min(t).min(10.0);
                }
            }
        }
        dug
    }
}

/// A vector made a unit long in f64; one of no length is `(1, 0, 0)`.
fn unit(v: [f64; 3]) -> [f64; 3] {
    let length = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if length <= 0.0 {
        [1.0, 0.0, 0.0]
    } else {
        v.map(|x| x / length)
    }
}

/// A point through a transform (`sub_1400CD3C0`): rows x, y, z, place.
pub fn point(m: &[f64; 16], p: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|c| p[0] * m[c] + p[1] * m[4 + c] + p[2] * m[8 + c] + m[12 + c])
}

/// The inverse of a 4x4 by cofactors, as the original's `sub_1400CBE20`
/// (the same as `sw_script::addon::invert`), which never checks that there
/// is one.
pub fn invert(m: &[f64; 16]) -> [f64; 16] {
    let x = |i: usize, j: usize, k: usize, l: usize| m[i] * m[j] - m[k] * m[l];
    let a = x(10, 15, 11, 14);
    let b = x(9, 15, 13, 11);
    let c = x(8, 15, 12, 11);
    let d = x(8, 14, 12, 10);
    let e = x(9, 14, 13, 10);
    let f = x(8, 13, 12, 9);
    let g = x(6, 15, 7, 14);
    let h = x(6, 11, 7, 10);
    let i = x(5, 15, 7, 13);
    let j = x(5, 11, 7, 9);
    let k = x(5, 14, 6, 13);
    let l = x(5, 10, 6, 9);
    let n = x(4, 15, 7, 12);
    let o = x(4, 11, 7, 8);
    let p = x(4, 14, 6, 12);
    let q = x(4, 10, 6, 8);
    let s = x(4, 13, 5, 12);
    let u = x(4, 9, 5, 8);
    let c0 = (a * m[5] - b * m[6]) + e * m[7];
    let c8 = (b * m[4] - c * m[5]) + f * m[7];
    let c12 = -((e * m[4] - d * m[5]) + f * m[6]);
    let c4 = -((a * m[4] - c * m[6]) + d * m[7]);
    let det = ((m[0] * c0 + m[1] * c4) + m[2] * c8) + m[3] * c12;
    let inv = 1.0 / det;
    [
        c0 * inv,
        -((a * m[1] - b * m[2]) + e * m[3]) * inv,
        ((g * m[1] - i * m[2]) + k * m[3]) * inv,
        -((h * m[1] - j * m[2]) + l * m[3]) * inv,
        c4 * inv,
        ((a * m[0] - c * m[2]) + d * m[3]) * inv,
        -((g * m[0] - n * m[2]) + p * m[3]) * inv,
        ((h * m[0] - o * m[2]) + q * m[3]) * inv,
        c8 * inv,
        -((b * m[0] - c * m[1]) + f * m[3]) * inv,
        ((i * m[0] - n * m[1]) + s * m[3]) * inv,
        -((j * m[0] - o * m[1]) + u * m[3]) * inv,
        c12 * inv,
        ((e * m[0] - d * m[1]) + f * m[2]) * inv,
        -((k * m[0] - p * m[1]) + s * m[2]) * inv,
        ((l * m[0] - q * m[1]) + u * m[2]) * inv,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(place: [f64; 3], kind: i32) -> Deposit {
        let mut matrix = [0.0; 16];
        for i in 0..4 {
            matrix[i * 5] = 1.0;
        }
        matrix[12..15].copy_from_slice(&place);
        Deposit { matrix, kind, count: FULL, timer: COUNTDOWN }
    }

    fn sensor(tip: [f64; 3], speed: f32, full: bool) -> Sensor {
        Sensor { start: [tip[0], tip[1] + 1.0, tip[2]], tip, speed, full }
    }

    #[test]
    fn the_blob_reads_back_as_written() {
        let mut d = at([-20255.6, 67.1, -4144.5], 4);
        d.count = 37;
        d.timer = 12.5;
        let m = Minerals::new(vec![at([1.0, 2.0, 3.0], 0), d]);
        let blob = m.write_blob();
        assert_eq!(blob.len(), 2 + 2 * 140);
        assert_eq!(Minerals::read_blob(&blob), Some(m.deposits.clone()));
        assert_eq!(Minerals::read_blob(&[0, 0]), Some(Vec::new()));
        assert_eq!(Minerals::read_blob(&blob[..100]), None);
    }

    #[test]
    fn deposits_grow_back_one_piece_every_18000_ticks() {
        let mut m = Minerals::new(vec![at([0.0; 3], 0), at([0.0; 3], 1)]);
        m.deposits[1].count = 98;
        for _ in 0..REGROWTH_TICKS - 1 {
            assert!(m.regrow().is_empty());
        }
        assert_eq!(m.regrow(), [(1, 99)]);
        for _ in 0..REGROWTH_TICKS - 1 {
            assert!(m.regrow().is_empty());
        }
        assert_eq!(m.regrow(), [(1, 100)]);
        assert_eq!(m.deposits[0].count, 100);
    }

    #[test]
    fn a_drill_in_a_deposit_wears_its_countdown_down_and_takes_a_piece() {
        let mut m = Minerals::new(vec![at([10.0, -5.0, 0.0], 0)]);
        let s = [sensor([12.0, -4.5, -3.0], 30.0, false)];
        // 120 at 10 a tick: twelve ticks to 0, a piece at the thirteenth.
        for _ in 0..12 {
            assert_eq!(m.dig(&s, false, || 0), [Dug::Hit { sensor: 0 }]);
        }
        assert_eq!(m.deposits[0].timer, 0.0);
        assert_eq!(m.dig(&s, false, || 0), [Dug::Hit { sensor: 0 }, Dug::Count { index: 0, count: 99 }, Dug::Into { sensor: 0, kind: 0 }]);
        assert_eq!((m.deposits[0].count, m.deposits[0].timer), (99, COUNTDOWN));
        // Slower than 10: by the speed, its sign left out.
        m.dig(&[sensor([12.0, -4.5, -3.0], -2.5, false)], false, || 0);
        assert_eq!(m.deposits[0].timer, 117.5);
        // Outside the box (1 m up from its middle is in, a little more is
        // not), nothing.
        assert_eq!(m.dig(&[sensor([10.0, -3.9, 0.0], 30.0, false)], false, || 0), []);
        assert_eq!(m.dig(&[sensor([10.0, -4.0, 0.0], 30.0, false)], false, || 0), [Dug::Hit { sensor: 0 }]);
    }

    #[test]
    fn a_full_drill_throws_the_piece_up_out_of_the_deposit() {
        let mut d = at([0.0; 3], 5);
        d.timer = 0.05;
        let mut m = Minerals::new(vec![d]);
        let s = Sensor { start: [0.0, 1.0, 0.0], tip: [0.0, 0.0, 0.0], speed: 1.0, full: true };
        let dug = m.dig(&[s], false, || 0x7FFF);
        assert_eq!(dug[2], Dug::Thrown { sensor: 0, at: [0.0, 0.5, 0.0], velocity: [0.0, 7.75, 0.0], kind: 5 });
    }

    #[test]
    fn without_the_arid_dlc_only_kinds_0_and_5_are_mined_and_an_empty_deposit_never() {
        let mut m = Minerals::new(vec![at([0.0; 3], 2), at([0.0; 3], 5)]);
        m.deposits[1].count = 0;
        let s = [sensor([0.0; 3], 10.0, false)];
        assert_eq!(m.dig(&s, false, || 0), []);
        assert_eq!(m.dig(&s, true, || 0), [Dug::Hit { sensor: 0 }]);
    }

    #[test]
    fn the_inverse_takes_a_point_back() {
        let m = [0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 5.0, 6.0, 7.0, 1.0];
        let back = point(&invert(&m), point(&m, [1.0, 2.0, 3.0]));
        assert!(back.iter().zip([1.0, 2.0, 3.0]).all(|(a, b)| (a - b).abs() < 1e-12));
    }
}
