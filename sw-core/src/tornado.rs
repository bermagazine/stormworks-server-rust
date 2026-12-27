//! Tornadoes: the weather's storm list `W+120` (160-byte records), as the
//! original keeps and moves them (`reference/notes/weather_waves.md` 5.2).
//!
//! A tornado is made by event 111 on every peer, the server's own hidden
//! peer too (`sub_1405F9BD0` -> `sub_1401D6FC0`); it grows, holds and dies
//! away by itself, and event 112 lets every one die away at once
//! (`sub_1405F9D10`). Each world tick the weather moves it
//! (`sub_1401D71C0` -> [`Tornado::step`]): its top drifts with the wind,
//! its foot follows the top and wanders, and keeps 10 m under the ground
//! or the water. Where it stands it raises the rain, the fog and the
//! wind's strength of the weather (`sub_1401D81F0`, with the original's
//! slip: the distance is taken from the place's height to the top's z,
//! [`Tornado::raise`]) and blows its own wind ([`Tornado::gust`],
//! `sub_1401D5400`), which every body with buoyancy, every wing, rotor
//! and fin feels. On the host with `vehicle_damage` it casts one damage
//! ray (request 99) a tick through its funnel ([`DamageRay`]).
//!
//! All of it is the 1.15.27 code (IDA, the same addresses as 1.15.26);
//! where 1.15.27 differs from 1.15.26 it is said.

/// The funnel's top is kept between these heights (`sub_1401D6FC0`).
const TOP_LOW: f64 = 750.0;
const TOP_HIGH: f64 = 3000.0;
/// The strength's step a tick, up while active and down after
/// (0.0005 @0x1409AD248).
const GROW: f32 = 0.000_500_000_02;
/// What the lifetime loses a tick at full strength (0.016 @0x1409AD2E8):
/// 180 lasts 11250 ticks.
const AGE: f32 = 0.016_000_001;
/// The foot follows the top by this share of the gap a tick
/// (0.0025f as a double, @0x1409AD6D0).
const FOLLOW: f64 = 0.002_499_999_944_120_646;
/// The top sinks back by this share of its height above 750 m
/// (0.01f as a double, @0x1409AD778).
const SETTLE: f64 = 0.009_999_999_776_482_582;
/// What a damage ray carries per unit of `+68` (2500.0 @0x1409AE034).
const RAY_DAMAGE: f32 = 2500.0;

/// The MSVC `rand` recurrence of the tornado's own generator (`+152`).
fn lcg(s: u32) -> u32 {
    s.wrapping_mul(214_013).wrapping_add(2_531_011)
}

/// `(s >> 16) & 0x7FFF` over 32767, in floats.
fn unit(s: u32) -> f32 {
    ((s >> 16) & 0x7FFF) as f32 / 32767.0
}

fn clamp01(v: f32) -> f32 {
    // `if v > 0 { if v >= 1 { 1 } else { v } } else { 0 }` as compiled
    // (comiss with 0 and 1): a NaN gives 0.
    if v > 0.0 {
        if 1.0 > v {
            v
        } else {
            1.0
        }
    } else {
        0.0
    }
}

/// The original's `maxss a, b`: `a > b ? a : b`.
fn maxss(a: f32, b: f32) -> f32 {
    if a > b {
        a
    } else {
        b
    }
}

/// The original's `minss a, b`: `a < b ? a : b`.
fn minss(a: f32, b: f32) -> f32 {
    if a < b {
        a
    } else {
        b
    }
}

/// The funnel's size at a share `t` of its height (0 at the foot):
/// `t^3 * 12 + 10 / (t * 100 + 10)`.
fn width(t: f32) -> f32 {
    t.powf(3.0) * 12.0 + 10.0 / (t * 100.0 + 10.0)
}

/// `(3 - 2t) t^2`.
fn smooth(t: f32) -> f32 {
    (3.0 - (t + t)) * (t * t)
}

/// One tornado (a record of `W+120`).
#[derive(Debug, Clone, PartialEq)]
pub struct Tornado {
    /// The foot of the funnel (`+0`).
    pub pos: [f64; 3],
    /// The top of the funnel, under the cloud (`+24`).
    pub target: [f64; 3],
    /// The funnel's narrow and wide size at its foot, metres (`+48`,
    /// `+52`; 10 and 30, set again each tick).
    pub inner: f32,
    pub outer: f32,
    /// Growing or holding (`+56`); false once its life is over or event
    /// 112 came.
    pub active: bool,
    /// 0 to 1 (`+60`).
    pub strength: f32,
    /// What is left of its life at full strength (`+64`, 180).
    pub lifetime: f32,
    /// A scale of its wind and damage (`+68`, always 1).
    pub scale: f32,
    /// The square of the reach of its swirl (`+72`).
    pub reach2: f32,
    /// How far it raises the weather and blows (`+76`, 3000 m).
    pub radius: f32,
    /// Ticks to the next debris (`+80`).
    pub debris_ticks: i32,
    /// Its generator for the damage rays (`+152`, 0 at the start).
    pub seed: u32,
}

/// What a step needs to know of the world under a tornado's foot.
pub trait Under {
    /// How high the water stands at a place, the special waves in
    /// (`sub_1401D2B30`).
    fn water(&self, at: [f64; 3]) -> f32;
    /// The closest hit of the segment (`sub_1400F4A50`, group 127, mask
    /// 255): the point's height and whether it is not a vehicle's body.
    fn ray(&self, from: [f64; 3], to: [f64; 3]) -> Option<(f64, bool)>;
}

/// A ray the tornado asks the server to damage vehicles along (request
/// 99 `damage_raycast`, which the host's own peer sends to itself).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DamageRay {
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub amount: f32,
}

impl Tornado {
    /// A tornado over (`x`, `ground`, `z`), the height of the ground
    /// under it as event 111's handler found it (`sub_1406E9890`, then
    /// `sub_1401D6FC0`).
    pub fn new(at: [f64; 3]) -> Self {
        let top = (at[1] + TOP_LOW).max(TOP_LOW).min(TOP_HIGH);
        let target = [at[0] + 0.0, top, at[2] + 0.0];
        Tornado {
            pos: [target[0] - 0.0, top - 1.0, target[2] - 0.0],
            target,
            inner: 10.0,
            outer: 30.0,
            active: true,
            strength: 0.0,
            lifetime: 180.0,
            scale: 1.0,
            reach2: 0.0,
            radius: 3000.0,
            debris_ticks: 0,
            seed: 0,
        }
    }

    /// Whether the weather lets go of it (`sub_1401D71C0`, after the
    /// step): no longer active and no strength left.
    pub fn gone(&self) -> bool {
        !self.active && !(self.strength > 0.0)
    }

    /// How much it raises the weather at a place (`sub_1401D81F0`, the
    /// first tornado loop): `1 - clamp(d / radius)`, where the original's
    /// `d` is the distance from (x, y) of the place to (x, z) of the
    /// funnel's top - its height against the top's z, a slip kept as
    /// compiled (`subss xmm2, [tornado+0x28]` after `cvtpd2ps [pos+8]`,
    /// 0x1401D834A..0x1401D837E).
    pub fn raise(&self, at: [f64; 3]) -> f32 {
        let dx = at[0] as f32 - self.target[0] as f32;
        let dy = at[1] as f32 - self.target[2] as f32;
        let d = (dy * dy + dx * dx).sqrt();
        1.0 - clamp01((d - 0.0) / (self.radius - 0.0))
    }

    /// Its wind at a place, metres a second (`sub_1401D5400`): a swirl
    /// round the funnel's axis and a pull in to it and up it, at most
    /// 100 m/s.
    pub fn gust(&self, p: [f64; 3]) -> [f32; 3] {
        let dx = (p[0] - self.target[0]) as f32;
        let dz = (p[2] - self.target[2]) as f32;
        let d = (dz * dz + dx * dx).sqrt();
        let x = 1.0 - clamp01((d - 0.0) / (self.radius - 0.0));
        if !(x > 0.0) {
            return [0.0; 3];
        }
        let (y0, y1) = (self.pos[1], self.target[1]);
        let h = clamp01((p[1] as f32 - y0 as f32) / (y1 as f32 - y0 as f32));
        let s = smooth(h);
        // The axis at the place's height.
        let cy = (y1 - y0) * f64::from(h) + y0;
        let cx = (self.target[0] - self.pos[0]) * f64::from(s) + self.pos[0];
        let cz = (self.target[2] - self.pos[2]) * f64::from(s) + self.pos[2];
        let ex = (p[0] - cx) as f32;
        let ez = (p[2] - cz) as f32;
        let l = (ez * ez + ex * ex).sqrt();
        let (nx, nz) = if l > 0.0 { (ex / l, ez / l) } else { (1.0, 0.0) };
        let (c, sn) = (1.570_796_4f32.cos(), 1.570_796_4f32.sin());
        let (st, k) = (self.strength, self.scale);
        let ay = (st * 0.0) * k;
        let b = k * st;
        let rx = (nx * st) * k;
        let rz = (nz * st) * k;
        let tx = ((nx * c - nz * sn) * st) * k;
        let tz = ((nx * sn + nz * c) * st) * k;
        let p2 = x.powf(2.0);
        let p8 = x.powf(8.0);
        let u = 1.0 - h;
        let u2 = u * u;
        let vx = ((-rx) * p8 * 100.0) * u2 + (tx * p2) * 50.0;
        let vy = ((-ay) * p8 * 100.0) * u2 + (ay * p2) * 50.0;
        let vz = ((-rz) * p8 * 100.0) * u2 + (tz * p2) * 50.0;
        let mut v = [vx, vy, vz];
        let py = p[1];
        if y1 + 10.0 > py && py > y0 - 10.0 {
            // (py - py)^2: the original's, so the height plays no part.
            let q = (py - py) * (py - py) + (self.pos[0] - p[0]) * (self.pos[0] - p[0]) + (self.pos[2] - p[2]) * (self.pos[2] - p[2]);
            if f64::from(self.reach2 + self.reach2) > q {
                let w = width(h);
                let outer = w * self.outer;
                let inner = w * self.inner;
                let dd = ((cy - py) * (cy - py) + (cx - p[0]) * (cx - p[0]) + (cz - p[2]) * (cz - p[2])).sqrt() as f32;
                let (m, along) = if dd > inner {
                    (1.0 - clamp01((dd - inner) / (outer - inner)), dd - 0.0)
                } else {
                    let along = dd - 0.0;
                    (clamp01(along / (inner - 0.0)), along)
                };
                let j = clamp01(along / (outer - 0.0));
                let g = (1.0 - j) * 10.0;
                let f = (g + g) / (g * g + 1.0);
                let sign = if dd > inner { -1.0 } else { 1.0 };
                let e = f * ((1.0 - m * m) * sign);
                v[0] = ((rx * e) * u * 200.0 + ((ay * m) * u) * 100.0) + (tx * m) * 200.0 + vx;
                v[1] = (((b * m) * u) * 100.0 + ((ay * e) * u) * 200.0) + (ay * m) * 200.0 + vy;
                v[2] = ((rz * e) * u * 200.0 + ((ay * m) * u) * 100.0) + (tz * m) * 200.0 + vz;
            }
        }
        let length = (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt();
        if length > 100.0 {
            let scale = 100.0 / length;
            v = v.map(|c| c * scale);
        }
        v
    }

    /// One tick (`sub_1401D40F0`): `wind` is the weather's wind at its top
    /// without tornadoes (`out[5]`, `out[7]` of `sub_1401D81F0(.., 0)`),
    /// `tick` the network tick. With `damage` (the host and the world's
    /// `vehicle_damage`, settings+74) it gives the ray it casts this tick.
    /// `debris` is called once for each piece of debris thrown up, which
    /// the original draws five `rand()` for (only to be seen).
    pub fn step(&mut self, wind: [f32; 3], tick: u32, under: &impl Under, damage: bool, mut debris: impl FnMut()) -> Option<DamageRay> {
        // Its strength and life.
        let s = self.strength;
        let s = if self.active {
            let s = if 1.0 > s { clamp01(s + GROW) } else { clamp01(s) };
            self.strength = s;
            if !(s < 1.0) {
                self.lifetime -= AGE;
                if 0.0 > self.lifetime {
                    self.active = false;
                }
            }
            s
        } else {
            let s = if s > 0.0 { clamp01(s - GROW) } else { clamp01(s) };
            self.strength = s;
            s
        };
        let _ = s;
        // The top drifts with the wind. Once it is more than 750 m over
        // the foot it settles toward 750 m over the sea level: the
        // original takes the 750 from the top's own height, not the gap.
        let (wx, wz) = (f64::from(wind[0] / 60.0), f64::from(wind[2] / 60.0));
        self.target[0] += wx;
        self.target[1] += 0.0;
        self.target[2] += wz;
        let foot_y = self.pos[1];
        if self.target[1] - foot_y > TOP_LOW {
            self.target[1] -= (self.target[1] - TOP_LOW) * SETTLE;
        }
        // The foot follows the top and wanders round a circle of the tick.
        let dy = (self.target[1] - foot_y) * 0.0 * FOLLOW;
        let dz = (self.target[2] - self.pos[2]) * FOLLOW;
        let dx = (self.target[0] - self.pos[0]) * FOLLOW;
        let strength = f64::from(self.strength);
        let a = (tick as i64) as f32 * 0.005;
        let (c, sn) = (f64::from(a.cos()) * strength * 0.25, f64::from(a.sin()) * strength * 0.25);
        let y = strength * 0.0 * 0.25;
        self.pos[0] += dx + sn;
        self.pos[1] = foot_y + (y + dy);
        self.pos[2] += c + dz;
        self.scale = 1.0;
        self.inner = 10.0;
        self.outer = 30.0;
        let w = (1.0f32.powf(3.0) * 12.0 + 0.090_909_094) * 30.0;
        self.reach2 = w * w;
        // The foot keeps 10 m under the ground or the water, at most half
        // a metre a tick.
        let water = under.water(self.pos);
        let hit = under.ray([self.pos[0] + 0.0, self.pos[1] + 100.0, self.pos[2] + 0.0], [self.pos[0] - 0.0, self.pos[1] - 5.0, self.pos[2] - 0.0]);
        let hit_y = hit.map_or(0.0, |(y, _)| y);
        let above = hit.is_some_and(|(y, ground)| ground && y > f64::from(water));
        let below = f64::from(water) > self.pos[1] - 5.0;
        let goal = maxss(hit_y as f32, water) - 10.0;
        let y = self.pos[1];
        self.pos[1] = if f64::from(goal) > y {
            f64::from(minss(0.5, ((f64::from(goal) - y) as f32) * 0.05)) + y
        } else {
            y - f64::from(minss(0.5, ((y - f64::from(goal)) as f32) * 0.05))
        };
        let ray = damage.then(|| self.damage_ray());
        if (above || below) && {
            self.debris_ticks += 1;
            self.debris_ticks > 5
        } {
            self.debris_ticks = 0;
            debris();
        }
        ray
    }

    /// The damage ray of a tick (1.15.27, 0x1401D45B1..0x1401D4A1C): two
    /// points of the funnel, the first at a share `t` of 0 to 0.2 of its
    /// height, the second 0.15 higher, each at a random distance between
    /// the funnel's narrow and wide size out from its axis toward one
    /// random side; in 1.15.27 a last draw picks which way the ray runs
    /// (1.15.26 always ran it up).
    fn damage_ray(&mut self) -> DamageRay {
        let r1 = lcg(self.seed);
        let angle = f64::from(unit(r1) * 6.283_185_5 - 3.141_592_7);
        let (c, s) = (angle.cos(), angle.sin());
        let (sx, cz) = (c * 0.0 + s, c - s * 0.0);
        let r2 = lcg(r1);
        self.seed = r2;
        let t = unit(r2) * 0.2 + 0.0;
        let sm = f64::from(smooth(t));
        let (x0, z0, y0) = (self.pos[0], self.pos[2], self.pos[1]);
        let dx = self.target[0] - x0;
        let dy = self.target[1] - y0;
        let mut a = [x0 + dx * sm, f64::from(t) * dy + y0, z0 + (self.target[2] - z0) * sm];
        let w = width(t);
        let (lo, hi) = (w * self.inner, w * self.outer);
        let r3 = lcg(r2);
        self.seed = r3;
        let out = f64::from((hi - lo) * (unit(r3) + 0.0) + lo);
        a[0] += out * sx;
        a[1] += out * 0.0;
        a[2] += out * cz;
        let t2 = t + 0.15;
        let sm2 = f64::from(smooth(t2));
        let mut b = [x0 + sm2 * dx, f64::from(t2) * dy + y0, z0 + (self.target[2] - z0) * sm2];
        let w2 = width(t2);
        let (lo2, hi2) = (w2 * self.inner, w2 * self.outer);
        let r4 = lcg(r3);
        let out2 = f64::from((hi2 - lo2) * (unit(r4) + 0.0) + lo2);
        b[0] += out2 * sx;
        b[1] += out2 * 0.0;
        b[2] += out2 * cz;
        let r5 = lcg(r4);
        self.seed = r5;
        let amount = self.scale * RAY_DAMAGE;
        if (r5 >> 16) & 1 == 0 {
            DamageRay { from: a, to: b, amount }
        } else {
            DamageRay { from: b, to: a, amount }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Sea(f32);
    impl Under for Sea {
        fn water(&self, _at: [f64; 3]) -> f32 {
            self.0
        }
        fn ray(&self, _from: [f64; 3], _to: [f64; 3]) -> Option<(f64, bool)> {
            None
        }
    }

    struct Land(f64);
    impl Under for Land {
        fn water(&self, _at: [f64; 3]) -> f32 {
            0.0
        }
        fn ray(&self, from: [f64; 3], to: [f64; 3]) -> Option<(f64, bool)> {
            (from[1] >= self.0 && to[1] <= self.0).then_some((self.0, true))
        }
    }

    #[test]
    fn a_new_tornado_hangs_from_750_m_over_the_ground() {
        let t = Tornado::new([100.0, 20.0, -50.0]);
        assert_eq!(t.target, [100.0, 770.0, -50.0]);
        assert_eq!(t.pos, [100.0, 769.0, -50.0]);
        assert!(t.active && t.strength == 0.0 && t.lifetime == 180.0 && t.radius == 3000.0);
        // Its top is kept to 750 .. 3000 m.
        assert_eq!(Tornado::new([0.0, -400.0, 0.0]).target[1], 750.0);
        assert_eq!(Tornado::new([0.0, 2900.0, 0.0]).target[1], 3000.0);
    }

    /// 2000 ticks to grow, 11250 at full strength, 2000 to die away.
    #[test]
    fn it_grows_holds_and_dies_away() {
        let mut t = Tornado::new([0.0, 0.0, 0.0]);
        let mut ticks = 0u32;
        while t.strength < 1.0 {
            t.step([0.0; 3], ticks, &Sea(0.0), false, || {});
            ticks += 1;
        }
        assert!((1999..=2001).contains(&ticks), "{ticks}");
        while t.active {
            t.step([0.0; 3], ticks, &Sea(0.0), false, || {});
            ticks += 1;
        }
        let held = ticks;
        assert!((13_240..=13_260).contains(&held), "{held}");
        while !t.gone() {
            t.step([0.0; 3], ticks, &Sea(0.0), false, || {});
            ticks += 1;
        }
        assert!((15_240..=15_262).contains(&ticks), "{ticks}");
    }

    /// The foot sinks from under the top to 10 m under the sea at half a
    /// metre a tick, and throws up debris every sixth tick once it is
    /// within 5 m of the water.
    #[test]
    fn the_foot_comes_down_to_ten_metres_under_the_sea() {
        let mut t = Tornado::new([0.0, 0.0, 0.0]);
        let mut debris = 0;
        for tick in 0..1800 {
            t.step([0.0; 3], tick, &Sea(1.0), false, || debris += 1);
        }
        assert!((t.pos[1] - -9.0).abs() < 0.05, "{:?}", t.pos);
        // From 749 m at 0.5 a tick: below the 6 m line from tick 1486, a piece
        // every sixth tick after.
        assert!((50..=54).contains(&debris), "{debris}");
    }

    #[test]
    fn over_land_it_stands_ten_metres_under_the_ground() {
        let mut t = Tornado::new([0.0, 30.0, 0.0]);
        for tick in 0..3000 {
            t.step([0.0; 3], tick, &Land(30.0), false, || {});
        }
        assert!((t.pos[1] - 20.0).abs() < 0.05, "{:?}", t.pos);
    }

    #[test]
    fn its_top_drifts_with_the_wind_and_the_foot_follows() {
        let mut t = Tornado::new([0.0, 0.0, 0.0]);
        for tick in 0..600 {
            t.step([60.0, 0.0, -30.0], tick, &Sea(0.0), false, || {});
        }
        // A metre a tick along x, half a metre back along z.
        assert!((t.target[0] - 600.0).abs() < 1e-6 && (t.target[2] + 300.0).abs() < 1e-6, "{:?}", t.target);
        assert!(t.pos[0] > 100.0 && t.pos[0] < 600.0 && t.pos[2] < -50.0, "{:?}", t.pos);
    }

    /// Hand-worked from the compiled code: a place on the funnel's axis
    /// at its foot, full strength.
    #[test]
    fn its_wind_swirls_round_the_axis_and_is_at_most_100() {
        let mut t = Tornado::new([0.0, 0.0, 0.0]);
        t.strength = 1.0;
        t.pos = [0.0, 0.0, 0.0];
        t.reach2 = 362.727_3 * 362.727_3;
        // 15 m east of the foot, at its height: h = 0, the axis at the foot.
        let v = t.gust([15.0, 0.0, 0.0]);
        // x = 1 - 15/3000; p8 ~ 0.961, p2 ~ 0.990; n = (1, 0); turned (0, 1).
        // Base: vx = -100 p8, vz = 50 p2; the swirl near the core adds
        // (inner 10, outer 30 at h = 0 times width(0) = 1): dd = 15 > 10,
        // m = 1 - 0.25 = 0.75, j = 0.5, g = 5, f = 10/26, e = -f (1 - m^2).
        let x = 1.0f32 - 15.0 / 3000.0;
        let (p2, p8) = (x.powf(2.0), x.powf(8.0));
        let f = 10.0f32 / 26.0;
        let e = f * ((1.0 - 0.75 * 0.75) * -1.0);
        let vx = (e * 200.0) + (-100.0 * p8);
        let vz = (0.75 * 200.0) + 50.0 * p2;
        let vy = 0.75 * 100.0;
        let length = (vx * vx + vy * vy + vz * vz).sqrt();
        let want = [vx * 100.0 / length, vy * 100.0 / length, vz * 100.0 / length];
        for i in 0..3 {
            assert!((v[i] - want[i]).abs() < 1e-3, "{v:?} {want:?}");
        }
        // Beyond its radius nothing.
        assert_eq!(t.gust([3001.0, 0.0, 0.0]), [0.0; 3]);
    }

    #[test]
    fn it_raises_the_weather_by_the_height_against_the_tops_z() {
        let t = Tornado::new([0.0, 0.0, 1000.0]);
        // Over the top in plan, at the height 0: d = |0 - 1000| = 1000.
        assert!((t.raise([0.0, 0.0, 1000.0]) - (1.0 - 1000.0 / 3000.0)).abs() < 1e-6);
        // 1000 m up, far off in z: d = 0, full.
        assert_eq!(t.raise([0.0, 1000.0, -5000.0]), 1.0);
    }

    #[test]
    fn its_damage_rays_run_through_the_funnel_by_its_own_generator() {
        let mut t = Tornado::new([0.0, 0.0, 0.0]);
        t.pos = [0.0, -10.0, 0.0];
        let ray = t.step([0.0; 3], 0, &Sea(0.0), true, || {}).expect("a ray");
        assert_eq!(ray.amount, 2500.0);
        // Both ends in the lowest 35 % of the funnel, within 30 * width of the axis.
        for end in [ray.from, ray.to] {
            assert!(end[1] > -12.0 && end[1] < 0.36 * 780.0, "{ray:?}");
            assert!((end[0] * end[0] + end[2] * end[2]).sqrt() < f64::from(30.0 * width(0.35) + 1.0), "{ray:?}");
        }
        let first = t.seed;
        assert_eq!(first, lcg(lcg(lcg(lcg(lcg(0))))));
        assert!(t.step([0.0; 3], 1, &Sea(0.0), false, || {}).is_none());
        assert_eq!(t.seed, first, "no draws without damage");
    }
}
