//! The sky's clouds and the lightning that strikes from them
//! (`reference/notes/weather_waves.md` 5.3).
//!
//! The clouds (`game+1816`, 96 bytes: `+0` / `+4` the wind they drift
//! with, `+8` the list of 464-byte records, `+48` the count of their
//! meshes, `+56` how far from the centre they are made (3000 m), `+64` the
//! centre (the scene's sample point), `+88` how many there are to be,
//! `+92` their generator) are made by `sub_1401DCD40` with the world's
//! seed and none to be, and stepped each world tick by `sub_1401DD760`
//! (in the world step `sub_1404F34E0`, before the flash and the sky's tick `sub_1404EB4A0`, which
//! sets the wind and the count for the next tick and strikes). Every peer
//! runs them; only the host strikes, and only their places matter to it:
//! the matrices the records keep (`+0`, `+128`, `+256`, `+320`) are for
//! the renderer, use no draw of the generator and are not kept here.
//!
//! The lightning (`sub_1404EB4A0`, 0x1404EB9xx): on the host with the
//! `lightning` setting, while no flash is lit and the sample at the
//! centre has rain above 0.8 and a snow share below 0.8, a countdown
//! (`S+452`) runs down; at 0 a strike from a cloud farther than 500 m
//! from the centre, at one picked by the sky's own generator (`S+476`),
//! or, when a loaded vehicle stands above 120 m, at the cloud nearest to
//! one such vehicle picked at random - which also gets an EMP (event 116,
//! 800 ticks, 100 / 300 m). Event 120 `strike_lightning` (f64 x3) to
//! every peer; each lights its flash (`sub_1405FAE70`), whose 15 strokes
//! the world step draws `rand()` for (0x1404F3E..).

use crate::tornado::Tornado;

const PI: f32 = 3.141_592_7;
const TAU: f32 = 6.283_185_5;

/// How far from the centre clouds are made, in x and z (`+56`, 3000.0).
pub const REACH: f32 = 3000.0;
/// The meshes a cloud is drawn with (`+48`): `cloud_02` .. `cloud_08`,
/// each pushed on the list whether the dedicated server loads it or not
/// [I].
pub const MESHES: u16 = 7;
/// The most clouds the sky asks for (`sub_1404EB4A0`, 256).
pub const MOST: i32 = 256;
/// A candidate for a strike is farther than 500 m from the centre
/// (squared, f64 250000.0).
pub const NEAR2: f64 = 250_000.0;
/// Vehicles struck at stand above this (f64 `L+504 > 120.0`).
pub const STRUCK_ABOVE: f64 = 120.0;
/// The EMP a struck vehicle gets (`sub_140160EC0(.., 800, 100.0, 300.0)`).
pub const EMP_TICKS: u32 = 800;
pub const EMP_INNER: f32 = 100.0;
pub const EMP_OUTER: f32 = 300.0;
/// The strokes of a flash (`sub_1401DC480`: `+4 = 15`).
pub const STROKES: u32 = 15;

/// The generator of the clouds and of the sky (`x = x * 214013 +
/// 2531011`, the top 15 bits).
fn draw(seed: &mut u32) -> u32 {
    *seed = seed.wrapping_mul(214_013).wrapping_add(2_531_011);
    (*seed >> 16) & 0x7FFF
}

fn unit(r: u32) -> f32 {
    r as f32 / 32767.0
}

/// A cloud (a 464-byte record).
#[derive(Debug, Clone, PartialEq)]
pub struct Cloud {
    /// Its place (`+400`, `+408`, `+416`; copied to `+96` each tick).
    pub position: [f64; 3],
    /// Which mesh it is drawn with (`+456`).
    pub mesh: u16,
    /// Its size now and the size it grows to (`+424..`, `+436..`).
    pub scale: [f32; 3],
    pub size: [f32; 3],
    /// How long it lives and has lived, in ticks (`+448`, `+452`).
    pub life: f32,
    pub age: f32,
    /// Where it drifts round a tornado (`+388`), a tilt (`+396`), how it is
    /// turned and turns (`+384`, `+392`).
    pub heading: f32,
    pub tilt: f32,
    pub spin: f32,
    pub turn: f32,
}

/// The clouds of the sky (`game+1816`).
#[derive(Debug, Clone, PartialEq)]
pub struct Clouds {
    /// The wind they drift with (`+0`, `+4`; 1, 1 until the sky's first
    /// tick sets it).
    pub wind: [f32; 2],
    pub list: Vec<Cloud>,
    pub meshes: u16,
    pub reach: f32,
    /// The scene's sample point (`+64`), set each tick.
    pub centre: [f64; 3],
    /// How many there are to be (`+88`).
    pub wanted: u32,
    /// Their generator (`+92`).
    pub seed: u32,
}

impl Default for Clouds {
    fn default() -> Self {
        Clouds::new(0)
    }
}

impl Clouds {
    /// `sub_1401DCD40`, with the world's seed (`*(a4 + 552)`): none to be
    /// yet, so none made.
    pub fn new(seed: u32) -> Self {
        Clouds { wind: [1.0, 1.0], list: Vec::new(), meshes: MESHES, reach: REACH, centre: [0.0; 3], wanted: 0, seed }
    }

    /// A new cloud somewhere within the reach round the centre
    /// (`sub_1401DD130`): eleven draws in the original's order.
    fn make(&mut self) -> Cloud {
        let mesh = (draw(&mut self.seed) % (u32::from(self.meshes.wrapping_sub(1)) + 1)) as u16;
        let r = self.reach;
        let low = -r;
        let span = r - -r;
        let first = draw(&mut self.seed);
        let z = f64::from(unit(first) * span + low) + self.centre[2];
        let second = draw(&mut self.seed);
        let third = draw(&mut self.seed);
        let x = f64::from(unit(third) * span + low) + self.centre[0];
        let y = f64::from(unit(second) * 700.0 + 300.0);
        let h = y / 100.0;
        let least = h.powf(1.799_999_952_316_284) as f32;
        let most = 8.0f64.min(h).powf(2.400_000_095_367_432) as f32;
        let span = most - least;
        let sx = unit(draw(&mut self.seed)) * span + least;
        let sy = unit(draw(&mut self.seed)) * span + least;
        let sz = unit(draw(&mut self.seed)) * span + least;
        let life = (unit(draw(&mut self.seed)) * span + least) * 1000.0;
        let mut heading = (self.wind[1] / self.wind[0]).atan();
        if self.wind[0] < 0.0 {
            heading += PI;
        }
        let k = unit(draw(&mut self.seed));
        let tilt = (((k + k) - 1.0) * 0.1) * PI;
        let spin = unit(draw(&mut self.seed)) * TAU + 0.0;
        let k = unit(draw(&mut self.seed));
        let turn = ((k + k) - 1.0) * 0.001;
        Cloud { position: [x, y, z], mesh, scale: [0.0; 3], size: [sx, sy, sz], life, age: 0.0, heading, tilt, spin, turn }
    }

    /// One world tick (`sub_1401DD760(clouds, &CL.rate, W, P)`): new
    /// clouds up to the count wanted, then each ages, drifts with the
    /// wind and round the tornadoes, grows or shrinks, and goes when its
    /// life is over or soon after it left the reach.
    pub fn step(&mut self, rate: u32, tornadoes: &[Tornado], centre: [f64; 3]) {
        self.centre = centre;
        while (self.list.len() as u32) < self.wanted {
            let cloud = self.make();
            self.list.push(cloud);
        }
        let rate_f = rate as f32;
        let mut i = 0usize;
        while i < self.list.len() {
            let wanted = self.wanted;
            let mut c = self.list[i].clone();
            if (i as u32) <= wanted {
                c.age += rate_f;
            } else {
                // More than are wanted: they fade (to 0.9 of their life at
                // once, then a share a tick).
                let late = c.life * 0.899_999_98;
                if c.life * 0.1 > c.age {
                    c.age = (1.0 - c.age / (c.life * 0.1)) * (c.life * 0.100_000_02) + late;
                }
                c.age = if c.age <= late {
                    // `(int)(rate * ((wanted - i) % 10))` in u32, wrapped.
                    let steps = rate.wrapping_mul(wanted.wrapping_sub(i as u32) % 10) as i32;
                    (steps as f32 + c.age).min(c.life)
                } else {
                    rate_f + c.age
                };
            }
            let a = draw(&mut self.seed);
            let b = draw(&mut self.seed);
            let mut vx = (unit(a) * 0.400_000_01 + 0.1) * self.wind[0];
            let mut vz = (unit(b) * 0.400_000_01 + 0.1) * self.wind[1];
            if !tornadoes.is_empty() {
                let mut heading = c.heading;
                for t in tornadoes {
                    let dx = (c.position[0] - t.target[0]) as f32;
                    let dz = (c.position[2] - t.target[2]) as f32;
                    let d = (dz * dz + dx * dx).sqrt();
                    let near = (10.0 / d).min(1.0);
                    let k = t.scale;
                    let sz = (dz / d) * near;
                    let px = (((dx / d) * near) * near) * k + (sz * k) * -50.0;
                    vx += px;
                    let pz = ((-(dx / d) * near) * k) * -50.0 + (sz * near) * k;
                    vz += pz;
                    let l = (pz * pz + px * px).sqrt();
                    let mut turn = -angle([0.0, 1.0], [px / l, pz / l]) - heading;
                    if turn > PI {
                        turn += -TAU;
                    } else if turn < -PI {
                        turn += TAU;
                    }
                    let h = ((turn * l) * near) * 0.1 + heading;
                    heading = if h > PI {
                        h - TAU
                    } else if h < -PI {
                        h + TAU
                    } else {
                        h
                    };
                    c.heading = heading;
                }
            }
            let share = c.age / c.life;
            c.position[0] += f64::from(rate_f * vx);
            c.position[2] += f64::from(rate_f * vz);
            if share < 0.1 || share > 0.899_999_98 {
                let s = if share < 0.1 { share } else { 1.0 - share };
                c.scale = [(s * c.size[0]) * 10.0, (s * c.size[1]) * 10.0, (s * c.size[2]) * 10.0];
            } else {
                for k in 0..3 {
                    c.scale[k] += unit(draw(&mut self.seed)) * 0.02 - 0.009_999_999_8;
                }
            }
            c.spin += c.turn;
            let dx = c.position[0] as f32 - self.centre[0] as f32;
            let dz = c.position[2] as f32 - self.centre[2] as f32;
            if !((dz * dz + dx * dx) <= self.reach * self.reach) {
                c.age = (c.life * 0.899_999_98).max(c.age);
            }
            let gone = c.age > c.life;
            self.list[i] = c;
            if gone {
                // The last takes its place and is not stepped this tick.
                self.list.swap_remove(i);
            }
            i += 1;
        }
    }
}

/// `sub_1400C83C0`: the angle that turns `a` nearest to `b`, from the
/// arc cosine of their dot product, the negative one when it is as near.
fn angle(a: [f32; 2], b: [f32; 2]) -> f32 {
    let dot = a[1] * b[1] + a[0] * b[0];
    let dot = if dot > -1.0 {
        if dot >= 1.0 { 1.0 } else { dot }
    } else {
        -1.0
    };
    let t = dot.acos();
    let (c, s) = (t.cos(), t.sin());
    let n = -t;
    let (cn, sn) = (n.cos(), n.sin());
    let by_n = (b[0] - (a[0] * cn - a[1] * sn)).abs() + (b[1] - (a[0] * sn + a[1] * cn)).abs();
    let by_t = (b[0] - (a[0] * c - a[1] * s)).abs() + (b[1] - (a[0] * s + a[1] * c)).abs();
    if by_n <= by_t { n } else { t }
}

/// How many clouds the sky asks for (`sub_1404EB4A0` -> `+88`): `(int)(rain
/// * 224 + 32)` (`sub_1404EB200`, `+48`), four times that times the first
/// tornado's scale (`+68`) when larger, at most 256. The original has no
/// least: less than none (rain below nothing, which the menu's request may
/// ask for) it takes for four thousand million and does not come back; here
/// it is none.
pub fn wanted(rain: f32, tornadoes: &[Tornado]) -> u32 {
    let base = (rain * 224.0 + 32.0) as i32;
    let k = tornadoes.first().map_or(0.0, |t| t.scale);
    let n = ((base as f32 * k) * 4.0) as i32;
    let n = if base > n { base } else { n };
    n.clamp(0, MOST) as u32
}

/// The flash of a strike (`game+1912`: `+0` the stroke, `+4` the strokes,
/// `+8` lit; `game+2696` its glow).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flash {
    pub stroke: u32,
    pub strokes: u32,
    pub lit: bool,
    pub glow: f32,
}

impl Default for Flash {
    /// Not lit. UNVERIFIED: `+0` and the glow are not set by the
    /// constructor (`sub_1401DC480`); the game object comes from an
    /// allocation of 764512 bytes that is not cleared, so a first flash
    /// of 15 strokes (and their 21 draws) at the world's start is possible
    /// on fresh zeroed pages; taken as over here.
    fn default() -> Self {
        Flash { stroke: STROKES, strokes: STROKES, lit: false, glow: 0.0 }
    }
}

impl Flash {
    /// A strike reaches this peer (event 120, `sub_1405FAE70`).
    pub fn strike(&mut self) {
        self.lit = true;
        self.glow = 1.0;
        self.stroke = 0;
    }

    /// The world step's part (0x1404F3E..: after the clouds' tick): each
    /// stroke draws `rand()` once for its light, and every fifth two more
    /// (`rand() % 3`, an angle); the glow fades and the flash goes out.
    pub fn step(&mut self, mut rand: impl FnMut() -> u32) {
        if self.stroke < self.strokes {
            let _ = rand();
            if self.stroke % 5 == 0 {
                let _ = rand() % 3;
                let _ = rand();
            }
            self.glow = 0.5;
            self.stroke += 1;
        }
        self.glow *= 0.850_000_02;
        if self.glow < 0.000_099_999_997 {
            self.lit = false;
        }
    }
}

/// A strike: where it comes from, and the vehicle's place that gets the
/// EMP when one was struck.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Strike {
    pub at: [f64; 3],
    pub emp: Option<[f64; 3]>,
}

/// The sky's lightning (`S` = `game+14104`: `+452` the countdown, `+476`
/// its generator, both 0 from `sub_1404EA6B0`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Lightning {
    pub countdown: u32,
    pub seed: u32,
    pub flash: Flash,
}

impl Lightning {
    /// The sky's tick, its lightning part (`sub_1404EB4A0`): `enabled` the
    /// host's `lightning` setting (`settings+79`), `rain` and `snow` the
    /// sample at the centre (`sub_1404EB200` `+4`, `+8`), `vehicles` the
    /// places (`L+496`) of the loaded vehicles in the manager's order.
    pub fn step(&mut self, enabled: bool, rain: f32, snow: f32, clouds: &[Cloud], centre: [f64; 3], vehicles: &[[f64; 3]]) -> Option<Strike> {
        if !(enabled && !self.flash.lit && rain > 0.800_000_01 && snow < 0.800_000_01) {
            return None;
        }
        if self.countdown != 0 {
            self.countdown -= 1;
            return None;
        }
        let far: Vec<[f64; 3]> = clouds
            .iter()
            .map(|c| c.position)
            .filter(|p| {
                (centre[0] - p[0]) * (centre[0] - p[0]) + (centre[1] - p[1]) * (centre[1] - p[1]) + (centre[2] - p[2]) * (centre[2] - p[2])
                    > NEAR2
            })
            .collect();
        let mut strike = None;
        if !far.is_empty() {
            let n = u32::from((far.len() as u16).wrapping_sub(1)) + 1;
            let k = (draw(&mut self.seed) % n) as u16;
            let mut at = far[usize::from(k)];
            let _ = draw(&mut self.seed);
            let high: Vec<[f64; 3]> = vehicles.iter().copied().filter(|v| v[1] > STRUCK_ABOVE).collect();
            let mut emp = None;
            if !high.is_empty() {
                let n = u32::from((high.len() as u16).wrapping_sub(1)) + 1;
                let k = (draw(&mut self.seed) % n) as u16;
                let v = high[usize::from(k)];
                let mut best = f32::MAX;
                for p in &far {
                    let d = ((p[1] - v[1]) * (p[1] - v[1]) + (p[0] - v[0]) * (p[0] - v[0]) + (p[2] - v[2]) * (p[2] - v[2])) as f32;
                    if best > d {
                        at = *p;
                        best = d;
                    }
                }
                emp = Some(v);
            }
            strike = Some(Strike { at, emp });
        }
        let ramp = (rain - 0.800_000_01) / 0.199_999_99;
        let ramp = if ramp > 0.0 {
            if ramp >= 1.0 { 1.0 } else { ramp }
        } else {
            0.0
        };
        let r = draw(&mut self.seed);
        self.countdown = (f32::from((r % 10801 + 3600) as u16) / (ramp * 4.0 + 1.0)) as i32 as u32;
        strike
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lcg(seed: &mut u32) -> f32 {
        unit(draw(seed))
    }

    /// A new cloud takes eleven draws in the original's order: the mesh,
    /// z, the height, x, three sizes, its life, the tilt, the spin and its
    /// rate (`sub_1401DD130`).
    #[test]
    fn a_cloud_is_made_from_eleven_draws() {
        let mut c = Clouds::new(29_718);
        c.wind = [0.05, -0.02];
        c.centre = [100.0, 0.0, -50.0];
        let made = c.make();
        let mut s = 29_718u32;
        let mesh = draw(&mut s) % 7;
        let z = f64::from(lcg(&mut s) * 6000.0 - 3000.0) - 50.0;
        let y = f64::from(lcg(&mut s) * 700.0 + 300.0);
        let x = f64::from(lcg(&mut s) * 6000.0 - 3000.0) + 100.0;
        assert_eq!(made.mesh as u32, mesh);
        assert_eq!(made.position, [x, y, z]);
        let least = (y / 100.0).powf(1.799_999_952_316_284) as f32;
        let most = (y / 100.0).min(8.0).powf(2.400_000_095_367_432) as f32;
        assert_eq!(made.size[0], lcg(&mut s) * (most - least) + least);
        for _ in 0..2 {
            lcg(&mut s);
        }
        assert_eq!(made.life, (lcg(&mut s) * (most - least) + least) * 1000.0);
        // The heading follows the wind, a half turn when it blows to -x.
        assert_eq!(made.heading, (-0.02f32 / 0.05).atan());
        for _ in 0..3 {
            lcg(&mut s);
        }
        assert_eq!(c.seed, s);
        assert!(made.age == 0.0 && made.scale == [0.0; 3]);
    }

    /// The sky asks for `(int)(rain * 224 + 32)` clouds, four times as many
    /// with a tornado, at most 256; the tick makes them up to that count.
    #[test]
    fn the_clouds_come_as_the_rain_asks() {
        assert_eq!(wanted(0.0, &[]), 32);
        assert_eq!(wanted(0.5, &[]), 144);
        assert_eq!(wanted(0.5, &[Tornado::new([0.0; 3])]), 256);
        assert_eq!(wanted(0.1, &[Tornado::new([0.0; 3])]), 216);
        for (rain, clouds) in [(-0.2, 0), (-1e30, 0), (f32::NEG_INFINITY, 0), (f32::NAN, 0), (1e30, 256)] {
            assert_eq!((wanted(rain, &[]), wanted(rain, &[Tornado::new([0.0; 3])])), (clouds, clouds), "{rain}");
        }
        let mut c = Clouds::new(1);
        c.wanted = 40;
        c.step(1, &[], [0.0; 3]);
        assert_eq!(c.list.len(), 40);
        // Those made in the corners, beyond 3000 m, are at once at 0.9 of
        // their life.
        assert!(c.list.iter().all(|k| k.age == 1.0 || k.age == k.life * 0.899_999_98));
        assert!(c.list.iter().all(|k| k.position[0].abs() <= 3000.0 && (300.0..=1000.0).contains(&k.position[1])));
    }

    /// Each tick a cloud drifts with the wind by `(0.1 + 0.4 rand01)` of it,
    /// two draws, and while young or old its size follows its age; in
    /// between three draws jitter it.
    #[test]
    fn a_cloud_drifts_with_the_wind() {
        let mut c = Clouds::new(5);
        c.wanted = 1;
        c.wind = [2.0, -1.0];
        c.step(1, &[], [0.0; 3]);
        c.list[0].position = [0.0, 500.0, 0.0];
        let before = c.list[0].clone();
        let mut s = c.seed;
        c.step(1, &[], [0.0; 3]);
        let after = &c.list[0];
        let vx = (lcg(&mut s) * 0.400_000_01 + 0.1) * 2.0;
        let vz = (lcg(&mut s) * 0.400_000_01 + 0.1) * -1.0;
        assert_eq!(after.position[0], before.position[0] + f64::from(vx));
        assert_eq!(after.position[2], before.position[2] + f64::from(vz));
        assert_eq!(after.age, 2.0);
        let share = 2.0 / after.life;
        assert!(share < 0.1);
        assert_eq!(after.scale[0], (share * after.size[0]) * 10.0);
        assert_eq!(c.seed, s, "young: no jitter draws");
    }

    /// A cloud that leaves the reach jumps to 0.9 of its life; one whose
    /// age passes its life goes, the last taking its place unstepped.
    #[test]
    fn clouds_go_when_old_or_far() {
        let mut c = Clouds::new(9);
        c.wanted = 3;
        c.step(1, &[], [0.0; 3]);
        c.list[0].age = c.list[0].life;
        c.list[1].position = [5000.0, 500.0, 0.0];
        c.list[1].age = 1.0;
        c.list[2].age = 7.0;
        c.step(1, &[], [0.0; 3]);
        assert_eq!(c.list.len(), 2);
        assert_eq!(c.list[0].age, 7.0, "the last moved in and was not stepped");
        assert_eq!(c.list[1].age, c.list[1].life * 0.899_999_98);
    }

    fn cloud_at(position: [f64; 3]) -> Cloud {
        Cloud { position, mesh: 0, scale: [0.0; 3], size: [1.0; 3], life: 1000.0, age: 0.0, heading: 0.0, tilt: 0.0, spin: 0.0, turn: 0.0 }
    }

    /// No strike without the setting, under a flash, below rain 0.8 or in
    /// snow; the countdown runs only while it could strike.
    #[test]
    fn lightning_wants_rain_and_its_setting() {
        let clouds = [cloud_at([1000.0, 500.0, 0.0])];
        let mut l = Lightning { countdown: 2, ..Lightning::default() };
        assert!(l.step(false, 1.0, 0.0, &clouds, [0.0; 3], &[]).is_none());
        assert!(l.step(true, 0.8, 0.0, &clouds, [0.0; 3], &[]).is_none());
        assert!(l.step(true, 1.0, 0.9, &clouds, [0.0; 3], &[]).is_none());
        assert_eq!(l.countdown, 2);
        l.flash.strike();
        assert!(l.step(true, 1.0, 0.0, &clouds, [0.0; 3], &[]).is_none());
        assert_eq!(l.countdown, 2);
        l.flash = Flash::default();
        assert!(l.step(true, 1.0, 0.0, &clouds, [0.0; 3], &[]).is_none());
        assert!(l.step(true, 1.0, 0.0, &clouds, [0.0; 3], &[]).is_none());
        assert_eq!(l.countdown, 0);
        let strike = l.step(true, 1.0, 0.0, &clouds, [0.0; 3], &[]).expect("a strike");
        assert_eq!(strike, Strike { at: [1000.0, 500.0, 0.0], emp: None });
    }

    /// The strike picks a far cloud with the sky's generator; a vehicle
    /// above 120 m draws it to the cloud nearest to it and gets the EMP;
    /// the countdown is `(rand % 10801 + 3600) / (1 + 4 ramp)`.
    #[test]
    fn lightning_strikes_the_high_vehicles() {
        let clouds = [cloud_at([10.0, 400.0, 0.0]), cloud_at([2000.0, 600.0, 0.0]), cloud_at([-2000.0, 600.0, 0.0])];
        let mut l = Lightning { seed: 77, ..Lightning::default() };
        let mut s = 77u32;
        let k = draw(&mut s) % 2;
        draw(&mut s);
        let strike = l.step(true, 0.9, 0.0, &clouds, [0.0; 3], &[[0.0, 50.0, 0.0]]).expect("a strike");
        assert_eq!(strike.at, clouds[1 + k as usize].position);
        assert_eq!(strike.emp, None, "a vehicle low down is not struck");
        let r = draw(&mut s);
        let ramp = (0.9f32 - 0.800_000_01) / 0.199_999_99;
        assert_eq!(l.countdown, (((r % 10801 + 3600) as u16) as f32 / (ramp * 4.0 + 1.0)) as u32);
        assert_eq!(l.seed, s);

        l.countdown = 0;
        let strike = l.step(true, 1.0, 0.0, &clouds, [0.0; 3], &[[0.0, 50.0, 0.0], [-1500.0, 200.0, 0.0]]).expect("a strike");
        assert_eq!(strike, Strike { at: clouds[2].position, emp: Some([-1500.0, 200.0, 0.0]) });
    }

    /// A flash: 15 strokes, each a draw of `rand()` and every fifth two
    /// more (21 in all); the glow fades by 0.85 a tick and the flash goes
    /// out under 1e-4.
    #[test]
    fn a_flash_draws_and_fades() {
        let mut f = Flash::default();
        let mut draws = 0;
        f.step(|| {
            draws += 1;
            0
        });
        assert_eq!(draws, 0);
        f.strike();
        let mut ticks = 0;
        while f.lit {
            f.step(|| {
                draws += 1;
                0
            });
            ticks += 1;
        }
        assert_eq!(draws, 21);
        let mut glow = 0.5f32 * 0.850_000_02;
        let mut n = 15;
        while glow >= 0.000_099_999_997 {
            glow *= 0.850_000_02;
            n += 1;
        }
        assert_eq!(ticks, n);
    }

    /// `sub_1400C83C0`: the signed angle from (0, 1) to a direction.
    #[test]
    fn the_angle_between_two_directions() {
        assert_eq!(angle([0.0, 1.0], [0.0, 1.0]), -0.0);
        assert!((angle([0.0, 1.0], [1.0, 0.0]) + PI / 2.0).abs() < 1e-6);
        assert!((angle([0.0, 1.0], [-1.0, 0.0]) - PI / 2.0).abs() < 1e-6);
    }
}
