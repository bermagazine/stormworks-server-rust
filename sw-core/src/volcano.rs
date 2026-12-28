//! The volcanoes (`game+767416` of v1.15.33, 256-byte records;
//! `reference/notes/weather_waves.md` 5.5): one that is told to erupt
//! (event 115) rumbles for 1000 ticks, goes off as an explosion, and then
//! its hot cloud runs down the ground around it until it is out at
//! `eruption_radius`. What the cloud does to what it reaches is the
//! host's (`sub_1404C22F0`), as are the rocks thrown out meanwhile
//! (`sub_140547AD0`). The heat that is left makes smoke for half an hour.
//!
//! Every client runs its own copy by the same rules and draws it. Who joins
//! is told of them as they are, in event 65's fourth blob
//! (`sub_1404C06A0`).

use std::path::Path;

/// The noise the cloud's edge is ragged by.
pub const NOISE: &str = "graphics/noise/fractal_noise_0.txtr";
/// The magnitude of the explosion an eruption begins with.
pub const EXPLOSION: f32 = 50.0;
/// What a character takes a tick in the cloud (event 102).
pub const BURNS: f32 = 3.0;
/// The object a thrown rock is.
pub const ROCK: u32 = 70;

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Volcano {
    /// The tile it is on, in kilometres (x, z).
    pub tile: (i32, i32),
    pub position: [f64; 3],
    pub radius: f32,
    pub triggered: bool,
    pub erupting: bool,
    /// How far the eruption is, 0..1: the last tick's and this one's.
    pub progress: [f32; 2],
    pub heat: f32,
    pub rumble: f32,
    pub heightmap: Vec<u8>,
    /// Its extent in metres, y the height of a full texel.
    pub heightmap_size: [f32; 3],
    pub eruption_radius: f32,
    /// One that cannot erupt only smokes, for the eye alone.
    pub capable: bool,
    /// The clients' own: the particles over one that cannot erupt, their
    /// kind, offset and size.
    pub particles: [u8; 20],
    /// Ticks until the next rock (`+116`), not told or saved.
    pub rock_in: u32,
    ground: Option<Picture>,
    noise: Option<Picture>,
}

/// The red of a square picture.
#[derive(Debug, Clone, PartialEq)]
struct Picture {
    side: usize,
    red: Vec<u8>,
}

impl Picture {
    fn load(path: &Path) -> Option<Picture> {
        let (side, texels) = crate::weather::Noise::texels(&std::fs::read(path).ok()?)?;
        Some(Picture { side: side as usize, red: texels.into_iter().step_by(4).collect() })
    }

    /// A texel, 0..1; nothing past the last one, where the original reads
    /// on.
    fn at(&self, i: usize) -> f32 {
        f32::from(self.red.get(i).copied().unwrap_or(0)) / 255.0
    }
}

/// Reads what is left of a blob.
struct Bytes<'a>(&'a [u8]);

impl Bytes<'_> {
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let (head, rest) = self.0.split_first_chunk::<N>()?;
        self.0 = rest;
        Some(*head)
    }

    fn f32(&mut self) -> Option<f32> {
        self.take().map(f32::from_le_bytes)
    }
}

/// What a tick of a volcano comes to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    Quiet,
    /// It goes off now.
    Explodes,
    /// Its cloud runs: what it reaches is to be dealt with, then
    /// [`Volcano::settle`].
    Runs,
}

/// Something the air is foul from (the environment's list `+720`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Smoke {
    pub at: [f64; 3],
    pub strength: f32,
    pub radius: f32,
}

/// How foul the air is at a place, 0..1 (`sub_140276580`).
pub fn smoke_at(sources: &[Smoke], at: [f64; 3]) -> f32 {
    let mut most = 0.0f32;
    for s in sources {
        let d = [0, 1, 2].map(|k| at[k] - s.at[k]);
        let distance = (d[1] * d[1] + d[0] * d[0] + d[2] * d[2]).sqrt() as f32;
        most = most.max(s.strength / (distance / s.radius));
    }
    most.min(1.0)
}

fn unit(v: f32) -> f32 {
    v.max(0.0).min(1.0)
}

impl Volcano {
    fn read(b: &mut Bytes) -> Option<Volcano> {
        let mut v = Volcano { tile: (i32::from_le_bytes(b.take()?), i32::from_le_bytes(b.take()?)), ..Volcano::default() };
        for axis in &mut v.position {
            *axis = f64::from_le_bytes(b.take()?);
        }
        v.radius = b.f32()?;
        v.triggered = b.take::<1>()?[0] != 0;
        v.erupting = b.take::<1>()?[0] != 0;
        v.progress = [b.f32()?, b.f32()?];
        v.heat = b.f32()?;
        v.rumble = b.f32()?;
        let length = u16::from_le_bytes(b.take()?) as usize;
        let (name, rest) = b.0.split_at_checked(length)?;
        v.heightmap = name.to_vec();
        b.0 = rest;
        v.heightmap_size = [b.f32()?, b.f32()?, b.f32()?];
        v.eruption_radius = b.f32()?;
        v.capable = b.take::<1>()?[0] != 0;
        v.particles = b.take()?;
        Some(v)
    }

    fn write(&self, out: &mut Vec<u8>) {
        out.extend(self.tile.0.to_le_bytes());
        out.extend(self.tile.1.to_le_bytes());
        self.position.iter().for_each(|v| out.extend(v.to_le_bytes()));
        out.extend(self.radius.to_le_bytes());
        out.extend([u8::from(self.triggered), u8::from(self.erupting)]);
        for v in [self.progress[0], self.progress[1], self.heat, self.rumble] {
            out.extend(v.to_le_bytes());
        }
        out.extend((self.heightmap.len() as u16).to_le_bytes());
        out.extend(&self.heightmap);
        self.heightmap_size.iter().for_each(|v| out.extend(v.to_le_bytes()));
        out.extend(self.eruption_radius.to_le_bytes());
        out.push(u8::from(self.capable));
        out.extend(self.particles);
    }

    /// The volcanoes of a world from event 65's fourth blob; `None` when it
    /// does not read.
    pub fn read_blob(blob: &[u8]) -> Option<Vec<Volcano>> {
        let mut b = Bytes(blob);
        let n = u16::from_le_bytes(b.take()?);
        let list = (0..n).map(|_| Volcano::read(&mut b)).collect::<Option<Vec<_>>>()?;
        b.0.is_empty().then_some(list)
    }

    pub fn write_blob(list: &[Volcano]) -> Vec<u8> {
        let mut out = (list.len() as u16).to_le_bytes().to_vec();
        list.iter().for_each(|v| v.write(&mut out));
        out
    }

    /// The nearest of them to a place, the first of those as near
    /// (`sub_1405F9AD0`).
    pub fn nearest(list: &[Volcano], at: [f64; 3]) -> Option<usize> {
        let mut best = (f64::MAX, None);
        for (k, v) in list.iter().enumerate() {
            let d = [0, 1, 2].map(|i| v.position[i] - at[i]);
            let far = d[1] * d[1] + d[0] * d[0] + d[2] * d[2];
            if best.0 > far {
                best = (far, Some(k));
            }
        }
        best.1
    }

    /// Event 115 for its tile (`sub_14064F2B0`): the rumble begins, unless
    /// it is at it already.
    pub fn trigger(&mut self) {
        if !self.triggered && !self.erupting {
            self.triggered = true;
            self.progress = [0.0; 2];
        }
    }

    /// The ground's and the noise's pictures (`sub_1404C0440`), wanted by
    /// one that erupts only. Without them the ground is flat at 0, as
    /// without a heightmap in the original, and the cloud's edge round.
    pub fn load(&mut self, rom: Option<&Path>) {
        if let Some(rom) = rom.filter(|_| self.ground.is_none()) {
            self.ground = std::str::from_utf8(&self.heightmap).ok().and_then(|name| Picture::load(&crate::mods::file(rom, name)));
            self.noise = Picture::load(&crate::mods::file(rom, NOISE));
        }
    }

    pub fn is_loaded(&self) -> bool {
        self.ground.is_some() || self.noise.is_some()
    }

    /// Its tick (`sub_1404C0EF0`).
    pub fn tick(&mut self) -> Stage {
        if !self.capable {
            self.heat = 0.2;
            return Stage::Quiet;
        }
        if self.triggered {
            self.rumble += 0.001;
            let off = self.rumble >= 1.0;
            if off {
                (self.triggered, self.erupting) = (false, true);
            }
            self.settle_rest();
            return if off { Stage::Explodes } else { Stage::Quiet };
        }
        if self.erupting {
            let was = self.progress[1];
            self.heat += was * 0.001;
            self.progress = [was, 0.640_000_05 / self.eruption_radius + was];
            return Stage::Runs;
        }
        self.rumble -= 0.005;
        self.settle_rest();
        Stage::Quiet
    }

    /// The rest of the tick of one whose cloud runs.
    pub fn settle(&mut self) {
        if self.progress[1] > 1.0 {
            (self.triggered, self.erupting) = (false, false);
            self.progress = [0.0; 2];
        }
        self.rumble = 1.0 - self.progress[1];
        self.rock_in = self.rock_in.saturating_sub(1);
        self.settle_rest();
    }

    fn settle_rest(&mut self) {
        self.rumble = unit(self.rumble);
        if self.heat > 0.0 {
            self.heat = unit(self.heat - 0.00001);
        }
    }

    /// The smoke over it; none over one that cannot erupt.
    pub fn smoke(&self) -> Option<Smoke> {
        (self.capable && self.heat > 0.0).then(|| Smoke { at: self.position, strength: self.heat * self.heat, radius: self.eruption_radius * 0.5 })
    }

    /// How far out something may be in the cloud (`sub_1404C22F0`).
    pub fn reach(&self) -> f32 {
        (self.eruption_radius - 10.0) * self.progress[1] + 10.0
    }

    /// The ground's height at a place by the heightmap (`sub_1404C2EC0`).
    fn ground(&self, at: [f64; 3]) -> f32 {
        let Some(map) = self.ground.as_ref().filter(|m| m.side != 0) else { return 0.0 };
        let along = |tile: i32, size: f32, v: f64| {
            let (middle, half) = (f64::from(tile) * 1000.0, f64::from(size * 0.5));
            let (low, high) = (middle - half, middle + half);
            map.side as f32 * (((v - low) / (high - low)).max(0.0).min(1.0) as f32)
        };
        let (x, z) = (along(self.tile.0, self.heightmap_size[0], at[0]), along(self.tile.1, self.heightmap_size[2], at[2]));
        let whole = |v: f32| (v.floor() + 0.5).floor().max(0.0) as usize;
        let (x0, z0) = (whole(x), whole(z));
        let (fx, fz) = (x - x0 as f32, z - z0 as f32);
        let x1 = (x0 + 1) % map.side;
        let row = |z: usize| map.at(z * map.side + x0) * (1.0 - fx) + map.at(z * map.side + x1) * fx;
        (row(z0) * (1.0 - fz) + row((z0 + 1) % map.side) * fz) * self.heightmap_size[1]
    }

    /// How far the cloud's edge is out in a direction, by the noise round
    /// the volcano (x, z of a unit vector).
    fn edge(&self, toward: [f32; 2]) -> f32 {
        let progress = self.progress[1];
        let noise = self.noise.as_ref().map_or(0.0, |n| {
            let w = n.side as f32;
            let a = ((toward[0].atan2(toward[1]) / 3.141_592_7 + 2.0) * w) % w;
            let i = (a.floor() + 0.5).floor() as usize;
            let f = a - i as f32;
            n.at(i) * (1.0 - f) + n.at((i + 1) % n.side) * f
        });
        (progress - (noise * (progress * 4.0).min(1.0)) * 0.2) * (self.eruption_radius - 10.0) + 10.0
    }

    /// How thick the cloud is at a place, 0..1 (`sub_1404C1F90`).
    pub fn thickness(&self, at: [f64; 3]) -> f32 {
        if !self.erupting {
            return 0.0;
        }
        let (dx, dz) = (self.position[0] - at[0], self.position[2] - at[2]);
        let distance = (dz * dz + dx * dx).sqrt() as f32;
        let (x, z) = ((at[0] - self.position[0]) as f32, (at[2] - self.position[2]) as f32);
        let l = (z * z + x * x).sqrt();
        let edge = self.edge(if l <= 0.0 { [1.0, 0.0] } else { [x / l, z / l] });
        let y = at[1] as f32;
        let top = self.ground(at) + (self.position[1] as f32 + 100.0) * 0.25 - 10.0;
        let over = 1.0 - unit((y - top) / (top + 50.0 - top));
        let under = unit((y + 10.0) / 10.0);
        let (near, far) = (edge + 2.0, edge + 500.0);
        let out = 1.0 - unit((distance - near) / (far - near));
        let ends = unit((self.progress[1] - 0.7) / 0.3).powf(5.0);
        (1.0 - ends) * (over * under) * out
    }

    /// What the cloud does to a thing in its middle there: nothing, or how
    /// hard it takes hold of it, 1 where it burns too (`sub_1404C22F0`).
    pub fn hold(&self, at: [f64; 3]) -> f32 {
        unit((self.thickness(at) - 0.9) / 0.100_000_024).powf(10.0)
    }

    /// The push of that on a body, for the next step.
    pub fn push(&self, at: [f64; 3], hold: f32) -> [f32; 3] {
        let d = [(at[0] - self.position[0]) as f32, -0.25, (at[2] - self.position[2]) as f32];
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        d.map(|v| (v / l * hold) * 400.0)
    }
}

/// A rock an erupting volcano throws out (`sub_140547AD0`).
#[derive(Debug, Clone, PartialEq)]
pub struct Rock {
    pub at: [f64; 3],
    pub size: f32,
    /// The push it gets for its first step, and where on its box, as a
    /// part of the half extents.
    pub push: [f32; 3],
    pub on: [f32; 3],
}

impl Volcano {
    /// The rock of this tick, after its own tick, when one is due; the
    /// draws in the original's order.
    pub fn rock(&mut self, mut rand: impl FnMut() -> u32) -> Option<Rock> {
        if !self.erupting || self.rock_in != 0 {
            return None;
        }
        let left = unit(1.0 - self.progress[1]);
        let n = ((1.0 - left) * 30.0 + 15.0) as i32 as u16;
        self.rock_in = u32::from(n.wrapping_add((rand() % u32::from(3 * n - n)) as u16));
        let mut part = || rand() as f32 / 32767.0;
        let z = part() * 1.4 - 0.7;
        let x = part() * 1.4 - 0.7;
        let l = (x * x + 1.0 + z * z).sqrt();
        let up = [x / l, 1.0 / l, z / l];
        // Thrown from the crater's rim, not from above it.
        let at = [
            f64::from(up[0] * self.radius) * 0.8 + self.position[0],
            f64::from(self.radius * 0.0) * 0.8 + self.position[1],
            f64::from(up[2] * self.radius) * 0.8 + self.position[2],
        ];
        let size = part() * (left.max(0.25) - 0.25) + 0.25;
        let mut either = || {
            let v = part();
            v + v - 1.0
        };
        let (z, y, x) = (either(), either(), either());
        let speed = {
            let v = part();
            v + v + 2.0
        };
        let push = [0, 1, 2].map(|k| size * (speed * up[k]) * left * 1_000_000.0);
        Some(Rock { at, size, push, on: [x, y, z] })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn volcano() -> Volcano {
        Volcano { tile: (3, -7), position: [100.0, 40.0, -200.0], radius: 10.0, eruption_radius: 1000.0, capable: true, ..Volcano::default() }
    }

    /// One tick as the host has it.
    fn turn(v: &mut Volcano) -> Stage {
        let stage = v.tick();
        if stage == Stage::Runs {
            v.settle();
        }
        stage
    }

    #[test]
    fn the_blob_reads_back() {
        let named = Volcano { heightmap: b"data/map.png".to_vec(), heightmap_size: [1000.0, 80.0, 900.0], ..volcano() };
        let list = [named, Volcano { particles: [7; 20], capable: false, ..volcano() }];
        let blob = Volcano::write_blob(&list);
        assert_eq!(blob.len(), 2 + 2 * 93 + 12);
        assert_eq!(Volcano::read_blob(&blob).unwrap(), list);
        assert_eq!(Volcano::read_blob(&blob[..blob.len() - 1]), None);
        assert_eq!(Volcano::read_blob(&[0, 0]), Some(Vec::new()));
    }

    #[test]
    fn the_first_of_the_nearest_is_taken() {
        let at = |x: f64| Volcano { position: [x, 0.0, 0.0], ..volcano() };
        assert_eq!(Volcano::nearest(&[at(50.0), at(-10.0), at(10.0)], [0.0; 3]), Some(1));
        assert_eq!(Volcano::nearest(&[], [0.0; 3]), None);
        // No place is near to none.
        assert_eq!(Volcano::nearest(&[at(50.0)], [f64::NAN, 0.0, 0.0]), None);
    }

    #[test]
    fn an_eruption_rumbles_goes_off_and_runs_out() {
        let mut v = volcano();
        assert_eq!((turn(&mut v), v.heat, v.rumble, v.smoke()), (Stage::Quiet, 0.0, 0.0, None));
        v.trigger();
        let before = (1..).find(|_| turn(&mut v) == Stage::Explodes).unwrap();
        // 0.001 at a time in f32.
        assert!((1000..=1001).contains(&before), "{before}");
        assert!(v.erupting && !v.triggered);
        // Told again meanwhile it goes on as it was.
        for _ in 0..100 {
            assert_eq!(turn(&mut v), Stage::Runs);
        }
        let was = v.progress;
        v.trigger();
        assert_eq!((v.triggered, v.progress), (false, was));
        // 1000 m at 0.64 m a tick, the last tick past the end.
        let after = (101..).find(|_| turn(&mut v) == Stage::Runs && !v.erupting).unwrap();
        assert!((1562..=1564).contains(&after), "{after}");
        assert_eq!((v.progress, v.rumble), ([0.0; 2], 1.0));
        // The heat: a thousandth of the progress a tick less what cools,
        // about 0.78 of one, and with it the smoke for a long time.
        assert!(v.heat > 0.7 && v.heat < 0.8, "{}", v.heat);
        let smoke = v.smoke().unwrap();
        assert_eq!((smoke.at, smoke.radius, smoke.strength), (v.position, 500.0, v.heat * v.heat));
        let cold = (1..).find(|_| turn(&mut v) == Stage::Quiet && v.heat == 0.0).unwrap();
        assert!(cold > 70_000 && cold < 80_000, "{cold}");
        assert_eq!((v.rumble, v.smoke()), (0.0, None));
    }

    /// One that cannot erupt is warm and nothing else, whatever it is told.
    #[test]
    fn one_that_cannot_erupt_only_smokes_for_the_eye() {
        let mut v = Volcano { capable: false, ..volcano() };
        v.trigger();
        for _ in 0..2000 {
            assert_eq!(turn(&mut v), Stage::Quiet);
        }
        assert_eq!((v.heat, v.smoke(), v.erupting), (0.2, None, false));
    }

    /// The cloud over flat ground without the noise: its edge at half of
    /// the way is 505 m out, thick to 2 m past it and gone 500 m past,
    /// thin over 25 to 75 m (a quarter of the crater's height and 100,
    /// less 10) and under the sea.
    #[test]
    fn the_cloud_is_thick_to_its_edge() {
        let mut v = volcano();
        v.progress = [0.5; 2];
        let at = |x: f64, y: f64| [100.0 + x, y, -200.0];
        assert_eq!(v.thickness(at(300.0, 10.0)), 0.0, "it is not erupting");
        v.erupting = true;
        assert_eq!(v.reach(), 505.0);
        assert_eq!((v.thickness(at(500.0, 10.0)), v.hold(at(500.0, 10.0))), (1.0, 1.0));
        assert!((v.thickness(at(754.0, 10.0)) - 0.504).abs() < 0.001);
        assert_eq!((v.thickness(at(1006.0, 10.0)), v.hold(at(754.0, 10.0))), (0.0, 0.0));
        assert_eq!((v.thickness(at(300.0, 25.0)), v.thickness(at(300.0, 75.0))), (1.0, 0.0));
        assert_eq!((v.thickness(at(300.0, -5.0)), v.thickness(at(300.0, -10.0))), (0.5, 0.0));
        // Away from the crater and a little down, 400 at the most.
        let push = v.push(at(300.0, 10.0), 1.0);
        assert!((push[0] - 400.0).abs() < 0.01 && push[1] < 0.0 && push[1] > -0.4 && push[2] == 0.0, "{push:?}");
        // It thins out over the last of its way.
        v.progress = [1.0; 2];
        assert_eq!(v.thickness(at(300.0, 10.0)), 0.0);
    }

    /// The rocks: the first at once, then after 15 to 44 ticks, later ones
    /// smaller, slower and rarer.
    #[test]
    fn an_erupting_volcano_throws_rocks() {
        let mut v = volcano();
        assert_eq!(v.rock(|| 0), None);
        v.erupting = true;
        v.progress = [0.0; 2];
        let mut draws = [31, 16383, 16383, 32767, 0, 16383, 32767, 32767].into_iter();
        let rock = v.rock(|| draws.next().unwrap()).unwrap();
        assert!(draws.next().is_none());
        assert_eq!((v.rock_in, rock.size), (16, 1.0));
        // Nearly straight up from the middle of the crater, at 4 of 2..4.
        assert!((rock.at[0] - v.position[0]).abs() < 0.001 && rock.at[1] == v.position[1], "{:?}", rock.at);
        assert!((rock.push[1] - 4_000_000.0).abs() < 10.0 && rock.push[0].abs() < 200.0, "{:?}", rock.push);
        assert!(rock.on[2] == -1.0 && rock.on[1].abs() < 0.001 && rock.on[0] == 1.0, "{:?}", rock.on);
        assert_eq!(v.rock(|| 0), None);
        (v.rock_in, v.progress) = (0, [1.0; 2]);
        let last = v.rock(|| 32767).unwrap();
        assert_eq!((last.size, last.push, v.rock_in), (0.25, [0.0; 3], 45 + 32767 % 90));
    }

    /// The heightmap lies over the tile's box and is read between its
    /// texels.
    #[test]
    fn the_ground_and_the_noise_are_the_pictures() {
        let side = 4usize;
        let ground = Picture { side, red: (0..16).map(|i| if i == 5 { 255 } else { 0 }).collect() };
        let v = Volcano { tile: (0, -8), heightmap_size: [1000.0, 80.0, 1000.0], ground: Some(ground), ..volcano() };
        // Texel (1, 1) is a quarter of the way along the tile's box.
        assert_eq!(v.ground([-250.0, 0.0, -8250.0]), 80.0);
        assert_eq!(v.ground([-125.0, 0.0, -8250.0]), 40.0);
        assert_eq!(v.ground([0.0, 0.0, -8250.0]), 0.0);
        // The noise takes a fifth of the way off the edge at the most, from
        // a quarter of the eruption on.
        let noise = Picture { side: 2, red: vec![255; 4] };
        let v = Volcano { noise: Some(noise), progress: [0.5; 2], ..volcano() };
        assert!((v.edge([1.0, 0.0]) - (0.3 * 990.0 + 10.0)).abs() < 0.001);
    }

    #[test]
    fn smoke_thins_with_the_distance_and_never_passes_one() {
        let s = [Smoke { at: [0.0; 3], strength: 0.5, radius: 500.0 }, Smoke { at: [5000.0, 0.0, 0.0], strength: 0.1, radius: 500.0 }];
        assert_eq!(smoke_at(&s, [1000.0, 0.0, 0.0]), 0.25);
        assert_eq!(smoke_at(&s, [10.0, 0.0, 0.0]), 1.0);
        assert_eq!(smoke_at(&[], [0.0; 3]), 0.0);
    }

    /// The original's volcano of tile (-28, -16) told to erupt in its tick
    /// 260, and four floating blocks around it, looked at every sixteenth
    /// tick: where they were from its crater, and whether a contact burnt
    /// them there (the lab's run of v1.15.33). They bob: the cloud burns
    /// only what is above the sea's level.
    #[test]
    fn the_cloud_reaches_what_it_reached_in_the_original() {
        let Some(rom) = std::env::var_os("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut v = Volcano {
            tile: (-28, -16),
            position: [-27718.132721, 0.614409, -16341.245911],
            radius: 10.0,
            eruption_radius: 1000.0,
            capable: true,
            heightmap_size: [3000.0, 300.0, 3000.0],
            heightmap: b"graphics/effects/height_maps_underwater/0_7_height_map.txtr".to_vec(),
            ..Volcano::default()
        };
        v.trigger();
        v.load(Some(Path::new(&rom)));
        assert!(v.ground.is_some() && v.noise.is_some());
        let looks = [
            (1801, [0.8, -0.09, 300.3], false),
            (1817, [0.8, -0.06, 300.4], false),
            (1849, [0.9, 0.04, 300.9], true),
            (1865, [0.9, 0.07, 301.4], true),
            (1881, [0.9, 0.08, 302.0], true),
            (1897, [0.9, 0.14, 302.9], true),
            (1913, [0.9, 0.10, 303.8], true),
            (1929, [0.8, -0.10, 304.7], false),
            (1945, [0.8, -0.43, 305.7], false),
            (1961, [0.8, -0.77, 306.6], false),
            (1977, [0.8, -0.83, 307.3], false),
            (1993, [0.8, -0.68, 308.0], false),
            (2009, [0.8, -0.50, 308.6], false),
            (2025, [0.9, -0.42, 309.1], false),
            (2041, [1.0, -0.48, 309.6], false),
            (2057, [1.1, -0.56, 310.0], false),
            (2073, [1.2, -0.46, 310.4], false),
            (2089, [1.3, -0.21, 310.7], false),
            (2105, [1.3, 0.08, 311.0], true),
            (2121, [1.4, 0.27, 311.5], true),
            (2137, [1.5, 0.18, 312.1], true),
            (2169, [1.5, -0.11, 313.8], false),
            (2185, [1.4, -0.10, 314.6], false),
            (2217, [1.4, 0.01, 316.4], true),
            (2249, [1.4, -0.10, 318.5], false),
            (2265, [1.4, -0.19, 319.5], false),
            (2281, [1.4, -0.25, 320.5], false),
            (1897, [-417.3, -0.14, 0.3], false),
            (1929, [-417.1, 0.09, 0.3], false),
            (1945, [-417.0, 0.13, 0.3], false),
            (1961, [-417.0, 0.15, 0.3], false),
            (1977, [-417.0, 0.16, 0.3], false),
            (1993, [-416.9, 0.09, 0.3], false),
            (2009, [-417.0, -0.04, 0.3], false),
            (2025, [-417.0, -0.17, 0.3], false),
            (2041, [-417.0, -0.27, 0.3], false),
            (2057, [-417.0, -0.29, 0.3], false),
            (2073, [-417.0, -0.30, 0.4], false),
            (2089, [-417.0, -0.34, 0.4], false),
            (2105, [-416.9, -0.42, 0.4], false),
            (2121, [-416.9, -0.52, 0.4], false),
            (2137, [-416.9, -0.55, 0.4], false),
            (2153, [-416.8, -0.47, 0.4], false),
            (2169, [-416.7, -0.35, 0.4], false),
            (2185, [-416.6, -0.23, 0.4], false),
            (2201, [-416.5, -0.16, 0.4], false),
            (2217, [-416.5, -0.13, 0.4], false),
            (2233, [-416.5, -0.05, 0.3], false),
            (2249, [-416.7, 0.03, 0.3], true),
            (2265, [-417.1, 0.11, 0.3], true),
            (2281, [-417.6, 0.14, 0.3], true),
            (2297, [-418.4, 0.14, 0.3], true),
            (2313, [-419.3, 0.13, 0.3], true),
            (2329, [-420.3, 0.08, 0.3], true),
            (2361, [-422.7, -0.06, 0.2], false),
            (2105, [1.9, -0.07, 600.6], false),
            (2137, [2.0, 0.04, 600.6], false),
            (2153, [2.0, 0.07, 600.6], false),
            (2169, [2.0, 0.04, 600.6], false),
            (2185, [2.0, -0.04, 600.6], false),
            (2201, [2.0, -0.17, 600.6], false),
            (2217, [2.0, -0.25, 600.6], false),
            (2233, [2.0, -0.28, 600.6], false),
            (2249, [2.0, -0.28, 600.6], false),
            (2265, [2.0, -0.28, 600.6], false),
            (2281, [2.0, -0.32, 600.5], false),
            (2297, [2.1, -0.34, 600.5], false),
            (2313, [2.1, -0.29, 600.5], false),
            (2329, [2.2, -0.19, 600.4], false),
            (2345, [2.3, -0.06, 600.4], false),
            (2361, [2.3, 0.05, 600.5], true),
            (2393, [2.4, -0.16, 601.4], false),
            (2409, [2.4, -0.29, 601.9], false),
            (2425, [2.5, -0.32, 602.3], false),
            (2441, [2.5, -0.24, 602.7], false),
            (2457, [2.5, -0.16, 603.1], false),
            (2473, [2.6, -0.13, 603.6], false),
            (2489, [2.6, -0.11, 604.0], false),
            (2505, [2.6, -0.06, 604.4], false),
            (2521, [2.7, 0.04, 604.9], false),
            (2537, [2.7, 0.09, 605.4], false),
            (2553, [2.7, -0.04, 606.0], false),
            (1929, [638.6, 0.09, 1.3], false),
            (1945, [639.3, 0.24, 1.3], false),
            (1961, [639.9, 0.10, 1.3], false),
            (1977, [640.4, -0.06, 1.3], false),
            (2009, [641.2, 0.16, 1.4], false),
            (2025, [641.5, 0.24, 1.4], false),
            (2041, [641.8, 0.09, 1.5], false),
            (2057, [642.0, -0.29, 1.5], false),
            (2073, [642.3, -0.57, 1.6], false),
            (2089, [642.5, -0.64, 1.6], false),
            (2105, [642.7, -0.53, 1.7], false),
            (2121, [643.0, -0.33, 1.8], false),
            (2137, [643.2, -0.34, 1.8], false),
            (2153, [643.4, -0.50, 1.8], false),
            (2169, [643.6, -0.61, 1.9], false),
            (2185, [643.9, -0.57, 1.9], false),
            (2201, [644.1, -0.33, 1.9], false),
            (2217, [644.3, -0.04, 2.0], false),
            (2233, [644.5, 0.08, 2.0], false),
            (2249, [644.7, 0.05, 2.0], false),
            (2265, [644.8, -0.04, 2.0], false),
            (2281, [644.9, -0.07, 2.0], false),
            (2297, [645.0, 0.10, 2.0], false),
            (2313, [645.1, 0.29, 2.0], false),
            (2329, [645.1, 0.31, 2.0], false),
            (2345, [645.1, 0.13, 2.0], false),
        ];
        let mut wrong = Vec::new();
        for tick in 261..2600 {
            if v.tick() == Stage::Runs {
                for &(_, d, burnt) in looks.iter().filter(|l| l.0 == tick) {
                    let hold = v.hold([v.position[0] + d[0], d[1], v.position[2] + d[2]]);
                    if (hold >= 1.0) != burnt {
                        wrong.push((tick, d, burnt, hold));
                    }
                }
                v.settle();
            }
        }
        assert!(wrong.is_empty(), "{wrong:?}");
    }
}
