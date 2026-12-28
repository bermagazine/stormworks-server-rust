//! The weather: the noise field the original slides over the world, the
//! menu's sliders that override it, the wind it blows at a place and the
//! wind it gives the waves (`reference/notes/weather_waves.md`, 1 to 3,
//! and `world_sensors.md`, 2).
//!
//! [`Weather`] is the original's weather object `W` (game+834976): what
//! is kept and how it moves each tick ([`Weather::tick`], 1.2), and what
//! it is at a place ([`Weather::sample`], 1.3). It is plain numbers and a
//! shared reference to the two noise textures, cheap to clone, and costs
//! nothing per tick but a few sines; a sample is eight bilinear texture
//! reads.
//!
//! The tornadoes (the storm list `W+120`, [`crate::tornado`]) raise the
//! rain, the fog and the wind round them and blow their own wind into a
//! sample taken "with storms", as the original's `sub_1401D81F0(.., 1)`.
//! Not here: the boxes that shelter bodies from the wind (`W+184`), whose
//! filler was not found.

use std::path::Path;
use std::sync::Arc;

use crate::logic::sensor::Field;
use crate::tornado::Tornado;

/// The original's slowest weather term goes round once in this many
/// ticks, 60 days (311040000.0 @0x1409AE188).
pub const CYCLE: u32 = 311_040_000;
/// What the clock's weather seed is multiplied by before the elapsed
/// ticks are added (0x128A).
const SEED_STRIDE: u32 = 4746;
/// The share of the gap a slider's current value closes each tick while
/// the weather does not step (0.01 @0x1409AD304).
pub const CHASE: f32 = 0.01;
/// The sea's waves are given at least this much wind, in the units of a
/// wind sample's vector (0.07, `sub_1404EB4A0`).
pub const WAVE_WIND_MIN: f32 = 0.07;
/// The waves' wind is the sample's vector times this (60.0).
pub const WAVE_WIND_SCALE: f32 = 60.0;
/// The Phillips amplitude the waves are always given (0x3851B717).
pub const WAVE_AMPLITUDE: f32 = 5.0e-5;
/// Event 138 is sent again when its wind moved by more than this.
pub const WAVE_PARAMS_EPSILON: f32 = 0.0005;
/// UNVERIFIED: where the original samples the weather for the waves is
/// the scene's camera (`scene+0xA70`), which a dedicated server never
/// moves from where it starts; the origin is taken.
pub const WAVE_SAMPLE_POINT: [f64; 3] = [0.0; 3];

/// A field with no weather in it, middling warm: what is answered while
/// there are no noise textures. UNVERIFIED as a stand-in: the original
/// answers all zeros then (a world it never runs without them).
pub const CALM_FIELD: Field = [0.5, 0.0, 0.0, 0.0, 0.0];

/// Where the weather's two noise textures are in the game's `rom` folder.
pub const NOISE_FILES: [&str; 2] = ["graphics/noise/weather_1.txtr", "graphics/noise/weather_2.txtr"];

/// The two RGBA noise textures `graphics/noise/weather_1.txtr` and
/// `weather_2.txtr`: square, a power of two on a side (256 in the game).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Noise {
    size: u32,
    first: Vec<u8>,
    second: Vec<u8>,
}

impl Noise {
    /// From the texels themselves, RGBA rows of `size` each. `None` when
    /// they do not fit or the size is not a power of two of at least 2.
    pub fn new(size: u32, first: Vec<u8>, second: Vec<u8>) -> Option<Self> {
        let need = (size as usize).checked_mul(size as usize)?.checked_mul(4)?;
        (size >= 2 && size.is_power_of_two() && first.len() == need && second.len() == need).then_some(Noise { size, first, second })
    }

    /// The texels of a `.txtr` file: "TXTR", then (as read from the
    /// game's files) the width and the height as u16 at 13 and 15, the
    /// size of the texels as u32 at 19, the texels from 23. UNVERIFIED:
    /// the header is read from the files, not from the game's loader.
    pub fn texels(file: &[u8]) -> Option<(u32, Vec<u8>)> {
        if file.get(..4)? != b"TXTR" {
            return None;
        }
        let u16_at = |at: usize| Some(u16::from_le_bytes(file.get(at..at + 2)?.try_into().ok()?));
        let (width, height) = (u32::from(u16_at(13)?), u32::from(u16_at(15)?));
        let bytes = u32::from_le_bytes(file.get(19..23)?.try_into().ok()?) as usize;
        if width != height || bytes != (width * height * 4) as usize {
            return None;
        }
        Some((width, file.get(23..23 + bytes)?.to_vec()))
    }

    /// Both textures from the game's files, a mod's in their place
    /// ([`NOISE_FILES`]; `sub_140542F70` asks with path kind 5). An
    /// error names every one that is missing or cannot be used; a world
    /// then has the calm weather of [`CALM_FIELD`].
    pub fn load(rom: &Path) -> Result<Self, String> {
        let read = |name: &str| {
            let path = crate::mods::file(rom, name);
            let file = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            Noise::texels(&file).ok_or_else(|| format!("{}: not a square RGBA texture", path.display()))
        };
        let ((a, first), (b, second)) = match (read(NOISE_FILES[0]), read(NOISE_FILES[1])) {
            (Ok(one), Ok(two)) => (one, two),
            (one, two) => return Err([one.err(), two.err()].into_iter().flatten().collect::<Vec<_>>().join("; ")),
        };
        if a != b {
            return Err(format!("the weather textures differ in size: {a} and {b}"));
        }
        Noise::new(a, first, second).ok_or_else(|| format!("weather textures of {a} texels a side cannot be used"))
    }

    pub fn size(&self) -> u32 {
        self.size
    }

    /// One pass of `sub_1401D5BA0`: R, G, B of a texture at (`x`, `y`)
    /// texels, bilinear, wrapped; along y first, then x.
    fn pass(&self, second: bool, x: f32, y: f32) -> [f32; 3] {
        let texels = if second { &self.second } else { &self.first };
        let n = self.size as i32;
        let (ix, iy) = ((x.floor() + 0.5).floor() as i32, (y.floor() + 0.5).floor() as i32);
        let (fx, fy) = (x - ix as f32, y - iy as f32);
        let wrap = |v: i32| v.rem_euclid(n) as usize;
        let (x0, x1, y0, y1) = (wrap(ix), wrap(ix.wrapping_add(1)), wrap(iy), wrap(iy.wrapping_add(1)));
        let n = n as usize;
        let at = |x: usize, y: usize, c: usize| f32::from(texels[4 * (x + n * y) + c]) / 255.0;
        std::array::from_fn(|c| {
            let near = at(x0, y0, c) + (at(x0, y1, c) - at(x0, y0, c)) * fy;
            let far = at(x1, y0, c) + (at(x1, y1, c) - at(x1, y0, c)) * fy;
            near + (far - near) * fx
        })
    }
}

/// The clock's part in the weather: `CL+4`, `CL+8`, `CL+16`, `CL+24` and
/// the length of a day.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Clock {
    /// Ticks since the server started (`CL+4`; not saved).
    pub elapsed: u32,
    /// The tick of the day (`CL+8`).
    pub day_tick: u32,
    /// Ticks in a day: 3600 for each minute a day lasts.
    pub day_ticks: u32,
    /// The month, 0 for January (`CL+16`).
    pub month: u32,
    /// The weather's seed (`CL+24`): the world's seed.
    pub seed: u32,
}

/// The three slow terms of the field (`W+172`, `+176`, `+180`): how far
/// the noise has slid, the season, the daylight.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Terms {
    pub drift: f32,
    pub season: f32,
    pub daylight: f32,
}

impl Terms {
    /// `sub_1401D71C0`, its first half.
    pub fn at(clock: Clock) -> Self {
        let drift = (clock.seed.wrapping_mul(SEED_STRIDE).wrapping_add(clock.elapsed) % CYCLE) as f32 / CYCLE as f32;
        let day = clock.day_tick as f32 / clock.day_ticks.max(1) as f32;
        let wave = |turn: f32, per: f32| 0.5 + 0.5 * (turn * per - std::f32::consts::FRAC_PI_2).sin();
        Terms { drift, season: wave(day + clock.month as f32, 0.571_198_7), daylight: wave(day, std::f32::consts::TAU) }
    }
}

/// The noise field at (`x`, `z`) (`sub_1401D5DB0`, `world_sensors.md`
/// 2.4): warmth, rain, fog, wind direction in radians, wind strength.
pub fn field(noise: &Noise, x: f32, z: f32, terms: Terms) -> Field {
    let n = noise.size as f32;
    let u = x / 256_000.0 + 0.5;
    let v = z / 256_000.0 + 0.5;
    let t = terms.drift;
    let (fine_x, fine_y) = ((u * 4.0 - t * 1000.0) * n, (t * 100.0 + v * 4.0) * n);
    let (coarse_x, coarse_y) = ((u * 4.0 - t * 100.0) * n, (t * 10.0 + v * 4.0) * n);
    let a = noise.pass(false, fine_x, fine_y);
    let b = noise.pass(true, fine_x, fine_y);
    let c = noise.pass(false, coarse_x, coarse_y);
    let d = noise.pass(true, coarse_x, coarse_y);
    let warmth = 1.0 - (v - 0.35).abs() * 6.0 + c[0] * a[0] + terms.daylight * 0.05 + terms.season * 0.475;
    [
        warmth.clamp(0.0, 1.0),
        ((c[1] * a[1] - 0.15) * 5.0).clamp(0.0, 1.0),
        (c[2] * a[2] * 3.0).clamp(0.0, 1.0),
        b[0] * std::f32::consts::TAU,
        (d[1] * b[1] * 4.0).clamp(0.0, 1.0),
    ]
}

/// The weather at a place as the original's `sub_1401D81F0` gives it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Sample {
    /// The field, the menu's overrides put in (rain, fog, direction,
    /// strength), and rain, fog and strength faded above 10 km.
    pub field: Field,
    /// The wind there, metres a second in the world, level.
    pub wind: [f32; 3],
    /// The wind's direction and speed as the waves take it: `(-sin a,
    /// cos a) * (strength * 0.3999 + 0.0001)` in (x, z), before the height
    /// fade of `field[4]`.
    pub flat: [f32; 2],
}

/// The weather object `W`, its sliders and the menu's two switches.
#[derive(Debug, Clone, Default)]
pub struct Weather {
    noise: Option<Arc<Noise>>,
    terms: Terms,
    /// Fog, rain and wind as they are now (`W+144`, `+152`, `+160`), and
    /// what the sliders want them to be (`+148`, `+156`, `+164`).
    pub fog: f32,
    pub rain: f32,
    pub wind: f32,
    pub fog_target: f32,
    pub rain_target: f32,
    pub wind_target: f32,
    /// The direction the menu sets (`W+168`), radians.
    pub direction: f32,
    /// `settings.override_weather` (+63): the sliders rule, not the field.
    /// Event 93 says the opposite ("stepping").
    pub override_weather: bool,
    /// `settings.override_wind` (+65): the direction is the menu's.
    pub override_wind: bool,
    /// The tornadoes (`W+120`), in their order; the session steps them.
    pub tornadoes: Vec<Tornado>,
}

impl Weather {
    pub fn new(noise: Option<Arc<Noise>>) -> Self {
        Weather { noise, ..Weather::default() }
    }

    pub fn has_noise(&self) -> bool {
        self.noise.is_some()
    }

    pub fn terms(&self) -> Terms {
        self.terms
    }

    /// One tick (`sub_1401D71C0`): the slow terms from the clock, and the
    /// sliders' values closing in on their targets while they rule.
    pub fn tick(&mut self, clock: Clock) {
        self.terms = Terms::at(clock);
        if self.override_weather {
            self.fog += (self.fog_target - self.fog) * CHASE;
            self.rain += (self.rain_target - self.rain) * CHASE;
            self.wind += (self.wind_target - self.wind) * CHASE;
        }
    }

    /// The field alone at a place, without the menu (what the temperature
    /// goes by, `world_sensors.md` 3.2).
    pub fn field(&self, x: f64, z: f64) -> Field {
        match &self.noise {
            Some(noise) => field(noise, x as f32, z as f32, self.terms),
            None => CALM_FIELD,
        }
    }

    /// The field with the menu's overrides put in: what the humidity and
    /// rain sensors and the wind go by, before the height.
    pub fn overridden(&self, x: f64, z: f64) -> Field {
        let mut f = self.field(x, z);
        if self.override_wind {
            f[3] = self.direction;
        }
        if self.override_weather {
            f[2] = self.fog;
            f[1] = self.rain;
            f[4] = self.wind;
        }
        f
    }

    /// The weather at a place with its tornadoes (`sub_1401D81F0(.., 1)`).
    pub fn sample(&self, at: [f64; 3]) -> Sample {
        self.sample_with(at, true)
    }

    /// The weather at a place (`sub_1401D81F0`); `storms` is its last
    /// argument: the tornadoes raise the rain, fog and strength of the
    /// field (before the menu's overrides, which win) and add their own
    /// wind to the wind (before the height's fade).
    pub fn sample_with(&self, at: [f64; 3], storms: bool) -> Sample {
        let mut f = self.field(at[0], at[2]);
        if storms {
            for t in &self.tornadoes {
                let v = t.raise(at);
                let max = |a: f32, b: f32| if a > b { a } else { b };
                f[1] = max(f[1], v);
                f[4] = max(f[4], v);
                f[2] = max(f[2], v * 0.2);
            }
        }
        if self.override_wind {
            f[3] = self.direction;
        }
        if self.override_weather {
            f[2] = self.fog;
            f[1] = self.rain;
            f[4] = self.wind;
        }
        let flat = flat(f[3], f[4]);
        let air = crate::flight::air::air(at[1]);
        let mut wind = [flat[0] * 100.0 * air, 0.0, flat[1] * 100.0 * air];
        if storms {
            for t in &self.tornadoes {
                let g = t.gust(at);
                wind = [g[0] + wind[0], g[1] + wind[1], g[2] + wind[2]];
            }
        }
        let fade = 1.0 - ((at[1] as f32) / 10_000.0).clamp(0.0, 1.0);
        f[1] *= fade;
        f[2] *= fade;
        f[4] *= fade;
        Sample { field: f, wind, flat }
    }

    /// The values returned by server.getWeather (sub_1401D81F0, a4 = 1,
    /// the tornadoes in): fog, rain, strength and warmth of the sample;
    /// the original snow value instead uses the unoverridden noise field
    /// through sub_1401D8090.
    pub fn addon_values(&self, at: [f64; 3]) -> [f32; 5] {
        let sample = self.sample(at);
        let field = self.field(at[0], at[2]);
        let kept = |value: f32| {
            if value > 0.0 {
                if value >= 1.0 { 1.0 } else { value }
            } else {
                0.0
            }
        };
        let rain = kept((field[1] - 0.4) / 0.6);
        let wind = kept((field[4] - 0.1) / 0.9);
        let blend = rain * 0.8 + wind * 0.2;
        let blend = blend * blend * blend;
        let warm = 30.0 - blend * 10.0;
        let altitude = (at[1] as f32).max(0.0);
        let temperature = (((-15.0 - blend * 15.0) - warm) * (1.0 - field[0]) + warm
            - (altitude / 1000.0) * 6.5)
            .max(-270.0);
        let snow = -temperature;
        let snow = if snow <= 0.0 {
            0.0
        } else if snow >= 5.0 {
            5.0
        } else {
            snow
        };
        let snow = snow / 5.0;
        [sample.field[2], sample.field[1], snow, sample.field[4], sample.field[0]]
    }

    /// The wind at a place, metres a second (`body+5248` of a body there,
    /// no shelter).
    pub fn wind_at(&self, at: [f64; 3]) -> [f32; 3] {
        self.sample(at).wind
    }

    /// What the menu's sliders send (request 42, event 90's first three):
    /// rain, fog, wind.
    pub fn set_targets(&mut self, rain: f32, fog: f32, wind: f32) {
        self.rain_target = rain;
        self.fog_target = fog;
        self.wind_target = wind;
    }

    /// Event 90's four values: rain, fog, wind targets, direction.
    pub fn event_90(&self) -> [f32; 4] {
        [self.rain_target, self.fog_target, self.wind_target, self.direction]
    }

    /// The wind and amplitude the sea's waves are to have (`sub_1404EB4A0`,
    /// `weather_waves.md` 2.1): event 138's values. The ocean's target
    /// wind is the first two times [`WAVE_WIND_SCALE`].
    pub fn wave_params(&self) -> [f32; 3] {
        let v = self.sample(WAVE_SAMPLE_POINT).flat;
        let length = (v[0] * v[0] + v[1] * v[1]).sqrt();
        let v = if length < WAVE_WIND_MIN {
            let unit = if length > 0.0 { [v[0] / length, v[1] / length] } else { [1.0, 0.0] };
            [unit[0] * WAVE_WIND_MIN, unit[1] * WAVE_WIND_MIN]
        } else {
            v
        };
        [v[0], v[1], WAVE_AMPLITUDE]
    }
}

/// The wind's direction times its speed in hundreds of m/s: toward
/// `(-sin a, cos a)` in (x, z), `(1, 0)` if that has no length.
fn flat(direction: f32, strength: f32) -> [f32; 2] {
    let (s, c) = direction.sin_cos();
    let (x, z) = (c * 0.0 - s, s * 0.0 + c);
    let length = (x * x + z * z).sqrt();
    let unit = if length > 0.0 { [x / length, z / length] } else { [1.0, 0.0] };
    let speed = strength * 0.3999 + 0.0001;
    [unit[0] * speed, unit[1] * speed]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-4
    }

    /// Textures of `size` texels a side, every texel `first` / `second`.
    fn even(size: u32, first: [u8; 4], second: [u8; 4]) -> Noise {
        let fill = |c: [u8; 4]| c.iter().copied().cycle().take((size * size * 4) as usize).collect();
        Noise::new(size, fill(first), fill(second)).unwrap()
    }

    #[test]
    fn the_slow_terms_follow_the_clock() {
        // Midnight in month 0: daylight 0; the season's sine at -pi/2.
        let t = Terms::at(Clock { elapsed: 0, day_tick: 0, day_ticks: 108_000, month: 0, seed: 0 });
        assert!(close(t.drift, 0.0) && close(t.daylight, 0.0) && close(t.season, 0.0), "{t:?}");
        // Noon: full daylight. Month 5 at noon: 0.5 + 0.5 sin(5.5 * 2pi/11 - pi/2) = 0.5 + 0.5 sin(pi/2) = 1.
        let t = Terms::at(Clock { elapsed: 0, day_tick: 54_000, day_ticks: 108_000, month: 5, seed: 0 });
        assert!(close(t.daylight, 1.0) && close(t.season, 1.0), "{t:?}");
        // The drift: (seed * 4746 + elapsed) mod 311040000, wrapping in
        // u32: seed 1000 and 60 ticks are 4746060 / 311040000.
        let t = Terms::at(Clock { elapsed: 60, day_tick: 0, day_ticks: 108_000, month: 0, seed: 1000 });
        assert!(close(t.drift, 4_746_060.0 / 311_040_000.0), "{t:?}");
        // 905 000 * 4746 = 4 295 130 000 wraps to 162 704; past the cycle it comes round.
        let t = Terms::at(Clock { elapsed: 0, day_tick: 0, day_ticks: 108_000, month: 0, seed: 905_000 });
        assert!(close(t.drift, 162_704.0 / 311_040_000.0), "{t:?}");
    }

    #[test]
    fn the_field_of_even_textures_is_worked_out_by_hand() {
        // Every texel of the first (R, G, B) = (102, 153, 51) /255 = (0.4, 0.6, 0.2),
        // of the second (0.8, 0.5, _): the passes give these whatever the place.
        let noise = even(4, [102, 153, 51, 255], [204, 128, 0, 255]);
        let terms = Terms { drift: 0.0, season: 0.2, daylight: 1.0 };
        // At z = 0: v = 0.5, |v - 0.35| * 6 = 0.9.
        let f = field(&noise, 1000.0, 0.0, terms);
        let (r1, g1, b1) = (0.4f32, 0.6f32, 0.2f32);
        let (r2, g2) = (0.8f32, 128.0f32 / 255.0);
        assert!(close(f[0], (1.0 - 0.9 + r1 * r1 + 0.05 + 0.2 * 0.475).clamp(0.0, 1.0)), "{f:?}");
        assert!(close(f[1], ((g1 * g1 - 0.15) * 5.0).clamp(0.0, 1.0)), "{f:?}");
        assert!(close(f[2], (b1 * b1 * 3.0).clamp(0.0, 1.0)), "{f:?}");
        assert!(close(f[3], r2 * std::f32::consts::TAU), "{f:?}");
        assert!(close(f[4], (g2 * g2 * 4.0).clamp(0.0, 1.0)), "{f:?}");
    }

    #[test]
    fn addon_weather_keeps_the_original_field_and_snow_formula() {
        let mut w = Weather::new(Some(Arc::new(even(4, [0, 0, 0, 255], [0, 0, 0, 255]))));
        w.override_weather = true;
        w.fog = 0.3;
        w.rain = 0.7;
        w.wind = 0.8;
        let got = w.addon_values([0.0, 1500.0, 0.0]);
        let expected = [0.255, 0.595, 1.0, 0.68, 0.1];
        for (actual, expected) in got.into_iter().zip(expected) {
            assert!(close(actual, expected), "got {got:?}, expected {expected:?}");
        }
    }

    #[test]
    fn a_pass_is_bilinear_and_wraps() {
        // A 2x2 texture whose R is 0 at x = 0 and 255 at x = 1: halfway
        // between it is a half, and past the edge it wraps back.
        let mut first = vec![0u8; 16];
        first[4] = 255; // (1, 0)
        first[12] = 255; // (1, 1)
        let noise = Noise::new(2, first, vec![0; 16]).unwrap();
        assert!(close(noise.pass(false, 0.5, 0.0)[0], 0.5));
        assert!(close(noise.pass(false, 1.25, 0.7)[0], 0.75));
        assert!(close(noise.pass(false, 2.5, 0.0)[0], noise.pass(false, 0.5, 0.0)[0]));
        assert!(close(noise.pass(false, -0.5, 3.0)[0], 0.5));
    }

    #[test]
    fn the_sliders_rule_while_the_weather_does_not_step() {
        let mut w = Weather::new(Some(Arc::new(even(4, [0, 0, 0, 255], [0, 0, 0, 255]))));
        w.set_targets(1.0, 0.5, 0.25);
        let clock = Clock { day_ticks: 108_000, ..Clock::default() };
        w.tick(clock);
        // Stepping: the targets wait, the field (calm here) rules.
        assert_eq!((w.rain, w.fog, w.wind), (0.0, 0.0, 0.0));
        assert_eq!(w.sample([0.0; 3]).field[1], 0.0);
        w.override_weather = true;
        w.tick(clock);
        assert!(close(w.rain, 0.01) && close(w.fog, 0.005) && close(w.wind, 0.0025));
        for _ in 0..1000 {
            w.tick(clock);
        }
        // 1 - 0.99^1001 of the way.
        assert!(close(w.rain, 1.0 - 0.99f32.powi(1001)), "{}", w.rain);
        let s = w.sample([0.0; 3]);
        assert!(close(s.field[1], w.rain) && close(s.field[2], w.fog) && close(s.field[4], w.wind));
        // Ten kilometres up there is none of it.
        let s = w.sample([0.0, 10_000.0, 0.0]);
        assert_eq!((s.field[1], s.field[2], s.field[4]), (0.0, 0.0, 0.0));
        assert_eq!(w.event_90(), [1.0, 0.5, 0.25, 0.0]);
    }

    #[test]
    fn the_wind_blows_where_the_direction_says() {
        let mut w = Weather::new(None);
        // Without textures it is calm: 0.01 m/s toward +z.
        assert!(close(w.wind_at([0.0; 3])[2], 0.01) && close(w.wind_at([0.0; 3])[0], 0.0));
        w.override_weather = true;
        w.wind = 1.0;
        w.override_wind = true;
        w.direction = std::f32::consts::FRAC_PI_2;
        // Full strength toward -x: (0.3999 + 0.0001) * 100 = 40 m/s.
        let v = w.wind_at([5.0, 0.0, 7.0]);
        assert!(close(v[0], -40.0) && close(v[1], 0.0) && v[2].abs() < 1e-4, "{v:?}");
        // A kilometre up: 40 * (1 - 0.022413793)^5.3595023 = 35.44.
        let v = w.wind_at([0.0, 1000.0, 0.0]);
        assert!((v[0] + 40.0 * (1.0f32 - 0.022_413_793).powf(5.359_502_3)).abs() < 1e-3, "{v:?}");
    }

    #[test]
    fn the_waves_get_at_least_a_breeze() {
        let mut w = Weather::new(None);
        // Calm: 0.0001 toward +z is lifted to 0.07 the same way.
        let p = w.wave_params();
        assert!(close(p[0], 0.0) && close(p[1], 0.07) && p[2] == 5.0e-5, "{p:?}");
        // A gale toward -x: (0.4, 0) * (-1, 0).
        w.override_weather = true;
        w.override_wind = true;
        w.wind = 1.0;
        w.direction = std::f32::consts::FRAC_PI_2;
        let p = w.wave_params();
        assert!(close(p[0], -0.4) && p[1].abs() < 1e-4, "{p:?}");
    }

    #[test]
    fn a_txtr_file_is_read() {
        let mut file = b"TXTR".to_vec();
        file.extend([3, 0, 0, 0, 2, 0, 0, 0, 0]);
        file.extend(2u16.to_le_bytes()); // 13: width
        file.extend(2u16.to_le_bytes()); // 15: height
        file.extend([1, 0]);
        file.extend(16u32.to_le_bytes()); // 19: bytes
        file.extend(0u8..16);
        file.extend([0, 0]);
        let (size, texels) = Noise::texels(&file).unwrap();
        assert_eq!((size, texels), (2, (0u8..16).collect::<Vec<_>>()));
        assert!(Noise::texels(b"TXTX").is_none());
    }

    /// Two original v1.15.26 captures of the same container: the three
    /// physics_flooder volumes in each initial state have exactly these
    /// f32 temperatures. The load happens one network tick before the
    /// first body-motion event (17633 and 1773), 66 and 35 ticks after the
    /// respective spawn requests. The captured scene starts at day_tick
    /// 54000, month 5, weather elapsed 0, with seed 29718; its first
    /// time-of-day packet gives day_tick = network_tick + 53998.
    #[test]
    fn the_original_containers_ambient_at_load_tick() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            return;
        };
        let noise = Arc::new(Noise::load(Path::new(&rom)).expect("the game's weather textures"));
        for (network_tick, x, expected_bits) in [
            (17_632u32, -1400.0, 0x4166_379a),
            (1_772u32, -2000.0, 0x416f_1412),
        ] {
            let mut weather = Weather::new(Some(noise.clone()));
            weather.tick(Clock {
                elapsed: network_tick - 2,
                day_tick: network_tick + 53_998,
                day_ticks: 108_000,
                month: 5,
                seed: 29_718,
            });
            let at = [x, 2.0, 3000.0];
            let got = crate::logic::sensor::temperature(weather.field(at[0], at[2]), 0.0, at);
            assert_eq!(
                got.to_bits(),
                expected_bits,
                "original class-24 volume temperature at load tick {network_tick}: got {got}"
            );
        }
    }

    /// Three original v1.15.26 loads (truth3-handshake): the f32 that
    /// `sub_1403C8E40` gave every class-24 volume of the recorded vehicle,
    /// the load's network tick and its grid origin. The day tick is the
    /// network tick + 53998 as the first time packet says; the elapsed
    /// counter (`CL+4`, the drift of `sub_1401D71C0`) is the network tick
    /// - 1. With the - 2 the day tick alone suggests, the tractor's and
    /// the mission boat's drift are still a f32 step (16 ticks of it at
    /// seed 29718) short: `(4746 seed + elapsed) as f32` is a tie there.
    #[test]
    fn the_load_temperature_goes_by_the_elapsed_counter() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            return;
        };
        let noise = Arc::new(Noise::load(Path::new(&rom)).expect("the game's weather textures"));
        let at_load = |tick: u32, elapsed: u32, at: [f64; 3]| {
            let mut weather = Weather::new(Some(noise.clone()));
            weather.tick(Clock { elapsed, day_tick: tick + 53_998, day_ticks: 108_000, month: 5, seed: 29_718 });
            crate::logic::sensor::temperature(weather.field(at[0], at[2]), 0.0, at)
        };
        for (scene, tick, at, original, one_short) in [
            ("preset_tractor_winch3", 17_021u32, [-7610.0, 16.86, 11275.0], 5.621_536_7f32, true),
            ("mission_zones_main_vehicle_2_float", 13_789, [-1000.0, 2.0, 3000.0], 14.145_228, true),
            ("container_float", 17_632, [-1400.0, 2.0, 3000.0], 14.388_575, false),
        ] {
            assert_eq!(at_load(tick, tick - 1, at).to_bits(), original.to_bits(), "{scene}");
            assert_eq!(at_load(tick, tick - 2, at).to_bits() != original.to_bits(), one_short, "{scene}");
        }
    }

    /// The game's own textures, when the tests are given its `rom`: they
    /// are read, and the field over them stays in its bounds.
    #[test]
    fn the_games_textures_are_read() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            return;
        };
        match Noise::load(Path::new(&rom)) {
            Ok(noise) => {
                let mut w = Weather::new(Some(Arc::new(noise)));
                w.tick(Clock { elapsed: 0, day_tick: 54_000, day_ticks: 108_000, month: 5, seed: 29_718 });
                let at = [[0.0, 0.0], [-7000.0, -16_000.0], [20_000.0, 5000.0]];
                let fields: Vec<Field> = at.iter().map(|p| w.field(p[0], p[1])).collect();
                for f in &fields {
                    assert!(f.iter().all(|v| v.is_finite()) && [0, 1, 2, 4].iter().all(|&i| (0.0..=1.0).contains(&f[i])), "{f:?}");
                }
                println!("physics: weather textures of {} texels read; seed 29718 at noon in June, field at {at:?}: {fields:?}", w.noise.as_ref().unwrap().size());
            }
            Err(e) => println!("physics: no weather textures in the rom ({e}): the weather is calm"),
        }
    }
}
