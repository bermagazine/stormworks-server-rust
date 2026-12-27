//! The server's weather and sea (`reference/notes/weather_waves.md`):
//! the weather object of `sw_core::weather` stepped with the game's
//! clock, the menu's sliders and switches applied to it as the original's
//! clients apply the events they cause, the wind it gives the waves sent
//! to the clients as event 138 when it changed. The sea's waves
//! (`sw_core::waves`) are the physics' (`crate::physics::Physics::set_sea`),
//! driven by [`Sky::wave_params`] each tick.
//!
//! Each tick costs a few sines and one weather sample.

use std::path::Path;
use std::sync::Arc;

use sw_core::weather::{Clock, Noise, Weather, NOISE_FILES, WAVE_PARAMS_EPSILON};

/// Where in event 135 (the menu's switches) `override_weather` and
/// `override_wind` are (`s2c_bulk_init_events.md`, appendix).
const SWITCH_OVERRIDE_WEATHER: usize = 29;
const SWITCH_OVERRIDE_WIND: usize = 31;

/// The weather of a world.
#[derive(Debug)]
pub struct Sky {
    pub weather: Weather,
    /// What clients were last told of the waves (event 138, `S+456..`).
    told: [f32; 3],
    /// What happened in setting it up, for the log, and whether it is a
    /// warning (the weather is calm for want of its textures).
    pub note: String,
    pub calm: bool,
}

impl Default for Sky {
    fn default() -> Self {
        Sky { weather: Weather::new(None), told: [0.0; 3], note: String::new(), calm: true }
    }
}

fn f32_at(body: &[u8], at: usize) -> Option<f32> {
    Some(f32::from_le_bytes(body.get(at..at + 4)?.try_into().ok()?))
}

impl Sky {
    /// The weather of a world with this seed: the noise from the game's
    /// `rom` folder (calm without it), the sliders as event 90 last had
    /// them, the switches as event 135 had them, and the waves as event
    /// 139 had them.
    pub fn new(rom: Option<&Path>, _seed: u32, recorded: impl Fn(u32) -> Option<Vec<u8>>) -> Self {
        let calm = "the weather stays calm (no rain, fog or wind of its own; its sea keeps the original's least breeze, 0.07 or 4.2 m/s, and the waves of that)";
        let (noise, note) = match rom.map(|rom| (rom, Noise::load(rom))) {
            Some((rom, Ok(noise))) => {
                (Some(Arc::new(noise)), format!("weather: the noise of the game's weather is read from {}; it steps with the clock", rom.join(NOISE_FILES[0]).display()))
            }
            Some((rom, Err(e))) => {
                let wanted: Vec<String> = NOISE_FILES.iter().map(|f| rom.join(f).display().to_string()).collect();
                (None, format!("weather: looked for {} and could not use them ({e}): {calm} until they are copied there from the game's rom", wanted.join(" and ")))
            }
            None => (None, format!("weather: there is no rom to read the weather's noise ({}) from: {calm}", NOISE_FILES.join(", "))),
        };
        let calm = noise.is_none();
        let mut weather = Weather::new(noise);
        if let Some(body) = recorded(90) {
            if let (Some(rain), Some(fog), Some(wind), Some(direction)) = (f32_at(&body, 0), f32_at(&body, 4), f32_at(&body, 8), f32_at(&body, 12)) {
                weather.set_targets(rain, fog, wind);
                weather.direction = direction;
            }
        }
        if let Some(body) = recorded(135) {
            weather.override_weather = body.get(SWITCH_OVERRIDE_WEATHER).is_some_and(|b| *b != 0);
            weather.override_wind = body.get(SWITCH_OVERRIDE_WIND).is_some_and(|b| *b != 0);
        }
        let told = recorded(138).and_then(|b| Some([f32_at(&b, 0)?, f32_at(&b, 4)?, f32_at(&b, 8)?])).unwrap_or([0.0; 3]);
        Sky { weather, told, note, calm }
    }

    /// One tick: the weather steps; event 138's three values when they
    /// changed enough to be told again (`sub_1404EB4A0`). The sea's waves
    /// take [`Sky::wave_params`] each tick whether told or not.
    pub fn tick(&mut self, clock: Clock, _network_tick: u32) -> Option<[f32; 3]> {
        self.weather.tick(clock);
        let now = self.weather.wave_params();
        let moved = ((now[0] - self.told[0]).powi(2) + (now[1] - self.told[1]).powi(2)).sqrt();
        (moved > WAVE_PARAMS_EPSILON || now[2] != self.told[2]).then(|| {
            self.told = now;
            now
        })
    }

    /// What clients were last told of the waves.
    pub fn told(&self) -> [f32; 3] {
        self.told
    }

    /// What the weather gives the sea's waves now (event 138's values,
    /// told or not).
    pub fn wave_params(&self) -> [f32; 3] {
        self.weather.wave_params()
    }

    /// What a request from the menu does to the weather, as the original's
    /// own copy follows the events it sends (UNVERIFIED: the host's loop
    /// back is inferred, `weather_waves.md` 1.3): 42 the sliders (rain, fog,
    /// wind), 44 weather stepping, 73 the wind's direction, 74 its
    /// stepping, 72 the menu's switches.
    pub fn request(&mut self, type_id: u32, body: &[u8]) {
        match type_id {
            42 => {
                if let (Some(rain), Some(fog), Some(wind)) = (f32_at(body, 0), f32_at(body, 4), f32_at(body, 8)) {
                    self.weather.set_targets(rain, fog, wind);
                }
            }
            44 => {
                if let Some(on) = body.first() {
                    self.weather.override_weather = *on == 0;
                }
            }
            73 => {
                if let Some(direction) = f32_at(body, 0) {
                    self.weather.direction = direction;
                }
            }
            74 => {
                if let Some(on) = body.first() {
                    self.weather.override_wind = *on == 0;
                }
            }
            72 if body.len() == 33 => {
                self.weather.override_weather = body[SWITCH_OVERRIDE_WEATHER] != 0;
                self.weather.override_wind = body[SWITCH_OVERRIDE_WIND] != 0;
            }
            _ => {}
        }
    }

    /// Event 90's body: the sliders' targets (rain, fog, wind) and the
    /// direction.
    pub fn event_90(&self) -> Vec<u8> {
        self.weather.event_90().iter().flat_map(|v| v.to_le_bytes()).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clock(tick: u32) -> Clock {
        Clock { elapsed: tick, day_tick: 54_000 + tick, day_ticks: 108_000, month: 5, seed: 29_718 }
    }

    #[test]
    fn the_sliders_and_switches_reach_the_weather() {
        let mut sky = Sky::new(None, 29_718, |_| None);
        sky.request(42, &[1.0f32.to_le_bytes(), 0.5f32.to_le_bytes(), 0.25f32.to_le_bytes()].concat());
        assert_eq!(sky.event_90(), [1.0f32, 0.5, 0.25, 0.0].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>());
        // Weather stepping off: the sliders rule.
        sky.request(44, &[0]);
        assert!(sky.weather.override_weather);
        sky.request(73, &1.5f32.to_le_bytes());
        sky.request(74, &[0]);
        assert!(sky.weather.override_wind && sky.weather.direction == 1.5);
        sky.request(74, &[1]);
        assert!(!sky.weather.override_wind);
        let mut switches = vec![0u8; 33];
        switches[29] = 1;
        sky.request(72, &switches);
        assert!(sky.weather.override_weather && !sky.weather.override_wind);
    }

    /// With the weather's stepping off and the wind slider at full, the
    /// waves' wind grows toward 0.4 and the clients are told so, not every
    /// tick but whenever it moved by more than 0.0005.
    #[test]
    fn the_clients_are_told_of_the_waves_as_the_wind_rises() {
        let mut sky = Sky::new(None, 29_718, |_| None);
        // Calm at first: the first tick tells the breeze of 0.07 toward +z.
        let first = sky.tick(clock(1), 1).expect("told at once");
        assert!((first[0]).abs() < 1e-6 && (first[1] - 0.07).abs() < 1e-6 && first[2] == 5.0e-5, "{first:?}");
        assert_eq!(sky.tick(clock(2), 2), None);
        sky.request(44, &[0]);
        sky.request(42, &[0.0f32.to_le_bytes(), 0.0f32.to_le_bytes(), 1.0f32.to_le_bytes()].concat());
        let mut told = Vec::new();
        let mut ocean = sw_core::waves::Ocean::new(29_718);
        for tick in 3..1200 {
            if let Some(p) = sky.tick(clock(tick), tick) {
                told.push((tick, p));
            }
            ocean.set_params(sky.wave_params());
            ocean.advance(tick);
        }
        let last = told.last().unwrap().1;
        println!("physics: weather: wind slider at 1 from calm: event 138 sent {} times in 1200 ticks, first {:?}, last {:?}", told.len(), told[0], told.last().unwrap());
        // After 1200 ticks the wind is 1 - 0.99^1197 of full: 0.39995 speed... toward +z.
        assert!(last[1] > 0.39 && last[0].abs() < 1e-5, "{last:?}");
        // Told often while it rises, never twice for the same step.
        assert!(told.len() > 50 && told.windows(2).all(|w| w[0].1 != w[1].1));
        // The sea's wind follows at most 0.1 m/s a tick, toward 60 times that.
        let w = ocean.wind();
        assert!(w[1] > 20.0 && w[1] <= 24.0, "{w:?}");
    }

    /// A rom without the two noise textures: the server says which files it
    /// looked for and that the weather is calm, and runs on.
    #[test]
    fn without_its_textures_the_weather_is_calm_and_says_so() {
        let rom = std::env::temp_dir().join(format!("sw-sea-no-noise-{}", std::process::id()));
        std::fs::create_dir_all(&rom).unwrap();
        let mut sky = Sky::new(Some(&rom), 1, |_| None);
        let _ = std::fs::remove_dir_all(&rom);
        println!("physics: {}", sky.note);
        assert!(sky.calm && sky.note.contains("weather_1.txtr") && sky.note.contains("weather_2.txtr") && sky.note.contains("calm"), "{}", sky.note);
        assert!(sky.tick(clock(1), 1).is_some() && sky.weather.field(0.0, 0.0) == sw_core::weather::CALM_FIELD);
        assert!(Sky::new(None, 1, |_| None).calm);
    }

    #[test]
    fn a_world_takes_its_weather_from_the_recorded_events() {
        let recorded = |type_id: u32| match type_id {
            90 => Some([0.2f32, 0.3, 0.4, 2.0].iter().flat_map(|v| v.to_le_bytes()).collect()),
            135 => {
                let mut b = vec![0u8; 33];
                b[31] = 1;
                Some(b)
            }
            138 => Some([-0.0799f32, 0.017, 0.00005].iter().flat_map(|v| v.to_le_bytes()).collect()),
            _ => None,
        };
        let sky = Sky::new(None, 1, recorded);
        assert_eq!(sky.weather.event_90(), [0.2, 0.3, 0.4, 2.0]);
        assert!(sky.weather.override_wind && !sky.weather.override_weather);
        assert_eq!(sky.told(), [-0.0799, 0.017, 0.00005]);
    }
}
