//! The laser seeker (`radar_advanced_missile_laser`: class 56,
//! `radar_type` 2), step C of its class (`sub_140323A70`, v1.15.33). Its
//! step B returns at once (`sub_140320DF0`).
//!
//! The world runs every vehicle's step B, in which the laser distance
//! sensors, laser cameras and laser beacons leave their spots, and then
//! every vehicle's step C (`sub_1404AC420`), so a seeker sees the spots of
//! its own tick. Here the draw is taken at the end of the vehicle's own
//! tick ([`Radar::seeker_draw`]), before its network is paid back; the look
//! is after every vehicle's tick ([`Logic::seek`]).

use super::sensor::LaserSpot;
use super::signal::{angles, place, Radar, Signal};
use super::Logic;
use crate::drive::power::Grid;
use crate::drive::{scale, BodyFrame, V3};
use crate::logic::gate::clean;

/// The `radar_type` of a laser seeker.
pub const SEEKER: u32 = 2;
/// How far along its y axis a seeker looks from (0x140323A70: `y * 0.5`).
const START: f64 = 0.5;
/// The least cosine between its y axis and a spot it sees.
const CONE: f32 = 0.5;

impl Radar {
    /// The draw of step C and whether it looks this tick: undamaged, on
    /// and with power it draws `range * 0.01 / 100000` every tick, and
    /// 1e-4 more on the ticks it looks, every `interval`-th. What it got of
    /// that is the share of its range it has.
    pub(super) fn seeker_draw(&mut self, bools: &[bool], numbers: &[f32], damage: u32, power: &mut Grid) {
        self.scan = None;
        let on = damage == 0 && bools[self.active as usize] && power.held_level(self.electric) != 0.0;
        if !on {
            self.clear();
            return;
        }
        power.consume(self.electric, self.range * 0.009_999_999_8 / 100_000.0);
        self.counter += 1;
        if self.counter >= self.interval {
            self.counter = 0;
            let wavelength = (numbers[self.wavelength as usize] + 0.5).floor() as i32;
            self.scan = Some((power.consume(self.electric, 0.000_099_999_997), wavelength));
        }
    }

    /// Its look: the spots of its wavelength and kind that are within its
    /// range, less than 60 degrees off its y axis and with nothing at all
    /// in the way (`clear`: a segment of group 127 and mask 255, its own
    /// vehicle not passed); the eight nearest the axis, nearest first.
    fn seek(&mut self, frame: Option<&BodyFrame>, spots: &[LaserSpot], clear: &dyn Fn([f64; 3], [f64; 3]) -> bool) {
        let (Some((level, wavelength)), Some(frame)) = (self.scan.take(), frame) else { return };
        let (at, [x, y, z]) = place(&self.mount, frame);
        let axis = y.map(f64::from);
        let start = [0, 1, 2].map(|k| axis[k] * START + at[k]);
        let mut seen: Vec<(f32, [f64; 3])> = Vec::new();
        for spot in spots.iter().filter(|s| s.infrared == self.infrared && s.wavelength == wavelength) {
            let d = [0, 1, 2].map(|k| spot.at[k] - start[k]);
            let distance = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() as f32;
            if !(level * self.range > distance) {
                continue;
            }
            let u = d.map(|v| v / f64::from(distance));
            let cosine = (u[0] * axis[0] + u[1] * axis[1] + u[2] * axis[2]) as f32;
            if cosine > CONE && clear(start, spot.at) {
                seen.push((cosine, spot.at));
            }
        }
        // Each is moved up past those it is nearer the axis than: ties
        // stay in the spots' order.
        seen.sort_by(|a, b| b.0.total_cmp(&a.0));
        self.count = 0;
        let up = scale(z, -1.0);
        let mut first: Option<V3> = None;
        for (k, (_, spot)) in seen.iter().take(self.found.len()).enumerate() {
            // The distance and the angles are from the component's place,
            // not from where it looks from.
            let d = [0, 1, 2].map(|k| spot[k] - at[k]);
            let distance = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() as f32;
            let u = d.map(|v| (v / f64::from(distance)) as f32);
            let (azimuth, elevation) = angles(u, x, y, up);
            self.found[k] = [clean(distance), azimuth, elevation, 0.0];
            self.count += 1;
            first.get_or_insert(u);
        }
        self.guide(first, x, y, up);
    }
}

impl Logic {
    /// Whether it has laser seekers: [`Logic::seek`] has work.
    pub fn has_seekers(&self) -> bool {
        !self.seekers.is_empty()
    }

    /// Step C of its laser seekers, after every vehicle's tick: `frames`
    /// by the body of its document, `spots` the laser spots of this tick.
    /// What they give goes along their links as at the end of the tick.
    pub fn seek(&mut self, frames: Option<&[BodyFrame]>, spots: &[LaserSpot], clear: &dyn Fn([f64; 3], [f64; 3]) -> bool) {
        for &(body, _, signal) in &self.seekers {
            let Signal::Radar(radar) = &mut self.signals[signal as usize] else { continue };
            radar.seek(frames.map(|f| crate::drive::train::frame(f, body)), spots, clear);
            radar.give(&mut self.numbers, &mut self.composites);
            let given = [radar.data, radar.missile];
            for &(from, to) in self.composite_links.iter().filter(|(from, _)| given.contains(from)) {
                self.composites[to as usize] = self.composites[from as usize];
            }
        }
    }
}
