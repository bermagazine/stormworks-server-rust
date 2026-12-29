//! The parachute (class 35, `parachute`; vtable 0x140979C18), whose tick
//! is `sub_1402579E0` (step B; `reference/notes/flight.md`, 3.5).
//!
//! Its "Deploy" input arms it: it opens by itself the first time the air
//! meets it faster than 20 m/s, and pulls against that air while it meets
//! it at 5 m/s or more. Below that it sags, and after 30 such ticks it
//! closes; it does not open a second time (`is_used`). Its pull is at
//! most what stops the body's own mass in a second from the air's speed
//! less 5, and at most 100 times the vehicle's mass as an acceleration.
//! The trail - a point 10 m downwind that the canopy hangs toward - is
//! what clients draw it by, and is in the vehicle's state.

use crate::drive::{add, cross, limited, scale, BodyFrame, Push, V3};
use crate::flight::air::air;
use crate::space::Wake;

/// How it opens and closes per tick, the speeds that open and hold it,
/// the ticks it sags before it closes, how hard it pulls, how far the
/// trail hangs (0x140257D02.., 0x140257E65, 0x140257E74, 0x140257F1B).
const FACTOR_STEP: f32 = 0.025;
const HOLDS: f32 = 5.0;
const OPENS: f32 = 20.0;
const SAGS: u32 = 30;
const PULL: f32 = 1600.0;
const TRAIL: f64 = 10.0;
/// How far up the air comes for its sideways speed.
const LIFT: f32 = 0.2;
/// The pushes of class-35 parts go through `sub_1400F82C0` with this.
const MOST: f32 = 100.0;

/// What the builder set: `scale` (0.5 when left out).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParachuteParams {
    pub scale: f32,
    /// Its origin from the origin of the vehicle's grid, in the body.
    pub position: V3,
}

/// What the original keeps of it, under the names of its state.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ParachuteState {
    pub is_open: bool,
    pub is_used: bool,
    pub parachute_factor: f32,
    pub resistance_dir: V3,
    pub stall_tick_counter: u32,
    pub trail_position: [f64; 3],
}

/// One tick: `deploy` is its input (false when damaged), `wind` the
/// world's at the body. Returns its pull, when it pulls.
pub fn tick(p: &ParachuteParams, s: &mut ParachuteState, deploy: bool, damaged: bool, body: &BodyFrame, wind: V3) -> Option<Push> {
    let rel = body.turn(p.position);
    let at = body.point(rel);
    let mut pushed = None;
    if damaged || !deploy {
        s.is_open = false;
    } else {
        let v = add(body.velocity, cross(body.spin, rel));
        let (x, z) = (v[0] - wind[0], v[2] - wind[2]);
        let lift = (x.abs() + z.abs()) * LIFT;
        let y = (v[1] - wind[1]) + lift;
        let speed = (y * y + x * x + z * z).sqrt();
        if s.is_open {
            // The trail drifts with the wind and is held 10 m from the
            // part (0x140257D02..0x140257E55).
            let drift = [wind[0] + 0.0, wind[1] + lift, wind[2] + 0.0].map(|w| f64::from(w) / 60.0);
            let trail = [0, 1, 2].map(|k| drift[k] + s.trail_position[k]);
            s.trail_position = trail;
            let d = [0, 1, 2].map(|k| trail[k] - at[k]);
            let squared = d[1] * d[1] + d[0] * d[0] + d[2] * d[2];
            if squared <= 0.00009999999747378752 {
                s.resistance_dir = [0.0, 1.0, 0.0];
            } else {
                let l = squared.sqrt();
                let n = if l <= 0.0 { [1.0, 0.0, 0.0] } else { d.map(|v| v / l) };
                s.trail_position = [0, 1, 2].map(|k| n[k] * TRAIL + at[k]);
                s.resistance_dir = n.map(|v| v as f32);
            }
            if speed >= HOLDS {
                s.stall_tick_counter = 0;
                let way = [-x / speed, -y / speed, -z / speed];
                let over = (speed - HOLDS).max(0.0);
                let thin = if at[1] <= 40000.0 { air(at[1]) } else { 0.0 };
                let pull = (over * s.parachute_factor * p.scale * PULL * thin).min(over * body.body_mass);
                let force = limited(scale(way, pull), MOST, body.mass);
                pushed = Some(Push { force, at, wake: Wake::Always });
            } else {
                s.stall_tick_counter = s.stall_tick_counter.wrapping_add(1);
                if s.stall_tick_counter > SAGS {
                    s.is_open = false;
                }
            }
        } else if !s.is_used && speed > OPENS {
            s.is_open = true;
            s.trail_position = at;
            s.is_used = true;
        }
    }
    let f = if s.is_open { s.parachute_factor + FACTOR_STEP } else { s.parachute_factor - FACTOR_STEP };
    s.parachute_factor = f.max(0.0).min(1.0);
    pushed
}

/// Writes its state after its damage: the "Deploy" slot (connected,
/// value), `is_open`, `is_used`, `parachute_factor`, `resistance_dir`,
/// `stall_tick_counter`, `trail_position` (`sub_1402574F0`; 55 bytes).
pub fn write_state(s: &ParachuteState, deploy: bool, state: &mut [u8]) {
    if state.len() != 55 {
        return;
    }
    state[8] = u8::from(deploy);
    state[9] = u8::from(s.is_open);
    state[10] = u8::from(s.is_used);
    state[11..15].copy_from_slice(&s.parachute_factor.to_le_bytes());
    for (k, v) in s.resistance_dir.iter().enumerate() {
        state[15 + 4 * k..19 + 4 * k].copy_from_slice(&v.to_le_bytes());
    }
    state[27..31].copy_from_slice(&s.stall_tick_counter.to_le_bytes());
    for (k, v) in s.trail_position.iter().enumerate() {
        state[31 + 8 * k..39 + 8 * k].copy_from_slice(&v.to_le_bytes());
    }
}

/// The other way about; whether its deploy input is on.
pub fn read_state(s: &mut ParachuteState, state: &[u8]) -> Option<bool> {
    use crate::state::{f32_at, f64_at};
    if state.len() != 55 {
        return None;
    }
    s.is_open = state[9] != 0;
    s.is_used = state[10] != 0;
    s.parachute_factor = f32_at(state, 11);
    s.resistance_dir = [0, 1, 2].map(|k| f32_at(state, 15 + 4 * k));
    s.stall_tick_counter = crate::state::u32_at(state, 27);
    s.trail_position = [0, 1, 2].map(|k| f64_at(state, 31 + 8 * k));
    Some(state[8] != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn falling(speed: f32) -> BodyFrame {
        BodyFrame { centre: [0.0, 100.0, 0.0], axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], velocity: [0.0, -speed, 0.0], spin: [0.0; 3], mass: 1000.0, body_mass: 1000.0, gravity: 10.0, carried: false, waters: crate::drive::Waters::Patch, mass_centre: [0.0; 3] }
    }

    /// Armed, it opens only once the air meets it faster than 20 m/s,
    /// then pulls up against the fall, opening over 40 ticks; it sags
    /// shut after 30 slow ticks and never opens again.
    #[test]
    fn a_parachute_opens_once_past_twenty_and_pulls_against_the_fall() {
        let p = ParachuteParams { scale: 0.5, position: [0.0; 3] };
        let mut s = ParachuteState::default();
        assert!(tick(&p, &mut s, true, false, &falling(15.0), [0.0; 3]).is_none() && !s.is_open);
        assert!(tick(&p, &mut s, false, false, &falling(25.0), [0.0; 3]).is_none() && !s.is_open);
        assert!(tick(&p, &mut s, true, false, &falling(25.0), [0.0; 3]).is_none() && s.is_open && s.is_used);
        assert_eq!(s.parachute_factor, FACTOR_STEP);
        let push = tick(&p, &mut s, true, false, &falling(25.0), [0.0; 3]).unwrap();
        // (25 - 5) * 0.025 * 0.5 * 1600 * air(100), up: the factor as the
        // last tick left it.
        let expected = 20.0 * 0.025 * 0.5 * 1600.0 * air(100.0);
        assert!(push.force[0] == 0.0 && (push.force[1] - expected).abs() < 1e-2, "{push:?}");
        for _ in 0..30 {
            tick(&p, &mut s, true, false, &falling(4.0), [0.0; 3]);
        }
        assert!(s.is_open);
        tick(&p, &mut s, true, false, &falling(4.0), [0.0; 3]);
        assert!(!s.is_open);
        tick(&p, &mut s, true, false, &falling(30.0), [0.0; 3]);
        assert!(!s.is_open, "it opens once");
        let mut block = [0u8; 55];
        write_state(&s, true, &mut block);
        assert_eq!((block[8], block[9], block[10]), (1, 0, 1));
    }
}
