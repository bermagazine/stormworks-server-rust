//! The crank (class 33 of `torque_component_type` 3, `torque_crank`):
//! held by a player's press, it winds its shaft up (`sub_14030D950`, the
//! class's tick, type 3; the press `sub_14030E6D0`, the release of
//! everything `sub_14030CF50`).
//!
//! The press is `input_interactive` (`comp+816`): while it is held the
//! crank eases toward a full turn of effort over a second
//! (`c_math_blend_value<float>` at `comp+768`, eased in and out by its
//! square: `sub_1406EB740`, `sub_140743450` with kind 0, mode 3, power 2,
//! 60 ticks, set up by the constructor `sub_14030CCD0`). What it puts on
//! its island follows that effort, slowed by a tenth each tick, and is
//! at least what the island already turns at, less a hundredth.

use super::torque::Slot;

/// The blend's length in ticks, and the step it takes to settle
/// (`sub_14030CCD0`: `+28` = 60.0; `sub_1406EB740`: 0.001).
const BLEND_TICKS: f32 = 60.0;
const BLEND_SETTLED: f32 = 0.001;
/// A new target farther than this restarts the blend's clock
/// (0x14030DA43).
const RESTART: f32 = 0.1;
/// How much of the effort stays each tick, and of the speed it holds
/// (0x14030DA93, 0x14030DAAF).
const KEEPS: f32 = 0.9;
const HOLDS: f32 = 0.99;

/// The `c_math_blend_value<float>` of a crank: target `+16`, current
/// `+20`, clock `+24`, start `+32`, change `+36`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Blend {
    pub target: f32,
    pub current: f32,
    pub clock: f32,
    pub start: f32,
    pub change: f32,
}

impl Blend {
    /// Asks for `target` (0x14030DA2C..0x14030DA67).
    fn aim(&mut self, target: f32) {
        if target != self.target {
            if (target - self.target).abs() > RESTART {
                self.clock = 0.0;
            }
            self.target = target;
            self.start = self.current;
            self.change = target - self.current;
        }
    }

    /// One step (`sub_1406EB740`): settled, or past its length, it is at
    /// its target; else it eases in and out by the square
    /// (`sub_140743450` kind 0 mode 3 power 2), its clock counting on.
    fn step(&mut self) {
        if self.change.abs() <= BLEND_SETTLED || BLEND_TICKS < self.clock {
            self.current = self.target;
            self.start = self.target;
            self.change = self.target - self.target;
            self.clock = 0.0;
            return;
        }
        if self.clock != 0.0 {
            let half = self.change * 0.5;
            let t = self.clock / (BLEND_TICKS * 0.5).max(1.0);
            self.current = if t >= 1.0 { self.start - (((t + -1.0) - 2.0) * (t + -1.0) - 1.0) * half } else { t * half * t + self.start };
        }
        self.clock += 1.0;
    }
}

/// A crank as it is: whether it is held, its blend, its effort
/// (`comp+820`), the speed it holds (`comp+824`), and the turn its sound
/// counts (`comp+828`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Crank {
    pub pressed: bool,
    pub blend: Blend,
    pub effort: f32,
    pub held: f32,
    pub turn: f32,
}

impl Crank {
    /// Whether it has anything to do: held, or still winding down.
    pub fn busy(&self) -> bool {
        self.pressed || self.blend.current != 0.0 || self.effort != 0.0 || self.held != 0.0
    }

    /// One tick, with its first torque slot and `force_emitter_max_force`
    /// as the weight it proposes with (0x14030DA07..0x14030DB59).
    pub fn tick(&mut self, slot: &mut Slot, weight: f32) {
        self.blend.aim(if self.pressed { 1.0 } else { 0.0 });
        self.blend.step();
        let effort = ((1.0 - self.effort).max(0.0) * self.blend.current + self.effort) * KEEPS;
        self.effort = effort;
        let held = self.held.max(effort) * HOLDS;
        self.held = held;
        if slot.joined() {
            self.held = slot.exchange(weight, held);
        }
        // What its sound counts; a whole turn plays a click.
        let turn = effort / 60.0 + self.turn;
        self.turn = if turn > 1.0 { turn - 1.0 } else { turn };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Held, the crank's effort eases up over a second and holds near
    /// 0.9 a tick's worth; let go, it winds down; joined to nothing it
    /// keeps the speed it would propose.
    #[test]
    fn a_crank_winds_up_while_held_and_down_when_let_go() {
        let mut c = Crank { pressed: true, ..Crank::default() };
        let mut slot = Slot::default();
        c.tick(&mut slot, 10.0);
        // The first step only starts the clock.
        assert_eq!((c.blend.current, c.effort), (0.0, 0.0));
        c.tick(&mut slot, 10.0);
        let t = 1.0 / 30.0;
        assert!((c.blend.current - t * 0.5 * t).abs() < 1e-7, "{c:?}");
        for _ in 0..80 {
            c.tick(&mut slot, 10.0);
        }
        assert_eq!(c.blend.current, 1.0);
        // e = (e' (1 - e') ... ) settles where e = (1 - e + e) * 0.9.
        assert!((c.effort - 0.9).abs() < 1e-3 && c.held > 0.8, "{c:?}");
        c.pressed = false;
        for _ in 0..200 {
            c.tick(&mut slot, 10.0);
        }
        assert!(c.effort < 1e-3 && c.held < 0.2, "{c:?}");
    }
}
