//! The electric motor (class 31 `electric`, `electric_type` 0: `motor_small`,
//! `motor_medium`, `motor_large`).
//!
//! Its tick is `sub_1403132A0` (`drive_chain.md`, 3.1). A motor has a speed
//! of its own, in turns a second. The throttle pulls that speed toward 20
//! turns a second forward or backward - by at most 2 a tick, and only ever
//! in the throttle's direction: there is no braking toward the target - it
//! loses half a percent a tick, and is then proposed to the motor's island
//! with the weight `force_emitter_max_force`. What the island answers is
//! the motor's speed for the next tick.
//!
//! The motor's place and mirroring do not enter: the sign of the island's
//! speed is the sign of the throttle.

use super::torque::Slot;
use super::Electricity;

/// The speed a motor runs up to, in turns a second (0x1409ADEF4).
const TARGET: f32 = 20.0;
/// The most a tick adds at full throttle (0x1409AE538).
const STEP: f32 = 2.0;
/// What is left of the speed after a tick (0x1409AD788).
const KEEP: f32 = 0.995;
/// Electricity wanted per turn a second added, per unit of
/// `electric_magnitude * force_emitter_max_force` (0x1409AD424).
const DRAW: f32 = 0.1;

/// What a motor is, from its definition.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorParams {
    /// `force_emitter_max_force`: its weight in its island - 2, 60 and 250
    /// for the small, medium and large motor.
    pub max_force: f32,
    /// `electric_magnitude`: how much electricity it draws.
    pub magnitude: f32,
}

/// What a motor is doing: the `throttle` and `rotations_per_second` of its
/// state.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MotorState {
    pub throttle: f32,
    pub rotations_per_second: f32,
}

/// One tick of a motor (step B). `axis` is the value of its number input
/// (`1_axis`), `slot` its torque slot (`torque_value`), `electricity` what
/// its `electric_a` is wired to. A damaged motor is pulled toward
/// standing still, which - as nothing is pulled against the throttle's
/// direction - leaves it coasting.
pub fn tick(p: &MotorParams, state: &mut MotorState, axis: f32, damaged: bool, slot: &mut Slot, electricity: &mut impl Electricity) {
    // As the original bounds it: a throttle that is no number is full
    // astern there, not a motor that stands for good.
    let throttle = super::bounded(axis, -1.0, 1.0);
    state.throttle = throttle;
    let target = if damaged {
        0.0
    } else if throttle >= 0.0 {
        TARGET
    } else {
        -TARGET
    };
    let mut rps = state.rotations_per_second;
    let amount = throttle.abs();
    let mut step = ((target - rps) * amount).clamp(-STEP * amount, STEP * amount);
    // Only ever in the throttle's direction.
    if (throttle >= 0.0 && step <= 0.0) || (throttle < 0.0 && step >= 0.0) {
        step = 0.0;
    }
    let wanted = step.abs() * (p.magnitude * p.max_force * DRAW);
    if wanted > 0.0 {
        rps += electricity.consume(wanted) * step;
    }
    rps *= KEEP;
    state.rotations_per_second = slot.exchange(p.max_force, rps);
}

#[cfg(test)]
mod tests {
    use super::super::torque::Net;
    use super::super::{Infinite, Unpowered};
    use super::*;

    const SMALL: MotorParams = MotorParams { max_force: 2.0, magnitude: 1.2 };

    /// The speeds of an island with only this motor on it, tick by tick,
    /// with the throttle held.
    fn run(p: &MotorParams, throttle: f32, ticks: usize) -> Vec<f32> {
        let mut net = Net::new(&[0], 1);
        let mut motor = MotorState::default();
        (0..ticks)
            .map(|_| {
                net.solve();
                tick(p, &mut motor, throttle, false, &mut net.slots[0], &mut Infinite);
                net.islands[0].rps
            })
            .collect()
    }

    /// A throttle that is no number is full astern, as the original's
    /// `fminf(fmaxf(throttle, -1), 1)` makes it.
    #[test]
    fn a_throttle_that_is_no_number_is_full_astern() {
        let rps = run(&SMALL, f32::NAN, 400);
        let back = run(&SMALL, -1.0, 400);
        assert!(rps.iter().all(|v| v.is_finite()));
        assert_eq!(rps[399], back[399]);
    }

    #[test]
    fn an_unloaded_motor_runs_up_as_the_note_works_out() {
        // drive_chain.md 3.1: 1.33, 1.77, 4.33, 8.2 and 15.9 turns a second
        // 1, 2, 5, 10 and 20 ticks after the island first hears of the
        // motor, 19.8 after 27, and 19.9 in the end.
        let rps = run(&SMALL, 1.0, 400);
        // The first settling has nothing proposed yet.
        assert_eq!(rps[0], 0.0);
        for (after, expected, within) in [(1, 1.33, 0.005), (2, 1.77, 0.005), (5, 4.33, 0.01), (10, 8.2, 0.06), (20, 15.9, 0.06)] {
            assert!((rps[after] - expected).abs() < within, "after {after}: {}", rps[after]);
        }
        assert!(rps[24] < 19.8 && rps[27] >= 19.79, "{} {}", rps[24], rps[27]);
        assert!((rps[399] - 19.9).abs() < 0.01, "{}", rps[399]);
        // The heavier motors get there sooner.
        let medium = run(&MotorParams { max_force: 60.0, magnitude: 1.1 }, 1.0, 40);
        assert!(medium[18] < 19.8 && medium[21] >= 19.79, "{} {}", medium[18], medium[21]);
        // Backwards as forwards.
        let back = run(&SMALL, -1.0, 400);
        assert!((back[399] + 19.9).abs() < 0.01, "{}", back[399]);
        // Half throttle takes half steps toward the same speed.
        let half = run(&SMALL, 0.5, 3);
        assert!((half[1] - 2.0 * 0.995 / 3.0).abs() < 1e-5, "{}", half[1]);
    }

    #[test]
    fn a_motor_only_pushes_the_way_its_throttle_points() {
        let mut slot = Slot::default();
        // Running forward at 10, full reverse: back by 2 a tick.
        let mut motor = MotorState { throttle: 0.0, rotations_per_second: 10.0 };
        tick(&SMALL, &mut motor, -1.0, false, &mut slot, &mut Infinite);
        assert!((motor.rotations_per_second - 8.0 * 0.995).abs() < 1e-5);
        assert_eq!(motor.throttle, -1.0);
        // Faster than its target: it is not braked, it only loses its
        // half percent.
        let mut motor = MotorState { throttle: 0.0, rotations_per_second: 30.0 };
        tick(&SMALL, &mut motor, 1.0, false, &mut slot, &mut Infinite);
        assert!((motor.rotations_per_second - 30.0 * 0.995).abs() < 1e-5);
        // No throttle, damage, no electricity: it coasts.
        for (axis, damaged, powered) in [(0.0, false, true), (1.0, true, true), (1.0, false, false)] {
            let mut motor = MotorState { throttle: 0.0, rotations_per_second: 10.0 };
            if powered {
                tick(&SMALL, &mut motor, axis, damaged, &mut slot, &mut Infinite);
            } else {
                tick(&SMALL, &mut motor, axis, damaged, &mut slot, &mut Unpowered);
            }
            assert!((motor.rotations_per_second - 9.95).abs() < 1e-5, "{axis} {damaged} {powered}");
        }
        // The throttle is kept within -1 and 1.
        let mut motor = MotorState::default();
        tick(&SMALL, &mut motor, 7.0, false, &mut slot, &mut Infinite);
        assert_eq!((motor.throttle, motor.rotations_per_second), (1.0, 2.0 * 0.995));
    }

    #[test]
    fn a_motor_takes_its_islands_speed() {
        // A motor of weight 2 against a load of weight 20 that wants to
        // stand still: the island turns slowly, and the motor with it.
        let mut net = Net::new(&[0, 0], 1);
        let mut motor = MotorState::default();
        for _ in 0..300 {
            net.solve();
            tick(&SMALL, &mut motor, 1.0, false, &mut net.slots[0], &mut Infinite);
            net.slots[1].exchange(20.0, 0.0);
        }
        let rps = net.islands[0].rps;
        // (rps + 2 * (rps + 2) * 0.995 + 20 * 0) / 23 = rps.
        assert!((rps - 3.98 / 20.01).abs() < 1e-3, "{rps}");
        assert_eq!(motor.rotations_per_second, net.slots[0].flow);
        assert_eq!(net.slots[0].mass, 2.0);
    }
}
