//! The gyro (class 14) and the reaction wheel (class 60).
//!
//! The gyro pushes nothing (`flight.md`, 7.1; tick `sub_1402C4A30`, step
//! B). It is a controller: from what the pilot asks - roll, pitch, yaw,
//! up or down - and how its body turns and moves, it works out four
//! numbers for the rotors' inputs. Roll, pitch and yaw are rates: what is
//! asked less what the body already does. Up/down holds a speed along the
//! body's y. It goes by the **body's** axes - roll about z, pitch about x,
//! yaw about y - however the gyro itself is put in.
//!
//! The reaction wheel (`gyroscopic_stabilizer*`; `sub_1402C57D0`) does
//! push: two opposite forces a metre either side of it, that turn the
//! vehicle about the part's y - and only with the game's space DLC.

use crate::drive::{add, bounded, dot, length, limited, scale, sub, BodyFrame, Electricity, Mount, Push, V3};
use crate::space::Wake;

/// Electricity a gyro, and a reaction wheel, wants each tick, and the
/// share of it below which it is off.
const DRAW: f32 = 0.001;
const DRAW_LEAST: f32 = 0.01;

/// What a vehicle states for a gyro.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GyroParams {
    /// `delta_damping`: the gains of roll, pitch and yaw. 1 each when
    /// left out; the game's helicopter has 0.2, 0.5, 0.5.
    pub delta_damping: V3,
    /// `throttle_min` and `throttle_max`: what "Stabilised Up/Down" goes
    /// between. 0.01 and 1 when left out.
    pub throttle_min: f32,
    pub throttle_max: f32,
    /// Where in its cycle a half-broken gyro is: by its place in the
    /// vehicle's grid ([`phase`]).
    pub phase: u32,
    /// The definition's `gyro_type` (`def+3728` [I]): only a gyro of type
    /// 0 writes its outputs (0x1402C4DB1); another takes its inputs and
    /// its body's motion and leaves the outputs as they were. The game's
    /// one gyro is of type 0.
    pub gyro_type: u32,
}

impl Default for GyroParams {
    fn default() -> GyroParams {
        GyroParams { delta_damping: [1.0; 3], throttle_min: 0.01, throttle_max: 1.0, phase: 0, gyro_type: 0 }
    }
}

/// `comp+836`: a number from 0 to 29 for a gyro at `voxel`.
pub fn phase(voxel: [i32; 3]) -> u32 {
    (7 * voxel[0] + 11 * voxel[1] + 13 * voxel[2] + 31744).rem_euclid(30) as u32
}

/// A gyro as it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GyroState {
    /// `axis_value`: what it last took of "Roll", "Pitch", "Yaw" and
    /// "Up/Down".
    pub axis_value: [f32; 4],
    /// `vel_value`: how its body moved a tick ago, in the body's frame.
    pub vel_value: V3,
    /// "Stabilised Roll", "Stabilised Pitch", "Stabilised Yaw",
    /// "Stabilised Up/Down".
    pub outputs: [f32; 4],
    pub damage_counter: u32,
}

impl Default for GyroState {
    fn default() -> GyroState {
        GyroState { axis_value: [0.0, 0.0, 0.0, 1.0], vel_value: [0.0; 3], outputs: [0.0; 4], damage_counter: 0 }
    }
}

/// What comes into a gyro in a tick.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GyroInput {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub up_down: f32,
    /// "Auto-hover": it also levels the body and brakes its drift.
    pub auto_hover: bool,
    /// The component's damage: at 1 it works by fits and starts, above
    /// that not at all.
    pub damage: u32,
}

/// One tick of a gyro: [`GyroState::outputs`] from the inputs and the
/// body's motion.
pub fn tick(p: &GyroParams, state: &mut GyroState, input: &GyroInput, body: &BodyFrame, electricity: &mut impl Electricity) {
    if input.damage == 1 {
        // Half-broken: for part of each cycle its outputs stay as they
        // are.
        state.damage_counter += 1;
        let count = state.damage_counter;
        if count > p.phase + 5 * (p.phase % 5 + 2) {
            state.damage_counter = 0;
        }
        if count > p.phase + 5 {
            return;
        }
    } else if input.damage > 1 {
        state.outputs = [0.0; 4];
        return;
    }
    if electricity.consume(DRAW) <= DRAW_LEAST {
        state.outputs = [0.0; 4];
        return;
    }
    // `fminf(fmaxf(x, -1), 1)` and `fminf(fmaxf(x, -4), 4)`
    // (0x1402C4AFB..0x1402C4BC6): what is no number is taken as -1 / -4.
    let [roll, pitch, yaw] = [input.roll, input.pitch, input.yaw].map(|v| bounded(v, -1.0, 1.0));
    let up_down = bounded(input.up_down, -4.0, 4.0);
    state.axis_value = [roll, pitch, yaw, up_down];
    // How the body moves and turns, in its own frame: the centre of mass's
    // velocity (`a5+152`, `sub_1402C4A30`), not the frame's point's.
    let velocity = body.mass_velocity();
    let moving = body.axes.map(|axis| dot(axis, velocity));
    let turning = body.axes.map(|axis| dot(axis, body.spin));
    if p.gyro_type != 0 {
        state.vel_value = moving;
        return;
    }
    let (mut roll_wanted, mut pitch_wanted) = (roll, pitch - turning[0]);
    if input.auto_hover {
        // Lean against the drift, and against the lean itself: how far
        // the body's x and z point up.
        let brake = |asked: f32, now: f32, before: f32| (-(0.1 * (asked - now) - (now - before))).clamp(-0.1, 0.1);
        roll_wanted = roll - 2.0 * (brake(roll, moving[0], state.vel_value[0]) - body.axes[0][1]);
        pitch_wanted = pitch - 2.0 * (brake(pitch, moving[2], state.vel_value[2]) - body.axes[2][1]) - turning[0];
    }
    // `x > low ? (x < high ? x : high) : low` (0x1402C4F9F..0x1402C4FE3):
    // what is no number goes out as the low end.
    let bound = |x: f32, low: f32| if x > low { if 1.0 > x { x } else { 1.0 } } else { low };
    state.outputs = [
        bound((roll_wanted + turning[2]) * p.delta_damping[0], -1.0),
        bound(2.0 * pitch_wanted * p.delta_damping[1], -1.0),
        bound((2.0 * yaw - turning[1]) * p.delta_damping[2], -1.0),
        // A speed of ten times the input along the body's y, within a
        // band of a metre a second either way.
        (p.throttle_max - p.throttle_min) * bound((10.0 * up_down - moving[1]) * 0.5 + 0.5, 0.0) + p.throttle_min,
    ];
    state.vel_value = moving;
}

/// Which way a reaction wheel turns its vehicle (`sub_1402C57D0`,
/// `read_drive_logic.md` 3.15): `F = -(R e_z) in K v`, `-F` at `p + R e_x`
/// and `+F` at `p - R e_x`, `v` -1 with the x mirror and again with the z
/// mirror ([`WheelParams::new`]): a positive input gives a moment against
/// the part's +y.
pub const WHEEL_DIRECTION: f32 = 1.0;

/// The most each of a reaction wheel's two forces accelerates its
/// vehicle, in m/s2.
const WHEEL_MOST: f32 = 100.0;

/// A reaction wheel as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelParams {
    /// Its origin from the body's centre of mass, in the body's frame.
    pub position: V3,
    /// The part's x and z in the body's frame: the two forces act a metre
    /// along the first either side of the part, along the second.
    pub across: V3,
    pub along: V3,
    /// Newtons of each force at full input: `force_emitter_max_force` -
    /// 10, 100 and 1000 for the three sizes, so 20, 200 and 2000 N m -
    /// with the sign of the part's mirroring in x and z.
    pub force: f32,
}

impl WheelParams {
    pub fn new(max_force: f32, mount: &Mount) -> WheelParams {
        let signs = mount.signs();
        WheelParams {
            position: mount.position,
            across: mount.turn([1.0, 0.0, 0.0]),
            along: mount.turn([0.0, 0.0, 1.0]),
            force: max_force * signs[0] * signs[2] * WHEEL_DIRECTION,
        }
    }
}

/// One tick of a reaction wheel: nothing without the space DLC, without
/// electricity, or damaged; else a couple by its "Rotation" input. It
/// knows nothing of how the vehicle turns: what steadies a vehicle with it
/// is the builder's wiring.
pub fn reaction_wheel(p: &WheelParams, input: f32, damaged: bool, body: &BodyFrame, space_dlc: bool, electricity: &mut impl Electricity) -> Option<[Push; 2]> {
    let powered = electricity.consume(DRAW) > DRAW_LEAST;
    if !space_dlc || !powered || damaged {
        return None;
    }
    let force = scale(body.turn(p.along), -input.clamp(-1.0, 1.0) * p.force);
    if dot(force, force) <= 1e-8 {
        return None;
    }
    let (hub, arm) = (body.turn(p.position), body.turn(p.across));
    Some([
        Push { force: limited(scale(force, -1.0), WHEEL_MOST, body.mass), at: body.point(add(hub, arm)), wake: Wake::Always },
        Push { force: limited(force, WHEEL_MOST, body.mass), at: body.point(sub(hub, arm)), wake: Wake::Always },
    ])
}

/// The moment of a reaction wheel's pair of forces about the body's
/// centre of mass, in the world: for those who want to see what it does.
pub fn moment(pushes: &[Push; 2], body: &BodyFrame) -> V3 {
    let mut sum = [0.0; 3];
    for push in pushes {
        let lever = [0, 1, 2].map(|i| (push.at[i] - body.centre[i]) as f32);
        sum = add(sum, crate::drive::cross(lever, push.force));
    }
    debug_assert!(length(add(pushes[0].force, pushes[1].force)) <= 1e-3 * (1.0 + length(pushes[0].force)));
    sum
}

#[cfg(test)]
mod checked {
    use super::*;
    use crate::drive::Infinite;

    fn still() -> BodyFrame {
        BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0, 2.0, 0.0], [0.0; 3], 1000.0)
    }

    /// `sub_1402C4A30`: inputs that are no number are taken as the low end
    /// (`fminf(fmaxf(..))`), and a gyro whose `gyro_type` is not 0 keeps
    /// its outputs while it notes the body's motion.
    #[test]
    fn no_number_and_other_types_as_the_original() {
        let mut state = GyroState::default();
        let input = GyroInput { roll: f32::NAN, pitch: 0.5, yaw: 0.0, up_down: f32::NAN, ..GyroInput::default() };
        tick(&GyroParams::default(), &mut state, &input, &still(), &mut Infinite);
        assert_eq!(state.axis_value, [-1.0, 0.5, 0.0, -4.0]);
        assert_eq!(state.outputs[0], -1.0);
        // Up/down -4: ten times that less the 2 m/s it rises, below the
        // band: the least throttle.
        assert_eq!(state.outputs[3], 0.01);
        let other = GyroParams { gyro_type: 1, ..GyroParams::default() };
        let mut state = GyroState { outputs: [0.25; 4], ..GyroState::default() };
        tick(&other, &mut state, &GyroInput { roll: 1.0, ..GyroInput::default() }, &still(), &mut Infinite);
        assert_eq!((state.outputs, state.vel_value, state.axis_value[0]), ([0.25; 4], [0.0, 2.0, 0.0], 1.0));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::{Infinite, Unpowered};

    fn level(velocity: V3, spin: V3) -> BodyFrame {
        BodyFrame::new([0.0, 50.0, 0.0], [0.0, 0.0, 0.0, 1.0], velocity, spin, 1000.0)
    }

    fn outputs(p: &GyroParams, input: &GyroInput, body: &BodyFrame) -> [f32; 4] {
        let mut state = GyroState::default();
        tick(p, &mut state, input, body, &mut Infinite);
        state.outputs
    }

    #[test]
    fn a_gyro_asks_for_what_is_wanted_less_what_the_body_does() {
        let p = GyroParams::default();
        let still = level([0.0; 3], [0.0; 3]);
        // At rest, nothing asked: nothing, and half the throttle's range.
        assert_eq!(outputs(&p, &GyroInput::default(), &still), [0.0, 0.0, 0.0, 0.01 + 0.99 * 0.5]);
        // Asked: roll as it is, pitch and yaw twice over, all kept within
        // -1 and 1.
        let asked = GyroInput { roll: 0.3, pitch: 0.25, yaw: -0.2, ..GyroInput::default() };
        let out = outputs(&p, &asked, &still);
        assert!((out[0] - 0.3).abs() < 1e-6 && (out[1] - 0.5).abs() < 1e-6 && (out[2] + 0.4).abs() < 1e-6, "{out:?}");
        assert_eq!(outputs(&p, &GyroInput { roll: 9.0, pitch: 9.0, yaw: -9.0, ..GyroInput::default() }, &still)[..3], [1.0, 1.0, -1.0]);
        // A body that already turns: pitch about its x and yaw about its
        // y are taken off what is asked, roll about its z is added (a
        // rotor's "Roll" turns the body the other way round its z).
        let turning = level([0.0; 3], [0.25, -0.2, 0.1]);
        let out = outputs(&p, &asked, &turning);
        assert!((out[0] - 0.4).abs() < 1e-6 && out[1].abs() < 1e-6 && (out[2] + 0.2).abs() < 1e-6, "{out:?}");
        // The gains are the vehicle's.
        let soft = GyroParams { delta_damping: [0.2, 0.5, 0.5], ..p };
        let out = outputs(&soft, &asked, &still);
        assert!((out[0] - 0.06).abs() < 1e-6 && (out[1] - 0.25).abs() < 1e-6 && (out[2] + 0.2).abs() < 1e-6, "{out:?}");
        // It goes by the body's own axes: a body on its side, turning
        // about the world's y, is pitching.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let on_its_side = BodyFrame::new([0.0; 3], [0.0, 0.0, h, h], [0.0; 3], [0.0, 0.3, 0.0], 1000.0);
        let out = outputs(&p, &GyroInput::default(), &on_its_side);
        assert!((out[1] + 0.6).abs() < 1e-5 && out[0].abs() < 1e-5 && out[2].abs() < 1e-5, "{out:?}");
        // It keeps what it took, and how the body moved.
        let mut state = GyroState::default();
        tick(&p, &mut state, &GyroInput { up_down: 9.0, ..asked }, &level([1.0, 2.0, 3.0], [0.0; 3]), &mut Infinite);
        assert_eq!((state.axis_value, state.vel_value), ([0.3, 0.25, -0.2, 4.0], [1.0, 2.0, 3.0]));
    }

    #[test]
    fn up_and_down_holds_a_speed() {
        let p = GyroParams { throttle_min: 0.0, ..GyroParams::default() };
        let rising = |speed: f32| level([0.0, speed, 0.0], [0.0; 3]);
        let throttle = |up_down: f32, speed: f32| outputs(&p, &GyroInput { up_down, ..GyroInput::default() }, &rising(speed))[3];
        // 10 m/s for each unit asked; full throttle a metre a second below
        // that, none a metre above.
        assert_eq!((throttle(0.5, 5.0), throttle(0.5, 4.0), throttle(0.5, 6.0), throttle(0.5, -20.0)), (0.5, 1.0, 0.0, 1.0));
        assert!((throttle(0.0, -0.5) - 0.75).abs() < 1e-6 && (throttle(-1.0, -10.4) - 0.7).abs() < 1e-5);
        // Between the vehicle's limits.
        let narrow = GyroParams { throttle_min: 0.2, throttle_max: 0.6, ..p };
        assert!((outputs(&narrow, &GyroInput::default(), &rising(0.0))[3] - 0.4).abs() < 1e-6);
    }

    #[test]
    fn auto_hover_levels_and_brakes() {
        let p = GyroParams::default();
        let hover = GyroInput { auto_hover: true, ..GyroInput::default() };
        // Level and still: nothing.
        let out = outputs(&p, &hover, &level([0.0; 3], [0.0; 3]));
        assert!(out[0].abs() < 1e-6 && out[1].abs() < 1e-6);
        // Drifting along its x at a steady 2 m/s: a tenth of what is
        // missing, at most a tenth, twice over.
        let mut state = GyroState { vel_value: [2.0, 0.0, 0.0], ..GyroState::default() };
        tick(&p, &mut state, &hover, &level([2.0, 0.0, 0.0], [0.0; 3]), &mut Infinite);
        assert!((state.outputs[0] + 0.2).abs() < 1e-6 && state.outputs[1].abs() < 1e-6, "{state:?}");
        // Leaning: its x axis points 0.1 up - rolled about z.
        let lean = (0.1f32).asin() / 2.0;
        let rolled = BodyFrame::new([0.0; 3], [0.0, 0.0, lean.sin(), lean.cos()], [0.0; 3], [0.0; 3], 1000.0);
        let out = outputs(&p, &hover, &rolled);
        assert!((rolled.axes[0][1] - 0.1).abs() < 1e-6 && (out[0] - 0.2).abs() < 1e-5 && out[1].abs() < 1e-5, "{out:?}");
    }

    #[test]
    fn a_gyro_without_power_or_broken_gives_nothing() {
        let p = GyroParams { phase: phase([1, 2, 3]), ..GyroParams::default() };
        assert_eq!((p.phase, phase([0, 0, 0]), phase([-5, -3, -1])), ((7 + 22 + 39 + 31744) % 30, 4, (31744 - 35 - 33 - 13) % 30));
        let asked = GyroInput { roll: 0.5, ..GyroInput::default() };
        let still = level([0.0; 3], [0.0; 3]);
        let mut state = GyroState::default();
        tick(&p, &mut state, &asked, &still, &mut Infinite);
        assert_eq!(state.outputs[0], 0.5);
        tick(&p, &mut state, &asked, &still, &mut Unpowered);
        assert_eq!(state.outputs, [0.0; 4]);
        tick(&p, &mut state, &asked, &still, &mut Infinite);
        tick(&p, &mut state, &GyroInput { damage: 2, ..asked }, &still, &mut Infinite);
        assert_eq!(state.outputs, [0.0; 4]);
        // Half-broken, it follows for a while and then holds what it had.
        let (mut state, mut followed) = (GyroState::default(), 0);
        for step in 0..200u32 {
            let input = GyroInput { roll: (step % 7) as f32 / 10.0, damage: 1, ..GyroInput::default() };
            tick(&p, &mut state, &input, &still, &mut Infinite);
            followed += u32::from(state.outputs[0] == input.roll);
        }
        assert!(followed > 40 && followed < 180, "{followed}");
    }

    #[test]
    fn a_reaction_wheel_turns_its_vehicle_about_its_y() {
        let upright = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        let p = WheelParams::new(100.0, &Mount::new([4, 0, 0], upright, 0, [0.0; 3]));
        let frame = level([0.0; 3], [0.0; 3]);
        // Two forces of 100 N along its z, a metre either side along its
        // x: no push, and 200 N m about its y.
        let pushes = reaction_wheel(&p, 1.0, false, &frame, true, &mut Infinite).unwrap();
        assert_eq!((pushes[0].at, pushes[1].at, pushes[0].wake), ([2.0, 50.0, 0.0], [0.0, 50.0, 0.0], Wake::Always));
        assert!((pushes[0].force[2].abs() - 100.0).abs() < 1e-4 && add(pushes[0].force, pushes[1].force) == [0.0; 3]);
        let turn = moment(&pushes, &frame);
        assert!(length(sub(turn, [0.0, -200.0 * WHEEL_DIRECTION, 0.0])) < 1e-3, "{turn:?}");
        // By its input, within -1 and 1; the other way for a part
        // mirrored in x or in z, the same for both.
        let about = |input: f32, mirror: u8| {
            let p = WheelParams::new(100.0, &Mount::new([4, 0, 0], upright, mirror, [0.0; 3]));
            reaction_wheel(&p, input, false, &frame, true, &mut Infinite).map(|pushes| moment(&pushes, &frame)[1] * WHEEL_DIRECTION)
        };
        assert_eq!((about(-0.5, 0), about(7.0, 0), about(1.0, 1), about(1.0, 4), about(1.0, 5), about(1.0, 2)), (Some(100.0), Some(-200.0), Some(200.0), Some(200.0), Some(-200.0), Some(-200.0)));
        // Nothing for no input, without the space DLC, without
        // electricity, or damaged.
        assert_eq!(about(0.0, 0), None);
        assert_eq!(reaction_wheel(&p, 1.0, false, &frame, false, &mut Infinite), None);
        assert_eq!(reaction_wheel(&p, 1.0, false, &frame, true, &mut Unpowered), None);
        assert_eq!(reaction_wheel(&p, 1.0, true, &frame, true, &mut Infinite), None);
    }
}
