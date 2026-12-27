//! The propeller (class 2 `force_emitter`): what turns a shaft's speed
//! into a push on the vehicle.
//!
//! As the original has it (`drive_chain.md`, 5.1 and 5.2), a propeller has
//! a speed of its own, exchanged with its torque island like any other
//! part's, and each tick it **loses** some of that speed to the water (or
//! air) it works on. What it loses is its thrust:
//!
//! ```text
//! thrust = 1500 * inertia * turns a second lost in the tick
//! ```
//!
//! The load grows with the speed of the blades through the water - their
//! turning, less how fast the vehicle already goes - and is ten times as
//! large under water as in air. `force_emitter_max_force` is no limit of
//! the force: a thousandth of it is the propeller's inertia, and its
//! weight in the island.
//!
//! Two steps a tick: [`inflow`] in step B (`sub_140252240`) measures how
//! fast the vehicle moves along the propeller's axis, [`tick`] in step C
//! (`sub_140252E50`) does the rest. Of the original's force emitters this
//! is the water propeller in full; for those that work on air (fans,
//! aircraft propellers) the same formulas run, without what rotors add.

use std::f32::consts::PI;

use super::attributes::{Attributes, FLAG_PITCH_INPUT, FLAG_WATER_PROPELLER};
use super::torque::Slot;
use super::{dot, limited, scale, BodyFrame, Mount, Push, V3};
use crate::space::Wake;

/// What is left of the speed before the load is worked out (0x1409AD79C).
const KEEP: f32 = 0.9999;
/// Where along a blade its speed is taken: three quarters out
/// (0x1409AD6A4).
const BLADE_POINT: f32 = 0.75;
/// The share of the blades' work that loads the shaft (0x1409AD534).
const LOAD: f32 = 0.32;
/// Water loads a propeller this many times as much as air.
const WATER: f32 = 10.0;
/// Newtons for each turn a second lost, per unit of inertia (0x1409AE060).
const THRUST: f32 = 1500.0;
/// The most a propeller accelerates its vehicle, in m/s2.
const THRUST_MOST: f32 = 100.0;

/// Which way a propeller pushes its vehicle when its shaft turns forward
/// and its blades are pitched forward: along the definition's `force_dir`,
/// as the component is turned. Read [D] in `sub_140252E50`: the force is
/// `C (force_dir - 0.4 tilt)` (0x140253589..0x140253646; the tilt is a
/// rotor's cyclic) times `+-1` of `comp+1880` times `lost * I * 1500 *
/// efficiency * sign(pitch)` (0x14025328F, 0x140253686), pushed with a
/// limit of 100 M (0x1402537C6).
pub const THRUST_DIRECTION: f32 = 1.0;

/// The mirror flag `s1` of a propeller (`comp+1880`, set by
/// `sub_140251D30` 0x140251E21 / 0x140251E3B): set for one whose `force_dir`
/// has an x part when it is mirrored in x, one with a z part when mirrored
/// in z - the z test comes second and wins when both are there; one that
/// pushes along its y never. It turns the push round, and the mirrored
/// copy's `force_dir` (`sub_1402380A0`) is turned round on that axis too:
/// such a part pushes as it did unmirrored, while one mirrored across the
/// axis it pushes along (y) pushes the other way.
pub fn reversed(mount: &Mount, force_dir: V3) -> bool {
    if force_dir[2] != 0.0 {
        mount.mirrored(2)
    } else if force_dir[0] != 0.0 {
        mount.mirrored(0)
    } else {
        false
    }
}

/// A propeller as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerParams {
    /// The component's origin from the body's centre of mass, in the
    /// body's frame: where the thrust acts - not where the blades are.
    pub position: V3,
    /// Which way it pushes, in the body's frame.
    pub direction: V3,
    /// `force_emitter_max_force / 1000` (`sub_140251E90`); times an
    /// eighth of the active blade count for one with adjustable blades.
    pub inertia: f32,
    /// Whether that weight is proportional to active blade count
    /// (`sub_140251E90`).
    pub blade_count_scales_inertia: bool,
    /// Metres the blades' working point goes for each turn:
    /// `2 pi * 0.75 * rotation_speed * blade_physics_length`.
    pub advance: f32,
    pub blade_efficiency: f32,
    pub efficiency: f32,
    /// How many blades (`blade_count` of the component; 4 when left out).
    pub blades: f32,
    /// It pushes on water, and only under it.
    pub water: bool,
    /// `force_emitter_rotation_speed` (def+2100): how fast it is shown
    /// turning.
    pub rotation_speed: f32,
}

impl PropellerParams {
    /// `flags` and `drive` are the definition's, `blade_count` what the
    /// vehicle states for the component (4 when it states none), `mount`
    /// where the vehicle has it.
    pub fn new(flags: u64, drive: &Attributes, blade_count: u32, mount: &Mount) -> PropellerParams {
        let blades = blade_count as f32;
        let blade_count_scales_inertia = flags & FLAG_PITCH_INPUT != 0;
        let share = if blade_count_scales_inertia { blades / 8.0 } else { 1.0 };
        let sign = THRUST_DIRECTION * if reversed(mount, drive.force_dir) { -1.0 } else { 1.0 };
        PropellerParams {
            position: mount.position,
            // The mirrored copy's `force_dir` (`sub_1402380A0`), as a
            // rotor's ([`crate::flight::rotor::RotorParams::new`]).
            direction: scale(mount.turn(mount.mirror(drive.force_dir)), sign),
            inertia: drive.force_emitter_max_force * share / 1000.0,
            blade_count_scales_inertia,
            advance: 2.0 * PI * BLADE_POINT * drive.force_emitter_rotation_speed * drive.force_emitter_blade_physics_length,
            blade_efficiency: drive.force_emitter_blade_efficiency,
            efficiency: drive.force_emitter_efficiency,
            blades,
            water: flags & FLAG_WATER_PROPELLER != 0,
            rotation_speed: drive.force_emitter_rotation_speed,
        }
    }
}

/// A propeller as it is.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PropellerState {
    /// `prop_vel`: its own speed, in turns a second.
    pub prop_vel: f32,
    /// `render_rotation_vel`: the speed it is shown turning at.
    pub render_rotation_vel: f32,
    /// How fast the water comes at the blades from the vehicle's own
    /// motion, in m/s (`comp+620`).
    pub inflow: f32,
    /// `blade_pitch`: what the vehicle states, or the definition's
    /// `force_emitter_default_pitch` - 1 for a plain propeller, 0 for one
    /// with adjustable blades.
    pub blade_pitch: f32,
    /// What its "Pitch" input adds.
    pub collective: f32,
    /// `prop_rot`: how far it is shown turned, in radians.
    pub prop_rot: f32,
    /// `folded` (comp+624): set only by the fold press of a propeller
    /// that is not a water one (`vehicle_state_layout.md` 4, class 2),
    /// which this server does not have yet; a spawned one is unfolded.
    pub folded: bool,
}

impl PropellerState {
    pub fn new(blade_pitch: f32) -> PropellerState {
        PropellerState { blade_pitch, ..PropellerState::default() }
    }

    /// The pitch of the blades, -1 to 1.
    fn pitch(&self) -> f32 {
        (self.blade_pitch + self.collective).clamp(-1.0, 1.0)
    }
}

/// Where a propeller's thrust acts, in the world: the place to ask the
/// water's height for.
pub fn place(p: &PropellerParams, body: &BodyFrame) -> [f64; 3] {
    body.point(body.turn(p.position))
}

/// Step B (`sub_140252240`): how fast the medium meets the blades
/// because the vehicle moves. `wind` counts for a propeller that works on
/// air; the water's own motion is not looked at.
pub fn inflow(p: &PropellerParams, state: &mut PropellerState, body: &BodyFrame, wind: V3) {
    // A folded one keeps what it had (`read_aero.md` 4.1, line 2).
    if state.folded {
        return;
    }
    let sign = if state.blade_pitch + state.collective >= 0.0 { 1.0 } else { -1.0 };
    let direction = body.turn(p.direction);
    let moving = body.velocity_at(body.turn(p.position));
    let meeting = if p.water { scale(moving, -1.0) } else { [wind[0] - moving[0], wind[1] - moving[1], wind[2] - moving[2]] };
    state.inflow = sign * dot(direction, meeting);
}

/// Step C (`sub_140252E50`): the propeller meets its island, loses speed
/// to its load, and pushes. `height` is how far its origin ([`place`]) is
/// above the water - under water when negative; `air` how thick the air
/// is there, 1 at sea level, which counts for one that works on air;
/// `inside` whether it sits in a closed compartment of the hull, where it
/// pushes nothing.
pub fn tick(p: &PropellerParams, state: &mut PropellerState, body: &BodyFrame, height: f32, air: f32, inside: bool, slot: &mut Slot) -> Option<Push> {
    // Folded (0x140252E7C -> 0x1402541D8): it gives its island its speed
    // and turns at half the island's, and nothing else - no load, no
    // push, not shown turning, its shown speed as it was.
    if state.folded {
        if slot.joined() {
            state.prop_vel = slot.exchange(p.inertia, state.prop_vel) * 0.5;
        }
        return None;
    }
    if slot.joined() {
        // What goes to the island is the speed the last tick's load left.
        state.render_rotation_vel = state.prop_vel;
        state.prop_vel = slot.exchange(p.inertia, state.prop_vel);
    }
    let speed = state.prop_vel * KEEP;
    let pitch = state.pitch();
    let work = (p.advance * speed * pitch + pitch * state.inflow) * p.blade_efficiency * p.blades * LOAD;
    let mut load = if p.inertia > 0.0 { (0.5 * work / p.inertia).clamp(-10.0, 10.0) } else { 0.0 };
    if height < 0.0 {
        load *= WATER;
    }
    let lost = speed * load * load / (1.0 + load * load);
    state.prop_vel = speed - lost;
    let thrust = lost * p.inertia * THRUST * p.efficiency * if pitch >= 0.0 { 1.0 } else { -1.0 };
    turn_shown(p, state);
    // A water propeller pushes only under the water, the others only
    // above it.
    let working = if p.water { height <= 0.0 } else { height >= 0.0 };
    if !working || inside {
        return None;
    }
    let force = scale(body.turn(p.direction), thrust * if p.water { 1.0 } else { air });
    Some(Push { force: limited(force, THRUST_MOST, body.mass), at: place(p, body), wake: Wake::OnChange })
}

/// How far it is shown turned, each tick whether it pushes or not
/// (`sub_140252E50` 0x140253CE4..0x140253D5E): a water propeller (flag 2)
/// back by twice its shown speed times `rotation_speed` a second, the
/// others forward by half of it.
fn turn_shown(p: &PropellerParams, state: &mut PropellerState) {
    let v = state.render_rotation_vel * p.rotation_speed;
    let turned = if p.water { state.prop_rot - (v + v) / 60.0 } else { v * 0.5 / 60.0 + state.prop_rot };
    state.prop_rot = turned % std::f32::consts::TAU;
}

#[cfg(test)]
mod tests {
    use super::super::motor::{self, MotorParams, MotorState};
    use super::super::torque::Net;
    use super::super::Infinite;
    use super::*;

    /// The game's `propeller` and `large_propeller` (5.1).
    fn kind(large: bool) -> (u64, Attributes) {
        let (force, length, blades) = if large { (100000.0, 0.5, 0.15) } else { (20000.0, 0.25, 0.075) };
        let drive = Attributes {
            force_emitter_max_force: force,
            force_emitter_blade_physics_length: length,
            force_emitter_blade_efficiency: blades,
            force_emitter_default_pitch: 1.0,
            force_dir: [0.0, -1.0, 0.0],
            ..Attributes::default()
        };
        (0x80003, drive)
    }

    /// At the stern, its y along the body's -z: it pushes toward +z.
    fn astern() -> Mount {
        Mount::new([0, 0, -8], [1, 0, 0, 0, 0, -1, 0, 1, 0], 0, [0.0, 0.25, 0.0])
    }

    fn propeller(large: bool) -> PropellerParams {
        let (flags, drive) = kind(large);
        PropellerParams::new(flags, &drive, 4, &astern())
    }

    fn boat(velocity: V3) -> BodyFrame {
        BodyFrame::new([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], velocity, [0.0; 3], 100_000.0)
    }

    /// `prop_rot` (0x140253CE4..0x140253D5E): a water propeller turns back
    /// by `2 v s / 60` a tick, `v` its shown speed and `s` its
    /// `rotation_speed`, within a turn; one on air forward by `v s / 120`;
    /// also a tick it pushes nothing.
    #[test]
    fn a_propeller_is_shown_turning_by_its_shown_speed() {
        let (flags, mut drive) = kind(false);
        drive.force_emitter_rotation_speed = 3.0;
        let p = PropellerParams::new(flags, &drive, 4, &astern());
        let mut state = PropellerState { render_rotation_vel: 5.0, ..PropellerState::new(1.0) };
        turn_shown(&p, &mut state);
        assert_eq!(state.prop_rot, -(15.0f32 + 15.0) / 60.0);
        for _ in 0..20 {
            turn_shown(&p, &mut state);
        }
        assert!(state.prop_rot > -std::f32::consts::TAU && state.prop_rot < 0.0, "{}", state.prop_rot);
        let air = PropellerParams { water: false, ..p };
        let mut state = PropellerState { render_rotation_vel: 5.0, ..PropellerState::new(1.0) };
        turn_shown(&air, &mut state);
        assert_eq!(state.prop_rot, 15.0 * 0.5 / 60.0);
        // Out of the water, pushing nothing, it still turns.
        let mut slot = Slot::default();
        let mut state = PropellerState { prop_vel: 10.0, render_rotation_vel: 5.0, ..PropellerState::new(1.0) };
        assert_eq!(tick(&p, &mut state, &boat([0.0; 3]), 1.0, 1.0, false, &mut slot), None);
        assert_eq!(state.prop_rot, -0.5);
    }

    /// Folded (0x140252E7C -> 0x1402541D8): no push, not turned, its
    /// inflow and shown speed kept; alone on no island its speed stays.
    #[test]
    fn a_folded_propeller_pushes_nothing_and_keeps_what_it_shows() {
        let air = PropellerParams { water: false, ..propeller(false) };
        let mut slot = Slot::default();
        let mut state = PropellerState { prop_vel: 10.0, render_rotation_vel: 5.0, inflow: 2.0, prop_rot: 1.0, folded: true, ..PropellerState::new(1.0) };
        inflow(&air, &mut state, &boat([0.0, 0.0, 30.0]), [0.0; 3]);
        assert_eq!(tick(&air, &mut state, &boat([0.0; 3]), 1.0, 1.0, false, &mut slot), None);
        assert_eq!((state.prop_vel, state.render_rotation_vel, state.inflow, state.prop_rot), (10.0, 5.0, 2.0, 1.0));
    }

    #[test]
    fn a_propeller_is_what_the_note_makes_of_it() {
        let p = propeller(false);
        // 5.2: c = 1.1781 metres a turn, inertia 20.
        assert!((p.advance - 1.1781).abs() < 1e-4 && p.inertia == 20.0 && p.water, "{p:?}");
        assert_eq!((p.position, p.direction), ([0.0, -0.25, -2.0], [0.0, 0.0, 1.0]));
        assert!((propeller(true).advance - 2.3562).abs() < 1e-4 && propeller(true).inertia == 100.0);
        // One with adjustable blades weighs by its blades. One whose push
        // has an x part, mirrored in x, has `s1` set and its mirrored
        // definition's `force_dir` turned round (`sub_1402380A0`): the two
        // cancel. One pushing along its y, mirrored in y, pushes the other
        // way.
        let (_, drive) = kind(false);
        let pitch = PropellerParams::new(7, &drive, 6, &astern());
        assert_eq!(pitch.inertia, 20.0 * 6.0 / 8.0);
        let sideways = Attributes { force_dir: [1.0, 0.0, 0.0], ..drive };
        let mirrored = Mount { mirror: 1, ..astern() };
        assert_eq!(PropellerParams::new(3, &sideways, 4, &astern()).direction, [THRUST_DIRECTION, 0.0, 0.0]);
        assert!(reversed(&mirrored, sideways.force_dir));
        assert_eq!(PropellerParams::new(3, &sideways, 4, &mirrored).direction, [THRUST_DIRECTION, 0.0, 0.0]);
        assert!(!reversed(&Mount { mirror: 7, ..astern() }, [0.0, -1.0, 0.0]));
        assert_eq!(PropellerParams::new(3, &drive, 4, &Mount { mirror: 2, ..astern() }).direction, [0.0, 0.0, -1.0]);
        assert_eq!(PropellerParams::new(3, &drive, 4, &Mount { mirror: 5, ..astern() }).direction, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn thrust_is_the_speed_a_propeller_loses() {
        // The note's check value: at 10 turns a second, standing, under
        // water: load 0.283, 0.740 turns a second lost, 22.2 kN.
        let p = propeller(false);
        let mut slot = Slot::default();
        let mut state = PropellerState { prop_vel: 10.0 / KEEP, ..PropellerState::new(1.0) };
        inflow(&p, &mut state, &boat([0.0; 3]), [0.0; 3]);
        let push = tick(&p, &mut state, &boat([0.0; 3]), -1.0, 1.0, false, &mut slot).unwrap();
        assert!((10.0 - state.prop_vel - 0.740).abs() < 1e-3, "{}", state.prop_vel);
        assert!((push.force[2] - 22_200.0 * THRUST_DIRECTION).abs() < 30.0 && push.force[0] == 0.0, "{push:?}");
        assert_eq!((push.at, push.wake), ([0.0, -0.25, -2.0], Wake::OnChange));
        // Out of the water it pushes nothing and is loaded ten times less.
        let mut state = PropellerState { prop_vel: 10.0 / KEEP, ..PropellerState::new(1.0) };
        assert_eq!(tick(&p, &mut state, &boat([0.0; 3]), 0.5, 1.0, false, &mut slot), None);
        let x = 0.0283f32;
        assert!((10.0 - state.prop_vel - 10.0 * x * x / (1.0 + x * x)).abs() < 1e-4, "{}", state.prop_vel);
        // Inside a closed hull it turns in the water and pushes nothing.
        let mut state = PropellerState { prop_vel: 10.0, ..PropellerState::new(1.0) };
        assert_eq!(tick(&p, &mut state, &boat([0.0; 3]), -1.0, 1.0, true, &mut slot), None);
        assert!(state.prop_vel < 9.5);
        // The faster the vehicle already goes, the less: nothing when it
        // goes as fast as the blades advance.
        let going = boat([0.0, 0.0, 10.0 * p.advance * THRUST_DIRECTION]);
        let mut state = PropellerState { prop_vel: 10.0 / KEEP, ..PropellerState::new(1.0) };
        inflow(&p, &mut state, &going, [0.0; 3]);
        assert!((state.inflow + 10.0 * p.advance).abs() < 1e-4, "{}", state.inflow);
        let push = tick(&p, &mut state, &going, -1.0, 1.0, false, &mut slot).unwrap();
        assert!(push.force[2].abs() < 1.0, "{push:?}");
        // Backwards: a shaft turning the other way, or the blades pitched
        // the other way, push the other way.
        let mut state = PropellerState { prop_vel: -10.0, ..PropellerState::new(1.0) };
        let push = tick(&p, &mut state, &boat([0.0; 3]), -1.0, 1.0, false, &mut slot).unwrap();
        assert!(push.force[2] * THRUST_DIRECTION < -20_000.0 && state.prop_vel > -9.5, "{push:?}");
        let mut state = PropellerState { prop_vel: 10.0, ..PropellerState::new(-1.0) };
        let push = tick(&p, &mut state, &boat([0.0; 3]), -1.0, 1.0, false, &mut slot).unwrap();
        assert!(push.force[2] * THRUST_DIRECTION < -20_000.0, "{push:?}");
        // No pitch, no load and no push.
        let mut state = PropellerState { prop_vel: 10.0, ..PropellerState::new(0.0) };
        let push = tick(&p, &mut state, &boat([0.0; 3]), -1.0, 1.0, false, &mut slot).unwrap();
        assert!(push.force == [0.0; 3] && (state.prop_vel - 9.999).abs() < 1e-5);
        // A light vehicle is not pushed harder than 100 m/s2.
        let mut state = PropellerState { prop_vel: 10.0, ..PropellerState::new(1.0) };
        let mut light = boat([0.0; 3]);
        light.mass = 50.0;
        let push = tick(&p, &mut state, &light, -1.0, 1.0, false, &mut slot).unwrap();
        assert!((push.force[2].abs() - 5000.0).abs() < 0.5, "{push:?}");
    }

    /// A motor and a propeller on one island, standing under water, full
    /// throttle: the island's speed and the thrust when they have settled.
    fn settled(motor: MotorParams, p: &PropellerParams) -> (f32, f32) {
        let mut net = Net::new(&[0, 0], 1);
        let (mut turning, mut state) = (MotorState::default(), PropellerState::new(1.0));
        let frame = boat([0.0; 3]);
        let mut thrust = 0.0;
        for _ in 0..2000 {
            net.solve();
            motor::tick(&motor, &mut turning, 1.0, false, &mut net.slots[0], &mut Infinite);
            inflow(p, &mut state, &frame, [0.0; 3]);
            thrust = tick(p, &mut state, &frame, -1.0, 1.0, false, &mut net.slots[1]).unwrap().force[2] * THRUST_DIRECTION;
        }
        (net.islands[0].rps, thrust)
    }

    #[test]
    fn motor_and_propeller_settle_where_the_note_works_out() {
        // 5.2: island speed and thrust, standing still.
        let small = MotorParams { max_force: 2.0, magnitude: 1.2 };
        let medium = MotorParams { max_force: 60.0, magnitude: 1.1 };
        for (motor, large, rps, kilonewtons) in [(small, false, 6.3, 5.9), (medium, false, 18.6, 120.0), (medium, true, 13.5, 173.0)] {
            let (turns, thrust) = settled(motor, &propeller(large));
            eprintln!("vehicle motor {} with {} propeller: {turns:.2} turns a second, {:.1} kN", motor.max_force, if large { "large" } else { "small" }, thrust / 1000.0);
            assert!((turns - rps).abs() < 0.06 * rps && (thrust / 1000.0 - kilonewtons).abs() < 0.06 * kilonewtons, "{turns} {thrust}");
        }
    }
}
