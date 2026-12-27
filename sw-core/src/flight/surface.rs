//! Wings, control surfaces, fins and rudders (class 18) in the air.
//!
//! One function of the original runs all of them (`sub_1402F2810`, step
//! B; `flight.md`, 3). A surface is a **plate that pushes only along its
//! own normal**: against the speed the air has along that normal, times
//! how much faster than 15 m/s the plate goes. Below 15 m/s there is
//! nothing at all. There is no lift curve, no stall and no drag along the
//! plate; "lift" and "drag" are the two parts of that one force. A wing
//! adds a push along its normal that does not ask for an angle of attack
//! - its camber - as long as it goes forward. An input turns the plate of
//! a control surface, at once, as long as there is electricity.
//!
//! The strength goes by the body's mass, up to 6667 kg: what a surface
//! does to a light vehicle does not depend on the vehicle's weight. And
//! no one surface pushes harder than gives its vehicle 5 m/s2.
//!
//! What [`crate::drive::rudder`] has of the class - the plate in the
//! water - is here as well, so that one call does a part wherever it is:
//! the few lines of the water's formula are written out a second time
//! (the rudder's own file is left as it is), with the mirroring as the
//! flight note has it. What keels add in the water is left out.

use crate::drive::attributes::Attributes;
use crate::drive::{add, dot, length, limited, scale, sub, turned, unit, BodyFrame, Electricity, Mount, Push, V3};
use crate::flight::air::{air, AIR_SPEED_THRESHOLD};
use crate::flight::attributes::RUDDER_WING;
use crate::space::Wake;

/// Which way a positive angle turns a plate's normal about its hinge: the
/// right-handed way, read in the code (see the rudder's constant, which
/// this is). It decides which way ailerons, elevators and rudders push.
pub use crate::drive::rudder::TURN_DIRECTION;

/// A wing's camber pushes against its plate's normal: the original adds
/// `(-n) * pow(ahead, 5) * e * (1 - wet) * 3 * full * strength`
/// (0x1402F3B77..0x1402F3BB5, `v215 = -n.x`, `v213 = -n.y`, `v214 = -n.z`)
/// [D]. For the game's wings (normal along the definition's -x) that is
/// along +x.
pub const WING_LIFT: f32 = 1.0;
/// A wing's front is against its hinge axis, mirrored with the part
/// (`def+3616` times the mirror's signs, turned by the plate and the
/// component, 0x1402F39B0..0x1402F3AC5): `ahead = -(v / |v|) . chord`
/// (0x1402F3B19), and the camber counts only while that is above 0 [D].
/// For the game's wings (hinge along -z) the front is +z.
pub const WING_FORWARD: f32 = 1.0;

/// The plate's strength per kilogram of its body (0x1409AD240), and the
/// most of it (0x1409AD4B0).
const STRENGTH: f32 = 3e-5;
const STRENGTH_MOST: f32 = 0.2;
/// Newtons per unit of `rudder_surface_area` (0x1409ADF08).
const AREA: f32 = 24.0;
/// The camber: its size (0x1409ADBF0), the power of how straight the wing
/// flies (0x1409ADD38), and over how many m/s above the threshold it
/// comes in (0x1409ADF0C).
const CAMBER: f32 = 3.0;
const CAMBER_POWER: f32 = 5.0;
const CAMBER_FULL: f32 = 25.0;
/// The most a surface accelerates its vehicle, in m/s2.
const FORCE_MOST: f32 = 5.0;
/// Electricity wanted for each unit the plate is asked to turn (the
/// rudder's, 0x1402F28F3).
const DRAW: f32 = crate::drive::rudder::DRAW;
/// In the water (`drive_chain.md`, 5.3): newtons for each m/s, the most of
/// it (half the body's mass otherwise). The plate is wet from a quarter of
/// a metre under the water up to a quarter above it, in between in both,
/// and no more speed than 50 m/s counts: [`crate::drive::rudder::wetness`],
/// [`crate::drive::rudder::water_push`].
const WATER_STRENGTH_MOST: f32 = 400.0;

/// Whether a surface negates its input (`comp+368`, `sub_1402F2480`):
/// when exactly one of the two axes across its hinge is mirrored. With
/// the plate's normal mirrored as the part is, that makes a mirrored
/// surface move and push as the mirror image of the other for the same
/// input: a pair works as elevators or flaps on one signal, and ailerons
/// need opposite ones. Read [D] in `sub_1402F2480` (0x1402F2503..
/// 0x1402F256B): on the definition's own axis, `x` first, then `y`, then `z`.
pub fn reversed(mount: &Mount, hinge: V3) -> bool {
    let (x, y, z) = (mount.mirrored(0), mount.mirrored(1), mount.mirrored(2));
    if hinge[0] != 0.0 {
        y ^ z
    } else if hinge[1] != 0.0 {
        x ^ z
    } else if hinge[2] != 0.0 {
        x ^ y
    } else {
        false
    }
}

/// A surface as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceParams {
    /// Where the plate's force acts, from the body's centre of mass in
    /// the body's frame: half a metre along the component's y from its
    /// origin.
    pub position: V3,
    /// The hinge (`dynamic_rotation_axes`, which a mirrored part keeps as
    /// it is) and the plate's normal when it is not turned
    /// (`dynamic_side_axis`, likewise not mirrored: `n = obj.rot (R_comp Q)
    /// def+0xE2C`, `read_aero.md` 5.1 line 11 - only the point and the
    /// wing's front take the mirror), in the body's frame. The plate's push
    /// does not care which way the normal points; a wing's camber does.
    pub hinge: V3,
    pub side: V3,
    /// For a wing: the hinge axis mirrored with the part, in the body's
    /// frame. The wing's front is against it.
    pub chord: V3,
    /// How far the plate turns, in radians, for inputs of -1 and 1.
    pub least: f32,
    pub most: f32,
    /// `rudder_surface_area`.
    pub area: f32,
    /// `rudder_type` 1.
    pub wing: bool,
    pub reversed: bool,
}

impl SurfaceParams {
    pub fn new(drive: &Attributes, mount: &Mount) -> SurfaceParams {
        let signs = mount.signs();
        let mirrored = |v: V3| [v[0] * signs[0], v[1] * signs[1], v[2] * signs[2]];
        SurfaceParams {
            position: add(mount.position, scale(mount.turn([0.0, 1.0, 0.0]), 0.5 * signs[1])),
            hinge: unit(mount.turn(drive.dynamic_rotation_axes)),
            side: mount.turn(drive.dynamic_side_axis),
            chord: mount.turn(mirrored(drive.dynamic_rotation_axes)),
            least: drive.dynamic_min_rotation,
            most: drive.dynamic_max_rotation,
            area: drive.rudder_surface_area,
            wing: drive.rudder_type == RUDDER_WING,
            reversed: reversed(mount, drive.dynamic_rotation_axes),
        }
    }
}

/// A surface as it is: the `input_rotation` and `rotation` of its state.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SurfaceState {
    /// What it was last able to follow of its input, -1 to 1.
    pub input_rotation: f32,
    /// The plate's angle, in radians.
    pub rotation: f32,
}

/// What a surface pushes with in a tick: one force from the air, one
/// from the water, both only within a quarter of a metre of the surface
/// of the water.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Forces {
    pub air: Option<Push>,
    pub water: Option<Push>,
}

impl Forces {
    pub fn iter(&self) -> impl Iterator<Item = &Push> {
        self.air.iter().chain(self.water.iter())
    }
}

/// Where a surface's force acts, in the world: the place to ask the
/// water's height for.
pub fn place(p: &SurfaceParams, body: &BodyFrame) -> [f64; 3] {
    body.point(body.turn(p.position))
}

/// The plate's normal as it is turned now, in the world.
pub fn normal(p: &SurfaceParams, state: &SurfaceState, body: &BodyFrame) -> V3 {
    body.turn(turned(p.side, p.hinge, state.rotation * TURN_DIRECTION))
}

/// One tick of a surface (`sub_1402F2810`, step B). `input` is its number
/// input ("Rotation"; a wing has none: 0), `height` how far [`place`] is
/// above the water, `wind` the wind at the body, `inside` whether the
/// part sits in a closed compartment of the hull, where it pushes
/// nothing.
///
/// In the air the plate's strength goes by the mass of the body the part
/// is on (`body.body_mass`, `obj+8`), its limit `5 M` by the body's whole
/// group (`body.mass`), as `sub_1402F2810` takes them (`read_aero.md`
/// 5.1).
pub fn tick(
    p: &SurfaceParams,
    state: &mut SurfaceState,
    input: f32,
    damaged: bool,
    body: &BodyFrame,
    height: f32,
    wind: V3,
    inside: bool,
    electricity: &mut impl Electricity,
) -> Forces {
    let asked = if damaged { 0.0 } else { input };
    // The rudder's bound (0x1402F28CC): no number is -1.
    let wanted = crate::drive::bounded(if p.reversed { -asked } else { asked }, -1.0, 1.0);
    let change = wanted - state.input_rotation;
    let need = change.abs() * DRAW;
    if need > 0.0 {
        // Powered, it follows at once; without, it does not move at all.
        state.input_rotation += (electricity.consume(need) / need).clamp(0.0, 1.0) * change;
    }
    state.rotation = crate::drive::rudder::rotation(p.least, p.most, state.input_rotation);
    forces(p, state, body, height, wind, inside)
}

/// What a surface pushes with, its plate turned as `state` has it: the
/// second half of [`tick`]. For a part whose input and electricity were
/// already taken in this tick - the rudder's ([`crate::drive::rudder::tick`])
/// - so that the one plate of the original (`sub_1402F2810` follows its
/// input once, 0x1402F290B) draws once.
pub fn forces(p: &SurfaceParams, state: &SurfaceState, body: &BodyFrame, height: f32, wind: V3, inside: bool) -> Forces {
    let mut forces = Forces::default();
    if inside {
        return forces;
    }
    let wet = crate::drive::rudder::wetness(height);
    let rel = body.turn(p.position);
    let at = body.point(rel);
    let normal = normal(p, state, body);
    let moving = body.velocity_at(rel);
    if wet > 0.0 {
        // Half the mass of the part's own body (`obj+8`, 0x1402F2EF9).
        let strength = WATER_STRENGTH_MOST.min(body.body_mass * 0.5);
        let area = crate::drive::rudder::area(p.area);
        let force = crate::drive::rudder::water_push(normal, moving, strength, wet, area);
        forces.water = Some(Push { force: limited(force, FORCE_MOST, body.mass), at, wake: Wake::Never });
    }
    if wet < 1.0 {
        let through = sub(moving, wind);
        let speed = length(through);
        let e = (speed - AIR_SPEED_THRESHOLD).max(0.0);
        if e > 0.0 {
            // `fminf(0.2, obj+8 * 3e-5)` (0x1402F3841).
            let strength = STRENGTH_MOST.min(body.body_mass * STRENGTH);
            let dry = 1.0 - wet;
            // Each component as the original multiplies it,
            // `(((-n_i * v) * strength) * dry) * e` (0x1402F3959..0x1402F3963).
            let v = dot(through, normal);
            let mut force = normal.map(|n| -n * v * strength * dry * e);
            if p.wing {
                // `x > 0 ? (x >= 1 ? 1 : x) : 0` of `(speed - 15) / 25`
                // (0x1402F3A5B..0x1402F3AD7).
                let full = crate::drive::rudder::share((speed - AIR_SPEED_THRESHOLD) / CAMBER_FULL);
                // How straight ahead the wing goes: 1 nose first, nothing
                // sideways or backwards. Each component of the speed is
                // divided first: `-(((y / s) * cy + (x / s) * cx) + (z / s) * cz)`
                // (0x1402F3B19).
                let chord = scale(body.turn(p.chord), WING_FORWARD);
                let ahead = -dot(through.map(|t| t / speed), chord);
                if ahead > 0.0 && full > 0.0 {
                    // `(pow(ahead, 5) * e) * dry`, then per component
                    // `((((-n_i * that) * 3) * full) * strength) + F_i`
                    // (0x1402F3B57..0x1402F3BB5).
                    let lift = ahead.powf(CAMBER_POWER) * e * dry;
                    force = [0, 1, 2].map(|i| -normal[i] * WING_LIFT * lift * CAMBER * full * strength + force[i]);
                }
            }
            // `(area * 24) * air(y)` (0x1402F3C18).
            let force = scale(force, p.area * AREA * air(at[1]));
            forces.air = Some(Push { force: limited(force, FORCE_MOST, body.mass), at, wake: Wake::Never });
        }
    }
    forces
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::{Infinite, Unpowered};

    const UPRIGHT: [i32; 9] = [1, 0, 0, 0, 1, 0, 0, 0, 1];

    /// The game's wings and control surfaces (3.4): hinge along -z, the
    /// plate's normal along -x.
    fn kind(area: f32, wing: bool) -> Attributes {
        Attributes {
            rudder_surface_area: area,
            rudder_type: u32::from(wing),
            dynamic_min_rotation: -0.785398,
            dynamic_max_rotation: 0.785398,
            dynamic_rotation_axes: [0.0, 0.0, -1.0],
            dynamic_side_axis: [-1.0, 0.0, 0.0],
            ..Attributes::default()
        }
    }

    /// A body of 2000 kg whose surfaces, put in at its centre of mass as
    /// their definitions lie, act at a height of 10 m.
    fn flying(velocity: V3) -> BodyFrame {
        BodyFrame::new([0.0, 9.5, 0.0], [0.0, 0.0, 0.0, 1.0], velocity, [0.0; 3], 2000.0)
    }

    /// Going at `speed`, the air meeting the plate's -x face at `alpha`
    /// degrees: the force's size, and its parts across and against the
    /// motion.
    fn wing_at(area: f32, speed: f32, alpha: f32) -> (f32, f32, f32) {
        let p = SurfaceParams::new(&kind(area, true), &Mount::new([0, 0, 0], UPRIGHT, 0, [0.0; 3]));
        let (s, c) = alpha.to_radians().sin_cos();
        let going = [-speed * s, 0.0, speed * c];
        let push = tick(&p, &mut SurfaceState::default(), 0.0, false, &flying(going), 10.0, [0.0; 3], false, &mut Infinite).air.unwrap();
        assert_eq!((push.at, push.wake), ([0.0, 10.0, 0.0], Wake::Never));
        let drag = -dot(push.force, going) / speed;
        (length(push.force), dot(push.force, [c, 0.0, s]), drag)
    }

    #[test]
    fn a_wing_lifts_as_the_note_works_out() {
        // flight.md 3.4: what is applied, lift, drag.
        for (area, speed, alpha, applied, lift, drag) in [
            (8.0, 50.0, 5.0, 2940.0, 2929.0, 256.0),
            (8.0, 50.0, 0.0, 1208.0, 1208.0, 0.0),
            (8.0, 30.0, 5.0, 756.0, 753.0, 66.0),
            (8.0, 100.0, 5.0, 10_000.0, 9962.0, 872.0),
            (40.0, 50.0, 5.0, 10_000.0, 9962.0, 872.0),
        ] {
            let (size, up, back) = wing_at(area, speed, alpha);
            assert!((size - applied).abs() < 1.5 && (up * WING_LIFT - lift).abs() < 1.5 && (back - drag).abs() < 1.5, "{area} {speed} {alpha}: {size} {up} {back}");
        }
        // Nothing at 15 m/s; the camber comes in up to 40 m/s.
        let p = SurfaceParams::new(&kind(8.0, true), &Mount::new([0, 0, 0], UPRIGHT, 0, [0.0; 3]));
        let felt = |going: V3| tick(&p, &mut SurfaceState::default(), 0.0, false, &flying(going), 10.0, [0.0; 3], false, &mut Infinite).air;
        assert_eq!(felt([0.0, 0.0, 15.0]), None);
        let (slow, full) = (felt([0.0, 0.0, 27.5]).unwrap().force[0], felt([0.0, 0.0, 40.0]).unwrap().force[0]);
        // k e 3 t area 24 air: 0.06 * 12.5 * 3 * 0.5 * 192, and 0.06 * 25 * 3 * 192.
        assert!((slow * WING_LIFT - 216.0 * 0.9988).abs() < 0.3 && (full * WING_LIFT - 864.0 * 0.9988).abs() < 1.0, "{slow} {full}");
        // Flown backwards, or sideways, a wing is a plate: nothing at no
        // angle.
        assert!(length(felt([0.0, 0.0, -50.0]).unwrap().force) < 1e-3 && length(felt([0.0, 50.0, 0.0]).unwrap().force) < 1e-3);
        // The wind counts: standing in a gale from ahead it lifts.
        let gale = tick(&p, &mut SurfaceState::default(), 0.0, false, &flying([0.0; 3]), 10.0, [0.0, 0.0, -50.0], false, &mut Infinite).air.unwrap();
        assert!((gale.force[0] * WING_LIFT - 1208.0).abs() < 1.5);
        // A wing has no input to follow: its plate stays straight.
        let mut state = SurfaceState::default();
        tick(&p, &mut state, 0.0, false, &flying([0.0; 3]), 10.0, [0.0; 3], false, &mut Infinite);
        assert_eq!(state.rotation, 0.0);
        // Upside down, it pushes down: lift is along the part's own +x.
        let over = SurfaceParams::new(&kind(8.0, true), &Mount::new([0, 0, 0], [-1, 0, 0, 0, -1, 0, 0, 0, 1], 0, [0.0; 3]));
        let mut low = flying([0.0, 0.0, 50.0]);
        low.centre[1] = 10.5;
        let push = tick(&over, &mut SurfaceState::default(), 0.0, false, &low, 10.0, [0.0; 3], false, &mut Infinite).air.unwrap();
        assert!((push.force[0] * WING_LIFT + 1208.0).abs() < 1.5, "{push:?}");
    }

    #[test]
    fn the_strength_goes_by_the_bodys_mass_up_to_a_limit() {
        let p = SurfaceParams::new(&kind(2.0, true), &Mount::new([0, 0, 0], UPRIGHT, 0, [0.0; 3]));
        let lift = |mass: f32| {
            let mut body = flying([0.0, 0.0, 50.0]);
            body.mass = mass;
            body.body_mass = mass;
            tick(&p, &mut SurfaceState::default(), 0.0, false, &body, 10.0, [0.0; 3], false, &mut Infinite).air.unwrap().force[0] * WING_LIFT
        };
        // The same acceleration for 500 kg and 5 t ...
        assert!((lift(500.0) / 500.0 - lift(5000.0) / 5000.0).abs() < 1e-4);
        // ... and the same force from 6667 kg on.
        assert!((lift(8000.0) - lift(80_000.0)).abs() < 0.01 && (lift(8000.0) / lift(6667.0) - 1.0).abs() < 1e-3);
        // 0x1402F380A..: the strength by the body's own mass, the limit by
        // the group's - a light body in a heavy group pushes as light.
        let mut body = flying([0.0, 0.0, 50.0]);
        (body.mass, body.body_mass) = (80_000.0, 500.0);
        let light = tick(&p, &mut SurfaceState::default(), 0.0, false, &body, 10.0, [0.0; 3], false, &mut Infinite).air.unwrap().force[0] * WING_LIFT;
        assert!((light - lift(500.0)).abs() < 1e-3 * lift(500.0).abs(), "{light}");
    }

    #[test]
    fn a_control_surface_turns_with_its_input_and_pushes_across() {
        // flight.md 3.4: control_surface_small going at 50 m/s with its
        // hinge leading - toward its -y.
        let p = SurfaceParams::new(&kind(10.0, false), &Mount::new([0, 0, 0], UPRIGHT, 0, [0.0; 3]));
        let mut state = SurfaceState::default();
        let going = flying([0.0, -50.0, 0.0]);
        let push = tick(&p, &mut state, 0.25, false, &going, 10.0, [0.0; 3], false, &mut Infinite).air.unwrap();
        assert!((state.rotation - 0.25 * 0.785398).abs() < 1e-6);
        // 4910 N: 4816 across and 958 against the motion.
        assert!((length(push.force) - 4910.0).abs() < 2.0 && (push.force[1] - 958.0).abs() < 1.5, "{push:?}");
        // The flap's free end swings toward +x for a positive input (with
        // the turn as it is taken here), and the part is pushed toward -x.
        assert!((push.force[0] * TURN_DIRECTION + 4816.0).abs() < 2.0 && push.force[2] == 0.0);
        // Full input: 45 degrees at once, 17 798 N wanted, cut to 5 m/s2.
        let push = tick(&p, &mut state, 1.0, false, &going, 10.0, [0.0; 3], false, &mut Infinite).air.unwrap();
        assert!((state.rotation - 0.785398).abs() < 1e-6 && (length(push.force) - 10_000.0).abs() < 0.5);
        assert!((push.force[0] * TURN_DIRECTION + 7071.0).abs() < 1.0 && (push.force[1] - 7071.0).abs() < 1.0, "{push:?}");
        // Straight, the air passes along it: no force and no drag.
        let push = tick(&p, &mut state, 0.0, false, &going, 10.0, [0.0; 3], false, &mut Infinite).air.unwrap();
        assert!(length(push.force) < 1e-3 && state.rotation.abs() < 1e-7);
        // Beyond 1 is 1; damaged, it goes straight; without electricity it
        // stays where it is; inside a hull it turns and pushes nothing.
        tick(&p, &mut state, -7.0, false, &going, 10.0, [0.0; 3], false, &mut Infinite);
        assert!((state.rotation + 0.785398).abs() < 1e-6);
        tick(&p, &mut state, 1.0, true, &going, 10.0, [0.0; 3], false, &mut Infinite);
        assert!(state.rotation.abs() < 1e-6);
        tick(&p, &mut state, 1.0, false, &going, 10.0, [0.0; 3], false, &mut Unpowered);
        assert!(state.rotation.abs() < 1e-6);
        let forces = tick(&p, &mut state, 1.0, false, &going, 10.0, [0.0; 3], true, &mut Infinite);
        assert!(forces == Forces::default() && (state.rotation - 0.785398).abs() < 1e-6);
        // The game's fins turn by a quarter of a radian about their y.
        let fin = Attributes {
            rudder_surface_area: 2.0,
            dynamic_min_rotation: -0.25,
            dynamic_max_rotation: 0.25,
            dynamic_rotation_axes: [0.0, 1.0, 0.0],
            dynamic_side_axis: [1.0, 0.0, 0.0],
            ..Attributes::default()
        };
        let p = SurfaceParams::new(&fin, &Mount::new([0, 0, 0], UPRIGHT, 0, [0.0; 3]));
        let mut state = SurfaceState::default();
        let push = tick(&p, &mut state, 1.0, false, &flying([0.0, 0.0, 50.0]), 10.0, [0.0; 3], false, &mut Infinite).air.unwrap();
        // Going toward its +z it is pushed toward +x, and held back.
        assert!((state.rotation - 0.25).abs() < 1e-6 && push.force[0] * TURN_DIRECTION > 100.0 && push.force[2] < 0.0, "{push:?}");
    }

    #[test]
    fn a_mirrored_surface_is_the_mirror_image() {
        let drive = kind(10.0, false);
        let plain = SurfaceParams::new(&drive, &Mount::new([8, 0, 0], UPRIGHT, 0, [0.0; 3]));
        let going = flying([0.0, -50.0, 0.0]);
        let run = |p: &SurfaceParams, input: f32| {
            let mut state = SurfaceState::default();
            let push = tick(p, &mut state, input, false, &going, 10.0, [0.0; 3], false, &mut Infinite).air.unwrap();
            (push.force, push.at, state.rotation)
        };
        let (force, at, angle) = run(&plain, 0.25);
        // Mirrored in x, on the other side: the same input, the other way
        // round its hinge, and the force's x the other way.
        let across = SurfaceParams::new(&drive, &Mount::new([-8, 0, 0], UPRIGHT, 1, [0.0; 3]));
        assert!(across.reversed && across.side == plain.side && across.hinge == plain.hinge);
        let (mirrored, there, swung) = run(&across, 0.25);
        assert!(length(sub(mirrored, [-force[0], force[1], force[2]])) < 1e-2 && (swung + angle).abs() < 1e-6, "{force:?} {mirrored:?}");
        assert_eq!((at[0], there[0], at[1], there[1]), (2.0, -2.0, 10.0, 10.0));
        // Mirrored in y: the force acts on the other side of the origin,
        // and its y is the other way.
        let below = SurfaceParams::new(&drive, &Mount::new([8, 0, 0], UPRIGHT, 2, [0.0; 3]));
        assert!(below.reversed && below.position == [2.0, -0.5, 0.0]);
        let mut state = SurfaceState::default();
        let rising = flying([0.0, 50.0, 0.0]);
        let push = tick(&below, &mut state, 0.25, false, &rising, 10.0, [0.0; 3], false, &mut Infinite).air.unwrap();
        // (It acts a metre lower, where the air is a little thicker.)
        assert!(length(sub(push.force, [force[0], -force[1], force[2]])) < 1.5, "{push:?}");
        // Mirrored in z alone, or in x and y both: as it is.
        for mirror in [4, 3] {
            assert!(!SurfaceParams::new(&drive, &Mount::new([8, 0, 0], UPRIGHT, mirror, [0.0; 3])).reversed);
        }
        // A hinge along y goes by x and z, one along x by y and z.
        let mount = |mirror| Mount::new([0, 0, 0], UPRIGHT, mirror, [0.0; 3]);
        assert!(reversed(&mount(1), [0.0, 1.0, 0.0]) && reversed(&mount(4), [0.0, 1.0, 0.0]) && !reversed(&mount(5), [0.0, 1.0, 0.0]) && !reversed(&mount(2), [0.0, 1.0, 0.0]));
        assert!(reversed(&mount(2), [1.0, 0.0, 0.0]) && !reversed(&mount(1), [1.0, 0.0, 0.0]) && !reversed(&mount(0), [0.0; 3]));
        // A mirrored wing's front is mirrored with it, its normal not: a
        // wing mirrored across its span (x) still lifts the same way.
        let wing = SurfaceParams::new(&kind(8.0, true), &Mount::new([0, 0, 0], UPRIGHT, 4, [0.0; 3]));
        assert_eq!((wing.chord, wing.hinge), ([0.0, 0.0, 1.0], [0.0, 0.0, -1.0]));
        let lift = |mirror: u8| {
            let p = SurfaceParams::new(&kind(8.0, true), &Mount::new([0, 0, 0], UPRIGHT, mirror, [0.0; 3]));
            let ahead = flying([0.0, 0.0, 60.0]);
            tick(&p, &mut SurfaceState::default(), 0.0, false, &ahead, 10.0, [0.0; 3], false, &mut Infinite).air.unwrap().force
        };
        assert!(length(sub(lift(1), lift(0))) < 1e-3 && lift(0)[0].abs() > 100.0, "{:?} {:?}", lift(0), lift(1));
    }

    #[test]
    fn near_the_water_a_surface_is_in_both() {
        // The game's `rudder`, as in `drive::rudder`.
        let drive = Attributes {
            rudder_surface_area: 13.0,
            dynamic_min_rotation: -0.785398,
            dynamic_max_rotation: 0.785398,
            dynamic_rotation_axes: [0.0, 1.0, 0.0],
            dynamic_side_axis: [1.0, 0.0, 0.0],
            ..Attributes::default()
        };
        let p = SurfaceParams::new(&drive, &Mount::new([0, -4, -8], UPRIGHT, 0, [0.0; 3]));
        let boat = |velocity: V3| BodyFrame::new([0.0, 0.5, 0.0], [0.0, 0.0, 0.0, 1.0], velocity, [0.0; 3], 1000.0);
        let felt = |velocity: V3, height: f32| tick(&p, &mut SurfaceState::default(), 0.0, false, &boat(velocity), height, [0.0; 3], false, &mut Infinite);
        // Under water, drifting sideways at 1 m/s: 4000 N against it, as
        // the rudder's own file has it, and nothing from the air.
        let deep = felt([1.0, 0.0, 0.0], -1.0);
        assert!(deep.air.is_none() && length(sub(deep.water.unwrap().force, [-4000.0, 0.0, 0.0])) < 0.01, "{deep:?}");
        assert_eq!(deep.water.unwrap().at, [0.0, 0.0, -2.0]);
        // At the surface: half of it; a quarter of a metre up, none.
        assert_eq!(felt([1.0, 0.0, 0.0], 0.0).water.unwrap().force[0], -2000.0);
        assert_eq!(felt([1.0, 0.0, 0.0], 0.25), Forces::default());
        // Fast, at the surface: half of the water's, cut to 5 m/s2, and
        // half of the air's on top.
        let both = felt([20.0, 0.0, 0.0], 0.0);
        assert!((both.water.unwrap().force[0] + 5000.0).abs() < 0.01);
        // 20 * min(0.2, 0.03) * 0.5 * 5 * 13 * 24 at sea level.
        assert!((both.air.unwrap().force[0] + 20.0 * 0.03 * 0.5 * 5.0 * 13.0 * 24.0).abs() < 0.5, "{both:?}");
        assert_eq!(both.iter().count(), 2);
        // In the air alone: all of the air's.
        let dry = felt([20.0, 0.0, 0.0], 3.0);
        assert!(dry.water.is_none() && (dry.air.unwrap().force[0] + 936.0).abs() < 1.0);
    }
}
