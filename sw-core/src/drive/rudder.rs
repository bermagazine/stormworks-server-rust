//! The rudder (class 18): a plate in the water.
//!
//! The original's rudder has no lift curve and no stall
//! (`drive_chain.md`, 5.3; tick `sub_1402F2810`, step B). It is a plate
//! that resists the water flowing through it: a force along the plate's
//! normal, against the speed the water has along that normal, linear in
//! it. The input turns the plate - by up to 45 degrees for the game's
//! `rudder`, at once, as long as there is electricity - and a plate that
//! stands across the vehicle's way pushes its stern aside.
//!
//! Of the class's other kinds (wings, keels, control surfaces) what they
//! share with the rudder is here: the plate in the water. A keel
//! (`rudder_type` 2) has more ([`keel`]): its plate is forty times as
//! strong, it weighs 1000 N more in the water, and while it hangs down it
//! turns itself straight down with a couple as strong as four times its
//! mass, which keeps a sailing boat upright. What a plate does in air -
//! only above 15 m/s - is `crate::flight::surface`'s.

use super::attributes::Attributes;
use super::{add, dot, limited, scale, sub, turned, unit, BodyFrame, Electricity, Mount, Push, V3};
use crate::space::Wake;

/// The plate's strength: newtons for each m/s, per unit of area factor -
/// half the mass of the body the part is on (`obj+8`, not the group's
/// `M`: `fminf(400, *(a5+8) * 0.5)` 0x1402F2EF9) [D], at most this
/// (0x1409AE01C).
const STRENGTH_MOST: f32 = 400.0;
/// The most water speed along the normal that counts, in m/s.
const SPEED_MOST: f32 = 50.0;
/// The most a rudder accelerates its vehicle, in m/s2 (of the group's
/// mass `M`, the tick's `a7`: 0x1402F3166).
const FORCE_MOST: f32 = 5.0;
/// Electricity wanted for each unit the plate is asked to turn: the
/// constant is 0.099999994, one step under 0.1f (0x1402F28F3) [D].
pub(crate) const DRAW: f32 = 0.099_999_994;
/// The plate is wet from a quarter of a metre under the water up to a
/// quarter above it.
const WET_BAND: f32 = 0.25;
/// `rudder_type` of a keel.
pub const RUDDER_KEEL: u32 = 2;
/// A keel's plate is this many times a rudder's (0x1402F2FC9), and may
/// accelerate its vehicle by up to this (0x1402F30B9).
const KEEL_PLATE: f32 = 40.0;
const KEEL_FORCE_MOST: f32 = 100.0;
/// What a wet keel weighs on top of its mass, in newtons, pushed 10 m
/// under the plate's place (0x1402F30E0).
const KEEL_WEIGHT: f32 = 1000.0;
const KEEL_WEIGHT_DEPTH: f32 = 10.0;
/// The couple that turns a hanging keel straight down: newtons for each
/// unit its axis is off, per kilogram of the lesser of the vehicle's mass
/// and this many times the keel's own (0x1402F3470, 0x1402F2CEB), at two
/// metres either side of its origin.
const KEEL_COUPLE: f32 = 200.0;
const KEEL_MASSES: f32 = 4.0;
const KEEL_ARM: f32 = 2.0;
/// How fast the keel follows the speed along its length, a share a tick,
/// and how strongly it holds the vehicle back from changing it
/// (0x1402F35D6, 0x1402F3619).
const KEEL_FOLLOW: f32 = 0.002;
const KEEL_HOLD: f32 = 4.0;

/// Which way a positive angle turns the plate's normal about its hinge:
/// the right-handed way. Read [D] in `sub_1402F2810`: the turn is the
/// matrix `R` of 0x1402F2A45..0x1402F2AFF (`R[0][1] = xy(1-c) + zs`, the
/// transpose of the column-vector Rodrigues matrix), multiplied before the
/// component's own rotation `C` (`sub_1400CA430(out, C, R)` = `R C`,
/// 0x1402F2D00), and `dynamic_side_axis` is taken as a row vector times
/// `R C` (0x1402F2D6B): `side R` is `side` turned by +angle about the
/// hinge (for a hinge along y, x goes to `(c, 0, -s)`), then `C` - which
/// has no mirror (`comp+48`) - takes it into the body. A `rudder` put in
/// as its definition lies (hinge up, normal to the body's +x) then pushes
/// the stern of a vehicle that goes along +z toward +x for a positive
/// input - its bow toward -x.
pub const TURN_DIRECTION: f32 = 1.0;

/// Whether a rudder negates its input (`comp+368`, its binder
/// `sub_1402F2480`, `read_drive_logic.md` 3.1): when it is mirrored along
/// an odd number of the two axes across its hinge - the same rule as the
/// plate in the air ([`crate::flight::surface::reversed`]).
pub fn input_reversed(mount: &Mount, hinge: V3) -> bool {
    crate::flight::surface::reversed(mount, hinge)
}

/// A rudder as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RudderParams {
    /// Where the plate's force acts, from the body's centre of mass in
    /// the body's frame: half a metre along the component's y from its
    /// origin.
    pub position: V3,
    /// The hinge (`dynamic_rotation_axes`) and the plate's normal when it
    /// is not turned (`dynamic_side_axis`), in the body's frame.
    pub hinge: V3,
    pub side: V3,
    /// How far the plate turns, in radians, for inputs of -1 and 1.
    pub least: f32,
    pub most: f32,
    /// `rudder_surface_area * 60`, kept between 0.5 and 10.
    pub area: f32,
    pub reversed: bool,
    /// [`TURN_DIRECTION`], as this rudder has it.
    pub turn: f32,
    /// What a keel has more; `None` for any other kind.
    pub keel: Option<Keel>,
}

/// What a keel (`rudder_type` 2) has more than a rudder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Keel {
    /// The component's origin from the body's centre of mass, and its y
    /// and z axes (mirrored as it is), in the body's frame.
    pub origin: V3,
    pub up: V3,
    pub along: V3,
    /// [`KEEL_MASSES`] times the keel's mass: what its couple is at most
    /// as strong as.
    pub heaviest: f32,
    /// `comp+384`, which scales the keel's couple and hold: the vehicle's
    /// `keel_force_factor` for the component (serializer `sub_1402F2580`,
    /// 1 when left out; the editor's slider `sub_1402F2340`) [D].
    pub factor: f32,
}

impl RudderParams {
    pub fn new(drive: &Attributes, mount: &Mount) -> RudderParams {
        let up = scale(mount.turn([0.0, 1.0, 0.0]), 0.5 * mount.signs()[1]);
        RudderParams {
            position: add(mount.position, up),
            hinge: unit(mount.turn(drive.dynamic_rotation_axes)),
            side: mount.turn(drive.dynamic_side_axis),
            least: drive.dynamic_min_rotation,
            most: drive.dynamic_max_rotation,
            area: area(drive.rudder_surface_area),
            reversed: input_reversed(mount, drive.dynamic_rotation_axes),
            turn: TURN_DIRECTION,
            keel: None,
        }
    }

    /// The same, for a part whose definition weighs `mass` kilograms: a
    /// keel when its `rudder_type` says so.
    pub fn weighing(drive: &Attributes, mount: &Mount, mass: f32) -> RudderParams {
        let mut params = RudderParams::new(drive, mount);
        if drive.rudder_type == RUDDER_KEEL {
            let signs = mount.signs();
            params.keel = Some(Keel {
                origin: mount.position,
                up: scale(mount.turn([0.0, 1.0, 0.0]), signs[1]),
                along: scale(mount.turn([0.0, 0.0, 1.0]), signs[2]),
                heaviest: KEEL_MASSES * mass,
                factor: 1.0,
            });
        }
        params
    }
}

/// A rudder as it is: the `input_rotation` and `rotation` of its state.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RudderState {
    /// What it was last able to follow of its input, -1 to 1.
    pub input_rotation: f32,
    /// The plate's angle, in radians.
    pub rotation: f32,
    /// A keel's speed along its length, followed slowly (`comp+464`).
    pub keel_speed: f32,
}

/// `rudder_surface_area * 60` kept between 0.5 and 10 as the original
/// keeps it: `x > 0.5 ? (x >= 10 ? 10 : x) : 0.5` (0x1402F2EF1..0x1402F2F1C),
/// so that no number gives 0.5.
pub fn area(surface_area: f32) -> f32 {
    let x = surface_area * 60.0;
    if x > 0.5 {
        if x >= 10.0 { 10.0 } else { x }
    } else {
        0.5
    }
}

/// How wet the plate is, 0 to 1, `height` above the water:
/// `(0.25 - h) + (0.25 - h)`, then `x > 0 ? (x >= 1 ? 1 : x) : 0`
/// (0x1402F2C6A..0x1402F2C96): no number is dry.
pub fn wetness(height: f32) -> f32 {
    share((WET_BAND - height) + (WET_BAND - height))
}

/// `x > 0 ? (x >= 1 ? 1 : x) : 0`, the original's bound of a share in
/// this tick: no number is 0.
pub fn share(x: f32) -> f32 {
    if x > 0.0 {
        if x >= 1.0 { 1.0 } else { x }
    } else {
        0.0
    }
}

/// The plate's push in the water, each component as the original
/// multiplies it: `((((-n_i * v) * strength) * wet) * area)`, `v` the
/// water's speed along the normal bounded to +-50 with `v <= -50 || v >=
/// 50` (0x1402F2F38..0x1402F2FA9; no number stays no number).
pub fn water_push(normal: V3, moving: V3, strength: f32, wet: f32, area: f32) -> V3 {
    let mut v = dot(normal, moving);
    if v <= -SPEED_MOST {
        v = -SPEED_MOST;
    } else if v >= SPEED_MOST {
        v = SPEED_MOST;
    }
    normal.map(|n| -n * v * strength * wet * area)
}

/// The plate's angle for what it follows of its input: `least + (most -
/// least) * (v + 1) * 0.5`, then `fminf(fmaxf(angle, least), most)`
/// (0x1402F2978, 0x1402F2994) [D] - with `least` above `most` that is
/// `most`.
pub fn rotation(least: f32, most: f32, input_rotation: f32) -> f32 {
    let angle = (most - least) * ((input_rotation + 1.0) * 0.5) + least;
    angle.max(least).min(most)
}

/// Where a rudder's force acts, in the world: the place to ask the
/// water's height for.
pub fn place(p: &RudderParams, body: &BodyFrame) -> [f64; 3] {
    body.point(body.turn(p.position))
}

/// One tick of a rudder (`sub_1402F2810`, step B). `input` is its number
/// input ("Rotation"), `height` how far [`place`] is above the water,
/// `inside` whether the rudder sits in a closed compartment of the hull,
/// where it pushes nothing.
pub fn tick(
    p: &RudderParams,
    state: &mut RudderState,
    input: f32,
    damaged: bool,
    body: &BodyFrame,
    height: f32,
    inside: bool,
    electricity: &mut impl Electricity,
) -> Option<Push> {
    let asked = if damaged { 0.0 } else { input };
    // `x > -1 ? min(x, 1) : -1` (0x1402F28CC): no number is -1.
    let wanted = super::bounded(if p.reversed { -asked } else { asked }, -1.0, 1.0);
    let change = wanted - state.input_rotation;
    let need = change.abs() * DRAW;
    if need > 0.0 {
        // Powered, it follows at once; without, it does not move at all.
        state.input_rotation += (electricity.consume(need) / need).clamp(0.0, 1.0) * change;
    }
    state.rotation = rotation(p.least, p.most, state.input_rotation);

    let wet = wetness(height);
    if wet <= 0.0 || inside {
        return None;
    }
    let rel = body.turn(p.position);
    let normal = body.turn(turned(p.side, p.hinge, state.rotation * p.turn));
    // `fminf(400, obj+8 * 0.5)` (0x1402F2EF9).
    let strength = STRENGTH_MOST.min(body.body_mass * 0.5);
    let force = water_push(normal, body.velocity_at(rel), strength, wet, p.area);
    let (force, most) = if p.keel.is_some() { (scale(force, KEEL_PLATE), KEEL_FORCE_MOST) } else { (force, FORCE_MOST) };
    use crate::space::backend::{off, OFF_KEEL_PLATE, OFF_PLATE};
    if off(if p.keel.is_some() { OFF_KEEL_PLATE } else { OFF_PLATE }) {
        return None;
    }
    Some(Push { force: limited(force, most, body.mass), at: body.point(rel), wake: Wake::Never })
}

/// What a keel adds in the water to its plate ([`tick`]), in the same
/// tick (`sub_1402F2810`, the branches for `rudder_type` 2): its weight,
/// and while its y axis points down or sideways in the world - it hangs
/// under the hull - the couple that turns that axis straight down, and a
/// hold on the vehicle's speed along the keel. Nothing for other kinds,
/// out of the water, or inside a closed hull.
pub fn keel(p: &RudderParams, state: &mut RudderState, body: &BodyFrame, height: f32, inside: bool) -> Vec<Push> {
    let Some(k) = &p.keel else { return Vec::new() };
    let wet = wetness(height);
    if wet <= 0.0 || inside {
        return Vec::new();
    }
    let push = |force: V3, rel: V3| Push { force: limited(force, KEEL_FORCE_MOST, body.mass), at: body.point(rel), wake: Wake::Never };
    let rel = body.turn(p.position);
    let mut pushes = vec![push([0.0, -KEEL_WEIGHT, 0.0], sub(rel, [0.0, KEEL_WEIGHT_DEPTH, 0.0]))];
    let up = body.turn(k.up);
    if up[1] <= 0.0 {
        let strength = body.mass.min(k.heaviest);
        let origin = body.turn(k.origin);
        let arm = scale(up, KEEL_ARM);
        // Each component `factor * (wet * ((d_i * strength) * 200))`, `d`
        // = `(0, -1, 0) - up`, and its opposite `factor * (-(..) * wet)`
        // (0x1402F3470..0x1402F3541, 0x1402F369B..0x1402F3744).
        let off = sub([0.0, -1.0, 0.0], up);
        let bare = off.map(|d| d * strength * KEEL_COUPLE);
        let couple = bare.map(|c| k.factor * (wet * c));
        let back = bare.map(|c| k.factor * (-c * wet));
        pushes.push(push(couple, add(origin, arm)));
        pushes.push(push(back, sub(origin, arm)));
        let along = body.turn(k.along);
        // The centre of mass's own velocity (`a5+152`, 0x1402F35A3), not
        // the frame's point's.
        let speed = dot(body.mass_velocity(), along);
        state.keel_speed = (speed - state.keel_speed) * KEEL_FOLLOW + state.keel_speed;
        let behind = state.keel_speed - speed;
        // `factor * (((behind * a_i) * 4) * strength)`, `y` of
        // `strength * 0` (0x1402F35EB..0x1402F3626, 0x1402F3787..0x1402F37AF).
        let hold = [along[0], 0.0, along[2]].map(|a| a * behind * KEEL_HOLD * strength);
        let hold = [k.factor * hold[0], k.factor * (strength * 0.0), k.factor * hold[2]];
        // At the centre of mass: the place `(0, 0, 0)` from the body's
        // origin `a5+120` (0x1402F37AA), which is where the grid's point
        // `a6` - the centre of mass - is (the other pushes are given as
        // world points less `a5+120`, 0x1402F3512) [D]: the frame's
        // `mass_centre`, which is not its point when the frame stands at the
        // grid's origin (as the server's do).
        pushes.push(push(hold, body.mass_point()));
    }
    use crate::space::backend::{off, OFF_KEEL_COUPLE, OFF_KEEL_HOLD, OFF_KEEL_WEIGHT};
    let mut kept = Vec::with_capacity(pushes.len());
    for (i, push) in pushes.into_iter().enumerate() {
        let bit = match i {
            0 => OFF_KEEL_WEIGHT,
            1 | 2 => OFF_KEEL_COUPLE,
            _ => OFF_KEEL_HOLD,
        };
        if !off(bit) {
            kept.push(push);
        }
    }
    kept
}

#[cfg(test)]
mod tests {
    use super::super::{cross, length, Infinite, Unpowered};
    use super::*;

    /// The game's `rudder` (5.3), as its definition lies, at the stern.
    fn rudder() -> RudderParams {
        let drive = Attributes {
            rudder_surface_area: 13.0,
            dynamic_min_rotation: -0.785398,
            dynamic_max_rotation: 0.785398,
            dynamic_rotation_axes: [0.0, 1.0, 0.0],
            dynamic_side_axis: [1.0, 0.0, 0.0],
            ..Attributes::default()
        };
        RudderParams::new(&drive, &Mount::new([0, -4, -8], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]))
    }

    fn boat(velocity: V3, mass: f32) -> BodyFrame {
        BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], velocity, [0.0; 3], mass)
    }

    /// `sub_1402F2480`: with its hinge along y, a rudder mirrored in x or
    /// in z alone negates its input, in both or in y not; and it turns the
    /// other way for the same input.
    #[test]
    fn a_rudder_mirrored_across_its_hinge_negates_its_input() {
        let hinge = [0.0, 1.0, 0.0];
        let at = |mirror| Mount::new([0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], mirror, [0.0; 3]);
        assert!(input_reversed(&at(1), hinge) && input_reversed(&at(4), hinge));
        assert!(!input_reversed(&at(0), hinge) && !input_reversed(&at(5), hinge) && !input_reversed(&at(2), hinge));
        assert!(input_reversed(&at(2), [0.0, 0.0, 1.0]) && !input_reversed(&at(0), [0.0; 3]));
    }

    #[test]
    fn a_rudder_is_a_plate_across_the_water() {
        let p = rudder();
        assert_eq!((p.position, p.hinge, p.side, p.area, p.reversed), ([0.0, -0.5, -2.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], 10.0, false));
        let mut state = RudderState::default();
        // Straight, going ahead: the water passes along the plate.
        let push = tick(&p, &mut state, 0.0, false, &boat([0.0, 0.0, 5.0], 1000.0), -1.0, false, &mut Infinite).unwrap();
        assert!(length(push.force) < 1e-3 && state.rotation.abs() < 1e-7, "{push:?}");
        assert_eq!((push.at, push.wake), ([0.0, -0.5, -2.0], Wake::Never));
        // Drifting sideways at 1 m/s on a body of 800 kg or more: 4000 N
        // against it.
        let push = tick(&p, &mut state, 0.0, false, &boat([1.0, 0.0, 0.0], 1000.0), -1.0, false, &mut Infinite).unwrap();
        assert!(length(sub(push.force, [-4000.0, 0.0, 0.0])) < 0.01, "{push:?}");
        // A lighter body's rudder is weaker: half its mass for each m/s.
        let push = tick(&p, &mut state, 0.0, false, &boat([1.0, 0.0, 0.0], 400.0), -1.0, false, &mut Infinite).unwrap();
        assert!(length(sub(push.force, [-2000.0, 0.0, 0.0])) < 0.01, "{push:?}");
        // No more than 5 m/s2 of it, and no more speed than 50 m/s.
        let push = tick(&p, &mut state, 0.0, false, &boat([3.0, 0.0, 0.0], 1000.0), -1.0, false, &mut Infinite).unwrap();
        assert!((push.force[0] + 5000.0).abs() < 0.01, "{push:?}");
        let push = tick(&p, &mut state, 0.0, false, &boat([80.0, 0.0, 0.0], 1e6), -1.0, false, &mut Infinite).unwrap();
        assert!((push.force[0] + 50.0 * 4000.0).abs() < 1.0, "{push:?}");
    }

    /// `fminf(fmaxf(angle, least), most)` (0x1402F2994), and a draw of
    /// 0.099999994 for each unit the plate is asked to turn.
    #[test]
    fn the_plate_angle_is_bounded_as_the_original_bounds_it() {
        assert_eq!(rotation(-0.5, 0.5, 0.0), 0.0);
        assert_eq!((rotation(-0.5, 0.5, 1.0), rotation(-0.5, 0.5, -1.0)), (0.5, -0.5));
        // Turned round in the document: the original's bound gives `most`.
        assert_eq!(rotation(0.5, -0.5, 0.3), -0.5);
        assert_eq!(DRAW.to_bits(), 0x3DCC_CCCC);
    }

    /// Told no number, a rudder goes hard over the -1 way (0x1402F28CC),
    /// and pushes with numbers.
    #[test]
    fn a_rudder_told_no_number_goes_to_minus_one() {
        let p = rudder();
        let mut state = RudderState::default();
        let push = tick(&p, &mut state, f32::NAN, false, &boat([0.0, 0.0, 2.0], 2000.0), -1.0, false, &mut Infinite).unwrap();
        assert!((state.rotation + 0.785398).abs() < 1e-6, "{state:?}");
        assert!(push.force.iter().all(|v| v.is_finite()), "{push:?}");
    }

    #[test]
    fn a_turned_rudder_pushes_the_stern_aside() {
        let p = rudder();
        let mut state = RudderState::default();
        // Full input: 45 degrees, at once. Going ahead at 2 m/s, the plate
        // takes 2 * sin 45 of it along its normal (cos 45, 0, -sin 45).
        let push = tick(&p, &mut state, 1.0, false, &boat([0.0, 0.0, 2.0], 2000.0), -1.0, false, &mut Infinite).unwrap();
        assert!((state.input_rotation - 1.0).abs() < 1e-6 && (state.rotation - 0.785398).abs() < 1e-6, "{state:?}");
        let (s, c) = (0.785398f32 * TURN_DIRECTION).sin_cos();
        let along = -2.0 * s;
        let expected = [-c * along * 4000.0, 0.0, s * along * 4000.0];
        assert!(length(sub(push.force, expected)) < 1.0, "{push:?} {expected:?}");
        // The stern goes toward +x for a positive input (with the turn as
        // it is taken here), and the plate brakes.
        assert!(push.force[0] * TURN_DIRECTION > 3900.0 && push.force[2] < -3900.0);
        // Input beyond 1 is 1; the other way, the other way.
        tick(&p, &mut state, -7.0, false, &boat([0.0; 3], 1000.0), -1.0, false, &mut Infinite);
        assert!((state.rotation + 0.785398).abs() < 1e-6);
        // Damaged, it goes straight.
        tick(&p, &mut state, 1.0, true, &boat([0.0; 3], 1000.0), -1.0, false, &mut Infinite);
        assert!(state.rotation.abs() < 1e-6 && state.input_rotation.abs() < 1e-6);
        // Without electricity it stays where it is.
        tick(&p, &mut state, 1.0, false, &boat([0.0; 3], 1000.0), -1.0, false, &mut Unpowered);
        assert!(state.rotation.abs() < 1e-6);
    }

    #[test]
    fn a_keel_weighs_and_rights_its_boat() {
        // The game's `keel_small` (500 kg), hanging: its y axis down.
        let drive = Attributes {
            rudder_type: RUDDER_KEEL,
            rudder_surface_area: 13.0,
            dynamic_min_rotation: -0.785398,
            dynamic_max_rotation: 0.785398,
            dynamic_rotation_axes: [0.0, 1.0, 0.0],
            dynamic_side_axis: [1.0, 0.0, 0.0],
            ..Attributes::default()
        };
        let p = RudderParams::weighing(&drive, &Mount::new([0, -8, 0], [1, 0, 0, 0, -1, 0, 0, 0, -1], 0, [0.0; 3]), 500.0);
        assert!(p.keel.is_some() && RudderParams::new(&drive, &Mount::new([0; 3], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3])).keel.is_none());
        let mut state = RudderState::default();
        // Upright and still: only its weight, 1000 N, and nothing turns.
        let pushes = keel(&p, &mut state, &boat([0.0; 3], 8000.0), -1.0, false);
        let torque = |pushes: &[Push]| pushes.iter().fold([0.0f32; 3], |t, push| add(t, cross(push.at.map(|v| v as f32), push.force)));
        let total = pushes.iter().fold([0.0f32; 3], |t, push| add(t, push.force));
        assert!(length(sub(total, [0.0, -1000.0, 0.0])) < 1e-3, "{pushes:?}");
        assert!(length(torque(&pushes[1..])) < 1e-3, "{pushes:?}");
        // Rolled by 0.1 rad about z: the couple turns it back, with 200 N
        // for each unit off for each kilogram of four times the keel, two
        // metres either side.
        let (s, c) = (0.05f32.sin(), 0.05f32.cos());
        let rolled = BodyFrame::new([0.0; 3], [0.0, 0.0, s, c], [0.0; 3], [0.0; 3], 8000.0);
        let pushes = keel(&p, &mut state, &rolled, -1.0, false);
        let turning = torque(&pushes[1..3]);
        assert!(turning[2] < 0.0, "{turning:?}");
        assert!((turning[2] + 4.0 * 200.0 * 2000.0 * 0.1f32.sin()).abs() < 50.0, "{turning:?}");
        // The vehicle's `keel_force_factor` scales the couple.
        let mut half = p;
        half.keel.as_mut().unwrap().factor = 0.5;
        let halved = torque(&keel(&half, &mut RudderState::default(), &rolled, -1.0, false)[1..3]);
        assert!((halved[2] - 0.5 * turning[2]).abs() < 1.0, "{halved:?} {turning:?}");
        // Out of the water, nothing.
        assert!(keel(&p, &mut state, &rolled, 1.0, false).is_empty());
        // Its plate is forty times a rudder's.
        let push = tick(&p, &mut state, 0.0, false, &boat([0.01, 0.0, 0.0], 8000.0), -1.0, false, &mut Infinite).unwrap();
        assert!((push.force[0] + 40.0 * 0.01 * 4000.0).abs() < 1.0, "{push:?}");
    }

    /// The hold goes by the centre of mass's speed and pushes there
    /// (`a5+152`, `a5+120`), also when the frame stands at the grid's
    /// origin: a body pitching about its centre of mass is not held back.
    #[test]
    fn a_keel_holds_at_the_centre_of_mass() {
        let drive = Attributes {
            rudder_type: RUDDER_KEEL,
            rudder_surface_area: 13.0,
            dynamic_rotation_axes: [0.0, 1.0, 0.0],
            dynamic_side_axis: [1.0, 0.0, 0.0],
            ..Attributes::default()
        };
        let p = RudderParams::weighing(&drive, &Mount::new([0, -35, 0], [-1, 0, 0, 0, -1, 0, 0, 0, 1], 0, [0.0; 3]), 500.0);
        // The grid's origin 3 m above the centre of mass, pitching at 1 rad/s
        // about it: the origin moves along z, the centre of mass does not.
        let frame = BodyFrame { mass_centre: [0.0, -3.0, 0.0], ..BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 3.0], [1.0, 0.0, 0.0], 8000.0) };
        assert!(length(frame.mass_velocity()) < 1e-6);
        let mut state = RudderState::default();
        let pushes = keel(&p, &mut state, &frame, -1.0, false);
        let hold = pushes.last().unwrap();
        assert_eq!(hold.at, [0.0, -3.0, 0.0]);
        assert!(length(hold.force) < 1e-3, "{hold:?}");
    }

    #[test]
    fn a_rudder_works_only_where_it_is_wet() {
        let p = rudder();
        let mut state = RudderState::default();
        let drifting = boat([1.0, 0.0, 0.0], 1000.0);
        let force_at = |state: &mut RudderState, height: f32, inside: bool| {
            tick(&p, state, 0.0, false, &drifting, height, inside, &mut Infinite).map(|push| push.force[0])
        };
        // Fully from a quarter of a metre under the surface, not at all
        // from a quarter above it, half at the surface.
        assert_eq!(force_at(&mut state, -0.25, false), Some(-4000.0));
        assert_eq!(force_at(&mut state, 0.0, false), Some(-2000.0));
        assert_eq!(force_at(&mut state, 0.25, false), None);
        assert_eq!(force_at(&mut state, 3.0, false), None);
        // Inside a closed hull it pushes nothing.
        assert_eq!(force_at(&mut state, -1.0, true), None);
        // A mirrored rudder's force acts on the other side of its origin.
        let drive = Attributes { rudder_surface_area: 0.001, dynamic_side_axis: [1.0, 0.0, 0.0], ..Attributes::default() };
        let mirrored = RudderParams::new(&drive, &Mount::new([0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 2, [0.0; 3]));
        assert_eq!((mirrored.position, mirrored.area), ([0.0, -0.5, 0.0], 0.5));
    }
}
