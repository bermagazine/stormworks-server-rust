//! The friction pad (class 55, `friction_block`): it holds what lies on
//! its face as if by hooks, which is what keeps cargo on a trailer.
//!
//! Read in v1.15.33: step B `sub_140316F40` (vt+840), once a tick:
//!
//! * a ray from the pad's cell 0.25 m along its y (the mirror's sign on
//!   it), all hits, nearest first (`sub_140105570`, group 127 against mask
//!   255). Passed: the parts of the pad's own body whose record names a
//!   component (`obj+192`'s `+16`, its `+40` the pad's), characters (owner
//!   type 2) and what is no rigid body. The hulls, class-4 wheels and skis
//!   have no component in their record; they and the parts of the vehicle's
//!   other bodies are held on to like any other thing;
//! * the thing met (`+328`) and the point met, in its frame (`+336..+352`):
//!   on coming onto another thing only these are stored, with nothing met
//!   they are forgotten;
//! * else the anchor is kept within 0.2 m of the point now met, and the pad
//!   is pushed towards it and against its slip, the other thing the other
//!   way ([`tick`]).
//!
//! The pad's damage is not looked at. It has no slot, no state beyond its
//! damage and no element of message 18; the pushes are given on the host
//! only (`byte_140B12689`).

use super::{cross, limited, sub, V3};
use crate::blueprint::ComponentPlan;
use crate::definition::VOXEL;

/// The class.
pub const CLASS_FRICTION_BLOCK: u32 = 55;
/// How far the ray goes, in metres.
pub const REACH: f64 = 0.25;
/// `grip_factor` (`+368`) when the vehicle states none (its reader
/// `sub_140316E70`, no clamp).
pub const GRIP_FACTOR: f32 = 1.0;
/// How far the anchor may be from the point met.
const LEASH: f64 = 0.2000000029802322;
/// The anchor's pull a metre and the slip's drag a metre a second, each
/// times the lighter side's mass.
const PULL: f64 = 800.0;
const DRAG: f32 = 80.0;
/// The most either side is pushed: this times the mass of the pad's own
/// group of bodies (`a7`).
const ACCELERATION_MOST: f32 = 7.5000005;

/// A pad as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pad {
    /// The body it is on, by its place in the vehicle's document.
    pub body: u32,
    /// Its cell from the origin of the vehicle's grid, in metres.
    pub position: V3,
    /// The way it faces, in the vehicle's grid.
    pub facing: V3,
    pub grip: f32,
}

impl Pad {
    pub fn new(body: u32, component: &ComponentPlan, grip: Option<f32>) -> Pad {
        let sy = if component.mirror & 2 != 0 { -1.0f32 } else { 1.0 };
        let r = component.rotation.map(|v| v as f32);
        Pad { body, position: component.position.map(|v| v as f32 * VOXEL), facing: [r[3] * sy, r[4] * sy, r[5] * sy], grip: grip.unwrap_or(GRIP_FACTOR) }
    }
}

/// What a pad's tick reads of a thing (its wrapper: `+24` the matrix, `+8`
/// the mass, 0 for what stands still, `+152` and `+164` the speeds).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thing {
    pub centre: [f64; 3],
    /// Its x, y and z in the world.
    pub axes: [[f64; 3]; 3],
    pub mass: f32,
    pub velocity: V3,
    pub spin: V3,
}

impl Thing {
    fn to_world(&self, l: [f64; 3]) -> [f64; 3] {
        let a = &self.axes;
        [0, 1, 2].map(|k| l[1] * a[1][k] + l[0] * a[0][k] + l[2] * a[2][k] + self.centre[k])
    }

    fn to_local(&self, p: [f64; 3]) -> [f64; 3] {
        let d = [0, 1, 2].map(|k| p[k] - self.centre[k]);
        self.axes.map(|a| d[0] * a[0] + d[1] * a[1] + d[2] * a[2])
    }

    fn velocity_at(&self, rel: V3) -> V3 {
        super::add(cross(self.spin, rel), self.velocity)
    }
}

/// What a pad keeps.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    /// What it holds on to and where, in its frame.
    pub held: Option<(u64, [f64; 3])>,
    /// The push its body last moved under (`+360`, the holder of
    /// `set_impulse_threshold`).
    pub last: V3,
}

/// The two pushes of a tick, in the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pushes {
    pub own: V3,
    pub other: V3,
}

/// One tick with the thing `object` met at `at`, the square of the ray's
/// length to it `square` (`f32`, as the hit's record keeps it): the pushes
/// at that point on the pad's body `own` and on the thing. `group` is the
/// mass of the pad's group of bodies.
pub fn tick(state: &mut State, own: &Thing, object: u64, thing: &Thing, at: [f64; 3], square: f32, grip: f32, group: f32) -> Option<Pushes> {
    let Some((_, anchor)) = state.held.filter(|h| h.0 == object) else {
        state.held = Some((object, thing.to_local(at)));
        return None;
    };
    let mut e = thing.to_world(anchor);
    for k in 0..3 {
        e[k] -= at[k];
    }
    let length = (e[1] * e[1] + e[0] * e[0] + e[2] * e[2]).sqrt();
    if length > LEASH {
        e = e.map(|v| v / length * LEASH);
        state.held = Some((object, thing.to_local([0, 1, 2].map(|k| at[k] + e[k]))));
    }
    let from = |t: &Thing| [0, 1, 2].map(|k| (at[k] - t.centre[k]) as f32);
    let slip = sub(own.velocity_at(from(own)), thing.velocity_at(from(thing)));
    let near = f64::from((0.25 - square.sqrt()) * 4.0);
    let lighter = if thing.mass > 0.0 && thing.mass <= own.mass { thing.mass } else { own.mass };
    let share = f64::from(lighter * grip);
    let force = [0, 1, 2].map(|k| (e[k] * PULL * near - f64::from(slip[k] * DRAG)) * share);
    let push = |sign: f64| limited(force.map(|f| (f * sign) as f32), ACCELERATION_MOST, group);
    Some(Pushes { own: push(1.0), other: push(-1.0) })
}

/// `set_impulse_threshold` (`sub_140102D50`) on the pad's own body: awake,
/// the push is remembered; at rest it rouses the body when it differs from
/// the one remembered by more than 0.7 (the square of the acceleration).
pub fn rouses(state: &mut State, push: V3, mass: f32, asleep: bool) -> bool {
    if !asleep {
        state.last = push;
        return false;
    }
    let d = sub(push, state.last).map(|v| v / mass);
    d[0] * d[0] + d[1] * d[1] + d[2] * d[2] > 0.69999999
}

#[cfg(test)]
mod tests {
    use super::*;

    const AXES: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    fn thing(centre: [f64; 3], mass: f32, velocity: V3) -> Thing {
        Thing { centre, axes: AXES, mass, velocity, spin: [0.0; 3] }
    }

    #[test]
    fn a_pad_pulls_towards_its_anchor_and_against_its_slip() {
        let mut s = State::default();
        let own = thing([0.0; 3], 1000.0, [0.0; 3]);
        let at = [0.0, 0.125, 0.0];
        let square = 0.125f32 * 0.125;
        let cargo = thing([0.0, 0.5, 0.0], 100.0, [0.0; 3]);
        // Coming onto it: only the anchor is stored.
        assert_eq!(tick(&mut s, &own, 7, &cargo, at, square, 1.0, 1000.0), None);
        assert_eq!(s.held, Some((7, [0.0, -0.375, 0.0])));
        // The cargo 0.01 m along x: 0.01 * 800 * ((0.25 - 0.125) * 4) * 100.
        let moved = thing([0.01, 0.5, 0.0], 100.0, [0.0; 3]);
        let p = tick(&mut s, &own, 7, &moved, at, square, 1.0, 1000.0).unwrap();
        assert!((p.own[0] - 400.0).abs() < 1e-2 && (p.other[0] + 400.0).abs() < 1e-2, "{p:?}");
        // Slipping at 0.1 m/s: 0.1 * 80 * 100 against it, on top.
        let slips = thing([0.01, 0.5, 0.0], 100.0, [0.1, 0.0, 0.0]);
        let p = tick(&mut s, &own, 7, &slips, at, square, 1.0, 1000.0).unwrap();
        assert!((p.own[0] - 1200.0).abs() < 1e-2, "{p:?}");
        // grip_factor scales both; the group's mass bounds both.
        let p = tick(&mut s, &own, 7, &slips, at, square, 0.5, 1000.0).unwrap();
        assert!((p.own[0] - 600.0).abs() < 1e-2, "{p:?}");
        let p = tick(&mut s, &own, 7, &slips, at, square, 1.0, 100.0).unwrap();
        assert!((p.own[0] - 750.0).abs() < 1e-2 && (p.other[0] + 750.0).abs() < 1e-2, "{p:?}");
        // What stands still (mass 0) goes by the pad's own mass.
        let ground = thing([0.0; 3], 0.0, [0.0; 3]);
        assert_eq!(tick(&mut s, &own, 8, &ground, at, square, 1.0, 1000.0), None);
        let sliding = Thing { velocity: [0.01, 0.0, 0.0], ..own };
        let p = tick(&mut s, &sliding, 8, &ground, at, square, 1.0, 1000.0).unwrap();
        assert!((p.own[0] + 800.0).abs() < 1e-2, "{p:?}");
    }

    #[test]
    fn the_anchor_follows_at_two_tenths_of_a_metre() {
        let mut s = State::default();
        let own = thing([0.0; 3], 1000.0, [0.0; 3]);
        let at = [0.0, 0.125, 0.0];
        assert_eq!(tick(&mut s, &own, 7, &thing([0.0; 3], 100.0, [0.0; 3]), at, 0.015625, 1.0, 1e6), None);
        let far = thing([1.0, 0.0, 0.0], 100.0, [0.0; 3]);
        let p = tick(&mut s, &own, 7, &far, at, 0.015625, 1.0, 1e6).unwrap();
        assert!((p.own[0] - 0.2 * 800.0 * 0.5 * 100.0).abs() < 1e-1, "{p:?}");
        let (_, anchor) = s.held.unwrap();
        assert!((anchor[0] + 0.8).abs() < 1e-6 && (anchor[1] - 0.125).abs() < 1e-9, "{anchor:?}");
    }

    #[test]
    fn a_changed_push_rouses_the_pads_body() {
        let mut s = State::default();
        assert!(!rouses(&mut s, [100.0, 0.0, 0.0], 100.0, false));
        assert!(!rouses(&mut s, [180.0, 0.0, 0.0], 100.0, true));
        assert!(rouses(&mut s, [190.0, 0.0, 0.0], 100.0, true));
        assert_eq!(s.last, [100.0, 0.0, 0.0]);
    }

    #[test]
    fn a_pad_faces_along_its_y() {
        let plan = ComponentPlan { definition: "friction_pad".into(), custom_name: None, mirror: 2, position: [1, 2, -3], rotation: [0, 1, 0, -1, 0, 0, 0, 0, 1], chip: None };
        let p = Pad::new(3, &plan, Some(0.5));
        assert_eq!((p.body, p.position, p.facing, p.grip), (3, [0.25, 0.5, -0.75], [1.0, 0.0, 0.0], 0.5));
    }
}
