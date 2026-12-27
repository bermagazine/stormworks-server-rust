//! The ski (class 40: `ski`, `ski_small`): a body of its own in the world,
//! held to the vehicle's body by a hinge about the ski's x, which steers
//! about the component's y and grips sideways (`reference/notes/misc_classes.md`,
//! "40 ski").
//!
//! Read in IDA for this (v1.15.26, `server64_orig.exe`; vtable 0x14096E750):
//!
//! * construction `sub_1403333A0`: `+792` (the steering angle) 0,
//!   `spring_factor` (`+840`) 0.25; read from the vehicle by
//!   `sub_1403336F0` (`spring_factor`, no clamp);
//! * vt+776 `sub_1400C5A80` (`return 1`): an extra mass of the mass-ratio
//!   rule; vt+784 `sub_140334350` writes 10.0 into `+328` and gives its
//!   address, vt+792 `sub_1402B88B0` gives `+332` (its gravity);
//! * build `sub_140333870` (vt+736): a compound body of two spheres of 0.2 m
//!   at z = +1 and -1 of its own frame (`sub_1400ED4D0` twice; the matrices
//!   are `xmmword_1409AE7B0` = (1.0, 0.0), `xmmword_1409AEEE0` = (0.0, 1.0)
//!   as doubles, translation (0, 0, +-1)), turned as the component (`R`, or
//!   `R Rx(pi)` when the definition copy is mirrored along y, `def+64 & 2`),
//!   at `0.25 vp - com + R constraint_pos_parent`; mass `+328`, groups 0 / 0
//!   on the host; friction 0.1, damping (0, 0.3), gravity `+332`; a ghost
//!   sphere of `def+2148` (`wheel_radius`) in 0x220 / -1 ignoring the ski and
//!   the vehicle's body; a hinge (collisions between the two off) with
//!   frame A `[turn Ry(pi/2) | hub]` on the body and frame B `[Ry(pi/2) | 0]`
//!   on the ski - it turns about the ski's x -, limits `J+288 -+ 0.2` (`J+288`
//!   is 0 when made, `sub_1400F71D0`), its motor on with an impulse
//!   `(spring_factor * 100) * spring_factor` toward +1 rad/s (-1 when the
//!   copy is mirrored along exactly one of y and z);
//! * step B `sub_1403343E0` (vt+856): the steering (`input_float`, `+832`)
//!   clamped to -1..1 and negated is the angle `+792`, taken only when it
//!   moved more than 0.001 and the ski is undamaged; frame A's turn is
//!   turned by that angle about the component's y every tick
//!   (`set_constraint_hinge_set_frames`); over the points the ghost
//!   overlapped, a sideways grip ([`slide`]); the ski is roused when its
//!   angle changed by more than 0.01 since it last moved
//!   (`set_activate_threshold`, `sub_1400F81F0` -> `sub_1400F28A0`).
//!
//! Nothing of it is in the state sent to clients beyond its slot (the
//! component's 8 bytes after its damage), and it has no element of message 18
//! (vt+816 is the common `sub_1400BD8E0`).

use super::disc::{Frame64, Point};
use crate::blueprint::ComponentPlan;
use crate::definition::ComponentDefinition;

/// The class.
pub const CLASS_SKI: u32 = 40;
/// What the mass-ratio rule starts it with (`sub_140334350`: `+328 = 10.0`).
pub const MASS: f64 = 10.0;
/// Its two spheres: their radius and how far along its z each is
/// (`sub_140333870`: `sub_1400ED4D0(.., 0.2)` at z = +1 and -1).
pub const BALL_RADIUS: f64 = 0.2;
pub const BALL_AT: f64 = 1.0;
/// `set_friction(ski, 0.1)`, `set_damping(ski, 0.0, 0.3)`.
pub const FRICTION: f32 = 0.1;
pub const SPIN_DAMPING: f32 = 0.3;
/// How far the hinge turns either way of where it was made (`J+288 -+ 0.2`).
pub const SWING: f32 = 0.2;
/// `spring_factor` when the vehicle states none (`sub_1403333A0`, `sub_1403336F0`).
pub const SPRING_FACTOR: f32 = 0.25;
/// The steering is taken when it moved more than this (0x14033443C).
pub const STEER_STEP: f32 = 0.001;
/// The angle that rouses a ski at rest (`sub_1400F28A0`, `dword_1409AD304`).
pub const WAKE_STEP: f32 = 0.01;
/// The grip of step B (`sub_1403343E0`): a contact counts within
/// `0.6 def+2148` of the ski's plane; the sideways slip counts up to 5 m/s;
/// the force is `(100 slip) 0.4` on the ski at the contact and five times it
/// on the body, each at most 100 m/s2 times the mass given.
pub const PLANE: f32 = 0.60000002;
pub const SLIP_MOST: f32 = 5.0;
pub const SLIP_GAIN: f32 = 100.0;
pub const SLIP_SHARE: f32 = 0.40000001;
pub const ON_BODY: f32 = 5.0;
pub const ACCELERATION_MOST: f32 = 100.0;

/// A 3x3 f32 matrix as the original keeps one: its columns one after the
/// other (`sub_1400CD940`).
pub type M3 = [f32; 9];

/// `out = a b` as `sub_1400CA430` sums it.
pub fn mul(a: &M3, b: &M3) -> M3 {
    let mut out = [0.0; 9];
    for j in 0..3 {
        for i in 0..3 {
            out[3 * j + i] = (b[3 * j + 1] * a[3 + i] + b[3 * j] * a[i]) + b[3 * j + 2] * a[6 + i];
        }
    }
    out
}

/// A ski as built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    /// The component's rotation without its mirroring (`comp+48`).
    pub rotation: M3,
    /// The mirror bits of the definition's copy (`def+64`): 1 x, 2 y, 4 z.
    pub mirror: u8,
    /// Its cell (`vp`).
    pub voxel: [i32; 3],
    /// `R constraint_pos_parent` (the copy's, mirrored), summed as the
    /// build sums it (0x140333A1D).
    pub reach: [f32; 3],
    /// `wheel_radius` (`def+2148`): the ghost's radius and the depth a
    /// contact may have.
    pub radius: f32,
    /// `spring_factor` (`+840`).
    pub spring: f32,
}

/// What a ski keeps.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    /// The steering angle (`+792`), radians.
    pub angle: f32,
}

impl Params {
    /// The ski of a class-40 component; `spring` is the vehicle's
    /// `spring_factor` for it.
    pub fn of(kind: &ComponentDefinition, component: &ComponentPlan, spring: Option<f32>) -> Params {
        let rotation = component.rotation.map(|v| v as f32);
        let signs = [1u8, 2, 4].map(|bit| if component.mirror & bit != 0 { -1.0f32 } else { 1.0 });
        let c = [0, 1, 2].map(|i| kind.drive.constraint_pos_parent[i] * signs[i]);
        let r = &rotation;
        let reach = [0, 1, 2].map(|i| (c[1] * r[3 + i] + c[0] * r[i]) + c[2] * r[6 + i]);
        Params { rotation, mirror: component.mirror, voxel: component.position, reach, radius: kind.wheel_radius, spring: spring.unwrap_or(SPRING_FACTOR) }
    }

    fn mirrored(&self, bit: u8) -> bool {
        self.mirror & bit != 0
    }

    /// Where the ski's middle and the hinge are, from the piece's centre of
    /// mass `com`, in the piece's grid (0x140333A1D): `R c + (0.25 vp - com)`.
    pub fn hub(&self, com: [f32; 3]) -> [f32; 3] {
        [0, 1, 2].map(|i| self.reach[i] + (self.voxel[i] as f32 * 0.25 - com[i]))
    }

    /// The ski's turn in the piece's grid: `R`, or `R Rx(pi)` for a copy
    /// mirrored along y (0x14033399F: `xmmword_1409AE730` = 1.0f, then
    /// `cos pi`, `sin pi`, 0, `-sin pi`, `cos pi`).
    pub fn turn(&self) -> M3 {
        if !self.mirrored(2) {
            return self.rotation;
        }
        let (s, c) = (std::f32::consts::PI.sin(), std::f32::consts::PI.cos());
        mul(&self.rotation, &[1.0, 0.0, 0.0, 0.0, c, s, 0.0, -s, c])
    }

    /// The hinge's frame on the ski (`Ry(pi/2)`, 0x140333BF9): its Z is the
    /// ski's x.
    pub fn frame_b() -> M3 {
        let (s, c) = (std::f32::consts::FRAC_PI_2.sin(), std::f32::consts::FRAC_PI_2.cos());
        [c, 0.0, -s, 0.0, 1.0, 0.0, s, 0.0, c]
    }

    /// The hinge's frame on the body as built: `turn Ry(pi/2)`.
    pub fn frame_a(&self) -> M3 {
        mul(&self.turn(), &Self::frame_b())
    }

    /// The hinge's motor as built (0x140333D88): on, an impulse a sub-step
    /// of `(spring_factor * 100) * spring_factor`, toward +1 rad/s, -1 when
    /// the copy is mirrored along exactly one of y and z.
    pub fn motor(&self) -> (f32, f32) {
        let target = if self.mirrored(2) != self.mirrored(4) { -1.0 } else { 1.0 };
        ((self.spring * 100.0) * self.spring, target)
    }

    /// The turn of the steering by `angle` about the component's y
    /// (0x140334460..0x14033456F), as the tick builds it.
    pub fn steering(&self, angle: f32) -> M3 {
        let r = &self.rotation;
        let z = (r[2] * 0.0 + r[5]) + r[8] * 0.0;
        let y = (r[1] * 0.0 + r[4]) + r[7] * 0.0;
        let x = (r[0] * 0.0 + r[3]) + r[6] * 0.0;
        let (c, s) = (angle.cos(), angle.sin());
        let t = 1.0 - c;
        let zt = z * t;
        [
            ((t * x) * x) + c,
            ((t * x) * y) + (z * s),
            ((t * x) * z) - (y * s),
            ((y * t) * x) - (z * s),
            ((y * t) * y) + c,
            ((y * t) * z) + (s * x),
            (zt * x) + (y * s),
            (zt * y) - (s * x),
            (zt * z) + c,
        ]
    }

    /// The hinge's frame on the body steered by `angle`: the steering
    /// times the built frame (`sub_1400CA430(v201, v202)`).
    pub fn steered_frame(&self, angle: f32) -> M3 {
        mul(&self.steering(angle), &self.frame_a())
    }

    /// The ski's sideways axis in the piece's grid, steered:
    /// `(S R) (sx, sy 0, sz 0)` with the mirror's signs (0x1403345E4..).
    pub fn across(&self, angle: f32) -> [f32; 3] {
        let m = mul(&self.steering(angle), &self.rotation);
        let sign = |bit| if self.mirrored(bit) { -1.0f32 } else { 1.0 };
        let (a, b, c) = (sign(1), sign(2) * 0.0, sign(4) * 0.0);
        [0, 1, 2].map(|i| (b * m[3 + i] + a * m[i]) + c * m[6 + i])
    }
}

/// The steering of step B (0x140334400..0x14033442A): the input held to
/// -1..1 and negated is taken when it moved more than 0.001, unless the ski
/// is damaged (`comp+8`). Whether the angle changed.
pub fn steer(s: &mut State, input: f32, damaged: bool) -> bool {
    let angle = super::bounded(input, -1.0, 1.0) * -1.0;
    if (s.angle - angle).abs() > STEER_STEP && !damaged {
        s.angle = angle;
        return true;
    }
    false
}

/// `set_activate_threshold` (`sub_1400F28A0`): a ski that moves holds the
/// angle; one at rest is roused when the angle is more than 0.01 from what
/// it holds (`held`, `+800`: the angle when the ski was last seen moving).
/// Whether to rouse it.
pub fn rouse(held: &mut f32, angle: f32, asleep: bool) -> bool {
    if !asleep {
        *held = angle;
        return false;
    }
    (angle - *held).abs() > WAKE_STEP
}

/// What step B keeps per thing the ski touches (the 144-byte records at
/// `+744`). The original's anchor never moves off the contact (`e` is
/// `sqrt(0)`, 0x140334A6C), so nothing kept here changes a force; it is
/// kept as the original keeps it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Record {
    pub object: u64,
    /// The contact point (`+8`, `+104`) and normal (`+32`).
    pub at: [f64; 3],
    pub normal: [f32; 3],
    /// The point in the vehicle body's frame (`+44`) and in the other
    /// thing's (`+56`, `+92`).
    pub on_body: [f32; 3],
    pub on_other: [f32; 3],
    /// The sideways slip along the ground (`+132`) and the force (`+80`).
    pub slip: [f32; 3],
    pub force: [f32; 3],
}

/// A force of step B: on the ski at `at` (`set_impulse`, wake 0) or on the
/// vehicle's body (`set_impulse_threshold`, holder `+848`), in the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Push {
    pub on_ski: bool,
    pub force: [f64; 3],
    pub at: [f64; 3],
}

/// The ski as step B reads it: its centre (`obj+24`), velocity and spin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    pub centre: [f64; 3],
    pub velocity: [f32; 3],
    pub spin: [f32; 3],
}

/// Step B's grip (`sub_1403343E0`, 0x140334790..0x140334CFA): over the
/// points the ghost overlapped in the last step, in their order, for each
/// thing touched (its first point within `0.6 R` of the ski's plane - the
/// plane across `axle`, the steered sideways axis in the world - and the
/// later ones of it merged in) the slip of the ski against it along
/// `axle`, square to the first point's normal, at most 5 m/s, pushes back:
/// `(100 slip) 0.4` on the ski, five times it on the body. `body` is the
/// vehicle's body's frame (`a5`), `mass` the mass that bounds the forces
/// (`a7`). The types and the order of every sum are the original's.
pub fn slide(p: &Params, records: &mut Vec<Record>, points: &[Point], ski: &Body, body: &Frame64, axle: [f64; 3], mass: f32) -> Vec<Push> {
    let c = ski.centre;
    let (v, w) = (ski.velocity, ski.spin);
    let plane = p.radius * PLANE;
    let mut list: Vec<Point> = points.to_vec();
    let mut touched = vec![false; records.len()];
    let mut pushes = Vec::new();
    let [ax, ay, az] = axle;
    let mut i = 0;
    while i < list.len() {
        let first = list[i];
        i += 1;
        let Some(o) = first.other else { continue };
        let (dx, dy, dz) = (first.at[0] - c[0], first.at[1] - c[1], first.at[2] - c[2]);
        // 0x1403347D7: `(dy ay + ax dx) + dz az`, made f32.
        let lateral = ((dy * ay + ax * dx) + dz * az) as f32;
        if !(plane > lateral.abs()) {
            continue;
        }
        let [mut nx, mut ny, mut nz] = first.normal;
        let mut h = -(((f64::from(nx) * dx + f64::from(ny) * dy) + f64::from(nz) * dz) as f32);
        let mut j = i;
        while j < list.len() {
            if list[j].other.map(|x| x.object) == Some(o.object) {
                let (ex, ey, ez) = (list[j].at[0] - c[0], list[j].at[1] - c[1], list[j].at[2] - c[2]);
                if f64::from(plane) > ((ex * ax + ay * ey) + az * ez).abs() {
                    let n = list[j].normal;
                    nx += n[0];
                    ny += n[1];
                    nz += n[2];
                    h = h.min(-(((f64::from(n[0]) * ex + ey * f64::from(n[1])) + ez * f64::from(n[2])) as f32));
                }
                list.remove(j);
            } else {
                j += 1;
            }
        }
        if !(p.radius > h) {
            continue;
        }
        let size = ((nx * nx + ny * ny) + nz * nz).sqrt();
        let n = if size <= 0.0 { [1.0, 0.0, 0.0] } else { [nx / size, ny / size, nz / size] };
        let at = [0, 1, 2].map(|k| c[k] - f64::from(n[k] * h));
        // The record of this thing: the last of its own (0x140334870), or
        // a new one at the end.
        let place = match records.iter().rposition(|r| r.object == o.object) {
            Some(place) => {
                if let Some(t) = touched.get_mut(place) {
                    *t = true;
                }
                place
            }
            None => {
                records.push(Record { object: o.object, at, normal: [0.0; 3], on_body: [0.0; 3], on_other: [0.0; 3], slip: [0.0; 3], force: [0.0; 3] });
                records.len() - 1
            }
        };
        let local = |f: &Frame64| {
            let d = [0, 1, 2].map(|k| at[k] - f.origin[k]);
            f.axes.map(|a| ((a[0] * d[0] + a[1] * d[1]) + a[2] * d[2]) as f32)
        };
        // The slip: the other thing's surface against the ski's, f32.
        let r = [0, 1, 2].map(|k| (at[k] - c[k]) as f32);
        let ro = [0, 1, 2].map(|k| (at[k] - o.centre[k]) as f32);
        let (ov, ow) = (o.velocity, o.spin);
        let ski_x = ((r[2] * w[1]) - (r[1] * w[2])) + v[0];
        let ski_y = ((r[0] * w[2]) - (r[2] * w[0])) + v[1];
        let ski_z = ((r[1] * w[0]) - (r[0] * w[1])) + v[2];
        let slip_x = (((ro[2] * ow[1]) - (ro[1] * ow[2])) + ov[0]) - ski_x;
        let slip_y = (((ro[0] * ow[2]) - (ro[2] * ow[0])) + ov[1]) - ski_y;
        let slip_z = (((ro[1] * ow[0]) - (ro[0] * ow[1])) + ov[2]) - ski_z;
        let (fx, fy, fz) = (ax as f32, ay as f32, az as f32);
        // Along the axle only (0x140334BB0).
        let along = f64::from(((slip_x * fx) + (fy * slip_y)) + (slip_z * fz));
        let mut sz = (az * along) as f32;
        let mut sy = (ay * along) as f32;
        let mut sx = (along * ax) as f32;
        let size = ((sy * sy) + (sx * sx)) + (sz * sz);
        let size = size.sqrt();
        if size > SLIP_MOST {
            let k = SLIP_MOST / size;
            sx *= k;
            sy *= k;
            sz *= k;
        }
        let m = first.normal;
        let into = ((m[0] * sx) + (m[1] * sy)) + (m[2] * sz);
        let slip = [sx - m[0] * into, sy - m[1] * into, sz - m[2] * into];
        // The anchor's spring is `sqrt(0) * 100` (0x140334A6C): no pull.
        let pull = 0.0f32 * SLIP_GAIN;
        let force = [((slip[0] * SLIP_GAIN) + pull) * SLIP_SHARE, (pull + (slip[1] * SLIP_GAIN)) * SLIP_SHARE, (pull + (slip[2] * SLIP_GAIN)) * SLIP_SHARE];
        records[place] = Record { object: o.object, at, normal: n, on_body: local(body), on_other: local(&o.frame), slip, force };
        let bounded = |f: [f32; 3]| super::limited(f, ACCELERATION_MOST, mass).map(f64::from);
        // On the ski at the first point, on the body at the contact, each
        // given from its body's centre as f32 (0x140334C26, 0x140334C93).
        let ski_at = [c[0] + f64::from(dx as f32), c[1] + f64::from(dy as f32), c[2] + f64::from(dz as f32)];
        let body_at = [0, 1, 2].map(|k| body.origin[k] + f64::from((at[k] - body.origin[k]) as f32));
        pushes.push(Push { on_ski: true, force: bounded(force), at: ski_at });
        pushes.push(Push { on_ski: false, force: bounded(force.map(|f| f * ON_BODY)), at: body_at });
    }
    // Records of things not touched in this tick are let go; those made in
    // it stay (0x140334D20).
    let mut k = 0;
    records.retain(|_| {
        k += 1;
        touched.get(k - 1).copied().unwrap_or(true)
    });
    pushes
}

/// The axle in the world: `across` turned by the body's f64 matrix
/// (0x140334670: x `(a.y M4 + a.x M0) + a.z M8`, y `(a.x M1 + a.y M5) +
/// a.z M9`, z `(a.x M2 + a.y M6) + a.z M10`).
pub fn axle(across: [f32; 3], body: &Frame64) -> [f64; 3] {
    let [x, y, z] = across.map(f64::from);
    let a = &body.axes;
    [(y * a[1][0] + x * a[0][0]) + z * a[2][0], (x * a[0][1] + y * a[1][1]) + z * a[2][1], (x * a[0][2] + y * a[1][2]) + z * a[2][2]]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::disc::Other;

    fn plain() -> Params {
        Params { rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], mirror: 0, voxel: [4, 0, 8], reach: [0.0, 0.25, 0.0], radius: 0.25, spring: 0.25 }
    }

    #[test]
    fn the_ski_is_built_and_steered_as_the_original() {
        let p = plain();
        // At 0.25 vp + (0, 0.25, 0) from the centre of mass.
        assert_eq!(p.hub([0.5, 0.0, 1.0]), [0.5, 0.25, 1.0]);
        // The hinge turns about the ski's x: frame A's z.
        let a = p.frame_a();
        assert!((a[6] - 1.0).abs() < 1e-6 && a[7].abs() < 1e-6 && a[8].abs() < 1e-6, "{a:?}");
        assert_eq!(p.motor(), (6.25, 1.0));
        let flipped = Params { mirror: 2, ..p };
        assert_eq!(flipped.motor(), (6.25, -1.0));
        assert_eq!(Params { mirror: 6, ..p }.motor().1, 1.0);
        // Mirrored along y: turned half round about x.
        let t = flipped.turn();
        assert!((t[4] + 1.0).abs() < 1e-6 && (t[8] + 1.0).abs() < 1e-6, "{t:?}");
        // The steering: input 1 is angle -1, a turn about y; a small move is
        // not taken; a damaged ski keeps its angle.
        let mut s = State::default();
        assert!(steer(&mut s, 3.0, false));
        assert_eq!(s.angle, -1.0);
        assert!(!steer(&mut s, 0.9995, false));
        assert!(!steer(&mut s, 0.0, true));
        assert_eq!(s.angle, -1.0);
        let across = p.across(s.angle);
        // x turned by -1 rad about y.
        assert!((across[0] - (-1.0f32).cos()).abs() < 1e-6 && (across[2] - 1.0f32.sin()).abs() < 1e-6, "{across:?}");
        assert_eq!(Params { mirror: 1, ..p }.across(0.0)[0], -1.0);
        // The threshold: a moving ski holds the angle; one at rest wakes
        // when it is more than 0.01 off.
        let mut held = 0.0;
        assert!(!rouse(&mut held, s.angle, false));
        assert!(!rouse(&mut held, -0.995, true));
        assert!(rouse(&mut held, -0.98, true));
    }

    #[test]
    fn the_ski_grips_sideways_only() {
        let p = plain();
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let body = Frame64 { origin: [0.0, 2.0, 0.0], axes: identity };
        let ground = Other { object: 7, frame: Frame64 { origin: [0.0; 3], axes: identity }, centre: [0.0; 3], velocity: [0.0; 3], spin: [0.0; 3] };
        let point = |at| Point { at, normal: [0.0, 1.0, 0.0], other: Some(ground) };
        let axle = axle(p.across(0.0), &body);
        assert_eq!(axle, [1.0, 0.0, 0.0]);
        let mut records = Vec::new();
        // Sliding along its length: nothing.
        let along = Body { centre: [0.0, 0.2, 0.0], velocity: [0.0, 0.0, 3.0], spin: [0.0; 3] };
        let pushes = slide(&p, &mut records, &[point([0.0, 0.0, 0.0])], &along, &body, axle, 1000.0);
        assert!(pushes.iter().all(|q| q.force == [0.0; 3]) && pushes.len() == 2, "{pushes:?}");
        assert_eq!(records.len(), 1);
        // Sideways at 2 m/s: 80 N back on the ski, 400 on the body.
        let aside = Body { velocity: [2.0, 0.0, 3.0], ..along };
        let pushes = slide(&p, &mut records, &[point([0.0, 0.0, 0.0])], &aside, &body, axle, 1000.0);
        assert!((pushes[0].force[0] + 80.0).abs() < 1e-3 && (pushes[1].force[0] + 400.0).abs() < 1e-2, "{pushes:?}");
        assert_eq!(pushes[1].at, [0.0, 0.0, 0.0]);
        // Capped at 5 m/s of slip: 200 N.
        let fast = Body { velocity: [9.0, 0.0, 0.0], ..along };
        let pushes = slide(&p, &mut records, &[point([0.0, 0.0, 0.0])], &fast, &body, axle, 1000.0);
        assert!((pushes[0].force[0] + 200.0).abs() < 1e-3, "{pushes:?}");
        // A light vehicle: at most 100 m/s2 times its mass.
        let pushes = slide(&p, &mut records, &[point([0.0, 0.0, 0.0])], &fast, &body, axle, 1.0);
        assert!((pushes[1].force[0] + 100.0).abs() < 1e-3, "{pushes:?}");
        // Out of the ski's plane (0.6 R = 0.15), or deeper than R: nothing,
        // and the record is let go.
        assert!(slide(&p, &mut records, &[point([0.2, 0.0, 0.0])], &aside, &body, axle, 1000.0).is_empty());
        assert!(records.is_empty());
        assert!(slide(&p, &mut records, &[point([0.0, -0.3, 0.0])], &aside, &body, axle, 1000.0).is_empty());
        // Points of its own vehicle (no `other`) are passed.
        assert!(slide(&p, &mut records, &[Point { other: None, ..point([0.0; 3]) }], &aside, &body, axle, 1000.0).is_empty());
    }
}
