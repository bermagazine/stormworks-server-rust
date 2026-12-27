//! The older wheels (class 4: `wheel_small`, `wheel_medium`,
//! `wheel_coaster`, `wheel_coaster_large`): a ball of their own in the
//! world, held to the vehicle's body by a hinge, as the original builds
//! them (`reference/notes/joints.md`, 2.8; `drive_chain.md`, 4.6).
//!
//! Read in IDA for this (v1.15.26):
//!
//! * creation `sub_1402B7DB0` (vt+736): a dynamic sphere of
//!   `0.65 * wheel_radius` and the component's mass at the hub
//!   `0.25 * vp - com + R * constraint_pos_parent`; a hinge between body and
//!   sphere with collisions between the two off, frame A `[R * Q | hub]`,
//!   `Q` by `constraint_axis` turning the hinge's Z onto the definition's
//!   x (axis 0), y (1) or z (2); the hinge is made on every process;
//! * step B `sub_1402B8940`: the steering (`input_float_2`, clamped to
//!   -1..1 and taken as radians) turns frame A about the component's z
//!   every tick (`set_constraint_hinge_set_frames`); then a tyre model over
//!   the contacts of a ghost sphere of the full radius pushes on sphere and
//!   body (`F = (100 e + 100 slip) grip k`, five times that on the body);
//! * step C `sub_1402BA420`: the hinge's measured turn a tick, times 60,
//!   is the wheel's speed `w`; with a torque island the wheel proposes `w`
//!   with weight `mass * 0.05` (`0.175` for definitions of revision 1) and
//!   takes the island's speed back; `rotation_speed = (1 - brake) * w`;
//!   the hinge's motor drives toward `rotation_speed * sign` with an
//!   impulse of `island mass * 1000`, rising to 10000 with the brake.
//!
//! The tyre model of step B ([`slip`], `read_wheels.md` 5.2) works on what
//! a ghost sphere of the full radius around the ball overlaps; the world
//! has such a ghost under Bullet only, so under rapier the ball's own
//! friction with the ground ([`GRIP_FRICTION`] times `grip_factor`, as the
//! original gives the sphere) is all there is. The ball is what carries the
//! vehicle, in the original as here (the visible wheel is no bigger: the
//! three cells across a `wheel_small` keeps free are 0.375 m to the side of
//! its hub, the ball's radius 0.377 m).

use super::torque::Slot;
use crate::blueprint::ComponentPlan;
use crate::definition::ComponentDefinition;
use crate::joint::Command;

/// The class of these wheels.
pub const CLASS_WHEEL: u32 = 4;
/// The ball's radius, a share of `wheel_radius` (0x1409AD660 as read in
/// `sub_1402B7DB0`: 0.64999998).
pub const BALL_SHARE: f32 = 0.65;
/// The friction the ball is given, times `grip_factor` (`sub_1402B7DB0`,
/// `dword_1409ADCE0` = 4.0, `read_wheels.md` 5.1).
pub const GRIP_FRICTION: f32 = 4.0;
/// How strong the motor holds the wheel when fully braked, an impulse a
/// sub-step (0x1409AE0AC, 10000, read in `sub_1402BA420`).
pub const BRAKE_IMPULSE: f32 = 10000.0;
/// What the island's effective mass (`slot+52`, `comp+412`) is multiplied
/// by for the motor's impulse (`sub_1402BA420` 0x1402BA537:
/// `dword_1409AE054` = 0x447A0000 = 1000.0).
pub const ISLAND_IMPULSE: f32 = 1000.0;
/// The weight a wheel proposes its speed to its island with, a share of
/// its mass (0.05; 0.175 for definitions of `revision` 1, which no stock
/// class-4 definition is).
pub const SLOT_WEIGHT: f32 = 0.05;
/// The angular damping of the ball, Bullet's (`sub_1402B7DB0`:
/// `set_damping(ball, 0, 0.3)`, `read_wheels.md` 5.1).
pub const BALL_SPIN_DAMPING: f32 = 0.3;
/// The tyre model of step B (`sub_1402B8940`, `read_wheels.md` 5.2): a
/// contact counts within `0.6 R` of the wheel's plane (0x1402B8FD8); the
/// slip counts up to 5 m/s; the braked tyre is dragged at most a metre
/// from where it held; the force is `(100 e + 100 slip) grip k`, `k` 0.4
/// (0.6 for a definition whose `def+736` is 1, which no stock class-4
/// definition has: not read here), on the ball at the contact and five
/// times it on the body, each at most 100 m/s2 times the vehicle's mass.
pub const SLIP_PLANE: f32 = 0.6;
pub const SLIP_MOST: f32 = 5.0;
pub const DRAG_MOST: f32 = 1.0;
pub const SLIP_GAIN: f32 = 100.0;
pub const SLIP_SHARE: f32 = 0.4;
pub const SLIP_ON_BODY: f32 = 5.0;
pub const SLIP_ACCELERATION_MOST: f32 = 100.0;
/// The ball counts in the mass-ratio rule as a body of its own, with a
/// floor of the vehicle's heaviest piece over this (`drive_chain.md`, 4.6).
pub const MASS_FLOOR: f32 = 1.0 / 120.0;
/// Which way the steering turns the hinge about the component's z.
/// UNVERIFIED: the sense of the original's axis-angle matrix in
/// `sub_1402B8940` was not followed through to the world.
pub const STEER_SENSE: f32 = 1.0;

/// A class-4 wheel as built: where and how it sits, in metres and
/// directions of the vehicle's grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    /// The hub: where the ball's middle is and the hinge holds it.
    pub hub: [f32; 3],
    /// The hinge's frame on the body: its X, Y and Z; the wheel turns
    /// about Z, its axle.
    pub axes: [[f32; 3]; 3],
    /// What the steering turns the frame about: the component's z.
    pub steer_axis: [f32; 3],
    /// The ball's radius, and the mass and friction it is given; and the
    /// definition's `wheel_radius` (`def+2148`), the ghost's radius.
    pub radius: f32,
    pub wheel_radius: f32,
    /// `grip_factor` (`comp+1120`), which step B multiplies by.
    pub grip: f32,
    /// The axle when not steered (`Mr e_axis`), across which a contact
    /// counts.
    pub axle: [f32; 3],
    pub mass: f32,
    pub friction: f32,
    /// -1 where the component's mirroring turns its spin round (as the
    /// class-41 wheel's binding has it, `drive_chain.md` 4.2: UNVERIFIED
    /// for class 4, whose binding was not read), and its steering.
    pub spin: f32,
    pub steer: f32,
    /// What it proposes its speed to its island with.
    pub weight: f32,
}

/// What a class-4 wheel keeps from tick to tick; the names are those of
/// its state (`is_on`, `steering_rotation`, `prev_rotation`,
/// `rotation_speed`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    pub is_on: bool,
    pub steering_rotation: f32,
    pub prev_rotation: f32,
    pub rotation_speed: f32,
    /// The hinge's angle as the world last read it (Bullet's sense).
    pub reading: f64,
    /// What the hinge's motor was told last.
    pub command: Command,
    /// The steering the world's hinge frame has now.
    pub steered: f32,
}

impl Params {
    /// The wheel of a class-4 component; `grip` is the vehicle's
    /// `grip_factor` for it. None for one whose definition has no wheel.
    pub fn of(kind: &ComponentDefinition, component: &ComponentPlan, grip: f32) -> Option<Params> {
        let wheel = kind.wheel?;
        let a = &kind.drive;
        // The component's rotation without its mirroring (`comp+48`): the
        // mirroring is in the definition's copy, which moves the hub, not
        // the hinge's axes. So a wheel mirrored onto the other side of a
        // vehicle turns its axle the same way as the original, and drives
        // the same way (with the spin sign below).
        let r = component.rotation.map(|v| v as f32);
        let (x, y, z) = ([r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]);
        let neg = |v: [f32; 3]| v.map(|c| -c);
        // `Q` of `sub_1402B7DB0`: its rows X, Y, Z by `constraint_axis`.
        let axes = match a.constraint_axis {
            0 => [neg(z), y, x],
            1 => [x, neg(z), y],
            _ => [x, y, z],
        };
        let [mx, my, mz] = [1u8, 2, 4].map(|bit| component.mirror & bit != 0);
        let spin_flipped = match a.constraint_axis {
            0 => my ^ mz,
            1 => mx ^ mz,
            _ => mx ^ my,
        };
        let grip = if grip.is_finite() { grip } else { 1.0 };
        Some(Params {
            hub: component.place_point(wheel.centre),
            axes,
            steer_axis: z,
            radius: BALL_SHARE * wheel.radius,
            wheel_radius: wheel.radius,
            grip,
            axle: match a.constraint_axis {
                0 => x,
                1 => y,
                _ => z,
            },
            mass: kind.mass,
            friction: GRIP_FRICTION * grip,
            spin: if spin_flipped { -1.0 } else { 1.0 },
            steer: if mx ^ my { -1.0 } else { 1.0 },
            weight: kind.mass * SLOT_WEIGHT,
        })
    }

    /// The hinge's frame on the body with the wheel steered as `state`
    /// says: X, Y and Z turned about [`Params::steer_axis`].
    pub fn steered_axes(&self, state: &State) -> [[f32; 3]; 3] {
        let angle = STEER_SENSE * state.steering_rotation;
        if angle == 0.0 {
            return self.axes;
        }
        self.axes.map(|v| super::turned(v, self.steer_axis, angle))
    }
}

/// Step B's share that is worked out: the steering input, turned by the
/// mirroring and held to -1..1 (radians). A damaged wheel takes the
/// steering it has instead of its input (0x1402B89CF: `comp+8 ? comp+548 :
/// comp+528`), turned by the mirroring all the same - so a damaged
/// mirrored wheel's steering changes sign every tick, as in the original.
pub fn steer(p: &Params, s: &mut State, input: f32, damaged: bool) {
    let input = if damaged { s.steering_rotation } else { input };
    // `fminf(fmaxf(x, -1), 1)` (0x1402b8a0e): an input that is no number
    // steers to -1, as in the original.
    s.steering_rotation = super::bounded(input * p.steer, -1.0, 1.0);
}

/// Step C (`sub_1402BA420`): the wheel's speed from how far its hinge
/// turned since the last tick, through its torque island, and what the
/// hinge's motor is told. `brake` and `variable` are its "Brake" and
/// "Variable Brake" inputs. Damaged, the brake still works on the motor,
/// but `is_on` - which step B's hold reads - is cleared (0x1402BA462).
pub fn tick(p: &Params, s: &mut State, brake: bool, variable: f32, damaged: bool, slot: &mut Slot) -> Command {
    s.is_on = brake && !damaged;
    let brake = if brake {
        1.0
    } else {
        super::bounded(variable, 0.0, 1.0)
    };
    let angle = s.reading as f32;
    let mut d = angle - s.prev_rotation;
    s.prev_rotation = angle;
    if d > std::f32::consts::PI {
        d -= std::f32::consts::TAU;
    }
    if d < -std::f32::consts::PI {
        d += std::f32::consts::TAU;
    }
    let measured = d * 60.0 * p.spin;
    let (w, island) = if slot.joined() { (slot.exchange(p.weight, measured), slot.effective) } else { (measured, 0.0) };
    s.rotation_speed = (1.0 - brake) * w;
    let base = island * ISLAND_IMPULSE;
    let strength = (BRAKE_IMPULSE - base) * brake + base;
    s.command = Command { on: true, strength, target: s.rotation_speed * p.spin };
    s.command
}

/// What step B of a class-4 wheel holds on to from tick to tick, per thing
/// its tyre touches (the 144-byte records at `comp+816`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hold {
    /// What it touches (any number that tells one thing from another): a
    /// body, or one object of the ground (a tile mesh, a sea-floor patch).
    pub object: u64,
    /// Where the braked tyre holds on to it, in its frame (`record+92`,
    /// three f32 written with `movss` at 0x1402B9CBF..0x1402B9CC9). A new
    /// record's is zero: the thing's own origin (0x1402B9515).
    pub anchor: [f32; 3],
}

/// A frame in the world: its origin and its x, y and z (the columns of
/// the original's 4x4 f64 matrices, `obj+24`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame64 {
    pub origin: [f64; 3],
    pub axes: [[f64; 3]; 3],
}

impl Frame64 {
    /// `M * local + origin`, summed as the original does
    /// (0x1402B9A29: `(l0 M0 + l1 M4) + l2 M8 + t`).
    fn to_world(&self, l: [f64; 3]) -> [f64; 3] {
        let a = &self.axes;
        [0, 1, 2].map(|k| l[0] * a[0][k] + l[1] * a[1][k] + l[2] * a[2][k] + self.origin[k])
    }

    /// `M^T (w - origin)`, the transpose taken for the inverse
    /// (0x1402B9C88..0x1402B9CBA: `(dy M1 + dx M0) + dz M2`), as f32.
    fn to_local(&self, w: [f64; 3]) -> [f32; 3] {
        let d = [0, 1, 2].map(|k| w[k] - self.origin[k]);
        self.axes.map(|a| (d[1] * a[1] + d[0] * a[0] + d[2] * a[2]) as f32)
    }
}

/// A thing the ghost of a class-4 wheel overlapped, as step B needs it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Other {
    pub object: u64,
    /// Its frame (`obj+24`): a body's centre of mass and turn; for the
    /// ground the frame of the tile mesh or patch touched.
    pub frame: Frame64,
    /// Its centre of mass (`obj+120`, f64), velocity and spin (`obj+152`,
    /// `obj+164`, f32): nothing for the ground.
    pub centre: [f64; 3],
    pub velocity: [f32; 3],
    pub spin: [f32; 3],
}

/// The ball as step B reads it: its centre (`obj+24`'s origin, f64), its
/// velocity and spin (f32).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ball {
    pub centre: [f64; 3],
    pub velocity: [f32; 3],
    pub spin: [f32; 3],
}

/// One point the ghost overlapped (`sub_1400EF780`): on the other thing,
/// the normal out of it toward the ghost; `None` for a thing that is no
/// rigid body or is of the wheel's own vehicle (both skipped, 0x1402B90D6).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub at: [f64; 3],
    pub normal: [f32; 3],
    pub other: Option<Other>,
}

/// A force of step B: on the ball at `at` (`set_impulse`, never rousing)
/// or on the vehicle's body (`set_impulse_threshold`), both in the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlipPush {
    pub on_ball: bool,
    pub force: [f64; 3],
    pub at: [f64; 3],
}

/// Step B's tyre model (`sub_1402B8940`, 0x1402B8FC6 .. 0x1402BA00A): over
/// the points the ghost overlapped in the last step, in their order, for
/// each thing touched (its first point within `0.6 R` of the wheel's plane,
/// the later ones within it merged in) a slip spring between ball and
/// ground. `ball` is the ball as the world has it; `body` the vehicle's
/// body's frame (`a5`, at its centre of mass); `axle` the unsteered axle in
/// the world (`Mr e_axis` turned by the body's f64 matrix); `mass` the
/// vehicle's (`M`, which bounds the forces); `brake` the "Brake" as the last
/// step C left it (`comp+536`, cleared on a damaged wheel). The types and
/// the order of every sum are the original's: f64 places, f32 normals,
/// slips, forces and anchors.
pub fn slip(p: &Params, holds: &mut Vec<Hold>, points: &[Point], ball: &Ball, body: &Frame64, axle: [f64; 3], brake: bool, mass: f32) -> Vec<SlipPush> {
    let c = ball.centre;
    let (v, w) = (ball.velocity, ball.spin);
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    // 0x1402B8FD8: `def+2148 * 0.6` as f32.
    let plane = p.wheel_radius * SLIP_PLANE;
    let mut list: Vec<Point> = points.to_vec();
    let mut touched = vec![false; holds.len()];
    let mut pushes = Vec::new();
    let mut i = 0;
    while i < list.len() {
        let first = list[i];
        i += 1;
        let Some(o) = first.other else { continue };
        let d = sub(first.at, c);
        // 0x1402B9143: the distance from the wheel's plane, made f32
        // (`cvtpd2ps`) before its size is compared.
        let lateral = (d[0] * axle[0] + d[1] * axle[1] + d[2] * axle[2]) as f32;
        if !(plane > lateral.abs()) {
            continue;
        }
        let [mut nx, mut ny, mut nz] = first.normal;
        let mut h = -((d[0] * f64::from(nx) + f64::from(ny) * d[1] + f64::from(nz) * d[2]) as f32);
        // The later points of the same thing: merged when within the
        // plane (compared in f64 here, 0x1402B9308), their normals summed
        // in f32 (0x1402B9310..0x1402B9326); taken out of the list either
        // way.
        let mut j = i;
        while j < list.len() {
            if list[j].other.map(|x| x.object) == Some(o.object) {
                let e = sub(list[j].at, c);
                if f64::from(plane) > (axle[1] * e[1] + e[0] * axle[0] + axle[2] * e[2]).abs() {
                    let n = list[j].normal;
                    nx += n[0];
                    ny += n[1];
                    nz += n[2];
                    h = h.min(-((f64::from(n[0]) * e[0] + e[1] * f64::from(n[1]) + e[2] * f64::from(n[2])) as f32));
                }
                list.remove(j);
            } else {
                j += 1;
            }
        }
        if !(p.wheel_radius > h) {
            continue;
        }
        let size = (nx * nx + ny * ny + nz * nz).sqrt();
        let n = if size <= 0.0 { [1.0, 0.0, 0.0] } else { [nx / size, ny / size, nz / size] };
        // P = C - h n, the product in f32 (0x1402B9417).
        let at = [0, 1, 2].map(|k| c[k] - f64::from(h * n[k]));
        let place = match holds.iter().position(|r| r.object == o.object) {
            Some(place) => place,
            None => {
                holds.push(Hold { object: o.object, anchor: [0.0; 3] });
                touched.push(false);
                holds.len() - 1
            }
        };
        touched[place] = true;
        // P in the body's frame, kept as f32 (`record+44`), and the body's
        // point it stands for again in the world.
        let pb = sub(at, body.origin);
        let a = &body.axes;
        let local = [0, 1, 2].map(|k| (pb[0] * a[k][0] + a[k][1] * pb[1] + a[k][2] * pb[2]) as f32).map(f64::from);
        let on_body = [0, 1, 2].map(|k| local[1] * a[1][k] + local[0] * a[0][k] + local[2] * a[2][k] + body.origin[k]);
        // The slip: the ground's surface against the tyre's, in f32, at
        // most 5 m/s, along the ground (square to the first point's
        // normal).
        let r = sub(at, c).map(|x| x as f32);
        let tyre = [(r[2] * w[1] - r[1] * w[2]) + v[0], (r[0] * w[2] - r[2] * w[0]) + v[1], (r[1] * w[0] - r[0] * w[1]) + v[2]];
        let ro = sub(at, o.centre).map(|x| x as f32);
        let (ov, ow) = (o.velocity, o.spin);
        let mut slip = [
            ((ro[2] * ow[1] - ro[1] * ow[2]) + ov[0]) - tyre[0],
            ((ro[0] * ow[2] - ro[2] * ow[0]) + ov[1]) - tyre[1],
            ((ro[1] * ow[0] - ro[0] * ow[1]) + ov[2]) - tyre[2],
        ];
        let size = (slip[0] * slip[0] + slip[1] * slip[1] + slip[2] * slip[2]).sqrt();
        if size > SLIP_MOST {
            slip = slip.map(|v| v * (SLIP_MOST / size));
        }
        let along = slip[0] * first.normal[0] + slip[1] * first.normal[1] + slip[2] * first.normal[2];
        let st = [0, 1, 2].map(|k| slip[k] - first.normal[k] * along);
        // The braked tyre's hold: a point fixed in what it touches (a new
        // record's is that thing's origin, its anchor being zeroed).
        let (mut anchor, mut e) = if brake {
            let anchor = o.frame.to_world(holds[place].anchor.map(f64::from));
            (anchor, [0, 1, 2].map(|k| (anchor[k] - on_body[k]) as f32))
        } else {
            (at, [0.0; 3])
        };
        let size = (e[1] * e[1] + e[0] * e[0] + e[2] * e[2]).sqrt();
        if size > DRAG_MOST {
            let k = DRAG_MOST / size;
            e = e.map(|v| v * k);
            anchor = [0, 1, 2].map(|k| f64::from(e[k]) + at[k]);
        }
        holds[place].anchor = o.frame.to_local(anchor);
        let force = [0, 1, 2].map(|k| ((st[k] * SLIP_GAIN + e[k] * SLIP_GAIN) * p.grip) * SLIP_SHARE);
        let bounded = |f: [f32; 3]| super::limited(f, SLIP_ACCELERATION_MOST, mass).map(f64::from);
        // On the ball at the first point, on the body at P: each given
        // from its body's centre as f32 (0x1402B9DAB, 0x1402B9E08).
        let ball_at = [0, 1, 2].map(|k| c[k] + f64::from(d[k] as f32));
        let body_at = [0, 1, 2].map(|k| body.origin[k] + f64::from(pb[k] as f32));
        pushes.push(SlipPush { on_ball: true, force: bounded(force), at: ball_at });
        pushes.push(SlipPush { on_ball: false, force: bounded(force.map(|v| v * SLIP_ON_BODY)), at: body_at });
    }
    // Records of things not touched in this tick are let go.
    let mut k = 0;
    holds.retain(|_| {
        k += 1;
        touched[k - 1]
    });
    pushes
}

/// Whether the wheel turns, or is told to.
pub fn is_moving(s: &State) -> bool {
    s.rotation_speed.abs() > 1e-3 || s.command.target.abs() > 1e-3
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{Catalog, Wheel};

    #[test]
    fn a_wheel_rolls_free_brakes_and_is_driven_by_its_island() {
        let mut catalog = Catalog::empty();
        let mut kind = ComponentDefinition { class: CLASS_WHEEL, mass: 5.0, ..Default::default() };
        kind.drive.constraint_axis = 1;
        kind.wheel = Some(Wheel { radius: 0.58, width: 0.58, centre: [0.0, 0.45, 0.0] });
        catalog.insert("wheel_small", kind.clone());
        let plan = crate::blueprint::Blueprint::parse(
            "<vehicle><bodies><body><components><c d=\"wheel_small\"><o r=\"1,0,0,0,0,1,0,-1,0\"><vp x=\"4\" y=\"1\"/></o></c></components></body></bodies></vehicle>",
        )
        .unwrap();
        let p = Params::of(&kind, &plan.bodies[0].components[0], 1.0).unwrap();
        // Turned so that its y lies along the grid's z: the axle is z,
        // the hub 0.45 m out along it.
        assert!((p.radius - 0.377).abs() < 1e-3 && p.friction == 4.0, "{p:?}");
        assert_eq!(p.axes[2], [0.0, 0.0, 1.0]);
        assert!((p.hub[0] - 1.0).abs() < 1e-6 && (p.hub[2] - 0.45).abs() < 1e-6, "{:?}", p.hub);

        // Free: it is told to keep the speed it has, with nothing.
        let (mut s, mut slot) = (State::default(), Slot::default());
        s.reading = 0.1;
        let c = tick(&p, &mut s, false, 0.0, false, &mut slot);
        assert!((s.rotation_speed - 6.0).abs() < 1e-4 && c.strength == 0.0, "{s:?}");
        // Braked: held at nothing, as strongly as the brake goes.
        let c = tick(&p, &mut s, true, 0.0, false, &mut slot);
        assert_eq!((c.target, c.strength, s.is_on), (0.0, BRAKE_IMPULSE, true));
        // Half braked by the variable brake.
        s.reading = 0.2;
        let c = tick(&p, &mut s, false, 0.5, false, &mut slot);
        assert!((s.rotation_speed - 3.0).abs() < 1e-3 && (c.strength - 5000.0).abs() < 1e-3, "{c:?}");
        // On an island: the island's speed, with its mass behind it.
        let mut slot = Slot { island: 0, flow: 2.0, effective: 3.0, ..Slot::default() };
        let c = tick(&p, &mut s, false, 0.0, false, &mut slot);
        assert_eq!((c.target, c.strength, slot.mass), (2.0, 3000.0, 0.25));
        // Steering: the input turned to -1..1.
        steer(&p, &mut s, 4.0, false);
        assert_eq!(s.steering_rotation, 1.0);
        let turned = p.steered_axes(&s);
        assert!((turned[2][2] - 1.0f32.cos()).abs() < 1e-5, "{turned:?}");
        // Damaged: the brake still works on the motor, but `is_on` - the
        // hold of step B - is cleared; the steering keeps what it has,
        // turned by the mirroring every tick (0x1402B89CF, 0x1402BA462).
        let c = tick(&p, &mut s, true, 0.0, true, &mut Slot::default());
        assert_eq!((c.strength, s.is_on), (BRAKE_IMPULSE, false));
        steer(&p, &mut s, -0.5, true);
        assert_eq!(s.steering_rotation, 1.0);
        let mirrored = Params { steer: -1.0, ..p };
        steer(&mirrored, &mut s, -0.5, true);
        assert_eq!(s.steering_rotation, -1.0);
        steer(&mirrored, &mut s, -0.5, true);
        assert_eq!(s.steering_rotation, 1.0);
    }

    /// A wheel of 0.58 m on an axle along z.
    fn slip_wheel() -> Params {
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        Params {
            hub: [0.0; 3],
            axes: identity,
            steer_axis: [0.0, 1.0, 0.0],
            radius: 0.377,
            wheel_radius: 0.58,
            grip: 1.0,
            axle: [0.0, 0.0, 1.0],
            mass: 5.0,
            friction: 4.0,
            spin: 1.0,
            steer: 1.0,
            weight: 0.25,
        }
    }

    fn ground_at(object: u64, origin: [f64; 3]) -> Other {
        Other { object, frame: Frame64 { origin, axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] }, centre: origin, velocity: [0.0; 3], spin: [0.0; 3] }
    }

    fn point(at: [f64; 3], other: Option<Other>) -> Point {
        Point { at, normal: [0.0, 1.0, 0.0], other }
    }

    /// Step B's tyre model (`sub_1402B8940`, `read_wheels.md` 5.5): which
    /// points count, the slip spring, the hold of a braked tyre on the
    /// object touched, and the records kept.
    #[test]
    fn the_tyre_slips_and_holds_as_the_original() {
        let p = slip_wheel();
        let body = Frame64 { origin: [0.0, 1.0, 0.0], axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] };
        let axle = [0.0, 0.0, 1.0];
        let tile = ground_at(11, [100.0, 0.0, 0.0]);
        let rolling = Ball { centre: [0.0, 0.5, 0.0], velocity: [1.0, 0.0, 0.0], spin: [0.0; 3] };
        let mut holds = Vec::new();
        // A point 0.36 m aside of the wheel's plane (more than 0.6 R =
        // 0.348) does not count; one 0.3 m aside does.
        let aside = slip(&p, &mut holds, &[point([0.0, 0.12, 0.36], Some(tile))], &rolling, &body, axle, false, 1000.0);
        assert!(aside.is_empty() && holds.is_empty());
        let pushes = slip(&p, &mut holds, &[point([0.0, 0.12, 0.3], Some(tile))], &rolling, &body, axle, false, 1000.0);
        // The ball slides at 1 m/s over still ground: (100 st) grip 0.4 on
        // the ball where the ghost touched, five times it on the body at
        // P = C - h n (h = 0.38).
        assert_eq!(pushes.len(), 2);
        let (on_ball, on_body) = (pushes[0], pushes[1]);
        assert!(on_ball.on_ball && !on_body.on_ball);
        assert!((on_ball.force[0] + 40.0).abs() < 1e-4 && on_ball.force[1] == 0.0 && (on_body.force[0] + 200.0).abs() < 1e-3, "{pushes:?}");
        assert!((on_ball.at[2] - 0.3).abs() < 1e-6 && (on_body.at[1] - 0.12).abs() < 1e-6 && on_body.at[2] == 0.0, "{pushes:?}");
        // Its record: no brake, so the anchor is P, in the tile's frame, as
        // f32.
        assert_eq!(holds.len(), 1);
        assert!(holds[0].object == 11 && holds[0].anchor[0] == -100.0 && (holds[0].anchor[1] - 0.12).abs() < 1e-6, "{holds:?}");
        // Points of the wheel's own vehicle and things that are no rigid
        // body are passed; records not touched in a tick are let go.
        assert!(slip(&p, &mut holds, &[point([0.0, 0.12, 0.0], None)], &rolling, &body, axle, false, 1000.0).is_empty());
        assert!(holds.is_empty());
        // One deeper than R neither pushes nor is kept.
        assert!(slip(&p, &mut holds, &[point([0.0, -0.1, 0.0], Some(tile))], &rolling, &body, axle, false, 1000.0).is_empty());
        assert!(holds.is_empty());

        // Two points of the same tile: their normals summed, the nearer
        // taken; a third aside of the plane still taken out of the list.
        let tilted = Point { at: [0.1, 0.13, -0.1], normal: [0.6, 0.8, 0.0], other: Some(tile) };
        let far_aside = point([0.0, 0.14, 0.5], Some(tile));
        let standing = Ball { velocity: [0.0; 3], ..rolling };
        let pushes = slip(&p, &mut holds, &[point([0.0, 0.12, 0.0], Some(tile)), tilted, far_aside], &standing, &body, axle, false, 1000.0);
        assert_eq!(pushes.len(), 2, "{pushes:?}");
        let s = (0.6f32 * 0.6 + 1.8 * 1.8).sqrt();
        let n = [0.6 / s, 1.8 / s];
        let h = (-((0.1 * 0.6 + (0.13 - 0.5) * 0.8) as f32)).min(0.38);
        let expect = [-f64::from(h * n[0]), 0.5 - f64::from(h * n[1])];
        assert!((pushes[1].at[0] - expect[0]).abs() < 1e-6 && (pushes[1].at[1] - expect[1]).abs() < 1e-6, "{pushes:?} {expect:?}");

        // Braked on a record made this tick: its anchor is zero, the
        // tile's origin 100 m off - the tyre is pulled toward it, a metre
        // at most: (100 e) grip 0.4 = 40 N along +x on the ball.
        let mut holds = Vec::new();
        let pushes = slip(&p, &mut holds, &[point([0.0, 0.12, 0.0], Some(tile))], &standing, &body, axle, true, 1000.0);
        assert!((pushes[0].force[0] - 40.0).abs() < 1e-3 && pushes[0].force[1].abs() < 1.0, "{pushes:?}");
        // The anchor goes with it: a metre from P toward the tile's origin.
        assert!((holds[0].anchor[0] + 99.0).abs() < 1e-3, "{holds:?}");
        // Braked again where it is: the same metre pulls.
        let pushes = slip(&p, &mut holds, &[point([0.0, 0.12, 0.0], Some(tile))], &standing, &body, axle, true, 1000.0);
        assert!((pushes[0].force[0] - 40.0).abs() < 1e-3, "{pushes:?}");
        // Onto the next tile: a record of its own, its anchor zero there.
        let next = ground_at(12, [-50.0, 0.0, 0.0]);
        let pushes = slip(&p, &mut holds, &[point([0.0, 0.12, 0.0], Some(next))], &standing, &body, axle, true, 1000.0);
        assert!((pushes[0].force[0] + 40.0).abs() < 1e-3 && holds.len() == 1 && holds[0].object == 12, "{pushes:?} {holds:?}");
        // A light vehicle: each force at most 100 m/s2 times its mass.
        let pushes = slip(&p, &mut holds, &[point([0.0, 0.12, 0.0], Some(next))], &rolling, &body, axle, false, 0.1);
        assert!(pushes.iter().all(|f| (f.force[0] * f.force[0] + f.force[1] * f.force[1] + f.force[2] * f.force[2]).sqrt() <= 10.0 + 1e-4), "{pushes:?}");
    }
}
