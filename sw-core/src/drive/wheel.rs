//! The ray-cast wheel (class 41: `wheel_advanced_*` and the tank wheels).
//!
//! Such a wheel is no body that rolls (`drive_chain.md`, 4). Every tick it
//! looks down from its hub with a ray (tick `sub_1402BD050`, step B) and,
//! where the ray meets ground within reach, pushes on the vehicle's body:
//!
//! * a **tyre** spring where the ground is nearer than the tyre is thick,
//!   and for wheels that have one a **suspension** spring with a damper.
//!   Both are accelerations times the mass of the vehicle, each at most
//!   7.5 m/s2: a wheel carries the same share of any vehicle;
//! * **traction**: a force against the slip between the tyre's surface -
//!   which moves with the body, plus the wheel's own turning - and the
//!   ground. It grows with the slip up to 5 m/s, knows no load and no
//!   coefficient of friction, and is at most 4 m/s2 times the mass.
//!
//! The drive is kinematic. The wheel has a speed of its own, in turns a
//! second; the ground drags that toward rolling without slip, the wheel
//! proposes it to its torque island and takes the island's answer. A
//! motor on the island so turns the wheel, the turning wheel slips, and
//! the slip is the force that moves the vehicle. No torque is ever
//! applied.
//!
//! What is left out of the original here: the ball inside each wheel is a
//! fixed one ([`crate::space::Wheels::Cores`]) where the original moves
//! it with the suspension, and what a wheel shows of itself (how far tyre
//! and spring are pressed in, sound, dust) is not worked out.

use std::f32::consts::PI;

use super::attributes::{Attributes, FLAG_NO_SUSPENSION};
use super::torque::Slot;
use super::{add, cross, dot, length, limited, scale, sub, turned, unit, BodyFrame, Mount, Push, V3};
use crate::space::Wake;

/// What one step of `wheel_size` adds to the radius (0x1409AD450).
const SIZE_STEP: f32 = 0.125;
/// How hard the tyre's spring damps: times the way the ground came nearer
/// in the tick (0x1409ADCE0).
const TYRE_DAMPING: f32 = 4.0;
/// Springs are worked out per tick and pushed per second (0x1409ADF78).
const PER_SECOND: f32 = 60.0;
/// The most a spring accelerates the vehicle, in m/s2 (0x1409ADDF4).
const SPRING_MOST: f32 = 7.5;
/// The most slip that counts, in m/s (0x1409ADD38).
const SLIP_MOST: f32 = 5.0;
/// Traction, in newtons: `grip * 50 / r` times ... (0x1409ADF68)
const TRACTION: f32 = 50.0;
/// ... 100 for each m/s of slip (0x1409ADFA4) and 2000 for each metre the
/// braked tyre was dragged from where it held (0x1409AE06C).
const PER_SLIP: f32 = 100.0;
const PER_DRAG: f32 = 2000.0;
/// The most traction accelerates the vehicle, in m/s2.
const TRACTION_MOST: f32 = 4.0;
/// A wheel with suspension weighs this share of its definition's mass in
/// its torque island (0x1409AD67C).
const SPRUNG_WEIGHT: f32 = 0.7;
/// Whether a body is upright enough for the second, plumb ray: how much
/// of the body's "down" points down in the world.
const UPRIGHT: f32 = 0.7;

/// UNVERIFIED against the game (`drive_chain.md`, 9.1). Which way a wheel
/// that turns forward moves its tyre's surface over the ground: along
/// `axle x up` when 1, so that the vehicle is pushed along `up x axle`.
/// With the tractor's wheels (axle along the body's -x) a positive speed
/// of the island then drives toward the body's +z, where its front wheels
/// are. -1 turns every wheel's drive round.
pub const RIM_DIRECTION: f32 = 1.0;

/// UNVERIFIED against the game. Which way a positive steering angle turns
/// the axle about the wheel's steering axis (the image of the
/// definition's z): the right-handed way when 1. With the tractor's
/// wheels (steering axis along the body's -y) a positive angle then turns
/// the wheel's drive toward the body's -x.
pub const STEER_DIRECTION: f32 = 1.0;

/// UNVERIFIED (`drive_chain.md`, 9.4; `sub_1402380A0` was not read).
/// Whether a mirrored wheel's hub (`constraint_pos_parent`) is mirrored
/// with it. Without, both of the tractor's front wheels would have their
/// hub on the same side.
pub const HUB_FOLLOWS_MIRROR: bool = true;

/// Whether a wheel turns against its island (`comp+1120`, set by
/// `sub_1402BB9F0`): from the mirror bits, by which axis the axle is.
/// Read from the code; not seen in the running game.
pub fn spin_reversed(mount: &Mount, constraint_axis: u32) -> bool {
    let (mx, my, mz) = (mount.mirrored(0), mount.mirrored(1), mount.mirrored(2));
    match constraint_axis {
        0 => my ^ mz,
        1 => mx ^ mz,
        _ => mx ^ my,
    }
}

/// Whether a wheel negates its steering input (`comp+1121`): a wheel
/// mirrored in x or y, not both. The game's tractor makes up for it with
/// an inverting gate in front of the wheel that is not mirrored.
pub fn steer_reversed(mount: &Mount) -> bool {
    mount.mirrored(0) ^ mount.mirrored(1)
}

/// Whether a `wheel_type` is a tank wheel, which grips and loses speed by
/// its own rule: types 1 to 4 and 8 (`sub_1402C29E0`, 0x1402C2A0E; the
/// decay at 0x1402BFAD2). The game's tank wheels are these five types; 5
/// to 7 (coasters' meshes, a definition's own) grip by their tyre.
pub fn is_tank(wheel_type: u32) -> bool {
    (1..=4).contains(&wheel_type) || wheel_type == 8
}

/// What the builder of a vehicle set on a wheel: attributes of the
/// component in the vehicle's document (`comp+1768..`), with the values
/// they have when left out.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelSettings {
    pub grip_factor: f32,
    pub stiffness_factor: f32,
    pub damping_factor: f32,
    pub wheel_size: f32,
    pub tyre_pressure: f32,
    pub double_wheel: bool,
    pub tire_type: u32,
}

impl Default for WheelSettings {
    fn default() -> WheelSettings {
        WheelSettings {
            grip_factor: 1.0,
            stiffness_factor: 0.4,
            damping_factor: 0.11,
            wheel_size: 1.0,
            tyre_pressure: 1.0,
            double_wheel: false,
            tire_type: 1,
        }
    }
}

/// A wheel as built: everything about it that does not change while it
/// runs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelParams {
    /// In metres: `(wheel_radius - 0.125) + 0.125 * wheel_size`.
    pub radius: f32,
    /// The hub from the body's centre of mass, in the body's frame; of a
    /// double wheel, between the two.
    pub hub: V3,
    /// The same without the shift of a double wheel: where the wheel is
    /// shown.
    pub seat: V3,
    /// The axle when the wheel is not steered, and what it is steered
    /// about, in the body's frame.
    pub axle: V3,
    pub steer_axis: V3,
    /// The component's `constraint_axis` turned into the body
    /// (`Mr e_k`, `sub_1402BD050` step 4): what the plumb ray is made
    /// square to. The same as [`WheelParams::axle`] for `constraint_axis`
    /// 1, as the game's wheels have it.
    pub plumb_axle: V3,
    /// The axle lies across the body's "up" (`comp+1122`); a wheel that
    /// was put in otherwise does nothing but turn with its island.
    pub enabled: bool,
    pub spin_reversed: bool,
    pub steer_reversed: bool,
    pub suspension: bool,
    /// From the hub down: where the tyre zone and the spring's reach end
    /// (`z0 + zt`, `z0 + zs`).
    pub tyre_zone: f32,
    pub reach: f32,
    /// What is left of the spring's reach when no ground is met (`zs`).
    pub slack: f32,
    /// The suspension's spring and damper; 0 without suspension.
    pub stiffness: f32,
    pub damping: f32,
    pub tyre_pressure: f32,
    /// `sub_1402C29E0` times `grip_factor`.
    pub grip: f32,
    /// What is left of the wheel's speed after a tick.
    pub decay: f32,
    /// The same two once the wheel is part of a track ([`WheelState::tracked`],
    /// `comp+2060`): a tank wheel then grips fully and keeps 0.975 of its
    /// speed (`sub_1402C29E0`, 0x1402BFAD4); any other wheel as above.
    pub tracked_grip: f32,
    pub tracked_decay: f32,
    /// The wheel's weight in its torque island.
    pub weight: f32,
    /// How the wheel's shape is turned in the body when it is neither
    /// steered nor has turned: what x, y and z of it become (`Rc`).
    pub rest: [f32; 9],
    /// The component's own turn in the body (`Mr`, `sub_1400CD940`): what
    /// x, y and z of the definition become.
    pub turn: [f32; 9],
    /// [`RIM_DIRECTION`] and [`STEER_DIRECTION`], as this wheel has them.
    pub rim: f32,
    pub steer: f32,
}

impl WheelParams {
    /// `mass`, `flags` and `drive` are the definition's; `mount` is where
    /// the vehicle has the wheel.
    pub fn new(mass: f32, flags: u64, drive: &Attributes, settings: &WheelSettings, mount: &Mount) -> WheelParams {
        // The settings come out of a document a player made: one that is
        // no number is taken as left out.
        let plain = WheelSettings::default();
        let number = |stated: f32, default: f32| if stated.is_finite() { stated } else { default };
        let settings = &WheelSettings {
            grip_factor: number(settings.grip_factor, plain.grip_factor),
            stiffness_factor: number(settings.stiffness_factor, plain.stiffness_factor),
            damping_factor: number(settings.damping_factor, plain.damping_factor),
            wheel_size: number(settings.wheel_size, plain.wheel_size),
            tyre_pressure: number(settings.tyre_pressure, plain.tyre_pressure),
            ..*settings
        };
        let r = (drive.wheel_radius - SIZE_STEP) + SIZE_STEP * settings.wheel_size;
        let suspension = flags & FLAG_NO_SUSPENSION == 0;
        // The zones below the hub (4.3): where the tyre ends, how far the
        // spring reaches beyond, how thick the tyre is.
        let (z0, zs, zt) = if suspension { (0.5 * r, r, 0.2 * r) } else { (0.8 * r, 0.3 * r, 0.2 * r) };
        let signs = if HUB_FOLLOWS_MIRROR { mount.signs() } else { [1.0; 3] };
        let seat_local = [0, 1, 2].map(|i| drive.constraint_pos_parent[i] * signs[i]);
        let aside = if settings.double_wheel { 0.65 * r * if mount.mirrored(1) { -1.0 } else { 1.0 } } else { 0.0 };
        let tank = is_tank(drive.wheel_type);
        // A tank wheel outside a track (`comp+2060` clear: one the hull of
        // its group leaves out, or before the track's first tick, see
        // [`tracks`]) grips by half and loses most of its speed each tick.
        // The grip by tyre (`sub_1402C29E0`): 1 -> 0.1875, 2 -> 0.125, any
        // other -> 0.25; the decay (0x1402BFAD4): 0 -> 0.99, 1 -> 0.995,
        // any other -> 1.
        let (kind, decay) = match (tank, settings.tire_type) {
            (true, _) => (0.5, 0.7),
            (false, tyre) => (
                match tyre {
                    1 => 0.1875,
                    2 => 0.125,
                    _ => 0.25,
                },
                match tyre {
                    0 => 0.99,
                    1 => 0.995,
                    _ => 1.0,
                },
            ),
        };
        // In a track (`comp+2060` set): full grip, 0.975 kept.
        let (tracked_kind, tracked_decay) = if tank { (1.0, 0.975) } else { (kind, decay) };
        let doubled = if settings.double_wheel { 1.75 } else { 1.0 };
        let m = &mount.rotation;
        // Mirrored along the axle, the shape is shown turned half round
        // about the next axis (`sub_1402BC300`: pi about (0, 0, 1) for an
        // axle along y). The tractor's recording has its right wheels so
        // in their first event, to the third decimal.
        let axis = drive.constraint_axis.min(2) as usize;
        let rest = if mount.mirrored(axis) { half_turned(m, axis) } else { *m };
        WheelParams {
            radius: r,
            hub: add(mount.position, mount.turn(add(seat_local, [0.0, aside, 0.0]))),
            seat: add(mount.position, mount.turn(seat_local)),
            axle: unit(mount.turn([0.0, 1.0, 0.0])),
            steer_axis: unit(mount.turn([0.0, 0.0, 1.0])),
            plumb_axle: unit(mount.turn([0, 1, 2].map(|i| if i == axis { 1.0 } else { 0.0 }))),
            // A wheel of no size - the document can make one - has nothing
            // to stand or roll on.
            enabled: m[4] == 0.0 && r > 0.0,
            spin_reversed: spin_reversed(mount, drive.constraint_axis),
            steer_reversed: steer_reversed(mount),
            suspension,
            tyre_zone: z0 + zt,
            reach: z0 + zs,
            slack: zs,
            stiffness: if suspension { 0.45 * settings.stiffness_factor + 0.05 } else { 0.0 },
            damping: if suspension { 4.5 * settings.damping_factor + 0.5 } else { 0.0 },
            tyre_pressure: settings.tyre_pressure,
            grip: doubled * kind * settings.grip_factor,
            decay,
            tracked_grip: doubled * tracked_kind * settings.grip_factor,
            tracked_decay,
            weight: mass * if suspension { SPRUNG_WEIGHT } else { 1.0 },
            rest,
            turn: *m,
            rim: RIM_DIRECTION,
            steer: STEER_DIRECTION,
        }
    }

    /// What message 18 tells of the wheel: where it is from the body's
    /// centre of mass - the hub, less how far the suspension hangs out -
    /// and how it is turned, both in the body's frame: the original sends
    /// the pose of the wheel's ball (`sub_1402BC300`), which hangs on a
    /// hinge along the steered axle and so is turned by the steering, and
    /// about the axle as far as [`WheelState::ball_turn`] says.
    pub fn pose(&self, state: &WheelState) -> (V3, [f32; 9]) {
        let steered = state.steering_rotation * self.steer;
        let mut turn = self.rest;
        for column in turn.chunks_exact_mut(3) {
            let image = turned(turned([column[0], column[1], column[2]], self.axle, state.ball_turn), self.steer_axis, steered);
            column.copy_from_slice(&image);
        }
        (sub(self.seat, [0.0, state.suspension_offset, 0.0]), turn)
    }
}

/// `Rc` of a wheel mirrored along its axle (`sub_1402BC300`, 0x1402BC4D0 ..
/// 0x1402BC5A0): the component's turn `m` times a turn by the float
/// 3.1415927 about the next axis (`constraint_axis` 0 -> y, 1 -> z,
/// 2 -> x), made by `sub_1400CA0B0` and multiplied by `sub_1400CA430`, all
/// in `f32` and in their order. `sinf(3.1415927)` is -8.74e-8, not 0: the
/// ball starts that far off the exact half turn, so its axle is not quite
/// opposite its hinge's. The hinge's two angular rows push an opposite
/// axle away (Bullet's `u = a1 x a2` correction is unstable there), and
/// the ball turns over onto its hinge within a few tenths of a second -
/// the same way every time, from this one offset: the recordings' mirrored
/// wheels all end turned about 80 degrees about their axle from the
/// unmirrored ones' rest, at (0.70, -0.70, 0.08, 0.08) for the tractor's
/// (`preset_tractor_drop2*`, `drive2`, `drive3`).
fn half_turned(m: &[f32; 9], axis: usize) -> [f32; 9] {
    let [x, y, z] = match axis {
        0 => [0.0f32, 1.0, 0.0],
        1 => [0.0, 0.0, 1.0],
        _ => [1.0, 0.0, 0.0],
    };
    let angle = 3.141_592_7_f32;
    let (c, s) = (angle.cos(), angle.sin());
    let (ys, xs) = (y * s, x * s);
    let tx = x * (1.0 - c);
    let ty = y * (1.0 - c);
    let tz = z * (1.0 - c);
    let r = [
        tx * x + c,
        tx * y + z * s,
        tx * z - ys,
        ty * x - z * s,
        ty * y + c,
        ty * z + xs,
        tz * x + ys,
        tz * y - xs,
        tz * z + c,
    ];
    let mut out = [0.0f32; 9];
    for j in 0..3 {
        for i in 0..3 {
            out[3 * j + i] = (r[3 * j + 1] * m[3 + i] + r[3 * j] * m[i]) + r[3 * j + 2] * m[6 + i];
        }
    }
    out
}

/// The ball of a ray-cast wheel (1.1, `sub_1402BC300`): a sphere of
/// `0.65 r` and `20 r` kg (0x1409AD660, 0x1409ADEF4), friction 0.001
/// (0x1409AD2A8), damping 0 and 0.3 (0x1409AD524), the world's gravity, not
/// in the mass-ratio rule; on the host in group 0x220 with mask -1. Its
/// middle is put at the hub without the double wheel's shift
/// ([`WheelParams::seat`]).
pub const BALL_SHARE: f32 = 0.65;
pub const BALL_MASS_PER_METRE: f32 = 20.0;
pub const BALL_FRICTION: f32 = 0.001;
pub const BALL_SPIN_DAMPING: f32 = 0.3;

impl WheelParams {
    /// The ball's radius and mass.
    pub fn ball(&self) -> (f32, f32) {
        (BALL_SHARE * self.radius, BALL_MASS_PER_METRE * self.radius)
    }

    /// The frames of the ball's hinge as made (1.1), each as its X, Y and
    /// Z (the hinge turns about Z): on the body `FA = Mr Q` in the body's
    /// directions, on the ball `FB = Q` in the ball's own frame, which is
    /// the body's turned by `Rc`. `Q` is the float turn the original makes
    /// (`sub_1402BC300`, 0x1402BC8C6..: columns (1, 0, 0), (0, c, s),
    /// (0, -s, c) with `c = cosf(1.5707964)` = -4.37e-8, `s` = 1), so the
    /// hinge turns about the component's -y, short of it by `c`; `FA` is
    /// multiplied as `sub_1400CA430` does, in floats. A wheel mirrored along
    /// its axle so has its ball's axle all but opposite its hinge's: off by
    /// `c` and by what `Rc` leaves of its half turn ([`half_turned`]), the
    /// same amount about two axes - the way the recorded balls turn over
    /// (1.4).
    pub fn ball_axes(&self) -> [[V3; 3]; 2] {
        let (c, s) = (1.570_796_4_f32.cos(), 1.570_796_4_f32.sin());
        let q = [1.0f32, 0.0, 0.0, 0.0, c, s, 0.0, -s, c];
        let m = &self.turn;
        let mut fa = [[0.0f32; 3]; 3];
        for (j, column) in fa.iter_mut().enumerate() {
            for (i, v) in column.iter_mut().enumerate() {
                *v = (q[3 * j + 1] * m[3 + i] + q[3 * j] * m[i]) + q[3 * j + 2] * m[6 + i];
            }
        }
        [fa, [[q[0], q[1], q[2]], [q[3], q[4], q[5]], [q[6], q[7], q[8]]]]
    }

    /// Where the ball is put every tick, from the origin of the vehicle's
    /// grid, and the hinge's frame on the body turned by the steering
    /// (1.3, 0x1402BF269 .. 0x1402BF72E): the hub less the suspension's
    /// offset along the body's y, and `S FA`.
    pub fn ball_place(&self, state: &WheelState) -> (V3, [V3; 3]) {
        let at = sub(self.seat, [0.0, state.suspension_offset, 0.0]);
        let angle = state.steering_rotation * self.steer;
        let fa = self.ball_axes()[0].map(|v| turned(v, self.steer_axis, angle));
        (at, fa)
    }
}

/// What comes into a wheel from the vehicle's logic.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WheelInput {
    /// `input_bool`, "Brake".
    pub brake: bool,
    /// `input_float`, "Variable Brake", 0 to 1.
    pub variable_brake: f32,
    /// `input_float_2`, "Steering": an angle in radians, -1 to 1.
    pub steering: f32,
    pub damaged: bool,
}

/// A wheel as it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelState {
    /// `is_on`: the brake's on/off input, as last seen.
    pub is_on: bool,
    /// `prev_rotation`: how far the wheel has turned, in radians, -pi to
    /// pi.
    pub prev_rotation: f32,
    /// `rotation_speed`, in turns a second.
    pub rotation_speed: f32,
    /// `steering_rotation`, in radians.
    pub steering_rotation: f32,
    /// How far below the hub the ground was a tick ago (`comp+1816`).
    pub hit_distance: f32,
    /// How far the wheel's middle hangs below the hub (`comp+1848`).
    pub suspension_offset: f32,
    /// How far the wheel's ball has turned about its axle against the
    /// body, in radians, -pi to pi. The ball hangs on a hinge with no
    /// motor (`sub_1400F71D0`) and nothing turns it, so it keeps its turn
    /// in the world while the body turns about the axle: the tractor's
    /// wheels in the recording keep their x axis in the world to 0.07
    /// while it drives 1.5 m, and turn against the body as it pitches.
    /// Each tick the original moves the ball to the hub and keeps its own
    /// turn (`sub_1402BD050`, 0x1402BF6B9: the ball's transform is read
    /// back and only its place replaced), and rewrites the hinge's frame
    /// with the steering (`sub_1400F96C0`). UNVERIFIED: the ball is a body
    /// that meets other things (filter 0x220 against all), so the ground
    /// can roll it; that is left out here. In the tractor's recording it
    /// drifts up to 65 degrees while the tractor stands and not at all
    /// while it drives.
    pub ball_turn: f32,
    /// It is one of the wheels of a track (`comp+2060`): set by the
    /// track's first tick (`sub_1403AF2B0`) and never cleared; until then a
    /// tank wheel grips by half and keeps 0.7 of its speed.
    pub tracked: bool,
    /// Where the braked tyre holds on to the ground, in the frame of what
    /// it holds on to (`comp+1960`), and on which ground (`comp+2008`).
    anchor: [f64; 3],
    anchor_ground: u32,
    anchored: bool,
}

impl WheelState {
    /// A wheel in the air, standing still.
    pub fn new(p: &WheelParams) -> WheelState {
        WheelState {
            is_on: false,
            prev_rotation: 0.0,
            rotation_speed: 0.0,
            steering_rotation: 0.0,
            hit_distance: p.slack,
            suspension_offset: if p.suspension { p.reach - p.radius } else { 0.0 },
            ball_turn: 0.0,
            tracked: false,
            anchor: [0.0; 3],
            anchor_ground: 0,
            anchored: false,
        }
    }
}

/// The rays a wheel looks for ground with, from its hub.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rays {
    /// The hub, in the world.
    pub from: [f64; 3],
    /// How far each ray goes.
    pub length: f32,
    /// Along the body's "down".
    pub down: V3,
    /// For a body that is about upright: the world's "down", as far as
    /// the plane of the wheel allows.
    pub plumb: Option<V3>,
}

/// What a wheel's ray met.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Contact {
    /// Metres from the hub along the ray.
    pub distance: f32,
    /// The ray that met it.
    pub direction: V3,
    /// How fast what was met moves there; nothing for the ground.
    pub velocity: V3,
    /// What it weighs; 0 for the ground and what else cannot be moved.
    pub mass: f32,
    /// Which thing it is - any number that tells one from another: the
    /// brake's hold is lost when the wheel comes onto another.
    pub ground: u32,
    /// Where it is and how it is turned (its centre of mass and its turn as
    /// x, y, z, w), for a thing that moves; nothing for the ground. The
    /// braked tyre holds on to a point fixed in it (`comp+1960`).
    pub place: Option<([f64; 3], [f64; 4])>,
}

/// Where a wheel looks for ground this tick; `None` for one that was put
/// in with its axle not across the body's "up". The original takes the
/// nearest thing either ray meets that is not the ball of a class-41
/// wheel (`sub_1400F4BF0`), the vehicle's own body included.
pub fn rays(p: &WheelParams, body: &BodyFrame) -> Option<Rays> {
    if !p.enabled {
        return None;
    }
    let down = scale(body.axes[1], -1.0);
    // Step 8: `n = normalize(A0 x (0, -1, 0))`, (1, 0, 0) when that is
    // nothing; `d2 = n x A0`, A0 the unsteered axle of `constraint_axis`.
    let plumb = (-down[1] > UPRIGHT).then(|| {
        let axle = body.turn(p.plumb_axle);
        let across = cross(axle, [0.0, -1.0, 0.0]);
        let n = if length(across) > 0.0 { unit(across) } else { [1.0, 0.0, 0.0] };
        cross(n, axle)
    });
    Some(Rays { from: body.point(body.turn(p.hub)), length: p.reach, down, plumb })
}

/// Of what the two rays met, the one that counts: the plumb ray's when it
/// is nearer, or the only one.
pub fn nearer(down: Option<Contact>, plumb: Option<Contact>) -> Option<Contact> {
    match (down, plumb) {
        (Some(a), Some(b)) => Some(if b.distance < a.distance { b } else { a }),
        (a, b) => b.or(a),
    }
}

/// What a wheel pushes with in a tick: on its vehicle's body the tyre's
/// spring, the suspension and the traction, and the same three, the other
/// way, on what it stands on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Forces {
    body: [Push; 3],
    ground: [Push; 3],
    count: usize,
}

impl Forces {
    fn none() -> Forces {
        let nothing = Push { force: [0.0; 3], at: [0.0; 3], wake: Wake::Never };
        Forces { body: [nothing; 3], ground: [nothing; 3], count: 0 }
    }

    fn add(&mut self, body: Push, ground: Push) {
        self.body[self.count] = body;
        self.ground[self.count] = ground;
        self.count += 1;
    }

    /// On the vehicle's body.
    pub fn on_body(&self) -> &[Push] {
        &self.body[..self.count]
    }

    /// On what the wheel stands on, when that is a thing that can be
    /// moved ([`Contact::mass`] is not 0); as many as on the body.
    pub fn on_ground(&self) -> &[Push] {
        &self.ground[..self.count]
    }
}

/// One tick of a wheel (`sub_1402BD050`, step B). `contact` is what its
/// rays met ([`rays`], [`nearer`]), `slot` its torque slot
/// (`input_torque`).
pub fn tick(p: &WheelParams, state: &mut WheelState, input: &WheelInput, body: &BodyFrame, contact: Option<&Contact>, slot: &mut Slot) -> Forces {
    let mut forces = Forces::none();
    let (grip, decay) = if state.tracked { (p.tracked_grip, p.tracked_decay) } else { (p.grip, p.decay) };
    let brake = match (input.damaged, input.brake) {
        (true, _) => 0.0,
        (false, true) => 1.0,
        // Bounded as the original bounds them (`fminf(fmaxf(x, low), high)`,
        // 0x1402bd11e and 0x1402bd26f): an input that is no number - a
        // script's 0/0 - brakes nothing and steers to -1.
        (false, false) => super::bounded(input.variable_brake, 0.0, 1.0),
    };
    state.is_on = input.brake && !input.damaged;
    // The steering input is the angle, in radians: no rate, no scale.
    let steering = if input.damaged { state.steering_rotation } else { input.steering };
    state.steering_rotation = super::bounded(if p.steer_reversed { -steering } else { steering }, -1.0, 1.0);

    if p.enabled {
        match contact {
            Some(c) => {
                let (r, m, dist, d) = (p.radius, body.mass, c.distance, c.direction);
                let hub = body.turn(p.hub);
                let at = add(hub, scale(d, dist));
                let (hub_world, at_world) = (body.point(hub), body.point(at));
                if m > 0.0 {
                    let closing = state.hit_distance - dist;
                    // The tyre, or what stops the wheel when the spring
                    // is pressed home.
                    if dist < p.tyre_zone {
                        let a = (closing * TYRE_DAMPING + (p.tyre_zone - dist).max(0.0)) * PER_SECOND * p.tyre_pressure;
                        forces.add(
                            Push { force: limited(scale(d, -a * m), SPRING_MOST, m), at: at_world, wake: Wake::OnChange },
                            ground_push(scale(d, a * c.mass), SPRING_MOST, m, at_world),
                        );
                    }
                    // The suspension: spring and damper.
                    if dist < p.reach && p.suspension {
                        let a = (closing * p.damping + (p.reach - dist).max(0.0) * p.stiffness) * PER_SECOND * p.tyre_pressure;
                        forces.add(
                            Push { force: limited(scale(d, -a * m), SPRING_MOST, m), at: at_world, wake: Wake::OnChange },
                            ground_push(scale(d, a * c.mass), SPRING_MOST, m, at_world),
                        );
                    }
                }
                state.hit_distance = dist;
                state.suspension_offset = if p.suspension { dist - r } else { 0.0 };

                // Traction: against the slip between tyre and ground.
                let rim = 2.0 * PI * state.rotation_speed * r * p.rim;
                let axle = body.turn(turned(p.axle, p.steer_axis, state.steering_rotation * p.steer));
                let forward = cross(axle, [0.0, 1.0, 0.0]);
                let tyre = add(body.velocity_at(at), scale(forward, rim));
                let mut slip = sub(c.velocity, tyre);
                if length(slip) > SLIP_MOST {
                    slip = scale(slip, SLIP_MOST / length(slip));
                }
                // Along the ground only: the ray is the ground's normal.
                let mut along = sub(slip, scale(d, dot(slip, d)));
                if length(along) > 100.0 * r {
                    along = scale(unit(along), 100.0 * r);
                }
                let held = hold(p, state, c, at_world, brake);
                let force = scale(add(scale(held, PER_DRAG), scale(along, PER_SLIP)), grip * TRACTION / r);
                forces.add(
                    // On the body at the hub, not where the tyre touches.
                    Push { force: limited(force, TRACTION_MOST, m), at: hub_world, wake: Wake::OnChange },
                    ground_push(scale(force, -1.0), TRACTION_MOST, m, at_world),
                );
                // And the ground turns the wheel toward rolling on it.
                state.rotation_speed += p.rim * dot(along, forward) / (2.0 * PI * r) * (grip * 0.5);
            }
            None => {
                state.hit_distance = p.slack;
                state.suspension_offset = if p.suspension { p.reach - p.radius } else { 0.0 };
                state.anchored = false;
            }
        }
    }

    // Always: the wheel turns on, meets its island, and loses speed to
    // its brake and its tyre.
    let sign = if p.spin_reversed { -1.0 } else { 1.0 };
    // `sub_1402BD050`: two separately rounded half-turns, then only one
    // conditional wrap in each direction (even at very high wheel speed).
    let half = (state.rotation_speed / PER_SECOND) * PI;
    let mut turned_to = (half + half) + state.prev_rotation;
    if turned_to > PI {
        turned_to -= 2.0 * PI;
    }
    if turned_to < -PI {
        turned_to += 2.0 * PI;
    }
    state.prev_rotation = turned_to;
    let signed_flow = sign * slot.exchange(p.weight, sign * state.rotation_speed);
    state.rotation_speed = (1.0 - brake) * (decay * signed_flow);
    // The ball stays as it is in the world about its axle: against the
    // body it turns back by what the body turned about it.
    let axle = body.turn(turned(p.axle, p.steer_axis, state.steering_rotation * p.steer));
    let ball_to = state.ball_turn - dot(body.spin, axle) / PER_SECOND;
    if ball_to.is_finite() {
        state.ball_turn = PI - (PI - ball_to).rem_euclid(2.0 * PI);
    }
    forces
}

/// Where a class-41 wheel is in its body, as the original groups a body's
/// wheels into tracks (`sub_1403C08C0`, 0x1403C08C0..0x1403C0D2D): its voxel
/// (`comp+24..32`), the images of the definition's x, y and z (`comp+48..80`,
/// each negated by its mirror bit, `def+64` of the mirrored copy: 1, 2, 4) and
/// `wheel_type` (`def+3440`); only a wheel whose type is not 0 is grouped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrackPlace {
    pub voxel: [i32; 3],
    pub axes: [[i32; 3]; 3],
    pub wheel_type: u32,
}

impl TrackPlace {
    /// `rotation` as a vehicle writes it (the image of x, then y, then z).
    pub fn new(voxel: [i32; 3], rotation: [i32; 9], mirror: u8, wheel_type: u32) -> TrackPlace {
        let axis = |k: usize| {
            let sign = if mirror & (1 << k) != 0 { -1 } else { 1 };
            [rotation[3 * k] * sign, rotation[3 * k + 1] * sign, rotation[3 * k + 2] * sign]
        };
        TrackPlace { voxel, axes: [axis(0), axis(1), axis(2)], wheel_type }
    }

    /// Same type, turned the same way, and in the same plane across the
    /// axle (the image of y): one track's wheels (0x1403C0BB6..0x1403C0C8E).
    fn same_track(&self, other: &TrackPlace) -> bool {
        let across = |p: &TrackPlace| p.voxel[0] * p.axes[1][0] + p.voxel[1] * p.axes[1][1] + p.voxel[2] * p.axes[1][2];
        self.wheel_type == other.wheel_type && self.axes == other.axes && across(self) == across(other)
    }
}

/// The tracks of one body (`sub_1403C08C0`, the vehicle's build
/// `sub_1403CD6E0`): `places` are its class-41 wheels in the body's order,
/// those of type 0 left out by the caller; each track is the indices into
/// `places` of its wheels. The wheels are grouped as [`TrackPlace`] says,
/// each wheel of the list in turn the first of a group of those after it
/// not yet taken. In a group, each wheel's place from the first is taken
/// across the axle - `(x . d, z . d)` with the first wheel's turned axes,
/// in whole voxels - and the track is the convex hull of those points: from
/// the lowest (then leftmost), the others sorted by the cosine of their
/// direction from it, smallest first, by passes that swap neighbours until
/// none is swapped; then each kept unless the last two kept and it turn the
/// other way (`cross > 0`, in floats; in a line it is kept). A hull of one
/// point makes no track; a wheel inside the hull is in none.
pub fn tracks(places: &[TrackPlace]) -> Vec<Vec<u32>> {
    let mut left: Vec<u32> = (0..places.len() as u32).filter(|&i| places[i as usize].wheel_type != 0).collect();
    let mut groups: Vec<Vec<u32>> = Vec::new();
    let mut seed = 0;
    while seed < left.len() {
        let first = left[seed];
        let mut group = vec![first];
        let mut j = seed + 1;
        while j < left.len() {
            if places[left[j] as usize].same_track(&places[first as usize]) {
                group.push(left.remove(j));
            } else {
                j += 1;
            }
        }
        groups.push(group);
        seed += 1;
    }
    let mut out = Vec::new();
    for group in groups {
        let first = &places[group[0] as usize];
        let [x, _, z] = first.axes;
        let mut points: Vec<([i32; 2], u32)> = group
            .iter()
            .map(|&w| {
                let d = [0, 1, 2].map(|k| places[w as usize].voxel[k] - first.voxel[k]);
                ([x[0] * d[0] + x[1] * d[1] + x[2] * d[2], z[0] * d[0] + z[1] * d[1] + z[2] * d[2]], w)
            })
            .collect();
        // The lowest, the leftmost of those.
        let mut start = 0;
        let (mut low_y, mut low_x) = (i32::MAX, i32::MAX);
        for (i, (p, _)) in points.iter().enumerate() {
            if p[1] < low_y || (p[1] == low_y && p[0] < low_x) {
                low_y = p[1];
                low_x = p[0];
                start = i;
            }
        }
        let start = points.remove(start);
        let cosine = |p: [i32; 2]| {
            let (dx, dy) = ((p[0] - start.0[0]) as f32, (p[1] - start.0[1]) as f32);
            let size = (dx * dx + dy * dy).sqrt();
            let (ux, uy) = if size <= 0.0 { (1.0, 0.0) } else { (dx / size, dy / size) };
            uy * 0.0 + ux
        };
        loop {
            let mut sorted = true;
            for i in 0..points.len().saturating_sub(1) {
                if cosine(points[i].0) > cosine(points[i + 1].0) {
                    points.swap(i, i + 1);
                    sorted = false;
                }
            }
            if sorted {
                break;
            }
        }
        let mut hull = vec![start];
        for p in points {
            while hull.len() > 1 {
                let (a, b) = (hull[hull.len() - 2].0, hull[hull.len() - 1].0);
                let (ax, ay) = (a[0] as f32, a[1] as f32);
                let cross = (b[0] as f32 - ax) * (p.0[1] as f32 - ay) - (p.0[0] as f32 - ax) * (b[1] as f32 - ay);
                if cross <= 0.0 {
                    break;
                }
                hull.pop();
            }
            hull.push(p);
        }
        if hull.len() > 1 {
            out.push(hull.into_iter().map(|(_, w)| w).collect());
        }
    }
    out
}

/// A track's wheels turn together (`sub_1403AF2B0`, at the head of the
/// body's step C `sub_1403AAAE0`, after every part's step B): each takes the
/// mean of their speeds, each speed taken with its wheel's spin sign
/// (`comp+1120`), summed in their order in `f32`; and each is marked as in
/// a track (`comp+2060`). The mean of `comp+2056` (the definition's mass, or
/// the island's `slot+52` - written by step B and read by no wheel code
/// found) is not kept here.
/// `track` holds places in `wheels`; `of` gives a wheel's params and state.
pub fn turn_together<T>(track: &[u32], wheels: &mut [T], of: impl Fn(&mut T) -> (&WheelParams, &mut WheelState)) {
    if track.is_empty() {
        return;
    }
    let sign = |p: &WheelParams| if p.spin_reversed { -1.0f32 } else { 1.0 };
    let mut sum = 0.0f32;
    for &w in track {
        let (p, s) = of(&mut wheels[w as usize]);
        sum += sign(p) * s.rotation_speed;
    }
    let mean = sum / track.len() as f32;
    for &w in track {
        let (p, s) = of(&mut wheels[w as usize]);
        s.rotation_speed = sign(p) * mean;
        s.tracked = true;
    }
}

/// What a wheel pushes on what it stands on (2.1 steps 12 and 18): bounded
/// by this vehicle's mass `m`, not the other's (`a_max * M`), and never
/// rousing it (`set_impulse`, wake 0).
fn ground_push(force: V3, most: f32, m: f32, at: [f64; 3]) -> Push {
    Push { force: limited(force, most, m), at, wake: Wake::Never }
}

/// The braked tyre's hold on the ground (2.1 step 16, 0x1402BE9xx):
///
/// ```text
/// on the same ground as last tick: Aw = G * anchor ; e = (Aw - P) * brake
/// else:                            Aw = P ; e = 0
/// |e| > 0.1 r:                     e = e * 0.1 r / |e| ; Aw = P + e
/// anchor = G^-1 * Aw ; ground = G
/// ```
///
/// So with no brake the point stays where it was on the ground, and the
/// next braking tick pulls toward it with the whole tenth of the radius.
fn hold(p: &WheelParams, state: &mut WheelState, c: &Contact, at: [f64; 3], brake: f32) -> V3 {
    let (centre, turn) = c.place.unwrap_or(([0.0; 3], [0.0, 0.0, 0.0, 1.0]));
    let to_world = |local: [f64; 3]| {
        let r = rotate(turn, local);
        [0, 1, 2].map(|i| r[i] + centre[i])
    };
    let (mut anchor, mut e) = if state.anchored && state.anchor_ground == c.ground {
        let anchor = to_world(state.anchor);
        (anchor, [0, 1, 2].map(|i| ((anchor[i] - at[i]) as f32) * brake))
    } else {
        (at, [0.0; 3])
    };
    let most = 0.1 * p.radius;
    let size = length(e);
    if size > most {
        e = scale(e, most / size);
        anchor = [0, 1, 2].map(|i| at[i] + f64::from(e[i]));
    }
    let inverse = [-turn[0], -turn[1], -turn[2], turn[3]];
    state.anchor = rotate(inverse, [0, 1, 2].map(|i| anchor[i] - centre[i]));
    state.anchor_ground = c.ground;
    state.anchored = true;
    e
}

/// A vector turned by a quaternion (x, y, z, w).
fn rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = q;
    let u = [x, y, z];
    let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let t = cross(u, v).map(|c| 2.0 * c);
    let ut = cross(u, t);
    [0, 1, 2].map(|i| v[i] + w * t[i] + ut[i])
}

#[cfg(test)]
mod tests {
    use super::super::torque::Net;
    use super::*;
    use crate::blueprint::DEFAULT_ROTATION;

    /// The wheels of the game's tractor (`preset_tractor.xml`; 4.4): the
    /// front ones `wheel_advanced_3_sus`, the rear ones `wheel_advanced_5`,
    /// those on the +x side mirrored in y.
    fn definition(sus: bool) -> (f32, u64, Attributes) {
        let (radius, hub, mass, flags) = if sus { (0.35, 0.5, 15.0, 1) } else { (0.58, 0.25, 20.0, 0x80_0001) };
        (mass, flags, Attributes { wheel_radius: radius, constraint_axis: 1, constraint_pos_parent: [0.0, hub, 0.0], ..Attributes::default() })
    }

    fn front(left: bool) -> WheelParams {
        let (mass, flags, drive) = definition(true);
        let settings = WheelSettings { wheel_size: 2.0, stiffness_factor: 0.8, damping_factor: 0.4, tire_type: 0, ..WheelSettings::default() };
        let mount = Mount::new([if left { -1 } else { 1 }, 3, 8], DEFAULT_ROTATION, if left { 0 } else { 2 }, [0.0, 0.75, 1.0]);
        WheelParams::new(mass, flags, &drive, &settings, &mount)
    }

    fn rear(left: bool) -> WheelParams {
        let (mass, flags, drive) = definition(false);
        let settings = WheelSettings { wheel_size: 1.75, tire_type: 0, ..WheelSettings::default() };
        let mount = Mount::new([if left { -1 } else { 1 }, 3, 0], DEFAULT_ROTATION, if left { 0 } else { 2 }, [0.0, 0.75, 1.0]);
        WheelParams::new(mass, flags, &drive, &settings, &mount)
    }

    /// A body of 600 kg, upright, its centre of mass at the origin.
    fn body(velocity: V3) -> BodyFrame {
        BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], velocity, [0.0; 3], 600.0)
    }

    fn ground(distance: f32) -> Contact {
        Contact { distance, direction: [0.0, -1.0, 0.0], velocity: [0.0; 3], mass: 0.0, ground: 1, place: None }
    }

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-4 * b.abs().max(1.0)
    }

    #[test]
    fn the_tractors_wheels_are_what_the_note_makes_of_them() {
        let (f, r) = (front(true), rear(true));
        // 4.4: r = 0.475 and 0.674; front ks = 0.41, kd = 2.3; g = 0.25,
        // decay 0.99; island weights 10.5 and 20.
        assert!(close(f.radius, 0.475) && close(r.radius, 0.67375), "{} {}", f.radius, r.radius);
        assert!(close(f.stiffness, 0.41) && close(f.damping, 2.3) && f.suspension);
        assert_eq!((r.stiffness, r.damping, r.suspension), (0.0, 0.0, false));
        assert!(close(f.grip, 0.25) && close(r.grip, 0.25) && f.decay == 0.99);
        assert!(close(f.weight, 10.5) && r.weight == 20.0);
        // The zones: with suspension the ray is 1.5 r long and the tyre
        // zone 0.7 r; without, 1.1 r and r.
        assert!(close(f.reach, 1.5 * 0.475) && close(f.tyre_zone, 0.7 * 0.475) && close(f.slack, 0.475));
        assert!(close(r.reach, 1.1 * r.radius) && close(r.tyre_zone, r.radius) && close(r.slack, 0.3 * r.radius));
        // The axle lies along the body's -x on both sides, the steering
        // axis along -y; the hubs are outward of the mount on each side.
        for (left, wheel) in [(true, f), (false, front(false))] {
            assert_eq!((wheel.axle, wheel.steer_axis, wheel.enabled), ([-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], true));
            assert_eq!(wheel.hub, [if left { -0.75 } else { 0.75 }, 0.0, 1.0]);
            // One island speed turns both the same way; the mirrored one
            // negates its steering.
            assert_eq!((wheel.spin_reversed, wheel.steer_reversed), (false, !left));
        }
        assert_eq!(rear(false).hub, [0.5, 0.0, -1.0]);
        // A double wheel sits between its two tyres, and grips more.
        let (mass, flags, drive) = definition(false);
        let mount = Mount::new([1, 3, 0], DEFAULT_ROTATION, 2, [0.0, 0.75, 1.0]);
        let double = WheelParams::new(mass, flags, &drive, &WheelSettings { double_wheel: true, ..WheelSettings::default() }, &mount);
        assert!(close(double.hub[0], 0.5 + 0.65 * 0.58) && double.seat == [0.5, 0.0, -1.0], "{:?}", double.hub);
        assert!(close(double.grip, 1.75 * 0.1875) && double.decay == 0.995);
        // A wheel lying flat does nothing.
        let flat = Mount::new([0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]);
        let flat = WheelParams::new(mass, flags, &drive, &WheelSettings::default(), &flat);
        assert!(!flat.enabled && rays(&flat, &body([0.0; 3])).is_none());
        // Nor does one a document has made of no size; a setting that is
        // no number is as if left out.
        let none = WheelParams::new(mass, flags, &drive, &WheelSettings { wheel_size: -9.0, ..WheelSettings::default() }, &mount);
        assert!(!none.enabled && none.radius < 0.0);
        let odd = WheelSettings { wheel_size: f32::NAN, grip_factor: f32::INFINITY, ..WheelSettings::default() };
        let odd = WheelParams::new(mass, flags, &drive, &odd, &mount);
        assert!(odd.enabled && close(odd.radius, 0.58) && close(odd.grip, 0.1875), "{odd:?}");
    }

    /// Against the game's own files (`SW_GAME_ROM`, the `rom` folder of
    /// v1.15.26): wheels built from their definitions. Without the
    /// variable nothing is checked.
    #[test]
    fn the_games_wheels_weigh_in_their_islands_what_was_recorded() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut catalog = crate::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mount = Mount::new([-1, 3, 8], DEFAULT_ROTATION, 0, [0.0, 0.75, 1.0]);
        let mut built = |name: &str| {
            let d = catalog.get(name).unwrap_or_else(|e| panic!("{e}"));
            WheelParams::new(d.mass, d.flags, &d.drive, &WheelSettings::default(), &mount)
        };
        // The slot weights in the recorded state of the tractor: 10.5 and
        // 20 (`vehicle_state_layout.md`, 5.1).
        let (sus, plain) = (built("wheel_advanced_3_sus"), built("wheel_advanced_5"));
        assert!(close(sus.weight, 10.5) && sus.suspension && sus.enabled && close(sus.radius, 0.35), "{sus:?}");
        assert!(plain.weight == 20.0 && !plain.suspension && close(plain.radius, 0.58), "{plain:?}");
        assert!(close(sus.grip, 0.1875) && sus.decay == 0.995);
        // A tank wheel grips by its own rule.
        let tank = built("wheel_tank_1");
        assert!(close(tank.grip, 0.5) && tank.decay == 0.7 && !tank.suspension, "{tank:?}");
    }

    #[test]
    fn a_wheel_is_shown_turned_back_as_its_body_pitches_and_turned_by_its_steering() {
        let f = front(true);
        let mut state = WheelState::new(&f);
        let mut slot = Slot::default();
        // The body pitches about its axle at one radian a second for a
        // second, the wheel spinning fast all the while: the ball keeps
        // its turn in the world, not the wheel's spin.
        let axle = f.axle;
        let pitching = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], axle, 600.0);
        for _ in 0..60 {
            state.rotation_speed = 5.0;
            tick(&f, &mut state, &WheelInput::default(), &pitching, None, &mut slot);
        }
        assert!(close(state.ball_turn, -1.0), "{}", state.ball_turn);
        let (_, turn) = f.pose(&state);
        let rest_x = [f.rest[0], f.rest[1], f.rest[2]];
        let shown_x = [turn[0], turn[1], turn[2]];
        let wanted = turned(rest_x, axle, -1.0);
        assert!((0..3).all(|i| (shown_x[i] - wanted[i]).abs() < 1e-4), "{shown_x:?} {wanted:?}");
        // Steered: the ball's axle is the steered one.
        let mut state = WheelState::new(&f);
        tick(&f, &mut state, &WheelInput { steering: 0.5, ..WheelInput::default() }, &body([0.0; 3]), None, &mut slot);
        let (_, turn) = f.pose(&state);
        let axle_shown = [turn[3], turn[4], turn[5]];
        let steered = turned([f.rest[3], f.rest[4], f.rest[5]], f.steer_axis, state.steering_rotation * f.steer);
        assert!(state.steering_rotation != 0.0 && (0..3).all(|i| (axle_shown[i] - steered[i]).abs() < 1e-5), "{axle_shown:?}");
    }

    #[test]
    fn a_wheel_is_shown_where_its_suspension_hangs() {
        let f = front(true);
        let mut state = WheelState::new(&f);
        // In the air: all the way out.
        assert!(close(state.suspension_offset, 0.5 * 0.475));
        let mut slot = Slot::default();
        tick(&f, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&ground(0.6)), &mut slot);
        let (at, turn) = f.pose(&state);
        assert!(close(at[1], -(0.6 - 0.475)) && at[0] == -0.75 && at[2] == 1.0, "{at:?}");
        // Not mirrored: as the component is turned.
        assert_eq!(turn, DEFAULT_ROTATION.map(|v| v as f32));
        // Mirrored along its axle: half round about the definition's z.
        let (_, turn) = front(false).pose(&state);
        let half = [0.0, 0.0, -1.0, 1.0, 0.0, 0.0, 0.0, -1.0, 0.0];
        assert!(turn.iter().zip(half).all(|(a, b)| (a - b).abs() < 1e-6), "{turn:?}");
        // As the original makes it, in floats: the half turn is short of
        // pi by what sinf(3.1415927) leaves, -8.74e-8 (`half_turned`).
        let s = 3.141_592_7_f32.sin();
        assert!(s < -8.7e-8 && s > -8.8e-8, "{s}");
        assert_eq!(turn, [-s, 0.0, -1.0, 1.0, 0.0, -s, 0.0, -1.0, 0.0]);
        // The ball's hinge (`sub_1402BC300`): about the component's -y on
        // both, short of it by cosf(1.5707964) along its z.
        let c = 1.570_796_4_f32.cos();
        assert!(c < -4.3e-8 && c > -4.4e-8, "{c}");
        let [fa, fb] = front(false).ball_axes();
        assert_eq!(fb, [[1.0, 0.0, 0.0], [0.0, c, 1.0], [0.0, -1.0, c]]);
        // The component's y is the body's -x, its z the body's -y.
        assert_eq!(fa[2], [1.0, -c, 0.0]);
        assert_eq!(fa[0], [0.0, 0.0, 1.0]);
        // Without suspension the wheel stays at its hub.
        let r = rear(true);
        let mut state = WheelState::new(&r);
        tick(&r, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&ground(0.6)), &mut slot);
        assert_eq!((state.suspension_offset, state.hit_distance), (0.0, 0.6));
        tick(&r, &mut state, &WheelInput::default(), &body([0.0; 3]), None, &mut slot);
        assert!(close(state.hit_distance, 0.3 * r.radius));
    }

    #[test]
    fn the_rays_go_down_from_the_hub() {
        let f = front(true);
        let rays_of = |frame: &BodyFrame| rays(&f, frame).unwrap();
        let level = rays_of(&BodyFrame::new([10.0, 2.0, 5.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 600.0));
        assert_eq!((level.from, level.down, level.plumb), ([9.25, 2.0, 6.0], [0.0, -1.0, 0.0], Some([0.0, -1.0, 0.0])));
        assert!(close(level.length, 1.5 * 0.475));
        // Nose down by 0.3 rad (about x): the first ray leans with the
        // body, the second is plumb, as the axle is level.
        let (s, c) = (0.15f32.sin(), 0.15f32.cos());
        let pitched = rays_of(&BodyFrame::new([0.0; 3], [s, 0.0, 0.0, c], [0.0; 3], [0.0; 3], 600.0));
        assert!(close(pitched.down[1], -(0.3f32.cos())) && pitched.down[2].abs() > 0.29, "{:?}", pitched.down);
        let plumb = pitched.plumb.unwrap();
        assert!(close(plumb[1], -1.0) && plumb[2].abs() < 1e-6, "{plumb:?}");
        // Rolled by 0.3 rad (about z): the plumb ray stays in the wheel's
        // plane, which is the first ray's.
        let rolled = rays_of(&BodyFrame::new([0.0; 3], [0.0, 0.0, s, c], [0.0; 3], [0.0; 3], 600.0));
        assert!(length(sub(rolled.plumb.unwrap(), rolled.down)) < 1e-5, "{rolled:?}");
        // On its side there is no second ray.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        assert_eq!(rays_of(&BodyFrame::new([0.0; 3], [0.0, 0.0, h, h], [0.0; 3], [0.0; 3], 600.0)).plumb, None);
        // The nearer of what the two rays met counts.
        assert_eq!(nearer(Some(ground(0.5)), Some(ground(0.4))).unwrap().distance, 0.4);
        assert_eq!(nearer(Some(ground(0.5)), Some(ground(0.6))).unwrap().distance, 0.5);
        assert_eq!(nearer(None, Some(ground(0.6))).unwrap().distance, 0.6);
        assert_eq!(nearer(Some(ground(0.5)), None).unwrap().distance, 0.5);
        assert_eq!(nearer(None, None), None);
    }

    #[test]
    fn springs_carry_a_share_of_any_vehicle() {
        // 4.3: at rest on four wheels each gives 2.5 m/s2. A wheel with
        // suspension does where (reach - dist) * ks * 60 = 2.5: 0.10 m of
        // travel on the tractor's front.
        let f = front(true);
        let travel = 2.5 / (0.41 * 60.0);
        let rest = f.reach - travel;
        let mut state = WheelState::new(&f);
        state.hit_distance = rest;
        let mut slot = Slot::default();
        let forces = tick(&f, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&ground(rest)), &mut slot);
        // The suspension, and the traction (nothing slips: no force).
        assert_eq!(forces.on_body().len(), 2);
        let spring = forces.on_body()[0];
        assert!(close(spring.force[1], 2.5 * 600.0) && spring.force[0] == 0.0 && spring.wake == Wake::OnChange, "{spring:?}");
        // It pushes where the ray met the ground.
        assert!((spring.at[0] + 0.75).abs() < 1e-6 && (spring.at[1] + f64::from(rest)).abs() < 1e-6 && (spring.at[2] - 1.0).abs() < 1e-6);
        assert_eq!(forces.on_body()[1].force, [0.0; 3]);
        // The same wheel under a vehicle ten times as heavy gives ten
        // times the force at the same height.
        let mut heavy = body([0.0; 3]);
        heavy.mass = 6000.0;
        state.hit_distance = rest;
        let forces = tick(&f, &mut state, &WheelInput::default(), &heavy, Some(&ground(rest)), &mut slot);
        assert!(close(forces.on_body()[0].force[1], 2.5 * 6000.0));
        // Pressed in fast the damper adds to it, and all of it stops at
        // 7.5 m/s2; let out fast, the damper pulls.
        state.hit_distance = rest + 0.05;
        let forces = tick(&f, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&ground(rest)), &mut slot);
        assert!(close(forces.on_body()[0].force[1], 7.5 * 600.0));
        state.hit_distance = rest - 0.03;
        let forces = tick(&f, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&ground(rest)), &mut slot);
        assert!(close(forces.on_body()[0].force[1], (2.5 - 0.03 * 2.3 * 60.0) * 600.0), "{:?}", forces.on_body()[0]);
        // Beyond the spring's reach nothing pushes but the traction.
        let forces = tick(&f, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&ground(f.reach + 0.01)), &mut slot);
        assert_eq!(forces.on_body().len(), 1);
        // A wheel without suspension rests 2.5 / 60 m into its tyre.
        let r = rear(true);
        let rest = r.radius - 2.5 / 60.0;
        let mut state = WheelState::new(&r);
        state.hit_distance = rest;
        let forces = tick(&r, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&ground(rest)), &mut slot);
        assert_eq!(forces.on_body().len(), 2);
        assert!(close(forces.on_body()[0].force[1], 2.5 * 600.0), "{:?}", forces.on_body()[0]);
        // No ground, no force.
        assert_eq!(tick(&r, &mut state, &WheelInput::default(), &body([0.0; 3]), None, &mut slot).on_body().len(), 0);
        // Something that can be moved is pushed the other way, by its own
        // mass.
        let mut raft = ground(rest);
        raft.mass = 50.0;
        state.hit_distance = rest;
        let forces = tick(&r, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&raft), &mut slot);
        assert!(close(forces.on_ground()[0].force[1], -2.5 * 50.0), "{:?}", forces.on_ground()[0]);
    }

    #[test]
    fn a_turning_wheel_pushes_the_vehicle_and_the_ground_turns_the_wheel() {
        let f = front(true);
        let mut slot = Slot::default();
        let rest = 0.6;
        // Standing, the wheel turning at 0.2 turns a second: the tyre's
        // surface moves at 2 pi r 0.2 = 0.597 m/s toward the body's -z,
        // so the body is pushed toward +z with K * 100 * slip.
        let mut state = WheelState { rotation_speed: 0.2, hit_distance: rest, ..WheelState::new(&f) };
        let forces = tick(&f, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&ground(rest)), &mut slot);
        let traction = *forces.on_body().last().unwrap();
        let slip = 2.0 * PI * 0.475 * 0.2;
        let k = 0.25 * 50.0 / 0.475;
        assert!(close(traction.force[2], k * 100.0 * slip * RIM_DIRECTION) && traction.force[0].abs() < 1e-3, "{traction:?}");
        // At the hub, not where the tyre touches.
        assert!((traction.at[1] - 0.0).abs() < 1e-6 && (traction.at[0] + 0.75).abs() < 1e-6, "{traction:?}");
        // The ground has slowed the wheel by an eighth, the tyre by one
        // percent.
        assert!(close(state.rotation_speed, 0.2 * (1.0 - 0.125) * 0.99), "{}", state.rotation_speed);
        assert!(close(state.prev_rotation, 2.0 * PI * 0.2 * (1.0 - 0.125) / 60.0));
        // Faster, the slip counts only up to 5 m/s, and the force only up
        // to 4 m/s2 times the mass.
        let mut state = WheelState { rotation_speed: 5.0, hit_distance: rest, ..WheelState::new(&f) };
        let forces = tick(&f, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&ground(rest)), &mut slot);
        assert!(close(forces.on_body().last().unwrap().force[2].abs(), 4.0 * 600.0));
        assert!(close(state.rotation_speed, (5.0 - 5.0 / (2.0 * PI * 0.475) * 0.125) * 0.99), "{}", state.rotation_speed);
        // A wheel rolling free comes to the ground's speed: the body
        // moving at 3 m/s along +z, the wheel settles a little under
        // 3 / (2 pi r) - under, because the tyre takes its percent.
        let mut state = WheelState { hit_distance: rest, ..WheelState::new(&f) };
        for _ in 0..200 {
            tick(&f, &mut state, &WheelInput::default(), &body([0.0, 0.0, 3.0]), Some(&ground(rest)), &mut slot);
        }
        let rolling = 3.0 / (2.0 * PI * 0.475) * RIM_DIRECTION;
        assert!((state.rotation_speed / rolling - 0.92).abs() < 0.02, "{} of {rolling}", state.rotation_speed);
        // Sideways there is nothing to roll: the tyre resists, the wheel
        // does not turn.
        let mut state = WheelState { hit_distance: rest, ..WheelState::new(&f) };
        let forces = tick(&f, &mut state, &WheelInput::default(), &body([0.5, 0.0, 0.0]), Some(&ground(rest)), &mut slot);
        assert!(close(forces.on_body().last().unwrap().force[0], -k * 50.0) && state.rotation_speed == 0.0);
        // Standing on something that moves is as moving the other way.
        let mut belt = ground(rest);
        belt.velocity = [0.0, 0.0, -3.0];
        let mut state = WheelState { hit_distance: rest, ..WheelState::new(&f) };
        let forces = tick(&f, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&belt), &mut slot);
        assert!(forces.on_body().last().unwrap().force[2] < -1000.0 && state.rotation_speed * RIM_DIRECTION > 0.0);
    }

    #[test]
    fn steering_turns_the_axle_and_a_mirrored_wheel_the_other_way() {
        let mut slot = Slot::default();
        let rest = 0.6;
        let mut push_of = |wheel: &WheelParams, steering: f32| {
            let mut state = WheelState { rotation_speed: 0.2, hit_distance: rest, ..WheelState::new(wheel) };
            let input = WheelInput { steering, ..WheelInput::default() };
            let forces = tick(wheel, &mut state, &input, &body([0.0; 3]), Some(&ground(rest)), &mut slot);
            (unit(forces.on_body().last().unwrap().force), state.steering_rotation)
        };
        // The wheel that is not mirrored, steered by +0.5 rad: its push
        // turns from +z toward -x.
        let (push, angle) = push_of(&front(true), 0.5);
        assert_eq!(angle, 0.5);
        let expected = [-(0.5f32.sin()) * STEER_DIRECTION * RIM_DIRECTION, 0.0, 0.5f32.cos() * RIM_DIRECTION];
        assert!(length(sub(push, expected)) < 1e-4, "{push:?}");
        // The mirrored one takes the same input the other way.
        let (push, angle) = push_of(&front(false), 0.5);
        assert_eq!(angle, -0.5);
        assert!(length(sub(push, [-expected[0], 0.0, expected[2]])) < 1e-4, "{push:?}");
        // The angle is the input, in radians, and stops at 1.
        assert_eq!(push_of(&front(true), 3.0).1, 1.0);
    }

    #[test]
    fn a_brake_stops_the_wheel_and_holds_the_vehicle() {
        let r = rear(true);
        let mut slot = Slot::default();
        let rest = r.radius - 0.04;
        let braked = WheelInput { brake: true, ..WheelInput::default() };
        // A tonne, so that no force here is cut to what the mass allows.
        let standing_at = |z: f64| BodyFrame::new([0.0, 0.0, z], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0);
        // Full brake: the wheel stands whatever the ground does to it.
        let mut state = WheelState { rotation_speed: 2.0, hit_distance: rest, ..WheelState::new(&r) };
        let rolling = BodyFrame { velocity: [0.0, 0.0, 3.0], ..standing_at(0.0) };
        tick(&r, &mut state, &braked, &rolling, Some(&ground(rest)), &mut slot);
        assert!(state.rotation_speed == 0.0 && state.is_on);
        // Standing braked, then pulled 2 cm along z: the tyre holds on to
        // where it stood with K * 2000 for each metre.
        let moved = standing_at(0.02);
        let forces = tick(&r, &mut state, &braked, &moved, Some(&ground(rest)), &mut slot);
        let k = 0.25 * 50.0 / r.radius;
        assert!(close(forces.on_body().last().unwrap().force[2], -k * 2000.0 * 0.02), "{:?}", forces.on_body().last());
        // Dragged far, the hold comes along: never more than a tenth of
        // the radius of it.
        let far = standing_at(5.0);
        let forces = tick(&r, &mut state, &braked, &far, Some(&ground(rest)), &mut slot);
        assert!(close(forces.on_body().last().unwrap().force[2], -k * 2000.0 * 0.1 * r.radius));
        // Half a brake: half the hold, and half the wheel's speed gone.
        let half = WheelInput { variable_brake: 0.5, ..WheelInput::default() };
        state.rotation_speed = 0.0;
        let forces = tick(&r, &mut state, &half, &far, Some(&ground(rest)), &mut slot);
        assert!(close(forces.on_body().last().unwrap().force[2], -k * 1000.0 * 0.1 * r.radius) && !state.is_on);
        // No brake, no hold. On new ground the hold begins anew.
        let forces = tick(&r, &mut state, &WheelInput::default(), &far, Some(&ground(rest)), &mut slot);
        assert!(forces.on_body().last().unwrap().force[2].abs() < 1e-3);
        let mut other = ground(rest);
        other.ground = 2;
        let forces = tick(&r, &mut state, &braked, &far, Some(&other), &mut slot);
        assert!(forces.on_body().last().unwrap().force[2].abs() < 1e-3);
        // A damaged wheel does not brake and keeps its steering.
        let mut state = WheelState { rotation_speed: 2.0, steering_rotation: 0.25, ..WheelState::new(&r) };
        let broken = WheelInput { brake: true, steering: -1.0, damaged: true, ..WheelInput::default() };
        tick(&r, &mut state, &broken, &body([0.0; 3]), None, &mut slot);
        assert!(close(state.rotation_speed, 2.0 * 0.99) && state.steering_rotation == 0.25 && !state.is_on);
        // Inputs that are no number, as a script's 0/0 gives them: steered
        // to -1 and not braked, as the original's bounds leave them; the
        // wheel and what it pushes with stay numbers.
        let mut state = WheelState::new(&r);
        let none = WheelInput { steering: f32::NAN, variable_brake: f32::NAN, ..WheelInput::default() };
        let forces = tick(&r, &mut state, &none, &far, Some(&ground(rest)), &mut slot);
        assert_eq!(state.steering_rotation, -1.0);
        assert!(state.rotation_speed.is_finite() && forces.on_body().iter().all(|p| p.force.iter().all(|v| v.is_finite())));
    }

    /// What the other tests leave of 2.1 and 2.2: the grip and decay by
    /// tyre and the tank wheels' (`sub_1402C29E0`, 0x1402BFAD4); what the
    /// ground is pushed with (steps 12 and 18: by its own mass, bounded by
    /// this vehicle's, never roused); and the brake's anchor, kept in the
    /// frame of what the wheel stands on and not dragged while the brake
    /// is off (step 16).
    #[test]
    fn grip_reactions_and_the_brakes_anchor_are_the_originals() {
        let (mass, flags, mut drive) = definition(false);
        let mount = Mount::new([1, 3, 0], DEFAULT_ROTATION, 2, [0.0, 0.75, 1.0]);
        let with = |drive: &Attributes, tyre: u32| WheelParams::new(mass, flags, drive, &WheelSettings { tire_type: tyre, ..WheelSettings::default() }, &mount);
        for (tyre, grip, decay) in [(0, 0.25, 0.99), (1, 0.1875, 0.995), (2, 0.125, 1.0), (3, 0.25, 1.0), (7, 0.25, 1.0)] {
            let p = with(&drive, tyre);
            assert!(close(p.grip, grip) && p.decay == decay, "tyre {tyre}: {} {}", p.grip, p.decay);
        }
        for wheel_type in 0..10 {
            drive.wheel_type = wheel_type;
            let tank = matches!(wheel_type, 1..=4 | 8);
            assert_eq!(is_tank(wheel_type), tank);
            let p = with(&drive, 2);
            assert_eq!((close(p.grip, 0.5), p.decay == 0.7), (tank, tank), "type {wheel_type}: {} {}", p.grip, p.decay);
        }

        // A very heavy raft under a wheel: pushed down by its own mass's
        // share, but never more than 7.5 m/s2 times this vehicle's 600 kg,
        // and not roused.
        let r = rear(true);
        let mut slot = Slot::default();
        let rest = r.radius - 2.5 / 60.0;
        let mut raft = ground(rest);
        raft.mass = 1.0e6;
        let mut state = WheelState { hit_distance: rest, ..WheelState::new(&r) };
        let forces = tick(&r, &mut state, &WheelInput::default(), &body([0.0; 3]), Some(&raft), &mut slot);
        let down = forces.on_ground()[0];
        assert!(close(down.force[1], -7.5 * 600.0) && down.wake == Wake::Never, "{down:?}");
        assert!(forces.on_ground().iter().all(|p| p.wake == Wake::Never));

        // The anchor in the frame of what the wheel stands on: braked on a
        // deck whose centre is 10 m off, which then turns by 2 mrad about
        // y. The hold pulls toward where the anchor went with the deck.
        let braked = WheelInput { brake: true, ..WheelInput::default() };
        let k = 0.25 * 50.0 / r.radius;
        let stand = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0);
        let mut deck = ground(rest);
        deck.ground = 7;
        deck.place = Some(([0.0, 0.0, 10.0], [0.0, 0.0, 0.0, 1.0]));
        let mut state = WheelState { hit_distance: rest, ..WheelState::new(&r) };
        tick(&r, &mut state, &braked, &stand, Some(&deck), &mut slot);
        let p = stand.point(add(stand.turn(r.hub), scale([0.0, -1.0, 0.0], rest)));
        let half = 0.001f64;
        deck.place = Some(([0.0, 0.0, 10.0], [0.0, half.sin(), 0.0, half.cos()]));
        let forces = tick(&r, &mut state, &braked, &stand, Some(&deck), &mut slot);
        let from_deck = [p[0], p[1], p[2] - 10.0];
        let moved = rotate([0.0, half.sin(), 0.0, half.cos()], from_deck);
        let e = [0, 1, 2].map(|i| (moved[i] - from_deck[i]) as f32);
        let push = forces.on_body().last().unwrap().force;
        assert!((push[0] - k * 2000.0 * e[0]).abs() < 0.5 && (push[2] - k * 2000.0 * e[2]).abs() < 0.5 && e[0].abs() > 0.01, "{push:?} for {e:?}");
        // Brake off while the body moves 2 cm: nothing, and the anchor
        // stays on the deck; braked again, the whole 2 cm pull at once.
        deck.place = Some(([0.0, 0.0, 10.0], [0.0, 0.0, 0.0, 1.0]));
        let mut state = WheelState { hit_distance: rest, ..WheelState::new(&r) };
        tick(&r, &mut state, &braked, &stand, Some(&deck), &mut slot);
        let moved = BodyFrame::new([0.0, 0.0, 0.02], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0);
        let free = tick(&r, &mut state, &WheelInput::default(), &moved, Some(&deck), &mut slot);
        assert!(free.on_body().last().unwrap().force[2].abs() < 1e-3);
        let held = tick(&r, &mut state, &braked, &moved, Some(&deck), &mut slot);
        assert!(close(held.on_body().last().unwrap().force[2], -k * 2000.0 * 0.02), "{:?}", held.on_body().last());
    }

    #[test]
    fn a_wheel_and_its_island_take_each_others_speed() {
        // Two wheels on one island, in the air; one is spun.
        let (a, b) = (front(true), front(false));
        let mut net = Net::new(&[0, 0], 1);
        let mut one = WheelState { rotation_speed: 4.0, ..WheelState::new(&a) };
        let mut two = WheelState::new(&b);
        // The island hears of the spin in the tick after it was proposed.
        for _ in 0..2 {
            net.solve();
            tick(&a, &mut one, &WheelInput::default(), &body([0.0; 3]), None, &mut net.slots[0]);
            tick(&b, &mut two, &WheelInput::default(), &body([0.0; 3]), None, &mut net.slots[1]);
        }
        assert!(close(net.slots[0].mass, 10.5) && close(net.slots[1].mass, 10.5));
        // (0 + 10.5 * 4 + 10.5 * 0) / 22, less the tyres' percent: both
        // turn alike, a little slower than half of what one had.
        assert!(one.rotation_speed == two.rotation_speed && close(one.rotation_speed, 42.0 / 22.0 * 0.99), "{one:?}");
        // A wheel mirrored so that it runs against its island turns the
        // other way for the same island speed.
        let against = WheelParams { spin_reversed: true, ..a };
        let mut net = Net::new(&[0], 1);
        net.islands[0].rps = 3.0;
        let mut state = WheelState::new(&against);
        net.solve();
        tick(&against, &mut state, &WheelInput::default(), &body([0.0; 3]), None, &mut net.slots[0]);
        assert!(close(state.rotation_speed, -3.0 * 0.99), "{}", state.rotation_speed);
        assert_eq!(net.slots[0].demand, 0.0);
        // The angle a wheel has turned by stays within -pi and pi.
        let mut state = WheelState { rotation_speed: 29.0, prev_rotation: 3.0, ..WheelState::new(&a) };
        tick(&a, &mut state, &WheelInput::default(), &body([0.0; 3]), None, &mut Slot::default());
        assert!(close(state.prev_rotation, 3.0 + 2.0 * PI * 29.0 / 60.0 - 2.0 * PI), "{}", state.prev_rotation);
    }
    /// `sub_1402BD050` retains the original f32 operation order and
    /// wraps the angle only once, even when a wheel turns several times.
    #[test]
    fn wheel_angle_and_decay_keep_the_original_float_order() {
        let wheel = WheelParams { decay: 0.995, ..front(true) };
        let frame = body([0.0; 3]);
        let mut angle = WheelState { rotation_speed: 0.2, prev_rotation: 0.123_456_78, ..WheelState::new(&wheel) };
        tick(&wheel, &mut angle, &WheelInput::default(), &frame, None, &mut Slot::default());
        assert_eq!(angle.prev_rotation.to_bits(), 0x3e13ddc9);

        let mut speed = WheelState { rotation_speed: 1.234_567, ..WheelState::new(&wheel) };
        let input = WheelInput { variable_brake: 0.123_456_7, ..WheelInput::default() };
        tick(&wheel, &mut speed, &input, &frame, None, &mut Slot::default());
        assert_eq!(speed.rotation_speed.to_bits(), 0x3f89d2a4);

        let mut fast = WheelState { rotation_speed: 200.0, ..WheelState::new(&wheel) };
        tick(&wheel, &mut fast, &WheelInput::default(), &frame, None, &mut Slot::default());
        assert!(fast.prev_rotation > PI, "the original subtracts 2π only once");
    }


    /// A body's tank wheels as a tracked vehicle has them (axle along x,
    /// the image of y): on each side a flat row of five road wheels and a
    /// drive wheel up in front, the left row built back to front, the right
    /// front to back; a wheel above the left row, inside its hull; a wheel
    /// of another size in the same plane; one of type 0. Each side is a
    /// track (`sub_1403C08C0`): the convex hull from the lowest-leftmost
    /// wheel, the others by the cosine of their direction from it, smallest
    /// first, ties in the body's order. The row lies at cosine 1, last: built
    /// back to front its wheels come nearest first and each pops the one
    /// before (a left turn), so only the far one stays - the original's;
    /// built front to back all stay (in a line). The wheel inside is in
    /// none, nor is the lone one of the other size.
    #[test]
    fn tank_wheels_in_line_on_a_body_make_a_track_each_side() {
        // x of the definition -> body z, y -> body x (the axle), z -> body y.
        let r = [0, 0, 1, 1, 0, 0, 0, 1, 0];
        let at = |x: i32, y: i32, z: i32, t: u32| TrackPlace::new([x, y, z], r, 0, t);
        let mut places = Vec::new();
        for (side, row) in [(-6, [-8, -4, 0, 4, 8]), (6, [8, 4, 0, -4, -8])] {
            for z in row {
                places.push(at(side, 0, z, 1));
            }
            places.push(at(side, 2, 11, 1));
        }
        places.push(at(-6, 1, 4, 1));
        places.push(at(-6, 0, 12, 2));
        places.push(at(6, 0, 20, 0));
        let tracks = tracks(&places);
        assert_eq!(tracks, vec![vec![0, 5, 4], vec![10, 11, 6, 7, 8, 9]]);
    }

    /// The wheels of a track take the mean of their speeds, each by its
    /// spin sign (`sub_1403AF2B0`), and then grip and keep their speed as
    /// a track's do.
    #[test]
    fn a_tracks_wheels_turn_together_and_grip_fully() {
        let drive = Attributes { wheel_type: 1, wheel_radius: 0.4, constraint_axis: 1, ..Attributes::default() };
        let plain = WheelParams::new(20.0, FLAG_NO_SUSPENSION | 1, &drive, &WheelSettings::default(), &Mount::new([0, 0, 0], DEFAULT_ROTATION, 0, [0.0; 3]));
        let mirrored = WheelParams::new(20.0, FLAG_NO_SUSPENSION | 1, &drive, &WheelSettings::default(), &Mount::new([0, 0, 4], DEFAULT_ROTATION, 1, [0.0; 3]));
        assert!(!plain.spin_reversed && mirrored.spin_reversed);
        assert_eq!((plain.grip, plain.decay, plain.tracked_grip, plain.tracked_decay), (0.5, 0.7, 1.0, 0.975));
        let mut wheels = vec![(plain, WheelState { rotation_speed: 3.0, ..WheelState::new(&plain) }), (mirrored, WheelState { rotation_speed: 1.0, ..WheelState::new(&mirrored) }), (plain, WheelState::new(&plain))];
        turn_together(&[0, 1], &mut wheels, |w| (&w.0, &mut w.1));
        assert_eq!((wheels[0].1.rotation_speed, wheels[1].1.rotation_speed), (1.0, -1.0));
        assert!(wheels[0].1.tracked && wheels[1].1.tracked && !wheels[2].1.tracked);
        // In the air a tracked wheel keeps 0.975 of its speed, one outside 0.7.
        let frame = body([0.0; 3]);
        for (w, s) in &mut wheels {
            tick(w, s, &WheelInput::default(), &frame, None, &mut Slot::default());
        }
        assert_eq!(wheels[0].1.rotation_speed, 0.975);
        assert_eq!(wheels[2].1.rotation_speed, 0.0);
    }
}
