//! What a character that is no player does with the seat it sits in, when
//! an addon commands it (`server.setAIState` and its fellows): `sub_14060D2D0`
//! of v1.15.33, on the host, every tick, for objects with `is_ai`
//! (`object+941`). The seat's `ai_type` (`seat+5660`) says what it steers.
//!
//! The result is what a player's keys would have left in the seat
//! ([`super::seat::SeatInput`]): axes taken as they are (`seat+5440` = 1),
//! the trigger, and two hotkeys: 1 while it is under way (`seat+5538`),
//! 2 while its state has nothing for this kind of seat (`seat+5539`).
//!
//! Addresses in this file are those of v1.15.33.

use crate::skeleton::{angle, normalized};
use std::f32::consts::PI;

/// `ai_type`. Every other value, 0 (left out) too, steers as a ship.
pub mod kind {
    pub const HELICOPTER: u32 = 2;
    pub const PLANE: u32 = 3;
    pub const GUNNER: u32 = 4;
    pub const CAMERA: u32 = 5;
}

/// The ticks a vehicle must have been there before the driver looks ahead
/// (`L+384 > 300`).
const LOOKS_AFTER: u32 = 300;

/// What of the character's object the driver reads and changes
/// (`object+944..+1000`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Orders {
    /// `+984`: 0 none, 1 go there, 2 and 3 by the kind of seat.
    pub state: u32,
    /// `+988`: 0 loiter, 1 come in, 2 attack.
    pub step: u32,
    /// `+992`: the way it loiters off, 0 0 for none yet.
    pub loiter: [f32; 2],
    /// `+1000`: a gunner's 300 ticks.
    pub countdown: u32,
    /// `+944`.
    pub target: [f64; 3],
}

/// The vehicle it sits in: the frame of its main body (`L+400`) and the
/// rigid body of it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Craft {
    pub at: [f64; 3],
    /// The body's own axes: right, up, forward.
    pub axes: [[f64; 3]; 3],
    /// The rigid body's velocity and spin (`+152`, `+164`), and the place
    /// of its centre of mass.
    pub velocity: [f32; 3],
    pub spin: [f32; 3],
    pub centre: [f64; 3],
    /// `L+384`: the ticks it has been there.
    pub age: u32,
}

/// What a ray met that is neither the vehicle itself nor a character.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Met {
    /// The square of its distance.
    pub square: f32,
    pub height: f64,
}

/// A target: a character (its entity) or a vehicle's record and the
/// velocity of its main body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    pub at: [f64; 3],
    pub velocity: [f64; 3],
}

/// A gun or a camera: where it is, the way its barrel points (the
/// component's own up) and what it fires (`weapon+1000`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Barrel {
    pub at: [f64; 3],
    pub along: [f64; 3],
    pub kind: i32,
}

/// What the driver gives the seat.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Controls {
    pub axes: [f32; 4],
    pub trigger: bool,
    /// Hotkey 1: under way.
    pub pathing: bool,
    /// Hotkey 2: the state means nothing here.
    pub idle: bool,
}

impl Controls {
    /// Written into the seat; whether the peers are to be told (event 160
    /// `set_input_ai`): a switch changed. The axes are never told.
    pub fn into_seat(self, seat: &mut super::seat::SeatInput) -> bool {
        let keys = u64::from(self.pathing) | u64::from(self.idle) << 1;
        // Of the 48 hotkeys the original compares the first six.
        let changed = (seat.key_in ^ keys) & 0x3F != 0 || seat.trigger_in != self.trigger;
        seat.axis_input = [0.0; 8];
        for (to, axis) in seat.axis_input.iter_mut().zip(self.axes) {
            *to = within(axis, -1.0, 1.0);
        }
        seat.direct = true;
        seat.key_in = keys;
        seat.trigger_in = self.trigger;
        changed
    }
}

/// `fminf(fmaxf(x, low), high)`.
fn within(x: f32, low: f32, high: f32) -> f32 {
    x.max(low).min(high)
}

fn less(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn single(v: [f64; 3]) -> [f32; 3] {
    [v[0] as f32, v[1] as f32, v[2] as f32]
}

fn dot32(a: [f32; 3], b: [f32; 3]) -> f32 {
    ((a[1] * b[1]) + (a[0] * b[0])) + a[2] * b[2]
}

/// Unit length, or (1, 0, 0) for nothing.
fn unit(v: [f64; 3]) -> [f64; 3] {
    let l = dot(v, v).sqrt();
    if l <= 0.0 {
        [1.0, 0.0, 0.0]
    } else {
        [v[0] / l, v[1] / l, v[2] / l]
    }
}

/// Unit length in a plane, or (1, 0) for nothing.
fn flat(a: f32, b: f32) -> [f32; 2] {
    let l = (a * a + b * b).sqrt();
    if l <= 0.0 {
        [1.0, 0.0]
    } else {
        [a / l, b / l]
    }
}

/// Which way to turn for `target` (`sub_14060B8C0`): the angle seen from
/// above from the way there to the body's forward axis. Neither is brought
/// to unit length in the plane, so a target high above turns it less.
pub fn steer(craft: &Craft, target: [f64; 3]) -> f32 {
    let ahead = unit(craft.axes[2]);
    let way = unit(less(target, craft.at));
    angle([way[0] as f32, way[2] as f32], [ahead[0] as f32, ahead[2] as f32])
}

/// How far a barrel is off a target: around and up (`sub_14060BCF0`).
pub fn off(barrel: &Barrel, target: [f64; 3]) -> [f32; 2] {
    let way = single(unit(less(target, barrel.at)));
    let along = single(barrel.along);
    [angle(flat(way[0], way[2]), flat(along[0], along[2])), way[1].asin() - along[1].asin()]
}

/// Where to aim for a moving target, and whether it is in range
/// (`sub_14060BAF0`): a round at `speed`, its fall by what is fired.
pub fn lead(barrel: &Barrel, target: &Target, speed: f32) -> ([f64; 3], bool) {
    let (range, fall): (f32, f32) = match barrel.kind {
        4 => (250.0, 28.0),
        5 => (325.0, 25.0),
        6 => (300.0, 1.8),
        8 => (800.0, 1.8),
        9 => (2000.0, 1.8),
        10 | 11 => (1000.0, 1.8),
        12 => (5000.0, 1.8),
        13 => (10_000.0, 1.8),
        14 => (20_000.0, 1.8),
        _ => (500.0, 1.8),
    };
    let way = less(target.at, barrel.at);
    let far = dot(way, way).sqrt() as f32;
    let time = far / speed;
    let drop = (time * time) * fall;
    let t = f64::from(time);
    let at = [
        target.at[0] + t * target.velocity[0],
        t * target.velocity[1] + (f64::from(drop) + target.at[1]),
        t * target.velocity[2] + target.at[2],
    ];
    (at, range > far)
}

/// What the driver sees and decides with.
pub struct Senses<'a> {
    /// All that a segment meets but characters and the vehicle itself
    /// (`sub_140105980`, group 127, mask 255).
    pub ray: &'a dyn Fn([f64; 3], [f64; 3]) -> Vec<Met>,
    /// The C runtime's `rand()`.
    pub rand: &'a mut dyn FnMut() -> i32,
    /// `object+972`, `+968`: whom and what it is after, when they are
    /// there.
    pub character: Option<Target>,
    pub vehicle: Option<Target>,
}

impl Senses<'_> {
    /// A look `far` along the body's forward axis, `down` of its up axis
    /// taken off it; nothing in the vehicle's first 300 ticks.
    fn ahead(&self, craft: &Craft, down: f64, far: f64) -> Vec<Met> {
        if craft.age <= LOOKS_AFTER {
            return Vec::new();
        }
        let [_, up, ahead] = craft.axes;
        let to = [0, 1, 2].map(|k| (ahead[k] - up[k] * down) * far + craft.at[k]);
        (self.ray)(craft.at, to)
    }

    /// What an attack goes for: the vehicle before the character before
    /// the place.
    fn prey(&self, orders: &Orders) -> [f64; 3] {
        self.vehicle.or(self.character).map_or(orders.target, |t| t.at)
    }
}

/// The driver's tick. `kind` is the seat's `ai_type`; `now` the first two
/// axis inputs of the seat as they are, `barrel` what a gunner's or a
/// camera operator's seat aims (the last weapon, or camera, that bears the
/// seat's custom name).
pub fn drive(kind: u32, orders: &mut Orders, craft: &Craft, now: [f32; 2], barrel: Option<&Barrel>, senses: &mut Senses) -> Controls {
    match kind {
        kind::HELICOPTER => helicopter(orders, craft, senses),
        kind::PLANE => plane(orders, craft, senses),
        kind::GUNNER | kind::CAMERA => aim(kind, orders, now, barrel, senses),
        _ => ship(orders, craft, senses),
    }
}

/// The throttle an obstacle at `square` leaves: none within 57.7 m of
/// it.
fn room(square: f32) -> f32 {
    (square / 10_000.0) * 1.5 - 0.5
}

fn ship(orders: &mut Orders, craft: &Craft, senses: &Senses) -> Controls {
    if orders.state != 1 {
        return Controls { idle: true, ..Controls::default() };
    }
    let way = less(orders.target, craft.at);
    if dot(way, way).sqrt() < 100.0 {
        orders.state = 0;
        return Controls::default();
    }
    let (mut turn, mut throttle) = (steer(craft, orders.target), 1.0f32);
    for down in [0.0, 0.1] {
        for met in senses.ahead(craft, down, 100.0) {
            throttle = throttle.min(room(met.square));
            if throttle < 0.0 {
                (turn, throttle) = (0.0, -1.0);
            }
        }
    }
    Controls { axes: [turn, throttle, 0.0, 0.0], pathing: true, ..Controls::default() }
}

/// The height it wants to gain, at least what puts it 20 over what lies
/// ahead and below. (The original takes that height as it is, not from
/// the helicopter's own.)
fn climb(craft: &Craft, wanted: f32, senses: &Senses) -> f32 {
    senses.ahead(craft, 0.5, 150.0).iter().fold(wanted, |h, met| h.max(met.height as f32 + 20.0))
}

fn helicopter(orders: &mut Orders, craft: &Craft, senses: &mut Senses) -> Controls {
    let [right, up, ahead] = craft.axes;
    match orders.state {
        1 => {
            let way = less(orders.target, craft.at);
            let mut pitch = dot(way, way).sqrt() as f32 / 300.0;
            for met in senses.ahead(craft, 0.0, 100.0) {
                pitch = pitch.min(room(met.square));
            }
            let pitch = within(pitch, -0.75, 0.75);
            let turn = steer(craft, orders.target) * 0.25;
            let height = climb(craft, way[1] as f32, senses);
            let lift = within(height / 50.0 + pitch.abs(), -1.0, 1.0);
            Controls { axes: [0.0, pitch, turn, lift], pathing: true, ..Controls::default() }
        }
        2 => {
            // Down onto a place: 5 m/s at most, half the distance a
            // second. (At the very place the original divides by 0.)
            let way = less(orders.target, craft.at);
            let far = dot(way, way).sqrt() as f32;
            let pace = within(far * 0.5, 0.0, 5.0);
            let wrong = [0, 1, 2].map(|k| f64::from(((way[k] as f32) / far) * pace - craft.velocity[k]));
            let by = |axis: [f64; 3]| within(dot(axis, wrong) as f32 * 0.2, -1.0, 1.0);
            let turn = if far > 20.0 { steer(craft, orders.target) * 0.1 } else { 0.0 };
            Controls { axes: [by(right), by(ahead), turn, by(up)], pathing: true, ..Controls::default() }
        }
        3 => {
            let prey = senses.prey(orders);
            let way = less(prey, craft.at);
            let falling = f64::from(craft.velocity[1] * 3.0) + craft.centre[1];
            let mut to = prey;
            match orders.step {
                0 => {
                    loiter(orders, craft, way, &mut to, senses);
                    to[1] = to[1].max(150.0);
                }
                1 => {
                    to[1] = to[1].max(100.0);
                    if beside(craft, to) < 500.0 {
                        orders.step = 2;
                    }
                }
                2 => {
                    let (x, z) = (way[0] as f32, way[2] as f32);
                    if falling < 75.0 || x * x + z * z <= 900.0 {
                        orders.step = 0;
                    }
                }
                _ => {}
            }
            let [x, _, z] = local(craft, to);
            let y = local(craft, to)[1];
            let ahead_of = [0.0, 1.0];
            let roll = -angle(ahead_of, flat(x, y));
            let turn = -angle(ahead_of, flat(x, z)) * 5.0;
            let trigger = orders.step == 2 && dot(unit(less(to, craft.at)), ahead) > f64::from(0.97f32);
            let mut pitch = 0.75f32;
            for met in senses.ahead(craft, 0.0, 100.0) {
                pitch = pitch.min(room(met.square));
            }
            let pitch = within(pitch, -1.0, 1.0);
            let height = climb(craft, (to[1] - craft.at[1]) as f32, senses);
            let lift = within(height / 50.0 + pitch.abs(), -1.0, 1.0);
            Controls { axes: [roll, pitch, turn, lift], trigger, pathing: true, idle: false }
        }
        _ => Controls { idle: true, ..Controls::default() },
    }
}

/// Step 0 of an attack: off a kilometre from the prey, a way within a
/// quarter turn of forward chosen when there is none, until it is a
/// kilometre away; then in.
fn loiter(orders: &mut Orders, craft: &Craft, way: [f64; 3], to: &mut [f64; 3], senses: &mut Senses) {
    if orders.loiter == [0.0; 2] {
        let ahead = single(craft.axes[2]);
        let turn = ((((senses.rand)() & 0x7FFF) as f32) / 32767.0) * PI - PI / 2.0;
        let (c, s) = (turn.cos(), turn.sin());
        let off = normalized([(ahead[0] * c + ahead[1] * 0.0) + s * ahead[2], 0.0, (ahead[0] * -s + ahead[1] * 0.0) + c * ahead[2]]);
        orders.loiter = [off[0], off[2]];
    }
    if dot(way, way) >= 1_000_000.0 {
        orders.step = 1;
        orders.loiter = [0.0; 2];
    }
    to[0] += f64::from(orders.loiter[0]) * 1000.0;
    to[2] += f64::from(orders.loiter[1]) * 1000.0;
}

/// How far a place is seen from above, from the centre of mass.
fn beside(craft: &Craft, to: [f64; 3]) -> f32 {
    let x = craft.centre[0] as f32 - to[0] as f32;
    let z = craft.centre[2] as f32 - to[2] as f32;
    (x * x + z * z).sqrt()
}

/// A place in the body's frame.
fn local(craft: &Craft, to: [f64; 3]) -> [f32; 3] {
    let way = less(to, craft.at);
    craft.axes.map(|axis| dot(axis, way) as f32)
}

/// The cruise at 60 m/s.
fn cruise(craft: &Craft) -> f32 {
    let pace = dot32(craft.velocity, single(craft.axes[2]));
    within((60.0 - pace) * 0.1 + 0.5, -1.0, 1.0)
}

fn plane(orders: &mut Orders, craft: &Craft, senses: &mut Senses) -> Controls {
    let [right, up, ahead] = craft.axes;
    match orders.state {
        1 => {
            let turn = within(steer(craft, orders.target), -0.5, 0.5);
            let rise = (orders.target[1] - craft.at[1]).max(-100.0).min(100.0) as f32 * 0.004;
            let left = single(right.map(|v| -v));
            let back = single(ahead.map(|v| -v));
            let nose = (ahead[1] as f32).asin();
            let roll = turn * 0.5 - left[1].asin();
            let mut pitch = -((rise - nose) - dot32(left, craft.spin));
            if !senses.ahead(craft, 0.5, 100.0).is_empty() {
                pitch = -1.0;
            }
            let axes = [within(roll - dot32(back, craft.spin), -1.0, 1.0), within(pitch, -1.0, 1.0), turn, cruise(craft)];
            Controls { axes, pathing: true, ..Controls::default() }
        }
        2 => {
            let prey = senses.prey(orders);
            let way = less(prey, craft.at);
            let mut to = prey;
            match orders.step {
                0 => {
                    loiter(orders, craft, way, &mut to, senses);
                    to[1] = to[1].max(500.0);
                }
                1 => {
                    to[1] = to[1].max(500.0);
                    if beside(craft, to) < 500.0 {
                        orders.step = 2;
                    }
                }
                2 => {
                    if f64::from(craft.velocity[1] * 3.0) + craft.centre[1] < 100.0 || dot(way, way) <= 900.0 {
                        orders.step = 0;
                    }
                }
                _ => {}
            }
            let [x, y, z] = local(craft, to);
            let ahead_of = [0.0, 1.0];
            let mut roll = -angle(ahead_of, flat(x, y));
            let mut pitch = angle(ahead_of, flat(y, z)) * 1.5;
            let mut yaw = -angle(ahead_of, flat(x, z));
            let facing = dot(unit(less(to, craft.at)), ahead);
            let diving = orders.step == 2;
            if diving {
                roll = 0.0;
            } else {
                yaw = 0.0;
                // Nearly on the way there: level.
                if facing > f64::from(0.8f32) {
                    let level = unit([right[1], up[1], ahead[1]]);
                    roll = -angle(ahead_of, flat(level[0] as f32, level[1] as f32));
                }
            }
            if !senses.ahead(craft, 0.5, 100.0).is_empty() {
                pitch = -1.0;
            }
            let axes = [within(roll, -1.0, 1.0), within(pitch, -1.0, 1.0), yaw * 5.0, cruise(craft)];
            Controls { axes, trigger: diving && facing > f64::from(0.998f32), pathing: true, idle: false }
        }
        _ => Controls { idle: true, ..Controls::default() },
    }
}

/// Seats that only turn a gun or a camera: each tick a fiftieth of how
/// far it is off is added to the axes. A gunner waits 240 ticks after
/// firing for 60 at a character; at a vehicle it fires as long as nothing
/// has started that count.
fn aim(kind: u32, orders: &mut Orders, now: [f32; 2], barrel: Option<&Barrel>, senses: &Senses) -> Controls {
    if orders.state == 0 {
        let back = |axis: f32| within(-axis, -0.001, 0.001) + axis;
        return Controls { axes: [back(now[0]), back(now[1]), 0.0, 0.0], ..Controls::default() };
    }
    let mut to = Controls::default();
    if orders.state > 2 {
        return to;
    }
    let Some(barrel) = barrel else { return to };
    if kind == kind::CAMERA {
        if let Some(target) = senses.character {
            let [around, over] = off(barrel, target.at);
            to.axes = [around * 0.02 + now[0], over * 0.02 + now[1], 0.0, 0.0];
            to.trigger = around.abs() < 0.02 && over.abs() < 0.02;
        }
        // At a vehicle the original has the two axes the wrong way round.
        if let Some(target) = senses.vehicle {
            let [around, over] = off(barrel, target.at);
            to.axes = [over * 0.02 + now[0], around * 0.02 + now[1], 0.0, 0.0];
            to.trigger |= over.abs() < 0.02 && around.abs() < 0.02;
        }
        return to;
    }
    if let Some(target) = &senses.character {
        let (at, reaches) = lead(barrel, target, 500.0);
        let [around, over] = off(barrel, at);
        to.axes = [around * 0.02 + now[0], over * 0.02 + now[1], 0.0, 0.0];
        to.trigger = orders.countdown < 60 && reaches && around.abs() < 0.1 && over.abs() < 0.1;
        if orders.countdown == 0 {
            orders.countdown = 300;
        }
    }
    if let Some(target) = &senses.vehicle {
        let (at, reaches) = lead(barrel, target, 500.0);
        let [around, over] = off(barrel, at);
        to.axes = [around * 0.02 + now[0], over * 0.02 + now[1], 0.0, 0.0];
        to.trigger |= orders.countdown < 60 && reaches && around.abs() < 0.1 && over.abs() < 0.1;
    }
    to
}

/// Measured on the original server: seats of each `ai_type` on a block that
/// lies still on a tilted plate, 200 m apart, dials on their axes, and
/// what those showed for a list of targets and states.
#[cfg(test)]
mod tests {
    use super::*;

    /// Where the block with the seat of `kind` lies, its first tick.
    fn craft(kind: u32, age: u32) -> Craft {
        let at = [343.552_279_420, 249.079_525_811, -400.447_569_265 + 200.0 * f64::from(kind - 1)];
        Craft {
            at,
            axes: [
                [0.922_271_657, 0.098_690_940, -0.373_731_306],
                [-0.034_035_478, 0.983_835_571, 0.175_809_998],
                [0.385_041_007, -0.149_424_455, 0.910_722_656],
            ],
            velocity: [0.0; 3],
            spin: [0.0; 3],
            centre: at,
            age,
        }
    }

    /// A wall across the way `far` ahead, as a ray meets it; one that
    /// looks down meets the other wall.
    struct Walls {
        ahead: Option<f64>,
        below: Option<f64>,
    }

    fn look(craft: &Craft, walls: &Walls, from: [f64; 3], to: [f64; 3]) -> Vec<Met> {
        let way = less(to, from);
        let [forward, down] = [dot(way, craft.axes[2]), -dot(way, craft.axes[1])];
        let wall = if down > 0.2 * forward { walls.below } else { walls.ahead };
        let met = wall.filter(|far| *far < forward).map(|far| {
            let t = far / forward;
            let p = [0, 1, 2].map(|k| way[k] * t);
            Met { square: dot(p, p) as f32, height: from[1] + p[1] }
        });
        met.into_iter().collect()
    }

    fn shown(kind: u32, orders: &mut Orders, state: u32, target: [f64; 3], age: u32, walls: &Walls) -> Controls {
        let craft = craft(kind, age);
        (orders.state, orders.target) = (state, target);
        let ray = |from, to| look(&craft, walls, from, to);
        let mut rand = || 0x4000;
        let mut to = drive(kind, orders, &craft, [0.0; 2], None, &mut Senses { ray: &ray, rand: &mut rand, character: None, vehicle: None });
        to.axes = to.axes.map(|a| within(a, -1.0, 1.0));
        to
    }

    #[track_caller]
    /// (The frames were written down to four digits.)
    fn near(to: Controls, axes: [f32; 4]) {
        for k in 0..4 {
            assert!((to.axes[k] - axes[k]).abs() < 3e-4, "axis {k}: {:?}, not {axes:?}", to.axes);
        }
    }

    const CLEAR: Walls = Walls { ahead: None, below: None };

    #[test]
    fn a_ship_steers_for_its_target_until_it_is_there() {
        let mut o = Orders::default();
        let to = shown(1, &mut o, 1, [843.43, 300.0, 299.48], 15, &CLEAR);
        near(to, [0.272_087, 1.0, 0.0, 0.0]);
        assert!(to.pathing && !to.idle);
        near(shown(1, &mut o, 1, [-56.57, 150.0, -100.52], 45, &CLEAR), [-1.0, 1.0, 0.0, 0.0]);
        // 23 degrees off and 600 m above: the height counts in the angle.
        near(shown(1, &mut o, 1, [343.43, 850.0, -300.52], 75, &CLEAR), [-1.0, 1.0, 0.0, 0.0]);
        // Within 100 m it is there, and has no orders any more.
        let to = shown(1, &mut o, 1, [393.43, 250.0, -400.52], 105, &CLEAR);
        near(to, [0.0; 4]);
        assert_eq!((o.state, to.pathing, to.idle), (0, false, false));
        // A state it does not know.
        let to = shown(1, &mut o, 2, [843.43, 300.0, 299.48], 125, &CLEAR);
        near(to, [0.0; 4]);
        assert_eq!((o.state, to.pathing, to.idle), (2, false, true));
    }

    #[test]
    fn a_ship_slows_down_before_a_wall_and_backs_off() {
        let mut o = Orders::default();
        // The wall 70 m off its seat; not seen in the first 300 ticks.
        let wall = Walls { ahead: Some(69.626), below: None };
        near(shown(1, &mut o, 1, [843.43, 300.0, 299.48], 300, &wall), [0.272_088, 1.0, 0.0, 0.0]);
        near(shown(1, &mut o, 1, [843.43, 300.0, 299.48], 301, &wall), [0.272_088, 0.227_175, 0.0, 0.0]);
        near(shown(1, &mut o, 1, [443.43, 250.0, 299.48], 325, &wall), [-0.297_815, 0.227_175, 0.0, 0.0]);
        let wall = Walls { ahead: Some(39.6), below: None };
        near(shown(1, &mut o, 1, [443.43, 250.0, 299.48], 370, &wall), [0.0, -1.0, 0.0, 0.0]);
    }

    #[test]
    fn a_helicopter_travels_and_sets_down() {
        let mut o = Orders::default();
        near(shown(2, &mut o, 1, [1043.43, 200.0, -100.52], 15, &CLEAR), [0.0, 0.75, 0.259_287, -0.231_539]);
        near(shown(2, &mut o, 1, [403.43, 280.0, -220.52], 45, &CLEAR), [0.0, 0.234_389, 0.375_708, 0.852_850]);
        near(shown(2, &mut o, 2, [353.43, 253.0, -195.52], 75, &CLEAR), [0.653_463, 0.657_706, 0.0, 0.374_712]);
        near(shown(2, &mut o, 2, [346.43, 249.0, -198.52], 105, &CLEAR), [0.192_581, 0.287_538, 0.0, 0.016_530]);
        near(shown(2, &mut o, 2, [443.43, 270.0, -250.52], 125, &CLEAR), [0.993_177, -0.090_362, 0.163_369, 0.073_721]);
        // Walls ahead and below: slower, and up over the one below.
        let walls = Walls { ahead: Some(69.626), below: Some(75.0) };
        near(shown(2, &mut o, 1, [1043.43, 200.0, -100.52], 325, &walls), [0.0, 0.227_175, 0.259_287, 1.0]);
    }

    #[test]
    fn a_helicopter_attacks_from_afar_and_turns_away_when_over_its_prey() {
        let mut o = Orders::default();
        near(shown(2, &mut o, 3, [1843.43, 250.0, 99.48], 145, &CLEAR), [1.0, 0.75, 1.0, 0.768_461]);
        assert_eq!(o.step, 1);
        near(shown(2, &mut o, 3, [1243.43, 220.0, -0.52], 165, &CLEAR), [1.0, 0.75, 1.0, 0.168_461]);
        near(shown(2, &mut o, 3, [643.43, 100.0, -0.52], 185, &CLEAR), [1.0, 0.75, 1.0, -1.0]);
        assert_eq!(o.step, 2);
        let to = shown(2, &mut o, 3, [443.43, 230.0, 29.48], 205, &CLEAR);
        near(to, [0.231_331, 0.75, 0.085_781, 0.368_461]);
        near(shown(2, &mut o, 3, [353.43, 150.0, -180.52], 225, &CLEAR), [-1.0, 0.75, -1.0, -1.0]);
        assert_eq!((o.step, o.loiter), (0, [0.0; 2]));
        // Then a kilometre off, whichever way.
        shown(2, &mut o, 3, [353.43, 150.0, -180.52], 226, &CLEAR);
        assert!(((o.loiter[0].powi(2) + o.loiter[1].powi(2)).sqrt() - 1.0).abs() < 1e-6 && o.step == 0);
    }

    #[test]
    fn a_plane_travels_and_attacks() {
        let mut o = Orders::default();
        near(shown(3, &mut o, 1, [1043.43, 200.0, 99.48], 15, &CLEAR), [0.348_873, 0.046_308, 0.5, 1.0]);
        near(shown(3, &mut o, 1, [283.43, 280.0, 19.48], 45, &CLEAR), [-0.151_127, -0.273_693, -0.5, 1.0]);
        near(shown(3, &mut o, 2, [1843.43, 280.0, 299.48], 75, &CLEAR), [1.0, -0.444_928, 0.0, 1.0]);
        assert_eq!(o.step, 1);
        near(shown(3, &mut o, 2, [943.43, 220.0, 699.48], 105, &CLEAR), [0.099_999, -0.597_246, 0.0, 1.0]);
        near(shown(3, &mut o, 2, [643.43, 230.0, 199.48], 125, &CLEAR), [0.0, -1.0, 1.0, 1.0]);
        assert_eq!(o.step, 2);
        near(shown(3, &mut o, 2, [643.43, 230.0, 199.48], 126, &CLEAR), [0.0, -0.030_828, 1.0, 1.0]);
        near(shown(3, &mut o, 2, [543.43, 190.0, 439.48], 145, &CLEAR), [0.0, -0.038_305, 0.144_863, 1.0]);
        near(shown(3, &mut o, 2, [353.43, 245.0, 19.48], 225, &CLEAR), [0.099_999, 0.056_047, 0.0, 1.0]);
        // Over a wall below it only pulls up.
        let walls = Walls { ahead: None, below: Some(50.0) };
        near(shown(3, &mut o, 1, [1043.43, 200.0, 99.48], 325, &walls), [0.348_873, -1.0, 0.5, 1.0]);
    }

    #[test]
    fn a_seat_without_orders_lets_its_gun_come_to_rest() {
        let barrel = Barrel { at: [0.0; 3], along: [0.0, 0.0, 1.0], kind: 0 };
        let mut rand = || 0;
        let ray = |_, _| Vec::new();
        let mut senses = Senses { ray: &ray, rand: &mut rand, character: None, vehicle: None };
        let mut o = Orders::default();
        let to = drive(4, &mut o, &craft(4, 20), [0.5, -0.0005], Some(&barrel), &mut senses);
        assert_eq!(to.axes, [0.499, 0.0, 0.0, 0.0]);
        assert!(!to.pathing && !to.idle);
    }

    #[test]
    fn a_change_of_a_switch_is_told_and_one_of_an_axis_is_not() {
        let mut seat = super::super::seat::SeatInput::default();
        let on = Controls { axes: [2.0, 0.5, 0.0, 0.0], pathing: true, ..Controls::default() };
        assert!(on.into_seat(&mut seat));
        assert_eq!((seat.axis_input[..2].to_vec(), seat.key_in, seat.direct), (vec![1.0, 0.5], 1, true));
        assert!(!Controls { axes: [0.0; 4], ..on }.into_seat(&mut seat));
        assert!(Controls { trigger: true, ..on }.into_seat(&mut seat));
    }
}
