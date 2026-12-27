//! Doors and hatches whose leaf moves (classes 13, 29, 50, 51): a box of
//! its own in the world, on a slider or a hinge to the vehicle's body,
//! driven by its motor toward open or shut (`reference/notes/joints.md`,
//! 2.7).
//!
//! Read in IDA for this (v1.15.26):
//!
//! * sliding (13 `door`, `hatch`; 51 `door_manual`,
//!   `door_manual_sliding_small`), creation `sub_1402E9CF0`: a box of half
//!   extents `door_size * 0.125`, turned as the component, at
//!   `P + 0.25 n R z` with `P = 0.25 vp - com` and
//!   `n = round(door_flipped ? lower : -lower)`; a slider between body and
//!   box with collisions between the two off, sliding along X of frame A
//!   `[rotY(pi/2) R, P]` - the component's -z - so that the box starts at
//!   the slider's place `0.25 * door_lower_limit`; limits
//!   `0.25 * (lower, upper)`;
//! * hinged (29 `door_dock_*`, 50 `door_manual_large/small`), creation
//!   `sub_1402EB880`: a box of half extents `door_size * 0.125` in the
//!   component's directions at `P`, a hinge about the component's x
//!   through `P + R * constraint_pos_parent`, limits 0 to pi/2;
//! * the ticks: class 13 `sub_1402EA750` - its "Open/Close" input (or
//!   damage) opens; the slider's motor drives at 1 m/s toward open or shut
//!   (`open != door_flipped` is toward the upper limit) with
//!   `10000 N * power`; class 51 `sub_1402F0110` - the same, driven by
//!   `is_open`, which players set by hand (request 86 `set_manual_door`),
//!   with 10000 N whatever the power; classes 29 (`sub_1402ECDD0`, vtable
//!   0x140999418) and 50 (`sub_1402EF750`, vtable 0x1409AA010) drive their
//!   hinge at 1 rad/s with an impulse of `100 * power` and 100
//!   (0x1402ECFB4, 0x1402EF8C7) [D];
//! * what a door draws: classes 13 and 29 take 0.001 from their electric
//!   slot each tick their leaf is between 0.1 and 0.9 of the way
//!   (0x1402EA8DA, 0x1402ED001) [D]; the doors moved by hand draw nothing;
//! * how far it is open, `frac`: sliding `(x - 0.25 lower) / (0.25 (upper -
//!   lower))`, hinged `angle / (pi / 2)`; the hull counts the door as open
//!   to water when `frac > 0.1` (`frac < 0.9` for a flipped sliding door),
//!   written to the door record of the hull (`[comp+752]+122`).
//!
//! The box weighs 10 kg (note 2.7) and is no part of the vehicle's mass
//! rule.

use crate::joint::Command;

/// The classes.
pub const CLASS_DOOR: u32 = 13;
pub const CLASS_DOCK: u32 = 29;
pub const CLASS_MANUAL_HINGED: u32 = 50;
pub const CLASS_MANUAL_SLIDING: u32 = 51;

/// What a leaf weighs: the mass argument (`xmm3`) of the box's creation
/// `sub_1400F5670` in `sub_1402E9CF0` is `dword_1409ADE9C`, 10.0
/// (0x1402E9F6D) [D].
pub const LEAF_MASS: f32 = 10.0;
/// How fast the motor drives a sliding leaf (m/s) and a hinged one
/// (rad/s), and how strongly: a force in N, an impulse a sub-step.
pub const SLIDE_SPEED: f32 = 1.0;
pub const SLIDE_FORCE: f32 = 10000.0;
pub const HINGE_SPEED: f32 = 1.0;
/// The hinge motor's impulse: `sub_1400F9600(.., 1, power * 100, +-1)`
/// in the ticks of classes 29 and 50 (0x1402ECFB4, 0x1402EF8C7) [D].
pub const HINGE_IMPULSE: f32 = 100.0;
/// What a door whose motor runs on electricity (13, 29) draws each tick
/// while its leaf is on its way (0x1402EA8DA, 0x1402ED001) [D].
pub const MOVING_DRAW: f32 = 0.001;
/// Where a hinged leaf stops: shut at 0, open at a quarter turn.
pub const HINGE_OPEN: f32 = std::f32::consts::FRAC_PI_2;
/// The share of the way open beyond which a door lets water through
/// (and short of which a flipped one does).
pub const WATER_OPEN: f32 = 0.1;
pub const WATER_OPEN_FLIPPED: f32 = 0.9;

/// What a door's definition says of its leaf.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attributes {
    /// `<door_size>`, in cells.
    pub size: [f32; 3],
    /// `door_lower_limit`, `door_upper_limit`, in cells; `door_flipped`.
    pub lower: f32,
    pub upper: f32,
    pub flipped: bool,
    /// A winch's `cable_length`, in metres (`def+876`): not of a door,
    /// but read with these.
    pub cable_length: f32,
}

impl Default for Attributes {
    fn default() -> Self {
        Attributes { size: [0.0; 3], lower: -1.0, upper: 1.0, flipped: false, cable_length: 0.0 }
    }
}

impl Attributes {
    pub fn read(&mut self, path: &[&str], tag: &crate::xml::Tag) {
        let number = |name: &str| tag.get(name).and_then(|t| t.trim().parse::<f32>().ok()).filter(|v| v.is_finite());
        match (path, tag.name) {
            ([], "definition") => {
                if let Some(v) = number("door_lower_limit") {
                    self.lower = v;
                }
                if let Some(v) = number("door_upper_limit") {
                    self.upper = v;
                }
                if let Some(v) = number("cable_length") {
                    self.cable_length = v;
                }
                self.flipped = tag.get("door_flipped") == Some("true");
            }
            (["definition"], "door_size") => {
                self.size = [tag.get("x"), tag.get("y"), tag.get("z")].map(|v| v.and_then(|t| t.trim().parse::<f32>().ok()).filter(|v| v.is_finite()).unwrap_or(0.0));
            }
            _ => {}
        }
    }
}

/// How a door's leaf moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Motion {
    Slider,
    Hinge,
}

/// What drives a door toward open.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Drive {
    /// Its "Open/Close" input, with the power of its electric node
    /// (classes 13, 29).
    Input,
    /// Its `is_open`, set by a player's hand (classes 50, 51).
    Hand,
}

/// A door as built, in metres and directions of the vehicle's grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    pub class: u32,
    pub motion: Motion,
    pub drive: Drive,
    /// The leaf: its middle as built (shut), its axes (the component's x,
    /// y, z) and half its size along each.
    pub centre: [f32; 3],
    pub box_axes: [[f32; 3]; 3],
    pub half: [f32; 3],
    /// The joint's frame on the body: origin and X, Y, Z. A slider slides
    /// along X, a hinge turns about Z.
    pub origin: [f32; 3],
    pub axes: [[f32; 3]; 3],
    /// Where the joint stops, in the original's sense: metres along X, or
    /// Bullet's hinge angle.
    pub limits: [f32; 2],
    pub flipped: bool,
}

/// What a door keeps: its state's `is_on` (what the motor drives toward:
/// open), `is_open` (the hand's), and what the world read back.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    pub is_on: bool,
    pub is_open: bool,
    /// The joint's place: the slider's metres, the hinge's angle.
    pub reading: f64,
    pub command: Command,
    /// The motor's command changed: the leaf is to be roused.
    pub wake: bool,
}

impl Params {
    /// The leaf of a door component, or None for a component that is no
    /// door with a leaf, or whose leaf has no size.
    pub fn of(kind: &crate::definition::ComponentDefinition, component: &crate::blueprint::ComponentPlan) -> Option<Params> {
        let (motion, drive) = match kind.class {
            CLASS_DOOR => (Motion::Slider, Drive::Input),
            CLASS_MANUAL_SLIDING => (Motion::Slider, Drive::Hand),
            CLASS_DOCK => (Motion::Hinge, Drive::Input),
            CLASS_MANUAL_HINGED => (Motion::Hinge, Drive::Hand),
            _ => return None,
        };
        let a = &kind.moving;
        if a.size.iter().any(|v| *v <= 0.0) {
            return None;
        }
        // The component's rotation without its mirroring: the original
        // turns the leaf by `comp+48` (UNVERIFIED for mirrored doors).
        let r = component.rotation.map(|v| v as f32);
        let (x, y, z) = ([r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]);
        let neg = |v: [f32; 3]| v.map(|c| -c);
        let p = component.position.map(|v| v as f32 * crate::definition::VOXEL);
        let half = a.size.map(|v| v * 0.125);
        // `rotY(pi/2)` before R: X is -z, Y is y, Z is x.
        let axes = [neg(z), y, x];
        Some(match motion {
            Motion::Slider => {
                let n = (if a.flipped { a.lower } else { -a.lower } + 0.5).floor();
                Params {
                    class: kind.class,
                    motion,
                    drive,
                    centre: [0, 1, 2].map(|i| p[i] + 0.25 * n * z[i]),
                    box_axes: [x, y, z],
                    half,
                    origin: p,
                    axes,
                    limits: [0.25 * a.lower, 0.25 * a.upper],
                    flipped: a.flipped,
                }
            }
            Motion::Hinge => {
                let pivot = kind.drive.constraint_pos_parent;
                let at = [0, 1, 2].map(|i| p[i] + pivot[0] * x[i] + pivot[1] * y[i] + pivot[2] * z[i]);
                Params {
                    class: kind.class,
                    motion,
                    drive,
                    centre: p,
                    box_axes: [x, y, z],
                    half,
                    origin: at,
                    axes,
                    limits: [0.0, HINGE_OPEN],
                    flipped: false,
                }
            }
        })
    }

    /// How far the leaf is open, 0 shut to 1 open, at a reading of its
    /// joint (`frac` of the ticks).
    pub fn share(&self, reading: f64) -> f32 {
        let span = self.limits[1] - self.limits[0];
        if span <= 0.0 {
            return 0.0;
        }
        ((reading as f32 - self.limits[0]) / span).clamp(0.0, 1.0)
    }
}

/// A door's tick: what drives it open (`input` for classes 13 and 29,
/// `is_open` for those moved by hand) and the power its electric node
/// has; what the motor is told.
pub fn tick(p: &Params, s: &mut State, input: bool, power: f32) -> Command {
    let open = match p.drive {
        Drive::Input => input,
        Drive::Hand => s.is_open,
    };
    if p.drive == Drive::Input {
        s.wake |= s.is_on != open;
        s.is_on = open;
    } else {
        // The "Lock" input of a door moved by hand.
        s.is_on = input;
    }
    // `power` goes to the motor as it is: the original passes `level *
    // 10000` (class 13, 0x1402EA810/0x1402EA848) and `level * 100` (class
    // 29, 0x1402ECFB4) unbounded, `level` being the slot's
    // `max(0, (300 - emp) / 300) * ratio`, or 1 with infinite batteries.
    let command = match p.motion {
        Motion::Slider => {
            let toward_upper = open != p.flipped;
            let strength = if p.drive == Drive::Input { SLIDE_FORCE * power } else { SLIDE_FORCE };
            Command { on: true, strength, target: if toward_upper { SLIDE_SPEED } else { -SLIDE_SPEED } }
        }
        Motion::Hinge => {
            let strength = if p.drive == Drive::Input { HINGE_IMPULSE * power } else { HINGE_IMPULSE };
            Command { on: true, strength, target: if open { HINGE_SPEED } else { -HINGE_SPEED } }
        }
    };
    s.wake |= command != s.command;
    s.command = command;
    command
}

/// What a door draws from its electric slot in its tick, after its motor
/// was told: [`MOVING_DRAW`] for a door driven by its input (13, 29)
/// whose leaf is not within a tenth of either end - `!(frac <= 0.1 ||
/// frac >= 0.9)` of the unbounded share (0x1402EA8C5, 0x1402ECFF1), so a
/// share that is no number draws too - and nothing otherwise.
pub fn draw(p: &Params, s: &State) -> f32 {
    if p.drive != Drive::Input {
        return 0.0;
    }
    let span = p.limits[1] - p.limits[0];
    let frac = (s.reading as f32 - p.limits[0]) / span;
    if frac <= WATER_OPEN || frac >= WATER_OPEN_FLIPPED {
        0.0
    } else {
        MOVING_DRAW
    }
}

/// Whether the door lets water through now, as the original tells its
/// hull.
pub fn open_to_water(p: &Params, s: &State) -> bool {
    let frac = p.share(s.reading);
    if p.motion == Motion::Slider && p.flipped {
        frac < WATER_OPEN_FLIPPED
    } else {
        frac > WATER_OPEN
    }
}

/// Whether the leaf is still well on its way to the end its motor drives
/// it to. Near that end it is left to the world (which goes on driving it
/// as told): a leaf held a little short of its stop by the joint's give
/// would otherwise keep its vehicle's logic ticking.
pub fn is_moving(p: &Params, s: &State) -> bool {
    let frac = p.share(s.reading);
    let toward_upper = s.command.target > 0.0;
    if toward_upper { frac < 0.9 } else { frac > 0.1 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::ComponentDefinition;

    #[test]
    fn a_sliding_door_starts_shut_and_is_driven_open() {
        let mut kind = ComponentDefinition { class: CLASS_MANUAL_SLIDING, mass: 20.0, ..Default::default() };
        kind.moving = Attributes { size: [0.5, 2.9, 2.9], lower: -2.0, upper: 0.9, flipped: false, cable_length: 0.0 };
        let plan = crate::blueprint::Blueprint::parse(
            "<vehicle><bodies><body><components><c d=\"d\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\"/></o></c></components></body></bodies></vehicle>",
        )
        .unwrap();
        let p = Params::of(&kind, &plan.bodies[0].components[0]).unwrap();
        // Two cells along z from its origin, the slider at its lower end.
        assert_eq!(p.centre, [0.5, 0.0, 0.5]);
        let x = [0, 1, 2].map(|i| p.centre[i] - p.origin[i]);
        let along: f32 = (0..3).map(|i| x[i] * p.axes[0][i]).sum();
        assert_eq!((along, p.limits), (-0.5, [-0.5, 0.225]));
        assert_eq!(p.share(-0.5), 0.0);
        let mut s = State::default();
        // Shut: driven toward the lower end; opened by hand: the upper.
        assert_eq!(tick(&p, &mut s, false, 1.0).target, -1.0);
        s.is_open = true;
        let c = tick(&p, &mut s, false, 0.0);
        assert_eq!((c.target, c.strength), (1.0, 10000.0));
        s.reading = 0.2;
        assert!(open_to_water(&p, &s) && (p.share(0.2) - 0.7 / 0.725).abs() < 1e-5);
        // Moved by hand: it draws nothing on its way.
        s.reading = -0.1;
        assert_eq!(draw(&p, &s), 0.0);
    }

    /// Classes 13 and 29 draw 0.001 while the leaf is between a tenth and
    /// nine tenths of the way (0x1402EA8C5, 0x1402ECFF1).
    #[test]
    fn a_powered_door_draws_while_it_moves() {
        let p = Params {
            class: CLASS_DOOR,
            motion: Motion::Slider,
            drive: Drive::Input,
            centre: [0.0; 3],
            box_axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            half: [0.1; 3],
            origin: [0.0; 3],
            axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            limits: [0.0, 1.0],
            flipped: false,
        };
        let at = |reading: f64| draw(&p, &State { reading, ..State::default() });
        assert_eq!((at(0.0), at(0.1), at(0.5), at(0.9), at(1.2)), (0.0, 0.0, MOVING_DRAW, 0.0, 0.0));
        assert_eq!(at(f64::NAN), MOVING_DRAW);
        let hinge = Params { class: CLASS_DOCK, motion: Motion::Hinge, limits: [0.0, HINGE_OPEN], ..p };
        assert_eq!(draw(&hinge, &State { reading: 0.5, ..State::default() }), MOVING_DRAW);
    }
}
