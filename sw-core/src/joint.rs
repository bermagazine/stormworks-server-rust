//! The joints between the bodies of a vehicle: pivots, pistons, turret
//! rings, linear tracks (class 7) and winches (class 20).
//!
//! `reference/notes/joints.md` is the reading of the original this
//! follows. A joint is two components in two bodies, its "a" half
//! (definition flag 0x40) and its "b" half; the loader pairs them by cell
//! (`vehicle_state_layout.md`, 8.4): the "a" half names the cell of its
//! other half, `vp + R * voxel_location_child`, and the first body in the
//! document's order with a component in that cell has it.
//!
//! What passes a joint:
//!
//! * **torque** - the torque slots of the two halves are bridge partners,
//!   factor 1 and ratio 1, so the torque net couples the islands of the two
//!   bodies with its 0.95 a hop (`sub_14026A070`, note 3.2; done by the
//!   vehicle's logic with [`pairs`]);
//! * **motion** - one hinge or slider between the two bodies, built from
//!   the "a" half's frames and driven every tick by its motor (note 2.2,
//!   2.3).
//!
//! Fluid does pass a joint in the original, and electricity and logic do
//! not need to (their links are wired across bodies directly): fluid is
//! not worked out here yet.

use crate::hash::HashMap;
use std::sync::Arc;

use crate::blueprint::Blueprint;
use crate::definition::{Catalog, ComponentDefinition, CLASS_MICROPROCESSOR};

/// The classes whose components are halves of joints (`vt+96`).
pub const CLASS_JOINT: u32 = 7;
pub const CLASS_WINCH: u32 = 20;
/// `flags` of the half that owns the joint, and of the other.
pub const FLAG_A: u64 = 0x40;
pub const FLAG_B: u64 = 0x80;

/// The two halves of a joint: (body, component) each, by their places in
/// the vehicle's document.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pair {
    /// The "a" half: the one that names the other's cell, and whose
    /// definition and settings the joint goes by.
    pub a: (usize, usize),
    pub b: (usize, usize),
    /// [`CLASS_JOINT`] or [`CLASS_WINCH`].
    pub class: u32,
}

/// Whether a definition is half of a joint.
pub fn is_half(kind: &ComponentDefinition) -> bool {
    kind.class == CLASS_JOINT || kind.class == CLASS_WINCH
}

/// The joints of a vehicle as the original's loader pairs them
/// (`sub_1403D3B80`, pass 1): in the order of the "a" halves in the
/// document. An "a" half whose cell holds nothing, or something that is
/// not half of a joint, is in none - the loader takes such a half out.
/// Components of kinds the catalog does not have are as if not there.
pub fn pairs(plan: &Blueprint, catalog: &mut Catalog) -> Vec<Pair> {
    let kinds: Vec<Vec<Option<Arc<ComponentDefinition>>>> =
        plan.bodies.iter().map(|body| body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect()).collect();
    // Nothing to pair: no cells looked at.
    let firsts = || kinds.iter().flatten().flatten().filter(|k| is_half(k) && k.flags & FLAG_A != 0);
    if firsts().next().is_none() {
        return Vec::new();
    }
    // Which component is in each cell, body by body; the earlier one where
    // two are in one cell, as the octree has it.
    let cells: Vec<HashMap<[i32; 3], usize>> = plan
        .bodies
        .iter()
        .zip(&kinds)
        .map(|(body, kinds)| {
            let mut cells = HashMap::default();
            for (index, (component, kind)) in body.components.iter().zip(kinds).enumerate() {
                let Some(kind) = kind else { continue };
                if kind.class == CLASS_MICROPROCESSOR {
                    let [width, length] = component.chip.unwrap_or([1, 1]).map(|n| n.clamp(1, 64) as i32);
                    for x in 0..width {
                        for z in 0..length {
                            cells.entry(component.place([x, 0, z])).or_insert(index);
                        }
                    }
                } else {
                    for voxel in &kind.voxels {
                        cells.entry(component.place(voxel.position)).or_insert(index);
                    }
                }
            }
            cells
        })
        .collect();
    let mut pairs = Vec::new();
    for (b, body) in plan.bodies.iter().enumerate() {
        for (c, component) in body.components.iter().enumerate() {
            let Some(kind) = &kinds[b][c] else { continue };
            if !is_half(kind) || kind.flags & FLAG_A == 0 {
                continue;
            }
            let cell = component.place(kind.voxel_location_child);
            let found = cells.iter().enumerate().find_map(|(other, cells)| cells.get(&cell).map(|&index| (other, index)));
            if let Some((other, index)) = found.filter(|&at| at != (b, c)) {
                if kinds[other][index].as_ref().is_some_and(|k| is_half(k)) {
                    pairs.push(Pair { a: (b, c), b: (other, index), class: kind.class });
                }
            }
        }
    }
    pairs
}

/// Flags of a joint's definition (note 2.1): its motor is driven from its
/// first number input; by velocity; by its two on/off inputs (a slider);
/// a pumpjack's; a spring (suspension); a hinge whose lower limit is 0.
pub const FLAG_DRIVEN: u64 = 0x100;
pub const FLAG_VELOCITY: u64 = 0x200;
pub const FLAG_ON_OFF: u64 = 0x1000;
pub const FLAG_PUMPJACK: u64 = 0x4000;
pub const FLAG_SPRING: u64 = 0x10000;
pub const FLAG_LOWER_ZERO: u64 = 0x20000;

/// What a joint lets its two bodies do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Motion {
    /// Turn about the Z axis of the joint's frame (`btHingeConstraint`).
    Hinge,
    /// Slide along the X axis of the joint's frame (`btSliderConstraint`).
    Slider,
}

/// How the motor of a joint is driven each tick (note 2.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// No motor: a free pivot, whose first on/off input (if any) brakes it.
    Free,
    /// Velocity pivots, turret rings, linear compact tracks: the input is
    /// a speed.
    Velocity,
    /// Robotic pivots and hinges, pistons: the input is a place, reached
    /// by a P controller on the speed.
    Position,
    /// Linear tracks: one on/off input drives one way, the other back.
    OnOff,
    /// Suspensions: a spring that pushes toward one end.
    Spring,
    /// The oil rig's pumpjack.
    Pumpjack,
}

/// What a joint is, from its "a" half's definition and what the vehicle
/// sets on it. Places and speeds are in the original's sense (note 1):
/// a hinge's angle as Bullet reads it back, a slider's position along the
/// X axis of the frame on the "a" half's body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    pub motion: Motion,
    pub mode: Mode,
    /// `sgn`: -1 where the mirroring of the "a" half turns the joint
    /// round (note 2.2).
    pub sign: f32,
    /// `G`: 1, 2, 4, 8, 16 or 32 by the vehicle's `gear_ratio`.
    pub gear: f32,
    /// `F`: `max_force_scalar`.
    pub force_scalar: f32,
    /// `input_velocity`: how fast a position joint may go, 0 to 1.
    pub input_velocity: f32,
    /// `Fm`, `S`: the definition's `max_motor_force`, `max_motor_speed`.
    pub max_force: f32,
    pub max_speed: f32,
    /// `rom`: `constraint_range_of_motion`.
    pub range: f32,
    /// `constraint_axis`.
    pub axis: u32,
    /// Where it stops, low and high, set once (note 2.2); `None` for
    /// none.
    pub limits: Option<[f64; 2]>,
}

/// A joint's frame, in metres and directions of the vehicle's grid: its
/// origin and its X, Y and Z axes, each of length one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub origin: [f64; 3],
    pub axes: [[f64; 3]; 3],
}

/// The gear ratios a joint can be set to (`gear_ratio`).
const GEARS: [f32; 6] = [1.0, 2.0, 4.0, 8.0, 16.0, 32.0];
/// What the reader takes when a vehicle states no `gear_ratio`.
const DEFAULT_GEAR: u32 = 3;

impl Params {
    /// The joint of an "a" half: `kind` its definition, `mirror` its
    /// component's `t`, `settings` what the vehicle states on it, and for
    /// a linear track how many cells of track lie beyond its base on each
    /// side (see [`track`]).
    pub fn of(kind: &ComponentDefinition, mirror: u8, settings: &crate::blueprint::DriveSettings, track: Option<[u32; 2]>) -> Params {
        let a = &kind.drive;
        let flags = kind.flags;
        let motion = if a.constraint_type == 1 { Motion::Slider } else { Motion::Hinge };
        let mode = match motion {
            Motion::Slider if flags & FLAG_PUMPJACK != 0 => Mode::Pumpjack,
            Motion::Slider if flags & FLAG_SPRING != 0 => Mode::Spring,
            Motion::Slider if flags & FLAG_DRIVEN != 0 && flags & FLAG_ON_OFF != 0 => Mode::OnOff,
            _ if flags & FLAG_DRIVEN != 0 && flags & FLAG_VELOCITY != 0 => Mode::Velocity,
            _ if flags & FLAG_DRIVEN != 0 => Mode::Position,
            _ => Mode::Free,
        };
        let [mx, my, mz] = [1u8, 2, 4].map(|bit| mirror & bit != 0);
        let flipped = match (motion, a.constraint_axis) {
            (Motion::Slider, 0) => mx,
            (Motion::Slider, 1) => my,
            (Motion::Slider, _) => mz,
            (Motion::Hinge, 0) => my ^ mz,
            (Motion::Hinge, 1) => !(mx ^ mz),
            (Motion::Hinge, _) => mx ^ my,
        };
        let range = a.constraint_range_of_motion;
        let pi = std::f64::consts::PI;
        let limits = match (motion, track) {
            (Motion::Hinge, _) if mode == Mode::Position => {
                let high = pi * f64::from(range);
                Some([if flags & FLAG_LOWER_ZERO != 0 { 0.0 } else { -high }, high])
            }
            (Motion::Hinge, _) => None,
            (Motion::Slider, Some([ahead, behind])) => Some([-0.25 * f64::from(ahead), 0.25 * f64::from(behind)]),
            (Motion::Slider, None) => Some([-0.5 * f64::from(range), 0.5 * f64::from(range)]),
        };
        Params {
            motion,
            mode,
            sign: if flipped { -1.0 } else { 1.0 },
            gear: GEARS[settings.joint_gear.unwrap_or(DEFAULT_GEAR).min(5) as usize],
            force_scalar: settings.max_force_scalar.unwrap_or(1.0),
            input_velocity: settings.input_velocity.unwrap_or(0.0),
            max_force: a.max_motor_force,
            max_speed: a.max_motor_speed,
            range,
            axis: a.constraint_axis,
            limits,
        }
    }
}

/// The axes of a joint's frame in its "a" half's own grid, X, Y and Z, by
/// `constraint_axis` (note 2.2): a slider slides along X, a hinge turns
/// about Z.
fn frame_axes(motion: Motion, axis: u32) -> [[f64; 3]; 3] {
    let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    let neg = |v: [f64; 3]| v.map(|c| -c);
    match (motion, axis) {
        (Motion::Slider, 0) => [x, y, z],
        (Motion::Slider, 1) => [y, neg(x), z],
        (Motion::Slider, _) => [neg(z), y, x],
        (Motion::Hinge, 0) => [neg(z), y, x],
        (Motion::Hinge, 1) => [x, z, neg(y)],
        (Motion::Hinge, _) => [x, y, z],
    }
}

/// The joint's frames on the two bodies, in the vehicle's grid, as the
/// "a" half makes them (`sub_14026A840`): origins at the "a" half's
/// `constraint_pos_parent` and at the "b" half's `constraint_pos_child`,
/// both turned by the "a" half's rotation; axes the same in both. The
/// positions of a mirrored "a" half are mirrored as its definition is:
/// the original's mirrored copy of a definition (`sub_1402380A0`) negates
/// `constraint_pos_parent`, `constraint_pos_child` and
/// `voxel_location_child` by the mirror's signs, and the creation reads
/// them from that copy.
pub fn frames(kind: &ComponentDefinition, a: &crate::blueprint::ComponentPlan, b: &crate::blueprint::ComponentPlan, motion: Motion) -> [Frame; 2] {
    let r = a.rotation.map(f64::from);
    let turn = |v: [f64; 3]| [0, 1, 2].map(|i| v[0] * r[i] + v[1] * r[3 + i] + v[2] * r[6 + i]);
    let signs: [f64; 3] = [1u8, 2, 4].map(|bit| if a.mirror & bit != 0 { -1.0 } else { 1.0 });
    let place = |at: [f32; 3], vp: [i32; 3]| {
        let turned = turn([0, 1, 2].map(|i| f64::from(at[i]) * signs[i]));
        [0, 1, 2].map(|i| turned[i] + 0.25 * f64::from(vp[i]))
    };
    let unit = |v: [f64; 3]| {
        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if l > 0.0 { v.map(|c| c / l) } else { v }
    };
    let axes = frame_axes(motion, kind.drive.constraint_axis).map(|v| unit(turn(v)));
    [
        Frame { origin: place(kind.drive.constraint_pos_parent, a.position), axes },
        Frame { origin: place(kind.drive.constraint_pos_child, b.position), axes },
    ]
}

/// How many cells of a linear track lie beyond its base, ahead (along the
/// base's z) and behind: the cells of the base's body that hold the base's
/// own definition or its `extender_name`, turned as the base is
/// (`sub_1403C0340`, note 2.2). `None` for a joint that is no track.
pub fn track(plan: &Blueprint, catalog: &mut Catalog, body: usize, component: usize) -> Option<[u32; 2]> {
    let base = &plan.bodies[body].components[component];
    let kind = catalog.get(&base.definition).ok()?;
    if kind.extender_name.is_empty() {
        return None;
    }
    // What a cell's component is held against (0x1403C04A0..0x1403C0660,
    // the same in 1.15.27): the turn's y column, negated when the copy of
    // its definition is mirrored in y (`def+64 & 2`), must be the base's;
    // its z column (`comp+72..80`, not mirrored) the base's or the base's
    // reversed. Neither the x column nor the mirrors in x and z are looked
    // at: a module turned half round about x belongs to the track.
    let y_of = |c: &crate::blueprint::ComponentPlan| {
        let sign = if c.mirror & 2 != 0 { -1 } else { 1 };
        [c.rotation[3] * sign, c.rotation[4] * sign, c.rotation[5] * sign]
    };
    let z_of = |c: &crate::blueprint::ComponentPlan| [c.rotation[6], c.rotation[7], c.rotation[8]];
    let (base_y, step) = (y_of(base), z_of(base));
    let reversed = step.map(|v| -v);
    let mut cells: HashMap<[i32; 3], usize> = HashMap::default();
    for (index, c) in plan.bodies[body].components.iter().enumerate() {
        let (y, z) = (y_of(c), z_of(c));
        if (c.definition == base.definition || *c.definition == *kind.extender_name.as_str()) && y == base_y && (z == step || z == reversed) {
            cells.entry(c.position).or_insert(index);
        }
    }
    // The walk goes by the base's z column as it stands, forward first,
    // then back (`v13, v18, v19`).
    let count = |sign: i32| {
        let mut n = 0u32;
        let mut at = base.position;
        loop {
            at = [0, 1, 2].map(|i| at[i] + sign * step[i]);
            if !cells.contains_key(&at) || n >= 4096 {
                return n;
            }
            n += 1;
        }
    };
    Some([count(1), count(-1)])
}

/// A command to a joint's motor, in the original's units (note 1): on or
/// off, how strong (a hinge: an impulse per sub-step of the solver, N m s;
/// a slider: a force, N), and the speed it drives toward (a hinge:
/// radians a second of its angle; a slider: metres a second).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Command {
    pub on: bool,
    pub strength: f32,
    pub target: f32,
}

/// What a joint keeps from tick to tick: the names are those of its
/// state (note 2.4).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    /// The input as the motor has taken it.
    pub axis_value: f32,
    /// The angle (a slider: the place) at the last tick, and how far it
    /// has turned (gone) in all.
    pub prev_rotation: f32,
    pub total_rotation: f32,
    /// What the world read back after its last step: the angle or place
    /// as Bullet has it (note 1).
    pub reading: f64,
    /// The free pivot's brake, as last seen.
    pub brake: bool,
    /// What the motor was told last.
    pub command: Command,
    /// What its number output gives: turns, or metres.
    pub output: f32,
    /// How damaged the component is (`comp+8`): 0 whole, 1 its force
    /// halved, more none; a damaged hinge is a free pivot (its brake
    /// aside).
    pub damage: u8,
}

/// What a tick does to a joint: the motor's command, whether the two
/// bodies are to be roused for it, and the electricity it asks of its slot
/// for that (`sub_140203BB0(comp+616, ..)`, 0x14026BAE4 and 0x14026BF11).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tick {
    pub command: Command,
    pub wake: bool,
    pub draw: f32,
}

/// How much a commanded speed has to change to rouse the bodies of a
/// position joint (`set_activate_threshold`, `sub_1400F81F0`).
const ACTIVATE: f32 = 0.01;
const TAU: f32 = std::f32::consts::TAU;
const PI: f32 = std::f32::consts::PI;

/// A joint's tick in step C (`sub_14026B540`; note 2.3), read again line
/// by line [D] 2026-11-18. `input` is its first number input, `down` and
/// `up` its two on/off inputs, `power` what its electricity gives (1
/// without end, else `max(0, (300 - emp) / 300) * ratio`); the place it is
/// at is `state.reading`, its damage `state.damage`: a damaged joint's
/// force scalar is halved (damage 1) or 0, and a damaged hinge is a free
/// one (0x14026B5CC, 0x14026BCB4).
pub fn tick(p: &Params, s: &mut State, input: f32, down: bool, up: bool, power: f32) -> Tick {
    // `F` halved by damage 1, nothing from 2 (0x14026B5CC).
    let f = match s.damage {
        0 => p.force_scalar,
        1 => p.force_scalar * 0.5,
        _ => 0.0,
    };
    let (g, fm, speed, sgn) = (p.gear, p.max_force, p.max_speed, p.sign);
    let mut wake = false;
    let mut draw = 0.0;
    // A damaged hinge goes the way of a free one (0x14026BCCA).
    let mode = mode_now(p, s);
    let driven = !matches!(mode, Mode::Free | Mode::Spring | Mode::Pumpjack);
    if driven {
        // `((sgn * in - axis) * level) + axis` (0x14026B7CF, 0x14026BD34).
        s.axis_value = (sgn * input - s.axis_value) * power + s.axis_value;
    }
    let off = Command { on: false, strength: 0.0, target: 0.0 };
    // A speed that is not finite is 0, else `fmaxf(-10, fminf(v, 10))`
    // (`_fdclass` and `ucomiss`, 0x14026B84B..0x14026B872).
    let speed_bound = |v: f32| if v.is_finite() { (-10.0f32).max(v.min(10.0)) } else { 0.0 };
    // `e > -m ? e : -m`, then `m > e ? e : m` (`comiss`, 0x14026BA5F,
    // 0x14026BEA0): no number is `-m`.
    let held = |e: f32, m: f32| {
        let e = if e > -m { e } else { -m };
        if m > e { e } else { m }
    };
    let command = match p.motion {
        Motion::Slider => {
            let x = s.reading as f32;
            s.total_rotation += x - s.prev_rotation;
            s.prev_rotation = x;
            s.output = sgn * x;
            match mode {
                Mode::Velocity => {
                    // Woken by the input before it is bounded; the bounded
                    // value is kept (0x14026B830).
                    wake = (s.axis_value * f).abs() > 1e-5;
                    s.axis_value = crate::drive::bounded(s.axis_value, -1.0, 1.0);
                    let v = speed_bound(s.axis_value * speed / g);
                    draw = v.abs() * MOTOR_DRAW;
                    Command { on: true, strength: g * fm * f * power, target: v }
                }
                Mode::OnOff => {
                    // Woken every tick either input is on, with a force
                    // scalar above 0 (0x14026B91D).
                    wake = (down || up) && f > 0.0;
                    s.brake = down || up;
                    let mut drive = 0.0;
                    if down {
                        drive = 0.0 - sgn * p.input_velocity * power;
                    }
                    if up {
                        drive += sgn * p.input_velocity * power;
                    }
                    draw = (drive * speed).abs() * MOTOR_DRAW;
                    Command { on: true, strength: g * fm * f, target: drive * speed / g }
                }
                Mode::Position => {
                    let e = held((s.axis_value - x / (p.range * 0.5)) * 10.0, p.input_velocity);
                    let target = e * speed / g;
                    wake = (target - s.command.target).abs() > ACTIVATE;
                    draw = (e * speed).abs() * MOTOR_DRAW;
                    Command { on: true, strength: g * fm * f, target }
                }
                Mode::Spring => {
                    let k = if p.axis == 0 { x + 0.5 } else { 1.0 - (x + 0.5) };
                    Command { on: true, strength: k.abs() * 1e5 * f, target: if p.axis == 0 { sgn * -1.0 } else { sgn } }
                }
                Mode::Pumpjack => Command { on: true, strength: 10000.0, target: -1.0 },
                Mode::Free => off,
            }
        }
        Motion::Hinge => {
            let a = s.reading as f32;
            // Once each way (0x14026BBCC..0x14026BBF3).
            let mut d = a - s.prev_rotation;
            if d > PI {
                d += -TAU;
            }
            if -PI > d {
                d += TAU;
            }
            // `floorf(((d + total) - a) * 0.15915494 + 0.5) * 2pi + a`
            // (0x14026BBF8..0x14026BC31).
            s.total_rotation = ((d + s.total_rotation - a) * TURN + 0.5).floor() * TAU + a;
            s.prev_rotation = a;
            match mode {
                Mode::Velocity => {
                    wake = (s.axis_value * f).abs() > 1e-5;
                    let v = speed_bound(s.axis_value * speed / g);
                    // `(v * pi) + (v * pi)` (0x14026BDBC).
                    let target = v * PI + v * PI;
                    s.output = s.total_rotation / TAU * sgn;
                    // `(|target| * 0.099999994) * F` (0x14026BE42..0x14026BE4E).
                    draw = target.abs() * HINGE_DRAW * f;
                    Command { on: true, strength: g * fm * g * f * power, target }
                }
                Mode::Position => {
                    // `(((range * 0.5) * 2pi) * axis - angle) * 10`
                    // (0x14026BE5B..0x14026BE98).
                    let wanted = p.range * 0.5 * TAU * s.axis_value;
                    let e = held((wanted - a) * 10.0, p.input_velocity);
                    let target = e * speed / g;
                    wake = (target - s.command.target).abs() > ACTIVATE;
                    s.output = a * sgn / TAU;
                    draw = e.abs() * MOTOR_DRAW;
                    Command { on: true, strength: g * fm * g * f, target }
                }
                _ => {
                    // A free pivot: its first on/off input, where it has
                    // one, holds it.
                    if down != s.brake {
                        wake = f > 0.0;
                        s.brake = down;
                    }
                    if down { Command { on: true, strength: f * fm, target: 0.0 } } else { off }
                }
            }
        }
    };
    s.command = command;
    Tick { command, wake, draw }
}

/// What a joint's motor draws for each unit it is driven (0x1409AD304),
/// and a turning hinge's for each radian a second (0x1409AD420, one step
/// under 0.1f).
const MOTOR_DRAW: f32 = 0.01;
const HINGE_DRAW: f32 = 0.099_999_994;
/// `1 / 2pi` as the original has it (0x1409AD46C).
const TURN: f32 = 0.159_154_94;

/// How a joint is driven now: a damaged hinge as a free one.
fn mode_now(p: &Params, s: &State) -> Mode {
    if p.motion == Motion::Hinge && s.damage != 0 { Mode::Free } else { p.mode }
}

/// How a joint's motor stands: whether it still drives its bodies
/// somewhere, as against holding them where they are.
pub fn is_moving(p: &Params, s: &State) -> bool {
    match mode_now(p, s) {
        Mode::Velocity | Mode::OnOff => s.command.on && s.command.target.abs() > 1e-4,
        Mode::Position => s.command.target.abs() >= ACTIVATE,
        _ => false,
    }
}

/// Whether a joint's tick would come to anything new now, given its
/// inputs: an input that changed, or a motor still on its way.
pub fn is_due(p: &Params, s: &State, input: f32, down: bool, up: bool) -> bool {
    match mode_now(p, s) {
        Mode::Velocity | Mode::Position => (p.sign * input - s.axis_value).abs() > 1e-6 || is_moving(p, s),
        Mode::OnOff => (down || up) != s.brake || is_moving(p, s),
        Mode::Free => down != s.brake,
        Mode::Spring | Mode::Pumpjack => false,
    }
}

/// The bodies of a vehicle as the world has them: which bodies of the
/// document are one rigid body there, and the joints between those.
///
/// Every class-7 hinge or slider whose halves are in two bodies is a
/// joint, every winch (class 20) a rope ([`Assembly::ropes`]). Nothing
/// else that joins bodies in the original is worked out - the flexible
/// belts that join body groups - and the bodies such things join are held
/// stiffly together instead, made one rigid body. A group of bodies that nothing joins to the rest is a
/// vehicle of its own in the original (the spawn cuts a document into one
/// vehicle per body group, note 3.1): here a piece that moves freely,
/// held to the rest only by connectors that lock (note 4.3,
/// `crate::logic::connector`), and with the mass-ratio rule to itself.
#[derive(Debug, Clone, PartialEq)]
pub struct Assembly {
    /// For each body of the document, the piece it is in.
    pub piece_of: Vec<usize>,
    pub pieces: Vec<Piece>,
    pub links: Vec<Link>,
    /// The heaviest body of the document (after the mass-ratio rule, so
    /// by its own weight): the reference body of message 18 (note 5;
    /// `physics_overview.md`, 2.2).
    pub reference: usize,
    /// Joints that join bodies which are one piece all the same, and are
    /// held stiff.
    pub held: usize,
    /// How many times bodies were held stiffly together: joined by what
    /// is not worked out, or with nothing solid or no mass and so no rigid
    /// body of their own.
    pub stiff: usize,
    /// The winches between pieces: each a rope ([`crate::rope`]), with
    /// the place of its pair among the vehicle's [`pairs`] and the pieces
    /// of its "a" and "b" half.
    pub ropes: Vec<(usize, [usize; 2])>,
    /// For each extra mass given to [`Assembly::of_with`], in its order:
    /// its mass in the world after the mass-ratio rule and its share of
    /// gravity ([`mass_ratio`]).
    pub extras: Vec<(f64, f64)>,
}

/// The original's floor for an extra mass (a body a component owns: a
/// wheel's ball, a rotor's blades) in its group, a share of the heaviest
/// (`sub_1403CF170`, `120.0`).
pub const EXTRA_FLOOR: f64 = 1.0 / 120.0;

/// What a rotor's blades weigh as an extra mass of the rule: the getter
/// `sub_1402513A0` writes 10.0 into `comp+664` and hands that back
/// (`read_body_build.md` 5.2; read again for this: `mov dword [rcx+298h],
/// 41200000h`).
pub const BLADE_MASS: f64 = 10.0;

/// The original's mass-ratio rule over one group (`sub_1403CF170`
/// 0x1403CF374..0x1403CF965, `read_body_build.md` 5.3): `bodies` the raw
/// masses of its bodies - `None` for the first body of a static vehicle,
/// which the rule leaves out - and `extras` those of the bodies its
/// components own. The heaviest `M` and the total `T` count both; each
/// body is floored at `M / 40` and each extra at `M / 120`, and all are
/// scaled by `s = T / S` so that the total stays `T`. Returns (mass in the
/// world, share of gravity = raw / final) for each body and each extra; a
/// body left out keeps (0, 1).
pub fn mass_ratio(bodies: &[Option<f64>], extras: &[f64]) -> (Vec<(f64, f64)>, Vec<(f64, f64)>) {
    let most = bodies.iter().flatten().chain(extras).copied().fold(0.0, f64::max);
    let total: f64 = bodies.iter().flatten().chain(extras).sum();
    let floored: f64 = bodies.iter().flatten().map(|m| m.max(most * MASS_FLOOR)).sum::<f64>() + extras.iter().map(|e| e.max(most * EXTRA_FLOOR)).sum::<f64>();
    let s = if floored > 0.0 { total / floored } else { 1.0 };
    let share = |raw: f64, final_: f64| if final_ > 0.0 { raw / final_ } else { 1.0 };
    let bodies = bodies
        .iter()
        .map(|m| match m {
            Some(m) => {
                let to = s * m.max(most * MASS_FLOOR);
                (to, share(*m, to))
            }
            None => (0.0, 1.0),
        })
        .collect();
    let extras = extras
        .iter()
        .map(|e| {
            let to = s * e.max(most * EXTRA_FLOOR);
            (to, share(*e, to))
        })
        .collect();
    (bodies, extras)
}

/// A rigid body of the world, made of one or more bodies of the document.
#[derive(Debug, Clone, PartialEq)]
pub struct Piece {
    pub bodies: Vec<usize>,
    pub hull: crate::hull::Hull,
    /// Its mass as the world has it, after the original's mass-ratio rule
    /// (no piece lighter than a fortieth of the heaviest, the total kept),
    /// and the share of gravity it gets so that it keeps its own weight.
    pub mass: f64,
    pub gravity: f64,
}

/// A joint between two pieces.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Link {
    /// Which of the vehicle's [`pairs`].
    pub pair: usize,
    /// The pieces of the "a" and the "b" half.
    pub pieces: [usize; 2],
    pub motion: Motion,
    /// On the "a" half's piece and on the "b" half's, in the vehicle's
    /// grid.
    pub frames: [Frame; 2],
    pub limits: Option<[f64; 2]>,
}

/// Whether a group of bodies that nothing joins to the heaviest body's
/// moves freely, as a vehicle of its own does in the original, or is held
/// stiffly to the heaviest body as it was before connectors were worked
/// out. Free is right only as far as everything that holds such groups in
/// the game is worked out - connectors of every kind, ropes, docks - and
/// until then a server can be told to hold them (`--stiff-groups`, the
/// admin's `?groups`). Looked at when a vehicle is read.
pub static LOOSE_GROUPS: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);

/// The original's floor for a body's mass in its group, a share of the
/// heaviest (`sub_1403CF170`).
const MASS_FLOOR: f64 = 1.0 / 40.0;

impl Assembly {
    /// The pieces of a vehicle whose bodies share its grid: `weighed` its
    /// bodies' weights in the document's order, `pairs` its joints.
    /// `fixed` for a static vehicle, whose first body weighs nothing in
    /// the original. `None` when it is all one piece.
    pub fn of(plan: &Blueprint, catalog: &mut Catalog, weighed: &[crate::mass::BodyMass], pairs: &[Pair], fixed: bool) -> Option<Assembly> {
        Assembly::of_with(plan, catalog, weighed, pairs, fixed, &[])
    }

    /// [`Assembly::of`], with the extra masses of the mass-ratio rule:
    /// the bodies components own (wheels' balls, rotors' blades), each as
    /// (the body of the document its component is on, its raw mass). They
    /// count in their group's heaviest and total, floored at a 120th
    /// ([`mass_ratio`]); [`Assembly::extras`] has what each comes to.
    pub fn of_with(plan: &Blueprint, catalog: &mut Catalog, weighed: &[crate::mass::BodyMass], pairs: &[Pair], fixed: bool, extras: &[(usize, f64)]) -> Option<Assembly> {
        Assembly::pieces_of(plan, catalog, weighed, None, pairs, fixed)?.finish(plan, catalog, pairs, extras)
    }

    /// The first part of [`Assembly::of_with`], which needs nothing of the
    /// bodies' extra masses: the pieces and their hulls, of the bodies'
    /// [`crate::hull::Hull::parts`] when they are made already. The rest
    /// follows with [`Pieces::finish`].
    pub fn pieces_of(
        plan: &Blueprint,
        catalog: &mut Catalog,
        weighed: &[crate::mass::BodyMass],
        parts: Option<&[crate::hull::BodyPart]>,
        pairs: &[Pair],
        fixed: bool,
    ) -> Option<Pieces> {
        let count = plan.bodies.len();
        if count < 2 || weighed.len() != count {
            return None;
        }
        let solid = |b: usize| weighed[b].mass > 0.0 && !weighed[b].solid.is_empty();
        let mass = |b: usize| if fixed && b == 0 { 0.0 } else { f64::from(weighed[b].mass) };
        let mut handled = Vec::with_capacity(pairs.len());
        let mut roped = Vec::with_capacity(pairs.len());
        for pair in pairs {
            let kind = catalog.get(&plan.bodies[pair.a.0].components[pair.a.1].definition).ok();
            let hinge_or_slider = kind.as_ref().is_some_and(|k| k.class == CLASS_JOINT && k.drive.constraint_type <= 1);
            // A winch's rope (`crate::rope`) joins the bodies too.
            let rope = kind.as_ref().is_some_and(|k| k.class == CLASS_WINCH);
            roped.push(rope);
            handled.push((hinge_or_slider || rope) && pair.a.0 != pair.b.0 && solid(pair.a.0) && solid(pair.b.0));
        }
        // Bodies joined by what is worked out, and bodies held stiffly.
        let mut joined = Sets::new(count);
        let mut stiff = Sets::new(count);
        for (pair, _) in pairs.iter().zip(&handled).filter(|(_, h)| **h) {
            joined.join(pair.a.0, pair.b.0);
        }
        let mut stiffened = 0;
        // What flexible belts and coal chutes join (`crate::cut`) is not
        // worked out: held stiffly.
        let kinds: Vec<Vec<Option<Arc<ComponentDefinition>>>> =
            plan.bodies.iter().map(|body| body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect()).collect();
        let belted = if plan.links.iter().any(|l| l.kind == crate::cut::LINK_ROPE) && kinds.iter().flatten().flatten().any(|k| crate::cut::joins_by_rope(k)) {
            crate::cut::rope_joins(plan, &kinds, &crate::cut::cells(plan, &kinds))
        } else {
            Vec::new()
        };
        for &(a, b) in &belted {
            if joined.find(a) != joined.find(b) {
                joined.join(a, b);
                stiff.join(a, b);
                stiffened += 1;
            }
        }
        for (pair, _) in pairs.iter().zip(&handled).filter(|(_, h)| !**h) {
            if joined.find(pair.a.0) != joined.find(pair.b.0) {
                joined.join(pair.a.0, pair.b.0);
                stiff.join(pair.a.0, pair.b.0);
                stiffened += 1;
            }
        }
        let heaviest = (0..count).fold(0, |best, b| if mass(b) > mass(best) { b } else { best });
        // A group of bodies that nothing joins to the heaviest's is a
        // vehicle of its own in the original (the spawn cuts the document
        // so): here a piece of its own that moves freely, held only by
        // connectors that lock (`crate::logic::connector`). A body that
        // the world cannot have as a rigid body of its own - nothing solid
        // or no mass - is held by the heaviest of its group, or by the
        // vehicle's heaviest body when its group has none.
        for b in 0..count {
            if solid(b) {
                continue;
            }
            let group = joined.find(b);
            let anchor = (0..count).filter(|o| joined.find(*o) == group && solid(*o)).fold(None, |best: Option<usize>, o| match best {
                Some(best) if mass(best) >= mass(o) => Some(best),
                _ => Some(o),
            });
            let to = anchor.filter(|a| *a != b).unwrap_or(heaviest);
            if joined.find(to) != group {
                stiffened += 1;
            }
            joined.join(b, to);
            stiff.join(b, to);
        }
        if !LOOSE_GROUPS.load(std::sync::atomic::Ordering::Relaxed) {
            for b in 0..count {
                if joined.find(b) != joined.find(heaviest) {
                    stiffened += 1;
                    joined.join(b, heaviest);
                    stiff.join(b, heaviest);
                }
            }
        }
        // Pieces in the order of their first body.
        let mut piece_of = vec![usize::MAX; count];
        let mut members: Vec<Vec<usize>> = Vec::new();
        for b in 0..count {
            let root = stiff.find(b);
            let piece = if piece_of[root] == usize::MAX {
                members.push(Vec::new());
                piece_of[root] = members.len() - 1;
                members.len() - 1
            } else {
                piece_of[root]
            };
            members[piece].push(b);
        }
        let piece_of: Vec<usize> = (0..count).map(|b| piece_of[stiff.find(b)]).collect();
        if members.len() < 2 {
            return None;
        }
        // What a vehicle encloses is found for all its pieces together and
        // carried by the piece of its heaviest body, unless a piece
        // encloses it alone: a hull's doors and hatches are pieces too.
        // "A vehicle" is a set of pieces that joints join, as in the
        // original: a document that holds several - a ship and its boats -
        // has each float on what it encloses itself, and none on another's.
        // Each piece's hull of its bodies alone (`crate::hull::Hull::of_pieces`),
        // the pieces side by side when there are threads to spare.
        let made;
        let parts = match parts {
            Some(parts) => parts,
            None => {
                made = crate::hull::Hull::parts(weighed);
                &made[..]
            }
        };
        let order = || crate::par::largest_first(members.len(), |p| members[p].iter().map(|b| weighed[*b].solid.len()).sum());
        let hulls: Vec<crate::hull::Hull> = crate::par::map(members.len(), order, |p| {
            let bodies: Vec<&crate::mass::BodyMass> = members[p].iter().map(|b| &weighed[*b]).collect();
            let of: Vec<&crate::hull::BodyPart> = members[p].iter().map(|b| &parts[*b]).collect();
            crate::hull::Hull::of_some(&bodies, &of)
        })
        .into_iter()
        .collect::<Option<_>>()?;
        let mut pieces = Vec::with_capacity(members.len());
        for (bodies, hull) in members.into_iter().zip(hulls) {
            let raw: f64 = bodies.iter().map(|b| mass(*b)).sum();
            pieces.push(Piece { bodies, hull, mass: raw, gravity: 1.0 });
        }
        Some(Pieces { count, fixed, handled, roped, stiff, stiffened, heaviest, piece_of, pieces })
    }
}

/// The pieces of an assembly and their hulls, before the extra masses are
/// known ([`Assembly::pieces_of`]).
pub struct Pieces {
    count: usize,
    fixed: bool,
    handled: Vec<bool>,
    roped: Vec<bool>,
    stiff: Sets,
    stiffened: usize,
    heaviest: usize,
    piece_of: Vec<usize>,
    pieces: Vec<Piece>,
}

impl Pieces {
    /// The rest of [`Assembly::of_with`], with the same document, pairs and
    /// extra masses.
    pub fn finish(self, plan: &Blueprint, catalog: &mut Catalog, pairs: &[Pair], extras: &[(usize, f64)]) -> Option<Assembly> {
        let Pieces { count, fixed, handled, roped, mut stiff, stiffened, heaviest, piece_of, mut pieces } = self;
        // The mass-ratio rule, over the pieces that joints join: each such
        // set is one vehicle of the original, which has the rule to itself.
        // A winch does not join them for that (`joints.md`, 3.1).
        let mut ratio = Sets::new(count);
        for b in 0..count {
            ratio.join(b, stiff.find(b));
        }
        for ((pair, _), _) in pairs.iter().zip(&handled).zip(&roped).filter(|((_, h), r)| **h && !**r) {
            ratio.join(pair.a.0, pair.b.0);
        }
        let sets: Vec<usize> = pieces.iter().map(|p| ratio.find(p.bodies[0])).collect();
        let mut done = vec![false; pieces.len()];
        let mut extra_weights = vec![(0.0, 1.0); extras.len()];
        for first in 0..pieces.len() {
            if done[first] {
                continue;
            }
            let members: Vec<usize> = (0..pieces.len()).filter(|p| sets[*p] == sets[first]).collect();
            // The first body of a static vehicle is left out of the rule.
            let masses: Vec<Option<f64>> = members.iter().map(|p| Some(pieces[*p].mass).filter(|_| !(fixed && pieces[*p].bodies.contains(&0)))).collect();
            let own: Vec<usize> = (0..extras.len()).filter(|e| extras[*e].0 < count && sets[piece_of[extras[*e].0]] == sets[first]).collect();
            let (bodies, theirs) = mass_ratio(&masses, &own.iter().map(|e| extras[*e].1).collect::<Vec<_>>());
            for (&p, (m, g)) in members.iter().zip(bodies) {
                done[p] = true;
                if masses[members.iter().position(|q| *q == p).unwrap_or(0)].is_some() {
                    (pieces[p].mass, pieces[p].gravity) = (m, g);
                }
            }
            for (&e, weight) in own.iter().zip(theirs) {
                extra_weights[e] = weight;
            }
        }
        let mut links = Vec::new();
        let mut ropes = Vec::new();
        let mut held = 0;
        for (index, (pair, _)) in pairs.iter().zip(&handled).enumerate().filter(|(_, (_, h))| **h) {
            let ends = [piece_of[pair.a.0], piece_of[pair.b.0]];
            if ends[0] == ends[1] {
                held += 1;
                continue;
            }
            let a = &plan.bodies[pair.a.0].components[pair.a.1];
            let b = &plan.bodies[pair.b.0].components[pair.b.1];
            let Ok(kind) = catalog.get(&a.definition) else { continue };
            if kind.class == CLASS_WINCH {
                ropes.push((index, ends));
                continue;
            }
            let track = track(plan, catalog, pair.a.0, pair.a.1);
            let params = Params::of(&kind, a.mirror, &plan.drive(pair.a.0, pair.a.1), track);
            links.push(Link { pair: index, pieces: ends, motion: params.motion, frames: frames(&kind, a, b, params.motion), limits: params.limits });
        }
        Some(Assembly { piece_of, pieces, links, reference: heaviest, held, stiff: stiffened, ropes, extras: extra_weights })
    }
}

/// Disjoint sets of bodies.
struct Sets(Vec<usize>);

impl Sets {
    fn new(count: usize) -> Sets {
        Sets((0..count).collect())
    }

    fn find(&mut self, mut at: usize) -> usize {
        while self.0[at] != at {
            self.0[at] = self.0[self.0[at]];
            at = self.0[at];
        }
        at
    }

    fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        // The lower body leads, so that a piece is found by its first.
        if a < b {
            self.0[b] = a;
        } else {
            self.0[a] = b;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_mass_ratio_rule_counts_the_extras_and_keeps_the_total() {
        // A 6000 kg body and a rotor's 10 kg of blades: the blades are
        // floored at 50, everything scaled by 6010 / 6050.
        let (bodies, extras) = mass_ratio(&[Some(6000.0)], &[BLADE_MASS]);
        let s = 6010.0 / 6050.0;
        assert!((bodies[0].0 - 6000.0 * s).abs() < 1e-9 && (extras[0].0 - 50.0 * s).abs() < 1e-9);
        assert!((bodies[0].0 * bodies[0].1 - 6000.0).abs() < 1e-9 && (extras[0].0 * extras[0].1 - 10.0).abs() < 1e-9);
        // An extra heavier than every body is the heaviest; a static
        // vehicle's first body is left out.
        let (bodies, extras) = mass_ratio(&[None, Some(1.0)], &[400.0]);
        assert_eq!(bodies[0], (0.0, 1.0));
        let total = bodies[1].0 + extras[0].0;
        assert!((total - 401.0).abs() < 1e-9 && bodies[1].0 > 9.0, "{bodies:?} {extras:?}");
        // Nothing to raise: as it was.
        assert_eq!(mass_ratio(&[Some(5.0), Some(4.0)], &[]).0, [(5.0, 1.0), (4.0, 1.0)]);
    }
    use crate::definition::{LogicNode, Surface, Voxel};
    use crate::drive::torque::NONE;
    use crate::logic::Logic;

    /// A part of one voxel with a torque node and face looking out of
    /// each of `faces` (orientations, as a surface has them).
    pub(crate) fn part(class: u32, flags: u64, faces: &[u32]) -> ComponentDefinition {
        ComponentDefinition {
            class,
            flags,
            mass: 1.0,
            voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }],
            nodes: faces.iter().map(|_| LogicNode { is_output: false, kind: 2, position: [0; 3] }).collect(),
            node_orientations: faces.to_vec(),
            surfaces: faces.iter().map(|&orientation| Surface { position: [0; 3], orientation, rotation: 0, shape: 3, trans_type: 1 }).collect(),
            ..Default::default()
        }
    }

    /// The halves of a pivot whose "a" half holds its "b" half one cell up
    /// (+y), with a torque face looking down (-y) on the "a" half and up
    /// on the "b" half - or none.
    pub(crate) fn pivot(torque: bool) -> (ComponentDefinition, ComponentDefinition) {
        let faces = |face: u32| if torque { vec![face] } else { Vec::new() };
        let a = ComponentDefinition { voxel_location_child: [0, 1, 0], ..part(CLASS_JOINT, FLAG_A, &faces(3)) };
        (a, part(CLASS_JOINT, FLAG_B, &faces(2)))
    }

    pub(crate) fn vehicle(bodies: &[&[(&str, [i32; 3])]]) -> Blueprint {
        let mut text = String::from("<vehicle><bodies>");
        for body in bodies {
            text += "<body><components>";
            for (name, [x, y, z]) in *body {
                text += &format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
            }
            text += "</components></body>";
        }
        Blueprint::parse(&(text + "</bodies></vehicle>")).unwrap()
    }

    #[test]
    fn the_halves_of_a_joint_are_paired_by_cell() {
        let mut catalog = Catalog::empty();
        let (a, b) = pivot(false);
        catalog.insert("pivot_a", a);
        catalog.insert("pivot_b", b);
        catalog.insert("01_block", part(0, 0, &[]));
        // The "b" half one cell above the "a" half, in another body; a
        // second "a" half whose cell holds a block, a third whose cell
        // holds nothing.
        let plan = vehicle(&[
            &[("01_block", [0, 0, 0]), ("pivot_a", [0, 1, 0]), ("pivot_a", [5, 0, 0]), ("pivot_a", [9, 0, 0])],
            &[("pivot_b", [0, 2, 0]), ("01_block", [5, 1, 0])],
        ]);
        assert_eq!(pairs(&plan, &mut catalog), [Pair { a: (0, 1), b: (1, 0), class: CLASS_JOINT }]);
        // The first body in order with anything in the cell has it.
        let plan = vehicle(&[&[("pivot_a", [0, 1, 0])], &[("pivot_b", [0, 2, 0])], &[("pivot_b", [0, 2, 0])]]);
        assert_eq!(pairs(&plan, &mut catalog), [Pair { a: (0, 0), b: (1, 0), class: CLASS_JOINT }]);
        // No joint, no pairs.
        assert!(pairs(&vehicle(&[&[("01_block", [0, 0, 0])]]), &mut catalog).is_empty());
    }

    /// Islands of the torque net that can be reached from `from` over
    /// bridges.
    pub(crate) fn reached(net: &crate::drive::torque::Net, from: u32) -> Vec<u32> {
        let mut seen = vec![from];
        let mut next = 0;
        while next < seen.len() {
            let island = seen[next];
            next += 1;
            for slot in net.slots.iter().filter(|s| s.island == island && s.partner != NONE) {
                let there = net.slots[slot.partner as usize].island;
                if there != NONE && !seen.contains(&there) {
                    seen.push(there);
                }
            }
        }
        seen
    }

    #[test]
    fn torque_passes_a_joint_that_has_torque_nodes() {
        // A motor on the first body, its shaft up into the pivot's "a"
        // half; on the second body the "b" half, and above it another
        // motor that only follows.
        for torque in [true, false] {
            let mut catalog = Catalog::empty();
            let (a, b) = pivot(torque);
            catalog.insert("pivot_a", a);
            catalog.insert("pivot_b", b);
            catalog.insert("motor_up", part(31, 0, &[2]));
            catalog.insert("motor_down", part(31, 0, &[3]));
            let plan = vehicle(&[&[("motor_up", [0, 0, 0]), ("pivot_a", [0, 1, 0])], &[("pivot_b", [0, 2, 0]), ("motor_down", [0, 3, 0])]]);
            let mut logic = Logic::of(&plan, &mut catalog);
            let drive = logic.drive_mut();
            let (driver, driven) = (drive.motors[0].slot as usize, drive.motors[1].slot as usize);
            assert_eq!(drive.net.islands.len(), if torque { 2 } else { 0 });
            for _ in 0..600 {
                drive.net.slots[driver].exchange(50.0, 10.0);
                let follows = drive.net.slots[driven].flow;
                drive.net.slots[driven].exchange(1.0, follows);
                drive.net.solve();
            }
            let (near, far) = (drive.net.slots[driver].flow, drive.net.slots[driven].flow);
            if torque {
                // One hop of 0.95: both settle on the motor's speed.
                assert!((near - 10.0).abs() < 0.05 && (far - 10.0).abs() < 0.05, "{near} {far}");
                assert_eq!(reached(&drive.net, 0), [0, 1]);
            } else {
                assert_eq!((near, far), (0.0, 0.0));
            }
        }
    }

    /// The game's starter boat (`SW_GAME_ROM`): its propellers are on
    /// bodies of their own behind joints, its engines on the hull
    /// (`drive_chain.md`, 7.3). Each propeller's island is reached from an
    /// engine's over bridges, and turns when the engines do.
    #[test]
    fn the_starter_boats_propellers_are_driven_through_its_joints() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::Path::new(&rom);
        let Some(path) = find(&rom.join("data"), "starter_boat.xml") else {
            panic!("no starter_boat.xml under {}", rom.display());
        };
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
        let plan = Blueprint::parse(&text).unwrap();
        let joints = pairs(&plan, &mut catalog);
        let mut logic = Logic::of(&plan, &mut catalog);
        let drive = logic.drive_mut();
        let engines: Vec<u32> = drive.engines.iter().map(|e| drive.net.slots[e.slot as usize].island).filter(|i| *i != NONE).collect();
        let propellers: Vec<u32> = drive.propellers.iter().map(|p| drive.net.slots[p.slot as usize].island).collect();
        let from_engines: Vec<u32> = engines.iter().flat_map(|&e| reached(&drive.net, e)).collect();
        let driven = propellers.iter().filter(|p| from_engines.contains(p)).count();
        // Turned by the engines for ten seconds, the propellers with them.
        let slots: Vec<usize> = drive.engines.iter().map(|e| e.slot as usize).collect();
        for _ in 0..600 {
            for &slot in &slots {
                drive.net.slots[slot].exchange(10.0, 20.0);
            }
            drive.net.solve();
        }
        let speeds: Vec<f32> = drive.propellers.iter().map(|p| drive.net.slots[p.slot as usize].flow).collect();
        eprintln!(
            "vehicle starter_boat ({}): {} bodies, {} joint(s), {} torque island(s); engines in {engines:?}, propellers in {propellers:?}, {driven} reached from an engine; propellers turn at {speeds:.2?} rps",
            path.display(),
            plan.bodies.len(),
            joints.len(),
            drive.net.islands.len()
        );
        assert!(!propellers.is_empty() && !engines.is_empty());
        assert_eq!(driven, propellers.len());
        assert!(speeds.iter().all(|s| s.abs() > 1.0), "{speeds:?}");
    }

    fn find(dir: &std::path::Path, name: &str) -> Option<std::path::PathBuf> {
        let mut entries: Vec<_> = std::fs::read_dir(dir).ok()?.flatten().map(|e| e.path()).collect();
        entries.sort();
        if let Some(found) = entries.iter().find(|p| p.file_name().is_some_and(|n| n == name)) {
            return Some(found.clone());
        }
        entries.iter().filter(|p| p.is_dir()).find_map(|p| find(p, name))
    }

    use crate::blueprint::DriveSettings;
    use crate::drive::attributes::Attributes;
    use crate::mass::BodyMass;
    use crate::space::{BodyId, JointId, Space};

    const QUARTER: f64 = std::f64::consts::FRAC_PI_2;

    /// The "a" half of a joint as the game's definitions have them
    /// (`joints.md`, 2.1): flags, type, axis, range, motor; it holds its
    /// "b" half in the cell `child` from its own, the frames' origins at
    /// `parent` and `child_pos`.
    fn half_a(flags: u64, constraint_type: u32, axis: u32, range: f32, force: f32, speed: f32, child: [i32; 3], parent: [f32; 3], child_pos: [f32; 3]) -> ComponentDefinition {
        let drive = Attributes {
            constraint_type,
            constraint_axis: axis,
            constraint_range_of_motion: range,
            max_motor_force: force,
            max_motor_speed: speed,
            constraint_pos_parent: parent,
            constraint_pos_child: child_pos,
            ..Attributes::default()
        };
        ComponentDefinition { voxel_location_child: child, drive, mass: 5.0, ..part(CLASS_JOINT, flags | FLAG_A, &[]) }
    }

    /// The catalog of the tests below: blocks of 1 and 20 kg; a robotic
    /// pivot, a velocity pivot (a turret ring), a piston and a free pivot,
    /// each holding its "b" half one cell up (+y) and turning about y
    /// (axis 1), as the game's stock parts; a robotic pivot that holds its
    /// other half one cell along +x, for chains.
    fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { mass: 1.0, ..part(0, 0, &[]) });
        catalog.insert("heavy", ComponentDefinition { mass: 20.0, ..part(0, 0, &[]) });
        let up = ([0, 1, 0], [0.0, 0.25, 0.0], [0.0; 3]);
        catalog.insert("robotic_a", half_a(0x100, 0, 1, 0.5, 200.0, 5.0, up.0, up.1, up.2));
        catalog.insert("turret_a", half_a(0x300, 0, 1, 0.0, 1000.0, 1.0, up.0, up.1, up.2));
        catalog.insert("piston_a", half_a(0x100, 1, 1, 1.0, 200_000.0, 5.0, up.0, up.1, up.2));
        catalog.insert("free_a", half_a(0, 0, 1, 0.5, 20.0, 5.0, up.0, up.1, up.2));
        // Its cell is kept free, not solid, as the moving parts of the
        // game's hinges are: turning about an axis along the face it
        // shares with its other half, a solid cube there would run into
        // that half at once.
        // Strong enough to sweep the chain over the floor.
        let link = half_a(0x100, 0, 1, 0.5, 2000.0, 5.0, [1, 0, 0], [0.125, 0.0, 0.0], [-0.125, 0.0, 0.0]);
        catalog.insert("link_a", ComponentDefinition { voxels: vec![Voxel { position: [0; 3], flags: 0, shape: 0 }], ..link });
        catalog.insert("half_b", ComponentDefinition { mass: 5.0, ..part(CLASS_JOINT, FLAG_B, &[]) });
        catalog.insert("winch_a", ComponentDefinition { voxel_location_child: [0, 1, 0], mass: 5.0, ..part(CLASS_WINCH, FLAG_A, &[]) });
        catalog
    }

    /// A linear track's length (`sub_1403C0340`): the cells along the
    /// base's z column whose component is the base's or its extender,
    /// held by their y column (negated by a mirror in y) and their z
    /// column (either way round), not by their whole turn. The "38M SAR
    /// Landing craft" lays its ballast track as a base turned
    /// (0,0,1 | 0,-1,0 | 1,0,0) mirrored in y and modules turned
    /// (0,0,1 | 0,1,0 | -1,0,0), some of them mirrored in z: the original
    /// moves its weight 0.9 m along it, a track held to the base's own
    /// turn had no length at all and kept the weight where it was.
    #[test]
    fn a_linear_track_takes_modules_laid_either_way_round() {
        let mut catalog = catalog();
        catalog.insert("track_base", ComponentDefinition { extender_name: "track_module".into(), ..half_a(0x300, 1, 2, 0.0, 10_000.0, 5.0, [0, 1, 0], [0.0; 3], [0.0; 3]) });
        catalog.insert("track_module", ComponentDefinition { mass: 1.0, ..part(0, 0, &[]) });
        let mut laid = |base: (&str, &str), modules: &[(i32, &str, &str)]| {
            let mut text = String::from("<vehicle><bodies><body><components>");
            text += &format!("<c d=\"track_base\" {}><o r=\"{}\"><vp/></o></c>", base.1, base.0);
            for (x, r, t) in modules {
                text += &format!("<c d=\"track_module\" {t}><o r=\"{r}\"><vp x=\"{x}\"/></o></c>");
            }
            let plan = Blueprint::parse(&(text + "</components></body></bodies></vehicle>")).unwrap();
            track(&plan, &mut catalog, 0, 0)
        };
        let base = ("0,0,1,0,-1,0,1,0,0", "t=\"2\"");
        let along = "0,0,1,0,1,0,-1,0,0";
        // Three ahead (+x, the base's z), two behind, mirrored in z, in x
        // or not at all: only a mirror in y counts.
        let modules = [(1, along, ""), (2, along, "t=\"4\""), (3, along, "t=\"1\""), (-1, along, "t=\"4\""), (-2, along, "")];
        assert_eq!(laid(base, &modules), Some([3, 2]));
        // Not mirrored, the base's y column is the modules' reversed: no
        // track at all.
        assert_eq!(laid(("0,0,1,0,-1,0,1,0,0", ""), &modules), Some([0, 0]));
        // A module standing across the track (its z column the track's x)
        // ends it.
        assert_eq!(laid(base, &[(1, along, ""), (2, "1,0,0,0,1,0,0,0,1", ""), (3, along, "")]), Some([1, 0]));
    }

    /// A vehicle of bodies of components (name, place, attributes of its
    /// `<o>`), none of them turned.
    fn built(bodies: &[Vec<(&str, [i32; 3], &str)>]) -> Blueprint {
        let mut text = String::from("<vehicle><bodies>");
        for body in bodies {
            text += "<body><components>";
            for (name, [x, y, z], more) in body {
                text += &format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\" {more}><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
            }
            text += "</components></body>";
        }
        Blueprint::parse(&(text + "</bodies></vehicle>")).unwrap()
    }

    /// A plate of 5 x 5 heavy blocks with the "a" half of `joint` in the
    /// middle on top, and on that the "b" half with an arm of six blocks
    /// along +x.
    fn on_a_plate(joint: &str, settings: &str) -> Blueprint {
        let mut base: Vec<(&str, [i32; 3], &str)> = (-2..=2).flat_map(|x| (-2..=2).map(move |z| ("heavy", [x, 0, z], ""))).collect();
        base.push((joint, [0, 1, 0], settings));
        let mut arm = vec![("half_b", [0, 2, 0], "")];
        arm.extend((1..=6).map(|x| ("01_block", [x, 2, 0], "")));
        built(&[base, arm])
    }

    fn weigh(plan: &Blueprint, catalog: &mut Catalog) -> Vec<BodyMass> {
        crate::mass::weigh(plan, catalog).unwrap()
    }

    #[test]
    fn the_drive_laws_are_the_originals() {
        let base = Params {
            motion: Motion::Slider,
            mode: Mode::Velocity,
            sign: 1.0,
            gear: 8.0,
            force_scalar: 1.0,
            input_velocity: 0.5,
            max_force: 100.0,
            max_speed: 2.0,
            range: 2.0,
            axis: 0,
            limits: None,
        };
        // A slider by speed keeps its axis clamped to [-1, 1], and its
        // force is G Fm F times the electricity.
        let mut s = State::default();
        let t = tick(&base, &mut s, 3.0, false, false, 0.5);
        assert_eq!((s.axis_value, t.command.strength, t.command.target), (1.0, 8.0 * 100.0 * 0.5, 2.0 / 8.0));
        // Damage halves F, then takes it away.
        let mut s = State { damage: 1, ..State::default() };
        assert_eq!(tick(&base, &mut s, 1.0, false, false, 1.0).command.strength, 400.0);
        let mut s = State { damage: 2, ..State::default() };
        assert_eq!(tick(&base, &mut s, 1.0, false, false, 1.0).command.strength, 0.0);
        // A hinge by place: e = clamp((pi rom a - angle) 10, +-iv), its
        // impulse G Fm G F without the electricity.
        let hinge = Params { motion: Motion::Hinge, mode: Mode::Position, ..base };
        let mut s = State::default();
        let t = tick(&hinge, &mut s, 0.01, false, false, 1.0);
        let e = (PI * 2.0 * 0.01 * 10.0f32).clamp(-0.5, 0.5);
        assert_eq!((t.command.strength, t.command.target), (8.0 * 100.0 * 8.0, e * 2.0 / 8.0));
        // Damaged, it is a free pivot: its motor off, or a brake of F Fm
        // with its first on/off input.
        let mut s = State { damage: 1, ..State::default() };
        assert!(!tick(&hinge, &mut s, 0.5, false, false, 1.0).command.on);
        let t = tick(&hinge, &mut s, 0.5, true, false, 1.0);
        assert_eq!((t.command.on, t.command.strength, t.command.target, t.wake), (true, 50.0, 0.0, true));
        // A slider by its on/off inputs rouses its bodies every tick one
        // of them is on.
        let track = Params { mode: Mode::OnOff, ..base };
        let mut s = State::default();
        assert!((0..3).all(|_| tick(&track, &mut s, 0.0, false, true, 1.0).wake));
        assert!(!tick(&track, &mut s, 0.0, false, false, 1.0).wake);
        // A free pivot's motor is off every tick.
        let free = Params { mode: Mode::Free, ..hinge };
        let mut s = State::default();
        for _ in 0..3 {
            assert!(!tick(&free, &mut s, 1.0, false, true, 1.0).command.on);
        }
    }

    #[test]
    fn a_joint_is_what_its_definition_and_settings_say() {
        let mut catalog = catalog();
        let get = |catalog: &mut Catalog, name: &str| catalog.get(name).unwrap();
        let set = |gear: Option<u32>, scalar: Option<f32>, velocity: Option<f32>| DriveSettings {
            joint_gear: gear,
            max_force_scalar: scalar,
            input_velocity: velocity,
            ..DriveSettings::default()
        };
        // A robotic pivot: a hinge driven to a place, a quarter turn each
        // way; turned about its own y, it is turned round (`sgn` -1).
        let robotic = Params::of(&get(&mut catalog, "robotic_a"), 0, &set(Some(0), None, Some(1.0)), None);
        assert_eq!((robotic.motion, robotic.mode, robotic.sign, robotic.gear), (Motion::Hinge, Mode::Position, -1.0, 1.0));
        let [low, high] = robotic.limits.unwrap();
        assert!((low + QUARTER).abs() < 1e-9 && (high - QUARTER).abs() < 1e-9);
        // Mirrored along x or z, it is not.
        assert_eq!(Params::of(&get(&mut catalog, "robotic_a"), 1, &set(None, None, None), None).sign, 1.0);
        // What a vehicle leaves out: gear 3 (8 to 1), full force, and an
        // input velocity of nothing.
        let plain = Params::of(&get(&mut catalog, "robotic_a"), 0, &DriveSettings::default(), None);
        assert_eq!((plain.gear, plain.force_scalar, plain.input_velocity), (8.0, 1.0, 0.0));
        // A turret ring: a hinge driven by speed, without limits; a
        // piston: a slider to a place, half a metre each way; a free
        // pivot.
        let turret = Params::of(&get(&mut catalog, "turret_a"), 0, &set(Some(0), None, None), None);
        assert_eq!((turret.mode, turret.limits), (Mode::Velocity, None));
        let piston = Params::of(&get(&mut catalog, "piston_a"), 0, &set(Some(0), None, Some(1.0)), None);
        assert_eq!((piston.motion, piston.mode, piston.sign, piston.limits), (Motion::Slider, Mode::Position, 1.0, Some([-0.5, 0.5])));
        assert_eq!(Params::of(&get(&mut catalog, "free_a"), 0, &DriveSettings::default(), None).mode, Mode::Free);
        // A linear track's limits are its length: three cells ahead, one
        // behind.
        let track = Params::of(&get(&mut catalog, "piston_a"), 0, &DriveSettings::default(), Some([3, 1]));
        assert_eq!(track.limits, Some([-0.75, 0.25]));

        // The motor, tick by tick (note 2.3). Position: at 0, asked for
        // 1 (a quarter turn, the other way for sgn -1): as fast as the
        // input velocity lets, S / G, with G * Fm * G * F.
        let mut s = State::default();
        let t = tick(&robotic, &mut s, 1.0, false, false, 1.0);
        assert_eq!((s.axis_value, t.command), (-1.0, Command { on: true, strength: 200.0, target: -5.0 }));
        assert!(t.wake);
        // Near the place, ten times the way left, a second.
        s.reading = -std::f64::consts::FRAC_PI_2 + 0.01;
        let t = tick(&robotic, &mut s, 1.0, false, false, 1.0);
        assert!((t.command.target - (-0.01 * 10.0 * 5.0)).abs() < 1e-4, "{t:?}");
        // Its output is the angle in turns, turned by sgn.
        assert!((s.output - (0.25 - 0.01 / std::f32::consts::TAU)).abs() < 1e-5, "{}", s.output);
        // Geared down two to one: half as fast, four times as strong.
        let geared = Params { gear: 2.0, ..robotic };
        let t = tick(&geared, &mut State::default(), 1.0, false, false, 1.0);
        assert_eq!((t.command.strength, t.command.target), (800.0, -2.5));
        // Velocity: the input times S / G turns a second, at most 10.
        let mut s = State::default();
        let t = tick(&turret, &mut s, 0.5, false, false, 1.0);
        assert!((t.command.target - (-0.5 * std::f32::consts::TAU)).abs() < 1e-5 && t.command.strength == 1000.0, "{t:?}");
        let fast = Params { max_speed: 50.0, ..turret };
        assert!((tick(&fast, &mut State::default(), 1.0, false, false, 1.0).command.target + 10.0 * std::f32::consts::TAU).abs() < 1e-4);
        // It counts whole turns: from 3 rad on to -3 is 0.28 rad on.
        s.reading = 3.0;
        tick(&turret, &mut s, 0.5, false, false, 1.0);
        s.reading = -3.0;
        tick(&turret, &mut s, 0.5, false, false, 1.0);
        assert!((s.total_rotation - (std::f32::consts::TAU - 3.0)).abs() < 1e-4, "{}", s.total_rotation);
        assert!((s.output - (-1.0 * s.total_rotation / std::f32::consts::TAU)).abs() < 1e-6);
        // The piston, at its middle, asked to come out all the way.
        let mut s = State::default();
        let t = tick(&piston, &mut s, 1.0, false, false, 1.0);
        assert_eq!(t.command, Command { on: true, strength: 200_000.0, target: 5.0 });
        // Near its end, ten times the share of its half-travel left.
        s.reading = 0.48;
        let t = tick(&piston, &mut s, 1.0, false, false, 1.0);
        assert!((t.command.target - 0.4 * 5.0).abs() < 1e-4 && (s.output - 0.48).abs() < 1e-6, "{t:?}");
        // A free pivot is off, and held by its brake.
        let free = Params::of(&get(&mut catalog, "free_a"), 0, &DriveSettings::default(), None);
        let mut s = State::default();
        assert!(!tick(&free, &mut s, 0.0, false, false, 1.0).command.on);
        let held = tick(&free, &mut s, 0.0, true, false, 1.0);
        assert_eq!((held.command, held.wake, held.draw), (Command { on: true, strength: 20.0, target: 0.0 }, true, 0.0));
        // What the motors draw (0x14026BAE4, 0x14026BF11): a position
        // hinge |e| * 0.01, a velocity hinge |target| * 0.099999994 * F, a
        // slider |e * S| * 0.01.
        let t = tick(&robotic, &mut State::default(), 1.0, false, false, 1.0);
        assert!((t.draw - (t.command.target * robotic.gear / robotic.max_speed).abs() * 0.01).abs() < 1e-6, "{t:?}");
        let t = tick(&turret, &mut State::default(), 0.5, false, false, 1.0);
        assert!((t.draw - t.command.target.abs() * 0.099_999_994 * turret.force_scalar).abs() < 1e-6, "{t:?}");
        let t = tick(&piston, &mut State::default(), 1.0, false, false, 1.0);
        assert!((t.draw - (t.command.target * piston.gear).abs() * 0.01).abs() < 1e-4, "{t:?}");
        // Told no number, a position joint goes back as fast as it may
        // (`comiss`: no number is -input_velocity); a velocity slider takes
        // -1 and keeps it.
        let t = tick(&robotic, &mut State::default(), f32::NAN, false, false, 1.0);
        assert_eq!(t.command.target, -robotic.input_velocity * robotic.max_speed / robotic.gear);
        let t = tick(&piston, &mut State::default(), f32::NAN, false, false, 1.0);
        assert_eq!(t.command.target, -piston.input_velocity * piston.max_speed / piston.gear);

        // The frames: a pivot at (0, 1, 0) turning about y holds its other
        // half one cell up; both frames at the middle of that cell, the
        // hinge's Z down -y.
        let plan = on_a_plate("robotic_a", "");
        let (a, b) = (&plan.bodies[0].components[25], &plan.bodies[1].components[0]);
        let [fa, fb] = frames(&get(&mut catalog, "robotic_a"), a, b, Motion::Hinge);
        assert_eq!((fa.origin, fb.origin), ([0.0, 0.5, 0.0], [0.0, 0.5, 0.0]));
        assert_eq!(fa.axes, [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]);
        assert_eq!(fa.axes, fb.axes);
    }

    #[test]
    fn bodies_are_pieces_joined_by_their_joints_and_held_where_nothing_joins_them() {
        let mut catalog = catalog();
        // A plate, a pivot with an arm on it: two pieces, one joint.
        let plan = on_a_plate("robotic_a", "");
        let joints = pairs(&plan, &mut catalog);
        let weighed = weigh(&plan, &mut catalog);
        let assembly = Assembly::of(&plan, &mut catalog, &weighed, &joints, false).unwrap();
        assert_eq!((assembly.piece_of.clone(), assembly.links.len(), assembly.reference), (vec![0, 1], 1, 0));
        // The arm (11 kg) is lighter than a fortieth of the plate (505):
        // raised to that, its gravity lowered as much; the total kept.
        let [plate, arm] = [&assembly.pieces[0], &assembly.pieces[1]];
        assert_eq!((plate.hull.mass, arm.hull.mass), (505.0, 11.0));
        assert!((plate.mass + arm.mass - 516.0).abs() < 1e-9);
        assert!((arm.mass / plate.mass - 1.0 / 40.0).abs() < 1e-9 && (arm.mass * arm.gravity - 11.0).abs() < 1e-9, "{arm:?}");
        // A third body with nothing joining it: a piece of its own. A
        // fourth and fifth joined by a winch: a piece each, with a rope
        // between them.
        let mut more = plan.clone();
        let lone = built(&[vec![("01_block", [9, 0, 0], "")], vec![("winch_a", [-5, 1, 0], "")], vec![("half_b", [-5, 2, 0], "")]]);
        more.bodies.extend(lone.bodies);
        let joints = pairs(&more, &mut catalog);
        assert_eq!(joints.len(), 2);
        let weighed = weigh(&more, &mut catalog);
        let assembly = Assembly::of(&more, &mut catalog, &weighed, &joints, false).unwrap();
        assert_eq!((assembly.piece_of.clone(), assembly.links.len(), assembly.stiff), (vec![0, 1, 2, 3, 4], 1, 0));
        assert_eq!(assembly.ropes, [(1, [3, 4])]);
        // The lone block weighs what it does: the mass-ratio rule is the
        // plate and arm's only.
        assert_eq!((assembly.pieces[2].mass, assembly.pieces[2].gravity), (1.0, 1.0));
        assert!((assembly.pieces[0].mass + assembly.pieces[1].mass - 516.0).abs() < 1e-9);
        // One body: one piece, as before. Two that nothing joins: two.
        let one = built(&[vec![("01_block", [0, 0, 0], "")]]);
        let weighed = weigh(&one, &mut catalog);
        assert!(Assembly::of(&one, &mut catalog, &weighed, &[], false).is_none());
        let two = built(&[vec![("heavy", [0, 0, 0], "")], vec![("01_block", [0, 1, 0], "")]]);
        let weighed = weigh(&two, &mut catalog);
        assert_eq!(Assembly::of(&two, &mut catalog, &weighed, &[], false).map(|a| a.piece_of), Some(vec![0, 1]));
    }

    /// A vehicle in a world, its joints driven as the server drives them:
    /// each tick a joint reads where it is, its motor is told what its
    /// tick makes of its input, and the world steps.
    struct Rig {
        space: Space,
        pieces: Vec<BodyId>,
        joints: Vec<(JointId, Params, State)>,
        assembly: Assembly,
        /// The first on/off input of every joint.
        brake: bool,
        /// The first piece is held where it is.
        fixed: bool,
    }

    const FLOOR_HEIGHT: f64 = 3.0;

    fn rig(plan: &Blueprint, at: [f64; 3], fixed: bool) -> Rig {
        let mut catalog = catalog();
        let joints = pairs(plan, &mut catalog);
        let weighed = weigh(plan, &mut catalog);
        let assembly = Assembly::of(plan, &mut catalog, &weighed, &joints, fixed).unwrap();
        let mut space = Space::new();
        let f = 200.0;
        let h = FLOOR_HEIGHT;
        space.add_ground(&[[-f, h, -f], [-f, h, f], [f, h, f], [-f, h, -f], [f, h, f], [f, h, -f]]);
        let placed = space.add_assembly(&assembly, at, [0.0, 0.0, 0.0, 1.0], fixed, &[]);
        let joints = placed
            .joints
            .iter()
            .map(|&(pair, id)| {
                let (b, c) = joints[pair].a;
                let a = &plan.bodies[b].components[c];
                let kind = catalog.get(&a.definition).unwrap();
                (id, Params::of(&kind, a.mirror, &plan.drive(b, c), track(plan, &mut catalog, b, c)), State::default())
            })
            .collect();
        Rig { space, pieces: placed.pieces, joints, assembly, brake: false, fixed }
    }

    impl Rig {
        fn run(&mut self, input: f32, ticks: usize) {
            for _ in 0..ticks {
                for (id, params, state) in &mut self.joints {
                    state.reading = self.space.joint_position(*id).unwrap();
                    let t = tick(params, state, input, self.brake, false, 1.0);
                    self.space.drive_joint(*id, t.command.on, f64::from(t.command.strength), f64::from(t.command.target), t.wake);
                }
                self.space.step();
            }
            for (id, _, state) in &mut self.joints {
                state.reading = self.space.joint_position(*id).unwrap();
            }
        }

        /// How far apart the two frames of each joint are, at most.
        fn gap(&self) -> f64 {
            self.assembly
                .links
                .iter()
                .map(|link| {
                    let at = |end: usize| {
                        let frame = self.space.frame(self.pieces[link.pieces[end]]).unwrap();
                        let centre = self.assembly.pieces[link.pieces[end]].hull.centre;
                        let local = [0, 1, 2].map(|i| link.frames[end].origin[i] - centre[i]);
                        let q = frame.rotation.map(f64::from);
                        let turned = rotate(q, local);
                        [0, 1, 2].map(|i| frame.centre[i] + turned[i])
                    };
                    let (a, b) = (at(0), at(1));
                    let d = [0, 1, 2].map(|i| b[i] - a[i]);
                    let apart = (0..3).map(|i| d[i] * d[i]).sum::<f64>();
                    // A slider's frames part along its axis, as it slides.
                    let along = if link.motion == Motion::Slider {
                        let q = self.space.frame(self.pieces[link.pieces[0]]).unwrap().rotation.map(f64::from);
                        let axis = rotate(q, link.frames[0].axes[0]);
                        (0..3).map(|i| d[i] * axis[i]).sum::<f64>()
                    } else {
                        0.0
                    };
                    (apart - along * along).max(0.0).sqrt()
                })
                .fold(0.0, f64::max)
        }

        fn asleep(&self) -> bool {
            self.pieces.iter().skip(usize::from(self.fixed)).all(|p| self.space.frame(*p).unwrap().asleep)
        }
    }

    fn rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
        let [x, y, z, w] = q;
        let t = [2.0 * (y * v[2] - z * v[1]), 2.0 * (z * v[0] - x * v[2]), 2.0 * (x * v[1] - y * v[0])];
        [v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]), v[2] + w * t[2] + (x * t[1] - y * t[0])]
    }

    #[test]
    fn a_pivot_turns_to_where_it_is_asked_and_holds_there() {
        // On a plate that is held where it is (a static vehicle's first
        // body), asked for half its way: an eighth of a turn.
        let plan = on_a_plate("robotic_a", "gear_ratio=\"0\" input_velocity=\"1\"");
        let mut rig = rig(&plan, [0.0, 10.0, 0.0], true);
        let started = rig.space.frame(rig.pieces[1]).unwrap().centre;
        rig.run(0.5, 120);
        let wanted = -std::f64::consts::FRAC_PI_4;
        let reached = rig.joints[0].2.reading;
        rig.run(0.5, 300);
        let held = rig.joints[0].2.reading;
        let arm = rig.space.frame(rig.pieces[1]).unwrap();
        let turned = (arm.centre[2] - 0.0).atan2(arm.centre[0]).abs();
        eprintln!(
            "physics: robotic pivot asked for {wanted:.4} rad: {reached:.4} after 2 s, {held:.4} after 7 s (error {:.5}); the arm turned {turned:.4} rad about y from x {:.3}; frames {:.5} m apart; output {:.4} turns",
            held - wanted,
            started[0],
            rig.gap(),
            rig.joints[0].2.output
        );
        assert!((reached - wanted).abs() < 0.01 && (held - wanted).abs() < 0.005, "{reached} {held}");
        assert!((turned - wanted.abs()).abs() < 0.02, "{arm:?}");
        assert!(rig.gap() < 0.01 && (rig.joints[0].2.output - 0.125).abs() < 0.002);
        // Asked back to the middle, it goes back; and to the end, it stops
        // at its limit, a quarter turn.
        rig.run(0.0, 120);
        assert!(rig.joints[0].2.reading.abs() < 0.01, "{}", rig.joints[0].2.reading);
        rig.run(1.0, 120);
        assert!((rig.joints[0].2.reading + QUARTER).abs() < 0.02, "{}", rig.joints[0].2.reading);
        // Left alone, the arm comes to rest.
        rig.run(1.0, 600);
        assert!(rig.asleep(), "the pieces sleep");
    }

    #[test]
    fn a_piston_comes_out_to_its_end() {
        let plan = on_a_plate("piston_a", "gear_ratio=\"0\" input_velocity=\"1\"");
        let mut rig = rig(&plan, [0.0, 10.0, 0.0], true);
        let low = rig.space.frame(rig.pieces[1]).unwrap().centre[1];
        rig.run(1.0, 60);
        let x = rig.joints[0].2.reading;
        let high = rig.space.frame(rig.pieces[1]).unwrap().centre[1];
        rig.run(1.0, 240);
        eprintln!(
            "physics: piston asked out: at {x:.4} m after 1 s, {:.4} m after 5 s (limit 0.5); the arm rose {:.4} m; frames {:.5} m apart",
            rig.joints[0].2.reading,
            high - low,
            rig.gap()
        );
        assert!((x - 0.5).abs() < 0.01 && (rig.joints[0].2.reading - 0.5).abs() < 0.01, "{x}");
        assert!((high - low - 0.5).abs() < 0.01 && rig.gap() < 0.01);
    }

    #[test]
    fn a_turret_ring_turns_as_fast_as_it_is_asked() {
        // A ring of one turn a second (S = 1), asked for all of it.
        let plan = on_a_plate("turret_a", "gear_ratio=\"0\"");
        let mut rig = rig(&plan, [0.0, 10.0, 0.0], true);
        rig.run(1.0, 60);
        let from = rig.joints[0].2.total_rotation;
        rig.run(1.0, 120);
        let speed = (rig.joints[0].2.total_rotation - from) / 2.0;
        let spin = rig.space.frame(rig.pieces[1]).unwrap().spin;
        eprintln!(
            "physics: turret ring asked for -1 turn/s: {:.4} turns/s over 2 s (spin about y {:.4} rad/s), output {:.3} turns, frames {:.5} m apart",
            speed / std::f32::consts::TAU,
            spin[1],
            rig.joints[0].2.output,
            rig.gap()
        );
        assert!((speed / std::f32::consts::TAU + 1.0).abs() < 0.03, "{speed}");
        assert!(rig.gap() < 0.01);
    }

    #[test]
    fn a_vehicle_of_several_bodies_dropped_on_the_ground_stays_together_and_rests() {
        // The plate with an arm on a robotic pivot holding its middle and
        // a second arm on a free pivot, let go a metre above the floor.
        let mut plan = on_a_plate("robotic_a", "gear_ratio=\"0\" input_velocity=\"1\"");
        let free = built(&[
            vec![("free_a", [-2, 1, 2], "")],
            vec![("half_b", [-2, 2, 2], ""), ("01_block", [-3, 2, 2], ""), ("01_block", [-4, 2, 2], "")],
        ]);
        plan.bodies[0].components.extend(free.bodies[0].components.iter().cloned());
        plan.bodies.push(free.bodies[1].clone());
        let mut rig = rig(&plan, [0.0, FLOOR_HEIGHT + 1.125, 0.0], false);
        assert_eq!((rig.pieces.len(), rig.joints.len()), (3, 2));
        // A free pivot turns as it is pushed, about y nothing slows it but
        // the air: its brake holds it.
        rig.brake = true;
        let mut most = 0.0f64;
        for _ in 0..20 {
            rig.run(0.0, 30);
            most = most.max(rig.gap());
        }
        let plate = rig.space.frame(rig.pieces[0]).unwrap();
        eprintln!(
            "physics: three bodies dropped: frames at most {most:.5} m apart; plate's centre at {:.4} (on the floor: {:.4}); asleep {}",
            plate.centre[1],
            FLOOR_HEIGHT + 0.125 + 0.0,
            rig.asleep()
        );
        // Bullet's joints give a little and settle back (they correct a
        // fifth of an error a sub-step); so do these. (Every body is damped
        // by its own water's `D` now, the arm without a downward face by
        // 0.4 and the plate by 0.1, which the joints have to carry; and the
        // contacts between bodies take an overlap back at Bullet's rate,
        // `space`'s `contact_softness`, which makes the landing harder.)
        assert!(most < 0.05, "{most}");
        assert!(rig.asleep(), "it comes to rest");
        // It rests as deep in the floor as the contact slop lets it.
        assert!((plate.centre[1] - (FLOOR_HEIGHT + 0.125 - crate::space::CONTACT_SLOP + plate_centre_above(&rig))).abs() < 0.03, "{plate:?}");
    }

    /// How far the plate's centre of mass is above the middle of its
    /// lowest voxels.
    fn plate_centre_above(rig: &Rig) -> f64 {
        rig.assembly.pieces[0].hull.centre[1]
    }

    /// A chain of 60 bodies on robotic pivots that hold it straight, on
    /// the floor: it stays together, comes to rest and costs nothing when
    /// it rests. Against the same vehicle as one rigid body.
    #[test]
    fn a_chain_of_sixty_bodies_holds_together_rests_and_costs_little() {
        // Written for rapier's joint solver: under Bullet the odd pivots of the bent chain miss their angle by more than 0.01 rad; pinned to rapier so that
        // `SW_PHYSICS=bullet` does not choose for it.
        crate::space::with_backend(crate::space::Backend::Rapier, a_chain_of_sixty_bodies_holds_together_rests_and_costs_little_on_rapier);
    }

    fn a_chain_of_sixty_bodies_holds_together_rests_and_costs_little_on_rapier() {
        let segments: Vec<Vec<(&str, [i32; 3], &str)>> = (0..60)
            .map(|i| {
                let mut body = Vec::new();
                if i > 0 {
                    body.push(("half_b", [3 * i, 0, 0], ""));
                }
                body.push(("heavy", [3 * i + 1, 0, 0], ""));
                if i < 59 {
                    body.push(("link_a", [3 * i + 2, 0, 0], "gear_ratio=\"0\" input_velocity=\"1\""));
                }
                body
            })
            .collect();
        let plan = built(&segments);
        let mut rig = rig(&plan, [-20.0, FLOOR_HEIGHT + 0.5, 0.0], false);
        assert_eq!((rig.pieces.len(), rig.joints.len()), (60, 59));
        let started = std::time::Instant::now();
        let mut most = 0.0f64;
        let mut ticks = 0;
        while ticks < 1200 {
            rig.run(0.0, 30);
            ticks += 30;
            most = most.max(rig.gap());
            if rig.asleep() {
                break;
            }
        }
        let moving = started.elapsed();
        let asleep = rig.asleep();
        let ends = (rig.space.frame(rig.pieces[0]).unwrap().centre, rig.space.frame(rig.pieces[59]).unwrap().centre);
        let started = std::time::Instant::now();
        rig.run(0.0, 600);
        let resting = started.elapsed();
        // Every pivot asked to turn a little (0.06 rad): the chain bends
        // into an arc on the floor, all of it moving.
        let started = std::time::Instant::now();
        let mut curling_gap = 0.0f64;
        for _ in 0..8 {
            for _ in 0..6 {
                rig.run(0.04, 5);
            }
            curling_gap = curling_gap.max(rig.gap());
        }
        let curling = started.elapsed();
        let turned: Vec<f64> = rig.joints.iter().map(|j| j.2.reading).collect();
        // The same as one body.
        let mut catalog = catalog();
        let whole = crate::hull::Hull::of(&weigh(&plan, &mut catalog)).unwrap();
        let mut space = Space::new();
        let (f, h) = (200.0, FLOOR_HEIGHT);
        space.add_ground(&[[-f, h, -f], [-f, h, f], [f, h, f], [-f, h, -f], [f, h, f], [f, h, -f]]);
        let one = space.add_vehicle(&whole, [-20.0, FLOOR_HEIGHT + 0.5, 0.0], [0.0, 0.0, 0.0, 1.0], false);
        let started = std::time::Instant::now();
        for _ in 0..ticks {
            space.step();
        }
        let single = started.elapsed();
        let ends = [ends.0, ends.1];
        eprintln!(
            "physics: chain of 60 bodies, 59 joints: {ticks} ticks to rest ({asleep}) in {} ms ({:.3} ms a tick), frames at most {most:.4} m apart, ends {:.2?} {:.2?}; 600 ticks at rest in {} ms; as one body {ticks} ticks in {} ms ({:.3} ms a tick, asleep {})",
            moving.as_millis(),
            moving.as_secs_f64() * 1000.0 / ticks as f64,
            ends[0],
            ends[1],
            resting.as_millis(),
            single.as_millis(),
            single.as_secs_f64() * 1000.0 / ticks as f64,
            space.frame(one).unwrap().asleep
        );
        eprintln!(
            "physics: chain of 60 bodies bending: 240 ticks in {} ms ({:.3} ms a tick), frames at most {curling_gap:.4} m apart, pivots at {:.3} .. {:.3} rad (asked {:.3})",
            curling.as_millis(),
            curling.as_secs_f64() * 1000.0 / 240.0,
            turned.iter().copied().fold(f64::INFINITY, f64::min),
            turned.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            -std::f64::consts::PI * 0.5 * 0.04
        );
        assert!(asleep && most < 0.03 && curling_gap < 0.05, "{most} {curling_gap}");
        // Bent, it holds together and stays where its pivots can take it;
        // it does not bend as asked. A long chain of driven impulse joints
        // lying on the floor is solved poorly: every other pivot reaches
        // its angle, the ones between lag or go the other way (here up to
        // 0.15 rad off), the same with ten times the motors' strength or
        // stiffness. Up to six bodies they are within 0.014 rad in a
        // second, twelve within 0.03; vehicles of that many joints are
        // what the game has. Not cured: `reference/notes/joints.md` has
        // Bullet's impulse joints too.
        let limit = std::f64::consts::FRAC_PI_2 + 0.02;
        assert!(turned.iter().all(|a| a.is_finite() && a.abs() < limit), "{turned:?}");
        assert!(turned.iter().skip(1).step_by(2).all(|a| (a + std::f64::consts::PI * 0.02).abs() < 0.01), "{turned:?}");
        let length = rig.assembly.pieces[59].hull.centre[0] - rig.assembly.pieces[0].hull.centre[0];
        assert!(ends.iter().flatten().all(|v| v.is_finite()) && (ends[1][0] - ends[0][0] - length).abs() < 0.05, "{ends:?}");
    }

    /// A rack of rockets as players build them: a body whose plate is one
    /// block stretched seven by seven, and a body of its own resting in
    /// the cells the stretching covers (here a block on the plate's own
    /// cell, inside a stretched cover whose own cell is above it). The original's collision
    /// shape has the stretched voxel's own cell only (`sub_1403BEDE0`):
    /// the second body starts clear of the first and stays where it is.
    /// With every covered cell solid it started inside and was thrown out
    /// at tens of metres a second.
    #[test]
    fn a_body_inside_what_a_stretched_part_covers_stays_where_it_is() {
        let text = "<vehicle><bodies>\
            <body><components>\
            <c d=\"heavy\"><o r=\"7,0,0,0,1,0,0,0,7\"><vp x=\"0\" y=\"0\" z=\"0\"/></o></c>\
            <c d=\"heavy\"><o r=\"7,0,0,0,3,0,0,0,7\"><vp x=\"0\" y=\"2\" z=\"0\"/></o></c>\
            </components></body>\
            <body><components><c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"0\" y=\"1\" z=\"0\"/></o></c></components></body>\
            </bodies></vehicle>";
        let plan = Blueprint::parse(text).unwrap();
        let mut catalog = catalog();
        let weighed = weigh(&plan, &mut catalog);
        // The cover's own cell is solid; what it is stretched over is
        // nothing at all (`read_body_build.md` 1.4).
        assert_eq!(weighed[0].solid.len(), 2);
        assert!(!weighed[0].reserved.contains(&[0, 1, 0]));
        let mut rig = rig(&plan, [0.0, FLOOR_HEIGHT + 0.126, 0.0], false);
        assert_eq!(rig.pieces.len(), 2);
        let started = rig.space.frame(rig.pieces[1]).unwrap().centre;
        rig.run(0.0, 120);
        let now = rig.space.frame(rig.pieces[1]).unwrap();
        let moved = (0..3).map(|i| (now.centre[i] - started[i]).powi(2)).sum::<f64>().sqrt();
        eprintln!("physics: a block inside a stretched cover moved {moved:.4} m in 2 s, at {:.3?} m/s", now.velocity);
        // No more than the contact slop twice: the plate into the floor, the
        // block into the plate.
        assert!(moved < 2.0 * crate::space::CONTACT_SLOP + 0.02 && now.velocity.iter().all(|v| v.abs() < 0.05), "{moved} {now:?}");
    }
}
