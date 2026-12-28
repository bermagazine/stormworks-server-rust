//! The logic components that sit on a vehicle itself (class 16,
//! `logic_gate`): the gates, memories, timers and sensors that were there
//! before microprocessors, and that most vehicles still carry between a
//! seat and what it steers.
//!
//! `reference/notes/vehicle_logic_gates.md` is the reading of the original
//! this follows, type by type (`sub_1402D7680`, the class's tick, and
//! `sub_1402D6090`, which sets a new component up). All components of the
//! class have the same slots - two on/off and three numbers in, two
//! on/off and four numbers out, a composite each way - and the definition's
//! `logic_gate_type` says what a tick makes of them. A slot takes the n-th
//! node of its direction and kind that the definition has; one that finds
//! none is there all the same, and nothing ever reaches it.
//!
//! A gate here is plain numbers: what it is set to, where its slots are in
//! the vehicle's lists of values, and what the original keeps from tick to
//! tick under the names of its state. A tick reads and writes those lists
//! and nothing else. The sensors that say where the vehicle is and how it
//! moves take that from the body's frame ([`BodyFrame`]), which whoever
//! ticks the logic gives; without one they leave their outputs alone.
//!
//! The sensors that ask the world for more than the vehicle's own body -
//! what the weather is, what a ray or a radar beam meets, who is near -
//! are in [`super::sensor`], and work when the logic is ticked with a
//! world ([`Gate::tick_in`]).
//!
//! Not here: electricity (the sensors that need it work as if powered),
//! damage, and the types that still do nothing: what is said (51, 52),
//! rails (46), the sonar jammer (60) - and the pressure plate (58), whose
//! output is its slider's place ([`super::parts::gate_tick`],
//! [`super::moving::Plate`]). Those are
//! parts whose slots exist, so that links end on them, and whose tick does
//! nothing ([`Gate::simulated`]).

use super::sensor::{self, Quiet, Sensing, Setup};
use super::{COMPOSITE, NUMBER, ON_OFF};
use crate::chip::Composite;
use crate::blueprint::GateSettings;
use crate::chip::expr::{self, Op};
use crate::drive::{dot, length, BodyFrame, Mount, V3};

/// The class (`type` of a definition).
pub const CLASS_GATE: u32 = 16;

/// The class's slots in its order (`sub_1402D5930`), without the two for
/// sound: whether each gives, and what. The on/off ones are `input_bool_1`,
/// `input_bool_2`, `output_bool`, `output_bool_2`; the numbers
/// `input_float_1` to `_3` and `output_float_1` to `_4`.
pub const SLOTS: [(bool, u32); 13] = [
    (false, ON_OFF),
    (false, ON_OFF),
    (false, NUMBER),
    (false, NUMBER),
    (false, NUMBER),
    (false, COMPOSITE),
    (true, ON_OFF),
    (true, ON_OFF),
    (true, NUMBER),
    (true, NUMBER),
    (true, NUMBER),
    (true, NUMBER),
    (true, COMPOSITE),
];

/// `logic_gate_type` of the definitions, for the types that are worked
/// out here.
pub mod types {
    pub const AND: u8 = 0;
    pub const OR: u8 = 1;
    pub const XOR: u8 = 2;
    pub const NOT: u8 = 3;
    pub const UP_DOWN: u8 = 4;
    pub const SWITCH: u8 = 5;
    pub const ADD: u8 = 6;
    pub const SUBTRACT: u8 = 7;
    pub const INVERT: u8 = 8;
    pub const PUSH_TO_TOGGLE: u8 = 9;
    pub const SWITCH_INPUT: u8 = 10;
    pub const BLINK: u8 = 11;
    pub const DELAY: u8 = 12;
    pub const THRESHOLD: u8 = 13;
    pub const CONSTANT: u8 = 14;
    pub const MULTIPLY: u8 = 15;
    pub const CLAMP: u8 = 16;
    pub const CONSTANT_ON: u8 = 17;
    pub const ALTIMETER: u8 = 18;
    pub const LINEAR_SPEED: u8 = 19;
    pub const TILT: u8 = 20;
    pub const LESS_THAN: u8 = 22;
    pub const MODULO: u8 = 26;
    pub const COUNTER: u8 = 27;
    pub const PING_PONG: u8 = 28;
    pub const PID: u8 = 29;
    pub const GPS: u8 = 30;
    pub const COMPASS: u8 = 31;
    pub const REGISTER: u8 = 32;
    pub const GREATER_THAN: u8 = 33;
    pub const SR_LATCH: u8 = 34;
    pub const JK_FLIP_FLOP: u8 = 35;
    pub const CAPACITOR: u8 = 36;
    pub const DIVIDE: u8 = 37;
    pub const ABS: u8 = 38;
    pub const TRIGONOMETRY: u8 = 43;
    pub const EXPONENT: u8 = 44;
    pub const FUNCTION: u8 = 45;
    pub const ANGULAR_SPEED: u8 = 49;
}
use types::*;

/// Whether a tick here does for components of that `logic_gate_type` what
/// the original's does.
pub fn is_simulated(gate_type: u32) -> bool {
    matches!(gate_type, 0..=20 | 22 | 24..=38 | 43..=45 | 49) || sensor::is_world_sensor(gate_type)
}

/// Whether a type takes what it gives from where the vehicle's body is
/// and how it moves.
pub fn is_sensor(gate_type: u32) -> bool {
    (gate_type < 256 && matches!(gate_type as u8, ALTIMETER | LINEAR_SPEED | TILT | GPS | COMPASS | ANGULAR_SPEED)) || sensor::is_world_sensor(gate_type)
}

/// Above this the original's world ends for its sensors, and east of the
/// other: they then give nothing.
pub(super) const CEILING: f32 = 40000.0;
pub(super) const EAST_END: f64 = 156000.0;
/// A full turn.
pub(super) const TURN: f32 = 6.2831855;
/// What a divisor has to be more than.
const SMALL: f32 = 0.000001;
const EPSILON: f32 = 0.00000011920929;

/// An infinite value is 0 (`sub_1401212C0`); one that is no number stays.
pub(super) fn clean(v: f32) -> f32 {
    if v.is_infinite() {
        0.0
    } else {
        v
    }
}

/// Seconds as ticks, the way the original cuts them: toward nothing, and
/// what does not fit is 0.
fn ticks(seconds: f32) -> u32 {
    let v = seconds * 60.0;
    if v.abs() < 9.0e18 {
        v as i64 as u32
    } else {
        0
    }
}

/// One component of the class.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gate {
    /// `logic_gate_type`.
    pub gate_type: u8,
    /// Whether its tick does anything; see [`is_simulated`].
    pub simulated: bool,
    /// `func_type` of the sine and its like, `lss_mode` of a speed sensor.
    pub mode: u8,
    /// Which way a counter that goes to and fro counts: 1 or -1.
    direction: i8,
    /// Where its slots are in the vehicle's lists of values: the first of
    /// its four on/off slots, of its seven number slots and of its two
    /// composite slots, each in the order of [`SLOTS`].
    pub bools: u32,
    pub numbers: u32,
    pub composites: u32,
    /// What it is set to, by type: the lowest and the highest of a
    /// threshold, a clamp and an up/down counter, whose third is its
    /// `sensitivity`; the number of a constant and what a register is
    /// cleared to; `ki`, `kp`, `kd` and the most a controller's error adds
    /// up to; the power of an exponent; for a sensor where it is from the
    /// origin of the vehicle's grid, in metres along the body's axes.
    pub settings: [f32; 4],
    /// `timer_scalar_1` and `timer_scalar_2` in ticks.
    pub ticks: [u32; 2],
    /// A function block's steps: where they begin in the vehicle's list
    /// of them, and how many; none when its text is no expression.
    pub program: (u32, u32),
    /// A sensor's direction, along the body's axes: what its definition's
    /// y axis is there (x for a compass), mirrored as the component is.
    pub axis: V3,
    /// What the original keeps of it, under its names.
    pub input_bool_1_val: bool,
    pub input_bool_2_val: bool,
    pub output_bool_val: bool,
    pub input_float_val: [f32; 3],
    pub output_float_val: f32,
    pub pid_controller_error: f32,
    pub pid_controller_prev_error: f32,
    pub timer: u32,
    pub timer_2: u32,
    /// How it sits in its body, counted from the origin of the vehicle's
    /// grid; and for the sensors of [`super::sensor`] what they are and
    /// what they keep that the original's state does not show: a laser's
    /// pivot, a temperature's blend, an impact sensor's last velocity, a
    /// locator's sum (`memory`); ticks (`count`); where a beam ended.
    pub mount: Mount,
    pub sensor: Setup,
    pub memory: [f32; 4],
    pub count: u32,
    pub point: Option<[f64; 3]>,
    /// How far a laser point sensor sees at the end of this tick
    /// ([`super::parts::laser_point_power`]); `None` leaves its output.
    pub late: Option<f32>,
    /// A rail junction's `rail_node_state` (`comp+2120`), a sonar
    /// jammer's jamming (`comp+1753`): [`super::parts::gate_tick`].
    pub rail_node_state: bool,
    /// A rail junction's node of the world's rails (`+2112`), and whether
    /// it looked for it (`+2097`).
    pub rail_node: Option<u32>,
    pub rail_searched: bool,
    pub jamming: bool,
    /// Whether a sensor that runs on electricity got it this tick
    /// ([`super::parts::gate_power`]); true for the rest.
    pub powered: bool,
    /// A radar's outputs were cleared for want of electricity: it looks
    /// again at its next powered tick, fresh or not.
    pub blanked: bool,
    /// The damage flicker of every gate (`comp+2104`, the state's
    /// `damage_counter`) and its phase (`comp+2108`, set at bind by
    /// `sub_1402D6090`: `(7 x + 11 y + 13 z + 31744) % 30` of its voxel).
    pub damage_counter: u32,
    pub flicker_phase: u32,
    /// Whether a damaged one was dark when it was last asked.
    pub off: bool,
    /// A pressure plate's (type 58) slider as the world last read it back
    /// (`J+288` of the constraint at `comp+0x920`), metres; 0 as made
    /// (`sub_1400F6FE0`).
    pub plate: f32,
}

/// `sub_1402D6090`'s phase of a gate's damage flicker, from its voxel
/// (`comp+24..+32`), as the heater's: the sum taken as u32.
pub fn flicker_phase(voxel: [i32; 3]) -> u32 {
    let sum = 7i32.wrapping_mul(voxel[0]).wrapping_add(11i32.wrapping_mul(voxel[1])).wrapping_add(13i32.wrapping_mul(voxel[2])).wrapping_add(31744);
    (sum as u32) % 30
}

impl Gate {
    /// A component of a `logic_gate_type` as its vehicle states it, with
    /// its outputs as the original sets them before the first tick
    /// (`sub_1402D6090`): a NOT is on from the start, a constant has its
    /// number. `places` are the first of its on/off, number and composite
    /// slots; `mount` is how it sits in its body, counted from the origin
    /// of the vehicle's grid; a function block's steps go to `programs`.
    pub fn new(gate_type: u32, stated: Option<&GateSettings>, places: [u32; 3], mount: &Mount, programs: &mut Vec<Op>, bools: &mut [bool], numbers: &mut [f32]) -> Gate {
        let unstated;
        let s = match stated {
            Some(stated) => stated,
            None => {
                unstated = GateSettings::unstated(0, 0);
                &unstated
            }
        };
        let kind = if gate_type < 256 { gate_type as u8 } else { u8::MAX };
        let mut gate = Gate {
            gate_type: kind,
            simulated: is_simulated(gate_type),
            mode: 0,
            direction: 1,
            bools: places[0],
            numbers: places[1],
            composites: places[2],
            settings: [0.0; 4],
            ticks: [ticks(s.timer_scalar_1), ticks(s.timer_scalar_2)],
            program: (0, 0),
            axis: [0.0; 3],
            input_bool_1_val: false,
            input_bool_2_val: false,
            output_bool_val: false,
            input_float_val: [0.0; 3],
            output_float_val: 0.0,
            pid_controller_error: 0.0,
            pid_controller_prev_error: 0.0,
            timer: 0,
            timer_2: 0,
            mount: *mount,
            sensor: Setup::of(s),
            memory: [0.0; 4],
            count: 0,
            point: None,
            late: None,
            rail_node_state: false,
            rail_node: None,
            rail_searched: false,
            jamming: false,
            powered: true,
            blanked: false,
            damage_counter: 0,
            flicker_phase: 0,
            off: false,
            plate: 0.0,
        };
        // What a new component has where its vehicle states nothing.
        let (mut low, mut high) = (s.min_threshold.unwrap_or(0.0), s.max_threshold.unwrap_or(0.0));
        let b: &mut [bool; 4] = (&mut bools[places[0] as usize..][..4]).try_into().expect("four of them");
        let n: &mut [f32; 7] = (&mut numbers[places[1] as usize..][..7]).try_into().expect("seven of them");
        let (out, out_2, out_1) = (2, 3, 3);
        match kind {
            NOT => b[out] = true,
            UP_DOWN => {
                // The ends the right way round, and the start between them.
                let (mut min, mut max) = (s.min_lever_value.unwrap_or(-1.0), s.max_lever_value.unwrap_or(1.0));
                if min > max {
                    (min, max) = (max, min);
                }
                let mut start = s.starting_lever_value.unwrap_or(0.0);
                if start <= min {
                    start = min;
                }
                if max <= start {
                    start = max;
                }
                gate.settings = [min, max, s.sensitivity, 0.0];
                gate.output_float_val = start;
                n[out_1] = clean(start);
            }
            INVERT => n[out_1] = -0.0,
            THRESHOLD | CLAMP => {
                if low > high {
                    (low, high) = (high, low);
                }
                gate.settings = [low, high, 0.0, 0.0];
                if kind == THRESHOLD {
                    b[out] = 0.0 >= low && high >= 0.0;
                } else {
                    let raised = if 0.0 <= low { low } else { 0.0 };
                    n[out_1] = clean(if high <= raised { high } else { raised });
                }
            }
            CONSTANT | REGISTER => {
                let value = s.property_output_float_val.unwrap_or(0.0);
                gate.settings[0] = value;
                if kind == REGISTER {
                    gate.output_float_val = value;
                }
                n[out_1] = clean(value);
            }
            CONSTANT_ON => b[out] = true,
            PID => {
                gate.settings = [
                    s.pid_controller_ki.unwrap_or(1.0),
                    s.pid_controller_kp.unwrap_or(1.0),
                    s.pid_controller_kd.unwrap_or(1.0),
                    s.pid_controller_max_error.unwrap_or(0.0),
                ];
            }
            SR_LATCH | JK_FLIP_FLOP => b[out_2] = true,
            // Nothing by nothing.
            DIVIDE => b[out] = true,
            TRIGONOMETRY => {
                gate.mode = s.func_type.min(255) as u8;
                n[out_1] = clean(trigonometry(gate.mode, 0.0));
            }
            EXPONENT => {
                gate.settings[0] = s.exp.unwrap_or(2.0);
                n[out_1] = clean(power(0.0, gate.settings[0]));
            }
            FUNCTION => {
                if let Some(program) = expr::numeric(&s.property_text, programs) {
                    gate.program = program;
                    gate.output_float_val = expr::number(&programs[program.0 as usize..][..program.1 as usize], &[0.0; 8]);
                }
                n[out_1] = clean(gate.output_float_val);
            }
            ALTIMETER | LINEAR_SPEED | TILT | GPS | COMPASS | ANGULAR_SPEED => {
                gate.mode = s.lss_mode.min(255) as u8;
                gate.settings = [mount.position[0], mount.position[1], mount.position[2], 0.0];
                let signs = mount.signs();
                gate.axis = mount.turn(if kind == COMPASS { [signs[0], 0.0, 0.0] } else { [0.0, signs[1], 0.0] });
            }
            _ => {}
        }
        gate
    }

    /// What of it changes from tick to tick, to tell one tick's from the
    /// next's: numbers as what they are made of, so that one that is no
    /// number is the same as itself.
    fn kept(&self) -> ([u32; 8], [bool; 3], i8) {
        let v = &self.input_float_val;
        (
            [
                v[0].to_bits(),
                v[1].to_bits(),
                v[2].to_bits(),
                self.output_float_val.to_bits(),
                self.pid_controller_error.to_bits(),
                self.pid_controller_prev_error.to_bits(),
                self.timer,
                self.timer_2,
            ],
            [self.input_bool_1_val, self.input_bool_2_val, self.output_bool_val],
            self.direction,
        )
    }

    /// One tick (`sub_1402D7680`), on the vehicle's lists of on/off values
    /// and of numbers. `programs` are the vehicle's function blocks' steps;
    /// `frame` is where the vehicle's body is, for the sensors. Returns
    /// whether anything of the gate or of what it gives is other than
    /// before.
    pub fn tick(&mut self, bools: &mut [bool], numbers: &mut [f32], programs: &[Op], frame: Option<&BodyFrame>) -> bool {
        self.tick_in(bools, numbers, &mut [], programs, frame, &Quiet)
    }

    /// The same in a world: the sensors of [`super::sensor`] ask `world`
    /// what is around the body of `frame`, and write to the vehicle's
    /// `composites` too. Without a frame they leave their outputs alone.
    /// The prologue of the class's tick (`sub_1402D7680`, before its
    /// switch) for a gate of `damage` (`comp+8`): at 1 it counts its
    /// flicker (`+2104`, back to 0 past `phase + 5 (phase % 5 + 2)`) and is
    /// off while the count is past `phase + 5`; above 1 it is off. Off, its
    /// outputs - both on/off and all four numbers (`+936`, `+992`,
    /// `+1048`, `+1104`, `+1160`, `+1216`) - are cleared and the type's
    /// tick does not run. Whether it is off, and whether anything changed.
    pub fn damaged(&mut self, damage: u32, bools: &mut [bool], numbers: &mut [f32]) -> (bool, bool) {
        if damage == 0 {
            return (false, false);
        }
        let mut works = damage <= 1;
        let counter = self.damage_counter;
        if damage == 1 {
            let count = self.damage_counter.wrapping_add(1);
            let phase = self.flicker_phase;
            self.damage_counter = if count > phase + 4 * (phase % 5 + 2) + phase % 5 + 2 { 0 } else { count };
            works = count <= phase + 5;
        }
        self.off = !works;
        if works {
            return (false, counter != self.damage_counter);
        }
        let (b, n) = (self.bools as usize, self.numbers as usize);
        let before = (bools[b + 2], bools[b + 3], [3, 4, 5, 6].map(|i| numbers[n + i].to_bits()));
        bools[b + 2] = false;
        bools[b + 3] = false;
        numbers[n + 3..n + 7].fill(0.0);
        (true, counter != self.damage_counter || before != (false, false, [0; 4]))
    }

    pub fn tick_in(&mut self, bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite], programs: &[Op], frame: Option<&BodyFrame>, world: &dyn Sensing) -> bool {
        if !self.simulated {
            return false;
        }
        let b: &mut [bool; 4] = (&mut bools[self.bools as usize..][..4]).try_into().expect("four of them");
        let n: &mut [f32; 7] = (&mut numbers[self.numbers as usize..][..7]).try_into().expect("seven of them");
        if sensor::is_world_sensor(u32::from(self.gate_type)) {
            let Some(frame) = frame else { return false };
            let out = composites.get(self.composites as usize + 1).map(|c| (c.bools, c.numbers.map(f32::to_bits)));
            let before = (self.kept(), self.memory.map(f32::to_bits), *b, n.map(f32::to_bits), out);
            self.look(frame, world, b, n, composites);
            let out = composites.get(self.composites as usize + 1).map(|c| (c.bools, c.numbers.map(f32::to_bits)));
            return before != (self.kept(), self.memory.map(f32::to_bits), *b, n.map(f32::to_bits), out);
        }
        let before = (self.kept(), [b[2], b[3]], [n[3].to_bits(), n[4].to_bits()]);
        let [in_1, in_2, out, out_2] = b;
        let [f_1, f_2, f_3, out_1, out_2f, ..] = n;
        let (in_1, in_2, f_1, f_2, f_3) = (*in_1, *in_2, *f_1, *f_2, *f_3);
        match self.gate_type {
            OR => {
                (self.input_bool_1_val, self.input_bool_2_val) = (in_1, in_2);
                *out = in_1 || in_2;
            }
            XOR => {
                (self.input_bool_1_val, self.input_bool_2_val) = (in_1, in_2);
                *out = in_1 != in_2;
            }
            NOT => {
                self.input_bool_1_val = in_1;
                *out = !in_1;
            }
            // Up and down, and a number that pushes it either way: so much
            // a tick that `sensitivity` is the share of its range it goes
            // in a second.
            UP_DOWN => {
                let [min, max, sensitivity, _] = self.settings;
                let step = (max - min) * sensitivity / 60.0;
                (self.input_bool_1_val, self.input_bool_2_val, self.input_float_val[0]) = (in_1, in_2, f_1);
                let mut v = self.output_float_val;
                if in_1 {
                    v += step;
                }
                if in_2 {
                    v -= step;
                }
                v += f_1 * step;
                if !(v > min) {
                    v = min;
                }
                if !(max > v) {
                    v = max;
                }
                if v != self.output_float_val {
                    self.output_float_val = v;
                    *out_1 = clean(v);
                }
            }
            // A number to one of two outputs.
            SWITCH => {
                (self.input_bool_1_val, self.input_float_val[0]) = (in_1, f_1);
                (*out_1, *out_2f) = if in_1 { (clean(f_1), 0.0) } else { (0.0, clean(f_1)) };
            }
            ADD => {
                (self.input_float_val[0], self.input_float_val[1]) = (f_1, f_2);
                *out_1 = clean(f_1 + f_2);
            }
            SUBTRACT => {
                (self.input_float_val[0], self.input_float_val[1]) = (f_1, f_2);
                *out_1 = clean(f_1 - f_2);
            }
            MULTIPLY => {
                (self.input_float_val[0], self.input_float_val[1]) = (f_1, f_2);
                *out_1 = clean(f_1 * f_2);
            }
            INVERT => {
                self.input_float_val[0] = f_1;
                *out_1 = clean(-f_1);
            }
            ABS => {
                self.input_float_val[0] = f_1;
                *out_1 = clean(f_1.abs());
            }
            // What comes in is added to what it gives, every tick.
            COUNTER => {
                self.input_float_val[0] = f_1;
                *out_1 = clean(f_1 + *out_1);
            }
            // Every time its input goes on, it turns over.
            PUSH_TO_TOGGLE => {
                if in_1 != self.input_bool_1_val {
                    self.input_bool_1_val = in_1;
                    if in_1 {
                        *out = !*out;
                    }
                }
            }
            // One of two numbers.
            SWITCH_INPUT => {
                (self.input_bool_1_val, self.input_float_val[0], self.input_float_val[1]) = (in_1, f_1, f_2);
                *out_1 = clean(if in_1 { f_1 } else { f_2 });
            }
            // While its input is on: on for the second time, off for the
            // first, from the tick the input changed.
            BLINK => {
                let [off, on] = self.ticks;
                let mut t = 0;
                if self.input_bool_1_val == in_1 {
                    self.timer = self.timer.wrapping_add(1);
                    t = self.timer;
                    if t >= on.wrapping_add(off) {
                        t = 0;
                    }
                } else {
                    self.input_bool_1_val = in_1;
                }
                self.timer = t;
                *out = in_1 && t < on;
            }
            // What its input has been for the whole of its time.
            DELAY => {
                if self.input_bool_1_val == in_1 {
                    if self.timer < self.ticks[0] {
                        self.timer += 1;
                        if self.timer == self.ticks[0] {
                            *out = in_1;
                        }
                    }
                } else {
                    self.input_bool_1_val = in_1;
                    self.timer = 0;
                }
            }
            THRESHOLD => {
                self.input_float_val[0] = f_1;
                *out = f_1 >= self.settings[0] && self.settings[1] >= f_1;
            }
            CONSTANT => *out_1 = clean(self.settings[0]),
            CLAMP => {
                self.input_float_val[0] = f_1;
                let raised = if f_1 > self.settings[0] { f_1 } else { self.settings[0] };
                *out_1 = clean(if self.settings[1] > raised { raised } else { self.settings[1] });
            }
            CONSTANT_ON => *out = true,
            LESS_THAN => {
                (self.input_float_val[0], self.input_float_val[1]) = (f_1, f_2);
                *out = f_2 > f_1;
            }
            GREATER_THAN => {
                (self.input_float_val[0], self.input_float_val[1]) = (f_1, f_2);
                *out = f_1 > f_2;
            }
            MODULO => {
                (self.input_float_val[0], self.input_float_val[1]) = (f_1, f_2);
                *out_1 = clean(if f_2.abs() > SMALL { f_1 % f_2 } else { 0.0 });
            }
            // Counts by what comes in, between -1 and 1, and turns round
            // at either end.
            PING_PONG => {
                self.input_float_val[0] = f_1;
                let mut v = f32::from(self.direction) * f_1 + *out_1;
                if v > 1.0 {
                    self.direction = -1;
                    v = 1.0;
                } else if -1.0 > v {
                    self.direction = 1;
                    v = -1.0;
                }
                *out_1 = clean(v);
            }
            // The process variable is the first number, the setpoint the
            // second. Neither the sum nor the difference knows how long a
            // tick is.
            PID => {
                (self.input_float_val[0], self.input_float_val[1], self.input_bool_1_val) = (f_1, f_2, in_1);
                if in_1 {
                    let [ki, kp, kd, most] = self.settings;
                    let error = f_2 - f_1;
                    let mut sum = error + self.pid_controller_error;
                    if most > 0.0 {
                        let limit = most / ki.max(0.00000001);
                        sum = sum.max(-limit).min(limit);
                    }
                    self.pid_controller_error = sum;
                    // No difference in the first tick it is on.
                    let change = if self.input_bool_2_val { error - self.pid_controller_prev_error } else { 0.0 };
                    *out_1 = clean(ki * sum + error * kp + change * kd);
                    self.pid_controller_prev_error = error;
                    self.input_bool_2_val = true;
                } else {
                    (self.pid_controller_error, self.pid_controller_prev_error) = (0.0, 0.0);
                    self.input_bool_2_val = false;
                    *out_1 = 0.0;
                }
            }
            // Set takes the number in, clear puts back what it is set to.
            REGISTER => {
                (self.input_bool_1_val, self.input_bool_2_val, self.input_float_val[0]) = (in_1, in_2, f_1);
                if in_1 {
                    self.output_float_val = f_1;
                }
                if in_2 {
                    self.output_float_val = self.settings[0];
                }
                *out_1 = clean(self.output_float_val);
            }
            // Only when an input is other than last tick; reset wins.
            SR_LATCH => {
                if (self.input_bool_1_val, self.input_bool_2_val) != (in_1, in_2) {
                    (self.input_bool_1_val, self.input_bool_2_val) = (in_1, in_2);
                    if in_2 {
                        self.output_bool_val = false;
                        (*out, *out_2) = (false, true);
                    } else if in_1 {
                        self.output_bool_val = true;
                        (*out, *out_2) = (true, false);
                    }
                }
            }
            // The same, and both together turn it over.
            JK_FLIP_FLOP => {
                if (self.input_bool_1_val, self.input_bool_2_val) != (in_1, in_2) {
                    (self.input_bool_1_val, self.input_bool_2_val) = (in_1, in_2);
                    match (in_1, in_2) {
                        (true, true) => self.output_bool_val = !self.output_bool_val,
                        (true, false) => self.output_bool_val = true,
                        (false, true) => self.output_bool_val = false,
                        (false, false) => {}
                    }
                    (*out, *out_2) = (self.output_bool_val, !self.output_bool_val);
                }
            }
            // On when its input has been on for the first time, off when
            // it has been off for the second.
            CAPACITOR => {
                let [charge, discharge] = self.ticks;
                if self.input_bool_1_val != in_1 {
                    self.input_bool_1_val = in_1;
                    (self.timer, self.timer_2) = (0, 0);
                }
                if self.output_bool_val {
                    if in_1 {
                        self.timer_2 = 0;
                    } else {
                        if self.timer_2 == discharge {
                            self.output_bool_val = false;
                        }
                        self.timer_2 = self.timer_2.wrapping_add(1);
                    }
                } else if in_1 {
                    if self.timer == charge {
                        self.output_bool_val = true;
                    }
                    self.timer = self.timer.wrapping_add(1);
                }
                *out = self.output_bool_val;
            }
            DIVIDE => {
                (self.input_float_val[0], self.input_float_val[1]) = (f_1, f_2);
                let by_nothing = !(f_2.abs() > SMALL);
                *out_1 = if by_nothing { 0.0 } else { clean(f_1 / f_2) };
                *out = by_nothing;
            }
            // These three work only when what comes in is other than last
            // tick; one that is no number always is.
            TRIGONOMETRY => {
                if self.input_float_val[0] != f_1 {
                    self.input_float_val[0] = f_1;
                    *out_1 = clean(trigonometry(self.mode, f_1));
                }
            }
            EXPONENT => {
                if self.input_float_val[0] != f_1 {
                    self.input_float_val[0] = f_1;
                    *out_1 = clean(power(f_1, self.settings[0]));
                }
            }
            FUNCTION => {
                if self.input_float_val != [f_1, f_2, f_3] {
                    self.input_float_val = [f_1, f_2, f_3];
                    let (first, len) = self.program;
                    if len > 0 {
                        self.output_float_val = expr::number(&programs[first as usize..][..len as usize], &[f_1, f_2, f_3, 0.0, 0.0, 0.0, 0.0, 0.0]);
                    }
                    *out_1 = clean(self.output_float_val);
                }
            }
            ALTIMETER | LINEAR_SPEED | TILT | GPS | COMPASS | ANGULAR_SPEED => {
                if let Some(frame) = frame {
                    self.sense(frame, out_1, out_2f);
                }
            }
            // The torque gates' tick does nothing.
            24 | 25 => {}
            // AND, and whatever else has no tick of its own.
            _ => {
                (self.input_bool_1_val, self.input_bool_2_val) = (in_1, in_2);
                *out = in_1 && in_2;
            }
        }
        before != (self.kept(), [*out, *out_2], [out_1.to_bits(), out_2f.to_bits()])
    }

    /// A sensor's tick: where the vehicle's body is and how it moves, as
    /// the sensor has it where it sits.
    fn sense(&mut self, frame: &BodyFrame, out_1: &mut f32, out_2: &mut f32) {
        let rel = frame.turn([self.settings[0], self.settings[1], self.settings[2]]);
        let at = frame.point(rel);
        let (height, in_the_world) = (at[1] as f32, (at[1] as f32) <= CEILING);
        match self.gate_type {
            // Metres above the sea.
            ALTIMETER => {
                let v = if in_the_world && at[0] <= EAST_END { height } else { 0.0 };
                if v != self.input_float_val[0] {
                    self.input_float_val[0] = v;
                    *out_1 = clean(v);
                }
            }
            // Metres a second: all of it, along the sensor, over the
            // ground, or upward.
            LINEAR_SPEED => {
                let velocity = frame.velocity_at(rel);
                let mut v = match self.mode {
                    0 => length(velocity),
                    1 => dot(frame.turn(self.axis), velocity),
                    2 => (velocity[2] * velocity[2] + velocity[0] * velocity[0]).sqrt(),
                    3 => velocity[1],
                    _ => 0.0,
                };
                if !in_the_world {
                    v = 0.0;
                }
                if v != self.input_float_val[0] {
                    self.input_float_val[0] = v;
                    *out_1 = clean(v);
                }
            }
            // How far the sensor's direction is lifted, in turns.
            TILT => {
                // The original takes the sine as it comes; here one that
                // rounding has put past 1 is 1.
                let up = frame.turn(self.axis)[1].clamp(-1.0, 1.0);
                *out_1 = clean(up.asin() / TURN);
            }
            // East and north, in metres, with electricity (0x1402D89EB:
            // 0 and 0 without).
            GPS => {
                (*out_1, *out_2) = if self.powered && at[1] < f64::from(CEILING) { (clean(at[0] as f32), clean(at[2] as f32)) } else { (0.0, 0.0) };
            }
            // Which way the sensor points over the ground, in turns from
            // north, east being less than nothing.
            COMPASS => {
                if at[1] < f64::from(CEILING) && at[0] < EAST_END {
                    let pointing = frame.turn(self.axis);
                    let mut flat = [pointing[0], pointing[2]];
                    if flat[0] * flat[0] + flat[1] * flat[1] < 0.001 {
                        flat = [0.0, 1.0];
                    }
                    let l = (flat[0] * flat[0] + flat[1] * flat[1]).sqrt();
                    let flat = if l > 0.0 { [flat[0] / l, flat[1] / l] } else { [1.0, 0.0] };
                    *out_1 = clean(angle([0.0, 1.0], flat) / TURN);
                }
            }
            // Turns a second about the sensor's direction.
            _ => {
                let v = dot(frame.spin, frame.turn(self.axis));
                if v != self.input_float_val[0] {
                    self.input_float_val[0] = v;
                    *out_1 = clean(v / TURN);
                }
            }
        }
    }
}

/// The six of the sine block, on turns (`func_type`).
fn trigonometry(which: u8, v: f32) -> f32 {
    match which {
        0 => (v * TURN).sin(),
        1 => (v * TURN).cos(),
        2 => (v * TURN).tan(),
        3 if v.abs() <= 1.0 => v.asin() / TURN,
        4 if v.abs() <= 1.0 => v.acos() / TURN,
        5 => v.atan() / TURN,
        _ => 0.0,
    }
}

/// `v` to the power `e`, and 0 where the original will not raise
/// (`sub_140121280`).
fn power(v: f32, e: f32) -> f32 {
    if (v < EPSILON && e < 1.0) || (v.abs() < EPSILON && e < EPSILON) {
        0.0
    } else {
        v.powf(e)
    }
}

/// The angle from `a` to `b`, both one long, in radians: the way that
/// turns x toward y when it is more than nothing (`sub_1400C83C0`).
pub(super) fn angle(a: [f32; 2], b: [f32; 2]) -> f32 {
    let d = a[1] * b[1] + a[0] * b[0];
    let d = if d > -1.0 {
        if d >= 1.0 {
            1.0
        } else {
            d
        }
    } else {
        -1.0
    };
    let t = d.acos();
    let off = |t: f32| {
        let (s, c) = t.sin_cos();
        (b[0] - (a[0] * c - a[1] * s)).abs() + (b[1] - (a[0] * s + a[1] * c)).abs()
    };
    if off(-t) <= off(t) {
        -t
    } else {
        t
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A gate of a type with its slots at the start of lists of its own,
    /// set by what `set` does to a component that states nothing.
    struct Bench {
        gate: Gate,
        bools: [bool; 4],
        numbers: [f32; 7],
        programs: Vec<Op>,
    }

    fn bench(gate_type: u8, set: impl FnOnce(&mut GateSettings)) -> Bench {
        let mut settings = GateSettings::unstated(0, 0);
        set(&mut settings);
        let (mut bools, mut numbers, mut programs) = ([false; 4], [0.0; 7], Vec::new());
        let mount = Mount::new([0; 3], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]);
        let gate = Gate::new(u32::from(gate_type), Some(&settings), [0, 0, 0], &mount, &mut programs, &mut bools, &mut numbers);
        Bench { gate, bools, numbers, programs }
    }

    impl Bench {
        /// One tick with these on its inputs; what its first on/off and
        /// its first number output are after it.
        fn tick(&mut self, on_off: [bool; 2], given: [f32; 3]) -> (bool, f32) {
            self.bools[..2].copy_from_slice(&on_off);
            self.numbers[..3].copy_from_slice(&given);
            self.gate.tick(&mut self.bools, &mut self.numbers, &self.programs, None);
            (self.bools[2], self.numbers[3])
        }

        fn on(&mut self, a: bool, b: bool) -> bool {
            self.tick([a, b], [0.0; 3]).0
        }

        fn number(&mut self, given: [f32; 3]) -> f32 {
            self.tick([false; 2], given).1
        }
    }

    /// `sub_1402D7680`'s prologue: damage 1 flickers by the voxel's phase
    /// (off from count `phase + 6`, back to 0 past `phase + 5 (phase % 5
    /// + 2)`), damage above 1 holds the outputs at nothing; `sub_1402D6090`
    /// sets the phase.
    #[test]
    fn a_damaged_gate_flickers_then_goes_dark() {
        assert_eq!(flicker_phase([0, 0, 0]), 31744 % 30);
        assert_eq!(flicker_phase([-5, 1, 30]), ((7 * -5 + 11 + 13 * 30 + 31744) as u32) % 30);
        let mut g = bench(CONSTANT_ON, |_| {});
        g.gate.flicker_phase = 4;
        g.bools[2] = true;
        g.numbers[3..7].copy_from_slice(&[1.0, 2.0, 3.0, 4.0]);
        // Counts 1..9 work, 10 (> 4 + 5) is off; past 4 + 5 * 6 = 34 back to 0.
        let mut offs = Vec::new();
        for _ in 0..36 {
            let (off, _) = g.gate.damaged(1, &mut g.bools, &mut g.numbers);
            offs.push(off);
        }
        assert!(offs[..9].iter().all(|o| !o) && offs[9..35].iter().all(|o| *o) && !offs[35], "{offs:?}");
        assert_eq!(g.gate.damage_counter, 1);
        assert!(!g.bools[2] && g.numbers[3..7] == [0.0; 4]);
        g.numbers[4] = 7.0;
        let counter = g.gate.damage_counter;
        assert_eq!(g.gate.damaged(2, &mut g.bools, &mut g.numbers), (true, true));
        assert_eq!((g.numbers[4], g.gate.damage_counter), (0.0, counter));
        assert_eq!(g.gate.damaged(0, &mut g.bools, &mut g.numbers), (false, false));
    }

    #[test]
    fn the_on_off_gates() {
        let table = |gate_type: u8| {
            let mut g = bench(gate_type, |_| {});
            [(false, false), (true, false), (false, true), (true, true)].map(|(a, b)| g.on(a, b))
        };
        assert_eq!(table(AND), [false, false, false, true]);
        assert_eq!(table(OR), [false, true, true, true]);
        assert_eq!(table(XOR), [false, true, true, false]);
        assert_eq!(table(NOT), [true, false, true, false]);
        assert_eq!(table(CONSTANT_ON), [true; 4]);
        // Before any tick: a NOT and a constant are on, the others off.
        assert_eq!([AND, OR, XOR, NOT, CONSTANT_ON].map(|t| bench(t, |_| {}).bools[2]), [false, false, false, true, true]);
        // A type that is not worked out does nothing.
        let mut junction = bench(46, |_| {});
        assert!(!junction.gate.simulated && !junction.on(true, true) && !is_simulated(21) && is_simulated(49) && is_sensor(49) && !is_sensor(45));
        assert!(is_simulated(50) && is_sensor(50) && !is_simulated(58));
        // What a gate last saw is kept, and a tick that changes nothing
        // says so.
        let mut and = bench(AND, |_| {});
        assert!(and.gate.tick(&mut [true, true, false, false], &mut [0.0; 7], &[], None));
        assert!((and.gate.input_bool_1_val, and.gate.input_bool_2_val) == (true, true));
        assert!(!and.gate.tick(&mut [true, true, true, false], &mut [0.0; 7], &[], None));
    }

    #[test]
    fn the_number_gates() {
        let of = |gate_type: u8, given: [f32; 3]| bench(gate_type, |_| {}).number(given);
        assert_eq!((of(ADD, [2.0, 3.0, 0.0]), of(SUBTRACT, [2.0, 3.0, 0.0]), of(MULTIPLY, [2.0, 3.0, 0.0])), (5.0, -1.0, 6.0));
        assert_eq!((of(INVERT, [2.5, 0.0, 0.0]), of(ABS, [-2.5, 0.0, 0.0]), of(MODULO, [7.5, 2.0, 0.0]), of(MODULO, [-7.5, 2.0, 0.0])), (-2.5, 2.5, 1.5, -1.5));
        // By nothing: nothing, and for the division its error.
        assert_eq!(of(MODULO, [7.5, 0.0000005, 0.0]), 0.0);
        let mut divide = bench(DIVIDE, |_| {});
        assert!(divide.bools[2], "nothing by nothing before the first tick");
        assert_eq!(divide.tick([false; 2], [3.0, 4.0, 0.0]), (false, 0.75));
        assert_eq!(divide.tick([false; 2], [3.0, 0.0, 0.0]), (true, 0.0));
        // What is past all numbers is nothing; what is no number stays.
        assert_eq!(of(MULTIPLY, [f32::MAX, 10.0, 0.0]), 0.0);
        assert!(of(ADD, [f32::NAN, 1.0, 0.0]).is_nan());
        // An inverter gives -0 from the start, as the original's state has
        // it.
        assert_eq!(bench(INVERT, |_| {}).numbers[3].to_bits(), (-0.0f32).to_bits());
        // Comparisons, on the on/off output.
        let compare = |gate_type: u8, a: f32, b: f32| bench(gate_type, |_| {}).tick([false; 2], [a, b, 0.0]).0;
        assert_eq!([compare(LESS_THAN, 1.0, 2.0), compare(LESS_THAN, 2.0, 2.0), compare(GREATER_THAN, 3.0, 2.0), compare(GREATER_THAN, 2.0, 2.0)], [true, false, true, false]);
        // Constants.
        let mut constant = bench(CONSTANT, |s| s.property_output_float_val = Some(17.5));
        assert_eq!((constant.numbers[3], constant.number([0.0; 3])), (17.5, 17.5));
        // A threshold and a clamp, their ends the right way round whichever
        // way they are stated.
        let mut threshold = bench(THRESHOLD, |s| (s.min_threshold, s.max_threshold) = (Some(28.0), Some(10.0)));
        assert_eq!(threshold.gate.settings[..2], [10.0, 28.0]);
        assert!(!threshold.bools[2]);
        assert_eq!([9.9, 10.0, 28.0, 28.1, f32::NAN].map(|v| threshold.tick([false; 2], [v, 0.0, 0.0]).0), [false, true, true, false, false]);
        assert!(bench(THRESHOLD, |s| (s.min_threshold, s.max_threshold) = (Some(-1.0), Some(1.0))).bools[2], "nothing lies within it from the start");
        let mut clamp = bench(CLAMP, |s| (s.min_threshold, s.max_threshold) = (Some(1.0), Some(5.0)));
        assert_eq!(clamp.numbers[3], 1.0);
        assert_eq!([0.0, 3.0, 7.0].map(|v| clamp.number([v, 0.0, 0.0])), [1.0, 3.0, 5.0]);
        // The switches: a number to one of two outputs, one of two numbers
        // to an output.
        let mut switch = bench(SWITCH, |_| {});
        switch.tick([true, false], [4.0, 0.0, 0.0]);
        assert_eq!(switch.numbers[3..5], [4.0, 0.0]);
        switch.tick([false, false], [4.0, 0.0, 0.0]);
        assert_eq!(switch.numbers[3..5], [0.0, 4.0]);
        let mut choose = bench(SWITCH_INPUT, |_| {});
        assert_eq!((choose.tick([true, false], [4.0, 6.0, 0.0]).1, choose.tick([false, false], [4.0, 6.0, 0.0]).1), (4.0, 6.0));
    }

    #[test]
    fn the_function_blocks() {
        // The tractor's: half of what comes in, and one with a constant.
        let mut half = bench(FUNCTION, |s| s.property_text = "x*0.5".into());
        assert_eq!((half.numbers[3], half.number([0.5, 0.0, 0.0]), half.gate.output_float_val), (0.0, 0.25, 0.25));
        let mut idle = bench(FUNCTION, |s| s.property_text = "abs(x)*0.5+0.5".into());
        assert_eq!(idle.numbers[3], 0.5, "worked out once before the first tick");
        assert_eq!((idle.number([-1.0, 0.0, 0.0]), idle.number([0.0; 3])), (1.0, 0.5));
        let mut three = bench(FUNCTION, |s| s.property_text = "clamp(x+y*z,-1,1)".into());
        assert_eq!((three.number([0.25, 0.5, 0.5]), three.number([0.25, 2.0, 2.0])), (0.5, 1.0));
        // Only when an input is other than last tick: an output that
        // something else has written stays until then.
        three.numbers[3] = 9.0;
        assert_eq!((three.number([0.25, 2.0, 2.0]), three.number([0.0, 2.0, 2.0])), (9.0, 1.0));
        // What is no expression gives nothing, and what is none after the
        // original's sieve neither.
        assert_eq!((bench(FUNCTION, |s| s.property_text = "x+".into()).number([1.0, 0.0, 0.0]), bench(FUNCTION, |_| {}).number([1.0, 0.0, 0.0])), (0.0, 0.0));
        // Sine and its like, on turns; the cosine of nothing before the
        // first tick.
        let of = |func_type: u32, v: f32| bench(TRIGONOMETRY, |s| s.func_type = func_type).number([v, 0.0, 0.0]);
        assert!((of(0, 0.25) - 1.0).abs() < 1e-6 && (of(1, 0.5) + 1.0).abs() < 1e-6 && (of(2, 0.125) - 1.0).abs() < 1e-6);
        assert!((of(3, 1.0) - 0.25).abs() < 1e-6 && (of(4, -1.0) - 0.5).abs() < 1e-6 && (of(5, 1.0) - 0.125).abs() < 1e-6);
        assert_eq!((of(3, 1.5), of(4, -1.5), of(6, 1.0)), (0.0, 0.0, 0.0));
        assert_eq!((bench(TRIGONOMETRY, |s| s.func_type = 1).numbers[3], bench(TRIGONOMETRY, |s| s.func_type = 4).numbers[3]), (1.0, 0.25));
        // Powers: the square when nothing is stated; nothing or less to a
        // power below 1 is nothing.
        let to = |e: Option<f32>, v: f32| bench(EXPONENT, |s| s.exp = e).number([v, 0.0, 0.0]);
        assert_eq!((to(None, 3.0), to(Some(3.0), -2.0), to(Some(0.5), 9.0), to(Some(0.5), -9.0), to(Some(0.0), 0.0)), (9.0, -8.0, 3.0, 0.0, 0.0));
    }

    #[test]
    fn memories_and_counters() {
        // Push to toggle: every time the input goes on.
        let mut toggle = bench(PUSH_TO_TOGGLE, |_| {});
        assert_eq!([true, true, false, true, false, false].map(|v| toggle.on(v, false)), [true, true, true, false, false, false]);
        // SR: set, reset, reset wins; nothing happens while the inputs
        // stay as they are. The second output is the other way round, from
        // the start.
        let mut sr = bench(SR_LATCH, |_| {});
        assert_eq!(sr.bools[2..], [false, true]);
        assert_eq!([(true, false), (false, false), (false, true), (true, true), (true, false)].map(|(s, r)| sr.on(s, r)), [true, true, false, false, true]);
        assert_eq!((sr.bools[3], sr.gate.output_bool_val), (false, true));
        // JK: both together turn it over, once for each time they come.
        let mut jk = bench(JK_FLIP_FLOP, |_| {});
        assert_eq!([(true, false), (true, true), (true, true), (false, false), (true, true), (false, true)].map(|(j, k)| jk.on(j, k)), [true, false, false, false, true, false]);
        assert!(jk.bools[3]);
        // A register: set takes the number, clear puts back what it is set
        // to, which it also has from the start.
        let mut register = bench(REGISTER, |s| s.property_output_float_val = Some(-1.0));
        assert_eq!(register.numbers[3], -1.0);
        assert_eq!([(false, false, 5.0), (true, false, 5.0), (false, false, 7.0), (true, true, 7.0), (false, false, 7.0)].map(|(set, clear, v)| register.tick([set, clear], [v, 0.0, 0.0]).1), [-1.0, 5.0, 5.0, -1.0, -1.0]);
        // Counters: one adds what comes in each tick, one goes to and fro
        // between -1 and 1.
        let mut counter = bench(COUNTER, |_| {});
        assert_eq!([0.5, 0.5, -2.0].map(|v| counter.number([v, 0.0, 0.0])), [0.5, 1.0, -1.0]);
        let mut ping_pong = bench(PING_PONG, |_| {});
        assert_eq!([0.75, 0.75, 0.75, 0.75, 0.75, 0.75].map(|v| ping_pong.number([v, 0.0, 0.0])), [0.75, 1.0, 0.25, -0.5, -1.0, -0.25]);
        // Up and down: a fifth of its range a second when nothing is
        // stated, from its start, never past its ends.
        let mut lever = bench(UP_DOWN, |s| (s.min_lever_value, s.max_lever_value, s.starting_lever_value, s.sensitivity) = (Some(10.0), Some(0.0), Some(4.0), 0.5));
        assert_eq!((lever.numbers[3], lever.gate.settings[..3].to_vec()), (4.0, vec![0.0, 10.0, 0.5]));
        for _ in 0..60 {
            lever.on(true, false);
        }
        assert!((lever.numbers[3] - 9.0).abs() < 1e-4, "{}", lever.numbers[3]);
        for _ in 0..60 {
            lever.on(true, false);
        }
        assert_eq!(lever.numbers[3], 10.0);
        for _ in 0..30 {
            lever.tick([false, true], [-1.0, 0.0, 0.0]);
        }
        assert!((lever.numbers[3] - 5.0).abs() < 1e-4, "{}", lever.numbers[3]);
        lever.tick([false; 2], [0.0; 3]);
        assert!(!lever.gate.tick(&mut lever.bools, &mut lever.numbers, &[], None) && (lever.numbers[3] - 5.0).abs() < 1e-4, "left alone it stays");
        assert_eq!(bench(UP_DOWN, |_| {}).gate.settings[..3], [-1.0, 1.0, 0.2]);
    }

    #[test]
    fn timers() {
        // Blink: on for the second time, off for the first, while its
        // input is on.
        let mut blink = bench(BLINK, |s| (s.timer_scalar_1, s.timer_scalar_2) = (0.05, 0.034));
        assert_eq!(blink.gate.ticks, [3, 2]);
        let seen: Vec<bool> = (0..12).map(|_| blink.on(true, false)).collect();
        assert_eq!(seen, [true, true, false, false, false, true, true, false, false, false, true, true]);
        assert!(!blink.on(false, false) && blink.gate.timer == 0);
        // Delay: what the input has been for the whole of its time; a
        // change in between starts the time anew.
        let mut delay = bench(DELAY, |s| s.timer_scalar_1 = 0.05);
        let seen: Vec<bool> = [true, true, true, true, true, false, true, false, false, false, false].iter().map(|v| delay.on(*v, false)).collect();
        assert_eq!(seen, [false, false, false, true, true, true, true, true, true, true, false]);
        // One that states no time never gives anything.
        let mut none = bench(DELAY, |_| {});
        assert!(!(0..10).any(|_| none.on(true, false)));
        // A capacitor: on a tick after its input has been on for the
        // first time, off a tick after it has been off for the second.
        let mut capacitor = bench(CAPACITOR, |s| (s.timer_scalar_1, s.timer_scalar_2) = (0.034, 0.05));
        assert_eq!(capacitor.gate.ticks, [2, 3]);
        let given = [true, true, true, true, false, false, false, false, false, true, false, true, true, true];
        let seen: Vec<bool> = given.iter().map(|v| capacitor.on(*v, false)).collect();
        assert_eq!(seen, [false, false, true, true, true, true, true, false, false, false, false, false, false, true]);
        assert!(capacitor.gate.output_bool_val);
        // The tractor's starter: no time to charge, two seconds to let go.
        let mut starter = bench(CAPACITOR, |s| s.timer_scalar_2 = 2.0);
        assert!(starter.on(true, false));
        assert_eq!((0..125).filter(|_| starter.on(false, false)).count(), 120);
    }

    #[test]
    fn a_pid_controller() {
        let mut pid = bench(PID, |s| {
            (s.pid_controller_ki, s.pid_controller_kp, s.pid_controller_kd, s.pid_controller_max_error) = (Some(0.01), Some(0.5), Some(0.1), Some(0.5));
        });
        // Off: nothing.
        assert_eq!(pid.tick([false; 2], [1.0, 3.0, 0.0]).1, 0.0);
        // On: the error is the setpoint less the process variable; no
        // difference in the first tick.
        let first = pid.tick([true, false], [1.0, 3.0, 0.0]).1;
        assert!((first - (0.01 * 2.0 + 0.5 * 2.0)).abs() < 1e-6, "{first}");
        let second = pid.tick([true, false], [2.0, 3.0, 0.0]).1;
        assert!((second - (0.01 * 3.0 + 0.5 * 1.0 + 0.1 * -1.0)).abs() < 1e-6, "{second}");
        // The sum is held within what the most it may give allows.
        for _ in 0..100 {
            pid.tick([true, false], [0.0, 3.0, 0.0]);
        }
        assert_eq!((pid.gate.pid_controller_error, pid.gate.pid_controller_prev_error), (50.0, 3.0));
        // Off again: all of it forgotten.
        assert_eq!(pid.tick([false; 2], [0.0, 3.0, 0.0]).1, 0.0);
        assert_eq!((pid.gate.pid_controller_error, pid.gate.pid_controller_prev_error, pid.gate.input_bool_2_val), (0.0, 0.0, false));
        // One that states nothing: all three are 1 and nothing holds the sum.
        let mut plain = bench(PID, |_| {});
        assert_eq!((plain.tick([true, false], [0.0, 1.0, 0.0]).1, plain.tick([true, false], [0.0, 1.0, 0.0]).1), (2.0, 3.0));
    }

    #[test]
    fn sensors_of_the_vehicles_own_body() {
        // A sensor two metres up the body's y, turned as its vehicle
        // states it; the body stands upright at a place, moves and turns.
        let sensor = |gate_type: u8, rotation: [i32; 9], mirror: u8, lss_mode: u32| {
            let mut settings = GateSettings::unstated(0, 0);
            settings.lss_mode = lss_mode;
            let mount = Mount::new([0, 8, 0], rotation, mirror, [0.0; 3]);
            Gate::new(u32::from(gate_type), Some(&settings), [0, 0, 0], &mount, &mut Vec::new(), &mut [false; 4], &mut [0.0; 7])
        };
        let plain = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        let read = |gate: &mut Gate, frame: &BodyFrame| {
            let mut numbers = [0.0f32; 7];
            gate.tick(&mut [false; 4], &mut numbers, &[], Some(frame));
            [numbers[3], numbers[4]]
        };
        let upright = [0.0, 0.0, 0.0, 1.0];
        let frame = BodyFrame::new([100.0, 50.0, -30.0], upright, [3.0, 1.0, 4.0], [0.0, 0.5, 0.0], 1000.0);
        assert_eq!(read(&mut sensor(ALTIMETER, plain, 0, 0), &frame), [52.0, 0.0]);
        assert_eq!(read(&mut sensor(GPS, plain, 0, 0), &frame), [100.0, -30.0]);
        // The sensor is on the axis the body turns about: it moves as the
        // body does. All of it, upward, over the ground, along its own y.
        let speeds = [0, 3, 2, 1].map(|mode| read(&mut sensor(LINEAR_SPEED, plain, 0, mode), &frame)[0]);
        assert_eq!(speeds, [26.0f32.sqrt(), 1.0, 5.0, 1.0]);
        // Lying along the body's z, its y is the body's z: 4 that way; and
        // mirrored in y, the other way.
        let along_z = [1, 0, 0, 0, 0, 1, 0, -1, 0];
        assert_eq!((read(&mut sensor(LINEAR_SPEED, along_z, 0, 1), &frame)[0], read(&mut sensor(LINEAR_SPEED, along_z, 2, 1), &frame)[0]), (4.0, -4.0));
        // A sensor off the axis is carried round it as well.
        let mut far = sensor(LINEAR_SPEED, plain, 0, 0);
        far.settings = [2.0, 0.0, 0.0, 0.0];
        assert_eq!(read(&mut far, &frame)[0], (9.0f32 + 1.0 + 9.0).sqrt());
        // Half a radian a second about y, in turns; none about z.
        let turns = read(&mut sensor(ANGULAR_SPEED, plain, 0, 0), &frame)[0];
        assert!((turns - 0.5 / TURN).abs() < 1e-7 && read(&mut sensor(ANGULAR_SPEED, along_z, 0, 0), &frame)[0] == 0.0);
        // Upright, the sensor's y points up: a quarter turn. With the body
        // rolled a quarter turn about z it lies level; lying along z it
        // is level in an upright body.
        assert!((read(&mut sensor(TILT, plain, 0, 0), &frame)[0] - 0.25).abs() < 1e-6);
        assert_eq!(read(&mut sensor(TILT, along_z, 0, 0), &frame)[0], 0.0);
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let rolled = BodyFrame::new([0.0; 3], [0.0, 0.0, h, h], [0.0; 3], [0.0; 3], 1.0);
        assert!(read(&mut sensor(TILT, plain, 0, 0), &rolled)[0].abs() < 1e-6);
        // A compass points along its x. Lying along the body's z it
        // reads north in an upright body; as built along x, east, which
        // is a quarter turn below nothing; turned round, west.
        let north = [0, 0, 1, 0, 1, 0, -1, 0, 0];
        assert_eq!(read(&mut sensor(COMPASS, north, 0, 0), &frame)[0], 0.0);
        assert!((read(&mut sensor(COMPASS, plain, 0, 0), &frame)[0] + 0.25).abs() < 1e-6);
        assert!((read(&mut sensor(COMPASS, plain, 1, 0), &frame)[0] - 0.25).abs() < 1e-6);
        // With the body turned a quarter about y, x is where z was not:
        // what read north reads east or west.
        let turned = BodyFrame::new([0.0; 3], [0.0, h, 0.0, h], [0.0; 3], [0.0; 3], 1.0);
        assert!((read(&mut sensor(COMPASS, north, 0, 0), &turned)[0].abs() - 0.25).abs() < 1e-6);
        // Past the top of the world: nothing.
        let high = BodyFrame::new([0.0, 40001.0, 0.0], upright, [3.0, 1.0, 4.0], [0.0; 3], 1.0);
        assert_eq!((read(&mut sensor(ALTIMETER, plain, 0, 0), &high), read(&mut sensor(GPS, plain, 0, 0), &high), read(&mut sensor(LINEAR_SPEED, plain, 0, 0), &high)), ([0.0; 2], [0.0; 2], [0.0; 2]));
        // Without a body's frame a sensor leaves its outputs alone.
        let mut numbers = [0.0, 0.0, 0.0, 7.0, 0.0, 0.0, 0.0];
        assert!(!sensor(ALTIMETER, plain, 0, 0).tick(&mut [false; 4], &mut numbers, &[], None) && numbers[3] == 7.0);
    }

    #[test]
    fn the_angle_between_two_directions() {
        let h = std::f32::consts::FRAC_PI_2;
        assert_eq!(angle([0.0, 1.0], [0.0, 1.0]), 0.0);
        assert!((angle([1.0, 0.0], [0.0, 1.0]) - h).abs() < 1e-6 && (angle([0.0, 1.0], [1.0, 0.0]) + h).abs() < 1e-6);
        // Half a turn is the lesser of the two.
        assert!((angle([0.0, 1.0], [0.0, -1.0]) + 2.0 * h).abs() < 1e-6);
    }
}
