//! Parts of the logic that sit beside the buttons and lamps: the turning
//! light and the searchlight (class 11), the colour lights (class 38 of
//! `composite_type` 0 and 1), the manual valve and pump as far as a
//! player's press goes (class 24 of `water_component_type` 21 and 22),
//! and the class-16 types that only keep a state or draw electricity
//! (46 rail junction, 51 microphone, 52 speaker, 60 sonar jammer).
//!
//! Each follows its tick in the original, named where it is; electricity
//! is the vehicle's [`Grid`], as for the parts that drive.

use crate::blueprint::Display;
use crate::chip::Composite;
use crate::drive::power::Grid;
use super::gate::Gate;
use super::Shown;

/// The classes here: the turning light (11), the parachute (35), the
/// reaction wheel (60).
pub const CLASS_LIGHT_DYNAMIC: u32 = 11;
pub const CLASS_PARACHUTE: u32 = 35;
pub const CLASS_STABILIZER: u32 = 60;
/// The definition flag of a turning light that spins (bit 32 of
/// `def+648`, 0x1402AD757).
pub const FLAG_SPINS: u64 = 1 << 32;

/// What a lit lamp draws each tick (`sub_1402AB720`, `sub_1402AD5E0`,
/// `sub_1402B29A0`: 0.0001).
pub const LAMP_DRAW: f32 = 0.0001;

/// A turning light (class 11, `c_scene_vehicle_component_light_dynamic`,
/// vtable 0x140976940; tick `sub_1402AD5E0`, state `sub_1402AD230`): a
/// light whose definition has flag bit 32 spins while lit and powered
/// (`rotating_light`); one without turns toward its "Rotation" input
/// (`searchlight`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LightDynamic {
    /// Slots: "Light Switch" (on/off), the number it turns by.
    pub input: u32,
    pub pivot: u32,
    pub electric: u32,
    pub light_is_on: bool,
    /// `light_rotation` (`comp+1700`), `input_rotation` (`+1696`), the
    /// angle a tick ago (`+1704`, not kept in the state).
    pub light_rotation: f32,
    pub input_rotation: f32,
    pub last_rotation: f32,
    /// `rotation_speed` (`+1708`, turns a minute), whether it spins (flag
    /// bit 32, `def+648`), its turning's ends (`dynamic_min_rotation`,
    /// `dynamic_max_rotation`, `def+3640`, `+3644`).
    pub rotation_speed: f32,
    pub spins: bool,
    pub ends: [f32; 2],
    /// How a mirrored part spins: the other way for a y mirror, and the
    /// other way and half a turn on for the mirror across its axis
    /// (0x1402AD7AD..0x1402AD866).
    pub mirror_y: bool,
    pub flip: bool,
}

/// A full turn and half of one, and a turn a minute as radians a tick
/// (0x1409ADC08, 0x1409ADDB0, 0x1409AD42C).
const PI: f32 = 3.1415927;
const TWO_PI: f32 = 6.2831855;
const RPM: f32 = 0.10471966;
/// The most a searchlight turns in a tick (0x1409AD304, 0x1409AE1D8).
const PIVOT_STEP: f32 = 0.01;

impl LightDynamic {
    /// `axes` are the definition's `dynamic_rotation_axes`, `mirror` the
    /// component's mirror bits (x 1, y 2, z 4).
    pub fn new(input: u32, pivot: u32, electric: u32, rotation_speed: f32, spins: bool, ends: [f32; 2], axes: [f32; 3], mirror: u8) -> LightDynamic {
        let [x, y, z] = axes;
        let across = y * 0.0;
        // The first of the axis's z, y and x that is not 0 picks the
        // mirror bit that turns it round.
        let flip = if across - z != 0.0 || (across - z).is_nan() {
            mirror & 1 != 0
        } else if z * 0.0 - x * 0.0 != 0.0 || (z * 0.0 - x * 0.0).is_nan() {
            mirror & 2 != 0
        } else if x - across != 0.0 || (x - across).is_nan() {
            mirror & 4 != 0
        } else {
            false
        };
        LightDynamic {
            input,
            pivot,
            electric,
            light_is_on: false,
            light_rotation: 0.0,
            input_rotation: 0.0,
            last_rotation: 0.0,
            rotation_speed,
            spins,
            ends,
            mirror_y: mirror & 2 != 0,
            flip,
        }
    }

    /// One tick (`sub_1402AD5E0`; `sub_140301EB0` in v1.15.33). `shines` is
    /// whether its damage lets it shine: dark, it draws nothing and one
    /// that spins stands, but a searchlight still turns.
    pub fn tick(&mut self, bools: &[bool], numbers: &[f32], power: &mut Grid, shines: bool) {
        let on = shines && bools[self.input as usize];
        self.light_is_on = on;
        if on {
            power.consume(self.electric, LAMP_DRAW);
        }
        if on && self.light_is_on && self.spins {
            if power.held_level(self.electric) > 0.0 {
                let mut step = self.rotation_speed * RPM;
                if self.mirror_y {
                    step *= -1.0;
                }
                if self.flip {
                    step = step * -1.0 - PI;
                }
                let mut r = step + self.light_rotation;
                if r > PI {
                    r -= TWO_PI;
                }
                if r <= -PI {
                    r += TWO_PI;
                }
                self.light_rotation = r;
            }
        } else if !self.spins {
            // `maxss` with -1 first: what is no number is -1.
            let input = numbers[self.pivot as usize];
            let c = if input > -1.0 { input } else { -1.0 }.min(1.0);
            self.input_rotation = c;
            let [low, high] = self.ends;
            let target = (c + 1.0) * 0.5 * (high - low);
            let level = power.held_level(self.electric);
            let mut d = (target + low) - self.light_rotation;
            if d <= -PIVOT_STEP || !(PIVOT_STEP > d) {
                d = if d > -PIVOT_STEP { PIVOT_STEP } else { -PIVOT_STEP };
            }
            self.light_rotation += d * level;
        }
        self.last_rotation = self.light_rotation;
    }

    /// Its state: the light's (`input_value` at 8, the electric slot at
    /// 145, `light_is_on` 5 bytes from the light's end), then
    /// `light_rotation`, `input_rotation`, `input_light_pivot`.
    pub fn write_state(&self, bools: &[bool], numbers: &[f32], power: &Grid, state: &mut [u8]) {
        let len = state.len();
        if len != 178 && len != 322 {
            return;
        }
        state[8] = u8::from(bools[self.input as usize]);
        crate::drive::power::write_slot(state, 145, power.slots.get(self.electric as usize));
        state[len - 17] = u8::from(self.light_is_on);
        state[len - 12..len - 8].copy_from_slice(&self.light_rotation.to_le_bytes());
        state[len - 8..len - 4].copy_from_slice(&self.input_rotation.to_le_bytes());
        state[len - 4..].copy_from_slice(&numbers[self.pivot as usize].to_le_bytes());
    }

    /// The other way about.
    pub fn read_state(&mut self, bools: &mut [bool], numbers: &mut [f32], power: &mut Grid, state: &[u8]) {
        let len = state.len();
        if len != 178 && len != 322 {
            return;
        }
        bools[self.input as usize] = state[8] != 0;
        crate::drive::power::read_slot(state, 145, power.slots.get_mut(self.electric as usize));
        self.light_is_on = state[len - 17] != 0;
        self.light_rotation = crate::state::f32_at(state, len - 12);
        self.input_rotation = crate::state::f32_at(state, len - 8);
        numbers[self.pivot as usize] = crate::state::f32_at(state, len - 4);
    }
}

/// A colour light (class 38 of `composite_type` 0 `small_light_rgb` or
/// 1 `indicator_rgb`; `sub_1402B29A0` from 0x1402B31DD): lit when the
/// three channels it takes of its composite add up to more than 0.01
/// (`color_mode` 0, red, green, blue each held to 0..1) or the third one
/// does (`color_mode` 1); other modes leave it as it was.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ColourLight {
    pub input: u32,
    pub electric: u32,
    pub channels: [u32; 3],
    pub mode: u32,
    pub light_is_on: bool,
}

/// `if v > 0 { min(v, 1) } else { 0 }`: what is no number is 0.
fn unit(v: f32) -> f32 {
    if v > 0.0 {
        if v >= 1.0 {
            1.0
        } else {
            v
        }
    } else {
        0.0
    }
}

impl ColourLight {
    /// One tick; `shines` is whether its damage lets it
    /// (`sub_140307230` from line 487).
    pub fn tick(&mut self, composites: &[Composite], power: &mut Grid, shines: bool) {
        let c = &composites[self.input as usize];
        let channel = |k: usize| c.numbers[(self.channels[k] & 0x1F) as usize];
        match self.mode {
            0 => self.light_is_on = unit(channel(1)) + unit(channel(0)) + unit(channel(2)) > 0.01,
            1 => self.light_is_on = unit(channel(2)) > 0.01,
            _ => {}
        }
        self.light_is_on &= shines;
        // Lit, it draws from its store (0x1402B3393).
        if self.light_is_on {
            power.consume(self.electric, LAMP_DRAW);
        }
    }

    /// Its state: no instruments, so the panel's slots, electric slot,
    /// `light_is_on` and `damage_counter` (302 bytes).
    pub fn write_state(&self, power: &Grid, state: &mut [u8]) {
        let len = state.len();
        if len != 302 {
            return;
        }
        crate::drive::power::write_slot(state, len - 21, power.slots.get(self.electric as usize));
        state[len - 5] = u8::from(self.light_is_on);
    }

    /// The other way about.
    pub fn read_state(&mut self, power: &mut Grid, state: &[u8]) {
        let len = state.len();
        if len != 302 {
            return;
        }
        crate::drive::power::read_slot(state, len - 21, power.slots.get_mut(self.electric as usize));
        self.light_is_on = state[len - 5] != 0;
    }
}

/// A manual valve (`water_component_type` 21) or manual pump (22) of class
/// 24, as far as presses go (`sub_14030B300`, release `sub_14030B2F0`):
/// `input_interactive` (`comp+2357`) is what the fluids are to read; a
/// valve also marks its change (`comp+2288`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Valve {
    pub kind: u32,
    pub input_interactive: bool,
    pub changed: bool,
}

impl Valve {
    pub fn press(&mut self, pressed: bool, damaged: bool) {
        match self.kind {
            21 if pressed => {
                self.changed = true;
                self.input_interactive = !self.input_interactive;
            }
            22 if !damaged => self.input_interactive = pressed,
            _ => {}
        }
    }

    pub fn release(&mut self) {
        self.input_interactive = false;
    }

    /// `input_interactive` in a class-24 state (583 bytes, at 380).
    pub fn write_state(&self, state: &mut [u8]) {
        if state.len() == 583 {
            state[380] = u8::from(self.input_interactive);
        }
    }

    /// The other way about.
    pub fn read_state(&mut self, state: &[u8]) {
        if state.len() == 583 {
            self.input_interactive = state[380] != 0;
        }
    }
}

/// Which of an instrument panel's four instruments a press at `point`
/// (the component's own frame) is on: x > 0 the first two, z > 0 the
/// first of each pair (`sub_1402B4BB0`, `sub_1402B4D10`).
fn quadrant(point: [f32; 3]) -> usize {
    match (point[0] <= 0.0, point[2] > 0.0) {
        (false, true) => 0,
        (false, false) => 1,
        (true, true) => 2,
        (true, false) => 3,
    }
}

/// Whether a press at `point` reaches an instrument that takes one: of
/// type 3, 8 or 11 (`sub_1402B4BB0`, mask 0x908 at 0x1402B4BE4). The
/// caller presses only then; a release of everything goes through all
/// the same (`sub_1405F48C0`).
pub fn panel_can_press(displays: &[Option<Display>; 4], point: [f32; 3]) -> bool {
    displays[quadrant(point)].is_some_and(|d| matches!(d.kind, 3 | 8 | 11))
}

/// A press on an instrument panel (`sub_1402B4D10`): a button or switch
/// (types 3, 8) of mode 1 turns over on a press, of mode 0 follows it,
/// both only while the panel was powered at its last tick (`comp+1585`);
/// type 11 turns over on a press, powered or not.
pub fn panel_press(displays: &[Option<Display>; 4], shown: &mut [Shown; 4], powered: bool, pressed: bool, point: [f32; 3]) {
    let at = quadrant(point);
    let Some(d) = displays[at] else { return };
    let s = &mut shown[at];
    match d.kind {
        3 | 8 if d.mode == 1 => {
            if pressed && powered {
                s.on = !s.on;
            }
        }
        3 | 8 if d.mode == 0 => {
            if powered {
                s.on = pressed;
            }
        }
        11 if pressed => s.on = !s.on,
        _ => {}
    }
}

/// A release of everything on a panel (`sub_1402B4C70`): the buttons of
/// types 3 and 8 that follow the press (mode 0) let go.
pub fn panel_release(displays: &[Option<Display>; 4], shown: &mut [Shown; 4]) {
    for (d, s) in displays.iter().zip(shown.iter_mut()) {
        if let Some(d) = d {
            if matches!(d.kind, 3 | 8) && d.mode == 0 {
                s.on = false;
            }
        }
    }
}

/// Whether a class-16 type is one of [`gate_tick`]'s.
pub fn is_part_gate(gate_type: u32) -> bool {
    matches!(gate_type, 46 | 51 | 52 | 58 | 60)
}

/// The class-16 types whose tick only keeps a state or draws electricity
/// (`sub_1402D7680`, cases 46, 51, 52, 60). The gate's on/off slots are
/// `input_bool_1`, `input_bool_2`, `output_bool`, `output_bool_2`.
pub fn gate_tick(g: &mut Gate, bools: &mut [bool], power: &mut Grid, electric: u32, damaged: bool) -> bool {
    let at = g.bools as usize;
    let before = (g.input_bool_1_val, g.rail_node_state, g.jamming, bools[at + 2]);
    match u32::from(g.gate_type) {
        // A rail junction: it shows its state, then a rising "Toggle
        // Signal" turns it over (0x1402D95AE..0x1402D969C). Which rail it
        // switches is the world's (`sub_1401AF390`), and no rails are
        // simulated here.
        46 => {
            bools[at + 2] = g.rail_node_state;
            let signal = bools[at];
            if signal != g.input_bool_1_val {
                g.input_bool_1_val = signal;
                if signal {
                    g.rail_node_state = !g.rail_node_state;
                }
            }
        }
        // A microphone takes its "Activate" and draws, a speaker draws,
        // while undamaged (`sub_14032B9B0` of v1.15.33, cases 0x33, 0x34);
        // what they hear, and the output that says so, is [`super::audio`]'s.
        51 | 52 => {
            if g.gate_type == 51 {
                g.input_bool_1_val = bools[at];
            }
            if !damaged {
                g.powered = power.consume(electric, 0.0001) > 0.01;
            }
        }
        // A pressure plate: "Pressed" while its plate is pushed in more
        // than 0.1 m along its slider (case 0x3A, 0x1402DB138:
        // `sub_1400EFFE0(comp+0x920) >= -0.1` clears it, else it is set).
        58 => bools[at + 2] = !(g.plate >= super::moving::PLATE_PRESSED),
        // A sonar jammer: the strict negative power check still permits
        // zero charge; its own component damage disables it
        // (sub_1402D7680, case 0x3C).
        60 => {
            g.input_bool_1_val = bools[at];
            if power.level(electric) < 0.0 || damaged || !g.input_bool_1_val {
                g.jamming = false;
            } else {
                g.jamming = true;
                power.consume(electric, 0.01);
            }
        }
        _ => return false,
    }
    before != (g.input_bool_1_val, g.rail_node_state, g.jamming, bools[at + 2])
}

/// What a radar (class 16 type 50) asks of its electric slot a tick,
/// once or, for subtype 3, twice: `sub_140203BB0(comp+840, 0.099999994)`
/// (`sub_1402D7680` case 0x32).
pub const RADAR_DRAW: f32 = 0.099_999_994;

/// The class-16 sensors that draw electricity in their tick
/// (`sub_1402D7680`; each draws from its slot at `comp+0x348`).
pub fn gate_draws(gate_type: u32) -> bool {
    matches!(gate_type, 23 | 30 | 31 | 42 | 48 | 50 | 54 | 55 | 61 | 62)
}

/// A laser point sensor's tick: it works in step C (v1.15.33 0x140330300),
/// once every vehicle has ticked ([`Gate::look_late`]), by the wavelength
/// asked for and the electricity it gets now. Up to a damage of 1 it draws;
/// only undamaged it sees, as far as 2000 m of the level it gets.
pub fn laser_point_power(g: &mut Gate, damage: u32, numbers: &[f32], power: &mut Grid, electric: u32) {
    g.input_float_val[0] = numbers[g.numbers as usize];
    g.late = match damage {
        0 => Some(power.consume(electric, 0.0001) * 2000.0),
        1 => {
            power.consume(electric, 0.0001);
            Some(0.0)
        }
        _ => None,
    };
}

/// What a sensor of [`gate_draws`] draws, at its place in the tick, and
/// whether it then works ([`Gate::powered`]). `bools[g.bools]` is its
/// first on/off input (`comp+360`, value at `+384`).
pub fn gate_power(g: &mut Gate, bools: &[bool], power: &mut Grid, electric: u32) {
    let in_1 = bools[g.bools as usize];
    let mut draw = |amount: f32| power.consume(electric, amount);
    g.powered = match u32::from(g.gate_type) {
        // A distance sensor works while active (always, or by its input
        // for a laser) and given electricity (0x1402D8538..0x1402D85B0).
        23 => (!g.sensor.laser || in_1) && draw(0.0001) > 0.01,
        // A GPS and a physics sensor draw every tick and read nothing
        // without (0x1402D89EB, 0x1402DB2DE).
        30 | 61 => draw(0.0001) > 0.01,
        // A compass and a clock draw while their input is on, and work
        // all the same (0x1402D8A5C, 0x1402D92B2); an astronomy sensor
        // draws every tick and works all the same (0x1402DBADB).
        31 | 42 => {
            if in_1 {
                draw(0.0001);
            }
            true
        }
        62 => {
            draw(0.0001);
            true
        }
        // A radar draws 0.099999994 (the f32 the original passes, one
        // below 0.1), twice for subtype 3, and stands still with less
        // than 0.01 of it (0x1402D9A1F..0x1402D9A4C; subtype is
        // `logic_gate_subtype`, def+3652).
        50 => {
            let mut got = draw(RADAR_DRAW);
            if g.sensor.subtype == 3 {
                got += draw(RADAR_DRAW);
            }
            got > 0.01
        }
        // A transponder and a locator draw while on (0x1402DACA8,
        // 0x1402DAE23).
        54 | 55 => in_1 && draw(0.0001) > 0.01,
        _ => true,
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Case 0x3C stores the input even when damaged; zero electric level
    /// still enables the jammer, while any component damage turns it off.
    #[test]
    fn sonar_jammer_uses_its_own_damage_and_strict_power_check() {
        let mut grid = Grid::default();
        let mut g = Gate::new(60, None, [0, 0, 0], &crate::drive::Mount::new([0, 0, 0], crate::blueprint::DEFAULT_ROTATION, 0, [0.0; 3]), &mut Vec::new(), &mut [false; 4], &mut [0.0; 7]);
        let mut inputs = [true, false, false, false];
        let slot = u32::MAX;
        assert_eq!(grid.level(slot), 0.0);
        assert!(gate_tick(&mut g, &mut inputs, &mut grid, slot, false));
        assert!(g.input_bool_1_val && g.jamming);
        assert!(gate_tick(&mut g, &mut inputs, &mut grid, slot, true));
        assert!(g.input_bool_1_val && !g.jamming);
        assert!(gate_tick(&mut g, &mut inputs, &mut grid, slot, false));
        assert!(g.jamming);
        inputs[0] = false;
        assert!(gate_tick(&mut g, &mut inputs, &mut grid, slot, false));
        assert!(!g.input_bool_1_val && !g.jamming);
    }

    /// A GPS works only with electricity; a compass draws only while its
    /// input is on and works without; a radar of subtype 3 draws 0.2.
    #[test]
    fn sensors_draw_as_the_original() {
        let mut grid = Grid::default();
        let mut g = Gate::new(30, None, [0, 0, 0], &crate::drive::Mount::new([0, 0, 0], crate::blueprint::DEFAULT_ROTATION, 0, [0.0; 3]), &mut Vec::new(), &mut [false; 4], &mut [0.0; 7]);
        gate_power(&mut g, &[false; 4], &mut grid, u32::MAX);
        assert!(!g.powered);
        gate_power(&mut g, &[false; 4], &mut infinite(), u32::MAX);
        assert!(g.powered);
        let mut compass = Gate::new(31, None, [0, 0, 0], &crate::drive::Mount::new([0, 0, 0], crate::blueprint::DEFAULT_ROTATION, 0, [0.0; 3]), &mut Vec::new(), &mut [false; 4], &mut [0.0; 7]);
        gate_power(&mut compass, &[true, false, false, false], &mut grid, u32::MAX);
        assert!(compass.powered);
        let mut laser = Gate::new(23, None, [0, 0, 0], &crate::drive::Mount::new([0, 0, 0], crate::blueprint::DEFAULT_ROTATION, 0, [0.0; 3]), &mut Vec::new(), &mut [false; 4], &mut [0.0; 7]);
        laser.sensor.laser = true;
        gate_power(&mut laser, &[false; 4], &mut infinite(), u32::MAX);
        assert!(!laser.powered, "a laser turned off does not work");
    }

    fn infinite() -> Grid {
        let mut grid = Grid::default();
        grid.infinite = true;
        grid
    }

    /// A rotating light spins by its speed while lit; a searchlight turns
    /// toward its input at most 0.01 a tick; unpowered neither moves.
    #[test]
    fn a_turning_light_spins_while_lit_and_a_searchlight_follows_its_input() {
        let mut grid = infinite();
        let mut spinning = LightDynamic::new(0, 0, u32::MAX, 1.0, true, [0.0, 0.0], [0.0, 1.0, 0.0], 0);
        spinning.tick(&[true], &[0.0], &mut grid, true);
        assert!((spinning.light_rotation - RPM).abs() < 1e-7 && spinning.light_is_on);
        spinning.tick(&[false], &[0.0], &mut grid, true);
        assert!((spinning.light_rotation - RPM).abs() < 1e-7 && !spinning.light_is_on);
        let mut search = LightDynamic::new(0, 0, u32::MAX, 1.0, false, [-1.0, 1.0], [0.0, 1.0, 0.0], 0);
        search.tick(&[false], &[1.0], &mut grid, true);
        assert_eq!((search.input_rotation, search.light_rotation), (1.0, 0.01));
        search.tick(&[false], &[f32::NAN], &mut grid, true);
        assert_eq!(search.input_rotation, -1.0);
        let mut dark = Grid::default();
        search.tick(&[false], &[1.0], &mut dark, true);
        assert_eq!(search.light_rotation, 0.0);
    }

    /// A colour light is lit by its three channels, in either mode.
    #[test]
    fn a_colour_light_is_lit_by_its_channels() {
        let mut grid = infinite();
        let mut light = ColourLight { input: 0, electric: u32::MAX, channels: [0, 1, 2], mode: 0, light_is_on: false };
        let mut c = [Composite::default()];
        c[0].numbers[1] = 0.02;
        light.tick(&c, &mut grid, true);
        assert!(light.light_is_on);
        light.mode = 1;
        light.tick(&c, &mut grid, true);
        assert!(!light.light_is_on);
        c[0].numbers[2] = f32::NAN;
        light.mode = 0;
        light.tick(&c, &mut grid, true);
        assert!(light.light_is_on, "no number counts as 0");
    }

    /// A valve turns over on each press, a pump holds while pressed.
    #[test]
    fn a_manual_valve_toggles_and_a_manual_pump_is_held() {
        let mut valve = Valve { kind: 21, input_interactive: false, changed: false };
        valve.press(true, false);
        valve.press(false, false);
        assert!(valve.input_interactive && valve.changed);
        valve.press(true, false);
        assert!(!valve.input_interactive);
        let mut pump = Valve { kind: 22, input_interactive: false, changed: false };
        pump.press(true, false);
        assert!(pump.input_interactive);
        pump.release();
        assert!(!pump.input_interactive);
    }
}

/// The parts above and the presses, in a vehicle's logic.
#[cfg(test)]
mod in_a_vehicle {
    use crate::blueprint::Blueprint;
    use crate::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
    use crate::drive::attributes::Attributes;
    use crate::logic::{Kind, Logic, NUMBER, ON_OFF};

    const ELECTRIC: u32 = 4;

    fn node(is_output: bool, kind: u32, position: [i32; 3]) -> LogicNode {
        LogicNode { is_output, kind, position }
    }

    fn catalog() -> Catalog {
        let cell = vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }];
        let mut catalog = Catalog::empty();
        let part = |class: u32, nodes: Vec<LogicNode>| ComponentDefinition { class, mass: 1.0, voxels: cell.clone(), nodes, ..Default::default() };
        catalog.insert("push", ComponentDefinition { button_type: 0, ..part(8, vec![node(true, ON_OFF, [0, 0, 0]), node(false, ELECTRIC, [0, 0, 0])]) });
        catalog.insert(
            "keypad",
            ComponentDefinition { button_type: 6, ..part(8, vec![node(true, ON_OFF, [0, 0, 0]), node(true, NUMBER, [0, 0, 0]), node(true, NUMBER, [0, 0, 0])]) },
        );
        let drive = |electric_type: u32, torque_component_type: u32| Attributes {
            electric_type,
            torque_component_type,
            electric_charge_capacity: 100.0,
            force_emitter_max_force: 10.0,
            ..Attributes::default()
        };
        catalog.insert("battery", ComponentDefinition { drive: drive(2, 0), ..part(31, vec![node(false, ELECTRIC, [0, 0, 0])]) });
        catalog.insert(
            "breaker",
            ComponentDefinition { drive: drive(3, 0), ..part(31, vec![node(false, ON_OFF, [0, 0, 0]), node(false, ELECTRIC, [0, 0, 0]), node(false, ELECTRIC, [0, 0, 0])]) },
        );
        catalog.insert("crank", ComponentDefinition { drive: drive(0, 3), ..part(33, vec![node(false, 2, [0, 0, 0])]) });
        catalog.insert("parachute", part(35, vec![node(false, ON_OFF, [0, 0, 0])]));
        catalog.insert("wheel", part(60, vec![node(false, NUMBER, [0, 0, 0])]));
        catalog.insert("wheel_wired", part(60, vec![node(false, NUMBER, [0, 0, 0]), node(false, ELECTRIC, [0, 0, 0])]));
        catalog.insert("scope", part(64, vec![node(true, ON_OFF, [0, 0, 0])]));
        catalog
    }

    fn logic(components: &[(&str, [i32; 3])], wires: &[([i32; 3], [i32; 3])]) -> Logic {
        let mut text = String::from("<vehicle><bodies><body><components>");
        for (name, [x, y, z]) in components {
            text += &format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        }
        text += "</components></body></bodies><logic_node_links>";
        for ([a, b, c], [d, e, f]) in wires {
            text += &format!("<logic_node_link type=\"4\"><voxel_pos_0 x=\"{a}\" y=\"{b}\" z=\"{c}\"/><voxel_pos_1 x=\"{d}\" y=\"{e}\" z=\"{f}\"/></logic_node_link>");
        }
        text += "</logic_node_links></vehicle>";
        Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog())
    }

    fn pressed_output(logic: &Logic) -> bool {
        match logic.parts()[0].kind {
            Kind::Button(b) => logic.on_off(b.press),
            other => panic!("{other:?}"),
        }
    }

    /// A button with no electricity takes no press and gives none
    /// (`sub_14026EC20`); wired to a battery it does, and draws from it;
    /// with infinite batteries it does without one.
    #[test]
    fn a_button_works_only_with_electricity() {
        let mut bare = logic(&[("push", [0, 0, 0])], &[]);
        bare.press([0, 0, 0], [0.0; 3], true, false);
        bare.tick();
        assert!(!pressed_output(&bare));
        bare.set_infinite_batteries(true);
        bare.press([0, 0, 0], [0.0; 3], true, false);
        bare.tick();
        assert!(pressed_output(&bare));

        let mut wired = logic(&[("push", [0, 0, 0]), ("battery", [2, 0, 0])], &[([0, 0, 0], [2, 0, 0])]);
        // Its first tick finds the battery's level.
        wired.tick();
        wired.press([0, 0, 0], [0.0; 3], true, false);
        wired.tick();
        assert!(pressed_output(&wired));
        let charge = |l: &Logic| l.drive().power.slots.iter().map(|s| s.p_charge).fold(0.0, f32::max);
        let before = charge(&wired);
        for _ in 0..60 {
            wired.tick();
        }
        assert!(charge(&wired) < before, "{before} {}", charge(&wired));
    }

    /// A large keypad puts out a typed value once and is on for two ticks
    /// (`sub_1405F4E90`, `sub_14026EC20` type 6).
    #[test]
    fn a_keypad_puts_out_what_was_typed() {
        let mut l = logic(&[("keypad", [0, 0, 0])], &[]);
        l.set_infinite_batteries(true);
        assert_eq!(l.set_float_input([0, 0, 0], 12.5, 0), Some(0));
        l.set_float_input([0, 0, 0], f32::INFINITY, 1);
        l.tick();
        let Kind::Button(b) = l.parts()[0].kind else { panic!() };
        assert_eq!((l.number(b.floats[0]), l.number(b.floats[1]), b.button_is_on), (12.5, 0.0, true));
        // What is no number goes out as 0 (0x14026F2C4..0x14026F2CF).
        l.set_float_input([0, 0, 0], f32::NAN, 0);
        l.tick();
        assert_eq!(l.number(b.floats[0]), 0.0);
        l.tick();
        l.tick();
        let Kind::Button(b) = l.parts()[0].kind else { panic!() };
        assert!(!b.button_is_on);
    }

    /// A breaker turns its own on/off slot over on a press, and joins its
    /// two sides by it (`sub_1403146A0`, 0x140313834).
    #[test]
    fn a_breaker_turns_over_when_pressed() {
        let mut l = logic(&[("breaker", [0, 0, 0])], &[]);
        let Kind::Cell { cell } = l.parts()[0].kind else { panic!() };
        let input = l.drive().cells[cell as usize].input;
        l.tick();
        assert!(!l.on_off(input));
        assert!(l.press([0, 0, 0], [0.0; 3], true, false).is_some());
        l.tick();
        assert!(l.on_off(input) && l.drive().cells[cell as usize].closed);
        // Held, it does not turn again; let go and pressed, it does.
        l.tick();
        l.press([0, 0, 0], [0.0; 3], false, false);
        l.tick();
        l.press([0, 0, 0], [0.0; 3], true, false);
        l.tick();
        assert!(!l.on_off(input));
    }

    /// An EMP that reaches a closed breaker opens it (`sub_140313F30`:
    /// any count but 0); a count of 0 leaves it closed.
    #[test]
    fn an_emp_opens_a_breaker() {
        let mut l = logic(&[("breaker", [0, 0, 0])], &[]);
        let Kind::Cell { cell } = l.parts()[0].kind else { panic!() };
        let input = l.drive().cells[cell as usize].input;
        l.press([0, 0, 0], [0.0; 3], true, false);
        l.tick();
        assert!(l.on_off(input));
        l.emp(0, 0);
        assert!(l.on_off(input));
        l.emp(0, 25);
        assert!(!l.on_off(input));
        l.tick();
        assert!(!l.drive().cells[cell as usize].closed);
    }

    /// A crank winds while held (`sub_14030E6D0`).
    #[test]
    fn a_crank_takes_a_press() {
        let mut l = logic(&[("crank", [0, 0, 0])], &[]);
        assert!(l.press([0, 0, 0], [0.0; 3], true, false).is_some());
        for _ in 0..30 {
            l.tick();
        }
        let crank = l.drive().gears[0].crank;
        assert!(crank.pressed && crank.effort > 0.0, "{crank:?}");
        l.press([0, 0, 0], [0.0; 3], false, true);
        assert!(!l.drive().gears[0].crank.pressed);
    }

    /// A broken crank does nothing more (`sub_14030D950` returns before
    /// the kinds when `comp+8` is set): its effort and the speed it
    /// proposed stay as they were, its slot lets go of its bridge. The
    /// original's bug: a crank broken while turning keeps its shaft going.
    #[test]
    fn a_broken_crank_keeps_what_it_proposed() {
        let mut l = logic(&[("crank", [0, 0, 0])], &[]);
        l.press([0, 0, 0], [0.0; 3], true, false);
        for _ in 0..30 {
            l.tick();
        }
        l.damage.set(0, 0, 50);
        l.tick();
        let before = l.drive().gears[0].crank;
        let slot = l.drive().gears[0].slots[0] as usize;
        let proposed = (l.drive().net.slots[slot].mass, l.drive().net.slots[slot].demand);
        l.press([0, 0, 0], [0.0; 3], false, true);
        for _ in 0..120 {
            l.tick();
        }
        let after = l.drive().gears[0].crank;
        assert!(before.held > 0.0 && before.effort > 0.0, "{before:?}");
        assert_eq!((after.held, after.effort, after.blend), (before.held, before.effort, before.blend));
        assert_eq!((l.drive().net.slots[slot].mass, l.drive().net.slots[slot].demand), proposed);
        assert_eq!(l.drive().net.slots[slot].factor, 0.0);
    }

    /// A parachute and a reaction wheel take part, with their slots.
    #[test]
    fn a_parachute_and_a_reaction_wheel_take_part() {
        let l = logic(&[("parachute", [0, 0, 0]), ("wheel", [2, 0, 0])], &[]);
        assert!(matches!(l.parts()[0].kind, Kind::Parachute { parachute: 0 }));
        assert!(matches!(l.parts()[1].kind, Kind::Stabilizer { stabilizer: 0 }));
        assert_eq!((l.drive().parachutes[0].params.scale, l.drive().stabilizers.len()), (0.5, 1));
    }

    /// A reaction wheel draws 0.001 every tick, turned or not
    /// (0x1402C580E), so an idle one drains its battery.
    #[test]
    fn an_idle_reaction_wheel_draws() {
        let mut l = logic(&[("wheel_wired", [0, 0, 0]), ("battery", [2, 0, 0])], &[([0, 0, 0], [2, 0, 0])]);
        let charge = |l: &Logic| l.drive().power.slots.iter().map(|s| s.p_charge).fold(0.0, f32::max);
        l.tick();
        let before = charge(&l);
        for _ in 0..60 {
            l.tick();
        }
        assert!(!l.drive().ticked());
        assert!(charge(&l) < before, "{before} {}", charge(&l));
    }

    /// A scope is occupied while somebody looks through it (events 18,
    /// 19; `sub_14036E200`), and by one at a time.
    #[test]
    fn a_scope_is_occupied_while_somebody_looks_through_it() {
        let mut l = logic(&[("scope", [0, 0, 0])], &[]);
        let crate::logic::Kind::Signal { signal } = l.parts()[0].kind else { panic!() };
        let crate::logic::signal::Signal::Scope { occupied, .. } = l.signals()[signal as usize] else { panic!() };
        assert_eq!(l.attach_scope_on(0, [0, 0, 0], 7), Some(signal));
        assert_eq!(l.attach_scope_on(0, [0, 0, 0], 8), None);
        // Nothing on a body the vehicle does not have there.
        assert_eq!(l.attach_scope_on(1, [0, 0, 0], 8), None);
        l.tick();
        assert!(l.on_off(occupied));
        l.free_scope(signal);
        l.tick();
        assert!(!l.on_off(occupied));
    }

    /// The places the colour lights and the manual valve and pump write to
    /// are those the layout of the game's own parts has (`sub_1402B24B0`:
    /// `input_electric`, `light_is_on`, `damage_counter` last; class 24's
    /// `input_interactive`). Needs `SW_GAME_ROM`.
    #[test]
    fn colour_lights_and_valves_write_where_the_layout_says() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let names = ["small_light_rgb", "indicator_rgb", "fluid_valve_on_off_manual", "water_pump_manual"];
        let mut text = String::from("<vehicle><bodies><body><components>");
        for (i, name) in names.iter().enumerate() {
            text += &format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{}\" y=\"0\" z=\"0\"/></o></c>", 6 * i);
        }
        text += "</components></body></bodies></vehicle>";
        let plan = Blueprint::parse(&text).unwrap();
        let layout = crate::state::Layout::of(&text, &plan, &mut catalog).unwrap();
        for (c, name) in names.iter().enumerate() {
            let i = layout.part(0, c as u32).unwrap();
            let (at, len) = (layout.components[i].at, layout.components[i].len);
            let place = |field: &str| layout.field(i, field).map(|(p, _)| p - at);
            if c < 2 {
                assert_eq!((len, place("input_electric"), place("light_is_on")), (302, Some(len - 21), Some(len - 5)), "{name}");
            } else {
                assert_eq!((len, place("input_interactive")), (583, Some(380)), "{name}");
            }
        }
    }

    /// A keypad's number goes to the body the request names, not to
    /// another body's part at the same voxel (`sub_1405F4E90`).
    #[test]
    fn a_keypad_on_the_second_body_takes_its_number() {
        let body = "<body><components><c d=\"keypad\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"0\" y=\"0\" z=\"0\"/></o></c></components></body>";
        let text = format!("<vehicle><bodies>{body}{body}</bodies></vehicle>");
        let mut l = Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog());
        l.set_infinite_batteries(true);
        assert_eq!(l.set_float_input_on(1, [0, 0, 0], 3.0, 0), Some(1));
        l.tick();
        let numbers: Vec<f32> = l.parts().iter().map(|p| match p.kind {
            Kind::Button(b) => l.number(b.floats[0]),
            _ => f32::NAN,
        }).collect();
        assert_eq!(numbers, [0.0, 3.0]);
    }
}
