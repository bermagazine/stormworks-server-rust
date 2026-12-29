//! A vehicle's logic put back as its state block has it: the way back of
//! [`Logic::write_state`], [`Logic::write_islands`] and
//! [`Logic::write_damage`].
//!
//! The original keeps a vehicle that is let go, and every vehicle of a
//! save, as its definition and `<id>_state.xml`, which it reads into the
//! vehicle built of the definition (`sub_140429D70`, flags 6; written by
//! `sub_140425E60`). The part of that file with flag 4 is what the block
//! holds, field by field, so what is given back here is what the original
//! gives back, and what the block has no place for starts anew there too:
//! the bodies' fires and holes (`body+456`; the definition's serializer has
//! the fires, with flag 4, and is written with flag 1 only), a script's own
//! variables, a gate's edges.

use super::gate::Gate;
use super::signal::{Signal, REC_SENDS};
use super::{Kind, Logic};
use crate::chip::Composite;
use crate::drive::seat::HOTKEYS;
use crate::drive::{modular, power, train};
use crate::fluid::net::Fluids;
use crate::state::{composite_at, f32_at, u32_at};

/// Where the block has what the logic writes, as
/// [`Logic::write_state`], [`Logic::write_islands`] and
/// [`Logic::write_damage`] are given it.
#[derive(Debug, Clone, Copy)]
pub struct Places<'a> {
    pub parts: &'a [(usize, usize)],
    pub islands: &'a [usize],
    pub damage: &'a [(u32, u32, usize)],
}

impl Logic {
    /// Takes in a state block of a vehicle of the same definition. For a
    /// logic just made: what the block does not say of it is as the
    /// definition starts it.
    pub fn read_state(&mut self, places: Places, block: &[u8]) {
        for &(body, component, at) in places.damage {
            if let Some(field) = block.get(at..at + 4) {
                self.damage.restore(body, component, u32_at(field, 0));
            }
        }
        for index in 0..self.parts.len() {
            let Some(&(at, len)) = places.parts.get(index) else { continue };
            let Some(state) = block.get(at..).and_then(|rest| rest.get(..len)) else { continue };
            self.read_part(index, state);
        }
        self.read_flickers(places.parts, block);
        self.read_holders(places.parts, block);
        self.read_weapon_state(places.parts, block);
        for &(at, slot) in &self.joint_fluid_state {
            Fluids::read_slot_state(block, at, self.drive.fluids.slots.get_mut(slot as usize));
        }
        self.read_islands(places.islands, block);
        self.hand_on_damage();
    }

    fn read_part(&mut self, index: usize, state: &[u8]) {
        let len = state.len();
        let part = &mut self.parts[index];
        let (body, component) = (part.body, part.component);
        let (bools, numbers, composites) = (&mut self.bools, &mut self.numbers, &mut self.composites);
        let drive = &mut self.drive;
        let on = |at: usize| state[at] != 0;
        let number = |at: usize| f32_at(state, at);
        match &mut part.kind {
            Kind::Button(b) if len == 69 => {
                b.button_is_on = on(4);
                bools[b.inputs[0] as usize] = on(9);
                bools[b.inputs[1] as usize] = on(14);
                bools[b.press as usize] = on(19);
                numbers[b.floats[0] as usize] = number(24);
                numbers[b.floats[1] as usize] = number(32);
                power::read_slot(state, 36, drive.power.slots.get_mut(b.electric as usize));
                b.output_float = number(52);
                b.output_float_2 = number(56);
                b.input_from_world = on(60);
                b.input_from_world_2 = on(61);
                b.input_from_node = on(62);
                b.input_from_node_2 = on(63);
                b.input_from_world_processed = on(64);
                b.key_anim_value = number(65);
            }
            Kind::Light { input, light_is_on, electric } if len == 166 || len == 310 => {
                bools[*input as usize] = on(8);
                power::read_slot(state, 145, drive.power.slots.get_mut(*electric as usize));
                *light_is_on = on(len - 5);
            }
            Kind::LightDynamic(l) => l.read_state(bools, numbers, &mut drive.power, state),
            Kind::ColourLight(l) => l.read_state(&mut drive.power, state),
            Kind::Valve(v) => v.read_state(state),
            Kind::Stabilizer { stabilizer } if len == 28 => {
                let w = &drive.stabilizers[*stabilizer as usize];
                numbers[w.input as usize] = number(8);
                power::read_slot(state, 12, drive.power.slots.get_mut(w.electric as usize));
            }
            Kind::Parachute { parachute } => {
                let p = &mut drive.parachutes[*parachute as usize];
                if let Some(deploy) = crate::flight::parachute::read_state(&mut p.state, state) {
                    bools[p.input as usize] = deploy;
                }
            }
            Kind::Indicator { axes, on_off, value_f32, value_f32_2, value_bool, siren, electric } if len == 58 => {
                numbers[axes[0] as usize] = number(8);
                numbers[axes[1] as usize] = number(16);
                bools[*on_off as usize] = on(24);
                power::read_slot(state, 25, drive.power.slots.get_mut(*electric as usize));
                if let Some(intensity) = siren {
                    *intensity = number(41);
                }
                *value_f32 = number(45);
                *value_f32_2 = number(49);
                *value_bool = on(53);
            }
            Kind::Chip { chip } => self.chips[*chip as usize].read_state(state, bools, numbers, composites),
            Kind::Lua { lua } => self.lua_parts[*lua as usize].read_state(state, bools, numbers, composites, &mut drive.net, &mut drive.fluids, &mut drive.power),
            Kind::Panel { shown, gauges: true, input, output, backlight, electric, light_is_on, .. } if len >= 4 + 4 * 9 => {
                power::read_slot(state, len - 21, drive.power.slots.get_mut(*electric as usize));
                *light_is_on = on(len - 5);
                for (i, s) in shown.iter_mut().enumerate() {
                    let at = 4 + 9 * i;
                    (s.float, s.on, s.bits) = (number(at), on(at + 4), u32_at(state, at + 5));
                }
                if len >= 298 + 4 {
                    composites[*input as usize] = composite_at(state, len - 294);
                    composites[*output as usize] = composite_at(state, len - 158);
                }
                bools[*backlight as usize] = on(len - 22);
            }
            Kind::Gate { gate } if matches!(len, 167 | 168 | 303 | 311) => read_gate(&mut self.gates[*gate as usize], state, bools, numbers, composites),
            Kind::Seat { seat } if len == 446 => {
                let s = &mut drive.seats[*seat as usize];
                for axis in 0..8 {
                    let at = 4 + 16 * axis;
                    s.state.output[axis] = number(at + 4);
                    s.state.value[axis] = number(at + 8);
                    s.state.input.axis_input[axis] = number(at + 12);
                }
                s.state.hotkeys = (0..HOTKEYS).fold(0, |keys, key| keys | u64::from(on(136 + 5 * key)) << key);
                for (which, at) in [372, 384].into_iter().enumerate() {
                    s.state.look[which] = number(at + 4);
                    s.state.input.look[which] = number(at + 8);
                }
                s.state.trigger = on(400);
                s.state.seated = on(405);
                for (which, trim) in s.state.input.trim.iter_mut().enumerate() {
                    *trim = number(406 + 4 * which);
                }
                Fluids::read_slot_state(state, 434, drive.fluids.slots.get_mut(s.pipe as usize));
            }
            Kind::Motor { motor } if len == 83 => {
                let m = &mut drive.motors[*motor as usize];
                numbers[m.axis as usize] = number(8);
                train::read_slot(state, 17, drive.net.slots.get_mut(m.slot as usize));
                power::read_slot(state, 41, drive.power.slots.get_mut(m.electric as usize));
                m.state.throttle = number(73);
                m.state.rotations_per_second = number(77);
            }
            Kind::Cell { cell } if len == 83 => {
                let c = &mut drive.cells[*cell as usize];
                bools[c.input as usize] = on(16);
                for (at, slot) in [(41, c.a), (57, c.b)] {
                    power::read_slot(state, at, drive.power.slots.get_mut(slot as usize));
                }
                (c.pressed, c.edge) = (on(81), on(82));
            }
            Kind::Module { module } if len == 166 => {
                let m = &mut drive.modular.modules[*module as usize];
                for (rank, fluid) in m.fluid_slots.iter().enumerate() {
                    Fluids::read_slot_state(state, 4 + 12 * rank, drive.fluids.slots.get_mut(*fluid as usize));
                }
                train::read_slot(state, 76, drive.net.slots.get_mut(m.torque as usize));
                power::read_slot(state, 124, drive.power.slots.get_mut(m.electric as usize));
                bools[m.bool_in as usize] = on(144);
                numbers[m.float_in as usize] = number(149);
                numbers[m.float_out as usize] = number(157);
                m.fire = on(161);
                self.damage.set_flag(body, component, 1, m.fire);
                if modular::CLUTCHES.contains(&m.kind) {
                    m.clutch = number(162);
                }
            }
            Kind::Wheel { wheel } if len == 62 => {
                let w = &mut drive.wheels[*wheel as usize];
                bools[w.brake as usize] = on(8);
                train::read_slot(state, 9, drive.net.slots.get_mut(w.slot as usize));
                numbers[w.variable_brake as usize] = number(37);
                numbers[w.steering as usize] = number(45);
                w.state.is_on = on(49);
                w.state.steering_rotation = number(50);
                w.state.prev_rotation = number(54);
                w.state.rotation_speed = number(58);
            }
            Kind::Engine { engine } if len == 80 => {
                let e = &mut drive.engines[*engine as usize];
                numbers[e.axis as usize] = number(13);
                bools[e.starter as usize] = on(21);
                train::read_slot(state, 22, drive.net.slots.get_mut(e.slot as usize));
                power::read_slot(state, 46, drive.power.slots.get_mut(e.electric as usize));
                e.state.throttle = number(62);
                e.state.rps = number(71);
                e.state.temperature = number(75);
                e.state.exploded = on(79);
                self.damage.set_flag(body, component, 1, e.state.exploded);
            }
            Kind::Propeller { propeller } if len == 101 => {
                let p = &mut drive.propellers[*propeller as usize];
                p.state.collective = number(12);
                p.state.folded = on(16);
                numbers[p.inputs as usize] = number(21);
                numbers[p.inputs as usize + 1] = number(29);
                train::read_slot(state, 33, drive.net.slots.get_mut(p.slot as usize));
                p.state.prop_rot = number(81);
                p.state.prop_vel = number(85);
                p.state.render_rotation_vel = number(89);
                p.blade_state.active_rotors = u32_at(state, 93) as _;
                p.blade_state.repair_ticks = u32_at(state, 97) as _;
            }
            Kind::Rotor { rotor } if len == 101 => {
                let r = &mut drive.rotors[*rotor as usize];
                r.state.cyclic = [number(4), number(8)];
                r.state.collective = number(12);
                r.state.folded = on(16);
                numbers[r.inputs as usize] = number(21);
                numbers[r.inputs as usize + 1] = number(29);
                train::read_slot(state, 33, drive.net.slots.get_mut(r.slot as usize));
                r.state.prop_rot = number(81);
                r.state.prop_vel = number(85);
                r.state.render_rotation_vel = number(89);
                r.blade_state.active_rotors = u32_at(state, 93) as _;
                r.blade_state.repair_ticks = u32_at(state, 97) as _;
            }
            Kind::Rudder { rudder } if len == 40 => {
                let r = &mut drive.rudders[*rudder as usize];
                numbers[r.input as usize] = number(8);
                r.state.rotation = number(28);
                r.state.input_rotation = number(32);
                r.state.keel_speed = number(36);
            }
            Kind::Gear { gear } if len == 98 => {
                let g = &mut drive.gears[*gear as usize];
                numbers[g.input as usize] = number(8);
                bools[g.shift as usize] = on(16);
                numbers[g.outputs as usize] = number(21);
                numbers[g.outputs as usize + 1] = number(29);
                train::read_slot(state, 33, drive.net.slots.get_mut(g.slots[0] as usize));
                train::read_slot(state, 57, drive.net.slots.get_mut(g.slots[1] as usize));
                power::read_slot(state, 81, drive.power.slots.get_mut(g.electric as usize));
                g.crank.pressed = on(97);
            }
            Kind::Joint { joint } if len == 134 => {
                let j = &mut drive.joints[*joint as usize];
                numbers[j.input as usize] = number(8);
                bools[j.bools[0] as usize] = on(16);
                bools[j.bools[1] as usize] = on(21);
                numbers[j.output as usize] = number(26);
                j.state.prev_rotation = number(58);
                j.state.total_rotation = number(62);
                j.state.axis_value = number(66);
                if let Some(jack) = drive.jacks.iter_mut().find(|k| k.joint == *joint) {
                    crate::steam::read_volume(&mut jack.volume, state.get(70..134));
                }
            }
            Kind::Holder { electric, fluid, .. } if len == 54 => {
                power::read_slot(state, 26, drive.power.slots.get_mut(*electric as usize));
                Fluids::read_slot_state(state, 42, drive.fluids.slots.get_mut(*fluid as usize));
            }
            Kind::Connector { connector } if len == 86 => {
                let c = *connector;
                self.read_connector(c, state);
            }
            Kind::Weapon { weapon } => self.weapons.read_slots(*weapon, state, bools, numbers),
            Kind::Steam { steam } => {
                self.steam.read_state(*steam, numbers, &mut drive.net, &mut drive.power, state);
                if let Some(part) = self.steam.parts.get_mut(*steam as usize) {
                    // Past its setter, as every damage a state has.
                    part.damage = self.damage.value(body, component);
                    self.damage.set_flag(body, component, 1, part.fire);
                    for (slot, at) in part.fluid.iter().take(2).zip([28usize, 40]) {
                        Fluids::read_slot_state(state, at, drive.fluids.slots.get_mut(*slot as usize));
                    }
                }
            }
            Kind::Nuclear { nuclear } => {
                self.nuclear.read_state(*nuclear, numbers, state);
                if let Some(part) = self.nuclear.parts.get_mut(*nuclear as usize) {
                    part.damage = self.damage.value(body, component);
                }
            }
            Kind::Moving(which) => self.moving.read_state(*which, state, bools, numbers, &mut drive.net, &mut drive.power),
            Kind::Misc { misc } => {
                self.misc.read_state(*misc, state, bools, numbers, composites, &mut drive.power, &mut drive.net, &mut drive.fluids);
                if let Some(wheel) = self.misc.train(*misc) {
                    self.rail_wheels.read_state(wheel, state, &mut drive.net);
                }
            }
            Kind::Hook { hook, .. } => self.hooks[*hook as usize].read_state(state, bools, numbers, composites),
            Kind::Gyro { gyro } if len == 121 => {
                let g = &mut drive.gyros[*gyro as usize];
                for axis in 0..4 {
                    numbers[g.inputs as usize + axis] = number(8 + 8 * axis);
                    numbers[g.outputs as usize + axis] = number(40 + 8 * axis);
                }
                bools[g.hover as usize] = on(72);
                power::read_slot(state, 73, drive.power.slots.get_mut(g.electric as usize));
                g.state.axis_value.iter_mut().enumerate().for_each(|(i, v)| *v = number(89 + 4 * i));
                g.state.vel_value.iter_mut().enumerate().for_each(|(i, v)| *v = number(105 + 4 * i));
                g.state.damage_counter = u32_at(state, 117);
            }
            Kind::Jet { jet } if len == 130 => {
                let j = &mut drive.jet_parts[*jet as usize];
                numbers[j.value as usize] = number(8);
                numbers[j.value as usize + 1] = number(16);
                bools[j.on as usize] = on(24);
                for k in 0..3 {
                    numbers[j.outputs as usize + k] = number(29 + 8 * k);
                }
                Fluids::read_slot_state(state, 49, drive.fluids.slots.get_mut(j.fuel as usize));
                power::read_slot(state, 61, drive.power.slots.get_mut(j.electric as usize));
                train::read_slot(state, 77, drive.net.slots.get_mut(j.slot as usize));
                j.fire = on(129);
                self.damage.set_flag(body, component, 0, j.fire);
                if let Some(p) = drive.jets.get_mut(j.chain as usize).and_then(|c| c.parts.get_mut(j.part as usize)) {
                    let v = |i: usize| number(101 + 4 * i);
                    (p.air_in, p.air_out, p.temp_in, p.temp_out, p.rps, p.rps_prev, p.prop_rotation) = (v(0), v(1), v(2), v(3), v(4), v(5), v(6));
                }
            }
            Kind::Rocket { rocket } if len == 346 => {
                let r = &mut drive.rockets[*rocket as usize];
                bools[r.trigger as usize] = on(8);
                numbers[r.output as usize] = number(13);
                composites[r.composite as usize] = composite_at(state, 21);
                power::read_slot(state, 177, drive.power.slots.get_mut(r.electric as usize));
                if let train::RocketKind::Nozzle { state: nozzle, .. } = &mut r.kind {
                    nozzle.triggered = on(193);
                }
                for k in 0..3 {
                    numbers[r.inputs as usize + k] = number(326 + 8 * k);
                }
            }
            Kind::Fluid { part } if len == 583 => {
                let p = &drive.fluids.parts[*part as usize];
                let slots = p.state_slots;
                for (at, slot) in [(4, slots[0]), (12, slots[1]), (44, slots[3]), (52, slots[4]), (60, slots[5])] {
                    if let Some(value) = numbers.get_mut(slot as usize) {
                        *value = number(at + 4);
                    }
                }
                power::read_slot(state, 68, drive.power.slots.get_mut(p.electric as usize));
                if matches!(p.kind, crate::fluid::net::Kind::CentrifugalSeparator { .. }) {
                    train::read_slot(state, 84, drive.net.slots.get_mut(p.torque_slot as usize));
                }
                for (at, slot) in [(108, slots[6]), (244, slots[7])] {
                    if let Some(value) = composites.get_mut(slot as usize) {
                        *value = composite_at(state, at + 4);
                    }
                }
            }
            Kind::Fluid { part } if len == 50 => {
                let p = &drive.fluids.parts[*part as usize];
                if let Some(value) = bools.get_mut(p.state_slots[0] as usize) {
                    *value = on(8);
                }
                power::read_slot(state, 33, drive.power.slots.get_mut(p.electric as usize));
            }
            Kind::Tank { outputs, values } if len == 583 => {
                *values = [number(8), number(16)];
                numbers[outputs[0] as usize] = values[0];
                numbers[outputs[1] as usize] = values[1];
            }
            Kind::Signal { signal } => read_signal(&mut self.signals[*signal as usize], state, bools, numbers, composites),
            _ => {}
        }
    }

    /// The way back of [`Logic::write_islands`].
    fn read_islands(&mut self, at: &[usize], block: &[u8]) {
        self.drive.fluids.read(block);
        let torque = self.drive.net.islands.len();
        for (island, &at) in self.drive.net.islands.iter_mut().zip(at) {
            island.rps = f32_at(block, at);
        }
        let engines = &mut self.drive.modular;
        let modular = torque + engines.e.len() + engines.m.len();
        let (coal, pistons, rockets) = (self.steam.c.len(), self.steam.p.len(), self.drive.islands.len());
        if let Some(rest) = at.get(modular..).filter(|rest| rest.len() == coal + pistons + rockets) {
            self.steam.read_islands(&rest[..coal], &rest[coal..coal + pistons], block);
            for (island, &at) in self.drive.islands.iter_mut().zip(&rest[coal + pistons..]) {
                island.fuel_factor = f32_at(block, at);
                island.fuel_capacity = u32_at(block, at + 4);
                island.fuel_count = u32_at(block, at + 8);
                island.fuel_burned = u32_at(block, at + 12);
            }
        } else if at.len() < modular {
            return;
        }
        for (e, &at) in engines.e.iter_mut().zip(&at[torque..]) {
            e.rps = f32_at(block, at);
            e.fired = u32_at(block, at + 4) != 0;
            e.temp = f32_at(block, at + 8);
        }
        for (i, (m, &at)) in engines.m.iter_mut().zip(&at[torque + engines.e.len()..]).enumerate() {
            m.temp = f32_at(block, at);
            if let (Some(coolant), Some(record)) = (engines.fluid.coolant.get_mut(i), block.get(at + 4..at + 68)) {
                coolant.read(record);
            }
        }
    }
}

fn read_gate(g: &mut Gate, state: &[u8], bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite]) {
    let len = state.len();
    for (slot, at) in [8, 13, 74, 79].into_iter().enumerate() {
        bools[g.bools as usize + slot] = state[at] != 0;
    }
    for (slot, at) in [18, 26, 34, 42, 50, 58, 66].into_iter().enumerate() {
        numbers[g.numbers as usize + slot] = f32_at(state, at);
    }
    let kept = &state[len - 39..];
    g.input_bool_1_val = kept[0] != 0;
    g.input_bool_2_val = kept[1] != 0;
    for (which, value) in g.input_float_val.iter_mut().enumerate() {
        *value = f32_at(kept, 2 + 4 * which);
    }
    g.output_float_val = f32_at(kept, 14);
    g.output_bool_val = kept[18] != 0;
    g.pid_controller_error = f32_at(kept, 19);
    g.pid_controller_prev_error = f32_at(kept, 23);
    g.timer = u32_at(kept, 27);
    g.timer_2 = u32_at(kept, 31);
    g.damage_counter = u32_at(kept, 35);
    if len == 168 && g.gate_type == 46 {
        g.rail_node_state = state[len - 40] != 0;
    }
    if len == 303 || len == 311 {
        let which = if len == 303 { g.composites + 1 } else { g.composites };
        composites[which as usize] = composite_at(state, 132);
        if len == 311 {
            g.memory[0] = f32_at(state, 264);
            g.memory[1] = f32_at(state, 268);
        }
    }
}

fn read_signal(signal: &mut Signal, state: &[u8], bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite]) {
    let on = |at: usize| state[at] != 0;
    let number = |at: usize| f32_at(state, at);
    match (signal, state.len()) {
        (Signal::Camera(c), 372) => {
            for k in 0..4 {
                bools[c.bools as usize + k] = on(28 + 5 * k);
                numbers[c.numbers as usize + k] = number(48 + 8 * k);
            }
            composites[c.out as usize - 1] = composite_at(state, 80);
            numbers[c.distance as usize] = number(216);
            composites[c.out as usize] = composite_at(state, 224);
            (c.pitch, c.yaw) = (number(356), number(360));
        }
        (Signal::Monitor(m), 165) => {
            composites[m.touch as usize] = composite_at(state, 28);
            bools[m.power as usize] = on(164);
        }
        (Signal::Radio(r), 52) => {
            let f = usize::from(r.flags & REC_SENDS != 0);
            numbers[r.numbers[f] as usize] = number(24);
            numbers[r.numbers[0] as usize] = number(32);
            numbers[r.signal as usize] = number(40);
            (r.pitch, r.yaw) = (number(44), number(48));
        }
        (Signal::Flare { input, output, launched, .. }, 15) => {
            bools[*input as usize] = on(8);
            bools[*output as usize] = on(13);
            *launched = on(14);
        }
        (Signal::Radar(r), 462) => {
            r.counter = u32_at(state, 4);
            r.angle = number(8);
            r.clockwise = on(12);
            r.mode = u32_at(state, 13);
            bools[r.active as usize] = on(21);
            numbers[r.rotation as usize] = number(26);
            numbers[r.rotation as usize + 1] = number(34);
            composites[r.data as usize] = composite_at(state, 58);
            composites[r.missile as usize] = composite_at(state, 194);
            composites[r.gimbal as usize] = composite_at(state, 330);
        }
        (Signal::Scope { occupied, .. }, 29) => bools[*occupied as usize] = on(28),
        _ => {}
    }
}
