//! What [`Logic::write_state`] writes of the classes that have no arm of
//! their own there: gyros (14), parts of jets (34) and of rockets (47),
//! the signal parts (cameras 42, monitors 43, radios 45, flare launchers
//! 49, advanced radars 56, scopes 64) and fluid parts (24, 25).
//!
//! Each writes, at the places its class's serializer has them
//! (`classes.in`, `reference/notes/vehicle_state_layout.md` 1.2 for the
//! slots), what the server's tick changes: the values of its slots and the
//! fields its tick keeps. A slot's `editor_connected` is the document's
//! and stays as the layout put it. A part whose state is not of its
//! class's length is left alone. What the server does not work out stays
//! as the layout made it at the spawn - the original's would change it
//! only through what is said at each class.

use super::signal::{Signal, REC_SENDS};
use super::{Kind, Logic};
use crate::chip::Composite;
use crate::drive::{power, train};
use crate::flight::rocket::Island;

fn put(state: &mut [u8], at: usize, value: f32) {
    state[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

fn put_u32(state: &mut [u8], at: usize, value: u32) {
    state[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

/// The value of a number slot that begins at `at` (8 bytes).
fn number_slot(state: &mut [u8], at: usize, value: f32) {
    put(state, at + 4, value);
}

/// The value of an on/off slot that begins at `at` (5 bytes).
fn bool_slot(state: &mut [u8], at: usize, value: bool) {
    state[at + 4] = u8::from(value);
}

/// The value of a composite slot that begins at `at` (136 bytes): its
/// on/off channels, then its 32 numbers.
fn composite_slot(state: &mut [u8], at: usize, value: &Composite) {
    put_u32(state, at + 4, value.bools);
    for (channel, number) in value.numbers.iter().enumerate() {
        put(state, at + 8 + 4 * channel, *number);
    }
}

/// Writes a part of one of this module's classes; anything else is left
/// alone.
pub(super) fn write(logic: &Logic, kind: &Kind, state: &mut [u8]) {
    let number = |place: u32| logic.numbers[place as usize];
    let on_off = |place: u32| logic.bools[place as usize];
    let len = state.len();
    match kind {
        // Gyro (serializer `sub_1402C3CA0`, 121 bytes): its four inputs
        // and four outputs, auto-hover, electricity, and what its tick
        // `sub_1402C4A30` keeps - `axis_value` (comp+796), `vel_value`
        // (+812), `damage_counter` (+832).
        Kind::Gyro { gyro } if len == 121 => {
            let g = &logic.drive.gyros[*gyro as usize];
            for axis in 0..4 {
                number_slot(state, 4 + 8 * axis, number(g.inputs + axis as u32));
                number_slot(state, 36 + 8 * axis, number(g.outputs + axis as u32));
            }
            bool_slot(state, 68, on_off(g.hover));
            power::write_slot(state, 73, logic.drive.power.slots.get(g.electric as usize));
            for (i, value) in g.state.axis_value.iter().enumerate() {
                put(state, 89 + 4 * i, *value);
            }
            for (i, value) in g.state.vel_value.iter().enumerate() {
                put(state, 105 + 4 * i, *value);
            }
            put_u32(state, 117, g.state.damage_counter);
        }
        // A part of a jet (serializer `sub_140263890`, 130 bytes): its two
        // number inputs, its on/off input, its three outputs, fluid and
        // electric slots, its shaft, and its own fields (comp+444 .. +472). `fire`
        // (comp+1241) is set only when it blows up - at damage level 2 or
        // above 200 turns a second, with `engine_overheating` and
        // `vehicle_damage` (0x140266325, 0x140266E67) - which this server
        // does not deal: it stays as spawned.
        Kind::Jet { jet } if len == 130 => {
            let j = &logic.drive.jet_parts[*jet as usize];
            number_slot(state, 4, number(j.value));
            number_slot(state, 12, number(j.value + 1));
            bool_slot(state, 20, on_off(j.on));
            for k in 0..3 {
                number_slot(state, 25 + 8 * k, number(j.outputs + k as u32));
            }
            crate::fluid::net::Fluids::write_slot_state(state, 49, logic.drive.fluids.slots.get(j.fuel as usize));
            power::write_slot(state, 61, logic.drive.power.slots.get(j.electric as usize));
            if let Some(slot) = logic.drive.net.slots.get(j.slot as usize) {
                train::write_slot(state, 77, slot);
            }
            let Some(part) = logic.drive.jets.get(j.chain as usize).and_then(|c| c.parts.get(j.part as usize)) else { return };
            for (i, value) in [part.air_in, part.air_out, part.temp_in, part.temp_out, part.rps, part.rps_prev, part.prop_rotation].into_iter().enumerate() {
                put(state, 101 + 4 * i, value);
            }
        }
        // A part of a rocket (serializer `sub_140349430`, 346 bytes): its
        // trigger, "Fuel Remaining", its composite, electricity, whether a
        // nozzle was lit (comp+1952, latched by `sub_140349C40`), and its
        // three number inputs. The fluid slots and the two volumes are the
        // fluids' (not worked out here).
        Kind::Rocket { rocket } if len == 346 => {
            let r = &logic.drive.rockets[*rocket as usize];
            bool_slot(state, 4, on_off(r.trigger));
            number_slot(state, 9, number(r.output));
            composite_slot(state, 17, &logic.composites[r.composite as usize]);
            power::write_slot(state, 177, logic.drive.power.slots.get(r.electric as usize));
            if let train::RocketKind::Nozzle { state: nozzle, .. } = &r.kind {
                state[193] = u8::from(nozzle.triggered);
            }
            for k in 0..3 {
                number_slot(state, 322 + 8 * k, number(r.inputs + k as u32));
            }
        }
        // The logic slots of a class 24 fluid part in the original
        // descriptor order. The fluid records, internal flags and volumes
        // are written by Fluids::write after this pass.
        Kind::Fluid { part } if len == 583 => {
            let p = &logic.drive.fluids.parts[*part as usize];
            let slots = p.state_slots;
            for (at, slot) in [(4, slots[0]), (12, slots[1]), (44, slots[3]), (52, slots[4]), (60, slots[5])] {
                if let Some(value) = logic.numbers.get(slot as usize) {
                    number_slot(state, at, *value);
                }
            }
            power::write_slot(state, 68, logic.drive.power.slots.get(p.electric as usize));
            if matches!(p.kind, crate::fluid::net::Kind::CentrifugalSeparator { .. }) {
                if let Some(slot) = logic.drive.net.slots.get(p.torque_slot as usize) {
                    train::write_slot(state, 84, slot);
                }
            }
            for (at, slot) in [(108, slots[6]), (244, slots[7])] {
                if let Some(value) = logic.composites.get(slot as usize) {
                    composite_slot(state, at, value);
                }
            }
        }
        Kind::Fluid { part } if len == 50 => {
            let p = &logic.drive.fluids.parts[*part as usize];
            if let Some(value) = logic.bools.get(p.state_slots[0] as usize) {
                bool_slot(state, 4, *value);
            }
            power::write_slot(state, 33, logic.drive.power.slots.get(p.electric as usize));
        }
        // Legacy state for a tank that predates fluid network binding.
        Kind::Tank { outputs, .. } if len == 583 => {
            number_slot(state, 4, number(outputs[0]));
            number_slot(state, 12, number(outputs[1]));
        }
        Kind::Signal { signal } => write_signal(logic, &logic.signals[*signal as usize], state),
        _ => {}
    }
}

/// An instrument panel's composite slots (class 38, serializer
/// `sub_1402B24B0`): `input_value` and `output_value`, 298 and 162 bytes
/// from the end, before the bool slot, the electric slot, `light_is_on`
/// and `damage_counter` (`vehicle_state_layout.md` 4). The recordings of
/// the original change both while the panel shows what it is given.
pub(super) fn panel_slots(logic: &Logic, input: u32, output: u32, state: &mut [u8]) {
    let len = state.len();
    if len < 298 + 4 {
        return;
    }
    composite_slot(state, len - 298, &logic.composites[input as usize]);
    composite_slot(state, len - 162, &logic.composites[output as usize]);
}

fn write_signal(logic: &Logic, signal: &Signal, state: &mut [u8]) {
    let number = |place: u32| logic.numbers[place as usize];
    let on_off = |place: u32| logic.bools[place as usize];
    let composite = |place: u32| &logic.composites[place as usize];
    let len = state.len();
    match signal {
        // Camera (`sub_140274600`, 372 bytes): its four on/off inputs, four
        // number inputs, composite in, "Distance", composite out; then the
        // pitch (`rot_x_internal`, comp+1660) and the yaw
        // (`rot_y_internal`, +1656) in radians, and where a camera that
        // pivots points (+1664: its composite input's first two numbers,
        // each within -1..1, for definition flag 0x40000; `sub_140275100`
        // 0x140275C43).
        Signal::Camera(c) if len == 372 => {
            for k in 0..4 {
                bool_slot(state, 24 + 5 * k, on_off(c.bools + k as u32));
                number_slot(state, 44 + 8 * k, number(c.numbers + k as u32));
            }
            let input = composite(c.out - 1);
            composite_slot(state, 76, input);
            number_slot(state, 212, number(c.distance));
            composite_slot(state, 220, composite(c.out));
            put(state, 356, c.pitch);
            put(state, 360, c.yaw);
            if c.pivots {
                put(state, 364, crate::drive::bounded(input.numbers[0], -1.0, 1.0));
                put(state, 368, crate::drive::bounded(input.numbers[1], -1.0, 1.0));
            }
        }
        // Monitor (`sub_1402784F0`, 165 bytes): its composite out (the
        // touches) and its "Power Switch".
        Signal::Monitor(m) if len == 165 => {
            composite_slot(state, 24, composite(m.touch));
            bool_slot(state, 160, on_off(m.power));
        }
        // Radio (`sub_1403482F0`, 52 bytes): `input_channel` (comp+2088,
        // the number input `F`, 1 for one that sends), `output_channel`
        // (+2120, the first number input), `signal_strength` (+2152), and
        // where its dish points (`pitch` +2472, `yaw` +2476).
        Signal::Radio(r) if len == 52 => {
            let f = usize::from(r.flags & REC_SENDS != 0);
            number_slot(state, 20, number(r.numbers[f]));
            number_slot(state, 28, number(r.numbers[0]));
            number_slot(state, 36, number(r.signal));
            put(state, 44, r.pitch);
            put(state, 48, r.yaw);
        }
        // Flare launcher (`sub_140350F60`, 15 bytes): in, out, and whether
        // it was launched (`is_launched`, latched by `sub_140351230`).
        Signal::Flare { input, output, launched, .. } if len == 15 => {
            bool_slot(state, 4, on_off(*input));
            bool_slot(state, 9, on_off(*output));
            state[14] = u8::from(*launched);
        }
        // Advanced radar (`sub_1402CACB0`, 462 bytes): the scan counter
        // (comp+1120), the sweep angle (+1128) and way (+1132), the sweep
        // mode (+1116); "Activate", "Radar Rotation" (+464, the number out,
        // named `input_float`), the wavelength (+432, the number in), and
        // the three composites: data, missile, gimbal.
        Signal::Radar(r) if len == 462 => {
            put_u32(state, 4, r.counter);
            put(state, 8, r.angle);
            state[12] = u8::from(r.clockwise);
            put_u32(state, 13, r.mode);
            bool_slot(state, 17, on_off(r.active));
            number_slot(state, 22, number(r.rotation));
            number_slot(state, 30, number(r.rotation + 1));
            composite_slot(state, 54, composite(r.data));
            composite_slot(state, 190, composite(r.missile));
            composite_slot(state, 326, composite(r.gimbal));
        }
        // Viewing scope (`sub_14036DB60`, 29 bytes): "Occupied".
        Signal::Scope { occupied, .. } if len == 29 => bool_slot(state, 24, on_off(*occupied)),
        _ => {}
    }
}

/// The solid rockets' islands (`r_island_%u`, 16 bytes each:
/// `fuel_factor`, `fuel_capacity`, `fuel_count`, `fuel_burned`;
/// `sub_140348640`), at `at`, in the islands' order.
pub(super) fn write_rocket_islands(islands: &[Island], at: &[usize], block: &mut [u8]) {
    for (island, &at) in islands.iter().zip(at) {
        let Some(place) = block.get_mut(at..at + 16) else { continue };
        place[0..4].copy_from_slice(&island.fuel_factor.to_le_bytes());
        place[4..8].copy_from_slice(&island.fuel_capacity.to_le_bytes());
        place[8..12].copy_from_slice(&island.fuel_count.to_le_bytes());
        place[12..16].copy_from_slice(&island.fuel_burned.to_le_bytes());
    }
}

#[cfg(test)]
mod tests;
