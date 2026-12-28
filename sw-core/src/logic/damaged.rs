//! The damage of a vehicle's components ([`crate::damage`]) as its parts
//! read it: every part's tick that tests `damage` (`comp+8`) is handed the
//! value of its component before the parts tick, and an engine, whose own
//! tick raises its damage when it overheats, hands it back after.
//!
//! What a damaged part does is its class's (`damage_weapons.md` 1.5):
//! where its tick tests `damage != 0` it stops, a gyro flickers at 1 and
//! gives nothing above, an engine misfires and from level 20 gives
//! nothing. Of the parts here, those whose ticks were read with their
//! damage are handed it: seats, motors and generators, batteries,
//! breakers, relays, solar panels and diodes, engines, ray-cast wheels,
//! rudders and wings, clutches and gearboxes, gyros, jet parts, rockets,
//! microprocessors, joints, holders, steam and nuclear parts, and a rope
//! hook, which only lets go. The parts that keep nothing of it - buttons,
//! lamps, dials, gates, doors, class-4 wheels, winches, signals, the
//! smaller classes - are given it as they tick (`Logic::tick_bodies`), and
//! a lamp's flicker is [`super::flicker`]'s.
//!
//! What breaks may catch fire: [`Logic::gather_ignitions`].

use super::{Kind, Logic};
use crate::damage::Damage;

/// The modular engine parts (`def+11456`) that catch fire when they break:
/// the cylinders (`sub_1403B1A10`, cases 1, 22 and 27).
const BURNING_MODULES: [u32; 3] = [1, 22, 27];

impl Logic {
    /// The damage of the vehicle's components.
    pub fn damage(&self) -> &Damage {
        &self.damage
    }

    /// The same, to be changed: by an event that damages or repairs the
    /// vehicle. The parts are handed what changed before their next tick.
    pub fn damage_mut(&mut self) -> &mut Damage {
        &mut self.damage
    }

    /// Whether the component there turns blades: a contact there is one of
    /// kind 1 (its vtable's +88).
    pub fn has_blades_at(&self, body: u32, voxel: [i32; 3]) -> bool {
        let Some(component) = self.damage.component_at(body, voxel) else { return false };
        self.parts.iter().any(|p| p.body == body && p.component == component && matches!(p.kind, Kind::Rotor { .. } | Kind::Propeller { .. }))
    }

    /// Applies an already-received kind-1 event 52 to its rotor. The event
    /// position identifies the component; its vector field is the contact
    /// point in the rotor blade body's local frame.
    pub fn strike_rotor_blade(&mut self, body: u32, at: [f32; 3], contact: [f32; 3]) -> bool {
        let Some(component) = self.damage.component_at(body, crate::damage::voxel(at)) else { return false };
        let Some(kind) = self
            .parts
            .iter()
            .find(|part| part.body == body && part.component == component)
            .map(|part| part.kind)
        else {
            return false;
        };
        match kind {
            Kind::Rotor { rotor } => {
                let Some(r) = self.drive.rotors.get(rotor as usize) else { return false };
                let Some(blades) = r.blades else { return false };
                let Some(blade) = blades.blade_at(r.blade_state.active_rotors, contact) else { return false };
                self.drive.rotors[rotor as usize].blade_state.strike(blade)
            }
            Kind::Propeller { propeller } => {
                let Some(p) = self.drive.propellers.get(propeller as usize) else { return false };
                let Some(blades) = p.blades else { return false };
                let Some(blade) = blades.blade_at(p.blade_state.active_rotors, contact) else { return false };
                self.drive.propellers[propeller as usize].blade_state.strike(blade)
            }
            _ => false,
        }
    }

    /// Applies event 25 / a negative `server.addDamage`, then restores one
    /// missing blade every fifth eligible repair for each healthy rotor in
    /// the repair sphere (`sub_1403B14C0`).
    pub fn repair_damage(
        &mut self,
        body: u32,
        voxel: [i32; 3],
        amount: i32,
        radius: f32,
        out: &mut Vec<crate::damage::Changed>,
    ) -> bool {
        let nearby = self.damage.components_to_repair(body, voxel, radius);
        if !self.damage.repair(body, voxel, amount, radius, out) {
            return false;
        }
        for component in nearby {
            if self.damage.value(body, component) != 0 {
                continue;
            }
            let Some(kind) = self
                .parts
                .iter()
                .find(|part| part.body == body && part.component == component)
                .map(|part| part.kind)
            else {
                continue;
            };
            match kind {
                Kind::Rotor { rotor } => {
                    if let Some(r) = self.drive.rotors.get_mut(rotor as usize) {
                        r.blade_state.repair(r.params.blades.max(0.0) as u32);
                    }
                }
                Kind::Propeller { propeller } => {
                    if let Some(p) = self.drive.propellers.get_mut(propeller as usize) {
                        p.blade_state.repair(p.params.blades.max(0.0) as u32);
                    }
                }
                _ => {}
            }
        }
        true
    }

    /// Hands every part that reads its damage the damage of its
    /// component, when any changed. Whether any did.
    pub(super) fn hand_on_damage(&mut self) -> bool {
        if !self.damage.take_changed() {
            return false;
        }
        self.hurt = self.damage.any();
        let drive = &mut self.drive;
        let d = &mut drive.damaged;
        d.seats.resize(drive.seats.len(), 0);
        d.motors.resize(drive.motors.len(), 0);
        d.wheels.resize(drive.wheels.len(), 0);
        d.rudders.resize(drive.rudders.len(), 0);
        d.gears.resize(drive.gears.len(), 0);
        d.gyros.resize(drive.gyros.len(), 0);
        d.jet_parts.resize(drive.jet_parts.len(), 0);
        d.rockets.resize(drive.rockets.len(), 0);
        for part in &mut self.parts {
            let value = self.damage.value(part.body, part.component);
            let at = |list: &mut Vec<u32>, index: u32| {
                if let Some(v) = list.get_mut(index as usize) {
                    *v = value;
                }
            };
            if let Kind::Holder { damaged, .. } = &mut part.kind {
                // It charges and fills nothing (`sub_1402FDDB0`, line 39).
                *damaged = value != 0;
            }
            match part.kind {
                Kind::Joint { joint } => {
                    if let Some(j) = drive.joints.get_mut(joint as usize) {
                        j.state.damage = value as u8;
                    }
                }
                Kind::Hook { hook, .. } => {
                    // Damage that does not fall makes it let its rope go
                    // (`sub_14031CFF0`), once: the ropes spend the wish.
                    if self.damage.flags(part.body, part.component)[0] != 0 {
                        self.damage.set_flag(part.body, part.component, 0, false);
                        if let Some(h) = self.hooks.get_mut(hook as usize) {
                            h.detach = true;
                        }
                    }
                }
                Kind::Steam { steam } => {
                    if let Some(p) = self.steam.parts.get_mut(steam as usize) {
                        // The flag: its setter was called, which marks a
                        // hot one again though its damage stays at 50.
                        let called = self.damage.flags(part.body, part.component)[0] != 0;
                        if called || p.damage != value {
                            p.set_damage(value);
                            self.damage.set_flag(part.body, part.component, 0, false);
                        }
                    }
                }
                Kind::Nuclear { nuclear } => {
                    if let Some(p) = self.nuclear.parts.get_mut(nuclear as usize) {
                        // The flag: it was damaged from 0 since the last
                        // tick, so one that has damage was repaired first.
                        if p.damage != 0 && self.damage.flags(part.body, part.component)[0] != 0 {
                            p.set_damage(0);
                        }
                        if p.damage != value {
                            p.set_damage(value);
                        }
                    }
                }
                Kind::Seat { seat } => at(&mut drive.damaged.seats, seat),
                Kind::Motor { motor } => at(&mut drive.damaged.motors, motor),
                Kind::Wheel { wheel } => at(&mut drive.damaged.wheels, wheel),
                Kind::Rudder { rudder } => at(&mut drive.damaged.rudders, rudder),
                Kind::Gear { gear } => at(&mut drive.damaged.gears, gear),
                Kind::Gyro { gyro } => at(&mut drive.damaged.gyros, gyro),
                Kind::Jet { jet } => {
                    at(&mut drive.damaged.jet_parts, jet);
                    if let Some(j) = drive.jet_parts.get_mut(jet as usize) {
                        // Its `fire`, which damage 0 clears.
                        j.fire = self.damage.flags(part.body, part.component)[0] != 0;
                    }
                }
                Kind::Rocket { rocket } => at(&mut drive.damaged.rockets, rocket),
                Kind::Cell { cell } => {
                    if let Some(c) = drive.cells.get_mut(cell as usize) {
                        c.damaged = value != 0;
                    }
                }
                Kind::Engine { engine } => {
                    if let Some(e) = drive.engines.get_mut(engine as usize) {
                        e.state.level = value;
                        // Its `fire` (+1482), which the setter clears with
                        // damage 0 (`sub_14025F670`).
                        e.state.exploded = self.damage.flags(part.body, part.component)[1] != 0;
                    }
                }
                Kind::Module { module } => {
                    if let Some(m) = drive.modular.modules.get_mut(module as usize) {
                        m.damage = value;
                        // `sub_14035BD40`: repairing to zero clears +1701.
                        m.fire = self.damage.flags(part.body, part.component)[1] != 0;
                    }
                }
                Kind::Chip { chip } => {
                    if let Some(c) = self.chips.get_mut(chip as usize) {
                        c.damage = value;
                    }
                }
                _ => {}
            }
        }
        // Class 24/25 ticks read the same component damage at comp+8
        // (sub_140302340 and sub_14030F810). Some, such as the manual
        // pump, have a separate logic part, so walk the fluid parts by
        // their own body/component identifiers.
        for part in &mut drive.fluids.parts {
            part.damaged = self.damage.value(part.body, part.component) != 0;
        }
        true
    }

    /// Takes back the damage that parts' own ticks raised, through the
    /// setter: class-5 and class-52 engines that overheat, with their
    /// persistent `fire` flags (+1482 and +1701), a jet that blew up or
    /// took in water, with its parts' (+1209), and hot fuel rods.
    pub(super) fn take_back_damage(&mut self) {
        let jets = std::mem::take(&mut self.drive.jets_struck);
        let rods = std::mem::take(&mut self.nuclear.struck);
        if !jets && !rods && self.drive.engines.is_empty() && self.drive.modular.modules.is_empty() {
            return;
        }
        for part in &self.parts {
            match part.kind {
                Kind::Engine { engine } => {
                    let state = self.drive.engines[engine as usize].state;
                    if state.level != self.damage.value(part.body, part.component) {
                        self.damage.set(part.body, part.component, state.level);
                    }
                    self.damage.set_flag(part.body, part.component, 1, state.exploded);
                }
                Kind::Module { module } => {
                    let state = &self.drive.modular.modules[module as usize];
                    if state.damage != self.damage.value(part.body, part.component) {
                        self.damage.set(part.body, part.component, state.damage);
                    }
                    self.damage.set_flag(part.body, part.component, 1, state.fire);
                }
                Kind::Jet { jet } if jets => {
                    let level = self.drive.damaged.jet_parts.get(jet as usize).copied().unwrap_or(0);
                    if level != self.damage.value(part.body, part.component) {
                        self.damage.set(part.body, part.component, level);
                    }
                    self.damage.set_flag(part.body, part.component, 0, self.drive.jet_parts[jet as usize].fire);
                }
                Kind::Nuclear { nuclear } if rods => {
                    let level = self.nuclear.parts[nuclear as usize].damage;
                    if level != self.damage.value(part.body, part.component) {
                        self.damage.set(part.body, part.component, level);
                    }
                }
                _ => {}
            }
        }
    }

    /// What catches fire in this tick, after the parts' ticks (their step
    /// C, `vt+848` of v1.15.33, which puts a component on the vehicles'
    /// list, `sub_14028DA40`): an engine (`sub_1402B5BF0`), a cylinder
    /// (`sub_1403B1A10`), a battery (`sub_140368370`) and a reactor's part
    /// (`sub_1403855C0`) once when it is first damaged, a firebox or
    /// furnace hotter than 150 degrees whenever its damage is set
    /// (`sub_140378720`), and an engine or coolant manifold whose coolant
    /// is over 210 degrees and more than a fifth other than water. `struck`:
    /// damage changed since the last tick.
    pub(super) fn gather_ignitions(&mut self, struck: bool) {
        let drive = &self.drive;
        if !struck && !self.damage.is_changed() && drive.boiled.is_empty() && drive.modular.queued.is_empty() {
            return;
        }
        for part in &self.parts {
            let marked = match part.kind {
                Kind::Engine { .. } | Kind::Cell { .. } => self.damage.spend_flag(part.body, part.component),
                Kind::Module { module } => {
                    drive.modular.modules.get(module as usize).is_some_and(|m| BURNING_MODULES.contains(&m.kind))
                        && self.damage.spend_flag(part.body, part.component)
                }
                Kind::Steam { steam } => self.steam.parts.get_mut(steam as usize).is_some_and(|p| std::mem::take(&mut p.hot_damage)),
                Kind::Nuclear { nuclear } => {
                    let marked = self.damage.spend_flag(part.body, part.component);
                    self.nuclear.parts.get_mut(nuclear as usize).is_some_and(|p| std::mem::take(&mut p.damaged)) || marked
                }
                _ => false,
            };
            let boiled = match part.kind {
                Kind::Engine { engine } => drive.boiled.contains(&engine),
                Kind::Module { module } => drive.modular.queued.contains(&module),
                _ => false,
            };
            if marked || boiled {
                self.fires.light(part.body, part.component);
            }
        }
        self.drive.boiled.clear();
        self.drive.modular.queued.clear();
    }

    /// Writes every component's damage into the vehicle's state block:
    /// `at` is, for each component, its body, its place in the body and
    /// where its `damage` is in the block.
    pub fn write_damage(&self, at: &[(u32, u32, usize)], block: &mut [u8]) {
        for &(body, component, place) in at {
            if let Some(field) = block.get_mut(place..place + 4) {
                field.copy_from_slice(&self.damage.value(body, component).to_le_bytes());
            }
        }
    }
}

#[cfg(test)]
mod classes;

#[cfg(test)]
mod tests {
    use crate::blueprint::Blueprint;
    use crate::definition::{Catalog, ComponentDefinition, Voxel};
    use crate::logic::Logic;

    /// Two blocks: a hit next to the second damages it alone, and the
    /// state block is given each component's damage.
    #[test]
    fn the_damage_of_every_component_is_written_into_the_block() {
        let mut catalog = Catalog::empty();
        let cell = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: cell, ..Default::default() });
        let text = r#"<vehicle><bodies><body><components><c d="01_block"><o/></c><c d="01_block"><o><vp x="1"/></o></c></components></body></bodies></vehicle>"#;
        let plan = Blueprint::parse(text).unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        let mut out = Vec::new();
        logic.damage_mut().apply(0, [0.25, 0.0, 0.0], 400.0, 0.0, &mut out);
        assert_eq!((logic.damage().value(0, 0), logic.damage().value(0, 1)), (0, 1));
        logic.tick();
        let mut block = vec![0u8; 8];
        logic.write_damage(&[(0, 0, 0), (0, 1, 4), (0, 2, 8)], &mut block);
        assert_eq!(block, [0, 0, 0, 0, 1, 0, 0, 0]);
    }

    /// The modular cylinder reads its component's damage in step B and
    /// must receive repairs too (`sub_14035BD40`).
    #[test]
    fn modular_engine_receives_damage_and_repair() {
        let mut catalog = Catalog::empty();
        let cell = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("cylinder", ComponentDefinition {
            class: 52, engine_module_type: 1, mass: 1.0, voxels: cell,
            ..Default::default()
        });
        let plan = Blueprint::parse(r#"<vehicle><bodies><body><components><c d="cylinder"><o/></c></components></body></bodies></vehicle>"#).unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        assert_eq!(logic.drive.modular.modules.len(), 1);
        logic.damage_mut().set(0, 0, 2);
        logic.tick();
        assert_eq!(logic.drive.modular.modules[0].damage, 2);
        logic.drive.modular.modules[0].fire = true;
        logic.tick();
        assert_eq!(logic.damage().flags(0, 0)[1], 1);
        logic.damage_mut().set(0, 0, 0);
        logic.tick();
        assert_eq!(logic.drive.modular.modules[0].damage, 0);
        assert!(!logic.drive.modular.modules[0].fire);
        assert_eq!(logic.damage().flags(0, 0)[1], 0);
    }

    /// A component hit must reach the fluid part before its next tick:
    /// the pressure sensor clears its output, while the neighbouring pump
    /// stays healthy. Repair and a hit on the pump reverse those flags.
    #[test]
    fn component_damage_reaches_fluid_sensors_and_pumps() {
        use crate::fluid::net::{CLASS_FLUID, CLASS_PUMP};

        let mut catalog = Catalog::empty();
        let cell = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("pressure", ComponentDefinition {
            class: CLASS_FLUID, water_component_type: 6, mass: 1.0,
            voxels: cell.clone(), ..Default::default()
        });
        catalog.insert("pump", ComponentDefinition {
            class: CLASS_PUMP, mass: 1.0, voxels: cell,
            ..Default::default()
        });
        let plan = Blueprint::parse(r#"<vehicle><bodies><body><components><c d="pressure"><o/></c><c d="pump"><o><vp x="1"/></o></c></components></body></bodies></vehicle>"#).unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        assert_eq!(logic.drive.fluids.parts.len(), 2);
        let output = logic.drive.fluids.parts[0].outputs[0] as usize;
        logic.numbers[output] = 17.0;
        logic.damage_mut().set(0, 0, 2);
        logic.tick();
        assert_eq!(logic.numbers[output], 0.0);
        assert!(logic.drive.fluids.parts[0].damaged);
        assert!(!logic.drive.fluids.parts[1].damaged);

        logic.damage_mut().set(0, 0, 0);
        logic.damage_mut().set(0, 1, 1);
        logic.numbers[output] = 17.0;
        logic.tick();
        assert_eq!(logic.numbers[output], 17.0);
        assert!(!logic.drive.fluids.parts[0].damaged);
        assert!(logic.drive.fluids.parts[1].damaged);
    }

}
