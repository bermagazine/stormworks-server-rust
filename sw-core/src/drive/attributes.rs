//! What a component definition says about a part that drives: the
//! attributes the original's motor, wheel, propeller, rudder and gearbox
//! code reads (`drive_chain.md`, 3, 4.1, 5.1, 5.3, 2.3; the readers are
//! `sub_14022AFB0` and its like).
//!
//! Kept apart from the rest of [`crate::definition::ComponentDefinition`],
//! which has one field for all of it.

use crate::xml::Tag;

/// `flags` of a class-41 wheel: it has no suspension (every
/// `wheel_advanced_*` and tank wheel without `_sus`).
pub const FLAG_NO_SUSPENSION: u64 = 0x80_0000;
/// `flags` of a force emitter: it pushes on water, not on air.
pub const FLAG_WATER_PROPELLER: u64 = 2;
/// `flags` of a force emitter: its one input is the blades' pitch, and its
/// weight goes by how many blades it has.
pub const FLAG_PITCH_INPUT: u64 = 4;

/// The classes of the parts this is about (`type` of a definition).
pub const CLASS_SEAT: u32 = 1;
pub const CLASS_FORCE_EMITTER: u32 = 2;
pub const CLASS_ENGINE: u32 = 5;
pub const CLASS_RUDDER: u32 = 18;
pub const CLASS_ELECTRIC: u32 = 31;
pub const CLASS_TORQUE: u32 = 33;
pub const CLASS_WHEEL_ADVANCED: u32 = 41;

/// `electric_type` of a class-31 part that is a motor; 1 is a generator, 2
/// a battery, then breaker, relay, solar panel and diode.
pub const ELECTRIC_MOTOR: u32 = 0;

/// The attributes, named as the files name them. What a file leaves out
/// has the value the original's reader starts from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attributes {
    /// For a motor or generator its weight in its torque island; for a
    /// propeller a thousand times its inertia. Not a limit of any force.
    pub force_emitter_max_force: f32,
    /// Which way a force emitter pushes, in the definition's frame.
    pub force_dir: [f32; 3],
    pub force_emitter_default_pitch: f32,
    pub force_emitter_rotation_speed: f32,
    pub force_emitter_blade_physics_length: f32,
    /// How far along its axis a rotor's blades are from its origin
    /// (`def+2096`).
    pub force_emitter_blade_height: f32,
    pub force_emitter_blade_efficiency: f32,
    pub force_emitter_efficiency: f32,
    pub electric_type: u32,
    pub electric_magnitude: f32,
    pub electric_charge_capacity: f32,
    /// Of any class, where [`crate::definition::Wheel`] is only for the
    /// two wheel classes.
    pub wheel_radius: f32,
    /// `wheel_suspension_height` (`def+2132`, default 1.0 in the reader
    /// `sub_14022AFB0`): how far below a train bogie's middle
    /// the rail runs.
    pub wheel_suspension_height: f32,
    pub wheel_type: u32,
    /// Which axis of the definition a wheel's axle is: 1, its y, for every
    /// wheel of the game.
    pub constraint_axis: u32,
    /// Where a wheel's hub is, in metres from the definition's origin.
    pub constraint_pos_parent: [f32; 3],
    /// The voxel that tells whether the part is inside a hull.
    pub compartment_sample_pos: [f32; 3],
    /// A rudder's hinge and the normal of its plate.
    pub dynamic_rotation_axes: [f32; 3],
    pub dynamic_side_axis: [f32; 3],
    /// How far a rudder turns, in radians.
    pub dynamic_min_rotation: f32,
    pub dynamic_max_rotation: f32,
    pub rudder_surface_area: f32,
    /// 0 rudder, 1 wing, 2 keel.
    pub rudder_type: u32,
    /// 0 clutch, 1 gearbox, 2 meter, 3 crank.
    pub torque_component_type: u32,
    /// For an engine of the old kind (class 5): two thousand times its
    /// weight in its torque island.
    pub engine_max_force: f32,
    /// For a part of a modular engine (class 52): what of its inertia is
    /// free of friction (`def+2120`; flywheels).
    pub engine_frictionless_force: f32,
    /// For a joint (class 7, `reference/notes/joints.md` 2.1): 0 a hinge,
    /// 1 a slider; how far it moves (hinge: turns, slider: metres, all of
    /// the range); where it holds its other half, in metres from the
    /// definition's origin (`constraint_pos_parent` above is the half's
    /// own); how strong and fast its motor is.
    pub constraint_type: u32,
    pub constraint_range_of_motion: f32,
    pub constraint_pos_child: [f32; 3],
    pub max_motor_force: f32,
    pub max_motor_speed: f32,
    /// For an electric pump (class 25): how far it raises the pressure
    /// on its out side over its in side, atmospheres at full charge
    /// (`def+3736`; `reference/notes/fluids.md` 3.1).
    pub pump_pressure: f32,
}

impl Default for Attributes {
    fn default() -> Attributes {
        Attributes {
            force_emitter_max_force: 0.0,
            force_dir: [0.0; 3],
            force_emitter_default_pitch: 0.0,
            force_emitter_rotation_speed: 1.0,
            force_emitter_blade_physics_length: 4.0,
            force_emitter_blade_height: 0.0,
            force_emitter_blade_efficiency: 0.01,
            force_emitter_efficiency: 1.0,
            electric_type: 0,
            electric_magnitude: 0.0,
            electric_charge_capacity: 0.0,
            wheel_radius: 0.0,
            wheel_suspension_height: 1.0,
            wheel_type: 0,
            constraint_axis: 0,
            constraint_pos_parent: [0.0; 3],
            compartment_sample_pos: [0.0; 3],
            dynamic_rotation_axes: [0.0; 3],
            dynamic_side_axis: [0.0; 3],
            dynamic_min_rotation: 0.0,
            dynamic_max_rotation: 0.0,
            rudder_surface_area: 0.0,
            rudder_type: 0,
            torque_component_type: 0,
            engine_max_force: 0.0,
            engine_frictionless_force: 0.0,
            constraint_type: 0,
            constraint_range_of_motion: 0.0,
            constraint_pos_child: [0.0; 3],
            max_motor_force: 0.0,
            max_motor_speed: 5.0,
            pump_pressure: 0.0,
        }
    }
}

/// A number of a tag; what is not there, not a number or not finite
/// leaves `to` as it is. No definition is refused for these.
fn number(tag: &Tag, name: &str, to: &mut f32) {
    if let Some(value) = tag.get(name).and_then(|text| text.trim().parse::<f32>().ok()).filter(|v| v.is_finite()) {
        *to = value;
    }
}

fn whole(tag: &Tag, name: &str, to: &mut u32) {
    if let Some(value) = tag.get(name).and_then(|text| text.trim().parse().ok()) {
        *to = value;
    }
}

fn xyz(tag: &Tag, to: &mut [f32; 3]) {
    for (name, to) in ["x", "y", "z"].into_iter().zip(to) {
        number(tag, name, to);
    }
}

impl Attributes {
    /// Takes what a tag of a definition file has of these: to be called
    /// for every tag, with the names of the elements the tag is inside.
    pub fn read(&mut self, path: &[&str], tag: &Tag) {
        match (path, tag.name) {
            ([], "definition") => {
                number(tag, "force_emitter_max_force", &mut self.force_emitter_max_force);
                number(tag, "force_emitter_default_pitch", &mut self.force_emitter_default_pitch);
                number(tag, "force_emitter_rotation_speed", &mut self.force_emitter_rotation_speed);
                number(tag, "force_emitter_blade_physics_length", &mut self.force_emitter_blade_physics_length);
                number(tag, "force_emitter_blade_height", &mut self.force_emitter_blade_height);
                number(tag, "force_emitter_blade_efficiency", &mut self.force_emitter_blade_efficiency);
                number(tag, "force_emitter_efficiency", &mut self.force_emitter_efficiency);
                whole(tag, "electric_type", &mut self.electric_type);
                number(tag, "electric_magnitude", &mut self.electric_magnitude);
                number(tag, "electric_charge_capacity", &mut self.electric_charge_capacity);
                number(tag, "wheel_radius", &mut self.wheel_radius);
                number(tag, "wheel_suspension_height", &mut self.wheel_suspension_height);
                whole(tag, "wheel_type", &mut self.wheel_type);
                whole(tag, "constraint_axis", &mut self.constraint_axis);
                number(tag, "dynamic_min_rotation", &mut self.dynamic_min_rotation);
                number(tag, "dynamic_max_rotation", &mut self.dynamic_max_rotation);
                number(tag, "rudder_surface_area", &mut self.rudder_surface_area);
                whole(tag, "rudder_type", &mut self.rudder_type);
                whole(tag, "torque_component_type", &mut self.torque_component_type);
                number(tag, "engine_max_force", &mut self.engine_max_force);
                number(tag, "engine_frictionless_force", &mut self.engine_frictionless_force);
                whole(tag, "constraint_type", &mut self.constraint_type);
                number(tag, "constraint_range_of_motion", &mut self.constraint_range_of_motion);
                number(tag, "max_motor_force", &mut self.max_motor_force);
                number(tag, "max_motor_speed", &mut self.max_motor_speed);
                number(tag, "pump_pressure", &mut self.pump_pressure);
            }
            (["definition"], "force_dir") => xyz(tag, &mut self.force_dir),
            (["definition"], "constraint_pos_parent") => xyz(tag, &mut self.constraint_pos_parent),
            (["definition"], "constraint_pos_child") => xyz(tag, &mut self.constraint_pos_child),
            (["definition"], "compartment_sample_pos") => xyz(tag, &mut self.compartment_sample_pos),
            (["definition"], "dynamic_rotation_axes") => xyz(tag, &mut self.dynamic_rotation_axes),
            (["definition"], "dynamic_side_axis") => xyz(tag, &mut self.dynamic_side_axis),
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::definition::ComponentDefinition;

    use super::*;

    #[test]
    fn a_definition_gives_what_its_part_drives_with() {
        let text = "<definition name=\"Propeller\" type=\"2\" mass=\"5\" flags=\"524291\" force_emitter_max_force=\"20000\" \
            force_emitter_blade_physics_length=\"0.25\" force_emitter_blade_efficiency=\"0.075\" force_emitter_default_pitch=\"1\" \
            electric_type=\"junk\" wheel_radius=\"inf\">\n\t<force_dir x=\"0\" y=\"-1\" z=\"0\"/>\n\t<constraint_pos_parent y=\"0.5\"/>\n\
            \t<dynamic_side_axis x=\"1\"/>\n\t<voxels><voxel flags=\"1\"><position/><force_dir x=\"9\"/></voxel></voxels>\n</definition>";
        let d = ComponentDefinition::parse(text).unwrap();
        let a = d.drive;
        assert_eq!((d.class, a.force_emitter_max_force, a.force_dir), (CLASS_FORCE_EMITTER, 20000.0, [0.0, -1.0, 0.0]));
        assert_eq!((a.force_emitter_blade_physics_length, a.force_emitter_blade_efficiency, a.force_emitter_default_pitch), (0.25, 0.075, 1.0));
        assert_eq!((a.constraint_pos_parent, a.dynamic_side_axis), ([0.0, 0.5, 0.0], [1.0, 0.0, 0.0]));
        assert!(d.flags & FLAG_WATER_PROPELLER != 0 && d.flags & FLAG_PITCH_INPUT == 0);
        // What is left out is the reader's own; what is no number is as
        // if left out.
        assert_eq!((a.force_emitter_rotation_speed, a.force_emitter_efficiency, a.electric_type, a.wheel_radius), (1.0, 1.0, 0, 0.0));
        assert_eq!(ComponentDefinition::default().drive, Attributes::default());
    }

    /// Against the game's own files (`SW_GAME_ROM`, the `rom` folder of
    /// v1.15.26): the values `drive_chain.md` quotes from them. Without
    /// the variable nothing is checked.
    #[test]
    fn the_games_definitions_say_what_the_note_quotes() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut catalog = crate::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut get = |name: &str| catalog.get(name).unwrap_or_else(|e| panic!("{e}"));
        // Motors: weight in the island and draw (3).
        for (name, magnitude, force) in [("motor_small", 1.2, 2.0), ("motor_medium", 1.1, 60.0), ("motor_large", 1.05, 250.0)] {
            let d = get(name);
            assert_eq!((d.class, d.drive.electric_type), (CLASS_ELECTRIC, ELECTRIC_MOTOR), "{name}");
            assert_eq!((d.drive.electric_magnitude, d.drive.force_emitter_max_force), (magnitude, force), "{name}");
        }
        assert_eq!(get("generator_medium").drive.electric_type, 1);
        assert_eq!(get("battery_small").drive.electric_charge_capacity, 1600.0);
        // Wheels (4.1).
        for (name, mass, radius, hub_y, suspension) in
            [("wheel_advanced_3_sus", 15.0, 0.35, 0.5, true), ("wheel_advanced_3", 10.0, 0.35, 0.25, false), ("wheel_advanced_5", 20.0, 0.58, 0.25, false)]
        {
            let d = get(name);
            assert_eq!((d.class, d.mass, d.drive.wheel_radius, d.drive.constraint_axis), (CLASS_WHEEL_ADVANCED, mass, radius, 1), "{name}");
            assert_eq!(d.drive.constraint_pos_parent, [0.0, hub_y, 0.0], "{name}");
            assert_eq!(d.flags & FLAG_NO_SUSPENSION == 0, suspension, "{name}");
            eprintln!("vehicle wheel {name}: wheel_type {} flags {:#x}", d.drive.wheel_type, d.flags);
        }
        for name in ["wheel_tank_1", "wheel_tank_drive_5", "wheel_advanced_9_sus"] {
            let d = get(name);
            eprintln!("vehicle wheel {name}: wheel_type {} flags {:#x} radius {} hub {:?}", d.drive.wheel_type, d.flags, d.drive.wheel_radius, d.drive.constraint_pos_parent);
        }
        // Propellers (5.1).
        for (name, flags, force, speed, length, blades, pitch, dir) in [
            ("propeller", 0x80003, 20000.0, 1.0, 0.25, 0.075, 1.0, [0.0, -1.0, 0.0]),
            ("large_propeller", 0x80003, 100000.0, 1.0, 0.5, 0.15, 1.0, [0.0, -1.0, 0.0]),
            ("giga_prop_small", 0x80003, 200000.0, 0.5, 1.0, 0.25, 1.0, [0.0, -1.0, 0.0]),
            ("azimuth_thruster", 0x80003, 40000.0, 1.0, 0.25, 0.15, 1.0, [0.0, 0.0, 1.0]),
            ("propeller_pitch_small", 7, 20000.0, 1.0, 0.27, 0.075, 0.0, [0.0, -1.0, 0.0]),
        ] {
            let d = get(name);
            let a = d.drive;
            assert_eq!((d.class, d.flags, a.force_emitter_max_force, a.force_dir), (CLASS_FORCE_EMITTER, flags, force, dir), "{name}");
            assert_eq!((a.force_emitter_rotation_speed, a.force_emitter_blade_physics_length), (speed, length), "{name}");
            assert_eq!((a.force_emitter_blade_efficiency, a.force_emitter_default_pitch, a.force_emitter_efficiency), (blades, pitch, 1.0), "{name}");
        }
        // The rudder (5.3).
        let d = get("rudder");
        let a = d.drive;
        assert_eq!((d.class, a.rudder_type, a.rudder_surface_area), (CLASS_RUDDER, 0, 13.0));
        assert_eq!((a.dynamic_rotation_axes, a.dynamic_side_axis, a.compartment_sample_pos), ([0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]));
        assert!((a.dynamic_min_rotation + 0.785398).abs() < 1e-6 && (a.dynamic_max_rotation - 0.785398).abs() < 1e-6, "{a:?}");
        // Gearbox and clutch (2.3).
        for (name, kind) in [("clutch", 0), ("gearbox", 1)] {
            if let Ok(d) = catalog.get(name) {
                assert_eq!((d.class, d.drive.torque_component_type), (CLASS_TORQUE, kind), "{name}");
            }
        }
    }
}
