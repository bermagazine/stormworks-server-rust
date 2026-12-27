//! What a component definition says about a part that flies, beyond what
//! [`crate::drive::attributes::Attributes`] already has of it (`flight.md`,
//! 4.2, 5.1, 6; the reader is `sub_14022AFB0`).
//!
//! Wings, control surfaces, rotors and propellers go by the attributes
//! of the parts that drive - `rudder_*`, `dynamic_*`, `force_emitter_*`,
//! `force_dir`, `electric_magnitude` - which are read there. Here is the
//! rest: whether a rotor has blades of its own, what part of a jet a
//! definition is and where it joins the next, what part of a rocket.

use crate::xml::Tag;

/// The classes of the parts this is about (`type` of a definition); wings
/// and control surfaces are [`crate::drive::attributes::CLASS_RUDDER`],
/// rotors and propellers [`crate::drive::attributes::CLASS_FORCE_EMITTER`].
pub const CLASS_GYRO: u32 = 14;
pub const CLASS_JET: u32 = 34;
pub const CLASS_PARACHUTE: u32 = 35;
pub const CLASS_ROCKET: u32 = 47;
pub const CLASS_REACTION_WHEEL: u32 = 60;

/// `flags` of a force emitter: it has no body of blades that turns (fans,
/// boat propellers).
pub const FLAG_NO_ROTOR_BODY: u64 = 0x8_0000;
/// `flags` of a force emitter: it twists its vehicle against its turning
/// (`rotor_coaxial_*`).
pub const FLAG_REACTION_COUPLE: u64 = 0x4000_0000;
/// `flags` of a jet's exhaust: its nozzle turns.
pub const FLAG_ROTATING_EXHAUST: u64 = 0x20_0000;

/// `rudder_type` of a class-18 part.
pub const RUDDER_PLATE: u32 = 0;
pub const RUDDER_WING: u32 = 1;
pub const RUDDER_KEEL: u32 = 2;

/// `rocket_type` of a class-47 part.
pub const ROCKET_NOZZLE: u32 = 0;
pub const ROCKET_BODY: u32 = 1;
pub const ROCKET_LIQUID: u32 = 2;

/// `jet_engine_component_type` of a class-34 part.
pub const JET_INTAKE: u32 = 0;
pub const JET_COMPRESSOR: u32 = 1;
pub const JET_CHAMBER: u32 = 2;
pub const JET_TURBINE: u32 = 3;
pub const JET_EXHAUST: u32 = 4;
pub const JET_DUCT: u32 = 5;

/// A face of a jet part where the next part joins: a cell of the
/// definition's grid and the way out of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JetFace {
    pub position: [i32; 3],
    pub normal: [i32; 3],
}

/// The attributes, named as the files name them.
#[derive(Debug, Clone, PartialEq)]
pub struct Attributes {
    /// `mesh_1_name` is given: the part has a mesh for its blades, which
    /// makes its inertia go by how many it has
    /// ([`crate::flight::rotor::BLADE_MESH_LOADED`]). Propellers of
    /// aircraft and rotors have one, fans and boat propellers none.
    pub blade_mesh: bool,
    /// 0 nozzle, 1 fuel body or fins, 2 liquid engine; 1 when left out.
    pub rocket_type: u32,
    /// `d0` and `d1` of the rocket's formulas: a nozzle burns by `d0`
    /// squared, and each part holds `d0 * d1 * d0` of fuel. 1 when left
    /// out.
    pub door_side_dist: u32,
    pub door_up_dist: u32,
    /// How many `<voxel>` entries the definition has (`def+184`): a
    /// rocket part's fuel weighs by it, a liquid engine pushes by it.
    pub voxel_count: u32,
    pub jet_engine_component_type: u32,
    /// Factor of an exhaust's thrust; 1 on all three of the game's, and
    /// taken as 1 when left out.
    pub jet_engine_efficiency: f32,
    /// Faces toward the intake side, and toward the exhaust side. A duct
    /// has all of its faces in the second list.
    pub jet_engine_connections_prev: Vec<JetFace>,
    pub jet_engine_connections_next: Vec<JetFace>,
    /// 0 for the game's `gyro`.
    pub gyro_type: u32,
}

impl Default for Attributes {
    fn default() -> Attributes {
        Attributes {
            blade_mesh: false,
            rocket_type: ROCKET_BODY,
            door_side_dist: 1,
            door_up_dist: 1,
            voxel_count: 0,
            jet_engine_component_type: JET_INTAKE,
            jet_engine_efficiency: 1.0,
            jet_engine_connections_prev: Vec::new(),
            jet_engine_connections_next: Vec::new(),
            gyro_type: 0,
        }
    }
}

fn whole(tag: &Tag, name: &str, to: &mut u32) {
    if let Some(value) = tag.get(name).and_then(|text| text.trim().parse().ok()) {
        *to = value;
    }
}

fn cell(tag: &Tag) -> [i32; 3] {
    ["x", "y", "z"].map(|name| tag.get(name).and_then(|text| text.trim().parse().ok()).unwrap_or(0))
}

impl Attributes {
    /// Takes what a tag of a definition file has of these: to be called
    /// for every tag, with the names of the elements the tag is inside.
    /// What is no number is as if left out; no definition is refused for
    /// these.
    pub fn read(&mut self, path: &[&str], tag: &Tag) {
        match (path, tag.name) {
            ([], "definition") => {
                self.blade_mesh = tag.get("mesh_1_name").is_some_and(|name| !name.trim().is_empty());
                whole(tag, "rocket_type", &mut self.rocket_type);
                whole(tag, "door_side_dist", &mut self.door_side_dist);
                whole(tag, "door_up_dist", &mut self.door_up_dist);
                whole(tag, "jet_engine_component_type", &mut self.jet_engine_component_type);
                whole(tag, "gyro_type", &mut self.gyro_type);
                if let Some(value) = tag.get("jet_engine_efficiency").and_then(|text| text.trim().parse::<f32>().ok()).filter(|v| v.is_finite()) {
                    self.jet_engine_efficiency = value;
                }
            }
            (["definition", "voxels"], "voxel") => self.voxel_count += 1,
            (["definition", list], "j") => {
                if let Some(faces) = self.faces(list) {
                    faces.push(JetFace { position: [0; 3], normal: [0; 3] });
                }
            }
            (["definition", list, "j"], "pos") => {
                if let Some(face) = self.faces(list).and_then(|faces| faces.last_mut()) {
                    face.position = cell(tag);
                }
            }
            (["definition", list, "j"], "normal") => {
                if let Some(face) = self.faces(list).and_then(|faces| faces.last_mut()) {
                    face.normal = cell(tag);
                }
            }
            _ => {}
        }
    }

    /// The list that the element `list` of a definition is, if it is one
    /// of the two.
    fn faces(&mut self, list: &str) -> Option<&mut Vec<JetFace>> {
        match list {
            "jet_engine_connections_prev" => Some(&mut self.jet_engine_connections_prev),
            "jet_engine_connections_next" => Some(&mut self.jet_engine_connections_next),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::definition::ComponentDefinition;
    use crate::drive::attributes::{CLASS_FORCE_EMITTER, CLASS_RUDDER, FLAG_PITCH_INPUT, FLAG_WATER_PROPELLER};

    use super::*;

    #[test]
    fn a_definition_gives_what_its_part_flies_with() {
        let text = "<definition name=\"Compressor\" type=\"34\" mass=\"20\" mesh_1_name=\"\" jet_engine_component_type=\"1\" door_side_dist=\"junk\">\n\
            \t<voxels><voxel flags=\"1\"><position/></voxel><voxel flags=\"0\"><position y=\"1\"/></voxel></voxels>\n\
            \t<jet_engine_connections_prev><j><pos x=\"0\" y=\"-2\" z=\"0\"/><normal x=\"0\" y=\"-1\" z=\"0\"/></j></jet_engine_connections_prev>\n\
            \t<jet_engine_connections_next><j><pos y=\"2\"/><normal y=\"1\"/></j><j><pos x=\"1\"/><normal x=\"1\"/></j></jet_engine_connections_next>\n\
            \t<other><j><pos x=\"9\"/></j></other>\n</definition>";
        let d = ComponentDefinition::parse(text).unwrap();
        let a = &d.flight;
        assert_eq!((d.class, a.jet_engine_component_type, a.voxel_count, a.blade_mesh), (CLASS_JET, JET_COMPRESSOR, 2, false));
        assert_eq!(a.jet_engine_connections_prev, [JetFace { position: [0, -2, 0], normal: [0, -1, 0] }]);
        assert_eq!(
            a.jet_engine_connections_next,
            [JetFace { position: [0, 2, 0], normal: [0, 1, 0] }, JetFace { position: [1, 0, 0], normal: [1, 0, 0] }]
        );
        // What is left out, or no number, is the reader's own.
        assert_eq!((a.rocket_type, a.door_side_dist, a.door_up_dist, a.jet_engine_efficiency, a.gyro_type), (ROCKET_BODY, 1, 1, 1.0, 0));
        assert_eq!(ComponentDefinition::default().flight, Attributes::default());
        let rotor = ComponentDefinition::parse("<definition type=\"2\" mesh_1_name=\"meshes/blade.mesh\" rocket_type=\"0\" door_side_dist=\"3\"/>").unwrap();
        assert!(rotor.flight.blade_mesh && rotor.flight.rocket_type == ROCKET_NOZZLE && rotor.flight.door_side_dist == 3);
    }

    /// Against the game's own files (`SW_GAME_ROM`, the `rom` folder of
    /// v1.15.26): the values `flight.md` quotes from them. Without the
    /// variable nothing is checked.
    #[test]
    fn the_games_definitions_say_what_the_note_quotes() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut catalog = crate::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut get = |name: &str| catalog.get(name).unwrap_or_else(|e| panic!("{e}"));
        // Wings and control surfaces (3.4).
        for (name, kind, area, mass, hinge, side, most) in [
            ("wing_small", RUDDER_WING, 8.0, 8.0, [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], 0.785398),
            ("wing_large", RUDDER_WING, 40.0, 20.0, [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], 0.785398),
            ("wing_xxl", RUDDER_WING, 120.0, 50.0, [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], 0.785398),
            ("control_surface_small", RUDDER_PLATE, 10.0, 10.0, [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], 0.785398),
            ("control_surface_large", RUDDER_PLATE, 70.0, 25.0, [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], 0.785398),
            ("rudder_surface", RUDDER_PLATE, 3.2, 5.0, [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], 0.785398),
            ("control_fin_small", RUDDER_PLATE, 2.0, 2.0, [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], 0.25),
        ] {
            let d = get(name);
            let a = d.drive;
            assert_eq!((d.class, a.rudder_type, a.rudder_surface_area, d.mass), (CLASS_RUDDER, kind, area, mass), "{name}");
            assert_eq!((a.dynamic_rotation_axes, a.dynamic_side_axis), (hinge, side), "{name}");
            assert!((a.dynamic_max_rotation - most).abs() < 1e-6 && (a.dynamic_min_rotation + most).abs() < 1e-6, "{name}: {a:?}");
        }
        // Rotors, propellers and fans (4.6).
        for (name, flags, force, speed, length, blades, efficiency, pitch, mesh) in [
            ("aircraft_propeller", 0x5, 70000.0, 3.0, 1.25, 0.02, 1.0, 1.0, true),
            ("tail_rotor", 0x5, 4000.0, 1.0, 1.0, 0.01, 1.0, 0.0, true),
            ("large_rotor", 0x2000_0001, 40000.0, 1.0, 4.0, 0.01, 1.25, 1.0, true),
            ("rotor_coaxial_small", 0x4000_0001, 50000.0, 1.0, 4.0, 0.01, 1.25, 1.0, true),
            ("fan_small", 0x8_0000, 2000.0, 1.0, 1.5, 0.01, 1.0, 1.0, false),
            ("propeller", 0x8_0003, 20000.0, 1.0, 0.25, 0.075, 1.0, 1.0, false),
        ] {
            let d = get(name);
            let a = d.drive;
            assert_eq!((d.class, d.flags, a.force_emitter_max_force, d.flight.blade_mesh), (CLASS_FORCE_EMITTER, flags, force, mesh), "{name}");
            assert_eq!((a.force_emitter_rotation_speed, a.force_emitter_blade_physics_length, a.force_emitter_blade_efficiency), (speed, length, blades), "{name}");
            assert_eq!((a.force_emitter_efficiency, a.force_emitter_default_pitch), (efficiency, pitch), "{name}");
            let water = d.flags & FLAG_WATER_PROPELLER != 0;
            assert_eq!(a.force_dir, if water { [0.0, -1.0, 0.0] } else { [0.0, 1.0, 0.0] }, "{name}");
            assert_eq!(d.flags & FLAG_REACTION_COUPLE != 0, name.starts_with("rotor_coaxial"), "{name}");
            assert_eq!(d.flags & FLAG_PITCH_INPUT != 0, flags == 0x5, "{name}");
        }
        // Jets (5.1).
        for (name, kind, prev, next) in [
            ("jet_engine_intake_small", JET_INTAKE, 0, 1),
            ("jet_engine_compressor", JET_COMPRESSOR, 1, 1),
            ("jet_engine_combustion_chamber", JET_CHAMBER, 1, 1),
            ("jet_engine_turbine_small", JET_TURBINE, 1, 1),
            ("jet_engine_exhaust_basic", JET_EXHAUST, 1, 0),
            ("jet_engine_duct_straight", JET_DUCT, 0, 2),
        ] {
            let d = get(name);
            let a = &d.flight;
            assert_eq!((d.class, a.jet_engine_component_type), (CLASS_JET, kind), "{name}");
            let (before, after) = (a.jet_engine_connections_prev.len(), a.jet_engine_connections_next.len());
            // A duct has as many faces as it has ends, all in one list.
            assert!(before == prev && if kind == JET_DUCT { after >= next } else { after == next }, "{name}: {before} {after}");
        }
        let compressor = get("jet_engine_compressor");
        assert_eq!(compressor.flight.jet_engine_connections_prev, [JetFace { position: [0, -2, 0], normal: [0, -1, 0] }]);
        assert_eq!(compressor.flight.jet_engine_connections_next, [JetFace { position: [0, 2, 0], normal: [0, 1, 0] }]);
        let exhaust = get("jet_engine_exhaust_rotating");
        assert!(exhaust.flags & FLAG_ROTATING_EXHAUST != 0 && exhaust.flight.jet_engine_efficiency == 1.0);
        assert_eq!(get("jet_engine_turbine_medium").drive.electric_magnitude, 0.025);
        assert!(get("jet_engine_intake_large").drive.force_emitter_blade_physics_length > 0.75);
        assert!(get("jet_engine_intake_small").drive.force_emitter_blade_physics_length <= 0.75);
        // Rockets (6.5).
        for (name, kind, side, up, voxels, mass, area) in [
            ("solid_rocket_nozzle_small", ROCKET_NOZZLE, 1, 1, 1, 5.0, 1.0),
            ("solid_rocket_nozzle_medium", ROCKET_NOZZLE, 3, 3, 36, 20.0, 1.0),
            ("solid_rocket_small", ROCKET_BODY, 1, 1, 1, 5.0, 1.0),
            ("solid_rocket_small_fins", ROCKET_BODY, 1, 1, 1, 5.0, 20.0),
            ("solid_rocket_medium", ROCKET_BODY, 3, 3, 27, 20.0, 1.0),
            ("liquid_rocket", ROCKET_LIQUID, 5, 3, 225, 60.0, 1.0),
        ] {
            let d = get(name);
            let a = &d.flight;
            assert_eq!((d.class, a.rocket_type, a.door_side_dist, a.door_up_dist, a.voxel_count, d.mass), (CLASS_ROCKET, kind, side, up, voxels, mass), "{name}");
            if kind != ROCKET_LIQUID {
                assert_eq!((d.drive.force_dir, d.drive.rudder_surface_area), ([0.0, 1.0, 0.0], area), "{name}");
            }
        }
        // The gyro and the reaction wheels (7).
        assert_eq!((get("gyro").class, get("gyro").flight.gyro_type), (CLASS_GYRO, 0));
        let wheel = get("gyroscopic_stabilizer");
        assert_eq!((wheel.class, wheel.drive.force_emitter_max_force), (CLASS_REACTION_WHEEL, 100.0));
        assert_eq!(get("parachute").class, CLASS_PARACHUTE);
    }
}
