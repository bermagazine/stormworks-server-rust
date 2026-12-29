//! Component definitions: what the game knows about each kind of part a
//! vehicle is built from.
//!
//! The game keeps one file per kind in `rom/data/definitions/<name>.xml`
//! (759 of them in v1.15.26) and a vehicle names the kinds its components
//! are of. What matters here is what the physics of the original takes from
//! a definition (`reference/notes/physics_overview.md`, section 2): the
//! mass, and the cells of the vehicle's grid - voxels, a quarter of a metre
//! each way - that a component of the kind takes up.

use crate::brought::{Shelf, View};
use crate::hash::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::xml;

/// Edge of a voxel in metres.
pub const VOXEL: f32 = 0.25;

/// The class of the microprocessor, whose size is its component's own
/// (`type` of the definition; the classes are listed in
/// `reference/notes/vehicle_spawn.md`, 7.3).
pub const CLASS_MICROPROCESSOR: u32 = 37;

/// A voxel's shape as the definition has it, unturned.
pub const IDENTITY_ROTATION: [i32; 9] = [1, 0, 0, 0, 1, 0, 0, 0, 1];

/// One cell a component takes up, in the component's own grid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Voxel {
    pub position: [i32; 3],
    /// Bit 0: solid. Only solid voxels collide and have weight; the others
    /// keep the space free for a part that moves.
    pub flags: u32,
    /// 0 is a cube, 1 a wedge, 2 a pyramid, 3 an inverse pyramid, the rest
    /// pieces of the longer slopes.
    pub shape: u32,
}

impl Voxel {
    pub fn is_solid(&self) -> bool {
        self.flags & 1 != 0
    }
}

/// A place on a component where a link of the logic ends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogicNode {
    /// Gives a value (`mode="0"`) or takes one.
    pub is_output: bool,
    /// What it carries: 0 on/off, 1 a number, 3 fluid, 4 electricity,
    /// 5 composite, 6 video, 7 audio, 8 rope.
    pub kind: u32,
    /// In the component's own grid.
    pub position: [i32; 3],
}

/// One face of a component, as far as the networks of a vehicle need it:
/// where torque or fluid can pass into a neighbour
/// (`reference/notes/vehicle_state_layout.md`, 2.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Surface {
    /// The cell it is a face of, in the component's own grid.
    pub position: [i32; 3],
    /// Which way it faces: 0 +x, 1 -x, 2 +y, 3 -y, 4 +z, 5 -z.
    pub orientation: u32,
    /// Quarter turns about the way it faces, which say where the corner
    /// of a half square is and which way a slope falls.
    pub rotation: u32,
    /// 3 is the round face of a pipe. Of the faces that keep water out
    /// 1 is a square, 2 half a square, 6 a slope through the middle of
    /// the cell, 7 and 8 one through three of its corners
    /// (`reference/notes/vehicle_state_layout.md`, 9.2).
    pub shape: u32,
    /// What passes: 1 torque, 2 fluid.
    pub trans_type: u32,
}

impl Surface {
    /// The six squares around a whole cell at `position`: the
    /// `<buoyancy_surfaces>` of a plain block, which the hull is made of
    /// (`crate::state::displacing`).
    pub fn squares(position: [i32; 3]) -> Vec<Surface> {
        (0..6).map(|orientation| Surface { position, orientation, rotation: 0, shape: 1, trans_type: 0 }).collect()
    }
}

/// A place where a part of an engine joins the next one.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Coupling {
    pub position: [i32; 3],
    pub orientation: u32,
    pub alignment: u32,
    /// What fits what: `crankshaft`, `manifold`, `belt`, ...
    pub kind: String,
    /// `coupling_name` (`a`, `b`, `in`, `out`, `b1`, `b2`, `flex`, `x+`, ...): what
    /// a part looks its couplings up by (`sub_14031B880`), and what the train's
    /// coupling walk (`sub_1403C5770`) asks to be the same on both sides.
    pub name: String,
    /// 0 fits both others, 1 and 2 fit each other.
    pub gender: u32,
    pub alignment_required: bool,
    pub allow_bipolar_alignment: bool,
}

/// Where a door closes its opening: faces of the cells from `base`, as
/// many as `side_dist` + 1 along `side` and `up_dist` + 1 along `up`,
/// each looking along `normal` (`reference/notes/vehicle_state_layout.md`,
/// 9.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Door {
    pub normal: [i32; 3],
    pub side: [i32; 3],
    pub up: [i32; 3],
    pub base: [i32; 3],
    pub side_dist: u32,
    pub up_dist: u32,
}

/// The classes whose components carry a wheel: `wheel` and
/// `wheel_advanced`.
pub const WHEEL_CLASSES: [u32; 2] = [4, 41];

/// The wheel of a wheel component. It turns about the definition's y
/// axis: the voxels kept free for it lie in a plane across that.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wheel {
    /// In metres.
    pub radius: f32,
    pub width: f32,
    /// Where it is held, in metres from the definition's origin
    /// (`constraint_pos_parent`).
    pub centre: [f32; 3],
}

/// What a definition file says, as far as it is used.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ComponentDefinition {
    /// The `name` attribute: the English text of the definition's
    /// localization key `def_<file>_name` (`sub_14013EFF0`), which a
    /// component without a custom name is called by (`sub_140231470`).
    pub name: String,
    /// For a wheel component, its wheel.
    pub wheel: Option<Wheel>,
    /// Which class of the game runs components of this kind (`type`).
    pub class: u32,
    /// In kilograms.
    pub mass: f32,
    /// `value` (`def+644`, an XML u32, 0 when not there): the price of one,
    /// which a player's spawn costs per component (`sub_1405FE700`).
    pub value: u32,
    pub flags: u64,
    pub voxels: Vec<Voxel>,
    /// In the file's order, which is the order a class's slots take them
    /// in.
    pub nodes: Vec<LogicNode>,
    /// For a button: 0 push, 1 toggle, 2 key, 3 lock, 4 lever, 5 and 6
    /// keypads.
    pub button_type: u32,
    /// For an indicator: 0 dial, 1 lamp, and the other displays and
    /// sounders.
    pub indicator_type: u32,
    /// Which way each of [`ComponentDefinition::nodes`] faces, as a
    /// [`Surface::orientation`]; one for each node.
    pub node_orientations: Vec<u32>,
    /// Each node's `label`, one for each of [`ComponentDefinition::nodes`]:
    /// the rope manager tells a pulley's "Rope 2" by it (`sub_1404306D0`).
    pub node_labels: Vec<String>,
    /// `rope_hook_offset` (`def+11396`): where a rope hangs from a hook,
    /// from its rope node's cell, in the component's own directions.
    pub rope_hook_offset: [f32; 3],
    /// A seat's `seat_offset`, `seat_front`, `seat_up` and `seat_render`
    /// (def+2000, +2012, +2024, +2048): where its occupant sits and which
    /// way it faces (`sub_14044FCB0`), and where its body is drawn from
    /// the occupant's capsule (`sub_1403E3910`).
    pub seat_offset: [f32; 3],
    /// A seat's `seat_pose` (`def+1992`): 4 is the harness, which hangs
    /// from a 10 kg body of its own (`sub_140259980`, `comp+5640`).
    pub seat_pose: u32,
    pub seat_front: [f32; 3],
    pub seat_up: [f32; 3],
    pub seat_render: [f32; 3],
    /// `seat_camera` (def+2036, +2084 of v1.15.33): where a sitter's head
    /// is from the capsule's; `seat_health_per_sec` (+2044 of v1.15.33):
    /// how fast it heals who lies in it.
    pub seat_camera: [f32; 3],
    pub seat_health_per_sec: f32,
    pub surfaces: Vec<Surface>,
    /// How many faces the definition has that keep water out.
    pub buoyancy_surfaces: u32,
    pub couplings: Vec<Coupling>,
    /// `logic_gate_type`, `logic_gate_subtype`, `water_component_type`,
    /// `engine_module_type`: what kind of its class a part is.
    pub logic_gate_type: u32,
    pub logic_gate_subtype: u32,
    pub water_component_type: u32,
    pub engine_module_type: u32,
    /// For an instrument panel (class 38): 2 for one with four
    /// instruments, which have settings and state of their own.
    pub composite_type: u32,
    /// For a holder of equipment: what it holds when it is new.
    pub inventory_default_item: i32,
    /// What the parts that drive a vehicle go by: motors, wheels,
    /// propellers, rudders, gearboxes.
    pub drive: crate::drive::attributes::Attributes,
    /// The faces that keep water out, of which
    /// [`ComponentDefinition::buoyancy_surfaces`] is the number;
    /// `trans_type` is not theirs and 0.
    pub buoyancy: Vec<Surface>,
    /// For the half of a joint that carries the other: the cell its
    /// other half is in, in the component's own grid.
    pub voxel_location_child: [i32; 3],
    /// Definition-local voxel offset for a dynamic body's sampling point
    /// (def+3604, `dynamic_body_position`).
    pub dynamic_body_position: [i32; 3],
    /// The box `bb_physics_min` .. `bb_physics_max`, in metres in the
    /// definition's grid (`def+284`, `+296`): part of the body's shape for
    /// a kind with flag 0x400 ([`crate::mass::ExtraBox`]).
    pub bb_physics: [[f32; 3]; 2],
    /// For a door, its opening.
    pub door: Door,
    /// `voxel_min` and `voxel_max` (def+192, def+204; 0 when left out):
    /// the bounds a coal hopper's intake box is made from
    /// (`sub_14031F410` case 5).
    pub voxel_min: [i32; 3],
    pub voxel_max: [i32; 3],
    /// For a part of a door built from pieces: 1 and 3 are the corners
    /// of frame and panel.
    pub custom_door_type: u32,
    /// For a part of a solid rocket: 0 the nozzle, 1 a body of fuel.
    pub rocket_type: u32,
    /// For a part of a steam engine (class 53, def+11412): 3 a piston,
    /// 4 to 9 and 13 to 15 the parts that hold coal.
    pub steam_component_type: u32,
    /// For a part of a reactor (class 54, def+11416): 0 the fuel
    /// assembly, 1 the fuel rod, 2 the control rod.
    pub nuclear_component_type: u32,
    /// For a metadata block (class 46, def+11448): 0 the keep-active
    /// block (`no_sleep`), 1 the map icon. A vehicle with a class-46
    /// component of type 0 is never let go by the vehicle streamer
    /// (`sub_1403D3B80`: `L+670 = 1`, `vehicle_spawn.md` 3.4).
    pub metadata_component_type: u32,
    /// For a part of a gun (class 44): `weapon_type` (def+10504; 3 a part
    /// of the ammunition belt), `weapon_class` (def+10508), and
    /// `weapon_belt_type` (def+10512; 4 the flexible belt),
    /// `damage_weapons.md` 4.1.
    pub weapon_type: u32,
    pub weapon_class: u32,
    pub weapon_belt_type: u32,
    /// `weapon_ammo_capacity` (def+10516), `weapon_ammo_feed` (def+11320),
    /// `weapon_barrel_length_voxels` (def+11324, 8 when left out),
    /// `weapon_cart_position` / `weapon_cart_velocity` (def+11352 /
    /// +11364): where a casing leaves the breech and how fast.
    pub weapon_ammo_capacity: u32,
    pub weapon_ammo_feed: bool,
    pub weapon_barrel_length_voxels: u32,
    pub weapon_cart_position: [f32; 3],
    pub weapon_cart_velocity: [f32; 3],
    /// For a radar (`logic_gate_type` 50): how far it sees, in metres
    /// (`radar_range`, def+11388).
    pub radar_range: f32,
    /// For a tool (class 58): 0 acts once a second, 1 every tick
    /// (`tool_type`, read by `sub_1407562D0`; `logic::misc`).
    pub tool_type: u32,
    /// How many fish a lobster pot holds (`max_item_capacity`, def+11452,
    /// 16 when not stated: the definition reader's `sub_1407096B0(..,
    /// "max_item_capacity", def+11452, 0x10)` and the constructor's 16).
    pub max_item_capacity: i32,
    /// For a part of an oil rig (class 59): `oil_component_type`
    /// (def+11428), by the stock files: 0 the grabber (stated by none), 1
    /// the drill connector, 2 the drill storage, 3 the drill driver, 4 the
    /// swivel, 5 the well head, 6 the grabber end.
    pub oil_component_type: u32,
    /// `phys_collision_dampen` (def+308): what a contact's amount loses at
    /// a voxel of this component before it damages (`sub_1403AF550`,
    /// `crate::damage`); 2000 for wheels, tyres, friction and weight
    /// blocks in the stock files.
    pub collision_dampen: f32,
    /// `wheel_radius` (def+2148) of any class: a ski's (class 40) ghost
    /// radius and contact depth (`sub_140333870`, `sub_1403343E0`).
    pub wheel_radius: f32,
    /// For each of [`ComponentDefinition::voxels`], in their order, the
    /// sides its cell is open to as a pipe that joins the air on both of
    /// its ends (`buoy_pipes`): bit 0 -x, 1 -y, 2 -z, 3 +x, 4 +y, 5 +z.
    pub buoy_pipes: Vec<u32>,
    /// For each of [`ComponentDefinition::voxels`], in their order, how its
    /// [`Voxel::shape`] is turned (`physics_shape_rotation`, the attributes
    /// `00` to `22` in that order): three columns, the images of x, y and z,
    /// as a component's rotation. What a voxel leaves out is the identity's.
    pub shape_rotations: Vec<[i32; 9]>,
    /// What the parts that fly go by beyond that: rotors, jets, rockets.
    pub flight: crate::flight::attributes::Attributes,
    /// For the base of a linear track: the definition of the pieces of
    /// track that lengthen it (`reference/notes/joints.md`, 2.2).
    pub extender_name: String,
    /// What radios, advanced radars and monitors go by
    /// ([`crate::logic::signal`]).
    pub signal: crate::logic::signal::Attributes,
    /// For a connector (class 17): its kind, point and directions.
    pub connector: crate::logic::connector::Attributes,
    /// For a door, its leaf; for a winch, its cable ([`crate::door`]).
    pub moving: crate::door::Attributes,
    /// For a part with a script (class 66): the name of the script's file,
    /// the script, when its pack brings it, and how many sounds the part
    /// has ([`crate::logic::lua_part`]).
    pub lua_filename: String,
    pub script: Option<Arc<[u8]>>,
    pub sounds: u32,
    /// The pack of the mod it came in ([`crate::mods`]).
    pub pack: Option<Arc<crate::mods::Pack>>,
}

impl ComponentDefinition {
    /// Reads a definition file.
    pub fn parse(text: &str) -> Result<ComponentDefinition, String> {
        let mut found = None;
        let mut voxels: Vec<Voxel> = Vec::new();
        let mut nodes: Vec<LogicNode> = Vec::new();
        let mut types = (0u32, 0u32);
        let mut wheel: Option<Wheel> = None;
        let mut more = ComponentDefinition::default();
        more.door = Door { normal: [0, 0, 1], side: [1, 0, 0], up: [0, 1, 0], base: [0; 3], side_dist: 1, up_dist: 1 };
        // What only some classes have is taken as 0 when it is not a
        // number.
        fn or_zero<T: std::str::FromStr + Default>(tag: &xml::Tag, name: &str) -> T {
            tag.get(name).and_then(|text| text.trim().parse().ok()).unwrap_or_default()
        }
        fn or_given(tag: &xml::Tag, given: [i32; 3]) -> Result<[i32; 3], String> {
            Ok([tag.number("x", given[0])?, tag.number("y", given[1])?, tag.number("z", given[2])?])
        }
        xml::walk(text, |path, tag| {
            more.drive.read(path, tag);
            more.flight.read(path, tag);
            more.signal.read(path, tag);
            more.connector.read(path, tag);
            more.moving.read(path, tag);
            match (path, tag.name) {
                ([], "definition") => {
                    found = Some((tag.number("type", 0u32)?, tag.number("mass", 0.0f32)?, tag.number("flags", 0u64)?));
                    types = (tag.number("button_type", 0)?, tag.number("indicator_type", 0)?);
                    more.name = tag.get("name").unwrap_or_default().to_owned();
                    more.value = or_zero(tag, "value");
                    more.logic_gate_type = or_zero(tag, "logic_gate_type");
                    more.logic_gate_subtype = or_zero(tag, "logic_gate_subtype");
                    more.water_component_type = or_zero(tag, "water_component_type");
                    more.engine_module_type = or_zero(tag, "engine_module_type");
                    more.composite_type = or_zero(tag, "composite_type");
                    more.inventory_default_item = or_zero(tag, "inventory_default_item");
                    more.custom_door_type = or_zero(tag, "custom_door_type");
                    more.rocket_type = or_zero(tag, "rocket_type");
                    more.steam_component_type = or_zero(tag, "steam_component_type");
                    more.seat_pose = or_zero(tag, "seat_pose");
                    more.seat_health_per_sec = or_zero(tag, "seat_health_per_sec");
                    more.nuclear_component_type = or_zero(tag, "nuclear_component_type");
                    more.metadata_component_type = or_zero(tag, "metadata_component_type");
                    more.weapon_type = or_zero(tag, "weapon_type");
                    more.weapon_class = or_zero(tag, "weapon_class");
                    more.weapon_belt_type = or_zero(tag, "weapon_belt_type");
                    more.weapon_ammo_capacity = or_zero(tag, "weapon_ammo_capacity");
                    more.weapon_ammo_feed = tag.get("weapon_ammo_feed") == Some("true");
                    more.weapon_barrel_length_voxels = tag.get("weapon_barrel_length_voxels").and_then(|t| t.trim().parse().ok()).unwrap_or(8);
                    more.radar_range = or_zero(tag, "radar_range");
                    more.tool_type = or_zero(tag, "tool_type");
                    more.max_item_capacity = tag.get("max_item_capacity").and_then(|t| t.trim().parse().ok()).unwrap_or(16);
                    more.oil_component_type = or_zero(tag, "oil_component_type");
                    more.collision_dampen = or_zero(tag, "phys_collision_dampen");
                    more.wheel_radius = or_zero(tag, "wheel_radius");
                    more.extender_name = tag.get("extender_name").unwrap_or("").to_owned();
                    more.lua_filename = tag.get("lua_filename").unwrap_or("").to_owned();
                    more.door.side_dist = tag.get("door_side_dist").and_then(|t| t.trim().parse().ok()).unwrap_or(1);
                    more.door.up_dist = tag.get("door_up_dist").and_then(|t| t.trim().parse().ok()).unwrap_or(1);
                    let radius: f32 = tag.number("wheel_radius", 0.0)?;
                    if WHEEL_CLASSES.contains(&tag.number("type", 0u32)?) && radius.is_finite() && radius > 0.0 {
                        // The older wheels state no width; they are about
                        // half as wide as they are high.
                        let width: f32 = tag.number("wheel_width", radius)?;
                        wheel = Some(Wheel { radius, width: if width.is_finite() && width > 0.0 { width } else { radius }, centre: [0.0; 3] });
                    }
                }
                (["definition"], "constraint_pos_parent") => {
                    if let Some(wheel) = &mut wheel {
                        let centre: [f32; 3] = tag.xyz()?;
                        if centre.iter().all(|v| v.is_finite()) {
                            wheel.centre = centre;
                        }
                    }
                }
                (["definition", "logic_nodes"], "logic_node") => {
                    more.node_orientations.push(or_zero(tag, "orientation"));
                    more.node_labels.push(tag.get("label").unwrap_or("").to_owned());
                    nodes.push(LogicNode { is_output: tag.number("mode", 0u32)? == 0, kind: tag.number("type", 0)?, position: [0; 3] })
                }
                (["definition", "surfaces"], "surface") => more.surfaces.push(Surface {
                    position: [0; 3],
                    orientation: or_zero(tag, "orientation"),
                    rotation: or_zero(tag, "rotation"),
                    shape: or_zero(tag, "shape"),
                    trans_type: or_zero(tag, "trans_type"),
                }),
                (["definition", "surfaces", "surface"], "position") => {
                    more.surfaces.last_mut().expect("inside a surface").position = tag.xyz()?;
                }
                (["definition", "buoyancy_surfaces"], "surface") => {
                    more.buoyancy_surfaces += 1;
                    more.buoyancy.push(Surface {
                        position: [0; 3],
                        orientation: or_zero(tag, "orientation"),
                        rotation: or_zero(tag, "rotation"),
                        shape: or_zero(tag, "shape"),
                        trans_type: 0,
                    });
                }
                (["definition", "buoyancy_surfaces", "surface"], "position") => {
                    more.buoyancy.last_mut().expect("inside a surface").position = tag.xyz()?;
                }
                (["definition", "sfx_datas"], "sfx_data") => more.sounds += 1,
                (["definition"], "voxel_location_child") => more.voxel_location_child = tag.xyz()?,
                (["definition"], "rope_hook_offset") => more.rope_hook_offset = tag.xyz()?,
                (["definition"], "seat_offset") => more.seat_offset = tag.xyz()?,
                (["definition"], "seat_front") => more.seat_front = tag.xyz()?,
                (["definition"], "seat_up") => more.seat_up = tag.xyz()?,
                (["definition"], "seat_render") => more.seat_render = tag.xyz()?,
                (["definition"], "seat_camera") => more.seat_camera = tag.xyz()?,
                (["definition"], "dynamic_body_position") => more.dynamic_body_position = or_given(tag, more.dynamic_body_position)?,
                (["definition"], "bb_physics_min") => more.bb_physics[0] = tag.xyz()?,
                (["definition"], "bb_physics_max") => more.bb_physics[1] = tag.xyz()?,
                // A number left out of one of these is the one of what
                // holds when the whole element is left out
                // (`sub_1400E3340`).
                (["definition"], "weapon_cart_position") => more.weapon_cart_position = tag.xyz()?,
                (["definition"], "weapon_cart_velocity") => more.weapon_cart_velocity = tag.xyz()?,
                (["definition"], "door_normal") => more.door.normal = or_given(tag, more.door.normal)?,
                (["definition"], "door_side") => more.door.side = or_given(tag, more.door.side)?,
                (["definition"], "door_up") => more.door.up = or_given(tag, more.door.up)?,
                (["definition"], "door_base_pos") => more.door.base = or_given(tag, more.door.base)?,
                (["definition"], "voxel_min") => more.voxel_min = or_given(tag, [0; 3])?,
                (["definition"], "voxel_max") => more.voxel_max = or_given(tag, [0; 3])?,
                (["definition", "couplings"], "coupling") => more.couplings.push(Coupling {
                    position: [0; 3],
                    orientation: or_zero(tag, "orientation"),
                    alignment: or_zero(tag, "alignment"),
                    kind: tag.get("coupling_type").unwrap_or("").to_owned(),
                    name: tag.get("coupling_name").unwrap_or("").to_owned(),
                    gender: or_zero(tag, "coupling_gender"),
                    alignment_required: tag.get("alignment_required") == Some("true"),
                    allow_bipolar_alignment: tag.get("allow_bipolar_alignment") == Some("true"),
                }),
                (["definition", "couplings", "coupling"], "position") => {
                    more.couplings.last_mut().expect("inside a coupling").position = tag.xyz()?;
                }
                (["definition", "logic_nodes", "logic_node"], "position") => {
                    nodes.last_mut().expect("inside a node").position = tag.xyz()?;
                }
                ([], other) => return Err(format!("the root element is <{other}>, not <definition>")),
                (["definition", "voxels"], "voxel") => {
                    more.buoy_pipes.push(or_zero(tag, "buoy_pipes"));
                    more.shape_rotations.push(IDENTITY_ROTATION);
                    voxels.push(Voxel { position: [0; 3], flags: tag.number("flags", 0)?, shape: tag.number("physics_shape", 0)? })
                }
                (["definition", "voxels", "voxel"], "position") => {
                    voxels.last_mut().expect("inside a voxel").position = tag.xyz()?;
                }
                (["definition", "voxels", "voxel"], "physics_shape_rotation") => {
                    let rotation = more.shape_rotations.last_mut().expect("inside a voxel");
                    for (i, name) in ["00", "01", "02", "10", "11", "12", "20", "21", "22"].iter().enumerate() {
                        rotation[i] = tag.number(name, IDENTITY_ROTATION[i])?;
                    }
                }
                _ => {}
            }
            Ok(())
        })?;
        let (class, mass, flags) = found.ok_or("the document has no <definition>")?;
        if !mass.is_finite() || mass < 0.0 {
            return Err(format!("the definition has a mass of {mass}"));
        }
        Ok(ComponentDefinition { wheel, class, mass, flags, voxels, nodes, button_type: types.0, indicator_type: types.1, ..more })
    }

    /// How much there is of it: its cells, faces, places for links and the
    /// faces of its door. Reading a vehicle costs so much for each
    /// component of the kind.
    pub fn places(&self) -> usize {
        let door = (self.door.side_dist as usize + 1).saturating_mul(self.door.up_dist as usize + 1).saturating_mul(2);
        let jets = self.flight.jet_engine_connections_prev.len() + self.flight.jet_engine_connections_next.len();
        let lists = [self.voxels.len(), self.surfaces.len(), self.buoyancy.len(), self.nodes.len(), self.couplings.len(), jets, self.sounds as usize];
        lists.iter().fold(door, |sum, n| sum.saturating_add(*n))
    }

    /// Refuses what this server does not take from a player's pack: a part
    /// that lies outside the grid of a body (255 cells each way,
    /// `sub_14040EE30` of v1.15.33), or a size that is no number or more
    /// than half that grid is wide. The original takes any; a box of a
    /// kilometre would touch everybody on the map. Of the masses only those
    /// that no sum of a vehicle's parts and no push can be worked out with.
    pub(crate) fn check(&self) -> Result<(), String> {
        const CELLS: i32 = 255;
        const METRES: f32 = 64.0;
        const KILOGRAMS: f32 = 1e9;
        if self.mass > KILOGRAMS {
            return Err(format!("the definition weighs {} kg", self.mass));
        }
        let faces = self.surfaces.iter().chain(&self.buoyancy).map(|s| s.position);
        let jets = self.flight.jet_engine_connections_prev.iter().chain(&self.flight.jet_engine_connections_next).map(|j| j.position);
        let places = [self.voxel_location_child, self.dynamic_body_position, self.voxel_min, self.voxel_max, self.door.base, self.signal.voxel_min, self.signal.voxel_max];
        let cells = self.voxels.iter().map(|v| v.position).chain(faces).chain(self.nodes.iter().map(|n| n.position));
        let mut cells = cells.chain(self.couplings.iter().map(|c| c.position)).chain(jets).chain(places);
        if let Some(cell) = cells.find(|c| c.iter().any(|v| !(-CELLS..=CELLS).contains(v))) {
            return Err(format!("the definition has something in the cell {cell:?}"));
        }
        let distances = [self.door.side_dist, self.door.up_dist, self.flight.door_side_dist, self.flight.door_up_dist, self.weapon_barrel_length_voxels];
        if distances.iter().any(|d| *d > CELLS as u32) {
            return Err(format!("the definition's door or barrel is {} cells long", distances.iter().max().expect("some")));
        }
        let drive = &self.drive;
        let wheel = self.wheel.map_or([0.0; 5], |w| [w.radius, w.width, w.centre[0], w.centre[1], w.centre[2]]);
        let lengths = [self.wheel_radius, drive.wheel_radius, drive.wheel_suspension_height, drive.force_emitter_blade_physics_length, drive.force_emitter_blade_height];
        let points = [
            self.bb_physics[0], self.bb_physics[1], self.rope_hook_offset, self.seat_offset, self.seat_render, self.weapon_cart_position,
            drive.constraint_pos_parent, drive.constraint_pos_child, self.connector.magnet_offset,
        ];
        // Cells, not metres.
        let leaf = self.moving.size.map(|v| v * VOXEL);
        let mut sizes = wheel.iter().chain(&lengths).chain(points.iter().flatten()).chain(&leaf);
        match sizes.find(|v| !(v.abs() <= METRES)) {
            Some(size) => Err(format!("the definition has a size of {size} m")),
            None => Ok(()),
        }
    }

    /// The middle of the solid voxels in metres, in the component's own
    /// frame: where the original takes the component's mass to be
    /// (`sub_1402305F0`, the end of it). The origin when nothing is solid.
    pub fn centre(&self) -> [f32; 3] {
        centre(self.voxels.iter().filter(|v| v.is_solid()).map(|v| v.position))
    }
}

/// The mean of voxel positions in metres, summed in single precision as the
/// original does.
pub(crate) fn centre(positions: impl Iterator<Item = [i32; 3]>) -> [f32; 3] {
    let (mut sum, mut count) = ([0.0f32; 3], 0u32);
    for p in positions {
        for (s, v) in sum.iter_mut().zip(p) {
            *s += v as f32 * VOXEL;
        }
        count += 1;
    }
    match count {
        0 => [0.0; 3],
        n => sum.map(|s| s / n as f32),
    }
}

/// The definitions of a game installation, read as they are asked for. A
/// copy shares what was read so far and reads on by itself.
#[derive(Debug, Default, Clone)]
pub struct Catalog {
    dir: Option<PathBuf>,
    known: HashMap<String, Result<Arc<ComponentDefinition>, String>>,
    /// The hull generator's runs of the vehicle being read, which the
    /// copies made for its readers share ([`Catalog::share_hull_runs`]).
    hull_runs: Option<Arc<crate::state::HullRuns>>,
    /// What the scripts of the document being read took to load, which the
    /// copies share as well ([`Catalog::begin_document`]).
    loading: Option<Arc<sw_script::room::Loading>>,
    /// Whose the vehicles are that are read, 0 for nobody's.
    payer: u64,
    /// The parts players' vehicles brought, which all copies share, and
    /// those of them this one sees.
    brought: Arc<Shelf>,
    view: View,
}

/// How many names a catalog remembers to be nobody's: they come from
/// players.
const UNKNOWN_MOST: usize = 8192;

impl Catalog {
    /// The definitions in `dir`, the game's `rom/data/definitions`.
    pub fn new(dir: impl Into<PathBuf>) -> Catalog {
        Catalog { dir: Some(dir.into()), ..Catalog::default() }
    }

    /// From now on until [`Catalog::end_hull_runs`], the readers of a
    /// vehicle given this catalog or a copy of it made from now on share
    /// the hull generator's runs ([`crate::state::HullRuns`]): for one
    /// vehicle's reading only.
    pub fn share_hull_runs(&mut self) {
        self.hull_runs = Some(Arc::default());
    }

    /// The vehicle is read: its runs are let go.
    pub fn end_hull_runs(&mut self) {
        self.hull_runs = None;
    }

    /// The runs shared, when they are.
    pub fn hull_runs(&self) -> Option<Arc<crate::state::HullRuns>> {
        self.hull_runs.clone()
    }

    /// From now on until [`Catalog::end_document`] the scripts of all the
    /// vehicles read with this catalog, or a copy of it made from now on,
    /// share the time they may take to load: they are one document's.
    pub fn begin_document(&mut self) {
        self.loading = Some(Arc::default());
    }

    pub fn end_document(&mut self) {
        self.loading = None;
    }

    /// From now on the vehicles read with this catalog, or a copy of it made
    /// from now on, are that player's, 0 for nobody's: their scripts share
    /// the memory that one player's may hold ([`sw_script::room`]).
    pub fn read_for(&mut self, payer: u64) {
        self.payer = payer;
    }

    pub(crate) fn payer(&self) -> u64 {
        self.payer
    }

    /// The time shared, when it is, or one of its own.
    pub(crate) fn loading(&self) -> Arc<sw_script::room::Loading> {
        self.loading.clone().unwrap_or_default()
    }

    /// No directory: only what is put in with [`Catalog::insert`].
    pub fn empty() -> Catalog {
        Catalog::default()
    }

    pub fn dir(&self) -> Option<&Path> {
        self.dir.as_deref()
    }

    pub fn insert(&mut self, name: &str, definition: ComponentDefinition) {
        self.known.insert(name.to_owned(), Ok(Arc::new(definition)));
    }

    /// The part of a mod the server runs with (`sub_1403D3CE0`): before the
    /// game's own, so a mod may put another part in the place of one of
    /// those; of two mods the first keeps the name. Returns the name, and
    /// whether it was free. `told`: clients are given its pack with the
    /// vehicles that have it. `done`: what is still done to its definition.
    pub fn add_mod(&mut self, pack: &[u8], told: bool, done: impl FnOnce(ComponentDefinition) -> ComponentDefinition) -> Result<(String, bool), String> {
        let (pack, definition) = crate::mods::unpack(pack)?;
        let mut definition = done(definition);
        definition.pack = definition.pack.filter(|_| told);
        let free = !matches!(self.known.get(&pack.name), Some(Ok(_)));
        if free {
            self.insert(&pack.name, definition);
        }
        Ok((pack.name, free))
    }

    /// The parts that came with the vehicle of a client's request `order`
    /// (`sub_140653720`), read: those whose names nothing has yet, for
    /// [`Shelf::bring`]. One that cannot be read, or is out of all measure
    /// (`ComponentDefinition::check`), is passed over.
    pub fn unpack(&mut self, order: u64, packs: &[u8]) -> Vec<ComponentDefinition> {
        let packs: Vec<(String, &[u8])> = crate::mods::list(packs).into_iter().map(|data| (crate::mods::name(data), data)).collect();
        let names: Vec<String> = packs.iter().map(|(name, _)| name.clone()).collect();
        let missing = self.brought.missing(order, &names);
        let mut seen = crate::hash::HashSet::default();
        packs
            .into_iter()
            .zip(missing)
            .filter(|((name, _), missing)| *missing && self.own(name).is_err() && seen.insert(name.clone()))
            .filter_map(|((_, data), _)| Some(crate::mods::unpack(data).ok()?.1).filter(|definition| definition.check().is_ok()))
            .collect()
    }

    /// The parts players' vehicles brought, the same for every copy of this
    /// catalog.
    pub fn brought(&self) -> &Arc<Shelf> {
        &self.brought
    }

    /// From now on this copy sees the parts that the requests up to
    /// `order` brought.
    pub fn see(&mut self, order: u64) {
        self.view = self.brought.view(order);
    }

    /// The same, and what it sees already.
    pub fn see_also(&mut self, order: u64) {
        self.see(order.max(self.view.order()));
    }

    /// From now on this copy sees all that are there now.
    pub fn see_all(&mut self) {
        self.see(u64::MAX);
    }

    /// Sees none of them until it is told to ([`Catalog::see`]): what it
    /// sees stays in memory.
    pub fn look_away(&mut self) {
        self.view = View::default();
    }

    /// The definition of that name: the server's own, else one that a
    /// player's vehicle brought and this copy sees.
    pub fn get(&mut self, name: &str) -> Result<Arc<ComponentDefinition>, String> {
        if let Some(Ok(known)) = self.known.get(name) {
            return Ok(known.clone());
        }
        if let Some(brought) = self.view.get(name) {
            return Ok(brought.clone());
        }
        self.own(name)
    }

    /// The definition of that name that the game or a mod of the server's
    /// has. Names come out of vehicles, which come from players: one that is
    /// not a plain file name is not looked for, nor kept in mind.
    pub(crate) fn own(&mut self, name: &str) -> Result<Arc<ComponentDefinition>, String> {
        if let Some(known) = self.known.get(name) {
            return known.clone();
        }
        // The game's own are made of letters, digits, `_` and `-`.
        let plain = !name.is_empty()
            && name.len() <= 96
            && name.bytes().all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'));
        if !plain {
            return Err(format!("{name:?} is not the name of a component definition"));
        }
        let read = match &self.dir {
            None => Err(format!("there is no component definition {name:?}")),
            Some(dir) => {
                let path = dir.join(format!("{name}.xml"));
                match std::fs::read(&path) {
                    Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                        Err(format!("there is no component definition {name:?}"))
                    }
                    Err(e) => Err(format!("{}: {e}", path.display())),
                    // Texts in the files may be in any encoding; nothing
                    // read here is text.
                    Ok(bytes) => ComponentDefinition::parse(&String::from_utf8_lossy(&bytes))
                        .map(Arc::new)
                        .map_err(|e| format!("{}: {e}", path.display())),
                }
            }
        };
        if read.is_ok() || self.known.len() < UNKNOWN_MOST {
            self.known.insert(name.to_owned(), read.clone());
        }
        read
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// The vehicles of one document share the time their scripts may take
    /// to load, on whichever thread's copy of the catalog they are read.
    #[test]
    fn a_documents_vehicles_share_the_time_to_load() {
        let mut catalog = Catalog::empty();
        assert!(!Arc::ptr_eq(&catalog.loading(), &catalog.loading()));
        catalog.begin_document();
        let first = catalog.loading();
        assert!(Arc::ptr_eq(&first, &catalog.clone().loading()));
        catalog.end_document();
        assert!(!Arc::ptr_eq(&first, &catalog.loading()));
    }

    /// A definition as the game writes them, cut down to what is read.
    pub(crate) fn text(class: u32, mass: &str, voxels: &[([i32; 3], u32)]) -> String {
        let mut text = format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<definition name=\"Part\" category=\"0\" type=\"{class}\" \
             mass=\"{mass}\" value=\"2\" flags=\"56\" tags=\"basic\">\n\t<surfaces>\n\t\t<surface orientation=\"4\">\
             <position x=\"9\" y=\"9\" z=\"9\"/></surface>\n\t</surfaces>\n\t<voxels>\n"
        );
        for ([x, y, z], flags) in voxels {
            text += &format!(
                "\t\t<voxel flags=\"{flags}\" physics_shape=\"0\" buoy_pipes=\"0\">\n\t\t\t<position x=\"{x}\" y=\"{y}\" \
                 z=\"{z}\"/>\n\t\t\t<physics_shape_rotation 00=\"1\" 01=\"0\" 02=\"0\" 10=\"0\" 11=\"1\" 12=\"0\" 20=\"0\" \
                 21=\"0\" 22=\"1\"/>\n\t\t</voxel>\n"
            );
        }
        text + "\t</voxels>\n\t<voxel_min x=\"0\" y=\"0\" z=\"0\"/>\n</definition>\n"
    }

    pub(crate) fn definition(class: u32, mass: f32, voxels: &[([i32; 3], u32)]) -> ComponentDefinition {
        ComponentDefinition::parse(&text(class, &mass.to_string(), voxels)).unwrap()
    }

    #[test]
    fn a_definition_reads_its_career_price() {
        let d = ComponentDefinition::parse(r#"<definition type="0" mass="1" value="125"/>"#).unwrap();
        assert_eq!(d.value, 125);
    }

    #[test]
    fn a_definition_gives_its_class_mass_and_voxels() {
        // A wheel with its suspension: three solid voxels, and one kept
        // free for the wheel to move in.
        let d = ComponentDefinition::parse(&text(41, "15.000000", &[([0, 0, 0], 1), ([0, 1, -1], 1), ([0, 1, 0], 1), ([0, 2, 0], 2)]))
            .unwrap();
        assert_eq!((d.class, d.mass, d.flags, d.voxels.len()), (41, 15.0, 56, 4));
        assert_eq!(d.voxels[1], Voxel { position: [0, 1, -1], flags: 1, shape: 0 });
        assert!(d.voxels[2].is_solid() && !d.voxels[3].is_solid());
        // The surface's position is not a voxel's.
        assert!(d.voxels.iter().all(|v| v.position != [9, 9, 9]));
        // Its weight is in the middle of the solid ones.
        let [x, y, z] = d.centre();
        assert_eq!(x, 0.0);
        assert!((y - 2.0 / 3.0 * 0.25).abs() < 1e-6 && (z + 1.0 / 3.0 * 0.25).abs() < 1e-6, "{y} {z}");
        // Nothing solid: at the origin.
        assert_eq!(definition(9, 1.0, &[([3, 0, 0], 2)]).centre(), [0.0; 3]);
        // How each voxel's shape is turned: what is left out is the
        // identity's, as in the game's files.
        assert_eq!(d.shape_rotations, [IDENTITY_ROTATION; 4]);
        let turned = ComponentDefinition::parse(
            "<definition><voxels><voxel flags=\"1\" physics_shape=\"1\"><position/>\
             <physics_shape_rotation 00=\"0\" 01=\"-1\" 10=\"1\" 11=\"0\"/></voxel>\
             <voxel flags=\"1\"><position x=\"1\"/><physics_shape_rotation/></voxel><voxel/></voxels></definition>",
        )
        .unwrap();
        assert_eq!(turned.shape_rotations, [[0, -1, 0, 1, 0, 0, 0, 0, 1], IDENTITY_ROTATION, IDENTITY_ROTATION]);
        assert_eq!(turned.voxels[0].shape, 1);
    }

    #[test]
    fn a_definition_gives_what_its_hull_is_made_of() {
        // A wedge: a slope, half a square and a square; a voxel open as a
        // pipe along x; and a door that says only part of its opening.
        let d = ComponentDefinition::parse(
            "<definition type=\"13\" door_side_dist=\"2\"><buoyancy_surfaces>\
             <surface orientation=\"5\" rotation=\"0\" shape=\"6\"><position x=\"0\" y=\"0\" z=\"0\"/></surface>\
             <surface orientation=\"1\" rotation=\"3\" shape=\"2\"><position x=\"0\" y=\"1\" z=\"0\"/></surface>\
             <surface orientation=\"3\"/></buoyancy_surfaces>\
             <voxels><voxel flags=\"1\" buoy_pipes=\"9\"><position/></voxel><voxel flags=\"4\"><position y=\"1\"/></voxel></voxels>\
             <door_normal x=\"-1\"/><door_side x=\"0\" y=\"0\" z=\"1\"/><door_base_pos y=\"-3\"/></definition>",
        )
        .unwrap();
        let faces: Vec<_> = d.buoyancy.iter().map(|s| (s.position, s.orientation, s.rotation, s.shape)).collect();
        assert_eq!(faces, [([0, 0, 0], 5, 0, 6), ([0, 1, 0], 1, 3, 2), ([0, 0, 0], 3, 0, 0)]);
        assert_eq!((d.buoyancy_surfaces, d.voxels.len(), &d.buoy_pipes[..]), (3, 2, &[9, 0][..]));
        // What an opening leaves out is what a door has that says
        // nothing at all: it looks along z, a cell to each side.
        let door = Door { normal: [-1, 0, 1], side: [0, 0, 1], up: [0, 1, 0], base: [0, -3, 0], side_dist: 2, up_dist: 1 };
        assert_eq!(d.door, door);
        assert_eq!(definition(9, 1.0, &[([3, 0, 0], 2)]).door, Door { normal: [0, 0, 1], side: [1, 0, 0], up: [0, 1, 0], base: [0; 3], side_dist: 1, up_dist: 1 });
    }

    #[test]
    fn what_is_not_a_definition_is_refused_with_a_reason() {
        let refused = |text: &str| ComponentDefinition::parse(text).unwrap_err();
        assert_eq!(refused("<vehicle/>"), "the root element is <vehicle>, not <definition>");
        assert_eq!(refused(""), "the document has no <definition>");
        assert_eq!(refused("<definition mass='heavy'/>"), "<definition> has mass=\"heavy\", which is not a number");
        assert_eq!(refused("<definition mass='-1'/>"), "the definition has a mass of -1");
        assert_eq!(refused("<definition><voxels><voxel>"), "the document ends with <voxel> still open");
    }

    #[test]
    fn a_catalog_reads_definitions_by_plain_names() {
        let dir = std::env::temp_dir().join(format!("sw-definitions-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("01_block.xml"), text(0, "1.000000", &[([0, 0, 0], 1)])).unwrap();
        std::fs::write(dir.join("broken.xml"), "<definition>").unwrap();
        let mut catalog = Catalog::new(&dir);
        assert_eq!(catalog.get("01_block").unwrap().mass, 1.0);
        // Kept: the file is not needed a second time.
        std::fs::remove_file(dir.join("01_block.xml")).unwrap();
        assert_eq!(catalog.get("01_block").unwrap().voxels.len(), 1);
        assert_eq!(catalog.get("02_wedge").unwrap_err(), "there is no component definition \"02_wedge\"");
        assert!(catalog.get("broken").unwrap_err().ends_with("the document ends with <definition> still open"));
        for name in ["", "../01_block", "a/b", "c:\\x", "block.xml", " block"] {
            assert!(catalog.get(name).unwrap_err().ends_with("is not the name of a component definition"), "{name:?}");
        }
        std::fs::remove_dir_all(&dir).unwrap();
        // Without a directory there is what was put in.
        let mut catalog = Catalog::empty();
        catalog.insert("part", definition(9, 2.0, &[([0, 0, 0], 1)]));
        assert_eq!(catalog.get("part").unwrap().mass, 2.0);
        assert_eq!(catalog.get("other").unwrap_err(), "there is no component definition \"other\"");
    }
}
