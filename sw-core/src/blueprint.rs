//! What a vehicle is built from: its bodies and the components of each, as
//! a `<vehicle>` document states them.
//!
//! A vehicle file of the game and the definition the original sends for a
//! vehicle are the same kind of document (`reference/notes/vehicle_spawn.md`,
//! section 7). What places the components is read here, the links of the
//! logic, what buttons are set to and what microprocessors are made of;
//! the rest of what a component is set to - colours and display names - is for the
//! clients.

use crate::hash::HashMap;
use std::sync::Arc;

use crate::chip::plan::{ChipPlan, Reader};
use crate::xml;

/// The rotation of a component that states none. Not the identity: a
/// document leaves out what is the default, and the game's own vehicles
/// state `r="1,0,0,0,1,0,0,0,1"` in full while their wheels state nothing.
/// With this one the recorded tractor's centre of mass comes out where the
/// original had it, to the last digit recorded
/// (`reference/notes/vehicle_recording.md`).
pub const DEFAULT_ROTATION: [i32; 9] = [0, 0, 1, -1, 0, 0, 0, -1, 0];

/// A body's place within its vehicle when the document states none.
pub const IDENTITY: [f32; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// One component: a part of some kind, at a place in its body's grid.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ComponentPlan {
    /// Name of its definition (`d`; a plain block when left out).
    pub definition: Arc<str>,
    /// Its nonempty custom display name (`custom_name` on `<o>`), when set.
    /// The original component name getter uses this before localization
    /// (`sub_14023D4F0`, `sub_14023D580`).
    pub custom_name: Option<Arc<str>>,
    /// Which axes of the definition are mirrored (`t`): bit 0 for x, bit 1
    /// for y, bit 2 for z. The original keeps a mirrored copy of the
    /// definition for each combination in use (`sub_1402305F0`).
    pub mirror: u8,
    /// Where the definition's origin is in the body's grid (`vp`).
    pub position: [i32; 3],
    /// How the definition is turned (`r`): the three numbers that the
    /// definition's x axis becomes, then those for y, then those for z.
    pub rotation: [i32; 9],
    /// For a microprocessor: its width and length in voxels, which are its
    /// own and not its definition's.
    pub chip: Option<[u32; 2]>,
}

impl ComponentPlan {
    /// Where a voxel of the component's definition is in the body's grid.
    /// A document may state any numbers: they wrap, as the original's.
    pub fn place(&self, voxel: [i32; 3]) -> [i32; 3] {
        let v = self.mirrored(voxel);
        let m = &self.rotation;
        [0, 1, 2].map(|i| (0..3).fold(self.position[i], |sum, k| sum.wrapping_add(m[3 * k + i].wrapping_mul(v[k]))))
    }

    /// A direction of the component's definition in the body's grid.
    pub fn turn(&self, direction: [i32; 3]) -> [i32; 3] {
        let to = self.place(direction);
        [0, 1, 2].map(|i| to[i].wrapping_sub(self.position[i]))
    }

    /// Where a point of the component's definition, in metres from the
    /// definition's origin, is from the origin of the body's grid.
    pub fn place_point(&self, point: [f32; 3]) -> [f32; 3] {
        let signs = self.mirrored([1, 1, 1]);
        let [x, y, z] = [point[0] * signs[0] as f32, point[1] * signs[1] as f32, point[2] * signs[2] as f32];
        let m = self.rotation.map(|v| v as f32);
        let p = self.position.map(|v| v as f32 * crate::definition::VOXEL);
        // The order of the sums is the original's (`sub_1403BB1A0`).
        [
            (x * m[0] + y * m[3] + z * m[6]) + p[0],
            (x * m[1] + y * m[4] + z * m[7]) + p[1],
            (x * m[2] + y * m[5] + z * m[8]) + p[2],
        ]
    }

    fn mirrored(&self, [x, y, z]: [i32; 3]) -> [i32; 3] {
        let sign = |bit: u8| if self.mirror & bit != 0 { -1 } else { 1 };
        [x.wrapping_mul(sign(1)), y.wrapping_mul(sign(2)), z.wrapping_mul(sign(4))]
    }
}

/// The cell one step on from `cell`.
pub fn next_cell(cell: [i32; 3], step: [i32; 3]) -> [i32; 3] {
    [0, 1, 2].map(|i| cell[i].wrapping_add(step[i]))
}

/// One body: a rigid piece of a vehicle. Bodies are joined by the parts
/// that move one against another - pivots, pistons, couplings.
#[derive(Debug, Clone, PartialEq)]
pub struct BodyPlan {
    pub unique_id: u32,
    /// Where the body's grid is within the vehicle: a 4x4 matrix, rows are
    /// the axes, the fourth row the translation. A vehicle file from the
    /// editor states none, and it is the identity: the bodies share the
    /// vehicle's grid.
    pub local_transform: [f32; 16],
    pub components: Vec<ComponentPlan>,
}

/// A link of the logic: what the node at `from` gives, the node at `to`
/// takes. Both are voxels of the grid the bodies share.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Link {
    /// What it carries; see [`crate::definition::LogicNode::kind`].
    pub kind: u32,
    pub from: [i32; 3],
    pub to: [i32; 3],
}

/// What a button, key or lever is set to by its builder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ButtonSettings {
    /// Which component: index of its body, and its index in the body.
    pub body: usize,
    pub component: usize,
    /// Seconds a key has to be held.
    pub hold_duration: f32,
    pub min_lever_value: f32,
    pub max_lever_value: f32,
    pub starting_lever_value: f32,
    pub sensitivity: f32,
    pub default_state: bool,
}

impl ButtonSettings {
    /// What a button holds when its document states nothing: the reader
    /// (`sub_14026DA90`) gives a missing `hold_duration` 0
    /// (`sub_140709B70` writes its default, 0x140709C4C) and a missing
    /// `sensitivity` 1; a missing `<min/max/starting_lever_value>` element
    /// leaves the constructor's 0 / 1 / 0 (`sub_14026D5A0`: comp+1256,
    /// +1280, +1304; `sub_14071C700` reads only an element that is
    /// there), and an element without `value` reads 0 (`sub_1401F1380`).
    pub const UNSTATED: ButtonSettings = ButtonSettings {
        body: 0,
        component: 0,
        hold_duration: 0.0,
        min_lever_value: 0.0,
        max_lever_value: 1.0,
        starting_lever_value: 0.0,
        sensitivity: 1.0,
        default_state: false,
    };
}

/// A seat's `axis_sensitivity` where the document leaves an axis out, or
/// the whole element (`xmmword_1409AECB0`, the default the seat's reader
/// `sub_14025BC50` passes to `sub_1400E3560`; its writer leaves out what
/// is 0.1, `classes.in`).
pub const SEAT_SENSITIVITY: f32 = 0.1;

/// What the builder of a vehicle set on a part that drives it - a seat, a
/// wheel, a propeller, a gearbox, an engine - as far as the document
/// states it: attributes of the component's `<o>` and elements in it,
/// under the names the original's readers have for them
/// (`sw-core/src/classes.in`, the lines that begin with 1). What is left
/// out is `None`, or what the game takes then.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DriveSettings {
    /// Which component: index of its body, and its index in the body.
    pub body: usize,
    pub component: usize,
    /// A wheel (class 41).
    pub grip_factor: Option<f32>,
    pub stiffness_factor: Option<f32>,
    pub damping_factor: Option<f32>,
    pub wheel_size: Option<f32>,
    pub tyre_pressure: Option<f32>,
    pub tire_type: Option<u32>,
    pub double_wheel: bool,
    /// A seat (class 1): `<axis_sensitivity x y z w>`, the `value` of
    /// `<trim_x_display>` and its like, `trigger`; one bit for each
    /// `control_mode_<i>` that is 1, for each `hotkey_<j>` that is 1
    /// (push), and for each that is neither that nor 0 (toggle).
    pub axis_sensitivity: Option<[f32; 4]>,
    /// What a character that is no player's steers from it (`seat+5660`,
    /// `crate::drive::ai`).
    pub ai_type: u32,
    pub trims: [f32; 4],
    pub trigger: u32,
    /// Its `hat_mesh`: which hat the one in it wears, 0 for none; only with
    /// one does it have a headset.
    pub hat_mesh: Option<i32>,
    pub integrating: u8,
    pub hotkey_push: u64,
    pub hotkey_off: u64,
    /// A ski (class 40): `spring_factor` (`+840`, 0.25 when left out;
    /// `sub_1403336F0`).
    pub spring_factor: Option<f32>,
    /// A propeller (class 2).
    pub blade_count: Option<u32>,
    pub blade_pitch: Option<f32>,
    /// A rotor's `blade_length` (`comp+660`, 0.5 when left out): how long
    /// its blades are, as a share of the definition's.
    pub blade_length: Option<f32>,
    /// A gearbox (class 33): which of its ratios.
    pub gear_ratios: [Option<u32>; 2],
    /// An engine (class 5).
    pub max_force_scale: Option<f32>,
    pub rps_limit: Option<f32>,
    /// An engine's `temp` (state, `comp+1040`): the reader of
    /// `sub_140262490` writes 0.0 when the document leaves it out.
    pub engine_temp: Option<f32>,
    /// A joint (class 7): `max_force_scalar`, `gear_ratio` (an index),
    /// `input_velocity` (`reference/notes/joints.md`, 2.1).
    pub max_force_scalar: Option<f32>,
    pub joint_gear: Option<u32>,
    pub input_velocity: Option<f32>,
    /// A gyro (class 14): `throttle_min`, `throttle_max` and the element
    /// `<delta_damping x y z>`.
    pub throttle_min: Option<f32>,
    pub throttle_max: Option<f32>,
    pub delta_damping: Option<[f32; 3]>,
    /// A part of a solid rocket (class 47): `burn_rate`, `fuel_factor`,
    /// `fin_factor`.
    pub burn_rate: Option<f32>,
    pub fuel_factor: Option<f32>,
    pub fin_factor: Option<f32>,
    /// A keel (class 18 `rudder_type` 2): `keel_force_factor`, 1 when left
    /// out (`sub_1402F2580`).
    pub keel_force_factor: Option<f32>,
    /// A battery (class 31): how full it starts, 0 to 1 (`spawn_charge`,
    /// 1 when left out; `sub_140312F60`).
    pub spawn_charge: Option<f32>,
    /// A hardpoint attachment (class 17 type 8): `ordinance_type`
    /// (`sub_140760920`; 0 when left out).
    pub ordinance_type: Option<u32>,
    /// A fluid part (class 24): the fluid it is filled with at the spawn
    /// and how full, 0 to 1 (`fluid_type`, `fluid_fill`; `sub_140308C70`).
    pub fluid_type: Option<u32>,
    pub fluid_fill: Option<f32>,
    /// The RCS thruster's XML controls (sub_140308C70, comp+2328/+2332).
    pub rcs_thrust: Option<f32>,
    pub rcs_threshold: Option<f32>,
    /// A steam piston (class 53): where in its turn it starts
    /// (`starting_rotation`, 0 when left out; `sub_140325660`).
    pub starting_rotation: Option<f32>,
    /// A steam part's other settings (`sub_140325660`, flag 1): `coal_fill`
    /// (1 when left out), `ore_filter`, `ore_filter_1` (all bits when left
    /// out), `convert_type` (0).
    pub coal_fill: Option<f32>,
    pub ore_filter: [Option<u64>; 2],
    pub convert_type: Option<u32>,
    /// A nuclear part (class 54): `fuel_spawn` (1 when left out, bounded
    /// to 0..1; `sub_140332560`).
    pub fuel_spawn: Option<f32>,
    /// An oil rig's rod storage (class 59 type 2): whether it spawns with a
    /// rod (`spawn_rod`, flag 1 of `sub_140360D60`; on when left out).
    pub spawn_rod: Option<bool>,
    /// A fluid part (class 24): what it lets through (`fluid_filter`, a
    /// bit a fluid) and how a manual valve or pump starts
    /// (`interactive_default_state`; `sub_140308C70`, flags 1).
    pub fluid_filter: Option<u32>,
    pub interactive_default_state: bool,
    /// An instrument panel (class 38): its four instruments
    /// (`<display_1>` .. `<display_4>`); `None` for one left out.
    pub displays: [Option<Display>; 4],
    /// A colour light (class 38 of `composite_type` 0 or 1): the channels
    /// of its composite it takes red, green and blue (or hue, saturation,
    /// value) from (`input_ch_1` .. `_3`; 0, 1, 2 when left out), and
    /// `color_mode` (0 when left out; `sub_1402B24B0`).
    pub input_ch: [Option<u32>; 3],
    pub color_mode: Option<u32>,
    /// A turning light (class 11): `rotation_speed` (1 when left out;
    /// `sub_1402AD230`).
    pub rotation_speed: Option<f32>,
    /// A parachute (class 35): `scale` (0.5 when left out; `sub_1402574F0`).
    pub scale: Option<f32>,
}

/// One instrument of an instrument panel as its builder set it up (read
/// by `sub_1402AF600`, flag 1): what it is, and which channel of the
/// panel's composite it shows or works.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Display {
    /// `type`, 1 when left out, with the old kinds as the reader turns
    /// them: 6, 7 and 9 become 8 (turned 3, 1, 2), 10 becomes 5 shown
    /// the other way.
    pub kind: u32,
    /// `channel`, 0 when left out: 0 to 31.
    pub channel: u8,
    /// `mode2`, 0 when left out (`+105`).
    pub mode2: u8,
    /// `mode`, 0 when left out (`+104`): for a button or switch, 1 turns
    /// it over on each press, 0 holds it while pressed (`sub_1402B4D10`).
    pub mode: u8,
}

impl Display {
    fn read(tag: &xml::Tag) -> Display {
        let number = |name: &str, default: u32| tag.get(name).and_then(|v| v.trim().parse::<u32>().ok()).unwrap_or(default);
        let kind = number("type", 1);
        let mode2 = number("mode2", 0).min(255) as u8;
        let channel = number("channel", 0).min(255) as u8;
        let mode = number("mode", 0).min(255) as u8;
        match kind {
            6 | 7 | 9 => Display { kind: 8, channel, mode2, mode },
            10 => Display { kind: 5, channel, mode2: 1, mode },
            _ => Display { kind, channel, mode2, mode },
        }
    }
}

/// What the builder of a vehicle set on a logic component that sits on
/// the vehicle itself (class 16: gates, sensors), under the names the
/// original reads them by (`sub_1402E0310`;
/// `reference/notes/vehicle_logic_gates.md`, 2). The first six are
/// attributes of the component's `<o>`, and one that is left out is what
/// the original's reader takes then - not what a new component has: a
/// timer that states no length has none. The others are elements in it,
/// `<min_threshold text="10" value="10"/>`, and count by their `value`;
/// an element that is left out leaves what a new component has, which is
/// for [`crate::logic::gate::Gate`] to know.
#[derive(Debug, Clone, PartialEq)]
pub struct GateSettings {
    /// Which component: index of its body, and its index in the body.
    pub body: usize,
    pub component: usize,
    pub sensitivity: f32,
    /// Seconds.
    pub timer_scalar_1: f32,
    pub timer_scalar_2: f32,
    /// What a speed sensor measures.
    pub lss_mode: u32,
    /// Which of sine, cosine and their like.
    pub func_type: u32,
    /// The expression of a function block.
    pub property_text: String,
    pub property_output_float_val: Option<f32>,
    pub min_threshold: Option<f32>,
    pub max_threshold: Option<f32>,
    pub pid_controller_ki: Option<f32>,
    pub pid_controller_kp: Option<f32>,
    pub pid_controller_kd: Option<f32>,
    pub pid_controller_max_error: Option<f32>,
    pub exp: Option<f32>,
    pub min_lever_value: Option<f32>,
    pub max_lever_value: Option<f32>,
    pub starting_lever_value: Option<f32>,
    /// What only some sensors read (`world_sensors.md`): a laser's
    /// `is_infrared`; a player sensor's `sensor_radius`, `sensor_type`
    /// and `sensor_mode`; a radar's `radar_fov`; and, as elements, an
    /// impact sensor's `impact_sensor_threshold` and a pressure plate's
    /// `pressure_sensor_resistance`.
    pub is_infrared: bool,
    /// A microphone's `is_inverted`.
    pub is_inverted: bool,
    pub sensor_radius: f32,
    pub sensor_type: u32,
    pub sensor_mode: u32,
    pub radar_fov: f32,
    pub impact_sensor_threshold: Option<f32>,
    pub pressure_sensor_resistance: Option<f32>,
}

impl GateSettings {
    /// What a component has that states none of them.
    pub fn unstated(body: usize, component: usize) -> GateSettings {
        GateSettings {
            body,
            component,
            sensitivity: 0.2,
            timer_scalar_1: 0.0,
            timer_scalar_2: 0.0,
            lss_mode: 0,
            func_type: 0,
            property_text: String::new(),
            property_output_float_val: None,
            min_threshold: None,
            max_threshold: None,
            pid_controller_ki: None,
            pid_controller_kp: None,
            pid_controller_kd: None,
            pid_controller_max_error: None,
            exp: None,
            min_lever_value: None,
            max_lever_value: None,
            starting_lever_value: None,
            is_infrared: false,
            is_inverted: false,
            sensor_radius: 5.0,
            sensor_type: 0,
            sensor_mode: 1,
            radar_fov: 0.0,
            impact_sensor_threshold: None,
            pressure_sensor_resistance: None,
        }
    }

    /// The element of that name, when it is one of these settings.
    fn element(&mut self, name: &str) -> Option<&mut Option<f32>> {
        Some(match name {
            "property_output_float_val" => &mut self.property_output_float_val,
            "min_threshold" => &mut self.min_threshold,
            "max_threshold" => &mut self.max_threshold,
            "pid_controller_ki" => &mut self.pid_controller_ki,
            "pid_controller_kp" => &mut self.pid_controller_kp,
            "pid_controller_kd" => &mut self.pid_controller_kd,
            "pid_controller_max_error" => &mut self.pid_controller_max_error,
            "exp" => &mut self.exp,
            "min_lever_value" => &mut self.min_lever_value,
            "max_lever_value" => &mut self.max_lever_value,
            "starting_lever_value" => &mut self.starting_lever_value,
            "impact_sensor_threshold" => &mut self.impact_sensor_threshold,
            "pressure_sensor_resistance" => &mut self.pressure_sensor_resistance,
            _ => return None,
        })
    }
}

/// What the builder set on an advanced radar, a camera or a flare
/// launcher (`crate::logic::signal`; `reference/notes/radio_radar_io.md`
/// 3.2, 5, 6): attributes of the component's `<o>` and, for the sweep,
/// the `value` of `<m_sweep_limit>` and `<m_sweep_speed>`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SignalSettings {
    pub body: usize,
    pub component: usize,
    pub fov_x: Option<f32>,
    pub fov_y: Option<f32>,
    pub pitch: Option<f32>,
    pub sweep_mode: Option<u32>,
    pub sweep_limit: Option<f32>,
    pub sweep_speed: Option<f32>,
    pub ir_laser: bool,
    /// A laser seeker's (class 56).
    pub is_infrared: bool,
    pub is_launched: bool,
    /// A flare launcher's (class 49, `sub_140350F60`): `flare_type`
    /// (`+416`), `flare_color` (`+420`), `muzzle_velocity` (`+428`).
    pub flare_type: Option<u32>,
    pub flare_color: Option<u32>,
    pub muzzle_velocity: Option<f32>,
}

/// What the builder set on a weapon part (class 44, `sub_140339140`):
/// attributes of the component's `<o>`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WeaponSettings {
    pub body: usize,
    pub component: usize,
    /// `property_ammo_type` (7 when left out), `property_ammo_damage` (0).
    pub ammo_type: i32,
    pub ammo_damage: i32,
    /// `destroy_vehicles` (true when left out).
    pub destroy_vehicles: bool,
}

/// A vehicle as built.
#[derive(Debug, Clone, PartialEq)]
pub struct Blueprint {
    /// Fixed in place (`is_static`).
    pub is_static: bool,
    pub bodies: Vec<BodyPlan>,
    pub links: Vec<Link>,
    /// One for each component that states any of these settings.
    pub buttons: Vec<ButtonSettings>,
    /// What each microprocessor is made of, in the components' order.
    pub chips: Vec<ChipPlan>,
    /// One for each component that states any of these settings, in the
    /// components' order.
    pub drives: Vec<DriveSettings>,
    /// One for each component that states any of these settings, in the
    /// components' order. Whether a component is of the class they are
    /// for is not known here: a lever states some of them too.
    pub gates: Vec<GateSettings>,
    /// One for each component that states any of these settings.
    pub signals: Vec<SignalSettings>,
    /// One for each component that states any of these settings, in the
    /// components' order.
    pub weapons: Vec<WeaponSettings>,
}

impl Blueprint {
    /// Reads a vehicle document. A long one is read side by side when
    /// [`crate::par`] has threads to spare: the components of the bodies
    /// in runs (each run of one body's), and the rest of the document by
    /// itself; put together in the document's order, with the error of the
    /// first element that has one - what one reading of the whole gives.
    pub fn parse(text: &str) -> Result<Blueprint, String> {
        let tags = xml::tags(text)?;
        let runs = if crate::par::limit() > 1 && tags.len() >= SIDE_BY_SIDE { runs(&tags) } else { None };
        let mut s = match runs {
            Some(runs) => side_by_side(&tags, &runs)?,
            None => {
                let mut s = Parse::default();
                let open = walk(&tags, 0, tags.len(), Vec::new(), |_, path, tag| visit(&mut s, path, tag)).map_err(|(_, e)| e)?;
                if let Some(open) = open.last() {
                    return Err(format!("the document ends with <{open}> still open"));
                }
                s
            }
        };
        if !s.seen_bodies {
            return Err("the vehicle has no <bodies>".into());
        }
        if s.bodies.is_empty() {
            return Err("the vehicle has no bodies".into());
        }
        let Parse { is_static, bodies, links, buttons, chips, drives, gates, signals, weapons, .. } = std::mem::take(&mut s);
        Ok(Blueprint { is_static, bodies, links, buttons, chips: chips.into_iter().map(Reader::finish).collect(), drives, gates, signals, weapons })
    }

    /// What a component states of [`GateSettings`], when it states any.
    pub fn gate(&self, body: usize, component: usize) -> Option<&GateSettings> {
        // They are in the components' order.
        let at = self.gates.binary_search_by_key(&(body, component), |g| (g.body, g.component)).ok()?;
        Some(&self.gates[at])
    }

    /// What a weapon part states of [`WeaponSettings`], when it states any.
    pub fn weapon(&self, body: usize, component: usize) -> Option<&WeaponSettings> {
        let at = self.weapons.binary_search_by_key(&(body, component), |w| (w.body, w.component)).ok()?;
        Some(&self.weapons[at])
    }

    /// What a component states of [`SignalSettings`], when it states any.
    pub fn signal(&self, body: usize, component: usize) -> Option<&SignalSettings> {
        let at = self.signals.binary_search_by_key(&(body, component), |s| (s.body, s.component)).ok()?;
        Some(&self.signals[at])
    }

    /// What a component states of [`DriveSettings`]; of one that states
    /// nothing, all left out.
    pub fn drive(&self, body: usize, component: usize) -> DriveSettings {
        // [`Blueprint::parse`] keeps both lists in the document's order, one
        // entry a component at most: a search by halves finds what a walk
        // from the front would, in a time that does not grow with them.
        let at = (body, component);
        debug_assert!(self.drives.windows(2).all(|w| (w[0].body, w[0].component) < (w[1].body, w[1].component)));
        let i = self.drives.partition_point(|d| (d.body, d.component) < at);
        let found = self.drives.get(i).filter(|d| (d.body, d.component) == at).copied();
        found.unwrap_or(DriveSettings { body, component, ..DriveSettings::default() })
    }

    /// What the microprocessor at a place among the components is made
    /// of, when the document says.
    pub fn chip(&self, body: usize, component: usize) -> Option<&ChipPlan> {
        let at = (body, component);
        debug_assert!(self.chips.windows(2).all(|w| (w[0].body, w[0].component) < (w[1].body, w[1].component)));
        let i = self.chips.partition_point(|c| (c.body, c.component) < at);
        self.chips.get(i).filter(|c| (c.body, c.component) == at)
    }

    /// What [`Blueprint::parse`] reads of the document that keeps only
    /// `bodies` (in the document's order) and the links `keep_link` says
    /// of this one's, and states `is_static` - one of those a spawn cuts a
    /// document into ([`crate::cut::Cut::documents`]): every record of a
    /// component kept, in the same order, numbered by its body's place
    /// among those kept. The reader reads each body and link by itself,
    /// so this is the reading of that document, without reading it again.
    pub fn part(&self, bodies: &[usize], keep_link: impl Fn(usize) -> bool, is_static: bool) -> Blueprint {
        let mut place = vec![usize::MAX; self.bodies.len()];
        for (n, &b) in bodies.iter().enumerate() {
            place[b] = n;
        }
        let at = |b: usize| place.get(b).copied().filter(|n| *n != usize::MAX);
        fn kept<T: Clone>(all: &[T], at: &impl Fn(usize) -> Option<usize>, body: impl Fn(&mut T) -> &mut usize) -> Vec<T> {
            all.iter()
                .filter_map(|record| {
                    let mut record = record.clone();
                    let b = body(&mut record);
                    *b = at(*b)?;
                    Some(record)
                })
                .collect()
        }
        Blueprint {
            is_static,
            bodies: bodies.iter().map(|&b| self.bodies[b].clone()).collect(),
            links: self.links.iter().enumerate().filter(|(i, _)| keep_link(*i)).map(|(_, l)| l.clone()).collect(),
            buttons: kept(&self.buttons, &at, |r| &mut r.body),
            chips: kept(&self.chips, &at, |r| &mut r.body),
            drives: kept(&self.drives, &at, |r| &mut r.body),
            gates: kept(&self.gates, &at, |r| &mut r.body),
            signals: kept(&self.signals, &at, |r| &mut r.body),
            weapons: kept(&self.weapons, &at, |r| &mut r.body),
        }
    }

    /// Takes out the components `gone` says, one list for each body
    /// ([`crate::mass::dropped`]): with each its record of every setting,
    /// the records of those after it in the body numbered anew. The links
    /// stay; the logic looks up what is at their ends.
    pub fn leave_out(&mut self, gone: &[Vec<bool>]) {
        // For each component its new number, `None` for one taken out.
        let places: Vec<Vec<Option<usize>>> = gone
            .iter()
            .map(|body| {
                let mut next = 0..;
                body.iter().map(|out| if *out { None } else { next.next() }).collect()
            })
            .collect();
        for (body, places) in self.bodies.iter_mut().zip(&places) {
            let mut place = places.iter();
            body.components.retain(|_| place.next().is_none_or(Option::is_some));
        }
        fn renumber<T>(all: &mut Vec<T>, places: &[Vec<Option<usize>>], at: impl Fn(&mut T) -> (usize, &mut usize)) {
            all.retain_mut(|record| {
                let (body, component) = at(record);
                match places.get(body).and_then(|b| b.get(*component)) {
                    Some(Some(place)) => {
                        *component = *place;
                        true
                    }
                    Some(None) => false,
                    None => true,
                }
            });
        }
        renumber(&mut self.buttons, &places, |r| (r.body, &mut r.component));
        renumber(&mut self.chips, &places, |r| (r.body, &mut r.component));
        renumber(&mut self.drives, &places, |r| (r.body, &mut r.component));
        renumber(&mut self.gates, &places, |r| (r.body, &mut r.component));
        renumber(&mut self.signals, &places, |r| (r.body, &mut r.component));
        renumber(&mut self.weapons, &places, |r| (r.body, &mut r.component));
    }

    /// How many components the bodies have between them.
    pub fn components(&self) -> usize {
        self.bodies.iter().map(|b| b.components.len()).sum()
    }
}

/// The button settings of the component the walk is inside of, begun with
/// what holds when nothing is stated.
fn button<'a>(buttons: &'a mut Vec<ButtonSettings>, (body, component): (usize, usize)) -> &'a mut ButtonSettings {
    if !buttons.last().is_some_and(|b| (b.body, b.component) == (body, component)) {
        buttons.push(ButtonSettings { body, component, ..ButtonSettings::UNSTATED });
    }
    buttons.last_mut().expect("just put there")
}

/// The drive settings of the component the walk is inside of.
fn drive<'a>(drives: &'a mut Vec<DriveSettings>, (body, component): (usize, usize)) -> &'a mut DriveSettings {
    if !drives.last().is_some_and(|d| (d.body, d.component) == (body, component)) {
        drives.push(DriveSettings { body, component, ..DriveSettings::default() });
    }
    drives.last_mut().expect("just put there")
}

/// The gate settings of the component the walk is inside of.
fn gate<'a>(gates: &'a mut Vec<GateSettings>, (body, component): (usize, usize)) -> &'a mut GateSettings {
    if !gates.last().is_some_and(|g| (g.body, g.component) == (body, component)) {
        gates.push(GateSettings::unstated(body, component));
    }
    gates.last_mut().expect("just put there")
}

/// The signal settings of the component the walk is inside of.
fn signal<'a>(signals: &'a mut Vec<SignalSettings>, (body, component): (usize, usize)) -> &'a mut SignalSettings {
    if !signals.last().is_some_and(|s| (s.body, s.component) == (body, component)) {
        signals.push(SignalSettings { body, component, ..SignalSettings::default() });
    }
    signals.last_mut().expect("just put there")
}

/// From this many tags on a document is read side by side.
const SIDE_BY_SIDE: usize = 20_000;

/// What [`Blueprint::parse`] has read so far of a document, or of a run of
/// one body's components in it ([`side_by_side`]).
#[derive(Default)]
struct Parse<'a> {
    /// The place of the first body of `bodies` among the document's, and,
    /// for a run, of its first component among its body's.
    first: (usize, usize),
    is_static: bool,
    seen_bodies: bool,
    bodies: Vec<BodyPlan>,
    links: Vec<Link>,
    buttons: Vec<ButtonSettings>,
    chips: Vec<Reader>,
    drives: Vec<DriveSettings>,
    gates: Vec<GateSettings>,
    signals: Vec<SignalSettings>,
    weapons: Vec<WeaponSettings>,
    // A vehicle of ten thousand components names a few dozen kinds.
    names: HashMap<&'a str, Arc<str>>,
}

/// The place (body, component) of the component a walk is inside of.
fn here(first: (usize, usize), bodies: &[BodyPlan]) -> (usize, usize) {
    let body = bodies.len() - 1;
    let component = bodies[body].components.len() - 1 + if body == 0 { first.1 } else { 0 };
    (first.0 + body, component)
}

// A setting of a part that drives: one that is no number is as if
// left out, and no vehicle is refused for it.
fn stated<T: std::str::FromStr>(tag: &xml::Tag, name: &str) -> Option<T> {
    tag.get(name).and_then(|text| text.trim().parse().ok())
}

/// A body's matrix, or none of it (the identity) when it has what is no
/// number, or puts the body where nothing is simulated (1e6 m: Bullet's own
/// bound of a box): the original takes what is there and tells every client.
pub(crate) fn placed(matrix: [f32; 16]) -> [f32; 16] {
    let sound = matrix.iter().enumerate().all(|(at, v)| v.abs() < if at < 12 { 1000.0 } else { 1e6 });
    if sound {
        matrix
    } else {
        IDENTITY
    }
}

// A setting of a gate: one that is left out is what the original
// takes then, and one that is no number is nothing.
fn of_gate<T: std::str::FromStr + Default>(tag: &xml::Tag, name: &str, left_out: T) -> T {
    tag.get(name).map_or(left_out, |text| text.trim().parse().unwrap_or_default())
}

/// One element's opening tag, inside the elements `path` names.
fn visit<'a>(s: &mut Parse<'a>, path: &[&'a str], tag: &xml::Tag<'a>) -> Result<(), String> {
    match (path, tag.name) {
        ([], "vehicle") => s.is_static = tag.get("is_static") == Some("true"),
        ([], other) => return Err(format!("the root element is <{other}>, not <vehicle>")),
        (["vehicle"], "bodies") => s.seen_bodies = true,
        (["vehicle", "bodies"], "body") => s.bodies.push(BodyPlan {
            unique_id: tag.number("unique_id", 0)?,
            local_transform: IDENTITY,
            components: Vec::new(),
        }),
        // Attributes are named by row and column, "30" being the
        // first element of the fourth row; those left out are the
        // identity's.
        (["vehicle", "bodies", "body"], "local_transform") => {
            let mut matrix = IDENTITY;
            for (name, value) in &tag.attributes {
                let index = match name.as_bytes() {
                    [r @ b'0'..=b'3', c @ b'0'..=b'3'] => ((r - b'0') * 4 + (c - b'0')) as usize,
                    _ => return Err(format!("a body's local_transform has an attribute {name:?}")),
                };
                matrix[index] = value
                    .trim()
                    .parse()
                    .map_err(|_| format!("a body's local_transform has the value {value:?}"))?;
            }
            s.bodies.last_mut().expect("inside a body").local_transform = placed(matrix);
        }
        (["vehicle", "bodies", "body", "components"], _) => {
            let name = tag.get("d").unwrap_or("01_block");
            let definition = s.names.entry(name).or_insert_with(|| Arc::from(crate::chip::plan::unescape(name))).clone();
            let mirror: u8 = tag.number("t", 0)?;
            s.bodies.last_mut().expect("inside a body").components.push(ComponentPlan {
                definition,
                custom_name: None,
                mirror,
                position: [0; 3],
                rotation: DEFAULT_ROTATION,
                chip: None,
            });
        }
        (["vehicle", "bodies", "body", "components", _], "o") => {
            if let Some(name) = tag.get("custom_name") {
                component(&mut s.bodies).custom_name = Some(Arc::from(name));
            }
            if let Some(text) = tag.get("r") {
                let numbers: Vec<i32> = text.split(',').filter_map(|n| n.trim().parse().ok()).collect();
                component(&mut s.bodies).rotation = <[i32; 9]>::try_from(numbers)
                    .map_err(|_| format!("a component has the rotation {text:?}, which is not nine numbers"))?;
            }
            if ["hold_duration", "sensitivity", "default_state"].iter().any(|name| tag.get(name).is_some()) {
                let b = button(&mut s.buttons, here(s.first, &s.bodies));
                b.hold_duration = tag.number("hold_duration", b.hold_duration)?;
                b.sensitivity = tag.number("sensitivity", b.sensitivity)?;
                b.default_state = tag.get("default_state") == Some("true");
            }
            const GATES: [&str; 13] = [
                "sensitivity", "timer_scalar_1", "timer_scalar_2", "lss_mode", "func_type", "property_text", "is_infrared", "is_inverted", "sensor_radius",
                "sensor_type", "sensor_mode", "radar_fov", "radar_rotation",
            ];
            if tag.attributes.iter().any(|(name, _)| GATES.contains(name)) {
                let g = gate(&mut s.gates, here(s.first, &s.bodies));
                g.sensitivity = of_gate(tag, "sensitivity", 0.2);
                g.timer_scalar_1 = of_gate(tag, "timer_scalar_1", 0.0);
                g.timer_scalar_2 = of_gate(tag, "timer_scalar_2", 0.0);
                g.lss_mode = of_gate(tag, "lss_mode", 0);
                g.func_type = of_gate(tag, "func_type", 0);
                g.property_text = tag.get("property_text").map(crate::chip::plan::unescape).unwrap_or_default();
                g.is_infrared = tag.get("is_infrared") == Some("true");
                g.is_inverted = tag.get("is_inverted") == Some("true");
                g.sensor_radius = of_gate(tag, "sensor_radius", 5.0);
                g.sensor_type = of_gate(tag, "sensor_type", 0);
                g.sensor_mode = of_gate(tag, "sensor_mode", 1);
                g.radar_fov = of_gate(tag, "radar_fov", 0.0);
            }
            if ["property_ammo_type", "property_ammo_damage", "destroy_vehicles"].iter().any(|name| tag.get(name).is_some()) {
                let (body, component) = here(s.first, &s.bodies);
                s.weapons.push(WeaponSettings {
                    body,
                    component,
                    ammo_type: of_gate(tag, "property_ammo_type", 7),
                    ammo_damage: of_gate(tag, "property_ammo_damage", 0),
                    destroy_vehicles: tag.get("destroy_vehicles") != Some("false"),
                });
            }
            const SIGNALS: [&str; 10] =
                ["m_fov_x", "m_fov_y", "m_pitch_angle", "m_sweep_mode", "ir_laser", "is_infrared", "is_launched", "flare_type", "flare_color", "muzzle_velocity"];
            if tag.attributes.iter().any(|(name, _)| SIGNALS.contains(name)) {
                let s = signal(&mut s.signals, here(s.first, &s.bodies));
                let finite = |name: &str| stated::<f32>(tag, name).filter(|v| v.is_finite());
                s.fov_x = finite("m_fov_x").filter(|v| *v > 0.0);
                s.fov_y = finite("m_fov_y").filter(|v| *v > 0.0);
                s.pitch = finite("m_pitch_angle");
                s.sweep_mode = stated(tag, "m_sweep_mode");
                s.ir_laser = tag.get("ir_laser") == Some("true");
                s.is_infrared = tag.get("is_infrared") == Some("true");
                s.is_launched = tag.get("is_launched") == Some("true");
                s.flare_type = stated(tag, "flare_type");
                s.flare_color = stated(tag, "flare_color");
                s.muzzle_velocity = stated(tag, "muzzle_velocity");
            }
            const DRIVES: [&str; 48] = [
                "grip_factor", "stiffness_factor", "damping_factor", "wheel_size", "tyre_pressure", "tire_type", "double_wheel",
                "trigger", "blade_count", "blade_pitch", "gear_ratio_1", "gear_ratio_2", "max_force_scale",
                "max_force_scalar", "gear_ratio", "input_velocity", "throttle_min", "throttle_max", "burn_rate", "fuel_factor",
                "fin_factor", "spawn_charge", "ordinance_type", "fluid_type", "fluid_fill", "blade_length",
                "keel_force_factor", "input_ch_1", "input_ch_2", "input_ch_3", "color_mode", "rotation_speed", "scale",
                "fluid_filter", "interactive_default_state", "rcs_thrust", "rcs_threshold", "starting_rotation", "coal_fill", "ore_filter", "ore_filter_1", "convert_type",
                "fuel_spawn", "spawn_rod", "spring_factor", "temp", "ai_type", "hat_mesh",
            ];
            let of_seat = |name: &str| name.starts_with("hotkey_") || name.starts_with("control_mode_");
            if tag.attributes.iter().any(|(name, _)| DRIVES.contains(name) || *name == "rps_limit" || of_seat(name)) {
                let d = drive(&mut s.drives, here(s.first, &s.bodies));
                d.grip_factor = stated(tag, "grip_factor");
                d.stiffness_factor = stated(tag, "stiffness_factor");
                d.damping_factor = stated(tag, "damping_factor");
                d.wheel_size = stated(tag, "wheel_size");
                d.tyre_pressure = stated(tag, "tyre_pressure");
                d.tire_type = stated(tag, "tire_type");
                d.double_wheel = tag.get("double_wheel") == Some("true");
                d.trigger = stated(tag, "trigger").unwrap_or(0);
                d.ai_type = stated(tag, "ai_type").unwrap_or(0);
                d.hat_mesh = stated(tag, "hat_mesh");
                d.blade_count = stated(tag, "blade_count");
                d.blade_pitch = stated(tag, "blade_pitch");
                d.blade_length = stated::<f32>(tag, "blade_length").filter(|v| v.is_finite());
                d.gear_ratios = [stated(tag, "gear_ratio_1"), stated(tag, "gear_ratio_2")];
                d.max_force_scale = stated(tag, "max_force_scale");
                d.rps_limit = stated(tag, "rps_limit");
                d.engine_temp = stated(tag, "temp");
                d.max_force_scalar = stated::<f32>(tag, "max_force_scalar").filter(|v| v.is_finite());
                d.joint_gear = stated(tag, "gear_ratio");
                d.input_velocity = stated::<f32>(tag, "input_velocity").filter(|v| v.is_finite());
                let finite = |name: &str| stated::<f32>(tag, name).filter(|v| v.is_finite());
                d.throttle_min = finite("throttle_min");
                d.throttle_max = finite("throttle_max");
                d.burn_rate = finite("burn_rate");
                d.fuel_factor = finite("fuel_factor");
                d.fin_factor = finite("fin_factor");
                d.keel_force_factor = stated(tag, "keel_force_factor");
                d.spawn_charge = finite("spawn_charge");
                d.ordinance_type = stated(tag, "ordinance_type");
                d.fluid_type = stated(tag, "fluid_type");
                d.fluid_fill = finite("fluid_fill");
                d.rcs_thrust = stated(tag, "rcs_thrust");
                d.rcs_threshold = stated(tag, "rcs_threshold");
                d.fluid_filter = stated::<u64>(tag, "fluid_filter").map(|f| f as u32);
                d.input_ch = [stated(tag, "input_ch_1"), stated(tag, "input_ch_2"), stated(tag, "input_ch_3")];
                d.color_mode = stated(tag, "color_mode");
                d.rotation_speed = stated(tag, "rotation_speed");
                d.scale = stated(tag, "scale");
                d.interactive_default_state = tag.get("interactive_default_state") == Some("true");
                d.starting_rotation = finite("starting_rotation");
                d.coal_fill = finite("coal_fill");
                d.ore_filter = [stated(tag, "ore_filter"), stated(tag, "ore_filter_1")];
                d.convert_type = stated(tag, "convert_type");
                d.fuel_spawn = finite("fuel_spawn");
                d.spawn_rod = tag.get("spawn_rod").map(|v| v == "true");
                d.spring_factor = stated(tag, "spring_factor");
                for (name, value) in &tag.attributes {
                    let numbered = |prefix: &str, most: u32| name.strip_prefix(prefix).and_then(|n| n.parse::<u32>().ok()).filter(|n| *n < most);
                    let mode: Option<i64> = value.trim().parse().ok();
                    if let Some(axis) = numbered("control_mode_", 8) {
                        d.integrating |= u8::from(mode == Some(1)) << axis;
                    } else if let Some(key) = numbered("hotkey_", 48) {
                        d.hotkey_push |= u64::from(mode == Some(1)) << key;
                        d.hotkey_off |= u64::from(!matches!(mode, Some(0 | 1))) << key;
                    }
                }
            }
        }
        (["vehicle", "bodies", "body", "components", _, "o"], "display_1" | "display_2" | "display_3" | "display_4") => {
            let which = ["display_1", "display_2", "display_3", "display_4"].iter().position(|n| *n == tag.name).unwrap_or(0);
            drive(&mut s.drives, here(s.first, &s.bodies)).displays[which] = Some(Display::read(tag));
        }
        (["vehicle", "bodies", "body", "components", _, "o"], "axis_sensitivity") => {
            // The seat's read (`sub_14025BC50` -> `sub_1400E3560`, 1.15.27)
            // gives each of x, y, z, w the default 0.1
            // (`xmmword_1409AECB0`) when it is left out
            // (`sub_140709B70`), and its writer leaves out each
            // that is 0.1: a seat whose W/S is at 0.1 comes with no
            // `y`. Text that is there but no number reads as 0.
            let given = ["x", "y", "z", "w"].map(|name| match tag.get(name) {
                None => SEAT_SENSITIVITY,
                Some(_) => stated::<f32>(tag, name).filter(|v| v.is_finite()).unwrap_or(0.0),
            });
            drive(&mut s.drives, here(s.first, &s.bodies)).axis_sensitivity = Some(given);
        }
        (["vehicle", "bodies", "body", "components", _, "o"], "delta_damping") => {
            let given = ["x", "y", "z"].map(|name| stated::<f32>(tag, name).filter(|v| v.is_finite()).unwrap_or(1.0));
            drive(&mut s.drives, here(s.first, &s.bodies)).delta_damping = Some(given);
        }
        (["vehicle", "bodies", "body", "components", _, "o"], "trim_x_display" | "trim_y_display" | "trim_z_display" | "trim_w_display") => {
            if let Some(value) = stated::<f32>(tag, "value").filter(|v| v.is_finite() && *v != 0.0) {
                let axis = ["trim_x_display", "trim_y_display", "trim_z_display", "trim_w_display"].iter().position(|n| *n == tag.name);
                drive(&mut s.drives, here(s.first, &s.bodies)).trims[axis.unwrap_or(0)] = value;
            }
        }
        (["vehicle", "bodies", "body", "components", _, "o"], "m_sweep_limit" | "m_sweep_speed") => {
            let value = stated::<f32>(tag, "value").filter(|v| v.is_finite());
            let s = signal(&mut s.signals, here(s.first, &s.bodies));
            if tag.name == "m_sweep_limit" {
                s.sweep_limit = value;
            } else {
                s.sweep_speed = value;
            }
        }
        // A lever's and a gate's alike.
        (["vehicle", "bodies", "body", "components", _, "o"], "min_lever_value") => {
            button(&mut s.buttons, here(s.first, &s.bodies)).min_lever_value = tag.number("value", 0.0)?;
            gate(&mut s.gates, here(s.first, &s.bodies)).min_lever_value = Some(of_gate(tag, "value", 0.0));
        }
        (["vehicle", "bodies", "body", "components", _, "o"], "max_lever_value") => {
            button(&mut s.buttons, here(s.first, &s.bodies)).max_lever_value = tag.number("value", 0.0)?;
            gate(&mut s.gates, here(s.first, &s.bodies)).max_lever_value = Some(of_gate(tag, "value", 0.0));
        }
        (["vehicle", "bodies", "body", "components", _, "o"], "starting_lever_value") => {
            button(&mut s.buttons, here(s.first, &s.bodies)).starting_lever_value = tag.number("value", 0.0)?;
            gate(&mut s.gates, here(s.first, &s.bodies)).starting_lever_value = Some(of_gate(tag, "value", 0.0));
        }
        (
            ["vehicle", "bodies", "body", "components", _, "o"],
            "property_output_float_val" | "min_threshold" | "max_threshold" | "pid_controller_ki" | "pid_controller_kp" | "pid_controller_kd"
            | "pid_controller_max_error" | "exp" | "impact_sensor_threshold" | "pressure_sensor_resistance",
        ) => {
            if let Some(setting) = gate(&mut s.gates, here(s.first, &s.bodies)).element(tag.name) {
                *setting = Some(of_gate(tag, "value", 0.0));
            }
        }
        (["vehicle", "logic_node_links"], "logic_node_link") => {
            s.links.push(Link { kind: tag.number("type", 0)?, from: [0; 3], to: [0; 3] });
        }
        (["vehicle", "logic_node_links", "logic_node_link"], "voxel_pos_0") => {
            s.links.last_mut().expect("inside a link").from = tag.xyz()?;
        }
        (["vehicle", "logic_node_links", "logic_node_link"], "voxel_pos_1") => {
            s.links.last_mut().expect("inside a link").to = tag.xyz()?;
        }
        (["vehicle", "bodies", "body", "components", _, "o"], "vp") => component(&mut s.bodies).position = tag.xyz()?,
        (["vehicle", "bodies", "body", "components", _, "o"], "microprocessor_definition") => {
            component(&mut s.bodies).chip = Some([tag.number("width", 1)?, tag.number("length", 1)?]);
            // A component that states two is the last of them.
            let (body, index) = here(s.first, &s.bodies);
            s.chips.retain(|chip| chip.place() != (body, index));
            s.chips.push(Reader::begin(body, index, tag));
        }
        (["vehicle", "bodies", "body", "components", _, "o", "microprocessor_definition", within @ ..], _) => {
            if let Some(chip) = s.chips.last_mut() {
                chip.visit(within, tag);
            }
        }
        _ => {}
    }
    Ok(())
}

/// [`xml::walk`] over `tags[from..to]`, inside the elements `path` names at
/// `from`; `visit` is given each opening tag's place too. The elements
/// still open at `to`, or the place and error of the first tag that has
/// one.
fn walk<'a>(
    tags: &[xml::Tag<'a>],
    from: usize,
    to: usize,
    mut path: Vec<&'a str>,
    mut visit: impl FnMut(usize, &[&'a str], &xml::Tag<'a>) -> Result<(), String>,
) -> Result<Vec<&'a str>, (usize, String)> {
    for (at, tag) in tags.iter().enumerate().take(to).skip(from) {
        if !tag.opens {
            if path.pop() != Some(tag.name) {
                return Err((at, format!("the document closes <{}> where it is not open", tag.name)));
            }
            continue;
        }
        visit(at, &path, tag).map_err(|e| (at, e))?;
        if !tag.closes {
            path.push(tag.name);
        }
    }
    Ok(path)
}

/// Where the components of each body are: `vehicle/bodies/body/components`.
const COMPONENTS: [&str; 4] = ["vehicle", "bodies", "body", "components"];

/// A run of one body's components ([`runs`]): its tags, its body's place
/// and its first component's among the body's.
struct Run {
    from: usize,
    to: usize,
    body: usize,
    first: usize,
}

/// A document's components in runs of about the same length, each of one
/// body's; `None` for a document whose elements do not close in order (it
/// is read as one, for its error) or that has too few to be worth it.
fn runs(tags: &[xml::Tag]) -> Option<Vec<Run>> {
    let components = tags.iter().filter(|t| t.opens && t.name == "c").count();
    let each = (components / (crate::par::limit() * 4).max(1)).max(256);
    let mut runs: Vec<Run> = Vec::new();
    let mut open: Option<(Run, usize)> = None;
    let mut path: Vec<&str> = Vec::new();
    let (mut body, mut component) = (None::<usize>, 0);
    for (at, tag) in tags.iter().enumerate() {
        if !tag.opens {
            if path.pop() != Some(tag.name) {
                return None;
            }
            if path.len() == 3 && path[..] == COMPONENTS[..3] {
                if let Some((mut run, _)) = open.take() {
                    run.to = at;
                    runs.push(run);
                }
            }
            continue;
        }
        if path[..] == COMPONENTS[..] {
            let body = body?;
            let full = open.as_ref().is_some_and(|(_, n)| *n >= each);
            if full {
                let (mut run, _) = open.take().expect("open");
                run.to = at;
                runs.push(run);
            }
            let (_, n) = open.get_or_insert((Run { from: at, to: at, body, first: component }, 0));
            *n += 1;
            component += 1;
        } else if path[..] == COMPONENTS[..2] && tag.name == "body" {
            body = Some(body.map_or(0, |b| b + 1));
            component = 0;
        }
        if !tag.closes {
            path.push(tag.name);
        }
    }
    (path.is_empty() && runs.len() > 1).then_some(runs)
}

/// [`Blueprint::parse`] of tags read in `runs` side by side ([`runs`]):
/// each run of components with a reading of its own begun at its place,
/// the rest of the document by itself; then put together in order.
fn side_by_side<'a>(tags: &[xml::Tag<'a>], runs: &[Run]) -> Result<Parse<'a>, String> {
    let order = || crate::par::largest_first(runs.len(), |r| runs[r].to - runs[r].from);
    let (outer, read) = crate::par::join(
        || {
            let mut s = Parse::default();
            // Each component of a body is in a run.
            let inside = |path: &[&str]| path.len() >= 4 && path[..4] == COMPONENTS[..];
            walk(tags, 0, tags.len(), Vec::new(), |_, path, tag| if inside(path) { Ok(()) } else { visit(&mut s, path, tag) }).map(|_| s)
        },
        || {
            crate::par::map(runs.len(), order, |r| {
                let run = &runs[r];
                let mut s = Parse { first: (run.body, run.first), ..Parse::default() };
                s.bodies.push(BodyPlan { unique_id: 0, local_transform: IDENTITY, components: Vec::new() });
                walk(tags, run.from, run.to, COMPONENTS.to_vec(), |_, path, tag| visit(&mut s, path, tag)).map(|_| s)
            })
        },
    );
    // The error of the first tag with one.
    let first_error = read.iter().chain(std::iter::once(&outer)).filter_map(|r| r.as_ref().err()).min_by_key(|(at, _)| *at);
    if let Some((_, e)) = first_error {
        return Err(e.clone());
    }
    let mut s = outer.map_err(|(_, e)| e)?;
    let mut names: HashMap<Arc<str>, Arc<str>> = HashMap::default();
    for (run, read) in runs.iter().zip(read) {
        let mut read = read.map_err(|(_, e)| e)?;
        let components = std::mem::take(&mut read.bodies[0].components);
        s.bodies[run.body].components.extend(components);
        s.buttons.append(&mut read.buttons);
        s.chips.append(&mut read.chips);
        s.drives.append(&mut read.drives);
        s.gates.append(&mut read.gates);
        s.signals.append(&mut read.signals);
        s.weapons.append(&mut read.weapons);
    }
    // The same name is kept once, as one reading keeps it.
    for component in s.bodies.iter_mut().flat_map(|b| &mut b.components) {
        let kept = names.entry(Arc::clone(&component.definition)).or_insert_with(|| Arc::clone(&component.definition));
        component.definition = Arc::clone(kept);
    }
    Ok(s)
}

/// The component the walk is inside of.
fn component(bodies: &mut [BodyPlan]) -> &mut ComponentPlan {
    bodies.last_mut().and_then(|b| b.components.last_mut()).expect("inside a component")
}

#[cfg(test)]
mod tests {
    use super::*;

    const SMALL: &str = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<vehicle data_version=\"3\" bodies_id=\"7\">\
        <authors/><bodies><body unique_id=\"12\"><components>\
        <c><o bc=\"FFFFFF\"/></c>\
        <c d=\"wheel\" t=\"2\"><o bc=\"FFC060\" wheel_size=\"2\"><vp x=\"1\" y=\"3\" z=\"8\"/></o></c>\
        <c d=\"seat\"><o r=\"1,0,0,0,1,0,0,0,1\" custom_name=\"Driver\"><vp y=\"5\" z=\"-1\"/><logic_slots><slot/></logic_slots></o></c>\
        <c d=\"microprocessor\"><o r=\"0,0,1,0,1,0,-1,0,0\"><microprocessor_definition name=\"Pulse\" width=\"2\" length=\"3\">\
        <nodes/><group><components><c type=\"48\"><object id=\"3\"/></c></components></group></microprocessor_definition>\
        <vp x=\"-2\" y=\"2\"/></o></c>\
        </components></body>\
        <body unique_id=\"13\"><local_transform 02=\"0\" 30=\"1.5\" 31=\"-0.25\"/><components><c d=\"wheel\"/></components></body>\
        </bodies><logic_node_links/></vehicle>";

    /// A body that is nowhere is where its vehicle is.
    #[test]
    fn a_matrix_of_wild_numbers_is_none() {
        let plan = |matrix: &str| {
            let text = format!("<vehicle><bodies><body unique_id=\"1\"><local_transform {matrix}/><components><c/></components></body></bodies></vehicle>");
            Blueprint::parse(&text).unwrap().bodies[0].local_transform
        };
        assert_eq!(plan("30=\"2.5\"")[12], 2.5);
        for wild in ["31=\"NaN\"", "32=\"3.4028235e38\"", "11=\"-3.4e38\"", "30=\"inf\""] {
            assert_eq!(plan(wild), IDENTITY, "{wild}");
        }
    }

    #[test]
    fn a_vehicle_gives_its_bodies_and_where_their_components_are() {
        let v = Blueprint::parse(SMALL).unwrap();
        assert!(!v.is_static);
        assert_eq!((v.bodies.len(), v.components()), (2, 5));
        let body = &v.bodies[0];
        assert_eq!((body.unique_id, body.local_transform), (12, IDENTITY));
        // What is left out is the default: a block, not mirrored, at the
        // origin, turned the default way.
        let block = ComponentPlan { definition: "01_block".into(), custom_name: None, mirror: 0, position: [0; 3], rotation: DEFAULT_ROTATION, chip: None };
        assert_eq!(body.components[0], block);
        assert_eq!((&*body.components[1].definition, body.components[1].mirror), ("wheel", 2));
        assert_eq!((body.components[1].position, body.components[1].rotation), ([1, 3, 8], DEFAULT_ROTATION));
        assert_eq!((body.components[2].position, body.components[2].rotation), ([0, 5, -1], [1, 0, 0, 0, 1, 0, 0, 0, 1]));
        assert_eq!(body.components[2].custom_name.as_deref(), Some("Driver"));
        // A microprocessor has a size of its own; what it is made of inside
        // are no components of the body.
        assert_eq!((body.components[3].chip, body.components[3].position), (Some([2, 3]), [-2, 2, 0]));
        assert_eq!(body.components.len(), 4);
        let chip = v.chip(0, 3).unwrap();
        assert_eq!((v.chips.len(), chip.width, chip.length, chip.root.components.len(), chip.root.components[0].kind), (1, 2, 3, 1, 48));
        assert!(v.chip(0, 2).is_none() && v.chip(1, 0).is_none());
        // The same name is kept once.
        assert!(Arc::ptr_eq(&body.components[1].definition, &v.bodies[1].components[0].definition));
        // The second body is moved within the vehicle.
        assert_eq!(v.bodies[1].unique_id, 13);
        assert_eq!(v.bodies[1].local_transform[12..], [1.5, -0.25, 0.0, 1.0]);
    }

    /// A long document read side by side ([`side_by_side`]) is read as one
    /// reading reads it: the same plan, each name kept once, and the error
    /// of the first element that has one.
    #[test]
    fn a_long_document_reads_alike_side_by_side() {
        let part = "<c d=\"wheel\"><o wheel_size=\"2\" hold_duration=\"3\"><vp x=\"1\"/></o></c>\
                    <c d=\"seat\"><o hotkey_0=\"1\" m_fov_x=\"0.5\" property_ammo_type=\"2\" sensitivity=\"0.4\"><trim_x_display value=\"0.5\"/><vp y=\"5\"/></o></c>\
                    <c d=\"microprocessor\"><o><microprocessor_definition width=\"2\" length=\"3\"><nodes/></microprocessor_definition><vp x=\"-2\"/></o></c><c/>";
        let body = |id: u32, n: usize| format!("<body unique_id=\"{id}\"><local_transform 30=\"{id}\"/><components>{}</components></body>", part.repeat(n));
        let text = format!(
            "<vehicle is_static=\"true\"><bodies>{}{}{}</bodies><logic_node_links><logic_node_link type=\"4\"><voxel_pos_0 y=\"1\"/></logic_node_link></logic_node_links></vehicle>",
            body(1, 2500),
            body(2, 10),
            body(3, 1500)
        );
        let alone = Blueprint::parse(&text).unwrap();
        let _reading = crate::par::reading();
        crate::par::set_limit(8);
        let together = Blueprint::parse(&text).unwrap();
        // An element in the middle of the second body that is no number.
        let at = text.match_indices("<vp y=\"5\"/>").nth(2503).unwrap().0;
        let broken = format!("{}<vp y=\"x\"/>{}", &text[..at], &text[at + "<vp y=\"5\"/>".len()..]);
        let broken_together = Blueprint::parse(&broken);
        crate::par::set_limit(0);
        assert_eq!(together, alone);
        assert_eq!(alone.components(), 4 * 4010);
        assert!(Arc::ptr_eq(&together.bodies[0].components[0].definition, &together.bodies[2].components[4].definition));
        assert_eq!(broken_together, Blueprint::parse(&broken));
    }

    #[test]
    fn what_is_set_on_the_parts_that_drive_is_read() {
        let v = Blueprint::parse(
            "<vehicle><bodies><body><components>\
             <c d=\"wheel\"><o stiffness_factor=\"0.8\" damping_factor=\"0.4\" tire_type=\"0\" wheel_size=\"2\" double_wheel=\"true\" grip_factor=\"x\"/></c>\
             <c/>\
             <c d=\"seat\"><o hotkey_0=\"1\" hotkey_2=\"1\" hotkey_3=\"7\" hotkey_47=\"1\" hotkey_48=\"1\" hotkey_0_label=\"Horn\" control_mode_3=\"1\" trigger=\"1\">\
             <trim_x_display text=\"0\"/><trim_w_display text=\"0.95\" value=\"0.95\"/><axis_sensitivity x=\"0.15\" y=\"1\"/></o></c>\
             <c d=\"propeller\"><o blade_count=\"6\" blade_pitch=\"-1\"/></c>\
             <c d=\"gearbox\"><o gear_ratio_1=\"3\" gear_ratio_2=\"5\"/></c>\
             <c d=\"engine\"><o max_force_scale=\"1\" rps_limit=\"8\"/></c>\
             </components></body></bodies></vehicle>",
        )
        .unwrap();
        assert_eq!(v.drives.len(), 5);
        let wheel = v.drive(0, 0);
        assert_eq!((wheel.stiffness_factor, wheel.damping_factor, wheel.tire_type, wheel.wheel_size), (Some(0.8), Some(0.4), Some(0), Some(2.0)));
        // What is left out, or is no number, is not stated.
        assert_eq!((wheel.double_wheel, wheel.grip_factor, wheel.tyre_pressure), (true, None, None));
        assert_eq!(v.drive(0, 1), DriveSettings { body: 0, component: 1, ..DriveSettings::default() });
        let seat = v.drive(0, 2);
        // Hotkeys 1, 3 and 48 push; hotkey 4 neither pushes nor toggles;
        // the fourth axis adds up; of the sensitivities that are left out
        // each is the original's default 0.1 (`sub_1400E3560`).
        assert_eq!((seat.hotkey_push, seat.hotkey_off, seat.integrating, seat.trigger), (1 | 1 << 2 | 1 << 47, 1 << 3, 1 << 3, 1));
        assert_eq!((seat.trims, seat.axis_sensitivity), ([0.0, 0.0, 0.0, 0.95], Some([0.15, 1.0, 0.1, 0.1])));
        // The players' Mi-2: its pilot's W/S at 0.1 is left out of the
        // document; it is not 0 (W did nothing).
        let mi2 = Blueprint::parse(
            "<vehicle><bodies><body><components><c d=\"seat_compact\"><o><axis_sensitivity x=\"0.12\" z=\"0.15\" w=\"0.12\"/></o></c>\
             <c d=\"seat_compact\"><o><axis_sensitivity x=\"0.2\" y=\"nothing\"/></o></c></components></body></bodies></vehicle>",
        )
        .unwrap();
        assert_eq!(mi2.drive(0, 0).axis_sensitivity, Some([0.12, 0.1, 0.15, 0.12]));
        assert_eq!(mi2.drive(0, 1).axis_sensitivity, Some([0.2, 0.0, 0.1, 0.1]));
        let propeller = v.drive(0, 3);
        assert_eq!((propeller.blade_count, propeller.blade_pitch), (Some(6), Some(-1.0)));
        assert_eq!((v.drive(0, 4).gear_ratios, v.drive(0, 5).max_force_scale, v.drive(0, 5).rps_limit), ([Some(3), Some(5)], Some(1.0), Some(8.0)));
        assert_eq!(v.drive(0, 5).engine_temp, None);
        let saved = Blueprint::parse("<vehicle><bodies><body><components><c d=\"engine\"><o temp=\"41.5\"/></c></components></body></bodies></vehicle>").unwrap();
        assert_eq!(saved.drive(0, 0).engine_temp, Some(41.5));
    }

    #[test]
    fn a_component_is_mirrored_first_and_turned_then() {
        let mut c = ComponentPlan { definition: "x".into(), custom_name: None, mirror: 0, position: [1, 3, 8], rotation: DEFAULT_ROTATION, chip: None };
        // The default way: the definition's x points along the body's z,
        // its y against x and its z down.
        assert_eq!(c.place([1, 0, 0]), [1, 3, 9]);
        assert_eq!(c.place([0, 1, 0]), [0, 3, 8]);
        assert_eq!(c.place([0, 0, 1]), [1, 2, 8]);
        assert_eq!(c.place_point([0.0, 0.5, -0.25]), [0.25 - 0.5, 0.75 + 0.25, 2.0]);
        // Mirrored in its own y: what pointed against x points along it.
        c.mirror = 2;
        assert_eq!(c.place([0, 1, 0]), [2, 3, 8]);
        assert_eq!(c.place([1, 0, 1]), [1, 2, 9]);
        assert_eq!(c.place_point([0.0, 0.5, -0.25]), [0.25 + 0.5, 0.75 + 0.25, 2.0]);
        // The numbers of a rotation are the images of x, y and z in turn.
        c = ComponentPlan { rotation: [0, 0, 1, 0, 1, 0, -1, 0, 0], mirror: 5, position: [0; 3], ..c };
        assert_eq!(c.place([1, 0, 0]), [0, 0, -1]);
        assert_eq!(c.place([0, 1, 0]), [0, 1, 0]);
        assert_eq!(c.place([0, 0, 1]), [1, 0, 0]);
        // Any numbers a document may state are taken, and wrap.
        c = ComponentPlan { rotation: [i32::MAX; 9], position: [i32::MAX, i32::MIN, 1], ..c };
        assert_eq!(c.place([i32::MIN, 0, 1]), [i32::MIN, i32::MIN + 1, 2]);
        assert_eq!((c.turn([0, 1, 0]), next_cell([i32::MAX; 3], [1, 0, -1])), ([i32::MAX; 3], [i32::MIN, i32::MAX, i32::MAX - 1]));
    }

    #[test]
    fn what_is_not_a_vehicle_is_refused_with_a_reason() {
        let refused = |text: &str| Blueprint::parse(text).unwrap_err();
        assert_eq!(refused("<definition/>"), "the root element is <definition>, not <vehicle>");
        assert_eq!(refused("<vehicle/>"), "the vehicle has no <bodies>");
        assert_eq!(refused("<vehicle><bodies/></vehicle>"), "the vehicle has no bodies");
        assert_eq!(refused("<vehicle><bodies><body>"), "the document ends with <body> still open");
        let with = |inner: &str| format!("<vehicle><bodies><body><components>{inner}</components></body></bodies></vehicle>");
        assert_eq!(
            refused(&with("<c><o r=\"1,0,0\"/></c>")),
            "a component has the rotation \"1,0,0\", which is not nine numbers"
        );
        assert_eq!(refused(&with("<c t=\"x\"/>")), "<c> has t=\"x\", which is not a number");
        assert_eq!(refused(&with("<c><o><vp x=\"far\"/></o></c>")), "<vp> has x=\"far\", which is not a number");
        assert_eq!(
            refused("<vehicle><bodies><body><local_transform a=\"1\"/></body></bodies></vehicle>"),
            "a body's local_transform has an attribute \"a\""
        );
    }
}
