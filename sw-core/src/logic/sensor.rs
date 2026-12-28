//! The class-16 sensors that look at the world beyond the vehicle's own
//! body: what a ray meets, the time of day, the weather, other vehicles
//! for a radar, characters, transponders, laser spots.
//!
//! `reference/notes/world_sensors.md` is the reading of the original this
//! follows, section by section; each sensor's tick below names its
//! section. The world is asked through [`Sensing`], which whoever ticks the
//! logic gives along with the body's frame: the server gives one over its
//! physics (`sw-server/src/sensing.rs`), [`Quiet`] is a world with
//! nothing in it - no ground, no water, no weather, nobody.
//!
//! Every sensor looks every tick, as the original's do, its vehicle at rest
//! or not: what a ray meets moves while the sensor stands. A radar goes
//! through the world's one list of the bodies there are
//! ([`Sensing::targets`]), collected once a tick for all radars.
//!
//! What was not confirmed from the note or the code is in a named
//! constant or said in a comment marked `UNVERIFIED`.

use super::gate::{angle, clean, Gate, CEILING, EAST_END, TURN};
use crate::blueprint::GateSettings;
use crate::chip::Composite;
use crate::definition::ComponentDefinition;
use crate::drive::{add, dot, length, scale, sub, turned, BodyFrame, V3};

/// The types of this module (`logic_gate_type`).
pub mod types {
    pub const DISTANCE: u8 = 23;
    pub const TORQUE_ADD: u8 = 24;
    pub const TORQUE_METER: u8 = 25;
    pub const HUMIDITY: u8 = 39;
    pub const RAIN: u8 = 40;
    pub const WIND: u8 = 41;
    pub const CLOCK: u8 = 42;
    pub const PLAYER: u8 = 47;
    pub const LASER_POINT: u8 = 48;
    pub const RADAR: u8 = 50;
    pub const TEMPERATURE: u8 = 53;
    pub const TRANSPONDER: u8 = 54;
    pub const LOCATOR: u8 = 55;
    pub const RADAR_DETECTOR: u8 = 56;
    pub const IMPACT: u8 = 57;
    pub const RADIATION: u8 = 59;
    pub const PHYSICS: u8 = 61;
    pub const ASTRONOMY: u8 = 62;
}
use types::*;

/// Whether a type is one of this module's: it looks at the world, and
/// works only when given a body's frame and a world.
pub fn is_world_sensor(gate_type: u32) -> bool {
    matches!(gate_type, 23 | 39..=42 | 47 | 48 | 50 | 53..=57 | 59 | 61 | 62)
}

/// Definition flags (`def.flags`) of a distance sensor: the laser's range
/// and wavelength, and the pivot of its composite input.
pub const FLAG_LASER: u64 = 0x800_0000;
pub const FLAG_PIVOT: u64 = 0x4_0000;

/// `M_def` (def+1920) of the distance sensors' frame is `diag(sx, sy,
/// sz)`, the definition's mirror signs (`sub_1402305F0`, 0x140230C70; see
/// `signal::camera_turn`): the ray's direction is `C * diag(s) * P * y`.
/// Its start `C * constraint_pos_parent` is of the mirrored definition
/// copy, whose `constraint_pos_parent` is the stated one times the signs
/// (`sub_1402380A0`, 0x14023813C..0x1402381F7).
/// The laser's pivot (0x1402D83BC..0x1402D8494): `F = X * M_def * P`
/// with `P = sub_1400C9F60(rx = -pivot[1] pi/4, 0, rz = -pivot[0] pi/4)`,
/// which is `Rz * Ry * Rx` (column-major): a turn about the component's x
/// by `-pivot[1] * pi/4` first, then about its z by `-pivot[0] * pi/4`.
const PIVOT_TURN: f32 = std::f32::consts::FRAC_PI_4;

/// The time of the world, as the clock sensor and the weather read it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Clock {
    /// Ticks since midnight (CL+8), of `day_ticks` (`3600 * day_length`).
    pub time_of_day: u32,
    pub day_ticks: u32,
    /// Ticks since the world began (CL+4).
    pub elapsed: u32,
}

impl Default for Clock {
    /// Noon of a day of the default 30 minutes.
    fn default() -> Clock {
        Clock { time_of_day: 54000, day_ticks: 108000, elapsed: 0 }
    }
}

/// What a ray met.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    pub distance: f64,
    /// The vehicle it met; `None` for the ground.
    pub vehicle: Option<u32>,
}

/// How a radar holds the hits of its line of sight to a target
/// ([`Sensing::sees`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sight {
    /// A segment that meets nothing at all: the class-16 radar (type 50,
    /// `sub_1402D7680` case 0x32) takes the target as hidden
    /// (`sub_1400F4BF0` returns 0 for no hit and the candidate is
    /// dropped), the advanced radar (class 56, `sub_1402CCBE0`) as seen:
    /// it does not look at the return, only walks the hits, and takes a
    /// target whose walk ends without a verdict.
    pub unhit: bool,
    /// Another body of the target's own vehicle in the way: the advanced
    /// radar passes it (a hit whose owner has the target owner's vehicle
    /// id goes on to the next hit), the class-16 radar takes it as in the
    /// way (it passes only owners with the radar's own vehicle id).
    pub pass_target_vehicle: bool,
}

impl Sight {
    /// Type 50 (`sub_1402D7680` case 0x32).
    pub const RADAR: Sight = Sight { unhit: false, pass_target_vehicle: false };
    /// Class 56 (`sub_1402CCBE0`).
    pub const ADVANCED: Sight = Sight { unhit: true, pass_target_vehicle: true };
}

/// A body a radar can see: every rigid body with mass of the world's
/// scene (`sub_140722490` over its object lists) whose owner record
/// (`obj+192`) is not of kind 3, 5, 7 or 11: here a vehicle's pieces and
/// its parts' bodies of kind 1 (a fixed piece has no mass), and people on
/// foot. `vehicle` 0 is a body of no vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    pub vehicle: u32,
    /// The body's own key (`space::BodyId::key`): the physics object a
    /// radar's ray is held against.
    pub key: u64,
    /// Its centre of mass, in the world.
    pub centre: [f64; 3],
    pub mass: f32,
    /// Whether its box in the world reaches below -1 m (a sonar's radar
    /// asks it) and above 1 m.
    pub under: bool,
    pub over: bool,
}

impl Target {
    /// The heights [`Target::under`] and [`Target::over`] go by.
    pub const REACH: [f64; 2] = [-1.0, 1.0];

    /// Whether a box from `low` to `high` reaches below and above those.
    pub fn reaching(low: f64, high: f64) -> (bool, bool) {
        (low < Target::REACH[0], high > Target::REACH[1])
    }

    /// A chaff cloud as a radar's candidate: no object (`key` 0, which no
    /// body's key is) and no owner, its box 5 m below and above it (the
    /// candidate walks of `sub_1402CCBE0` and of `sub_1402D7680` case
    /// 0x32 take `pos.y - 5` and `pos.y + 5` for a candidate without an
    /// object).
    pub fn chaff(at: [f64; 3]) -> Target {
        let (under, over) = Target::reaching(at[1] - 5.0, at[1] + 5.0);
        Target { vehicle: 0, key: 0, centre: at, mass: 0.0, under, over }
    }
}

/// One acoustic source in the manager's list at `+768` (v1.15.33; the
/// list is cleared by `sub_14073B600`): an explosion of this tick, then
/// what every vehicle's step A puts there (`sub_140422860`,
/// [`super::Logic::acoustic_sources`]). The class-57 sonars listen to it
/// in step B ([`super::sonar`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SonarSource {
    pub at: [f64; 3],
    pub strength: f32,
}

/// A vehicle that is not loaded (record `V+12` other than 2, `V+210`
/// `is_static` off), as the manager's list `+744` holds it: made anew
/// every session tick (`sub_140702510`) of every record. An advanced
/// radar and a sonar's ping get it as a thing without a body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Unloaded {
    /// The record's place (`V+112`).
    pub at: [f64; 3],
    /// The square of its box's diagonal times 100: what stands for a mass.
    pub size: f32,
}

impl Unloaded {
    /// Of a record with this box (`V+232`, min then max, in the vehicle's
    /// own frame).
    pub fn new(at: [f64; 3], bounds: [f64; 6]) -> Unloaded {
        let d = [0, 1, 2].map(|k| bounds[k + 3] - bounds[k]);
        Unloaded { at, size: (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) as f32 * 100.0 }
    }
}

/// Where a laser distance sensor's beam ends (the original's list M+80).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LaserSpot {
    pub at: [f64; 3],
    pub wavelength: i32,
    pub infrared: bool,
}

/// The weather's noise field at a place (`world_sensors.md` 2.4): warmth,
/// rain, fog, wind direction (radians) and wind strength, 0 to 1 but the
/// direction.
pub type Field = [f32; 5];

/// A field with no weather in it, middling warm: what a world that has no
/// weather of its own answers. UNVERIFIED as a stand-in: the server has
/// neither the noise textures nor storms.
pub const CALM: Field = [0.5, 0.0, 0.0, 0.0, 0.0];

/// What the sensors ask of the world. Every method has the answer of a
/// world with nothing in it; the server's world overrides them.
pub trait Sensing {
    /// The id of the vehicle that is ticked.
    fn vehicle(&self) -> u32 {
        0
    }
    fn clock(&self) -> Clock {
        Clock::default()
    }
    /// How many ticks the world's clock goes on in one tick (CL+0): 1, or
    /// 400 while everybody sleeps.
    fn clock_rate(&self) -> u32 {
        1
    }
    /// The noise field of the weather at a place (2.4).
    fn weather_field(&self, _x: f64, _z: f64) -> Field {
        CALM
    }
    /// The field with the menu's overrides put in (2.3): what the
    /// humidity, rain and wind sensors and the wind on a body go by.
    fn weather_here(&self, x: f64, z: f64) -> Field {
        self.weather_field(x, z)
    }
    /// The wind at a place, m/s in the world (2.6, without shelter).
    fn wind(&self, at: [f64; 3]) -> V3 {
        weather(self.weather_here(at[0], at[2]), at[1]).wind
    }
    /// How high the sea stands at a place.
    fn water_height(&self, _x: f64, _z: f64) -> f64 {
        f64::NEG_INFINITY
    }
    /// The world's rail junction a type-46 gate switches: the nearest node
    /// of three links or more within `radius` (`sub_1401AF390`,
    /// [`crate::rail::Rails::nearest_junction`]).
    fn rail_junction(&self, _at: [f64; 3], _radius: f32) -> Option<u32> {
        None
    }
    /// The first thing a ray from `from` along `direction` (one long)
    /// meets within `length` metres, the ticked vehicle passed through.
    fn ray(&self, _from: [f64; 3], _direction: [f64; 3], _length: f64) -> Option<Hit> {
        None
    }
    /// How far from `from` the first thing on the way to `to` is, the
    /// ticked vehicle met as well (`sub_1401053D0`, group 127, mask 255).
    fn nearest(&self, _from: [f64; 3], _to: [f64; 3]) -> Option<f64> {
        None
    }
    /// Where the segment from `from` to `to` first meets something, as the
    /// distance sensors look (0x140105980, group 127, mask 255): the
    /// ground and every vehicle, the sensor's own too; never the sea, which
    /// is no body, nor a remote player, whose bodies on the host are without
    /// contact response. Here, without every hit: what [`Sensing::ray`]
    /// meets.
    fn meets(&self, from: [f64; 3], to: [f64; 3]) -> Option<[f64; 3]> {
        let d = [0, 1, 2].map(|k| to[k] - from[k]);
        let length = apart(to, from);
        if !(length > 0.0) {
            return None;
        }
        self.ray(from, d.map(|v| v / length), length).map(|hit| [0, 1, 2].map(|k| from[k] + d[k] / length * hit.distance))
    }
    /// The same past the body `on` of the ticked vehicle's document (a
    /// camera's own, 0x1402C99E0): the first place, or with `last` the
    /// last along the segment.
    fn meets_past(&self, _on: u32, from: [f64; 3], to: [f64; 3], _last: bool) -> Option<[f64; 3]> {
        self.meets(from, to)
    }
    /// Whether anything at all stands in the segment, as the laser point
    /// sensors look (0x1401053D0, Bullet's closest hit of group 127 and mask
    /// 255): people too.
    fn hides(&self, from: [f64; 3], to: [f64; 3]) -> bool {
        self.meets(from, to).is_some()
    }
    /// What reactors and fires add to the temperature of a place in one of
    /// this vehicle's compartments, or in none
    /// ([`crate::hazards::Hazards::heat`]).
    fn heat(&self, _at: [f64; 3], _room: Option<u32>) -> (f32, f32) {
        (0.0, 0.0)
    }
    /// The temperature a part reads around it (v1.15.33 0x140278100), in a
    /// compartment of the temperature given or in none.
    fn ambient(&self, at: [f64; 3], room: Option<(u32, f32)>) -> f32 {
        let base = room.map_or_else(|| temperature(self.weather_field(at[0], at[2]), self.water_height(at[0], at[2]), at), |(_, t)| t);
        crate::hazards::heated(base, self.heat(at, room.map(|(index, _)| index)))
    }
    /// The radiation at a place (3.3), outside any compartment.
    fn radiation(&self, at: [f64; 3]) -> f32 {
        self.radiation_in(at, None)
    }
    /// The same in a compartment, which has its own
    /// ([`crate::hazards::Hazards::radiation`]).
    fn radiation_in(&self, _at: [f64; 3], _room: Option<(u32, f32)>) -> f32 {
        0.0
    }
    /// Radiation put at a place (`sub_140277AD0`, v1.15.33).
    fn contaminate(&self, _at: [f64; 3], _amount: f32) {}
    /// The oil on the sea at a place (`sub_1402788F0`, v1.15.33;
    /// [`crate::oil_spill::OilSpill::at`]).
    fn oil_spill(&self, _at: [f64; 3]) -> f32 {
        0.0
    }
    /// How foul the air is at a place, 0..1 ([`crate::volcano::smoke_at`]).
    fn smoke(&self, _at: [f64; 3]) -> f32 {
        0.0
    }
    /// The vehicle lets oil out onto the sea there, or takes it in when
    /// `amount` is below 0 (`sub_140278B00`, v1.15.33;
    /// [`crate::oil_spill::OilSpill::add`]).
    fn spill_oil(&self, _at: [f64; 3], _amount: f32) {}
    /// The bodies a radar can see, collected this tick.
    fn targets(&self) -> &[Target] {
        &[]
    }
    /// Every body an active sonar's ping can come back from
    /// (`sub_140326670` over six of the scene's lists: boxes, capsules,
    /// compounds, convex meshes, cylinders, spheres), but a seated
    /// character's: `mass` as its object has it, `vehicle` 0 for one whose
    /// owner is not of kind 1. Asked for only when a sonar pings.
    fn sonar_targets(&self, _each: &mut dyn FnMut(&Target)) {}
    /// How low the world box of a body [`Sensing::sonar_targets`] told of
    /// reaches now; `None` when it is gone.
    fn body_low(&self, _key: u64) -> Option<f64> {
        None
    }
    /// Whether nothing stands between a sonar and what it hears: every
    /// thing the segment meets (`sub_140105570`, group 127, mask 255) has
    /// an owner of a kind other than 0 - vehicles, characters and loose
    /// objects do not stand in the way, the ground does. Here, without
    /// every hit: the first one.
    fn sonar_path_clear(&self, from: [f64; 3], to: [f64; 3]) -> bool {
        let d = [0, 1, 2].map(|k| to[k] - from[k]);
        let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if !(length > 0.0) {
            return true;
        }
        self.ray(from, d.map(|v| v / length), length).map_or(true, |hit| hit.vehicle.is_some())
    }
    /// The world's chaff clouds (the manager's list `+248`, made by event
    /// 118): what the radars take as candidates besides the bodies.
    fn chaff(&self) -> &[crate::world_fire::Chaff] {
        &[]
    }
    /// Whether a radar at `from` has a line of sight to `target`: every
    /// hit of the segment to its centre of mass (`sub_1400F4BF0`, group
    /// 127, mask 255, nearest first) is walked; the target itself or its
    /// owner seen ends it seen, anything without an owner (the ground)
    /// ends it hidden, the radar's own vehicle is passed. What the two
    /// kinds of radar do beyond that differs ([`Sight`]). Here, without
    /// every hit: the first one the vehicle's own bodies let through.
    fn sees(&self, from: [f64; 3], target: &Target, sight: Sight) -> bool {
        let d = [0, 1, 2].map(|k| target.centre[k] - from[k]);
        let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if !(length > 0.0) {
            return sight.unhit;
        }
        match self.ray(from, d.map(|v| v / length), length) {
            None => sight.unhit,
            Some(hit) => hit.vehicle == Some(target.vehicle),
        }
    }
    /// Where the players are, as the monitors go by.
    fn people(&self) -> &[[f64; 3]] {
        &[]
    }
    /// Whom a radio heard as the radios were last matched, for the voice
    /// that comes with it.
    fn heard(&self, _key: super::signal::RadioKey) -> Option<super::signal::Heard> {
        None
    }
    /// What is said in the world.
    fn said(&self) -> &super::audio::Said {
        &super::audio::SILENCE
    }
    /// A radio's audio input as the vehicle's tick left it, for the board
    /// to have on the air next tick ([`super::audio::Said::on_air`]).
    fn put_voice(&self, _radio: super::signal::RadioKey, _voice: super::audio::Voice) {}
    /// A picture that comes in by an end is looked at, for the world to
    /// hand to whom it comes from ([`super::screens`]).
    fn put_wish(&self, _wish: super::screens::Wish) {}
    /// The vehicles that are not loaded (the manager's list `+744`).
    fn unloaded(&self) -> &[Unloaded] {
        &[]
    }
    /// The characters the player sensors count.
    fn persons(&self) -> &[Person] {
        &[]
    }
    /// Acoustic sources collected from every vehicle's step A this tick.
    fn sonar_sources(&self) -> &[SonarSource] {
        &[]
    }
    /// The ids of the world's fish within `radius` of a place, in the
    /// manager's order (the wildlife manager's vt+0, `sub_140499F50`;
    /// [`crate::fish::Wildlife::near`]).
    fn fish_near(&self, _at: [f64; 3], _radius: f32) -> Vec<u32> {
        Vec::new()
    }
    /// Where a fish is (vt+8, `sub_14049A080`).
    fn fish_position(&self, _id: u32) -> Option<[f64; 3]> {
        None
    }
    /// Where the active transponders were last tick.
    fn transponders(&self) -> &[[f64; 3]] {
        &[]
    }
    /// The laser spots of this tick, for the laser point sensors at its
    /// end ([`Gate::look_late`]).
    fn laser_spots(&self) -> &[LaserSpot] {
        &[]
    }
    /// A laser spot for the laser point sensors.
    fn put_laser_spot(&self, _spot: LaserSpot) {}
    /// An active transponder, for the locators of next tick.
    fn put_transponder(&self, _at: [f64; 3]) {}
    /// A radar reports a vehicle: its radar detectors go on next tick.
    fn radar_contact(&self, _vehicle: u32) {}
    /// Whether a radar reported the ticked vehicle last tick.
    fn pinged(&self) -> bool {
        false
    }
    /// A radio's record, for the board to match once every vehicle has
    /// ticked ([`super::signal::match_radios`]).
    fn put_radio(&self, _record: super::signal::RadioRecord) {}
}

/// A character as a player sensor counts it (0x140630780).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Person {
    /// Its object's type: 0 a player, 1 an NPC, 2 a creature.
    pub kind: u8,
    /// Where it is (`+104`).
    pub at: [f64; 3],
    /// The closed air volume its head is in (`+1568..+1576`): the vehicle
    /// and which of its compartments. `None` in the open.
    pub room: Option<(u32, u32)>,
}

/// A world with nothing in it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Quiet;

impl Sensing for Quiet {}

/// What a sensor is, from its definition and what its vehicle states.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Setup {
    /// `logic_gate_subtype`: a radar's kind.
    pub subtype: u8,
    /// A laser distance sensor, and one that pivots.
    pub laser: bool,
    pub pivot: bool,
    /// `constraint_pos_parent` (def+784): where a distance sensor's ray
    /// starts, from the component's origin along its axes.
    pub offset: V3,
    /// `radar_range`.
    pub range: f32,
    /// `radar_fov` as stated.
    pub radar_fov: f32,
    pub infrared: bool,
    /// A player sensor's `sensor_type`, `sensor_mode`, `sensor_radius`.
    pub kind: u8,
    pub mode: u8,
    pub radius: f32,
    /// `impact_sensor_threshold`.
    pub threshold: f32,
    /// The centre of mass of the body it is on, from the origin of the
    /// vehicle's grid ([`Gate::set_centre`]).
    pub centre: V3,
    /// The Cv bound by sub_1402D5EC0, if a temperature probe, a player
    /// sensor or a radiation detector samples a closed room.
    pub compartment: Option<u32>,
    /// That room and its temperature, or for a radiation detector its
    /// radiation, at this component's step B.
    pub room: Option<(u32, f32)>,
}

impl Setup {
    pub(super) fn of(s: &GateSettings) -> Setup {
        Setup {
            subtype: 0,
            laser: false,
            pivot: false,
            offset: [0.0; 3],
            range: 0.0,
            radar_fov: s.radar_fov,
            infrared: s.is_infrared,
            kind: s.sensor_type.min(255) as u8,
            mode: s.sensor_mode.min(255) as u8,
            radius: s.sensor_radius,
            threshold: s.impact_sensor_threshold.unwrap_or(1.0),
            centre: [0.0; 3],
            compartment: None,
            room: None,
        }
    }
}

/// Where a component is in the world and how it is turned: its axes as
/// built, not mirrored.
struct Place {
    /// From the body's point to the component's origin, in the world.
    rel: V3,
    at: [f64; 3],
    axes: [V3; 3],
}

impl Gate {
    /// Takes what the sensors need from the component's definition and
    /// what its vehicle states (`stated`, or the reader's defaults).
    pub fn fit(&mut self, definition: &ComponentDefinition, stated: Option<&GateSettings>) {
        let unstated = GateSettings::unstated(0, 0);
        let mut setup = Setup::of(stated.unwrap_or(&unstated));
        setup.subtype = definition.logic_gate_subtype.min(255) as u8;
        setup.laser = definition.flags & FLAG_LASER != 0;
        setup.pivot = definition.flags & FLAG_PIVOT != 0;
        setup.offset = definition.drive.constraint_pos_parent;
        setup.range = definition.radar_range;
        self.sensor = setup;
        if self.gate_type == TEMPERATURE {
            // The blend starts at 20 degrees.
            self.memory = [20.0, 20.0, 20.0, 0.0];
        }
    }

    /// Where the centre of mass of its body is in the grid (the weighing's
    /// `BodyMass::centre`): what the humidity and rain sensors sample at.
    pub fn set_centre(&mut self, centre: V3) {
        self.sensor.centre = centre;
    }

    fn place(&self, frame: &BodyFrame) -> Place {
        let m = &self.mount;
        let rel = frame.turn(m.position);
        Place { rel, at: frame.point(rel), axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|a| frame.turn(m.turn(a))) }
    }

    /// A component axis in the world with its mirroring (`dir(a)`).
    fn mirrored_axis(&self, frame: &BodyFrame, axis: usize) -> V3 {
        let mut a = [0.0; 3];
        a[axis] = self.mount.signs()[axis];
        frame.turn(self.mount.turn(a))
    }

    /// One tick of a sensor of this module. `b` and `n` are the gate's
    /// on/off and number slots, `composites` the vehicle's.
    pub(super) fn look(&mut self, frame: &BodyFrame, world: &dyn Sensing, b: &mut [bool; 4], n: &mut [f32; 7], composites: &mut [Composite]) {
        let out = self.composites as usize + 1;
        match self.gate_type {
            // 1.2: the time of day, 0 at midnight and 0.5 at noon.
            CLOCK => {
                let c = world.clock();
                n[3] = clean(c.time_of_day as f32 / c.day_ticks as f32);
            }
            // 2.5: at the translation of the body's transform (`a5+0x78`,
            // 0x1402D8F14), its centre of mass (components sit at `B *
            // (0.25 voxel - com)`); the frame's point is the origin of the
            // vehicle's grid.
            HUMIDITY | RAIN => {
                let at = frame.point(frame.turn(self.sensor.centre));
                let w = weather(world.weather_here(at[0], at[2]), at[1]);
                n[3] = clean(if self.gate_type == HUMIDITY { w.fog } else { w.rain });
            }
            WIND => self.wind(frame, world, n),
            TEMPERATURE => {
                let at = self.place(frame).at;
                if world.clock().elapsed & 0xF == 0 {
                    self.blend_set(world.ambient(at, self.sensor.room));
                }
                self.blend_update();
                n[3] = clean(self.memory[0]);
            }
            RADIATION => n[3] = clean(world.radiation_in(self.place(frame).at, self.sensor.room)),
            ASTRONOMY => {
                if let Some(c) = composites.get_mut(out) {
                    self.astronomy(frame, c);
                }
            }
            PHYSICS => {
                if let Some(c) = composites.get_mut(out) {
                    self.physics(frame, c);
                }
            }
            DISTANCE => {
                let pivot = composites.get(self.composites as usize).map(|c| c.numbers);
                self.distance(frame, world, b, n, pivot.map(|p| [p[0], p[1]]));
            }
            RADAR => self.radar(frame, world, n, b, composites.get_mut(out)),
            PLAYER => {
                let count = self.people(frame, world);
                n[3] = count as f32;
                b[2] = count != 0;
            }
            // 6.2: no output; it is there for the locators of next tick.
            // It sends only with electricity (0x1402DACBB).
            TRANSPONDER => {
                self.input_bool_1_val = b[0];
                if b[0] && self.powered {
                    world.put_transponder(self.place(frame).at);
                }
            }
            LOCATOR => self.locator(frame, world, b),
            // 6.3: a pulse of one tick when a radar reported the vehicle.
            RADAR_DETECTOR => b[2] = world.pinged(),
            // 6.4.
            IMPACT => {
                let v = frame.velocity_at(self.place(frame).rel);
                let dv = length(sub(v, [self.memory[0], self.memory[1], self.memory[2]]));
                self.memory[..3].copy_from_slice(&v);
                self.count = (self.count + 1).min(36000);
                b[2] = self.count > 60 && dv > self.sensor.threshold;
            }
            _ => {}
        }
    }

    /// 2.7.
    fn wind(&mut self, frame: &BodyFrame, world: &dyn Sensing, n: &mut [f32; 7]) {
        let air = frame.wind(world);
        let p = self.place(frame);
        let felt = sub(air, frame.velocity_at(p.rel));
        let [x, y, z] = p.axes;
        let h = sub(felt, scale(y, dot(felt, y)));
        let speed = length(h);
        n[3] = clean(speed);
        if speed > 0.01 {
            let u = scale(h, 1.0 / speed);
            let mut a = dot(z, u).clamp(-1.0, 1.0).acos();
            if dot(x, u) < 0.0 {
                a = -a;
            }
            a /= TURN;
            self.output_float_val += speed * 0.02;
            if self.output_float_val > TURN {
                self.output_float_val -= TURN;
            }
            let wrap = |mut e: f32| {
                if e < -0.5 {
                    e += 1.0;
                }
                if e > 0.5 {
                    e -= 1.0;
                }
                e
            };
            let e = wrap(a - n[4]);
            let k = (speed / 100.0).clamp(0.0, 1.0);
            n[4] = clean(wrap(n[4] + e * k));
        }
    }

    /// 3.1: the blend toward a new temperature, over 16 ticks.
    fn blend_set(&mut self, v: f32) {
        let [current, target, ..] = self.memory;
        if v != target {
            if (v - target).abs() > 0.1 {
                self.count = 0;
            }
            self.memory = [current, v, current, v - current];
        }
    }

    fn blend_update(&mut self) {
        let [_, target, start, delta] = self.memory;
        if delta.abs() > 0.001 && self.count <= 16 {
            if self.count != 0 {
                self.memory[0] = start + self.count as f32 * delta / 16.0;
            }
            self.count += 1;
        } else {
            self.memory[0] = target;
            self.memory[3] = 0.0;
            self.count = 0;
        }
    }

    /// 1.3.
    fn astronomy(&self, frame: &BodyFrame, c: &mut Composite) {
        let p = self.place(frame);
        let mapped = map(p.at);
        let f = &mut c.numbers;
        f[0] = clean(mapped[0] as f32);
        f[1] = clean(mapped[1] as f32);
        f[2] = clean(mapped[2] as f32);
        f[3..6].copy_from_slice(&euler(p.axes).map(clean));
        for i in 0..3 {
            f[6 + i] = clean(frame.spin[i] / TURN);
        }
        f[9] = clean(self.mirrored_axis(frame, 2)[1].asin() / TURN);
        f[10] = clean(self.mirrored_axis(frame, 0)[1].asin() / TURN);
    }

    /// 5. Without electricity its place reads 0, 0, 0; the rest it gives
    /// all the same (0x1402DB2DE..0x1402DB381).
    fn physics(&self, frame: &BodyFrame, c: &mut Composite) {
        let p = self.place(frame);
        let within = (p.at[1] as f32) < CEILING && p.at[0] < EAST_END;
        let v = frame.velocity_at(p.rel);
        let f = &mut c.numbers;
        let at = if within && self.powered { p.at.map(|v| v as f32) } else { [0.0; 3] };
        f[0..3].copy_from_slice(&at.map(clean));
        f[3..6].copy_from_slice(&euler(p.axes).map(clean));
        for i in 0..3 {
            f[6 + i] = if within { clean(dot(v, self.mirrored_axis(frame, i))) } else { 0.0 };
            f[9 + i] = clean(frame.spin[i] / TURN);
        }
        f[12] = if within { clean(length(v)) } else { 0.0 };
        f[13] = clean(length(frame.spin) / TURN);
        let z = self.mirrored_axis(frame, 2);
        f[14] = clean(z[1].asin() / TURN);
        f[15] = clean(self.mirrored_axis(frame, 0)[1].asin() / TURN);
        f[16] = if within {
            let mut h = [z[0], z[2]];
            if h[0] * h[0] + h[1] * h[1] < 0.001 {
                h = [0.0, 1.0];
            }
            let l = (h[0] * h[0] + h[1] * h[1]).sqrt();
            clean(angle([0.0, 1.0], [h[0] / l, h[1] / l]) / TURN)
        } else {
            0.0
        };
    }

    /// 4.2 (0x14032B9B0 case 0x17): the distance and laser distance
    /// sensors. `pivot` is what the composite input holds on its first two
    /// channels.
    fn distance(&mut self, frame: &BodyFrame, world: &dyn Sensing, b: &mut [bool; 4], n: &mut [f32; 7], pivot: Option<[f32; 2]>) {
        let s = self.sensor;
        // Without electricity it reads as one turned off
        // (0x1402D85A4..0x1402D85B0 -> 0x1402D874B).
        let active = (!s.laser || b[0]) && self.powered;
        let mut turn = [self.memory[0], self.memory[1]];
        if s.pivot {
            if let Some(p) = pivot {
                turn = p.map(|v| v.max(-1.0).min(1.0));
            }
        }
        self.memory[0] = turn[0];
        self.memory[1] = turn[1];
        if !active {
            (self.input_bool_1_val, self.input_bool_2_val) = (false, false);
            n[3] = 0.0;
            self.point = None;
            return;
        }
        self.input_bool_1_val = true;
        let m = self.mount;
        let sign = m.signs();
        let start = frame.point(frame.turn(add(m.position, m.turn(super::signal::mirrored(s.offset, sign)))));
        let mut along = [0.0, 1.0, 0.0];
        if s.pivot {
            // P = Rz(-pivot[0] pi/4) Ry(0) Rx(-pivot[1] pi/4), the
            // right-most first (`sub_1400C9F60`, column-major).
            along = turned(along, [1.0, 0.0, 0.0], -turn[1] * PIVOT_TURN);
            along = turned(along, [0.0, 0.0, 1.0], -turn[0] * PIVOT_TURN);
        }
        let direction = frame.turn(m.turn(super::signal::mirrored(along, sign))).map(f64::from);
        let range: f64 = if s.laser { 4000.0 } else { 500.0 };
        self.input_bool_2_val = false;
        self.point = None;
        n[3] = clean(range as f32);
        if let Some(met) = world.meets(start, [0, 1, 2].map(|i| start[i] + direction[i] * range)) {
            let d = apart(met, start);
            n[3] = clean(d as f32);
            self.input_bool_2_val = true;
            let at = [0, 1, 2].map(|i| met[i] - (met[i] - start[i]) / d * SHORT_OF);
            self.point = Some(at);
            if s.laser {
                world.put_laser_spot(LaserSpot { at, wavelength: (n[0] + 0.5).floor() as i32, infrared: s.infrared });
            }
        }
    }

    /// A distance or radiation sensor with damage 1, in a tick its flicker
    /// lets it work: it gives 0, a laser leaves no spot, and its pivot
    /// stands. Whether that is news.
    pub(super) fn measures_nothing(&mut self, numbers: &mut [f32]) -> bool {
        let out = &mut numbers[self.numbers as usize + 3];
        let before = (self.input_bool_1_val, self.input_bool_2_val, out.to_bits());
        *out = 0.0;
        if self.gate_type == DISTANCE {
            (self.input_bool_1_val, self.input_bool_2_val) = (false, false);
            self.point = None;
        }
        before != (self.input_bool_1_val, self.input_bool_2_val, 0)
    }

    /// 4.3 (0x140330300): the spot of this tick nearest the middle of its
    /// view. The world calls it once every vehicle has ticked, as the
    /// original's step C comes after everybody's step B. Whether its output
    /// changed.
    pub fn look_late(&mut self, frame: &BodyFrame, world: &dyn Sensing, composites: &mut [Composite]) -> bool {
        let Some(range) = self.late.take() else { return false };
        let Some(c) = composites.get_mut(self.composites as usize + 1) else { return false };
        let p = self.place(frame);
        let up = self.mirrored_axis(frame, 1);
        let centre = [0, 1, 2].map(|i| p.at[i] + 0.5 * f64::from(up[i]));
        let wanted = (self.input_float_val[0] + 0.5).floor() as i32;
        let (mut best, mut best_dot) = (None, 0.0f32);
        for spot in if range > 0.0 { world.laser_spots() } else { &[] } {
            if spot.infrared != self.sensor.infrared || spot.wavelength != wanted {
                continue;
            }
            let distance = apart(spot.at, centre);
            if range <= distance as f32 || distance <= 0.0 {
                continue;
            }
            let u = [0, 1, 2].map(|i| ((spot.at[i] - centre[i]) / distance) as f32);
            let q = dot(up, u);
            if q <= 0.5 || q <= best_dot {
                continue;
            }
            // Whatever is between hides it, its own vehicle too; the spot
            // itself lies short of what the beam met.
            if world.hides(centre, spot.at) {
                continue;
            }
            (best, best_dot) = (Some(u), q);
        }
        let before = (c.numbers[0].to_bits(), c.numbers[1].to_bits(), c.bools);
        c.numbers[0] = 0.0;
        c.numbers[1] = 0.0;
        c.bools &= !1;
        if let Some(u) = best {
            c.numbers[0] = dot(u, p.axes[0]) / 0.87758255;
            c.numbers[1] = dot(u, p.axes[2]) / 0.87758255;
            c.bools |= 1;
        }
        before != (c.numbers[0].to_bits(), c.numbers[1].to_bits(), c.bools)
    }

    /// 7: a radar of any kind.
    fn radar(&mut self, frame: &BodyFrame, world: &dyn Sensing, n: &mut [f32; 7], b: &mut [bool; 4], composite: Option<&mut Composite>) {
        let st = self.sensor.subtype;
        let given = [
            n[0].max(0.01).min(if st == 2 { 0.25 } else { 0.125 }),
            n[1].max(-0.5).min(0.5),
            n[2].max(-0.25).min(0.25),
        ];
        self.input_float_val = given;
        let mut composite = composite;
        // Case 0x32 begins by clearing its four number outputs, "Target
        // Found" and its composite output, whatever its subtype
        // (`comp+1024`, `+1080`, `+1136`, `+1192`, `+912`, `+1272`;
        // 0x1402D98AD..), and only then asks for electricity: without
        // it the outputs stay cleared (0x1402D9A4C).
        let clear = |n: &mut [f32; 7], b: &mut [bool; 4], composite: &mut Option<&mut Composite>| {
            n[3..7].fill(0.0);
            b[2] = false;
            if let Some(c) = composite.as_deref_mut() {
                *c = Composite::default();
            }
        };
        if !self.powered {
            clear(n, b, &mut composite);
            self.blanked = true;
            return;
        }
        self.blanked = false;
        clear(n, b, &mut composite);
        let [fov, yaw, pitch] = given;
        let p = self.place(frame);
        let water = world.water_height(p.at[0], p.at[2]);
        let wet = (2.0 * (0.25 - (p.at[1] - water))).clamp(0.0, 1.0);
        if (st == 1) != (wet == 1.0) || (st != 1 && wet != 0.0) {
            return;
        }
        // Its frame `F = W * Rx(pitch) * Ry(yaw)` (0x1402D9B95..
        // 0x1402D9BF8; `sub_1400CCA30` is Rx, `sub_1400CCAB0` Ry, both
        // right-handed, column-major): the axes turned about x by the
        // pitch, then about the turned y by the yaw.
        let [x, y, z] = p.axes;
        let pitch = pitch * TURN;
        let (y, z) = (turned(y, x, pitch), turned(z, x, pitch));
        let yaw = yaw * TURN;
        let (x, z) = (turned(x, y, yaw), turned(z, y, yaw));
        let mut apex = p.at;
        if st == 2 {
            apex[1] += 1.5;
        }
        let half_h = (fov * TURN / 2.0).tan();
        let half_v = if st == 2 { half_h } else { 1.0 };
        let range = self.sensor.range;
        let far = range * 0.25 * 0.01 / self.sensor.radar_fov + range * 0.75;
        // With no `radar_fov` stated that is infinite, and the far plane's
        // point, its direction times that, no number where a component of
        // the direction is 0: nothing is before that plane (0x14032B9B0;
        // measured, a level radar without it sees nothing).
        if z.iter().any(|c| (c * far).is_nan()) {
            return;
        }
        let own = world.vehicle();
        let targets = world.targets();
        let score = |t: &Target| -> Option<(f32, f64, V3)> {
            if own != 0 && t.vehicle == own {
                return None;
            }
            let d = [0, 1, 2].map(|i| t.centre[i] - apex[i]);
            let distance = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            if !(distance > 0.0) {
                return None;
            }
            let u = d.map(|v| (v / distance) as f32);
            let (lx, ly, lz) = (dot(u, x) as f64 * distance, dot(u, y) as f64 * distance, dot(u, z) as f64 * distance);
            let inside = lz > 0.0 && lx.abs() <= lz * f64::from(half_h) && ly.abs() <= lz * f64::from(half_v) && lz <= f64::from(far);
            let reaches = if st == 1 { t.under } else { t.over };
            let s = t.mass / distance as f32;
            (inside && reaches && s > 0.25).then_some((s, distance, u))
        };
        // The chaff clouds (the manager's list `+248`, after the six
        // `sub_1407228E0` calls) are candidates too - strength above 0, in
        // front of the five planes, `strength / distance > 0.25` - but the
        // original's walk never takes one, and they are left out here: a
        // cloud has no object, so the owner the walk compares (`v364`)
        // stays null and the first hit ends it hidden (the hit's object
        // `+504` is never null: every body, the ground's too, has one),
        // while no hit at all is hidden for this radar. The original's,
        // kept: chaff blinds only the advanced radars ([`super::signal`]).
        // Best first, ties in their order (the original's gnome sort swaps
        // only a smaller before a larger), then every candidate in turn
        // until it has what it reports: no cap on the rays.
        let most = if st == 3 { 8 } else { 1 };
        let mut candidates: Vec<(f32, usize, f64, V3)> = targets.iter().enumerate().filter_map(|(i, t)| score(t).map(|(s, d, u)| (s, i, d, u))).collect();
        candidates.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut found = 0;
        for (s, i, distance, u) in candidates {
            let target = &targets[i];
            if !world.sees(apex, target, Sight::RADAR) {
                continue;
            }
            let elevation = clean(0.25 - dot(y, u).clamp(-1.0, 1.0).acos() / TURN);
            let azimuth = clean(0.25 - dot(x, u).clamp(-1.0, 1.0).acos() / TURN);
            // Only an owner of kind 1, a vehicle, is told.
            if target.vehicle != 0 {
                world.radar_contact(target.vehicle);
            }
            if st == 3 {
                if let Some(c) = composite.as_deref_mut() {
                    c.bools |= 1 << found;
                    c.numbers[4 * found..4 * found + 4].copy_from_slice(&[clean(distance as f32), clean(s), elevation, azimuth]);
                }
            } else {
                b[2] = true;
                n[3] = clean(distance as f32);
                n[4] = clean(s);
                n[5] = elevation;
                if st == 2 {
                    n[6] = azimuth;
                }
            }
            found += 1;
            if found >= most {
                break;
            }
        }
    }

    /// 6.1: how many characters are within its sphere or half of it, of
    /// those in the same closed air volume as the sensor, or with it in the
    /// open (0x140630780 against the key 0x14032A1F0 gave the sensor).
    /// Type 0 counts everybody, 1 the players, 2 the others.
    fn people(&self, frame: &BodyFrame, world: &dyn Sensing) -> u32 {
        let persons = world.persons();
        if persons.is_empty() {
            return 0;
        }
        let kinds: u8 = match self.sensor.kind {
            0 => 0b111,
            1 => 0b001,
            2 => 0b110,
            _ => 0,
        };
        let room = self.sensor.compartment.map(|index| (world.vehicle(), index));
        let p = self.place(frame);
        let axis = self.mirrored_axis(frame, 1).map(f64::from);
        let r = f64::from(self.sensor.radius);
        let mut count = 0;
        for person in persons.iter().filter(|p| kinds >> p.kind & 1 != 0 && p.room == room) {
            let d = [0, 1, 2].map(|i| person.at[i] - p.at[i]);
            let near = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < r * r;
            let ahead = self.sensor.mode == 0 || d[0] * axis[0] + d[1] * axis[1] + d[2] * axis[2] > 0.0;
            count += u32::from(near && ahead);
        }
        count
    }

    /// 6.2: a pulse every so many ticks, the more often the nearer the
    /// nearest transponder.
    fn locator(&mut self, frame: &BodyFrame, world: &dyn Sensing, b: &mut [bool; 4]) {
        self.input_bool_1_val = b[0];
        // Off, or without electricity: no pulse (0x1402DAE2F -> 0x1402DB036).
        if !b[0] || !self.powered {
            b[2] = false;
            self.output_bool_val = false;
            return;
        }
        let at = self.place(frame).at;
        let mut a = 0.0f32;
        for t in world.transponders() {
            let d = [0, 1, 2].map(|i| t[i] - at[i]);
            let d = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() as f32;
            a = a.max(1.0 / (d * 0.002 + 0.5));
        }
        let n = noise(world.clock().elapsed);
        let a = (a * (n * 0.0078125 * 0.1 + 1.0)).clamp(0.0, 1.0);
        self.memory[0] += a;
        let pulse = self.memory[0] >= 10.0;
        if pulse {
            self.memory[0] -= 10.0;
        }
        b[2] = pulse;
        // comp+1716: what a client re-emits (`client_simulation.md` 1.2).
        self.output_bool_val = pulse;
    }
}

/// How far short of what it met a sensor's or a camera's beam leaves its
/// point (the f32 0.1).
pub(super) const SHORT_OF: f64 = 0.1f32 as f64;

/// How far apart two places are.
pub(super) fn apart(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [0, 1, 2].map(|k| a[k] - b[k]);
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// The weather at a place (2.3, without storms and overrides): what the
/// sensors read of it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Weather {
    pub warmth: f32,
    pub rain: f32,
    pub fog: f32,
    pub direction: f32,
    pub strength: f32,
    /// The wind, metres a second in the world.
    pub wind: V3,
}

pub fn weather(field: Field, y: f64) -> Weather {
    let [warmth, mut rain, mut fog, direction, mut strength] = field;
    let (s, c) = direction.sin_cos();
    let l = (s * s + c * c).sqrt();
    let dir = if l > 0.0 { [-s / l, c / l] } else { [1.0, 0.0] };
    let speed = strength * 0.3999 + 0.0001;
    let f = if y <= 40000.0 { (1.0 - y as f32 * 2.2413793e-5).powf(5.3595023) } else { 0.0 };
    let wind = [dir[0] * speed * 100.0 * f, 0.0, dir[1] * speed * 100.0 * f];
    let a = ((y / 10000.0) as f32).clamp(0.0, 1.0);
    rain *= 1.0 - a;
    fog *= 1.0 - a;
    strength *= 1.0 - a;
    Weather { warmth, rain, fog, direction, strength, wind }
}

/// The temperature of the air or the sea at a place (3.2, `base`), with
/// no fire, reactor or compartment near.
pub fn temperature(field: Field, water: f64, at: [f64; 3]) -> f32 {
    let y = at[1] as f32;
    // How far under water, in the original's roundings (`sub_1402251E0`):
    // the double height plus 11.75 less the f32 water height, rounded,
    // less 12, negated, over 24, all in f32.
    let under = ((at[1] + 11.75 - f64::from(water as f32)) as f32) - 12.0;
    let f = (-under / 24.0).clamp(0.0, 1.0);
    let (w0, w1) = (field[0], field[1]);
    let a = ((w1 - 0.4) / 0.6).clamp(0.0, 1.0);
    let s = 0.8 * a + 0.2 * 0.1f32;
    let c = s * (s * s);
    let warm = 30.0 - 10.0 * c;
    let air = (warm + ((-15.0 - 15.0 * c) - warm) * (1.0 - w0) - y.max(0.0) / 1000.0 * 6.5).max(-270.0);
    let sea = (8.0 - 5.0 * w1) + ((1.0 - 4.0 * w1) - (8.0 - 5.0 * w1)) * (1.0 - w0) + (-y.min(0.0)) / 1000.0 * 3.0 * ((1.0 - w0) - 0.5);
    air + (sea - air) * f
}

/// The map of space and the moon (1.3).
pub fn map(p: [f64; 3]) -> [f64; 3] {
    if p[1] > 128000.0 {
        let d = [p[0] - 100000.0, p[1] - 128000.0];
        let r = (d[0] * d[0] + d[1] * d[1]).sqrt();
        let a = angle([-1.0, 0.0], [(d[0] / r) as f32, (d[1] / r) as f32]);
        [100000.0 - r, f64::from(a.abs()) / std::f64::consts::PI * 314159.28 + 128000.0, p[2]]
    } else if p[0] > 156000.0 {
        [200000.0 - p[0], 570159.25 - p[1], p[2]]
    } else {
        p
    }
}

/// The Euler angles of a frame whose rows are `axes` (1.4): about x, then
/// the lift, then the heading, in radians.
pub fn euler(axes: [V3; 3]) -> [f32; 3] {
    let [x, y, z] = axes;
    let mut pitch = (-x[2]).clamp(-1.0, 1.0).asin();
    let roll = y[2].atan2(z[2]);
    let mut yaw = x[1].atan2(x[0]);
    if roll.abs() == std::f32::consts::FRAC_PI_2 {
        let pi = std::f32::consts::PI;
        pitch += if pitch > 0.0 { -pi } else { pi };
        yaw += if yaw > 0.0 { -pi } else { pi };
    }
    [roll, pitch, yaw]
}

/// The locator's jitter (6.2), of period 128 ticks.
pub fn noise(tick: u32) -> f32 {
    let fade = |t: f32| t * t * t * (t * (6.0 * t - 15.0) + 10.0);
    let fx = (tick % 128) as f32;
    1.0 + fx - 128.0 * fade(fx / 128.0) - 128.0 * fade(1.0 / 128.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::expr::Op;
    use crate::drive::Mount;
    use std::cell::RefCell;

    /// A world of a flat ground at `ground` (rays downward meet it), the
    /// sea at `water`, and lists of what is in it.
    #[derive(Default)]
    struct Fake {
        ground: Option<f64>,
        water: Option<f64>,
        field: Option<Field>,
        clock: Option<Clock>,
        blocked: bool,
        /// Vehicles something stands in front of.
        hidden: Vec<u32>,
        targets: Vec<Target>,
        persons: Vec<Person>,
        transponders: Vec<[f64; 3]>,
        spots: Vec<LaserSpot>,
        pinged: bool,
        left_spots: RefCell<Vec<LaserSpot>>,
        contacts: RefCell<Vec<u32>>,
    }

    impl Sensing for Fake {
        fn vehicle(&self) -> u32 {
            1
        }
        fn clock(&self) -> Clock {
            self.clock.unwrap_or_default()
        }
        fn weather_field(&self, _x: f64, _z: f64) -> Field {
            self.field.unwrap_or(CALM)
        }
        fn water_height(&self, _x: f64, _z: f64) -> f64 {
            self.water.unwrap_or(f64::NEG_INFINITY)
        }
        fn ray(&self, from: [f64; 3], direction: [f64; 3], length: f64) -> Option<Hit> {
            // A target is met where the ray ends, unless something is
            // in the way.
            if let Some(t) = self.targets.iter().find(|t| (0..3).all(|i| (from[i] + direction[i] * length - t.centre[i]).abs() < 1e-3)) {
                let blocked = self.blocked || self.hidden.contains(&t.vehicle);
                return Some(Hit { distance: length * if blocked { 0.5 } else { 0.99 }, vehicle: Some(if blocked { 99 } else { t.vehicle }) });
            }
            let ground = self.ground?;
            let t = (from[1] - ground) / -direction[1];
            (direction[1] < 0.0 && t <= length).then_some(Hit { distance: t, vehicle: None })
        }
        fn targets(&self) -> &[Target] {
            &self.targets
        }
        fn persons(&self) -> &[Person] {
            &self.persons
        }
        fn transponders(&self) -> &[[f64; 3]] {
            &self.transponders
        }
        fn laser_spots(&self) -> &[LaserSpot] {
            &self.spots
        }
        fn put_laser_spot(&self, spot: LaserSpot) {
            self.left_spots.borrow_mut().push(spot);
        }
        fn radar_contact(&self, vehicle: u32) {
            self.contacts.borrow_mut().push(vehicle);
        }
        fn pinged(&self) -> bool {
            self.pinged
        }
    }

    /// A sensor at the origin of the vehicle's grid, turned as stated,
    /// with its slots at the start of lists of its own.
    struct Bench {
        gate: Gate,
        bools: [bool; 4],
        numbers: [f32; 7],
        composites: [Composite; 2],
    }

    fn bench(gate_type: u8, rotation: [i32; 9], define: impl FnOnce(&mut ComponentDefinition), set: impl FnOnce(&mut GateSettings)) -> Bench {
        let mut settings = GateSettings::unstated(0, 0);
        set(&mut settings);
        let mut definition = ComponentDefinition { class: 16, logic_gate_type: u32::from(gate_type), ..Default::default() };
        define(&mut definition);
        let mount = Mount::new([0; 3], rotation, 0, [0.0; 3]);
        let (mut bools, mut numbers, mut programs) = ([false; 4], [0.0; 7], Vec::<Op>::new());
        let mut gate = Gate::new(u32::from(gate_type), Some(&settings), [0, 0, 0], &mount, &mut programs, &mut bools, &mut numbers);
        gate.fit(&definition, Some(&settings));
        Bench { gate, bools, numbers, composites: [Composite::default(); 2] }
    }

    const PLAIN: [i32; 9] = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    /// Its y pointing down.
    const DOWN: [i32; 9] = [1, 0, 0, 0, -1, 0, 0, 0, -1];

    fn at(y: f64) -> BodyFrame {
        BodyFrame::new([0.0, y, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1000.0)
    }

    impl Bench {
        fn tick(&mut self, frame: &BodyFrame, world: &dyn Sensing) -> bool {
            self.gate.tick_in(&mut self.bools, &mut self.numbers, &mut self.composites, &[], Some(frame), world)
        }
        fn out(&self) -> &Composite {
            &self.composites[1]
        }
    }

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-3
    }

    #[test]
    fn the_clock_and_the_weather() {
        let mut clock = bench(CLOCK, PLAIN, |_| {}, |_| {});
        clock.tick(&at(0.0), &Quiet);
        assert_eq!(clock.numbers[3], 0.5, "noon");
        let quarter = Fake { clock: Some(Clock { time_of_day: 900, day_ticks: 3600, elapsed: 0 }), ..Fake::default() };
        clock.tick(&at(0.0), &quarter);
        assert_eq!(clock.numbers[3], 0.25);
        // Fog and rain as the field has them, less with height.
        let wet = Fake { field: Some([0.5, 0.7, 0.3, 0.0, 0.0]), ..Fake::default() };
        let mut humidity = bench(HUMIDITY, PLAIN, |_| {}, |_| {});
        let mut rain = bench(RAIN, PLAIN, |_| {}, |_| {});
        humidity.tick(&at(0.0), &wet);
        rain.tick(&at(0.0), &wet);
        assert_eq!((humidity.numbers[3], rain.numbers[3]), (0.3, 0.7));
        rain.tick(&at(5000.0), &wet);
        assert!(close(rain.numbers[3], 0.35));
        // Sampled at its body's centre of mass, not at the grid's origin
        // (0x1402D8F14): a centre 5000 m up reads as the body up there.
        rain.gate.set_centre([0.0, 5000.0, 0.0]);
        rain.tick(&at(0.0), &wet);
        assert!(close(rain.numbers[3], 0.35));
        // At full strength 40 m/s at the sea, toward north for 0 and west
        // for a quarter turn; nothing above 40 km.
        let w = weather([0.5, 0.0, 0.0, 0.0, 1.0], 0.0);
        assert!(close(w.wind[2], 40.0) && w.wind[0].abs() < 1e-4, "{w:?}");
        let w = weather([0.5, 0.0, 0.0, std::f32::consts::FRAC_PI_2, 1.0], 0.0);
        assert!(close(w.wind[0], -40.0), "{w:?}");
        assert_eq!(weather([0.5, 0.0, 0.0, 0.0, 1.0], 40001.0).wind, [0.0; 3]);
        assert!(weather([0.5, 0.0, 0.0, 0.0, 1.0], 1000.0).wind[2] < 40.0);
    }

    #[test]
    fn the_wind_sensor() {
        // A sensor at rest: the wind blows toward its +z at 40 m/s. The
        // direction moves toward where the air goes, by speed/100 a tick.
        let north = Fake { field: Some([0.5, 0.0, 0.0, 0.0, 1.0]), ..Fake::default() };
        let mut wind = bench(WIND, PLAIN, |_| {}, |_| {});
        wind.tick(&at(0.0), &north);
        assert!(close(wind.numbers[3], 40.0) && wind.numbers[4] == 0.0, "{:?}", wind.numbers);
        // Toward west, which is the sensor's -x: a quarter turn below
        // nothing, reached a step at a time.
        let west = Fake { field: Some([0.5, 0.0, 0.0, std::f32::consts::FRAC_PI_2, 1.0]), ..Fake::default() };
        wind.tick(&at(0.0), &west);
        assert!(close(wind.numbers[4], -0.1), "{:?}", wind.numbers);
        for _ in 0..60 {
            wind.tick(&at(0.0), &west);
        }
        assert!(close(wind.numbers[4], -0.25), "{:?}", wind.numbers);
        // Moving with the wind it feels none, and the direction stays.
        let carried = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [-40.0, 0.0, 0.0], [0.0; 3], 1.0);
        wind.tick(&carried, &west);
        assert!(wind.numbers[3] < 0.01 && close(wind.numbers[4], -0.25), "{:?}", wind.numbers);
    }

    #[test]
    fn the_temperature_probe() {
        // In the open air of a calm field it is 7.5 degrees; the reading
        // goes there from 20 over 16 ticks.
        let air = temperature(CALM, f64::NEG_INFINITY, [0.0; 3]);
        assert!(close(air, 7.5), "{air}");
        // 30 m down in the sea: 4.5; colder higher up.
        assert!(close(temperature(CALM, 0.0, [0.0, -30.0, 0.0]), 4.5));
        assert!(close(temperature(CALM, 0.0, [0.0, 1000.0, 0.0]), 1.0));
        let mut probe = bench(TEMPERATURE, PLAIN, |_| {}, |_| {});
        let mut seen = Vec::new();
        for elapsed in 0..20 {
            let world = Fake { clock: Some(Clock { elapsed, ..Clock::default() }), ..Fake::default() };
            probe.tick(&at(0.0), &world);
            seen.push(probe.numbers[3]);
        }
        assert_eq!(seen[0], 20.0);
        assert!(seen.windows(2).all(|w| w[1] <= w[0]) && close(seen[8], 20.0 - 12.5 * 8.0 / 16.0), "{seen:?}");
        assert!(close(seen[19], 7.5), "{seen:?}");
        let mut radiation = bench(RADIATION, PLAIN, |_| {}, |_| {});
        radiation.numbers[3] = 5.0;
        radiation.tick(&at(0.0), &Quiet);
        assert_eq!(radiation.numbers[3], 0.0);
    }

    #[test]
    fn the_physics_and_astronomy_sensors() {
        let frame = BodyFrame::new([100.0, 50.0, -30.0], [0.0, 0.0, 0.0, 1.0], [3.0, 1.0, 4.0], [0.0, 0.5, 0.0], 1.0);
        let mut physics = bench(PHYSICS, PLAIN, |_| {}, |_| {});
        physics.tick(&frame, &Quiet);
        let f = physics.out().numbers;
        assert_eq!(f[..9], [100.0, 50.0, -30.0, 0.0, 0.0, 0.0, 3.0, 1.0, 4.0]);
        assert!(close(f[10], 0.5 / TURN) && close(f[12], 26.0f32.sqrt()) && close(f[13], 0.5 / TURN), "{f:?}");
        assert_eq!((f[14], f[15], f[16]), (0.0, 0.0, 0.0), "level, and its z points north");
        // Turned a quarter about y: z points east, a quarter turn below
        // nothing.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let turned = BodyFrame::new([0.0; 3], [0.0, h, 0.0, h], [0.0; 3], [0.0; 3], 1.0);
        physics.tick(&turned, &Quiet);
        let f = physics.out().numbers;
        assert!(close(f[16], -0.25), "{f:?}");
        // Astronomy: east of the world's end, the moon's map.
        let mut astronomy = bench(ASTRONOMY, PLAIN, |_| {}, |_| {});
        astronomy.tick(&BodyFrame::new([160000.0, 10.0, 5.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0), &Quiet);
        assert_eq!(astronomy.out().numbers[..3], [40000.0, 570149.25, 5.0]);
        assert_eq!(map([1.0, 2.0, 3.0]), [1.0, 2.0, 3.0]);
        assert_eq!(euler([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]), [0.0; 3]);
        // x along +y: a heading of a quarter turn in radians.
        assert!(close(euler([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])[2], std::f32::consts::FRAC_PI_2));
    }

    #[test]
    fn distance_and_laser_sensors() {
        let ground = Fake { ground: Some(2.0), ..Fake::default() };
        // A distance sensor pointing down from 10 m: its ray starts an
        // eighth of a metre out of it.
        let mut distance = bench(DISTANCE, DOWN, |d| d.drive.constraint_pos_parent = [0.0, 0.125, 0.0], |_| {});
        assert!(!distance.gate.sensor.laser);
        distance.tick(&at(10.0), &ground);
        assert!(close(distance.numbers[3], 7.875) && distance.gate.input_bool_2_val, "{:?}", distance.numbers);
        // Over nothing it reads its range; the sea is no body, its ray goes
        // through to the floor (0x140105980 is a ray test of the scene's
        // bodies).
        distance.tick(&at(10.0), &Quiet);
        assert_eq!((distance.numbers[3], distance.gate.input_bool_2_val), (500.0, false));
        let sea = Fake { water: Some(0.0), ground: Some(-40.0), ..Fake::default() };
        distance.tick(&at(10.0), &sea);
        assert!(close(distance.numbers[3], 49.875));
        // A laser: only while active, 4 km, and it leaves a spot.
        let laser_flags = FLAG_LASER | FLAG_PIVOT;
        let mut laser = bench(DISTANCE, DOWN, |d| d.flags = laser_flags, |s| s.is_infrared = true);
        laser.tick(&at(10.0), &Quiet);
        assert_eq!(laser.numbers[3], 0.0);
        laser.bools[0] = true;
        laser.numbers[0] = 3.4;
        laser.tick(&at(5000.0), &Quiet);
        assert_eq!(laser.numbers[3], 4000.0);
        laser.tick(&at(10.0), &ground);
        assert!(close(laser.numbers[3], 8.0));
        let spots = ground.left_spots.borrow().clone();
        assert_eq!(spots.len(), 1);
        assert!(spots[0].wavelength == 3 && spots[0].infrared && close(spots[0].at[1] as f32, 2.1), "{spots:?}");
        // Pivoted a whole step about its x: 45 degrees off the vertical.
        laser.composites[0].numbers[1] = 1.0;
        laser.tick(&at(10.0), &ground);
        assert!(close(laser.numbers[3], 8.0 * std::f32::consts::SQRT_2), "{:?}", laser.numbers);
        // And about its z: about x first, then z (`sub_1400C9F60`), so
        // the beam is (0.5, 0.5, -0.71) in the sensor, (0.5, -0.5, 0.71)
        // in the world.
        laser.composites[0].numbers[0] = 1.0;
        laser.tick(&at(10.0), &ground);
        assert!(close(laser.numbers[3], 16.0), "{:?}", laser.numbers);
        let spot = *ground.left_spots.borrow().last().unwrap();
        assert!(close(spot.at[0] as f32, 0.5 * 15.9) && close(spot.at[2] as f32, std::f32::consts::FRAC_1_SQRT_2 * 15.9), "{spot:?}");
        // Mirrored in y: `M_def = diag(1, -1, 1)` turns its +y down, and
        // its start, the mirrored copy's `constraint_pos_parent`, goes
        // down with it (0x1402D8457, `sub_1402380A0`).
        let mut mirrored = bench(DISTANCE, PLAIN, |d| d.drive.constraint_pos_parent = [0.0, 0.125, 0.0], |_| {});
        mirrored.gate.mount.mirror = 2;
        mirrored.tick(&at(10.0), &ground);
        assert!(close(mirrored.numbers[3], 7.875) && mirrored.gate.input_bool_2_val, "{:?}", mirrored.numbers);
    }

    #[test]
    fn the_laser_point_sensor() {
        let spot = |at: [f64; 3], wavelength: i32| LaserSpot { at, wavelength, infrared: false };
        let world = Fake { spots: vec![spot([0.0, 10.0, 1.0], 2), spot([0.0, -10.0, 0.0], 2), spot([3.0, 10.0, 0.0], 5)], ..Fake::default() };
        let mut sensor = bench(LASER_POINT, PLAIN, |_| {}, |_| {});
        let mut power = crate::drive::power::Grid::default();
        let mut see = |sensor: &mut Bench, world: &dyn Sensing| {
            crate::logic::parts::laser_point_power(&mut sensor.gate, 0, &sensor.numbers, &mut power, u32::MAX);
            sensor.gate.late = Some(2000.0);
            sensor.gate.look_late(&at(0.0), world, &mut sensor.composites)
        };
        sensor.numbers[0] = 2.0;
        see(&mut sensor, &world);
        let c = *sensor.out();
        let u = 1.0 / (9.5f32 * 9.5 + 1.0).sqrt();
        assert!(c.bools & 1 == 1 && c.numbers[0] == 0.0 && close(c.numbers[1], u / 0.87758255), "{:?}", &c.numbers[..2]);
        // Another wavelength: that spot lies off along its x.
        sensor.numbers[0] = 5.0;
        see(&mut sensor, &world);
        let u = 3.0 / (9.5f32 * 9.5 + 9.0).sqrt();
        assert!(sensor.out().bools == 1 && close(sensor.out().numbers[0], u / 0.87758255) && sensor.out().numbers[1] == 0.0);
        // One nobody shines: nothing.
        sensor.numbers[0] = 7.0;
        see(&mut sensor, &world);
        assert_eq!((sensor.out().bools, sensor.out().numbers[0]), (0, 0.0));
        // No further than its electricity lets it; damaged once it is blind,
        // twice it stays as it was.
        sensor.numbers[0] = 2.0;
        for (damage, late, lit) in [(0, Some(9.0), 0), (0, Some(10.0), 1), (2, None, 1), (1, Some(0.0), 0), (2, None, 0)] {
            crate::logic::parts::laser_point_power(&mut sensor.gate, damage, &sensor.numbers, &mut power, u32::MAX);
            assert_eq!(sensor.gate.late.is_some(), late.is_some());
            sensor.gate.late = late;
            sensor.gate.look_late(&at(0.0), &world, &mut sensor.composites);
            assert_eq!(sensor.out().bools, lit, "{damage} {late:?}");
        }
    }

    fn target(vehicle: u32, centre: [f64; 3], mass: f32) -> Target {
        let (under, over) = Target::reaching(centre[1] - 1.0, centre[1] + 2.0);
        Target { vehicle, key: u64::from(vehicle), centre, mass, under, over }
    }

    #[test]
    fn radars() {
        let radar = |subtype: u32| bench(RADAR, PLAIN, |d| (d.logic_gate_subtype, d.radar_range) = (subtype, 5000.0), |s| s.radar_fov = 0.1);
        // Beside it, ahead along its z, too light, and itself.
        let world = Fake {
            targets: vec![target(2, [100.0, 10.0, 0.0], 1000.0), target(3, [0.0, 10.0, 100.0], 1000.0), target(4, [0.0, 10.0, 50.0], 10.0), target(1, [0.0, 10.0, 5.0], 1e6)],
            ..Fake::default()
        };
        let mut small = radar(0);
        small.tick(&at(10.0), &world);
        assert!(small.bools[2], "found");
        assert!(close(small.numbers[3], 100.0) && close(small.numbers[4], 10.0) && small.numbers[5].abs() < 1e-6, "{:?}", small.numbers);
        assert_eq!(*world.contacts.borrow(), [3]);
        // A level one whose file states no `radar_fov` sees nothing.
        let mut unstated = bench(RADAR, PLAIN, |d| (d.logic_gate_subtype, d.radar_range) = (0, 5000.0), |_| {});
        unstated.tick(&at(10.0), &world);
        assert!(!unstated.bools[2] && unstated.numbers[3] == 0.0);
        // Above it a little, within the vertical half: elevation up.
        let above = Fake { targets: vec![target(3, [0.0, 60.0, 100.0], 1000.0)], ..Fake::default() };
        small.tick(&at(10.0), &above);
        assert!(small.numbers[5] > 0.05 && small.numbers[5] < 0.125, "{:?}", small.numbers);
        // Behind something: nothing; a sonar above water: nothing.
        let blocked = Fake { blocked: true, ..world };
        small.tick(&at(10.0), &blocked);
        assert!(!small.bools[2] && small.numbers[3] == 0.0);
        let mut sonar = radar(1);
        sonar.tick(&at(10.0), &above);
        assert!(!sonar.bools[2]);
        // The large one turned a quarter turn to its right sees what is
        // along its x, and gives the azimuth too.
        let mut large = radar(2);
        large.numbers[1] = 0.25;
        let beside = Fake { targets: vec![target(2, [100.0, 11.5, 1.0], 1000.0)], ..Fake::default() };
        large.tick(&at(10.0), &beside);
        assert!(large.bools[2] && close(large.numbers[3], 100.005) && large.numbers[6] != 0.0, "{:?}", large.numbers);
        // Pitched by a sixteenth of a turn it looks that much down
        // (`F = W * Rx(pitch) * Ry(yaw)`, Rx right-handed), not up.
        let mut pitched = radar(2);
        pitched.numbers[2] = 0.0625;
        let drop = 100.0 * std::f64::consts::FRAC_PI_8.tan();
        let below = Fake { targets: vec![target(2, [0.0, 201.5 - drop, 100.0], 1000.0)], ..Fake::default() };
        pitched.tick(&at(200.0), &below);
        assert!(pitched.bools[2] && close(pitched.numbers[3], 100.0 / std::f32::consts::FRAC_PI_8.cos()), "{:?}", pitched.numbers);
        let up = Fake { targets: vec![target(2, [0.0, 201.5 + drop, 100.0], 1000.0)], ..Fake::default() };
        pitched.tick(&at(200.0), &up);
        assert!(!pitched.bools[2], "{:?}", pitched.numbers);
        // The huge one reports up to eight, strongest first, on its
        // composite.
        let mut huge = radar(3);
        let two = Fake { targets: vec![target(2, [0.0, 10.0, 200.0], 1000.0), target(3, [0.0, 10.0, 100.0], 1000.0)], ..Fake::default() };
        huge.tick(&at(10.0), &two);
        let c = huge.out();
        assert_eq!(c.bools, 0b11);
        assert!(close(c.numbers[0], 100.0) && close(c.numbers[4], 200.0) && close(c.numbers[5], 5.0), "{:?}", &c.numbers[..8]);
        // Standing, it still looks every tick: a target that moved is
        // followed at once.
        let mut standing = radar(0);
        standing.tick(&at(10.0), &Fake { targets: vec![target(3, [0.0, 10.0, 100.0], 1000.0)], ..Fake::default() });
        standing.tick(&at(10.0), &Fake { targets: vec![target(3, [0.0, 10.0, 150.0], 1000.0)], ..Fake::default() });
        assert!(standing.bools[2] && close(standing.numbers[3], 150.0), "{:?}", standing.numbers);
        // However many candidates are hidden, it goes on to the one it
        // sees: twenty stronger ones behind something, then the target.
        let mut many: Vec<Target> = (0..20).map(|k| target(10 + k, [0.0, 10.0, 20.0 + f64::from(k)], 1e5)).collect();
        many.push(target(3, [0.0, 10.0, 100.0], 1000.0));
        let mut busy = radar(0);
        busy.tick(&at(10.0), &Fake { targets: many, hidden: (10..30).collect(), ..Fake::default() });
        assert!(busy.bools[2] && close(busy.numbers[3], 100.0), "{:?}", busy.numbers);
        // A detector on what was reported goes on, for a tick.
        let mut detector = bench(RADAR_DETECTOR, PLAIN, |_| {}, |_| {});
        detector.tick(&at(0.0), &Fake { pinged: true, ..Fake::default() });
        assert!(detector.bools[2]);
        detector.tick(&at(0.0), &Quiet);
        assert!(!detector.bools[2]);
    }

    /// Case 0x32 clears every output - "Target Found", the four numbers
    /// and the composite, whatever the subtype - before it asks for
    /// electricity, so a radar without it shows nothing; given it again it
    /// looks at once.
    #[test]
    fn a_radar_without_electricity_clears_what_it_showed() {
        let world = Fake { targets: vec![target(3, [0.0, 10.0, 100.0], 1000.0)], ..Fake::default() };
        let mut radar = bench(RADAR, PLAIN, |d| (d.logic_gate_subtype, d.radar_range) = (0, 5000.0), |s| s.radar_fov = 0.1);
        radar.tick(&at(10.0), &world);
        assert!(radar.bools[2] && close(radar.numbers[3], 100.0));
        radar.composites[1].bools = 1;
        radar.gate.powered = false;
        radar.tick(&at(10.0), &world);
        assert!(!radar.bools[2] && radar.numbers[3..7] == [0.0; 4] && radar.out().bools == 0, "{:?}", radar.numbers);
        radar.gate.powered = true;
        radar.tick(&at(10.0), &world);
        assert!(radar.bools[2] && close(radar.numbers[3], 100.0));
    }

    #[test]
    fn people_transponders_and_impacts() {
        // Within five metres: two of three; in the half along its y, not
        // the one below.
        let person = |at: [f64; 3]| Person { kind: 0, at, room: None };
        let world = Fake { persons: [[0.0, -3.0, 0.0], [0.0, 7.0, 0.0], [3.0, 1.0, 0.0]].map(person).to_vec(), ..Fake::default() };
        let mut sphere = bench(PLAYER, PLAIN, |_| {}, |s| s.sensor_mode = 0);
        sphere.tick(&at(0.0), &world);
        assert_eq!((sphere.numbers[3], sphere.bools[2]), (2.0, true));
        let mut half = bench(PLAYER, PLAIN, |_| {}, |_| {});
        half.tick(&at(0.0), &world);
        assert_eq!(half.numbers[3], 1.0);
        // Only who is in the sensor's own room, or with it in none.
        let near = |kind: u8, room| Person { kind, at: [0.5, 0.0, 0.0], room };
        let rooms = Fake { persons: vec![near(0, None), near(0, Some((1, 0))), near(0, Some((1, 0))), near(1, Some((1, 1))), near(0, Some((8, 1)))], ..Fake::default() };
        let count = |kind: u32, compartment: Option<u32>| {
            let mut sensor = bench(PLAYER, PLAIN, |_| {}, |s| (s.sensor_mode, s.sensor_type) = (0, kind));
            sensor.gate.sensor.compartment = compartment;
            sensor.tick(&at(0.0), &rooms);
            sensor.numbers[3]
        };
        assert_eq!([None, Some(0), Some(1), Some(2)].map(|room| count(0, room)), [1.0, 2.0, 1.0, 0.0]);
        assert_eq!([0, 1, 2].map(|kind| count(kind, Some(1))), [1.0, 0.0, 1.0]);
        // A transponder near: a pulse every tenth tick or so.
        let near = Fake { transponders: vec![[0.0, 0.0, 1.0]], ..Fake::default() };
        let mut locator = bench(LOCATOR, PLAIN, |_| {}, |_| {});
        locator.bools[0] = true;
        let mut count = 0;
        for _ in 0..100 {
            locator.tick(&at(0.0), &near);
            count += usize::from(locator.bools[2]);
        }
        assert!((9..=11).contains(&count), "{count}");
        locator.bools[0] = false;
        locator.tick(&at(0.0), &near);
        assert!(!locator.bools[2] && !locator.gate.output_bool_val);
        assert!((noise(64) - 1.0).abs() < 0.01 && noise(0) < 1.0 && noise(200) == noise(72));
        // An impact: a change of more than the threshold, after a second.
        let mut impact = bench(IMPACT, PLAIN, |_| {}, |s| s.impact_sensor_threshold = Some(2.0));
        let moving = |v: f32| BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [v, 0.0, 0.0], [0.0; 3], 1.0);
        impact.tick(&moving(10.0), &Quiet);
        assert!(!impact.bools[2], "too young");
        for _ in 0..60 {
            impact.tick(&moving(10.0), &Quiet);
        }
        impact.tick(&moving(11.0), &Quiet);
        assert!(!impact.bools[2]);
        impact.tick(&moving(14.0), &Quiet);
        assert!(impact.bools[2]);
    }
}
