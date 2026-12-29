//! The logic of a vehicle: buttons, the links between components, and
//! what the links drive.
//!
//! As the original runs it (`reference/notes/logic_buttons.md`): every
//! slot of a component holds a value of its own. A tick lets every
//! component work on its slots, and after all of them have, every link
//! copies what its output slot holds into its input slot - so a value
//! takes one tick per link to get anywhere. A press of a button only
//! writes down that it was pressed; the button's own tick makes of it
//! what the kind of button does.
//!
//! Built once from a vehicle's plan into flat lists: a tick walks them
//! and touches nothing else, and does no work per link beyond one copy.
//!
//! A microprocessor is one such component: its nodes are slots like any
//! other's, and its tick runs what is inside it ([`crate::chip`]).
//!
//! What drives a vehicle is of its logic as well: seats, motors, engines,
//! ray-cast wheels, propellers, rudders and gearboxes are parts like the
//! others, whose slots the links carry between - a seat's axis to a
//! motor's throttle - and whose work is in [`crate::drive`]. They need to
//! know where the vehicle's body is and what is around it, which whoever
//! ticks the logic says ([`Logic::tick_in`]); what they push on the body
//! with is the logic's to give after the tick. A vehicle whose drive is
//! at rest does not work it out at all ([`Logic::drive_due`]).
//!
//! The gates, memories, timers and sensors that sit on a vehicle itself
//! (class 16) are parts too, each a [`gate::Gate`]: all of one class with
//! the same slots, and what a tick makes of them is the type's. Those of
//! them that ask the world for more than where the vehicle's own body is
//! - radars, lasers, the weather - ask it through what whoever ticks the
//! logic gives ([`sensor::Sensing`], from [`Surroundings::sensing`]), and
//! do nothing without it.
//!
//! Electricity is the drive's ([`crate::drive::power`]): the parts that
//! drive draw it from their wired networks, and so do lamps, indicators
//! and buttons; a button takes presses and gives its press only while its
//! slot has charge, as in the original (`logic_buttons.md` 2.3), so
//! without `infinite_batteries` a button needs a battery. Not here yet:
//! damage. Composite links carry between microprocessors and from seats.

pub mod audio;
pub mod burning;
pub mod connector;
pub mod crew;
mod damaged;
mod flicker;
pub mod flooding;
pub mod gate;
pub mod hook;
pub mod lua_part;
pub mod misc;
pub mod moving;
pub mod parts;
pub mod rail_wheels;
pub mod screens;
pub mod seeker;
pub mod sensor;
pub mod signal;
pub mod sonar;
pub mod state_read;
pub mod weapon;
mod written;

use crate::hash::HashMap;

use crate::blueprint::{Blueprint, ButtonSettings, ComponentPlan};
use crate::chip::{Chip, Composite};
use crate::definition::{Catalog, CLASS_MICROPROCESSOR};
use crate::drive::attributes::{
    CLASS_ELECTRIC, CLASS_ENGINE, CLASS_FORCE_EMITTER, CLASS_RUDDER, CLASS_SEAT, CLASS_TORQUE, CLASS_WHEEL_ADVANCED, ELECTRIC_MOTOR, FLAG_PITCH_INPUT,
    FLAG_WATER_PROPELLER,
};
use crate::drive::engine::{EngineParams, EngineState};
use crate::fluid::net::CLASS_FLUID;
use crate::drive::modular::{self, Engines, Module, CLASS_MODULAR};
use crate::drive::power::{self, Wiring};
use crate::drive::motor::{MotorParams, MotorState};
use crate::drive::propeller::{PropellerParams, PropellerState};
use crate::drive::rudder::{RudderParams, RudderState};
use crate::drive::seat::{SeatInput, SeatParams, SeatState, HOTKEYS};
use crate::drive::shafts::Shafts;
use crate::drive::torque::gear_ratio;
use crate::drive::train::{self, Train};
use crate::drive::wheel::{WheelParams, WheelSettings, WheelState};
use crate::drive::{BodyFrame, Mount, Nowhere, Surroundings};
use crate::flight::attributes::{CLASS_GYRO, CLASS_JET, CLASS_ROCKET, JET_DUCT, ROCKET_LIQUID, ROCKET_NOZZLE};
use crate::flight::gyro::{GyroParams, GyroState};
use crate::flight::rocket::{FinParams, FinState, LiquidParams, LiquidState, NozzleParams, NozzleState};
use crate::flight::rotor::{RotorParams, RotorState};
use crate::flight::surface::{SurfaceParams, SurfaceState};
use crate::flight::wiring;
use crate::joint;
use gate::{Gate, CLASS_GATE};

/// The classes that take part so far (`type` of a definition), with the
/// microprocessor, the gates and what drives.
pub const CLASS_BUTTON: u32 = 8;
pub const CLASS_LIGHT: u32 = 10;
pub const CLASS_INDICATOR: u32 = 21;
pub const CLASS_PANEL: u32 = 38;

/// What a link or a node carries.
pub const ON_OFF: u32 = 0;
pub const NUMBER: u32 = 1;
pub const COMPOSITE: u32 = 5;

/// Seconds per tick.
const STEP: f32 = 1.0 / 60.0;

/// The `indicator_type` of a siren (`def+3656`), and how much its
/// `siren_intensity` moves a tick (0x1402F9128: 0.0035000001).
pub const INDICATOR_SIREN: u32 = 11;
const SIREN_WIND: f32 = 0.0035;

/// A button of any kind (class 8). The names are the original's for the
/// fields of its state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Button {
    /// 0 push, 1 toggle, 2 key, 3 lock, 4 lever, 5 and 6 keypads.
    pub kind: u32,
    /// Slots, as places in the vehicle's lists of values: `input_value`
    /// and `input_value_2` (on/off, in), `output_press` (on/off, out),
    /// `output_float` and `output_float_2` (numbers, out).
    pub inputs: [u32; 2],
    pub press: u32,
    pub floats: [u32; 2],
    pub input_from_world: bool,
    pub input_from_world_2: bool,
    pub input_from_world_processed: bool,
    pub input_from_node: bool,
    pub input_from_node_2: bool,
    pub button_is_on: bool,
    /// A key that has switched off must be let go before it counts again:
    /// for the hand and for the node.
    latches: [bool; 2],
    pub key_anim_value: f32,
    pub output_float: f32,
    pub settings: ButtonSettings,
    /// Its electric slot (`comp+560`), the keypads' second value
    /// (`output_float_2`, `comp+1228`), "a new value arrived" (`comp+640`)
    /// and the large keypad's pulse (`comp+1344`).
    pub electric: u32,
    pub output_float_2: f32,
    pub new_value: bool,
    pub pulse: u32,
}

/// What is kept of a button between runs ([`Logic::button_states`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ButtonState {
    pub body: u32,
    pub component: u32,
    pub on: bool,
    pub key: f32,
    pub lever: f32,
}

/// What a component does with its slots each tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    Button(Button),
    /// A mod's part with a script (class 66, [`lua_part`]).
    Lua { lua: u32 },
    /// `input_value` (on/off, in) and whether it shines; its electric
    /// slot.
    Light { input: u32, light_is_on: bool, electric: u32 },
    /// `input_1_axis`, `input_2_axis` (numbers, in), `input_on_off`, and
    /// what it shows; a siren (`indicator_type` 11) also its
    /// `siren_intensity`; its electric slot.
    Indicator { axes: [u32; 2], on_off: u32, value_f32: f32, value_f32_2: f32, value_bool: bool, siren: Option<f32>, electric: u32 },
    /// A turning light or searchlight (class 11), a colour light (class
    /// 38 of `composite_type` 0 or 1), a manual valve or pump (class 24 of
    /// type 21 or 22) as far as presses go ([`parts`]).
    LightDynamic(parts::LightDynamic),
    ColourLight(parts::ColourLight),
    Valve(parts::Valve),
    /// A reaction wheel (class 60) and a parachute (class 35), in
    /// [`Train::stabilizers`] and [`Train::parachutes`].
    Stabilizer { stabilizer: u32 },
    Parachute { parachute: u32 },
    /// A microprocessor: which of [`Logic::chips`].
    Chip { chip: u32 },
    /// A gate, a memory, a timer or a sensor (class 16): which of
    /// [`Logic::gates`].
    Gate { gate: u32 },
    /// The parts that drive the vehicle, each by its place in the list of
    /// its kind in [`Logic::drive`]: a seat (class 1), a motor or
    /// generator (31), an engine (5), a ray-cast wheel (41), a propeller
    /// (2), a rudder (18), a clutch or gearbox (33).
    Seat { seat: u32 },
    Motor { motor: u32 },
    Engine { engine: u32 },
    Wheel { wheel: u32 },
    Propeller { propeller: u32 },
    Rudder { rudder: u32 },
    Gear { gear: u32 },
    /// What flies (`crate::flight`): a force emitter on air (2), a gyro
    /// (14), a part of a jet (34), a part of a rocket (47).
    Rotor { rotor: u32 },
    Gyro { gyro: u32 },
    Jet { jet: u32 },
    Rocket { rocket: u32 },
    /// The "a" half of a joint (class 7), in [`Train::joints`].
    Joint { joint: u32 },
    /// A battery, breaker, relay, solar panel or diode (class 31), in
    /// [`Train::cells`]; a part of a modular engine (class 52), in
    /// [`Train::modular`].
    Cell { cell: u32 },
    Module { module: u32 },
    /// An instrument panel (class 38 of `composite_type` 2,
    /// `sub_1402B29A0`): what comes into its composite input goes out of
    /// its composite output, but for the on/off channels its buttons and
    /// switches set; each of its four instruments keeps what it shows.
    /// Its "Backlight" (`input_bool`), electric slot, whether that was
    /// powered at its last tick (`comp+1585`), and `light_is_on`.
    Panel { input: u32, output: u32, displays: [Option<crate::blueprint::Display>; 4], shown: [Shown; 4], gauges: bool, backlight: u32, electric: u32, powered: bool, light_is_on: bool },
    /// A radio, an advanced radar, a monitor, a camera, a scope, a flare
    /// launcher or a tool: which of [`Logic::signals`].
    Signal { signal: u32 },
    /// A connector (class 17), in [`Logic::connectors`].
    Connector { connector: u32 },
    /// A class-4 wheel, a door's leaf or a winch ([`moving`]).
    Moving(moving::Which),
    /// A weapon breech or ammo drum (class 44): manual breech state and
    /// stored-ammo output only so far (`weapon`).
    Weapon { weapon: u32 },
    /// A fluid tank (class 24, `water_component_type` 8 or 20): its "Tank
    /// Content" and "Tank Pressure" outputs, and what they give.
    Tank { outputs: [u32; 2], values: [f32; 2] },
    /// A holder of equipment (class 32): its electric slot and what it
    /// holds ([`crate::item::holder_tick`]); whether it is damaged, as
    /// its state says.
    Holder { electric: u32, fluid: u32, buffer: crate::fluid::Volume, item: crate::item::Item, damaged: bool },
    /// A heater, sign, tool, handle or one of the other smaller classes,
    /// in [`Logic::misc`] ([`misc`]).
    Misc { misc: u32 },
    /// A rope hook (class 48), by its place in the logic's hooks, and its
    /// first electric slot (`+424`).
    Hook { hook: u32, electric: u32 },
    /// A part of a steam engine (class 53), in [`Logic::steam`].
    Steam { steam: u32 },
    /// A part of a reactor (class 54), in [`Logic::nuclear`].
    Nuclear { nuclear: u32 },
    /// A fluid component, bound into the drive network.
    Fluid { part: u32 },
}

/// How long a vehicle's microprocessors have to take together for them to be
/// run side by side ([`crate::prof::clock`]: a tenth of a millisecond):
/// waking a thread costs some microseconds.
const CHIPS_SHARED_FROM: u64 = 300_000;

/// A time taken, which is nothing of what a vehicle is: any two are equal.
#[derive(Debug, Clone, Copy, Default)]
struct Took(u64);

impl PartialEq for Took {
    fn eq(&self, _: &Took) -> bool {
        true
    }
}

impl Kind {
    /// Whether the kind itself keeps something its tick may change; the
    /// others only name a place in a list.
    fn keeps(&self) -> bool {
        match self {
            Kind::Button(_) | Kind::Light { .. } | Kind::Indicator { .. } | Kind::LightDynamic(_) | Kind::ColourLight(_) => true,
            Kind::Valve(_) | Kind::Panel { .. } | Kind::Moving(_) | Kind::Tank { .. } | Kind::Holder { .. } => true,
            Kind::Stabilizer { .. } | Kind::Parachute { .. } | Kind::Chip { .. } | Kind::Gate { .. } => false,
            Kind::Seat { .. } | Kind::Motor { .. } | Kind::Engine { .. } | Kind::Wheel { .. } | Kind::Propeller { .. } => false,
            Kind::Rudder { .. } | Kind::Gear { .. } | Kind::Rotor { .. } | Kind::Gyro { .. } | Kind::Jet { .. } => false,
            Kind::Rocket { .. } | Kind::Joint { .. } | Kind::Cell { .. } | Kind::Module { .. } | Kind::Signal { .. } => false,
            Kind::Connector { .. } | Kind::Weapon { .. } | Kind::Misc { .. } | Kind::Hook { .. } => false,
            Kind::Steam { .. } | Kind::Nuclear { .. } | Kind::Fluid { .. } | Kind::Lua { .. } => false,
        }
    }
}

/// What a button's bind (vt+24, `sub_14026E380`, 0x14026E469..
/// 0x14026E4E8) does to its lever: a `min_lever_value` above the
/// `max_lever_value` swaps the two; the `starting_lever_value` is held
/// within them (`if s <= min: min; if max <= s: max`, so no number stays
/// no number) and becomes `output_float`, whatever the vehicle's state had.
fn lever_start(settings: &mut ButtonSettings) -> f32 {
    if settings.min_lever_value > settings.max_lever_value {
        std::mem::swap(&mut settings.min_lever_value, &mut settings.max_lever_value);
    }
    let mut start = settings.starting_lever_value;
    if start <= settings.min_lever_value {
        start = settings.min_lever_value;
    }
    if settings.max_lever_value <= start {
        start = settings.max_lever_value;
    }
    settings.starting_lever_value = start;
    start
}

/// A component that takes part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Part {
    /// Index of its body in the vehicle, and its own in the body.
    pub body: u32,
    pub component: u32,
    pub kind: Kind,
}

/// What an instrument of an instrument panel shows: its `val_float`,
/// `val_bool` and `val_bits`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Shown {
    pub float: f32,
    pub on: bool,
    pub bits: u32,
}

/// The seven segments a panel's number display lights for a digit, from
/// -1 (any number below 0) to 9 (`sub_1402B29A0`, 0x1402B2BB0).
const SEGMENTS: [u32; 11] = [64, 63, 6, 91, 79, 102, 109, 125, 7, 127, 111];

/// One tick of an instrument panel: its output from its input, and what
/// each instrument shows.
fn panel_tick(input: &Composite, output: &mut Composite, displays: &[Option<crate::blueprint::Display>; 4], shown: &mut [Shown; 4]) {
    *output = *input;
    for (display, shown) in displays.iter().zip(shown.iter_mut()) {
        let Some(d) = display else { continue };
        let ch = u32::from(d.channel);
        let bit = |at: u32| at < 32 && input.bools >> at & 1 != 0;
        let number = input.numbers.get(d.channel as usize).copied().unwrap_or(0.0);
        let run = |from: u32, count: u32| (0..count).fold(0u32, |bits, k| bits | u32::from(bit((from + k) & 31)) << k);
        match d.kind {
            1 | 4 => shown.float = number,
            2 => shown.on = bit(ch),
            // A button or switch sets its channel of the output.
            3 | 8 | 11 if ch < 32 => {
                if shown.on {
                    output.bools |= 1 << ch;
                } else {
                    output.bools &= !(1 << ch);
                }
            }
            5 if d.mode2 != 0 => shown.bits = run(ch, 7),
            5 => {
                // floorf(x + 0.5) as an integer; no number is the
                // integer's least, so -1.
                let rounded = (number + 0.5).floor();
                let digit = if rounded.is_nan() || rounded <= -1.0 { -1 } else { (rounded.min(9.0)) as i32 };
                shown.bits = SEGMENTS[(digit + 1) as usize];
            }
            12 | 13 if d.mode2 != 0 => shown.bits = run(ch, 8),
            // `sub_1402B6F80`: `(int)floorf(x + 0.5) & 0xFF` of the
            // channel's number (`read_drive_logic.md` 3.15); `cvttss2si`
            // gives 0x80000000 for what does not fit, no number included.
            12 | 13 => shown.bits = truncated((number + 0.5).floor()) as u32 & 0xFF,
            _ => {}
        }
    }
}

/// A tank's two outputs (`read_volumes_fluids.md` finding 4): "Tank
/// Content" `10 * total` (litres, 0x1409ADE9C) and "Tank Pressure"
/// `h(V)`, unbounded (`sub_1402003B0`).
pub fn tank_outputs(held: &crate::drive::engine::Volume) -> [f32; 2] {
    [10.0 * held.total(), held.pressure()]
}

/// `cvttss2si`: toward zero, and 0x80000000 for a number that does not
/// fit an `i32` or is no number.
fn truncated(x: f32) -> i32 {
    if x > -2_147_483_904.0 && x < 2_147_483_648.0 {
        x as i32
    } else {
        i32::MIN
    }
}

/// What of a vehicle puts an acoustic source in the world's one-tick list
/// in step A (v1.15.33: `sub_140422860` for the vehicle, vt+832 for its
/// components, body by body), in that order.
#[derive(Debug, Clone, Copy, PartialEq)]
struct AcousticEmitter {
    body: u32,
    /// Where it is on the body's grid, metres from the grid's origin.
    at: [f64; 3],
    kind: AcousticKind,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum AcousticKind {
    /// `sub_14032B800`: a class-16 jammer (type 60).
    Jammer(u32),
    /// `sub_1403264D0`: a sonar in its active mode.
    Sonar(u32),
    /// `sub_1402A6540`: a propeller or a rotor, and its
    /// `force_emitter_max_force`.
    Propeller(u32, f32),
    Rotor(u32, f32),
    /// `sub_1402B3C20`.
    Engine(u32),
    /// `sub_1402B8C10`: a jet's part and its `engine_max_force`.
    Jet(u32, f32),
    /// `sub_140367050`: a motor or generator.
    Motor(u32),
    /// `sub_140422A90`: a modular engine's crank group.
    Crank(u32),
}

/// A vehicle's acoustic source as [`Logic::acoustic_sources`] tells it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Noise {
    pub body: u32,
    /// Metres from the grid's origin.
    pub at: [f64; 3],
    pub strength: f32,
    /// A crank group's: the original puts `at` through the body's
    /// transform as if it counted from the centre of mass
    /// (`sub_140422A90`), so its noise comes from beside the engine.
    pub off_centre: bool,
}

/// The logic of one vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Logic {
    parts: Vec<Part>,
    /// The values of the on/off slots, of the number slots and of the
    /// composite slots.
    bools: Vec<bool>,
    numbers: Vec<f32>,
    composites: Vec<Composite>,
    /// For tracing: of each value by kind, the component it is of
    /// ([`Logic::owner`]).
    owners: [Vec<u32>; 3],
    /// From an output's place in the list of values to an input's.
    bool_links: Vec<(u32, u32)>,
    number_links: Vec<(u32, u32)>,
    composite_links: Vec<(u32, u32)>,
    /// The microprocessors, each with what runs inside it.
    chips: crate::chip::Chips,
    /// The gates and sensors of class 16, and the steps of the function
    /// blocks among them, one after another.
    gates: Vec<Gate>,
    /// Class-16 jammers and class-57 sonars in component order.
    acoustic_emitters: Vec<AcousticEmitter>,
    programs: Vec<crate::chip::expr::Op>,
    /// State offsets and fluid slots of both halves of class-7 joints.
    /// The B half has no logic part of its own, but its serializer still
    /// writes its fluid connection.
    joint_fluid_state: Vec<(usize, u32)>,
    /// Which part a voxel of a body (by its place in the vehicle's
    /// document) belongs to, for what can be pressed: the original finds
    /// the body by the index a request gives, then the voxel in it
    /// (0x1405F4F46, 0x1405F684F).
    pressable: HashMap<(u32, [i32; 3]), u32>,
    /// What drives the vehicle: the parts of the kinds that do, with the
    /// torque net between them.
    drive: Train,
    /// Which seat a voxel of a body belongs to.
    seats: HashMap<(u32, [i32; 3]), u32>,
    /// What each seat has a character that is no player's do.
    crews: Vec<crew::Crew>,
    /// The connectors (class 17), each of a part.
    connectors: Vec<connector::Connector>,
    /// The laser point sensors, by gate and body, and the links from
    /// them: they look once every vehicle has ticked ([`Logic::look_late`]).
    laser_points: Vec<(u32, u32)>,
    laser_links: Vec<(u32, u32)>,
    /// Whether a radio is among its signals.
    radios: bool,
    /// Whether a heater, a firebox or a furnace is in it.
    stoves: bool,
    /// Links whose ends were not both found.
    pub loose_links: usize,
    /// Those links themselves.
    pub loose: Vec<crate::blueprint::Link>,
    /// Whether a radar is among the gates, and any sensor that looks at
    /// the world.
    radars: bool,
    looks: bool,
    /// Its sonars, by their places among [`Logic::misc`]'s parts.
    sonars: Vec<u32>,
    /// Whether a player sensor is among its gates.
    counts_people: bool,
    /// Radios, advanced radars, monitors, cameras and the like
    /// ([`signal`]).
    signals: Vec<signal::Signal>,
    /// Its laser seekers ([`seeker`]): body, component and which of
    /// `signals`.
    seekers: Vec<(u32, u32, u32)>,
    /// Its friction pads ([`crate::drive::pad`]), which have no slots and
    /// are ticked in the world.
    pads: Vec<crate::drive::pad::Pad>,
    /// The time its scripts may take, with [`crate::chip::LUA_GUARD`].
    purse: crate::chip::Purse,
    /// How long its microprocessors took in the last tick
    /// ([`crate::prof::clock`]).
    chips_took: Took,
    /// The monitors scripts draw on ([`screens`]).
    screens: screens::Screens,
    /// The wires of sound and the parts on them.
    audio: audio::Net,
    /// The older wheels, the doors' leaves and the winches ([`moving`]).
    moving: moving::Moving,
    /// The parts that are holders of equipment ([`Kind::Holder`]).
    holders: Vec<u32>,
    /// What the indicators draw and the laser beacons light
    /// ([`signal::Lamp`]).
    lamps: Vec<signal::Lamp>,
    /// The electric slot of each gate, in the order of [`Logic::gates`].
    gate_electric: Vec<u32>,
    /// The transponder locators that pulsed this tick: body and component
    /// ([`Logic::take_locator_pulses`]).
    locator_pulses: Vec<(u32, u32)>,
    /// Whether any part draws for lamps, buttons and the like while the
    /// drive may sit still, from a vehicle with batteries: its
    /// electricity then runs every tick ([`Logic::tick_bodies`]).
    draws: bool,
    infinite_ammo: bool,
    /// The world's ceasefire setting, applied to weapon firing gates.
    ceasefire: bool,
    /// The configured weapon-DLC gate (the original tracks availability and active state separately).
    weapon_dlc_enabled: bool,
    /// The host's copy ([`Logic::set_weapon_host`]).
    weapon_host: bool,
    /// The electric slots of the components of each body: (body, first,
    /// count), what an EMP reaches ([`Logic::emp`]).
    emp_slots: Vec<(u32, u32, u32)>,
    /// Heaters, signs, tools, handles and the like ([`misc`]).
    misc: misc::Parts,
    /// The rope hooks ([`hook`]).
    hooks: Vec<hook::Hook>,
    /// The mods' parts with a script.
    lua_parts: Vec<lua_part::LuaPart>,
    /// The parts that are no hooks but take ropes (belts, coal chutes:
    /// [`hook::RopePart`]).
    rope_parts: Vec<hook::RopePart>,
    /// Class-44 breeches and ammo-store outputs.
    weapons: weapon::Weapons,
    /// The steam engines ([`crate::steam`]).
    steam: crate::steam::Steam,
    /// The reactors ([`crate::nuclear`]).
    nuclear: crate::nuclear::Nuclear,
    /// The train wheel assemblies (class 36, [`rail_wheels`]).
    rail_wheels: rail_wheels::RailWheels,
    /// The rail junctions' switches set this tick (type-46 gates): node of
    /// the world's rails and its state, for the world to take.
    rail_switches: Vec<(u32, bool)>,
    /// The damage of every component of the vehicle ([`crate::damage`]),
    /// which the parts are handed before they tick ([`damaged`]).
    damage: crate::damage::Damage,
    /// Some component is damaged: without it no part's damage is looked up.
    hurt: bool,
    /// The flicker of the lamps with damage 1 ([`flicker`]).
    flickers: flicker::Flickers,
    /// The fires of its bodies ([`burning`]).
    fires: burning::Fires,
    /// The water and gas through its doors and the holes in it.
    flooding: flooding::Flooding,
    /// Its first-spawn coal and rod fuel came from a tile's stock already
    /// ([`Logic::fill_resources_from`]): the next [`Logic::fill_resources`]
    /// is passed over once.
    resources_filled: bool,
}

/// How the scripts of one vehicle's microprocessors are loaded
/// ([`load_scripts`]): 1 loads them one after the other; anything else
/// (0, the default) side by side as [`crate::par`]'s budget lets them,
/// which `--read-threads` sets (`sw_server::vehicle::READ_THREADS`, which
/// sets this too).
pub static SCRIPT_THREADS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// Loads the microprocessors' scripts ([`crate::chip::ScriptLoad`]), each
/// chip's in its order. Loading one runs its text in a Lua state of its
/// own, which needs nothing but its text and properties: side by side
/// ([`crate::par`], within the one budget of the reading's threads) they
/// come out as one after the other. That is most of a vehicle's logic to
/// read when its scripts do work as they are loaded (a patrol boat's 300
/// scripts of 370 000 instructions each: 4 s on one thread).
/// The scripts share the memory one vehicle's may hold and one player's
/// (`payer`), and with those of the document's other vehicles the time they
/// may take (`loading`).
fn load_scripts(chips: Vec<Vec<crate::chip::ScriptLoad>>, loading: &sw_script::room::Loading, payer: u64) -> Vec<Vec<sw_script::Script>> {
    let room = sw_script::room::CHIPS.room(payer);
    let all: Vec<(usize, &crate::chip::ScriptLoad)> = chips.iter().enumerate().flat_map(|(k, loads)| loads.iter().map(move |l| (k, l))).collect();
    let mut loaded: Vec<Option<sw_script::Script>> = if SCRIPT_THREADS.load(std::sync::atomic::Ordering::Relaxed) == 1 {
        all.iter().map(|(_, l)| Some(l.load(&room, loading))).collect()
    } else {
        // Each thread takes the next not taken; each script goes back to
        // its place.
        crate::par::map(all.len(), || (0..all.len()).collect(), |i| Some(all[i].1.load(&room, loading)))
    };
    let mut out: Vec<Vec<sw_script::Script>> = chips.iter().map(|loads| Vec::with_capacity(loads.len())).collect();
    for ((k, _), script) in all.iter().zip(loaded.iter_mut()) {
        out[*k].push(script.take().expect("every script loaded"));
    }
    out
}

impl Logic {
    /// The logic of a vehicle as built. Components of kinds the catalog
    /// does not have take no part.
    pub fn of(plan: &Blueprint, catalog: &mut Catalog) -> Logic {
        let mut logic = Logic::default();
        // Each connector's definition and cells, for the tracks' chains.
        let mut track_cells: Vec<(std::sync::Arc<str>, Vec<[i32; 3]>)> = Vec::new();
        // Which torque connections are joined: for every vehicle, also
        // one whose state cannot be laid out.
        let timed = crate::prof::zone(crate::prof::Zone::ReadShafts);
        let shafts = Shafts::of(plan, catalog);
        logic.drive.net.set_islands(shafts.islands);
        drop(timed);
        let timed = crate::prof::zone(crate::prof::Zone::ReadPairs);
        let joints = joint::pairs(plan, catalog);
        logic.fires.set_partners(&joints);
        drop(timed);
        let timed = crate::prof::zone(crate::prof::Zone::ReadWiring);
        // Which jet parts hand air to which, and the fuel islands of solid
        // rockets.
        let jets = wiring::jets(plan, catalog);
        let rockets = wiring::rockets(plan, catalog);
        // The electric networks, and the groups of modular engines
        // (`crate::drive::power`, `crate::drive::modular`).
        let electric = Wiring::of(plan, catalog);
        drop(timed);
        let timed = crate::prof::zone(crate::prof::Zone::ReadEngines);
        logic.drive.modular = Engines::of(plan, catalog);
        logic.steam = crate::steam::Steam::of(plan, catalog);
        drop(timed);
        let timed = crate::prof::zone(crate::prof::Zone::ReadFluids);
        logic.drive.fluids = crate::fluid::net::Fluids::of(plan, catalog, &electric);
        drop(timed);
        let _parts = crate::prof::zone(crate::prof::Zone::ReadParts);
        logic.drive.fixed = plan.is_static;
        logic.drive.jets = jets.chains.iter().map(|(_, chain)| chain.clone()).collect();
        logic.drive.islands = rockets.islands.clone();
        // Of each crank group its body, and how many members it has and
        // the sum of their places: where its noise comes from.
        let mut cranks: Vec<(u32, f64, [f64; 3])> = vec![(0, 0.0, [0.0; 3]); logic.drive.modular.e.len()];
        let mut seat_slots = vec![(true, NUMBER); 10];
        seat_slots.extend([(true, ON_OFF); 2 + HOTKEYS]);
        seat_slots.push((true, COMPOSITE));
        // (voxel, what it carries, gives or takes) -> the slot's value,
        // and whether the component is at that voxel itself.
        let mut nodes: HashMap<([i32; 3], u32, bool), (u32, bool)> = HashMap::default();
        // The microprocessors' scripts, loaded after the loop, side by side
        // ([`load_scripts`]): each chip's, in its order.
        let mut scripts_later: Vec<Vec<crate::chip::ScriptLoad>> = Vec::new();
        // Each body's closed compartments, worked out for the first
        // component that asks.
        let mut compartments: Vec<Option<Vec<[i32; 3]>>> = vec![None; plan.bodies.len()];
        let mut previous = u32::MAX;
        for (b, body) in plan.bodies.iter().enumerate() {
            for (c, component) in body.components.iter().enumerate() {
                logic.note_owner(previous);
                previous = (b as u32) << 20 | c as u32;
                let Ok(definition) = catalog.get(&component.definition) else { continue };
                if let Some(part) = hook::RopePart::new(&definition, component, (b as u32, c as u32)) {
                    logic.rope_parts.push(part);
                }
                if definition.class == crate::drive::pad::CLASS_FRICTION_BLOCK {
                    logic.pads.push(crate::drive::pad::Pad::new(b as u32, component, plan.drive(b, c).grip_factor));
                    continue;
                }
                if definition.class == CLASS_MICROPROCESSOR {
                    // What it is made of is the component's own; one that
                    // says nothing of it (as those from a workbench do,
                    // whose insides are passed over) takes no part.
                    let Some(inside) = plan.chip(b, c) else { continue };
                    let timed = crate::prof::zone(crate::prof::Zone::ReadChips);
                    let (mut chip, later) = Chip::new_without_scripts(inside);
                    scripts_later.push(later);
                    drop(timed);
                    // Its slots follow each other in the lists of values,
                    // in the order the microprocessor has them.
                    let first = [logic.bools.len(), logic.numbers.len(), logic.composites.len()];
                    let [bools, numbers, composites] = chip.slot_counts();
                    logic.bools.resize(first[0] + bools, false);
                    logic.numbers.resize(first[1] + numbers, 0.0);
                    logic.composites.resize(first[2] + composites, Composite::default());
                    chip.place(first.map(|place| place as u32));
                    let mut next = first;
                    for slot in chip.slots() {
                        let of_kind = match slot.kind {
                            ON_OFF => 0,
                            NUMBER => 1,
                            _ => 2,
                        };
                        // Its nodes are mirrored as its own definition
                        // says, and all lie on it.
                        let voxel = turned(component, slot.position);
                        if !matches!(nodes.get(&(voxel, slot.kind, slot.is_output)), Some((_, true))) {
                            nodes.insert((voxel, slot.kind, slot.is_output), (next[of_kind] as u32, true));
                        }
                        next[of_kind] += 1;
                    }
                    logic.parts.push(Part { body: b as u32, component: c as u32, kind: Kind::Chip { chip: logic.chips.len() as u32 } });
                    logic.chips.push(chip);
                    continue;
                }
                // Slots in the class's order: gives or takes, and what.
                let (flags, drive) = (definition.flags, &definition.drive);
                let scripted = if definition.class == lua_part::CLASS_LUA { lua_part::slots(&definition) } else { Vec::new() };
                let slots: &[(bool, u32)] = match definition.class {
                    lua_part::CLASS_LUA => &scripted,
                    CLASS_BUTTON => &[(false, ON_OFF), (true, ON_OFF), (false, ON_OFF), (true, NUMBER), (true, NUMBER)],
                    CLASS_LIGHT => &[(false, ON_OFF)],
                    CLASS_INDICATOR => &[(false, NUMBER), (false, NUMBER), (false, ON_OFF)],
                    // Every type of it has them all.
                    CLASS_GATE => &gate::SLOTS,
                    // What drives (`drive_chain.md`; the slots are the
                    // classes' in `classes.in`). A seat: two looks and
                    // eight axes, occupied, trigger and 48 hotkeys, and
                    // all of it as one composite.
                    CLASS_SEAT => &seat_slots,
                    // The force emitters: on water, and on air.
                    CLASS_FORCE_EMITTER => &[(false, NUMBER); 3],
                    // What flies (`classes.in`): a gyro's four axes in,
                    // auto-hover, four out; a jet part's on/off and two
                    // numbers in, three numbers out (a duct is no part);
                    // a rocket part's trigger, fuel remaining, composite
                    // and three numbers in.
                    CLASS_GYRO => &[(false, NUMBER), (false, NUMBER), (false, NUMBER), (false, NUMBER), (false, ON_OFF), (true, NUMBER), (true, NUMBER), (true, NUMBER), (true, NUMBER)],
                    CLASS_JET if definition.flight.jet_engine_component_type != JET_DUCT => {
                        &[(false, ON_OFF), (false, NUMBER), (false, NUMBER), (true, NUMBER), (true, NUMBER), (true, NUMBER)]
                    }
                    CLASS_ROCKET => &[(false, ON_OFF), (true, NUMBER), (false, COMPOSITE), (false, NUMBER), (false, NUMBER), (false, NUMBER)],
                    CLASS_ENGINE => &[(false, NUMBER), (false, ON_OFF), (true, NUMBER), (true, NUMBER)],
                    CLASS_RUDDER => &[(false, NUMBER)],
                    // The electric parts: `1_axis`, `bool_axis` and the
                    // number out ("Throttle", "Relay State", "Charge",
                    // "Output").
                    CLASS_ELECTRIC => &[(false, NUMBER), (false, ON_OFF), (true, NUMBER)],
                    // The four value slots of a class-52 module. The class binder
                    // explicitly selects type-1 number and type-5 composite nodes;
                    // the shared collector sub_14024C350 registers type-0 bool,
                    // type-2 torque and type-4 electric nodes separately.
                    CLASS_MODULAR => &[(false, ON_OFF), (false, NUMBER), (true, NUMBER), (true, COMPOSITE)],
                    CLASS_TORQUE => &[(false, NUMBER), (false, ON_OFF), (true, NUMBER), (true, NUMBER)],
                    // A steam part's on/off and its three numbers out
                    // (`sub_14031E9E0`).
                    crate::steam::CLASS_STEAM => &[(false, ON_OFF), (true, NUMBER), (true, NUMBER), (true, NUMBER)],
                    // A reactor part's two numbers out, its on/off and its
                    // number in (`sub_14032FFF0`).
                    crate::nuclear::CLASS_NUCLEAR => &[(true, NUMBER), (true, NUMBER), (false, ON_OFF), (false, NUMBER)],
                    // Every composite type has them (`classes.in`).
                    // every weapon type (barrels, belts, warheads too).
                    weapon::CLASS_WEAPON => {
                        &[(false, ON_OFF), (false, ON_OFF), (false, NUMBER), (true, ON_OFF), (true, ON_OFF), (true, NUMBER)]
                    }
                    CLASS_PANEL => &[(false, COMPOSITE), (true, COMPOSITE), (false, ON_OFF)],
                    // A turning light: the lamp's, then its "Rotation".
                    parts::CLASS_LIGHT_DYNAMIC => &[(false, ON_OFF), (false, COMPOSITE), (false, NUMBER)],
                    // A manual valve or pump: what a press does needs no
                    // slot (its fluid slots are the fluids').
                    CLASS_FLUID if definition.water_component_type == 22 => &[],
                    // A reaction wheel's "Rotation", a parachute's "Deploy".
                    parts::CLASS_STABILIZER => &[(false, NUMBER)],
                    parts::CLASS_PARACHUTE => &[(false, ON_OFF)],
                    // Before the signal parts: the tool is of [`misc`].
                    class if misc::slots(class, definition.flags).is_some() => misc::slots(class, definition.flags).unwrap_or(&[]),
                    class if signal::is_signal(class) => signal::slots(class),
                    CLASS_WHEEL_ADVANCED => &[(false, ON_OFF), (false, NUMBER), (false, NUMBER)],
                    connector::CLASS_CONNECTOR => &connector::SLOTS,
                    crate::fluid::net::CLASS_FLUID => &crate::fluid::net::FLUID_SLOTS,
                    crate::fluid::net::CLASS_PUMP => &crate::fluid::net::PUMP_SLOTS,
                    // The "a" half of a joint: one slot of each kind, for
                    // the first node of it (`joints.md`, 2.4).
                    joint::CLASS_JOINT if joints.iter().any(|p| p.a == (b, c)) => &[(false, NUMBER), (false, ON_OFF), (false, ON_OFF), (true, NUMBER)],
                    class if moving::slots(class, joints.iter().any(|p| p.a == (b, c))).is_some() => {
                        moving::slots(class, true).unwrap_or(&[])
                    }
                    // A holder of equipment: no logic slots, its electric
                    // slot charges what it holds.
                    crate::state::CLASS_HOLDER => &[],
                    // A rope hook: by its subtype (`sub_1402C7620`).
                    hook::CLASS_ROPE_HOOK => hook::slot_kinds(definition.logic_gate_subtype),
                    _ => continue,
                };
                // The n-th slot of a direction and kind has the n-th node
                // of that direction and kind.
                let mut taken = [[0usize; 3]; 2];
                let mut places: Vec<u32> = Vec::with_capacity(slots.len());
                let mut bound: Vec<bool> = Vec::with_capacity(slots.len());
                for &(is_output, kind) in slots {
                    let of_kind = match kind {
                        ON_OFF => 0,
                        NUMBER => 1,
                        _ => 2,
                    };
                    let values = [logic.bools.len(), logic.numbers.len(), logic.composites.len()][of_kind] as u32;
                    match of_kind {
                        0 => logic.bools.push(false),
                        1 => logic.numbers.push(0.0),
                        _ => logic.composites.push(Composite::default()),
                    }
                    places.push(values);
                    let nth = &mut taken[is_output as usize][of_kind];
                    let node = definition.nodes.iter().filter(|n| n.is_output == is_output && n.kind == kind).nth(*nth);
                    *nth += 1;
                    bound.push(node.is_some());
                    let Some(node) = node else { continue };
                    let voxel = component.place(node.position);
                    let here = definition.voxels.iter().any(|v| component.place(v.position) == voxel);
                    match nodes.get(&(voxel, kind, is_output)) {
                        Some((_, true)) => {}
                        Some(_) if !here => {}
                        _ => {
                            nodes.insert((voxel, kind, is_output), (values, here));
                        }
                    }
                }
                let part = logic.parts.len() as u32;
                let kind = match definition.class {
                    // Its connections for the nodes of each kind, in their
                    // order (`sub_1402A0650`).
                    lua_part::CLASS_LUA => {
                        let count = |kind: u32| definition.nodes.iter().filter(|n| n.kind == kind).count() as u32;
                        let shafts = (0..count(crate::drive::shafts::TORQUE_NODE))
                            .map(|rank| logic.drive.net.add_slot(shafts.island(b, c, rank)) as u32)
                            .collect();
                        let ends = lua_part::Ends {
                            shafts,
                            pipes: logic.drive.fluids.connections(b, c).collect(),
                            wires: (0..count(power::ELECTRIC_NODE)).map(|k| electric.slot(b, c, k)).collect(),
                            contents: [crate::fluid::Volume::empty(0.0); 4],
                            sounds: definition.sounds,
                            mount: Some(crate::drive::Mount::new(component.position, component.rotation, component.mirror, [0.0; 3])),
                            ..lua_part::Ends::of(&definition, &places)
                        };
                        let source = definition.script.clone().unwrap_or_else(|| [].into());
                        let one = lua_part::LuaPart::new(b as u32, source, ends, logic.lua_parts.first(), catalog.payer());
                        logic.lua_parts.push(one);
                        Kind::Lua { lua: logic.lua_parts.len() as u32 - 1 }
                    }
                    weapon::CLASS_WEAPON => {
                        let weapon = logic.weapons.add(&definition, &places);
                        logic.weapons.place(weapon, b, c, plan, electric.slot(b, c, 0));
                        Kind::Weapon { weapon }
                    }
                    CLASS_BUTTON => {
                        let mut settings = plan.buttons.iter().find(|s| (s.body, s.component) == (b, c)).copied().unwrap_or(ButtonSettings { body: b, component: c, ..ButtonSettings::UNSTATED });
                        let output_float = lever_start(&mut settings);
                        for voxel in &definition.voxels {
                            logic.pressable.entry((b as u32, component.place(voxel.position))).or_insert(part);
                        }
                        logic.pressable.entry((b as u32, component.position)).or_insert(part);
                        logic.bools[places[1] as usize] = settings.default_state;
                        Kind::Button(Button {
                            kind: definition.button_type,
                            inputs: [places[0], places[2]],
                            press: places[1],
                            floats: [places[3], places[4]],
                            input_from_world: false,
                            input_from_world_2: false,
                            input_from_world_processed: false,
                            input_from_node: false,
                            input_from_node_2: false,
                            button_is_on: settings.default_state,
                            latches: [false; 2],
                            key_anim_value: if settings.default_state { 1.0 } else { 0.0 },
                            output_float,
                            settings,
                            electric: electric.slot(b, c, 0),
                            output_float_2: 0.0,
                            new_value: false,
                            pulse: 0,
                        })
                    }
                    CLASS_LIGHT => Kind::Light { input: places[0], light_is_on: false, electric: electric.slot(b, c, 0) },
                    // An instrument panel takes presses on its buttons and
                    // switches (`sub_1402B4BB0`).
                    CLASS_PANEL if definition.composite_type == 2 => {
                        for voxel in &definition.voxels {
                            logic.pressable.entry((b as u32, component.place(voxel.position))).or_insert(part);
                        }
                        logic.pressable.entry((b as u32, component.position)).or_insert(part);
                        Kind::Panel {
                            input: places[0],
                            output: places[1],
                            displays: plan.drive(b, c).displays,
                            shown: [Shown::default(); 4],
                            gauges: true,
                            backlight: places[2],
                            electric: electric.slot(b, c, 0),
                            powered: false,
                            light_is_on: false,
                        }
                    }
                    // The colour lights; the other composite types do
                    // nothing in their tick (`sub_1402B29A0`).
                    CLASS_PANEL if definition.composite_type <= 1 => {
                        let settings = plan.drive(b, c);
                        let channels = [0, 1, 2].map(|k| settings.input_ch[k].unwrap_or(k as u32));
                        Kind::ColourLight(parts::ColourLight {
                            input: places[0],
                            electric: electric.slot(b, c, 0),
                            channels,
                            mode: settings.color_mode.unwrap_or(0),
                            light_is_on: false,
                        })
                    }
                    CLASS_PANEL => continue,
                    parts::CLASS_LIGHT_DYNAMIC => {
                        let settings = plan.drive(b, c);
                        Kind::LightDynamic(parts::LightDynamic::new(
                            places[0],
                            places[2],
                            electric.slot(b, c, 0),
                            settings.rotation_speed.unwrap_or(1.0),
                            flags & parts::FLAG_SPINS != 0,
                            [drive.dynamic_min_rotation, drive.dynamic_max_rotation],
                            drive.dynamic_rotation_axes,
                            component.mirror,
                        ))
                    }
                    class if misc::slots(class, definition.flags).is_some() => {
                        let cells = definition.voxels.iter().map(|v| component.place(v.position)).chain([component.position]);
                        let index = logic.misc.add(&definition, b as u32, component.position, cells, &places, electric.slot(b, c, 0));
                        if class == misc::CLASS_MAGALL {
                            logic.misc.set_magall_face(index, component.position, component.rotation, definition.connector.magnet_offset);
                        }
                        if class == misc::CLASS_TRAIN {
                            // Its torque slot (`+408`, node `+432`) as a
                            // class-4 wheel's.
                            let slot = logic.drive.net.add_slot(shafts.island(b, c, 0)) as u32;
                            let params = rail_wheels::Params::of(&definition, component);
                            let wheel = logic.rail_wheels.add(params, b as u32, c as u32, [places[0], places[1], places[2]], slot);
                            logic.misc.set_train(index, wheel);
                        }
                        if class == misc::CLASS_OIL_RIG {
                            logic.misc.set_torque(index, logic.drive.net.add_slot(shafts.island(b, c, 0)) as u32);
                            // The world's pass over the drill rods places
                            // the part by its grid's origin.
                            logic.misc.set_mount(index, Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]));
                            let pipes = logic.drive.fluids.pipes(b, c);
                            if let Some((_, rig)) = logic.misc.rig_mut(index) {
                                rig.spawn_rod = plan.drive(b, c).spawn_rod.unwrap_or(true);
                                rig.pipes = [pipes[0], pipes[1]];
                            }
                        }
                        if matches!(class, misc::CLASS_FISH_FINDER | misc::CLASS_LOBSTER_POT | misc::CLASS_TOOL) {
                            // The frames count from the grid's origin.
                            logic.misc.set_mount(index, Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]));
                        }
                        if class == misc::CLASS_SONAR {
                            logic.misc.set_mount(
                                index,
                                Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]),
                            );
                            logic.acoustic_emitters.push(AcousticEmitter {
                                body: b as u32,
                                at: component.position.map(|v| f64::from(v as f32 * crate::definition::VOXEL)),
                                kind: AcousticKind::Sonar(index),
                            });
                            logic.sonars.push(index);
                        }
                        Kind::Misc { misc: index }
                    }
                    class if signal::is_signal(class) => {
                        let mount = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
                        let radios = logic.signals.iter().filter(|s| matches!(s, signal::Signal::Radio(_))).count() as u32;
                        let Some(mut made) = signal::Signal::new(&definition, mount, &places, &bound, plan.signal(b, c), radios) else { continue };
                        made.wire(electric.slot(b, c, 0));
                        if let signal::Signal::Camera(camera) = &mut made {
                            camera.on = b as u32;
                        }
                        if class == signal::CLASS_MONITOR || class == signal::CLASS_SCOPE {
                            for voxel in &definition.voxels {
                                logic.pressable.entry((b as u32, component.place(voxel.position))).or_insert(part);
                            }
                            logic.pressable.entry((b as u32, component.position)).or_insert(part);
                        }
                        if class == signal::CLASS_RADAR && definition.signal.radar_type == seeker::SEEKER {
                            logic.seekers.push((b as u32, c as u32, logic.signals.len() as u32));
                        } else {
                            logic.radars |= class == signal::CLASS_RADAR;
                        }
                        logic.looks |= made.looks();
                        logic.radios |= class == signal::CLASS_RADIO;
                        logic.signals.push(made);
                        Kind::Signal { signal: logic.signals.len() as u32 - 1 }
                    }
                    crate::fluid::net::CLASS_FLUID | crate::fluid::net::CLASS_PUMP => {
                        if definition.class == CLASS_FLUID && matches!(definition.water_component_type, 21 | 22) {
                            for voxel in &definition.voxels {
                                logic.pressable.entry((b as u32, component.place(voxel.position))).or_insert(part);
                            }
                            logic.pressable.entry((b as u32, component.position)).or_insert(part);
                        }
                        match logic.drive.fluids.bind(b, c, &places) {
                            Some(fluid_part) => {
                                if definition.class == CLASS_FLUID && matches!(definition.water_component_type, crate::fluid::net::WATER_JET | crate::fluid::net::IMPELLER_PUMP | crate::fluid::net::CENTRIFUGAL_SEPARATOR)
                                    && definition.nodes.iter().any(|node| node.kind == 2)
                                {
                                    // Water jet (11), impeller pump (14), and separator (28)
                                    // use their first torque node at comp+768.
                                    let slot = logic.drive.net.add_slot(shafts.island(b, c, 0)) as u32;
                                    logic.drive.fluids.parts[fluid_part as usize].torque_slot = slot;
                                }
                                Kind::Fluid { part: fluid_part }
                            }
                            None => continue,
                        }
                    },
                    connector::CLASS_CONNECTOR => {
                        let mut made = connector::Connector::new(b, c, component, &definition, &places);
                        // Its first electric node and its first torque
                        // node (`sub_1402E3580`); the ordinance type as the
                        // document sets it.
                        made.electric = electric.slot(b, c, 0);
                        if definition.nodes.iter().any(|n| n.kind == 2) {
                            made.shaft = logic.drive.net.add_slot(shafts.island(b, c, 0)) as u32;
                        }
                        made.ordinance = plan.drive(b, c).ordinance_type.unwrap_or(0);
                        made.fluid = logic.drive.fluids.pipes(b, c)[0];
                        logic.connectors.push(made);
                        track_cells.push((component.definition.clone(), definition.voxels.iter().map(|v| component.place(v.position)).chain([component.position]).collect()));
                        let cells = definition.voxels.iter().map(|v| component.place(v.position)).chain([component.position]);
                        logic.misc.hold(b as u32, cells, misc::Hold::Connector(logic.connectors.len() as u32 - 1));
                        Kind::Connector { connector: logic.connectors.len() as u32 - 1 }
                    }
                    class if moving::slots(class, true).is_some() => {
                        let slot = if class == crate::drive::disc::CLASS_WHEEL { logic.drive.net.add_slot(shafts.island(b, c, 0)) as u32 } else { u32::MAX };
                        let pair = joints.iter().position(|p| p.a == (b, c)).map(|i| (i as u32, joints[i].b));
                        let other = pair.and_then(|(_, (ob, oc))| plan.bodies.get(ob)?.components.get(oc));
                        let settings = plan.drive(b, c);
                        let wire = electric.slot(b, c, 0);
                        let pair = pair.map(|(i, (ob, _))| (i, ob as u32));
                        match logic.moving.add(&definition, b as u32, c as u32, component, other, &places, &settings, slot, wire, pair) {
                            Some(which) => Kind::Moving(which),
                            None => continue,
                        }
                    }
                    hook::CLASS_ROPE_HOOK => {
                        let mount = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
                        let mut made = hook::Hook::new(&definition, &places, &bound, component.position, mount);
                        made.place_ropes(&definition, component, (b as u32, c as u32), plan.drive(b, c).input_velocity);
                        made.electric = [electric.slot(b, c, 0), electric.slot(b, c, 1)];
                        let pipes = logic.drive.fluids.pipes(b, c);
                        made.fluid = [pipes[0], pipes[1]];
                        logic.hooks.push(made);
                        Kind::Hook { hook: logic.hooks.len() as u32 - 1, electric: electric.slot(b, c, 0) }
                    }
                    // What it holds is as its spawn filled it; the block
                    // keeps it, and the server reads it in before each
                    // tick ([`Logic::read_holders`]).
                    crate::state::CLASS_HOLDER => {
                        logic.holders.push(part);
                        Kind::Holder {
                            electric: electric.slot(b, c, 0),
                            fluid: logic.drive.fluids.pipes(b, c)[0],
                            buffer: crate::fluid::Volume::empty(crate::item::HOLDER_OXYGEN_BUFFER),
                            item: crate::item::Item::new(definition.inventory_default_item, [255; 4]),
                            damaged: false,
                        }
                    }
                    CLASS_INDICATOR => {
                        let siren = (definition.indicator_type == INDICATOR_SIREN).then_some(0.0);
                        if signal::Lamp::of(definition.indicator_type) {
                            let beacon = (definition.indicator_type == signal::INDICATOR_BEACON).then(|| {
                                let mount = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
                                (mount, plan.gate(b, c).is_some_and(|g| g.is_infrared))
                            });
                            logic.lamps.push(signal::Lamp { part, electric: electric.slot(b, c, 0), draws: true, beacon });
                        }
                        Kind::Indicator { axes: [places[0], places[1]], on_off: places[2], value_f32: 0.0, value_f32_2: 0.0, value_bool: false, siren, electric: electric.slot(b, c, 0) }
                    }
                    // Its networks, its two shafts and its electric
                    // connection; filled as the spawn fills it.
                    crate::steam::CLASS_STEAM => {
                        let settings = plan.drive(b, c);
                        let mut made = crate::steam::Part::new(&definition, settings.fluid_fill.unwrap_or(1.0), settings.starting_rotation.unwrap_or(0.0));
                        (made.c, made.p) = logic.steam.groups(b, c);
                        made.fluid.copy_from_slice(&logic.drive.fluids.pipes(b, c)[..5]);
                        made.bool_in = places[0];
                        made.outputs = [places[1], places[2], places[3]];
                        made.coal_fill = settings.coal_fill.unwrap_or(1.0).max(0.0).min(1.0);
                        made.ore_filter = settings.ore_filter.map(|f| f.unwrap_or(u64::MAX));
                        made.convert_type = settings.convert_type.unwrap_or(0);
                        made.body_index = b as u32;
                        made.component_index = c as u32;
                        made.voxel_position = component.position;
                        made.torque = [0, 1].map(|rank| logic.drive.net.add_slot(shafts.island(b, c, rank)) as u32);
                        // A turbine's two shafts are each other's partners,
                        // as a gearbox's at one to one (0x14031EBC1..
                        // 0x14031EBE8; its `S+72` of 1e6 is not modelled).
                        if made.kind == crate::steam::TURBINE && definition.nodes.iter().filter(|n| n.kind == 2).count() >= 2 {
                            logic.drive.net.bridge(made.torque[0] as usize, made.torque[1] as usize, 1.0);
                        }
                        made.electric = electric.slot(b, c, 0);
                        made.mount = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
                        made.position = made.mount.position;
                        made.fed = logic.steam.fed(b, c);
                        if made.kind == crate::steam::HOPPER {
                            // Case 5 (`sub_1400C8BB0`, `sub_1400C8B40`, the
                            // corners turned and the smaller and greater of
                            // each axis taken, `sub_1400C8AC0`/`8B00`).
                            let (low, high) = (definition.voxel_min, definition.voxel_max);
                            let corners = [
                                [low[0] as f32 - 0.5, high[1] as f32 + 0.5, low[2] as f32 - 0.5],
                                [high[0] as f32 + 0.5, high[1] as f32 + 1.5, high[2] as f32 + 0.5],
                            ]
                            .map(|v| component.place_point(v.map(|x| x * crate::definition::VOXEL)));
                            made.intake = Some([
                                [0, 1, 2].map(|i| corners[0][i].min(corners[1][i])),
                                [0, 1, 2].map(|i| corners[0][i].max(corners[1][i])),
                            ]);
                        }
                        made.fill();
                        let index = logic.steam.parts.len() as u32;
                        for voxel in &definition.voxels {
                            logic.steam.cells.entry((b as u32, component.place(voxel.position))).or_insert(index);
                        }
                        logic.steam.parts.push(made);
                        Kind::Steam { steam: logic.steam.parts.len() as u32 - 1 }
                    }
                    crate::nuclear::CLASS_NUCLEAR => {
                        let settings = plan.drive(b, c);
                        let mut made = crate::nuclear::Part::new(&definition, settings.fuel_spawn.unwrap_or(1.0));
                        made.outputs = [places[0], places[1]];
                        (made.release, made.target) = (places[2], places[3]);
                        made.position = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]).position;
                        made.voxel = component.position;
                        made.up = [component.rotation[3], component.rotation[4], component.rotation[5]];
                        // The scan of the vehicle manager takes every
                        // class-54 part as a connector of its definition's
                        // `connector_type` (0 for the stock three).
                        made.mount = Some(connector::Connector::new(b, c, component, &definition, &[]));
                        Kind::Nuclear { nuclear: logic.nuclear.push(b, c, made) }
                    }
                    // Its slots of a kind follow each other; where it is
                    // counts from the origin of the vehicle's grid, as
                    // for the parts that drive.
                    CLASS_GATE => {
                        let mount = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
                        let slots = [places[0], places[2], places[5]];
                        let mut made = Gate::new(definition.logic_gate_type, plan.gate(b, c), slots, &mount, &mut logic.programs, &mut logic.bools, &mut logic.numbers);
                        made.fit(&definition, plan.gate(b, c));
                        made.flicker_phase = gate::flicker_phase(component.position);
                        logic.radars |= made.gate_type == sensor::types::RADAR;
                        logic.looks |= sensor::is_world_sensor(u32::from(made.gate_type));
                        if made.gate_type == sensor::types::LASER_POINT {
                            logic.laser_points.push((logic.gates.len() as u32, b as u32));
                        }
                        logic.counts_people |= made.gate_type == sensor::types::PLAYER;
                        if made.gate_type == 60 {
                            logic.acoustic_emitters.push(AcousticEmitter {
                                body: b as u32,
                                at: mount.position.map(f64::from),
                                kind: AcousticKind::Jammer(logic.gates.len() as u32),
                            });
                        }
                        if made.gate_type == 58 {
                            logic.moving.add_plate(moving::Plate {
                                body: b as u32,
                                gate: logic.gates.len() as u32,
                                voxel: component.position,
                                rotation: component.rotation.map(|v| v as f32),
                                mirror: component.mirror,
                                resistance: plan.gate(b, c).and_then(|g| g.pressure_sensor_resistance).unwrap_or(moving::PLATE_RESISTANCE),
                            });
                        }
                        logic.gates.push(made);
                        logic.gate_electric.push(electric.slot(b, c, 0));
                        Kind::Gate { gate: logic.gates.len() as u32 - 1 }
                    }
                    // The parts that drive. Where each is counts from the
                    // origin of the vehicle's grid; its torque slots are
                    // those of its torque nodes, in their order.
                    class => {
                        let train = &mut logic.drive;
                        let settings = plan.drive(b, c);
                        let mount = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
                        let mut shaft = |rank: u32| train.net.add_slot(shafts.island(b, c, rank)) as u32;
                        let emitters = &mut logic.acoustic_emitters;
                        let mut noisy = |kind: AcousticKind| emitters.push(AcousticEmitter { body: b as u32, at: mount.position.map(f64::from), kind });
                        let wire = electric.slot(b, c, 0);
                        // Whether its sample cell is in a closed
                        // compartment, for the classes that ask.
                        let inside = matches!(class, CLASS_FORCE_EMITTER | CLASS_RUDDER | CLASS_JET | CLASS_ROCKET)
                            && in_compartment(&mut compartments[b], &body.components, catalog, component, drive.compartment_sample_pos);
                        match class {
                            CLASS_SEAT => {
                                let mut nodes = 0u64;
                                for key in 0..HOTKEYS {
                                    nodes |= u64::from(bound[12 + key]) << key;
                                }
                                let all = (1u64 << HOTKEYS) - 1;
                                let params = SeatParams {
                                    sensitivity: settings.axis_sensitivity.unwrap_or([crate::blueprint::SEAT_SENSITIVITY; 4]),
                                    integrating: settings.integrating,
                                    hotkey_push: settings.hotkey_push,
                                    hotkey_toggle: all & !settings.hotkey_push & !settings.hotkey_off,
                                    trigger_mode: settings.trigger,
                                    hotkey_nodes: nodes,
                                    axis_node: bound[2],
                                    trigger_node: bound[11],
                                    seated_node: bound[10],
                                };
                                let mut state = SeatState::default();
                                state.input.trim = settings.trims;
                                let seat = train.seats.len() as u32;
                                for voxel in &definition.voxels {
                                    logic.seats.entry((b as u32, component.place(voxel.position))).or_insert(seat);
                                }
                                logic.seats.entry((b as u32, component.position)).or_insert(seat);
                                let pipe = train.fluids.pipes(b, c)[0];
                                let air = crate::fluid::Volume::empty(train::SEAT_AIR);
                                train.seats.push(train::Seat { params, state, occupied: false, numbers: places[0], bools: places[10], composite: places[60], pipe, air });
                                Kind::Seat { seat }
                            }
                            CLASS_ELECTRIC if drive.electric_type <= 1 => {
                                let params = MotorParams { max_force: drive.force_emitter_max_force, magnitude: drive.electric_magnitude };
                                let generator = drive.electric_type != ELECTRIC_MOTOR;
                                let slot = shaft(0);
                                noisy(AcousticKind::Motor(train.motors.len() as u32));
                                train.motors.push(train::Motor { params, state: MotorState::default(), generator, axis: places[0], slot, electric: wire, output: places[2] });
                                Kind::Motor { motor: train.motors.len() as u32 - 1 }
                            }
                            CLASS_ELECTRIC => {
                                // A breaker starts as its builder set it; its
                                // state is its `bool_axis` slot, which a press
                                // turns over (`sub_140314680`, 0x14031384C).
                                let closed = plan.buttons.iter().any(|s| (s.body, s.component) == (b, c) && s.default_state);
                                if drive.electric_type == 3 {
                                    logic.bools[places[1] as usize] = closed;
                                    for voxel in &definition.voxels {
                                        logic.pressable.entry((b as u32, component.place(voxel.position))).or_insert(part);
                                    }
                                    logic.pressable.entry((b as u32, component.position)).or_insert(part);
                                }
                                train.cells.push(train::Cell {
                                    kind: drive.electric_type,
                                    a: wire,
                                    b: electric.slot(b, c, 1),
                                    input: places[1],
                                    output: places[2],
                                    capacity: drive.electric_charge_capacity,
                                    closed,
                                    edge: false,
                                    pressed: false,
                                    damaged: false,
                                    voxels: definition.voxels.len() as f32,
                                    position: mount.position,
                                    // `(0, sy, 0)`, `sy` by the y mirror (0x140313A45).
                                    facing: mount.turn([0.0, mount.signs()[1], 0.0]),
                                });
                                Kind::Cell { cell: train.cells.len() as u32 - 1 }
                            }
                            CLASS_MODULAR => {
                                let mut module = Module::new(&definition, train.modular.groups(b, c));
                                module.electric = wire;
                                module.position = mount.position;
                                // A clutch's "RPS" is its torque slot.
                                if modular::CLUTCHES.contains(&module.kind) {
                                    module.torque = shaft(0);
                                }
                                (module.bool_in, module.float_in, module.float_out, module.composite) = (places[0], places[1], places[2], places[3]);
                                // Its fluid connections, by the facing of the
                                // node the binder takes for each
                                // (`sub_140353F10`), and its manifold buffer.
                                let slots = train.fluids.pipes(b, c);
                                module.fluid_slots = slots;
                                let rank_of = |code: u32| {
                                    let fluid_nodes = definition.nodes.iter().zip(&definition.node_orientations).filter(|(n, _)| n.kind == 3);
                                    fluid_nodes.map(|(_, o)| modular::node_code(*o, u32::from(component.mirror))).position(|c| c == code)
                                };
                                let pipes = modular::pipe_codes(module.kind).map(|code| code.and_then(rank_of).and_then(|r| slots.get(r).copied()).unwrap_or(crate::fluid::NONE));
                                train.modular.fluid.pipes.push(pipes);
                                train.modular.fluid.buffers.push(crate::fluid::Volume::empty(modular::buffer_capacity(module.kind)));
                                if let Some(place) = cranks.get_mut(module.e as usize) {
                                    // The mean of its members' places.
                                    place.0 = b as u32;
                                    place.1 += 1.0;
                                    for k in 0..3 {
                                        place.2[k] += f64::from(module.position[k]);
                                    }
                                }
                                train.modular.modules.push(module);
                                Kind::Module { module: train.modular.modules.len() as u32 - 1 }
                            }
                            CLASS_ENGINE => {
                                let params = EngineParams::new(drive.engine_max_force, drive.electric_magnitude, settings.max_force_scale, settings.rps_limit).with_voxels(definition.flight.voxel_count);
                                let slot = shaft(0);
                                let pipes = train.fluids.pipes(b, c);
                                // The constructor's 20 degrees are read over by the
                                // document's `temp`, 0.0 when it has none
                                // (`sub_140262490`, `sub_140709B70`): an engine of
                                // the game's files starts at 0, and its coolant's
                                // ambient sample warms it (4.77 / 7.94 degrees a few
                                // hundred ticks in, recorded; 13.9 / 17.1 from 20).
                                let mut state = EngineState::new(&params);
                                state.temperature = settings.engine_temp.unwrap_or(0.0);
                                noisy(AcousticKind::Engine(train.engines.len() as u32));
                                train.engines.push(train::Engine {
                                    params,
                                    pipes,
                                    state,
                                    axis: places[0],
                                    starter: places[1],
                                    rps_out: places[2],
                                    temperature_out: places[3],
                                    slot,
                                    electric: wire,
                                    position: mount.position,
                                    compartment: u32::MAX,
                                });
                                Kind::Engine { engine: train.engines.len() as u32 - 1 }
                            }
                            CLASS_WHEEL_ADVANCED => {
                                let plain = WheelSettings::default();
                                let stated = WheelSettings {
                                    grip_factor: settings.grip_factor.unwrap_or(plain.grip_factor),
                                    stiffness_factor: settings.stiffness_factor.unwrap_or(plain.stiffness_factor),
                                    damping_factor: settings.damping_factor.unwrap_or(plain.damping_factor),
                                    wheel_size: settings.wheel_size.unwrap_or(plain.wheel_size),
                                    tyre_pressure: settings.tyre_pressure.unwrap_or(plain.tyre_pressure),
                                    double_wheel: settings.double_wheel,
                                    tire_type: settings.tire_type.unwrap_or(plain.tire_type),
                                };
                                let params = WheelParams::new(definition.mass, flags, drive, &stated, &mount);
                                let slot = shaft(0);
                                train.wheels.push(train::Wheel {
                                    params,
                                    state: WheelState::new(&params),
                                    brake: places[0],
                                    variable_brake: places[1],
                                    steering: places[2],
                                    slot,
                                    body: b as u32,
                                    track: crate::drive::wheel::TrackPlace::new(component.position, component.rotation, component.mirror, drive.wheel_type),
                                });
                                Kind::Wheel { wheel: train.wheels.len() as u32 - 1 }
                            }
                            CLASS_FORCE_EMITTER if flags & FLAG_WATER_PROPELLER == 0 => {
                                let params = RotorParams::new(flags, drive, &definition.flight, settings.blade_count.unwrap_or(4), &mount);
                                let pitch = settings.blade_pitch.filter(|p| p.is_finite()).unwrap_or(drive.force_emitter_default_pitch);
                                // Its first torque node turns it; a coaxial
                                // rotor's second passes the shaft on, one to
                                // one (`flight.md`, 4.4; the bind
                                // `sub_140251D30` 0x140251E41..0x140251E6B).
                                // Step C takes only the first's island
                                // (`comp+472`): one whose first is joined to
                                // nothing does not turn, whatever its second
                                // is joined to.
                                let first = shaft(0);
                                let torque_nodes = definition.nodes.iter().filter(|n| n.kind == 2).count();
                                if torque_nodes >= 2 {
                                    let second = shaft(1);
                                    let [a, b] = [first, second].map(|s| train.net.slots[s as usize].joined());
                                    if a && b {
                                        train.net.bridge(first as usize, second as usize, 1.0);
                                    }
                                }
                                let slot = first;
                                let count = settings.blade_count.unwrap_or(4).clamp(2, 8);
                                let blades = crate::flight::rotor::RotorBlades::of(flags, drive, settings.blade_length.unwrap_or(0.5), count, &mount);
                                noisy(AcousticKind::Rotor(train.rotors.len() as u32, drive.force_emitter_max_force));
                                train.rotors.push(train::Rotor {
                                    params,
                                    state: RotorState::new(pitch),
                                    blade_state: crate::flight::rotor::BladeState::default(),
                                    inputs: places[0],
                                    taken: [0.0; 3],
                                    slot,
                                    body: b as u32,
                                    blades,
                                    inside,
                                });
                                // One with a blade mesh folds when pressed
                                // (`sub_140256DE0`: `(*def)+1360`, flag 2
                                // clear).
                                if definition.flight.blade_mesh && flags & 2 == 0 {
                                    for voxel in &definition.voxels {
                                        logic.pressable.entry((b as u32, component.place(voxel.position))).or_insert(part);
                                    }
                                    logic.pressable.entry((b as u32, component.position)).or_insert(part);
                                }
                                Kind::Rotor { rotor: train.rotors.len() as u32 - 1 }
                            }
                            CLASS_GYRO => {
                                let plain = GyroParams::default();
                                let params = GyroParams {
                                    delta_damping: settings.delta_damping.unwrap_or(plain.delta_damping),
                                    throttle_min: settings.throttle_min.unwrap_or(plain.throttle_min),
                                    throttle_max: settings.throttle_max.unwrap_or(plain.throttle_max),
                                    phase: crate::flight::gyro::phase(component.position),
                                    gyro_type: definition.flight.gyro_type,
                                };
                                train.gyros.push(train::Gyro { params, state: GyroState::default(), inputs: places[0], hover: places[4], outputs: places[5], electric: wire });
                                Kind::Gyro { gyro: train.gyros.len() as u32 - 1 }
                            }
                            CLASS_JET => {
                                let (chain, part) = jets.places.get(&(b, c)).copied().unwrap_or((u32::MAX, 0));
                                let slot = shaft(0);
                                // A duct never turns, but is a source too.
                                noisy(AcousticKind::Jet(if chain == u32::MAX { u32::MAX } else { train.jet_parts.len() as u32 }, drive.engine_max_force));
                                if chain == u32::MAX {
                                    continue;
                                }
                                let fuel = train.fluids.pipes(b, c)[0];
                                let buffer = crate::fluid::Volume::empty(crate::flight::jet::FUEL_BUFFER);
                                train.jet_parts.push(train::JetPart { chain, part, on: places[0], value: places[1], outputs: places[3], slot, body: b as u32, electric: wire, inside, fuel, buffer, fire: false });
                                Kind::Jet { jet: train.jet_parts.len() as u32 - 1 }
                            }
                            CLASS_ROCKET => {
                                let flight = &definition.flight;
                                let island = rockets.member_of.get(&(b, c)).copied();
                                let kind = match flight.rocket_type {
                                    ROCKET_NOZZLE => train::RocketKind::Nozzle {
                                        params: NozzleParams::new(drive, flight, settings.burn_rate.unwrap_or(1.0), &mount),
                                        state: NozzleState::default(),
                                        seed: rockets.seeds.contains(&(b, c)),
                                    },
                                    ROCKET_LIQUID => {
                                        let pipes = train.fluids.pipes(b, c);
                                        let voxels = flight.voxel_count as f32;
                                        let tanks = [crate::fluid::Volume::empty(voxels * 0.002_000_000_1), crate::fluid::Volume::empty(voxels * 0.004_000_000_2)];
                                        train::RocketKind::Liquid { params: LiquidParams::new(drive, flight, &mount), state: LiquidState::default(), tanks, pipes: [pipes[0], pipes[1]] }
                                    }
                                    _ => train::RocketKind::Body,
                                };
                                // Fins: a part with a composite input.
                                let fins = definition
                                    .nodes
                                    .iter()
                                    .any(|n| !n.is_output && n.kind == COMPOSITE)
                                    .then(|| (FinParams::new(drive, settings.fin_factor.unwrap_or(1.0), &mount), FinState::default()));
                                train.rockets.push(train::Rocket {
                                    kind,
                                    island,
                                    voxels: flight.voxel_count,
                                    position: mount.position,
                                    centre: [0.0; 3],
                                    size: [flight.door_side_dist, flight.door_up_dist],
                                    fins,
                                    trigger: places[0],
                                    output: places[1],
                                    composite: places[2],
                                    inputs: places[3],
                                    body: b as u32,
                                    electric: wire,
                                    inside,
                                });
                                Kind::Rocket { rocket: train.rockets.len() as u32 - 1 }
                            }
                            CLASS_FORCE_EMITTER => {
                                let params = PropellerParams::new(flags, drive, settings.blade_count.unwrap_or(4), &mount);
                                let pitch = settings.blade_pitch.filter(|p| p.is_finite()).unwrap_or(drive.force_emitter_default_pitch);
                                let slot = shaft(0);
                                // A water propeller without the flag has its
                                // blades as a body too (`sub_1402505D0`).
                                let count = settings.blade_count.unwrap_or(4).clamp(2, 8);
                                let blades = crate::flight::rotor::RotorBlades::of(flags, drive, settings.blade_length.unwrap_or(0.5), count, &mount);
                                noisy(AcousticKind::Propeller(train.propellers.len() as u32, drive.force_emitter_max_force));
                                train.propellers.push(train::Propeller {
                                    params,
                                    state: PropellerState::new(pitch),
                                    blade_state: crate::flight::rotor::BladeState::default(),
                                    pitch: (flags & FLAG_PITCH_INPUT != 0).then_some(places[0]),
                                    inputs: places[0],
                                    slot,
                                    body: b as u32,
                                    blades,
                                    inside,
                                });
                                Kind::Propeller { propeller: train.propellers.len() as u32 - 1 }
                            }
                            CLASS_RUDDER => {
                                let mut params = RudderParams::weighing(drive, &mount, definition.mass);
                                if let Some(keel) = &mut params.keel {
                                    keel.factor = settings.keel_force_factor.unwrap_or(1.0);
                                }
                                let air = SurfaceParams::new(drive, &mount);
                                train.rudders.push(train::Rudder {
                                    params,
                                    state: RudderState::default(),
                                    air,
                                    air_state: SurfaceState::default(),
                                    input: places[0],
                                    body: b as u32,
                                    electric: wire,
                                    inside,
                                });
                                Kind::Rudder { rudder: train.rudders.len() as u32 - 1 }
                            }
                            parts::CLASS_STABILIZER => {
                                let params = crate::flight::gyro::WheelParams::new(drive.force_emitter_max_force, &mount);
                                train.stabilizers.push(train::Stabilizer { params, input: places[0], electric: wire, body: b as u32 });
                                Kind::Stabilizer { stabilizer: train.stabilizers.len() as u32 - 1 }
                            }
                            parts::CLASS_PARACHUTE => {
                                let params = crate::flight::parachute::ParachuteParams { scale: settings.scale.unwrap_or(0.5), position: mount.position };
                                train.parachutes.push(train::Parachute { params, state: Default::default(), input: places[0], body: b as u32 });
                                Kind::Parachute { parachute: train.parachutes.len() as u32 - 1 }
                            }
                            joint::CLASS_JOINT => {
                                let pair = joints.iter().position(|p| p.a == (b, c)).unwrap_or(0) as u32;
                                let params = joint::Params::of(&definition, component.mirror, &settings, joint::track(plan, catalog, b, c));
                                let (input, bools, output) = (places[0], [places[1], places[2]], places[3]);
                                train.joints.push(train::Joint { params, state: joint::State::default(), pair, input, bools, output, has_output: bound[3], wake: false, electric: wire, pipe: None });
                                let joint = train.joints.len() as u32 - 1;
                                if definition.flags & joint::FLAG_PUMPJACK != 0 {
                                    train.jacks.push(train::Jack {
                                        joint,
                                        slot: train.fluids.pipes(b, c)[0],
                                        sign: if component.mirror & 2 != 0 { -1.0 } else { 1.0 },
                                        range: drive.constraint_range_of_motion,
                                        pressure: drive.pump_pressure,
                                        volume: crate::steam::Volume::empty(0.0),
                                        x: 0.0,
                                    });
                                }
                                Kind::Joint { joint }
                            }
                            _ => {
                                // A gearbox that states no gear has the
                                // one that turns one to one; a clutch has
                                // no other.
                                let gears = settings.gear_ratios.map(|gear| gear.unwrap_or(1));
                                let slots = [shaft(0), shaft(1)];
                                if definition.nodes.iter().filter(|n| n.kind == 2).count() >= 2 {
                                    train.net.bridge(slots[0] as usize, slots[1] as usize, gear_ratio(gears[0]));
                                }
                                train.gears.push(train::Gear {
                                    kind: drive.torque_component_type,
                                    gears,
                                    slots,
                                    input: places[0],
                                    shift: places[1],
                                    outputs: places[2],
                                    electric: wire,
                                    crank: Default::default(),
                                    // `force_emitter_max_force` (`def+2072`,
                                    // 0x14030DACC).
                                    weight: drive.force_emitter_max_force,
                                });
                                // A crank takes presses (`sub_14030E280`).
                                if drive.torque_component_type == 3 {
                                    for voxel in &definition.voxels {
                                        logic.pressable.entry((b as u32, component.place(voxel.position))).or_insert(part);
                                    }
                                    logic.pressable.entry((b as u32, component.position)).or_insert(part);
                                }
                                Kind::Gear { gear: train.gears.len() as u32 - 1 }
                            }
                        }
                    }
                };
                logic.parts.push(Part { body: b as u32, component: c as u32, kind });
            }
        }
        logic.note_owner(previous);
        for (chip, scripts) in logic.chips.iter_mut().zip(load_scripts(scripts_later, &catalog.loading(), catalog.payer())) {
            chip.give_scripts(scripts);
        }
        // The two halves of a joint pass torque from body to body
        // (`crate::joint`).
        logic.drive.join(&joints, &shafts);
        logic.drive.make_tracks();
        logic.assign_crews(plan, catalog);
        logic.nuclear.join(plan, catalog);
        // The bogies, owners and islands of the train wheels, body by body
        // (`sub_1403C5B40`), and the train pistons on their couplings.
        if !logic.rail_wheels.is_empty() {
            for (b, body) in plan.bodies.iter().enumerate() {
                let kinds: Vec<_> = body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect();
                let steam = &logic.steam;
                let coupled = logic.rail_wheels.finish_body(b as u32, body, &kinds, |c| {
                    steam.parts.iter().position(|p| p.body_index == b as u32 && p.component_index == c as u32).map(|p| p as u32)
                });
                for (part, island) in coupled {
                    logic.steam.parts[part as usize].train = island;
                }
            }
        }
        // And fluid, each half that passes it to its partner's connection
        // both ways (`sub_14026B300`, class 7's step B: not with flag 0x80,
        // which every "b" half has; with flag 0x4000 it is a pump jack,
        // [`train::Jack`]).
        for (index, pair) in joints.iter().enumerate().filter(|(_, p)| p.class == joint::CLASS_JOINT) {
            let ((me, other), half) = ((pair.a, pair.b), logic.drive.joints.iter().position(|j| j.pair == index as u32));
            let (Some(half), Some(flags)) =
                (half, plan.bodies.get(me.0).and_then(|body| body.components.get(me.1)).and_then(|c| catalog.get(&c.definition).ok()).map(|d| d.flags))
            else {
                continue;
            };
            let (mine, theirs) = (logic.drive.fluids.pipes(me.0, me.1)[0], logic.drive.fluids.pipes(other.0, other.1)[0]);
            if flags & 0x4080 == 0 && mine != crate::fluid::NONE && theirs != crate::fluid::NONE {
                logic.drive.joints[half].pipe = Some([mine, theirs]);
            }
        }
        logic.couple_jacks(plan, catalog);
        // A winch (class 20, `winch_*`, `water_hose`) passes fluid to its
        // hook the same way, whatever its flags: its step B (vt+856,
        // `sub_1402F6530`) is `sub_1402027B0(comp+560, partner+560, 0, 1,
        // 0, -1)` whenever it has a partner (`comp+328`). The hook ("b"
        // half, class 7 with flag 0x80) passes nothing itself.
        for (index, pair) in joints.iter().enumerate().filter(|(_, p)| p.class == joint::CLASS_WINCH) {
            let (mine, theirs) = (logic.drive.fluids.pipes(pair.a.0, pair.a.1)[0], logic.drive.fluids.pipes(pair.b.0, pair.b.1)[0]);
            if let Some(winch) = logic.moving.winches.iter_mut().find(|w| w.pair == index as u32) {
                winch.pipe = (mine != crate::fluid::NONE && theirs != crate::fluid::NONE).then_some([mine, theirs]);
            }
        }
        // The crank groups are heard before the vehicle's components.
        logic.acoustic_emitters.splice(0..0, cranks.iter().enumerate().map(|(e, (body, count, sum))| AcousticEmitter { body: *body, at: sum.map(|v| v / count.max(1.0)), kind: AcousticKind::Crank(e as u32) }));
        logic.emp_slots = electric.slots_by_body();
        logic.drive.power = electric.grid;
        logic.draws = logic.drive.power.has_stores()
            && (logic.drive.runs_power() || logic.parts.iter().any(|p| match p.kind {
                Kind::Button(_) | Kind::Light { .. } | Kind::Indicator { .. } | Kind::LightDynamic(_) | Kind::ColourLight(_) | Kind::Panel { .. } => true,
                // A loader, and a fed gun above class 0, draw 0.05 for
                // their trigger (`sub_140339C20`).
                Kind::Weapon { weapon } => logic.weapons.draws(weapon),
                Kind::Gate { gate } => {
                    let t = u32::from(logic.gates[gate as usize].gate_type);
                    parts::is_part_gate(t) || parts::gate_draws(t)
                }
                Kind::Signal { signal } => logic.signals[signal as usize].draws(),
                _ => false,
            }));
        logic.drive.settle();
        for link in &plan.links {
            let list = match link.kind {
                ON_OFF => &mut logic.bool_links,
                NUMBER => &mut logic.number_links,
                COMPOSITE => &mut logic.composite_links,
                _ => continue,
            };
            match (nodes.get(&(link.from, link.kind, true)), nodes.get(&(link.to, link.kind, false))) {
                (Some((from, _)), Some((to, _))) => list.push((*from, *to)),
                _ => {
                    logic.loose_links += 1;
                    logic.loose.push(*link);
                }
            }
        }
        logic.stoves = logic.misc.list.iter().any(|part| part.class == misc::CLASS_HEATER) || logic.steam.parts.iter().any(crate::steam::Part::burns);
        let lasers: Vec<u32> = logic.laser_points.iter().map(|&(gate, _)| logic.gates[gate as usize].composites + 1).collect();
        logic.laser_links = logic.composite_links.iter().filter(|(from, _)| lasers.contains(from)).copied().collect();
        // The tracks' chains (`sub_1403BFC10`).
        connector::link_tracks(&mut logic.connectors, &track_cells);
        logic.damage = crate::damage::Damage::of(plan, catalog);
        logic.screens = screens::of(plan, catalog, &logic.parts, &logic.signals, &logic.chips);
        logic.audio = audio::Net::of(plan, catalog, &logic.parts, &logic.gates, &logic.signals, &logic.hooks);
        logic.weapons.join(plan, catalog, &logic.damage);
        logic
    }

    pub fn parts(&self) -> &[Part] {
        &self.parts
    }

    /// Its friction pads.
    pub fn pads(&self) -> &[crate::drive::pad::Pad] {
        &self.pads
    }

    /// How many links carry values.
    pub fn links(&self) -> usize {
        self.bool_links.len() + self.number_links.len() + self.composite_links.len()
    }

    /// For tracing: gives the values made since the last call to the
    /// component `owner` (its body << 20 | its place in the body).
    fn note_owner(&mut self, owner: u32) {
        let lengths = [self.bools.len(), self.numbers.len(), self.composites.len()];
        for (owners, length) in self.owners.iter_mut().zip(lengths) {
            owners.resize(length, owner);
        }
    }

    /// For tracing: which component a value's place belongs to, as its
    /// body and its place in the body, by kind (0 on/off, 1 number, 2
    /// composite).
    pub fn owner(&self, kind: usize, place: u32) -> Option<(u32, u32)> {
        self.owners.get(kind)?.get(place as usize).filter(|o| **o != u32::MAX).map(|o| (o >> 20, o & 0xF_FFFF))
    }

    /// For tracing: the links that carry on/off values, numbers and
    /// composites, each from an output's place to an input's.
    pub fn link_places(&self) -> [&[(u32, u32)]; 3] {
        [&self.bool_links, &self.number_links, &self.composite_links]
    }

    /// The microprocessors, in the order of the parts that are one.
    pub fn chips(&self) -> &[Chip] {
        &self.chips
    }

    /// The gates and sensors of class 16, in the order of the parts that
    /// are one.
    pub fn gates(&self) -> &[Gate] {
        &self.gates
    }

    /// Its sources for the world's step-A pass, as its parts were left by
    /// their last step B. One that makes no noise now is told too: the
    /// original has it in its list, where a sonar's merging meets it.
    pub fn acoustic_sources(&self) -> impl Iterator<Item = Noise> + '_ {
        let train = &self.drive;
        // `sub_1402A6330`: the blades it has left, of eight, when its
        // definition has them count.
        let blades = |scales: bool, active: u32| if scales { active as f32 * 0.125 } else { 1.0 };
        self.acoustic_emitters.iter().filter_map(move |emitter| {
            let strength = match emitter.kind {
                AcousticKind::Jammer(gate) if self.gates[gate as usize].jamming => 170.0,
                AcousticKind::Sonar(index) if matches!(&self.misc.list[index as usize].work, misc::Work::Sonar(sonar) if sonar.active) => 235.0,
                AcousticKind::Jammer(_) | AcousticKind::Sonar(_) => return None,
                AcousticKind::Propeller(index, force) => {
                    let p = &train.propellers[index as usize];
                    ((blades(p.params.blade_count_scales_inertia, p.blade_state.active_count(p.params.blades as u32)) * force) * p.state.prop_vel) / 4000.0
                }
                AcousticKind::Rotor(index, force) => {
                    let r = &train.rotors[index as usize];
                    ((blades(r.params.blade_count_scales_inertia, r.blade_state.active_count(r.params.blades as u32)) * force) * r.state.prop_vel) / 4000.0
                }
                AcousticKind::Engine(index) => {
                    let e = &train.engines[index as usize];
                    (e.params.size * e.state.rps) / 10000.0
                }
                AcousticKind::Jet(index, force) => {
                    let part = train.jet_parts.get(index as usize).and_then(|j| train.jets.get(j.chain as usize)?.parts.get(j.part as usize));
                    (force * part.map_or(0.0, |p| p.rps)) / 10000.0
                }
                AcousticKind::Motor(index) => {
                    let m = &train.motors[index as usize];
                    (m.params.max_force * m.state.rotations_per_second) / 10.0
                }
                AcousticKind::Crank(e) => {
                    let e = &train.modular.e[e as usize];
                    (e.inertia * e.rps) / 10000.0
                }
            };
            Some(Noise { body: emitter.body, at: emitter.at, strength: strength.abs(), off_centre: matches!(emitter.kind, AcousticKind::Crank(_)) })
        })
    }

    /// Whether a sonar is among its parts.
    pub fn sonars(&self) -> bool {
        !self.sonars.is_empty()
    }

    /// Whether a sonar may listen in the coming tick, and whether one may
    /// ping: the world then has to collect what makes noise, or what a ping
    /// comes back from ([`sensor::Sensing::sonar_sources`],
    /// [`sensor::Sensing::sonar_targets`]). Their inputs are already what
    /// the tick finds: links carry after the parts.
    pub fn sonars_want(&self) -> (bool, bool) {
        self.sonars.iter().fold((false, false), |(listens, pings), index| {
            let part = &self.misc.list[*index as usize];
            let misc::Work::Sonar(sonar) = &part.work else { return (listens, pings) };
            let [on, mode] = [0, 1].map(|i| self.bools[part.places[i] as usize]);
            (listens || on && !mode, pings || on && mode && !sonar.active)
        })
    }

    /// Whether any part takes what it gives from where the vehicle's body
    /// is and how it moves: such a vehicle's logic wants to be given the
    /// body's frame ([`Logic::tick_in`]) whenever the body moves, also
    /// when nothing drives it.
    pub fn senses(&self) -> bool {
        // Voices are picked up and heard, and monitors watched, at rest too.
        !self.audio.is_empty()
            || !self.screens.is_idle()
            || !self.lua_parts.is_empty()
            || self.gates.iter().any(|g| gate::is_sensor(u32::from(g.gate_type)) || (g.gate_type == 46 && !g.rail_searched))
            || self.signals.iter().any(signal::Signal::looks)
            // A laser beacon leaves its spot where it is, at rest too.
            || self.lamps.iter().any(|l| l.beacon.is_some())
            || self.misc.looks()
            // A funnel throws from its place, a vacuum's and a drill's
            // sensors are put where they are, at rest or fixed too.
            || self.steam.parts.iter().any(|p| matches!(p.kind, crate::steam::FUNNEL | crate::steam::VACUUM | crate::steam::DRILL))
    }

    /// Whether a part is a radar detector (gate type 56): only the copies
    /// of such a vehicle do anything with event 148.
    pub fn has_radar_detector(&self) -> bool {
        self.gates.iter().any(|g| g.gate_type == 56)
    }

    /// An EMP reaches a body (event 116 on this copy, `sub_1405FA3D0`):
    /// every component of it is handed `ticks` (vtable +1008), which the
    /// base class (`sub_14023EDC0`, 61 classes) adds to the EMP count of
    /// each of its electric slots (`slot+40`); a slot gives
    /// `(300 - emp) / 300` of its level, and the count runs down by one a
    /// tick (vtable +1000, `sub_14023ED70`). The electric class has its
    /// own (`sub_140313F30`): the same, and a breaker (`electric_type` 3)
    /// handed any count but 0 opens (`bool_axis` `+384 = 0`), as if
    /// pressed off.
    pub fn emp(&mut self, body: u32, ticks: i32) {
        for &(b, first, count) in &self.emp_slots {
            if b != body {
                continue;
            }
            for s in first..first + count {
                if let Some(slot) = self.drive.power.slots.get_mut(s as usize) {
                    slot.emp = slot.emp.wrapping_add(ticks);
                }
            }
            if ticks != 0 {
                for c in self.drive.cells.iter().filter(|c| c.kind == 3 && (first..first + count).contains(&c.a)) {
                    if let Some(state) = self.bools.get_mut(c.input as usize) {
                        *state = false;
                    }
                }
            }
        }
    }

    /// Whether it has weapon parts (class 44): they are to be given their
    /// body's frame every tick, to fire from.
    pub fn has_weapons(&self) -> bool {
        !self.weapons.list.is_empty()
    }

    /// The vehicle manager's receiver pass (`sub_14045A130`), first half:
    /// every receiver's `comp+984` cleared.
    pub fn clear_weapon_peers(&mut self) {
        self.weapons.clear_peers();
    }

    /// Its receivers' ends in the world, `frames` by the body of its
    /// document ([`weapon::Weapons::receiver_ends`]).
    pub fn receiver_ends(&self, frames: &[crate::drive::BodyFrame]) -> Vec<weapon::ReceiverEnd> {
        self.weapons.receiver_ends(frames)
    }

    /// Two of its receivers join; `None` for the second: one of another
    /// vehicle.
    pub fn join_receivers(&mut self, a: u32, b: Option<u32>) {
        match b {
            Some(b) => self.weapons.join_receivers(a, b),
            None => self.weapons.join_foreign(a),
        }
    }

    /// The radios, advanced radars, monitors and the like, in the order
    /// of the parts that are one.
    pub fn signals(&self) -> &[signal::Signal] {
        &self.signals
    }

    /// Whether a radar is among its gates: the world then has to collect
    /// what radars can see ([`sensor::Sensing::targets`]).
    pub fn radars(&self) -> bool {
        self.radars
    }

    /// Whether a laser point sensor is among its gates, and a radio among
    /// its signals: what the world comes back to after everybody's tick.
    pub fn has_laser_points(&self) -> bool {
        !self.laser_points.is_empty()
    }

    pub fn has_radios(&self) -> bool {
        self.radios
    }

    /// The look of its laser point sensors at this tick's spots (step C,
    /// v1.15.33 0x140330300), and the links from them, which the original
    /// carries after it.
    pub fn look_late(&mut self, frames: &[BodyFrame], world: &dyn sensor::Sensing) {
        for &(gate, body) in &self.laser_points {
            self.gates[gate as usize].look_late(train::frame(frames, body), world, &mut self.composites);
        }
        for &(from, to) in &self.laser_links {
            self.composites[to as usize] = self.composites[from as usize];
        }
    }

    /// Whether a reactor's part is in it: its fuel rods are on the world's
    /// lists ([`crate::hazards::Hazards::take_rods`]).
    pub fn has_nuclear(&self) -> bool {
        !self.nuclear.parts.is_empty()
    }

    /// Whether a heater, a firebox or a furnace is in it, which warm the
    /// place around them ([`crate::hazards::Hazards::take_stoves`]).
    pub fn has_stoves(&self) -> bool {
        self.stoves
    }

    /// The records its radios left this tick, in their order, get what the
    /// data inputs hold after the links: the original matches the radios
    /// after them, by the inputs themselves (0x1404AD7C0).
    pub fn fill_radios(&self, records: &mut [signal::RadioRecord]) {
        let mut records = records.iter_mut().peekable();
        for s in &self.signals {
            let signal::Signal::Radio(r) = s else { continue };
            if let Some(record) = records.next_if(|record| record.key.1 == r.index) {
                record.data = self.composites[r.data_in as usize];
            }
        }
    }

    /// Its radios take what this tick's matching found for them.
    pub fn hear_radios(&mut self, vehicle: u32, heard: &[(signal::RadioKey, signal::Heard)]) {
        for s in &mut self.signals {
            s.hear(vehicle, heard, &mut self.numbers, &mut self.composites);
        }
    }

    /// Whether a player sensor is among its gates: the world then has to
    /// know who is where, and in what room ([`sensor::Sensing::persons`]).
    pub fn counts_people(&self) -> bool {
        self.counts_people
    }

    /// Whether any of its gates looks at the world beyond its own body
    /// ([`sensor`]).
    pub fn looks(&self) -> bool {
        self.looks
    }

    /// The value of an on/off slot, by its place.
    pub fn on_off(&self, place: u32) -> bool {
        self.bools[place as usize]
    }

    /// The value of a number slot, by its place.
    pub fn number(&self, place: u32) -> f32 {
        self.numbers[place as usize]
    }

    /// The value of a composite slot, by its place.
    pub fn composite(&self, place: u32) -> &Composite {
        &self.composites[place as usize]
    }

    /// The values of all slots, to be set from outside: an input that no
    /// link carries to keeps what it is set to.
    pub fn values_mut(&mut self) -> (&mut [bool], &mut [f32], &mut [Composite]) {
        (&mut self.bools, &mut self.numbers, &mut self.composites)
    }

    /// Writes what the parts are now into the vehicle's state block, which
    /// is what clients draw from. `places` says where each part's state
    /// begins in the block and how long it is, part by part; a part whose
    /// state is not of the length its class writes is left alone. The
    /// places within a component are the original's
    /// (`reference/notes/vehicle_state_layout.md`, 3.3; a
    /// microprocessor's are what is inside it and its slots, 3.4).
    pub fn write_state(&self, places: &[(usize, usize)], block: &mut [u8]) {
        for (part, &(at, len)) in self.parts.iter().zip(places) {
            let Some(state) = block.get_mut(at..).and_then(|rest| rest.get_mut(..len)) else { continue };
            let on_off = |place: u32| u8::from(self.bools[place as usize]);
            let number = |place: u32| self.numbers[place as usize].to_le_bytes();
            match &part.kind {
                Kind::Button(b) if len == 69 => {
                    state[4] = u8::from(b.button_is_on);
                    state[9] = on_off(b.inputs[0]);
                    state[14] = on_off(b.inputs[1]);
                    state[19] = on_off(b.press);
                    state[24..28].copy_from_slice(&number(b.floats[0]));
                    state[32..36].copy_from_slice(&number(b.floats[1]));
                    state[52..56].copy_from_slice(&b.output_float.to_le_bytes());
                    power::write_slot(state, 36, self.drive.power.slots.get(b.electric as usize));
                    state[56..60].copy_from_slice(&b.output_float_2.to_le_bytes());
                    state[60] = u8::from(b.input_from_world);
                    state[61] = u8::from(b.input_from_world_2);
                    state[62] = u8::from(b.input_from_node);
                    state[63] = u8::from(b.input_from_node_2);
                    state[64] = u8::from(b.input_from_world_processed);
                    state[65..69].copy_from_slice(&b.key_anim_value.to_le_bytes());
                }
                // With or without the second copy of its composite input.
                Kind::Light { input, light_is_on, electric } if len == 166 || len == 310 => {
                    state[8] = on_off(*input);
                    power::write_slot(state, 145, self.drive.power.slots.get(*electric as usize));
                    state[len - 5] = u8::from(*light_is_on);
                }
                Kind::LightDynamic(l) => l.write_state(&self.bools, &self.numbers, &self.drive.power, state),
                Kind::ColourLight(l) => l.write_state(&self.drive.power, state),
                Kind::Valve(v) => v.write_state(state),
                // A reaction wheel: its "Rotation" slot, its electric slot
                // (`sub_1402C5600`; 28 bytes).
                Kind::Stabilizer { stabilizer } if len == 28 => {
                    let w = &self.drive.stabilizers[*stabilizer as usize];
                    state[8..12].copy_from_slice(&number(w.input));
                    power::write_slot(state, 12, self.drive.power.slots.get(w.electric as usize));
                }
                Kind::Parachute { parachute } => {
                    let p = &self.drive.parachutes[*parachute as usize];
                    crate::flight::parachute::write_state(&p.state, self.bools[p.input as usize], state);
                }
                Kind::Indicator { axes, on_off: input, value_f32, value_f32_2, value_bool, siren, electric } if len == 58 => {
                    state[8..12].copy_from_slice(&number(axes[0]));
                    state[16..20].copy_from_slice(&number(axes[1]));
                    state[24] = on_off(*input);
                    power::write_slot(state, 25, self.drive.power.slots.get(*electric as usize));
                    if let Some(intensity) = siren {
                        state[41..45].copy_from_slice(&intensity.to_le_bytes());
                    }
                    state[45..49].copy_from_slice(&value_f32.to_le_bytes());
                    state[49..53].copy_from_slice(&value_f32_2.to_le_bytes());
                    state[53] = u8::from(*value_bool);
                }
                Kind::Chip { chip } => self.chips[*chip as usize].write_state(state, &self.bools, &self.numbers, &self.composites),
                Kind::Lua { lua } => {
                    let drive = &self.drive;
                    self.lua_parts[*lua as usize].write_state(state, &self.bools, &self.numbers, &self.composites, &drive.net, &drive.fluids, &drive.power);
                }
                // After its damage, four instruments of 9 bytes each, then
                // its slots (the recorded panels' states are 338 bytes).
                Kind::Panel { shown, gauges: true, input, output, backlight, electric, light_is_on, .. } if len >= 4 + 4 * 9 => {
                    // Its electric slot, `light_is_on`, `damage_counter`
                    // last (`sub_1402B24B0`).
                    if len >= 25 {
                        power::write_slot(state, len - 21, self.drive.power.slots.get(*electric as usize));
                        state[len - 5] = u8::from(*light_is_on);
                    }
                    for (i, s) in shown.iter().enumerate() {
                        let at = 4 + 9 * i;
                        state[at..at + 4].copy_from_slice(&s.float.to_le_bytes());
                        state[at + 4] = u8::from(s.on);
                        state[at + 5..at + 9].copy_from_slice(&s.bits.to_le_bytes());
                    }
                    written::panel_slots(self, *input, *output, state);
                    // sub_1402B24B0 places input_bool before the electric
                    // slot and writes its value at +4.
                    state[len - 22] = on_off(*backlight);
                }
                // A gate: its slots, and after whatever its definition
                // adds to them (a composite slot and where a laser
                // points, a junction's state) what it keeps, which are
                // the last 39 bytes whichever it is.
                Kind::Gate { gate } if matches!(len, 167 | 168 | 303 | 311) => {
                    let g = &self.gates[*gate as usize];
                    for (slot, at) in [8, 13, 74, 79].into_iter().enumerate() {
                        state[at] = on_off(g.bools + slot as u32);
                    }
                    for (slot, at) in [18, 26, 34, 42, 50, 58, 66].into_iter().enumerate() {
                        state[at..at + 4].copy_from_slice(&number(g.numbers + slot as u32));
                    }
                    let kept = &mut state[len - 39..];
                    kept[0] = u8::from(g.input_bool_1_val);
                    kept[1] = u8::from(g.input_bool_2_val);
                    for (which, value) in g.input_float_val.iter().enumerate() {
                        kept[2 + 4 * which..6 + 4 * which].copy_from_slice(&value.to_le_bytes());
                    }
                    kept[14..18].copy_from_slice(&g.output_float_val.to_le_bytes());
                    kept[18] = u8::from(g.output_bool_val);
                    kept[19..23].copy_from_slice(&g.pid_controller_error.to_le_bytes());
                    kept[23..27].copy_from_slice(&g.pid_controller_prev_error.to_le_bytes());
                    kept[27..31].copy_from_slice(&g.timer.to_le_bytes());
                    kept[31..35].copy_from_slice(&g.timer_2.to_le_bytes());
                    kept[35..39].copy_from_slice(&g.damage_counter.to_le_bytes());
                    // A rail junction's `rail_node_state`, before them.
                    if len == 168 && g.gate_type == 46 {
                        state[len - 40] = u8::from(g.rail_node_state);
                    }
                    // After the audio slots: a composite slot (the laser
                    // point sensor's output, or the input of one that
                    // pivots, with the pivot after it).
                    if len == 303 || len == 311 {
                        let which = if len == 303 { g.composites + 1 } else { g.composites };
                        let c = &self.composites[which as usize];
                        state[132..136].copy_from_slice(&c.bools.to_le_bytes());
                        for (channel, value) in c.numbers.iter().enumerate() {
                            state[136 + 4 * channel..140 + 4 * channel].copy_from_slice(&value.to_le_bytes());
                        }
                        if len == 311 {
                            state[264..268].copy_from_slice(&g.memory[0].to_le_bytes());
                            state[268..272].copy_from_slice(&g.memory[1].to_le_bytes());
                        }
                    }
                }
                // The parts that drive (`drive_chain.md`, 7.4), each at
                // the places its class has it
                // (`vehicle_state_layout.md`, 3.3, for the seat, the
                // electric part and the wheel, which were held against a
                // recorded state; the others by their class's table).
                Kind::Seat { seat } if len == 446 => {
                    let s = &self.drive.seats[*seat as usize];
                    for axis in 0..8 {
                        let at = 4 + 16 * axis;
                        state[at + 4..at + 8].copy_from_slice(&s.state.output[axis].to_le_bytes());
                        state[at + 8..at + 12].copy_from_slice(&s.state.value[axis].to_le_bytes());
                        state[at + 12..at + 16].copy_from_slice(&s.state.input.axis_input[axis].to_le_bytes());
                    }
                    for key in 0..HOTKEYS {
                        state[136 + 5 * key] = (s.state.hotkeys >> key & 1) as u8;
                    }
                    for (which, at) in [372, 384].into_iter().enumerate() {
                        state[at + 4..at + 8].copy_from_slice(&s.state.look[which].to_le_bytes());
                        state[at + 8..at + 12].copy_from_slice(&s.state.input.look[which].to_le_bytes());
                    }
                    state[400] = u8::from(s.state.trigger);
                    state[405] = u8::from(s.state.seated);
                    for (which, trim) in s.state.input.trim.iter().enumerate() {
                        state[406 + 4 * which..410 + 4 * which].copy_from_slice(&trim.to_le_bytes());
                    }
                    crate::fluid::net::Fluids::write_slot_state(state, 434, self.drive.fluids.slots.get(s.pipe as usize));
                }
                Kind::Motor { motor } if len == 83 => {
                    let m = &self.drive.motors[*motor as usize];
                    state[8..12].copy_from_slice(&number(m.axis));
                    train::write_slot(state, 17, &self.drive.net.slots[m.slot as usize]);
                    power::write_slot(state, 41, self.drive.power.slots.get(m.electric as usize));
                    state[73..77].copy_from_slice(&m.state.throttle.to_le_bytes());
                    state[77..81].copy_from_slice(&m.state.rotations_per_second.to_le_bytes());
                }
                // The other electric parts: what their input and output
                // hold, and their two electric slots.
                Kind::Cell { cell } if len == 83 => {
                    let c = &self.drive.cells[*cell as usize];
                    state[16] = on_off(c.input);
                    for (at, slot) in [(41, c.a), (57, c.b)] {
                        power::write_slot(state, at, self.drive.power.slots.get(slot as usize));
                    }
                    // `input_button` (`+684`), the press a breaker took,
                    // and `input_state` (`+685`), its last.
                    if c.kind == 3 {
                        state[81] = u8::from(c.pressed);
                        state[82] = u8::from(c.edge);
                    }
                }
                // A part of a modular engine (`vehicle_state_layout.md`,
                // 3.3): its torque slot, electric slot, the values of its
                // three slots, whether it fired, and `input_state`: the
                // serializer `sub_14035DED0` writes `comp+1704` there
                // (0x14035E415), which only a clutch's tick sets - how far
                // it is in (0x14035C938) - and is 0 for every other part [D].
                Kind::Module { module } if len == 166 => {
                    let m = &self.drive.modular.modules[*module as usize];
                    // Class 52 writes all six fluid slots in node order
                    // (classes.in, sub_14035DED0). demand is the next
                    // request and flow is the grant from step A.
                    for (rank, fluid) in m.fluid_slots.iter().enumerate() {
                        if let Some(slot) = self.drive.fluids.slots.get(*fluid as usize) {
                            let at = 4 + 12 * rank;
                            state[at + 4..at + 8].copy_from_slice(&slot.request.to_le_bytes());
                            state[at + 8..at + 12].copy_from_slice(&slot.granted.to_le_bytes());
                        }
                    }
                    if let Some(slot) = self.drive.net.slots.get(m.torque as usize) {
                        train::write_slot(state, 76, slot);
                    }
                    power::write_slot(state, 124, self.drive.power.slots.get(m.electric as usize));
                    state[144] = on_off(m.bool_in);
                    state[149..153].copy_from_slice(&number(m.float_in));
                    state[157..161].copy_from_slice(&number(m.float_out));
                    // `sub_14035DED0`: +1701 changes in the setter as
                    // soon as damage is repaired, before the next tick.
                    state[161] = self.damage.flags(part.body, part.component)[1];
                    let input_state = if modular::CLUTCHES.contains(&m.kind) { m.clutch } else { 0.0 };
                    state[162..166].copy_from_slice(&input_state.to_le_bytes());
                }
                Kind::Wheel { wheel } if len == 62 => {
                    let w = &self.drive.wheels[*wheel as usize];
                    state[8] = on_off(w.brake);
                    train::write_slot(state, 9, &self.drive.net.slots[w.slot as usize]);
                    state[37..41].copy_from_slice(&number(w.variable_brake));
                    state[45..49].copy_from_slice(&number(w.steering));
                    state[49] = u8::from(w.state.is_on);
                    state[50..54].copy_from_slice(&w.state.steering_rotation.to_le_bytes());
                    state[54..58].copy_from_slice(&w.state.prev_rotation.to_le_bytes());
                    state[58..62].copy_from_slice(&w.state.rotation_speed.to_le_bytes());
                }
                // `sub_14025F950` 0x14025F9FA..0x14025FAD8: `is_on` and
                // `is_starting` are its on/off input every tick and
                // `startup` 0; `throttle_value` and `throttle` the same
                // member (comp+992); `temp` (+1040); `fire` (+1482) once it
                // has blown up.
                Kind::Engine { engine } if len == 80 => {
                    let e = &self.drive.engines[*engine as usize];
                    state[4] = on_off(e.starter);
                    state[5..9].copy_from_slice(&e.state.throttle.to_le_bytes());
                    state[13..17].copy_from_slice(&number(e.axis));
                    state[21] = on_off(e.starter);
                    train::write_slot(state, 22, &self.drive.net.slots[e.slot as usize]);
                    power::write_slot(state, 46, self.drive.power.slots.get(e.electric as usize));
                    state[62..66].copy_from_slice(&e.state.throttle.to_le_bytes());
                    state[66..70].copy_from_slice(&0u32.to_le_bytes());
                    state[70] = on_off(e.starter);
                    state[71..75].copy_from_slice(&e.state.rps.to_le_bytes());
                    state[75..79].copy_from_slice(&e.state.temperature.to_le_bytes());
                    state[79] = u8::from(e.state.exploded);
                }
                // `sub_140252E50`: without an input for its pitch (flag 4)
                // `input_value` is its first two inputs, each within -1..1
                // (0x14025302E); `folded` (comp+624) as the fold press
                // left it (step C never sets it); `x_axis_value` and
                // `y_axis_value` are its first two slots; `prop_rot`
                // (comp+328) as its tick turns it.
                Kind::Propeller { propeller } if len == 101 => {
                    let p = &self.drive.propellers[*propeller as usize];
                    if p.pitch.is_none() && !p.state.folded {
                        for k in 0..2 {
                            let value = crate::drive::bounded(self.numbers[(p.inputs + k) as usize], -1.0, 1.0);
                            state[4 + 4 * k as usize..8 + 4 * k as usize].copy_from_slice(&value.to_le_bytes());
                        }
                    }
                    state[12..16].copy_from_slice(&p.state.collective.to_le_bytes());
                    state[16] = u8::from(p.state.folded);
                    state[21..25].copy_from_slice(&number(p.inputs));
                    state[29..33].copy_from_slice(&number(p.inputs + 1));
                    train::write_slot(state, 33, &self.drive.net.slots[p.slot as usize]);
                    state[81..85].copy_from_slice(&p.state.prop_rot.to_le_bytes());
                    state[85..89].copy_from_slice(&p.state.prop_vel.to_le_bytes());
                    state[89..93].copy_from_slice(&p.state.render_rotation_vel.to_le_bytes());
                    state[93..97].copy_from_slice(&p.blade_state.active_rotors.to_le_bytes());
                    state[97..101].copy_from_slice(&p.blade_state.repair_ticks.to_le_bytes());
                }
                // The same class as the propeller: `input_value` (the
                // cyclic) before `collective`, `prop_rot` before
                // `prop_vel`.
                Kind::Rotor { rotor } if len == 101 => {
                    let r = &self.drive.rotors[*rotor as usize];
                    state[4..8].copy_from_slice(&r.state.cyclic[0].to_le_bytes());
                    state[8..12].copy_from_slice(&r.state.cyclic[1].to_le_bytes());
                    state[12..16].copy_from_slice(&r.state.collective.to_le_bytes());
                    state[16] = u8::from(r.state.folded);
                    state[21..25].copy_from_slice(&number(r.inputs));
                    state[29..33].copy_from_slice(&number(r.inputs + 1));
                    train::write_slot(state, 33, &self.drive.net.slots[r.slot as usize]);
                    state[81..85].copy_from_slice(&r.state.prop_rot.to_le_bytes());
                    state[85..89].copy_from_slice(&r.state.prop_vel.to_le_bytes());
                    state[89..93].copy_from_slice(&r.state.render_rotation_vel.to_le_bytes());
                    state[93..97].copy_from_slice(&r.blade_state.active_rotors.to_le_bytes());
                    state[97..101].copy_from_slice(&r.blade_state.repair_ticks.to_le_bytes());
                }
                Kind::Rudder { rudder } if len == 40 => {
                    let r = &self.drive.rudders[*rudder as usize];
                    state[8..12].copy_from_slice(&number(r.input));
                    state[28..32].copy_from_slice(&r.state.rotation.to_le_bytes());
                    state[32..36].copy_from_slice(&r.state.input_rotation.to_le_bytes());
                    // sub_1402F2580 writes keel_vel after the two angles.
                    state[36..40].copy_from_slice(&r.state.keel_speed.to_le_bytes());
                }
                Kind::Gear { gear } if len == 98 => {
                    let g = &self.drive.gears[*gear as usize];
                    state[8..12].copy_from_slice(&number(g.input));
                    state[16] = on_off(g.shift);
                    state[21..25].copy_from_slice(&number(g.outputs));
                    state[29..33].copy_from_slice(&number(g.outputs + 1));
                    train::write_slot(state, 33, &self.drive.net.slots[g.slots[0] as usize]);
                    train::write_slot(state, 57, &self.drive.net.slots[g.slots[1] as usize]);
                    power::write_slot(state, 81, self.drive.power.slots.get(g.electric as usize));
                    // A crank's `input_interactive`.
                    state[97] = u8::from(g.crank.pressed);
                }
                // `sub_14026C930`: input, two bools, output, fluid,
                // electric, then the rotations and the input as the motor
                // took it. `sub_14071A320` writes demand and flow in the
                // fluid slot at +30.
                Kind::Joint { joint } if len == 134 => {
                    let j = &self.drive.joints[*joint as usize];
                    state[8..12].copy_from_slice(&number(j.input));
                    state[16] = on_off(j.bools[0]);
                    state[21] = on_off(j.bools[1]);
                    state[26..30].copy_from_slice(&number(j.output));
                    state[58..62].copy_from_slice(&j.state.prev_rotation.to_le_bytes());
                    state[62..66].copy_from_slice(&j.state.total_rotation.to_le_bytes());
                    state[66..70].copy_from_slice(&j.state.axis_value.to_le_bytes());
                    if let Some(jack) = self.drive.jacks.iter().find(|k| k.joint == *joint) {
                        crate::steam::write_volume(&jack.volume, false, &mut state[70..134]);
                    }
                }
                Kind::Holder { electric, fluid, .. } if len == 54 => {
                    power::write_slot(state, 26, self.drive.power.slots.get(*electric as usize));
                    crate::fluid::net::Fluids::write_slot_state(
                        state, 42, self.drive.fluids.slots.get(*fluid as usize),
                    );
                }
                Kind::Connector { connector } if len == 86 => self.write_connector(*connector, state),
                Kind::Weapon { weapon } => self.weapons.write_state(*weapon, state, &self.bools, &self.numbers),
                Kind::Steam { steam } => {
                    self.steam.write_state(*steam, &self.numbers, &self.drive.net, &self.drive.power, state);
                    if let Some(part) = self.steam.parts.get(*steam as usize) {
                        for (slot, at) in part.fluid.iter().take(2).zip([28usize, 40]) {
                            crate::fluid::net::Fluids::write_slot_state(
                                state, at, self.drive.fluids.slots.get(*slot as usize),
                            );
                        }
                    }
                },
                Kind::Nuclear { nuclear } => self.nuclear.write_state(*nuclear, &self.numbers, state),
                Kind::Moving(which) => self.moving.write_state(*which, state, &self.bools, &self.numbers, &self.drive.net, &self.drive.power),
                Kind::Misc { misc } => {
                    self.misc.write_state(*misc, state, &self.bools, &self.numbers, &self.composites, &self.drive.power);
                    if let Some(wheel) = self.misc.train(*misc) {
                        self.rail_wheels.write_state(wheel, state, &self.drive.net);
                    }
                    self.misc.write_torque(*misc, state, &self.drive.net);
                    self.misc.write_pipes(*misc, state, &self.drive.fluids);
                }
                Kind::Hook { hook, .. } => self.hooks[*hook as usize].write_state(state, &self.bools, &self.numbers, &self.composites),
                kind => written::write(self, kind, state),
            }
        }
        self.write_flickers(places, block);
        // Both class-7 halves have a fluid slot in their original state
        // record; only the A half participates in the logic-part list.
        for &(at, slot) in &self.joint_fluid_state {
            crate::fluid::net::Fluids::write_slot_state(block, at, self.drive.fluids.slots.get(slot as usize));
        }
    }

    /// Writes how fast each torque island turns into the vehicle's state:
    /// `at` is where each island's four bytes are in the block, in the
    /// islands' order (`t_island_<n>`). When `at` goes on past them with
    /// as many places as there are modular engines' crank groups and
    /// manifold groups, in the block's order (`e_island_<n>`: speed,
    /// fired, temperature; `m_island_<n>`: temperature), those are written
    /// too, and when it goes on with a place for each solid rocket's
    /// island (`r_island_<n>`), those.
    pub fn write_islands(&self, at: &[usize], block: &mut [u8]) {
        // The fluids know their own places (`crate::fluid::net::Fluids::fit`).
        self.drive.fluids.write(block);
        let torque = self.drive.net.islands.len();
        for (island, &at) in self.drive.net.islands.iter().zip(at) {
            if let Some(place) = block.get_mut(at..at + 4) {
                place.copy_from_slice(&island.rps.to_le_bytes());
            }
        }
        let engines = &self.drive.modular;
        let (e, m) = (engines.e.len(), engines.m.len());
        let modular = torque + e + m;
        // Then a steam engine's networks of coal and of pistons, and the
        // solid rockets' islands, when they are as many as the logic has.
        // Places of networks the logic does not count the same are left
        // as they are; the engines' are written all the same.
        let (coal, pistons, rockets) = (self.steam.c.len(), self.steam.p.len(), self.drive.islands.len());
        if let Some(rest) = at.get(modular..).filter(|rest| rest.len() == coal + pistons + rockets) {
            if coal + pistons > 0 {
                self.steam.write_islands(&rest[..coal], &rest[coal..coal + pistons], block);
            }
            if rockets > 0 {
                written::write_rocket_islands(&self.drive.islands, &rest[coal + pistons..], block);
            }
        } else if at.len() < modular {
            return;
        }
        for (e, &at) in engines.e.iter().zip(&at[torque..]) {
            if let Some(place) = block.get_mut(at..at + 12) {
                place[0..4].copy_from_slice(&e.rps.to_le_bytes());
                place[4..8].copy_from_slice(&u32::from(e.fired).to_le_bytes());
                place[8..12].copy_from_slice(&e.temp.to_le_bytes());
            }
        }
        for (i, (m, &at)) in engines.m.iter().zip(&at[torque + engines.e.len()..]).enumerate() {
            if let Some(place) = block.get_mut(at..at + 4) {
                place.copy_from_slice(&m.temp.to_le_bytes());
            }
            // Its coolant's 64-byte record after the temperature
            // (`vehicle_state_layout.md` 2.4, as `crate::state` lays it out).
            if let (Some(coolant), Some(record)) = (engines.fluid.coolant.get(i), block.get_mut(at + 4..at + 68)) {
                coolant.write(record);
            }
        }
    }

    /// Each body's centre of mass from the origin of the vehicle's grid
    /// (`mass::weigh`), by the body's place in the document: what the
    /// humidity and rain sensors sample at (`sub_1402D7680`, 0x1402D8F14).
    pub fn set_centres(&mut self, centres: &[[f32; 3]]) {
        self.rail_wheels.set_centres(centres);
        self.weapons.set_centres(centres);
        for rocket in &mut self.drive_mut().rockets {
            if let Some(centre) = centres.get(rocket.body as usize) {
                rocket.centre = *centre;
            }
        }
        for (body, centre) in centres.iter().enumerate() {
            self.nuclear.set_centre(body, *centre);
        }
        for part in &self.parts {
            if let (Kind::Gate { gate }, Some(centre)) = (part.kind, centres.get(part.body as usize)) {
                self.gates[gate as usize].set_centre(*centre);
            }
            if let (Kind::Hook { hook, .. }, Some(centre)) = (part.kind, centres.get(part.body as usize)) {
                self.hooks[hook as usize].set_centre(*centre);
            }
        }
    }

    /// A hand at the steam part in a cell of a body (event 36 `load_coal`,
    /// [`crate::steam::Steam::load`]): `None` when no steam part is there;
    /// otherwise what the hand holds afterwards, `None` in it when nothing
    /// happened.
    pub fn load_coal(&mut self, body: u32, cell: [i32; 3], item: u32, uses: u32, unload: bool) -> Option<Option<(u32, u32)>> {
        let part = self.steam.at(body, cell)?;
        Some(self.steam.load(part, item, uses, unload))
    }

    /// What the lobster pots did this tick ([`misc::Catch`]), for the
    /// world to carry out.
    pub fn take_catches(&mut self) -> Vec<misc::Catch> {
        std::mem::take(&mut self.misc.catches)
    }

    /// The transponder locators that pulsed this tick, by body and own
    /// cell: each is an event 134 to the players, whose copies pulse on
    /// nothing else (`sub_14032B9B0` case 0x37, `sub_140330A60`).
    pub fn take_locator_pulses(&mut self) -> Vec<(u32, [i32; 3])> {
        std::mem::take(&mut self.locator_pulses).into_iter().filter_map(|(body, c)| Some((body, self.damage.place(body, c)?))).collect()
    }

    /// Takes the lobster pots' counts and ticks from the state the vehicle
    /// came with, once (`sub_14036B130` reads them as it writes them).
    pub fn seed_misc(&mut self, places: &[(usize, usize)], block: &[u8]) {
        for (part, &(at, len)) in self.parts.iter().zip(places) {
            let Kind::Misc { misc } = part.kind else { continue };
            let Some(state) = block.get(at..).and_then(|rest| rest.get(..len)) else { continue };
            self.misc.seed(misc, state);
        }
    }

    /// A hand at a lobster pot (event 193 `load_fish`, its apply
    /// `sub_140605680`); `None` when there is no pot in that cell.
    pub fn load_fish(&mut self, body: u32, cell: [i32; 3], item: u32, take: bool) -> Option<Option<u32>> {
        let index = self.misc.pot_at(body, cell)?;
        let out = self.misc.list[index as usize].places.get(1).copied();
        let done = self.misc.load_fish(index, item, take);
        if let (Some(out), Some(held)) = (out, self.misc.held(index)) {
            if done.is_some() {
                if let Some(n) = self.numbers.get_mut(out as usize) {
                    *n = held as f32;
                }
            }
        }
        Some(done)
    }

    /// Level reports made by class-53 mineral converters in this tick.
    /// The server sends them as event 29 after the vehicle's component pass.
    pub fn take_hopper_levels(&mut self) -> Vec<crate::steam::HopperLevel> {
        std::mem::take(&mut self.steam.hopper_levels)
    }

    /// The train wheel assemblies (class 36).
    pub fn rail_wheels(&self) -> &rail_wheels::RailWheels {
        &self.rail_wheels
    }

    pub fn rail_wheels_mut(&mut self) -> &mut rail_wheels::RailWheels {
        &mut self.rail_wheels
    }

    /// The rail junctions' switches set since last asked: (node of the
    /// world's rails, state).
    pub fn take_rail_switches(&mut self) -> Vec<(u32, bool)> {
        std::mem::take(&mut self.rail_switches)
    }

    /// Whether the vehicle has anything the world's rails are for: train
    /// wheels or a rail junction.
    pub fn uses_rails(&self) -> bool {
        !self.rail_wheels.is_empty() || self.gates.iter().any(|g| g.gate_type == 46)
    }

    /// What the steam parts asked of the world in this tick (a funnel's
    /// pieces and fish, [`crate::steam::Request`]).
    pub fn take_steam_requests(&mut self) -> Vec<crate::steam::Request> {
        std::mem::take(&mut self.steam.requests)
    }

    /// Event 29 applied to this vehicle's copy, as the server's own peer
    /// applies it ([`crate::steam::Steam::apply_level`]).
    pub fn apply_hopper_level(&mut self, body: u32, voxel: [i32; 3], level: f32, kind: u32) {
        self.steam.apply_level(body, voxel, level as i32, kind);
    }

    /// The reactors' parts.
    pub fn nuclear(&self) -> &crate::nuclear::Nuclear {
        &self.nuclear
    }

    /// The guns (class 44), for the addons' `getVehicleWeapon` and
    /// `setVehicleWeapon`.
    pub fn weapons(&self) -> &weapon::Weapons {
        &self.weapons
    }

    pub fn weapons_mut(&mut self) -> &mut weapon::Weapons {
        &mut self.weapons
    }

    /// The steam engines, for the world's passes over their parts (the
    /// coal vacuums').
    pub fn steam(&self) -> &crate::steam::Steam {
        &self.steam
    }

    pub fn steam_mut(&mut self) -> &mut crate::steam::Steam {
        &mut self.steam
    }

    /// The reactors, for the world's scan that locks and releases their
    /// parts.
    pub fn nuclear_mut(&mut self) -> &mut crate::nuclear::Nuclear {
        &mut self.nuclear
    }

    /// What a vehicle's first spawn puts in it (`sub_1404E45B0`): coal in
    /// the networks of its hoppers and ducts (`coal_fill`), fuel in its
    /// fuel rods (`fuel_spawn`).
    pub fn fill_resources(&mut self) {
        if std::mem::take(&mut self.resources_filled) {
            return;
        }
        self.steam.fill_coal();
        self.nuclear.fill_fuel();
    }

    /// The same for a player's workbench spawn that pays for what it is
    /// given (`sub_1404E45B0`'s stock gate): coal and rod uranium only as
    /// far as the tile's `coal` and `uranium` go, which are drawn down.
    /// The fill of the physics' first load is then passed over. Returns
    /// whether each fell short.
    pub fn fill_resources_from(&mut self, coal: &mut u32, uranium: &mut u32) -> [bool; 2] {
        self.resources_filled = true;
        [self.steam.fill_coal_from(coal), self.nuclear.fill_fuel_from(uranium)]
    }

    /// Takes in what the layout of the vehicle's state knows of its
    /// fluids: the compartments of its hull and where the volumes are in
    /// the block (`crate::fluid::net::Fluids::fit`).
    pub fn fit_state(&mut self, layout: &crate::state::Layout) {
        self.drive.fluids.fit(layout);
        self.fires.fit(layout);
        self.fit_flooding(layout);
        for &(body, component, colour) in &layout.sail_colours {
            if let Some(hook) = self.hooks.iter_mut().find(|h| (h.body, h.component) == (body, component)) {
                hook.sail_colour = colour;
            }
        }
        for &(body, component, volume) in &layout.temperature_probes {
            match self.parts.iter().find(|part| part.body == body && part.component == component).map(|part| &part.kind) {
                Some(Kind::Gate { gate }) => self.gates[*gate as usize].sensor.compartment = Some(volume),
                Some(Kind::Steam { steam }) => self.steam.parts[*steam as usize].compartment = volume,
                Some(Kind::Engine { engine }) => self.drive.engines[*engine as usize].compartment = volume,
                _ => {}
            }
        }
        for &(body, component, volume) in &layout.reactors {
            self.nuclear.bind_compartment(body as usize, component as usize, volume);
        }
        for &(body, component, volume) in &layout.heaters {
            if let Some(index) = self.parts.iter().find_map(|part| {
                if part.body == body && part.component == component {
                    if let Kind::Misc { misc } = part.kind { Some(misc) } else { None }
                } else {
                    None
                }
            }) {
                self.misc.bind_heater(index, volume);
            }
        }
        let parts = &self.parts;
        self.misc.bind_seals(&layout.door_seals, |body, component| {
            parts.iter().find_map(|part| match part.kind {
                Kind::Misc { misc } if part.body == body && part.component == component => Some(misc),
                _ => None,
            })
        });
        self.joint_fluid_state = layout
            .components
            .iter()
            .enumerate()
            .filter(|(_, part)| part.class == joint::CLASS_JOINT)
            .filter_map(|(index, part)| {
                let (at, _) = layout.field(index, "fluid")?;
                let slot = self.drive.fluids.pipes(part.body as usize, part.component as usize)[0];
                Some((at, slot))
            })
            .collect();
    }

    /// Which pump jack stands on which swivel: their couplings of type
    /// `oil_rig` (the loader's matcher `sub_1404180F0`; the slots `+728`
    /// and `+368` that `sub_1403B4360` and `sub_1402BEBC0` give it).
    fn couple_jacks(&mut self, plan: &Blueprint, catalog: &mut Catalog) {
        if self.drive.jacks.is_empty() {
            return;
        }
        for (b, body) in plan.bodies.iter().enumerate() {
            let jacks: Vec<(usize, u32)> = self
                .parts
                .iter()
                .filter(|p| p.body == b as u32)
                .filter_map(|p| match p.kind {
                    Kind::Joint { joint } => Some((p.component as usize, self.drive.jacks.iter().position(|j| j.joint == joint)? as u32)),
                    _ => None,
                })
                .collect();
            if jacks.is_empty() {
                continue;
            }
            let kinds: Vec<_> = body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect();
            let joined = crate::steam::joined_coupling_pairs(body, &kinds);
            for (component, jack) in jacks {
                let Some((other, _)) = joined[component].first().copied().flatten() else { continue };
                let there = self.parts.iter().find(|p| p.body == b as u32 && p.component == other as u32);
                if let Some(Part { kind: Kind::Misc { misc }, .. }) = there {
                    if let Some((_, rig)) = self.misc.rig_mut(*misc) {
                        rig.jack = Some(jack);
                    }
                }
            }
        }
    }

    /// The mods' parts with a script, each with its component.
    pub fn lua_parts(&mut self) -> impl Iterator<Item = (u32, u32, &mut lua_part::LuaPart)> {
        let owners = self.parts.iter().filter(|p| matches!(p.kind, Kind::Lua { .. })).map(|p| (p.body, p.component));
        owners.zip(&mut self.lua_parts).map(|((body, component), part)| (body, component, part))
    }

    /// The heat its parts' scripts give out.
    pub fn script_heat(&self) -> impl Iterator<Item = crate::hazards::ScriptHeat> + '_ {
        self.lua_parts.iter().filter_map(lua_part::LuaPart::heat)
    }

    #[cfg(test)]
    fn purse_mut(&mut self) -> &mut crate::chip::Purse {
        &mut self.purse
    }

    pub fn has_lua_parts(&self) -> bool {
        !self.lua_parts.is_empty()
    }

    /// The game's `infinite_batteries`: every part gets all the
    /// electricity it asks for, wired or not.
    pub fn set_infinite_batteries(&mut self, infinite: bool) {
        self.drive.power.infinite = infinite;
    }

    /// The game's infinite_ammo setting (settings +0x37).
    pub fn set_infinite_ammo(&mut self, infinite: bool) {
        self.infinite_ammo = infinite;
    }

    /// Whether this copy is the host's: the server's weapons make the
    /// host's forces, casings and events (`byte_140AB0E39`).
    pub fn set_weapon_host(&mut self, host: bool) {
        self.weapon_host = host;
    }

    /// What the weapons made in the ticks since this was last asked
    /// ([`weapon::Fired`]): projectiles, forces, casings and events.
    pub fn take_fired(&mut self) -> Vec<weapon::Fired> {
        self.weapons.take_fired()
    }

    /// The weapon tick also reads ceasefire and the server's weapon-DLC gate.
    pub fn set_weapon_fire_gates(&mut self, ceasefire: bool, weapon_dlc_enabled: bool) {
        self.ceasefire = ceasefire;
        self.weapon_dlc_enabled = weapon_dlc_enabled;
    }

    /// What drives the vehicle.
    pub fn drive(&self) -> &Train {
        &self.drive
    }

    pub fn drive_mut(&mut self) -> &mut Train {
        &mut self.drive
    }

    /// The rest of the loader's first-spawn seeding (`sub_1403C8E40`,
    /// beside the class-24 volumes of [`crate::fluid::net::Fluids`]): each
    /// component's body sample goes, through the class getters, to a class-5
    /// engine's coolant jacket (vt+168, `comp+1100` volume, temperature
    /// `+1168`), a modular part's buffer (vt+400, `+1688`) and a steam
    /// part's first four volumes (vt+416, `+1396`, `+1472`, `+1548`,
    /// `+1624`) and a reactor part's compartment (vt+424, `(+1056)+116`).
    pub fn initialize_temperature(&mut self, by_body: &[f32]) {
        for part in &self.parts {
            let Some(&temp) = by_body.get(part.body as usize) else { continue };
            match part.kind {
                Kind::Engine { engine } => {
                    if let Some(e) = self.drive.engines.get_mut(engine as usize) {
                        e.state.coolant.temp = temp;
                    }
                }
                Kind::Module { module } => {
                    if let Some(buffer) = self.drive.modular.fluid.buffers.get_mut(module as usize) {
                        buffer.temp = temp;
                    }
                }
                Kind::Steam { steam } => {
                    if let Some(p) = self.steam.parts.get_mut(steam as usize) {
                        for v in &mut p.v[..4] {
                            v.temp = temp;
                        }
                    }
                }
                Kind::Nuclear { nuclear } => {
                    let room = self.nuclear.parts.get(nuclear as usize).map_or(crate::nuclear::NONE, |p| p.compartment);
                    if let Some(c) = self.drive.fluids.compartments.get_mut(room as usize) {
                        c.v.temp = temp;
                    }
                }
                _ => {}
            }
        }
    }

    /// The seat a voxel of a body belongs to, as a place in the drive's
    /// list of seats.
    pub fn seat_at(&self, body: u32, voxel: [i32; 3]) -> Option<u32> {
        self.seats.get(&(body, voxel)).copied()
    }

    /// What a seat's occupant holds down, to be fed from the occupant's
    /// input block every tick (`crate::drive::seat::feed`); `None` for a
    /// seat that takes none - one without a node for its first axis or
    /// hotkey - or that is not there.
    pub fn seat_input(&mut self, seat: u32) -> Option<&mut SeatInput> {
        self.drive.seats.get_mut(seat as usize).filter(|s| s.params.takes_input()).map(|s| &mut s.state.input)
    }

    /// The same, to read.
    pub fn seat_now(&self, seat: u32) -> Option<&SeatInput> {
        self.drive.seats.get(seat as usize).filter(|s| s.params.takes_input()).map(|s| &s.state.input)
    }

    /// A seat's inputs as an addon's `setVehicleSeat` puts them, whatever
    /// the seat's nodes and whoever sits in it (`sub_140606AA0`): the other
    /// axes and every other hotkey let go, the look and the trims kept.
    pub fn set_seat_controls(&mut self, seat: u32, axes: [f32; 4], hotkeys: u64, trigger: bool) {
        let Some(input) = self.drive.seats.get_mut(seat as usize).map(|s| &mut s.state.input) else { return };
        input.axis_input = [0.0; 8];
        for (held, asked) in input.axis_input.iter_mut().zip(axes) {
            *held = asked.max(-1.0).min(1.0);
        }
        input.direct = false;
        input.key_in = hotkeys;
        input.trigger_in = trigger;
    }

    /// Somebody sits down in a seat, or gets up from it: getting up lets
    /// go of everything that was held (`sub_14044A400`).
    pub fn occupy(&mut self, seat: u32, occupied: bool) {
        if let Some(s) = self.drive.seats.get_mut(seat as usize) {
            s.occupied = occupied;
            if !occupied {
                s.state.leave();
            }
        }
        if !occupied {
            self.audio.sit(seat, None);
            self.screens.sit(seat, false);
        }
    }

    /// Whose headset a seat's is: the player's who sits in it.
    pub fn wear_headset(&mut self, seat: u32, peer: u16) {
        self.audio.sit(seat, Some(peer));
        self.screens.sit(seat, true);
    }

    /// The pictures with a script behind them ([`screens`]).
    pub fn screens(&self) -> &screens::Screens {
        &self.screens
    }

    /// What one of the vehicle's ends sends is looked at.
    pub fn want_picture(&mut self, wish: screens::Wish) {
        self.screens.want(wish);
    }

    /// The vehicle's sound ([`audio`]).
    pub fn audio(&self) -> &audio::Net {
        &self.audio
    }

    /// Its microphones pick up who talks near them (peer, place), at the
    /// end of the session's tick.
    pub fn gather_voices(&mut self, talkers: &[(u16, [f64; 3])]) {
        self.audio.gather(talkers);
    }

    /// The audio [`Logic::hook_sends`] goes with, if the hook has any.
    pub fn hook_sends_voice(&self, hook: u32, rope: usize) -> Option<audio::Voice> {
        self.audio.hook_sends(&self.hooks, hook, rope)
    }

    pub fn hook_receive_voice(&mut self, hook: u32, second: bool, voice: audio::Voice) {
        self.audio.hook_receives(&self.hooks, hook, second, voice);
    }

    /// The vehicle's ray-cast wheels in the order of its parts, as event
    /// 129 tells them after the bodies: the body each is on, where it is
    /// from the origin of that body's grid, and how it is turned in the
    /// body (what its x, y and z become).
    pub fn wheel_poses(&self) -> impl Iterator<Item = (u32, [f32; 3], [f32; 9])> + '_ {
        self.parts.iter().filter_map(|part| match part.kind {
            Kind::Wheel { wheel } => {
                let w = &self.drive.wheels[wheel as usize];
                let (at, turn) = w.params.pose(&w.state);
                Some((part.body, at, turn))
            }
            _ => None,
        })
    }

    /// Whether the vehicle's drive has to tick now; see
    /// [`Train::due`]. `stir` is for the caller to say that the vehicle's
    /// body moves, or that it is time to look around.
    pub fn drive_due(&self, stir: bool) -> bool {
        // Train wheels tick every tick, as every component of the
        // original does: their step B reads the body's speed along the rail.
        self.damage.is_changed() || self.drive.due(stir, &self.bools, &self.numbers) || self.moving.due(stir, &self.bools, &self.numbers) || self.misc.due(&self.bools) || !self.rail_wheels.is_empty()
    }

    /// Heaters, signs, tools, handles and the like.
    pub fn misc(&self) -> &misc::Parts {
        &self.misc
    }

    /// What a Mag-All held went out of the world: it lets go
    /// (`sub_1402F1860`, the other object's callback, then
    /// `sub_1402F1670`: no cooldown).
    pub fn magall_let_go(&mut self, index: u32) {
        let Some(output) = self.misc.list.get(index as usize).and_then(|p| p.places.get(1).copied()) else { return };
        if let Some(m) = self.misc.magall_mut(index) {
            m.attached = false;
            self.bools[output as usize] = false;
        }
    }

    /// The same, for the world's side of them (the custom doors' welds,
    /// the Mag-Alls' holds).
    pub fn misc_mut(&mut self) -> &mut misc::Parts {
        &mut self.misc
    }

    /// The oil rig parts (class 59) for the world's pass over the drill
    /// rods: each part's place in [`Logic::misc`], what its inputs hold now
    /// (`+352`, `+384`, `+528`) and its damage (`+8`).
    pub fn oil_rigs(&self) -> Vec<(u32, [bool; 2], f32, u32)> {
        let mut out = Vec::new();
        for part in &self.parts {
            let Kind::Misc { misc } = part.kind else { continue };
            let Some(p) = self.misc.list.get(misc as usize) else { continue };
            if p.class != misc::CLASS_OIL_RIG || p.places.len() < 5 {
                continue;
            }
            let on = |i: usize| self.bools.get(p.places[i] as usize).copied().unwrap_or(false);
            let number = self.numbers.get(p.places[4] as usize).copied().unwrap_or(0.0);
            out.push((misc, [on(0), on(1)], number, self.damage.value(part.body, part.component)));
        }
        out
    }

    /// The values of all slots: on/off, numbers, composites.
    pub fn values(&self) -> (&[bool], &[f32], &[Composite]) {
        (&self.bools, &self.numbers, &self.composites)
    }

    /// The rope hooks ([`hook`]), in the order of the vehicle's parts.
    pub fn hooks(&self) -> &[hook::Hook] {
        &self.hooks
    }

    /// The parts that are no hooks but take ropes ([`hook::RopePart`]).
    pub fn rope_parts(&self) -> &[hook::RopePart] {
        &self.rope_parts
    }

    pub fn hooks_mut(&mut self) -> &mut [hook::Hook] {
        &mut self.hooks
    }

    /// A hook's damage (`comp+8`).
    pub fn hook_damage(&self, hook: u32) -> u32 {
        self.hooks.get(hook as usize).map_or(0, |h| self.damage.value(h.body, h.component))
    }

    /// The rope manager writes a hook's rope length into its number
    /// output (`+2464`, or `+2520` for the second): the value its slot
    /// holds and sends.
    pub fn set_hook_length(&mut self, hook: u32, second: bool, length: f32) {
        let Some(h) = self.hooks.get_mut(hook as usize) else { return };
        h.lengths[usize::from(second)] = length;
        let slot = if second { hook::Slot::OutputFloatSecondary } else { hook::Slot::OutputFloat };
        if let Some(place) = h.slot_index(slot) {
            if let Some(n) = self.numbers.get_mut(place as usize) {
                *n = length;
            }
        }
    }

    /// What a hook's step C hands its partners ([`hook::Hook::sends`]).
    pub fn hook_sends(&self, hook: u32) -> [Option<(hook::Partner, bool, Option<Composite>)>; 2] {
        self.hooks.get(hook as usize).map_or([None, None], |h| h.sends(&self.bools, &self.composites))
    }

    /// A hook's rope went: its on/off and composite outputs are reset
    /// (`sub_14043B5B0`, vt+72 of the slots `+944`, `+728`).
    pub fn hook_receive_reset(&mut self, hook: u32) {
        self.audio.hook_resets(hook);
        let Some(h) = self.hooks.get(hook as usize) else { return };
        if let Some(p) = h.slot_index(hook::Slot::OutputBool) {
            if let Some(b) = self.bools.get_mut(p as usize) {
                *b = false;
            }
        }
        if let Some(p) = h.slot_index(hook::Slot::OutputComposite) {
            if let Some(c) = self.composites.get_mut(p as usize) {
                *c = Composite::default();
            }
        }
    }

    /// A hook's electric slot of one rope alone again (`sub_1402C7010`:
    /// `+472 = 0`; `sub_1402C7040`: `+544 = 0`).
    pub fn hook_unlink(&mut self, hook: u32, second: bool) {
        if let Some(h) = self.hooks.get(hook as usize) {
            self.drive.power.unpartner(h.electric[usize::from(second)]);
        }
    }

    /// A hook takes what a partner on another vehicle handed it
    /// ([`hook::Hook::receive`]).
    pub fn hook_receive(&mut self, hook: u32, second: bool, value: bool, composite: Option<Composite>) {
        if let Some(h) = self.hooks.get_mut(hook as usize) {
            h.receive(second, value, composite, &mut self.bools, &mut self.composites);
        }
    }

    /// A character's hand takes what a hand can take at a cell of a body
    /// (request 16 `attach_to_handle`, `sub_1405F63D0`: a handle, a
    /// connector or a Mag-All, [`misc::Hold`]); whether there is such a
    /// part there. Whatever that hand held before is the caller's to let
    /// go of first ([`Logic::let_go`]). `flag` is the event's `+42`: taken
    /// with it, a connector of the kinds that always attract is blind for
    /// [`connector::RELEASE_COOLDOWN`] ticks (`vt+136` of a connector is
    /// itself, 0x14093C388; with `def+648 & 0x100000`, `comp+2428 = 120`
    /// at 0x1405F664E).
    pub fn grab(&mut self, body: u32, voxel: [i32; 3], peer: u16, first: bool, flag: bool) -> bool {
        let Some(what) = self.misc.grab(body, voxel, peer, first) else { return false };
        if let misc::Hold::Connector(c) = what {
            let c = &mut self.connectors[c as usize];
            if flag && c.releases {
                c.cooldown = connector::RELEASE_COOLDOWN;
            }
        }
        true
    }

    /// The own cell of what a hand can take at a cell of a body.
    pub fn handle_place(&self, body: u32, voxel: [i32; 3]) -> Option<[i32; 3]> {
        self.misc.held_at(body, voxel)?;
        let own = self.damage.component_at(body, voxel).and_then(|c| self.damage.place(body, c));
        Some(own.unwrap_or(voxel))
    }

    /// A character's hand (`Some(first)`) or both (`None`) let go of the
    /// handles of this vehicle they hold.
    pub fn let_go(&mut self, peer: u16, first: Option<bool>) {
        self.misc.let_go(peer, first);
    }

    /// The older wheels, the doors' leaves and the winches.
    pub fn moving(&self) -> &moving::Moving {
        &self.moving
    }

    pub fn moving_mut(&mut self) -> &mut moving::Moving {
        &mut self.moving
    }

    /// A player opens or shuts a door by hand (request 86
    /// `set_manual_door`); see [`moving::Moving::set_open`].
    pub fn set_manual_door(&mut self, body: u32, voxel: [i32; 3], open: bool) -> bool {
        self.moving.set_open(body, voxel, open)
    }

    /// A door moved by hand at a cell of a body: (open, locked, sliding)
    /// ([`moving::Moving::manual_door`]).
    pub fn manual_door(&self, body: u32, voxel: [i32; 3]) -> Option<(bool, bool, bool)> {
        self.moving.manual_door(body, voxel)
    }

    /// Whether a rope hook (class 48, vt+368) is the component at a cell of
    /// a body.
    pub fn rope_hook_at(&self, body: u32, voxel: [i32; 3]) -> Option<u32> {
        let component = self.damage.component_at(body, voxel)?;
        self.parts.iter().find_map(|p| match p.kind {
            Kind::Hook { hook, .. } if p.body == body && p.component == component => Some(hook),
            _ => None,
        })
    }

    /// Event 183 `snap_rope` on this copy (`sub_1405FD700`): the hook at the
    /// cell lets its rope go (`+4744 = 1`) when the event says so.
    pub fn snap_rope(&mut self, body: u32, voxel: [i32; 3], snap: bool) -> bool {
        let Some(hook) = self.rope_hook_at(body, voxel) else { return false };
        if snap {
            self.hooks[hook as usize].detach = true;
        }
        true
    }

    /// The records of its tools (class 58) for the world's pass
    /// (`sub_1405E7B70`).
    pub fn tools(&self) -> Vec<misc::ToolRecord> {
        self.misc.tools()
    }

    /// What that pass leaves in a tool's record.
    pub fn set_tool(&mut self, index: u32, seen: bool, held: Option<misc::ToolHeld>) {
        self.misc.set_tool(index, seen, held);
    }

    /// What an interact tool does with the component it meets
    /// (`sub_1405E7B70`, 0x1405E8187..0x1405E8288): `None` when that takes
    /// no press (`vt+1088` false: the door and rope paths follow); else
    /// whether a press is sent - not for a keypad (`button_type` 5, 6), a
    /// crank (`torque_component_type` 3) or a manual valve or pump
    /// (`water_component_type` 21, 22), which the tool holds without
    /// pressing. An instrument panel and a monitor, whose `vt+1088` reads
    /// the point the ray meets their mesh, are left out: the meshes are
    /// not loaded [I].
    pub fn tool_target(&self, body: u32, voxel: [i32; 3]) -> Option<bool> {
        let &part = self.pressable.get(&(body, voxel))?;
        match &self.parts[part as usize].kind {
            Kind::Button(b) => Some(!matches!(b.kind, 5 | 6)),
            Kind::Gear { .. } | Kind::Fluid { .. } | Kind::Valve(_) => Some(false),
            Kind::Panel { .. } | Kind::Signal { .. } => None,
            _ => Some(true),
        }
    }

    /// A player presses or lets go of what is at a voxel (`pressed`), at
    /// a point of it, or lets go of everything on it (`release_all`).
    /// Returns the part, when there is something there that can be
    /// pressed. What comes of it is seen after the next tick.
    pub fn press(&mut self, voxel: [i32; 3], point: [f32; 3], pressed: bool, release_all: bool) -> Option<u32> {
        let body = self.pressable_body(voxel)?;
        self.press_on(body, voxel, point, pressed, release_all)
    }

    /// The first body, by its place in the document, with something to
    /// press at `voxel`: for callers that know no body.
    fn pressable_body(&self, voxel: [i32; 3]) -> Option<u32> {
        self.pressable.keys().filter(|(_, v)| *v == voxel).map(|(b, _)| *b).min()
    }

    /// The same on the body at `body` of the vehicle's document, as a
    /// request names it (event 26, `sub_1405F48C0`).
    pub fn press_on(&mut self, body: u32, voxel: [i32; 3], point: [f32; 3], pressed: bool, release_all: bool) -> Option<u32> {
        let part = *self.pressable.get(&(body, voxel))?;
        if let Kind::Signal { signal } = self.parts[part as usize].kind {
            return self.signals[signal as usize].press(point, pressed, release_all).then_some(part);
        }
        // The other classes that take a press (`vt+1088` / `+1096` /
        // `+1104`; `vehicle_state_layout.md` 10.3).
        let component = self.parts[part as usize].component;
        let damaged = self.damage.value(body, component) != 0;
        match &mut self.parts[part as usize].kind {
            Kind::Panel { displays, shown, powered, .. } => {
                if release_all {
                    parts::panel_release(displays, shown);
                } else if parts::panel_can_press(displays, point) {
                    parts::panel_press(displays, shown, *powered, pressed, point);
                } else {
                    return None;
                }
                return Some(part);
            }
            // A breaker: `input_button = pressed` (`sub_1403146A0`); a
            // release of all is the base's, nothing.
            Kind::Cell { cell } => {
                if !release_all {
                    self.drive.cells[*cell as usize].pressed = pressed;
                }
                return Some(part);
            }
            // A crank: `input_interactive` (`sub_14030E6D0`, `sub_14030CF50`).
            // Damaged, it stays as it is, held or not, until all is let go
            // of (`sub_140362690` of v1.15.33).
            Kind::Gear { gear } => {
                if !damaged || release_all {
                    self.drive.gears[*gear as usize].crank.pressed = pressed && !release_all;
                }
                return Some(part);
            }
            Kind::Fluid { .. } => {
                return self.drive.fluids.set_pressed(body as usize, component as usize, pressed, release_all).then_some(part);
            }
            Kind::Valve(v) => {
                if release_all {
                    v.release();
                } else {
                    v.press(pressed, damaged);
                }
                return Some(part);
            }
            // A rotor or fan folds on each press (`sub_140256E00`).
            Kind::Rotor { rotor } => {
                if pressed && !release_all {
                    let state = &mut self.drive.rotors[*rotor as usize].state;
                    state.folded = !state.folded;
                }
                return Some(part);
            }
            _ => {}
        }
        let Kind::Button(b) = &mut self.parts[part as usize].kind else { return None };
        if release_all {
            b.input_from_world = false;
            b.input_from_world_2 = false;
            return Some(part);
        }
        match (b.kind, pressed) {
            (0 | 2, _) => b.input_from_world = pressed,
            (1 | 3, true) => b.input_from_world = true,
            (4, _) => {
                b.input_from_world = false;
                b.input_from_world_2 = false;
                if pressed && point[0] <= 0.125 {
                    b.input_from_world_2 = true;
                } else if pressed {
                    b.input_from_world = true;
                }
                b.button_is_on = pressed;
            }
            _ => {}
        }
        Some(part)
    }

    /// Takes in weapon state before the component tick; its ammo counts
    /// and reload fields remain serialized state.
    pub fn read_weapon_state(&mut self, places: &[(usize, usize)], block: &[u8]) {
        read_weapons(&self.parts, &mut self.weapons, places, block);
    }

    /// The rounds of its weapons as the state block has them.
    pub fn ammunition(&self, places: &[(usize, usize)], block: &[u8]) -> Vec<weapon::Ammunition> {
        let mut weapons = self.weapons.clone();
        read_weapons(&self.parts, &mut weapons, places, block);
        weapons.ammunition()
    }

    /// Writes back weapon state fields after their live component tick.
    pub fn write_weapon_state(&self, places: &[(usize, usize)], block: &mut [u8]) {
        for (part_index, part) in self.parts.iter().enumerate() {
            let Kind::Weapon { weapon } = part.kind else { continue };
            let Some(&(at, len)) = places.get(part_index) else { continue };
            let Some(state) = block.get_mut(at..).and_then(|rest| rest.get_mut(..len)) else { continue };
            self.weapons.write_state(weapon, state, &self.bools, &self.numbers);
        }
    }

    /// Takes in what each holder of equipment has from the state block,
    /// where the spawn put it and players change it (request 53); to be
    /// called before a tick. `places` as for [`Logic::write_state`]; the
    /// item is after the component's damage.
    pub fn read_holders(&mut self, places: &[(usize, usize)], block: &[u8]) {
        for &part in &self.holders {
            let Some(&(at, len)) = places.get(part as usize) else { continue };
            let Some(state) = block.get(at..).and_then(|rest| rest.get(..len)) else { continue };
            if let (Kind::Holder { item, damaged, .. }, Some(now)) = (&mut self.parts[part as usize].kind, state.get(4..).and_then(crate::item::Item::read)) {
                *item = now;
                // The component's damage (comp+8), before the item.
                *damaged = u32::from_le_bytes([state[0], state[1], state[2], state[3]]) != 0;
            }
        }
    }

    /// Puts back into the block what a tick did to the holders' items -
    /// their charge and uses, nothing else of them; to be called after
    /// the tick.
    pub fn write_holders(&self, places: &[(usize, usize)], block: &mut [u8]) {
        for &part in &self.holders {
            let Some(&(at, len)) = places.get(part as usize) else { continue };
            let Some(state) = block.get_mut(at..).and_then(|rest| rest.get_mut(..len)) else { continue };
            if let (Kind::Holder { item, .. }, true) = (&self.parts[part as usize].kind, state.len() >= 4 + crate::item::ITEM_LEN) {
                state[8..12].copy_from_slice(&item.oxygen.to_le_bytes());
                state[12..16].copy_from_slice(&item.uses.to_le_bytes());
            }
        }
    }

    /// A character (`who`, its object id) looks through the viewing scope
    /// at `voxel` of the body at `body` (event 18, `sub_1405F66E0`): taken
    /// when nobody or the same character holds it (`scope+1040`,
    /// 0x1405F68BA). The scope's signal when it is now theirs, for the
    /// character to keep (`character+8584`).
    pub fn attach_scope_on(&mut self, body: u32, voxel: [i32; 3], who: u32) -> Option<u32> {
        let &part = self.pressable.get(&(body, voxel))?;
        let Kind::Signal { signal } = self.parts[part as usize].kind else { return None };
        match &mut self.signals[signal as usize] {
            signal::Signal::Scope { by, .. } if by.is_none() || *by == Some(who) => {
                *by = Some(who);
                Some(signal)
            }
            _ => None,
        }
    }

    /// The same on the first body with something at `voxel`.
    pub fn attach_scope(&mut self, voxel: [i32; 3], who: u32) -> bool {
        self.pressable_body(voxel).is_some_and(|body| self.attach_scope_on(body, voxel, who).is_some())
    }

    /// The scope a character held is let go (event 19, `sub_1405F69A0`:
    /// `scope+1040 = 0` on the one at `character+8584`, 0x1405F6A91).
    pub fn free_scope(&mut self, signal: u32) {
        if let Some(signal::Signal::Scope { by, .. }) = self.signals.get_mut(signal as usize) {
            *by = None;
        }
    }

    /// A player typed a number into a keypad (request 11
    /// `set_vehicle_button_float_input`, applied as event 27 by
    /// `sub_1405F4E90`): for a keypad (`button_type` 5 or 6) at `voxel`,
    /// `index` 0 sets `output_float`, 1 `output_float_2`, and either marks
    /// that a value came, which its next tick puts out. Returns the part
    /// when there is a button there.
    pub fn set_float_input(&mut self, voxel: [i32; 3], value: f32, index: u32) -> Option<u32> {
        let body = self.pressable_body(voxel)?;
        self.set_float_input_on(body, voxel, value, index)
    }

    /// The same on the body at `body` of the vehicle's document, as the
    /// request names it (`sub_1405F4E90` picks the body by its index,
    /// 0x1405F4F46, then the voxel in it).
    pub fn set_float_input_on(&mut self, body: u32, voxel: [i32; 3], value: f32, index: u32) -> Option<u32> {
        let part = *self.pressable.get(&(body, voxel))?;
        let Kind::Button(b) = &mut self.parts[part as usize].kind else { return None };
        if matches!(b.kind, 5 | 6) {
            match index {
                0 => b.output_float = value,
                1 => b.output_float_2 = value,
                _ => return Some(part),
            }
            b.new_value = true;
        }
        Some(part)
    }

    /// How players left the buttons, for keeping between runs: each
    /// button's body and component, whether it is on, how far its key is
    /// turned and its lever's value.
    pub fn button_states(&self) -> Vec<ButtonState> {
        self.parts
            .iter()
            .filter_map(|p| match p.kind {
                Kind::Button(b) => Some(ButtonState { body: p.body, component: p.component, on: b.button_is_on, key: b.key_anim_value, lever: b.output_float }),
                _ => None,
            })
            .collect()
    }

    /// Puts a button back as [`Logic::button_states`] had it. Whether
    /// there is a button there; what comes of it is seen after the next
    /// tick, as with a press.
    pub fn set_button_state(&mut self, state: &ButtonState) -> bool {
        let part = self.parts.iter_mut().find(|p| p.body == state.body && p.component == state.component);
        let Some(Part { kind: Kind::Button(b), .. }) = part else { return false };
        b.button_is_on = state.on;
        b.key_anim_value = if state.key.is_finite() { state.key.clamp(0.0, 1.0) } else { b.key_anim_value };
        if state.lever.is_finite() {
            b.output_float = state.lever;
        }
        true
    }

    /// The time its scripts may take, and that for its pictures.
    pub(crate) fn time_mut(&mut self) -> (&mut crate::chip::Purse, &mut crate::chip::Drawing) {
        (&mut self.purse, self.screens.time_mut())
    }

    /// Whether a microprocessor of it, or a mod's part, has a script.
    pub fn has_scripts(&self) -> bool {
        !self.lua_parts.is_empty() || self.chips.iter().any(Chip::has_scripts)
    }

    /// Whether its microprocessors are worth other threads' help
    /// ([`crate::workers::share`]).
    pub fn wants_help(&self) -> bool {
        self.shares_chips() && (!self.purse.is_behind() || !crate::chip::LUA_GUARD.load(std::sync::atomic::Ordering::Relaxed))
    }

    /// With a mod's part that runs a script the microprocessors stay at
    /// their places among the parts: all scripts draw at random from one
    /// source, one after the other.
    fn shares_chips(&self) -> bool {
        self.chips.len() > 1 && self.chips_took.0 >= CHIPS_SHARED_FROM && self.lua_parts.is_empty()
    }

    /// One tick: every part works on its slots, then every link carries
    /// its value over. Returns whether anything is other than before.
    pub fn tick(&mut self) -> bool {
        self.tick_in(None::<(&BodyFrame, &Nowhere)>, false)
    }

    /// One tick of a vehicle that is in a world. `place` is where its
    /// body is and what is around it - `None` for a vehicle the world
    /// does not move, whose wheels then turn in the air; `stir` says that
    /// the body moves, or that it is time for a vehicle at rest to look
    /// around ([`Logic::drive_due`]).
    ///
    /// The order is the original's (`sub_140458460`;
    /// `reference/notes/drive_chain.md`, 0): the torque net settles, then
    /// every part works on its slots, then the propellers push, then the
    /// links carry. What the parts pushed with is in
    /// [`Train::pushes`] afterwards, to be handed to the world before its
    /// next step.
    pub fn tick_in<W: Surroundings>(&mut self, place: Option<(&BodyFrame, &W)>, stir: bool) -> bool {
        self.tick_bodies(place.map(|(frame, world)| (std::slice::from_ref(frame), world)), stir)
    }

    /// The same for a vehicle whose bodies move each on its own: `place`
    /// has a frame for each body of the vehicle's document
    /// ([`train::frame`]), and every part works with that of the body it
    /// is on.
    pub fn tick_bodies<W: Surroundings>(&mut self, place: Option<(&[BodyFrame], &W)>, stir: bool) -> bool {
        self.tick_telling::<W, true>(place, stir)
    }

    /// The same without telling whether anything changed, which the server
    /// does not ask: with thousands of values that costs as much as many a
    /// part.
    pub fn run_bodies<W: Surroundings>(&mut self, place: Option<(&[BodyFrame], &W)>, stir: bool) {
        self.tick_telling::<W, false>(place, stir);
    }

    fn tick_telling<W: Surroundings, const TELL: bool>(&mut self, place: Option<(&[BodyFrame], &W)>, stir: bool) -> bool {
        let mut changed = false;
        let shares_chips = self.shares_chips();
        // A part that was damaged or mended has something new to do, on a
        // vehicle at rest too: a hinge goes limp, a door is driven open.
        let struck = self.hand_on_damage();
        let hurt = self.hurt;
        let flooded = self.flood_doors(place);
        let was_quiet = self.drive.is_quiet();
        let fluid_holder_due = self.holders.iter().any(|&index| {
            matches!(self.parts[index as usize].kind,
                Kind::Holder { fluid, item, damaged: false, .. }
                if crate::item::fills_from_fluid(item.item)
                    && self.drive.fluids.slots.get(fluid as usize)
                        .is_some_and(|slot| (slot.island as usize) < self.drive.fluids.islands.len()))
        });
        let due = struck || fluid_holder_due || self.drive.due(stir, &self.bools, &self.numbers)
            || self.moving.due(stir, &self.bools, &self.numbers) || self.misc.due(&self.bools) || !self.rail_wheels.is_empty()
            // What a script will do is not known.
            || !self.lua_parts.is_empty();
        self.moving.begin(due);
        let misc = &mut self.misc;
        let hooks = &mut self.hooks;
        let weapons = &mut self.weapons;
        let infinite_ammo = self.infinite_ammo;
        let ceasefire = self.ceasefire;
        let weapon_dlc_enabled = self.weapon_dlc_enabled;
        let weapon_host = self.weapon_host;
        weapons.begin_tick();
        // The EMP counts run down (vtable +1000, `sub_14023ED70`) [I: where
        // in the tick].
        for slot in &mut self.drive.power.slots {
            if slot.emp != 0 {
                slot.emp = slot.emp.wrapping_sub(1);
            }
        }
        let moving = &mut self.moving;
        let (bools, numbers, composites) = (&mut self.bools, &mut self.numbers, &mut self.composites);
        let chips = &mut self.chips;
        let guarded = crate::chip::LUA_GUARD.load(std::sync::atomic::Ordering::Relaxed);
        let purse = &mut self.purse;
        if guarded || !self.lua_parts.is_empty() {
            purse.begin(guarded);
        }
        let (gates, programs) = (&mut self.gates, &self.programs);
        let signals = &mut self.signals;
        let gate_electric = &self.gate_electric;
        let drive = &mut self.drive;
        let connectors = &mut self.connectors;
        let lua_parts = &mut self.lua_parts;
        let steam = &mut self.steam;
        let nuclear = &mut self.nuclear;
        let lamps = &self.lamps;
        let rail_wheels = &mut self.rail_wheels;
        let rail_switches = &mut self.rail_switches;
        {
            let _timed = crate::prof::zone(crate::prof::Zone::DriveBegin);
            drive.begin(due);
            // What came through the doors changes what the compartments
            // weigh: the drive is not at rest until that has been told.
            drive.fluids.stir(flooded);
        }
        // Step A of the train wheels (`sub_140316540`).
        rail_wheels.step_a();
        // Lamps and buttons draw every tick, also while the drive sits
        // still: the original's step A and pay-back run each tick
        // (`sub_1403DAC10`, `sub_1403DBAA0`), and so does every electric
        // part's own tick (`sub_1403132A0`: batteries, relays, solar
        // panels, diodes), which the drive then runs as well.
        let power_only = !due && self.draws;
        if power_only {
            drive.begin_power();
        }
        // Its microprocessors' insides, side by side when that is worth it:
        // each only reads its own input slots, which nothing but the links
        // at a tick's end writes, and what it gives goes into the slots in
        // its place among the parts, below. Guarded scripts share a purse:
        // when it may not be enough for all they take turns at it.
        let ahead = shares_chips && (!guarded || purse.has_room()) && crate::workers::crewed();
        let mut chips_took = 0;
        if ahead {
            let (moved, took) = run_chips::<TELL>(chips, bools, numbers, composites, guarded.then_some(&mut *purse));
            changed |= moved;
            chips_took = took;
        }
        let mut lamp_at = 0;
        let mut last_body = None;
        let mut laps = crate::prof::Laps::new();
        for (part_index, part) in self.parts.iter_mut().enumerate() {
            if last_body != Some(part.body) {
                last_body = Some(part.body);
                let around = place.map(|(frames, world)| (train::frame(frames, part.body), world));
                laps.to(crate::prof::Zone::Compartments);
                drive.fluids.tick_compartments(part.body, around);
            }
            laps.to(part_zone(&part.kind));
            let before = (TELL && part.kind.keeps()).then_some(part.kind);
            let place = place.map(|(frames, world)| (train::frame(frames, part.body), world));
            let damage = if hurt { self.damage.value(part.body, part.component) } else { 0 };
            // A damaged gate of any type runs the class's prologue first
            // (`sub_1402D7680`), and nothing else while it is off.
            if let Kind::Gate { gate } = part.kind {
                let g = &mut gates[gate as usize];
                if g.gate_type == sensor::types::LASER_POINT {
                    changed |= g.damaged(damage, bools, numbers).1;
                    parts::laser_point_power(g, damage, numbers, &mut drive.power, gate_electric[gate as usize]);
                    continue;
                }
                if damage != 0 {
                    let (off, moved) = g.damaged(damage, bools, numbers);
                    changed |= moved;
                    if off {
                        continue;
                    }
                    // While it flickers on, a distance sensor draws but
                    // measures nothing (`sub_14032B9B0`, lines 1021 and
                    // 1060), and a radiation sensor reads 0 (line 2108).
                    if matches!(g.gate_type, sensor::types::DISTANCE | sensor::types::RADIATION) {
                        if parts::gate_draws(u32::from(g.gate_type)) {
                            parts::gate_power(g, bools, &mut drive.power, gate_electric[gate as usize]);
                        }
                        changed |= g.measures_nothing(numbers);
                        continue;
                    }
                }
            }
            match &mut part.kind {
                Kind::Button(b) => {
                    let powered = drive.power.held_level(b.electric) != 0.0;
                    let on = b.tick(bools[b.inputs[0] as usize], bools[b.inputs[1] as usize], powered, damage != 0, numbers);
                    // It gives its press only while its slot delivers.
                    let press = on && drive.power.consume(b.electric, parts::LAMP_DRAW) > 0.01;
                    changed |= bools[b.press as usize] != press;
                    bools[b.press as usize] = press;
                    if b.kind == 4 {
                        let value = clean(b.output_float);
                        changed |= numbers[b.floats[0] as usize] != value;
                        numbers[b.floats[0] as usize] = value;
                    }
                }
                // Lit, a lamp draws; it shines without electricity all the
                // same (`sub_1402AB720`).
                Kind::Light { input, light_is_on, electric } => {
                    let shines = self.flickers.light(part_index as u32, &self.damage, (part.body, part.component), damage);
                    *light_is_on = shines && bools[*input as usize];
                    if *light_is_on {
                        drive.power.consume(*electric, parts::LAMP_DRAW);
                    }
                }
                // What it draws is the lamps' ([`signal::Lamp`], below).
                Kind::Indicator { axes, on_off, value_f32, value_f32_2, value_bool, siren, .. } => {
                    // Damaged, its dials stay as they were; what it is
                    // switched to flickers with damage 1 and comes through
                    // above (`sub_14034CA80`, lines 111..131).
                    if damage == 0 {
                        *value_f32 = numbers[axes[0] as usize];
                        *value_f32_2 = numbers[axes[1] as usize];
                    }
                    let shines = self.flickers.indicator(part_index as u32, &self.damage, (part.body, part.component), damage);
                    *value_bool = shines && bools[*on_off as usize];
                    // A siren winds up and down by 0.0035 a tick
                    // (`sub_1402F8BA0`, 0x1402F911F..0x1402F914E).
                    if let Some(intensity) = siren {
                        let to = if *value_bool { *intensity + SIREN_WIND } else { *intensity - SIREN_WIND };
                        *intensity = to.max(0.0).min(1.0);
                    }
                    if let Some(lamp) = lamps.get(lamp_at).filter(|lamp| lamp.part as usize == part_index) {
                        let place = place.map(|(frame, world)| (frame, world.sensing()));
                        lamp.tick(*value_bool, numbers[axes[0] as usize], place, &mut drive.power, damage != 0);
                        lamp_at += 1;
                    }
                }
                Kind::LightDynamic(l) => {
                    let shines = self.flickers.light(part_index as u32, &self.damage, (part.body, part.component), damage);
                    l.tick(bools, numbers, &mut drive.power, shines);
                }
                Kind::ColourLight(l) => {
                    let shines = self.flickers.light(part_index as u32, &self.damage, (part.body, part.component), damage);
                    l.tick(composites, &mut drive.power, shines);
                }
                Kind::Valve(_) => {}
                Kind::Stabilizer { stabilizer } => drive.stabilizer(*stabilizer, numbers, damage != 0, place),
                Kind::Parachute { parachute } => drive.parachute(*parachute, bools, damage != 0, place),
                Kind::Chip { chip } => {
                    let chip = &mut chips[*chip as usize];
                    if !ahead {
                        let began = crate::prof::clock();
                        changed |= chip.run::<TELL>(bools, numbers, composites, guarded.then_some(&mut *purse));
                        chips_took += crate::prof::clock().saturating_sub(began);
                    }
                    changed |= chip.hand_out::<TELL>(bools, numbers, composites);
                }
                // Damaged or not (`sub_14029FF90`).
                Kind::Lua { lua } => {
                    let mut around = lua_part::Around {
                        bools,
                        numbers,
                        composites,
                        net: &mut drive.net,
                        fluids: &mut drive.fluids,
                        power: &mut drive.power,
                        place: place.map(|(frame, world)| (frame, world.sensing())),
                        pushes: Vec::new(),
                        fired: Vec::new(),
                    };
                    let lua = &mut lua_parts[*lua as usize];
                    let turn = lua.ticks().then_some(&mut *purse);
                    crate::chip::Purse::run(turn, || lua.tick(&mut around));
                    let lua_part::Around { pushes, fired, .. } = around;
                    drive.add_pushes(part.body, pushes);
                    fired.into_iter().for_each(|fired| weapons.push_fired(fired));
                    changed = true;
                }
                Kind::Gate { gate } if parts::is_part_gate(u32::from(gates[*gate as usize].gate_type)) => {
                    let damaged = self.damage.value(part.body, part.component) != 0;
                    let g = &mut gates[*gate as usize];
                    // A rail junction finds its node of the world's rails
                    // once, where it is at its first tick in the world, and
                    // sets the node's switch to its own state
                    // (`sub_1402D7680` case 0x2E, 0x1402D95AE..0x1402D9614).
                    if g.gate_type == 46 && !g.rail_searched {
                        if let Some((frame, world)) = place {
                            let at = frame.point(frame.turn(g.mount.position));
                            g.rail_node = world.sensing().rail_junction(at, 30.0);
                            if let Some(node) = g.rail_node {
                                rail_switches.push((node, g.rail_node_state));
                            }
                            g.rail_searched = true;
                        }
                    }
                    let state = g.rail_node_state;
                    changed |= parts::gate_tick(g, bools, &mut drive.power, gate_electric[*gate as usize], damaged);
                    if let (46, Some(node), true) = (g.gate_type, g.rail_node, g.rail_node_state != state) {
                        rail_switches.push((node, g.rail_node_state));
                    }
                }
                Kind::Gate { gate } => {
                    let g = &mut gates[*gate as usize];
                    if g.gate_type == sensor::types::TEMPERATURE && damage != 0 {
                        // sub_1402D7680 case 0x35 writes zero before its
                        // damage gate and leaves the ambient blend frozen.
                        let output = &mut numbers[g.numbers as usize + 3];
                        changed |= *output != 0.0;
                        *output = 0.0;
                    } else {
                        if matches!(g.gate_type, sensor::types::TEMPERATURE | sensor::types::RADIATION) {
                            let radiation = g.gate_type == sensor::types::RADIATION;
                            g.sensor.room = g.sensor.compartment.and_then(|index| {
                                let room = drive.fluids.compartments.get(index as usize)?;
                                Some((index, if radiation { room.v.rad } else { room.v.temp }))
                            });
                        }
                        if parts::gate_draws(u32::from(g.gate_type)) {
                            parts::gate_power(g, bools, &mut drive.power, gate_electric[*gate as usize]);
                        }
                        let world = place.map_or(&sensor::Quiet as &dyn sensor::Sensing, |(_, world)| world.sensing());
                        changed |= g.tick_in(bools, numbers, composites, programs, place.map(|(frame, _)| frame), world);
                        if g.gate_type == sensor::types::LOCATOR && g.output_bool_val && place.is_some() {
                            self.locator_pulses.push((part.body, part.component));
                        }
                    }
                }
                Kind::Seat { seat } => drive.seat(*seat, bools, numbers, composites),
                Kind::Motor { motor } => drive.motor(*motor, numbers),
                Kind::Cell { cell } => drive.cell(*cell, bools, numbers, place),
                Kind::Module { module } => drive.module(*module, bools, numbers, composites, place),
                Kind::Engine { engine } => drive.engine(*engine, bools, numbers, place),
                Kind::Wheel { wheel } => drive.wheel(*wheel, bools, numbers, place),
                Kind::Propeller { propeller } => drive.propeller(*propeller, numbers, place),
                Kind::Rudder { rudder } => drive.rudder(*rudder, numbers, place),
                Kind::Gear { gear } => drive.gear(*gear, bools, numbers),
                Kind::Rotor { rotor } => drive.rotor(*rotor, numbers, place),
                Kind::Gyro { gyro } => drive.gyro(*gyro, bools, numbers, place),
                Kind::Jet { jet } => drive.jet(*jet, bools, numbers, place),
                Kind::Rocket { rocket } => drive.rocket(*rocket, bools, numbers, composites, place),
                Kind::Panel { input, output, displays, shown, backlight, electric, powered, light_is_on, .. } => {
                    // Damaged, its composite does not pass, its instruments
                    // stay as they were - so does its output - and its
                    // backlight is off (`sub_140307230`, lines 71, 92 and
                    // 363); whether it has power is still noted.
                    if damage == 0 {
                        let value = composites[*input as usize];
                        let mut out = composites[*output as usize];
                        panel_tick(&value, &mut out, displays, shown);
                        changed |= composites[*output as usize] != out;
                        composites[*output as usize] = out;
                    }
                    // Its backlight, whether its buttons take a press, and
                    // what it draws (0x1402B2F88..0x1402B3024): 0.0001 for
                    // each instrument it has, while lit.
                    *light_is_on = damage == 0 && bools[*backlight as usize];
                    *powered = drive.power.held_level(*electric) > 0.0;
                    // An instrument left out of the document keeps the
                    // type 1 its constructor gives (`sub_1402AF500`,
                    // 0x1402AF50F), so it counts (0x1402B2AAD).
                    if *light_is_on && displays.iter().any(|d| d.map_or(1, |d| d.kind) != 0) {
                        drive.power.consume(*electric, parts::LAMP_DRAW);
                    }
                }
                Kind::Joint { joint } => drive.joint(*joint, bools, numbers),
                Kind::Signal { signal } => {
                    // The host's flare launcher puts request 87 on its own
                    // queue the tick it launches (`sub_140351230`).
                    if weapon_host {
                        if let (Some(launch), Some((frame, _))) = (signals[*signal as usize].launches(bools), place) {
                            weapons.push_fired(weapon::Fired::Flare { request: launch.request(frame) });
                        }
                    }
                    let place = place.map(|(frame, world)| (frame, world.sensing()));
                    changed |= signals[*signal as usize].tick(bools, numbers, composites, place, &mut drive.power, damage != 0);
                }
                Kind::Connector { connector } => {
                    let c = &mut connectors[*connector as usize];
                    // A magnet draws for what it pulls toward (step C).
                    if c.targets > 0 && c.electric != connector::NONE {
                        drive.power.consume(c.electric, connector::MAGNET_DRAW * c.targets as f32);
                    }
                    let damaged = self.damage.value(part.body, part.component) != 0;
                    changed |= c.tick(bools, drive.power.held_level(c.electric), damaged);
                }
                // Steps B and C (`sub_1402C8E40`, `sub_1402C93B0`) of a hook;
                // what step C hands a partner on this vehicle is put there
                // now, one on another vehicle is the rope manager's.
                Kind::Hook { hook, electric } => {
                    let h = &mut hooks[*hook as usize];
                    let frame = place.map(|(frame, _)| frame);
                    let draw = match place {
                        Some((_, world)) => h.step_b(bools, frame, |x, z| world.water(x, z)),
                        None => h.step_b(bools, frame, |_, _| 0.0),
                    };
                    if draw > 0.0 {
                        drive.power.consume(*electric, draw);
                    }
                    h.step_c(bools, numbers);
                    let damage = self.damage.value(part.body, part.component);
                    // Step B's electric link with a partner on this vehicle
                    // (0x1402C8EB4..): each of its two slots (`+424`,
                    // `+496`) with the partner's - a cable pulley's second
                    // when this is its "Rope 2" end -, while both are damaged
                    // less than 5.
                    let mine = h.electric;
                    for (k, partner) in h.partners.into_iter().enumerate() {
                        let Some(partner) = partner.filter(|p| p.local) else { continue };
                        let Some(other) = hooks.get(partner.hook as usize) else { continue };
                        let theirs = if partner.subtype == hook::subtypes::CABLE_PULLEY && partner.second { other.electric[1] } else { other.electric[0] };
                        if damage >= 5 || self.damage.value(other.body, other.component) >= 5 {
                            drive.power.unpartner(mine[k]);
                            drive.power.unpartner(theirs);
                        } else if !drive.power.has_partner(mine[k]) {
                            drive.power.relay(mine[k], theirs, true);
                        }
                    }
                    let h = &mut hooks[*hook as usize];
                    if damage < 5 {
                        for (k, sent) in h.sends(bools, composites).into_iter().enumerate() {
                            let Some((partner, value, composite)) = sent else { continue };
                            if !partner.local {
                                continue;
                            }
                            let Some(other) = hooks.get(partner.hook as usize) else { continue };
                            if self.damage.value(other.body, other.component) >= 5 {
                                continue;
                            }
                            let pass = hooks[*hook as usize].fluid_passes(k, &partner, other.fluid);
                            if let Some((mine, theirs, opening)) = pass {
                                drive.fluid_ropes.push(([mine, theirs], opening));
                            }
                            hooks[partner.hook as usize].receive(partner.second, value, composite, bools, composites);
                        }
                    }
                    let level = drive.power.held_level(*electric);
                    hooks[*hook as usize].unlatch(damage, level);
                }
                Kind::Moving(which) => {
                    let damage = self.damage.value(part.body, part.component);
                    if let Some(pipe) = moving.winch_pipe(*which) {
                        drive.pass_fluid(pipe);
                    }
                    changed |= moving.tick(*which, bools, numbers, &mut drive.net, &mut drive.power, damage)
                }
                Kind::Misc { misc: which } => {
                    let damage = self.damage.value(part.body, part.component);
                    if let Some(wheel) = misc.train(*which) {
                        let before = rail_wheels.wheels[wheel as usize].state.rps;
                        let push = rail_wheels.step_b(wheel, numbers, bools, &mut drive.net, place.map(|(frame, _)| frame));
                        drive.add_pushes(part.body, push);
                        changed |= rail_wheels.wheels[wheel as usize].state.rps.to_bits() != before.to_bits();
                    }
                    changed |= misc.tick_with_composites(*which, bools, &mut drive.power, damage, composites);
                    changed |= misc.tick_oil(*which, bools, numbers, &mut drive.net, damage);
                    if let Some((jack, drawn)) = misc.tick_oil_fluids(*which, &mut crate::fluid::net::SteamPipes::new(&mut drive.fluids)) {
                        drive.lift_oil(jack, drawn);
                    }
                    if let Some((compartment, heat_factor)) = misc.heater_heat(*which) {
                        changed |= drive.fluids.heat_compartment(compartment, heat_factor);
                    }
                    if let Some((frame, around)) = place {
                        changed |= misc.tick_sonar_outputs(*which, frame, around.sensing(), composites);
                        changed |= misc.tick_fishing(*which, frame, around.sensing(), bools, numbers, composites);
                    }
                }
                Kind::Weapon { weapon } => {
                    let mut around = weapon::Around {
                        bools,
                        numbers,
                        power: &mut drive.power,
                        damage: self.damage.value(part.body, part.component),
                        infinite_ammo,
                        ceasefire,
                        dlc: weapon_dlc_enabled,
                        host: weapon_host,
                        frame: place.map(|(frame, _)| frame),
                    };
                    changed |= weapons.tick(*weapon, &mut around);
                }
                // Written every tick, piped or not (0x14030637B..0x1403063AE).
                Kind::Tank { outputs, values } => {
                    for (at, value) in outputs.iter().zip(values.iter()) {
                        changed |= numbers[*at as usize] != *value;
                        numbers[*at as usize] = *value;
                    }
                }
                // `sub_1402A94D0`: `infinite_batteries || consume(electric,
                // 0.01) > 0.01`; a holder wired to nothing has power only
                // with infinite batteries.
                Kind::Holder { electric, fluid, buffer, item, damaged } => {
                    if !*damaged && crate::item::fills_from_fluid(item.item) {
                        if let Some(slot) = drive.fluids.slots.get_mut(*fluid as usize) {
                            if let Some(island) = drive.fluids.islands.get_mut(slot.island as usize) {
                                crate::fluid::to_volume(
                                    slot, island, buffer, -10.0, 1.0, true, false,
                                    1 << crate::fluid::OXYGEN,
                                );
                                crate::item::holder_fluid_charge(item, buffer);
                            }
                        }
                    }
                    let (power, electric) = (&mut drive.power, *electric);
                    let rate = place.map_or(1, |(_, world)| world.sensing().clock_rate());
                    crate::item::holder_tick(item, *damaged, || power.consume(electric, 0.01) > 0.01, rate as i32);
                }
                Kind::Steam { steam: index } => {
                    let Some(made) = steam.parts.get(*index as usize) else { continue };
                    let (outputs, electric, position, room_index) = (made.outputs, made.electric, made.position, made.compartment);
                    // Every 16th tick it looks at the air around it, its
                    // compartment's when it is in one (`sub_140224EA0`,
                    // `comp+448`).
                    let ambient = place.and_then(|(frame, world)| {
                        let sensing = world.sensing();
                        (sensing.clock().elapsed & 0xF == 0).then(|| {
                            let room = drive.fluids.compartments.get(room_index as usize);
                            sensing.ambient(frame.point(frame.turn(position)), room.map(|room| (room_index, room.v.temp)))
                        })
                    });
                    let before: [f32; 3] = outputs.map(|at| numbers.get(at as usize).copied().unwrap_or(0.0));
                    let rules = drive.rules;
                    {
                        let mut pipes = crate::fluid::net::SteamPipes::new(&mut drive.fluids);
                        let mut around = crate::steam::Around {
                            bools: &bools[..],
                            numbers: &mut numbers[..],
                            net: &mut drive.net,
                            electricity: power::Tap { grid: &mut drive.power, slot: electric },
                            pipes: &mut pipes,
                            infinite_fuel: rules.infinite_fuel,
                            overheating: rules.engine_overheating,
                            vehicle_damage: rules.vehicle_damage,
                            ambient,
                            frame: place.map(|(frame, _)| frame),
                        };
                        steam.tick(*index, &mut around);
                        // A train piston drives the wheels it is coupled to
                        // (case 0xA; it does nothing without them).
                        if let Some(p) = steam.parts.get_mut(*index as usize).filter(|p| p.kind == crate::steam::TRAIN_PISTON) {
                            if let Some(island) = rail_wheels.islands.get_mut(p.train as usize) {
                                crate::steam::train_piston(p, island, around.bools, &mut *around.pipes);
                            }
                        }
                    }
                    if let Some((frame, _)) = place {
                        drive.add_pushes(part.body, steam.cargo_force(*index, frame));
                    }
                    changed |= outputs.iter().zip(&before).any(|(at, was)| numbers.get(*at as usize).is_some_and(|now| now.to_bits() != was.to_bits()));
                }
                Kind::Nuclear { nuclear: index } => {
                    let Some(made) = nuclear.parts.get(*index as usize) else { continue };
                    let outputs = made.outputs;
                    // The compartment of an assembly is the one it shares
                    // its rod's heat with; a fuel rod's is the air it
                    // drifts toward.
                    let room_index = made.compartment;
                    // As a steam part, it looks at the air every 16th tick
                    // (`sub_140224EA0` at its place): the compartment's
                    // temperature when it is in one, else the open air's.
                    let ambient = place.and_then(|(frame, world)| {
                        let sensing = world.sensing();
                        (sensing.clock().elapsed & 0xF == 0).then(|| {
                            let room = drive.fluids.compartments.get(room_index as usize);
                            sensing.ambient(made.world(frame), room.map(|room| (room_index, room.v.temp)))
                        })
                    });
                    let rules = drive.rules;
                    let frame = place.map(|(frame, _)| frame);
                    let room = match (frame, drive.fluids.compartments.get_mut(room_index as usize)) {
                        (Some(frame), Some(c)) => {
                            let (floor, top) = crate::fluid::net::compartment_heights(frame, c.low, c.high);
                            Some(crate::nuclear::Room { v: &mut c.v, floor, top })
                        }
                        _ => None,
                    };
                    let before: [f32; 2] = outputs.map(|at| numbers.get(at as usize).copied().unwrap_or(0.0));
                    let mut around = crate::nuclear::Around {
                        bools: &bools[..],
                        numbers: &mut numbers[..],
                        overheating: rules.engine_overheating,
                        vehicle_damage: rules.vehicle_damage,
                        ambient,
                        frame,
                        room,
                    };
                    nuclear.tick(*index, &mut around);
                    changed |= outputs.iter().zip(&before).any(|(at, was)| numbers.get(*at as usize).is_some_and(|now| now.to_bits() != was.to_bits()));
                }
                Kind::Fluid { part } => changed |= drive.fluid(*part, bools, numbers, composites, place),
            }
            changed |= before.is_some_and(|before| before != part.kind);
        }
        drop(laps);
        self.chips_took = Took(chips_took);
        // The laser seekers' step C draws after every part's step B.
        for &(body, component, signal) in &self.seekers {
            if let signal::Signal::Radar(radar) = &mut signals[signal as usize] {
                radar.seeker_draw(bools, numbers, self.damage.value(body, component), &mut drive.power);
            }
        }
        let timed = crate::prof::zone(crate::prof::Zone::DriveEnd);
        drive.post_tick(numbers);
        // The train wheels' step C (`sub_1403180B0`), then their islands
        // turn in the body tick (`sub_1403AAAE0`).
        rail_wheels.step_c(numbers);
        rail_wheels.settle(place.map(|(frames, _)| frames));
        // The pistons' networks turn (`sub_1403DC680`, after the parts);
        // the reactors' assemblies hand their rods their reaction (vt+864).
        steam.settle();
        nuclear.after();
        if power_only {
            drive.end_power();
        }
        let flooded = self.flood_breaches(place);
        let drive = &mut self.drive;
        drive.fluids.stir(flooded);
        drive.end(place);
        let weighed = drive.ticked();
        drop(timed);
        if weighed {
            self.flooding_weighed();
        }
        let (bools, numbers, composites) = (&mut self.bools, &mut self.numbers, &mut self.composites);
        let chips = &mut self.chips;
        let (gates, signals, hooks) = (&mut self.gates, &mut self.signals, &mut self.hooks);
        let drive = &mut self.drive;
        // A drive that turns, or has just come to rest, is a change.
        changed |= due && !(was_quiet && drive.is_quiet());
        if !self.audio.is_empty() {
            let around = audio::Around { gates, signals, hooks, chips, bools, damage: &self.damage };
            changed |= self.audio.tick(around, place);
        }
        let _timed = crate::prof::zone(crate::prof::Zone::Links);
        for &(from, to) in &self.bool_links {
            let value = bools[from as usize];
            changed |= TELL && bools[to as usize] != value;
            bools[to as usize] = value;
        }
        for &(from, to) in &self.number_links {
            let value = numbers[from as usize];
            changed |= TELL && numbers[to as usize] != value;
            numbers[to as usize] = value;
        }
        for &(from, to) in &self.composite_links {
            let value = composites[from as usize];
            changed |= TELL && composites[to as usize] != value;
            composites[to as usize] = value;
        }
        if let (false, Some((frames, world))) = (self.screens.is_idle(), place) {
            screens::draw(&mut self.screens, signals, bools, chips, world.sensing(), |body| *train::frame(frames, body));
        }
        // A script put off has yet to act: the vehicle is not at rest.
        changed |= self.purse.is_behind();
        self.take_back_damage();
        self.gather_ignitions(struck);
        changed
    }
}

/// The insides of a vehicle's microprocessors ([`Chip::run`]), side by side
/// with the threads of the batch that have no vehicle of their own; what
/// they draw at random they draw in their order ([`sw_script::turn`]).
/// Whether anything inside one is other than before, and how long they took
/// together.
fn run_chips<const TELL: bool>(chips: &mut [Chip], bools: &[bool], numbers: &[f32], composites: &[Composite], purse: Option<&mut crate::chip::Purse>) -> (bool, u64) {
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
    let purses: Vec<_> = purse.iter().flat_map(|p| p.parts(chips.len())).map(std::sync::Mutex::new).collect();
    let turns = sw_script::turn::Turns::new(chips.len());
    let (changed, took) = (AtomicBool::new(false), AtomicU64::new(0));
    crate::workers::share_mut(chips, |j, chip| {
        let _timed = crate::prof::zone(crate::prof::Zone::PartsChip);
        let began = crate::prof::clock();
        let mut own = purses.get(j).map(|p| p.lock().unwrap_or_else(|e| e.into_inner()));
        if turns.run_as(j, || chip.run::<TELL>(bools, numbers, composites, own.as_deref_mut())) {
            changed.store(true, Relaxed);
        }
        took.fetch_add(crate::prof::clock().saturating_sub(began), Relaxed);
    });
    if let Some(purse) = purse {
        purses.iter().for_each(|p| purse.take_back(&p.lock().unwrap_or_else(|e| e.into_inner())));
    }
    (changed.into_inner(), took.into_inner())
}

/// Takes in the state of each weapon from the state block.
fn read_weapons(parts: &[Part], weapons: &mut weapon::Weapons, places: &[(usize, usize)], block: &[u8]) {
    for (part_index, part) in parts.iter().enumerate() {
        let Kind::Weapon { weapon } = part.kind else { continue };
        let Some(&(at, len)) = places.get(part_index) else { continue };
        let Some(state) = block.get(at..).and_then(|rest| rest.get(..len)) else { continue };
        weapons.read_state(weapon, state);
    }
}

/// The zone of [`crate::prof`] a part's tick is counted in.
fn part_zone(kind: &Kind) -> crate::prof::Zone {
    use crate::prof::Zone;
    match kind {
        Kind::Chip { .. } | Kind::Lua { .. } => Zone::PartsChip,
        Kind::Gate { .. } => Zone::PartsGate,
        Kind::Wheel { .. } => Zone::PartsWheel,
        Kind::Propeller { .. } | Kind::Rudder { .. } | Kind::Rotor { .. } | Kind::Jet { .. } | Kind::Rocket { .. } => Zone::PartsThrust,
        Kind::Engine { .. } | Kind::Module { .. } | Kind::Motor { .. } | Kind::Gear { .. } | Kind::Cell { .. } => Zone::PartsEngine,
        Kind::Seat { .. } | Kind::Gyro { .. } | Kind::Joint { .. } | Kind::Stabilizer { .. } | Kind::Parachute { .. } => Zone::PartsDrive,
        Kind::Fluid { .. } | Kind::Tank { .. } | Kind::Valve(_) => Zone::PartsFluid,
        Kind::Steam { .. } | Kind::Nuclear { .. } => Zone::PartsSteam,
        Kind::Misc { .. } | Kind::Moving(_) | Kind::Weapon { .. } | Kind::Hook { .. } | Kind::Connector { .. } => Zone::PartsMisc,
        _ => Zone::PartsOther,
    }
}

/// Whether a component's sample cell (`compartment_sample_pos`, whole
/// voxels, `def+312`: mirrored, turned and moved as its voxels are) lies
/// in a closed compartment of its body (`vt+808` -> `sub_14023D6F0`).
/// `cache` keeps the body's compartments once worked out; a body whose
/// hull the generator cannot finish has none.
fn in_compartment(cache: &mut Option<Vec<[i32; 3]>>, components: &[ComponentPlan], catalog: &mut Catalog, component: &ComponentPlan, sample: [f32; 3]) -> bool {
    let cells = cache.get_or_insert_with(|| {
        let Ok(kinds) = components.iter().map(|c| catalog.get(&c.definition)).collect::<Result<Vec<_>, _>>() else { return Vec::new() };
        let plates: Vec<[u32; 2]> = components.iter().zip(&kinds).map(|(c, k)| if k.class == CLASS_MICROPROCESSOR { c.chip.unwrap_or([1, 1]) } else { [0, 0] }).collect();
        crate::state::compartments_shared(catalog.hull_runs().as_deref(), components, &kinds, &plates).unwrap_or_default()
    });
    !cells.is_empty() && crate::state::in_compartment(cells, component.place(sample.map(|v| v as i32)))
}

/// Where a place on a component's own grid is in the body's, without the
/// mirroring of the component's definition: a microprocessor mirrors its
/// own nodes.
fn turned(component: &ComponentPlan, [x, y, z]: [i32; 3]) -> [i32; 3] {
    let (m, p) = (&component.rotation, &component.position);
    [p[0] + m[0] * x + m[3] * y + m[6] * z, p[1] + m[1] * x + m[4] * y + m[7] * z, p[2] + m[2] * x + m[5] * y + m[8] * z]
}

impl Button {
    /// The button's tick (`sub_14026EC20`; `sub_1402C34C0` in v1.15.33),
    /// given what its two input slots hold, whether its electric slot has
    /// charge (`ratio(e) > 0`, or infinite batteries) and whether it is
    /// damaged; returns whether it is on. A keypad writes its number slots
    /// into `numbers` when a value came.
    ///
    /// Damage is as having no electricity: neither the hand nor the node
    /// counts, a push button lets go, any other stays as it is and keeps
    /// giving it. A keypad looks at neither.
    fn tick(&mut self, node: bool, node_2: bool, powered: bool, damaged: bool, numbers: &mut [f32]) -> bool {
        let mut on = self.button_is_on;
        let mut changed = node != self.input_from_node;
        self.input_from_node = node;
        let powered = powered && !damaged;
        // Without electricity nothing the hand or the node does counts,
        // and a push button lets go.
        if !powered {
            self.input_from_world = false;
            self.input_from_world_2 = false;
            self.input_from_node = false;
            if self.kind == 0 {
                on = false;
                changed = false;
            }
        }
        // The node sets a push button and a toggle only while they are
        // whole (`sub_1402C34C0`, line 97), also one without electricity.
        if damaged && self.kind <= 1 {
            changed = false;
        }
        let n = self.input_from_node;
        match self.kind {
            // Push: every change of the hand's input turns it over, so it
            // is on while held. A change at the node sets it outright.
            0 => {
                if self.input_from_world_processed != self.input_from_world {
                    self.input_from_world_processed = self.input_from_world;
                    on = !self.button_is_on;
                }
                if changed && node != self.button_is_on {
                    on = node;
                }
            }
            // Toggle: every press turns it over.
            1 => {
                if self.input_from_world {
                    self.input_from_world = false;
                    on = !self.button_is_on;
                }
                if changed && node != self.button_is_on {
                    on = node;
                }
            }
            // Key: held for its time it goes on; the next press turns it
            // off, and has to be let go before it counts again.
            2 => {
                let (world, a) = (self.input_from_world, self.key_anim_value);
                if !world {
                    self.latches[0] = false;
                }
                if !n {
                    self.latches[1] = false;
                }
                if self.button_is_on {
                    if (world && world != self.input_from_world_processed) || (n && changed) {
                        on = false;
                        self.latches = [true; 2];
                    }
                } else {
                    let held = (world && !self.latches[0]) || (n && !self.latches[1]);
                    let next = if held {
                        a + 1.0 / (self.settings.hold_duration * 60.0).max(1.0)
                    } else {
                        a - ((1.0 - a) * 0.075 + 0.025)
                    };
                    self.key_anim_value = next.clamp(0.0, 1.0);
                    if self.key_anim_value == 1.0 {
                        on = true;
                    }
                }
                self.input_from_world_processed = world;
            }
            // Lock: a press counts only while the node says so.
            3 => {
                if n {
                    if self.input_from_world {
                        self.input_from_world = false;
                        on = !self.button_is_on;
                    }
                } else {
                    self.input_from_world = false;
                }
            }
            // Lever: up and down, by hand or by node, move its value.
            4 => {
                self.input_from_node_2 = node_2 && powered;
                let up = n || self.input_from_world;
                let down = self.input_from_node_2 || self.input_from_world_2;
                if self.input_from_world_processed != (up || down) {
                    self.input_from_world_processed = up || down;
                    on = !self.button_is_on;
                }
                let (min, max) = (self.settings.min_lever_value, self.settings.max_lever_value);
                let step = (max - min) * self.settings.sensitivity * STEP;
                if up {
                    self.output_float += step;
                }
                if down {
                    self.output_float -= step;
                }
                self.output_float = self.output_float.max(min).min(max);
            }
            // Keypads: a value that came (request 11) goes out once; the
            // large one is on for two ticks after it.
            5 if self.new_value => {
                numbers[self.floats[0] as usize] = clean(self.output_float);
                self.new_value = false;
            }
            6 => {
                if self.new_value {
                    numbers[self.floats[0] as usize] = clean(self.output_float);
                    numbers[self.floats[1] as usize] = clean(self.output_float_2);
                    on = true;
                    self.new_value = false;
                    self.pulse = 1;
                } else if self.pulse != 0 {
                    self.pulse -= 1;
                } else {
                    on = false;
                }
            }
            _ => {}
        }
        self.button_is_on = on;
        on
    }
}

/// What a button puts out of a number: 0 for an infinite one
/// (`fdclass(x) == FP_INFINITE`, 0x14026F27B) and 0 for NaN too
/// (`ucomiss x,x; setp` falls through to `xorps`, 0x14026F286..0x14026F291;
/// the keypads the same at 0x14026F2C4, 0x14026F305, 0x14026F331).
fn clean(x: f32) -> f32 {
    if x.is_finite() {
        x
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{ComponentDefinition, LogicNode, Voxel};

    fn catalog() -> Catalog {
        let cell = |position| Voxel { position, flags: 1, shape: 0 };
        let node = |is_output, kind, position| LogicNode { is_output, kind, position };
        let mut catalog = Catalog::empty();
        let button = |button_type| ComponentDefinition {
            class: CLASS_BUTTON,
            voxels: vec![cell([0, 0, 0])],
            nodes: vec![node(true, ON_OFF, [0, 0, 0]), node(false, ON_OFF, [0, 1, 0]), node(false, 4, [0, 0, 0])],
            button_type,
            ..Default::default()
        };
        catalog.insert("button_push", button(0));
        catalog.insert("button_toggle", button(1));
        catalog.insert("button_key", button(2));
        catalog.insert(
            "lever",
            ComponentDefinition {
                class: CLASS_BUTTON,
                voxels: vec![cell([0, 0, 0])],
                nodes: vec![node(false, ON_OFF, [1, 1, 0]), node(false, ON_OFF, [0, 1, 0]), node(true, NUMBER, [0, 0, 0])],
                button_type: 4,
                ..Default::default()
            },
        );
        catalog.insert(
            "lamp",
            ComponentDefinition {
                class: CLASS_INDICATOR,
                voxels: vec![cell([0, 0, 0])],
                nodes: vec![node(false, ON_OFF, [0, 0, 0])],
                indicator_type: 1,
                ..Default::default()
            },
        );
        catalog.insert(
            "dial",
            ComponentDefinition {
                class: CLASS_INDICATOR,
                voxels: vec![cell([0, 0, 0])],
                nodes: vec![node(false, NUMBER, [0, 0, 0]), node(false, ON_OFF, [0, 1, 0])],
                ..Default::default()
            },
        );
        catalog.insert(
            "light",
            ComponentDefinition { class: CLASS_LIGHT, voxels: vec![cell([0, 0, 0])], nodes: vec![node(false, ON_OFF, [0, 0, 0])], ..Default::default() },
        );
        catalog.insert("01_block", ComponentDefinition { class: 0, voxels: vec![cell([0, 0, 0])], ..Default::default() });
        catalog.insert("microprocessor", ComponentDefinition { class: CLASS_MICROPROCESSOR, voxels: vec![cell([0, 0, 0])], ..Default::default() });
        catalog
    }

    #[test]
    fn class52_module_values_follow_their_node_kinds_and_directions() {
        let node = |is_output, kind| LogicNode { is_output, kind, position: [0, 0, 0] };
        let cell = Voxel { position: [0, 0, 0], flags: 1, shape: 0 };
        let module = |engine_module_type: u32, nodes: Vec<LogicNode>| ComponentDefinition {
            class: CLASS_MODULAR,
            voxels: vec![cell],
            nodes,
            engine_module_type,
            ..Default::default()
        };
        let mut catalog = Catalog::empty();
        catalog.insert("module_starter", module(7, vec![node(false, ON_OFF), node(false, 4)]));
        catalog.insert("module_clutch", module(3, vec![node(false, NUMBER)]));
        catalog.insert("module_crankshaft", module(0, vec![node(true, NUMBER)]));
        catalog.insert("module_cylinder", module(1, vec![node(true, COMPOSITE)]));
        let plan = vehicle(
            &[
                ("module_starter", [0, 0, 0], ""),
                ("module_clutch", [2, 0, 0], ""),
                ("module_crankshaft", [4, 0, 0], ""),
                ("module_cylinder", [6, 0, 0], ""),
            ],
            &[],
        );
        let logic = Logic::of(&plan, &mut catalog);
        let modules = &logic.drive.modular.modules;
        assert_eq!(modules.len(), 4);
        assert_eq!(modules[0].electric, 0);
        assert_eq!(
            (modules[0].bool_in, modules[0].float_in, modules[0].float_out, modules[0].composite),
            (0, 0, 1, 0)
        );
        assert_eq!(
            (modules[1].bool_in, modules[1].float_in, modules[1].float_out, modules[1].composite),
            (1, 2, 3, 1)
        );
        assert_eq!(
            (modules[2].bool_in, modules[2].float_in, modules[2].float_out, modules[2].composite),
            (2, 4, 5, 2)
        );
        assert_eq!(
            (modules[3].bool_in, modules[3].float_in, modules[3].float_out, modules[3].composite),
            (3, 6, 7, 3)
        );
    }

    /// The logic with the game's `infinite_batteries`: buttons without a
    /// battery take presses then only (`sub_14026EC20`).
    fn powered(mut logic: Logic) -> Logic {
        logic.set_infinite_batteries(true);
        logic
    }

    /// A vehicle of one body: components by name and place, turned the
    /// plain way, and links.
    fn vehicle(components: &[(&str, [i32; 3], &str)], links: &[(u32, [i32; 3], [i32; 3])]) -> Blueprint {
        Blueprint::parse(&document(components, links)).unwrap()
    }

    /// The same as the text it is read from.
    fn document(components: &[(&str, [i32; 3], &str)], links: &[(u32, [i32; 3], [i32; 3])]) -> String {
        let mut text = String::from("<vehicle><bodies><body><components>");
        for (name, [x, y, z], more) in components {
            text += &format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\" {more}><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        }
        text += "</components></body></bodies><logic_node_links>";
        for (kind, [a, b, c], [d, e, f]) in links {
            text += &format!(
                "<logic_node_link type=\"{kind}\"><voxel_pos_0 x=\"{a}\" y=\"{b}\" z=\"{c}\"/><voxel_pos_1 x=\"{d}\" y=\"{e}\" z=\"{f}\"/></logic_node_link>"
            );
        }
        text + "</logic_node_links></vehicle>"
    }

    /// What a microprocessor is made of, to go into [`vehicle`]'s third
    /// place: so wide, with these nodes, parts and connections.
    fn chip(more: &str, width: u32, nodes: &[String], parts: &[String], bridges: &[String]) -> String {
        format!(
            "><microprocessor_definition width=\"{width}\" length=\"1\" {more}><nodes>{}</nodes><group><components>{}</components>\
             <components_bridge>{}</components_bridge></group></microprocessor_definition",
            nodes.concat(),
            parts.concat(),
            bridges.concat()
        )
    }

    /// A node at `x` along the microprocessor, for the connection of its
    /// own number: taking a value from the vehicle (`mode` 1) or giving
    /// one.
    fn node(id: u32, mode: u32, kind: u32, x: i32) -> String {
        format!("<n id=\"{id}\" component_id=\"{id}\"><node mode=\"{mode}\" type=\"{kind}\"><position x=\"{x}\"/></node></n>")
    }

    /// A part or a connection inside: its type, id, attributes, and what
    /// its inputs take from, by name.
    fn inner(kind: u32, id: u32, attributes: &str, inputs: &[(&str, u32)]) -> String {
        let inputs: String = inputs.iter().map(|(name, from)| format!("<{name} component_id=\"{from}\"/>")).collect();
        format!("<c type=\"{kind}\"><object id=\"{id}\" {attributes}>{inputs}</object></c>")
    }

    fn lamp_is_on(logic: &Logic, part: usize) -> bool {
        match logic.parts()[part].kind {
            Kind::Indicator { value_bool, .. } => value_bool,
            Kind::Light { light_is_on, .. } => light_is_on,
            Kind::Button(b) => b.button_is_on,
            _ => false,
        }
    }

    /// A pump jack on the swivel of a well (`sub_1403B6400` case 4 and
    /// `sub_1402BFB90`): coupled to it, it takes the oil the well head has
    /// drawn while its rod is out, and presses it into its pipe when the rod
    /// goes down.
    #[test]
    fn a_pump_jack_takes_the_oil_of_the_well_under_it_and_presses_it_on() {
        let mut catalog = Catalog::empty();
        let mut define = |name: &str, attributes: &str, inner: &str| {
            let text = format!("<definition mass=\"1\" {attributes}>{inner}<voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>");
            catalog.insert(name, ComponentDefinition::parse(&text).unwrap());
        };
        let coupling = |facing: u32, name: &str, gender: u32| {
            format!("<couplings><coupling orientation=\"{facing}\" coupling_type=\"oil_rig\" coupling_name=\"{name}\" coupling_gender=\"{gender}\"><position/></coupling></couplings>")
        };
        let pipe = |facing: u32| {
            format!(
                "<surfaces><surface orientation=\"{facing}\" shape=\"3\" trans_type=\"2\"><position/></surface></surfaces>\
                 <logic_nodes><logic_node orientation=\"{facing}\" mode=\"1\" type=\"3\"><position/></logic_node></logic_nodes>"
            )
        };
        define("head", "type=\"59\" oil_component_type=\"5\"", "");
        define("swivel", "type=\"59\" oil_component_type=\"4\"", &coupling(2, "swivel", 2));
        define(
            "jack",
            "type=\"7\" flags=\"2147500096\" constraint_type=\"1\" constraint_axis=\"1\" constraint_range_of_motion=\"2.5\" pump_pressure=\"10000\"",
            &(coupling(3, "pumpjack", 1) + &pipe(0) + "<voxel_location_child y=\"1\"/>"),
        );
        define("jack_b", "type=\"7\" flags=\"128\" constraint_type=\"1\" constraint_axis=\"1\"", "");
        define("tank", "type=\"24\" water_component_type=\"8\"", &pipe(1));
        let component = |name: &str, x: i32, y: i32| format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\"/></o></c>");
        let text = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components>{}</components></body><body unique_id=\"2\"><components>{}</components></body></bodies></vehicle>",
            [component("head", 5, 0), component("swivel", 0, 0), component("jack", 0, 1), component("tank", 1, 1)].concat(),
            component("jack_b", 0, 2),
        );
        let mut logic = Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog);
        let rigs: Vec<(u32, Option<u32>)> = logic.misc().rigs().map(|(i, _, _, _, rig)| (i, rig.jack)).collect();
        assert_eq!(rigs, [(0, None), (1, Some(0))]);
        logic.misc_mut().rig_mut(1).unwrap().1.partner = Some(0);
        logic.misc_mut().rig_mut(0).unwrap().1.volumes[1].vol[5] = 14.0;
        let held = |logic: &Logic| (logic.misc().rigs().next().unwrap().4.volumes[1].vol[5], logic.drive().jacks[0].volume.vol[5]);
        // The rod in the middle, as built: half of its ten.
        logic.tick();
        assert_eq!(held(&logic), (9.0, 5.0));
        // All the way out.
        logic.drive_mut().joints[0].state.reading = 1.25;
        logic.tick();
        logic.tick();
        assert_eq!(held(&logic), (4.0, 10.0));
        // Down: nothing more goes in, and what it holds goes into the pipe
        // and never back.
        logic.drive_mut().joints[0].state.reading = -1.25;
        for _ in 0..600 {
            logic.tick();
        }
        let (drawn, left) = held(&logic);
        assert_eq!(drawn, 4.0);
        let jack = logic.drive().jacks[0];
        let pressed = logic.drive().fluids.islands.iter().map(|v| v.vol[5]).sum::<f32>() + logic.drive().fluids.tank(0, 3).unwrap().0.vol[5];
        assert!(left < 5.0 && (pressed + left - 10.0).abs() < 1e-3, "{jack:?} pressed {pressed}");
        // On its way down it takes nothing more, and what comes out is what
        // the rod takes the room of, a metre in a hundred and twenty ticks
        // as in the lab (`oil.md` 5): the swivel, whose turn is before the
        // jack's, sees the same room as it. Once it stands the swivel fills
        // up what the last push gave too much, less than a tick's way.
        let mut slow = Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog);
        slow.misc_mut().rig_mut(1).unwrap().1.partner = Some(0);
        slow.misc_mut().rig_mut(0).unwrap().1.volumes[1].vol[5] = 14.0;
        slow.drive_mut().joints[0].state.reading = 1.25;
        for _ in 0..3 {
            slow.tick();
        }
        assert_eq!(held(&slow), (4.0, 10.0));
        for tick in 1..=60 {
            slow.drive_mut().joints[0].state.reading = 1.25 - f64::from(tick) / 120.0;
            slow.tick();
            assert_eq!(held(&slow).0, 4.0, "tick {tick}");
        }
        for _ in 0..5 {
            slow.tick();
        }
        let (drawn, kept) = held(&slow);
        assert!(drawn > 4.0 - 1.0 / 30.0 && (kept - 8.0).abs() < 1e-3, "{drawn} {kept}");
        // A well head on another vehicle is the same to it: its volumes are
        // lent for the tick.
        let mut apart = Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog);
        let mut volumes = [crate::steam::Volume::default(); 2];
        volumes[1].vol[5] = 14.0;
        apart.misc_mut().rig_mut(1).unwrap().1.lent = Some(Box::new(volumes));
        apart.tick();
        let lent = apart.misc().rigs().nth(1).unwrap().4.lent.as_ref().unwrap()[1].vol[5];
        assert_eq!((lent, apart.drive().jacks[0].volume.vol[5]), (9.0, 5.0));
        // The volume is in the state clients get.
        let mut state = [0u8; 134];
        logic.write_state(&[(0, 0), (0, 0), (0, 134), (0, 0)], &mut state);
        assert_eq!(state[70..74], jack.volume.total.to_le_bytes());
        assert_eq!(state[102..106], left.to_le_bytes());
    }

    /// Definitions of parts that drive, as the game's files have them,
    /// cut down: a seat with its nodes each in a place of its own, a
    /// motor with its shaft out of +y, and a ray-cast wheel with its shaft
    /// out of -y.
    fn driving(catalog: &mut Catalog) {
        let node = |mode: u32, kind: u32, [x, y, z]: [i32; 3], facing: u32| {
            format!("<logic_node orientation=\"{facing}\" mode=\"{mode}\" type=\"{kind}\"><position x=\"{x}\" y=\"{y}\" z=\"{z}\"/></logic_node>")
        };
        let part = |attributes: &str, shaft: Option<u32>, nodes: &[String]| {
            let surface = shaft.map_or(String::new(), |facing| format!("<surfaces><surface orientation=\"{facing}\" shape=\"3\" trans_type=\"1\"><position/></surface></surfaces>"));
            let text = format!("<definition {attributes}>{surface}<logic_nodes>{}</logic_nodes><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>", nodes.concat());
            ComponentDefinition::parse(&text).unwrap()
        };
        let seat = [node(0, 0, [0, 1, 0], 0), node(0, 0, [0, 2, 0], 0), node(0, 1, [0, 3, 0], 0), node(0, 1, [0, 4, 0], 0), node(0, 1, [-1, 0, 0], 0), node(0, 1, [0, 0, 1], 0), node(0, 0, [1, 0, 0], 0)];
        catalog.insert("seat", part("type=\"1\" mass=\"10\"", None, &seat));
        let motor = [node(1, 2, [0, 0, 0], 2), node(1, 4, [0, 0, 0], 0), node(1, 1, [0, 0, 0], 0)];
        catalog.insert("motor", part("type=\"31\" mass=\"5\" electric_magnitude=\"1.2\" force_emitter_max_force=\"2\"", Some(2), &motor));
        let wheel = [node(1, 0, [0, 0, 0], 0), node(1, 2, [0, 0, 0], 3), node(1, 1, [0, 0, 0], 0), node(1, 1, [1, 0, 0], 0)];
        let battery = [node(1, 4, [0, 0, 0], 0), node(0, 1, [0, 0, 0], 0)];
        catalog.insert("battery", part("type=\"31\" mass=\"10\" electric_type=\"2\" electric_charge_capacity=\"1600\"", None, &battery));
        catalog.insert("wheel", part("type=\"41\" mass=\"20\" flags=\"8388609\" wheel_radius=\"0.5\" constraint_axis=\"1\"", Some(3), &wheel));
    }

    /// A world with people in it and nothing else.
    struct Crowd(Vec<[f64; 3]>);

    impl sensor::Sensing for Crowd {
        fn people(&self) -> &[[f64; 3]] {
            &self.0
        }
    }

    impl Surroundings for Crowd {
        fn ray(&self, _: [f64; 3], _: [f32; 3], _: f32) -> Option<crate::drive::wheel::Contact> {
            None
        }
        fn water(&self, _: f64, _: f64) -> f64 {
            f64::NEG_INFINITY
        }
        fn sensing(&self) -> &dyn sensor::Sensing {
            self
        }
    }

    /// [`screens::DRAW_NEAR`] is one for all tests.
    static DRAWS: std::sync::Mutex<()> = std::sync::Mutex::new(());

    /// The pictures of a vehicle have a share of each tick, however long
    /// their scripts draw; what there is no time for comes in the next
    /// ticks, and none is left out.
    #[test]
    fn long_drawings_share_a_little_of_each_tick() {
        const SCRIPTS: usize = 20;
        let mut catalog = catalog();
        let put = |is_output, kind, position| LogicNode { is_output, kind, position };
        catalog.insert(
            "monitor",
            ComponentDefinition { class: signal::CLASS_MONITOR, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], nodes: vec![put(false, 6, [0; 3]), put(true, 5, [0; 3]), put(false, 0, [0; 3])], ..Default::default() },
        );
        // Each draws over the one before; the error shows that it has run.
        let blocks: Vec<String> = (0..SCRIPTS)
            .map(|k| {
                let over = if k == 0 { String::new() } else { format!("<in2 component_id=\"{}\" node_index=\"1\"/>", 9 + k) };
                format!("<c type=\"56\"><object id=\"{}\" script=\"function onDraw() for i=1,3000000 do end local x = nil + 1 end\">{over}</object></c>", 10 + k)
            })
            .collect();
        let picture = format!("<c type=\"7\"><object id=\"2\"><in1 component_id=\"{}\" node_index=\"1\"/></object></c>", 9 + SCRIPTS);
        let text = document(
            &[("monitor", [0, 0, 0], ""), ("microprocessor", [0, 5, 0], &chip("", 1, &[node(2, 0, 6, 0)], &blocks, &[picture])), ("button_toggle", [9, 0, 0], "")],
            &[(6, [0, 5, 0], [0, 0, 0]), (0, [9, 0, 0], [0, 0, 0])],
        );
        let _one_at_a_time = DRAWS.lock().unwrap_or_else(|e| e.into_inner());
        let mut logic = powered(Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog));
        assert_eq!((logic.screens.count(), logic.loose_links), (1, 0), "{:?}", logic.loose);
        let world = Crowd(vec![[103.0, 1.0, 0.0]]);
        let frame = [BodyFrame::new([100.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 100.0)];
        logic.press([9, 0, 0], [0.0; 3], true, false);
        logic.press([9, 0, 0], [0.0; 3], false, false);
        let drawn = |logic: &Logic| logic.chips()[0].scripts().iter().filter(|s| s.draw_error().is_some()).count();
        screens::DRAW_NEAR.store(15, std::sync::atomic::Ordering::Relaxed);
        let mut most = 0;
        for _ in 0..50_000 {
            let before = drawn(&logic);
            logic.tick_bodies(Some((&frame, &world)), false);
            most = most.max(drawn(&logic) - before);
            if drawn(&logic) == SCRIPTS {
                break;
            }
        }
        screens::DRAW_NEAR.store(0, std::sync::atomic::Ordering::Relaxed);
        assert_eq!(drawn(&logic), SCRIPTS);
        assert!((1..SCRIPTS).contains(&most), "{most} in one tick");
    }

    /// What one vehicle's scripts may hold is theirs together, in a copy of
    /// the vehicle as well: four of these fit.
    #[test]
    fn the_scripts_of_a_vehicle_share_their_memory() {
        let mut catalog = catalog();
        let blocks: Vec<String> = (0..6).map(|k| inner(56, 10 + k, "script=\"s = string.rep('x', 50 * 1048576)\"", &[])).collect();
        let text = document(&[("microprocessor", [0, 5, 0], &chip("", 1, &[], &blocks, &[]))], &[]);
        let logic = Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog);
        let runs = |logic: &Logic| logic.chips()[0].scripts().iter().filter(|s| s.error().is_none()).count();
        assert_eq!((logic.chips()[0].scripts().len(), runs(&logic)), (6, 4));
        let copy = logic.clone();
        drop(logic);
        // Those that were stopped are not begun again.
        assert_eq!(runs(&copy), 4);
    }

    /// A script that takes a touch in its `onDraw`, as many a targeting
    /// screen does: on the original's dedicated server it never does. With
    /// [`screens::DRAW_NEAR`] it does on the monitor it is wired to, through
    /// a video switchbox and a second script that draws over it, while a
    /// player is near and the monitor is on; the touch inside `onTick` is
    /// one tick long.
    #[test]
    fn a_monitors_scripts_draw_while_a_player_is_near() {
        let mut catalog = catalog();
        let put = |is_output, kind, position| LogicNode { is_output, kind, position };
        catalog.insert(
            "monitor",
            ComponentDefinition { class: signal::CLASS_MONITOR, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], nodes: vec![put(false, 6, [0; 3]), put(true, 5, [0; 3]), put(false, 0, [0; 3])], ..Default::default() },
        );
        let picks = "function onTick() t=input.getBool(1) and not was was=input.getBool(1) n=(n or 0)+1 output.setNumber(1,picked or 0) output.setNumber(2,w or 0) end                      function onDraw() w=screen.getWidth()+screen.getHeight()/100 screen.drawText(1,1,'x') if t then picked=(picked or 0)+1 end end";
        let fails = "function onTick() output.setNumber(1,7) end function onDraw() local x = nil + 1 end";
        let text = document(
            &[
                ("monitor", [0, 0, 0], ""),
                (
                    "microprocessor",
                    [0, 5, 0],
                    &chip(
                        "",
                        3,
                        // The touch comes in, the picture and the number go out.
                        &[node(1, 1, 5, 0), node(2, 0, 6, 1), node(3, 0, 5, 2)],
                        &[
                            inner(56, 10, &format!("script=\"{picks}\""), &[("in1", 1)]),
                            // On: the first script's picture; off: none.
                            format!("<c type=\"57\"><object id=\"11\"><in1 component_id=\"10\" node_index=\"1\"/><in3 component_id=\"12\"/></object></c>"),
                            inner(33, 12, "v=\"true\"", &[]),
                            format!("<c type=\"56\"><object id=\"13\" script=\"{fails}\"><in2 component_id=\"11\"/></object></c>"),
                        ],
                        &[inner(4, 1, "", &[]), format!("<c type=\"7\"><object id=\"2\"><in1 component_id=\"13\" node_index=\"1\"/></object></c>"), inner(5, 3, "", &[("in1", 10)])],
                    ),
                ),
                ("button_toggle", [9, 0, 0], ""),
            ],
            &[(5, [0, 0, 0], [0, 5, 0]), (6, [1, 5, 0], [0, 0, 0]), (0, [9, 0, 0], [0, 0, 0])],
        );
        let plan = Blueprint::parse(&text).unwrap();
        let _one_at_a_time = DRAWS.lock().unwrap_or_else(|e| e.into_inner());
        // How often a touch was picked up and the screen's size it was
        // told, after a touch of 20 ticks.
        let run = |near: u32, people: Vec<[f64; 3]>, on: bool| {
            let mut logic = powered(Logic::of(&plan, &mut catalog.clone()));
            assert_eq!((logic.screens.count(), logic.loose_links), (1, 0), "{:?}", logic.loose);
            screens::DRAW_NEAR.store(near, std::sync::atomic::Ordering::Relaxed);
            let world = Crowd(people);
            let frame = [BodyFrame::new([100.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 100.0)];
            if on {
                logic.press([9, 0, 0], [0.0; 3], true, false);
                logic.press([9, 0, 0], [0.0; 3], false, false);
            }
            for tick in 0..60 {
                if tick == 20 || tick == 40 {
                    assert!(logic.press([0, 0, 0], [0.0; 3], tick == 20, false).is_some());
                }
                logic.tick_bodies(Some((&frame, &world)), false);
            }
            screens::DRAW_NEAR.store(0, std::sync::atomic::Ordering::Relaxed);
            let scripts = logic.chips()[0].scripts();
            assert_eq!((scripts[0].error(), scripts[0].draw_error(), scripts[1].error()), (None, None, None));
            let out = logic.composite(logic.composites.len() as u32 - 1).numbers;
            ([out[0], out[1]], scripts[1].draw_error().is_some())
        };
        let by = vec![[103.0, 1.0, 0.0]];
        assert_eq!(run(15, by.clone(), true), ([1.0, 32.32], true), "near a monitor that is on");
        assert_eq!(run(0, by.clone(), true), ([0.0; 2], false), "as the original's server");
        assert_eq!(run(15, vec![[130.0, 0.0, 0.0]], true), ([0.0; 2], false), "nobody near");
        assert_eq!(run(15, by, false), ([0.0; 2], false), "a monitor that is off");
    }

    /// A rotor with two torque nodes (`rotor_coaxial_*`) turns by its first
    /// only (`sub_140251D30` binds node 0 to `comp+440`, step C takes
    /// `comp+472`): on a motor's shaft by its first it turns, by its second
    /// it does not.
    #[test]
    fn a_rotor_turns_by_its_first_torque_node_only() {
        let rotor = |first: u32, second: u32| {
            let torque = |facing: u32, mode: u32| format!("<logic_node orientation=\"{facing}\" mode=\"{mode}\" type=\"2\"><position/></logic_node>");
            let number = "<logic_node mode=\"1\" type=\"1\"><position/></logic_node>";
            let text = format!(
                "<definition type=\"2\" mass=\"10\" flags=\"1073741825\" force_emitter_max_force=\"50000\" force_emitter_rotation_speed=\"1\"><surfaces><surface orientation=\"2\" shape=\"3\" trans_type=\"1\"><position/></surface><surface orientation=\"3\" shape=\"3\" trans_type=\"1\"><position/></surface></surfaces><logic_nodes>{number}{number}{}{number}{}</logic_nodes><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>",
                torque(first, 1),
                torque(second, 0)
            );
            ComponentDefinition::parse(&text).unwrap()
        };
        for (first, second, turns) in [(3, 2, true), (2, 3, false)] {
            let mut catalog = catalog();
            driving(&mut catalog);
            catalog.insert("rotor", rotor(first, second));
            // The motor's shaft comes out of its +y into the rotor above.
            let plan = vehicle(&[("motor", [0, 0, 0], ""), ("rotor", [0, 1, 0], "")], &[]);
            let logic = Logic::of(&plan, &mut catalog);
            let drive = logic.drive();
            assert_eq!((drive.rotors.len(), drive.net.islands.len()), (1, 1));
            assert_eq!(drive.net.slots[drive.rotors[0].slot as usize].joined(), turns, "first node facing {first}");
        }
    }

    #[test]
    fn a_seat_drives_a_motor_and_the_wheel_on_its_shaft() {
        let mut catalog = catalog();
        driving(&mut catalog);
        // A seat whose first hotkey is a push button; a motor with a wheel
        // on its shaft, wired to a battery; "Axis 2" (W / S) to the motor's
        // throttle, the hotkey to the wheel's brake.
        let plan = vehicle(
            &[("seat", [0, 5, 0], "hotkey_0=\"1\""), ("motor", [4, 0, 0], ""), ("wheel", [4, 1, 0], "wheel_size=\"2\" tire_type=\"0\""), ("battery", [6, 0, 0], "")],
            &[(NUMBER, [0, 5, 1], [4, 0, 0]), (ON_OFF, [1, 5, 0], [4, 1, 0]), (4, [6, 0, 0], [4, 0, 0])],
        );
        let mut logic = Logic::of(&plan, &mut catalog);
        assert_eq!((logic.parts().len(), logic.links(), logic.loose_links), (4, 2, 0));
        assert_eq!(
            logic.parts().iter().map(|p| p.kind).collect::<Vec<_>>(),
            [Kind::Seat { seat: 0 }, Kind::Motor { motor: 0 }, Kind::Wheel { wheel: 0 }, Kind::Cell { cell: 0 }]
        );
        assert_eq!((logic.drive().power.nets(), logic.drive().power.slots.len()), (1, 2));
        let drive = logic.drive();
        // Motor and wheel are one island; the wheel is as its vehicle
        // states it.
        assert_eq!((drive.net.islands.len(), drive.net.slots.len()), (1, 2));
        assert!(drive.net.slots.iter().all(|slot| slot.island == 0));
        assert!((drive.wheels[0].params.radius - 0.625).abs() < 1e-6 && drive.wheels[0].params.decay == 0.99);
        assert!(drive.seats[0].params.takes_input() && drive.seats[0].params.hotkey_push == 1);
        // Its first tick works the drive out whatever it is asked: the
        // battery's "Charge" is out from the start, as the original's
        // parts tick in every tick (`read_drive_logic.md` 3.8).
        assert!(logic.drive_due(false));
        logic.tick();
        assert!(logic.drive().ticked() && logic.number(logic.drive().cells[0].output) == 1.0);
        // Nobody in it, nothing turning: from then on the drive is not
        // worked out.
        assert!(!logic.drive_due(false) && !logic.tick() && !logic.drive().ticked());
        // Somebody sits down - by a voxel of the seat - and holds W.
        let seat = logic.seat_at(0, [0, 5, 0]).unwrap();
        assert_eq!((seat, logic.seat_at(0, [4, 0, 0]), logic.seat_at(1, [0, 5, 0])), (0, None, None));
        logic.occupy(seat, true);
        let w = crate::drive::seat::InputBlock { buttons: [crate::drive::seat::button::UP, 0], ..Default::default() };
        let held = |logic: &mut Logic, block: &crate::drive::seat::InputBlock, ticks: usize| {
            for _ in 0..ticks {
                crate::drive::seat::feed(block, false, logic.seat_input(seat).unwrap());
                assert!(logic.tick());
            }
        };
        // The axis eases toward 1, goes over the link to the throttle a
        // tick later, and the motor turns its island and with it the wheel.
        held(&mut logic, &w, 200);
        let drive = logic.drive();
        let (motor, wheel) = (&drive.motors[0], &drive.wheels[0]);
        assert!((drive.seats[0].state.output[1] - 0.866).abs() < 0.005 && (motor.state.throttle - 0.865).abs() < 0.005, "{motor:?}");
        assert!(drive.net.islands[0].rps > 5.0 && motor.state.rotations_per_second == drive.net.islands[0].rps, "{:?}", drive.net.islands);
        assert!(wheel.state.rotation_speed > 5.0 && drive.pushes().is_empty(), "{wheel:?}");
        // In the vehicle's state: seat (446 bytes), motor (83), wheel
        // (62), and the island's speed in front.
        let places = [(4, 446), (450, 83), (533, 62)];
        let mut block = vec![0u8; 595];
        logic.write_state(&places, &mut block);
        logic.write_islands(&[0], &mut block);
        let number = |at: usize| f32::from_le_bytes(block[at..at + 4].try_into().unwrap());
        assert_eq!(number(0), drive.net.islands[0].rps);
        // The seat's second axis: output, eased value, what is asked;
        // somebody sits.
        assert_eq!((number(4 + 4 + 16 + 4), number(4 + 4 + 16 + 12), block[4 + 405]), (drive.seats[0].state.output[1], 1.0, 1));
        // The motor: what its throttle input holds - the seat's output,
        // which it takes next tick - its throttle, its slot's weight, speed.
        assert_eq!((number(450 + 8), number(450 + 73), number(450 + 21), number(450 + 77)), (drive.seats[0].state.output[1], motor.state.throttle, 2.0, motor.state.rotations_per_second));
        // The wheel: its slot's weight, and how fast it turns.
        assert_eq!((number(533 + 13), number(533 + 58)), (20.0, wheel.state.rotation_speed));
        // The brake: on while the hotkey is held, the wheel stands.
        let braking = crate::drive::seat::InputBlock { buttons: [1 << crate::drive::seat::button::HOTKEY_SHIFT, 0], ..Default::default() };
        held(&mut logic, &braking, 3);
        assert!(logic.drive().wheels[0].state.is_on && logic.drive().wheels[0].state.rotation_speed == 0.0);
        // Getting up lets go of everything; when all has run down, the
        // drive rests again and is no longer worked out.
        logic.occupy(seat, false);
        let mut ticks = 0;
        while logic.tick() {
            ticks += 1;
            assert!(ticks < 5000);
        }
        assert!(logic.drive().is_quiet() && !logic.drive_due(false) && ticks > 100, "{ticks}");
        assert!(logic.drive().net.islands[0].rps.abs() < 0.01);
        // The unverified directions can be turned round per vehicle.
        assert!(logic.drive_mut().flip("drive") && !logic.drive_mut().flip("up"));
        assert_eq!(logic.drive().wheels[0].params.rim, -crate::drive::wheel::RIM_DIRECTION);
    }

    #[test]
    fn a_push_button_lights_its_lamp_while_held_one_tick_per_link_later() {
        let plan = vehicle(
            &[("button_push", [0, 0, 0], ""), ("lamp", [5, 0, 0], ""), ("light", [7, 0, 0], ""), ("01_block", [1, 0, 0], "")],
            &[(ON_OFF, [0, 0, 0], [5, 0, 0]), (ON_OFF, [0, 0, 0], [7, 0, 0]), (ON_OFF, [9, 9, 9], [5, 0, 0]), (4, [0, 0, 0], [5, 0, 0])],
        );
        let mut logic = powered(Logic::of(&plan, &mut catalog()));
        assert_eq!((logic.parts().len(), logic.links(), logic.loose_links), (3, 2, 1));
        // Nothing happens by itself.
        assert!(!logic.tick());
        // In a state block - here the button's 69 bytes at 10, the lamp's
        // 58 after them, and nowhere for the light - nothing is on.
        let places = [(10, 69), (79, 58), (usize::MAX, 0)];
        let mut block = vec![0u8; 137];
        logic.write_state(&places, &mut block);
        assert!(block.iter().all(|b| *b == 0));
        // Pressed: the button is on after its tick, the value is over
        // the link after the same tick, and the lamp shows it on the next.
        assert_eq!(logic.press([0, 0, 0], [0.0; 3], true, false), Some(0));
        assert_eq!(logic.press([1, 0, 0], [0.0; 3], true, false), None);
        assert!(logic.tick());
        assert!(lamp_is_on(&logic, 0) && !lamp_is_on(&logic, 1) && !lamp_is_on(&logic, 2));
        assert!(logic.tick());
        assert!(lamp_is_on(&logic, 1) && lamp_is_on(&logic, 2));
        // The block says so: the button on, pressed by hand, its output
        // on; the lamp's input and what it shows on.
        logic.write_state(&places, &mut block);
        let set: Vec<usize> = (0..block.len()).filter(|i| block[*i] != 0).collect();
        assert_eq!(set, [10 + 4, 10 + 19, 10 + 60, 10 + 64, 79 + 24, 79 + 53]);
        // Held: nothing changes any more.
        assert!(!logic.tick());
        // Let go: off again, the same way.
        logic.press([0, 0, 0], [0.0; 3], false, false);
        assert!(logic.tick());
        assert!(!lamp_is_on(&logic, 0) && lamp_is_on(&logic, 1));
        assert!(logic.tick());
        assert!(!lamp_is_on(&logic, 1) && !lamp_is_on(&logic, 2));
        assert!(!logic.tick());
    }

    #[test]
    fn a_toggle_stays_and_a_node_sets_a_button_outright() {
        // A toggle whose output goes to a push button's outside input,
        // whose output goes to a lamp.
        let plan = vehicle(
            &[("button_toggle", [0, 0, 0], ""), ("button_push", [3, 0, 0], ""), ("lamp", [6, 0, 0], "")],
            &[(ON_OFF, [0, 0, 0], [3, 1, 0]), (ON_OFF, [3, 0, 0], [6, 0, 0])],
        );
        let mut logic = powered(Logic::of(&plan, &mut catalog()));
        assert_eq!((logic.links(), logic.loose_links), (2, 0));
        logic.press([0, 0, 0], [0.0; 3], true, false);
        logic.press([0, 0, 0], [0.0; 3], false, false);
        // Toggle on at tick 1, push button set by its node at tick 2,
        // lamp at tick 3; and it all stays.
        logic.tick();
        assert!(lamp_is_on(&logic, 0) && !lamp_is_on(&logic, 1));
        logic.tick();
        assert!(lamp_is_on(&logic, 1) && !lamp_is_on(&logic, 2));
        logic.tick();
        assert!(lamp_is_on(&logic, 2));
        assert!(!logic.tick());
        // Pressed again: all off.
        logic.press([0, 0, 0], [0.0; 3], true, false);
        for _ in 0..3 {
            assert!(logic.tick());
        }
        assert!(!lamp_is_on(&logic, 0) && !lamp_is_on(&logic, 1) && !lamp_is_on(&logic, 2));
    }

    #[test]
    fn a_key_goes_on_when_held_for_its_time() {
        let plan = vehicle(&[("button_key", [0, 0, 0], "hold_duration=\"0.5\"")], &[]);
        let mut logic = powered(Logic::of(&plan, &mut catalog()));
        logic.press([0, 0, 0], [0.0; 3], true, false);
        for _ in 0..29 {
            logic.tick();
        }
        assert!(!lamp_is_on(&logic, 0));
        logic.tick();
        logic.tick();
        assert!(lamp_is_on(&logic, 0));
        // Still held, it stays on; let go and pressed anew, it goes off.
        logic.tick();
        assert!(lamp_is_on(&logic, 0));
        logic.press([0, 0, 0], [0.0; 3], false, false);
        logic.tick();
        assert!(lamp_is_on(&logic, 0));
        logic.press([0, 0, 0], [0.0; 3], true, false);
        logic.tick();
        assert!(!lamp_is_on(&logic, 0));
    }

    #[test]
    fn a_lever_moves_its_value_and_a_dial_shows_it() {
        let plan = vehicle(
            &[("lever", [0, 0, 0], "sensitivity=\"2\"><max_lever_value value=\"1\"/><min_lever_value value=\"-1\"/"), ("dial", [4, 0, 0], "")],
            &[(NUMBER, [0, 0, 0], [4, 0, 0])],
        );
        assert_eq!(plan.buttons.len(), 1);
        assert_eq!((plan.buttons[0].sensitivity, plan.buttons[0].min_lever_value, plan.buttons[0].max_lever_value), (2.0, -1.0, 1.0));
        let mut logic = powered(Logic::of(&plan, &mut catalog()));
        assert_eq!(logic.links(), 1);
        let shown = |logic: &Logic| match logic.parts()[1].kind {
            Kind::Indicator { value_f32, .. } => value_f32,
            _ => unreachable!(),
        };
        // Up, at the far half of the lever: 2 * 2 / 60 a tick.
        logic.press([0, 0, 0], [0.2, 0.0, 0.0], true, false);
        for _ in 0..15 {
            logic.tick();
        }
        logic.tick();
        assert!((shown(&logic) - 1.0).abs() < 1e-5, "{}", shown(&logic));
        // Never past its end; down at the near half, to the other end.
        logic.press([0, 0, 0], [0.1, 0.0, 0.0], true, false);
        for _ in 0..40 {
            logic.tick();
        }
        assert_eq!(shown(&logic), -1.0);
        // Let go, it stays where it is.
        logic.press([0, 0, 0], [0.0; 3], false, true);
        logic.tick();
        assert!(!logic.tick());
        assert_eq!(shown(&logic), -1.0);
    }

    /// What a document that states nothing gives (`sub_14026DA90`): a key
    /// held 0 s, which goes on in the tick after the press, and a lever
    /// from 0 to 1 at 1/60 a tick.
    #[test]
    fn a_button_that_states_nothing_has_the_readers_defaults() {
        let plan = vehicle(&[("button_key", [0, 0, 0], "")], &[]);
        assert!(plan.buttons.is_empty());
        let mut logic = powered(Logic::of(&plan, &mut catalog()));
        logic.press([0, 0, 0], [0.0; 3], true, false);
        logic.tick();
        assert!(lamp_is_on(&logic, 0));

        let plan = vehicle(&[("lever", [0, 0, 0], ""), ("dial", [4, 0, 0], "")], &[(NUMBER, [0, 0, 0], [4, 0, 0])]);
        let mut logic = powered(Logic::of(&plan, &mut catalog()));
        let shown = |logic: &Logic| match logic.parts()[1].kind {
            Kind::Indicator { value_f32, .. } => value_f32,
            _ => unreachable!(),
        };
        logic.press([0, 0, 0], [0.2, 0.0, 0.0], true, false);
        for _ in 0..30 {
            logic.tick();
        }
        assert!((shown(&logic) - 29.0 / 60.0).abs() < 1e-5, "{}", shown(&logic));
        for _ in 0..60 {
            logic.tick();
        }
        assert_eq!(shown(&logic), 1.0);
    }

    /// The bind of a button (`sub_14026E380`): a lever's start is held
    /// within its range, which is put the right way round first.
    #[test]
    fn a_levers_start_is_held_within_its_range() {
        let mut s = ButtonSettings { min_lever_value: 2.0, max_lever_value: -1.0, starting_lever_value: 5.0, ..ButtonSettings::UNSTATED };
        assert_eq!(lever_start(&mut s), 2.0);
        assert_eq!((s.min_lever_value, s.max_lever_value, s.starting_lever_value), (-1.0, 2.0, 2.0));
        let mut s = ButtonSettings { starting_lever_value: -0.5, ..ButtonSettings::UNSTATED };
        assert_eq!(lever_start(&mut s), 0.0);
        let mut s = ButtonSettings { starting_lever_value: 0.25, ..ButtonSettings::UNSTATED };
        assert_eq!(lever_start(&mut s), 0.25);
        let mut s = ButtonSettings { starting_lever_value: f32::NAN, ..ButtonSettings::UNSTATED };
        assert!(lever_start(&mut s).is_nan());
    }

    /// `sub_1402A94D0`: a holder charges the item the block says it has,
    /// from electricity, and puts the charge back into the block.
    #[test]
    fn a_holder_charges_what_the_block_says_it_holds() {
        let mut catalog = catalog();
        catalog.insert(
            "inventory_equipment_flashlight",
            ComponentDefinition {
                class: crate::state::CLASS_HOLDER,
                voxels: vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }],
                inventory_default_item: 15,
                ..Default::default()
            },
        );
        let plan = vehicle(&[("inventory_equipment_flashlight", [0, 0, 0], "")], &[]);
        let mut logic = Logic::of(&plan, &mut catalog);
        assert!(matches!(logic.parts()[0].kind, Kind::Holder { .. }));
        let places = [(0, 4 + crate::item::ITEM_LEN + 28)];
        let mut block = vec![0u8; places[0].1];
        let flat = crate::item::Item { oxygen: 0.0, ..crate::item::Item::new(15, [1, 2, 3, 255]) };
        block[4..26].copy_from_slice(&flat.bytes());
        let held = |block: &[u8]| crate::item::Item::read(&block[4..]).unwrap();
        let tick = |logic: &mut Logic, block: &mut Vec<u8>| {
            logic.read_holders(&places, block);
            logic.tick();
            logic.write_holders(&places, block);
        };
        // Wired to nothing: no power.
        tick(&mut logic, &mut block);
        assert_eq!(held(&block), flat);
        // With infinite batteries: a 60th of a 1500th of its 100 a tick,
        // and nothing but the charge changes.
        logic.drive_mut().power.infinite = true;
        tick(&mut logic, &mut block);
        assert_eq!(held(&block), crate::item::Item { oxygen: 100.0f32 / 1500.0 * 0.016_666_668, ..flat });
        // Taken out (the block says so): nothing to charge.
        block[4..26].copy_from_slice(&crate::item::Item::EMPTY.bytes());
        tick(&mut logic, &mut block);
        assert_eq!(held(&block), crate::item::Item::EMPTY);
    }

    /// While everybody sleeps a holder charges 400 times faster: the clock's
    /// rate multiplies its charge (v1.15.33 `sub_1402FDDB0`, `(float)*a11`).
    #[test]
    fn a_holder_charges_at_the_rate_of_the_worlds_clock() {
        use crate::drive::{wheel, Surroundings};
        use crate::logic::sensor::Sensing;

        struct Night(u32);
        impl Sensing for Night {
            fn clock_rate(&self) -> u32 {
                self.0
            }
        }
        impl Surroundings for Night {
            fn ray(&self, _from: [f64; 3], _direction: crate::drive::V3, _length: f32) -> Option<wheel::Contact> {
                None
            }
            fn water(&self, _x: f64, _z: f64) -> f64 {
                f64::NEG_INFINITY
            }
            fn sensing(&self) -> &dyn Sensing {
                self
            }
        }

        let mut catalog = catalog();
        catalog.insert(
            "inventory_equipment_flashlight",
            ComponentDefinition {
                class: crate::state::CLASS_HOLDER,
                voxels: vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }],
                inventory_default_item: 15,
                ..Default::default()
            },
        );
        let plan = vehicle(&[("inventory_equipment_flashlight", [0, 0, 0], "")], &[]);
        let mut logic = Logic::of(&plan, &mut catalog);
        logic.drive_mut().power.infinite = true;
        let places = [(0, 4 + crate::item::ITEM_LEN + 28)];
        let frame = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        for rate in [1u32, 400] {
            let mut block = vec![0u8; places[0].1];
            block[4..26].copy_from_slice(&crate::item::Item { oxygen: 0.0, ..crate::item::Item::new(15, [255; 4]) }.bytes());
            logic.read_holders(&places, &block);
            logic.tick_in(Some((&frame, &Night(rate))), false);
            logic.write_holders(&places, &mut block);
            let charge = crate::item::Item::read(&block[4..]).unwrap().oxygen;
            assert_eq!(charge, 100.0f32 / 1500.0 * rate as f32 * 0.016_666_668);
        }
    }

    /// A rail junction (class 16 type 46) finds the world's junction
    /// within 30 m of where it is at its first tick in the world and sets
    /// its switch to its own state; each rising "Toggle Signal" turns both
    /// over (`sub_1402D7680` case 0x2E).
    #[test]
    fn a_rail_junction_sets_the_worlds_switch_it_finds_and_toggles_it() {
        use crate::drive::{wheel, Surroundings};
        use crate::logic::sensor::Sensing;
        use std::cell::RefCell;

        struct Junctions(RefCell<Vec<([f64; 3], f32)>>);
        impl Sensing for Junctions {
            fn rail_junction(&self, at: [f64; 3], radius: f32) -> Option<u32> {
                self.0.borrow_mut().push((at, radius));
                Some(7)
            }
        }
        impl Surroundings for Junctions {
            fn ray(&self, _from: [f64; 3], _direction: crate::drive::V3, _length: f32) -> Option<wheel::Contact> {
                None
            }
            fn water(&self, _x: f64, _z: f64) -> f64 {
                f64::NEG_INFINITY
            }
            fn sensing(&self) -> &dyn Sensing {
                self
            }
        }

        let mut catalog = catalog();
        let node = |is_output, position| LogicNode { is_output, kind: ON_OFF, position };
        catalog.insert(
            "gate_train_junction",
            ComponentDefinition {
                class: CLASS_GATE,
                flags: 536_872_960,
                logic_gate_type: 46,
                voxels: vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }],
                nodes: vec![node(false, [0, 0, 0]), node(true, [0, 0, 0])],
                ..Default::default()
            },
        );
        let plan = vehicle(&[("button_push", [0, 0, 0], ""), ("gate_train_junction", [4, 0, 0], "")], &[(ON_OFF, [0, 0, 0], [4, 0, 0])]);
        let mut logic = powered(Logic::of(&plan, &mut catalog));
        let world = Junctions(RefCell::new(Vec::new()));
        let frame = BodyFrame::new([100.0, 5.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        let tick = |logic: &mut Logic| {
            logic.tick_in(Some((&frame, &world)), false);
            logic.take_rail_switches()
        };
        assert_eq!(tick(&mut logic), [(7, false)]);
        assert_eq!(*world.0.borrow(), [([101.0, 5.0, 0.0], 30.0)]);
        // Looked for once only.
        assert!(tick(&mut logic).is_empty());
        // A press reaches the gate a tick later, through the link.
        logic.press([0, 0, 0], [0.0; 3], true, false);
        let mut seen = Vec::new();
        for _ in 0..3 {
            seen.extend(tick(&mut logic));
        }
        assert_eq!(seen, [(7, true)]);
        logic.press([0, 0, 0], [0.0; 3], false, false);
        for _ in 0..3 {
            assert!(tick(&mut logic).is_empty());
        }
        logic.press([0, 0, 0], [0.0; 3], true, false);
        let mut seen = Vec::new();
        for _ in 0..3 {
            seen.extend(tick(&mut logic));
        }
        assert_eq!(seen, [(7, false)]);
        assert_eq!(world.0.borrow().len(), 1);
    }

    /// `sub_140458460` runs each component's `vt+856` callback in body
    /// component order. An indicator's `sub_1402F8BA0` draw therefore gets
    /// its share before a later light when the shared battery runs dry.
    #[test]
    fn an_indicator_draws_in_component_order_before_a_later_light() {
        use crate::drive::{wheel, Surroundings};
        use crate::logic::sensor::{LaserSpot, Sensing};
        use std::cell::RefCell;

        struct Spots(RefCell<Vec<LaserSpot>>);
        impl Sensing for Spots {
            fn put_laser_spot(&self, spot: LaserSpot) {
                self.0.borrow_mut().push(spot);
            }
        }
        impl Surroundings for Spots {
            fn ray(
                &self,
                _from: [f64; 3],
                _direction: crate::drive::V3,
                _length: f32,
            ) -> Option<wheel::Contact> {
                None
            }
            fn water(&self, _x: f64, _z: f64) -> f64 {
                f64::NEG_INFINITY
            }
            fn sensing(&self) -> &dyn Sensing {
                self
            }
        }

        let cell = Voxel { position: [0, 0, 0], flags: 1, shape: 0 };
        let node = |is_output, kind, position| LogicNode { is_output, kind, position };
        let mut catalog = catalog();
        catalog.insert(
            "ordered_beacon",
            ComponentDefinition {
                class: CLASS_INDICATOR,
                voxels: vec![cell],
                nodes: vec![
                    node(false, NUMBER, [0, 1, 0]),
                    node(false, NUMBER, [0, 2, 0]),
                    node(false, ON_OFF, [0, 3, 0]),
                    node(true, 4, [0, 0, 0]),
                ],
                indicator_type: signal::INDICATOR_BEACON,
                ..Default::default()
            },
        );
        catalog.insert(
            "ordered_light",
            ComponentDefinition {
                class: CLASS_LIGHT,
                voxels: vec![cell],
                nodes: vec![node(false, ON_OFF, [0, 0, 0]), node(true, 4, [0, 0, 0])],
                ..Default::default()
            },
        );
        catalog.insert(
            "ordered_battery",
            ComponentDefinition::parse(concat!(
                r#"<definition type="31" mass="10" electric_type="2" electric_charge_capacity="0.00005">"#,
                r#"<logic_nodes><logic_node orientation="0" mode="1" type="4"><position/></logic_node></logic_nodes>"#,
                r#"<voxels><voxel flags="1"><position/></voxel></voxels></definition>"#,
            ))
            .unwrap(),
        );
        let plan = vehicle(
            &[
                ("ordered_beacon", [0, 0, 0], ""),
                ("ordered_light", [4, 0, 0], ""),
                ("ordered_battery", [8, 0, 0], ""),
            ],
            &[(4, [0, 0, 0], [8, 0, 0]), (4, [4, 0, 0], [8, 0, 0])],
        );
        let mut logic = Logic::of(&plan, &mut catalog);
        assert_eq!(logic.drive().power.slots.len(), 3);
        assert!(logic
            .drive()
            .power
            .slots
            .iter()
            .all(|slot| slot.net == logic.drive().power.slots[2].net));
        // The test battery lends 0.00005, half of a 0.0001 lamp request:
        // the first consumer gets a partial share and the next gets none.
        logic.drive_mut().power.slots[2].p_charge = 1.0;
        let Kind::Indicator { on_off, .. } = logic.parts()[0].kind else { unreachable!() };
        let Kind::Light { input, .. } = logic.parts()[1].kind else { unreachable!() };
        logic.values_mut().0[on_off as usize] = true;
        logic.values_mut().0[input as usize] = true;
        let frame = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        let world = Spots(RefCell::new(Vec::new()));
        logic.tick_in(Some((&frame, &world)), false);
        assert_eq!(world.0.borrow().len(), 1, "earlier indicator must receive the remaining charge");
    }

    /// `sub_1402F8BA0`, type 11: on, the intensity climbs 0.0035 a tick to
    /// 1; off, it falls back to 0; it is in the state at 41.
    #[test]
    fn a_siren_winds_up_and_down() {
        let mut catalog = catalog();
        catalog.insert(
            "siren",
            ComponentDefinition {
                class: CLASS_INDICATOR,
                voxels: vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }],
                nodes: vec![LogicNode { is_output: false, kind: ON_OFF, position: [0, 0, 0] }],
                indicator_type: INDICATOR_SIREN,
                ..Default::default()
            },
        );
        let plan = vehicle(&[("siren", [0, 0, 0], "")], &[]);
        let mut logic = Logic::of(&plan, &mut catalog);
        let Kind::Indicator { on_off, .. } = logic.parts()[0].kind else { unreachable!() };
        let intensity = |logic: &Logic| match logic.parts()[0].kind {
            Kind::Indicator { siren: Some(i), .. } => i,
            _ => unreachable!(),
        };
        logic.values_mut().0[on_off as usize] = true;
        for _ in 0..100 {
            logic.tick();
        }
        assert!((intensity(&logic) - 0.35).abs() < 1e-4, "{}", intensity(&logic));
        for _ in 0..300 {
            logic.tick();
        }
        assert_eq!(intensity(&logic), 1.0);
        let mut block = vec![0u8; 58];
        logic.write_state(&[(0, 58)], &mut block);
        assert_eq!(&block[41..45], &1.0f32.to_le_bytes());
        logic.values_mut().0[on_off as usize] = false;
        logic.tick();
        assert!((intensity(&logic) - 0.9965).abs() < 1e-6);
        for _ in 0..300 {
            logic.tick();
        }
        assert_eq!(intensity(&logic), 0.0);
    }

    #[test]
    fn scripts_on_one_vehicle_each_receive_the_original_time_limit() {
        let script_chip = || {
            chip(
                "",
                1,
                &[node(1, 0, ON_OFF, 0)],
                &[inner(56, 10, "script=\"function onTick() output.setBool(1, true) while true do end end\"", &[])],
                &[inner(1, 1, "", &[("in1", 10)])],
            )
        };
        let chips = [script_chip(), script_chip(), script_chip(), script_chip()];
        let components = [
            ("microprocessor", [0, 0, 0], chips[0].as_str()),
            ("microprocessor", [2, 0, 0], chips[1].as_str()),
            ("microprocessor", [4, 0, 0], chips[2].as_str()),
            ("microprocessor", [6, 0, 0], chips[3].as_str()),
        ];
        let plan = vehicle(&components, &[]);
        let mut logic = Logic::of(&plan, &mut catalog());
        assert_eq!(logic.chips().len(), 4);
        logic.tick();
        let stopped: Vec<_> = logic.chips().iter().flat_map(|chip| chip.scripts().iter().map(|script| script.stopped())).collect();
        assert_eq!(stopped, [2, 2, 2, 2]);
        assert!(logic.chips().iter().flat_map(|chip| chip.scripts()).all(|script| {
            script.error().is_some_and(|error| error.starts_with("max execution time exceeded (1000ms). stopped at line"))
        }));
    }

    /// Side by side a vehicle's microprocessors do and draw what they do one
    /// after the other, with the guard's purse and without.
    #[test]
    fn microprocessors_run_side_by_side_as_one_after_the_other() {
        // (Elsewhere the C library has one generator for the whole process,
        // and other tests draw from it.)
        let draw = if cfg!(windows) { "math.random(1, 1000)" } else { "n" };
        let run = |side: bool, guarded: bool| {
            let script = |k: usize| {
                let count = 300 * (5 - k) + 1;
                let text = format!("n = 0 function onTick() for i = 1, {count} do n = (n * 31 + i) % 1009 end output.setNumber(1, n) output.setNumber(2, {draw}) end");
                chip("", 1, &[node(1, 0, ON_OFF, 0)], &[inner(56, 10, &format!("script=\"{text}\""), &[])], &[inner(1, 1, "", &[("in1", 10)])])
            };
            let chips: Vec<String> = (0..5).map(script).collect();
            let components: Vec<_> = chips.iter().enumerate().map(|(k, c)| ("microprocessor", [2 * k as i32, 0, 0], c.as_str())).collect();
            let logic = std::sync::Mutex::new((Logic::of(&vehicle(&components, &[]), &mut catalog()), crate::chip::Purse::default()));
            let states = std::sync::Mutex::new(Vec::new());
            for _ in 0..40 {
                let tick = |_: usize| {
                    let mut own = logic.lock().unwrap();
                    let (logic, purse) = &mut *own;
                    let Logic { chips, bools, numbers, composites, .. } = logic;
                    // A full purse each tick: a busy machine puts none off.
                    *purse = crate::chip::Purse::default();
                    let purse = guarded.then_some(purse);
                    if side {
                        assert!(crate::workers::crewed());
                        run_chips::<true>(chips, bools, numbers, composites, purse);
                    } else if let Some(purse) = purse {
                        chips.iter_mut().for_each(|chip| {
                            chip.run::<true>(bools, numbers, composites, Some(&mut *purse));
                        });
                    } else {
                        chips.iter_mut().for_each(|chip| {
                            chip.run::<true>(bools, numbers, composites, None);
                        });
                    }
                    for chip in chips.iter() {
                        let mut state = vec![0; chip.state_len()];
                        chip.write_state(&mut state, bools, numbers, composites);
                        assert!(chip.scripts().iter().all(|script| script.error().is_none()));
                        states.lock().unwrap().push(state);
                    }
                };
                if side {
                    // As a batch of vehicles does: whichever thread it is
                    // on, it draws from this one's generator.
                    let turns = sw_script::turn::Turns::new(1);
                    crate::workers::crew(3, 1, &|_| turns.run_as(0, || tick(0)), &|| {});
                } else {
                    tick(0);
                }
            }
            states.into_inner().unwrap()
        };
        // Each on a thread of its own: its generator starts anew.
        let fresh = |side, guarded| std::thread::scope(|scope| scope.spawn(move || run(side, guarded)).join().unwrap());
        let wanted = fresh(false, false);
        assert!(wanted[..5] != wanted[5..10]);
        for (side, guarded) in [(true, false), (true, true), (false, true)] {
            assert_eq!(fresh(side, guarded), wanted, "side by side: {side}, guarded: {guarded}");
        }
    }

    #[test]
    fn a_microprocessor_between_a_button_and_a_lamp_costs_no_tick_of_its_own() {
        // A toggle, a microprocessor that turns on/off over, a lamp.
        let not = chip(
            "",
            2,
            &[node(1, 1, ON_OFF, 0), node(2, 0, ON_OFF, 1)],
            &[inner(0, 10, "", &[("in1", 1)])],
            &[inner(0, 1, "", &[]), inner(1, 2, "", &[("in1", 10)])],
        );
        let plan = vehicle(
            &[("button_toggle", [0, 0, 0], ""), ("microprocessor", [3, 0, 0], &not), ("lamp", [9, 0, 0], "")],
            &[(ON_OFF, [0, 0, 0], [3, 0, 0]), (ON_OFF, [4, 0, 0], [9, 0, 0])],
        );
        let mut logic = powered(Logic::of(&plan, &mut catalog()));
        assert_eq!((logic.parts().len(), logic.chips().len(), logic.links(), logic.loose_links), (3, 1, 2, 0));
        assert_eq!(logic.parts()[1].kind, Kind::Chip { chip: 0 });
        // The button is off, so what the microprocessor gives is on: it
        // is over the link after the first tick and shown in the second.
        assert!(logic.tick() && !lamp_is_on(&logic, 2));
        assert!(logic.tick() && lamp_is_on(&logic, 2));
        assert!(!logic.tick());
        // Pressed: the button is on in its tick, the microprocessor has
        // it over the link and turns it over in the next, and the lamp
        // shows it in the one after - a tick for each link, none for the
        // part inside.
        logic.press([0, 0, 0], [0.0; 3], true, false);
        assert_eq!(logic.press([3, 0, 0], [0.0; 3], true, false), None);
        logic.tick();
        assert!(lamp_is_on(&logic, 0) && lamp_is_on(&logic, 2));
        logic.tick();
        assert!(lamp_is_on(&logic, 2));
        logic.tick();
        assert!(!lamp_is_on(&logic, 2));
        assert!(!logic.tick());
    }

    #[test]
    fn a_microprocessors_nodes_are_where_it_is_turned_and_mirrored_to() {
        // Turned as the game's tractor has its own: x along the body's
        // z. The node one along is one voxel further in z.
        let loose = |more: &str, to: [i32; 3]| {
            let inside = chip(more, 2, &[node(1, 1, ON_OFF, 1)], &[], &[inner(0, 1, "", &[])]);
            let text = document(&[("button_push", [5, 5, 5], ""), ("microprocessor", [0, 2, 3], &inside)], &[(ON_OFF, [5, 5, 5], to)]);
            let plan = Blueprint::parse(&text.replace("<o r=\"1,0,0,0,1,0,0,0,1\" ><micro", "<o r=\"0,0,1,0,1,0,-1,0,0\"><micro")).unwrap();
            assert_eq!(plan.bodies[0].components[1].rotation, [0, 0, 1, 0, 1, 0, -1, 0, 0]);
            powered(Logic::of(&plan, &mut catalog())).loose_links
        };
        assert_eq!((loose("", [0, 2, 4]), loose("", [0, 2, 2]), loose("", [1, 2, 3])), (0, 1, 1));
        // Mirrored along its x, the node is on the other side.
        assert_eq!((loose("transform_index=\"1\"", [0, 2, 4]), loose("transform_index=\"1\"", [0, 2, 2])), (1, 0));
        // Mirrored along z only, a node at z 0 stays.
        assert_eq!(loose("transform_index=\"4\"", [0, 2, 4]), 0);
    }

    #[test]
    fn a_button_through_two_microprocessors_and_a_script_to_a_lamp_and_a_dial() {
        use crate::state::{Kind as Field, Layout};
        // The first makes a composite of the button and of a number of
        // its own, 21. The second runs a script on it that turns the
        // switch over and doubles the number, and takes both out of what
        // the script gives.
        let source = chip(
            "",
            2,
            &[node(1, 1, ON_OFF, 0), node(2, 0, COMPOSITE, 1)],
            &[
                "<c type=\"15\"><object id=\"10\"><n text=\"21\" value=\"21\"/></object></c>".to_owned(),
                inner(32, 11, "", &[("in2", 10)]),
                inner(41, 12, "count=\"1\"", &[("inc", 11), ("in1", 1)]),
            ],
            &[inner(0, 1, "", &[]), inner(5, 2, "", &[("in1", 12)])],
        );
        let script = "function onTick()&#10; output.setBool(1, not input.getBool(1))&#10; output.setNumber(1, input.getNumber(1) * 2)&#10;end";
        let doubler = chip(
            "",
            3,
            &[node(1, 1, COMPOSITE, 0), node(2, 0, ON_OFF, 1), node(3, 0, NUMBER, 2)],
            &[inner(56, 10, &format!("script=\"{script}\""), &[("in1", 1)]), inner(29, 11, "", &[("in1", 10)]), inner(31, 12, "", &[("in1", 10)])],
            &[inner(4, 1, "", &[]), inner(1, 2, "", &[("in1", 11)]), inner(3, 3, "", &[("in1", 12)])],
        );
        let text = document(
            &[
                ("button_toggle", [0, 0, 0], ""),
                ("microprocessor", [3, 0, 0], &source),
                ("microprocessor", [3, 0, 4], &doubler),
                ("lamp", [9, 0, 0], ""),
                ("dial", [9, 0, 3], ""),
            ],
            &[(ON_OFF, [0, 0, 0], [3, 0, 0]), (COMPOSITE, [4, 0, 0], [3, 0, 4]), (ON_OFF, [4, 0, 4], [9, 0, 0]), (NUMBER, [5, 0, 4], [9, 0, 3])],
        );
        let plan = Blueprint::parse(&text).unwrap();
        let mut logic = powered(Logic::of(&plan, &mut catalog()));
        assert_eq!((logic.parts().len(), logic.chips().len(), logic.links(), logic.loose_links), (5, 2, 4, 0));
        assert_eq!(logic.chips()[1].scripts()[0].error(), None);
        let dial = |logic: &Logic| match logic.parts()[4].kind {
            Kind::Indicator { value_f32, .. } => value_f32,
            _ => unreachable!(),
        };
        // Left alone it settles: the lamp on, for the button is off, and
        // the dial at twice 21.
        let mut ticks = 0;
        while logic.tick() {
            ticks += 1;
            assert!(ticks < 12);
        }
        assert!(lamp_is_on(&logic, 3));
        assert_eq!(dial(&logic), 42.0);
        // Pressed: a tick for each of the three links and one for the
        // second part the value passes inside the second microprocessor.
        logic.press([0, 0, 0], [0.0; 3], true, false);
        let seen: Vec<bool> = (0..6).map(|_| logic.tick() && lamp_is_on(&logic, 3)).collect();
        assert_eq!(seen, [true, true, true, true, false, false]);
        assert!(lamp_is_on(&logic, 0) && !lamp_is_on(&logic, 3));
        assert_eq!(dial(&logic), 42.0);

        // In the vehicle's state all of it is where the layout of the
        // state says it is.
        let layout = Layout::of(&text, &plan, &mut catalog()).unwrap();
        let places: Vec<(usize, usize)> = logic
            .parts()
            .iter()
            .map(|p| layout.part(p.body, p.component).map_or((usize::MAX, 0), |i| (layout.components[i].at, layout.components[i].len)))
            .collect();
        assert_eq!((places[1].1, places[2].1), (logic.chips()[0].state_len(), logic.chips()[1].state_len()));
        let mut block = layout.block.clone();
        logic.write_state(&places, &mut block);
        let number = |at: usize| f32::from_le_bytes(block[at..at + 4].try_into().unwrap());
        // The first: its on/off slot, and the composite it gives - the
        // switch on, 21 in the first number.
        let (ib, kind) = layout.field(1, "ib").unwrap();
        assert_eq!((kind, block[ib + 4]), (Field::SlotBool, 1));
        let (oc, kind) = layout.field(1, "oc").unwrap();
        assert_eq!((kind, block[oc + 4], number(oc + 8)), (Field::SlotComposite, 1, 21.0));
        // The second: the same composite coming in, the lamp's switch
        // and the dial's number going out, and inside it the script's
        // output - the switch off, 42 - and what the reader of numbers
        // gives, which is the third "out1" of its parts.
        let (ic, _) = layout.field(2, "ic").unwrap();
        assert_eq!(block[ic..ic + 136], block[oc..oc + 136]);
        let (ob, _) = layout.field(2, "ob").unwrap();
        let (of, kind) = layout.field(2, "of").unwrap();
        assert_eq!((block[ob + 4], kind, number(of + 4)), (0, Field::SlotFloat, 42.0));
        let (script_out, kind) = layout.field_nth(2, "out1", 0).unwrap();
        assert_eq!((kind, block[script_out], number(script_out + 4)), (Field::Composite, 0, 42.0));
        assert_eq!(layout.field_nth(2, "out1", 2).map(|(at, kind)| (number(at), kind)), Some((42.0, Field::F32)));
        // The lamp and the dial say the same.
        assert_eq!((block[layout.field(3, "value_bool").unwrap().0], number(layout.field(4, "value_f32").unwrap().0)), (0, 42.0));
        // The five parts are the whole block.
        assert_eq!(places.iter().map(|place| place.1).sum::<usize>(), block.len());
    }

    /// Definitions of gates as the game's files have them, cut down: one
    /// voxel, and the nodes in the files' order and places.
    fn gates(catalog: &mut Catalog) {
        let cell = |position| Voxel { position, flags: 1, shape: 0 };
        let node = |is_output, kind, position| LogicNode { is_output, kind, position };
        let mut gate = |name: &str, logic_gate_type: u32, nodes: Vec<LogicNode>| {
            catalog.insert(name, ComponentDefinition { class: CLASS_GATE, voxels: vec![cell([0, 0, 0])], nodes, logic_gate_type, ..Default::default() });
        };
        gate("gate_bool_and", 0, vec![node(false, ON_OFF, [1, 0, 1]), node(false, ON_OFF, [0, 0, 1]), node(true, ON_OFF, [0, 0, 0])]);
        gate("gate_bool_not", 3, vec![node(false, ON_OFF, [0, 0, 1]), node(true, ON_OFF, [0, 0, 0])]);
        gate("gate_float_invert", 8, vec![node(false, NUMBER, [0, 0, 1]), node(true, NUMBER, [0, 0, 0])]);
        gate("gate_float_threshold", 13, vec![node(false, NUMBER, [0, 0, 1]), node(true, ON_OFF, [0, 0, 0])]);
        gate("gate_bool_capacitor", 36, vec![node(false, ON_OFF, [0, 0, 1]), node(true, ON_OFF, [0, 0, 0])]);
        gate("gate_function_small", 45, vec![node(true, NUMBER, [0, 0, 0]), node(false, NUMBER, [0, 0, 1])]);
        // The output comes before the second input in the file, and the
        // second output has a node of its own.
        gate("gate_float_add", 6, vec![node(false, NUMBER, [1, 0, 1]), node(true, NUMBER, [0, 0, 0]), node(false, NUMBER, [0, 0, 1])]);
        gate(
            "gate_sr_latch",
            34,
            vec![node(false, ON_OFF, [1, 0, 1]), node(false, ON_OFF, [0, 0, 1]), node(true, ON_OFF, [1, 0, 0]), node(true, ON_OFF, [0, 0, 0])],
        );
        gate("radar_detector", 56, vec![node(true, ON_OFF, [0, 0, 0])]);
    }

    fn gate_of(logic: &Logic, part: usize) -> &Gate {
        match logic.parts()[part].kind {
            Kind::Gate { gate } => &logic.gates()[gate as usize],
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn gates_stand_between_buttons_and_lamps() {
        let mut catalog = catalog();
        gates(&mut catalog);
        // A toggle to a NOT to a lamp; the toggle and the NOT to an AND to
        // a second lamp, which so never lights for longer than the tick
        // the NOT is behind; and a detector of radars, which looks at the
        // world and does nothing without one, to a third.
        let plan = vehicle(
            &[
                ("button_toggle", [0, 0, 0], ""),
                ("gate_bool_not", [3, 0, 0], ""),
                ("lamp", [6, 0, 0], ""),
                ("gate_bool_and", [3, 0, 4], ""),
                ("lamp", [6, 0, 4], ""),
                ("radar_detector", [3, 0, 8], ""),
                ("lamp", [6, 0, 8], ""),
            ],
            &[
                (ON_OFF, [0, 0, 0], [3, 0, 1]),
                (ON_OFF, [3, 0, 0], [6, 0, 0]),
                (ON_OFF, [0, 0, 0], [4, 0, 5]),
                (ON_OFF, [3, 0, 0], [3, 0, 5]),
                (ON_OFF, [3, 0, 4], [6, 0, 4]),
                (ON_OFF, [3, 0, 8], [6, 0, 8]),
                // The wrong way round, and what a gate has no node for.
                (ON_OFF, [3, 0, 1], [6, 0, 0]),
                (NUMBER, [3, 0, 0], [6, 0, 0]),
            ],
        );
        let mut logic = powered(Logic::of(&plan, &mut catalog));
        assert_eq!((logic.parts().len(), logic.gates().len(), logic.links(), logic.loose_links), (7, 3, 6, 2));
        assert_eq!(logic.gates().iter().map(|g| (g.gate_type, g.simulated)).collect::<Vec<_>>(), [(3, true), (0, true), (56, true)]);
        assert!(logic.senses(), "the detector wants a world");
        // A NOT is on before anything has happened: over the link after
        // the first tick, shown in the second.
        assert!(logic.tick() && !lamp_is_on(&logic, 2));
        assert!(logic.tick() && lamp_is_on(&logic, 2));
        assert!(!logic.tick() && !lamp_is_on(&logic, 4));
        // The toggle goes on: the AND has it and the NOT's old answer for
        // one tick, the lamp shows that a tick later, for one tick.
        logic.press([0, 0, 0], [0.0; 3], true, false);
        let seen: Vec<(bool, bool)> = (0..5).map(|_| (logic.tick(), lamp_is_on(&logic, 4))).collect();
        assert_eq!(seen, [(true, false), (true, false), (true, true), (true, false), (false, false)]);
        assert!(!lamp_is_on(&logic, 2) && !lamp_is_on(&logic, 6));
        assert!(gate_of(&logic, 3).input_bool_1_val && !gate_of(&logic, 3).input_bool_2_val);
    }

    #[test]
    fn gates_carry_numbers_and_their_state_is_where_the_layout_has_it() {
        use crate::state::{Kind as Field, Layout};
        let mut catalog = catalog();
        gates(&mut catalog);
        // A lever to an inverter to a dial, and to a function that takes
        // half of it and adds one; that and the lever to an adder, whose
        // second input is the node that comes after its output in its
        // file. A toggle to a capacitor that lets go after a tenth of a
        // second, to a lamp. A threshold on the lever sets a latch.
        let text = document(
            &[
                ("lever", [0, 0, 0], "sensitivity=\"2\"><max_lever_value value=\"1\"/><min_lever_value value=\"-1\"/"),
                ("gate_float_invert", [3, 0, 0], "timer_scalar_1=\"0.183\" timer_scalar_2=\"0.183\""),
                ("dial", [6, 0, 0], ""),
                ("gate_function_small", [3, 0, 4], "property_text=\"x*0.5+1\"><exp text=\"2\" value=\"2\"/"),
                ("gate_float_add", [3, 0, 8], ""),
                ("button_toggle", [0, 0, 12], ""),
                ("gate_bool_capacitor", [3, 0, 12], "timer_scalar_2=\"0.1\""),
                ("lamp", [6, 0, 12], ""),
                ("gate_float_threshold", [3, 0, 16], "><min_threshold text=\"0.25\" value=\"0.25\"/><max_threshold text=\"2\" value=\"2\"/"),
                ("gate_sr_latch", [3, 0, 20], ""),
            ],
            &[
                (NUMBER, [0, 0, 0], [3, 0, 1]),
                (NUMBER, [3, 0, 0], [6, 0, 0]),
                (NUMBER, [0, 0, 0], [3, 0, 5]),
                (NUMBER, [3, 0, 4], [4, 0, 9]),
                (NUMBER, [0, 0, 0], [3, 0, 9]),
                (ON_OFF, [0, 0, 12], [3, 0, 13]),
                (ON_OFF, [3, 0, 12], [6, 0, 12]),
                (NUMBER, [0, 0, 0], [3, 0, 17]),
                (ON_OFF, [3, 0, 16], [4, 0, 21]),
            ],
        );
        let plan = Blueprint::parse(&text).unwrap();
        // What each states, and what one that states nothing is taken to.
        assert_eq!(plan.gates.len(), 5);
        let stated = plan.gate(0, 3).unwrap();
        assert_eq!((stated.property_text.as_str(), stated.exp, stated.timer_scalar_1, stated.sensitivity, stated.min_threshold), ("x*0.5+1", Some(2.0), 0.0, 0.2, None));
        assert_eq!((plan.gate(0, 1).unwrap().timer_scalar_1, plan.gate(0, 6).unwrap().timer_scalar_2, plan.gate(0, 8).unwrap().max_threshold), (0.183, 0.1, Some(2.0)));
        assert!(plan.gate(0, 4).is_none() && plan.gate(0, 2).is_none() && plan.gate(1, 3).is_none());
        let mut logic = powered(Logic::of(&plan, &mut catalog));
        assert_eq!((logic.parts().len(), logic.gates().len(), logic.links(), logic.loose_links), (10, 6, 9, 0));
        let dial = |logic: &Logic| match logic.parts()[2].kind {
            Kind::Indicator { value_f32, .. } => value_f32,
            _ => unreachable!(),
        };
        let out = |logic: &Logic, part: usize| logic.number(gate_of(logic, part).numbers + 3);
        // Left alone: the function has worked out what nothing gives.
        let mut ticks = 0;
        while logic.tick() {
            ticks += 1;
            assert!(ticks < 12);
        }
        assert_eq!((dial(&logic), out(&logic, 3), out(&logic, 4)), (0.0, 1.0, 1.0));
        // The lever up for eight ticks, a fifteenth each, and the toggle
        // on; then what comes of it once all of it has passed.
        logic.press([0, 0, 0], [0.2, 0.0, 0.0], true, false);
        for _ in 0..8 {
            logic.tick();
        }
        logic.press([0, 0, 0], [0.0; 3], false, true);
        logic.press([0, 0, 12], [0.0; 3], true, false);
        for _ in 0..6 {
            logic.tick();
        }
        assert!(!logic.tick());
        let lever = out(&logic, 1).abs();
        assert!((lever - 8.0 / 15.0).abs() < 1e-5, "{lever}");
        assert_eq!((dial(&logic), out(&logic, 1), out(&logic, 3), out(&logic, 4)), (-lever, -lever, lever * 0.5 + 1.0, lever + (lever * 0.5 + 1.0)));
        // The threshold is on, the latch set; the capacitor is on with the
        // toggle and the lamp shows it.
        assert!(logic.on_off(gate_of(&logic, 8).bools + 2) && logic.on_off(gate_of(&logic, 9).bools + 2) && !logic.on_off(gate_of(&logic, 9).bools + 3));
        assert!(gate_of(&logic, 6).output_bool_val && lamp_is_on(&logic, 7));

        // In the vehicle's state.
        let layout = Layout::of(&text, &plan, &mut catalog).unwrap();
        let index = |part: usize| layout.part(logic.parts()[part].body, logic.parts()[part].component).unwrap();
        let places: Vec<(usize, usize)> = (0..logic.parts().len()).map(|p| (layout.components[index(p)].at, layout.components[index(p)].len)).collect();
        assert_eq!([places[1].1, places[3].1, places[6].1, places[9].1], [167; 4]);
        let mut block = layout.block.clone();
        logic.write_state(&places, &mut block);
        let number = |at: usize| f32::from_le_bytes(block[at..at + 4].try_into().unwrap());
        let field = |part: usize, name: &str| layout.field(index(part), name).unwrap_or_else(|| panic!("no {name}"));
        // The inverter: what comes in, what goes out, what it last saw.
        assert_eq!(field(1, "input_float_1"), (places[1].0 + 14, Field::SlotFloat));
        assert_eq!((number(field(1, "input_float_1").0 + 4), number(field(1, "output_float_1").0 + 4), number(field(1, "input_float_1_val").0)), (lever, -lever, lever));
        assert_eq!((field(1, "input_float_1_val"), field(1, "timer_2").0), ((places[1].0 + 130, Field::F32), places[1].0 + 159));
        // The adder's second input is the lever's, its first the function's.
        assert_eq!((number(field(4, "input_float_1").0 + 4), number(field(4, "input_float_2").0 + 4), number(field(4, "input_float_2_val").0)), (lever * 0.5 + 1.0, lever, lever));
        // The function: what it worked out.
        assert_eq!(number(field(3, "output_float_val").0), lever * 0.5 + 1.0);
        // The capacitor: its input, its output, what it keeps.
        let on = |part: usize, name: &str, more: usize| block[field(part, name).0 + more];
        assert_eq!((on(6, "input_bool_1", 4), on(6, "output_bool", 4), on(6, "input_bool_1_val", 0), on(6, "output_bool_val", 0)), (1, 1, 1, 1));
        assert_eq!(u32::from_le_bytes(block[field(6, "timer").0..][..4].try_into().unwrap()), gate_of(&logic, 6).timer);
        // The latch: set, and its other output off.
        assert_eq!((on(9, "input_bool_1", 4), on(9, "output_bool", 4), on(9, "output_bool_2", 4), on(9, "output_bool_val", 0)), (1, 1, 0, 1));

        // The toggle off: a tick for the link, six for which the capacitor
        // holds, and a tick for the link to the lamp.
        logic.press([0, 0, 12], [0.0; 3], true, false);
        let seen: Vec<bool> = (0..10).map(|_| logic.tick() && lamp_is_on(&logic, 7)).collect();
        assert_eq!(seen, [true, true, true, true, true, true, true, true, false, false]);
        assert!(!logic.tick());
    }

    /// The game's own vehicles, with `SW_GAME_ROM` the game's `rom`
    /// folder. The tractor steers one front wheel by its seat and the
    /// other through a gate that turns the seat's axis over, because that
    /// wheel is not mirrored; the starter boat's seat reaches its throttle
    /// lever through two thresholds, and the lever its engines through a
    /// microprocessor, as its key does their starters. Without the
    /// variable nothing is checked.
    #[test]
    fn the_games_tractor_steers_both_front_wheels_and_the_starter_boat_starts() {
        use crate::drive::seat::{button, feed, InputBlock};
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let load = |name: &str| {
            let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced").join(name)).unwrap()).into_owned();
            Blueprint::parse(&text).unwrap()
        };
        let driven = |logic: &mut Logic| {
            let seat = (0..logic.drive().seats.len() as u32).find(|s| logic.seat_input(*s).is_some()).expect("a seat that takes input");
            logic.occupy(seat, true);
            seat
        };

        let plan = load("preset_tractor.xml");
        let mut logic = Logic::of(&plan, &mut catalog);
        let types: Vec<u8> = logic.gates().iter().map(|g| g.gate_type).collect();
        assert_eq!(types, [8, 45, 36, 45, 10, 19], "the tractor's gates");
        assert!(logic.gates().iter().all(|g| g.simulated) && logic.senses());
        let seat = driven(&mut logic);
        let block = InputBlock { buttons: [button::RIGHT, 0], ..InputBlock::default() };
        for _ in 0..240 {
            feed(&block, false, logic.seat_input(seat).unwrap());
            logic.tick();
        }
        let wheels = &logic.drive().wheels;
        let asked: Vec<f32> = wheels.iter().map(|w| logic.number(w.steering)).collect();
        let turned: Vec<f32> = wheels.iter().map(|w| w.state.steering_rotation).collect();
        println!("vehicle tractor, D held for 4 s: its wheels are asked to steer {asked:.3?} and are turned {turned:.3?}; the seat's first axis is {:.3}", logic.drive().seats[seat as usize].state.output[0]);
        // Two wheels are asked, one the other way round, and both turn
        // the same way; the two at the back do not steer.
        let front: Vec<usize> = (0..wheels.len()).filter(|w| asked[*w] != 0.0).collect();
        assert_eq!((wheels.len(), front.len()), (4, 2), "{asked:?}");
        let (a, b) = (front[0], front[1]);
        assert!(asked[a].abs() > 0.3 && (asked[a] + asked[b]).abs() < 0.02, "{asked:?}");
        assert!(turned[a].abs() > 0.3 && (turned[a] - turned[b]).abs() < 0.02, "{turned:?}");
        assert!(wheels[a].params.steer_reversed != wheels[b].params.steer_reversed);

        // The boat: W held, then its key held until it has turned.
        let plan = load("starter_boat.xml");
        let mut logic = Logic::of(&plan, &mut catalog);
        let seat = driven(&mut logic);
        assert_eq!(logic.drive().engines.len(), 2);
        let block = InputBlock { buttons: [button::UP, 0], ..InputBlock::default() };
        let key = logic.parts().iter().find(|p| matches!(p.kind, Kind::Button(b) if b.kind == 2)).map(|p| plan.bodies[p.body as usize].components[p.component as usize].position);
        let key = key.expect("the boat's key");
        let (mut started, mut most) = ([false; 2], [0.0f32; 2]);
        for tick in 0..600 {
            feed(&block, false, logic.seat_input(seat).unwrap());
            if tick == 120 {
                assert_eq!(logic.press(key, [0.0; 3], true, false).map(|part| matches!(logic.parts()[part as usize].kind, Kind::Button(_))), Some(true));
            }
            logic.tick();
            for (which, engine) in logic.drive().engines.iter().enumerate() {
                started[which] |= logic.on_off(engine.starter);
                most[which] = most[which].max(logic.number(engine.axis));
            }
        }
        let lever = logic.parts().iter().find_map(|p| match p.kind {
            Kind::Button(b) if b.kind == 4 => Some(b.output_float),
            _ => None,
        });
        println!(
            "vehicle starter boat, W held for 10 s and its key from the third: its lever stands at {lever:.3?}; its engines' throttles came to {most:.3?}, their starters were on: {started:?}; they turn at {:.2?} a second",
            logic.drive().engines.iter().map(|e| e.state.rps).collect::<Vec<_>>()
        );
        assert!(lever.is_some_and(|v| v > 0.5), "{lever:?}");
        assert!(most.iter().all(|v| *v > 0.0) && started == [true; 2], "{most:?} {started:?}");
    }

    /// What of a parked vehicle's state keeps changing with nobody
    /// touching it: every change is told to the clients, and a value that
    /// goes to and fro is a lamp that flickers. Prints, for the game's
    /// starter boat and tractor (`SW_GAME_ROM`), how many of 600 ticks
    /// changed the state block and which components did it.
    #[test]
    fn what_changes_in_a_parked_vehicles_state() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        for name in ["starter_boat.xml", "preset_tractor.xml"] {
            let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced").join(name)).unwrap()).into_owned();
            let plan = Blueprint::parse(&text).unwrap();
            let layout = match crate::state::Layout::of(&text, &plan, &mut catalog) {
                Ok(layout) => layout,
                Err(reason) => {
                    eprintln!("\nvehicle parked {name}: no layout: {reason}");
                    continue;
                }
            };
            let mut logic = Logic::of(&plan, &mut catalog);
            let places: Vec<(usize, usize)> = logic
                .parts()
                .iter()
                .map(|p| layout.part(p.body, p.component).map_or((usize::MAX, 0), |i| (layout.components[i].at, layout.components[i].len)))
                .collect();
            let mut block = layout.block.clone();
            logic.write_state(&places, &mut block);
            let mut by_part: HashMap<String, (usize, usize)> = HashMap::default();
            let (mut ticks_changed, mut late) = (0, 0);
            for tick in 0..600 {
                logic.tick();
                let before = block.clone();
                logic.write_state(&places, &mut block);
                if before == block {
                    continue;
                }
                ticks_changed += 1;
                late += usize::from(tick >= 300);
                for (part, &(at, len)) in logic.parts().iter().zip(&places) {
                    if at != usize::MAX && before[at..at + len] != block[at..at + len] {
                        let kind = &plan.bodies[part.body as usize].components[part.component as usize].definition;
                        let entry = by_part.entry(kind.to_string()).or_default();
                        entry.0 += 1;
                        entry.1 += usize::from(tick >= 300);
                    }
                }
            }
            let mut parts: Vec<_> = by_part.into_iter().collect();
            parts.sort_by(|a, b| b.1.cmp(&a.1));
            let parts: Vec<String> = parts.iter().take(12).map(|(kind, (all, late))| format!("{kind} {all} ({late} late)")).collect();
            eprintln!(
                "\nvehicle parked {name}: {ticks_changed} of 600 ticks changed its state, {late} of them in the second half; by kind of part, changes (in the second half): {}",
                parts.join(", ")
            );
        }
    }

    /// Every vehicle of the game's `rom` (`SW_GAME_ROM`): the logic of
    /// each is built and run for half a second, and what there is of
    /// class 16 in them is counted - what is worked out here and what is
    /// only there - with the links that end on nothing. Without the
    /// variable nothing is checked.
    #[test]
    fn the_games_vehicles_have_their_gates() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        fn documents(folder: &std::path::Path, found: &mut Vec<std::path::PathBuf>) {
            for entry in std::fs::read_dir(folder).into_iter().flatten().flatten() {
                let path = entry.path();
                if path.is_dir() {
                    if !path.ends_with("definitions") {
                        documents(&path, found);
                    }
                } else if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("xml")) {
                    found.push(path);
                }
            }
        }
        let mut files = Vec::new();
        documents(&rom.join("data"), &mut files);
        files.sort();
        // By type: how many, and whether they are worked out.
        let mut by_type = [0usize; 256];
        let (mut vehicles, mut with_gates, mut parts, mut links, mut loose, mut on_gates) = (0, 0, 0, 0, 0, 0);
        for file in &files {
            let text = String::from_utf8_lossy(&std::fs::read(file).unwrap()).into_owned();
            if !text.contains("<vehicle") {
                continue;
            }
            let Ok(plan) = Blueprint::parse(&text) else { continue };
            let mut logic = Logic::of(&plan, &mut catalog);
            for _ in 0..30 {
                logic.tick();
            }
            vehicles += 1;
            with_gates += usize::from(!logic.gates().is_empty());
            parts += logic.parts().len();
            links += logic.links();
            loose += logic.loose_links;
            for gate in logic.gates() {
                by_type[usize::from(gate.gate_type)] += 1;
                assert_eq!(gate.simulated, gate::is_simulated(u32::from(gate.gate_type)));
            }
            // What they give is numbers, whatever they are set to.
            for part in logic.parts() {
                if let Kind::Gate { gate } = part.kind {
                    let g = &logic.gates()[gate as usize];
                    on_gates += (0..7).filter(|slot| logic.number(g.numbers + slot).is_nan()).count();
                }
            }
        }
        assert!(vehicles > 0);
        let listed = |simulated: bool| {
            let of: Vec<String> = (0..256).filter(|t| by_type[*t] > 0 && gate::is_simulated(*t as u32) == simulated).map(|t| format!("{t}:{}", by_type[t])).collect();
            (of.join(" "), (0..256).filter(|t| gate::is_simulated(*t as u32) == simulated).map(|t| by_type[t]).sum::<usize>())
        };
        let ((simulated, all_simulated), (inert, all_inert)) = (listed(true), listed(false));
        println!(
            "vehicle gates: {vehicles} vehicles, {with_gates} with parts of class 16; of {parts} parts in all {} are of class 16: {all_simulated} worked out, {all_inert} only there; \
             {links} links carry, {loose} end on nothing; {on_gates} of the gates' numbers are none",
            all_simulated + all_inert
        );
        println!("vehicle gates worked out, type:count - {simulated}");
        println!("vehicle gates only there, type:count - {inert}");
        assert_eq!(on_gates, 0);
    }

    /// The game's own vehicles with microprocessors, with `SW_GAME_ROM`
    /// the game's `rom` folder: the whole logic of each is built and run
    /// for two seconds. Without the variable nothing is checked.
    #[test]
    fn the_games_vehicles_with_microprocessors_run_their_logic() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        fn documents(folder: &std::path::Path, found: &mut Vec<std::path::PathBuf>) {
            for entry in std::fs::read_dir(folder).into_iter().flatten().flatten() {
                let path = entry.path();
                if path.is_dir() {
                    documents(&path, found);
                } else if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("xml")) {
                    found.push(path);
                }
            }
        }
        let mut files = Vec::new();
        documents(&rom.join("data"), &mut files);
        files.sort();
        let (mut vehicles, mut parts, mut chips, mut links, mut loose, mut on_chips, mut unplaced) = (0, 0, 0, 0, 0, 0, 0);
        let (mut on_plates, mut mirrored, mut wrong_way) = (0, 0, 0);
        for file in &files {
            let text = String::from_utf8_lossy(&std::fs::read(file).unwrap()).into_owned();
            if !text.contains("<microprocessor_definition") {
                continue;
            }
            let Ok(plan) = Blueprint::parse(&text) else { continue };
            let mut logic = Logic::of(&plan, &mut catalog);
            for _ in 0..120 {
                logic.tick();
            }
            vehicles += 1;
            parts += logic.parts().len();
            chips += logic.chips().len();
            links += logic.links();
            loose += logic.loose_links;
            unplaced += plan.chips.len() - logic.chips().len();
            // How many ends of links lie on a microprocessor, and how
            // many of those on a node of it that carries what the link
            // does, the right way round.
            let mut nodes: crate::hash::HashSet<([i32; 3], u32, bool)> = Default::default();
            let mut plates: crate::hash::HashSet<[i32; 3]> = Default::default();
            for inside in &plan.chips {
                let component = &plan.bodies[inside.body].components[inside.component];
                nodes.extend(inside.slots().iter().map(|slot| (turned(component, slot.position), slot.kind, slot.is_output)));
                let sign = |bit: u8| if inside.transform_index & bit != 0 { -1 } else { 1 };
                mirrored += usize::from(inside.transform_index != 0);
                for x in 0..inside.width as i32 {
                    plates.extend((0..inside.length as i32).map(|z| turned(component, [x * sign(1), 0, z * sign(4)])));
                }
            }
            for link in plan.links.iter().filter(|link| matches!(link.kind, ON_OFF | NUMBER | COMPOSITE)) {
                for (end, gives) in [(link.from, true), (link.to, false)] {
                    on_plates += usize::from(plates.contains(&end));
                    on_chips += usize::from(nodes.contains(&(end, link.kind, gives)));
                    wrong_way += usize::from(nodes.contains(&(end, link.kind, !gives)));
                }
            }
        }
        assert!(vehicles > 0);
        // Every link that ends on a microprocessor finds a node there.
        assert_eq!((on_chips, wrong_way), (on_plates, 0));
        println!(
            "vehicle logic: {vehicles} vehicles with microprocessors run 120 ticks each: {parts} parts, {chips} of them microprocessors \
             ({unplaced} not built, {mirrored} mirrored), {links} links between them and {loose} to other things; of {on_plates} ends of links \
             on a microprocessor {on_chips} lie on a node of it for what the link carries, {wrong_way} the wrong way round"
        );
    }
}
#[cfg(test)]
mod panel_tests {
    use super::*;
    use crate::blueprint::Display;

    /// Finding 4 of `read_volumes_fluids.md`: a small tank (cap 3.125) full
    /// of fresh water shows 31.46 litres and 60.4; a medium one of diesel
    /// by the larger tank's law.
    #[test]
    fn a_tank_tells_what_it_holds() {
        let small = crate::mass::tank(24, 8, 2, Some(0), Some(1.0)).unwrap();
        let [content, pressure] = tank_outputs(&small);
        assert!((content - 31.458).abs() < 0.01 && (pressure - 60.4).abs() < 0.01, "{content} {pressure}");
        assert!(crate::mass::tank(24, 9, 2, None, None).is_none() && crate::mass::tank(31, 8, 2, None, None).is_none());
        // Ten voxels: cap 15.625 > 8, so `P * 7.5`.
        let big = crate::mass::tank(24, 8, 10, None, Some(0.5)).unwrap();
        let liquid = 15.625 * 0.5 * 0.99;
        let gas = 15.625 / 60.0;
        let p = gas * (8.0f32 / (15.625 - liquid)).min(1.0) + (liquid * 0.5 * 8.0 / (15.625 * 60.0)).max(liquid - (15.625 - 8.0));
        let [content, pressure] = tank_outputs(&big);
        assert!((content - 10.0 * (liquid + gas)).abs() < 1e-3 && (pressure - p * 7.5).abs() < 1e-4, "{content} {pressure}");
    }

    #[test]
    fn a_panel_passes_its_composite_on_but_for_its_buttons_and_shows_its_channels() {
        let mut input = Composite::default();
        input.bools = 0b1111;
        input.numbers[2] = 0.75;
        input.numbers[3] = 7.4;
        let displays = [
            Some(Display { kind: 11, channel: 1, mode2: 0, mode: 0 }),
            Some(Display { kind: 1, channel: 2, mode2: 0, mode: 0 }),
            Some(Display { kind: 5, channel: 3, mode2: 0, mode: 0 }),
            Some(Display { kind: 2, channel: 3, mode2: 0, mode: 0 }),
        ];
        let mut shown = [Shown::default(); 4];
        let mut output = Composite::default();
        panel_tick(&input, &mut output, &displays, &mut shown);
        // The button that is not pressed takes its channel off.
        assert_eq!(output.bools, 0b1101);
        assert_eq!(output.numbers, input.numbers);
        assert_eq!((shown[1].float, shown[2].bits, shown[3].on), (0.75, 7, true));
        // Pressed, it puts it on; a number below 0, or none, shows "-".
        shown[0].on = true;
        input.numbers[3] = f32::NAN;
        panel_tick(&input, &mut output, &displays, &mut shown);
        assert_eq!((output.bools, shown[2].bits), (0b1111, 64));
        input.numbers[3] = 42.0;
        panel_tick(&input, &mut output, &displays, &mut shown);
        assert_eq!(shown[2].bits, 111);
        // Kinds 12 and 13 without mode2 (`sub_1402B6F80`): the rounded
        // number's lowest byte.
        let displays = [Some(Display { kind: 12, channel: 3, mode2: 0, mode: 0 }), Some(Display { kind: 13, channel: 4, mode2: 0, mode: 0 }), None, None];
        for (x, bits) in [(2.5, 3), (300.4, 44), (-1.0, 255), (f32::NAN, 0), (1e12, 0)] {
            input.numbers[3] = x;
            input.numbers[4] = x;
            panel_tick(&input, &mut output, &displays, &mut shown);
            assert_eq!((shown[0].bits, shown[1].bits), (bits, bits), "{x}");
        }
    }
}
