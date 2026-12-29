//! A vehicle's drive: its seats, motors, engines, wheels, propellers,
//! rudders and gearboxes, each bound to the slots of the vehicle's logic
//! and to the torque net.
//!
//! [`crate::logic::Logic`] owns one of these and calls into it from its
//! tick, in the original's order (`drive_chain.md`, 0 and 7.1): the net
//! settles first, each part then works on its slots as its turn among the
//! vehicle's parts comes, the propellers push last. What the parts push
//! with is gathered here, for whoever ticks the logic to hand to the
//! world; what they need of the world they ask of a
//! [`Surroundings`]. Nothing here allocates once the vehicle is built.
//!
//! Every part that needs electricity asks its own electric slot for it
//! ([`super::power`]): the vehicle's wires make the networks, its
//! batteries hold it, generators and alternators make it. A part whose
//! slot no wire reaches gets none (unless the game's `infinite_batteries`
//! is set). What damage a part has it is handed by the logic ([`Damaged`]),
//! from the vehicle's [`crate::damage::Damage`].
//!
//! The parts that fly (`reference/notes/flight.md`; [`crate::flight`])
//! are here as well, ticked in the same order: rotors, aircraft
//! propellers and fans, the gyro, the parts of jets, the parts of rockets;
//! wings and control surfaces are the rudders' class, and each rudder is
//! worked out in the air as well as in the water. Fuel, air and
//! electricity are not simulated on the server: a jet's chamber burns as
//! under the game's "infinite fuel" and needs no intake, a solid rocket
//! burns what its island holds, as the old engine (class 5) and the
//! modular engines ([`super::modular`]) run without fuel or air.

use crate::chip::Composite;
use crate::flight::gyro::{self, GyroInput, GyroParams, GyroState};
use crate::flight::jet::{Chain, PartInput};
use crate::flight::rocket::{self, FinParams, FinState, Island, LiquidParams, LiquidState, NozzleParams, NozzleState};
use crate::flight::rotor::{self, BladeState, RotorParams, RotorState};
use crate::flight::surface::{self, SurfaceParams, SurfaceState};
use crate::joint;
use crate::space::Wake;

use super::engine::{self, EngineParams, EngineState};
use super::modular::Engines;
use super::motor::{self, MotorParams, MotorState};
use super::power::{self, Grid, Tap};
use super::propeller::{self, PropellerParams, PropellerState};
use super::rudder::{self, RudderParams, RudderState};
use super::seat::{self, SeatParams, SeatState};
use super::torque::{self, Net, Slot};
use super::wheel::{self, WheelInput, WheelParams, WheelState};
use super::{scale, BodyFrame, Push, Rules, Signs, Surroundings};

/// Slower than this, in turns a second, a thing stands.
const STANDS: f32 = 1e-3;

/// A seat: its first number slot (`look_0`, `look_1`, then the eight
/// axes), its first on/off slot (occupied, trigger, then the 48 hotkeys)
/// and its composite slot, as places in the logic's lists.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seat {
    pub params: SeatParams,
    pub state: SeatState,
    pub occupied: bool,
    pub numbers: u32,
    pub bools: u32,
    pub composite: u32,
    /// Its fluid slot (`+4128`), where it has one, and the oxygen it has
    /// taken from there for who sits in it (`+5680`).
    pub pipe: u32,
    pub air: crate::fluid::Volume,
}

/// How much a seat's own volume holds (`sub_1402ADC70`, `+5688`).
pub const SEAT_AIR: f32 = 0.001;

/// A motor or a generator (class 31): its throttle's place among the
/// numbers, and its torque slot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Motor {
    pub params: MotorParams,
    pub state: MotorState,
    pub generator: bool,
    pub axis: u32,
    pub slot: u32,
    /// Its `electric_a` in [`Train::power`], and where a generator's
    /// "Output" goes.
    pub electric: u32,
    pub output: u32,
}

/// The other electric parts (class 31): a battery (2), breaker (3), relay
/// (4), solar panel (5), diode (6); their two electric slots, the place
/// of their on/off input ("Relay State") and of their number output
/// ("Charge").
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cell {
    pub kind: u32,
    pub a: u32,
    pub b: u32,
    pub input: u32,
    pub output: u32,
    /// A battery's `electric_charge_capacity`.
    pub capacity: f32,
    /// Whether a relay or breaker is closed (`bool_axis`, `+384`), and what
    /// a breaker's input was last tick (`+685`: it turns over when its
    /// input goes on).
    pub closed: bool,
    pub edge: bool,
    /// A breaker's press (`input_button`, `+684`; `sub_1403146A0`).
    pub pressed: bool,
    /// Damaged (`a1+8` not 0), as the logic hands it on.
    pub damaged: bool,
    /// A solar panel's voxels (`def+184`), where it is from the origin of
    /// the vehicle's grid and its normal in the body (its +y, -y when its
    /// y is mirrored).
    pub voxels: f32,
    pub position: super::V3,
    pub facing: super::V3,
}

/// An engine of the old kind (class 5): throttle and starter in, speed
/// and temperature out (`a1+416`, `a1+472`); where it is, from the origin
/// of the vehicle's grid, for the air around it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Engine {
    pub params: EngineParams,
    pub state: EngineState,
    pub axis: u32,
    pub starter: u32,
    pub rps_out: u32,
    pub temperature_out: u32,
    pub slot: u32,
    pub electric: u32,
    pub position: super::V3,
    /// Its six fluid connections in the vehicle's fluid slots
    /// ([`engine::Pipes`]).
    pub pipes: [u32; 6],
    /// The vehicle's compartment it is in (`comp+1000` of v1.15.33),
    /// `u32::MAX` for none.
    pub compartment: u32,
}

/// A ray-cast wheel (class 41): brake (on/off), variable brake and
/// steering (numbers) in.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wheel {
    pub params: WheelParams,
    pub state: WheelState,
    pub brake: u32,
    pub variable_brake: u32,
    pub steering: u32,
    pub slot: u32,
    /// The body it is on, by its place in the vehicle's document.
    pub body: u32,
    /// What it is put into a track by ([`wheel::tracks`]).
    pub track: wheel::TrackPlace,
}

/// A propeller (class 2) that works on water.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Propeller {
    pub params: PropellerParams,
    pub state: PropellerState,
    /// Class-2 blade mask, repair counter and pending body rebuild.
    pub blade_state: BladeState,
    /// Where its pitch comes in, for one with adjustable blades.
    pub pitch: Option<u32>,
    /// Where its three number inputs are (`x_axis_value`, `y_axis_value`
    /// and the third), one after the other.
    pub inputs: u32,
    pub slot: u32,
    pub body: u32,
    /// Its blades as a body of their own, for one without the flag
    /// `0x80000` (the game's `propeller_pitch*`).
    pub blades: Option<crate::flight::rotor::RotorBlades>,
    /// Whether it sits in a closed compartment of its body's hull (`vt+808`
    /// -> `sub_14023D6F0`, `comp+848`, set when the body is built): then it pushes nothing.
    pub inside: bool,
}

/// A rudder or another plate of its class (class 18): a wing, a control
/// surface, a fin, a keel. One part, in the water and in the air: the
/// water's plate of [`rudder`], and in the air [`surface`] (only above
/// 15 m/s), each with the input as its own formula takes it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rudder {
    pub params: RudderParams,
    pub state: RudderState,
    pub air: SurfaceParams,
    pub air_state: SurfaceState,
    pub input: u32,
    pub body: u32,
    pub electric: u32,
    /// Whether it sits in a closed compartment of its body's hull (`vt+808`
    /// -> `sub_14023D6F0`, `comp+376`, set when the body is built): then its plate turns and pushes nothing.
    pub inside: bool,
}

/// A force emitter that works on air (class 2 without the water flag): a
/// rotor, an aircraft propeller, a tail rotor, a fan. Its three number
/// inputs in the definition's order - "Roll", "Pitch", "Collective" for
/// a rotor, the one of a propeller or tail rotor first - follow each
/// other from `inputs`; `taken` is what they held at its step B.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rotor {
    pub params: RotorParams,
    pub state: RotorState,
    /// Class-2 blade mask, repair counter and pending body rebuild.
    pub blade_state: BladeState,
    pub inputs: u32,
    pub taken: [f32; 3],
    pub slot: u32,
    pub body: u32,
    /// Its blades as a body of their own, for those that have one.
    pub blades: Option<crate::flight::rotor::RotorBlades>,
    /// Whether it sits in a closed compartment of its body's hull (`vt+808`
    /// -> `sub_14023D6F0`, `comp+848`, set when the body is built): then it pushes nothing.
    pub inside: bool,
}

/// A gyro (class 14): "Roll", "Pitch", "Yaw", "Up/Down" in from
/// `inputs`, "Auto-hover" at `hover`, the four stabilised values out from
/// `outputs`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gyro {
    pub params: GyroParams,
    pub state: GyroState,
    pub inputs: u32,
    pub hover: u32,
    pub outputs: u32,
    pub electric: u32,
}

/// A part of a jet (class 34): which of [`Train::jets`] and which part
/// of it; its on/off input ("Compressor", "Afterburner"), its two number
/// inputs from `value` ("Throttle" or "Thrust Spoiler", then "Rotation
/// Target"), its three number outputs from `outputs`, and its torque
/// slot (a turbine's "RPS").
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JetPart {
    pub chain: u32,
    pub part: u32,
    pub on: u32,
    pub value: u32,
    pub outputs: u32,
    pub slot: u32,
    pub body: u32,
    pub electric: u32,
    /// Whether it sits in a closed compartment of its body's hull (`vt+808`
    /// -> `sub_14023D6F0`, `comp+1248`, set when the body is built): then an intake does nothing.
    pub inside: bool,
    /// Its fluid connection (`comp+816`, its first fluid node; `NONE` for
    /// none) and its buffer of 0.4 units (`comp+952`, `sub_140264270`):
    /// the jet fuel of a chamber or an afterburner.
    pub fuel: u32,
    pub buffer: crate::fluid::Volume,
    /// It blew up (`fire`, `comp+1209` of v1.15.33); damage 0 clears it.
    pub fire: bool,
}

/// What a part of a rocket (class 47) is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RocketKind {
    /// A nozzle; `seed` when its island was made for it - only that one
    /// burns.
    Nozzle { params: NozzleParams, state: NozzleState, seed: bool },
    /// A body of fuel, with fins or without.
    Body,
    /// A liquid engine: nothing without the space DLC. Its oxygen and
    /// hydrogen tanks (`comp+992`, `comp+1068`: `0.002` and `0.004` a voxel,
    /// `sub_140349810`) and their connections (`comp+880`, `comp+936`: its
    /// first and second fluid node).
    Liquid { params: LiquidParams, state: LiquidState, tanks: [crate::fluid::Volume; 2], pipes: [u32; 2] },
}

/// A part of a rocket: its island of fuel if it is in one, how many
/// voxels its fuel weighs by and where it is (from the origin of the
/// vehicle's grid, in the body); its fins; its slots - "Trigger" (or
/// "Ignition"), "Fuel Remaining", the composite input, and three number
/// inputs from `inputs` ("Gimbal Z", "Gimbal X", "Throttle").
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rocket {
    pub kind: RocketKind,
    pub island: Option<u32>,
    pub voxels: u32,
    pub position: super::V3,
    /// Its body's centre of mass from the origin of the grid, in the body
    /// ([`crate::logic::Logic::set_centres`]): where its fuel weighs.
    pub centre: super::V3,
    /// `door_side_dist` and `door_up_dist` (`def+3584`, `+3588`): what it
    /// spills a tick when damaged.
    pub size: [u32; 2],
    pub fins: Option<(FinParams, FinState)>,
    pub trigger: u32,
    pub output: u32,
    pub composite: u32,
    pub inputs: u32,
    pub body: u32,
    pub electric: u32,
    /// Whether it sits in a closed compartment of its body's hull
    /// (`comp+2144`, set by `vt+808` `sub_1403490E0` when the body is
    /// built): such a nozzle is never lit, and fins there push nothing.
    pub inside: bool,
}

/// The wind at a body, from the world's weather (`weather_waves.md`, 3):
/// the body's own (`body+5248`, [`BodyFrame::wind`]), sampled at the
/// frame's point, which the server puts at the body's frame as the
/// original does.
fn wind<W: Surroundings>(world: &W, frame: &BodyFrame) -> super::V3 {
    frame.wind(world.sensing())
}

/// The "a" half of a joint (class 7): its first number input, its two
/// on/off inputs and its number output, as places in the logic's lists;
/// which of the vehicle's joints ([`crate::joint::pairs`]) it is. What
/// its motor is told is for whoever moves the bodies to hand to the
/// world, and what the world reads back of it comes in as
/// `state.reading`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Joint {
    pub params: joint::Params,
    pub state: joint::State,
    pub pair: u32,
    pub input: u32,
    pub bools: [u32; 2],
    pub output: u32,
    /// The definition has the number output node: only then is the
    /// output written (`sub_14026B540` tests the slot's node `comp+520`
    /// before both its writes of `comp+528`); a linear track base or a
    /// robotic pivot has none, and its slot stays 0.
    pub has_output: bool,
    /// The bodies are to be roused for what the motor was last told.
    pub wake: bool,
    pub electric: u32,
    /// Its fluid connection and its other half's, when it passes fluid
    /// (`sub_14026B300`, v1.15.33 `sub_1402BFB90`).
    pub pipe: Option<[u32; 2]>,
}

/// The pump in an oil rig's pump jack (class 7 with flag 0x4000,
/// `sub_1402BFB90`): a volume of its own (`+928`) that has the more room
/// the farther its slider is out, 10 at the end of it, and presses what
/// is over that out of its fluid connection. The swivel it stands on
/// fills it ([`Train::lift_oil`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Jack {
    pub joint: u32,
    /// Its fluid connection.
    pub slot: u32,
    /// -1 when the component is mirrored along y.
    pub sign: f32,
    /// `constraint_range_of_motion` and `pump_pressure`.
    pub range: f32,
    pub pressure: f32,
    pub volume: crate::steam::Volume,
    /// Where its slider is all this tick (`+1016`): as the joint's step C
    /// of the last one saw it.
    pub x: f32,
}

impl Jack {
    /// How much it holds with its slider where it is.
    fn room(&self) -> f32 {
        let (low, high) = (-self.range * 0.5, self.range * 0.5);
        crate::fluid::bounded((self.sign * self.x - low) / (high - low), 0.0, 1.0) * 10.0
    }
}

/// A clutch, gearbox, torque meter or crank (class 33): its two torque
/// slots, its number and on/off inputs, and its two number outputs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gear {
    /// `torque_component_type`: 0 clutch, 1 gearbox, 2 meter, 3 crank.
    pub kind: u32,
    pub gears: [u32; 2],
    pub slots: [u32; 2],
    pub input: u32,
    pub shift: u32,
    pub outputs: u32,
    pub electric: u32,
    /// A crank's press and what it winds (`super::crank`), and the weight
    /// it proposes to its island with (`force_emitter_max_force`).
    pub crank: super::crank::Crank,
    pub weight: f32,
}

/// A reaction wheel (class 60, `gyroscopic_stabilizer*`): its "Rotation"
/// input and electric slot (`flight.md`, 7.2; `sub_1402C57D0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stabilizer {
    pub params: gyro::WheelParams,
    pub input: u32,
    pub electric: u32,
    pub body: u32,
}

/// A parachute (class 35): its "Deploy" input (`super::super::flight::parachute`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Parachute {
    pub params: crate::flight::parachute::ParachuteParams,
    pub state: crate::flight::parachute::ParachuteState,
    pub input: u32,
    pub body: u32,
}

/// The drive of one vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Train {
    pub net: Net,
    pub seats: Vec<Seat>,
    pub motors: Vec<Motor>,
    pub engines: Vec<Engine>,
    pub wheels: Vec<Wheel>,
    /// The tracks: each the wheels (by their place in `wheels`) that turn
    /// together ([`wheel::turn_together`]), as [`Train::make_tracks`] found
    /// them.
    pub tracks: Vec<Vec<u32>>,
    pub propellers: Vec<Propeller>,
    pub rudders: Vec<Rudder>,
    pub gears: Vec<Gear>,
    pub joints: Vec<Joint>,
    /// The pump jacks among them.
    pub jacks: Vec<Jack>,
    pub rotors: Vec<Rotor>,
    pub gyros: Vec<Gyro>,
    pub jet_parts: Vec<JetPart>,
    /// The jets: one chain of parts for each body that has any.
    pub jets: Vec<Chain>,
    pub rockets: Vec<Rocket>,
    pub stabilizers: Vec<Stabilizer>,
    pub parachutes: Vec<Parachute>,
    /// The fuel islands of the solid rockets.
    pub islands: Vec<Island>,
    /// The game's settings the parts read, and the server's space DLC
    /// (`dlc_space`, `read_drive_logic.md` 1: without it solid rockets
    /// thin with the air and liquid engines do nothing); given by whoever
    /// ticks the vehicle.
    pub rules: Rules,
    /// The electric networks, and the batteries, relays and diodes on
    /// them.
    pub power: Grid,
    pub cells: Vec<Cell>,
    /// The modular engines.
    pub modular: Engines,
    /// The fluids: tanks, ports, valves, pumps, compartments
    /// (`crate::fluid::net`).
    pub fluids: crate::fluid::net::Fluids,
    /// What the rope hooks' step C of the last tick passed along their
    /// ropes (`sub_1402C93B0`): own slot, partner's, opening.
    pub fluid_ropes: Vec<([u32; 2], f32)>,
    /// The vehicle is static: its batteries are kept full.
    pub fixed: bool,
    /// What the parts pushed on the vehicle in the last tick, with the
    /// body each pushed on, and on what its wheels stood on (by
    /// [`wheel::Contact::ground`]).
    pushes: Vec<Push>,
    push_bodies: Vec<u32>,
    ground_pushes: Vec<(u32, Push)>,
    /// The unverified directions the parts were built with.
    signs: Signs,
    /// Nothing turned and nothing was asked of the drive when it last
    /// ticked.
    quiet: bool,
    /// The drive ticked in the logic's last tick.
    ticked: bool,
    /// The drive sat the last tick out but its electricity ran: what
    /// draws, and what gives charge (batteries, relays, solar panels,
    /// diodes, a reaction wheel's draw), as the original runs
    /// `sub_1403132A0` for every electric part every tick.
    power_only: bool,
    /// The modular engines' groups have been told the air around them.
    looked_around: bool,
    /// It has ticked once: before that it is due whatever it is asked,
    /// so that what its parts give - a battery's charge, a rocket's fuel,
    /// a gyro's or a meter's numbers - is there from the vehicle's first
    /// tick, as in the original, whose parts tick every tick
    /// (`reference/notes/read_drive_logic.md` 3.8).
    started: bool,
    /// The damage of its parts (`crate::damage`), as the logic hands it
    /// on.
    pub damaged: Damaged,
    /// A jet's tick damaged its parts or blew one up: the logic takes back
    /// their damage.
    pub jets_struck: bool,
    /// The engines (class 5) whose coolant boiled over in this tick.
    pub boiled: Vec<u32>,
}

/// The damage (`comp+8`) of the parts of a drive whose ticks read it, each
/// list in the order of the drive's list of that kind; set by the logic
/// from the vehicle's [`crate::damage::Damage`]. The batteries and relays
/// have theirs in [`Cell::damaged`], the engines in their state's
/// [`EngineState::level`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Damaged {
    pub seats: Vec<u32>,
    pub motors: Vec<u32>,
    pub wheels: Vec<u32>,
    pub rudders: Vec<u32>,
    pub gears: Vec<u32>,
    pub gyros: Vec<u32>,
    pub jet_parts: Vec<u32>,
    pub rockets: Vec<u32>,
}

/// A part's damage from one of [`Damaged`]'s lists; 0 for one not there.
fn hurt(list: &[u32], index: u32) -> u32 {
    list.get(index as usize).copied().unwrap_or(0)
}

impl Train {
    /// Whether the vehicle has anything that drives.
    pub fn is_empty(&self) -> bool {
        self.seats.is_empty()
            && self.motors.is_empty()
            && self.engines.is_empty()
            && self.wheels.is_empty()
            && self.propellers.is_empty()
            && self.rudders.is_empty()
            && self.gears.is_empty()
            && self.joints.is_empty()
            && self.rotors.is_empty()
            && self.gyros.is_empty()
            && self.jet_parts.is_empty()
            && self.rockets.is_empty()
            && self.cells.is_empty()
            && self.modular.is_empty()
            && self.stabilizers.is_empty()
            && self.parachutes.is_empty()
            && self.fluids.is_empty()
    }

    /// Whether anything of the vehicle acts on its body: wheels,
    /// propellers, rudders, and what flies.
    pub fn is_bodily(&self) -> bool {
        !(self.wheels.is_empty() && self.propellers.is_empty() && self.rudders.is_empty())
            || !(self.rotors.is_empty() && self.jet_parts.is_empty() && self.rockets.is_empty())
            || !(self.stabilizers.is_empty() && self.parachutes.is_empty())
    }

    /// Whether the vehicle has what flies - a rotor, an aircraft
    /// propeller or fan, a jet, a rocket, a wing: the world is then to
    /// give its bodies the air's slowing and the gravity of their height
    /// (`crate::space::Space::set_flying`).
    pub fn flies(&self) -> bool {
        !(self.rotors.is_empty() && self.jet_parts.is_empty() && self.rockets.is_empty()) || self.rudders.iter().any(|r| r.air.wing)
    }

    /// Pushes of a part on the body it is on, including class-53 cargo
    /// weight produced during that component's logic tick.
    pub fn add_pushes(&mut self, body: u32, pushes: impl IntoIterator<Item = Push>) {
        let before = self.pushes.len();
        self.pushes.extend(pushes);
        self.push_bodies.extend(std::iter::repeat(body).take(self.pushes.len() - before));
    }

    /// Gives the two halves of every joint a torque slot each, in the
    /// island their first torque node is in, and makes the two slots
    /// bridge partners with factor 1 and ratio 1 when both are in one: the
    /// torque passes from body to body, losing the bridge's 0.95 on the
    /// way (`sub_14026A070`; `reference/notes/joints.md`, 3.2). A plain
    /// pivot, without torque nodes, passes nothing.
    pub fn join(&mut self, pairs: &[crate::joint::Pair], shafts: &super::shafts::Shafts) {
        for pair in pairs {
            let [a, b] = [pair.a, pair.b].map(|(body, component)| self.net.add_slot(shafts.island(body, component, 0)));
            if self.net.slots[a].joined() && self.net.slots[b].joined() {
                self.net.bridge(a, b, 1.0);
            }
        }
    }

    /// Makes room for what a tick gathers, once the parts are all there.
    pub fn settle(&mut self) {
        self.net.index();
        let most = 3 * self.wheels.len() + self.propellers.len() + 2 * self.rudders.len() + 3 * self.rotors.len() + self.jet_parts.len() + 2 * self.rockets.len()
            + 2 * self.stabilizers.len()
            + self.parachutes.len()
            + self.fluids.parts.iter().filter(|p| matches!(p.kind, crate::fluid::net::Kind::Rcs { .. })).count();
        self.pushes.reserve(most);
        self.push_bodies.reserve(most);
        self.ground_pushes.reserve(3 * self.wheels.len());
        self.quiet = true;
    }

    /// What the parts pushed on the vehicle's body in the last tick: to
    /// be handed to the world before its next step.
    pub fn pushes(&self) -> &[Push] {
        &self.pushes
    }

    /// The same, each with the body of the vehicle it pushed on, by its
    /// place in the vehicle's document.
    pub fn pushes_on_bodies(&self) -> impl Iterator<Item = (u32, &Push)> + '_ {
        self.push_bodies.iter().copied().zip(&self.pushes)
    }

    /// What the wheels pushed on what they stood on, each with the
    /// [`wheel::Contact::ground`] it was met as.
    pub fn ground_pushes(&self) -> &[(u32, Push)] {
        &self.ground_pushes
    }

    /// Whether the drive ticked in the logic's last tick, and whether it
    /// was at rest when it last did.
    pub fn ticked(&self) -> bool {
        self.ticked
    }

    pub fn is_quiet(&self) -> bool {
        self.quiet
    }

    pub fn signs(&self) -> Signs {
        self.signs
    }

    /// Turns one of the unverified directions round for every part of
    /// the vehicle: `drive`, `steer`, `thrust` or `rudder` (see
    /// [`Signs`]). Whether there is one of that name.
    pub fn flip(&mut self, name: &str) -> bool {
        let mut signs = self.signs;
        if !signs.flip(name) {
            return false;
        }
        self.set_signs(signs);
        true
    }

    /// Gives every part the directions `signs` has.
    pub fn set_signs(&mut self, signs: Signs) {
        for wheel in &mut self.wheels {
            wheel.params.rim = signs.drive;
            wheel.params.steer = signs.steer;
        }
        for rudder in &mut self.rudders {
            rudder.params.turn = signs.rudder;
        }
        if signs.thrust != self.signs.thrust {
            for propeller in &mut self.propellers {
                propeller.params.direction = scale(propeller.params.direction, -1.0);
            }
            for rotor in &mut self.rotors {
                rotor.params.direction = scale(rotor.params.direction, -1.0);
                rotor.params.sense = -rotor.params.sense;
            }
        }
        self.signs = signs;
    }

    /// Whether the drive has to tick now. It does when the caller says
    /// so (`stir`: the vehicle's body moves, or it is time to look
    /// around), when somebody sits in a seat, when it was not at rest
    /// when it last ticked, or when something is asked of a part by its
    /// inputs: a motor to turn, an engine to start, a wheel to steer or
    /// brake, a rudder to move. Otherwise nothing of it runs: a vehicle
    /// that stands costs these few looks.
    pub fn due(&self, stir: bool, bools: &[bool], numbers: &[f32]) -> bool {
        if self.is_empty() {
            return false;
        }
        let moved = |asked: f32, is: f32| (asked.clamp(-1.0, 1.0) - is).abs() > STANDS;
        stir || !self.started || !self.quiet
            // A shaft a connection bridges to another vehicle's turns.
            || self.net.foreign_turning(STANDS)
            || self.seats.iter().any(|s| s.occupied)
            || self.motors.iter().any(|m| !m.generator && numbers[m.axis as usize].abs() > STANDS)
            || self.engines.iter().any(|e| bools[e.starter as usize])
            || self.wheels.iter().any(|w| {
                let steered = if w.params.steer_reversed { -w.state.steering_rotation } else { w.state.steering_rotation };
                bools[w.brake as usize] != w.state.is_on || moved(numbers[w.steering as usize], steered)
            })
            || self.rudders.iter().any(|r| moved(numbers[r.input as usize], r.state.input_rotation))
            || self.joints.iter().any(|j| {
                let [down, up] = j.bools.map(|b| bools[b as usize]);
                joint::is_due(&j.params, &j.state, numbers[j.input as usize], down, up)
            })
            // A jet's starter, a rocket's trigger.
            || self.jet_parts.iter().any(|j| bools[j.on as usize])
            || self.modular.is_due(bools)
            // A crank held or winding down, a reaction wheel turned, a
            // parachute armed or open.
            || self.gears.iter().any(|g| g.kind == 3 && g.crank.busy())
            || self.cells.iter().any(|c| (c.kind == 3 && c.pressed != c.edge) || (matches!(c.kind, 3 | 4) && bools[c.input as usize] != c.closed))
            || (self.rules.space_dlc && self.stabilizers.iter().any(|w| numbers[w.input as usize] != 0.0))
            || self.parachutes.iter().any(|p| bools[p.input as usize] || p.state.is_open || p.state.parachute_factor > 0.0)
            || self.fluids.is_due_with_power(bools, numbers, self.rules.space_dlc, Some(&self.power))
            || self.rockets.iter().any(|r| match r.kind {
                RocketKind::Nozzle { state, seed, .. } => seed && !state.triggered && bools[r.trigger as usize],
                RocketKind::Liquid { .. } => self.rules.space_dlc && bools[r.trigger as usize],
                RocketKind::Body => false,
            })
    }

    /// Begins a tick of the drive: step A, the torque net settles
    /// (`sub_1403DAC10`, `sub_1403DA9F0`). Without `due` the drive sits
    /// this tick out.
    pub fn begin(&mut self, due: bool) {
        self.pushes.clear();
        self.push_bodies.clear();
        self.ground_pushes.clear();
        self.ticked = due;
        self.power_only = false;
        if due {
            self.started = true;
            self.net.solve();
            self.power.begin();
            self.modular.begin();
            for jack in &mut self.jacks {
                jack.x = self.joints[jack.joint as usize].state.prev_rotation;
            }
            // Along the hooks' ropes, as their step C of the last tick
            // passed it (after that tick's solve, before this one's).
            for ([a, b], opening) in std::mem::take(&mut self.fluid_ropes) {
                crate::fluid::between(&mut self.fluids.slots, &mut self.fluids.islands, a, b, 0.0, opening, false, crate::fluid::ALL);
            }
            self.fluids.begin();
        } else {
            self.fluid_ropes.clear();
        }
    }

    /// A swivel gives the pump jack on it the oil that its well head has
    /// drawn, as much as the jack has room for (`sub_1403B6400` case 4).
    pub fn lift_oil(&mut self, jack: u32, drawn: &mut crate::steam::Volume) {
        let Some(jack) = self.jacks.get_mut(jack as usize) else { return };
        let oil = (jack.room() - jack.volume.total).min(drawn.vol[5]);
        if oil > 0.0 {
            jack.volume.vol[5] += oil;
            drawn.vol[5] -= oil;
            jack.volume.recount();
            drawn.recount();
        }
    }

    /// The parts' own step C that writes outputs (`sub_1403CBF60`, before
    /// [`Train::end`]'s groups): the modular engines' crankshafts.
    pub fn post_tick(&mut self, numbers: &mut [f32]) {
        if self.ticked {
            // Each body's tracks first (`sub_1403AF2B0` at the head of
            // `sub_1403AAAE0`), after every wheel's step B.
            for track in &self.tracks {
                wheel::turn_together(track, &mut self.wheels, |w| (&w.params, &mut w.state));
            }
            self.modular.post(numbers, self.rules.vehicle_damage);
            // The engines' step C (`sub_1402B5BF0` of v1.15.33), the same
            // test of the coolant as a coolant manifold's.
            self.boiled.clear();
            for (i, e) in self.engines.iter_mut().enumerate() {
                if super::modular::boil(&e.state.coolant, &mut e.state.boiled) {
                    self.boiled.push(i as u32);
                }
            }
        }
    }

    /// A jet part broke: it and every part joined to it get at least one
    /// more damage than it has (`sub_1402BD5C0`), at once, for those that
    /// tick after it too.
    fn strike_jet(&mut self, index: u32) {
        let j = self.jet_parts[index as usize];
        let level = (hurt(&self.damaged.jet_parts, index) + 1).min(crate::damage::MAX_DAMAGE);
        let joined = self.jets[j.chain as usize].joined(j.part as usize);
        self.damaged.jet_parts.resize(self.jet_parts.len(), 0);
        for (part, damage) in self.jet_parts.iter().zip(&mut self.damaged.jet_parts) {
            if part.chain == j.chain && joined.contains(&(part.part as usize)) {
                *damage = (*damage).max(level);
            }
        }
        self.jets_struck = true;
    }

    /// The tracks of the vehicle's bodies (`sub_1403C08C0` for each body in
    /// the vehicle's build `sub_1403CD6E0`), from its wheels in their order.
    pub fn make_tracks(&mut self) {
        self.tracks.clear();
        let mut bodies: Vec<u32> = self.wheels.iter().map(|w| w.body).collect();
        bodies.sort_unstable();
        bodies.dedup();
        for body in bodies {
            let on: Vec<u32> = (0..self.wheels.len() as u32).filter(|&i| self.wheels[i as usize].body == body).collect();
            let places: Vec<wheel::TrackPlace> = on.iter().map(|&i| self.wheels[i as usize].track).collect();
            for track in wheel::tracks(&places) {
                self.tracks.push(track.into_iter().map(|i| on[i as usize]).collect());
            }
        }
    }

    /// Begins a tick in which the drive sits out but its electricity
    /// runs ([`Train::begin`] with `due` false first): the grid's step A,
    /// and the electric parts' own ticks then run.
    pub fn begin_power(&mut self) {
        if !self.ticked {
            self.power_only = true;
            self.power.begin();
        }
    }

    /// Ends what [`Train::begin_power`] began: the grid's pay-back.
    pub fn end_power(&mut self) {
        if self.power_only {
            self.power.end();
            self.power_only = false;
        }
    }

    /// Whether something of the drive gives charge or draws every tick
    /// whatever its inputs: a solar panel, a reaction wheel.
    pub fn runs_power(&self) -> bool {
        self.cells.iter().any(|c| c.kind == 5) || !self.stabilizers.is_empty()
    }

    /// Ends a tick of the drive: step C, the propellers
    /// (`sub_140252E50`); and whether it is at rest now. `place` has the
    /// frames of the vehicle's bodies, as [`Train::frame`] picks from.
    pub fn end<W: Surroundings>(&mut self, place: Option<(&[BodyFrame], &W)>) {
        if !self.ticked {
            return;
        }
        for p in &mut self.propellers {
            let place = place.map(|(frames, world)| (frame(frames, p.body), world));
            let height = match place {
                Some((frame, world)) => {
                    let at = propeller::place(&p.params, frame);
                    (at[1] - world.water(at[0], at[2])) as f32
                }
                None => f32::INFINITY,
            };
            let slot = &mut self.net.slots[p.slot as usize];
            let mut params = p.params;
            let configured = params.blades;
            let active = p.blade_state.active_count(configured as u32) as f32;
            if params.blade_count_scales_inertia {
                params.inertia = if configured > 0.0 { params.inertia * active / configured } else { 0.0 };
            }
            params.blades = active;
            let pushed = match place {
                Some((frame, _)) => propeller::tick(&params, &mut p.state, frame, height, 1.0, p.inside, slot),
                None => propeller::tick(&params, &mut p.state, &NOWHERE, height, 1.0, p.inside, slot),
            };
            let before = self.pushes.len();
            self.pushes.extend(pushed);
            self.push_bodies.extend(std::iter::repeat(p.body).take(self.pushes.len() - before));
        }
        // The rotors, aircraft propellers and fans (`sub_140252E50` in
        // the air), with the inputs their step B took.
        for index in 0..self.rotors.len() {
            let r = &mut self.rotors[index];
            let on = place.map_or(&NOWHERE, |(frames, _)| frame(frames, r.body));
            let height = match place {
                Some((_, world)) => {
                    let at = rotor::place(&r.params, on);
                    (at[1] - world.water(at[0], at[2])) as f32
                }
                None => f32::INFINITY,
            };
            let slot = &mut self.net.slots[r.slot as usize];
            let mut params = r.params;
            let configured = params.blades;
            let active = r.blade_state.active_count(configured as u32) as f32;
            if params.blade_count_scales_inertia {
                params.inertia = if configured > 0.0 { params.inertia * active / configured } else { 0.0 };
            }
            params.blades = active;
            let forces = rotor::tick(&params, &mut r.state, r.taken, on, height, r.inside, slot);
            let body = r.body;
            self.add_pushes(body, forces.as_slice().iter().map(|p| thrusting(*p)));
        }
        // The jets' shafts (`sub_1402689E0`).
        for chain in &mut self.jets {
            chain.settle();
        }
        // The modular engines' groups (`sub_1403DC680`), and the
        // batteries paid back (`sub_1403DBAA0`).
        self.modular.settle();
        self.looked_around = true;
        // The weight of what the hull's compartments hold
        // (`sub_14039C300`), and the batteries paid back.
        let frames = place.map(|(frames, _)| frames);
        for (body, push) in self.fluids.end(frames) {
            self.pushes.push(*push);
            self.push_bodies.push(*body);
        }
        self.power.end();
        let turns = |rps: f32| rps.abs() > STANDS;
        self.quiet = !(self.net.islands.iter().any(|i| turns(i.rps))
            || self.motors.iter().any(|m| turns(m.state.rotations_per_second) || m.state.throttle.abs() > STANDS)
            || self.engines.iter().any(|e| turns(e.state.rps))
            || self.modular.turns(STANDS)
            || !self.fluids.at_rest()
            || self.wheels.iter().any(|w| turns(w.state.rotation_speed))
            || self.propellers.iter().any(|p| turns(p.state.prop_vel))
            || self.joints.iter().any(|j| joint::is_moving(&j.params, &j.state))
            || self.seats.iter().any(|s| s.occupied || s.state.value.iter().any(|v| v.abs() > STANDS))
            || self.rotors.iter().any(|r| turns(r.state.prop_vel))
            || self.gears.iter().any(|g| g.kind == 3 && g.crank.busy())
            || self.parachutes.iter().any(|p| p.state.is_open || p.state.parachute_factor > 0.0)
            || self.jets.iter().any(|chain| chain.parts.iter().any(|p| turns(p.rps) || p.air_in.abs() > STANDS || p.air_out.abs() > STANDS))
            || self.rockets.iter().any(|r| match r.kind {
                RocketKind::Nozzle { state, seed, .. } => {
                    seed && state.triggered && r.island.is_some_and(|i| self.islands[i as usize].remaining() > 0)
                }
                RocketKind::Liquid { state, .. } => state.factor > 0.0,
                RocketKind::Body => false,
            }));
    }

    /// A rotor's part of step B (`sub_140252240`): what its inputs hold,
    /// and how fast the air meets it.
    pub fn rotor<W: Surroundings>(&mut self, index: u32, numbers: &[f32], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let r = &mut self.rotors[index as usize];
        let at = r.inputs as usize;
        r.taken = [numbers[at], numbers[at + 1], numbers[at + 2]];
        match place {
            Some((frame, world)) => rotor::inflow(&r.params, &mut r.state, frame, wind(world, frame)),
            None => r.state.inflow = 0.0,
        }
    }

    /// A gyro's tick (`sub_1402C4A30`): its four outputs. It pushes
    /// nothing.
    pub fn gyro<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let g = &mut self.gyros[index as usize];
        let at = g.inputs as usize;
        let input = GyroInput {
            roll: numbers[at],
            pitch: numbers[at + 1],
            yaw: numbers[at + 2],
            up_down: numbers[at + 3],
            auto_hover: bools[g.hover as usize],
            damage: hurt(&self.damaged.gyros, index),
        };
        let mut tap = Tap { grid: &mut self.power, slot: g.electric };
        gyro::tick(&g.params, &mut g.state, &input, place.map_or(&NOWHERE, |(frame, _)| frame), &mut tap);
        let out = g.outputs as usize;
        numbers[out..out + 4].copy_from_slice(&g.state.outputs);
    }

    /// A jet part's step B (`sub_140264760`): what it hands on, and the
    /// thrust of an exhaust or a large intake's fan. The chamber burns as
    /// with infinite fuel; an afterburner has no fuel line.
    pub fn jet<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let j = self.jet_parts[index as usize];
        // An intake under the water loses a fifth of its speed a tick, with
        // the game's `vehicle_damage` only (settings+0x4A, `read_aero.md`
        // 5.3), and breaks the engine if it was turning.
        let flooded = self.rules.vehicle_damage
            && place.is_some_and(|(frame, world)| {
                let at = frame.point(frame.turn(self.jets[j.chain as usize].params[j.part as usize].mount.position));
                !world.dry(at) && world.water(at[0], at[2]) > at[1]
            });
        let mut input = PartInput {
            on: bools[j.on as usize],
            value: numbers[j.value as usize],
            target: numbers[j.value as usize + 1],
            // An intake in a closed compartment does nothing in the
            // original's tick (0x140267251 jumps to the outputs), and
            // nothing gives it air instead: no jet part needs it
            // (`read_volumes_fluids.md` 5).
            inside: j.inside,
            flooded,
            vehicle_damage: self.rules.vehicle_damage,
            // What the volcanoes smoke.
            smoke: place.map_or(0.0, |(frame, world)| {
                let part = &self.jets[j.chain as usize].params[j.part as usize];
                if part.kind != crate::flight::attributes::JET_INTAKE {
                    return 0.0;
                }
                world.sensing().smoke(frame.point(frame.turn(part.mount.position)))
            }),
            // Filled from the exhaust buffer after its fluid exchange.
            held: 0.0,
            damaged: hurt(&self.damaged.jet_parts, index) != 0,
            ..PartInput::default()
        };
        let frame = place.map_or(&NOWHERE, |(frame, _)| frame);
        let chain = &mut self.jets[j.chain as usize];
        let mut tap = Tap { grid: &mut self.power, slot: j.electric };
        // A chamber's and an exhaust's buffer of jet fuel is filled from
        // its connection every tick, infinite fuel or not (0x140266CA8,
        // 0x1402655B6); a chamber keeps only jet fuel in it, an exhaust
        // loses a thousandth of everything else a tick.
        let kind = chain.params[j.part as usize].kind;
        let fuelled = matches!(kind, crate::flight::attributes::JET_CHAMBER | crate::flight::attributes::JET_EXHAUST);
        let mut buffer = j.buffer;
        if fuelled {
            if let Some(slot) = self.fluids.slots.get_mut(j.fuel as usize) {
                if let Some(island) = self.fluids.islands.get_mut(slot.island as usize) {
                    crate::fluid::to_volume(slot, island, &mut buffer, crate::flight::jet::FUEL_PULL, 1.0, false, false, crate::fluid::ALL);
                }
            }
            if kind == crate::flight::attributes::JET_EXHAUST {
                let mut trash = crate::fluid::Volume::empty(20.0);
                engine::purge(&mut buffer, &mut trash, crate::fluid::JET_FUEL, crate::flight::jet::PURGE);
            }
        }
        input.held = buffer.total;
        let fuel = match kind {
            crate::flight::attributes::JET_CHAMBER if !self.rules.infinite_fuel => Some(&mut buffer.vol[crate::fluid::JET_FUEL]),
            crate::flight::attributes::JET_EXHAUST if buffer.total.min(0.001) > 0.0 => Some(&mut buffer.vol[crate::fluid::JET_FUEL]),
            _ => None,
        };
        let pushed = chain.tick(j.part as usize, &input, frame, fuel, Some(&mut self.net.slots[j.slot as usize]), &mut tap);
        if kind == crate::flight::attributes::JET_CHAMBER {
            let jet_fuel = buffer.vol[crate::fluid::JET_FUEL];
            buffer.vol = [0.0; crate::fluid::FLUIDS];
            buffer.vol[crate::fluid::JET_FUEL] = jet_fuel;
            buffer.recount();
        }
        self.jet_parts[index as usize].buffer = buffer;
        let part = &mut chain.parts[j.part as usize];
        let struck = std::mem::take(&mut part.struck);
        // A turbine's electricity goes straight into its slot's store in
        // its own tick, when it made some (0x140266983..0x14026699A).
        if chain.params[j.part as usize].kind == crate::flight::attributes::JET_TURBINE && part.generated > 0.0 {
            self.power.add(j.electric, part.generated);
        }
        let out = j.outputs as usize;
        numbers[out..out + 3].copy_from_slice(&part.outputs);
        let rps = part.rps;
        // What blows up (`sub_1402B8DC0`): a chamber that turns too fast,
        // which damages the whole engine (line 1513), and an exhaust that
        // is damaged by 2 or more (line 1061). Each once, until it is
        // repaired; the explosion itself is only seen, and every client
        // makes its own.
        let bursts = !j.fire
            && self.rules.engine_overheating
            && self.rules.vehicle_damage
            && match kind {
                crate::flight::attributes::JET_CHAMBER => rps > crate::flight::jet::CHAMBER_BURSTS,
                crate::flight::attributes::JET_EXHAUST => hurt(&self.damaged.jet_parts, index) >= 2,
                _ => false,
            };
        if bursts {
            self.jet_parts[index as usize].fire = true;
            self.jets_struck = true;
        }
        if struck || (bursts && kind == crate::flight::attributes::JET_CHAMBER) {
            self.strike_jet(index);
        }
        self.add_pushes(j.body, pushed.map(thrusting));
    }

    /// A rocket part's tick (`sub_140349C40`): a nozzle burns its island,
    /// every part of an island weighs with the fuel left in it, fins
    /// push against the air, a liquid engine burns with the space DLC.
    pub fn rocket<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], composites: &[Composite], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let space_dlc = self.rules.space_dlc;
        let damaged = hurt(&self.damaged.rockets, index) != 0;
        let r = &mut self.rockets[index as usize];
        let frame = place.map_or(&NOWHERE, |(frame, _)| frame);
        let at = frame.point(frame.turn(r.position));
        // (Only the fins ask it, and only how wet they are.)
        let height = place.filter(|(_, world)| r.fins.is_some() && !world.dry(at)).map_or(f32::INFINITY, |(_, world)| (at[1] - world.water(at[0], at[2])) as f32);
        let air = place.map_or([0.0; 3], |(frame, world)| wind(world, frame));
        let mut pushed: [Option<Push>; 3] = [None; 3];
        match &mut r.kind {
            RocketKind::Nozzle { params, state, seed } => {
                if let (true, Some(island)) = (*seed, r.island) {
                    let island = &mut self.islands[island as usize];
                    pushed[0] = rocket::nozzle(params, state, bools[r.trigger as usize], r.inside, island, frame, space_dlc);
                    numbers[r.output as usize] = state.fuel_remaining;
                }
            }
            RocketKind::Liquid { params, state, tanks, pipes } => {
                let i = r.inputs as usize;
                let inputs = [numbers[i], numbers[i + 1], numbers[i + 2]];
                if space_dlc {
                    // Its tanks fill from their connections, nothing goes
                    // back (`sub_1402015F0(.., -10, 1, no_back 1, ..)`,
                    // 0x14034A5EA / 0x14034A65C).
                    for (tank, pipe) in tanks.iter_mut().zip(*pipes) {
                        let Some(slot) = self.fluids.slots.get_mut(pipe as usize) else { continue };
                        if let Some(island) = self.fluids.islands.get_mut(slot.island as usize) {
                            crate::fluid::to_volume(slot, island, tank, -10.0, 1.0, true, false, crate::fluid::ALL);
                        }
                    }
                    let [oxygen, hydrogen] = tanks;
                    let mut held = [oxygen.vol[crate::fluid::OXYGEN], hydrogen.vol[crate::fluid::HYDROGEN]];
                    pushed[0] = rocket::liquid(params, state, bools[r.trigger as usize], inputs, Some(&mut held), self.rules.infinite_fuel, damaged, frame, space_dlc);
                    // What it burnt leaves the totals too, the flow itself
                    // taken off (0x14034A77C: H2 total - 2f; 0x14034A79C:
                    // O2 total - f).
                    let f = state.burnt;
                    oxygen.vol[crate::fluid::OXYGEN] = held[0];
                    hydrogen.vol[crate::fluid::HYDROGEN] = held[1];
                    if f != 0.0 {
                        hydrogen.total -= f + f;
                        oxygen.total -= f;
                    }
                }
            }
            RocketKind::Body => {}
        }
        if let Some(island) = r.island {
            let island = &mut self.islands[island as usize];
            // A damaged member dumps fuel (1.15.27 0x14034C20D: damage above
            // 0 and fuel left), before the fins and the weight.
            if damaged && island.fuel_burned < island.fuel_capacity {
                island.spill(r.size[0], r.size[1]);
            }
            pushed[1] = rocket::fuel_weight(island, r.voxels, at[1], r.centre, frame);
        }
        if let Some((params, state)) = &mut r.fins {
            let channels = composites[r.composite as usize].numbers;
            let mut tap = Tap { grid: &mut self.power, slot: r.electric };
            pushed[2] = rocket::fins(params, state, [channels[0], channels[1]], damaged, frame, height, air, r.inside, &mut tap);
        }
        let body = r.body;
        self.add_pushes(body, pushed.into_iter().flatten());
    }

    /// Fluid through a joint or a winch, no head, open, both ways: the step
    /// B of the half that has the pipe, at its turn among the components
    /// (class 7: `sub_14026B300`, vt+856, 0x14026B51F; v1.15.33
    /// `sub_1402BFB90`, vt+840). What it asks for is granted by the next
    /// tick's solve.
    pub fn pass_fluid(&mut self, [a, b]: [u32; 2]) {
        if self.ticked {
            crate::fluid::between(&mut self.fluids.slots, &mut self.fluids.islands, a, b, 0.0, 1.0, false, crate::fluid::ALL);
        }
    }

    /// The step B of a joint with a pump (`sub_1402BFB90`): what its volume
    /// holds over its room goes into its pipe. More goes than is over
    /// (up to 1.7 times it): the swivel under it, which has the same room
    /// to look at, fills that up only if its turn comes later.
    fn press_jack(&mut self, joint: u32) {
        use crate::steam::Pipes;
        for jack in self.jacks.iter_mut().filter(|j| j.joint == joint) {
            let mut pipes = crate::fluid::net::SteamPipes::new(&mut self.fluids);
            if !pipes.joined(jack.slot) {
                continue;
            }
            let room = jack.room();
            jack.volume.cap = room;
            let over = crate::fluid::bounded(jack.volume.total - room, 0.0, 1.0);
            pipes.to_volume(jack.slot, &mut jack.volume, jack.pressure, over, false, true, crate::fluid::ALL);
        }
    }

    /// A joint's tick (`sub_14026B540`): what its motor is to be told,
    /// from its inputs and where it is, and what its output gives; before
    /// it the fluid it passes or pumps.
    pub fn joint(&mut self, index: u32, bools: &[bool], numbers: &mut [f32]) {
        if !self.ticked {
            return;
        }
        if let Some(pipe) = self.joints[index as usize].pipe {
            self.pass_fluid(pipe);
        }
        self.press_jack(index);
        let j = &mut self.joints[index as usize];
        let [down, up] = j.bools.map(|b| bools[b as usize]);
        let tick = joint::tick(&j.params, &mut j.state, numbers[j.input as usize], down, up, self.power.level(j.electric));
        j.wake |= tick.wake;
        // What its motor asks of its electric slot, after the motor was
        // told (0x14026BAE4, 0x14026BF11).
        if tick.draw > 0.0 {
            self.power.consume(j.electric, tick.draw);
        }
        if j.has_output && (matches!(j.params.mode, joint::Mode::Velocity | joint::Mode::Position) || j.params.motion == joint::Motion::Slider) {
            numbers[j.output as usize] = j.state.output;
        }
    }

    /// A seat's tick (`sub_14025A680`): what was fed into it becomes its
    /// outputs.
    pub fn seat(&mut self, index: u32, bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite]) {
        if !self.ticked {
            return;
        }
        let s = &mut self.seats[index as usize];
        // Only an undamaged seat works its axes (vt+856 `sub_140259FE0`).
        if hurt(&self.damaged.seats, index) == 0 {
            seat::tick(&s.params, &mut s.state, s.occupied);
            self.fluids.breathe_in(s.pipe, &mut s.air);
        }
        let (n, b) = (s.numbers as usize, s.bools as usize);
        numbers[n..n + 2].copy_from_slice(&s.state.look);
        numbers[n + 2..n + 10].copy_from_slice(&s.state.output);
        bools[b] = s.state.seated;
        bools[b + 1] = s.state.trigger;
        for (key, value) in bools[b + 2..b + 2 + seat::HOTKEYS].iter_mut().enumerate() {
            *value = s.state.hotkeys >> key & 1 != 0;
        }
        let out = &mut composites[s.composite as usize];
        out.bools = s.state.composite();
        out.numbers[..8].copy_from_slice(&s.state.output);
        out.numbers[8..10].copy_from_slice(&s.state.look);
    }

    /// A motor's tick (`sub_1403132A0`), or a generator's: a weight on
    /// its island that takes a share of the speed, and makes of it
    /// electricity, as much a tick as its "Output" says times 60.
    pub fn motor(&mut self, index: u32, numbers: &mut [f32]) {
        if !self.ticked {
            return;
        }
        let damaged = hurt(&self.damaged.motors, index) != 0;
        let m = &mut self.motors[index as usize];
        let slot = &mut self.net.slots[m.slot as usize];
        if m.generator {
            let rps = slot.exchange(m.params.max_force, m.state.rotations_per_second);
            let (charge, rps) = power::generate(m.params.magnitude * m.params.max_force * 0.1, rps, damaged);
            m.state.rotations_per_second = rps;
            numbers[m.output as usize] = charge * 60.0;
            self.power.add(m.electric, charge);
        } else {
            motor::tick(&m.params, &mut m.state, numbers[m.axis as usize], damaged, slot, &mut Tap { grid: &mut self.power, slot: m.electric });
        }
    }

    /// The tick of a battery, breaker, relay, solar panel or diode
    /// (`sub_1403132A0`, types 2 to 6).
    pub fn cell<W: Surroundings>(&mut self, index: u32, bools: &mut [bool], numbers: &mut [f32], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked && !self.power_only {
            return;
        }
        let c = &mut self.cells[index as usize];
        match c.kind {
            2 => {
                let Some(slot) = self.power.slots.get_mut(c.a as usize) else { return };
                if self.fixed {
                    slot.p_charge = 1.0;
                }
                if c.damaged {
                    slot.p_charge = 0.0;
                    slot.p_capacity = 0.0;
                    numbers[c.output as usize] = 0.0;
                    return;
                }
                slot.p_capacity = c.capacity;
                // The ten units it lent this tick are not shown; what is no
                // number shows 0 (`> 0` then `>= 1`, 0x1403137F9).
                let cap = c.capacity;
                let shown = slot.p_charge / ((cap - power::SHARE) / cap);
                numbers[c.output as usize] = if shown > 0.0 { shown.min(1.0) } else { 0.0 };
            }
            // A breaker: a press (`input_button` `+684` on, its last
            // `+685` off) turns its `bool_axis` slot over, which a link
            // may set as well; that slot joins its two sides as a relay
            // (0x140313834..0x14031396C, 0x1403139AA); damaged, it
            // stays.
            3 => {
                if !c.damaged {
                    let state = &mut bools[c.input as usize];
                    if c.pressed && !c.edge {
                        *state = !*state;
                    }
                    c.edge = c.pressed;
                    c.closed = *state;
                    self.power.relay(c.a, c.b, c.closed);
                }
            }
            4 => {
                if !c.damaged {
                    c.closed = bools[c.input as usize];
                    self.power.relay(c.a, c.b, c.closed);
                }
            }
            // A solar panel: the sun of the world's clock (the fraction of
            // the day, 0x140313C46), the weather at the body's centre of mass
            // (`a5+15`, 0x140313D2C) and the planets' shadow at the part
            // (`sub_1401D66A0`, `sub_1401D6BF0`, 0x140313C7A..0x140313CC0).
            5 => {
                if c.damaged {
                    return;
                }
                let world = place.map_or(&crate::logic::sensor::Quiet as &dyn crate::logic::sensor::Sensing, |(_, world)| world.sensing());
                let frame = place.map_or(&NOWHERE, |(frame, _)| frame);
                let clock = world.clock();
                let day = clock.time_of_day as f32 / clock.day_ticks.max(1) as f32;
                let at = frame.point(frame.mass_point());
                let weather = crate::logic::sensor::weather(world.weather_here(at[0], at[2]), at[1]);
                let sun = power::sun(day);
                let shade = power::shade(frame.point(frame.turn(c.position)), sun);
                let made = power::solar(c.voxels, frame.turn(c.facing), sun, weather.rain, weather.fog, shade);
                if made > 0.0 {
                    self.power.add(c.a, made);
                }
            }
            6 => {
                if !c.damaged {
                    self.power.diode(c.a, c.b);
                }
            }
            _ => {}
        }
    }

    /// A part of a modular engine's tick (`sub_14035BD80`). The air
    /// around its manifold group is looked at from the part in its first
    /// tick and every 16 ticks of the world's clock.
    pub fn module<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], composites: &mut [Composite], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let world = place.map_or(&crate::logic::sensor::Quiet as &dyn crate::logic::sensor::Sensing, |(_, world)| world.sensing());
        if !self.looked_around || world.clock().elapsed % engine::AMBIENT_PERIOD == 0 {
            let frame = place.map_or(&NOWHERE, |(frame, _)| frame);
            let at = frame.point(frame.turn(self.modular.modules[index as usize].position));
            self.modular.look_around(index, ambient(world, at));
        }
        let pipes = Some((&mut self.fluids.slots[..], &mut self.fluids.islands[..]));
        self.modular.tick_with(index, bools, numbers, composites, &mut self.net, &mut self.power,
            pipes, self.rules.infinite_fuel, self.rules.engine_overheating && self.rules.vehicle_damage);
    }

    /// A fluid part's tick (`crate::fluid::net::Fluids::tick`). Whether an
    /// output changed. What its tanks weigh goes to the world through
    /// [`crate::fluid::net::Fluids::weights`].
    pub fn fluid<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], composites: &mut [Composite], place: Option<(&BodyFrame, &W)>) -> bool {
        if !self.ticked {
            return false;
        }
        let space_dlc = self.rules.space_dlc;
        self.fluids.tick_with_rules(index, bools, numbers, composites, &mut self.power, &mut self.net, space_dlc, self.rules.infinite_fuel, place)
    }

    /// An engine's tick (`sub_14025F950`): its speed and temperature
    /// out. The air around it is looked at in its first tick and then
    /// every 16 ticks of the world's clock, as the original refreshes it.
    pub fn engine<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &mut [f32], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let e = &mut self.engines[index as usize];
        let world = place.map_or(&crate::logic::sensor::Quiet as &dyn crate::logic::sensor::Sensing, |(_, world)| world.sensing());
        // The air is looked at only when the clock's low four bits are 0
        // (0x140260DBA); until then the engine drifts toward the 20
        // degrees it was built with.
        let ambient = (world.clock().elapsed % engine::AMBIENT_PERIOD == 0).then(|| {
            let frame = place.map_or(&NOWHERE, |(frame, _)| frame);
            let room = self.fluids.compartments.get(e.compartment as usize).map(|room| (e.compartment, room.v.temp));
            world.ambient(frame.point(frame.turn(e.position)), room)
        });
        // The misfire goes by the EMP counter of its electric slot.
        e.state.damage = self.power.slots.get(e.electric as usize).map_or(0, |s| s.emp as u32);
        // "RPS" is written before the starter and the speed law move the
        // speed (0x14026124F): the speed the tick began with.
        let rps_before = e.state.rps;
        let slot = &mut self.net.slots[e.slot as usize];
        let mut tap = Tap { grid: &mut self.power, slot: e.electric };
        let mut pipes = engine::Pipes { slots: &mut self.fluids.slots, islands: &mut self.fluids.islands, at: e.pipes };
        engine::tick(&e.params, &mut e.state, numbers[e.axis as usize], bools[e.starter as usize], ambient, &self.rules, slot, &mut tap, &mut pipes);
        numbers[e.rps_out as usize] = rps_before;
        numbers[e.temperature_out as usize] = e.state.temperature;
    }

    /// A wheel's tick (`sub_1402BD050`): rays, springs, traction, and its
    /// island. Without a `place` it turns in the air.
    pub fn wheel<W: Surroundings>(&mut self, index: u32, bools: &[bool], numbers: &[f32], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let w = &mut self.wheels[index as usize];
        let input = WheelInput {
            brake: bools[w.brake as usize],
            variable_brake: numbers[w.variable_brake as usize],
            steering: numbers[w.steering as usize],
            damaged: hurt(&self.damaged.wheels, index) != 0,
        };
        let slot = &mut self.net.slots[w.slot as usize];
        let Some((frame, world)) = place else {
            wheel::tick(&w.params, &mut w.state, &input, &NOWHERE, None, slot);
            return;
        };
        let met = wheel::rays(&w.params, frame).and_then(|rays| {
            let down = world.ray(rays.from, rays.down, rays.length);
            let plumb = rays.plumb.filter(|plumb| *plumb != rays.down).and_then(|plumb| world.ray(rays.from, plumb, rays.length));
            wheel::nearer(down, plumb)
        });
        let forces = wheel::tick(&w.params, &mut w.state, &input, frame, met.as_ref(), slot);
        self.pushes.extend_from_slice(forces.on_body());
        self.push_bodies.extend(std::iter::repeat(w.body).take(forces.on_body().len()));
        if let Some(contact) = met.filter(|c| c.mass > 0.0) {
            self.ground_pushes.extend(forces.on_ground().iter().map(|push| (contact.ground, *push)));
        }
    }

    /// A propeller's part of step B (`sub_140252240`): its pitch input,
    /// and how fast the water meets it.
    pub fn propeller<W: Surroundings>(&mut self, index: u32, numbers: &[f32], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let p = &mut self.propellers[index as usize];
        // A folded one keeps its inputs and inflow as they were (step C
        // returns first, 0x140252E7C; step B skips, `read_aero.md` 4.1).
        if p.state.folded {
            return;
        }
        // Its pitch input, or without one its third number input
        // (`sub_140252E50` 0x140253016..0x14025304A), bounded as the
        // original bounds it.
        let pitch = p.pitch.unwrap_or(p.inputs + 2);
        p.state.collective = super::bounded(numbers[pitch as usize], -1.0, 1.0);
        match place {
            Some((frame, world)) => propeller::inflow(&p.params, &mut p.state, frame, wind(world, frame)),
            None => p.state.inflow = 0.0,
        }
    }

    /// A rudder's tick (`sub_1402F2810`).
    pub fn rudder<W: Surroundings>(&mut self, index: u32, numbers: &[f32], place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let damaged = hurt(&self.damaged.rudders, index) != 0;
        let r = &mut self.rudders[index as usize];
        let input = numbers[r.input as usize];
        // Its own push, a keel's, the air's: in that order, without a list
        // made for them (a vehicle may have thousands of rudders).
        let (pushed, keel, in_air) = match place {
            Some((frame, world)) => {
                let at = rudder::place(&r.params, frame);
                // Of the height only how wet the plate is matters, and a
                // vehicle may have thousands of them.
                let height = if world.dry(at) { f32::INFINITY } else { (at[1] - world.water(at[0], at[2])) as f32 };
                let pushed = rudder::tick(&r.params, &mut r.state, input, damaged, frame, height, r.inside, &mut Tap { grid: &mut self.power, slot: r.electric });
                // A keel's weight and couple, in the same tick.
                let keel = rudder::keel(&r.params, &mut r.state, frame, height, r.inside);
                // The same plate in the air (`flight.md`, 3.1): the water's
                // part of that formula is the rudder's above. It is turned
                // as the rudder's tick turned it, which took the input and
                // drew for it - once, as the original does (0x1402F290B).
                r.air_state = SurfaceState { input_rotation: r.state.input_rotation, rotation: r.state.rotation };
                let in_air = surface::forces(&r.air, &r.air_state, frame, height, wind(world, frame), r.inside).air;
                let in_air = in_air.filter(|_| !crate::space::backend::off(crate::space::backend::OFF_AIR_PLATE));
                if crate::space::backend::off(crate::space::backend::TRACE_PLATES) {
                    let size = |p: &Option<Push>| p.map_or(0.0, |p| crate::drive::length(p.force));
                    crate::space::backend::trace(&format!("plate {index}: at {:.2?} height {height:.2} water {:.0} keel {} air {:.0}", at, size(&pushed), keel.len(), size(&in_air)));
                }
                (pushed, keel, in_air)
            }
            None => (rudder::tick(&r.params, &mut r.state, input, damaged, &NOWHERE, f32::INFINITY, r.inside, &mut Tap { grid: &mut self.power, slot: r.electric }), Vec::new(), None),
        };
        let body = r.body;
        self.add_pushes(body, pushed.into_iter().chain(keel).chain(in_air));
    }

    /// The tick of a clutch, gearbox or torque meter (`sub_14030D950`).
    pub fn gear(&mut self, index: u32, bools: &[bool], numbers: &mut [f32]) {
        if !self.ticked {
            return;
        }
        let g = self.gears[index as usize];
        let damaged = hurt(&self.damaged.gears, index) != 0;
        let [a, b] = g.slots.map(|slot| slot as usize);
        // Damaged, any kind lets go of both its slots (`comp+568` and the
        // partner's `+64` set to 0) and does nothing else
        // (`sub_14030D950`, the test of `comp+8` before the kinds): what
        // it last proposed to its island stays there. The original's, kept:
        // a broken crank keeps its shaft turning for good, which players
        // build on.
        if damaged {
            for s in [a, b] {
                if let Some(slot) = self.net.slots.get_mut(s) {
                    slot.factor = 0.0;
                }
            }
            return;
        }
        // A gearbox and a meter (any kind but the clutch and the crank)
        // pass all of their torque: both slots' factor is 1 every tick
        // (`comp+568` and the partner's `+64`, 0x14030D9B2..0x14030D9C8).
        if g.kind != 0 && g.kind != 3 {
            for s in [a, b] {
                if let Some(slot) = self.net.slots.get_mut(s) {
                    slot.factor = 1.0;
                }
            }
        }
        match g.kind {
            0 => {
                // It draws for moving: `|old - c * min(1, p / 0.01)| *
                // 0.001` (`sub_14030D950` 0x14030DE9E).
                let (input, power) = (numbers[g.input as usize], self.power.level(g.electric));
                let moving = (self.net.slots[a].factor - torque::clutch_reach(input, power)).abs() * 0.001;
                self.power.consume(g.electric, moving);
                let hold = torque::clutch(input, power, damaged);
                self.net.slots[a].factor = hold;
                self.net.slots[b].factor = hold;
            }
            // Powered, it takes the ratio of its gear when that is farther
            // than 0.001 from the one it has, and draws 0.001 for it
            // (`sub_14030D950` 0x14030DC0F, 0x14030DC44).
            1 => {
                let ratio = torque::gearbox(bools[g.shift as usize], g.gears, self.power.level(g.electric), damaged);
                if let Some(ratio) = ratio.filter(|r| (self.net.slots[a].ratio - r).abs() > torque::GEAR_TOLERANCE) {
                    self.net.set_ratio(a, b, ratio);
                    self.power.consume(g.electric, torque::GEAR_CHANGE_DRAW);
                }
            }
            // The meter reads its first slot's island itself, `I+0` and
            // `I+8`, when the slot has one (`slot+32`); otherwise its
            // outputs stay as they were (0x14030DB63..0x14030DB7E). Read
            // again [D] 2026-11-18.
            2 => {
                if let Some(island) = self.net.islands.get(self.net.slots[a].island as usize) {
                    numbers[g.outputs as usize] = island.rps;
                    numbers[g.outputs as usize + 1] = island.effective;
                }
            }
            // A crank (`super::crank`); its slot's factor is left as it is.
            3 => {
                let gear = &mut self.gears[index as usize];
                gear.crank.tick(&mut self.net.slots[a], gear.weight);
            }
            _ => {}
        }
    }

    /// A reaction wheel's tick (`sub_1402C57D0`): a couple about its y by
    /// its "Rotation", with the space DLC and electricity. It draws 0.001
    /// every tick before anything else is looked at (0x1402C580E), so it
    /// runs in a tick of electricity only as well; then its input is 0 or
    /// there is no DLC, and it pushes nothing.
    /// So does a damaged one (`sub_140319A20` of v1.15.33).
    pub fn stabilizer<W: Surroundings>(&mut self, index: u32, numbers: &[f32], damaged: bool, place: Option<(&BodyFrame, &W)>) {
        if !self.ticked && !self.power_only {
            return;
        }
        let w = self.stabilizers[index as usize];
        let frame = place.map_or(&NOWHERE, |(frame, _)| frame);
        let mut tap = Tap { grid: &mut self.power, slot: w.electric };
        let pushed = gyro::reaction_wheel(&w.params, numbers[w.input as usize], damaged, frame, self.rules.space_dlc, &mut tap);
        if place.is_some() {
            self.add_pushes(w.body, pushed.into_iter().flatten());
        }
    }

    /// A parachute's tick (`sub_1402579E0`, step B); in no world it is
    /// still air. A damaged one is not deployed, whatever its input
    /// (`sub_1402ABEE0` of v1.15.33, line 88).
    pub fn parachute<W: Surroundings>(&mut self, index: u32, bools: &[bool], damaged: bool, place: Option<(&BodyFrame, &W)>) {
        if !self.ticked {
            return;
        }
        let p = &mut self.parachutes[index as usize];
        let deploy = bools[p.input as usize];
        let (frame, air) = match place {
            Some((frame, world)) => (frame, wind(world, frame)),
            None => (&NOWHERE, [0.0; 3]),
        };
        let pushed = crate::flight::parachute::tick(&p.params, &mut p.state, deploy, damaged, frame, air);
        let body = p.body;
        if place.is_some() {
            self.add_pushes(body, pushed);
        }
    }
}

/// The temperature of the air (or the sea, below its surface) at a point
/// (`sub_140224EA0`; `read_drive_logic.md` 3.2): the weather's and the
/// fires' near, as the temperature sensor reads it.
pub fn ambient(world: &dyn crate::logic::sensor::Sensing, at: [f64; 3]) -> f32 {
    world.ambient(at, None)
}

/// The frame of a vehicle's body, by its place in the vehicle's document,
/// among the frames whoever ticks the vehicle gives: one for each body,
/// or a single one that all bodies share (a vehicle simulated as one
/// rigid body). Every part counts its place from the origin of the
/// vehicle's grid, so a body's frame is where that origin is as the body
/// carries it.
pub fn frame(frames: &[BodyFrame], body: u32) -> &BodyFrame {
    frames.get(body as usize).unwrap_or(&frames[0])
}

/// A thrust that pushes keeps its body awake: a hovering helicopter, or a
/// plane gliding slower than the world's threshold of rest, is not put to
/// sleep while its rotor, jet or rocket works (`Wake::Always`).
fn thrusting(push: Push) -> Push {
    if push.force != [0.0; 3] {
        Push { wake: Wake::Always, ..push }
    } else {
        push
    }
}

/// A body for a part of a vehicle that is in no world: at rest, weighing
/// nothing, so that nothing pushes.
const NOWHERE: BodyFrame =
    BodyFrame { centre: [0.0; 3], axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], velocity: [0.0; 3], spin: [0.0; 3], mass: 0.0, body_mass: 0.0, gravity: 10.0, carried: false, waters: crate::drive::Waters::Patch, mass_centre: [0.0; 3] };

/// A torque slot as a vehicle's state has it after its first four bytes:
/// `mass`, `demand`, `flow`, `factor`, `ratio`.
pub fn write_slot(state: &mut [u8], at: usize, slot: &Slot) {
    for (i, value) in [slot.mass, slot.demand, slot.flow, slot.factor, slot.ratio].into_iter().enumerate() {
        state[at + 4 + 4 * i..at + 8 + 4 * i].copy_from_slice(&value.to_le_bytes());
    }
}

/// The other way about: the slot as a state has it.
pub fn read_slot(state: &[u8], at: usize, slot: Option<&mut Slot>) {
    let (Some(slot), Some(place)) = (slot, state.get(at + 4..at + 24)) else { return };
    let value = |i: usize| crate::state::f32_at(place, 4 * i);
    (slot.mass, slot.demand, slot.flow, slot.factor, slot.ratio) = (value(0), value(1), value(2), value(3), value(4));
}
