//! The parts of a vehicle that are bodies of their own in the world beside
//! the vehicle's: the older wheels ([`crate::drive::disc`]), the leaves of
//! doors ([`crate::door`]) and the ropes of winches ([`crate::rope`]).
//!
//! Here is what the vehicle's logic has of them - their slots, what each
//! tick makes of their inputs, their state - and, for whoever puts the
//! vehicle into a world, what each is ([`Moving::discs`],
//! [`Moving::doors`], [`Moving::winches`]: the body of the document each
//! hangs on, and where), what its joint is to be told after a tick
//! (`state.command`) and where the world's read-back goes
//! (`state.reading`).
//!
//! None of them has an element of its own in message 18: the entry at +816
//! of their classes' tables (class 4 0x1409909C0, 13 0x14094C4B8, 29
//! 0x1409996F8, 50 / 51 0x1409AA928 / 0x1409AA2F0, 20 0x14097D8E0) is the
//! common `sub_1400BD8E0`, which says no (read in IDA for this).

use crate::hash::HashMap;

use super::{COMPOSITE, NUMBER, ON_OFF};
use crate::blueprint::{ComponentPlan, DriveSettings};
use crate::definition::ComponentDefinition;
use crate::door;
use crate::drive::disc::{self, CLASS_WHEEL};
use crate::drive::power::Grid;
use crate::drive::ski::{self, CLASS_SKI};
use crate::drive::torque::Net;
use crate::rope;

/// Which part, by its place in its list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Which {
    Disc(u32),
    Door(u32),
    Winch(u32),
    Ski(u32),
}

/// A class-4 wheel: its inputs ("Brake", "Variable Brake", "Steering") and
/// torque slot, the body it is on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Disc {
    pub params: disc::Params,
    pub state: disc::State,
    pub body: u32,
    pub brake: u32,
    pub variable: u32,
    pub steering: u32,
    pub slot: u32,
    /// Whether it was damaged when it ticked last.
    pub damaged: bool,
}

/// A door with a leaf: its input ("Open/Close" or "Lock") and electric
/// slot, the body and component it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Door {
    pub params: door::Params,
    pub state: door::State,
    pub body: u32,
    pub component: u32,
    pub input: u32,
    pub electric: u32,
    /// Whether it was damaged when it ticked last.
    pub damaged: bool,
    /// A dock door's (class 29) other slots and what it keeps of them.
    pub dock: Option<Dock>,
}

/// What a dock door (class 29) has beside its leaf: the slots its bind
/// `sub_1402EB3E0` takes (in its order: "Open/Close" is [`Door::input`];
/// "Magnet Toggle" `+800`, "Connected" `+832`, "On/Off Sent" `+888`,
/// "On/Off Received" `+920`, "Number Sent" `+976`, "Number Received"
/// `+1008`, the composite in `+1064` and out `+1224`), `is_attract`
/// (`+1392`) and whether it is docked to another (`+768`, the partner the
/// world pairs it with).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Dock {
    pub attract: u32,
    pub connected: u32,
    pub bool_in: u32,
    pub bool_out: u32,
    pub number_in: u32,
    pub number_out: u32,
    pub composite_in: u32,
    pub composite_out: u32,
    pub is_attract: bool,
    pub partner: bool,
    /// What the world's scan (`sub_14045B0D0`), its pull (step C
    /// `sub_1402ED360`) and the connection (`sub_1402EE020`) read of the
    /// component and its definition: its voxel, rotation (rows the axes,
    /// `comp+48`) and mirror bits; `magnet_offset` (`def+3664`),
    /// `magnet_force` (`+3676`), `connector_axis` (`+3680`) and
    /// `connector_up` (`+3692`); which definition it is (the scan pairs
    /// docks of one definition only: `**(def) == **(def)`); and whether its
    /// door object is square (`side_dist == up_dist` of `+752`, which a
    /// quarter-turned connection asks of both).
    pub voxel: [i32; 3],
    pub rotation: [i32; 9],
    pub mirror: u8,
    pub offset: [f32; 3],
    pub magnet_force: f32,
    pub axis: [f32; 3],
    pub up: [f32; 3],
    pub definition: u64,
    pub square: bool,
}

/// What a dock door draws each tick while its leaf is between a tenth and
/// nine tenths open (`sub_1402ECDD0`, 0x1402ED001): `door::MOVING_DRAW`,
/// drawn by `door::draw` as for every door driven by its input.
pub const DOCK_DRAW: f32 = door::MOVING_DRAW;

impl Door {
    /// How far it is open, 0 shut to 1 open.
    pub fn share(&self) -> f32 {
        self.params.share(self.state.reading)
    }

    /// Whether it lets water through, as the original tells its hull.
    pub fn open_to_water(&self) -> bool {
        door::open_to_water(&self.params, &self.state)
    }
}

/// A winch whose two halves are on two bodies: its "Up" and "Down"
/// inputs, "Length" output, electric slot; which of the vehicle's joints
/// ([`crate::joint::pairs`]) it is, and the bodies of its two halves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Winch {
    pub params: rope::Params,
    pub state: rope::State,
    pub pair: u32,
    pub bodies: [u32; 2],
    pub up: u32,
    pub down: u32,
    pub output: u32,
    pub electric: u32,
    /// Its fluid connection and its hook's, when both are there: it passes
    /// fluid between them (`sub_1402F6530`).
    pub pipe: Option<[u32; 2]>,
}

/// A ski (class 40, [`crate::drive::ski`]): its "Steering" input, the body
/// and component it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ski {
    pub params: ski::Params,
    pub state: ski::State,
    pub body: u32,
    pub component: u32,
    pub input: u32,
}

/// A pressure plate (class 16, `logic_gate_type` 58): a sphere of its own
/// on a slider to its body, which a weight on it pushes in. Built by
/// `sub_1402D6BC0` (class 16 vt+736): a sphere (`sub_1400F5A50`) of
/// [`PLATE_RADIUS`] and [`PLATE_MASS`] in the groups [`PLATE_GROUPS`], at
/// `0.25 vp - com + R (0, 0.25 sy, 0)`, turned as the component; a slider
/// (`sub_1400F6FE0`, collisions between the two off) with frame A `[R T |
/// that point]` on the body and `[T | 0]` on the sphere, `T = Rz(pi/2)`,
/// times `Rz(pi)` when the definition copy is mirrored along y
/// (`sub_1400C9A70`) - it slides along the component's y, outward -;
/// linear limits [-0.2, 0] and angular [0, 0] (`sub_1400F8E30`,
/// `sub_1400F8EF0`), its motor on toward +10 m/s with the force
/// `pressure_sensor_resistance` (`comp+2304`, 100 when left out;
/// `sub_1400F8FB0`). The gate's tick reads the slider's place
/// ([`super::gate::Gate::plate`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plate {
    pub body: u32,
    /// Its gate, by its place in the logic's gates.
    pub gate: u32,
    pub voxel: [i32; 3],
    /// The component's rotation (`comp+48`).
    pub rotation: [f32; 9],
    pub mirror: u8,
    /// `pressure_sensor_resistance`: the motor's force, N.
    pub resistance: f32,
}

/// The pressure plate's sphere and slider (`sub_1402D6BC0`).
pub const PLATE_RADIUS: f64 = 0.125;
pub const PLATE_MASS: f64 = 1.0;
/// `sub_1400F5A50(.., 33, -1, ..)`.
pub const PLATE_GROUPS: (u32, u32) = (33, u32::MAX);
/// Its friction and damping are never set: Bullet's 0.5 and none
/// (`physics_overview.md` 1.2).
pub const PLATE_FRICTION: f64 = 0.5;
pub const PLATE_TRAVEL: [f32; 2] = [-0.2, 0.0];
/// The motor's speed, m/s (`0x41200000`).
pub const PLATE_SPEED: f32 = 10.0;
/// In more than this, it is pressed (case 0x3A).
pub const PLATE_PRESSED: f32 = -0.1;
/// `pressure_sensor_resistance` when the vehicle states none
/// (`sub_1402D5930`: `comp+2304 = 100.0`).
pub const PLATE_RESISTANCE: f32 = 100.0;

impl Plate {
    fn signs(&self) -> [f32; 3] {
        [1u8, 2, 4].map(|bit| if self.mirror & bit != 0 { -1.0 } else { 1.0 })
    }

    /// `R (0 sx, 0.25 sy, 0 sz)`, summed as the build sums it.
    pub fn offset(&self) -> [f32; 3] {
        let [sx, sy, sz] = self.signs();
        let (a, b, c) = (sx * 0.0, sy * 0.25, sz * 0.0);
        let r = &self.rotation;
        [0, 1, 2].map(|i| (r[3 + i] * b + r[i] * a) + r[6 + i] * c)
    }

    /// `0.25 vp - com`.
    pub fn place(&self, com: [f32; 3]) -> [f32; 3] {
        [0, 1, 2].map(|i| self.voxel[i] as f32 * 0.25 - com[i])
    }

    /// The sphere's middle from the piece's centre of mass (0x1402D6DBC:
    /// x and y summed in f64, z in f32).
    pub fn centre(&self, com: [f32; 3]) -> [f64; 3] {
        let (o, p) = (self.offset(), self.place(com));
        [f64::from(p[0]) + f64::from(o[0]), f64::from(p[1]) + f64::from(o[1]), f64::from(o[2] + p[2])]
    }

    /// The slider's origin on the piece (0x1402D7310: summed in f32).
    pub fn origin(&self, com: [f32; 3]) -> [f64; 3] {
        let (o, p) = (self.offset(), self.place(com));
        [0, 1, 2].map(|i| f64::from(o[i] + p[i]))
    }

    /// The slider's frame on the sphere: `Rz(pi/2)`, times `Rz(pi)` for a
    /// copy mirrored along y.
    pub fn frame_b(&self) -> crate::drive::ski::M3 {
        let turn = |a: f32| {
            let (s, c) = (a.sin(), a.cos());
            [c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0]
        };
        let quarter = turn(std::f32::consts::FRAC_PI_2);
        if self.mirror & 2 == 0 {
            return quarter;
        }
        // `sub_1400C9A70(a, b)`: `a = a b`.
        crate::drive::ski::mul(&quarter, &turn(std::f32::consts::PI))
    }

    /// The slider's frame on the piece: `R` times that.
    pub fn frame_a(&self) -> crate::drive::ski::M3 {
        crate::drive::ski::mul(&self.rotation, &self.frame_b())
    }
}

/// The moving parts of a vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Moving {
    pub discs: Vec<Disc>,
    pub doors: Vec<Door>,
    pub winches: Vec<Winch>,
    pub skis: Vec<Ski>,
    pub plates: Vec<Plate>,
    /// The doors by the cells of their components, body by body.
    door_cells: HashMap<(u32, [i32; 3]), u32>,
    /// They ticked in the logic's last tick.
    ticked: bool,
}

/// The slots of a moving part's class, in the order its nodes are bound;
/// None for a class that is none. `winch_a` says that the component is
/// the "a" half of a winch with a partner.
pub fn slots(class: u32, winch_a: bool) -> Option<&'static [(bool, u32)]> {
    Some(match class {
        CLASS_WHEEL => &[(false, ON_OFF), (false, NUMBER), (false, NUMBER)],
        // `sub_1402EB3E0`: "Open/Close", "Magnet Toggle", "Connected",
        // "On/Off Sent", "On/Off Received", "Number Sent", "Number
        // Received", composite in, composite out ([`Dock`]).
        door::CLASS_DOCK => &[
            (false, ON_OFF),
            (false, ON_OFF),
            (true, ON_OFF),
            (false, ON_OFF),
            (true, ON_OFF),
            (false, NUMBER),
            (true, NUMBER),
            (false, COMPOSITE),
            (true, COMPOSITE),
        ],
        door::CLASS_DOOR | door::CLASS_MANUAL_HINGED | door::CLASS_MANUAL_SLIDING => &[(false, ON_OFF)],
        rope::CLASS_WINCH if winch_a => &[(false, ON_OFF), (false, ON_OFF), (true, NUMBER)],
        // "Steering" (`input_float`, `+808`).
        CLASS_SKI => &[(false, NUMBER)],
        _ => return None,
    })
}

impl Moving {
    pub fn is_empty(&self) -> bool {
        self.discs.is_empty() && self.doors.is_empty() && self.winches.is_empty() && self.skis.is_empty() && self.plates.is_empty()
    }

    /// The fluid connections a winch passes fluid between.
    pub fn winch_pipe(&self, which: Which) -> Option<[u32; 2]> {
        match which {
            Which::Winch(i) => self.winches[i as usize].pipe,
            _ => None,
        }
    }

    /// Takes a pressure plate in (`Logic::of`, for a class-16 component of
    /// `logic_gate_type` 58).
    pub fn add_plate(&mut self, plate: Plate) {
        self.plates.push(plate);
    }

    /// Takes a component in: `places` its slots' values as [`slots`] has
    /// them, `slot` its torque slot (a wheel's), `wire` its electric slot,
    /// `pair` (a winch's) its joint and the body of its other half. None
    /// for one that has nothing to move.
    #[allow(clippy::too_many_arguments)]
    pub fn add(
        &mut self,
        kind: &ComponentDefinition,
        body: u32,
        component: u32,
        plan: &ComponentPlan,
        other: Option<&ComponentPlan>,
        places: &[u32],
        settings: &DriveSettings,
        slot: u32,
        wire: u32,
        pair: Option<(u32, u32)>,
    ) -> Option<Which> {
        match kind.class {
            CLASS_WHEEL => {
                let params = disc::Params::of(kind, plan, settings.grip_factor.unwrap_or(1.0))?;
                self.discs.push(Disc { params, state: disc::State::default(), body, brake: places[0], variable: places[1], steering: places[2], slot, damaged: false });
                Some(Which::Disc(self.discs.len() as u32 - 1))
            }
            CLASS_SKI => {
                let params = ski::Params::of(kind, plan, settings.spring_factor);
                self.skis.push(Ski { params, state: ski::State::default(), body, component, input: places[0] });
                Some(Which::Ski(self.skis.len() as u32 - 1))
            }
            rope::CLASS_WINCH => {
                let (pair, other_body) = pair?;
                let other = other?;
                let frames = crate::joint::frames(kind, plan, other, crate::joint::Motion::Hinge);
                let anchors = frames.map(|f| f.origin.map(|v| v as f32));
                let speed = settings.input_velocity.unwrap_or(0.0);
                // `sub_1402F5B50`: `R (0, 0, 0.25)`, the third column of the
                // winch's turn.
                let r = plan.rotation;
                let out = [r[6], r[7], r[8]].map(|v| v as f32 * rope::ROPE_START);
                let params = rope::Params { anchors, length: kind.moving.cable_length, speed: if speed.is_finite() { speed } else { 0.0 }, out };
                self.winches.push(Winch {
                    params,
                    state: rope::State::default(),
                    pair,
                    bodies: [body, other_body],
                    up: places[0],
                    down: places[1],
                    output: places[2],
                    electric: wire,
                    pipe: None,
                });
                Some(Which::Winch(self.winches.len() as u32 - 1))
            }
            _ => {
                let params = door::Params::of(kind, plan)?;
                let index = self.doors.len() as u32;
                for voxel in &kind.voxels {
                    self.door_cells.entry((body, plan.place(voxel.position))).or_insert(index);
                }
                self.door_cells.entry((body, plan.position)).or_insert(index);
                // Built shut: at its lower stop (a flipped sliding door at
                // its upper one).
                let shut = if params.flipped { params.limits[1] } else { params.limits[0] };
                // Due at once, for its motor to be told to hold it shut.
                let state = door::State { reading: f64::from(shut), wake: true, ..door::State::default() };
                let dock = (kind.class == door::CLASS_DOCK && places.len() == 9).then(|| Dock {
                    voxel: plan.position,
                    rotation: plan.rotation,
                    mirror: plan.mirror,
                    offset: kind.connector.magnet_offset,
                    magnet_force: kind.connector.magnet_force,
                    axis: kind.connector.axis,
                    up: kind.connector.up,
                    definition: plan.definition.bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3)),
                    square: kind.door.side_dist == kind.door.up_dist,
                    attract: places[1],
                    connected: places[2],
                    bool_in: places[3],
                    bool_out: places[4],
                    number_in: places[5],
                    number_out: places[6],
                    composite_in: places[7],
                    composite_out: places[8],
                    ..Dock::default()
                });
                self.doors.push(Door { params, state, body, component, input: places[0], electric: wire, damaged: false, dock });
                Some(Which::Door(index))
            }
        }
    }

    /// Whether they have to tick now: `stir` (the vehicle moves), an input
    /// that changed, or a part still on its way. What damage makes of an
    /// input is as in [`Moving::tick`]; a change of it is the caller's to
    /// see.
    pub fn due(&self, stir: bool, bools: &[bool], numbers: &[f32]) -> bool {
        if self.is_empty() {
            return false;
        }
        stir || self.discs.iter().any(|d| {
            let input = if d.damaged { d.state.steering_rotation } else { numbers[d.steering as usize] };
            let steering = (input * d.params.steer).clamp(-1.0, 1.0);
            (bools[d.brake as usize] && !d.damaged) != d.state.is_on || (steering - d.state.steering_rotation).abs() > 1e-4 || disc::is_moving(&d.state)
        }) || self.doors.iter().any(|d| {
            d.state.wake
                || (d.params.drive == door::Drive::Input && (d.damaged || bools[d.input as usize]) != d.state.is_on)
                || door::is_moving(&d.params, &d.state)
                || d.dock.is_some_and(|k| bools[k.attract as usize] != k.is_attract || bools[k.connected as usize] != k.partner)
        }) || self.winches.iter().any(|w| rope::is_moving(bools[w.up as usize], bools[w.down as usize]))
            || self.skis.iter().any(|k| (crate::drive::bounded(numbers[k.input as usize], -1.0, 1.0) * -1.0 - k.state.angle).abs() > ski::STEER_STEP)
    }

    /// Begins a tick: whether they tick in it.
    pub fn begin(&mut self, due: bool) {
        self.ticked = due;
    }

    /// Whether they ticked in the logic's last tick: their joints are to
    /// be told what `state.command` says.
    pub fn ticked(&self) -> bool {
        self.ticked
    }

    /// One part's tick, in the order of the vehicle's parts. Whether what
    /// a dock door gives or keeps in its state changed. `damage` is the
    /// part's (`comp+8`).
    pub fn tick(&mut self, which: Which, bools: &mut [bool], numbers: &mut [f32], net: &mut Net, power: &mut Grid, damage: u32) -> bool {
        if !self.ticked {
            return false;
        }
        let mut changed = false;
        match which {
            Which::Disc(i) => {
                let d = &mut self.discs[i as usize];
                let damaged = damage != 0;
                d.damaged = damaged;
                disc::steer(&d.params, &mut d.state, numbers[d.steering as usize], damaged);
                let mut none = crate::drive::torque::Slot::default();
                let slot = net.slots.get_mut(d.slot as usize).unwrap_or(&mut none);
                disc::tick(&d.params, &mut d.state, bools[d.brake as usize], numbers[d.variable as usize], damaged, slot);
            }
            Which::Door(i) => {
                let d = &mut self.doors[i as usize];
                // A damaged door driven by its input is driven open
                // (`sub_14033E940` of v1.15.33 for class 13; a dock door,
                // `sub_1402ECDD0`, 0x1402ECF06.., does not attract either);
                // one moved by hand is not locked (`sub_140343930`,
                // `sub_1403442D0`).
                let damaged = damage != 0;
                d.damaged = damaged;
                let input = bools[d.input as usize];
                let input = match d.params.drive {
                    door::Drive::Input => damaged || input,
                    door::Drive::Hand => !damaged && input,
                };
                door::tick(&d.params, &mut d.state, input, power.level(d.electric));
                // Then, on its way, it draws (0x1402EA8DA, 0x1402ED001: a
                // dock door's draw, `sub_1402ECDD0`, is this one).
                let draw = door::draw(&d.params, &d.state);
                if draw > 0.0 {
                    power.consume(d.electric, draw);
                }
                // `sub_1402ECDD0` (undamaged): `is_attract = input_attract`
                // (0x1402ECEF6); "Connected" is whether it has a partner
                // (0x1402ED26E).
                if let Some(k) = &mut d.dock {
                    let before = (k.is_attract, bools[k.connected as usize]);
                    k.is_attract = !damaged && bools[k.attract as usize];
                    bools[k.connected as usize] = k.partner;
                    changed = before != (k.is_attract, k.partner);
                }
            }
            // Step B's share of the logic (`sub_1403343E0`): the steering
            // angle; the rest of the step is the world's.
            Which::Ski(i) => {
                let k = &mut self.skis[i as usize];
                ski::steer(&mut k.state, numbers[k.input as usize], damage != 0);
            }
            Which::Winch(i) => {
                let w = &mut self.winches[i as usize];
                let mut tap = crate::drive::power::Tap { grid: power, slot: w.electric };
                rope::tick(&w.params, &mut w.state, bools[w.up as usize], bools[w.down as usize], damage, &mut tap);
                numbers[w.output as usize] = w.state.cable_position;
            }
        }
        changed
    }

    /// A player opens or shuts a door by hand (request 86
    /// `set_manual_door`): the door of that body at that cell. Whether
    /// there is one there; a door that is not moved by hand takes no
    /// note.
    pub fn set_open(&mut self, body: u32, voxel: [i32; 3], open: bool) -> bool {
        let Some(&index) = self.door_cells.get(&(body, voxel)) else { return false };
        let d = &mut self.doors[index as usize];
        if d.params.drive != door::Drive::Hand {
            return false;
        }
        d.state.wake |= d.state.is_open != open;
        d.state.is_open = open;
        true
    }

    /// The door with a cell of a body, among [`Moving::doors`].
    pub fn door_at(&self, body: u32, voxel: [i32; 3]) -> Option<usize> {
        self.door_cells.get(&(body, voxel)).map(|&d| d as usize)
    }

    /// A door moved by hand at a cell of a body (classes 50, 51: vt+384,
    /// vt+392): whether it is open (`+800`), locked (its "Lock" input as
    /// its last tick read it, `+488`) and sliding (class 51).
    pub fn manual_door(&self, body: u32, voxel: [i32; 3]) -> Option<(bool, bool, bool)> {
        let d = &self.doors[*self.door_cells.get(&(body, voxel))? as usize];
        (d.params.drive == door::Drive::Hand).then_some((d.state.is_open, d.state.is_on, d.params.class == door::CLASS_MANUAL_SLIDING))
    }

    /// A part's state, at the places its class has it
    /// (`reference/notes/vehicle_state_layout.md`, 3.3, after the four
    /// bytes every component's state begins with; `classes.in`).
    pub fn write_state(&self, which: Which, state: &mut [u8], bools: &[bool], numbers: &[f32], net: &Net, power: &Grid) {
        let len = state.len();
        let on_off = |place: u32| u8::from(bools[place as usize]);
        let number = |place: u32| numbers[place as usize].to_le_bytes();
        match which {
            Which::Disc(i) if len == 62 => {
                let d = &self.discs[i as usize];
                state[8] = on_off(d.brake);
                if let Some(slot) = net.slots.get(d.slot as usize) {
                    crate::drive::train::write_slot(state, 9, slot);
                }
                state[37..41].copy_from_slice(&number(d.variable));
                state[45..49].copy_from_slice(&number(d.steering));
                state[49] = u8::from(d.state.is_on);
                state[50..54].copy_from_slice(&d.state.steering_rotation.to_le_bytes());
                state[54..58].copy_from_slice(&d.state.prev_rotation.to_le_bytes());
                state[58..62].copy_from_slice(&d.state.rotation_speed.to_le_bytes());
            }
            Which::Door(i) => {
                let d = &self.doors[i as usize];
                match (d.params.class, len) {
                    // `input_bool`, `input_electric`, `is_on`.
                    (door::CLASS_DOOR, 26) => {
                        state[8] = on_off(d.input);
                        state[25] = u8::from(d.state.is_on);
                    }
                    // Five on/off and two number slots, the electric one,
                    // `is_on`, `is_attract`.
                    (door::CLASS_DOCK, 63) => {
                        state[8] = on_off(d.input);
                        if let Some(k) = &d.dock {
                            state[13] = on_off(k.attract);
                            state[18] = on_off(k.connected);
                            state[23] = on_off(k.bool_in);
                            state[28] = on_off(k.bool_out);
                            state[33..37].copy_from_slice(&number(k.number_in));
                            state[41..45].copy_from_slice(&number(k.number_out));
                            state[62] = u8::from(k.is_attract);
                        }
                        crate::drive::power::write_slot(state, 45, power.slots.get(d.electric as usize));
                        state[61] = u8::from(d.state.is_on);
                    }
                    // `input_bool` (the lock), `is_on`, `is_open`.
                    (door::CLASS_MANUAL_HINGED | door::CLASS_MANUAL_SLIDING, 11) => {
                        state[8] = on_off(d.input);
                        state[9] = u8::from(d.state.is_on);
                        state[10] = u8::from(d.state.is_open);
                    }
                    _ => {}
                }
            }
            // `input_float` (`sub_1403336F0`): its value after the slot's
            // first four bytes, as every class's number slot.
            Which::Ski(i) if len == 12 => {
                let k = &self.skis[i as usize];
                state[8..12].copy_from_slice(&number(k.input));
            }
            // A joint's 134 bytes (its own slots left as they are), then
            // the winch's "Down" and "Up" slots and its output.
            Which::Winch(i) if len == 180 => {
                let w = &self.winches[i as usize];
                state[138] = on_off(w.down);
                state[143] = on_off(w.up);
                state[148..152].copy_from_slice(&number(w.output));
            }
            _ => {}
        }
    }

    /// The other way about.
    pub fn read_state(&mut self, which: Which, state: &[u8], bools: &mut [bool], numbers: &mut [f32], net: &mut Net, power: &mut Grid) {
        use crate::state::f32_at;
        let len = state.len();
        match which {
            Which::Disc(i) if len == 62 => {
                let d = &mut self.discs[i as usize];
                bools[d.brake as usize] = state[8] != 0;
                crate::drive::train::read_slot(state, 9, net.slots.get_mut(d.slot as usize));
                numbers[d.variable as usize] = f32_at(state, 37);
                numbers[d.steering as usize] = f32_at(state, 45);
                d.state.is_on = state[49] != 0;
                d.state.steering_rotation = f32_at(state, 50);
                d.state.prev_rotation = f32_at(state, 54);
                d.state.rotation_speed = f32_at(state, 58);
            }
            Which::Door(i) => {
                let d = &mut self.doors[i as usize];
                match (d.params.class, len) {
                    (door::CLASS_DOOR, 26) => {
                        bools[d.input as usize] = state[8] != 0;
                        d.state.is_on = state[25] != 0;
                    }
                    (door::CLASS_DOCK, 63) => {
                        bools[d.input as usize] = state[8] != 0;
                        if let Some(k) = &mut d.dock {
                            bools[k.attract as usize] = state[13] != 0;
                            bools[k.connected as usize] = state[18] != 0;
                            bools[k.bool_in as usize] = state[23] != 0;
                            bools[k.bool_out as usize] = state[28] != 0;
                            numbers[k.number_in as usize] = f32_at(state, 33);
                            numbers[k.number_out as usize] = f32_at(state, 41);
                            k.is_attract = state[62] != 0;
                        }
                        crate::drive::power::read_slot(state, 45, power.slots.get_mut(d.electric as usize));
                        d.state.is_on = state[61] != 0;
                    }
                    (door::CLASS_MANUAL_HINGED | door::CLASS_MANUAL_SLIDING, 11) => {
                        bools[d.input as usize] = state[8] != 0;
                        d.state.is_on = state[9] != 0;
                        d.state.is_open = state[10] != 0;
                    }
                    _ => {}
                }
            }
            Which::Ski(i) if len == 12 => numbers[self.skis[i as usize].input as usize] = f32_at(state, 8),
            Which::Winch(i) if len == 180 => {
                let w = &mut self.winches[i as usize];
                bools[w.down as usize] = state[138] != 0;
                bools[w.up as usize] = state[143] != 0;
                numbers[w.output as usize] = f32_at(state, 148);
                // The file has it beside this as `cable_position`
                // (`sub_1403496F0`), which is what the output gives.
                w.state.cable_position = f32_at(state, 148);
            }
            _ => {}
        }
    }
}

/// What a docked dock door hands its partner each tick (`sub_1402ECDD0`,
/// 0x1402ED284..0x1402ED30B): its "On/Off Sent" into the partner's
/// "On/Off Received" (`+896 -> +928`), "Number Sent" into "Number
/// Received" (`+984 -> +1016`), its composite in into the partner's out
/// (`+1072 -> +1232`, 132 bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DockSent {
    pub on_off: bool,
    pub number: f32,
    pub composite: crate::chip::Composite,
}

impl super::Logic {
    /// The world reads a pressure plate's slider back (by its place in
    /// [`Moving::plates`]): its gate gives "Pressed" from its next tick.
    pub fn set_plate(&mut self, plate: u32, reading: f32) {
        let Some(gate) = self.moving.plates.get(plate as usize).map(|p| p.gate) else { return };
        if let Some(g) = self.gates.get_mut(gate as usize) {
            g.plate = reading;
        }
    }

    /// What a dock door (by its place in [`Moving::doors`]) sends a
    /// partner; `None` for a door that is no dock.
    pub fn dock_sends(&self, door: u32) -> Option<DockSent> {
        let k = self.moving.doors.get(door as usize)?.dock?;
        Some(DockSent { on_off: self.bools[k.bool_in as usize], number: self.numbers[k.number_in as usize], composite: self.composites[k.composite_in as usize] })
    }

    /// A dock door is given what its partner sends (or nothing: when they
    /// part, `sub_1402EDE20` clears "On/Off Received", "Number Received"
    /// and the composite out of both, and "Connected").
    pub fn dock_receive(&mut self, door: u32, sent: Option<&DockSent>) {
        let Some(k) = self.moving.doors.get(door as usize).and_then(|d| d.dock) else { return };
        let none = DockSent { on_off: false, number: 0.0, composite: crate::chip::Composite::default() };
        if sent.is_none() {
            self.bools[k.connected as usize] = false;
        }
        let sent = sent.unwrap_or(&none);
        self.bools[k.bool_out as usize] = sent.on_off;
        self.numbers[k.number_out as usize] = sent.number;
        self.composites[k.composite_out as usize] = sent.composite;
    }

    /// The world says whether a dock door has a partner (`+768`): its
    /// "Connected" says so from its next tick.
    pub fn set_dock_partner(&mut self, door: u32, partner: bool) {
        if let Some(k) = self.moving.doors.get_mut(door as usize).and_then(|d| d.dock.as_mut()) {
            k.partner = partner;
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
    use crate::logic::Logic;

    #[test]
    fn a_dock_door_takes_its_nine_slots_attracts_with_its_toggle_and_says_when_docked() {
        let mut catalog = Catalog::empty();
        let node = |is_output, kind, position| LogicNode { is_output, kind, position };
        let cell = |position| Voxel { position, flags: 1, shape: 0 };
        // The nodes in the order of `door_dock_small.xml`.
        let nodes = vec![
            node(false, 0, [0; 3]),
            node(false, 0, [0; 3]),
            node(true, 0, [0; 3]),
            node(false, 0, [0; 3]),
            node(true, 0, [0; 3]),
            node(false, 1, [0; 3]),
            node(true, 1, [0; 3]),
            node(true, 5, [0; 3]),
            node(false, 5, [0; 3]),
        ];
        let orientations = vec![0; nodes.len()];
        let mut dock = ComponentDefinition { class: 29, mass: 15.0, voxels: vec![cell([0; 3])], nodes, node_orientations: orientations, ..Default::default() };
        dock.moving.size = [2.9, 0.5, 2.9];
        catalog.insert("dock", dock);
        // Every node is at the origin, so no link could reach the second
        // input ("Magnet Toggle"): it is set directly.
        let plan = crate::blueprint::Blueprint::parse("<vehicle><bodies><body><components><c d=\"dock\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body></bodies></vehicle>").unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        logic.set_infinite_batteries(true);
        let k = logic.moving().doors[0].dock.expect("a dock");
        logic.bools[k.attract as usize] = true;
        logic.tick();
        assert!(logic.moving().doors[0].dock.unwrap().is_attract);
        assert!(!logic.on_off(k.connected));
        logic.set_dock_partner(0, true);
        logic.tick();
        assert!(logic.on_off(k.connected));
        // What a partner sends lands on its outputs; the state carries the
        // slots, `is_attract`, `is_on`.
        logic.numbers[k.number_in as usize] = 2.5;
        let sent = logic.dock_sends(0).unwrap();
        logic.dock_receive(0, Some(&sent));
        assert_eq!(logic.numbers[k.number_out as usize], 2.5);
        let mut state = [0u8; 63];
        logic.moving().write_state(super::Which::Door(0), &mut state, &logic.bools, &logic.numbers, &logic.drive().net, &logic.drive().power);
        assert_eq!((state[13], state[18], state[62]), (1, 1, 1));
        assert_eq!(f32::from_le_bytes(state[41..45].try_into().unwrap()), 2.5);
    }

    #[test]
    fn a_hatch_opens_on_its_input_and_a_hand_door_by_hand() {
        let mut catalog = Catalog::empty();
        let node = |is_output, kind, position| LogicNode { is_output, kind, position };
        let cell = |position| Voxel { position, flags: 1, shape: 0 };
        let mut hatch = ComponentDefinition { class: 13, mass: 15.0, voxels: vec![cell([0; 3])], nodes: vec![node(false, 0, [0; 3])], node_orientations: vec![0], ..Default::default() };
        hatch.moving.size = [0.5, 2.9, 2.9];
        hatch.moving.lower = -2.0;
        hatch.moving.upper = 0.9;
        catalog.insert("hatch", hatch.clone());
        catalog.insert("sliding", ComponentDefinition { class: 51, ..hatch });
        catalog.insert("button", ComponentDefinition { class: 8, button_type: 1, mass: 1.0, voxels: vec![cell([0; 3])], nodes: vec![node(true, 0, [0; 3])], node_orientations: vec![0], ..Default::default() });
        let plan = crate::blueprint::Blueprint::parse(
            "<vehicle><bodies><body><components>\
             <c d=\"hatch\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c>\
             <c d=\"button\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"3\"/></o></c>\
             <c d=\"sliding\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"6\"/></o></c></components></body></bodies>\
             <logic_node_links><logic_node_link type=\"0\"><voxel_pos_0 x=\"3\"/><voxel_pos_1/></logic_node_link></logic_node_links></vehicle>",
        )
        .unwrap();
        let mut logic = Logic::of(&plan, &mut catalog);
        logic.set_infinite_batteries(true);
        assert_eq!(logic.moving().doors.len(), 2);
        logic.tick();
        logic.tick();
        assert_eq!(logic.moving().doors[0].state.command.target, -1.0);
        // The button is pressed: the hatch is driven open.
        logic.press([3, 0, 0], [0.0; 3], true, false);
        for _ in 0..3 {
            logic.tick();
        }
        let hatch = logic.moving().doors[0];
        assert!(hatch.state.is_on && hatch.state.command == crate::joint::Command { on: true, strength: 10000.0, target: 1.0 }, "{hatch:?}");
        // The hand door, opened by hand at one of its cells.
        assert!(logic.set_manual_door(0, [6, 0, 0], true));
        assert!(!logic.set_manual_door(0, [0, 0, 0], true), "the hatch is not moved by hand");
        logic.tick();
        assert_eq!(logic.moving().doors[1].state.command.target, 1.0);
    }
}
