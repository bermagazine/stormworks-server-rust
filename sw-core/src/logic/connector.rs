//! Connectors (class 17): magnets, hardpoints, fluid, electric and torque
//! connectors, the hinge connector, sliding grippers and their tracks
//! (`reference/notes/joints.md`, section 4).
//!
//! A connector is a part of the vehicle's logic like any other: each tick
//! it works out whether it attracts (its step B, `sub_1402E6C20`), and
//! what it says on its outputs. Whom it is connected to is not the
//! vehicle's to know: the world pairs connectors (the scan
//! `sub_14045B0D0`, once a tick after every vehicle's tick), and a
//! connected pair passes values from one end to the other - on/off,
//! number, composite - which whoever holds the connections does through
//! [`Logic::connector_sends`] and [`Logic::connector_receive`]. What
//! decides whether two connectors lock, and what holds them together then,
//! is here too ([`mates`], [`locks`], [`bond`]).
//!
//! A connected pair also joins what passes through it (`sub_1402E44B0`):
//! electric connectors and hardpoints make their electric slots relay
//! partners, so that the networks on both sides share one store
//! ([`RELAYS`]; a hardpoint attachment's slot is itself a store of 300,
//! [`ATTACHMENT_STORE`]); large and torque connectors and hardpoints make
//! their torque slots bridge partners, factor 1 and ratio 1, when both
//! are in a torque island ([`TORQUE_BRIDGES`]). Within one vehicle that is
//! [`Logic::connector_couple`]; between two vehicles whoever holds the
//! connections lends and settles the shared store and speeds
//! (`crate::drive::power::Foreign`, `crate::drive::torque::Foreign`).
//! A magnet attracts only while its network has electricity, and draws a
//! tenth of a unit a tick for each target it pulls toward.
//!
//! Fluid: the end that made the connection ([`Connector::made`], `+2416`)
//! moves the fluid of its first fluid node's slot ([`Connector::fluid`])
//! against its partner's each tick, as a valve half open both ways
//! (`sub_1402E6C20` 0x1402E6F2B: `sub_1402027B0(mine, partner, 0, 0.5, 0,
//! all)`); whoever holds the connections does it.
//!
//! Slider grippers (type 5) and their tracks (type 6): the tracks of a body
//! are put together into straight chains at the spawn (`sub_1403BFC10`,
//! [`link_tracks`]); the first of each in the body's order is the chain's
//! head and keeps the chain's segment and limits ([`Chain`]). A free
//! gripper locks onto the head of a chain of another body when its point
//! is within 0.1 m of the chain's segment, strictly between its ends, and
//! the two are aligned ([`gripper_aligned`], [`on_track`]); a slider then
//! holds it ([`gripper_frames`]). Each tick the gripper reads where it is
//! on the slider: off the chain's limits it lets go; with "Brake" on, the
//! slider's motor holds it where it was when the brake came on
//! ([`BRAKE_FORCE`]). A chain takes any number of grippers; the head has
//! no partner of its own.
//!
//! Damage: a damaged connector neither attracts nor sends its release
//! (`sub_1402E6C20`: `comp+8 != 0`).
//!
//! Not here: video. The original copies the 544-byte video value of a
//! connected end's "Video Data Send" (`+1040`) into its partner's "Video
//! Data Receive" (`+1608`, `sub_1401FE940`); this server carries no video
//! values, and no state record or event of the original's holds them. Whose
//! scripts draw a picture is found by its way ([`super::screens`]).

use crate::blueprint::ComponentPlan;
use crate::chip::Composite;
use crate::definition::ComponentDefinition;
use crate::xml::Tag;

use super::{Kind, Logic, COMPOSITE, NUMBER, ON_OFF};

pub const CLASS_CONNECTOR: u32 = 17;
/// No slot.
pub const NONE: u32 = u32::MAX;
/// The kinds whose electric slots a connection makes relay partners
/// (`sub_1402E44B0`: type 4 in the ball-socket case, 7 and 8 after the
/// fixed constraint). A large connector's electric node only powers its
/// magnet.
pub const RELAYS: [u32; 3] = [types::ELECTRIC, types::HARDPOINT_BODY, types::HARDPOINT_ATTACHMENT];
/// The kinds whose torque slots a connection bridges (`sub_1402E44B0`,
/// the tail at 0x1402E6B6A reached from types 0, 7, 8 and 9: `+72 =
/// 1e6`, partners when both have a node). The stock hardpoints have no
/// torque node, so of the game's parts only the large and the torque
/// connector pass torque.
pub const TORQUE_BRIDGES: [u32; 4] = [types::LARGE, types::HARDPOINT_BODY, types::HARDPOINT_ATTACHMENT, types::TORQUE];
/// What a hardpoint attachment's electric slot holds when full: it is a
/// store (`sub_1402E31A0`), full and of 300 after the reset
/// (`sub_1402E3580`).
pub const ATTACHMENT_STORE: f32 = 300.0;
/// What a magnet draws each tick for each target it pulls toward (step C,
/// `sub_1402E7000`: `sub_140203BB0(slot, 0.1)` per target).
pub const MAGNET_DRAW: f32 = 0.1;
/// The share of the pull a side point gets (step C, types 0 and 2).
pub const SIDE_PULL: f64 = 0.15;
/// How many times a free pair within reach is a target of each end: the
/// scan visits each attracting end and records the pair for both ends
/// each time (`sub_14045B0D0` at 0x14045C591 / 0x14045C656), so every
/// pair pulls twice.
pub const PULLS_PER_PAIR: u32 = 2;
/// Of two fixed connectors, how near the two "up" directions have to be
/// (by their dot product) to be held as they are, or turned half round;
/// between, they are held a quarter turn apart (`sub_1402E44B0`, 0.7).
pub const SNAP_NEAR: f64 = 0.7;
/// Definition flag of the kinds that always attract: their on/off input
/// lets go (`joints.md`, 4.1).
pub const FLAG_RELEASE: u64 = 0x100000;
/// How many ticks a connector of those kinds stays blind after its
/// release input was on (`sub_1402E6C20`).
pub const RELEASE_COOLDOWN: u32 = 120;
/// The force of a gripper's brake on its slider, N (`sub_1402E6C20`
/// 0x1402E6E8A: `sub_1400F8FB0(PS, J, 1, 10000.0, held - position)`).
pub const BRAKE_FORCE: f32 = 10000.0;
/// How a gripper and a track have to line up to lock (`sub_14045B0D0`
/// 0x14045B8F6.., `0.99000001`): their ups along each other either way,
/// their mating axes against each other.
pub const GRIPPER_ALIGNED: f64 = 0.99000001;
/// How near, squared, a gripper's point has to be to the chain's segment
/// (`0.0099999998`).
pub const GRIPPER_LOCK_SQUARED: f64 = 0.0099999998;
/// How far, along each axis, a track is a candidate for a gripper: the box
/// the scan puts each track's point in (`sub_14045B0D0`, its first loop:
/// the point +-10.0).
pub const TRACK_REACH: f64 = 10.0;
/// What a fluid connection moves its fluid through: a valve of no head,
/// half open, both ways, every fluid (`sub_1402E6C20` 0x1402E6F2B).
pub const FLUID_OPENING: f32 = 0.5;

/// `connector_type`.
pub mod types {
    pub const LARGE: u32 = 0;
    pub const SMALL: u32 = 1;
    pub const HINGE: u32 = 2;
    pub const WATER: u32 = 3;
    pub const ELECTRIC: u32 = 4;
    pub const GRIPPER: u32 = 5;
    pub const TRACK: u32 = 6;
    pub const HARDPOINT_BODY: u32 = 7;
    pub const HARDPOINT_ATTACHMENT: u32 = 8;
    pub const TORQUE: u32 = 9;
}

/// The slots, in the class's order (`classes.in`, `sub_1402E31A0`):
/// `input_on_off`, `input_bool`, `output_bool`, `output_bool2`,
/// `input_float`, `output_float`, composite in and out. Each takes the
/// n-th node of its direction and kind (`joints.md`, part C 1.3).
pub const SLOTS: [(bool, u32); 8] =
    [(false, ON_OFF), (false, ON_OFF), (true, ON_OFF), (true, ON_OFF), (false, NUMBER), (true, NUMBER), (false, COMPOSITE), (true, COMPOSITE)];

/// What a definition says of a connector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attributes {
    pub connector_type: u32,
    /// The connector point, in voxels from the component's origin.
    pub magnet_offset: [f32; 3],
    pub magnet_force: f32,
    /// The mating axis and the direction across it.
    pub axis: [f32; 3],
    pub up: [f32; 3],
}

impl Default for Attributes {
    fn default() -> Self {
        Attributes { connector_type: 0, magnet_offset: [0.0; 3], magnet_force: 0.0, axis: [0.0, 1.0, 0.0], up: [1.0, 0.0, 0.0] }
    }
}

impl Attributes {
    pub fn read(&mut self, path: &[&str], tag: &Tag) {
        let xyz = |tag: &Tag| [tag.get("x"), tag.get("y"), tag.get("z")].map(|v| v.and_then(|t| t.trim().parse::<f32>().ok()).filter(|v| v.is_finite()).unwrap_or(0.0));
        match (path, tag.name) {
            ([], "definition") => {
                if let Some(v) = tag.get("connector_type").and_then(|t| t.trim().parse().ok()) {
                    self.connector_type = v;
                }
                if let Some(v) = tag.get("magnet_force").and_then(|t| t.trim().parse::<f32>().ok()).filter(|v| v.is_finite()) {
                    self.magnet_force = v;
                }
            }
            (["definition"], "magnet_offset") => self.magnet_offset = xyz(tag),
            (["definition"], "connector_axis") => self.axis = xyz(tag),
            (["definition"], "connector_up") => self.up = xyz(tag),
            _ => {}
        }
    }
}

/// The places of a connector's slots in the vehicle's lists of values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slots {
    /// `input_on_off`: "Magnet Toggle", "Release", "Release Connector".
    pub on_off: u32,
    /// `input_bool`: "On/Off Sent", "Launch", "Brake".
    pub input_bool: u32,
    /// `output_bool`: "Connected", "Launched".
    pub connected: u32,
    /// `output_bool2`: "On/Off Received".
    pub received_bool: u32,
    pub input_float: u32,
    pub output_float: u32,
    pub composite_in: u32,
    pub composite_out: u32,
}

/// A connector of a vehicle: what it is, where, and how it stands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Connector {
    /// Its body in the vehicle's document, its place in the body, and its
    /// voxel there: what events 48 and 49 name it by.
    pub body: u32,
    pub component: u32,
    pub voxel: [i32; 3],
    /// `connector_type`, and whether it is of the kinds that always
    /// attract ([`FLAG_RELEASE`]).
    pub kind: u32,
    pub releases: bool,
    pub magnet_force: f32,
    /// In metres in the vehicle's grid: the connector point; and of length
    /// one, the mating axis and the direction across it.
    pub point: [f64; 3],
    pub axis: [f64; 3],
    pub up: [f64; 3],
    /// The mirror bits of its component (bit 0 x, 1 y, 2 z): the snap of a
    /// fixed connection goes by them ([`snapped_up`]).
    pub mirror: u8,
    /// Of length one, the component's own z in the grid: what a hinge
    /// connector turns about (`sub_1402E44B0` case 2 builds the hinge on
    /// frames whose rotation is the component's, and Bullet's hinge turns
    /// about the frames' z; with the stock axis and up that is the line
    /// through the two side points).
    pub pin: [f64; 3],
    /// Its electric slot in the vehicle's grid (its first electric node;
    /// [`NONE`] for none) and its torque slot in the vehicle's net (its
    /// first torque node; [`NONE`] for none).
    pub electric: u32,
    pub shaft: u32,
    /// How many targets it pulled toward at the last scan: what it draws
    /// for.
    pub targets: u32,
    /// The side points whose matching the lock asks for (`joints.md`, part
    /// C 2.2), in the grid; the first [`Connector::side_count`].
    pub sides: [[f64; 3]; 4],
    pub side_count: u8,
    /// The hardpoint attachment's ordinance type: the component's
    /// `ordinance_type` in the document, 0 when left out (the reader
    /// `sub_140760920`, called by `sub_1402E7E70` with the default 0; the
    /// constructor's 1 is overwritten by every load).
    pub ordinance: u32,
    /// This end made the connection (`+2416`): the original's fluid
    /// master, which moves the fluid of the pair.
    pub made: bool,
    /// Its fluid slot in the vehicle's fluids (its first fluid node,
    /// `sub_1402E3580` kind 3; [`NONE`] for none).
    pub fluid: u32,
    /// The component's turn in its body's grid (`comp+48`, without the
    /// mirror): what a slider's frames are built from.
    pub rotation: [i32; 9],
    /// A track: the connector that heads its chain (`+2488`; itself for a
    /// head, [`NONE`] for a connector of another kind).
    pub head: u32,
    /// A chain's head: the chain.
    pub chain: Option<Chain>,
    /// A connected gripper: where it is on its slider this tick, as the
    /// world read it back after the last step (`J+288`), with its chain's
    /// limits; `None` while it is not on a slider.
    pub slide: Option<Slide>,
    /// A gripper: where its brake holds it (`+2532`, `slider_target_pos`),
    /// whether its slider's motor is on (`m_poweredLinMotor`, as last
    /// told), and what its tick tells the motor now (on, force, speed).
    pub held: f32,
    pub powered: bool,
    pub motor: Option<(bool, f32, f32)>,
    pub slots: Slots,
    // What it keeps (`is_attracting`, the release cooldown, `is_launch`),
    // and whether it is connected now.
    pub is_attracting: bool,
    pub cooldown: u32,
    pub is_launch: bool,
    pub connected: bool,
    /// The type-7 "Launch" is on this tick: the partner is to be told.
    pub launching: bool,
}

/// A chain of tracks, as its head keeps it (`sub_1403BFC10`): the slider's
/// limits (`+2520` upper, `+2524` lower, metres along the head's slider
/// frame), the segment through the chain's cells, end to end, in metres in
/// the body's grid (`+2496`, `+2508`; the original's are from the body's
/// centre of mass, which the world takes off when it places them) and its
/// length (`+2528`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Chain {
    pub upper: f32,
    pub lower: f32,
    pub start: [f32; 3],
    pub end: [f32; 3],
    pub length: f32,
    /// The head is mirrored in z (`def+64 & 4`): its slider's place is read
    /// shifted by `upper + lower` (`sub_1402E6C20` 0x1402E6DF8).
    pub flipped: bool,
}

/// Where a connected gripper is on its chain (`J+288`, already shifted for
/// a flipped head), and the chain's limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slide {
    pub position: f32,
    pub upper: f32,
    pub lower: f32,
}

/// What a connected end sends its partner each tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sent {
    pub on_off: bool,
    pub number: f32,
    pub composite: Composite,
    /// A hardpoint body's "Launch": the attachment's `is_launch` is set.
    pub launch: bool,
}

/// The side points of each kind, in the definition's voxels from the
/// connector point (tables 0x1409AED70, 0x1409AE8C0).
const SIDES_LARGE: [[f32; 3]; 4] = [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]];
const SIDES_HARDPOINT: [[f32; 3]; 2] = [[0.0, 0.0, 1.0], [0.0, 0.0, -1.0]];

impl Connector {
    /// The connector a component of `kind` is; `slots` its places as
    /// [`SLOTS`] lists them.
    pub fn new(body: usize, component_index: usize, component: &ComponentPlan, kind: &ComponentDefinition, slots: &[u32]) -> Connector {
        let a = &kind.connector;
        let quarter = crate::definition::VOXEL;
        let at = |v: [f32; 3]| component.place_point(v.map(|c| c * quarter)).map(f64::from);
        let origin = at([0.0; 3]);
        let point = at(a.magnet_offset);
        let direction = |v: [f32; 3]| {
            let p = at(v);
            let d = [0, 1, 2].map(|i| p[i] - origin[i]);
            let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            if l > 0.0 { d.map(|c| c / l) } else { d }
        };
        let (axis, up, pin) = (direction(a.axis), direction(a.up), direction([0.0, 0.0, 1.0]));
        let mut sides = [[0.0; 3]; 4];
        let off = a.magnet_offset;
        let side = |s: [f32; 3]| at([0, 1, 2].map(|i| s[i] + off[i]));
        let side_count = match a.connector_type {
            types::LARGE => {
                for (k, s) in SIDES_LARGE.iter().enumerate() {
                    sides[k] = side(*s);
                }
                4
            }
            types::HARDPOINT_BODY | types::HARDPOINT_ATTACHMENT => {
                for (k, s) in SIDES_HARDPOINT.iter().enumerate() {
                    sides[k] = side(*s);
                }
                2
            }
            types::HINGE => {
                // `+-(connector_axis x connector_up)`, in the definition.
                let [x, y] = [a.axis, a.up];
                let c = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]];
                sides[0] = side(c);
                sides[1] = side(c.map(|v| -v));
                2
            }
            _ => 0,
        };
        let slot = |i: usize| slots.get(i).copied().unwrap_or(0);
        Connector {
            body: body as u32,
            component: component_index as u32,
            voxel: component.position,
            kind: a.connector_type,
            releases: kind.flags & FLAG_RELEASE != 0,
            magnet_force: a.magnet_force,
            point,
            axis,
            up,
            mirror: component.mirror,
            pin,
            electric: NONE,
            shaft: NONE,
            targets: 0,
            sides,
            side_count,
            ordinance: 0,
            made: false,
            fluid: NONE,
            rotation: component.rotation,
            head: NONE,
            chain: None,
            slide: None,
            held: 0.0,
            powered: false,
            motor: None,
            slots: Slots {
                on_off: slot(0),
                input_bool: slot(1),
                connected: slot(2),
                received_bool: slot(3),
                input_float: slot(4),
                output_float: slot(5),
                composite_in: slot(6),
                composite_out: slot(7),
            },
            is_attracting: false,
            cooldown: 0,
            is_launch: false,
            connected: false,
            launching: false,
        }
    }

    /// Whether its tick launches what it holds: a hardpoint body told to.
    fn launches(&self, bools: &[bool]) -> bool {
        self.kind == types::HARDPOINT_BODY && bools[self.slots.input_bool as usize]
    }

    /// Step B (`sub_1402E6C20`), less what the world does with the
    /// partner. `power` is its electric slot's level
    /// ([`crate::drive::power::Grid::held_level`]: 1 under infinite
    /// electricity): a magnet without attracts nothing. `damaged`: its
    /// damage is not 0 (`comp+8`). A connected gripper also works out its
    /// slider ([`Connector::slide`] in, [`Connector::motor`] out). Returns
    /// whether anything changed.
    pub fn tick(&mut self, bools: &mut [bool], power: f32, damaged: bool) -> bool {
        let before = (self.is_attracting, self.cooldown, bools[self.slots.connected as usize], self.held.to_bits());
        let mut a = bools[self.slots.on_off as usize];
        self.launching = self.launches(bools);
        if self.launching {
            a = true;
        }
        bools[self.slots.connected as usize] = if self.kind == types::HARDPOINT_ATTACHMENT { self.is_launch } else { self.connected };
        // 0x1402E6CAA: damaged, the input counts for nothing.
        if damaged {
            a = false;
        }
        if self.releases {
            if a {
                self.cooldown = RELEASE_COOLDOWN;
            }
            self.is_attracting = true;
        } else {
            // `!S[0x33] && fmaxf(0, (300 - emp) / 300) * ratio == 0`
            // (0x1402E6CF7..0x1402E6D3B): settings byte 0x33 is
            // `infinite_batteries` (`settings_blob.md`), which
            // `held_level` answers with 1.
            self.is_attracting = a && power > 0.0;
        }
        if self.cooldown > 0 || damaged {
            self.is_attracting = false;
            if self.cooldown > 0 {
                self.cooldown -= 1;
            }
        }
        // The gripper on its slider (host only, 0x1402E6DC8..0x1402E6EB2):
        // off the chain it lets go; with "Brake" the motor pulls it back to
        // where the brake came on, at the speed of the distance, up to
        // 10 kN; without, the motor is off.
        self.motor = None;
        if let (types::GRIPPER, Some(s)) = (self.kind, self.slide) {
            if s.position > s.upper || s.lower > s.position {
                self.is_attracting = false;
            } else if bools[self.slots.input_bool as usize] {
                if !self.powered {
                    self.held = s.position;
                }
                self.motor = Some((true, BRAKE_FORCE, self.held - s.position));
                self.powered = true;
            } else {
                self.motor = Some((false, 0.0, 0.0));
                self.powered = false;
            }
        }
        before != (self.is_attracting, self.cooldown, bools[self.slots.connected as usize], self.held.to_bits())
    }

    /// Whether the world is to look for a partner for it.
    pub fn searching(&self) -> bool {
        self.is_attracting && !self.connected && self.kind != types::TRACK
    }

    /// The side points that take part, in the grid.
    pub fn side_points(&self) -> &[[f64; 3]] {
        &self.sides[..self.side_count as usize]
    }
}

/// Whether connectors of the two kinds can lock: the same kind, or a
/// hardpoint body with an attachment. A gripper looks for tracks only,
/// which is not worked out.
pub fn mates(a: u32, b: u32) -> bool {
    if matches!(a, types::GRIPPER | types::TRACK) || matches!(b, types::GRIPPER | types::TRACK) {
        return false;
    }
    a == b && !matches!(a, types::HARDPOINT_BODY | types::HARDPOINT_ATTACHMENT)
        || matches!((a, b), (types::HARDPOINT_BODY, types::HARDPOINT_ATTACHMENT) | (types::HARDPOINT_ATTACHMENT, types::HARDPOINT_BODY))
}

/// The member `+2424` that the lock tests compare with: 0.25, squared for
/// some kinds and not for others (`joints.md`, part C 2.2).
pub const LOCK_DISTANCE: f64 = 0.25;
/// How near a side point has to be to one of the other end's, squared:
/// `0.2 * 0.0625`.
pub const SIDE_MATCH_SQUARED: f64 = 0.2 * 0.0625;
/// Within this distance, squared, the scan gathers attraction targets
/// (`+2420` = 10 m)...
pub const SEARCH_SQUARED: f64 = 100.0;
/// ...of which only those nearer than this, squared, pull (step C,
/// `sub_1402E7000`).
pub const PULL_SQUARED: f64 = 1.0;

/// Whether two free, attracting connectors of kinds that [`mates`] lock
/// now: `a` and `b` their connector points and side points in the world.
/// The side points are matched as the scan does: each of `a`'s has one of
/// `b`'s near it.
pub fn locks(kind: u32, a: [f64; 3], a_sides: &[[f64; 3]], b: [f64; 3], b_sides: &[[f64; 3]]) -> bool {
    let d2 = squared(a, b);
    let matched = || a_sides.iter().all(|s| b_sides.iter().any(|t| squared(*s, *t) < SIDE_MATCH_SQUARED));
    match kind {
        types::LARGE | types::HINGE => d2 < LOCK_DISTANCE * LOCK_DISTANCE && matched(),
        // The member compared unsquared: within half a metre.
        types::SMALL | types::WATER | types::ELECTRIC | types::TORQUE => d2 < LOCK_DISTANCE,
        types::HARDPOINT_BODY | types::HARDPOINT_ATTACHMENT => d2 < LOCK_DISTANCE && matched(),
        _ => false,
    }
}

/// The pull of a free magnet toward one target (step C, `sub_1402E7000`):
/// `d` from the connector point (or a side point) to the target, `w` the
/// lighter body's mass, `power` its network's level (1 under infinite
/// electricity), `share` 1 for the connector point and [`SIDE_PULL`] for
/// a side point. Nothing for the kinds that always attract, nor beyond a
/// metre. The scan makes each free pair a target twice
/// ([`PULLS_PER_PAIR`]), which whoever applies this is to count.
pub fn pull(kind_releases: bool, magnet_force: f32, d: [f64; 3], w: f64, power: f32, share: f64) -> Option<[f64; 3]> {
    let d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    if kind_releases || d2 >= PULL_SQUARED || power <= 0.0 {
        return None;
    }
    let scale = w * f64::from(magnet_force) * share * 60.0 * f64::from(power) / (d2 + 1.0);
    Some(d.map(|c| c * scale))
}

/// Whether a kind pulls with its side points too (step C: types 0 and 2,
/// each side point toward each of the other end's).
pub fn pulls_by_sides(kind: u32) -> bool {
    matches!(kind, types::LARGE | types::HINGE)
}

/// The "up" a fixed connector's partner is held at, in the world
/// (`sub_1402E44B0`, cases 0, 7 and 8): the two mating axes opposite, and
/// the partner's up turned onto this end's up, its opposite, or the side
/// between (`axis x up`, either way), whichever the partner's up is
/// nearest by [`SNAP_NEAR`] - each times `sx`, the product of the two
/// ends' x mirror signs. `axis`, `up` and `partner_up` are as the
/// connectors have them: of the mirrored definition (`sub_1402380A0`
/// scales `connector_axis`, `connector_up` and `magnet_offset` by the
/// mirror signs) turned by the component and the body.
///
/// The original makes frame A this end's turn `R_a` and frame B the
/// partner's turn times `Q = R1 * R2` (`sub_1400CA430`, column-major), so
/// the constraint holds the partner's turn at `R_a * Q^-1`:
/// * `R1` (`sub_1400CA0B0`, 0x1402E4BFB..0x1402E4C2B): a half turn about
///   this end's `connector_up`, none when the two ends' y mirror bits
///   differ - it turns the mating axis round and leaves the up;
/// * `n = (up_b . up_a) * sx` (0x1402E4B83..0x1402E4BEA): `n < -0.7`
///   `R2` is half a turn about this end's `connector_axis`, `n > 0.7`
///   none, else a quarter turn of +pi/2 when `(up_b . (axis_a x up_a)) *
///   sx <= 0`, else -pi/2 (0x1402E4D6F..0x1402E4DD2).
///
/// The partner's up `sx * u` in its definition (`u` the unmirrored
/// `connector_up`) is held at `R_a * R2^-1 * sx_b * u`; with `R_a * u =
/// sx_a * up_a` that is `sx * up_a`, `-sx * up_a`, or `-sx * sin(angle) *
/// side`. So a pair built as it is mated stays as it is, mirrored ends
/// too: a pylon mirrored in x holds its unmirrored missile at the missile's
/// own up, which is the opposite of the pylon's (a BUK launcher's missiles
/// were turned round on their mirrored pylons and flung the launcher).
pub fn snapped_up(axis: [f64; 3], up: [f64; 3], partner_up: [f64; 3], mirror_a: u8, mirror_b: u8) -> [f64; 3] {
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let sx = if (mirror_a & 1 != 0) != (mirror_b & 1 != 0) { -1.0 } else { 1.0 };
    let near = dot(partner_up, up) * sx;
    if near < -SNAP_NEAR {
        return up.map(|c| -c * sx);
    }
    if near > SNAP_NEAR {
        return up.map(|c| c * sx);
    }
    let side = [axis[1] * up[2] - axis[2] * up[1], axis[2] * up[0] - axis[0] * up[2], axis[0] * up[1] - axis[1] * up[0]];
    // The quarter turn's sin: -1 for a lean over 0 (-pi/2), else 1; the
    // partner's up is held at `-sx * sin * side`.
    let sin = if dot(partner_up, side) * sx > 0.0 { -1.0 } else { 1.0 };
    side.map(|c| -c * sx * sin)
}

/// What holds two connected bodies together (`sub_1402E44B0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bond {
    /// `btFixedConstraint`, the two bodies passing through each other:
    /// large connectors and hardpoints.
    Fixed,
    /// `btPoint2PointConstraint`, the bodies colliding: small, fluid,
    /// electric and torque connectors.
    Ball,
    /// A hinge about the component's own z ([`Connector::pin`]).
    Hinge,
}

pub fn bond(kind: u32) -> Bond {
    match kind {
        types::LARGE | types::HARDPOINT_BODY | types::HARDPOINT_ATTACHMENT => Bond::Fixed,
        types::HINGE => Bond::Hinge,
        _ => Bond::Ball,
    }
}

fn squared(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]) * (a[i] - b[i])).sum()
}

/// A column of a component's turn (`comp+48`, column-major as the
/// original's integer matrices), signed by a mirror bit as
/// `sub_1403BFC10` signs it.
fn column(rotation: &[i32; 9], column: usize, flip: bool) -> [i32; 3] {
    let s = if flip { -1 } else { 1 };
    [0, 1, 2].map(|k| rotation[3 * column + k].wrapping_mul(s))
}

/// Puts the tracks of each body together (`sub_1403BFC10`, run for each
/// body after its components are made). Over the body's components in
/// their order, each track that is in no chain yet heads one: from its cell
/// along its own z (signed by its z mirror) the chain takes every next cell
/// that holds a track of the same definition whose y (signed by its y
/// mirror) is the head's and whose z is the head's either way, forward
/// and then backward, and stops at the first cell that does not. The head
/// keeps the chain ([`Chain`]): the slider's upper limit `0.125 + 0.25
/// back` and lower `-0.25 forward - 0.125` (metres along the head's slider
/// frame, whose x is the head's `-z`), and the segment from half a cell
/// behind the last cell back to half a cell beyond the last cell forward.
/// `definitions` gives each connector's definition name and the cells it
/// takes in its body.
pub fn link_tracks(connectors: &mut [Connector], definitions: &[(std::sync::Arc<str>, Vec<[i32; 3]>)]) {
    use crate::hash::HashMap;
    let mut cells: HashMap<(u32, [i32; 3]), usize> = HashMap::default();
    for (i, c) in connectors.iter().enumerate() {
        if c.kind == types::TRACK {
            for cell in &definitions[i].1 {
                cells.insert((c.body, *cell), i);
            }
        }
    }
    if cells.is_empty() {
        return;
    }
    for i in 0..connectors.len() {
        let c = connectors[i];
        if c.kind != types::TRACK || c.head != NONE {
            continue;
        }
        let y = column(&c.rotation, 1, c.mirror & 2 != 0);
        let d = column(&c.rotation, 2, c.mirror & 4 != 0);
        let same = |j: usize, connectors: &[Connector]| {
            let o = &connectors[j];
            let (oy, oz) = (column(&o.rotation, 1, o.mirror & 2 != 0), column(&o.rotation, 2, o.mirror & 4 != 0));
            definitions[j].0 == definitions[i].0 && oy == y && (oz == d || oz == d.map(i32::wrapping_neg))
        };
        let walk = |sign: i32, connectors: &mut [Connector]| {
            let (mut at, mut count) = (c.voxel, 0);
            // A turn of noughts, which a client can send, leads from a cell
            // to itself: the original goes on for ever. One so large that
            // its sums come round leads there in a few steps, but no line is
            // longer than all tracks there are.
            while d != [0; 3] && count < cells.len() as i32 {
                let next = [0, 1, 2].map(|k| at[k].wrapping_add(sign.wrapping_mul(d[k])));
                match cells.get(&(c.body, next)) {
                    Some(&j) if same(j, connectors) => {
                        connectors[j].head = i as u32;
                        at = next;
                        count += 1;
                    }
                    _ => break,
                }
            }
            (at, count)
        };
        let (forward, ahead) = walk(1, connectors);
        let (back, behind) = walk(-1, connectors);
        let half = d.map(|v| v as f32 * 0.25 * 0.5);
        let start = [0, 1, 2].map(|k| back[k] as f32 * 0.25 - half[k]);
        let end = [0, 1, 2].map(|k| forward[k] as f32 * 0.25 + half[k]);
        let e = [0, 1, 2].map(|k| end[k] - start[k]);
        let length = ((e[1] * e[1] + e[0] * e[0]) + e[2] * e[2]).sqrt();
        let head = &mut connectors[i];
        head.head = i as u32;
        head.chain = Some(Chain {
            upper: 0.125 - (-behind) as f32 * 0.25,
            lower: (-ahead) as f32 * 0.25 - 0.125,
            start,
            end,
            length,
            flipped: c.mirror & 4 != 0,
        });
    }
}

/// Whether a gripper and a chain's head line up to lock, from their ups
/// and mating axes in the world (`sub_14045B0D0` 0x14045B8F6..).
pub fn gripper_aligned(up: [f64; 3], axis: [f64; 3], track_up: [f64; 3], track_axis: [f64; 3]) -> bool {
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    dot(up, track_up).abs() > GRIPPER_ALIGNED && dot(axis, track_axis) < -GRIPPER_ALIGNED
}

/// Whether a gripper's point `p` is on a chain's segment from `start` to
/// `end` (all in the world) of `length` (the chain's, f32): the nearest
/// point of the segment strictly between its ends, and within 0.1 m
/// (`sub_14045B0D0` 0x14045BB9B..0x14045BCE6: the share along it worked
/// out in f64, kept as f32, clamped to [0, 1]).
pub fn on_track(start: [f64; 3], end: [f64; 3], length: f32, p: [f64; 3]) -> bool {
    let l = f64::from(length);
    if !(l > 0.0) {
        return false;
    }
    let e = [0, 1, 2].map(|k| end[k] - start[k]);
    let mut t = (((p[0] - start[0]) * (e[0] / l) + e[1] / l * (p[1] - start[1]) + e[2] / l * (p[2] - start[2])) / l) as f32;
    t = if t > 0.0 { t.min(1.0) } else { 0.0 };
    if !(t > 0.0 && t < 1.0) {
        return false;
    }
    let t = f64::from(t);
    let near = [0, 1, 2].map(|k| e[k] * t + start[k]);
    squared(near, p) < GRIPPER_LOCK_SQUARED
}

/// The product of two of the original's integer turns (`sub_1400CDAE0`:
/// column-major, `a * b`).
fn times(a: &[i32; 9], b: &[i32; 9]) -> [i32; 9] {
    let mut out = [0; 9];
    for j in 0..3 {
        for i in 0..3 {
            out[3 * j + i] = (0..3).map(|k| a[3 * k + i] * b[3 * j + k]).sum();
        }
    }
    out
}

/// A quarter turn about y, half a turn about x, half a turn about y
/// (`sub_1400CD5D0` / `sub_1400CD630` of 1 and 2, column-major).
const QUARTER_Y: [i32; 9] = [0, 0, -1, 0, 1, 0, 1, 0, 0];
const HALF_X: [i32; 9] = [1, 0, 0, 0, -1, 0, 0, 0, -1];
const HALF_Y: [i32; 9] = [-1, 0, 0, 0, 1, 0, 0, 0, -1];

/// The axes (x, y, z) of the slider's two frames, the track's and the
/// gripper's, each in its own body's grid (`sub_1402E44B0` case 5,
/// 0x1402E5D2D..0x1402E5F14): the head's turn times a quarter turn about
/// y; the gripper's turn times the same, then half a turn about x when the
/// two have the same y mirror, half a turn about y when their ups point
/// apart in the world (`opposite`), and half a turn about y when their z
/// mirrors differ. A slider slides along its frames' x: the head's `-z`.
pub fn gripper_frames(gripper: &Connector, head: &Connector, opposite: bool) -> [[[f64; 3]; 3]; 2] {
    let track = times(&head.rotation, &QUARTER_Y);
    let mut grip = times(&gripper.rotation, &QUARTER_Y);
    if (gripper.mirror & 2 != 0) == (head.mirror & 2 != 0) {
        grip = times(&grip, &HALF_X);
    }
    if opposite {
        grip = times(&grip, &HALF_Y);
    }
    if (gripper.mirror & 4 != 0) != (head.mirror & 4 != 0) {
        grip = times(&grip, &HALF_Y);
    }
    let axes = |m: [i32; 9]| [0, 1, 2].map(|j| [0, 1, 2].map(|i| f64::from(m[3 * j + i])));
    [axes(track), axes(grip)]
}

impl Logic {
    /// The vehicle's connectors, in the order of the parts that are one.
    pub fn connectors(&self) -> &[Connector] {
        &self.connectors
    }

    /// Whether the vehicle has connectors at all.
    pub fn has_connectors(&self) -> bool {
        !self.connectors.is_empty()
    }

    /// What a connector sends its partner: its `input_bool`, its number
    /// (a hardpoint attachment its ordinance type), its composite input.
    pub fn connector_sends(&self, connector: u32) -> Sent {
        let c = &self.connectors[connector as usize];
        Sent {
            on_off: self.bools[c.slots.input_bool as usize],
            number: if c.kind == types::HARDPOINT_ATTACHMENT { c.ordinance as f32 } else { self.numbers[c.slots.input_float as usize] },
            composite: self.composites[c.slots.composite_in as usize],
            launch: c.launching,
        }
    }

    /// A connector is given what its partner sends, or, `None`, has let go
    /// of it: what it received is cleared (`sub_1402E3ED0`).
    pub fn connector_receive(&mut self, connector: u32, sent: Option<&Sent>) {
        let c = &mut self.connectors[connector as usize];
        match sent {
            Some(sent) => {
                self.bools[c.slots.received_bool as usize] = sent.on_off;
                self.numbers[c.slots.output_float as usize] = sent.number;
                self.composites[c.slots.composite_out as usize] = sent.composite;
                if sent.launch && c.kind == types::HARDPOINT_ATTACHMENT {
                    c.is_launch = true;
                }
            }
            None => {
                self.bools[c.slots.received_bool as usize] = false;
                self.numbers[c.slots.output_float as usize] = 0.0;
                self.composites[c.slots.composite_out as usize] = Composite::default();
            }
        }
    }

    /// A hardpoint body launched this hardpoint attachment: its partner's
    /// step B sets `is_launch` (`sub_1402E6C20`, type 7 with "Launch"),
    /// in the tick its release comes, so the "Launched" output stays on
    /// after the pair has let go. Nothing for other kinds.
    pub fn connector_launched(&mut self, connector: u32) {
        if let Some(c) = self.connectors.get_mut(connector as usize).filter(|c| c.kind == types::HARDPOINT_ATTACHMENT) {
            c.is_launch = true;
        }
    }

    /// Whether a connector's next tick launches what it holds: its input
    /// has what the links brought at the last tick's end, and nothing
    /// changes it before that tick.
    pub fn connector_launches(&self, connector: u32) -> bool {
        self.connectors.get(connector as usize).is_some_and(|c| c.launches(&self.bools))
    }

    /// The world says whether a connector is connected. A new connection
    /// has a new slider, whose motor is off.
    pub fn set_connected(&mut self, connector: u32, connected: bool) {
        let c = &mut self.connectors[connector as usize];
        c.connected = connected;
        c.slide = None;
        c.powered = false;
        if !connected {
            c.made = false;
        }
    }

    /// The world says where a connected gripper is on its slider, for its
    /// next tick.
    pub fn set_slide(&mut self, connector: u32, slide: Option<Slide>) {
        self.connectors[connector as usize].slide = slide;
    }

    /// What a gripper's last tick told its slider's motor: on, force (N),
    /// speed (m/s).
    pub fn take_motor(&mut self, connector: u32) -> Option<(bool, f32, f32)> {
        self.connectors.get_mut(connector as usize)?.motor.take()
    }

    /// The world says that a connector made the connection it is in.
    pub fn set_made(&mut self, connector: u32) {
        self.connectors[connector as usize].made = true;
    }

    /// The world says how many targets a connector pulled toward at its
    /// last scan.
    pub fn set_targets(&mut self, connector: u32, targets: u32) {
        self.connectors[connector as usize].targets = targets;
    }

    /// Two connectors of this vehicle are connected (`on`) or let go of
    /// each other: their electric slots become relay partners or part
    /// ([`RELAYS`]), their torque slots bridge partners ([`TORQUE_BRIDGES`],
    /// when both are in an island) or part (`sub_1402E44B0`,
    /// `sub_1402E3ED0`).
    pub fn connector_couple(&mut self, a: u32, b: u32, on: bool) {
        let (ca, cb) = (self.connectors[a as usize], self.connectors[b as usize]);
        if RELAYS.contains(&ca.kind) && RELAYS.contains(&cb.kind) && ca.electric != NONE && cb.electric != NONE {
            self.drive.power.relay(ca.electric, cb.electric, on);
        }
        if TORQUE_BRIDGES.contains(&ca.kind) && TORQUE_BRIDGES.contains(&cb.kind) && ca.shaft != NONE && cb.shaft != NONE {
            let net = &mut self.drive.net;
            let (sa, sb) = (ca.shaft as usize, cb.shaft as usize);
            if !on {
                net.unbridge(sa, sb);
            } else if net.slots[sa].joined() && net.slots[sb].joined() {
                net.bridge(sa, sb, 1.0);
            }
        }
    }

    /// The connector a part is, by the part's place.
    pub fn connector_of_part(&self, part: usize) -> Option<u32> {
        match self.parts.get(part)?.kind {
            Kind::Connector { connector } => Some(connector),
            _ => None,
        }
    }

    /// The state of a connector as the original serializes it (86 bytes;
    /// `sub_1402E7E70`): its six slots, its torque slot (40) and electric
    /// slot (64), `is_attracting`, `is_launch`.
    pub(super) fn write_connector(&self, connector: u32, state: &mut [u8]) {
        let c = &self.connectors[connector as usize];
        let on_off = |place: u32| u8::from(self.bools[place as usize]);
        let number = |place: u32| self.numbers[place as usize].to_le_bytes();
        state[8] = on_off(c.slots.on_off);
        state[13] = on_off(c.slots.input_bool);
        state[18..22].copy_from_slice(&number(c.slots.input_float));
        state[26] = on_off(c.slots.connected);
        state[31] = on_off(c.slots.received_bool);
        state[36..40].copy_from_slice(&number(c.slots.output_float));
        if let Some(slot) = self.drive.net.slots.get(c.shaft as usize) {
            crate::drive::train::write_slot(state, 40, slot);
        }
        crate::drive::power::write_slot(state, 64, self.drive.power.slots.get(c.electric as usize));
        state[80] = u8::from(c.is_attracting);
        // `slider_target_pos` (`+2532`): where a gripper's brake holds it.
        if let Some(at) = super::misc::field_at(CLASS_CONNECTOR, "slider_target_pos").filter(|at| at + 4 <= state.len()) {
            state[at..at + 4].copy_from_slice(&c.held.to_le_bytes());
        }
        state[85] = u8::from(c.is_launch);
    }

    /// The other way about.
    pub(super) fn read_connector(&mut self, connector: u32, state: &[u8]) {
        use crate::state::f32_at;
        let c = &mut self.connectors[connector as usize];
        for (place, at) in [(c.slots.on_off, 8), (c.slots.input_bool, 13), (c.slots.connected, 26), (c.slots.received_bool, 31)] {
            self.bools[place as usize] = state[at] != 0;
        }
        self.numbers[c.slots.input_float as usize] = f32_at(state, 18);
        self.numbers[c.slots.output_float as usize] = f32_at(state, 36);
        crate::drive::train::read_slot(state, 40, self.drive.net.slots.get_mut(c.shaft as usize));
        crate::drive::power::read_slot(state, 64, self.drive.power.slots.get_mut(c.electric as usize));
        c.is_attracting = state[80] != 0;
        if let Some(at) = super::misc::field_at(CLASS_CONNECTOR, "slider_target_pos").filter(|at| at + 4 <= state.len()) {
            c.held = f32_at(state, at);
        }
        c.is_launch = state[85] != 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};

    fn node(is_output: bool, kind: u32, y: i32) -> LogicNode {
        LogicNode { is_output, kind, position: [0, y, 0] }
    }

    /// A hardpoint body and attachment as the game's definitions have
    /// them, cut to one voxel, with their logic nodes; a button; a lamp.
    pub(crate) fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        let cell = || vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        let connector = |kind: u32| Attributes { connector_type: kind, magnet_offset: [0.0, 1.0, 0.0], magnet_force: 0.1, ..Attributes::default() };
        catalog.insert(
            "hp_a",
            ComponentDefinition {
                class: CLASS_CONNECTOR,
                flags: FLAG_RELEASE,
                mass: 2.0,
                voxels: cell(),
                // Release, Launch; Ordinance Type; Composite Send /
                // Receive.
                nodes: vec![node(true, NUMBER, 0), node(false, ON_OFF, 0), node(false, ON_OFF, 0), node(false, COMPOSITE, 0), node(true, COMPOSITE, 0)],
                connector: connector(types::HARDPOINT_BODY),
                ..Default::default()
            },
        );
        catalog.insert(
            "hp_b",
            ComponentDefinition {
                class: CLASS_CONNECTOR,
                flags: FLAG_RELEASE,
                mass: 2.0,
                voxels: cell(),
                // Launched; Composite Send / Receive.
                nodes: vec![node(true, ON_OFF, 0), node(false, COMPOSITE, 0), node(true, COMPOSITE, 0)],
                connector: connector(types::HARDPOINT_ATTACHMENT),
                ..Default::default()
            },
        );
        catalog.insert(
            "magnet",
            ComponentDefinition {
                class: CLASS_CONNECTOR,
                mass: 20.0,
                voxels: cell(),
                // Magnet Toggle, On/Off Sent; Connected, On/Off Received.
                nodes: vec![node(false, ON_OFF, 0), node(false, ON_OFF, 0), node(true, ON_OFF, 0), node(true, ON_OFF, 0)],
                connector: Attributes { connector_type: types::LARGE, magnet_offset: [0.0, 1.5, 0.0], magnet_force: 0.2, ..Attributes::default() },
                ..Default::default()
            },
        );
        catalog.insert("toggle", ComponentDefinition { class: 8, button_type: 1, mass: 1.0, voxels: cell(), nodes: vec![node(true, ON_OFF, 0)], ..Default::default() });
        catalog.insert("lamp", ComponentDefinition { class: 10, mass: 1.0, voxels: cell(), nodes: vec![node(false, ON_OFF, 0)], ..Default::default() });
        catalog
    }

    fn plan(text: &str) -> crate::blueprint::Blueprint {
        crate::blueprint::Blueprint::parse(text).unwrap()
    }

    #[test]
    fn a_hardpoint_pair_built_mated_has_one_connector_point_and_matching_sides() {
        let mut catalog = catalog();
        // The body faces +y, the attachment one cell above faces -y: their
        // points meet in the middle of the face between them.
        let up = "r=\"1,0,0,0,1,0,0,0,1\"";
        let down = "r=\"-1,0,0,0,-1,0,0,0,1\"";
        let text = format!(
            "<vehicle><bodies><body><components><c d=\"hp_a\"><o {up}><vp/></o></c></components></body>\
             <body><components><c d=\"hp_b\"><o {down}><vp y=\"2\"/></o></c></components></body></bodies></vehicle>"
        );
        let logic = Logic::of(&plan(&text), &mut catalog);
        let [a, b] = [logic.connectors()[0], logic.connectors()[1]];
        assert_eq!((a.kind, b.kind, a.body, b.body, a.voxel, b.voxel), (7, 8, 0, 1, [0, 0, 0], [0, 2, 0]));
        assert_eq!((a.point, b.point), ([0.0, 0.25, 0.0], [0.0, 0.25, 0.0]));
        assert_eq!((a.axis, b.axis), ([0.0, 1.0, 0.0], [0.0, -1.0, 0.0]));
        assert!(mates(a.kind, b.kind) && !mates(a.kind, a.kind) && !mates(b.kind, b.kind));
        assert!(locks(a.kind, a.point, a.side_points(), b.point, b.side_points()));
        // Turned a quarter about the mating axis, the sides do not match.
        let turned: Vec<[f64; 3]> = b.side_points().iter().map(|s| [s[2], s[1], -s[0]]).collect();
        assert!(!locks(a.kind, a.point, a.side_points(), b.point, &turned));
        // Half a turn is as good: the two sides swap.
        let half: Vec<[f64; 3]> = b.side_points().iter().map(|s| [-s[0], s[1], -s[2]]).collect();
        assert!(locks(a.kind, a.point, a.side_points(), b.point, &half));
        // Moved 0.6 m apart, no lock.
        let far = [0.0, 0.85, 0.0];
        assert!(!locks(a.kind, a.point, a.side_points(), far, b.side_points()));
        // A small connector locks within half a metre, sides or none.
        assert!(locks(types::SMALL, [0.0; 3], &[], [0.0, 0.0, 0.49], &[]) && !locks(types::SMALL, [0.0; 3], &[], [0.0, 0.0, 0.51], &[]));
        // A large one within a quarter, its four sides matched.
        assert!(mates(types::LARGE, types::LARGE) && !mates(types::GRIPPER, types::TRACK));
    }

    #[test]
    fn a_hardpoint_attracts_until_released_and_then_is_blind_for_two_seconds() {
        let mut catalog = catalog();
        // A toggle on the body's Release (node 0 of its on/off inputs).
        let text = "<vehicle><bodies><body><components>\
             <c d=\"hp_a\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c>\
             <c d=\"toggle\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"1\"/></o></c>\
             <c d=\"magnet\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"3\"/></o></c>\
             <c d=\"toggle\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"4\"/></o></c>\
             </components></body></bodies><logic_node_links>\
             <logic_node_link type=\"0\"><voxel_pos_0 x=\"1\"/><voxel_pos_1/></logic_node_link>\
             <logic_node_link type=\"0\"><voxel_pos_0 x=\"4\"/><voxel_pos_1 x=\"3\"/></logic_node_link>\
             </logic_node_links></vehicle>";
        let mut logic = Logic::of(&plan(text), &mut catalog);
        // The magnet has no electric node: it needs infinite electricity.
        logic.drive_mut().power.infinite = true;
        logic.tick();
        let [hp, magnet] = [0, 1].map(|i| logic.connectors()[i]);
        // The hardpoint attracts on its own; the magnet only when on.
        assert!(hp.is_attracting && !magnet.is_attracting);
        logic.press([1, 0, 0], [0.0; 3], true, false);
        logic.press([4, 0, 0], [0.0; 3], true, false);
        // The toggles' outputs reach the inputs one tick later; the
        // connectors take them the tick after.
        for _ in 0..3 {
            logic.tick();
        }
        assert!(!logic.connectors()[0].is_attracting && logic.connectors()[1].is_attracting);
        // Without electricity the magnet lets go.
        logic.drive_mut().power.infinite = false;
        logic.tick();
        assert!(!logic.connectors()[1].is_attracting);
        // Release let go: blind for 120 ticks more. (The toggle has no
        // battery: it takes a press with infinite electricity only.)
        logic.drive_mut().power.infinite = true;
        logic.press([1, 0, 0], [0.0; 3], true, false);
        let mut blind = 0;
        for _ in 0..200 {
            logic.tick();
            blind += usize::from(!logic.connectors()[0].is_attracting);
        }
        assert!((119..=122).contains(&blind), "{blind}");
    }

    #[test]
    fn a_connected_pair_passes_composite_on_off_and_launch() {
        let mut catalog = catalog();
        let text = "<vehicle><bodies><body><components>\
             <c d=\"hp_a\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c>\
             <c d=\"hp_b\"><o r=\"-1,0,0,0,-1,0,0,0,1\" ordinance_type=\"2\"><vp y=\"2\"/></o></c>\
             </components></body></bodies></vehicle>";
        let mut logic = Logic::of(&plan(text), &mut catalog);
        // Left out, the ordinance type is 0.
        assert_eq!(logic.connectors()[0].ordinance, 0);
        let mut sent = logic.connector_sends(0);
        sent.composite.numbers[3] = 4.5;
        sent.composite.bools = 0b101;
        logic.connector_receive(1, Some(&sent));
        let b = logic.connectors()[1];
        assert_eq!(logic.composite(b.slots.composite_out).numbers[3], 4.5);
        // The attachment sends its ordinance type, as the document sets
        // it, as the number.
        assert_eq!(logic.connector_sends(1).number, 2.0);
        // Launch sets the attachment's "Launched", which stays.
        logic.connector_receive(1, Some(&Sent { launch: true, ..sent }));
        logic.set_connected(1, true);
        logic.tick();
        assert!(logic.on_off(b.slots.connected));
        logic.connector_receive(1, None);
        logic.set_connected(1, false);
        logic.tick();
        assert!(logic.on_off(b.slots.connected) && logic.composite(b.slots.composite_out).numbers[3] == 0.0);
    }

    /// How common each kind of connection part is: in the game's own
    /// vehicles (`SW_GAME_ROM`: the presets and the missions' vehicles)
    /// and in what clients sent (`SW_DUMP_DIR`, `spawn-*.bin`). Prints
    /// counts only.
    #[test]
    fn how_common_the_connection_parts_are() {
        const KINDS: [&str; 5] = ["connector_", "magall", "door_dock_", "train_wheels", "steam_nuclear_"];
        let count = |text: &str, tally: &mut std::collections::BTreeMap<String, (usize, usize)>| {
            let mut seen = std::collections::BTreeSet::new();
            for piece in text.split("d=\"").skip(1) {
                let Some(name) = piece.split('"').next() else { continue };
                if KINDS.iter().any(|k| name.starts_with(k)) {
                    tally.entry(name.to_owned()).or_default().0 += 1;
                    seen.insert(name.to_owned());
                }
            }
            for name in seen {
                tally.entry(name).or_default().1 += 1;
            }
        };
        let files = |root: std::path::PathBuf, wanted: &dyn Fn(&str) -> bool| {
            let (mut found, mut folders) = (Vec::new(), vec![root]);
            while let Some(folder) = folders.pop() {
                let Ok(entries) = std::fs::read_dir(&folder) else { continue };
                for path in entries.flatten().map(|e| e.path()) {
                    if path.is_dir() {
                        folders.push(path);
                    } else if path.file_name().and_then(|n| n.to_str()).is_some_and(wanted) {
                        found.push(path);
                    }
                }
            }
            found
        };
        let show = |what: &str, n: usize, tally: &std::collections::BTreeMap<String, (usize, usize)>| {
            let each: Vec<String> = tally.iter().map(|(name, (parts, vehicles))| format!("{name} {parts} in {vehicles}")).collect();
            eprintln!("vehicle connection parts in {n} {what}: {}", each.join(", "));
        };
        if let Ok(rom) = std::env::var("SW_GAME_ROM") {
            let definitions = std::path::Path::new(&rom).join("data/definitions");
            let files_there = std::fs::read_dir(&definitions).map(|d| d.count()).unwrap_or(0);
            let block = std::fs::metadata(definitions.join("01_block.xml")).map(|m| m.len());
            eprintln!("vehicle definitions in {}: {files_there} files; 01_block.xml: {block:?}", definitions.display());
            let mut tally = Default::default();
            let found = files(std::path::Path::new(&rom).join("data"), &|n| n.ends_with(".xml") && !n.starts_with("definition"));
            let mut n = 0;
            for path in &found {
                if path.components().any(|c| c.as_os_str() == "definitions") {
                    continue;
                }
                n += 1;
                count(&std::fs::read_to_string(path).unwrap_or_default(), &mut tally);
            }
            show("game files", n, &tally);
        }
        if let (Ok(dump), Ok(rom)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM")) {
            let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
            let mut tally = Default::default();
            let found = files(dump.into(), &|n| n.starts_with("spawn-") && n.ends_with(".bin"));
            for path in &found {
                let sent = std::fs::read(path).unwrap_or_default();
                let Ok(t) = crate::binary::to_xml_as(&sent, &mut |name| catalog.get(name).ok().map(|d| crate::classes::Sort::of(&d))) else { continue };
                count(&t.xml, &mut tally);
            }
            show("sent vehicles", found.len(), &tally);
        }
    }

    #[test]
    fn a_magnet_pulls_within_a_metre_only() {
        assert!(pull(true, 0.1, [0.1, 0.0, 0.0], 10.0, 1.0, 1.0).is_none());
        assert!(pull(false, 0.2, [1.1, 0.0, 0.0], 10.0, 1.0, 1.0).is_none());
        let f = pull(false, 0.2, [0.5, 0.0, 0.0], 10.0, 1.0, 1.0).unwrap();
        assert!((f[0] - 0.5 * 10.0 * 0.2 * 60.0 / 1.25).abs() < 1e-4, "{f:?}");
        // Half the electricity, half the pull; a side point 0.15 of it;
        // none without.
        let half = pull(false, 0.2, [0.5, 0.0, 0.0], 10.0, 0.5, SIDE_PULL).unwrap();
        assert!((half[0] - f[0] * 0.5 * 0.15).abs() < 1e-6, "{half:?}");
        assert!(pull(false, 0.2, [0.5, 0.0, 0.0], 10.0, 0.0, 1.0).is_none());
    }

    #[test]
    fn a_fixed_partner_is_held_at_the_nearest_quarter_turn() {
        let (axis, up) = ([0.0, 1.0, 0.0], [1.0, 0.0, 0.0]);
        // Nearly the same up: held at it; nearly opposite: at its opposite.
        assert_eq!(snapped_up(axis, up, [0.9, 0.0, 0.3], 0, 0), up);
        assert_eq!(snapped_up(axis, up, [-0.9, 0.0, -0.3], 0, 0), [-1.0, 0.0, 0.0]);
        // Between: a quarter turn about the axis, to the side it leans to
        // (`axis x up` is -z here).
        assert_eq!(snapped_up(axis, up, [0.5, 0.0, -0.8], 0, 0), [0.0, 0.0, -1.0]);
        assert_eq!(snapped_up(axis, up, [0.5, 0.0, 0.8], 0, 0), [0.0, 0.0, 1.0]);
        // A pair built as it mates stays as it is, whatever the mirrors:
        // the partner's up is held where it is when it is exactly one of
        // the four (0x1402E4B83..0x1402E4DD2; the ups are those of the
        // mirrored definitions). One end mirrored in x: its up is the
        // other's opposite as built.
        let side = [0.0, 0.0, -1.0];
        for mirrors in [(0, 0), (1, 0), (0, 1), (2, 0), (0, 2), (3, 0), (1, 2), (3, 3), (4, 0)] {
            for built in [up, up.map(|c| -c), side, side.map(|c| -c)] {
                assert_eq!(snapped_up(axis, up, built, mirrors.0, mirrors.1), built, "{mirrors:?} {built:?}");
            }
        }
        // Mirrored in x, between: the side it leans to, as unmirrored.
        assert_eq!(snapped_up(axis, up, [0.5, 0.0, 0.8], 1, 0), [0.0, 0.0, 1.0]);
        assert_eq!(snapped_up(axis, up, [-0.9, 0.0, 0.3], 1, 0), [-1.0, 0.0, 0.0]);
        // The y mirror leaves the up alone (its half turn is about the up).
        assert_eq!(snapped_up(axis, up, [0.5, 0.0, 0.8], 0, 2), [0.0, 0.0, 1.0]);
        assert_eq!(snapped_up(axis, up, [0.9, 0.0, 0.3], 2, 0), up);
    }

    /// A gripper and a track as the game's (`connector_slider_gripper`,
    /// `connector_slider_track`), cut to one voxel.
    fn slider_catalog() -> Catalog {
        let mut catalog = catalog();
        let cell = || vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        let slider = |kind: u32, offset: f32| Attributes { connector_type: kind, magnet_offset: [0.0, offset, 0.0], magnet_force: 1.0, axis: [0.0, 1.0, 0.0], up: [0.0, 0.0, 1.0] };
        catalog.insert(
            "gripper",
            ComponentDefinition {
                class: CLASS_CONNECTOR,
                flags: FLAG_RELEASE,
                mass: 1.0,
                voxels: cell(),
                // Release Connector, Brake.
                nodes: vec![node(false, ON_OFF, 0), node(false, ON_OFF, 0)],
                connector: slider(types::GRIPPER, 2.0),
                ..Default::default()
            },
        );
        catalog.insert("track", ComponentDefinition { class: CLASS_CONNECTOR, flags: FLAG_RELEASE | 0x20, mass: 1.0, voxels: cell(), connector: slider(types::TRACK, 0.0), ..Default::default() });
        catalog
    }

    #[test]
    fn tracks_in_a_line_make_one_chain_headed_by_the_first() {
        let mut catalog = slider_catalog();
        // Five along z, listed from the middle; one turned about z at the
        // end of the line stops it; one alone further on heads its own.
        let mut parts = String::new();
        for z in [2, 0, 1, 3, 4] {
            parts += &format!("<c d=\"track\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp z=\"{z}\"/></o></c>");
        }
        parts += "<c d=\"track\"><o r=\"0,1,0,-1,0,0,0,0,1\"><vp z=\"5\"/></o></c>";
        parts += "<c d=\"track\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp z=\"9\"/></o></c>";
        let logic = Logic::of(&plan(&format!("<vehicle><bodies><body><components>{parts}</components></body></bodies></vehicle>")), &mut catalog);
        let c = logic.connectors();
        assert_eq!(c.iter().map(|c| c.head).collect::<Vec<_>>(), [0, 0, 0, 0, 0, 5, 6]);
        let chain = c[0].chain.unwrap();
        // Two cells ahead (z 3, 4), two behind (z 1, 0).
        assert_eq!((chain.upper, chain.lower), (0.625, -0.625));
        assert_eq!((chain.start, chain.end, chain.length), ([0.0, 0.0, -0.125], [0.0, 0.0, 1.125], 1.25));
        assert!(c[1].chain.is_none() && c[5].chain.unwrap().length == 0.25 && c[6].chain.is_some());
        // A chain mirrored in z runs the other way, and its slider reads
        // shifted.
        let flipped = Logic::of(&plan("<vehicle><bodies><body><components>\
             <c d=\"track\" t=\"4\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c>\
             <c d=\"track\" t=\"4\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp z=\"-1\"/></o></c>\
             </components></body></bodies></vehicle>"), &mut catalog);
        let chain = flipped.connectors()[0].chain.unwrap();
        assert_eq!((chain.upper, chain.lower, chain.flipped), (0.125, -0.375, true));
        assert_eq!((chain.start, chain.end), ([0.0, 0.0, 0.125], [0.0, 0.0, -0.375]));
    }

    /// Turns a client can send that lead a track's line back to its start:
    /// all noughts, and one whose steps come round (a mod's track of four
    /// cells). The line ends, and the head is in no other's.
    #[test]
    fn a_line_of_tracks_that_comes_round_ends() {
        let mut catalog = slider_catalog();
        let mut long = catalog.get("track").unwrap().as_ref().clone();
        long.voxels = (-2..2).map(|z| Voxel { position: [0, 0, z], ..long.voxels[0].clone() }).collect();
        catalog.insert("long_track", long);
        for (name, turn) in [("track", "0,0,0,0,0,0,0,0,0"), ("track", "1,0,0,0,1,0,0,0,0"), ("long_track", "1,0,0,0,1,0,0,0,1073741824")] {
            let logic = Logic::of(&plan(&format!("<vehicle><bodies><body><components><c d=\"{name}\"><o r=\"{turn}\"><vp/></o></c></components></body></bodies></vehicle>")), &mut catalog);
            let c = logic.connectors();
            assert!(c.len() == 1 && c[0].head == 0 && c[0].chain.is_some(), "{turn}: {c:?}");
        }
    }

    #[test]
    fn a_gripper_is_on_a_chain_within_a_tenth_of_a_metre_strictly_between_its_ends() {
        let (s, e) = ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        assert!(on_track(s, e, 1.0, [0.05, 0.0, 0.5]) && on_track(s, e, 1.0, [0.0, 0.099, 0.01]));
        assert!(!on_track(s, e, 1.0, [0.11, 0.0, 0.5]));
        assert!(!on_track(s, e, 1.0, [0.0, 0.0, 0.0]) && !on_track(s, e, 1.0, [0.0, 0.0, 1.05]) && !on_track(s, e, 1.0, [0.0, 0.0, -0.01]));
        assert!(!on_track(s, s, 0.0, [0.0; 3]));
        // Up along up either way, axis against axis.
        let (up, axis) = ([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]);
        assert!(gripper_aligned(up, axis, [0.0, 0.0, -1.0], [0.0, -1.0, 0.0]) && gripper_aligned(up, axis, up, [0.0, -1.0, 0.0]));
        assert!(!gripper_aligned(up, axis, up, axis) && !gripper_aligned(up, axis, [0.0, 0.2, 0.98], [0.0, -1.0, 0.0]));
    }

    #[test]
    fn a_slider_holds_a_gripper_facing_its_track_as_it_is() {
        let mut catalog = slider_catalog();
        // The track faces down, the gripper under it up.
        let logic = Logic::of(&plan("<vehicle><bodies><body><components>\
             <c d=\"track\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"5\"/></o></c>\
             <c d=\"gripper\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"3\"/></o></c>\
             </components></body></bodies></vehicle>"), &mut catalog);
        let [track, gripper] = [0, 1].map(|i| logic.connectors()[i]);
        assert_eq!(gripper.point, [0.0, 1.25, 0.0]);
        // Their ups point apart: both frames come out the same in the grid,
        // sliding along the track's -z.
        let [a, b] = gripper_frames(&gripper, &track, true);
        assert_eq!(a, [[0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]]);
        assert_eq!(a, b);
        // Unturned both, the gripper's frame is the track's turned half
        // round about the slider's x.
        let [a, b] = gripper_frames(&gripper, &gripper, false);
        assert_eq!((a, b), ([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]], [[0.0, 0.0, -1.0], [0.0, -1.0, 0.0], [-1.0, 0.0, 0.0]]));
    }

    #[test]
    fn a_gripper_brakes_where_it_is_and_lets_go_off_its_chain() {
        let mut catalog = slider_catalog();
        let text = "<vehicle><bodies><body><components>\
             <c d=\"gripper\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c>\
             <c d=\"toggle\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"1\"/></o></c>\
             </components></body></bodies></vehicle>";
        let mut logic = Logic::of(&plan(text), &mut catalog);
        logic.drive_mut().power.infinite = true;
        let brake = logic.connectors()[0].slots.input_bool;
        logic.set_connected(0, true);
        let slide = |position: f32| Some(Slide { position, upper: 0.625, lower: -0.625 });
        logic.set_slide(0, slide(0.3));
        logic.tick();
        let g = logic.connectors()[0];
        assert!(g.is_attracting && g.motor == Some((false, 0.0, 0.0)) && !g.powered);
        // Brake on: held where it is, and pulled back there.
        logic.bools[brake as usize] = true;
        logic.set_slide(0, slide(0.3));
        logic.connectors[0].tick(&mut logic.bools, 1.0, false);
        assert_eq!((logic.connectors()[0].held, logic.take_motor(0)), (0.3, Some((true, BRAKE_FORCE, 0.0))));
        logic.set_slide(0, slide(0.25));
        logic.connectors[0].tick(&mut logic.bools, 1.0, false);
        let g = logic.connectors()[0];
        assert_eq!(g.held, 0.3);
        assert!((g.motor.unwrap().2 - 0.05).abs() < 1e-6, "{:?}", g.motor);
        // Its state shows where the brake holds it.
        let mut state = [0u8; 86];
        logic.write_connector(0, &mut state);
        assert_eq!(f32::from_le_bytes(state[81..85].try_into().unwrap()), 0.3);
        // Past the chain's end it lets go; damaged, it attracts nothing.
        logic.set_slide(0, slide(0.63));
        logic.connectors[0].tick(&mut logic.bools, 1.0, false);
        assert!(!logic.connectors()[0].is_attracting && logic.connectors()[0].motor.is_none());
        logic.set_slide(0, slide(0.0));
        logic.connectors[0].tick(&mut logic.bools, 1.0, true);
        assert!(!logic.connectors()[0].is_attracting);
        logic.connectors[0].tick(&mut logic.bools, 1.0, false);
        assert!(logic.connectors()[0].is_attracting);
    }

    #[test]
    fn connected_ends_of_one_vehicle_share_electricity_and_torque() {
        let mut catalog = catalog();
        // Two electric connectors, each with an electric node; two torque
        // connectors, each with a torque node.
        let electric = |kind: u32, nodes: Vec<LogicNode>| ComponentDefinition {
            class: CLASS_CONNECTOR,
            flags: FLAG_RELEASE,
            mass: 1.0,
            voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }],
            nodes,
            connector: Attributes { connector_type: kind, magnet_offset: [0.0, 1.0, 0.0], ..Attributes::default() },
            ..Default::default()
        };
        catalog.insert("plug", electric(types::ELECTRIC, vec![node(false, crate::drive::power::ELECTRIC_NODE, 0)]));
        catalog.insert("shaft", electric(types::TORQUE, vec![node(true, 2, 0)]));
        let text = "<vehicle><bodies><body><components>\
             <c d=\"plug\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c>\
             <c d=\"plug\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"4\"/></o></c>\
             <c d=\"shaft\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"8\"/></o></c>\
             <c d=\"shaft\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"12\"/></o></c>\
             </components></body></bodies></vehicle>";
        let mut logic = Logic::of(&plan(text), &mut catalog);
        let [a, b, c, d] = [0, 1, 2, 3].map(|i| logic.connectors()[i]);
        assert!(a.electric != NONE && b.electric != NONE && a.shaft == NONE && c.shaft != NONE && d.shaft != NONE);
        logic.connector_couple(0, 1, true);
        assert_eq!(logic.drive().power.slots[a.electric as usize].partner, b.electric);
        logic.connector_couple(0, 1, false);
        assert_eq!(logic.drive().power.slots[a.electric as usize].partner, crate::drive::power::NONE);
        // Torque slots in no island are not bridged.
        logic.connector_couple(2, 3, true);
        assert_eq!(logic.drive().net.slots[c.shaft as usize].partner, crate::drive::torque::NONE);
    }
}
