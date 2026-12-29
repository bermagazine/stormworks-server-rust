//! The rope hooks (class 48, `c_scene_vehicle_component_rope_hook`, vtable
//! 0x14094B1C0): rope anchors, winches, hose and cable anchors, pulleys,
//! the net and sail anchors - the ends players and vehicles hang ropes,
//! hoses and cables between (`reference/notes/misc_classes.md`, "48
//! rope_hook").
//!
//! Read in IDA for this (v1.15.26): the constructor `sub_1402C6860`, the
//! binding of the nodes `sub_1402C7620` (by `logic_gate_subtype`,
//! `def+3652`), the state `sub_1402C71A0`, step B `sub_1402C8E40` and step C
//! `sub_1402C93B0`, and the rope's tick `sub_140433E50` and pairing
//! `sub_1404306D0` / `sub_14042FBA0` / `sub_1404301F0` as far as they write
//! into a hook.
//!
//! A hook's partners (`+2712` on its rope, `+2720` on its second rope) are
//! set only by the rope manager when a rope is made between it and another
//! hook or a character (`sub_1404306D0`: `+2712 = other`, `+2728 = 1`, or
//! `+2720` / `+2729` for a pulley's "Rope 2"), and a winch reels only in the
//! rope's tick (`+2704`, `+3260 = cable_length * 0.0002`). The ropes are
//! Bullet soft bodies (`reference/notes/read_other_forces.md`, 1.6); the
//! manager and the rope's tick are `sw-server`'s `physics::ropes`. What
//! step C hands a partner ([`Hook::sends`], [`Hook::receive`]) - on/off
//! and composite - and step B's electric link go to a partner on the same
//! vehicle in the vehicle's own tick, with the fluid along the rope
//! ([`Hook::fluid_passes`]); audio is handed by [`super::audio`], and a
//! picture's way is [`super::screens`]' (the server has no video values).

use super::{COMPOSITE, NUMBER, ON_OFF};

/// The kind of a rope node (`type="8"`).
pub const ROPE: u32 = 8;
use crate::classes::{self, StateKind};
use crate::definition::ComponentDefinition;
use crate::drive::{BodyFrame, Mount};

/// The class.
pub const CLASS_ROPE_HOOK: u32 = 48;

/// `logic_gate_subtype` of the definitions (`def+3652`).
pub mod subtypes {
    /// `rope_hook` (Rope Anchor): "Detach Rope" lets its rope go.
    pub const ANCHOR: u32 = 0;
    pub const HOSE: u32 = 1;
    pub const WINCH: u32 = 3;
    pub const PULLEY: u32 = 5;
    pub const NET: u32 = 7;
    pub const HOSE_PULLEY: u32 = 8;
    pub const CABLE_PULLEY: u32 = 9;
    pub const SAIL: u32 = 10;
}

/// What a hook's winch reels a tick at full input, per metre of its
/// `cable_length` (`sub_1402C7BC0`: `+3260 = def+876 * 0.00019999999`),
/// times its `input_velocity` (`+3248`, 1.0 when built).
pub const REEL_PER_METRE: f32 = 0.000_199_999_99;

/// A rope node of a hook: its cell in the vehicle's grid (the node's
/// `position` placed as the component is), whether it is a pulley's
/// "Rope 2" (its partner is then `+2720`), and where a rope hangs from it
/// in the grid, in metres before the body's centre of mass is taken off
/// (`sub_1403D4B40`: `0.25 cell + R constraint_pos_parent` and, for a
/// pulley, `0.1` along the node's facing, mirrored; else `R
/// rope_hook_offset`, negated when mirrored in y).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RopeNode {
    pub cell: [i32; 3],
    /// The node's `position` in the definition (what request 83 names it
    /// by: `sub_1402C6F00`).
    pub local: [i32; 3],
    pub second: bool,
    /// Its label is "Rope 1": the rope's tick writes the length of a
    /// pulley's lone rope into the first number output then, else into the
    /// second (`sub_140433E50` 0x140435C4A.., `strcmp` with "Rope 1").
    pub first: bool,
    pub at: [f32; 3],
}

/// The hook at the other end of a rope (`+2712`, or `+2720` for a
/// pulley's "Rope 2"): which vehicle and which of its hooks, its subtype,
/// and whether this hook is that one's "Rope 2" partner (`partner+2720 ==
/// this`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Partner {
    pub vehicle: u32,
    pub hook: u32,
    pub subtype: u32,
    pub second: bool,
    /// The partner is on the same vehicle: the vehicle's own tick hands it
    /// what step C gives.
    pub local: bool,
}

/// A part that is no hook but takes a rope of its vehicle's rope links
/// (`sub_14042CF50`): two gun parts (class 44, `vt+304` - the flexible
/// belts) are joined by `sub_140431B70`, two steam parts (class 53,
/// `vt+416` - the coal chutes) by `sub_140432000`. Its rope hangs from its
/// first rope node (`vt+952(0)`), wherever the link meets it
/// (`sub_1403D50C0`): `0.25 cell + R constraint_pos_parent + R (mirror
/// signs * rope_hook_offset)`, each axis's sign its own mirror bit, the
/// parent not mirrored; the body's centre of mass is the caller's to take
/// off.
#[derive(Debug, Clone, PartialEq)]
pub struct RopePart {
    pub class: u32,
    /// The body of the vehicle's document it is on, and its place there.
    pub body: u32,
    pub component: u32,
    /// The cells of its rope nodes, which links name it by.
    pub cells: Vec<[i32; 3]>,
    /// Where its rope hangs from, in metres in the grid.
    pub at: [f32; 3],
}

/// The classes of [`RopePart`]s.
pub const CLASS_WEAPON: u32 = 44;
pub const CLASS_STEAM: u32 = 53;

impl RopePart {
    /// A part of class 44 or 53 with a rope node.
    pub fn new(definition: &ComponentDefinition, component: &crate::blueprint::ComponentPlan, place: (u32, u32)) -> Option<RopePart> {
        if definition.class != CLASS_WEAPON && definition.class != CLASS_STEAM {
            return None;
        }
        let cells: Vec<[i32; 3]> = definition.nodes.iter().filter(|n| n.kind == ROPE).map(|n| component.place(n.position)).collect();
        let first = *cells.first()?;
        let r = component.rotation.map(|v| v as f32);
        let turn = |v: [f32; 3]| [0, 1, 2].map(|i| v[0] * r[i] + v[1] * r[3 + i] + v[2] * r[6 + i]);
        let signs: [f32; 3] = [1u8, 2, 4].map(|bit| if component.mirror & bit != 0 { -1.0 } else { 1.0 });
        let parent = turn(definition.drive.constraint_pos_parent);
        let offset = turn([0, 1, 2].map(|i| signs[i] * definition.rope_hook_offset[i]));
        let at = [0, 1, 2].map(|i| first[i] as f32 * 0.25 + parent[i] + offset[i]);
        Some(RopePart { class: definition.class, body: place.0, component: place.1, cells, at })
    }
}

/// What a hook draws a tick while its winch reels (`sub_1402C8E40`,
/// 0x1402C8F5E: `sub_140203BB0(+424, 0.0099999998)`).
pub const REEL_DRAW: f32 = 0.0099999998;

/// Which slot of the class's state a node of the definition is bound to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slot {
    InputBool,
    WinchDown,
    WinchUp,
    WinchRelease,
    OutputBool,
    InputFloat,
    OutputFloat,
    OutputFloatSecondary,
    InputComposite,
    OutputComposite,
}

impl Slot {
    /// The name of its field in the state (`sub_1402C71A0`).
    pub fn field(self) -> &'static str {
        match self {
            Slot::InputBool => "input_bool",
            Slot::WinchDown => "winch_down",
            Slot::WinchUp => "winch_up",
            Slot::WinchRelease => "winch_release",
            Slot::OutputBool => "output_bool",
            Slot::InputFloat => "input_float",
            Slot::OutputFloat => "output_float",
            Slot::OutputFloatSecondary => "output_float_secondary",
            Slot::InputComposite => "input_composite",
            Slot::OutputComposite => "output_composite",
        }
    }
}

/// The slots a hook of `subtype` binds to its definition's nodes, in the
/// order of `sub_1402C7620`, as the logic binds them (the n-th of a
/// direction and kind takes the n-th node): composite in and out (node 0
/// each); by subtype the on/off inputs - a winch's "down", "up", the plain
/// input, "release"; a net's input, "down", "up"; the others' input, and
/// pulleys none -, the winch's number in and out, the pulleys' two numbers
/// out; then the on/off out (node 0). Rope, electric, fluid, video and audio
/// nodes are not slots of the logic here.
pub fn slots(subtype: u32) -> &'static [(bool, u32, Slot)] {
    match subtype {
        subtypes::WINCH => &WINCH,
        subtypes::PULLEY | subtypes::HOSE_PULLEY | subtypes::CABLE_PULLEY => &PULLEY,
        subtypes::NET => &NET,
        _ => &OTHER,
    }
}

const WINCH: [(bool, u32, Slot); 9] = [
    (false, COMPOSITE, Slot::InputComposite),
    (true, COMPOSITE, Slot::OutputComposite),
    (false, ON_OFF, Slot::WinchDown),
    (false, ON_OFF, Slot::WinchUp),
    (false, ON_OFF, Slot::InputBool),
    (false, ON_OFF, Slot::WinchRelease),
    (true, NUMBER, Slot::OutputFloat),
    (false, NUMBER, Slot::InputFloat),
    (true, ON_OFF, Slot::OutputBool),
];
const PULLEY: [(bool, u32, Slot); 5] = [
    (false, COMPOSITE, Slot::InputComposite),
    (true, COMPOSITE, Slot::OutputComposite),
    (true, NUMBER, Slot::OutputFloat),
    (true, NUMBER, Slot::OutputFloatSecondary),
    (true, ON_OFF, Slot::OutputBool),
];
const NET: [(bool, u32, Slot); 6] = [
    (false, COMPOSITE, Slot::InputComposite),
    (true, COMPOSITE, Slot::OutputComposite),
    (false, ON_OFF, Slot::InputBool),
    (false, ON_OFF, Slot::WinchDown),
    (false, ON_OFF, Slot::WinchUp),
    (true, ON_OFF, Slot::OutputBool),
];
const OTHER: [(bool, u32, Slot); 4] = [
    (false, COMPOSITE, Slot::InputComposite),
    (true, COMPOSITE, Slot::OutputComposite),
    (false, ON_OFF, Slot::InputBool),
    (true, ON_OFF, Slot::OutputBool),
];

/// The logic's slot list of a hook ([`slots`] without the names).
pub fn slot_kinds(subtype: u32) -> &'static [(bool, u32)] {
    const W: [(bool, u32); 9] = strip(&WINCH);
    const P: [(bool, u32); 5] = strip(&PULLEY);
    const N: [(bool, u32); 6] = strip(&NET);
    const O: [(bool, u32); 4] = strip(&OTHER);
    match subtype {
        subtypes::WINCH => &W,
        subtypes::PULLEY | subtypes::HOSE_PULLEY | subtypes::CABLE_PULLEY => &P,
        subtypes::NET => &N,
        _ => &O,
    }
}

const fn strip<const N: usize>(list: &[(bool, u32, Slot)]) -> [(bool, u32); N] {
    let mut out = [(false, 0); N];
    let mut i = 0;
    while i < N {
        out[i] = (list[i].0, list[i].1);
        i += 1;
    }
    out
}

/// A hook in a vehicle's logic.
#[derive(Debug, Clone, PartialEq)]
pub struct Hook {
    pub subtype: u32,
    /// Its slots' places in the logic's lists, in the order of [`slots`],
    /// and whether the definition has the node of each (`sub_1402368E0`
    /// found one: the original's link pointer is not null).
    pub places: Vec<u32>,
    pub bound: Vec<bool>,
    /// Its cell from the body's centre of mass (`0.25 vp - com`).
    pub mount: Mount,
    /// Its cell (`vp`).
    pub voxel: [i32; 3],
    /// The hook wants its rope let go (`+4744`): "Detach Rope" of an anchor,
    /// "release" of a winch; the damage setter (`sub_1402C8E10`) too. The
    /// rope manager clears it when it makes a rope.
    pub detach: bool,
    /// The world position of its cell (`+4752`, step B).
    pub world: [f64; 3],
    /// The winch input as the rope's tick reads it (`+2584`, step C):
    /// `input_float` held to -1..1.
    pub reel: f32,
    /// "down" and "up" as the rope's tick reads them (`+2624`, `+2664`).
    pub down: bool,
    pub up: bool,
    /// A net's input (`+4776`) and how deep it is in the water (`+4780`):
    /// `clamp(2 (0.25 - (y - wave)), 0, 1)`; a sail's input (`+4784`).
    pub net_input: bool,
    pub net_depth: f32,
    pub sail_input: bool,
    /// A sail hook's base colour (`comp+96`): the sail's, when it is the
    /// sail's first corner.
    pub sail_colour: [u8; 4],
    /// The rope's tick set it reeling (`+2704`): it draws then.
    pub reeling: bool,
    /// The body of the vehicle's document it is on, and its place there.
    pub body: u32,
    pub component: u32,
    /// Its rope nodes, in the definition's order.
    pub ropes: Vec<RopeNode>,
    /// `cable_length` (`def+876`), and the reel a tick at full input
    /// (`+3260 * +3248`).
    pub cable_length: f32,
    pub reel_step: f32,
    /// The hooks at the other ends of its ropes (`+2712`, `+2720`) and
    /// whether it is the end that pushes fluid along each (`+2728`,
    /// `+2729`).
    pub partners: [Option<Partner>; 2],
    pub owner: [bool; 2],
    /// Its two number outputs' values (`+2464`, `+2520`): the rope's
    /// length, written by the rope manager.
    pub lengths: [f32; 2],
    /// Its two electric slots (`+424`, `+496`), in the vehicle's grid,
    /// and its two fluid slots (`+2328`, `+2384`).
    pub electric: [u32; 2],
    pub fluid: [u32; 2],
    /// `bool_a_to_b`, `bool_b_to_a` (`+3288`, `+3289`): what a cable
    /// pulley carries across from one rope to the other.
    pub a_to_b: bool,
    pub b_to_a: bool,
    /// A pulley's slip between its two ropes (`+3268`, `sub_1404376F0`):
    /// what passes from the one to the other a tick, kept from tick to
    /// tick.
    pub slip: f32,
}

impl Hook {
    pub fn new(definition: &ComponentDefinition, places: &[u32], bound: &[bool], voxel: [i32; 3], mount: Mount) -> Hook {
        Hook {
            subtype: definition.logic_gate_subtype,
            places: places.to_vec(),
            bound: bound.to_vec(),
            mount,
            voxel,
            detach: false,
            world: [0.0; 3],
            reel: 0.0,
            down: false,
            up: false,
            net_input: false,
            net_depth: 0.0,
            sail_input: false,
            sail_colour: [0xFF; 4],
            reeling: false,
            body: 0,
            component: 0,
            ropes: Vec::new(),
            cable_length: definition.moving.cable_length,
            reel_step: definition.moving.cable_length * REEL_PER_METRE,
            partners: [None; 2],
            owner: [false; 2],
            lengths: [0.0; 2],
            electric: [crate::drive::power::NONE; 2],
            fluid: [crate::fluid::NONE; 2],
            a_to_b: false,
            b_to_a: false,
            slip: 0.0,
        }
    }

    /// Its rope nodes and its body, as the vehicle places it, and its
    /// `input_velocity` (`+3248`; 1.0 when the vehicle states none).
    pub fn place_ropes(&mut self, definition: &ComponentDefinition, component: &crate::blueprint::ComponentPlan, at: (u32, u32), input_velocity: Option<f32>) {
        (self.body, self.component) = at;
        self.reel_step = self.cable_length * REEL_PER_METRE * input_velocity.unwrap_or(1.0);
        let r = component.rotation.map(|v| v as f32);
        let turn = |v: [f32; 3]| [0, 1, 2].map(|i| v[0] * r[i] + v[1] * r[3 + i] + v[2] * r[6 + i]);
        let signs: [f32; 3] = [1u8, 2, 4].map(|bit| if component.mirror & bit != 0 { -1.0 } else { 1.0 });
        let parent = turn([0, 1, 2].map(|i| definition.drive.constraint_pos_parent[i] * signs[i]));
        let pulley = matches!(self.subtype, subtypes::PULLEY | subtypes::HOSE_PULLEY | subtypes::CABLE_PULLEY);
        self.ropes.clear();
        for (index, node) in definition.nodes.iter().enumerate() {
            if node.kind != ROPE {
                continue;
            }
            let cell = component.place(node.position);
            // 0x1403D5517..: a pulley's facing (orientation 0..5: +x -x +y
            // -y +z -z) times 0.1, mirrored; the others' offset.
            let extra = if pulley {
                let facing = definition.node_orientations.get(index).copied().unwrap_or(0);
                let dir: [f32; 3] = match facing {
                    1 => [-1.0, 0.0, 0.0],
                    2 => [0.0, 1.0, 0.0],
                    3 => [0.0, -1.0, 0.0],
                    4 => [0.0, 0.0, 1.0],
                    5 => [0.0, 0.0, -1.0],
                    _ => [1.0, 0.0, 0.0],
                };
                turn([0, 1, 2].map(|i| signs[i] * (dir[i] * 0.1)))
            } else {
                let sign = signs[1];
                turn(definition.rope_hook_offset.map(|v| v * sign))
            };
            let at = [0, 1, 2].map(|i| cell[i] as f32 * 0.25 + parent[i] + extra[i]);
            let second = definition.node_labels.get(index).is_some_and(|l| l == "Rope 2");
            let first = definition.node_labels.get(index).is_some_and(|l| l == "Rope 1");
            self.ropes.push(RopeNode { cell, local: node.position, second, first, at });
        }
    }

    /// The place in the logic's lists of one of its slots, if its
    /// definition has the node.
    pub fn slot_place(&self, slot: Slot) -> Option<u32> {
        self.place(slot).filter(|(_, bound)| *bound).map(|(p, _)| p)
    }

    /// Its slot's place whether or not the definition has the node.
    pub fn slot_index(&self, slot: Slot) -> Option<u32> {
        self.place(slot).map(|(p, _)| p)
    }

    /// Its body's centre of mass from the origin of the grid.
    pub fn set_centre(&mut self, centre: [f32; 3]) {
        self.mount = Mount::new(self.voxel, self.mount.rotation.map(|v| v as i32), self.mount.mirror, centre);
    }

    fn place(&self, slot: Slot) -> Option<(u32, bool)> {
        let i = slots(self.subtype).iter().position(|s| s.2 == slot)?;
        Some((*self.places.get(i)?, self.bound.get(i).copied().unwrap_or(false)))
    }

    fn on(&self, slot: Slot, bools: &[bool]) -> bool {
        self.place(slot).is_some_and(|(p, _)| bools.get(p as usize).copied().unwrap_or(false))
    }

    /// Step B (`sub_1402C8E40`) without a partner: where it is, the draw
    /// of a reeling winch, the wish to let its rope go, a net's input and
    /// depth, a sail's input. `frame` is its body's, `water` the height of
    /// the sea at a point (`sub_1401D2B30`). Returns what to draw from its
    /// electric slot (`+424`).
    pub fn step_b(&mut self, bools: &[bool], frame: Option<&BodyFrame>, water: impl Fn(f64, f64) -> f64) -> f32 {
        if let Some(f) = frame {
            // 0x1402C8E7A: `0.25 vp - com` through the body's matrix.
            let p = self.mount.position.map(f64::from);
            let a = f.axes.map(|v| v.map(f64::from));
            self.world = [0, 1, 2].map(|k| ((p[0] * a[0][k] + p[1] * a[1][k]) + p[2] * a[2][k]) + f.centre[k]);
        }
        let draw = if self.reeling { REEL_DRAW } else { 0.0 };
        let input = self.on(Slot::InputBool, bools);
        if input && self.subtype == subtypes::ANCHOR {
            self.detach = true;
        }
        if self.subtype == subtypes::NET {
            self.net_input = input;
            if frame.is_some() {
                let height = water(self.world[0], self.world[2]) as f32;
                let above = self.world[1] - f64::from(height);
                let above = above as f32;
                self.net_depth = ((0.25 - above) + (0.25 - above)).max(0.0).min(1.0);
            }
        }
        if self.subtype == subtypes::SAIL {
            self.sail_input = input;
        }
        if self.on(Slot::WinchRelease, bools) && self.subtype == subtypes::WINCH {
            self.detach = true;
        }
        draw
    }

    /// Step C (`sub_1402C93B0`) without a partner: a winch's "down" and
    /// "up" latched for the rope when it has both nodes (0x1402C93C4), its
    /// number input held to -1..1 when it has that node (0x1402C93EA).
    pub fn step_c(&mut self, bools: &[bool], numbers: &[f32]) {
        if let (Some((down, true)), Some((up, true))) = (self.place(Slot::WinchDown), self.place(Slot::WinchUp)) {
            self.down = bools[down as usize];
            self.up = bools[up as usize];
        }
        if let Some((input, true)) = self.place(Slot::InputFloat) {
            self.reel = crate::drive::bounded(numbers[input as usize], -1.0, 1.0);
        }
    }

    /// What step C hands each partner (0x1402C9408.., 0x1402C9690..): to
    /// the first (`+2712`) its on/off - a cable pulley its `bool_b_to_a`,
    /// the others their input - and its composite input (none from a
    /// cable pulley, whose composite is its own buffer); to the second
    /// (`+2720`) a cable pulley's `bool_a_to_b`, the others off and no
    /// composite. Only while both ends are damaged less than 5 (the
    /// caller's test).
    pub fn sends(&self, bools: &[bool], composites: &[crate::chip::Composite]) -> [Option<(Partner, bool, Option<crate::chip::Composite>)>; 2] {
        let cable = self.subtype == subtypes::CABLE_PULLEY;
        let input = self.on(Slot::InputBool, bools);
        let composite = self.place(Slot::InputComposite).and_then(|(p, _)| composites.get(p as usize).copied());
        [
            self.partners[0].map(|p| (p, if cable { self.b_to_a } else { input }, if cable { None } else { composite })),
            self.partners[1].map(|p| (p, cable && self.a_to_b, None)),
        ]
    }

    /// What it takes from a partner's [`Hook::sends`]: into a cable
    /// pulley's `bool_b_to_a` when it is that pulley's "Rope 2" end, else
    /// its `bool_a_to_b`; into the others' on/off output and composite
    /// output (`+968`, `+752`). `second` is the sender's
    /// [`Partner::second`].
    pub fn receive(&mut self, second: bool, value: bool, composite: Option<crate::chip::Composite>, bools: &mut [bool], composites: &mut [crate::chip::Composite]) {
        if self.subtype == subtypes::CABLE_PULLEY {
            if second {
                self.b_to_a = value;
            } else {
                self.a_to_b = value;
            }
            return;
        }
        if let Some(p) = self.slot_index(Slot::OutputBool) {
            if let Some(b) = bools.get_mut(p as usize) {
                *b = value;
            }
        }
        if let (Some(c), Some(p)) = (composite, self.slot_index(Slot::OutputComposite)) {
            if let Some(slot) = composites.get_mut(p as usize) {
                *slot = c;
            }
        }
    }

    /// Step C's fluid along each rope it owns (0x1402C95D9.., `+2728` /
    /// `+2729`): `sub_1402027B0(own slot, partner's, head 0, opening, both
    /// ways, all)` into the partner's first fluid slot, or its second when
    /// it is a hose pulley whose "Rope 2" this is; the opening 1.0 from a
    /// hose pulley, else 0.5. Returns (own slot, partner's, opening) for
    /// each, with the partner's two slots given.
    pub fn fluid_passes(&self, k: usize, partner: &Partner, theirs: [u32; 2]) -> Option<(u32, u32, f32)> {
        if !self.owner[k] {
            return None;
        }
        let into = if partner.subtype == subtypes::HOSE_PULLEY && partner.second { theirs[1] } else { theirs[0] };
        let opening = if self.subtype == subtypes::HOSE_PULLEY { 1.0 } else { 0.5 };
        Some((self.fluid[k], into, opening))
    }

    /// The end of step C with a first partner (0x1402C966F..): a damage
    /// above 5, or no power on its electric slot, lets its winch's latches
    /// go.
    pub fn unlatch(&mut self, damage: u32, level: f32) {
        if self.partners[0].is_some() && (damage > 5 || level == 0.0) {
            self.down = false;
            self.up = false;
        }
    }

    /// What a hook gives a partner at the other end of its rope in step C
    /// (0x1402C9408..0x1402C9690), by its partner's kind: its on/off input
    /// goes to the partner's on/off output - or, to a cable pulley, into
    /// `bool_a_to_b` / `bool_b_to_a` (`+3288` / `+3289`) by which end it
    /// is -, its composite input to the partner's composite output. Fluid
    /// and audio go the same way ([`super::audio`]), video too; there are no
    /// such slots here.
    pub fn relay(&self, bools: &[bool]) -> bool {
        self.on(Slot::InputBool, bools)
    }

    /// Its state's slot values, at the places of the class's fields
    /// (`sub_1402C71A0`); `state` begins with the component's damage.
    pub fn write_state(&self, state: &mut [u8], bools: &[bool], numbers: &[f32], composites: &[crate::chip::Composite]) {
        let Some(fields) = classes::state_fields(CLASS_ROPE_HOOK) else { return };
        if state.len() != 4 + fields.iter().map(|f| f.kind.size()).sum::<usize>() {
            return;
        }
        let mut at = 4;
        for field in fields {
            let size = field.kind.size();
            // The number outputs' values are the rope's length
            // (`+2464`, `+2520`, written by the rope manager) whether or
            // not the definition has the node (`sub_1402C71A0` writes the
            // slots `+2440`, `+2496` as they are); a cable pulley's
            // carried on/offs (`+3288`, `+3289`).
            let own = match field.name {
                "output_float" => Some(self.lengths[0]),
                "output_float_secondary" => Some(self.lengths[1]),
                _ => None,
            };
            if let (Some(v), StateKind::SlotFloat) = (own, field.kind) {
                state[at + 4..at + 8].copy_from_slice(&v.to_le_bytes());
                at += size;
                continue;
            }
            if matches!(field.kind, StateKind::Bool) && (field.name == "bool_a_to_b" || field.name == "bool_b_to_a") {
                state[at] = u8::from(if field.name == "bool_a_to_b" { self.a_to_b } else { self.b_to_a });
                at += size;
                continue;
            }
            let slot = slots(self.subtype).iter().position(|s| s.2.field() == field.name).and_then(|i| self.places.get(i).copied());
            if let Some(place) = slot {
                let value = at + 4;
                match field.kind {
                    StateKind::SlotBool => state[value] = u8::from(bools[place as usize]),
                    StateKind::SlotFloat => state[value..value + 4].copy_from_slice(&numbers[place as usize].to_le_bytes()),
                    StateKind::SlotComposite => {
                        let c = &composites[place as usize];
                        state[value..value + 4].copy_from_slice(&c.bools.to_le_bytes());
                        for (channel, n) in c.numbers.iter().enumerate() {
                            state[value + 4 + 4 * channel..value + 8 + 4 * channel].copy_from_slice(&n.to_le_bytes());
                        }
                    }
                    _ => {}
                }
            }
            at += size;
        }
    }

    /// The other way about.
    pub fn read_state(&mut self, state: &[u8], bools: &mut [bool], numbers: &mut [f32], composites: &mut [crate::chip::Composite]) {
        let Some(fields) = classes::state_fields(CLASS_ROPE_HOOK) else { return };
        if state.len() != 4 + fields.iter().map(|f| f.kind.size()).sum::<usize>() {
            return;
        }
        let mut at = 4;
        for field in fields {
            match (field.name, field.kind) {
                ("output_float", StateKind::SlotFloat) => self.lengths[0] = crate::state::f32_at(state, at + 4),
                ("output_float_secondary", StateKind::SlotFloat) => self.lengths[1] = crate::state::f32_at(state, at + 4),
                ("bool_a_to_b", StateKind::Bool) => self.a_to_b = state[at] != 0,
                ("bool_b_to_a", StateKind::Bool) => self.b_to_a = state[at] != 0,
                _ => {
                    if let Some(place) = slots(self.subtype).iter().position(|s| s.2.field() == field.name).and_then(|i| self.places.get(i).copied()) {
                        match field.kind {
                            StateKind::SlotBool => bools[place as usize] = state[at + 4] != 0,
                            StateKind::SlotFloat => numbers[place as usize] = crate::state::f32_at(state, at + 4),
                            StateKind::SlotComposite => composites[place as usize] = crate::state::composite_at(state, at + 4),
                            _ => {}
                        }
                    }
                }
            }
            at += field.kind.size();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hook(subtype: u32, bound: &[bool]) -> Hook {
        let definition = ComponentDefinition { class: CLASS_ROPE_HOOK, logic_gate_subtype: subtype, ..Default::default() };
        let places: Vec<u32> = (0..slots(subtype).len() as u32).collect();
        Hook::new(&definition, &places, bound, [0, 4, 0], Mount::new([0, 4, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3]))
    }

    #[test]
    fn the_hooks_bind_their_nodes_by_subtype() {
        // A winch: down, up, the plain input, release (`sub_1402C7620` case 3).
        let kinds: Vec<_> = slot_kinds(subtypes::WINCH).iter().filter(|s| !s.0 && s.1 == ON_OFF).collect();
        assert_eq!(kinds.len(), 4);
        assert_eq!(slots(subtypes::WINCH)[2].2, Slot::WinchDown);
        // Pulleys have no on/off input; anchors one.
        assert!(!slot_kinds(subtypes::PULLEY).iter().any(|s| !s.0 && s.1 == ON_OFF));
        assert_eq!(slot_kinds(subtypes::ANCHOR).iter().filter(|s| !s.0 && s.1 == ON_OFF).count(), 1);
        assert_eq!(slot_kinds(subtypes::NET).len(), 6);
    }

    #[test]
    fn steps_b_and_c_of_a_hook_without_a_rope() {
        // An anchor's "Detach Rope" lets its rope go, and stays so.
        let mut a = hook(subtypes::ANCHOR, &[false, false, true, true]);
        let mut bools = vec![false; 4];
        assert_eq!(a.step_b(&bools, None, |_, _| 0.0), 0.0);
        assert!(!a.detach);
        bools[2] = true;
        a.step_b(&bools, None, |_, _| 0.0);
        bools[2] = false;
        a.step_b(&bools, None, |_, _| 0.0);
        assert!(a.detach);
        // A winch: "release" lets go; "down" and "up" latched when both
        // nodes exist; the number held to -1..1.
        let mut w = hook(subtypes::WINCH, &[true; 9]);
        let mut bools = vec![false; 9];
        let mut numbers = vec![0.0; 9];
        bools[2] = true;
        bools[5] = true;
        numbers[7] = 3.0;
        w.step_b(&bools, None, |_, _| 0.0);
        w.step_c(&bools, &numbers);
        assert!(w.detach && w.down && !w.up && w.reel == 1.0);
        // Reeling (set by the rope's tick) draws 0.01.
        w.reeling = true;
        assert_eq!(w.step_b(&bools, None, |_, _| 0.0), REEL_DRAW);
        // A net 1 m up with the sea at 0.9: 0.25 - 0.1 twice.
        let mut n = hook(subtypes::NET, &[true; 6]);
        let frame = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        n.step_b(&[false; 6], Some(&frame), |_, _| 0.9);
        assert!((n.world[1] - 1.0).abs() < 1e-9 && (n.net_depth - 0.3).abs() < 1e-5, "{n:?}");
    }
}
