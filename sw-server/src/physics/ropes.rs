//! The rope manager (`c_scene_ropes`, `PS+21032`): the ropes vehicles hang
//! between their rope hooks (class 48, `sw_core::logic::hook`) - hooks,
//! winches, pulleys, hoses, cables -, the ropes of flexible belts and coal
//! chutes, and the sails ([`sails`]). Read in the original
//! (v1.15.26; `reference/notes/read_other_forces.md` 1.6, 1.7):
//!
//! * a spawn (`sub_140460E20`, `sub_1405FF0A0`): every logic link of type 8
//!   of the document, its first end in the vehicle the link went with, its
//!   second looked for in every vehicle the document was cut into, becomes
//!   a pending rope record (`+32`, `+320 = 1`, length 0; event 184 to the
//!   peers) - unless its type by the two hooks' subtypes is a net's (7) or
//!   a sail's (10), whose links are gathered into four-cornered nets and
//!   sails, or 11 / 12, which make nothing. No distance limit here.
//! * a vehicle's physics is ready (`sub_14042CF50`): each pending record
//!   whose two vehicles are both in the world becomes a rope - two hooks
//!   by `sub_140431200` (paired, the length the anchors' distance), two gun
//!   parts by `sub_140431B70` (each the other's `+984`), two steam parts by
//!   `sub_140432000`; others stay pending. The rope is a soft body of 16
//!   nodes (`sub_140428FC0`: `create_rope` of resolution 14 through
//!   `sub_1400F66F0`), its first node held to the first end's body, its
//!   last to the second's, of 20 kg (1 kg for type 6), with no damping
//!   (`event_set_softbody_damping` 0, 0.01 for a net's). (`max(20, 0.1 *
//!   the lighter end)` is `sub_1404289F0`'s, the ropes a character makes,
//!   `sub_14042F4A0` / `sub_14042F870`; not a vehicle's.)
//! * each tick, after the vehicles' logic (`sub_140433E50`, from the world
//!   tick `sub_1404F34E0`): a rope whose hook wants to let go
//!   (`+4744`) goes (`sub_140437BF0`, `sub_14043B5B0`: the hooks' outputs
//!   and partners cleared, `sub_1402C7010` / `sub_1402C7040`); else its
//!   nodes in the sea get lift when its middle node is in it, the two
//!   bodies of a rope between two hooks are pulled together by `min mass *
//!   stretch` when the hooks are farther apart than the rope is long, the
//!   rest length is set, a winch's rope is reeled, a pulley shares the
//!   length of its two ropes by their anchors' pull (`sub_1404376F0`), and
//!   the hooks' number outputs are the length.
//! * a vehicle leaves (`sub_14042F3B0`): its ropes to other vehicles go,
//!   their far hooks let go; its own go with it. When it is only unloaded
//!   (`sub_14042E370`, v1.15.33 `sub_140482090`) a rope between two hooks
//!   goes back to the pending records with its length, a character's is
//!   gone; the nets and sails go back too.
//!
//! What step C of a hook hands its partner on the same vehicle is put
//! there by the vehicle's own tick; across two vehicles it is handed here,
//! after both ticked: on/off, composite, the fluid the owner end moves
//! (`sub_1402027B0`), and the electric link (step B's `+472`), which the
//! connections carry as a shared store ([`Ropes::electric`]).
//!
//! A player's character takes and hangs ropes with a rope, hose or cable
//! in its hand (request 83 `use_rope_hook`, applied as event 34 by
//! `sub_1405F3130`, [`Ropes::use_hook`]): a rope from a hook to the
//! character (`sub_14042FBA0`), a free one (`+124`) when its item has no
//! length; a held rope hung on a second hook becomes a rope between the
//! two hooks (`sub_140433710`, `sub_1404306D0`); taken off a hook, a rope
//! between two hooks is a free rope from the other hook to the character.
//! The nets ([`nets`]) and sails ([`sails`]) are four-cornered records of
//! their own.
//!
//! The fishing rod's line (type 6) is `super::angling`'s. Not ported
//! here: the
//! rope a character's state brings back (`sub_1404301F0`, same caller),
//! the ropes' drawn meshes (`sub_1404361A0`), the belts' and chutes' curves
//! (`sub_14043AAD0`, `+1256` of a chute), the coal networks a chute's rope
//! joins (`sub_1403D94E0`: not checked against `sw_core::steam`), and what a
//! net catches (events 189 `net_capture`, 190 `net_release`).
//! Event 185 `sync_rope` (both ends and the length) is told of each rope
//! of a vehicle whenever the event-46 scheduler picked it (its `ctx+168`
//! notification, `c_scene_ropes` slot 5 `sub_14042EC20`,
//! [`Ropes::sync`]). Event 184 `create_rope` is told at the spawn, before
//! its vehicles are in the world ([`Ropes::tell_spawn`]), as the original
//! does; a record not told then (a vehicle that comes into the world
//! otherwise) when its second end's vehicle comes in
//! ([`Ropes::take_told`]). Only for ends something can hang from (the
//! original also for a link whose ends are other components, a record
//! that never becomes a rope). The nets' and sails' events (187, 188, 191,
//! 192) go the same way, and who joins gets every record there is
//! ([`told`]).

mod held;
mod nets;
mod sails;
mod scripted;
mod told;

pub(crate) use held::UseHook;

use sw_core::hash::HashSet;
use sw_core::logic::hook::{self, Partner};
use sw_core::space::{BodyId, RopeId, Space, Wake};
use sw_proto::ropes::Corner;
use sw_proto::Event;

use super::rooms::Rooms;
use super::Body;
use crate::vehicle::Vehicle;

/// The farthest apart two anchors may be for a rope to be made between
/// them by `sub_1404306D0` (length 0 asks for 40) and the longest a free
/// rope grows (`+124`).
pub const LONGEST: f32 = 40.0;
/// The rope's soft body (`sub_140428FC0`): resolution 14, 16 nodes.
pub const RES: u32 = 14;
/// What a vehicle's rope weighs (`sub_140428FC0`: 20.0, 1.0 for type 6).
pub const MASS: f32 = 20.0;
pub const TYPE6_MASS: f32 = 1.0;
/// What a static body counts as, and below which mass a body is one
/// (`obj+8 < 0.0001`).
pub const STATIC_MASS: f32 = 100_000.0;
pub const NO_MASS: f32 = 0.000_099_999_997;
/// The soft body's damping: 0, a net's 0.01 (`sub_1400F7E90`).
pub const DAMPING: f64 = 0.0;
pub const NET_DAMPING: f64 = 0.009_999_999_776_482_582;
/// A node's lift in the sea: `s / 60 * 1500 * mass / nodes` newtons upward
/// for `s` metres under (held to 1) (`sub_140433E50`).
pub const LIFT: f32 = 1500.0;
/// The reel input below which a winch takes its "down" and "up" latches
/// instead (`|+2584| >= 0.1`), and the shortest it reels to (0.1).
pub const REEL_DEAD: f32 = 0.1;
/// A free rope's length follows its span plus slack by this share a tick
/// (`+136 += 0.6 (min(span + +132, 40) - +136)`).
pub const FREE_FOLLOW: f32 = 0.600_000_02;
/// `+132`, as every record is made (v1.15.33 `sub_140494C40`).
pub const FREE_SLACK: f32 = 0.349_999_99;
/// A pulley (`sub_1404376F0`): the two anchors' pull told apart at most
/// by 100, turned into slip by 0.001, the slip carried over times 0.96 and
/// held to 0.5 a tick; no rope is let shorter than 0.1.
pub const PULLEY_PULL: f32 = 100.0;
pub const PULLEY_SLIP: f32 = 0.001;
pub const PULLEY_KEEP: f32 = 0.959_999_99;
pub const PULLEY_MOST: f32 = 0.5;

/// What a rope end hangs from.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Holder {
    /// A hook of the vehicle's logic and which of its rope nodes; whether
    /// that node is labelled "Rope 1"; whether the hook has two rope nodes
    /// (`vt+952(0)` and `vt+952(1)` both bound: the pulleys).
    Hook { hook: u32, second: bool, first: bool, two: bool, subtype: u32, cable_length: f32 },
    /// A part that is no hook (`hook::RopePart`): a gun part (44) or a
    /// steam part (53).
    Part { class: u32 },
    /// A player's character (`+48`, by its object id): the rope hangs from
    /// the centre of its standing body (`entity+1144`).
    Character { id: u32 },
}

/// The vehicle id of a character's end: none.
const NO_VEHICLE: u32 = u32::MAX;

/// One end of a rope: what it hangs from, the piece it is on and the point
/// of it the rope hangs from (from the piece's centre of mass, in its own
/// directions).
#[derive(Debug, Clone, Copy, PartialEq)]
struct End {
    vehicle: u32,
    /// The `unique_id` of the body it is on (`body+5164`), what event 184
    /// names it by (`+212`, `+268`); 0 for a character.
    body_id: u32,
    holder: Holder,
    /// The cell of the rope node it hangs from (`+216`, `+272`).
    node: [i32; 3],
    piece: BodyId,
    /// A hook's own cell from the piece's centre of mass (`+4752` is
    /// where it is in the world, `sub_1402C8E40`).
    cell: [f64; 3],
    local: [f64; 3],
    /// Its body's mass (`obj+8`; 0 for a static one).
    mass: f32,
}

impl End {
    /// What events name it by.
    fn corner(&self) -> Corner {
        Corner { vehicle: self.vehicle, body: self.body_id, voxel: self.node }
    }

    fn hook(&self) -> Option<(u32, bool)> {
        match self.holder {
            Holder::Hook { hook, second, .. } => Some((hook, second)),
            Holder::Part { .. } | Holder::Character { .. } => None,
        }
    }

    fn subtype(&self) -> Option<u32> {
        match self.holder {
            Holder::Hook { subtype, .. } => Some(subtype),
            Holder::Part { .. } | Holder::Character { .. } => None,
        }
    }

    /// The hook `hook` of `vehicle` at the rope node `node`
    /// (`sub_140437A20`'s test of an end).
    fn at(&self, vehicle: u32, hook: u32, node: [i32; 3]) -> bool {
        self.vehicle == vehicle && self.hook().is_some_and(|h| h.0 == hook) && self.node == node
    }

    /// The same hook (the original compares the component, either node).
    fn same_hook(&self, other: &End) -> bool {
        self.vehicle == other.vehicle && self.hook().is_some() && self.hook().map(|h| h.0) == other.hook().map(|h| h.0)
    }
}

/// A rope (the original's 0x148-byte record).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Rope {
    ends: [End; 2],
    /// `+120`, by the hooks' subtypes (`sub_140460E20`).
    kind: u32,
    /// `+125` a winch's (subtype 3 at an end), `+126` a pulley's (5),
    /// `+127` a hose pulley's (8), `+128` a cable pulley's (9).
    winch: bool,
    pulley: bool,
    hose: bool,
    cable: bool,
    /// `+124`: a free rope, whose length follows its span.
    free: bool,
    /// `+136`.
    length: f32,
    /// The soft body's mass (`rope_obj+64`).
    mass: f32,
    body: RopeId,
    /// `+48`: the character that holds it (its second end), and `+140`
    /// the variant of the rope item it was made of.
    character: Option<u32>,
    variant: u32,
}

/// A link of a vehicle's document that is to become a rope: its first end
/// in `vehicle`, its second in a vehicle of the same spawn (`group`), not
/// yet found (`sub_140460E20` looks in all of them; here they come into the
/// world one by one).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Pending {
    vehicle: u32,
    group: u32,
    cells: [[i32; 3]; 2],
}

impl Rope {
    /// Its ends as events name them; a character is no vehicle's node: its
    /// end is left as the constructor has it (v1.15.33 `sub_140483930`).
    fn corners(&self) -> [Corner; 2] {
        self.ends.map(|e| if matches!(e.holder, Holder::Character { .. }) { Corner::default() } else { e.corner() })
    }
}

/// A rope record whose ends are not both in the world (`+32`): of a spawn's
/// link, of an addon ([`scripted`]), or a rope whose vehicle was unloaded.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Waiting {
    ends: [Corner; 2],
    kind: u32,
    /// `+125..+128`: a winch, pulley, hose pulley or cable pulley at an end.
    flags: [bool; 4],
    free: bool,
    /// `+136`, and `+320`: it is to be as long as its ends are apart.
    length: f32,
    as_apart: bool,
    variant: u32,
    /// Parted while its vehicles stay ([`Ropes::part`]): not made before one
    /// of them comes into the world again.
    away: bool,
}

/// Something of a vehicle in the world a rope can hang from, by the cell
/// of one of its rope nodes.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Anchor {
    cell: [i32; 3],
    end: End,
}

/// A vehicle in the world, with what its ropes can hang from.
#[derive(Debug, Clone, PartialEq)]
struct Known {
    vehicle: u32,
    group: u32,
    anchors: Vec<Anchor>,
    /// The colour of each of its sail hooks.
    sail_colours: Vec<(u32, [u8; 4])>,
}

/// The ropes of the world.
#[derive(Debug, Default)]
pub(super) struct Ropes {
    ropes: Vec<Rope>,
    /// Links whose second end was not found yet.
    pending: Vec<Pending>,
    /// The ropes that wait for their vehicles.
    waiting: Vec<Waiting>,
    /// A vehicle came in: the waiting ropes to other vehicles are looked at
    /// in the next tick (the far hook's logic is not at hand before).
    due: bool,
    known: Vec<Known>,
    /// Hooks whose rope went with a vehicle that left: their partner and
    /// output are cleared at the next tick (`sub_1402C7010`).
    orphans: Vec<(u32, u32, bool)>,
    /// Event 184 for each rope record a spawn's link made, to every player
    /// in the game (`sub_140460E20`): taken by [`Ropes::take_told`].
    told: Vec<Event>,
    /// The records told already, by their two ends (vehicle, cell): a
    /// vehicle that comes back into the world (`sub_14042E370` put its
    /// ropes back to pending) is not told of them again.
    told_of: HashSet<[(u32, [i32; 3]); 2]>,
    /// The vehicles whose links became records at the spawn
    /// ([`Ropes::tell_spawn`]): they are not looked at again.
    spawned: HashSet<u32>,
    /// The nets ([`nets`]) and the sails ([`sails`]).
    nets: nets::Nets,
    sails: sails::Sails,
}

impl Ropes {
    /// Of each rope with an end on `vehicle`: its two ends' hooks (the
    /// hook's place in its vehicle's logic; `u32::MAX` for a part), its
    /// length and its mass. For prints.
    #[cfg(test)]
    pub(super) fn of(&self, vehicle: u32) -> Vec<([u32; 2], f32, f32)> {
        self.ropes
            .iter()
            .filter(|r| r.ends.iter().any(|e| e.vehicle == vehicle))
            .map(|r| (r.ends.map(|e| e.hook().map_or(u32::MAX, |h| h.0)), r.length, r.mass))
            .collect()
    }

    /// Each rope for prints: its ends (vehicle, body id, node cell, what
    /// holds it), type, length, the anchors' world points and the soft
    /// body's nodes (and the farthest node from the first anchor).
    #[cfg(test)]
    pub(super) fn describe(&self, space: &Space) -> Vec<String> {
        let mut out = Vec::new();
        for r in &self.ropes {
            let w: Vec<Option<[f64; 3]>> = r.ends.iter().map(|e| space.world_point(e.piece, e.local)).collect();
            let nodes = space.soft_rope_nodes(r.body);
            let far = match w[0] {
                Some(a) => nodes.iter().map(|n| distance(a, *n)).fold(0.0, f64::max),
                None => -1.0,
            };
            let ends: Vec<String> = r.ends.iter().map(|e| format!("v{} b{} {:?} {:?}", e.vehicle, e.body_id, e.node, e.holder)).collect();
            let f = |p: Option<[f64; 3]>| p.map_or("-".to_string(), |p| format!("({:.2},{:.2},{:.2})", p[0], p[1], p[2]));
            let ns: Vec<String> = nodes.iter().map(|n| format!("({:.1},{:.1},{:.1})", n[0], n[1], n[2])).collect();
            out.push(format!("rope type {} len {:.2} ends {:?} at {} {} farthest node {:.2} nodes {:?}", r.kind, r.length, ends, f(w[0]), f(w[1]), far, ns));
        }
        for p in &self.pending {
            out.push(format!("pending v{} group {} cells {:?}", p.vehicle, p.group, p.cells));
        }
        out
    }

    /// Each rope as numbers, for prints: its ends' vehicles, its length, the
    /// two anchors and the soft body's nodes in the world.
    #[cfg(test)]
    pub(super) fn numbers(&self, space: &Space) -> Vec<String> {
        let told = |r: &Rope| {
            let ends = r.ends.iter().map(|e| space.world_point(e.piece, e.cell).unwrap_or([f64::NAN; 3]));
            let points: Vec<String> = ends.chain(space.soft_rope_nodes(r.body)).flatten().map(|v| format!("{v:.4}")).collect();
            format!("{} {} {} {}", r.ends[0].vehicle, r.ends[1].vehicle, r.length, points.join(" "))
        };
        self.ropes.iter().map(told).collect()
    }

    /// The cross-vehicle electric links the ropes want (step B's `+472` /
    /// `+544` with a partner of another vehicle, 0x1402C8EB4..): each hook's
    /// slot of the rope with the partner's (a cable pulley's second when it
    /// is that pulley's "Rope 2" end), while both are damaged less than 5.
    /// Each pair (vehicle, electric slot).
    pub(super) fn electric(&self, vehicles: &[Vehicle]) -> Vec<[(u32, u32); 2]> {
        let mut out = Vec::new();
        for r in &self.ropes {
            let [a, b] = r.ends;
            if a.vehicle == b.vehicle {
                continue;
            }
            let (Some((ha, sa)), Some((hb, sb))) = (a.hook(), b.hook()) else { continue };
            let (Some(la), Some(lb)) = (logic_of(vehicles, a.vehicle), logic_of(vehicles, b.vehicle)) else { continue };
            if la.hook_damage(ha) >= 5 || lb.hook_damage(hb) >= 5 {
                continue;
            }
            let (Some(x), Some(y)) = (la.hooks().get(ha as usize), lb.hooks().get(hb as usize)) else { continue };
            // Each end's slot of this rope, and the slot it is partnered to
            // on the other: the partner's first, or a cable pulley's second
            // for its "Rope 2".
            let theirs = |h: &hook::Hook, second: bool| if h.subtype == hook::subtypes::CABLE_PULLEY && second { h.electric[1] } else { h.electric[0] };
            let (ea, eb) = (x.electric[usize::from(sa)], theirs(y, sb));
            if ea != sw_core::drive::power::NONE && eb != sw_core::drive::power::NONE {
                out.push([(a.vehicle, ea), (b.vehicle, eb)]);
            }
        }
        out
    }
}

/// Lifts the nodes of a rope that are in the sea (`sub_14043B490`:
/// `clamp(water - y, 0, 1)`), all of them only when the middle one is in
/// it. One in a closed compartment of a vehicle has that one's water
/// (`room`, [`super::rooms`]) in the sea's place. Returns where they are.
pub(super) fn float_nodes(space: &mut Space, body: RopeId, mass: f32, room: impl Fn([f64; 3]) -> Option<f32>) -> Vec<[f64; 3]> {
    let nodes = space.soft_rope_nodes(body);
    let under = |space: &Space, n: &[f64; 3]| {
        let water = room(*n).unwrap_or_else(|| space.water_height(n[0], n[2]) as f32);
        let s = (f64::from(water) - n[1]) as f32;
        if s <= 0.0 {
            0.0
        } else if s >= 1.0 {
            1.0
        } else {
            s
        }
    };
    // The middle one is asked first: a rope that hangs in the air asks no
    // more.
    if !nodes.is_empty() && under(space, &nodes[(nodes.len() - 1) >> 1]) != 0.0 {
        let under: Vec<f32> = nodes.iter().map(|n| under(space, n)).collect();
        let count = nodes.len() as f32;
        for (k, s) in under.into_iter().enumerate() {
            if s > 0.0 {
                let lift = (((s * 0.016_666_668) * LIFT) * mass) / count;
                space.soft_rope_force(body, k as u32, [0.0, f64::from(lift), 0.0]);
            }
        }
    }
    nodes
}

/// The word a hook's subtype gives a rope's type (`sub_140460E20`): a
/// winch's or a pulley's 0, a hose pulley's 1, a cable pulley's 2, the
/// others their subtype.
fn word(subtype: u32) -> u32 {
    match subtype {
        hook::subtypes::WINCH | hook::subtypes::PULLEY => 0,
        hook::subtypes::HOSE_PULLEY => 1,
        hook::subtypes::CABLE_PULLEY => 2,
        other => other,
    }
}

/// What a link of two ends makes (`sub_140460E20` 0x140461F5E..): its
/// type, and whether it is a rope (else a net's or a sail's side, or
/// nothing).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Made {
    Rope(u32),
    Net,
    Sail,
    Nothing,
}

fn made_of(a: Option<u32>, b: Option<u32>) -> Made {
    let mut kind = a.map_or(0, word);
    if let Some(b) = b {
        match b {
            hook::subtypes::WINCH | hook::subtypes::PULLEY => return Made::Rope(kind),
            hook::subtypes::HOSE_PULLEY | hook::subtypes::CABLE_PULLEY => return Made::Rope(word(b)),
            other => kind = other,
        }
    }
    match kind {
        hook::subtypes::NET => Made::Net,
        hook::subtypes::SAIL => Made::Sail,
        11 | 12 => Made::Nothing,
        other => Made::Rope(other),
    }
}

/// The mass a body counts with (`obj+8`, a static one 100 000).
fn counted(mass: f32) -> f32 {
    if mass < NO_MASS {
        STATIC_MASS
    } else {
        mass
    }
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

fn logic_of(vehicles: &[Vehicle], id: u32) -> Option<&sw_core::logic::Logic> {
    vehicles.iter().find(|v| v.id == id)?.logic.as_ref()
}

fn logic_mut(vehicles: &mut [Vehicle], id: u32) -> Option<&mut sw_core::logic::Logic> {
    vehicles.iter_mut().find(|v| v.id == id)?.logic.as_mut()
}

/// What a vehicle's ropes can hang from: each rope node of its hooks, and
/// each rope node of its belts and chutes (all hanging from the first).
fn anchors_of(vehicle: &Vehicle, body: &Body) -> Vec<Anchor> {
    let Some(logic) = vehicle.logic.as_ref() else { return Vec::new() };
    let piece = |b: u32| body.piece_of.get(b as usize).and_then(|p| body.pieces.get(*p));
    let mut out = Vec::new();
    for (h, hook) in logic.hooks().iter().enumerate() {
        let Some(piece) = piece(hook.body) else { continue };
        let mass = if piece.fixed { 0.0 } else { piece.mass as f32 };
        let cell = [0, 1, 2].map(|i| f64::from(hook.voxel[i] as f32 * 0.25 - piece.centre[i] as f32));
        let two = hook.ropes.len() >= 2;
        for node in &hook.ropes {
            let local = [0, 1, 2].map(|i| f64::from(node.at[i] - piece.centre[i] as f32));
            let holder = Holder::Hook { hook: h as u32, second: node.second, first: node.first, two, subtype: hook.subtype, cable_length: hook.cable_length };
            let body_id = vehicle.definition.body_ids.get(hook.body as usize).copied().unwrap_or(0);
            out.push(Anchor { cell: node.cell, end: End { vehicle: vehicle.id, body_id, holder, node: node.cell, piece: piece.id, cell, local, mass } });
        }
    }
    for part in logic.rope_parts() {
        let Some(piece) = piece(part.body) else { continue };
        let mass = if piece.fixed { 0.0 } else { piece.mass as f32 };
        let local = [0, 1, 2].map(|i| f64::from(part.at[i] - piece.centre[i] as f32));
        for cell in &part.cells {
            let body_id = vehicle.definition.body_ids.get(part.body as usize).copied().unwrap_or(0);
            out.push(Anchor { cell: *cell, end: End { vehicle: vehicle.id, body_id, holder: Holder::Part { class: part.class }, node: *cell, piece: piece.id, cell: local, local, mass } });
        }
    }
    out
}

impl Ropes {
    /// A vehicle came into the world (`sub_14042CF50`): what its ropes can
    /// hang from is noted, its links are looked at, and the ropes whose
    /// two ends are now both in the world are made - at once those on it
    /// alone, at the next tick those to another vehicle. With `fresh` (its
    /// first load, `is_first_spawn`) they are as long as their ends are
    /// apart, else as long as they were.
    pub(super) fn add(&mut self, vehicle: &mut Vehicle, body: &Body, fresh: bool, space: &mut Space) {
        let anchors = anchors_of(vehicle, body);
        self.known.retain(|k| k.vehicle != vehicle.id);
        let hooks = vehicle.logic.iter().flat_map(|l| l.hooks().iter().enumerate());
        let sail_colours = hooks.filter(|(_, h)| h.subtype == hook::subtypes::SAIL).map(|(i, h)| (i as u32, h.sail_colour)).collect();
        self.known.push(Known { vehicle: vehicle.id, group: vehicle.group_id, anchors, sail_colours });
        if !self.spawned.contains(&vehicle.id) {
            for cells in vehicle.definition.rope_links.clone() {
                self.pending.push(Pending { vehicle: vehicle.id, group: vehicle.group_id, cells });
            }
        }
        self.resolve();
        self.pair(vehicle, fresh, space);
        self.sails_settle(fresh.then_some(vehicle.id), space);
    }

    /// The pending links whose ends are found become records: a rope that
    /// waits, a side of a net or a sail.
    fn resolve(&mut self) {
        let mut i = 0;
        while i < self.pending.len() {
            let p = self.pending[i];
            let Some(first) = self.find(p.vehicle, p.cells[0]) else {
                // Its first end hangs nothing: no rope ever.
                self.pending.remove(i);
                continue;
            };
            // The second end: the first vehicle of the spawn, in the order
            // they came, with something there.
            let second = self.known.iter().filter(|k| k.group == p.group).find_map(|k| k.anchors.iter().find(|a| a.cell == p.cells[1]).map(|a| a.end));
            let Some(second) = second else {
                i += 1;
                continue;
            };
            self.pending.remove(i);
            match made_of(first.subtype(), second.subtype()) {
                Made::Nothing => {}
                // The sides of sails and nets: their graphs.
                Made::Sail => {
                    if let (Some(a), Some(b)) = (first.hook(), second.hook()) {
                        self.sails.link(p.group, (first.vehicle, a.0, p.cells[0]), (second.vehicle, b.0, p.cells[1]));
                    }
                }
                Made::Net => {
                    if let (Some(a), Some(b)) = (first.hook(), second.hook()) {
                        self.nets.link(p.group, (first.vehicle, a.0, p.cells[0]), (second.vehicle, b.0, p.cells[1]));
                    }
                }
                Made::Rope(kind) => {
                    if let Some(event) = self.record(kind, (first.corner(), first.subtype()), (second.corner(), second.subtype())) {
                        self.told.push(event);
                    }
                }
            }
        }
    }

    /// The waiting ropes both of whose ends are on `here` are made; those
    /// to other vehicles are left for the tick.
    fn pair(&mut self, here: &mut Vehicle, fresh: bool, space: &mut Space) {
        let mut i = 0;
        while i < self.waiting.len() {
            let [a, b] = self.waiting[i].ends;
            if a.vehicle != here.id && b.vehicle != here.id {
                i += 1;
                continue;
            }
            self.waiting[i].away = false;
            if !self.is_known(a.vehicle) || !self.is_known(b.vehicle) {
                i += 1;
                continue;
            }
            self.waiting[i].as_apart |= fresh;
            let w = self.waiting[i];
            let made = if a.vehicle == b.vehicle {
                let (id, ends) = (here.id, w.ends.map(|e| self.end_at(here, e.voxel)));
                match (ends, here.logic.as_mut()) {
                    ([Some(first), Some(second)], Some(logic)) => self.make(&w, first, second, space, &mut [(id, logic)]),
                    _ => false,
                }
            } else {
                self.due = true;
                false
            };
            if made {
                self.waiting.remove(i);
            } else {
                i += 1;
            }
        }
    }

    /// A rope record of a spawn's link (`sub_140460E20`, the same address in
    /// 1.15.26 and 1.15.27, after the record's `+320 = 1`), which waits for
    /// its vehicles, and event 184 for every peer that is not the host
    /// (`peer+160`): both ends by vehicle, body id and rope node cell, the
    /// type (`+120`), and whether either end is a winch (subtype 3), a
    /// pulley (5), a hose pulley (8) or a cable pulley (9). Once for each.
    fn record(&mut self, kind: u32, (a, of_a): (Corner, Option<u32>), (b, of_b): (Corner, Option<u32>)) -> Option<Event> {
        if !self.told_of.insert([(a.vehicle, a.voxel), (b.vehicle, b.voxel)]) {
            return None;
        }
        let either = |subtype: u32| of_a == Some(subtype) || of_b == Some(subtype);
        let flags = [hook::subtypes::WINCH, hook::subtypes::PULLEY, hook::subtypes::HOSE_PULLEY, hook::subtypes::CABLE_PULLEY].map(either);
        self.waiting.push(Waiting { ends: [a, b], kind, flags, free: false, length: 0.0, as_apart: true, variant: 0, away: false });
        Some(Event::CreateRope { vehicle_a: a.vehicle, body_a: a.body, voxel_a: a.voxel, vehicle_b: b.vehicle, body_b: b.body, voxel_b: b.voxel, kind, flags })
    }

    /// Event 184 for the rope records of a spawn, at the spawn
    /// (`sub_140460E20`): its vehicles in the order the document was cut
    /// into them, before any of them is in the world - the original tells
    /// them some hundred ticks before `add_vehicle` (its recordings of the
    /// players' ferry and landing craft, 2026-11-22: all of them in one
    /// update, 14 ticks after the request). Each vehicle's links in turn,
    /// the first end in that vehicle, the second in the first of the
    /// spawn's vehicles that has something a rope hangs from there; the
    /// records [`Ropes::resolve`] would make when the vehicles come into the
    /// world, which are then not made again. The rings of net hooks and of
    /// sail hooks after them (events 187 and 191).
    pub(super) fn tell_spawn(&mut self, vehicles: &[&Vehicle]) -> Vec<Event> {
        struct Spot {
            at: Corner,
            subtype: Option<u32>,
            hook: u32,
        }
        let spots = |v: &Vehicle| -> Vec<Spot> {
            let Some(logic) = v.logic.as_ref() else { return Vec::new() };
            let at = |b: u32, voxel: [i32; 3]| Corner { vehicle: v.id, body: v.definition.body_ids.get(b as usize).copied().unwrap_or(0), voxel };
            let hooks = logic.hooks().iter().enumerate().flat_map(|(i, h)| h.ropes.iter().map(move |n| (h.body, n.cell, Some(h.subtype), i as u32)));
            let parts = logic.rope_parts().iter().flat_map(|p| p.cells.iter().map(move |c| (p.body, *c, None, u32::MAX)));
            hooks.chain(parts).map(|(b, cell, subtype, hook)| Spot { at: at(b, cell), subtype, hook }).collect()
        };
        let all: Vec<Vec<Spot>> = vehicles.iter().map(|v| spots(v)).collect();
        let mut out = Vec::new();
        let (mut nets, mut sails) = (Vec::new(), Vec::new());
        for (k, v) in vehicles.iter().enumerate() {
            self.spawned.insert(v.id);
            for cells in &v.definition.rope_links {
                let Some(a) = all[k].iter().find(|s| s.at.voxel == cells[0]) else { continue };
                let Some(b) = all.iter().find_map(|spots| spots.iter().find(|s| s.at.voxel == cells[1])) else { continue };
                let node = |s: &Spot| (s.at.vehicle, s.hook, s.at.voxel);
                match made_of(a.subtype, b.subtype) {
                    Made::Nothing => {}
                    Made::Net => sails::link(&mut nets, v.group_id, node(a), node(b)),
                    Made::Sail => sails::link(&mut sails, v.group_id, node(a), node(b)),
                    Made::Rope(kind) => out.extend(self.record(kind, (a.at, a.subtype), (b.at, b.subtype))),
                }
            }
        }
        let at = |c: sails::Corner| {
            let spot = all.iter().flatten().find(|s| s.at.vehicle == c.vehicle && s.at.voxel == c.cell);
            spot.map_or(Corner { vehicle: c.vehicle, body: 0, voxel: c.cell }, |s| s.at)
        };
        for corners in sails::rings(&mut nets, &mut Vec::new()) {
            out.push(self.nets.record(corners, corners.map(at)));
        }
        for corners in sails::rings(&mut sails, &mut Vec::new()) {
            let logic = vehicles.iter().find(|v| v.id == corners[0].vehicle).and_then(|v| v.logic.as_ref());
            let colour = logic.and_then(|l| l.hooks().get(corners[0].hook as usize)).map_or([0xFF; 4], |h| h.sail_colour);
            out.push(self.sails.record(corners, corners.map(at), colour));
        }
        out
    }

    /// Event 185 `sync_rope` for each rope with an end on `vehicle`, in the
    /// order of the list (`c_scene_ropes` slot 5, `sub_14042EC20`, which
    /// the event-46 scheduler `sub_1404E9220` calls each time it picked a
    /// vehicle): the ends as the pairing wrote them (`+208..+224`,
    /// `+264..+280`: vehicle, body `unique_id`, rope node cell) and the
    /// length `+136`. A client paired its rope from event 184 with the
    /// length its own anchors had then (`+320`); this is what brings its
    /// rest length back to the server's (case 0xBA, more than 0.1 apart).
    /// Then each net and each sail with a corner on it (events 188, 192).
    pub(super) fn sync(&self, vehicle: u32) -> Vec<Event> {
        let ropes = self.ropes.iter().filter(|r| r.ends[0].vehicle == vehicle || r.ends[1].vehicle == vehicle).map(|r| {
            let [a, b] = r.ends;
            Event::SyncRope { vehicle_a: a.vehicle, body_a: a.body_id, voxel_a: a.node, vehicle_b: b.vehicle, body_b: b.body_id, voxel_b: b.node, length: r.length }
        });
        ropes.chain(self.nets.sync(vehicle)).chain(self.sails.sync(vehicle)).collect()
    }

    /// What clients are to be told of the ropes made since the last call.
    pub(super) fn take_told(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.told)
    }

    /// The nets and sails of the graphs that grew (the nets first, as the
    /// spawn makes them), told to the clients, and those whose corners are
    /// all in the world now (`sub_14042CF50`: the nets, then the sails);
    /// `fresh`: the vehicle that came in for the first time.
    fn sails_settle(&mut self, fresh: Option<u32>, space: &mut Space) {
        let known = &self.known;
        let find = |vehicle: u32, cell: [i32; 3]| known.iter().find(|k| k.vehicle == vehicle)?.anchors.iter().find(|a| a.cell == cell).map(|a| a.end);
        let at = |c: sails::Corner| find(c.vehicle, c.cell).map_or(Corner { vehicle: c.vehicle, body: 0, voxel: c.cell }, |e| e.corner());
        for corners in self.nets.gather() {
            self.told.push(self.nets.record(corners, corners.map(at)));
        }
        for corners in self.sails.gather() {
            let colours = known.iter().find(|k| k.vehicle == corners[0].vehicle).map(|k| &k.sail_colours);
            let colour = colours.and_then(|c| c.iter().find(|(hook, _)| *hook == corners[0].hook)).map_or([0xFF; 4], |c| c.1);
            self.told.push(self.sails.record(corners, corners.map(at), colour));
        }
        self.nets.make(space, find, fresh);
        self.sails.make(space, find, fresh);
    }

    /// Half the mass of every soft rope that hangs on a body (its wrapper's
    /// list `+304`, each rope's `+64`): what a hand on the body's handle
    /// feels of them (v1.15.33 `sub_14062F410`).
    pub(super) fn weight_on(&self, piece: BodyId) -> f32 {
        let ropes: f32 = self.ropes.iter().flat_map(|r| r.ends.iter().filter(|e| e.piece == piece).map(|_| r.mass * 0.5)).sum();
        // A corner of a net or a sail has two of its ropes.
        let corners = self.nets.corners_on(piece) + self.sails.corners_on(piece);
        ropes + corners as f32 * sails::MASS as f32
    }

    fn find(&self, vehicle: u32, cell: [i32; 3]) -> Option<End> {
        self.known.iter().find(|k| k.vehicle == vehicle)?.anchors.iter().find(|a| a.cell == cell).map(|a| a.end)
    }

    /// Makes the rope of a pending record whose ends are both in the world
    /// (`sub_14042CF50`): two hooks paired (`sub_140431200`), two gun parts
    /// (`sub_140431B70`) or two steam parts (`sub_140432000`); anything
    /// else stays a record that never becomes a rope. `logic` gives the
    /// logic of a vehicle by its id. Whether it was made.
    fn make(&mut self, w: &Waiting, a: End, b: End, space: &mut Space, logics: &mut [(u32, &mut sw_core::logic::Logic)]) -> bool {
        let kind = w.kind;
        fn logic<'x>(logics: &'x mut [(u32, &mut sw_core::logic::Logic)], id: u32) -> Option<&'x mut sw_core::logic::Logic> {
            logics.iter_mut().find(|(v, _)| *v == id).map(|(_, l)| &mut **l)
        }
        match (a.holder, b.holder) {
            (Holder::Hook { .. }, Holder::Hook { .. }) => {}
            (Holder::Part { class: x }, Holder::Part { class: y }) if x == y => {}
            _ => return false,
        }
        let (Some(wa), Some(wb)) = (space.world_point(a.piece, a.local), space.world_point(b.piece, b.local)) else { return false };
        // `+320` of a spawn's record: the length is the anchors' distance.
        let length = if w.as_apart { distance(wa, wb) as f32 } else { w.length };
        let mass = if kind == 6 { TYPE6_MASS } else { MASS };
        let Some(body) = space.add_soft_rope([a.piece, b.piece], [a.local, b.local], [wa, wb], RES, f64::from(mass), f64::from(length)) else { return false };
        space.set_soft_rope_damping(body, if kind == hook::subtypes::NET { NET_DAMPING } else { DAMPING });
        let [winch, pulley, hose, cable] = w.flags;
        if let (Some(ha), Some(hb)) = (a.hook(), b.hook()) {
            // sub_140431200: each hook given the other on the node its end
            // is (`+2712`, or `+2720` for a pulley's "Rope 2"), the first
            // pushing fluid (`+2728` / `+2729` = 1), the second not; a
            // partner it had there is told to let go of it (`+2368` /
            // `+2424` and `sub_1402C7010` / `sub_1402C7040`; its outputs
            // stay); the number output the record's length (0 for a
            // spawn's, before `+320` is taken: the tick writes it).
            let subtype = |e: &End| e.subtype().unwrap_or(0);
            for (e, h, other, owner) in [(a, ha, b, true), (b, hb, a, false)] {
                let k = usize::from(h.1);
                let partner = Partner {
                    vehicle: other.vehicle,
                    hook: other.hook().map_or(0, |o| o.0),
                    subtype: subtype(&other),
                    second: other.hook().is_some_and(|o| o.1),
                    local: other.vehicle == e.vehicle,
                };
                let old = logic(logics, e.vehicle).and_then(|l| l.hooks().get(h.0 as usize)).and_then(|x| x.partners[k]);
                if let Some(old) = old {
                    if let Some(l) = logic(logics, old.vehicle) {
                        let back = l.hooks().get(old.hook as usize).and_then(|o| o.partners.iter().position(|q| q.is_some_and(|q| q.vehicle == e.vehicle && q.hook == h.0)));
                        if let Some(back) = back {
                            let_go(l, old.hook, back == 1, false);
                        }
                    }
                }
                if let Some(l) = logic(logics, e.vehicle) {
                    if let Some(x) = l.hooks_mut().get_mut(h.0 as usize) {
                        x.partners[k] = Some(partner);
                        x.owner[k] = owner;
                        x.detach = false;
                    }
                    l.set_hook_length(h.0, h.1, 0.0);
                }
            }
        }
        self.ropes.push(Rope { ends: [a, b], kind, winch, pulley, hose, cable, free: w.free, length, mass, body, character: None, variant: w.variant });
        true
    }

    /// A vehicle left (`sub_14042E370`, v1.15.33 `sub_140482090`): its
    /// ropes wait for it to come back, as long as they are now, those a
    /// character holds are gone; the hooks at their far ends let go at the
    /// next tick. [`Ropes::forget`] for one that does not come back.
    pub(super) fn remove(&mut self, vehicle: u32, space: &mut Space) {
        let mut i = 0;
        while i < self.ropes.len() {
            let r = self.ropes[i];
            if r.ends.iter().any(|e| e.vehicle == vehicle) {
                space.remove_soft_rope(r.body);
                for e in r.ends.iter().filter(|e| e.vehicle != vehicle) {
                    if let Some((hook, second)) = e.hook() {
                        self.orphans.push((e.vehicle, hook, second));
                    }
                }
                if r.character.is_none() {
                    let flags = [r.winch, r.pulley, r.hose, r.cable];
                    self.waiting.push(Waiting { ends: r.ends.map(|e| e.corner()), kind: r.kind, flags, free: r.free, length: r.length, as_apart: false, variant: r.variant, away: false });
                }
                self.ropes.remove(i);
            } else {
                i += 1;
            }
        }
        self.pending.retain(|p| p.vehicle != vehicle);
        self.known.retain(|k| k.vehicle != vehicle);
        self.nets.remove(vehicle, space);
        self.sails.remove(vehicle, space);
    }

    /// Whether any rope is there to tick.
    pub(super) fn any(&self) -> bool {
        !self.ropes.is_empty() || self.due || !self.pending.is_empty()
    }

    /// The vehicle is gone for good: so are the records with an end on it.
    /// After [`Ropes::remove`].
    pub(super) fn forget(&mut self, vehicle: u32) {
        self.waiting.retain(|w| w.ends.iter().all(|e| e.vehicle != vehicle));
        self.told_of.retain(|ends| ends.iter().all(|e| e.0 != vehicle));
        self.spawned.remove(&vehicle);
        self.nets.forget(vehicle);
        self.sails.forget(vehicle);
    }

    /// Vehicles of a spawn, `moved`, are put somewhere else (v1.15.33
    /// `sub_140657B70`, `sub_1405FB590`, `sub_1405FCC70`, `sub_1405FD7C0`):
    /// each rope with an end on one of them and the other out of the spawn,
    /// `group`, goes; every rope with both ends in the spawn waits for its
    /// vehicles again, whichever they are, which only a vehicle that comes
    /// into the world ends (`sub_140480C70`): one between vehicles that
    /// stay where they are stays away. Event 186 `destroy_rope` for each.
    /// (An addon's move by an offset, `sub_1405FC110`, parts no rope: those
    /// of the vehicle are taken off and made again.)
    pub(super) fn part(&mut self, group: &[u32], moved: &[u32], space: &mut Space) -> Vec<Event> {
        let mut out = Vec::new();
        let mut i = 0;
        while i < self.ropes.len() {
            let r = self.ropes[i];
            let own = r.ends.iter().all(|e| group.contains(&e.vehicle));
            let on_it = r.ends.iter().any(|e| moved.contains(&e.vehicle));
            if !own && !on_it {
                i += 1;
                continue;
            }
            space.remove_soft_rope(r.body);
            // The hooks of the spawn's ropes are not told (`+232`, `+288`
            // are only cleared): those that stay keep their partners.
            if on_it {
                self.orphans.extend(r.ends.iter().filter_map(|e| e.hook().map(|(hook, second)| (e.vehicle, hook, second))));
            }
            self.ropes.remove(i);
            let ends = r.corners();
            if own {
                self.waiting.push(Waiting { ends, kind: r.kind, flags: [r.winch, r.pulley, r.hose, r.cable], free: r.free, length: r.length, as_apart: false, variant: r.variant, away: true });
            }
            out.push(Event::DestroyRope { ends, destroy: !own });
        }
        out
    }

    /// The rope tick (`sub_140433E50`), after every vehicle's logic, then
    /// the sails' (`sub_14043E880`); `wind` is the weather's at a place
    /// (`sub_1401D81F0(.., 1)`).
    pub(super) fn tick(&mut self, vehicles: &mut [Vehicle], space: &mut Space, rooms: &Rooms, wind: &dyn Fn([f64; 3]) -> [f32; 3]) {
        for (vehicle, hook, second) in std::mem::take(&mut self.orphans) {
            if let Some(logic) = logic_mut(vehicles, vehicle) {
                let_go(logic, hook, second, true);
            }
        }
        // The ropes to another vehicle whose two ends came into the world.
        if std::mem::take(&mut self.due) {
            let mut i = 0;
            while i < self.waiting.len() {
                let w = self.waiting[i];
                if w.away {
                    i += 1;
                    continue;
                }
                let ends = w.ends.map(|e| self.end_at(vehicles.iter().find(|v| v.id == e.vehicle)?, e.voxel));
                if matches!(ends, [Some(a), Some(b)] if make_across(self, &w, a, b, space, vehicles)) {
                    self.waiting.remove(i);
                } else {
                    i += 1;
                }
            }
        }
        if !self.ropes.is_empty() {
            self.hand_across(vehicles);
            let mut i = 0;
            while i < self.ropes.len() {
                if self.tick_rope(i, vehicles, space, rooms) {
                    i += 1;
                }
            }
            // 0x140435EA0..: every end's wish to let go is spent.
            for r in &self.ropes {
                for e in &r.ends {
                    if let Some(h) = hook_of_mut(vehicles, e) {
                        h.detach = false;
                    }
                }
            }
        }
        self.nets.tick(vehicles, space);
        self.sails.tick(vehicles, space, wind);
    }

    /// What step C of a hook hands a partner on another vehicle
    /// (`sub_1402C93B0`, 0x1402C9408..), each way, while both ends are
    /// damaged less than 5: on/off and composite (`sub_1402C9408`), and the
    /// fluid the owner end moves along the rope (0x1402C95D9..:
    /// `sub_1402027B0(own, partner's, 0, opening, both ways, all)`).
    fn hand_across(&self, vehicles: &mut [Vehicle]) {
        for r in &self.ropes {
            let [a, b] = r.ends;
            if a.vehicle == b.vehicle {
                continue;
            }
            for (from, to) in [(a, b), (b, a)] {
                let (Some((fh, fs)), Some((th, _))) = (from.hook(), to.hook()) else { continue };
                let Some(logic) = logic_of(vehicles, from.vehicle) else { continue };
                if logic.hook_damage(fh) >= 5 {
                    continue;
                }
                let sends = logic.hook_sends(fh);
                let Some((partner, value, composite)) = sends[usize::from(fs)] else { continue };
                if partner.local || partner.vehicle != to.vehicle || partner.hook != th {
                    continue;
                }
                let theirs = logic_of(vehicles, to.vehicle).and_then(|l| (l.hook_damage(th) < 5).then(|| l.hooks().get(th as usize).map(|h| h.fluid))).flatten();
                let Some(theirs) = theirs else { continue };
                let pass = logic.hooks().get(fh as usize).and_then(|h| h.fluid_passes(usize::from(fs), &partner, theirs));
                if let Some((mine, into, opening)) = pass {
                    exchange_fluid(vehicles, (from.vehicle, mine), (to.vehicle, into), opening);
                }
                let voice = logic_of(vehicles, from.vehicle).and_then(|l| l.hook_sends_voice(fh, usize::from(fs)));
                if let Some(logic) = logic_mut(vehicles, to.vehicle) {
                    logic.hook_receive(th, partner.second, value, composite);
                    if let Some(voice) = voice {
                        logic.hook_receive_voice(th, partner.second, voice);
                    }
                }
            }
        }
    }

    /// One rope's tick; false when it went.
    fn tick_rope(&mut self, index: usize, vehicles: &mut [Vehicle], space: &mut Space, rooms: &Rooms) -> bool {
        let r = self.ropes[index];
        let detach = r.ends.iter().any(|e| hook_of(vehicles, e).is_some_and(|h| h.detach));
        if detach {
            self.drop_rope(index, vehicles, space);
            return false;
        }
        let nodes = float_nodes(space, r.body, r.mass, |n| rooms.water(vehicles, n));
        // Two hooks farther apart than the rope is long: their bodies
        // pulled together by the lighter's mass times the stretch, at their
        // centres (`sub_1400F7C60`, wake).
        if r.ends.iter().all(|e| e.hook().is_some()) {
            if let (Some(pa), Some(pb)) = (space.world_point(r.ends[0].piece, r.ends[0].cell), space.world_point(r.ends[1].piece, r.ends[1].cell)) {
                let d = distance(pa, pb) as f32;
                if d > r.length {
                    let stretch = d - r.length;
                    let k = counted(r.ends[0].mass).min(counted(r.ends[1].mass)) * stretch;
                    let unit = |v: [f32; 3]| {
                        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                        if l > 0.0 { v.map(|c| c / l) } else { v }
                    };
                    let ab = unit([0, 1, 2].map(|i| (pb[i] - pa[i]) as f32));
                    let ba = unit([0, 1, 2].map(|i| (pa[i] - pb[i]) as f32));
                    for (e, dir) in [(r.ends[0], ab), (r.ends[1], ba)] {
                        if let Some(f) = space.frame(e.piece) {
                            space.push(e.piece, dir.map(|c| f64::from(c * k)), f.centre, Wake::Always);
                        }
                    }
                }
            }
        }
        let mut length = r.length;
        // A free rope (`+124`): its length follows its span plus slack.
        if r.free && nodes.len() >= 2 {
            let span = distance(nodes[0], nodes[nodes.len() - 1]) as f32;
            let wanted = (span + FREE_SLACK).min(LONGEST);
            length = (wanted - length) * FREE_FOLLOW + length;
        }
        space.set_soft_rope_length(r.body, f64::from(length));
        // A winch's rope reels (0x140434D30..): each end in turn, the
        // second starting from what the first made.
        if r.winch {
            let max = r.ends[0].cable_length() + r.ends[1].cable_length();
            let (h0, h1) = (hook_of(vehicles, &r.ends[0]).cloned(), hook_of(vehicles, &r.ends[1]).cloned());
            if let (Some(h0), Some(h1)) = (h0, h1) {
                let mut wanted = length;
                for (e, h) in [(r.ends[0], h0), (r.ends[1], h1)] {
                    let step = h.reel_step;
                    let mut u = h.reel;
                    if u.abs() >= REEL_DEAD {
                        wanted += step * u;
                    } else {
                        if h.down {
                            wanted += step;
                        }
                        if h.up {
                            wanted -= step;
                        }
                    }
                    let mut reeling = false;
                    if length <= max {
                        if wanted != length && wanted > REEL_DEAD && max > wanted {
                            reeling = true;
                            length = wanted;
                            space.set_soft_rope_length(r.body, f64::from(length));
                        }
                    } else {
                        if u.abs() < REEL_DEAD {
                            u = 1.0;
                        }
                        length -= step * u;
                        space.set_soft_rope_length(r.body, f64::from(length));
                    }
                    if let Some(h) = hook_of_mut(vehicles, &e) {
                        h.reeling = reeling;
                    }
                }
            }
        }
        self.ropes[index].length = length;
        // The hooks' number outputs (0x140435B10..): a pulley's rope
        // between two hooks shares; a pulley's rope a character holds says
        // nothing.
        let hooks = r.ends.iter().all(|e| e.hook().is_some());
        if (r.pulley || r.hose || r.cable) && hooks {
            for (side, e) in r.ends.iter().enumerate() {
                let Holder::Hook { hook, first, two: true, .. } = e.holder else { continue };
                // Another rope at the same hook (the first found).
                let other = self.ropes.iter().enumerate().find(|(j, o)| *j != index && o.ends.iter().any(|x| x.same_hook(e))).map(|(j, _)| j);
                match other {
                    // The two ropes share their length by their pull: once,
                    // when the second of them in the list is ticked.
                    Some(j) if j > index => {
                        let mine = side as u32;
                        let theirs = u32::from(!self.ropes[j].ends[0].same_hook(e));
                        self.pulley(index, mine, j, theirs, e, vehicles, space);
                    }
                    Some(_) => {}
                    // Alone: its length on the output of its node, "Rope 1"
                    // the first.
                    None => {
                        if let Some(logic) = logic_mut(vehicles, e.vehicle) {
                            let (one, two) = if first { (length, 0.0) } else { (0.0, length) };
                            logic.set_hook_length(hook, false, one);
                            logic.set_hook_length(hook, true, two);
                        }
                    }
                }
            }
        } else if !(r.pulley || r.hose || r.cable) {
            for e in &r.ends {
                if let (Some((hook, _)), Some(logic)) = (e.hook(), logic_mut(vehicles, e.vehicle)) {
                    logic.set_hook_length(hook, false, length);
                }
            }
        }
        true
    }

    /// A rope goes (`sub_140437BF0` -> `sub_14043B5B0`): its soft body,
    /// each hook end's outputs reset and its partner let go, the character
    /// that held it no more.
    fn drop_rope(&mut self, index: usize, vehicles: &mut [Vehicle], space: &mut Space) {
        let r = self.ropes.remove(index);
        space.remove_soft_rope(r.body);
        for e in &r.ends {
            if let (Some((hook, second)), Some(logic)) = (e.hook(), logic_mut(vehicles, e.vehicle)) {
                let_go(logic, hook, second, true);
            }
        }
    }

    /// A character's entity left the world (its bodies go): the ropes it
    /// holds go first, their hooks let go at the next tick. (What the
    /// original does then was not read; a soft body may not keep hanging
    /// from a body that is gone.)
    pub(super) fn character_gone(&mut self, id: u32, space: &mut Space) {
        let mut i = 0;
        while i < self.ropes.len() {
            let r = self.ropes[i];
            if r.ends.iter().any(|e| e.holder == Holder::Character { id }) {
                space.remove_soft_rope(r.body);
                for e in &r.ends {
                    if let Some((hook, second)) = e.hook() {
                        self.orphans.push((e.vehicle, hook, second));
                    }
                }
                self.ropes.remove(i);
            } else {
                i += 1;
            }
        }
    }

    /// A pulley's two ropes (`sub_1404376F0`): the rope that pulls harder at
    /// the pulley takes length from the other, by the pull of their anchors
    /// there (`anchor+208`: the impulse of the last anchor pass), the slip
    /// kept in the pulley (`+3268`); both lengths set, and the pulley's two
    /// outputs, the rope at its "Rope 1" node the first.
    #[allow(clippy::too_many_arguments)]
    fn pulley(&mut self, a: usize, end_a: u32, b: usize, end_b: u32, pulley: &End, vehicles: &mut [Vehicle], space: &mut Space) {
        let (ra, rb) = (self.ropes[a], self.ropes[b]);
        let (Some(ia), Some(ib)) = (space.soft_rope_anchor_impulse(ra.body, end_a), space.soft_rope_anchor_impulse(rb.body, end_b)) else { return };
        let norm = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt() as f32;
        let (pa, pb) = (norm(ia), norm(ib));
        let Some(Holder::Hook { hook, .. }) = Some(pulley.holder) else { return };
        let Some(slip) = hook_of(vehicles, pulley).map(|h| h.slip) else { return };
        let (la, lb) = (ra.length, rb.length);
        let mut d = pb - pa;
        if d <= -PULLEY_PULL {
            d = -PULLEY_PULL;
        } else if d >= PULLEY_PULL {
            d = PULLEY_PULL;
        }
        let mut s = (((d * PULLEY_SLIP) + slip) * PULLEY_KEEP).max(-PULLEY_MOST).min(PULLEY_MOST);
        if s > 0.0 {
            s = s.min(la - REEL_DEAD);
        } else if s < 0.0 {
            s = s.max(REEL_DEAD - lb);
        }
        if let Some(h) = hook_of_mut(vehicles, pulley) {
            h.slip = s;
        }
        let (na, nb) = (la - s, lb + s);
        self.ropes[a].length = na;
        self.ropes[b].length = nb;
        space.set_soft_rope_length(ra.body, f64::from(na));
        space.set_soft_rope_length(rb.body, f64::from(nb));
        // Which of the two is at the pulley's "Rope 1" node: rope `a`'s.
        let first = matches!(ra.ends[end_a as usize].holder, Holder::Hook { first: true, .. });
        if let Some(logic) = logic_mut(vehicles, pulley.vehicle) {
            let (one, two) = if first { (na, nb) } else { (nb, na) };
            logic.set_hook_length(hook, false, one);
            logic.set_hook_length(hook, true, two);
        }
    }
}

impl super::Physics {
    /// The vehicle and the hook a hose in a character's hand comes from
    /// (v1.15.33 `sub_14063F630`: the component of the rope it holds, of a
    /// subtype 1, 3 or 8).
    pub(crate) fn hose_of(&self, character: u32) -> Option<(u32, u32)> {
        self.ropes.hose_of(character)
    }

    /// Request 83 `use_rope_hook` of a player's character (`character`,
    /// its object id), applied as the original's own copy applies event 34
    /// (`sub_1405F3130`, [`held`]): `active` is the item in its hand.
    /// Returns the slot that changes and what it holds now.
    pub(crate) fn use_rope_hook(&mut self, vehicles: &mut [Vehicle], character: u32, active: Option<sw_proto::object::Item>, ev: &UseHook) -> Option<(u32, sw_proto::object::Item)> {
        let standing = self.character_standing(character)?;
        self.ropes.use_hook(vehicles, &mut self.space, (character, standing), active, ev)
    }

    /// `server.spawnVehicleRope` ([`scripted`]): whether both vehicles are
    /// in the world; else the record waits and clients are to be told.
    pub(crate) fn script_rope(&mut self, vehicles: &mut [Vehicle], ends: [(u32, [i32; 3]); 2], length: f32, kind: u32) -> bool {
        self.ropes.script(ends, length, kind, vehicles, &mut self.space)
    }
}

impl End {
    fn cable_length(&self) -> f32 {
        match self.holder {
            Holder::Hook { cable_length, .. } => cable_length,
            Holder::Part { .. } | Holder::Character { .. } => 0.0,
        }
    }
}

/// Makes a rope whose ends are on two vehicles, with both vehicles' logic
/// at hand.
fn make_across(ropes: &mut Ropes, w: &Waiting, a: End, b: End, space: &mut Space, vehicles: &mut [Vehicle]) -> bool {
    let (Some(i), Some(j)) = (vehicles.iter().position(|v| v.id == a.vehicle), vehicles.iter().position(|v| v.id == b.vehicle)) else { return false };
    if i == j {
        let id = vehicles[i].id;
        return vehicles[i].logic.as_mut().is_some_and(|logic| ropes.make(w, a, b, space, &mut [(id, logic)]));
    }
    let (va, vb) = two_mut(vehicles, i, j);
    let (ida, idb) = (va.id, vb.id);
    let (Some(la), Some(lb)) = (va.logic.as_mut(), vb.logic.as_mut()) else { return false };
    ropes.make(w, a, b, space, &mut [(ida, la), (idb, lb)])
}

fn two_mut(vehicles: &mut [Vehicle], i: usize, j: usize) -> (&mut Vehicle, &mut Vehicle) {
    if i < j {
        let (low, high) = vehicles.split_at_mut(j);
        (&mut low[i], &mut high[0])
    } else {
        let (low, high) = vehicles.split_at_mut(i);
        (&mut high[0], &mut low[j])
    }
}

/// The fluid one hook moves along its rope into a hook of another vehicle
/// (`sub_1402027B0(own, partner's, head 0, opening, both ways, all)`).
fn exchange_fluid(vehicles: &mut [Vehicle], mine: (u32, u32), theirs: (u32, u32), opening: f32) {
    let (Some(i), Some(j)) = (vehicles.iter().position(|v| v.id == mine.0), vehicles.iter().position(|v| v.id == theirs.0)) else { return };
    if i == j {
        return;
    }
    let (va, vb) = two_mut(vehicles, i, j);
    if let (Some(la), Some(lb)) = (va.logic.as_mut(), vb.logic.as_mut()) {
        let other = &mut lb.drive_mut().fluids;
        la.drive_mut().fluids.exchange(mine.1, Some(other), theirs.1, opening);
    }
}

fn hook_of<'a>(vehicles: &'a [Vehicle], e: &End) -> Option<&'a hook::Hook> {
    let (hook, _) = e.hook()?;
    logic_of(vehicles, e.vehicle)?.hooks().get(hook as usize)
}

fn hook_of_mut<'a>(vehicles: &'a mut [Vehicle], e: &End) -> Option<&'a mut hook::Hook> {
    let (hook, _) = e.hook()?;
    logic_mut(vehicles, e.vehicle)?.hooks_mut().get_mut(hook as usize)
}

/// A hook's rope went: `sub_14043B5B0` resets its on/off and composite
/// outputs (vt+72 of `+944`, `+728`) - `loud` -, then `sub_1402C7010` (its
/// first rope) or `sub_1402C7040` ("Rope 2"): partner, length output, owner
/// and reeling cleared, the electric slot alone again. A pairing that
/// takes the hook's place (`sub_140431200`) does the latter only.
fn let_go(logic: &mut sw_core::logic::Logic, hook: u32, second: bool, loud: bool) {
    if loud {
        logic.hook_receive_reset(hook);
    }
    logic.hook_unlink(hook, second);
    if let Some(h) = logic.hooks_mut().get_mut(hook as usize) {
        let k = usize::from(second);
        h.partners[k] = None;
        h.owner[k] = false;
        h.reeling = false;
    }
    logic.set_hook_length(hook, second, 0.0);
}

#[cfg(test)]
mod tests {
    use super::super::Physics;
    use crate::vehicle::{Definition, Vehicle};
    use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
    use sw_core::logic::hook::{self, Slot};
    use sw_proto::ropes::Corner;
    use sw_proto::{Event, Transform};

    fn node(is_output: bool, kind: u32, position: [i32; 3]) -> LogicNode {
        LogicNode { is_output, kind, position }
    }

    /// A winch hook (`rope_hook_winch`: subtype 3, 40 m of cable, the rope
    /// 0.25 under its rope node's cell) and a plain hook (`rope_hook`,
    /// 0.05 under), each with its rope node one cell under it.
    fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        let cell = Voxel { position: [0; 3], flags: 1, shape: 0 };
        // A rope's node has a cell of the part's that is not solid.
        let free = |y: i32| Voxel { position: [0, y, 0], flags: 0, shape: 0 };
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: vec![cell.clone()], ..Default::default() });
        let mut winch = ComponentDefinition {
            class: hook::CLASS_ROPE_HOOK,
            logic_gate_subtype: hook::subtypes::WINCH,
            mass: 1.0,
            voxels: vec![cell.clone(), free(-1)],
            nodes: vec![
                node(false, 0, [0; 3]),
                node(false, 0, [0; 3]),
                node(false, 0, [0; 3]),
                node(false, 0, [0; 3]),
                node(true, 1, [0; 3]),
                node(false, 1, [0; 3]),
                node(true, 0, [0; 3]),
                node(false, hook::ROPE, [0, -1, 0]),
            ],
            node_orientations: vec![0; 8],
            node_labels: vec![String::new(); 8],
            rope_hook_offset: [0.0, -0.25, 0.0],
            ..Default::default()
        };
        winch.moving.cable_length = 40.0;
        catalog.insert("rope_hook_winch", winch);
        catalog.insert(
            "rope_hook",
            ComponentDefinition {
                class: hook::CLASS_ROPE_HOOK,
                logic_gate_subtype: hook::subtypes::ANCHOR,
                mass: 1.0,
                voxels: vec![cell, free(-1)],
                nodes: vec![node(false, 0, [0; 3]), node(true, 0, [0; 3]), node(false, hook::ROPE, [0, -1, 0])],
                node_orientations: vec![0; 3],
                node_labels: vec![String::new(); 3],
                rope_hook_offset: [0.0, -0.05, 0.0],
                ..Default::default()
            },
        );
        // A pulley (`winch_pulley`: subtype 5): its two numbers out, its
        // on/off out, its "Rope 2" node under it and its "Rope 1" over it.
        let cell1 = Voxel { position: [0; 3], flags: 1, shape: 0 };
        catalog.insert(
            "winch_pulley",
            ComponentDefinition {
                class: hook::CLASS_ROPE_HOOK,
                logic_gate_subtype: hook::subtypes::PULLEY,
                mass: 1.0,
                voxels: vec![cell1.clone(), free(-1), free(1)],
                nodes: vec![node(true, 1, [0; 3]), node(true, 1, [0; 3]), node(true, 0, [0; 3]), node(false, hook::ROPE, [0, -1, 0]), node(false, hook::ROPE, [0, 1, 0])],
                node_orientations: vec![0, 0, 0, 3, 2],
                node_labels: vec![String::new(), String::new(), String::new(), "Rope 2".into(), "Rope 1".into()],
                ..Default::default()
            },
        );
        // A flexible belt (class 44): its rope node under it.
        catalog.insert(
            "gun_belt_flex",
            ComponentDefinition { class: hook::CLASS_WEAPON, mass: 1.0, voxels: vec![cell1.clone(), free(-1)], nodes: vec![node(false, hook::ROPE, [0, -1, 0])], node_orientations: vec![0], node_labels: vec![String::new()], ..Default::default() },
        );
        let mut sail = catalog.get("rope_hook").unwrap().as_ref().clone();
        sail.logic_gate_subtype = hook::subtypes::SAIL;
        catalog.insert("rope_hook_sail", sail);
        // A net hook (`rope_hook_net`: subtype 7): its input, "down" and
        // "up", its on/off out, its rope node under it.
        catalog.insert(
            "rope_hook_net",
            ComponentDefinition {
                class: hook::CLASS_ROPE_HOOK,
                logic_gate_subtype: hook::subtypes::NET,
                mass: 1.0,
                voxels: vec![cell1, free(-1)],
                nodes: vec![node(false, 0, [0; 3]), node(false, 0, [0; 3]), node(false, 0, [0; 3]), node(true, 0, [0; 3]), node(false, hook::ROPE, [0, -1, 0])],
                node_orientations: vec![0; 5],
                node_labels: vec![String::new(); 5],
                rope_hook_offset: [0.0, -0.05, 0.0],
                ..Default::default()
            },
        );
        catalog
    }

    fn vehicle(text: &str, catalog: &mut Catalog) -> Vehicle {
        let mut definition = Definition::parse(text, Some(catalog)).unwrap();
        let mut logic = definition.logic.take();
        if let Some(logic) = logic.as_mut() {
            logic.set_infinite_batteries(true);
        }
        Vehicle { transform: Transform { pos: [0.0, 50.0, 0.0], ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(1) }
    }

    /// A static beam with a winch hook and a plain hook under it, their
    /// rope nodes joined by a rope link.
    const BEAM: &str = "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>\
        <c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"6\"/></o></c>\
        <c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"3\" y=\"6\"/></o></c>\
        <c d=\"rope_hook_winch\"><o r=\"1,0,0,0,1,0,0,0,1\" input_velocity=\"1\"><vp y=\"5\"/></o></c>\
        <c d=\"rope_hook\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"3\" y=\"5\"/></o></c>\
        </components></body></bodies><logic_node_links>\
        <logic_node_link type=\"8\"><voxel_pos_0 y=\"4\"/><voxel_pos_1 x=\"3\" y=\"4\"/></logic_node_link>\
        </logic_node_links></vehicle>";

    fn ticks(physics: &mut Physics, vehicles: &mut [Vehicle], from: u32, n: u32) {
        for tick in from..from + n {
            physics.tick_logic(vehicles, tick);
            physics.step(vehicles, tick);
        }
    }

    /// `sub_14042CA00` .. `sub_140431200`: the rope link between the two
    /// hooks is a rope as long as its anchors are apart; each hook has the
    /// other for its partner, the winch's the first end (`+2728`); both
    /// say the length. The winch's "down" lets it out by `40 * 0.0002` a
    /// tick and it reels (`+2704`); the winch's input reaches the plain
    /// hook's on/off output across the rope (step C); the plain hook's
    /// "Detach Rope" lets the rope go: partners, lengths and the outputs
    /// cleared.
    fn a_rope_between_two_hooks() {
        let mut catalog = catalog();
        let mut vehicles = vec![vehicle(BEAM, &mut catalog)];
        assert_eq!(vehicles[0].definition.rope_links.len(), 1);
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        assert_eq!(physics.ropes.ropes.len(), 1);
        // Winch anchor (0, 1, 0) - 0.25 y, hook's (0.75, 1, 0) - 0.05 y.
        let length = (0.75f64 * 0.75 + 0.2 * 0.2).sqrt() as f32;
        assert!((physics.ropes.ropes[0].length - length).abs() < 1e-5);
        let logic = vehicles[0].logic.as_ref().unwrap();
        let (w, h) = (&logic.hooks()[0], &logic.hooks()[1]);
        assert_eq!((w.subtype, h.subtype), (hook::subtypes::WINCH, hook::subtypes::ANCHOR));
        // sub_140431200 writes the spawn record's length, 0, before it
        // takes the anchors' distance: the outputs say it from the first
        // tick.
        assert_eq!((w.lengths[0], h.lengths[0]), (0.0, 0.0));
        assert_eq!((w.partners[0].map(|p| p.hook), h.partners[0].map(|p| p.hook)), (Some(1), Some(0)));
        assert_eq!((w.owner[0], h.owner[0]), (true, false));
        let (down, output, winch_input) = (w.slot_index(Slot::WinchDown).unwrap(), w.slot_index(Slot::OutputFloat).unwrap(), w.slot_index(Slot::InputBool).unwrap());
        let (detach, hook_out) = (h.slot_index(Slot::InputBool).unwrap(), h.slot_index(Slot::OutputBool).unwrap());
        // Down for 60 ticks: the first tick's latch is read by the rope's
        // tick of that tick.
        vehicles[0].logic.as_mut().unwrap().values_mut().0[down as usize] = true;
        ticks(&mut physics, &mut vehicles, 1, 60);
        let logic = vehicles[0].logic.as_ref().unwrap();
        let reeled = physics.ropes.ropes[0].length;
        let step = 40.0 * hook::REEL_PER_METRE;
        assert!((reeled - (length + 60.0 * step)).abs() < 1e-4, "{reeled} from {length}");
        assert!(logic.hooks()[0].reeling);
        assert_eq!(logic.values().1[output as usize], reeled);
        assert_eq!(logic.hooks()[1].lengths[0], reeled);
        // The winch's input across to the hook's output.
        let values = vehicles[0].logic.as_mut().unwrap().values_mut();
        values.0[down as usize] = false;
        values.0[winch_input as usize] = true;
        ticks(&mut physics, &mut vehicles, 61, 1);
        let logic = vehicles[0].logic.as_ref().unwrap();
        assert!(logic.values().0[hook_out as usize]);
        assert!(!logic.hooks()[0].reeling);
        // The hook's "Detach Rope": the rope goes.
        vehicles[0].logic.as_mut().unwrap().values_mut().0[detach as usize] = true;
        ticks(&mut physics, &mut vehicles, 62, 1);
        assert!(physics.ropes.ropes.is_empty());
        let logic = vehicles[0].logic.as_ref().unwrap();
        assert_eq!((logic.hooks()[0].partners[0], logic.hooks()[1].partners[0]), (None, None));
        assert_eq!((logic.hooks()[0].lengths[0], logic.values().1[output as usize]), (0.0, 0.0));
        assert!(!logic.values().0[hook_out as usize]);
    }

    /// Two sail hooks' rope link makes no rope (the original's sails are
    /// records of their own, not ported): no partner, no length.
    #[test]
    fn two_sails_link_no_rope() {
        let mut catalog = catalog();
        let mut sail = catalog.get("rope_hook").unwrap().as_ref().clone();
        sail.logic_gate_subtype = hook::subtypes::SAIL;
        catalog.insert("rope_hook_sail", sail);
        let text = BEAM.replace("rope_hook_winch", "rope_hook_sail").replace("\"rope_hook\"", "\"rope_hook_sail\"");
        let mut vehicles = vec![vehicle(&text, &mut catalog)];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        assert!(physics.ropes.ropes.is_empty());
        let logic = vehicles[0].logic.as_ref().unwrap();
        assert!(logic.hooks().iter().all(|h| h.subtype == hook::subtypes::SAIL && h.partners == [None, None] && h.lengths == [0.0; 2]));
    }

    #[test]
    fn a_rope_between_two_hooks_under_bullet() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, a_rope_between_two_hooks);
    }

    #[test]
    fn a_rope_between_two_hooks_under_rapier() {
        sw_core::space::with_backend(sw_core::space::Backend::Rapier, a_rope_between_two_hooks);
    }

    /// The rope link of a document cut into two vehicles: its first end on
    /// the one, its second on the other (`sub_140460E20` looks in every
    /// vehicle of the spawn): pending until both are in the world
    /// (`sub_14042CF50`), made at the next tick; each hook has the other,
    /// on another vehicle, for its partner; the winch's input crosses to
    /// the hook's output (step C, handed by the rope manager); the far
    /// vehicle leaving lets the winch go (`sub_14042F3B0`).
    fn a_rope_between_two_vehicles() {
        let mut catalog = catalog();
        let a = r#"<vehicle is_static="true"><bodies><body unique_id="1"><components>
            <c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp y="6"/></o></c>
            <c d="rope_hook_winch"><o r="1,0,0,0,1,0,0,0,1" input_velocity="1"><vp y="5"/></o></c>
            </components></body></bodies><logic_node_links>
            <logic_node_link type="8"><voxel_pos_0 y="4"/><voxel_pos_1 x="3" y="4"/></logic_node_link>
            </logic_node_links></vehicle>"#;
        let b = r#"<vehicle is_static="true"><bodies><body unique_id="2"><components>
            <c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp x="3" y="6"/></o></c>
            <c d="rope_hook"><o r="1,0,0,0,1,0,0,0,1"><vp x="3" y="5"/></o></c>
            </components></body></bodies><logic_node_links/></vehicle>"#;
        let mut vehicles = vec![vehicle(a, &mut catalog), vehicle(b, &mut catalog)];
        vehicles[1].id = 2;
        for v in &mut vehicles {
            v.group_id = 7;
        }
        // The link out of the first one's document stays when that is read
        // again from a save; of a whole spawn it leads nowhere.
        for (definitions, ropes) in [(Definition::cut_saved(a, None, Some(&mut catalog)), 1), (Definition::cut(a, Some(&mut catalog)), 0)] {
            let mut definition = definitions.unwrap().remove(0);
            let logic = definition.logic.take();
            let mut one = Vehicle { definition, logic, group_id: 7, ..crate::vehicle::tests::small(1) };
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut one));
            assert_eq!(physics.ropes.pending.len(), ropes);
        }
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        assert!(physics.ropes.ropes.is_empty() && physics.ropes.pending.len() == 1);
        assert!(physics.add(&mut vehicles[1]));
        assert!(physics.ropes.ropes.is_empty() && physics.ropes.due && physics.ropes.waiting.len() == 1);
        ticks(&mut physics, &mut vehicles, 1, 1);
        assert_eq!(physics.ropes.ropes.len(), 1);
        let length = physics.ropes.ropes[0].length;
        assert!((length - (0.75f64 * 0.75 + 0.2 * 0.2).sqrt() as f32).abs() < 1e-5, "{length}");
        let (w, h) = (&vehicles[0].logic.as_ref().unwrap().hooks()[0], &vehicles[1].logic.as_ref().unwrap().hooks()[0]);
        assert_eq!(w.partners[0].map(|p| (p.vehicle, p.hook, p.local)), Some((2, 0, false)));
        assert_eq!(h.partners[0].map(|p| (p.vehicle, p.hook, p.local)), Some((1, 0, false)));
        assert_eq!((w.owner[0], h.owner[0]), (true, false));
        let winch_input = w.slot_index(Slot::InputBool).unwrap();
        let hook_out = h.slot_index(Slot::OutputBool).unwrap();
        vehicles[0].logic.as_mut().unwrap().values_mut().0[winch_input as usize] = true;
        ticks(&mut physics, &mut vehicles, 2, 2);
        assert!(vehicles[1].logic.as_ref().unwrap().values().0[hook_out as usize]);
        assert_eq!(vehicles[1].logic.as_ref().unwrap().hooks()[0].lengths[0], length);
        physics.remove(2);
        ticks(&mut physics, &mut vehicles[..1], 4, 1);
        assert!(physics.ropes.ropes.is_empty());
        assert_eq!(vehicles[0].logic.as_ref().unwrap().hooks()[0].partners[0], None);
    }

    /// The clients are told of the rope between the two vehicles of a
    /// spawn by event 184 (`sub_140460E20`): its two ends by vehicle, body
    /// id and rope node cell, type 0 and the winch's flag; without it a
    /// client has no rope there, and nothing it carries (a composite
    /// hook's video to a viewing scope) gets across. Once: the vehicle
    /// coming back into the world is not told again.
    fn the_clients_are_told_of_a_rope_between_two_vehicles() {
        let mut catalog = catalog();
        let a = r#"<vehicle is_static="true"><bodies><body unique_id="11"><components>
            <c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp y="6"/></o></c>
            <c d="rope_hook_winch"><o r="1,0,0,0,1,0,0,0,1" input_velocity="1"><vp y="5"/></o></c>
            </components></body></bodies><logic_node_links>
            <logic_node_link type="8"><voxel_pos_0 y="4"/><voxel_pos_1 x="3" y="4"/></logic_node_link>
            </logic_node_links></vehicle>"#;
        let b = r#"<vehicle is_static="true"><bodies><body unique_id="12"><components>
            <c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp x="3" y="6"/></o></c>
            <c d="rope_hook"><o r="1,0,0,0,1,0,0,0,1"><vp x="3" y="5"/></o></c>
            </components></body></bodies><logic_node_links/></vehicle>"#;
        let mut vehicles = vec![vehicle(a, &mut catalog), vehicle(b, &mut catalog)];
        vehicles[1].id = 2;
        for v in &mut vehicles {
            v.group_id = 7;
        }
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        assert!(physics.add(&mut vehicles[1]));
        physics.tick_logic(&mut vehicles, 1);
        let told: Vec<Event> = physics.step(&mut vehicles, 1).into_iter().filter(|e| matches!(e, Event::CreateRope { .. })).collect();
        let expected = Event::CreateRope {
            vehicle_a: 1,
            body_a: 11,
            voxel_a: [0, 4, 0],
            vehicle_b: 2,
            body_b: 12,
            voxel_b: [3, 4, 0],
            kind: 0,
            flags: [true, false, false, false],
        };
        assert_eq!(told, [expected]);
        assert_eq!(physics.ropes.ropes.len(), 1);
        // Each time the scheduler picks either vehicle, event 185 with the
        // same ends and the server's length (`sub_14042EC20`): what puts a
        // client's rest length back to the server's. Nothing for a vehicle
        // with no rope.
        let length = physics.ropes.ropes[0].length;
        assert!(length > 0.5, "{length}");
        let synced = Event::SyncRope { vehicle_a: 1, body_a: 11, voxel_a: [0, 4, 0], vehicle_b: 2, body_b: 12, voxel_b: [3, 4, 0], length };
        assert_eq!(physics.sync_ropes(1), [synced.clone()]);
        assert_eq!(physics.sync_ropes(2), [synced]);
        assert!(physics.sync_ropes(3).is_empty());
        // The vehicle with the link leaves the world and comes back: its
        // rope is made again, and nobody is told twice.
        physics.remove(1);
        assert!(physics.ropes.ropes.is_empty());
        assert!(physics.add(&mut vehicles[0]));
        let mut again = Vec::new();
        for tick in 2..4 {
            physics.tick_logic(&mut vehicles, tick);
            again.extend(physics.step(&mut vehicles, tick).into_iter().filter(|e| matches!(e, Event::CreateRope { .. })));
        }
        assert!(again.is_empty(), "{again:?}");
        assert_eq!(physics.ropes.ropes.len(), 1);
    }

    #[test]
    fn the_clients_are_told_of_a_rope_between_two_vehicles_under_bullet() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, the_clients_are_told_of_a_rope_between_two_vehicles);
    }

    #[test]
    fn the_clients_are_told_of_a_rope_between_two_vehicles_under_rapier() {
        sw_core::space::with_backend(sw_core::space::Backend::Rapier, the_clients_are_told_of_a_rope_between_two_vehicles);
    }

    #[test]
    fn a_rope_between_two_vehicles_under_bullet() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, a_rope_between_two_vehicles);
    }

    #[test]
    fn a_rope_between_two_vehicles_under_rapier() {
        sw_core::space::with_backend(sw_core::space::Backend::Rapier, a_rope_between_two_vehicles);
    }

    /// `sub_14043B490`: a rope's node in a closed compartment has the water
    /// of the compartment, not the sea's: under a beam five metres down a
    /// rope floats up over its ends, in a dry box there it hangs under them.
    /// The lift acts in the tick's first sub-step only (a soft body's forces
    /// are cleared by each), 2.5 times the rope's weight: at 180 sub-steps a
    /// second it does not hold the rope up, at 120 it does.
    #[test]
    fn a_rope_in_a_dry_hull_does_not_float() {
        let mut catalog = catalog();
        let cell = Voxel { position: [0; 3], flags: 1, shape: 0 };
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: vec![cell], buoyancy: sw_core::definition::Surface::squares([0; 3]), ..Default::default() });
        let part = |name: &str, [x, y, z]: [i32; 3]| format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        let hooks = part("rope_hook", [-4, 5, 0]) + &part("rope_hook", [4, 5, 0]);
        let at = |v: i32| v.abs() == 6;
        let shell: String = (-6..=6).flat_map(|x| (-6..=6).flat_map(move |y| (-6..=6).map(move |z| [x, y, z]))).filter(|c| c.iter().any(|v| at(*v))).map(|c| part("01_block", c)).collect();
        let beam: String = (-4..=4).map(|x| part("01_block", [x, 6, 0])).collect();
        let links = "<logic_node_links><logic_node_link type=\"8\"><voxel_pos_0 x=\"-4\" y=\"4\"/><voxel_pos_1 x=\"4\" y=\"4\"/></logic_node_link></logic_node_links>";
        // How far the middle of the rope is over its ends.
        let mut over = |blocks: &str, rate: u32| {
            let text = format!("<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{blocks}{hooks}</components></body></bodies>{links}</vehicle>");
            let mut one = vehicle(&text, &mut catalog);
            one.transform.pos = [0.0, -5.0, 0.0];
            let mut vehicles = vec![one];
            let mut physics = sw_core::space::with_backend(sw_core::space::Backend::Bullet, || Physics::new(None, Vec::new()));
            assert!(physics.add(&mut vehicles[0]));
            assert_eq!(physics.ropes.ropes.len(), 1);
            physics.fix_rate(rate);
            ticks(&mut physics, &mut vehicles, 0, 240);
            let nodes = physics.space.soft_rope_nodes(physics.ropes.ropes[0].body);
            let rooms = physics.rooms(&vehicles);
            (nodes[nodes.len() / 2][1] - nodes[0][1], rooms.water(&vehicles, [0.0, -5.0, 0.0]), rooms.water(&vehicles, [0.0, -2.0, 0.0]))
        };
        let (heavy, ..) = over(&beam, 180);
        let (free, none, _) = over(&beam, 120);
        let (dry, inside, outside) = over(&shell, 120);
        assert!(heavy < -0.02 && free > 0.02 && none.is_none(), "{heavy} {free} {none:?}");
        // The floor of the room is under its lowest cell, -5 of the grid.
        assert!(dry < -0.02, "{dry}");
        assert_eq!((inside, outside), (Some(-5.0 - 1.5 - 10.0), None));
    }

    /// A record of `server.spawnVehicleRope` waits while its vehicles can
    /// still be loaded, a second one like it too (`sub_140609990` always
    /// appends), and goes with a vehicle that is no more.
    #[test]
    fn a_scripts_rope_waits_for_vehicles_that_can_still_come() {
        let mut physics = Physics::new(None, Vec::new());
        for ends in [[1, 2], [1, 2], [2, 3], [3, 4]] {
            assert!(!physics.script_rope(&mut [], ends.map(|v| (v, [0; 3])), 5.0, 0));
        }
        // Let go by the streamer: it may be loaded again.
        physics.remove(2);
        assert_eq!(physics.ropes.waiting.len(), 4);
        physics.forget(2);
        // Who joins is given it as it was made.
        let [waiting, made] = physics.ropes_blob(|_| None).ropes;
        let ends = [3, 4].map(|vehicle| Corner { vehicle, ..Corner::default() });
        assert_eq!(waiting.iter().map(|r| (r.ends, r.length, r.set_length)).collect::<Vec<_>>(), [(ends, 5.0, true)]);
        assert!(made.is_empty());
    }

    /// Two flexible belts' rope link is a rope of their own
    /// (`sub_140431B70`), no hook's.
    #[test]
    fn two_belts_hang_a_rope() {
        let mut catalog = catalog();
        let text = BEAM.replace("rope_hook_winch", "gun_belt_flex").replace(r#""rope_hook""#, r#""gun_belt_flex""#);
        let mut vehicles = vec![vehicle(&text, &mut catalog)];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        assert_eq!(vehicles[0].logic.as_ref().unwrap().rope_parts().len(), 2);
        let ropes = physics.ropes.of(1);
        assert_eq!(ropes.len(), 1);
        assert_eq!(ropes[0].0, [u32::MAX; 2]);
        assert!((ropes[0].1 - 0.75).abs() < 1e-5 && ropes[0].2 == super::MASS, "{ropes:?}");
    }

    /// A pulley between two hooks (`sub_1404376F0`): the two ropes share
    /// their length by their anchors' pull at the pulley, which keeps the
    /// sum; its first output is the rope at its "Rope 1" node, the second
    /// the other; the plain hooks at the ends keep the length the pairing
    /// gave them (the spawn record's 0: the tick writes no output of an
    /// end with one rope node on a pulley's rope).
    #[test]
    fn a_pulley_shares_its_two_ropes() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut catalog = catalog();
            let text = r#"<vehicle is_static="true"><bodies><body unique_id="1"><components>
                <c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp y="8"/></o></c>
                <c d="rope_hook"><o r="1,0,0,0,1,0,0,0,1"><vp y="7"/></o></c>
                <c d="winch_pulley"><o r="1,0,0,0,1,0,0,0,1"><vp x="8" y="5"/></o></c>
                <c d="rope_hook"><o r="1,0,0,0,1,0,0,0,1"><vp x="16" y="9"/></o></c>
                </components></body></bodies><logic_node_links>
                <logic_node_link type="8"><voxel_pos_0 y="6"/><voxel_pos_1 x="8" y="6"/></logic_node_link>
                <logic_node_link type="8"><voxel_pos_0 x="8" y="4"/><voxel_pos_1 x="16" y="8"/></logic_node_link>
                </logic_node_links></vehicle>"#;
            let mut vehicles = vec![vehicle(text, &mut catalog)];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            assert_eq!(physics.ropes.ropes.len(), 2);
            let total = physics.ropes.ropes[0].length + physics.ropes.ropes[1].length;
            ticks(&mut physics, &mut vehicles, 1, 120);
            let (l0, l1) = (physics.ropes.ropes[0].length, physics.ropes.ropes[1].length);
            assert!((l0 + l1 - total).abs() < 1e-3, "{l0} + {l1} against {total}");
            let logic = vehicles[0].logic.as_ref().unwrap();
            let pulley = logic.hooks().iter().find(|h| h.subtype == hook::subtypes::PULLEY).unwrap();
            assert_eq!(pulley.lengths, [l0, l1]);
            assert!(pulley.slip != 0.0);
            assert!(logic.hooks().iter().filter(|h| h.subtype == hook::subtypes::ANCHOR).all(|h| h.lengths == [0.0; 2]));
        });
    }

    /// Four sail hooks whose links close a ring (`sub_14042C6A0`) are a
    /// sail of four ropes (`sub_140433040`), no hook's ropes; it has an
    /// area once ticked (`sub_14043E880`).
    #[test]
    fn four_sail_hooks_in_a_ring_are_a_sail() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut catalog = catalog();
            let mut text = String::from(r#"<vehicle is_static="true"><bodies><body unique_id="1"><components>"#);
            for (x, y) in [(0, 0), (0, 16), (12, 16), (12, 0)] {
                text += &format!(r#"<c d="rope_hook_sail"><o r="1,0,0,0,1,0,0,0,1"><vp x="{x}" y="{}"/></o></c>"#, y + 5);
            }
            text += "</components></body></bodies><logic_node_links>";
            for ((x0, y0), (x1, y1)) in [((0, 0), (0, 16)), ((0, 16), (12, 16)), ((12, 16), (12, 0)), ((12, 0), (0, 0))] {
                text += &format!(r#"<logic_node_link type="8"><voxel_pos_0 x="{x0}" y="{}"/><voxel_pos_1 x="{x1}" y="{}"/></logic_node_link>"#, y0 + 4, y1 + 4);
            }
            text += "</logic_node_links></vehicle>";
            let mut vehicles = vec![vehicle(&text, &mut catalog)];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            assert!(physics.ropes.ropes.is_empty());
            let sails = physics.ropes.sails.of();
            assert_eq!(sails.len(), 1, "{sails:?}");
            assert_eq!(sails[0].0, [0, 1, 2, 3]);
            ticks(&mut physics, &mut vehicles, 1, 60);
            let sails = physics.ropes.sails.of();
            println!("physics: sail (corners, area, fill, lift) {sails:?}");
            assert!(sails[0].1 > 1.0, "{sails:?}");
        });
    }

    /// The game's sailboat (`preset_sailboat`, `SW_GAME_ROM`): its eight
    /// sail hooks are two sails; no rope has a sail hook at an end.
    #[test]
    fn the_preset_sailboat_has_two_sails() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::Path::new(&rom);
        let Ok(bytes) = std::fs::read(rom.join("data/preset_vehicles_advanced/preset_sailboat.xml")) else {
            eprintln!("no preset_sailboat in {}: nothing checked", rom.display());
            return;
        };
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut catalog = Catalog::new(rom.join("data/definitions"));
            let text = String::from_utf8_lossy(&bytes).into_owned();
            let mut vehicles = vec![vehicle(&text, &mut catalog)];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            ticks(&mut physics, &mut vehicles, 1, 60);
            let sails = physics.ropes.sails.of();
            println!("physics: sailboat sails {sails:?}, ropes {:?}", physics.ropes.of(1));
            assert_eq!(sails.len(), 2, "{sails:?}");
            let logic = vehicles[0].logic.as_ref().unwrap();
            let sail_hooks: Vec<u32> = (0..logic.hooks().len() as u32).filter(|h| logic.hooks()[*h as usize].subtype == hook::subtypes::SAIL).collect();
            assert!(physics.ropes.of(1).iter().all(|r| r.0.iter().all(|h| !sail_hooks.contains(h))));
        });
    }

    /// Four net hooks whose links close a ring (`sub_14042C350`) are a net
    /// of four ropes (`sub_140432970`, `sub_140429D90`), no hook's ropes;
    /// a corner's "down" spreads it by 0.0025 a tick (`sub_14043B900`),
    /// "up" draws it in, never below 0.25.
    #[test]
    fn four_net_hooks_in_a_ring_are_a_net() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut catalog = catalog();
            let mut text = String::from(r#"<vehicle is_static="true"><bodies><body unique_id="1"><components>"#);
            for (x, z) in [(0, 0), (0, 8), (8, 8), (8, 0)] {
                text += &format!(r#"<c d="rope_hook_net"><o r="1,0,0,0,1,0,0,0,1"><vp x="{x}" y="5" z="{z}"/></o></c>"#);
            }
            text += "</components></body></bodies><logic_node_links>";
            for ((x0, z0), (x1, z1)) in [((0, 0), (0, 8)), ((0, 8), (8, 8)), ((8, 8), (8, 0)), ((8, 0), (0, 0))] {
                text += &format!(r#"<logic_node_link type="8"><voxel_pos_0 x="{x0}" y="4" z="{z0}"/><voxel_pos_1 x="{x1}" y="4" z="{z1}"/></logic_node_link>"#);
            }
            text += "</logic_node_links></vehicle>";
            let mut vehicles = vec![vehicle(&text, &mut catalog)];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            assert!(physics.ropes.ropes.is_empty());
            let nets = physics.ropes.nets.of();
            assert_eq!(nets, vec![([0, 1, 2, 3], 1.0, true)]);
            let down = vehicles[0].logic.as_ref().unwrap().hooks()[2].slot_index(Slot::WinchDown).unwrap();
            vehicles[0].logic.as_mut().unwrap().values_mut().0[down as usize] = true;
            ticks(&mut physics, &mut vehicles, 1, 40);
            let spread = physics.ropes.nets.of()[0].1;
            assert!((spread - (1.0 + 40.0 * super::nets::SPREAD_STEP)).abs() < 1e-4, "{spread}");
            let logic = vehicles[0].logic.as_mut().unwrap();
            let up = logic.hooks()[0].slot_index(Slot::WinchUp).unwrap();
            logic.values_mut().0[down as usize] = false;
            logic.values_mut().0[up as usize] = true;
            ticks(&mut physics, &mut vehicles, 41, 600);
            assert_eq!(physics.ropes.nets.of()[0].1, super::nets::SPREAD_LEAST);
        });
    }

    /// `sub_140433A30` and `sub_140433BD0`: which hooks a rope, hose or
    /// cable joins.
    #[test]
    fn which_hooks_a_held_rope_fits() {
        use super::held::{hook_takes, hooks_take};
        // A rope: anchor to anchor, anchor to winch, winch to pulley,
        // pulley to anchor; never to a net or a sail.
        assert!(hooks_take(0, 0, 0) && hooks_take(0, 0, 3) && hooks_take(0, 3, 5) && hooks_take(0, 5, 0));
        assert!(!hooks_take(0, 0, 7) && !hooks_take(0, 10, 0) && !hooks_take(0, 7, 0));
        // A hose: its own and hose pulleys, and winches; not an anchor.
        assert!(hooks_take(1, 1, 8) && hooks_take(1, 3, 8) && !hooks_take(1, 0, 0));
        // A cable: cable pulleys.
        assert!(hooks_take(2, 9, 2) && hooks_take(2, 2, 9) && !hooks_take(2, 0, 9));
        assert!(hook_takes(0, 0) && hook_takes(0, 3) && hook_takes(0, 5) && !hook_takes(1, 5) && hook_takes(1, 8) && hook_takes(2, 9));
        assert!(!hook_takes(0, 7) && !hook_takes(0, 10));
    }

    /// Request 83 (`sub_1405F3130`): a character with a rope in hand
    /// takes a free rope from the anchor (`sub_14042FBA0`), hangs it on the
    /// winch (`sub_1404306D0`: a rope between the hooks, the slot
    /// emptied), and with an empty hand takes it off the winch again: a
    /// free rope from the anchor to the character, the rope back in the
    /// slot as held. A rope a character holds is not taken off its hook.
    #[test]
    fn a_character_hangs_a_rope_between_two_hooks() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            use super::UseHook;
            use sw_proto::object::Item;
            let mut catalog = catalog();
            let text = BEAM.replace(r#"<logic_node_link type="8"><voxel_pos_0 y="4"/><voxel_pos_1 x="3" y="4"/></logic_node_link>"#, "");
            let mut vehicles = vec![vehicle(&text, &mut catalog)];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            assert!(physics.ropes.ropes.is_empty());
            physics.keep_characters(&[crate::physics::characters::Live { id: 7, position: [1.0, 50.0, 1.0], male: true, look: [0.0; 2], seated: false, dead: false, keys: crate::physics::characters::Keys::default(), outfit: 0, npc: false }]);
            let rope = Item { item: 22, ..Item::EMPTY };
            let at = |voxel: [i32; 3], used: bool| UseHook { vehicle: 1, body: 0, voxel, slot: 2, item: rope, used, node: [0, -1, 0] };
            let (winch, anchor) = ([0, 5, 0], [3, 5, 0]);
            // The anchor's rope to the character.
            let got = physics.use_rope_hook(&mut vehicles, 7, Some(rope), &at(anchor, true));
            assert_eq!(got, Some((2, Item { is_active: true, ..rope })));
            assert_eq!(physics.ropes.held(7), vec![(1, 0.0, true)]);
            // The anchor's rope is not taken off while held.
            assert_eq!(physics.use_rope_hook(&mut vehicles, 7, None, &at(anchor, false)), None);
            // Hung on the winch.
            let got = physics.use_rope_hook(&mut vehicles, 7, Some(rope), &at(winch, true));
            assert_eq!(got.map(|g| (g.0, g.1.item, g.1.is_active)), Some((2, 0, false)));
            assert!(physics.ropes.held(7).is_empty());
            assert_eq!(physics.ropes.of(1).iter().map(|r| r.0).collect::<Vec<_>>(), vec![[1, 0]]);
            let logic = vehicles[0].logic.as_ref().unwrap();
            assert_eq!((logic.hooks()[1].partners[0].map(|p| p.hook), logic.hooks()[0].partners[0].map(|p| p.hook)), (Some(0), Some(1)));
            assert_eq!((logic.hooks()[1].owner[0], logic.hooks()[0].owner[0]), (true, false));
            ticks(&mut physics, &mut vehicles, 1, 5);
            // Taken off the winch: a free rope from the anchor.
            let got = physics.use_rope_hook(&mut vehicles, 7, None, &at(winch, false));
            assert_eq!(got.map(|g| (g.1.item, g.1.is_active)), Some((22, true)));
            assert_eq!(physics.ropes.held(7), vec![(1, 0.0, true)]);
            assert_eq!(vehicles[0].logic.as_ref().unwrap().hooks()[0].partners[0], None);
            ticks(&mut physics, &mut vehicles, 6, 5);
            assert!(physics.ropes.held(7)[0].1 > 0.0);
            // The character leaves: its rope goes.
            physics.keep_characters(&[]);
            assert!(physics.ropes.held(7).is_empty());
        });
    }

    /// A static square of four hooks of `kind`, their rope nodes linked
    /// in a ring; the body's `unique_id` is 21.
    fn ring(kind: &str) -> String {
        let at = [(0, 0), (0, 8), (8, 8), (8, 0)];
        let hooks: String = at.iter().map(|(x, z)| format!(r#"<c d="{kind}"><o r="1,0,0,0,1,0,0,0,1"><vp x="{x}" y="5" z="{z}"/></o></c>"#)).collect();
        let links: String = (0..4)
            .map(|i| {
                let ((x0, z0), (x1, z1)) = (at[i], at[(i + 1) % 4]);
                format!(r#"<logic_node_link type="8"><voxel_pos_0 x="{x0}" y="4" z="{z0}"/><voxel_pos_1 x="{x1}" y="4" z="{z1}"/></logic_node_link>"#)
            })
            .collect();
        format!(r#"<vehicle is_static="true"><bodies><body unique_id="21"><components>{hooks}</components></body></bodies><logic_node_links>{links}</logic_node_links></vehicle>"#)
    }

    /// The spawn tells of its nets and sails (events 187 and 191, v1.15.33
    /// `sub_1404B4E10`), once; the scheduler's pick of a vehicle of their
    /// side lengths (188, 192, `sub_1404829B0`); who joins is given them
    /// (event 65); they come back as they were with a vehicle that was
    /// only unloaded, and go with one that is no more.
    #[test]
    fn nets_and_sails_are_told_and_kept() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            for (kind, sail) in [("rope_hook_net", false), ("rope_hook_sail", true)] {
                let mut catalog = catalog();
                let mut vehicles = vec![vehicle(&ring(kind), &mut catalog)];
                let mut physics = Physics::new(None, Vec::new());
                let corner = |x: i32, z: i32| Corner { vehicle: 1, body: 21, voxel: [x, 4, z] };
                let corners = [corner(0, 0), corner(0, 8), corner(8, 8), corner(8, 0)];
                let expected = if sail { Event::CreateSail { corners, color: [0xFF; 4] } } else { Event::CreateNet { corners } };
                assert_eq!(physics.tell_spawn_ropes(&[&vehicles[0]]), [expected.clone()]);
                // And of nothing else to a client that takes the vehicle
                // anew, now or when it is made.
                let again = |physics: &Physics| [1, 2].map(|v| physics.ropes_on(v));
                assert_eq!(again(&physics), [vec![expected.clone()], vec![]]);
                // Not in the world yet: a joiner is given it as waiting.
                let of = |physics: &Physics| {
                    let blob = physics.ropes_blob(|_| None);
                    let blob = sw_proto::ropes::RopesBlob::decode(&blob.encode().unwrap()).unwrap();
                    if sail {
                        blob.sails.map(|l| l.iter().map(|r| (r.corners, r.lengths)).collect::<Vec<_>>())
                    } else {
                        blob.nets.map(|l| l.iter().map(|r| (r.corners, r.lengths)).collect::<Vec<_>>())
                    }
                };
                assert_eq!(of(&physics).map(|l| l.len()), [1, 0]);
                assert!(physics.add(&mut vehicles[0]));
                let mut told = Vec::new();
                for tick in 1..60 {
                    physics.tick_logic(&mut vehicles, tick);
                    told.extend(physics.step(&mut vehicles, tick));
                }
                assert!(!told.iter().any(|e| matches!(e, Event::CreateNet { .. } | Event::CreateSail { .. })), "{told:?}");
                let [waiting, made] = of(&physics);
                assert!(waiting.is_empty() && made.len() == 1 && made[0].0 == corners, "{made:?}");
                assert_eq!(again(&physics), [vec![expected], vec![]]);
                let synced = physics.sync_ropes(1);
                let (at, lengths) = match &synced[..] {
                    [Event::SyncNet { corners, lengths }] if !sail => (*corners, *lengths),
                    [Event::SyncSail { corners, lengths }] if sail => (*corners, *lengths),
                    other => panic!("{other:?}"),
                };
                assert_eq!((at, lengths), made[0]);
                assert!(lengths.iter().all(|l| *l > 0.1), "{lengths:?}");
                assert!(physics.sync_ropes(2).is_empty());
                physics.remove(1);
                assert!(physics.sync_ropes(1).is_empty());
                assert_eq!(of(&physics), [vec![(corners, lengths)], vec![]]);
                assert!(physics.add(&mut vehicles[0]));
                assert_eq!(of(&physics), [vec![], vec![(corners, lengths)]]);
                physics.forget(1);
                assert!(physics.ropes_blob(|_| None).is_empty());
            }
        });
    }

    /// The nets and sails of a save are made again once, at the hooks they
    /// were at, with the sides they had (`sub_14047FE20`).
    #[test]
    fn nets_and_sails_come_back_from_a_save() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            for (kind, open) in ["rope_hook_net", "rope_hook_sail"].into_iter().flat_map(|k| [(k, false), (k, true)]) {
                let mut catalog = catalog();
                let mut vehicles = vec![vehicle(&ring(kind), &mut catalog)];
                let mut physics = Physics::new(None, Vec::new());
                physics.tell_spawn_ropes(&[&vehicles[0]]);
                assert!(physics.add(&mut vehicles[0]));
                ticks(&mut physics, &mut vehicles, 1, 20);
                let there = |p: &Physics| (p.sync_ropes(1), p.ropes.nets.of(), p.ropes.sails.of().into_iter().map(|s| s.0).collect::<Vec<_>>());
                let before = there(&physics);
                assert_eq!(before.0.len(), 1);
                let mut kept = physics.ropes_to_keep(vehicles.iter(), &[]).unwrap();
                assert!(kept.open.is_empty());
                assert!(sw_proto::ropes::RopesBlob::decode(&physics.ropes_to_keep(vehicles.iter(), &[1]).unwrap().records).unwrap().is_empty());
                if open {
                    // Its links looked at once more give no second one.
                    kept.open.push(1);
                }
                let mut physics = Physics::new(None, Vec::new());
                assert_eq!(physics.restore_ropes(&kept, [1].into_iter()), Some(1));
                assert!(physics.add(&mut vehicles[0]));
                assert_eq!(there(&physics), before, "{kind} {open}");
            }
        });
    }

    /// A save has the ropes as they are, not as the documents have them
    /// (`sub_14047FE20`): one hung in play comes back with its length, one
    /// that was taken off does not, a vehicle that never was in the world
    /// still gets those of its document, and what does not read is told.
    #[test]
    fn the_ropes_of_a_save_are_those_there_were() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut catalog = catalog();
            let one = |id: u32, z: i32| {
                format!(
                    r#"<vehicle is_static="true"><bodies><body unique_id="{id}"><components>
                    <c d="rope_hook"><o r="1,0,0,0,1,0,0,0,1"><vp y="5" z="{z}"/></o></c>
                    <c d="rope_hook"><o r="1,0,0,0,1,0,0,0,1"><vp x="3" y="5" z="{z}"/></o></c>
                    </components></body></bodies><logic_node_links>
                    <logic_node_link type="8"><voxel_pos_0 x="0" y="4" z="{z}"/><voxel_pos_1 x="3" y="4" z="{z}"/></logic_node_link>
                    </logic_node_links></vehicle>"#
                )
            };
            let mut vehicles: Vec<Vehicle> = (0..3).map(|k| vehicle(&one(31 + k, 3 * k as i32), &mut catalog)).collect();
            for (k, v) in vehicles.iter_mut().enumerate() {
                (v.id, v.group_id) = (k as u32 + 1, k as u32 + 1);
            }
            let mut physics = Physics::new(None, Vec::new());
            physics.tell_spawn_ropes(&[&vehicles[0]]);
            physics.tell_spawn_ropes(&[&vehicles[1]]);
            // The third is a record only, and was not looked at.
            assert!(physics.add(&mut vehicles[0]) && physics.add(&mut vehicles[1]));
            ticks(&mut physics, &mut vehicles[..2], 1, 3);
            assert_eq!(physics.ropes.ropes.len(), 2);
            // The first one's own rope is taken off, and an addon hangs one
            // of 7.5 m between the two.
            let gone = physics.ropes.ropes.iter().position(|r| r.ends[0].vehicle == 1).unwrap();
            let gone = physics.ropes.ropes.remove(gone);
            physics.space.remove_soft_rope(gone.body);
            assert!(physics.ropes.script([(1, [3, 5, 0]), (2, [0, 5, 3])], 7.5, 0, &mut vehicles[..2], &mut physics.space));
            ticks(&mut physics, &mut vehicles[..2], 4, 3);
            let there = |p: &Physics| {
                let mut all: Vec<_> = p.ropes.ropes.iter().map(|r| (r.corners().map(|c| (c.vehicle, c.voxel)), r.length, r.kind)).collect();
                all.sort_by_key(|r| r.0);
                all
            };
            let before = there(&physics);
            assert_eq!(before.iter().map(|r| r.0.map(|e| e.0)).collect::<Vec<_>>(), [[1, 2], [2, 2]]);
            assert_eq!(before[0].1, 7.5);
            let told = |vehicle| {
                let ends = physics.ropes_on(vehicle).into_iter().map(|e| match e {
                    Event::CreateRope { vehicle_a, voxel_a, vehicle_b, voxel_b, .. } => [(vehicle_a, voxel_a), (vehicle_b, voxel_b)],
                    other => panic!("{other:?}"),
                });
                let mut ends: Vec<_> = ends.collect();
                ends.sort();
                ends
            };
            assert_eq!([1, 2].map(told), [vec![before[0].0], vec![before[0].0, before[1].0]]);
            let kept = physics.ropes_to_keep(vehicles.iter(), &[]).unwrap();
            assert_eq!(kept.open, [3]);

            let mut physics = Physics::new(None, Vec::new());
            assert_eq!(physics.restore_ropes(&kept, [1, 2, 3].into_iter()), Some(2));
            // Saved again before anyone came near: the same.
            assert_eq!(physics.ropes_to_keep(vehicles.iter(), &[]).unwrap().open, [3]);
            for v in &mut vehicles {
                assert!(physics.add(v));
            }
            ticks(&mut physics, &mut vehicles, 7, 3);
            let after = there(&physics);
            assert_eq!(after[..2], before[..]);
            assert_eq!(after[2..].iter().map(|r| r.0.map(|e| e.0)).collect::<Vec<_>>(), [[3, 3]]);

            let broken = crate::save::KeptRopes { records: kept.records[..kept.records.len() - 1].to_vec(), open: Vec::new() };
            assert_eq!(Physics::new(None, Vec::new()).restore_ropes(&broken, [1].into_iter()), None);
        });
    }

    /// Vehicles of a spawn put somewhere else (v1.15.33 `sub_140657B70`):
    /// their rope to another spawn's vehicle is gone, on the clients too
    /// (event 186 with its flag); the one within the spawn waits for its
    /// vehicles, as long as it was.
    #[test]
    fn a_spawn_put_elsewhere_parts_its_ropes() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut catalog = catalog();
            // A winch over one end, a hook over the other, three voxels of
            // `z` for each vehicle.
            let one = |id: u32, z: i32, link: &str| {
                format!(
                    r#"<vehicle is_static="true"><bodies><body unique_id="{id}"><components>
                    <c d="rope_hook_winch"><o r="1,0,0,0,1,0,0,0,1" input_velocity="1"><vp y="5" z="{z}"/></o></c>
                    <c d="rope_hook"><o r="1,0,0,0,1,0,0,0,1"><vp x="3" y="5" z="{z}"/></o></c>
                    </components></body></bodies><logic_node_links>{link}</logic_node_links></vehicle>"#
                )
            };
            let link = r#"<logic_node_link type="8"><voxel_pos_0 x="0" y="4" z="0"/><voxel_pos_1 x="3" y="4" z="0"/></logic_node_link>"#;
            let mut vehicles = vec![vehicle(&one(31, 0, link), &mut catalog), vehicle(&one(32, 3, ""), &mut catalog)];
            (vehicles[1].id, vehicles[1].group_id) = (2, vehicles[0].group_id + 1);
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]) && physics.add(&mut vehicles[1]));
            // A player's rope from the first one's hook to the second's winch.
            let ends = [Corner { vehicle: 1, body: 31, voxel: [3, 4, 0] }, Corner { vehicle: 2, body: 32, voxel: [0, 4, 3] }];
            physics.ropes.waiting.push(super::Waiting { ends, kind: 0, flags: [true, false, false, false], free: false, length: 0.0, as_apart: true, variant: 0, away: false });
            physics.ropes.due = true;
            ticks(&mut physics, &mut vehicles, 1, 5);
            let own = [Corner { vehicle: 1, body: 31, voxel: [0, 4, 0] }, Corner { vehicle: 1, body: 31, voxel: [3, 4, 0] }];
            let length = physics.ropes.ropes.iter().find(|r| r.corners() == own).unwrap().length;
            assert_eq!(physics.ropes.ropes.len(), 2);
            let told = physics.part_ropes(&[1], &[1]);
            assert_eq!(told, [Event::DestroyRope { ends: own, destroy: false }, Event::DestroyRope { ends, destroy: true }]);
            assert!(physics.ropes.ropes.is_empty());
            assert_eq!(physics.ropes.waiting.iter().map(|w| (w.ends, w.length, w.as_apart)).collect::<Vec<_>>(), [(own, length, false)]);
            // Taken out and back in: its own rope is made again, the other
            // is not.
            physics.remove(1);
            assert!(physics.add(&mut vehicles[0]));
            ticks(&mut physics, &mut vehicles, 6, 2);
            assert_eq!(physics.ropes.ropes.iter().map(|r| r.corners()).collect::<Vec<_>>(), [own]);
            assert_eq!(vehicles[1].logic.as_ref().unwrap().hooks()[0].partners[0], None);
        });
    }

    /// `sub_1405FCC70`, `sub_1405FB590`: when one vehicle of a spawn is put
    /// elsewhere or reset, the ropes of the spawn's others wait too, until
    /// a vehicle at their end comes into the world again.
    #[test]
    fn one_vehicle_put_elsewhere_parts_the_ropes_of_its_whole_spawn() {
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let mut catalog = catalog();
            let one = |id: u32, z: i32| {
                format!(
                    r#"<vehicle is_static="true"><bodies><body unique_id="{id}"><components>
                    <c d="rope_hook"><o r="1,0,0,0,1,0,0,0,1"><vp y="5" z="{z}"/></o></c>
                    <c d="rope_hook"><o r="1,0,0,0,1,0,0,0,1"><vp x="3" y="5" z="{z}"/></o></c>
                    </components></body></bodies><logic_node_links>
                    <logic_node_link type="8"><voxel_pos_0 x="0" y="4" z="{z}"/><voxel_pos_1 x="3" y="4" z="{z}"/></logic_node_link>
                    </logic_node_links></vehicle>"#
                )
            };
            let mut vehicles = vec![vehicle(&one(31, 0), &mut catalog), vehicle(&one(32, 3), &mut catalog)];
            (vehicles[1].id, vehicles[1].group_id) = (2, vehicles[0].group_id);
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]) && physics.add(&mut vehicles[1]));
            ticks(&mut physics, &mut vehicles, 1, 3);
            let own = [(1, 31, 0), (2, 32, 3)].map(|(vehicle, body, z)| [0, 3].map(|x| Corner { vehicle, body, voxel: [x, 4, z] }));
            let there = |physics: &Physics| physics.ropes.ropes.iter().map(|r| r.corners()).collect::<Vec<_>>();
            assert_eq!(there(&physics), own);
            let gone = |k: usize| Event::DestroyRope { ends: own[k], destroy: false };
            let told = |physics: &mut Physics, vehicles: &mut [Vehicle], tick: u32| {
                physics.tick_logic(vehicles, tick);
                physics.step(vehicles, tick).into_iter().filter(|e| matches!(e, Event::DestroyRope { .. })).collect::<Vec<_>>()
            };
            // Both put elsewhere, one after the other: in again, both have
            // their ropes.
            assert_eq!(physics.part_ropes(&[1, 2], &[1]), [gone(0), gone(1)]);
            assert!(physics.part_ropes(&[1, 2], &[2]).is_empty());
            for (k, id) in [1, 2].into_iter().enumerate() {
                physics.remove(id);
                assert!(physics.add(&mut vehicles[k]));
            }
            assert!(told(&mut physics, &mut vehicles, 4).is_empty());
            assert_eq!(there(&physics).len(), 2);
            // The first alone: the other's rope is away until it comes in
            // again; its hooks still have each other.
            assert_eq!(physics.part_ropes(&[1, 2], &[1]), [gone(0), gone(1)]);
            physics.remove(1);
            assert!(physics.add(&mut vehicles[0]));
            assert!(told(&mut physics, &mut vehicles, 5).is_empty());
            // Another rope that is made then does not bring it back.
            physics.ropes.due = true;
            assert!(told(&mut physics, &mut vehicles, 6).is_empty());
            assert_eq!(there(&physics), [own[0]]);
            assert!(vehicles[1].logic.as_ref().unwrap().hooks()[0].partners[0].is_some());
            physics.remove(2);
            assert!(physics.add(&mut vehicles[1]));
            assert_eq!(there(&physics), own);
        });
    }
}

#[cfg(test)]
impl Ropes {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        vec![
            ("Ropes.ropes", self.ropes.len()),
            ("Ropes.pending", self.pending.len()),
            ("Ropes.waiting", self.waiting.len()),
            ("Ropes.known", self.known.len()),
            ("Ropes.orphans", self.orphans.len()),
            ("Ropes.told", self.told.len()),
            ("Ropes.told_of", self.told_of.len()),
            ("Ropes.spawned", self.spawned.len()),
        ]
    }
}
