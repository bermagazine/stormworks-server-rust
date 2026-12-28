//! Ropes a player's character takes and hangs: request 83
//! `use_rope_hook`, which the original passes on as event 34 and applies
//! on its own copy (`sub_1405F3130`; `reference/notes/read_other_forces.md`
//! 1.8). Read in the original (v1.15.26):
//!
//! * the hook is the component at the request's body and cell, its rope
//!   node the one whose position in the definition the request names
//!   (`sub_1402C6F00`); the item that counts is the one in the hand (the
//!   inventory's active slot), the slot changed the request's;
//! * with a rope (item 22), hose (16) or cable (7) in hand and the request's
//!   "used" set - a rope of type 0, 1, 2, a rope's length by its variant
//!   (`uses`: 0, 1, 2, 4, 8, 16 m; a hose and a cable 0):
//!   * a character that holds a rope hangs it on this hook
//!     (`sub_140433710`: not the same hook, no rope between those two nodes
//!     yet, the two hooks' subtypes fit the type (`sub_140433A30`), the
//!     anchors no farther apart than the length (40 m for 0), and a node
//!     of a hook that is not a plain anchor free): the held rope goes and
//!     a rope between the two hooks is made (`sub_1404306D0`: as long as
//!     the item or the gap if longer, the held rope's hook its first end;
//!     each hook's old partner let go), its variant kept (`+140`), the
//!     slot emptied;
//!   * else a rope from this hook to the character (`sub_140433BD0`: the
//!     hook fits the type, the character within reach, a node of a hook
//!     that is not a plain anchor free; `sub_14042FBA0`: its length the
//!     item's, free (`+124`) when 0; the hook's old partner let go, its own
//!     pointer to it left; its number output the length), the slot the
//!     item with its "active" byte set;
//! * else, from a rope at that node no character holds: when its other end
//!   is no other hook it goes and the item comes back into the slot; else
//!   it goes and a free rope from the other hook to the character is made,
//!   the item in the slot as held (the variant is lost: `uses` 0).
//!
//! The sound it plays (`sub_1405FCEC0`, "primary") and the request a
//! client sends for its own character's slot (76) are the clients'.

use sw_core::logic::hook::{self, Partner};
use sw_core::space::{BodyId, Space};
use sw_proto::object::Item;

use super::{distance, let_go, logic_mut, logic_of, End, Holder, Rope, Ropes, DAMPING, LONGEST, MASS, NET_DAMPING, NO_VEHICLE, RES, TYPE6_MASS};
use crate::vehicle::Vehicle;

/// The items a character hangs ropes with, and the rope type of each.
pub const ROPE_ITEM: u32 = 22;
pub const HOSE_ITEM: u32 = 16;
pub const CABLE_ITEM: u32 = 7;
/// A rope item's length by its variant (`dword_140901638`).
pub const ROPE_LENGTHS: [f32; 6] = [0.0, 1.0, 2.0, 4.0, 8.0, 16.0];

/// Request 83 (event 34 without the peer): the vehicle, its body and the
/// hook's cell, the slot, the item, whether it is used, and the rope
/// node's position in the hook's definition.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct UseHook {
    pub vehicle: u32,
    pub body: u32,
    pub voxel: [i32; 3],
    pub slot: u32,
    pub item: Item,
    pub used: bool,
    pub node: [i32; 3],
}

impl UseHook {
    /// The request's 59 bytes (`sub_140165520`).
    pub(crate) fn read(body: &[u8]) -> Option<UseHook> {
        let word = |at: usize| body.get(at..at + 4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
        let cell = |at: usize| Some([word(at)? as i32, word(at + 4)? as i32, word(at + 8)? as i32]);
        Some(UseHook {
            vehicle: word(0)?,
            body: word(4)?,
            voxel: cell(8)?,
            slot: word(20)?,
            item: crate::character::read_item(body.get(24..46)?)?,
            used: *body.get(46)? == 1,
            node: cell(47)?,
        })
    }
}

/// The rope type an item in hand makes.
fn kind_of_item(item: u32) -> Option<u32> {
    match item {
        ROPE_ITEM => Some(0),
        HOSE_ITEM => Some(1),
        CABLE_ITEM => Some(2),
        _ => None,
    }
}

/// The item a rope of a type comes back as (0 for another type).
fn item_of_kind(kind: u32) -> u32 {
    match kind {
        0 => ROPE_ITEM,
        1 => HOSE_ITEM,
        2 => CABLE_ITEM,
        _ => 0,
    }
}

/// What the slot gets: nothing, or an item (all white, nothing else).
fn bare(item: u32, held: bool) -> Item {
    Item { item, oxygen: 0.0, uses: 0, is_active: held, color: [0xFF; 4], vehicle_inventory_id: 0, is_surpressed: false }
}

/// Whether a rope of type `kind` may join a hook of subtype `a` to one of
/// subtype `b` (`sub_140433A30`, its branches as they are).
pub fn hooks_take(kind: u32, a: u32, b: u32) -> bool {
    if a == kind && b == kind {
        return true;
    }
    if a == 7 {
        return false;
    }
    if b == 7 || a == 10 || b == 10 || a == 11 || b == 11 || a == 12 || b == 12 {
        return false;
    }
    // Up to LABEL_46.
    if a == 3 {
        if b == 3 {
            return true;
        }
        match kind {
            0 => {
                if b == 0 || b == 5 {
                    return true;
                }
                return label_49(a, b);
            }
            1 if b == 1 || b == 8 => return true,
            2 if b == 2 || b == 9 => return true,
            _ => {}
        }
    } else {
        if b == 3 {
            match kind {
                0 => {
                    if a == 0 || a == 5 {
                        return true;
                    }
                    return label_46(a, b);
                }
                1 if a == 1 || a == 8 => return true,
                2 if a == 2 || a == 9 => return true,
                _ => {}
            }
        }
        if a == 5 && (b == 0 || b == 5) {
            return true;
        }
    }
    label_46(a, b)
}

fn label_46(a: u32, b: u32) -> bool {
    if b == 5 && (a == 0 || a == 5) {
        return true;
    }
    label_49(a, b)
}

fn label_49(a: u32, b: u32) -> bool {
    if a == 8 {
        if b == 1 || b == 8 {
            return true;
        }
    } else {
        if b == 8 && a == 1 {
            return true;
        }
        if a == 9 {
            return b == 2 || b == 9;
        }
    }
    // LABEL_6.
    if b == 9 {
        return a == 2;
    }
    false
}

/// Whether a hook of subtype `s` takes a rope of type `kind` to a
/// character (`sub_140433BD0`).
pub fn hook_takes(kind: u32, s: u32) -> bool {
    if s == kind || s == hook::subtypes::WINCH {
        return true;
    }
    match s {
        hook::subtypes::PULLEY => kind == 0 || kind == 5,
        hook::subtypes::HOSE_PULLEY => kind == 1 || kind == 8,
        hook::subtypes::CABLE_PULLEY => kind == 2 || kind == 9,
        _ => false,
    }
}

/// A pulley's node "Rope 2" is its second (`+2720`); any other hook's
/// rope is its first (`+2712`).
fn which(e: &End) -> bool {
    matches!(e.holder, Holder::Hook { second: true, subtype: hook::subtypes::PULLEY | hook::subtypes::HOSE_PULLEY | hook::subtypes::CABLE_PULLEY, .. })
}

/// Its farthest reach: the item's length, 40 m for none.
fn reach(length: f32) -> f32 {
    if length == 0.0 {
        LONGEST
    } else {
        length
    }
}

fn mass_of(kind: u32) -> f64 {
    f64::from(if kind == 6 { TYPE6_MASS } else { MASS })
}

/// A hook's old partner on its rope `second` is told to let go (the
/// loud let-go of `sub_14042FBA0` / `sub_1404306D0`: its outputs reset).
fn let_go_old(vehicles: &mut [Vehicle], e: &End, second: bool) {
    let Some((h, _)) = e.hook() else { return };
    let old = logic_of(vehicles, e.vehicle).and_then(|l| l.hooks().get(h as usize)).and_then(|x| x.partners[usize::from(second)]);
    let Some(old) = old else { return };
    if let Some(l) = logic_mut(vehicles, old.vehicle) {
        let back = l.hooks().get(old.hook as usize).and_then(|o| o.partners.iter().position(|q| q.is_some_and(|q| q.vehicle == e.vehicle && q.hook == h)));
        if let Some(back) = back {
            let_go(l, old.hook, back == 1, true);
        }
    }
}

impl Ropes {
    /// The rope with an end at a hook's rope node (`sub_140437A20`).
    fn rope_at(&self, vehicle: u32, hook: u32, node: [i32; 3]) -> Option<usize> {
        self.ropes.iter().position(|r| r.ends.iter().any(|e| e.at(vehicle, hook, node)))
    }

    /// Of each rope a character holds: its hook, the rope's length and
    /// whether it is free. For prints.
    #[cfg(test)]
    pub(in crate::physics) fn held(&self, character: u32) -> Vec<(u32, f32, bool)> {
        self.ropes.iter().filter(|r| r.character == Some(character)).map(|r| (r.ends[0].hook().map_or(u32::MAX, |h| h.0), r.length, r.free)).collect()
    }

    /// The vehicle and hook of the rope a character holds, when a hose can
    /// come from it (the tick of what it holds takes the rope's component
    /// at `+232`, else at `+288`).
    pub(in crate::physics) fn hose_of(&self, character: u32) -> Option<(u32, u32)> {
        let rope = self.ropes.iter().find(|r| r.character == Some(character))?;
        let end = rope.ends.iter().find(|e| e.hook().is_some())?;
        matches!(end.subtype(), Some(hook::subtypes::HOSE | hook::subtypes::WINCH | hook::subtypes::HOSE_PULLEY)).then(|| end.hook().map(|(h, _)| (end.vehicle, h))).flatten()
    }

    /// Event 34 applied on the server's copy (`sub_1405F3130`): `character`
    /// (its object id and standing body) uses a rope node of a hook with
    /// `active`, the item in its hand. Returns what its slot gets.
    pub(in crate::physics) fn use_hook(&mut self, vehicles: &mut [Vehicle], space: &mut Space, character: (u32, BodyId), active: Option<Item>, ev: &UseHook) -> Option<(u32, Item)> {
        let logic = logic_of(vehicles, ev.vehicle)?;
        let hook = logic.rope_hook_at(ev.body, ev.voxel)?;
        let cell = logic.hooks().get(hook as usize)?.ropes.iter().find(|n| n.local == ev.node)?.cell;
        let this = self.find(ev.vehicle, cell)?;
        let you = End { vehicle: NO_VEHICLE, body_id: 0, holder: Holder::Character { id: character.0 }, node: [0; 3], piece: character.1, cell: [0.0; 3], local: [0.0; 3], mass: 0.0 };
        let taken = active.filter(|_| ev.used).and_then(|i| kind_of_item(i.item).map(|k| (k, i)));
        let Some((kind, item)) = taken else {
            // Taken off the hook.
            let i = self.rope_at(ev.vehicle, hook, cell)?;
            let r = self.ropes[i];
            if r.character.is_some() {
                return None;
            }
            let mine = |e: &End| e.vehicle == ev.vehicle && e.hook().is_some_and(|h| h.0 == hook);
            let other = if mine(&r.ends[0]) { r.ends[1] } else { r.ends[0] };
            if other.hook().is_none() || mine(&other) {
                self.drop_rope(i, vehicles, space);
                return Some((ev.slot, bare(item_of_kind(r.kind), false)));
            }
            self.drop_rope(i, vehicles, space);
            let made = self.hang_on_character(other, you, r.kind, 0.0, vehicles, space)?;
            self.ropes[made].free = true;
            return Some((ev.slot, bare(item_of_kind(r.kind), true)));
        };
        let length = if kind == 0 { ROPE_LENGTHS.get(item.uses as usize).copied().unwrap_or(0.0) } else { 0.0 };
        let subtype = this.subtype().unwrap_or(0);
        if let Some(h) = self.ropes.iter().position(|r| r.character == Some(character.0)) {
            // sub_140433710: the held rope's hook end (its first, when that
            // is a hook) and this hook.
            let held = self.ropes[h];
            let first = if held.ends[0].hook().is_some() { held.ends[0] } else { held.ends[1] };
            let theirs = first.subtype().unwrap_or(0);
            let mut ok = false;
            if first.hook().is_some() && !(first.vehicle == this.vehicle && first.hook().map(|x| x.0) == Some(hook)) {
                let pair = |r: &Rope| (r.ends[0].at(first.vehicle, first.hook().map_or(0, |x| x.0), first.node) && r.ends[1].at(this.vehicle, hook, this.node)) || (r.ends[0].at(this.vehicle, hook, this.node) && r.ends[1].at(first.vehicle, first.hook().map_or(0, |x| x.0), first.node));
                if !self.ropes.iter().any(pair) {
                    ok = hooks_take(kind, theirs, subtype);
                }
            }
            let (Some(a), Some(b)) = (space.world_point(first.piece, first.local), space.world_point(this.piece, this.local)) else { return None };
            if (distance(a, b) as f32) > reach(length) {
                return None;
            }
            if ok && (theirs > 0 || subtype > 0) {
                ok = self.rope_at(ev.vehicle, hook, cell).is_none();
            }
            if !ok {
                return None;
            }
            self.drop_rope(h, vehicles, space);
            let made = self.hang_between(first, this, kind, length, vehicles, space)?;
            self.ropes[made].variant = item.uses;
            return Some((ev.slot, bare(0, false)));
        }
        // sub_140433BD0.
        let mut ok = hook_takes(kind, subtype);
        let (Some(a), Some(c)) = (space.world_point(this.piece, this.local), space.frame(character.1).map(|f| f.centre)) else { return None };
        if (distance(a, c) as f32) > reach(length) {
            return None;
        }
        if ok && subtype > 0 {
            ok = self.rope_at(ev.vehicle, hook, cell).is_none();
        }
        if !ok {
            return None;
        }
        self.hang_on_character(this, you, kind, length, vehicles, space)?;
        Some((ev.slot, Item { is_active: true, ..ev.item }))
    }

    /// A rope from a hook to a character (`sub_14042FBA0`); its place in
    /// the list.
    fn hang_on_character(&mut self, end: End, you: End, kind: u32, length: f32, vehicles: &mut [Vehicle], space: &mut Space) -> Option<usize> {
        let Holder::Character { id } = you.holder else { return None };
        let (hook, _) = end.hook()?;
        let a = space.world_point(end.piece, end.local)?;
        let c = space.frame(you.piece)?.centre;
        let d = distance(a, c) as f32;
        if d > reach(length) {
            return None;
        }
        let subtype = end.subtype().unwrap_or(0);
        let second = which(&end);
        let_go_old(vehicles, &end, second);
        if let Some(l) = logic_mut(vehicles, end.vehicle) {
            if let Some(h) = l.hooks_mut().get_mut(hook as usize) {
                h.detach = false;
                h.owner[usize::from(second)] = false;
            }
            l.set_hook_length(hook, second, length);
        }
        let body = space.add_soft_rope([end.piece, you.piece], [end.local, you.local], [a, c], RES, mass_of(kind), f64::from(length.max(d)))?;
        space.set_soft_rope_damping(body, if kind == hook::subtypes::NET { NET_DAMPING } else { DAMPING });
        self.ropes.push(Rope {
            ends: [end, you],
            kind,
            winch: false,
            pulley: subtype == hook::subtypes::PULLEY,
            hose: subtype == hook::subtypes::HOSE_PULLEY,
            cable: subtype == hook::subtypes::CABLE_PULLEY,
            free: length == 0.0,
            length,
            mass: mass_of(kind) as f32,
            body,
            character: Some(id),
            variant: 0,
        });
        Some(self.ropes.len() - 1)
    }

    /// A rope between two hooks a character joined (`sub_1404306D0`, made
    /// at once); its place in the list.
    pub(super) fn hang_between(&mut self, a: End, b: End, kind: u32, length: f32, vehicles: &mut [Vehicle], space: &mut Space) -> Option<usize> {
        let (pa, pb) = (space.world_point(a.piece, a.local)?, space.world_point(b.piece, b.local)?);
        let d = distance(pa, pb);
        if d as f32 > reach(length) || a.hook().is_none() || b.hook().is_none() {
            return None;
        }
        let either = |s: u32| a.subtype() == Some(s) || b.subtype() == Some(s);
        let length = if length <= d as f32 { d as f32 } else { length };
        for (e, other, owner) in [(a, b, true), (b, a, false)] {
            let second = which(&e);
            let_go_old(vehicles, &e, second);
            let (hook, _) = e.hook().expect("a hook");
            let partner = Partner {
                vehicle: other.vehicle,
                hook: other.hook().map_or(0, |o| o.0),
                subtype: other.subtype().unwrap_or(0),
                second: which(&other),
                local: other.vehicle == e.vehicle,
            };
            if let Some(l) = logic_mut(vehicles, e.vehicle) {
                if let Some(h) = l.hooks_mut().get_mut(hook as usize) {
                    h.detach = false;
                    h.partners[usize::from(second)] = Some(partner);
                    h.owner[usize::from(second)] = owner;
                }
                l.set_hook_length(hook, second, length);
            }
        }
        let body = space.add_soft_rope([a.piece, b.piece], [a.local, b.local], [pa, pb], RES, mass_of(kind), f64::from(length))?;
        space.set_soft_rope_damping(body, if kind == hook::subtypes::NET { NET_DAMPING } else { DAMPING });
        self.ropes.push(Rope {
            ends: [a, b],
            kind,
            winch: either(hook::subtypes::WINCH),
            pulley: either(hook::subtypes::PULLEY),
            hose: either(hook::subtypes::HOSE_PULLEY),
            cable: either(hook::subtypes::CABLE_PULLEY),
            free: false,
            length,
            mass: mass_of(kind) as f32,
            body,
            character: None,
            variant: 0,
        });
        Some(self.ropes.len() - 1)
    }
}
