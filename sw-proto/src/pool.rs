//! The event pool carried by `s2c_update` (id 8).
//!
//! It uses the same framing as a packet (`sub_14015A1A0`):
//!
//! ```text
//! u32 count
//! count * { u32 type, body }
//! ```
//!
//! Bodies carry no length, so a pool can only be split into items by code that
//! knows every item type in it. A received pool made only of ported event
//! types ([`crate::Event`]) is split; any other is kept as
//! [`Pool::Undecoded`] together with everything that followed it in the
//! packet. (The request pool of `c2s_request` has its own type,
//! [`crate::Requests`].)

use crate::buffer::{EncodeError, Reader, Writer};
use crate::event::Event;

/// One pool element with an already serialized body.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PoolItem {
    pub type_id: u32,
    pub body: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Pool {
    /// Items with known boundaries.
    Items(Vec<PoolItem>),
    /// A received pool of `count` items containing a type that is not ported.
    /// `tail` is the rest of the packet, starting at the first item's type.
    Undecoded { count: u32, tail: Vec<u8> },
}

/// Reads past one item's body; whether it could.
fn passed(type_id: u32, r: &mut Reader) -> bool {
    (Event::decode_body(type_id, r).is_some() || pass_plain(type_id, r)) && !r.truncated()
}

/// Reads past the body of an event that is no [`Event`] but whose layout is
/// known: those the functions of addons tell (1.15.33; the writers are in
/// `sw-script/src/addon.rs` and `sw-server/src/addon.rs`).
fn pass_plain(type_id: u32, r: &mut Reader) -> bool {
    match type_id {
        // The setters of a vehicle's button, keypad, tank, battery, gun:
        // u16, u32 vehicle, u32 body, the voxel, then their own.
        26 => r.skip(22 + 14),
        27 | 28 => r.skip(22 + 8),
        30 | 31 => r.skip(22 + 4),
        // `set_inventory_item`, a character's data, a fire's.
        38 => r.skip(8 + 22 + 1),
        42 => r.skip(4 + 4 + 2),
        82 => r.skip(4 + 1),
        // `play_equipment_sfx`, `set_daylight_hours`.
        41 => {
            r.skip(8);
            r.string();
            r.skip(1 + 8);
        }
        140 => r.skip(4),
        // `set_map_object`, `set_map_line`.
        58 => {
            r.skip(8 + 48 + 8);
            (r.string(), r.string());
            r.skip(12);
        }
        60 => r.skip(48 + 12),
        59 | 61 | 76 | 143 => r.skip(4),
        // `set_map_label`: a list.
        75 => {
            for _ in 0..r.u16().unwrap_or(0) {
                r.skip(24);
                r.string();
                r.skip(12);
            }
        }
        // `teleport_player`.
        85 => r.skip(27),
        // `set_popup`.
        142 => {
            r.string();
            r.skip(2);
            r.string();
            r.skip(28);
        }
        // `teleport_dynamic_object`, a revive, a woken volcano.
        86 => r.skip(4 + 24 + 1),
        101 => r.skip(4 + 4 + 1),
        115 => r.skip(8),
        // `set_daylight_hours`, `update_peer_data`, a vehicle's flag, its team,
        // `clear_radiation`, `remove_map_addon_zone`, `set_audio_mood`.
        139 | 141 | 161 => r.skip(4),
        150 => r.skip(9),
        151 => r.skip(8),
        159 => {}
        174 => r.skip(4),
        _ => return false,
    }
    true
}

impl Default for Pool {
    fn default() -> Self {
        Pool::Items(Vec::new())
    }
}

impl Pool {
    /// Builds a pool from events.
    pub fn from_events(events: &[Event]) -> Result<Pool, EncodeError> {
        Ok(Pool::Items(events.iter().map(Event::to_item).collect::<Result<_, _>>()?))
    }

    /// The pool's items as events, when every item is of a ported type.
    pub fn events(&self) -> Option<Vec<Event>> {
        let Pool::Items(items) = self else { return None };
        items.iter().map(|it| Event::decode_body(it.type_id, &mut Reader::new(&it.body))).collect()
    }

    pub fn is_undecoded(&self) -> bool {
        matches!(self, Pool::Undecoded { .. })
    }

    /// The type of the item a received pool could not be read past.
    pub fn unread_type(&self) -> Option<u32> {
        self.unread_types().pop()
    }

    /// That one and those before it: when the last is no type at all, the
    /// one before was not read to its end.
    pub fn unread_types(&self) -> Vec<u32> {
        let Pool::Undecoded { count, tail } = self else { return Vec::new() };
        let mut r = Reader::new(tail);
        let mut types = Vec::new();
        for _ in 0..*count {
            let Some(type_id) = r.u32() else { break };
            types.push(type_id);
            if !passed(type_id, &mut r) {
                return types;
            }
        }
        Vec::new()
    }

    pub fn len(&self) -> usize {
        match self {
            Pool::Items(items) => items.len(),
            Pool::Undecoded { count, .. } => *count as usize,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// `old`: the items go by the numbers they had up to v1.15.27, and are
    /// given today's ([`crate::event::from_old_number`]).
    pub(crate) fn decode(r: &mut Reader, old: bool) -> Pool {
        let count = match r.u32() {
            None | Some(0) => return Pool::default(),
            Some(n) => n,
        };
        // Try to split the pool; on any unknown type fall back to keeping the
        // remainder of the packet opaque.
        let mut probe = r.clone();
        let mut items = Vec::new();
        for _ in 0..count {
            let Some(mut type_id) = probe.u32() else { break };
            if old {
                type_id = crate::event::from_old_number(type_id);
            }
            let body_start = probe.position();
            if !passed(type_id, &mut probe) {
                break;
            }
            items.push(PoolItem { type_id, body: probe.slice(body_start, probe.position()).to_vec() });
        }
        if items.len() == count as usize {
            *r = probe;
            Pool::Items(items)
        } else {
            Pool::Undecoded { count, tail: r.take_rest().to_vec() }
        }
    }

    pub(crate) fn encode(&self, w: &mut Writer) -> Result<(), EncodeError> {
        match self {
            Pool::Items(items) => {
                let n = u32::try_from(items.len()).map_err(|_| EncodeError::TooLarge(items.len()))?;
                w.u32(n);
                for it in items {
                    w.u32(it.type_id);
                    w.raw(&it.body);
                }
            }
            Pool::Undecoded { count, tail } => {
                w.u32(*count);
                w.raw(tail);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A map label and a popup between two known events: the pool is split
    /// all the same; one of an unknown type is named.
    #[test]
    fn what_addons_tell_does_not_hide_the_rest_of_a_pool() {
        let label = [&1u16.to_le_bytes()[..], &[0; 24], &2u16.to_le_bytes(), b"ab", &[7; 12]].concat();
        let popup = [&0u16.to_le_bytes()[..], &[1, 1], &1u16.to_le_bytes(), b"x", &[0; 28]].concat();
        let removed = PoolItem { type_id: 44, body: 5u32.to_le_bytes().to_vec() };
        let items = vec![removed.clone(), PoolItem { type_id: 75, body: label }, PoolItem { type_id: 142, body: popup }, PoolItem { type_id: 59, body: vec![1; 4] }, removed];
        let mut w = Writer::default();
        Pool::Items(items.clone()).encode(&mut w).unwrap();
        let bytes = w.into_bytes();
        assert_eq!(Pool::decode(&mut Reader::new(&bytes), false), Pool::Items(items));
        let mut unknown = 1u32.to_le_bytes().to_vec();
        unknown.extend([188, 0, 0, 0, 1]);
        assert_eq!(Pool::decode(&mut Reader::new(&unknown), false).unread_type(), Some(188));
    }
}
