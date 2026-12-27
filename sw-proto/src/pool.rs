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
            if Event::decode_body(type_id, &mut probe).is_none() || probe.truncated() {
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
