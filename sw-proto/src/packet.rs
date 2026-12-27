//! Packet framing (`sub_14016E4A0`):
//!
//! ```text
//! u32 count
//! count * { u32 msg_id, body }
//! ```

use crate::buffer::{EncodeError, Reader, Writer};
use crate::message::Message;

/// Why [`decode`] stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    /// All announced messages were decoded.
    Complete,
    /// A message id outside 1..=18. The original returns from the parser here,
    /// dropping the rest of the packet. A buffer that runs out before `count`
    /// messages were read ends up here with id 0.
    UnknownId(u32),
    /// The last message holds a pool whose items cannot be delimited yet; it
    /// absorbed the remainder of the packet.
    UndecodedPool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Decoded {
    pub messages: Vec<Message>,
    pub stop: Stop,
    /// Some field was cut short and kept its default value. The original
    /// carries on regardless; callers here are expected to drop such packets.
    pub truncated: bool,
    /// Bytes left after the last decoded message.
    pub trailing: usize,
}

impl Decoded {
    /// Every announced message was decoded from intact data.
    pub fn is_clean(&self) -> bool {
        self.stop == Stop::Complete && !self.truncated
    }
}

pub fn encode(messages: &[Message]) -> Result<Vec<u8>, EncodeError> {
    let mut w = Writer::new();
    let n = u32::try_from(messages.len()).map_err(|_| EncodeError::TooLarge(messages.len()))?;
    w.u32(n);
    for m in messages {
        w.u32(m.id());
        m.encode_body(&mut w)?;
    }
    Ok(w.into_bytes())
}

pub fn decode(data: &[u8]) -> Decoded {
    decode_as(data, false)
}

/// [`decode`] for a packet of a server up to v1.15.27, whose events had
/// other numbers: they come out under today's
/// ([`crate::event::from_old_number`]).
pub fn decode_old(data: &[u8]) -> Decoded {
    decode_as(data, true)
}

fn decode_as(data: &[u8], old: bool) -> Decoded {
    let mut r = Reader::new(data);
    let count = r.u32().unwrap_or(0);
    // `count` comes from the peer: never size anything by it. Each iteration
    // consumes at least the 4-byte id or stops, so the loop is bounded by the
    // buffer length.
    let mut messages = Vec::new();
    let mut stop = Stop::Complete;
    for _ in 0..count {
        let id = r.u32().unwrap_or(0);
        let Some(msg) = Message::decode_body(id, &mut r, old) else {
            stop = Stop::UnknownId(id);
            break;
        };
        let undecoded = msg.has_undecoded_pool();
        messages.push(msg);
        if undecoded {
            stop = Stop::UndecodedPool;
            break;
        }
    }
    Decoded { messages, stop, truncated: r.truncated(), trailing: r.remaining() }
}
