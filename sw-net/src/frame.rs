//! Fragment framing for the data channels.
//!
//! ```text
//! u32 index        fragment number within the buffer, starting at 0
//! u32 total_size   size of the whole buffer, repeated in every fragment
//! ...              payload, at most MAX_FRAGMENT_PAYLOAD bytes
//! ```
//!
//! Sender: `sub_1400DBAA0`. Receiver: `sub_1400DB610`.

/// Largest payload per fragment (`0x7FC00` in `sub_1400DBAA0`).
pub const MAX_FRAGMENT_PAYLOAD: usize = 523_264;

/// Largest buffer a receiver accepts (`total - 1 <= 0x1FFFFFF`).
pub const MAX_BUFFER_SIZE: usize = 0x200_0000;

pub const HEADER_SIZE: usize = 8;

/// Builds fragment number `index` of `buffer`, whose payload starts at
/// `offset`. Returns the wire message and the payload length it carries.
pub fn fragment(buffer: &[u8], offset: usize, index: u32) -> (Vec<u8>, usize) {
    let chunk = (buffer.len() - offset).min(MAX_FRAGMENT_PAYLOAD);
    let mut msg = Vec::with_capacity(HEADER_SIZE + chunk);
    msg.extend_from_slice(&index.to_le_bytes());
    msg.extend_from_slice(&(buffer.len() as u32).to_le_bytes());
    msg.extend_from_slice(&buffer[offset..offset + chunk]);
    (msg, chunk)
}

/// Splits a whole buffer into its fragments (convenience for tests and tools;
/// the host sends incrementally so it can stop on back-pressure).
pub fn fragments(buffer: &[u8]) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut offset = 0;
    loop {
        let (msg, n) = fragment(buffer, offset, out.len() as u32);
        out.push(msg);
        offset += n;
        if offset >= buffer.len() {
            return out;
        }
    }
}

/// Per-channel reassembly state.
///
/// Follows `sub_1400DB610`: any inconsistency (wrong index, changed total,
/// overflow, bad size) discards the partial buffer; a fragment with index 0
/// always starts over.
///
/// Deviation: the original allocates `total_size` bytes as soon as the first
/// fragment arrives. Here the buffer grows with the data actually received, so
/// a peer cannot make the server reserve 32 MiB per channel with one header.
#[derive(Debug, Default)]
pub struct Reassembler {
    buf: Vec<u8>,
    total: usize,
    expected: u32,
}

impl Reassembler {
    fn reset(&mut self) {
        self.buf = Vec::new();
        self.total = 0;
        self.expected = 0;
    }

    /// Bytes buffered for an incomplete message.
    pub fn buffered(&self) -> usize {
        self.buf.len()
    }

    /// Feeds one received message; returns a buffer once it is complete.
    pub fn push(&mut self, msg: &[u8]) -> Option<Vec<u8>> {
        if msg.len() < HEADER_SIZE {
            self.reset();
            return None;
        }
        let index = u32::from_le_bytes(msg[0..4].try_into().unwrap());
        let total = u32::from_le_bytes(msg[4..8].try_into().unwrap()) as usize;
        let payload = &msg[HEADER_SIZE..];

        if index != self.expected {
            self.reset();
            if index != 0 {
                return None;
            }
        }
        if self.buf.is_empty() {
            if total == 0 || total > MAX_BUFFER_SIZE {
                self.reset();
                return None;
            }
            self.total = total;
        } else if total != self.total {
            self.reset();
            return None;
        }
        if self.buf.len() + payload.len() > self.total {
            self.reset();
            return None;
        }
        self.buf.extend_from_slice(payload);
        self.expected += 1;
        if self.buf.len() >= self.total {
            let done = std::mem::take(&mut self.buf);
            self.reset();
            return Some(done);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pattern(len: usize) -> Vec<u8> {
        (0..len).map(|i| (i * 31 + i / 251) as u8).collect()
    }

    #[test]
    fn small_buffer_is_one_fragment() {
        let frags = fragments(b"hello");
        assert_eq!(frags.len(), 1);
        assert_eq!(frags[0], [0, 0, 0, 0, 5, 0, 0, 0, b'h', b'e', b'l', b'l', b'o']);
        assert_eq!(Reassembler::default().push(&frags[0]).unwrap(), b"hello");
    }

    #[test]
    fn large_buffer_round_trips() {
        let data = pattern(MAX_FRAGMENT_PAYLOAD * 2 + 1234);
        let frags = fragments(&data);
        assert_eq!(frags.len(), 3);
        assert_eq!(frags[0].len(), HEADER_SIZE + MAX_FRAGMENT_PAYLOAD);
        assert_eq!(frags[2].len(), HEADER_SIZE + 1234);
        assert_eq!(&frags[2][0..4], [2, 0, 0, 0]);
        let mut r = Reassembler::default();
        assert_eq!(r.push(&frags[0]), None);
        assert_eq!(r.push(&frags[1]), None);
        assert_eq!(r.push(&frags[2]).unwrap(), data);
        assert_eq!(r.buffered(), 0);
    }

    #[test]
    fn exact_multiple_of_fragment_size() {
        let data = pattern(MAX_FRAGMENT_PAYLOAD * 2);
        let frags = fragments(&data);
        assert_eq!(frags.len(), 2);
        let mut r = Reassembler::default();
        assert_eq!(r.push(&frags[0]), None);
        assert_eq!(r.push(&frags[1]).unwrap(), data);
    }

    #[test]
    fn consecutive_buffers_restart_the_index() {
        let mut r = Reassembler::default();
        for text in [&b"one"[..], b"second", b"3"] {
            assert_eq!(r.push(&fragments(text)[0]).unwrap(), text);
        }
    }

    #[test]
    fn out_of_order_fragment_discards_and_index_zero_restarts() {
        let data = pattern(MAX_FRAGMENT_PAYLOAD + 10);
        let frags = fragments(&data);
        let mut r = Reassembler::default();
        // Second fragment first: dropped.
        assert_eq!(r.push(&frags[1]), None);
        assert_eq!(r.buffered(), 0);
        // Start, then a skipped index: partial data is discarded.
        assert_eq!(r.push(&frags[0]), None);
        let mut skipped = frags[1].clone();
        skipped[0] = 2;
        assert_eq!(r.push(&skipped), None);
        assert_eq!(r.buffered(), 0);
        // A fresh index 0 works again, also in the middle of another buffer.
        assert_eq!(r.push(&frags[0]), None);
        assert_eq!(r.push(&fragments(b"new")[0]).unwrap(), b"new");
    }

    #[test]
    fn inconsistent_sizes_are_rejected() {
        let mut r = Reassembler::default();
        // total = 0
        assert_eq!(r.push(&[0, 0, 0, 0, 0, 0, 0, 0]), None);
        // total above the limit
        let mut big = vec![0, 0, 0, 0];
        big.extend(((MAX_BUFFER_SIZE + 1) as u32).to_le_bytes());
        big.push(1);
        assert_eq!(r.push(&big), None);
        // payload longer than the announced total
        assert_eq!(r.push(&[0, 0, 0, 0, 2, 0, 0, 0, 1, 2, 3]), None);
        // total changes between fragments
        assert_eq!(r.push(&[0, 0, 0, 0, 4, 0, 0, 0, 1, 2]), None);
        assert_eq!(r.push(&[1, 0, 0, 0, 5, 0, 0, 0, 3, 4]), None);
        assert_eq!(r.buffered(), 0);
        // shorter than a header
        assert_eq!(r.push(&[0, 0, 0]), None);
    }

    #[test]
    fn announced_size_is_not_allocated_up_front() {
        let mut r = Reassembler::default();
        let mut msg = vec![0, 0, 0, 0];
        msg.extend((MAX_BUFFER_SIZE as u32).to_le_bytes());
        msg.push(7);
        assert_eq!(r.push(&msg), None);
        assert_eq!(r.buffered(), 1);
        assert!(r.buf.capacity() < 1024);
    }
}
