//! In-memory [`Link`] for tests: you put messages in, it records what the
//! host sends and closes.

use crate::frame::Reassembler;
use crate::{Incoming, Link, SendOutcome, SessionState, DATA_CHANNELS};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Sent {
    pub account: u64,
    pub channel: u32,
    pub no_nagle: bool,
    pub data: Vec<u8>,
}

#[derive(Debug, Default)]
pub struct MemoryLink {
    inbox: Vec<(u32, Incoming)>,
    /// Everything the host sent, in order.
    pub sent: Vec<Sent>,
    /// Accounts whose session the host closed, in order.
    pub closed: Vec<u64>,
    /// Accounts reported as [`SessionState::Dead`].
    pub dead: Vec<u64>,
    /// Ping reported for live sessions.
    pub ping_ms: Option<i32>,
    /// When set, only this many more sends succeed; the rest report `Busy`.
    pub send_budget: Option<usize>,
    /// When set, every send reports `Failed`.
    pub fail_sends: bool,
}

impl MemoryLink {
    pub fn new() -> Self {
        Self::default()
    }

    /// Queues a message as if `account` had sent it on `channel`.
    pub fn deliver(&mut self, account: u64, channel: u32, data: &[u8]) {
        self.inbox.push((channel, Incoming { account, data: data.to_vec() }));
    }

    /// Queues a whole buffer from `account`, fragmented like a real client
    /// would send it.
    pub fn deliver_buffer(&mut self, account: u64, channel: u32, buffer: &[u8]) {
        for msg in crate::frame::fragments(buffer) {
            self.deliver(account, channel, &msg);
        }
    }

    pub fn take_sent(&mut self) -> Vec<Sent> {
        std::mem::take(&mut self.sent)
    }

    /// Takes what was sent to `account` and reassembles the data-channel
    /// fragments the way a client does. Returns the control bytes and the
    /// complete buffers, each in order of arrival.
    pub fn take_received_by(&mut self, account: u64) -> (Vec<u8>, Vec<Vec<u8>>) {
        let mut control = Vec::new();
        let mut buffers = Vec::new();
        let mut channels: [Reassembler; DATA_CHANNELS] = Default::default();
        let mut rest = Vec::new();
        for s in self.sent.drain(..) {
            if s.account != account {
                rest.push(s);
            } else if s.channel == crate::CONTROL_CHANNEL {
                control.extend_from_slice(&s.data);
            } else if let Some(buf) = channels[s.channel as usize].push(&s.data) {
                buffers.push(buf);
            }
        }
        self.sent = rest;
        (control, buffers)
    }
}

impl Link for MemoryLink {
    fn send(&mut self, account: u64, channel: u32, no_nagle: bool, data: &[u8]) -> SendOutcome {
        if self.fail_sends {
            return SendOutcome::Failed;
        }
        if let Some(budget) = &mut self.send_budget {
            if *budget == 0 {
                return SendOutcome::Busy;
            }
            *budget -= 1;
        }
        self.sent.push(Sent { account, channel, no_nagle, data: data.to_vec() });
        SendOutcome::Sent
    }

    fn receive(&mut self, channel: u32, out: &mut Vec<Incoming>) {
        let mut i = 0;
        while i < self.inbox.len() {
            if self.inbox[i].0 == channel {
                out.push(self.inbox.remove(i).1);
            } else {
                i += 1;
            }
        }
    }

    fn close(&mut self, account: u64) {
        self.closed.push(account);
    }

    fn session_state(&mut self, account: u64) -> SessionState {
        if self.dead.contains(&account) {
            SessionState::Dead
        } else {
            SessionState::Alive { ping_ms: self.ping_ms }
        }
    }
}

/// A [`Link`] that paces what it is given the way a Steam connection does
/// under load, for tests of how long things wait: one reliable stream that
/// delivers in the order things were handed over, at most `buffer` bytes
/// waiting in it (a message that would go past that is refused with
/// `k_EResultLimitExceeded`, [`SendOutcome::Busy`], and the caller tries
/// again later), and `per_step` bytes leaving it at each [`step`](Self::step).
/// What has left in full lands in `inner.sent`;
/// [`take_received_by`](Self::take_received_by) reassembles it as a client
/// does, keeping a buffer whose fragments are still on their way.
///
/// [`steam`](Self::steam) uses Steam's defaults (512 KiB of send buffer,
/// 256 KiB/s); the original cuts its fragments at 0x7FC00 bytes so that one,
/// with its 8 bytes of header, fits in that buffer.
#[derive(Debug, Default)]
pub struct PacedLink {
    pub inner: MemoryLink,
    pub buffer: usize,
    pub per_step: usize,
    waiting: std::collections::VecDeque<Sent>,
    waiting_bytes: usize,
    /// Bytes of the front message that have left already.
    gone: usize,
    /// The receiving side's reassembly, by account.
    reassembly: std::collections::HashMap<u64, [Reassembler; DATA_CHANNELS]>,
}

impl PacedLink {
    /// Steam's defaults at a step of one of the original's ticks (62.5 a
    /// second): 524 288 bytes of buffer, 262 144 bytes a second.
    pub fn steam() -> Self {
        PacedLink { buffer: 512 * 1024, per_step: 256 * 1024 * 16 / 1000, ..Default::default() }
    }

    /// Bytes handed over that have not left yet.
    pub fn waiting_bytes(&self) -> usize {
        self.waiting_bytes
    }

    /// The buffers that have arrived in full for `account` since the last
    /// call, in order of arrival (control bytes are dropped).
    pub fn take_received_by(&mut self, account: u64) -> Vec<Vec<u8>> {
        let channels = self.reassembly.entry(account).or_default();
        let mut buffers = Vec::new();
        let mut rest = Vec::new();
        for s in self.inner.sent.drain(..) {
            if s.account != account {
                rest.push(s);
            } else if s.channel != crate::CONTROL_CHANNEL {
                if let Some(buf) = channels[s.channel as usize].push(&s.data) {
                    buffers.push(buf);
                }
            }
        }
        self.inner.sent = rest;
        buffers
    }

    /// Lets `per_step` bytes leave.
    pub fn step(&mut self) {
        let mut budget = self.per_step;
        while let Some(front) = self.waiting.front() {
            let left = front.data.len() - self.gone;
            if left > budget {
                self.gone += budget;
                self.waiting_bytes -= budget;
                return;
            }
            budget -= left;
            self.waiting_bytes -= left;
            self.gone = 0;
            let done = self.waiting.pop_front().expect("a front");
            self.inner.sent.push(done);
        }
    }
}

impl Link for PacedLink {
    fn send(&mut self, account: u64, channel: u32, no_nagle: bool, data: &[u8]) -> SendOutcome {
        if self.waiting_bytes + data.len() > self.buffer {
            return SendOutcome::Busy;
        }
        self.waiting_bytes += data.len();
        self.waiting.push_back(Sent { account, channel, no_nagle, data: data.to_vec() });
        SendOutcome::Sent
    }

    fn receive(&mut self, channel: u32, out: &mut Vec<Incoming>) {
        self.inner.receive(channel, out);
    }

    fn close(&mut self, account: u64) {
        self.inner.close(account);
    }

    fn session_state(&mut self, account: u64) -> SessionState {
        self.inner.session_state(account)
    }
}
