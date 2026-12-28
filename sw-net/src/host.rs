//! Host side of the connection layer (`mm_network_object_host`).
//!
//! Receive path: `sub_1400DE010` -> `sub_1400DD060`. Periodic work:
//! `sub_1400DD7C0`. Times are milliseconds on a monotonic clock supplied by the
//! caller.

use std::collections::VecDeque;

use crate::frame::{self, Reassembler};
use crate::{control, Incoming, Link, SendOutcome, SessionState, CONTROL_CHANNEL, DATA_CHANNELS};

#[derive(Debug, Clone, Copy)]
pub struct HostConfig {
    /// A connection with no traffic for this long is dropped (60 s).
    pub timeout_ms: u64,
    /// How long a kicked connection lingers before its session is closed, so
    /// the disconnect byte can still be delivered (1 s).
    pub linger_ms: u64,
    /// Interval of the platform session check and ping report (1 s).
    pub status_interval_ms: u64,
    /// Outgoing bytes queued for one connection above which it is kicked
    /// (256 MiB).
    pub max_queued_bytes: usize,
}

impl Default for HostConfig {
    fn default() -> Self {
        HostConfig {
            timeout_ms: 60_000,
            linger_ms: 1_000,
            status_interval_ms: 1_000,
            max_queued_bytes: 0x1000_0000,
        }
    }
}

/// Why a connection ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisconnectReason {
    /// The client sent the disconnect control byte.
    ClientLeft,
    /// No traffic from the client for `timeout_ms`.
    Timeout,
    /// The platform refused a send to the client.
    SendFailed,
    /// The platform reports the session closed or broken.
    SessionLost,
    /// The server closed it: kick, refused handshake, shutdown, or a send
    /// queue that grew past the limit.
    Kicked,
}

impl std::fmt::Display for DisconnectReason {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            DisconnectReason::ClientLeft => "client closed the connection",
            DisconnectReason::Timeout => "timed out",
            DisconnectReason::SendFailed => "send failed",
            DisconnectReason::SessionLost => "network session lost",
            DisconnectReason::Kicked => "closed by the server",
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    /// A client opened a connection and was assigned `peer_id`.
    Connected { peer_id: u16, account: u64 },
    /// The connection is gone.
    Disconnected { peer_id: u16, reason: DisconnectReason },
    /// A complete buffer arrived. The channel it came on is not reported, as
    /// in the original.
    Data { peer_id: u16, data: Vec<u8> },
    /// Periodic latency report.
    Ping { peer_id: u16, ping_ms: i32 },
}

#[derive(Debug, Default)]
struct SendChannel {
    queue: VecDeque<Vec<u8>>,
    /// Bytes of the front buffer already sent.
    offset: usize,
    /// Index of the next fragment of the front buffer.
    index: u32,
}

#[derive(Debug)]
struct Conn {
    peer_id: u16,
    account: u64,
    last_seen: u64,
    last_status: u64,
    /// Set when the connection was kicked; holds the time of the kick.
    closing_since: Option<u64>,
    /// Kick once everything queued has been handed to the platform.
    close_after_flush: bool,
    recv: [Reassembler; DATA_CHANNELS],
    send: [SendChannel; DATA_CHANNELS],
    queued_bytes: usize,
}

impl Conn {
    fn new(peer_id: u16, account: u64, now: u64) -> Self {
        Conn {
            peer_id,
            account,
            last_seen: now,
            last_status: now,
            closing_since: None,
            close_after_flush: false,
            recv: Default::default(),
            send: Default::default(),
            queued_bytes: 0,
        }
    }

    /// Hands queued fragments to the platform. `false` means a send failed and
    /// the connection must be dropped.
    fn flush<L: Link>(&mut self, link: &mut L) -> bool {
        for (channel, ch) in self.send.iter_mut().enumerate() {
            while let Some(front) = ch.queue.front() {
                let (msg, sent) = frame::fragment(front, ch.offset, ch.index);
                match link.send(self.account, channel as u32, channel == 0, &msg) {
                    SendOutcome::Sent => {}
                    SendOutcome::Busy => return true,
                    SendOutcome::Failed => return false,
                }
                ch.offset += sent;
                ch.index += 1;
                self.queued_bytes -= sent;
                if ch.offset >= front.len() {
                    ch.queue.pop_front();
                    ch.offset = 0;
                    ch.index = 0;
                }
            }
        }
        true
    }

    /// `sub_1400DCBC0`: tell the client, drop everything queued, start the
    /// linger timer.
    fn begin_close<L: Link>(&mut self, link: &mut L, now: u64) {
        if self.closing_since.is_none() {
            link.send(self.account, CONTROL_CHANNEL, true, &[control::DISCONNECT]);
            self.closing_since = Some(now);
            self.send = Default::default();
            self.queued_bytes = 0;
        }
    }
}

#[derive(Debug)]
pub struct Host {
    cfg: HostConfig,
    conns: Vec<Conn>,
    /// The original keeps a counter and uses its low 16 bits as the peer id,
    /// pre-incrementing it, so the first peer gets id 1.
    last_peer_id: u16,
    events: VecDeque<Event>,
    scratch: Vec<Incoming>,
}

impl Default for Host {
    fn default() -> Self {
        Host::new(HostConfig::default())
    }
}

impl Host {
    pub fn new(cfg: HostConfig) -> Self {
        Host { cfg, conns: Vec::new(), last_peer_id: 0, events: VecDeque::new(), scratch: Vec::new() }
    }

    pub fn connection_count(&self) -> usize {
        self.conns.len()
    }

    /// Account behind a peer id.
    pub fn account(&self, peer_id: u16) -> Option<u64> {
        self.conns.iter().find(|c| c.peer_id == peer_id).map(|c| c.account)
    }

    /// Bytes that wait to be handed to the platform for a peer.
    pub fn queued_bytes(&self, peer_id: u16) -> Option<usize> {
        self.conns.iter().find(|c| c.peer_id == peer_id).map(|c| c.queued_bytes)
    }

    /// Peer id of an account's connection.
    pub fn peer_of(&self, account: u64) -> Option<u16> {
        self.conns.iter().find(|c| c.account == account).map(|c| c.peer_id)
    }

    pub fn next_event(&mut self) -> Option<Event> {
        self.events.pop_front()
    }

    /// Queues a buffer for `peer_id` on a data channel. Returns `false` when
    /// the peer is unknown or closing, the channel is not a data channel, or
    /// the buffer is empty or too large for the receiver.
    pub fn send(&mut self, peer_id: u16, channel: u32, data: Vec<u8>) -> bool {
        if channel as usize >= DATA_CHANNELS || data.is_empty() || data.len() > frame::MAX_BUFFER_SIZE {
            return false;
        }
        match self.conns.iter_mut().find(|c| c.peer_id == peer_id) {
            Some(c) if c.closing_since.is_none() => {
                c.queued_bytes += data.len();
                c.send[channel as usize].queue.push_back(data);
                true
            }
            _ => false,
        }
    }

    /// Disconnects a peer now; anything still queued for it is discarded.
    pub fn kick<L: Link>(&mut self, link: &mut L, peer_id: u16, now: u64) {
        if let Some(c) = self.conns.iter_mut().find(|c| c.peer_id == peer_id) {
            c.begin_close(link, now);
        }
    }

    /// Disconnects a peer once everything queued for it has been sent. (Not in
    /// the original, which leaves it to a refused client to go away.)
    pub fn kick_after_flush(&mut self, peer_id: u16) {
        if let Some(c) = self.conns.iter_mut().find(|c| c.peer_id == peer_id) {
            c.close_after_flush = true;
        }
    }

    /// Disconnects everybody (server shutdown).
    pub fn kick_all<L: Link>(&mut self, link: &mut L, now: u64) {
        for c in &mut self.conns {
            c.begin_close(link, now);
        }
    }

    fn remove<L: Link>(&mut self, link: &mut L, index: usize, reason: DisconnectReason) {
        let c = self.conns.swap_remove(index);
        link.close(c.account);
        self.events.push_back(Event::Disconnected { peer_id: c.peer_id, reason });
    }

    fn on_control<L: Link>(&mut self, link: &mut L, msg: &Incoming, now: u64) {
        let [byte] = msg.data[..] else { return };
        let existing = self.conns.iter().position(|c| c.account == msg.account);
        match (byte, existing) {
            (control::CONNECT, existing) => {
                let i = existing.unwrap_or_else(|| {
                    // Skip 0 and ids still in use once the counter wraps (the
                    // original does not guard against either).
                    loop {
                        self.last_peer_id = self.last_peer_id.wrapping_add(1);
                        let id = self.last_peer_id;
                        if id != 0 && !self.conns.iter().any(|c| c.peer_id == id) {
                            break;
                        }
                    }
                    let peer_id = self.last_peer_id;
                    self.conns.push(Conn::new(peer_id, msg.account, now));
                    self.events.push_back(Event::Connected { peer_id, account: msg.account });
                    self.conns.len() - 1
                });
                self.conns[i].last_seen = now;
                link.send(msg.account, CONTROL_CHANNEL, true, &[control::ACCEPT]);
            }
            (control::DISCONNECT, Some(i)) => self.remove(link, i, DisconnectReason::ClientLeft),
            (control::KEEPALIVE, Some(i)) => self.conns[i].last_seen = now,
            _ => {}
        }
    }

    fn on_data(&mut self, channel: usize, msg: &Incoming, now: u64) {
        let Some(c) = self.conns.iter_mut().find(|c| c.account == msg.account) else { return };
        c.last_seen = now;
        // Deviation: the original still delivers data from a connection it is
        // closing; nothing useful can be done with it, so it is dropped here.
        if c.closing_since.is_some() {
            return;
        }
        if let Some(data) = c.recv[channel].push(&msg.data) {
            self.events.push_back(Event::Data { peer_id: c.peer_id, data });
        }
    }

    /// Receives everything pending, then runs timers and flushes send queues.
    /// Call once per server tick, then drain [`next_event`](Self::next_event).
    pub fn poll<L: Link>(&mut self, link: &mut L, now: u64) {
        // The original reads the control channel first, then data 0..=7.
        let mut batch = std::mem::take(&mut self.scratch);
        link.receive(CONTROL_CHANNEL, &mut batch);
        for msg in batch.drain(..) {
            self.on_control(link, &msg, now);
        }
        for channel in 0..DATA_CHANNELS {
            link.receive(channel as u32, &mut batch);
            for msg in batch.drain(..) {
                self.on_data(channel, &msg, now);
            }
        }
        self.scratch = batch;
        self.update(link, now);
    }

    /// Timers and sending, without receiving.
    pub fn update<L: Link>(&mut self, link: &mut L, now: u64) {
        let cfg = self.cfg;
        let mut i = 0;
        while i < self.conns.len() {
            let c = &mut self.conns[i];
            let mut dead = None;
            if let Some(since) = c.closing_since {
                if now.saturating_sub(since) > cfg.linger_ms {
                    dead = Some(DisconnectReason::Kicked);
                }
            } else if !c.flush(link) {
                dead = Some(DisconnectReason::SendFailed);
            } else if c.queued_bytes > cfg.max_queued_bytes || (c.close_after_flush && c.queued_bytes == 0) {
                c.begin_close(link, now);
            } else {
                if now.saturating_sub(c.last_status) > cfg.status_interval_ms {
                    c.last_status = now;
                    match link.session_state(c.account) {
                        SessionState::Dead => dead = Some(DisconnectReason::SessionLost),
                        SessionState::Alive { ping_ms: Some(ping_ms) } => {
                            self.events.push_back(Event::Ping { peer_id: c.peer_id, ping_ms });
                        }
                        SessionState::Alive { ping_ms: None } => {}
                    }
                }
                if dead.is_none() && now.saturating_sub(c.last_seen) > cfg.timeout_ms {
                    dead = Some(DisconnectReason::Timeout);
                }
            }
            if let Some(reason) = dead {
                self.remove(link, i, reason);
            } else {
                i += 1;
            }
        }
    }
}
