//! The game's connection layer on top of Steam Networking Messages
//! (`mm_network_object_host` in the original, functions `sub_1400DB***` ..
//! `sub_1400DE***`).
//!
//! Steam only provides "send a message to an account on a channel". The game
//! adds, on top of that:
//!
//! * **channel 15** - one-byte control messages ([`control`]): a client asks to
//!   connect, the host accepts, either side announces a disconnect, the client
//!   sends keepalives;
//! * **channels 0..=7** - data. Every Steam message is one fragment:
//!   `u32 index, u32 total_size, payload` ([`frame`]). A serialized packet is
//!   split into fragments of at most [`frame::MAX_FRAGMENT_PAYLOAD`] bytes and
//!   reassembled per channel. There is no compression or checksum.
//!
//! Nothing here depends on Steam: the platform is reached through the [`Link`]
//! trait, so the whole layer runs against an in-memory link in tests.

pub mod frame;
pub mod host;
pub mod memory;

pub use host::{DisconnectReason, Event, Host, HostConfig};

/// Channel carrying the one-byte control messages.
pub const CONTROL_CHANNEL: u32 = 15;

/// Number of data channels (0..=7).
pub const DATA_CHANNELS: usize = 8;

/// Channel the original uses for ordinary packets (all queued messages of a
/// tick in one packet).
pub const CHANNEL_MAIN: u32 = 0;

/// Channel the original uses for its second queue, where every message goes
/// out as a packet of its own.
pub const CHANNEL_BULK: u32 = 1;

/// Control bytes exchanged on [`CONTROL_CHANNEL`].
pub mod control {
    /// Client -> host: open a connection. The host answers [`ACCEPT`] every
    /// time, also when the connection already exists.
    pub const CONNECT: u8 = 0;
    /// Host -> client: connection established.
    pub const ACCEPT: u8 = 1;
    /// Either direction: the sender is closing the connection.
    pub const DISCONNECT: u8 = 2;
    /// Client -> host: keepalive; only refreshes the host's activity timer.
    pub const KEEPALIVE: u8 = 3;
}

/// One message received from the platform.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Incoming {
    /// Platform account (SteamID64) of the sender.
    pub account: u64,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SendOutcome {
    Sent,
    /// The platform's send buffer is full (`k_EResultLimitExceeded`); retry
    /// later without dropping the connection.
    Busy,
    /// Any other failure; the original drops the connection.
    Failed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SessionState {
    /// Session is usable. `ping_ms` is known once it is fully connected.
    Alive { ping_ms: Option<i32> },
    /// Closed by the peer or failed locally.
    Dead,
}

/// What the connection layer needs from the platform. Mirrors the four
/// `ISteamNetworkingMessages` calls the original makes.
pub trait Link {
    /// Sends one reliable message. `no_nagle` asks for immediate flushing; the
    /// original sets it for the control channel and data channel 0.
    fn send(&mut self, account: u64, channel: u32, no_nagle: bool, data: &[u8]) -> SendOutcome;

    /// Appends every message currently pending on `channel` to `out`.
    fn receive(&mut self, channel: u32, out: &mut Vec<Incoming>);

    /// Closes the platform session with `account`.
    fn close(&mut self, account: u64);

    fn session_state(&mut self, account: u64) -> SessionState;
}
