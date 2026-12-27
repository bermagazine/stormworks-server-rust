//! Top-level network messages ("envelopes"), ids 1..=18.
//!
//! Layouts are taken from the server binary: the factory `sub_14016E4A0` and
//! each class's `serialize` (vtable slot 0). Field docs give the member offset
//! in the original object so the port can be checked against the decompile.
//!
//! Fields whose meaning has not been established yet carry an offset-based
//! name (`dword_10`, `blob_28`, ...) instead of a guessed one.

use crate::buffer::{EncodeError, Reader, Writer};
use crate::motion::TransformStream;
use crate::pool::Pool;
use crate::request::Requests;

/// Byte string as sent on the wire. Not guaranteed to be UTF-8.
pub type WireString = Vec<u8>;

/// 24 raw bytes copied as one block. By analogy with [`Transform::pos`] this is
/// most likely three `f64`s, which is not confirmed, hence kept opaque.
pub type Raw24 = [u8; 24];

/// Position + rotation as serialized by `sub_14014CA10`: the 4x4 `f64` matrix
/// is not sent, only its translation (3 x `f64`) and a quaternion (4 x `f32`,
/// order x, y, z, w; identity is `(0, 0, 0, 1)`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transform {
    pub pos: [f64; 3],
    pub rot: [f32; 4],
}

impl Default for Transform {
    fn default() -> Self {
        Transform { pos: [0.0; 3], rot: [0.0, 0.0, 0.0, 1.0] }
    }
}

impl Transform {
    pub(crate) fn decode(r: &mut Reader) -> Self {
        let mut t = Transform::default();
        if let Some(b) = r.bytes::<24>() {
            for (i, c) in b.chunks_exact(8).enumerate() {
                t.pos[i] = f64::from_le_bytes(c.try_into().unwrap());
            }
        }
        if let Some(b) = r.bytes::<16>() {
            for (i, c) in b.chunks_exact(4).enumerate() {
                t.rot[i] = f32::from_le_bytes(c.try_into().unwrap());
            }
        }
        t
    }

    pub(crate) fn encode(&self, w: &mut Writer) {
        for v in self.pos {
            w.raw(&v.to_le_bytes());
        }
        for v in self.rot {
            w.raw(&v.to_le_bytes());
        }
    }
}

/// Reason codes of [`FailHandshake`], as emitted by the handshake handler
/// `sub_140694E20`. Meanings are inferred from the checks that produce them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum FailReason {
    /// Server has a password and the client sent none.
    PasswordRequired = 0,
    WrongPassword = 1,
    VersionMismatch = 2,
    ServerFull = 3,
    /// Emitted when a global flag is clear and the peer id is above 1; the
    /// flag's meaning is not established.
    Unknown4 = 4,
    /// A whitelist exists and the peer is not on it.
    NotWhitelisted = 5,
    Banned = 6,
    /// Client lacks a DLC the server has enabled.
    MissingDlc = 7,
    /// The same account is already connected.
    AlreadyConnected = 8,
    /// The auth ticket was rejected.
    AuthFailed = 9,
}

impl FailReason {
    pub fn from_code(code: u32) -> Option<FailReason> {
        use FailReason::*;
        Some(match code {
            0 => PasswordRequired,
            1 => WrongPassword,
            2 => VersionMismatch,
            3 => ServerFull,
            4 => Unknown4,
            5 => NotWhitelisted,
            6 => Banned,
            7 => MissingDlc,
            8 => AlreadyConnected,
            9 => AuthFailed,
            _ => return None,
        })
    }
}

/// id 1, client -> server. Object size 0x58.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ClientHandshake {
    /// +16. Becomes the peer's display name.
    pub name: WireString,
    /// +32. Compared against the server's version string.
    pub version: WireString,
    /// +48. Compared against the configured server password.
    pub password: WireString,
    /// +64. Auth ticket as uppercase hex; the server decodes it and hands it
    /// to the platform's auth-session check.
    pub auth_ticket_hex: WireString,
    /// +80. Bit 0/1/2: owned DLCs, checked against the server's DLC switches.
    pub dlc_flags: u32,
}

/// id 3, client -> server. Object size 0xD0.
///
/// A real client sends one of these every frame once the handshake is
/// accepted, with an empty pool when it has nothing to ask (14 bytes on the
/// wire).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ClientRequest {
    /// +16. Peer id of the sender, as assigned in the server's handshake
    /// reply (confirmed against real clients: peer 1 sends 1, peer 2 sends 2).
    pub peer_id: u16,
    /// +24. Pool of `c_client_to_server_request_*` objects (`sub_1401665F0`).
    pub requests: Requests,
}

/// id 6, server -> client. Object size 0x28.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct FailHandshake {
    /// +16. See [`FailReason`].
    pub reason: u32,
    /// +24. Server version string.
    pub version: WireString,
}

/// id 7, server -> client. Object size 0x40.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ServerHandshake {
    /// +16. The world's seed: a recorded reply of the original carries the
    /// `seed` of that server's config.
    pub seed: u32,
    /// +20. Peer id assigned to the client (a `u16` widened to `u32`).
    pub peer_id: u32,
    /// +24. Meaning not established; 0 in the recording.
    pub dword_18: u32,
    /// +28. Server's player limit.
    pub max_players: u32,
    /// +32. DLCs enabled on the server, same bits as the client's flags.
    pub dlc_flags: u32,
    /// +40. The game settings in the binary form of the save file (79 bytes
    /// with the default base island): flags, starting currency, day and
    /// night length, the base island's tile name. Not split into fields yet.
    pub settings: Vec<u8>,
    /// +56. Set when the server has mod files for the client to download.
    pub has_mods: bool,
    /// +57. Constructor default is `true`; meaning not established.
    pub flag_39: bool,
}

impl Default for ServerHandshake {
    fn default() -> Self {
        ServerHandshake {
            seed: 0,
            peer_id: 0,
            dword_18: 0,
            max_players: 0,
            dlc_flags: 0,
            settings: Vec::new(),
            has_mods: false,
            flag_39: true,
        }
    }
}

/// id 8, server -> client. Object size 0x30.
///
/// The original creates one for every loaded peer on every network tick
/// (`sub_1406AC6E0`), whether or not any event was produced, and appends the
/// tick's events to it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Update {
    /// +16. The server's network tick counter.
    pub tick: u32,
    /// +20. Milliseconds since the previous network tick, capped at 100. (The
    /// update created while handling `c2s_set_loaded` carries 0.)
    pub delta_ms: u32,
    /// +24. Pool of `c_server_to_client_event_*` objects (`sub_14015A1A0`).
    pub events: Pool,
}

/// id 10 entry (32-byte element, `sub_140169110`).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PlayerEntry {
    /// +0
    pub peer_id: u16,
    /// +8
    pub name: WireString,
    /// +24, +25, +26, copied from the peer object's bytes +161, +162, +163.
    /// The server sets +162 for accounts in the config's `admins` list and
    /// +163 for accounts in `admins` or `authorized`, so `flags[1]` is "is
    /// admin" and `flags[2]` is "is authorized". `flags[0]` (+161) is set at
    /// handshake time only for the local/host peer.
    pub flags: [bool; 3],
}

/// id 12, server -> client. Object size 0x50. The answer to the client's
/// `get_vehicle_data` request: what a vehicle is made of.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SetVehicleData {
    /// +16. The vehicle asked about.
    pub vehicle_id: u32,
    /// +72. The client is to set the vehicle up as one spawned for the
    /// first time. The original has always done that itself by the time it
    /// answers and sends false.
    pub is_first_spawn: bool,
    /// +73. Made by a player (true for a workbench spawn), as against one
    /// placed by the world or a mission (false in the recording).
    pub player_created: bool,
    /// +24. The vehicle's definition, packed (see [`crate::pack`]): the XML
    /// text of a `<vehicle>` document, as a vehicle file has it.
    pub definition: Vec<u8>,
    /// +40. The files of the component mods the vehicle uses, packed; empty
    /// when it uses none.
    pub bins: Vec<u8>,
    /// +56. The state of the vehicle's components, not packed (446 zero
    /// bytes for the recorded ones), which `set_initial_vehicle_state` and
    /// `delta_update_vehicle_state` then describe changes to. Its layout
    /// follows from the definition; an empty block leaves the client with
    /// the state it makes of the definition itself.
    pub state: Vec<u8>,
}

/// id 13, server -> client. Object size 0x48. The answer to the client's
/// `use_workbench` request, on which it opens the vehicle editor
/// (`sub_1405F76E0`).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct UseWorkbench {
    /// +16. The peer the answer is for. The client looks it up among the
    /// peers it knows and does nothing unless it has a character.
    pub peer_id: u16,
    /// +24. A position, three `f64`: the client takes the tile it is on
    /// (x and z to the nearest 1000) and looks for the workbench there. The
    /// original sends the workbench's own.
    pub position: Raw24,
    /// +48. Which workbench of that tile: the id the request named.
    pub zone_id: u32,
    /// +56. The vehicle that stood in the workbench, packed (see
    /// [`crate::pack`]), for the editor to start with; empty for none.
    pub vehicle: Vec<u8>,
}

/// One element of [`RequestSpawnVehicle::entries_e8`] (`sub_14070FFE0`).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct NamedValue {
    pub name: WireString,
    pub value: u32,
}

/// id 14, client -> server. Object size 0x118; fields in wire order.
#[derive(Debug, Clone, PartialEq)]
pub struct RequestSpawnVehicle {
    /// +16. Spawn transform.
    pub transform: Transform,
    /// +144
    pub blob_90: Vec<u8>,
    /// +160
    pub blob_a0: Vec<u8>,
    /// +176
    pub str_b0: WireString,
    /// +208
    pub raw_d0: Raw24,
    /// +232
    pub entries_e8: Vec<NamedValue>,
    /// +256
    pub word_100: u16,
    /// +192. Constructor default is `"Error"`.
    pub str_c0: WireString,
    /// +260, +264, +268, +272
    pub dwords_104: [u32; 4],
}

impl Default for RequestSpawnVehicle {
    fn default() -> Self {
        RequestSpawnVehicle {
            transform: Transform::default(),
            blob_90: Vec::new(),
            blob_a0: Vec::new(),
            str_b0: Vec::new(),
            raw_d0: [0; 24],
            entries_e8: Vec::new(),
            word_100: 0,
            str_c0: b"Error".to_vec(),
            dwords_104: [0; 4],
        }
    }
}

/// id 16, server -> client. Object size 0x40.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ModFileDownload {
    /// +16. File name.
    pub name: WireString,
    /// +32
    pub str_20: WireString,
    /// +48. File contents.
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Message {
    /// id 1
    Handshake(ClientHandshake),
    /// id 2, no body
    SetLoaded,
    /// id 3
    Request(ClientRequest),
    /// id 4, no body
    SetControllingPeer,
    /// id 5, no body
    Disconnect,
    /// id 6
    FailHandshake(FailHandshake),
    /// id 7
    ServerHandshake(ServerHandshake),
    /// id 8
    Update(Update),
    /// id 9. Sent once, in reply to `c2s_set_loaded`: `tick` is the server's
    /// network tick counter minus one; the meaning of `dword_14` (+20) is not
    /// established.
    SetNetworkTick { tick: u32, dword_14: u32 },
    /// id 10
    ConnectedPlayers(Vec<PlayerEntry>),
    /// id 11
    PlayerDisconnected { peer_id: u16, reason: u32 },
    /// id 12
    SetVehicleData(SetVehicleData),
    /// id 13
    UseWorkbench(UseWorkbench),
    /// id 14
    RequestSpawnVehicle(RequestSpawnVehicle),
    /// id 15
    RequestModFileDownload { index: u32, flag_14: bool },
    /// id 16
    ModFileDownload(ModFileDownload),
    /// id 17, no body
    DownloadsComplete,
    /// id 18, since v1.15.28.
    TransformStream(TransformStream),
}

impl Message {
    /// Wire id (`*(u32*)(msg + 8)` in the original).
    pub fn id(&self) -> u32 {
        match self {
            Message::Handshake(_) => 1,
            Message::SetLoaded => 2,
            Message::Request(_) => 3,
            Message::SetControllingPeer => 4,
            Message::Disconnect => 5,
            Message::FailHandshake(_) => 6,
            Message::ServerHandshake(_) => 7,
            Message::Update(_) => 8,
            Message::SetNetworkTick { .. } => 9,
            Message::ConnectedPlayers(_) => 10,
            Message::PlayerDisconnected { .. } => 11,
            Message::SetVehicleData(_) => 12,
            Message::UseWorkbench(_) => 13,
            Message::RequestSpawnVehicle(_) => 14,
            Message::RequestModFileDownload { .. } => 15,
            Message::ModFileDownload(_) => 16,
            Message::DownloadsComplete => 17,
            Message::TransformStream(_) => 18,
        }
    }

    /// True when the message holds a pool that could not be split into items,
    /// which means the rest of its packet was swallowed into that pool.
    pub fn has_undecoded_pool(&self) -> bool {
        match self {
            Message::Request(m) => m.requests.rest.is_some(),
            Message::Update(m) => m.events.is_undecoded(),
            _ => false,
        }
    }

    pub(crate) fn encode_body(&self, w: &mut Writer) -> Result<(), EncodeError> {
        match self {
            Message::Handshake(m) => {
                w.string(&m.name)?;
                w.string(&m.version)?;
                w.string(&m.password)?;
                w.string(&m.auth_ticket_hex)?;
                w.u32(m.dlc_flags);
            }
            Message::SetLoaded
            | Message::SetControllingPeer
            | Message::Disconnect
            | Message::DownloadsComplete => {}
            Message::Request(m) => {
                w.u16(m.peer_id);
                m.requests.encode(w)?;
            }
            Message::FailHandshake(m) => {
                w.u32(m.reason);
                w.string(&m.version)?;
            }
            Message::ServerHandshake(m) => {
                w.u32(m.seed);
                w.u32(m.peer_id);
                w.u32(m.dword_18);
                w.u32(m.max_players);
                w.u32(m.dlc_flags);
                w.blob(&m.settings)?;
                w.bool(m.has_mods);
                w.bool(m.flag_39);
            }
            Message::Update(m) => {
                w.u32(m.tick);
                w.u32(m.delta_ms);
                m.events.encode(w)?;
            }
            Message::SetNetworkTick { tick, dword_14 } => {
                w.u32(*tick);
                w.u32(*dword_14);
            }
            Message::ConnectedPlayers(players) => {
                w.list_len(players.len())?;
                for p in players {
                    w.u16(p.peer_id);
                    w.string(&p.name)?;
                    for f in p.flags {
                        w.bool(f);
                    }
                }
            }
            Message::PlayerDisconnected { peer_id, reason } => {
                w.u16(*peer_id);
                w.u32(*reason);
            }
            Message::SetVehicleData(m) => {
                w.u32(m.vehicle_id);
                w.bool(m.is_first_spawn);
                w.bool(m.player_created);
                w.blob(&m.definition)?;
                w.blob(&m.bins)?;
                w.blob(&m.state)?;
            }
            Message::UseWorkbench(m) => {
                w.u16(m.peer_id);
                w.raw(&m.position);
                w.u32(m.zone_id);
                w.blob(&m.vehicle)?;
            }
            Message::RequestSpawnVehicle(m) => {
                m.transform.encode(w);
                w.blob(&m.blob_90)?;
                w.blob(&m.blob_a0)?;
                w.string(&m.str_b0)?;
                w.raw(&m.raw_d0);
                w.list_len(m.entries_e8.len())?;
                for e in &m.entries_e8 {
                    w.string(&e.name)?;
                    w.u32(e.value);
                }
                w.u16(m.word_100);
                w.string(&m.str_c0)?;
                for v in m.dwords_104 {
                    w.u32(v);
                }
            }
            Message::RequestModFileDownload { index, flag_14 } => {
                w.u32(*index);
                w.bool(*flag_14);
            }
            Message::ModFileDownload(m) => {
                w.string(&m.name)?;
                w.string(&m.str_20)?;
                w.blob(&m.data)?;
            }
            Message::TransformStream(m) => m.encode_body(w)?,
        }
        Ok(())
    }

    /// Decodes the body of message `id`. `None` for ids the original's factory
    /// does not know, which ends parsing of the packet.
    ///
    /// Fields missing from a short buffer keep the constructor defaults, as in
    /// the original; check [`Reader::truncated`] afterwards. `old`: the
    /// events go by the numbers they had up to v1.15.27.
    pub(crate) fn decode_body(id: u32, r: &mut Reader, old: bool) -> Option<Message> {
        Some(match id {
            1 => {
                let mut m = ClientHandshake::default();
                m.name = r.string();
                m.version = r.string();
                m.password = r.string();
                m.auth_ticket_hex = r.string();
                m.dlc_flags = r.u32().unwrap_or(0);
                Message::Handshake(m)
            }
            2 => Message::SetLoaded,
            3 => {
                let peer_id = r.u16().unwrap_or(0);
                let requests = Requests::decode(r);
                Message::Request(ClientRequest { peer_id, requests })
            }
            4 => Message::SetControllingPeer,
            5 => Message::Disconnect,
            6 => {
                let reason = r.u32().unwrap_or(0);
                let version = r.string();
                Message::FailHandshake(FailHandshake { reason, version })
            }
            7 => {
                let mut m = ServerHandshake::default();
                m.seed = r.u32().unwrap_or(m.seed);
                m.peer_id = r.u32().unwrap_or(m.peer_id);
                m.dword_18 = r.u32().unwrap_or(m.dword_18);
                m.max_players = r.u32().unwrap_or(m.max_players);
                m.dlc_flags = r.u32().unwrap_or(m.dlc_flags);
                m.settings = r.blob();
                m.has_mods = r.bool().unwrap_or(m.has_mods);
                m.flag_39 = r.bool().unwrap_or(m.flag_39);
                Message::ServerHandshake(m)
            }
            8 => {
                let tick = r.u32().unwrap_or(0);
                let delta_ms = r.u32().unwrap_or(0);
                let events = Pool::decode(r, old);
                Message::Update(Update { tick, delta_ms, events })
            }
            9 => {
                let tick = r.u32().unwrap_or(0);
                let dword_14 = r.u32().unwrap_or(0);
                Message::SetNetworkTick { tick, dword_14 }
            }
            10 => {
                let n = r.list_len();
                let mut players = Vec::new();
                for _ in 0..n {
                    if r.remaining() == 0 {
                        // The original would append default entries up to the
                        // announced count; stop instead of fabricating them.
                        let _ = r.u8();
                        break;
                    }
                    let mut p = PlayerEntry::default();
                    p.peer_id = r.u16().unwrap_or(0);
                    p.name = r.string();
                    for f in &mut p.flags {
                        *f = r.bool().unwrap_or(false);
                    }
                    players.push(p);
                }
                Message::ConnectedPlayers(players)
            }
            11 => {
                let peer_id = r.u16().unwrap_or(0);
                let reason = r.u32().unwrap_or(0);
                Message::PlayerDisconnected { peer_id, reason }
            }
            12 => {
                let mut m = SetVehicleData::default();
                m.vehicle_id = r.u32().unwrap_or(0);
                m.is_first_spawn = r.bool().unwrap_or(false);
                m.player_created = r.bool().unwrap_or(false);
                m.definition = r.blob();
                m.bins = r.blob();
                m.state = r.blob();
                Message::SetVehicleData(m)
            }
            13 => {
                let mut m = UseWorkbench::default();
                m.peer_id = r.u16().unwrap_or(0);
                m.position = r.bytes().unwrap_or([0; 24]);
                m.zone_id = r.u32().unwrap_or(0);
                m.vehicle = r.blob();
                Message::UseWorkbench(m)
            }
            14 => {
                let mut m = RequestSpawnVehicle::default();
                m.transform = Transform::decode(r);
                m.blob_90 = r.blob();
                m.blob_a0 = r.blob();
                m.str_b0 = r.string();
                m.raw_d0 = r.bytes().unwrap_or([0; 24]);
                let n = r.list_len();
                for _ in 0..n {
                    if r.remaining() == 0 {
                        let _ = r.u8();
                        break;
                    }
                    let name = r.string();
                    let value = r.u32().unwrap_or(0);
                    m.entries_e8.push(NamedValue { name, value });
                }
                m.word_100 = r.u16().unwrap_or(0);
                m.str_c0 = r.string();
                for v in &mut m.dwords_104 {
                    *v = r.u32().unwrap_or(0);
                }
                Message::RequestSpawnVehicle(m)
            }
            15 => {
                let index = r.u32().unwrap_or(0);
                let flag_14 = r.bool().unwrap_or(false);
                Message::RequestModFileDownload { index, flag_14 }
            }
            16 => {
                let mut m = ModFileDownload::default();
                m.name = r.string();
                m.str_20 = r.string();
                m.data = r.blob();
                Message::ModFileDownload(m)
            }
            17 => Message::DownloadsComplete,
            18 => Message::TransformStream(TransformStream::decode_body(r)?),
            _ => return None,
        })
    }
}
