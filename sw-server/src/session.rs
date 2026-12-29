//! Per-peer protocol state: handshake, loading, the per-tick update stream.
//!
//! Sits above the connection layer (`sw-net`): packets come in as whole
//! buffers tagged with the peer id the connection layer assigned and the
//! account the platform authenticated for it. Like the original, every peer
//! has a queue of messages that is flushed as one packet at the end of each
//! network tick.
//!
//! What is ported of the session so far:
//! * handshake admission (`sub_140694E20`);
//! * the start of the reply to `c2s_set_loaded`: network tick, player list,
//!   currency (see the list below for what is missing);
//! * one `s2c_update` per loaded peer per tick (`sub_1406AC6E0`);
//! * `notify_ready_to_spawn` in answer to `notify_waiting_to_spawn`
//!   (`sub_140492620`), kept off by default: see
//!   [`Sessions::ready_to_spawn_after_ms`].
//!
//! # What the original sends when a client has loaded
//!
//! `sub_1406961B0`, in this order. The first two and the player list are
//! separate top-level messages; everything else is an event in the peer's
//! update of that tick. Entries marked `+` are ported.
//!
//! ```text
//! + s2c_set_network_tick(tick - 1, ?)
//! + s2c_update(tick, 0) opened
//! +   set_currency (98)
//! + s2c_connected_players, every peer: id, name, flags
//!     spawn_player (6) for every peer: peer id, character object id, blob
//!       built by sub_14073B720 from the player data (sub_1404F9B60)
//!     set_time_of_day (87), set_game_date (88)
//!     sub_14015FC10, set_time_of_day_stepping (sub_14015FCB0),
//!       sub_140162670, weather values (sub_1401608D0)
//!   then, for peers other than the local host:
//!     initialise_island_positions
//!     sub_14015F420(.., 7)
//!     initialise_map_data
//!     init_tile for every tile, add_tile (sub_14015FA60), sub_14015E620
//!     load_tree_states, load_oil_spill_states
//!     six small events (0x18-byte objects)
//!     load_env_state
//!     add_object (sub_14015ECA0) for every object, sub_1401615A0
//!     set_unlocked_research, set_inventory, sub_14015E9E0
//!     player_connected for every peer, sub_14015F420(.., 5), spawn_player
//!     sub_14015CC80, sub_14015F850, sub_140160C90, sub_14015F570,
//!       sub_14015FE90
//! ```
//!
//! After that the tile streamer (`sub_140492620`) sends the 5x5 tiles around
//! the player and, if the client has said it is waiting, the
//! `notify_ready_to_spawn` event (9).
//!
//! # World
//!
//! With a [`World`] set, a client that has loaded is sent all of the above:
//! the events come from the world, which keeps what a recording of the
//! original said about everything but the players, and the players are this
//! server's - each with a character of its own, announced to those already
//! in the game. A client that then asks to spawn is told it may. See
//! [`crate::world`].
//!
//! # Replay
//!
//! With a [`Replay`] set, none of the above is generated. A joining client
//! gets the recorded handshake reply, the recorded world packet when it has
//! loaded, and then the recorded updates at the pace they were recorded,
//! numbered on from the recording's tick. See [`crate::replay`].

use sw_core::hash::HashMap;
use std::collections::VecDeque;
use std::fmt::Write as _;

use crate::config::ServerConfig;
use crate::handshake::{self, TicketVerifier};
use crate::log::{brief, Entry, Level, Lines};
use crate::relay;
use crate::replay::{self, Kind, Replay};
use crate::vehicle::{Definition, Library};
use crate::world::{self, PlayerCharacter, World};
use sw_core::definition::Catalog;
use sw_proto::object::{Body, VisualData};
use sw_proto::world::NetStats;
use sw_proto::{
    Event, FailHandshake, Message, Object, PlayerEntry, Pool, PoolItem, Request, ServerHandshake, Transform, Update,
    UseWorkbench, PROTOCOL_VERSION,
};

/// The addons' `script.lua` and the game they see.
#[path = "addon.rs"]
mod addon;
pub use addon::AccessChange;
mod angling;
mod animals;
mod burning;
mod career;
mod carrying;
mod coal;
mod creatures;
mod damage;
mod disasters;
mod doors;
mod driver;
mod fish;
mod forest;
mod gunman;
mod handles;
mod items;
#[cfg(test)]
mod living_tests;
mod loose;
#[cfg(test)]
mod lab;
mod commands;
mod load_notices;
#[cfg(test)]
mod long_run;
mod locators;
mod minerals;
mod nature;
mod noises;
mod npc;
mod object_motion;
mod research;
pub(crate) use research::unlocked_with;
mod rods;
mod spraying;
mod volcano;
mod workbench;
mod patience;
mod players;
mod respawn;
mod sleep;
pub(crate) use sleep::SLEEPING_RATE;
mod streamer;
mod tile_vehicles;
mod weapons;
mod edit_vehicle;
mod voice;
mod world_fire;

/// Peer id assigned by the connection layer; also the id sent to clients.
pub type PeerId = u16;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PeerState {
    /// Handshake accepted; client is loading.
    Handshaken,
    /// Client sent `c2s_set_loaded`; it now receives an update every tick.
    Loaded,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Peer {
    pub peer_id: PeerId,
    pub account_id: u64,
    pub name: Vec<u8>,
    pub state: PeerState,
    /// Account is in the config's `admins` list.
    pub is_admin: bool,
    /// Account is in `admins` or `authorized`.
    pub is_auth: bool,
    /// When the client asked to spawn, if it has not been answered yet.
    waiting_since_ms: Option<u64>,
    /// Packets received from this peer since it joined.
    packets: u64,
    /// Time of the last packet from this peer.
    last_packet_ms: u64,
    /// A "went silent" warning is outstanding.
    silent: bool,
    /// When it joined.
    joined_ms: u64,
    answers: patience::Answers,
    /// Messages for this peer, sent as one packet at the end of the tick.
    queue: Vec<Message>,
    /// The original's second queue (`P+240`): messages that go out after
    /// `queue`, each as a packet of its own on channel 1 (`sub_140173170`,
    /// `sub_1400DF310(.., 1)`). Only message 12 is put there
    /// (`sub_140600E10`).
    bulk: Vec<Message>,
    /// Position in `queue` of this tick's update.
    update_at: Option<usize>,
    /// Events collected for this tick's update, already serialized.
    events: Vec<PoolItem>,
    /// Recorded packets for this peer, sent at the end of the tick as they are.
    raw: Vec<Vec<u8>>,
    /// It asked for the mods' files (`P+635`): it gets them once.
    asked_for_mods: bool,
    /// Where this peer is in the recording, once it has loaded (replay only).
    cursor: Option<Cursor>,
    /// The player's character, once it is in the world.
    character: Option<Object>,
    /// This peer's line of the player list, as last reported by its client
    /// and the connection layer.
    stats: NetStats,
    /// Where the player's character is, as its client last reported; `None`
    /// until it has (peer `+0x00`, `+0x30`/`+0x34`, `+0x58`). Kept as
    /// reported and relayed to the other players.
    transform: Option<PeerTransform>,
    /// Peer `+0x18`: where the character is in the world, as the client
    /// last reported it (request 47's second vector), or where fast travel
    /// or a respawn put it (`sub_140698FF0` case 0x22, `sub_140603980`).
    /// What `server.getPlayerPos` gives (`sub_1404A9110`).
    world_at: Option<[f64; 3]>,
    /// Peer `+0x40`: where the player is for everything that measures how
    /// far it is (the tile streamer, the scheduler of what is told, the
    /// sensors), made afresh at the top of each tick (`sub_1406AC6E0`,
    /// 0x1406ac93b): `+0x18`, or the reported place taken through the body
    /// it is given in when there is one and that body is found ([`Sessions::update_views`]).
    view: Option<[f64; 3]>,
    /// The character's animation, as last reported; zeros until it is.
    animation: Animation,
    /// Ticks left during which the client's reports of where it is are not
    /// taken, after the server has moved its character.
    hold_off_ticks: u32,
    /// The workbench the player last opened, by the id of its zone: what
    /// the player spawns next stands in that one.
    workbench: Option<u32>,
    /// The addons' zones this client has on its map, and where (`peer+664`).
    map_zones: HashMap<u32, [f64; 3]>,
    /// The vehicles this client has on its map.
    map_vehicles: sw_core::hash::HashSet<u32>,
    /// The viewing scope the character last took (`character+8584`): its
    /// vehicle and its signal in that vehicle's logic.
    scope: Option<(u32, u32)>,
    /// The talking flag of the player's character (`character+1004`), as
    /// request 4 `update_voice_state` sets it (`session::voice`).
    talking: bool,
    /// The character's handheld radio and remote control
    /// (`session::voice`).
    radio: voice::Handheld,
    /// The player sleeps in a bed (peer `+636`, `session::sleep`).
    asleep: bool,
}

/// What a client reports in `set_authoritative_transform`, as far as it is
/// passed on.
#[derive(Debug, Clone, Copy, PartialEq)]
struct PeerTransform {
    position: [f64; 3],
    parent_ids: [u32; 2],
}

/// What a client reports in `set_animation_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Animation {
    word_10: u16,
    word_12: u16,
    flags: [bool; 4],
}

/// A peer's position in the recording being replayed to it.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Cursor {
    /// Tick of the last update sent to this peer. Starts at the tick of the
    /// recorded world, so the peer sees one unbroken sequence.
    tick: u32,
    /// Index of the next packet of [`Replay::later`].
    next: usize,
    /// Ticks the recording has been held back, waiting for the client to ask
    /// to spawn. Everything after the hold is that much later than recorded.
    held: u32,
}

impl Peer {
    fn label(&self) -> String {
        format!("peer {} {}", self.peer_id, brief(&self.name, NAME_SHOWN))
    }

    /// The player's character, once it is in the world.
    pub fn character(&self) -> Option<&Object> {
        self.character.as_ref()
    }

    /// Where the player is for what measures distance (peer `+64`); before
    /// its client has said where it is, where the server's copy of its
    /// character is (UNVERIFIED: the original's `+0x18` would be what the
    /// peer record was made with).
    fn view_or_character(&self) -> Option<[f64; 3]> {
        self.view.or_else(|| self.character.as_ref().map(Object::position))
    }

    /// Peer `+64` as the original makes it at the top of each tick
    /// (`sub_1406AC6E0`, 0x1406ac8fb .. 0x1406aca1c): `+0x18`, the place in
    /// the world; but when the client gave its place in a vehicle's body
    /// (`+0x30` not 0) and that body is found (`game+88408` vt+0,
    /// `sub_140459200`: a loaded vehicle's body), the reported place
    /// `+0x00` through that body's matrix, when all three come out finite
    /// (`sub_140841770`).
    fn view_from(&self, body_point: impl Fn(u32, u32, [f64; 3]) -> Option<[f64; 3]>) -> Option<[f64; 3]> {
        let through_body = self
            .transform
            .filter(|t| t.parent_ids[0] != 0)
            .and_then(|t| body_point(t.parent_ids[0], t.parent_ids[1], t.position))
            .filter(|at| at.iter().all(|v| v.is_finite()));
        through_body.or(self.world_at)
    }

    /// The server put the player's character at `position` (v1.15.33
    /// `sub_1401C1290`, and the same writes in `sub_140658AB0` and
    /// `sub_140657B70`): the place in the world, the one the others are
    /// told and the one everything measures from are that place, in no
    /// vehicle's body, and what the client reports is not taken for 60
    /// ticks. A client that has not reported yet stays so (`+88`).
    fn put_at(&mut self, position: [f64; 3]) {
        if let Some(reported) = &mut self.transform {
            *reported = PeerTransform { position, parent_ids: [0, 0] };
        }
        self.world_at = Some(position);
        self.view = Some(position);
        self.hold_off_ticks = RESPAWN_HOLD_OFF_TICKS;
    }

    /// For the log: what the config makes of this account.
    fn rank(&self) -> &'static str {
        match (self.is_admin, self.is_auth) {
            (true, _) => " (admin)",
            (false, true) => " (authorized)",
            _ => "",
        }
    }
}

/// Vehicles a player may have waiting to be read.
const READ_AT_ONCE: usize = 32;

/// Characters of a player's name, and of a vehicle's, that the log shows.
const NAME_SHOWN: usize = 32;
const VEHICLE_SHOWN: usize = 64;

/// Adds an event to the peer's update of this tick.
fn send_event(p: &mut Peer, event: &Event, log: &mut Lines) {
    match event.to_item() {
        Ok(item) => p.events.push(item),
        Err(e) => log.push(Entry::new(
            Level::Error,
            format!("{}: could not serialize {}: {e}", p.label(), event.name()),
        )),
    }
}

/// [`send_event`] with the event serialized already.
fn send_item<E>(p: &mut Peer, event: &Event, item: &Result<PoolItem, E>, log: &mut Lines) {
    match item {
        Ok(item) => p.events.push(item.clone()),
        Err(_) => send_event(p, event, log),
    }
}

/// What to send to one peer, and whether to disconnect it afterwards.
#[derive(Debug, Clone, PartialEq)]
pub struct Outgoing {
    pub peer_id: PeerId,
    /// Recorded packets, each sent as it is, before `messages`.
    pub raw: Vec<Vec<u8>>,
    /// Messages sent together as one packet.
    pub messages: Vec<Message>,
    /// Messages sent after `messages`, each as a packet of its own on
    /// channel 1 ([`sw_net::CHANNEL_BULK`]): the original's `P+240` queue,
    /// which carries the vehicles' data (message 12). As a packet of its
    /// own it does not hold back the next ticks' updates on channel 0: the
    /// connection layer hands channel 0 to the platform first
    /// (`sub_1400DBAA0`), so they slip in between its fragments.
    pub bulk: Vec<Message>,
    pub close: bool,
}

impl Outgoing {
    /// The packets, in the order the original hands them to its connection
    /// layer (`sub_140173170`): the recorded ones and the tick's queue on
    /// channel 0, then each message of the second queue alone on channel 1.
    pub fn packets(&self) -> Vec<(u32, Result<Vec<u8>, sw_proto::EncodeError>)> {
        let mut packets: Vec<_> = self.raw.iter().map(|bytes| (sw_net::CHANNEL_MAIN, Ok(bytes.clone()))).collect();
        if !self.messages.is_empty() {
            packets.push((sw_net::CHANNEL_MAIN, sw_proto::encode(&self.messages)));
        }
        packets.extend(self.bulk.iter().map(|m| (sw_net::CHANNEL_BULK, sw_proto::encode(std::slice::from_ref(m)))));
        packets
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Counters {
    /// Packets dropped because a field was cut short.
    pub malformed_packets: u64,
    /// Top-level messages that are valid but have no handler yet.
    pub unhandled_messages: u64,
    /// Messages from connections that have not completed a handshake.
    pub unauthenticated_messages: u64,
    /// Request items of types that are not ported.
    pub unknown_requests: u64,
    /// Request items of ported types the server does not act on yet.
    pub unhandled_requests: u64,
}

/// Why a joined player is being removed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeaveCause {
    /// The client sent `c2s_disconnect`.
    Quit,
    /// The client started over with a new handshake.
    Rejoin,
    /// The connection underneath went away.
    Connection(sw_net::DisconnectReason),
}

/// The original clock's date fields at game+761372..+761380. Day and
/// month are zero-based; the server initializes them to 0, 5, 2032.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct GameDate {
    day: i32,
    month: i32,
    year: i32,
}

impl Default for GameDate {
    fn default() -> Self {
        Self { day: 0, month: 5, year: 2032 }
    }
}

impl GameDate {
    fn from_recorded(body: Option<&[u8]>) -> Self {
        let Some(body) = body.filter(|body| body.len() >= 12) else { return Self::default() };
        let read = |start| i32::from_le_bytes(body[start..start + 4].try_into().expect("four date bytes"));
        Self { day: read(0), month: read(4), year: read(8) }
    }

    fn to_item(self) -> sw_proto::PoolItem {
        sw_proto::PoolItem { type_id: 88, body: [self.day.to_le_bytes(), self.month.to_le_bytes(), self.year.to_le_bytes()].concat() }
    }

    /// Normalizes the day and month exactly as sub_1401CE0E0: leap years
    /// use the original year & 3 check, and day/month values are zero-based.
    fn normalize(&mut self) {
        loop {
            let month = self.month as u32;
            let long_month = month <= 11 && 2773u32 & (1u32 << month) != 0;
            let days = if long_month {
                31
            } else if month == 1 {
                29 - ((self.year & 3) != 0) as u32
            } else {
                30
            };
            if self.day.wrapping_add(1) as u32 <= days {
                break;
            }
            let subtract = if long_month { 31 } else if month == 1 { 29 - ((self.year & 3) != 0) as i32 } else { 30 };
            self.day = self.day.wrapping_sub(subtract);
            self.month = month.wrapping_add(1) as i32;
        }
        let mut month = self.month as u32;
        while month.wrapping_add(1) > 12 {
            month = month.wrapping_sub(12);
            self.year = self.year.wrapping_add(1);
        }
        self.month = month as i32;
    }
}

/// A world's tick between the start of its step and its end
/// ([`Sessions::begin_tick`], [`Sessions::after_step`]): its network tick
/// and what it has to tell after the step.
#[derive(Debug)]
struct Stepping {
    tick: u32,
    changes: Vec<(Vec<u16>, Event)>,
}

#[derive(Debug, Default)]
pub struct Sessions {
    /// The world's step started and the tick's second half still to do.
    stepping: Option<Stepping>,
    /// Requests the host queued as its own peer's (`game+840664+832`, e.g.
    /// request 12 from `server.setSeated`), taken in at the start of the
    /// next tick as a client's ([`Sessions::host_requests`]).
    pub(crate) host_queue: Vec<(u32, Vec<u8>)>,
    peers: Vec<Peer>,
    /// The count of the hand-held transponder locators (`locators`).
    locator_count: f32,
    /// Every open connection in the order it opened, with the account it
    /// came from: the original's peer ring `server+400` (`game+1040`). A
    /// record goes in when the connection opens (`sub_140171A00` event 0 ->
    /// `sub_140172150`, named "unnamed client" until its join is accepted)
    /// and out when it leaves (`sub_1401729D0`); `server.getPlayers` and its
    /// kin read this ring, loading or not.
    connections: Vec<(PeerId, u64)>,
    pub counters: Counters,
    /// When set, a debug entry describes every non-routine packet.
    pub trace: bool,
    log: Lines,
    /// What each client may have done (`patience`).
    patience: patience::Patience,
    /// The scripts whose stopping has been written down.
    scripts_stopped: crate::sparse::Stopped,
    /// The original's network tick counter (`+828`), incremented every tick.
    network_tick: u32,
    delta_ms: u32,
    now_ms: u64,
    /// Whether, and after what delay, a client's "waiting to spawn" is answered
    /// with `notify_ready_to_spawn`.
    ///
    /// `None` (the default): never. A real client starts spawning the moment
    /// it gets that event and crashes, because the map and its character have
    /// not been sent - observed with two v1.15.26 clients. Until the world
    /// data is ported the client is left on its loading screen instead.
    ///
    /// `Some(ms)` is for experiments. The original answers on its next pass,
    /// which corresponds to `Some(0)`.
    pub ready_to_spawn_after_ms: Option<u64>,
    unknown_request_types: HashMap<u32, u64>,
    /// A recorded session of the original server, sent instead of generated
    /// data.
    replay: Option<Replay>,
    /// The world joining clients are given.
    world: Option<World>,
    /// The tick rate event 5 reports (`dword game+840548`).
    tick_rate: crate::tick::TickRate,
    /// Shared career money and research points (`game+838160` / `+838164`).
    money: u32,
    research: u32,
    /// `Sessions::new` has no config; the first configured use initializes these.
    currency_initialized: bool,
    /// How often each request type the server does not act on has come.
    unhandled_request_types: HashMap<u32, u64>,
    /// A player that is not a client, for tests with one game.
    ghost: Option<Ghost>,
    /// The characters of players who were in the world and have left, by
    /// account, in the order they left. They stay in the world, standing
    /// where their players left them, and a player who comes back is given
    /// the same character, as it was and where it was - which is what the
    /// original does (`sub_1401729D0`, `sub_1404F9B60`).
    departed: Vec<(u64, Object)>,
    /// The setting `despawn_on_leave`: the character of a player who leaves
    /// is taken out of the world and not kept. Off by default, as in the
    /// original.
    pub despawn_on_leave: bool,
    /// The setting `respawning` is off: a player who asks to respawn
    /// drops what it carries but is not put back (`players`).
    pub no_respawning: bool,
    /// The setting `component_mods`: the mods' parts that come with a
    /// player's vehicle are taken in ([`sw_core::brought`]).
    pub component_mods: bool,
    /// The server's `dlc_space`: the vehicles' parts are told it with the
    /// game's settings ([`sw_core::drive::Rules`]).
    pub space_dlc: bool,
    /// The configured weapon-DLC gate, used by the class-44 tick.
    pub weapon_dlc_enabled: bool,
    /// Items players dropped that lie in the world (`players`).
    loose: Vec<Object>,
    /// The scene's projectiles, their impacts and the bombs waiting to go
    /// off (`weapons`).
    projectiles: sw_core::projectile::Projectiles,
    /// The host's `rand()` for what its weapons draw (`weapons`).
    host_seed: u32,
    /// The seasonal flags sent with the game settings; see
    /// [`crate::config::event_flags`].
    pub event_flags: u32,
    /// The vehicle files `?vehicle` spawns from.
    library: Option<Library>,
    /// The game's component definitions: what vehicles are built from.
    /// Needed to read a vehicle that comes from a workbench, and to know
    /// where a vehicle's weight is.
    catalog: Option<Catalog>,
    /// The vehicle files of the addons' components, as read.
    component_files: crate::component_files::ComponentFiles,
    /// The threads that read the vehicles players spawn from workbenches;
    /// without them that is done on the tick. See [`crate::prepare`].
    preparer: Option<crate::prepare::Preparer<Spawning>>,
    /// What moves the spawned vehicles; see [`crate::physics`].
    physics: Option<crate::physics::Physics>,
    /// The world's tiles as the original's streamer runs them: which are
    /// loaded, their doors and switches; see [`crate::tiles`]. Made with
    /// the world.
    tiles: Option<crate::tiles::Tiles>,
    /// Which of the vehicles spawned are loaded, as the original's vehicle
    /// manager decides it; see [`crate::streamer`] and `session::streamer`.
    streamer: crate::streamer::Streamer,
    /// The static vehicles of a new world's tiles, by name, read before
    /// the world starts (`tile_vehicles`).
    tile_definitions: HashMap<String, Vec<Definition>>,
    /// What the players hold down, and who sits in which seat; see
    /// [`crate::seat`].
    seats: crate::seat::Seats,
    /// The directions of the parts that drive vehicles, as far as they
    /// were turned round with `?flip`.
    signs: sw_core::drive::Signs,
    /// When clients are told the vehicles' states and the objects'
    /// physics: the original's scheduler, see [`crate::sparse`].
    scheduler: crate::sparse::Scheduler,
    /// A player who comes back starts at the spawn point, not where the
    /// character was left: set when the spawn point is not the recorded
    /// world's own (`--spawn-at`).
    pub spawn_everyone_at_spawn: bool,
    /// The setting `settings_menu_lock`: only admins change the game from
    /// the custom menu.
    pub menu_locked: bool,
    /// The tiles the players own - workbenches work on these only - and
    /// those that can be bought.
    owned: sw_core::hash::HashSet<(i32, i32)>,
    purchasable: sw_core::hash::HashSet<(i32, i32)>,
    /// The places to spawn at of those that can be bought, in the world's
    /// order (`session::respawn`).
    spawn_places: Vec<((i32, i32), [f64; 3])>,
    /// `purchase_cost` from the tile definition, keyed by grid coordinate.
    tile_purchase_costs: HashMap<(i32, i32), u32>,
    /// `sea_floor_height` and `purchase_cost` of each tile that is not at
    /// the defaults of both, for addons.
    tile_facts: HashMap<(i32, i32), (f32, i32)>,
    /// The time of day in ticks, of the `day_ticks` a day has (3600 for
    /// each minute of the setting `day_length`), and whether it stands.
    time_of_day: u32,
    day_ticks: u32,
    time_stands: bool,
    /// [`Sessions::keep_ropes`].
    kept_ropes: Option<crate::save::KeptRopes>,
    /// The `day_length` (settings+0, minutes) of the last request 75 of a
    /// tick: the original's handler stores nothing and sends event 139 to
    /// every peer, its own hidden one too, which takes it in with the next
    /// tick (`sub_1406A2AD0` case 0x8C); see [`Sessions::set_day_length`].
    day_length_asked: Option<u32>,
    /// Everybody in the game sleeps (`game+844879`), and what the world's
    /// clock ran ahead of the network tick by it (`session::sleep`).
    everyone_sleeps: bool,
    slept: u32,
    /// How far the clock went in this tick: what `onTick` is given.
    clock_went: u32,
    /// The configuration's `day_length`, which a save is compared with.
    config_day_length: u32,
    /// Calendar fields used by server.getDate*.
    game_date: GameDate,
    /// The addons, when the server runs any; see [`addon`].
    addons: Option<Box<addon::AddonHost>>,
    /// The addons' `g_savedata` of a saved world, for their load: they are
    /// then told `onCreate(false)` (`sub_1404A57B0`).
    addon_saved: Option<Vec<(String, sw_script::savedata::Saved)>>,
    /// The weather and the sea; see [`crate::weather`].
    sky: crate::weather::Sky,
    /// The research under way, `session::research`.
    begun: Option<research::Begun>,
    /// The meteors in flight (`game+762112`, `session::disasters`).
    meteors: Vec<disasters::Meteor>,
    /// The explosions of event 117 the server's own peer works
    /// (`X+762384`, `sw_core::explosion`, `session::damage`).
    blasts: sw_core::explosion::Blasts,
    /// The fire manager of the scene (`scene+761416`,
    /// `sw_core::world_fire`, `session::world_fire`).
    world_fires: sw_core::world_fire::WorldFires,
    /// Of each loaded NPC, its health at the last pass and the heat it
    /// felt (`object+1020`, `+1036`; `session::npc`).
    npc_kept: HashMap<u32, (f32, f32)>,
    /// `logic+3192`: ticks until the oxygen and the temperature of whoever
    /// is next in the pass are told.
    npc_due: u32,
    /// Where in `loose` each object is.
    loose_at: loose::LooseAt,
    /// The characters with something in their hands, for the fishing rods'
    /// lines (`session/angling.rs`).
    anglers: Vec<angling::Angler>,
    /// What the driver of the characters addons command goes by, beyond
    /// what the addon set (`session/driver.rs`).
    npc_orders: HashMap<u32, sw_core::drive::ai::Orders>,
    /// The guns of the armed ones on foot (`session/gunman.rs`).
    npc_guns: HashMap<u32, gunman::Fighter>,
    /// The islands and their sea floors, once an animal asked
    /// (`session/animals.rs`).
    sea_islands: Option<Vec<sw_core::ground::sea_floor::Island>>,
    /// What sprays, and its drops (`sw_core::spray`, `session::spraying`).
    spraying: spraying::Spraying,
    /// The trees and their fires (`scene+765632`, `sw_core::forest`,
    /// `session::forest`).
    woods: forest::Woods,
    /// Not the original's: the events 52 of collisions told since the last
    /// report, by the pair of vehicles that met (the lower id first), and
    /// the ticks since (`session::damage::report_contacts`).
    contact_tally: std::collections::HashMap<(u32, u32), u32>,
    contact_ticks: u32,
    /// Not the original's: when a touch between two bodies of one vehicle
    /// (vehicle, the lower body, the higher) was last told
    /// (`session::damage::touch_every`).
    touches: std::collections::HashMap<(u32, u32, u32), u32>,
    /// Vehicles damaged whose blocks are still to be written
    /// (`session::damage::flush_damaged`).
    damaged_blocks: Vec<u32>,
    /// The sky's clouds (`game+1816`) and its lightning (`S+452`, `S+476`,
    /// the flash `game+1912`), `sw_core::clouds`, `session::disasters`.
    clouds: sw_core::clouds::Clouds,
    lightning: sw_core::clouds::Lightning,
    /// An admin asked for the world to be saved now (`?save`).
    save_asked: Option<Option<String>>,
    reload_asked: bool,
    /// Peers an addon kicked or banned (the ring `game+640+504` of
    /// `sub_140173580`), for the server to disconnect.
    kicks: Vec<PeerId>,
    /// The peers that asked for the mods' files since they were last taken.
    mod_requests: Vec<PeerId>,
    /// What the addons' admin functions changed of the configuration's
    /// lists (`sub_140170010` saves them), for the server.
    access_changes: Vec<AccessChange>,
    /// The configuration's admins and authorised accounts as the addons'
    /// admin functions see and change them (`game+640+672`, `+792`).
    access_lists: (Vec<u64>, Vec<u64>),
    /// The world's fish (`sw_core::fish`, `session::fish`).
    wildlife: sw_core::fish::Wildlife,
    /// When each peer was last told each fish's motion (event 131): by
    /// peer, the fish and the tick, in the order of the fish.
    fish_told: HashMap<u16, Vec<(u32, u32)>>,
    /// The lures in the water (the wildlife manager's `+1784`).
    fish_lures: Vec<sw_core::fish::swim::Lure>,
    noises: noises::Noises,
    /// Where the characters were at the last tick of the fish.
    fish_saw: HashMap<u32, [f64; 3]>,
    /// The world's mineral deposits (`sw_core::minerals`, `session::minerals`).
    minerals: sw_core::minerals::Minerals,
    /// The world's oil deposits (`sw_core::oil`), lent to the physics for
    /// each tick (the well heads draw from them).
    pub(crate) oil: sw_core::oil::Oil,
    /// The contaminated places of the world (`sw_core::hazards`), lent to
    /// the physics as the oil is.
    pub(crate) contamination: Vec<sw_core::hazards::Contamination>,
    /// When each peer was last told where each rod, animal and creature is:
    /// by object and peer, the tick (`session::object_motion`).
    motion_told: HashMap<(u32, u16), u32>,
    /// The world's volcanoes and the oil on the sea (`session::nature`),
    /// and whether the world came with some oil.
    volcanoes: Vec<sw_core::volcano::Volcano>,
    oil_spill: sw_core::oil_spill::OilSpill,
    oil_recorded: bool,
    /// What the animals' health was, on its way back to the host's copy.
    health_echoes: Vec<volcano::HealthEcho>,
    /// The addons' part of a saved world, until the addons are loaded.
    addon_world: Option<crate::save::AddonWorld>,
    /// The server's `dlc_arid` (`sub_1401931A0`): which deposits the drills
    /// mine.
    pub arid_dlc: bool,
    /// Not the original's: who comes near a player waits for the ground
    /// under him to be made on its own thread rather than hold the tick up
    /// (the running server's; tests go by ticks).
    pub patient: bool,
}

/// In the host's queue: events 100 and 101 on its own copy of who
/// `server.killCharacter` kills and `server.reviveCharacter` revives.
pub(crate) const KILLED: u32 = 100;
pub(crate) const REVIVED: u32 = 101;

/// How often it is looked at which vehicles each client's map lacks; six
/// times as long between telling where the vehicles are.
const MAP_PERIOD_TICKS: u32 = 10;

/// How long a joined peer may send nothing before it is reported as silent.
const SILENCE_MS: u64 = 3_000;

/// The original sends the player list's statistics on every 16th tick.
const NET_STATS_PERIOD: u32 = 16;

/// What the original reports as the first value of its own peer's record.
const HOST_STATS_VALUE: u32 = 60;

/// The original tells players where the others are on every 10th tick.
const PEER_TRANSFORM_PERIOD: u32 = 10;

/// For how many ticks the original ignores a client's reports of where it is
/// after moving its character itself.
const RESPAWN_HOLD_OFF_TICKS: u32 = 60;

/// The name the original puts its own chat lines under.
const SERVER_NAME: &[u8] = b"[Server]";

/// Where `?vehicle` puts a vehicle when it is not told: 6 m along x from the
/// player and a little lower than the player's character is, which is where
/// level ground is: a character standing in the starting base's yard is at
/// 24.95, and the original's tractor came to rest there at 24.57.
const DEFAULT_SPAWN_OFFSET: [f64; 3] = [6.0, -0.35, 0.0];

/// The reason `s2c_player_disconnected` gives when a player's connection has
/// gone, which is how the original comes to know of any leaving that is not
/// its own doing (`sub_1406AC6E0`); 0 is its reason for a kick or ban. A
/// v1.15.26 client shows the same notice for both: "<name> has left the
/// game".
const REASON_CONNECTION_LOST: u32 = 4;

/// A player that is not a client (`--ghost`). With one game and one Steam
/// account there is no second player to look at, so the server can play one:
/// it joins and leaves by turns, walks a circle around the spawn point (or
/// the place it is given) and says hello; a loose object it comes by it picks
/// up, carries along and throws. A real client is then told everything it
/// would be told about another real player.
#[derive(Debug, Clone, PartialEq)]
struct Ghost {
    character: Object,
    /// The middle of its circle, where not the spawn point.
    around: Option<[f64; 3]>,
    /// The object it carries.
    holds: Option<u32>,
    /// In the game right now.
    present: bool,
    /// It has left and its character still stands in the world, as a
    /// player's does.
    left_standing: bool,
}

const GHOST_PEER: PeerId = 0xFFF0;
const GHOST_NAME: &[u8] = b"ghost";
/// The ghost is in the game for the first 40 of every 60 seconds.
const GHOST_CYCLE_TICKS: u32 = 3750;
const GHOST_PRESENT_TICKS: u32 = 2500;
/// It walks its circle, 2 m wide, once in 10 seconds.
const GHOST_LAP_TICKS: u32 = 625;
/// When in a lap it takes an object, no farther than this from it, charges
/// a throw and lets go.
const GHOST_TAKES: u32 = 100;
const GHOST_REACH: f64 = 3.0;
const GHOST_CHARGES: u32 = 500;
const GHOST_THROWS: u32 = 560;
/// Every so many ticks it tells its look.
const GHOST_LOOKS: u32 = 5;
/// Where on the circle a lap starts, which is also where the ghost comes and
/// goes: in the recorded world, in view of a player who has just spawned.
const GHOST_START_ANGLE: f64 = std::f64::consts::FRAC_PI_3;

/// What the end of a tick's update says about one peer: its statistics, on
/// the ticks they are due, and where it is, on the ticks that is due.
struct About {
    peer_id: PeerId,
    stats: Option<Event>,
    /// `set_peer_transform` and `set_animation_state`, for everybody but the
    /// peer itself.
    movement: Option<[Event; 2]>,
}

/// A character as the original keeps it once its player has left: it stays
/// what it was, but for its type, which goes from 0 to 1 until the player is
/// back (`sub_1406AC6E0` sets it on taking the character's entity down,
/// `sub_1404F9B60` looks for it and resets it).
fn without_player(character: &Object) -> Object {
    let mut kept = character.clone();
    if let Body::Character { character, .. } = &mut kept.body {
        character.char_type = 1;
    }
    kept
}

/// The object says where the character sits (`obj+1104`, written by
/// `sub_14049D350` for everybody), or waits to.
fn says_its_seat(character: &mut Object, seats: &crate::seat::Seats, to_sit: &[u32]) {
    let id = character.id as u32;
    let seat = match seats.seat_of(id) {
        Some(sitting) => sitting.place.attachment(),
        None if to_sit.contains(&id) => return,
        None => Default::default(),
    };
    if let Body::Character { vitals, .. } = &mut character.body {
        vitals.attach.vehicle_seat = seat;
    }
}

/// Event 65 with ropes, nets and sails added to those of its second blob;
/// `None` when there are none, or the blob is of an unknown form.
fn with_ropes(env: &PoolItem, ours: sw_proto::ropes::RopesBlob) -> Option<PoolItem> {
    if ours.is_empty() {
        return None;
    }
    let Some(Event::LoadEnvState { mut blobs }) = Event::decode_body(65, &mut sw_proto::Reader::new(&env.body)) else { return None };
    let mut all = sw_proto::ropes::RopesBlob::decode(&blobs[1])?;
    all.extend(ours);
    blobs[1] = all.encode().ok()?;
    Event::LoadEnvState { blobs }.to_item().ok()
}

/// Log the 1st, 2nd, 3rd and then every 10^n-th occurrence of something.
fn worth_logging(count: u64) -> bool {
    count <= 3 || matches!(count, 10 | 100 | 1_000 | 10_000 | 100_000 | 1_000_000)
}

fn hex(bytes: &[u8], limit: usize) -> String {
    let mut s: String = bytes.iter().take(limit).map(|b| format!("{b:02x}")).collect();
    if bytes.len() > limit {
        let _ = write!(s, "... ({} bytes)", bytes.len());
    }
    s
}

/// Requests a client in the world sends round the clock, up to once a frame:
/// they are acted on, or have nothing to act on, without a line in the log.
fn is_routine(request: &Request) -> bool {
    match request {
        Request::UpdateVoiceState { .. }
        | Request::Other { type_id: 3, .. }
        | Request::SetNetStats { .. }
        | Request::SetAuthoritativeTransform { .. }
        | Request::SetAnimationState { .. }
        | Request::UpdateTileState { .. } => true,
        Request::Other { type_id, .. } => relay::is_relayed_request(*type_id),
        _ => false,
    }
}

/// A packet made only of requests that are empty or routine. Real clients
/// send about a hundred of these a second, so they never reach the log.
fn is_routine_packet(d: &sw_proto::Decoded) -> bool {
    d.is_clean()
        && d.messages.iter().all(|m| match m {
            Message::Request(r) => r.requests.rest.is_none() && r.requests.items.iter().all(is_routine),
            _ => false,
        })
}

/// An update with no events, or only what is sent round the clock (the
/// statistics, where the other players are): nothing worth a line in the log.
fn is_routine_update(update: &Update) -> bool {
    match &update.events {
        Pool::Items(items) => {
            items.iter().all(|item| matches!(item.type_id, 5 | 11 | 12) || relay::is_relayed_event(item.type_id))
        }
        Pool::Undecoded { .. } => false,
    }
}

/// Short name of a top-level message for the log.
pub(crate) fn message_name(m: &Message) -> String {
    match m {
        Message::Handshake(h) => format!(
            "handshake(name {:?}, version {:?}, password {} bytes, ticket {} hex chars, dlc {:#x})",
            String::from_utf8_lossy(&h.name),
            String::from_utf8_lossy(&h.version),
            h.password.len(),
            h.auth_ticket_hex.len(),
            h.dlc_flags
        ),
        Message::SetLoaded => "set_loaded".into(),
        Message::Request(r) => {
            let mut names: Vec<String> = r.requests.items.iter().map(|i| i.name().to_owned()).collect();
            if let Some(rest) = &r.requests.rest {
                names.push(format!("{} undecoded from type {:?}", rest.count, rest.first_type()));
            }
            format!("request[{}]", names.join(", "))
        }
        Message::SetControllingPeer => "set_controlling_peer".into(),
        Message::Disconnect => "disconnect".into(),
        Message::FailHandshake(f) => format!("fail_handshake(reason {})", f.reason),
        Message::ServerHandshake(h) => format!("handshake(peer {})", h.peer_id),
        Message::Update(u) => {
            let events = match &u.events {
                Pool::Items(items) => event_names(items),
                Pool::Undecoded { count, .. } => format!("{count} undecoded"),
            };
            format!("update(tick {}, +{} ms: {events})", u.tick, u.delta_ms)
        }
        Message::SetNetworkTick { tick, .. } => format!("set_network_tick({tick})"),
        Message::ConnectedPlayers(p) => format!("connected_players({})", p.len()),
        Message::PlayerDisconnected { peer_id, .. } => format!("player_disconnected(peer {peer_id})"),
        Message::SetVehicleData(d) => {
            format!("set_vehicle_data(vehicle {}: {} + {} + {} bytes)", d.vehicle_id, d.definition.len(), d.bins.len(), d.state.len())
        }
        Message::UseWorkbench(_) => "use_workbench".into(),
        Message::RequestSpawnVehicle(_) => "request_spawn_vehicle".into(),
        Message::RequestModFileDownload { index, .. } => format!("request_mod_file_download({index})"),
        Message::ModFileDownload(_) => "mod_file_download".into(),
        Message::DownloadsComplete => "downloads_complete".into(),
        Message::TransformStream(s) => format!("transform_stream(tick {}, {} vehicle(s))", s.tick, s.vehicles.len()),
    }
}

fn message_names(messages: &[Message]) -> String {
    messages.iter().map(message_name).collect::<Vec<_>>().join(", ")
}

/// The events of a pool by name, each name once with its count, in order of
/// first appearance: `set_currency, spawn_player x2, init_tile x1060`.
fn event_names(items: &[PoolItem]) -> String {
    let mut counts: Vec<(u32, usize)> = Vec::new();
    for item in items {
        match counts.iter_mut().find(|(type_id, _)| *type_id == item.type_id) {
            Some((_, n)) => *n += 1,
            None => counts.push((item.type_id, 1)),
        }
    }
    let name = |(type_id, n): &(u32, usize)| {
        let name = Event::type_name(*type_id).map_or_else(|| format!("type {type_id}"), str::to_owned);
        if *n == 1 {
            name
        } else {
            format!("{name} x{n}")
        }
    };
    counts.iter().map(name).collect::<Vec<_>>().join(", ")
}

/// One tick of a replayed session: the recorded packet that is due now, or an
/// update without events when none is.
fn replay_step(replay: &Replay, p: &mut Peer, delta_ms: u32, trace: bool, log: &mut Lines) {
    let Some(mut c) = p.cursor.take() else { return };
    c.tick = c.tick.wrapping_add(1);
    let mut update_sent = false;
    while let Some(r) = replay.later.get(c.next) {
        // Due once as many ticks have passed since the world as had passed in
        // the recording, plus the time spent holding. One update per tick.
        let due = r.tick as u64 + c.held as u64 <= c.tick as u64;
        if !due || (update_sent && r.kind != Kind::Other) {
            break;
        }
        if r.kind == Kind::ReadyToSpawn && p.waiting_since_ms.is_none() {
            if c.held == 0 {
                log.push(Entry::new(
                    Level::Info,
                    format!("{}: the recording is at \"ready to spawn\"; holding it until the client asks", p.label()),
                ));
            }
            c.held += 1;
            break;
        }
        c.next += 1;
        update_sent |= r.kind != Kind::Other;
        p.raw.push(r.stamped(c.tick, delta_ms));
        if trace {
            let (events, first_type) = replay::update_events(&r.bytes);
            log.push(Entry::new(
                Level::Debug,
                format!(
                    "{} <- recorded packet {} of {}: {} bytes, {events} event(s), first type {}, recorded at tick {}, sent as tick {}",
                    p.label(),
                    c.next,
                    replay.later.len(),
                    r.bytes.len(),
                    first_type.map_or("-".to_owned(), |t| t.to_string()),
                    r.tick,
                    c.tick
                ),
            ));
        }
        if r.kind == Kind::ReadyToSpawn {
            p.waiting_since_ms = None;
            log.push(Entry::new(Level::Info, format!("{}: told it is ready to spawn (recorded)", p.label())));
        }
        if c.next == replay.later.len() {
            log.push(Entry::new(
                Level::Info,
                format!("{}: the recording has been replayed to its end; only empty updates from here on", p.label()),
            ));
        }
    }
    if !update_sent {
        p.queue.push(Message::Update(Update { tick: c.tick, delta_ms, events: Pool::default() }));
    }
    p.cursor = Some(c);
}

/// A vehicle a player asked to spawn from a workbench, while it is read:
/// what is wanted of the request when it is taken in.
#[derive(Debug)]
pub struct Spawning {
    /// Who asked: a player who left before it was read gets nothing.
    account_id: u64,
    name: String,
    transform: Transform,
    stood: Option<[f64; 3]>,
    zone_id: Option<u32>,
    /// The workbench area and the place to find its tile by.
    area: Vec<u8>,
    place: [f64; 3],
    /// The request as the log has it.
    asked: String,
    /// The request's bill (`+232`): definition names and counts, which
    /// the spawn is charged by ([`Sessions::charge_spawn`]).
    bill: Vec<sw_proto::NamedValue>,
}

/// Up to how many vehicles a spawn makes of a document each is told of in
/// the log at length.
const VERBOSE_SPAWN: usize = 8;

/// More vehicles than this go at once and not one after the other. No build
/// a player means to use has as many bodies that nothing joins.
const MANY: usize = 64;

/// How many of these go at once.
fn at_once(vehicles: usize) -> usize {
    if vehicles > MANY {
        vehicles
    } else {
        1
    }
}

/// What became of reading such a vehicle.
struct Read {
    /// The request's number ([`sw_core::brought`]).
    order: u64,
    packed: Vec<u8>,
    result: Result<crate::prepare::Ready, String>,
    stages: crate::vehicle::Stages,
    /// How long it waited for a thread; `None` when read on the tick.
    waited: Option<std::time::Duration>,
    /// How long the reading took, from beginning to end.
    took: std::time::Duration,
    /// When the tick began with it.
    started: std::time::Instant,
}

/// The research points a new career starts with: what the original told its
/// first player in every new world, whatever its settings (v1.15.33).
pub const STARTING_RESEARCH: u32 = 5;

pub(crate) fn currency_item(money: u32, research: u32) -> PoolItem {
    PoolItem { type_id: 98, body: [money.to_le_bytes(), research.to_le_bytes()].concat() }
}

fn currency_from_body(body: &[u8]) -> Option<(u32, u32)> {
    if body.len() != 8 {
        return None;
    }
    Some((u32::from_le_bytes(body[..4].try_into().ok()?), u32::from_le_bytes(body[4..].try_into().ok()?)))
}

/// The island's `is_purchasable` and `purchase_cost` in its XML definition.
/// Only the opening `<definition ...>` tag is read: the game's tile files
/// are not well-formed XML further down (transforms have attributes named
/// `00`, `02`, ...), so a strict parser refuses most of them, and every
/// island would count as one that cannot be bought.
fn tile_purchase_info(bytes: &[u8]) -> Option<(bool, Option<u32>)> {
    let tag = definition_tag(bytes)?;
    Some((tag_attribute(&tag, "is_purchasable") == Some("true"), tag_attribute(&tag, "purchase_cost").and_then(|cost| cost.parse().ok())))
}

/// The opening tag of a tile's definition.
fn definition_tag(bytes: &[u8]) -> Option<String> {
    let text = String::from_utf8_lossy(&bytes[..bytes.len().min(4096)]);
    let start = text.find("<definition")?;
    Some(text[start..start + text[start..].find('>')?].to_owned())
}

fn tag_attribute<'a>(tag: &'a str, name: &str) -> Option<&'a str> {
    let key = format!(" {name}=\"");
    let at = tag.find(&key)? + key.len();
    Some(&tag[at..at + tag[at..].find('"')?])
}

/// A tile's `sea_floor_height` and `purchase_cost`, -6 and 0 where it has
/// none (`sub_1404C7A90`, 1.15.33).
fn tile_facts(bytes: &[u8]) -> (f32, i32) {
    let Some(tag) = definition_tag(bytes) else { return (-6.0, 0) };
    (
        tag_attribute(&tag, "sea_floor_height").and_then(|v| v.parse().ok()).unwrap_or(-6.0),
        tag_attribute(&tag, "purchase_cost").and_then(|v| v.parse().ok()).unwrap_or(0),
    )
}

#[cfg(test)]
mod tile_purchase_tests {
    #[test]
    fn a_tile_that_is_not_well_formed_xml_still_tells_its_price() {
        let text = br#"<?xml version="1.0" encoding="UTF-8"?>
<definition is_island="true" is_purchasable="true" purchase_cost="220000">
	<meshes><mesh id="m"><transform 00="-0.707107" 02="0.707107"/></mesh></meshes>
</definition>"#;
        assert_eq!(super::tile_purchase_info(text), Some((true, Some(220000))));
        assert_eq!(super::tile_purchase_info(br#"<definition is_island="true">"#), Some((false, None)));
        assert_eq!(super::tile_purchase_info(b"nothing"), None);
        assert_eq!(super::tile_facts(text), (-6.0, 220_000));
        assert_eq!(super::tile_facts(br#"<definition is_island="true" sea_floor_height="-80">"#), (-80.0, 0));
        assert_eq!(super::tile_facts(b"nothing"), (-6.0, 0));
    }
}

/// The ticks of a day of `minutes` (settings+0) as the clock compares them:
/// `(u32)(int)(float)(3600 * minutes)` (`sub_1401CE0E0`, `sub_1401D71C0`).
fn day_ticks_of(minutes: u32) -> u32 {
    (3600i32.wrapping_mul(minutes as i32) as f32) as i32 as u32
}

impl Sessions {
    pub fn new() -> Self {
        Self::default()
    }

    /// Uses the configured starting balance until a restored world supplies event 98.
    pub(crate) fn initialize_currency(&mut self, starting_currency: i32) {
        if !self.currency_initialized {
            self.money = crate::config::starting_money(starting_currency);
            self.research = STARTING_RESEARCH;
            self.currency_initialized = true;
        }
        self.record_currency();
    }

    /// Changes the shared balance and the event late joiners and saves read.
    /// Both are an `i32` the original takes the low 32 bits for, with no
    /// bounds (`sub_140604360`, `sub_1406047D0` of v1.15.33): kept here as
    /// their bits.
    pub(super) fn set_currency(&mut self, money: i64, research: Option<i64>) -> Event {
        self.money = money as u32;
        if let Some(research) = research {
            self.research = research as u32;
        }
        self.currency_initialized = true;
        self.record_currency();
        Event::SetCurrency { dword_10: self.money, dword_14: self.research }
    }

    fn record_currency(&mut self) {
        if let Some(world) = &mut self.world {
            world.replace_or_add_recorded(currency_item(self.money, self.research));
        }
    }

    /// Switches to replaying a recorded session of the original server (see
    /// [`crate::replay`]). Meant to be set before anybody joins.
    pub fn set_replay(&mut self, replay: Replay) {
        self.replay = Some(replay);
    }

    pub fn replay(&self) -> Option<&Replay> {
        self.replay.as_ref()
    }

    /// Gives joining clients this world (see [`crate::world`]). Meant to be
    /// set before anybody joins.
    pub fn set_world(&mut self, world: World) {
        self.game_date = GameDate::from_recorded(world.recorded(88));
        if let Some((money, research)) = world.recorded(98).and_then(currency_from_body) {
            self.money = money;
            self.research = research;
            self.currency_initialized = true;
        }
        self.world = Some(world);
        if self.currency_initialized {
            self.record_currency();
        }
        self.wildlife_from_world();
        self.minerals_from_world();
        self.nature_from_world();
        // The objects a new world is strewn with: none is loaded, the
        // streamer finds them about the players.
        for object in self.world.as_mut().map_or_else(Vec::new, World::take_objects) {
            self.add_away(object);
        }
        self.research_from_world();
        self.make_tiles(None);
    }

    pub fn world(&self) -> Option<&World> {
        self.world.as_ref()
    }

    /// The physics, to look into from a test.
    #[cfg(test)]
    pub(crate) fn physics_ref(&self) -> Option<&crate::physics::Physics> {
        self.physics.as_ref()
    }

    /// The world, to look into or change from a test or a tool.
    pub fn world_mut(&mut self) -> Option<&mut World> {
        self.world.as_mut()
    }

    /// The host's projectiles in flight and impacts waiting, for a test.
    pub fn projectiles(&self) -> &sw_core::projectile::Projectiles {
        &self.projectiles
    }

    /// The physics, to look into from a test or a tool.
    pub fn physics(&self) -> Option<&crate::physics::Physics> {
        self.physics.as_ref()
    }

    /// For a tool replaying a capture: a peer's character made a man or a
    /// woman (`None` leaves it). Its object id once it has one.
    pub fn set_character_male(&mut self, peer: PeerId, male: Option<bool>) -> Option<u32> {
        let object = self.peers.iter_mut().find(|p| p.peer_id == peer)?.character.as_mut()?;
        if let (Body::Character { character, .. }, Some(male)) = (&mut object.body, male) {
            character.visual.is_male = male;
        }
        Some(object.id as u32)
    }

    /// The vehicle files the `?vehicle` command spawns from.
    pub fn set_vehicle_library(&mut self, library: Library) {
        self.library = Some(library);
    }

    /// The game's component definitions.
    pub fn set_definitions(&mut self, catalog: Catalog) {
        self.catalog = Some(catalog);
    }

    /// Reads the vehicles players spawn from workbenches on `threads`
    /// threads of their own (each with a copy of the definitions set so
    /// far), and no longer on the tick. See [`crate::prepare`].
    pub fn prepare_off_tick(&mut self, threads: usize) -> std::io::Result<()> {
        self.preparer = Some(crate::prepare::Preparer::new(threads, self.catalog.as_ref())?);
        Ok(())
    }

    /// The characters that are kept for their players, by account: those of
    /// players who have left and, as they are at this moment, those of the
    /// players in the game. This is what is worth writing down between runs
    /// (see [`crate::save`]). With `despawn_on_leave` nothing is kept, as a
    /// character then goes when its player does.
    pub fn characters_to_keep(&self) -> Vec<(u64, Object)> {
        if self.despawn_on_leave {
            return Vec::new();
        }
        let mut kept = self.departed.clone();
        for p in self.peers.iter().filter(|p| p.state == PeerState::Loaded) {
            if let Some(character) = &p.character {
                kept.retain(|(account, _)| *account != p.account_id);
                kept.push((p.account_id, without_player(character)));
            }
        }
        kept.iter_mut().for_each(|(_, character)| says_its_seat(character, &self.seats, &self.streamer.to_sit));
        kept
    }

    /// What of the world is worth keeping between runs, as it is now; see
    /// [`crate::save::WorldSave::of`]. `None` without a world.
    pub fn world_to_keep(&mut self, config_menu: Option<&[u8]>, leave_out: &[u32]) -> Option<crate::save::WorldSave> {
        self.world.as_mut()?.records_mut().for_each(crate::vehicle::Vehicle::write_lists);
        let world = self.world.as_ref()?;
        let mut save = crate::save::WorldSave::of(world, self.time_of_day, self.time_stands, config_menu, leave_out);
        // The bodies of the vehicles in the world; the others have those
        // they were let go with.
        if let Some(physics) = &self.physics {
            let mut there: sw_core::hash::HashMap<u32, _> = physics.all_bodies_to_keep().collect();
            // Those to be made from their documents again have no state file.
            world.spawned().iter().filter(|v| v.streamed.fresh).for_each(|v| drop(there.remove(&v.id)));
            for vehicle in &mut save.vehicles {
                if let Some((pieces, parts)) = there.remove(&vehicle.id) {
                    vehicle.bodies = Some(crate::streamer::Saved { transform: vehicle.transform, pieces, parts });
                }
            }
        }
        save.weather_clock = Some(self.clock_elapsed());
        save.discovered = self.tiles.as_ref().map_or_else(|| world.discovered_tiles(), crate::tiles::Tiles::discovered);
        // The day's length as the menu left it, and the configuration's.
        save.day_length = world.day_length().map(|now| (self.config_day_length, now));
        // The world's deposits, fish, volcanoes and the oil on the sea as
        // they are now, not as recorded.
        for event in self.nature_now() {
            save.events.retain(|e| e.type_id != event.type_id);
            save.events.push(event);
        }
        // The trees that burnt or fell (the original's `tree_state.bin`),
        // and the forest fires the addons know of. A server without the
        // game's files hands on what it was given, if any did.
        if self.woods.forest.is_empty() {
            let given = world.recorded(62).filter(|body| sw_core::forest::Forest::changed_in(body.get(4..).unwrap_or(&[])));
            save.events.extend(given.map(|body| PoolItem { type_id: 62, body: body.to_vec() }));
        } else {
            save.events.extend(self.trees_now());
            save.forest_fires = self.woods.tracked.fires().to_vec();
        }
        save.addon_world = self.addon_world_to_keep(leave_out);
        save.scene = Some(self.scene_to_keep(world, save.addon_world.as_mut()));
        if let Some(now) = self.begun.as_ref().and_then(|b| b.item(self.clock_went)) {
            save.events.retain(|e| e.type_id != now.type_id);
            save.events.push(now);
        }
        // The drill rods, those let go too.
        save.rods = self
            .objects_there()
            .filter_map(|o| if let Body::Drill { segments } = o.body { Some(crate::save::SavedRod { transform: o.transform, segments }) } else { None })
            .collect();
        if let Some(scene) = &mut save.scene {
            // Without a physics they are as they were kept before.
            scene.ropes = self.physics.as_ref().map_or_else(|| self.kept_ropes.clone(), |p| p.ropes_to_keep(world.records(), leave_out));
        }
        Some(save)
    }

    /// The session's objects, loaded or not.
    fn objects_there(&self) -> impl Iterator<Item = &Object> {
        self.loose.iter().chain(self.streamer.loading.iter().flat_map(|p| &p.objects)).chain(self.streamer.away.iter())
    }

    /// Every object of the world but the players' characters and the drill
    /// rods, loaded or not, and the counters.
    fn scene_to_keep(&self, world: &World, addons: Option<&mut crate::save::AddonWorld>) -> crate::save::Scene {
        let (vehicle_counter, group_counter, next_object_id) = world.counters();
        let recorded = world.recorded_objects().into_iter().map(|(mut o, at)| {
            o.transform[12..15].copy_from_slice(&at);
            o
        });
        let objects = recorded
            .chain(self.objects_there().cloned())
            .filter(|o| !o.is_discard && !matches!(o.body, Body::Drill { .. }))
            .collect();
        let (names, bare) = addons.map_or_else(Default::default, |a| (std::mem::take(&mut a.object_names), std::mem::take(&mut a.bare)));
        crate::save::Scene { vehicle_counter, group_counter, next_object_id, objects, names, ghosts: world.ghosts(), bare, unread: 0, ropes: None }
    }

    /// Puts the drill rods kept from an earlier run back into the world, at
    /// rest where they lay, each an object of type 73 with a new id. As the
    /// other objects of a save they are not loaded: the streamer loads them
    /// with the rig that holds them. Returns how many were put back.
    pub fn restore_rods(&mut self, rods: &[crate::save::SavedRod]) -> usize {
        for rod in rods {
            let Some(world) = self.world.as_mut() else { return 0 };
            let id = world.new_object_id();
            self.add_away(Object { lifespan: 0, ..Object::new(id, Body::Drill { segments: rod.segments }, rod.transform) });
        }
        rods.len()
    }

    /// The ropes, nets and sails kept from an earlier run, which
    /// [`Sessions::set_physics`] puts back: before it.
    pub fn keep_ropes(&mut self, ropes: Option<crate::save::KeptRopes>) {
        self.kept_ropes = ropes;
    }

    /// Whether the time of day stands, as a save had it.
    pub fn set_time_stands(&mut self, stands: bool) {
        self.time_stands = stands;
    }

    #[cfg(test)]
    pub(crate) fn seats(&self) -> &crate::seat::Seats {
        &self.seats
    }

    /// The weather's clock as a save had it: it goes on from there
    /// (the original's `game_data@weather`, `sub_140205E90`).
    pub fn set_weather_clock(&mut self, elapsed: u32) {
        self.slept = elapsed.wrapping_sub(self.network_tick);
    }

    /// The configuration's `override_time` / `override_weather` /
    /// `override_wind` on a world that starts: as if the host had set them
    /// in the menu, so who joins is told the same (a wish for
    /// his servers: noon that stands, no rain or fog, no wind). Overridden
    /// weather keeps the recorded world's sliders otherwise, which are not
    /// calm. After [`Sessions::set_game`].
    pub fn apply_config_overrides(&mut self, time: bool, weather: bool, wind: bool) {
        if time && self.day_ticks > 0 {
            self.menu_from(None, 30, &(self.day_ticks / 2).to_le_bytes());
            self.menu_from(None, 50, &[0]);
        }
        // The weather and the wind stop stepping (the menu's "override"
        // switches, requests 44 and 74): the recorded world has the weather
        // stepping, and a client that is told so makes its own fog and rain
        // whatever the sliders say.
        if weather {
            self.menu_from(None, 44, &[0]);
        }
        if wind {
            self.menu_from(None, 74, &[0]);
        }
        if weather || wind {
            let now = self.sky.event_90();
            let at = |i: usize| f32::from_le_bytes(now[i * 4..i * 4 + 4].try_into().expect("4"));
            let (rain, fog) = if weather { (0.0f32, 0.0f32) } else { (at(0), at(1)) };
            let breeze = if wind { 0.0f32 } else { at(2) };
            let body: Vec<u8> = [rain, fog, breeze].iter().flat_map(|v| v.to_le_bytes()).collect();
            self.menu_from(None, 42, &body);
        }
        let text = format!(
            "config: time of day {} (stands: {}), weather overridden: {weather}, wind overridden: {wind}",
            self.time_of_day, self.time_stands
        );
        self.info(text);
    }

    pub(crate) fn game_date(&self) -> (i32, i32, i32) {
        (self.game_date.day, self.game_date.month, self.game_date.year)
    }

    /// The save an admin or an addon has asked for (`?save`) since the last
    /// call: the configuration's own, or one of that name.
    pub fn take_save_request(&mut self) -> Option<Option<String>> {
        self.save_asked.take()
    }

    /// The peers addons kicked or banned since the last call, for the
    /// connection layer to disconnect.
    pub fn take_kicks(&mut self) -> Vec<PeerId> {
        std::mem::take(&mut self.kicks)
    }

    /// The peers to be sent the mods' files (message 15).
    pub fn take_mod_requests(&mut self) -> Vec<PeerId> {
        std::mem::take(&mut self.mod_requests)
    }

    /// What the addons changed of the configuration's account lists since
    /// the last call.
    pub fn take_access_changes(&mut self) -> Vec<AccessChange> {
        std::mem::take(&mut self.access_changes)
    }

    /// Puts characters kept from an earlier run into the world, standing
    /// where they were left, for their players to come back to. They get
    /// new object ids: the ones they had mean nothing to this run. Meant to
    /// be called once, after the world is set and before anybody joins;
    /// does nothing without a world. Returns how many were taken.
    pub fn restore_characters(&mut self, characters: Vec<(u64, Object)>) -> usize {
        let Some(world) = self.world.as_mut() else { return 0 };
        for (account, mut character) in characters {
            if self.departed.iter().any(|(kept, _)| *kept == account) {
                continue;
            }
            character.id = world.new_object_id();
            // Who sat somewhere sits there again once the vehicle is loaded.
            if matches!(&character.body, Body::Character { vitals, .. } if vitals.attach.vehicle_seat.is_attached) {
                self.streamer.to_sit.push(character.id as u32);
            }
            self.departed.push((account, without_player(&character)));
        }
        self.departed.len()
    }

    /// Adds a player that is not a client to the world (see [`Ghost`]).
    /// Does nothing without a world.
    pub fn add_ghost(&mut self, around: Option<[f64; 3]>) {
        if let Some(world) = self.world.as_mut() {
            let character = world.new_character(GHOST_PEER, 76561197960265729, GHOST_NAME);
            self.ghost = Some(Ghost { character, around, holds: None, present: false, left_standing: false });
        }
    }

    /// The setting `day_length` (settings+0, minutes) is `minutes` from
    /// now on: what the host's own peer does with event 139
    /// `set_daylight_hours` (`sub_1406A2AD0` case 0x8C, 1.15.27: `*(u32
    /// *)sub_1401B2F40() = value; sub_1404EA920(sky)`, unclamped) and Lua
    /// `setGameSetting("day_length")` at once (`sub_1404B8230`). A day is
    /// then `(u32)(int)(float)(3600 * minutes)` ticks for the clock, which
    /// wraps the time of day into it a day at a time (`sub_1401CE0E0`),
    /// for request 49 (`sub_1401CE2D0`), the sensors and the weather's
    /// season and daylight terms (`sub_1401D71C0`); the handshake reply
    /// carries it to who joins later (settings blob, offset 20) and the
    /// save keeps it. Without this the server kept its 30 minutes while
    /// the clients had the new length: every time of day it told them
    /// (requests 49 and 31) was then more than their day, and their clocks
    /// ran it down a day at a time, moving their dates - and with them the
    /// season of the weather's temperature - by up to 29 days each time.
    pub(crate) fn set_day_length(&mut self, minutes: u32) {
        self.day_ticks = day_ticks_of(minutes);
        if let Some(world) = &mut self.world {
            world.set_day_length(minutes);
        }
        if let Some(addons) = &mut self.addons {
            addons.set_day_length(minutes);
        }
    }

    fn advance_game_clock(&mut self) {
        // The host's peer reads the last tick's events (`sub_1406A1D40`)
        // before this tick's world step: that it is before, not after, is
        // inferred from the loop's order, not read.
        if let Some(minutes) = self.day_length_asked.take() {
            self.set_day_length(minutes);
        }
        // `sub_140220650`: the clock goes on by its rate, the time of day
        // only when it does not stand.
        let rate = self.clock_rate();
        self.clock_went = rate;
        self.slept = self.slept.wrapping_add(rate - 1);
        if self.day_ticks == 0 {
            return;
        }
        if !self.time_stands {
            self.time_of_day = self.time_of_day.wrapping_add(rate);
        }
        let before = self.game_date;
        while self.time_of_day > self.day_ticks {
            self.time_of_day = self.time_of_day.wrapping_sub(self.day_ticks);
            self.game_date.day = self.game_date.day.wrapping_add(1);
        }
        self.game_date.normalize();
        if self.game_date != before {
            if let Some(world) = &mut self.world {
                world.replace_recorded(self.game_date.to_item());
            }
        }
    }

    /// One tick of the weather and the sea (crate::weather): who is in
    /// the game is told of the waves' wind when it changed (event 138),
    /// and who joins later is given it with the world. UNVERIFIED: the
    /// elapsed ticks of the weather's clock are the network tick (and what
    /// the clock ran ahead of it while everybody slept).
    fn weather_step(&mut self, tick: u32) {
        let clock = sw_core::weather::Clock {
            elapsed: self.clock_elapsed(),
            day_tick: self.time_of_day,
            day_ticks: self.day_ticks,
            month: self.game_date.month as u32,
            seed: self.world.as_ref().map_or(0, World::seed),
        };
        // Each body's wind, first in the world step (`sub_1404F34E0` ->
        // `sub_1403CBAE0`, before the weather's tick and the tornadoes'
        // moves): the weather as the last tick left it, sampled at each
        // body (`sw_core::space::Space::set_weather`).
        if let Some(physics) = &mut self.physics {
            physics.set_weather(Some(&self.sky.weather));
        }
        // The clouds, the flash and the lightning come before the
        // weather's own tick in the world step (0x1404F3E..: `sub_1401DD760`,
        // the flash, `sub_1404EB4A0`; `sub_1401D71C0` at 0x1404F44FD).
        self.sky_step();
        let told = self.sky.tick(clock, tick);
        // The tornadoes move with the weather, before the sea's tick
        // (`sub_1401D71C0`, then `sub_1401D37D0`); the sea's special wave
        // learns the depth under it.
        self.tornado_step(tick);
        self.special_step();
        if let Some(physics) = &mut self.physics {
            physics.sea_step(self.sky.wave_params(), tick);
        }
        self.forest_step();
        // The explosions' shells (`sub_14049E060`, 0x1404F46E7, after the
        // sea's tick), then the meteors fly on (0x1404F5218..): what a
        // meteor's fall or `spawnExplosion` makes is worked from the next
        // tick, as the host's own peer takes event 114 / 117 after the
        // world step.
        self.blast_step();
        // The fire manager (0x1404F4936), between the explosions and the
        // meteors.
        self.world_fire_step();
        self.meteor_step();
        // The volcanoes and the oil on the sea (0x140547AD0, 1.15.33).
        self.nature_step();
        if let Some(params) = told {
            let item = PoolItem { type_id: 138, body: params.iter().flat_map(|v| v.to_le_bytes()).collect() };
            self.tell_everyone_item(&item);
            if let Some(world) = &mut self.world {
                world.replace_recorded(item);
            }
        }
    }

    /// One tick of the ghost: it comes or goes when its time is up, and
    /// otherwise walks on. Those in the game are told what they would be
    /// told of a real player doing the same.
    fn ghost_step(&mut self) {
        let (Some(world), Some(ghost)) = (&self.world, &mut self.ghost) else { return };
        let phase = self.network_tick % GHOST_CYCLE_TICKS;
        let lap = (self.network_tick % GHOST_LAP_TICKS) as f64 / GHOST_LAP_TICKS as f64;
        let angle = GHOST_START_ANGLE + lap * std::f64::consts::TAU;
        let [x, y, z] = ghost.around.unwrap_or_else(|| world.spawn_position());
        ghost.character.transform[12..15].copy_from_slice(&[x + 2.0 * angle.cos(), y, z + 2.0 * angle.sin()]);
        // It looks where it walks: a yaw of nought is +z, a quarter turn +x.
        let look = [(-angle.sin()).atan2(angle.cos()) as f32, 0.0];
        if let Body::Character { character, .. } = &mut ghost.character.body {
            character.orientation = look;
        }

        let due = phase < GHOST_PRESENT_TICKS;
        let (mut events, mut message) = (Vec::new(), None);
        if due && !ghost.present {
            ghost.present = true;
            ghost.left_standing = false;
            events.push(Event::PlayerConnected {
                peer_id: GHOST_PEER,
                name: GHOST_NAME.to_vec(),
                flag_28: false,
                is_admin: false,
                is_auth: false,
            });
            events.push(Event::AddHudNotification {
                title: b"Player Joined".to_vec(),
                text: [GHOST_NAME, b" has joined the game"].concat(),
                kind: 5,
            });
            events.extend(world::spawn_player(&PlayerCharacter { peer_id: GHOST_PEER, character: &ghost.character }));
        } else if !due && ghost.present {
            // As a player's leaving: the character stays unless the setting
            // takes it out.
            ghost.present = false;
            ghost.left_standing = !self.despawn_on_leave;
            events.push(Event::PlayerDisconnected { peer_id: GHOST_PEER });
            if self.despawn_on_leave {
                events.push(Event::RemoveObject { object_id: ghost.character.id as u32 });
            }
            message = Some(Message::PlayerDisconnected { peer_id: GHOST_PEER, reason: REASON_CONNECTION_LOST });
        } else if ghost.present && phase % GHOST_LAP_TICKS == GHOST_LAP_TICKS / 2 {
            events.push(Event::ChatMessage { text: b"hello".to_vec(), sender: GHOST_NAME.to_vec() });
        }
        // Its look, as a player's client tells it with request 102 (the
        // walking stick, then the look): the clients hold what it carries
        // before it by that.
        let turned = (ghost.present && self.network_tick % GHOST_LOOKS == 0)
            .then(|| [0.0, 0.0, look[0], look[1]].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>())
            .and_then(|body| relay::event(crate::seat::SET_INPUT_MOVE, GHOST_PEER, Some(ghost.character.id as u32), &body));
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            for event in &events {
                send_event(p, event, &mut self.log);
            }
            p.queue.extend(message.clone());
        }
        if let Some((item, _)) = turned {
            self.tell_everyone_item(&item);
        }
        self.ghost_hands();
    }

    /// What the ghost's hands do in each lap: they take the nearest loose
    /// object in reach, or a person who lies there, and most of a lap later
    /// throw it, charged for a second. With nothing to take, whoever stands
    /// nearest is asked to follow, or to stay. By the requests a player's
    /// client would send.
    fn ghost_hands(&mut self) {
        let Some(ghost) = self.ghost.as_ref().filter(|g| g.present) else { return };
        let (character, at, holds) = (ghost.character.id as u32, ghost.character.position(), ghost.holds);
        let pair = |other: u32| -> Vec<u8> { [character, other].iter().flat_map(|v| v.to_le_bytes()).collect() };
        let carry = |object: u32, take: bool| [pair(object), vec![u8::from(take)], vec![0; 12]].concat();
        let (type_id, body, held) = match (self.network_tick % GHOST_LAP_TICKS, holds) {
            (GHOST_TAKES, None) => {
                let far = |o: &Object| (0..3).map(|k| (o.position()[k] - at[k]).powi(2)).sum::<f64>();
                let person = |o: &Object, lies: bool| matches!(&o.body, Body::Character { vitals, .. } if (vitals.health <= 0.0) == lies);
                let nearest = |wanted: &dyn Fn(&Object) -> bool| {
                    let near = self.loose.iter().filter(|o| far(o) < GHOST_REACH * GHOST_REACH && wanted(o));
                    near.min_by(|a, b| far(a).total_cmp(&far(b))).map(|o| o.id as u32)
                };
                if let Some(one) = nearest(&|o| person(o, true)) {
                    (19, pair(one), Some(one))
                } else if let Some(object) = nearest(&crate::physics::has_movable) {
                    (6, carry(object, true), Some(object))
                } else if let Some(one) = nearest(&|o| person(o, false)) {
                    (20, pair(one), None)
                } else {
                    return;
                }
            }
            (GHOST_CHARGES, Some(_)) => (8, vec![1], holds),
            (GHOST_THROWS, Some(object)) => (6, carry(object, false), None),
            _ => return,
        };
        self.ghost.as_mut().expect("the ghost").holds = held;
        if let Some((item, _)) = relay::event(type_id, GHOST_PEER, Some(character), &body) {
            self.tell_everyone_item(&item);
        }
        match type_id {
            6 => {
                self.carry_request(&body);
                self.company_request(6, &body);
            }
            8 => {
                if let Some(physics) = self.physics.as_mut() {
                    physics.set_throwing(character, true);
                }
            }
            _ => {
                self.company_request(type_id, &body);
            }
        }
    }

    /// Peers that completed the handshake.
    pub fn peers(&self) -> &[Peer] {
        &self.peers
    }

    pub fn peer(&self, peer_id: PeerId) -> Option<&Peer> {
        self.peers.iter().find(|p| p.peer_id == peer_id)
    }

    pub fn network_tick(&self) -> u32 {
        self.network_tick
    }

    /// Takes the log entries produced since the last call.
    pub fn take_log(&mut self) -> Vec<Entry> {
        self.log.take()
    }

    fn peer_index(&self, peer_id: PeerId) -> Option<usize> {
        self.peers.iter().position(|p| p.peer_id == peer_id)
    }

    /// What the host queued as its own peer's requests in the last tick
    /// (`sub_1401686F0(game+840664+832, ..)`, e.g. `server.setSeated`):
    /// the original's net tick takes them in as requests before its scene
    /// tick (`sub_1406AC6E0` -> `sub_1406A2AD0`), so a tick after they were
    /// asked, before the addons' next `onTick`. Request 12 sits the
    /// character (`onPlayerSit` from there, `sub_1405F5EF0` ->
    /// `sub_1405E2C30`) and is told as event 20 from peer 0.
    fn host_requests(&mut self) {
        for (type_id, body) in std::mem::take(&mut self.host_queue) {
            if matches!(type_id, KILLED | REVIVED) {
                self.killed_or_revived(u32::from_le_bytes([body[0], body[1], body[2], body[3]]), type_id == KILLED);
                continue;
            }
            match type_id {
                crate::seat::ATTACH_TO_SEAT => self.seat_request(type_id, None, &body),
                gunman::SLOT | gunman::RELOAD => self.npc_gun_told(type_id, &body),
                _ => {}
            }
            if let Some((item, _)) = crate::relay::event(type_id, 0, None, &body) {
                self.tell_everyone_item(&item);
            }
        }
    }

    fn info(&mut self, text: String) {
        self.log.push(Entry::new(Level::Info, text));
    }

    fn warn(&mut self, text: String) {
        self.log.push(Entry::new(Level::Warn, text));
    }

    /// Starts a network tick: advances the counter and opens this tick's
    /// update for every loaded peer. `now_ms` is a monotonic clock, `delta_ms`
    /// the time since the previous tick; the original caps it at 100.
    pub fn begin_tick(&mut self, now_ms: u64, delta_ms: u32) {
        // A tick that was not ended (`end_tick`) is finished first.
        self.after_step();
        self.network_tick = self.network_tick.wrapping_add(1);
        self.delta_ms = delta_ms.min(100);
        self.now_ms = now_ms;
        self.log.at(now_ms);
        self.patience.begin_tick();
        // The server's own peer gets this tick's update looped back and
        // stamps it (`sub_1406A1D40` from the net tick, 0x1406ACCE9).
        self.tick_rate.stamp(now_ms as u32);
        let (tick, delta_ms) = (self.network_tick, self.delta_ms);
        for p in &mut self.peers {
            // A client that is still loading sends nothing for as long as
            // that takes, about ten seconds.
            if p.state != PeerState::Loaded {
                continue;
            }
            p.hold_off_ticks = p.hold_off_ticks.saturating_sub(1);
            // One that has loaded sends something every frame, so a few
            // seconds of nothing means it froze, crashed or lost its
            // connection.
            if !p.silent && now_ms.saturating_sub(p.last_packet_ms) > SILENCE_MS {
                p.silent = true;
                self.log.push(Entry::new(
                    Level::Warn,
                    format!("{} went silent: nothing received for {} s", p.label(), SILENCE_MS / 1000),
                ));
            }
            match &self.replay {
                Some(replay) if p.cursor.is_some() => replay_step(replay, p, delta_ms, self.trace, &mut self.log),
                _ => {
                    p.update_at = Some(p.queue.len());
                    p.queue.push(Message::Update(Update { tick, delta_ms, events: Pool::default() }));
                }
            }
        }
        self.host_requests();
        self.update_views();
        self.advance_game_clock();
        self.take_in_prepared();
        self.ghost_step();
        self.weather_step(tick);
        self.research_step();
        self.age_loose_items();
        if let Some(world) = self.world.as_mut() {
            world.step_vehicles(tick);
        }
        // The order of the original's tick (`reference/notes/drive_chain.md`,
        // 0.1): what the seated players hold goes into their seats; the
        // logic of every vehicle runs, after what the players did, and
        // the parts that drive push on their vehicles; then the world
        // moves. Who follows a vehicle's state is told what changed in it.
        self.feed_seats();
        self.drive_npcs();
        // What the vehicles' sensors are told of the time and of where
        // the players are (`crate::sensing`): each peer's `+64`.
        if let Some(physics) = &mut self.physics {
            let board = physics.board_mut();
            board.weather.clone_from(&self.sky.weather);
            // The settings the parts read in their ticks, as the world tells
            // them to its clients (`read_drive_logic.md` 3.15).
            if let Some(settings) = self.world.as_ref().and_then(|w| w.settings()) {
                board.rules = sw_core::drive::Rules {
                    infinite_fuel: settings.infinite_fuel,
                    engine_overheating: settings.engine_overheating,
                    vehicle_damage: settings.vehicle_damage,
                    space_dlc: self.space_dlc,
                };
            }
            board.slept = self.slept;
            board.asleep = self.everyone_sleeps;
            board.clock.time_of_day = self.time_of_day;
            board.clock.day_ticks = self.day_ticks;
            board.people.clear();
            let loaded = self.peers.iter().filter(|p| p.state == PeerState::Loaded);
            board.people.extend(loaded.filter_map(Peer::view_or_character));
            board.said.talking = self.peers.iter().any(|p| p.talking);
            board.unloaded.clear();
            if let Some(world) = self.world.as_ref().filter(|w| w.spawned().iter().any(|v| v.logic.as_ref().is_some_and(|l| l.sonars() || l.radars()))) {
                board.unloaded.extend(world.unloaded().iter().filter(|v| v.streamed.loading.is_none() && !v.definition.is_static).map(crate::vehicle::Vehicle::as_unloaded));
            }
            // What the fish finders ask of the world's fish.
            board.fish.clear();
            board.fish.extend(self.wildlife.fish.iter().map(|f| (f.id, f.position())));
            // The chaff clouds the advanced radars see.
            board.chaff.clear();
            board.chaff.extend_from_slice(&self.world_fires.chaff);
            // The world's fires, for the parts that read the temperature.
            board.hazards.arid = self.arid_dlc;
            board.hazards.flames.clear();
            let burning = self.world_fires.fires.iter().filter(|f| f.burns());
            board.hazards.flames.extend(burning.map(|f| sw_core::hazards::Flame { at: f.position, size: f.size, magnitude: f.magnitude }));
            board.hazards.halls.clear();
            board.hazards.halls.extend(self.tiles.iter().flat_map(crate::tiles::Tiles::halls));
        }
        // The tiles' doors move, and what hangs on them in the physics.
        self.tiles_step();
        // The game's `infinite_batteries`, which every part reads in its
        // tick (settings +0x33, `logic_buttons.md` 5), or the admin's
        // `--free-power` / `?power`.
        let weapon_dlc_enabled = self.weapon_dlc_enabled;
        if let Some((world, settings)) = self.world.as_mut().and_then(|w| w.settings().map(|s| (w, s))) {
            let infinite = sw_core::drive::power::FREE_POWER.load(std::sync::atomic::Ordering::Relaxed) || settings.infinite_batteries;
            for logic in world.spawned_mut().iter_mut().filter_map(|v| v.logic.as_mut()) {
                logic.set_infinite_batteries(infinite);
                logic.set_infinite_ammo(settings.infinite_ammo);
                logic.set_weapon_fire_gates(settings.ceasefire, weapon_dlc_enabled);
                logic.set_weapon_host(true);
            }
        }
        let nowhere = None::<(&sw_core::drive::BodyFrame, &sw_core::drive::Nowhere)>;
        if let Some(physics) = self.physics.as_mut() {
            // The flares and the fires that smoke, and every 16th tick, when
            // the parts look at the temperature, the burning trees.
            let mut smokes = std::mem::take(&mut physics.board_mut().hazards.smokes);
            smokes.clear();
            smokes.extend_from_slice(physics.smokes());
            smokes.extend(self.world_fires.fires.iter().filter(|f| f.smokes()).map(|f| sw_core::hazards::Smoke { at: f.position, strength: sw_core::world_fire::SMOKE }));
            let board = physics.board_mut();
            board.hazards.smokes = smokes;
            board.hazards.groves.clear();
            if tick.wrapping_add(self.slept) & 0xF == 0 {
                board.hazards.groves.extend(self.woods.forest.groves());
            }
            std::mem::swap(&mut physics.oil, &mut self.oil);
            physics.board_mut().spill = std::mem::take(&mut self.oil_spill);
            std::mem::swap(&mut physics.board_mut().hazards.contamination, &mut self.contamination);
        }
        let mut changes: Vec<(Vec<u16>, Event)> = match (&mut self.physics, &mut self.world) {
            (Some(physics), Some(world)) => physics.tick_logic(world.spawned_mut(), tick),
            (None, Some(world)) => world.spawned_mut().iter_mut().flat_map(|v| v.tick_logic(tick, nowhere, false)).collect(),
            _ => Vec::new(),
        };
        if let Some(world) = &mut self.world {
            let mut players = None;
            for vehicle in world.spawned_mut().iter_mut().filter(|v| v.logic.as_ref().is_some_and(|l| l.has_lua_parts())) {
                let players = players.get_or_insert_with(|| self.peers.iter().filter(|p| p.state == PeerState::Loaded).map(|p| p.peer_id).collect::<Vec<_>>());
                changes.extend(vehicle.script_errors(players));
            }
        }
        // Each vehicle a radar reported is an event 148
        // `activate_radar_detector` to every peer (`sub_14015D0E0` in the
        // loops over `srv+448` of `sub_1402CCBE0` and of `sub_1402D7680`
        // case 0x32): the players' copies of its radar detectors go on as
        // the server's do (whose own peer's copy, the board's, they go by
        // next tick).
        let mut reports = self.physics.as_mut().map(|p| p.board_mut().take_reports()).unwrap_or_default();
        // Not the original's: a vehicle several radars report is told once
        // a tick (the event only turns its detectors on for the tick), and
        // `SW_RADAR_DETECTOR_EVENTS=0` tells none (a switch to see what the
        // events cost the clients).
        reports.sort_unstable();
        reports.dedup();
        // Nor for a vehicle without a radar detector: its copies would look
        // it up and find nothing to turn on.
        if let Some(world) = &self.world {
            reports.retain(|id| world.spawned().iter().find(|v| v.id == *id).and_then(|v| v.logic.as_ref()).is_some_and(|l| l.has_radar_detector()));
        }
        if radar_detector_events() {
            for vehicle in reports {
                self.tell_everyone_item(&PoolItem { type_id: 148, body: vehicle.to_le_bytes().to_vec() });
            }
        }
        // The bodies' drops fly in each body's tick, then its fires; what
        // the drops met is put out after all bodies (v1.15.33
        // `sub_1404AC420`).
        let sprayed = self.spray_step();
        self.fire_step();
        self.put_out_met(&sprayed);
        // The players' characters: those in the game have bodies, moved
        // toward where their clients last said they are
        // (`physics::characters`, `sub_1405DB6B0`).
        if let (Some(physics), Some(world)) = (&mut self.physics, &self.world) {
            let seats = &self.seats;
            let players = self.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| Some((p.character.as_ref()?, p.radio.remote_in_use())));
            let ghost = self.ghost.iter().filter(|g| g.present).map(|g| (&g.character, false));
            // After them those of the objects near that are characters:
            // addons' and missions', which the server moves.
            let npcs = self.loose.iter().filter(|o| matches!(o.body, Body::Character { .. }));
            let live: Vec<crate::physics::CharacterLive> = players
                .chain(ghost)
                .map(|(c, remote)| (c, remote, false))
                .chain(npcs.map(|c| (c, false, true)))
                .map(|(c, remote, npc)| {
                    let (male, look, dead, outfit) = match &c.body {
                        Body::Character { character, vitals } => (character.visual.is_male, character.orientation, vitals.health <= 0.0, character.visual.special_outfit_mesh),
                        _ => (true, [0.0; 2], false, 0),
                    };
                    let id = c.id as u32;
                    let keys = seats.block(id).map_or_else(Default::default, |b| crate::physics::CharacterKeys { buttons: b.buttons[0], stick: b.stick, analog: b.analog, taken: remote });
                    crate::physics::CharacterLive { id, position: c.position(), male, look, seated: seats.seat_of(id).is_some(), dead, keys, outfit, npc }
                })
                .collect();
            physics.keep_characters(&live);
            physics.move_characters(world.spawned());
        }
        self.npc_pass(tick);
        if let Some(physics) = &mut self.physics {
            physics.keep_animals(&self.loose);
            physics.animals_tick(self.world.as_ref().map_or(&[][..], |w| w.spawned()), tick);
        }
        self.animal_pass();
        self.creature_pass(tick);
        if let (Some(physics), Some(world)) = (&mut self.physics, &self.world) {
            // The host's loose objects: bodies for those that have them, and
            // the water on them (`physics::movables`).
            physics.keep_movables(&self.loose);
            physics.keep_rods(&self.loose);
            physics.hold_bombs(&mut self.loose, world.spawned());
        }
        self.angling_tick();
        if let Some(physics) = &mut self.physics {
            physics.movables_tick(self.world.as_ref().map_or(&[][..], |w| w.spawned()));
            // The trees near the vehicles are solid, the fallen ones lie.
            physics.keep_trees(&mut self.woods.forest);
        }
        self.handheld_radios();
        self.gather_voices();
        self.flares_step();
        self.hands_step();
        // What the characters hold (v1.15.33 `sub_14063F630`).
        self.hand_spray_step();
        self.locators_step();
        // The world's step starts here, the end of the original's scene tick
        // (`physics_overview.md` 1.4 (c)): under Bullet on its own thread,
        // while the requests that came in and the addons' `onTick` are
        // worked through (which the original also does before it waits for
        // the step at the start of its next scene tick, (a)). The rest of
        // this tick - where the step left the vehicles, message 18, what
        // follows from them - is [`Sessions::after_step`], from `end_tick`
        // once the addons have run. Whatever touches the world in between
        // waits for the step to land first.
        if let (Some(physics), Some(world)) = (&mut self.physics, &mut self.world) {
            physics.step_launch(world.spawned_mut(), tick);
        }
        if let Some(physics) = self.physics.as_mut() {
            std::mem::swap(&mut physics.oil, &mut self.oil);
            self.oil_spill = physics.board_mut().give_back_spill();
            std::mem::swap(&mut physics.board_mut().hazards.contamination, &mut self.contamination);
        }
        self.stepping = Some(Stepping { tick, changes });
    }

    /// The second half of the world's tick, after the step
    /// ([`Sessions::begin_tick`]): the step waited for, the vehicles where
    /// it left them, and everything that follows from that. Nothing when
    /// it was done already.
    fn after_step(&mut self) {
        let Some(Stepping { tick, changes }) = self.stepping.take() else { return };
        let mut moved: Vec<Event> = Vec::new();
        if let (Some(physics), Some(world)) = (&mut self.physics, &mut self.world) {
            // Its own message 18 are for the comparisons: the players are
            // told by `tell_motion`, each on his own.
            let stepped = physics.step_finish(world.spawned_mut());
            moved.extend(stepped.into_iter().filter(|e| !matches!(e, Event::SetVehicleBodyMotionState { .. })));
        }
        self.npcs_moved();
        self.animals_moved();
        self.creatures_moved();
        self.noises.age();
        // The loose objects are where their bodies went, at their speed
        // (v1.15.33 `sub_14049BFF0`: `+16`, `+1296`); a rock's is held
        // against its last one first ([`Sessions::rocks_step`]).
        if let Some(physics) = &self.physics {
            for object in &mut self.loose {
                if let Some((transform, velocity, _)) = physics.movable_state(object.id as u32) {
                    object.transform = transform;
                    if object.kind() != sw_core::volcano::ROCK {
                        object.movable_velocity = velocity;
                    }
                }
            }
        }
        self.trees_stepped();
        self.place_new_ground();
        self.collision_damage();
        // The drills against the world's deposits, after the physics step
        // (`sub_1405BF0C0` -> `sub_1405E73A0`), and their regrowth.
        self.mineral_tick();
        // The drill rods: what the oil rigs asked of the server, and where
        // the rods are now (`session::rods`).
        self.rod_tick();
        self.grenades_step();
        self.chaff_step();
        self.rocks_step();
        self.weapons_step();
        self.flush_damaged();
        self.own_peer_requests();
        for event in &moved {
            self.tell_everyone(event);
        }
        self.tell_motion(tick);
        self.tell_objects_motion(tick);
        // What the lobster pots did (`session::fish`).
        let catches: Vec<(u32, sw_core::logic::misc::Catch)> = changes
            .iter()
            .filter_map(|(_, event)| match event {
                Event::GenerateFish { vehicle_id, body_id, voxel, kind, .. } => {
                    Some((*vehicle_id, sw_core::logic::misc::Catch::Caught { body: *body_id, voxel: *voxel, kind: *kind }))
                }
                Event::SpawnFish { dword_10, position, direction, .. } => {
                    Some((0, sw_core::logic::misc::Catch::Released { kind: *dword_10, at: *position, heading: *direction }))
                }
                _ => None,
            })
            .collect();
        self.lobster_catches(catches);
        self.fish_tick(tick);
        for (following, event) in &changes {
            if matches!(event, Event::GenerateFish { .. } | Event::SpawnFish { .. }) {
                continue;
            }
            if matches!(event, Event::SetVehicleHopperLevel { .. } | Event::UpdateTransponderLocator { .. }) {
                // sub_14031F410 case 8 appends each recipe's level reports
                // to every connected peer's event queue without a vehicle
                // relevance or distance filter; a transponder locator its
                // pulses (v1.15.33 `sub_140330A60`).
                self.tell_everyone(event);
            } else {
                for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some() && following.contains(&p.peer_id)) {
                    send_event(p, event, &mut self.log);
                }
            }
        }
        // What the steam parts asked of the world (a funnel's pieces), and
        // what the hoppers take in.
        self.steam_requests();
        self.hopper_intake();
        // The vehicle manager (`sub_1404DF200`): which vehicles are loaded
        // and let go (`session::streamer`), then its scheduler.
        self.streamer_step(tick);
        self.tell_sparsely(tick);
        self.physics_notes();
        if tick % MAP_PERIOD_TICKS == 0 {
            let places = tick % (6 * MAP_PERIOD_TICKS) == 0;
            if places {
                self.sync_map_zones();
            }
            self.sync_map(places);
        }
    }

    /// Message 18 to each player in the game: where the vehicles are that
    /// are due for him, by the way they move and their distance
    /// ([`crate::motion`]). It goes behind the tick's update.
    fn tell_motion(&mut self, tick: u32) {
        let live = crate::motion::LIVE_VIDEO.load(std::sync::atomic::Ordering::Relaxed);
        let Some(world) = self.world.as_mut() else { return };
        let (indices, players): (Vec<usize>, Vec<(u16, [f64; 3])>) = self
            .peers
            .iter()
            .enumerate()
            .filter(|(_, p)| p.state == PeerState::Loaded && p.update_at.is_some())
            .map(|(i, p)| (i, (p.peer_id, p.view_or_character().unwrap_or([0.0; 3]))))
            .unzip();
        let (vehicles, recorded) = world.told_vehicles();
        // Where those are that the physics has not stepped yet, or does not
        // move: as they are put, or on the test circle.
        let put: Vec<Option<crate::motion::Poses>> = vehicles
            .iter()
            .map(|v| {
                (v.circles.is_some() || v.last_poses.is_none())
                    .then(|| crate::motion::Poses { fast: v.circles.is_some(), ..v.motion_poses(v.definition.moving_parts, &[]) })
            })
            .collect();
        let mut candidates: Vec<crate::motion::Candidate> = recorded
            .iter_mut()
            .map(|m| crate::motion::Candidate { vehicle_id: m.vehicle_id, poses: &m.poses, records: &mut m.told })
            .collect();
        candidates.extend(vehicles.iter_mut().zip(&put).filter_map(|(v, put)| {
            // Not one flagged to be let go (`S+0`).
            if v.streamed.unload_now {
                return None;
            }
            let poses = put.as_ref().or(v.last_poses.as_ref())?;
            Some(crate::motion::Candidate { vehicle_id: v.id, poses, records: &mut v.told })
        }));
        let told = crate::motion::tell(&mut candidates, &players, tick, live);
        for (index, stream) in indices.into_iter().zip(told) {
            if let Some(stream) = stream {
                let p = &mut self.peers[index];
                p.queue.push(Message::TransformStream(crate::alias::outgoing_stream(p.peer_id, stream)));
            }
        }
    }

    /// Every peer's `+64`, before anything of the tick measures by it
    /// ([`Peer::view_from`]): the bodies as the last step left them.
    fn update_views(&mut self) {
        let (physics, vehicles) = (self.physics.as_ref(), self.world.as_ref().map(World::spawned));
        for p in &mut self.peers {
            p.view = p.view_from(|vehicle, body, at| physics?.body_point(vehicles?, vehicle, body, at));
        }
    }

    /// The character's tick of the original, for those that sit
    /// (`sub_1403F2780`): what each seated player holds down is written
    /// into the seat, every tick.
    fn feed_seats(&mut self) {
        // Diagnostics (`SW_SEAT_TRACE`): every 30 ticks, what each seated
        // player holds down and whether his seat was found.
        let trace = std::env::var_os("SW_SEAT_TRACE").is_some() && self.network_tick() % 30 == 0;
        let Some(world) = &mut self.world else { return };
        for sitting in self.seats.sitting() {
            // The keys go to the remote control in his hand (v1.15.33
            // `sub_140445A90`: `+10496`).
            if self.peers.iter().any(|p| p.radio.remote_in_use() && p.character.as_ref().is_some_and(|c| c.id as u32 == sitting.character)) {
                continue;
            }
            let Some(block) = self.seats.block(sitting.character) else {
                if trace {
                    crate::log_info!("seat trace: character {} in seat {} of vehicle {}: no input block", sitting.character, sitting.seat, sitting.place.vehicle);
                }
                continue;
            };
            let vehicle = world.spawned_mut().iter_mut().find(|v| v.id == sitting.place.vehicle);
            let fed = if let Some(input) = vehicle.and_then(|v| v.logic.as_mut()).and_then(|logic| logic.seat_input(sitting.seat)) {
                sw_core::drive::seat::feed(block, false, input);
                true
            } else {
                false
            };
            if trace {
                crate::log_info!(
                    "seat trace: character {} in seat {} of vehicle {}: fed {fed}, buttons {:#x}, axes {:?}, look {:?}",
                    sitting.character,
                    sitting.seat,
                    sitting.place.vehicle,
                    block.buttons[0],
                    block.axes,
                    block.look
                );
            }
        }
    }

    /// What the original does on its own with the requests it only passes
    /// on as events (`sub_1406A2AD0`, events 7, 166 to 168, 20 and 21):
    /// the keys a player holds are written into its character's input
    /// block, and a character is put into a seat or taken out of it.
    /// `sender` is the object id of the sender's character.
    fn seat_request(&mut self, type_id: u32, sender: Option<u32>, body: &[u8]) {
        use crate::seat::{attach_request, detach_request, Attached, ATTACH_TO_SEAT, DETACH_FROM_SEAT, SET_INPUT, SET_INPUT_AXIS, SET_INPUT_BUTTONS, SET_INPUT_MOVE};
        match type_id {
            SET_INPUT | SET_INPUT_BUTTONS | SET_INPUT_AXIS | SET_INPUT_MOVE => {
                if let Some(character) = sender {
                    let stored = self.seats.input(character, type_id, body);
                    if stored && matches!(type_id, SET_INPUT | SET_INPUT_MOVE) {
                        let look = self.seats.block(character).map_or([0.0; 2], |block| block.look);
                        self.set_character_orientation(character, look);
                    }
                }
            }
            ATTACH_TO_SEAT => {
                let Some((character, place)) = attach_request(body) else { return };
                if !self.can_sit(character) {
                    return;
                }
                // The vehicle has to be there, with a seat at that place
                // of that body.
                let vehicle = self.world.as_ref().and_then(|w| w.spawned().iter().find(|v| v.id == place.vehicle));
                let Some(seat) = vehicle.and_then(|v| v.logic.as_ref()).and_then(|logic| logic.seat_at(place.body, place.voxel)) else {
                    self.info(format!("character {character} sat down at {:?} of vehicle {}, where the server has no seat", place.voxel, place.vehicle));
                    return;
                };
                match self.seats.attach(character, place, seat) {
                    Attached::Seated { left } => {
                        // Its carrier puts it down first (`sub_14064A750`).
                        self.creature_put_down(character);
                        if let Some(carrier) = self.physics.as_ref().and_then(|p| p.carrier_of(character)) {
                            self.npc_put_down(carrier, false);
                        }
                        if let Some(left) = left {
                            self.occupy(&left, false);
                            self.addon_seat(left.character, &left.place, false);
                        }
                        // A seat but a harness takes both hands off the
                        // handles (v1.15.33 `sub_14049D350`: `seat_pose`).
                        let vehicle = self.world.as_ref().and_then(|w| w.spawned().iter().find(|v| v.id == place.vehicle));
                        let pose = vehicle.zip(self.catalog.as_mut()).and_then(|(v, catalog)| crate::physics::seat_at_of(v, place.body, place.voxel, catalog)).map_or(0, |s| s.pose);
                        if pose != 4 {
                            self.hands_off(character, None);
                        }
                        // Event 20's sub_140449740 clears both entity look pairs (decompiled.c:686719-686720).
                        self.set_character_orientation(character, [0.0; 2]);
                        // ... and puts the host's copy of the character at
                        // the seat, its hit boxes posed there.
                        if let Some(at) = self.seat_frame(&place) {
                            if let (Some(physics), Some(world)) = (self.physics.as_mut(), self.world.as_ref()) {
                                physics.seat_character(world.spawned(), character, &at);
                                physics.seat_creature(world.spawned(), character, &at);
                            }
                        }
                        self.occupy(&crate::seat::Sitting { character, place, seat }, true);
                        self.npc_sits(character, Some(place));
                        self.addon_seat(character, &place, true);
                        self.info(format!("character {character} sits in seat {seat} of vehicle {}", place.vehicle));
                    }
                    Attached::Taken { by } => {
                        // `sub_1404A1500`, `sub_14049D350`: it does not say it
                        // sits any more.
                        self.npc_sits(character, None);
                        self.info(format!("character {character} did not get seat {seat} of vehicle {}: character {by} sits there", place.vehicle));
                    }
                }
            }
            DETACH_FROM_SEAT => {
                if let Some(left) = detach_request(body).and_then(|character| self.seats.detach(character)) {
                    self.occupy(&left, false);
                    // `sub_14049E010` alone: what else it holds it keeps.
                    self.gets_up(left.character);
                    self.addon_seat(left.character, &left.place, false);
                    self.info(format!("character {} got up from seat {} of vehicle {}", left.character, left.seat, left.place.vehicle));
                }
            }
            _ => {}
        }
    }

    /// Whether an object is loaded and a character or a creature: nobody
    /// else is seated (`sub_14064A750` asks for the block at `obj+144`).
    fn can_sit(&self, id: u32) -> bool {
        let alive = |o: &Object| o.id as u32 == id && matches!(o.body, Body::Character { .. } | Body::Creature { .. } | Body::Animal { .. });
        self.peers.iter().filter_map(|p| p.character.as_ref()).any(alive)
            || self.departed.iter().any(|(_, o)| alive(o))
            || self.loose.iter().any(alive)
            || self.ghost.as_ref().is_some_and(|g| alive(&g.character))
            || self.world.as_ref().and_then(|w| w.recorded_object(id)).is_some_and(|o| alive(&o))
    }

    /// Everybody out of a vehicle's seats, with no Lua callback
    /// (`sub_1404A58C0`): before it is let go of (`sub_1404AA330`), and as it
    /// is sent home or reset.
    pub(crate) fn empty_seats(&mut self, vehicle: u32) {
        while let Some(character) = self.seats.sitting().iter().find(|s| s.place.vehicle == vehicle).map(|s| s.character) {
            self.gets_up(character);
        }
    }

    /// `sub_14049E010`: a character out of its seat, an NPC's bodies its own
    /// again and its object saying so; no Lua callback.
    pub(super) fn gets_up(&mut self, character: u32) {
        if let Some(left) = self.seats.detach(character) {
            self.occupy(&left, false);
        }
        if let (Some(physics), Some(world)) = (self.physics.as_mut(), self.world.as_ref()) {
            physics.npc_gets_up(world.spawned(), character);
            physics.creature_gets_up(world.spawned(), character);
        }
        self.npc_sits(character, None);
    }

    /// What `sub_1404A5D80` does with an object gone for good: a character
    /// lets go of everything, its seat too, and whoever has it lets go of
    /// it; what holds a drill rod lets go of it, and its body leaves the
    /// physics.
    pub(crate) fn object_removed(&mut self, object_id: u32) {
        self.let_go_of_all(object_id);
        self.creature_let_go_of(object_id);
        self.frees_its_prey(object_id);
        self.npc_kept.remove(&object_id);
        self.npc_orders.remove(&object_id);
        self.npc_guns.remove(&object_id);
        if let Some(physics) = &mut self.physics {
            physics.remove_rod(object_id);
        }
    }

    /// The seat a request names as `sub_140449740` reads it: the
    /// component of that body whose place (or one of whose cells) is the
    /// voxel, how it is turned, and its definition's seat fields.
    fn seat_frame(&mut self, place: &crate::seat::SeatPlace) -> Option<crate::physics::SeatAt> {
        let vehicle = self.world.as_ref()?.spawned().iter().find(|v| v.id == place.vehicle)?;
        crate::physics::seat_at_of(vehicle, place.body, place.voxel, self.catalog.as_mut()?)
    }

    /// Keeps the serialized character angles aligned with the runtime view
    /// that `server.getPlayerLookDirection` reads (`sub_1404C2400`).
    fn set_character_orientation(&mut self, id: u32, look: [f32; 2]) {
        let players = self.peers.iter_mut().filter_map(|peer| peer.character.as_mut());
        if let Some(object) = players.chain(&mut self.loose).find(|object| object.id as u32 == id) {
            if let Body::Character { character, .. } = &mut object.body {
                character.orientation = look;
            }
        }
    }

    /// Tells a vehicle's seat that somebody sits in it, or no longer.
    fn occupy(&mut self, sitting: &crate::seat::Sitting, occupied: bool) {
        let wearer = self.peers.iter().find(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == sitting.character)).map(|p| p.peer_id);
        let vehicle = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == sitting.place.vehicle));
        if let Some(logic) = vehicle.and_then(|v| v.logic.as_mut()) {
            logic.occupy(sitting.seat, occupied);
            // The headset of an NPC's seat is nobody's.
            if let (true, Some(peer)) = (occupied, wearer) {
                logic.wear_headset(sitting.seat, peer);
            }
        }
    }

    /// The world's run of [`crate::sparse::Scheduler`] (`sub_1404E9220`,
    /// once a tick): which object or vehicle is told to whom.
    fn tell_sparsely(&mut self, tick: u32) {
        if self.world.is_none() {
            return;
        }
        // What requests and addons damaged since the batches did.
        self.flush_damaged();
        let loaded = self.peers.iter().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some());
        let watchers: Vec<crate::sparse::Watcher> = loaded
            .filter_map(|p| {
                let at = p.view_or_character()?;
                Some(crate::sparse::Watcher { peer: p.peer_id, at })
            })
            .collect();
        let Some(world) = &mut self.world else { return };
        // Read only on the ticks the scheduler runs.
        let mut objects = if self.scheduler.countdown() == 0 { world.synced_objects() } else { Vec::new() };
        // The host's own loose objects with bodies, after the world's (they
        // are newer): their state now (`physics::movables`).
        if self.scheduler.countdown() == 0 {
            if let Some(physics) = &self.physics {
                // Not one a hand holds (v1.15.33 `sub_14053D7D0`: `+889`).
                for object in self.loose.iter().filter(|o| !physics.object_is_held(o.id as u32)) {
                    let id = object.id as u32;
                    let char_type = match &object.body {
                        Body::Character { character, .. } => character.char_type,
                        _ => 0,
                    };
                    let npc = || match &object.body {
                        Body::Character { vitals, .. } => physics.npc_blob(id, vitals.health, &vitals.attach.bytes()),
                        Body::Animal { .. } => physics.animal_blob(id),
                        _ => None,
                    };
                    let Some(data) = physics.movable_blob(id).or_else(npc) else { continue };
                    objects.push(crate::sparse::Synced { id, kind: object.kind(), char_type, at: object.position(), event: Some(Event::SyncObjectPhysics { object_id: id, data }) });
                }
            }
        }
        let told = self.scheduler.run(tick, world.spawned_mut(), &objects, &watchers);
        let mut told = told;
        if crate::vehicle::CLIENT_NO_SCRIPTS.load(std::sync::atomic::Ordering::Relaxed) {
            // Who sits in what: (peer, vehicle).
            let seated: Vec<(u16, u32)> = self
                .seats
                .sitting()
                .iter()
                .filter_map(|s| {
                    let p = self.peers.iter().find(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == s.character))?;
                    Some((p.peer_id, s.place.vehicle))
                })
                .collect();
            told.extend(crate::sparse::script_driven(tick, world.spawned_mut(), &watchers, &seated));
        }
        if tick % 60 == 0 {
            self.log.speaks(crate::log::SCRIPTS);
            self.log.extend(self.scripts_stopped.look(world.spawned()));
            self.log.silent();
        }
        let ropes = |vehicle| self.physics.as_ref().map_or_else(Vec::new, |physics| physics.ropes_on(vehicle));
        for (peer, line) in crate::sparse::reload_by_distance(tick, world.spawned(), &watchers, ropes) {
            if let Some(p) = self.peers.iter().find(|p| p.peer_id == peer) {
                self.log.speaks(p.account_id);
                self.log.push(line);
                self.log.silent();
            }
        }
        for (peer, event) in &told {
            if let Some(p) = self.peers.iter_mut().find(|p| p.peer_id == *peer) {
                send_event(p, event, &mut self.log);
            }
        }
        // After a vehicle (`sub_1404E9220`, `ctx+168` vt+40): the rope
        // manager tells every peer of each of its ropes, its ends and
        // length (event 185, `sub_14042EC20`). Without it a client keeps
        // the length its own anchors had when it paired the rope of event
        // 185.
        let ropes = match (self.scheduler.picked(), &self.physics) {
            (Some(id), Some(physics)) => physics.sync_ropes(id),
            _ => Vec::new(),
        };
        for event in &ropes {
            self.tell_everyone(event);
        }
    }

    /// Turns one of the directions that were not checked against the game
    /// round, for every vehicle there is and every one to come (`?flip`).
    fn flip(&mut self, name: &str) -> String {
        if !self.signs.flip(name) {
            return format!("there is no direction {name:?}; there are: {}", sw_core::drive::Signs::NAMES.join(", "));
        }
        let signs = self.signs;
        if let Some(world) = &mut self.world {
            for logic in world.spawned_mut().iter_mut().filter_map(|vehicle| vehicle.logic.as_mut()) {
                logic.drive_mut().set_signs(signs);
            }
        }
        format!("{name} is turned round: drive {}, steer {}, thrust {}, rudder {}", signs.drive, signs.steer, signs.thrust, signs.rudder)
    }

    /// Tells the players who do not have the zone on their maps there.
    pub(crate) fn tell_map_zone(&mut self, zone: u32, position: [f64; 3], event: &Event) {
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            if p.map_zones.insert(zone, position) != Some(position) {
                send_event(p, event, &mut self.log);
            }
        }
    }

    /// Keeps the players' maps: a client that does not have a vehicle on
    /// its map yet - one who joined after it was spawned - is told of it,
    /// and once a second (`places`) everybody is told where the vehicles
    /// are, as the original does every 60 ticks.
    fn sync_map(&mut self, places: bool) {
        let Some(world) = &self.world else { return };
        // Loaded or not: a vehicle let go stays on the maps
        // (`reference/notes/map_vehicles.md` 1.4), where it was.
        if world.records().next().is_none() {
            return;
        }
        // Only records with `on_map` (`V+208`) are on the map
        // (`sub_1404E45B0`); one taken off it is removed (event 56).
        let vehicles: Vec<(u32, Option<(Event, Event)>)> = world.records().map(|v| (v.id, v.record.on_map.then(|| (v.on_map(), v.map_place())))).collect();
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            for (id, shown) in &vehicles {
                let Some((added, place)) = shown else {
                    if p.map_vehicles.remove(id) {
                        send_event(p, &Event::RemoveMapVehicle { vehicle_id: *id }, &mut self.log);
                    }
                    continue;
                };
                if p.map_vehicles.insert(*id) {
                    send_event(p, added, &mut self.log);
                } else if places {
                    send_event(p, place, &mut self.log);
                }
            }
        }
    }

    /// Sets up what the custom menu and the map change: which tiles the
    /// players own and which they can buy (a tile's file says so,
    /// `is_purchasable`; without the game's files every tile counts), and
    /// the time of day, which goes on from the recorded world's. With
    /// `unlock_all` every tile that can be bought is the players' from the
    /// start, as under the setting `unlock_all_islands`. Needs the world.
    pub fn set_game(&mut self, rom: Option<&std::path::Path>, unlock_all: bool, day_minutes: u32) {
        if let Some(world) = self.world.as_ref() {
            self.game_date = GameDate::from_recorded(world.recorded(88));
        }
        self.make_tiles(rom.map(std::path::Path::to_path_buf));
        self.make_forest(rom);
        self.read_tile_vehicles(rom);
        let tile_files = self.world.as_ref().map_or_else(Vec::new, World::tiles);
        let mut purchasable: sw_core::hash::HashSet<(i32, i32)> = Default::default();
        let mut tile_purchase_costs = HashMap::default();
        // Many tiles have the same file (the sea's and the moon's).
        let mut read: HashMap<String, ((bool, Option<u32>), (f32, i32), Vec<[f64; 3]>)> = HashMap::default();
        self.tile_facts.clear();
        self.spawn_places.clear();
        // The open sea's have no file and cannot be bought (`+204`, 0).
        for (x, y, name) in tile_files.into_iter().filter(|(_, _, name)| !name.is_empty()) {
            let &((can_buy, cost), facts, ref spots) = &*read.entry(name).or_insert_with_key(|name| match rom.and_then(|rom| std::fs::read(sw_core::mods::file(rom, name)).ok()) {
                Some(bytes) => {
                    let sold = tile_purchase_info(&bytes).unwrap_or((false, None));
                    (sold, tile_facts(&bytes), if sold.0 { respawn::spots(&bytes) } else { Vec::new() })
                }
                None => ((true, None), (-6.0, 0), Vec::new()),
            });
            if facts != (-6.0, 0) {
                self.tile_facts.insert((x, y), facts);
            }
            if !can_buy {
                continue;
            }
            let cell = (x, y);
            purchasable.insert(cell);
            self.add_spawn_places(spots, cell);
            if let Some(cost) = cost {
                tile_purchase_costs.insert(cell, cost);
            }
        }
        self.purchasable = purchasable;
        self.tile_purchase_costs = tile_purchase_costs;
        let Some(world) = &mut self.world else { return };
        self.owned = world.owned_tiles().into_iter().collect();
        if unlock_all {
            self.owned.extend(&self.purchasable);
            world.set_owned(&self.owned);
        }
        if let Some(tiles) = &mut self.tiles {
            tiles.set_owned(&self.owned);
        }
        // The day as the handshake tells it: the configuration's, or a
        // save's put there before (`WorldSave::restore`).
        self.config_day_length = day_minutes;
        self.day_ticks = day_ticks_of(world.day_length().unwrap_or(day_minutes).max(1));
        self.sky = crate::weather::Sky::new(rom, world.seed(), |t| world.recorded(t).map(<[u8]>::to_vec));
        self.clouds = sw_core::clouds::Clouds::new(world.seed());
        self.lightning = sw_core::clouds::Lightning::default();
        self.time_of_day = world.recorded(87).and_then(|b| Some(u32::from_le_bytes(b.get(..4)?.try_into().ok()?))).unwrap_or(self.day_ticks / 2);
        let text = format!(
            "islands: {} of the {} that can be bought are the players'; time of day {} of {}",
            self.owned.len(),
            self.purchasable.len(),
            self.time_of_day,
            self.day_ticks
        );
        self.info(text);
        let note = self.sky.note.clone();
        if self.sky.calm {
            self.warn(note);
        } else {
            self.info(note);
        }
    }

    /// Starts the simulation of vehicles: the ground is read from the
    /// game's `rom` folder as vehicles come to it (without one there is the
    /// sea and its floor only), and the vehicles already in the world are
    /// taken in. Needs the world to be set.
    /// A fixed physics rate from the config (`Physics::fix_rate`).
    pub fn fix_physics_rate(&mut self, rate: u32) {
        if let Some(physics) = self.physics.as_mut() {
            physics.fix_rate(rate);
        }
    }

    pub fn set_physics(&mut self, rom: Option<std::path::PathBuf>) {
        let Some(world) = &mut self.world else { return };
        let mut physics = crate::physics::Physics::new(rom, world.tiles());
        // What the whole world's tiles give is read meanwhile, not in a tick.
        physics.prepare();
        // The sea's waves are the physics' own; the weather drives them
        // each tick (`weather_step`). The loader samples the current sky.
        physics.set_sea(world.seed(), self.sky.told());
        physics.board_mut().weather.clone_from(&self.sky.weather);
        // Before the first vehicle comes in and looks for its ropes.
        let ropes = self.kept_ropes.take().map(|kept| physics.restore_ropes(&kept, world.records().map(|v| v.id)));
        let taken = world.spawned_mut().iter_mut().filter_map(|v| physics.add(v).then_some(())).count();
        // `sub_140547100` hands every record's own transponder to the
        // locators when the world is loaded.
        for v in world.unloaded().iter().filter(|v| v.record.transponder.is_some()) {
            physics.board_mut().put_beacon(v.id, v.frame().pos);
        }
        self.physics = Some(physics);
        match ropes {
            Some(Some(count)) => self.info(format!("save: {count} rope(s), net(s) and sail(s) wait for their vehicles")),
            Some(None) => self.warn("save: the ropes do not read: the vehicles have those of their documents".to_owned()),
            None => {}
        }
        self.info(format!("physics: on, stepped by {:?}; {taken} vehicle(s) in the world taken in", sw_core::space::backend()));
        self.physics_notes();
    }

    /// Passes what the physics has to say on to the log.
    /// How long the tick that just ended ran over its time
    /// (`crate::physics::Physics::paced`).
    pub fn paced(&mut self, over: std::time::Duration) {
        if let Some(physics) = self.physics.as_mut() {
            physics.paced(over);
        }
    }

    fn physics_notes(&mut self) {
        let notes = self.physics.as_mut().map_or_else(Vec::new, |p| p.take_notes());
        for (warning, text) in notes {
            if warning {
                self.warn(text);
            } else {
                self.info(text);
            }
        }
    }

    /// Ends the tick: every peer's queue becomes one packet.
    pub fn end_tick(&mut self) -> Vec<Outgoing> {
        let z = sw_core::prof::zone(sw_core::prof::Zone::EndTick);
        self.run_addons();
        drop(z);
        // Then the step is waited for, and the world's tick finished.
        self.after_step();
        let _z = sw_core::prof::zone(sw_core::prof::Zone::EndTick);
        let mut out = Vec::new();
        let mut log = Lines::default();
        // With a world the client has been sent what it spawns into, tiles
        // around its character included, so it is answered on this pass, as
        // by the original. Without one, only if asked to on the command line.
        let answer_after = if self.world.is_some() { Some(0) } else { self.ready_to_spawn_after_ms };
        let now_ms = self.now_ms;
        let about = self.about_peers();
        // Serialized once for every peer they go to.
        let about: Vec<_> = about
            .iter()
            .map(|b| (b.peer_id, b.stats.as_ref().map(|e| (e, e.to_item())), b.movement.iter().flatten().map(|e| (e, e.to_item())).collect::<Vec<_>>()))
            .collect();
        for p in &mut self.peers {
            let due = match (p.waiting_since_ms, answer_after) {
                (Some(since), Some(delay_ms)) => now_ms.saturating_sub(since) >= delay_ms,
                _ => false,
            };
            if due && p.state == PeerState::Loaded && p.update_at.is_some() {
                p.waiting_since_ms = None;
                send_event(p, &Event::NotifyReadyToSpawn, &mut log);
                log.push(Entry::new(Level::Info, format!("{}: told it is ready to spawn", p.label())));
            }
            // Last in the update, as in the original, whose net tick appends
            // them after whatever the game put there: peer by peer, the
            // statistics about it and then where it is.
            if p.update_at.is_some() {
                let me = p.peer_id;
                for (peer_id, stats, movement) in &about {
                    if let Some((event, item)) = stats {
                        send_item(p, event, item, &mut log);
                    }
                    for (event, item) in movement.iter().filter(|_| *peer_id != me) {
                        send_item(p, event, item, &mut log);
                    }
                }
            }
            if let Some(at) = p.update_at.take() {
                p.answers.told(&p.events);
                // Under the numbers this peer knows the vehicles by (`crate::alias`).
                let items = crate::alias::outgoing(p.peer_id, std::mem::take(&mut p.events));
                if let Message::Update(u) = &mut p.queue[at] {
                    u.events = Pool::Items(items);
                }
            }
            if p.queue.is_empty() && p.raw.is_empty() && p.bulk.is_empty() {
                continue;
            }
            let raw = std::mem::take(&mut p.raw);
            let messages = std::mem::take(&mut p.queue);
            let bulk = crate::alias::outgoing_bulk(p.peer_id, std::mem::take(&mut p.bulk));
            // Where the vehicles are is routine too: it comes several times a second.
            let bare_update = matches!(&messages[..], [Message::Update(u)] | [Message::Update(u), Message::TransformStream(_)] if is_routine_update(u));
            if self.trace && !messages.is_empty() && !bare_update {
                log.push(Entry::new(Level::Debug, format!("{} <- {}", p.label(), message_names(&messages))));
            }
            if self.trace && !bulk.is_empty() {
                log.push(Entry::new(Level::Debug, format!("{} <- on channel 1, a packet each: {}", p.label(), message_names(&bulk))));
            }
            out.push(Outgoing { peer_id: p.peer_id, raw, messages, bulk, close: false });
        }
        self.log.extend(log.take());
        // After the net tick `sub_140692E80` measures the rate anew.
        self.tick_rate.update();
        out
    }

    /// What the end of this tick's update says about the peers in the game,
    /// in the original's order (`sub_1406AC6E0`): the server's own peer 0
    /// first, then the players.
    ///
    /// * On every 16th tick, the player list's statistics about each. Every
    ///   peer in the game gets all of them, its own included.
    /// * On every 10th tick, where each player's character is and how it is
    ///   animated, for the others. A player whose client has not reported a
    ///   position yet is left out.
    fn about_peers(&mut self) -> Vec<About> {
        let stats_due = self.network_tick % NET_STATS_PERIOD == 0;
        let movement_due = self.network_tick % PEER_TRANSFORM_PERIOD == 0;
        // The original reports its measured rate as it stood after the
        // previous tick: 1000 over the mean time between the last 180 ticks.
        let tick_rate = self.tick_rate.rate();
        // A replayed client is sent the recording's own.
        if self.replay.is_some() || !(stats_due || movement_due) {
            return Vec::new();
        }
        let host = About {
            peer_id: 0,
            stats: stats_due.then(|| {
                Event::SetNetStats(NetStats { tick_rate, peer_id: 0, dword_18: HOST_STATS_VALUE, ..NetStats::default() })
            }),
            movement: None,
        };
        // The host's own peer is told too: its copy of each character
        // moves to the place (case 0xB of `sub_1406A2AD0`).
        if movement_due {
            if let Some(physics) = self.physics.as_mut() {
                for p in self.peers.iter().filter(|p| p.state == PeerState::Loaded) {
                    if let (Some(t), Some(c)) = (p.transform, p.character.as_ref()) {
                        let place = crate::physics::CharacterPlace { position: t.position, vehicle: t.parent_ids[0], body: t.parent_ids[1] };
                        physics.hear_character(c.id as u32, place);
                        // Event 12 right after it (case 0xC).
                        physics.hear_animation(c.id as u32, p.animation.word_10, p.animation.word_12, p.animation.flags);
                    }
                }
                if let Some(g) = self.ghost.as_ref().filter(|g| g.present) {
                    let place = crate::physics::CharacterPlace { position: g.character.position(), vehicle: 0, body: 0 };
                    physics.hear_character(g.character.id as u32, place);
                }
            }
        }
        let players = self.peers.iter().filter(|p| p.state == PeerState::Loaded).map(|p| About {
            peer_id: p.peer_id,
            stats: stats_due.then(|| Event::SetNetStats(NetStats { tick_rate, ..p.stats })),
            movement: p.transform.filter(|_| movement_due && p.character.is_some()).map(|t| {
                [
                    Event::SetPeerTransform { peer_id: p.peer_id, position: t.position, parent_ids: t.parent_ids },
                    Event::SetAnimationState {
                        peer_id: p.peer_id,
                        word_12: p.animation.word_10,
                        word_14: p.animation.word_12,
                        flags: p.animation.flags,
                    },
                ]
            }),
        });
        let ghost = self.ghost.iter().filter(|g| g.present).map(|g| About {
            peer_id: GHOST_PEER,
            stats: stats_due.then(|| {
                Event::SetNetStats(NetStats { tick_rate, peer_id: GHOST_PEER, dword_18: 60, dword_2c: 42, ..NetStats::default() })
            }),
            movement: movement_due.then(|| {
                [
                    Event::SetPeerTransform { peer_id: GHOST_PEER, position: g.character.position(), parent_ids: [0, 0] },
                    Event::SetAnimationState { peer_id: GHOST_PEER, word_12: 0, word_14: 0, flags: [false; 4] },
                ]
            }),
        });
        std::iter::once(host).chain(players).chain(ghost).collect()
    }

    /// Notes a request the server does nothing about, with its bytes: the
    /// first few of each type, then ever more rarely.
    fn unhandled(&mut self, label: &str, type_id: u32, body: &[u8]) {
        self.counters.unhandled_requests += 1;
        let seen = self.unhandled_request_types.entry(type_id).or_insert(0);
        *seen += 1;
        if worth_logging(*seen) {
            let seen = *seen;
            let name = sw_proto::request::layout(type_id).map_or("unknown", |(name, _)| name);
            self.info(format!(
                "{label} sent {name} (type {type_id}, {} byte(s): {}), which the server does not act on yet (seen {seen} time(s))",
                body.len(),
                hex(body, 64)
            ));
        }
    }

    /// Adds an event to this tick's update of every peer in the game.
    /// The event is serialized once, not once for each peer.
    fn tell_everyone(&mut self, event: &Event) {
        let mut item = None;
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            send_item(p, event, item.get_or_insert_with(|| event.to_item()), &mut self.log);
        }
    }

    /// The connection layer measured the latency of `peer_id`.
    pub fn set_ping(&mut self, peer_id: PeerId, ping_ms: i32) {
        if let Some(p) = self.peers.iter_mut().find(|p| p.peer_id == peer_id) {
            p.stats.dword_2c = ping_ms.max(0) as u32;
        }
    }

    /// Removes a joined player: ends its auth session, tells the others.
    fn remove_peer(&mut self, index: usize, verifier: &dyn TicketVerifier, cause: LeaveCause) -> Peer {
        let gone = self.peers.remove(index);
        verifier.end(gone.account_id);
        if let Some(preparer) = &mut self.preparer {
            preparer.cancel(gone.peer_id);
        }
        // Its records of the vehicles go with the peer (`sub_1401723C0`).
        if let Some(world) = &mut self.world {
            world.forget_peer(gone.peer_id);
        }
        if let Some(tiles) = &mut self.tiles {
            tiles.forget_peer(gone.peer_id);
        }
        crate::alias::forget_peer(gone.peer_id);
        let how = match cause {
            LeaveCause::Quit => "left".to_owned(),
            LeaveCause::Rejoin => "is rejoining (sent a new handshake)".to_owned(),
            LeaveCause::Connection(reason) => format!(
                "dropped: {reason}; {} packet(s) received, the last one {:.1} s earlier",
                gone.packets,
                self.now_ms.saturating_sub(gone.last_packet_ms) as f64 / 1000.0
            ),
        };
        self.info(format!("{} {how}; {} player(s) online", gone.label(), self.peers.len()));
        // The original (`sub_1401729D0`) tells the peers that are in the game,
        // each twice: with a message and with an event in its update. In
        // replay every client is alone in the recorded session and has been
        // given the same recorded peer id, so there the others are not told.
        if self.replay.is_none() {
            // A client takes the player off its list at that and leaves the
            // character standing where it was (seen with v1.15.26). So does
            // the original: the character stays in the world for its player
            // to come back to, unless the setting `despawn_on_leave` says to
            // take it out, which it does as with any object, after the
            // player's leaving has been told.
            let character = gone.character.as_ref().filter(|_| gone.state == PeerState::Loaded);
            let removal =
                character.filter(|_| self.despawn_on_leave).map(|c| Event::RemoveObject { object_id: c.id as u32 });
            for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded) {
                p.queue.push(Message::PlayerDisconnected { peer_id: gone.peer_id, reason: REASON_CONNECTION_LOST });
                send_event(p, &Event::PlayerDisconnected { peer_id: gone.peer_id }, &mut self.log);
                if let Some(removal) = &removal {
                    send_event(p, removal, &mut self.log);
                }
            }
            if let (Some(character), false) = (character, self.despawn_on_leave) {
                self.departed.retain(|(account, _)| *account != gone.account_id);
                self.departed.push((gone.account_id, without_player(character)));
            }
        }
        // Nobody holds its keys any more: a character that stays in the
        // world stays in its seat with nothing held; one that is taken
        // out of the world gets up.
        if let Some(character) = gone.character.as_ref().map(|c| c.id as u32) {
            if self.despawn_on_leave {
                if let Some(left) = self.seats.forget_character(character) {
                    self.occupy(&left, false);
                }
                // Whatever had it lets go of it too (`sub_1404A5D80`).
                self.object_removed(character);
            } else {
                self.seats.release(character);
            }
        }
        // The original tells the addons of every peer that leaves its ring
        // (`sub_1404DB3D0`, then `sub_1401729D0`), loaded or not. A client
        // that sends a new handshake keeps its connection, and its place.
        if !matches!(cause, LeaveCause::Rejoin) {
            self.connections.retain(|c| c.0 != gone.peer_id);
        }
        self.addon_player("onPlayerLeave", &gone);
        gone
    }

    /// The connection of `peer_id` is gone. Returns whether a joined player
    /// was removed because of it.
    pub fn connection_closed(
        &mut self,
        peer_id: PeerId,
        verifier: &dyn TicketVerifier,
        reason: sw_net::DisconnectReason,
    ) -> bool {
        self.patience.forget(peer_id);
        match self.peer_index(peer_id) {
            Some(i) => {
                self.remove_peer(i, verifier, LeaveCause::Connection(reason));
                true
            }
            None => {
                // A connection whose join was never accepted leaves the ring
                // as any other (the tick's `+504` pass, `sub_1404DB3D0`):
                // `onPlayerLeave` as "unnamed client".
                if let Some(at) = self.connections.iter().position(|c| c.0 == peer_id) {
                    let (_, account) = self.connections.remove(at);
                    self.addon_unjoined_leave(peer_id, account);
                }
                false
            }
        }
    }

    /// A connection opened (`sub_140171A00` event 0): it is in the peer ring
    /// from now on, before it has sent its join.
    pub fn connection_opened(&mut self, peer_id: PeerId, account: u64) {
        self.patience.forget(peer_id);
        if !self.connections.iter().any(|c| c.0 == peer_id) {
            self.connections.push((peer_id, account));
        }
    }

    /// The account a connection was opened from.
    pub fn account_of(&self, peer_id: PeerId) -> Option<u64> {
        self.connections.iter().find(|c| c.0 == peer_id).map(|c| c.1)
    }

    /// The peer ring in its order: each open connection, with its peer once
    /// the join is accepted. Peers that came without the connection being
    /// told (tests, replays) follow, in the order they joined.
    pub(crate) fn peer_ring(&self) -> impl Iterator<Item = (PeerId, u64, Option<&Peer>)> + '_ {
        let opened = self.connections.iter().map(|&(id, account)| match self.peers.iter().find(|p| p.peer_id == id) {
            Some(p) => (id, p.account_id, Some(p)),
            None => (id, account, None),
        });
        let untold = self.peers.iter().filter(|p| !self.connections.iter().any(|c| c.0 == p.peer_id)).map(|p| (p.peer_id, p.account_id, Some(p)));
        opened.chain(untold)
    }

    fn accept(&mut self, cfg: &ServerConfig, peer_id: PeerId, account_id: u64, hs: sw_proto::ClientHandshake) {
        let (max_players, dlc_flags) = (cfg.max_players.max(0) as u32, handshake::server_dlc_flags(cfg));
        let (queue, raw, note) = match (&self.replay, &self.world) {
            // The recorded reply carries the recorded peer id, and that is the
            // id the client uses from here on, whatever `peer_id` is here.
            (Some(replay), _) => (
                Vec::new(),
                vec![replay.handshake_reply.clone()],
                format!("; sent the recorded handshake reply, in which it is peer {}", replay.peer_id),
            ),
            (None, Some(world)) => (
                vec![Message::ServerHandshake(world.handshake_reply(peer_id, max_players, dlc_flags))],
                Vec::new(),
                String::new(),
            ),
            (None, None) => {
                let reply = ServerHandshake {
                    seed: cfg.seed,
                    peer_id: peer_id as u32,
                    max_players,
                    dlc_flags,
                    // Only a base island with a name too long to send leaves
                    // the block empty, which real clients accept.
                    settings: cfg.game_settings(self.event_flags).encode().unwrap_or_default(),
                    // dword_18 is not traced: sent as zero.
                    ..ServerHandshake::default()
                };
                (vec![Message::ServerHandshake(reply)], Vec::new(), String::new())
            }
        };
        let mut queue = queue;
        if let Some(Message::ServerHandshake(reply)) = queue.first_mut() {
            reply.has_mods = !cfg.mods.is_empty();
        }
        crate::sparse::note_account(peer_id as u16, account_id);
        self.patience.joined(account_id, self.now_ms);
        let is_admin = cfg.admins.contains(&account_id);
        // Those a command or an addon changed this tick are ahead of the
        // configuration.
        if self.access_changes.is_empty() {
            self.access_lists = (cfg.admins.clone(), cfg.authorized.clone());
        }
        let peer = Peer {
            peer_id,
            account_id,
            name: hs.name,
            state: PeerState::Handshaken,
            is_admin,
            is_auth: is_admin || cfg.authorized.contains(&account_id),
            waiting_since_ms: None,
            packets: 1,
            last_packet_ms: self.now_ms,
            silent: false,
            joined_ms: self.now_ms,
            answers: Default::default(),
            queue,
            bulk: Vec::new(),
            update_at: None,
            events: Vec::new(),
            raw,
            asked_for_mods: false,
            cursor: None,
            character: None,
            stats: NetStats { peer_id, ..NetStats::default() },
            transform: None,
            world_at: None,
            view: None,
            animation: Animation::default(),
            hold_off_ticks: 0,
            workbench: None,
            map_vehicles: sw_core::hash::HashSet::default(),
            map_zones: HashMap::default(),
            scope: None,
            talking: false,
            radio: Default::default(),
            asleep: false,
        };
        let text = format!(
            "{} joined, account {account_id}, dlc {:#x}; {} player(s) online{note}",
            peer.label(),
            hs.dlc_flags,
            self.peers.len() + 1
        );
        self.peers.push(peer);
        self.info(text);
    }

    /// `c2s_set_loaded`: the beginning of `sub_1406961B0`.
    fn loaded(&mut self, cfg: &ServerConfig, index: usize) {
        if self.peers[index].state == PeerState::Loaded {
            return;
        }
        if let Some(replay) = &self.replay {
            let p = &mut self.peers[index];
            p.state = PeerState::Loaded;
            p.raw.push(replay.world.clone());
            p.cursor = Some(Cursor { tick: replay.world_tick, next: 0, held: 0 });
            let text = format!(
                "{} finished loading; sending the recorded world, {} bytes, tick {}",
                p.label(),
                replay.world.len(),
                replay.world_tick
            );
            self.info(text);
            return;
        }
        self.initialize_currency(cfg.starting_currency);
        if self.world.is_some() {
            self.loaded_into_world(index);
            return;
        }
        let players = self.player_entries();
        let tick = self.network_tick;
        let currency = Event::SetCurrency { dword_10: self.money, dword_14: self.research };
        let p = &mut self.peers[index];
        p.state = PeerState::Loaded;

        // Queue order as in the original: tick, this tick's update, players.
        p.queue.push(Message::SetNetworkTick { tick: tick.wrapping_sub(1), dword_14: 0 });
        p.update_at = Some(p.queue.len());
        p.queue.push(Message::Update(Update { tick, delta_ms: 0, events: Pool::default() }));
        send_event(p, &currency, &mut self.log);
        p.queue.push(Message::ConnectedPlayers(players));
        let text = format!("{} finished loading{}", p.label(), p.rank());
        self.info(text);
    }

    /// The list sent as `s2c_connected_players`: everybody connected.
    fn player_entries(&self) -> Vec<PlayerEntry> {
        let ghost = self.ghost.iter().filter(|g| g.present).map(|_| PlayerEntry {
            peer_id: GHOST_PEER,
            name: GHOST_NAME.to_vec(),
            flags: [false; 3],
        });
        self.peers
            .iter()
            .map(|p| PlayerEntry { peer_id: p.peer_id, name: p.name.clone(), flags: [false, p.is_admin, p.is_auth] })
            .chain(ghost)
            .collect()
    }

    /// `c2s_set_loaded` when there is a world to give: the whole of
    /// `sub_1406961B0`. The player enters the game and gets a character, is
    /// sent the world with everybody's characters in it, and is announced to
    /// those already playing.
    fn loaded_into_world(&mut self, index: usize) {
        let trees = self.trees_now();
        let nature = self.nature_now();
        // The character a returning player gets back lets go of what it held,
        // its seat too (`sub_14054E260` -> `sub_1404A56E0`).
        let account = self.peers[index].account_id;
        if let Some(kept) = self.departed.iter().find(|(of, _)| *of == account).map(|(_, o)| o.id as u32) {
            self.let_go_of_all(kept);
        }
        let Some(world) = self.world.as_mut() else { return };
        let ghost = self.ghost.as_ref().filter(|g| g.present);
        let (tick, connected) = (self.network_tick, self.peers.len() + ghost.iter().count());
        let p = &mut self.peers[index];
        p.state = PeerState::Loaded;
        let mut returned = false;
        if p.character.is_none() {
            // Somebody who has been here before gets the character back that
            // was kept when they left, with its place, looks and inventory;
            // what it held on to is let go, and the peer and the name are
            // the new ones (`sub_1404F9B60`).
            let kept = self.departed.iter().position(|(account, _)| *account == p.account_id);
            p.character = Some(match kept.map(|i| self.departed.remove(i).1) {
                Some(mut character) => {
                    returned = true;
                    character.char_network_peer_id = p.peer_id;
                    if let Body::Character { vitals, character } = &mut character.body {
                        vitals.attach = Default::default();
                        character.char_type = 0;
                        character.network_name = p.name.clone();
                    }
                    // With a spawn point of the server's own, everybody
                    // starts from there; looks and things are still kept.
                    if self.spawn_everyone_at_spawn {
                        character.transform[12..15].copy_from_slice(&world.spawn_position());
                    }
                    character
                }
                None => world.new_character(p.peer_id, p.account_id, &p.name),
            });
        }
        let newcomer = p.peer_id;
        // Who sits somewhere says so in his object: event 20 told only
        // those who were there.
        let sat = |character: &Object| {
            let mut told = character.clone();
            says_its_seat(&mut told, &self.seats, &self.streamer.to_sit);
            told
        };
        // The characters of those who have left stand in the world like
        // anything else in it.
        let ghost_away = self.ghost.as_ref().filter(|g| g.left_standing).map(|g| without_player(&g.character));
        let departed: Vec<Object> = self.departed.iter().map(|(_, character)| sat(character)).collect();
        // And so do the items dropped there (`players`).
        let bodies: Vec<Event> = departed
            .iter()
            .chain(&ghost_away)
            .chain(&self.loose)
            .filter_map(|c| Some(Event::AddObject { object_id: c.id as u32, data: c.encode().ok()? }))
            .collect();

        // Everybody in the game, the newcomer included.
        let players: Vec<(PeerId, Object)> =
            self.peers.iter().filter(|p| p.state == PeerState::Loaded).filter_map(|p| Some((p.peer_id, sat(p.character.as_ref()?)))).collect();
        let in_game: Vec<PlayerCharacter> = players
            .iter()
            .map(|(peer_id, character)| PlayerCharacter { peer_id: *peer_id, character })
            .chain(ghost.map(|g| PlayerCharacter { peer_id: GHOST_PEER, character: &g.character }))
            .collect();
        if self.day_ticks > 0 {
            world.replace_recorded(PoolItem { type_id: 87, body: self.time_of_day.to_le_bytes().to_vec() });
        }
        world.replace_recorded(self.game_date.to_item());
        // The fish there are now, and the id the next one gets; the mineral
        // and oil deposits, the volcanoes and the oil on the sea.
        for item in nature {
            // Recorded once, the oil is told of as it is from now on, none
            // too.
            self.oil_recorded |= item.type_id == 66;
            world.replace_or_add_recorded(item);
        }
        if let Some(trees) = trees {
            world.replace_recorded(trees);
        }
        // How far the research under way is.
        if let Some(begun) = &self.begun {
            world.set_research(begun.item(self.clock_went));
        }
        // The tiles the server has loaded, in place of the recorded ones.
        let items = match &self.tiles {
            Some(tiles) => world.joining_events_with_tiles(&in_game, connected, &tiles.wanted()),
            None => world.joining_events(&in_game, connected),
        };
        // The ropes, nets and sails there are, with the recorded world's.
        let items = items.map(|mut items| {
            if let (Some(env), Some(physics)) = (items.iter_mut().find(|i| i.type_id == 65), self.physics.as_ref()) {
                let ours = physics.ropes_blob(|character| self.peers.iter().find(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == character)).map(|p| p.peer_id));
                if let Some(told) = with_ropes(env, ours) {
                    *env = told;
                }
            }
            items
        });
        // What stands in the world follows the world itself, as it did in
        // the recording once the tiles around the player had loaded: the
        // recorded world's own things, then the vehicles spawned since.
        let contents = world.contents().to_vec();
        // Where their bodies are follows once the player is in the game
        // (`tell_motion`: he has no records yet).
        let vehicles: Vec<Event> = world.spawned().iter().map(|v| v.added(false)).collect();
        let spawn = in_game.iter().find(|c| c.peer_id == newcomer).map(world::spawn_player);
        let in_game = in_game.len();
        let (Ok(items), Some(Ok(spawn))) = (items, spawn) else {
            // Only a name too long for its length prefix can cause this.
            let text = format!("{}: could not build the world for it", self.peers[index].label());
            self.log.push(Entry::new(Level::Error, text));
            return;
        };

        let entries = self.player_entries();
        let elapsed = self.clock_elapsed();
        let p = &mut self.peers[index];
        // Queue order as in the original: tick, this tick's update, players.
        // The second value is the weather's clock (`game+839988`), one
        // behind the first in a new world where nobody slept: the client
        // takes it for its own (`sub_1406F8030` case 9).
        p.queue.push(Message::SetNetworkTick { tick: tick.wrapping_sub(1), dword_14: elapsed.wrapping_sub(2) });
        p.update_at = Some(p.queue.len());
        p.queue.push(Message::Update(Update { tick, delta_ms: 0, events: Pool::default() }));
        let sent = items.len();
        let standing = match contents.len() + vehicles.len() + bodies.len() {
            0 => String::new(),
            n => format!(" and {n} for what stands in the world"),
        };
        p.events.extend(items);
        p.events.extend(contents);
        for event in vehicles.iter().chain(&bodies) {
            send_event(p, event, &mut self.log);
        }
        p.queue.push(Message::ConnectedPlayers(entries));
        let text = format!(
            "{} finished loading{}; it is in the world as object {}{}: {sent} event(s) sent{standing}, {in_game} player(s) in the game",
            p.label(),
            p.rank(),
            p.character.as_ref().map_or(0, |c| c.id),
            if returned { ", the character it left with" } else { "" }
        );
        let announcement = [
            Event::PlayerConnected {
                peer_id: newcomer,
                name: p.name.clone(),
                flag_28: false,
                is_admin: p.is_admin,
                is_auth: p.is_auth,
            },
            Event::AddHudNotification {
                title: b"Player Joined".to_vec(),
                text: [&p.name[..], b" has joined the game"].concat(),
                kind: 5,
            },
            spawn,
        ];
        self.info(text);
        // No greeting with this server's own `?` commands: the original says
        // nothing on joining, and the chat is kept clean.

        // Those already playing hear of the newcomer, in the original's order.
        for other in self.peers.iter_mut().filter(|o| o.state == PeerState::Loaded && o.peer_id != newcomer) {
            for event in &announcement {
                send_event(other, event, &mut self.log);
            }
        }
        self.woken_by_newcomer(newcomer);
    }

    fn request(&mut self, index: usize, request: Request) {
        // The vehicle numbers this peer knows, turned into the server's
        // (`crate::alias`); asking for a state is how its client says a copy
        // has loaded, which finishes a swap.
        let peer = self.peers[index].peer_id;
        let swapped = match &request {
            Request::GetVehicleState { vehicle_id } => crate::alias::loaded(peer, *vehicle_id),
            _ => None,
        };
        if let Some(vehicle) = swapped {
            self.info(format!("scripts near: {} has the other copy of vehicle {vehicle}", self.peers[index].label()));
        }
        let request = crate::alias::request_to_real(peer, request);
        // What the client reports about itself for the player list
        // (`sub_140698FF0`, case 52): three values, and its copy of the tick
        // counter, kept as how far that is behind.
        if let Request::SetNetStats { qword_10, dword_18, dword_1c, dword_20 } = request {
            let stats = &mut self.peers[index].stats;
            stats.dword_18 = dword_18;
            stats.pending_updates = dword_1c;
            stats.dword_20 = dword_20;
            stats.ticks_behind = self.network_tick.wrapping_sub(qword_10 as u32);
            return;
        }
        // Where the player's character is: the client decides, the server
        // keeps it for the others. A position that is not a number, or that
        // nothing can be at, is not kept, so that it cannot be passed on to
        // them.
        // The handler (0x14069C6F6) takes both vectors, the second the place
        // in the world (peer +0x18).
        if let Request::SetAuthoritativeTransform { position, vec_28, parent_ids } = request {
            let somewhere = crate::physics::placeable(position) && crate::physics::placeable(vec_28);
            let p = &self.peers[index];
            if somewhere && p.hold_off_ticks == 0 && p.state == PeerState::Loaded && p.character.is_some() {
                let p = &mut self.peers[index];
                p.transform = Some(PeerTransform { position, parent_ids });
                p.world_at = Some(vec_28);
                // Those who join later are sent the character itself: keep it
                // where its player is, when that is a place in the world.
                if let (Some(character), [0, 0]) = (&mut p.character, parent_ids) {
                    character.transform[12..15].copy_from_slice(&position);
                }
            }
            return;
        }
        if let Request::SetAnimationState { word_10, word_12, flags } = request {
            self.peers[index].animation = Animation { word_10, word_12, flags };
            return;
        }
        // The client asks for the state of each tile it has been told about
        // and stays on "Spawning..." until it has them. The original answers
        // from its tile streamer once the tile is loaded (`sub_140492280`,
        // `sub_140492620`): so the streamer here. Without one (no world to
        // stream) the world's state at once.
        if let Request::UpdateTileState { x, y } = request {
            let peer_id = self.peers[index].peer_id;
            if let Some(tiles) = &mut self.tiles {
                tiles.ask(peer_id, x, y);
            } else if let Some(world) = &self.world {
                let state = Event::UpdateTileState { x, y, data: world.tile_state(x, y).to_vec() };
                let p = &mut self.peers[index];
                if p.update_at.is_some() {
                    send_event(p, &state, &mut self.log);
                }
            }
            return;
        }
        let label = self.peers[index].label();
        let sender = self.peers[index].peer_id;
        match request {
            // Handled above.
            Request::SetNetStats { .. }
            | Request::SetAuthoritativeTransform { .. }
            | Request::SetAnimationState { .. }
            | Request::UpdateTileState { .. } => {}
            // Voice chat (`session::voice`).
            Request::UpdateVoiceState { active } => self.update_voice_state(index, active),
            Request::Other { type_id: 3, body } => self.send_voice(index, &body),
            // The workbench (`use_workbench`: the id of the workbench's zone).
            // The original takes the vehicle standing in the zone out of the
            // world, pays for it back, and sends it to the player for
            // editing (`sub_1405FD800`); the client opens the editor when
            // that answer comes, finding the workbench by its id on the tile
            // the answer's position is on (`sub_1405F76E0`). What stands in
            // a workbench is not worked out from places here: a vehicle is
            // taken to stand in the workbench it was spawned from. An empty
            // workbench is answered as the original does, with nothing,
            // packed. The original looks for the workbench on the tile the
            // player is on and answers with the workbench's own position;
            // the player's is on the same tile.
            Request::Other { type_id: 21, body } => {
                let zone_id = body.get(..4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
                // Somebody who is not in the world has no workbench to open.
                let (Some(zone_id), true) = (zone_id, self.peers[index].character.is_some()) else {
                    return self.unhandled(&label, 21, &body);
                };
                self.peers[index].workbench = Some(zone_id);
                // What stands in the workbench (`sub_1405FD800`): every
                // loaded vehicle whose box meets the area's box
                // (`sub_1400D8470`, the separating axes of two turned
                // boxes), the area of that number on the tile under the
                // sender. Without the area (a server without the game's
                // tiles) a vehicle is taken to stand in the workbench it
                // was spawned from - one that drove off would be taken too.
                let at = self.peers[index].character.as_ref().map(Object::position);
                let area = match (at, self.tiles.as_mut()) {
                    (Some(at), Some(tiles)) => tiles.edit_area(at, zone_id),
                    _ => None,
                };
                let physics = self.physics.as_ref();
                let stands = |v: &crate::vehicle::Vehicle| match (&area, physics.and_then(|p| p.vehicle_box(v.id))) {
                    (Some((m, size)), Some(boxed)) => in_area(m, *size, boxed),
                    (Some(_), None) => false,
                    (None, _) => v.workbench.as_ref().is_some_and(|b| b.zone_id == Some(zone_id)),
                };
                // Only an editable vehicle is taken (`sub_1405FD800`: a
                // container without `S+71`, which `setVehicleEditable`
                // clears with `V+214`, is passed over, decompile line
                // 957274): one an addon locked stays where it is and the
                // editor opens without it.
                let standing = self.world.as_ref().and_then(|w| w.spawned().iter().rev().find(|v| v.record.editable && stands(v)).map(|v| v.id));
                if standing.is_none() {
                    if let Some(locked) = self.world.as_ref().and_then(|w| w.spawned().iter().rev().find(|v| !v.record.editable && stands(v)).map(|v| v.id)) {
                        self.info(format!("{label} used workbench {zone_id}: vehicle {locked} stands in it but is not editable, it stays"));
                    }
                }
                // Held, it is not taken and nothing is answered
                // (`sub_140652850` of v1.15.33).
                let group = standing.and_then(|id| Some(self.world.as_ref()?.group_of(id))).unwrap_or_default();
                if self.group_held(&group) {
                    return self.info(format!("{label} used workbench {zone_id}: somebody sits in the vehicle in it, nothing is opened"));
                }
                // The original writes any vehicle in the editor's binary form
                // (`sub_14017E8F0` of v1.15.33) and takes it out. Here only
                // one that came from a client has that form: another would
                // be lost, so it stays and the editor opens without it.
                let kept = |id: &u32| self.world.as_ref().and_then(|w| w.record(*id)).is_some_and(|v| v.workbench.as_ref().is_some_and(|b| !b.packed.is_empty()));
                let standing = match standing {
                    Some(id) if !group.iter().any(kept) => {
                        self.info(format!("{label} used workbench {zone_id}: vehicle {id} stands in it but came from no workbench, it stays"));
                        None
                    }
                    standing => standing,
                };
                self.open_workbench(index, zone_id, standing);
            }
            // What the custom menu and the map do (`c2s_requests.md`, 3.8):
            // the original stores next to nothing and tells everybody.
            // The disasters of the menu (`session::disasters`).
            Request::Other { type_id: type_id @ 58..=63, body } => self.disaster_request(index, type_id, &body),
            Request::Other { type_id: 64, body } => self.eruption_request(index, &body),
            // `spawn_emp` (case 0x41): not gated; the request's EMP to
            // every peer (`sub_140160EC0`), the server's own copy too.
            Request::Other { type_id: 65, body } => match sw_proto::damage::SpawnEmp::read(&body) {
                Some(emp) => {
                    self.tell_everyone_item(&emp.to_item());
                    self.emp_own_copy(emp.position, emp.ticks, emp.inner, emp.outer);
                }
                None => self.unhandled(&label, 65, &body),
            },
            // `strike_lightning` (case 0x43): not gated; the lightning's
            // countdown (`S+452`) is put to 0, nothing is sent.
            Request::Other { type_id: 67, .. } => self.lightning.countdown = 0,
            Request::Other { type_id: type_id @ (25 | 26 | 30 | 31 | 33 | 34 | 42 | 43 | 44 | 49 | 50 | 71 | 72 | 73 | 74 | 75 | 97), body } => {
                self.menu(index, type_id, &body);
            }
            // `set_map_state`: the player opened or closed the map. The
            // original has nothing to tell anybody about it either.
            // `sub_140698FF0` case 0x45 also fires `onToggleMap(peer_id,
            // is_open)` (`sub_1404DB660`).
            Request::Other { type_id: 69, body } => {
                let open = body.first().is_some_and(|b| *b != 0);
                let peer = i64::from(self.peers[index].peer_id);
                self.addon_event("onToggleMap", vec![sw_script::addon::Arg::Int(peer), sw_script::addon::Arg::Bool(open)]);
            }
            // `edit_vehicle` (`session::edit_vehicle`).
            Request::Other { type_id: 28, body } => self.edit_vehicle(index, &body),
            // `map_vehicle_pressed`: a player pressed a vehicle on the map.
            // The original answers only for a vehicle that came from a
            // workbench, with the number of other vehicles standing in that
            // workbench (`sub_140604FD0`); the client then asks whether the
            // vehicle is to be taken back there. What stands in a workbench
            // is not worked out here: none is told.
            // `map_vehicle_pressed` (`sub_140604FD0`): for a vehicle whose
            // group keeps a workbench name, the sender is told (event 147)
            // how many other groups stand in that workbench now - loaded
            // vehicles whose box meets the area's (`sub_1400D8470`), the
            // area of that name on the tile of the group's place; 0
            // without the area. Its client offers to take the vehicle to
            // its workbench by that.
            Request::Other { type_id: 89, body } => {
                let vehicle_id = body.get(..4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
                let bench = vehicle_id.and_then(|id| self.world.as_ref()?.record(id)).and_then(|v| Some((v.group_id, v.workbench.as_ref()?.area.clone(), v.workbench.as_ref()?.place)));
                if let (Some((group, name, place)), true) = (bench, self.peers[index].update_at.is_some()) {
                    let area = if name.is_empty() { None } else { self.tiles.as_mut().and_then(|t| t.edit_area_named(place, &name)) };
                    let mut groups: Vec<u32> = Vec::new();
                    if let (Some((m, size)), Some(physics), Some(world)) = (area, self.physics.as_ref(), self.world.as_ref()) {
                        for v in world.spawned().iter().filter(|v| v.group_id != group) {
                            if !groups.contains(&v.group_id) && physics.vehicle_box(v.id).is_some_and(|b| in_area(&m, size, b)) {
                                groups.push(v.group_id);
                            }
                        }
                    }
                    self.peers[index].events.push(PoolItem { type_id: 147, body: (groups.len() as u32).to_le_bytes().to_vec() });
                }
            }
            Request::Other { type_id: 29, body } => self.send_home(index, &body),
            // set_sleep (`session::sleep`).
            Request::Other { type_id: 51, body } => self.sleep_request(index, body.first().is_some_and(|b| *b != 0)),
            // `damage_raycast`: damage where a ray meets a vehicle
            // (`session::damage`).
            Request::Other { type_id: 99, body } => self.damage_raycast(&body),
            // collect_fish (`session::fish`), collect_loot
            // (`session::career`) and begin_research (`session::research`).
            Request::Other { type_id: 79, body } => self.collect_fish(index, &body),
            Request::Other { type_id: 7, body } => self.collect_loot(index, &body),
            Request::Other { type_id: 70, body } => self.begin_research(index, &body),
            Request::Other { type_id: 109, body } => self.update_fishing_lure(&body),
            Request::Other { type_id: 19, body } if !self.picks_up(&body) => {}
            // sync_tree_velocity (`session::forest`).
            Request::Other { type_id: 104, body } => self.tree_velocity(index, &body),
            // What the original only passes on (see `relay`): keys, ladders,
            // seats, gestures. Everybody in the game gets the event, the
            // sender too.
            Request::Other { type_id, body } => {
                // What the server keeps of the characters (`players`).
                if self.character_request(index, type_id, &body) {
                    return;
                }
                if type_id == 10 {
                    self.press_button(index, &body);
                }
                if type_id == 11 {
                    self.keypad_input(&body);
                }
                if type_id == 17 || type_id == 18 {
                    self.scope(index, type_id == 17, &body);
                }
                if type_id == 86 {
                    self.set_manual_door(&body);
                }
                if type_id == 111 {
                    self.snap_rope(&body);
                }
                if type_id == 83 {
                    self.use_rope_hook(index, &body);
                }
                if type_id == 5 {
                    self.use_interactable(index, &body);
                }
                if type_id == 6 {
                    self.carry_request(&body);
                }
                if type_id == 8 {
                    self.throwing_request(index, &body);
                }
                if type_id == 16 {
                    self.attach_to_handle(index, &body);
                }
                // load_coal: the server's copy of the vehicle and of the
                // slot, as the event's apply does them; passed on below.
                if type_id == 85 {
                    self.load_coal(index, &body);
                }
                // Flares, glowsticks, bombs and grenades (`items`): none is
                // passed on as it came.
                match type_id {
                    87 => return self.launch_flare(&body),
                    88 => return self.launch_glowstick(&body),
                    92 => return self.place_bomb(index, &body),
                    93 => return self.detonate_bombs(index),
                    95 => return self.spawn_grenade(&body),
                    _ => {}
                }
                // spawn_coal: a piece lies in the world (`coal`).
                // spawn_fish: passed on below; the host's fish too.
                if type_id == 39 && !self.spawn_fish_request(&body) {
                    return;
                }
                // load_fish: the lobster pot of the server's copy.
                if type_id == 112 {
                    self.load_fish(index, &body);
                }
                if type_id == 96 {
                    self.spawn_coal(&body);
                    return;
                }
                if type_id == 103 {
                    return self.pet_creature(&body);
                }
                if type_id == 9 {
                    self.repair_vehicle(&body);
                }
                // extinguish_vehicle_body_fire: the server's copy; passed
                // on below as event 152.
                if type_id == 91 {
                    self.extinguish_body_fire(&body);
                }
                // spawn_projectile: the server's own copy (`weapons`).
                if type_id == 94 && !self.spawn_projectile_request(&body) {
                    return;
                }
                if type_id == 53 {
                    self.use_holder(index, &label, &body);
                }
                let character = self.peers[index].character.as_ref().map(|c| c.id as u32);
                self.seat_request(type_id, character, &body);
                // A character picked up, followed or let go of
                // (`session::npc`).
                if matches!(type_id, 6 | 19 | 20) && !self.company_request(type_id, &body) {
                    return;
                }
                // teleport: event 85 to everybody, the host's own peer
                // too, which moves its copy of the sender's character
                // (`sub_1405FB620`).
                if type_id == 24 && body.len() >= 24 {
                    let at: [f64; 3] = std::array::from_fn(|k| f64::from_le_bytes(body[k * 8..k * 8 + 8].try_into().expect("8 bytes")));
                    if !crate::physics::placeable(at) {
                        return;
                    }
                    self.host_teleport(sender, at);
                }
                match relay::event(type_id, sender, character, &body) {
                    Some((item, to)) => {
                        match item.type_id {
                            179 => self.hook_fish(&item.body),
                            180 => self.set_fishing_state(&item.body),
                            _ => {}
                        }
                        let in_game = self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some());
                        for p in in_game.filter(|p| to == relay::To::All || p.peer_id != sender) {
                            p.events.push(item.clone());
                        }
                    }
                    // One of those that are only passed on, but about a
                    // character the sender does not have: the original
                    // passes nothing on either.
                    None if relay::is_relayed_request(type_id) => {}
                    None => self.unhandled(&label, type_id, &body),
                }
            }
            // What a vehicle is made of, and its state. Both are answered
            // from what the world has for the vehicle, the first with a
            // message of its own, the second with events; a vehicle the
            // world has nothing for is not answered.
            Request::GetVehicleData { vehicle_id } => {
                let _z = sw_core::prof::zone(sw_core::prof::Zone::VehicleData);
                if !self.peers[index].answers.may_give(self.network_tick, 27, vehicle_id) {
                    return;
                }
                let view = self.peers[index].view_or_character();
                match self.world.as_mut().and_then(|w| w.vehicle_data_at(vehicle_id, sender, view)) {
                    // Message 12 goes to the peer's second queue (`P+240`,
                    // the end of `sub_140600E10`), not into the tick's packet.
                    Some(data) => self.peers[index].bulk.push(Message::SetVehicleData(data)),
                    None => self.unhandled(&label, 27, &vehicle_id.to_le_bytes()),
                }
            }
            Request::GetVehicleState { vehicle_id } => {
                let _z = sw_core::prof::zone(sw_core::prof::Zone::VehicleData);
                let tick = self.network_tick;
                if !self.peers[index].answers.may_give(tick, 41, vehicle_id) {
                    return;
                }
                let mut state = self.world.as_mut().map_or_else(Vec::new, |w| w.vehicle_state(vehicle_id, tick, sender));
                // After its physics, event 48 for each connected end of it
                // (`joints.md`, 4.5).
                if let (Some(physics), Some(world), false) = (&self.physics, &self.world, state.is_empty()) {
                    let at = state.iter().position(|i| i.type_id == 47).map_or(state.len(), |i| i + 1);
                    let told: Vec<_> = physics.connection_events(world.spawned(), vehicle_id).iter().filter_map(|e| e.to_item().ok()).collect();
                    state.splice(at..at, told);
                }
                // Who sits in it is told once, when he sits down: again for
                // a copy that takes another's place.
                if let Some(vehicle) = swapped {
                    let sitting = self.seats.sitting().iter().filter(|s| s.place.vehicle == vehicle);
                    state.extend(sitting.filter_map(|s| Some(relay::event(crate::seat::ATTACH_TO_SEAT, 0, None, &s.request())?.0)));
                }
                let p = &mut self.peers[index];
                if state.is_empty() || p.update_at.is_none() {
                    self.unhandled(&label, 41, &vehicle_id.to_le_bytes());
                } else {
                    p.events.extend(state);
                }
            }
            // The character editor. The original's handler only passes these
            // on, to every player in the game and the sender too
            // (`sub_140602600`, `sub_140602670`); `use_wardrobe` it passes on
            // twice.
            Request::UseWardrobe => {
                let event = Event::UseWardrobe { peer_id: sender };
                self.tell_everyone(&event);
                self.tell_everyone(&event);
                self.info(format!("{label} opened the character editor"));
            }
            // The block is the character's new looks. The original takes
            // them where every client does, on being told (`sub_1405F79C0`):
            // they replace the character's, and are marked as chosen
            // whatever the block says, so the editor is not opened again.
            // Whoever joins later is sent the character with them.
            Request::LeaveWardrobe { data } => {
                let looks = VisualData::from_wire(&data);
                let body = self.peers[index].character.as_mut().map(|c| &mut c.body);
                if let (Some(looks), Some(Body::Character { character, .. })) = (looks, body) {
                    character.visual = VisualData { is_generated: true, ..looks };
                    self.info(format!("{label} left the character editor; its character has the looks chosen there"));
                } else {
                    self.warn(format!(
                        "{label} left the character editor with {} byte(s) that are not a character's looks: {}",
                        data.len(),
                        hex(&data, 256)
                    ));
                }
                self.tell_everyone(&Event::LeaveWardrobe { peer_id: sender, data });
            }
            // Chat: a line goes to everybody, the sender too, under the
            // sender's name. An empty line is dropped. Lines starting with
            // `?` are commands, never shown to anybody.
            Request::SendChatMessage { text } => {
                if text.is_empty() {
                    return;
                }
                let line = String::from_utf8_lossy(&text).into_owned();
                if text.starts_with(b"?") {
                    self.command(index, &line);
                    return;
                }
                self.info(format!("{label} says: {}", line.replace(char::is_control, " ")));
                self.addon_chat(index, &line);
                let sender_name = self.peers[index].name.clone();
                self.tell_everyone(&Event::ChatMessage { text, sender: sender_name });
            }
            Request::NotifyWaitingToSpawn => {
                self.peers[index].waiting_since_ms = Some(self.now_ms);
                let answered = self.peers[index].cursor.is_some()
                    || self.world.is_some()
                    || self.ready_to_spawn_after_ms.is_some();
                let note =
                    if answered { "" } else { "; left waiting, the world it would spawn into is not sent yet" };
                self.info(format!("{label} is waiting to spawn{note}"));
            }
            // Death and respawning (`players`).
            Request::NotifyDead => self.player_died(index),
            // `sub_140698FF0` case 0x36: whatever came of it,
            // `onPlayerRespawn(peer_id)` (`sub_1404DB4D0`).
            Request::RespawnPlayer => {
                self.respawn(index);
                let peer = i64::from(self.peers[index].peer_id);
                self.addon_event("onPlayerRespawn", vec![sw_script::addon::Arg::Int(peer)]);
            }
        }
    }

    /// A line of chat to one player from the server, under the name the
    /// original uses for its own lines.
    fn tell(&mut self, index: usize, text: &str) {
        let p = &mut self.peers[index];
        if p.state == PeerState::Loaded && p.update_at.is_some() {
            let line = Event::ChatMessage { text: text.as_bytes().to_vec(), sender: SERVER_NAME.to_vec() };
            send_event(p, &line, &mut self.log);
        }
    }

    /// A chat line that starts with `?`: the original's commands
    /// (`session::commands`), then the addons'. Without addons the server
    /// has a few of its own, for what cannot be done from
    /// the game yet - a workbench sends a vehicle in a form the server
    /// cannot read so far:
    ///
    /// * `?save` - saves the world now (see [`crate::save`]);
    /// * `?vehicles` - the vehicle files that can be spawned;
    /// * `?vehicle <name> [dx dy dz]` - spawns one that many metres from the
    ///   caller (by default 6 m along x, at the height the caller stands
    ///   at: nothing makes a vehicle fall yet, it stays where it is put);
    /// * `?despawn [id]` - takes out one spawned vehicle, or all the
    ///   players made;
    /// * `?circle <id>` - sets a spawned vehicle flying a circle 3 m wide
    ///   around where it is, or stops it: the only motion there is so far,
    ///   for seeing a vehicle (and who sits in it) move;
    /// * `?flip <drive | steer | thrust | rudder>` - turns one of the
    ///   directions round that the parts which drive vehicles were built
    ///   with unchecked against the game (`sw_core::drive::Signs`): which
    ///   way a wheel that turns forward goes, which way a wheel steers,
    ///   which way a propeller pushes, which way a rudder turns. For
    ///   every vehicle there is and every one to come, until the server
    ///   stops; what proved wrong is to be turned round in the code.
    ///
    /// They are for admins, and answered in the caller's chat.
    fn command(&mut self, index: usize, line: &str) {
        let label = self.peers[index].label();
        if self.original_command(index, line) {
            self.info(format!("{label} gave the command {line:?}"));
            return;
        }
        let mut words = line.split_whitespace();
        let command = words.next().unwrap_or("");
        let arguments: Vec<&str> = words.collect();
        // The original has none of these: while addons run, every other
        // command is theirs (some have `?despawn`, `?flip` and
        // `?vehicles` of their own).
        if self.addon_command(index, line) {
            self.info(format!("{label} sent the command {line:?}, passed to the addons"));
            return;
        }
        if !matches!(command, "?vehicles" | "?vehicle" | "?despawn" | "?circle" | "?flip" | "?groups" | "?power") {
            self.info(format!("{label} sent the command {line:?}, which nothing takes"));
            return;
        }
        self.info(format!("{label} sent the command {line:?}"));
        if !self.peers[index].is_admin {
            self.tell(index, &format!("{command} is for admins"));
            return;
        }
        let answer = match (command, &arguments[..]) {
            ("?vehicles", []) => match self.library.as_ref().map(Library::names) {
                None => "this server has no folder of vehicles to spawn from".to_owned(),
                Some(names) if names.is_empty() => "the folder of vehicles is empty".to_owned(),
                Some(names) => format!("?vehicle <name> spawns one of: {}", names.join(", ")),
            },
            ("?vehicles", _) => "usage: ?vehicles".to_owned(),
            ("?vehicle", [name]) => self.spawn_near(index, name, DEFAULT_SPAWN_OFFSET),
            ("?vehicle", [name, dx, dy, dz]) => match [dx, dy, dz].map(|v| v.parse::<f64>().ok().filter(|v| v.abs() <= 1000.0)) {
                [Some(dx), Some(dy), Some(dz)] => self.spawn_near(index, name, [dx, dy, dz]),
                _ => "the three numbers after the name are metres along x, up, and along z".to_owned(),
            },
            ("?vehicle", _) => "usage: ?vehicle <name> [dx dy dz]; ?vehicles lists the names".to_owned(),
            // The players' only, as the menu's "clear all vehicles" (request
            // 33): the map's and the addons' would not come back.
            ("?despawn", []) => {
                let ids: Vec<u32> = self.world.iter().flat_map(World::records).filter(|v| v.record.player_created).map(|v| v.id).collect();
                self.despawn_vehicles(&ids, -1);
                format!("{} vehicle(s) taken out", ids.len())
            }
            // The vehicles of one spawn go together, as a workbench takes
            // them back (`sub_140602A30`, `sub_1405FD800`).
            ("?despawn", [id]) => match id.parse().ok().map(|id| self.despawn_group(id)).filter(|ids| !ids.is_empty()) {
                Some(ids) if ids.len() == 1 => format!("vehicle {id} taken out"),
                Some(ids) => format!("vehicle {id} taken out with the {} other(s) of its spawn", ids.len() - 1),
                None => format!("there is no spawned vehicle {id}"),
            },
            ("?despawn", _) => "usage: ?despawn [id]".to_owned(),
            // Whether groups of bodies that nothing joins to the rest of
            // their vehicle move freely: for the vehicles spawned from now.
            ("?groups", [how @ ("loose" | "stiff")]) => {
                sw_core::joint::LOOSE_GROUPS.store(*how == "loose", std::sync::atomic::Ordering::Relaxed);
                format!("groups of bodies that nothing holds are {} in vehicles spawned from now", if *how == "loose" { "free" } else { "held stiffly" })
            }
            ("?groups", _) => "usage: ?groups <loose | stiff>".to_owned(),
            // Whether parts need their wires: for every vehicle.
            ("?power", [how @ ("free" | "wired")]) => {
                let free = *how == "free";
                sw_core::drive::power::FREE_POWER.store(free, std::sync::atomic::Ordering::Relaxed);
                let mut changed = 0;
                for logic in self.world.iter_mut().flat_map(|w| w.spawned_mut()).filter_map(|v| v.logic.as_mut()) {
                    logic.set_infinite_batteries(free);
                    changed += 1;
                }
                format!("electricity is {}: {changed} vehicle(s) changed, and those spawned from now", if free { "free, wires or not" } else { "by the wires" })
            }
            ("?power", _) => "usage: ?power <free | wired>".to_owned(),
            ("?flip", [name]) => self.flip(name),
            ("?flip", _) => format!("usage: ?flip <{}>", sw_core::drive::Signs::NAMES.join(" | ")),
            ("?circle", [id]) => {
                match id.parse().ok().and_then(|id| self.world.as_mut()?.toggle_circle(id)) {
                    Some(true) => format!("vehicle {id} flies a circle around where it was"),
                    Some(false) => format!("vehicle {id} stays where it is"),
                    None => format!("there is no spawned vehicle {id}"),
                }
            }
            _ => "usage: ?circle <id>".to_owned(),
        };
        self.tell(index, &answer);
    }

    /// `?vehicle`: spawns the vehicle file `name` at `offset` from where the
    /// player's character is. Returns what to tell the player.
    fn spawn_near(&mut self, index: usize, name: &str, offset: [f64; 3]) -> String {
        let Some(library) = &self.library else {
            return "this server has no folder of vehicles to spawn from".to_owned();
        };
        let Some([x, y, z]) = self.peers[index].character.as_ref().map(Object::position) else {
            return "you have no character in the world yet".to_owned();
        };
        let definitions = match library.load(name, self.catalog.as_mut()) {
            Ok(definitions) => definitions,
            Err(reason) => {
                self.warn(format!("{}: ?vehicle {name}: {reason}", self.peers[index].label()));
                return reason;
            }
        };
        let transform = Transform { pos: [x + offset[0], y + offset[1], z + offset[2]], ..Transform::default() };
        match self.spawn_vehicles(name, definitions, transform) {
            Some(ids) => {
                let peer = Some(self.peers[index].peer_id);
                for id in &ids {
                    self.addon_vehicle_spawned(*id, peer, 0);
                }
                self.addon_group_spawned(ids[0], peer, 0);
                match &ids[..] {
                    [id] => format!("spawned {name} as vehicle {id}"),
                    _ => format!(
                        "spawned {name} as vehicles {} to {} ({} vehicles: bodies that nothing joins are vehicles of their own)",
                        ids[0],
                        ids[ids.len() - 1],
                        ids.len()
                    ),
                }
            }
            None => "there is no world to spawn into".to_owned(),
        }
    }

    /// The first spawn's stock gate (`sub_1404E45B0`, 1.15.27 decompile
    /// ~0x1404E52A1, `v128`): what a vehicle is filled with at its first
    /// spawn - coal, rod uranium, diesel and jet fuel, solid rocket fuel -
    /// comes out of the tile's warehouse only for a player's workbench
    /// spawn: a group with a workbench area (`G+24` not empty), a record
    /// on the map and no mission's (`V+48 == 1`), editable (`V+71`), and
    /// not `settings+8` (`infinite_money`; `infinite_resources` sets it
    /// too, `config.rs`). The tile is that of the group's place (`G+40`,
    /// `G+56`). Every other spawn - addons', commands', any with infinite
    /// money - is filled in full by the physics' first load, as before.
    /// Called once the vehicle knows its workbench. Everybody is told what
    /// the stock was short of (`session::load_notices`).
    fn fill_from_stock(&mut self, id: u32) {
        let infinite_money = self
            .world
            .as_ref()
            .and_then(|world| world.settings())
            .is_some_and(|settings| settings.infinite_money);
        if infinite_money {
            return;
        }
        let Some(world) = self.world.as_mut() else { return };
        let Some(vehicle) = world.record(id) else { return };
        let Some(bench) = vehicle.workbench.as_ref().filter(|bench| !bench.area.is_empty()) else { return };
        if !(vehicle.first_spawn && vehicle.record.map_code() == 1 && vehicle.record.editable) {
            return;
        }
        let tile = crate::tiles::tile_of(bench.place);
        let short = world.fill_from_tile_stock(id, tile);
        if short != crate::world::Short::default() {
            self.info(format!("vehicle {id}: the stock of tile {tile:?} could not give all of its first fill: {short:?}"));
        }
        for notice in load_notices::fill_notices(short) {
            self.tell_everyone(&notice);
        }
    }

    /// Puts a vehicle into the world and tells everybody in the game. `None`
    /// without a world. See [`crate::vehicle`] for what follows.
    pub fn spawn_vehicle(&mut self, name: &str, definition: Definition, transform: Transform) -> Option<u32> {
        self.spawn_vehicles(name, vec![definition], transform).map(|ids| ids[0])
    }

    /// Puts the vehicles one spawn made of a document into the world - one
    /// group, an id each, in their order ([`World::spawn_group`]) - and
    /// tells everybody in the game, vehicle by vehicle. `None` without a
    /// world or without a vehicle. A spawn of many vehicles is told of in
    /// the log in short.
    pub fn spawn_vehicles(&mut self, name: &str, definitions: Vec<Definition>, transform: Transform) -> Option<Vec<u32>> {
        self.spawn_vehicles_with(name, definitions, transform, &[])
    }

    /// The same, the records of the vehicles set as `records` has them in
    /// their order (an addon's component, `sub_1404D7C80` case 3) before
    /// anybody is told; those past its end keep the default.
    pub fn spawn_vehicles_with(&mut self, name: &str, definitions: Vec<Definition>, transform: Transform, records: &[crate::vehicle::Record]) -> Option<Vec<u32>> {
        self.put_vehicles(name, definitions, transform, records, true)
    }

    /// The same; the log hears of it only when `told`.
    fn put_vehicles(&mut self, name: &str, mut definitions: Vec<Definition>, transform: Transform, records: &[crate::vehicle::Record], told: bool) -> Option<Vec<u32>> {
        if definitions.is_empty() {
            return None;
        }
        for logic in definitions.iter_mut().filter_map(|d| d.logic.as_mut()) {
            logic.drive_mut().set_signs(self.signs);
            if sw_core::drive::power::FREE_POWER.load(std::sync::atomic::Ordering::Relaxed) {
                logic.set_infinite_batteries(true);
            }
        }
        let count = definitions.len();
        let roped = definitions.iter().any(|d| !d.rope_links.is_empty());
        let ids = self.world.as_mut()?.spawn_group(name, definitions, transform);
        if roped {
            // Its hooks are looked at now (`tell_spawn_ropes`).
            let signs = self.signs;
            self.world.as_mut()?.spawned_mut().iter_mut().filter(|v| ids.contains(&v.id)).for_each(|v| v.wake(signs));
        }
        if !records.is_empty() {
            let world = self.world.as_mut()?;
            for (id, record) in ids.iter().zip(records) {
                // (They are the last there are.)
                if let Some(vehicle) = world.spawned_mut().iter_mut().rev().find(|v| v.id == *id) {
                    vehicle.record = record.clone();
                    if let (Some(_), Some(physics)) = (record.transponder, &mut self.physics) {
                        physics.board_mut().put_beacon(*id, transform.pos);
                    }
                }
            }
        }
        let verbose = told && count <= VERBOSE_SPAWN;
        if told && !verbose {
            let world = self.world.as_ref()?;
            let ours = |v: &&crate::vehicle::Vehicle| ids.binary_search(&v.id).is_ok();
            let (bodies, components, mass) =
                world.spawned().iter().filter(ours).fold((0, 0, 0.0), |(b, c, m), v| (b + v.definition.bodies.len(), c + v.definition.components, m + v.definition.mass));
            let [x, y, z] = transform.pos;
            self.info(format!(
                "vehicles {} to {} spawned from {name:?} at ({x:.1}, {y:.1}, {z:.1}): {count} vehicles, one for each group of bodies that nothing joins; {bodies} body(ies), {components} component(s), {mass} kg in all",
                ids[0],
                ids[count - 1]
            ));
        }
        for &id in ids.iter().filter(|_| verbose) {
            self.announce_spawned(id, name, transform);
        }
        self.records_only(&ids);
        // The spawn's rope records, told at once to every player
        // (`sub_140460E20`), long before the vehicles are in the world and
        // `add_vehicle` names them.
        let ropes = match (&mut self.physics, &self.world) {
            (Some(physics), Some(world)) => {
                let ours: Vec<&crate::vehicle::Vehicle> = ids.iter().filter_map(|id| world.record(*id)).collect();
                physics.tell_spawn_ropes(&ours)
            }
            _ => Vec::new(),
        };
        for event in &ropes {
            self.tell_everyone(event);
        }
        Some(ids)
    }

    /// The log is told what a vehicle just put into the world is.
    fn announce_spawned(&mut self, id: u32, name: &str, transform: Transform) {
        let Some(vehicle) = self.world.as_ref().and_then(|w| w.spawned().iter().rev().find(|v| v.id == id)) else { return };
        let [x, y, z] = transform.pos;
        let weight = match &vehicle.definition.unweighed {
            None => format!("{} kg", vehicle.definition.mass),
            Some(reason) => format!("not weighed ({reason}): clients will show it off its place"),
        };
        let text = format!(
            "vehicle {id} spawned from {name:?} at ({x:.1}, {y:.1}, {z:.1}): {} body(ies), {} component(s), {weight}, {} bytes of definition ({} packed)",
            vehicle.definition.bodies.len(),
            vehicle.definition.components,
            vehicle.definition.text_len,
            vehicle.definition.packed().len()
        );
        let logic = vehicle.logic.as_ref().map(|logic| {
            format!(
                "vehicle {id}: {} part(s) in its logic, {} link(s) between them, {} link(s) to other things",
                logic.parts().len(),
                logic.links(),
                logic.loose_links
            )
        });
        let driven = vehicle.logic.as_ref().map(|logic| logic.drive()).filter(|drive| !drive.is_empty()).map(|d| {
            format!(
                "vehicle {id}: driven by {} seat(s), {} motor(s) and engine(s), {} wheel(s), {} propeller(s), {} rudder(s) and {} gearbox(es), with {} torque island(s)",
                d.seats.len(),
                d.motors.len() + d.engines.len(),
                d.wheels.len(),
                d.propellers.len(),
                d.rudders.len(),
                d.gears.len(),
                d.net.islands.len()
            )
        });
        // Whether clients will see its lamps and dials change, and whether
        // it will float.
        let told = match (&vehicle.state, &vehicle.definition.stateless) {
            (Some(state), _) => Some(format!("vehicle {id}: its state, {} byte(s), is told to clients", state.len())),
            (None, Some(reason)) => {
                Some(format!("vehicle {id}: its state is not told to clients, so they see nothing of its buttons and lamps: {reason}"))
            }
            // Its logic is made when it is loaded.
            (None, None) => None,
        };
        let floats = vehicle.definition.hull.as_ref().map(|hull| {
            let carried = hull.volume() * sw_core::space::water_density(hull.mass);
            format!(
                "vehicle {id}: {} solid voxel(s) and {} cell(s) of enclosed space displace {:.0} m3, which carries {carried:.0} kg: it {}",
                hull.solid,
                hull.cells.len() - hull.solid,
                hull.volume(),
                if carried >= hull.mass { "floats" } else { "sinks" }
            )
        });
        for text in [text].into_iter().chain(logic).chain(driven).chain(told).chain(floats) {
            self.info(text);
        }
    }

    /// Takes the vehicles of one spawn - the group `vehicle_id` is in - out
    /// of the world, each as [`Sessions::despawn_vehicle`] does. Returns
    /// their ids; empty when there was no such vehicle.
    pub fn despawn_group(&mut self, vehicle_id: u32) -> Vec<u32> {
        let ids = self.world.as_ref().map_or_else(Vec::new, |w| w.group_of(vehicle_id));
        self.despawn_vehicles(&ids, -1)
    }

    /// Takes these vehicles out of the world as
    /// [`Sessions::despawn_vehicle_by`] does, one after the other, or all at
    /// once when they are [`MANY`]: a document may be cut into hundreds of
    /// vehicles, and what each does goes through all there are. Returns
    /// those there were.
    fn despawn_vehicles(&mut self, ids: &[u32], by: i64) -> Vec<u32> {
        if ids.len() <= MANY {
            return ids.iter().copied().filter(|id| self.despawn_vehicle_by(*id, by)).collect();
        }
        let there: Vec<u32> = ids.iter().copied().filter(|id| self.world.as_ref().is_some_and(|w| w.record(*id).is_some())).collect();
        for &id in &there {
            self.addon_vehicle_goes(id, by);
        }
        self.remove_vehicles(&there);
        there
    }

    /// Takes a vehicle the server spawned out of the world and tells
    /// everybody in the game. Returns whether there was one.
    pub fn despawn_vehicle(&mut self, vehicle_id: u32) -> bool {
        self.despawn_vehicle_by(vehicle_id, -1)
    }

    /// The same, with the peer `onVehicleDespawn` names (-1 for none).
    fn despawn_vehicle_by(&mut self, vehicle_id: u32, by: i64) -> bool {
        if self.world.as_ref().and_then(|w| w.record(vehicle_id)).is_none() {
            return false;
        }
        self.addon_vehicle_goes(vehicle_id, by);
        self.remove_vehicle(vehicle_id)
    }

    /// Takes a vehicle's record out, its addons told already.
    fn remove_vehicle(&mut self, vehicle_id: u32) -> bool {
        // Only a loaded vehicle is known to the clients: one that is not
        // goes without a word to them (`sub_1404E45B0` 0x1404E7C34 ..).
        let loaded = self.world.as_ref().is_some_and(|w| w.spawned().iter().any(|v| v.id == vehicle_id));
        self.empty_seats(vehicle_id);
        let Some(vehicle) = self.world.as_mut().and_then(|w| w.despawn_vehicle(vehicle_id)) else { return false };
        if let Some(physics) = &mut self.physics {
            physics.forget(vehicle_id);
        }
        self.streamer.loading.iter_mut().for_each(|p| p.vehicles.retain(|id| *id != vehicle_id));
        self.seats.forget_vehicle(vehicle_id);
        self.info(format!("vehicle {vehicle_id} ({}) taken out of the world", brief(vehicle.name.as_bytes(), VEHICLE_SHOWN)));
        if loaded {
            self.tell_everyone(&Event::RemoveVehicle { vehicle_id });
        }
        self.off_the_maps(vehicle_id);
        vehicle.gone();
        true
    }

    /// The same of many, which the log hears of in one line.
    fn remove_vehicles(&mut self, ids: &[u32]) {
        for &id in ids {
            self.empty_seats(id);
        }
        let Some([loaded, others]) = self.world.as_mut().map(|w| w.despawn_all(ids)) else { return };
        let gone: Vec<u32> = loaded.iter().chain(&others).map(|v| v.id).collect();
        if let Some(physics) = &mut self.physics {
            physics.forget_all(&gone);
        }
        let set: sw_core::hash::HashSet<u32> = gone.iter().copied().collect();
        self.streamer.loading.iter_mut().for_each(|p| p.vehicles.retain(|id| !set.contains(id)));
        self.info(format!("{} vehicles taken out of the world", gone.len()));
        for vehicle in &loaded {
            self.tell_everyone(&Event::RemoveVehicle { vehicle_id: vehicle.id });
        }
        for id in gone {
            self.seats.forget_vehicle(id);
            self.off_the_maps(id);
        }
        loaded.into_iter().chain(others).for_each(crate::vehicle::Vehicle::gone);
    }

    /// Takes a vehicle that is gone off the maps of those who have it there.
    fn off_the_maps(&mut self, vehicle_id: u32) {
        for p in &mut self.peers {
            if p.map_vehicles.remove(&vehicle_id) && p.state == PeerState::Loaded && p.update_at.is_some() {
                send_event(p, &Event::RemoveMapVehicle { vehicle_id }, &mut self.log);
            }
        }
    }

    /// `use_vehicle_button`: a player presses or lets go of something on a
    /// vehicle - the vehicle, the body, the voxel, pressed or not, the
    /// point of the part that was hit, and whether everything is let go.
    /// The button only takes note; its next tick makes of it what its
    /// kind does (`sw_core::logic`).
    fn press_button(&mut self, index: usize, body: &[u8]) {
        if body.len() < 34 {
            return;
        }
        let word = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("4 bytes"));
        let (vehicle_id, body_index, voxel) = (word(0), word(4), [word(8) as i32, word(12) as i32, word(16) as i32]);
        let point = [f32::from_bits(word(21)), f32::from_bits(word(25)), f32::from_bits(word(29))];
        let (pressed, release_all) = (body[20] != 0, body[33] != 0);
        // `sub_140698FF0` case 0xA: unless everything is let go,
        // `onButtonPress(vehicle_id, peer_id, button_name, is_pressed)`
        // with the name the request carries (`sub_1404DCC60`), whether or
        // not the vehicle has such a button.
        if !release_all {
            let name = sw_proto::buffer::Reader::new(&body[34..]).string();
            let peer = self.peers[index].peer_id;
            self.addon_event(
                "onButtonPress",
                vec![
                    sw_script::addon::Arg::Int(i64::from(vehicle_id)),
                    sw_script::addon::Arg::Int(if peer == u16::MAX { -1 } else { i64::from(peer) }),
                    sw_script::addon::Arg::Text(String::from_utf8_lossy(&name).into_owned()),
                    sw_script::addon::Arg::Bool(pressed),
                ],
            );
        }
        let logic = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)).and_then(|v| v.logic.as_mut());
        // The body by its index, then the voxel in it (`sub_1405F48C0`).
        let found = logic.map(|logic| logic.press_on(body_index, voxel, point, pressed, release_all).is_some());
        let what = match (release_all, pressed) {
            (true, _) => "let go of everything at",
            (false, true) => "pressed",
            (false, false) => "let go of",
        };
        let note = match found {
            Some(true) => "",
            Some(false) => ": nothing there can be pressed",
            None => ": the vehicle has no logic here",
        };
        let label = self.peers[index].label();
        self.info(format!("{label} {what} ({}, {}, {}) of vehicle {vehicle_id}{note}", voxel[0], voxel[1], voxel[2]));
    }

    /// `set_vehicle_button_float_input`: a player typed a number into a
    /// keypad - the vehicle, the body, the keypad's voxel, the number,
    /// and which of its two values (`sub_1405F4E90`, the handler of the
    /// event 27 it is passed on as). Its next tick puts it out.
    fn keypad_input(&mut self, body: &[u8]) {
        if body.len() < 28 {
            return;
        }
        let word = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("4 bytes"));
        let (vehicle_id, body_index, voxel) = (word(0), word(4), [word(8) as i32, word(12) as i32, word(16) as i32]);
        let (value, which) = (f32::from_bits(word(20)), word(24));
        let logic = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)).and_then(|v| v.logic.as_mut());
        if let Some(logic) = logic {
            logic.set_float_input_on(body_index, voxel, value, which);
        }
    }

    /// `attach_to_scope` (vehicle, body, voxel) and `detach_from_scope`:
    /// a player's character looks through a viewing scope or stops (the
    /// handlers of events 18 and 19, `sub_1405F66E0`, `sub_1405F69A0`).
    /// Both need the peer's character (0x1405F67A7, 0x1405F6A5C). A scope
    /// is taken when nobody or the same character holds it, and becomes
    /// the character's (`character+8584`, 0x1405F6975) without the one it
    /// held before being let go; letting go frees only that one
    /// (0x1405F6A85).
    fn scope(&mut self, index: usize, attach: bool, body: &[u8]) {
        let Some(who) = self.peers[index].character.as_ref().map(|c| c.id as u32) else { return };
        let Some(world) = self.world.as_mut() else { return };
        fn logic_of(world: &mut World, vehicle_id: u32) -> Option<&mut sw_core::logic::Logic> {
            world.spawned_mut().iter_mut().find(|v| v.id == vehicle_id).and_then(|v| v.logic.as_mut())
        }
        if !attach {
            if let Some((vehicle_id, signal)) = self.peers[index].scope.take() {
                if let Some(logic) = logic_of(world, vehicle_id) {
                    logic.free_scope(signal);
                }
            }
            return;
        }
        if body.len() < 20 {
            return;
        }
        let word = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("4 bytes"));
        let (vehicle_id, body_index, voxel) = (word(0), word(4), [word(8) as i32, word(12) as i32, word(16) as i32]);
        if let Some(signal) = logic_of(world, vehicle_id).and_then(|logic| logic.attach_scope_on(body_index, voxel, who)) {
            self.peers[index].scope = Some((vehicle_id, signal));
        }
    }

    /// The requests of the custom menu, the map and the island signs.
    /// Those that change the game for everybody are for admins when the
    /// menu is locked (`settings_menu_lock`), as in the original; what is
    /// refused is said so in the log, once per kind.
    fn menu(&mut self, index: usize, type_id: u32, body: &[u8]) {
        self.menu_from(Some(index), type_id, body);
    }

    /// [`Sessions::menu`] from a peer, or with `None` from the host itself
    /// (what an addon's `server.setGameSetting` queues, `game+1472`), which
    /// may do everything.
    fn menu_from(&mut self, who: Option<usize>, type_id: u32, body: &[u8]) {
        let label = who.map_or_else(|| "the host (an addon)".to_owned(), |index| self.peers[index].label());
        let allowed = who.map_or(true, |index| self.peers[index].is_admin || !self.menu_locked);
        let everybody = |type_id: u32, body: &[u8]| PoolItem { type_id, body: body.to_vec() };
        // (event to everybody, kept for who joins later)
        let told: Option<(PoolItem, bool)> = match type_id {
            // purchase_island: x, y, and a client-supplied free flag. The
            // original trusts that flag; otherwise it charges purchase_cost
            // unless infinite_money is set (`c2s_requests.md`, 3.8).
            25 if body.len() >= 9 => {
                let cell = (i32::from_le_bytes(body[..4].try_into().expect("4")), i32::from_le_bytes(body[4..8].try_into().expect("4")));
                if !self.purchasable.contains(&cell) || self.owned.contains(&cell) {
                    return;
                }
                let infinite_money = self.world.as_ref().and_then(|world| world.settings()).is_some_and(|settings| settings.infinite_money);
                let free = body[8] != 0 || infinite_money;
                let price = self.tile_purchase_costs.get(&cell).copied();
                // Both an `i32` (0x14059A052 `cmp`, 0x14059A059 `jge`).
                if !free && price.is_none_or(|price| (self.money as i32) < price as i32) {
                    return;
                }
                let money = if free { self.money } else { self.money.wrapping_sub(price.unwrap_or_default()) };
                let currency = self.set_currency(i64::from(money), None);
                self.owned.insert(cell);
                if let Some(world) = &mut self.world {
                    world.set_owned(&self.owned);
                }
                if let Some(tiles) = &mut self.tiles {
                    tiles.set_owned(&self.owned);
                }
                self.tell_everyone_item(&everybody(74, &body[..8]));
                self.tell_everyone(&currency);
                self.info(format!("{label} bought the island at ({}, {})", cell.0, cell.1));
                None
            }
            // clear_fow (v1.15.33 `sub_1406EF370` case 0x2B): everybody's
            // map shows the whole world. Who joins later still finds only
            // what was discovered: event 72 is made of the tiles' own
            // record of that, which event 92 does not touch.
            43 if allowed => Some((everybody(92, &[]), false)),
            // purchase_islands_all has no gate in the original. It sets
            // unlock_all_islands and buys every remaining purchasable tile
            // for free, with event 74 followed by event 98 for each tile.
            26 => {
                let mut bought: Vec<(i32, i32)> = self.purchasable.difference(&self.owned).copied().collect();
                // Once all are, there is nothing left to do or to tell.
                let unlocked = self.world.as_ref().and_then(World::settings).is_none_or(|s| s.unlock_all_islands);
                if bought.is_empty() && unlocked {
                    return;
                }
                bought.sort_unstable();
                self.owned.extend(&bought);
                if let Some(world) = &mut self.world {
                    if let Some(mut settings) = world.settings() {
                        settings.unlock_all_islands = true;
                        world.set_settings(&settings).expect("the server settings can be encoded");
                    }
                    world.set_owned(&self.owned);
                }
                if let Some(tiles) = &mut self.tiles {
                    tiles.set_owned(&self.owned);
                }
                for (x, y) in &bought {
                    let item = everybody(74, &[x.to_le_bytes(), y.to_le_bytes()].concat());
                    self.tell_everyone_item(&item);
                    let currency = self.set_currency(i64::from(self.money), None);
                    self.tell_everyone(&currency);
                }
                self.info(format!("{label} unlocked every island: {} tile(s) more are the players'", bought.len()));
                None
            }
            // update_time_of_day: the asker is told the time as it is.
            31 => {
                let item = everybody(87, &self.time_of_day.to_le_bytes());
                if let Some(p) = who.map(|index| &mut self.peers[index]) {
                    if p.update_at.is_some() {
                        p.events.push(item);
                    }
                }
                None
            }
            // clear_all_vehicles (`sub_1406EF370` case 0x21): only the
            // records with `V+209 player_created` go (0 for an addon
            // component's vehicle and a tile's own), with
            // `onVehicleDespawn(id, -1)`, as `server.cleanVehicles`.
            33 if allowed => {
                let ids: Vec<u32> = self.world.as_ref().map_or_else(Vec::new, |w| w.records().filter(|v| v.record.player_created).map(|v| v.id).collect());
                self.despawn_vehicles(&ids, -1);
                self.info(format!("{label} cleared all vehicles: {} taken out", ids.len()));
                None
            }
            // fast_travel: a place and a flag. The traveller is told with
            // event 94, the others with teleport_player.
            34 if body.len() == 25 => {
                let place: [f64; 3] = std::array::from_fn(|k| f64::from_le_bytes(body[8 * k..8 * k + 8].try_into().expect("8")));
                if let (true, Some(index)) = (crate::physics::placeable(place), who) {
                    self.move_player(index, place, body[24]);
                }
                None
            }
            // set_time_of_day: the time itself; _percent: the share of the
            // day gone, which is 3600 ticks for each minute a day is set
            // to last (`sub_1401CE2D0`).
            30 if allowed && body.len() == 4 => {
                self.time_of_day = u32::from_le_bytes(body.try_into().expect("4"));
                Some((everybody(87, body), true))
            }
            49 if allowed && body.len() == 4 => {
                let share = f32::from_le_bytes(body.try_into().expect("4"));
                self.time_of_day = (self.day_ticks as f32 * share) as i32 as u32;
                Some((everybody(87, &self.time_of_day.to_le_bytes()), true))
            }
            50 if allowed && body.len() == 1 => {
                self.time_stands = body[0] == 0;
                Some((everybody(89, body), true))
            }
            // set_weather_parameters: three values of the weather, which
            // the event has in the same order, before a fourth that is
            // not the menu's and stays (`sub_1401D7DC0`).
            42 if allowed && body.len() == 12 => {
                self.sky.request(type_id, body);
                Some((everybody(90, &self.sky.event_90()), true))
            }
            // Weather on and off, the menu's switches, wind, daylight,
            // radiation: told as they came. The weather follows them.
            44 if allowed => {
                self.sky.request(type_id, body);
                Some((everybody(93, body), true))
            }
            // The menu's 33 switches. The event has them in another order
            // than the request: the request's 20th comes 24th
            // (`c2s_requests.md`, 3.9). Who may not change them has the
            // switches as they are sent back, to everybody.
            72 if body.len() == 33 => {
                if allowed {
                    let event = [&body[..19], &body[20..24], &body[19..20], &body[24..]].concat();
                    self.sky.request(type_id, &event);
                    self.menu_locked = event[0] != 0;
                    // The server's own peer takes event 135 in: the settings
                    // its ticks read (ceasefire, vehicle damage, ...) are the
                    // menu's from now on (`sub_1406A2AD0` case 136).
                    let menu = sw_proto::world::CreativeMenuSettings::from_wire(std::array::from_fn(|i| event[i] != 0));
                    self.no_respawning = !menu.respawning;
                    if let Some(world) = &mut self.world {
                        world.take_menu_switches(&menu);
                    }
                    Some((everybody(135, &event), true))
                } else {
                    self.world.as_ref().and_then(|w| w.recorded(135)).map(|now| (everybody(135, now), false))
                }
            }
            // ban_steam_id (v1.15.33 `sub_1406EF370` case 0x47): for admins,
            // locked menu or not. Whoever plays under that account is
            // disconnected, an admin of the list too; with the flag the
            // account also goes on the list of the banned.
            71 => {
                let Some(account) = body.get(..8).map(|b| u64::from_le_bytes(b.try_into().expect("8"))) else { return };
                if who.is_some_and(|index| !self.peers[index].is_admin) {
                    return;
                }
                let of_account = |p: &&Peer| p.state == PeerState::Loaded && p.account_id == account;
                self.kicks.extend(self.peers.iter().filter(of_account).map(|p| p.peer_id));
                let ban = body.get(8).is_some_and(|b| *b != 0);
                if ban {
                    self.access_changes.push(AccessChange::Ban(account));
                }
                self.info(format!("{label} {} account {account}", if ban { "banned" } else { "kicked" }));
                None
            }
            73 | 74 if allowed => {
                self.sky.request(type_id, body);
                Some((everybody(if type_id == 73 { 136 } else { 137 }, body), false))
            }
            // set_daylight_hours (`sub_140698FF0` case 0x4B): event 139 to
            // everybody; the server's own peer takes it in next tick.
            75 if allowed => {
                if let Some(value) = body.get(..4) {
                    self.day_length_asked = Some(u32::from_le_bytes(value.try_into().expect("4")));
                }
                Some((everybody(139, body), false))
            }
            // clean_radiation (0x1406EF370 case 0x61).
            97 => {
                self.contamination.clear();
                Some((everybody(159, body), false))
            }
            _ => {
                self.unhandled(&label, type_id, body);
                None
            }
        };
        if let Some((item, keep)) = told {
            self.tell_everyone_item(&item);
            if let (true, Some(world)) = (keep, &mut self.world) {
                world.replace_recorded(item);
            }
        }
    }

    /// Fast travel (`sub_140698FF0` case 0x22, 0x14069AED1): the server's
    /// copy of the character lets go of what it holds - its seat too -
    /// (`sub_140451B20`, no Lua callback), its object is put there and its
    /// entity moved there (`sub_1403EBC50`); then the player is told with
    /// event 94 and the others with 85 ([`Sessions::tell_moved`]). The
    /// entity's relayed places stay as they were: the host's copy goes back
    /// toward the last of them until the peer's place, now the new one, is
    /// relayed again (within ten ticks).
    fn move_player(&mut self, index: usize, position: [f64; 3], flag: u8) {
        let label = self.peers[index].label();
        if let Some(id) = self.peers[index].character.as_ref().map(|c| c.id as u32) {
            self.let_go_of_all(id);
            if let Some(physics) = &mut self.physics {
                physics.move_character(id, position);
            }
        }
        self.tell_moved(index, position, flag);
        self.info(format!("{label} travelled to ({:.0}, {:.0}, {:.0})", position[0], position[1], position[2]));
    }

    /// What fast travel and `teleport_vehicle` do to the player's peer
    /// (`sub_140698FF0` 0x14069AED1, `sub_140602A30` 0x140602f1c): the
    /// object of its character and its peer put there ([`Peer::put_at`]);
    /// event 94 `fast_travel` (the place and a flag) to the player and 85
    /// `teleport_player` (its id, the same) to the others.
    fn tell_moved(&mut self, index: usize, position: [f64; 3], flag: u8) {
        let sender = self.peers[index].peer_id;
        let body: Vec<u8> = position.iter().flat_map(|v| v.to_le_bytes()).chain([flag]).collect();
        let others = PoolItem { type_id: 85, body: [&sender.to_le_bytes()[..], &body].concat() };
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            p.events.push(if p.peer_id == sender { PoolItem { type_id: 94, body: body.clone() } } else { others.clone() });
        }
        let p = &mut self.peers[index];
        p.put_at(position);
        if let Some(character) = &mut p.character {
            character.transform[12..15].copy_from_slice(&position);
        }
    }

    /// `sub_140451B20` (v1.15.33 `sub_1404A56E0`) on the server's copy of a
    /// character, as far as the port keeps what it frees: both hands off
    /// the handles (`+8576`, `+8568`) and what it carries (`+8464`) put
    /// down (`session::carrying`); out of its seat
    /// (`sub_14044A400`: the seat's occupant cleared; the physics takes the
    /// seat's constraint away on the next pass), with no Lua callback; the
    /// rope it holds (`+16392`, `sub_140451120`: the soft rope destroyed,
    /// the record let go); the viewing scope it looks through (`+8584`:
    /// the scope's holder cleared, `record+1040 = 0`). Not kept here: the
    /// ladder (`+8552`), which the port does not have. Whom it carries is put
    /// down and it is by whoever carries it (`sub_1404A3A60`); the animal
    /// (`+8528`) or the creature (`+8536`) that has it lets go.
    pub(super) fn let_go_of_all(&mut self, character: u32) {
        self.hands_off(character, None);
        self.gets_up(character);
        self.put_down(character);
        if let Some(physics) = self.physics.as_mut() {
            physics.character_lets_go_of_ropes(character);
        }
        self.creature_dropped_by(character);
        self.npc_put_down(character, false);
        if let Some(carrier) = self.physics.as_ref().and_then(|p| p.carrier_of(character)) {
            self.npc_put_down(carrier, false);
        }
        self.freed_by_holder(character);
        let held = self.peers.iter_mut().find(|p| p.character.as_ref().is_some_and(|c| c.id as u32 == character)).and_then(|p| p.scope.take());
        if let (Some((vehicle_id, signal)), Some(world)) = (held, self.world.as_mut()) {
            if let Some(logic) = world.spawned_mut().iter_mut().find(|v| v.id == vehicle_id).and_then(|v| v.logic.as_mut()) {
                logic.free_scope(signal);
            }
        }
    }

    /// Event 85 `teleport_player` as the host's own peer applies it to its
    /// copy of the character of peer `peer_id` (`sub_1405FB620`): a seated
    /// one's player and character are told to the addons as getting up
    /// (`onPlayerUnsit`, `onCharacterUnsit`: `sub_1404DB010`,
    /// `sub_1404DB190`) and it lets go of its seat (`sub_140451B20`); its
    /// entity is moved there, its object with it, and the places it was
    /// relayed made that one (`physics::characters`). The streamer's
    /// `+362` (event 9 again) is the session's own here.
    pub(super) fn host_teleport(&mut self, peer_id: u16, at: [f64; 3]) {
        if !at.iter().all(|v| v.is_finite()) {
            return;
        }
        let Some(p) = self.peers.iter_mut().find(|p| p.peer_id == peer_id && p.state == PeerState::Loaded) else { return };
        let Some(character) = p.character.as_mut() else { return };
        character.transform[12..15].copy_from_slice(&at);
        let id = character.id as u32;
        if let Some(sitting) = self.seats.seat_of(id).copied() {
            self.addon_seat(id, &sitting.place, false);
        }
        self.let_go_of_all(id);
        if let Some(physics) = &mut self.physics {
            physics.teleport_character(id, at);
        }
    }

    /// `teleport_vehicle`: a player sends a vehicle back to the workbench
    /// it came from - the vehicle and a flag (`sub_140602A30`, called
    /// from `sub_140698FF0` case 0x1D with no test of the sender). For
    /// every vehicle of its spawn, whichever the flag: Lua
    /// `onVehicleTeleport(id, sender, x, y, z)` with where its record was
    /// (`sub_1404C40E0`, `record+112..+128`). With the flag each is then
    /// taken out of the world (`onVehicleDespawn(id, -1)`, `record+0`) and
    /// nobody moves. Without, each is put where the workbench put it when
    /// it was spawned, and the sender beside the workbench: a metre off
    /// the side of its interactable (`Tiles::beside_workbench`, `(1, 0, 0)`
    /// on a tile without it), whether or not he was near or seated; event
    /// 94 to him and 85 to the others and the host's own peer
    /// (no `+160` test). A loaded vehicle is unloaded at the next manager
    /// tick (event 44) and loaded again as a first spawn by the next pass
    /// (event 43).
    ///
    /// Not the original's: a vehicle that keeps no workbench is refused
    /// (the original goes on with its group's empty name and place); one
    /// saved before the area was kept, or a server without the game's
    /// tiles, puts the sender where he stood when spawning it.
    fn send_home(&mut self, index: usize, body: &[u8]) {
        let label = self.peers[index].label();
        let (Some(id), Some(&gone)) = (body.get(..4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes"))), body.get(4)) else {
            return self.unhandled(&label, 29, body);
        };
        let from = self.world.as_ref().and_then(|w| w.record(id)).map(|v| v.workbench.as_ref().map(|b| (b.home, b.stood, b.area.clone(), b.place)));
        let (home, stood, area, place) = match from {
            Some(Some(from)) => from,
            Some(None) => {
                self.info(format!("{label} asked to send vehicle {id} back to its workbench, which it did not come from"));
                return self.tell(index, "This vehicle was not spawned from a workbench and cannot be sent back to one; ?despawn removes it.");
            }
            None => return self.unhandled(&label, 29, body),
        };
        // Every vehicle of its spawn goes (`sub_140602A30`).
        let group = self.world.as_ref().map_or_else(Vec::new, |w| w.group_of(id));
        let others = if group.len() > 1 { format!(" with the {} other(s) of its spawn", group.len() - 1) } else { String::new() };
        let sender = self.peers[index].peer_id;
        let teleported = |s: &mut Self, one: u32| {
            let Some(was) = s.world.as_ref().and_then(|w| w.record(one)).map(|v| v.frame().pos) else { return };
            let [x, y, z] = was.map(sw_script::addon::Arg::Num);
            s.addon_event("onVehicleTeleport", vec![sw_script::addon::Arg::Int(i64::from(one)), sw_script::addon::Arg::Int(i64::from(sender)), x, y, z]);
        };
        if gone != 0 {
            self.info(format!("{label} sent vehicle {id} away from the map{others}"));
            for some in group.chunks(at_once(group.len())) {
                some.iter().for_each(|one| teleported(self, *one));
                self.despawn_vehicles(some, -1);
            }
            return;
        }
        // One of another's is read in a turn of its own, not behind all that
        // who sends it home has asked for.
        let asks = crate::prepare::whose(self.peers[index].account_id, sender);
        let whose = |v: &crate::vehicle::Vehicle| if v.payer() == asks { asks } else { crate::vehicle::NOBODYS | u64::from(v.group_id) };
        let mut away = Vec::new();
        for &one in &group {
            // Lua is told before the record moves.
            teleported(self, one);
            // One let go: its record put there (`V+16`), its state file
            // forgotten and its next load a first spawn (`V+212 = 1`), as
            // `sub_140602A30` does to every record of the group.
            if let Some(vehicle) = self.world.as_mut().and_then(|w| w.unloaded_mut().iter_mut().find(|v| v.id == one)) {
                vehicle.transform = vehicle.workbench.as_ref().map_or(home, |b| b.home);
                vehicle.circles = None;
                vehicle.poses.clear();
                vehicle.streamed.saved = None;
                vehicle.streamed.placed = false;
                vehicle.first_spawn = true;
                // Without its state file it is read from its document
                // again: engines off, switches as built.
                (vehicle.streamed.fresh, vehicle.streamed.fresh_for) = (true, whose(vehicle));
                away.push(one);
                continue;
            }
            // One loaded: its record put there, a first spawn again, and its
            // container flagged to unload (`S+0`, `S+69`): the next manager
            // tick takes it off every client (event 44) and deletes its
            // state file; the next pass loads it again there as a first
            // spawn (`session::streamer`).
            let Some(vehicle) = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == one)) else { continue };
            vehicle.transform = vehicle.workbench.as_ref().map_or(home, |b| b.home);
            // The bodies move on until it is let go; the place is kept for
            // then (`Kept::home`).
            vehicle.streamed.home = Some(vehicle.transform);
            vehicle.circles = None;
            // Its bodies' fires put out (`sub_1403B9040`, `c2s_requests.md`).
            if let Some(logic) = vehicle.logic.as_mut() {
                logic.extinguish_all();
            }
            vehicle.poses.clear();
            vehicle.streamed.saved = None;
            vehicle.streamed.placed = false;
            vehicle.first_spawn = true;
            vehicle.streamed.unload_now = true;
            // Its state file is deleted when it is let go (`V+212`): it
            // loads as its document has it, not as it was sailing
            // (`fresh_from_documents` when it is let go).
            (vehicle.streamed.fresh, vehicle.streamed.fresh_for) = (true, whose(vehicle));
            self.empty_seats(one);
        }
        self.fresh_from_documents(&away);
        // Its ropes to other vehicles go, those within its spawn wait for
        // it (`sub_140657B70`).
        self.part_ropes(&group, &group);
        let [x, y, z] = home.pos;
        self.info(format!("{label} sent vehicle {id} back to its workbench at ({x:.1}, {y:.1}, {z:.1}){others}"));
        // The sender beside the workbench's interactable: its peer as fast
        // travel has it, and the event 85 the others get reaches the
        // host's own peer too (no test of `+160`), which applies it.
        let beside = match self.tiles.as_mut() {
            Some(tiles) if !area.is_empty() => tiles.beside_workbench(place, &area),
            _ => stood,
        };
        if let Some(position) = beside {
            let [x, y, z] = position;
            self.info(format!("{label} is put beside the workbench at ({x:.2}, {y:.2}, {z:.2})"));
            self.tell_moved(index, position, 0);
            self.host_teleport(sender, position);
        }
    }

    /// The ropes of vehicles of a spawn that are put somewhere else, on the
    /// server and for every player (event 186).
    pub(crate) fn part_ropes(&mut self, group: &[u32], moved: &[u32]) {
        let told = self.physics.as_mut().map_or_else(Vec::new, |p| p.part_ropes(group, moved));
        for event in &told {
            self.tell_everyone(event);
        }
    }

    /// Adds an event, as it travels, to this tick's update of every peer
    /// in the game.
    /// The requests the vehicles' tools sent through the server's own peer
    /// (`physics::tools`), handled as a player's and
    /// passed on as events from peer 0: 10 `use_vehicle_button` (event 26),
    /// 9 `repair_vehicle` (event 25), 86
    /// `set_manual_door` (146), 111 `snap_rope` (184, `sub_1405FD700`).
    fn own_peer_requests(&mut self) {
        let requests = self.physics.as_mut().map_or_else(Vec::new, |p| p.take_own_requests());
        for r in requests {
            match r.type_id {
                // A tool's press: the server's copy took it in the pass
                // (`physics::tools`); here only `onButtonPress` (case 0xA,
                // unless everything is let go) before the relay.
                10 if r.body.len() >= 34 && r.body[33] == 0 => {
                    let word = |at: usize| u32::from_le_bytes(r.body[at..at + 4].try_into().expect("4 bytes"));
                    let name = sw_proto::buffer::Reader::new(&r.body[34..]).string();
                    self.addon_event(
                        "onButtonPress",
                        vec![
                            sw_script::addon::Arg::Int(i64::from(word(0))),
                            sw_script::addon::Arg::Int(0),
                            sw_script::addon::Arg::Text(String::from_utf8_lossy(&name).into_owned()),
                            sw_script::addon::Arg::Bool(r.body[20] != 0),
                        ],
                    );
                }
                9 => self.repair_vehicle(&r.body),
                86 => self.set_manual_door(&r.body),
                91 => self.extinguish_body_fire(&r.body),
                111 => self.snap_rope(&r.body),
                _ => {}
            }
            if let Some((item, _)) = relay::event(r.type_id, 0, None, &r.body) {
                self.tell_everyone_item(&item);
            }
        }
    }

    /// Request 111 `snap_rope` on the server's copy (event 183's apply,
    /// `sub_1405FD700`): vehicle, body, voxel, and whether the rope goes.
    fn snap_rope(&mut self, body: &[u8]) {
        if body.len() < 21 {
            return;
        }
        let word = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("4 bytes"));
        let (vehicle_id, index) = (word(0), word(4));
        let voxel = [word(8) as i32, word(12) as i32, word(16) as i32];
        if let Some(logic) = self.world.as_mut().and_then(|w| w.spawned_mut().iter_mut().find(|v| v.id == vehicle_id)).and_then(|v| v.logic.as_mut()) {
            logic.snap_rope(index, voxel, body[20] != 0);
        }
    }

    /// Request 83 `use_rope_hook` on the server's copy (event 34's apply,
    /// `sub_1405F3130`, `physics::ropes::held`): the sender's character
    /// takes, hangs or lets go of a rope at a hook with the item in its
    /// hand; its slot changes as the event's apply changes it.
    fn use_rope_hook(&mut self, index: usize, body: &[u8]) {
        let Some(ev) = crate::physics::UseHook::read(body) else { return };
        let Some(character) = self.peers[index].character.as_ref() else { return };
        let id = character.id as u32;
        let active = match &character.body {
            sw_proto::object::Body::Character { character, .. } => {
                let k = character.inventory.active_item_index;
                (1..=crate::character::SLOTS as i32).contains(&k).then(|| character.inventory.items[k as usize - 1])
            }
            _ => None,
        };
        let (Some(world), Some(physics)) = (self.world.as_mut(), self.physics.as_mut()) else { return };
        let Some((slot, item)) = physics.use_rope_hook(world.spawned_mut(), id, active, &ev) else { return };
        if let Some(character) = self.peers[index].character.as_mut() {
            crate::character::set_slot(character, slot, item);
        }
    }

    fn tell_everyone_item(&mut self, item: &PoolItem) {
        for p in self.peers.iter_mut().filter(|p| p.state == PeerState::Loaded && p.update_at.is_some()) {
            p.events.push(item.clone());
        }
    }

    /// Opens a workbench's editor for a player (`s2c_use_workbench`), with
    /// the vehicle `taking` in it: that vehicle goes out of the world and
    /// back to the player as the player's client sent it. Without one the
    /// editor opens empty.
    fn open_workbench(&mut self, index: usize, zone_id: u32, taking: Option<u32>) {
        let label = self.peers[index].label();
        let Some(at) = self.peers[index].character.as_ref().map(Object::position) else { return };
        // The vehicles of its spawn go back with it: the workbench is given
        // the document they were all cut from (`sub_1405FD800`).
        let group = taking.and_then(|id| Some(self.world.as_ref()?.group_of(id))).unwrap_or_default();
        let infinite_money = self.world.as_ref().and_then(World::settings).is_some_and(|settings| settings.infinite_money);
        let mut refund = 0u32;
        let mut taken: Vec<crate::vehicle::Vehicle> = Vec::new();
        let sender = self.peers[index].peer_id;
        for some in group.chunks(at_once(group.len())) {
            let mut going = Vec::new();
            for &id in some {
                match self.return_workbench_vehicle(id) {
                    Ok((paid, _)) if !infinite_money => refund = refund.wrapping_add(paid),
                    Ok(_) => {}
                    Err(error) => {
                        self.warn(format!("vehicle {id}: could not return its contents to the workbench: {error}"));
                        continue;
                    }
                }
                self.addon_vehicle_goes(id, i64::from(sender));
                self.empty_seats(id);
                going.push(id);
            }
            taken.extend(self.world.as_mut().into_iter().flat_map(|w| w.despawn_all(&going)).flatten());
        }
        taken.sort_by_key(|v| v.id);
        // Told whether or not anything was taken, and first: the original's
        // server v1.15.33 sends 98, 56, 44 and the answer (`sub_140652850`).
        let currency = self.set_currency(i64::from(self.money.wrapping_add(refund)), None);
        self.tell_everyone(&currency);
        if let Some(physics) = &mut self.physics {
            physics.forget_all(&taken.iter().map(|v| v.id).collect::<Vec<_>>());
        }
        for vehicle in &taken {
            self.seats.forget_vehicle(vehicle.id);
            self.info(format!("{label} took vehicle {} ({}) back into workbench {zone_id}", vehicle.id, brief(vehicle.name.as_bytes(), VEHICLE_SHOWN)));
            self.off_the_maps(vehicle.id);
            self.tell_everyone(&Event::RemoveVehicle { vehicle_id: vehicle.id });
        }
        let vehicle = match taken.iter().find(|v| Some(v.id) == taking).or(taken.first()) {
            Some(vehicle) => vehicle.workbench.as_ref().map(|b| b.packed.to_vec()).unwrap_or_default(),
            None => {
                self.info(format!("{label} opened workbench {zone_id}"));
                sw_proto::pack::pack(&[])
            }
        };
        let mut position = [0u8; 24];
        for (bytes, v) in position.chunks_exact_mut(8).zip(at) {
            bytes.copy_from_slice(&v.to_le_bytes());
        }
        let peer_id = self.peers[index].peer_id;
        self.peers[index].queue.push(Message::UseWorkbench(UseWorkbench { peer_id, position, zone_id, vehicle }));
    }

    /// `c2s_request_spawn_vehicle`: a player has pressed "spawn" at a
    /// workbench. The vehicle comes in the binary form of its document,
    /// which is turned into the text form clients are given
    /// ([`sw_core::binary`]: the settings of many kinds of component do not
    /// survive that yet) and put where the workbench says. Its component
    /// bill is charged from the shared career balance.
    ///
    /// Reading the vehicle needs nothing of the world and takes seconds
    /// for a large one: with threads for it ([`Sessions::prepare_off_tick`])
    /// it is read on one of those and taken in on a later tick
    /// ([`Sessions::take_in_prepared`]); without, here and now.
    fn workbench_spawn(&mut self, index: usize, request: sw_proto::RequestSpawnVehicle) {
        let [x, y, z] = request.transform.pos;
        let peer_id = self.peers[index].peer_id;
        let account_id = self.peers[index].account_id;
        let who = self.peers[index].label();
        let name = String::from_utf8_lossy(&request.str_c0).into_owned();
        let asked = format!(
            "{who} asked to spawn {} from the workbench {} at ({x:.1}, {y:.1}, {z:.1}), {} byte(s) packed, {} kind(s) of component in the bill",
            brief(&request.str_c0, VEHICLE_SHOWN),
            brief(&request.str_b0, VEHICLE_SHOWN),
            request.blob_90.len(),
            request.entries_e8.len()
        );
        // v1.15.33 (`sub_140653720`, its first loop) does nothing for a
        // player who is neither an admin nor authorised (`+410`, `+411`),
        // nor for anybody with `vehicle_spawning` (`S+58`) off.
        let may = self.peers[index].is_admin || self.peers[index].is_auth;
        if !may || self.world.as_ref().and_then(World::settings).is_some_and(|s| !s.vehicle_spawning) {
            return self.info(format!("{asked}: not spawned, {}", if may { "vehicle_spawning is off" } else { "the player is not authorised" }));
        }
        // Not the original's: a place or a turn that is none.
        let turn = request.transform.rot.iter().map(|v| v * v).sum::<f32>();
        if !(crate::physics::placeable(request.transform.pos) && (0.25..4.0).contains(&turn)) {
            return self.info(format!("{asked}: not spawned, that is nowhere"));
        }
        if self.preparer.as_ref().is_some_and(|p| p.pending_of(peer_id) >= READ_AT_ONCE) {
            self.info(format!("{asked}: not spawned, {READ_AT_ONCE} of the player's are being read"));
            return self.tell(index, &format!("The vehicle cannot be spawned: {READ_AT_ONCE} you asked for before it are still being read."));
        }
        // Where the player stood and at which workbench, as when he asked.
        let stood = self.peers[index].character.as_ref().map(Object::position);
        let zone_id = self.peers[index].workbench;
        let place = std::array::from_fn(|k| f64::from_le_bytes(request.raw_d0[k * 8..k * 8 + 8].try_into().expect("8 bytes")));
        let spawning = Spawning {
            account_id,
            name,
            transform: request.transform,
            stood,
            zone_id,
            area: request.str_b0.clone(),
            place,
            asked,
            bill: request.entries_e8,
        };
        // The ground where it is going read ahead while it is read.
        if let Some(physics) = &mut self.physics {
            physics.ground_ahead(request.transform.pos);
        }
        let packs = if self.component_mods { request.blob_a0 } else { Vec::new() };
        if let Some(preparer) = &mut self.preparer {
            preparer.send(peer_id, account_id, request.blob_90, packs, spawning);
            return;
        }
        let order = self.catalog.as_ref().map_or(1, |c| c.brought().next());
        let came = crate::prepare::Came { packs, by: account_id, order };
        let _z = sw_core::prof::zone(sw_core::prof::Zone::SpawnOnTick);
        let started = std::time::Instant::now();
        let mut stages = crate::vehicle::Stages::default();
        let result = crate::prepare::prepare_safely(&request.blob_90, &came, self.catalog.as_mut(), &mut stages, || (), || ());
        let read = Read { order, packed: request.blob_90, result, stages, waited: None, took: started.elapsed(), started };
        self.take_in(index, spawning, read);
        self.taken_in(order);
    }

    /// The world has the vehicles of the requests up to `order`, or never
    /// will: mods' parts that only they asked for may go
    /// ([`sw_core::brought`]).
    fn taken_in(&mut self, order: u64) {
        if let Some(catalog) = &self.catalog {
            catalog.brought().taken(order);
        }
    }

    /// Takes in the vehicles the threads have finished reading, each for
    /// the player who asked for it, if he is still there.
    fn take_in_prepared(&mut self) {
        let _z = sw_core::prof::zone(sw_core::prof::Zone::TakeIn);
        let Some(preparer) = &mut self.preparer else { return };
        let finished = preparer.finished();
        for (id, made) in preparer.made() {
            if let Some(vehicle) = self.world.as_mut().and_then(|w| w.record_mut(id)) {
                vehicle.is_made(made);
            }
        }
        for done in finished {
            let started = std::time::Instant::now();
            let order = done.order;
            let index = self.peers.iter().position(|p| p.peer_id == done.peer && p.account_id == done.with.account_id);
            if let Some(index) = index.filter(|_| done.begun) {
                let read = Read { order, packed: done.packed, result: done.result, stages: done.stages, waited: Some(done.waited), took: done.took, started };
                self.take_in(index, done.with, read);
            } else {
                self.info(format!("{}: not spawned, the player left before it was read", done.with.asked));
            }
            if let Some(all) = self.preparer.as_mut().filter(|_| done.begun).map(|p| p.taken(order)) {
                self.taken_in(all);
            }
        }
    }

    /// For tests: waits until the threads have read every vehicle handed
    /// to them; the next tick takes them in.
    #[cfg(test)]
    pub(crate) fn wait_for_prepared(&mut self) {
        if let Some(preparer) = &mut self.preparer {
            preparer.wait();
        }
    }

    /// Whether vehicles are being read on the threads for it.
    pub fn preparing(&self) -> usize {
        self.preparer.as_ref().map_or(0, |p| p.pending())
    }

    /// The rest of [`Sessions::workbench_spawn`], once the vehicle is read:
    /// it is spawned, or the player is told why not.
    fn take_in(&mut self, index: usize, spawning: Spawning, read: Read) {
        let Spawning { account_id, name, transform, stood, zone_id, area, place, asked, bill } = spawning;
        let ready = match read.result {
            Ok(ready) => ready,
            Err(reason) => {
                self.warn(format!("{asked}: {reason}"));
                self.tell(index, &format!("The vehicle cannot be spawned: {reason}."));
                return;
            }
        };
        let parts: usize = ready.passed_over.values().map(|v| v.0).sum();
        ready.notes.iter().for_each(|note| self.warn(note.clone()));
        // Charged before it is built; a bill above the money is refused
        // without a word to the player, as the original does.
        let Some(cost) = self.charge_spawn(&bill) else {
            self.info(format!("{asked}: not spawned, it costs more than the money"));
            return;
        };
        self.info(asked);
        // The world's own copy knows the mods' parts by now that the
        // vehicle may have.
        if let Some(catalog) = &mut self.catalog {
            catalog.see_also(read.order);
        }
        // With a map icon in the document only the vehicles that hold one
        // are on the maps (`sub_140654240` of v1.15.33), else all are.
        let records: Vec<crate::vehicle::Record> = match ready.definitions.iter().any(|d| d.icon_name.is_some()) {
            true => ready.definitions.iter().map(|d| crate::vehicle::Record { on_map: d.icon_name.is_some(), ..Default::default() }).collect(),
            false => Vec::new(),
        };
        let Some(ids) = self.spawn_vehicles_with(&name, ready.definitions, transform, &records) else {
            self.tell(index, "There is no world to spawn into.");
            return;
        };
        let id = ids[0];
        // Not the original's: it waits for the streamer's next pass, 0 to 60
        // ticks away, before the vehicle is loaded and told to anyone. A
        // player who just spawned at a workbench is next to it, so the pass
        // runs in the next tick instead (up to a second sooner).
        self.streamer.pass_next_tick();
        let peer = Some(self.peers[index].peer_id);
        // Who spawned them gets them whole wherever he is (`--scripts-near`).
        for one in &ids {
            crate::sparse::note_owner(*one, self.peers[index].peer_id);
            if let Some(vehicle) = self.world.as_mut().and_then(|w| w.record_mut(*one)) {
                vehicle.owner = account_id;
            }
        }
        for one in &ids {
            self.addon_vehicle_spawned(*one, peer, cost);
        }
        self.addon_group_spawned(id, peer, cost);
        // Then the money to every peer but the host (`sub_14015E930`, event
        // 98) and, when the request names a workbench area (`str@176`), the
        // warehouse row of the tile of its place (`raw24@208`, `sub_14047FD00`
        // making it, `sub_14015E9E0`: event 169).
        let currency = self.set_currency(i64::from(self.money), None);
        self.tell_everyone(&currency);
        if !area.is_empty() {
            let tile = crate::tiles::tile_of(place);
            if let Some(world) = self.world.as_mut() {
                let row = world.tile_inventory(tile);
                let item = crate::world::World::tile_inventory_item(tile, row);
                self.tell_everyone_item(&item);
            }
        }
        // Kept as it came, to hand back when the vehicle is taken into the
        // workbench again: the editor reads the form it wrote. Every
        // vehicle of the spawn came from it.
        let from = crate::vehicle::FromWorkbench { home: transform, stood, zone_id, area, place, packed: std::sync::Arc::new(read.packed) };
        if let Some(world) = &mut self.world {
            for one in &ids {
                world.set_workbench(*one, from.clone());
            }
        }
        // Its first fill, from the tile's stock when it pays for it.
        for &one in &ids {
            self.fill_from_stock(one);
        }
        if ids.len() > 1 {
            self.info(format!("vehicle {id}: the document is cut into {} vehicles, {id} to {}, one for each group of bodies that nothing joins", ids.len(), ids[ids.len() - 1]));
        }
        let here = read.started.elapsed();
        if parts > 0 {
            let kinds: Vec<&str> = ready.passed_over.keys().map(String::as_str).collect();
            self.info(format!(
                "vehicle {id}: the settings of {parts} component(s) were passed over and are as new on clients: {}",
                kinds.join(", ")
            ));
        }
        // What it cost, and what of that held the tick up.
        let on_tick = match read.waited {
            Some(waited) => format!(
                "read on a thread of its own after {} ms in line; {:.1} ms on the tick to take it in",
                waited.as_millis(),
                here.as_secs_f64() * 1000.0
            ),
            None => format!("all of it on the tick, {:.1} ms with taking it in", here.as_secs_f64() * 1000.0),
        };
        self.info(format!(
            "vehicle {id}: read in {} ms, its stages {} ms together (slowest: {}); {on_tick}",
            read.took.as_millis(),
            read.stages.total().as_millis(),
            read.stages.slowest(3)
        ));
    }

    /// Something has come from `peer_id`.
    fn heard(&mut self, peer_id: PeerId) {
        let now_ms = self.now_ms;
        let mut resumed = None;
        if let Some(p) = self.peers.iter_mut().find(|p| p.peer_id == peer_id) {
            if p.silent {
                p.silent = false;
                resumed = Some(format!(
                    "{} is sending again after {:.1} s of silence",
                    p.label(),
                    now_ms.saturating_sub(p.last_packet_ms) as f64 / 1000.0
                ));
            }
            p.packets += 1;
            p.last_packet_ms = now_ms;
        }
        if let Some(text) = resumed {
            self.info(text);
        }
    }

    fn who(&self, peer_id: PeerId) -> String {
        match self.peer(peer_id) {
            Some(p) => p.label(),
            None => format!("peer {peer_id}"),
        }
    }

    /// The messages of a packet; none if it is cut short.
    fn decode_packet(&mut self, peer_id: PeerId, data: &[u8]) -> VecDeque<Message> {
        let decoded = sw_proto::decode(data);
        let who = self.who(peer_id);
        if self.trace && !is_routine_packet(&decoded) {
            let mut text = format!("{who} -> {} bytes: {}", data.len(), message_names(&decoded.messages));
            if !decoded.is_clean() {
                let _ = write!(
                    text,
                    "; stopped: {:?}, truncated: {}, trailing: {}, bytes: {}",
                    decoded.stop,
                    decoded.truncated,
                    decoded.trailing,
                    hex(data, 96)
                );
            }
            self.log.push(Entry::new(Level::Debug, text));
        }
        if decoded.truncated {
            self.counters.malformed_packets += 1;
            if worth_logging(self.counters.malformed_packets) {
                self.warn(format!(
                    "{who}: dropped a malformed packet ({} bytes: {}); {} so far",
                    data.len(),
                    hex(data, 48),
                    self.counters.malformed_packets
                ));
            }
            return VecDeque::new();
        }
        decoded.messages.into()
    }

    /// Handles messages of `peer_id`, for as long as its share of the tick
    /// lasts (`patience`), and returns the rest.
    fn handle_messages(
        &mut self,
        cfg: &ServerConfig,
        verifier: &dyn TicketVerifier,
        peer_id: PeerId,
        account_id: u64,
        mut messages: VecDeque<Message>,
        out: &mut Vec<Outgoing>,
    ) -> VecDeque<Message> {
        let mut since = std::time::Instant::now();
        while let Some(msg) = messages.pop_front() {
            match (self.peer_index(peer_id), msg) {
                (existing, Message::Handshake(hs)) => {
                    let may_join = self.patience.may_join(account_id, self.now_ms);
                    if let Some(i) = existing {
                        // The original passes over the handshake of who is in
                        // (`sub_1406EB230`, case 1). Here a client that starts
                        // its session anew on a live connection, and would
                        // wait forever for a reply, is let in again; but it
                        // sees the world sent anew each time, so not at once.
                        if !may_join || !patience::Patience::may_rejoin(self.peers[i].joined_ms, self.now_ms) {
                            continue;
                        }
                        self.remove_peer(i, verifier, LeaveCause::Rejoin);
                    }
                    let connected: Vec<u64> = self.peers.iter().map(|p| p.account_id).collect();
                    let answer = if may_join {
                        handshake::evaluate(cfg, &hs, account_id, &connected, verifier)
                    } else {
                        Err(sw_proto::FailReason::AlreadyConnected)
                    };
                    match answer {
                        Ok(()) => self.accept(cfg, peer_id, account_id, hs),
                        Err(reason) => {
                            self.warn(format!(
                                "peer {peer_id}: handshake refused: {reason:?} (code {}); account {account_id}, name {}, version {}",
                                reason as u32,
                                brief(&hs.name, NAME_SHOWN),
                                brief(&hs.version, NAME_SHOWN),
                            ));
                            let reply = FailHandshake {
                                reason: reason as u32,
                                version: PROTOCOL_VERSION.as_bytes().to_vec(),
                            };
                            out.push(Outgoing {
                                peer_id,
                                raw: Vec::new(),
                                messages: vec![Message::FailHandshake(reply)],
                                bulk: Vec::new(),
                                close: true,
                            });
                            // Nothing else from this connection is processed.
                            self.patience.closing(peer_id);
                            return VecDeque::new();
                        }
                    }
                }
                (None, _) => self.counters.unauthenticated_messages += 1,
                (Some(i), Message::SetLoaded) => {
                    let was = self.peers[i].state;
                    self.loaded(cfg, i);
                    if was != PeerState::Loaded && self.peers[i].state == PeerState::Loaded {
                        let p = self.peers[i].clone();
                        self.addon_player("onPlayerJoin", &p);
                    }
                }
                (Some(i), Message::Disconnect) => {
                    self.remove_peer(i, verifier, LeaveCause::Quit);
                    out.push(Outgoing { peer_id, raw: Vec::new(), messages: Vec::new(), bulk: Vec::new(), close: true });
                    self.patience.closing(peer_id);
                    return VecDeque::new();
                }
                (Some(i), Message::Request(mut r)) => {
                    let mut items = std::mem::take(&mut r.requests.items).into_iter();
                    while let Some(request) = items.next() {
                        #[cfg(test)]
                        let began = tests::fuzz::began(self, &request);
                        self.request(i, request);
                        #[cfg(test)]
                        tests::fuzz::ended(self, began);
                        if self.patience.took(account_id, &mut since) && items.len() > 0 {
                            r.requests.items = items.collect();
                            messages.push_front(Message::Request(r));
                            return messages;
                        }
                    }
                    if let Some(rest) = r.requests.rest {
                        self.counters.unknown_requests += rest.count as u64;
                        let type_id = rest.first_type().unwrap_or(0);
                        let seen = self.unknown_request_types.entry(type_id).or_insert(0);
                        *seen += 1;
                        if worth_logging(*seen) {
                            let seen = *seen;
                            let who = self.who(peer_id);
                            self.warn(format!(
                                "{who}: request type {type_id} is not ported; {} item(s) left undecoded: {} (seen {seen} time(s))",
                                rest.count,
                                hex(&rest.bytes, 96)
                            ));
                        }
                    }
                }
                (Some(i), Message::RequestSpawnVehicle(request)) => self.workbench_spawn(i, request),
                // `sub_1406EB230` case 15: while it loads, and once.
                (Some(i), Message::RequestModFileDownload { .. }) => {
                    let p = &mut self.peers[i];
                    if p.state == PeerState::Handshaken && !std::mem::replace(&mut p.asked_for_mods, true) {
                        self.mod_requests.push(peer_id);
                    }
                }
                (Some(_), other) => {
                    self.counters.unhandled_messages += 1;
                    if worth_logging(self.counters.unhandled_messages) {
                        let who = self.who(peer_id);
                        self.warn(format!("{who}: no handler for {}", message_name(&other)));
                    }
                }
            }
            if self.patience.took(account_id, &mut since) && !messages.is_empty() {
                return messages;
            }
        }
        messages
    }
}

/// Whether a box in the world's axes (low, high) meets an area: a box of
/// `size` about the area's place, turned with its transform (columns then
/// place), as `sub_1400D8470` tests two boxes: by the separating axes - the
/// three of each and the nine crossings.
fn in_area(m: &[f64; 16], size: [f32; 3], (low, high): ([f64; 3], [f64; 3])) -> bool {
    let unit = |v: [f64; 3]| {
        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if l > 0.0 { v.map(|x| x / l) } else { v }
    };
    let a_axes = [unit([m[0], m[1], m[2]]), unit([m[4], m[5], m[6]]), unit([m[8], m[9], m[10]])];
    let a_half = size.map(|v| f64::from(v) * 0.5);
    let a_centre = [m[12], m[13], m[14]];
    let b_axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let b_half = [0, 1, 2].map(|k| (high[k] - low[k]) * 0.5);
    let b_centre = [0, 1, 2].map(|k| (high[k] + low[k]) * 0.5);
    let dot = |x: [f64; 3], y: [f64; 3]| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
    let cross = |x: [f64; 3], y: [f64; 3]| [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]];
    let d = [0, 1, 2].map(|k| b_centre[k] - a_centre[k]);
    let separates = |axis: [f64; 3]| {
        if dot(axis, axis) < 1e-12 {
            return false;
        }
        let ra: f64 = (0..3).map(|i| a_half[i] * dot(a_axes[i], axis).abs()).sum();
        let rb: f64 = (0..3).map(|i| b_half[i] * dot(b_axes[i], axis).abs()).sum();
        dot(d, axis).abs() > ra + rb
    };
    let mut axes: Vec<[f64; 3]> = a_axes.iter().chain(b_axes.iter()).copied().collect();
    for a in a_axes {
        for b in b_axes {
            axes.push(cross(a, b));
        }
    }
    !axes.into_iter().any(separates)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::handshake::tests::{good_handshake, AnyTicket, OneTicket};
    use sw_proto::{ClientRequest, FailReason, Requests};

    mod addon_numbers;
    mod bounds;
    mod builds;
    pub(super) mod fuzz;
    mod hostile;
    mod struck;

    fn packet(msgs: &[Message]) -> Vec<u8> {
        sw_proto::encode(msgs).unwrap()
    }

    pub(crate) fn request(peer_id: PeerId, items: Vec<Request>) -> Message {
        Message::Request(ClientRequest { peer_id, requests: Requests { items, rest: None } })
    }

    /// Runs one tick in which `peer` sends `msgs`; returns everything sent.
    pub(crate) fn tick(s: &mut Sessions, cfg: &ServerConfig, peer: PeerId, account: u64, msgs: &[Message]) -> Vec<Outgoing> {
        let now = (s.network_tick() as u64 + 1) * 16;
        s.begin_tick(now, 16);
        let mut out = if msgs.is_empty() {
            Vec::new()
        } else {
            s.handle_packet(cfg, &AnyTicket, peer, account, &packet(msgs))
        };
        out.extend(s.end_tick());
        out
    }

    fn join(s: &mut Sessions, cfg: &ServerConfig, peer: PeerId, account: u64) -> Vec<Outgoing> {
        tick(s, cfg, peer, account, &[Message::Handshake(good_handshake())])
    }

    pub(crate) fn texts(s: &mut Sessions) -> Vec<String> {
        s.take_log().into_iter().map(|e| format!("{} {}", e.level, e.text)).collect()
    }

    #[test]
    fn accepted_handshake_echoes_the_peer_id() {
        let cfg = ServerConfig { max_players: 8, dlc_arid: true, ..ServerConfig::default() };
        let mut s = Sessions::new();
        let mut hs = good_handshake();
        hs.dlc_flags = handshake::DLC_ARID;
        let out = tick(&mut s, &cfg, 10, 42, &[Message::Handshake(hs)]);
        assert_eq!(out.len(), 1);
        assert!(!out[0].close);
        let [Message::ServerHandshake(reply)] = &out[0].messages[..] else { panic!("wrong reply") };
        assert_eq!(reply.peer_id, 10);
        assert_eq!(reply.max_players, 8);
        assert_eq!(reply.dlc_flags, handshake::DLC_ARID);
        assert_eq!(s.peer(10).unwrap().state, PeerState::Handshaken);
        assert_eq!(texts(&mut s), ["INFO peer 10 \"player\" joined, account 42, dlc 0x2; 1 player(s) online"]);
    }

    #[test]
    fn rejected_handshake_closes_with_reason_and_version() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        let verifier = OneTicket { ticket: vec![1], account_id: 1 };
        s.begin_tick(0, 16);
        let out = s.handle_packet(&cfg, &verifier, 10, 42, &packet(&[Message::Handshake(good_handshake())]));
        assert_eq!(
            out,
            vec![Outgoing {
                peer_id: 10,
                raw: Vec::new(),
                messages: vec![Message::FailHandshake(FailHandshake {
                    reason: FailReason::AuthFailed as u32,
                    version: b"v1.15.33".to_vec(),
                })],
                bulk: Vec::new(),
                close: true,
            }]
        );
        assert!(s.end_tick().is_empty());
        assert!(s.peers().is_empty());
        let log = texts(&mut s);
        assert_eq!(log.len(), 1);
        assert!(log[0].starts_with("WARN peer 10: handshake refused: AuthFailed (code 9); account 42"));
    }

    #[test]
    fn set_loaded_gets_tick_update_and_player_list_in_one_packet() {
        let cfg = ServerConfig { admins: vec![42], ..ServerConfig::default() };
        let mut s = Sessions::new();
        join(&mut s, &cfg, 1, 42);
        join(&mut s, &cfg, 2, 43);
        let out = tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded, request(2, vec![])]);
        assert_eq!(out.len(), 1);
        let tick_now = s.network_tick();
        assert_eq!(tick_now, 3);
        let [Message::SetNetworkTick { tick: sent_tick, .. }, Message::Update(update), Message::ConnectedPlayers(players)] =
            &out[0].messages[..]
        else {
            panic!("got {:?}", out[0].messages)
        };
        assert_eq!(*sent_tick, tick_now - 1);
        assert_eq!((update.tick, update.delta_ms), (tick_now, 0));
        assert_eq!(update.events.events().unwrap(), [Event::SetCurrency { dword_10: 20000, dword_14: 5 }]);
        assert_eq!(players.len(), 2);
        assert_eq!((players[0].peer_id, &players[0].name[..]), (1, &b"player"[..]));
        assert_eq!(s.peer(2).unwrap().state, PeerState::Loaded);

        // The admin's flags show up once that peer has loaded too.
        let out = tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let to_admin = out.iter().find(|o| o.peer_id == 1).unwrap();
        let Message::ConnectedPlayers(players) = to_admin.messages.last().unwrap() else { panic!() };
        assert_eq!(players[0].flags, [false, true, true]);
        assert!(s.peer(1).unwrap().is_admin);
    }

    #[test]
    fn a_late_joiner_gets_currency_changed_by_an_addon() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_addons(&cfg, vec![(
            "Economy".into(),
            "economy".into(),
            b"function onCreate() server.setCurrency(123, 456) end".to_vec(),
        )]);
        join(&mut s, &cfg, 1, 42);
        let out = tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let update = out.iter().flat_map(|out| &out.messages).find_map(|message| match message {
            Message::Update(update) => Some(update),
            _ => None,
        }).unwrap();
        assert_eq!(update.events.events().unwrap(), [Event::SetCurrency { dword_10: 123, dword_14: 456 }]);
    }

    #[test]
    fn loaded_peers_get_an_update_every_tick() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        join(&mut s, &cfg, 1, 42);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        for expected in 3..6 {
            let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
            assert_eq!(
                out,
                vec![Outgoing {
                    peer_id: 1,
                    raw: Vec::new(),
                    messages: vec![Message::Update(Update { tick: expected, delta_ms: 16, events: Pool::default() })],
                    bulk: Vec::new(),
                    close: false,
                }]
            );
        }
        // A peer that has not loaded yet gets nothing.
        join(&mut s, &cfg, 2, 43);
        let out = tick(&mut s, &cfg, 2, 43, &[]);
        assert!(out.iter().all(|o| o.peer_id == 1));
    }

    #[test]
    fn waiting_to_spawn_is_left_unanswered_by_default() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        join(&mut s, &cfg, 1, 42);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        s.take_log();
        for _ in 0..5 {
            let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::NotifyWaitingToSpawn])]);
            let [Message::Update(u)] = &out[0].messages[..] else { panic!() };
            assert!(u.events.is_empty(), "a client told to spawn without a world crashes");
        }
        assert!(texts(&mut s)[0].ends_with("left waiting, the world it would spawn into is not sent yet"));
    }

    #[test]
    fn waiting_to_spawn_can_be_answered_after_a_delay() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.ready_to_spawn_after_ms = Some(40);
        join(&mut s, &cfg, 1, 42);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::NotifyWaitingToSpawn])]);
        let [Message::Update(u)] = &out[0].messages[..] else { panic!() };
        assert!(u.events.is_empty(), "not yet");
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
        let [Message::Update(u)] = &out[0].messages[..] else { panic!() };
        assert!(u.events.is_empty(), "16 ms later: still not");
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
        let [Message::Update(u)] = &out[0].messages[..] else { panic!() };
        assert_eq!(u.events.events().unwrap(), [Event::NotifyReadyToSpawn], "48 ms later");
    }

    #[test]
    fn waiting_to_spawn_is_answered_with_ready_to_spawn() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.ready_to_spawn_after_ms = Some(0);
        join(&mut s, &cfg, 1, 42);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        s.take_log();
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::NotifyWaitingToSpawn])]);
        let [Message::Update(u)] = &out[0].messages[..] else { panic!() };
        assert_eq!(u.events.events().unwrap(), [Event::NotifyReadyToSpawn]);
        assert_eq!(
            texts(&mut s),
            ["INFO peer 1 \"player\" is waiting to spawn", "INFO peer 1 \"player\": told it is ready to spawn"]
        );
        // Only once.
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
        let [Message::Update(u)] = &out[0].messages[..] else { panic!() };
        assert!(u.events.is_empty());
    }

    #[test]
    fn routine_requests_stay_out_of_the_log() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.trace = true;
        join(&mut s, &cfg, 1, 42);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        s.take_log();
        let stats = Request::SetNetStats { qword_10: 1, dword_18: 2, dword_1c: 3, dword_20: 4 };
        for _ in 0..50 {
            tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
            tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::UpdateVoiceState { active: false }, stats.clone()])]);
        }
        assert_eq!(texts(&mut s), Vec::<String>::new());
        // Anything else is described at debug level; what the server does
        // not act on is said so, with its bytes.
        let weather = Request::Other { type_id: 32, body: vec![7, 0, 0, 0] };
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![weather])]);
        assert_eq!(
            texts(&mut s),
            [
                "DEBUG peer 1 \"player\" -> 22 bytes: request[set_weather]",
                "INFO peer 1 \"player\" sent set_weather (type 32, 4 byte(s): 07000000), \
                 which the server does not act on yet (seen 1 time(s))",
            ]
        );
        assert_eq!(s.counters.unhandled_requests, 1);
    }

    #[test]
    fn unknown_request_types_are_reported_with_their_bytes() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        join(&mut s, &cfg, 1, 42);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        s.take_log();
        // count=1, id 3, peer 1, pool of 1: type 113 (the original has 112)
        // and 2 bytes.
        let raw = [1, 0, 0, 0, 3, 0, 0, 0, 1, 0, 1, 0, 0, 0, 113, 0, 0, 0, 0xAB, 0xCD];
        for _ in 0..12 {
            s.begin_tick(100, 16);
            s.handle_packet(&cfg, &AnyTicket, 1, 42, &raw);
            s.end_tick();
        }
        let log = texts(&mut s);
        assert_eq!(log.len(), 4, "1st, 2nd, 3rd and 10th: {log:?}");
        assert_eq!(
            log[0],
            "WARN peer 1 \"player\": request type 113 is not ported; 1 item(s) left undecoded: 71000000abcd (seen 1 time(s))"
        );
        assert_eq!(s.counters.unknown_requests, 12);
    }

    #[test]
    fn quitting_tells_the_others_and_closes_the_connection() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        join(&mut s, &cfg, 10, 42);
        join(&mut s, &cfg, 11, 43);
        join(&mut s, &cfg, 12, 44);
        tick(&mut s, &cfg, 11, 43, &[Message::SetLoaded]);
        s.take_log();
        let out = tick(&mut s, &cfg, 10, 42, &[Message::Disconnect]);
        // The one in the game is told twice, as by the original: an event in
        // its update and a message. The one still loading is not told.
        let gone = Pool::from_events(&[Event::PlayerDisconnected { peer_id: 10 }]).unwrap();
        assert_eq!(
            out,
            vec![
                Outgoing { peer_id: 10, raw: Vec::new(), messages: Vec::new(), bulk: Vec::new(), close: true },
                Outgoing {
                    peer_id: 11,
                    raw: Vec::new(),
                    messages: vec![
                        Message::Update(Update { tick: 5, delta_ms: 16, events: gone }),
                        Message::PlayerDisconnected { peer_id: 10, reason: 4 },
                    ],
                    bulk: Vec::new(),
                    close: false,
                },
            ]
        );
        assert!(s.peer(10).is_none());
        assert_eq!(texts(&mut s), ["INFO peer 10 \"player\" left; 2 player(s) online"]);
    }

    #[test]
    fn lost_connection_removes_the_player() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        join(&mut s, &cfg, 10, 42);
        s.take_log();
        assert!(s.connection_closed(10, &AnyTicket, sw_net::DisconnectReason::Timeout));
        assert!(!s.connection_closed(10, &AnyTicket, sw_net::DisconnectReason::Timeout));
        assert_eq!(
            texts(&mut s),
            ["INFO peer 10 \"player\" dropped: timed out; 1 packet(s) received, the last one 0.0 s earlier; 0 player(s) online"]
        );
    }

    #[test]
    fn every_sixteenth_tick_carries_the_player_list_statistics() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.trace = true;
        join(&mut s, &cfg, 1, 42);
        join(&mut s, &cfg, 2, 43);
        join(&mut s, &cfg, 3, 44);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        // Peer 1 reports about itself on tick 6; its tick counter, 3, is 3 behind.
        let report = Request::SetNetStats { qword_10: 3, dword_18: 144, dword_1c: 1, dword_20: 7 };
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![report])]);
        s.set_ping(1, 35);
        s.set_ping(2, -1);
        s.take_log();
        for t in 7..16 {
            let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
            assert!(out.iter().all(|o| matches!(&o.messages[..], [Message::Update(u)] if u.events.is_empty())), "tick {t}");
        }
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
        assert_eq!(s.network_tick(), 16);
        // Both peers in the game get the same three records: the server's
        // own peer, then the two of them. The one still loading gets none.
        assert_eq!(out.iter().map(|o| o.peer_id).collect::<Vec<_>>(), [1, 2]);
        for o in &out {
            let [Message::Update(u)] = &o.messages[..] else { panic!("got {:?}", o.messages) };
            assert_eq!(
                u.events.events().unwrap(),
                [
                    Event::SetNetStats(NetStats { tick_rate: 62, peer_id: 0, dword_18: 60, ..NetStats::default() }),
                    Event::SetNetStats(NetStats {
                        tick_rate: 62,
                        peer_id: 1,
                        dword_18: 144,
                        pending_updates: 1,
                        dword_20: 7,
                        dword_24: 0,
                        ticks_behind: 3,
                        dword_2c: 35,
                    }),
                    Event::SetNetStats(NetStats { tick_rate: 62, peer_id: 2, ..NetStats::default() }),
                ]
            );
        }
        // Not again until tick 32, and none of it is worth a log line.
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
        assert!(out.iter().all(|o| matches!(&o.messages[..], [Message::Update(u)] if u.events.is_empty())));
        assert_eq!(texts(&mut s), Vec::<String>::new());
    }

    /// The bytes the original sent a client at tick 512 of players'
    /// recording of 2026-11-21 11:38 (only the two event-5 records): header
    /// (one message, id 8, tick, `+17 ms`), then the pool. Its tick rate, 60,
    /// is what the 180-tick ring gives for ticks 16 and 17 ms apart.
    #[test]
    fn a_statistics_update_is_byte_for_byte_the_originals() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        join(&mut s, &cfg, 1, 42);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        s.set_ping(1, 184);
        let mut now = u64::from(s.network_tick()) * 16;
        let mut last = Vec::new();
        while s.network_tick() < 512 {
            let delta = if (s.network_tick() + 1) % 2 == 0 { 17 } else { 16 };
            now += u64::from(delta);
            s.begin_tick(now, delta);
            last = s.end_tick();
        }
        let [o] = &last[..] else { panic!("{last:?}") };
        let original = "0100000008000000000200001100000002000000\
                        050000003c00000000003c0000000000000000000000000000000000000000000000\
                        050000003c00000001000000000000000000000000000000000000000000b8000000";
        let ours: String = sw_proto::encode(&o.messages).unwrap().iter().map(|b| format!("{b:02x}")).collect();
        assert_eq!(ours, original);
    }

    #[test]
    fn only_a_peer_that_has_loaded_is_reported_silent() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        join(&mut s, &cfg, 1, 42);
        join(&mut s, &cfg, 2, 43);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        s.take_log();
        // Ten seconds of nothing from either: the one still loading is
        // expected to be quiet.
        s.begin_tick(10_000, 16);
        s.end_tick();
        assert_eq!(texts(&mut s), ["WARN peer 2 \"player\" went silent: nothing received for 3 s"]);
    }

    #[test]
    fn same_account_cannot_join_twice() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        join(&mut s, &cfg, 10, 42);
        let out = join(&mut s, &cfg, 11, 42);
        let Message::FailHandshake(f) = &out[0].messages[0] else { panic!("wrong reply") };
        assert_eq!(f.reason, FailReason::AlreadyConnected as u32);
        assert_eq!(s.peers().len(), 1);
    }

    #[test]
    fn a_new_handshake_on_a_live_peer_restarts_its_session() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        join(&mut s, &cfg, 1, 42);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        s.take_log();
        // Not right after the last (`patience`).
        join(&mut s, &cfg, 1, 42);
        assert_eq!((s.peer(1).unwrap().state, texts(&mut s)), (PeerState::Loaded, vec![]));
        s.begin_tick(11_000, 16);
        s.handle_packet(&cfg, &AnyTicket, 1, 42, &packet(&[Message::Handshake(good_handshake())]));
        let out = s.end_tick();
        let [Message::ServerHandshake(reply)] = &out[0].messages[..] else { panic!("got {:?}", out[0].messages) };
        assert_eq!(reply.peer_id, 1);
        assert_eq!(s.peer(1).unwrap().state, PeerState::Handshaken);
        assert_eq!(
            texts(&mut s)[2..],
            [
                "INFO peer 1 \"player\" is rejoining (sent a new handshake); 0 player(s) online",
                "INFO peer 1 \"player\" joined, account 42, dlc 0x0; 1 player(s) online",
            ]
        );
    }

    #[test]
    fn messages_before_handshake_are_ignored() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        let out = tick(&mut s, &cfg, 10, 42, &[Message::SetLoaded, Message::Disconnect]);
        assert!(out.is_empty());
        assert_eq!(s.counters.unauthenticated_messages, 2);
        assert!(s.peers().is_empty());
    }

    #[test]
    fn truncated_packets_are_dropped_whole_and_reported() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        let mut bytes = packet(&[Message::Handshake(good_handshake())]);
        bytes.truncate(bytes.len() - 3);
        s.begin_tick(0, 16);
        assert!(s.handle_packet(&cfg, &AnyTicket, 10, 42, &bytes).is_empty());
        assert_eq!(s.counters.malformed_packets, 1);
        assert!(s.peers().is_empty());
        let log = texts(&mut s);
        assert!(log[0].starts_with("WARN peer 10: dropped a malformed packet ("), "{log:?}");
    }

    #[test]
    fn trace_describes_packets_without_secrets() {
        let cfg = ServerConfig { password: "hunter2".to_owned(), ..ServerConfig::default() };
        let mut s = Sessions::new();
        s.trace = true;
        let mut hs = good_handshake();
        hs.password = b"hunter2".to_vec();
        let out = tick(&mut s, &cfg, 3, 42, &[Message::Handshake(hs)]);
        assert_eq!(out.len(), 1);
        let log = texts(&mut s);
        assert_eq!(log.len(), 3, "{log:?}");
        assert!(log[0].starts_with("DEBUG peer 3 -> "));
        assert!(log[0].contains(
            "handshake(name \"player\", version \"v1.15.33\", password 7 bytes, ticket 8 hex chars, dlc 0x0)"
        ));
        assert!(log.iter().all(|l| !l.contains("hunter2") && !l.contains("DEADBEEF")));
        assert_eq!(log[2], "DEBUG peer 3 \"player\" <- handshake(peer 3)");
    }

    // ------------------------------------------------------------- replay

    use crate::replay::tests::{sample, words};

    /// Sessions replaying the miniature recording: world at tick 452, an
    /// update at 453, "ready to spawn" at 490, an update at 575.
    fn replaying() -> Sessions {
        let mut s = Sessions::new();
        s.set_replay(sample());
        s
    }

    fn recorded(peer_id: PeerId, bytes: Vec<u8>) -> Outgoing {
        Outgoing { peer_id, raw: vec![bytes], messages: Vec::new(), bulk: Vec::new(), close: false }
    }

    /// What a replayed peer gets on a tick for which nothing was recorded.
    fn empty_update(peer_id: PeerId, tick: u32) -> Outgoing {
        Outgoing {
            peer_id,
            raw: Vec::new(),
            messages: vec![Message::Update(Update { tick, delta_ms: 16, events: Pool::default() })],
            bulk: Vec::new(),
            close: false,
        }
    }

    #[test]
    fn replay_sends_the_recording_in_place_of_generated_data() {
        let cfg = ServerConfig::default();
        let mut s = replaying();
        // The client is told it is the recorded peer (1) and says so in its
        // requests; the connection layer's own id for it (7) is unrelated.
        let idle = [request(1, vec![])];
        let out = join(&mut s, &cfg, 7, 42);
        assert_eq!(out, [recorded(7, words(&[1, 7, 0x55, 1, 0x66, 4, 0, 0]))]);

        let out = tick(&mut s, &cfg, 7, 42, &[Message::SetLoaded, request(1, vec![])]);
        assert_eq!(out, [recorded(7, s.replay().unwrap().world.clone())], "nothing generated goes with it");
        assert_eq!(s.peer(7).unwrap().state, PeerState::Loaded);

        // Ticks are numbered on from the recorded world, which was tick 452.
        let out = tick(&mut s, &cfg, 7, 42, &idle);
        assert_eq!(out, [recorded(7, words(&[1, 8, 453, 16, 1, 104, 7]))], "our delta, not the recorded 3 ms");
        for t in 454..490 {
            assert_eq!(tick(&mut s, &cfg, 7, 42, &idle), [empty_update(7, t)]);
        }
        // "Ready to spawn" was recorded at 490, but this client has not asked.
        for t in 490..495 {
            assert_eq!(tick(&mut s, &cfg, 7, 42, &idle), [empty_update(7, t)]);
        }
        // It asks during tick 495 and is answered on the next one.
        let asks = [request(1, vec![Request::NotifyWaitingToSpawn])];
        assert_eq!(tick(&mut s, &cfg, 7, 42, &asks), [empty_update(7, 495)]);
        assert_eq!(tick(&mut s, &cfg, 7, 42, &idle), [recorded(7, words(&[1, 8, 496, 16, 1, 9]))]);
        // What followed keeps its distance: 85 ticks after "ready to spawn".
        for t in 497..581 {
            assert_eq!(tick(&mut s, &cfg, 7, 42, &idle), [empty_update(7, t)]);
        }
        assert_eq!(tick(&mut s, &cfg, 7, 42, &idle), [recorded(7, words(&[1, 8, 581, 16, 2, 77, 1, 2]))]);
        for t in 582..585 {
            assert_eq!(tick(&mut s, &cfg, 7, 42, &idle), [empty_update(7, t)]);
        }

        assert_eq!(
            texts(&mut s),
            [
                "INFO peer 7 \"player\" joined, account 42, dlc 0x0; 1 player(s) online; \
                 sent the recorded handshake reply, in which it is peer 1",
                "INFO peer 7 \"player\" finished loading; sending the recorded world, 50 bytes, tick 452",
                "INFO peer 7 \"player\": the recording is at \"ready to spawn\"; holding it until the client asks",
                "INFO peer 7 \"player\" is waiting to spawn",
                "INFO peer 7 \"player\": told it is ready to spawn (recorded)",
                "INFO peer 7 \"player\": the recording has been replayed to its end; only empty updates from here on",
            ]
        );
    }

    #[test]
    fn replay_answers_at_once_a_client_that_asked_early() {
        let cfg = ServerConfig::default();
        let mut s = replaying();
        join(&mut s, &cfg, 1, 42);
        // A real client asks to spawn right after it has loaded.
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::NotifyWaitingToSpawn])]);
        for t in 454..490 {
            assert_eq!(tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]), [empty_update(1, t)]);
        }
        // Still not before its place in the recording.
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
        assert_eq!(out, [recorded(1, words(&[1, 8, 490, 16, 1, 9]))]);
        assert!(!texts(&mut s).iter().any(|l| l.contains("holding")));
    }

    #[test]
    fn replayed_clients_are_each_alone_in_the_recording() {
        let cfg = ServerConfig::default();
        let mut s = replaying();
        join(&mut s, &cfg, 7, 42);
        join(&mut s, &cfg, 8, 43);
        tick(&mut s, &cfg, 7, 42, &[Message::SetLoaded]);
        // Each has its own place in the recording.
        let out = tick(&mut s, &cfg, 8, 43, &[Message::SetLoaded]);
        assert_eq!(
            out,
            [recorded(7, words(&[1, 8, 453, 16, 1, 104, 7])), recorded(8, s.replay().unwrap().world.clone())]
        );
        // One leaves: the other, which believes it is the same peer 1, is not
        // told that anybody disconnected.
        let out = tick(&mut s, &cfg, 8, 43, &[Message::Disconnect]);
        assert_eq!(
            out,
            [Outgoing { peer_id: 8, raw: Vec::new(), messages: Vec::new(), bulk: Vec::new(), close: true }, empty_update(7, 454)]
        );
    }

    #[test]
    fn replay_trace_names_every_recorded_packet() {
        let cfg = ServerConfig::default();
        let mut s = replaying();
        s.trace = true;
        join(&mut s, &cfg, 7, 42);
        tick(&mut s, &cfg, 7, 42, &[Message::SetLoaded]);
        s.take_log();
        tick(&mut s, &cfg, 7, 42, &[request(1, vec![])]);
        assert_eq!(
            texts(&mut s),
            ["DEBUG peer 7 \"player\" <- recorded packet 1 of 3: 28 bytes, 1 event(s), first type 104, \
              recorded at tick 453, sent as tick 453"]
        );
        // Ticks with nothing recorded stay out of the log, as without replay.
        tick(&mut s, &cfg, 7, 42, &[request(1, vec![])]);
        assert_eq!(texts(&mut s), Vec::<String>::new());
    }

    // -------------------------------------------------------------- world

    /// Sessions with the miniature world of `world::tests`: seed 29718,
    /// seven events of world data, players spawn at (-56.5, 25, -0.5).
    pub(crate) fn in_world() -> Sessions {
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample());
        s
    }

    pub(crate) fn named(name: &str) -> Message {
        let mut hs = good_handshake();
        hs.name = name.as_bytes().to_vec();
        Message::Handshake(hs)
    }

    fn event_list(update: &Update) -> Vec<Event> {
        update.events.events().expect("only ported event types")
    }

    /// A world made of the game's files: what lies on a tile is told to a
    /// player when the streamer finds it, and the tile's own vehicle put
    /// there as the tile is activated, once.
    #[test]
    fn a_new_worlds_objects_and_vehicles_come_to_the_player() {
        let rom = crate::generate::tests::small_game("session");
        let cfg = ServerConfig { seed: 7, max_players: 8, ..ServerConfig::default() };
        let world = crate::generate::generate(&rom, &crate::generate::Plan::of(&cfg, 0)).unwrap();
        let mut s = Sessions::new();
        s.set_definitions(Catalog::new(rom.join("data").join("definitions")));
        s.set_world(world);
        s.set_game(Some(rom.as_path()), false, 30);
        let strewn = s.streamer.away.len();
        assert!(strewn > 1);
        assert_eq!(s.purchasable.len(), 2);
        join(&mut s, &cfg, 5, 42);
        tick(&mut s, &cfg, 5, 42, &[Message::SetLoaded, request(5, vec![])]);
        assert_eq!(s.peer(5).unwrap().character().unwrap().position(), [5.0, 24.0, -7.0], "at the start tile's marker");
        // Who respawns stands there too, wherever he was.
        assert_eq!(s.owned.len(), 1);
        assert_eq!(s.respawn_place([700.0, 3.0, 900.0]), Some([5.0, 24.0, -7.0]));
        let mut told = Vec::new();
        for _ in 0..200 {
            for out in tick(&mut s, &cfg, 5, 42, &[request(5, vec![])]) {
                for m in &out.messages {
                    if let Message::Update(u) = m {
                        told.extend(event_list(u));
                    }
                }
            }
        }
        let beds: Vec<_> = told.iter().filter_map(|e| if let Event::AddVehicle(v) = e { Some(v) } else { None }).collect();
        let [bed] = beds[..] else { panic!("{} vehicle(s)", beds.len()) };
        assert_eq!((bed.vehicle_id, bed.group_id, bed.map_code, bed.is_static, bed.structure), (1, 1, 0, true, true));
        assert!(!bed.is_render_vehicle && bed.is_first_spawn && !bed.is_editable && !bed.is_invulnerable);
        assert!(s.loose.iter().any(|o| o.id == 1));
        assert_eq!(s.loose.len() + s.streamer.away.len(), strewn);
        // Activated once more, the tile has its vehicle already.
        s.put_tile_vehicles(0, 0);
        assert_eq!(s.world().unwrap().records().count(), 1);
        // It is no player's: "clear all vehicles" leaves it.
        assert!(!s.world().unwrap().record(1).unwrap().data().player_created);
        tick(&mut s, &cfg, 5, 42, &[request(5, vec![Request::Other { type_id: 33, body: Vec::new() }])]);
        assert!(texts(&mut s).iter().any(|l| l.ends_with("cleared all vehicles: 0 taken out")));
        assert_eq!(s.world().unwrap().records().count(), 1);
        s.peers[0].is_admin = true;
        tick(&mut s, &cfg, 5, 42, &[request(5, vec![Request::SendChatMessage { text: b"?despawn".to_vec() }])]);
        assert_eq!(s.world().unwrap().records().count(), 1, "nor does the command take it");

        // A document of two vehicles that is not fixed in place: the first
        // of them is the tile's (`sub_1404D0840`), found again when the
        // tile comes back; of two that stand there only one is left.
        assert!(s.despawn_vehicle(1));
        let bed = std::fs::read_to_string(rom.join("data/debris/bed.xml")).unwrap();
        let body = &bed[bed.find("<body ").unwrap()..bed.find("</bodies>").unwrap()];
        let two = bed.replace(" is_static=\"true\"", "").replace("</bodies>", &format!("{}</bodies>", body.replace("unique_id=\"1\"", "unique_id=\"2\"")));
        std::fs::write(rom.join("data/debris/bed.xml"), two).unwrap();
        s.read_tile_vehicles(Some(&rom));
        for _ in 0..2 {
            s.put_tile_vehicles(0, 0);
            let there: Vec<_> = s.world().unwrap().records().map(|v| (v.id, v.definition.is_static, v.definition.structure, v.record.clone())).collect();
            let of = |own: bool| crate::vehicle::Record { on_map: false, player_created: !own, editable: !own, render: !own, ..Default::default() };
            assert_eq!(there, [(2, true, false, of(true)), (3, false, false, of(false))]);
        }
        let again = s.tile_definitions["bed"][..1].to_vec();
        let at = s.world().unwrap().record(2).unwrap().transform;
        s.spawn_vehicles("bed", again, at).unwrap();
        assert_eq!(s.world().unwrap().records().count(), 3);
        s.put_tile_vehicles(0, 0);
        assert_eq!(s.world().unwrap().records().map(|v| v.id).collect::<Vec<_>>(), [2, 3]);
        std::fs::remove_dir_all(&rom).unwrap();
    }

    #[test]
    fn a_player_who_loads_is_given_the_world_with_its_own_character() {
        let cfg = ServerConfig { max_players: 8, ..ServerConfig::default() };
        let mut s = in_world();
        let out = join(&mut s, &cfg, 5, 42);
        let [Message::ServerHandshake(reply)] = &out[0].messages[..] else { panic!("got {:?}", out[0].messages) };
        assert_eq!((reply.seed, reply.peer_id, reply.max_players), (29718, 5, 8), "the world's seed, our peer");
        assert_eq!(reply.settings, [1, 1, 0, 0]);

        let out = tick(&mut s, &cfg, 5, 42, &[Message::SetLoaded, request(5, vec![])]);
        assert_eq!(out.len(), 1);
        let [Message::SetNetworkTick { tick: before, dword_14 }, Message::Update(update), Message::ConnectedPlayers(players)] =
            &out[0].messages[..]
        else {
            panic!("got {:?}", out[0].messages)
        };
        assert_eq!((*before, *dword_14, update.tick, update.delta_ms), (1, 0, 2, 0));
        let events = event_list(update);
        assert_eq!(
            events.iter().map(Event::name).collect::<Vec<_>>(),
            [
                "set_currency",
                "spawn_player",
                "set_time_of_day",
                "spawn_rogue_wave",
                "add_hud_notification",
                "init_tile",
                "set_sleep",
                "reveal_tile",
            ],
            "the recorded order, with the player's own character where the recorded one was"
        );
        // The recorded add_tile gave way to the tiles the server has
        // loaded: none before this player.
        let Event::SpawnPlayer { peer_id, object_id, data } = &events[1] else { panic!() };
        assert_eq!((*peer_id, *object_id), (5, 3133));
        let character = Object::decode(data).unwrap();
        assert_eq!((character.char_network_peer_id, character.char_steam_id), (5, 42));
        assert_eq!(character.position(), [-56.5, 25.0, -0.5]);
        assert_eq!(s.peer(5).unwrap().character(), Some(&character));
        assert_eq!(
            events[4],
            Event::AddHudNotification {
                title: b"Joined".to_vec(),
                text: b"There are 1 players connected".to_vec(),
                kind: 7
            }
        );
        assert_eq!(players.len(), 1);
        assert_eq!((players[0].peer_id, &players[0].name[..]), (5, &b"player"[..]));

        // With a world behind it, a client that asks to spawn is told to at once.
        // The streamer, on the tick after, wants the 25 around him, each
        // revealed that was not discovered.
        let out = tick(&mut s, &cfg, 5, 42, &[request(5, vec![Request::NotifyWaitingToSpawn])]);
        let [Message::Update(u)] = &out[0].messages[..] else { panic!() };
        let events = event_list(u);
        let tiles = |e: &&Event| matches!(e, Event::AddTile { .. } | Event::RevealTile { .. });
        assert_eq!(events.iter().filter(|e| !tiles(e)).cloned().collect::<Vec<_>>(), [Event::NotifyReadyToSpawn]);
        assert_eq!(events.iter().filter(|e| matches!(e, Event::AddTile { .. })).count(), 25);
        assert_eq!(events.iter().filter(|e| matches!(e, Event::RevealTile { .. })).count(), 24);
        assert!(events.contains(&Event::AddTile { x: 0, y: 0, flag: false }));

        // It then asks for the state of the tiles around it, and is given
        // what the world has for each, recorded or untouched, once the
        // tile is loaded: the world's own tile first, the open sea's one
        // every five ticks after.
        let asks = [Request::UpdateTileState { x: 0, y: 0 }, Request::UpdateTileState { x: 2, y: -2 }];
        let mut told = Vec::new();
        for k in 0..120 {
            let msgs = if k == 0 { vec![request(5, asks.to_vec())] } else { Vec::new() };
            let out = tick(&mut s, &cfg, 5, 42, &msgs);
            for o in out.iter().filter(|o| o.peer_id == 5) {
                for m in &o.messages {
                    if let Message::Update(u) = m {
                        told.extend(event_list(u).into_iter().filter(|e| matches!(e, Event::UpdateTileState { .. })).map(|e| (k, e)));
                    }
                }
            }
        }
        assert_eq!(
            told,
            [
                (1, Event::UpdateTileState { x: 0, y: 0, data: vec![0, 0x10, 0, 0] }),
                (101, Event::UpdateTileState { x: 2, y: -2, data: vec![] }),
            ]
        );
        assert_eq!(
            texts(&mut s),
            [
                "INFO peer 5 \"player\" joined, account 42, dlc 0x0; 1 player(s) online",
                "INFO peer 5 \"player\" finished loading; it is in the world as object 3133: \
                 8 event(s) sent, 1 player(s) in the game",
                "INFO tiles: 25 wanted, 0 no longer",
                "INFO peer 5 \"player\" is waiting to spawn",
                "INFO peer 5 \"player\": told it is ready to spawn",
            ]
        );
    }

    #[test]
    fn what_stands_in_the_world_follows_the_world() {
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample_with_contents());
        join(&mut s, &cfg, 1, 42);
        s.take_log();
        let out = tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let [_, Message::Update(update), _, Message::TransformStream(_)] = &out[0].messages[..] else { panic!("got {:?}", out[0].messages) };
        let names: Vec<&str> = event_list(update).iter().map(Event::name).collect();
        assert_eq!(names[names.len() - 4..], ["init_tile", "set_sleep", "reveal_tile", "add_vehicle"]);
        // Where the recorded vehicle stands follows, in the same packet.
        let stands = motions(&out, 1);
        assert!(stands.len() == 1 && stands[0].1.vehicle_id == 7 && stands[0].1.place.1 == [3.0, 4.0, 5.0], "{stands:?}");
        // The recorded object is not among them: the streamer let it go
        // while nobody was in the game (as the original keeps every object
        // in its tree until a player comes), and loads it again at its next
        // pass now that one is near.
        // The first object the server creates gets an id past the recorded ones.
        assert_eq!(s.peer(1).unwrap().character().unwrap().id, 4001);
        // The client then asks what the vehicle is made of and for its
        // state, and gets what the original answered. A vehicle the world
        // does not have is not answered.
        let asks = vec![
            Request::GetVehicleData { vehicle_id: 7 },
            Request::GetVehicleState { vehicle_id: 7 },
            Request::GetVehicleData { vehicle_id: 99 },
        ];
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, asks)]);
        let ([Message::Update(update), ..], [Message::SetVehicleData(data)]) = (&out[0].messages[..], &out[0].bulk[..]) else {
            panic!("got {:?}", out[0])
        };
        assert_eq!((data.vehicle_id, data.state.len()), (7, 446));
        // (The tile streamer wants the player's tiles on this tick.)
        assert_eq!(
            event_list(update).iter().map(Event::name).filter(|n| !matches!(*n, "add_tile" | "reveal_tile")).collect::<Vec<_>>(),
            ["set_initial_vehicle_state", "sync_vehicle_physics"]
        );
        assert_eq!(motions(&out, 1).len(), 1, "told anew where it is");
        assert_eq!(s.counters.unhandled_requests, 1);
        assert_eq!(
            texts(&mut s),
            [
                "INFO peer 1 \"player\" finished loading; it is in the world as object 4001: 8 event(s) sent \
                 and 1 for what stands in the world, 1 player(s) in the game",
                "INFO tiles: 25 wanted, 0 no longer",
                "INFO peer 1 \"player\" sent get_vehicle_data (type 27, 4 byte(s): 63000000), \
                 which the server does not act on yet (seen 1 time(s))",
            ]
        );
    }

    /// `--scripts-near`: who sits in a vehicle is told again to a client
    /// that has loaded another copy of it, for the new copy, before the old
    /// one goes; and not to one that only asks for the state again.
    #[test]
    fn who_sits_in_a_vehicle_sits_in_its_new_copy() {
        use crate::seat::SeatPlace;
        // The numbers clients know vehicles by are one book for all tests.
        let (peer, cfg) = (61_006, ServerConfig::default());
        let mut s = Sessions::new();
        s.set_world(crate::world::tests::sample_with_contents());
        tick(&mut s, &cfg, peer, 42, &[Message::Handshake(good_handshake())]);
        tick(&mut s, &cfg, peer, 42, &[Message::SetLoaded]);
        s.seats.attach(4000, SeatPlace { vehicle: 7, body: 3, voxel: [1, -2, 3] }, 0);
        let added = Event::AddVehicle(sw_proto::world::AddVehicle { vehicle_id: 7, ..Default::default() });
        let new = crate::alias::begin_swap(peer, 7, added, &[]).unwrap();
        tick(&mut s, &cfg, peer, 42, &[]);
        let sits = |vehicle: u32| [&4000u32.to_le_bytes()[..], &[0, 0], &[vehicle as i32, 3, 1, -2, 3].map(i32::to_le_bytes).concat()].concat();
        for expected in [vec![20, 44], vec![]] {
            let out = tick(&mut s, &cfg, peer, 42, &[request(peer, vec![Request::GetVehicleState { vehicle_id: new }])]);
            let items = items_to(&out, peer);
            let told: Vec<u32> = items.iter().map(|i| i.type_id).filter(|t| [20, 44].contains(t)).collect();
            assert_eq!(told, expected);
            assert_eq!(items.iter().filter(|i| i.type_id == 20 && i.body == sits(new)).count(), expected.len() / 2, "{items:?}");
        }
        crate::alias::forget_peer(peer);
    }

    #[test]
    fn a_ghost_is_told_of_like_a_real_player() {
        let cfg = ServerConfig::default();
        let mut s = in_world();
        s.add_ghost(None);
        let idle = [request(1, vec![])];
        let events_of = |out: &[Outgoing]| {
            let Some(Message::Update(u)) = out[0].messages.iter().find(|m| matches!(m, Message::Update(_))) else {
                panic!("no update in {:?}", out[0].messages)
            };
            // What the tile streamer tells (the player's tiles) aside.
            let streamed = |e: &Event| matches!(e, Event::AddTile { .. } | Event::RevealTile { .. });
            // And where the ghost looks (event 168, every fifth tick).
            let mut u = u.clone();
            if let Pool::Items(items) = &mut u.events {
                items.retain(|item| item.type_id != 168);
            }
            event_list(&u).into_iter().filter(|e| !streamed(e)).collect::<Vec<_>>()
        };
        // The ghost is in the game from the first tick. A client that loads
        // finds it there: two characters, two names, "2 players connected".
        join(&mut s, &cfg, 1, 42);
        let out = tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let [_, Message::Update(world), Message::ConnectedPlayers(players)] = &out[0].messages[..] else {
            panic!("got {:?}", out[0].messages)
        };
        let events = event_list(world);
        let spawned: Vec<u16> = events
            .iter()
            .filter_map(|e| match e {
                Event::SpawnPlayer { peer_id, .. } => Some(*peer_id),
                _ => None,
            })
            .collect();
        assert_eq!(spawned, [1, GHOST_PEER]);
        assert_eq!(players.iter().map(|p| &p.name[..]).collect::<Vec<_>>(), [&b"player"[..], &b"ghost"[..]]);
        assert!(events.iter().any(|e| matches!(e, Event::AddHudNotification { text, .. } if text == b"There are 2 players connected")));

        // Every 10th tick: where it is, on its 2 m circle around the spawn point.
        for _ in 3..10 {
            assert_eq!(events_of(&tick(&mut s, &cfg, 1, 42, &idle)), []);
        }
        let events = events_of(&tick(&mut s, &cfg, 1, 42, &idle));
        let [Event::SetPeerTransform { peer_id: GHOST_PEER, position, .. }, Event::SetAnimationState { peer_id: GHOST_PEER, .. }] =
            &events[..]
        else {
            panic!("got {events:?}")
        };
        let from_spawn = ((position[0] + 56.5).powi(2) + (position[2] + 0.5).powi(2)).sqrt();
        assert!((from_spawn - 2.0).abs() < 1e-9 && position[1] == 25.0, "at {position:?}");
        // Every 16th: its line of the player list, after the server's and ours.
        for _ in 11..16 {
            tick(&mut s, &cfg, 1, 42, &idle);
        }
        let stats: Vec<u16> = events_of(&tick(&mut s, &cfg, 1, 42, &idle))
            .iter()
            .filter_map(|e| match e {
                Event::SetNetStats(stats) => Some(stats.peer_id),
                _ => None,
            })
            .collect();
        assert_eq!(stats, [0, 1, GHOST_PEER]);

        // Half-way round it says hello.
        for _ in 17..312 {
            tick(&mut s, &cfg, 1, 42, &idle);
        }
        let events = events_of(&tick(&mut s, &cfg, 1, 42, &idle));
        assert_eq!(events, [Event::ChatMessage { text: b"hello".to_vec(), sender: b"ghost".to_vec() }]);

        // After 40 seconds it leaves: an event and a message, as for a player.
        for _ in 313..2500 {
            tick(&mut s, &cfg, 1, 42, &idle);
        }
        let out = tick(&mut s, &cfg, 1, 42, &idle);
        assert_eq!(events_of(&out), [Event::PlayerDisconnected { peer_id: GHOST_PEER }]);
        assert!(out[0].messages.contains(&Message::PlayerDisconnected { peer_id: GHOST_PEER, reason: 4 }));
        // Its character stays, as a player's does: somebody who joins now is
        // given it with what stands in the world, and no player of that name.
        let its_character = s.ghost.as_ref().unwrap().character.id as u32;
        join(&mut s, &cfg, 2, 43);
        let out = tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        let to_new = out.iter().find(|o| o.peer_id == 2).unwrap();
        let [_, Message::Update(world), Message::ConnectedPlayers(players)] = &to_new.messages[..] else {
            panic!("got {:?}", to_new.messages)
        };
        let events = event_list(world);
        assert!(matches!(events.last(), Some(Event::AddObject { object_id, .. }) if *object_id == its_character));
        assert!(!events.iter().any(|e| matches!(e, Event::SpawnPlayer { peer_id: GHOST_PEER, .. })));
        assert_eq!(players.len(), 2);
        tick(&mut s, &cfg, 2, 43, &[Message::Disconnect]);
        // And 20 seconds later it is back: connected, announced, spawned.
        for _ in 2504..3750 {
            tick(&mut s, &cfg, 1, 42, &idle);
        }
        let events = events_of(&tick(&mut s, &cfg, 1, 42, &idle));
        assert_eq!(
            events.iter().map(Event::name).collect::<Vec<_>>(),
            ["player_connected", "add_hud_notification", "spawn_player", "set_peer_transform", "set_animation_state"]
        );
        // With the setting that says so, its character goes when it does.
        s.despawn_on_leave = true;
        for _ in 3751..6250 {
            tick(&mut s, &cfg, 1, 42, &idle);
        }
        let out = tick(&mut s, &cfg, 1, 42, &idle);
        assert_eq!(
            events_of(&out),
            [Event::PlayerDisconnected { peer_id: GHOST_PEER }, Event::RemoveObject { object_id: its_character }]
        );
        assert!(out[0].messages.contains(&Message::PlayerDisconnected { peer_id: GHOST_PEER, reason: 4 }));
    }

    #[test]
    fn players_in_the_world_are_told_of_each_other() {
        let cfg = ServerConfig { admins: vec![43], ..ServerConfig::default() };
        let mut s = in_world();
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        s.take_log();
        let out = tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);

        // Alice, already playing: who connected, a notification, his character.
        let to_alice = out.iter().find(|o| o.peer_id == 1).unwrap();
        let [Message::Update(u)] = &to_alice.messages[..] else { panic!("got {:?}", to_alice.messages) };
        let events = event_list(u);
        assert_eq!((events.len(), &events[3]), (4, &Event::SetSleep { on: false }));
        assert_eq!(
            events[0],
            Event::PlayerConnected { peer_id: 2, name: b"bob".to_vec(), flag_28: false, is_admin: true, is_auth: true }
        );
        assert_eq!(
            events[1],
            Event::AddHudNotification {
                title: b"Player Joined".to_vec(),
                text: b"bob has joined the game".to_vec(),
                kind: 5
            }
        );
        let Event::SpawnPlayer { peer_id: 2, object_id: 3134, data } = &events[2] else { panic!("got {:?}", events[2]) };
        let Body::Character { character, .. } = Object::decode(data).unwrap().body else { panic!() };
        assert_eq!(character.network_name, b"bob");

        // Bob: the world with both characters in it, in the order they joined.
        let to_bob = out.iter().find(|o| o.peer_id == 2).unwrap();
        let [Message::SetNetworkTick { .. }, Message::Update(u), Message::ConnectedPlayers(players)] = &to_bob.messages[..]
        else {
            panic!("got {:?}", to_bob.messages)
        };
        let events = event_list(u);
        let spawned: Vec<(u16, u32)> = events
            .iter()
            .filter_map(|e| match e {
                Event::SpawnPlayer { peer_id, object_id, .. } => Some((*peer_id, *object_id)),
                _ => None,
            })
            .collect();
        assert_eq!(spawned, [(1, 3133), (2, 3134)]);
        assert!(events.contains(&Event::AddHudNotification {
            title: b"Joined".to_vec(),
            text: b"There are 2 players connected".to_vec(),
            kind: 7
        }));
        let flags: Vec<(&[u8], [bool; 3])> = players.iter().map(|p| (&p.name[..], p.flags)).collect();
        assert_eq!(flags, [(&b"alice"[..], [false, false, false]), (&b"bob"[..], [false, true, true])]);
        // Among them the 24 tiles of the open sea about alice.
        assert_eq!(events.iter().filter(|e| matches!(e, Event::InitTile { name, .. } if name.is_empty())).count(), 24);
        assert_eq!(
            texts(&mut s),
            ["INFO peer 2 \"bob\" finished loading (admin); it is in the world as object 3134: \
              58 event(s) sent, 2 player(s) in the game"]
        );

        // Alice leaves: Bob is told, after his update of that tick.
        let out = tick(&mut s, &cfg, 1, 42, &[Message::Disconnect]);
        let to_bob = out.iter().find(|o| o.peer_id == 2).unwrap();
        let [Message::Update(u), Message::PlayerDisconnected { peer_id: 1, .. }] = &to_bob.messages[..] else {
            panic!("got {:?}", to_bob.messages)
        };
        // Her character is not taken out: it stays where it stood.
        assert_eq!(event_list(u), [Event::PlayerDisconnected { peer_id: 1 }]);
    }

    #[test]
    fn a_player_who_comes_back_gets_the_same_character_where_it_was() {
        let cfg = ServerConfig::default();
        let (mut s, _) = two_in_the_world();
        // Alice walks off and leaves.
        let there = [-40.0, 26.0, 12.5];
        let moved = Request::SetAuthoritativeTransform { position: there, vec_28: there, parent_ids: [0, 0] };
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![moved])]);
        tick(&mut s, &cfg, 1, 42, &[Message::Disconnect]);
        assert!(s.peer(1).is_none());

        // Her character still stands there: Carol, who joins meanwhile, is
        // given it with what stands in the world, but not as a player's.
        tick(&mut s, &cfg, 3, 44, &[named("carol")]);
        let out = tick(&mut s, &cfg, 3, 44, &[Message::SetLoaded]);
        let to_carol = out.iter().find(|o| o.peer_id == 3).unwrap();
        let [_, Message::Update(world), Message::ConnectedPlayers(players)] = &to_carol.messages[..] else {
            panic!("got {:?}", to_carol.messages)
        };
        let events = event_list(world);
        let Some(Event::AddObject { object_id: 3133, data }) = events.last() else { panic!("got {:?}", events.last()) };
        let body = Object::decode(data).unwrap();
        assert_eq!(body.position(), there);
        // Without its player it is of the type the original gives it then.
        let Body::Character { character, .. } = body.body else { panic!() };
        assert_eq!(character.char_type, 1);
        let spawned: Vec<u16> = events
            .iter()
            .filter_map(|e| match e {
                Event::SpawnPlayer { peer_id, .. } => Some(*peer_id),
                _ => None,
            })
            .collect();
        assert_eq!((spawned, players.len()), (vec![2, 3], 2));
        s.take_log();

        // She joins again, on a new connection and under a new name.
        tick(&mut s, &cfg, 7, 42, &[named("alicia")]);
        let out = tick(&mut s, &cfg, 7, 42, &[Message::SetLoaded]);
        assert_eq!(
            texts(&mut s),
            [
                "INFO peer 7 \"alicia\" joined, account 42, dlc 0x0; 3 player(s) online",
                "INFO peer 7 \"alicia\" finished loading; it is in the world as object 3133, the character it left with: \
                 59 event(s) sent, 3 player(s) in the game"
            ]
        );
        // Bob is given her character again: the same object, hers, where she left it.
        let to_bob = out.iter().find(|o| o.peer_id == 2).unwrap();
        let [Message::Update(u)] = &to_bob.messages[..] else { panic!("got {:?}", to_bob.messages) };
        let events = event_list(u);
        let [Event::PlayerConnected { peer_id: 7, .. }, Event::AddHudNotification { .. }, Event::SpawnPlayer { peer_id: 7, object_id: 3133, data }, Event::SetSleep { on: false }] =
            &events[..]
        else {
            panic!("got {events:?}")
        };
        let object = Object::decode(data).unwrap();
        assert_eq!((object.char_network_peer_id, object.char_steam_id, object.position()), (7, 42, there));
        let Body::Character { character, .. } = object.body else { panic!() };
        assert_eq!((&character.network_name[..], character.char_type), (&b"alicia"[..], 0));

        // With the setting that says so, a character goes when its player
        // does, and the player starts anew on coming back.
        s.despawn_on_leave = true;
        let out = tick(&mut s, &cfg, 2, 43, &[Message::Disconnect]);
        let to_carol = out.iter().find(|o| o.peer_id == 3).unwrap();
        let [Message::Update(u), Message::PlayerDisconnected { peer_id: 2, .. }] = &to_carol.messages[..] else {
            panic!("got {:?}", to_carol.messages)
        };
        assert_eq!(event_list(u), [Event::PlayerDisconnected { peer_id: 2 }, Event::RemoveObject { object_id: 3134 }]);
        tick(&mut s, &cfg, 8, 43, &[named("bob")]);
        tick(&mut s, &cfg, 8, 43, &[Message::SetLoaded]);
        assert_eq!(s.peer(8).unwrap().character().unwrap().id, 3136);
    }

    #[test]
    fn characters_are_kept_from_one_run_to_the_next() {
        let (mut s, cfg) = two_in_the_world();
        // Alice is somewhere when the run ends; Bob has left before.
        let there = [-40.0, 26.0, 12.5];
        let moved = Request::SetAuthoritativeTransform { position: there, vec_28: there, parent_ids: [0, 0] };
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![moved])]);
        tick(&mut s, &cfg, 2, 43, &[Message::Disconnect]);
        let kept = s.characters_to_keep();
        assert_eq!(kept.iter().map(|(account, c)| (*account, c.id, c.position())).collect::<Vec<_>>(), [
            (43, 3134, [-56.5, 25.0, -0.5]),
            (42, 3133, there)
        ]);
        // What is written down comes back the same.
        let (read, unreadable) = crate::save::decode(&crate::save::encode(&kept)).unwrap();
        assert_eq!((&read, unreadable), (&kept, 0));

        // The next run: both stand in the world before anybody has joined,
        // under ids of this run, and Alice finds hers where she was.
        let mut next = in_world();
        assert_eq!(next.restore_characters(read), 2);
        tick(&mut next, &cfg, 5, 42, &[named("alice")]);
        let out = tick(&mut next, &cfg, 5, 42, &[Message::SetLoaded]);
        let hers = next.peer(5).unwrap().character().unwrap();
        assert_eq!((hers.id, hers.position(), hers.char_network_peer_id), (3134, there, 5));
        let [_, Message::Update(world), _] = &out[0].messages[..] else { panic!() };
        // Bob's stands there too, as something in the world.
        assert!(matches!(event_list(world).last(), Some(Event::AddObject { object_id: 3133, .. })));
        // Somebody new gets an id past theirs.
        tick(&mut next, &cfg, 6, 44, &[named("carol")]);
        tick(&mut next, &cfg, 6, 44, &[Message::SetLoaded]);
        assert_eq!(next.peer(6).unwrap().character().unwrap().id, 3135);

        // Under despawn_on_leave nothing is kept, and without a world there
        // is nowhere to put what was.
        s.despawn_on_leave = true;
        assert!(s.characters_to_keep().is_empty());
        assert_eq!(Sessions::new().restore_characters(kept), 0);
    }

    #[test]
    fn players_are_told_where_the_others_are_every_tenth_tick() {
        let cfg = ServerConfig::default();
        let mut s = in_world();
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        // Alice walks and reports it every frame; Bob has not reported yet.
        let at = |x: f64| Request::SetAuthoritativeTransform {
            position: [x, 25.0, -0.5],
            vec_28: [x, 25.0, -0.5],
            parent_ids: [0, 0],
        };
        let walking = Request::SetAnimationState { word_10: 3, word_12: 1, flags: [true, false, false, false] };
        for t in 5..10 {
            let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![at(t as f64), walking.clone()])]);
            assert!(out.iter().all(|o| matches!(&o.messages[..], [Message::Update(u)] if u.events.is_empty())), "tick {t}");
        }
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![at(10.0)])]);
        assert_eq!(s.network_tick(), 10);
        // Bob is told where Alice is; nobody is told about themselves, and
        // there is nothing to tell about Bob.
        let to = |peer: PeerId| {
            let o = out.iter().find(|o| o.peer_id == peer).unwrap();
            let [Message::Update(u)] = &o.messages[..] else { panic!("got {:?}", o.messages) };
            event_list(u)
        };
        assert_eq!(to(1), []);
        assert_eq!(
            to(2),
            [
                Event::SetPeerTransform { peer_id: 1, position: [10.0, 25.0, -0.5], parent_ids: [0, 0] },
                Event::SetAnimationState { peer_id: 1, word_12: 3, word_14: 1, flags: [true, false, false, false] },
            ]
        );
        // A position that is not a number is not kept, so not passed on.
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![at(f64::NAN)])]);
        // Someone who joins later is given Alice's character where she is now.
        assert_eq!(s.peer(1).unwrap().character().unwrap().position(), [10.0, 25.0, -0.5]);
        assert_eq!(s.peer(2).unwrap().character().unwrap().position(), [-56.5, 25.0, -0.5]);
        // None of this is worth a line in the log, even when traced.
        s.trace = true;
        s.take_log();
        for _ in 12..=20 {
            tick(&mut s, &cfg, 1, 42, &[request(1, vec![at(11.0), walking.clone()])]);
        }
        assert_eq!(s.network_tick(), 20);
        assert_eq!(texts(&mut s), Vec::<String>::new());
    }

    /// Two players in the miniature world; returns what a tick sent to `peer`.
    /// Infinite batteries for the vehicles in the world (whose test world
    /// has no settings to say so).
    fn batteries_without_end(s: &mut Sessions) {
        for logic in s.world.as_mut().unwrap().spawned_mut().iter_mut().filter_map(|v| v.logic.as_mut()) {
            logic.set_infinite_batteries(true);
        }
    }

    /// Alice (peer 1) and Bob (peer 2), both authorised.
    pub(crate) fn two_in_the_world() -> (Sessions, ServerConfig) {
        let cfg = ServerConfig { authorized: vec![42, 43], ..ServerConfig::default() };
        let mut s = in_world();
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        s.take_log();
        (s, cfg)
    }

    /// Where a peer was told vehicles are (message 18): each with the tick.
    pub(crate) fn motions(out: &[Outgoing], peer: PeerId) -> Vec<(u32, sw_proto::VehicleMotion)> {
        out.iter()
            .filter(|o| o.peer_id == peer)
            .flat_map(|o| &o.messages)
            .filter_map(|m| if let Message::TransformStream(s) = m { Some(s) } else { None })
            .flat_map(|s| s.vehicles.iter().map(|v| (s.tick, v.clone())))
            .collect()
    }

    pub(crate) fn items_to(out: &[Outgoing], peer: PeerId) -> Vec<PoolItem> {
        let o = out.iter().find(|o| o.peer_id == peer).unwrap();
        let Some(Message::Update(u)) = o.messages.iter().find(|m| matches!(m, Message::Update(_))) else { panic!("got {:?}", o.messages) };
        let Pool::Items(items) = &u.events else { panic!("undecoded pool") };
        items.clone()
    }

    #[test]
    fn what_a_player_does_is_passed_on_to_everyone() {
        let (mut s, cfg) = two_in_the_world();
        s.trace = true;
        // Bob presses keys and moves an axis: the requests the original only
        // passes on. Everybody gets the events, Bob too, under Bob's peer id.
        let buttons = Request::Other { type_id: 100, body: vec![1; 16] };
        let axis = Request::Other { type_id: 101, body: vec![2, 0, 0, 0x80, 0x3f] };
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![buttons, axis])]);
        let expected = vec![
            PoolItem { type_id: 166, body: [&[2u8, 0][..], &[1; 16]].concat() },
            PoolItem { type_id: 167, body: vec![2, 0, 2, 0, 0, 0x80, 0x3f] },
        ];
        assert_eq!(items_to(&out, 1), expected);
        assert_eq!(items_to(&out, 2), expected);
        // Routine: nothing in the log, even when traced.
        assert_eq!(texts(&mut s), Vec::<String>::new());
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    #[test]
    fn chat_goes_to_everyone_under_the_senders_name() {
        let (mut s, cfg) = two_in_the_world();
        let say = |text: &str| request(2, vec![Request::SendChatMessage { text: text.as_bytes().to_vec() }]);
        let out = tick(&mut s, &cfg, 2, 43, &[say("hello")]);
        let line = [Event::ChatMessage { text: b"hello".to_vec(), sender: b"bob".to_vec() }];
        let to = |out: &[Outgoing], peer: PeerId| {
            Pool::Items(items_to(out, peer)).events().expect("ported event types")
        };
        assert_eq!((to(&out, 1), to(&out, 2)), (line.to_vec(), line.to_vec()));
        // An empty line and a command are shown to nobody, and somebody who
        // is no admin is not answered.
        let out = tick(&mut s, &cfg, 2, 43, &[say(""), say("?kick 1")]);
        assert_eq!((to(&out, 1), to(&out, 2)), (vec![], vec![]));
        assert!(s.take_kicks().is_empty());
        assert_eq!(
            texts(&mut s),
            [
                "INFO peer 2 \"bob\" says: hello",
                "INFO peer 2 \"bob\" sent the command \"?kick 1\", which nothing takes",
            ]
        );
    }

    #[test]
    fn an_admins_commands_change_who_may_what() {
        use super::AccessChange::*;
        let cfg = ServerConfig { admins: vec![42], ..ServerConfig::default() };
        let mut s = in_world();
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        let say = |peer: PeerId, text: &str| request(peer, vec![Request::SendChatMessage { text: text.as_bytes().to_vec() }]);
        let id = |s: &Sessions, i: usize| s.peers[i].peer_id;
        let (alice, bob) = (id(&s, 0), id(&s, 1));
        let give = |s: &mut Sessions, peer: PeerId, line: String| {
            let out = tick(s, &cfg, peer, 41 + peer as u64, &[say(peer, &line)]);
            let lines = items_to(&out, 2).into_iter().filter(|i| i.type_id == 1).collect();
            let events = Pool::Items(lines).events().unwrap();
            let said: Vec<String> = events.iter().filter_map(|e| if let Event::ChatMessage { text, .. } = e { Some(String::from_utf8_lossy(text).into_owned()) } else { None }).collect();
            (said, s.take_access_changes())
        };
        // Bob is no admin: none of them does or says anything.
        for command in ["?kick", "?ban", "?add_admin", "?remove_admin", "?add_auth", "?remove_auth"] {
            for whom in [alice, bob] {
                assert_eq!(give(&mut s, 2, format!("{command} {whom}")), (vec![], vec![]), "{command}");
            }
        }
        give(&mut s, 2, "?reload_scripts".into());
        assert!(s.take_kicks().is_empty() && !s.take_reload_request() && !s.peers[1].is_admin);
        // Alice's need their own count of words, and a peer there is.
        for line in ["?add_admin".to_owned(), format!("?add_admin  {bob}"), format!("?add_admin {bob} "), "?add_admin 0".into(), "?add_admin 99".into(), format!("?ADD_ADMIN {bob}")] {
            assert_eq!(give(&mut s, 1, line.clone()), (vec![], vec![]), "{line:?}");
        }
        assert_eq!(give(&mut s, 1, format!("?add_auth {bob}")), (vec!["Authed bob".to_owned()], vec![AddAuth(43)]));
        assert_eq!(give(&mut s, 1, format!("?remove_auth {bob}")), (vec!["De-Authed bob".to_owned()], vec![RemoveAuth(43)]));
        assert_eq!(give(&mut s, 1, format!("?add_admin {bob}")), (vec!["Admin bob".to_owned()], vec![AddAdmin(43)]));
        assert!(s.peers[1].is_admin);
        // One of the list is neither kicked nor banned.
        assert_eq!(give(&mut s, 1, format!("?ban {bob}")), (vec![], vec![]));
        assert_eq!(give(&mut s, 1, format!("?remove_admin {bob}")), (vec!["De-Admin bob".to_owned()], vec![RemoveAdmin(43)]));
        assert_eq!(give(&mut s, 1, format!("?kick {bob}")), (vec!["Kicked bob".to_owned()], vec![]));
        assert_eq!(give(&mut s, 1, format!("?ban {bob}")), (vec!["[Server] Banned bob".to_owned()], vec![Ban(43)]));
        assert_eq!(s.take_kicks(), [2, 2]);
        assert_eq!(give(&mut s, 1, "?reload_scripts".into()), (vec![], vec![]));
        // The world is saved with it, without a word, and under the name
        // that was asked for in the same tick.
        assert!(s.take_reload_request() && s.take_save_request() == Some(None));
        tick(&mut s, &cfg, 1, 42, &[say(1, "?save other"), say(1, "?reload_scripts")]);
        assert_eq!(s.take_save_request(), Some(Some("other".into())));
    }

    #[test]
    fn an_admin_asks_for_a_save() {
        let cfg = ServerConfig { admins: vec![42], ..ServerConfig::default() };
        let mut s = in_world();
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        let say = |peer: PeerId, text: &str| request(peer, vec![Request::SendChatMessage { text: text.as_bytes().to_vec() }]);
        let said = |out: &[Outgoing], peer: PeerId| -> Vec<String> {
            let events = Pool::Items(items_to(out, peer)).events().expect("ported event types");
            events.iter().filter_map(|e| if let Event::ChatMessage { text, .. } = e { Some(String::from_utf8_lossy(text).into_owned()) } else { None }).collect()
        };
        let out = tick(&mut s, &cfg, 2, 43, &[say(2, "?save")]);
        assert_eq!((s.take_save_request(), said(&out, 2)), (None, vec![]), "bob is no admin");
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?save")]);
        assert_eq!(s.take_save_request(), Some(None));
        assert_eq!(s.take_save_request(), None, "once");
        assert_eq!((said(&out, 1), said(&out, 2)), (vec!["Saving Game..".to_owned()], vec!["Saving Game..".to_owned()]));
        // Another name, of the letters a name may have; two words are none.
        tick(&mut s, &cfg, 1, 42, &[say(1, "?save ../other")]);
        assert_eq!(s.take_save_request(), Some(Some("other".into())));
        tick(&mut s, &cfg, 1, 42, &[say(1, "?save ")]);
        assert_eq!(s.take_save_request(), Some(Some("autosave_server".into())));
        tick(&mut s, &cfg, 1, 42, &[say(1, "?save my world")]);
        assert_eq!(s.take_save_request(), None);
        // What is saved: the time and the world as it is.
        let kept = s.world_to_keep(None, &[]).unwrap();
        assert_eq!((kept.time_stands, kept.vehicles.len()), (false, 0));
    }

    #[test]
    fn an_admin_spawns_vehicles_from_the_servers_folder() {
        use crate::vehicle::tests::SMALL;
        let dir = std::env::temp_dir().join(format!("sw-session-vehicles-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("small.xml"), SMALL).unwrap();
        let cfg = ServerConfig { admins: vec![42], ..ServerConfig::default() };
        let mut s = in_world();
        s.set_vehicle_library(Library::new(&dir));
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        s.take_log();
        let say = |peer: PeerId, text: &str| request(peer, vec![Request::SendChatMessage { text: text.as_bytes().to_vec() }]);
        let to = |out: &[Outgoing], peer: PeerId| {
            let o = out.iter().find(|o| o.peer_id == peer).unwrap();
            let Some(Message::Update(u)) = o.messages.iter().find(|m| matches!(m, Message::Update(_))) else { panic!() };
            event_list(u)
        };
        let said = |text: &str| Event::ChatMessage { text: text.as_bytes().to_vec(), sender: b"[Server]".to_vec() };

        // Bob is no admin; Alice asks what there is, and spawns it 6 m along
        // x from where she stands, at her level.
        let out = tick(&mut s, &cfg, 2, 43, &[say(2, "?vehicle small")]);
        assert_eq!((to(&out, 1), to(&out, 2)), (vec![], vec![said("?vehicle is for admins")]));
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?vehicles")]);
        assert_eq!(to(&out, 1), [said("?vehicle <name> spawns one of: small")]);
        // A record only until the streamer's next pass loads it: then
        // everybody is told (event 43), and the map shows it.
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?vehicle small")]);
        assert_eq!((to(&out, 1), to(&out, 2)), (vec![said("spawned small as vehicle 1")], vec![]));
        s.streamer.pass_next_tick();
        let (mut to_alice, mut to_bob) = (Vec::new(), Vec::new());
        for _ in 0..10 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            let keep = |e: &Event| matches!(e, Event::AddVehicle(_) | Event::AddMapVehicle { .. });
            to_alice.extend(to(&out, 1).into_iter().filter(keep));
            to_bob.extend(to(&out, 2).into_iter().filter(keep));
        }
        let Some(Event::AddVehicle(added)) = to_bob.iter().find(|e| matches!(e, Event::AddVehicle(_))) else { panic!("got {to_bob:?}") };
        let Some(Event::AddMapVehicle { vehicle_id: 1, position, code: 1, map_name, .. }) = to_bob.iter().find(|e| matches!(e, Event::AddMapVehicle { .. })) else {
            panic!("got {to_bob:?}")
        };
        assert_eq!((added.vehicle_id, added.group_id, added.transform.pos), (1, 1, [-50.5, 24.65, -0.5]));
        assert!(added.is_first_spawn);
        // On the map too, under the name it was spawned by.
        assert_eq!((*position, &map_name[..]), ([-50.5, 24.65, -0.5], &b""[..]), "its record has no name");
        assert_eq!(to_alice, to_bob);

        // Each client then asks what it is made of, and for its state.
        let asks = vec![Request::GetVehicleData { vehicle_id: 1 }, Request::GetVehicleState { vehicle_id: 1 }];
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, asks)]);
        let to_bob = out.iter().find(|o| o.peer_id == 2).unwrap();
        let ([Message::Update(update), Message::TransformStream(_)], [Message::SetVehicleData(data)]) = (&to_bob.messages[..], &to_bob.bulk[..]) else {
            panic!("got {:?}", to_bob)
        };
        assert_eq!(sw_proto::pack::unpack(&data.definition).as_deref(), Some(SMALL.as_bytes()));
        assert!(data.is_first_spawn && data.state.is_empty());
        assert_eq!(
            event_list(update).iter().map(Event::name).collect::<Vec<_>>(),
            ["set_initial_vehicle_state", "sync_vehicle_physics"]
        );

        // Somebody who joins later finds it standing in the world, not as
        // a vehicle spawned this moment.
        tick(&mut s, &cfg, 3, 44, &[named("carol")]);
        let out = tick(&mut s, &cfg, 3, 44, &[Message::SetLoaded]);
        // (The world's tick after the request then adds the map and the
        // motion of what it was told of, in the same update.)
        let world = to(&out, 3);
        let Some(Event::AddVehicle(found)) = world.iter().rev().find(|e| matches!(e, Event::AddVehicle(_))) else {
            panic!("no vehicle in the world: {:?}", world.iter().map(Event::name).collect::<Vec<_>>())
        };
        assert!(found.vehicle_id == 1 && !found.is_first_spawn);

        // What cannot be spawned is said why; then the vehicle is taken out.
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?vehicle ../small"), say(1, "?vehicle large"), say(1, "?vehicle small 1 2")]);
        assert_eq!(
            to(&out, 1),
            [
                said("\"../small\" is not a vehicle name (letters, digits, _ and - only)"),
                said("there is no vehicle \"large\""),
                said("usage: ?vehicle <name> [dx dy dz]; ?vehicles lists the names"),
            ]
        );
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?despawn 7"), say(1, "?despawn")]);
        assert_eq!(to(&out, 2), [Event::RemoveVehicle { vehicle_id: 1 }, Event::RemoveMapVehicle { vehicle_id: 1 }]);
        assert_eq!(
            to(&out, 1),
            [
                said("there is no spawned vehicle 7"),
                Event::RemoveVehicle { vehicle_id: 1 },
                Event::RemoveMapVehicle { vehicle_id: 1 },
                said("1 vehicle(s) taken out")
            ]
        );
        assert!(s.world().unwrap().spawned().is_empty());

        // The test circle: a vehicle is set flying, its bodies told every
        // 5 ticks to everybody, and stopped again.
        tick(&mut s, &cfg, 1, 42, &[say(1, "?vehicle small")]);
        s.stream_now();
        // (The emitter's first pass, next tick, tells where its body is.)
        tick(&mut s, &cfg, 1, 42, &[]);
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?circle 2"), say(1, "?circle 9"), say(1, "?circle")]);
        assert_eq!(
            to(&out, 1),
            [
                said("vehicle 2 flies a circle around where it was"),
                said("there is no spawned vehicle 9"),
                said("usage: ?circle <id>"),
            ]
        );
        let mut told = 0;
        for _ in 0..10 {
            let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![])]);
            told += motions(&out, 2).iter().filter(|(_, v)| v.vehicle_id == 2).count();
        }
        assert_eq!(told, 2, "every fifth tick");
        assert_ne!(s.world().unwrap().spawned()[0].transform.pos, [-50.5, 24.65, -0.5]);
        // (The answer comes before what the world's tick after the request
        // tells: the circle's last motion.)
        let out = tick(&mut s, &cfg, 1, 42, &[say(1, "?circle 2")]);
        assert!(to(&out, 1).contains(&said("vehicle 2 stays where it is")), "{:?}", to(&out, 1));
        std::fs::remove_dir_all(&dir).unwrap();

        let log = texts(&mut s);
        assert!(log.contains(&"INFO peer 2 \"bob\" sent the command \"?vehicle small\"".to_owned()), "{log:?}");
        let spawned = "INFO vehicle 1 spawned from \"small\" at (-50.5, 24.6, -0.5): 1 body(ies), 2 component(s), ";
        assert!(log.iter().any(|l| l.starts_with(spawned)), "{log:?}");
        assert!(log.contains(&"INFO vehicle 1 (\"small\") taken out of the world".to_owned()), "{log:?}");
    }

    #[test]
    fn a_workbench_is_opened_empty_for_the_one_who_asks() {
        let (mut s, cfg) = two_in_the_world();
        let ask = Request::Other { type_id: 21, body: vec![0x1c, 0, 0, 0] };
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![ask])]);
        let to_bob = out.iter().find(|o| o.peer_id == 2).unwrap();
        let [Message::Update(update), Message::UseWorkbench(answer)] = &to_bob.messages[..] else {
            panic!("got {:?}", to_bob.messages)
        };
        // The money, told to everybody though nothing was paid back.
        let balance = [Event::SetCurrency { dword_10: s.money, dword_14: s.research }];
        assert_eq!(event_list(update), balance);
        // For Bob, the workbench he named, on the tile he stands on, with
        // no vehicle in it.
        assert_eq!((answer.peer_id, answer.zone_id), (2, 28));
        assert_eq!(sw_proto::pack::unpack(&answer.vehicle).as_deref(), Some(&[][..]));
        let position: Vec<f64> = answer.position.chunks(8).map(|c| f64::from_le_bytes(c.try_into().unwrap())).collect();
        assert_eq!(position, [-56.5, 25.0, -0.5]);
        // Alice is told nothing else of it.
        let to_alice = out.iter().find(|o| o.peer_id == 1).unwrap();
        assert!(matches!(&to_alice.messages[..], [Message::Update(u)] if event_list(u) == balance));
        assert_eq!(texts(&mut s), ["INFO peer 2 \"bob\" opened workbench 28"]);
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// A vehicle as a client sends it from a workbench: a block, a second on
    /// top of it, and a seat with settings of its own beside them.
    pub(crate) fn raft() -> Vec<u8> {
        workbench_vehicle(&[("01_block", [0, 0, 0], Vec::new()), ("01_block", [0, 1, 0], Vec::new()), ("seat", [1, 0, 0], vec![0x55; 40])])
    }

    /// A vehicle of one body as a client sends it from a workbench: each
    /// component with its place and what only its class knows how to read.
    pub(crate) fn workbench_vehicle(parts: &[(&str, [i32; 3], Vec<u8>)]) -> Vec<u8> {
        fn text(d: &mut Vec<u8>, s: &str) {
            d.extend((s.len() as u16).to_le_bytes());
            d.extend(s.as_bytes());
        }
        let mut d = Vec::new();
        // Format 3, not modded, no offset, no authors, no map name, one body.
        d.extend(3u32.to_le_bytes());
        d.extend([0; 15]);
        text(&mut d, "");
        d.extend(1u16.to_le_bytes());
        // The body: its id, two identity matrices, the components.
        d.extend(5u32.to_le_bytes());
        for i in 0..32 {
            d.extend((if i % 16 % 5 == 0 { 1.0f32 } else { 0.0 }).to_le_bytes());
        }
        d.extend((parts.len() as u32).to_le_bytes());
        for (kind, place, settings) in parts {
            text(&mut d, kind);
            d.push(0);
            for v in place {
                d.extend(v.to_le_bytes());
            }
            for s in ["1,0,0,0,1,0,0,0,1", "FFFFFF", "FFFFFF", "FFFFFF", "FFFFFF", "6"] {
                text(&mut d, s);
            }
            // Its damage, then what only its class knows how to read.
            d.extend([0; 4]);
            d.extend(settings);
        }
        // No fires, no links, not static, the id of its bodies.
        d.extend([0; 6 + 2 + 1]);
        d.extend(5u32.to_le_bytes());
        d
    }

    pub(crate) fn definitions() -> Catalog {
        use sw_core::definition::{ComponentDefinition, Voxel};
        let cell = |position| Voxel { position, flags: 1, shape: 0 };
        let mut catalog = Catalog::empty();
        let squares = sw_core::definition::Surface::squares([0; 3]);
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, value: 25, voxels: vec![cell([0, 0, 0])], buoyancy: squares.clone(), ..Default::default() });
        catalog.insert("seat", ComponentDefinition { class: 1, mass: 2.0, value: 100, voxels: vec![cell([0, 0, 0])], buoyancy: squares, ..Default::default() });
        catalog
    }

    #[test]
    fn a_holder_of_equipment_comes_full_and_what_is_taken_from_it_is_gone_for_those_who_come_later() {
        use sw_core::definition::{ComponentDefinition, Voxel};
        use sw_core::item::Item;
        let (mut s, cfg) = two_in_the_world();
        let mut catalog = definitions();
        let voxels = vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }, Voxel { position: [0, 1, 0], flags: 1, shape: 0 }];
        let holder = ComponentDefinition { class: 32, mass: 1.0, voxels, inventory_default_item: 10, ..Default::default() };
        catalog.insert("inventory_equipment_fire_extinguisher", holder);
        s.set_definitions(catalog);
        // The holder as the editor has it: the extinguisher, nothing in it
        // (no name, no slots, the item, an electric and a fluid slot).
        let editor = Item { item: 10, ..Item::EMPTY };
        let settings = [&[0u8; 6][..], &editor.bytes(), &[0u8; 28]].concat();
        let sent = workbench_vehicle(&[("01_block", [0, 0, 0], Vec::new()), ("inventory_equipment_fire_extinguisher", [1, 0, 0], settings)]);
        let spawn = sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&sent), str_c0: b"Engine".to_vec(), ..Default::default() };
        tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
        s.stream_now();
        let held = |s: &Sessions| s.world().unwrap().spawned()[0].state.as_ref().unwrap().held(0, [1, 1, 0]).unwrap();
        // What clients are given: the extinguisher full, as a first spawn
        // of the original fills it (the block's 4 bytes, the holder's
        // damage, then its item).
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::GetVehicleData { vehicle_id: 1 }])]);
        let to_alice = out.iter().find(|o| o.peer_id == 1).unwrap();
        let Some(Message::SetVehicleData(data)) = to_alice.bulk.iter().find(|m| matches!(m, Message::SetVehicleData(_))) else {
            panic!("got {:?}", to_alice)
        };
        let given = Item::read(&data.state[8..]).unwrap();
        assert_eq!((given.item, given.oxygen, given.uses, given.color), (10, 9.0, 0, [255; 4]));
        assert_eq!(held(&s), given);

        // Bob takes it with an empty hand: everybody is told, and the
        // server's holder is empty; taking again gets nothing.
        let use_holder = |carried: Item| {
            let mut body: Vec<u8> = [3u32, 1, 0, 1, 0, 0].iter().flat_map(|v| v.to_le_bytes()).collect();
            body.extend(carried.bytes());
            request(2, vec![Request::Other { type_id: 53, body }])
        };
        let out = tick(&mut s, &cfg, 2, 43, &[use_holder(Item::EMPTY)]);
        assert_eq!((of_type(&out, 1, 32).len(), of_type(&out, 2, 32).len()), (1, 1));
        assert_eq!(held(&s), Item::EMPTY);
        tick(&mut s, &cfg, 2, 43, &[use_holder(Item::EMPTY)]);
        assert_eq!(held(&s), Item::EMPTY);
        // Alice, who comes to the vehicle now, finds it empty.
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::GetVehicleState { vehicle_id: 1 }])]);
        let to = |out: &[Outgoing], peer: PeerId| Pool::Items(items_to(out, peer)).events().expect("ported event types");
        let delta = to(&out, 1)
            .into_iter()
            .find_map(|e| match e {
                Event::SetInitialVehicleState { vehicle_id: 1, delta } => Some(delta),
                _ => None,
            })
            .unwrap();
        let now = sw_proto::delta::apply(&data.state, &delta).unwrap();
        assert_eq!(Item::read(&now[8..]), Some(Item::EMPTY));
        // Put back half used and still on: it is there, switched off.
        tick(&mut s, &cfg, 2, 43, &[use_holder(Item { oxygen: 4.5, is_active: true, ..given })]);
        assert_eq!(held(&s), Item { oxygen: 4.5, ..given });
        let log = texts(&mut s);
        assert!(log.contains(&"INFO peer 2 \"bob\" took item 10 out of a holder of vehicle 1 (body 0, cell [1, 0, 0])".to_owned()), "{log:?}");
        assert!(log.contains(&"INFO peer 2 \"bob\" put item 10 into a holder of vehicle 1 (body 0, cell [1, 0, 0])".to_owned()), "{log:?}");
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// A player's vehicle brings a mod's part with a script: the server
    /// runs it, hands the pack on with the vehicle's data and what the
    /// script keeps with its state, and tells the players of its error.
    #[test]
    fn a_mods_part_comes_with_its_vehicle() {
        let (mut s, cfg) = two_in_the_world();
        let dir = std::env::temp_dir().join(format!("sw-mods-parts-{}", std::process::id()));
        // Of a run that failed, under the same number.
        let _ = std::fs::remove_dir_all(&dir);
        let catalog = definitions();
        catalog.brought().keep_in(dir.clone(), []);
        s.set_definitions(catalog);
        s.component_mods = true;
        let script = "n = 0\n\
            function onParse() n = parser.parseNumber('n', n) end\n\
            function onTick(ticks) n = n + ticks component.setOutputLogicSlotFloat(0, n) if n == 40 then worn.out() end end";
        let definition = "<definition name=\"Counter\" type=\"66\" mass=\"2\" value=\"5\" lua_filename=\"script.lua\"><voxels><voxel flags=\"1\"><position/></voxel></voxels>\
            <logic_nodes><logic_node label=\"Count\" mode=\"0\" type=\"1\"><position/></logic_node></logic_nodes></definition>";
        let part = [&1u32.to_le_bytes()[..], b"a.counter.xml\0", definition.as_bytes(), &[0, 1, 0], b"script.lua\0", &(script.len() as u32).to_le_bytes(), script.as_bytes()].concat();
        let packs = [&1u16.to_le_bytes()[..], &(part.len() as u32).to_le_bytes(), &part].concat();
        // No name, one slot, and the state: it again, the volumes, the lists.
        let settings = [&[0u8; 2][..], &1u32.to_le_bytes(), &[0; 8 + 8 + 256 + 6]].concat();
        let sent = workbench_vehicle(&[("01_block", [0, 0, 0], Vec::new()), ("a.counter", [1, 0, 0], settings)]);
        let spawn = sw_proto::RequestSpawnVehicle {
            blob_90: sw_proto::pack::pack(&sent),
            blob_a0: sw_proto::pack::pack(&packs),
            str_c0: b"Counter".to_vec(),
            ..Default::default()
        };
        tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
        s.stream_now();
        assert_eq!(s.world().unwrap().spawned().len(), 1, "{:?}", texts(&mut s));
        assert!(s.world().unwrap().spawned()[0].logic.as_ref().unwrap().has_lua_parts());
        for _ in 0..5 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        let count = |state: &[u8]| {
            // Three empty lists but for the number `n`, at the very end.
            let tail = &state[state.len() - 13..];
            assert_eq!((&tail[..7], &tail[11..]), (&[0, 0, 1, 0, 1, 0, b'n'][..], &[0, 0][..]), "{tail:?}");
            f32::from_le_bytes(tail[7..11].try_into().unwrap())
        };
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::GetVehicleData { vehicle_id: 1 }])]);
        let to_alice = out.iter().find(|o| o.peer_id == 1).unwrap();
        let Some(Message::SetVehicleData(data)) = to_alice.bulk.iter().find(|m| matches!(m, Message::SetVehicleData(_))) else { panic!("got {to_alice:?}") };
        assert_eq!(sw_proto::pack::unpack(&data.bins).unwrap(), packs);
        let first = count(&data.state);
        assert!((5.0..=8.0).contains(&first), "{first}");
        // Its slot says the same as what it keeps.
        let slot = data.state.len() - 13 - 256 - 4;
        assert_eq!(data.state[slot..slot + 4], first.to_le_bytes());
        for _ in 0..3 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::GetVehicleState { vehicle_id: 1 }])]);
        let events = Pool::Items(items_to(&out, 1)).events().expect("ported event types");
        let delta = events.into_iter().find_map(|e| if let Event::SetInitialVehicleState { vehicle_id: 1, delta } = e { Some(delta) } else { None }).unwrap();
        let now = count(&sw_proto::delta::apply(&data.state, &delta).unwrap());
        assert!(now > first + 2.0, "{first} {now}");

        // Both are told of the error, once, in the part's name.
        let mut told = Vec::new();
        for _ in 0..50 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            for peer in [1, 2] {
                for body in of_type(&out, peer, 1) {
                    told.push((peer, body));
                }
            }
        }
        let told: Vec<_> = told
            .into_iter()
            .map(|(peer, body)| match Event::decode_body(1, &mut sw_proto::Reader::new(&body)) {
                Some(Event::ChatMessage { text, sender }) => (peer, String::from_utf8(sender).unwrap(), String::from_utf8(text).unwrap()),
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(told.iter().map(|t| (t.0, t.1.as_str())).collect::<Vec<_>>(), [(1, "a.counter"), (2, "a.counter")], "{told:?}");
        assert!(told.iter().all(|t| t.2.contains("worn")), "{told:?}");

        // The part is there for the next run, and for a vehicle of a player
        // who has no pack.
        let mut later = definitions();
        let (taken, errors) = sw_core::mods::load(&mut later, &[], std::path::Path::new("/nowhere"), Some(&dir), true);
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(errors.is_empty() && taken.is_empty());
        assert_eq!(later.get("a.counter").unwrap().script.as_deref(), Some(script.as_bytes()));
    }

    /// Damage the server finds is told to everybody (event 53) and taken
    /// by its own copy; a player's repair (request 9) is passed on to
    /// everybody as event 25 and mends the server's copy too
    /// (`damage_weapons.md` 1.2, 1.6).
    #[test]
    fn damage_is_told_and_taken_and_a_repair_mends_the_servers_copy() {
        use sw_proto::damage::VehicleDamage;
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let spawn = sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&raft()), str_c0: b"Raft".to_vec(), ..Default::default() };
        tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
        s.stream_now();
        let damage = |s: &Sessions, c: u32| s.world().unwrap().spawned()[0].logic.as_ref().unwrap().damage().value(0, c);
        // The raft's centre of mass is at (0.125, 0.0625, 0) of its grid
        // (blocks of 1 kg at the origin and above it, a seat of 2 kg
        // beside): a hit of 400 at the upper block's middle, no wider than
        // its voxel, damages it alone by 1.
        let hit = VehicleDamage { vehicle_id: 1, body: 0, position: [-0.125, 0.1875, 0.0], amount: 400.0, radius: 0.0, ignite: false, effects: false };
        // Found within a tick, as the server finds what hits.
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        s.damage_vehicle(hit);
        let out = s.end_tick();
        assert_eq!((damage(&s, 0), damage(&s, 1), damage(&s, 2)), (0, 1, 0));
        assert_eq!(of_type(&out, 1, 53), [hit.to_item().body]);
        assert_eq!(of_type(&out, 2, 53).len(), 1);
        // Bob mends the upper block by 1: everybody is told who did it,
        // and the server's copy is whole again.
        let mut repair: Vec<u8> = [1u32, 0, 0, 1, 0].iter().flat_map(|v| v.to_le_bytes()).collect();
        repair.extend([0; 24]);
        repair.extend(1i32.to_le_bytes());
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::Other { type_id: 9, body: repair.clone() }])]);
        let relayed = [&2u16.to_le_bytes()[..], &repair].concat();
        assert_eq!((of_type(&out, 1, 25), of_type(&out, 2, 25)), (vec![relayed.clone()], vec![relayed]));
        assert_eq!(damage(&s, 1), 0);
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// A player's spawn costs its bill (`value` times the count of each
    /// definition there is): the money is lowered unless it is infinite,
    /// a bill above it is refused when not every component is unlocked,
    /// and `onVehicleSpawn` / `onGroupSpawn` are told the cost
    /// (`sub_1405FE700`); then everybody is told the money (event 98).
    #[test]
    fn a_workbench_spawn_costs_its_bill_and_the_addons_are_told() {
        use sw_core::definition::{ComponentDefinition, Voxel};
        let (mut s, cfg) = two_in_the_world();
        let cell = |position| Voxel { position, flags: 1, shape: 0 };
        let squares = sw_core::definition::Surface::squares([0; 3]);
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, value: 3, voxels: vec![cell([0, 0, 0])], buoyancy: squares.clone(), ..Default::default() });
        catalog.insert("seat", ComponentDefinition { class: 1, mass: 2.0, value: 40, voxels: vec![cell([0, 0, 0])], buoyancy: squares, ..Default::default() });
        s.set_definitions(catalog);
        let mut settings = cfg.game_settings(0);
        settings.infinite_money = false;
        settings.unlock_all_components = false;
        s.world.as_mut().unwrap().set_settings(&settings).unwrap();
        let script = "log = {} server.setCurrency(100, 0)\n\
            function onVehicleSpawn(v, peer, x, y, z, cost) log[#log + 1] = 'vehicle ' .. v .. ' ' .. peer .. ' ' .. cost .. ' ' .. math.type(cost) end\n\
            function onGroupSpawn(g, peer, x, y, z, cost) log[#log + 1] = 'group ' .. g .. ' ' .. cost .. ' left ' .. server.getCurrency() end";
        s.set_addons(&cfg, vec![("Cost".into(), "missions/cost".into(), script.as_bytes().to_vec())]);
        let bill = |n: u32| vec![sw_proto::NamedValue { name: b"01_Block".to_vec(), value: n }, sw_proto::NamedValue { name: b"seat".to_vec(), value: 1 }, sw_proto::NamedValue { name: b"nothing".to_vec(), value: 9 }];
        let spawn = |n: u32| Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&raft()), str_c0: b"Raft".to_vec(), entries_e8: bill(n), ..Default::default() });
        // 2 blocks and a seat: 46 of the 100.
        let out = tick(&mut s, &cfg, 2, 43, &[spawn(2)]);
        assert!(of_type(&out, 1, 98).contains(&[54u32.to_le_bytes(), 0u32.to_le_bytes()].concat()), "the money told");
        // 20 blocks and a seat (100) are more than the 54 left: refused.
        tick(&mut s, &cfg, 2, 43, &[spawn(20)]);
        assert_eq!(s.world().unwrap().records().count(), 1);
        // Every component unlocked: nothing is checked first, and the money
        // goes below 0.
        settings.unlock_all_components = true;
        s.world.as_mut().unwrap().set_settings(&settings).unwrap();
        tick(&mut s, &cfg, 2, 43, &[spawn(20)]);
        // Infinite money: nothing is taken.
        settings.infinite_money = true;
        s.world.as_mut().unwrap().set_settings(&settings).unwrap();
        tick(&mut s, &cfg, 2, 43, &[spawn(20)]);
        tick(&mut s, &cfg, 2, 43, &[]);
        let Some(sw_script::mlua::Value::Table(log)) = s.addons().unwrap().list()[0].global("log") else { panic!("no log") };
        let log: Vec<String> = log.sequence_values::<String>().map(Result::unwrap).collect();
        let below = 54 - 100;
        assert_eq!(
            log,
            [
                "vehicle 1 2 46.0 float".to_owned(),
                "group 1 46.0 left 54".to_owned(),
                "vehicle 2 2 100.0 float".to_owned(),
                format!("group 2 100.0 left {below}"),
                "vehicle 3 2 0.0 float".to_owned(),
                format!("group 3 0.0 left {below}"),
            ]
        );
    }

    /// Addons: `getVehicleData` of a workbench spawn gives the
    /// document's authors (`V+168`) and an empty name (`V+192`, no map
    /// icon); `resetVehicleState` (`sub_1405A7030`) tells
    /// `onVehicleTeleport(id, -1, ..)`, takes the vehicle off every client
    /// at the next manager tick and loads it again as spawned - its damage
    /// gone.
    #[test]
    fn a_workbench_vehicle_has_its_authors_and_is_reset_as_spawned() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let script = "log = {}\n\
            function onVehicleSpawn(v) local d, ok = server.getVehicleData(v)\n\
              log[#log + 1] = 'spawn ' .. v .. ' ' .. tostring(ok) .. ' [' .. tostring(d.name) .. '] ' .. #d.authors .. ' ' .. d.authors[1].name .. ' ' .. d.authors[1].steam_id end\n\
            function onVehicleLoad(v) log[#log + 1] = 'load ' .. v end\n\
            function onVehicleUnload(v) log[#log + 1] = 'unload ' .. v end\n\
            function onVehicleTeleport(v, peer) log[#log + 1] = 'teleport ' .. v .. ' ' .. peer end\n\
            function onCustomCommand(m, peer, a, b, command) if command == '?reset' then log[#log + 1] = 'reset ' .. tostring(server.resetVehicleState(1)) .. ' ' .. tostring(server.resetVehicleState(77)) end end";
        s.set_addons(&cfg, vec![("Reset".into(), "missions/reset".into(), script.as_bytes().to_vec())]);
        // The raft with an author: count 1, the Steam id, the name.
        let mut sent = raft();
        let mut head = 3u32.to_le_bytes().to_vec();
        head.extend([0; 13]);
        head.extend(1u16.to_le_bytes());
        head.extend(76561198000000001u64.to_le_bytes());
        head.extend(4u16.to_le_bytes());
        head.extend(b"anna");
        sent.splice(..19, head);
        let spawn = sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&sent), str_c0: b"Raft".to_vec(), ..Default::default() };
        tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        let damage = |s: &Sessions| s.world().unwrap().record(1).unwrap().logic.as_ref().unwrap().damage().value(0, 1);
        let hit = sw_proto::damage::VehicleDamage { vehicle_id: 1, body: 0, position: [-0.125, 0.1875, 0.0], amount: 400.0, radius: 0.0, ignite: false, effects: false };
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        s.damage_vehicle(hit);
        s.end_tick();
        assert_eq!(damage(&s), 1);
        // The manager's tick after the request (in the same net tick, as the
        // original's requests come before its scene tick) lets it go; a pass
        // loads it again.
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::SendChatMessage { text: b"?reset".to_vec() }])]);
        let mut removed = of_type(&out, 1, 44).len();
        assert_eq!(removed, 1);
        let mut added = Vec::new();
        for _ in 0..70 {
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            removed += of_type(&out, 1, 44).len();
            for body in of_type(&out, 1, 43) {
                if let Some(Event::AddVehicle(a)) = Event::decode_body(43, &mut sw_proto::Reader::new(&body)) {
                    added.push(a.is_first_spawn);
                }
            }
        }
        assert_eq!((removed, added), (1, vec![true]));
        assert_eq!(damage(&s), 0);
        let Some(sw_script::mlua::Value::Table(log)) = s.addons().unwrap().list()[0].global("log") else { panic!("no log") };
        let log: Vec<String> = log.sequence_values::<String>().map(Result::unwrap).collect();
        assert_eq!(log, ["spawn 1 true [] 1 anna 76561198000000001", "load 1", "reset true false", "teleport 1 -1", "unload 1", "load 1"]);
    }

    /// The save has the ropes, and [`Sessions::set_physics`] puts them back
    /// before the vehicles look for theirs; a run without a physics hands
    /// on what it was given.
    #[test]
    fn the_ropes_are_saved_and_put_back() {
        let ropes = |s: &mut Sessions| s.world_to_keep(None, &[]).unwrap().scene.unwrap().ropes;
        let (mut s, _) = two_in_the_world();
        assert_eq!(ropes(&mut s), None);
        let ends = [1, 2].map(|vehicle| sw_proto::ropes::Corner { vehicle, body: 0, voxel: [1, 2, 3] });
        let record = sw_proto::ropes::RopeRecord { ends, length: 7.5, ..Default::default() };
        let records = sw_proto::ropes::RopesBlob { ropes: [vec![record.clone()], Vec::new()], ..Default::default() }.encode().unwrap();
        let kept = crate::save::KeptRopes { records, open: Vec::new() };
        s.keep_ropes(Some(kept.clone()));
        assert_eq!(ropes(&mut s), Some(kept));
        s.set_physics(None);
        let now = sw_proto::ropes::RopesBlob::decode(&ropes(&mut s).unwrap().records).unwrap().ropes;
        assert_eq!(now.map(|l| l.into_iter().map(|r| (r.ends, r.length)).collect::<Vec<_>>()), [vec![(ends, 7.5)], vec![]]);
    }

    /// `--persist`: the drill rods of the world are saved where they lie
    /// and come back after a restart as rods of the world (objects of type
    /// 73 with bodies), at rest, told to who joins.
    #[test]
    fn drill_rods_are_saved_and_come_back() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let mut transform = [0.0; 16];
        for k in [0, 5, 10, 15] {
            transform[k] = 1.0;
        }
        transform[12..15].copy_from_slice(&[4.0, 120.0, -2.0]);
        assert_eq!(s.restore_rods(&[crate::save::SavedRod { transform, segments: 2 }]), 1);
        // Like any object it is let go until somebody is near, and has no
        // body that could fall.
        let bodies = |s: &Sessions| s.physics.as_ref().unwrap().rods().iter().map(|r| r.id as i32).collect::<Vec<_>>();
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!((bodies(&s), s.world_to_keep(None, &[]).unwrap().rods[0].transform), (vec![], transform));
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        let id = s.loose.iter().find(|o| o.kind() == sw_proto::object::kind::DRILL).unwrap().id;
        assert_eq!(bodies(&s), [id]);
        let saved = s.world_to_keep(None, &[]).unwrap();
        assert_eq!(saved.rods.len(), 1);
        assert_eq!(saved.rods[0].segments, 2);
        // Where its body is now: it fell a little in a tick, nothing more.
        let at = &saved.rods[0].transform[12..15];
        assert!((at[0] - 4.0).abs() < 1e-6 && (at[2] + 2.0).abs() < 1e-6 && at[1] <= 120.0 && at[1] > 119.0, "{at:?}");
        let (read, _) = crate::save::WorldSave::decode(&saved.encode()).unwrap();
        let (mut next, _) = two_in_the_world();
        next.set_physics(None);
        assert_eq!(next.restore_rods(&read.rods), 1);
        next.stream_now();
        tick(&mut next, &cfg, 2, 43, &[]);
        let rods: Vec<_> = next.loose.iter().filter(|o| o.kind() == sw_proto::object::kind::DRILL).collect();
        assert_eq!(rods.len(), 1);
        assert!(matches!(rods[0].body, Body::Drill { segments: 2 }));
        assert_eq!(next.physics.as_ref().unwrap().rods().len(), 1);
        assert_eq!(next.physics.as_ref().unwrap().rods()[0].id, rods[0].id as u32);
        // Let go, its body is out of the physics; loaded again, back in.
        let id = rods[0].id;
        next.let_object_go(id as u32);
        assert_eq!((bodies(&next), next.world_to_keep(None, &[]).unwrap().rods.len()), (vec![], 1));
        next.stream_now();
        tick(&mut next, &cfg, 2, 43, &[]);
        assert_eq!(bodies(&next), [id]);
    }

    /// An incendiary hit (event 53 with its flag) sets the server's copy of
    /// the body alight before it damages it; a player's request 91 (its
    /// copy went out) is passed on to everybody as event 152 and puts the
    /// server's copy out too (`damage_weapons.md` 2.7).
    #[test]
    fn an_incendiary_hit_sets_the_servers_copy_alight_and_request_91_puts_it_out() {
        use sw_proto::damage::VehicleDamage;
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let spawn = sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&raft()), str_c0: b"Raft".to_vec(), ..Default::default() };
        tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
        s.stream_now();
        let cells = |s: &Sessions| s.world().unwrap().spawned()[0].logic.as_ref().unwrap().fires().body(0).map_or(0, |f| f.count());
        assert_eq!(cells(&s), 0);
        // The upper block's middle (the centre of mass is at (0.125,
        // 0.0625, 0) of the grid): its cell burns, the damage is done.
        let hit = VehicleDamage { vehicle_id: 1, body: 0, position: [-0.125, 0.1875, 0.0], amount: 400.0, radius: 0.0, ignite: true, effects: false };
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        s.damage_vehicle(hit);
        let out = s.end_tick();
        assert_eq!(of_type(&out, 1, 53), [hit.to_item().body]);
        assert_eq!(cells(&s), 1);
        assert_eq!(s.world().unwrap().spawned()[0].logic.as_ref().unwrap().damage().value(0, 1), 1);
        // Who asks what the vehicle is made of is given its fire with it
        // (the `[4]` part of the document, `sub_1403A1940`).
        let document = |s: &mut Sessions| {
            let out = tick(s, &cfg, 1, 42, &[request(1, vec![Request::GetVehicleData { vehicle_id: 1 }])]);
            let to_alice = out.iter().find(|o| o.peer_id == 1).unwrap();
            let Some(Message::SetVehicleData(data)) = to_alice.bulk.iter().find(|m| matches!(m, Message::SetVehicleData(_))) else {
                panic!("got {:?}", to_alice)
            };
            String::from_utf8(sw_proto::pack::unpack(&data.definition).unwrap()).unwrap()
        };
        let burning = document(&mut s);
        assert!(burning.contains(" count=\"1\"><active_fire0><nodes><f "), "{burning}");
        assert!(burning.contains("<compartment_fires"), "{burning}");
        let body_id = s.world().unwrap().spawned()[0].definition.body_ids[0];
        let put_out: Vec<u8> = [1u32, body_id].iter().flat_map(|v| v.to_le_bytes()).collect();
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::Other { type_id: 91, body: put_out.clone() }])]);
        assert_eq!((of_type(&out, 1, 152), of_type(&out, 2, 152)), (vec![put_out.clone()], vec![put_out]));
        assert_eq!(cells(&s), 0);
        assert!(!document(&mut s).contains("active_fire"));
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// Request 99: a ray down onto a plate of blocks makes a contact of
    /// kind 0 there (event 52 to everybody) and damages the server's copy;
    /// a ray that meets nothing of it does nothing.
    #[test]
    fn a_damage_raycast_onto_a_vehicle_damages_it_as_a_contact() {
        use sw_proto::damage::VehicleContact;
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = (0..9).map(|i| ("01_block", 0, "", [i % 3, 0, i / 3], "")).collect();
        let definition = Definition::parse(&built(&parts, &[]), Some(&mut driving())).unwrap();
        s.spawn_vehicle("plate", definition, Transform { pos: [0.0, 50.0, 0.0], ..Transform::default() }).unwrap();
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        let ray = |x: f64, amount: f32| {
            let mut body: Vec<u8> = [x, 60.0, 0.25, x, 40.0, 0.25].iter().flat_map(|v| v.to_le_bytes()).collect();
            body.extend(amount.to_le_bytes());
            request(2, vec![Request::Other { type_id: 99, body }])
        };
        let damage = |s: &Sessions| s.world().unwrap().spawned()[0].logic.as_ref().unwrap().damage().values().map(|(_, _, d)| d).collect::<Vec<_>>();
        // Beside the plate: nothing.
        let out = tick(&mut s, &cfg, 2, 43, &[ray(5.0, 4000.0)]);
        assert!(of_type(&out, 1, 52).is_empty());
        assert_eq!(damage(&s), [0; 9]);
        // Onto its middle block, 4000: depth 8 within 9 voxels, every block
        // within two voxels of the centre by 3.
        let out = tick(&mut s, &cfg, 2, 43, &[ray(0.25, 4000.0)]);
        let told: Vec<VehicleContact> = of_type(&out, 1, 52).iter().filter_map(|b| VehicleContact::read(b)).collect();
        assert_eq!(told.len(), 1, "{told:?}");
        assert_eq!((told[0].kind, told[0].vehicle_id, told[0].body, told[0].amount, told[0].radius, told[0].normal), (0, 1, 0, 4000.0, 2.0, [0.0; 3]));
        assert_eq!(of_type(&out, 2, 52).len(), 1);
        assert_eq!(damage(&s), [3; 9]);
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// Request 92 names a vehicle's body by its `unique_id` (`sub_1404206F0`
    /// against `body+5156`, v1.15.33): the bomb is made in that body's own
    /// frame and falls with it. Any other number makes no bomb, as the
    /// original did when it was asked for body 0 of a vehicle of body 1.
    #[test]
    fn a_bomb_is_put_on_a_vehicles_body_by_its_unique_id() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = (0..9).map(|i| ("01_block", 0, "", [i % 3, 0, i / 3], "")).collect();
        let mut definition = Definition::parse(&built(&parts, &[]), Some(&mut driving())).unwrap();
        definition.body_ids = vec![7];
        let centre = definition.centres[0].map(f64::from);
        s.spawn_vehicle("plate", definition, Transform { pos: [0.0, 500.0, 0.0], ..Transform::default() }).unwrap();
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        let put = |body: u32| {
            let mut b: Vec<u8> = [1, body, 0, 0, 0].iter().flat_map(|v: &u32| v.to_le_bytes()).collect();
            b.push(0);
            b.extend(u32::MAX.to_le_bytes());
            let m = [1.0f64, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0];
            b.extend(m.iter().flat_map(|v| v.to_le_bytes()));
            request(2, vec![Request::Other { type_id: 92, body: b }])
        };
        let bombs = |s: &Sessions| s.loose.iter().filter(|o| o.kind() == 66).map(|o| o.position()).collect::<Vec<_>>();
        tick(&mut s, &cfg, 2, 43, &[put(0)]);
        assert!(bombs(&s).is_empty());
        tick(&mut s, &cfg, 2, 43, &[put(7)]);
        let at = bombs(&s);
        assert_eq!(at.len(), 1);
        let above = |s: &Sessions| {
            let (bomb, plate) = (bombs(s)[0], s.world().unwrap().spawned()[0].transform.pos);
            [0, 1, 2].map(|k| bomb[k] - plate[k] - centre[k] - [0.0, 1.0, 0.0][k])
        };
        for _ in 0..60 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(bombs(&s)[0][1] < at[0][1] - 3.0, "it falls with the plate: {:?}", bombs(&s));
        assert!(above(&s).iter().all(|v| v.abs() < 0.1), "{:?}", above(&s));
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// Requests 58 / 59 / 60 (`sub_140698FF0` cases 0x3A - 0x3C): event 110
    /// with the sea's special wave to everybody; one that is not larger
    /// than the running one's most is refused; 59 lets it fade.
    #[test]
    fn the_menus_tsunami_and_whirlpool_are_the_seas_and_told() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        tick(&mut s, &cfg, 2, 43, &[]);
        let wave = |type_id: u32, at: [f64; 3], magnitude: f32| {
            let mut body: Vec<u8> = at.iter().flat_map(|v| v.to_le_bytes()).collect();
            body.extend(magnitude.to_le_bytes());
            menu(type_id, body)
        };
        let f = |b: &[u8], at: usize| f32::from_le_bytes(b[at..at + 4].try_into().unwrap());
        let u = |b: &[u8], at: usize| u32::from_le_bytes(b[at..at + 4].try_into().unwrap());
        let out = tick(&mut s, &cfg, 2, 43, &[wave(58, [1000.0, 5.0, -2000.0], 1.5)]);
        let told = of_type(&out, 1, 110);
        assert_eq!(told.len(), 1);
        let b = &told[0];
        // x, z, timer, phase, magnitude, its most (kept to 0 .. 1), begun, kind.
        assert_eq!((f(b, 0), f(b, 4), u(b, 8), u(b, 12), f(b, 16), f(b, 20), u(b, 28)), (1000.0, -2000.0, 18_000, 0, 0.0, 1.0, 0));
        assert_eq!(of_type(&out, 2, 110), told, "the asker too");
        let special = s.physics.as_ref().unwrap().special().unwrap().clone();
        assert_eq!((special.x, special.z, special.maximum, special.phase), (1000.0, -2000.0, 1.0, 0));
        // It rises a 1800th a tick.
        tick(&mut s, &cfg, 2, 43, &[]);
        assert!((s.physics.as_ref().unwrap().special().unwrap().magnitude - 1.0 / 1800.0).abs() < 1e-7);
        // Not larger: refused, nothing told.
        let out = tick(&mut s, &cfg, 2, 43, &[wave(60, [0.0; 3], 0.9)]);
        assert!(of_type(&out, 1, 110).is_empty());
        // Cancelled: timer 0, phase 2, told; it fades.
        let out = tick(&mut s, &cfg, 2, 43, &[menu(59, vec![])]);
        let b = &of_type(&out, 1, 110)[0];
        assert_eq!((u(b, 8), u(b, 12)), (0, 2));
        // Once it is gone a whirlpool may start.
        for _ in 0..10 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let out = tick(&mut s, &cfg, 2, 43, &[wave(60, [0.0, 0.0, 500.0], 0.4)]);
        let b = &of_type(&out, 1, 110)[0];
        assert_eq!((f(b, 20), u(b, 28)), (0.4, 1));
        // Who joins later is given it as it is.
        assert_eq!(s.world().unwrap().recorded(110).map(|b| u(b, 28)), Some(1));
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// The ropes, nets and sails there are go into the second blob of event
    /// 65 behind the recorded world's; the other blobs stay as they are.
    #[test]
    fn the_ropes_there_are_join_the_worlds_in_event_65() {
        use sw_proto::ropes::{Corner, NetRecord, RopesBlob};
        let net = |vehicle| {
            let corners = [0, 1, 2, 3].map(|x| Corner { vehicle, body: 5, voxel: [x, 0, 0] });
            NetRecord { corners, lengths: [2.25; 4], spread: 1.0, capacity: 512, set_length: false }
        };
        let with = |vehicle| RopesBlob { nets: [vec![], vec![net(vehicle)]], ..Default::default() };
        let blobs = [vec![1], with(1).encode().unwrap(), vec![3], vec![4], vec![5], vec![6]];
        let env = Event::LoadEnvState { blobs: blobs.clone() }.to_item().unwrap();
        assert_eq!(with_ropes(&env, RopesBlob::default()), None);
        let told = with_ropes(&env, with(2)).unwrap();
        let Some(Event::LoadEnvState { blobs: mut now }) = Event::decode_body(65, &mut sw_proto::Reader::new(&told.body)) else { panic!() };
        assert_eq!(RopesBlob::decode(&now[1]).unwrap().nets, [vec![], vec![net(1), net(2)]]);
        now[1] = blobs[1].clone();
        assert_eq!(now, blobs);
    }

    /// Each body's wind is of the weather as the tick found it: sampled
    /// first in the world step, before the weather's tick and the
    /// tornadoes' moves (`sub_1404F34E0` -> `sub_1403CBAE0`), at the body.
    #[test]
    fn the_bodies_wind_is_of_the_weather_before_its_tick() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let at = [200.0f64, 0.0, 300.0];
        tick(&mut s, &cfg, 2, 43, &[menu(61, at.iter().flat_map(|v| v.to_le_bytes()).collect())]);
        {
            let t = &mut s.sky.weather.tornadoes[0];
            t.strength = 1.0;
            t.pos = [200.0, -10.0, 300.0];
        }
        let before = s.sky.weather.tornadoes[0].pos;
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_ne!(s.sky.weather.tornadoes[0].pos, before);
        let seen = s.physics.as_ref().and_then(|p| p.body_weather()).expect("the bodies' weather");
        assert_eq!(seen.tornadoes[0].pos, before);
        // A body beside it has its wind there, the tornado's in it.
        let near = [210.0, 2.0, 300.0];
        let wind = sw_core::space::body_wind(seen, near);
        let speed = (wind[0] * wind[0] + wind[1] * wind[1] + wind[2] * wind[2]).sqrt();
        assert!(speed > 20.0, "{wind:?}");
        assert_ne!(wind, sw_core::space::body_wind(seen, [0.0; 3]));
    }

    /// Requests 61 / 62: event 111 with the place, a tornado over the sea
    /// in the server's weather that raises its wind; 112 lets it die away.
    #[test]
    fn the_menus_tornado_is_told_blows_and_dies_away() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let at = [200.0f64, 0.0, 300.0];
        let calm = s.sky.weather.wind_at([210.0, 2.0, 300.0]);
        let out = tick(&mut s, &cfg, 2, 43, &[menu(61, at.iter().flat_map(|v| v.to_le_bytes()).collect())]);
        assert_eq!(of_type(&out, 1, 111), [at.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>()]);
        assert_eq!(s.sky.weather.tornadoes.len(), 1);
        let t = &s.sky.weather.tornadoes[0];
        assert_eq!((t.target[0], t.target[2]), (200.0, 300.0));
        assert!(t.target[1] >= 750.0 && t.active, "{t:?}");
        // At full strength, its foot down at the sea, it blows round it.
        {
            let t = &mut s.sky.weather.tornadoes[0];
            t.strength = 1.0;
            t.pos = [200.0, -10.0, 300.0];
        }
        tick(&mut s, &cfg, 2, 43, &[]);
        let windy = s.sky.weather.wind_at([210.0, 2.0, 300.0]);
        let speed = |w: [f32; 3]| (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
        assert!(speed(windy) > speed(calm) + 20.0, "{calm:?} {windy:?}");
        let out = tick(&mut s, &cfg, 2, 43, &[menu(62, vec![])]);
        assert_eq!(of_type(&out, 1, 112), [Vec::<u8>::new()]);
        assert!(!s.sky.weather.tornadoes[0].active);
        s.sky.weather.tornadoes[0].strength = 0.0004;
        tick(&mut s, &cfg, 2, 43, &[]);
        assert!(s.sky.weather.tornadoes.is_empty());
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// Request 63: event 113 of a meteor 30 km off flying at 20 m a tick,
    /// `(int)(magnitude * 10)` smaller ones each peer draws for itself; one
    /// that falls into the sea is told as event 114 and, with its flag,
    /// raises a tsunami of 0.5 there.
    #[test]
    fn the_menus_meteors_fly_fall_and_raise_a_tsunami() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let mut body: Vec<u8> = [500.0f64, 0.0, 500.0].iter().flat_map(|v| v.to_le_bytes()).collect();
        body.extend(0.3f32.to_le_bytes());
        let out = tick(&mut s, &cfg, 2, 43, &[menu(63, body)]);
        let told = of_type(&out, 1, 113);
        assert_eq!(told.len(), 4, "one and three smaller");
        let f64_at = |b: &[u8], at: usize| f64::from_le_bytes(b[at..at + 8].try_into().unwrap());
        let f32_at = |b: &[u8], at: usize| f32::from_le_bytes(b[at..at + 4].try_into().unwrap());
        let first = &told[0];
        assert_eq!(first.len(), 41);
        let start = [f64_at(first, 0), f64_at(first, 8), f64_at(first, 16)];
        let off = ((start[0] - 500.0).powi(2) + start[1].powi(2) + (start[2] - 500.0).powi(2)).sqrt();
        assert!((off - 30_000.0).abs() < 1.0 && start[1] > 9000.0, "{start:?}");
        let vel = [f32_at(first, 24), f32_at(first, 28), f32_at(first, 32)];
        assert!(((vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2]).sqrt() - 20.0).abs() < 1e-3);
        assert_eq!((f32_at(first, 36), first[40]), (6.0, 1));
        assert_eq!(s.meteors.len(), 4);
        // Put the first just over the sea: it falls this tick or the next.
        s.meteors.truncate(1);
        s.meteors[0].pos = [500.0, 15.0, 500.0];
        s.meteors[0].vel = [0.0, -20.0, 0.0];
        let mut fell = Vec::new();
        for _ in 0..3 {
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            fell.extend(of_type(&out, 1, 114));
        }
        assert_eq!(fell.len(), 1);
        assert_eq!((fell[0].len(), f32_at(&fell[0], 24), fell[0][28]), (29, 6.0, 1));
        assert!(s.meteors.is_empty());
        let special = s.physics.as_ref().unwrap().special().unwrap();
        assert_eq!((special.x, special.z, special.maximum), (500.0, 500.0, 1.0));
        assert!(special.magnitude >= 0.5);
        assert_eq!(s.world().unwrap().recorded(110).map(|b| f32_at(b, 20)), Some(1.0));
    }

    /// Request 81 `on_use_inventory_equipment` as a client sends it: the
    /// slot, the item (switched on or off), three floats.
    fn uses(slot: u32, item: u32, on: bool) -> Message {
        let mut body = [slot, item, 0, 5].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
        body.push(u8::from(on));
        body.extend([255; 4]);
        body.extend([0; 5]);
        body.extend([0; 12]);
        request(2, vec![Request::Other { type_id: 81, body }])
    }

    fn bob(s: &mut Sessions) -> &mut Object {
        s.peers.iter_mut().find(|p| p.peer_id == 2).unwrap().character.as_mut().unwrap()
    }

    /// Bob looks this far up (radians, less than 0 down) along +z.
    fn looks(s: &mut Sessions, up: f32) {
        if let Body::Character { character, .. } = &mut bob(s).body {
            character.orientation = [0.0, -up];
        }
    }

    /// A fire extinguisher in a player's hand (request 81, v1.15.33
    /// `sub_14063BB90`, `sub_14063F630`): its drops take 0.06 each from a
    /// fire of the world they come near, everybody is told each tick it
    /// loses (event 84), and it goes out; one that nobody sprays burns on
    /// and nothing is told. Switched off, its drops fly out and are gone.
    #[test]
    fn a_fire_extinguisher_puts_out_a_fire_of_the_world() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let id = bob(&mut s).id as u32;
        looks(&mut s, 0.0);
        tick(&mut s, &cfg, 2, 43, &[]);
        let stand = s.physics.as_ref().unwrap().character_position(id).unwrap();
        let fire = s.spawn_fire(sw_proto::object::translation([stand[0], stand[1] + 1.0, stand[2] + 4.0]), 1.0, 0.7, true, false, 0, 0.5, 1.0).unwrap();
        let mut told = Vec::new();
        for _ in 0..100 {
            s.host_teleport(2, stand);
            told.extend(of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 84));
        }
        let before = s.world_fires.of_object(fire).unwrap().clone();
        assert!(before.lit && before.magnitude > 0.7, "{before:?}");
        assert!(told.is_empty() && !s.spraying.hands.moves());
        tick(&mut s, &cfg, 2, 43, &[uses(1, crate::character::EXTINGUISHER, true)]);
        assert!(crate::character::slot(bob(&mut s), 1).unwrap().is_active);
        let mut ticks = 0;
        let mut others = Vec::new();
        while s.world_fires.of_object(fire).unwrap().lit {
            s.host_teleport(2, stand);
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            told.extend(of_type(&out, 1, 84));
            others.extend(of_type(&out, 2, 84));
            ticks += 1;
            assert!(ticks < 300, "{:?}", s.world_fires.of_object(fire));
        }
        assert_eq!(told, others);
        let read = |b: &Vec<u8>| (u32::from_le_bytes(b[..4].try_into().unwrap()), f32::from_le_bytes(b[4..8].try_into().unwrap()), b[8], b.len());
        let told: Vec<_> = told.iter().map(read).collect();
        assert!(told.len() > 5 && told.windows(2).all(|w| w[1].1 < w[0].1), "{told:?}");
        assert!(told[..told.len() - 1].iter().all(|t| (t.0, t.2, t.3) == (fire as u32, 1, 9)));
        assert_eq!(*told.last().unwrap(), (fire as u32, 0.0, 0, 9));
        // Who joins later is given it out.
        tick(&mut s, &cfg, 2, 43, &[]);
        assert!(!s.loose.iter().find(|o| o.id == fire).unwrap().is_fire_lit);
        tick(&mut s, &cfg, 2, 43, &[uses(1, crate::character::EXTINGUISHER, false)]);
        for _ in 0..310 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(!s.spraying.hands.moves());
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// The same on a vehicle: where a drop meets it, what burns within 8
    /// cells goes out (v1.15.33 `sub_1403F85A0`), and the body, now
    /// without fire, is told to everybody (event 152). Not sprayed, it
    /// burns on.
    #[test]
    fn a_fire_extinguisher_puts_out_a_burning_vehicle() {
        use sw_proto::damage::VehicleDamage;
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = (0..9).map(|i| ("01_block", 0, "", [i % 3, 0, i / 3], "")).collect();
        let text = built(&parts, &[]).replacen("<vehicle>", "<vehicle is_static=\"true\">", 1);
        let definition = Definition::parse(&text, Some(&mut driving())).unwrap();
        s.spawn_vehicle("plate", definition, Transform { pos: [0.0, 50.0, 0.0], ..Transform::default() }).unwrap();
        s.stream_now();
        let cells = |s: &Sessions| s.world().unwrap().spawned()[0].logic.as_ref().unwrap().fires().body(0).map_or(0, |f| f.count());
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        s.damage_vehicle(VehicleDamage { vehicle_id: s.world().unwrap().spawned()[0].id, body: 0, position: [0.0; 3], amount: 1.0, radius: 0.0, ignite: true, effects: false });
        s.end_tick();
        assert!(cells(&s) > 0);
        // Two metres over it and two before it, looking down at it: the
        // throw goes half a radian above the look.
        let stand = [0.4, 52.0, -1.75];
        looks(&mut s, -std::f32::consts::FRAC_PI_4 - 0.5);
        let mut told = Vec::new();
        for _ in 0..60 {
            s.host_teleport(2, stand);
            told.extend(of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 152));
        }
        assert!(cells(&s) > 0 && told.is_empty());
        tick(&mut s, &cfg, 2, 43, &[uses(1, crate::character::EXTINGUISHER, true)]);
        for _ in 0..60 {
            s.host_teleport(2, stand);
            told.extend(of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 152));
        }
        assert_eq!((cells(&s), told.len()), (0, 1));
    }

    /// A full `fluid_tank_small` right under a fluid nozzle and under a
    /// fluid cannon, each before a fire of size 1 and magnitude 0.7, as run
    /// on the original server v1.15.33 (2026-12-28): the events 84 of each
    /// fire, by the ticks since its first and the magnitudes.
    #[test]
    fn nozzles_and_cannons_put_out_fires_as_the_original_does() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let stand = [100.0, 60.0, 100.0];
        s.host_teleport(2, stand);
        let mut fires = Vec::new();
        for (spray, x, z, turn) in [("water_nozzle", 14.0, 5.0, std::f64::consts::FRAC_PI_3), ("watercannon", 24.0, 6.0, 0.0)] {
            let at = [stand[0] + x, stand[1] + 1.0, stand[2] + z];
            fires.push(s.spawn_fire(sw_proto::object::translation(at), 1.0, 0.7, true, false, 0, 0.5, 1.0).unwrap());
            let text = built(&[("fluid_tank_small", 0, "", [0, 0, 0], ""), (spray, 0, "", [0, 1, 0], "")], &[]).replacen("<vehicle>", "<vehicle is_static=\"true\">", 1);
            let definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
            let rot = [(turn / 2.0).sin() as f32, 0.0, 0.0, (turn / 2.0).cos() as f32];
            s.spawn_vehicle(spray, definition, Transform { pos: [stand[0] + x, stand[1] + 1.0, stand[2]], rot, ..Transform::default() }).unwrap();
        }
        s.stream_now();
        let mut told: Vec<Vec<(u32, f32, u8)>> = vec![Vec::new(); 2];
        for _ in 0..400 {
            s.host_teleport(2, stand);
            for body in of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 84) {
                let id = i32::from_le_bytes(body[..4].try_into().unwrap());
                let k = fires.iter().position(|f| *f == id).unwrap();
                told[k].push((s.network_tick(), f32::from_le_bytes(body[4..8].try_into().unwrap()), body[8]));
            }
        }
        let original: [[(u32, f32); 11]; 2] = [
            [(0, 0.6406), (3, 0.5809), (6, 0.5212), (9, 0.4615), (12, 0.4018), (15, 0.3421), (18, 0.2824), (22, 0.2228), (25, 0.1631), (31, 0.1025), (43, 0.0413)],
            [(0, 0.6407), (3, 0.581), (6, 0.5213), (9, 0.4616), (12, 0.4019), (15, 0.3422), (18, 0.2825), (21, 0.2228), (25, 0.1632), (31, 0.1026), (45, 0.0412)],
        ];
        for (told, original) in told.iter().zip(original) {
            assert_eq!(told.iter().map(|t| t.0 - told[0].0).collect::<Vec<_>>(), original.map(|t| t.0));
            assert!(told.iter().zip(original).all(|(t, o)| (t.1 - o.1).abs() < 2e-4 && t.2 == 1), "{told:?}");
        }
        // The cannon's first drop came a tick after the nozzle's.
        assert_eq!(told[1][0].0 - told[0][0].0, 1);
    }

    /// A fire extinguisher at a character's feet's place looking along +z,
    /// a fire 4 m before it and one 2 m beside it, as run on the original
    /// server v1.15.33 (2026-12-28): the drop at the mouth takes from the
    /// near one every tick; the far one loses what one drop takes every 14
    /// ticks, and its last five ten-thousandths die down by themselves,
    /// which the addons are not told.
    #[test]
    fn a_fire_extinguisher_takes_as_long_as_the_originals() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let id = bob(&mut s).id as u32;
        looks(&mut s, 0.0);
        tick(&mut s, &cfg, 2, 43, &[]);
        let stand = s.physics.as_ref().unwrap().character_position(id).unwrap();
        let fires = [[-2.0, 0.0], [0.0, 4.0]].map(|[x, z]| s.spawn_fire(sw_proto::object::translation([stand[0] + x, stand[1] + 1.371, stand[2] + z]), 1.0, 0.7, true, false, 0, 0.5, 1.0).unwrap());
        // As grown as they were there when it was switched on.
        while s.world_fires.of_object(fires[0]).is_none_or(|f| f.magnitude < 0.7114) {
            s.host_teleport(2, stand);
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let mut told: [Vec<(u32, f32, u8)>; 2] = Default::default();
        for n in 0..250 {
            s.host_teleport(2, stand);
            let said = if n == 0 { vec![uses(1, crate::character::EXTINGUISHER, true)] } else { Vec::new() };
            for body in of_type(&tick(&mut s, &cfg, 2, 43, &said), 1, 84) {
                let id = i32::from_le_bytes(body[..4].try_into().unwrap());
                let k = fires.iter().position(|f| *f == id).unwrap();
                told[k].push((s.network_tick(), f32::from_le_bytes(body[4..8].try_into().unwrap()), body[8]));
            }
        }
        let first = told[0][0].0;
        let near = [0.6517, 0.5918, 0.5319, 0.472, 0.4121, 0.3522, 0.2923, 0.2324, 0.1725, 0.1124, 0.0523, 0.0];
        let far = [0.6535, 0.5949, 0.5363, 0.4777, 0.4191, 0.3605, 0.3019, 0.2433, 0.1847, 0.1233, 0.0619, 0.0005, 0.0];
        let near: Vec<(u32, f32)> = near.iter().enumerate().map(|(i, m)| (i as u32, *m)).collect();
        let far: Vec<(u32, f32)> = far.iter().enumerate().map(|(i, m)| (18 + if i < 12 { 14 * i as u32 } else { 160 }, *m)).collect();
        for (told, original) in told.iter().zip([near, far]) {
            assert_eq!(told.iter().map(|t| t.0 - first).collect::<Vec<_>>(), original.iter().map(|t| t.0).collect::<Vec<_>>());
            assert!(told.iter().zip(&original).all(|(t, o)| (t.1 - o.1).abs() < 3e-4), "{told:?}");
            assert!(told.iter().rev().skip(1).all(|t| t.2 == 1) && told.last().unwrap().2 == 0);
        }
    }

    /// Request 83 (`UseHook`): takes a hose from the hook `y` cells up.
    fn takes_hose(vehicle: u32, y: u32) -> Message {
        let mut body: Vec<u8> = [vehicle, 0, 0, y, 0, 1, crate::character::HOSE, 0, 0].iter().flat_map(|v| v.to_le_bytes()).collect();
        body.push(0);
        body.extend([255; 4]);
        body.extend([0; 5]);
        body.push(1);
        body.extend([0u32, 1, 0].iter().flat_map(|v| v.to_le_bytes()));
        request(2, vec![Request::Other { type_id: 83, body }])
    }

    /// A hose let out by who stands in a closed compartment fills it, as run
    /// on the original server v1.15.33 (2026-12-28, `sub_1404962A0`): a room
    /// of blocks around the player, a full `fluid_tank_small` under a
    /// `rope_hook_fluid` on its roof. What its liquid meter said, tick by
    /// tick, then once filled every tick; it still sprays from the origin.
    #[test]
    fn a_hose_fills_the_room_its_holder_stands_in_as_the_original_does() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut parts = vec![("fluid_tank_small", 0, "", [0, 13, 0], ""), ("rope_hook_fluid", 0, "", [0, 14, 0], ""), ("water_measure", 0, "", [3, -4, 3], "")];
        for x in -7..=7i32 {
            for y in -5..=12i32 {
                for z in -7..=7i32 {
                    if x.abs() == 7 || z.abs() == 7 || y == -5 || y == 12 {
                        parts.push(("01_block", 0, "", [x, y, z], ""));
                    }
                }
            }
        }
        let text = built(&parts, &[]).replacen("<vehicle>", "<vehicle is_static=\"true\">", 1);
        let definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
        let stand = [-56.565, 24.946, -0.52];
        s.host_teleport(2, stand);
        s.spawn_vehicle("room", definition, Transform { pos: stand, ..Transform::default() }).unwrap();
        s.stream_now();
        let vehicle = s.world().unwrap().spawned()[0].id;
        fn fluids(s: &mut Sessions) -> &mut sw_core::fluid::net::Fluids {
            &mut s.world.as_mut().unwrap().spawned_mut()[0].logic.as_mut().unwrap().drive_mut().fluids
        }
        crate::character::set_active(bob(&mut s), 1);
        tick(&mut s, &cfg, 2, 43, &[uses(1, crate::character::HOSE, false)]);
        tick(&mut s, &cfg, 2, 43, &[takes_hose(vehicle, 14)]);
        let id = bob(&mut s).id as u32;
        assert!(s.physics.as_ref().unwrap().hose_of(id).is_some());
        for _ in 0..1500 {
            assert!(fluids(&mut s).set_tank_level(0, 0, 10.0, 0));
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert_eq!(fluids(&mut s).compartments.len(), 1);
        let liquid = |s: &mut Sessions| fluids(s).compartments[0].v.liquid() * 10.0;
        assert_eq!(liquid(&mut s), 0.0);
        let item = sw_proto::object::Item { item: crate::character::HOSE, uses: 1, is_active: true, ..sw_proto::object::Item::EMPTY };
        crate::character::set_slot(bob(&mut s), 1, item);
        let mut room = Vec::new();
        for _ in 0..30 {
            tick(&mut s, &cfg, 2, 43, &[]);
            room.push(liquid(&mut s));
        }
        let original = [
            6.6181, 13.2362, 19.8543, 26.4723, 33.0904, 38.9857, 43.8319, 47.8749, 51.2718, 54.1356, 56.5537, 58.5969, 60.324, 61.7841, 63.0186, 64.0624, 64.945, 65.6912, 66.3221, 66.8556, 67.3067, 67.6881,
            68.0106, 68.2832, 68.5138, 68.7087,
        ];
        let from = room.iter().position(|r| *r > 0.0).unwrap();
        for (port, original) in room[from..].iter().zip(original) {
            assert!((port - original).abs() < 0.05, "{port} {original} {room:?}");
        }
        // Filled each tick: 312.4924 of its litres in 60.
        let mut last = 0.0;
        for n in 0..240 {
            if n == 180 {
                last = liquid(&mut s);
            }
            assert!(fluids(&mut s).set_tank_level(0, 0, 10.0, 0));
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let more = liquid(&mut s) - last;
        assert!((more - 312.4924).abs() < 0.5, "{more}");
        assert!(s.spraying.hands.places().all(|at| at[0].abs() < 1e-6), "from the origin");
    }

    /// A hose in the hand sprays on the server from the origin of the
    /// world along +z, wherever its holder stands (`session::spraying`), as
    /// run on the original server v1.15.33 (2026-12-28): a full
    /// `fluid_tank_small` under a `rope_hook_fluid`, the hose taken from it
    /// and switched on. How the tank empties, tick by tick, and the events
    /// 84 of two fires near the world's origin; one beside the player
    /// burns on.
    #[test]
    fn a_hose_empties_its_tank_and_sprays_from_the_origin_as_the_original_does() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let text = built(&[("fluid_tank_small", 0, "", [0, 0, 0], ""), ("rope_hook_fluid", 0, "", [0, 1, 0], "")], &[]).replacen("<vehicle>", "<vehicle is_static=\"true\">", 1);
        let definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
        s.spawn_vehicle("hook", definition, Transform { pos: [-10.0, 25.0, 0.0], ..Transform::default() }).unwrap();
        s.stream_now();
        let vehicle = s.world().unwrap().spawned()[0].id;
        fn fluids(s: &mut Sessions) -> &mut sw_core::fluid::net::Fluids {
            &mut s.world.as_mut().unwrap().spawned_mut()[0].logic.as_mut().unwrap().drive_mut().fluids
        }
        let stand = [-11.0, 25.0, 0.0];
        let fires = [[0.0, 1.5, 4.0], [0.0, 1.5, 40.0], [-11.0, 26.0, 4.0]].map(|at| s.spawn_fire(sw_proto::object::translation(at), 1.0, 0.7, true, false, 0, 0.5, 1.0).unwrap());
        s.host_teleport(2, stand);
        crate::character::set_active(bob(&mut s), 1);
        tick(&mut s, &cfg, 2, 43, &[uses(1, crate::character::HOSE, false)]);
        tick(&mut s, &cfg, 2, 43, &[takes_hose(vehicle, 1)]);
        let id = bob(&mut s).id as u32;
        assert!(s.physics.as_ref().unwrap().hose_of(id).is_some());
        // As long as there, for the tank and the fires to be as they were.
        for _ in 0..1500 {
            assert!(fluids(&mut s).set_tank_level(0, 0, 10.0, 0));
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(!s.spraying.hands.moves(), "it is off");
        assert!(s.physics.as_ref().unwrap().hose_of(id).is_some());
        // On, as request 76 or the addons' `setCharacterItem` says it.
        let item = sw_proto::object::Item { item: crate::character::HOSE, uses: 1, is_active: true, ..sw_proto::object::Item::EMPTY };
        crate::character::set_slot(bob(&mut s), 1, item);
        let mut tank = Vec::new();
        let mut told: [Vec<(u32, f32)>; 3] = Default::default();
        for _ in 0..60 {
            for body in of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 84) {
                let id = i32::from_le_bytes(body[..4].try_into().unwrap());
                let k = fires.iter().position(|f| *f == id).unwrap();
                told[k].push((s.network_tick(), f32::from_le_bytes(body[4..8].try_into().unwrap())));
            }
            tank.push((s.network_tick(), fluids(&mut s).tank(0, 0).unwrap().0.total * 10.0));
        }
        // `getVehicleTank`'s numbers.
        let original = [
            31.479, 28.491, 25.53482, 22.59475, 19.66272, 16.8945, 14.43989, 12.3195, 10.50892, 8.97102, 7.66791, 6.56499, 5.63201, 4.84298, 4.17575, 3.61156, 3.13452, 2.73116, 2.3901, 2.10173, 1.85791,
            1.65176, 1.47745, 1.33008, 1.20548, 1.10013, 1.01106,
        ];
        let from = tank.iter().position(|(_, t)| *t < 31.0).unwrap() - 1;
        for ((_, port), original) in tank[from..].iter().zip(original) {
            assert!((port - original).abs() < 0.02, "{port} {original}");
        }
        let first = told[0][0].0;
        let original = [(0, 0.78732), (2, 0.72752), (4, 0.66772), (6, 0.60792), (8, 0.54812), (10, 0.48832), (12, 0.42852), (14, 0.36872), (16, 0.30892), (19, 0.24922), (22, 0.18952), (32, 0.12852)];
        // The last drop is slow, thrown by what little pressure the tank has
        // left over the air outside, which is not quite the same here (the
        // tank stops at 0.5235, there at 0.5263): it comes at 28. There it
        // was told at 32, in the first update after that of 28.
        let ticks: Vec<_> = told[0].iter().map(|t| t.0 - first).collect();
        assert_eq!(ticks[..11], original.map(|t| t.0)[..11]);
        assert!(ticks.len() == 12 && (28..=32).contains(&ticks[11]), "{ticks:?}");
        assert!(told[0].iter().zip(original).all(|(t, o)| (t.1 - o.1).abs() < 3e-3), "{:?}", told[0]);
        assert_eq!(told[1].iter().map(|t| t.0 - first).collect::<Vec<_>>(), [1, 3]);
        assert!(told[2].is_empty());
        tick(&mut s, &cfg, 2, 43, &[uses(1, crate::character::HOSE, false)]);
        assert!(s.physics.as_ref().unwrap().hose_of(id).is_none());
    }

    /// A world with trees at `at` on its one tile, read from files as the
    /// game's.
    fn plant(s: &mut Sessions, name: &str, at: &[[f64; 3]]) {
        let dir = std::env::temp_dir().join(format!("sw-forest-{name}-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("data/tiles")).unwrap();
        let trees: String = at.iter().map(|[x, y, z]| format!("<T><p x=\"{x}\" y=\"{y}\" z=\"{z}\" w=\"0.9\"/></T>")).collect();
        std::fs::write(dir.join("data/tiles/island12_instances.xml"), format!("<Trees>{trees}</Trees>")).unwrap();
        s.make_forest(Some(&dir));
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(s.woods.forest.cells().iter().map(|c| c.trees.len()).sum::<usize>(), at.len());
    }

    /// A burning tree: who plays is told that it caught, an extinguisher's
    /// drops take 25 off it each and put it out, and event 62 for who
    /// joins has the trees as they are.
    #[test]
    fn a_burning_tree_is_told_and_an_extinguisher_puts_it_out() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let id = bob(&mut s).id as u32;
        looks(&mut s, 0.0);
        tick(&mut s, &cfg, 2, 43, &[]);
        let stand = s.physics.as_ref().unwrap().character_position(id).unwrap();
        let tree = [stand[0], stand[1], stand[2] + 5.0];
        plant(&mut s, "out", &[tree]);
        assert!(s.trees_now().is_none());
        s.woods.forest.light_at(tree, 1.0);
        let mut told = Vec::new();
        // 35 steps of its fire, and a few ticks in which nothing is told.
        for _ in 0..35 * 30 {
            s.host_teleport(2, stand);
            told.extend(of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 63));
        }
        let key = s.woods.forest.cells()[0].key;
        let event = |kind: u32, burns: u8| [&kind.to_le_bytes()[..], &key.0.to_le_bytes(), &key.1.to_le_bytes(), &[0; 8], &[burns, 0]].concat();
        assert_eq!(told, [event(1, 1)]);
        assert_eq!(s.woods.forest.cells()[0].state[0], [36, 0]);
        assert_eq!(s.trees_now().unwrap(), Event::LoadTreeStates { data: s.woods.forest.save() }.to_item().unwrap());
        told.clear();
        for n in 0..60 {
            s.host_teleport(2, stand);
            let said = if n == 0 { vec![uses(1, crate::character::EXTINGUISHER, true)] } else { Vec::new() };
            told.extend(of_type(&tick(&mut s, &cfg, 2, 43, &said), 1, 63));
        }
        assert_eq!(told.len(), 2, "{told:?}");
        assert_eq!(told[0][..20], event(3, 0)[..20]);
        // A step of its fire may fall between.
        assert!([11, 12].contains(&told[0][20]), "{told:?}");
        assert_eq!(told[1], event(2, 0));
        assert!(!s.woods.forest.burns());
    }

    /// An explosion lights and fells the trees its shell reaches, and
    /// lights the fires of the world there; more than five burning trees
    /// are a forest fire.
    #[test]
    fn an_explosion_lights_trees_and_fires() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let at = [30.0, 5.0, 100.0];
        let trees: Vec<[f64; 3]> = (0..100).map(|i| [at[0] + f64::from(i % 10), at[1], at[2] + f64::from(i / 10)]).collect();
        plant(&mut s, "blast", &trees);
        let fire = s.spawn_fire(sw_proto::object::translation([at[0], at[1], at[2] - 3.0]), 1.0, 0.0, false, false, 0, 0.5, 1.0).unwrap();
        for _ in 0..120 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(!s.world_fires.of_object(fire).unwrap().lit && !s.woods.forest.burns());
        s.spawn_explosion(at, 2.0);
        let mut told = Vec::new();
        for _ in 0..12 {
            told.extend(of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 63));
            // The addons hear of it in the tick it is one.
            assert_eq!(s.woods.tracked.fires().is_empty(), s.woods.forest.cells()[0].alight.len() <= 5);
        }
        assert_eq!(s.woods.tracked.fires().len(), 1);
        let fire = s.world_fires.of_object(fire).unwrap();
        assert!(fire.lit && fire.magnitude > 0.39, "{fire:?}");
        let kinds = |k: u8| told.iter().filter(|b| b[0] == k).count();
        let cell = &s.woods.forest.cells()[0];
        assert!(kinds(0) > 0 && kinds(1) > 5, "{} fell, {} burn", kinds(0), kinds(1));
        assert!(s.woods.forest.felled().len() == kinds(0).min(50) && cell.alight.len() <= kinds(1));
        assert!(told.iter().filter(|b| b[0] == 1).all(|b| (100..200).contains(&b[20])));
    }

    /// A vehicle heavy enough fells the tree it falls on: everybody is told
    /// (event 63), and whose copy fell too is told how fast it goes when he
    /// asks (request 104, event 173), and nothing of one there is not.
    #[test]
    fn a_vehicle_fells_a_tree_and_who_asks_is_told_its_spin() {
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            let (mut s, cfg) = two_in_the_world();
            s.set_physics(None);
            plant(&mut s, "felled", &[[30.0, 50.0, 100.0], [60.0, 50.0, 100.0]]);
            // A hundred blocks of a tonne, the tree's top at 59.5.
            let mut catalog = driving();
            let cell = sw_core::definition::Voxel { position: [0; 3], flags: 1, shape: 0 };
            catalog.insert("tonne", sw_core::definition::ComponentDefinition { class: 0, mass: 1000.0, voxels: vec![cell], buoyancy: sw_core::definition::Surface::squares([0; 3]), ..Default::default() });
            let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = (0..100).map(|i| ("tonne", 0, "", [i % 10 - 5, 0, i / 10 - 5], "")).collect();
            let definition = Definition::parse(&built(&parts, &[]), Some(&mut catalog)).unwrap();
            s.spawn_vehicle("anvil", definition, Transform { pos: [30.0, 62.0, 100.0], ..Transform::default() }).unwrap();
            s.stream_now();
            let ask = |id: u32| request(2, vec![Request::Other { type_id: 104, body: id.to_le_bytes().to_vec() }]);
            let mut told = Vec::new();
            for _ in 0..90 {
                let out = tick(&mut s, &cfg, 2, 43, &[ask(0)]);
                told.extend(of_type(&out, 1, 63));
                assert!(told.len() == 1 || of_type(&out, 2, 173).is_empty());
            }
            let key = s.woods.forest.cells()[0].key;
            let fell = [&[0; 4][..], &key.0.to_le_bytes(), &key.1.to_le_bytes(), &[0; 10]].concat();
            assert_eq!(told, [fell]);
            let out = tick(&mut s, &cfg, 2, 43, &[ask(0)]);
            let said = of_type(&out, 2, 173);
            assert_eq!((said.len(), said[0].len(), &said[0][..4]), (1, 16, &[0; 4][..]));
            // The spin of the body, not its speed.
            let spin = s.physics.as_ref().unwrap().trunk_spin(0).unwrap();
            assert!(spin.iter().any(|v| v.abs() > 0.001), "it topples: {spin:?}");
            let sent: Vec<u8> = spin.into_iter().flat_map(f32::to_le_bytes).collect();
            assert_eq!(said[0][4..], sent[..]);
            assert!(of_type(&out, 1, 173).is_empty(), "the asker alone");
            assert!(of_type(&tick(&mut s, &cfg, 2, 43, &[ask(1)]), 2, 173).is_empty());
            assert_eq!(s.counters.unhandled_requests, 0);
        });
    }

    /// A tree that is down is down for who joins (event 62), in the save
    /// and after a restart; while all stand none is kept.
    #[test]
    fn a_fallen_tree_stays_down() {
        const TREES: [[f64; 3]; 2] = [[5.0, 20.0, 5.0], [9.0, 20.0, 5.0]];
        let (mut s, cfg) = two_in_the_world();
        plant(&mut s, "down", &TREES);
        let item = |s: &Sessions| Event::LoadTreeStates { data: s.woods.forest.save() }.to_item().unwrap();
        let standing = item(&s);
        crate::world::tests::add_recorded(s.world.as_mut().unwrap(), standing.clone());
        s.set_physics(None);
        let kept = |s: &mut Sessions| s.world_to_keep(None, &[]).unwrap().events.into_iter().find(|e| e.type_id == 62);
        assert_eq!(kept(&mut s), None, "all stand");
        s.woods.forest.hit(0, 1, &mut || 0);
        tick(&mut s, &cfg, 2, 43, &[]);
        let down = item(&s);
        assert_ne!(down, standing);
        // Who joins.
        tick(&mut s, &cfg, 3, 44, &[named("carol")]);
        let out = tick(&mut s, &cfg, 3, 44, &[Message::SetLoaded]);
        let told = |kind: u32| of_type(&out, 3, kind);
        assert_eq!((told(62), told(63).len()), (vec![down.body.clone()], 0));
        // A restart.
        let saved = s.world_to_keep(None, &[]).unwrap();
        let (read, _) = crate::save::WorldSave::decode(&saved.encode()).unwrap();
        let mut world = crate::world::tests::sample();
        read.restore(&mut world, None, None);
        assert_eq!(world.recorded(62), Some(&down.body[..]));
        let mut next = Sessions::new();
        next.set_world(world);
        next.set_physics(None);
        assert_eq!(kept(&mut next), Some(down.clone()), "kept without the game's files too");
        plant(&mut next, "down again", &TREES);
        assert_eq!((item(&next), kept(&mut next)), (down.clone(), Some(down)));
    }

    /// The forest's fires come back with the world: the trees as they burn,
    /// and what the addons were told of, which are not told again. A server
    /// without the game's files hands both on (v1.15.33 `sub_140531A40`).
    #[test]
    fn a_forest_fire_is_kept_with_the_world() {
        let trees: Vec<[f64; 3]> = (0..8).map(|i| [30.0 + 3.0 * f64::from(i), 5.0, 100.0]).collect();
        let (mut s, cfg) = two_in_the_world();
        plant(&mut s, "kept", &trees);
        for at in &trees {
            s.woods.forest.light_at(*at, 1.0);
        }
        tick(&mut s, &cfg, 2, 43, &[]);
        let fires = s.woods.tracked.fires().to_vec();
        assert_eq!(fires.len(), 1);
        let state = s.woods.forest.save();
        let file = s.world_to_keep(None, &[]).unwrap().encode();
        let (saved, bad) = crate::save::WorldSave::decode(&file).unwrap();
        assert_eq!((bad, &saved.forest_fires), (0, &fires));
        let again = || {
            let mut world = crate::world::tests::sample();
            saved.restore(&mut world, None, None);
            let mut s = Sessions::new();
            s.set_world(world);
            s.set_weather_clock(saved.weather_clock.unwrap());
            s
        };
        let mut s = again();
        let without = s.world_to_keep(None, &[]).unwrap();
        assert_eq!(without.forest_fires, fires);
        assert_eq!(without.events.iter().find(|e| e.type_id == 62), Event::LoadTreeStates { data: state.clone() }.to_item().ok().as_ref());
        plant(&mut s, "again", &trees);
        assert_eq!((s.woods.forest.save(), s.woods.tracked.fires()), (state, &fires[..]));
        assert_eq!(s.woods.tracked.tick(&s.woods.forest), []);
        // (The sample has no map of the discovered tiles.)
        let last = crate::save::WorldSave { discovered: saved.discovered.clone(), ..s.world_to_keep(None, &[]).unwrap() };
        assert_eq!(last.encode(), file);
    }

    /// The trees' fires go by the wind the weather had a tick before their
    /// step (v1.15.33 `sub_1404BAE70`).
    #[test]
    fn the_forests_wind_is_that_of_the_tick_before() {
        let (mut s, _) = two_in_the_world();
        plant(&mut s, "wind", &[[30.0, 5.0, 100.0]]);
        for _ in 0..90 {
            s.woods.forest.wind = [9.0; 3];
            s.forest_step();
            assert_eq!(s.woods.forest.wind != [9.0; 3], s.woods.forest.counter() == 0);
        }
    }

    /// A lit flare - state 3, and no smoke - lights the tree nearest to it
    /// within a metre (v1.15.33 `sub_1404BDAC0`).
    #[test]
    fn a_lit_flare_lights_a_tree() {
        let (mut s, cfg) = two_in_the_world();
        plant(&mut s, "flare", &[[30.0, 5.0, 100.0], [31.5, 5.0, 100.0]]);
        s.loose.push(Object::new(900, Body::Other(63), sw_proto::object::translation([30.9, 5.0, 100.0])));
        // A hand flare lights none, whatever its object says.
        let mut lit = |kind: u32, state: u32, smoke: bool| {
            let flare = s.loose.last_mut().unwrap();
            (flare.body, flare.flare_state, flare.flare_smoke) = (Body::Other(kind), state, smoke);
            of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 63).iter().map(|b| (b[0], b[12])).collect::<Vec<_>>()
        };
        assert_eq!(lit(63, 2, false), []);
        assert_eq!(lit(63, 3, true), []);
        assert_eq!(lit(57, 3, false), []);
        assert_eq!(lit(63, 3, false), [(1, 1)]);
        // The other is within reach too.
        assert_eq!(lit(63, 3, false), [(1, 0)]);
        assert_eq!(lit(63, 3, false), []);
    }

    /// An extinguisher that is on in the hand of a character nobody plays
    /// sprays as a player's does (v1.15.33 `sub_140613750`).
    #[test]
    fn an_npcs_fire_extinguisher_puts_out_a_fire() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        looks(&mut s, 0.0);
        let mut npc = bob(&mut s).clone();
        npc.id = 900;
        let stand = [npc.transform[12], npc.transform[13], npc.transform[14]];
        let on = sw_proto::object::Item { item: crate::character::EXTINGUISHER, uses: 1, is_active: true, ..sw_proto::object::Item::EMPTY };
        crate::character::set_slot(&mut npc, 1, on);
        s.loose.push(npc);
        let fire = s.spawn_fire(sw_proto::object::translation([stand[0], stand[1] + 1.0, stand[2] + 4.0]), 1.0, 0.7, true, false, 0, 0.5, 1.0).unwrap();
        let mut ticks = 0;
        while s.world_fires.of_object(fire).is_none_or(|f| f.lit) {
            // No ground here: he is held where he stood.
            s.physics.as_mut().unwrap().teleport_npc(900, stand);
            tick(&mut s, &cfg, 2, 43, &[]);
            ticks += 1;
            assert!(ticks < 400, "{:?}", s.world_fires.of_object(fire));
        }
        crate::character::set_slot(s.loose.iter_mut().find(|o| o.id == 900).unwrap(), 1, sw_proto::object::Item::EMPTY);
        for _ in 0..310 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(!s.spraying.hands.moves());
    }

    /// The drops of an oil rig's blowout fly with its body's, through
    /// everything, and put out a fire in their way; they hang there no
    /// longer than others when it stops (v1.15.33 `sub_1403B6400`).
    #[test]
    fn a_blowout_puts_out_a_fire() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let stand = [100.0, 60.0, 100.0];
        s.host_teleport(2, stand);
        let definition = Definition::parse(crate::vehicle::tests::SMALL, None).unwrap();
        s.spawn_vehicle("rig", definition, Transform { pos: [130.0, 60.0, 100.0], ..Transform::default() }).unwrap();
        let fire = s.spawn_fire(sw_proto::object::translation([120.0, 60.0, 100.0]), 1.0, 0.7, true, false, 0, 0.5, 1.0).unwrap();
        s.stream_now();
        let vehicle = s.world().unwrap().spawned()[0].id;
        let gush = crate::physics::oil_rig::Gush { vehicle, body: 0, mouth: u32::MAX - 3, at: [120.0, 80.0, 100.0], velocity: [0.0, -2.0, 0.0] };
        let mut ticks = 0;
        while s.world_fires.of_object(fire).is_none_or(|f| f.lit) {
            s.physics.as_mut().unwrap().rigs.gushes.push(gush);
            tick(&mut s, &cfg, 2, 43, &[]);
            ticks += 1;
            assert!(ticks < 300, "{:?}", s.world_fires.of_object(fire));
        }
        assert!(s.spraying.bodies[&(vehicle, 0)].moves());
        for _ in 0..302 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(!s.spraying.bodies[&(vehicle, 0)].moves());
    }

    /// `server.spawnFire` / `setFireData` / `getFireData` (`sub_1405A4D60`,
    /// `sub_1405AC910`, `sub_1405ACB50`) and the fire manager's tick
    /// (`sub_1403FF510`): a lit fire object gets a record that burns and
    /// that it takes back; put out it is told with event 82; an explosive
    /// one goes off at its ignition point as `spawnExplosion` does (events
    /// 116 and 117).
    #[test]
    fn fire_objects_burn_in_the_fire_manager_and_an_explosive_one_goes_off() {
        use sw_proto::damage::SpawnExplosion;
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let [x, y, z] = s.world().unwrap().spawn_position();
        let at = sw_proto::object::translation([x, y, z]);
        let id = s.spawn_fire(at, 2.0, 0.7, true, false, 0, 0.5, 1.0).unwrap();
        assert_eq!(s.fire_data(id), Some(true));
        // Loaded by the streamer's next pass, for a player is near.
        let mut ticks = 0;
        while s.world_fires.of_object(id).is_none() {
            tick(&mut s, &cfg, 2, 43, &[]);
            ticks += 1;
            assert!(ticks <= 64, "no record");
        }
        tick(&mut s, &cfg, 2, 43, &[]);
        let record = s.world_fires.of_object(id).unwrap().clone();
        assert!((record.magnitude - 0.700_1).abs() < 1e-6 && record.lit && record.size == 2.0, "{record:?}");
        tick(&mut s, &cfg, 2, 43, &[]);
        let object = s.loose.iter().find(|o| o.id == id).unwrap();
        assert!((object.fire_magnitude - 0.700_1).abs() < 1e-6 && object.is_fire_lit);
        // Far from everybody, a fire is never loaded: no record.
        let far = s.spawn_fire(sw_proto::object::translation([x + 5000.0, y, z]), 1.0, 0.7, true, false, 0, 0.5, 1.0).unwrap();
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        s.set_fire_data(id, false, false);
        let out = s.end_tick();
        let mut told = (id as u32).to_le_bytes().to_vec();
        told.push(0);
        assert_eq!(of_type(&out, 1, 82), [told]);
        assert_eq!(s.fire_data(id), Some(false));
        assert_eq!(s.fire_data(id + 100), None);
        // Explosive: lit at 0.20005, it goes off past 0.2001 on its first
        // tick once loaded, once.
        let bomb = s.spawn_fire(sw_proto::object::translation([x + 5.0, y, z]), 1.0, 0.0, true, true, 0, 0.200_1, 3.0).unwrap();
        let mut gone_off = Vec::new();
        for _ in 0..130 {
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            gone_off.extend(of_type(&out, 2, 117));
        }
        assert_eq!(gone_off, [SpawnExplosion { position: [x + 5.0, y, z], magnitude: 3.0, size: 1.0 }.to_item().body]);
        assert!(s.world_fires.of_object(bomb).unwrap().detonated);
        assert!(s.loose.iter().find(|o| o.id == bomb).unwrap().is_explosion_detonated);
        assert!(s.world_fires.of_object(far).is_none());
    }

    /// A flare launcher's chaff (request 87 from a launcher, `@60`, with
    /// `@65`): object 68 with a body that flies (movable 53). Alive 31
    /// ticks, it is where it flew: every peer is told event 118 with that
    /// place and 360 (`sub_1404483E0`), the object goes (event 79), and
    /// the server's own list has the cloud, which the radars read.
    #[test]
    fn a_launchers_chaff_flies_half_a_second_and_becomes_a_cloud() {
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let [x, y, z] = s.world().unwrap().spawn_position();
        let at = [x, y + 50.0, z];
        let mut body = Vec::new();
        for v in at {
            body.extend_from_slice(&v.to_le_bytes());
        }
        for v in [0.0f32, 0.0, 40.0, 40.0] {
            body.extend_from_slice(&v.to_le_bytes());
        }
        body.extend_from_slice(&0u32.to_le_bytes());
        body.extend_from_slice(&[1, 0, 0, 0, 0, 1]);
        s.launch_flare(&body);
        let chaff = s.loose.last().unwrap();
        assert_eq!(chaff.kind(), 68);
        let id = chaff.id as u32;
        let (mut told, mut gone, mut ticks) = (Vec::new(), Vec::new(), 0);
        while told.is_empty() {
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            told.extend(of_type(&out, 1, 118));
            gone.extend(of_type(&out, 1, 79));
            assert_eq!(of_type(&out, 2, 118).len(), told.len());
            ticks += 1;
            assert!(ticks <= 40, "no event 118");
        }
        let f64_at = |b: &[u8], k: usize| f64::from_le_bytes(b[k..k + 8].try_into().unwrap());
        let event = &told[0];
        let cloud = [f64_at(event, 0), f64_at(event, 8), f64_at(event, 16)];
        let strength = f32::from_le_bytes(event[24..28].try_into().unwrap());
        eprintln!("chaff: launched at {at:?} at 40 m/s along +z: a cloud after {ticks} ticks at {cloud:?}, strength {strength}");
        assert_eq!((told.len(), ticks, event.len(), strength), (1, 31, 28, 360.0));
        assert!(cloud[2] - at[2] > 15.0 && cloud[1] < at[1], "it did not fly: {cloud:?}");
        assert_eq!(gone, [id.to_le_bytes().to_vec()]);
        assert!(s.loose.iter().all(|o| o.id as u32 != id));
        assert_eq!(s.world_fires.chaff.len(), 1);
        assert_eq!(s.world_fires.chaff[0].position, cloud);
        // It lasts 360 ticks of the fire manager, then goes.
        for _ in 0..400 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(s.world_fires.chaff.is_empty());
    }

    /// `server.addDamage` (`sub_1405AFE10`): above 0 a contact of kind 0 at
    /// the voxel told to everybody and taken; below 0 a repair of the
    /// server's copy alone; no component there, nothing. And
    /// `server.spawnExplosion`: an EMP of a tick, then the explosion when
    /// its magnitude is above 0.
    #[test]
    fn add_damage_and_spawn_explosion_do_as_the_original_hosts() {
        use sw_proto::damage::{SpawnEmp, SpawnExplosion, VehicleContact};
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let parts: Vec<(&str, u8, &str, [i32; 3], &str)> = (0..9).map(|i| ("01_block", 0, "", [i % 3, 0, i / 3], "")).collect();
        let definition = Definition::parse(&built(&parts, &[]), Some(&mut driving())).unwrap();
        s.spawn_vehicle("plate", definition, Transform { pos: [0.0, 50.0, 0.0], ..Transform::default() }).unwrap();
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        let damage = |s: &Sessions| s.world().unwrap().spawned()[0].logic.as_ref().unwrap().damage().values().map(|(_, _, d)| d).collect::<Vec<_>>();
        let within = |s: &mut Sessions, f: &mut dyn FnMut(&mut Sessions)| {
            s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
            f(s);
            s.end_tick()
        };
        let out = within(&mut s, &mut |s| assert!(s.add_damage(1, 4000.0, 2.0, [1, 0, 1])));
        let told: Vec<VehicleContact> = of_type(&out, 1, 52).iter().filter_map(|b| VehicleContact::read(b)).collect();
        assert_eq!(told.len(), 1, "{told:?}");
        assert_eq!((told[0].kind, told[0].vehicle_id, told[0].body, told[0].amount, told[0].radius, told[0].flag), (0, 1, 0, 4000.0, 2.0, false));
        assert_eq!(damage(&s), [3; 9]);
        // Mending by 1 within 0.25 m (2 voxels, |d|^2 < 4): the middle
        // block and the eight around it, and nobody is told.
        let out = within(&mut s, &mut |s| assert!(s.add_damage(1, -1.0, 0.25, [1, 0, 1])));
        assert!(of_type(&out, 1, 52).is_empty() && of_type(&out, 1, 25).is_empty());
        assert_eq!(damage(&s), [2; 9]);
        let out = within(&mut s, &mut |s| assert!(!s.add_damage(1, 4000.0, 2.0, [9, 0, 9]) && !s.add_damage(2, 4000.0, 2.0, [1, 0, 1])));
        assert!(of_type(&out, 1, 52).is_empty());
        let out = within(&mut s, &mut |s| {
            s.spawn_explosion([1.0, 2.0, 3.0], 0.5);
            s.spawn_explosion([4.0, 5.0, 6.0], 0.0);
        });
        let emp = |at: [f64; 3]| SpawnEmp { position: at, ticks: 1, inner: 0.5, outer: 1.0 }.to_item().body;
        assert_eq!(of_type(&out, 2, 116), [emp([1.0, 2.0, 3.0]), emp([4.0, 5.0, 6.0])]);
        assert_eq!(of_type(&out, 2, 117), [SpawnExplosion { position: [1.0, 2.0, 3.0], magnitude: 0.5, size: 1.0 }.to_item().body]);
        assert_eq!(damage(&s), [2; 9]);
        // The server's own peer takes the explosion (`sub_1405FAC80`): a
        // record of magnitude 0.5 that the next tick works.
        assert_eq!(s.blasts.list.len(), 1);
        assert_eq!((s.blasts.list[0].position, s.blasts.list[0].magnitude, s.blasts.list[0].ticks), ([1.0, 2.0, 3.0], 0.5, 270));
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!(s.blasts.list[0].ticks, 269);
    }

    /// The sky's lightning on the server (`weather_waves.md` 5.3): with its
    /// setting and rain above 0.8 the countdown runs; request 67 puts it
    /// to 0 and the same tick's sky strikes from a cloud farther than
    /// 500 m (event 120 to everybody) and lights the server's own flash.
    #[test]
    fn lightning_strikes_when_its_countdown_runs_out() {
        let (mut s, cfg) = two_in_the_world();
        let world = s.world.as_mut().expect("a world");
        let mut settings = world.settings().unwrap_or_else(|| cfg.game_settings(0));
        settings.lightning = true;
        settings.event_flags = 0;
        world.set_settings(&settings).expect("encoded");
        s.sky.weather.override_weather = true;
        (s.sky.weather.rain, s.sky.weather.rain_target) = (1.0, 1.0);
        s.lightning.countdown = 5;
        let out = tick(&mut s, &cfg, 2, 43, &[]);
        assert!(of_type(&out, 2, 120).is_empty());
        assert_eq!(s.lightning.countdown, 4);
        // The sky asks for 256 clouds for the next tick; these are the 32 of
        // the dry ticks before (the clouds step first).
        assert_eq!((s.clouds.list.len(), s.clouds.wanted), (32, 256));
        // The request is taken in its tick; the strike comes in the sky's
        // first tick after it.
        let out = tick(&mut s, &cfg, 2, 43, &[menu(67, vec![])]);
        let mut struck = of_type(&out, 2, 120);
        if struck.is_empty() {
            assert_eq!(s.lightning.countdown, 0);
            struck = of_type(&tick(&mut s, &cfg, 2, 43, &[]), 2, 120);
        }
        assert_eq!(struck.len(), 1);
        let at: Vec<f64> = struck[0].chunks(8).map(|b| f64::from_le_bytes(b.try_into().expect("8 bytes"))).collect();
        assert!(at[0] * at[0] + at[1] * at[1] + at[2] * at[2] > 250_000.0, "{at:?}");
        assert!(of_type(&out, 2, 116).is_empty(), "no vehicle to strike");
        assert!(s.lightning.flash.lit && s.lightning.countdown >= 720);
        // No strike while the flash is lit.
        s.lightning.countdown = 0;
        let out = tick(&mut s, &cfg, 2, 43, &[]);
        assert!(of_type(&out, 2, 120).is_empty());
    }

    /// A vehicle as large as the players' (a live server's ferry of 40 154
    /// components gave a client 1.54 MB): what it is made of goes out alone
    /// on channel 1, after the tick's packet on channel 0, as the original's
    /// `sub_140600E10` -> `P+240` -> `sub_140173170` sends it - not inside the
    /// tick's packet, where every update after it waited until all of it
    /// had passed (six seconds of a frozen world for the ferry). Through a
    /// link paced like Steam's (512 KiB of buffer, 256 KiB/s) the updates
    /// keep coming: none waits longer than one buffer of Steam's takes to
    /// drain, and no tick hands over more than that buffer holds.
    #[test]
    fn a_huge_vehicles_data_goes_out_alone_on_channel_1_and_the_updates_keep_coming() {
        use sw_net::memory::PacedLink;
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        const SEATS: i32 = 2400;
        let seats: Vec<(&str, [i32; 3], Vec<u8>)> = (0..SEATS).map(|i| ("seat", [i % 40, i / 40 % 20, i / 800], vec![0x55; 40])).collect();
        let spawn = sw_proto::RequestSpawnVehicle {
            transform: Transform { pos: [-27.75, 1.5, -4.25], ..Transform::default() },
            blob_90: sw_proto::pack::pack(&workbench_vehicle(&seats)),
            str_b0: b"edit1".to_vec(),
            str_c0: b"Ferry".to_vec(),
            entries_e8: vec![sw_proto::message::NamedValue { name: b"seat".to_vec(), value: SEATS as u32 }],
            ..Default::default()
        };
        tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
        s.streamer.pass_next_tick();
        tick(&mut s, &cfg, 2, 43, &[]);
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!(s.world().unwrap().spawned().len(), 1, "{:?}", texts(&mut s));
        // Alice's connection, paced like Steam's.
        let mut host = sw_net::Host::default();
        let mut link = PacedLink::steam();
        link.inner.deliver(42, sw_net::CONTROL_CHANNEL, &[sw_net::control::CONNECT]);
        host.poll(&mut link, 0);
        let one_buffer = (link.buffer / link.per_step) as u32 + 2;
        let mut made_at = HashMap::default();
        let (mut longest, mut complete, mut size) = (0, None, 0);
        for step in 0..1500u32 {
            let asks = if step == 0 { vec![request(1, vec![Request::GetVehicleData { vehicle_id: 1 }])] } else { Vec::new() };
            let out = tick(&mut s, &cfg, 1, 42, &asks);
            let to_alice = out.iter().find(|o| o.peer_id == 1).unwrap();
            let [Message::Update(update), ..] = &to_alice.messages[..] else { panic!("got {:?}", to_alice.messages) };
            made_at.insert(update.tick, step);
            if step == 0 {
                // The answer, alone, after the tick's packet.
                let [Message::SetVehicleData(data)] = &to_alice.bulk[..] else { panic!("got {:?}", to_alice.bulk) };
                assert_eq!((data.vehicle_id, data.state.len()), (1, 446 * SEATS as usize));
                let packets = to_alice.packets();
                assert_eq!(packets.iter().map(|(channel, _)| *channel).collect::<Vec<_>>(), [sw_net::CHANNEL_MAIN, sw_net::CHANNEL_BULK]);
                size = packets[1].1.as_ref().unwrap().len();
                assert!(size > 2 * sw_net::frame::MAX_FRAGMENT_PAYLOAD, "{size} bytes: three fragments or more");
            } else {
                assert!(to_alice.bulk.is_empty());
            }
            for (channel, packet) in to_alice.packets() {
                assert!(host.send(1, channel, packet.unwrap()));
            }
            host.update(&mut link, step as u64 * 16);
            assert!(link.waiting_bytes() <= link.buffer);
            link.step();
            for b in link.take_received_by(42) {
                match &sw_proto::decode(&b).messages[..] {
                    [Message::SetVehicleData(data)] => {
                        assert_eq!((b.len(), data.vehicle_id), (size, 1));
                        complete = Some(step);
                    }
                    [Message::Update(u), ..] => longest = longest.max(step - made_at[&u.tick]),
                    other => panic!("got {other:?}"),
                }
            }
            if complete.is_some_and(|c| step > c + 150) {
                break;
            }
        }
        let complete = complete.expect("the vehicle's data arrives");
        assert!(longest <= one_buffer, "an update waited {longest} ticks, Steam's buffer drains in {one_buffer}");
        // All of it in about the time its bytes take at that rate.
        let whole = (size / link.per_step) as u32;
        assert!((whole..whole + 40).contains(&complete), "complete at tick {complete}, its bytes take {whole}");
    }

    #[test]
    fn everybody_is_warned_of_a_heavy_vehicle_before_it_is_told() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let spawn = sw_proto::RequestSpawnVehicle {
            transform: Transform { pos: [-27.75, 1.5, -4.25], ..Transform::default() },
            blob_90: sw_proto::pack::pack(&raft()),
            str_b0: b"edit1".to_vec(),
            str_c0: b"Raft".to_vec(),
            ..Default::default()
        };
        tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
        s.world.as_mut().unwrap().unloaded_mut()[0].definition.lights = 51;
        let mut out = tick(&mut s, &cfg, 2, 43, &[]);
        out.extend(tick(&mut s, &cfg, 2, 43, &[]));
        let warning = Event::AddHudNotification {
            title: b"WARNING".to_vec(),
            text: b"Performance Warning: A vehicle has loaded that contains a large number of lights.".to_vec(),
            kind: 7,
        };
        for peer in [1, 2] {
            let told: Vec<Event> = all_events(&out, peer).into_iter().filter(|e| matches!(e, Event::AddHudNotification { .. } | Event::AddVehicle(_))).collect();
            assert!(matches!(&told[..], [first, Event::AddVehicle(_)] if *first == warning), "peer {peer} got {told:?}");
        }
    }

    #[test]
    fn a_vehicle_is_spawned_from_a_workbench() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let spawn = sw_proto::RequestSpawnVehicle {
            transform: Transform { pos: [-27.75, 1.5, -4.25], ..Transform::default() },
            blob_90: sw_proto::pack::pack(&raft()),
            str_b0: b"edit1".to_vec(),
            str_c0: b"Raft".to_vec(),
            entries_e8: vec![sw_proto::message::NamedValue { name: b"01_block".to_vec(), value: 2 }],
            ..Default::default()
        };
        let out = tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
        let to = |out: &[Outgoing], peer: PeerId| Pool::Items(items_to(out, peer)).events().expect("ported event types");
        // The spawn is a record; the streamer's next pass loads it and
        // everybody is told of it (event 43), where the workbench put it: by
        // its centre of mass, as the original tells it.
        let (to_alice, to_bob) = (to(&out, 1), to(&out, 2));
        // The bill (two blocks at 25) is charged even with every component
        // unlocked (sub_1405FE700 only skips its checks then); the request
        // names a workbench area, so its tile's warehouse row follows.
        let row = Event::UpdateWorkbenchInventory { qword_10: 0, values: [100, 0, 500f32.to_bits(), 200f32.to_bits(), 0] };
        assert_eq!(to_alice, [Event::SetCurrency { dword_10: 19_950, dword_14: 5 }, row], "got {to_alice:?}");
        let to_bob: Vec<_> = to_bob.into_iter().filter(|event| !matches!(event, Event::SetCurrency { .. } | Event::UpdateWorkbenchInventory { .. })).collect();
        // Not the original's 0..60 ticks of the streamer's wait: a workbench
        // spawn runs the streamer's pass in the next tick, so the vehicle is
        // loaded within the next two ticks.
        let first = tick(&mut s, &cfg, 2, 43, &[]);
        let second = tick(&mut s, &cfg, 2, 43, &[]);
        let loaded = if to(&first, 1).iter().any(|e| matches!(e, Event::AddVehicle(_))) { first } else { second };
        // Its load tells the money again (`sub_140538AF0`).
        let [Event::AddVehicle(added), Event::SetCurrency { dword_10: 19_950, dword_14: 5 }] = &to(&loaded, 1)[..] else {
            panic!("got {:?}", to(&loaded, 1))
        };
        assert_eq!(to(&loaded, 2), to(&loaded, 1));
        assert_eq!((added.vehicle_id, added.transform.pos, added.is_first_spawn), (1, [-27.625, 1.5625, -4.25], true));
        let Event::SetVehicleBodyMotionState { bodies, .. } = s.world().unwrap().spawned()[0].at_rest(0) else { panic!() };
        // Its body - its reference, in the world - is where its weight is: a kilogram at the origin, one a
        // voxel above, two a voxel to the side.
        let [sw_proto::world::BodyMotion::Absolute { position, .. }] = &bodies[..] else { panic!("got {bodies:?}") };
        assert_eq!(*position, [-27.75 + 0.125, 1.5 + 0.0625, -4.25]);
        // What did not survive goes to the log only: no chat line for it.
        assert!(to_bob.is_empty(), "got {to_bob:?}");
        let log = texts(&mut s);
        let packed = sw_proto::pack::pack(&raft()).len();
        assert_eq!(
            log[0],
            format!(
                "INFO peer 2 \"bob\" asked to spawn \"Raft\" from the workbench \"edit1\" at (-27.8, 1.5, -4.2), \
                 {packed} byte(s) packed, 1 kind(s) of component in the bill"
            )
        );
        assert!(log[1].starts_with("INFO vehicle 1 spawned from \"Raft\" at (-27.8, 1.5, -4.2): 1 body(ies), 3 component(s), 4 kg, "), "{}", log[1]);
        // Its seat is of its logic, and of what drives it.
        assert_eq!(log[2], "INFO vehicle 1: 1 part(s) in its logic, 0 link(s) between them, 0 link(s) to other things");
        assert!(log[3].starts_with("INFO vehicle 1: driven by 1 seat(s), 0 motor(s) and engine(s), 0 wheel(s), "), "{}", log[3]);
        // Two blocks, 4 bytes each, and a seat's 446.
        assert_eq!(log[4], "INFO vehicle 1: its state, 454 byte(s), is told to clients");
        assert!(log[5].starts_with("INFO vehicle 1: 3 solid voxel(s) and 0 cell(s) of enclosed space displace 0 m3, which carries "), "{}", log[5]);
        assert_eq!(log[6], "INFO vehicle 1: the settings of 1 component(s) were passed over and are as new on clients: seat");
        // What reading it cost, all of it on the tick here; then its load.
        assert!(log[7].starts_with("INFO vehicle 1: read in ") && log[7].contains("all of it on the tick"), "{}", log[7]);
        assert!(log[8].starts_with("INFO vehicle 1 (\"Raft\") loaded at"), "{}", log[8]);
        assert_eq!(log.len(), 9);

        // A client that asks what it is made of gets the text form.
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::GetVehicleData { vehicle_id: 1 }])]);
        let to_alice = out.iter().find(|o| o.peer_id == 1).unwrap();
        let ([Message::Update(_)], [Message::SetVehicleData(data)]) = (&to_alice.messages[..], &to_alice.bulk[..]) else {
            panic!("got {:?}", to_alice)
        };
        let text = String::from_utf8(sw_proto::pack::unpack(&data.definition).unwrap()).unwrap();
        assert!(text.starts_with("<?xml version=\"1.0\" encoding=\"UTF-8\"?><vehicle data_version=\"3\" bodies_id=\"5\">"), "{text}");
        assert_eq!(text.matches("<c d=\"01_block\">").count(), 2);
        assert!(text.contains("<c d=\"seat\"><o r=\"1,0,0,0,1,0,0,0,1\""));
        assert_eq!(s.counters.unhandled_messages, 0);
    }

    #[test]
    fn a_workbench_spawn_charges_the_client_bill_and_respects_money_settings() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let career = ServerConfig { unlock_components: false, ..ServerConfig::default() }.game_settings(0);
        s.world.as_mut().unwrap().set_settings(&career).unwrap();
        s.money = 500;
        s.research = 7;
        s.currency_initialized = true;
        let spawn = || {
            Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
                transform: Transform { pos: [-27.75, 1.5, -4.25], ..Transform::default() },
                blob_90: sw_proto::pack::pack(&raft()),
                str_c0: b"Raft".to_vec(),
                // The vehicle also has a seat, but the original bills only
                // what the client lists here: two blocks at 25 each.
                entries_e8: vec![sw_proto::message::NamedValue { name: b"01_block".to_vec(), value: 2 }],
                ..Default::default()
            })
        };

        let out = tick(&mut s, &cfg, 2, 43, &[spawn()]);
        assert_eq!(s.money, 450);
        let balance = [450u32.to_le_bytes(), 7u32.to_le_bytes()].concat();
        assert_eq!((of_type(&out, 1, 98), of_type(&out, 2, 98)), (vec![balance.clone()], vec![balance]));

        // A later bill that exceeds the balance is silently refused.
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        s.money = 20;
        let out = tick(&mut s, &cfg, 2, 43, &[spawn()]);
        assert_eq!(s.world().unwrap().records().count(), 1);
        assert!(of_type(&out, 1, 98).is_empty() && of_type(&out, 2, 98).is_empty());

        // Infinite money still permits the spawn but leaves the balance
        // unchanged; the broadcast follows every successful spawn.
        let infinite = ServerConfig { unlock_components: false, infinite_money: true, ..ServerConfig::default() }.game_settings(0);
        s.world.as_mut().unwrap().set_settings(&infinite).unwrap();
        let out = tick(&mut s, &cfg, 2, 43, &[spawn()]);
        assert_eq!(s.world().unwrap().records().count(), 2);
        assert_eq!(s.money, 20);
        let balance = [20u32.to_le_bytes(), 7u32.to_le_bytes()].concat();
        assert_eq!((of_type(&out, 1, 98), of_type(&out, 2, 98)), (vec![balance.clone()], vec![balance]));
    }

    #[test]
    fn a_vehicle_from_a_workbench_is_read_off_the_tick_and_taken_in_later() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        s.prepare_off_tick(2).unwrap();
        let spawn = |name: &[u8], blob: Vec<u8>| {
            Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
                transform: Transform { pos: [-27.75, 1.5, -4.25], ..Transform::default() },
                blob_90: blob,
                str_c0: name.to_vec(),
                ..Default::default()
            })
        };
        // Bob asks for two and something that does not unpack; Alice for one.
        let raft = sw_proto::pack::pack(&raft());
        tick(&mut s, &cfg, 2, 43, &[spawn(b"First", raft.clone()), spawn(b"Broken", b"nonsense".to_vec()), spawn(b"Second", raft.clone())]);
        tick(&mut s, &cfg, 1, 42, &[spawn(b"Hers", raft.clone())]);
        // Nothing is spawned on the tick of the request.
        assert!(s.world().unwrap().spawned().is_empty());
        let mut told_bob = Vec::new();
        let until = std::time::Instant::now() + std::time::Duration::from_secs(30);
        while (s.world().unwrap().spawned().len() < 3 || s.preparing() > 0) && std::time::Instant::now() < until {
            std::thread::sleep(std::time::Duration::from_millis(2));
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            told_bob.extend(Pool::Items(items_to(&out, 2)).events().expect("ported event types"));
        }
        let spawned: Vec<(u32, String)> = s.world().unwrap().spawned().iter().map(|v| (v.id, v.name.clone())).collect();
        // Bob's in the order he asked; Alice's wherever it was finished.
        let bobs: Vec<&str> = spawned.iter().map(|(_, n)| n.as_str()).filter(|n| *n != "Hers").collect();
        assert_eq!(bobs, ["First", "Second"]);
        assert_eq!(spawned.len(), 3);
        // Everybody was told of each, and Bob why one was not spawned.
        assert_eq!(told_bob.iter().filter(|e| matches!(e, Event::AddVehicle(_))).count(), 3);
        let chat: Vec<String> = told_bob
            .iter()
            .filter_map(|e| match e {
                Event::ChatMessage { text, .. } => Some(String::from_utf8_lossy(text).into_owned()),
                _ => None,
            })
            .collect();
        assert!(chat.contains(&"The vehicle cannot be spawned: the vehicle does not unpack.".to_owned()), "{chat:?}");
        let log = texts(&mut s);
        assert!(log.iter().any(|l| l.starts_with("INFO vehicle 1: read in ") && l.contains("read on a thread of its own")), "{log:?}");
        // What the workbench needs back is kept as it came.
        let first = s.world().unwrap().spawned().iter().find(|v| v.name == "First").unwrap();
        assert_eq!(first.workbench.as_ref().map(|w| w.packed.to_vec()), Some(raft.clone()));

        // A player who leaves before his vehicle is read gets nothing.
        tick(&mut s, &cfg, 2, 43, &[spawn(b"Late", raft)]);
        let index = s.peers.iter().position(|p| p.peer_id == 2).unwrap();
        s.remove_peer(index, &AnyTicket, LeaveCause::Quit);
        let until = std::time::Instant::now() + std::time::Duration::from_secs(30);
        while s.preparing() > 0 && std::time::Instant::now() < until {
            std::thread::sleep(std::time::Duration::from_millis(2));
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        assert_eq!(s.world().unwrap().spawned().len(), 3);
        // And nothing hangs when the server goes.
        drop(s);
    }

    #[test]
    fn a_client_is_told_the_tiles_around_its_player() {
        let (mut s, cfg) = two_in_the_world();
        let to = |out: &[Outgoing], peer: PeerId| Pool::Items(items_to(out, peer)).events().expect("ported event types");
        // Bob goes eight kilometres north, to another island.
        let there = [-2.5, 5.5, 7993.0];
        let moved = Request::SetAuthoritativeTransform { position: there, vec_28: there, parent_ids: [0, 0] };
        let mut told = Vec::new();
        let mut alice = Vec::new();
        for _ in 0..30 {
            let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![moved.clone()])]);
            told.extend(to(&out, 2).into_iter().filter(|e| matches!(e, Event::RevealTile { .. } | Event::AddTile { .. })));
            alice.extend(to(&out, 1).into_iter().filter(|e| matches!(e, Event::AddTile { .. })));
        }
        // The five by five around tile (0, 8), each revealed and added, on
        // the tick he is there; everybody is told (sub_140482320).
        assert_eq!(told.len(), 50, "{told:?}");
        assert_eq!(told[..2], [Event::RevealTile { x: -2, y: 6 }, Event::AddTile { x: -2, y: 6, flag: false }]);
        assert!(told.contains(&Event::AddTile { x: 0, y: 8, flag: false }) && told.contains(&Event::AddTile { x: 2, y: 10, flag: false }));
        assert_eq!(alice.len(), 25);
        // Once: staying there, Bob is told no more; and one tile on, only
        // the row that is new.
        let mut later = Vec::new();
        for step in 0..60 {
            let at = if step < 30 { there } else { [990.0, 5.5, 7993.0] };
            let report = Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] };
            let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![report])]);
            later.extend(to(&out, 2).into_iter().filter(|e| matches!(e, Event::AddTile { .. })));
        }
        assert_eq!(later.len(), 5, "{later:?}");
        assert!(later.iter().all(|e| matches!(e, Event::AddTile { x: 3, .. })));
        assert!(texts(&mut s).contains(&"INFO tiles: 25 wanted, 0 no longer".to_owned()));
        // Alice stays by the base and keeps its tiles; Bob's first two
        // columns, which nobody is within three tiles of once he is two
        // tiles further, go at the keep check.
        let mut removed = Vec::new();
        for _ in 0..61 {
            let at = [2500.0, 5.5, 7993.0];
            let report = Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] };
            let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![report])]);
            removed.extend(to(&out, 1).into_iter().filter(|e| matches!(e, Event::RemoveTile { .. })));
        }
        assert_eq!(removed.len(), 10, "{removed:?}");
        assert!(removed.iter().all(|e| matches!(e, Event::RemoveTile { x: -2 | -1, .. })));
    }

    /// A live server's case of 2026-11-21: a player fast-travels to the
    /// multiplayer base on island 43, tile (-8, 11), and sits down in a
    /// vehicle there. The tiles around him stay, though his client now
    /// gives his place in the vehicle's body (the streamer reads peer +64:
    /// the world place it also gives, the body here not being in any
    /// physics); none around the world's origin is wanted for him.
    /// Respawned, he is at the spawn point for the streamer at once, and
    /// what his client says for 60 ticks after is not taken.
    #[test]
    fn a_fast_traveller_who_sits_down_keeps_the_tiles_around_him() {
        let (mut s, cfg) = two_in_the_world();
        let to = |out: &[Outgoing], peer: PeerId| {
            let tiles: Vec<PoolItem> = items_to(out, peer).into_iter().filter(|i| matches!(i.type_id, 69 | 70 | 73)).collect();
            Pool::Items(tiles).events().expect("ported event types")
        };
        let around = |e: &Event, cx: i32, cy: i32| match e {
            Event::AddTile { x, y, .. } | Event::RemoveTile { x, y } => (x - cx).abs() <= 2 && (y - cy).abs() <= 2,
            _ => false,
        };
        // Alice goes away, so that only Bob keeps tiles near the origin.
        let far = [-120_000.0, 5.0, -120_000.0];
        let alice_far = Request::SetAuthoritativeTransform { position: far, vec_28: far, parent_ids: [0, 0] };
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![alice_far])]);
        let base = [-8120.0f64, 15.0, 11127.0];
        let travel: Vec<u8> = base.iter().flat_map(|v| v.to_le_bytes()).chain([0]).collect();
        let mut events = Vec::new();
        events.extend(to(&tick(&mut s, &cfg, 2, 43, &[menu(34, travel)]), 2));
        assert_eq!(s.peer(2).unwrap().world_at, Some(base));
        // His client, still where it was, keeps reporting that place for
        // a while: not taken.
        let old = [-2.5, 5.5, 7993.0];
        for _ in 0..30 {
            let stale = Request::SetAuthoritativeTransform { position: old, vec_28: old, parent_ids: [0, 0] };
            events.extend(to(&tick(&mut s, &cfg, 2, 43, &[request(2, vec![stale])]), 2));
        }
        assert_eq!(events.iter().filter(|e| matches!(e, Event::AddTile { .. }) && around(e, -8, 11)).count(), 25);
        assert!(!events.iter().any(|e| matches!(e, Event::AddTile { .. }) && around(e, 0, 8)));
        // Seated in vehicle 9 (body 0), his client gives his place in its
        // body and in the world: for 200 ticks, the tiles around him stay.
        let seated = Request::SetAuthoritativeTransform { position: [-1.0, -2.0, -3.5], vec_28: [-8075.6, 16.5, 11131.6], parent_ids: [9, 0] };
        let mut later = Vec::new();
        for _ in 0..200 {
            later.extend(to(&tick(&mut s, &cfg, 2, 43, &[request(2, vec![seated.clone()])]), 2));
        }
        assert!(!later.iter().any(|e| matches!(e, Event::RemoveTile { .. }) && around(e, -8, 11)), "{later:?}");
        assert!(!later.iter().any(|e| matches!(e, Event::AddTile { .. })), "{later:?}");
        assert_eq!(s.peer(2).unwrap().view, Some([-8075.6, 16.5, 11131.6]));
        // He respawns: at the spawn point for the streamer on the next
        // tick, his client's reports dropped meanwhile.
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::RespawnPlayer])]);
        let spawn = s.world().unwrap().spawn_position();
        let mut after = Vec::new();
        for _ in 0..30 {
            after.extend(to(&tick(&mut s, &cfg, 2, 43, &[request(2, vec![seated.clone()])]), 2));
        }
        assert_eq!(s.peer(2).unwrap().view, Some(spawn));
        assert_eq!(after.iter().filter(|e| matches!(e, Event::AddTile { .. }) && around(e, 0, 0)).count(), 25, "{after:?}");
    }

    /// `server.setPlayerPos` (`sub_1404A93D0`): event 85 to every player
    /// in the game, the one moved too; his peer is left as it is, his
    /// client's next report says where he is.
    #[test]
    fn set_player_pos_tells_everybody_and_leaves_the_peer() {
        let (mut s, cfg) = two_in_the_world();
        let at = [-8120.0f64, 15.0, 11127.0];
        let here = [1.0, 2.0, 3.0];
        let report = Request::SetAuthoritativeTransform { position: here, vec_28: here, parent_ids: [0, 0] };
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![report])]);
        let now = (s.network_tick() as u64 + 1) * 16;
        s.begin_tick(now, 16);
        assert!(sw_script::addon::Host::set_player_pos(&mut addon::Game { s: &mut s }, 2, at));
        let out = s.end_tick();
        let body: Vec<u8> = [&2u16.to_le_bytes()[..], &at.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>(), &[0]].concat();
        assert_eq!((of_type(&out, 1, 85), of_type(&out, 2, 85)), (vec![body.clone()], vec![body]));
        let bob = s.peer(2).unwrap();
        assert_eq!((bob.world_at, bob.hold_off_ticks), (Some(here), 0));
        assert_eq!(bob.character().unwrap().position(), at);
        // A peer that is not in the game: told anyway, not found.
        s.begin_tick(now + 16, 16);
        assert!(!sw_script::addon::Host::set_player_pos(&mut addon::Game { s: &mut s }, 9, at));
        let out = s.end_tick();
        assert_eq!(of_type(&out, 1, 85).len(), 1);
        let _ = cfg;
    }

    /// An addon spills oil and clears it: the addons are told, the players
    /// in the game nothing; who joins is given the grids and the counters,
    /// and a save keeps them.
    #[test]
    fn who_joins_is_given_the_oil_on_the_sea() {
        let cfg = ServerConfig::default();
        let mut s = in_world();
        {
            let world = s.world.as_mut().unwrap();
            world.replace_or_add_recorded(Event::LoadOilSpillStates { data: vec![0; 524_288] }.to_item().unwrap());
            let mut blobs: [Vec<u8>; 6] = Default::default();
            blobs[5] = [451u32, 0, 1, 0, 1, 2].iter().flat_map(|v| v.to_le_bytes()).collect();
            world.replace_or_add_recorded(Event::LoadEnvState { blobs }.to_item().unwrap());
        }
        s.nature_from_world();
        // Half a megabyte only when there is some, or was in the world.
        assert!(s.nature_now().iter().all(|e| e.type_id != 66));
        let script = "log = {}\n\
            function onOilSpill(x, z, delta, total, vehicle) log[#log + 1] = table.concat({x, z, delta, total, vehicle, math.type(vehicle)}, ' ') end\n\
            function onClearOilSpill() cleared = 1 end\n\
            function onCustomCommand(m, peer, admin, auth, cmd)\n\
              if cmd == '?spill' then server.setOilSpill(matrix.translation(-1500, 0, 700), 150) end\n\
              if cmd == '?clear' then server.clearOilSpill() end\n\
              now = server.getOilSpill(matrix.translation(-1999, 5, 1)) + server.getOilSpill(matrix.translation(0, 0, 0))\n\
            end";
        s.set_addons(&cfg, vec![("Oil".into(), "missions/oil".into(), script.as_bytes().to_vec())]);
        join(&mut s, &cfg, 1, 42);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded, request(1, vec![])]);
        let say = |text: &str| request(1, vec![Request::SendChatMessage { text: text.as_bytes().to_vec() }]);
        let mut out = tick(&mut s, &cfg, 1, 42, &[say("?spill")]);
        out.extend(tick(&mut s, &cfg, 1, 42, &[]));
        assert_eq!(s.addons().unwrap().list()[0].global_number("now"), Some(150.0));
        let Some(sw_script::mlua::Value::Table(log)) = s.addons().unwrap().list()[0].global("log") else { panic!("no log") };
        assert_eq!(log.sequence_values::<String>().map(Result::unwrap).collect::<Vec<_>>(), ["-2.0 0.0 150.0 150.0 -1 integer"]);
        assert!(of_type(&out, 1, 65).is_empty() && of_type(&out, 1, 66).is_empty());

        // A second player.
        join(&mut s, &cfg, 2, 43);
        let out = tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded, request(2, vec![])]);
        let given = |kind: u32| Event::decode_body(kind, &mut sw_proto::Reader::new(&of_type(&out, 2, kind)[0])).unwrap();
        let (Event::LoadOilSpillStates { data }, Event::LoadEnvState { blobs }) = (given(66), given(65)) else { panic!() };
        let client = sw_core::oil_spill::OilSpill::read(&blobs[5], &data);
        assert_eq!((client.at([-1500.0, 0.0, 700.0]), client.write_blob()), (150.0, s.oil_spill.write_blob()));
        assert!(u32::from_le_bytes(blobs[5][..4].try_into().unwrap()) > 451);

        // A save keeps it, and a world it is put into has it.
        let kept = s.world_to_keep(None, &[]).unwrap();
        let mut later = in_world();
        kept.restore(later.world.as_mut().unwrap(), None, None);
        later.nature_from_world();
        assert_eq!((later.oil_spill.at([-1500.0, 0.0, 700.0]), later.oil_spill.write_blob()), (150.0, s.oil_spill.write_blob()));

        tick(&mut s, &cfg, 1, 42, &[say("?clear")]);
        tick(&mut s, &cfg, 1, 42, &[]);
        assert_eq!((s.addons().unwrap().list()[0].global_number("now"), s.addons().unwrap().list()[0].global_number("cleared")), (Some(0.0), Some(1.0)));
        assert!(s.oil_spill.is_empty());
    }

    /// A volcano told to erupt from the menu (request 64) and by an addon:
    /// event 115 to everybody, a thousand ticks later the explosion, then
    /// the cloud that singes and sweeps away a hull beside it and the rocks
    /// that go off where they strike; who joins is given it as it is then.
    #[test]
    fn a_volcano_erupts() {
        use sw_core::volcano::{Volcano, ROCK};
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let home = s.peer(1).unwrap().character().unwrap().position();
        let kilometre = |v: f64| (v / 1000.0 + 0.5).floor() as i32;
        let tile = (kilometre(home[0]), kilometre(home[2]));
        let at = [home[0] + 100.0, 5.0, home[2]];
        let mut near = Volcano::default();
        (near.tile, near.position, near.radius) = (tile, at, 10.0);
        (near.heightmap_size, near.eruption_radius, near.capable) = ([1000.0, 50.0, 1000.0], 1000.0, true);
        let mut far = near.clone();
        (far.tile, far.position) = ((90, 90), [90_000.0, 0.0, 90_000.0]);
        {
            let world = s.world.as_mut().unwrap();
            let mut blobs: [Vec<u8>; 6] = Default::default();
            blobs[3] = Volcano::write_blob(&[far.clone(), near.clone()]);
            // Two bytes of count, then each: 91 and the heightmap's name.
            assert_eq!(blobs[3].len(), 2 + 2 * (91 + 2));
            world.replace_or_add_recorded(Event::LoadEnvState { blobs }.to_item().unwrap());
            let name = b"data/tiles/fire.xml".to_vec();
            crate::world::tests::add_recorded(world, Event::InitTile { x: 90, y: 90, name, flag: false }.to_item().unwrap());
            let mut settings = cfg.game_settings(0);
            settings.vehicle_damage = true;
            world.set_settings(&settings).unwrap();
        }
        s.nature_from_world();
        assert_eq!(s.volcanoes, [far, near]);
        let script = "function onVolcano(m) told = (told or 0) + 1 x = m[13] end\n\
            function onCustomCommand(m, peer, admin, auth, cmd)\n\
              far = tostring(server.spawnVolcano(matrix.translation(90000, 0, 90000))) .. tostring(server.spawnVolcano(matrix.translation(160000, 0, 0)))\n\
              local v = server.getVolcanos()['data/tiles/fire.xml']\n\
              is = table.concat({v.x, v.y, v.z, v.tile_x, v.tile_z}, ' ')\n\
            end";
        s.set_addons(&cfg, vec![("Fire".into(), "missions/fire".into(), script.as_bytes().to_vec())]);
        for _ in 0..400 {
            if s.tiles.as_ref().unwrap().is_active(tile.0, tile.1) {
                break;
            }
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::SendChatMessage { text: b"?volcano".to_vec() }])]);
        tick(&mut s, &cfg, 2, 43, &[]);
        let text = |s: &Sessions, name: &str| match s.addons().unwrap().list()[0].global(name) {
            Some(sw_script::mlua::Value::String(v)) => v.to_str().unwrap().to_owned(),
            other => format!("{other:?}"),
        };
        // One whose tile is not loaded does not erupt.
        assert_eq!((text(&s, "far"), text(&s, "is")), ("falsefalse".into(), "90000.0 0.0 90000.0 90 90".into()));
        assert!(!s.volcanoes[0].triggered);

        let place: Vec<u8> = [home[0] + 90.0, 0.0, home[2]].iter().flat_map(|v| v.to_le_bytes()).collect();
        let mut out = tick(&mut s, &cfg, 2, 43, &[menu(64, place)]);
        out.extend(tick(&mut s, &cfg, 2, 43, &[]));
        assert_eq!(of_type(&out, 1, 115), [[tile.0.to_le_bytes(), tile.1.to_le_bytes()].concat()]);
        assert_eq!(s.addons().unwrap().list()[0].global_number("told"), Some(1.0));
        assert!(s.volcanoes[1].triggered && !s.volcanoes[0].triggered);

        // The rumble comes to its end.
        s.volcanoes[1].rumble = 0.9995;
        let out = tick(&mut s, &cfg, 2, 43, &[]);
        let blast = [&at.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>()[..], &50f32.to_le_bytes(), &1f32.to_le_bytes()].concat();
        assert_eq!(of_type(&out, 1, 117), [blast]);
        assert!(s.volcanoes[1].erupting);
        let mut thrown = of_type(&out, 1, 77).len();
        // The explosion does its work a tick later: the hull comes after it.
        thrown += of_type(&tick(&mut s, &cfg, 2, 43, &[]), 1, 77).len();

        // Its cloud half a kilometre out, and a hundred metres off a hull
        // that falls towards the sea: under water nothing burns.
        s.volcanoes[1].progress = [0.5; 2];
        let mut catalog = definitions();
        let block = |at: usize| format!("<c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{}\" y=\"{}\" z=\"{}\"/></o></c>", at % 5, at / 25, at / 5 % 5);
        let text = format!("<vehicle><bodies><body><components>{}</components></body></bodies></vehicle>", (0..75).map(block).collect::<String>());
        let raft = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
        let id = s.spawn_vehicle("raft", raft, Transform { pos: [at[0], 9.0, at[2] + 100.0], ..Transform::default() }).unwrap();
        s.stream_now();
        let was = s.world().unwrap().spawned().iter().find(|v| v.id == id).unwrap().transform.pos;
        let mut out = Vec::new();
        for _ in 0..64 {
            out.extend(tick(&mut s, &cfg, 2, 43, &[]).into_iter().filter(|o| o.peer_id == 1));
        }
        let all: Vec<PoolItem> = out.iter().flat_map(|o| items_to(std::slice::from_ref(o), 1)).collect();
        let log = texts(&mut s);
        let now = s.world().unwrap().spawned().iter().find(|v| v.id == id).unwrap_or_else(|| panic!("gone: {log:?}")).transform.pos;
        let hits: Vec<_> = all.iter().filter(|i| i.type_id == 52).collect();
        assert!((1..=4).contains(&hits.len()), "{} from {was:?} to {now:?}", hits.len());
        assert!(now[2] - was[2] > 1.0, "{was:?} {now:?}");
        // No player: theirs are moved by themselves.
        assert!(all.iter().all(|i| i.type_id != 102));
        assert_eq!(s.physics.as_mut().unwrap().board_mut().smoke.len(), 1);

        // The rocks, some of which may have struck something by now.
        let of = |id: u32| all.iter().filter(|i| i.type_id == id).count();
        thrown += of(77);
        assert!((1..=5).contains(&thrown), "{thrown}");
        assert_eq!(s.loose.iter().filter(|o| o.kind() == ROCK).count() + of(117), thrown);
        let rock = s.loose.iter().find(|o| o.kind() == ROCK).unwrap().clone();
        let size = rock.movable_scale;
        assert!((0.25..=1.0).contains(&size), "{size}");
        // One out of everybody's reach is gone for good.
        s.loose.push(Object { id: 77_000, ..rock.clone() });
        s.let_object_go(77_000);
        assert!(s.loose.iter().chain(s.streamer.away.iter()).all(|o| o.id != 77_000));
        // One goes off when it is old, or strikes something once it flies.
        for (id, time_alive, struck) in [(77_001, 1801, false), (77_002, 31, true), (77_003, 31, false), (77_004, 1, true)] {
            let mut other = Object { id, time_alive, movable_velocity: [0.0; 3], ..rock.clone() };
            other.transform[13] += 100.0 * (id - 77_000) as f64;
            s.loose.push(other);
            let mut out = tick(&mut s, &cfg, 2, 43, &[]);
            if struck {
                let physics = s.physics.as_mut().unwrap();
                let (at, _) = physics.movable_at(id as u32).unwrap();
                physics.push_movable(id as u32, [1e8, 0.0, 0.0], at);
            }
            out.extend((0..2).flat_map(|_| tick(&mut s, &cfg, 2, 43, &[])));
            let out: Vec<Outgoing> = out.into_iter().filter(|o| o.peer_id == 1).collect();
            let all: Vec<PoolItem> = out.iter().flat_map(|o| items_to(std::slice::from_ref(o), 1)).collect();
            let gone = all.iter().any(|i| i.type_id == 79 && i.body == (id as u32).to_le_bytes());
            assert_eq!(gone, time_alive > 1800 || struck && time_alive > 30, "{time_alive} {struck}");
            let burst = [(size * 10.0).to_le_bytes(), 0f32.to_le_bytes()].concat();
            assert!(!gone || all.iter().any(|i| i.type_id == 117 && i.body[24..] == burst));
        }

        // Who joins now.
        join(&mut s, &cfg, 3, 44);
        let out = tick(&mut s, &cfg, 3, 44, &[Message::SetLoaded, request(3, vec![])]);
        let Some(Event::LoadEnvState { blobs }) = Event::decode_body(65, &mut sw_proto::Reader::new(&of_type(&out, 3, 65)[0])) else { panic!() };
        assert_eq!(blobs[3], Volcano::write_blob(&s.volcanoes));
    }

    /// The bodies of the events of one type a peer was sent in a tick.
    pub(crate) fn of_type(out: &[Outgoing], peer: PeerId, type_id: u32) -> Vec<Vec<u8>> {
        items_to(out, peer).into_iter().filter(|i| i.type_id == type_id).map(|i| i.body).collect()
    }

    fn menu(type_id: u32, body: Vec<u8>) -> Message {
        request(2, vec![Request::Other { type_id, body }])
    }

    #[test]
    fn tile_purchase_rules_come_from_definition_attributes() {
        assert_eq!(tile_purchase_info(br#"<definition is_purchasable="true" purchase_cost="12500"/>"#), Some((true, Some(12_500))));
        assert_eq!(tile_purchase_info(br#"<definition is_purchasable="false" purchase_cost="100"/>"#), Some((false, Some(100))));
        assert_eq!(tile_purchase_info(b"not xml"), None);
    }

    #[test]
    fn game_clock_rolls_the_date_only_after_day_tick_exceeds_length() {
        let mut s = Sessions::new();
        s.day_ticks = 2;
        s.time_of_day = 2;
        s.game_date = GameDate { day: 30, month: 0, year: 2032 };
        s.begin_tick(16, 16);
        assert_eq!(s.time_of_day, 1);
        assert_eq!(s.game_date, GameDate { day: 0, month: 1, year: 2032 });
    }

    #[test]
    fn game_date_uses_the_original_leap_year_rollover() {
        let mut date = GameDate { day: 29, month: 1, year: 2032 };
        date.normalize();
        assert_eq!(date, GameDate { day: 0, month: 2, year: 2032 });
        let mut common = GameDate { day: 28, month: 1, year: 2033 };
        common.normalize();
        assert_eq!(common, GameDate { day: 0, month: 2, year: 2033 });
    }

    #[test]
    fn the_time_of_day_is_set_from_the_menu_and_goes_on() {
        let (mut s, cfg) = two_in_the_world();
        s.set_game(None, false, 30);
        // Half of a day of 30 minutes: 54000 of its 108000 ticks.
        let out = tick(&mut s, &cfg, 2, 43, &[menu(49, 0.5f32.to_le_bytes().to_vec())]);
        let noon = 54_000u32.to_le_bytes().to_vec();
        assert_eq!((of_type(&out, 1, 87), of_type(&out, 2, 87)), (vec![noon.clone()], vec![noon]));
        // Ten ticks on, who asks is told it is ten ticks later; nobody else.
        for _ in 0..9 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let out = tick(&mut s, &cfg, 2, 43, &[menu(31, vec![])]);
        assert_eq!(of_type(&out, 2, 87), [54_010u32.to_le_bytes().to_vec()]);
        assert!(of_type(&out, 1, 87).is_empty());
        // Stopped, it stands; set outright, it is what was set.
        let out = tick(&mut s, &cfg, 2, 43, &[menu(50, vec![0])]);
        assert_eq!((of_type(&out, 1, 89), of_type(&out, 2, 89)), (vec![vec![0u8]], vec![vec![0u8]]));
        tick(&mut s, &cfg, 2, 43, &[]);
        let out = tick(&mut s, &cfg, 2, 43, &[menu(31, vec![])]);
        assert_eq!(of_type(&out, 2, 87), [54_011u32.to_le_bytes().to_vec()]);
        let out = tick(&mut s, &cfg, 2, 43, &[menu(30, 7u32.to_le_bytes().to_vec())]);
        assert_eq!(of_type(&out, 1, 87), [7u32.to_le_bytes().to_vec()]);
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    #[test]
    fn time_percent_uses_the_original_unclamped_float_conversion() {
        let (mut s, cfg) = two_in_the_world();
        s.set_game(None, false, 30);
        let out = tick(&mut s, &cfg, 2, 43, &[menu(49, 1.5f32.to_le_bytes().to_vec())]);
        assert_eq!(of_type(&out, 1, 87), [162_000u32.to_le_bytes().to_vec()]);
        assert_eq!(s.time_of_day, 162_000);
    }

    /// The menu's day length (request 75) is the server's too, as the
    /// original's own peer takes event 139 in (`sub_1406A2AD0` case 0x8C):
    /// a tick later, so that a request 49 of the same packet still has the
    /// old day; then the clock runs the time of day down into the new day
    /// a day at a time, and from then on the times it tells fit the day the
    /// clients have. Before, the server stayed at 30 minutes, and each time
    /// it told (49, 31) moved the clients' dates by up to 29 days.
    #[test]
    fn the_menus_day_length_is_the_servers_from_the_next_tick() {
        let (mut s, cfg) = two_in_the_world();
        let world = s.world_mut().expect("a world");
        world.set_settings(&cfg.game_settings(0)).expect("encoded");
        crate::world::tests::add_recorded(world, GameDate::default().to_item());
        s.set_game(None, false, 30);
        assert_eq!((s.day_ticks, s.world().and_then(World::day_length)), (108_000, Some(30)));
        tick(&mut s, &cfg, 2, 43, &[menu(50, vec![0])]);
        let date = s.game_date;
        let out = tick(&mut s, &cfg, 2, 43, &[menu(75, 1u32.to_le_bytes().to_vec()), menu(49, 0.5f32.to_le_bytes().to_vec())]);
        assert_eq!((of_type(&out, 1, 139), of_type(&out, 2, 139)), (vec![vec![1, 0, 0, 0]], vec![vec![1, 0, 0, 0]]));
        assert_eq!(of_type(&out, 1, 87), [54_000u32.to_le_bytes().to_vec()]);
        assert_eq!(s.day_ticks, 108_000);
        // 54000 ticks are 14 days of 3600 and the 3600 of the last one: the
        // time stands, and the loop goes on while the tick is above the day.
        tick(&mut s, &cfg, 2, 43, &[]);
        assert_eq!((s.day_ticks, s.time_of_day), (3600, 3600));
        let mut later = date;
        later.day += 14;
        later.normalize();
        assert_eq!(s.game_date, later);
        // Who joins from now on is told a day of one minute, and the date.
        let world = s.world().expect("a world");
        assert_eq!(world.day_length(), Some(1));
        assert_eq!(world.recorded(88), Some(&later.to_item().body[..]));
        // The times told now are within the clients' day.
        let out = tick(&mut s, &cfg, 2, 43, &[menu(49, 0.5f32.to_le_bytes().to_vec())]);
        assert_eq!(of_type(&out, 1, 87), [1800u32.to_le_bytes().to_vec()]);
        tick(&mut s, &cfg, 2, 43, &[]);
        let out = tick(&mut s, &cfg, 2, 43, &[menu(31, vec![])]);
        assert_eq!(of_type(&out, 2, 87), [1800u32.to_le_bytes().to_vec()]);
        assert_eq!(s.game_date, later, "no more days on");
        // And the save keeps it, with the configuration's.
        assert_eq!(s.world_to_keep(None, &[]).map(|k| k.day_length), Some(Some((30, 1))));
    }

    #[test]
    fn the_menus_switches_reach_everybody_in_the_events_order_unless_locked() {
        let (mut s, cfg) = two_in_the_world();
        let switches: Vec<u8> = (0..33).collect();
        let out = tick(&mut s, &cfg, 2, 43, &[menu(72, switches.clone())]);
        let told: Vec<u8> = (0..19).chain(20..24).chain([19]).chain(24..33).collect();
        assert_eq!((of_type(&out, 1, 135), of_type(&out, 2, 135)), (vec![told.clone()], vec![told]));
        // Weather, wind, daylight and radiation go on as they came.
        let out = tick(&mut s, &cfg, 2, 43, &[menu(42, (1..=12).collect())]);
        assert_eq!(of_type(&out, 1, 90), [(1..=12).chain([0; 4]).collect::<Vec<u8>>()]);
        for (request, event, body) in [(44, 93, vec![1]),(73, 136, vec![0, 0, 128, 63]), (74, 137, vec![1]), (75, 139, vec![12, 0, 0, 0]), (97, 159, vec![])] {
            let out = tick(&mut s, &cfg, 2, 43, &[menu(request, body.clone())]);
            assert_eq!((of_type(&out, 1, event), of_type(&out, 2, event)), (vec![body.clone()], vec![body]), "request {request}");
        }
        // The map cleared for everybody; who joins later is told of the
        // tiles discovered, no more than before.
        let before = s.world().unwrap().recorded(72).map(<[u8]>::to_vec);
        let out = tick(&mut s, &cfg, 2, 43, &[menu(43, vec![])]);
        assert_eq!((of_type(&out, 1, 92), of_type(&out, 2, 92)), (vec![vec![]], vec![vec![]]));
        assert_eq!(s.world().unwrap().recorded(72).map(<[u8]>::to_vec), before);
        // With the menu locked, somebody who is not an admin changes nothing.
        s.menu_locked = true;
        let out = tick(&mut s, &cfg, 2, 43, &[menu(44, vec![0]), menu(30, vec![1, 0, 0, 0]), menu(43, vec![])]);
        assert!(of_type(&out, 1, 93).is_empty() && of_type(&out, 1, 87).is_empty() && of_type(&out, 1, 92).is_empty());
    }

    /// Request 71: an admin kicks an account, or bans it; nobody else does,
    /// the menu locked or not.
    #[test]
    fn an_admin_bans_an_account_from_the_menu() {
        let (mut s, cfg) = two_in_the_world();
        let ban = |peer: PeerId, account: u64, on: u8| request(peer, vec![Request::Other { type_id: 71, body: [&account.to_le_bytes()[..], &[on]].concat() }]);
        for p in &mut s.peers {
            p.is_admin = p.peer_id == 1;
        }
        tick(&mut s, &cfg, 2, 43, &[ban(2, 42, 1)]);
        assert!(s.take_kicks().is_empty() && s.take_access_changes().is_empty());
        // Without the flag he is only disconnected.
        tick(&mut s, &cfg, 1, 42, &[ban(1, 43, 0)]);
        assert_eq!((s.take_kicks(), s.take_access_changes()), (vec![2], vec![]));
        tick(&mut s, &cfg, 1, 42, &[ban(1, 43, 1)]);
        assert_eq!((s.take_kicks(), s.take_access_changes()), (vec![2], vec![AccessChange::Ban(43)]));
        // One who is not here can be banned too.
        tick(&mut s, &cfg, 1, 42, &[ban(1, 77, 1)]);
        assert_eq!((s.take_kicks(), s.take_access_changes()), (vec![], vec![AccessChange::Ban(77)]));
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// The contaminated places are the world's (`env_data/fallout_data`):
    /// taken from event 65's first blob, told in it to who joins, kept by
    /// the save, and gone with the menu's clean_radiation (request 97) as
    /// with an addon's.
    #[test]
    fn the_contaminated_places_are_told_kept_and_cleaned() {
        let place = |amount: f32| sw_core::hazards::Contamination { at: [10.0, 0.0, -20.0], radius: 200.0, amount };
        let first = |spots: &[sw_core::hazards::Contamination]| sw_core::hazards::write_blob(&[0; 6], spots).unwrap();
        let env = |blob: Vec<u8>| Event::LoadEnvState { blobs: [blob, vec![], vec![], vec![], vec![], vec![]] }.to_item().unwrap();
        let read = |body: &[u8]| {
            let Some(Event::LoadEnvState { blobs }) = Event::decode_body(65, &mut sw_proto::Reader::new(body)) else { panic!() };
            sw_core::hazards::read_blob(&blobs[0]).unwrap()
        };
        let mut world = crate::world::tests::sample();
        world.replace_or_add_recorded(env(first(&[place(2.0)])));
        let cfg = ServerConfig::default();
        let mut s = Sessions::new();
        s.set_world(world);
        assert_eq!(s.contamination, [place(2.0)]);
        s.contamination[0].amount = 3.0;
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let kept = |s: &mut Sessions| read(&s.world_to_keep(None, &[]).unwrap().events.iter().find(|e| e.type_id == 65).unwrap().body);
        assert_eq!(kept(&mut s), [place(3.0)]);
        let world_for = |s: &mut Sessions, id: PeerId, name: &str| {
            let mut out = tick(s, &cfg, id, 41 + u64::from(id), &[named(name)]);
            out.extend(tick(s, &cfg, id, 41 + u64::from(id), &[Message::SetLoaded]));
            let updates = out.iter().filter(|o| o.peer_id == id).flat_map(|o| &o.messages).filter_map(|m| if let Message::Update(u) = m { Some(&u.events) } else { None });
            let items = updates.flat_map(|events| if let Pool::Items(items) = events { items.clone() } else { Vec::new() });
            items.filter(|i| i.type_id == 65).map(|i| i.body).collect::<Vec<_>>()
        };
        assert_eq!(world_for(&mut s, 2, "bob").iter().map(|b| read(b)).collect::<Vec<_>>(), [[place(3.0)]]);
        tick(&mut s, &cfg, 2, 43, &[menu(97, vec![])]);
        assert!(s.contamination.is_empty() && kept(&mut s).is_empty());
        assert_eq!(world_for(&mut s, 3, "carol").iter().map(|b| read(b)).collect::<Vec<_>>(), [Vec::new()]);
    }

    /// A menu on a live server (2026-11-22 00:36, request 72):
    /// vehicle damage on, ceasefire still on. The server's own settings -
    /// what its weapon ticks, collisions and blasts read, and what who joins
    /// later is told - follow the switches (`sub_1406A2AD0` case 136 on the
    /// original's hidden peer); then ceasefire off. A refused request
    /// changes nothing.
    #[test]
    fn the_menus_switches_become_the_servers_own_settings() {
        let (mut s, cfg) = two_in_the_world();
        s.world_mut().unwrap().set_settings(&cfg.game_settings(0)).expect("encoded");
        let before = s.world().unwrap().settings().unwrap();
        assert!(before.ceasefire && !before.vehicle_damage);
        let live: Vec<u8> = "010000001111111111111111011111111".bytes().map(|b| b - b'0').collect();
        let out = tick(&mut s, &cfg, 2, 43, &[menu(72, live.clone())]);
        let now = s.world().unwrap().settings().unwrap();
        assert!(now.vehicle_damage && now.ceasefire && now.infinite_ammo && !now.npc_damage && !now.player_damage);
        assert_eq!(vec![now.creative_menu_settings().to_wire().map(u8::from).to_vec()], of_type(&out, 1, 135));
        assert_eq!((now.starting_currency, &now.base_island), (before.starting_currency, &before.base_island));
        let mut off = live.clone();
        off[12] = 0;
        tick(&mut s, &cfg, 2, 43, &[menu(72, off)]);
        assert!(!s.world().unwrap().settings().unwrap().ceasefire);
        // Locked, from somebody who is not an admin: pushed back, kept.
        s.menu_locked = true;
        tick(&mut s, &cfg, 2, 43, &[menu(72, vec![1; 33])]);
        let kept = s.world().unwrap().settings().unwrap();
        assert!(!kept.ceasefire && !kept.player_damage);
    }

    #[test]
    fn island_purchase_charges_the_tile_price_and_refuses_unaffordable_or_unknown_prices() {
        let (mut s, cfg) = two_in_the_world();
        s.set_game(None, false, 30);
        let paid = (3, 4);
        let too_expensive = (5, 6);
        let unknown_price = (7, 8);
        s.purchasable.extend([paid, too_expensive, unknown_price]);
        s.tile_purchase_costs.insert(paid, 750);
        s.tile_purchase_costs.insert(too_expensive, 101);
        s.money = 1_000;
        s.research = 17;
        s.currency_initialized = true;
        let cell = |(x, y): (i32, i32)| [x.to_le_bytes(), y.to_le_bytes()].concat();

        let out = tick(&mut s, &cfg, 2, 43, &[menu(25, [cell(paid), vec![0]].concat())]);
        assert_eq!((s.money, s.research), (250, 17));
        assert!(s.owned.contains(&paid));
        assert_eq!(of_type(&out, 1, 74), [cell(paid)]);
        assert_eq!(of_type(&out, 1, 98), [[250u32.to_le_bytes(), 17u32.to_le_bytes()].concat()]);

        s.money = 100;
        let out = tick(&mut s, &cfg, 2, 43, &[menu(25, [cell(too_expensive), vec![0]].concat())]);
        assert!(!s.owned.contains(&too_expensive));
        assert!(of_type(&out, 1, 74).is_empty() && of_type(&out, 1, 98).is_empty());

        let out = tick(&mut s, &cfg, 2, 43, &[menu(25, [cell(unknown_price), vec![0]].concat())]);
        assert!(!s.owned.contains(&unknown_price));
        assert!(of_type(&out, 1, 74).is_empty() && of_type(&out, 1, 98).is_empty());

        // A debt buys nothing: the balance is an i32 (`jge` at 0x14059A059).
        s.money = -5i32 as u32;
        tick(&mut s, &cfg, 2, 43, &[menu(25, [cell(too_expensive), vec![0]].concat())]);
        assert!(!s.owned.contains(&too_expensive) && s.money == -5i32 as u32);
    }

    #[test]
    fn infinite_money_bypasses_island_price_and_broadcasts_the_unchanged_balance() {
        let (mut s, cfg) = two_in_the_world();
        s.set_game(None, false, 30);
        let settings = ServerConfig { infinite_money: true, ..ServerConfig::default() }.game_settings(1);
        s.world.as_mut().unwrap().set_settings(&settings).unwrap();
        let cell = (3, 4);
        s.purchasable.insert(cell);
        s.tile_purchase_costs.insert(cell, 750);
        s.money = 10;
        s.research = 17;
        s.currency_initialized = true;
        let body = [[cell.0.to_le_bytes(), cell.1.to_le_bytes()].concat(), vec![0]].concat();

        let out = tick(&mut s, &cfg, 2, 43, &[menu(25, body)]);
        assert!(s.owned.contains(&cell));
        assert_eq!((s.money, s.research), (10, 17));
        assert_eq!(of_type(&out, 1, 74), [[cell.0.to_le_bytes(), cell.1.to_le_bytes()].concat()]);
        assert_eq!(of_type(&out, 1, 98), [[10u32.to_le_bytes(), 17u32.to_le_bytes()].concat()]);
    }

    #[test]
    fn islands_are_bought_for_everybody_and_stay_bought() {
        let (mut s, cfg) = two_in_the_world();
        s.set_game(None, false, 30);
        s.world.as_mut().unwrap().set_settings(&cfg.game_settings(0)).unwrap();
        s.purchasable.extend([(0, 8), (3, 4)]);
        s.tile_purchase_costs.insert((3, 4), 75_000);
        s.money = 20_000;
        s.research = 5;
        s.currency_initialized = true;
        s.menu_locked = true;
        let cell = |x: i32, y: i32| [x.to_le_bytes(), y.to_le_bytes()].concat();
        // The client-supplied flag is trusted, and purchase_island has no menu-lock gate.
        let out = tick(&mut s, &cfg, 2, 43, &[menu(25, [cell(3, 4), vec![1]].concat()), menu(25, [cell(9, 9), vec![1]].concat())]);
        assert_eq!((of_type(&out, 1, 74), of_type(&out, 2, 74)), (vec![cell(3, 4)], vec![cell(3, 4)]));
        let balance = [20_000u32.to_le_bytes(), 5u32.to_le_bytes()].concat();
        assert_eq!((of_type(&out, 1, 98), of_type(&out, 2, 98)), (vec![balance.clone()], vec![balance]));
        assert_eq!((s.money, s.research), (20_000, 5));

        // Request 26 has no admin gate in the original, even with the menu locked.
        s.menu_locked = true;
        let out = tick(&mut s, &cfg, 2, 43, &[menu(26, vec![])]);
        assert_eq!(of_type(&out, 1, 74), [cell(0, 8)]);
        assert_eq!(of_type(&out, 1, 98), [[20_000u32.to_le_bytes(), 5u32.to_le_bytes()].concat()]);
        assert!(s.world.as_ref().unwrap().settings().unwrap().unlock_all_islands);
        // A client that comes to such a tile is told it is the players'.
        let there = [-2.5, 5.5, 7993.0];
        let moved = Request::SetAuthoritativeTransform { position: there, vec_28: there, parent_ids: [0, 0] };
        let mut added = Vec::new();
        for _ in 0..30 {
            let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![moved.clone()])]);
            added.extend(of_type(&out, 2, 69));
        }
        assert_eq!(added.iter().filter(|body| body[8] == 1).collect::<Vec<_>>(), [&[cell(0, 8), vec![1]].concat()]);
        let log = texts(&mut s);
        assert!(log.contains(&"INFO peer 2 \"bob\" bought the island at (3, 4)".to_owned()), "{log:?}");
    }

    #[test]
    fn a_pressed_button_switches_what_it_is_linked_to() {
        use sw_core::definition::{ComponentDefinition, LogicNode, Voxel};
        use sw_core::logic::Kind;
        let (mut s, cfg) = two_in_the_world();
        let mut catalog = Catalog::empty();
        let voxels = vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }];
        let node = |is_output| LogicNode { is_output, kind: 0, position: [0, 0, 0] };
        catalog.insert("button_push", ComponentDefinition { class: 8, mass: 1.0, voxels: voxels.clone(), nodes: vec![node(true)], ..Default::default() });
        catalog.insert("indicator", ComponentDefinition { class: 21, mass: 1.0, voxels, nodes: vec![node(false)], ..Default::default() });
        let text = "<vehicle><bodies><body><components>\
            <c d=\"button_push\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\" y=\"1\"/></o></c>\
            <c d=\"indicator\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"5\" y=\"1\"/></o></c>\
            </components></body></bodies><logic_node_links><logic_node_link>\
            <voxel_pos_0 x=\"2\" y=\"1\"/><voxel_pos_1 x=\"5\" y=\"1\"/></logic_node_link></logic_node_links></vehicle>";
        let definition = Definition::parse(text, Some(&mut catalog)).unwrap();
        let id = s.spawn_vehicle("panel", definition, Transform::default()).unwrap();
        s.stream_now();
        // A button without a battery works only with infinite batteries.
        batteries_without_end(&mut s);
        let lamp = |s: &Sessions| match s.world().unwrap().spawned()[0].logic.as_ref().unwrap().parts()[1].kind {
            Kind::Indicator { value_bool, .. } => value_bool,
            other => panic!("{other:?}"),
        };
        // The request: vehicle, body, voxel, pressed, point, let go of all,
        // and the button's name.
        let use_button = |voxel: [i32; 3], pressed: bool| {
            let mut body = [id, 0].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
            body.extend(voxel.iter().flat_map(|v| v.to_le_bytes()));
            body.push(pressed as u8);
            body.extend([0u8; 13]);
            body.extend([0u8, 0]);
            request(2, vec![Request::Other { type_id: 10, body }])
        };
        // Everybody is told of the press as before; the lamp is on two
        // ticks after the button's, and off again after it is let go.
        let out = tick(&mut s, &cfg, 2, 43, &[use_button([2, 1, 0], true)]);
        assert_eq!(of_type(&out, 1, 26).len(), 1);
        assert!(!lamp(&s));
        tick(&mut s, &cfg, 2, 43, &[]);
        tick(&mut s, &cfg, 2, 43, &[]);
        assert!(lamp(&s));
        tick(&mut s, &cfg, 2, 43, &[use_button([2, 1, 0], false), use_button([9, 9, 9], true)]);
        tick(&mut s, &cfg, 2, 43, &[]);
        tick(&mut s, &cfg, 2, 43, &[]);
        assert!(!lamp(&s));
        let log = texts(&mut s);
        assert!(log.contains(&"INFO vehicle 1: 2 part(s) in its logic, 1 link(s) between them, 0 link(s) to other things".to_owned()), "{log:?}");
        assert!(log.contains(&"INFO peer 2 \"bob\" pressed (2, 1, 0) of vehicle 1".to_owned()), "{log:?}");
        assert!(log.contains(&"INFO peer 2 \"bob\" pressed (9, 9, 9) of vehicle 1: nothing there can be pressed".to_owned()), "{log:?}");
    }

    #[test]
    fn a_lamp_switched_on_the_server_reaches_who_asked_by_the_schedulers_runs() {
        use sw_core::definition::{ComponentDefinition, LogicNode, Voxel};
        let (mut s, cfg) = two_in_the_world();
        let mut catalog = Catalog::empty();
        let voxels = vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }];
        let node = |is_output| LogicNode { is_output, kind: 0, position: [0, 0, 0] };
        catalog.insert("button_push", ComponentDefinition { class: 8, mass: 1.0, voxels: voxels.clone(), nodes: vec![node(true)], ..Default::default() });
        catalog.insert("indicator", ComponentDefinition { class: 21, mass: 1.0, voxels, nodes: vec![node(false)], ..Default::default() });
        let text = "<vehicle><bodies><body><components>\
            <c d=\"button_push\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\" y=\"1\"/></o></c>\
            <c d=\"indicator\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"5\" y=\"1\"/></o></c>\
            </components></body></bodies><logic_node_links><logic_node_link>\
            <voxel_pos_0 x=\"2\" y=\"1\"/><voxel_pos_1 x=\"5\" y=\"1\"/></logic_node_link></logic_node_links></vehicle>";
        let definition = Definition::parse(text, Some(&mut catalog)).unwrap();
        let id = s.spawn_vehicle("panel", definition, Transform::default()).unwrap();
        s.stream_now();
        // A button without a battery works only with infinite batteries.
        batteries_without_end(&mut s);
        let use_button = |pressed: bool| {
            let mut body = [id, 0].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
            body.extend([2i32, 1, 0].iter().flat_map(|v| v.to_le_bytes()));
            body.push(pressed as u8);
            body.extend([0u8; 15]);
            request(2, vec![Request::Other { type_id: 10, body }])
        };
        let stand = |peer: PeerId, at: [f64; 3]| request(peer, vec![Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] }]);
        // What each client keeps of the state: what it was given with
        // the vehicle's data, then each change it was told.
        let server = |s: &Sessions| s.world().unwrap().spawned()[0].state.as_ref().unwrap().block().to_vec();
        // Each is given the vehicle's data first, as a client asks for it.
        let given = |out: &[Outgoing], peer: PeerId| -> Vec<u8> {
            let to = out.iter().find(|o| o.peer_id == peer).unwrap();
            let Some(Message::SetVehicleData(data)) = to.bulk.iter().find(|m| matches!(m, Message::SetVehicleData(_))) else { panic!("{:?}", to) };
            data.state.clone()
        };
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::GetVehicleData { vehicle_id: id }])]);
        let mut alices = given(&out, 1);
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::GetVehicleData { vehicle_id: id }])]);
        let mut bobs = given(&out, 2);
        let initial = bobs.clone();
        let take = |out: &[Outgoing], peer: PeerId, copy: &mut Vec<u8>| -> usize {
            if !out.iter().any(|o| o.peer_id == peer) {
                return 0;
            }
            let bodies = [of_type(out, peer, 45), of_type(out, peer, 46)].concat();
            for body in &bodies {
                *copy = sw_proto::delta::apply(copy, &body[8..]).unwrap();
            }
            of_type(out, peer, 46).len()
        };
        // Both stand beside it; only Bob asks for its state.
        tick(&mut s, &cfg, 1, 42, &[stand(1, [3.0, 0.0, 3.0])]);
        tick(&mut s, &cfg, 2, 43, &[stand(2, [3.0, 0.0, 3.0])]);
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::GetVehicleState { vehicle_id: id }])]);
        take(&out, 2, &mut bobs);
        assert_eq!(bobs, server(&s));
        // Nothing changes: Bob is told so at every run of the scheduler
        // (`00 len`, one every 6 ticks or more), Alice nothing.
        let mut runs = 0;
        for _ in 0..30 {
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            assert_eq!(take(&out, 1, &mut alices), 0);
            runs += take(&out, 2, &mut bobs);
            assert_eq!(bobs, server(&s));
        }
        assert!((1..=5).contains(&runs), "{runs} run(s)");
        // Pressed: the lamp is on two ticks later, and Bob has it by the
        // next run of the scheduler after that (one at most every 6
        // ticks); Alice, who did not ask for the state, is told nothing.
        let mut told = 0;
        for step in 0..9 {
            let msgs = if step == 0 { vec![use_button(true)] } else { Vec::new() };
            let out = tick(&mut s, &cfg, 2, 43, &msgs);
            assert_eq!(take(&out, 1, &mut alices), 0);
            told += take(&out, 2, &mut bobs);
        }
        let lit = server(&s);
        assert!(lit != initial && told >= 1, "{told} change(s)");
        assert_eq!(bobs, lit);
        // Only what the server wrote was replaced: everything else of
        // Bob's copy is as he was given it.
        let differ = bobs.iter().zip(&initial).filter(|(a, b)| a != b).count();
        assert!(differ > 0 && differ < 40, "{differ} bytes");
        for _ in 0..30 {
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            take(&out, 2, &mut bobs);
            assert_eq!(bobs, lit);
        }
        // Alice asks late: she is given it with the lamp on, and keeps it
        // while it stays so.
        let out = tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::GetVehicleState { vehicle_id: id }])]);
        take(&out, 1, &mut alices);
        assert_eq!(alices, lit);
        for _ in 0..30 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            take(&out, 1, &mut alices);
            take(&out, 2, &mut bobs);
            assert_eq!((&alices, &bobs), (&lit, &lit));
        }
        // Bob goes 2 km away and the lamp goes off: Alice is told, Bob is
        // not until he comes back, and then he is told it in one.
        tick(&mut s, &cfg, 2, 43, &[stand(2, [2000.0, 0.0, 0.0])]);
        let (mut alice, mut bob) = (0, 0);
        for step in 0..20 {
            let msgs = if step == 0 { vec![use_button(false)] } else { Vec::new() };
            let out = tick(&mut s, &cfg, 2, 43, &msgs);
            alice += take(&out, 1, &mut alices);
            bob += take(&out, 2, &mut bobs);
        }
        let dark = server(&s);
        assert!(alice >= 1 && bob == 0 && alices == dark && bobs == lit);
        tick(&mut s, &cfg, 2, 43, &[stand(2, [3.0, 0.0, 3.0])]);
        for _ in 0..8 {
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            bob += take(&out, 2, &mut bobs);
        }
        assert!(bob >= 1 && bobs == dark, "{bob}");
    }

    #[test]
    fn a_fast_traveller_is_moved_and_everybody_told() {
        let (mut s, cfg) = two_in_the_world();
        let place: Vec<u8> = [1500.0f64, 12.0, -3200.0].iter().flat_map(|v| v.to_le_bytes()).chain([1]).collect();
        let out = tick(&mut s, &cfg, 2, 43, &[menu(34, place.clone())]);
        assert_eq!(of_type(&out, 2, 94), [place.clone()]);
        assert_eq!(of_type(&out, 1, 85), [[&2u16.to_le_bytes()[..], &place].concat()]);
        assert!(of_type(&out, 1, 94).is_empty() && of_type(&out, 2, 85).is_empty());
        assert_eq!(s.peer(2).unwrap().character().unwrap().position(), [1500.0, 12.0, -3200.0]);
    }

    /// `teleport_vehicle` on a server without the game's tiles, of a
    /// vehicle that keeps no workbench area: the sender is put where he
    /// stood when spawning it.
    #[test]
    fn a_vehicle_sent_home_stands_where_it_was_spawned_with_its_sender_beside_it() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let spawn = Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
            blob_90: sw_proto::pack::pack(&raft()),
            str_c0: b"Raft".to_vec(),
            transform: Transform { pos: [40.0, 3.0, -7.0], ..Transform::default() },
            ..Default::default()
        });
        tick(&mut s, &cfg, 2, 43, &[spawn]);
        s.stream_now();
        let stood = s.peer(2).unwrap().character().unwrap().position();
        // Pressed on the map: Bob alone is asked whether to take it back.
        let out = tick(&mut s, &cfg, 2, 43, &[menu(89, 1u32.to_le_bytes().to_vec())]);
        assert_eq!(of_type(&out, 2, 147), [0u32.to_le_bytes().to_vec()]);
        assert!(of_type(&out, 1, 147).is_empty());
        // The vehicle has gone off, and Bob with it.
        s.world.as_mut().unwrap().spawned_mut()[0].transform.pos = [900.0, 0.0, 2500.0];
        let far: Vec<u8> = [905.0f64, 2.0, 2500.0].iter().flat_map(|v| v.to_le_bytes()).chain([1]).collect();
        tick(&mut s, &cfg, 2, 43, &[menu(34, far)]);
        // Sent back: its record stands where the workbench put it, its
        // container is unloaded at once (`S+0`: event 44 to everybody), and
        // Bob is beside the workbench again; the next pass loads it there.
        // (The request comes before the world's tick that unloads it, as in
        // the original, so event 44 is in the same update.)
        let out = tick(&mut s, &cfg, 2, 43, &[menu(29, [&1u32.to_le_bytes()[..], &[0]].concat())]);
        assert_eq!(s.world().unwrap().record(1).unwrap().transform.pos, [40.0, 3.0, -7.0]);
        assert!(s.world().unwrap().spawned().is_empty());
        assert_eq!((of_type(&out, 1, 44).len(), of_type(&out, 2, 44).len()), (1, 1));
        let place: Vec<u8> = stood.iter().flat_map(|v| v.to_le_bytes()).chain([0]).collect();
        assert_eq!(of_type(&out, 2, 94), [place.clone()]);
        assert_eq!(of_type(&out, 1, 85), [[&2u16.to_le_bytes()[..], &place].concat()]);
        assert_eq!(s.peer(2).unwrap().character().unwrap().position(), stood);
        s.stream_now();
        assert_eq!(s.world().unwrap().spawned()[0].transform.pos, [40.0, 3.0, -7.0]);
        // With the flag it is taken out of the world instead.
        let out = tick(&mut s, &cfg, 2, 43, &[menu(29, [&1u32.to_le_bytes()[..], &[1]].concat())]);
        assert!(s.world().unwrap().spawned().is_empty());
        assert!(of_type(&out, 2, 94).is_empty());
        let log = texts(&mut s);
        assert!(log.contains(&"INFO peer 2 \"bob\" sent vehicle 1 back to its workbench at (40.0, 3.0, -7.0)".to_owned()), "{log:?}");
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// What stands in a workbench (`sub_1405FD800`, `sub_1400D8470`): a
    /// vehicle whose box meets the area's, not one that drove off; the
    /// area may be turned.
    #[test]
    fn a_vehicle_stands_in_a_workbench_by_where_it_is() {
        let at = |x: f64, y: f64, z: f64| [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, x, y, z, 1.0];
        let area = at(100.0, 0.0, 50.0);
        let size = [20.0, 10.0, 30.0];
        let boxed = |c: [f64; 3], h: f64| ([c[0] - h, c[1] - h, c[2] - h], [c[0] + h, c[1] + h, c[2] + h]);
        assert!(in_area(&area, size, boxed([100.0, 2.0, 50.0], 2.0)));
        assert!(in_area(&area, size, boxed([111.0, 2.0, 50.0], 2.0)), "it reaches into the area");
        assert!(!in_area(&area, size, boxed([113.0, 2.0, 50.0], 2.0)));
        assert!(!in_area(&area, size, boxed([400.0, 2.0, 50.0], 2.0)), "driven off");
        // Turned a quarter about y: 30 across x now.
        let turned = [0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 100.0, 0.0, 50.0, 1.0];
        assert!(in_area(&turned, size, boxed([115.0, 2.0, 50.0], 1.0)));
        assert!(!in_area(&turned, size, boxed([100.0, 2.0, 63.0], 1.0)));
    }

    /// The same with physics: the step writes where the bodies are into
    /// the vehicle every tick, and that must not win over the workbench's
    /// place between the request and the manager tick that lets the vehicle
    /// go (the original keeps the two apart, record `V+16` and container).
    #[test]
    fn a_vehicle_sent_home_under_physics_is_loaded_at_its_workbench() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        s.set_physics(None);
        let spawn = Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
            blob_90: sw_proto::pack::pack(&raft()),
            str_c0: b"Raft".to_vec(),
            transform: Transform { pos: [40.0, 3.0, -7.0], ..Transform::default() },
            ..Default::default()
        });
        tick(&mut s, &cfg, 2, 43, &[spawn]);
        s.stream_now();
        for _ in 0..60 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let moved = s.world().unwrap().spawned()[0].transform.pos;
        tick(&mut s, &cfg, 2, 43, &[menu(29, [&1u32.to_le_bytes()[..], &[0]].concat())]);
        for _ in 0..3 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        s.stream_now();
        let back = s.world().unwrap().record(1).unwrap().transform.pos;
        // Made again from its document when it was let go: no state of
        // its sailing is kept (`V+212`, its state file deleted).
        assert!(!s.world().unwrap().record(1).unwrap().streamed.fresh);
        eprintln!("sent home: the raft had moved to {moved:?}, is loaded again at {back:?}");
        assert!(moved[1] < 2.0, "the raft did not move: the test shows nothing");
        // Loaded there again (and let fall for the ticks since).
        assert!((0..3).all(|k| (back[k] - [40.0, 3.0, -7.0][k]).abs() < 0.1), "{back:?}");
    }

    #[test]
    fn a_vehicle_goes_back_into_its_workbench_as_it_came() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let sent = sw_proto::pack::pack(&raft());
        let open = |zone: u32| request(2, vec![Request::Other { type_id: 21, body: zone.to_le_bytes().to_vec() }]);
        let edit = |id: u32| request(2, vec![Request::Other { type_id: 28, body: id.to_le_bytes().to_vec() }]);
        let spawn = || {
            Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
                blob_90: sw_proto::pack::pack(&raft()),
                str_c0: b"Raft".to_vec(),
                ..Default::default()
            })
        };
        let answer = |out: &[Outgoing]| {
            let to_bob = out.iter().find(|o| o.peer_id == 2).unwrap();
            let Some(Message::UseWorkbench(answer)) = to_bob.messages.iter().find(|m| matches!(m, Message::UseWorkbench(_))) else {
                panic!("got {:?}", to_bob.messages)
            };
            (answer.zone_id, answer.vehicle.clone())
        };
        let events = |out: &[Outgoing], peer: PeerId| {
            let o = out.iter().find(|o| o.peer_id == peer).unwrap();
            let Some(Message::Update(u)) = o.messages.iter().find(|m| matches!(m, Message::Update(_))) else { panic!() };
            event_list(u)
        };
        // Bob opens the workbench, builds, spawns. Asked to be edited with
        // no workbench of its name on a loaded tile, the vehicle stays
        // (`sub_1406018E0` finds no area).
        tick(&mut s, &cfg, 2, 43, &[open(28)]);
        tick(&mut s, &cfg, 2, 43, &[spawn()]);
        s.stream_now();
        (0..10).for_each(|_| drop(tick(&mut s, &cfg, 2, 43, &[])));
        let out = tick(&mut s, &cfg, 2, 43, &[edit(1)]);
        assert!(out.iter().flat_map(|o| &o.messages).all(|m| !matches!(m, Message::UseWorkbench(_))));
        assert_eq!(s.world().unwrap().spawned().len(), 1);
        // Opening the workbench it stands in takes it back as Bob's client
        // sent it, out of the world for everybody; a workbench with
        // nothing in it opens empty.
        let out = tick(&mut s, &cfg, 2, 43, &[open(29)]);
        assert_eq!(answer(&out), (29, sw_proto::pack::pack(&[])));
        let out = tick(&mut s, &cfg, 2, 43, &[open(28)]);
        assert_eq!(answer(&out), (28, sent));
        // In the order the original's server v1.15.33 sent them.
        let gone = |vehicle_id: u32| [
            Event::SetCurrency { dword_10: 20_150, dword_14: 5 },
            Event::RemoveMapVehicle { vehicle_id },
            Event::RemoveVehicle { vehicle_id },
        ];
        assert_eq!(events(&out, 1), gone(1));
        assert_eq!(events(&out, 2), gone(1));
        assert!(s.world().unwrap().spawned().is_empty());
        let log = texts(&mut s);
        assert!(log.contains(&"INFO peer 2 \"bob\" took vehicle 1 (\"Raft\") back into workbench 28".to_owned()), "{log:?}");
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// A vehicle an addon made not editable (`setVehicleEditable(id,
    /// false)`, an anti-steal addon) stays where it is when anybody
    /// opens the workbench it stands in: the editor opens empty
    /// (`sub_1405FD800` passes over a container without `S+71`). Made
    /// editable again it is taken as before.
    #[test]
    fn a_locked_vehicle_is_not_taken_into_its_workbench() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let sent = sw_proto::pack::pack(&raft());
        let open = |zone: u32| request(2, vec![Request::Other { type_id: 21, body: zone.to_le_bytes().to_vec() }]);
        let spawn = Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle { blob_90: sent.clone(), str_c0: b"Raft".to_vec(), ..Default::default() });
        let answer = |out: &[Outgoing]| {
            let to_bob = out.iter().find(|o| o.peer_id == 2).unwrap();
            to_bob.messages.iter().find_map(|m| if let Message::UseWorkbench(a) = m { Some((a.zone_id, a.vehicle.clone())) } else { None }).unwrap()
        };
        tick(&mut s, &cfg, 2, 43, &[open(28)]);
        tick(&mut s, &cfg, 2, 43, &[spawn]);
        s.stream_now();
        s.world_mut().unwrap().record_mut(1).unwrap().record.editable = false;
        let out = tick(&mut s, &cfg, 2, 43, &[open(28)]);
        assert_eq!(answer(&out), (28, sw_proto::pack::pack(&[])), "the editor opens without it");
        assert_eq!(s.world().unwrap().spawned().len(), 1, "it stays in the world");
        assert!(texts(&mut s).contains(&"INFO peer 2 \"bob\" used workbench 28: vehicle 1 stands in it but is not editable, it stays".to_owned()));
        s.world_mut().unwrap().record_mut(1).unwrap().record.editable = true;
        // So does one that no client's workbench made: there is nothing to
        // give the editor, and it would be lost.
        let packed = std::mem::take(&mut s.world_mut().unwrap().record_mut(1).unwrap().workbench.as_mut().unwrap().packed);
        let out = tick(&mut s, &cfg, 2, 43, &[open(28)]);
        assert_eq!((answer(&out), s.world().unwrap().spawned().len()), ((28, sw_proto::pack::pack(&[])), 1));
        s.world_mut().unwrap().record_mut(1).unwrap().workbench.as_mut().unwrap().packed = packed;
        let out = tick(&mut s, &cfg, 2, 43, &[open(28)]);
        assert_eq!(answer(&out), (28, sent));
        assert!(s.world().unwrap().spawned().is_empty());
    }

    /// The menu's `clear_all_vehicles` takes the players' vehicles out and
    /// leaves an addon component's (case 0x21: only `V+209
    /// player_created`).
    #[test]
    fn clearing_all_vehicles_leaves_the_addons_ones() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let spawn = || Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&raft()), str_c0: b"Raft".to_vec(), ..Default::default() });
        tick(&mut s, &cfg, 2, 43, &[spawn()]);
        tick(&mut s, &cfg, 2, 43, &[spawn()]);
        s.world_mut().unwrap().record_mut(2).unwrap().record.player_created = false;
        tick(&mut s, &cfg, 2, 43, &[menu(33, Vec::new())]);
        let left: Vec<u32> = s.world().unwrap().records().map(|v| v.id).collect();
        assert_eq!(left, [2]);
    }

    /// A tile with a workbench around a place: its area `bench_edit`, 20 by
    /// 10 by 20 m, 5 m east of it, and its interactable 12 m east, 1.5 m
    /// wide; the tile's file in a folder of its own.
    fn workbench_tile(at: [f64; 3], name: &str) -> (std::path::PathBuf, (i32, i32)) {
        let (tx, ty) = crate::tiles::tile_of(at);
        let (x, z) = (at[0] - f64::from(tx) * 1000.0, at[2] - f64::from(ty) * 1000.0);
        let text = format!(
            "<definition><edit_areas><edit_area id=\"bench_edit\" grid_size=\"2\"><transform 30=\"{}\" 31=\"{}\" 32=\"{z}\"/>\
             <size x=\"20\" y=\"10\" z=\"20\"/></edit_area></edit_areas><interactables>\
             <interactable id=\"bench_interact\" target_object_id=\"bench_edit\" label=\"Workbench\" interact_type=\"2\">\
             <transform 30=\"{}\" 31=\"{}\" 32=\"{z}\"/><size x=\"1.5\" y=\"1.8\" z=\"2\"/></interactable></interactables></definition>",
            x + 5.0,
            at[1],
            x + 12.0,
            at[1]
        );
        let rom = std::env::temp_dir().join(format!("sw-edit-vehicle-{name}-{}", std::process::id()));
        std::fs::create_dir_all(rom.join("data/tiles")).unwrap();
        std::fs::write(rom.join("data/tiles/bench.xml"), text).unwrap();
        (rom, (tx, ty))
    }

    /// `edit_vehicle` (`sub_1406018E0`): Bob's vehicle, spawned from the
    /// workbench `bench_edit`, goes out of the world for everybody; Bob's
    /// client gets the editor with the vehicle as it sent it and the
    /// area's number, everybody is told Bob stands beside the workbench
    /// (event 85, Bob too) and the server's copy of him is there. Asked
    /// again, nothing more; a vehicle 250 m off its workbench, or with no
    /// workbench kept, stays.
    #[test]
    fn an_edited_vehicle_goes_back_into_its_workbench_with_its_owner_beside_it() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let stood = s.peer(2).unwrap().character().unwrap().position();
        let (rom, (tx, ty)) = workbench_tile(stood, "beside");
        s.tiles = Some(crate::tiles::Tiles::new(Some(rom.clone()), [(tx, ty, "data/tiles/bench.xml".to_owned())], [], [], 0));
        for _ in 0..400 {
            if s.tiles.as_ref().unwrap().is_active(tx, ty) {
                break;
            }
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        assert!(s.tiles.as_ref().unwrap().is_active(tx, ty));
        let sent = sw_proto::pack::pack(&raft());
        let edit = |id: u32| request(2, vec![Request::Other { type_id: 28, body: id.to_le_bytes().to_vec() }]);
        let spawn = |at: [f64; 3], area: &[u8]| {
            let mut raw_d0 = [0u8; 24];
            raw_d0.iter_mut().zip(stood.iter().flat_map(|v| v.to_le_bytes())).for_each(|(b, v)| *b = v);
            Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
                blob_90: sw_proto::pack::pack(&raft()),
                str_c0: b"Raft".to_vec(),
                str_b0: area.to_vec(),
                raw_d0,
                transform: Transform { pos: at, ..Transform::default() },
                ..Default::default()
            })
        };
        let spawned = |s: &mut Sessions, at: [f64; 3], area: &[u8]| {
            tick(s, &cfg, 2, 43, &[spawn(at, area)]);
            s.stream_now();
            (0..3).for_each(|_| drop(tick(s, &cfg, 2, 43, &[])));
        };
        let to = |out: &[Outgoing], peer: PeerId| -> (Vec<PoolItem>, Vec<Message>) {
            let messages: Vec<Message> = out.iter().filter(|o| o.peer_id == peer).flat_map(|o| o.messages.clone()).collect();
            let items = messages
                .iter()
                .filter_map(|m| match m {
                    Message::Update(u) => match &u.events {
                        Pool::Items(items) => Some(items.clone()),
                        _ => None,
                    },
                    _ => None,
                })
                .flatten()
                .filter(|i| [44, 56, 85, 98].contains(&i.type_id))
                .collect();
            (items, messages)
        };
        spawned(&mut s, [stood[0] + 5.0, stood[1], stood[2]], b"bench_edit");
        let out = tick(&mut s, &cfg, 2, 43, &[edit(1)]);
        // A metre and half the interactable's width east of it, through
        // its transform as the tile put it.
        let (dx, dz) = (f64::from(tx) * 1000.0, f64::from(ty) * 1000.0);
        let beside = [1.75 + 0.0 * 0.0 + 0.0 * 0.0 + (dx + (stood[0] - dx + 12.0)), stood[1], 0.0 + (dz + (stood[2] - dz))];
        let place: Vec<u8> = beside.iter().flat_map(|v| v.to_le_bytes()).collect();
        let teleport = PoolItem { type_id: 85, body: [&2u16.to_le_bytes()[..], &place, &[0]].concat() };
        let gone = |vehicle_id: u32| {
            [
                Event::RemoveVehicle { vehicle_id },
                Event::RemoveMapVehicle { vehicle_id },
                Event::SetCurrency { dword_10: 20_150, dword_14: 5 },
            ]
            .map(|e| e.to_item().unwrap())
            .to_vec()
        };
        let (items, _) = to(&out, 1);
        assert_eq!(items, [gone(1), vec![teleport.clone()]].concat());
        let (items, messages) = to(&out, 2);
        assert_eq!(items, [gone(1), vec![teleport.clone()]].concat());
        let Some(Message::UseWorkbench(answer)) = messages.iter().find(|m| matches!(m, Message::UseWorkbench(_))) else { panic!("{messages:?}") };
        assert_eq!((answer.peer_id, answer.zone_id, answer.position.to_vec(), &answer.vehicle), (2, 1, place.clone(), &sent));
        assert!(s.world().unwrap().spawned().is_empty());
        assert_eq!(s.peer(2).unwrap().character().unwrap().position(), beside);
        // The client asks again: the vehicle is gone, nothing is sent.
        let out = tick(&mut s, &cfg, 2, 43, &[edit(1)]);
        assert!(to(&out, 2).0.is_empty());
        // 250 m off its workbench it stays; without a workbench kept too.
        spawned(&mut s, [stood[0] + 5.0, stood[1], stood[2] + 260.0], b"bench_edit");
        spawned(&mut s, [stood[0] + 5.0, stood[1], stood[2]], b"");
        let out = tick(&mut s, &cfg, 2, 43, &[edit(2), edit(3)]);
        assert!(to(&out, 2).0.is_empty());
        assert_eq!(s.world().unwrap().spawned().len(), 2);
        let log = texts(&mut s);
        assert!(log.contains(&"INFO peer 2 \"bob\" took vehicle 1 back into workbench 1 to edit it".to_owned()), "{log:?}");
        assert!(log.contains(&"INFO peer 2 \"bob\" asked to edit vehicle 2: it is more than 250 m from its workbench".to_owned()), "{log:?}");
        assert!(log.contains(&"INFO peer 2 \"bob\" asked to edit vehicle 3: it is not editable or keeps no workbench".to_owned()), "{log:?}");
        assert_eq!(s.counters.unhandled_requests, 0);
        let _ = std::fs::remove_dir_all(rom);
    }

    /// `teleport_vehicle` (`sub_140602A30`) of a vehicle spawned from the
    /// workbench `bench_edit`, its sender far away: without the flag the
    /// record goes back where the workbench put it, and Bob, who did not
    /// stand there, is put a metre off the side of the workbench's
    /// interactable (event 94 to him, 85 to Alice), as `edit_vehicle` puts
    /// him; Lua is told `onVehicleTeleport(id, sender, where it was)`. A
    /// vehicle whose area its tile has not puts him at `(1, 0, 0)`, the
    /// original's empty entry. With the flag the vehicle goes with
    /// `onVehicleTeleport` and `onVehicleDespawn(id, -1)`, and nobody is
    /// moved.
    #[test]
    fn a_vehicle_sent_home_puts_its_sender_beside_the_workbench() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let stood = s.peer(2).unwrap().character().unwrap().position();
        let (rom, (tx, ty)) = workbench_tile(stood, "home");
        s.tiles = Some(crate::tiles::Tiles::new(Some(rom.clone()), [(tx, ty, "data/tiles/bench.xml".to_owned())], [], [], 0));
        let script = b"log = ''\n\
            function onVehicleTeleport(v, p, x, y, z) log = log .. string.format('teleport %d %d %.1f %.1f %.1f;', v, p, x, y, z) end\n\
            function onVehicleDespawn(v, p) log = log .. string.format('despawn %d %d;', v, p) end";
        s.set_addons(&cfg, vec![("Watch".into(), "w".into(), script.to_vec())]);
        let lua_log = |s: &Sessions| match s.addons().unwrap().list()[0].global("log") {
            Some(sw_script::mlua::Value::String(t)) => t.to_string_lossy().to_string(),
            other => panic!("{other:?}"),
        };
        let spawn = |at: [f64; 3], area: &[u8]| {
            let mut raw_d0 = [0u8; 24];
            raw_d0.iter_mut().zip(stood.iter().flat_map(|v| v.to_le_bytes())).for_each(|(b, v)| *b = v);
            Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
                blob_90: sw_proto::pack::pack(&raft()),
                str_c0: b"Raft".to_vec(),
                str_b0: area.to_vec(),
                raw_d0,
                transform: Transform { pos: at, ..Transform::default() },
                ..Default::default()
            })
        };
        let home = [stood[0] + 5.0, stood[1], stood[2]];
        tick(&mut s, &cfg, 2, 43, &[spawn(home, b"bench_edit")]);
        s.stream_now();
        // The vehicle has gone off, and Bob too, elsewhere.
        s.world.as_mut().unwrap().spawned_mut()[0].transform.pos = [900.0, 0.0, 2500.0];
        let far: Vec<u8> = [-3000.0f64, 2.0, 2500.0].iter().flat_map(|v| v.to_le_bytes()).chain([1]).collect();
        tick(&mut s, &cfg, 2, 43, &[menu(34, far)]);
        let out = tick(&mut s, &cfg, 2, 43, &[menu(29, [&1u32.to_le_bytes()[..], &[0]].concat())]);
        assert_eq!(s.world().unwrap().record(1).unwrap().transform.pos, home);
        // A metre and half the interactable's width east of it, through its
        // transform as the tile put it.
        let (dx, dz) = (f64::from(tx) * 1000.0, f64::from(ty) * 1000.0);
        let beside = [1.75 + 0.0 * 0.0 + 0.0 * 0.0 + (dx + (stood[0] - dx + 12.0)), stood[1], 0.0 + (dz + (stood[2] - dz))];
        let place: Vec<u8> = beside.iter().flat_map(|v| v.to_le_bytes()).chain([0]).collect();
        assert_eq!(of_type(&out, 2, 94), [place.clone()]);
        assert_eq!(of_type(&out, 1, 85), [[&2u16.to_le_bytes()[..], &place].concat()]);
        assert!(of_type(&out, 2, 85).is_empty() && of_type(&out, 1, 94).is_empty());
        assert_eq!(s.peer(2).unwrap().character().unwrap().position(), beside);
        // The record's place, that of the first body's centre of mass.
        assert_eq!(lua_log(&s), "teleport 1 2 900.1 0.1 2500.0;");
        // An area its tile has not: the empty entry's place.
        tick(&mut s, &cfg, 2, 43, &[spawn(home, b"dock_edit")]);
        s.stream_now();
        let out = tick(&mut s, &cfg, 2, 43, &[menu(29, [&2u32.to_le_bytes()[..], &[0]].concat())]);
        let origin: Vec<u8> = [1.0f64, 0.0, 0.0].iter().flat_map(|v| v.to_le_bytes()).chain([0]).collect();
        assert_eq!(of_type(&out, 2, 94), [origin.clone()]);
        assert_eq!(of_type(&out, 1, 85), [[&2u16.to_le_bytes()[..], &origin].concat()]);
        // With the flag: out of the world, nobody moved.
        let [x, y, z] = s.world().unwrap().record(1).unwrap().frame().pos;
        let out = tick(&mut s, &cfg, 2, 43, &[menu(29, [&1u32.to_le_bytes()[..], &[1]].concat())]);
        assert!(of_type(&out, 2, 94).is_empty() && of_type(&out, 1, 85).is_empty());
        assert!(s.world().unwrap().record(1).is_none());
        assert_eq!(s.peer(2).unwrap().character().unwrap().position(), [1.0, 0.0, 0.0]);
        let log = lua_log(&s);
        assert!(log.ends_with(&format!("teleport 1 2 {x:.1} {y:.1} {z:.1};despawn 1 -1;")), "{log}");
        let log = texts(&mut s);
        let [bx, by, bz] = beside;
        assert!(log.contains(&format!("INFO peer 2 \"bob\" is put beside the workbench at ({bx:.2}, {by:.2}, {bz:.2})")), "{log:?}");
        assert!(log.contains(&"INFO peer 2 \"bob\" sent vehicle 1 away from the map".to_owned()), "{log:?}");
        assert_eq!(s.counters.unhandled_requests, 0);
        let _ = std::fs::remove_dir_all(rom);
    }

    /// Voice chat: a voice packet from a player in the world goes to
    /// everybody in the game, the talker too, as event 2 with the voice
    /// as it came, the talker, 45 m and where it comes from relative to
    /// each; it is not logged. The talking flag goes to the character.
    #[test]
    fn a_voice_packet_reaches_everybody_from_where_the_talker_is() {
        let (mut s, cfg) = two_in_the_world();
        let alice = s.peer(1).unwrap().view_or_character().unwrap();
        let bob = s.peer(2).unwrap().view_or_character().unwrap();
        // Synthetic voice data, and the request's u32.
        let voice: Vec<u8> = (0..40u8).collect();
        let body = [&(voice.len() as u32).to_le_bytes()[..], &voice, &7u32.to_le_bytes()].concat();
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::Other { type_id: 3, body }, Request::UpdateVoiceState { active: true }])]);
        for (peer, at) in [(1, alice), (2, bob)] {
            let heard: Vec<Event> = all_events(&out, peer).into_iter().filter(|e| matches!(e, Event::VoiceMessage { .. })).collect();
            let offset = std::array::from_fn(|k| (bob[k] - at[k]) as f32);
            assert_eq!(
                heard,
                [Event::VoiceMessage {
                    data: voice.clone(),
                    str_20: Vec::new(),
                    dword_30: 7,
                    peer_id: 2,
                    range: 45.0,
                    offset,
                    float_48: 0.0,
                    through_speaker: false
                }]
            );
        }
        assert!(s.peer(2).unwrap().talking && !s.peer(1).unwrap().talking);
        assert_eq!(s.counters.unhandled_requests, 0);
        assert!(texts(&mut s).iter().all(|l| !l.contains("voice")));
    }

    /// The voice packet of a player, and what a peer hears of it: the range,
    /// the way to it, how unclear it is, and whether out of a speaker.
    fn say_aloud(s: &mut Sessions, cfg: &ServerConfig) -> Vec<(f32, [f32; 3], f32, bool)> {
        let body = [&4u32.to_le_bytes()[..], &[1, 2, 3, 4], &7u32.to_le_bytes()].concat();
        let out = tick(s, cfg, 2, 43, &[request(2, vec![Request::Other { type_id: 3, body }])]);
        let heard = all_events(&out, 1).into_iter().filter_map(|e| match e {
            Event::VoiceMessage { range, offset, float_48, through_speaker, .. } => Some((range, offset, float_48, through_speaker)),
            _ => None,
        });
        heard.collect()
    }

    /// Two handheld radios on one frequency (item 19): the one switched on
    /// sends its player, who is heard out of the other, 20 m far, the
    /// worse the farther off; the charge of both goes down meanwhile.
    #[test]
    fn a_handheld_radio_plays_the_player_who_talks_into_another() {
        use sw_core::item::Item;
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let home = s.peer(1).unwrap().character().unwrap().position();
        let stand = |at: [f64; 3]| Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] };
        let radio = |on: bool| Item { item: 19, is_active: on, uses: 5, oxygen: 100.0, ..Item::EMPTY };
        // What a client sends when it turns one on or changes its channel:
        // the slot (request 76) and the use (81).
        let set = |s: &mut Sessions, peer: PeerId, account: u64, item: Item| {
            let id = s.peer(peer).unwrap().character().unwrap().id as u32;
            let slot = [&id.to_le_bytes()[..], &2u32.to_le_bytes(), &item.bytes()].concat();
            let used = [&2u32.to_le_bytes()[..], &item.bytes(), &[0; 12]].concat();
            tick(s, &cfg, peer, account, &[request(peer, vec![Request::Other { type_id: 76, body: slot }, Request::Other { type_id: 81, body: used }])]);
        };
        let charge = |s: &Sessions, peer: PeerId| crate::character::slot(s.peer(peer).unwrap().character().unwrap(), 2).unwrap().oxygen;
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![stand([home[0] + 700.0, home[1], home[2]]), Request::UpdateVoiceState { active: true }])]);
        set(&mut s, 1, 42, radio(false));
        set(&mut s, 2, 43, radio(false));
        for _ in 0..3 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        let direct = say_aloud(&mut s, &cfg);
        assert_eq!((direct.len(), direct[0].0, direct[0].3), (1, 45.0, false), "neither sends");
        assert_eq!((charge(&s, 1), charge(&s, 2)), (100.0, 100.0));
        set(&mut s, 2, 43, radio(true));
        for _ in 0..3 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        let heard = say_aloud(&mut s, &cfg);
        assert_eq!(heard.len(), 1);
        let (range, offset, unclear, speaker) = heard[0];
        assert!(speaker && range == 20.0 && offset.iter().all(|v| v.abs() < 0.01), "{heard:?}");
        assert!(unclear > 0.0 && unclear < 1.0, "{heard:?}");
        assert!(charge(&s, 1) < 100.0 && charge(&s, 2) < 100.0);
        // Another channel, and nothing comes through.
        set(&mut s, 1, 42, Item { uses: 6, ..radio(false) });
        for _ in 0..3 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        assert!(!say_aloud(&mut s, &cfg)[0].3);
    }

    /// A handheld remote control (item 21) switched on in a seat: the
    /// player's keys leave the seat for it, and a receiver on its channel
    /// gets what a pilot seat makes of them; switched off it sends nothing
    /// and the seat has the keys again (v1.15.33 `sub_14063BB90` case 21,
    /// `sub_140445A90`, `sub_14063F630` case 21).
    #[test]
    fn a_remote_control_takes_the_keys_and_sends_them_to_a_receiver() {
        use sw_core::definition::{ComponentDefinition, LogicNode, Voxel};
        use sw_core::drive::seat::button;
        use sw_core::item::Item;
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let part = |class: u32, nodes: &[(bool, u32)]| ComponentDefinition {
            class,
            mass: 1.0,
            voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }],
            node_orientations: vec![0; nodes.len()],
            nodes: nodes.iter().map(|&(is_output, kind)| LogicNode { is_output, kind, position: [0; 3] }).collect(),
            ..Default::default()
        };
        let mut catalog = Catalog::empty();
        // Occupied, trigger, looks, four axes, six hotkeys, seat data.
        let seat: Vec<(bool, u32)> = [vec![0; 2], vec![1; 6], vec![0; 6], vec![5]].concat().into_iter().map(|kind| (true, kind)).collect();
        catalog.insert("seat", part(1, &seat));
        let mut radio = part(45, &[(true, 7), (false, 7), (true, 5), (false, 5), (false, 4), (false, 1), (true, 1), (false, 0)]);
        radio.flags = 0x1000_0000;
        radio.signal.rx_range = 100.0;
        catalog.insert("radio", radio);
        let text = "<vehicle><bodies><body><components><c d=\"seat\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c>\
            <c d=\"radio\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"1\"/></o></c></components></body></bodies></vehicle>";
        let mut definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
        definition.is_static = true;
        s.set_definitions(catalog);
        let home = s.peer(1).unwrap().character().unwrap().position();
        s.spawn_vehicle("receiver", definition, Transform { pos: [home[0] + 5.0, home[1] + 1.0, home[2]], ..Transform::default() }).unwrap();
        s.stream_now();
        let mut settings = cfg.game_settings(0);
        settings.infinite_batteries = true;
        s.world.as_mut().unwrap().set_settings(&settings).unwrap();
        let id = s.peer(1).unwrap().character().unwrap().id as u32;
        let vehicle = s.world().unwrap().spawned()[0].id;
        let receiver = s.world().unwrap().spawned()[0].logic.as_ref().unwrap().signals().iter().find_map(|s| if let sw_core::logic::signal::Signal::Radio(r) = s { Some(*r) } else { None }).unwrap();
        s.world.as_mut().unwrap().spawned_mut()[0].logic.as_mut().unwrap().values_mut().1[receiver.numbers[0] as usize] = 7.0;
        let words = |w: &[u32]| w.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
        let other = |type_id: u32, body: Vec<u8>| Request::Other { type_id, body };
        let keys = |held: u64| other(100, [held.to_le_bytes(), [0; 8]].concat());
        let remote = |on: bool| {
            let item = Item { item: 21, is_active: on, uses: 7, oxygen: 100.0, ..Item::EMPTY };
            [other(76, [words(&[id, 2]), item.bytes().to_vec()].concat()), other(81, [words(&[2]), item.bytes().to_vec(), vec![0; 12]].concat())]
        };
        // What the driver's seat is asked, and what the receiver has.
        let state = |s: &mut Sessions| {
            let logic = s.world.as_mut().unwrap().spawned_mut()[0].logic.as_mut().unwrap();
            let got = *logic.composite(receiver.data_out);
            (logic.seat_input(0).unwrap().axis_input[1], got.bools, got.numbers[1])
        };
        let run = |s: &mut Sessions, requests: Vec<Request>| {
            tick(s, &cfg, 1, 42, &[request(1, requests)]);
            for _ in 0..3 {
                tick(s, &cfg, 1, 42, &[]);
            }
            state(s)
        };
        let held = button::UP | 2 << button::HOTKEY_SHIFT;
        let sit = other(12, words(&[id, vehicle, 0, 0, 0, 0]));
        assert_eq!(run(&mut s, vec![sit, keys(held)]), (1.0, 0, 0.0), "the seat has the keys");
        let (seat, switches, axis) = run(&mut s, remote(true).to_vec());
        // Hotkey 2 and "occupied"; the axis eases at 1 % a tick.
        assert_eq!((seat, switches), (0.0, 0b10 | 1 << 31));
        assert!(axis > 0.009 && axis < 0.05, "{axis}");
        let charge = crate::character::slot(s.peer(1).unwrap().character().unwrap(), 2).unwrap().oxygen;
        assert!((100.0 - charge - 4.0 * 100.0 / 3000.0 / 60.0).abs() < 1e-3, "{charge}");
        assert_eq!(run(&mut s, remote(false).to_vec()), (1.0, 0, 0.0), "the seat has them again");
    }

    /// A microphone and a speaker of a vehicle, 60 m apart: the player who
    /// talks by the one is heard out of the other.
    #[test]
    fn a_vehicles_speaker_plays_the_player_at_its_microphone() {
        use sw_core::definition::{ComponentDefinition, LogicNode, Voxel};
        let (mut s, cfg) = two_in_the_world();
        s.set_physics(None);
        let part = |logic_gate_type: u32, nodes: Vec<LogicNode>| ComponentDefinition {
            class: 16,
            mass: 1.0,
            logic_gate_type,
            radar_range: 80.0,
            voxels: vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }],
            node_orientations: vec![0; nodes.len()],
            nodes,
            ..Default::default()
        };
        let sound = |is_output| vec![LogicNode { is_output, kind: 7, position: [0, 0, 0] }];
        let mut catalog = Catalog::empty();
        catalog.insert("mic", part(51, sound(true)));
        catalog.insert("speaker", part(52, sound(false)));
        let text = "<vehicle><bodies><body><components>\
            <c d=\"mic\"><o r=\"1,0,0,0,1,0,0,0,1\" is_inverted=\"true\"/></c>\
            <c d=\"speaker\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"240\"/></o></c></components></body></bodies>\
            <logic_node_links><logic_node_link type=\"7\"><voxel_pos_0/><voxel_pos_1 x=\"240\"/></logic_node_link></logic_node_links></vehicle>";
        let mut definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
        definition.is_static = true;
        let home = s.peer(1).unwrap().character().unwrap().position();
        let transform = Transform { pos: [home[0] - 60.0, home[1] + 1.0, home[2]], ..Transform::default() };
        s.spawn_vehicle("intercom", definition, transform).unwrap();
        s.stream_now();
        let mut settings = cfg.game_settings(0);
        settings.infinite_batteries = true;
        s.world.as_mut().unwrap().set_settings(&settings).unwrap();
        let by = [home[0] - 61.0, home[1], home[2]];
        let stand = Request::SetAuthoritativeTransform { position: by, vec_28: by, parent_ids: [0, 0] };
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![stand, Request::UpdateVoiceState { active: true }])]);
        for _ in 0..4 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        let heard = say_aloud(&mut s, &cfg);
        assert_eq!(heard.len(), 1);
        let (range, offset, unclear, speaker) = heard[0];
        assert!(speaker && range == 80.0 && unclear == 0.0 && offset[0].abs() < 1.0, "{heard:?}");
    }

    /// Every event a peer was sent in the tick.
    pub(crate) fn all_events(out: &[Outgoing], peer: PeerId) -> Vec<Event> {
        out.iter()
            .filter(|o| o.peer_id == peer)
            .flat_map(|o| &o.messages)
            .filter_map(|m| match m {
                Message::Update(u) => Some(event_list(u)),
                _ => None,
            })
            .flatten()
            .collect()
    }

    /// The streamer (`crate::streamer`) with two players far apart: Alice
    /// spawns a raft beside her, Bob is 8 km off. The raft stays while
    /// Alice stays, whatever Bob does; when Alice flies 3 km away it is
    /// taken off both clients (event 44) in one pass, and when she comes
    /// back it is announced to both again (event 43, not a first spawn),
    /// standing where it was let go.
    #[test]
    fn a_vehicle_is_let_go_when_its_player_flies_off_and_loaded_again_when_she_comes_back() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let home = s.peer(1).unwrap().character().unwrap().position();
        let stand = |peer: PeerId, at: [f64; 3]| request(peer, vec![Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] }]);
        tick(&mut s, &cfg, 2, 43, &[stand(2, [home[0] + 8000.0, home[1], home[2]])]);
        let at = [home[0] + 5.0, home[1], home[2]];
        let spawn = Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
            blob_90: sw_proto::pack::pack(&raft()),
            str_c0: b"Raft".to_vec(),
            transform: Transform { pos: at, ..Transform::default() },
            ..Default::default()
        });
        tick(&mut s, &cfg, 1, 42, &[stand(1, home), spawn]);
        s.stream_now();
        let loaded = |s: &Sessions| s.world().unwrap().spawned().iter().any(|v| v.id == 1);
        assert!(loaded(&s));
        // Two passes and more beside it: it stays; Bob comes nearer and
        // goes off again, which changes nothing.
        for t in 0..130 {
            let bob = if t == 40 { vec![stand(2, [home[0] + 3000.0, home[1], home[2]])] } else { Vec::new() };
            let out = tick(&mut s, &cfg, 2, 43, &bob);
            assert!(!all_events(&out, 1).iter().any(|e| matches!(e, Event::RemoveVehicle { .. })), "tick {t}");
        }
        assert!(loaded(&s));
        // Alice flies 3 km off: within one pass both are told it is gone.
        tick(&mut s, &cfg, 1, 42, &[stand(1, [home[0] - 3000.0, home[1], home[2]])]);
        let mut gone = Vec::new();
        for t in 0..62 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            for peer in [1, 2] {
                gone.extend(all_events(&out, peer).into_iter().filter(|e| matches!(e, Event::RemoveVehicle { .. })).map(|e| (t, peer, e)));
            }
        }
        assert_eq!(gone.len(), 2, "{gone:?}");
        assert!(gone.iter().all(|(t, _, e)| *t == gone[0].0 && *e == Event::RemoveVehicle { vehicle_id: 1 }));
        assert!(!loaded(&s));
        let kept = s.world().unwrap().unloaded()[0].transform;
        // Not simulated, not told: no more motion of it, its state no more.
        for _ in 0..10 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            assert!(motions(&out, 2).is_empty());
            assert!(all_events(&out, 2).iter().all(|e| !matches!(e, Event::DeltaUpdateVehicleState { vehicle_id: 1, .. })));
        }
        // Back: within a pass it is read and, a tick later, announced.
        tick(&mut s, &cfg, 1, 42, &[stand(1, home)]);
        let mut back = Vec::new();
        for t in 0..63 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            for peer in [1, 2] {
                back.extend(all_events(&out, peer).into_iter().filter_map(|e| match e {
                    Event::AddVehicle(a) => Some((t, peer, a)),
                    _ => None,
                }));
            }
        }
        assert_eq!(back.len(), 2, "{back:?}");
        assert!(back.iter().all(|(_, _, a)| a.vehicle_id == 1 && !a.is_first_spawn));
        assert!(loaded(&s));
        assert_eq!(s.world().unwrap().spawned()[0].transform, kept, "where it was let go");
        let log = texts(&mut s);
        assert!(log.iter().any(|l| l.starts_with("INFO vehicle 1 (\"Raft\") let go at")), "{log:?}");
        assert!(log.iter().any(|l| l.starts_with("INFO vehicle 1 (\"Raft\") loaded at")), "{log:?}");
    }

    /// Two players 8 km apart, and fast travel. Alice stands on her raft:
    /// her client gives her place in its body (and a world place 3 km off,
    /// stale): the streamer measures through the body (peer `+64`), so the
    /// raft stays loaded whatever Bob's travels near and away. She travels
    /// off: she is in no body from then on (`sub_1401C1290`), whatever her
    /// client says for the next 60 ticks, and the raft is let go within a
    /// pass. She travels back: it is announced to both again.
    #[test]
    fn a_players_vehicle_stays_under_her_while_two_players_far_apart_travel() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        s.set_physics(None);
        let home = s.peer(1).unwrap().character().unwrap().position();
        let report = |peer: PeerId, at: [f64; 3]| request(peer, vec![Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] }]);
        let travel = |peer: PeerId, at: [f64; 3]| request(peer, vec![Request::Other { type_id: 34, body: at.iter().flat_map(|v| v.to_le_bytes()).chain([0]).collect() }]);
        let bob_far = [home[0] + 8000.0, home[1], home[2]];
        tick(&mut s, &cfg, 2, 43, &[report(2, bob_far)]);
        let spawn = Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
            blob_90: sw_proto::pack::pack(&raft()),
            str_c0: b"Raft".to_vec(),
            transform: Transform { pos: [home[0] + 5.0, home[1], home[2]], ..Transform::default() },
            ..Default::default()
        });
        tick(&mut s, &cfg, 1, 42, &[report(1, home), spawn]);
        s.stream_now();
        let loaded = |s: &Sessions| s.world().unwrap().spawned().iter().any(|v| v.id == 1);
        assert!(loaded(&s));
        let on_raft = request(1, vec![Request::SetAuthoritativeTransform { position: [0.0, 0.5, 0.0], vec_28: [home[0] - 3000.0, home[1], home[2]], parent_ids: [1, 0] }]);
        // Events of a type to either player (fast travel's 94 / 85 are not
        // decoded as events).
        let raw = |out: &[Outgoing], type_id: u32| -> Vec<Vec<u8>> {
            out.iter()
                .flat_map(|o| &o.messages)
                .filter_map(|m| match m {
                    Message::Update(Update { events: Pool::Items(items), .. }) => Some(items.clone()),
                    _ => None,
                })
                .flatten()
                .filter(|i| i.type_id == type_id)
                .map(|i| i.body)
                .collect()
        };
        let removed = |out: &[Outgoing]| raw(out, 44).iter().filter(|b| b[..4] == 1u32.to_le_bytes()).count();
        let mut gone = 0;
        for t in 0..300 {
            gone += removed(&tick(&mut s, &cfg, 1, 42, &[on_raft.clone()]));
            if t == 70 {
                gone += removed(&tick(&mut s, &cfg, 2, 43, &[travel(2, [home[0] + 40.0, home[1], home[2]])]));
            }
            if t == 190 {
                gone += removed(&tick(&mut s, &cfg, 2, 43, &[travel(2, bob_far)]));
            }
        }
        assert_eq!(gone, 0);
        assert!(loaded(&s));
        // Alice travels 6 km off; her client names the raft for a while.
        let alice_far = [home[0], home[1], home[2] - 6000.0];
        tick(&mut s, &cfg, 1, 42, &[travel(1, alice_far)]);
        assert_eq!(s.peer(1).unwrap().transform, Some(PeerTransform { position: alice_far, parent_ids: [0, 0] }));
        for _ in 0..59 {
            gone += removed(&tick(&mut s, &cfg, 1, 42, &[on_raft.clone()]));
            assert_eq!(s.peer(1).unwrap().view, Some(alice_far));
        }
        for _ in 0..125 {
            gone += removed(&tick(&mut s, &cfg, 1, 42, &[report(1, alice_far)]));
        }
        assert_eq!(gone, 2, "taken off both clients once");
        assert!(!loaded(&s));
        // Back home: loaded again and told to both.
        tick(&mut s, &cfg, 1, 42, &[travel(1, home)]);
        let mut added = 0;
        for _ in 0..125 {
            let out = tick(&mut s, &cfg, 1, 42, &[report(1, home)]);
            added += raw(&out, 43)
                .iter()
                .filter(|b| matches!(Event::decode_body(43, &mut sw_proto::Reader::new(b)), Some(Event::AddVehicle(a)) if a.vehicle_id == 1 && !a.is_first_spawn))
                .count();
        }
        assert_eq!(added, 2);
        assert!(loaded(&s));
    }

    /// A vehicle spawned far from every player is a record only: nobody is
    /// told of it until a player comes within 1900 m.
    #[test]
    fn a_vehicle_spawned_far_from_everybody_waits_for_a_player() {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let home = s.peer(1).unwrap().character().unwrap().position();
        let far = [home[0] + 5000.0, home[1], home[2]];
        let spawn = Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
            blob_90: sw_proto::pack::pack(&raft()),
            str_c0: b"Raft".to_vec(),
            transform: Transform { pos: far, ..Transform::default() },
            ..Default::default()
        });
        let out = tick(&mut s, &cfg, 1, 42, &[spawn]);
        assert!(!all_events(&out, 2).iter().any(|e| matches!(e, Event::AddVehicle(_))));
        assert_eq!(s.world().unwrap().unloaded().len(), 1);
        let stand = |at: [f64; 3]| request(2, vec![Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] }]);
        tick(&mut s, &cfg, 2, 43, &[stand([far[0] - 100.0, far[1], far[2]])]);
        let mut added = Vec::new();
        for _ in 0..63 {
            let out = tick(&mut s, &cfg, 2, 43, &[]);
            added.extend(all_events(&out, 1).into_iter().filter_map(|e| match e {
                Event::AddVehicle(a) => Some(a),
                _ => None,
            }));
        }
        // Its first load: a first spawn.
        assert_eq!(added.len(), 1);
        assert!(added[0].is_first_spawn);
    }

    #[test]
    fn workbench_recover_refunds_actual_components_except_deprecated_ones() {
        let (mut s, cfg) = two_in_the_world();
        let mut catalog = definitions();
        let mut block = (*catalog.get("01_block").unwrap()).clone();
        block.flags = 0x2000_0000;
        catalog.insert("01_block", block);
        s.set_definitions(catalog);
        let open = |zone: u32| request(2, vec![Request::Other { type_id: 21, body: zone.to_le_bytes().to_vec() }]);
        let spawn = || {
            Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
                blob_90: sw_proto::pack::pack(&raft()),
                str_c0: b"Raft".to_vec(),
                // No bill at all: recover still prices actual parts, with bit
                // 29 excluding the two blocks from the refund.
                ..Default::default()
            })
        };
        tick(&mut s, &cfg, 2, 43, &[open(28)]);
        tick(&mut s, &cfg, 2, 43, &[spawn()]);
        s.streamer.pass_next_tick();
        tick(&mut s, &cfg, 2, 43, &[]);
        tick(&mut s, &cfg, 2, 43, &[]);
        let out = tick(&mut s, &cfg, 2, 43, &[open(28)]);

        assert!(s.world().unwrap().records().next().is_none());
        assert_eq!(s.money, 20_100);
        let balance = [20_100u32.to_le_bytes(), 5u32.to_le_bytes()].concat();
        assert_eq!((of_type(&out, 1, 98), of_type(&out, 2, 98)), (vec![balance.clone()], vec![balance]));

        // Infinite money skips component refunds but recovery still sends
        // the shared currency event with the unchanged balance.
        let infinite = ServerConfig { infinite_money: true, ..ServerConfig::default() }.game_settings(0);
        s.world.as_mut().unwrap().set_settings(&infinite).unwrap();
        tick(&mut s, &cfg, 2, 43, &[spawn()]);
        s.streamer.pass_next_tick();
        tick(&mut s, &cfg, 2, 43, &[]);
        tick(&mut s, &cfg, 2, 43, &[]);
        let out = tick(&mut s, &cfg, 2, 43, &[open(28)]);
        assert_eq!(s.money, 20_100);
        let balance = [20_100u32.to_le_bytes(), 5u32.to_le_bytes()].concat();
        assert_eq!((of_type(&out, 1, 98), of_type(&out, 2, 98)), (vec![balance.clone()], vec![balance]));
    }

    #[test]
    fn only_a_paying_workbench_spawn_draws_on_the_tile_stock_and_infinite_money_returns_nothing() {
        // sub_1404E45B0's gate: a workbench area, on the map, editable, no
        // infinite_money; the tile is the workbench place's. A command's
        // spawn never looks at a row.
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        let open = |zone: u32| request(2, vec![Request::Other { type_id: 21, body: zone.to_le_bytes().to_vec() }]);
        let spawn = || {
            Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
                blob_90: sw_proto::pack::pack(&raft()),
                str_b0: b"edit1".to_vec(),
                str_c0: b"Raft".to_vec(),
                ..Default::default()
            })
        };
        let rows = |s: &Sessions| s.world().unwrap().tile_inventories();
        let block = "<vehicle><bodies><body><components><c><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body></bodies></vehicle>";
        let plain = Definition::parse(block, Some(&mut definitions())).unwrap();
        s.spawn_vehicle("command", plain, Transform::default()).unwrap();
        assert!(rows(&s).is_empty());
        tick(&mut s, &cfg, 2, 43, &[open(28)]);
        tick(&mut s, &cfg, 2, 43, &[spawn()]);
        s.wait_for_prepared();
        tick(&mut s, &cfg, 2, 43, &[]);
        // The raft has nothing to fill (no logic of its own here): the gate
        // is run again on its record as it is, given an empty logic.
        let id = s.world().unwrap().records().map(|v| v.id).max().unwrap();
        let first_fill = |s: &mut Sessions, mission: bool| {
            s.world.as_mut().unwrap().set_tile_inventories(&[]);
            let vehicle = s.world.as_mut().unwrap().record_mut(id).unwrap();
            assert_eq!(vehicle.workbench.as_ref().map(|w| w.area.clone()), Some(b"edit1".to_vec()));
            vehicle.logic.get_or_insert_with(Default::default);
            vehicle.first_spawn = true;
            vehicle.record.mission = mission;
            s.fill_from_stock(id);
            s.world().unwrap().tile_inventories().iter().map(|(tile, _)| *tile).collect::<Vec<_>>()
        };
        assert_eq!(first_fill(&mut s, false), [(0, 0)]);
        assert_eq!(first_fill(&mut s, true), [], "a mission's vehicle is filled in full");
        s.world.as_mut().unwrap().record_mut(id).unwrap().record.mission = false;

        // What the stock is short of is told to everybody once it is drawn
        // down (`sub_140538AF0`), the row is not.
        let mut catalog = definitions();
        let voxels = vec![sw_core::definition::Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("tank", sw_core::definition::ComponentDefinition { class: 24, water_component_type: 8, mass: 1.0, voxels, ..Default::default() });
        let tank = Definition::parse(&built(&[("tank", 0, "", [0; 3], "")], &[]), Some(&mut catalog)).unwrap();
        let stock = |diesel| sw_script::addon::TileInventory { coal: 1, uranium: 0, diesel, jet: 0.0, solid: 0 };
        for (diesel, told) in [(1000.0, 0), (0.5, 1)] {
            let vehicle = s.world.as_mut().unwrap().record_mut(id).unwrap();
            (vehicle.logic, vehicle.first_spawn) = (tank.logic.clone(), true);
            s.world.as_mut().unwrap().set_tile_inventories(&[((0, 0), stock(diesel))]);
            s.peers.iter_mut().for_each(|p| p.update_at = Some(0));
            let before: Vec<usize> = s.peers.iter().map(|p| p.events.len()).collect();
            s.fill_from_stock(id);
            let left = rows(&s)[0].1;
            assert!(left.diesel < diesel && (left.diesel == 0.0) == (told == 1), "{left:?}");
            for (p, before) in s.peers.iter().zip(before) {
                assert_eq!(p.events[before..].iter().map(|e| e.type_id).collect::<Vec<_>>(), vec![123; told]);
            }
        }

        // With infinite money the return pays nothing and leaves the record
        // as it is (sub_1405FD1D0 stops at settings+8).
        let infinite = ServerConfig { infinite_money: true, ..ServerConfig::default() }.game_settings(0);
        s.world.as_mut().unwrap().set_settings(&infinite).unwrap();
        let before = s.world().unwrap().record(id).cloned();
        assert!(before.is_some());
        assert_eq!(s.return_workbench_vehicle(id), Ok((0, None)));
        assert_eq!(s.world().unwrap().record(id).cloned(), before);
    }

    /// The records of a workbench spawn (`sub_140654240` of v1.15.33): with
    /// a map icon in the document only the vehicle that holds it is on the
    /// maps, under the icon's name; without one all are, under none. The
    /// map has the first author.
    #[test]
    fn a_map_icon_names_the_one_vehicle_of_a_spawn_that_is_on_the_maps() {
        let (mut s, _) = two_in_the_world();
        let mut catalog = definitions();
        let voxels = vec![sw_core::definition::Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("icon", sw_core::definition::ComponentDefinition { class: 46, metadata_component_type: 1, flags: 0x2000, mass: 1.0, voxels, ..Default::default() });
        let mut spawn = |kind: &str| {
            let block = |id: u32, kind: &str, z: i32| {
                let text = built(&[(kind, 0, "", [0, 0, z], "custom_name=\"Home\"")], &[]);
                format!("<body unique_id=\"{id}\">{}", &text[text.find("<components>").unwrap()..text.find("</bodies>").unwrap()])
            };
            let text = format!(
                "<vehicle><authors><author steam_id=\"7\" username=\"bob\"/><author steam_id=\"8\" username=\"eve\"/></authors><bodies>{}{}</bodies></vehicle>",
                block(1, "01_block", 0),
                block(2, kind, 40)
            );
            let ready = crate::prepare::Ready { definitions: Definition::cut(&text, Some(&mut catalog)).unwrap(), passed_over: Default::default(), notes: Vec::new() };
            let spawning = Spawning {
                account_id: 43,
                name: "Raft".into(),
                transform: Transform::default(),
                stood: None,
                zone_id: Some(28),
                area: Vec::new(),
                place: [0.0; 3],
                asked: String::new(),
                bill: Vec::new(),
            };
            let started = std::time::Instant::now();
            let read = Read { order: 1, packed: vec![1], result: Ok(ready), stages: Default::default(), waited: None, took: started.elapsed(), started };
            let before = s.world().unwrap().records().count();
            s.take_in(1, spawning, read);
            let mut made: Vec<_> = s.world().unwrap().records().map(|v| (v.id, v.record.on_map, v.on_map())).collect();
            made.sort_by_key(|v| v.0);
            let told = |event: &Event| match event {
                Event::AddMapVehicle { map_name, author, .. } => (String::from_utf8(map_name.clone()).unwrap(), String::from_utf8(author.clone()).unwrap()),
                other => panic!("{other:?}"),
            };
            made[before..].iter().map(|(_, on, event)| (*on, told(event))).collect::<Vec<_>>()
        };
        let of = |on: bool, name: &str| (on, (name.to_owned(), "bob".to_owned()));
        assert_eq!(spawn("icon"), [of(false, ""), of(true, "Home")]);
        assert_eq!(spawn("01_block"), [of(true, ""), of(true, "")]);
    }

    #[test]
    fn a_vehicle_that_cannot_be_read_is_not_spawned_and_the_player_told_why() {
        let (mut s, cfg) = two_in_the_world();
        let ask = |data: &[u8]| {
            Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
                blob_90: sw_proto::pack::pack(data),
                str_b0: b"edit1".to_vec(),
                ..Default::default()
            })
        };
        let said = |text: &str| Event::ChatMessage { text: text.as_bytes().to_vec(), sender: b"[Server]".to_vec() };
        let to = |out: &[Outgoing], peer: PeerId| Pool::Items(items_to(out, peer)).events().expect("ported event types");
        // A server without the game's definitions cannot read any.
        let out = tick(&mut s, &cfg, 2, 43, &[ask(&raft())]);
        assert!(items_to(&out, 1).is_empty());
        assert_eq!(to(&out, 2), [said("The vehicle cannot be spawned: this server does not have the game's component definitions.")]);
        // One with them refuses what is not a vehicle, or has parts it does
        // not know.
        s.set_definitions(definitions());
        let out = tick(&mut s, &cfg, 2, 43, &[ask(&[0u8; 300])]);
        assert_eq!(to(&out, 2), [said("The vehicle cannot be spawned: the vehicle is in format 0, not 3.")]);
        let mut unknown = raft();
        let at = unknown.windows(4).position(|w| w == b"seat").unwrap();
        unknown[at..at + 4].copy_from_slice(b"sofa");
        let out = tick(&mut s, &cfg, 2, 43, &[ask(&unknown)]);
        let [Event::ChatMessage { text, .. }] = &to(&out, 2)[..] else { panic!() };
        assert!(text.starts_with(b"The vehicle cannot be spawned: the end of a component \"01_block\" was not found"), "{}", String::from_utf8_lossy(text));
        let log = texts(&mut s);
        assert_eq!(log.len(), 3);
        assert!(log.iter().all(|l| l.starts_with("WARN peer 2 \"bob\" asked to spawn \"Error\" from the workbench \"edit1\" at (0.0, 0.0, 0.0), ")));
        assert!(log[0].ends_with(": this server does not have the game's component definitions"), "{}", log[0]);
        assert!(s.world().unwrap().spawned().is_empty());
        assert_eq!(s.counters.unhandled_messages, 0);
    }

    #[test]
    fn dying_and_respawning_are_told_to_everyone() {
        let (mut s, cfg) = two_in_the_world();
        let to = |out: &[Outgoing], peer: PeerId| {
            Pool::Items(items_to(out, peer)).events().expect("ported event types")
        };
        let at = |x: f64| Request::SetAuthoritativeTransform {
            position: [x, 0.0, 0.0],
            vec_28: [x, 0.0, 0.0],
            parent_ids: [0, 0],
        };
        // Bob walks off, dies there, and asks to respawn.
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![at(500.0)])]);
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::NotifyDead])]);
        let died = [Event::KillCharacter { object_id: 3134 }];
        assert_eq!((to(&out, 1), to(&out, 2)), (died.to_vec(), died.to_vec()));
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::RespawnPlayer])]);
        // After what Bob carried is dropped (`players`), the respawn.
        let back = Event::RespawnCharacter { peer_id: 2, position: [-56.5, 25.0, -0.5] }.to_item().unwrap();
        assert_eq!((items_to(&out, 1).last(), items_to(&out, 2).last()), (Some(&back), Some(&back)));
        assert_eq!(s.peer(2).unwrap().character().unwrap().position(), [-56.5, 25.0, -0.5]);
        // A report of the old place that was still on its way does not undo it...
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![at(500.0)])]);
        assert_eq!(s.peer(2).unwrap().character().unwrap().position(), [-56.5, 25.0, -0.5]);
        // ...but a second later the client's word counts again.
        for _ in 0..60 {
            tick(&mut s, &cfg, 2, 43, &[request(2, vec![])]);
        }
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![at(-50.0)])]);
        assert_eq!(s.peer(2).unwrap().character().unwrap().position(), [-50.0, 0.0, 0.0]);
        let log = texts(&mut s);
        assert_eq!(&log[..2], ["INFO peer 2 \"bob\" died", "INFO peer 2 \"bob\" respawned"]);
    }

    #[test]
    fn the_character_editor_is_passed_on_to_everyone_in_the_game() {
        let cfg = ServerConfig::default();
        let mut s = in_world();
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 3, 44, &[named("carol")]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        s.take_log();
        let to = |out: &[Outgoing], peer: PeerId| {
            let o = out.iter().find(|o| o.peer_id == peer).unwrap();
            let [Message::Update(u)] = &o.messages[..] else { panic!("got {:?}", o.messages) };
            event_list(u)
        };
        // Opened: the original tells everybody twice, the sender included.
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::UseWardrobe])]);
        let opened = vec![Event::UseWardrobe { peer_id: 2 }; 2];
        assert_eq!((to(&out, 1), to(&out, 2)), (opened.clone(), opened));
        assert!(out.iter().all(|o| o.peer_id != 3), "carol is still loading");
        // Confirmed: the looks go to everybody as they came.
        let mut chosen = VisualData::new_character(false);
        chosen.color_mesh_hair = [0x20, 0x10, 0x05, 0xFF];
        chosen.hair_mesh = 7;
        chosen.clothing_mesh = 12;
        let block = chosen.to_wire();
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::LeaveWardrobe { data: block.clone() }])]);
        let left = vec![Event::LeaveWardrobe { peer_id: 2, data: block }];
        assert_eq!((to(&out, 1), to(&out, 2)), (left.clone(), left));
        // They are Bob's character's from now on, and count as chosen, which
        // the block itself did not say: the editor will not open again.
        let looks = |s: &Sessions, peer: PeerId| {
            let Body::Character { character, .. } = &s.peer(peer).unwrap().character().unwrap().body else { panic!() };
            character.visual
        };
        assert_eq!(looks(&s, 2), VisualData { is_generated: true, ..chosen });
        assert_eq!(looks(&s, 1), VisualData::new_character(true), "Alice's are as they were");
        // Carol, who finishes loading only now, is sent Bob's character with them.
        let out = tick(&mut s, &cfg, 3, 44, &[Message::SetLoaded]);
        let to_carol = out.iter().find(|o| o.peer_id == 3).unwrap();
        let [_, Message::Update(world), _] = &to_carol.messages[..] else { panic!("got {:?}", to_carol.messages) };
        let sent: Vec<VisualData> = event_list(world)
            .iter()
            .filter_map(|e| match e {
                Event::SpawnPlayer { peer_id: 2, data, .. } => match Object::decode(data)?.body {
                    Body::Character { character, .. } => Some(character.visual),
                    _ => None,
                },
                _ => None,
            })
            .collect();
        assert_eq!(sent, [VisualData { is_generated: true, ..chosen }]);
        // A block that is not a set of looks is passed on like any other, as
        // by the original, but changes nothing here.
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::LeaveWardrobe { data: vec![1, 0xAB] }])]);
        assert_eq!(to(&out, 1), [Event::LeaveWardrobe { peer_id: 2, data: vec![1, 0xAB] }]);
        assert_eq!(looks(&s, 2), VisualData { is_generated: true, ..chosen });
        assert_eq!(
            texts(&mut s),
            [
                "INFO peer 2 \"bob\" opened the character editor",
                "INFO peer 2 \"bob\" left the character editor; its character has the looks chosen there",
                "INFO peer 3 \"carol\" finished loading; it is in the world as object 3135: 59 event(s) sent, 3 player(s) in the game",
                "WARN peer 2 \"bob\" left the character editor with 2 byte(s) that are not a character's looks: 01ab",
            ]
        );
    }

    #[test]
    fn a_player_still_loading_is_listed_but_not_in_the_world() {
        let cfg = ServerConfig::default();
        let mut s = in_world();
        tick(&mut s, &cfg, 1, 42, &[named("alice")]);
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        let out = tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        // Alice has not loaded: she gets nothing, and has no character yet.
        assert!(out.iter().all(|o| o.peer_id == 2));
        let [_, Message::Update(u), Message::ConnectedPlayers(players)] = &out[0].messages[..] else { panic!() };
        let spawned = event_list(u).iter().filter(|e| matches!(e, Event::SpawnPlayer { .. })).count();
        assert_eq!((spawned, players.len()), (1, 2));
        assert!(s.peer(1).unwrap().character().is_none());
    }

    #[test]
    fn trace_names_the_events_of_the_world_by_count() {
        let cfg = ServerConfig::default();
        let mut s = in_world();
        s.trace = true;
        join(&mut s, &cfg, 1, 42);
        s.take_log();
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        let log = texts(&mut s);
        assert_eq!(
            log.last().unwrap(),
            "DEBUG peer 1 \"player\" <- set_network_tick(1), update(tick 2, +0 ms: set_currency, spawn_player, \
             set_time_of_day, spawn_rogue_wave, add_hud_notification, init_tile, set_sleep, reveal_tile), \
             connected_players(1)"
        );
        let items: Vec<PoolItem> =
            [9, 9, 68, 9, 4242].iter().map(|t| PoolItem { type_id: *t, body: Vec::new() }).collect();
        assert_eq!(event_names(&items), "notify_ready_to_spawn x3, init_tile, type 4242");
    }

    /// Definitions of the parts that drive, as the game's files have
    /// them, cut down to what is read: each of one voxel, with its nodes
    /// where the tests' links end.
    pub(crate) fn driving() -> Catalog {
        use sw_core::definition::ComponentDefinition;
        let node = |mode: u32, kind: u32, [x, y, z]: [i32; 3], facing: u32| {
            format!("<logic_node orientation=\"{facing}\" mode=\"{mode}\" type=\"{kind}\"><position x=\"{x}\" y=\"{y}\" z=\"{z}\"/></logic_node>")
        };
        let part = |attributes: &str, more: &str, shafts: &[u32], nodes: &[String]| {
            let faces: String = shafts.iter().map(|f| format!("<surface orientation=\"{f}\" shape=\"3\" trans_type=\"1\"><position/></surface>")).collect();
            let text = format!(
                "<definition {attributes}>{more}<surfaces>{faces}</surfaces><logic_nodes>{}</logic_nodes><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>",
                nodes.concat()
            );
            ComponentDefinition::parse(&text).unwrap()
        };
        let mut catalog = Catalog::empty();
        // A block keeps water out on all six sides.
        let squares: String = (0..6).map(|o| format!("<surface orientation=\"{o}\" shape=\"1\"><position/></surface>")).collect();
        let squares = format!("<buoyancy_surfaces>{squares}</buoyancy_surfaces>");
        catalog.insert("01_block", part("type=\"0\" mass=\"1\"", &squares, &[], &[]));
        catalog.insert("weight", part("type=\"0\" mass=\"20\"", &squares, &[], &[]));
        // Occupied, trigger, look x and y, axis 1 (A / D) and 2 (W / S),
        // hotkey 1.
        let seat = [node(0, 0, [0, 1, 0], 0), node(0, 0, [0, 2, 0], 0), node(0, 1, [0, 3, 0], 0), node(0, 1, [0, 4, 0], 0), node(0, 1, [-1, 0, 0], 0), node(0, 1, [0, 0, 1], 0), node(0, 0, [1, 0, 0], 0)];
        // Each node has a cell of the seat's, not solid but the first.
        let mut seat = part("type=\"1\" mass=\"10\"", "", &[], &seat);
        seat.voxels.extend(seat.nodes.iter().map(|n| sw_core::definition::Voxel { position: n.position, flags: 0, shape: 0 }));
        catalog.insert("seat", seat);
        // A motor with its shaft out of +y, or (for the boat) out of -z.
        let motor = "type=\"31\" mass=\"5\" electric_magnitude=\"1.2\" force_emitter_max_force=\"2\"";
        catalog.insert("motor", part(motor, "", &[2], &[node(1, 2, [0, 0, 0], 2), node(1, 4, [0, 0, 0], 0), node(1, 1, [0, 0, 0], 0)]));
        catalog.insert("motor_aft", part(motor, &squares, &[5], &[node(1, 2, [0, 0, 0], 5), node(1, 4, [0, 0, 0], 0), node(1, 1, [0, 0, 0], 0)]));
        // A battery that weighs nothing, for the motors' electricity.
        let battery = "type=\"31\" mass=\"0\" electric_type=\"2\" electric_charge_capacity=\"1600\"";
        catalog.insert("battery", part(battery, "", &[], &[node(1, 4, [0, 0, 0], 0), node(0, 1, [0, 0, 0], 0)]));
        // A piece of shaft that comes up from below and goes out to both
        // sides.
        catalog.insert("tee", part("type=\"6\" mass=\"1\"", "", &[3, 0, 1], &[]));
        // A ray-cast wheel without suspension: brake, shaft, variable
        // brake, steering.
        let wheel = [node(1, 0, [0, 0, 0], 0), node(1, 2, [0, 0, 0], 3), node(1, 1, [0, 0, 0], 0), node(1, 1, [0, 0, 1], 0)];
        let hub = "<constraint_pos_parent y=\"0.25\"/>";
        catalog.insert("wheel", part("type=\"41\" mass=\"20\" flags=\"8388609\" wheel_radius=\"0.5\" constraint_axis=\"1\"", hub, &[3], &wheel));
        // The game's propeller and rudder.
        let propeller = "type=\"2\" mass=\"3\" flags=\"524291\" force_emitter_max_force=\"20000\" force_emitter_blade_physics_length=\"0.25\" \
                         force_emitter_blade_efficiency=\"0.075\" force_emitter_default_pitch=\"1\"";
        catalog.insert("propeller", part(propeller, "<force_dir y=\"-1\"/>", &[3], &[node(1, 2, [0, 0, 0], 3)]));
        let rudder = "type=\"18\" mass=\"10\" rudder_surface_area=\"13\" dynamic_min_rotation=\"-0.785398\" dynamic_max_rotation=\"0.785398\"";
        catalog.insert("rudder", part(rudder, "<dynamic_rotation_axes y=\"1\"/><dynamic_side_axis x=\"1\"/>", &[], &[node(1, 1, [0, 0, 0], 0), node(1, 4, [0, 0, 0], 0)]));
        catalog
    }

    /// A vehicle's document: components by name, mirroring, rotation
    /// (the plain one when left out), place and settings, and links by
    /// what they carry and the voxels of their ends.
    pub(crate) fn built(components: &[(&str, u8, &str, [i32; 3], &str)], links: &[(u32, [i32; 3], [i32; 3])]) -> String {
        let mut text = String::from("<vehicle><bodies><body><components>");
        for (name, mirror, rotation, [x, y, z], more) in components {
            let rotation = if rotation.is_empty() { "1,0,0,0,1,0,0,0,1" } else { rotation };
            text += &format!("<c d=\"{name}\" t=\"{mirror}\"><o r=\"{rotation}\" {more}><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        }
        text += "</components></body></bodies><logic_node_links>";
        for (kind, [a, b, c], [d, e, f]) in links {
            text += &format!(
                "<logic_node_link type=\"{kind}\"><voxel_pos_0 x=\"{a}\" y=\"{b}\" z=\"{c}\"/><voxel_pos_1 x=\"{d}\" y=\"{e}\" z=\"{f}\"/></logic_node_link>"
            );
        }
        text + "</logic_node_links></vehicle>"
    }

    fn seat_request(type_id: u32, words: &[u32]) -> Request {
        Request::Other { type_id, body: words.iter().flat_map(|w| w.to_le_bytes()).collect() }
    }

    /// What a client sends when its player's keys change: request 100.
    fn keys(bits: u64) -> Message {
        request(2, vec![Request::Other { type_id: 100, body: [bits.to_le_bytes(), [0; 8]].concat() }])
    }

    /// Two axles, each a motor under a piece of shaft with a wheel on
    /// either side - the right one the mirror of the left, neither stating
    /// a rotation, as the game's tractor has them; a deck of weights over
    /// them with a seat on it at (0, 5, 4). The seat's "Axis 2" (W / S) is
    /// the throttle of both motors, its first hotkey - a push button - the
    /// brake of all four wheels.
    fn car() -> Definition {
        let mut parts: Vec<(&str, u8, &str, [i32; 3], &str)> = Vec::new();
        let default = "0,0,1,-1,0,0,0,-1,0";
        for z in [0, 8] {
            parts.extend([("motor", 0, "", [0, 2, z], ""), ("tee", 0, "", [0, 3, z], ""), ("wheel", 0, default, [-1, 3, z], ""), ("wheel", 2, default, [1, 3, z], "")]);
        }
        for x in -2..=2 {
            for z in 0..=8 {
                parts.push(("weight", 0, "", [x, 4, z], ""));
            }
        }
        parts.push(("seat", 0, "", [0, 5, 4], "hotkey_0=\"1\""));
        parts.push(("battery", 0, "", [2, 5, 0], ""));
        let wheels = [[-1, 3, 0], [1, 3, 0], [-1, 3, 8], [1, 3, 8]];
        let mut links = vec![(1, [0, 5, 5], [0, 2, 0]), (1, [0, 5, 5], [0, 2, 8]), (4, [2, 5, 0], [0, 2, 0]), (4, [2, 5, 0], [0, 2, 8])];
        links.extend(wheels.map(|wheel| (0, [1, 5, 4], wheel)));
        Definition::parse(&built(&parts, &links), Some(&mut driving())).unwrap()
    }

    /// A live server's case of 2026-11-21 with the game's world (its
    /// tiles from `SW_GAME_ROM`, under Bullet): a player joins at the
    /// base, fast-travels to the multiplayer base of island 43 (tile
    /// (-8, 11)), spawns a vehicle by the workbench there, sits in its seat
    /// and drives, his client giving his place in the vehicle's body. The
    /// tiles around him stay active and no `remove_tile` names any of
    /// them; the server has him where the vehicle is. Then `setPlayerPos`
    /// and a respawn move him, the host's copy of his character with him.
    #[test]
    fn a_player_at_island_43_who_drives_off_keeps_his_tiles() {
        use sw_core::drive::seat::button;
        use sw_core::space::{with_backend, Backend};
        let Some(rom) = std::env::var("SW_GAME_ROM").ok().map(std::path::PathBuf::from).filter(|r| r.join("data/tiles/island_43_multiplayer_base.xml").is_file()) else {
            println!("session: island 43: no data/tiles/island_43_multiplayer_base.xml under SW_GAME_ROM, skipped");
            return;
        };
        with_backend(Backend::Bullet, || {
            let cfg = ServerConfig::default();
            let mut s = Sessions::new();
            let mut world = crate::world::tests::sample();
            let map = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/world_tiles.txt")).unwrap();
            for line in map.lines() {
                let mut words = line.split_whitespace();
                if let (Some("tile"), Some(x), Some(y), Some(name)) = (words.next(), words.next(), words.next(), words.next()) {
                    let tile = Event::InitTile { x: x.parse().unwrap(), y: y.parse().unwrap(), name: name.as_bytes().to_vec(), flag: false };
                    crate::world::tests::add_recorded(&mut world, tile.to_item().unwrap());
                }
            }
            s.set_world(world);
            s.set_game(Some(&rom), false, 30);
            s.set_physics(Some(rom.clone()));
            tick(&mut s, &cfg, 2, 43, &[named("bob")]);
            tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
            let to = |out: &[Outgoing]| {
                let tiles: Vec<PoolItem> = items_to(out, 2).into_iter().filter(|i| matches!(i.type_id, 69 | 70 | 73)).collect();
                Pool::Items(tiles).events().expect("ported event types")
            };
            let near = |x: i32, y: i32, cx: i32, cy: i32| (x - cx).abs() <= 3 && (y - cy).abs() <= 3;
            let mut told = Vec::new();
            let run = |s: &mut Sessions, msgs: &[Message], told: &mut Vec<Event>| told.extend(to(&tick(s, &cfg, 2, 43, msgs)));
            let at_base = s.world().unwrap().spawn_position();
            for _ in 0..30 {
                let here = Request::SetAuthoritativeTransform { position: at_base, vec_28: at_base, parent_ids: [0, 0] };
                run(&mut s, &[request(2, vec![here])], &mut told);
            }
            // Fast travel to island 43.
            let base = [-8120.0f64, 15.0, 11127.0];
            let travel: Vec<u8> = base.iter().flat_map(|v| v.to_le_bytes()).chain([0]).collect();
            run(&mut s, &[menu(34, travel)], &mut told);
            for _ in 0..70 {
                run(&mut s, &[], &mut told);
            }
            let character = s.peer(2).unwrap().character().unwrap().id as u32;
            assert_eq!(s.physics.as_ref().unwrap().character_position(character), Some(base), "the place relayed is the new one, though his client reports nothing yet");
            // By the workbench (where a live server's drone stood), a
            // metre up.
            let pad = [-8075.6, 16.7, 11131.6];
            let id = s.spawn_vehicle("car", car(), Transform { pos: pad, ..Transform::default() }).unwrap();
            for _ in 0..120 {
                let stood = Request::SetAuthoritativeTransform { position: base, vec_28: base, parent_ids: [0, 0] };
                run(&mut s, &[request(2, vec![stood])], &mut told);
            }
            assert!(s.tiles.as_ref().unwrap().is_active(-8, 11));
            let sit = request(2, vec![seat_request(12, &[character, id, 0, 0, 5, 4])]);
            run(&mut s, &[sit], &mut told);
            told.clear();
            // He drives: his client gives his place in the car's body, and
            // a world place of its own that lags.
            for step in 0..600 {
                let mut asks = vec![Request::Other { type_id: 100, body: [button::UP.to_le_bytes(), [0; 8]].concat() }];
                if step % 5 == 0 {
                    asks.push(Request::SetAuthoritativeTransform { position: [0.0, 1.5, 0.5], vec_28: pad, parent_ids: [id, 0] });
                }
                run(&mut s, &[request(2, asks)], &mut told);
            }
            let car_at = s.world().unwrap().spawned().iter().find(|v| v.id == id).unwrap().transform.pos;
            let view = s.peer(2).unwrap().view.unwrap();
            println!("vehicle car at island 43: went from {pad:?} to {car_at:?}; the player is at {view:?} for the server");
            assert!((0..3).all(|k| (view[k] - car_at[k]).abs() < 5.0), "{view:?} {car_at:?}");
            let (tx, ty) = crate::tiles::tile_of(car_at);
            assert!(s.tiles.as_ref().unwrap().is_active(tx, ty));
            let removed: Vec<&Event> = told.iter().filter(|e| matches!(e, Event::RemoveTile { x, y } if near(*x, *y, tx, ty))).collect();
            assert!(removed.is_empty(), "{removed:?}");
            assert!(!told.iter().any(|e| matches!(e, Event::AddTile { x, y, .. } if near(*x, *y, 0, 0))), "nothing near the origin is wanted");
            // setPlayerPos to the base again: everybody told, the host's copy
            // there at once and out of the seat; his client reports there.
            let now = (s.network_tick() as u64 + 1) * 16;
            s.begin_tick(now, 16);
            assert!(sw_script::addon::Host::set_player_pos(&mut addon::Game { s: &mut s }, 2, base));
            let out = s.end_tick();
            assert_eq!(of_type(&out, 2, 85).len(), 1);
            assert_eq!(s.physics.as_ref().unwrap().character_position(character), Some(base));
            assert!(s.seats.seat_of(character).is_none());
            for _ in 0..70 {
                let stood = Request::SetAuthoritativeTransform { position: base, vec_28: base, parent_ids: [0, 0] };
                run(&mut s, &[request(2, vec![stood])], &mut told);
            }
            assert_eq!(s.physics.as_ref().unwrap().character_position(character), Some(base));
            assert!(s.tiles.as_ref().unwrap().is_active(-8, 11));
            // Respawned: at the place the base's tile marks (`session::
            // respawn`) for the streamer on the next tick, the host's copy
            // there at once; its client, there too, is heard again after
            // the hold-off.
            let home = [-56.565155, 24.946033, -0.520383];
            told.clear();
            run(&mut s, &[request(2, vec![Request::RespawnPlayer])], &mut told);
            assert_eq!(s.physics.as_ref().unwrap().character_position(character), Some(home));
            for _ in 0..100 {
                let there = Request::SetAuthoritativeTransform { position: home, vec_28: home, parent_ids: [0, 0] };
                run(&mut s, &[request(2, vec![there])], &mut told);
            }
            assert_eq!(s.peer(2).unwrap().view, Some(home));
            let copy = s.physics.as_ref().unwrap().character_position(character).unwrap();
            assert!((0..3).all(|k| (copy[k] - home[k]).abs() < 1e-6), "{copy:?}");
            assert!(told.iter().any(|e| matches!(e, Event::AddTile { x: 0, y: 0, .. })));
        });
    }

    /// The oil that runs out of a hull with a hole is on the world's sea, with
    /// what was there before.
    #[test]
    fn the_oil_of_a_holed_hull_goes_onto_the_worlds_sea() {
        let Some(rom) = std::env::var("SW_GAME_ROM").ok().map(std::path::PathBuf::from) else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let (mut s, cfg) = two_in_the_world();
        s.physics = Some(crate::physics::Physics::new(None, Vec::new()));
        s.oil_spill_mut().set([20_000.0, 0.0, 20_000.0], 50.0);
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let definition = crate::vehicle::Definition::parse(&crate::flood_tests::full_of_oil(), Some(&mut catalog)).unwrap();
        // The oil in it stands higher than the sea.
        s.spawn_vehicle("oil", definition, Transform { pos: [500.0, -0.5, 500.0], ..Transform::default() }).unwrap();
        // Loaded by the streamer's next pass.
        for _ in 0..61 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let there = |s: &Sessions| [500.0, 20_000.0].map(|at| s.oil_spill().at([at, 0.0, at]));
        assert_eq!(there(&s), [0.0, 50.0]);
        let logic = s.world.as_mut().unwrap().spawned_mut()[0].logic.as_mut().unwrap();
        logic.damage_mut().contact(0, [2.0, 0.5, 0.0], 80000.0, 0.25, &mut Vec::new());
        assert!(logic.damage().is_breached());
        for _ in 0..60 {
            tick(&mut s, &cfg, 2, 43, &[]);
        }
        let [spilt, before] = there(&s);
        assert!(spilt > 0.0 && before == 50.0, "{spilt} {before}");
    }

    #[test]
    fn a_seated_player_drives_a_car_with_w_and_stops_it_with_the_brake() {
        use sw_core::drive::seat::button;
        use sw_proto::world::BodyMotion;
        let (mut s, cfg) = two_in_the_world();
        let rom = crate::physics::tests::floored("car", 20.0);
        s.physics = Some(crate::physics::Physics::new(Some(rom.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]));
        let definition = car();
        assert_eq!((definition.moving_parts, definition.mass, definition.unweighed.clone()), (4, 1002.0, None));
        let id = s.spawn_vehicle("car", definition, Transform { pos: [0.0, 19.75, 0.0], ..Transform::default() }).unwrap();
        let log = texts(&mut s);
        assert!(log.contains(&"INFO vehicle 1: driven by 1 seat(s), 2 motor(s) and engine(s), 4 wheel(s), 0 propeller(s), 0 rudder(s) and 0 gearbox(es), with 2 torque island(s)".to_owned()), "{log:?}");
        let place = |s: &Sessions| s.world().unwrap().spawned()[0].transform.pos;
        let idle = keys(0);

        // It comes to rest on its wheels: the hubs, 0.75 m above the
        // origin of its grid, 2.5 / 60 m into their tyres of 0.5 m.
        let mut told = 0;
        for _ in 0..300 {
            told += motions(&tick(&mut s, &cfg, 2, 43, &[idle.clone()]), 1).len();
        }
        let rest = place(&s);
        assert!((rest[1] - (20.0 + 0.5 - 2.5 / 60.0 - 0.75)).abs() < 0.01 && rest[2].abs() < 0.05, "{rest:?}");
        // Told while it settled, and no longer: it is at rest, and its
        // drive is not worked out.
        let quiet: usize = (0..60).map(|_| motions(&tick(&mut s, &cfg, 2, 43, &[idle.clone()]), 1).len()).sum();
        assert!(told >= 1 && quiet == 0, "{told} {quiet}");
        assert!(s.world().unwrap().spawned()[0].logic.as_ref().unwrap().drive().is_quiet());

        // Bob sits down - the request names his character and the seat by
        // vehicle, body and voxel - which everybody is told as before.
        let character = s.peer(2).unwrap().character().unwrap().id as u32;
        let sit = request(2, vec![seat_request(12, &[character, id, 0, 0, 5, 4])]);
        let out = tick(&mut s, &cfg, 2, 43, &[sit]);
        assert_eq!(of_type(&out, 1, 20).len(), 1);
        assert!(texts(&mut s).contains(&format!("INFO character {character} sits in seat 0 of vehicle 1")));
        // He holds W: the car gathers way along its +z, and everybody is
        // told where its body is every five ticks.
        tick(&mut s, &cfg, 2, 43, &[keys(button::UP)]);
        let mut told = 0;
        let mut last_told = None;
        for _ in 0..300 {
            let out = tick(&mut s, &cfg, 2, 43, &[keys(button::UP)]);
            for (_, v) in motions(&out, 1) {
                told += 1;
                last_told = Some(v);
            }
        }
        let driven = place(&s);
        let last_told = last_told.unwrap();
        assert_eq!((last_told.vehicle_id, last_told.reference, last_told.bodies()), (id, 0, 1));
        assert!((last_told.place.1[2] - driven[2]).abs() < 3.0, "{last_told:?} {driven:?}");
        // Where the server has its wheels (players are not told of them).
        let last = s.world().unwrap().spawned()[0].last_poses.as_ref().unwrap().motions();
        // Seated, his client gives his place in the car's body (and a world
        // place of its own): the server has him where that body is now
        // (peer +64, sub_1406AC6E0), not at either place as given.
        let on_board = Request::SetAuthoritativeTransform { position: [0.0, 1.5, 0.0], vec_28: [5000.0, 0.0, 5000.0], parent_ids: [id, 0] };
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![on_board])]);
        tick(&mut s, &cfg, 2, 43, &[]);
        let (view, car) = (s.peer(2).unwrap().view.unwrap(), place(&s));
        assert!((0..3).all(|k| (view[k] - car[k]).abs() < 5.0), "{view:?} {car:?}");
        let forward = f64::from(sw_core::drive::wheel::RIM_DIRECTION);
        eprintln!("vehicle car driven by a seated player: {:.1} m in 5 s of W, told {told} time(s)", driven[2] - rest[2]);
        assert!((driven[2] - rest[2]) * forward > 5.0 && driven[0].abs() < 0.5 && (45..=60).contains(&told), "{driven:?} {told}");
        let [BodyMotion::Absolute { position, .. }, wheels @ ..] = &last[..] else { panic!("got {last:?}") };
        assert!((position[2] - driven[2] - 1.0).abs() < 2.0 && (position[1] - rest[1] - 0.977).abs() < 0.05, "{position:?}");
        let centre = s.world().unwrap().spawned()[0].definition.centres[0];
        let expected = [[-0.5, 0.75, 0.0], [0.5, 0.75, 0.0], [-0.5, 0.75, 2.0], [0.5, 0.75, 2.0]].map(|hub: [f32; 3]| [0, 1, 2].map(|i| hub[i] - centre[i]));
        let hubs: Vec<[f32; 3]> = wheels
            .iter()
            .map(|w| match w {
                BodyMotion::Relative { position, .. } => *position,
                _ => panic!("got {w:?}"),
            })
            .collect();
        assert_eq!(hubs.len(), 4);
        // Under Bullet a wheel is told where step B put its ball, from the
        // body's pose before the step (`physics::parts::move_balls`): one
        // tick's motion behind its hub, the same for all four, as the
        // original's are (`read_wheels.md` 1.4).
        let bullet = sw_core::space::backend() == sw_core::space::Backend::Bullet;
        let behind = expected[0][2] - hubs[0][2];
        for (hub, expected) in hubs.iter().zip(expected) {
            if bullet {
                let lag = expected[2] - hub[2];
                assert!((hub[0] - expected[0]).abs() < 1e-3 && (hub[1] - expected[1]).abs() < 0.005, "{hubs:?} {expected:?}");
                assert!(lag * forward as f32 > 0.05 && lag * (forward as f32) < 0.5 && (lag - behind).abs() < 1e-3, "{hubs:?} {expected:?}");
            } else {
                assert!((0..3).all(|i| (hub[i] - expected[i]).abs() < 1e-4), "{hubs:?} {expected:?}");
            }
        }

        // He lets go of W and holds hotkey 1: the wheels stand, the car
        // stops, and stays.
        let brake = 1u64 << button::HOTKEY_SHIFT;
        for _ in 0..240 {
            tick(&mut s, &cfg, 2, 43, &[keys(brake)]);
        }
        let stopped = place(&s);
        for _ in 0..120 {
            tick(&mut s, &cfg, 2, 43, &[keys(brake)]);
        }
        let held = place(&s);
        eprintln!("vehicle car braked by a seated player: stopped {:.1} m on", stopped[2] - driven[2]);
        assert!((stopped[2] - driven[2]) * forward > 0.0 && (stopped[2] - driven[2]).abs() < 40.0, "{driven:?} {stopped:?}");
        assert!((held[2] - stopped[2]).abs() < 0.02 && (held[0] - stopped[0]).abs() < 0.02, "{stopped:?} {held:?}");
        // He gets up: nothing is held any more, and the seat is free.
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![seat_request(13, &[character])])]);
        assert_eq!(of_type(&out, 1, 21).len(), 1);
        assert!(texts(&mut s).contains(&format!("INFO character {character} got up from seat 0 of vehicle 1")));
        assert!(s.seats.sitting().is_empty());
        // The vehicle taken out of the world, nobody sits in it.
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![seat_request(12, &[character, id, 0, 0, 5, 4])])]);
        assert_eq!(s.seats.sitting().len(), 1);
        // Who joins now is told of it by the character's object, which says
        // where it sits, and so is who joins after the driver has left.
        let sits = |out: &[Outgoing], peer: PeerId| -> Vec<Option<(i32, [i32; 3])>> {
            let to = out.iter().find(|o| o.peer_id == peer).unwrap();
            let Some(Message::Update(u)) = to.messages.iter().find(|m| matches!(m, Message::Update(_))) else { panic!("got {:?}", to.messages) };
            let of = |e: Event| match e {
                Event::SpawnPlayer { object_id, data, .. } | Event::AddObject { object_id, data } if object_id == character => Object::decode(&data),
                _ => None,
            };
            let seat = |o: Object| match o.body {
                Body::Character { vitals, .. } => Some(vitals.attach.vehicle_seat).filter(|a| a.is_attached).map(|a| (a.vehicle_id, a.voxel_position)),
                _ => panic!("no character"),
            };
            event_list(u).into_iter().filter_map(of).map(seat).collect()
        };
        let place = Some((id as i32, [0, 5, 4]));
        tick(&mut s, &cfg, 3, 44, &[named("carol")]);
        assert_eq!(sits(&tick(&mut s, &cfg, 3, 44, &[Message::SetLoaded]), 3), [place]);
        tick(&mut s, &cfg, 2, 43, &[Message::Disconnect]);
        tick(&mut s, &cfg, 4, 45, &[named("dave")]);
        assert_eq!(sits(&tick(&mut s, &cfg, 4, 45, &[Message::SetLoaded]), 4), [place]);
        assert!(s.despawn_vehicle(id) && s.seats.sitting().is_empty());
        std::fs::remove_dir_all(&rom).unwrap();
    }

    #[test]
    fn a_direction_is_turned_round_for_every_vehicle() {
        use sw_core::drive::{propeller::THRUST_DIRECTION, wheel::RIM_DIRECTION};
        let (mut s, cfg) = two_in_the_world();
        let text = built(&[("wheel", 0, "0,0,1,-1,0,0,0,-1,0", [0, 0, 0], ""), ("propeller", 0, "", [5, 0, 0], ""), ("rudder", 0, "", [9, 0, 0], "")], &[]);
        let spawn = |s: &mut Sessions| s.spawn_vehicle("parts", Definition::parse(&text, Some(&mut driving())).unwrap(), Transform::default()).unwrap();
        spawn(&mut s);
        assert!(s.flip("drive").starts_with("drive is turned round: drive "));
        assert!(s.flip("thrust").starts_with("thrust is turned round"));
        assert_eq!(s.flip("nose"), "there is no direction \"nose\"; there are: drive, steer, thrust, rudder");
        // The vehicle that was there, and one that comes after.
        spawn(&mut s);
        for vehicle in s.world().unwrap().spawned() {
            let drive = vehicle.logic.as_ref().unwrap().drive();
            assert_eq!((drive.wheels[0].params.rim, drive.wheels[0].params.steer), (-RIM_DIRECTION, sw_core::drive::wheel::STEER_DIRECTION));
            assert_eq!(drive.propellers[0].params.direction[1], THRUST_DIRECTION);
            assert_eq!(drive.rudders[0].params.turn, sw_core::drive::rudder::TURN_DIRECTION);
        }
        // By chat it is for admins; neither of these two is one.
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::SendChatMessage { text: b"?flip steer".to_vec() }])]);
        let answer: Vec<Event> = Pool::Items(items_to(&out, 2)).events().unwrap();
        assert_eq!(answer, [Event::ChatMessage { text: b"?flip is for admins".to_vec(), sender: b"[Server]".to_vec() }]);
    }

    #[test]
    fn a_seated_player_drives_and_steers_a_boat() {
        use sw_core::drive::seat::button;
        let (mut s, cfg) = two_in_the_world();
        // No game files: the sea and its floor. The sea flat: the least
        // breeze's waves (about a metre from trough to crest) swing a boat
        // of 4 m about and off a straight course; what is tested here is
        // the seat, the motor, the propeller and the rudder.
        s.set_physics(None);
        s.physics.as_mut().unwrap().flat_sea();
        // A closed box of 2.25 x 1 x 4 m; in its stern wall a motor whose
        // shaft comes out aft to a propeller, a rudder under the stern,
        // a seat on deck. "Axis 2" is the throttle, "Axis 1" the rudder.
        let mut parts: Vec<(&str, u8, &str, [i32; 3], &str)> = Vec::new();
        for x in 0..=8 {
            for y in 0..=3 {
                for z in 0..=15 {
                    let wall = x == 0 || x == 8 || y == 0 || y == 3 || z == 0 || z == 15;
                    if wall && [x, y, z] != [4, 0, 0] {
                        parts.push(("01_block", 0, "", [x, y, z], ""));
                    }
                }
            }
        }
        parts.extend([
            ("motor_aft", 0, "", [4, 0, 0], ""),
            ("propeller", 0, "1,0,0,0,0,-1,0,1,0", [4, 0, -1], ""),
            ("rudder", 0, "", [4, -2, -2], ""),
            ("seat", 0, "", [4, 4, 8], ""),
            ("battery", 0, "", [6, 4, 8], ""),
        ]);
        let links = [(1, [4, 4, 9], [4, 0, 0]), (1, [3, 4, 8], [4, -2, -2]), (4, [6, 4, 8], [4, 0, 0]), (4, [6, 4, 8], [4, -2, -2])];
        let mut definition = Definition::parse(&built(&parts, &links), Some(&mut driving())).unwrap();
        assert!(definition.hull.is_some(), "{:?}", definition.unweighed);
        // As a vehicle whose state cannot be laid out, which clients are
        // told nothing of: it drives all the same.
        definition.state = None;
        let id = s.spawn_vehicle("boat", definition, Transform { pos: [0.0, 0.3, 0.0], ..Transform::default() }).unwrap();
        let log = texts(&mut s);
        assert!(log.contains(&"INFO vehicle 1: driven by 1 seat(s), 1 motor(s) and engine(s), 0 wheel(s), 1 propeller(s), 1 rudder(s) and 0 gearbox(es), with 1 torque island(s)".to_owned()), "{log:?}");
        let place = |s: &Sessions| s.world().unwrap().spawned()[0].transform;
        for _ in 0..600 {
            tick(&mut s, &cfg, 2, 43, &[keys(0)]);
        }
        let rest = place(&s);
        let character = s.peer(2).unwrap().character().unwrap().id as u32;
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![seat_request(12, &[character, id, 0, 4, 4, 8])])]);
        // W: it gathers way toward its bow, and everybody is told.
        let mut told = 0;
        for _ in 0..600 {
            told += motions(&tick(&mut s, &cfg, 2, 43, &[keys(button::UP)]), 1).len();
        }
        let driven = place(&s);
        let forward = f64::from(sw_core::drive::propeller::THRUST_DIRECTION);
        eprintln!("boat driven by a seated player: {:.1} m in 10 s of W, {:.2} m aside, told {told} time(s)", driven.pos[2] - rest.pos[2], driven.pos[0] - rest.pos[0]);
        assert!((driven.pos[2] - rest.pos[2]) * forward > 10.0 && (driven.pos[0] - rest.pos[0]).abs() < 1.0 && told > 100, "{rest:?} {driven:?}");
        // W and D: the rudder goes over and the boat comes round - its bow
        // toward -x for a positive rudder (as the directions are taken).
        for _ in 0..90 {
            tick(&mut s, &cfg, 2, 43, &[keys(button::UP | button::RIGHT)]);
        }
        let turned = place(&s);
        let heading = |t: &Transform| {
            let [x, y, z, w] = t.rot.map(f64::from);
            (2.0 * (x * z + y * w)).atan2(1.0 - 2.0 * (x * x + y * y)).to_degrees()
        };
        let toward = -f64::from(sw_core::drive::rudder::TURN_DIRECTION) * forward;
        eprintln!("boat steered by a seated player: heading {:.1} deg, then {:.1} deg after 1.5 s of D", heading(&driven), heading(&turned));
        assert!(heading(&driven).abs() < 3.0 && heading(&turned) * toward > 5.0, "{driven:?} {turned:?}");
        // Let go: it loses its way in the water and comes to rest, and
        // the telling stops. With the forces on the hull's faces
        // (`sw_core::skin`) nothing but the water's damping holds a boat
        // that is barely moving (the faces' forces go with the speed's
        // square and the share of the face turned to the motion): it
        // coasts down by about a tenth of its speed a second, from 13 m/s
        // to 0.13 m/s in half a minute, and is at rest after some 100 s.
        // (The sea of a running server is never flat, and nothing rests on
        // it.)
        for _ in 0..6000 {
            tick(&mut s, &cfg, 2, 43, &[keys(0)]);
        }
        let quiet: usize = (0..120).map(|_| motions(&tick(&mut s, &cfg, 2, 43, &[keys(0)]), 1).len()).sum();
        let drifted = place(&s);
        let later = { tick(&mut s, &cfg, 2, 43, &[keys(0)]); place(&s) };
        eprintln!("boat let go: told {quiet} time(s) in two seconds 100 s later");
        assert!(drifted == later && quiet == 0, "{quiet} {drifted:?} {later:?}");
    }

    /// Message 18 as the original sends it, to two players at different
    /// distances (`crate::motion`): each on his own, the near one every 5
    /// ticks, the far one as his distance asks; a vehicle at rest once more
    /// and then hardly ever; a player who asks for the state told it again
    /// at once, behind the update with the answer.
    #[test]
    fn two_players_are_told_of_a_moving_vehicle_each_as_far_as_he_is() {
        let (mut s, cfg) = two_in_the_world();
        let stand = |peer: PeerId, at: [f64; 3]| request(peer, vec![Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] }]);
        // Alice beside where it will be, Bob 600 m off; their places are
        // taken at the top of the next tick.
        tick(&mut s, &cfg, 1, 42, &[stand(1, [3.0, 1.0, 0.0])]);
        tick(&mut s, &cfg, 2, 43, &[stand(2, [0.0, 1.0, 600.0])]);
        tick(&mut s, &cfg, 2, 43, &[]);
        let id = s.spawn_vehicle("small", Definition::parse(crate::vehicle::tests::SMALL, None).unwrap(), Transform { pos: [0.0, 1.0, 0.0], ..Transform::default() }).unwrap();
        s.stream_now();
        let told = |out: &[Outgoing], peer: PeerId, now: u32| -> Vec<(u32, u16, bool)> {
            motions(out, peer).into_iter().map(|(at, v)| { assert_eq!((at, v.vehicle_id), (now, id)); (now, v.interval, v.resting) }).collect()
        };
        // At rest: each told once, and once more that it rests.
        let (mut near, mut far) = (Vec::new(), Vec::new());
        for _ in 0..80 {
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            let now = s.network_tick();
            near.extend(told(&out, 1, now));
            far.extend(told(&out, 2, now));
        }
        let first = near[0].0;
        assert_eq!(near, [(first, 5, false), (first + 5, 5, true)]);
        // 600 m, less the 0.3 m a moving one's box is grown by:
        // (600 - 100) / 10 + 5.
        assert_eq!(far.len(), 2, "{far:?}");
        assert!(far[0].0 == first && (54..=55).contains(&far[0].1) && far[1].2, "{far:?}");
        // It moves, 10 cm a tick along x: Alice is told every 5 ticks, Bob
        // every 55 or so.
        let (mut near, mut far) = (Vec::new(), Vec::new());
        for k in 1..=200 {
            s.world.as_mut().unwrap().spawned_mut()[0].transform.pos = [0.1 * f64::from(k), 1.0, 0.0];
            let out = tick(&mut s, &cfg, 1, 42, &[]);
            let now = s.network_tick();
            near.extend(told(&out, 1, now));
            far.extend(told(&out, 2, now));
        }
        assert!(near.len() >= 38 && near.iter().all(|t| (t.1, t.2) == (5, false)) && near.windows(2).all(|w| w[1].0 - w[0].0 == 5), "{near:?}");
        assert!((3..=5).contains(&far.len()) && far.iter().all(|t| (54..=55).contains(&t.1) && !t.2), "{far:?}");
        // Bob asks for its state: he is told where it is at once, behind the
        // answer.
        let out = tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::GetVehicleState { vehicle_id: id }])]);
        let names: Vec<&str> = Pool::Items(items_to(&out, 2)).events().unwrap().iter().map(Event::name).collect();
        assert!(names.contains(&"sync_vehicle_physics"), "{names:?}");
        assert_eq!(motions(&out, 2).len(), 1);
        let to_bob = &out.iter().find(|o| o.peer_id == 2).unwrap().messages;
        assert!(matches!(to_bob[..], [Message::Update(_), Message::TransformStream(_)]), "{to_bob:?}");
    }
}

/// `SW_RADAR_DETECTOR_EVENTS` is not "0": the radars' reports go to the
/// players as event 148.
fn radar_detector_events() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("SW_RADAR_DETECTOR_EVENTS").map_or(true, |v| v != "0"))
}
