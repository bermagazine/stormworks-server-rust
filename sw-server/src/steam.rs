//! Steam backend (feature `steam`).
//!
//! Does what the original's `main` does with the Steamworks SDK: registers an
//! anonymous dedicated game server, accepts every incoming Networking Messages
//! session, and validates players' auth tickets. The game's own connection
//! protocol on top of those messages lives in `sw-net`.
//!
//! Runtime requirements on the machine: the Steamworks library next to the
//! executable (`libsteam_api.so` / `steam_api64.dll`) and a Steam client
//! library the SDK can load (`steamclient.so`, which SteamCMD installs).

use std::net::Ipv4Addr;
use std::sync::{Arc, Mutex};

use steamworks::networking_types::{NetworkingConnectionState, NetworkingIdentity, SendFlags};
use steamworks::{
    CallbackHandle, Server, ServerMode, SteamError, SteamId, SteamServerConnectFailure,
    SteamServersConnected, SteamServersDisconnected, ValidateAuthTicketResponse,
};
use sw_net::{Incoming, Link, SendOutcome, SessionState};

use crate::config::ServerConfig;
use crate::handshake::TicketVerifier;
use crate::platform;

/// The original reads up to 64 messages per call.
const RECEIVE_BATCH: usize = 64;

pub struct Steam {
    server: Server,
    // Dropping these would unregister the callbacks / shut the API down.
    _client: steamworks::Client,
    _callbacks: Vec<CallbackHandle>,
    /// Set once Steam confirms the anonymous logon.
    logged_on: Arc<Mutex<bool>>,
    /// Accounts whose auth session Steam ended, with Steam's reason (ticket
    /// cancelled because the game closed, logged in elsewhere, no licence,
    /// ...). Filled by the callback, drained by `frame`.
    revoked: Arc<Mutex<Vec<(u64, String)>>>,
    frames: u64,
    passes: crate::tick::Passes,
    last_players: usize,
}

impl Steam {
    /// Starts the game server.
    ///
    /// `advertise` controls whether it is listed in the public server browser;
    /// the original always lists itself.
    pub fn init(cfg: &ServerConfig, bind_ip: Ipv4Addr, advertise: bool) -> Result<Steam, String> {
        // The SDK takes the app id from steam_appid.txt or these variables.
        for var in ["SteamAppId", "SteamGameId"] {
            if std::env::var_os(var).is_none() {
                std::env::set_var(var, platform::APP_ID.to_string());
            }
        }
        let (server, client) = Server::init(
            bind_ip,
            cfg.port as u16,
            platform::query_port(cfg),
            ServerMode::Authentication,
            platform::SERVER_VERSION,
        )
        .map_err(|e| e.to_string())?;

        // Same calls, same order as the original.
        server.set_mod_dir(platform::PRODUCT);
        server.set_product(platform::PRODUCT);
        server.set_server_name(&cfg.name);
        server.set_game_description(platform::PRODUCT);
        server.set_max_players(cfg.max_players);
        server.set_dedicated_server(true);
        server.set_game_tags(&platform::game_tags(cfg, 0, false));
        server.log_on_anonymous();

        // `mm_network_object_host::on_callback_session_request` accepts
        // unconditionally; admission is decided later, at the handshake.
        server.networking_messages().session_request_callback(|request| {
            request.accept();
        });
        set_send_rate();

        let revoked = Arc::new(Mutex::new(Vec::new()));
        let sink = revoked.clone();
        let logged_on = Arc::new(Mutex::new(false));
        let (on, off) = (logged_on.clone(), logged_on.clone());
        // The original registers the same three connection callbacks (ids
        // 101, 102, 103) plus the auth-ticket response.
        let callbacks = vec![
            server.register_callback(move |r: ValidateAuthTicketResponse| {
                if let Err(why) = r.response {
                    sink.lock().unwrap().push((r.steam_id.raw(), format!("{why:?}")));
                }
            }),
            server.register_callback(move |_: SteamServersConnected| {
                *on.lock().unwrap() = true;
                crate::log_info!("steam: connected to Steam servers");
            }),
            server.register_callback(move |f: SteamServerConnectFailure| {
                crate::log_warn!(
                    "steam: connection to Steam failed: {}{}",
                    f.reason,
                    if f.still_retrying { " (retrying)" } else { "" }
                );
            }),
            server.register_callback(move |d: SteamServersDisconnected| {
                *off.lock().unwrap() = false;
                crate::log_warn!("steam: disconnected from Steam servers: {}", d.reason);
            }),
        ];

        server.set_advertise_server_active(advertise);

        Ok(Steam {
            server,
            _client: client,
            _callbacks: callbacks,
            logged_on,
            revoked,
            frames: 0,
            passes: Default::default(),
            last_players: usize::MAX,
        })
    }

    /// Whether Steam has confirmed the logon (it happens asynchronously, a
    /// moment after `init`).
    pub fn logged_on(&self) -> bool {
        *self.logged_on.lock().unwrap()
    }

    /// SteamID of this server; only meaningful once [`logged_on`](Self::logged_on).
    pub fn server_steam_id(&self) -> u64 {
        self.server.steam_id().raw()
    }

    pub fn link(&self) -> SteamLink {
        SteamLink { server: self.server.clone() }
    }

    pub fn verifier(&self) -> SteamVerifier {
        SteamVerifier { server: self.server.clone() }
    }

    /// Per-iteration work: dispatch callbacks and refresh what the server
    /// browser shows. Returns accounts whose auth session Steam ended, with
    /// Steam's reason; they must be disconnected.
    ///
    /// The original pushes the browser fields every iteration; here they are
    /// pushed when the player count changes and otherwise once a second.
    pub fn frame(&mut self, cfg: &ServerConfig, players: usize, now_ms: u32) -> Vec<(u64, String)> {
        self.server.run_callbacks();
        self.passes.pass(now_ms);
        if players != self.last_players || self.frames % 64 == 0 {
            self.last_players = players;
            self.server.set_map_name(platform::map_name(cfg));
            self.server.set_password_protected(platform::password_protected(cfg));
            self.server.set_server_name(&cfg.name);
            self.server.set_game_description(platform::PRODUCT);
            self.server.set_max_players(cfg.max_players);
            // The original reports its players through the bot count.
            self.server.set_bot_player_count(players as i32);
        }
        self.frames += 1;
        // The TPS the server list shows.
        if self.frames % platform::TAGS_EVERY == 0 {
            self.server.set_game_tags(&platform::game_tags(cfg, self.passes.last_second(), false));
        }
        std::mem::take(&mut *self.revoked.lock().unwrap())
    }
}

fn identity(account: u64) -> NetworkingIdentity {
    NetworkingIdentity::new_steam_id(SteamId::from_raw(account))
}

pub struct SteamLink {
    server: Server,
}

impl Link for SteamLink {
    fn send(&mut self, account: u64, channel: u32, no_nagle: bool, data: &[u8]) -> SendOutcome {
        // Original: flags 9 (reliable | no-nagle) on the control channel and
        // data channel 0, 8 (reliable) on data channels 1..=7.
        let flags = if no_nagle { SendFlags::RELIABLE_NO_NAGLE } else { SendFlags::RELIABLE };
        match self.server.networking_messages().send_message_to_user(identity(account), flags, data, channel) {
            Ok(()) => SendOutcome::Sent,
            Err(SteamError::LimitExceeded) => SendOutcome::Busy,
            Err(_) => SendOutcome::Failed,
        }
    }

    fn receive(&mut self, channel: u32, out: &mut Vec<Incoming>) {
        let messages = self.server.networking_messages();
        loop {
            let batch = messages.receive_messages_on_channel(channel, RECEIVE_BATCH);
            let n = batch.len();
            for m in batch {
                // Only SteamID identities are players; anything else is dropped.
                if let Some(id) = m.identity_peer().steam_id() {
                    out.push(Incoming { account: id.raw(), data: m.data().to_vec() });
                }
            }
            if n < RECEIVE_BATCH {
                break;
            }
        }
    }

    fn close(&mut self, account: u64) {
        close_session(account);
    }

    fn session_state(&mut self, account: u64) -> SessionState {
        let (state, _info, realtime) =
            self.server.networking_messages().get_session_connection_info(&identity(account));
        match state {
            NetworkingConnectionState::ClosedByPeer | NetworkingConnectionState::ProblemDetectedLocally => {
                SessionState::Dead
            }
            NetworkingConnectionState::Connected => {
                SessionState::Alive { ping_ms: realtime.map(|r| r.ping()).filter(|p| *p > 0) }
            }
            _ => SessionState::Alive { ping_ms: None },
        }
    }
}

/// How fast Steam may send to a client, bytes a second (not the original's:
/// it sets nothing, so Steam's default of about 256 KB/s holds, and a big
/// ship's 1.4 MB of data takes the client ~5.5 s to receive). Steam adapts the
/// rate to the connection between these two. `SW_SEND_RATE_MIN` /
/// `SW_SEND_RATE_MAX` (bytes a second) change them.
pub const SEND_RATE_MIN: i32 = 512 * 1024;
pub const SEND_RATE_MAX: i32 = 8 * 1024 * 1024;

fn rate_from_env(var: &str, default: i32) -> i32 {
    std::env::var(var).ok().and_then(|v| v.parse::<i32>().ok()).filter(|v| *v > 0).unwrap_or(default)
}

/// Steam's global send-rate limits (`k_ESteamNetworkingConfig_SendRateMin` /
/// `SendRateMax`), for every connection of the process.
fn set_send_rate() {
    use steamworks::sys;
    let (min, max) = (rate_from_env("SW_SEND_RATE_MIN", SEND_RATE_MIN), rate_from_env("SW_SEND_RATE_MAX", SEND_RATE_MAX));
    let (min, max) = (min.min(max), max.max(min));
    // SAFETY: plain C calls into the Steamworks flat API on the process-wide
    // networking utils interface, checked for null.
    let ok = unsafe {
        let utils = sys::SteamAPI_SteamNetworkingUtils_SteamAPI_v004();
        !utils.is_null()
            && sys::SteamAPI_ISteamNetworkingUtils_SetGlobalConfigValueInt32(utils, sys::ESteamNetworkingConfigValue::k_ESteamNetworkingConfig_SendRateMin, min)
            && sys::SteamAPI_ISteamNetworkingUtils_SetGlobalConfigValueInt32(utils, sys::ESteamNetworkingConfigValue::k_ESteamNetworkingConfig_SendRateMax, max)
    };
    if ok {
        crate::log_info!("steam: send rate {} to {} KB/s a client", min / 1024, max / 1024);
    } else {
        crate::log_warn!("steam: the send rate could not be set; Steam's default holds");
    }
}

/// `ISteamNetworkingMessages::CloseSessionWithUser`, which the safe wrapper
/// does not expose.
fn close_session(account: u64) {
    use steamworks::sys;
    // SAFETY: plain C calls into the Steamworks flat API. The interface
    // pointer is checked for null (it is null only before the game server is
    // initialized), and the identity is a POD struct filled by the SDK's own
    // setter before use.
    unsafe {
        let messages = sys::SteamAPI_SteamGameServerNetworkingMessages_SteamAPI_v002();
        if messages.is_null() {
            return;
        }
        let mut id: sys::SteamNetworkingIdentity = std::mem::zeroed();
        sys::SteamAPI_SteamNetworkingIdentity_SetSteamID64(&mut id, account);
        sys::SteamAPI_ISteamNetworkingMessages_CloseSessionWithUser(messages, &id);
    }
}

pub struct SteamVerifier {
    server: Server,
}

impl TicketVerifier for SteamVerifier {
    fn verify(&self, ticket: &[u8], account_id: u64) -> bool {
        self.server.begin_authentication_session(SteamId::from_raw(account_id), ticket).is_ok()
    }

    fn end(&self, account_id: u64) {
        self.server.end_authentication_session(SteamId::from_raw(account_id));
    }
}
