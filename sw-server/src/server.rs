//! The server proper: connection layer + sessions, driven once per tick.

use sw_net::{DisconnectReason, Event, Host, Link};

use crate::config::ServerConfig;
use crate::handshake::TicketVerifier;
use crate::log::{Entry, Level, Lines};
use crate::record::Recorder;
use crate::replay::Replay;
use crate::session::{Outgoing, Sessions};
use crate::world::World;

/// Bytes waiting for a client below which it is given more of the mods'
/// files: a connection with 256 MB waiting is closed, as in the original.
const MODS_AHEAD: usize = 4 << 20;

pub struct Server<L: Link, V: TicketVerifier> {
    pub config: ServerConfig,
    link: L,
    verifier: V,
    host: Host,
    sessions: Sessions,
    log: Lines,
    /// Where the packets clients send are written, if anywhere.
    recorder: Option<Recorder>,
    last_tick_ms: Option<u64>,
    /// Ticks run so far.
    pub tick: u64,
    /// Replies that could not be serialized (a bug on our side if non-zero).
    pub encode_errors: u64,
    /// Where the playlists' folders are taken from, once addons run
    /// (`?reload_scripts`), and the configuration's file.
    addons_dir: Option<std::path::PathBuf>,
    config_file: Option<std::path::PathBuf>,
    /// Whether the configuration's lists changed since they were last given
    /// to the thread that writes them, and that thread.
    lists_changed: bool,
    lists_writer: Option<std::thread::JoinHandle<Result<(), String>>>,
    /// The mods of the configuration, and the clients that are being sent
    /// their files.
    mods: Vec<crate::mod_files::Mod>,
    downloads: Vec<(u16, std::sync::mpsc::Receiver<Vec<u8>>)>,
}

/// Puts the lists of `config` into the configuration's file, leaving the
/// rest of it as its owner has it.
fn put_access_lists(config: &ServerConfig, path: &std::path::Path) -> Result<(), String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let new = config.access_lists_into(&text).map_err(|e| e.to_string())?;
    if new == text {
        return Ok(());
    }
    crate::save::write_whole(path, new.as_bytes()).map_err(|e| e.to_string())
}

impl<L: Link, V: TicketVerifier> Server<L, V> {
    pub fn new(config: ServerConfig, link: L, verifier: V) -> Self {
        let mut sessions = Sessions::new();
        sessions.initialize_currency(config.starting_currency);
        sessions.despawn_on_leave = config.despawn_on_leave;
        sessions.no_respawning = !config.respawning;
        sessions.space_dlc = config.dlc_space;
        sessions.arid_dlc = config.dlc_arid;
        sessions.patient = true;
        sessions.weapon_dlc_enabled = config.dlc_weapons;
        sessions.component_mods = config.component_mods;
        Server {
            config,
            link,
            verifier,
            host: Host::default(),
            sessions,
            log: Lines::default(),
            recorder: None,
            last_tick_ms: None,
            tick: 0,
            encode_errors: 0,
            addons_dir: None,
            config_file: None,
            lists_changed: false,
            lists_writer: None,
            mods: Vec::new(),
            downloads: Vec::new(),
        }
    }

    /// Where the configuration's mods are: each path taken from
    /// `server_dir`. Without this clients are sent none of their files.
    pub fn set_mods(&mut self, server_dir: &std::path::Path) {
        self.mods = self.config.mods.iter().map(|path| (server_dir.join(path), path.clone())).collect();
    }

    /// Sends the mods' files to the clients that asked for them
    /// ([`crate::mod_files`]).
    fn send_mod_files(&mut self) {
        for peer_id in self.sessions.take_mod_requests() {
            self.downloads.retain(|d| d.0 != peer_id);
            match crate::mod_files::start(self.mods.clone()) {
                Ok(from) => self.downloads.push((peer_id, from)),
                Err(e) => {
                    self.log.push(Entry::new(Level::Error, format!("peer {peer_id}: no thread to read the mods' files on: {e}")));
                    self.host.send(peer_id, sw_net::CHANNEL_BULK, crate::mod_files::complete());
                }
            }
        }
        let host = &mut self.host;
        self.downloads.retain(|(peer_id, from)| loop {
            match host.queued_bytes(*peer_id) {
                None => return false,
                Some(waiting) if waiting >= MODS_AHEAD => return true,
                Some(_) => {}
            }
            match from.try_recv() {
                Ok(packet) => drop(host.send(*peer_id, sw_net::CHANNEL_BULK, packet)),
                Err(e) => return e == std::sync::mpsc::TryRecvError::Empty,
            }
        });
    }

    pub fn sessions(&self) -> &Sessions {
        &self.sessions
    }

    /// For tests.
    #[cfg(test)]
    pub(crate) fn sessions_mut(&mut self) -> &mut Sessions {
        &mut self.sessions
    }

    pub fn link(&self) -> &L {
        &self.link
    }

    pub fn link_mut(&mut self) -> &mut L {
        &mut self.link
    }

    /// Adds a debug-level description of every non-routine packet to the log.
    pub fn set_trace(&mut self, on: bool) {
        self.sessions.trace = on;
    }

    /// The seasonal flags sent with the game settings; see
    /// [`crate::config::event_flags`]. The tiles are read under them, as
    /// clients read theirs (`sw_core::ground::set_season`); before the
    /// world is set.
    pub fn set_event_flags(&mut self, flags: u32) {
        self.sessions.event_flags = flags;
        sw_core::ground::set_season(flags);
    }

    /// The vehicle files an admin's `?vehicle` command spawns from.
    pub fn set_vehicle_library(&mut self, library: crate::vehicle::Library) {
        self.sessions.set_vehicle_library(library);
    }

    /// Whether a player who comes back starts at the spawn point; see
    /// [`Sessions::spawn_everyone_at_spawn`].
    pub fn spawn_everyone_at_spawn(&mut self, on: bool) {
        self.sessions.spawn_everyone_at_spawn = on;
    }

    /// Sets up the islands the players own and the time of day from the
    /// configuration; see [`Sessions::set_game`]. After the world is set.
    pub fn set_game(&mut self, rom: Option<&std::path::Path>) {
        let day_minutes = (self.config.day_length as u32).clamp(1, 60);
        // The world's menu switches, the configuration's or a save's.
        let settings = self.sessions.world().and_then(|w| w.settings());
        self.sessions.menu_locked = settings.as_ref().map_or(self.config.settings_menu_lock, |s| s.host_lock);
        self.sessions.no_respawning = !settings.as_ref().map_or(self.config.respawning, |s| s.respawning);
        self.sessions.set_game(rom, self.config.unlock_all_islands, day_minutes);
        let c = &self.config;
        if c.override_time || c.override_weather || c.override_wind {
            self.sessions.apply_config_overrides(c.override_time, c.override_weather, c.override_wind);
        }
        self.log.extend(self.sessions.take_log());
    }

    /// Starts the simulation of vehicles; see [`Sessions::set_physics`].
    pub fn set_physics(&mut self, rom: Option<std::path::PathBuf>) {
        self.sessions.set_physics(rom);
        if let Some(rate) = self.config.physics_timestep_rate() {
            self.sessions.fix_physics_rate(rate);
        }
    }

    /// The game's component definitions; see [`Sessions::set_definitions`].
    pub fn set_definitions(&mut self, catalog: sw_core::definition::Catalog) {
        self.sessions.set_definitions(catalog);
    }

    /// Reads the vehicles players spawn from workbenches on threads of
    /// their own; see [`Sessions::prepare_off_tick`]. After the
    /// definitions are set. Should the threads not start, that is done on
    /// the tick, as without.
    pub fn prepare_off_tick(&mut self, threads: usize) {
        let entry = match self.sessions.prepare_off_tick(threads) {
            Ok(()) => Entry::new(Level::Info, format!("spawn: vehicles from workbenches are read on {threads} thread(s) of their own")),
            Err(e) => Entry::new(Level::Warn, format!("spawn: no threads to read vehicles on ({e}): they are read on the tick")),
        };
        self.log.push(entry);
    }

    /// The players' characters worth keeping between runs; see
    /// [`Sessions::characters_to_keep`].
    pub fn characters_to_keep(&self) -> Vec<(u64, sw_proto::Object)> {
        self.sessions.characters_to_keep()
    }

    /// What of the world is worth keeping between runs; see
    /// [`Sessions::world_to_keep`].
    pub fn world_to_keep(&mut self, config_menu: Option<&[u8]>, leave_out: &[u32]) -> Option<crate::save::WorldSave> {
        self.sessions.world_to_keep(config_menu, leave_out)
    }

    /// The addons' `g_savedata` of a saved world, before `load_addons`;
    /// see [`Sessions::set_addon_savedata`].
    pub fn set_addon_savedata(&mut self, saved: Vec<(String, sw_script::savedata::Saved)>) {
        self.sessions.set_addon_savedata(saved);
    }

    /// The addons' part of a saved world, before `load_addons`; see
    /// [`Sessions::set_addon_world`].
    pub fn set_addon_world(&mut self, saved: crate::save::AddonWorld) {
        self.sessions.set_addon_world(saved);
    }

    /// Every running addon's `g_savedata`, for the save.
    pub fn addon_savedata(&self) -> Vec<(String, sw_script::savedata::Saved)> {
        self.sessions.addon_savedata()
    }

    /// Whether the time of day stands, as a save had it. After `set_game`.
    pub fn set_time_stands(&mut self, stands: bool) {
        self.sessions.set_time_stands(stands);
    }

    /// [`Sessions::set_weather_clock`].
    pub fn set_weather_clock(&mut self, elapsed: u32) {
        self.sessions.set_weather_clock(elapsed);
    }

    /// The save asked for since the last call; see
    /// [`Sessions::take_save_request`].
    pub fn take_save_request(&mut self) -> Option<Option<String>> {
        self.sessions.take_save_request()
    }

    /// Puts characters kept from an earlier run into the world; see
    /// [`Sessions::restore_characters`].
    pub fn restore_characters(&mut self, characters: Vec<(u64, sw_proto::Object)>) -> usize {
        self.sessions.restore_characters(characters)
    }

    /// Puts drill rods kept from an earlier run back; see
    /// [`Sessions::restore_rods`].
    pub fn restore_rods(&mut self, rods: &[crate::save::SavedRod]) -> usize {
        self.sessions.restore_rods(rods)
    }

    /// [`Sessions::keep_ropes`].
    pub fn keep_ropes(&mut self, ropes: Option<crate::save::KeptRopes>) {
        self.sessions.keep_ropes(ropes);
    }

    /// Experimental: answer a client's "waiting to spawn" after this delay.
    /// See [`Sessions::ready_to_spawn_after_ms`] for why the default is not to.
    pub fn set_ready_to_spawn_after(&mut self, ms: Option<u64>) {
        self.sessions.ready_to_spawn_after_ms = ms;
    }

    /// Sends every client a recorded session of the original server instead
    /// of generated data. See [`crate::replay`].
    pub fn set_replay(&mut self, replay: Replay) {
        self.sessions.set_replay(replay);
    }

    /// Gives joining clients this world, each as a player of its own. See
    /// [`crate::world`].
    pub fn set_world(&mut self, world: World) {
        self.sessions.set_world(world);
    }

    /// Adds a player that is not a client to the world, for tests with one
    /// game. Does nothing without a world.
    pub fn add_ghost(&mut self, around: Option<[f64; 3]>) {
        self.sessions.add_ghost(around);
    }

    /// Writes what clients send to `recorder`. See [`crate::record`].
    pub fn set_recorder(&mut self, recorder: Recorder) {
        self.recorder = Some(recorder);
    }

    /// Runs `write` on the recorder, if there is one. A recorder that fails
    /// is reported once and dropped: the server goes on without it.
    fn record(&mut self, write: impl FnOnce(&mut Recorder) -> std::io::Result<()>) {
        let Some(recorder) = self.recorder.as_mut() else { return };
        if let Err(e) = write(recorder) {
            self.log.push(Entry::new(Level::Error, format!("recording stopped: {e}")));
            self.recorder = None;
        }
    }

    /// Takes the log entries collected since the last call, oldest first.
    pub fn take_log(&mut self) -> Vec<Entry> {
        self.log.take()
    }

    /// Players that completed the handshake.
    pub fn player_count(&self) -> usize {
        self.sessions.peers().len()
    }

    /// Open connections, including ones still before or in the handshake.
    pub fn connection_count(&self) -> usize {
        self.host.connection_count()
    }

    /// Hands a peer's packets to the connection layer as the original's
    /// `sub_140173170` does: everything of the tick's queue as one packet on
    /// channel 0, then each message of the second queue (`P+240`, the
    /// vehicles' data) as a packet of its own on channel 1.
    fn deliver(&mut self, out: Vec<Outgoing>) {
        for o in out {
            for (channel, packet) in o.packets() {
                match packet {
                    Ok(bytes) => {
                        self.host.send(o.peer_id, channel, bytes);
                    }
                    Err(e) => {
                        self.encode_errors += 1;
                        self.log.push(Entry::new(Level::Error, format!("peer {}: could not serialize a reply: {e}", o.peer_id)));
                    }
                }
            }
            if o.close {
                self.host.kick_after_flush(o.peer_id);
            }
        }
    }

    /// Runs one tick: receive, handle, send. `now_ms` is a monotonic clock.
    pub fn tick(&mut self, now_ms: u64) {
        let delta_ms = self.last_tick_ms.map_or(0, |last| now_ms.saturating_sub(last));
        self.last_tick_ms = Some(now_ms);

        self.host.poll(&mut self.link, now_ms);
        self.log.at(now_ms);
        self.sessions.begin_tick(now_ms, delta_ms.min(100) as u32);
        let out = self.sessions.handle_waiting(&self.config, &self.verifier);
        self.log.extend(self.sessions.take_log());
        self.deliver(out);
        while let Some(event) = self.host.next_event() {
            match event {
                Event::Ping { peer_id, ping_ms } => self.sessions.set_ping(peer_id, ping_ms),
                Event::Connected { peer_id, account } => {
                    self.log.speaks(account);
                    self.log.push(Entry::new(
                        Level::Info,
                        format!("peer {peer_id}: connection opened by account {account}"),
                    ));
                    self.log.silent();
                    self.sessions.connection_opened(peer_id, account);
                }
                Event::Data { peer_id, data } => {
                    let Some(account) = self.host.account(peer_id) else { continue };
                    self.record(|r| r.client_packet(now_ms, peer_id, &data));
                    let out = self.sessions.handle_packet(&self.config, &self.verifier, peer_id, account, &data);
                    self.log.extend(self.sessions.take_log());
                    self.deliver(out);
                }
                Event::Disconnected { peer_id, reason } => {
                    let account = self.sessions.account_of(peer_id);
                    let was_player = self.sessions.connection_closed(peer_id, &self.verifier, reason);
                    self.log.extend(self.sessions.take_log());
                    if !was_player {
                        // Server-initiated closes follow something already
                        // logged (a refusal, a player leaving, a kick).
                        let level = if reason == DisconnectReason::Kicked { Level::Debug } else { Level::Info };
                        account.into_iter().for_each(|account| self.log.speaks(account));
                        self.log.push(Entry::new(level, format!("peer {peer_id}: connection closed ({reason})")));
                        self.log.silent();
                    }
                }
            }
        }
        // Within the tick, so that what the scripts say as they end and
        // start is told.
        if self.sessions.take_reload_request() {
            if let Some(dir) = self.addons_dir.clone() {
                self.sessions.reload_playlists(&self.config, &dir);
            }
        }
        // Simulation step goes here once it is ported.
        let out = self.sessions.end_tick();
        self.log.extend(self.sessions.take_log());
        self.deliver(out);
        self.send_mod_files();
        // What admins' commands and the addons' admin functions did: the
        // configuration's lists changed, in its file too (`sub_1401C06F0`,
        // 1.15.33), and the peers kicked disconnected.
        for change in self.sessions.take_access_changes() {
            self.lists_changed |= self.config.apply_access(change);
        }
        self.write_access_lists();
        for peer_id in self.sessions.take_kicks() {
            self.host.kick(&mut self.link, peer_id, now_ms);
        }
        // Hand this tick's packets to the platform right away.
        self.host.update(&mut self.link, now_ms);
        self.record(Recorder::flush);
        self.tick += 1;
    }

    /// Disconnects whoever is connected from `account` (for example when the
    /// platform revokes its auth session).
    pub fn kick_account(&mut self, account: u64, now_ms: u64) {
        if let Some(peer_id) = self.host.peer_of(account) {
            self.host.kick(&mut self.link, peer_id, now_ms);
        }
    }

    /// Runs the `script.lua` of the configuration's playlists, each folder
    /// taken from `server_dir`; see [`Sessions::load_playlists`]. Returns
    /// how many addons there are.
    pub fn load_addons(&mut self, server_dir: &std::path::Path) -> usize {
        self.addons_dir = Some(server_dir.to_owned());
        let count = self.sessions.load_playlists(&self.config, server_dir);
        self.log.extend(self.sessions.take_log());
        count
    }

    /// The configuration's file, for the lists an admin changes.
    pub fn set_config_file(&mut self, path: std::path::PathBuf) {
        self.config_file = Some(path);
    }

    /// Has the lists of admins, authorised and banned accounts written into
    /// the configuration's file when they changed: on a thread of its own,
    /// not to hold the tick up for the disk, one writing after the other.
    fn write_access_lists(&mut self) {
        if self.lists_writer.as_ref().is_some_and(|w| w.is_finished()) {
            self.lists_written();
        }
        if !self.lists_changed || self.lists_writer.is_some() {
            return;
        }
        self.lists_changed = false;
        if let Some(path) = self.config_file.clone() {
            let config = self.config.clone();
            self.lists_writer = Some(std::thread::spawn(move || put_access_lists(&config, &path)));
        }
    }

    /// Waits for the writing of the lists that is going on, if any.
    fn lists_written(&mut self) {
        let Some(writer) = self.lists_writer.take() else { return };
        if let Err(e) = writer.join().unwrap_or_else(|_| Err("the writing thread failed".into())) {
            let path = self.config_file.as_ref().map_or_else(String::new, |p| p.display().to_string());
            self.log.push(Entry::new(Level::Error, format!("access: {path}: {e}; the change lasts until the server stops")));
        }
    }

    /// Waits until the lists are in the configuration's file, before the
    /// process ends.
    pub fn finish_access_lists(&mut self) {
        while self.lists_changed || self.lists_writer.is_some() {
            self.lists_written();
            self.write_access_lists();
        }
    }

    /// Tells every client the server is going away.
    pub fn shutdown(&mut self, now_ms: u64) {
        self.sessions.stop_addons();
        self.log.extend(self.sessions.take_log());
        self.host.kick_all(&mut self.link, now_ms);
    }

    /// How long the tick that just ended ran over its time: the physics
    /// paces itself by it (`crate::physics::Physics::paced`).
    pub fn paced(&mut self, over: std::time::Duration) {
        self.sessions.paced(over);
    }

    /// One-line summary for the periodic status entry.
    pub fn status(&self) -> String {
        let c = self.sessions.counters;
        let mut s = format!(
            "{} player(s), {} connection(s), tick {}",
            self.player_count(),
            self.connection_count(),
            self.tick
        );
        let problems = [
            ("malformed packets", c.malformed_packets),
            ("unknown requests", c.unknown_requests),
            ("unhandled requests", c.unhandled_requests),
            ("unhandled messages", c.unhandled_messages),
            ("messages before handshake", c.unauthenticated_messages),
            ("serialize errors", self.encode_errors),
        ];
        for (name, n) in problems {
            if n > 0 {
                s.push_str(&format!(", {name}: {n}"));
            }
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::handshake::tests::good_handshake;
    use std::cell::RefCell;
    use std::rc::Rc;
    use sw_net::memory::MemoryLink;
    use sw_net::{control, CONTROL_CHANNEL};
    use sw_proto::{ClientRequest, Event as GameEvent, FailReason, Message, Request, Requests};

    const ALICE: u64 = 76561198000000001;
    const BOB: u64 = 76561198000000002;

    /// Accepts every ticket and records which auth sessions were ended.
    #[derive(Clone, Default)]
    struct Recorder {
        ended: Rc<RefCell<Vec<u64>>>,
    }

    impl TicketVerifier for Recorder {
        fn verify(&self, _: &[u8], _: u64) -> bool {
            true
        }
        fn end(&self, account_id: u64) {
            self.ended.borrow_mut().push(account_id);
        }
    }

    fn server() -> (Server<MemoryLink, Recorder>, Recorder) {
        let rec = Recorder::default();
        (Server::new(ServerConfig::default(), MemoryLink::new(), rec.clone()), rec)
    }

    fn handshake_packet(version: &str) -> Vec<u8> {
        let mut hs = good_handshake();
        hs.version = version.as_bytes().to_vec();
        sw_proto::encode(&[Message::Handshake(hs)]).unwrap()
    }

    fn send(s: &mut Server<MemoryLink, Recorder>, account: u64, messages: &[Message]) {
        let bytes = sw_proto::encode(messages).unwrap();
        s.link_mut().deliver_buffer(account, 0, &bytes);
    }

    /// What `account` received: control bytes and decoded messages.
    fn received(s: &mut Server<MemoryLink, Recorder>, account: u64) -> (Vec<u8>, Vec<Message>) {
        let (control, buffers) = s.link_mut().take_received_by(account);
        let messages = buffers
            .iter()
            .flat_map(|b| {
                let d = sw_proto::decode(b);
                assert!(d.is_clean(), "server sent something its own decoder rejects");
                d.messages
            })
            .collect();
        (control, messages)
    }

    fn log_lines(s: &mut Server<MemoryLink, Recorder>) -> Vec<String> {
        s.take_log().into_iter().map(|e| format!("{} {}", e.level, e.text)).collect()
    }

    /// A menu locked, or respawning turned off, by players holds after a
    /// restart, whatever the configuration started with.
    #[test]
    fn the_menus_lock_and_respawning_are_the_worlds() {
        for on in [false, true] {
            let (mut s, _) = server();
            let mut settings = s.config.game_settings(0);
            (settings.host_lock, settings.respawning) = (on, on);
            let mut world = crate::world::tests::sample();
            world.set_settings(&settings).unwrap();
            s.set_world(world);
            s.set_game(None);
            assert_eq!((s.sessions.menu_locked, s.sessions.no_respawning), (on, !on));
        }
    }

    /// The lists an admin changes are in the file once their writing is
    /// waited for; what changes nothing writes nothing.
    #[test]
    fn the_access_lists_are_written_when_they_change() {
        use crate::session::AccessChange::AddAdmin;
        let dir = std::env::temp_dir().join(format!("sw-access-{}", std::process::id()));
        // In the way of any writing once it is there.
        let in_the_way = dir.join("server_config.xml.new");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("server_config.xml");
        std::fs::write(&path, "<server_data port=\"1\"><admins/></server_data>").unwrap();
        let (mut s, _) = server();
        s.set_config_file(path.clone());
        s.lists_changed = s.config.apply_access(AddAdmin(9));
        s.tick(0);
        s.finish_access_lists();
        assert_eq!(ServerConfig::from_xml(&std::fs::read_to_string(&path).unwrap()).unwrap().admins, [9]);

        std::fs::create_dir_all(&in_the_way).unwrap();
        s.lists_changed = s.config.apply_access(AddAdmin(9));
        s.tick(16);
        assert!(s.lists_writer.is_none());
        s.lists_changed = true;
        s.finish_access_lists();
        assert_eq!(log_lines(&mut s), Vec::<String>::new(), "the text is the same: not written");
        s.lists_changed = s.config.apply_access(AddAdmin(10));
        s.finish_access_lists();
        assert_eq!(log_lines(&mut s).len(), 1, "no writing past what is in the way");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A client of a server with mods is told so and gets their files, each
    /// once and in the list's order, while it loads (v1.15.33
    /// `sub_1406EB230` cases 1 and 15).
    #[test]
    fn a_client_downloads_the_mods_files_once() {
        let root = std::env::temp_dir().join(format!("sw-mod-files-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let long: Vec<u8> = (0..3_000_000u32).map(|n| (n.wrapping_mul(2_654_435_761) >> 24) as u8).collect();
        for (at, data) in [("a/mod.xml", &b"<mod/>"[..]), ("a/data/tiles/t.xml", b"<definition/>"), ("a/empty.txt", b""), ("a/notes.md", b"no"), ("b/x.mesh", &long)] {
            let path = root.join(at);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, data).unwrap();
        }
        let (mut s, _) = server();
        s.config.mods = vec!["a".into(), "gone".into(), "b".into()];
        s.set_mods(&root);
        s.link_mut().deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
        s.tick(0);
        let ask = Message::RequestModFileDownload { index: 0, flag_14: false };
        s.link_mut().deliver_buffer(ALICE, 0, &handshake_packet("v1.15.33"));
        send(&mut s, ALICE, &[ask.clone(), ask.clone()]);
        let mut got = Vec::new();
        // The files are packed on a thread of their own: slowly on a busy PC.
        let (began, mut n) = (std::time::Instant::now(), 0);
        while !got.contains(&Message::DownloadsComplete) && began.elapsed().as_secs() < 60 {
            n = 499.min(n + 1);
            s.tick(n * 16);
            got.extend(received(&mut s, ALICE).1);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let Message::ServerHandshake(reply) = &got[0] else { panic!("{:?}", got[0]) };
        assert!(reply.has_mods);
        let files: Vec<(&str, &str, Vec<u8>)> = got
            .iter()
            .filter_map(|m| if let Message::ModFileDownload(f) = m { Some(f) } else { None })
            .map(|f| (std::str::from_utf8(&f.name).unwrap(), std::str::from_utf8(&f.str_20).unwrap(), sw_proto::pack::unpack(&f.data).unwrap()))
            .collect();
        assert_eq!(files.iter().map(|f| (f.0, f.1, f.2.len())).collect::<Vec<_>>(), [("0", "/data/tiles/t.xml", 13), ("0", "/mod.xml", 6), ("2", "/x.mesh", 3_000_000)]);
        assert!(files[2].2 == long && files[1].2 == b"<mod/>");
        assert_eq!(got.last(), Some(&Message::DownloadsComplete));
        send(&mut s, ALICE, &[ask]);
        for n in 500..510 {
            s.tick(n * 16);
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        assert!(!received(&mut s, ALICE).1.iter().any(|m| matches!(m, Message::ModFileDownload(_) | Message::DownloadsComplete)));
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn a_client_joins_loads_asks_to_spawn_and_leaves() {
        let (mut s, rec) = server();
        s.set_ready_to_spawn_after(Some(0));

        s.link_mut().deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
        s.tick(0);
        assert_eq!(received(&mut s, ALICE), (vec![control::ACCEPT], vec![]));
        assert_eq!((s.connection_count(), s.player_count()), (1, 0));

        s.link_mut().deliver_buffer(ALICE, 0, &handshake_packet("v1.15.33"));
        s.tick(16);
        let (_, messages) = received(&mut s, ALICE);
        let [Message::ServerHandshake(reply)] = &messages[..] else { panic!("got {messages:?}") };
        assert_eq!((reply.peer_id, reply.max_players), (1, 32));
        assert_eq!(s.player_count(), 1);

        // Exactly what a real client sends next.
        send(&mut s, ALICE, &[Message::SetLoaded, Message::Request(ClientRequest { peer_id: 1, requests: Requests::default() })]);
        s.tick(32);
        let (_, messages) = received(&mut s, ALICE);
        let [Message::SetNetworkTick { tick, .. }, Message::Update(first), Message::ConnectedPlayers(players)] =
            &messages[..]
        else {
            panic!("got {messages:?}")
        };
        assert_eq!((*tick + 1, first.delta_ms), (first.tick, 0));
        assert_eq!(first.events.events().unwrap(), [GameEvent::SetCurrency { dword_10: 20000, dword_14: 5 }]);
        assert_eq!(players.len(), 1);

        let waiting = Requests { items: vec![Request::NotifyWaitingToSpawn], rest: None };
        send(&mut s, ALICE, &[Message::Request(ClientRequest { peer_id: 1, requests: waiting })]);
        s.tick(48);
        let (_, messages) = received(&mut s, ALICE);
        let [Message::Update(u)] = &messages[..] else { panic!("got {messages:?}") };
        assert_eq!((u.tick, u.delta_ms), (first.tick + 1, 16));
        assert_eq!(u.events.events().unwrap(), [GameEvent::NotifyReadyToSpawn]);

        // From then on: one update per tick, tick counter advancing.
        s.tick(64);
        s.tick(200);
        let (_, messages) = received(&mut s, ALICE);
        let ticks: Vec<(u32, u32)> = messages
            .iter()
            .map(|m| match m {
                Message::Update(u) => (u.tick, u.delta_ms),
                other => panic!("unexpected {other:?}"),
            })
            .collect();
        assert_eq!(ticks, [(first.tick + 2, 16), (first.tick + 3, 100)], "delta is capped at 100 ms");

        s.link_mut().deliver(ALICE, CONTROL_CHANNEL, &[control::DISCONNECT]);
        s.tick(216);
        assert_eq!((s.connection_count(), s.player_count()), (0, 0));
        assert_eq!(*rec.ended.borrow(), [ALICE]);
        assert_eq!(s.link().closed, [ALICE]);

        assert_eq!(
            log_lines(&mut s),
            [
                format!("INFO peer 1: connection opened by account {ALICE}"),
                format!("INFO peer 1 \"player\" joined, account {ALICE}, dlc 0x0; 1 player(s) online"),
                "INFO peer 1 \"player\" finished loading".to_owned(),
                "INFO peer 1 \"player\" is waiting to spawn".to_owned(),
                "INFO peer 1 \"player\": told it is ready to spawn".to_owned(),
                "INFO peer 1 \"player\" dropped: client closed the connection; 3 packet(s) received, the last one 0.2 s earlier; 0 player(s) online"
                    .to_owned(),
            ]
        );
    }

    #[test]
    fn replay_puts_the_recorded_bytes_on_the_wire() {
        let (mut s, _) = server();
        let replay = crate::replay::tests::sample();
        s.set_replay(replay.clone());

        s.link_mut().deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
        s.link_mut().deliver_buffer(ALICE, 0, &handshake_packet("v1.15.33"));
        s.tick(0);
        let (control_bytes, buffers) = s.link_mut().take_received_by(ALICE);
        assert_eq!(control_bytes, [control::ACCEPT]);
        assert_eq!(buffers, [replay.handshake_reply.clone()]);

        send(&mut s, ALICE, &[Message::SetLoaded]);
        s.tick(16);
        s.tick(32);
        s.tick(48);
        let (_, buffers) = s.link_mut().take_received_by(ALICE);
        let empty = sw_proto::encode(&[Message::Update(sw_proto::Update {
            tick: 454,
            delta_ms: 16,
            events: sw_proto::Pool::default(),
        })])
        .unwrap();
        assert_eq!(buffers, [replay.world.clone(), replay.later[0].stamped(453, 16), empty]);
    }

    #[test]
    fn two_clients_join_the_same_world_and_spawn() {
        let (mut s, _) = server();
        s.set_world(crate::world::tests::sample());
        let waiting = || Requests { items: vec![Request::NotifyWaitingToSpawn], rest: None };

        // Alice joins, loads, asks to spawn.
        s.link_mut().deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
        s.link_mut().deliver_buffer(ALICE, 0, &handshake_packet("v1.15.33"));
        s.tick(0);
        let (_, messages) = received(&mut s, ALICE);
        let [Message::ServerHandshake(reply)] = &messages[..] else { panic!("got {messages:?}") };
        assert_eq!((reply.seed, reply.peer_id), (29718, 1));
        send(&mut s, ALICE, &[Message::SetLoaded]);
        send(&mut s, ALICE, &[Message::Request(ClientRequest { peer_id: 1, requests: waiting() })]);
        s.tick(16);
        let (_, messages) = received(&mut s, ALICE);
        let [Message::SetNetworkTick { .. }, Message::Update(world), Message::ConnectedPlayers(_)] = &messages[..] else {
            panic!("got {messages:?}")
        };
        let events = world.events.events().unwrap();
        // Her character, the recorded world around it, and leave to spawn:
        // she asked in the same tick, as a real client does.
        assert!(matches!(events[1], GameEvent::SpawnPlayer { peer_id: 1, object_id: 3133, .. }));
        assert_eq!(events.last(), Some(&GameEvent::NotifyReadyToSpawn));
        // The recorded add_tile gives way to the tiles the server has
        // loaded: none yet (the streamer wants hers on the next tick).
        assert_eq!(events.len(), 9);

        // Bob joins the same world.
        s.link_mut().deliver(BOB, CONTROL_CHANNEL, &[control::CONNECT]);
        s.link_mut().deliver_buffer(BOB, 0, &handshake_packet("v1.15.33"));
        s.tick(32);
        send(&mut s, BOB, &[Message::SetLoaded]);
        s.tick(48);
        let (_, to_bob) = received(&mut s, BOB);
        let [Message::ServerHandshake(reply), Message::SetNetworkTick { .. }, Message::Update(world), Message::ConnectedPlayers(players)] =
            &to_bob[..]
        else {
            panic!("got {to_bob:?}")
        };
        assert_eq!((reply.peer_id, players.len()), (2, 2));
        let spawned = world.events.events().unwrap().iter().filter(|e| matches!(e, GameEvent::SpawnPlayer { .. })).count();
        assert_eq!(spawned, 2, "both characters");

        // Alice sees him arrive.
        let (_, to_alice) = received(&mut s, ALICE);
        let arrival: Vec<&'static str> = to_alice
            .iter()
            .filter_map(|m| match m {
                Message::Update(u) => Some(u.events.events().unwrap()),
                _ => None,
            })
            .flatten()
            .map(|e| e.name())
            // What the tile streamer told of her tiles aside.
            .filter(|n| !matches!(*n, "add_tile" | "reveal_tile"))
            .collect();
        assert_eq!(arrival, ["player_connected", "add_hud_notification", "spawn_player", "set_sleep"]);
        assert_eq!(s.player_count(), 2);
    }

    #[test]
    fn what_clients_send_can_be_recorded() {
        let (mut s, _) = server();
        let path = std::env::temp_dir().join(format!("sw-server-record-{}.jsonl", std::process::id()));
        s.set_recorder(crate::record::Recorder::create(&path).unwrap());
        s.link_mut().deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
        s.link_mut().deliver_buffer(ALICE, 0, &handshake_packet("v1.15.33"));
        s.tick(0);
        send(&mut s, ALICE, &[Message::SetLoaded]);
        s.tick(16);
        // Written out by the end of each tick.
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 2, "{text}");
        assert!(lines[0].contains("\"peer\": 1") && lines[0].contains("\"hex\": \"\", \"note\": \"handshake"));
        assert!(lines[1].ends_with("\"len\": 8, \"hex\": \"0100000002000000\"}"), "{}", lines[1]);
        assert_eq!(s.player_count(), 1, "recording does not get in the way");
    }

    #[test]
    fn refused_client_gets_the_reason_and_is_then_disconnected() {
        let (mut s, rec) = server();
        s.link_mut().deliver(BOB, CONTROL_CHANNEL, &[control::CONNECT]);
        s.tick(0);
        s.link_mut().take_sent();

        s.link_mut().deliver_buffer(BOB, 0, &handshake_packet("v1.0.0"));
        s.tick(16);
        s.tick(32);
        let (control_bytes, messages) = received(&mut s, BOB);
        let [Message::FailHandshake(fail)] = &messages[..] else { panic!("got {messages:?}") };
        assert_eq!(fail.reason, FailReason::VersionMismatch as u32);
        assert_eq!(fail.version, b"v1.15.33");
        assert_eq!(control_bytes, [control::DISCONNECT], "sent after the reply was flushed");
        assert_eq!(s.player_count(), 0);

        s.tick(1_100);
        assert_eq!(s.connection_count(), 0);
        assert!(rec.ended.borrow().is_empty(), "no auth session was started");

        let log = log_lines(&mut s);
        assert_eq!(log.len(), 3, "{log:?}");
        assert!(log[1].starts_with("WARN peer 1: handshake refused: VersionMismatch (code 2)"));
        assert_eq!(log[2], "DEBUG peer 1: connection closed (closed by the server)");
    }

    #[test]
    fn remaining_players_are_told_when_someone_leaves() {
        let (mut s, rec) = server();
        for account in [ALICE, BOB] {
            s.link_mut().deliver(account, CONTROL_CHANNEL, &[control::CONNECT]);
            s.link_mut().deliver_buffer(account, 0, &handshake_packet("v1.15.33"));
        }
        s.tick(0);
        assert_eq!(s.player_count(), 2);
        send(&mut s, BOB, &[Message::SetLoaded]);
        s.tick(8);
        s.link_mut().take_sent();

        // Alice says goodbye in-band; Bob, who is in the game, hears about it
        // twice: as an event in his update and as a message.
        send(&mut s, ALICE, &[Message::Disconnect]);
        s.tick(16);
        let (_, to_bob) = received(&mut s, BOB);
        let [Message::Update(update), Message::PlayerDisconnected { peer_id: 1, reason: 4 }] = &to_bob[..] else {
            panic!("got {to_bob:?}")
        };
        assert_eq!(update.events.events().unwrap(), [GameEvent::PlayerDisconnected { peer_id: 1 }]);
        assert_eq!(s.player_count(), 1);
        assert_eq!(*rec.ended.borrow(), [ALICE]);

        // Bob times out.
        s.tick(61_000);
        assert_eq!(s.player_count(), 0);
        assert_eq!(*rec.ended.borrow(), [ALICE, BOB]);
        let log = log_lines(&mut s);
        assert!(log.contains(&"INFO peer 1 \"player\" left; 1 player(s) online".to_owned()), "{log:?}");
        assert!(log.contains(&"WARN peer 2 \"player\" went silent: nothing received for 3 s".to_owned()), "{log:?}");
        assert!(
            log.contains(
                &"INFO peer 2 \"player\" dropped: timed out; 2 packet(s) received, the last one 61.0 s earlier; 0 player(s) online"
                    .to_owned()
            ),
            "{log:?}"
        );
    }

    #[test]
    fn kicking_an_account_ends_its_session() {
        let (mut s, rec) = server();
        s.link_mut().deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
        s.link_mut().deliver_buffer(ALICE, 0, &handshake_packet("v1.15.33"));
        s.tick(0);
        s.link_mut().take_sent();
        s.kick_account(BOB, 10); // not connected: nothing happens
        s.kick_account(ALICE, 10);
        assert_eq!(received(&mut s, ALICE).0, [control::DISCONNECT]);
        s.tick(1_100);
        assert_eq!((s.connection_count(), s.player_count()), (0, 0));
        assert_eq!(*rec.ended.borrow(), [ALICE]);
    }

    #[test]
    fn garbage_buffers_do_not_disturb_the_server() {
        let (mut s, _) = server();
        s.link_mut().deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]);
        s.link_mut().deliver_buffer(ALICE, 0, &[0xFF; 64]);
        s.link_mut().deliver_buffer(ALICE, 0, &[1, 0, 0, 0, 1, 0]);
        s.tick(0);
        assert_eq!(s.player_count(), 0);
        assert_eq!(s.connection_count(), 1);
        assert!(s.status().contains("malformed packets: 1"), "{}", s.status());
    }

    #[test]
    fn trace_adds_packet_descriptions() {
        let (mut s, _) = server();
        s.set_trace(true);
        s.link_mut().deliver(BOB, CONTROL_CHANNEL, &[control::CONNECT]);
        s.link_mut().deliver_buffer(BOB, 0, &handshake_packet("v0"));
        s.tick(0);
        let log = log_lines(&mut s);
        assert_eq!(log.len(), 3, "{log:?}");
        assert!(log[1].starts_with("DEBUG peer 1 -> ") && log[1].contains("version \"v0\""));
        assert!(log[2].starts_with("WARN peer 1: handshake refused: VersionMismatch"));
    }

    /// 600 ticks of the original's loop (`crate::tick::Pace`) on a clock in
    /// microseconds, through the server and down to the bytes a client gets:
    /// one message per packet, an update every tick with the tick counter
    /// advancing by one and `+16 ms`, as the original's recordings show
    /// between hitches. A 57 ms tick is followed by the next tick at once and
    /// then the 16 ms cadence, never by a burst of ticks to make it up.
    #[test]
    fn six_hundred_ticks_reach_the_client_every_16_ms() {
        use crate::tick::{Pace, ITERATION_MS};
        let (mut s, _) = server();
        let mut pace = Pace::new();
        let mut t: u64 = 40_000_300;
        let mut ticks = 0u64;
        let mut headers = Vec::new();
        let mut joined = None;
        while headers.len() < 600 {
            let start = (t / 1000) as u32;
            if pace.due(start) {
                match ticks {
                    0 => s.link_mut().deliver(ALICE, CONTROL_CHANNEL, &[control::CONNECT]),
                    1 => s.link_mut().deliver_buffer(ALICE, 0, &handshake_packet("v1.15.33")),
                    2 => send(&mut s, ALICE, &[Message::SetLoaded]),
                    _ => {}
                }
                s.tick(t / 1000);
                pace.ticked();
                let (_, buffers) = s.link_mut().take_received_by(ALICE);
                for b in buffers {
                    let word = |i: usize| u32::from_le_bytes(b[i..i + 4].try_into().unwrap());
                    if word(4) == 9 {
                        // set_network_tick, this tick's update, the players.
                        assert_eq!(word(0), 3);
                        joined = Some(word(8) + 1);
                        continue;
                    }
                    if word(4) == 8 && joined.is_some() {
                        assert_eq!(word(0), 1, "one message per packet");
                        let [Message::Update(u)] = &sw_proto::decode(&b).messages[..] else { panic!() };
                        let rate = u.events.events().unwrap().iter().find_map(|e| match e {
                            GameEvent::SetNetStats(n) => Some(n.tick_rate),
                            _ => None,
                        });
                        headers.push((word(8), word(12), rate));
                    }
                }
                t += if ticks == 300 { 57_000 } else { 1_500 };
                ticks += 1;
            }
            if ((t / 1000) as u32).wrapping_sub(start) < ITERATION_MS {
                t = u64::from(start + ITERATION_MS) * 1000 + 5;
            }
        }
        let first = joined.unwrap();
        assert!(headers.windows(2).all(|w| w[1].0 == w[0].0 + 1), "consecutive ticks");
        // The update of the join's tick went out with the join (+0 ms).
        assert_eq!(headers[0].0, first + 1);
        let deltas: Vec<u32> = headers.iter().map(|h| h.1).collect();
        let long = deltas.iter().position(|&d| d == 57).expect("the long tick");
        assert!(deltas.iter().enumerate().all(|(k, &d)| d == 16 || k == long), "{deltas:?}");
        // Every 16th tick the statistics, 62 a second (the original reports
        // 62 too for 16 ms between ticks; its recordings show 60 because of
        // its own hitches).
        for &(tick, _, rate) in &headers {
            assert_eq!(rate.is_some(), tick % 16 == 0, "tick {tick}");
            if let Some(rate) = rate {
                let near_long = tick > headers[long].0 && tick < headers[long].0 + 180;
                assert!(rate == 62 || near_long, "tick {tick}: {rate}");
            }
        }
    }
}
