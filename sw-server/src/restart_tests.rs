//! Stopping and starting again: a server folder booted as `main` boots it,
//! a scene played in it by an addon and players without a game, saved,
//! booted again. Without the game's files (`SW_GAME_ROM`) nothing is tried.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use sw_proto::{ClientRequest, Event, Message, Object, Pool, PoolItem, Request, Requests};

use crate::config::ServerConfig;
use crate::handshake::tests::{good_handshake, AnyTicket};
use crate::save::{self, SavedMap, WorldSave};
use crate::server::Server;
use crate::session::{Outgoing, PeerId, Sessions};

/// A link nobody is on.
struct Nobody;

impl sw_net::Link for Nobody {
    fn send(&mut self, _: u64, _: u32, _: bool, _: &[u8]) -> sw_net::SendOutcome {
        sw_net::SendOutcome::Failed
    }
    fn receive(&mut self, _: u32, _: &mut Vec<sw_net::Incoming>) {}
    fn close(&mut self, _: u64) {}
    fn session_state(&mut self, _: u64) -> sw_net::SessionState {
        sw_net::SessionState::Dead
    }
}

fn rom() -> Option<PathBuf> {
    std::env::var("SW_GAME_ROM").ok().map(PathBuf::from).filter(|r| r.join("data/tiles").is_dir())
}

fn number(name: &str, or: u32) -> u32 {
    std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(or)
}

/// The vehicles of the scene, the game's own presets, by the component of
/// the addon each is.
const VEHICLES: [&str; 3] = ["preset_tractor", "starter_boat", "preset_oil_rig"];

/// Player 1 stays by the tractor; player 2 is with the boat and the oil rig
/// on the open sea, more than the streamer's way off, and sits in the boat.
/// The batteries and the tanks are not as the documents have them, the
/// tractor is damaged.
const SCRIPT: &str = r#"
g_savedata = {v = {}, sea = 0}
created, out, t = "?", "", -1
local function at(x, y, z) return matrix.translation(x, y, z) end
local function each(what, get, f)
  for name, id in pairs(g_savedata.v) do
    local c, ok = server.getVehicleComponents(id)
    if ok and c.components then for _, p in pairs(c.components[what] or {}) do
      local now, there = server[get](id, p.pos.x, p.pos.y, p.pos.z)
      if there then f(name, id, p.pos, now) end
    end end
  end
end
local function put(name, component, m)
  local id, ok = server.spawnAddonVehicle(m, (server.getAddonIndex()), component)
  if ok then g_savedata.v[name] = math.floor(id) end
end
function onCreate(is_new) created = tostring(is_new) if is_new then t = 0 end end
function onCustomCommand(_, _, _, _, word)
  if word == "?sea" then server.setPlayerPos(1, at(g_savedata.sea, 8, -30)) end
  if word == "?home" then server.setPlayerPos(1, at(0, 4.6, 6)) end
end
function onTick()
  local lines = {}
  each("batteries", "getVehicleBattery", function(name, _, p, b) lines[#lines + 1] = string.format("%s battery %d,%d,%d=%.4f", name, p.x, p.y, p.z, b.charge) end)
  each("tanks", "getVehicleTank", function(name, _, p, k) if k.capacity > 0 then lines[#lines + 1] = string.format("%s tank %d,%d,%d=%.4f", name, p.x, p.y, p.z, k.value) end end)
  table.sort(lines)
  out = table.concat(lines, ";") .. ";sea=" .. g_savedata.sea
  if t < 0 or #server.getPlayers() < 2 then return end
  t = t + 1
  if t == 10 then
    for k = 4, 30 do
      if server.getTile(at(k * 1000, 0, 0)).name == "" then g_savedata.sea = k * 1000 break end
    end
    local sea = g_savedata.sea
    server.setPlayerPos(1, at(0, 4.6, 6)) server.setPlayerPos(2, at(sea, 8, -30))
    put("tractor", 1, at(-4, 5.2, 15)) put("boat", 2, at(sea, 1, 0)) put("rig", 3, at(sea + 100, 12, 0))
  elseif t == 160 then
    each("batteries", "getVehicleBattery", function(_, id, p) server.setVehicleBattery(id, p.x, p.y, p.z, 0.25) end)
    each("tanks", "getVehicleTank", function(_, id, p, k) if k.capacity > 0 then server.setVehicleTank(id, p.x, p.y, p.z, k.capacity * 0.25, k.fluid_type) end end)
    for y = -2, 4 do for z = -8, 8, 2 do server.addDamage(g_savedata.v.tractor, 60, 0, y, z, 0.6) end end
    for _, p in pairs(server.getPlayers()) do if p.id == 2 then server.setSeated(p.object_id, g_savedata.v.boat, "Helm") end end
  end
end
"#;

/// A server folder of its own under the temporary folder: a configuration
/// and an addon with [`SCRIPT`] and [`VEHICLES`]. `None` without the game.
fn folder(name: &str) -> Option<PathBuf> {
    let presets = rom()?.join("data/preset_vehicles_advanced");
    let dir = std::env::temp_dir().join(format!("sw-restart-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let addon = dir.join("rom/data/missions/scene");
    std::fs::create_dir_all(&addon).unwrap();
    let mut components = String::new();
    for (i, vehicle) in VEHICLES.iter().enumerate() {
        let file = format!("vehicle_{}.xml", i + 1);
        std::fs::copy(presets.join(vehicle).with_extension("xml"), addon.join(&file)).unwrap();
        components += &format!(r#"<c component_type="3" id="{}" name="v{i}" vehicle_file_name="data/missions/scene/{file}" vehicle_file_store="4"><spawn_transform/></c>"#, i + 1);
    }
    let playlist = format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<playlist folder_path="data/missions/scene" file_store="4" name="scene" path_id="scene"><locations><locations><l id="1" tile="" name="stock" is_env_mod="false" env_mod_spawn_num="0"><components>{components}</components></l></locations></locations></playlist>"#
    );
    std::fs::write(addon.join("playlist.xml"), playlist).unwrap();
    std::fs::write(addon.join("script.lua"), SCRIPT).unwrap();
    std::fs::write(
        dir.join("server_config.xml"),
        r#"<?xml version="1.0" encoding="UTF-8"?>
<server_data port="25664" name="restart" seed="29718" save_name="restart" max_players="8" password="" vehicle_damage="true" infinite_batteries="false" infinite_fuel="false" wildlife_enabled="false">
<admins><id value="42"/></admins><authorized/><blacklist/><whitelist/><playlists><path path="rom/data/missions/scene"/></playlists><mods/></server_data>"#,
    )
    .unwrap();
    Some(dir)
}

fn copy(from: &Path, to: &Path) {
    std::fs::create_dir_all(to).unwrap();
    for entry in std::fs::read_dir(from).unwrap().flatten() {
        let (from, to) = (entry.path(), to.join(entry.file_name()));
        if from.is_dir() {
            copy(&from, &to);
        } else {
            std::fs::copy(from, to).unwrap();
        }
    }
}

struct Srv {
    server: Server<Nobody, AnyTicket>,
    save_dir: PathBuf,
    menu: Option<Vec<u8>>,
    writable: bool,
    players_kept: bool,
    said: Vec<String>,
    quiet: bool,
}

/// What a save is made of.
#[derive(Clone)]
struct Kept {
    world: WorldSave,
    players: Vec<(u64, Object)>,
    addons: save::AddonSavedata,
}

/// `main::serve` from the configuration to the first tick (no recording, no
/// mods, no `--spawn`), with `main::restore_world` in it.
fn boot(dir: &Path, addons: bool) -> Result<Srv, String> {
    let rom = rom().unwrap();
    let mut said = Vec::new();
    let mut say = |text: String| said.push(text);
    let (mut cfg, _) = ServerConfig::load_or_create(dir).map_err(|e| e.to_string())?;
    let flags = 0;
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let save_dir = dir.join("saves").join(&cfg.save_name);
    let asked = SavedMap::of(&cfg);
    let map = SavedMap::for_save(&save_dir, asked.clone(), false)?;
    if map != asked {
        say(format!("save: another map: {map}"));
        map.put_into(&mut cfg);
    }
    let mut world = crate::generate::generate(&rom, &crate::generate::Plan::of(&cfg, flags))?;
    world.set_settings(&cfg.game_settings(flags)).map_err(|e| e.to_string())?;
    world.set_starting_currency(cfg.starting_currency);
    world.set_wildlife_enabled(cfg.wildlife_enabled).map_err(|e| e.to_string())?;
    world.set_characters_generated(true);
    if let Err(e) = map.store(&save_dir) {
        say(format!("save: which map this is could not be written down: {e}"));
    }
    let menu = world.recorded(135).map(<[u8]>::to_vec);
    let path = save_dir.join("world.bin");
    let (mut stands, mut rods, mut ropes, mut addon_world, mut writable) = (None, Vec::new(), None, None, true);
    match save::load_world(&path) {
        Ok(None) => say("save: none yet".into()),
        Ok(Some((saved, unreadable))) => {
            if unreadable > 0 {
                say(format!("save: {unreadable} vehicle(s) could not be read"));
            }
            let _reading = sw_core::par::reading();
            let done = saved.restore(&mut world, Some(&mut catalog), menu.as_deref());
            rods = saved.rods.clone();
            ropes = saved.scene.as_ref().and_then(|s| s.ropes.clone());
            let ran = path.with_file_name("addons.bin").exists();
            addon_world = done.addon_world.or_else(|| (!ran).then(Default::default));
            done.notes.iter().for_each(|n| say(format!("save: {n}")));
            say(format!("save: {} vehicle(s) back", done.vehicles.len()));
            stands = Some((saved.time_stands, saved.weather_clock));
        }
        Err(e) => {
            say(format!("save: {e}"));
            writable = save::put_aside(&path).is_ok();
            let _ = save::put_aside(&path.with_file_name("addons.bin"));
        }
    }
    let saved_data = stands.map(|_| {
        let opened = save::open_addons(&path.with_file_name("addons.bin"));
        opened.notes.iter().for_each(|n| say(format!("save: {n}")));
        opened.entries
    });
    let opened = save::open_players(&save_dir.join("players.bin"));
    opened.notes.iter().for_each(|n| say(format!("save: {n}")));
    let (mut players, players_kept) = (opened.entries, opened.writable);
    if stands.is_none() {
        save::without_seats(&mut players);
    }
    let mut server = Server::new(cfg, Nobody, AnyTicket);
    server.set_event_flags(flags);
    server.set_definitions(catalog);
    if number("SW_RESTART_PATIENT", 0) == 0 {
        server.sessions_mut().patient = false;
    }
    server.set_world(world);
    server.set_game(Some(&rom));
    if let Some((stands, clock)) = stands {
        server.set_time_stands(stands);
        clock.into_iter().for_each(|clock| server.set_weather_clock(clock));
    }
    server.keep_ropes(ropes);
    server.set_physics(Some(rom.clone()));
    server.restore_rods(&rods);
    server.restore_characters(players);
    if let Some(saved) = addon_world {
        server.set_addon_world(saved);
    }
    if addons {
        if let Some(saved) = saved_data {
            server.set_addon_savedata(saved);
        }
        server.load_addons(dir);
    }
    for entry in server.take_log() {
        said.push(format!("{:?} {}", entry.level, entry.text));
    }
    Ok(Srv { server, save_dir, menu, writable, players_kept, said, quiet: true })
}

impl Srv {
    fn s(&mut self) -> &mut Sessions {
        self.server.sessions_mut()
    }

    fn keep(&mut self) -> Kept {
        Kept {
            world: self.server.world_to_keep(self.menu.as_deref(), &[]).unwrap(),
            players: self.server.characters_to_keep(),
            addons: self.server.sessions().addons().map(|_| self.server.addon_savedata()),
        }
    }

    /// As `main` at the end of a run.
    fn store(&mut self) -> Kept {
        let kept = self.keep();
        if self.players_kept {
            save::store(&self.save_dir.join("players.bin"), &kept.players).unwrap();
        }
        if self.writable {
            let own = self.save_dir.join("world.bin");
            save::write_save(&own, &kept.world, &own, &save::Beside { addons: kept.addons.clone(), ..Default::default() }).unwrap();
        }
        kept
    }

    fn tick(&mut self, packets: &[(PeerId, u64, Vec<Message>)]) -> Vec<Outgoing> {
        let cfg = self.server.config.clone();
        let s = self.server.sessions_mut();
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        let mut out = Vec::new();
        for (peer, account, messages) in packets.iter().filter(|p| !p.2.is_empty()) {
            out.extend(s.handle_packet(&cfg, &AnyTicket, *peer, *account, &sw_proto::encode(messages).unwrap()));
        }
        out.extend(s.end_tick());
        let tick = s.network_tick();
        for entry in s.take_log() {
            if !self.quiet {
                println!("restart: tick {tick}: {:?} {}", entry.level, entry.text);
            }
            self.said.push(format!("{tick}: {:?} {}", entry.level, entry.text));
        }
        out
    }

    /// Everybody of `players` plays for so many ticks.
    fn play(&mut self, players: &mut [Player], ticks: u32) {
        for _ in 0..ticks {
            let packets: Vec<_> = players.iter_mut().map(|p| (p.peer, p.account, p.sends(self.server.sessions(), &self.server.config))).collect();
            let out = self.tick(&packets);
            for p in players.iter_mut() {
                p.takes(&out, self.server.sessions().network_tick());
            }
        }
    }

    fn join(&mut self, peer: PeerId, account: u64) -> Player {
        self.s().connection_opened(peer, account);
        Player { peer, account, n: 0, at: [0.0; 3], own: None, asks: Vec::new(), told: Vec::new(), listens: true, moves: true }
    }

    fn leaves(&mut self, player: Player) {
        self.s().connection_closed(player.peer, &AnyTicket, sw_net::DisconnectReason::ClientLeft);
    }

    /// A global text of the first addon.
    fn global(&self, name: &str) -> String {
        match self.server.sessions().addons().and_then(|a| a.list()[0].global(name)) {
            Some(sw_script::mlua::Value::String(s)) => s.to_string_lossy(),
            other => format!("{other:?}"),
        }
    }

    fn errors(&self) -> Vec<String> {
        self.server.sessions().addons().map_or_else(Vec::new, |a| a.list().iter().flat_map(|a| a.first_errors().iter().map(|e| format!("{e:?}")).collect::<Vec<_>>()).collect())
    }
}

/// A player without a game.
struct Player {
    peer: PeerId,
    account: u64,
    n: u32,
    at: [f64; 3],
    own: Option<u32>,
    asks: Vec<Request>,
    told: Vec<(u32, PoolItem)>,
    listens: bool,
    moves: bool,
}

impl Player {
    fn sends(&mut self, s: &Sessions, cfg: &ServerConfig) -> Vec<Message> {
        self.n += 1;
        if self.n == 1 {
            let name = format!("player {}", self.account).into_bytes();
            return vec![Message::Handshake(sw_proto::ClientHandshake { dlc_flags: crate::handshake::server_dlc_flags(cfg), name, ..good_handshake() })];
        }
        let mut items = std::mem::take(&mut self.asks);
        let mut messages = Vec::new();
        if self.n == 2 {
            messages.push(Message::SetLoaded);
        }
        if self.n == 3 {
            let character = s.peer(self.peer).and_then(|p| p.character());
            self.at = character.map_or([0.0; 3], Object::position);
            self.own = character.map(|c| c.id as u32);
            items.push(Request::NotifyWaitingToSpawn);
        }
        if self.n > 3 && self.moves {
            items.push(Request::SetAuthoritativeTransform { position: self.at, vec_28: self.at, parent_ids: [0, 0] });
        }
        messages.push(Message::Request(ClientRequest { peer_id: self.peer, requests: Requests { items, rest: None } }));
        messages
    }

    fn takes(&mut self, out: &[Outgoing], tick: u32) {
        for message in out.iter().filter(|o| o.peer_id == self.peer).flat_map(|o| &o.messages) {
            let Message::Update(update) = message else { continue };
            let Pool::Items(items) = &update.events else { continue };
            for item in items {
                match item.type_id {
                    // Everybody is told whom it moves.
                    85 if item.body[..2] != (self.peer as u16).to_le_bytes() => {}
                    85 => {
                        let at = |k: usize| f64::from_le_bytes(item.body[2 + 8 * k..10 + 8 * k].try_into().unwrap());
                        self.at = [at(0), at(1), at(2)];
                    }
                    _ => {
                        for event in (Pool::Items(vec![item.clone()])).events().unwrap_or_default() {
                            match event {
                                Event::AddTile { x, y, .. } => self.asks.push(Request::UpdateTileState { x, y }),
                                Event::AddVehicle(v) => {
                                    self.asks.push(Request::GetVehicleData { vehicle_id: v.vehicle_id });
                                    self.asks.push(Request::GetVehicleState { vehicle_id: v.vehicle_id });
                                }
                                Event::RespawnCharacter { position, .. } => self.at = position,
                                _ => {}
                            }
                        }
                    }
                }
                if self.listens {
                    self.told.push((tick, item.clone()));
                }
            }
        }
    }
}

/// Where two texts of `Debug` differ first, with a little about it.
fn apart(a: &str, b: &str) -> String {
    let at = a.bytes().zip(b.bytes()).position(|(a, b)| a != b).unwrap_or(a.len().min(b.len()));
    let cut = |s: &str| -> String { String::from_utf8_lossy(&s.as_bytes()[at.saturating_sub(60)..(at + 80).min(s.len())]).into_owned() };
    format!("..{} | ..{}", cut(a), cut(b))
}

fn differ<T: std::fmt::Debug>(name: &str, a: &T, b: &T, out: &mut Vec<String>) {
    let (a, b) = (format!("{a:?}"), format!("{b:?}"));
    if a != b {
        out.push(format!("{name}: {}", apart(&a, &b)));
    }
}

/// What of the two saves is not the same, each vehicle and object by its id.
fn differences(a: &Kept, b: &Kept) -> Vec<String> {
    let mut out = Vec::new();
    let (w, v) = (&a.world, &b.world);
    differ("time of day", &w.time_of_day, &v.time_of_day, &mut out);
    differ("time stands", &w.time_stands, &v.time_stands, &mut out);
    differ("weather's clock", &w.weather_clock, &v.weather_clock, &mut out);
    differ("discovered tiles", &w.discovered, &v.discovered, &mut out);
    let events = |w: &WorldSave| -> BTreeMap<u32, Vec<Vec<u8>>> {
        let mut all = BTreeMap::<u32, Vec<Vec<u8>>>::new();
        w.events.iter().for_each(|e| all.entry(e.type_id).or_default().push(e.body.clone()));
        all
    };
    let (ea, eb) = (events(w), events(v));
    for id in ea.keys().chain(eb.keys()).collect::<std::collections::BTreeSet<_>>() {
        let (one, other) = (ea.get(id), eb.get(id));
        if one != other {
            if let (65, Some(one), Some(other)) = (*id, one, other) {
                let read = |b: &[u8]| match Event::decode_body(65, &mut sw_proto::Reader::new(b)) {
                    Some(Event::LoadEnvState { blobs }) => blobs,
                    other => panic!("{other:?}"),
                };
                for (k, (one, other)) in read(&one[0]).iter().zip(read(&other[0]).iter()).enumerate() {
                    if one != other {
                        out.push(format!("event 65, blob {k}: {} and {} byte(s), first at {:?}", one.len(), other.len(), one.iter().zip(other.iter()).position(|(a, b)| a != b)));
                    }
                }
                continue;
            }
            differ(&format!("event {id}"), &one.map(|b| b.iter().map(|b| (b.len(), &b[..b.len().min(64)])).collect::<Vec<_>>()), &other.map(|b| b.iter().map(|b| (b.len(), &b[..b.len().min(64)])).collect::<Vec<_>>()), &mut out);
        }
    }
    differ("config menu", &w.config_menu, &v.config_menu, &mut out);
    differ("owned", &w.owned, &v.owned, &mut out);
    differ("tile states", &w.tiles, &v.tiles, &mut out);
    differ("tile stocks", &w.tile_inventory, &v.tile_inventory, &mut out);
    differ("rods", &w.rods.len(), &v.rods.len(), &mut out);
    for (k, (a, b)) in w.rods.iter().zip(&v.rods).enumerate() {
        let at = |r: &save::SavedRod| ([r.transform[12], r.transform[13], r.transform[14]], [0.0; 4]);
        let far = moved(at(a), at(b)).0;
        if far > 0.3 {
            out.push(format!("rod {k}: {far:.2} m"));
        }
    }
    differ("day length", &w.day_length, &v.day_length, &mut out);
    differ("researched", &w.researched, &v.researched, &mut out);
    differ("forest fires", &w.forest_fires, &v.forest_fires, &mut out);
    let ids = |w: &WorldSave| w.vehicles.iter().map(|v| v.id).collect::<Vec<_>>();
    let (ia, ib) = (ids(w), ids(v));
    ia.iter().filter(|i| !ib.contains(i)).for_each(|i| out.push(format!("vehicle {i} is gone")));
    ib.iter().filter(|i| !ia.contains(i)).for_each(|i| out.push(format!("vehicle {i} is new")));
    for one in &w.vehicles {
        let Some(other) = v.vehicles.iter().find(|v| v.id == one.id) else { continue };
        let of = |what: &str| format!("vehicle {} {:?} {what}", one.id, one.name);
        if one.definition != other.definition {
            out.push(of("document"));
        }
        differ(&of("name"), &one.name, &other.name, &mut out);
        vehicle_apart(&of, one, other, &mut out);
        differ(&of("workbench"), &one.workbench, &other.workbench, &mut out);
        differ(&of("buttons"), &one.buttons, &other.buttons, &mut out);
        differ(&of("holders"), &one.holders, &other.holders, &mut out);
        differ(&of("group"), &one.group, &other.group, &mut out);
        differ(&of("owner"), &one.owner, &other.owner, &mut out);
        differ(&of("record"), &one.record, &other.record, &mut out);
        differ(&of("ammunition"), &one.ammunition, &other.ammunition, &mut out);
        differ(&of("to load"), &one.to_load, &other.to_load, &mut out);
        differ(&of("flags"), &one.kept, &other.kept, &mut out);
        differ(&of("tooltip"), &one.tooltip, &other.tooltip, &mut out);
        // To the digits the file has them with.
        let bodies = |v: &save::SavedVehicle| v.bodies.as_ref().map(crate::streamer::Saved::written);
        differ(&of("bodies"), &bodies(one), &bodies(other), &mut out);
        match (&one.state, &other.state) {
            (Some(one), Some(other)) if one.layout == other.layout && one.lists == other.lists => {
                let apart: Vec<usize> = one.block.iter().zip(&other.block).enumerate().filter(|(_, (a, b))| a != b).map(|(at, _)| at).collect();
                if !apart.is_empty() || one.block.len() != other.block.len() {
                    out.push(of(&format!("state: {} of {} bytes, {apart:?}", apart.len(), one.block.len())));
                }
            }
            (None, None) => {}
            _ => out.push(of("state")),
        }
    }
    match (&w.addon_world, &v.addon_world) {
        (Some(one), Some(other)) => {
            differ("map ids", &one.map_ids, &other.map_ids, &mut out);
            differ("zones", &one.zones, &other.zones, &mut out);
            differ("nodes", &one.nodes, &other.nodes, &mut out);
        }
        (one, other) => differ("addons' part", &one.is_some(), &other.is_some(), &mut out),
    }
    let (sa, sb) = (w.scene.as_ref().unwrap(), v.scene.as_ref().unwrap());
    differ("counters", &(sa.vehicle_counter, sa.group_counter, sa.next_object_id), &(sb.vehicle_counter, sb.group_counter, sb.next_object_id), &mut out);
    differ("names", &sa.names, &sb.names, &mut out);
    differ("ghosts", &sa.ghosts, &sb.ghosts, &mut out);
    differ("bare", &sa.bare, &sb.bare, &mut out);
    let (ra, rb) = (ropes_of(&sa.ropes), ropes_of(&sb.ropes));
    ra.iter().filter(|r| !rb.contains(r)).for_each(|r| out.push(format!("only before: {r}")));
    rb.iter().filter(|r| !ra.contains(r)).for_each(|r| out.push(format!("only after: {r}")));
    let by_id = |s: &save::Scene| -> BTreeMap<i32, Object> { s.objects.iter().map(|o| (o.id, o.clone())).collect() };
    let (oa, ob) = (by_id(sa), by_id(sb));
    if oa.len() != sa.objects.len() || ob.len() != sb.objects.len() {
        out.push(format!("objects with one id: {} and {}", sa.objects.len() - oa.len(), sb.objects.len() - ob.len()));
    }
    for (id, one) in &oa {
        match ob.get(id) {
            None => out.push(format!("object {id} of kind {} is gone", one.kind())),
            Some(other) => objects_apart(&format!("object {id} of kind {}", one.kind()), one, other, &mut out),
        }
    }
    ob.iter().filter(|o| !oa.contains_key(o.0)).for_each(|(id, o)| out.push(format!("object {id} of kind {} is new", o.kind())));
    for (account, one) in &a.players {
        match b.players.iter().find(|p| p.0 == *account) {
            None => out.push(format!("player {account} is gone")),
            Some((_, other)) => objects_apart(&format!("player {account}"), one, other, &mut out),
        }
    }
    b.players.iter().filter(|p| a.players.iter().all(|q| q.0 != p.0)).for_each(|p| out.push(format!("player {} is new", p.0)));
    // A new world's addons are named within `rom` (`Addons::number_as_new`).
    let data = |k: &Kept| k.addons.clone().map(|a| a.into_iter().map(|(path, _)| path.trim_start_matches("rom/").to_owned()).collect::<Vec<_>>());
    differ("addons' g_savedata", &data(a), &data(b), &mut out);
    out
}

/// How far apart two places are, and by how much of a turn (1 is none).
fn moved(a: ([f64; 3], [f32; 4]), b: ([f64; 3], [f32; 4])) -> (f64, f32) {
    ((0..3).map(|k| (a.0[k] - b.0[k]).powi(2)).sum::<f64>().sqrt(), (0..4).map(|k| a.1[k] * b.1[k]).sum::<f32>().abs())
}

fn vehicle_apart(of: &dyn Fn(&str) -> String, a: &save::SavedVehicle, b: &save::SavedVehicle, out: &mut Vec<String>) {
    let near = f64::from(number("SW_RESTART_NEAR_MM", 300)) / 1000.0;
    let mut one = vec![("transform".to_owned(), moved((a.transform.pos, a.transform.rot), (b.transform.pos, b.transform.rot)))];
    one.extend(a.poses.iter().zip(&b.poses).enumerate().map(|(k, (a, b))| (format!("body {k}"), moved(*a, *b))));
    one.retain(|(_, (d, turn))| *d > near || *turn < 0.9999);
    if !one.is_empty() {
        out.push(of(&format!("moved: {one:.3?}")));
    }
    if a.poses.len() != b.poses.len() {
        out.push(of("has other bodies"));
    }
}

/// The ropes by what they hang from.
fn ropes_of(kept: &Option<save::KeptRopes>) -> Vec<String> {
    let Some(kept) = kept else { return vec!["none kept".into()] };
    let Some(blob) = sw_proto::ropes::RopesBlob::decode(&kept.records) else { return vec!["a blob that does not read".into()] };
    let ends = |c: &[sw_proto::ropes::Corner]| c.iter().map(|c| format!("{}/{}{:?}", c.vehicle, c.body, c.voxel)).collect::<Vec<_>>().join(" - ");
    let mut out: Vec<String> = blob.ropes.iter().flatten().map(|r| format!("rope {} kind {} length {:.1} peer {} movables {:?} set {}", ends(&r.ends), r.kind, r.length, r.character_peer_id, r.movables, r.set_length)).collect();
    out.extend(blob.nets.iter().flatten().map(|n| format!("net {}", ends(&n.corners))));
    out.extend(blob.sails.iter().flatten().map(|n| format!("sail {}", ends(&n.corners))));
    out.push(format!("open {:?}", kept.open));
    out.sort();
    out
}

/// An object without what changes by itself as time goes by.
fn plain(o: &Object, player: bool) -> Object {
    let mut o = Object { transform: [0.0; 16], time_alive: 0, movable_velocity: [0.0; 3], ..o.clone() };
    if player {
        o.id = 0;
        o.char_network_peer_id = 0;
    }
    if let sw_proto::object::Body::Character { vitals, character } = &mut o.body {
        vitals.incapacitated_ticks = 0;
        character.tail_offset = [0.0; 3];
    }
    o
}

fn objects_apart(name: &str, one: &Object, other: &Object, out: &mut Vec<String>) {
    let far = (0..3).map(|k| (one.position()[k] - other.position()[k]).powi(2)).sum::<f64>().sqrt();
    if far > f64::from(number("SW_RESTART_NEAR_MM", 300)) / 1000.0 || far.is_nan() {
        out.push(format!("{name}: {far:.3} m from {:.2?} to {:.2?}", one.position(), other.position()));
    }
    let player = name.starts_with("player");
    differ(name, &plain(one, player), &plain(other, player), out);
}

/// Reads a save back from its folder.
fn read(dir: &Path) -> Kept {
    let (world, bad) = save::load_world(&dir.join("world.bin")).unwrap().unwrap();
    assert_eq!(bad, 0);
    let (players, bad) = save::load(&dir.join("players.bin")).unwrap();
    assert_eq!(bad, 0);
    Kept { world, players, addons: std::fs::read(dir.join("addons.bin")).ok().map(|b| save::decode_addons(&b).unwrap().0) }
}

struct Dice(u64);

impl Dice {
    fn next(&mut self, below: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % below.max(1) as u64) as usize
    }
}

/// A save as an earlier version of the code wrote it, from one of today.
fn of_version(kept: &WorldSave, version: u32) -> Vec<u8> {
    const HEAD: usize = b"stormworks-rs world 1\n".len() + 4;
    let magic = |v: u32| (0x5357_4630 + v).to_le_bytes();
    let mut kept = kept.clone();
    let from = if version >= 6 { 8 } else { 5 };
    // What came with SWF8, empty: no clock, no tiles, nothing of a vehicle.
    let newest = if version >= 6 { 1 + 4 + 4 + 2 * kept.vehicles.len() } else { 0 };
    kept.weather_clock = None;
    kept.discovered.clear();
    kept.vehicles.iter_mut().for_each(|v| (v.state, v.bodies) = (None, None));
    if version < 6 {
        kept.scene = None;
        kept.vehicles.iter_mut().for_each(|v| v.id = 0);
    }
    if version < 5 {
        kept.addon_world = None;
    }
    if version == 6 {
        kept.scene.as_mut().unwrap().ropes = None;
    }
    let rods = 4 + kept.rods.len() * 132;
    if version < 4 {
        kept.vehicles.iter_mut().for_each(|v| v.ammunition = None);
        kept.researched.clear();
    }
    let whole = kept.encode();
    let mut body = whole[HEAD..whole.len() - 4].to_vec();
    let tag = body.windows(4).rposition(|w| w == magic(from)).unwrap();
    body[tag..tag + 4].copy_from_slice(&magic(version));
    let end = body.len() - rods;
    assert_eq!(body.drain(end - newest..end).filter(|b| *b != 0).count(), usize::from(newest > 0), "the count of the vehicles");
    if version == 6 || version < 5 {
        let at = body.len() - rods - 1;
        assert_eq!(body.remove(at), 0);
    }
    if version < 4 {
        // The count of the ammunition, an empty one a vehicle, the count of
        // the researched components.
        let len = 4 + 4 * kept.vehicles.len() + 4;
        let end = body.len() - rods;
        body.drain(end - len..end);
    }
    let mut out = whole[..HEAD - 4].to_vec();
    out.extend((body.len() as u32).to_le_bytes());
    out.extend(&body);
    let mut crc = !0u32;
    for b in &body {
        crc ^= u32::from(*b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 { crc >> 1 ^ 0xEDB8_8320 } else { crc >> 1 };
        }
    }
    out.extend((!crc).to_le_bytes());
    out
}

/// What the script last saw of the batteries and tanks of a vehicle.
fn levels(srv: &Srv, vehicle: &str) -> BTreeMap<String, f64> {
    let out = srv.global("out");
    out.split(';').filter(|l| l.starts_with(vehicle)).filter_map(|l| l.split_once('=')).map(|(k, v)| (k.to_owned(), v.parse().unwrap())).collect()
}

/// The same batteries as charged, and in the tanks as much together: those
/// joined by a pipe level out.
fn close(a: &BTreeMap<String, f64>, b: &BTreeMap<String, f64>) -> bool {
    let sums = |l: &BTreeMap<String, f64>| {
        let mut sums = BTreeMap::<String, f64>::new();
        l.iter().for_each(|(k, v)| *sums.entry(if k.contains("tank") { "tanks".into() } else { k.clone() }).or_default() += v);
        sums
    };
    a.keys().eq(b.keys()) && sums(a).values().zip(sums(b).values()).all(|(a, b)| (a - b).abs() <= 0.02 * a.abs().max(0.05))
}

/// The scene's vehicles as the script calls them.
const NAMES: [&str; 3] = ["tractor", "boat", "rig"];

/// Their ids: the world has some of its own.
fn ids(srv: &Srv) -> [u32; 3] {
    let world = srv.server.sessions().world().unwrap();
    [1, 2, 3].map(|n| world.records().find(|v| v.name == format!("vehicle_{n}")).unwrap().id)
}

/// Those of them that are loaded.
fn loaded(srv: &Srv) -> Vec<&'static str> {
    let world = srv.server.sessions().world().unwrap();
    NAMES.into_iter().zip(ids(srv)).filter(|(_, id)| world.spawned().iter().any(|v| v.id == *id)).map(|(name, _)| name).collect()
}

/// Plays until just these are loaded, and as the last came where the bodies
/// of each are.
fn until_loaded(srv: &mut Srv, players: &mut [Player], names: &[&str]) {
    let began = srv.server.sessions().network_tick();
    while loaded(srv) != names {
        srv.play(players, 1);
        assert!(srv.server.sessions().network_tick() - began < 600, "{:?} loaded, not {names:?}", loaded(srv));
    }
}

fn says(srv: &mut Srv, players: &mut [Player], word: &str) {
    players[0].asks.push(Request::SendChatMessage { text: word.as_bytes().to_vec() });
    srv.play(players, 1);
}

/// Where the bodies of a vehicle are and where a save has them.
fn bodies_off(srv: &mut Srv, kept: &Kept, vehicle: u32) -> f64 {
    let now = srv.keep().world;
    let of = |w: &WorldSave| w.vehicles.iter().find(|v| v.id == vehicle).unwrap().poses.clone();
    let (now, then) = (of(&now), of(&kept.world));
    assert_eq!(now.len(), then.len());
    now.iter().zip(&then).map(|(a, b)| moved(*a, *b).0).fold(0.0, f64::max)
}

fn rods(srv: &mut Srv) -> (usize, f64, f64) {
    let y: Vec<f64> = srv.keep().world.rods.iter().map(|r| r.transform[13]).collect();
    (y.len(), y.iter().copied().fold(f64::MAX, f64::min), y.iter().copied().fold(f64::MIN, f64::max))
}

/// The scene, a stop and a start: what is near and what was let go come back
/// as they were - tanks, batteries, damage, the places of every body, the
/// rods in the rig, the absent player's seat - with the weather's clock, the
/// discovered tiles and the addon's data; and the files before SWF8 are read.
#[test]
fn a_stop_and_a_start_lose_nothing() {
    let Some(dir) = folder("whole") else { return };
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    let lap = Instant::now();
    let mut srv = boot(&dir, true).unwrap();
    let mut players = vec![srv.join(1, 42), srv.join(2, 43)];
    srv.play(&mut players, 330);
    assert_eq!((srv.errors(), loaded(&srv)), (Vec::new(), NAMES.to_vec()));
    assert!(levels(&srv, "sea")["sea"] > 3000.0);
    let [tractor, boat, rig] = ids(&srv);
    let there = NAMES.map(|name| levels(&srv, name));
    assert!(there[1].iter().filter(|(k, _)| k.contains("battery")).all(|(_, v)| (0.2..0.3).contains(v)), "{there:?}");
    let sits = |srv: &Srv, id: u32| srv.server.sessions().seats().seat_of(id).map(|s| s.place.vehicle);
    let second = players.pop().unwrap();
    let absent = second.own.unwrap();
    assert_eq!(sits(&srv, absent), Some(boat));
    let in_rig = rods(&mut srv);
    assert!(in_rig.0 > 10, "{in_rig:?}");
    srv.leaves(second);
    until_loaded(&mut srv, &mut players, &["tractor"]);
    // Nobody is with the rig: its rods stay where they were.
    srv.play(&mut players, 120);
    let let_go = rods(&mut srv);
    assert!(let_go.0 == in_rig.0 && (let_go.1 - in_rig.1).abs() < 1.0 && (let_go.2 - in_rig.2).abs() < 1.0, "{in_rig:?}, then {let_go:?}");
    let there = [levels(&srv, "tractor"), there[1].clone(), there[2].clone()];
    let kept = srv.store();
    let world = &kept.world;
    assert!(world.vehicles.iter().filter(|v| [tractor, boat, rig].contains(&v.id)).all(|v| v.state.is_some() && v.bodies.is_some()));
    let damaged = |srv: &Srv| srv.server.sessions().world().unwrap().spawned().iter().find(|v| v.id == tractor).unwrap().logic.as_ref().unwrap().damage().values().filter(|v| v.2 > 0).count();
    let hurt = damaged(&srv);
    assert!(hurt > 20 && !world.discovered.is_empty(), "{hurt} damaged");
    drop(srv);
    println!("restart: played and saved in {:.1} s", lap.elapsed().as_secs_f64());

    // The file is what was saved, and what a start makes of it is the same
    // but for the ids of the rods and the players.
    let mut file = read(&dir.join("saves/restart"));
    assert_eq!(differences(&kept, &file), Vec::<String>::new());
    let mut srv = boot(&dir, true).unwrap();
    let mut now = srv.keep();
    let next = |k: &mut Kept| std::mem::take(&mut k.world.scene.as_mut().unwrap().next_object_id);
    assert!(next(&mut now) >= next(&mut file));
    assert_eq!(differences(&file, &now), Vec::<String>::new());
    assert_eq!(srv.global("created"), "false");

    let mut players = vec![srv.join(1, 42)];
    until_loaded(&mut srv, &mut players, &["tractor"]);
    assert!(bodies_off(&mut srv, &kept, tractor) < 0.1, "{:?}", bodies_off(&mut srv, &kept, tractor));
    srv.play(&mut players, 100);
    assert_eq!(damaged(&srv), hurt);
    // Its engine fills its manifold anew (4 units at most), which the
    // original's state file does not have either (`sub_1403B1F90`).
    let now = levels(&srv, "tractor");
    assert!(now.keys().eq(there[0].keys()) && now.iter().zip(&there[0]).all(|((_, now), (_, then))| (0.0..=40.0).contains(&(then - now)) && *now >= 0.5 * then), "{:?}, then {now:?}", there[0]);
    // Around him nothing is new on the map.
    assert_eq!(players[0].told.iter().filter(|(_, item)| item.type_id == 73).count(), 0);
    // He goes to the boat, which stood let go in the save.
    let absent = srv.server.characters_to_keep().iter().find(|c| c.0 == 43).unwrap().1.id as u32;
    for round in ["after the start", "let go and loaded again"] {
        assert_eq!(sits(&srv, absent), None);
        says(&mut srv, &mut players, "?sea");
        until_loaded(&mut srv, &mut players, &["boat", "rig"]);
        if round == "after the start" {
            assert!(bodies_off(&mut srv, &kept, boat) < 0.1 && bodies_off(&mut srv, &kept, rig) < 0.1);
        }
        srv.play(&mut players, 60);
        let (in_boat, in_the_rig, now) = (levels(&srv, "boat"), levels(&srv, "rig"), rods(&mut srv));
        assert!(close(&in_boat, &there[1]), "{round}: {:?}, then {in_boat:?}", there[1]);
        assert!(in_the_rig.keys().eq(there[2].keys()), "{round}");
        assert!(now.0 == in_rig.0 && (now.1 - in_rig.1).abs() < 1.5, "{round}: {in_rig:?}, then {now:?}");
        assert_eq!(sits(&srv, absent), Some(boat), "{round}");
        says(&mut srv, &mut players, "?home");
        until_loaded(&mut srv, &mut players, &["tractor"]);
    }
    println!("restart: started again and played by {:.1} s", lap.elapsed().as_secs_f64());

    // The same save as each version before wrote it.
    for version in [7, 6, 5, 4, 3] {
        let (old, bad) = WorldSave::decode(&of_version(&kept.world, version)).unwrap();
        assert_eq!((bad, old.vehicles.len(), old.weather_clock), (0, kept.world.vehicles.len(), None), "SWF{version}");
        if version != 7 {
            assert_eq!(old.scene.is_some(), version > 5);
            continue;
        }
        std::fs::write(dir.join("saves/restart/world.bin"), of_version(&kept.world, version)).unwrap();
        let mut srv = boot(&dir, true).unwrap();
        let mut players = vec![srv.join(1, 42)];
        until_loaded(&mut srv, &mut players, &["tractor"]);
        assert!(bodies_off(&mut srv, &kept, tractor) < 0.1, "its bodies' places were in it");
    }
    println!("restart: done by {:.1} s", lap.elapsed().as_secs_f64());
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A vehicle that a batch of the streamer took in with another keeps
/// `is_first_spawn` ([`crate::streamer`]). Used and let go it is not as new:
/// a start brings back what the run itself would load again.
#[test]
fn a_vehicle_a_batch_took_in_is_kept_as_it_was_used() {
    let Some(dir) = folder("batch") else { return };
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    // From where the second player first is, the rig is near enough to be
    // loaded and the boat beside it is not.
    let script = SCRIPT
        .replace("server.setPlayerPos(2, at(sea, 8, -30))", "server.setPlayerPos(2, at(sea, 8, 0))")
        .replace("at(sea, 1, 0)) put(\"rig\", 3, at(sea + 100, 12, 0))", "at(sea + 1903, 1, 0)) put(\"rig\", 3, at(sea + 1897, 12, 0))")
        .replace("at(g_savedata.sea, 8, -30)", "at(g_savedata.sea + 1890, 8, -30)")
        .replace("elseif t == 160 then", "elseif t == 130 then server.setPlayerPos(2, at(g_savedata.sea + 1890, 8, -30))\n  elseif t == 260 then");
    std::fs::write(dir.join("rom/data/missions/scene/script.lua"), script).unwrap();
    let mut srv = boot(&dir, true).unwrap();
    let mut players = vec![srv.join(1, 42), srv.join(2, 43)];
    srv.play(&mut players, 400);
    let boat = ids(&srv)[1];
    let first = |srv: &Srv| srv.server.sessions().world().unwrap().records().find(|v| v.id == boat).unwrap().first_spawn;
    assert_eq!((loaded(&srv), srv.errors()), (NAMES.to_vec(), Vec::new()));
    assert!(first(&srv), "the batch took it in");
    let there = levels(&srv, "boat");
    assert!(there.iter().filter(|(k, _)| k.contains("battery")).all(|(_, v)| (0.2..0.3).contains(v)), "{there:?}");
    // Its batteries as they were; and its next load being a first spawn,
    // fuel for one more on top of what was left (0x140538AF0).
    let gone_to = |srv: &mut Srv, players: &mut [Player], what: &str| {
        says(srv, players, "?sea");
        until_loaded(srv, players, &["boat", "rig"]);
        srv.play(players, 60);
        let now = levels(srv, "boat");
        let tanks = |l: &BTreeMap<String, f64>| l.iter().filter(|(k, _)| k.contains("tank")).map(|(_, v)| v).sum::<f64>();
        assert!(now.iter().filter(|(k, _)| k.contains("battery")).all(|(k, v)| (v - there[k]).abs() < 0.01), "{what}: {there:?}, then {now:?}");
        assert!(tanks(&now) > tanks(&there) + 100.0, "{what}: {there:?}, then {now:?}");
        now
    };
    let mut after = Vec::new();
    // Saved while it is loaded and once it was let go.
    for let_go in [false, true] {
        if let_go {
            let second = players.pop().unwrap();
            srv.leaves(second);
            until_loaded(&mut srv, &mut players, &["tractor"]);
        }
        let kept = srv.store();
        let of = kept.world.vehicles.iter().find(|v| v.id == boat).unwrap();
        assert!(of.to_load && of.state.is_some() && of.bodies.is_some(), "let go: {let_go}");
        let mut again = boot(&dir, true).unwrap();
        assert!(first(&again));
        let mut player = vec![again.join(1, 42)];
        until_loaded(&mut again, &mut player, &["tractor"]);
        assert!(bodies_off(&mut again, &kept, boat) < 0.001);
        after.push(gone_to(&mut again, &mut player, "after a start"));
    }
    // And as the run itself goes on.
    let on = gone_to(&mut srv, &mut players, "in the run");
    assert!(after.iter().all(|now| close(now, &on)), "{after:?}, not {on:?}");
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A static beam with a winch, its hook and load on a body of their own
/// below it, and doors: one that electricity moves, two moved by hand.
fn moving_parts() -> String {
    let part = |d: &str, attributes: &str, [x, y, z]: [i32; 3]| format!("<c d=\"{d}\"><o r=\"1,0,0,0,1,0,0,0,1\" {attributes}><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
    let beam: String = (-3..=3).map(|x| part("01_block", "", [x, 0, -1])).collect();
    let doors = part("hatch", "", [20, 0, 0]) + &part("door_manual_sliding_small", "", [40, 0, 0]) + &part("door_manual_small", "", [60, 0, 0]);
    let load = part("winch_b", "", [0, 1, 2]) + &part("01_block_weight", "", [0, 1, 3]) + &part("01_block_weight", "", [0, 1, 4]);
    format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<vehicle data_version=\"3\" is_static=\"true\" bodies_id=\"3\"><authors/><bodies><body unique_id=\"1\"><components>{beam}{}{doors}</components></body><body unique_id=\"2\"><components>{load}</components></body></bodies><logic_node_links/></vehicle>",
        part("winch_a", "input_velocity=\"1\"", [0; 3])
    )
}

/// How far a vehicle's cable is out, how far each door is open, and where
/// its last body is.
fn parts_of(srv: &Srv, vehicle: u32) -> (f32, Vec<f32>, f64) {
    let v = srv.server.sessions().world().unwrap().spawned().iter().find(|v| v.id == vehicle).unwrap();
    let moving = v.logic.as_ref().unwrap().moving();
    (moving.winches[0].state.cable_position, moving.doors.iter().map(|d| d.share()).collect(), v.poses.last().unwrap().0[1])
}

/// A load let down on its winch hangs where it hung, and what was open
/// without electricity to move it stays open: let go and loaded again, and
/// after a start.
#[test]
fn a_hanging_load_and_open_doors_stay_as_they_were() {
    let Some(dir) = folder("parts") else { return };
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    let addon = dir.join("rom/data/missions/scene");
    std::fs::write(addon.join("vehicle_2.xml"), moving_parts()).unwrap();
    let script = SCRIPT.replace("put(\"boat\", 2, at(sea, 1, 0)) put(\"rig\", 3, at(sea + 100, 12, 0))", "put(\"boat\", 2, at(sea, 60, 0))").replace("elseif t == 160", "elseif t == -1").replace("if word == \"?home\"", "if word == \"?dark\" then server.setGameSetting(\"infinite_batteries\", false) end\n  if word == \"?home\"");
    std::fs::write(addon.join("script.lua"), script).unwrap();
    let electricity = |on: bool| {
        let path = dir.join("server_config.xml");
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::write(&path, text.replace(&format!("infinite_batteries=\"{}\"", !on), &format!("infinite_batteries=\"{on}\""))).unwrap();
    };
    electricity(true);
    let mut srv = boot(&dir, true).unwrap();
    let mut players = vec![srv.join(1, 42), srv.join(2, 43)];
    srv.play(&mut players, 90);
    let world = |srv: &Srv| srv.server.sessions().world().unwrap().spawned().iter().find(|v| v.name == "vehicle_2").map(|v| v.id);
    let id = world(&srv).unwrap();
    // All opened, the cable run out for some seconds; then no electricity.
    for tick in 0..700 {
        if tick == 640 {
            says(&mut srv, &mut players, "?dark");
        }
        let v = srv.s().world_mut().unwrap().spawned_mut().iter_mut().find(|v| v.id == id).unwrap();
        let logic = v.logic.as_mut().unwrap();
        if tick == 0 {
            logic.set_manual_door(0, [40, 0, 0], true);
            logic.set_manual_door(0, [60, 0, 0], true);
        }
        let hatch: Vec<u32> = logic.moving().doors.iter().filter(|d| d.params.drive == sw_core::door::Drive::Input).map(|d| d.input).collect();
        let down = logic.moving().winches[0].down;
        let (bools, _, _) = logic.values_mut();
        hatch.into_iter().for_each(|input| bools[input as usize] = tick < 640);
        bools[down as usize] = tick < 500;
        srv.play(&mut players, 1);
    }
    let was = parts_of(&srv, id);
    assert!(was.0 > 1.5 && was.1.len() == 3 && was.1.iter().all(|share| *share > 0.9), "{was:?}");
    let same = |srv: &mut Srv, players: &mut [Player], what: &str| {
        for ticks in [1, 10, 60, 200] {
            srv.play(players, ticks);
            let now = parts_of(srv, id);
            let doors = now.1.iter().zip(&was.1).all(|(a, b)| (a - b).abs() < 0.05);
            assert!((now.0 - was.0).abs() < 0.01 && (now.2 - was.2).abs() < 0.1 && doors, "{what}, {ticks} tick(s) on: {was:?}, then {now:?}");
        }
    };
    let second = players.pop().unwrap();
    srv.leaves(second);
    while world(&srv).is_some() {
        srv.play(&mut players, 1);
    }
    srv.store();
    let back = |srv: &mut Srv, players: &mut [Player], what: &str| {
        says(srv, players, "?sea");
        let began = srv.server.sessions().network_tick();
        while world(srv).is_none() {
            srv.play(players, 1);
            assert!(srv.server.sessions().network_tick() - began < 600, "{what}");
        }
        same(srv, players, what);
    };
    back(&mut srv, &mut players, "let go and loaded again");
    drop(srv);
    electricity(false);
    let mut srv = boot(&dir, true).unwrap();
    let mut players = vec![srv.join(1, 42)];
    srv.play(&mut players, 60);
    back(&mut srv, &mut players, "after a start");
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A world that does not read goes aside with the addons' data of the same
/// save, as often as it happens; who sat in it stands in the new one, and
/// the run saves.
#[test]
fn a_damaged_world_is_put_aside_whole() {
    let Some(dir) = folder("damaged") else { return };
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    let saves = dir.join("saves/restart");
    let mut srv = boot(&dir, true).unwrap();
    let mut players = vec![srv.join(1, 42)];
    srv.play(&mut players, 5);
    let mut kept = srv.keep();
    let sw_proto::object::Body::Character { vitals, .. } = &mut kept.players[0].1.body else { panic!() };
    (vitals.attach.vehicle_seat.vehicle_id, vitals.attach.vehicle_seat.is_attached) = (1, true);
    for aside in ["bad", "bad2"] {
        std::fs::create_dir_all(&saves).unwrap();
        save::store(&saves.join("players.bin"), &kept.players).unwrap();
        save::write_save(&saves.join("world.bin"), &kept.world, &saves.join("world.bin"), &save::Beside { addons: kept.addons.clone(), ..Default::default() }).unwrap();
        let whole = std::fs::read(saves.join("world.bin")).unwrap();
        let data = std::fs::read(saves.join("addons.bin")).unwrap();
        std::fs::write(saves.join("world.bin"), &whole[..whole.len() / 2]).unwrap();
        let mut srv = boot(&dir, true).unwrap();
        assert!(srv.writable && srv.players_kept && srv.global("created") == "true");
        assert_eq!(std::fs::read(saves.join(format!("world.bin.{aside}"))).unwrap(), whole[..whole.len() / 2]);
        assert_eq!(std::fs::read(saves.join(format!("addons.bin.{aside}"))).unwrap(), data);
        let players = srv.server.characters_to_keep();
        let sw_proto::object::Body::Character { vitals, .. } = &players[0].1.body else { panic!() };
        assert_eq!(vitals.attach.vehicle_seat, Default::default());
        srv.store();
        read(&saves);
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// How long the tick waits for a save: `SW_RESTART_FILES` names a folder of
/// vehicle files, `SW_RESTART_NAMES` those to spawn, `name*count` by commas,
/// `SW_RESTART` a server folder to do it in.
#[test]
#[ignore = "a measurement"]
fn restart_time_of_a_save() {
    let (Ok(files), Ok(names)) = (std::env::var("SW_RESTART_FILES"), std::env::var("SW_RESTART_NAMES")) else { return };
    let Some(mut dir) = folder("time") else { return };
    if let Ok(base) = std::env::var("SW_RESTART") {
        let _ = std::fs::remove_dir_all(&dir);
        dir.set_extension("base");
        copy(Path::new(&base), &dir);
    }
    let mut srv = boot(&dir, std::env::var_os("SW_RESTART_ADDONS").is_some()).unwrap();
    srv.server.set_vehicle_library(crate::vehicle::Library::new(files));
    let mut players = vec![srv.join(1, 42)];
    players[0].listens = false;
    srv.play(&mut players, 60);
    let mut count = 0;
    for one in names.split(',') {
        let (name, times) = one.split_once('*').unwrap_or((one, "1"));
        for _ in 0..times.parse::<u32>().unwrap() {
            players[0].asks.push(Request::SendChatMessage { text: format!("?vehicle {name}").into_bytes() });
            srv.play(&mut players, 2);
            count += 1;
        }
    }
    srv.play(&mut players, 120);
    srv.said.iter().filter(|l| l.contains("rror")).take(5).for_each(|l| println!("restart: {l}"));
    let mut worst = [0f64; 4];
    let mut last = None;
    for _ in 0..5 {
        let t = Instant::now();
        let characters = srv.server.characters_to_keep();
        let a = t.elapsed().as_secs_f64() * 1000.0;
        let t = Instant::now();
        let world = srv.server.world_to_keep(None, &[]).unwrap();
        let b = t.elapsed().as_secs_f64() * 1000.0;
        let t = Instant::now();
        let tick = srv.tick(&[]);
        let c = t.elapsed().as_secs_f64() * 1000.0;
        drop(tick);
        let own = srv.save_dir.join("world.bin");
        let t = Instant::now();
        let written = save::write_save(&own, &world, &own, &save::Beside { players: Some(characters), ..Default::default() }).unwrap();
        let d = t.elapsed().as_secs_f64() * 1000.0;
        for (w, v) in worst.iter_mut().zip([a, b, c, d]) {
            *w = w.max(v);
        }
        last = Some((world.vehicles.len(), written.bytes));
    }
    println!("restart: {count} spawn(s), (vehicles, bytes) {last:?}: worst of 5, ms: players' file {:.2}, copy of the world {:.2}, a tick {:.2}, writing on the saver's thread {:.1}", worst[0], worst[1], worst[2], worst[3]);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A vehicle of one part for every definition of the game: whatever its
/// state holds is read into a new one's logic and written by it again.
#[test]
fn every_part_takes_back_the_state_it_wrote() {
    let Some(rom) = rom() else { return };
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let mut names: Vec<String> = std::fs::read_dir(rom.join("data/definitions")).unwrap().flatten().filter_map(|e| Some(e.file_name().to_str()?.strip_suffix(".xml")?.to_owned())).collect();
    names.sort();
    let mut dice = Dice(0x1234_5678_9ABC_DEF1);
    let (mut parts, mut bytes) = (0, 0);
    let mut others = BTreeMap::<(u32, usize), (usize, String)>::new();
    for name in &names {
        let text = format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<vehicle data_version=\"3\" bodies_id=\"1\"><authors/><bodies><body unique_id=\"1\"><components><c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"0\" y=\"0\" z=\"0\"/></o></c><c d=\"01_block_weight\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"20\" y=\"0\" z=\"0\"/></o></c></components></body></bodies><logic_node_links/></vehicle>\n"
        );
        let Ok(definition) = crate::vehicle::Definition::parse(&text, Some(&mut catalog)) else { continue };
        let fresh = || {
            let mut v = crate::vehicle::Vehicle::new(1, 1, "part", definition.clone(), Default::default());
            v.wake(sw_core::drive::Signs::default());
            v
        };
        let mut one = fresh();
        let (Some(state), Some(logic)) = (&one.state, &one.logic) else { continue };
        let written = state.written_by(logic);
        let Some(mut kept) = one.state_to_keep() else { continue };
        for (b, _) in kept.block.iter_mut().zip(&written).filter(|(_, w)| **w) {
            *b = dice.next(2) as u8;
        }
        parts += 1;
        bytes += written.iter().filter(|w| **w).count();
        assert!(one.take_state(&kept), "{name}");
        let again = one.state_to_keep().unwrap();
        let class = catalog.get(name).map_or(0, |d| d.class);
        for (at, _) in kept.block.iter().zip(&again.block).enumerate().filter(|(_, (a, b))| a != b) {
            let e = others.entry((class, at)).or_insert((0, name.clone()));
            e.0 += 1;
        }
        // And what it wrote then stays.
        let mut two = fresh();
        assert!(two.take_state(&again));
        let last = two.state_to_keep().unwrap();
        assert!(last == again, "{name}");
    }
    assert!(parts > 700 && bytes > 60_000, "{parts} part(s), {bytes} byte(s) of state");
    // What is written of something else: a propeller's and a camera's inputs held to -1..1 (2, 42), an
    // engine's starter and throttle once more (5), a receiver's channel
    // once more (45), and of a modular engine (52) that it fired, which is a
    // flag of four bytes, and the clutch of what is none.
    others.retain(|(class, at), _| {
        !matches!((class, at), (2, 4..=11) | (5, 4..=8 | 66..=70) | (42, 364..=371) | (45, 24..=27) | (52, 4..=7 | 162..=165 | 174..=177 | 230..=233))
    });
    assert_eq!(others, BTreeMap::new());
}
