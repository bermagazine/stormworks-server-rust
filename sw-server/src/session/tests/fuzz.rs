//! A seeded fuzzer of what a client can send, against the whole server
//! (`Server` over a `MemoryLink`) with a made world, Bullet, the game's
//! files and its addons, the flags as on the public server.
//!
//! `cargo test -p sw-server --lib -- --ignored --nocapture fuzz_requests`
//! with `SW_GAME_ROM`; by environment: `FUZZ_SEED`, `FUZZ_TICKS`,
//! `FUZZ_PATIENT` (1: with the share of a tick a client has, as every odd
//! seed; 0: all that comes is handled at once),
//! `FUZZ_LOG` (what was sent, written before it is handled; for
//! `FUZZ_REPLAY`), `FUZZ_ONLY` / `FUZZ_SKIP` (request types), `FUZZ_BARE=1`
//! (no addons), `FUZZ_SLOW` (ms of a tick worth a line), `FUZZ_HANG` (s
//! of a tick that ends the run), `FUZZ_FAST` (the threshold of
//! `--fast-contacts`), `FUZZ_BENCH` (vehicles made at random for the
//! workbench), `FUZZ_LOOK` (how often the state is compared per type; 0
//! when times matter). `FUZZ_FLOOD=1` sends one request of each type
//! `FUZZ_TIMES` times in one packet instead, as `FUZZ_ACCOUNT`.

use super::*;
use crate::server::Server;
use std::cell::RefCell;
use std::collections::{BTreeMap, VecDeque};
use std::io::Write as _;
use std::rc::Rc;
use std::sync::atomic::Ordering::Relaxed;
use std::time::{Duration, Instant};
use sw_net::memory::MemoryLink;

use crate::soak::{alone, doing, idle, longer, number, os, watch, what, worked, Rng, AT};

const ADMIN: u64 = 1001;
const AUTH: u64 = 1002;
const PLAIN: u64 = 1003;
const COMER: u64 = 1004;
const HONEST: u64 = 2001;
const HOSTILE: [u64; 4] = [ADMIN, AUTH, PLAIN, COMER];

/// What each request type did, by sender's packets as handled.
#[derive(Default, Clone)]
pub(super) struct Seen {
    pub n: u64,
    /// Events, answers or bulk to anybody.
    pub told: u64,
    /// Something of the server's own changed (looked at for the first few).
    pub state: u64,
    pub looked: u64,
    pub time: Duration,
    pub most: Duration,
}

#[derive(Default)]
struct Notes {
    on: bool,
    look: u64,
    /// The time spent looking, not the server's.
    spent: Duration,
    seen: BTreeMap<u32, Seen>,
    /// Requests over 20 ms: type, ms, body.
    slow: Vec<(u32, u128, Vec<u8>)>,
}

thread_local!(static NOTES: RefCell<Notes> = RefCell::new(Notes::default()));
struct Hash(u64);

impl std::fmt::Write for Hash {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        for b in s.bytes() {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x100_0000_01B3);
        }
        Ok(())
    }
}

/// How much was told to anybody so far this tick.
fn told(s: &Sessions) -> usize {
    s.peers.iter().map(|p| p.events.len() + p.queue.len() + p.bulk.len() + p.raw.len()).sum()
}

/// What the server keeps, without what is only told.
fn state(s: &Sessions, vehicle: Option<u32>) -> u64 {
    use std::fmt::Write;
    let mut h = Hash(0xCBF2_9CE4_8422_2325);
    for p in &s.peers {
        let _ = write!(h, "{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{}{}{:?}", p.character, p.transform, p.world_at, p.animation, p.stats, p.workbench, p.scope, p.waiting_since_ms, p.talking, p.asleep, p.radio);
    }
    let _ = write!(h, "{:?}{:?}{:?}{}{}{}{}", s.loose, s.seats, s.begun, s.meteors.len(), s.time_of_day, s.time_stands, s.money);
    let w = &s.sky.weather;
    let _ = write!(h, "{:?}{:?}{}{}{}{:?}", w.event_90(), w.tornadoes, w.override_weather, w.override_wind, s.lightning.countdown, s.day_length_asked);
    let _ = write!(h, "{:?}{:?}{}{:?}", s.wildlife.fish, s.fish_lures, s.owned.len(), s.projectiles);
    let _ = write!(h, "{:?}{:?}{:?}{}{}", s.kicks, s.access_changes, s.anglers, s.contamination.len(), s.preparing());
    let _ = write!(h, "{:?}{:?}{:?}", s.save_asked, s.reload_asked, s.world.as_ref().and_then(World::settings));
    if let Some(w) = &s.world {
        for v in w.spawned() {
            let _ = write!(h, "{},", v.id);
        }
        if let Some(v) = vehicle.and_then(|id| w.spawned().iter().find(|v| v.id == id)) {
            let _ = write!(h, "{:?}{:?}", v.logic, v.record);
        }
    }
    h.0
}

pub(crate) struct Began {
    type_id: u32,
    body: Vec<u8>,
    at: Instant,
    told: usize,
    state: Option<u64>,
    vehicle: Option<u32>,
    unhandled: u64,
}

/// Before a request is handled (called by `Sessions::handle_packet`).
pub(crate) fn began(s: &Sessions, r: &Request) -> Option<Began> {
    let type_id = r.type_id();
    AT.store(u64::from(type_id), Relaxed);
    let on = Instant::now();
    NOTES.with_borrow_mut(|n| {
        n.on.then(|| {
            let body = match r {
                Request::Other { body, .. } => body.clone(),
                _ => Vec::new(),
            };
            let vehicle = body.first_chunk().map(|b| u32::from_le_bytes(*b));
            let look = n.seen.get(&type_id).is_none_or(|e| e.looked < n.look);
            let (told, state) = (told(s), look.then(|| state(s, vehicle)));
            n.spent += on.elapsed();
            Began { type_id, vehicle, told, state, unhandled: s.counters.unhandled_requests, body, at: Instant::now() }
        })
    })
}

/// After it.
pub(crate) fn ended(s: &Sessions, began: Option<Began>) {
    AT.store(0, Relaxed);
    let Some(b) = began else { return };
    let took = b.at.elapsed();
    let on = Instant::now();
    NOTES.with_borrow_mut(|n| {
        let e = n.seen.entry(b.type_id).or_default();
        e.n += 1;
        e.time += took;
        e.most = e.most.max(took);
        if s.counters.unhandled_requests == b.unhandled && told(s) != b.told {
            e.told += 1;
        }
        if let Some(before) = b.state {
            e.looked += 1;
            e.state += u64::from(state(s, b.vehicle) != before);
        }
        if took > Duration::from_millis(20) {
            n.slow.push((b.type_id, took.as_millis(), b.body[..b.body.len().min(200)].to_vec()));
        }
        n.spent += on.elapsed();
    });
}

/// A component of a vehicle, where a hand finds it.
#[derive(Clone)]
struct Comp {
    body: u32,
    cell: [i32; 3],
    class: u32,
}

#[derive(Default)]
struct View {
    vehicles: Vec<(u32, Rc<Vec<Comp>>, [f64; 3])>,
    objects: Vec<(u32, u32, [f64; 3], Item)>,
    /// Characters of the players, NPCs, animals and creatures.
    players: Vec<u32>,
    people: Vec<u32>,
    fish: Vec<(u32, u32, [f64; 3])>,
    trees: Vec<u32>,
    sitting: Vec<(u32, u32, u32, [i32; 3])>,
    /// By account: the peer, its character, where it is.
    me: HashMap<u64, (u16, u32, [f64; 3])>,
}

use sw_proto::object::Item;

/// The world everything happens in.
struct Rig {
    server: Server<MemoryLink, AnyTicket>,
    now: u64,
    log: Option<std::io::BufWriter<std::fs::File>>,
    comps: HashMap<u32, Rc<Vec<Comp>>>,
    gone: VecDeque<u32>,
    names: Vec<String>,
    areas: Vec<Vec<u8>>,
    bench: Vec<Vec<u8>>,
    spawn: [f64; 3],
    sent_in: u64,
    wall: Duration,
}

pub(super) fn flags() {
    use sw_core::logic::screens;
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    crate::motion::LIVE_VIDEO.store(true, Relaxed);
    screens::DRAW_NEAR.store(screens::NEAR, Relaxed);
    sw_script::TIME_LIMIT_MS.store(50, Relaxed);
    sw_core::chip::LUA_GUARD.store(true, Relaxed);
    crate::sparse::SCRIPTS_NEAR.store(100, Relaxed);
    sw_core::space::backend::FAST_CONTACTS.store(number("FUZZ_FAST", 0.25f64).to_bits(), Relaxed);
    crate::physics::LOGIC_THREADS.store(4, Relaxed);
}

/// The game's components on a grid, some of every class, as documents.
fn zoo(rom: &std::path::Path, catalog: &mut Catalog) -> (Vec<String>, Vec<String>) {
    let mut names: Vec<String> = std::fs::read_dir(rom.join("data/definitions"))
        .unwrap()
        .flatten()
        .filter_map(|e| Some(e.file_name().to_str()?.strip_suffix(".xml")?.to_owned()))
        .collect();
    names.sort();
    let mut by_class: BTreeMap<u32, Vec<String>> = BTreeMap::new();
    for n in names {
        if let Ok(d) = catalog.get(&n) {
            by_class.entry(d.class).or_default().push(n);
        }
    }
    let mut chosen = Vec::new();
    for (class, list) in &by_class {
        let most = match class {
            1 | 8 | 13 | 17 | 19 | 20 | 22 | 27 | 48 | 49 | 50 | 51 | 58 | 59 | 63 | 64 => 20,
            32 | 44 | 53 => 24,
            0 | 7 | 9 | 28 => 1,
            _ => 3,
        };
        let step = list.len().div_ceil(most).max(1);
        chosen.extend(list.iter().step_by(step).cloned());
    }
    let mut documents = Vec::new();
    for part in chosen.chunks(90) {
        // Along a floor of blocks, so that it is one body.
        let (mut x, mut z, mut row) = (0i32, 0i32, 0i32);
        let mut text = String::new();
        let mut floor = std::collections::BTreeSet::new();
        for n in part {
            let d = catalog.get(n).unwrap();
            let (lo, hi) = (d.voxel_min, d.voxel_max);
            let size = [hi[0] - lo[0] + 1, hi[1] - lo[1] + 1, hi[2] - lo[2] + 1];
            if x + size[0] > 60 {
                x = 0;
                z += row + 1;
                row = 0;
            }
            let at = [x - lo[0], 1 - lo[1], z - lo[2]];
            text.push_str(&format!("<c d=\"{n}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{}\" y=\"{}\" z=\"{}\"/></o></c>", at[0], at[1], at[2]));
            for k in 0..=size[0] {
                floor.insert((x + k, z));
            }
            x += size[0] + 1;
            row = row.max(size[2]);
        }
        for k in 0..=z + row {
            floor.insert((0, k));
        }
        for (fx, fz) in floor {
            text.push_str(&format!("<c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{fx}\" y=\"0\" z=\"{fz}\"/></o></c>"));
        }
        documents.push(format!("<?xml version=\"1.0\" encoding=\"UTF-8\"?><vehicle data_version=\"3\" bodies_id=\"5\"><authors/><bodies><body unique_id=\"5\"><components>{text}</components></body></bodies><logic_node_links/></vehicle>"));
    }
    (documents, chosen)
}

/// How many bytes a part of this kind has of its own when all are noughts.
/// Without any it is taken as well, as one whose settings are not there.
pub(super) fn settings(catalog: &mut Catalog, kind: &str) -> usize {
    let whole = |n: &usize| {
        let sent = workbench_vehicle(&[(kind, [0, 0, 0], vec![0; *n])]);
        sw_core::binary::to_xml_of(&sent, catalog).is_ok_and(|t| t.passed_over.is_empty())
    };
    (1..600).find(whole).unwrap_or(0)
}

impl Rig {
    fn new(seed: u64, bare: bool) -> Option<Rig> {
        let rom = crate::session::lab::Lab::rom()?;
        flags();
        let folder = rom.parent().unwrap().to_path_buf();
        let mut playlists: Vec<String> = std::fs::read_dir(rom.join("data/missions")).unwrap().flatten().map(|e| format!("rom/data/missions/{}", e.file_name().to_str().unwrap())).collect();
        playlists.sort();
        let some = std::env::var("FUZZ_ADDONS").unwrap_or_else(|_| "default_ai,default_creatures,default_natural_disasters,dlc_weapons_ai,default_elevators,default_fish_survey,default_forest_fire_missions,default_paths,default_mission_locations".into());
        playlists.retain(|p| some == "all" || some.split(',').any(|s| p.ends_with(&format!("/{s}"))));
        let mut r = Rng(seed ^ 0xABCD);
        let cfg = ServerConfig {
            admins: vec![ADMIN],
            authorized: vec![AUTH],
            infinite_money: r.chance(0.5),
            settings_menu_lock: r.chance(0.7),
            vehicle_damage: r.chance(0.5),
            player_damage: r.chance(0.5),
            npc_damage: r.chance(0.5),
            starting_currency: 1_000_000,
            dlc_weapons: true,
            dlc_arid: true,
            dlc_space: true,
            seed: 7,
            playlists: if bare { Vec::new() } else { playlists },
            ..ServerConfig::default()
        };
        let _ = sw_core::constants::load(&rom);
        let started = Instant::now();
        let mut world = crate::generate::generate(&rom, &crate::generate::Plan::of(&cfg, 0)).expect("a world");
        world.set_settings(&cfg.game_settings(0)).unwrap();
        world.set_starting_currency(cfg.starting_currency);
        world.set_wildlife_enabled(cfg.wildlife_enabled).unwrap();
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let mut mine = catalog.clone();
        let mut server = Server::new(cfg, MemoryLink::new(), AnyTicket);
        server.set_event_flags(0);
        server.set_mods(&folder);
        server.set_vehicle_library(crate::vehicle::Library::new(rom.join("data/preset_vehicles_advanced")));
        server.set_definitions(catalog.clone());
        server.prepare_off_tick(2);
        let spawn = world.spawn_position();
        // The names of the edit areas about the start.
        let mut areas = Vec::new();
        for (x, y, name) in world.tiles() {
            if (f64::from(x) * 1000.0 - spawn[0]).abs() < 700.0 && (f64::from(y) * 1000.0 - spawn[2]).abs() < 700.0 {
                let file = rom.join(name.trim_start_matches("rom/"));
                let text = std::fs::read_to_string(&file).unwrap_or_default();
                for p in text.split("<edit_area ").skip(1) {
                    if let Some(id) = p.split("id=\"").nth(1).and_then(|p| p.split('"').next()) {
                        areas.push(id.as_bytes().to_vec());
                    }
                }
            }
        }
        println!("world made: {:.1} s", started.elapsed().as_secs_f64());
        server.set_world(world);
        server.set_game(Some(rom.as_path()));
        server.set_physics(Some(rom.clone()));
        println!("physics: {:.1} s", started.elapsed().as_secs_f64());
        server.load_addons(&folder);
        println!("addons: {:.1} s", started.elapsed().as_secs_f64());
        // Vehicles as a workbench sends them.
        let mut bench = vec![workbench_vehicle(&[("01_block", [0, 0, 0], vec![0; settings(&mut mine, "01_block")])])];
        let kinds: Vec<(&str, usize)> = ["01_block", "seat", "button_push", "rope_hook", "handle", "connector_small", "battery_small", "engine", "steam_coal_duct", "lobster_pot", "door_manual", "microprocessor", "inventory_equipment_c4"]
            .iter()
            .map(|k| (*k, settings(&mut mine, k)))
            .collect();
        println!("binary kinds: {kinds:?}; areas {:?}", areas.iter().map(|a| String::from_utf8_lossy(a)).collect::<Vec<_>>());
        bench.push(workbench_vehicle(&kinds.iter().enumerate().map(|(i, (k, n))| (*k, [i as i32 * 3, 0, 0], vec![0; *n])).collect::<Vec<_>>()));
        // And some of any components with their settings changed at random,
        // as far as they can still be read.
        let mut names: Vec<String> = std::fs::read_dir(rom.join("data/definitions")).unwrap().flatten().filter_map(|e| Some(e.file_name().to_str()?.strip_suffix(".xml")?.to_owned())).collect();
        names.sort();
        let mut lengths = HashMap::<String, usize>::default();
        for _ in 0..number("FUZZ_BENCH", 10) {
            let mut parts: Vec<(String, [i32; 3], Vec<u8>)> = vec![("01_block".into(), [0, 0, 0], vec![0; settings(&mut mine, "01_block")])];
            for i in 0..1 + r.below(14) {
                let name = r.of(&names).cloned().unwrap();
                let n = *lengths.entry(name.clone()).or_insert_with(|| settings(&mut mine, &name));
                let mut data = vec![0u8; n];
                for _ in 0..r.below(12) {
                    let mut changed = data.clone();
                    let at = r.below(n.max(1));
                    let what = match r.below(4) {
                        0 => bad_f32(&mut r).to_le_bytes(),
                        1 => BAD32[r.below(18)].to_le_bytes(),
                        2 => [r.next() as u8, 0, 0, 0],
                        _ => (r.below(2000) as f32 * 0.01).to_le_bytes(),
                    };
                    for (k, b) in what.iter().enumerate() {
                        if let Some(v) = changed.get_mut(at + k) {
                            *v = *b;
                        }
                    }
                    let sent = workbench_vehicle(&[(&name, [0, 0, 0], changed.clone())]);
                    if std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| sw_core::binary::to_xml_of(&sent, &mut mine).is_ok_and(|t| t.passed_over.is_empty()))).unwrap_or(false) {
                        data = changed;
                    }
                }
                parts.push((name, [1 + i as i32 * (1 + r.below(3) as i32), 0, 0], data));
            }
            bench.push(workbench_vehicle(&parts.iter().map(|(n, at, d)| (n.as_str(), *at, d.clone())).collect::<Vec<_>>()));
        }
        println!("workbenches: {:.1} s", started.elapsed().as_secs_f64());
        let mut rig = Rig { server, now: 0, log: None, comps: HashMap::default(), gone: VecDeque::new(), names: Vec::new(), areas, bench, spawn, sent_in: 0, wall: Duration::ZERO };
        for account in [HONEST, ADMIN, AUTH, PLAIN, COMER] {
            rig.join(account);
        }
        for _ in 0..80 {
            rig.tick();
        }
        // What there is to play with.
        let (documents, _) = zoo(&rom, &mut catalog);
        for (i, text) in documents.iter().enumerate() {
            match Definition::cut(text, Some(&mut catalog)) {
                Ok(mut list) => {
                    for d in &mut list {
                        d.is_static = i % 2 == 0;
                    }
                    let pos = [spawn[0] + 15.0 + 20.0 * i as f64, spawn[1] + 6.0, spawn[2] - 20.0];
                    let ids = rig.server.sessions_mut().spawn_vehicles(&format!("zoo{i}"), list, Transform { pos, ..Transform::default() });
                    println!("zoo {i}: {ids:?}");
                }
                Err(e) => println!("zoo {i}: {e}"),
            }
        }
        rig.names = crate::vehicle::Library::new(rom.join("data/preset_vehicles_advanced")).names();
        let library = crate::vehicle::Library::new(rom.join("data/preset_vehicles_advanced"));
        for (i, name) in ["preset_tractor", "starter_boat", "preset_sailboat", "preset_helicopter"].iter().enumerate() {
            if let Ok(list) = library.load(name, Some(&mut catalog)) {
                let pos = [spawn[0] - 15.0 - 15.0 * i as f64, spawn[1] + 3.0, spawn[2] + 15.0];
                rig.server.sessions_mut().spawn_vehicles(name, list, Transform { pos, ..Transform::default() });
            }
        }
        for _ in 0..60 {
            rig.tick();
        }
        println!("played: {:.1} s", started.elapsed().as_secs_f64());
        Some(rig)
    }

    fn send(&mut self, account: u64, channel: u32, data: &[u8]) {
        if let Some(log) = &mut self.log {
            let _ = log.write_all(&account.to_le_bytes());
            let _ = log.write_all(&channel.to_le_bytes());
            let _ = log.write_all(&(data.len() as u32).to_le_bytes());
            let _ = log.write_all(data);
        }
        self.sent_in += data.len() as u64;
        self.server.link_mut().deliver(account, channel, data);
    }

    /// A packet, cut in pieces as a client does.
    fn packet(&mut self, account: u64, bytes: &[u8]) {
        for piece in sw_net::frame::fragments(bytes) {
            self.send(account, 0, &piece);
        }
    }

    fn join(&mut self, account: u64) {
        let mut hs = good_handshake();
        hs.name = format!("tester {account}").into_bytes();
        hs.dlc_flags = 0x7;
        self.send(account, sw_net::CONTROL_CHANNEL, &[0]);
        self.packet(account, &sw_proto::encode(&[Message::Handshake(hs)]).unwrap());
        self.tick();
        self.packet(account, &sw_proto::encode(&[Message::SetLoaded]).unwrap());
        self.tick();
        self.packet(account, &pool(&[(46, Vec::new())]));
    }

    fn tick(&mut self) -> Duration {
        if let Some(log) = &mut self.log {
            let _ = log.write_all(&0u64.to_le_bytes());
            let _ = log.flush();
        }
        self.now += 16;
        doing(&format!("tick {}", self.now / 16));
        let (began, on) = (Instant::now(), worked());
        self.server.tick(self.now);
        // By the processor where that is known, in steps of 15.6 ms: of all
        // threads, but no more than passed.
        let spent = NOTES.with_borrow_mut(|n| std::mem::take(&mut n.spent));
        let took = if cfg!(windows) { Duration::from_millis(worked() - on).min(began.elapsed()) } else { began.elapsed() }.saturating_sub(spent);
        self.wall = began.elapsed().saturating_sub(spent);
        idle();
        self.server.sessions_mut().paced(took.saturating_sub(Duration::from_millis(16)));
        took
    }

    fn view(&mut self) -> View {
        let mut v = View::default();
        let s = self.server.sessions_mut();
        let mut there = Vec::new();
        if let Some(w) = s.world.as_ref() {
            for vehicle in w.spawned() {
                let comps = match self.comps.get(&vehicle.id) {
                    Some(c) => c.clone(),
                    None => {
                        let mut list = Vec::new();
                        let catalog = s.catalog.as_mut();
                        if let Some(catalog) = catalog {
                            for (body, plans) in vehicle.definition.component_plans.iter().enumerate() {
                                for p in plans {
                                    let Ok(d) = catalog.get(&p.definition) else { continue };
                                    if d.class != 0 || list.len() < 4 {
                                        let cell = d.voxels.first().map_or([0; 3], |c| c.position);
                                        list.push(Comp { body: body as u32, cell: p.place(cell), class: d.class });
                                    }
                                }
                            }
                        }
                        let list = Rc::new(list);
                        self.comps.insert(vehicle.id, list.clone());
                        list
                    }
                };
                there.push(vehicle.id);
                v.vehicles.push((vehicle.id, comps, vehicle.pose(0).0));
            }
        }
        for o in &s.loose {
            let id = o.id as u32;
            match &o.body {
                Body::Character { .. } | Body::Animal { .. } | Body::Creature { .. } => v.people.push(id),
                Body::Item(item) | Body::Bomb { item, .. } => v.objects.push((id, o.kind(), o.position(), *item)),
                _ => v.objects.push((id, o.kind(), o.position(), Item::EMPTY)),
            }
        }
        for p in &s.peers {
            if let Some(c) = &p.character {
                v.players.push(c.id as u32);
                v.me.insert(p.account_id, (p.peer_id, c.id as u32, c.position()));
            }
        }
        v.fish = s.wildlife.fish.iter().take(200).map(|f| (f.id, f.kind, [f.transform[12], f.transform[13], f.transform[14]])).collect();
        v.trees = s.woods.forest.felled().iter().map(|f| f.id).take(20).collect();
        v.sitting = s.seats.sitting().iter().map(|s| (s.character, s.place.vehicle, s.place.body, s.place.voxel)).collect();
        let mut lost: Vec<u32> = self.comps.keys().copied().filter(|id| !there.contains(id)).collect();
        lost.sort();
        for id in lost {
            self.comps.remove(&id);
            self.gone.push_back(id);
        }
        while self.gone.len() > 30 {
            self.gone.pop_front();
        }
        v
    }
}

/// A packet of one message 3 with these requests.
pub(super) fn pool(items: &[(u32, Vec<u8>)]) -> Vec<u8> {
    let mut p = 1u32.to_le_bytes().to_vec();
    p.extend(3u32.to_le_bytes());
    p.extend(0u16.to_le_bytes());
    p.extend((items.len() as u32).to_le_bytes());
    for (t, b) in items {
        p.extend(t.to_le_bytes());
        p.extend(b);
    }
    p
}

const BAD32: [u32; 18] = [0, 1, 2, 3, 10, 255, 256, 65535, 65536, 0x7FFF_FFFF, 0x8000_0000, 0x8000_0001, 0xFFFF_FFFF, 0xFFFF_FFFE, 0x4000_0000, 0x3FFF_FFFF, 1_000_000, 0xFFFF_0000];

fn bad_f64(r: &mut Rng) -> f64 {
    const LIST: [f64; 22] = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e30, -1e30, 1e9, -1e9, -0.0, 0.0, 1e300, -1e300, 5e-324, 1e-30, 3.4e38, 1e7, -1e7, 129_000.0, 2_147_483_647.0, -2_147_483_649.0, 1e38, 1e154, 1e19];
    LIST[r.below(LIST.len())]
}

fn bad_f32(r: &mut Rng) -> f32 {
    const LIST: [f32; 18] = [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1e30, -1e30, 1e9, -1e9, -0.0, 0.0, f32::MAX, f32::MIN, 1e-45, 1e-30, 1e19, -1e19, 1e5, -1e5, 2_147_483_600.0];
    LIST[r.below(LIST.len())]
}

/// One request's body as it is put together.
struct Make<'a> {
    r: &'a mut Rng,
    v: &'a View,
    gone: &'a VecDeque<u32>,
    names: &'a [String],
    areas: &'a [Vec<u8>],
    me: (u16, u32, [f64; 3]),
    /// How often a field is spoilt.
    bad: f64,
    /// The few things this batch is about.
    focus: &'a Focus,
    out: Vec<u8>,
}

#[derive(Default, Clone, Debug)]
struct Focus {
    vehicles: Vec<u32>,
    people: Vec<u32>,
    objects: Vec<u32>,
    types: Vec<u32>,
}

impl Make<'_> {
    fn u(&mut self, v: u32) {
        let v = if self.r.chance(self.bad) {
            match self.r.below(5) {
                0 => self.r.next() as u32,
                1 => self.gone.get(self.r.below(self.gone.len())).copied().unwrap_or(7),
                2 => self.anything(),
                _ => BAD32[self.r.below(BAD32.len())],
            }
        } else {
            v
        };
        self.out.extend(v.to_le_bytes());
    }
    fn f(&mut self, v: f32) {
        let v = if self.r.chance(self.bad) { bad_f32(self.r) } else { v };
        self.out.extend(v.to_le_bytes());
    }
    fn d(&mut self, v: f64) {
        let v = if self.r.chance(self.bad) { bad_f64(self.r) } else { v };
        self.out.extend(v.to_le_bytes());
    }
    fn b(&mut self, p: f64) {
        let v = if self.r.chance(self.bad * 0.3) { self.r.next() as u8 } else { u8::from(self.r.chance(p)) };
        self.out.push(v);
    }
    fn f3(&mut self, most: f64) {
        for _ in 0..3 {
            let v = (self.r.unit() * 2.0 - 1.0) * most;
            self.f(v as f32);
        }
    }
    fn anything(&mut self) -> u32 {
        match self.r.below(6) {
            0 => self.r.of(&self.v.vehicles).map_or(0, |v| v.0),
            1 => self.r.of(&self.v.objects).map_or(0, |v| v.0),
            2 => self.r.of(&self.v.people).copied().unwrap_or(0),
            3 => self.r.of(&self.v.fish).map_or(0, |v| v.0),
            4 => u32::from(self.me.0),
            _ => self.r.of(&self.v.players).copied().unwrap_or(0),
        }
    }
    fn place(&mut self) -> [f64; 3] {
        let base = match self.r.below(10) {
            0..=4 => self.me.2,
            5 | 6 => self.r.of(&self.v.vehicles).map_or(self.me.2, |v| v.2),
            7 => self.r.of(&self.v.objects).map_or(self.me.2, |v| v.2),
            8 => [self.me.2[0] + 2000.0, 0.0, self.me.2[2]],
            _ => [self.r.unit() * 60_000.0 - 30_000.0, self.r.unit() * 100.0 - 20.0, self.r.unit() * 60_000.0 - 30_000.0],
        };
        base.map(|v| v + self.r.unit() * 6.0 - 3.0)
    }
    fn at(&mut self) {
        for v in self.place() {
            self.d(v);
        }
    }
    fn mat(&mut self, at: [f64; 3]) {
        let a = self.r.unit() * 6.28;
        let m = [a.cos(), 0.0, a.sin(), 0.0, 0.0, 1.0, 0.0, 0.0, -a.sin(), 0.0, a.cos(), 0.0, at[0], at[1], at[2], 1.0];
        let odd = self.r.chance(self.bad * 0.5);
        for v in m {
            self.d(if odd { v * 1e6 } else { v });
        }
    }
    fn item(&mut self, item: u32) {
        self.u(item);
        let v = [0.0, 1.0, 50.0, 100.0][self.r.below(4)];
        self.f(v);
        let uses = [0, 1, 5, 30][self.r.below(4)];
        self.u(uses);
        self.b(0.5);
        let c = self.r.next() as u32;
        self.out.extend(c.to_le_bytes());
        self.u(0);
        self.b(0.2);
    }
    fn some_item(&mut self) -> u32 {
        match self.r.below(8) {
            0 => 82 + self.r.below(67) as u32,
            1 => 0,
            2 => 81,
            3 => [7, 16, 22, 6, 24][self.r.below(5)],
            _ => 1 + self.r.below(154) as u32,
        }
    }
    fn slot(&mut self) {
        let v = self.r.below(11) as u32;
        self.u(v);
    }
    fn vehicle(&mut self) -> Option<(u32, Comp)> {
        self.target(&[])
    }
    /// A vehicle and a component of one of these classes.
    fn target(&mut self, classes: &[u32]) -> Option<(u32, Comp)> {
        let v = self.v;
        for _ in 0..12 {
            let vehicle = match self.r.of(&self.focus.vehicles).copied().filter(|_| self.r.chance(0.6)) {
                Some(id) => v.vehicles.iter().find(|x| x.0 == id),
                None => self.r.of(&v.vehicles),
            };
            let Some(vehicle) = vehicle else { continue };
            let of: Vec<&Comp> = vehicle.1.iter().filter(|c| classes.is_empty() || classes.contains(&c.class)).collect();
            if let Some(c) = self.r.of(&of) {
                return Some((vehicle.0, (*c).clone()));
            }
        }
        let vehicle = self.r.of(&v.vehicles)?;
        Some((vehicle.0, self.r.of(&vehicle.1)?.clone()))
    }
    fn cell(&mut self, classes: &[u32]) {
        let (id, c) = self.target(classes).unwrap_or((0, Comp { body: 0, cell: [0; 3], class: 0 }));
        self.u(id);
        self.u(c.body);
        for v in c.cell {
            self.u(v as u32);
        }
    }
    fn character(&mut self) -> u32 {
        if self.r.chance(0.5) {
            return self.me.1;
        }
        if self.r.chance(0.5) {
            if let Some(&id) = self.r.of(&self.focus.people) {
                return id;
            }
        }
        if self.r.chance(0.5) { self.r.of(&self.v.players).copied() } else { self.r.of(&self.v.people).copied() }.unwrap_or(0)
    }
    fn object(&mut self, kinds: &[u32]) -> u32 {
        if kinds.is_empty() && self.r.chance(0.4) {
            if let Some(&id) = self.r.of(&self.focus.objects) {
                return id;
            }
        }
        let of: Vec<u32> = self.v.objects.iter().filter(|o| kinds.is_empty() || kinds.contains(&o.1)).map(|o| o.0).collect();
        self.r.of(&of).copied().unwrap_or(1)
    }
    fn text(&mut self, s: &[u8]) {
        let s = if self.r.chance(self.bad) {
            match self.r.below(5) {
                0 => vec![0xFF; self.r.below(64)],
                1 => vec![b'a'; 0x2000],
                2 => vec![0xF0, 0x9F, 0x98],
                3 => b"\0\0%n%s<>&\"'".to_vec(),
                _ => Vec::new(),
            }
        } else {
            s.to_vec()
        };
        self.out.extend((s.len() as u16).to_le_bytes());
        self.out.extend(s);
    }

    fn body(&mut self, t: u32) {
        match t {
            1 => {
                self.r64();
                self.r64();
                self.f3(1.0);
                self.f(0.1);
                self.b(0.5);
                for _ in 0..8 {
                    self.f(0.5);
                }
                self.u(0);
            }
            2 => {
                let n = self.r.below(6);
                let id = self.r.below(9);
                let name = self.r.of(self.names).cloned().unwrap_or_default();
                let text = match self.r.below(if self.bad > 0.2 { 24 } else { 12 }) {
                    0 => format!("?vehicle {name}"),
                    1 => format!("?despawn {id}"),
                    2 => "?save".to_owned(),
                    3 => format!("?add_auth {n}"),
                    4 => format!("?remove_auth {n}"),
                    5 => "?help".into(),
                    6 => format!("?ai_summon_hospital_ship {n}"),
                    7 => format!("?circle {id}"),
                    8 => format!("?power {}", ["free", "wired"][n % 2]),
                    9 => format!("?groups {}", ["loose", "stiff"][n % 2]),
                    10 => "hello".into(),
                    11 => format!("?save x{id}"),
                    12 => format!("?vehicle {name} 1e308 nan inf"),
                    13 => format!("?vehicle {name} 5 200 5"),
                    14 => format!("?despawn {}", u32::MAX),
                    15 => "?despawn".into(),
                    16 => format!("?add_admin {n}"),
                    17 => "?vehicle ../../x".into(),
                    18 => format!("?flip {}", ["wheel", "x"][n % 2]),
                    19 => "?".into(),
                    20 => "? ? ?".into(),
                    21 => "?vehicles".into(),
                    22 => "?rs_enable 1 2 3".into(),
                    _ => "?scripts".into(),
                };
                self.text(text.as_bytes());
            }
            3 => {
                let n = if self.r.chance(0.02) { 100_000 } else { self.r.below(300) };
                self.out.extend((n as u32).to_le_bytes());
                self.out.extend(vec![7u8; n]);
                self.u(1);
            }
            4 | 8 | 44 | 50 | 51 | 68 | 69 | 74 => self.b(0.5),
            5 => {
                let n = self.r.below(40) as u32;
                self.u(n);
                self.b(0.6);
            }
            6 => {
                let c = self.character();
                self.u(c);
                let o = if self.r.chance(0.8) { self.object(&[]) } else { self.character() };
                self.u(o);
                self.b(0.6);
                self.f3(20.0);
            }
            7 => {
                let o = self.object(&[24]);
                self.u(o);
            }
            9 => {
                self.cell(&[]);
                self.at();
                self.u(1.0f32.to_bits());
            }
            10 => {
                self.cell(&[8, 58, 1, 13, 48, 59]);
                self.b(0.6);
                self.f3(0.3);
                self.b(0.1);
                self.text(b"button");
            }
            11 => {
                self.cell(&[8]);
                self.f(12.0);
                let n = self.r.below(3) as u32;
                self.u(n);
            }
            12 => {
                let c = self.character();
                self.u(c);
                self.cell(&[1]);
            }
            13 => {
                let c = self.r.of(&self.v.sitting).map(|s| s.0).filter(|_| self.r.chance(0.5));
                let c = c.unwrap_or_else(|| self.character());
                self.u(c);
            }
            14 => {
                let c = self.character();
                self.u(c);
                self.cell(&[19]);
                self.u(u32::MAX);
            }
            15 => {
                let c = self.character();
                self.u(c);
                self.f3(10.0);
            }
            16 => {
                self.cell(&[22, 17, 27, 1]);
                self.b(0.7);
                self.b(0.5);
                self.b(0.5);
            }
            17 => self.cell(&[64]),
            18 | 22 | 26 | 31 | 33 | 43 | 46 | 54 | 55 | 59 | 62 | 67 | 97 => {}
            19 | 20 => {
                let (a, b) = (self.character(), self.character());
                self.u(a);
                self.u(b);
            }
            21 => {
                let n = self.r.below(6) as u32;
                self.u(n);
            }
            23 => {
                let n = if self.r.chance(0.7) { 30 } else { self.r.below(200) };
                self.out.extend((n as u32).to_le_bytes());
                for _ in 0..n {
                    let v = self.r.next() as u8;
                    self.out.push(if self.bad > 0.1 { v } else { v & 1 });
                }
            }
            24 | 61 | 64 => self.at(),
            25 => {
                self.tile();
                self.b(0.3);
            }
            27 | 28 | 41 | 89 => {
                let v = self.vehicle().map_or(0, |v| v.0);
                self.u(v);
            }
            29 => {
                let v = self.vehicle().map_or(0, |v| v.0);
                self.u(v);
                self.b(0.5);
            }
            30 => {
                let v = self.r.below(108_000) as u32;
                self.u(v);
            }
            32 | 45 | 80 | 93 | 75 => {
                let v = self.r.below(24) as u32;
                self.u(v);
            }
            34 => {
                self.at();
                self.b(0.5);
            }
            35 => {
                let at = self.place();
                self.mat([at[0], at[1] + 3.0, at[2]]);
                let name = self.r.of(self.names).cloned().unwrap_or_default();
                let path = match self.r.below(3) {
                    0 => name,
                    1 => format!("data/preset_vehicles_advanced/{name}.xml"),
                    _ => format!("rom/data/preset_vehicles_advanced/{name}"),
                };
                self.text(path.as_bytes());
            }
            36 => {
                let at = self.place();
                self.mat(at);
                self.r64();
                let v = self.r.below(12) as u32;
                self.u(v);
                let v = self.r.below(100) as u32;
                self.u(v);
                self.b(0.5);
                let v = self.some_item();
                self.u(v);
            }
            37 | 38 => {
                let at = self.place();
                self.mat(at);
                let v = self.r.below(if t == 37 { 6 } else { 30 }) as u32;
                self.u(v);
                self.f(1.0);
            }
            39 => {
                let (k, s) = (self.r.below(70) as u32, self.r.below(8) as u32);
                self.u(k);
                self.u(s);
                self.at();
                self.f3(3.0);
                self.f(1.0);
            }
            40 => self.tile(),
            42 => {
                self.f(0.5);
                self.f(0.5);
                self.f(0.5);
            }
            47 => {
                let at = self.place();
                for _ in 0..2 {
                    for v in at {
                        self.d(v);
                    }
                }
                if self.r.chance(0.3) {
                    let (id, c) = self.vehicle().unwrap_or((0, Comp { body: 0, cell: [0; 3], class: 0 }));
                    self.u(id);
                    self.u(c.body);
                } else {
                    self.u(0);
                    self.u(0);
                }
            }
            48 => {
                self.r64();
            }
            49 | 73 => {
                let v = self.r.unit() as f32;
                self.f(v);
            }
            52 => {
                self.r64();
                self.u(60);
                self.u(0);
                self.u(0);
            }
            53 => {
                self.slot();
                self.cell(&[32]);
                let i = self.some_item();
                self.item(i);
            }
            56 => {
                let c = self.character();
                self.u(c);
                self.f(20.0);
                self.b(0.5);
            }
            57 => {
                let c = self.character();
                self.u(c);
                self.b(0.5);
                let h = [0.0, 5.0, 100.0][self.r.below(3)];
                self.f(h);
                self.u(0);
                self.f(100.0);
                self.f(37.0);
            }
            58 | 60 | 63 => {
                self.at();
                let v = self.r.unit() as f32;
                self.f(v);
            }
            65 => {
                self.at();
                self.u(600);
                self.f(100.0);
                self.f(300.0);
            }
            66 => {
                self.u(0);
                self.u(0);
            }
            70 => {
                let (k, i) = (self.r.below(3) as u32, self.r.below(40) as u32);
                self.u(k);
                self.u(i);
                self.text(b"seat_compact");
            }
            71 => {
                self.out.extend((self.r.next() % 100 + 5_000_000).to_le_bytes());
                self.b(0.5);
            }
            72 => {
                for _ in 0..33 {
                    self.b(0.7);
                }
            }
            76 => {
                let c = self.character();
                self.u(c);
                self.slot();
                let i = self.some_item();
                self.item(i);
            }
            77 | 79 => {
                self.slot();
                let of: Vec<_> = self.v.objects.iter().filter(|o| matches!(o.1, 65 | 66)).collect();
                let on = self.r.of(&of).copied().copied();
                let i = if self.r.chance(0.5) { 0 } else { on.map_or(0, |o| o.3.item) };
                self.item(i);
                if t == 77 {
                    self.u(on.map_or(0, |o| o.0));
                } else {
                    let f = self.r.of(&self.v.fish).copied().unwrap_or((0, 0, [0.0; 3]));
                    self.u(f.0);
                    self.u(f.1);
                }
                self.u(1);
                self.item(i);
            }
            78 => {
                self.slot();
                let i = self.some_item();
                self.item(i);
                let c = if self.r.chance(0.7) { self.me.1 } else { self.character() };
                self.u(c);
                let at = self.place();
                self.mat(at);
                self.f3(5.0);
            }
            81 => {
                self.slot();
                let i = self.some_item();
                self.item(i);
                self.f3(2.0);
            }
            82 => {
                self.u(3);
                let c = self.character();
                self.u(c);
                self.text(b"sfx");
                self.b(0.5);
                self.f(1.0);
                self.f(1.0);
            }
            83 => {
                self.cell(&[48, 20]);
                // vehicle, body, the hook's place as raw12, then the slot.
                self.slot();
                let i = [7, 16, 22, 7, 12][self.r.below(5)];
                self.item(i);
                self.b(0.6);
                self.f3(2.0);
            }
            84 | 85 | 112 => {
                self.cell(match t {
                    84 => &[44],
                    85 => &[53, 32],
                    _ => &[63],
                });
                self.slot();
                let i = self.some_item();
                self.item(i);
                self.b(0.5);
            }
            86 => {
                self.cell(&[50, 51, 13]);
                self.b(0.5);
                self.b(0.5);
            }
            87 => {
                self.at();
                self.f3(30.0);
                self.f(1.0);
                self.u(300);
                for _ in 0..6 {
                    self.b(0.5);
                }
            }
            88 | 96 => {
                self.at();
                self.f3(10.0);
                let v = if t == 96 { self.some_item() } else { self.r.next() as u32 };
                self.u(v);
            }
            90 => self.f(5.0),
            91 => {
                let (id, c) = self.vehicle().unwrap_or((0, Comp { body: 0, cell: [0; 3], class: 0 }));
                self.u(id);
                self.u(c.body);
            }
            92 => {
                // On a vehicle's body (by its unique id), on an object, or
                // in the world.
                let (id, c) = self.vehicle().unwrap_or((0, Comp { body: 0, cell: [0; 3], class: 0 }));
                let on = self.r.below(3);
                self.u(if on == 0 { id } else { u32::MAX });
                let b = [5, 1, c.body][self.r.below(3)];
                self.u(if on == 0 { b } else { u32::MAX });
                for v in c.cell {
                    self.u(v as u32);
                }
                self.b(0.2);
                let o = if self.r.chance(0.5) { self.object(&[]) } else { self.character() };
                self.u(if on == 1 { o } else { u32::MAX });
                let at = if on < 2 { [0.0; 3] } else { self.place() };
                self.mat(at);
            }
            94 => {
                let (a, k) = (self.r.below(12) as u32, self.r.below(8) as u32);
                self.u(a);
                self.u(k);
                self.at();
                self.f3(300.0);
                self.f3(1.0);
                self.f(0.0);
                self.u(u32::MAX);
            }
            95 => {
                self.at();
                self.f3(15.0);
            }
            98 => {
                let c = self.character();
                self.u(c);
                self.slot();
            }
            99 => {
                let (a, b) = (self.place(), self.place());
                for v in a.into_iter().chain(b) {
                    self.d(v);
                }
                self.f(10.0);
            }
            100 | 102 => {
                self.r64();
                self.r64();
            }
            101 => {
                let a = self.r.below(10) as u8;
                self.out.push(a);
                self.f(0.7);
            }
            103 => {
                let c = self.r.of(&self.v.people).copied().unwrap_or(0);
                self.u(self.me.1);
                self.u(c);
            }
            104 => {
                let c = self.r.of(&self.v.trees).copied().unwrap_or(0);
                self.u(c);
            }
            105 => {
                let at = self.place();
                for v in at {
                    self.d(v);
                }
                self.f3(0.0);
                self.f(1.0);
                let (a, b) = (self.object(&[73]), self.object(&[73]));
                self.u(a);
                self.u(b);
                self.b(0.5);
                self.b(0.5);
            }
            106 => {
                let a = self.object(&[73]);
                self.u(a);
                self.b(0.5);
                self.b(0.5);
                self.b(0.5);
            }
            107 => self.cell(&[59]),
            108 => {
                let v = self.r.below(6) as u32;
                self.u(v);
                self.f3(5.0);
            }
            109 => {
                let a = self.character();
                self.u(a);
                let o = self.object(&[74]);
                self.u(o);
                let o = self.object(&[75]);
                self.u(o);
                if self.r.chance(0.5) {
                    self.at();
                } else {
                    let f = self.r.of(&self.v.fish).map_or([0.0; 3], |f| f.2);
                    for v in f {
                        self.d(v + 0.1);
                    }
                }
            }
            110 => {
                let c = self.character();
                self.u(c);
                let o = self.object(&[74]);
                self.u(o);
                let o = self.object(&[75]);
                self.u(o);
                let f = self.r.of(&self.v.fish).map_or(0, |f| f.0);
                self.u(f);
                let k = self.r.below(4) as u32;
                self.u(k);
            }
            111 => {
                self.cell(&[48, 20]);
                self.b(0.5);
            }
            _ => {}
        }
    }
    fn r64(&mut self) {
        let v = match self.r.below(3) {
            0 => 0,
            1 => 1 << self.r.below(64),
            _ => self.r.next(),
        };
        self.out.extend(v.to_le_bytes());
    }
    fn tile(&mut self) {
        let (x, z) = ((self.me.2[0] / 1000.0).round() as i32, (self.me.2[2] / 1000.0).round() as i32);
        let (dx, dz) = (self.r.below(5) as i32 - 2, self.r.below(5) as i32 - 2);
        self.u((x + dx) as u32);
        self.u((z + dz) as u32);
    }
}

/// Bodies of the wrong length are the packet's end: how long each type's is
/// (`None`: it has a string or blob in it).
pub(super) const TYPES: u32 = 112;

const GROUPS: [&[u32]; 13] = [
    &[12, 13, 1, 100, 101, 102, 19, 20, 8, 54, 55, 29, 33, 47, 1014, 1005],
    &[76, 77, 78, 80, 81, 53, 95, 92, 93, 87, 88, 96, 54, 6, 8, 79],
    &[6, 8, 19, 20, 12, 13, 54, 55, 56, 57, 47, 24, 34, 1005],
    &[83, 111, 81, 29, 33, 35, 76, 78, 12, 1005],
    &[21, 28, 29, 89, 33, 25, 26, 1014, 1014, 1014, 12, 41, 27],
    &[39, 79, 78, 108, 109, 110, 112, 76, 77],
    &[9, 91, 99, 94, 84, 85, 86, 10, 11, 5, 98, 53],
    &[58, 59, 60, 61, 62, 63, 64, 65, 67, 42, 44, 73, 74, 75, 30, 31, 49, 50, 51, 97, 104, 72, 32, 66],
    &[36, 37, 38, 103, 19, 20, 7, 12, 13, 56, 57, 94, 95, 6, 90],
    &[105, 106, 107, 6, 8, 47, 16, 10],
    &[35, 36, 37, 38, 27, 41, 33, 1014, 40, 70, 71],
    &[2, 3, 4, 22, 23, 43, 45, 46, 48, 52, 68, 69, 80, 82, 1001, 1002, 1005, 1015],
    &[16, 17, 18, 14, 15, 10, 11, 12, 13, 47, 111, 83, 1014, 29, 33],
];

fn nums(name: &str) -> Vec<u32> {
    std::env::var(name).map(|v| v.split(',').filter_map(|n| n.parse().ok()).collect()).unwrap_or_default()
}

fn spawn_message(m: &mut Make, bench: &[Vec<u8>]) -> Vec<u8> {
    let at = m.place();
    let mut vehicle = m.r.of(bench).cloned().unwrap_or_default();
    if m.r.chance(m.bad) {
        for _ in 0..1 + m.r.below(4) {
            let k = m.r.below(vehicle.len());
            vehicle[k] = [0, 1, 0xFF, 0x7F, 0x80, m.r.next() as u8][m.r.below(6)];
        }
    }
    if m.r.chance(m.bad * 0.3) {
        vehicle.truncate(m.r.below(vehicle.len()));
    }
    let mut blob = sw_proto::pack::pack(&vehicle);
    if m.r.chance(m.bad * 0.3) {
        let k = m.r.below(blob.len());
        blob[k] ^= 1 << m.r.below(8);
    }
    let mut pos = [at[0], at[1] + 3.0, at[2]];
    let mut raw = [0u8; 24];
    for k in 0..3 {
        if m.r.chance(m.bad) {
            pos[k] = bad_f64(m.r);
        }
        raw[k * 8..k * 8 + 8].copy_from_slice(&m.me.2[k].to_le_bytes());
    }
    let spawn = sw_proto::RequestSpawnVehicle {
        transform: Transform { pos, ..Transform::default() },
        blob_90: blob,
        blob_a0: if m.r.chance(m.bad) { sw_proto::pack::pack(&[1, 0, 9, 0, 0, 0]) } else { Vec::new() },
        str_b0: m.r.of(m.areas).cloned().unwrap_or_default(),
        raw_d0: raw,
        entries_e8: (0..m.r.below(3)).map(|k| sw_proto::NamedValue { name: b"seat".to_vec(), value: if m.r.chance(m.bad) { BAD32[(k + m.r.below(18)) % 18] } else { 1 } }).collect(),
        ..Default::default()
    };
    sw_proto::encode(&[Message::RequestSpawnVehicle(spawn)]).unwrap()
}

/// Bytes that are no packet of the game's: every layer below the requests.
fn raw(rig: &mut Rig, r: &mut Rng, account: u64) {
    let good = pool(&[(45, vec![1, 0, 0, 0]), (47, vec![0; 56])]);
    match r.below(12) {
        // Any bytes on any channel, control too.
        0 => {
            let n = r.below(40);
            let bytes: Vec<u8> = (0..n).map(|_| r.next() as u8).collect();
            let channel = r.below(9) as u32;
            rig.send(account, if channel == 8 { sw_net::CONTROL_CHANNEL } else { channel }, &bytes);
        }
        // Pieces in the wrong order, of the wrong count.
        1..=3 => {
            for _ in 0..1 + r.below(4) {
                let mut p = BAD32[r.below(18)].to_le_bytes().to_vec();
                p.extend(BAD32[r.below(18)].to_le_bytes());
                let n = r.below(200);
                p.extend(vec![0x41; n]);
                let channel = r.below(8) as u32;
                rig.send(account, channel, &p);
            }
        }
        // A packet's bytes changed.
        4..=6 => {
            let mut p = good.clone();
            for _ in 0..1 + r.below(4) {
                let k = r.below(p.len());
                p[k] = r.next() as u8;
            }
            rig.packet(account, &p);
        }
        // Counts that promise more than there is.
        7 | 8 => {
            let mut p = good.clone();
            let at = [0, 4, 10, 14][r.below(4)];
            p[at..at + 4].copy_from_slice(&BAD32[r.below(18)].to_le_bytes());
            rig.packet(account, &p);
        }
        // Cut short.
        9 => {
            let mut p = good.clone();
            p.truncate(r.below(p.len()));
            rig.packet(account, &p);
        }
        // Messages of the server's, and unknown ones.
        10 => {
            let mut p = 1u32.to_le_bytes().to_vec();
            p.extend((r.below(24) as u32).to_le_bytes());
            let n = r.below(300);
            p.extend((0..n).map(|_| r.next() as u8));
            rig.packet(account, &p);
        }
        // One channel's packet begun on another.
        _ => {
            for (k, piece) in sw_net::frame::fragments(&vec![7u8; 600_000]).into_iter().enumerate() {
                if r.chance(0.7) {
                    rig.send(account, (k % 8) as u32, &piece);
                }
            }
        }
    }
}

fn report(title: &str) {
    NOTES.with_borrow(|n| {
        println!("{title}: type sent told state/looked mean_us most_us");
        for t in 1..=TYPES {
            let e = n.seen.get(&t).cloned().unwrap_or_default();
            println!("COV {t} {} {} {}/{} {:.1} {}", e.n, e.told, e.state, e.looked, e.time.as_micros() as f64 / e.n.max(1) as f64, e.most.as_micros());
        }
        let mut slow = n.slow.clone();
        slow.sort_by_key(|s| std::cmp::Reverse(s.1));
        for (t, ms, body) in slow.iter().take(12) {
            println!("SLOW {t} {ms} ms {}", hex(body, 200));
        }
    });
}

/// What the server keeps between saves can be written and read again.
fn kept(rig: &mut Rig) -> Result<usize, String> {
    let characters = rig.server.characters_to_keep();
    crate::save::decode(&crate::save::encode(&characters)).map_err(|e| format!("characters: {e}"))?;
    let Some(save) = rig.server.world_to_keep(None, &[]) else { return Ok(0) };
    let bytes = save.encode();
    crate::save::WorldSave::decode(&bytes).map_err(|e| format!("world: {e}"))?;
    Ok(bytes.len())
}

#[test]
#[ignore = "one run of the fuzzer, its settings in the environment"]
fn fuzz_requests() {
    std::thread::Builder::new().stack_size(sw_script::addon::STACK).spawn(run).unwrap().join().unwrap();
}

fn run() {
    let seed: u64 = number("FUZZ_SEED", 1);
    let ticks: u64 = number("FUZZ_TICKS", 1500);
    let slow: u64 = number("FUZZ_SLOW", 150);
    let started = Instant::now();
    let Some(mut rig) = Rig::new(seed, number("FUZZ_BARE", 0) == 1) else {
        println!("no game");
        return;
    };
    println!("seed {seed}: ready in {:.1} s, {} MB", started.elapsed().as_secs_f64(), os::now().1 >> 20);
    watch(Duration::from_secs(number("FUZZ_HANG", 30)));
    let before = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        println!("FUZZ PANIC in {}: {info}", what());
        before(info);
    }));
    NOTES.with_borrow_mut(|n| {
        n.on = true;
        n.look = number("FUZZ_LOOK", 60);
    });
    // Every other seed keeps to what a client may take of a tick.
    let patient = number("FUZZ_PATIENT", seed % 2) == 1;
    rig.server.sessions_mut().patience.saved_up = patient.then_some(super::super::patience::SAVED_UP);
    if number("FUZZ_FLOOD", 0) == 1 {
        return flood(rig, seed);
    }
    if let Ok(path) = std::env::var("FUZZ_REPLAY") {
        return replay(&mut rig, &std::fs::read(path).unwrap(), slow);
    }
    if let Ok(path) = std::env::var("FUZZ_LOG") {
        rig.log = Some(std::io::BufWriter::new(std::fs::File::create(path).unwrap()));
    }
    let (only, skip) = (nums("FUZZ_ONLY"), nums("FUZZ_SKIP"));
    let mut r = Rng(seed);
    let mut focus = Focus::default();
    let mut per = 0;
    let mut bad = 0.0;
    let mut total = 0u64;
    let mut worst = (Duration::ZERO, 0);
    let (mut deaf, mut echo) = (0u64, 0u64);
    let mut out_of = HashMap::<u64, bool>::default();
    let mut times = Vec::new();
    for t in 0..ticks {
        let view = rig.view();
        if t % 40 == 0 {
            let group = GROUPS[r.below(GROUPS.len())];
            focus.types = if r.chance(0.25) { (1..=TYPES).chain([1014, 1001, 1005]).collect() } else { group.to_vec() };
            focus.vehicles = (0..2).filter_map(|_| r.of(&view.vehicles).map(|v| v.0)).collect();
            focus.people = (0..3).filter_map(|_| r.of(&view.people).copied()).collect();
            focus.objects = (0..3).filter_map(|_| r.of(&view.objects).map(|v| v.0)).collect();
            per = [3, 20, 60, 200, 400][r.below(5)];
            bad = [0.0, 0.01, 0.05, 0.3, 1.0][r.below(5)];
        }
        // The honest one: where he stands, and a line now and then.
        let at = [rig.spawn[0] + (t as f64 * 0.01).sin() * 2.0, rig.spawn[1], rig.spawn[2]];
        let mut body: Vec<u8> = at.iter().chain(&at).flat_map(|v| v.to_le_bytes()).collect();
        body.extend([0; 8]);
        let mut items = vec![(47, body)];
        let says = t % 50 == 7;
        if says {
            let line = format!("honest {t}");
            let mut b = (line.len() as u16).to_le_bytes().to_vec();
            b.extend(line.bytes());
            items.push((2, b));
        }
        rig.packet(HONEST, &pool(&items));
        if t % 100 == 0 {
            for a in HOSTILE {
                rig.send(a, sw_net::CONTROL_CHANNEL, &[3]);
            }
        }
        for account in HOSTILE {
            let Some(&me) = view.me.get(&account) else {
                // Out of the game: raw bytes before joining, then in again.
                if r.chance(0.5) {
                    raw(&mut rig, &mut r, account);
                }
                if !out_of.insert(account, true).unwrap_or(false) || t % 60 == 0 {
                    if !patient {
                        rig.server.sessions_mut().patience.joins.clear();
                    }
                    rig.send(account, sw_net::CONTROL_CHANNEL, &[2]);
                    let mut hs = good_handshake();
                    hs.dlc_flags = 0x7;
                    hs.name = if r.chance(0.3) { vec![0xC3; r.below(9000)] } else { format!("tester {account}").into_bytes() };
                    rig.send(account, sw_net::CONTROL_CHANNEL, &[0]);
                    if let Ok(p) = sw_proto::encode(&[Message::Handshake(hs), Message::SetLoaded]) {
                        rig.packet(account, &p);
                    }
                }
                continue;
            };
            out_of.insert(account, false);
            let mut items = Vec::new();
            let mut others: Vec<Vec<u8>> = Vec::new();
            for _ in 0..r.below(per + 1) {
                let Some(&type_id) = r.of(&focus.types) else { continue };
                if skip.contains(&type_id) || !(only.is_empty() || only.contains(&type_id)) {
                    continue;
                }
                // What only makes more of the same is held back.
                let few = match type_id {
                    35 | 1014 => view.vehicles.len() < 40 && r.chance(0.04),
                    36..=38 => view.people.len() < 400 && r.chance(0.1),
                    1005 | 1001 => r.chance(0.02),
                    27 => r.chance(0.1),
                    33 => r.chance(0.05),
                    2 => r.chance(0.2),
                    26 => r.chance(0.02),
                    61 => r.chance(0.1),
                    63 => r.chance(0.1),
                    39 => r.chance(0.2) && view.fish.len() < 180,
                    78 | 95 | 96 | 92 => view.objects.len() < 250,
                    _ => true,
                };
                if !few {
                    continue;
                }
                let mut m = Make { r: &mut r, v: &view, gone: &rig.gone, names: &rig.names, areas: &rig.areas, me, bad, focus: &focus, out: Vec::new() };
                match type_id {
                    1014 => {
                        let p = spawn_message(&mut m, &rig.bench);
                        others.push(p);
                    }
                    1001 => {
                        let mut hs = good_handshake();
                        hs.dlc_flags = 0x7;
                        others.push(sw_proto::encode(&[Message::Handshake(hs), Message::SetLoaded]).unwrap());
                    }
                    1002 => others.push(sw_proto::encode(&[Message::SetLoaded]).unwrap()),
                    1005 => others.push(sw_proto::encode(&[Message::Disconnect]).unwrap()),
                    1015 => others.push(sw_proto::encode(&[Message::RequestModFileDownload { index: 0, flag_14: true }]).unwrap()),
                    _ => {
                        m.body(type_id);
                        let body = m.out;
                        items.push((type_id, body));
                        if r.chance(0.05) {
                            let again = items.last().cloned().unwrap();
                            items.push(again);
                        }
                    }
                }
            }
            total += (items.len() + others.len()) as u64;
            // In one packet or several, the other messages between them.
            let cuts = 1 + r.below(3);
            let size = items.len().div_ceil(cuts).max(1);
            for part in items.chunks(size) {
                rig.packet(account, &pool(part));
                if let Some(p) = others.pop() {
                    rig.packet(account, &p);
                }
            }
            for p in others {
                rig.packet(account, &p);
            }
            if r.chance(0.02) {
                raw(&mut rig, &mut r, account);
            }
            if account == COMER && r.chance(0.002) {
                rig.send(account, sw_net::CONTROL_CHANNEL, &[2]);
            }
        }
        let into = std::mem::take(&mut rig.sent_in);
        let took = rig.tick();
        times.push(took);
        if took > worst.0 {
            worst = (took, t);
        }
        let sent = rig.server.link_mut().take_sent();
        let bytes: usize = sent.iter().map(|s| s.data.len()).sum();
        if took > Duration::from_millis(slow) {
            let slowest = NOTES.with_borrow(|n| n.slow.last().map(|s| (s.0, s.1)));
            println!("tick {t} took {} ms (wall {}; {into} bytes in, {bytes} out; focus {:?}; last slow {slowest:?})", took.as_millis(), rig.wall.as_millis(), &focus.types[..focus.types.len().min(6)]);
        }
        if bytes > 20_000_000 {
            println!("tick {t} sent {bytes} bytes for {into} (focus {:?})", &focus.types[..focus.types.len().min(6)]);
        }
        if !sent.iter().any(|s| s.account == HONEST && s.channel == 0) {
            deaf += 1;
        }
        if says {
            let line = format!("honest {t}").into_bytes();
            echo += u64::from(sent.iter().any(|s| s.account == HONEST && s.data.windows(line.len()).any(|w| w == line)));
        }
        let _ = rig.server.take_save_request();
        let lines = rig.server.take_log();
        if std::env::var("FUZZ_LINES").is_ok() {
            for l in &lines {
                println!("LOG {t} {} {}", l.level, l.text.chars().take(500).collect::<String>());
            }
        }
        if t % 200 == 199 {
            if let Err(e) = kept(&mut rig) {
                panic!("the save of tick {t}: {e}");
            }
            let s = rig.server.sessions_mut();
            println!(
                "tick {t}: {total} requests, {} vehicles, {} loose, {} fish, {} meteors, {} projectiles, {} MB, honest deaf {deaf}, worst {} ms at {}",
                s.world.as_ref().map_or(0, |w| w.spawned().len()),
                s.loose.len(),
                s.wildlife.fish.len(),
                s.meteors.len(),
                s.projectiles.list.len(),
                os::now().1 >> 20,
                worst.0.as_millis(),
                worst.1
            );
        }
    }
    times.sort();
    println!(
        "FUZZ DONE seed {seed}: {total} requests in {ticks} ticks, median {} us, p99 {} us, worst {} ms, honest deaf {deaf} ticks, echoed {echo}; {}",
        times[times.len() / 2].as_micros(),
        times[times.len() * 99 / 100].as_micros(),
        worst.0.as_millis(),
        rig.server.status()
    );
    report("coverage");
    assert_eq!((deaf, echo), (0, (ticks + 42) / 50), "ticks the honest player was told nothing in, and his lines told");
}

/// Whatever four hostile clients send, the server goes on, its save can be
/// read again, and the honest player is told of each tick and of his lines.
#[test]
fn no_request_harms_the_server_or_the_others() {
    let run = |seed: u64, ticks: u64, bare: u64| alone("session::tests::fuzz::fuzz_requests", &[("FUZZ_SEED", seed.to_string()), ("FUZZ_TICKS", ticks.to_string()), ("FUZZ_BARE", bare.to_string())]);
    for seed in [1, 2] {
        run(seed, 60, 1);
    }
    for k in 0..4 * longer() {
        run(10_000 + k, 1200, k / 2 % 2);
    }
}

/// The records of a log: what was sent, by tick.
fn replay(rig: &mut Rig, log: &[u8], slow: u64) {
    let mut at = 0;
    let mut t = 0u64;
    let word = |at: usize| u32::from_le_bytes(log[at..at + 4].try_into().unwrap());
    while at + 8 <= log.len() {
        let account = u64::from_le_bytes(log[at..at + 8].try_into().unwrap());
        at += 8;
        if account == 0 {
            let took = rig.tick();
            let bytes: usize = rig.server.link_mut().take_sent().iter().map(|s| s.data.len()).sum();
            if took > Duration::from_millis(slow) {
                println!("tick {t} took {} ms, {bytes} bytes out", took.as_millis());
            }
            if std::env::var("FUZZ_LINES").is_ok() {
                for l in rig.server.take_log() {
                    println!("LOG {t} {} {}", l.level, l.text);
                }
            }
            t += 1;
            continue;
        }
        let (channel, n) = (word(at), word(at + 4) as usize);
        at += 8;
        rig.send(account, channel, &log[at..at + n]);
        at += n;
    }
    for _ in 0..number("FUZZ_AFTER", 60) {
        rig.tick();
    }
    println!("FUZZ DONE replay of {t} ticks; {}", rig.server.status());
    report("replayed");
}

/// One request many times in one packet, for every type: what the tick it
/// comes in costs, what is sent for it, what stays and what the ticks after
/// it cost. A line a type.
fn flood(mut rig: Rig, seed: u64) {
    let times: usize = number("FUZZ_TIMES", 1000);
    let account: u64 = number("FUZZ_ACCOUNT", ADMIN);
    let same = number("FUZZ_SAME", 1) == 1;
    let bad: f64 = number("FUZZ_BAD", 0.0);
    let (only, skip) = (nums("FUZZ_ONLY"), nums("FUZZ_SKIP"));
    let mut r = Rng(seed);
    println!("flood of {times}, account {account}, the same body {same}, bad {bad}");
    println!("FLOOD type bytes_in ms ms_wall bytes_out ratio MB_more later_ms_most later_ms_last later_bytes loose vehicles");
    for type_id in (1..=TYPES).chain([1001, 1002, 1014, 1015]) {
        if skip.contains(&type_id) || !(only.is_empty() || only.contains(&type_id)) {
            continue;
        }
        let mut usual = Vec::new();
        for _ in 0..12 {
            usual.push(rig.tick());
        }
        rig.server.link_mut().take_sent();
        rig.server.take_log();
        let view = rig.view();
        let Some(&me) = view.me.get(&account) else {
            rig.join(account);
            println!("FLOOD {type_id}: out of the game, joined again");
            continue;
        };
        let mut focus = Focus::default();
        focus.types = vec![type_id];
        focus.vehicles = view.vehicles.iter().rev().take(3).map(|v| v.0).collect();
        focus.people = view.people.iter().take(3).copied().collect();
        focus.objects = view.objects.iter().take(3).map(|v| v.0).collect();
        // One that does something, if one of some does: tried first.
        let make = |r: &mut Rng, rig: &Rig| {
            let mut m = Make { r, v: &view, gone: &rig.gone, names: &rig.names, areas: &rig.areas, me, bad, focus: &focus, out: Vec::new() };
            match type_id {
                1014 => spawn_message(&mut m, &rig.bench),
                1001 => {
                    let mut hs = good_handshake();
                    hs.dlc_flags = 0x7;
                    sw_proto::encode(&[Message::Handshake(hs), Message::SetLoaded]).unwrap()
                }
                1002 => sw_proto::encode(&[Message::SetLoaded]).unwrap(),
                1015 => sw_proto::encode(&[Message::RequestModFileDownload { index: 0, flag_14: true }]).unwrap(),
                _ => {
                    m.body(type_id);
                    m.out
                }
            }
        };
        let first = make(&mut r, &rig);
        let mut one: Vec<Vec<u8>> = Vec::with_capacity(times);
        for _ in 0..times {
            one.push(if same { first.clone() } else { make(&mut r, &rig) });
        }
        let bytes = if type_id > TYPES {
            // Whole packets: their messages behind one another in one.
            let mut p = Vec::new();
            let mut n = 0u32;
            for b in &one {
                n += u32::from_le_bytes(b[..4].try_into().unwrap());
                p.extend(&b[4..]);
            }
            [&n.to_le_bytes()[..], &p].concat()
        } else {
            pool(&one.into_iter().map(|b| (type_id, b)).collect::<Vec<_>>())
        };
        let had = os::now().1;
        rig.packet(account, &bytes);
        let took = rig.tick();
        let wall = rig.wall;
        let out: usize = rig.server.link_mut().take_sent().iter().map(|s| s.data.len()).sum();
        let more = os::now().1.saturating_sub(had) >> 20;
        let (mut most, mut last, mut later) = (Duration::ZERO, Duration::ZERO, 0usize);
        for _ in 0..number("FUZZ_AFTER", 30) {
            last = rig.tick();
            most = most.max(last);
            later += rig.server.link_mut().take_sent().iter().map(|s| s.data.len()).sum::<usize>();
        }
        let lines = rig.server.take_log();
        let (lines, length) = (lines.len(), lines.iter().map(|l| l.text.len() + 32).sum::<usize>());
        let s = rig.server.sessions_mut();
        let (loose, vehicles) = (s.loose.len(), s.world.as_ref().map_or(0, |w| w.spawned().len()));
        println!(
            "FLOOD {type_id} {} {} {} {out} {:.1} {more} {} {} {later} {loose} {vehicles} log {} {} usual {} first {}",
            bytes.len(),
            took.as_millis(),
            wall.as_millis(),
            (out + later) as f64 / bytes.len() as f64,
            most.as_millis(),
            last.as_millis(),
            lines,
            length,
            usual.iter().sum::<Duration>().as_millis() / 12,
            hex(&first, 60),
        );
        // What stays would count against the next type.
        if last > usual[11] * 2 + Duration::from_millis(20) || loose > 300 || vehicles > 20 || !only.is_empty() {
            let Some(new) = Rig::new(seed, number("FUZZ_BARE", 0) == 1) else { return };
            rig = new;
        }
    }
    println!("FUZZ DONE flood");
}
