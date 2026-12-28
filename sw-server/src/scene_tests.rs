//! The scene of the real game's test runs (`tools/scene`), played without a
//! game: the world of a server's configuration made as `main` makes it, its
//! addons run, and one player in it who does what a client does without a
//! human - loads, asks for the tiles and vehicles he is told of, says where
//! he is, goes where he is put, says he is dead and asks to come back.
//!
//! ```text
//! SW_GAME_ROM=<rom> SW_SCENE=<server folder: server_config.xml and the
//!     addons its playlists name> [SW_SCENE_TICKS=6000] [SW_SCENE_AGAIN=3000]
//!     [SW_SCENE_MAP=1] [SW_SCENE_TREES=x,z,r] [SW_SCENE_GROUND=x0,x1,z0,z1,step]
//!     [SW_SCENE_MOTION=1] [SW_SCENE_RATE=60|120|180] [SW_SCENE_FAST=0.25]
//!     cargo test -p sw-server scene_without_the_game -- --nocapture
//! ```
//!
//! Prints the server's log, what the player is told that no one here can
//! read, and at the end what his copy of the world holds that the server's
//! does not, and the other way round. `SW_SCENE_AGAIN`: he leaves then, comes
//! back and is held against the server for that many ticks more.
//! `SW_SCENE_MAP`: where the tiles and the forests are, `SW_SCENE_TREES`:
//! where the trees near a place are, `SW_SCENE_GROUND`: how high the ground is,
//! to set a scene by. `SW_SCENE_MOTION`: every place he is told of a vehicle
//! (message 18). `SW_SCENE_RATE`: the physics' sub-steps a second in place of
//! the configuration's `physics_timestep`; `SW_SCENE_FAST`: the server's
//! `--fast-contacts`.

use std::collections::{BTreeMap, BTreeSet};

use sw_proto::{Event, Message, Object, Pool, Request};

use crate::config::ServerConfig;
use crate::handshake::tests::{good_handshake, AnyTicket};
use crate::session::{Outgoing, PeerId, Sessions};

const ACCOUNT: u64 = 42;

/// What the player's game would have of the world.
#[derive(Default)]
struct Copy {
    at: [f64; 3],
    /// His character.
    own: Option<u32>,
    /// What he has to ask at the next tick.
    asks: Vec<Request>,
    vehicles: BTreeMap<u32, [f64; 3]>,
    objects: BTreeMap<u32, Option<Object>>,
    down: BTreeSet<([i32; 2], u32)>,
    /// Tiles told, and those whose state came.
    tiles: BTreeMap<(i32, i32), bool>,
    ready: bool,
    dead: bool,
    /// Each place a vehicle is told at is said.
    motion: bool,
    counts: BTreeMap<u32, (usize, usize)>,
    /// Types whose body no decoder reads.
    unread: BTreeMap<u32, usize>,
}

impl Copy {
    fn take(&mut self, peer: PeerId, out: &[Outgoing], tick: u32) {
        for message in out.iter().filter(|o| o.peer_id == peer).flat_map(|o| &o.messages) {
            match message {
                Message::Update(update) => {
                    let Pool::Items(items) = &update.events else { continue };
                    for item in items {
                        let count = self.counts.entry(item.type_id).or_default();
                        *count = (count.0 + 1, count.1 + item.body.len());
                        match (Pool::Items(vec![item.clone()])).events() {
                            Some(events) => events.into_iter().for_each(|e| self.told(e, tick)),
                            None => {
                                if item.type_id == 85 {
                                    let at = |k: usize| f64::from_le_bytes(item.body[2 + 8 * k..10 + 8 * k].try_into().unwrap());
                                    self.at = [at(0), at(1), at(2)];
                                    println!("scene: tick {tick}: told to be at {:.1?}", self.at);
                                }
                                *self.unread.entry(item.type_id).or_default() += 1;
                            }
                        }
                    }
                }
                Message::TransformStream(stream) => {
                    for v in &stream.vehicles {
                        if let Some(at) = self.vehicles.get_mut(&v.vehicle_id) {
                            if self.motion {
                                println!("scene: tick {tick}: vehicle {} told at {:.3?} of {}, interval {}, resting {}, of {} bodies {} is the first, others {:.2?}", v.vehicle_id, v.place.1, stream.tick, v.interval, v.resting, v.bodies(), v.reference, v.others.iter().map(|o| o.1).collect::<Vec<_>>());
                            }
                            *at = v.place.1;
                        }
                    }
                }
                _ => {}
            }
        }
    }

    fn told(&mut self, event: Event, tick: u32) {
        match event {
            Event::NotifyReadyToSpawn => self.ready = true,
            Event::AddTile { x, y, .. } => {
                self.tiles.insert((x, y), false);
                self.asks.push(Request::UpdateTileState { x, y });
            }
            Event::UpdateTileState { x, y, .. } => {
                self.tiles.insert((x, y), true);
            }
            Event::RemoveTile { x, y } => {
                self.tiles.remove(&(x, y));
            }
            Event::AddVehicle(v) => {
                if self.vehicles.insert(v.vehicle_id, [f64::NAN; 3]).is_some() {
                    println!("scene: tick {tick}: vehicle {} is told twice", v.vehicle_id);
                }
                self.asks.push(Request::GetVehicleData { vehicle_id: v.vehicle_id });
                self.asks.push(Request::GetVehicleState { vehicle_id: v.vehicle_id });
            }
            Event::RemoveVehicle { vehicle_id } => {
                if self.vehicles.remove(&vehicle_id).is_none() {
                    println!("scene: tick {tick}: vehicle {vehicle_id} is taken away and was not told");
                }
            }
            Event::AddObject { object_id, data } => {
                let object = Object::decode(&data);
                if object.is_none() {
                    println!("scene: tick {tick}: object {object_id} does not read ({} bytes)", data.len());
                }
                if self.objects.insert(object_id, object).is_some() {
                    println!("scene: tick {tick}: object {object_id} is told twice");
                }
            }
            Event::RemoveObject { object_id } => {
                if self.objects.remove(&object_id).is_none() {
                    println!("scene: tick {tick}: object {object_id} is taken away and was not told");
                }
            }
            Event::UpdateTree { kind: 0, cell, tree, .. } => {
                self.down.insert((cell, tree));
            }
            Event::RespawnCharacter { position, .. } => {
                println!("scene: tick {tick}: back at {position:.1?}");
                self.at = position;
                self.dead = false;
            }
            Event::KillCharacter { object_id } if self.own == Some(object_id) => {
                // The answer to its own word is this event again.
                if !self.dead {
                    println!("scene: tick {tick}: character {object_id} died");
                    self.dead = true;
                    self.asks.push(Request::NotifyDead);
                    self.asks.push(Request::RespawnPlayer);
                }
            }
            _ => {}
        }
    }
}

struct Run {
    s: Sessions,
    cfg: ServerConfig,
    dir: std::path::PathBuf,
}

impl Run {
    fn tick(&mut self, peer: PeerId, messages: &[Message]) -> Vec<Outgoing> {
        self.s.begin_tick((self.s.network_tick() as u64 + 1) * 16, 16);
        let mut out = Vec::new();
        if !messages.is_empty() {
            out.extend(self.s.handle_packet(&self.cfg, &AnyTicket, peer, ACCOUNT, &sw_proto::encode(messages).unwrap()));
        }
        if self.s.take_reload_request() {
            self.s.reload_playlists(&self.cfg, &self.dir);
        }
        out.extend(self.s.end_tick());
        let tick = self.s.network_tick();
        for note in self.s.take_log() {
            println!("scene: tick {tick}: {:?} {}", note.level, note.text);
        }
        out
    }

    /// The player joins and is in the world for `ticks` ticks.
    fn stay(&mut self, peer: PeerId, ticks: u32) -> Copy {
        let mut copy = Copy { motion: std::env::var("SW_SCENE_MOTION").is_ok(), ..Copy::default() };
        let handshake = sw_proto::ClientHandshake { dlc_flags: crate::handshake::server_dlc_flags(&self.cfg), ..good_handshake() };
        self.s.connection_opened(peer, ACCOUNT);
        self.tick(peer, &[Message::Handshake(handshake)]);
        for n in 0..ticks {
            let mut items = std::mem::take(&mut copy.asks);
            if n == 1 {
                let character = self.s.peer(peer).and_then(|p| p.character());
                copy.at = character.map_or([0.0; 3], Object::position);
                copy.own = character.map(|c| c.id as u32);
                items.push(Request::NotifyWaitingToSpawn);
            }
            if n > 1 {
                items.push(Request::SetAuthoritativeTransform { position: copy.at, vec_28: copy.at, parent_ids: [0, 0] });
            }
            let mut messages = Vec::new();
            if n == 0 {
                messages.push(Message::SetLoaded);
            }
            messages.push(Message::Request(sw_proto::ClientRequest { peer_id: peer, requests: sw_proto::Requests { items, rest: None } }));
            let began = std::time::Instant::now();
            let out = self.tick(peer, &messages);
            let took = began.elapsed().as_secs_f64() * 1e3;
            if took > 50.0 {
                println!("scene: tick {}: took {took:.0} ms", self.s.network_tick());
            }
            copy.take(peer, &out, self.s.network_tick());
        }
        copy
    }

    /// What of the player's copy is not the server's.
    fn compare(&self, copy: &Copy) {
        let world = self.s.world().unwrap();
        let ours: BTreeMap<u32, [f64; 3]> = world.spawned().iter().map(|v| (v.id, v.transform.pos)).collect();
        for (id, at) in &ours {
            match copy.vehicles.get(id) {
                None => println!("scene: end: vehicle {id} at {at:.1?} was not told"),
                Some(told) => println!("scene: end: vehicle {id} at {at:.1?}, its reference body told at {told:.1?}"),
            }
        }
        copy.vehicles.keys().filter(|id| !ours.contains_key(id)).for_each(|id| println!("scene: end: vehicle {id} is only the player's"));
        println!("scene: end: ready {}, {} tile(s) told, without their state: {:?}", copy.ready, copy.tiles.len(), copy.tiles.iter().filter(|t| !t.1).map(|t| t.0).collect::<Vec<_>>());
        println!("scene: end: {} object(s) told, {} tree(s) told down", copy.objects.len(), copy.down.len());
        for cell in self.s.forest().cells() {
            for (n, state) in cell.state.iter().enumerate().filter(|(_, s)| **s != [0; 2]) {
                let told = copy.down.contains(&([cell.key.0, cell.key.1], n as u32));
                println!("scene: end: tree {n} of {:?} at {:.1?}: burns {}, gone {}, told in this stay that it fell {told}", cell.key, cell.stands(n as u32), state[0], state[1] & sw_core::forest::flag::GONE != 0);
            }
        }
        println!("scene: end: events by type (count, bytes): {:?}", copy.counts);
        println!("scene: end: types not read here: {:?}", copy.unread);
    }
}

#[test]
fn scene_without_the_game() {
    let var = |name: &str| std::env::var(name).ok();
    let (Some(rom), Some(dir)) = (var("SW_GAME_ROM"), var("SW_SCENE")) else {
        println!("scene: SW_GAME_ROM or SW_SCENE not set, nothing tried");
        return;
    };
    let number = |name: &str, or: u32| var(name).and_then(|v| v.parse().ok()).unwrap_or(or);
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    let (rom, dir) = (std::path::PathBuf::from(rom), std::path::PathBuf::from(dir));
    let mut cfg = ServerConfig::load_or_create(&dir).expect("the configuration").0;
    cfg.whitelist.clear();
    cfg.admins = vec![ACCOUNT];
    let flags = crate::config::event_flags(std::time::SystemTime::now());
    let mut world = crate::generate::generate(&rom, &crate::generate::Plan::of(&cfg, flags)).expect("a world");
    world.set_settings(&cfg.game_settings(flags)).expect("settings");
    world.set_characters_generated(true);
    println!("scene: {}", world.summary());
    if var("SW_SCENE_MAP").is_some() {
        let mut tiles = world.tiles();
        tiles.retain(|t| t.0.abs() < 20 && t.1.abs() < 20 && !t.2.is_empty());
        tiles.sort_by_key(|t| t.0 * t.0 + t.1 * t.1);
        tiles.iter().for_each(|(x, y, name)| println!("scene: tile {x} {y} {name}"));
    }
    if let Some(fast) = var("SW_SCENE_FAST").and_then(|v| v.parse::<f64>().ok()) {
        sw_core::space::backend::FAST_CONTACTS.store(fast.to_bits(), std::sync::atomic::Ordering::Relaxed);
    }
    let mut s = Sessions::new();
    (s.weapon_dlc_enabled, s.arid_dlc, s.space_dlc) = (cfg.dlc_weapons, cfg.dlc_arid, cfg.dlc_space);
    s.event_flags = flags;
    s.set_world(world);
    s.set_definitions(sw_core::definition::Catalog::new(rom.join("data/definitions")));
    s.set_game(Some(&rom), cfg.unlock_all_islands, cfg.day_length as u32);
    s.apply_config_overrides(cfg.override_time, cfg.override_weather, cfg.override_wind);
    s.set_physics(Some(rom.clone()));
    let rate = number("SW_SCENE_RATE", 0);
    if let Some(rate) = Some(rate).filter(|r| *r > 0).or(cfg.physics_timestep_rate()) {
        s.fix_physics_rate(rate);
    }
    let count = s.load_playlists(&cfg, &dir);
    println!("scene: {count} addon(s)");
    let mut run = Run { s, cfg, dir };
    for _ in 0..30 {
        run.tick(1, &[]);
    }
    if var("SW_SCENE_MAP").is_some() {
        for cell in run.s.forest().cells().iter().filter(|c| c.key.0.abs() < 40 && c.key.1.abs() < 40) {
            let feet = |k: usize| (0..cell.trees.len() as u32).map(move |n| cell.stands(n)[k]);
            let span = |k: usize| (feet(k).fold(f64::MAX, f64::min), feet(k).fold(f64::MIN, f64::max));
            println!("scene: forest cell {:?}: {} tree(s), x {:.0?}, y {:.0?}, z {:.0?}", cell.key, cell.trees.len(), span(0), span(1), span(2));
        }
    }
    let copy = run.stay(1, number("SW_SCENE_TICKS", 6000));
    // `SW_SCENE_GROUND=x0,x1,z0,z1,step`: how high the ground is there (what
    // is loaded around the player at the end).
    let window: Option<Vec<f64>> = var("SW_SCENE_GROUND").and_then(|v| v.split(',').map(|n| n.trim().parse().ok()).collect());
    if let Some(&[x0, x1, z0, z1, step]) = window.as_deref() {
        let line = |from: f64, to: f64| (0..).map(move |k| from + step * f64::from(k)).take_while(move |v| *v <= to);
        println!("scene: ground: z across, x down; z {:?}", line(z0, z1).collect::<Vec<_>>());
        for x in line(x0, x1) {
            let heights: Vec<String> = line(z0, z1).map(|z| run.s.physics().unwrap().ray_distance([x, 200.0, z], [0.0, -1.0, 0.0], 400.0).map_or("-".into(), |d| format!("{:.1}", 200.0 - d))).collect();
            println!("scene: ground {x}: {}", heights.join(" "));
        }
    }
    // `SW_SCENE_TREES=x,z,r`: the trees there (cell, number, foot, height,
    // burns and flags), to choose a stand by.
    let near: Option<Vec<f64>> = var("SW_SCENE_TREES").and_then(|v| v.split(',').map(|n| n.trim().parse().ok()).collect());
    if let Some(&[x, z, r]) = near.as_deref() {
        for cell in run.s.forest().cells() {
            for (n, tree) in cell.trees.iter().enumerate() {
                let at = cell.stands(n as u32);
                if (at[0] - x).hypot(at[2] - z) < r {
                    println!("scene: tree {n} of {:?} at {at:.2?}, {:.1} m, {:?}", cell.key, tree.size * 10.0, cell.state[n]);
                }
            }
        }
    }
    run.compare(&copy);
    let again = number("SW_SCENE_AGAIN", 0);
    if again > 0 {
        run.s.connection_closed(1, &AnyTicket, sw_net::DisconnectReason::ClientLeft);
        for _ in 0..600 {
            run.tick(1, &[]);
        }
        println!("scene: the player comes back");
        let back = run.stay(2, again);
        run.compare(&back);
    }
}
