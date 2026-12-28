//! Players' vehicles spawned at a live server's base (island 43) as the
//! live server spawns them: the recorded `request_spawn_vehicle` (a file of
//! `sw-server --record`, which holds the players' Steam data: never in git)
//! handled by a session with the game's tiles, then a few seconds of the
//! world. Each vehicle the spawn cut the document into is followed: where
//! it is, how it is turned, and the connections made and let go.
//!
//! ```text
//! SW_GAME_ROM=<rom> SW_SPAWN_CAPTURE=<client-*.jsonl> [SW_SPAWN_PICK=1,4] [SW_SPAWN_TICKS=300]
//!     cargo test -p sw-server spawned_at_the_base -- --nocapture
//! ```
//!
//! `SW_SPAWN_PICK`: which of the capture's spawns, counted from 0 (all of
//! them when unset). Prints lines starting `physics: spawn`.

use sw_proto::{Event, Message, Pool, Request, Transform};

use crate::config::ServerConfig;
use crate::handshake::tests::{good_handshake, AnyTicket};
use crate::session::{Outgoing, Sessions};

fn field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let marker = format!("\"{key}\": ");
    let start = line.find(&marker)? + marker.len();
    let rest = &line[start..];
    let rest = rest.strip_prefix('"').unwrap_or(rest);
    let end = rest.find(['"', ',', '}'])?;
    Some(&rest[..end])
}

fn unhex(s: &str) -> Vec<u8> {
    (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap_or(0)).collect()
}

/// Every `request_spawn_vehicle` of a capture, with its second; of a
/// vehicle's file (`.xml`), one with the file's text for the vehicle
/// ([`crate::prepare::prepare`] takes that in tests).
pub(crate) fn recorded_spawns(path: &str) -> Vec<(f64, sw_proto::RequestSpawnVehicle)> {
    if path.ends_with(".xml") {
        let text = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
        let name = std::path::Path::new(path).file_stem().unwrap_or_default().to_string_lossy().into_owned();
        // Beside where [`at_the_base`] puts the player.
        let transform = sw_proto::Transform { pos: [-8050.0, 19.0, 11150.0], ..Default::default() };
        return vec![(0.0, sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&text), str_c0: name.into_bytes(), transform, ..Default::default() })];
    }
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut out = Vec::new();
    for line in text.lines().filter(|l| l.len() > 4000 && field(l, "dir") == Some("c2s")) {
        let Some(hex) = field(line, "hex") else { continue };
        let t = field(line, "t").and_then(|t| t.parse().ok()).unwrap_or(0.0);
        for m in sw_proto::decode(&unhex(hex)).messages {
            if let Message::RequestSpawnVehicle(r) = m {
                out.push((t, r));
            }
        }
    }
    out
}

fn request(items: Vec<Request>) -> Message {
    Message::Request(sw_proto::ClientRequest { peer_id: 2, requests: sw_proto::Requests { items, rest: None } })
}

fn tick(s: &mut Sessions, cfg: &ServerConfig, msgs: &[Message]) -> Vec<Outgoing> {
    let now = (s.network_tick() as u64 + 1) * 16;
    s.begin_tick(now, 16);
    let mut out = if msgs.is_empty() { Vec::new() } else { s.handle_packet(cfg, &AnyTicket, 2, 43, &sw_proto::encode(msgs).unwrap()) };
    out.extend(s.end_tick());
    out
}

/// The connection events (48, 49) peer 2 was sent.
fn connection_events(out: &[Outgoing]) -> Vec<Event> {
    let mut told = Vec::new();
    for m in out.iter().filter(|o| o.peer_id == 2).flat_map(|o| &o.messages) {
        let Message::Update(u) = m else { continue };
        let Pool::Items(items) = &u.events else { continue };
        let ours: Vec<_> = items.iter().filter(|i| matches!(i.type_id, 48 | 49 | 184 | 185)).cloned().collect();
        told.extend(Pool::Items(ours).events().unwrap_or_default());
    }
    told
}

/// The angle in degrees between two rotations.
fn angle(a: [f32; 4], b: [f32; 4]) -> f64 {
    let dot: f64 = (0..4).map(|i| f64::from(a[i]) * f64::from(b[i])).sum();
    2.0 * dot.abs().min(1.0).acos().to_degrees()
}

/// A session at island 43 with one player standing by the workbenches.
fn at_the_base(rom: &std::path::Path) -> Option<(Sessions, ServerConfig, [f64; 3])> {
    at_the_base_with(rom, std::env::var("SW_SPAWN_WAR").is_ok_and(|v| v == "1"))
}

pub(crate) fn at_the_base_with(rom: &std::path::Path, war: bool) -> Option<(Sessions, ServerConfig, [f64; 3])> {
    // As a live server runs: infinite everything (the electricity by
    // the wires and the game's `infinite_batteries`, no `--free-power`
    // since 2026-11-23), the weapons DLC on (2026-11-22). `SW_SPAWN_WAR=1`: ceasefire off and
    // vehicle, player and NPC damage on (the live config has ceasefire on
    // and damage off).
    let cfg = ServerConfig {
        infinite_money: true,
        infinite_resources: true,
        // `SW_SPAWN_POWER=N`: the electricity by the wires (the menu's
        // infinite batteries off), and every N ticks what each vehicle's
        // stores hold.
        infinite_batteries: std::env::var("SW_SPAWN_POWER").is_err(),
        infinite_fuel: true,
        infinite_ammo: true,
        dlc_weapons: true,
        ceasefire: !war,
        vehicle_damage: war,
        player_damage: war,
        npc_damage: war,
        // Only who is authorised may spawn (the account [`tick`] sends as).
        authorized: vec![43],
        ..ServerConfig::default()
    };
    let mut s = Sessions::new();
    s.weapon_dlc_enabled = cfg.dlc_weapons;
    let mut world = crate::world::tests::sample();
    world.set_settings(&cfg.game_settings(crate::config::event_flags(std::time::SystemTime::now()))).expect("settings");
    let map = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/world_tiles.txt")).ok()?;
    for line in map.lines() {
        let mut words = line.split_whitespace();
        if let (Some("tile"), Some(x), Some(y), Some(name)) = (words.next(), words.next(), words.next(), words.next()) {
            let tile = Event::InitTile { x: x.parse().unwrap(), y: y.parse().unwrap(), name: name.as_bytes().to_vec(), flag: false };
            crate::world::tests::add_recorded(&mut world, tile.to_item().unwrap());
        }
    }
    s.set_world(world);
    s.set_definitions(sw_core::definition::Catalog::new(rom.join("data/definitions")));
    s.set_game(Some(rom), false, 30);
    s.set_physics(Some(rom.to_path_buf()));
    let mut hs = good_handshake();
    hs.name = b"tester".to_vec();
    hs.dlc_flags = 0x7;
    tick(&mut s, &cfg, &[Message::Handshake(hs)]);
    tick(&mut s, &cfg, &[Message::SetLoaded]);
    let base = [-8050.0f64, 15.0, 11110.0];
    let travel: Vec<u8> = base.iter().flat_map(|v| v.to_le_bytes()).chain([0]).collect();
    tick(&mut s, &cfg, &[request(vec![Request::Other { type_id: 34, body: travel }])]);
    for _ in 0..70 {
        tick(&mut s, &cfg, &[request(vec![Request::SetAuthoritativeTransform { position: base, vec_28: base, parent_ids: [0, 0] }])]);
    }
    Some((s, cfg, base))
}

/// What became of one recorded spawn: per vehicle (id, its name, its
/// transform `ticks` after the request, its rotation against the first
/// vehicle's then and at its load), and every connection event.
pub(crate) struct Spawned {
    pub(crate) events: Vec<(u32, Event)>,
    pub(crate) first: Vec<(u32, Transform)>,
    pub(crate) last: Vec<(u32, Transform)>,
    /// (tick, event type) of what the weapons made known.
    pub(crate) weapons: Vec<(u32, u32)>,
}

pub(crate) fn spawn_at_the_base(rom: &std::path::Path, spawn: &sw_proto::RequestSpawnVehicle, ticks: u32, label: &str) -> Option<Spawned> {
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    let (mut s, cfg, base) = at_the_base(rom)?;
    let before: Vec<u32> = s.world().unwrap().spawned().iter().map(|v| v.id).collect();
    let stand = || request(vec![Request::SetAuthoritativeTransform { position: base, vec_28: base, parent_ids: [0, 0] }]);
    let mut events = Vec::new();
    let mut first: Vec<(u32, Transform)> = Vec::new();
    let mut last = Vec::new();
    // `SW_SPAWN_LAUNCH=T`: from tick T to T+9 every connected hardpoint
    // body's "Launch" is held on (as a button wired to it would).
    let launch: Option<u32> = std::env::var("SW_SPAWN_LAUNCH").ok().and_then(|v| v.parse().ok());
    let mut launched_at: Vec<(u32, [f64; 3])> = Vec::new();
    let mut weapons_told: Vec<(u32, u32)> = Vec::new();
    for t in 0..ticks {
        if launch.is_some_and(|l| (l..l + 10).contains(&t)) {
            for v in s.world_mut().unwrap().spawned_mut().iter_mut().filter(|v| !before.contains(&v.id)) {
                let Some(logic) = v.logic.as_mut() else { continue };
                let inputs: Vec<u32> = logic.connectors().iter().filter(|c| c.kind == sw_core::logic::connector::types::HARDPOINT_BODY && c.connected).map(|c| c.slots.input_bool).collect();
                let (bools, _, _) = logic.values_mut();
                for i in inputs {
                    bools[i as usize] = true;
                }
            }
            if launch == Some(t) {
                launched_at = s.world().unwrap().spawned().iter().filter(|v| !before.contains(&v.id)).map(|v| (v.id, v.transform.pos)).collect();
            }
        }
        if launch.is_some_and(|l| t > l && (t - l) % 15 == 0) {
            for v in s.world().unwrap().spawned().iter().filter(|v| !before.contains(&v.id)) {
                let Some(&(_, p0)) = launched_at.iter().find(|(id, _)| *id == v.id) else { continue };
                let p = v.transform.pos;
                let d: Vec<f64> = (0..3).map(|k| p[k] - p0[k]).collect();
                let lit: Vec<String> = v.logic.as_ref().map(|l| l.connectors().iter().filter(|c| c.kind >= 7 && c.kind <= 8).map(|c| format!("k{} conn {} launch {} cd {}", c.kind, c.connected, c.is_launch, c.cooldown)).collect()).unwrap_or_default();
                eprintln!("physics: spawn {label}: {} ticks after launch vehicle {} moved ({:.2}, {:.2}, {:.2}) {lit:?}", t - launch.unwrap(), v.id, d[0], d[1], d[2]);
            }
        }
        hold_weapons(&mut s, &before, t);
        if let Some(n) = std::env::var("SW_SPAWN_POWER").ok().and_then(|v| v.parse::<u32>().ok()).filter(|n| *n > 0 && t % n == 0) {
            for v in s.world().unwrap().spawned().iter().filter(|v| !before.contains(&v.id)) {
                let Some(logic) = v.logic.as_ref() else { continue };
                let grid = &logic.drive().power;
                let stores: Vec<String> = grid.slots.iter().filter(|x| x.store && x.p_capacity > 0.0).map(|x| format!("{:.0}/{:.0}{}", x.p_charge * x.p_capacity, x.p_capacity, if x.net == sw_core::drive::power::NONE { " unwired" } else { "" })).collect();
                let hp: Vec<String> = logic.connectors().iter().filter(|c| c.kind >= 7 && c.kind <= 8).map(|c| format!("k{} conn {}", c.kind, c.connected)).collect();
                eprintln!("physics: spawn {label}: tick {t} vehicle {} ({:?}) infinite {} stores {stores:?} hardpoints {hp:?}", v.id, v.transform.pos.map(|x| x.round()), grid.infinite);
            }
        }
        // `SW_SPAWN_PARTS=T`: at tick T, what each vehicle is made of
        // (its document's components by definition, blocks left out).
        if std::env::var("SW_SPAWN_PARTS").ok().and_then(|v| v.parse::<u32>().ok()) == Some(t) {
            for v in s.world().unwrap().spawned().iter().filter(|v| !before.contains(&v.id)) {
                let Some(text) = sw_proto::pack::unpack(v.definition.packed()).and_then(|t| String::from_utf8(t).ok()) else { continue };
                let Ok(plan) = sw_core::blueprint::Blueprint::parse(&text) else { continue };
                let mut by: std::collections::BTreeMap<String, u32> = Default::default();
                for body in &plan.bodies {
                    for c in &body.components {
                        let name = c.definition.to_string();
                        if !(name.starts_with("0") || name.starts_with("1") || name.starts_with("trans_")) {
                            *by.entry(name).or_default() += 1;
                        }
                    }
                }
                eprintln!("physics: spawn {label}: parts of vehicle {} ({} bodies): {by:?}", v.id, plan.bodies.len());
            }
        }
        // `SW_SPAWN_TOOLS=1`: every 30 ticks, and whenever one changes, each
        // tool (class 58) of the spawn: active, seen, what it holds.
        if std::env::var("SW_SPAWN_TOOLS").is_ok() {
            for v in s.world().unwrap().spawned().iter().filter(|v| !before.contains(&v.id)) {
                let Some(logic) = v.logic.as_ref() else { continue };
                for r in logic.tools() {
                    if t % 30 == 0 || r.active != r.seen {
                        eprintln!(
                            "physics: spawn {label}: tick {t} vehicle {} tool {} type {} body {} voxel {:?} ray {:?}->{:?} active {} seen {} held {:?}",
                            v.id, r.index, r.tool_type, r.body, r.voxel, r.start, r.end, r.active, r.seen, r.held
                        );
                    }
                }
            }
        }
        // `SW_SPAWN_RADARS=1`: every advanced radar of the spawn is held
        // on, and every 30 ticks each radar (classes 56 and the type-50
        // gates) prints what it is set to and what it reports.
        if std::env::var("SW_SPAWN_RADARS").is_ok() {
            for v in s.world_mut().unwrap().spawned_mut().iter_mut().filter(|v| !before.contains(&v.id)) {
                let Some(logic) = v.logic.as_mut() else { continue };
                let actives: Vec<u32> = logic.signals().iter().filter_map(|g| if let sw_core::logic::signal::Signal::Radar(r) = g { Some(r.active) } else { None }).collect();
                for a in actives {
                    logic.values_mut().0[a as usize] = true;
                }
            }
            if t % 30 == 29 {
                for v in s.world().unwrap().spawned().iter().filter(|v| !before.contains(&v.id)) {
                    let Some(logic) = v.logic.as_ref() else { continue };
                    for g in logic.signals() {
                        let sw_core::logic::signal::Signal::Radar(r) = g else { continue };
                        let c = logic.composite(r.data);
                        let shown: Vec<String> = (0..r.count as usize).map(|k| format!("[{:.1} m az {:.4} el {:.4} age {}]", c.numbers[4 * k], c.numbers[4 * k + 1], c.numbers[4 * k + 2], c.numbers[4 * k + 3])).collect();
                        eprintln!(
                            "physics: spawn {label}: tick {t} vehicle {} radar56 type {} range {} fov x {} y {} reach {:.0} every {} mode {} speed {} x{} limit {} pitch {} angle {:.3} found {} {shown:?}",
                            v.id, r.radar_type, r.range, r.fov[0], r.fov[1], r.reach, r.interval, r.mode, r.speed, r.sweep_speed, r.limit, r.pitch, r.angle, r.count
                        );
                    }
                    for g in logic.gates().iter().filter(|g| g.gate_type == sw_core::logic::sensor::types::RADAR) {
                        let n: Vec<f32> = (0..7).map(|k| logic.number(g.numbers + k)).collect();
                        eprintln!("physics: spawn {label}: tick {t} vehicle {} radar50 inputs fov/yaw/pitch {:?} outputs {:?} found {}", v.id, &n[..3], &n[3..], logic.on_off(g.bools + 2));
                    }
                }
            }
        }
        let msgs = if t == 0 { vec![Message::RequestSpawnVehicle(spawn.clone()), stand()] } else { vec![stand()] };
        let out = tick(&mut s, &cfg, &msgs);
        // `SW_SPAWN_EVENTS=N`: for the first N ticks, what peer 2 was sent:
        // each update's event types, and of `add_vehicle` and message 18 the
        // places (for comparing with a recording of the original).
        if std::env::var("SW_SPAWN_EVENTS").ok().and_then(|v| v.parse::<u32>().ok()).is_some_and(|n| t < n) {
            for m in out.iter().filter(|o| o.peer_id == 2).flat_map(|o| &o.messages) {
                match m {
                    Message::Update(u) => {
                        let events = u.events.events().unwrap_or_default();
                        if events.is_empty() {
                            continue;
                        }
                        eprintln!("physics: spawn {label}: tick {t} update {}: {:?}", u.tick, events.iter().map(Event::type_id).collect::<Vec<_>>());
                        for e in &events {
                            match e {
                                Event::AddVehicle(v) => eprintln!("physics: spawn {label}: tick {t} add_vehicle {} at {:?} rot {:?}", v.vehicle_id, v.transform.pos, v.transform.rot),
                                _ => {}
                            }
                        }
                    }
                    Message::TransformStream(stream) => {
                        for v in &stream.vehicles {
                            eprintln!("physics: spawn {label}: tick {t} motion {}: {} body(ies), the reference at {:?}", v.vehicle_id, v.bodies(), v.place);
                        }
                    }
                    other => eprintln!("physics: spawn {label}: tick {t} message {}", crate::session::message_name(other)),
                }
            }
        }
        weapon_events(&s, &out, &before, t, label, &mut weapons_told);
        let told = connection_events(&out);
        if !told.is_empty() && !events.iter().any(|(_, e)| matches!(e, Event::CreateConnection { .. })) && std::env::var("SW_SPAWN_CONNECTORS").is_ok() {
            for v in s.world().unwrap().spawned().iter().filter(|v| !before.contains(&v.id)) {
                let Some(logic) = v.logic.as_ref() else { continue };
                for c in logic.connectors() {
                    eprintln!(
                        "physics: spawn {label}: vehicle {} connector kind {} body {} voxel {:?} mirror {} point {:?} axis {:?} up {:?} connected {}",
                        v.id, c.kind, c.body, c.voxel, c.mirror, c.point, c.axis, c.up, c.connected
                    );
                }
            }
        }
        for e in told {
            eprintln!("physics: spawn {label}: tick {t} {e:?}");
            events.push((t, e));
        }
        // `SW_SPAWN_ROPES=N`: every N-th tick each rope of the world.
        if let Some(n) = std::env::var("SW_SPAWN_ROPES").ok().and_then(|v| v.parse::<u32>().ok()) {
            if t % n.max(1) == 0 || t < 4 {
                if let Some(p) = s.physics() {
                    for line in p.ropes_described() {
                        eprintln!("physics: spawn {label}: tick {t} {line}");
                    }
                }
            }
        }
        let world = s.world().unwrap();
        let ours: Vec<&crate::vehicle::Vehicle> = world.spawned().iter().filter(|v| !before.contains(&v.id)).collect();
        for v in &ours {
            if !first.iter().any(|(id, _)| *id == v.id) {
                first.push((v.id, v.transform));
            }
        }
        let reference = ours.first().map(|v| v.transform.rot);
        // `SW_SPAWN_WATCH=ID`: that vehicle every tick from its load for 30
        // ticks, each of its bodies' pieces.
        let watch: Option<u32> = std::env::var("SW_SPAWN_WATCH").ok().and_then(|v| v.parse().ok());
        if let Some(v) = watch.and_then(|w| ours.iter().find(|v| v.id == w)) {
            let start = first.iter().find(|(id, _)| *id == v.id).map(|(_, f)| *f).unwrap();
            // `SW_SPAWN_WATCH_EVERY=N`: every N-th tick of the whole run
            // in place of the first 120.
            let every: Option<u32> = std::env::var("SW_SPAWN_WATCH_EVERY").ok().and_then(|v| v.parse().ok());
            if first.len() == ours.len() && every.map_or(t < 120, |n| t % n.max(1) == 0) {
                let p = v.transform.pos;
                let pieces: Vec<String> = v.poses.iter().map(|(at, _)| format!("({:.2},{:.2},{:.2})", at[0] - start.pos[0], at[1] - start.pos[1], at[2] - start.pos[2])).collect();
                // How far its right side and its nose are up, degrees.
                let up = |axis: [f64; 3]| crate::vehicle::rotate(v.transform.rot, axis)[1].clamp(-1.0, 1.0).asin().to_degrees();
                eprintln!(
                    "physics: spawn {label}: watch tick {t} vehicle {} at ({:.3}, {:.3}, {:.3}) turned {:.2} roll {:.2} pitch {:.2} pieces {pieces:?}",
                    v.id,
                    p[0] - start.pos[0],
                    p[1] - start.pos[1],
                    p[2] - start.pos[2],
                    angle(start.rot, v.transform.rot),
                    up([1.0, 0.0, 0.0]),
                    up([0.0, 0.0, 1.0])
                );
            }
        }
        if t + 1 == ticks || [1, 2, 3, 5, 10, 20, 30, 45, 60, 90, 120].contains(&t) || t % 60 == 0 {
            for v in &ours {
                let p = v.transform.pos;
                let start = first.iter().find(|(id, _)| *id == v.id).map(|(_, f)| *f).unwrap();
                let moved = ((0..3).map(|k| (p[k] - start.pos[k]).powi(2)).sum::<f64>()).sqrt();
                let up = |axis: [f64; 3]| crate::vehicle::rotate(v.transform.rot, axis)[1].clamp(-1.0, 1.0).asin().to_degrees();
                eprintln!(
                    "physics: spawn {label}: tick {t} vehicle {} ({} bodies, {:.0} kg) at ({:.2}, {:.2}, {:.2}) moved {moved:.2} m, turned {:.1} deg since its load, {:.1} deg from the first vehicle, roll {:.2} pitch {:.2}",
                    v.id,
                    v.definition.bodies.len(),
                    v.definition.mass,
                    p[0],
                    p[1],
                    p[2],
                    angle(start.rot, v.transform.rot),
                    reference.map_or(0.0, |r| angle(r, v.transform.rot)),
                    up([1.0, 0.0, 0.0]),
                    up([0.0, 0.0, 1.0])
                );
            }
        }
        if t + 1 == ticks {
            last = ours.iter().map(|v| (v.id, v.transform)).collect();
        }
    }
    // `SW_SPAWN_SEAT=N`: the player sits in seat N of the first vehicle
    // and holds W for `SW_SPAWN_HOLD` ticks (default 300).
    if let Some(seat) = std::env::var("SW_SPAWN_SEAT").ok().and_then(|v| v.parse::<u32>().ok()) {
        let hold: u32 = std::env::var("SW_SPAWN_HOLD").ok().and_then(|v| v.parse().ok()).unwrap_or(300);
        let character = s.peer(2).and_then(|p| p.character()).map(|c| c.id as u32).unwrap_or(0);
        let world = s.world().unwrap();
        let v = world.spawned().iter().find(|v| !before.contains(&v.id)).unwrap();
        let id = v.id;
        let logic = v.logic.as_ref().unwrap();
        let place = v.definition.component_plans.iter().enumerate().find_map(|(b, plans)| {
            plans.iter().find_map(|c| (logic.seat_at(b as u32, c.position) == Some(seat)).then_some((b as u32, c.position)))
        });
        let Some((body, voxel)) = place else { panic!("no seat {seat} in vehicle {id}") };
        let words = [character, id, body, voxel[0] as u32, voxel[1] as u32, voxel[2] as u32];
        let sit = Request::Other { type_id: 12, body: words.iter().flat_map(|w| w.to_le_bytes()).collect() };
        tick(&mut s, &cfg, &[request(vec![sit])]);
        let at = |s: &Sessions| s.world().unwrap().spawned().iter().find(|v| v.id == id).map(|v| v.transform).unwrap();
        let start = at(&s);
        eprintln!("physics: spawn {label}: seat {seat} at body {body} voxel {voxel:?}, the vehicle at {:?}", start.pos);
        let keys = |bits: u64| request(vec![Request::Other { type_id: 100, body: [bits.to_le_bytes(), [0; 8]].concat() }]);
        // `SW_SPAWN_PRESS=x,y,z`: the button there is held for the first
        // half second (a player's start switch); W from `SW_SPAWN_W_FROM`
        // (default 0).
        let press: Option<[i32; 3]> = std::env::var("SW_SPAWN_PRESS").ok().and_then(|v| {
            let n: Vec<i32> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            (n.len() == 3).then(|| [n[0], n[1], n[2]])
        });
        let w_from: u32 = std::env::var("SW_SPAWN_W_FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
        for t in 0..hold {
            if let Some(voxel) = press.filter(|_| t == 0 || t == 30) {
                let v = s.world_mut().unwrap().spawned_mut().iter_mut().find(|v| v.id == id).unwrap();
                let pressed = v.logic.as_mut().unwrap().press(voxel, [0.5, 0.0, 0.0], t == 0, false);
                eprintln!("physics: spawn {label}: seated tick {t} {} {voxel:?}: {pressed:?}", if t == 0 { "pressed" } else { "let go of" });
            }
            let held = if t >= w_from { sw_core::drive::seat::button::UP } else { 0 };
            let out = tick(&mut s, &cfg, &[keys(held)]);
            if t % 60 == 59 {
                let v = s.world().unwrap().spawned().iter().find(|v| v.id == id).unwrap();
                let d = v.logic.as_ref().unwrap().drive();
                let cranks: Vec<String> = d.modular.e.iter().map(|e| format!("{:.2}", e.rps)).collect();
                let clutches: Vec<String> = d.modular.modules.iter().filter(|m| sw_core::drive::modular::CLUTCHES.contains(&m.kind)).map(|m| format!("{:.2}", m.clutch)).collect();
                let thr: Vec<String> = d.modular.m.iter().map(|g| format!("{:.2}/{:.2}", g.thr_fuel, g.thr_air)).collect();
                let spins: Vec<String> = d.wheels.iter().map(|w| format!("{:.2}{}", w.state.rotation_speed, if w.state.tracked { "t" } else { "" })).collect();
                let jets: Vec<String> = d.jets.iter().map(|c| format!("{:.1}", c.parts.iter().map(|p| p.rps).fold(0.0f32, f32::max))).collect();
                eprintln!(
                    "physics: spawn {label}: seated tick {t}: {} track(s), cranks {cranks:?} clutches {clutches:?} thr {thr:?} engines {:?} jets {jets:?} wheels {spins:?}",
                    d.tracks.len(),
                    d.engines.iter().map(|e| e.state.rps).collect::<Vec<_>>()
                );
            }
            for e in connection_events(&out) {
                eprintln!("physics: spawn {label}: seated tick {t} {e:?}");
                events.push((ticks + t, e));
            }
            if t % 60 == 59 {
                let now = at(&s);
                let d: Vec<f64> = (0..3).map(|k| now.pos[k] - start.pos[k]).collect();
                eprintln!("physics: spawn {label}: W held {} ticks: moved ({:.2}, {:.2}, {:.2}), turned {:.1} deg", t + 1, d[0], d[1], d[2], angle(start.rot, now.rot));
            }
        }
        last = s.world().unwrap().spawned().iter().filter(|v| !before.contains(&v.id)).map(|v| (v.id, v.transform)).collect();
    }
    for entry in s.take_log().into_iter().filter(|e| e.text.contains("spawn") || e.text.contains("loaded") || e.text.contains("seat")) {
        eprintln!("physics: spawn {label}: log {}", entry.text);
    }
    let count = |ty: u32| weapons_told.iter().filter(|(_, t)| *t == ty).count();
    eprintln!(
        "physics: spawn {label}: weapons told: 156 projectiles {}, 157 impacts {}, 53 damage {}, 52 contacts {}, 165 cook-offs {}, 116 EMPs {}, 77 casings {}",
        count(156),
        count(157),
        count(53),
        count(52),
        count(165),
        count(116),
        count(77)
    );
    Some(Spawned { events, first, last, weapons: weapons_told })
}

/// `SW_SPAWN_FIRE=T`: from tick T, for `SW_SPAWN_FIRE_TICKS` ticks (120),
/// every gun breech's and rocket launcher's trigger (`input_bool_0`) of the
/// spawned vehicles is held on, as a seat's trigger wired to it would.
/// `SW_SPAWN_ARM=1`: every warhead's arming input is held on throughout.
fn hold_weapons(s: &mut Sessions, before: &[u32], t: u32) {
    let fire: Option<u32> = std::env::var("SW_SPAWN_FIRE").ok().and_then(|v| v.parse().ok());
    let span: u32 = std::env::var("SW_SPAWN_FIRE_TICKS").ok().and_then(|v| v.parse().ok()).unwrap_or(120);
    let arm = std::env::var("SW_SPAWN_ARM").is_ok_and(|v| v == "1");
    let firing = fire.is_some_and(|f| (f..f + span).contains(&t));
    if !firing && !arm {
        return;
    }
    for v in s.world_mut().unwrap().spawned_mut().iter_mut().filter(|v| !before.contains(&v.id)) {
        let Some(logic) = v.logic.as_mut() else { continue };
        let parts = logic.weapons().parts();
        let (bools, _, _) = logic.values_mut();
        for p in parts {
            let on = match p.weapon_type {
                2 | 6 => firing,
                0 | 1 => arm,
                _ => false,
            };
            if on {
                if let Some(b) = bools.get_mut(p.trigger as usize) {
                    *b = true;
                }
            }
        }
    }
}

/// What the weapons made known this tick (events 52, 53, 77, 116, 156,
/// 158, 166 to the player), printed as they come, and every class-44 part
/// of the spawned vehicles whose rounds or detonation changed.
fn weapon_events(s: &Sessions, out: &[Outgoing], before: &[u32], t: u32, label: &str, told: &mut Vec<(u32, u32)>) {
    for m in out.iter().filter(|o| o.peer_id == 2).flat_map(|o| &o.messages) {
        let Message::Update(u) = m else { continue };
        let Pool::Items(items) = &u.events else { continue };
        for item in items.iter().filter(|i| matches!(i.type_id, 52 | 53 | 77 | 116 | 156 | 157 | 165)) {
            if told.iter().filter(|(_, ty)| *ty == item.type_id).count() < 12 {
                let decoded = Pool::Items(vec![item.clone()]).events().and_then(|e| e.into_iter().next());
                eprintln!("physics: spawn {label}: tick {t} weapons event {} {decoded:?}", item.type_id);
            }
            told.push((t, item.type_id));
        }
    }
    if t % 30 == 0 {
        let flying = s.projectiles().list.len();
        for v in s.world().unwrap().spawned().iter().filter(|v| !before.contains(&v.id)) {
            let Some(logic) = v.logic.as_ref() else { continue };
            let parts = logic.weapons().parts();
            if parts.is_empty() {
                continue;
            }
            let summary: Vec<String> = parts
                .iter()
                .map(|p| format!("t{}c{} b{} loaded {} stored {}{}", p.weapon_type, p.weapon_class, p.body, p.ammo_loaded, p.stored, if p.detonated { " DETONATED" } else { "" }))
                .collect();
            eprintln!("physics: spawn {label}: tick {t} vehicle {} weapons {summary:?}, {flying} projectiles in flight", v.id);
        }
    }
}

/// The recorded spawns, each at the base: the connections they are built
/// with are made and kept (none let go by itself within the run), and no
/// vehicle of a spawn is flung off.
#[test]
fn players_spawns_at_the_base_keep_their_connections() {
    let (Ok(rom), Ok(capture)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_SPAWN_CAPTURE")) else {
        eprintln!("physics: spawn: SW_GAME_ROM or SW_SPAWN_CAPTURE is not set: nothing checked");
        return;
    };
    let rom = std::path::PathBuf::from(rom);
    if !rom.join("data/tiles/island_43_multiplayer_base.xml").is_file() {
        eprintln!("physics: spawn: no island 43 under SW_GAME_ROM: nothing checked");
        return;
    }
    let pick: Option<Vec<usize>> = std::env::var("SW_SPAWN_PICK").ok().map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect());
    let ticks: u32 = std::env::var("SW_SPAWN_TICKS").ok().and_then(|v| v.parse().ok()).unwrap_or(300);
    let spawns = recorded_spawns(&capture);
    eprintln!("physics: spawn: {} spawn(s) in the capture", spawns.len());
    let mut failed = Vec::new();
    for (n, (t, spawn)) in spawns.iter().enumerate() {
        if pick.as_ref().is_some_and(|p| !p.contains(&n)) {
            continue;
        }
        let name = String::from_utf8_lossy(&spawn.str_c0).into_owned();
        let label = format!("{n} {name:?}");
        eprintln!("physics: spawn {label}: recorded at {t:.1} s, at {:?} turned {:?}", spawn.transform.pos, spawn.transform.rot);
        // `SW_SPAWN_XML=<dir>`: the spawn's definition as text, `spawn-N.xml`
        // there (the players' data: keep it out of git).
        if let Ok(dir) = std::env::var("SW_SPAWN_XML") {
            let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
            if let Some(sent) = sw_proto::pack::unpack(&spawn.blob_90) {
                if let Ok(read) = sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))) {
                    let _ = std::fs::write(std::path::Path::new(&dir).join(format!("spawn-{n}.xml")), read.xml);
                }
            }
        }
        let Some(done) = spawn_at_the_base(&rom, spawn, ticks, &label) else { continue };
        let made = done.events.iter().filter(|(_, e)| matches!(e, Event::CreateConnection { .. })).count();
        let let_go: Vec<_> = done.events.iter().filter(|(_, e)| matches!(e, Event::DestroyConnection { .. })).collect();
        // Only what a connection holds: a piece nothing joins to the rest
        // falls (or is pushed out of the hull it was built in) on its own.
        let held: Vec<u32> = done
            .events
            .iter()
            .filter_map(|(_, e)| match e {
                Event::CreateConnection { vehicle_a, vehicle_b, .. } => Some([*vehicle_a, *vehicle_b]),
                _ => None,
            })
            .flatten()
            .collect();
        let flung: Vec<_> = done
            .last
            .iter()
            .filter(|(id, _)| held.contains(id))
            .filter_map(|(id, l)| {
                let f = done.first.iter().find(|(i, _)| i == id)?.1;
                let d = ((0..3).map(|k| (l.pos[k] - f.pos[k]).powi(2)).sum::<f64>()).sqrt();
                (d > 5.0).then_some((*id, d))
            })
            .collect();
        eprintln!("physics: spawn {label}: {} vehicle(s), {made} connection(s) made, {} let go, flung {flung:?}", done.first.len(), let_go.len());
        let seated = std::env::var("SW_SPAWN_SEAT").is_ok();
        let launching = std::env::var("SW_SPAWN_LAUNCH").is_ok();
        if (!launching && !let_go.is_empty()) || (!seated && !launching && !flung.is_empty()) {
            failed.push((label, let_go.len(), flung));
        }
    }
    assert!(failed.is_empty(), "{failed:?}");
}

/// The weapons through the whole host, at the base under Bullet: a medium
/// warhead, armed (its `input_bool_0` held on, as a switch wired to it)
/// with an impact sensor of 5 m/s, dropped 25 m onto a 3 x 3 plate of
/// blocks. With the live configuration (ceasefire on) it lands and nothing
/// goes off, as in the original (`sub_140339C20`: a warhead does nothing
/// under settings+54). With ceasefire off and vehicle damage on (what the
/// menu's switches now set on the server too) the landing's change of
/// velocity sets it off: event 157 `spawn_impact` (ammunition 14, kind 1,
/// energy 2 for class 3) to every player, and the blast damages the plate
/// (event 53, 5000 E = 10 000).
#[test]
fn an_armed_warhead_dropped_on_a_plate_goes_off_unless_ceasefire() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("physics: warhead: SW_GAME_ROM is not set: nothing checked");
        return;
    };
    let rom = std::path::PathBuf::from(rom);
    if !rom.join("data/tiles/island_43_multiplayer_base.xml").is_file() || !rom.join("data/definitions/warhead_medium.xml").is_file() {
        eprintln!("physics: warhead: no island 43 or warhead under SW_GAME_ROM: nothing checked");
        return;
    }
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    let plate: String = (0..9).map(|i| format!(r#"<c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp x="{}" z="{}"/></o></c>"#, i % 3 - 1, i / 3 - 1)).collect();
    let plate = format!("<vehicle><bodies><body><components>{plate}</components></body></bodies></vehicle>");
    let warhead = r#"<vehicle><bodies><body><components><c d="warhead_medium"><o r="1,0,0,0,1,0,0,0,1"><impact_sensor_threshold value="5"/></o></c></components></body></bodies></vehicle>"#;
    for war in [false, true] {
        let (mut s, cfg, _) = at_the_base_with(&rom, war).expect("the base");
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let at = |y: f64| Transform { pos: [-8050.3, y, 11106.3], ..Transform::default() };
        let target = s.spawn_vehicle("plate", crate::vehicle::Definition::parse(&plate, Some(&mut catalog)).unwrap(), at(18.9)).expect("plate");
        let bomb = s.spawn_vehicle("warhead", crate::vehicle::Definition::parse(warhead, Some(&mut catalog)).unwrap(), at(45.0)).expect("warhead");
        let stand = || request(vec![Request::SetAuthoritativeTransform { position: [-8050.0, 15.0, 11110.0], vec_28: [-8050.0, 15.0, 11110.0], parent_ids: [0, 0] }]);
        let mut told = Vec::new();
        let mut impacts = Vec::new();
        let mut hits = Vec::new();
        for t in 0..400u32 {
            if let Some(logic) = s.world_mut().unwrap().spawned_mut().iter_mut().find(|v| v.id == bomb).and_then(|v| v.logic.as_mut()) {
                let parts = logic.weapons().parts();
                for p in parts {
                    logic.values_mut().0[p.trigger as usize] = true;
                }
            }
            let out = tick(&mut s, &cfg, &[stand()]);
            weapon_events(&s, &out, &[], t, "warhead", &mut told);
            for m in out.iter().filter(|o| o.peer_id == 2).flat_map(|o| &o.messages) {
                let Message::Update(u) = m else { continue };
                let Pool::Items(items) = &u.events else { continue };
                for item in items {
                    match item.type_id {
                        157 => impacts.push((t, sw_proto::damage::SpawnImpact::read(&item.body))),
                        53 => hits.push((t, sw_proto::damage::VehicleDamage::read(&item.body))),
                        _ => {}
                    }
                }
            }
        }
        let height = s.world().unwrap().spawned().iter().find(|v| v.id == bomb).map(|v| v.transform.pos[1]);
        let vehicles: Vec<(u32, [f64; 3])> = s.world().unwrap().spawned().iter().map(|v| (v.id, v.transform.pos)).collect();
        let log: Vec<String> = s.take_log().into_iter().map(|e| e.text).filter(|t| t.contains("destroyed")).collect();
        eprintln!("physics: warhead: war {war}: vehicles left {vehicles:?}; {log:?}");
        eprintln!("physics: warhead: war {war}: the warhead ended at y {height:?}; impacts {impacts:?}; damage {hits:?}");
        if !war {
            assert!(impacts.is_empty() && hits.is_empty(), "under ceasefire: {impacts:?} {hits:?}");
            assert!(height.is_some_and(|y| y < 25.0), "the warhead did not come down: {height:?}");
        } else {
            let [(_, Some(impact))] = &impacts[..] else { panic!("one impact wanted: {impacts:?}") };
            assert_eq!((impact.ammo, impact.kind, impact.energy, impact.vehicle_id), (14, 1, 2.0, bomb));
            assert!(hits.iter().any(|(_, h)| h.as_ref().is_some_and(|h| h.vehicle_id == target && h.amount == 10_000.0)), "no damage to the plate: {hits:?}");
        }
    }
}

/// What a player's spawn costs, end to end, as a live server runs it
/// (two threads read the vehicle, `main::SPAWN_THREADS`): each stage of
/// reading it (cold: a thread's first vehicle, every component definition
/// read from disk; warm: the definitions cached), then tick by tick at the
/// base - the tick it is taken in, the streamer's wait (0 to 60 ticks, the
/// original's), the tick it is loaded (into the physics, event 43), the
/// tick the client's requests for its data and state are answered, and
/// the ticks after - each tick's time and its zones (`sw_core::prof`).
/// A vehicle's file (`<name>.xml|`) can stand for a recording: all but the
/// translation of what a client sends. Prints `physics: spawncost` lines;
/// checks nothing.
///
/// ```text
/// SW_GAME_ROM=<rom> SW_SPAWN_COST="<client-*.jsonl>|4,8;<other.jsonl>|2" [SW_SPAWN_COST_TICKS=150]
///     [SW_SPAWN_PRINT=<file>] cargo test --release -p sw-server spawn_cost_end_to_end -- --nocapture
/// ```
///
/// `SW_SPAWN_PRINT`: a fingerprint of everything the spawn made - each
/// definition as built, then every tick's vehicles (transforms, poses,
/// state blocks) and what peer 2 was sent, encoded - written to that file
/// (one line each), for comparing two builds byte for byte.
/// `SW_SPAWN_PRINT_WITHOUT=<text>|<text>`: texts left out of the
/// definitions' first, such as fields that only one of the two has.
#[test]
fn spawn_cost_end_to_end() {
    use std::fmt::Write as _;
    use std::hash::{Hash, Hasher};
    use std::time::{Duration, Instant};
    // `SW_CAPTURE` alone: every spawn of that recording (what the remote test scripts pass).
    let list = std::env::var("SW_SPAWN_COST").or_else(|_| std::env::var("SW_CAPTURE").map(|c| format!("{c}|")));
    let (Ok(rom), Ok(list)) = (std::env::var("SW_GAME_ROM"), list) else {
        eprintln!("physics: spawncost: SW_GAME_ROM or SW_SPAWN_COST is not set: nothing measured");
        return;
    };
    let rom = std::path::PathBuf::from(rom);
    if !rom.join("data/tiles/island_43_multiplayer_base.xml").is_file() {
        eprintln!("physics: spawncost: no island 43 under SW_GAME_ROM: nothing measured");
        return;
    }
    let ticks: u32 = std::env::var("SW_SPAWN_COST_TICKS").ok().and_then(|v| v.parse().ok()).unwrap_or(150);
    let print = std::env::var("SW_SPAWN_PRINT").ok();
    let without = std::env::var("SW_SPAWN_PRINT_WITHOUT").unwrap_or_default();
    let mut fingerprint = String::new();
    let hash = |bytes: &[u8]| {
        let mut h = std::collections::hash_map::DefaultHasher::default();
        bytes.hash(&mut h);
        h.finish()
    };
    let ms = |d: Duration| d.as_secs_f64() * 1e3;
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    // `SW_BULLET_STOCK_MESH=1`: bodies against the ground's meshes by
    // Bullet's own algorithms, not sw-bullet's copies (the same results;
    // for timing the two). `SW_SPAWN_BULLET_PROFILE=0`: Bullet's own zones
    // left off (they cost the ticks they time).
    sw_core::prof::set_bullet_stock_mesh(std::env::var("SW_BULLET_STOCK_MESH").is_ok_and(|v| v == "1"));
    let bullet_profile = !std::env::var("SW_SPAWN_BULLET_PROFILE").is_ok_and(|v| v == "0");
    for entry in list.split(';').filter(|e| !e.trim().is_empty()) {
        let (path, picks) = entry.split_once('|').unwrap_or((entry, ""));
        let picks: Vec<usize> = picks.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        let spawns = recorded_spawns(path.trim());
        for (n, (_, spawn)) in spawns.iter().enumerate().filter(|(n, _)| picks.is_empty() || picks.contains(n)) {
            let name = String::from_utf8_lossy(&spawn.str_c0).into_owned();
            let label = format!("{n} {name:?}");
            // Reading it, as a thread does: cold, then warm (best of 3).
            let reading = sw_core::par::reading();
            let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
            let mut cold = crate::vehicle::Stages::default();
            let started = Instant::now();
            let ready = crate::prepare::prepare(&spawn.blob_90, Some(&mut catalog), &mut cold);
            let cold_wall = started.elapsed();
            let Ok(ready) = ready else {
                eprintln!("physics: spawncost {label}: not read: {:?}", ready.err());
                continue;
            };
            let mut warm: Option<(Duration, crate::vehicle::Stages)> = None;
            for _ in 0..3 {
                let mut stages = crate::vehicle::Stages::default();
                let started = Instant::now();
                let again = crate::prepare::prepare(&spawn.blob_90, Some(&mut catalog), &mut stages).expect("read again");
                let took = started.elapsed();
                // (Debug as well: a NaN in a definition is unequal to itself.)
                assert!(again.definitions == ready.definitions || format!("{:?}", again.definitions) == format!("{:?}", ready.definitions), "{label}: read twice, read alike");
                if warm.as_ref().map_or(true, |(w, _)| took < *w) {
                    warm = Some((took, stages));
                }
            }
            let (warm_wall, warm) = warm.unwrap();
            // Once more, with the zones inside the reading timed.
            sw_core::prof::take();
            sw_core::prof::set_on(true);
            let _ = crate::prepare::prepare(&spawn.blob_90, Some(&mut catalog), &mut crate::vehicle::Stages::default());
            sw_core::prof::set_on(false);
            let inside: Vec<String> = sw_core::prof::take().iter().filter(|(name, d, _)| name.starts_with("read:") && ms(*d) >= 0.5).map(|(name, d, n)| format!("{} {:.1} ({n})", &name[6..], ms(*d))).collect();
            // `SW_SPAWN_EACH=1`: each vehicle the document is cut into,
            // read by itself, its stages.
            if std::env::var("SW_SPAWN_EACH").is_ok_and(|v| v == "1") {
                let data = sw_proto::pack::unpack(&spawn.blob_90).unwrap();
                let xml = sw_core::binary::to_xml_as(&data, &mut |kind| catalog.get(kind).ok().map(|d| sw_core::classes::Sort::of(&d))).unwrap().xml;
                let plan = sw_core::blueprint::Blueprint::parse(&xml).unwrap();
                let cut = sw_core::cut::Cut::of(&plan, &mut catalog);
                let documents = if cut.count > 1 { cut.documents(&xml).unwrap() } else { vec![xml.clone()] };
                for (k, document) in documents.iter().enumerate() {
                    let mut stages = crate::vehicle::Stages::default();
                    let d = crate::vehicle::Definition::parse_timed(document, Some(&mut catalog), &mut stages).unwrap();
                    if stages.total() > Duration::from_millis(5) {
                        let cells = d.hull.as_ref().map_or(0, |h| h.cells.len());
                        eprintln!("physics: spawncost {label}: document {k}: {} body(ies), {} component(s), {} bytes, {cells} cell(s): {}", d.bodies.len(), d.components, document.len(), stages.all());
                    }
                }
            }
            let definitions = &ready.definitions;
            let bodies: usize = definitions.iter().map(|d| d.bodies.len()).sum();
            let components: usize = definitions.iter().map(|d| d.components).sum();
            let text: usize = definitions.iter().map(|d| d.text_len).sum();
            eprintln!(
                "physics: spawncost {label}: {} byte(s) packed, {} vehicle(s), {bodies} body(ies), {components} component(s), {text} bytes of text",
                spawn.blob_90.len(),
                definitions.len()
            );
            eprintln!("physics: spawncost {label}: read cold {:.1} ms: {}", ms(cold_wall), cold.all());
            eprintln!("physics: spawncost {label}: read warm {:.1} ms: {}", ms(warm_wall), warm.all());
            eprintln!("physics: spawncost {label}: read, inside: {}", inside.join("; "));
            if print.is_some() {
                for (k, d) in definitions.iter().enumerate() {
                    let text = without.split('|').filter(|w| !w.is_empty()).fold(format!("{d:?}"), |text, w| text.replace(w, ""));
                    let _ = writeln!(fingerprint, "{label} definition {k}: {} bytes, {:016x}", text.len(), hash(text.as_bytes()));
                }
            }
            drop(ready);
            drop(reading);
            // At the base, as a live server: the threads read it.
            let Some((mut s, cfg, base)) = at_the_base(&rom) else { continue };
            s.prepare_off_tick(2).expect("threads");
            let stand = || request(vec![Request::SetAuthoritativeTransform { position: base, vec_28: base, parent_ids: [0, 0] }]);
            let before: Vec<u32> = s.world().unwrap().records().map(|v| v.id).collect();
            // The tick as it is without the spawn.
            let mut idle = Vec::new();
            for _ in 0..30 {
                let started = Instant::now();
                tick(&mut s, &cfg, &[stand()]);
                idle.push(started.elapsed());
            }
            idle.sort();
            let idle = ms(idle[idle.len() / 2]);
            s.take_log();
            sw_core::prof::take();
            sw_core::prof::set_on(true);
            let asked = Instant::now();
            let (mut taken_at, mut loaded_at, mut answered_at) = (None, None, None);
            let mut rows: Vec<(u32, f64, Vec<(&'static str, Duration, u64)>, usize, f64)> = Vec::new();
            let mut ours: Vec<u32> = Vec::new();
            let mut t = 0u32;
            let mut read_in = Duration::ZERO;
            while t < loaded_at.map_or(ticks * 8, |l| l + ticks) {
                // The threads' reading waited for before the second tick, so
                // that what follows does not depend on how fast they were
                // (a live server takes it in on the first tick after).
                if t == 1 {
                    s.wait_for_prepared();
                    read_in = asked.elapsed();
                }
                let mut msgs = if t == 0 { vec![Message::RequestSpawnVehicle(spawn.clone()), stand()] } else { vec![stand()] };
                // The client asks for what each vehicle told of is made of
                // and for its state, the tick after it is told.
                let answering = loaded_at.is_some_and(|l| l + 1 == t);
                if answering {
                    let items: Vec<Request> = ours.iter().flat_map(|&id| [Request::GetVehicleData { vehicle_id: id }, Request::GetVehicleState { vehicle_id: id }]).collect();
                    msgs.push(request(items));
                }
                // Bullet's own zones over the ticks from 30 after the load on.
                if bullet_profile && loaded_at.is_some_and(|l| t == l + 31) {
                    sw_core::prof::set_bullet_on(true);
                    let _ = sw_core::prof::take_bullet();
                }
                let started = Instant::now();
                let out = tick(&mut s, &cfg, &msgs);
                let took = started.elapsed();
                let encoded = Instant::now();
                // The tick's packet, then each message of the second queue
                // as a packet of its own (channel 1).
                let bytes: Vec<Vec<u8>> = out
                    .iter()
                    .filter(|o| o.peer_id == 2)
                    .flat_map(|o| std::iter::once(sw_proto::encode(&o.messages).unwrap_or_default()).chain(o.bulk.iter().map(|m| sw_proto::encode(std::slice::from_ref(m)).unwrap_or_default())))
                    .collect();
                let encoded = encoded.elapsed();
                let sent: usize = bytes.iter().map(Vec::len).sum();
                rows.push((t, ms(took), sw_core::prof::take(), sent, ms(encoded)));
                if answering {
                    answered_at = Some(t);
                }
                for e in s.take_log() {
                    if taken_at.is_none() && e.text.contains(": read in ") {
                        taken_at = Some((t, read_in));
                        eprintln!("physics: spawncost {label}: log: {}", e.text);
                    }
                }
                let world = s.world().unwrap();
                let loaded: Vec<u32> = world.spawned().iter().filter(|v| !before.contains(&v.id)).map(|v| v.id).collect();
                if loaded_at.is_none() && !loaded.is_empty() {
                    loaded_at = Some(t);
                    ours = loaded;
                }
                if let (Some(_), Some(l)) = (&print, loaded_at) {
                    let t = t - l;
                    for v in world.spawned().iter().filter(|v| !before.contains(&v.id)) {
                        let state = v.state.as_ref().map_or(&[][..], |st| st.bytes());
                        let line = format!("{:?} {:?} {:?}", v.transform, v.poses, v.last_poses);
                        let _ = writeln!(fingerprint, "{label} tick {t} vehicle {} pose {:016x} state {} {:016x}", v.id, hash(line.as_bytes()), state.len(), hash(state));
                    }
                    for b in &bytes {
                        let _ = writeln!(fingerprint, "{label} tick {t} sent {} {:016x}", b.len(), hash(b));
                    }
                }
                t += 1;
            }
            sw_core::prof::set_on(false);
            let bullet = sw_core::prof::take_bullet();
            sw_core::prof::set_bullet_on(false);
            for line in bullet.lines().filter(|l| !l.trim().is_empty()) {
                eprintln!("physics: spawncost {label}: bullet {line}");
            }
            let Some(loaded) = loaded_at else {
                eprintln!("physics: spawncost {label}: never loaded in {t} ticks");
                continue;
            };
            let (taken, waited) = taken_at.unwrap_or((0, Duration::ZERO));
            eprintln!(
                "physics: spawncost {label}: idle tick {idle:.2} ms; read on the threads in {:.0} ms (taken in at tick {taken}); loaded at tick {loaded} ({} tick(s) of the streamer's wait), {} vehicle(s); data and state answered at tick {}",
                ms(waited),
                loaded.saturating_sub(taken),
                ours.len(),
                answered_at.map_or(-1, i64::from)
            );
            let steady: Vec<f64> = rows.iter().filter(|r| r.0 > loaded + 30).map(|r| r.1).collect();
            let steady = if steady.is_empty() { 0.0 } else { steady.iter().sum::<f64>() / steady.len() as f64 };
            let worst = rows.iter().map(|r| r.1).fold(0.0, f64::max);
            eprintln!("physics: spawncost {label}: with it, a tick {steady:.2} ms from 30 ticks after the load on; the worst tick {worst:.1} ms");
            // Where those ticks' time goes, zone by zone (ms a tick).
            let steady_rows: Vec<_> = rows.iter().filter(|r| r.0 > loaded + 30).collect();
            if !steady_rows.is_empty() {
                let mut sums: Vec<(&'static str, f64, u64)> = Vec::new();
                for (_, _, zones, _, _) in &steady_rows {
                    for (k, (name, d, n)) in zones.iter().enumerate() {
                        if sums.len() <= k {
                            sums.push((name, 0.0, 0));
                        }
                        sums[k].1 += ms(*d);
                        sums[k].2 += n;
                    }
                }
                let ticks = steady_rows.len() as f64;
                for (name, total, calls) in sums.iter().filter(|(_, t, _)| *t / ticks >= 0.02) {
                    eprintln!("physics: spawncost {label}: steady zone {name:<72} {:.3} ms/tick ({calls} calls)", total / ticks);
                }
            }
            for (t, took, zones, sent, enc) in &rows {
                let special = [Some(0), Some(taken), Some(loaded), answered_at, Some(loaded + 2), Some(loaded + 3)].contains(&Some(*t));
                if !special && *took < 2.0 * idle.max(1.0) && *took < steady * 1.5 + 1.0 {
                    continue;
                }
                let z: Vec<String> = zones.iter().filter(|(_, d, _)| ms(*d) >= 0.3).take(16).map(|(name, d, _)| format!("{} {:.1}", name.trim(), ms(*d))).collect();
                eprintln!("physics: spawncost {label}: tick {t}: {took:.1} ms, sent {sent} bytes (encoded in {enc:.1} ms): {}", z.join("; "));
            }
            // Again in the same world, the first taken out: the ground is
            // there now, as at a base where vehicles were spawned before.
            if let Some(first) = ours.first() {
                s.despawn_group(*first);
                let gone: Vec<u32> = s.world().unwrap().records().map(|v| v.id).collect();
                sw_core::prof::set_on(true);
                sw_core::prof::take();
                let mut worst: (f64, u32, Vec<(&'static str, Duration, u64)>) = (0.0, 0, Vec::new());
                let mut loaded = None;
                for t in 0..ticks * 8 {
                    if t == 1 {
                        s.wait_for_prepared();
                    }
                    let msgs = if t == 0 { vec![Message::RequestSpawnVehicle(spawn.clone()), stand()] } else { vec![stand()] };
                    let started = Instant::now();
                    tick(&mut s, &cfg, &msgs);
                    let took = ms(started.elapsed());
                    let zones = sw_core::prof::take();
                    if took > worst.0 {
                        worst = (took, t, zones);
                    }
                    if loaded.is_none() && s.world().unwrap().spawned().iter().any(|v| !gone.contains(&v.id)) {
                        loaded = Some(t);
                    }
                    if loaded.is_some_and(|l| t > l + 5) {
                        break;
                    }
                }
                sw_core::prof::set_on(false);
                let z: Vec<String> = worst.2.iter().filter(|(_, d, _)| ms(*d) >= 0.3).take(16).map(|(name, d, _)| format!("{} {:.1}", name.trim(), ms(*d))).collect();
                eprintln!("physics: spawncost {label}: spawned again: loaded at tick {loaded:?}; the worst tick {} at {:.1} ms: {}", worst.1, worst.0, z.join("; "));
            }
        }
    }
    if let Some(path) = print {
        std::fs::write(&path, fingerprint).expect("fingerprint written");
        eprintln!("physics: spawncost: fingerprint written to {path}");
    }
}
