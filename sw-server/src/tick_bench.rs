//! What a whole tick of the server costs ([`Sessions::begin_tick`] to
//! [`Sessions::end_tick`], and the packets encoded), scene by scene, and a
//! fingerprint of all it made, for comparing two builds: vehicles standing
//! at the base or under way at sea, one very large vehicle, many players,
//! nothing at all. Prints `tick bench` lines; checks nothing.
//!
//! ```text
//! SW_GAME_ROM=<rom> SW_TICK_BENCH=standing,driving,... [SW_TICK_FILES=<folder of the large vehicles>]
//!     [SW_TICK_REPEAT=3] [SW_TICK_TICKS=900] [SW_LOGIC_THREADS=4] [SW_TICK_PRINT=<file>]
//!     cargo test --release -p sw-server what_a_tick_costs -- --nocapture
//! ```
//!
//! Scenes: `empty`; `made`, empty too, a world made from the seed; `standing` and `driving`, 60 of the game's vehicles;
//! `players`, the standing ones with 32 players; `file:<name>`, that file
//! of the folder at sea (`file@<name>`: at the base; `files:` before a list
//! joined by `+`: all of them). `SW_TICK_PRINT`: every vehicle's place,
//! poses, state and logic values and every packet, tick by tick, as hashes,
//! is written there. `SW_TICK_GUARD=1`: as with `--lua-guard`.
//! `SW_TICK_BULLET=1`: one run more with Bullet's own zones (its pairs then
//! on one thread).

use std::fmt::Write as _;
use std::hash::{Hash, Hasher};
use std::time::{Duration, Instant};

use sw_core::prof;
use sw_proto::{Message, Request, Transform};

use crate::config::ServerConfig;
use crate::handshake::tests::{good_handshake, AnyTicket};
use crate::session::{Outgoing, Sessions};
use crate::spawn_tests::at_the_base_with;
use crate::vehicle::Definition;

/// The base's workbenches, and a place on the open sea.
const BASE: [f64; 3] = [-8050.0, 15.0, 11110.0];
const SEA: [f64; 3] = [-5600.0, 2.0, 11110.0];
/// The tick from which on is measured: the vehicles are loaded and settled.
const SETTLED: u32 = 360;

struct Scene {
    at: [f64; 3],
    players: u16,
    /// Every seat held forward, every button on.
    driven: bool,
    /// In a world made from the seed, not a recorded one's.
    made: bool,
    vehicles: Vec<(String, Vec<Definition>, [f64; 3])>,
}

fn request(items: Vec<Request>) -> Message {
    Message::Request(sw_proto::ClientRequest { peer_id: 2, requests: sw_proto::Requests { items, rest: None } })
}

fn definitions(path: &std::path::Path, catalog: &mut sw_core::definition::Catalog) -> Vec<Definition> {
    let text = std::fs::read(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    Definition::cut(&String::from_utf8_lossy(&text), Some(catalog)).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

fn scene(name: &str, rom: &std::path::Path) -> Scene {
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let mut scene = Scene { at: BASE, players: 1, driven: false, made: name == "made", vehicles: Vec::new() };
    let grid = |i: usize, wide: usize, apart: f64| [((i % wide) as f64 - (wide - 1) as f64 / 2.0) * apart, (i / wide) as f64 * apart];
    let ordinary = |scene: &mut Scene, names: &[&str], catalog: &mut sw_core::definition::Catalog, up: f64, apart: f64| {
        let read: Vec<Vec<Definition>> = names.iter().map(|n| definitions(&rom.join(format!("data/preset_vehicles_advanced/{n}.xml")), catalog)).collect();
        for i in 0..60 {
            let [x, z] = grid(i, 8, apart);
            scene.vehicles.push((names[i % names.len()].to_owned(), read[i % names.len()].clone(), [x, up, z]));
        }
    };
    match name {
        "empty" | "made" => {}
        "standing" => ordinary(&mut scene, &["preset_tractor", "preset_helicopter", "preset_semi_trailer", "starter_boat", "preset_engines", "container"], &mut catalog, 8.0, 18.0),
        "players" => {
            scene.players = 32;
            ordinary(&mut scene, &["preset_tractor", "preset_helicopter", "preset_semi_trailer", "starter_boat", "preset_engines", "container"], &mut catalog, 8.0, 18.0);
        }
        "driving" => {
            (scene.at, scene.driven) = (SEA, true);
            ordinary(&mut scene, &["starter_boat", "preset_sailboat", "preset_helicopter", "starter_boat", "preset_tractor", "torpedo_example"], &mut catalog, 0.0, 30.0);
        }
        _ => {
            let folder = std::env::var("SW_TICK_FILES").expect("SW_TICK_FILES");
            let (ashore, list) = match (name.strip_prefix("file@"), name.strip_prefix("file:"), name.strip_prefix("files:")) {
                (Some(n), _, _) => (true, n),
                (_, Some(n), _) | (_, _, Some(n)) => (false, n),
                _ => panic!("no scene {name:?}"),
            };
            if !ashore {
                scene.at = SEA;
            }
            for (i, n) in list.split('+').enumerate() {
                let [x, z] = grid(i, 3, 90.0);
                scene.vehicles.push((n.to_owned(), definitions(&std::path::Path::new(&folder).join(n), &mut catalog), [x, 4.0, z + 40.0]));
            }
        }
    }
    scene
}

fn hash(bytes: &[u8]) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::default();
    bytes.hash(&mut h);
    h.finish()
}

/// As `main` starts without a recorded world: one player in it.
fn in_a_made_world(rom: &std::path::Path) -> (Sessions, ServerConfig) {
    let cfg = ServerConfig { infinite_money: true, ..ServerConfig::default() };
    let world = crate::generate::generate(rom, &crate::generate::Plan::of(&cfg, 0)).expect("a world");
    let mut s = Sessions::new();
    s.set_world(world);
    s.set_definitions(sw_core::definition::Catalog::new(rom.join("data/definitions")));
    s.set_game(Some(rom), false, 30);
    s.set_physics(Some(rom.to_path_buf()));
    let mut hs = good_handshake();
    hs.dlc_flags = 0x7;
    s.begin_tick(16, 16);
    s.handle_packet(&cfg, &AnyTicket, 2, 43, &sw_proto::encode(&[Message::Handshake(hs)]).unwrap());
    s.end_tick();
    s.begin_tick(32, 16);
    s.handle_packet(&cfg, &AnyTicket, 2, 43, &sw_proto::encode(&[Message::SetLoaded]).unwrap());
    s.end_tick();
    (s, cfg)
}

struct Run {
    /// From [`SETTLED`] on: the tick's halves and the encoding.
    ticks: Vec<[Duration; 3]>,
    zones: Vec<(&'static str, Duration, u64)>,
    vehicles: usize,
    bodies: usize,
    components: usize,
    sent: usize,
}

fn run(scene: &Scene, rom: &std::path::Path, ticks: u32, timed: bool, mut print: Option<&mut String>) -> Run {
    let (mut s, cfg) = match scene.made {
        true => in_a_made_world(rom),
        false => at_the_base_with(rom, false).map(|(s, cfg, _)| (s, cfg)).expect("the base"),
    };
    let stand = |k: u16| {
        let a = f64::from(k) * 0.7;
        let position = [scene.at[0] + 3.0 * a.sin(), scene.at[1], scene.at[2] + 3.0 * a.cos()];
        request(vec![Request::SetAuthoritativeTransform { position, vec_28: position, parent_ids: [0, 0] }])
    };
    let mut now = u64::from(s.network_tick()) * 16;
    let mut one = |s: &mut Sessions, cfg: &ServerConfig, msgs: &[(u16, Vec<Message>)]| -> (Vec<Outgoing>, [Duration; 2]) {
        now += 16;
        let bytes: Vec<(u16, Vec<u8>)> = msgs.iter().map(|(p, m)| (*p, sw_proto::encode(m).unwrap())).collect();
        let started = Instant::now();
        s.begin_tick(now, 16);
        let began = started.elapsed();
        let mut out = Vec::new();
        for (peer, bytes) in &bytes {
            out.extend(s.handle_packet(cfg, &AnyTicket, *peer, 41 + u64::from(*peer), bytes));
        }
        out.extend(s.end_tick());
        (out, [began, started.elapsed() - began])
    };
    for peer in 3..scene.players + 2 {
        let mut hs = good_handshake();
        hs.name = format!("tester {peer}").into_bytes();
        hs.dlc_flags = 0x7;
        one(&mut s, &cfg, &[(peer, vec![Message::Handshake(hs)])]);
        one(&mut s, &cfg, &[(peer, vec![Message::SetLoaded])]);
    }
    let travel: Vec<u8> = scene.at.iter().flat_map(|v| v.to_le_bytes()).chain([0]).collect();
    let everybody = |first: Option<Request>| -> Vec<(u16, Vec<Message>)> {
        (2..scene.players + 2)
            .map(|peer| (peer, first.iter().map(|r| request(vec![r.clone()])).chain([stand(peer)]).collect()))
            .collect()
    };
    one(&mut s, &cfg, &everybody(Some(Request::Other { type_id: 34, body: travel })));
    for _ in 0..70 {
        one(&mut s, &cfg, &everybody(None));
    }
    for (name, definitions, off) in &scene.vehicles {
        let pos = [0, 1, 2].map(|k| scene.at[k] + off[k]);
        s.spawn_vehicles(name, definitions.clone(), Transform { pos, ..Transform::default() });
    }
    s.take_log();
    let mut done = Run { ticks: Vec::new(), zones: Vec::new(), vehicles: 0, bodies: 0, components: 0, sent: 0 };
    let held = sw_core::drive::seat::InputBlock { buttons: [sw_core::drive::seat::button::UP | sw_core::drive::seat::button::THROTTLE_UP, 0], ..Default::default() };
    for t in 0..SETTLED + ticks {
        if t == SETTLED {
            prof::take();
            prof::set_on(timed);
        }
        if scene.driven {
            for logic in s.world_mut().unwrap().spawned_mut().iter_mut().filter_map(|v| v.logic.as_mut()) {
                if t == 90 {
                    for mut state in logic.button_states() {
                        state.on = true;
                        logic.set_button_state(&state);
                    }
                }
                for seat in 0..logic.drive().seats.len() as u32 {
                    if let Some(input) = logic.seat_input(seat) {
                        sw_core::drive::seat::feed(&held, false, input);
                    }
                }
            }
        }
        let (out, [began, ended]) = one(&mut s, &cfg, &everybody(None));
        let started = Instant::now();
        let bytes: Vec<Vec<u8>> = out
            .iter()
            .flat_map(|o| std::iter::once(sw_proto::encode(&o.messages).unwrap_or_default()).chain(o.bulk.iter().map(|m| sw_proto::encode(std::slice::from_ref(m)).unwrap_or_default())))
            .collect();
        let encoded = started.elapsed();
        if t >= SETTLED {
            done.ticks.push([began, ended, encoded]);
            done.sent += bytes.iter().map(Vec::len).sum::<usize>();
        }
        if let Some(print) = print.as_deref_mut() {
            for v in s.world().unwrap().spawned() {
                let state = v.state.as_ref().map_or(&[][..], |st| st.bytes());
                let place = format!("{:?} {:?} {:?}", v.transform, v.poses, v.last_poses);
                let values = v.logic.as_ref().map_or(0, |l| {
                    let (bools, numbers, composites) = l.values();
                    let numbers: Vec<u32> = numbers.iter().map(|n| n.to_bits()).collect();
                    hash(format!("{bools:?} {numbers:?} {composites:?}").as_bytes())
                });
                let _ = writeln!(print, "tick {t} vehicle {} pose {:016x} state {:016x} values {values:016x}", v.id, hash(place.as_bytes()), hash(state));
            }
            for b in &bytes {
                let _ = writeln!(print, "tick {t} sent {} {:016x}", b.len(), hash(b));
            }
        }
        s.take_log();
    }
    prof::set_on(false);
    done.zones = prof::take();
    let world = s.world().unwrap();
    done.vehicles = world.spawned().len();
    done.bodies = world.spawned().iter().map(|v| v.definition.bodies.len()).sum();
    done.components = world.spawned().iter().map(|v| v.definition.components).sum();
    done
}

#[test]
fn what_a_tick_costs() {
    let (Ok(rom), Ok(list)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_TICK_BENCH")) else {
        eprintln!("tick bench: SW_GAME_ROM or SW_TICK_BENCH is not set: nothing measured");
        return;
    };
    let rom = std::path::PathBuf::from(rom);
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    let number = |name: &str, default: u32| std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(default);
    let (ticks, repeat) = (number("SW_TICK_TICKS", 900), number("SW_TICK_REPEAT", 3));
    if number("SW_TICK_GUARD", 0) == 1 {
        sw_script::TIME_LIMIT_MS.store(50, std::sync::atomic::Ordering::Relaxed);
        sw_core::chip::LUA_GUARD.store(true, std::sync::atomic::Ordering::Relaxed);
    }
    let ms = |d: Duration| d.as_secs_f64() * 1e3;
    let mut text = String::new();
    let print = std::env::var("SW_TICK_PRINT").ok();
    for name in list.split(',') {
        let scene = scene(name, &rom);
        if print.is_some() {
            let _ = writeln!(text, "scene {name}");
            run(&scene, &rom, ticks, false, Some(&mut text));
            continue;
        }
        // Each run as a live server runs, its zones timed.
        let mut means = Vec::new();
        let mut zones: Vec<(&'static str, f64, u64)> = Vec::new();
        for k in 0..repeat {
            let r = run(&scene, &rom, ticks, true, None);
            let n = r.ticks.len() as f64;
            let sum = |i: usize| ms(r.ticks.iter().map(|t| t[i]).sum::<Duration>()) / n;
            let mut whole: Vec<f64> = r.ticks.iter().map(|t| ms(t.iter().sum())).collect();
            whole.sort_by(f64::total_cmp);
            let mean = whole.iter().sum::<f64>() / n;
            means.push(mean);
            println!(
                "tick bench: {name} run {k}: {} vehicle(s), {} body(ies), {} component(s): mean {mean:.3} ms (begin {:.3}, end {:.3}, encode {:.3}), median {:.3}, p99 {:.3}, most {:.3}; {} bytes a tick",
                r.vehicles,
                r.bodies,
                r.components,
                sum(0),
                sum(1),
                sum(2),
                whole[whole.len() / 2],
                whole[whole.len() * 99 / 100],
                whole[whole.len() - 1],
                r.sent / r.ticks.len()
            );
            for (i, (name, d, calls)) in r.zones.iter().enumerate() {
                let each = ms(*d) / n;
                match zones.get_mut(i) {
                    Some(z) => z.1 = z.1.min(each),
                    None => zones.push((name, each, *calls)),
                }
            }
        }
        means.sort_by(f64::total_cmp);
        println!("tick bench: {name}: best {:.3} ms a tick, middle {:.3}, worst {:.3}", means[0], means[means.len() / 2], means[means.len() - 1]);
        if std::env::var("SW_TICK_BULLET").is_ok_and(|v| v == "1") {
            prof::set_bullet_on(true);
            let _ = prof::take_bullet();
            run(&scene, &rom, ticks, false, None);
            let bullet = prof::take_bullet();
            prof::set_bullet_on(false);
            for line in bullet.lines().filter(|l| !l.trim().is_empty()) {
                println!("tick bench: {name}: bullet {line}");
            }
        }
        for (zone, each, calls) in zones.iter().filter(|z| z.1 >= 0.002) {
            println!("tick bench: {name}:   {zone:<72} {each:8.3} ms/tick ({calls} calls)");
        }
    }
    if let Some(path) = print {
        std::fs::write(&path, text).expect("the fingerprint is written");
    }
}
