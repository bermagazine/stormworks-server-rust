//! The same addon on the original server and on this one: what it said
//! there and says here, to be compared line by line.
//!
//! ```text
//! SW_GAME_ROM=<rom> SW_SAID_WORLD=<client-*.jsonl of the original's run>
//!     SW_SAID_ADDONS=<playlist folder>,.. SW_SAID_OUT=<file> [SW_SAID_TICKS=2500]
//!     [SW_SAID_CHAT="1800:?save x;1900:?foo a"] [SW_SAID_EVERY="300-1700:?go"]
//!     [SW_SAID_DLC=weapons,arid,space] [SW_SAID_SET="settings_menu"] [SW_SAID_TOLD=1]
//!     cargo test -p sw-server said_as_the_original
//! ```
//!
//! `SW_SAID_TOLD` also writes what the player's client is told by addons -
//! labels, popups, notifications, money, vehicle setters ([`told`]) - here to
//! `<file>.told` and in the original's run to `<file>.original`.
//!
//! `SW_SAID_DIR` is the folder the addons' paths are taken from. The world is
//! the one the original's run was recorded in, or with `SW_SAID_SEED` one
//! made here of that seed. Every chat line
//! goes to the file; `SW_SAID_EVERY` is said every tick from the one to the
//! other. Nothing is tried without the variables; the recording is never in
//! git.

use sw_proto::{Event, Message, Pool, Request};

use crate::config::ServerConfig;
use crate::handshake::tests::{good_handshake, AnyTicket};
use crate::session::{Outgoing, Sessions};

fn request(items: Vec<Request>) -> Message {
    Message::Request(sw_proto::ClientRequest { peer_id: 1, requests: sw_proto::Requests { items, rest: None } })
}

/// The chat lines the player is told, `(sender, text)`.
fn chat(out: &[Outgoing]) -> Vec<(String, String)> {
    let mut lines = Vec::new();
    for message in out.iter().filter(|o| o.peer_id == 1).flat_map(|o| &o.messages) {
        let Message::Update(sw_proto::Update { events: Pool::Items(items), .. }) = message else { continue };
        for item in items {
            for event in Pool::Items(vec![item.clone()]).events().unwrap_or_default() {
                if let Event::ChatMessage { text, sender } = event {
                    lines.push((String::from_utf8_lossy(&sender).into_owned(), String::from_utf8_lossy(&text).into_owned()));
                }
            }
        }
    }
    lines
}

fn u32_at(b: &[u8], at: usize) -> u32 {
    b.get(at..at + 4).map_or(0, |b| u32::from_le_bytes(b.try_into().expect("4 bytes")))
}

fn f64_at(b: &[u8], at: usize) -> f64 {
    b.get(at..at + 8).map_or(0.0, |b| f64::from_le_bytes(b.try_into().expect("8 bytes")))
}

fn f32_at(b: &[u8], at: usize) -> f32 {
    f32::from_bits(u32_at(b, at))
}

/// The string at `at` and where it ends.
fn text_at(b: &[u8], at: usize) -> (String, usize) {
    let length = b.get(at..at + 2).map_or(0, |b| usize::from(u16::from_le_bytes([b[0], b[1]])));
    (String::from_utf8_lossy(b.get(at + 2..at + 2 + length).unwrap_or_default()).replace('\n', "\\n"), at + 2 + length)
}

/// The voxel of a vehicle setter's event.
fn voxel(b: &[u8]) -> [i32; 3] {
    [10, 14, 18].map(|k| u32_at(b, k) as i32)
}

/// The events by which addons tell a client something, each a line.
fn told(messages: &[Message]) -> Vec<String> {
    let mut lines = Vec::new();
    for message in messages {
        let Message::Update(sw_proto::Update { events, .. }) = message else { continue };
        let Pool::Items(items) = events else {
            lines.push(format!("unread: {} event(s), of types {:?}", events.len(), events.unread_types()));
            continue;
        };
        for item in items {
            let b = &item.body;
            lines.push(match item.type_id {
                26 => format!("press {} body {} at {:?} {}", u32_at(b, 2), u32_at(b, 6), voxel(b), b.get(22).copied().unwrap_or(0)),
                27 => format!("keypad {} body {} at {:?} {} which {}", u32_at(b, 2), u32_at(b, 6), voxel(b), f32_at(b, 22), u32_at(b, 26)),
                28 => format!("tank {} body {} at {:?} {} of {}", u32_at(b, 2), u32_at(b, 6), voxel(b), f32_at(b, 22), u32_at(b, 26)),
                29 => format!("hopper {b:02x?}"),
                30 | 31 => format!("set {} {b:02x?}", item.type_id),
                58 => {
                    let (label, next) = text_at(b, 64);
                    let (hover, next) = text_at(b, next);
                    let at = [0, 16, 24, 40].map(|k| f64_at(b, 8 + k));
                    format!("map object id {} type {} marker {} at {at:.1?} vehicle {} object {} {label:?} {hover:?} radius {} colour {:?}", u32_at(b, next + 4), u32_at(b, 0), u32_at(b, 4), u32_at(b, 56), u32_at(b, 60), f32_at(b, next), b.get(next + 8..next + 12))
                }
                59 | 61 | 76 | 143 => format!("remove {} id {}", ["map object", "map line", "map label", "popup"][match item.type_id { 59 => 0, 61 => 1, 76 => 2, _ => 3 }], u32_at(b, 0)),
                60 => format!("map line {:?} to {:?} width {} id {}", [f64_at(b, 0), f64_at(b, 16)], [f64_at(b, 24), f64_at(b, 40)], f32_at(b, 48), u32_at(b, 52)),
                75 => {
                    let (name, next) = text_at(b, 26);
                    format!("map label id {} type {} at {:.1?} {name:?} colour {:?}", u32_at(b, next + 4), u32_at(b, next), [f64_at(b, 2), f64_at(b, 18)], b.get(next + 8..next + 12))
                }
                85 => format!("player moved to {:.2?}", [2, 10, 18].map(|k| f64_at(b, k))),
                98 => format!("money {} research {}", u32_at(b, 0) as i32, u32_at(b, 4) as i32),
                140 => {
                    let (name, next) = text_at(b, 24);
                    let at = [0, 8, 16].map(|k| f64_at(b, k));
                    format!("map zone {} {name:?} kind {} at {at:.2?}", u32_at(b, next), u32_at(b, next + 4))
                }
                142 => {
                    let (name, next) = text_at(b, 0);
                    let shown = b.get(next).copied().unwrap_or(0) != 0;
                    let (text, k) = text_at(b, next + 2);
                    let at = [0, 4, 8, 12].map(|d| f32_at(b, k + d));
                    format!("popup id {} {name:?} shown {shown} world {} {text:?} at {at:.2?} vehicle {} object {}", u32_at(b, k + 16), b.get(next + 1).copied().unwrap_or(0), u32_at(b, k + 20), u32_at(b, k + 24))
                }
                _ => {
                    let events = Pool::Items(vec![item.clone()]).events().unwrap_or_default();
                    match events.first() {
                        Some(Event::AddHudNotification { title, text, kind }) => format!("notify {:?} {:?} type {kind}", String::from_utf8_lossy(title), String::from_utf8_lossy(text)),
                        Some(Event::SetVehicleTooltip { vehicle_id, text }) => format!("tooltip {vehicle_id} {:?}", String::from_utf8_lossy(text)),
                        Some(Event::RemoveVehicle { vehicle_id }) => format!("remove vehicle {vehicle_id}"),
                        Some(Event::AddVehicle(v)) => format!("add vehicle {v:?}"),
                        _ => continue,
                    }
                }
            });
        }
    }
    lines
}

/// Where a server puts the player in these messages (event 85).
fn moved_to(messages: &[Message]) -> Option<[f64; 3]> {
    let items = messages.iter().filter_map(|m| if let Message::Update(sw_proto::Update { events: Pool::Items(items), .. }) = m { Some(items) } else { None });
    items.flatten().filter(|i| i.type_id == 85 && i.body.starts_with(&1u16.to_le_bytes())).map(|i| [2, 10, 18].map(|k| f64_at(&i.body, k))).last()
}

#[test]
fn said_as_the_original() {
    let var = |name: &str| std::env::var(name).ok();
    let (Some(rom), Some(world), Some(addons), Some(out)) = (var("SW_GAME_ROM"), var("SW_SAID_WORLD"), var("SW_SAID_ADDONS"), var("SW_SAID_OUT")) else {
        println!("said: SW_GAME_ROM, SW_SAID_WORLD, SW_SAID_ADDONS or SW_SAID_OUT not set, nothing tried");
        return;
    };
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    let rom = std::path::PathBuf::from(rom);
    let dlc = var("SW_SAID_DLC").unwrap_or_default();
    let [weapons, arid, space] = ["weapons", "arid", "space"].map(|name| dlc.contains(name));
    let set = var("SW_SAID_SET").unwrap_or_default();
    let cfg = ServerConfig {
        admins: vec![42],
        settings_menu: set.contains("settings_menu"),
        dlc_weapons: weapons,
        dlc_arid: arid,
        dlc_space: space,
        playlists: addons.split(',').map(str::to_owned).collect(),
        ..ServerConfig::default()
    };
    let replay = crate::replay::Replay::load(std::path::Path::new(&world)).expect("the recording");
    let mut world = crate::world::World::from_replay(&replay).expect("a world");
    let mut place = world.spawn_position();
    // With a seed not the recorded world, but one this server makes itself.
    if let Some(seed) = var("SW_SAID_SEED") {
        let cfg = ServerConfig { seed: seed.parse().expect("a seed"), ..cfg.clone() };
        world = crate::generate::generate(&rom, &crate::generate::Plan::of(&cfg, 0)).expect("a world");
    }
    world.set_settings(&cfg.game_settings(0)).expect("settings");
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let (adopted, notes) = world.adopt_recorded(&mut catalog);
    println!("said: {adopted} recorded vehicle(s) taken over {notes:?}");
    let mut s = Sessions::new();
    (s.weapon_dlc_enabled, s.arid_dlc, s.space_dlc) = (weapons, arid, space);
    s.set_world(world);
    s.set_definitions(catalog);
    s.set_game(Some(&rom), false, 30);
    s.set_physics(Some(rom.clone()));
    // As the original has them on the day of the run.
    s.event_flags = crate::config::event_flags(std::time::SystemTime::now());
    let dir = std::path::PathBuf::from(var("SW_SAID_DIR").unwrap_or_else(|| "/".to_owned()));
    let started = std::time::Instant::now();
    s.load_playlists(&cfg, &dir);
    println!("said: the addons were loaded in {:.1?}", started.elapsed());
    let (mut said, mut told_here) = (String::new(), String::new());
    sw_core::prof::set_on(var("SW_SAID_PROF").is_some());
    let mut times: Vec<(std::time::Duration, u32)> = Vec::new();
    let mut tick = |s: &mut Sessions, messages: &[Message]| {
        let started = std::time::Instant::now();
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        if !messages.is_empty() {
            let _ = s.handle_packet(&cfg, &AnyTicket, 1, 42, &sw_proto::encode(messages).unwrap());
        }
        if s.take_reload_request() {
            s.reload_playlists(&cfg, &dir);
        }
        let out = s.end_tick();
        times.push((started.elapsed(), s.network_tick() as u32));
        if sw_core::prof::on() {
            let zones = sw_core::prof::take();
            if started.elapsed().as_millis() > 25 {
                println!("said: tick {} took {:.1?}", s.network_tick(), started.elapsed());
                zones.iter().filter(|(_, took, _)| took.as_millis() >= 3).for_each(|(name, took, times)| println!("said:   {name}: {took:.1?} in {times}"));
            }
        }
        for (sender, text) in chat(&out) {
            said.push_str(&format!("{sender}: {text}\n"));
        }
        let mut moved = None;
        for message in out.iter().filter(|o| o.peer_id == 1) {
            told(&message.messages).iter().for_each(|line| told_here.push_str(&format!("{} {line}\n", s.network_tick())));
            moved = moved_to(&message.messages).or(moved);
        }
        for note in s.take_log() {
            said.push_str(&format!("log: {}\n", note.text));
        }
        moved
    };
    // Until when the player comes: the addons count the ticks from the start.
    for _ in 0..var("SW_SAID_JOIN").and_then(|v| v.parse().ok()).unwrap_or(30) {
        tick(&mut s, &[]);
    }
    let handshake = sw_proto::ClientHandshake { dlc_flags: crate::handshake::server_dlc_flags(&cfg), ..good_handshake() };
    tick(&mut s, &[Message::Handshake(handshake)]);
    tick(&mut s, &[Message::SetLoaded]);
    let mut lines: Vec<(u32, String)> = var("SW_SAID_CHAT")
        .unwrap_or_default()
        .split(';')
        .filter_map(|l| l.split_once(':').map(|(at, text)| (at.parse().expect("a tick"), text.to_owned())))
        .collect();
    let every = var("SW_SAID_EVERY").and_then(|l| {
        let (when, text) = l.split_once(':')?;
        let (from, to) = when.split_once('-')?;
        Some((from.parse::<u32>().ok()?..to.parse().ok()?, text.to_owned()))
    });
    let ticks = var("SW_SAID_TICKS").and_then(|v| v.parse().ok()).unwrap_or(2500);
    for n in 0..ticks {
        let mut items = vec![Request::SetAuthoritativeTransform { position: place, vec_28: place, parent_ids: [0, 0] }];
        while lines.first().is_some_and(|l| l.0 <= n) {
            items.push(Request::SendChatMessage { text: lines.remove(0).1.into_bytes() });
        }
        if let Some((_, text)) = every.as_ref().filter(|(when, _)| when.contains(&n)) {
            items.push(Request::SendChatMessage { text: text.clone().into_bytes() });
        }
        place = tick(&mut s, &[request(items)]).unwrap_or(place);
    }
    std::fs::write(&out, said).expect("written");
    if var("SW_SAID_TOLD").is_some() {
        std::fs::write(format!("{out}.told"), told_here).expect("written");
        let original = replay.later.iter().map(|r| (r.tick, sw_proto::decode(&r.bytes).messages));
        let lines: String = original.flat_map(|(tick, messages)| told(&messages).into_iter().map(move |line| format!("{tick} {line}\n"))).collect();
        std::fs::write(format!("{out}.original"), lines).expect("written");
    }
    let all: std::time::Duration = times.iter().map(|(took, _)| *took).sum();
    println!("said: {} ticks, {:.2?} each", times.len(), all / times.len().max(1) as u32);
    times.sort_unstable_by(|a, b| b.cmp(a));
    println!("said: the slowest ticks took {:.1?}", &times[..times.len().min(6)]);
    println!("said: written to {out}");
}
