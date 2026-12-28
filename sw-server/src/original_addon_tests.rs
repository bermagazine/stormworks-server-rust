//! The same addon on the original server and on this one: what it said
//! there and says here, to be compared line by line.
//!
//! ```text
//! SW_GAME_ROM=<rom> SW_SAID_WORLD=<client-*.jsonl of the original's run>
//!     SW_SAID_ADDONS=<playlist folder>,.. SW_SAID_OUT=<file> [SW_SAID_TICKS=2500]
//!     [SW_SAID_CHAT="1800:?save x;1900:?foo a"] [SW_SAID_EVERY="300-1700:?go"]
//!     [SW_SAID_DLC=weapons,arid,space]
//!     cargo test -p sw-server said_as_the_original
//! ```
//!
//! `SW_SAID_DIR` is the folder the addons' paths are taken from. The world is
//! the one the original's run was recorded in. Every chat line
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
    let cfg = ServerConfig {
        admins: vec![42],
        dlc_weapons: weapons,
        dlc_arid: arid,
        dlc_space: space,
        playlists: addons.split(',').map(str::to_owned).collect(),
        ..ServerConfig::default()
    };
    let replay = crate::replay::Replay::load(std::path::Path::new(&world)).expect("the recording");
    let mut world = crate::world::World::from_replay(&replay).expect("a world");
    world.set_settings(&cfg.game_settings(0)).expect("settings");
    let spawn = world.spawn_position();
    let mut s = Sessions::new();
    (s.weapon_dlc_enabled, s.arid_dlc, s.space_dlc) = (weapons, arid, space);
    s.set_world(world);
    s.set_definitions(sw_core::definition::Catalog::new(rom.join("data/definitions")));
    s.set_game(Some(&rom), false, 30);
    s.set_physics(Some(rom.clone()));
    // As the original has them on the day of the run.
    s.event_flags = crate::config::event_flags(std::time::SystemTime::now());
    let dir = std::path::PathBuf::from(var("SW_SAID_DIR").unwrap_or_else(|| "/".to_owned()));
    s.load_playlists(&cfg, &dir);
    let mut said = String::new();
    let mut tick = |s: &mut Sessions, messages: &[Message]| {
        s.begin_tick((s.network_tick() as u64 + 1) * 16, 16);
        if !messages.is_empty() {
            let _ = s.handle_packet(&cfg, &AnyTicket, 1, 42, &sw_proto::encode(messages).unwrap());
        }
        if s.take_reload_request() {
            s.reload_playlists(&cfg, &dir);
        }
        for (sender, text) in chat(&s.end_tick()) {
            said.push_str(&format!("{sender}: {text}\n"));
        }
        for note in s.take_log() {
            said.push_str(&format!("log: {}\n", note.text));
        }
    };
    for _ in 0..30 {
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
        let mut items = vec![Request::SetAuthoritativeTransform { position: spawn, vec_28: spawn, parent_ids: [0, 0] }];
        while lines.first().is_some_and(|l| l.0 <= n) {
            items.push(Request::SendChatMessage { text: lines.remove(0).1.into_bytes() });
        }
        if let Some((_, text)) = every.as_ref().filter(|(when, _)| when.contains(&n)) {
            items.push(Request::SendChatMessage { text: text.clone().into_bytes() });
        }
        tick(&mut s, &[request(items)]);
    }
    std::fs::write(&out, said).expect("written");
    println!("said: written to {out}");
}
