//! Checks the world the server builds against a recording of the original.
//!
//! A recording names the player it was made with, so none is kept in the
//! repository. To run this, point `SW_CAPTURE` at a file written by
//! `tools/capture_original.py`:
//!
//! ```text
//! SW_CAPTURE=/path/to/client-....jsonl cargo test -p sw-server --test capture -- --nocapture
//! ```
//!
//! Without the variable the test passes without checking anything.

use std::path::Path;

use sw_proto::object::Body;
use sw_proto::{Event, Message, Object, Pool, Update};
use sw_server::replay::Replay;
use sw_server::world::{PlayerCharacter, World};

#[test]
fn the_recorded_world_is_rebuilt_byte_for_byte_for_the_recorded_player() {
    let Ok(path) = std::env::var("SW_CAPTURE") else {
        eprintln!("SW_CAPTURE is not set: nothing checked");
        return;
    };
    let replay = Replay::load(Path::new(&path)).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut world = World::from_replay(&replay).unwrap_or_else(|e| panic!("{path}: {e}"));
    eprintln!("world: {}", world.summary());

    // What the original sent to the player who had loaded, taken apart.
    let decoded = sw_proto::decode(&replay.world);
    let [Message::SetNetworkTick { tick, dword_14 }, Message::Update(update), Message::ConnectedPlayers(players)] =
        &decoded.messages[..]
    else {
        panic!("the recorded world is not {{tick, update, players}}");
    };
    let (peer_id, recorded) = update
        .events
        .events()
        .expect("ported event types only")
        .into_iter()
        .find_map(|e| match e {
            Event::SpawnPlayer { peer_id, data, .. } => Some((peer_id, Object::decode(&data).expect("character"))),
            _ => None,
        })
        .expect("a spawn_player");

    // The same world for the same player, put together by the server.
    let in_game = [PlayerCharacter { peer_id, character: &recorded }];
    let items = world.joining_events(&in_game, players.len()).unwrap();
    let rebuilt = sw_proto::encode(&[
        Message::SetNetworkTick { tick: *tick, dword_14: *dword_14 },
        Message::Update(Update { tick: update.tick, delta_ms: update.delta_ms, events: Pool::Items(items) }),
        Message::ConnectedPlayers(players.clone()),
    ])
    .unwrap();
    assert!(
        rebuilt == replay.world,
        "the rebuilt world differs from the recorded one ({} against {} bytes)",
        rebuilt.len(),
        replay.world.len()
    );
    eprintln!("rebuilt for the recorded player: {} bytes, identical to the recording", rebuilt.len());
    // The second value of set_network_tick, as the server fills it in.
    assert_eq!(*dword_14, update.tick.wrapping_sub(2));

    // The recordings were made on an original server with the configuration
    // it writes by default, outside the seasons its date flags mark. The
    // settings this server makes of the same configuration are then the
    // recorded ones, in the handshake reply and among the world's events.
    let recorded_reply = sw_proto::decode(&replay.handshake_reply);
    let [Message::ServerHandshake(recorded_reply)] = &recorded_reply.messages[..] else { panic!("no handshake reply") };
    // The season of the day it was made on is the recording's own.
    let at = recorded_reply.settings.len() - 5;
    let season = u32::from_le_bytes(recorded_reply.settings[at..at + 4].try_into().unwrap());
    let settings = sw_server::config::ServerConfig::default().game_settings(season);
    assert_eq!(settings.encode().unwrap(), recorded_reply.settings, "the settings block of the handshake reply");
    world.set_settings(&settings).unwrap();
    assert_eq!(world.handshake_reply(peer_id, recorded_reply.max_players, recorded_reply.dlc_flags), *recorded_reply);
    let again = world.joining_events(&in_game, players.len()).unwrap();
    let Pool::Items(first) = &update.events else { panic!() };
    assert!(again == *first, "with the default configuration's settings the world differs from the recorded one");
    eprintln!("settings made from the default configuration: identical to the recorded ones");

    // The character the server would create for that player is the recorded
    // one, but for its id and for what the original picks at random.
    let Body::Character { character: theirs, .. } = &recorded.body else { panic!("not a character") };
    let mut ours = world.new_character(peer_id, recorded.char_steam_id, &theirs.network_name);
    assert_eq!(ours.id, recorded.id + 1, "ids go on from the recorded one");
    ours.id = recorded.id;
    if let Body::Character { character, .. } = &mut ours.body {
        character.visual.is_male = theirs.visual.is_male;
    }
    assert!(ours == recorded, "a new character differs from the one the original created");
}
