//! A scene played on the original server - an addon whose script says in
//! the chat what it measures - played by this one, to lay the two beside
//! each other. Without `SW_GAME_ROM` and `SW_LAB_SCENE` nothing is tried.
//!
//! ```text
//! SW_GAME_ROM=<rom> SW_LAB_SCENE=<folder of the addon> [SW_LAB_TICKS=2400]
//!     [SW_LAB_EVENTS=113,114] [SW_LAB_OUT=<file>] cargo test -p sw-server a_lab_scene -- --nocapture
//! ```
//!
//! `SW_LAB_EVENTS`: the events of these types as the player gets them, by
//! their bytes. `SW_LAB_OIL=x,y,z,radius,oil`: a deposit there, the small
//! world this runs in having none. The player stands where the original's
//! scripted client did and stays there, whatever the script does to it.

use sw_proto::{Message, Pool, Request};

use crate::config::ServerConfig;
use crate::handshake::tests::{good_handshake, AnyTicket};
use crate::session::{Outgoing, Sessions};

/// Where the original's client spawns, on island12.
const PLACE: [f64; 3] = [-56.57, 24.95, -0.52];

fn tick(s: &mut Sessions, cfg: &ServerConfig, msgs: &[Message]) -> Vec<Outgoing> {
    let now = (u64::from(s.network_tick()) + 1) * 16;
    s.begin_tick(now, 16);
    let mut out = if msgs.is_empty() { Vec::new() } else { s.handle_packet(cfg, &AnyTicket, 1, 42, &sw_proto::encode(msgs).unwrap()) };
    out.extend(s.end_tick());
    out
}

#[test]
fn a_lab_scene_says_what_it_measures() {
    let (Some(rom), Some(folder)) = (std::env::var_os("SW_GAME_ROM").map(std::path::PathBuf::from), std::env::var("SW_LAB_SCENE").ok()) else {
        println!("lab: SW_GAME_ROM or SW_LAB_SCENE not set, nothing tried");
        return;
    };
    sw_core::space::set_backend(sw_core::space::Backend::Bullet);
    let number = |name: &str| std::env::var(name).ok().and_then(|v| v.parse::<u32>().ok());
    let wanted: Vec<u32> = std::env::var("SW_LAB_EVENTS").unwrap_or_default().split(',').filter_map(|v| v.trim().parse().ok()).collect();
    let cfg = ServerConfig {
        infinite_batteries: true,
        dlc_weapons: true,
        dlc_arid: true,
        dlc_space: true,
        playlists: vec![folder],
        ..ServerConfig::default()
    };
    let mut s = Sessions::new();
    s.weapon_dlc_enabled = true;
    let mut world = crate::world::tests::sample();
    world.set_settings(&cfg.game_settings(crate::config::event_flags(std::time::SystemTime::now()))).unwrap();
    s.set_world(world);
    let oil: Vec<f64> = std::env::var("SW_LAB_OIL").unwrap_or_default().split(',').filter_map(|v| v.trim().parse().ok()).collect();
    if let [x, y, z, radius, amount] = oil[..] {
        s.oil.add([x, y, z], amount as f32, radius as f32);
    }
    s.set_definitions(sw_core::definition::Catalog::new(rom.join("data/definitions")));
    s.set_game(Some(&rom), false, 30);
    s.set_physics(Some(rom.clone()));
    let mut hs = good_handshake();
    hs.dlc_flags = 0x7;
    tick(&mut s, &cfg, &[Message::Handshake(hs)]);
    tick(&mut s, &cfg, &[Message::SetLoaded]);
    s.load_playlists(&cfg, std::path::Path::new("/"));
    let mut said = String::new();
    for t in 0..number("SW_LAB_TICKS").unwrap_or(2400) {
        let items = vec![Request::SetAuthoritativeTransform { position: PLACE, vec_28: PLACE, parent_ids: [0, 0] }];
        let stand = Message::Request(sw_proto::ClientRequest { peer_id: 1, requests: sw_proto::Requests { items, rest: None } });
        for m in tick(&mut s, &cfg, &[stand]).iter().filter(|o| o.peer_id == 1).flat_map(|o| &o.messages) {
            let Message::Update(sw_proto::Update { events: Pool::Items(items), .. }) = m else { continue };
            for item in items {
                if wanted.contains(&item.type_id) {
                    let bytes: String = item.body.iter().map(|b| format!("{b:02x}")).collect();
                    said += &format!("{t} event {} {bytes}\n", item.type_id);
                }
                for event in Pool::Items(vec![item.clone()]).events().unwrap_or_default() {
                    if let sw_proto::Event::ChatMessage { text, .. } = event {
                        said += &format!("{t} {}\n", String::from_utf8_lossy(&text));
                    }
                }
            }
        }
    }
    for addon in s.addons().unwrap().list() {
        said += &format!("errors {:?}\n", addon.first_errors());
    }
    match std::env::var_os("SW_LAB_OUT") {
        Some(file) => std::fs::write(file, said).unwrap(),
        None => print!("{said}"),
    }
}
