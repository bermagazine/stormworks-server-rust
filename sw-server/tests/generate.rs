//! Checks the worlds the server makes against the original's.
//!
//! The original's worlds and the game's files are not in the repository.
//! `SW_GAME_ROM` is the game's `rom` folder, and
//!
//! * `SW_CAPTURE` a recording by `tools/capture_original.py`: the world made
//!   for its seed and settings has to be the one it was told, event by
//!   event;
//! * `SW_WORLDS` a folder of runs of the original server, each with its
//!   recording (`client-*.jsonl`) or its save
//!   (`server/saves/autosave_server/scene.xml`, `tree_state.bin`) or both:
//!   every one of them is compared. A run whose addon changed the world
//!   before the client came (moved the players away, raised the sea) is no
//!   use here.
//!
//! ```text
//! SW_GAME_ROM=.../rom SW_WORLDS=... cargo test -p sw-server --test generate -- --nocapture
//! ```
//!
//! Without them the test passes without checking anything.

use std::path::{Path, PathBuf};

use sw_core::worldgen::Dlc;
use sw_proto::object::Body;
use sw_proto::world::GameSettings;
use sw_proto::{Event, Message, Object, Pool, PoolItem, Reader};
use sw_server::generate::{generate, Plan};
use sw_server::replay::Replay;
use sw_server::world::World;

/// How far an object may lie from where it was made once it has lived near
/// a player: some are put metres above the ground, or on a slope.
const SETTLES: f64 = 5.0;

fn rom() -> Option<PathBuf> {
    let rom = std::env::var_os("SW_GAME_ROM").map(PathBuf::from);
    if rom.is_none() {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
    }
    rom
}

/// What a joining client is told of a world without the players (6), the
/// notice of the join (123), the network's figures (5), what the tiles'
/// streamer tells (69, 73), the fish of the moment (104) and what comes of
/// addons: chat (1), vehicles (43), the stocks of tiles (169).
fn told(world: &World) -> Vec<PoolItem> {
    let items = world.joining_events(&[], 1).expect("the events encode");
    let mut items: Vec<_> = items.into_iter().filter(|i| ![1, 5, 6, 43, 69, 73, 104, 123, 169].contains(&i.type_id)).collect();
    // The weather is told again now and then, by chance in the tick of the
    // join.
    let mut weather = false;
    items.retain(|i| i.type_id != 90 || !std::mem::replace(&mut weather, true));
    items
}

fn event(item: &PoolItem) -> Event {
    Event::decode_body(item.type_id, &mut Reader::new(&item.body)).unwrap_or_else(|| panic!("event {} does not decode", item.type_id))
}

/// How two events of a type differ, for what may not.
fn difference(theirs: &PoolItem, ours: &PoolItem, stepping: bool) -> Option<String> {
    if theirs == ours {
        return None;
    }
    match (theirs.type_id, event(theirs), event(ours)) {
        // The clock had gone on for some seconds.
        (87, Event::SetTimeOfDay { value: a }, Event::SetTimeOfDay { value: b }) if stepping && (b..b + 3600).contains(&a) => None,
        // The waves of the weather of that moment.
        (138, ..) => None,
        (65, Event::LoadEnvState { blobs: a }, Event::LoadEnvState { blobs: b }) => {
            for (k, (a, b)) in a.iter().zip(&b).enumerate() {
                // The ropes and nets are the addons'; the spill's first
                // number counts the ticks.
                let same = match k {
                    0 => same_oil(a, b),
                    1 => true,
                    5 => a[4..] == b[4..],
                    _ => a == b,
                };
                if !same {
                    let at = a.iter().zip(b).position(|(a, b)| a != b);
                    return Some(format!("event 65: blob {k} differs, {} against {} bytes, first at {at:?}", a.len(), b.len()));
                }
            }
            None
        }
        (72, Event::InitialiseMapData { tiles: a, discovered: seen }, Event::InitialiseMapData { tiles: b, discovered: ours }) => {
            let first = a.iter().zip(&b).find(|(a, b)| a != b);
            (a != b || seen != ours).then(|| {
                format!("event 72: {} against {} tiles, first that differs: {first:?}; discovered {seen:?} against {ours:?}", a.len(), b.len())
            })
        }
        (id, a, b) => Some(format!("event {id}: {:.300} against {:.300}", format!("{a:?}"), format!("{b:?}"))),
    }
}

/// Whether two worlds have the same oil. One that was loaded from a save
/// has its places as the save writes them, with six decimals.
fn same_oil(a: &[u8], b: &[u8]) -> bool {
    let read = |b: &[u8]| sw_core::oil::Oil::read_blob(b).expect("the oil").deposits;
    let (a, b) = (read(a), read(b));
    let same = |(a, b): (&sw_core::oil::Deposit, &sw_core::oil::Deposit)| {
        (0..3).all(|k| near(a.position[k], b.position[k])) && (a.radius, a.oil, a.oil_max) == (b.radius, b.oil, b.oil_max)
    };
    a.len() == b.len() && a.iter().zip(&b).all(same)
}

/// The world made for the seed and the settings of a recording, and its
/// reply to the handshake.
fn made_for(rom: &Path, replay: &Replay) -> (sw_proto::ServerHandshake, World) {
    let decoded = sw_proto::decode(&replay.handshake_reply);
    let [Message::ServerHandshake(reply)] = &decoded.messages[..] else { panic!("no handshake reply") };
    let settings = GameSettings::decode(&reply.settings).expect("the settings");
    let theirs = World::from_replay(replay).unwrap_or_else(|e| panic!("{e}"));
    let wildlife = theirs.recorded(164) == Some(&[1]);
    let dlc = Dlc { arid: reply.dlc_flags & 2 != 0, space: reply.dlc_flags & 4 != 0 };
    let world = generate(rom, &Plan { seed: reply.seed, dlc, settings, wildlife, mod_parts: Vec::new() }).unwrap_or_else(|e| panic!("{e}"));
    (reply.clone(), world)
}

/// The world made for a recording is the one it was told.
fn compare_recording(rom: &Path, path: &Path) -> Vec<String> {
    let replay = Replay::load(path).unwrap_or_else(|e| panic!("{e}"));
    let theirs = World::from_replay(&replay).unwrap_or_else(|e| panic!("{e}"));
    let started = std::time::Instant::now();
    let (reply, mut ours) = made_for(rom, &replay);
    // What an addon had brought its players to see before.
    let sea: Vec<_> = theirs.tiles().into_iter().filter(|(_, _, name)| name.is_empty()).map(|(x, y, _)| (usize::from(x >= 152), x, y)).collect();
    if !sea.is_empty() {
        eprintln!("  {} tile(s) of the open sea were wanted before", sea.len());
        ours.add_met(&[], &sea);
    }
    let stepping = !GameSettings::decode(&reply.settings).expect("the settings").override_time;
    eprintln!("  made in {:?}: {}", started.elapsed(), ours.summary());

    let mut wrong = Vec::new();
    if ours.handshake_reply(reply.peer_id as u16, reply.max_players, reply.dlc_flags) != reply {
        wrong.push("the handshake reply differs".to_owned());
    }
    let (a, b) = (told(&theirs), told(&ours));
    let types = |items: &[PoolItem]| items.iter().map(|i| i.type_id).collect::<Vec<_>>();
    if types(&a) != types(&b) {
        // Those of a type there are more of.
        let of = |a: &[u32], t: u32| a.iter().filter(|x| **x == t).count();
        let but = |a: &[u32], b: &[u32]| a.iter().filter(|t| of(a, **t) > of(b, **t)).copied().collect::<Vec<_>>();
        let (a, b) = (types(&a), types(&b));
        wrong.push(format!("{} events against {}, or in another order; only there {:?}, only here {:?}", a.len(), b.len(), but(&a, &b), but(&b, &a)));
    }
    wrong.extend(a.iter().zip(&b).filter_map(|(a, b)| difference(a, b, stepping)));
    let off: f64 = (0..3).map(|k| (ours.spawn_position()[k] - theirs.spawn_position()[k]).powi(2)).sum();
    if off > 0.0 {
        wrong.push(format!("a player spawns {:.3} m off", off.sqrt()));
    }
    // What lay about the player: as told, it may have settled since.
    let made = ours.take_objects();
    let mut seen = 0;
    for (o, _) in theirs.recorded_objects() {
        let Some(mine) = made.get(o.id as usize - 1) else { continue };
        seen += 1;
        let off: f64 = (12..15).map(|k| (o.transform[k] - mine.transform[k]).powi(2)).sum::<f64>().sqrt();
        let mine = Object { transform: o.transform, ..mine.clone() };
        if mine != o || off > SETTLES {
            wrong.push(format!("object {}, {off:.2} m apart: {o:?} against {mine:?}", o.id));
        }
    }
    eprintln!("  {} events compared, {seen} objects about the player", a.len());
    wrong
}

/// The attribute of an element's tag.
fn attribute<'a>(tag: &'a str, name: &str) -> Option<&'a str> {
    let from = tag.find(&format!(" {name}=\""))? + name.len() + 3;
    Some(&tag[from..from + tag[from..].find('"')?])
}

/// The tags `<name ..>` inside the first `<section>`.
fn tags<'a>(text: &'a str, section: &str, name: &str) -> Vec<&'a str> {
    let Some(from) = text.find(&format!("<{section}>")) else { return Vec::new() };
    let text = &text[from..from + text[from..].find(&format!("</{section}>")).expect("it ends")];
    let open = format!("<{name} ");
    text.match_indices(&open).map(|(at, _)| &text[at..at + text[at..].find('>').expect("a tag ends")]).collect()
}

fn number(tag: &str, name: &str, default: f64) -> f64 {
    attribute(tag, name).map_or(default, |v| v.parse().expect("a number"))
}

/// Whether two numbers are the same as the save writes them.
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 2e-6
}

/// The world made for a save is the one in it: the objects, oil, minerals,
/// volcanos, hotspots and trees.
fn compare_save(rom: &Path, dir: &Path) -> Vec<String> {
    let text = std::fs::read(dir.join("scene.xml")).expect("the scene");
    let text = String::from_utf8_lossy(&text);
    let tag = |name: &str| {
        let at = text.find(name).unwrap_or_else(|| panic!("no {name}"));
        &text[at..at + text[at..].find('>').expect("a tag ends")]
    };
    let flags: u32 = attribute(tag("<scene "), "dlc").map_or(0, |v| v.parse().expect("a number"));
    let seed: u32 = attribute(tag("<tiles "), "seed").map_or(0, |v| v.parse().expect("a number"));
    let mut settings = sw_server::config::ServerConfig::default().game_settings(0);
    settings.base_island = attribute(tag("<game_mode_settings"), "base_island").unwrap_or("data/tiles/island12.xml").as_bytes().to_vec();
    let dlc = Dlc { arid: flags & 2 != 0, space: flags & 4 != 0 };
    let started = std::time::Instant::now();
    let mut ours = generate(rom, &Plan { seed, dlc, settings, wildlife: true, mod_parts: Vec::new() }).unwrap_or_else(|e| panic!("{e}"));
    eprintln!("  made in {:?}: {}", started.elapsed(), ours.summary());
    let mut wrong = Vec::new();

    let Event::LoadEnvState { blobs } = event(&told(&ours).into_iter().find(|i| i.type_id == 65).expect("event 65")) else { panic!() };
    let mut check = |what: &str, theirs: Vec<Vec<f64>>, ours: Vec<Vec<f64>>| {
        eprintln!("  {what}: {} in the save, {} made", theirs.len(), ours.len());
        let differ = |(a, b): &(&Vec<f64>, &Vec<f64>)| !a.iter().zip(*b).all(|(a, b)| near(*a, *b));
        let first = theirs.iter().zip(&ours).enumerate().find(|(_, p)| differ(p));
        if theirs.len() != ours.len() || first.is_some() {
            wrong.push(format!("{what}: {} against {}, first that differs: {first:?}", theirs.len(), ours.len()));
        }
    };

    // The objects: number, type, loot, place and how it is turned.
    let pseudo = tags(&text, "pseudo_data", "object");
    let transforms = tags(&text, "pseudo_data", "transform");
    assert_eq!(pseudo.len(), transforms.len());
    let row = |o: &Object| {
        let loot = if let Body::Loot { loot_type } = o.body { loot_type } else { 0 };
        [f64::from(o.id), f64::from(o.kind()), f64::from(loot)].into_iter().chain(o.transform).collect::<Vec<f64>>()
    };
    let mut made: Vec<Vec<f64>> = ours.take_objects().iter().map(row).collect();
    let mut theirs: Vec<Vec<f64>> = pseudo
        .iter()
        .zip(&transforms)
        .map(|(o, t)| {
            let head = [number(o, "id", 0.0), number(o, "type", 0.0), number(o, "loot_type", 0.0)];
            head.into_iter().chain((0..16).map(|k| number(t, &format!("{}{}", k / 4, k % 4), f64::from(u8::from(k % 5 == 0))))).collect()
        })
        .collect();
    theirs.sort_by(|a, b| a[0].total_cmp(&b[0]));
    // What addons put in comes after the world's own.
    if theirs.len() > made.len() && text.contains("<zone ") {
        theirs.truncate(made.len());
    }
    // What was about a player has lived since, and settled where it lay.
    let lived: Vec<f64> = pseudo.iter().filter(|o| number(o, "time_alive", 0.0) > 0.0).map(|o| number(o, "id", 0.0)).collect();
    let mut settled = 0;
    for (a, b) in theirs.iter().zip(&mut made).filter(|(a, _)| lived.contains(&a[0])) {
        let off = (15..18).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt();
        if a[..3] == b[..3] && off < SETTLES && !a.iter().zip(&*b).all(|(a, b)| near(*a, *b)) {
            b.clone_from(a);
            settled += 1;
        }
    }
    eprintln!("  {settled} of the {} objects that were about a player have settled", lived.len());
    check("objects", theirs, made);

    let xyz = |t: &str| ["x", "y", "z"].map(|k| number(t, k, 0.0));
    let theirs = tags(&text, "oil_data", "o").iter().zip(tags(&text, "oil_data", "pos")).map(|(o, p)| [&xyz(p)[..], &[number(o, "radius", 0.0), number(o, "oil", 0.0)]].concat()).collect();
    let oil = sw_core::oil::Oil::read_blob(&blobs[0]).expect("the oil");
    check("oil", theirs, oil.deposits.iter().map(|d| [&d.position[..], &[f64::from(d.radius), f64::from(d.oil)]].concat()).collect());

    let theirs = tags(&text, "fishing_hotspots", "fishing_hotspot")
        .iter()
        .zip(tags(&text, "fishing_hotspots", "pos"))
        .map(|(h, p)| [&xyz(p)[..], &[number(h, "fish_type", 0.0)]].concat())
        .collect();
    let hotspots = &blobs[2][8..];
    let made = hotspots.chunks_exact(40).map(|h| sw_core::fish::Hotspot::read(h).expect("a hotspot")).map(|h| [&h.at[..], &[f64::from(h.kind)]].concat()).collect();
    check("hotspots", theirs, made);

    let deposits = sw_core::minerals::Minerals::read_blob(&blobs[4]).expect("the minerals");
    let theirs = tags(&text, "minerals", "transform").iter().map(|t| (0..16).map(|k| number(t, &format!("{}{}", k / 4, k % 4), f64::from(u8::from(k % 5 == 0)))).collect()).collect();
    check("minerals", theirs, deposits.iter().map(|d| d.matrix.to_vec()).collect());

    let theirs: Vec<Vec<f64>> = tags(&text, "volcanos", "position").iter().map(|p| xyz(p).to_vec()).collect();
    let mut made = Vec::new();
    let mut at = 2;
    for _ in 0..u16::from_le_bytes([blobs[3][0], blobs[3][1]]) {
        let b = &blobs[3][at..];
        made.push((0..3).map(|k| f64::from_le_bytes(b[8 + 8 * k..16 + 8 * k].try_into().unwrap())).collect::<Vec<f64>>());
        at += 54 + usize::from(u16::from_le_bytes([b[54], b[55]])) + 2 + 12 + 4 + 1 + 20;
    }
    check("volcanos", theirs, made);

    let trees = std::fs::read(dir.join("tree_state.bin")).expect("the trees");
    let Event::LoadTreeStates { data } = event(&told(&ours).into_iter().find(|i| i.type_id == 62).expect("event 62")) else { panic!() };
    if trees != data {
        let at = trees.iter().zip(&data).position(|(a, b)| a != b);
        wrong.push(format!("trees: {} against {} bytes, first that differs at {at:?}", trees.len(), data.len()));
    }
    wrong
}

/// The recordings to compare with: of `SW_CAPTURE`, and of each run in
/// `SW_WORLDS`, by name.
fn recordings() -> Vec<(String, PathBuf)> {
    let mut found: Vec<(String, PathBuf)> = std::env::var_os("SW_CAPTURE").map(|p| ("SW_CAPTURE".to_owned(), p.into())).into_iter().collect();
    for run in runs() {
        let files = std::fs::read_dir(&run).into_iter().flatten().flatten().map(|f| f.path());
        // One without the world in it is of a client that was refused.
        let recording = files.filter(|f| f.extension().is_some_and(|e| e == "jsonl")).find(|f| f.metadata().is_ok_and(|m| m.len() > 1_000_000));
        found.extend(recording.map(|path| (name_of(&run), path)));
    }
    found
}

fn runs() -> Vec<PathBuf> {
    let Some(dir) = std::env::var_os("SW_WORLDS") else { return Vec::new() };
    let mut runs: Vec<PathBuf> = std::fs::read_dir(dir).expect("SW_WORLDS").flatten().map(|f| f.path()).collect();
    runs.sort();
    runs
}

fn name_of(run: &Path) -> String {
    run.file_name().expect("a name").to_string_lossy().into_owned()
}

/// Every ticket is good.
struct Anybody;

impl sw_server::handshake::TicketVerifier for Anybody {
    fn verify(&self, _: &[u8], _: u64) -> bool {
        true
    }
}

/// The vehicles and the numbers of the objects a player who joins a world
/// and stands where it appears is told of in the first two seconds: two
/// passes of the streamer.
fn met(rom: &Path, world: World) -> (Vec<sw_proto::world::AddVehicle>, Vec<u32>) {
    let cfg = sw_server::config::ServerConfig::default();
    let mut s = sw_server::session::Sessions::new();
    s.set_definitions(sw_core::definition::Catalog::new(&rom.join("data").join("definitions")));
    s.set_world(world);
    s.set_game(Some(rom), false, 30);
    let hello = Message::Handshake(sw_proto::ClientHandshake {
        name: b"player".to_vec(),
        version: sw_proto::PROTOCOL_VERSION.as_bytes().to_vec(),
        auth_ticket_hex: b"DEADBEEF".to_vec(),
        ..Default::default()
    });
    let asks = || Message::Request(sw_proto::ClientRequest { peer_id: 1, requests: sw_proto::Requests { items: Vec::new(), rest: None } });
    let (mut vehicles, mut objects) = (Vec::new(), Vec::new());
    let mut slowest = std::time::Duration::ZERO;
    for k in 0..132u64 {
        let began = std::time::Instant::now();
        s.begin_tick((k + 1) * 16, 16);
        let messages = match k {
            0 => vec![hello.clone()],
            1 => vec![Message::SetLoaded, asks()],
            _ => vec![asks()],
        };
        let mut out = s.handle_packet(&cfg, &Anybody, 1, 42, &sw_proto::encode(&messages).expect("a packet"));
        out.extend(s.end_tick());
        // The first ticks give the world out and take the ground in.
        if k > 65 {
            slowest = slowest.max(began.elapsed());
        }
        for m in out.iter().flat_map(|o| &o.messages) {
            let Message::Update(u) = m else { continue };
            // One at a time: of a recording's own some are not read here.
            let Pool::Items(items) = &u.events else { panic!("events that decode") };
            for e in items.iter().flat_map(|i| Pool::Items(vec![i.clone()]).events().unwrap_or_default()) {
                match e {
                    Event::AddVehicle(v) => vehicles.push(v),
                    Event::AddObject { object_id, .. } => objects.push(object_id),
                    _ => {}
                }
            }
        }
    }
    eprintln!("  the slowest tick of the second 66 took {slowest:?}");
    vehicles.sort_by_key(|v| v.vehicle_id);
    objects.sort_unstable();
    (vehicles, objects)
}

fn apart(a: &sw_proto::world::AddVehicle, b: &sw_proto::world::AddVehicle) -> f64 {
    (0..3).map(|k| (a.transform.pos[k] - b.transform.pos[k]).powi(2)).sum::<f64>().sqrt()
}

/// A player who joins the world made for a recording meets the vehicles and
/// the objects the recorded player met.
#[test]
fn a_player_meets_what_the_recorded_one_met() {
    let Some(rom) = rom() else { return };
    let mut wrong = Vec::new();
    for (name, path) in recordings() {
        let replay = Replay::load(&path).unwrap_or_else(|e| panic!("{e}"));
        let world = World::from_replay(&replay).unwrap_or_else(|e| panic!("{e}"));
        let new = made_for(&rom, &replay).1;
        let made = new.objects().len() as u32;
        // One on the very edge of what is told settles in or out of it.
        let from = new.spawn_position();
        let edge = |o: &Object| ((0..3).map(|k| (o.transform[12 + k] - from[k]).powi(2)).sum::<f64>().sqrt() - f64::from(sw_server::streamer::LOAD)).abs() < 2.0;
        let edge: Vec<u32> = new.objects().iter().filter(|o| edge(o)).map(|o| o.id as u32).collect();
        let (theirs, ours) = (met(&rom, world), met(&rom, new));
        eprintln!("{name}: {} vehicle(s) and {} object(s) there, {} and {} here", theirs.0.len(), theirs.1.len(), ours.0.len(), ours.1.len());
        let but = |a: &[u32], b: &[u32]| a.iter().filter(|t| !b.contains(t)).copied().collect::<Vec<_>>();
        // What is numbered after the world's own is the addons'.
        let own = |ids: &[u32]| ids.iter().copied().filter(|id| *id <= made && !edge.contains(id)).collect::<Vec<_>>();
        let (a, b) = (own(&theirs.1), own(&ours.1));
        if a != b {
            wrong.push(format!("{name}: objects only there {:?}, only here {:?}", but(&a, &b), but(&b, &a)));
        }
        // The tiles' own vehicles, in the order they were made. Addons put
        // static ones there too, and vehicles that shift the numbers.
        let addons = theirs.0.iter().any(|v| !v.structure || v.is_render_vehicle);
        let there: Vec<_> = theirs.0.iter().filter(|v| v.structure && ours.0.iter().any(|o| apart(v, o) < 1.0)).collect();
        if there.len() != ours.0.len() || (!addons && theirs.0.len() != ours.0.len()) {
            wrong.push(format!("{name}: {} static vehicles there, {} here", there.len(), ours.0.len()));
        }
        for (a, b) in there.into_iter().zip(&ours.0) {
            let off = apart(a, b);
            let turned = (0..4).map(|k| f64::from(a.transform.rot[k]) * f64::from(b.transform.rot[k])).sum::<f64>().abs();
            let mut b = b.clone();
            (b.transform, b.is_first_spawn) = (a.transform, a.is_first_spawn);
            if addons {
                (b.vehicle_id, b.group_id) = (a.vehicle_id, a.group_id);
            }
            if *a != b || off > 0.001 || turned < 0.999_999 {
                wrong.push(format!("{name}: {off:.4} m and turned {turned}: {a:?} against {b:?}"));
            }
        }
    }
    assert!(wrong.is_empty(), "{} difference(s):\n{}", wrong.len(), wrong.join("\n"));
}

#[test]
fn a_world_is_the_originals_for_its_seed() {
    let Some(rom) = rom() else { return };
    let mut wrong = Vec::new();
    for (name, path) in recordings() {
        eprintln!("{name}: its recording");
        wrong.extend(compare_recording(&rom, &path).into_iter().map(|w| format!("{name}: {w}")));
    }
    for run in runs() {
        let save = run.join("server").join("saves").join("autosave_server");
        if save.join("scene.xml").is_file() {
            let name = name_of(&run);
            eprintln!("{name}: its save");
            wrong.extend(compare_save(&rom, &save).into_iter().map(|w| format!("{name}, save: {w}")));
        }
    }
    assert!(wrong.is_empty(), "{} difference(s):\n{}", wrong.len(), wrong.join("\n"));
}
