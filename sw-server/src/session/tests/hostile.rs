//! What a client that is not the game's may ask for: none of it ends the
//! server or keeps the others from playing.

use super::*;
use std::time::{Duration, Instant};
use sw_core::space::{with_backend, Backend};
use sw_proto::object::Item;

use crate::character as ch;
use crate::handshake::tests::AnyTicket;
use crate::prepare::Preparer;
use crate::session::lab::Lab;

/// Parts of a player's own: the name, the definition, the script.
pub(super) fn packs(parts: &[(&str, &str, &str)]) -> Vec<u8> {
    let mut out = (parts.len() as u16).to_le_bytes().to_vec();
    for (name, definition, script) in parts {
        let part = [&1u32.to_le_bytes()[..], name.as_bytes(), b".xml\0", definition.as_bytes(), &[0, 1, 0], b"script.lua\0", &(script.len() as u32).to_le_bytes(), script.as_bytes()].concat();
        out.extend((part.len() as u32).to_le_bytes());
        out.extend(part);
    }
    out
}

/// A vehicle of such parts, with as many noughts for each part's settings
/// as its kind reads.
fn settled(catalog: impl Fn() -> Catalog, kinds: &[(&str, [i32; 3])], packed: &[u8]) -> Vec<u8> {
    let sent = (0..900).find_map(|n| {
        let mut catalog = catalog();
        if !packed.is_empty() {
            let parts = catalog.unpack(1, packed);
            assert!(catalog.brought().bring(1, 7, parts).is_empty());
            catalog.see(1);
        }
        let sent = workbench_vehicle(&kinds.iter().map(|(k, at)| (*k, *at, vec![0; n])).collect::<Vec<_>>());
        sw_core::binary::to_xml_of(&sent, &mut catalog).is_ok().then_some(sent)
    });
    sent.expect("some number of noughts is right")
}

/// A vehicle asked for by one player, then another's: both come back.
fn both_come_back(catalog: &Catalog, vehicle: &[u8], packed: &[u8]) {
    let mut preparer: Preparer<&'static str> = Preparer::new(2, Some(catalog)).unwrap();
    let packed = if packed.is_empty() { Vec::new() } else { sw_proto::pack::pack(packed) };
    preparer.send(6, 60, sw_proto::pack::pack(vehicle), packed, "his");
    preparer.send(3, 30, sw_proto::pack::pack(&raft()), Vec::new(), "another's");
    let began = Instant::now();
    let mut done = 0;
    while done < 2 && began.elapsed() < Duration::from_secs(20) {
        done += preparer.finished().len();
        std::thread::sleep(Duration::from_millis(5));
    }
    if done < 2 {
        // Its threads never end: they are not waited for.
        std::mem::forget(preparer);
        panic!("{done} of 2 came back");
    }
}

/// A barrel of no length leads from its cell to itself.
#[test]
fn a_barrel_of_no_length_does_not_hold_up_the_others() {
    let part = |name: &str, kind: u32| format!("<definition name=\"{name}\" type=\"44\" weapon_type=\"{kind}\" weapon_class=\"1\" weapon_barrel_length_voxels=\"0\" mass=\"1\"><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>");
    let packed = packs(&[("z.gun", &part("Gun", 2), ""), ("z.barrel", &part("Barrel", 4), "")]);
    let vehicle = settled(definitions, &[("z.gun", [0, 0, 0]), ("z.barrel", [0, 1, 0])], &packed);
    both_come_back(&definitions(), &vehicle, &packed);
}

/// A spawn sent back to its workbench runs all its scripts' texts again:
/// that is done where vehicles are read, for all of them as one document and
/// once however often it is asked for, and they are not loaded before.
#[test]
fn what_is_sent_home_is_not_read_in_the_tick() {
    let (mut s, cfg) = two_in_the_world();
    s.set_definitions(definitions());
    s.prepare_off_tick(1).unwrap();
    let body = |x: i32| format!("<body unique_id=\"{x}\"><components><c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\"/></o></c></components></body>");
    let text = format!("<?xml version=\"1.0\"?><vehicle><bodies>{}{}{}</bodies></vehicle>", body(1), body(5), body(9));
    let spawn = sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(text.as_bytes()), str_c0: b"Three".to_vec(), ..Default::default() };
    tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
    s.wait_for_prepared();
    tick(&mut s, &cfg, 2, 43, &[]);
    s.stream_now();
    let there = |s: &Sessions| (s.world().unwrap().spawned().len(), s.world().unwrap().unloaded().len());
    assert_eq!(there(&s), (3, 0));
    let home = Request::Other { type_id: 29, body: [&1u32.to_le_bytes()[..], &[0]].concat() };
    for _ in 0..3 {
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![home.clone(), home.clone()])]);
        assert_eq!((there(&s), s.preparer.as_ref().unwrap().making()), ((0, 3), 1));
    }
    s.wait_for_prepared();
    tick(&mut s, &cfg, 2, 43, &[]);
    assert!(s.world().unwrap().unloaded().iter().all(|v| !v.streamed.making && !v.streamed.fresh && v.logic.is_some()));
    // While one is being read none of its batch is loaded.
    s.world.as_mut().unwrap().unloaded_mut()[1].streamed.making = true;
    for _ in 0..70 {
        tick(&mut s, &cfg, 2, 43, &[]);
    }
    assert_eq!(there(&s), (0, 3));
    s.world.as_mut().unwrap().unloaded_mut()[1].is_made(None);
    tick(&mut s, &cfg, 2, 43, &[]);
    assert_eq!(there(&s), (3, 0));
}

/// What there is an end to is shared out by who spawned what: each
/// vehicle is its player's, its bodies in the physics too, and one that is
/// nobody's is its spawn's.
#[test]
fn a_vehicle_is_its_players_to_answer_for() {
    with_backend(Backend::Bullet, || {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        s.set_physics(None);
        let spawn = |x: f64| {
            let transform = Transform { pos: [x, 3.0, -7.0], ..Transform::default() };
            Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&raft()), str_c0: b"Raft".to_vec(), transform, ..Default::default() })
        };
        tick(&mut s, &cfg, 2, 43, &[spawn(40.0), spawn(60.0)]);
        tick(&mut s, &cfg, 1, 42, &[spawn(80.0)]);
        let one = Definition::cut("<vehicle><bodies><body unique_id=\"1\"><components><c><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c></components></body></bodies></vehicle>", Some(&mut definitions())).unwrap();
        s.spawn_vehicles("Nobody's", one, Transform { pos: [100.0, 3.0, -7.0], ..Transform::default() }).unwrap();
        s.stream_now();
        let world = s.world().unwrap();
        let payers: Vec<u64> = (1..=4).map(|id| world.record(id).unwrap().payer()).collect();
        assert_eq!(payers, [43, 43, 42, crate::vehicle::NOBODYS | u64::from(world.record(4).unwrap().group_id)]);
        let marks: Vec<Vec<u32>> = (1..=4).map(|id| s.physics_ref().unwrap().owner_marks(id)).collect();
        assert!(marks.iter().all(|m| !m.is_empty() && m[0] != 0), "{marks:?}");
        assert!(marks[0] == marks[1] && marks[0] != marks[2] && marks[2] != marks[3], "{marks:?}");
    });
}

/// A vehicle with a script.
fn scripted(catalog: &mut Catalog) -> Definition {
    let part = packs(&[("scripted", "<definition type=\"66\" mass=\"1\" lua_filename=\"script.lua\"><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>", "function onTick() end")]);
    let parts = catalog.unpack(1, &part);
    assert!(catalog.brought().bring(1, 7, parts).is_empty());
    catalog.see(1);
    let text = "<vehicle><bodies><body unique_id=\"1\"><components><c d=\"scripted\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c></components></body></bodies></vehicle>";
    Definition::parse(text, Some(catalog)).unwrap()
}

/// The memory of scripts is counted to whose vehicle it is, of all he asks
/// for, and when a vehicle is read again; that of mods' parts by itself.
#[test]
fn a_players_scripts_share_their_memory() {
    use crate::prepare::{prepare_safely, Came};
    use crate::vehicle::{AsBuilt, Stages};
    use sw_core::definition::{ComponentDefinition, Voxel, CLASS_MICROPROCESSOR};
    use sw_script::room::{CHIPS, PARTS};
    const HELD: usize = 300_000;
    let (his, another) = (0x5157_1001, 0x5157_1002);
    let mut catalog = definitions();
    let voxels = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
    catalog.insert("microprocessor", ComponentDefinition { class: CLASS_MICROPROCESSOR, voxels, ..Default::default() });
    let text = format!(
        "<?xml version=\"1.0\"?><vehicle><bodies><body unique_id=\"1\"><components><c d=\"microprocessor\"><o r=\"1,0,0,0,1,0,0,0,1\"><microprocessor_definition width=\"1\" length=\"1\"><nodes/>\
         <group><components><c type=\"56\"><object id=\"10\" script=\"s = string.rep('x', {HELD})\"/></c></components><components_bridge/></group></microprocessor_definition><vp/></o></c></components></body></bodies><logic_node_links/></vehicle>"
    );
    let packed = sw_proto::pack::pack(text.as_bytes());
    let mut read = |by| prepare_safely(&packed, &Came { by, ..Came::default() }, Some(&mut catalog), &mut Stages::default(), || (), || ()).unwrap().definitions;
    let holds = |of| CHIPS.room(of).players() / HELD;
    let vehicles: Vec<Definition> = (0..3).flat_map(|_| read(his)).collect();
    assert_eq!([holds(his), holds(another)], [3, 0]);
    let others = read(another);
    assert_eq!([holds(his), holds(another)], [3, 1]);
    drop((vehicles, read(0)));
    // As it was built.
    let mut one = crate::vehicle::tests::small(1);
    (one.owner, one.definition) = (another, others.into_iter().next().unwrap());
    let made = AsBuilt::make_all(&[AsBuilt::of(&one, Default::default())], Some(&mut catalog));
    assert!(made[0].1.is_some());
    assert_eq!(holds(another), 2);

    // A mod's part runs in the world only.
    let (mut s, cfg) = two_in_the_world();
    catalog.read_for(his);
    let part = scripted(&mut catalog);
    catalog.read_for(0);
    s.set_definitions(catalog);
    s.set_physics(None);
    s.spawn_vehicles("Loose", vec![part], Transform { pos: [0.0, 50.0, 0.0], ..Transform::default() }).unwrap();
    s.stream_now();
    for _ in 0..3 {
        tick(&mut s, &cfg, 2, 43, &[]);
    }
    assert!(PARTS.room(his).players() > 0 && PARTS.room(another).players() == 0);
}

/// The scripts of many vehicles of one player's share the time of a few,
/// whichever spawn each is of.
#[test]
fn a_players_scripts_share_their_time() {
    let (mut s, cfg) = two_in_the_world();
    let mut catalog = definitions();
    let one = scripted(&mut catalog).shared();
    s.set_definitions(catalog);
    s.set_physics(None);
    let mut sharing = Vec::new();
    for k in 0..5 {
        let place = Transform { pos: [f64::from(k) * 3.0, 50.0, 0.0], ..Transform::default() };
        let ids = s.spawn_vehicles("Loose", vec![one.clone()], place).unwrap();
        s.world.as_mut().unwrap().record_mut(ids[0]).unwrap().owner = 43;
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        sharing.push(s.physics_ref().unwrap().players_sharing());
    }
    assert_eq!(sharing, [0, 0, 0, 1, 1]);
}

/// Vehicles that are sent home again and again are read again and again: the
/// others of their batch, which may be anybody's, wait for the first time
/// only, and not for ever for one that takes long. And who sends another's
/// home does not have it read behind all that he asked for himself.
#[test]
fn what_is_read_again_and_again_does_not_keep_the_others_away() {
    let (mut s, cfg) = two_in_the_world();
    s.set_definitions(definitions());
    s.prepare_off_tick(1).unwrap();
    let body = |x: i32| format!("<body unique_id=\"{x}\"><components><c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\"/></o></c></components></body>");
    let text = format!("<?xml version=\"1.0\"?><vehicle><bodies>{}{}{}</bodies></vehicle>", body(1), body(5), body(9));
    let spawn = sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(text.as_bytes()), str_c0: b"Three".to_vec(), ..Default::default() };
    tick(&mut s, &cfg, 2, 43, &[Message::RequestSpawnVehicle(spawn)]);
    s.wait_for_prepared();
    tick(&mut s, &cfg, 2, 43, &[]);
    s.stream_now();
    fn vehicle(s: &mut Sessions, id: u32) -> &mut crate::vehicle::Vehicle {
        s.world.as_mut().unwrap().record_mut(id).unwrap()
    }
    let loaded = |s: &Sessions| (1..=3).filter(|id| s.world().unwrap().spawned().iter().any(|v| v.id == *id)).collect::<Vec<u32>>();
    let ticks = |s: &mut Sessions, n: u32| (0..n).for_each(|_| _ = tick(s, &cfg, 2, 43, &[]));
    let home = Request::Other { type_id: 29, body: [&1u32.to_le_bytes()[..], &[0]].concat() };
    let sent_home = |s: &mut Sessions, peer: u16, account: u64| {
        tick(s, &cfg, peer, account, &[request(peer, vec![home.clone()])]);
        let whose = vehicle(s, 1).streamed.fresh_for;
        s.wait_for_prepared();
        tick(s, &cfg, 2, 43, &[]);
        assert!(loaded(s).is_empty());
        // 1 and 2 take long to read.
        [1, 2].into_iter().for_each(|id| vehicle(s, id).streamed.making = true);
        whose
    };
    assert_eq!(sent_home(&mut s, 2, 43), 43);
    ticks(&mut s, 70);
    // Made, and sent home at once again.
    vehicle(&mut s, 1).is_made(None);
    vehicle(&mut s, 1).streamed.making = true;
    ticks(&mut s, 2);
    assert!(loaded(&s).is_empty(), "2 was not made yet");
    vehicle(&mut s, 2).is_made(None);
    vehicle(&mut s, 2).streamed.making = true;
    ticks(&mut s, 2);
    assert_eq!(loaded(&s), [3]);
    vehicle(&mut s, 2).is_made(None);
    ticks(&mut s, 2);
    assert_eq!(loaded(&s), [2, 3]);
    vehicle(&mut s, 1).is_made(None);
    ticks(&mut s, 2);
    assert_eq!(loaded(&s), [1, 2, 3]);

    let group = vehicle(&mut s, 1).group_id;
    assert_eq!(sent_home(&mut s, 1, 42), crate::vehicle::NOBODYS | u64::from(group));
    ticks(&mut s, 1000);
    assert!(loaded(&s).is_empty());
    ticks(&mut s, 300);
    assert_eq!(loaded(&s), [3]);
}

/// Copies of one vehicle with a script each run its text as they are
/// loaded: that is done where vehicles are read too.
#[test]
fn copies_run_their_scripts_apart_from_the_tick() {
    let (mut s, cfg) = two_in_the_world();
    let mut catalog = definitions();
    let one = scripted(&mut catalog).shared();
    s.set_definitions(catalog);
    s.prepare_off_tick(1).unwrap();
    s.spawn_vehicles("Three", vec![one.clone(), one.clone(), one], Transform::default()).unwrap();
    let waits = (0..70).any(|_| {
        tick(&mut s, &cfg, 2, 43, &[]);
        s.preparer.as_ref().unwrap().making() > 0
    });
    let world = s.world().unwrap();
    assert!(waits && world.spawned().is_empty());
    assert!(world.unloaded().iter().all(|v| v.streamed.making && v.asleep()));
    s.wait_for_prepared();
    tick(&mut s, &cfg, 2, 43, &[]);
    let world = s.world().unwrap();
    assert!(world.spawned().len() == 3 && world.spawned().iter().all(|v| !v.asleep() && v.logic.as_ref().is_some_and(|l| l.has_scripts())));
}

/// Every kind of part of the game's, three in a row, turned by noughts, as a
/// client may send them: a track leads from its cell to itself then.
#[test]
fn parts_turned_by_noughts_do_not_hold_up_the_others() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let folder = std::path::PathBuf::from(&rom).join("data/definitions");
    let mut names: Vec<String> = std::fs::read_dir(&folder).unwrap().flatten().filter_map(|f| Some(f.file_name().to_str()?.strip_suffix(".xml")?.to_owned())).collect();
    names.sort();
    assert!(names.iter().any(|n| n == "connector_slider_track"));
    let (tell, told) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut catalog = Catalog::new(folder);
        for name in names {
            let row: String = (0..3).map(|z| format!("<c d=\"{name}\"><o r=\"0,0,0,0,0,0,0,0,0\"><vp z=\"{z}\"/></o></c>")).collect();
            let text = format!("<?xml version=\"1.0\" encoding=\"UTF-8\"?><vehicle data_version=\"3\" bodies_id=\"1\"><authors/><bodies><body unique_id=\"1\"><components>{row}</components></body></bodies><logic_node_links/></vehicle>");
            let _ = tell.send(Some(name));
            let _ = Definition::cut(&text, Some(&mut catalog));
        }
        let _ = tell.send(None);
    });
    let mut last = String::new();
    while let Some(name) = told.recv_timeout(Duration::from_secs(20)).unwrap_or_else(|_| panic!("{last} is never read")) {
        last = name;
    }
}

/// A place no body can be at is not taken, wherever a client states one:
/// beyond 4.4e12 m the sea's height was looked up outside its map, which
/// ended the server.
#[test]
fn nothing_goes_where_nothing_can_be() {
    for far in [5e12, 1e300, f64::NAN] {
        with_backend(Backend::Bullet, || {
            let Some(mut lab) = Lab::new("function act(t) if t == 0 then server.setPlayerPos(1, at(8, 1, -6)) end end", &[]) else { return };
            lab.s.wildlife.enabled = true;
            lab.until(60);
            let rod = lab.s.peers[0].character.as_mut().unwrap();
            let angler = rod.id as u32;
            ch::set_slot(rod, 1, Item { item: 81, ..Item::EMPTY });
            ch::set_active(rod, 1);
            lab.until(120);
            let (float, hook) = lab.s.anglers.iter().find_map(|a| Some((a.float?, a.hook?))).expect("a line at his rod");
            let at = [far, 5.0, 0.0];
            let place: Vec<u8> = at.iter().flat_map(|v| v.to_le_bytes()).collect();
            let words = |words: &[u32]| words.iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<u8>>();
            let fish = |at: &[u8]| [&words(&[3, 0])[..], at, &[0; 8], &1.0f32.to_le_bytes(), &1.0f32.to_le_bytes()].concat();
            let near: Vec<u8> = lab.object(hook).position().iter().flat_map(|v| v.to_le_bytes()).collect();

            let requests = Requests { items: vec![Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids: [0, 0] }], rest: None };
            lab.s.handle_packet(&lab.cfg.clone(), &AnyTicket, 1, 42, &sw_proto::encode(&[Message::Request(ClientRequest { peer_id: 1, requests })]).unwrap());
            lab.until(lab.t + 3);
            lab.ask(34, [&place[..], &[0]].concat());
            lab.ask(24, place.clone());
            // A fish there, and one beside the hook that bites on a lure
            // said to be there.
            lab.ask(39, fish(&place));
            assert!(lab.s.wildlife.fish.iter().all(|f| f.position()[0].abs() < 1e6));
            lab.ask(39, fish(&near));
            lab.until(lab.t + 2);
            let bites = lab.s.wildlife.fish.iter().map(|f| f.id).max().expect("the fish beside the hook");
            lab.ask(109, [&words(&[angler, float, hook])[..], &place].concat());
            let turn: Vec<u8> = (0..16).flat_map(|k| if k % 5 == 0 { 1.0f32 } else { 0.0 }.to_le_bytes()).collect();
            lab.ask(110, [&words(&[angler, float, hook, bites, 0])[..], &turn].concat());
            lab.until(lab.t + 5);
            // A cast that way.
            for (state, along) in [(1u32, 0.5f32), (2, far as f32)] {
                lab.ask(108, [&words(&[state])[..], &along.to_le_bytes(), &along.to_le_bytes(), &along.to_le_bytes()].concat());
                lab.until(lab.t + 62);
            }
            // A flare and a piece of coal.
            lab.ask(87, [&place[..], &[0; 26]].concat());
            lab.ask(96, [&place[..], &[0; 16]].concat());
            lab.until(lab.t + 5);
            let there = lab.s.peers[0].character.iter().chain(&lab.s.loose).map(|o| o.position()).chain(lab.s.wildlife.fish.iter().map(|f| f.position()));
            for at in there {
                assert!(at.iter().all(|v| v.abs() < 1e6), "{far}: {at:?}");
            }
        });
    }
}

/// Lures are only of characters there are, one of each: every one asked for
/// made the list longer, and each looked through all of it.
#[test]
fn a_flood_of_lures_is_one_for_each_character() {
    let (mut s, cfg) = two_in_the_world();
    s.set_physics(None);
    let own = s.peers.iter().map(|p| p.character.as_ref().unwrap().id as u32).collect::<Vec<_>>();
    let lure = |character: u32, k: u32| {
        let mut body: Vec<u8> = [character, 1_000_000 + 2 * k, 1_000_001 + 2 * k].iter().flat_map(|w| w.to_le_bytes()).collect();
        body.extend([0; 24]);
        Request::Other { type_id: 109, body }
    };
    let many: Vec<_> = (0..30_000).map(|k| lure(5_000_000 + k, k)).collect();
    tick(&mut s, &cfg, 2, 43, &[request(2, many)]);
    assert!(s.fish_lures.is_empty());
    // One takes the other's by its float and the other has a new one.
    let steal = (0..1000).flat_map(|k| [lure(own[0], 2 * k), lure(own[1], 2 * k), lure(own[0], 2 * k + 1), lure(own[1], 2 * k + 1)]);
    tick(&mut s, &cfg, 2, 43, &[request(2, steal.collect())]);
    assert!((1..=2).contains(&s.fish_lures.len()), "{}", s.fish_lures.len());
}
