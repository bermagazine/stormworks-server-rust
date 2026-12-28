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
fn packs(parts: &[(&str, &str, &str)]) -> Vec<u8> {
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
