//! What one player may ask of the server at the others' cost: a document of
//! hundreds of vehicles, places and speeds that are no numbers.

use super::*;
use sw_core::space::{with_backend, Backend};

/// A document of single blocks a metre apart, each a body that nothing joins
/// to the others.
fn loose(count: usize) -> String {
    let body = |i: usize| {
        let (x, z) = (i % 40 * 4, i / 40 * 4);
        format!("<body unique_id=\"{}\"><components><c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" z=\"{z}\"/></o></c></components></body>", i + 1)
    };
    let bodies: String = (0..count).map(body).collect();
    format!("<?xml version=\"1.0\" encoding=\"UTF-8\"?><vehicle data_version=\"3\" bodies_id=\"{count}\"><authors/><bodies>{bodies}</bodies><logic_node_links/></vehicle>")
}

fn spawn_loose(count: usize) -> (Sessions, ServerConfig, Vec<u32>) {
    let (mut s, cfg) = two_in_the_world();
    s.set_definitions(definitions());
    s.set_physics(None);
    let at = s.peers[0].character.as_ref().unwrap().position();
    let cut = Definition::cut(&loose(count), Some(&mut definitions())).unwrap();
    assert_eq!(cut.len(), count);
    let ids = s.spawn_vehicles("loose", cut, Transform { pos: [at[0] + 10.0, at[1] + 10.0, at[2]], ..Transform::default() }).unwrap();
    (s, cfg, ids)
}

/// Does this within a tick; which vehicles the other player is then told to
/// take away.
fn taken_away(s: &mut Sessions, act: impl FnOnce(&mut Sessions)) -> Vec<u32> {
    s.begin_tick((u64::from(s.network_tick()) + 1) * 16, 16);
    act(s);
    let out = s.end_tick();
    let updates = out.iter().filter(|o| o.peer_id == 2).flat_map(|o| &o.messages);
    let items = updates.filter_map(|m| if let Message::Update(Update { events: Pool::Items(items), .. }) = m { Some(items) } else { None });
    items.flatten().filter(|i| i.type_id == 44).map(|i| u32::from_le_bytes(i.body[..4].try_into().unwrap())).collect()
}

fn loaded(s: &Sessions) -> usize {
    s.world.as_ref().unwrap().spawned().len()
}

fn indexed(s: &Sessions) -> usize {
    s.physics.as_ref().unwrap().indexed
}

/// The vehicles of a document of 900 loose bodies are loaded some in each
/// tick, and go all at once. What is known of all the bodies there are was
/// made anew for each that came or went: 400 000 steps to load them.
#[test]
fn hundreds_of_loose_bodies_come_and_go_without_holding_up_a_tick() {
    with_backend(Backend::Bullet, || {
        let (mut s, cfg, ids) = spawn_loose(900);
        assert_eq!((loaded(&s), s.world.as_ref().unwrap().unloaded().len()), (0, 900));
        let (mut before, mut most) = (0, 0);
        for _ in 0..70 {
            tick(&mut s, &cfg, 1, 42, &[]);
            most = most.max(loaded(&s) - before);
            before = loaded(&s);
        }
        assert_eq!(before, 900);
        assert!((1..=256).contains(&most), "{most} in one tick");
        assert!(indexed(&s) <= 2 * 900, "{} steps to load them", indexed(&s));
        // In the order of the document.
        let there: Vec<u32> = s.world.as_ref().unwrap().spawned().iter().map(|v| v.id).collect();
        assert_eq!(there, ids);

        let steps = indexed(&s);
        assert_eq!(taken_away(&mut s, |s| assert_eq!(s.despawn_group(ids[450]), ids)), ids);
        assert!(indexed(&s) - steps <= 900, "{} steps to take them out", indexed(&s) - steps);
        assert_eq!(s.world.as_ref().unwrap().records().count(), 0);
        assert!(ids.iter().all(|id| s.physics.as_ref().unwrap().vehicle_box(*id).is_none()));
    });
}

/// Let go all at once they are as when each is let go by itself.
#[test]
fn many_vehicles_let_go_at_once_are_kept_as_one_by_one() {
    with_backend(Backend::Bullet, || {
        let run = |at_once: usize| {
            let (mut s, cfg, ids) = spawn_loose(120);
            for _ in 0..90 {
                tick(&mut s, &cfg, 1, 42, &[]);
            }
            assert_eq!(loaded(&s), 120);
            s.take_log();
            let told = taken_away(&mut s, |s| ids.chunks(at_once).for_each(|some| s.let_vehicles_go(some, true)));
            assert_eq!(told, ids);
            assert_eq!(loaded(&s), 0);
            let kept: Vec<String> = s.world.as_ref().unwrap().unloaded().iter().map(|v| format!("{} {:?} {:?} {:?}", v.id, v.frame(), v.streamed.saved, v.poses)).collect();
            let bare = kept.iter().find(|k| !k.contains("Piece {"));
            assert!(bare.is_none(), "{bare:?}");
            let log = texts(&mut s);
            // And they come back.
            for _ in 0..70 {
                tick(&mut s, &cfg, 1, 42, &[]);
            }
            assert_eq!(loaded(&s), 120);
            (kept, log)
        };
        assert_eq!(run(120), run(1));
    });
}

/// A projectile, a flare, coal, a fish or a vehicle that is nowhere, or whose
/// speed is no number, is neither made nor passed on to the others.
#[test]
fn what_is_nowhere_is_not_passed_on() {
    with_backend(Backend::Bullet, || {
        let (mut s, cfg) = two_in_the_world();
        s.set_definitions(definitions());
        s.set_physics(None);
        let words = |v: &[f32]| v.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
        let shot = |place: [f64; 3], speed: [f32; 3]| {
            let place: Vec<u8> = place.iter().flat_map(|v| v.to_le_bytes()).collect();
            [&[4, 0, 0, 0, 4, 0, 0, 0][..], &place, &words(&speed), &words(&[0.0, 0.0, 1.0, 1.0]), &u32::MAX.to_le_bytes()].concat()
        };
        let told = |s: &mut Sessions, type_id: u32, body: Vec<u8>, event: u32| {
            let out = tick(s, &cfg, 1, 42, &[request(1, vec![Request::Other { type_id, body }])]);
            items_to(&out, 2).iter().filter(|i| i.type_id == event).count()
        };
        assert_eq!(told(&mut s, 94, shot([2.0, 30.0, 4.0], [0.0, 0.0, 100.0]), 156), 1);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1e14, 1e30] {
            assert_eq!(told(&mut s, 94, shot([2.0, 30.0, 4.0], [1.0, bad, 1.0]), 156), 0, "a speed of {bad}");
            assert_eq!(told(&mut s, 94, shot([2.0, f64::from(bad), 4.0], [0.0; 3]), 156), 0, "a place of {bad}");
            let ray = [[2.0, 30.0, 4.0], [f64::from(bad), 1.0, 4.0]].iter().flatten().flat_map(|v| v.to_le_bytes()).chain(100.0f32.to_le_bytes()).collect();
            told(&mut s, 99, ray, 52);
        }
        let coal = |speed: f32| [&[0; 24][..], &words(&[speed; 3]), &[0; 4]].concat();
        assert_eq!(told(&mut s, 96, coal(1.0), 77), 1);
        assert_eq!(told(&mut s, 96, coal(f32::NAN), 77) + told(&mut s, 96, coal(1e30), 77), 0);
        let fish = |scale: f32| [&[3, 0, 0, 0, 0, 0, 0, 0][..], &[0; 24], &words(&[0.0, 0.0, 1.0, scale])].concat();
        assert_eq!(told(&mut s, 39, fish(1.0), 104), 1);
        assert_eq!(told(&mut s, 39, fish(1e30), 104), 0);
        for (pos, rot) in [([f64::NAN, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]), ([1e300, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]), ([0.0; 3], [f32::NAN, 0.0, 0.0, 1.0]), ([0.0; 3], [0.0; 4])] {
            let spawn = sw_proto::RequestSpawnVehicle { blob_90: sw_proto::pack::pack(&raft()), str_c0: b"Raft".to_vec(), transform: Transform { pos, rot }, ..Default::default() };
            tick(&mut s, &cfg, 1, 42, &[Message::RequestSpawnVehicle(spawn)]);
            assert_eq!(s.world.as_ref().unwrap().records().count(), 0, "at {pos:?}, turned {rot:?}");
        }
    });
}
