//! Tests of what the living have to do with one another, with seats and
//! with being let go of: the scenes of [`super::lab`].

use super::lab::{Lab, HERE};
use super::*;
use crate::character as ch;
use crate::handshake::tests::AnyTicket;
use crate::physics::CharacterPlace;
use crate::seat::SeatPlace;
use sw_core::space::{with_backend, Backend};
use sw_core::vitals::Blow;
use sw_proto::object::{Item, SceneAttachment, VehicleAttachment, Vitals};

fn word(item: &PoolItem, at: usize) -> u32 {
    u32::from_le_bytes(item.body[at..at + 4].try_into().unwrap())
}

fn words(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}

fn vitals(lab: &mut Lab, id: u32) -> &mut Vitals {
    match lab.s.loose_mut(id).map(|o| &mut o.body) {
        Some(Body::Character { vitals, .. } | Body::Creature { vitals, .. }) => vitals,
        other => panic!("{id}: {other:?}"),
    }
}

fn blow(amount: f32) -> Blow {
    Blow { amount, head: false, explosive: false, fire: false }
}

impl Lab {
    pub(super) fn arid(mut self) -> Lab {
        self.s.addons.as_mut().unwrap().with_arid_dlc();
        self
    }

    fn physics(&self) -> &crate::physics::Physics {
        self.s.physics.as_ref().unwrap()
    }

    /// Whether somebody stands: no ragdoll.
    fn stands(&self, id: u32) -> bool {
        self.physics().ragdoll_centres(id).is_empty()
    }

    /// The seat of a vehicle that `wanted` picks.
    fn seat(&self, vehicle: u32, wanted: impl Fn(&sw_core::logic::Logic, u32) -> bool) -> SeatPlace {
        let v = self.s.world.as_ref().unwrap().spawned().iter().find(|v| v.id == vehicle).unwrap();
        let logic = v.logic.as_ref().unwrap();
        let places = v.definition.component_plans.iter().enumerate().flat_map(|(body, plans)| plans.iter().map(move |p| (body as u32, p.position)));
        let (body, voxel) = places.into_iter().find(|(body, at)| logic.seat_at(*body, *at).is_some_and(|seat| wanted(logic, seat))).expect("such a seat");
        SeatPlace { vehicle, body, voxel }
    }

    fn sit(&mut self, id: u32, p: SeatPlace) {
        let body = words(&[id, p.vehicle, p.body, p.voxel[0] as u32, p.voxel[1] as u32, p.voxel[2] as u32]);
        self.s.seat_request(crate::seat::ATTACH_TO_SEAT, Some(id), &body);
    }
}

/// What the first second does to somebody new is nothing, then or later
/// (0x140634760, LABEL_274), and his health is no news either.
#[test]
fn the_first_second_does_no_harm() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', at(1.5, 0.5, 0)) end if t == 30 then server.setCharacterData(one, 70, true, false) end end";
        let Some(mut lab) = Lab::new(script, &[]) else { return };
        lab.until(20);
        let one = lab.id("one");
        lab.s.npc_struck(one, blow(50.0));
        lab.until(50);
        let heard = lab.hear(90, &[103]);
        assert!(heard.iter().all(|(_, i)| word(i, 0) != one), "{heard:?}");
        assert_eq!(lab.vitals(one).health, 70.0);
        lab.s.npc_struck(one, blow(50.0));
        lab.until(92);
        assert_eq!(lab.vitals(one).health, 20.0);
    });
}

/// The oxygen and the temperature of the NPCs are told in turn: one count
/// goes down by each of them (0x140630780).
#[test]
fn how_npcs_breathe_is_told_of_one_at_a_time() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('a', at(1.5, 0.5, 0)) man('b', at(3, 0.5, 0)) man('c', at(3, 0.5, 2)) end end";
        let Some(mut lab) = Lab::new(script, &[]) else { return };
        lab.until(100);
        for name in ["a", "b", "c"] {
            let id = lab.id(name);
            vitals(&mut lab, id).oxygen = 1.0;
        }
        let heard: Vec<(i32, u32)> = lab.hear(170, &[103]).iter().map(|(t, i)| (*t, word(i, 0))).collect();
        println!("{heard:?}");
        let ids: std::collections::HashSet<u32> = heard.iter().map(|h| h.1).collect();
        let ticks: std::collections::HashSet<i32> = heard.iter().map(|h| h.0).collect();
        assert_eq!((ids.len(), ticks.len()), (3, heard.len()));
    });
}

/// Only a player leaves crumbs, and only a `char_type` of 1 walks after its
/// leader (0x140630780).
#[test]
fn an_npc_that_leads_leaves_no_crumbs_and_the_other_kind_does_not_follow() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('a', at(4, 0.4, -7)) man('b', at(4, 0.4, -5)) man('c', at(5.5, 0.4, -7)) man('d', at(5.5, 0.4, -5)) end end";
        let Some(mut lab) = Lab::new(script, &[]) else { return };
        lab.until(100);
        let [a, b, c, d] = ["a", "b", "c", "d"].map(|n| lab.id(n));
        if let Body::Character { character, .. } = &mut lab.s.loose_mut(d).unwrap().body {
            character.char_type = 2;
        }
        let physics = lab.s.physics.as_mut().unwrap();
        physics.follow(a, c);
        physics.follow(b, d);
        let was = [c, d].map(|id| lab.at(id));
        for id in [a, b] {
            let at = lab.object(id).position();
            lab.s.npc_put(id, [at[0] + 5.0, at[1], at[2]]);
        }
        let mut crumbs = 0;
        for t in 101..220 {
            lab.until(t);
            crumbs += lab.physics().crumbs(c) + lab.physics().crumbs(d);
        }
        let went = [(c, was[0]), (d, was[1])].map(|(id, was)| (lab.at(id)[0] - was[0]).hypot(lab.at(id)[2] - was[2]));
        println!("went {went:?}");
        assert_eq!(crumbs, 0);
        assert!(went[0] > 1.5 && went[1] < 0.2, "{went:?}");
    });
}

/// Whom somebody carries the water does not hold up (`+652` 4,
/// 0x14043AC90): the two lie lower than one alone.
#[test]
fn the_water_leaves_a_carried_one_alone() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', matrix.translation(0, 0, 1000)) man('two', matrix.translation(3, 0, 1000)) man('other', matrix.translation(8, 0, 1000)) end end";
        let Some(mut lab) = Lab::new(script, &[]) else { return };
        lab.until(300);
        let [one, two, other] = ["one", "two", "other"].map(|n| lab.id(n));
        assert!(lab.s.company_request(19, &words(&[one, two])));
        assert_eq!(lab.physics().carrying(one), Some(two));
        let mut lower = 0.0;
        for t in 420..720 {
            lab.until(t);
            lower += (lab.object(other).position()[1] - lab.object(one).position()[1]) / 300.0;
        }
        println!("{lower:.3} m lower");
        assert!(lower > 0.02, "{lower}");
    });
}

/// What somebody has at the end of his ten minutes falls from him as fast
/// as he moves (`sub_1406393D0`).
#[test]
fn what_falls_from_a_falling_man_falls_with_him() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', at(0, 60, 0)) server.setCharacterItem(one, 2, 15, false, 1, 0.5) end end";
        let Some(mut lab) = Lab::new(script, &[]) else { return };
        lab.until(80);
        let one = lab.id("one");
        let v = vitals(&mut lab, one);
        (v.health, v.incapacitated_ticks) = (0.0, 1);
        let before: Vec<i32> = lab.s.loose.iter().map(|o| o.id).collect();
        lab.until(82);
        let new: Vec<u32> = lab.s.loose.iter().filter(|o| !before.contains(&o.id)).map(|o| o.id as u32).collect();
        assert_eq!(new.len(), 1);
        let (_, velocity, _) = lab.physics().movable_state(new[0]).unwrap();
        println!("{velocity:?}");
        assert!(velocity[1] < -5.0, "{velocity:?}");
    });
}

/// Whoever is in the jaws of a creature is out of them when he is moved
/// away, and when the creature goes, for good or only unloaded; then he
/// stands again (`sub_1404A5D80`, `sub_1404A36B0`).
#[test]
fn whom_a_creature_holds_is_let_go_when_either_goes() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('prey', at(1.5, 0.5, 0)) for _, n in ipairs({'one', 'two', 'three'}) do\n\
            who[n] = server.spawnCreature(at(4, 0.4, -7), 40, 1) end one, two, three = who.one, who.two, who.three end end";
        let Some(mut lab) = Lab::new(script, &[]).map(Lab::arid) else { return };
        lab.until(100);
        let [prey, one, two, three] = ["prey", "one", "two", "three"].map(|n| lab.id(n));
        #[track_caller]
        fn held(lab: &Lab, by: u32) {
            let prey = lab.id("prey");
            assert_eq!((lab.stands(prey), lab.vitals(prey).attach.animal), (false, SceneAttachment { scene_object_id: by as i32, is_attached: true }));
        }
        #[track_caller]
        fn free(lab: &Lab) {
            let prey = lab.id("prey");
            assert_eq!((lab.stands(prey), lab.vitals(prey).attach.animal), (true, SceneAttachment::default()));
        }
        lab.s.creature_seizes(one, prey);
        held(&lab, one);
        assert!(lab.s.creature_mind(one).unwrap().harm.knocked);
        let at = lab.object(prey).position();
        lab.s.npc_put(prey, at);
        free(&lab);
        assert_eq!(lab.s.creature_mind(one).unwrap().holds, None);
        // Another takes him from the first.
        lab.s.creature_seizes(one, prey);
        lab.s.creature_seizes(two, prey);
        held(&lab, two);
        assert_eq!(lab.s.creature_mind(one).unwrap().holds, None);
        // It is despawned, the next only unloaded.
        lab.s.loose.retain(|o| o.id as u32 != two);
        lab.s.object_removed(two);
        free(&lab);
        lab.s.creature_seizes(three, prey);
        lab.s.let_object_go(three);
        free(&lab);
        // He is unloaded himself: his object still says who had him.
        lab.s.creature_seizes(one, prey);
        lab.s.let_object_go(prey);
        assert_eq!(lab.s.creature_mind(one).unwrap().holds, None);
        let away = lab.s.streamer.away.iter().find(|o| o.id as u32 == prey).unwrap();
        let Body::Character { vitals, .. } = &away.body else { panic!("{away:?}") };
        assert_eq!(vitals.attach.animal, SceneAttachment { scene_object_id: one as i32, is_attached: true });
    });
}

/// A player who leaves stays in the jaws he is in, as his character stays
/// in the world; taken out of it with him, he is out of them.
#[test]
fn a_player_who_leaves_is_held_until_his_character_goes() {
    with_backend(Backend::Bullet, || {
        for despawns in [false, true] {
            let Some(mut lab) = Lab::new("function act(t) if t == 0 then who.one = server.spawnCreature(at(4, 0.4, -7), 40, 1) one = who.one end end", &[]).map(Lab::arid) else { return };
            lab.until(100);
            let (one, player) = (lab.id("one"), lab.s.peers[0].character.as_ref().unwrap().id as u32);
            lab.s.creature_seizes(one, player);
            assert_eq!(lab.s.creature_mind(one).unwrap().holds, Some(player));
            lab.s.despawn_on_leave = despawns;
            assert!(lab.s.connection_closed(1, &AnyTicket, sw_net::DisconnectReason::Timeout));
            assert_eq!(lab.s.creature_mind(one).unwrap().holds, (!despawns).then_some(player));
        }
    });
}

/// Let go of by a creature somebody is put on what is under or in his
/// middle (0x140647850), 0.8 m up.
#[test]
fn the_ground_is_found_from_inside_it() {
    with_backend(Backend::Bullet, || {
        let Some(mut lab) = Lab::new("function act(t) if t == 0 then man('one', at(1.5, 0.5, 0)) end end", &[]) else { return };
        lab.until(100);
        let one = lab.id("one");
        let at = lab.object(one).position();
        let physics = lab.s.physics.as_mut().unwrap();
        physics.teleport_npc(one, [at[0], at[1] - 0.6, at[2]]);
        let up = physics.ground_at_middle(one).unwrap();
        physics.teleport_npc(one, [at[0], at[1] + 5.0, at[2]]);
        println!("{at:?} {up:?}");
        assert!((up[1] - at[1]).abs() < 0.3, "{up:?} {at:?}");
        assert_eq!(physics.ground_at_middle(one), None);
    });
}

/// Who dies puts down the creature he has in his arms, and both objects say
/// so (`sub_1404A56E0`, `sub_1404A3A60`); who carries somebody that goes
/// for good carries nobody, and has him again when he was only unloaded
/// (`sub_1406363A0`).
#[test]
fn a_carrier_who_dies_and_one_whose_load_goes_carry_nobody() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', at(1.5, 0.5, 0)) man('two', at(3, 0.5, 0)) man('load', at(3, 0.5, 2))\n\
            who.goat = server.spawnCreature(at(4, 0.4, -7), 40, 1) goat = who.goat end\n\
            if t == 220 then server.despawnObject(load, true) end end";
        let Some(mut lab) = Lab::new(script, &[]).map(Lab::arid) else { return };
        lab.until(100);
        let [one, two, load, goat] = ["one", "two", "load", "goat"].map(|n| lab.id(n));
        lab.s.company_request(19, &words(&[one, goat]));
        lab.s.company_request(19, &words(&[two, load]));
        lab.until(110);
        assert_eq!((lab.physics().creature_on(one), lab.physics().carrying(two)), (Some(goat), Some(load)));
        assert!(lab.vitals(one).attach.carrying_object.is_attached && lab.vitals(two).attach.carrying_object.is_attached);
        lab.s.npc_killed(one);
        assert_eq!(lab.physics().creature_on(one), None);
        assert_eq!(lab.vitals(one).attach.carrying_object, SceneAttachment::default());
        lab.s.let_object_go(load);
        assert!(lab.vitals(two).attach.carrying_object.is_attached);
        lab.until(200);
        assert_eq!(lab.physics().carrying(two), Some(load));
        lab.until(222);
        assert_eq!((lab.physics().creature_on(one), lab.physics().carrying(two)), (None, None));
        assert_eq!(lab.vitals(two).attach.carrying_object, SceneAttachment::default());
    });
}

/// One who lies dead is not killed again for having been away.
#[test]
fn a_dead_npc_is_killed_once() {
    with_backend(Backend::Bullet, || {
        let Some(mut lab) = Lab::new("function act(t) if t == 0 then man('one', at(1.5, 0.5, 0)) end if t == 100 then server.killCharacter(one) end end", &[]) else { return };
        // Twice here, as from the original: the vitals of the next tick
        // find the health gone (`+1020`).
        assert_eq!(lab.hear(110, &[100]).len(), 2);
        let one = lab.id("one");
        lab.s.let_object_go(one);
        // As one of a world just begun: nothing is known of it.
        lab.s.npc_kept.remove(&one);
        let heard = lab.hear(300, &[77, 100]);
        assert_eq!(heard.iter().map(|(_, i)| i.type_id).collect::<Vec<_>>(), [77]);
        assert!(lab.object(one).time_alive > 60 && !lab.stands(one));
    });
}

/// Seats: who says he has one that somebody else sits in says so no more
/// (`sub_14049D350`), one that is not there is asked for without a word;
/// what an NPC is about outlasts its orders and its being away; and a
/// player who gets up keeps what he looks through.
#[test]
fn seats_taken_missing_and_left() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1) man('helm', matrix.translation(0, 6, 1000)) man('other', matrix.translation(3, 6, 1000)) end\n\
            if t == 40 then server.setCharacterSeated(helm, boat, 'Captain') server.setCharacterData(helm, 100, true, true)\n\
            server.setAITarget(helm, matrix.translation(300, 0, 1600)) server.setAIState(helm, 1) end\n\
            if t == 100 then server.setCharacterData(helm, 100, true, false) end end";
        let Some(mut lab) = Lab::new(script, &[37]) else { return };
        lab.until(80);
        let [helm, other, boat] = ["helm", "other", "boat"].map(|n| lab.id(n));
        let taken = lab.s.seats.seat_of(helm).expect("he sits").place;
        let says = |p: SeatPlace| VehicleAttachment { vehicle_id: p.vehicle as i32, body_index: p.body as i32, voxel_position: p.voxel, is_attached: true };
        vitals(&mut lab, other).attach.vehicle_seat = says(taken);
        lab.until(82);
        assert_eq!(lab.vitals(other).attach.vehicle_seat, VehicleAttachment::default());
        assert_eq!(lab.s.seats.occupant(taken), Some(helm));

        let nowhere = SeatPlace { voxel: [99, 99, 99], ..taken };
        vitals(&mut lab, other).attach.vehicle_seat = says(nowhere);
        let lines = lab.s.log.len();
        lab.until(90);
        assert_eq!(lab.s.log.len(), lines);
        assert_eq!(lab.vitals(other).attach.vehicle_seat, says(nowhere));
        vitals(&mut lab, other).attach.vehicle_seat = VehicleAttachment::default();

        lab.until(99);
        lab.s.npc_orders.get_mut(&helm).expect("orders").loiter = [0.25, 0.5];
        lab.until(110);
        assert_eq!(lab.s.npc_orders[&helm].loiter, [0.25, 0.5]);
        lab.s.let_object_go(helm);
        assert_eq!(lab.s.npc_orders[&helm].loiter, [0.25, 0.5]);
        lab.s.object_removed(helm);
        assert!(!lab.s.npc_orders.contains_key(&helm));

        let player = lab.s.peers[0].character.as_ref().unwrap().id as u32;
        let free = lab.seat(boat, |logic, seat| logic.seat_now(seat).is_none());
        lab.sit(player, free);
        assert!(lab.s.seats.seat_of(player).is_some());
        lab.s.peers[0].scope = Some((boat, 0));
        lab.s.seat_request(crate::seat::DETACH_FROM_SEAT, Some(player), &words(&[player]));
        assert!(lab.s.seats.seat_of(player).is_none());
        assert_eq!(lab.s.peers[0].scope, Some((boat, 0)));
        lab.s.let_go_of_all(player);
        assert_eq!(lab.s.peers[0].scope, None);
    });
}

/// One set against a team who sits where nothing is steered puts his gun
/// away (0x14060D2D0 past its seats).
#[test]
fn a_passenger_does_not_keep_his_gun_out() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1) man('guard', matrix.translation(4, 6, 1000)) man('foe', matrix.translation(0, 6, 1010))\n\
            server.setCharacterItem(guard, 1, 37, false, 30, 0) server.setCharacterData(guard, 100, false, true)\n\
            server.setAICharacterTeam(foe, 2) server.setAICharacterTargetTeam(guard, 2, true) end end";
        let Some(mut lab) = Lab::new(script, &[37]) else { return };
        lab.s.weapon_dlc_enabled = true;
        lab.configure(|cfg| cfg.ceasefire = false);
        lab.until(80);
        let (guard, boat) = (lab.id("guard"), lab.id("boat"));
        let active = |lab: &Lab| match &lab.object(guard).body {
            Body::Character { character, .. } => character.inventory.active_item_index,
            _ => unreachable!(),
        };
        if let Some(npc) = lab.s.npc_object(guard) {
            ch::set_active(npc, 1);
        }
        let place = lab.seat(boat, |logic, seat| logic.seat_now(seat).is_none());
        lab.sit(guard, place);
        assert!(lab.s.seats.seat_of(guard).is_some());
        lab.until(90);
        assert_eq!(active(&lab), 0);
    });
}

/// Without the space DLC nobody stays over 20 km (0x140613750).
#[test]
fn nobody_stays_over_20_km() {
    with_backend(Backend::Bullet, || {
        let Some(mut lab) = Lab::new("function act(t) if t == 0 then man('one', at(1.5, 0.5, 0)) end end", &[]) else { return };
        lab.until(100);
        let one = lab.id("one");
        let high = [HERE[0], 20_700.0, HERE[2]];
        lab.s.space_dlc = true;
        lab.s.npc_put(one, high);
        lab.s.npc_pass(1);
        assert_eq!(lab.physics().character_position(one), Some(high));
        lab.s.space_dlc = false;
        lab.s.npc_pass(2);
        let low = [HERE[0], 19_700.0, HERE[2]];
        assert_eq!((lab.physics().character_position(one), lab.object(one).position()), (Some(low), low));
    });
}

/// What shines on people and creatures (`sub_140277D50`): the desert of the
/// arid DLC, a fuel rod, and outside of a compartment a contaminated place.
#[test]
fn the_desert_a_rod_and_a_spill_shine() {
    with_backend(Backend::Bullet, || {
        let Some(mut lab) = Lab::new("function act(t) end", &[]) else { return };
        let at = |far: f64| [-15978.5 + far, 10.0, -25631.5];
        let room = Some(((7, 0), 0.5));
        lab.until(2);
        assert_eq!(lab.s.radiation_at(at(0.0), room), 0.5);
        lab.s.arid_dlc = true;
        lab.until(3);
        assert_eq!([0.0, 100.0, 200.0].map(|far| lab.s.radiation_at(at(far), None)), [3.0, 1.5, 0.0]);
        assert_eq!(lab.s.radiation_at(at(100.0), room), 2.0);
        lab.s.contamination = vec![sw_core::hazards::Contamination { at: HERE, radius: 200.0, amount: 2.0 }];
        assert_eq!([None, room].map(|room| lab.s.radiation_at([HERE[0] + 100.0, HERE[1], HERE[2]], room)), [1.0, 0.5]);
        let rod = sw_core::hazards::Source { at: HERE, strength: 2.0, room: Some((7, 0)), loose: false };
        lab.s.physics.as_mut().unwrap().board_mut().hazards.sources.push(rod);
        assert_eq!(lab.s.radiation_at([HERE[0] + 10.0, HERE[1], HERE[2]], room), 0.5 + 1.0);
    });
}

/// A place that is no number moves nothing.
#[test]
fn nothing_is_put_at_a_place_that_is_no_number() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then who.goat = server.spawnCreature(at(4, 0.4, -7), 40, 1) goat = who.goat end\n\
            if t == 60 then server.setObjectPos(goat, matrix.translation(0 / 0, 0, 0)) end end";
        let Some(mut lab) = Lab::new(script, &[]).map(Lab::arid) else { return };
        let heard = lab.hear(90, &[86]);
        assert!(heard.is_empty(), "{heard:?}");
        let at = lab.at(lab.id("goat"));
        assert!(at.iter().all(|v| v.abs() < 20.0), "{at:?}");
    });
}

/// Where the server is not to be held up somebody comes when the ground
/// under him is made, not before.
#[test]
fn who_comes_near_waits_for_the_ground() {
    with_backend(Backend::Bullet, || {
        let at = [HERE[0] + 1000.0, HERE[1] + 1.0, HERE[2]];
        let script = format!("function act(t) if t == 0 then man('one', matrix.translation({}, {}, {})) end end", at[0], at[1], at[2]);
        let Some(mut lab) = Lab::new(&script, &[]) else { return };
        // The same island once more, a tile further.
        let rom = Lab::rom();
        let tile = Event::InitTile { x: 1, y: 0, name: b"data/tiles/island12.xml".to_vec(), flag: false };
        crate::world::tests::add_recorded(lab.s.world.as_mut().unwrap(), tile.to_item().unwrap());
        lab.s.set_game(rom.as_deref(), false, 30);
        lab.s.set_physics(rom);
        lab.s.patient = true;
        lab.s.physics.as_mut().unwrap().hold_ground(true);
        lab.until(0);
        let one = lab.id("one");
        let came = |lab: &Lab| lab.s.loose.iter().any(|o| o.id as u32 == one);
        // He is loaded by tick 30 or so, and waits 120 more at most.
        lab.until(100);
        assert!(!came(&lab), "he came before the ground");
        lab.s.physics.as_mut().unwrap().hold_ground(false);
        lab.s.physics.as_ref().unwrap().wait_for_ground();
        lab.until(105);
        assert!(came(&lab) && lab.s.physics.as_mut().unwrap().ground_ready(at));
        lab.until(lab.t + 60);
        assert!((lab.object(one).position()[1] - at[1]).abs() < 1.5, "{:?}", lab.object(one).position());
    });
}

/// The shell of an explosion pushes creatures as it does people and loose
/// things (0x1404F2320), when it is there.
#[test]
fn a_blast_pushes_a_creature() {
    with_backend(Backend::Bullet, || {
        let Some(lab) = Lab::new("function act(t) if t == 0 then who.dog = server.spawnCreature(at(4, 1, 8), 18, 1) dog = who.dog end end", &[]) else { return };
        let mut lab = lab.arid();
        lab.until(100);
        let dog = lab.id("dog");
        let from = lab.object(dog).position();
        lab.s.explode([from[0] + 40.0, from[1], from[2]], 0.1, 0.1);
        let speed = |lab: &Lab| -> f32 {
            let physics = lab.physics();
            physics.animal_frame(physics.creatures.of(dog).unwrap().bodies.trunk).unwrap().velocity[0]
        };
        lab.until(105);
        assert!(speed(&lab).abs() < 0.5, "{}", speed(&lab));
        // 40 m take the shell eight ticks.
        let mut least = 0.0f32;
        for t in 106..115 {
            lab.until(t);
            least = least.min(speed(&lab));
        }
        println!("{least}");
        assert!(least < -0.5, "{least}");
    });
}

/// The animals of the sea come with its tiles (`sub_1404D0840`): sharks and
/// a rare megalodon where there is no island, whales beyond the 64th row,
/// krakens where it is deep; none without their settings.
#[test]
fn the_seas_tiles_bring_their_animals() {
    let Some(mut lab) = Lab::new("function act(t) end", &[]) else { return };
    let tiles: Vec<(i32, i32)> = (0..60).flat_map(|x| (40..90).map(move |y| (x, y))).collect();
    lab.configure(|cfg| (cfg.sharks, cfg.megalodon) = (false, false));
    let seed = lab.s.host_seed;
    lab.s.streamer.away = Default::default();
    lab.s.sea_life(&tiles);
    assert!(lab.s.streamer.away.is_empty() && lab.s.host_seed == seed);
    lab.configure(|cfg| (cfg.sharks, cfg.megalodon) = (true, true));
    lab.s.sea_life(&tiles);
    let mut count = [0; 5];
    for o in lab.s.streamer.away.iter() {
        let Body::Animal { animal_type, vitals, .. } = &o.body else { panic!("{o:?}") };
        let (kind, at) = (*animal_type as usize, o.position());
        count[if kind == 0 && vitals.max_health > 20_000.0 { 3 } else { kind }] += 1;
        let depth = match kind {
            0 if vitals.max_health > 20_000.0 => -50.0,
            0 => -10.0,
            1 => -50.0,
            _ => -100.0,
        };
        assert!(at[1] == depth && (kind != 1 || at[2] > 64_500.0), "{kind} {at:?}");
    }
    println!("{count:?}");
    // 3000 tiles: 50 sharks, 1500 / 8 packs of whales, 3 megalodons and
    // 15 krakens are to be looked for.
    assert!((20..100).contains(&count[0]) && (300..650).contains(&count[1]) && count[3] < 10 && (4..32).contains(&count[4]), "{count:?}");
}

fn in_world(lab: &Lab, place: CharacterPlace) -> [f64; 3] {
    lab.physics().place_in_world(lab.s.world.as_ref().unwrap().spawned(), place).unwrap()
}

/// The lowest dry place inside a vehicle with a cell of the same
/// compartment over and under it, and that compartment.
fn hold(lab: &Lab, vehicle: u32) -> (CharacterPlace, usize) {
    let vehicles = lab.s.world.as_ref().unwrap().spawned();
    let v = vehicles.iter().find(|v| v.id == vehicle).unwrap();
    let logic = v.logic.as_ref().unwrap();
    let mut lowest: Option<(f64, CharacterPlace, usize)> = None;
    for (n, c) in logic.drive().fluids.compartments.iter().enumerate().filter(|(_, c)| c.v.liquid() <= 0.0) {
        let centre = v.definition.centres[c.body as usize];
        for cell in (c.low[0]..=c.high[0]).flat_map(|x| (c.low[1]..=c.high[1]).flat_map(move |y| (c.low[2]..=c.high[2]).map(move |z| [x, y, z]))) {
            let at = cell.map(|k| f64::from(k) * 0.25);
            if [-0.25, 0.0, 0.25].iter().any(|up| logic.compartment_at(c.body, [at[0], at[1] + up, at[2]]) != Some(n)) {
                continue;
            }
            let place = CharacterPlace { position: [0, 1, 2].map(|k| at[k] - f64::from(centre[k])), vehicle, body: c.body };
            let y = in_world(lab, place)[1];
            if lowest.is_none_or(|l| y < l.0) {
                lowest = Some((y, place, n));
            }
        }
    }
    let (_, place, n) = lowest.expect("a dry compartment");
    (place, n)
}

/// Who is dry in a hull below the waterline is not in the sea
/// (`sub_1403F3700`), a player neither: no shark goes for him.
#[test]
fn a_dry_hold_is_not_the_sea() {
    with_backend(Backend::Bullet, || {
        let Some(mut lab) = Lab::new("function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1) end end", &[37]) else { return };
        lab.until(200);
        let lowest = in_world(&lab, hold(&lab, lab.id("boat")).0);
        assert!(lowest[1] < f64::from(lab.physics().water_height(lowest[0], lowest[2])));
        let player = lab.s.peers[0].character.as_ref().unwrap().id as u32;
        let wet = |lab: &mut Lab, head: [f64; 3]| {
            // Its head is 0.7 m over its middle.
            lab.s.physics.as_mut().unwrap().teleport_character(player, [head[0], head[1] - 0.7, head[2]]);
            lab.step();
            lab.physics().wetness(player).unwrap().0
        };
        assert_eq!(wet(&mut lab, lowest), 0.0);
        assert!(wet(&mut lab, [lowest[0] + 40.0, lowest[1], lowest[2]]) > 0.0);
    });
}

/// A seat of `seat_pose` 7 fills the space suit of who sits in it with the
/// oxygen it has, a hundredth a tick (0x140634760); another seat does not.
#[test]
fn a_space_seat_fills_a_suit() {
    with_backend(Backend::Bullet, || {
        for (pose, gains) in [(7, true), (1, false)] {
            let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1) man('one', matrix.translation(0, 6, 1000)) end end";
            let Some(mut lab) = Lab::new(script, &[37]) else { return };
            lab.until(200);
            let (boat, one) = (lab.id("boat"), lab.id("one"));
            let place = lab.seat(boat, |_, _| true);
            let v = lab.s.world.as_ref().unwrap().spawned().iter().find(|v| v.id == boat).unwrap();
            let seat = v.logic.as_ref().unwrap().seat_at(place.body, place.voxel).unwrap();
            let name = v.definition.component_plans[place.body as usize].iter().find(|p| p.position == place.voxel).unwrap().definition.clone();
            let catalog = lab.s.catalog.as_mut().unwrap();
            let mut chair = (*catalog.get(&name).unwrap()).clone();
            chair.seat_pose = pose;
            catalog.insert(&name, chair);
            lab.sit(one, place);
            if let Body::Character { character, .. } = &mut lab.s.loose_mut(one).unwrap().body {
                character.inventory.items[ch::OUTFIT_SLOT as usize - 1] = Item { item: 79, oxygen: 50.0, ..Item::EMPTY };
            }
            let v = lab.s.world.as_mut().unwrap().spawned_mut().iter_mut().find(|v| v.id == boat).unwrap();
            let air = &mut v.logic.as_mut().unwrap().drive_mut().seats[seat as usize].air;
            (air.vol[sw_core::fluid::OXYGEN], air.total) = (0.001, 0.001);
            lab.until(202);
            let Body::Character { character, .. } = &lab.object(one).body else { panic!() };
            let gained = character.inventory.items[ch::OUTFIT_SLOT as usize - 1].oxygen - 50.0;
            assert!((gained - if gains { 0.02 } else { 0.0 }).abs() < 1e-4, "{pose}: {gained}");
        }
    });
}

/// Every 301 ticks who is in a compartment breathes of its oxygen
/// (0x140634760).
#[test]
fn who_is_in_a_compartment_breathes_its_air() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1) end\n\
            if t == 150 then man('one', matrix.translation(20, 1, 1000)) end end";
        let Some(mut lab) = Lab::new(script, &[37]) else { return };
        lab.until(230);
        let (boat, one) = (lab.id("boat"), lab.id("one"));
        let (place, n) = hold(&lab, boat);
        let air = |lab: &Lab| {
            let v = lab.s.world.as_ref().unwrap().spawned().iter().find(|v| v.id == boat).unwrap();
            let c = &v.logic.as_ref().unwrap().drive().fluids.compartments[n].v;
            (c.vol[sw_core::fluid::OXYGEN], c.vol[sw_core::fluid::CO2])
        };
        let mut breaths = Vec::new();
        for _ in 0..620 {
            let at = in_world(&lab, place);
            lab.s.physics.as_mut().unwrap().teleport_npc(one, [at[0], at[1] - 0.7, at[2]]);
            let before = air(&lab);
            lab.step();
            let after = air(&lab);
            if after.1 - before.1 > 0.0001 {
                breaths.push((lab.t, before.0 - after.0, after.1 - before.1));
            }
        }
        println!("{breaths:?}");
        assert_eq!(breaths.len(), 2);
        assert_eq!(breaths[1].0 - breaths[0].0, 301);
        assert!(breaths.iter().all(|b| (b.1 - 0.000_35).abs() < 0.000_05 && (b.2 - 0.000_35).abs() < 0.000_05));
    });
}

/// A creature in a dry hold below the waterline is dry and breathes the
/// air there, as an NPC (0x140473A00, 0x140631D90), and a shark is in no
/// sea there either (0x14044D6A0).
#[test]
fn a_creature_in_a_hold_breathes_its_air() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1) end\n\
            if t == 150 then who.goat = server.spawnCreature(matrix.translation(20, 1, 1000), 40, 0.5) goat = who.goat end end";
        let Some(lab) = Lab::new(script, &[37]) else { return };
        let mut lab = lab.arid();
        lab.until(230);
        let (boat, goat) = (lab.id("boat"), lab.id("goat"));
        let (place, n) = hold(&lab, boat);
        let carbon = |lab: &Lab| {
            let v = lab.s.world.as_ref().unwrap().spawned().iter().find(|v| v.id == boat).unwrap();
            v.logic.as_ref().unwrap().drive().fluids.compartments[n].v.vol[sw_core::fluid::CO2]
        };
        let mut breaths = Vec::new();
        let mut wet: f32 = 0.0;
        for _ in 0..620 {
            let at = in_world(&lab, place);
            let mut there = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
            there[12..15].copy_from_slice(&at);
            lab.s.physics.as_mut().unwrap().put_creature(goat, &there);
            let before = carbon(&lab);
            lab.step();
            wet = wet.max(lab.physics().creatures.of(goat).unwrap().creature.wet);
            if carbon(&lab) - before > 0.0001 {
                breaths.push(lab.t);
            }
        }
        assert_eq!((wet, breaths.len()), (0.0, 2), "{breaths:?}");
        assert_eq!(breaths[1] - breaths[0], 301);
        // Beside the boat it is in the sea.
        let at = in_world(&lab, place);
        let mut there = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        there[12..15].copy_from_slice(&[at[0] + 40.0, at[1], at[2]]);
        lab.s.physics.as_mut().unwrap().put_creature(goat, &there);
        lab.step();
        assert!(lab.physics().creatures.of(goat).unwrap().creature.wet > 0.0);
    });
}

/// `setSeated` puts a dog in a seat, a goat not (0x140606180); there it goes
/// where the vehicle goes, its object and the addons say so, nobody else
/// gets the seat, and let out it stands over it (0x1404A1500,
/// 0x1404A2290).
#[test]
fn a_dog_rides_in_a_seat() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1)\n\
            who.goat = server.spawnCreature(matrix.translation(0, 8, 1001), 40, 1) who.dog = server.spawnCreature(matrix.translation(0, 8, 1000), 18, 1) goat, dog = who.goat, who.dog end\n\
            local s = t >= 100 and server.getVehicleComponents(boat).components.seats[1].pos\n\
            if t == 100 then server.setSeated(goat, boat, s.x, s.y, s.z) end if t == 110 then server.setSeated(dog, boat, s.x, s.y, s.z) end end\n\
            function onCreatureSit(id, v) server.announce('x', 'sits ' .. id .. ' ' .. v) end function onCreatureUnsit(id, v) server.announce('x', 'up ' .. id .. ' ' .. v) end";
        let Some(lab) = Lab::new(script, &[37]) else { return };
        let mut lab = lab.arid();
        lab.until(105);
        let (boat, goat, dog) = (lab.id("boat"), lab.id("goat"), lab.id("dog"));
        assert!(lab.s.seats.seat_of(goat).is_none());
        let mut said = Vec::new();
        while lab.t < 115 {
            lab.step();
            said.extend(lab.said());
        }
        assert_eq!(said, [format!("sits {dog} {boat}")]);
        let place = lab.s.seats.seat_of(dog).expect("it sits").place;
        let says = |lab: &Lab| match &lab.object(dog).body {
            Body::Creature { vitals, .. } => vitals.attach.vehicle_seat,
            _ => unreachable!(),
        };
        assert_eq!(says(&lab), VehicleAttachment { vehicle_id: boat as i32, body_index: place.body as i32, voxel_position: place.voxel, is_attached: true });
        // Fast to the boat, however that moves.
        let here = |lab: &Lab| {
            let centre = lab.s.world.as_ref().unwrap().spawned().iter().find(|v| v.id == boat).unwrap().definition.centres[place.body as usize];
            in_world(lab, CharacterPlace { position: [0, 1, 2].map(|k| f64::from(place.voxel[k] as f32 * 0.25 - centre[k])), vehicle: boat, body: place.body })
        };
        lab.until(150);
        let off = |lab: &Lab| {
            let (a, b) = (here(lab), lab.object(dog).position());
            [0, 1, 2].map(|k| b[k] - a[k])
        };
        let far = |d: [f64; 3]| (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        println!("{:?} {:?}", off(&lab), here(&lab));
        assert!(far(off(&lab)) < 1.5, "{:?}", off(&lab));
        let (sat, vitals) = (far(off(&lab)), lab.vitals(dog).health);
        lab.until(300);
        assert!((far(off(&lab)) - sat).abs() < 0.05 && vitals == lab.vitals(dog).health, "{:?} {vitals}", off(&lab));
        // Taken: the goat's object does not go on saying it sits.
        lab.sit(goat, place);
        assert!(lab.s.seats.seat_of(goat).is_none() && lab.s.seats.seat_of(dog).is_some());
        // Its object says no more that it sits: it gets up without a word.
        // With the request the addons hear of it.
        let before = lab.object(dog).position();
        lab.s.seat_request(crate::seat::DETACH_FROM_SEAT, None, &words(&[dog]));
        let mut said = Vec::new();
        let up = lab.physics().creature_moves(dog).unwrap().0;
        while lab.t < 305 {
            lab.step();
            said.extend(lab.said());
        }
        assert_eq!(said, [format!("up {dog} {boat}")]);
        assert!((up[1] - before[1] - 0.125).abs() < 0.05, "{before:?} {up:?}");
        assert!(!says(&lab).is_attached && lab.s.seats.seat_of(dog).is_none() && lab.physics().creatures.of(dog).unwrap().seat.is_none());
        // Killed in it, it is out of it.
        lab.sit(dog, place);
        lab.step();
        lab.s.npc_struck(dog, blow(500.0));
        lab.s.struck(dog, 500.0);
        lab.until(310);
        assert!(lab.vitals(dog).health <= 0.0 && lab.s.seats.seat_of(dog).is_none());
    });
}

/// A flare at his feet warms who stands there by up to 40 degrees over 5 m
/// (`sub_140278100` with the smoke of `sub_14026A9D0`), and no more once it
/// is out.
#[test]
fn a_flare_warms_who_stands_by_it() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', at(3, 0.5, 9)) man('other', at(3, 0.5, 20)) end end";
        let Some(mut lab) = Lab::new(script, &[]) else { return };
        lab.until(100);
        let (one, other) = (lab.id("one"), lab.id("other"));
        let air = |lab: &Lab| [one, other].map(|id| lab.s.npc_kept[&id].1);
        let calm = air(&lab);
        let at = lab.object(one).position();
        let mut flare: Vec<u8> = [at[0] + 0.5, at[1], at[2]].iter().flat_map(|v| v.to_le_bytes()).collect();
        flare.resize(50, 0);
        lab.ask(87, flare);
        let mut most = calm;
        while lab.t < 800 {
            lab.step();
            let now = air(&lab);
            most = [0, 1].map(|k| most[k].max(now[k]));
        }
        println!("{calm:?} {most:?}");
        assert!((15.0..40.1).contains(&(most[0] - calm[0])) && (most[1] - calm[1]).abs() < 0.5, "{calm:?} {most:?}");
    });
}

/// The cells of a vehicle on fire heat who is beside it toward 400 degrees
/// (0x1403F60E0) and burn a creature there, 20 a second right in them
/// (0x140631D90).
#[test]
fn a_burning_vehicle_burns_who_is_by_it() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then who.goat = server.spawnCreature(at(3, 0.5, 0), 40, 1) goat = who.goat end end";
        let Some(lab) = Lab::new(script, &[]) else { return };
        let mut lab = lab.arid();
        lab.until(130);
        let goat = lab.id("goat");
        let at = lab.object(goat).position();
        let calm = lab.s.heat_at(at, None);
        let healthy = vitals(&mut lab, goat).health;
        let burning = |far: f64| {
            let frame = sw_core::drive::BodyFrame::new([at[0] + far, at[1], at[2]], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 100.0);
            sw_core::hazards::Burning { frame, cells: vec![[0, 0, 0]] }
        };
        lab.s.physics.as_mut().unwrap().board_mut().hazards.burning = vec![burning(2.5)];
        // 10 cells off: a fifth of the way.
        assert!((lab.s.heat_at(at, None) - calm - (400.0 - calm).min(400.0) * 0.2).abs() < 0.5);
        // Its burns are looked at every 64th tick, for all of them.
        lab.s.physics.as_mut().unwrap().board_mut().hazards.burning = vec![burning(0.0)];
        let tick = lab.s.network_tick();
        let due = (0..64).map(|k| tick + k).find(|t| (goat ^ t) & 0x3F == 0).unwrap();
        lab.s.creature_pass(due);
        assert!((healthy - vitals(&mut lab, goat).health - 20.0 * 64.0 / 60.0).abs() < 0.01, "{}", vitals(&mut lab, goat).health);
    });
}

/// A sonar's ping comes back from the host's own living things where they
/// have moved to (`sub_140326670`: by the shapes of their bodies).
#[test]
fn a_ping_comes_back_from_what_lives() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', at(4, 0.5, -6)) who.dog = server.spawnCreature(at(7, 0.5, -6), 21, 1) dog = who.dog\n\
            who.kraken = server.spawnAnimal(matrix.translation(1000, -100, 0), 4, 1) kraken = who.kraken end\n\
            if t == 30 then server.setCharacterData(one, 100, true, false) end end";
        let Some(lab) = Lab::new(script, &[]) else { return };
        let mut lab = lab.arid();
        lab.until(300);
        let places = ["one", "dog", "kraken"].map(|name| lab.object(lab.id(name)).position());
        let echoes = lab.s.physics.as_mut().unwrap().pinged();
        for at in places {
            let far = |c: [f64; 3]| (0..3).map(|k| (c[k] - at[k]).powi(2)).sum::<f64>().sqrt();
            assert!(echoes.iter().any(|t| t.vehicle == 0 && t.mass > 0.0 && far(t.centre) < 0.3), "{at:?}");
        }
        assert!(echoes.iter().filter(|t| (0..3).map(|k| (t.centre[k] - places[2][k]).powi(2)).sum::<f64>().sqrt() < 90.0).count() >= 58);
    });
}

/// A dead creature falls apart into its model's bodies, which fall, and it
/// is where the first of them is (`sub_1404317B0`, 0x14046C410); picked up
/// it is one again, put down it falls apart anew, and one that is revived
/// stands on its legs.
#[test]
fn a_dead_creature_is_a_ragdoll() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', at(12, 0.5, -6)) who.dog = server.spawnCreature(at(9, 0.5, -6), 21, 1) dog = who.dog end\n\
            if t == 100 then server.killCharacter(dog) end if t == 400 then server.reviveCharacter(dog) end end";
        let Some(lab) = Lab::new(script, &[]) else { return };
        let mut lab = lab.arid();
        lab.until(99);
        let (one, dog) = (lab.id("one"), lab.id("dog"));
        assert!(lab.physics().creature_limbs(dog).is_empty());
        let stood = lab.object(dog).position();
        lab.until(103);
        let fallen = lab.physics().creature_limbs(dog);
        if fallen.is_empty() {
            return; // No bones without the game's files.
        }
        assert_eq!(fallen.len(), 7);
        assert!(fallen.iter().all(|p| (0..3).all(|k| (p[k] - stood[k]).abs() < 0.8)), "{stood:?} {fallen:?}");
        lab.until(250);
        let (lies, first) = (lab.object(dog).position(), lab.physics().creature_limbs(dog)[0]);
        println!("stood {stood:?} lies {lies:?} its bodies {:?}", lab.physics().creature_limbs(dog));
        assert!((lies[0] - first[0]).abs() < 0.05 && (lies[2] - first[2]).abs() < 0.05, "{lies:?} {first:?}");
        assert!(first[1] < stood[1] + 0.05 && first[1] > stood[1] - 0.5);
        assert!(lab.s.creature_picked_up(one, dog));
        assert!(lab.physics().creature_limbs(dog).is_empty());
        // Told of again it would be let go of (0x14064E080): its countdown
        // alone is not told.
        lab.until(300);
        assert!(lab.physics().creature_limbs(dog).is_empty());
        lab.s.creature_put_down(dog);
        lab.until(lab.t + 2);
        assert_eq!(lab.physics().creature_limbs(dog).len(), 7);
        lab.until(405);
        assert!(lab.physics().creature_limbs(dog).is_empty() && lab.vitals(dog).health > 0.0);
        lab.until(500);
        assert!((lab.object(dog).position()[1] - stood[1]).abs() < 0.3, "{stood:?} {:?}", lab.object(dog).position());
    });
}

/// A dog that was petted runs for a large item thrown near it, takes it in
/// its mouth (event 23) and brings it to whom it was petted by, who takes
/// it from there (`sub_140631D90`, `sub_1404A2CE0`, `sub_14064BA50`).
#[test]
fn a_dog_brings_back_what_is_thrown() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', at(4, 0.5, -6)) who.dog = server.spawnCreature(at(5, 0.5, -6), 21, 1) dog = who.dog end\n\
            if t == 100 then who.kit = server.spawnEquipment(at(12, 1, -6), 6, 1, 1) kit = who.kit end end";
        let Some(lab) = Lab::new(script, &[]) else { return };
        let mut lab = lab.arid();
        lab.until(98);
        let (one, dog) = (lab.id("one"), lab.id("dog"));
        lab.ask(103, words(&[one, dog]));
        let mut heard = Vec::new();
        let mut taken = None;
        while lab.t < 1000 && taken.is_none() {
            let t = lab.t + 1;
            heard.extend(lab.hear(t, &[23, 170]));
            let c = &lab.physics().creatures.of(dog).unwrap().creature;
            taken = c.carries;
        }
        let kit = lab.id("kit");
        println!("taken at {} {:?}", lab.t, lab.at(dog));
        assert_eq!(taken, Some(kit));
        assert_eq!(heard.iter().filter(|(_, i)| i.type_id == 23).map(|(_, i)| &i.body[..9]).collect::<Vec<_>>(), [&[&words(&[dog, kit])[..], &[1]].concat()[..]]);
        assert!(lab.at(dog)[0] > 9.0);
        let says = |lab: &Lab| lab.vitals(dog).attach.carrying_object;
        assert_eq!((says(&lab).scene_object_id, says(&lab).is_attached), (kit as i32, true));
        lab.until(lab.t + 600);
        let (at, his, its) = (lab.at(dog), lab.at(one), lab.at(kit));
        let flat = |a: [f64; 3], b: [f64; 3]| (a[0] - b[0]).hypot(a[2] - b[2]);
        println!("back {at:?} at {his:?} with {its:?}");
        assert!(flat(at, his) < 2.5 && flat(at, its) < 0.7, "{at:?} {his:?} {its:?}");
        // Nobody else's now, but his who reaches for it.
        let mut take = words(&[one, kit]);
        take.extend([1u8; 1]);
        take.extend([0u8; 12]);
        lab.ask(6, take);
        assert_eq!(lab.physics().creatures.of(dog).unwrap().creature.carries, None);
        assert_eq!(lab.physics().carried_by(one), Some(kit));
        assert!(!says(&lab).is_attached);
    });
}

/// A blast is heard as far as 1500 m for each of its magnitude, once it
/// strikes (`sub_1404F2E50`): a bear 40 m off goes to look, one in a peaceful world
/// does not.
#[test]
fn a_blast_wakes_a_bear() {
    with_backend(Backend::Bullet, || {
        for tame in [false, true] {
            let script = "function act(t) if t == 0 then who.bear = server.spawnCreature(at(4, 2, 8), 2, 1) bear = who.bear end end";
            let Some(lab) = Lab::new(script, &[]) else { return };
            let mut lab = lab.arid();
            lab.configure(|cfg| cfg.sharks = !tame);
            lab.until(199);
            let bear = lab.id("bear");
            let from = lab.object(bear).position();
            lab.s.explode([from[0] + 40.0, from[1], from[2]], 0.1, 0.1);
            lab.until(202 + 64);
            let mind = lab.s.creature_mind(bear).unwrap();
            assert_eq!((mind.state == sw_core::creature::state::ALERT, mind.target), (!tame, None));
            // The nearest it heard: a splinter that struck on this side of it.
            assert_eq!(mind.goal[0] > from[0] + 25.0, !tame, "{:?}", lab.at(bear));
        }
    });
}

/// A dog that unloads with something in its mouth leaves it free and has it
/// again when it comes back, whether that was away too or not; what was taken
/// meanwhile it has no more (0x140638130, 0x1404A5D80).
#[test]
fn a_dog_that_was_away_has_its_find_again() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', at(4, 0.5, -6)) who.dog = server.spawnCreature(at(5, 0.5, -6), 21, 1) dog = who.dog end\n\
            if t == 100 then who.kit = server.spawnEquipment(at(12, 1, -6), 6, 1, 1) kit = who.kit end end";
        for (both, stolen) in [(true, false), (false, false), (false, true)] {
            let Some(lab) = Lab::new(script, &[]) else { return };
            let mut lab = lab.arid();
            lab.until(98);
            let (one, dog) = (lab.id("one"), lab.id("dog"));
            lab.ask(103, words(&[one, dog]));
            let carries = |lab: &Lab| lab.physics().creatures.of(dog).and_then(|c| c.creature.carries);
            while lab.t < 1000 && carries(&lab).is_none() {
                lab.step();
            }
            let kit = lab.id("kit");
            assert_eq!(carries(&lab), Some(kit));
            lab.s.let_object_go(dog);
            assert!(!lab.physics().object_is_held(kit));
            if both {
                lab.s.let_object_go(kit);
            }
            if stolen {
                lab.s.carry_request(&[&words(&[one, kit])[..], &[1], &[0; 12]].concat());
                assert_eq!(lab.physics().carried_by(one), Some(kit));
                let away = lab.s.streamer.away.get(dog).unwrap();
                assert!(matches!(&away.body, Body::Creature { vitals, .. } if !vitals.attach.carrying_object.is_attached));
                continue;
            }
            lab.until(lab.t + 200);
            assert_eq!((carries(&lab), lab.vitals(dog).attach.carrying_object.is_attached), (Some(kit), true), "{both}");
        }
    });
}

/// A medical bed heals who lies in it and brings the dead back, a dog as
/// well as a man (0x14063396F).
#[test]
fn a_bed_brings_a_dog_back() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1)\n\
            man('man', matrix.translation(2, 8, 1001)) who.dog = server.spawnCreature(matrix.translation(0, 8, 1000), 18, 1) dog = who.dog end end";
        for name in ["dog", "man"] {
            for dead in [false, true] {
                let Some(lab) = Lab::new(script, &[39]) else { return };
                let mut lab = lab.arid();
                lab.until(105);
                let (boat, who) = (lab.id("boat"), lab.id(name));
                lab.sit(who, SeatPlace { vehicle: boat, body: 0, voxel: [10, 12, -15] });
                lab.step();
                assert!(lab.s.seats.seat_of(who).is_some());
                let v = vitals(&mut lab, who);
                (v.health, v.radiation) = (if dead { 0.0 } else { 40.0 }, 9.0);
                lab.until(lab.t + 120);
                let v = lab.vitals(who);
                println!("{name} dead {dead}: {} {}", v.health, v.radiation);
                assert!(v.health > if dead { 1.0 } else { 41.0 } && v.radiation < 8.4, "{name} {dead}: {} {}", v.health, v.radiation);
            }
        }
    });
}

/// Who is picked up out of a seat got up from it, a dog as well
/// (`sub_14064BE90`).
#[test]
fn a_dog_taken_out_of_its_seat_got_up() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1)\n\
            man('one', matrix.translation(2, 8, 1000)) who.dog = server.spawnCreature(matrix.translation(0, 8, 1000), 18, 1) dog = who.dog end end\n\
            function onCreatureSit(id, v) server.announce('x', 'sits ' .. id .. ' ' .. v) end function onCreatureUnsit(id, v) server.announce('x', 'up ' .. id .. ' ' .. v) end";
        let Some(lab) = Lab::new(script, &[37]) else { return };
        let mut lab = lab.arid();
        lab.until(105);
        let (boat, one, dog) = (lab.id("boat"), lab.id("one"), lab.id("dog"));
        let place = lab.seat(boat, |_, _| true);
        lab.sit(dog, place);
        let mut said = Vec::new();
        for picks in [true, false] {
            for _ in 0..5 {
                lab.step();
                said.extend(lab.said());
            }
            if picks {
                lab.s.company_request(19, &words(&[one, dog]));
            }
        }
        assert_eq!(said, [format!("sits {dog} {boat}"), format!("up {dog} {boat}")]);
        assert_eq!(lab.physics().creature_on(one), Some(dog));
    });
}

/// A dead creature seated in its limbs is let out where they are: only one
/// that has none is put over the seat (0x1404A2290).
#[test]
fn a_dead_creature_let_out_of_a_seat_stays_with_its_limbs() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1)\n\
            who.dog = server.spawnCreature(matrix.translation(0, 8, 1000), 21, 1) dog = who.dog end\n\
            if t == 100 then server.killCharacter(dog) end end";
        let Some(lab) = Lab::new(script, &[37]) else { return };
        let mut lab = lab.arid();
        lab.until(105);
        let (boat, dog) = (lab.id("boat"), lab.id("dog"));
        if lab.physics().creature_limbs(dog).is_empty() {
            return; // No bones without the game's files.
        }
        lab.sit(dog, lab.seat(boat, |_, _| true));
        assert!(lab.physics().creatures.of(dog).unwrap().seat.is_some());
        let sat = lab.physics().creature_moves(dog).unwrap().0;
        lab.s.gets_up(dog);
        assert_eq!(lab.physics().creature_moves(dog).unwrap().0, sat);
    });
}

/// Nobody hears an NPC walk or land, only a player (the end of
/// 0x14043AC90).
#[test]
fn a_man_that_lands_is_not_heard() {
    with_backend(Backend::Bullet, || {
        let Some(lab) = Lab::new("function act(t) if t == 100 then man('one', at(4, 6, 8)) end end", &[]) else { return };
        let mut lab = lab.arid();
        lab.until(102);
        let (one, mut low) = (lab.id("one"), f64::MAX);
        while lab.s.loose_ref(one).is_none() && lab.t < 300 {
            lab.step();
        }
        for _ in 0..200 {
            lab.step();
            low = low.min(lab.at(one)[1]);
            let from = lab.object(one).position();
            assert_eq!(lab.s.noises.nearest(from), None, "tick {}", lab.t);
        }
        assert!(low < 2.0, "he lands: {low}");
    });
}

/// What strikes is heard as far as 500 m for each of its energy, and a
/// blast's is three times its magnitude (0x1404F334E).
#[test]
fn a_blast_is_heard_as_far_as_it_is_strong() {
    with_backend(Backend::Bullet, || {
        let Some(mut lab) = Lab::new("function act(t) end", &[]) else { return };
        for (n, strength) in [0.1f32, 0.5, 1.0].into_iter().enumerate() {
            lab.until(100 * (n as i32 + 1));
            let at = [500.0, 50.0, 500.0];
            lab.s.explode(at, strength, 1.0);
            let mut heard = [false; 2];
            for _ in 0..5 {
                lab.step();
                for (heard, part) in heard.iter_mut().zip([0.95, 1.05]) {
                    *heard |= lab.s.noises.nearest([at[0] + f64::from(1500.0 * strength) * part, at[1], at[2]]).is_some();
                }
            }
            assert_eq!(heard, [true, false], "{strength}");
        }
    });
}

/// The volcano's cloud does not burn who is in a compartment, but in the
/// first of a body it does (0x1404C22F0: it asks for the compartment's
/// number, and that is 0 outside too).
#[test]
fn a_compartment_shelters_from_the_cloud() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 30, 1000), 1) man('one', matrix.translation(20, 30, 1000)) end\n\
            if t == 230 then server.setVehiclePos(who.boat, matrix.translation(0, 20, 1000)) end end";
        let Some(mut lab) = Lab::new(script, &[37]) else { return };
        lab.until(236);
        let (boat, one) = (lab.id("boat"), lab.id("one"));
        // Put elsewhere it loads anew.
        while lab.s.world.as_ref().unwrap().spawned().iter().all(|v| v.id != boat) && lab.t < 400 {
            lab.step();
        }
        // The highest place in a compartment that is its body's first, and
        // in one that is not.
        let mut best: [Option<(f64, CharacterPlace)>; 2] = [None; 2];
        {
            let v = lab.s.world.as_ref().unwrap().spawned().iter().find(|v| v.id == boat).unwrap();
            let logic = v.logic.as_ref().unwrap();
            let all = &logic.drive().fluids.compartments;
            for (n, c) in all.iter().enumerate() {
                let later = usize::from(all[..n].iter().any(|o| o.body == c.body));
                let centre = v.definition.centres[c.body as usize];
                for cell in (c.low[0]..=c.high[0]).flat_map(|x| (c.low[1]..=c.high[1]).flat_map(move |y| (c.low[2]..=c.high[2]).map(move |z| [x, y, z]))) {
                    let at = cell.map(|k| f64::from(k) * 0.25);
                    if [-0.25, 0.0, 0.25].iter().any(|up| logic.compartment_at(c.body, [at[0], at[1] + up, at[2]]) != Some(n)) {
                        continue;
                    }
                    let place = CharacterPlace { position: [0, 1, 2].map(|k| at[k] - f64::from(centre[k])), vehicle: boat, body: c.body };
                    let y = in_world(&lab, place)[1];
                    if best[later].is_none_or(|b| y > b.0) {
                        best[later] = Some((y, place));
                    }
                }
            }
        }
        println!("{best:?}");
        let later = best[1].expect("a compartment that is not the first").1;
        // Outside, in a first one if a man fits there, in another.
        for (place, burns) in [(None, true), (best[0].map(|b| b.1), true), (Some(later), false)] {
            for _ in 0..3 {
                let at = place.map_or([20.0, 40.0, 1000.0], |place| in_world(&lab, place));
                lab.s.physics.as_mut().unwrap().teleport_npc(one, [at[0], at[1] - 0.7, at[2]]);
                lab.step();
            }
            let mut v = sw_core::volcano::Volcano::default();
            (v.erupting, v.capable, v.progress, v.eruption_radius) = (true, true, [0.3, 0.3], 500.0);
            let at = lab.object(one).position();
            v.position = [at[0] - 20.0, 100.0, at[2]];
            lab.s.peers[0].update_at = Some(0);
            lab.s.sweep(&v);
            let told = std::mem::take(&mut lab.s.peers[0].events);
            lab.s.peers[0].update_at = None;
            assert_eq!(told.iter().any(|i| i.type_id == 102 && word(i, 0) == one), burns, "{place:?}");
        }
    });
}

/// The ghost of `--ghost-at` asks who stands by it along, and carries who
/// is down, as a client's requests do.
#[test]
fn the_ghost_leads_one_who_stands_and_carries_one_who_is_down() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then man('one', at(4, 0.4, -7)) end\n\
            if t == 400 then server.despawnObject(one, true) man('two', at(3, 0.4, -5.2)) end if t == 440 then server.setCharacterData(two, 0, true, false) end end";
        let Some(mut lab) = Lab::new(script, &[]) else { return };
        lab.s.add_ghost(Some([HERE[0] + 4.0, HERE[1] + 0.4, HERE[2] - 7.0]));
        let ghost = lab.s.ghost.as_ref().unwrap().character.id as u32;
        let (mut followed, mut walked, mut carried, mut let_go) = (false, 0.0f64, false, false);
        for t in 60..1300 {
            lab.until(t);
            if t < 400 {
                let one = lab.id("one");
                followed |= lab.physics().follows(one);
                walked = walked.max((lab.at(one)[0] - 4.0).hypot(lab.at(one)[2] + 7.0));
                continue;
            }
            let has = lab.physics().carrying(ghost).is_some_and(|id| id == lab.id("two"));
            let_go |= carried && !has;
            carried |= has;
        }
        println!("followed {followed}, went {walked:.2} m, carried {carried}, let go {let_go}");
        assert!(followed && walked > 0.5 && carried && let_go);
    });
}

/// Where a creature and an animal of the sea are is told after every tick
/// that it is due (`sub_14061C0F0`): within 20 m every 7th, farther the
/// less often the farther. A client's own copy does not move without it.
#[test]
fn where_the_animals_are_is_told() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then who.bear = server.spawnCreature(at(4, 2, 8), 2, 1) bear = who.bear\n\
            who.shark = server.spawnAnimal(matrix.translation(0, -6, 1000), 0, 1) shark = who.shark end end";
        let Some(lab) = Lab::new(script, &[]) else { return };
        let mut lab = lab.arid();
        lab.until(150);
        let (bear, shark) = (lab.id("bear"), lab.id("shark"));
        let mut heard: HashMap<u32, Vec<i32>> = HashMap::default();
        while lab.t < 600 {
            lab.step();
            for i in lab.told.iter().filter(|i| i.type_id == 129) {
                let id = word(i, 0);
                let told = [8, 16, 24].map(|k| f64::from_le_bytes(i.body[k..k + 8].try_into().unwrap()));
                let there = lab.object(id).position();
                assert!([0, 1, 2].iter().all(|&k| (told[k] - there[k]).abs() < 0.01), "{id} {told:?} {there:?}");
                heard.entry(id).or_default().push(lab.t);
            }
        }
        let gaps = |id: u32| heard[&id].windows(2).map(|w| w[1] - w[0]).collect::<Vec<_>>();
        println!("{:?} {:?} {:?}", gaps(bear), gaps(shark), lab.object(shark).position());
        assert!(gaps(bear).len() > 50 && gaps(bear).iter().all(|g| *g == 7), "{:?}", gaps(bear));
        let far = |lab: &Lab| {
            let p = lab.object(shark).position();
            [0, 1, 2].map(|k| (p[k] - HERE[k]).powi(2)).iter().sum::<f64>().sqrt()
        };
        let due = (far(&lab) / 10.0) as i32 + 6;
        assert!(!gaps(shark).is_empty() && gaps(shark).iter().all(|g| (g - due).abs() <= 3), "{due} {:?}", gaps(shark));
    });
}

/// One that stands on a vehicle is told of by its place on the body under
/// it (event 130), one that stands on the ground is not (0x14046C410).
#[test]
fn a_creature_on_a_vehicle_is_told_of_by_its_place_there() {
    with_backend(Backend::Bullet, || {
        let script = "function act(t) if t == 0 then put('boat', matrix.translation(0, 1, 1000), 1)\n\
            who.goat = server.spawnCreature(matrix.translation(0, 8, 1000), 40, 1) goat = who.goat\n\
            who.bear = server.spawnCreature(at(4, 2, 8), 2, 1) bear = who.bear end end";
        let Some(lab) = Lab::new(script, &[37]) else { return };
        let mut lab = lab.arid();
        lab.until(200);
        let (boat, goat, bear) = (lab.id("boat"), lab.id("goat"), lab.id("bear"));
        let on = |lab: &Lab, id: u32| lab.physics().creature_stands_on(lab.physics().creatures.of(id).unwrap());
        assert_eq!(on(&lab, bear), None);
        let mut told = 0;
        while lab.t < 600 {
            lab.step();
            for i in lab.told.iter().filter(|i| i.type_id == 130 && word(i, 0) == goat) {
                let (vehicle, body, local) = on(&lab, goat).expect("on the boat");
                assert_eq!(vehicle, boat);
                let n = i.body.len();
                let said = [n - 12, n - 8, n - 4].map(|k| f32::from_le_bytes(i.body[k..k + 4].try_into().unwrap()));
                assert_eq!(word(i, n - 16), body);
                assert!([0, 1, 2].iter().all(|&k| (said[k] - local[k]).abs() < 0.05), "{said:?} {local:?}");
                told += 1;
            }
        }
        println!("{told} {:?} {:?}", lab.object(goat).position(), on(&lab, goat));
        assert!(told >= 3, "{told}");
    });
}
