//! The money and research points of the world outside the workbench and the
//! islands, read in v1.15.33.
//!
//! What the original's server does with them, all of it: the bill and the
//! refund of a workbench (`sub_140653720`, `sub_140652220`), the islands
//! (`sub_140599FD0`), an addon's `setCurrency` (`sub_140604360`), the
//! researches (`session::research`), and what is here:
//!
//! * request 7 `collect_loot` (`sub_140657910`): rewards rolled by
//!   `sub_1405190C0`, event 124 `give_rewards`;
//! * the tiles' fluid trade markers (`sub_1404D1D20`), event 54
//!   `purchase_fuel_from_vehicle`;
//! * the ammunition a vehicle is spawned with (`sub_14041CB20`).
//!
//! It has no reward for a mission (missions are addons'), no price of a
//! repair (request 9 is event 25 to everybody, `sub_140649650`, and touches
//! no money) and no sale of parts, minerals or fish.

use sw_core::fish;
use sw_proto::world::Reward;

use super::*;

/// The one kind of object that is never loot (`sub_140657910`).
const NOT_LOOT: u32 = 61;

/// What a marker moves in a tick: its rate, 1.0 for every marker (`+48`,
/// `sub_1404CF020`), times 0.1. In litres.
const TRADED: f32 = 1.0 * 0.1;

/// How near a static vehicle must be to a marker, squared, in x and z
/// (`sub_1404D0840`).
const NEAR_SQUARED: f32 = 10000.0;

/// The rewards of one object of loot (`sub_1405190C0`): 500 for each of
/// `rand() % 9 + 12`, 1500 of it turned into 3 research points `rand() % 3 +
/// 2` times unless every component is unlocked. The research comes first.
fn loot_rewards(unlock_all_components: bool, mut rand: impl FnMut() -> u32) -> Vec<Reward> {
    let of = |kind: u32, amount: u32| Reward { name: Vec::new(), amount, kind };
    let mut money = 500 * (rand() % 9 + 12) as i32;
    let mut rewards = Vec::with_capacity(2);
    if !unlock_all_components {
        let times = rand() % 3 + 2;
        rewards.push(of(Reward::RESEARCH, 3 * times));
        money -= 1500 * times as i32;
    }
    if money > 0 {
        rewards.push(of(Reward::MONEY, money as u32));
    }
    rewards
}

impl Sessions {
    /// Request 7 `collect_loot` (`u32@16` the object). As in the original
    /// nothing is asked of the object but that it is there and no type 61,
    /// nor of the player: `rand()` is drawn, then the object is gone and its
    /// rewards are told to every peer in the game, whose copies of the money
    /// and the research points take them (`sub_140519040`), the server's
    /// own too. No event 98 follows.
    pub(super) fn collect_loot(&mut self, index: usize, body: &[u8]) {
        let Some(object_id) = body.get(..4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes"))) else { return };
        let _ = fish::crt_rand();
        let loot = |o: &Object| o.kind() != NOT_LOOT;
        let found = match self.loose.iter().position(|o| o.id as u32 == object_id) {
            Some(i) if loot(&self.loose[i]) => {
                self.loose.remove(i);
                true
            }
            Some(_) => false,
            None => self.world.as_mut().and_then(|w| w.take_object(object_id, loot)).is_some(),
        };
        if !found {
            return;
        }
        self.object_removed(object_id);
        let unlocked = self.world.as_ref().and_then(World::settings).is_none_or(|s| s.unlock_all_components);
        let rewards = loot_rewards(unlocked, fish::crt_rand);
        let total = |kind: u32| rewards.iter().filter(|r| r.kind == kind).fold(0u32, |sum, r| sum.wrapping_add(r.amount));
        let (money, research) = (total(Reward::MONEY), total(Reward::RESEARCH));
        self.info(format!("{} collected loot (object {object_id}): {money} money, {research} research point(s)", self.peers[index].label()));
        self.tell_everyone(&Event::GiveRewards { from_loot: true, rewards });
        let _ = self.set_currency(i64::from(self.money.wrapping_add(money)), Some(i64::from(self.research.wrapping_add(research))));
        self.tell_everyone(&Event::RemoveObject { object_id });
        self.forget_object_name(object_id);
    }

    /// Whether the original counts a vehicle of the group as held
    /// (`sub_14042ACB0`): somebody sits in it (`+328`, `+336` of a seat).
    /// Its other way, somebody on one of its ladders (`+184`), is not
    /// ported: the server does not keep who climbs.
    pub(super) fn group_held(&self, group: &[u32]) -> bool {
        self.seats.sitting().iter().any(|s| group.contains(&s.place.vehicle))
    }

    /// The ammunition a vehicle is filled with as it is loaded, paid out of
    /// the money and cut to what the money buys
    /// ([`sw_core::logic::weapon::Weapons::pay_for_fill`]). Every vehicle
    /// pays but those of an addon's component and of a tile: `V+209` is 1
    /// from the constructor (`sub_1404A87F0`), what `server.spawnVehicle`
    /// spawns too, and cleared by `sub_1405F84D0` and `sub_1404D0840`. The money is told with the vehicle, by
    /// the event 98 after its `add_vehicle`.
    pub(super) fn pay_for_ammunition(&mut self, id: u32, state_file: bool) {
        // Before the first player the money of a new world is not set.
        let Some(world) = self.world.as_mut().filter(|_| self.currency_initialized) else { return };
        let armed = world.record(id).and_then(|v| v.logic.as_ref()).is_some_and(sw_core::logic::Logic::has_weapons);
        if !armed || world.settings().is_some_and(|s| s.infinite_money) {
            return;
        }
        let before = self.money as i32;
        let after = world.record_mut(id).map_or(before, |v| v.pay_for_ammunition(before, v.record.player_created, state_file));
        if after != before {
            let _ = self.set_currency(i64::from(after as u32), None);
        }
    }

    /// One tick of the active tiles' fluid trade markers (`sub_1404D1D20`),
    /// which only a mod's tile has. A marker trades with the static vehicle
    /// nearest to it in x and z, looked for when its tile is activated and
    /// then kept (`sub_1404D0840`): from the vehicle's largest compartment
    /// it sells 0.1 l a tick while there is more than that in it, or fills
    /// it by as much while there is room and any money, each for a price of
    /// 1, or nothing with `infinite_fuel`. Every peer is told (event 54) and
    /// does it to its own copy.
    pub(super) fn trade_fluids(&mut self) {
        let Some(tiles) = self.tiles.as_mut().filter(|t| t.trades.iter().any(|t| t.active)) else { return };
        let Some(world) = self.world.as_mut() else { return };
        for trade in tiles.trades.iter_mut().filter(|t| t.active && t.look) {
            trade.look = false;
            if trade.vehicle != 0 {
                continue;
            }
            let mut nearest = f32::MAX;
            for v in world.records().filter(|v| v.definition.is_static) {
                let at = v.frame().pos;
                let (dx, dz) = (at[0] - trade.marker.at[0], at[2] - trade.marker.at[2]);
                let squared = (dx * dx) as f32 + (dz * dz) as f32;
                if nearest > squared && squared < NEAR_SQUARED {
                    nearest = squared;
                    trade.vehicle = v.id;
                }
            }
        }
        let mut settings = None;
        let mut traded = Vec::new();
        for trade in tiles.trades.iter().filter(|t| t.active && t.vehicle != 0) {
            let Some(vehicle) = world.spawned().iter().find(|v| v.id == trade.vehicle) else { continue };
            let Some((body, compartment, room, held)) = vehicle.logic.as_ref().and_then(|l| l.drive().fluids.largest_compartment()) else { continue };
            let (amount, price) = match trade.marker.sell {
                true if held > TRADED => (0.0 - TRADED, -1),
                false if self.money as i32 > 0 && room - held > TRADED => (TRADED, 1),
                _ => continue,
            };
            let settings = settings.get_or_insert_with(|| world.settings());
            let free = settings.as_ref().is_some_and(|s| s.infinite_fuel);
            traded.push((trade.vehicle, body, compartment, amount, if free { 0 } else { price }, trade.marker));
        }
        let infinite_money = settings.flatten().is_some_and(|s| s.infinite_money);
        for (vehicle_id, body_index, compartment, amount, price, marker) in traded {
            self.tell_everyone(&Event::PurchaseFuelFromVehicle { vehicle_id, body_index, compartment, amount, price, fluid: marker.fluid, position: marker.at });
            // Its apply (`sub_14064FEA0`) on the server's own copy.
            if !infinite_money && price != 0 {
                let _ = self.set_currency(i64::from(self.money.wrapping_sub(price as u32)), None);
            }
            let logic = self.world.as_mut().and_then(|w| w.record_mut(vehicle_id)).and_then(|v| v.logic.as_mut());
            if let Some(logic) = logic {
                logic.drive_mut().fluids.trade(body_index, compartment, marker.fluid, amount);
            }
        }
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::tests::*;
    use super::*;
    use sw_core::definition::{ComponentDefinition, Voxel};
    use sw_core::fluid::net::Compartment;
    use sw_core::fluid::{Blend, Volume};
    use sw_proto::object::Body;

    use crate::handshake::tests::AnyTicket;

    const HERE: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

    pub(crate) fn other(type_id: u32, body: Vec<u8>) -> Message {
        request(2, vec![Request::Other { type_id, body }])
    }

    /// A career world: nothing free, everything locked, and this money.
    pub(crate) fn career(money: u32, change: impl FnOnce(&mut ServerConfig)) -> (Sessions, ServerConfig) {
        let (mut s, cfg) = two_in_the_world();
        let mut rules = ServerConfig { unlock_components: false, ..ServerConfig::default() };
        change(&mut rules);
        s.world.as_mut().unwrap().set_settings(&rules.game_settings(0)).unwrap();
        (s.money, s.research, s.currency_initialized) = (money, 7, true);
        (s, cfg)
    }

    pub(crate) fn balance(money: u32, research: u32) -> Vec<u8> {
        [money.to_le_bytes(), research.to_le_bytes()].concat()
    }

    pub(crate) fn spawn(vehicle: &[u8], bill: &[(&str, u32)]) -> Message {
        Message::RequestSpawnVehicle(sw_proto::RequestSpawnVehicle {
            blob_90: sw_proto::pack::pack(vehicle),
            str_c0: b"Built".to_vec(),
            entries_e8: bill.iter().map(|(name, value)| sw_proto::message::NamedValue { name: name.as_bytes().to_vec(), value: *value }).collect(),
            ..Default::default()
        })
    }

    #[test]
    fn loot_is_rolled_as_the_original_rolls_it() {
        let roll = |unlocked: bool, draws: [u32; 2]| {
            let mut draws = draws.into_iter();
            loot_rewards(unlocked, || draws.next().unwrap()).iter().map(|r| (r.kind, r.amount)).collect::<Vec<_>>()
        };
        // Everything unlocked: only money, 6000 to 10000.
        assert_eq!(roll(true, [0, 0]), [(Reward::MONEY, 6000)]);
        assert_eq!(roll(true, [8, 0]), [(Reward::MONEY, 10_000)]);
        // Else 1500 of it for every 3 research points, 2 to 4 times.
        assert_eq!(roll(false, [9, 3]), [(Reward::RESEARCH, 6), (Reward::MONEY, 3000)]);
        assert_eq!(roll(false, [8, 2]), [(Reward::RESEARCH, 12), (Reward::MONEY, 4000)]);
        // Nothing left of the money: no such reward.
        assert_eq!(roll(false, [0, 2]), [(Reward::RESEARCH, 12)]);
    }

    #[test]
    fn collected_loot_rewards_everybody_once_and_is_gone() {
        let (mut s, cfg) = career(1000, |_| {});
        s.loose.push(Object::new(77, Body::Loot { loot_type: 0 }, HERE));
        s.loose.push(Object::new(78, Body::Other(NOT_LOOT), HERE));
        let collect = |id: u32| other(7, id.to_le_bytes().to_vec());

        let out = tick(&mut s, &cfg, 2, 43, &[collect(77)]);
        let given = |peer: PeerId| {
            let mut found = all_events(&out, peer).into_iter().filter_map(|e| match e {
                Event::GiveRewards { from_loot, rewards } => Some((from_loot, rewards)),
                _ => None,
            });
            let one = found.next().expect("event 124");
            assert!(found.next().is_none());
            one
        };
        let (from_loot, rewards) = given(1);
        assert!(from_loot);
        assert_eq!(given(2), (from_loot, rewards.clone()));
        // The server's own copy takes what the clients' do; nobody is sent
        // the balance.
        let of = |kind: u32| rewards.iter().filter(|r| r.kind == kind).map(|r| r.amount).sum::<u32>();
        assert!((6..=12).contains(&of(Reward::RESEARCH)));
        assert_eq!((s.money, s.research), (1000 + of(Reward::MONEY), 7 + of(Reward::RESEARCH)));
        for peer in [1, 2] {
            assert!(of_type(&out, peer, 98).is_empty());
            assert!(all_events(&out, peer).contains(&Event::RemoveObject { object_id: 77 }));
        }
        assert_eq!(s.loose.iter().map(|o| o.id).collect::<Vec<_>>(), [78]);

        // Again, one there is not, and the one kind that is no loot.
        let had = (s.money, s.research);
        let out = tick(&mut s, &cfg, 2, 43, &[collect(77), collect(5555), collect(78)]);
        assert!(of_type(&out, 1, 124).is_empty() && of_type(&out, 2, 124).is_empty());
        assert_eq!(((s.money, s.research), s.loose.len()), (had, 1));
        assert_eq!(s.counters.unhandled_requests, 0);
    }

    /// `sub_140653720` of v1.15.33: who may spawn, and the largest bill.
    #[test]
    fn a_spawn_needs_the_right_the_setting_and_a_bill_that_can_be_counted() {
        let refused = |s: &mut Sessions, cfg: &ServerConfig, bill: &[(&str, u32)]| {
            let out = tick(s, cfg, 2, 43, &[spawn(&raft(), bill)]);
            assert!(of_type(&out, 1, 98).is_empty() && of_type(&out, 2, 98).is_empty());
            s.world().unwrap().records().next().is_none()
        };
        let (mut s, cfg) = career(1000, |_| {});
        s.set_definitions(definitions());
        let bob = s.peers.iter().position(|p| p.peer_id == 2).unwrap();
        (s.peers[bob].is_admin, s.peers[bob].is_auth) = (false, false);
        assert!(refused(&mut s, &cfg, &[]));
        s.peers[bob].is_auth = true;
        let mut off = s.world().unwrap().settings().unwrap();
        off.vehicle_spawning = false;
        s.world.as_mut().unwrap().set_settings(&off).unwrap();
        assert!(refused(&mut s, &cfg, &[]));

        // 2^32 + 50 in all, which 32 bits would take for 50 - refused with
        // money without end too.
        for infinite_money in [false, true] {
            let (mut s, cfg) = career(1000, |c| c.infinite_money = infinite_money);
            s.set_definitions(definitions());
            assert!(refused(&mut s, &cfg, &[("01_block", 171_798_692), ("01_block", 1)]));
            tick(&mut s, &cfg, 2, 43, &[spawn(&raft(), &[("01_block", 2)])]);
            assert_eq!(s.world().unwrap().records().count(), 1);
        }
    }

    /// As the original's server v1.15.33 answered: a bill of 4 with 3 in the
    /// money is refused, with 4 it leaves 0; without a price it costs
    /// nothing; and with infinite money nothing is taken.
    #[test]
    fn a_spawn_costs_its_bill_to_the_last_coin() {
        let bill = |name: &str| [sw_proto::NamedValue { name: name.as_bytes().to_vec(), value: 2 }];
        for (infinite_money, money, cost, left) in [(false, 3, None, 3), (false, 4, Some(4), 0), (true, 3, Some(0), 3)] {
            let (mut s, _) = career(money, |c| c.infinite_money = infinite_money);
            let mut catalog = definitions();
            catalog.insert("01_block", ComponentDefinition { value: 2, ..ComponentDefinition::default() });
            s.set_definitions(catalog);
            assert_eq!((s.charge_spawn(&bill("01_block")), s.money), (cost, left));
            assert_eq!((s.charge_spawn(&bill("no_such")), s.money), (Some(0), left));
        }
    }

    /// `sub_140652850`, `sub_140656A80`: nothing is answered while somebody
    /// sits in the vehicle.
    #[test]
    fn a_vehicle_somebody_sits_in_is_not_taken_into_the_workbench() {
        let (mut s, cfg) = career(1000, |_| {});
        s.set_definitions(definitions());
        let open = || other(21, 28u32.to_le_bytes().to_vec());
        tick(&mut s, &cfg, 2, 43, &[open()]);
        tick(&mut s, &cfg, 2, 43, &[spawn(&raft(), &[])]);
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        s.seats.attach(3133, crate::seat::SeatPlace { vehicle: 1, body: 0, voxel: [1, 0, 0] }, 0);
        for ask in [open(), other(28, 1u32.to_le_bytes().to_vec())] {
            let out = tick(&mut s, &cfg, 2, 43, &[ask]);
            assert!(out.iter().flat_map(|o| &o.messages).all(|m| !matches!(m, Message::UseWorkbench(_))));
            assert!(of_type(&out, 2, 98).is_empty());
            assert_eq!((s.world().unwrap().spawned().len(), s.money), (1, 1000));
        }
        s.seats.detach(3133);
        let out = tick(&mut s, &cfg, 2, 43, &[open()]);
        assert!(out.iter().flat_map(|o| &o.messages).any(|m| matches!(m, Message::UseWorkbench(_))));
        assert_eq!(of_type(&out, 1, 98), [balance(1150, 7)]);
    }

    /// The definitions with a launcher of four rockets, at 50 each.
    fn with_launcher() -> Catalog {
        let mut catalog = definitions();
        let voxels = vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }];
        catalog.insert("launcher", ComponentDefinition { class: 44, weapon_type: 6, weapon_ammo_capacity: 4, mass: 1.0, voxels, ..Default::default() });
        catalog
    }

    fn armed_vehicle() -> Vec<u8> {
        workbench_vehicle(&[("01_block", [0, 0, 0], Vec::new()), ("launcher", [1, 0, 0], Vec::new())])
    }

    #[test]
    fn a_players_spawn_pays_for_its_ammunition_and_is_told_the_money_as_it_loads() {
        let armed = |money: u32, infinite_money: bool| {
            let (mut s, cfg) = career(money, |c| c.infinite_money = infinite_money);
            s.set_definitions(with_launcher());
            let mut told = all_events(&tick(&mut s, &cfg, 2, 43, &[spawn(&armed_vehicle(), &[])]), 1);
            s.wait_for_prepared();
            for _ in 0..70 {
                told.extend(all_events(&tick(&mut s, &cfg, 2, 43, &[]), 1));
            }
            let at = told.iter().position(|e| matches!(e, Event::AddVehicle(_))).expect("loaded");
            let rockets = s.world().unwrap().record(1).unwrap().logic.as_ref().unwrap().weapons().parts()[0].ammo_loaded;
            (rockets, s.money, told[at + 1].clone())
        };
        let after = |money: u32| Event::SetCurrency { dword_10: money, dword_14: 7 };
        assert_eq!(armed(1000, false), (4, 800, after(800)));
        assert_eq!(armed(120, false), (2, 20, after(20)));
        assert_eq!(armed(120, true), (4, 120, after(120)));
    }

    /// What `server.spawnVehicle` spawns (`sub_1405F8290`) keeps `V+209` as
    /// the constructor sets it and pays; an addon's component
    /// (`sub_1405F84D0`) does not. Neither before it is loaded
    /// (`sub_140420BF0`).
    #[test]
    fn an_addons_vehicle_pays_for_its_ammunition_as_it_loads_and_its_component_does_not() {
        for (player_created, left) in [(true, 800), (false, 1000)] {
            let (mut s, _) = career(1000, |_| {});
            let text = built(&[("01_block", 0, "", [0, 0, 0], ""), ("launcher", 0, "", [1, 0, 0], "")], &[]);
            let definition = Definition::parse(&text, Some(&mut with_launcher())).unwrap();
            let record = crate::vehicle::Record { player_created, ..Default::default() };
            let id = s.spawn_vehicles_with("armed", vec![definition], Transform::default(), &[record]).unwrap()[0];
            assert_eq!((s.return_workbench_vehicle(id), s.money), (Ok((0, None)), 1000));
            s.stream_now();
            let rockets = s.world().unwrap().spawned()[0].ammunition()[0].loaded;
            assert_eq!((s.world().unwrap().spawned()[0].id, rockets, s.money), (id, 4, left));
        }
    }

    /// Request 29 makes it a first spawn again (`V+212`), which comes back
    /// full and pays for that as the first one did (`sub_14041CB20`).
    #[test]
    fn a_vehicle_sent_home_pays_for_its_ammunition_again() {
        let (mut s, cfg) = career(1000, |_| {});
        s.set_definitions(with_launcher());
        tick(&mut s, &cfg, 2, 43, &[spawn(&armed_vehicle(), &[])]);
        s.stream_now();
        assert_eq!(s.money, 800);
        let vehicle = &mut s.world.as_mut().unwrap().spawned_mut()[0];
        let mut fired = vehicle.ammunition();
        fired[0].loaded = 1;
        assert_eq!(vehicle.set_ammunition(&fired), 0);
        tick(&mut s, &cfg, 2, 43, &[other(29, [&1u32.to_le_bytes()[..], &[0]].concat())]);
        s.stream_now();
        assert_eq!((s.world().unwrap().spawned()[0].ammunition()[0].loaded, s.money), (4, 600));
    }

    /// Request 7 takes any object but one of type 61; a drill rod is a body
    /// of the physics too (`sub_1404A5D80`).
    #[test]
    fn a_drill_rod_collected_leaves_the_physics() {
        let (mut s, cfg) = career(1000, |_| {});
        s.set_physics(None);
        let mut transform = HERE;
        transform[13] = 120.0;
        assert_eq!(s.restore_rods(&[crate::save::SavedRod { transform, segments: 2 }]), 1);
        s.stream_now();
        tick(&mut s, &cfg, 2, 43, &[]);
        let id = s.loose.last().unwrap().id as u32;
        let rods = |s: &Sessions| s.physics.as_ref().unwrap().rods().len();
        assert_eq!(rods(&s), 1);
        tick(&mut s, &cfg, 2, 43, &[other(7, id.to_le_bytes().to_vec())]);
        assert_eq!((rods(&s), s.loose.iter().filter(|o| o.id as u32 == id).count()), (0, 0));
    }

    /// Somebody in a seat holds the vehicle (requests 21 and 28), so nobody
    /// who is not there sits in one (`sub_14064A750`), and a seat is free
    /// when who sat there is gone or back in the game (`sub_1404A5D80`,
    /// `sub_14054E260`) and when the vehicle is (`sub_1404A58C0`).
    #[test]
    fn a_seat_is_free_when_who_sat_there_or_the_vehicle_is_gone() {
        let (mut s, cfg) = career(1000, |_| {});
        let mut catalog = driving();
        let text = built(&[("01_block", 0, "", [0, 0, 0], ""), ("seat", 0, "", [2, 0, 0], "")], &[]);
        let definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
        s.set_definitions(catalog);
        let id = s.spawn_vehicle("seat", definition, Transform::default()).unwrap();
        s.stream_now();
        let sit = |s: &mut Sessions, character: i32| {
            let body = [character, id as i32, 0, 2, 0, 0].map(i32::to_le_bytes).concat();
            tick(s, &cfg, 1, 42, &[request(1, vec![Request::Other { type_id: 12, body }])]);
            s.group_held(&[id])
        };
        s.loose.push(Object::new(78, Body::Other(14), HERE));
        assert!(!sit(&mut s, 5555) && !sit(&mut s, 78));

        // A player who leaves in it keeps it until he is back.
        let bob = s.peer(2).unwrap().character().unwrap().id;
        assert!(sit(&mut s, bob));
        s.connection_closed(2, &AnyTicket, sw_net::DisconnectReason::Timeout);
        tick(&mut s, &cfg, 1, 42, &[]);
        assert!(s.group_held(&[id]));
        tick(&mut s, &cfg, 2, 43, &[named("bob")]);
        tick(&mut s, &cfg, 2, 43, &[Message::SetLoaded]);
        assert_eq!(s.peer(2).unwrap().character().unwrap().id, bob);
        assert!(!s.group_held(&[id]));

        // A character taken out of the world.
        let survivor = || {
            let mut survivor = Object::new_player(900, 0xFFFF, 0, b"survivor", [0.0; 3], false);
            if let Body::Character { character, .. } = &mut survivor.body {
                character.char_type = 1;
            }
            survivor
        };
        s.loose.push(survivor());
        assert!(sit(&mut s, 900));
        tick(&mut s, &cfg, 2, 43, &[other(7, 900u32.to_le_bytes().to_vec())]);
        assert!(!s.group_held(&[id]));

        // One only streamed out sits there again as it comes back
        // (`sub_1406363A0`).
        s.loose.push(survivor());
        assert!(sit(&mut s, 900));
        let pass = |s: &mut Sessions| {
            s.streamer.pass_next_tick();
            (0..3).for_each(|_| drop(tick(s, &cfg, 2, 43, &[])));
        };
        s.loose.iter_mut().find(|o| o.id == 900).unwrap().transform[12] = 90_000.0;
        pass(&mut s);
        assert!(s.streamer.away.iter().any(|o| o.id == 900) && !s.group_held(&[id]));
        s.streamer.away.get_mut(900).unwrap().transform[12] = 0.0;
        pass(&mut s);
        assert!(s.group_held(&[id]));

        // The vehicle let go of, and loaded again.
        for x in [90_000.0, 0.0] {
            s.world.as_mut().unwrap().record_mut(id).unwrap().transform.pos[0] = x;
            pass(&mut s);
            assert_eq!((s.world().unwrap().spawned().len(), s.group_held(&[id])), (usize::from(x == 0.0), false));
        }

        // Sent home.
        let home = crate::vehicle::FromWorkbench { home: Transform::default(), stood: None, zone_id: None, area: Vec::new(), place: [0.0; 3], packed: Default::default() };
        s.world.as_mut().unwrap().set_workbench(id, home);
        assert!(sit(&mut s, bob));
        tick(&mut s, &cfg, 2, 43, &[other(29, [&id.to_le_bytes()[..], &[0]].concat())]);
        assert!(!s.group_held(&[id]));
    }

    /// `sub_1404D1D20`: a mod's tile with a pump. The vehicle is the
    /// nearest static one within 100 m, and stays it.
    #[test]
    fn a_tiles_fluid_marker_trades_with_the_static_vehicle_next_to_it() {
        const DIESEL: u32 = 1;
        let pump = |sell: bool, money: u32, change: fn(&mut ServerConfig)| {
            let (mut s, cfg) = career(money, change);
            for (id, x, is_static) in [(1, 500.0, false), (2, 560.0, true), (3, 530.0, true), (4, 900.0, true)] {
                let world = s.world.as_mut().unwrap();
                assert_eq!(world.spawn_vehicle("small", crate::vehicle::tests::small(1).definition, Transform::default()).id, id);
                let v = world.spawned_mut().last_mut().unwrap();
                v.definition.is_static = is_static;
                v.transform.pos = [x, 0.0, 0.0];
                let mut logic = sw_core::logic::Logic::default();
                let mut full = Volume::empty(100.0);
                full.vol[DIESEL as usize] += 10.0;
                full.total += 10.0;
                logic.drive_mut().fluids.compartments.push(Compartment { body: 0, v: full, around: Blend::COMPARTMENT, centre: [0.0; 3], low: [0; 3], high: [0; 3], walls: [[0; 3]; 2], state: usize::MAX });
                v.logic = Some(logic);
            }
            let mut tiles = crate::tiles::Tiles::default();
            let marker = sw_core::tile_scene::FluidMarker { at: [510.0, 3.0, 0.0], fluid: DIESEL, sell };
            tiles.trades.push(crate::tiles::FluidTrade { tile: (0, 0), marker, vehicle: 0, active: true, look: true });
            s.tiles = Some(tiles);
            (s, cfg)
        };
        let diesel = |s: &Sessions, id: u32| s.world().unwrap().record(id).unwrap().logic.as_ref().unwrap().drive().fluids.compartments[0].v.vol[DIESEL as usize];
        let run = |s: &mut Sessions, cfg: &ServerConfig| {
            let mut told = Vec::new();
            for _ in 0..2 {
                let out = tick(s, cfg, 2, 43, &[]);
                assert!(of_type(&out, 1, 98).is_empty());
                assert_eq!(of_type(&out, 1, 54), of_type(&out, 2, 54));
                told.extend(all_events(&out, 1).into_iter().filter(|e| matches!(e, Event::PurchaseFuelFromVehicle { .. })));
            }
            told
        };
        let event = |amount: f32, price: i32| Event::PurchaseFuelFromVehicle { vehicle_id: 3, body_index: 0, compartment: 0, amount, price, fluid: DIESEL, position: [510.0, 3.0, 0.0] };

        // Bought: 0.1 l for 1 a tick, until the money is gone.
        let (mut s, cfg) = pump(false, 1, |_| {});
        assert_eq!(run(&mut s, &cfg), [event(0.1, 1)]);
        assert_eq!((s.money, s.research), (0, 7));
        assert!((diesel(&s, 3) - 10.1).abs() < 1e-4 && diesel(&s, 2) == 10.0 && diesel(&s, 1) == 10.0);
        // Sold.
        let (mut s, cfg) = pump(true, 0, |_| {});
        assert_eq!(run(&mut s, &cfg), [event(-0.1, -1), event(-0.1, -1)]);
        assert_eq!(s.money, 2);
        assert!((diesel(&s, 3) - 9.8).abs() < 1e-4);
        // Free fuel is told as free; money without end is told a price and
        // not touched.
        let (mut s, cfg) = pump(false, 5, |c| c.infinite_fuel = true);
        assert_eq!(run(&mut s, &cfg), [event(0.1, 0), event(0.1, 0)]);
        assert_eq!(s.money, 5);
        let (mut s, cfg) = pump(false, 5, |c| c.infinite_money = true);
        assert_eq!(run(&mut s, &cfg), [event(0.1, 1), event(0.1, 1)]);
        assert_eq!(s.money, 5);
        // The tile let go: nothing.
        s.tiles.as_mut().unwrap().trades[0].active = false;
        assert_eq!(run(&mut s, &cfg), []);
    }
}
