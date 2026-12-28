//! The world's mineral deposits on the server (`sw_core::minerals`,
//! `reference/notes/steam.md` 1.7): taken from what the world tells a
//! joining client (event 65's fifth blob, the mineral manager's
//! serializer), dug by the class-53 drills once a tick after the physics
//! step (`sub_1405E73A0`), grown back every 18000 ticks (`sub_1404F34E0`),
//! and given back in event 65 as they are now to whoever joins later.

use super::*;
use sw_core::hazards::Contamination;
use sw_core::minerals::{Dug, Minerals, Sensor};

/// Event 65's blob that carries the deposits. The peers told of them are
/// those in the game; the original's own (host) peer, which it leaves out
/// of events 172 (`peer+160`), is not among this server's peers.
const BLOB: usize = 4;

impl Sessions {
    /// The deposits of the world, from its recorded event 65; none when it
    /// has none.
    pub(super) fn minerals_from_world(&mut self) {
        let blobs = self.world.as_ref().and_then(|w| w.recorded(65)).and_then(|b| Event::decode_body(65, &mut sw_proto::Reader::new(b))).and_then(|e| match e {
            Event::LoadEnvState { blobs } => Some(blobs),
            _ => None,
        });
        self.minerals = Minerals::new(blobs.as_ref().and_then(|b| Minerals::read_blob(&b[BLOB])).unwrap_or_default());
        // The oil deposits, the third array of the first blob.
        self.oil = blobs.as_ref().and_then(|b| sw_core::oil::Oil::read_blob(&b[0])).unwrap_or_default();
        // The contaminated places, its second.
        self.contamination = blobs.as_ref().and_then(|b| sw_core::hazards::read_blob(&b[0])).unwrap_or_default();
    }

    /// The deposits of the world.
    pub fn minerals(&self) -> &Minerals {
        &self.minerals
    }

    /// The drills' pass and the regrowth, once a tick.
    pub(super) fn mineral_tick(&mut self) {
        if let Some(world) = self.world.as_mut() {
            let told = drill_pass(&mut self.minerals, world.spawned_mut(), self.arid_dlc);
            for event in &told {
                self.tell_everyone(event);
            }
        }
        for (index, count) in self.minerals.regrow() {
            self.tell_everyone(&Event::SyncMineralDeposit { index, count });
        }
    }
}

/// `sub_1405E73A0` on the host: the drills' sensors in the order they
/// were made (the ring `game+761640`), the deposits dug
/// ([`Minerals::dig`]); a tip in a deposit marks its drill, a piece
/// taken is event 172 to the peers, and goes into the drill's network
/// (event 29 with one more of its kind than the network holds now, to
/// every peer; the host's own copy takes it after the pass, as it
/// handles its own event) or, with the network full, is request 96 put
/// to the server itself. Returns the events for the peers.
pub fn drill_pass(minerals: &mut Minerals, vehicles: &mut [crate::vehicle::Vehicle], arid: bool) -> Vec<Event> {
    let mut told = Vec::new();
    let mut drills: Vec<(u64, usize, u32, Sensor)> = Vec::new();
    for (v, vehicle) in vehicles.iter().enumerate() {
        if let Some(logic) = vehicle.logic.as_ref() {
            drills.extend(logic.steam().drills().map(|(part, serial, sensor)| (serial, v, part, sensor)));
        }
    }
    if drills.is_empty() || minerals.deposits.is_empty() {
        return told;
    }
    drills.sort_unstable_by_key(|d| d.0);
    let sensors: Vec<Sensor> = drills.iter().map(|d| d.3).collect();
    let dug = minerals.dig(&sensors, arid, sw_core::fish::crt_rand);
    let mut host = Vec::new();
    for d in dug {
        match d {
            Dug::Hit { sensor } => {
                let (_, v, part, _) = drills[sensor];
                if let Some(logic) = vehicles[v].logic.as_mut() {
                    logic.steam_mut().set_drill_hit(part);
                }
            }
            Dug::Count { index, count } => told.push(Event::SyncMineralDeposit { index, count }),
            Dug::Into { sensor, kind } => {
                let (_, v, part, _) = drills[sensor];
                let vehicle_id = vehicles[v].id;
                let Some(steam) = vehicles[v].logic.as_ref().map(|l| l.steam()) else {
                    continue;
                };
                let Some(held) = steam.held(part, kind as usize) else {
                    continue;
                };
                let p = &steam.parts[part as usize];
                let level = (held + 1) as f32;
                told.push(Event::SetVehicleHopperLevel {
                    word_10: 0xFFFF,
                    vehicle_id,
                    body_index: p.body_index,
                    voxel: p.voxel_position,
                    level,
                    item_kind: kind as u32,
                });
                host.push((v, p.body_index, p.voxel_position, level, kind as u32));
            }
            Dug::Thrown { sensor, at, velocity, kind } => {
                let (_, v, _, _) = drills[sensor];
                if let Some(logic) = vehicles[v].logic.as_mut() {
                    logic.steam_mut().requests.push(sw_core::steam::Request::Coal { at, velocity, kind: kind as u32 });
                }
            }
        }
    }
    for (v, body, voxel, level, kind) in host {
        if let Some(logic) = vehicles[v].logic.as_mut() {
            logic.apply_hopper_level(body, voxel, level, kind);
        }
    }
    told
}

/// Event 65 (its body) with its fifth blob made from the mineral
/// deposits there are now and the oil deposits and contaminated places of
/// its first; a blob this server could not read stays as it was.
pub(super) fn env_with_minerals(body: &[u8], minerals: &Minerals, oil: &sw_core::oil::Oil, contamination: &[Contamination]) -> Option<PoolItem> {
    let Some(Event::LoadEnvState { mut blobs }) = Event::decode_body(65, &mut sw_proto::Reader::new(body)) else {
        return None;
    };
    if Minerals::read_blob(&blobs[BLOB]).is_some() {
        blobs[BLOB] = minerals.write_blob();
    }
    if let Some(first) = oil.write_blob(&blobs[0]).and_then(|first| sw_core::hazards::write_blob(&first, contamination)) {
        blobs[0] = first;
    }
    Event::LoadEnvState { blobs }.to_item().ok()
}

/// Event 65 as the world is now: its fish ([`fish::env_with_wildlife`]),
/// its mineral and oil deposits, its contaminated places. What a joining
/// client is told and what a save keeps.
pub(super) fn env_now(world: &World, wildlife: &sw_core::fish::Wildlife, minerals: &Minerals, oil: &sw_core::oil::Oil, contamination: &[Contamination]) -> Option<PoolItem> {
    let fish = fish::env_with_wildlife(world, wildlife);
    let body = fish.as_ref().map(|f| &f.body[..]).or_else(|| world.recorded(65))?;
    env_with_minerals(body, minerals, oil, contamination)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::Physics;
    use crate::vehicle::Vehicle;
    use sw_core::minerals::Deposit;
    use sw_proto::Transform;

    /// A mineral drill on its own (a coal network of no room) at a deposit
    /// whose countdown has run out: the pass marks the drill, takes a piece
    /// (event 172) and, the network being full, throws it out of the drill
    /// along the deposit's up (request 96 among the drill's requests).
    #[test]
    fn a_drill_with_no_room_throws_the_ore_it_digs() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
        let text = "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>             <c d=\"mineral_drill\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c>             </components></body></bodies></vehicle>";
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
        let logic = definition.logic.take();
        let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, 20.0, 0.0], ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(5) }];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        physics.tick_logic(&mut vehicles, 1);
        let (_, _, sensor) = vehicles[0].logic.as_ref().unwrap().steam().drills().next().expect("the drill has a sensor");
        assert!(sensor.full);
        let mut matrix = [0.0; 16];
        for i in 0..4 {
            matrix[i * 5] = 1.0;
        }
        matrix[12..15].copy_from_slice(&sensor.tip);
        let mut minerals = Minerals::new(vec![Deposit { matrix, kind: 5, count: 3, timer: 0.0 }]);
        let told = drill_pass(&mut minerals, &mut vehicles, false);
        assert_eq!(told, [Event::SyncMineralDeposit { index: 0, count: 2 }]);
        let logic = vehicles[0].logic.as_mut().unwrap();
        assert!(logic.steam().parts[0].drill_hit);
        let requests = logic.take_steam_requests();
        assert_eq!(requests.len(), 1);
        let sw_core::steam::Request::Coal { at, velocity, kind } = requests[0] else { panic!("{requests:?}") };
        assert_eq!(kind, 5);
        let dir = [0, 1, 2].map(|i| sensor.tip[i] - sensor.start[i]);
        assert!((0..3).all(|i| (at[i] - (sensor.start[i] + dir[i] * 0.5)).abs() < 1e-9), "{at:?}");
        assert!(velocity[0] == 0.0 && velocity[2] == 0.0 && (3.25..=7.75).contains(&velocity[1]), "{velocity:?}");
        assert_eq!(minerals.deposits[0].timer, sw_core::minerals::COUNTDOWN);
    }
}
