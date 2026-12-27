//! The coal vacuums' pass over the world (`sub_1405E7B70`, its last part;
//! `reference/notes/steam.md` 1.7): once a tick, after the vehicles'
//! ticks, each working vacuum's sensor in its turn (every 32 ticks, by its
//! place in the world's list) looks along its segment through every
//! vehicle's grid for a steam part of another coal network that holds a
//! kind its filter lets through, and takes one piece of it.

use sw_core::steam::{Request, NONE};
use sw_proto::Event;

use super::Physics;
use crate::vehicle::{rotate, Vehicle};

/// What the segment of a sensor hits in a vehicle: the steam part in a
/// cell, and how far along the segment it enters the cell.
struct Hit {
    t: f64,
    vehicle: usize,
    body: u32,
    part: u32,
}

/// Where a segment, in a body's voxels, enters the cube of a cell
/// (`sub_1400D96F0` on the cell's box `c - 0.5 .. c + 0.5`, called by
/// the leaf test `sub_1401AE8A0`): 0 when it starts inside, else the
/// share of the segment at which it enters; `None` when it misses.
fn enters(cell: [i32; 3], from: [f64; 3], to: [f64; 3]) -> Option<f64> {
    let (mut low, mut high) = (0.0f64, 1.0f64);
    for i in 0..3 {
        let (min, max) = (f64::from(cell[i]) - 0.5, f64::from(cell[i]) + 0.5);
        let d = to[i] - from[i];
        if d == 0.0 {
            if from[i] < min || from[i] > max {
                return None;
            }
            continue;
        }
        let (mut a, mut b) = ((min - from[i]) / d, (max - from[i]) / d);
        if a > b {
            std::mem::swap(&mut a, &mut b);
        }
        low = low.max(a);
        high = high.min(b);
        if low > high {
            return None;
        }
    }
    Some(low)
}

impl Physics {
    /// The pass. Returns the events 29 for everyone (the host is not among
    /// the original's recipients: the counts are changed here directly);
    /// a splash for a fish is left with the vacuum's steam requests.
    pub(super) fn vacuum_pass(&mut self, vehicles: &mut [Vehicle], tick: u32) -> Vec<Event> {
        let mut told = Vec::new();
        // The world's list: every working sensor, in the order they were
        // made.
        let mut sensors: Vec<(u64, usize, u32)> = Vec::new();
        for (v, vehicle) in vehicles.iter().enumerate() {
            if let Some(logic) = vehicle.logic.as_ref() {
                sensors.extend(logic.steam().vacuums().map(|(part, s)| (s.serial, v, part)));
            }
        }
        if sensors.is_empty() {
            return told;
        }
        sensors.sort_unstable();
        for (index, &(_, v, part)) in sensors.iter().enumerate() {
            // `((CL+4 ^ index) & 0x1F) == 0`, on their low bytes.
            if ((tick as u8) ^ (index as u8)) & 0x1F != 0 {
                continue;
            }
            let id = vehicles[v].id;
            let Some(steam) = vehicles[v].logic.as_mut().map(|l| l.steam_mut()) else { continue };
            steam.set_vacuum_small(part, false);
            let Some(filter) = steam.vacuum_wants(part) else { continue };
            let Some(sensor) = steam.parts[part as usize].vacuum else { continue };
            let own = (id, steam.parts[part as usize].body_index, steam.parts[part as usize].voxel_position);
            let own_network = steam.network(part);
            // Each vehicle in turn, until a piece is taken.
            'vehicles: for w in 0..vehicles.len() {
                let Some(logic) = vehicles[w].logic.as_ref() else { continue };
                let Some(at) = self.bodies.iter().position(|b| b.vehicle == vehicles[w].id) else { continue };
                let body = &self.bodies[at];
                let mut hits: Vec<Hit> = Vec::new();
                for (b, &piece) in body.piece_of.iter().enumerate() {
                    let Some(p) = body.pieces.get(piece) else { continue };
                    let Some(frame) = self.space.frame(p.id) else { continue };
                    let back = [-frame.rotation[0], -frame.rotation[1], -frame.rotation[2], frame.rotation[3]];
                    let local = |x: [f64; 3]| {
                        let r = rotate(back, [0, 1, 2].map(|i| x[i] - frame.centre[i]));
                        [0, 1, 2].map(|i| (r[i] + p.centre[i]) * 4.0)
                    };
                    let (from, to) = (local(sensor.start), local(sensor.end));
                    for (cell, hit_part) in logic.steam().cells_of(b as u32) {
                        if let Some(t) = enters(cell, from, to) {
                            hits.push(Hit { t, vehicle: w, body: b as u32, part: hit_part });
                        }
                    }
                }
                hits.sort_by(|x, y| x.t.total_cmp(&y.t).then(x.body.cmp(&y.body)).then(x.part.cmp(&y.part)));
                for hit in hits {
                    let Some(candidate) = vehicles[hit.vehicle].logic.as_ref().map(|l| l.steam()) else { continue };
                    let Some(cp) = candidate.parts.get(hit.part as usize) else { continue };
                    if (vehicles[hit.vehicle].id, cp.body_index, cp.voxel_position) == own {
                        continue;
                    }
                    let network = candidate.network(hit.part);
                    if network == NONE || (hit.vehicle == v && network == own_network) {
                        continue;
                    }
                    let (c_id, c_body, c_voxel) = (vehicles[hit.vehicle].id, cp.body_index, cp.voxel_position);
                    let Some((kind, left)) = vehicles[hit.vehicle].logic.as_mut().and_then(|l| l.steam_mut().give_up_piece(hit.part, filter)) else { continue };
                    let Some(now) = vehicles[v].logic.as_mut().and_then(|l| l.steam_mut().take_in_piece(part, kind)) else { continue };
                    told.push(Event::SetVehicleHopperLevel { word_10: 0xFFFF, vehicle_id: c_id, body_index: c_body, voxel: c_voxel, level: left as f32, item_kind: kind as u32 });
                    told.push(Event::SetVehicleHopperLevel { word_10: 0xFFFF, vehicle_id: own.0, body_index: own.1, voxel: own.2, level: now as f32, item_kind: kind as u32 });
                    if let Some(steam) = vehicles[v].logic.as_mut().map(|l| l.steam_mut()) {
                        steam.set_vacuum_small(part, kind < 13);
                        if kind >= 13 {
                            steam.requests.push(Request::Splash { at: sensor.start });
                        }
                    }
                    break 'vehicles;
                }
            }
        }
        told
    }
}

/// A piece of coal or ore lying in the world, as the original's list of
/// them (`game+835416`) has it: the object, where it is, its kind.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoosePiece {
    pub id: u32,
    pub at: [f64; 3],
    pub kind: u32,
}

impl Physics {
    /// The hoppers' intake (`sub_1406AC6E0`, its loop over the trigger
    /// zones `a16+200` that case 5 of `sub_14031F410` makes) **[D]**: for
    /// each hopper whose network has room, each piece in the list's order,
    /// while the network has room: a piece of a kind its `ore_filter` lets
    /// through, inside its intake box (bounds included), goes into the
    /// network (one more of its kind), every peer but the host is told with
    /// event 29 (its first word the kind), and the object is taken out of
    /// the world and the list. Returns the objects taken and the events.
    /// The zones' loop over fish (`game+76888`) is not here: the rewrite
    /// has no fish. A kind of 81 or more, which the original would count
    /// past the network's counts, is left alone.
    pub fn hopper_intake(&mut self, vehicles: &mut [Vehicle], pieces: &[LoosePiece]) -> (Vec<u32>, Vec<Event>) {
        let (mut taken, mut told): (Vec<u32>, Vec<Event>) = (Vec::new(), Vec::new());
        if pieces.is_empty() {
            return (taken, told);
        }
        for vehicle in vehicles.iter_mut() {
            let id = vehicle.id;
            let Some(steam) = vehicle.logic.as_mut().map(|l| l.steam_mut()) else { continue };
            let Some(at) = self.bodies.iter().position(|b| b.vehicle == id) else { continue };
            let body = &self.bodies[at];
            for part in 0..steam.parts.len() as u32 {
                let p = &steam.parts[part as usize];
                let Some([low, high]) = p.intake else { continue };
                let (filter, hopper_body, voxel) = (p.ore_filter, p.body_index, p.voxel_position);
                let Some(piece) = body.piece_of.get(hopper_body as usize).and_then(|i| body.pieces.get(*i)) else { continue };
                let Some(frame) = self.space.frame(piece.id) else { continue };
                let back = [-frame.rotation[0], -frame.rotation[1], -frame.rotation[2], frame.rotation[3]];
                for loose in pieces {
                    let Some(c) = steam.c.get(p_network(steam, part)) else { break };
                    if c.pieces() >= c.capacity {
                        break;
                    }
                    if taken.contains(&loose.id) || loose.kind >= 81 {
                        continue;
                    }
                    let lets = if loose.kind < 64 { filter[0] >> loose.kind & 1 != 0 } else { filter[1] >> (loose.kind - 64) & 1 != 0 };
                    if !lets {
                        continue;
                    }
                    let r = rotate(back, [0, 1, 2].map(|i| loose.at[i] - frame.centre[i]));
                    let grid = [0, 1, 2].map(|i| r[i] + piece.centre[i]);
                    if (0..3).any(|i| grid[i] < f64::from(low[i]) || f64::from(high[i]) < grid[i]) {
                        continue;
                    }
                    let Some(now) = steam.take_in_piece(part, loose.kind as usize) else { continue };
                    told.push(Event::SetVehicleHopperLevel { word_10: loose.kind as u16, vehicle_id: id, body_index: hopper_body, voxel, level: now as f32, item_kind: loose.kind });
                    taken.push(loose.id);
                }
            }
        }
        (taken, told)
    }
}

/// The place of a part's coal network in its vehicle's list.
fn p_network(steam: &sw_core::steam::Steam, part: u32) -> usize {
    steam.network(part) as usize
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_proto::Transform;

    /// A static vehicle: a coal vacuum on a duct (one network, empty) and,
    /// above the vacuum's mouth but joined to nothing, a hopper that the
    /// first spawn fills. Switched on with the game's infinite batteries,
    /// the vacuum takes one piece in at the pass of tick 32 (its place 0
    /// in the world's list) and none before; both new counts are told.
    #[test]
    fn a_vacuum_takes_a_piece_from_the_hopper_in_front_of_it() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
        let up = "r=\"1,0,0,0,1,0,0,0,1\"";
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>\
             <c d=\"steam_coal_vacuum\"><o {up}><vp/></o></c>\
             <c d=\"steam_coal_duct\"><o {up} coal_fill=\"0\"><vp y=\"-2\"/></o></c>\
             <c d=\"steam_coal_hopper\"><o {up}><vp y=\"4\"/></o></c>\
             </components></body></bodies></vehicle>"
        );
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
        let logic = definition.logic.take();
        let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, 20.0, 0.0], ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(5) }];
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let counts = |vehicles: &[Vehicle]| {
            let steam = vehicles[0].logic.as_ref().unwrap().steam();
            steam.c.iter().map(|c| c.counts[0]).collect::<Vec<_>>()
        };
        let networks = vehicles[0].logic.as_ref().unwrap().steam().parts.iter().map(|p| p.c).collect::<Vec<_>>();
        assert_eq!(networks, [0, 0, 1], "the vacuum and the duct share one; the hopper has its own");
        assert_eq!(counts(&vehicles), [0, 27]);
        let mut told = Vec::new();
        for tick in 1..=40u32 {
            let logic = vehicles[0].logic.as_mut().unwrap();
            let switch = logic.steam().parts[0].bool_in as usize;
            logic.values_mut().0[switch] = true;
            physics.tick_logic(&mut vehicles, tick);
            let events: Vec<Event> = physics.step(&mut vehicles, tick).into_iter().filter(|e| matches!(e, Event::SetVehicleHopperLevel { .. })).collect();
            if !events.is_empty() {
                told.push((tick, events));
            }
        }
        assert_eq!(counts(&vehicles), [1, 26]);
        assert_eq!(told.len(), 1);
        assert_eq!(told[0].0, 32);
        assert_eq!(
            told[0].1,
            [
                Event::SetVehicleHopperLevel { word_10: 0xFFFF, vehicle_id: 5, body_index: 0, voxel: [0, 4, 0], level: 26.0, item_kind: 0 },
                Event::SetVehicleHopperLevel { word_10: 0xFFFF, vehicle_id: 5, body_index: 0, voxel: [0, 0, 0], level: 1.0, item_kind: 0 },
            ]
        );
    }

    #[test]
    fn a_segment_enters_a_cell_where_it_crosses_its_face() {
        // From inside: at once.
        assert_eq!(enters([0, 0, 0], [0.0, 0.2, 0.0], [0.0, 1.2, 0.0]), Some(0.0));
        // From below, crossing y = -0.5 a quarter of the way.
        assert_eq!(enters([0, 0, 0], [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]), Some(0.25));
        // Beside it, or short of it: no.
        assert_eq!(enters([0, 0, 0], [0.6, -1.0, 0.0], [0.6, 1.0, 0.0]), None);
        assert_eq!(enters([0, 0, 0], [0.0, -2.0, 0.0], [0.0, -1.0, 0.0]), None);
    }
}
