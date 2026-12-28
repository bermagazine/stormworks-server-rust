//! Which torque connections of a vehicle are joined into islands.
//!
//! The rule is the original's loader's (`sub_1403B1F70`, pass 1;
//! `reference/notes/vehicle_state_layout.md`, 2.2): a torque connection is
//! a node of kind 2 with a round face of the component that passes torque
//! at the same place, looking the same way. Two connections that face each
//! other, or are joined by a chain of pipe pieces (class 6), are in one
//! island; a connection with nothing at its other end is in none. Islands
//! never span bodies, and come body after body in the order of their
//! first connection - which is the order of `t_island_<n>` in a vehicle's
//! state.
//!
//! [`crate::state`] counts the same islands for the state's layout, and
//! refuses a vehicle it cannot lay out for certain. This works for every
//! vehicle: what must drive has to be joined whether or not clients can
//! be told the state of its lamps. Where two components are in one cell
//! the earlier one has it, as in the original.

use std::collections::VecDeque;
use crate::hash::HashMap;
use std::sync::Arc;

use super::torque::NONE;
use crate::blueprint::{Blueprint, ComponentPlan};
use crate::definition::{Catalog, ComponentDefinition, CLASS_MICROPROCESSOR};

/// What passes torque: `trans_type` of a face, and the kind of a node.
const TORQUE_FACE: u32 = 1;
pub(crate) const TORQUE_NODE: u32 = 2;
/// A round face.
const ROUND: u32 = 3;
/// Classes that are no parts of networks (blocks), that have no slots,
/// and the pipe pieces.
const INERT: [u32; 2] = [0, 9];
const SLOTLESS: [u32; 3] = [3, 6, 19];
const CLASS_PIPE: u32 = 6;
/// Pivots and winches come in two halves; a half has one torque slot, for
/// its first torque node.
const JOINTS: [u32; 2] = [7, 20];

/// The torque islands of a vehicle.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Shafts {
    /// How many islands there are.
    pub islands: usize,
    /// The connections that are in one: body, component, which of the
    /// component's torque nodes (counted among its nodes of kind 2), and
    /// the island.
    joined: Vec<(u32, u32, u32, u32)>,
}

fn facing(orientation: u32) -> [i32; 3] {
    match orientation {
        1 => [-1, 0, 0],
        2 => [0, 1, 0],
        3 => [0, -1, 0],
        4 => [0, 0, 1],
        5 => [0, 0, -1],
        _ => [1, 0, 0],
    }
}

/// A direction of a component's definition in the body's grid.
fn turned(component: &ComponentPlan, direction: [i32; 3]) -> [i32; 3] {
    let (to, from) = (component.place(direction), component.position);
    [to[0] - from[0], to[1] - from[1], to[2] - from[2]]
}

impl Shafts {
    /// The islands of a vehicle as built. Components of kinds the catalog
    /// does not have are as if not there.
    pub fn of(plan: &Blueprint, catalog: &mut Catalog) -> Shafts {
        let mut shafts = Shafts::default();
        for (b, body) in plan.bodies.iter().enumerate() {
            let kinds: Vec<Option<Arc<ComponentDefinition>>> = body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect();
            // Which component is in each cell.
            let mut cells: HashMap<[i32; 3], u32> = HashMap::default();
            for (index, (component, kind)) in body.components.iter().zip(&kinds).enumerate() {
                let Some(kind) = kind else { continue };
                if kind.class == CLASS_MICROPROCESSOR {
                    let [width, length] = component.chip.unwrap_or([1, 1]).map(|n| n.clamp(1, 64) as i32);
                    for x in 0..width {
                        for z in 0..length {
                            cells.entry(component.place([x, 0, z])).or_insert(index as u32);
                        }
                    }
                } else {
                    for voxel in &kind.voxels {
                        cells.entry(component.place(voxel.position)).or_insert(index as u32);
                    }
                }
            }
            // The connections, in the components' order: where, which way,
            // whose, and which of its torque nodes.
            let mut ports: Vec<([i32; 3], [i32; 3], u32, u32)> = Vec::new();
            for (index, (component, kind)) in body.components.iter().zip(&kinds).enumerate() {
                let Some(kind) = kind else { continue };
                if INERT.contains(&kind.class) || SLOTLESS.contains(&kind.class) {
                    continue;
                }
                for surface in kind.surfaces.iter().filter(|s| s.shape == ROUND && s.trans_type == TORQUE_FACE) {
                    let towards = turned(component, facing(surface.orientation));
                    // The last torque node that is here and looks this way.
                    let (mut found, mut rank) = (None, 0);
                    for (node, orientation) in kind.nodes.iter().zip(&kind.node_orientations) {
                        if node.kind == TORQUE_NODE {
                            if node.position == surface.position && turned(component, facing(*orientation)) == towards {
                                found = Some(rank);
                            }
                            rank += 1;
                        }
                    }
                    match found {
                        Some(rank) if JOINTS.contains(&kind.class) && rank >= 1 => {}
                        Some(rank) => ports.push((component.place(surface.position), towards, index as u32, rank)),
                        None => {}
                    }
                }
            }
            let mut waiting: VecDeque<usize> = (0..ports.len()).collect();
            let mut search: VecDeque<([i32; 3], [i32; 3])> = VecDeque::new();
            let mut pipes: Vec<u32> = Vec::new();
            let mut members: Vec<usize> = Vec::new();
            while let Some(first) = waiting.pop_front() {
                members.clear();
                members.push(first);
                search.clear();
                pipes.clear();
                search.push_back((ports[first].0, ports[first].1));
                while let Some((from, towards)) = search.pop_front() {
                    let cell = [from[0] + towards[0], from[1] + towards[1], from[2] + towards[2]];
                    let against = towards.map(|v| -v);
                    let Some(&index) = cells.get(&cell) else { continue };
                    let (component, Some(kind)) = (&body.components[index as usize], &kinds[index as usize]) else { continue };
                    if kind.class == CLASS_PIPE {
                        if pipes.contains(&index) {
                            continue;
                        }
                        pipes.push(index);
                        // In through one round face, out through the others.
                        let round = || kind.surfaces.iter().enumerate().filter(|(_, s)| s.shape == ROUND);
                        if let Some((entry, _)) = round().find(|(_, s)| turned(component, facing(s.orientation)) == against) {
                            search.extend(round().filter(|(i, _)| *i != entry).map(|(_, s)| (cell, turned(component, facing(s.orientation)))));
                        }
                    } else if let Some(place) = waiting.iter().position(|p| (ports[*p].0, ports[*p].1) == (cell, against)) {
                        members.push(waiting.remove(place).expect("just found"));
                    }
                }
                // A connection with nothing at its other end is no island.
                if members.len() >= 2 {
                    for &port in &members {
                        shafts.joined.push((b as u32, ports[port].2, ports[port].3, shafts.islands as u32));
                    }
                    shafts.islands += 1;
                }
            }
        }
        shafts
    }

    /// The island a torque node of a component is in: `rank` counts the
    /// component's nodes of kind 2. [`NONE`] for one that is in none.
    pub fn island(&self, body: usize, component: usize, rank: u32) -> u32 {
        let wanted = (body as u32, component as u32, rank);
        self.joined.iter().find(|j| (j.0, j.1, j.2) == wanted).map_or(NONE, |j| j.3)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{LogicNode, Surface, Voxel};

    /// A part of one voxel with a torque node out of each of the given
    /// faces, or (as a pipe) only the faces.
    fn part(class: u32, faces: &[u32]) -> ComponentDefinition {
        ComponentDefinition {
            class,
            voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }],
            nodes: if class == CLASS_PIPE { Vec::new() } else { faces.iter().map(|_| LogicNode { is_output: false, kind: 2, position: [0; 3] }).collect() },
            node_orientations: if class == CLASS_PIPE { Vec::new() } else { faces.to_vec() },
            surfaces: faces.iter().map(|&orientation| Surface { position: [0; 3], orientation, rotation: 0, shape: 3, trans_type: 1 }).collect(),
            ..Default::default()
        }
    }

    fn vehicle(bodies: &[&[(&str, [i32; 3])]]) -> Blueprint {
        let mut text = String::from("<vehicle><bodies>");
        for body in bodies {
            text += "<body><components>";
            for (name, [x, y, z]) in *body {
                text += &format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
            }
            text += "</components></body>";
        }
        Blueprint::parse(&(text + "</bodies></vehicle>")).unwrap()
    }

    #[test]
    fn connections_that_meet_are_one_island() {
        let mut catalog = Catalog::empty();
        // A motor with its shaft out of +y, a wheel with its out of -y, a
        // gearbox with one out of each, pipes along y and round a corner.
        catalog.insert("motor", part(31, &[2]));
        catalog.insert("wheel", part(41, &[3]));
        catalog.insert("gearbox", part(33, &[3, 2]));
        catalog.insert("pipe", part(CLASS_PIPE, &[2, 3]));
        catalog.insert("corner", part(CLASS_PIPE, &[3, 0]));
        catalog.insert("side", part(41, &[1]));
        catalog.insert("01_block", ComponentDefinition { voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], ..Default::default() });
        let plan = vehicle(&[
            &[
                // Face to face.
                ("motor", [0, 0, 0]),
                ("wheel", [0, 1, 0]),
                // Through two pipes and a gearbox: two islands.
                ("motor", [5, 0, 0]),
                ("pipe", [5, 1, 0]),
                ("pipe", [5, 2, 0]),
                ("gearbox", [5, 3, 0]),
                ("wheel", [5, 4, 0]),
                // Nothing at the other end; and a block in the way.
                ("motor", [9, 0, 0]),
                ("motor", [12, 0, 0]),
                ("01_block", [12, 1, 0]),
                ("wheel", [12, 2, 0]),
            ],
            // Another body: round a corner. What is in the first body's
            // cells is not met from here.
            &[("motor", [20, 0, 0]), ("corner", [20, 1, 0]), ("side", [21, 1, 0]), ("wheel", [9, 1, 0])],
        ]);
        let shafts = Shafts::of(&plan, &mut catalog);
        assert_eq!(shafts.islands, 4);
        assert_eq!((shafts.island(0, 0, 0), shafts.island(0, 1, 0)), (0, 0));
        // The motor and the gearbox's lower connection; its upper one and
        // the wheel.
        assert_eq!((shafts.island(0, 2, 0), shafts.island(0, 5, 0)), (1, 1));
        assert_eq!((shafts.island(0, 5, 1), shafts.island(0, 6, 0)), (2, 2));
        for alone in [7, 8, 10] {
            assert_eq!(shafts.island(0, alone, 0), NONE);
        }
        assert_eq!((shafts.island(1, 0, 0), shafts.island(1, 2, 0), shafts.island(1, 3, 0)), (3, 3, NONE));
        // A kind the catalog does not have is as if not there.
        let plan = vehicle(&[&[("motor", [0, 0, 0]), ("mod_part", [0, 1, 0]), ("wheel", [0, 1, 0])]]);
        assert_eq!(Shafts::of(&plan, &mut catalog).islands, 1);
    }

    /// Against the game's own files (`SW_GAME_ROM`): the tractor has the
    /// two islands of its recorded state among its torque islands - each
    /// axle's motor with its two wheels
    /// (`reference/notes/vehicle_state_layout.md`, 2.8).
    #[test]
    fn modular_clutch_torque_faces_join_in_the_generic_slot_order() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        catalog.insert("torque_mate", part(31, &[3]));
        for name in ["modular_engine_clutch", "modular_engine_clutch_3x3", "modular_engine_clutch_5x5"] {
            let text = format!(
                r#"<vehicle><bodies><body><components><c d="{name}"><o r="1,0,0,0,1,0,0,0,1"><vp x="0" y="0" z="0"/></o></c><c d="torque_mate"><o r="1,0,0,0,1,0,0,0,1"><vp x="0" y="1" z="0"/></o></c></components></body></bodies></vehicle>"#
            );
            let plan = Blueprint::parse(&text).unwrap();
            let shafts = Shafts::of(&plan, &mut catalog);
            assert_eq!(shafts.islands, 1, "{name}");
            assert_eq!((shafts.island(0, 0, 0), shafts.island(0, 1, 0)), (0, 0), "{name}");
        }
    }

    #[test]
    fn the_tractors_axles_are_islands() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_tractor.xml")).unwrap()).into_owned();
        let plan = Blueprint::parse(&text).unwrap();
        let shafts = Shafts::of(&plan, &mut catalog);
        let of = |name: &str| -> Vec<u32> {
            let parts = plan.bodies[0].components.iter().enumerate().filter(|(_, c)| &*c.definition == name);
            parts.map(|(index, _)| shafts.island(0, index, 0)).collect()
        };
        eprintln!("vehicle tractor: {} torque island(s); motors in {:?}, front wheels in {:?}, rear wheels in {:?}", shafts.islands, of("motor_small"), of("wheel_advanced_3_sus"), of("wheel_advanced_5"));
        assert_eq!((of("motor_small"), of("wheel_advanced_3_sus"), of("wheel_advanced_5")), (vec![0, 1], vec![0, 0], vec![1, 1]));
        // As many as the state's layout has.
        let layout = crate::state::Layout::of(&text, &plan, &mut catalog).unwrap();
        assert_eq!(layout.islands.iter().filter(|i| i.kind == crate::state::Network::Torque).count(), shafts.islands);
    }
}
