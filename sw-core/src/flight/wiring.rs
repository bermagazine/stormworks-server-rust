//! What of a vehicle's plan joins its flying parts to each other, worked
//! out once when the vehicle's logic is built: which jet parts hand air to
//! which ([`jets`]), and which parts of a solid rocket burn one island of
//! fuel ([`rockets`]).

use crate::hash::HashMap;
use std::sync::Arc;

use crate::blueprint::Blueprint;
use crate::definition::{Catalog, ComponentDefinition};
use crate::drive::Mount;
use crate::flight::attributes::{CLASS_JET, CLASS_ROCKET, JET_DUCT, ROCKET_BODY, ROCKET_NOZZLE};
use crate::flight::jet::{self, Chain, Fitting, PartParams};
use crate::flight::rocket::Island;

/// The jet parts of a vehicle: one [`Chain`] for each body that has any,
/// and where each part is in which.
#[derive(Debug, Clone, Default)]
pub struct Jets {
    pub chains: Vec<(u32, Chain)>,
    /// (body, component) -> (chain, part in it).
    pub places: HashMap<(usize, usize), (u32, u32)>,
}

fn kinds(plan: &Blueprint, catalog: &mut Catalog, b: usize) -> Vec<Option<Arc<ComponentDefinition>>> {
    plan.bodies[b].components.iter().map(|c| catalog.get(&c.definition).ok()).collect()
}

/// The jets of a vehicle (`sub_1403C31F0`, `sub_1403C35F0`): per body, its
/// parts of class 34 but the ducts, in the components' order, joined
/// where a face toward the exhaust meets a face toward the intake,
/// straight or through ducts.
pub fn jets(plan: &Blueprint, catalog: &mut Catalog) -> Jets {
    let mut jets = Jets::default();
    for (b, body) in plan.bodies.iter().enumerate() {
        let kinds = kinds(plan, catalog, b);
        let fitted: Vec<usize> = (0..body.components.len()).filter(|c| kinds[*c].as_ref().is_some_and(|k| k.class == CLASS_JET)).collect();
        if fitted.is_empty() {
            continue;
        }
        let mut cells: HashMap<[i32; 3], usize> = HashMap::default();
        for (f, &c) in fitted.iter().enumerate() {
            let kind = kinds[c].as_ref().expect("fitted");
            for voxel in &kind.voxels {
                cells.entry(body.components[c].place(voxel.position)).or_insert(f);
            }
        }
        let fittings: Vec<Fitting> = fitted
            .iter()
            .map(|&c| {
                let kind = kinds[c].as_ref().expect("fitted");
                let component = &body.components[c];
                Fitting {
                    kind: kind.flight.jet_engine_component_type,
                    voxel: component.position,
                    rotation: component.rotation,
                    prev: &kind.flight.jet_engine_connections_prev,
                    next: &kind.flight.jet_engine_connections_next,
                }
            })
            .collect();
        let links = jet::links(&fittings, |cell| cells.get(&cell).copied());
        // Ducts are no parts: the parts' places among the fittings.
        let mut part_of = vec![u32::MAX; fitted.len()];
        let mut params = Vec::new();
        let chain = jets.chains.len() as u32;
        for (f, &c) in fitted.iter().enumerate() {
            let kind = kinds[c].as_ref().expect("fitted");
            if kind.flight.jet_engine_component_type == JET_DUCT {
                continue;
            }
            let component = &body.components[c];
            let mount = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
            part_of[f] = params.len() as u32;
            jets.places.insert((b, c), (chain, params.len() as u32));
            params.push(PartParams::new(kind.flags, &kind.drive, &kind.flight, &mount));
        }
        let links: Vec<(u32, u32)> = links
            .iter()
            .map(|&(a, b)| (part_of[a as usize], part_of[b as usize]))
            .filter(|(a, b)| *a != u32::MAX && *b != u32::MAX)
            .collect();
        jets.chains.push((b as u32, Chain::new(params, &links)));
    }
    jets
}

/// The solid rockets of a vehicle: an island of fuel for each nozzle, and
/// which island each part of a rocket is in.
#[derive(Debug, Clone, Default)]
pub struct Rockets {
    pub islands: Vec<Island>,
    /// (body, component) -> island.
    pub member_of: HashMap<(usize, usize), u32>,
    /// (body, component) of the nozzle each island was made for: the only
    /// part that burns it.
    pub seeds: Vec<(usize, usize)>,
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

/// The fuel islands of solid rockets (`sub_1403CCC80`, `sub_1403C2380`;
/// `vehicle_state_layout.md`, 2.6): for each nozzle that is in none yet, an
/// island of it and of every part of class 47 reached from it through
/// couplings that face each other and fit (same `coupling_type`, genders
/// that go together); its fuel is `d0 * d1 * d0` of the nozzle and of
/// every fuel body or fins among them, and `fuel_factor` the nozzle's.
/// Alignment of couplings is not asked about: none of the game's rocket
/// couplings requires it.
pub fn rockets(plan: &Blueprint, catalog: &mut Catalog) -> Rockets {
    let mut rockets = Rockets::default();
    for (b, body) in plan.bodies.iter().enumerate() {
        let kinds = kinds(plan, catalog, b);
        let parts: Vec<usize> = (0..body.components.len()).filter(|c| kinds[*c].as_ref().is_some_and(|k| k.class == CLASS_ROCKET)).collect();
        if !parts.iter().any(|c| kinds[*c].as_ref().is_some_and(|k| k.flight.rocket_type == ROCKET_NOZZLE)) {
            continue;
        }
        let mut cells: HashMap<[i32; 3], usize> = HashMap::default();
        for &c in &parts {
            for voxel in &kinds[c].as_ref().expect("a rocket part").voxels {
                cells.entry(body.components[c].place(voxel.position)).or_insert(c);
            }
        }
        // Where each coupling is, and the cell it reaches into.
        let reach = |c: usize, k: usize| {
            let component = &body.components[c];
            let coupling = &kinds[c].as_ref().expect("a rocket part").couplings[k];
            let at = component.place(coupling.position);
            let to = component.place([0, 1, 2].map(|i| coupling.position[i] + facing(coupling.orientation)[i]));
            (at, to)
        };
        let partners = |c: usize| -> Vec<usize> {
            let mine = kinds[c].as_ref().expect("a rocket part");
            let mut found = Vec::new();
            for k in 0..mine.couplings.len() {
                let (at, into) = reach(c, k);
                let Some(&other) = cells.get(&into) else { continue };
                if other == c {
                    continue;
                }
                let theirs = kinds[other].as_ref().expect("a rocket part");
                let fits = (0..theirs.couplings.len()).any(|t| {
                    let c2 = &theirs.couplings[t];
                    let (their_at, their_into) = reach(other, t);
                    c2.kind == mine.couplings[k].kind
                        && matches!((c2.gender, mine.couplings[k].gender), (0, _) | (_, 0) | (1, 2) | (2, 1))
                        && their_at == into
                        && their_into == at
                });
                if fits {
                    found.push(other);
                }
            }
            found
        };
        for &seed in &parts {
            let kind = kinds[seed].as_ref().expect("a rocket part");
            if kind.flight.rocket_type != ROCKET_NOZZLE || rockets.member_of.contains_key(&(b, seed)) {
                continue;
            }
            let island = rockets.islands.len() as u32;
            let (mut members, mut next) = (vec![seed], 0);
            rockets.member_of.insert((b, seed), island);
            while let Some(&member) = members.get(next) {
                next += 1;
                for other in partners(member) {
                    if let std::collections::hash_map::Entry::Vacant(free) = rockets.member_of.entry((b, other)) {
                        free.insert(island);
                        members.push(other);
                    }
                }
            }
            let sizes = members.iter().filter_map(|&m| {
                let flight = &kinds[m].as_ref().expect("a rocket part").flight;
                (m == seed || flight.rocket_type == ROCKET_BODY).then_some((flight.door_side_dist, flight.door_up_dist))
            });
            let fuel_factor = plan.drive(b, seed).fuel_factor.unwrap_or(1.0);
            rockets.islands.push(Island::new(fuel_factor, sizes));
            rockets.seeds.push((b, seed));
        }
    }
    rockets
}
