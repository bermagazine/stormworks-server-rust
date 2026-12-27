//! What the collision shapes of real vehicles cost: how many pieces a
//! vehicle's shape is made of, how long making it takes, and how long a
//! step of the world takes with the vehicle resting on the ground and with
//! two of them on each other.
//!
//! Point `SW_DUMP_DIR` at a folder of vehicles as clients sent them
//! (`spawn-*.bin`) and `SW_GAME_ROM` at the game's `rom` folder, and run
//! with `--ignored`: the steps of a large vehicle take a while.

use std::time::{Duration, Instant};

use sw_core::blueprint::Blueprint;
use sw_core::definition::Catalog;
use sw_core::hull::Hull;
use sw_core::mass::BodyMass;
use sw_core::space::Space;

/// How high the test ground lies: clear of the sea.
const GROUND: f64 = 5.0;
const IDENTITY: [f32; 4] = [0.0, 0.0, 0.0, 1.0];

fn files(dump: &str) -> Vec<std::path::PathBuf> {
    let mut files = Vec::new();
    let mut folders = vec![std::path::PathBuf::from(dump)];
    while let Some(folder) = folders.pop() {
        for entry in std::fs::read_dir(&folder).unwrap().flatten() {
            let path = entry.path();
            if path.is_dir() {
                folders.push(path);
            } else if path.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("spawn-") && n.ends_with(".bin")) {
                files.push(path);
            }
        }
    }
    files.sort();
    files
}

/// A square of ground, `half` metres each way from the origin.
fn ground(space: &mut Space, half: f64) {
    let (a, b, c, d) = ([-half, GROUND, -half], [half, GROUND, -half], [half, GROUND, half], [-half, GROUND, half]);
    space.add_ground(&[a, c, b, a, d, c]);
}

/// The mean time of `ticks` steps.
fn steps(space: &mut Space, ticks: usize) -> Duration {
    let start = Instant::now();
    for _ in 0..ticks {
        space.step();
    }
    start.elapsed() / ticks.max(1) as u32
}

#[test]
#[ignore]
fn what_the_shapes_of_recorded_vehicles_cost() {
    let (Ok(dump), Ok(rom)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_DUMP_DIR and SW_GAME_ROM are not both set: nothing checked");
        return;
    };
    let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
    for file in files(&dump) {
        let sent = std::fs::read(&file).unwrap();
        let Ok(t) = sw_core::binary::to_xml_as(&sent, &mut |name| catalog.get(name).ok().map(|d| sw_core::classes::Sort::of(&d))) else {
            continue;
        };
        let plan = Blueprint::parse(&t.xml).unwrap();
        let start = Instant::now();
        let Ok(weighed) = plan.bodies.iter().map(|b| BodyMass::of(b, &mut catalog)).collect::<Result<Vec<_>, _>>() else { continue };
        let weighed_in = start.elapsed();
        let Some(hull) = Hull::of(&weighed) else { continue };
        let hull_in = start.elapsed() - weighed_in;
        let solid = hull.solid;
        let name = file.file_name().unwrap().to_string_lossy().into_owned();

        // Resting on the ground.
        let half = 20.0 + [0, 2].map(|i| f64::from(hull.bounds.1[i] - hull.bounds.0[i] + 1) * 0.25).into_iter().fold(0.0, f64::max);
        let mut space = Space::new();
        ground(&mut space, half);
        let lowest = f64::from(hull.bounds.0[1]) * 0.25 - 0.125;
        let height = f64::from(hull.bounds.1[1] - hull.bounds.0[1] + 1) * 0.25;
        let start = Instant::now();
        let body = space.add_vehicle(&hull, [0.0, GROUND + 0.05 - lowest, 0.0], IDENTITY, false);
        let added_in = start.elapsed();
        let falling = steps(&mut space, 60);
        let resting = steps(&mut space, 60);
        let at = space.frame(body).map(|f| f.centre[1]).unwrap_or(f64::NAN);

        // A second one dropped on it.
        let mut space = Space::new();
        ground(&mut space, half);
        space.add_vehicle(&hull, [0.0, GROUND + 0.05 - lowest, 0.0], IDENTITY, false);
        space.add_vehicle(&hull, [0.3, GROUND + 0.1 + height - lowest, 0.2], IDENTITY, false);
        let _ = steps(&mut space, 40);
        let touching = steps(&mut space, 60);
        eprintln!(
            "physics: shape cost {name}: {solid} solid voxels, {} pieces ({} boxes, {} slopes); weighed in {:.1} ms, hull in {:.1} ms, \
             body in {:.1} ms; a step: falling {:.2} ms, resting {:.2} ms (centre at {at:.2} m), two touching {:.2} ms",
            hull.regions.len(),
            hull.boxes.len(),
            hull.regions.iter().filter(|r| r.points.is_some()).count(),
            weighed_in.as_secs_f64() * 1e3,
            hull_in.as_secs_f64() * 1e3,
            added_in.as_secs_f64() * 1e3,
            falling.as_secs_f64() * 1e3,
            resting.as_secs_f64() * 1e3,
            touching.as_secs_f64() * 1e3,
        );
    }
}

/// Where the rigid bodies of recorded vehicles are in each other when they
/// are put into the world, with sloped voxels as cubes and with their
/// shapes, and the bodies of joints colliding: the deepest overlaps, by
/// body, kind of part and voxel. Prints, checks nothing.
#[test]
#[ignore]
fn where_the_bodies_of_recorded_vehicles_meet() {
    use std::sync::atomic::Ordering::Relaxed;
    let (Ok(dump), Ok(rom)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM")) else {
        eprintln!("SW_DUMP_DIR and SW_GAME_ROM are not both set: nothing checked");
        return;
    };
    let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
    sw_core::space::JOINED_COLLIDE.store(true, Relaxed);
    let mut seen = sw_core::hash::HashSet::default();
    for file in files(&dump) {
        let sent = std::fs::read(&file).unwrap();
        if !seen.insert(sent.len()) {
            continue;
        }
        let Ok(t) = sw_core::binary::to_xml_as(&sent, &mut |name| catalog.get(name).ok().map(|d| sw_core::classes::Sort::of(&d))) else {
            continue;
        };
        let plan = Blueprint::parse(&t.xml).unwrap();
        let name = file.file_name().unwrap().to_string_lossy().into_owned();
        for slopes in [false, true] {
            sw_core::shape::SLOPES.store(slopes, Relaxed);
            let slope_count = |a: &sw_core::joint::Assembly| a.pieces.iter().map(|p| p.hull.regions.iter().filter(|r| r.points.is_some()).count()).sum::<usize>();
            let Ok(weighed) = plan.bodies.iter().map(|b| BodyMass::of(b, &mut catalog)).collect::<Result<Vec<_>, _>>() else { continue };
            let pairs = sw_core::joint::pairs(&plan, &mut catalog);
            let Some(assembly) = sw_core::joint::Assembly::of(&plan, &mut catalog, &weighed, &pairs, false) else { continue };
            let mut space = Space::new();
            let placed = space.add_assembly(&assembly, [0.0, 200.0, 0.0], IDENTITY, false, &[]);
            space.step();
            let piece = |b: sw_core::space::BodyId| placed.pieces.iter().position(|p| *p == b).unwrap_or(usize::MAX);
            let overlaps = space.overlaps();
            let deep = overlaps.iter().filter(|o| o.depth > 0.01).count();
            let joined = |a: usize, b: usize| assembly.links.iter().any(|l| (l.pieces[0], l.pieces[1]) == (a, b) || (l.pieces[1], l.pieces[0]) == (a, b));
            eprintln!(
                "physics: overlaps {name} slopes {slopes}: {} pieces ({} slope parts), {} links, {} overlapping parts, {deep} deeper than 1 cm, {} of them between joined pieces, {} with a slope",
                assembly.pieces.len(),
                slope_count(&assembly),
                assembly.links.len(),
                overlaps.len(),
                overlaps.iter().filter(|o| o.depth > 0.01 && joined(piece(o.bodies[0]), piece(o.bodies[1]))).count(),
                overlaps.iter().filter(|o| o.sloped[0] || o.sloped[1]).count()
            );
            if !slopes {
                continue;
            }
            // What component a voxel of a piece belongs to.
            let mut owner = |p: usize, voxel: [i32; 3]| -> String {
                for &b in assembly.pieces.get(p).map_or(&[][..], |piece| &piece.bodies[..]) {
                    for c in &plan.bodies[b].components {
                        let Ok(kind) = catalog.get(&c.definition) else { continue };
                        if kind.voxels.iter().any(|v| v.is_solid() && c.place(v.position) == voxel) {
                            return c.definition.to_string();
                        }
                    }
                }
                let Some(piece) = assembly.pieces.get(p) else { return "?".to_owned() };
                let mut names: Vec<String> = piece.bodies.iter().flat_map(|&b| plan.bodies[b].components.iter().map(|c| c.definition.to_string())).collect();
                names.sort();
                names.dedup();
                names.truncate(4);
                format!("? (piece of {} solid voxels, {} slopes, {} wheels: {})", piece.hull.solid, piece.hull.regions.iter().filter(|r| r.points.is_some()).count(), piece.hull.wheels.len(), names.join(" "))
            };
            let link_of = |a: usize, b: usize| {
                assembly.links.iter().find(|l| (l.pieces[0], l.pieces[1]) == (a, b) || (l.pieces[1], l.pieces[0]) == (a, b)).map(|l| {
                    let half = pairs[l.pair].a;
                    plan.bodies[half.0].components[half.1].definition.to_string()
                })
            };
            let kind = |s: bool| if s { "slope" } else { "box" };
            let own = |p: usize| assembly.pieces.get(p).is_some_and(|piece| piece.bodies.iter().any(|&b| plan.bodies[b].local_transform != sw_core::blueprint::IDENTITY));
            let joined_first: Vec<_> = overlaps.iter().filter(|o| joined(piece(o.bodies[0]), piece(o.bodies[1]))).take(4).chain(overlaps.iter().filter(|o| o.sloped[0] || o.sloped[1]).take(14)).collect();
            for o in joined_first {
                let (a, b) = (piece(o.bodies[0]), piece(o.bodies[1]));
                let voxel = |p: usize, part: [f64; 3]| {
                    assembly.pieces.get(p).map_or([0; 3], |piece| [0, 1, 2].map(|i| ((part[i] + piece.hull.centre[i]) / 0.25).round() as i32))
                };
                let (va, vb) = (voxel(a, o.parts[0]), voxel(b, o.parts[1]));
                let (na, nb) = (owner(a, va), owner(b, vb));
                eprintln!(
                    "physics: meet {name}: {:.3} m, piece {a}{} {} {} at {va:?} / piece {b}{} {} {} at {vb:?}; {}",
                    o.depth,
                    if own(a) { " (placed)" } else { "" },
                    kind(o.sloped[0]),
                    na,
                    if own(b) { " (placed)" } else { "" },
                    kind(o.sloped[1]),
                    nb,
                    link_of(a, b).map_or("not joined".to_owned(), |n| format!("joined by {n}"))
                );
            }
        }
    }
}
