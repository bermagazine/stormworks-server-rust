use super::*;
use crate::vehicle::tests::small;
use crate::vehicle::{Definition, Vehicle};
use sw_core::definition::{Catalog, ComponentDefinition, Surface, Voxel};
use sw_core::forest::{Told, Tree};
use sw_core::space::{with_backend, Backend};
use sw_proto::Transform;

/// A plate of `n` by `n` blocks of `mass` kg each, two high.
fn plate(id: u32, n: i32, mass: f32, pos: [f64; 3]) -> Vehicle {
    let mut catalog = Catalog::empty();
    let cell = Voxel { position: [0, 0, 0], flags: 1, shape: 0 };
    catalog.insert("01_block", ComponentDefinition { class: 0, mass, voxels: vec![cell], buoyancy: Surface::squares([0; 3]), ..Default::default() });
    let mut text = String::from("<vehicle><bodies><body unique_id=\"1\"><components>");
    for i in 0..n * n * 2 {
        let (x, y, z) = (i % n - n / 2, i / (n * n), i / n % n - n / 2);
        text += &format!("<c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
    }
    text += "</components></body></bodies></vehicle>";
    let mut definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
    let logic = definition.logic.take();
    Vehicle { definition, logic, transform: Transform { pos, rot: [0.0, 0.0, 0.0, 1.0] }, ..small(id) }
}

fn wood(trees: &[[f32; 3]]) -> Forest {
    let mut forest = Forest::default();
    forest.plant((0, 0), &trees.iter().map(|&at| Tree { at, size: 0.8 }).collect::<Vec<_>>());
    forest
}

/// A tick of the world with the forest, as the session's.
fn tick(physics: &mut Physics, forest: &mut Forest, vehicles: &mut [Vehicle], n: u32) -> Vec<Told> {
    physics.keep_trees(forest);
    physics.step(vehicles, n);
    physics.trees_stepped(forest, &mut || 0);
    forest.take_told()
}

/// What is parked against a tree and what falls onto one is stopped by it;
/// a hit hard enough fells it, which is told once, and the trunk is a body
/// from the next step on, that lands beside.
#[test]
fn a_heavy_fall_fells_a_tree_and_its_trunk_falls_over() {
    with_backend(Backend::Bullet, || {
        let mut physics = Physics::new(None, Vec::new());
        physics.add_flat_ground([0.0, 0.0], 200.0, 5.0);
        let mut forest = wood(&[[0.0, 5.0, 0.0], [30.0, 5.0, 0.0]]);
        // The top of a tree is at 5 + 8 + 0.5 m.
        let mut vehicles = vec![plate(1, 9, 10.0, [0.0, 14.5, 0.0]), plate(2, 9, 60.0, [30.0, 25.0, 0.0])];
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        assert!(physics.space.tree_bodies() == 0 && !forest.is_solid());
        let mut told = Vec::new();
        let (mut speed, mut spin) = (Vec::new(), Vec::new());
        for n in 1..=1200 {
            let bodies = physics.space.tree_bodies();
            let now = tick(&mut physics, &mut forest, &mut vehicles, n);
            assert!(bodies <= 2 && forest.is_solid());
            if !now.is_empty() {
                assert_eq!(physics.trunk_spin(0), None, "its body is made for the next step");
                told.push((n, now));
            } else if told.len() == 1 {
                speed.push(physics.trunk_frame(0).unwrap().velocity);
                spin.push(physics.trunk_spin(0).unwrap());
            }
        }
        println!("trees: felled {told:?}, the trunk lies {:?}", forest.felled());
        assert_eq!(told.len(), 1, "{told:?}");
        assert!((85..95).contains(&told[0].0), "it fell 11 m: {}", told[0].0);
        assert_eq!(told[0].1, [Told::Tree { kind: 0, key: (0, 0), tree: 1, id: 0, state: [0; 2] }]);
        // The light plate slid off its tree, which stands.
        assert_eq!(forest.cells()[0].state, [[0, 0], [0, 2]]);
        assert_eq!(physics.space.tree_bodies(), usize::from(vehicles[0].transform.pos[0].abs() < 4.0));
        // The trunk moved, toppled and lies still, and the forest knows where.
        assert!(speed.iter().any(|v| v[1] < -0.5) && speed.last().unwrap().iter().all(|v| v.abs() < 0.01), "{:?}", speed.last());
        assert!(spin.iter().any(|v| v[0].hypot(v[2]) > 0.3) && spin.last().unwrap().iter().all(|v| v.abs() < 0.01), "{:?}", spin.last());
        let f = forest.felled()[0];
        assert!(f.axes[1][1].abs() < 0.3 && (4.5..8.0).contains(&f.at[1]), "{f:?}");
        assert_eq!(physics.trees.trunks.len(), 1);
    });
}

/// Driven against a tree: slowly it is stopped and nothing falls; fast it
/// fells the tree, goes on, and that hit harms it no more than any would
/// that never was (the original empties the manifold before it looks for
/// harm).
#[test]
fn a_vehicle_is_stopped_by_a_tree_or_fells_it() {
    with_backend(Backend::Bullet, || {
        for (from, speed, falls) in [(-2.0, 3.0, false), (-6.0, 30.0, true)] {
            let mut physics = Physics::new(None, Vec::new());
            physics.add_flat_ground([0.0, 0.0], 200.0, 5.0);
            let mut forest = wood(&[[0.0, 5.0, 0.0]]);
            // 1620 kg, 2.25 m wide: it meets the trunk, half a metre thick
            // and leaning by up to 0.05, 1.6 m from its middle.
            let mut vehicles = vec![plate(1, 9, 10.0, [from, 5.2, 0.0])];
            assert!(physics.add(&mut vehicles[0]));
            let id = physics.bodies[0].pieces[0].id;
            // Older than the ticks in which nothing harms it.
            for n in 1..=200 {
                tick(&mut physics, &mut forest, &mut vehicles, n);
                physics.collisions(true);
            }
            let f = physics.space.frame(id).unwrap();
            physics.space.set_frame(id, f.centre, f.rotation, [speed, 0.0, 0.0], [0.0; 3]);
            let mut told = Vec::new();
            let mut hits = 0;
            for n in 201..=260 {
                told.extend(tick(&mut physics, &mut forest, &mut vehicles, n));
                hits += physics.collisions(true).len();
            }
            let x = physics.space.frame(id).unwrap().centre[0];
            println!("trees: driven at {speed} m/s: at {x:.2}, {hits} hits that harm, told {told:?}");
            assert_eq!(told.len(), usize::from(falls), "{told:?}");
            assert_eq!(forest.cells()[0].state[0], [0, if falls { 2 } else { 0 }]);
            if falls {
                assert!(x > 1.0, "{x}");
            } else {
                assert!((-1.75..-1.5).contains(&x), "it lies against the tree: {x}");
            }
        }
    });
}

/// An explosion's shell throws what it fells away from its middle, and
/// the fallen trees are 50 at most, with their bodies.
#[test]
fn an_explosion_throws_the_fallen_trees_and_fifty_stay() {
    with_backend(Backend::Bullet, || {
        let mut physics = Physics::new(None, Vec::new());
        physics.add_flat_ground([0.0, 0.0], 200.0, 5.0);
        let places: Vec<[f32; 3]> = (0..60).map(|i| [(i % 10) as f32 * 4.0 + 10.0, 5.0, (i / 10) as f32 * 4.0]).collect();
        let mut forest = wood(&places);
        // Every tree within half of the radius falls.
        forest.blast([0.0, 5.0, 0.0], 200.0, 2.0, &mut || 0);
        assert_eq!((forest.felled().len(), forest.felled()[0].id), (50, 10));
        tick(&mut physics, &mut forest, &mut [], 1);
        assert_eq!(physics.trees.trunks.len(), 50);
        // 2 * 200000 N on 2500 kg for a sixtieth of a second.
        let v = physics.trunk_frame(10).unwrap().velocity.map(|v| v as f32);
        let d = [10.0f32, 1.6, 4.0];
        let away = d.map(|k| k / d.iter().map(|k| k * k).sum::<f32>().sqrt() * 400_000.0 / 2500.0 / 60.0);
        assert!((0..3).all(|k| (v[k] - away[k]).abs() < 0.25), "{v:?} {away:?}");
        // One more falls: the oldest goes with its body.
        forest.plant((0, 0), &[Tree { at: [-50.0, 5.0, 0.0], size: 0.5 }]);
        forest.hit(0, 60, &mut || 0);
        tick(&mut physics, &mut forest, &mut [], 2);
        assert_eq!((physics.trees.trunks.len(), physics.trunk_spin(10)), (50, None));
        assert_eq!(physics.trees.trunks.last().unwrap().0, 60);
        // Another world: none are left.
        tick(&mut physics, &mut Forest::default(), &mut [], 3);
        assert!(physics.trees.trunks.is_empty());
    });
}

/// What the shell of an explosion does to a tree it fells, on the ground
/// of the game's own tile (`SW_GAME_ROM`): three trees two meteors felled on
/// the original, each here alone. How fast the trunk topples (event 173)
/// shows the push of `magnitude * 200000` N, whose size and way it is by:
/// the foot drags, so most turn about `up x away`; tree 80 goes
/// slowly the other way, there and here.
#[test]
fn thrown_trunks_topple_as_the_originals() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
        return;
    };
    // Its place in the cell (its lean), foot and size; the explosion and
    // its magnitude; the tick of the shell that felled it; what the sixth
    // told spin was about x and z.
    type Thrown = (usize, [f32; 3], f32, [f64; 3], f32, u32, [f64; 2]);
    const FIRST: [f64; 3] = [-12.3, 19.7, -978.9];
    const SECOND: [f64; 3] = [-11.6, 18.8, -953.9];
    const THROWN: [Thrown; 3] = [
        (8, [-5.458_247, 13.414_412, -951.897_2], 0.810_672, SECOND, 1.0, 3, [0.125, -0.335]),
        (80, [-15.582_572, 12.545_91, -973.067_7], 0.789_874, FIRST, 3.0, 9, [-0.139, -0.062]),
        (20, [-14.381_951, 11.537_23, -988.306_6], 0.843_065, FIRST, 3.0, 9, [-0.667, 0.612]),
    ];
    with_backend(Backend::Bullet, || {
        for (index, foot, size, at, magnitude, falls, recorded) in THROWN {
            // No vehicle takes the tile into the world: it is loaded about
            // a player, and the trunk has it under it.
            let mut physics = Physics::new(Some(rom.clone().into()), [(0, -1, "data/tiles/island11.xml".to_owned())]);
            physics.tile_near(0, -1);
            physics.wait_for_ground();
            let mut trees = vec![Tree { at: [400.0, 13.4, -700.0], size: 0.5 }; index];
            trees.push(Tree { at: foot, size });
            let mut forest = Forest::default();
            forest.plant((0, 0), &trees);
            let mut spins = Vec::new();
            for n in 1..=40 {
                // 343 m/s, while below 20 m times the magnitude.
                let radius = n as f32 * 343.0 / 60.0;
                if radius < 20.0 * magnitude {
                    forest.blast(at, radius, magnitude, &mut || u32::from(n != falls));
                }
                tick(&mut physics, &mut forest, &mut [], n);
                spins.extend(physics.trunk_spin(0).map(|w| [f64::from(w[0]), f64::from(w[2])]));
            }
            assert_eq!(forest.felled().len(), 1);
            assert!(forest.felled()[0].at[1] > 9.0, "it lies on the ground: {:?}", forest.felled()[0]);
            let ours = spins.into_iter().filter(|w| w[0].hypot(w[1]) > 0.02).nth(5).unwrap();
            let [fast, theirs] = [ours, recorded].map(|w| w[0].hypot(w[1]));
            let off = ((ours[0] * recorded[0] + ours[1] * recorded[1]) / fast / theirs).acos().to_degrees();
            println!("trees: thrown tree {index} topples at {fast:.2} rad/s, recorded {theirs:.2}, {off:.0} degrees from it");
            assert!((fast / theirs - 1.0).abs() < 0.15 && off < 30.0, "{ours:?} {recorded:?}");
        }
    });
}

/// Under rapier trees stay what they were: seen by their fires alone.
#[test]
fn without_bullet_trees_are_no_bodies() {
    with_backend(Backend::Rapier, || {
        let mut physics = Physics::new(None, Vec::new());
        let mut forest = wood(&[[0.0, 5.0, 0.0]]);
        let mut vehicles = vec![plate(1, 3, 1.0, [0.0, 8.0, 0.0])];
        assert!(physics.add(&mut vehicles[0]));
        assert!(tick(&mut physics, &mut forest, &mut vehicles, 1).is_empty());
        assert!(!forest.is_solid() && physics.space.tree_bodies() == 0);
    });
}

/// What the trees cost: `SW_TREE_VEHICLES` vehicles (100) over a wood of
/// four cells of 3000 trees, driving. Prints.
#[test]
#[ignore = "a measurement"]
fn what_the_trees_cost() {
    with_backend(Backend::Bullet, || {
        let n: usize = std::env::var("SW_TREE_VEHICLES").ok().and_then(|v| v.parse().ok()).unwrap_or(100);
        for with in [false, true] {
            let mut physics = Physics::new(None, Vec::new());
            physics.add_flat_ground([0.0, 0.0], 600.0, 5.0);
            let mut forest = Forest::default();
            if with {
                let trees: Vec<Tree> = (0..12_000).map(|i| Tree { at: [(i % 110) as f32 * 9.0 - 490.0, 5.0, (i / 110) as f32 * 9.0 - 490.0], size: 0.8 }).collect();
                forest.plant((0, 0), &trees);
                println!("trees: {} cells of {:?}", forest.cells().len(), forest.cells().iter().map(|c| c.trees.len()).collect::<Vec<_>>());
            }
            // Between the rows, sliding along them.
            let mut vehicles: Vec<Vehicle> = (0..n).map(|i| plate(i as u32 + 1, 9, 10.0, [(i % 10) as f64 * 90.0 - 400.0, 5.6, (i / 10) as f64 * 9.0 * 5.0 - 400.0 - 4.0])).collect();
            for v in &mut vehicles {
                assert!(physics.add(v));
            }
            let mut keep = Vec::new();
            let mut step = Vec::new();
            for t in 1..=600 {
                for i in 0..physics.bodies.len() {
                    let id = physics.bodies[i].pieces[0].id;
                    let f = physics.space.frame(id).unwrap();
                    physics.space.set_frame(id, f.centre, f.rotation, [if t < 300 { 10.0 } else { -10.0 }, f.velocity[1], 0.0], [0.0; 3]);
                }
                let a = std::time::Instant::now();
                physics.keep_trees(&mut forest);
                let b = std::time::Instant::now();
                physics.step(&mut vehicles, t);
                let c = std::time::Instant::now();
                physics.trees_stepped(&mut forest, &mut || 1);
                keep.push((b - a + c.elapsed()).as_secs_f64() * 1e6);
                step.push((c - b).as_secs_f64() * 1e6);
            }
            let first = keep[0];
            let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
            let (k, s) = (mean(&keep[20..]), mean(&step[20..]));
            keep.sort_by(f64::total_cmp);
            println!(
                "trees: {n} vehicles, trees {with}: keep_trees first {first:.0} us, then mean {k:.1} us, most {:.0} us; the step {s:.0} us; {} trees have bodies, {} fell",
                keep[keep.len() - 2],
                physics.space.tree_bodies(),
                forest.felled().len()
            );
        }
    });
}
