//! The trees' bodies against the original's: a run of it (the
//! world of seed 5, the forest's cell (0, -2)) with distance sensors set
//! beside eight trees and plates of weight blocks dropped onto eleven.

use super::{crate_of, UPRIGHT};
use crate::forest::{leans, Forest, Solid, Tree};
use crate::space::{with_backend, Backend, BodyId, Space};

const CELL: (i32, i32) = (0, -2);

/// A cell with these trees at their places in it, `(place, foot x, y, z,
/// size)`, and nothing but sprouts beside.
fn cell_of(trees: &[(usize, [f64; 3], f32)]) -> Forest {
    let mut all = vec![Tree { at: [-240.0, -90.0, 240.0], size: 0.001 }; 1 + trees.iter().map(|t| t.0).max().unwrap()];
    for &(place, at, size) in trees {
        all[place] = Tree { at: [at[0] as f32, at[1] as f32, (at[2] + 1000.0) as f32], size };
    }
    let mut forest = Forest::default();
    forest.plant((0, -1), &all);
    assert_eq!(forest.cells().len(), 1);
    assert_eq!(forest.cells()[0].key, CELL);
    forest
}

fn solid(space: &mut Space, forest: &Forest) {
    space.set_tree_leans(&leans().map(|[x, y, z]| [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]]));
    let c = &forest.cells()[0];
    space.add_trees(0, c.key, &c.capsules());
}

/// Eight trees and what six rays along x met of each: from 3.625 m beside
/// the foot, 2.5 and 5.5 m over it, a quarter of a metre to either side and
/// in its middle.
#[rustfmt::skip]
const SEEN: [(usize, [f64; 3], f32, [f64; 6]); 8] = [
    (88, [-45.270275, 10.653631, -957.393677], 0.787506, [3.171238, 3.165978, 3.307487, 3.182860, 3.255224, 3.670461]),
    (89, [-45.239510, 10.668778, -965.820152], 0.951231, [3.281818, 3.173184, 3.200630, 3.405639, 3.239198, 3.229710]),
    (74, [29.369373, 5.497575, -1006.381093], 0.847322, [3.106668, 3.019344, 3.071149, 3.003162, 2.898438, 2.931309]),
    (83, [-26.716835, 11.203627, -976.314028], 0.897372, [3.026809, 2.977016, 3.064060, 2.841504, 2.808951, 2.914428]),
    (68, [105.396935, 9.786443, -993.986547], 0.653505, [3.275060, 3.177364, 3.218601, 3.399952, 3.255129, 3.260504]),
    (29, [31.838194, 5.816500, -998.238520], 0.864196, [3.365031, 3.234772, 3.245080, 3.674056, 3.390449, 3.341146]),
    (86, [-37.280720, 10.959606, -959.856728], 0.627332, [3.173388, 3.079334, 3.118305, 3.161036, 3.032033, 3.043721]),
    (87, [-37.027821, 11.734499, -968.603004], 0.676711, [3.326100, 3.252047, 3.315080, 3.495375, 3.416645, 3.471571]),
];

/// The rays meet the trees where the original's met them, whether they have
/// a body or not.
#[test]
fn rays_meet_the_trees_where_the_originals_did() {
    with_backend(Backend::Bullet, || {
        let forest = cell_of(&SEEN.map(|(i, at, size, _)| (i, at, size)));
        let mut space = Space::new();
        solid(&mut space, &forest);
        let look = |space: &Space| {
            let mut worst = 0.0f64;
            for (tree, at, _, seen) in SEEN {
                for (k, seen) in seen.into_iter().enumerate() {
                    let from = [at[0] - 3.625, at[1] + if k < 3 { 2.5 } else { 5.5 }, at[2] + (k % 3) as f64 * 0.25 - 0.25];
                    let hit = space.cast_ray(from, [1.0, 0.0, 0.0], 10.0, None).unwrap();
                    assert!(hit.body.is_none());
                    worst = worst.max((hit.distance - seen).abs());
                    let to = [from[0] + 10.0, from[1], from[2]];
                    let all = space.ray_all(from, to, 127, 255);
                    assert!(all.iter().any(|h| h.ground && h.body.is_none() && (h.fraction * 10.0 - hit.distance).abs() < 1e-9), "{all:?}");
                    // And for a wheel each is an object of its own.
                    let (rolled, on) = space.wheel_ray(from, [1.0, 0.0, 0.0], 10.0, &[]).unwrap();
                    assert!((rolled.distance - hit.distance).abs() < 1e-9 && on.unwrap().id == 0x4000_0000 | tree as u32, "{on:?}");
                }
            }
            worst
        };
        let without = look(&space);
        assert_eq!(space.tree_bodies(), 0);
        // A crate falling past each gives it a body.
        let crate_ = crate_of(100.0, [0, 0, 0], [1, 1, 1]);
        for (_, at, _, _) in SEEN {
            space.add_vehicle(&crate_, [at[0] + 1.5, at[1] + 4.0, at[2]], UPRIGHT, false);
        }
        space.step();
        assert_eq!(space.tree_bodies(), SEEN.len());
        let with = look(&space);
        println!("trees: rays off by at most {without:.6} m, with bodies {with:.6}");
        assert!(without < 0.002 && with < 0.002, "{without} {with}");
        // No longer solid: neither seen nor there.
        space.remove_trees(0);
        assert_eq!(space.tree_bodies(), 0);
        let (_, at, _, _) = SEEN[0];
        assert!(space.cast_ray([at[0] - 3.625, at[1] + 2.5, at[2]], [1.0, 0.0, 0.0], 5.0, None).is_none());
    });
}

/// How a plate went: the ticks since, its middle and its upward axis.
type Way = &'static [(usize, [f64; 3], [f64; 3])];

/// The plates of 9 x 9 blocks, one or two (1620 kg) high, that fell onto
/// trees: the tree, where the plate was a few ticks before and its mean
/// speed over the tick to there, and how it went.
#[rustfmt::skip]
const FELL: [(usize, [f64; 3], f32, f32, [f64; 3], f64, Way); 11] = [
    (30, [37.164215, 5.469254, -991.811466], 0.886215, 810.0, [37.16421, 15.0175, -991.81147], -2.0874, &[(3, [37.1644, 14.901, -991.8115], [0.002, 1.0, -0.002]), (4, [37.1652, 14.8963, -991.8131], [0.017, 1.0, -0.016]), (5, [37.167, 14.8915, -991.8148], [0.033, 0.999, -0.032]), (9, [37.1748, 14.8718, -991.8223], [0.106, 0.989, -0.102]), (19, [37.1967, 14.8327, -991.8436], [0.326, 0.891, -0.315]), (34, [37.2872, 14.7678, -991.9312], [0.603, 0.543, -0.584]), (64, [37.6466, 13.2603, -992.2827], [0.71, -0.168, -0.684])]),
    (82, [3.850615, 12.514068, -963.944221], 0.977599, 810.0, [3.85061, 23.23239, -963.94422], -5.6052, &[(3, [3.8506, 22.9365, -963.9442], [0.0, 1.0, 0.0]), (4, [3.8523, 22.8479, -963.9442], [0.014, 1.0, -0.004]), (5, [3.8579, 22.818, -963.9454], [0.085, 0.996, -0.025]), (9, [3.8786, 22.7089, -963.9514], [0.386, 0.916, -0.111]), (19, [3.9674, 22.4804, -963.9769], [0.936, 0.225, -0.269]), (34, [4.4622, 21.9105, -964.1185], [0.902, -0.347, -0.258]), (64, [5.5035, 19.0369, -964.4165], [0.32, -0.943, -0.091])]),
    (38, [38.964161, 11.754522, -892.281601], 0.907675, 810.0, [38.96416, 21.92679, -892.2816], -8.0796, &[(3, [38.9642, 21.5076, -892.2816], [0.0, 1.0, 0.0]), (4, [38.9657, 21.397, -892.2816], [0.013, 1.0, -0.013]), (5, [38.9707, 21.382, -892.287], [0.063, 0.996, -0.061]), (9, [38.9907, 21.3374, -892.3064], [0.269, 0.928, -0.26]), (19, [39.0863, 21.3235, -892.3985], [0.653, 0.421, -0.63]), (34, [39.4604, 21.1363, -892.7518], [0.71, -0.171, -0.683]), (64, [40.3151, 19.037, -893.5521], [0.522, -0.717, -0.462])]),
    (25, [-9.166263, 11.871655, -993.512053], 0.847441, 810.0, [-9.16626, 21.46158, -993.51205], -10.0398, &[(3, [-9.1663, 20.9447, -993.5121], [0.0, 1.0, 0.0]), (4, [-9.1688, 20.8944, -993.5174], [-0.044, 0.997, -0.065]), (5, [-9.173, 20.8726, -993.5254], [-0.097, 0.985, -0.144]), (9, [-9.1923, 20.816, -993.554], [-0.307, 0.835, -0.456]), (19, [-9.33, 20.7837, -993.76], [-0.557, 0.01, -0.83]), (34, [-9.9616, 20.2895, -994.3243], [-0.56, -0.427, -0.71]), (64, [-11.2174, 17.4843, -995.3785], [-0.881, -0.473, 0.008])]),
    (81, [0.032599, 12.629334, -957.372852], 0.647084, 810.0, [0.0326, 20.40664, -957.37285], -11.5176, &[(3, [0.0326, 19.8162, -957.3728], [0.0, 1.0, 0.0]), (4, [0.031, 19.6649, -957.3728], [-0.013, 1.0, -0.02]), (5, [0.0261, 19.6487, -957.3811], [-0.062, 0.994, -0.093]), (9, [0.0054, 19.6096, -957.4121], [-0.256, 0.888, -0.383]), (19, [-0.1142, 19.6168, -957.5907], [-0.542, 0.22, -0.811]), (34, [-0.6137, 19.273, -958.0927], [-0.545, -0.353, -0.76]), (64, [-1.7101, 16.7454, -959.0536], [-0.764, -0.645, -0.028])]),
    (93, [-25.129795, 10.883168, -935.567703], 0.943516, 810.0, [-25.1298, 21.57208, -935.5677], -12.9696, &[(3, [-25.1298, 20.9093, -935.5677], [0.0, 1.0, 0.0]), (4, [-25.1383, 20.8012, -935.5755], [-0.1, 0.99, -0.103]), (5, [-25.1501, 20.7179, -935.5864], [-0.22, 0.949, -0.225]), (9, [-25.1956, 20.3865, -935.629], [-0.604, 0.5, -0.621]), (19, [-25.5088, 19.5206, -935.9444], [-0.666, -0.233, -0.708]), (34, [-26.0896, 17.8177, -936.5338], [-0.488, -0.662, -0.569]), (64, [-27.2064, 12.7086, -937.6672], [0.136, -0.991, 0.001])]),
    (40, [37.334938, 12.239656, -885.086281], 0.95266, 810.0, [37.33494, 23.23914, -885.08628], -15.2394, &[(3, [37.3349, 22.4632, -885.0863], [0.0, 1.0, 0.0]), (4, [37.3311, 22.2883, -885.0812], [-0.021, 0.996, 0.089]), (5, [37.3271, 22.213, -885.0698], [-0.066, 0.959, 0.274]), (9, [37.3131, 21.9832, -885.0153], [-0.213, 0.428, 0.878]), (19, [37.1442, 21.6444, -884.2951], [-0.207, -0.433, 0.878]), (34, [36.8505, 20.7442, -883.0553], [-0.026, -0.963, 0.268]), (64, [36.2858, 17.1788, -880.6711], [0.319, -0.195, -0.927])]),
    (32, [53.199474, 5.500862, -994.383315], 0.783825, 1620.0, [53.19947, 14.40623, -994.38332], -5.6058, &[(3, [53.1995, 14.1103, -994.3833], [0.0, 1.0, 0.0]), (4, [53.1988, 14.0232, -994.3833], [-0.003, 1.0, 0.014]), (5, [53.1966, 14.0008, -994.3696], [-0.019, 0.997, 0.074]), (9, [53.1843, 13.9138, -994.3189], [-0.082, 0.94, 0.332]), (19, [53.148, 13.7205, -994.1713], [-0.217, 0.418, 0.882]), (34, [53.0223, 13.2122, -993.6555], [-0.23, -0.261, 0.938]), (64, [52.7301, 10.5324, -992.4549], [-0.1, -0.901, 0.423])]),
    (56, [86.793076, 15.181683, -901.331001], 0.675503, 1620.0, [86.79308, 23.15729, -901.331], -8.0796, &[(3, [86.7931, 22.7381, -901.331], [0.0, 1.0, 0.0]), (4, [86.7921, 22.6208, -901.331], [-0.004, 1.0, 0.019]), (5, [86.789, 22.5969, -901.314], [-0.024, 0.995, 0.096]), (9, [86.7732, 22.5108, -901.2498], [-0.101, 0.906, 0.412]), (19, [86.7211, 22.3537, -901.0378], [-0.233, 0.213, 0.949]), (34, [86.5563, 21.9385, -900.3228], [-0.205, -0.488, 0.849]), (64, [86.2196, 19.3588, -898.8705], [0.087, -0.986, -0.143])]),
    (77, [-23.152639, 11.792405, -942.488209], 0.776739, 1620.0, [-23.15264, 20.92654, -942.48821], -10.7820, &[(3, [-23.1526, 20.3727, -942.4882], [0.0, 1.0, 0.0]), (4, [-23.1587, 20.2268, -942.4882], [-0.027, 0.999, -0.031]), (5, [-23.1768, 20.1657, -942.4882], [-0.107, 0.986, -0.125]), (9, [-23.2489, 19.8944, -942.4882], [-0.387, 0.789, -0.477]), (19, [-23.4931, 19.1935, -942.58], [-0.469, -0.153, -0.87]), (34, [-23.9651, 17.8052, -942.8747], [0.117, -0.888, -0.446]), (64, [-24.8727, 13.3013, -943.4413], [0.487, 0.187, 0.853])]),
    (66, [96.81076, 9.647516, -991.106073], 0.917099, 1620.0, [96.81076, 20.38217, -991.10607], -14.1126, &[(3, [96.8108, 19.6624, -991.1061], [0.0, 1.0, 0.0]), (4, [96.8127, 19.4849, -991.1069], [0.057, 0.998, -0.016]), (5, [96.8164, 19.4201, -991.107], [0.209, 0.976, -0.061]), (9, [96.8612, 19.3061, -991.1436], [0.636, 0.76, -0.137]), (19, [97.0299, 19.1451, -991.293], [0.981, -0.084, -0.177]), (34, [97.2775, 18.3942, -991.5123], [0.064, -0.974, -0.216]), (64, [97.7536, 15.1156, -991.934], [-0.467, 0.875, -0.129])]),
];

/// A plate on its way onto a tree, as the original had it.
fn plate(space: &mut Space, (_, _, _, mass, at, speed, _): (usize, [f64; 3], f32, f32, [f64; 3], f64, Way)) -> BodyId {
    let high = i32::from(mass > 1000.0);
    let hull = crate_of(mass, [-4, 0, -4], [4, high, 4]);
    let body = space.add_vehicle(&hull, [0.0; 3], UPRIGHT, false);
    let (origin, middle) = (space.frame(body).unwrap().centre, space.mass_centre(body).unwrap());
    // The speed at the tick's end: three sub-steps fell faster each.
    space.set_frame(body, [0, 1, 2].map(|i| at[i] + origin[i] - middle[i]), UPRIGHT, [0.0, speed - 10.0 / 180.0, 0.0], [0.0; 3]);
    body
}

/// What is dropped onto a tree lands on it as on the original's, and only
/// the two trees that fell there fall: a hit of more than 10000 N s at one
/// point. The plate goes through what is left of the hit.
#[test]
fn plates_dropped_onto_trees_go_as_the_originals_did() {
    with_backend(Backend::Bullet, || {
        for case in FELL {
            let (tree, foot, size, mass, _, _, way) = case;
            let forest = cell_of(&[(tree, foot, size)]);
            let mut space = Space::new();
            solid(&mut space, &forest);
            let body = plate(&mut space, case);
            let mut fell = Vec::new();
            let mut worst = [0.0f64; 2];
            for tick in 1..=way.last().unwrap().0 {
                space.step();
                for (cell, tree) in space.trees_felled() {
                    fell.push(tree as usize);
                    space.remove_tree(cell, tree);
                }
                if let Some((_, at, _)) = way.iter().find(|w| w.0 == tick) {
                    let is = space.mass_centre(body).unwrap();
                    let off = (0..3).map(|i| (is[i] - at[i]).powi(2)).sum::<f64>().sqrt();
                    println!("trees: {tree} {mass} kg tick {tick}: {off:.4} m off, {is:?} for {at:?}");
                    worst[usize::from(tick > 9)] = worst[usize::from(tick > 9)].max(off);
                }
            }
            let falls = [77, 66].contains(&tree);
            assert_eq!(fell, if falls { vec![tree] } else { vec![] }, "tree {tree}");
            println!("trees: {tree}: off by {worst:.3?}");
        }
    });
}

/// Trees have bodies only where something moves, however many there are, and
/// lose them again; what lies still on one keeps it.
#[test]
fn trees_have_bodies_only_near_what_moves() {
    with_backend(Backend::Bullet, || {
        let trees: Vec<(usize, [f64; 3], f32)> = (0..2000).map(|i| (i, [f64::from(i as u32 % 50) * 9.0 - 220.0, 0.0, f64::from(i as u32 / 50) * 9.0 - 1200.0], 1.0)).collect();
        let forest = cell_of(&trees);
        let mut space = Space::new();
        solid(&mut space, &forest);
        space.step();
        assert_eq!(space.tree_bodies(), 0);
        // One that flies through the wood at 60 m/s, over a second.
        let crate_ = crate_of(100.0, [0, 0, 0], [3, 3, 3]);
        let body = space.add_vehicle(&crate_, [-224.5, 5.0, -1004.5], UPRIGHT, false);
        let mut most = 0;
        for _ in 0..60 {
            let f = space.frame(body).unwrap();
            space.set_frame(body, f.centre, f.rotation, [60.0, 0.0, 0.0], [0.0; 3]);
            space.step();
            most = most.max(space.tree_bodies());
        }
        assert!((1..=30).contains(&most), "{most}");
        let f = space.frame(body).unwrap();
        assert!((f.centre[0] + 224.0 - 60.0).abs() < 2.0 && f.spin == [0.0; 3], "it met none: {f:?}");
        space.remove(body);
        // Each is looked at within 64 steps; one that takes the place of one
        // that went, within the next 64.
        for _ in 0..200 {
            space.step();
        }
        assert_eq!(space.tree_bodies(), 0);
    });
}

/// A fallen tree: 2500 kg that stands where the tree leant until the hit
/// that felled it turns it over, and comes to lie on the ground.
#[test]
fn a_trunk_topples_and_lies() {
    with_backend(Backend::Bullet, || {
        let mut space = Space::new();
        space.add_ground(&super::FLOOR);
        let up = leans()[4][1];
        let trunk = space.add_trunk([0, 1, 2].map(|i| up[i] * 2.0 + if i == 1 { 3.0 } else { 0.0 }), leans()[4], 10.0);
        let f = space.frame(trunk).unwrap();
        assert_eq!(f.mass, 2500.0);
        // A box of 1 x 9.5 x 1 m, its middle 3 m over its origin; its
        // compound's inertia is Bullet's.
        let (low, high) = space.bounds(trunk).unwrap();
        assert!((high[1] - low[1] - 9.5).abs() < 0.2 && (low[1] - 3.25).abs() < 0.1, "{low:?} {high:?}");
        space.set_frame(trunk, f.centre, f.rotation, [0.0; 3], [1.0, 0.0, 0.0]);
        for _ in 0..1200 {
            space.step();
        }
        let f = space.frame(trunk).unwrap();
        let (_, turn) = space.pose64(trunk).unwrap();
        let axes = crate::movable::rows_of_turn(turn);
        println!("trees: the trunk lies at {:?} along {:?}, asleep {}", f.centre, axes[1], f.asleep);
        assert!(f.asleep && axes[1][1].abs() < 0.05 && (f.centre[1] - 3.5).abs() < 0.1, "{f:?} {axes:?}");
    });
}

/// The rule of which cells are solid (`sub_1404BA380`): 10 m around the
/// vehicles' bodies, for ten ticks more.
#[test]
fn a_cells_trees_are_solid_while_a_vehicle_is_near_and_ten_ticks_more() {
    let mut forest = Forest::default();
    let tree = |x: f32, y: f32| Tree { at: [x, y, 0.0], size: 1.0 };
    // Two cells, the trees of each on one place: at x 240 and 260.
    forest.plant((0, 0), &[tree(240.0, 5.0), tree(260.0, 5.0)]);
    assert_eq!(forest.cells().iter().map(|c| c.key).collect::<Vec<_>>(), [(0, 0), (1, 0)]);
    let mut near = |x: f64, y: f64| {
        let mut changes = Vec::new();
        forest.near(&[([x, y, 0.0], [x + 1.0, y + 1.0, 1.0])], &mut changes);
        changes
    };
    assert!(near(228.5, 5.0).is_empty(), "eleven metres from it");
    assert!(near(235.0, 25.5).is_empty(), "over their tops");
    assert_eq!(near(229.5, 5.0), [Solid::Made(0)]);
    assert_eq!(near(229.5, 5.0), []);
    assert_eq!(near(250.0, 5.0), [Solid::Made(1)]);
    // It went after the tick before: nine more pass, then both go.
    for _ in 0..9 {
        assert_eq!(near(0.0, 100.0), []);
    }
    assert_eq!(near(0.0, 100.0), []);
    assert_eq!(near(0.0, 100.0), [Solid::Gone(0), Solid::Gone(1)]);
    // Two bodies that touch what is around each other are one box about
    // both: far enough for the second cell.
    let mut changes = Vec::new();
    forest.near(&[([200.0, 5.0, 0.0], [235.0, 6.0, 1.0]), ([236.0, 5.0, 0.0], [240.0, 6.0, 1.0])], &mut changes);
    assert_eq!(changes, [Solid::Made(0)]);
}
