use super::*;

struct Calm {
    sea: f64,
    rain: f32,
}

impl Around for Calm {
    fn sea(&self, _: f64, _: f64) -> f64 {
        self.sea
    }
    fn rain(&self, _: [f64; 3]) -> f32 {
        self.rain
    }
}

const DRY: Calm = Calm { sea: 0.0, rain: 0.0 };

/// Trees on the tile (1, 0), `x` metres east of its middle, 20 m up.
fn wood(x: &[f32]) -> Forest {
    let mut f = Forest::default();
    let trees: Vec<Tree> = x.iter().map(|&x| Tree { at: [x, 20.0, 5.0], size: 1.0 }).collect();
    f.plant((1, 0), &trees);
    f
}

/// Never one of 25, 50 or 750.
fn never() -> u32 {
    1
}

/// Steps of the fires, 30 ticks each; what was told, by step.
fn steps(f: &mut Forest, around: &Calm, n: u32, rand: &mut dyn FnMut() -> u32) -> Vec<(u32, Told)> {
    let mut told = Vec::new();
    for step in 0..n {
        for _ in 0..PERIOD {
            f.tick(around, &[], rand);
        }
        told.extend(f.take_told().into_iter().map(|t| (step, t)));
    }
    told
}

fn kinds(told: &[(u32, Told)]) -> Vec<(u32, u32, u32)> {
    told.iter()
        .map(|(step, t)| match *t {
            Told::Tree { kind, tree, .. } => (*step, kind, tree),
            Told::Felled { kind, id, .. } => (*step, kind + 10, id),
        })
        .collect()
}

#[test]
fn trees_are_read_from_a_tiles_file_and_put_in_cells() {
    let text = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Trees>\n\t<T>\n\t\t<p x=\"-300.5\" y=\"35.25\" z=\"10\" w=\"0.75\"/>\n\t</T>\n\t<T><p x=\"1.5\" y=\"2\" z=\"-260\"/></T></Trees>";
    let trees = read(text);
    assert_eq!(trees, [Tree { at: [-300.5, 35.25, 10.0], size: 0.75 }, Tree { at: [1.5, 2.0, -260.0], size: 1.0 }]);
    let mut f = Forest::default();
    f.plant((0, 0), &trees);
    f.plant((-1, 2), &trees);
    let keys: Vec<_> = f.cells().iter().map(|c| c.key).collect();
    assert_eq!(keys, [(-1, 0), (0, -1), (-3, 4), (-2, 3)]);
    assert_eq!(f.cells()[0].trees[0].at, [199.5, 35.25, 10.0]);
    assert_eq!(f.cells()[0].stands(0), [-300.5, 35.25, 10.0]);
    assert_eq!(f.cells()[2].stands(0), [-1300.5, 35.25, 2010.0]);
}

/// What drops do whose system has no others.
fn douse(f: &mut Forest, drops: &mut [([f64; 3], bool)]) {
    let end = |k: usize, by: f64| drops.iter().map(|d| d.0[k] * by).fold(f64::INFINITY, f64::min) * by - by;
    let (low, high) = ([0, 1, 2].map(|k| end(k, 1.0)), [0, 1, 2].map(|k| end(k, -1.0)));
    f.douse(drops, low, high);
}

/// `tree_state.bin`: the count of cells, and of each its key, its count of
/// trees and two bytes a tree. Read back, what burnt burns.
#[test]
fn the_state_of_the_trees_is_written_and_read() {
    let mut f = wood(&[0.0, 20.0, 40.0]);
    f.light_at([1020.0, 20.0, 5.0], 1.0);
    let data = f.save();
    let word = |v: i32| v.to_le_bytes();
    assert_eq!(data, [&word(1)[..], &word(2), &word(0), &word(3), &[0, 0, 1, 0, 0, 0]].concat());
    let mut other = wood(&[0.0, 20.0, 40.0]);
    assert_eq!(other.load(&data), 0);
    assert_eq!(other.burning().map(|c| (c.key, c.alight.clone())).collect::<Vec<_>>(), [((2, 0), vec![1])]);
    // Whether any of them is not as it grew, without the trees.
    assert!(Forest::changed_in(&data) && !Forest::changed_in(&wood(&[0.0, 20.0]).save()) && !Forest::changed_in(&[]));
    assert!(!Forest::changed_in(&data[..18]), "cut short before it");
}

/// A cell that is not there or has another count of trees is passed over
/// with its bytes and the rest is read; what the data ends before is as new
/// (v1.15.33 `sub_1404B99E0`).
#[test]
fn a_cell_that_does_not_match_leaves_the_others() {
    let two = |n: usize| {
        let mut f = wood(&[0.0, 20.0, 40.0][..n]);
        f.plant((3, 0), &[Tree { at: [0.0, 20.0, 5.0], size: 1.0 }, Tree { at: [9.0, 20.0, 5.0], size: 1.0 }]);
        f
    };
    let mut f = two(3);
    f.light_at([1020.0, 20.0, 5.0], 1.0);
    f.light_at([3009.0, 20.0, 5.0], 1.0);
    let data = f.save();
    let mut other = two(2);
    assert_eq!(other.load(&data), 1);
    assert_eq!(other.cells()[0].state, [[0; 2]; 2]);
    assert_eq!(other.burning().map(|c| (c.key, c.alight.clone())).collect::<Vec<_>>(), [((6, 0), vec![1])]);
    let mut none = wood(&[]);
    assert_eq!(none.load(&data), 2);
    // Cut short within the first cell's trees, and within its key.
    let mut cut = two(3);
    assert_eq!(cut.load(&data[..20]), 0);
    assert_eq!(cut.cells()[0].state, [[0, 0], [1, 0], [0, 0]]);
    assert_eq!(cut.cells()[1].state, [[0; 2]; 2]);
    assert_eq!((cut.load(&data[..7]), cut.load(&[])), (0, 0));
}

/// A tree burns up by one each 30 ticks until 255, is burnt, and down
/// again until it is out; everybody is told of the ends only.
#[test]
fn a_tree_burns_up_and_down_and_is_burnt() {
    let mut f = wood(&[0.0, 50.0]);
    f.light_at([1000.5, 20.0, 5.0], 1.0);
    assert_eq!(f.take_told(), [Told::Tree { kind: 1, key: (2, 0), tree: 0, id: 0, state: [1, 0] }]);
    let told = steps(&mut f, &DRY, 520, &mut never);
    // The 254th step, then 255 more.
    assert_eq!(kinds(&told), [(253, 3, 0), (508, 2, 0)]);
    assert_eq!(told[0].1, Told::Tree { kind: 3, key: (2, 0), tree: 0, id: 0, state: [255, 1] });
    assert_eq!(f.cells()[0].state, [[0, 1], [0, 0]]);
    assert!(!f.burns());
    // Burnt, it does not catch again.
    f.light_at([1000.5, 20.0, 5.0], 1.0);
    assert!(!f.burns());
}

/// `sub_1404BCBF0`: a tree half burnt up is felt half the reach from its
/// foot, a fallen one as well, and not one that is out.
#[test]
fn a_burning_tree_is_felt_by_how_far_it_burns() {
    let mut f = wood(&[0.0, 50.0]);
    let foot = f.cells()[0].stands(0);
    let off = |d: f64| [foot[0] + d, foot[1], foot[2]];
    assert_eq!(f.heat(off(0.0), 16.0), 0.0);
    f.light_at(foot, 1.0);
    steps(&mut f, &DRY, 127, &mut never);
    let burn = f32::from(f.cells()[0].state[0][0]) / 255.0;
    assert!(burn > 0.45 && burn < 0.55, "{burn}");
    let near = f.heat(off(4.0), 16.0);
    assert!((near - (1.0 - 4.0 / (burn * 16.0))).abs() < 1e-5, "{near}");
    assert_eq!(f.heat(off(9.0), 16.0), 0.0);
    assert!(f.groves().all(|g| g.heat(off(4.0), 16.0) == near && g.heat(off(9.0), 16.0) == 0.0));
    let tree = f.cells()[0].alight[0];
    f.hit(0, tree, &mut never);
    assert_eq!((f.felled().len(), f.heat(off(4.0), 16.0)), (1, near));
}

/// Above 100 a tree lights the first of the list within 10 m (the nearest
/// it is not), one try in 25; rain raises that to 200; with none near it is
/// alone and does not try again.
#[test]
fn a_fire_goes_from_tree_to_tree() {
    let run = |rain: f32| {
        let mut f = wood(&[0.0, 8.0, 5.0, 17.9]);
        f.light_at([1000.0, 20.0, 5.0], 1.0);
        f.take_told();
        // One of 25, but not of 750.
        let told = steps(&mut f, &Calm { sea: 0.0, rain }, 202, &mut || 25);
        (kinds(&told), f)
    };
    let (told, f) = run(0.0);
    // 101 after 100 steps; both near trees, one step after another, the
    // first of the list first.
    assert_eq!(&told[..2], [(99, 1, 1), (100, 1, 2)]);
    // A tree that catches burns on in the same step. Tree 1 lights the last
    // one, 9.9 m on; tree 0 has nobody left.
    assert_eq!(told.last(), Some(&(198, 1, 3)));
    assert_eq!(f.cells()[0].state[0][1], flag::ALONE);
    assert_eq!(run(1.0).0[0], (199, 1, 1));
    // The wind takes it 5 m on at its strongest.
    let mut f = wood(&[14.0]);
    assert!(!f.catch_near([1000.0, 20.0, 5.0]));
    f.wind = [1.0, 0.0, 0.0];
    assert!(f.catch_near([1000.0, 20.0, 5.0]));
}

#[test]
fn the_sea_puts_a_tree_out() {
    let mut f = wood(&[0.0]);
    f.light_at([1000.0, 20.0, 5.0], 1.0);
    f.take_told();
    // Under it by a fifth of its height, 2 m.
    assert!(steps(&mut f, &Calm { sea: 22.0, rain: 0.0 }, 3, &mut never).is_empty());
    assert_eq!(kinds(&steps(&mut f, &Calm { sea: 22.1, rain: 0.0 }, 1, &mut never)), [(0, 2, 0)]);
    assert!(!f.burns());
}

/// A drop within 4 m takes 25 off each burning tree, once; one with 25 or
/// less is out.
#[test]
fn drops_put_trees_out() {
    let mut f = wood(&[0.0, 3.0, 50.0]);
    for x in [1000.0, 1003.0, 1050.0] {
        f.light_at([x, 20.0, 5.0], 1.0);
    }
    let up = steps(&mut f, &DRY, 59, &mut never);
    assert_eq!(kinds(&up), [(0, 1, 0), (0, 1, 1), (0, 1, 2)]);
    assert_eq!(f.cells()[0].state, [[60, 0]; 3]);
    let drop = ([1001.5, 21.0, 5.0], false);
    let mut drops = [drop, ([1001.5, 26.0, 5.0], false), drop];
    douse(&mut f, &mut drops);
    assert_eq!(drops.map(|d| d.1), [true, false, true]);
    assert_eq!(f.cells()[0].state, [[10, 0], [10, 0], [60, 0]]);
    f.take_told();
    // Used ones do nothing more.
    douse(&mut f, &mut drops);
    assert!(f.take_told().is_empty());
    douse(&mut f, &mut [drop]);
    assert_eq!(f.take_told().iter().map(|t| t.wire().1[0]).collect::<Vec<_>>(), [2, 2]);
    assert_eq!(f.burning().next().unwrap().alight, [2]);
    // A water cannon's on a tree at 58, as told by the original (v1.15.33,
    // 2026-12-28); it can catch again.
    f.cells[0].state[2][0] = 58;
    let mut told = Vec::new();
    for _ in 0..4 {
        douse(&mut f, &mut [([1050.0, 21.0, 5.0], false)]);
        told.extend(f.take_told().iter().map(|t| (t.wire().1[0], t.wire().1[20])));
    }
    assert_eq!(told, [(3, 33), (3, 8), (2, 0)]);
    f.light_at([1050.0, 20.0, 5.0], 1.0);
    assert_eq!(f.cells()[0].state[2], [1, 0]);
}

/// An explosion's shell fells one tree in ten within half its radius and
/// lights one in four within it.
#[test]
fn an_explosion_fells_and_lights_trees() {
    let mut f = wood(&[0.0, 30.0, 60.0]);
    f.blast([1000.0, 20.0, 5.0], 40.0, 2.0, &mut || 40);
    // Tree 0 fell; tree 1 burns by 40 % 100 + 100; tree 2 is too far.
    assert_eq!(
        f.take_told(),
        [
            Told::Tree { kind: 0, key: (2, 0), tree: 0, id: 0, state: [0, 0] },
            Told::Tree { kind: 1, key: (2, 0), tree: 1, id: 0, state: [140, 0] },
            Told::Felled { kind: 1, id: 0, state: [140, 0] },
        ]
    );
    assert_eq!(f.cells()[0].state, [[0, flag::GONE], [140, 0], [0, 0]]);
    // The fallen one goes on burning, and drops put it out as well.
    let told = steps(&mut f, &DRY, 1, &mut never);
    assert!(told.is_empty());
    assert_eq!(f.felled()[0].state, [141, 0]);
    let mut drops = [([1001.0, 20.0, 5.0], false); 6];
    douse(&mut f, &mut drops);
    assert_eq!((f.felled()[0].state[0], f.take_told().len()), (0, 6));
}

#[test]
fn the_events_have_the_originals_layout() {
    let (id, body) = Told::Tree { kind: 1, key: (-2, 3), tree: 7, id: 9, state: [5, 4] }.wire();
    assert_eq!((id, body), (63, [&[1, 0, 0, 0][..], &(-2i32).to_le_bytes(), &[3, 0, 0, 0, 7, 0, 0, 0, 9, 0, 0, 0, 5, 4]].concat()));
    assert_eq!(Told::Felled { kind: 2, id: 3, state: [0, 1] }.wire(), (64, vec![2, 0, 0, 0, 3, 0, 0, 0, 0, 1]));
}

/// A cell with more than five burning trees is a forest fire to the
/// addons, until none burns.
#[test]
fn the_addons_hear_of_a_forest_fire() {
    let x = [0.0, 20.0, 40.0, 60.0, 80.0, 100.0];
    let mut f = wood(&x);
    let mut t = Tracked::default();
    for (i, x) in x.iter().enumerate() {
        assert_eq!(t.tick(&f), [], "{i}");
        f.light_at([1000.0 + f64::from(*x), 20.0, 5.0], 1.0);
    }
    let at = [1050.0, 25.0, 5.0];
    assert_eq!(t.tick(&f), [(true, at, 0)]);
    assert_eq!(t.tick(&f), []);
    for x in x {
        assert_eq!(t.tick(&f), []);
        douse(&mut f, &mut [([1000.0 + f64::from(x), 20.0, 5.0], false)]);
    }
    assert_eq!(t.tick(&f), [(false, at, 0)]);
    assert_eq!(t.tick(&f), []);
}

/// Two forest fires at once have two numbers, and those a save kept are not
/// told again but their end is (v1.15.33 `sub_140531A40`).
#[test]
fn forest_fires_are_told_apart_and_kept() {
    let trees: Vec<Tree> = (0..6).map(|i| Tree { at: [20.0 * i as f32, 20.0, 5.0], size: 1.0 }).collect();
    let mut f = Forest::default();
    let mut t = Tracked::default();
    for x in [1, 3] {
        f.plant((x, 0), &trees);
        for tree in &trees {
            f.light_at([f64::from(x) * 1000.0 + f64::from(tree.at[0]), 20.0, 5.0], 1.0);
        }
    }
    let (a, b) = ([1050.0, 25.0, 5.0], [3050.0, 25.0, 5.0]);
    assert_eq!(t.tick(&f), [(true, a, 0), (true, b, 1)]);
    let mut kept = Tracked::of(t.fires().to_vec());
    assert_eq!(kept.tick(&f), []);
    for tree in &trees {
        douse(&mut f, &mut [([1000.0 + f64::from(tree.at[0]), 20.0, 5.0], false)]);
    }
    assert_eq!(kept.tick(&f), [(false, a, 0)]);
    // The number is free again.
    f.cells[0].state.fill([0; 2]);
    for tree in &trees {
        f.light_at([1000.0 + f64::from(tree.at[0]), 20.0, 5.0], 1.0);
    }
    assert_eq!(kept.tick(&f), [(true, a, 0)]);
}

/// Measured on the original (v1.15.33, 2026-12-28): 40 fires of magnitude 1
/// at one place light the trees within 10 m of where the wind carries them,
/// in the order of the cell's list and not by how near they are, and no
/// more. The trees within 16 m of the place, as they are in the list. The
/// winds are those our weather has at the world's origin in those runs:
/// 0.15 towards 166 degrees (x to z), and 1 towards 247.
#[test]
fn the_trees_a_fire_lights_are_the_originals() {
    let wind = |strength: f64, towards: f64| [strength * towards.to_radians().cos(), 0.0, strength * towards.to_radians().sin()];
    let (light, full) = (wind(0.15, 166.0), wind(1.0, 247.0));
    let run = |from: [f64; 3], wind: [f64; 3], trees: &[(u32, f32, f32, f32)]| {
        let mut f = Forest::default();
        // Of the tile (0, -1), whose middle is at z -1000.
        f.plant((0, -1), &trees.iter().map(|&(_, x, y, z)| Tree { at: [x, y, z + 1000.0], size: 0.8 }).collect::<Vec<_>>());
        assert_eq!(f.cells().len(), 1);
        f.wind = wind;
        while f.catch_near(from) {}
        f.cells()[0].alight.iter().map(|&i| trees[i as usize].0).collect::<Vec<_>>()
    };
    let b = [
        (0, -22.903_362, 12.830_095, -951.113_4),
        (1, -14.442_156, 14.118_5, -945.424_3),
        (2, -17.362_637, 13.461_285, -957.760_55),
        (3, -15.070_021, 13.340_962, -966.255_05),
        (4, -22.172_97, 13.351_912, -968.649_3),
        (5, -23.414_934, 13.184_647, -957.997_3),
        (6, -27.026_82, 14.036_659, -962.825_07),
        (7, -11.279_575, 12.860_454, -955.808_4),
        (8, -5.458_247, 13.414_412, -951.897_2),
        (9, -5.954_056, 12.653_894, -962.975_2),
        (80, -15.582_572, 12.545_91, -973.067_7),
        (94, -19.724_28, 12.675_146, -954.159_73),
        (95, -15.309_728, 14.082_967, -949.712_7),
        (96, -11.875_093, 13.102_447, -960.006_8),
        (97, -9.623_075, 13.654_623, -950.480_6),
        (98, -7.108_273, 13.202_449, -956.287_35),
        (107, -10.009_562, 12.718_801, -969.107_24),
        (108, -21.399_199, 13.575_013, -962.496_03),
    ];
    let at = [-17.362_637, 14.461_285, -957.760_551];
    assert_eq!(run(at, light, &b), [0, 2, 3, 5, 7, 94, 95, 96, 108]);
    assert_eq!(run(at, full, &b), [2, 3, 4, 5, 6, 94, 96, 108]);
    let c = [
        (60, 92.776_22, 11.827_548, -985.356),
        (61, 82.692_43, 11.008_586, -983.161_5),
        (62, 82.730_83, 10.823_685, -990.937_74),
        (63, 94.957_634, 12.555_173, -973.586_73),
        (64, 88.376_74, 12.117_189, -976.075_5),
        (65, 98.223_915, 11.835_907, -980.285_6),
        (66, 96.810_76, 9.647_516, -991.106_1),
        (67, 101.484_276, 11.180_842, -985.731_9),
        (68, 105.396_935, 9.786_443, -993.986_55),
        (117, 91.751_37, 12.558_507, -979.363_96),
        (118, 87.996_475, 11.443_813, -984.964_7),
        (119, 89.006_85, 11.046_954, -989.010_9),
    ];
    let at = [92.776_222, 12.827_548, -985.355_988];
    assert_eq!(run(at, light, &c), [60, 61, 64, 65, 66, 67, 117, 118, 119]);
    assert_eq!(run(at, full, &c), [60, 62, 66, 118, 119]);
    // Over the wood itself the wind blew towards 234: not what was lit.
    assert_ne!(run(at, wind(1.0, 234.0), &c), [60, 62, 66, 118, 119]);
}

/// Measured on the original (v1.15.33, 2026-12-28): a meteor of magnitude 5
/// among 129 trees. The shell touches a tree `k` ticks after event 114 only
/// within `k * 343 / 60` metres (68.5 of 68.6 m at 12), below 100 in all;
/// 12 trees fell and 98 caught, at 101 to 198. One lit at `n` is burnt
/// `255 - n` steps later (196: 59, 157: 98).
#[test]
fn an_explosion_reaches_as_far_as_the_originals() {
    let x: Vec<f32> = (1..=24).map(|k| k as f32 * 5.0).collect();
    let mut f = wood(&x);
    let mut touched = Vec::new();
    for radius in (1..).map(|k| k as f32 * 343.0 / 60.0).take_while(|&r| 5.0 * 20.0 > r) {
        // 4 fells none and lights every one.
        f.blast([1000.0, 20.0, 5.0], radius, 5.0, &mut || 4);
        touched.push(f.cells()[0].alight.len());
    }
    assert_eq!(touched, [1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14, 16, 17, 18, 19]);
    let mut f = wood(&[0.0, 100.0]);
    f.light(0, 0, 196);
    f.light(0, 1, 157);
    f.take_told();
    let told = steps(&mut f, &DRY, 100, &mut never);
    assert_eq!(kinds(&told), [(58, 3, 0), (97, 3, 1)]);
}

/// The eight ways a tree leans, as measured on the original with rays (their
/// upward axes' x and z, by the lowest bits of the tree's place).
#[test]
fn trees_lean_as_the_originals() {
    let measured = [(0.01645, 0.02583), (-0.04185, 0.01128), (-0.05726, -0.01147), (0.02227, 0.02071), (0.03887, 0.04035), (-0.01854, 0.01791), (0.05425, 0.00376)];
    for (axes, (x, z)) in leans()[1..].iter().zip(measured) {
        let up = axes[1];
        assert!((up[0] - x).abs() < 0.0015 && (up[2] - z).abs() < 0.0015, "{up:?} for {x} {z}");
    }
    for axes in leans() {
        for i in 0..3 {
            for j in 0..3 {
                let dot: f64 = (0..3).map(|k| axes[i][k] * axes[j][k]).sum();
                assert!((dot - f64::from(u8::from(i == j))).abs() < 1e-6);
            }
        }
    }
}

/// The capsule of a tree: about its axis from its foot up; none for one
/// that fell, which lies where its body went.
#[test]
fn a_trees_capsule_stands_on_its_foot() {
    let mut f = wood(&[0.0, 30.0]);
    let up = leans()[1][1];
    let c = f.cells()[0].capsules();
    assert_eq!(c.len(), 2);
    let foot = [1030.0, 20.0, 5.0];
    assert!((0..3).all(|i| (c[1][i] - (foot[i] + 5.0 * up[i])).abs() < 1e-9) && c[1][3] == 10.0, "{c:?}");
    f.hit(0, 1, &mut never);
    f.hit(0, 1, &mut never);
    f.hit(0, 9, &mut never);
    f.hit(7, 0, &mut never);
    assert_eq!(f.cells()[0].capsules()[1][3], 0.0);
    assert_eq!(f.take_told(), [Told::Tree { kind: 0, key: (2, 0), tree: 1, id: 0, state: [0; 2] }]);
    // Its cell was not solid: there is no body to take away.
    assert_eq!(f.take_fell(), []);
    let origin = f.felled()[0].origin();
    assert!((0..3).all(|i| (origin[i] - (foot[i] + 2.0 * up[i])).abs() < 1e-9), "{origin:?}");
    // Lying along x, 0.5 m over the ground.
    f.felled_mut()[0].put([1031.0, 20.5, 5.0], [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]);
    assert_eq!(f.felled()[0].at, [1029.0, 20.5, 5.0]);
}

/// A burning tree that lies is out where the sea is over it: a fifth of its
/// height along it, not over it. (And, the original's, times its size.)
#[test]
fn a_fallen_tree_burns_where_it_lies() {
    let around = Calm { sea: 21.0, rain: 0.0 };
    for (y, burns) in [(20.5, false), (21.5, true)] {
        let mut f = wood(&[0.0]);
        f.light(0, 0, 100);
        f.hit(0, 0, &mut never);
        f.felled_mut()[0].put([1002.0, y, 5.0], [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]);
        steps(&mut f, &around, 1, &mut never);
        assert_eq!(f.felled()[0].state[0] > 0, burns, "{y}");
    }
}

/// The cells about a place come as the original's quadtree gives them
/// (`sub_140751EF0`): halves along x first, then along z, and so on inward.
/// The numbers of `rand` are drawn in that order.
#[test]
fn cells_come_by_halves() {
    let mut forest = Forest::default();
    let feet = [(1, 1), (0, 1), (-1, 0), (1, 0), (0, 0), (0, -1)].map(|(x, z)| Tree { at: [x as f32 * 500.0, 0.0, z as f32 * 500.0], size: 1.0 });
    forest.plant((0, 0), &feet);
    let about = |x: f64, z: f64, reach: f64| forest.cells_between([x - reach, z - reach], [x + reach, z + reach]).into_iter().map(|i| forest.cells()[i as usize].key).collect::<Vec<_>>();
    assert_eq!(about(250.0, 250.0, 200.0), [(0, 0), (0, 1), (1, 0), (1, 1)]);
    assert_eq!(about(0.0, 0.0, 300.0), [(-1, 0), (0, -1), (0, 0), (0, 1), (1, 0), (1, 1)]);
    assert_eq!(about(0.0, 0.0, 200.0), [(0, 0)]);
    assert!(about(1e300, 0.0, 200.0).is_empty() && about(f64::INFINITY, 0.0, 200.0).is_empty() && about(f64::NAN, 0.0, 200.0).len() <= 1);
}
