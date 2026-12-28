//! The kraken's body (`sub_140449040`, `sub_140449520`, `sub_140449B00`):
//! a trunk, eight arms of seven pieces round it and a head on it, each a
//! capsule on a cone twist; how it rows with its arms and closes them on
//! what it is at (`sub_140447A90`), and how the water bears them
//! (`sub_14044A7A0`).
//!
//! Its model is no file but in the program itself (`unk_1409D8DB0`). The
//! scale is nowhere in it: a kraken of any scale has the same body, and
//! only what pushes it and what it reaches go by the scale.

use std::sync::LazyLock;

use super::{air_at, unit, Frame, Push, Water};
use crate::creature::model::{self, Limb};
use crate::skeleton::{columns, Bone, HitBox, Mat64, Skeleton};

/// How many bodies it has, and which is its head; the first is its trunk.
/// The arms' pieces lie between them, one arm after another.
pub const PARTS: usize = 58;
pub const HEAD: usize = 57;
const ARMS: usize = 8;
const PIECES: usize = 7;

const STILL: [f32; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// A bone with its box: its place under its parent, the box's turn and
/// place on it, radius and height, the joint's two turns and its spans.
fn limb(at: [f32; 3], turn: [f32; 9], place: [f32; 3], radius: f32, height: f32, joint: [[f32; 9]; 2], limits: [f32; 2]) -> Bone {
    let hitbox = HitBox { offset: columns(turn, place).map(f64::from), radius, height, joint, limits };
    Bone { name: String::new(), local: columns(STILL, at), parent: u32::MAX, children: Vec::new(), hitbox: Some(hitbox) }
}

#[rustfmt::skip]
fn trunk() -> Bone {
    limb(
        [0.0, 4.419_685_4, 0.0],
        [1.0, 0.0, 0.0, 0.0, -0.999_953_7, -0.009_625_819, 0.0, 0.009_625_819, -0.999_953_7],
        [0.0, 0.619_695_66, 0.0],
        4.908_356_7,
        4.107_326_5,
        [[1.0, 0.0, 0.0, 0.0, 0.830_394_7, -0.557_175_46, 0.0, 0.557_175_46, 0.830_394_7], [-0.999_695_6, -0.000_230_952_65, -0.024_670_98, 0.0, 0.999_955_83, -0.009_360_895, 0.024_672_061, -0.009_358_047_5, -0.999_651_73]],
        [0.785_398_2, 0.785_398_2],
    )
}

#[rustfmt::skip]
fn head() -> Bone {
    limb(
        [0.0, 4.783_665_7, -0.026_718_14],
        [1.0, 0.0, 0.0, 0.0, 0.999_956_37, 0.009_339_549, 0.0, -0.009_339_549, 0.999_956_37],
        [0.0, 10.899_862, 0.115_349_144],
        6.613_865,
        16.800_287,
        [[-0.999_520_7, 0.014_927_414, 0.027_119_048, 0.009_703_547, 0.982_984_36, -0.183_432_85, -0.029_395_785, -0.183_081_8, -0.982_658_15], STILL],
        [0.785_398_2, 0.185_398_19],
    )
}

/// The pieces of an arm, all eight alike.
#[rustfmt::skip]
fn arm() -> [Bone; PIECES] {
    [
        limb(
            [-5.205_555, -3.380_803_6, 0.0],
            [0.276_220_17, -0.961_094_3, 0.0, 0.961_094_3, 0.276_220_17, 0.0, 0.0, 0.0, 1.0],
            [-1.575_818_1, -0.703_169_9, 0.0],
            1.671_603_9,
            6.228_667,
            [[0.075_651_854, -0.35483, -0.931_865_4, -0.972_910_7, -0.231_009_48, 0.008_978_247, -0.218_455_3, 0.905_941_9, -0.362_693_88], STILL],
            [0.785_398_2, 0.855_398_2],
        ),
        limb(
            [-5.426_573_3, -1.418_478, 0.0],
            [-0.018_821_34, 0.999_822_8, 0.0, -0.999_822_8, -0.018_821_34, 0.0, 0.0, 0.0, 1.0],
            [-5.061_701, -0.142_756_06, 0.0],
            1.434_017_4,
            9.128_306,
            [[0.023_416_955, 0.0, -0.999_725_7, -0.999_272_76, -0.030_100_968, -0.023_406_345, -0.030_092_712, 0.999_546_8, -0.000_704_871_5], STILL],
            [0.785_398_2, 0.855_398_2],
        ),
        limb(
            [-10.231_571, -0.252_349_62, 0.0],
            [0.013_999_264, 0.999_901_95, 0.0, -0.999_901_95, 0.013_999_264, 0.0, 0.0, 0.0, 1.0],
            [-5.568_299_3, 0.016_795_877, 0.0],
            1.255_560_6,
            9.84933,
            [[0.017_303_752, 0.0, -0.999_850_2, -0.999_839_5, -0.004_639_533_3, -0.017_303_566, -0.004_638_839, 0.999_989_15, -0.000_080_281_87], STILL],
            [0.785_398_2, 0.855_398_2],
        ),
        limb(
            [-11.399_536, 0.0, 0.0],
            [0.009_960_364, 0.999_950_23, -0.000_510_035_66, -0.999_740_24, 0.009_947_816, -0.020_501_519, -0.020_495_418, 0.000_714_101, 0.999_789_66],
            [-5.104_298, -0.035_246_402, 0.216_591_13],
            0.995_748_04,
            9.139_026,
            [[-0.005_106_113, 0.0, -0.999_986_95, -0.999_623_66, 0.026_953_37, 0.005_104_257_7, 0.026_953_017, 0.999_636_65, -0.000_137_626_66], [0.999_987_66, -0.004_965_835, -0.000_129_077_51, 0.004_965_997_3, 0.999_986_9, 0.001_285_849_1, 0.000_122_690_5, -0.001_286_475, 0.999_999_2]],
            [0.785_398_2, 0.855_398_2],
        ),
        limb(
            [-10.053_522, 0.0, 0.0],
            [-0.002_484_827_3, 0.999_996_9, 0.0, -0.999_996_9, -0.002_484_827_3, 0.0, 0.0, 0.0, 1.0],
            [-4.594_131_5, -0.019_301_899, 0.0],
            0.745_319_6,
            8.961_196,
            [[-0.016_508_471, 0.0, -0.999_863_8, -0.999_857_37, -0.003_565_412, 0.016_508_365, -0.003_564_931, 0.999_993_7, 0.000_058_859_12], STILL],
            [0.785_398_2, 0.855_398_2],
        ),
        limb(
            [-9.354_979, 0.0, 0.0],
            [0.010_579_614, 0.999_944_03, 0.0, -0.999_944_03, 0.010_579_614, 0.0, 0.0, 0.0, 0.999_999_94],
            [-2.770_743, -0.075_860_14, 0.0],
            0.625_319_6,
            4.654_262_5,
            [[-0.009_750_97, 0.0, -0.999_952_3, -0.999_948_86, -0.002_684_037_7, 0.009_750_936, -0.002_683_909_8, 0.999_996_36, 0.000_026_172_958], STILL],
            [0.785_398_2, 0.855_398_2],
        ),
        limb(
            [-5.590_965_3, 0.0, 0.0],
            [-0.004_381_738_6, 0.999_990_4, 0.0, -0.999_990_4, -0.004_381_738_6, 0.0, 0.0, 0.0, 1.0],
            [-1.619_337_1, -0.050_645_288, 0.0],
            0.510_533_45,
            2.884_072_5,
            [[0.012_567_741, -0.000_000_000_814_907_25, -0.999_920_96, -0.999_358_06, -0.033_550_434, -0.012_560_667, -0.033_547_79, 0.999_437_03, -0.000_421_653_27], STILL],
            [0.785_398_2, 0.855_398_2],
        ),
    ]
}

/// Where the arms are on the trunk's bone, and how each is turned about
/// its Y (cosine, minus the sine).
const SHOULDERS: [([f32; 3], [f32; 2]); ARMS] = [
    ([-5.205_555, -3.380_803_6, 0.0], [1.0, 0.0]),
    ([-4.068_825_7, -3.415_964_1, 3.953_354], [0.706_580_76, -0.707_632_4]),
    ([0.0, -3.562_122_3, 6.231_502_5], [0.000_346_616_9, -0.999_999_94]),
    ([4.703_443, -3.332_014, 4.588_613], [-0.706_161_1, -0.708_051_26]),
    ([6.735_783_6, -3.432_366, 0.0], [-1.0, 0.000_219_496_14]),
    ([4.314_016_3, -3.833_823_2, -4.373_674_4], [-0.707_822_9, 0.706_389_84]),
    ([0.0, -3.546_745_3, -6.820_751_7], [0.000_570_476_75, 0.999_999_8]),
    ([-4.144_394, -3.196_666_2, -4.080_322_3], [0.706_572_5, 0.707_640_7]),
];

/// The model in `unk_1409D8DB0`: `root`, `leg_a` to `leg_h`, `head`. The
/// original asks for a `body` too, finds none and takes the first.
static MODEL: LazyLock<Skeleton> = LazyLock::new(|| {
    let mut bones = vec![trunk()];
    for (at, [c, s]) in SHOULDERS {
        for (k, mut bone) in arm().into_iter().enumerate() {
            let here = bones.len() as u32;
            if k == 0 {
                bone.local = columns([c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c], at);
            }
            let parent = if k == 0 { 0 } else { here - 1 };
            bone.parent = parent;
            bones[parent as usize].children.push(here);
            bones.push(bone);
        }
    }
    bones[0].children.push(HEAD as u32);
    bones.push(Bone { parent: 0, ..head() });
    Skeleton { bones, animations: Vec::new() }
});

/// Radius, height and mass of each body.
static BUILD: LazyLock<Vec<[f32; 3]>> = LazyLock::new(|| limbs(&crate::skeleton::IDENTITY64).iter().map(|l| [l.radius, l.height, l.mass]).collect());

/// Its bodies when it is put at `at`, each as heavy as it is large.
pub fn limbs(at: &Mat64) -> Vec<Limb> {
    let locals: Vec<_> = MODEL.bones.iter().map(|b| b.local).collect();
    model::hung(&MODEL, &MODEL.globals(&locals), at, 1.0, &|bulk| bulk, false)
}

/// The height of the trunk's capsule.
pub(super) fn trunk_height() -> f32 {
    BUILD[0][1]
}

/// How heavy one of its bodies is.
pub fn mass(part: usize) -> f32 {
    BUILD[part][2]
}

/// What only a kraken has.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Arms {
    /// `+552`: what it was hurt lately; at 500 it lets go and flees.
    pub anger: f32,
    /// `+550`: it has just been killed. It cries each tick until the host
    /// hears its own word of it (0x14064E080).
    pub dies: bool,
    /// `+532`: ticks until it bites again.
    pub(super) rests: u32,
    /// `+5592`: 0 it rows, 1 its arms fold back, 2 they close.
    pub(super) grip: u32,
    /// `+5612`: it may cry once more as it lets go.
    pub(super) cries: bool,
    /// `+5596`: where in its stroke it is, -1 to 1.
    pub(super) stroke: f32,
}

/// What a tick does to its bodies: the pushes, each on one of them, and
/// the damping of each.
#[derive(Debug, Clone, Default)]
pub struct Stir {
    pub pushes: Vec<(usize, Push)>,
    pub damping: Vec<[f32; 2]>,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[1] * b[1] + a[0] * b[0] + a[2] * b[2]
}

/// `by` along the way a body points.
fn along(f: &Frame, by: f64) -> [f64; 3] {
    [0, 1, 2].map(|k| f.axes[1][k] * by + f.at[k])
}

fn between(to: [f64; 3], from: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|k| to[k] - from[k])
}

/// How hard a piece of an arm is pushed, newton.
const PULL: f32 = 15_000.0;

impl Arms {
    /// `sub_140447A90`: what the arms do, and the sum of their forces,
    /// which the head's thrust makes good (`+5600`).
    pub(super) fn stir(&mut self, parts: &[Frame], tick: u32, goal: [f64; 3], pushes: &mut Vec<(usize, Push)>) -> [f32; 3] {
        let part = (tick % 600) as f32 / 600.0;
        let phase = (part + part) * std::f32::consts::PI;
        self.stroke = (phase.sin() * 0.400_000_01 + phase).sin();
        let trunk = &parts[0];
        let mut sum = [0.0f32; 3];
        // Each at the end of its piece that is nearer the trunk.
        let mut push = |i: usize, force: [f32; 3]| {
            let at = parts[i].axes[1].map(|v| (v * -5.0) as f32);
            pushes.push((i, Push { force, at }));
            (0..3).for_each(|k| sum[k] += force[k]);
        };
        let narrow = |v: [f64; 3]| v.map(|c| c as f32);
        for arm in 0..ARMS {
            let first = 1 + arm * PIECES;
            match self.grip {
                // The shoulders spread, for a third of the ten seconds
                // (`sub_140448030`).
                0 => {
                    if phase > 4.0 && phase < std::f32::consts::TAU {
                        let from = along(trunk, if phase <= 5.5 { 2.5 } else { 7.5 });
                        push(first, unit(narrow(between(parts[first].at, from))).map(|v| v * PULL));
                    }
                }
                // Three pieces of each into the plane 5 m behind the trunk
                // (`sub_140448430`).
                1 => {
                    let (back, from) = (trunk.axes[1].map(|v| -v), along(trunk, -5.0));
                    for i in first..first + 3 {
                        let off = -dot(between(parts[i].at, from), back);
                        push(i, back.map(|v| (off * v) as f32 * 0.1 * PULL));
                    }
                }
                // All of it: what is ahead of the trunk goes for the goal,
                // the rest away from a point 200 m behind (`sub_1404488C0`).
                _ => {
                    let (front, far) = (along(trunk, 5.0), along(trunk, -200.0));
                    for (k, i) in (first..first + PIECES).enumerate() {
                        let p = &parts[i];
                        let (way, less) = if dot(between(p.at, front), trunk.axes[1]) >= 0.0 {
                            let to = between(goal, p.at);
                            let own = dot(to, p.axes[1]);
                            // Square to itself when near, straight on from 50 m.
                            let square = [0, 1, 2].map(|k| (to[k] - p.axes[1][k] * own) as f32);
                            let near = ((dot(to, to).sqrt() as f32 - 10.0) / 40.0).clamp(0.0, 1.0);
                            ([0, 1, 2].map(|k| near * (to[k] as f32 - square[k]) + square[k]), k as f32 * 0.125)
                        } else {
                            (narrow(between(p.at, far)), k as f32 / 12.0)
                        };
                        let less = 1.0 - less.clamp(0.0, 1.0);
                        push(i, unit(way).map(|v| less * (v * PULL) * 0.300_000_01));
                    }
                }
            }
        }
        sum
    }
}

/// `sub_14044A7A0` for one body: what bears it, its damping, and how much
/// of it is in the water.
pub(super) fn bears(i: usize, f: &Frame, alive: bool, water: Water) -> (Push, [f32; 2], f32) {
    let [radius, _, mass] = BUILD[i];
    let y = f.at[1] + 0.25;
    let over = (y - f64::from(water.height)) as f32;
    let half = radius * 0.5;
    let sunk = (-(over - half) / (half + half)).clamp(0.0, 1.0);
    let still = ((1.0 - (f64::from(water.height) - y) / 10.0) as f32).clamp(0.0, 1.0) * sunk;
    let most = radius * 0.8;
    let wet = (-((over - 1.0) - most) / (most + most)).clamp(0.0, 1.0);
    let up = (sunk * mass) * if alive { 0.150_000_01 } else { 0.050_000_001 };
    let twice = sunk + sunk;
    let drag = |k: usize| (still * water.flow[k] - f.velocity[k]) * twice * 0.5;
    let force = [(drag(0) + 0.0) * 60.0, (drag(1) + up) * 60.0, (drag(2) + 0.0) * 60.0];
    (Push { force, at: [0.0; 3] }, [air_at(f.at[1]) * (wet * 0.7 + 0.05), wet * 0.93 + 0.05], sunk)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 58 bodies: the arms' ends 60 m from the trunk, the head over it; the
    /// trunk's own way is down along the arms, the head's up. Each piece
    /// hangs on its own arm and nowhere else.
    #[test]
    fn its_bodies_are_the_models() {
        let l = limbs(&crate::skeleton::IDENTITY64);
        assert_eq!(l.len(), PARTS);
        for arm in 0..ARMS {
            for k in 0..PIECES {
                let i = 1 + arm * PIECES + k;
                assert_eq!(l[i].hangs.unwrap().0, if k == 0 { 0 } else { i - 1 });
            }
            let end = &l[(arm + 1) * PIECES].pose;
            assert!((50.0..62.0).contains(&end[12].hypot(end[14])) && end[13].abs() < 2.0, "{end:?}");
        }
        assert_eq!(l[HEAD].hangs.unwrap().0, 0);
        assert!((l[HEAD].pose[13] - 20.1).abs() < 0.01 && l[HEAD].pose[5] > 0.99 && l[0].pose[5] < -0.99);
        assert!((l[0].mass - 328.5).abs() < 0.5 && (l[HEAD].mass - 1064.6).abs() < 0.5, "{} {}", l[0].mass, l[HEAD].mass);
        // The joints' frames meet on both bodies.
        for (i, limb) in l.iter().enumerate() {
            let Some((from, [a, b], spans)) = limb.hangs else { continue };
            let (a, b) = (crate::skeleton::mul64(&l[from].pose, &a), crate::skeleton::mul64(&limb.pose, &b));
            assert!((12..15).all(|k| (a[k] - b[k]).abs() < 1e-4), "{i}: {a:?} {b:?}");
            assert_eq!(spans[0], 0.785_398_2);
        }
    }

    fn at_rest() -> Vec<Frame> {
        let axes = |m: &Mat64| [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]];
        limbs(&crate::skeleton::IDENTITY64).iter().map(|l| Frame { at: [l.pose[12], l.pose[13], l.pose[14]], axes: axes(&l.pose), velocity: [0.0; 3] }).collect()
    }

    /// It rows from 4.0 to 6.28 of its ten seconds with the eight shoulders
    /// alone; with a hull to close on, all the pieces pull, the last least.
    #[test]
    fn it_rows_folds_and_closes_its_arms() {
        let parts = at_rest();
        let mut arms = Arms::default();
        let mut act = |grip: u32, tick: u32| {
            arms.grip = grip;
            let mut pushes = Vec::new();
            let sum = arms.stir(&parts, tick, [0.0, -100.0, 0.0], &mut pushes);
            (pushes, sum, arms.stroke)
        };
        assert!(act(0, 300).0.is_empty());
        let (rows, sum, stroke) = act(0, 500);
        assert_eq!(rows.iter().map(|p| p.0).collect::<Vec<_>>(), [1, 8, 15, 22, 29, 36, 43, 50]);
        // Outward, 15 000 N each.
        for (i, p) in &rows {
            let out = parts[*i].at;
            let size = p.force.iter().map(|f| f * f).sum::<f32>().sqrt();
            assert!((size - 15_000.0).abs() < 1.0 && f64::from(p.force[0]) * out[0] + f64::from(p.force[2]) * out[2] > 0.0, "{i} {p:?}");
        }
        assert!(sum[0].abs() < 4000.0 && stroke < -0.9, "{sum:?} {stroke}");
        assert_eq!(act(1, 0).0.len(), 24);
        let (closes, ..) = act(2, 0);
        assert_eq!(closes.len(), 56);
        let size = |p: &Push| p.force.iter().map(|f| f * f).sum::<f32>().sqrt();
        assert!((size(&closes[0].1) - 4500.0).abs() < 1.0 && size(&closes[6].1) < 2300.0, "{closes:?}");
    }
}
