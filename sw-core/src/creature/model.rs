//! The model of a creature as far as the host needs it: how its clips play,
//! where its bones are, and the bodies it falls apart into when it dies.
//! Addresses are those of v1.15.33.
//!
//! The dedicated server draws nothing (the state's draw, 0x1406E1C60, is
//! never called: the program's own is empty, 0x1400D5900), and only the
//! drawing writes where a creature's head and jaw are (`+3272`, `+3336`,
//! `sub_14046DA80`). There both stay the identity of the constructor: its
//! eyes are at the model's origin and its mouth a little before that,
//! however it holds its head.

use super::Creature;
use crate::animal::Frame;
use crate::skeleton::{columns, inverse64, mul, mul64, HitBox, Mat, Mat64, Skeleton, IDENTITY};

/// Of a row of the table of kinds (`sub_14045D0F0`): whose clips it plays
/// (`+4`), where its model's origin is from its middle (`+20`), how fast it
/// steps when it walks and runs (`+64`, `+68`), and the file of its bones
/// (`meshes/*.anim`, `sub_1405A53E0`; those of Halloween and Christmas have
/// the same bones).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Model {
    pub clips_of: u8,
    pub origin: [f32; 3],
    pub steps: [f32; 2],
    pub file: &'static str,
}

const fn model(clips_of: u8, origin: [f32; 3], steps: [f32; 2], file: &'static str) -> Model {
    Model { clips_of, origin, steps, file }
}

/// By `creature_type`.
#[rustfmt::skip]
pub static MODELS: [Model; 105] = [
    model(0, [0.0, 0.03, 0.2], [6.0, 3.0], "animal_badger"), // 0
    model(1, [0.0, 0.02, 0.23], [6.0, 3.0], "animal_bear_grizly"), // 1
    model(1, [0.0, 0.02, 0.23], [6.0, 3.0], "animal_bear_black"), // 2
    model(1, [0.0, 0.02, 0.23], [6.0, 3.0], "animal_bear_polarbear"), // 3
    model(5, [0.0, -0.06, 0.02], [6.0, 3.0], "animal_chicken_barnevelder"), // 4
    model(5, [0.0, -0.06, 0.02], [6.0, 3.0], "animal_chicken_marans"), // 5
    model(5, [0.0, -0.06, 0.02], [6.0, 3.0], "animal_chicken_orpington_fowl"), // 6
    model(5, [0.0, -0.06, 0.02], [6.0, 3.0], "animal_chicken_sussex_fowl"), // 7
    model(11, [0.0, 0.03, 0.23], [6.0, 3.0], "animal_cow_angus"), // 8
    model(11, [0.0, 0.03, 0.23], [6.0, 3.0], "animal_cow_hereford"), // 9
    model(11, [0.0, 0.03, 0.23], [6.0, 3.0], "animal_cow_highland"), // 10
    model(11, [0.0, 0.03, 0.23], [6.0, 3.0], "animal_cow_holstein"), // 11
    model(12, [0.0, -0.07, 0.0], [6.0, 3.0], "sasquatch"), // 12
    model(13, [0.0, -0.07, 0.0], [6.0, 3.0], "abominable_snowman"), // 13
    model(17, [0.0, 0.02, 0.25], [6.0, 3.0], "animal_deer_red_f"), // 14
    model(17, [0.0, 0.02, 0.25], [6.0, 3.0], "animal_deer_red_m"), // 15
    model(17, [0.0, 0.02, 0.25], [6.0, 3.0], "animal_deer_sika_f"), // 16
    model(17, [0.0, 0.02, 0.25], [6.0, 3.0], "animal_deer_sika_m"), // 17
    model(28, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_beagle"), // 18
    model(28, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_border_collie"), // 19
    model(34, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_boxer"), // 20
    model(21, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_corgi"), // 21
    model(22, [0.0, -0.05, 0.2], [6.0, 3.0], "animal_dog_dachschund"), // 22
    model(34, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_dalmatian"), // 23
    model(34, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_dobermann"), // 24
    model(28, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_german_shepherd"), // 25
    model(34, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_greyhound"), // 26
    model(28, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_jack_russell"), // 27
    model(28, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_labrador"), // 28
    model(29, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_newfoundland"), // 29
    model(30, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_pug"), // 30
    model(28, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_shiba"), // 31
    model(28, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_siberian_husky"), // 32
    model(28, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_st_bernard"), // 33
    model(34, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_vizla"), // 34
    model(28, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_dog_yorkshire_terrier"), // 35
    model(37, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_fox"), // 36
    model(37, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_fox_arctic"), // 37
    model(40, [0.0, -0.01, 0.18], [6.0, 3.0], "animal_goat_alpine"), // 38
    model(40, [0.0, -0.01, 0.18], [6.0, 3.0], "animal_goat_bengal"), // 39
    model(40, [0.0, -0.01, 0.18], [6.0, 3.0], "animal_goat_oberhasli"), // 40
    model(40, [0.0, -0.01, 0.18], [6.0, 3.0], "animal_goat_saanen"), // 41
    model(42, [0.0, -0.03, 0.18], [6.0, 3.0], "animal_hare_arctic"), // 42
    model(42, [0.0, -0.03, 0.18], [6.0, 3.0], "animal_hare_irish"), // 43
    model(42, [0.0, -0.03, 0.18], [6.0, 3.0], "animal_hare_mountain"), // 44
    model(48, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_horse_clydesdale"), // 45
    model(48, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_horse_friesian"), // 46
    model(48, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_horse_haflinher"), // 47
    model(48, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_horse_welara"), // 48
    model(17, [0.0, 0.05, 0.2], [6.0, 3.0], "animal_muntjac_f"), // 49
    model(17, [0.0, 0.05, 0.2], [6.0, 3.0], "animal_muntjac_m"), // 50
    model(51, [0.0, 0.0, -0.03], [6.0, 3.0], "animal_polar_penguin"), // 51
    model(54, [0.0, 0.05, 0.2], [6.0, 3.0], "animal_pig_angeln_saddleback"), // 52
    model(54, [0.0, 0.05, 0.2], [6.0, 3.0], "animal_pig_old_spot"), // 53
    model(54, [0.0, 0.05, 0.2], [6.0, 3.0], "animal_pig_tamworth"), // 54
    model(54, [0.0, 0.05, 0.2], [6.0, 3.0], "animal_pig_yorkshire"), // 55
    model(56, [0.0, -0.08, 0.04], [6.0, 3.0], "animal_polar_seal"), // 56
    model(57, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_sheep_black_nose"), // 57
    model(57, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_sheep_highlander"), // 58
    model(57, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_sheep_mule"), // 59
    model(60, [0.0, 0.0, 0.2], [6.0, 3.0], "animal_scottish_wildcat"), // 60
    model(28, [0.0, -0.02, 0.2], [6.0, 3.0], "animal_wolf_arctic"), // 61
    model(28, [0.0, -0.02, 0.2], [6.0, 3.0], "animal_wolf_costal"), // 62
    model(28, [0.0, -0.02, 0.2], [6.0, 3.0], "animal_wolf_plains"), // 63
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead"), // 64
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_a"), // 65
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_b"), // 66
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_c"), // 67
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_d"), // 68
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_e"), // 69
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_f"), // 70
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_g"), // 71
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead__nurse"), // 72
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_arctic"), // 73
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_firefighter"), // 74
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_pilot"), // 75
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_police"), // 76
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_ranger"), // 77
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_scubar"), // 78
    model(64, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_male_halloween_undead_tree_surgeon"), // 79
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead"), // 80
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_a"), // 81
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_b"), // 82
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_c"), // 83
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_d"), // 84
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_e"), // 85
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_f"), // 86
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_arctic"), // 87
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_firefighter"), // 88
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_hazmat"), // 89
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_pilot"), // 90
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_pirate"), // 91
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_police"), // 92
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_safari"), // 93
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_sar"), // 94
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_scuba"), // 95
    model(80, [0.0, -0.07, 0.2], [3.0, 2.0], "survivor_female_halloween_undead_surgeon"), // 96
    model(97, [0.0, 0.05, 0.27], [6.0, 3.0], "animal_buffalo"), // 97
    model(98, [0.0, -0.02, 0.22], [5.0, 2.5], "animal_sheep_big_horn"), // 98
    model(99, [0.0, -0.02, 0.1], [6.0, 3.0], "animal_greater_roadrunner"), // 99
    model(100, [0.0, 0.05, 0.2], [4.0, 2.5], "animal_mountain_lion"), // 100
    model(101, [0.0, 0.06, 0.2], [5.0, 4.0], "animal_salt_water_crocodile"), // 101
    model(102, [0.0, 0.1, 0.15], [5.0, 3.0], "animal_coyote"), // 102
    model(103, [0.0, -0.13, 0.1], [6.0, 3.0], "animal_gila_monster"), // 103
    model(104, [0.0, -0.08, 0.15], [6.0, 4.0], "animal_desert_tortoise"), // 104
];

/// The clips by their place in the original's list (`sub_14045C0B0`).
pub mod clip {
    pub const IDLE: usize = 0;
    pub const WALK: usize = 1;
    pub const RUN: usize = 2;
    pub const JUMP: usize = 3;
    pub const SIT: usize = 4;
    pub const LIE: usize = 5;
    pub const SITS: usize = 7;
    pub const FLOAT: usize = 8;
    pub const SWIM: usize = 9;
    pub const PICKED_UP: usize = 10;
    pub const HAPPY: usize = 11;
}

const NAMES: [&str; 12] = ["idle", "walk", "run", "jump_idle", "sit", "laydown", "laydown_sit", "sit_idle", "swim_idle", "swim", "picked_up", "idle_happy"];
/// Every clip's pace (`+4`).
const PACE: f32 = 15.0;

/// Which clip it plays and how far it is (`+1192..+1216`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Gait {
    /// The animations of the clips in the skeleton they are from; nothing
    /// without one.
    animations: [u32; 12],
    times: [u16; 12],
    pub now: usize,
    pub before: usize,
    /// How much of the way from the one before.
    pub blend: f32,
}

/// What the clip goes by (`sub_14045CC90`'s arguments).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Doing {
    pub pace: f32,
    pub wet: f32,
    pub carried: bool,
    pub petted: bool,
    /// In a bed, and in any seat.
    pub lies: bool,
    pub sits: bool,
    pub grounded: bool,
}

impl Gait {
    /// `sub_14045C0B0`: each clip's animation by its name, small letters as
    /// large, the first of the file for one it has not.
    pub fn new(clips: Option<&Skeleton>) -> Gait {
        let find = |name: &str| clips.and_then(|s| s.animations.iter().position(|a| a.name.eq_ignore_ascii_case(name))).unwrap_or(0) as u32;
        Gait { animations: NAMES.map(find), ..Gait::default() }
    }

    fn change(&mut self, to: usize) {
        self.blend = if self.blend >= 1.0 { 0.0 } else { 1.0 - self.blend };
        (self.before, self.now) = (self.now, to);
        self.times[to] = 0;
    }

    /// A tick (`sub_14045CC90`).
    pub fn tick(&mut self, doing: &Doing, steps: [f32; 2]) {
        self.blend = (self.blend + 0.033_333_335).min(1.0);
        let pace = doing.pace;
        let wanted = if doing.carried {
            clip::PICKED_UP
        } else if doing.petted {
            clip::HAPPY
        } else if doing.lies {
            clip::LIE
        } else if doing.sits {
            if self.now == clip::SITS {
                clip::SITS
            } else {
                clip::SIT
            }
        } else if doing.wet > 0.25 {
            if pace >= 0.01 {
                clip::SWIM
            } else {
                clip::FLOAT
            }
        } else if !doing.grounded {
            clip::JUMP
        } else if (-0.01..0.01).contains(&pace) {
            clip::IDLE
        } else if pace >= 0.5 {
            clip::RUN
        } else {
            clip::WALK
        };
        if wanted != self.now {
            self.change(wanted);
        }
        let rate = |c: usize| match c {
            clip::WALK => pace * steps[0],
            clip::RUN => pace * steps[1],
            _ => 1.0,
        };
        let (on, off) = (rate(self.now), rate(self.before));
        let by = ((PACE * 100.0) * on) as i32 as u16;
        if self.now == clip::SIT {
            // It sits down once, then sits. The original asks the clip
            // before how much is left.
            if i32::from(0xFFFF - self.times[self.before]) < i32::from(by as i16) {
                self.change(clip::SITS);
            }
            let was = self.times[self.now];
            self.times[self.now] = was.checked_add(by).unwrap_or(0xFFFF);
        } else {
            self.times[self.now] = self.times[self.now].wrapping_add(by);
        }
        if self.before != self.now {
            let by = ((PACE * -100.0) * off) as i32 as u16;
            let was = self.times[self.before];
            let next = was.wrapping_sub(by);
            self.times[self.before] = if self.before == clip::SIT && was > next { 0xFFFF } else { next };
        }
    }

    /// Each bone in its model's frame (`sub_140208720`, `sub_140209000`):
    /// the clips' skeleton says how each turns, its own what hangs on what.
    fn bones(&self, own: &Skeleton, clips: &Skeleton) -> Vec<Mat> {
        let mut locals = clips.locals(self.animations[self.before], self.animations[self.now], self.blend, self.times[self.before], self.times[self.now]);
        locals.resize(own.bones.len(), IDENTITY);
        own.globals(&locals)
    }
}

/// One body of a dead creature (`sub_1404317B0`, `sub_140431FB0`): a capsule
/// where a bone's hit box is.
#[derive(Debug, Clone, PartialEq)]
pub struct Limb {
    pub pose: Mat64,
    pub radius: f32,
    pub height: f32,
    pub mass: f32,
    /// The body it hangs from, the frames of the joint on that one and on
    /// this, and the joint's spans (swing, twist).
    pub hangs: Option<(usize, [Mat64; 2], [f32; 2])>,
}

fn scaled(mut m: Mat64, size: f32) -> Mat64 {
    for v in &mut m[12..15] {
        *v *= f64::from(size);
    }
    m
}

/// The joint's frame of a bone, its place by the size (as `f32`).
fn joint(m: &Mat, size: f32) -> Mat64 {
    let mut m = *m;
    for v in &mut m[12..15] {
        *v *= size;
    }
    m.map(f64::from)
}

/// The bodies of a dead one whose model's origin is `root`, `weight` in all.
/// A bone with a box hangs from the body made before it when that is a
/// sibling's: the original forgets whose child it was, so a biped's legs
/// hang on one another. Nothing for a model whose first bone has no box.
pub fn limbs(own: &Skeleton, clips: &Skeleton, gait: &Gait, root: &Mat64, size: f32, weight: f32) -> Vec<Limb> {
    let all = own.bones.iter().filter_map(|b| b.hitbox.as_ref()).fold(0.0, |all, h| all + bulk(h, size));
    if all <= 0.0 {
        return Vec::new();
    }
    hung(own, &gait.bones(own, clips), root, size, &|bulk| (bulk / all) * weight, true)
}

/// By how much a bone's body weighs (its radius counts once, not twice).
fn bulk(h: &HitBox, size: f32) -> f32 {
    ((h.radius * 1.3333 + h.height) * (h.radius * std::f32::consts::PI + h.radius * std::f32::consts::PI)) * ((size * size) * size)
}

/// A body for each bone with a box, the bones being where `bones` has them,
/// hung on one another; `forgets` as in [`limbs`]. Nothing when the first
/// has no box.
pub(crate) fn hung(own: &Skeleton, bones: &[Mat], root: &Mat64, size: f32, weigh: &dyn Fn(f32) -> f32, forgets: bool) -> Vec<Limb> {
    let mut out = Vec::new();
    if own.bones.first().is_none_or(|b| b.hitbox.is_none()) {
        return out;
    }
    let limb = |bone: usize| {
        let h = own.bones[bone].hitbox.as_ref()?;
        let pose = mul64(root, &scaled(mul64(&bones[bone].map(f64::from), &h.offset), size));
        let mass = weigh(bulk(h, size));
        Some((h, Limb { pose, radius: (size * h.radius).max(0.125), height: size * h.height, mass, hangs: None }))
    };
    out.extend(limb(0).map(|(_, l)| l));
    // The bones still to go through, each with the body its children hang
    // from.
    type Make<'a> = &'a dyn Fn(usize, usize, &mut Vec<Limb>) -> Option<usize>;
    fn walk(own: &Skeleton, bone: usize, mut from: usize, forgets: bool, depth: usize, make: Make, out: &mut Vec<Limb>) {
        if depth > own.bones.len() {
            return;
        }
        let parents = from;
        for &child in &own.bones[bone].children {
            let child = child as usize;
            if child >= own.bones.len() {
                continue;
            }
            if let Some(made) = make(child, from, out) {
                from = made;
            }
            walk(own, child, from, forgets, depth + 1, make, out);
            if !forgets {
                from = parents;
            }
        }
    }
    let make = |bone: usize, from: usize, out: &mut Vec<Limb>| {
        let (h, mut l) = limb(bone)?;
        let on_this = mul(&bones[bone], &columns(h.joint[0], [0.0; 3]));
        let on_that = mul(&on_this, &columns(h.joint[1], [0.0; 3]));
        let frame = |pose: &Mat64, m: &Mat| mul64(&mul64(&inverse64(pose), root), &joint(m, size));
        l.hangs = Some((from, [frame(&out[from].pose, &on_that), frame(&l.pose, &on_this)], [h.limits[0], h.limits[1] + h.limits[1]]));
        out.push(l);
        Some(out.len() - 1)
    };
    walk(own, 0, 0, forgets, 0, &make, &mut out);
    out
}

impl Creature {
    /// Where its model's origin is on it, for a size of 1 (`+20`), by its
    /// size.
    fn origin(&self) -> [f32; 3] {
        self.model.origin.map(|v| self.size * v)
    }

    /// `sub_14046CE70` for one that nobody carries and that does not sit:
    /// its model's frame.
    pub fn model_at(&self, frame: &Frame) -> Mat64 {
        let [x, y, z] = frame.axes;
        let at = self.eye(frame);
        [x[0], x[1], x[2], 0.0, y[0], y[1], y[2], 0.0, z[0], z[1], z[2], 0.0, at[0], at[1], at[2], 1.0]
    }

    /// Where it looks from.
    pub(super) fn eye(&self, frame: &Frame) -> [f64; 3] {
        let [side, up, back] = self.origin().map(f64::from);
        let [x, y, z] = frame.axes;
        [0, 1, 2].map(|i| ((up * y[i] + side * x[i]) + back * z[i]) + frame.at[i])
    }

    /// The water on a dead one's bodies (`sub_140473F00`): the force on
    /// each, from its height and its share of the whole weight, and whether
    /// it is roused. How fast the first one goes counts for all.
    pub fn float_limbs(&self, first: [f32; 3], limbs: impl Iterator<Item = (f64, f32)>) -> Vec<([f32; 3], bool)> {
        let half = (self.breed.radius * 0.5) * self.size;
        let d = [0, 1, 2].map(|i| self.flow[i] - first[i]);
        let push = [d[0] * 8.0 + 0.0, d[1] * 8.0 + (self.size * super::MASS) * 0.300_000_01, d[2] * 8.0 + 0.0];
        limbs
            .map(|(height, share)| {
                let sunk = (-((height - f64::from(self.water)) as f32 - half) / (half + half)).clamp(0.0, 1.0);
                (push.map(|p| ((p * sunk) * share) * 60.0), sunk > 0.1)
            })
            .collect()
    }

    /// Where a dead one is by where its first body is (0x14046C410): under
    /// or over it only as far as its legs and its trunk reach.
    pub fn lies_at(&self, was: [f64; 3], first: [f64; 3]) -> [f64; 3] {
        let up = self.size * self.breed.radius;
        let down = -(self.size * self.breed.leg) - up;
        let y = if was[1] + f64::from(down) > first[1] {
            first[1] - f64::from(down)
        } else if first[1] > was[1] + f64::from(up) {
            first[1] - f64::from(up)
        } else {
            was[1]
        };
        [first[0], y, first[2]]
    }

    /// How far its bodies go along when it is put somewhere
    /// (`sub_14046DC50`): not when it is there but for a centimetre.
    pub fn drags_limbs(&self, at: [f64; 3], first: [f64; 3]) -> Option<[f64; 3]> {
        let mut d = [0, 1, 2].map(|i| at[i] - first[i]);
        let up = self.size * self.breed.radius;
        if d[1] > 0.0 {
            d[1] = (d[1] + f64::from(-(self.size * self.breed.leg) - up)).max(0.0);
        } else if d[1] < 0.0 {
            d[1] = (d[1] + f64::from(up)).min(0.0);
        }
        (d[1] * d[1] + d[0] * d[0] + d[2] * d[2] > 0.000_099_999_997_473_787_52).then_some(d)
    }

    /// Where on its trunk it holds what it has in its mouth
    /// (`sub_1404A3100`, `sub_1404A2CE0`).
    pub fn mouth(&self) -> [f32; 3] {
        let [side, up, back] = self.origin();
        [side, self.size * -0.025 + up, self.size * -0.1 + back]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::skeleton::{Animation, Bone, HitBox, IDENTITY64};

    const FRAME: Frame = Frame { at: [5.0, 10.0, 0.0], axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], velocity: [0.0; 3] };

    /// A trunk with a head, a neck without a box that has one more, and a
    /// tail.
    fn bones() -> Skeleton {
        const ROT: [f32; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        let bone = |name: &str, at: [f32; 3], children: &[u32], boxed: bool| Bone {
            name: name.into(),
            local: columns(ROT, at),
            parent: u32::MAX,
            children: children.to_vec(),
            hitbox: boxed.then(|| HitBox { offset: IDENTITY64, radius: 0.2, height: 0.5, joint: [ROT; 2], limits: [0.5, 0.25] }),
        };
        let clip = |name: &str| Animation { name: name.into(), channels: Vec::new() };
        Skeleton {
            bones: vec![
                bone("root", [0.0, 0.5, 0.0], &[1, 2, 4], true),
                bone("head", [0.0, 0.0, -1.0], &[], true),
                bone("neck", [0.0, 1.0, 0.0], &[3], false),
                bone("ear", [0.0, 0.5, 0.0], &[], true),
                bone("tail", [0.0, 0.0, 1.0], &[], true),
            ],
            animations: vec![clip("walk"), clip("IDLE"), clip("run")],
        }
    }

    /// Each later child hangs from the body of the one before it, the
    /// original's fault, and one without a box hands on what it was given.
    #[test]
    fn a_dead_ones_later_limbs_hang_on_their_siblings() {
        let s = bones();
        let limbs = limbs(&s, &s, &Gait::new(Some(&s)), &IDENTITY64, 2.0, 40.0);
        let hangs: Vec<_> = limbs.iter().map(|l| l.hangs.map(|h| h.0)).collect();
        assert_eq!(hangs, [None, Some(0), Some(1), Some(1)]);
        assert!((limbs.iter().map(|l| l.mass).sum::<f32>() - 40.0).abs() < 1e-3);
        assert_eq!((limbs[0].radius, limbs[0].height), (0.4, 1.0));
        // Places by the size; the joint is at the bone on both bodies.
        assert_eq!(limbs[1].pose[12..15], [0.0, 1.0, -2.0]);
        assert_eq!(limbs[2].pose[12..15], [0.0, 4.0, 0.0]);
        let (_, [on_head, on_ear], spans) = limbs[2].hangs.unwrap();
        assert_eq!((&on_head[12..15], &on_ear[12..15]), (&[0.0, 3.0, 2.0][..], &[0.0; 3][..]));
        assert_eq!(spans, [0.5, 0.5]);
    }

    /// The clips by their names whatever the letters, the first for one
    /// that is not there; a change blends over half a second.
    #[test]
    fn a_clip_blends_into_the_next() {
        let mut g = Gait::new(Some(&bones()));
        assert_eq!(g.animations[..4], [1, 0, 2, 0]);
        let mut doing = Doing { grounded: true, ..Doing::default() };
        (0..40).for_each(|_| g.tick(&doing, [6.0, 3.0]));
        assert_eq!((g.now, g.blend, g.times[clip::IDLE]), (clip::IDLE, 1.0, 40 * 1500));
        doing.pace = 0.2;
        g.tick(&doing, [6.0, 3.0]);
        assert_eq!((g.now, g.before, g.blend), (clip::WALK, clip::IDLE, 0.0));
        (0..10).for_each(|_| g.tick(&doing, [6.0, 3.0]));
        assert!((g.blend - 1.0 / 3.0).abs() < 1e-5);
        // Back again half way: from where it is.
        doing.pace = 0.0;
        g.tick(&doing, [6.0, 3.0]);
        assert!(g.now == clip::IDLE && (g.blend - (1.0 - 11.0 / 30.0)).abs() < 1e-5, "{}", g.blend);
        doing.sits = true;
        (0..60).for_each(|_| g.tick(&doing, [6.0, 3.0]));
        assert_eq!(g.now, clip::SITS);
    }

    /// Its eyes and its mouth are where its model's origin is, however it
    /// holds its head; the dead one's place follows its first body within
    /// its legs and its trunk.
    #[test]
    fn where_its_eyes_and_mouth_are() {
        let c = Creature::new(1, 0, 2.0, [0.0; 3]).unwrap();
        let near = |a: [f64; 3], b: [f64; 3]| assert!((0..3).all(|k| (a[k] - b[k]).abs() < 1e-6), "{a:?} {b:?}");
        near(c.eye(&FRAME), [5.0, 10.06, 0.4]);
        near(c.mouth().map(f64::from), [0.0, 0.01, 0.2]);
        // Radius 0.3, legs 0.06.
        near(c.lies_at([0.0, 1.0, 0.0], [1.0, 0.8, 2.0]), [1.0, 1.0, 2.0]);
        near(c.lies_at([0.0, 1.0, 0.0], [1.0, 0.0, 2.0]), [1.0, 0.36, 2.0]);
        near(c.lies_at([0.0, 1.0, 0.0], [1.0, 2.0, 2.0]), [1.0, 1.7, 2.0]);
        assert_eq!(c.drags_limbs([1.0, 1.0, 2.0], [1.0, 0.8, 2.0]), None);
        assert!(c.drags_limbs([1.0, 5.0, 2.0], [1.0, 0.8, 2.0]).is_some_and(|d| (d[1] - 3.84).abs() < 1e-6));
    }
}
