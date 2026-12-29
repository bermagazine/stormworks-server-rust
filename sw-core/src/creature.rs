//! The land animals (object type 72, `c_scene_object_creature`): what the
//! 105 kinds are, what goes on in their heads, how they walk and swim, and
//! how they fare. Addresses are those of v1.15.33.
//!
//! A creature is a capsule on two balls it rolls on (`sub_14046E230`). Of
//! all the game runs, only the host decides (`byte_140B12689`): the pass
//! over the objects says what it sees ([`Creature::sense`],
//! `sub_140631D90`), its mind says where it goes ([`Creature::live`],
//! `sub_140470700`), and event 170 `sync_creature_state` tells it to the
//! players, whose clients walk their own copies by the same rules. Where
//! it is they are never told.
//!
//! A dead one falls apart into the bodies of its model's bones
//! ([`model::limbs`]).

use std::collections::VecDeque;

use crate::animal::{Frame, Rand, Water};
use crate::vitals::Body;

pub mod model;

/// A row of the table of kinds (`sub_14045D0F0`, by `sub_14046BC40`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Breed {
    /// `+8`, `+12`, `+16`: its capsule's radius and length, and how far
    /// under it it stands, for a size of 1.
    pub radius: f32,
    pub length: f32,
    pub leg: f32,
    /// `+52`: how large one of scale 1 is.
    pub size: f32,
    /// `+56`: a quarter of what a bite of it takes off, percent.
    pub strength: f32,
    /// `+60`: its pace, m/s.
    pub pace: f32,
    /// `+72` ([`way`]).
    pub ways: u32,
    /// `+76`: its capsule lies along its Z (3) or stands (2).
    pub along: u8,
    /// `+152`, `+168`, `+184`: how many sounds it has to make when it
    /// likes, when it is up to something, and when it is hurt.
    pub clips: [u8; 3],
}

/// The bits of [`Breed::ways`].
pub mod way {
    /// It can be put in a seat.
    pub const SITS: u32 = 0x2;
    /// It fetches what is thrown, and brings it to whom it is about.
    pub const FETCHES: u32 = 0x8;
    /// It goes for characters, and for creatures without this bit.
    pub const HUNTS: u32 = 0x10;
    /// It drags off whom it bites.
    pub const DRAGS: u32 = 0x20;
    /// It walks up to people now and then.
    pub const GREETS: u32 = 0x40;
    /// It runs from people within 10 m, or 100 m.
    pub const SHY: u32 = 0x80;
    pub const VERY_SHY: u32 = 0x100;
    pub const SWIMS: u32 = 0x200;
    pub const MONSTER: u32 = 0x800;
}

/// `+968`.
pub mod state {
    pub const IDLE: u32 = 0;
    pub const WANDER: u32 = 1;
    pub const GO: u32 = 2;
    pub const FETCH: u32 = 3;
    pub const FOLLOW: u32 = 4;
    pub const GREET: u32 = 5;
    pub const STARTLED: u32 = 6;
    pub const HURT: u32 = 7;
    pub const PETTED: u32 = 8;
    pub const ALERT: u32 = 9;
    pub const ATTACK: u32 = 10;
}

/// `+44`: its mass for a size of 1; the balls weigh a tenth of it each.
const MASS: f32 = 20.0;
/// `+48`: the most it turns, radians a second.
const TURN: f32 = 5.0;
/// `sub_14046E230`: the gap between the capsule's leg and the ball.
pub const GAP: f32 = 0.059_999_999;

const fn breed([radius, length, leg]: [f32; 3], size: f32, strength: f32, pace: f32, ways: u32, along: u8, clips: [u8; 3]) -> Breed {
    Breed { radius, length, leg, size, strength, pace, ways, along, clips }
}

/// By `creature_type`.
#[rustfmt::skip]
pub static BREEDS: [Breed; 105] = [
    breed([0.15, 0.55, 0.03], 1.0, 0.5, 1.0, 0x81, 3, [8, 8, 0]), // 0 Badger
    breed([0.15, 0.45, 0.13], 3.0, 3.0, 1.0, 0x30, 3, [12, 7, 0]), // 1 Grizzly Bear
    breed([0.15, 0.45, 0.13], 2.0, 2.0, 1.0, 0x30, 3, [12, 7, 0]), // 2 Black Bear
    breed([0.15, 0.45, 0.13], 4.0, 3.5, 1.0, 0x30, 3, [12, 7, 0]), // 3 Polar Bear
    breed([0.16, 0.0, 0.03], 1.0, 0.2, 1.0, 0x401, 3, [11, 8, 0]), // 4 Barnevelder Chicken
    breed([0.16, 0.0, 0.03], 1.0, 0.2, 1.0, 0x401, 3, [11, 8, 0]), // 5 Marans Chicken
    breed([0.16, 0.0, 0.03], 1.0, 0.2, 1.0, 0x401, 3, [11, 8, 0]), // 6 Orpington Fowl
    breed([0.16, 0.0, 0.03], 1.0, 0.2, 1.0, 0x401, 3, [11, 8, 0]), // 7 Sussex Fowl
    breed([0.14, 0.42, 0.15], 4.0, 2.0, 1.0, 0x400, 3, [4, 3, 0]), // 8 Angus Cow
    breed([0.14, 0.42, 0.15], 4.0, 2.0, 1.0, 0x400, 3, [4, 3, 0]), // 9 Hereford Cow
    breed([0.14, 0.42, 0.15], 4.0, 2.0, 1.0, 0x400, 3, [4, 3, 0]), // 10 Highland Cow
    breed([0.14, 0.42, 0.15], 4.0, 2.0, 1.0, 0x400, 3, [4, 3, 0]), // 11 Holstein Cow
    breed([0.35, 0.9, 0.45], 1.5, 2.0, 1.0, 0x100, 2, [8, 4, 0]), // 12 Sasquatch
    breed([0.35, 0.9, 0.45], 1.5, 2.0, 1.0, 0x100, 2, [8, 4, 0]), // 13 Yeti
    breed([0.15, 0.4, 0.2], 2.7, 1.0, 1.0, 0x80, 3, [9, 6, 0]), // 14 Red Deer
    breed([0.15, 0.4, 0.2], 2.9, 1.0, 1.0, 0x80, 3, [9, 6, 0]), // 15 Red Deer
    breed([0.15, 0.4, 0.2], 2.7, 1.0, 1.0, 0x80, 3, [9, 6, 0]), // 16 Sika Deer
    breed([0.15, 0.4, 0.2], 2.9, 1.0, 1.0, 0x80, 3, [9, 6, 0]), // 17 Sika Deer
    breed([0.25, 0.25, 0.04], 1.0, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 18 Beagle
    breed([0.25, 0.25, 0.04], 1.3, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 19 Border collie
    breed([0.25, 0.25, 0.04], 1.6, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 20 Boxer
    breed([0.2, 0.25, 0.02], 0.8, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 21 Corgi
    breed([0.2, 0.25, -0.01], 0.8, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 22 Dachschund
    breed([0.25, 0.25, 0.04], 1.2, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 23 Dalmatian
    breed([0.25, 0.25, 0.04], 1.3, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 24 Dobermann
    breed([0.25, 0.25, 0.04], 1.3, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 25 German Shepherd
    breed([0.25, 0.25, 0.04], 1.2, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 26 Greyhound
    breed([0.25, 0.25, 0.04], 0.7, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 27 Jack Russell
    breed([0.25, 0.25, 0.04], 1.3, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 28 Labrador
    breed([0.25, 0.25, 0.04], 1.6, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 29 Newfoundland
    breed([0.25, 0.25, 0.0], 0.8, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 30 Pug
    breed([0.25, 0.25, 0.03], 0.8, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 31 Shiba Inu
    breed([0.25, 0.25, 0.04], 1.4, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 32 Siberian Husky
    breed([0.25, 0.25, 0.04], 1.5, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 33 St Bernard
    breed([0.25, 0.25, 0.04], 1.2, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 34 Vizla
    breed([0.25, 0.25, 0.04], 0.6, 0.5, 1.0, 0x44F, 3, [1, 7, 0]), // 35 Yorkshire Terrier
    breed([0.22, 0.3, 0.06], 1.0, 0.5, 1.0, 0x81, 3, [6, 6, 0]), // 36 Red Fox
    breed([0.22, 0.3, 0.06], 1.0, 0.5, 1.0, 0x81, 3, [6, 6, 0]), // 37 Arctic Fox
    breed([0.16, 0.35, 0.14], 1.8, 1.0, 1.0, 0x401, 3, [5, 2, 0]), // 38 Alpine Goat
    breed([0.16, 0.35, 0.14], 1.8, 1.0, 1.0, 0x401, 3, [5, 2, 0]), // 39 Bengal Goat
    breed([0.16, 0.35, 0.14], 1.8, 1.0, 1.0, 0x401, 3, [5, 2, 0]), // 40 Oberhasli Goat
    breed([0.16, 0.35, 0.14], 1.8, 1.0, 1.0, 0x401, 3, [5, 2, 0]), // 41 Saanen Goat
    breed([0.3, 0.1, 0.0], 0.8, 0.25, 1.0, 0x81, 3, [4, 9, 0]), // 42 Arctic Hare
    breed([0.3, 0.1, 0.0], 0.8, 0.25, 1.0, 0x81, 3, [4, 9, 0]), // 43 Irish Hare
    breed([0.3, 0.1, 0.0], 0.8, 0.25, 1.0, 0x81, 3, [4, 9, 0]), // 44 Mountain Hare
    breed([0.15, 0.35, 0.16], 4.5, 2.0, 1.0, 0x400, 3, [6, 2, 0]), // 45 Clydesdale Horse
    breed([0.15, 0.35, 0.16], 4.0, 2.0, 1.0, 0x400, 3, [6, 2, 0]), // 46 Friesian Horse
    breed([0.15, 0.35, 0.16], 4.0, 2.0, 1.0, 0x400, 3, [6, 2, 0]), // 47 Haflinher Horse
    breed([0.15, 0.35, 0.16], 4.0, 2.0, 1.0, 0x400, 3, [6, 2, 0]), // 48 Welara Horse
    breed([0.2, 0.35, 0.1], 1.0, 0.5, 1.0, 0x81, 3, [0, 0, 0]), // 49 Muntjac
    breed([0.2, 0.35, 0.1], 1.0, 0.5, 1.0, 0x81, 3, [0, 0, 0]), // 50 Muntjac
    breed([0.06, 0.11, 0.04], 3.5, 0.25, 1.0, 0x280, 2, [9, 5, 0]), // 51 Gentoo Penguin
    breed([0.2, 0.5, 0.05], 1.2, 0.5, 1.0, 0x401, 3, [9, 2, 0]), // 52 Angeln Saddleback Pig
    breed([0.2, 0.5, 0.05], 1.2, 0.5, 1.0, 0x401, 3, [9, 2, 0]), // 53 Old Spot Pig
    breed([0.2, 0.5, 0.05], 1.2, 0.5, 1.0, 0x401, 3, [9, 2, 0]), // 54 Tamworth Pig
    breed([0.2, 0.5, 0.05], 1.2, 0.5, 1.0, 0x401, 3, [9, 2, 0]), // 55 Yorkshire Pig
    breed([0.18, 0.6, 0.0], 1.5, 1.0, 1.0, 0x280, 3, [13, 5, 0]), // 56 Polar Seal
    breed([0.2, 0.35, 0.09], 1.6, 1.0, 1.0, 0x401, 3, [13, 5, 0]), // 57 Black Nose Sheep
    breed([0.2, 0.35, 0.09], 1.6, 1.0, 1.0, 0x401, 3, [13, 5, 0]), // 58 Highlander Sheep
    breed([0.2, 0.35, 0.09], 1.6, 1.0, 1.0, 0x401, 3, [13, 5, 0]), // 59 Mule Sheep
    breed([0.2, 0.35, 0.07], 1.0, 1.0, 1.0, 0x401, 3, [5, 5, 0]), // 60 Scottish Wildcat
    breed([0.2, 0.3, 0.12], 2.0, 2.0, 1.0, 0x30, 3, [9, 7, 0]), // 61 Arctic Wolf
    breed([0.2, 0.3, 0.12], 2.0, 2.0, 1.0, 0x30, 3, [9, 7, 0]), // 62 Costal Wolf
    breed([0.2, 0.3, 0.12], 2.0, 2.0, 1.0, 0x30, 3, [9, 7, 0]), // 63 Plains Wolf
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 64 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 65 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 66 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 67 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 68 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 69 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 70 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 71 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 72 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 73 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 74 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 75 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 76 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 77 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 78 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 79 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 80 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 81 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 82 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 83 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 84 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 85 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 86 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 87 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 88 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 89 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 90 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 91 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 92 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 93 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 94 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 95 Zombie
    breed([0.35, 0.9, 0.45], 1.0, 1.0, 1.0, 0x800, 2, [5, 8, 5]), // 96 Zombie
    breed([0.2, 0.4, 0.09], 3.65, 2.0, 0.6, 0x0, 3, [8, 4, 0]), // 97 Buffalo
    breed([0.2, 0.4, 0.16], 2.5, 1.0, 0.8, 0x0, 3, [6, 8, 0]), // 98 Bighorn Sheep
    breed([0.2, 0.15, 0.0], 1.0, 0.1, 1.0, 0x81, 3, [6, 0, 0]), // 99 Roadrunner
    breed([0.2, 0.5, 0.05], 2.4, 1.5, 0.9, 0x30, 3, [11, 6, 0]), // 100 Mountain Lion
    breed([0.17, 1.1, 0.0], 2.75, 2.0, 0.6, 0x30, 3, [12, 3, 0]), // 101 Crocodile
    breed([0.25, 0.5, 0.02], 1.5, 0.7, 1.0, 0x80, 3, [1, 7, 0]), // 102 Coyote
    breed([0.2, 0.3, 0.0], 1.0, 0.1, 1.0, 0x80, 3, [3, 7, 0]), // 103 Gila Monster
    breed([0.25, 0.15, 0.0], 1.0, 0.3, 0.2, 0x1, 3, [7, 9, 0]), // 104 Desert Tortoise
];

/// What event 170 says; the host hears it as well a tick later and is set
/// back to it (0x1406F8DF0, case 0xAA).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Told {
    pub state: u32,
    pub ticks: u32,
    pub goal: [f64; 3],
    pub timer: u32,
    pub rng: u32,
    pub target: i32,
    /// `+1160`: what it is after to fetch, -1.
    pub fetches: i32,
}

/// What a creature does that others notice.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Deed {
    /// Event 170.
    Tell(Told),
    /// Event 171 `play_creature_sfx`: which of its three kinds of sounds,
    /// and which of them.
    Sound { group: u8, clip: u8 },
    /// Event 102 with this much.
    Bite { target: u32, amount: f32 },
    /// A push of 10 000 N away from it for one step, at this point counted
    /// from the body of whom it bit.
    Shove { target: u32, force: [f32; 3], at: [f32; 3] },
    /// Event 109: it has the character by the leg, or no more.
    Seize(u32),
    LetGo,
    /// Request 6 to the server itself: it takes this up with its mouth.
    Take(u32),
    /// Its bodies get the trunk's velocity and 4 m/s up.
    Jump,
}

/// Something a dog goes after.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thing {
    pub at: [f64; 3],
    /// Somebody has it (`movable+889`).
    pub held: bool,
}

/// Where whom it follows went (80 bytes): on the ground or on a body of a
/// vehicle, then with the place on that.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Crumb {
    pub jump: bool,
    pub on: Option<((u32, u32), [f64; 3])>,
    pub at: [f64; 3],
}

/// Another object as a creature sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Other {
    pub id: u32,
    pub at: [f64; 3],
    pub what: What,
    pub health: f32,
    /// `+940`: it is following someone.
    pub follows: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum What {
    /// `char_type` (`+296`).
    Character { kind: u32 },
    Creature { ways: u32 },
}

/// What a creature asks of the world.
pub trait Land {
    /// The C library's `rand()`.
    fn rand(&mut self) -> i32;
    /// The setting `sharks` (aggressive animals).
    fn aggressive(&self) -> bool;
    /// Every other character and creature with an entity, in the order of
    /// the objects.
    fn others(&self, id: u32) -> Vec<Other>;
    fn other(&self, id: u32) -> Option<Other>;
    /// Whom a look from one place to another meets first (rays 127 / 191).
    fn seen_first(&self, from: [f64; 3], to: [f64; 3]) -> Option<u32>;
    /// All that is between two places and whose it is, with the place it is
    /// met and the square of how far off that is (rays 127 / 255).
    fn between(&self, from: [f64; 3], to: [f64; 3]) -> Vec<(u32, [f64; 3], f32)>;
    /// Where a character's head is, as others look at it (`sub_1404452C0`).
    fn head(&self, id: u32) -> Option<[f64; 3]>;
    /// What a dog would fetch within 10 m and nobody has, in the order of
    /// the objects.
    fn thrown(&self, near: [f64; 3]) -> Vec<u32>;
    fn thing(&self, id: u32) -> Option<Thing>;
    /// The crumb a character leaves where it is now, if any (at the last
    /// one's place none).
    fn crumb(&mut self, of: u32, last: Option<[f64; 3]>) -> Option<Crumb>;
    /// Where a place on a vehicle's body is now.
    fn on_vehicle(&self, on: (u32, u32), place: [f64; 3]) -> Option<[f64; 3]>;
    /// The nearest noise loud enough to be heard here, and the square of
    /// how far off it is.
    fn noise(&self, at: [f64; 3]) -> Option<([f64; 3], f32)>;
}

/// The bodies for one step (`sub_140470700`'s end).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Strides {
    /// The trunk's angular factor by axis, and its spin.
    pub factor: [f32; 3],
    pub spin: [f32; 3],
    /// The balls' spin and angular factor, and whether they are roused.
    pub feet: [f32; 3],
    pub feet_factor: f32,
    pub rouse: bool,
    /// A force on the trunk's centre: it swims.
    pub push: Option<[f32; 3]>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Creature {
    pub id: u32,
    pub breed: &'static Breed,
    pub model: &'static model::Model,
    /// `+516`: the kind's size times the object's scale.
    pub size: f32,
    /// `+968`, and `+972`: the state the players know of.
    pub state: u32,
    known: u32,
    /// `+976`: its own `rand()`.
    rng: u32,
    /// `+980`, `+1084`: two counts of ticks in the state.
    timer: u32,
    ticks: u32,
    /// `+984`.
    pub goal: [f64; 3],
    /// `+1008`: how alarmed it is, 0 to 10.
    pub alarm: i32,
    /// `+1068`: how fast it goes, m/s.
    pub pace: f32,
    /// `+1136`: whom it is about, and what it knows of them (`+1144`).
    pub target: Option<u32>,
    near: Option<Other>,
    /// `+856`: whom it has by the leg.
    pub holds: Option<u32>,
    /// The same for an object, in its mouth.
    pub carries: Option<u32>,
    /// `+1160`, `+1168`: what it is after to fetch.
    fetches: Option<u32>,
    prey: Option<Thing>,
    /// `+1088`: where whom it follows went, and for how many ticks it came
    /// to none of those places (`+1112`).
    trail: VecDeque<Crumb>,
    lost: u32,
    /// `+1032`: it stands on something.
    pub grounded: bool,
    /// `+3512`: ticks until it makes a sound again.
    hush: i32,
    /// `+3516`: how deep in the water it is, 0 to 1.
    pub wet: f32,
    /// `+3520`: the water's height, and the flow as it carries it.
    water: f32,
    flow: [f32; 3],
    /// `+1012`: whether it looks at the head this time.
    looks_up: bool,
    /// `+1013`.
    pub alive: bool,
    /// `+924`: its velocity the tick before.
    before: [f32; 3],
    pub harm: Harm,
    /// The object's `+1020`: its health at the end of the last pass.
    pub last_health: f32,
    /// The events of the last tick, to be heard at the next.
    told: Option<Told>,
}

/// What is done to it in a tick (`+1016..+1028`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Harm {
    /// `+1016`: it was knocked about, picked up (`sub_1404A12C0`) or took
    /// hold of somebody (`sub_1404A3100`); nothing counts that down again.
    pub knocked: bool,
    /// Rates, a second.
    pub rate: f32,
    pub burn: f32,
    /// Added at once.
    pub blow: f32,
}

/// Where it is, for its health.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Around {
    pub seconds: f32,
    /// Its own height.
    pub height: f64,
    pub velocity: [f32; 3],
    /// It sits (`+1120`).
    pub seated: bool,
    /// What its seat heals (`seat_health_per_sec`), none without a seat.
    pub bed: Option<f32>,
    /// The shares of oxygen and of carbon dioxide in the air of the
    /// compartment it is in, if it is in one.
    pub air: Option<[f32; 2]>,
    /// The radiation where it is (`sub_140277D50`).
    pub radiation: f32,
    /// The least of what the fires near it take, a second, 0 or less
    /// (`sub_140631D90`: 20 at a full fire's centre); only every 64th tick.
    pub fires: Option<f32>,
}

/// What came of a tick of its health.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Fared {
    /// Event 103 is due.
    pub tell: bool,
    pub died: bool,
    /// Its time is up: the object goes.
    pub lost: bool,
}

fn step(rng: &mut u32) -> f32 {
    *rng = rng.wrapping_mul(214_013).wrapping_add(2_531_011);
    ((*rng >> 16) & 0x7FFF) as f32 / 32767.0
}

fn between(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|i| a[i] - b[i])
}

fn square(d: [f64; 3]) -> f32 {
    (d[1] * d[1] + d[0] * d[0] + d[2] * d[2]) as f32
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[1] * b[1] + a[0] * b[0] + a[2] * b[2]
}

/// `sub_1400D8F20`.
fn unit(v: [f32; 3]) -> [f32; 3] {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if n > 0.0 {
        v.map(|c| c / n)
    } else {
        [1.0, 0.0, 0.0]
    }
}

/// The same in a plane.
fn unit2(a: f32, b: f32) -> [f32; 2] {
    let n = (a * a + b * b).sqrt();
    if n > 0.0 {
        [a / n, b / n]
    } else {
        [1.0, 0.0]
    }
}

/// The angle that turns `a` onto `b`, by the better of its two signs
/// (`sub_1400D8B70`).
fn angle_onto(a: [f32; 2], b: [f32; 2]) -> f32 {
    let angle = (a[1] * b[1] + a[0] * b[0]).clamp(-1.0, 1.0).acos();
    let off = |t: f32| (b[0] - (a[0] * t.cos() - a[1] * t.sin())).abs() + (b[1] - (a[0] * t.sin() + a[1] * t.cos())).abs();
    if off(-angle) <= off(angle) {
        -angle
    } else {
        angle
    }
}

/// The way it looks: against its Z.
fn ahead(frame: &Frame) -> [f64; 3] {
    frame.axes[2].map(|v| -v)
}

impl Creature {
    /// A new one (`sub_14046BF20`). `None` for a kind there is not.
    pub fn new(id: u32, kind: u32, scale: f32, at: [f64; 3]) -> Option<Creature> {
        let breed = BREEDS.get(kind as usize)?;
        let mut rng = id;
        let mut draw = || {
            rng = rng.wrapping_mul(214_013).wrapping_add(2_531_011);
            ((rng >> 16) & 0x7FFF) % 301
        };
        let (timer, ticks) = (draw(), draw());
        Some(Creature {
            id,
            breed,
            model: model::MODELS.get(kind as usize)?,
            size: breed.size * scale,
            state: state::IDLE,
            known: state::IDLE,
            rng,
            timer,
            ticks,
            goal: at,
            alarm: 0,
            pace: 0.0,
            target: None,
            near: None,
            holds: None,
            carries: None,
            fetches: None,
            prey: None,
            trail: VecDeque::new(),
            lost: 0,
            grounded: false,
            hush: 0,
            wet: 0.0,
            water: 0.0,
            flow: [0.0; 3],
            looks_up: true,
            alive: true,
            before: [0.0; 3],
            harm: Harm::default(),
            last_health: 100.0,
            told: None,
        })
    }

    /// Its capsule's radius, length and mass, and how far under its middle
    /// the balls' middles are; their radius is 0.95 of its own.
    pub fn body(&self) -> (f32, f32, f32, f32) {
        let (b, s) = (self.breed, self.size);
        (s * b.radius, s * b.length, s * MASS, (s * b.leg + GAP) + (s * b.radius) * 0.05)
    }

    fn is(&self, way: u32) -> bool {
        self.breed.ways & way != 0
    }

    fn reset(&mut self) {
        (self.ticks, self.timer, self.lost) = (0, 0, 0);
        self.trail.clear();
    }

    /// `sub_14046CC70`.
    pub fn set_state(&mut self, new: u32) {
        match new {
            state::IDLE => self.forget(),
            state::ALERT => self.alarm = self.alarm.clamp(1, 2),
            state::ATTACK => self.alarm = self.alarm.clamp(3, 10),
            _ => {}
        }
        self.known = self.state;
        self.state = new;
        self.reset();
    }

    fn forget(&mut self) {
        self.set_target(None);
        self.alarm = 0;
    }

    /// Whether it is under water, by its depth in it.
    pub fn drowns(&self) -> bool {
        self.wet > 0.949_999_99
    }

    /// Whether it breathes at all: a swimmer does not
    /// (0x140631D90, `LABEL_299`).
    pub fn breathes(&self) -> bool {
        !self.is(way::SWIMS)
    }

    /// Its body stands still from one tick to the next (`sub_14046F090`).
    pub fn stopped(&mut self) {
        self.before = [0.0; 3];
    }

    /// How a seat has it (`sub_1404A1500`), to the seat's side, up and
    /// front from its `seat_offset`: with `seat_render`, and in a bed
    /// (`seat_pose` 3) on its back.
    pub fn in_seat(&self, pose: u32, render: [f32; 3]) -> [f32; 3] {
        let radius = self.size * self.breed.radius;
        if pose != 3 {
            return [0.0, ((render[1] + 0.449_999_99) - 0.079_999_998) + radius, -0.1];
        }
        let forth = ((((self.size * self.breed.leg) - GAP) - (radius * 0.050_000_001)) + (radius - (radius * 0.050_000_001))) + 0.07;
        [render[0] + 0.0, render[1] + 0.400_000_01, forth + render[2]]
    }

    /// `sub_14046CD50`.
    pub fn set_target(&mut self, target: Option<u32>) {
        self.target = target;
        self.near = None;
    }

    /// A character pets it (request 103): what the players are told.
    pub fn petted(&mut self, by: u32) -> Told {
        self.set_state(state::PETTED);
        self.set_target(Some(by));
        self.telling()
    }

    fn telling(&mut self) -> Told {
        let told = Told {
            state: self.state,
            ticks: self.ticks,
            goal: self.goal,
            timer: self.timer,
            rng: self.rng,
            target: self.target.map_or(-1, |t| t as i32),
            fetches: self.fetches.map_or(-1, |t| t as i32),
        };
        self.told = Some(told);
        told
    }

    /// The host hears its own event 170 of the tick before.
    fn hear(&mut self) {
        let Some(told) = self.told.take() else { return };
        (self.state, self.known) = (told.state, told.state);
        (self.ticks, self.timer, self.goal, self.rng) = (told.ticks, told.timer, told.goal, told.rng);
        self.target = (told.target != -1).then_some(told.target as u32);
        self.fetches = (told.fetches != -1).then_some(told.fetches as u32);
    }

    /// The first half of the pass (`sub_140631D90`), before its mind's
    /// tick: what it hears of itself, whom it sees, and whom it is about.
    pub fn sense(&mut self, frame: &Frame, tick: u32, land: &mut dyn Land, deeds: &mut Vec<Deed>) {
        self.hear();
        if (self.id ^ tick) & 0x3F == 0 {
            self.look_around(frame, tick, land, deeds);
        }
        self.near = match self.target.and_then(|t| land.other(t)) {
            Some(other) => Some(other),
            None => {
                self.target = None;
                self.near
            }
        };
        self.prey = self.fetches.and_then(|id| land.thing(id));
        if self.prey.is_none() {
            self.fetches = None;
        }
        // Whom it is after lies dead.
        if self.state == state::ATTACK && self.near.is_some_and(|n| n.health <= 0.0) {
            self.set_state(state::ALERT);
        }
        if self.state == state::FOLLOW {
            self.follow_scent(land);
        }
        // It has come to what it fetches.
        if let (true, state::FETCH, Some(id), Some(prey)) = (self.is(way::FETCHES), self.state, self.fetches, self.prey) {
            if !prey.held && square(between(prey.at, frame.at)) < 1.0 {
                deeds.push(Deed::Take(id));
                self.set_state(if self.target.is_some() { state::FOLLOW } else { state::IDLE });
            }
        }
    }

    /// The trail of whom it follows: what is on a vehicle goes with it, and
    /// it goes on to where they are now.
    fn follow_scent(&mut self, land: &mut dyn Land) {
        let Some(near) = self.near.filter(|n| matches!(n.what, What::Character { .. })) else { return };
        for c in &mut self.trail {
            if let Some(at) = c.on.and_then(|(on, place)| land.on_vehicle(on, place)) {
                c.at = at;
            }
        }
        if let Some(crumb) = land.crumb(near.id, self.trail.back().map(|c| c.at)) {
            self.trail.push_back(crumb);
        }
    }

    /// Something thrown near it (0x140631D90, `LABEL_75`).
    fn notices(&mut self, id: u32) {
        if self.state != state::FETCH && self.holds.is_none() && self.carries.is_none() {
            self.set_state(state::FETCH);
            (self.fetches, self.prey) = (Some(id), None);
        }
    }

    fn look_around(&mut self, frame: &Frame, tick: u32, land: &mut dyn Land, deeds: &mut Vec<Deed>) {
        let hunts = self.is(way::MONSTER | way::HUNTS) && land.aggressive();
        let front = ahead(frame);
        let (mut greeted, mut feared, mut seen) = (f32::MAX, f32::MAX, None::<(f32, Other)>);
        let greets = self.is(way::GREETS) && (self.id ^ tick) & 0x3FF == 0;
        // Most breeds heed nobody.
        let heeds = hunts || greets || self.is(way::SHY | way::VERY_SHY);
        let mut thrown = if self.is(way::FETCHES) { land.thrown(frame.at) } else { Vec::new() }.into_iter().peekable();
        for other in if heeds { land.others(self.id) } else { Vec::new() } {
            while let Some(id) = thrown.next_if(|t| *t < other.id) {
                self.notices(id);
            }
            let d = between(other.at, frame.at);
            let far = square(d);
            if let What::Character { kind } = other.what {
                if greets && self.state <= state::WANDER && kind == 1 && !other.follows && far > 100.0 && far < 40_000.0 && greeted > far {
                    greeted = far;
                    if self.target != Some(other.id) {
                        self.set_state(state::GREET);
                        self.set_target(Some(other.id));
                    }
                }
                if (self.is(way::SHY) && far < 100.0 || self.is(way::VERY_SHY) && far < 10_000.0) && feared > far {
                    feared = far;
                    self.set_state(state::STARTLED);
                    self.goal = [0, 1, 2].map(|i| frame.at[i] + (frame.at[i] - other.at[i]) * 100.0);
                }
            }
            if !hunts || other.health <= 0.0 || far >= 2500.0 || dot(d, front) <= 0.0 || seen.is_some_and(|(s, _)| s <= far) {
                continue;
            }
            if let What::Creature { ways } = other.what {
                if ways & self.breed.ways & (way::MONSTER | way::HUNTS) != 0 {
                    continue;
                }
            }
            // It looks at the head and at the middle by turns.
            let head = if self.looks_up && matches!(other.what, What::Character { .. }) { land.head(other.id) } else { None };
            let to = head.unwrap_or(other.at);
            self.looks_up = !self.looks_up;
            if land.seen_first(self.eye(frame), to) == Some(other.id) {
                seen = Some((far, other));
            }
        }
        for id in thrown {
            self.notices(id);
        }
        if !self.is(way::MONSTER | way::HUNTS) {
            return;
        }
        // A noise nearer than whom it sees is what it goes to, as long as
        // nothing alarmed it.
        let noise = if self.alarm <= 0 && land.aggressive() { land.noise(frame.at) } else { None };
        let noise = noise.filter(|(_, far)| seen.is_none_or(|(s, _)| s > *far)).map(|(at, _)| at);
        match (seen, noise) {
            (Some((_, other)), _) => {
                self.alarm += 1;
                if self.holds.is_none() {
                    self.set_target(Some(other.id));
                }
                self.goal = noise.unwrap_or(other.at);
            }
            (None, Some(at)) => {
                if self.alarm <= 1 {
                    self.alarm += 1;
                }
                self.set_target(None);
                self.goal = at;
            }
            (None, None) => {
                self.alarm -= 1;
                self.set_target(None);
            }
        }
        let told = self.telling();
        deeds.push(Deed::Tell(told));
    }

    /// The water on it (`sub_140473A00`): the force at its trunk's centre,
    /// and its linear and angular damping. `inside`: the water of a
    /// vehicle's compartment, whose flow carries it as fast at any depth.
    pub fn soak(&mut self, frame: &Frame, water: Water, inside: bool) -> ([f32; 3], [f32; 2]) {
        let (b, s) = (self.breed, self.size);
        let most = (b.radius * 0.800_000_01) * s;
        let half = (b.radius * 0.5) * s;
        let over = (frame.at[1] - f64::from(water.height)) as f32;
        let sunk = (-(over - half) / (half + half)).clamp(0.0, 1.0);
        let still = if inside { 1.0 } else { ((1.0 - (f64::from(water.height) - frame.at[1]) / 10.0) as f32).clamp(0.0, 1.0) * sunk };
        let deep = (-((over - 1.0) - most) / (most + most)).clamp(0.0, 1.0);
        (self.wet, self.water) = (sunk, water.height);
        let (flow, v) = (water.flow.map(|f| f * still), frame.velocity);
        self.flow = flow;
        let lift = if self.is(way::SWIMS) { 0.349_999_99 } else { 0.400_000_01 };
        let twice = sunk + sunk;
        let force = [
            ((flow[0] - v[0]) * twice + 0.0) * 60.0,
            ((lift * (MASS * s) + 0.1) * sunk + (flow[1] - v[1]) * twice) * 60.0,
            ((flow[2] - v[2]) * twice + 0.0) * 60.0,
        ];
        (force, [0.0, deep * 0.9 + 0.050_000_001])
    }

    /// Its mind and its legs for a tick (`sub_14046C410`, `sub_140470700`).
    /// `held`: someone carries it, or it sits. `None` when nothing moves
    /// it.
    pub fn live(&mut self, frame: &Frame, held: bool, land: &mut dyn Land, deeds: &mut Vec<Deed>) -> Option<Strides> {
        if self.hush > 0 {
            self.hush -= 1;
        }
        if !self.alive {
            return None;
        }
        if self.state != state::ATTACK && self.holds.is_some() {
            deeds.push(Deed::LetGo);
        }
        self.alarm = self.alarm.clamp(0, 10);
        let mut period = 300;
        let mut told = false;
        let strides = if held {
            self.pace = 0.0;
            None
        } else {
            let speed = self.think(frame, land, deeds, &mut period, &mut told);
            Some(self.stride(frame, speed))
        };
        self.rng = self.rng.wrapping_mul(214_013).wrapping_add(2_531_011);
        let clips = i32::from(self.breed.clips[0]);
        if ((self.rng >> 16) & 0x7FFF) % (period + 1) == 0 && clips != 0 && self.hush == 0 {
            deeds.push(Deed::Sound { group: 0, clip: (land.rand() % clips) as u8 });
        }
        if told || self.state != self.known {
            let told = self.telling();
            deeds.push(Deed::Tell(told));
        }
        strides
    }

    /// `sub_14046CD70`.
    fn growl(&mut self, land: &mut dyn Land, deeds: &mut Vec<Deed>) {
        let clips = i32::from(self.breed.clips[1]);
        if clips != 0 && self.hush == 0 {
            self.hush = land.rand() % 40 + 40;
            deeds.push(Deed::Sound { group: 1, clip: (land.rand() % clips) as u8 });
        }
    }

    /// A place to its side and before it, as far as it says.
    fn somewhere(&self, frame: &Frame, side: f32, forth: f32) -> [f64; 3] {
        let [x, y, z] = frame.axes;
        [0, 1, 2].map(|i| f64::from(side) * x[i] + y[i] * 0.0 + f64::from(forth) * z[i] + frame.at[i])
    }

    /// What it is up to: the share of its pace it goes at.
    fn think(&mut self, frame: &Frame, land: &mut dyn Land, deeds: &mut Vec<Deed>, period: &mut u32, told: &mut bool) -> f32 {
        let d = between(self.goal, frame.at);
        let far = square(d);
        let flat = square([d[0], 0.0, d[2]]);
        let mut speed = 1.0;
        match self.state {
            state::WANDER => {
                if self.alarm >= 1 {
                    self.set_state(state::ALERT);
                    speed = 0.0;
                } else {
                    self.timer += 1;
                    if self.timer > 300 {
                        self.timer = 0;
                        if self.is(way::SWIMS) && self.wet > 0.25 {
                            let forth = step(&mut self.rng) * 15.0;
                            let side = step(&mut self.rng) * 20.0 - 10.0;
                            self.goal = self.somewhere(frame, side, -5.0 - forth);
                        } else if step(&mut self.rng) + 0.0 < 0.600_000_02 {
                            let forth = step(&mut self.rng) * 5.0;
                            let side = step(&mut self.rng) * 20.0 - 10.0;
                            self.goal = self.somewhere(frame, side, -5.0 - forth);
                        }
                        *told = true;
                    }
                    if flat <= 1.0 {
                        speed = 0.0;
                    } else if self.wet <= 0.25 {
                        speed = 0.2;
                    }
                }
            }
            state::GO => {
                if flat < 9.0 {
                    self.set_state(state::IDLE);
                    speed = 0.0;
                } else {
                    if flat < 25.0 {
                        speed = 0.2;
                    }
                    if self.alarm > 1 {
                        self.set_state(state::ALERT);
                    }
                }
            }
            state::FETCH => {
                speed = 0.0;
                let mut done = self.ticks > 900;
                if let (true, Some(prey), None, None) = (self.is(way::FETCHES), self.prey, self.holds, self.carries) {
                    done |= prey.held;
                    self.goal = prey.at;
                    speed = if far >= 4.0 { 1.0 } else { 0.2 };
                }
                if done {
                    self.set_state(if self.target.is_some() { state::FOLLOW } else { state::IDLE });
                    *told = true;
                }
            }
            state::FOLLOW => speed = self.follow(frame, deeds),
            state::GREET => match self.near {
                Some(near) if self.ticks < 80 => {
                    self.goal = near.at;
                    speed = 0.1;
                }
                Some(_) if self.ticks < 130 => {
                    speed = 0.0;
                    if self.ticks % 30 == 0 {
                        self.growl(land, deeds);
                    }
                }
                _ => {
                    self.set_state(state::IDLE);
                    speed = 0.0;
                }
            },
            state::STARTLED => {
                *period = 100;
                if self.ticks > 300 {
                    self.set_state(state::WANDER);
                }
            }
            state::HURT => {
                *period = 100;
                if self.ticks == 0 || {
                    step(&mut self.rng);
                    ((self.rng >> 16) & 0x7FFF) % 61 == 0
                } {
                    let forth = step(&mut self.rng) * 25.0;
                    let side = step(&mut self.rng) * 200.0 - 100.0;
                    self.goal = self.somewhere(frame, side, -50.0 - forth);
                    *told = true;
                }
                if self.ticks > 600 {
                    self.set_state(state::WANDER);
                }
            }
            state::PETTED => {
                if self.ticks > 150 {
                    self.set_state(state::IDLE);
                }
                speed = 0.0;
                self.goal = frame.at;
            }
            state::ALERT => {
                speed = if flat >= 4.0 { 0.2 } else { 0.0 };
                if self.alarm >= 3 {
                    self.set_state(state::ATTACK);
                    self.growl(land, deeds);
                    self.alarm = 10;
                } else if self.ticks > 600 && self.alarm <= 0 {
                    self.set_state(state::IDLE);
                }
            }
            state::ATTACK => speed = self.attack(frame, far, land, deeds),
            _ => {
                speed = 0.0;
                if self.alarm >= 1 {
                    self.set_state(state::ALERT);
                } else {
                    self.goal = frame.at;
                    if self.ticks > 600 {
                        self.set_state(state::WANDER);
                    }
                }
            }
        }
        if self.wet > 0.25 {
            self.goal[1] = if self.is(way::SWIMS) { f64::from(self.water - 5.0) } else { frame.at[1] };
        }
        self.ticks += 1;
        speed
    }

    /// After whom it is about, from one place they were at to the next
    /// (0x140470700, case 4).
    fn follow(&mut self, frame: &Frame, deeds: &mut Vec<Deed>) -> f32 {
        let Some(near) = self.near else { return 0.0 };
        self.lost += 1;
        let far = |at: [f64; 3]| square(between(at, frame.at));
        let mut k = 0;
        while k < self.trail.len() && !self.trail[k].jump {
            if far(self.trail[k].at) < 2.0 {
                self.trail.drain(..k);
                (k, self.lost) = (0, 0);
            }
            k += 1;
        }
        self.goal = near.at;
        if let Some(first) = self.trail.front().copied() {
            self.goal = first.at;
            if far(first.at) < 3.0 {
                if first.jump && self.grounded {
                    deeds.push(Deed::Jump);
                }
                self.trail.pop_front();
                self.lost = 0;
            }
        }
        if !self.trail.is_empty() && self.lost > 300 {
            self.set_state(state::IDLE);
            return 0.0;
        }
        match far(near.at) {
            d if d < 2.0 => 0.0,
            d if d < 16.0 => 0.25,
            _ => 1.0,
        }
    }

    fn attack(&mut self, frame: &Frame, far: f32, land: &mut dyn Land, deeds: &mut Vec<Deed>) -> f32 {
        if let Some(near) = self.near {
            self.goal = near.at;
        }
        let mut speed = if self.timer <= 60 { 0.2 } else { 1.3 };
        self.timer += 1;
        if let (true, Some(held)) = (self.is(way::DRAGS), self.holds) {
            // Backwards, with whom it has.
            if self.wet < 0.25 {
                speed = -0.15;
            }
            if self.timer % 30 == 0 {
                deeds.push(Deed::Bite { target: self.target.unwrap_or(held), amount: 5.0 });
            }
            if self.timer >= 300 {
                deeds.push(Deed::LetGo);
                self.set_state(state::IDLE);
            }
        } else if let Some(near) = self.near.filter(|_| self.timer > 60 && far < 25.0) {
            if self.reaches(frame, &near, land) {
                self.timer = 0;
                let d = between(self.goal, frame.at).map(|v| v as f32);
                let character = matches!(near.what, What::Character { .. });
                if character && self.is(way::DRAGS) {
                    deeds.push(Deed::Seize(near.id));
                } else {
                    deeds.push(Deed::Shove { target: near.id, force: unit(d).map(|v| v * 10_000.0), at: d.map(|v| -v) });
                    deeds.push(Deed::Bite { target: near.id, amount: self.breed.strength * 25.0 });
                }
                self.growl(land, deeds);
            }
        }
        if self.alarm < 3 {
            self.set_state(state::ALERT);
        }
        speed
    }

    /// Whether its teeth reach whom it is after: before it, within its size
    /// and 0.4 of that along the ground.
    fn reaches(&self, frame: &Frame, near: &Other, land: &dyn Land) -> bool {
        let from = self.eye(frame);
        if dot(ahead(frame), between(self.goal, from)) <= 0.0 {
            return false;
        }
        land.between(from, self.goal).into_iter().any(|(id, at, square_off)| {
            let (z, x) = ((from[2] - at[2]) as f32, (from[0] - at[0]) as f32);
            id == near.id && self.size * 0.400_000_01 > (z * z + x * x).sqrt() && self.size * self.size > square_off
        })
    }

    /// `sub_140470700` from `LABEL_251`: the turn toward its goal and its
    /// pace, as spins of its trunk and of the balls under it.
    fn stride(&mut self, frame: &Frame, mut speed: f32) -> Strides {
        let d = between(self.goal, frame.at).map(|v| v as f32);
        let [right, up, _] = frame.axes.map(|a| a.map(|v| v as f32));
        let front = ahead(frame).map(|v| v as f32);
        let spin_of = |yaw: f32, pitch: f32, roll: f32| [0, 1, 2].map(|i| (yaw * up[i] + pitch * right[i]) + roll * front[i]);
        let mut spin = [0.0; 3];
        if self.wet >= 0.25 {
            let far = (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2];
            if far <= f32::EPSILON {
                speed = 0.0;
            } else {
                let near = far.sqrt().min(1.0);
                let v = frame.velocity;
                let slide = -((right[1] * v[1] + right[0] * v[0]) + right[2] * v[2]);
                let to = unit([0, 1, 2].map(|i| near * ((slide * right[i]) * 0.5) + d[i]));
                let on = |a: [f32; 3]| (to[0] * a[0] + to[1] * a[1]) + to[2] * a[2];
                let (f, u, r) = (on(front), on(up), on(right));
                let yaw = (-angle_onto(unit2(r, f), [0.0, 1.0]) * (1.0 - u.abs())) * 3.0;
                let pitch = (angle_onto(unit2(u, f), [0.0, 1.0]) * (1.0 - r.abs())) * 3.0;
                let roll = angle_onto(unit2(right[1], up[1]), [0.0, 1.0]);
                spin = spin_of(yaw, pitch, roll);
            }
        } else {
            let far = d[2] * d[2] + d[0] * d[0];
            let mut yaw = 0.0;
            if far <= f32::EPSILON {
                speed = 0.0;
            } else {
                let off = angle_onto([front[0], front[2]], unit2(d[0], d[2]));
                speed *= 1.0 - ((off.abs() * 1.75 - 0.0) / std::f32::consts::PI).clamp(0.0, 1.0) * 0.899_999_98;
                yaw = (-off * 8.0).clamp(-TURN, TURN);
            }
            let pitch = (angle_onto(unit2(up[1], front[1]), [1.0, 0.0]) * (1.0 - right[1].abs())) * 5.0;
            let roll = angle_onto(unit2(right[1], up[1]), [0.0, 1.0]) * 5.0;
            spin = spin_of(yaw, pitch, roll);
        }
        self.pace += (speed * self.breed.pace - self.pace).clamp(-0.050_000_001, 0.050_000_001);
        let pace = self.pace;
        if self.wet <= 0.25 {
            return Strides {
                factor: [spin[0], 1.0, spin[2]],
                spin,
                feet: [(pace * front[2]) * 20.0, 0.0, -(pace * front[0]) * 20.0],
                feet_factor: if pace > 0.001 { 1.0 } else { 0.000_1 },
                rouse: true,
                push: None,
            };
        }
        let s = self.size;
        let push = if self.is(way::SWIMS) {
            front.map(|v| ((s * (pace * v)) * 6.0) * 60.0)
        } else {
            [front[0], 0.0, front[2]].map(|v| ((s * (pace * v)) * 3.0) * 60.0)
        };
        Strides { factor: [1.0; 3], spin, feet: [0.0; 3], feet_factor: 0.000_1, rouse: false, push: Some(push) }
    }

    /// The other half of the pass (`sub_140631D90` from `LABEL_189`): its
    /// health for a tick.
    pub fn fare(&mut self, body: &mut Body, a: &Around, rand: Rand, deeds: &mut Vec<Deed>, due: bool) -> Fared {
        let mut fared = Fared::default();
        body.incapacitated = if body.health > 0.0 { body.incapacitated + 1 } else { body.incapacitated - 1 }.clamp(0, 36_000);
        // After the countdown, so that this alone is no news.
        let before = *body;
        if let Some(fires) = a.fires {
            self.harm.burn += fires * 64.0;
        }
        // Its seat's healing takes the place of what else it had by now, and
        // brings a dead one back; the event 101 after it is never sent, for
        // it asks for a health of 0 and over 0 at once (0x1406339CB).
        let mut decay = -0.2f32;
        if let Some(bed) = a.bed.filter(|bed| body.incapacitated > 0 && (*bed > 0.0 || body.health > 0.0)) {
            self.harm.rate = bed;
            decay = -0.2 - (bed + bed);
        }
        let mut oxygen = 0.0;
        if !self.is(way::SWIMS) {
            if body.incapacitated > 0 {
                if body.health > 0.0 && body.oxygen <= 0.0 {
                    self.harm.rate -= 10.0;
                }
                oxygen = if self.drowns() {
                    -10.0
                } else if let Some([oxygen, carbon]) = a.air {
                    if oxygen < 0.150_000_01 || carbon > 0.1 {
                        -10.0
                    } else {
                        10.0
                    }
                } else if a.height <= 6000.0 {
                    50.0
                } else {
                    let air = if a.height <= 40_000.0 { (1.0 - (a.height as f32 - 0.0) * 0.000_022_413_793).powf(5.359_502_3) } else { 0.0 };
                    (1.0 - air) * -10.0
                };
            }
            let deep = (((f64::from(self.water) - a.height) as f32 - 20.0) / 50.0).clamp(0.0, 1.0);
            if deep > 0.0 {
                self.harm.rate -= deep * 9.5 + 0.5;
            }
        }
        body.radiation = ((a.radiation + decay) * a.seconds + body.radiation).clamp(0.0, 100.0);
        if body.radiation > 10.0 {
            self.harm.burn -= body.radiation * 0.01;
        }
        let bears = if a.seated { 50.0f32 } else { 12.0 };
        let c = [0, 1, 2].map(|i| a.velocity[i] - self.before[i]);
        let change = ((c[0] * c[0] + c[1] * c[1]) + c[2] * c[2]).sqrt();
        self.before = a.velocity;
        if change > bears && !self.harm.knocked {
            self.harm.knocked = true;
            let part = (((change - bears) / (30.0 - bears)).clamp(0.0, 1.0) * 10.0 + 0.5).floor() * 0.1;
            self.harm.rate -= ((part * 9.0 + 1.0) * 10.0) * 60.0;
        }
        body.health += a.seconds * self.harm.rate;
        body.health += a.seconds * self.harm.burn;
        body.health += self.harm.blow;
        body.oxygen += oxygen * a.seconds;
        if body.health > 0.0 && body.healing != 0.0 {
            let left = body.healing * 0.95;
            body.health += body.healing - left;
            body.healing = if left < 0.01 { 0.0 } else { left };
        }
        if body.health <= 0.0 && body.incapacitated > 301 {
            let lost = (body.health * 100.0 + 0.5).floor() as i32;
            body.incapacitated = (body.incapacitated + lost).max(301);
        }
        // `maxss`, `minss`: a script's scale may leave it a most below 0, or
        // none at all.
        let health = body.health.max(0.0);
        body.health = if health < body.max_health { health } else { body.max_health };
        body.oxygen = body.oxygen.clamp(0.0, 100.0);
        if body.last_health > 0.0 && body.health <= 0.0 {
            fared.died = true;
            if self.is(way::MONSTER) {
                body.incapacitated = 0;
            }
        }
        self.alive = body.health > 0.0;
        fared.lost = body.incapacitated == 0;
        body.damaged = body.health - before.health < 0.0;
        if body.damaged {
            if self.hush == 0 {
                self.hush = rand() % 40 + 40;
                let group = if self.breed.clips[2] != 0 { 2 } else { 1 };
                let clips = i32::from(self.breed.clips[group]);
                if clips != 0 {
                    deeds.push(Deed::Sound { group: group as u8, clip: (rand() % clips) as u8 });
                }
            }
            if !self.is(way::MONSTER) {
                self.set_state(state::HURT);
            }
        }
        body.last_health = body.health;
        (self.harm.rate, self.harm.burn, self.harm.blow) = (0.0, 0.0, 0.0);
        fared.tell = body.health != before.health || due && body.oxygen != before.oxygen || body.incapacitated != before.incapacitated;
        fared
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Meadow {
        aggressive: bool,
        others: Vec<Other>,
        rolls: i32,
        things: Vec<(u32, Thing)>,
        crumb: Option<Crumb>,
        noise: Option<[f64; 3]>,
    }

    impl Land for Meadow {
        fn rand(&mut self) -> i32 {
            self.rolls += 1;
            self.rolls
        }
        fn aggressive(&self) -> bool {
            self.aggressive
        }
        fn others(&self, _: u32) -> Vec<Other> {
            self.others.clone()
        }
        fn other(&self, id: u32) -> Option<Other> {
            self.others.iter().find(|o| o.id == id).copied()
        }
        fn seen_first(&self, _: [f64; 3], to: [f64; 3]) -> Option<u32> {
            self.others.iter().find(|o| (o.at[0] - to[0]).abs() + (o.at[2] - to[2]).abs() < 0.1).map(|o| o.id)
        }
        fn between(&self, from: [f64; 3], to: [f64; 3]) -> Vec<(u32, [f64; 3], f32)> {
            self.others.iter().filter(|o| square(super::between(o.at, to)) < 0.1).map(|o| (o.id, o.at, square(super::between(o.at, from)))).collect()
        }
        fn head(&self, id: u32) -> Option<[f64; 3]> {
            self.other(id).map(|o| [o.at[0], o.at[1] + 0.9, o.at[2]])
        }
        fn thrown(&self, near: [f64; 3]) -> Vec<u32> {
            self.things.iter().filter(|(_, t)| !t.held && square(super::between(t.at, near)) < 100.0).map(|(id, _)| *id).collect()
        }
        fn thing(&self, id: u32) -> Option<Thing> {
            self.things.iter().find(|t| t.0 == id).map(|t| t.1)
        }
        fn crumb(&mut self, _: u32, _: Option<[f64; 3]>) -> Option<Crumb> {
            self.crumb.take()
        }
        fn on_vehicle(&self, _: (u32, u32), place: [f64; 3]) -> Option<[f64; 3]> {
            Some([place[0] + 1.0, place[1], place[2]])
        }
        fn noise(&self, at: [f64; 3]) -> Option<([f64; 3], f32)> {
            self.noise.map(|n| (n, square(super::between(n, at))))
        }
    }

    const FRAME: Frame = Frame { at: [0.0, 10.0, 0.0], axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], velocity: [0.0; 3] };

    fn man(at: [f64; 3]) -> Other {
        Other { id: 9, at, what: What::Character { kind: 0 }, health: 100.0, follows: false }
    }

    /// Runs its pass and its tick `ticks` times where it stands.
    fn run(c: &mut Creature, land: &mut Meadow, ticks: std::ops::Range<u32>) -> Vec<(u32, Deed)> {
        let mut all = Vec::new();
        for tick in ticks {
            let mut deeds = Vec::new();
            c.sense(&FRAME, tick, land, &mut deeds);
            c.live(&FRAME, false, land, &mut deeds);
            all.extend(deeds.into_iter().map(|d| (tick, d)));
        }
        all
    }

    /// `sub_14046BF20`: the C library's numbers from its id.
    #[test]
    fn a_new_one_draws_from_its_id() {
        let c = Creature::new(0, 0, 1.0, [0.0; 3]).unwrap();
        // The first two of `srand(0)`: 38 and 7719.
        assert_eq!((c.timer, c.ticks), (38, 7719 % 301));
        assert!(Creature::new(0, 105, 1.0, [0.0; 3]).is_none());
    }

    /// It stands ten seconds, then wanders and says so.
    #[test]
    fn an_idle_one_wanders_off() {
        let mut c = Creature::new(0, 40, 1.0, FRAME.at).unwrap();
        let mut land = Meadow::default();
        let deeds = run(&mut c, &mut land, 0..700);
        // From 194 to over 600, in the tick of the 601st.
        let (tick, told) = deeds.iter().find_map(|(t, d)| if let Deed::Tell(told) = d { Some((*t, *told)) } else { None }).unwrap();
        assert_eq!((tick, told.state, told.target), (601 - 194, state::WANDER, -1));
    }

    /// A Sasquatch runs from whoever is within 100 m, straight away.
    #[test]
    fn a_shy_one_runs() {
        let mut c = Creature::new(0, 12, 1.0, FRAME.at).unwrap();
        let mut land = Meadow { others: vec![man([30.0, 10.0, 0.0])], ..Meadow::default() };
        let deeds = run(&mut c, &mut land, 0..1);
        assert_eq!((c.state, c.goal), (state::STARTLED, [-3000.0, 10.0, 0.0]));
        assert!(deeds.iter().any(|(_, d)| matches!(d, Deed::Tell(t) if t.state == state::STARTLED)));
    }

    /// A wolf sees a man before it at 64, 128 and 192 and goes for him; at
    /// his heels it bites, and a man's leg it keeps.
    #[test]
    fn a_wolf_hunts_only_when_animals_are_aggressive() {
        let mut land = Meadow { others: vec![man([0.0, 10.0, -1.0])], ..Meadow::default() };
        let mut c = Creature::new(0, 61, 1.0, FRAME.at).unwrap();
        run(&mut c, &mut land, 0..400);
        assert!(c.state <= state::WANDER);
        land.aggressive = true;
        let mut c = Creature::new(0, 61, 1.0, FRAME.at).unwrap();
        let deeds = run(&mut c, &mut land, 64..193);
        assert_eq!((c.state, c.alarm, c.target), (state::ATTACK, 10, Some(9)));
        assert!(!deeds.iter().any(|(_, d)| matches!(d, Deed::Seize(_) | Deed::Bite { .. })));
        // Its eyes are where its model's origin is, 0.4 m behind its middle:
        // of a man who stands before it 0.8 m from there is too far.
        let deeds = run(&mut c, &mut land, 193..257);
        assert!(!deeds.iter().any(|(_, d)| matches!(d, Deed::Seize(_))));
        land.others = vec![man([0.0, 10.0, -0.3])];
        let deeds = run(&mut c, &mut land, 257..258);
        assert_eq!(deeds.iter().filter(|(_, d)| *d == Deed::Seize(9)).count(), 1, "{deeds:?}");
        // From then on 5 every half second, and after 300 ticks no more.
        c.holds = Some(9);
        let deeds = run(&mut c, &mut land, 258..700);
        let let_go = deeds.iter().position(|(_, d)| *d == Deed::LetGo).expect("let go");
        let bites = deeds[..let_go].iter().filter(|(_, d)| *d == Deed::Bite { target: 9, amount: 5.0 }).count();
        assert_eq!(bites, 10);
    }

    /// A dog runs to what is thrown near it, takes it up within a metre,
    /// and goes to whom it was about, else forgets; what somebody has
    /// already it leaves.
    #[test]
    fn a_dog_fetches_what_is_thrown() {
        let dog = || Creature::new(64, 21, 1.0, FRAME.at).unwrap();
        let thing = |z: f64, held| (70, Thing { at: [0.0, 10.0, z], held });
        let mut land = Meadow { things: vec![thing(-6.0, false)], others: vec![man([0.0, 10.0, 8.0])], ..Default::default() };
        let mut c = dog();
        c.petted(9);
        let deeds = run(&mut c, &mut land, 64..70);
        assert_eq!((c.state, c.goal), (state::FETCH, [0.0, 10.0, -6.0]));
        assert!(deeds.iter().any(|(_, d)| matches!(d, Deed::Tell(t) if (t.state, t.fetches, t.target) == (state::FETCH, 70, 9))), "{deeds:?}");
        assert!(c.pace > 0.2);
        land.things[0] = thing(-0.9, false);
        let deeds = run(&mut c, &mut land, 70..71);
        assert!(deeds.contains(&(70, Deed::Take(70))), "{deeds:?}");
        assert_eq!((c.state, c.target), (state::FOLLOW, Some(9)));
        // Nobody to bring it to.
        let mut c = dog();
        run(&mut c, &mut land, 64..66);
        assert_eq!(c.state, state::IDLE);
        // Somebody was there first.
        let mut c = dog();
        land.things[0] = thing(-6.0, false);
        run(&mut c, &mut land, 64..66);
        land.things[0] = thing(-6.0, true);
        run(&mut c, &mut land, 66..68);
        assert_eq!(c.state, state::IDLE);
        // A badger does not care.
        let mut c = Creature::new(64, 0, 1.0, FRAME.at).unwrap();
        land.things[0] = thing(-6.0, false);
        run(&mut c, &mut land, 64..66);
        assert_ne!(c.state, state::FETCH);
    }

    /// It follows from crumb to crumb, jumps where they jumped, waits when
    /// it is there, and gives up after five seconds at the same one.
    #[test]
    fn a_dog_follows_the_crumbs() {
        let crumb = |z: f64, jump, on| Some(Crumb { jump, on, at: [0.0, 10.0, z] });
        let mut c = Creature::new(64, 21, 1.0, FRAME.at).unwrap();
        c.set_state(state::FOLLOW);
        c.set_target(Some(9));
        let mut land = Meadow { others: vec![man([0.0, 10.0, -20.0])], crumb: crumb(-5.0, false, None), ..Default::default() };
        run(&mut c, &mut land, 1..3);
        assert_eq!((c.trail.len(), c.goal), (1, [0.0, 10.0, -5.0]));
        // One on a vehicle goes along with it.
        land.crumb = crumb(-9.0, false, Some(((3, 0), [2.0, 0.0, 0.0])));
        run(&mut c, &mut land, 3..5);
        assert_eq!(c.trail[1].at, [3.0, 0.0, 0.0]);
        c.trail = [Crumb { jump: true, on: None, at: [0.0, 10.0, -1.0] }].into();
        c.grounded = true;
        let deeds = run(&mut c, &mut land, 5..6);
        assert!(deeds.contains(&(5, Deed::Jump)) && c.trail.is_empty(), "{deeds:?}");
        c.trail = [Crumb { jump: false, on: None, at: [0.0, 10.0, -5.0] }].into();
        run(&mut c, &mut land, 6..305);
        assert_eq!(c.state, state::FOLLOW);
        run(&mut c, &mut land, 305..309);
        assert_eq!((c.state, c.target), (state::IDLE, None));
        // There already.
        land.others = vec![man([0.0, 10.0, -1.0])];
        c.set_state(state::FOLLOW);
        c.set_target(Some(9));
        run(&mut c, &mut land, 309..400);
        assert!(c.pace.abs() < 1e-3, "{}", c.pace);
    }

    /// A noise turns a hunter to where it was, once in 64 ticks, and never
    /// further than that; a tame world's sleeps on.
    #[test]
    fn a_noise_wakes_a_hunter() {
        for aggressive in [true, false] {
            let mut c = Creature::new(64, 1, 1.0, FRAME.at).unwrap();
            let mut land = Meadow { aggressive, noise: Some([30.0, 10.0, 0.0]), ..Default::default() };
            run(&mut c, &mut land, 64..65);
            assert_eq!((c.alarm, c.state == state::ALERT, c.target), if aggressive { (1, true, None) } else { (0, false, None) });
            assert_eq!(c.goal == [30.0, 10.0, 0.0], aggressive);
            land.noise = None;
            run(&mut c, &mut land, 65..129);
            assert_eq!(c.alarm, 0);
        }
    }

    fn whole() -> Body {
        Body {
            health: 100.0,
            max_health: 100.0,
            last_health: 100.0,
            healing: 0.0,
            oxygen: 100.0,
            temperature: 100.0,
            air_temperature: 0.0,
            dryness: 100.0,
            radiation: 0.0,
            incapacitated: 36_000,
            damaged: false,
            debuffs: 0,
        }
    }

    const AIR: Around = Around { seconds: 1.0 / 60.0, height: 10.0, velocity: [0.0; 3], seated: false, bed: None, radiation: 0.0, fires: None, air: None };

    /// A blow comes off with the next pass; it cries, runs, and the
    /// players are told.
    #[test]
    fn a_blow_hurts_and_frightens() {
        let mut c = Creature::new(0, 40, 1.0, FRAME.at).unwrap();
        let (mut body, mut deeds) = (whole(), Vec::new());
        assert_eq!(c.fare(&mut body, &AIR, &mut || 4, &mut deeds, false), Fared::default());
        c.harm.blow = -30.0;
        let fared = c.fare(&mut body, &AIR, &mut || 4, &mut deeds, false);
        assert_eq!((fared, body.health, c.state), (Fared { tell: true, died: false, lost: false }, 70.0, state::HURT));
        // It has no cry of its own: one of the two others.
        assert_eq!((deeds.pop(), c.hush), (Some(Deed::Sound { group: 1, clip: 0 }), 44));
        c.harm.blow = -100.0;
        let fared = c.fare(&mut body, &AIR, &mut || 4, &mut deeds, false);
        assert!(fared.died && !fared.lost && !c.alive);
        // -30 of health shortens its time by 3000 ticks.
        assert_eq!((body.health, body.incapacitated), (0.0, 33_000));
        // That its time runs is not told.
        assert_eq!((c.fare(&mut body, &AIR, &mut || 4, &mut deeds, false).tell, body.incapacitated), (false, 32_999));
    }

    /// A script may spawn one of a scale below 0 or that is no number: its
    /// most is then, as `maxss` and `minss` leave it, its health.
    #[test]
    fn one_of_an_odd_scale_is_dead_and_no_more() {
        for most in [-300.0, f32::NEG_INFINITY, f32::NAN] {
            let mut c = Creature::new(0, 1, -1.0, FRAME.at).unwrap();
            let mut body = Body { health: most, max_health: most, last_health: most, ..whole() };
            for _ in 0..3 {
                c.fare(&mut body, &AIR, &mut || 4, &mut Vec::new(), true);
            }
            assert_eq!(body.health.to_bits(), most.to_bits());
            assert!(!c.alive);
        }
    }

    /// A bed heals, takes radiation away and brings the dead back; any other
    /// seat does nothing for them (0x14063396F).
    #[test]
    fn a_bed_heals_the_living_and_the_dead() {
        for (bed, health, after) in [(3.0, 40.0, 43.0), (3.0, 0.0, 3.0), (0.0, 40.0, 40.0), (0.0, 0.0, 0.0)] {
            let mut c = Creature::new(0, 40, 1.0, FRAME.at).unwrap();
            let mut body = Body { health, last_health: health, radiation: 9.0, ..whole() };
            for _ in 0..60 {
                c.fare(&mut body, &Around { seated: true, bed: Some(bed), ..AIR }, &mut || 4, &mut Vec::new(), false);
            }
            assert!((body.health - after).abs() < 0.01 && c.alive == (after > 0.0), "{bed} {health}: {body:?}");
            assert!((body.radiation - (8.8 - 2.0 * bed)).abs() < 0.01, "{bed} {health}: {body:?}");
        }
    }

    /// A dead zombie is gone at once.
    #[test]
    fn a_dead_monster_goes() {
        let mut c = Creature::new(0, 64, 1.0, FRAME.at).unwrap();
        let mut body = whole();
        c.harm.blow = -100.0;
        let fared = c.fare(&mut body, &AIR, &mut || 4, &mut Vec::new(), false);
        assert!(fared.died && fared.lost);
    }

    /// A goat drowns, a swimmer does not.
    #[test]
    fn what_cannot_swim_drowns() {
        let deep = Water { height: 12.0, flow: [0.0; 3] };
        let swimmer = BREEDS.iter().position(|b| b.ways & way::SWIMS != 0).unwrap() as u32;
        for (kind, drowns) in [(40, true), (swimmer, false)] {
            let mut c = Creature::new(0, kind, 1.0, FRAME.at).unwrap();
            let (force, damping) = c.soak(&FRAME, deep, false);
            assert!(force[1] > 0.0 && damping[1] > 0.9);
            let mut body = whole();
            for _ in 0..700 {
                c.fare(&mut body, &AIR, &mut || 4, &mut Vec::new(), false);
            }
            assert_eq!((body.oxygen < 1.0, body.health < 100.0), (drowns, drowns), "{kind}: {body:?}");
        }
    }

    /// In a compartment it goes by the air there, however high the vehicle
    /// flies (0x140631D90, 0x140473A00).
    #[test]
    fn the_air_of_a_compartment_is_what_it_breathes() {
        let after = |air: Option<[f32; 2]>| {
            let mut c = Creature::new(0, 40, 1.0, FRAME.at).unwrap();
            let mut body = Body { oxygen: 50.0, ..whole() };
            for _ in 0..60 {
                c.fare(&mut body, &Around { height: 50_000.0, air, ..AIR }, &mut || 4, &mut Vec::new(), false);
            }
            (body.oxygen + 0.5) as i32
        };
        assert_eq!([None, Some([0.2, 0.0]), Some([0.14, 0.0]), Some([0.2, 0.11])].map(after), [40, 60, 40, 40]);
        // Its water carries it along as fast however deep it is.
        let deep = Water { height: 25.0, flow: [6.0, 0.0, 0.0] };
        let pushed = [false, true].map(|inside| Creature::new(0, 40, 1.0, FRAME.at).unwrap().soak(&FRAME, deep, inside).0[0]);
        assert_eq!(pushed, [0.0, 720.0]);
    }

    /// It turns toward where it goes, faster than 5 radians a second never.
    #[test]
    fn it_turns_to_its_goal() {
        let mut c = Creature::new(0, 40, 1.0, FRAME.at).unwrap();
        c.set_state(state::GO);
        c.goal = [20.0, 10.0, 0.0];
        let mut land = Meadow::default();
        let mut deeds = Vec::new();
        let s = c.live(&FRAME, false, &mut land, &mut deeds).unwrap();
        // +X is to the right of -Z: a turn about -Y.
        assert!(s.spin[1] == -5.0 && s.rouse && s.push.is_none(), "{s:?}");
        c.goal = [0.0, 10.0, -20.0];
        for _ in 0..30 {
            c.live(&FRAME, false, &mut land, &mut deeds);
        }
        let s = c.live(&FRAME, false, &mut land, &mut deeds).unwrap();
        assert!((s.feet[0] + 20.0).abs() < 1e-3 && s.spin[1].abs() < 1e-3 && s.feet_factor == 1.0, "{s:?}");
    }

    /// A fall hurts it from 12 m/s, from 50 in a seat, and not at all once
    /// it was in somebody's hands or had somebody in its own
    /// (0x140631D90, `+1016`).
    #[test]
    fn a_fall_hurts() {
        let falls = |speed: f32, seated: bool, knocked: bool| {
            let mut c = Creature::new(0, 40, 1.0, FRAME.at).unwrap();
            c.harm.knocked = knocked;
            let mut body = whole();
            for velocity in [[0.0, -speed, 0.0], [0.0; 3]] {
                let around = Around { velocity, seated, ..AIR };
                c.fare(&mut body, &around, &mut || 4, &mut Vec::new(), false);
            }
            c.fare(&mut body, &AIR, &mut || 4, &mut Vec::new(), false);
            body.health < 100.0
        };
        assert_eq!([falls(11.0, false, false), falls(20.0, false, false), falls(20.0, true, false), falls(20.0, false, true)], [false, true, false, false]);
    }

    /// What shines stays in it and goes slowly.
    #[test]
    fn radiation_is_taken_up() {
        let mut c = Creature::new(0, 40, 1.0, FRAME.at).unwrap();
        let mut body = whole();
        for _ in 0..60 {
            c.fare(&mut body, &Around { radiation: 3.0, ..AIR }, &mut || 4, &mut Vec::new(), false);
        }
        assert!((body.radiation - 2.8).abs() < 1e-3, "{}", body.radiation);
        for _ in 0..60 {
            c.fare(&mut body, &AIR, &mut || 4, &mut Vec::new(), false);
        }
        assert!((body.radiation - 2.6).abs() < 1e-3, "{}", body.radiation);
    }
}
