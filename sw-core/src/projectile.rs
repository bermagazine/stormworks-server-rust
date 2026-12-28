//! Projectiles, their impacts and the explosions they make
//! (`reference/notes/damage_weapons.md` 3, 4.3, 4.4): the original's
//! projectile system of the scene (`scene+20320`, `game+0x16FC0`).
//!
//! Every peer flies the projectiles it knows of the same way
//! (`sub_14049BF40`, no host test) and pushes the same impact records
//! (`sub_14049DBF0`); only the host turns impacts into damage, forces and
//! events (`sub_14049EB80`, `sub_1404A0A70`, `sub_1404A1E80`). This module
//! is the server's copy of that system: [`Projectiles::fly`] for a tick of
//! flight and [`Projectiles::process`] for the impacts that follow, both
//! over a world given by the caller ([`Flight`], [`Blast`]). What the host
//! is to tell and do comes back as [`Effect`]s.
//!
//! The two tables are the original's `0x140A8A170` (ammunition, 15 rows)
//! and `0x140A8A480` (weapon classes, 7 rows), 13 words a row, read from
//! the 1.15.27 executable (file offsets 0xA87F70 and 0xA88280); they agree
//! with the 1.15.26 values of the note **[C]**.

use crate::drive::V3;

/// One row of the ammunition table `0x140A8A170` **[C]**.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ammo {
    /// [1] Ticks a projectile lives (`sub_14049BF40`).
    pub life: u32,
    /// [2] Lifespan of the ejected casing (object type 64, `obj+1064`).
    pub casing_life: u32,
    /// [3] Velocity kept per tick.
    pub drag: f32,
    /// [4] `M`: impact energy and radar size.
    pub mass: f32,
    /// [5] Water splash size (`* 0.2`).
    pub splash: f32,
    /// [6] 506: no smoke trail.
    pub trail: u32,
    /// [7] Explosive (a byte).
    pub explosive: bool,
    /// [8] / [9] Fragments of a fragmentation impact: type and count.
    pub fragment_type: u32,
    pub fragment_count: u32,
    /// [10] Speed lost per penetrated component.
    pub penetration_loss: f32,
    /// [11] Chance an incendiary hit sets fire.
    pub fire_chance: f32,
    /// [12] Radius of the sphere other projectiles can shoot down.
    pub proximity: f32,
}

const fn ammo(life: u32, casing_life: u32, drag: f32, mass: f32, splash: f32, trail: u32, explosive: bool, fragment_type: u32, fragment_count: u32, penetration_loss: f32, fire_chance: f32, proximity: f32) -> Ammo {
    Ammo { life, casing_life, drag, mass, splash, trail, explosive, fragment_type, fragment_count, penetration_loss, fire_chance, proximity }
}

/// `0x140A8A170`: rows 0 to 14 **[C]**.
pub const AMMO: [Ammo; 15] = [
    ammo(1, 1, 0.7, 0.1, 2.0, 506, false, 0, 0, 0.0, 0.0, 0.0),
    ammo(3, 1, 0.8, 0.3, 4.0, 506, false, 0, 0, 0.0, 0.0, 0.0),
    ammo(8, 1, 0.9, 0.8, 8.0, 506, false, 0, 0, 0.0, 0.0, 0.0),
    ammo(600, 0, 1.0, 4.0, 1.0, 506, false, 0, 0, 0.0, 0.0, 0.0),
    ammo(300, 120, 0.96, 0.1, 1.2, 506, false, 0, 0, 0.0, 0.0, 0.0),
    ammo(300, 120, 0.97, 0.1, 1.6, 506, false, 0, 0, 0.0, 0.0, 0.0),
    ammo(300, 120, 0.975, 0.1, 2.0, 506, false, 0, 0, 1.0, 0.05, 0.0),
    ammo(300, 120, 0.98, 0.2, 3.0, 506, true, 0, 2, 1.0, 0.1, 0.0),
    ammo(300, 90, 0.99, 0.3, 4.0, 506, true, 0, 2, 0.8, 0.1, 0.0),
    ammo(600, 300, 0.995, 0.6, 10.0, 506, true, 0, 12, 0.6, 0.25, 0.0),
    ammo(3600, 0, 0.996, 0.6, 5.0, 128, true, 0, 24, 0.0, 0.25, 0.5),
    ammo(3600, 0, 0.997, 0.8, 8.0, 128, true, 1, 35, 0.0, 0.4, 0.5),
    ammo(3600, 600, 0.998, 1.0, 20.0, 506, true, 1, 40, 0.3, 0.5, 0.0),
    ammo(3600, 600, 0.999, 2.0, 30.0, 506, true, 1, 60, 0.2, 1.0, 0.0),
    ammo(3600, 600, 0.9995, 4.0, 60.0, 506, true, 2, 80, 0.08, 1.0, 0.0),
];

/// The row of an ammunition type; types outside the table read row 0
/// (the original indexes without a check).
pub fn ammo_of(ammo: u32) -> &'static Ammo {
    AMMO.get(ammo as usize).unwrap_or(&AMMO[0])
}

/// One row of the weapon-class table `0x140A8A480` **[C]**.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Class {
    /// [1] The ammunition the class fires.
    pub ammo: u32,
    /// [4] The breech's reload ticks (`sub_14033DB60` reads `0x140A8A490`).
    pub reload: u32,
    /// [6] Spin-up ticks.
    pub spin_up: u32,
    /// [7] Shots a vehicle may fire of the class before its counter is
    /// cleared (`comp+952[class]`).
    pub shot_cap: u32,
    /// [8] Mass of one round (kg): the ammunition's weight force
    /// (`sub_14033CBF0`).
    pub round_mass: f32,
    /// [9] Muzzle speed (m/s).
    pub muzzle_speed: f32,
    /// [11] Heat per shot.
    pub heat: f32,
    /// [12] Spread.
    pub spread: f32,
}

/// `0x140A8A480`: classes 0 to 6 **[C]** (`gun_xs` .. `gun_xxl`).
pub const CLASSES: [Class; 7] = [
    Class { ammo: 6, reload: 2, spin_up: 0, shot_cap: 6, round_mass: 0.25, muzzle_speed: 800.0, heat: 0.0125, spread: 0.01 },
    Class { ammo: 7, reload: 4, spin_up: 0, shot_cap: 6, round_mass: 0.5, muzzle_speed: 1000.0, heat: 0.025, spread: 0.01 },
    Class { ammo: 8, reload: 1, spin_up: 30, shot_cap: 4, round_mass: 1.0, muzzle_speed: 1000.0, heat: 0.01, spread: 0.02 },
    Class { ammo: 9, reload: 16, spin_up: 0, shot_cap: 8, round_mass: 2.0, muzzle_speed: 900.0, heat: 0.08, spread: 0.01 },
    Class { ammo: 12, reload: 75, spin_up: 0, shot_cap: 16, round_mass: 10.0, muzzle_speed: 800.0, heat: 0.02, spread: 0.01 },
    Class { ammo: 13, reload: 250, spin_up: 0, shot_cap: 16, round_mass: 15.0, muzzle_speed: 700.0, heat: 0.02, spread: 0.005 },
    Class { ammo: 14, reload: 600, spin_up: 0, shot_cap: 16, round_mass: 50.0, muzzle_speed: 600.0, heat: 0.02, spread: 0.005 },
];

/// The row of a weapon class; classes outside the table read class 0.
pub fn class_of(class: u32) -> &'static Class {
    CLASSES.get(class as usize).unwrap_or(&CLASSES[0])
}

/// Projectile kinds (`proj+4`, the weapon's `ammo_damage`).
pub mod kind {
    pub const KINETIC: u32 = 0;
    pub const HIGH_EXPLOSIVE: u32 = 1;
    pub const FRAGMENTATION: u32 = 2;
    pub const ARMOUR_PIERCING: u32 = 3;
    pub const INCENDIARY: u32 = 4;
}

/// The owner id of a projectile that no character fired.
pub const NO_OWNER: u32 = u32::MAX;

/// A projectile in flight: the 128-byte record of `scene+20320`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Projectile {
    /// `+0` ammunition type, `+4` kind, `+8` age in ticks.
    pub ammo: u32,
    pub kind: u32,
    pub age: u32,
    /// `+16` world position, `+40` velocity (m/s).
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    /// `+64` direction (of length one after the first tick).
    pub direction: V3,
    /// `+76` airburst fuse (s), 0 for none.
    pub fuse: f32,
    /// `+80` the character that fired (hand weapons), [`NO_OWNER`].
    pub owner: u32,
    /// `+84` under water, `+85` inside a water volume of a tile.
    pub under_water: bool,
    pub in_volume: bool,
    /// `+120`: where its proximity sphere was put last (missiles only).
    pub sphere: Option<[f64; 3]>,
}

impl Projectile {
    /// `sub_14021FDB0`: a fresh record; the velocity is stored as `f64`
    /// of the `f32` given.
    pub fn new(ammo: u32, kind: u32, position: [f64; 3], velocity: V3, direction: V3, fuse: f32, owner: u32) -> Projectile {
        Projectile {
            ammo,
            kind,
            age: 0,
            position,
            velocity: velocity.map(f64::from),
            direction,
            fuse,
            owner,
            under_water: false,
            in_volume: false,
            sphere: None,
        }
    }
}

/// What a ray, an impact or an explosion met: the user data type of the
/// physics object (`obj+192`) and what it leads to.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Target {
    /// Type 1: a body of a vehicle (`+4` vehicle id, `+8` body index).
    Body { vehicle: u32, body: u32 },
    /// Type 5: a part simulated on a physics body of its own (a rotor's
    /// blades), of a body of a vehicle.
    Part { vehicle: u32, body: u32 },
    /// Type 3: a loose object (`+24` the object; its id `+152`, its
    /// type `+8`).
    Object { id: u32, object_type: u32 },
    /// Type 2: a body of a character's entity (`+24` the character
    /// object, its id `+152`); `head` when it is the hit box of the head
    /// bone (`entity[149 + skeleton head index]`). Only the bone hit boxes
    /// meet a projectile's ray (0x820 against its mask 3215; the capsules'
    /// 0x120 does not).
    Character { id: u32, head: bool },
    /// Type 8: the proximity sphere of the projectile with this position
    /// in the list.
    Sphere { projectile: usize },
    /// Anything else (ground, tiles, water triggers).
    Other,
}

/// One hit of an all-hits ray (`sub_1400F4BF0`), 48-byte record.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RayHit {
    pub target: Target,
    pub point: [f64; 3],
    pub normal: V3,
    /// The physics object met (its key; 0 for none): the blast of the
    /// impact leaves out that object only (`sub_1404A1E80`, `!= hit+8`).
    pub object: u64,
}

/// A voxel an armour-piercing round passes through (`sub_1403D14E0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PassedVoxel {
    /// The voxel's centre, in the world.
    pub point: [f64; 3],
    /// The component's mass (vt+664) and voxel count (`def+184`), when a
    /// component is there.
    pub component: Option<(f32, u32)>,
}

/// What a projectile's flight asks of the world.
pub trait Flight {
    /// Every hit of the segment, sorted by distance from `from`
    /// (`sub_1400F4BF0`, group 127, mask 3215). Proximity spheres are
    /// added by [`Projectiles::fly`] itself.
    fn ray_all(&self, from: [f64; 3], to: [f64; 3], hits: &mut Vec<RayHit>);
    /// The ocean's height at a place (`sub_1401D2B30`).
    fn water(&self, x: f64, z: f64) -> f64;
    /// The level of the water volume (tile pond, lake) a point is in
    /// (`sub_14039FDE0` over the scene's list).
    fn water_volume(&self, _at: [f64; 3]) -> Option<f64> {
        None
    }
    /// The wind at a place (`sub_1401D81F0(weather, .., 1)`).
    fn wind(&self, at: [f64; 3]) -> V3;
    /// The voxels a segment crosses in the vehicle `vehicle`, in order
    /// along it; `None` when the vehicle is not one that can be hit
    /// (not loaded, despawning, invulnerable: `rec+16 == 5`, `L+16`,
    /// `!rec+0`, `!rec+72`).
    fn passed_voxels(&self, vehicle: u32, from: [f64; 3], to: [f64; 3], out: &mut Vec<PassedVoxel>) -> bool;
}

/// An impact: the 96-byte record of `projsys+72` (`sub_14049DBF0`,
/// `sub_14021FF00`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Impact {
    pub ammo: u32,
    pub kind: u32,
    /// `+8` what was hit; `None` for an airburst, a missile's end or an
    /// impact of event 157.
    pub hit: Option<Target>,
    pub position: [f64; 3],
    /// `+40` direction of flight, `+52` surface normal.
    pub direction: V3,
    pub normal: V3,
    /// `+64` energy `E`.
    pub energy: f32,
    /// `+68` whole vehicles may be destroyed, `+69` first impact of its
    /// round (the effects are made for it).
    pub destroys: bool,
    pub first: bool,
    /// `+72..+88`: the vehicle, body and body-local point an impact of
    /// event 157 is made at; its world point is worked out again when it
    /// is processed.
    pub on_vehicle: Option<(u32, u32, V3)>,
    /// `+8` as a physics object (its key, 0 for none), which the blast
    /// leaves out.
    pub object: u64,
}

/// The impact energy of a projectile (`sub_14049DBF0`).
pub fn impact_energy(p: &Projectile) -> f32 {
    let row = ammo_of(p.ammo);
    let speed = length64(p.velocity) as f32;
    let mut e = speed / 1000.0 * row.mass;
    match p.kind {
        kind::HIGH_EXPLOSIVE => {
            if row.explosive {
                e = row.mass;
            }
        }
        kind::FRAGMENTATION => {
            // An explosive fragmentation round takes `M`, and then the
            // armour-piercing factor (0x14049DCB9).
            if row.explosive {
                e = row.mass * 0.4;
            }
        }
        kind::ARMOUR_PIERCING => e *= 0.4,
        kind::INCENDIARY => e *= 0.65,
        _ => {}
    }
    e
}

fn impact_of(p: &Projectile, hit: Option<(Target, u64)>, position: [f64; 3], direction: V3, normal: V3, first: bool) -> Impact {
    Impact {
        ammo: p.ammo,
        kind: p.kind,
        hit: hit.map(|h| h.0),
        position,
        // The original's check of the direction's length reads the
        // normal's zeroed words (+56, +60): the direction is kept as given.
        direction,
        normal: unit_or_zero(normal),
        energy: impact_energy(p),
        destroys: true,
        first,
        on_vehicle: None,
        object: hit.map_or(0, |h| h.1),
    }
}

/// What the host is to do of an impact.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Effect {
    /// A force on a vehicle's body for the next step, at a world point
    /// (`event_set_impulse`, wake).
    Push { vehicle: u32, body: u32, force: V3, at: [f64; 3] },
    /// A force on a loose object.
    PushObject { id: u32, force: V3, at: [f64; 3] },
    /// Event 53 to every peer: damage in a sphere around a world point of
    /// a body (`amount`, `radius`); `ignite` drawn per peer from
    /// `fire_chance` (0 for none); `effects` its bool B.
    Damage { vehicle: u32, body: u32, at: [f64; 3], amount: f32, radius: f32, fire_chance: f32, effects: bool },
    /// Event 52 of kind 1 (a blade struck) to every peer; `object` the
    /// blades' body as a physics object (its key).
    Strike { vehicle: u32, body: u32, object: u64, at: [f64; 3], amount: f32, radius: f32 },
    /// The vehicle fits in the explosion: it is destroyed and despawned
    /// (`rec+1`, `rec+0`, `rec+69`; `sub_1404DBAC0` with peer -1).
    Destroy { vehicle: u32 },
    /// Event 154 `detonate_bomb` to every peer.
    DetonateBomb { id: u32, peer: u16 },
    /// A force on a character's standing capsule (`entity+1144`) for the
    /// next step, at a world point.
    PushCharacter { id: u32, force: V3, at: [f64; 3] },
    /// Event 102 `damage_character` to every peer (`sub_1404A0A70` /
    /// `sub_1404A1E80` case 2): the character's object id, the damage, the
    /// head-shot flag, whether the round was explosive (kind 1 or 2), the
    /// point hit in the capsule's frame.
    HurtCharacter { id: u32, amount: f32, head: bool, explosive: bool, local: V3 },
}

/// A bomb waiting to go off (12-byte record of the impact system's list
/// `a1`, `sub_14049EB80`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fuse {
    pub id: u32,
    pub delay: i32,
    pub peer: u16,
}

/// A vehicle body an explosion overlaps, as the host's world knows it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyAt {
    pub vehicle: u32,
    pub body: u32,
    /// The rigid's centre (`rigid+120`) and mass (`rigid+8`).
    pub centre: [f64; 3],
    pub mass: f32,
}

/// What processing impacts asks of the world (host only).
pub trait Blast {
    /// Whether vehicle damage is on (`settings+74`).
    fn vehicle_damage(&self) -> bool;
    /// A vehicle that can be hit: loaded, not despawning; and whether it
    /// is invulnerable (`rec+72`).
    fn vehicle(&self, vehicle: u32) -> Option<VehicleAt>;
    /// The body of a vehicle as a physics rigid.
    fn body(&self, vehicle: u32, body: u32) -> Option<BodyAt>;
    /// The world point of a body-local point (`rigid * local`).
    fn body_point(&self, vehicle: u32, body: u32, local: V3) -> Option<[f64; 3]>;
    /// What overlaps the box around a sphere (`sub_1400F5410`, a ghost
    /// object's broadphase pairs, group 127, mask 255).
    fn overlap(&mut self, centre: [f64; 3], radius: f32, out: &mut Vec<Overlapped>);
    /// A loose object's centre and mass, when it has a physics body.
    fn object(&self, id: u32) -> Option<([f64; 3], f32)>;
    /// A character with a live entity, by its object id.
    fn character(&self, _id: u32) -> Option<CharacterAt> {
        None
    }
    /// A random number 0..1 of the host's `rand()`.
    fn rand01(&mut self) -> f32;
}

/// A vehicle as an explosion tests whether it fits (`sub_1404A1E80`).
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleAt {
    pub invulnerable: bool,
    /// Per body: centre and largest half extent of its box in the world.
    pub bodies: Vec<([f64; 3], f32)>,
}

/// A character as a projectile or a blast finds it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CharacterAt {
    /// The entity's place (`entity+104`), which a blast measures from.
    pub position: [f64; 3],
    /// The standing capsule's centre and turn (x, y, z, w), and its mass
    /// as its wrapper holds it (`+8`).
    pub capsule: [f64; 3],
    pub turn: [f32; 4],
    pub mass: f32,
    /// Whether it may be hurt: `player_damage` (settings+75) for a
    /// player's character (`char_type` 0), `npc_damage` (+76) for others.
    pub hurt: bool,
}

/// Something an explosion overlaps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Overlapped {
    /// A physics object with a body's owner record (type 1): the hull's
    /// piece, or a wheel's ball or a door's leaf of that body; `object` its
    /// key (0 for none).
    Body { vehicle: u32, body: u32, object: u64 },
    Object { id: u32, object_type: u32 },
    /// A body or ghost of a character's entity, by the character's id.
    Character { id: u32 },
    Other,
}

/// The object type of a bomb.
pub const BOMB: u32 = 66;
/// Ticks a chained bomb waits.
pub const CHAIN_DELAY: i32 = 5;

/// The projectile system of the scene.
#[derive(Debug, Clone, PartialEq)]
pub struct Projectiles {
    pub list: Vec<Projectile>,
    pub impacts: Vec<Impact>,
    /// The explosions of the last [`Projectiles::process`], for the sonars.
    pub heard: Vec<crate::logic::sensor::SonarSource>,
    /// The impacts since these were last taken, for who listens: where, and
    /// their energy.
    pub noises: Vec<([f64; 3], f32)>,
    /// Bombs that are to detonate (host).
    pub fuses: Vec<Fuse>,
    /// `dword_140A8B2F8`: the fragments' random numbers, seeded 1.
    pub seed: u32,
    hits: Vec<RayHit>,
    voxels: Vec<PassedVoxel>,
    overlaps: Vec<Overlapped>,
    /// For [`Projectiles::fly`]: the places in `list` of the projectiles
    /// with a sphere, in order, and of those that finished this tick.
    spheres: Vec<usize>,
    gone: Vec<bool>,
}

impl Default for Projectiles {
    fn default() -> Self {
        Projectiles { list: Vec::new(), impacts: Vec::new(), heard: Vec::new(), noises: Vec::new(), fuses: Vec::new(), seed: 1, hits: Vec::new(), voxels: Vec::new(), overlaps: Vec::new(), spheres: Vec::new(), gone: Vec::new() }
    }
}

fn length64(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// `sub_1400C8770`: of length one, (1, 0, 0) when it has none.
pub fn normalized(v: V3) -> V3 {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l > 0.0 {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [1.0, 0.0, 0.0]
    }
}

/// A world offset into a body's frame (the inverse of its matrix,
/// `sub_1400CBE20`, applied to the point): turned back by `q` (x, y, z,
/// w), in doubles, kept as `f32`.
fn unturn_f32(q: [f32; 4], v: [f64; 3]) -> V3 {
    let [x, y, z, w] = [-f64::from(q[0]), -f64::from(q[1]), -f64::from(q[2]), f64::from(q[3])];
    let t = [2.0 * (y * v[2] - z * v[1]), 2.0 * (z * v[0] - x * v[2]), 2.0 * (x * v[1] - y * v[0])];
    let r = [v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]), v[2] + w * t[2] + (x * t[1] - y * t[0])];
    r.map(|c| c as f32)
}

/// Of length one when it has a length (0x14049DDB4).
fn unit_or_zero(v: V3) -> V3 {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l > 0.0 {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        v
    }
}

/// Ray and sphere: the squared distance from `from` to where the segment
/// enters the sphere, when it does.
fn sphere_hit(from: [f64; 3], to: [f64; 3], centre: [f64; 3], radius: f64) -> Option<([f64; 3], V3)> {
    let d = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
    let m = [from[0] - centre[0], from[1] - centre[1], from[2] - centre[2]];
    let a = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    if a <= 0.0 {
        return None;
    }
    let b = m[0] * d[0] + m[1] * d[1] + m[2] * d[2];
    let c = m[0] * m[0] + m[1] * m[1] + m[2] * m[2] - radius * radius;
    let disc = b * b - a * c;
    if disc < 0.0 {
        return None;
    }
    let t = ((-b - disc.sqrt()) / a).max(0.0);
    if t > 1.0 || (c > 0.0 && b > 0.0) {
        return None;
    }
    let p = [from[0] + d[0] * t, from[1] + d[1] * t, from[2] + d[2] * t];
    let n = normalized([(p[0] - centre[0]) as f32, (p[1] - centre[1]) as f32, (p[2] - centre[2]) as f32]);
    Some((p, n))
}

impl Projectiles {
    /// `sub_14021FDB0`.
    pub fn spawn(&mut self, p: Projectile) {
        self.list.push(p);
    }

    /// `sub_14021FF00`: an impact every peer pushes for event 157
    /// `spawn_impact` (case 0x9E: the event's `+48` is the direction, its
    /// `+60` the normal, `+76` whether whole vehicles may go, first set),
    /// 155 `detonate_bomb` and 156. The direction is kept as given, the
    /// normal made of length one when it has a length.
    #[allow(clippy::too_many_arguments)]
    pub fn push_impact(&mut self, ammo: u32, kind: u32, position: [f64; 3], direction: V3, normal: V3, energy: f32, destroys: bool, on_vehicle: Option<(u32, u32, V3)>) {
        self.impacts.push(Impact { ammo, kind, hit: None, position, direction, normal: unit_or_zero(normal), energy, destroys, first: true, on_vehicle, object: 0 });
    }

    /// One tick of flight of every projectile (`sub_14049BF40`). Impacts
    /// go on [`Projectiles::impacts`] for [`Projectiles::process`].
    ///
    /// Not the original's walk, its result: the original takes each
    /// finished projectile out of the list at once, keeping the order
    /// (0x14049D5C4..), and tests the sphere of every projectile in the
    /// list for each flight. Here the finished ones are marked and the
    /// list closed up once at the end, and only the projectiles that have
    /// a sphere are tested, in the same order. A blast of 11 340 warheads
    /// throws twenty fragments each: the original's walk over those
    /// quarter of a million stopped the server for minutes a tick.
    pub fn fly(&mut self, world: &impl Flight) {
        let n = self.list.len();
        let mut gone = std::mem::take(&mut self.gone);
        gone.clear();
        gone.resize(n, false);
        self.spheres.clear();
        self.spheres.extend((0..n).filter(|&k| self.list[k].sphere.is_some()));
        for i in 0..n {
            let had = self.list[i].sphere.is_some();
            if self.fly_one(i, world) {
                gone[i] = true;
                if let (true, Ok(at)) = (had, self.spheres.binary_search(&i)) {
                    self.spheres.remove(at);
                }
            } else if !had && self.list[i].sphere.is_some() {
                if let Err(at) = self.spheres.binary_search(&i) {
                    self.spheres.insert(at, i);
                }
            }
        }
        if gone.contains(&true) {
            let mut k = 0;
            self.list.retain(|_| {
                k += 1;
                !gone[k - 1]
            });
        }
        self.gone = gone;
    }

    fn fly_one(&mut self, i: usize, world: &impl Flight) -> bool {
        let mut p = self.list[i];
        if p.age == 0 && world.water_volume(p.position).is_some() {
            p.in_volume = true;
        }
        let row = *ammo_of(p.ammo);
        let step = [p.velocity[0] / 60.0, p.velocity[1] / 60.0, p.velocity[2] / 60.0];
        let size = length64(step);
        let nd = [step[0] / size, step[1] / size, step[2] / size];
        let ndf = nd.map(|v| v as f32);
        p.direction = normalized([
            (nd[0] * 0.0099999998) as f32 + p.direction[0],
            (nd[1] * 0.0099999998) as f32 + p.direction[1],
            (nd[2] * 0.0099999998) as f32 + p.direction[2],
        ]);
        let missile = matches!(p.ammo, 10 | 11);
        if p.age >= row.life {
            if missile {
                let back = p.direction.map(|v| -v);
                let impact = impact_of(&p, None, p.position, p.direction, back, true);
                self.impacts.push(impact);
            }
            self.list[i] = p;
            return true;
        }
        if p.ammo != 3 && !missile && (p.ammo < 10 || p.under_water) {
            let v2 = p.velocity[0] * p.velocity[0] + p.velocity[1] * p.velocity[1] + p.velocity[2] * p.velocity[2];
            if v2 < 2500.0 {
                self.list[i] = p;
                return true;
            }
        }
        // The wind, less for the heavier rounds (0x14049C2C7).
        let w = world.wind(p.position);
        let shelter = 1.0 - ((row.drag - 0.91000003) / 0.099999964).max(0.0).min(1.0);
        p.velocity[0] += f64::from((w[0] / 60.0) * shelter);
        p.velocity[1] += f64::from((w[1] / 60.0) * shelter);
        p.velocity[2] += f64::from((w[2] / 60.0) * shelter);
        let to = [p.position[0] + step[0], p.position[1] + step[1], p.position[2] + step[2]];
        let mut hits = std::mem::take(&mut self.hits);
        hits.clear();
        if size > 0.0 {
            world.ray_all(p.position, to, &mut hits);
            for &k in &self.spheres {
                if let Some(centre) = self.list[k].sphere {
                    let other = &self.list[k];
                    if let Some((point, normal)) = sphere_hit(p.position, to, centre, f64::from(ammo_of(other.ammo).proximity)) {
                        hits.push(RayHit { target: Target::Sphere { projectile: k }, point, normal, object: 0 });
                    }
                }
            }
            // By squared distance, as the original sorts its hits: a
            // stable insertion sort.
            let from = p.position;
            let d2 = |h: &RayHit| ((h.point[0] - from[0]).powi(2) + (h.point[1] - from[1]).powi(2) + (h.point[2] - from[2]).powi(2)) as f32;
            hits.sort_by(|a, b| d2(a).partial_cmp(&d2(b)).unwrap_or(std::cmp::Ordering::Equal));
        }
        let mut remove = false;
        let mut k = 0;
        while k < hits.len() {
            let hit = hits[k];
            k += 1;
            // A hand weapon's round (ammunition 0..5) passes through the
            // character that fired it (sub_14049BF40: type 2 whose object
            // id is the owner `+80`).
            if p.ammo <= 5 && matches!(hit.target, Target::Character { id, .. } if id == p.owner) {
                continue;
            }
            match hit.target {
                Target::Sphere { projectile } => {
                    if missile {
                        continue;
                    }
                    // Shot down: every projectile with that sphere older
                    // than 10 ticks reaches its life (0x14049C3C9).
                    if let Some(sphere) = self.list.get(projectile).and_then(|o| o.sphere) {
                        for &k in &self.spheres {
                            let other = &mut self.list[k];
                            if other.sphere == Some(sphere) && other.age > 10 {
                                other.age = ammo_of(other.ammo).life;
                            }
                        }
                    }
                }
                _ => {}
            }
            if p.kind != kind::ARMOUR_PIERCING {
                let impact = impact_of(&p, Some((hit.target, hit.object)), hit.point, ndf, hit.normal, true);
                self.impacts.push(impact);
                remove = true;
                break;
            }
            match hit.target {
                Target::Body { vehicle, .. } => {
                    // To the next hit less a quarter voxel, or to the end
                    // of the step.
                    let end = match hits.get(k) {
                        Some(next) => {
                            let d = [next.point[0] - hit.point[0], next.point[1] - hit.point[1], next.point[2] - hit.point[2]];
                            let l = length64(d);
                            let u = if l <= 0.0 { [1.0, 0.0, 0.0] } else { [d[0] / l, d[1] / l, d[2] / l] };
                            [next.point[0] - u[0] * 0.25, next.point[1] - u[1] * 0.25, next.point[2] - u[2] * 0.25]
                        }
                        None => to,
                    };
                    let mut voxels = std::mem::take(&mut self.voxels);
                    voxels.clear();
                    if world.passed_voxels(vehicle, hit.point, end, &mut voxels) {
                        for (n, voxel) in voxels.iter().enumerate() {
                            let impact = impact_of(&p, Some((hit.target, hit.object)), voxel.point, ndf, hit.normal, n == 0);
                            self.impacts.push(impact);
                            if let Some((mass, count)) = voxel.component {
                                let per = if count > 1 { mass / count as f32 } else { mass };
                                let speed = (length64(p.velocity) - f64::from((per * 100.0) * row.penetration_loss)).max(0.0);
                                p.velocity = [f64::from(ndf[0]) * speed, nd[1] * speed, nd[2] * speed];
                            }
                        }
                    }
                    self.voxels = voxels;
                }
                _ => {
                    let impact = impact_of(&p, Some((hit.target, hit.object)), hit.point, ndf, hit.normal, true);
                    self.impacts.push(impact);
                    let speed = (length64(p.velocity) - f64::from(row.penetration_loss * 200.0)).max(0.0);
                    p.velocity = [nd[0] * speed, nd[1] * speed, nd[2] * speed];
                }
            }
            let v2 = p.velocity[0] * p.velocity[0] + p.velocity[1] * p.velocity[1] + p.velocity[2] * p.velocity[2];
            if v2 < 2500.0 {
                remove = true;
                break;
            }
        }
        self.hits = hits;
        // The airburst fuse, at the point of the step where it runs out
        // (0x14049CAAB).
        if !remove && p.fuse > 0.0 && p.age != 0 {
            let now = p.age as f32 / 60.0;
            let next = (p.age + 1) as f32 / 60.0;
            if next >= p.fuse {
                let t = ((p.fuse - now) / (next - now)).max(0.0).min(1.0);
                let at = [step[0] * f64::from(t) + p.position[0], step[1] * f64::from(t) + p.position[1], step[2] * f64::from(t) + p.position[2]];
                let impact = impact_of(&p, None, at, p.direction, p.direction, true);
                self.impacts.push(impact);
                remove = true;
            }
        }
        if missile {
            if p.age > 30 && p.under_water {
                let back = p.direction.map(|v| -v);
                let impact = impact_of(&p, None, p.position, p.direction, back, true);
                self.impacts.push(impact);
                remove = true;
            }
            if p.age < 60 {
                for a in 0..3 {
                    p.velocity[a] += f64::from(p.direction[a] * 10.0);
                }
            }
        }
        if row.proximity > 0.0 {
            p.sphere = Some(p.position);
        }
        p.age += 1;
        for a in 0..3 {
            p.position[a] += step[a];
        }
        let g = 138750.0 / (p.position[1] + 138750.0);
        p.velocity[1] -= g * g * if p.under_water { 0.2 } else { 0.5 };
        let water_drag: f32 = if p.under_water { if p.ammo == 3 { 0.98 } else { 0.8 } } else { 1.0 };
        let keep = f64::from(water_drag * row.drag);
        for v in &mut p.velocity {
            *v *= keep;
        }
        if !remove && !p.under_water {
            let mut found = false;
            if p.in_volume {
                if let Some(level) = world.water_volume(p.position) {
                    found = true;
                    if level > p.position[1] {
                        p.under_water = true;
                    }
                }
            }
            if !found {
                let h = world.water(p.position[0], p.position[2]);
                if p.position[1] - h <= 0.0 {
                    p.under_water = true;
                }
                if !p.under_water && p.age != 0 {
                    p.in_volume = false;
                }
            }
        }
        self.list[i] = p;
        remove
    }

    /// The host's work on the bombs waiting to go off and the impacts of
    /// the tick (`sub_14049EB80`): `fuses` first, then every impact in
    /// order. `objects` tells whether a bomb object (by id) is still
    /// there and not one of type 61 [?]. The impacts are cleared.
    pub fn process(&mut self, world: &mut impl Blast, host: bool, bomb_exists: impl Fn(u32) -> bool, out: &mut Vec<Effect>) {
        if host {
            let mut i = 0;
            while i < self.fuses.len() {
                if self.fuses[i].delay > 0 {
                    self.fuses[i].delay -= 1;
                    i += 1;
                    continue;
                }
                let f = self.fuses.remove(i);
                if bomb_exists(f.id) {
                    out.push(Effect::DetonateBomb { id: f.id, peer: f.peer });
                }
            }
        }
        let impacts = std::mem::take(&mut self.impacts);
        for mut impact in impacts {
            if let Some((vehicle, body, local)) = impact.on_vehicle {
                if let Some(at) = world.body_point(vehicle, body, local) {
                    impact.position = at;
                }
            }
            // Effects and fragments start a fifth of a metre back along
            // the normal (0x14049EE3E).
            let mut from = impact.position;
            if impact.ammo >= 6 {
                for a in 0..3 {
                    from[a] += f64::from(-impact.normal[a] * 0.2);
                }
            }
            // 0x1404F33B7..0x1404F33F4: whatever was hit.
            self.noises.push((from, impact.energy));
            if host {
                self.direct_hit(world, &impact, out);
                if matches!(impact.kind, kind::HIGH_EXPLOSIVE | kind::FRAGMENTATION) {
                    self.explode(world, &impact, out);
                    // `sub_1404F2E50`: into the acoustic list, where the
                    // vehicles' tick that follows hears it.
                    self.heard.push(crate::logic::sensor::SonarSource { at: impact.position, strength: (impact.energy + 2.0) * 22.0 });
                }
            }
            let row = ammo_of(impact.ammo);
            if impact.kind == kind::FRAGMENTATION {
                for _ in 0..row.fragment_count {
                    let dir = self.fragment_direction(impact.normal);
                    let velocity = dir.map(|v| v * 800.0);
                    self.list.push(Projectile::new(row.fragment_type, kind::KINETIC, from, velocity, dir, 0.0, NO_OWNER));
                }
            }
            if impact.ammo == 14 {
                let n = (impact.energy * 5.0) as i32 as u32;
                let n = (if n > 5 { n } else { 5 }).min(20);
                for _ in 0..n {
                    let dir = self.fragment_direction(impact.normal);
                    let velocity = [(dir[0] * 800.0) as f64, (dir[1] * 800.0) as f64, (dir[2] * 800.0) as f64];
                    self.list.push(Projectile { velocity, ..Projectile::new(1, kind::KINETIC, from, [0.0; 3], dir, 0.0, NO_OWNER) });
                }
            }
        }
    }

    /// One direction of a fragment (0x14049F0B3): three numbers of the
    /// LCG `1103515245 s + 12345`, z from the first, y the second, x the
    /// third, each `2r - 1`, plus half the normal.
    fn fragment_direction(&mut self, normal: V3) -> V3 {
        let next = |s: u32| s.wrapping_mul(1_103_515_245).wrapping_add(12345);
        let a = next(self.seed);
        let b = next(a);
        let c = next(b);
        self.seed = c;
        let r = |s: u32| ((s >> 16) & 0x7FFF) as f32 / 32767.0;
        let z = normal[2] * 0.5 + ((r(a) + r(a)) - 1.0);
        let y = normal[1] * 0.5 + ((r(b) + r(b)) - 1.0);
        let x = ((r(c) + r(c)) - 1.0) + normal[0] * 0.5;
        normalized([x, y, z])
    }

    /// `sub_1404A0A70`: what the thing hit takes.
    fn direct_hit(&mut self, world: &mut impl Blast, impact: &Impact, out: &mut Vec<Effect>) {
        let Some(hit) = impact.hit else { return };
        let e = impact.energy;
        let force = [e * impact.direction[0] * 100000.0, e * impact.direction[1] * 100000.0, e * impact.direction[2] * 100000.0];
        match hit {
            Target::Body { vehicle, body } => {
                if impact.ammo == 3 {
                    return;
                }
                let Some(v) = world.vehicle(vehicle) else { return };
                if world.body(vehicle, body).is_none() {
                    return;
                }
                out.push(Effect::Push { vehicle, body, force, at: impact.position });
                if world.vehicle_damage() && !v.invulnerable {
                    let amount = e * 5000.0;
                    if amount >= 100.0 {
                        let radius = if impact.ammo > 5 { (amount / 2000.0).min(4.0) } else { 0.0 };
                        let fire_chance = if impact.kind == kind::INCENDIARY { ammo_of(impact.ammo).fire_chance } else { -1.0 };
                        out.push(Effect::Damage { vehicle, body, at: impact.position, amount, radius, fire_chance, effects: false });
                    }
                }
            }
            Target::Part { vehicle, body } => {
                if impact.ammo == 3 {
                    return;
                }
                let Some(v) = world.vehicle(vehicle) else { return };
                if world.body(vehicle, body).is_none() {
                    return;
                }
                out.push(Effect::Push { vehicle, body, force, at: impact.position });
                if world.vehicle_damage() && !v.invulnerable {
                    let mut amount = e * 5000.0;
                    if impact.ammo <= 5 {
                        amount *= 0.5;
                    }
                    if amount >= 130.0 {
                        out.push(Effect::Strike { vehicle, body, object: impact.object, at: impact.position, amount, radius: (amount / 2000.0).min(4.0) });
                    }
                }
            }
            Target::Object { id, object_type } => {
                out.push(Effect::PushObject { id, force, at: impact.position });
                if object_type == BOMB {
                    self.chain(id);
                }
            }
            Target::Character { id, head } => {
                // Case 2: the damage setting of its kind of character; the
                // flight's force is not applied to it.
                let Some(c) = world.character(id) else { return };
                if !c.hurt {
                    return;
                }
                let amount = impact.energy * 250.0;
                let p = impact.position;
                let off = normalized([(c.capsule[0] - p[0]) as f32, (c.capsule[1] - p[1]) as f32, (c.capsule[2] - p[2]) as f32]);
                // Each component squared (0x1404A0BC3).
                let force = off.map(|d| ((d * d) * amount) * 25.0);
                out.push(Effect::PushCharacter { id, force, at: p });
                let local = unturn_f32(c.turn, [p[0] - c.capsule[0], p[1] - c.capsule[1], p[2] - c.capsule[2]]);
                let explosive = matches!(impact.kind, kind::HIGH_EXPLOSIVE | kind::FRAGMENTATION);
                out.push(Effect::HurtCharacter { id, amount, head, explosive, local });
            }
            Target::Sphere { .. } | Target::Other => {}
        }
    }

    /// A bomb hit by a round or a blast detonates in five ticks
    /// (0x1404A0F6A, 0x1404A2E9A): an existing wait is shortened to five
    /// and its peer cleared. Whether it was waiting already.
    fn chain(&mut self, id: u32) -> bool {
        if let Some(f) = self.fuses.iter_mut().find(|f| f.id == id) {
            f.peer = u16::MAX;
            f.delay = f.delay.min(CHAIN_DELAY);
            true
        } else {
            self.fuses.push(Fuse { id, delay: CHAIN_DELAY, peer: u16::MAX });
            false
        }
    }

    /// A bomb its owner sets off (request 93 `detonate_bomb`, case 0x5D:
    /// a record on the list `sub_1406D1E50` adds to, whatever is there).
    pub fn detonate_bomb(&mut self, id: u32, peer: u16, delay: i32) {
        self.fuses.push(Fuse { id, delay, peer });
    }

    /// `sub_1404A1E80`: the blast of an explosive impact.
    fn explode(&mut self, world: &mut impl Blast, impact: &Impact, out: &mut Vec<Effect>) {
        let row = ammo_of(impact.ammo);
        if !row.explosive {
            return;
        }
        let e = impact.energy;
        let f0 = e * 50000.0;
        let r = e * 7.5;
        // The characters already reached: each entity once.
        let mut reached: Vec<u32> = Vec::new();
        let mut overlaps = std::mem::take(&mut self.overlaps);
        overlaps.clear();
        world.overlap(impact.position, r, &mut overlaps);
        let pos = impact.position;
        for o in overlaps.iter().copied() {
            match (o, impact.hit) {
                // The object hit directly, by identity (`!= hit+8`): a
                // wheel's ball of the body hit still counts.
                (Overlapped::Body { object, .. }, Some(Target::Body { .. })) if object != 0 && object == impact.object => continue,
                (Overlapped::Object { id, .. }, Some(Target::Object { id: hid, .. })) if id == hid => continue,
                _ => {}
            }
            match o {
                Overlapped::Body { vehicle, body, .. } => {
                    let Some(v) = world.vehicle(vehicle) else { continue };
                    if world.vehicle_damage() && !v.invulnerable && impact.destroys && impact.ammo >= 10 {
                        let reach = e * 5.0;
                        let fits = v.bodies.iter().all(|(centre, half)| {
                            let d = length64([centre[0] - pos[0], centre[1] - pos[1], centre[2] - pos[2]]);
                            d + f64::from(*half) <= f64::from(reach)
                        });
                        if fits {
                            out.push(Effect::Destroy { vehicle });
                        }
                    }
                    let Some(b) = world.body(vehicle, body) else { continue };
                    if world.vehicle_damage() && !v.invulnerable {
                        let amount = e * 5000.0;
                        out.push(Effect::Damage { vehicle, body, at: pos, amount, radius: (amount / 2000.0).min(4.0), fire_chance: -1.0, effects: true });
                        let dir = normalized([(b.centre[0] - pos[0]) as f32, (b.centre[1] - pos[1]) as f32, (b.centre[2] - pos[2]) as f32]);
                        let size = f0.min(b.mass * 30000.0);
                        out.push(Effect::Push { vehicle, body, force: dir.map(|v| v * size), at: pos });
                    }
                }
                Overlapped::Object { id, object_type } => {
                    if let Some((centre, mass)) = world.object(id) {
                        let d = length64([centre[0] - pos[0], centre[1] - pos[1], centre[2] - pos[2]]);
                        let s = (1.0 - (d / f64::from(r)) as f32).max(0.0);
                        let dir = normalized([(centre[0] - pos[0]) as f32, (centre[1] - pos[1]) as f32, (centre[2] - pos[2]) as f32]);
                        let size = (((3.0 - (s + s)) * (s * s)) * f0).min(mass * 30000.0);
                        out.push(Effect::PushObject { id, force: dir.map(|v| v * size), at: pos });
                    }
                    // A bomb already waiting ends the blast's pass over
                    // what it overlaps (0x1404A27F6, the original returns).
                    if object_type == BOMB && self.chain(id) {
                        break;
                    }
                }
                Overlapped::Character { id } => {
                    if reached.contains(&id) {
                        continue;
                    }
                    let Some(c) = world.character(id) else { continue };
                    if c.hurt {
                        let p = c.position;
                        let d = ((p[1] - pos[1]) * (p[1] - pos[1]) + (p[0] - pos[0]) * (p[0] - pos[0]) + (p[2] - pos[2]) * (p[2] - pos[2])).sqrt();
                        let s = (1.0 - (d / f64::from(r)) as f32).max(0.0);
                        let w = (3.0 - (s + s)) * (s * s);
                        let amount = (w * e) * 100.0;
                        let off = normalized([(c.capsule[0] - pos[0]) as f32, (c.capsule[1] - pos[1]) as f32, (c.capsule[2] - pos[2]) as f32]);
                        let size = (w * f0).min(c.mass * 30000.0);
                        out.push(Effect::PushCharacter { id, force: off.map(|v| v * size), at: pos });
                        out.push(Effect::HurtCharacter { id, amount, head: false, explosive: true, local: [0.0; 3] });
                    }
                    reached.push(id);
                }
                Overlapped::Other => {}
            }
        }
        self.overlaps = overlaps;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Empty {
        water: f64,
        hits: Vec<RayHit>,
    }

    impl Flight for Empty {
        fn ray_all(&self, from: [f64; 3], to: [f64; 3], hits: &mut Vec<RayHit>) {
            for h in &self.hits {
                // Hits on the segment's x range only.
                let (lo, hi) = (from[0].min(to[0]), from[0].max(to[0]));
                if h.point[0] >= lo && h.point[0] <= hi {
                    hits.push(*h);
                }
            }
        }
        fn water(&self, _x: f64, _z: f64) -> f64 {
            self.water
        }
        fn wind(&self, _at: [f64; 3]) -> V3 {
            [0.0; 3]
        }
        fn passed_voxels(&self, _vehicle: u32, _from: [f64; 3], _to: [f64; 3], _out: &mut Vec<PassedVoxel>) -> bool {
            false
        }
    }

    fn air() -> Empty {
        Empty { water: -1.0e9, hits: Vec::new() }
    }

    #[test]
    fn the_tables_are_the_originals() {
        assert_eq!(AMMO[6].drag, 0.975);
        assert_eq!(AMMO[14].fragment_count, 80);
        assert!(!AMMO[6].explosive && AMMO[7].explosive);
        assert_eq!(CLASSES[2].spin_up, 30);
        assert_eq!(CLASSES[6].muzzle_speed, 600.0);
        assert_eq!(CLASSES.map(|c| c.ammo), [6, 7, 8, 9, 12, 13, 14]);
    }

    #[test]
    fn a_machine_gun_round_slows_by_its_drag_and_falls() {
        // Ammo 6 at 800 m/s along x, high up: each tick the velocity is
        // multiplied by 0.975 after gravity takes 0.5 * g(y)^2 off y.
        let mut s = Projectiles::default();
        s.spawn(Projectile::new(6, 0, [0.0, 1000.0, 0.0], [800.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.0, NO_OWNER));
        s.fly(&air());
        let p = s.list[0];
        assert_eq!(p.age, 1);
        assert!((p.position[0] - 800.0 / 60.0).abs() < 1e-9);
        assert!((p.velocity[0] - 800.0 * f64::from(0.975f32)).abs() < 1e-9);
        let g = 138750.0 / (1000.0 + 138750.0);
        assert!((p.velocity[1] - -(g * g * 0.5) * f64::from(0.975f32)).abs() < 1e-9);
        for _ in 0..9 {
            s.fly(&air());
        }
        assert!((s.list[0].velocity[0] - 800.0 * f64::from(0.975f32).powi(10)).abs() < 1e-6);
    }

    #[test]
    fn a_slow_round_is_gone_and_a_round_reaches_its_life() {
        let mut s = Projectiles::default();
        s.spawn(Projectile::new(6, 0, [0.0, 10.0, 0.0], [49.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.0, NO_OWNER));
        s.fly(&air());
        assert!(s.list.is_empty());
        // Artillery (12) is not cut off by speed above water.
        s.spawn(Projectile::new(12, 1, [0.0, 10.0, 0.0], [10.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.0, NO_OWNER));
        s.fly(&air());
        assert_eq!(s.list.len(), 1);
        s.list[0].age = 3600;
        s.fly(&air());
        assert!(s.list.is_empty() && s.impacts.is_empty());
        // A missile at the end of its life detonates where it is.
        s.spawn(Projectile { age: 3600, ..Projectile::new(10, 1, [0.0, 10.0, 0.0], [100.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.0, NO_OWNER) });
        s.fly(&air());
        assert_eq!(s.impacts.len(), 1);
        assert_eq!((s.impacts[0].hit, s.impacts[0].normal), (None, [-1.0, 0.0, 0.0]));
    }

    #[test]
    fn impact_energy_follows_kind_and_explosive() {
        let p = |ammo, kind, v: f32| Projectile::new(ammo, kind, [0.0; 3], [v, 0.0, 0.0], [1.0, 0.0, 0.0], 0.0, NO_OWNER);
        assert!((impact_energy(&p(7, 0, 1000.0)) - 0.2).abs() < 1e-6);
        assert_eq!(impact_energy(&p(12, 1, 10.0)), 1.0);
        // An explosive fragmentation round: M, times 0.4.
        assert!((impact_energy(&p(12, 2, 10.0)) - 0.4).abs() < 1e-6);
        // Not explosive: its speed's energy.
        assert!((impact_energy(&p(6, 2, 1000.0)) - 0.1).abs() < 1e-6);
        assert!((impact_energy(&p(9, 3, 1000.0)) - 0.6 * 0.4).abs() < 1e-6);
        assert!((impact_energy(&p(9, 4, 1000.0)) - 0.6 * 0.65).abs() < 1e-6);
    }

    #[test]
    fn a_round_that_hits_makes_an_impact_and_is_gone() {
        let mut world = air();
        world.hits.push(RayHit { target: Target::Body { vehicle: 3, body: 0 }, point: [5.0, 10.0, 0.0], normal: [-1.0, 0.0, 0.0], object: 0 });
        let mut s = Projectiles::default();
        s.spawn(Projectile::new(7, 0, [0.0, 10.0, 0.0], [1000.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.0, NO_OWNER));
        s.fly(&world);
        assert!(s.list.is_empty());
        let i = s.impacts[0];
        assert_eq!((i.hit, i.position, i.first), (Some(Target::Body { vehicle: 3, body: 0 }), [5.0, 10.0, 0.0], true));
        assert!((i.energy - 0.2).abs() < 1e-6);
    }

    #[test]
    fn the_airburst_fuse_cuts_the_step() {
        let mut s = Projectiles::default();
        // 0.5 s: between tick 29 (0.4833 s) and 30 (0.5 s).
        s.spawn(Projectile::new(12, 1, [0.0, 1000.0, 0.0], [600.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.5, NO_OWNER));
        for _ in 0..29 {
            s.fly(&air());
        }
        assert!(s.impacts.is_empty());
        s.fly(&air());
        assert!(s.list.is_empty());
        assert_eq!(s.impacts.len(), 1);
    }

    #[test]
    fn water_slows_and_ends_small_rounds() {
        let mut world = air();
        world.water = 0.0;
        let mut s = Projectiles::default();
        s.spawn(Projectile::new(7, 0, [0.0, 0.1, 0.0], [600.0, -60.0, 0.0], [1.0, 0.0, 0.0], 0.0, NO_OWNER));
        s.fly(&world);
        assert!(s.list[0].under_water);
        let v = s.list[0].velocity[0];
        s.fly(&world);
        assert!((s.list[0].velocity[0] - v * f64::from(0.8f32 * 0.98)).abs() < 1e-6);
    }

    struct Field {
        damage: bool,
        bodies: Vec<BodyAt>,
        rand: f32,
        characters: Vec<(u32, CharacterAt)>,
    }

    impl Blast for Field {
        fn vehicle_damage(&self) -> bool {
            self.damage
        }
        fn vehicle(&self, vehicle: u32) -> Option<VehicleAt> {
            let bodies: Vec<_> = self.bodies.iter().filter(|b| b.vehicle == vehicle).map(|b| (b.centre, 1.0)).collect();
            (!bodies.is_empty()).then_some(VehicleAt { invulnerable: false, bodies })
        }
        fn body(&self, vehicle: u32, body: u32) -> Option<BodyAt> {
            self.bodies.iter().find(|b| (b.vehicle, b.body) == (vehicle, body)).copied()
        }
        fn body_point(&self, _vehicle: u32, _body: u32, _local: V3) -> Option<[f64; 3]> {
            None
        }
        fn overlap(&mut self, centre: [f64; 3], radius: f32, out: &mut Vec<Overlapped>) {
            for (k, b) in self.bodies.iter().enumerate() {
                if (0..3).all(|a| (b.centre[a] - centre[a]).abs() <= f64::from(radius)) {
                    // Each entry its own object: 101 for vehicle 1's body 0
                    // first in the list, 1101 for a second object of it.
                    let object = u64::from(b.vehicle) * 100 + u64::from(b.body) + 1 + 1000 * k as u64;
                    out.push(Overlapped::Body { vehicle: b.vehicle, body: b.body, object });
                }
            }
            // A character is met by its capsule, its foot and its ghosts:
            // three times here.
            for (id, c) in &self.characters {
                if (0..3).all(|a| (c.capsule[a] - centre[a]).abs() <= f64::from(radius) + 1.0) {
                    out.extend([Overlapped::Character { id: *id }; 3]);
                }
            }
        }
        fn object(&self, _id: u32) -> Option<([f64; 3], f32)> {
            None
        }
        fn character(&self, id: u32) -> Option<CharacterAt> {
            self.characters.iter().find(|(c, _)| *c == id).map(|(_, c)| *c)
        }
        fn rand01(&mut self) -> f32 {
            self.rand
        }
    }

    #[test]
    fn an_artillery_shell_hits_and_blasts() {
        let mut world = Field { damage: true, bodies: vec![
            BodyAt { vehicle: 1, body: 0, centre: [0.0; 3], mass: 1000.0 },
            BodyAt { vehicle: 2, body: 0, centre: [5.0, 0.0, 0.0], mass: 1000.0 },
        ], rand: 0.0, characters: Vec::new() };
        let mut s = Projectiles::default();
        s.impacts.push(Impact { ammo: 12, kind: 1, hit: Some(Target::Body { vehicle: 1, body: 0 }), position: [1.0, 0.0, 0.0], direction: [1.0, 0.0, 0.0], normal: [-1.0, 0.0, 0.0], energy: 1.0, destroys: true, first: true, on_vehicle: None, object: 101 });
        let mut out = Vec::new();
        s.process(&mut world, true, |_| true, &mut out);
        // The direct hit: 100 000 N along the flight, 5000 at radius 2.5.
        assert_eq!(out[0], Effect::Push { vehicle: 1, body: 0, force: [100000.0, 0.0, 0.0], at: [1.0, 0.0, 0.0] });
        assert_eq!(out[1], Effect::Damage { vehicle: 1, body: 0, at: [1.0, 0.0, 0.0], amount: 5000.0, radius: 2.5, fire_chance: -1.0, effects: false });
        // The blast leaves out the body hit; the other is in 7.5 m, and
        // as a small vehicle fits in 5 m it is destroyed.
        assert_eq!(out[2], Effect::Destroy { vehicle: 2 });
        assert_eq!(out[3], Effect::Damage { vehicle: 2, body: 0, at: [1.0, 0.0, 0.0], amount: 5000.0, radius: 2.5, fire_chance: -1.0, effects: true });
        assert_eq!(out[4], Effect::Push { vehicle: 2, body: 0, force: [50000.0, 0.0, 0.0], at: [1.0, 0.0, 0.0] });
        assert_eq!(out.len(), 5);
        // No fragments for a high-explosive shell of type 12.
        assert!(s.list.is_empty());
    }

    /// `sub_1404A1E80` case 1 runs for every overlapped object with a
    /// body's owner record and leaves out only the object hit: a shell on
    /// a hull still blasts that body through its wheel's ball (the
    /// original's tractor took six events 53 from one grenade).
    #[test]
    fn a_blast_counts_each_object_of_a_body_but_the_one_hit() {
        let mut world = Field { damage: true, bodies: vec![
            BodyAt { vehicle: 1, body: 0, centre: [0.0; 3], mass: 1000.0 },
            BodyAt { vehicle: 1, body: 0, centre: [0.0; 3], mass: 1000.0 },
        ], rand: 0.0, characters: Vec::new() };
        let mut s = Projectiles::default();
        s.impacts.push(Impact { ammo: 9, kind: 1, hit: Some(Target::Body { vehicle: 1, body: 0 }), position: [1.0, 0.0, 0.0], direction: [1.0, 0.0, 0.0], normal: [-1.0, 0.0, 0.0], energy: 0.6, destroys: true, first: true, on_vehicle: None, object: 101 });
        let mut out = Vec::new();
        s.process(&mut world, true, |_| true, &mut out);
        let blasts = out.iter().filter(|e| matches!(e, Effect::Damage { effects: true, .. })).count();
        let direct = out.iter().filter(|e| matches!(e, Effect::Damage { effects: false, .. })).count();
        assert_eq!((direct, blasts), (1, 1), "{out:?}");
        // Nothing hit directly: both objects blast the body.
        let mut s = Projectiles::default();
        s.push_impact(9, 1, [1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0; 3], 0.6, true, None);
        let mut out = Vec::new();
        s.process(&mut world, true, |_| true, &mut out);
        assert_eq!(out.iter().filter(|e| matches!(e, Effect::Damage { effects: true, .. })).count(), 2, "{out:?}");
    }

    fn someone(at: [f64; 3], hurt: bool) -> CharacterAt {
        CharacterAt { position: at, capsule: at, turn: [0.0, 0.0, 0.0, 1.0], mass: 12.5, hurt }
    }

    /// `sub_1404A1E80` case 2: a character 3 m from a blast of energy 1
    /// (R = 7.5) takes `100 (3 - 2s) s^2` with `s = 1 - 3 / 7.5`, once
    /// however many of its bodies the blast meets; its capsule is pushed
    /// away from the centre by the smaller of `w F0` and `30000 m`. One
    /// that may not be hurt is left alone.
    #[test]
    fn a_blast_hurts_each_character_once_by_its_distance() {
        let mut world = Field { damage: true, bodies: Vec::new(), rand: 0.0, characters: vec![(40, someone([3.0, 0.0, 0.0], true)), (41, someone([0.0, 2.0, 0.0], false))] };
        let mut s = Projectiles::default();
        s.push_impact(12, 1, [0.0; 3], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0], 1.0, true, None);
        let mut out = Vec::new();
        s.process(&mut world, true, |_| false, &mut out);
        let sm = (1.0 - (3.0f64 / f64::from(7.5f32)) as f32).max(0.0);
        let w = (3.0 - (sm + sm)) * (sm * sm);
        let size = (w * 50000.0f32).min(12.5 * 30000.0);
        assert_eq!(
            out,
            [
                Effect::PushCharacter { id: 40, force: [size, 0.0, 0.0], at: [0.0; 3] },
                Effect::HurtCharacter { id: 40, amount: (w * 1.0) * 100.0, head: false, explosive: true, local: [0.0; 3] },
            ]
        );
        assert!((out.len(), w) == (2, w) && (w * 100.0 - 64.8).abs() < 0.01);
    }

    /// `sub_1404A0A70` case 2: a round's direct hit on a character does
    /// `250 E` and pushes its capsule by the squared components of the
    /// way from the point to the capsule's centre; the point is told in
    /// the capsule's frame.
    #[test]
    fn a_direct_hit_on_a_character_hurts_it() {
        let mut world = Field { damage: true, bodies: Vec::new(), rand: 0.0, characters: vec![(40, someone([0.0, 1.0, 0.0], true))] };
        let mut s = Projectiles::default();
        s.impacts.push(Impact { ammo: 6, kind: 0, hit: Some(Target::Character { id: 40, head: true }), position: [-0.2, 1.5, 0.0], direction: [1.0, 0.0, 0.0], normal: [-1.0, 0.0, 0.0], energy: 0.08, destroys: true, first: true, on_vehicle: None, object: 0 });
        let mut out = Vec::new();
        s.process(&mut world, true, |_| false, &mut out);
        let d = normalized([0.2, (1.0 - 1.5f64) as f32, 0.0]);
        let amount = 0.08f32 * 250.0;
        assert_eq!(out[0], Effect::PushCharacter { id: 40, force: d.map(|c| ((c * c) * amount) * 25.0), at: [-0.2, 1.5, 0.0] });
        assert_eq!(out[1], Effect::HurtCharacter { id: 40, amount, head: true, explosive: false, local: [-0.2, 0.5, 0.0] });
        assert_eq!(out.len(), 2);
    }

    #[test]
    fn fragmentation_and_the_largest_shell_spray_fragments() {
        let mut world = Field { damage: false, bodies: Vec::new(), rand: 0.0, characters: Vec::new() };
        let mut s = Projectiles::default();
        s.push_impact(14, 2, [0.0; 3], [0.0; 3], [0.0, 1.0, 0.0], 4.0, true, None);
        s.process(&mut world, true, |_| true, &mut Vec::new());
        // 80 of type 2, then min(20, max(5, 20)) of type 1.
        assert_eq!(s.list.len(), 100);
        assert!(s.list[..80].iter().all(|p| p.ammo == 2 && p.kind == 0));
        assert!(s.list[80..].iter().all(|p| p.ammo == 1));
        let v = s.list[0].velocity;
        assert!((length64(v) - 800.0).abs() < 1e-3);
        // The first fragment from seed 1.
        let a = 1u32.wrapping_mul(1_103_515_245).wrapping_add(12345);
        let r = ((a >> 16) & 0x7FFF) as f32 / 32767.0;
        let z = (r + r) - 1.0;
        let d = s.list[0].direction;
        let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        assert!((n - 1.0).abs() < 1e-5);
        assert!(z.signum() == d[2].signum() || z == 0.0);
    }

    #[test]
    fn a_bomb_hit_waits_five_ticks_then_is_told() {
        let mut world = Field { damage: false, bodies: Vec::new(), rand: 0.0, characters: Vec::new() };
        let mut s = Projectiles::default();
        s.impacts.push(Impact { ammo: 6, kind: 0, hit: Some(Target::Object { id: 77, object_type: BOMB }), position: [0.0; 3], direction: [0.0, 0.0, 1.0], normal: [0.0, 0.0, -1.0], energy: 0.08, destroys: true, first: true, on_vehicle: None, object: 0 });
        let mut out = Vec::new();
        s.process(&mut world, true, |_| true, &mut out);
        assert_eq!(s.fuses, [Fuse { id: 77, delay: 5, peer: u16::MAX }]);
        for _ in 0..5 {
            out.clear();
            s.process(&mut world, true, |_| true, &mut out);
            assert!(!out.iter().any(|e| matches!(e, Effect::DetonateBomb { .. })));
        }
        out.clear();
        s.process(&mut world, true, |_| true, &mut out);
        assert_eq!(out, [Effect::DetonateBomb { id: 77, peer: u16::MAX }]);
        assert!(s.fuses.is_empty());
    }
}
