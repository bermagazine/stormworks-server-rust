//! Class 44, weapons (`reference/notes/damage_weapons.md` 4): the tick
//! `sub_140339C20` (vtable slot 107) of every weapon type, the ammunition
//! feed between belts, drums, loaders and breeches (`sub_14033E0C0`,
//! `sub_14033E2B0`, `sub_14033E5E0`, `sub_14033E030`, `sub_14033DB60`),
//! the barrel assembly of the loader (`sub_1403C3D40`), the host's
//! ammunition weight (`sub_14033CBF0`), detonation (`sub_14033CFA0`) and
//! the drum's cook-off.
//!
//! Every peer runs the tick on its copy of the vehicle and makes its own
//! projectiles; what the tick makes beyond its state - projectiles,
//! forces, casings, impacts and the events the host sends - is handed out
//! as [`Fired`], for the world ([`Weapons::take_fired`]).
//!
//! Weapon types (`def+10504`): 0 EMP warhead, 1 warhead, 2 gun breech,
//! 3 belt part (`weapon_belt_type` 0 belt, 1 loader, 2 receiver, 3
//! junction, 4 flex), 4 barrel, 5 ammunition drum, 6 rocket launcher,
//! 7 muzzle. Deprecated definitions take the same code.
//!
//! Not ported: the sounds, lights and particles of the tick (`+1368`,
//! `+1624`, `+1880`, `+2136`, `+912`), the rotary barrel's angle
//! (`+832..+876`) and the animation matrices of a shell moved between
//! large belts (`sub_1403438B0`, `+1020..+1276`); none is in the state.
//! Every tick the vehicle manager clears every receiver's `comp+984` and
//! joins each receiver to a receiver of another body whose connector
//! meets its own (`sub_14045A130`, [`Weapons::receiver_ends`],
//! [`Weapons::join_receivers`]); the world does it, also across vehicles,
//! where only the receivers' `connected` output follows (a round is not
//! handed from one vehicle's weapons to another's).
use crate::hash::HashMap;

use crate::blueprint::Blueprint;
use crate::classes::{self, StateKind};
use crate::definition::{Catalog, ComponentDefinition};
use crate::drive::power::Grid;
use crate::drive::{BodyFrame, V3};
use crate::projectile::{self, class_of};

/// The component class for weapon parts.
pub const CLASS_WEAPON: u32 = 44;

/// `comp+984` set to a receiver of another vehicle.
const FOREIGN: u32 = u32::MAX;

/// `comp+12`: the damage above which a weapon's inputs are cut, a warhead
/// goes off and the tick's firing part is skipped. 0 from the component's
/// constructor (`sub_140370470`).
const DAMAGE_FLOOR: u32 = 0;
/// A drum cooks off above this damage (0x14033C221).
const DRUM_COOK_OFF: u32 = 10;
/// The age counter's bound (`0x8CA0`).
const AGE_MOST: u32 = 0x8CA0;

/// What a weapon's tick makes for the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fired {
    /// A projectile every peer makes alike (`sub_14021FDB0`, or the
    /// launcher's record): no event. `scripted`: a mod part's script made
    /// it, not a gun.
    Projectile { ammo: u32, kind: u32, position: [f64; 3], velocity: V3, direction: V3, fuse: f32, scripted: bool },
    /// A force for the next step at a world point (`event_set_impulse`):
    /// recoil (`wake`) and the host's ammunition weight.
    Push { body: u32, force: V3, at: [f64; 3], wake: bool },
    /// The host's casing of a fired round (`sub_14033DBF0`): object type
    /// 64 with this ammunition type, spent, at this transform (column
    /// vectors, then the place), ejected with this velocity.
    Casing { body: u32, ammo: u32, transform: [[f64; 3]; 4], velocity: V3 },
    /// Event 157 `spawn_impact` from the host: a warhead or a drum's end.
    /// The event's `+48` is (0, 1, 0) (`v59`, `v60` packed at
    /// `rbp-78h`, `rbp-74h` in 1.15.27), which the impact takes as its
    /// direction; its normal (`+60`) is left 0.
    Impact { body: u32, ammo: u32, kind: u32, position: [f64; 3], direction: V3, energy: f32, destroys: bool, local: V3 },
    /// Event 165 `vehicle_weapon_detonate` from the host.
    Detonate { body: u32, voxel: [i32; 3] },
    /// Event 156 `spawn_projectile` from the host: a round of a burning
    /// drum; `+20` is the slot's index, counted up in a float's bits
    /// (0x14033C3C5), so the kind as an integer.
    Burst { ammo: u32, kind: u32, position: [f64; 3], velocity: V3, direction: V3 },
    /// The host's EMP record (`scene+20080`): event 116 with 3600 ticks,
    /// 250 m and 500 m.
    Emp { position: [f64; 3] },
    /// Request 87 `launch_flare` a flare launcher (class 49) puts on the
    /// host's own request queue (`sub_140351230`): its body as on the wire.
    Flare { request: [u8; 50] },
}

/// What a gun holds when full (`sub_140344CA0`, `sub_1405F55A0`):
/// `weapon_ammo_capacity`, halved for `property_ammo_type` 8 and a fifth
/// for 9.
fn full(w: &Weapon) -> u32 {
    match w.property_ammo_type {
        8 => w.capacity >> 1,
        9 => w.capacity / 5,
        _ => w.capacity,
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Weapons {
    pub(crate) list: Vec<Weapon>,
    /// (body, component) to weapon.
    of: HashMap<(u32, u32), u32>,
    /// `L+320`: shots fired this tick per weapon class, and by rocket
    /// launchers (index 7).
    shots: [u32; 8],
    /// Each body's centre of mass in its grid (`body+1824`).
    centres: Vec<[f32; 3]>,
    fired: Vec<Fired>,
}

/// One coupling of a weapon, in its definition's order, and the weapon
/// part it is joined to (vtable +1024 / +1032).
#[derive(Debug, Clone, PartialEq, Default)]
pub(crate) struct Port {
    name: String,
    gender: u32,
    /// The coupling's `orientation` (`+12`) and `alignment` (`+16`).
    orientation: u32,
    alignment: u32,
    /// The weapon joined and its coupling's name and gender.
    joined: Option<(u32, String, u32)>,
    /// Whether it is joined to any component's coupling (the joined
    /// coupling of vt+1032, `+8`).
    joined_any: bool,
}

/// A receiver's end as the vehicle manager pairs them (`sub_14045A130`):
/// the world point of its `magnet_offset` and, when it has a coupling
/// named "connector" joined to nothing (the last such), that coupling's
/// alignment and orientation in the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReceiverEnd {
    pub weapon: u32,
    pub body: u32,
    pub point: [f64; 3],
    pub connector: Option<([f64; 3], [f64; 3])>,
}

impl ReceiverEnd {
    /// Whether two receivers of different bodies join (0x14045A3A6..):
    /// their points within 0.1 m (`(float) d^2 < 0.010000001`), both with a
    /// free connector, the alignments within `|cos| > 0.8` and the
    /// orientations facing each other (`-cos > 0.8`).
    pub fn meets(&self, other: &ReceiverEnd) -> bool {
        let d = [0, 1, 2].map(|i| other.point[i] - self.point[i]);
        if !(((d[1] * d[1] + d[0] * d[0] + d[2] * d[2]) as f32) < 0.010000001) {
            return false;
        }
        let (Some((align_a, facing_a)), Some((align_b, facing_b))) = (self.connector, other.connector) else { return false };
        let along = align_b[1] * align_a[1] + align_b[0] * align_a[0] + align_b[2] * align_a[2];
        along.abs() > 0.800000011920929 && -facing_b[0] * facing_a[0] - facing_b[1] * facing_a[1] - facing_b[2] * facing_a[2] > 0.800000011920929
    }
}

/// A coupling's direction code with the mirror signs (`sub_14045A130`'s
/// switch, as `sub_1402368E0`'s): 0 +x, 1 -x, 2 +y, 3 -y, 4 +z, 5 -z, each
/// negated along a mirrored axis.
fn coupling_direction(code: u32, mirror: u8) -> [i32; 3] {
    let s = |bit: u8| if mirror & bit != 0 { -1 } else { 1 };
    match code {
        1 => [-s(1), 0, 0],
        2 => [0, s(2), 0],
        3 => [0, -s(2), 0],
        4 => [0, 0, s(4)],
        5 => [0, 0, -s(4)],
        _ => [s(1), 0, 0],
    }
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Weapon {
    places: [u32; 6],
    electric: u32,
    body: u32,
    component: u32,
    voxel: [i32; 3],
    rotation: [i32; 9],
    mirror: u8,
    weapon_type: u32,
    weapon_class: u32,
    belt_type: u32,
    capacity: u32,
    ammo_feed: bool,
    barrel_voxels: u32,
    cart_position: V3,
    cart_velocity: V3,
    ports: Vec<Port>,
    /// `comp+984`: a receiver joined across bodies, or a flexible belt's
    /// partner.
    peer: Option<u32>,
    /// `magnet_offset` (`def+3664`): where a receiver's end is.
    magnet_offset: [f32; 3],
    /// `+808`, `+812`, `+1328`, `+1336`.
    property_ammo_type: i32,
    property_ammo_damage: i32,
    impact_threshold: f32,
    destroy_vehicles: bool,
    /// `+888` muzzle length, `+892` spread, `+896` recoil factor.
    muzzle: f32,
    spread: f32,
    recoil: f32,
    /// Runtime: `+2392` age, `+936` spin-up, `+961` capped, `+900` heat,
    /// `+904` overheated, `+1300` the voxel's last velocity, `+980` /
    /// `+981` the feed's guards, `+1348..+1356` the drum's cook-off.
    age: u32,
    spinup_counter: u32,
    capped: bool,
    heat: f32,
    overheated: bool,
    last_velocity: V3,
    pulling: bool,
    pushing: bool,
    cooking: bool,
    bursts: i32,
    burst_wait: i32,
    state: WeaponState,
}

#[derive(Debug, Clone, PartialEq, Default)]
struct WeaponState {
    has_state: bool,
    reload_counter: u32,
    breech_open: bool,
    breech_open_target: bool,
    ammo_shift_counter: u32,
    ammo_type: i32,
    ammo_damage: i32,
    ammo_loaded: u32,
    ammo_storage: [u32; 5],
    ammo_shift_offset: [f32; 3],
    is_detonated: bool,
    rng: u32,
}

/// The rounds of a class-44 part as a save keeps them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ammunition {
    pub body: u32,
    pub component: u32,
    pub ammo_type: i32,
    pub ammo_damage: i32,
    pub loaded: u32,
    pub stored: [u32; 5],
}

/// `sub_14033E900`: the price of one round of `ammo_type` in `slot`, the
/// first slot half the others'.
fn round_price(ammo_type: i32, slot: i32) -> u32 {
    let full = match ammo_type {
        8 => 4,
        9 => 10,
        12 => 100,
        13 => 200,
        14 => 1000,
        _ => 2,
    };
    if slot == 0 { full / 2 } else { full }
}

/// What a weapon tick is given.
pub(crate) struct Around<'a> {
    pub bools: &'a mut [bool],
    pub numbers: &'a mut [f32],
    pub power: &'a mut Grid,
    pub damage: u32,
    pub infinite_ammo: bool,
    pub ceasefire: bool,
    pub dlc: bool,
    /// Whether this is the host (`byte_140AB0E39`): the server.
    pub host: bool,
    /// The body's frame; `None` for a vehicle the world does not hold.
    pub frame: Option<&'a BodyFrame>,
}

/// The LCG of the weapon's `rng` (`214013 s + 2531011`), the value it
/// gives (0..1) and the next seed.
fn lcg(seed: u32) -> u32 {
    seed.wrapping_mul(214_013).wrapping_add(2_531_011)
}

fn unit(seed: u32) -> f32 {
    ((seed >> 16) & 0x7FFF) as f32 / 32767.0
}

/// `sub_1400C9F60`: the rotation of three angles.
fn euler(a2: f32, a3: f32, a4: f32) -> [f32; 9] {
    let (c2, c3, c4) = (a2.cos(), a3.cos(), a4.cos());
    let (s2, s3, s4) = (a2.sin(), a3.sin(), a4.sin());
    [
        c4 * c3,
        s4 * c3,
        -s3,
        ((s2 * c4) * s3) - (s4 * c2),
        ((s4 * s2) * s3) + (c4 * c2),
        s2 * c3,
        ((c4 * c2) * s3) + (s4 * s2),
        ((s4 * c2) * s3) - (s2 * c4),
        c3 * c2,
    ]
}

/// A weapon's place in the world: the component's columns and origin
/// (`rigid * local`, `sub_1400CD240`), in `f64` as the original's.
struct Placed {
    columns: [[f64; 3]; 3],
    origin: [f64; 3],
}

impl Placed {
    fn point(&self, local: [f64; 3]) -> [f64; 3] {
        let c = &self.columns;
        [0, 1, 2].map(|i| local[0] * c[0][i] + local[1] * c[1][i] + local[2] * c[2][i] + self.origin[i])
    }

    fn turn(&self, local: [f64; 3]) -> [f64; 3] {
        let c = &self.columns;
        [0, 1, 2].map(|i| local[0] * c[0][i] + local[1] * c[1][i] + local[2] * c[2][i])
    }
}

fn length(v: V3) -> f32 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// One class-44 part as a test sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WeaponPart {
    pub body: u32,
    pub component: u32,
    pub weapon_type: u32,
    pub weapon_class: u32,
    /// The logic slot of `input_bool_0` (`+352`): a gun's trigger, a
    /// warhead's arming.
    pub trigger: u32,
    pub ammo_loaded: u32,
    pub stored: u32,
    pub detonated: bool,
    pub age: u32,
}

impl Weapons {
    /// The career money a workbench return pays for the weapons' ammunition
    /// (`sub_1405FD1D0`, only without `infinite_money`), with the price of a
    /// round `sub_14033E900`: an ammo drum (type 5) its five
    /// `ammo_storage` counts (`+1276..+1292`), each at the price of its slot
    /// for the drum's `property_ammo_type` (`+808`); a breech or belt part
    /// (types 2, 3) its `ammo_loaded` (`+1016`) at the price of `ammo_type`
    /// (`+1008`) in the slot `ammo_damage` (`+1012`); a rocket launcher
    /// (type 6) 50 for each loaded rocket. 32-bit wrapping, as the money is.
    /// Nothing is taken out of them.
    pub fn warehouse_refund(&self) -> u32 {
        let mut money = 0u32;
        for w in &self.list {
            let s = &w.state;
            match w.weapon_type {
                5 => {
                    for (slot, &count) in s.ammo_storage.iter().enumerate() {
                        if count != 0 {
                            money = money.wrapping_add(count.wrapping_mul(round_price(w.property_ammo_type, slot as i32)));
                        }
                    }
                }
                2 | 3 if s.ammo_loaded != 0 => money = money.wrapping_add(s.ammo_loaded.wrapping_mul(round_price(s.ammo_type, s.ammo_damage))),
                6 if s.ammo_loaded != 0 => money = money.wrapping_add(s.ammo_loaded.wrapping_mul(50)),
                _ => {}
            }
        }
        money
    }

    /// The rounds of the loader's fill paid for (`sub_14041CB20` of
    /// v1.15.33, only without `infinite_money`), component by component,
    /// and the money left. With `charge` - the first load of what a player
    /// spawned (`V+212`, `V+209`) - a drum and a launcher (50 a rocket)
    /// hold no more rounds than the money buys, and pay for them. A belt
    /// part of the large classes gets its one round only when the money is
    /// at least its price, whoever spawned it, and pays with `charge`. The
    /// money is an `i32`, as the original divides it: below 0 it gives a
    /// count below 0 and money back.
    pub fn pay_for_fill(&mut self, mut money: i32, charge: bool) -> i32 {
        for w in &mut self.list {
            let damage = w.property_ammo_damage;
            let mut buy = |filled: u32, price: i32| {
                let n = (filled as i32).min(money / price);
                money = money.wrapping_sub(n.wrapping_mul(price));
                n as u32
            };
            match w.weapon_type {
                5 if charge && damage != 5 => {
                    if let Some(store) = usize::try_from(damage).ok().and_then(|k| w.state.ammo_storage.get_mut(k)) {
                        *store = buy(*store, round_price(w.property_ammo_type, damage) as i32);
                    }
                }
                6 if charge => w.state.ammo_loaded = buy(w.state.ammo_loaded, 50),
                3 if (w.weapon_class as i32) >= 4 && damage != 5 && w.state.ammo_loaded != 0 => {
                    let price = round_price(w.state.ammo_type, damage) as i32;
                    if money < price {
                        w.state.ammo_loaded = 0;
                    } else if charge {
                        money -= price;
                    }
                }
                _ => {}
            }
        }
        money
    }

    /// What a vehicle pays that is a first spawn again and has a state file
    /// (`V+212` stays set for one its batch took in, `sub_140536C30`): the
    /// loader fills and charges as ever, then the file's rounds are read
    /// back over the fill (`sub_140538AF0`).
    pub fn pay_for_refill(&mut self, money: i32, charge: bool) -> i32 {
        let kept: Vec<WeaponState> = self.list.iter().map(|w| w.state.clone()).collect();
        for w in &mut self.list {
            let rounds = full(w);
            w.state.ammo_type = w.property_ammo_type;
            match w.weapon_type {
                5 => {
                    if let Some(store) = usize::try_from(w.property_ammo_damage).ok().and_then(|k| w.state.ammo_storage.get_mut(k)) {
                        *store = rounds;
                    }
                }
                6 => w.state.ammo_loaded = rounds,
                3 => w.state.ammo_loaded = 1,
                _ => {}
            }
        }
        let left = self.pay_for_fill(money, charge);
        for (w, state) in self.list.iter_mut().zip(kept) {
            w.state = state;
        }
        left
    }

    /// The rounds of every class-44 part, to keep between runs.
    pub fn ammunition(&self) -> Vec<Ammunition> {
        self.list
            .iter()
            .map(|w| Ammunition {
                body: w.body,
                component: w.component,
                ammo_type: w.state.ammo_type,
                ammo_damage: w.state.ammo_damage,
                loaded: w.state.ammo_loaded,
                stored: w.state.ammo_storage,
            })
            .collect()
    }

    /// Puts a part's rounds back as [`Weapons::ammunition`] had them.
    /// Whether there is such a part.
    pub fn set_ammunition(&mut self, kept: &Ammunition) -> bool {
        let Some(w) = self.of.get(&(kept.body, kept.component)).and_then(|&at| self.list.get_mut(at as usize)) else { return false };
        let s = &mut w.state;
        (s.ammo_type, s.ammo_damage, s.ammo_loaded, s.ammo_storage) = (kept.ammo_type, kept.ammo_damage, kept.loaded, kept.stored);
        true
    }

    /// Every class-44 part, in the list's order.
    pub fn parts(&self) -> Vec<WeaponPart> {
        self.list
            .iter()
            .map(|w| WeaponPart {
                body: w.body,
                component: w.component,
                weapon_type: w.weapon_type,
                weapon_class: w.weapon_class,
                trigger: w.places[0],
                ammo_loaded: w.state.ammo_loaded,
                stored: w.state.ammo_storage.iter().fold(0u32, |a, b| a.wrapping_add(*b)),
                detonated: w.state.is_detonated,
                age: w.age,
            })
            .collect()
    }

    /// A class-44 part's ammunition and what it holds when full, as
    /// `server.getVehicleWeapon` tells them (`sub_140344CA0`): a drum
    /// (`weapon_type` 5) the sum of its five stores.
    pub fn ammo_of(&self, body: u32, component: u32) -> Option<(u32, u32)> {
        let w = self.list.get(*self.of.get(&(body, component))? as usize)?;
        let count = if w.weapon_type == 5 { w.state.ammo_storage.iter().fold(0u32, |a, b| a.wrapping_add(*b)) } else { w.state.ammo_loaded };
        Some((count, full(w)))
    }

    /// Event 31 `set_vehicle_gun`'s apply (`sub_1405F55A0`) **[D]**: the
    /// count, compared unsigned with what the part holds when full (a
    /// negative one fills it), into a drum's store of its `ammo_damage`
    /// (type 5) or the loaded count (types 2, 3, 6); other types keep
    /// theirs. A drum whose `ammo_damage` is past its five stores writes
    /// past them in the original; nothing here.
    pub fn set_ammo(&mut self, body: u32, component: u32, ammo: i32) -> bool {
        let Some(&index) = self.of.get(&(body, component)) else { return false };
        let Some(w) = self.list.get_mut(index as usize) else { return false };
        let cap = full(w);
        let n = if (ammo as u32) < cap { ammo as u32 } else { cap };
        match w.weapon_type {
            5 => {
                if let Some(store) = usize::try_from(w.state.ammo_damage).ok().and_then(|k| w.state.ammo_storage.get_mut(k)) {
                    *store = n;
                }
            }
            2 | 3 | 6 => w.state.ammo_loaded = n,
            _ => {}
        }
        true
    }

    pub(crate) fn add(&mut self, definition: &ComponentDefinition, places: &[u32]) -> u32 {
        let mut slots = [0; 6];
        for (slot, &place) in slots.iter_mut().zip(places) {
            *slot = place;
        }
        let index = self.list.len() as u32;
        self.list.push(Weapon {
            places: slots,
            electric: crate::drive::power::NONE,
            body: 0,
            component: 0,
            voxel: [0; 3],
            rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1],
            mirror: 0,
            weapon_type: definition.weapon_type,
            weapon_class: definition.weapon_class,
            belt_type: definition.weapon_belt_type,
            capacity: definition.weapon_ammo_capacity,
            ammo_feed: definition.weapon_ammo_feed,
            barrel_voxels: definition.weapon_barrel_length_voxels,
            cart_position: definition.weapon_cart_position,
            cart_velocity: definition.weapon_cart_velocity,
            ports: definition.couplings.iter().map(|c| Port { name: c.name.clone(), gender: c.gender, orientation: c.orientation, alignment: c.alignment, joined: None, joined_any: false }).collect(),
            peer: None,
            magnet_offset: definition.connector.magnet_offset,
            property_ammo_type: 7,
            property_ammo_damage: 5,
            impact_threshold: 0.0,
            destroy_vehicles: true,
            muzzle: 1.0,
            spread: 1.0,
            recoil: 1.0,
            age: 0,
            spinup_counter: 0,
            capped: false,
            heat: 0.0,
            overheated: false,
            last_velocity: [0.0; 3],
            pulling: false,
            pushing: false,
            cooking: false,
            bursts: 20,
            burst_wait: 0,
            state: WeaponState::default(),
        });
        index
    }

    /// Where a weapon is and what it is joined to: the component's place,
    /// its electric slot and the builder's settings.
    pub(crate) fn place(&mut self, index: u32, body: usize, component: usize, plan: &Blueprint, electric: u32) {
        let Some(w) = self.list.get_mut(index as usize) else { return };
        let c = &plan.bodies[body].components[component];
        w.body = body as u32;
        w.component = component as u32;
        w.voxel = c.position;
        w.rotation = c.rotation;
        w.mirror = c.mirror;
        w.electric = electric;
        if let Some(s) = plan.weapon(body, component) {
            w.property_ammo_type = s.ammo_type;
            w.property_ammo_damage = s.ammo_damage;
            w.destroy_vehicles = s.destroy_vehicles;
        }
        if let Some(threshold) = plan.gate(body, component).and_then(|g| g.impact_sensor_threshold) {
            w.impact_threshold = threshold;
        }
        self.of.insert((body as u32, component as u32), index);
    }

    /// Joins the weapons' couplings (the loader's matcher `sub_1403C41F0`)
    /// and assembles the guns' barrels (`sub_1403C3D40`), once every
    /// weapon is placed.
    pub(crate) fn join(&mut self, plan: &Blueprint, catalog: &mut Catalog, damage: &crate::damage::Damage) {
        if self.list.is_empty() {
            return;
        }
        for (b, body) in plan.bodies.iter().enumerate() {
            if !(0..body.components.len()).any(|c| self.of.contains_key(&(b as u32, c as u32))) {
                continue;
            }
            let kinds: Vec<Option<std::sync::Arc<ComponentDefinition>>> = body.components.iter().map(|c| catalog.get(&c.definition).ok()).collect();
            let joined = crate::steam::joined_coupling_pairs(body, &kinds);
            for (c, pairs) in joined.iter().enumerate() {
                let Some(&me) = self.of.get(&(b as u32, c as u32)) else { continue };
                for (k, pair) in pairs.iter().enumerate() {
                    let Some((other, t)) = *pair else { continue };
                    if let Some(port) = self.list[me as usize].ports.get_mut(k) {
                        port.joined_any = true;
                    }
                    let Some(&them) = self.of.get(&(b as u32, other as u32)) else { continue };
                    let Some(coupling) = kinds[other].as_ref().and_then(|d| d.couplings.get(t)) else { continue };
                    if let Some(port) = self.list[me as usize].ports.get_mut(k) {
                        port.joined = Some((them, coupling.name.clone(), coupling.gender));
                    }
                }
            }
        }
        // Two flexible belts (`weapon_belt_type` 4) whose "Ammo" rope nodes
        // (type 8) a link of the vehicle joins get a rope from the rope
        // manager, which makes them each other's `+984` when it makes the
        // rope (`sub_14042CF50` -> `sub_140431B70`: `a5+984 = a7`, `a7+984 =
        // a5`, once, from its pending list); the vehicle manager's pass
        // clears only the receivers'. Made here at once [I: the original's
        // first rope pass; on one vehicle a rope made after the
        // vehicles' first tick gives the same bytes].
        let mut rope_ends: HashMap<[i32; 3], u32> = HashMap::default();
        for (index, w) in self.list.iter().enumerate() {
            if w.weapon_type != 3 || w.belt_type != 4 {
                continue;
            }
            let Some(component) = plan.bodies.get(w.body as usize).and_then(|b| b.components.get(w.component as usize)) else { continue };
            let Ok(definition) = catalog.get(&component.definition) else { continue };
            for node in definition.nodes.iter().filter(|n| n.kind == 8) {
                rope_ends.entry(component.place(node.position)).or_insert(index as u32);
            }
        }
        for link in plan.links.iter().filter(|l| l.kind == 8) {
            if let (Some(&a), Some(&b)) = (rope_ends.get(&link.from), rope_ends.get(&link.to)) {
                if a != b {
                    self.list[a as usize].peer = Some(b);
                    self.list[b as usize].peer = Some(a);
                }
            }
        }
        // The barrels and muzzle of each gun, along its y axis.
        for g in 0..self.list.len() {
            if self.list[g].weapon_type != 2 {
                continue;
            }
            let gun = &self.list[g];
            let (body, class, len) = (gun.body, gun.weapon_class, gun.barrel_voxels as i32);
            let sign = if gun.mirror & 2 != 0 { -1 } else { 1 };
            let axis = [3, 4, 5].map(|k| gun.rotation[k].wrapping_mul(sign));
            let mut cell = [0, 1, 2].map(|i| gun.voxel[i].wrapping_add(axis[i].wrapping_mul(len + 1)));
            let mut muzzle = len as f32 * 0.25 + 0.175;
            let mut spread = 1.0f32;
            loop {
                let Some(component) = damage.component_at(body, cell) else { break };
                let Some(&at) = self.of.get(&(body, component)) else { break };
                let part = &self.list[at as usize];
                if !matches!(part.weapon_type, 4 | 7) {
                    break;
                }
                let s = if part.mirror & 2 != 0 { -1 } else { 1 };
                let their = [3, 4, 5].map(|k| part.rotation[k].wrapping_mul(s));
                let same = their == axis;
                let parallel = same || their == axis.map(i32::wrapping_neg);
                if part.weapon_class == class && ((part.weapon_type == 4 && parallel) || (part.weapon_type == 7 && same)) {
                    muzzle += part.barrel_voxels as f32 * 0.25;
                    if part.weapon_type != 4 {
                        break;
                    }
                    spread = (spread - 0.2).max(0.5).min(1.0);
                }
                if part.weapon_type != 4 {
                    break;
                }
                // A barrel of no length, or no way to go: the original
                // looks at the same cell for ever.
                let step = part.barrel_voxels as i32;
                let next = [0, 1, 2].map(|i| cell[i].wrapping_add(step.wrapping_mul(axis[i])));
                if next == cell {
                    break;
                }
                cell = next;
            }
            self.list[g].muzzle = muzzle;
            self.list[g].spread = spread;
        }
    }

    /// Whether a weapon draws electricity in its tick: a loader, or a fed
    /// gun of class 1 and up.
    /// The start of the vehicle manager's pass (`sub_14045A130`): the
    /// `comp+984` of every receiver cleared (`MGR+40`, which
    /// `sub_1403D3F10` fills with the class-44 parts of `weapon_type` 3 and
    /// `weapon_belt_type` 2 only).
    pub(crate) fn clear_peers(&mut self) {
        for w in self.list.iter_mut().filter(|w| w.weapon_type == 3 && w.belt_type == 2) {
            w.peer = None;
        }
    }

    /// Every receiver's end in the world (0x14045A1A0..0x14045A2B5 for the
    /// point; 0x14045A3D0.. for its connector), `frames` by the body of the
    /// vehicle's document.
    pub(crate) fn receiver_ends(&self, frames: &[BodyFrame]) -> Vec<ReceiverEnd> {
        let mut ends = Vec::new();
        for (index, w) in self.list.iter().enumerate() {
            if w.weapon_type != 3 || w.belt_type != 2 {
                continue;
            }
            let Some(frame) = frames.get(w.body as usize) else { continue };
            let com = self.centres.get(w.body as usize).copied().unwrap_or([0.0; 3]);
            let r = w.rotation.map(|v| v as f32);
            let o = w.magnet_offset;
            let v = w.voxel;
            let local = [
                ((o[1] * r[3] + o[0] * r[0]) + o[2] * r[6]) * 0.25 + (v[0] as f32 * 0.25 - com[0]),
                ((o[0] * r[1] + o[1] * r[4]) + o[2] * r[7]) * 0.25 + (v[1] as f32 * 0.25 - com[1]),
                ((o[0] * r[2] + o[1] * r[5]) + o[2] * r[8]) * 0.25 + (v[2] as f32 * 0.25 - com[2]),
            ];
            // The frame is about the grid's origin: the centre of mass is
            // added back.
            let local = [0, 1, 2].map(|i| f64::from(local[i]) + f64::from(com[i]));
            let a = frame.axes.map(|axis| axis.map(f64::from));
            let point = [
                local[1] * a[1][0] + local[0] * a[0][0] + local[2] * a[2][0] + frame.centre[0],
                local[0] * a[0][1] + local[1] * a[1][1] + local[2] * a[2][1] + frame.centre[1],
                local[0] * a[0][2] + local[1] * a[1][2] + local[2] * a[2][2] + frame.centre[2],
            ];
            let world = |code: u32| {
                let d = coupling_direction(code, w.mirror);
                let m = &w.rotation;
                let g = [
                    (d[1] * m[3] + d[0] * m[0] + d[2] * m[6]) as f32,
                    (d[1] * m[4] + d[0] * m[1] + d[2] * m[7]) as f32,
                    (d[1] * m[5] + d[0] * m[2] + d[2] * m[8]) as f32,
                ]
                .map(f64::from);
                [0, 1, 2].map(|k| g[0] * a[0][k] + g[1] * a[1][k] + g[2] * a[2][k])
            };
            let connector = w.ports.iter().filter(|p| p.name == "connector" && !p.joined_any).last().map(|p| (world(p.alignment), world(p.orientation)));
            ends.push(ReceiverEnd { weapon: index as u32, body: w.body, point, connector });
        }
        ends
    }

    /// Two receivers join (`v6[123] = v21; v21[123] = v6`): each is the
    /// other's `comp+984`.
    pub(crate) fn join_receivers(&mut self, a: u32, b: u32) {
        if (a as usize) < self.list.len() && (b as usize) < self.list.len() {
            self.list[a as usize].peer = Some(b);
            self.list[b as usize].peer = Some(a);
        }
    }

    /// A receiver joined to one of another vehicle: `comp+984` is set (its
    /// `connected` output follows), but no round is handed across.
    pub(crate) fn join_foreign(&mut self, a: u32) {
        if let Some(w) = self.list.get_mut(a as usize) {
            w.peer = Some(FOREIGN);
        }
    }

    pub(crate) fn draws(&self, index: u32) -> bool {
        self.list.get(index as usize).is_some_and(|w| (w.weapon_type == 3 && w.belt_type == 1) || (w.weapon_type == 2 && w.ammo_feed && w.weapon_class != 0))
    }

    pub(crate) fn set_centres(&mut self, centres: &[[f32; 3]]) {
        self.centres = centres.to_vec();
    }

    /// What another part's tick hands the world the way a weapon does.
    pub(crate) fn push_fired(&mut self, fired: Fired) {
        self.fired.push(fired);
    }

    /// What the ticks made since this was last asked.
    pub(crate) fn take_fired(&mut self) -> Vec<Fired> {
        std::mem::take(&mut self.fired)
    }

    /// Reads the serialized state before the live part tick. The state
    /// block remains the source for ammo and reload fields other parts or
    /// the network may have changed.
    pub(crate) fn read_state(&mut self, index: u32, state: &[u8]) {
        if let Some(part) = self.list.get_mut(index as usize) {
            part.read_state(state);
        }
    }

    pub(crate) fn write_state(&self, index: u32, state: &mut [u8], bools: &[bool], numbers: &[f32]) {
        if let Some(part) = self.list.get(index as usize) {
            part.write_state(state, bools, numbers);
        }
    }

    pub(crate) fn read_slots(&self, index: u32, state: &[u8], bools: &mut [bool], numbers: &mut [f32]) {
        if let Some(part) = self.list.get(index as usize) {
            part.read_slots(state, bools, numbers);
        }
    }

    /// Before a vehicle's component ticks: the feed's guards are cleared
    /// (vtable slot 108, `sub_14033CBE0`, called for every component at
    /// the start of its body's tick, `sub_1403AAAE0`) and the shots of the
    /// tick counted afresh [I: the reset of `L+320` was not found].
    pub(crate) fn begin_tick(&mut self) {
        for w in &mut self.list {
            w.pulling = false;
            w.pushing = false;
        }
        self.shots = [0; 8];
    }

    /// One tick of a weapon (`sub_140339C20`). Whether its state or
    /// outputs changed.
    pub(crate) fn tick(&mut self, index: u32, around: &mut Around<'_>) -> bool {
        let i = index as usize;
        let Some(before) = self.list.get(i).map(|w| (w.state.clone(), w.places)) else { return false };
        let out_bool = |a: &Around<'_>, at: u32| a.bools.get(at as usize).copied().unwrap_or(false);
        let out_num = |a: &Around<'_>, at: u32| a.numbers.get(at as usize).copied().unwrap_or(0.0);
        let outputs_before = (out_bool(around, before.1[3]), out_bool(around, before.1[4]), out_num(around, before.1[5]));
        self.tick_inner(i, around);
        let w = &self.list[i];
        before.0 != w.state || outputs_before != (out_bool(around, w.places[3]), out_bool(around, w.places[4]), out_num(around, w.places[5]))
    }

    fn tick_inner(&mut self, i: usize, around: &mut Around<'_>) {
        let w = &mut self.list[i];
        if w.age < AGE_MOST {
            w.age += 1;
        }
        let intact = around.damage <= DAMAGE_FLOOR;
        let mut trigger = intact && around.bools.get(w.places[0] as usize).copied().unwrap_or(false);
        let open_input = intact && around.bools.get(w.places[1] as usize).copied().unwrap_or(false);
        let count = if w.weapon_type == 5 { w.state.ammo_storage.iter().fold(0u32, |a, b| a.wrapping_add(*b)) } else { w.state.ammo_loaded };
        set_number(around.numbers, w.places[5], count as f32);
        let centre = self.centres.get(w.body as usize).copied().unwrap_or([0.0; 3]);
        match w.weapon_type {
            0 | 1 => self.tick_warhead(i, around, trigger, centre),
            2 => self.tick_gun(i, around, &mut trigger, open_input, centre),
            3 => self.tick_belt(i, around, &mut trigger),
            6 => self.tick_launcher(i, around, trigger, centre),
            _ => {}
        }
        if around.host {
            self.weigh(i, around, centre);
            self.cook_off(i, around, centre);
        }
    }

    /// The component's place in the world, when its body has a frame.
    fn placed(&self, i: usize, frame: &BodyFrame) -> Placed {
        let w = &self.list[i];
        let r = w.rotation.map(f64::from);
        let axes = frame.axes.map(|a| a.map(f64::from));
        let turn = |v: [f64; 3]| [0, 1, 2].map(|k| axes[0][k] * v[0] + axes[1][k] * v[1] + axes[2][k] * v[2]);
        let columns = [turn([r[0], r[1], r[2]]), turn([r[3], r[4], r[5]]), turn([r[6], r[7], r[8]])];
        // `frame.centre` is the grid's origin in the world.
        let local = w.voxel.map(|v| f64::from(v as f32 * 0.25));
        let at = turn(local);
        Placed { columns, origin: [0, 1, 2].map(|k| frame.centre[k] + at[k]) }
    }

    /// The body's linear velocity at its centre of mass (`rigid+152`).
    fn body_velocity(frame: &BodyFrame, centre: [f32; 3]) -> V3 {
        let rel = frame.turn(centre);
        crate::drive::add(frame.velocity, crate::drive::cross(frame.spin, rel))
    }

    /// The centre of mass in the world (`rigid+120`).
    fn body_centre(frame: &BodyFrame, centre: [f32; 3]) -> [f64; 3] {
        frame.point(frame.turn(centre))
    }

    fn signs(&self, i: usize) -> [f32; 3] {
        let m = self.list[i].mirror;
        [1u8, 2, 4].map(|bit| if m & bit != 0 { -1.0 } else { 1.0 })
    }

    /// Weapon types 0 and 1 (0x14033A021): the warhead's impact sensor.
    fn tick_warhead(&mut self, i: usize, around: &mut Around<'_>, armed: bool, centre: [f32; 3]) {
        let w = &self.list[i];
        if w.state.is_detonated || around.ceasefire || !around.dlc {
            return;
        }
        let Some(frame) = around.frame else { return };
        // The voxel's velocity: the body's and its turning.
        let rel = frame.turn([0, 1, 2].map(|k| w.voxel[k] as f32 * 0.25 - centre[k]));
        let v = crate::drive::add(Self::body_velocity(frame, centre), crate::drive::cross(frame.spin, rel));
        let dv = length([v[0] - w.last_velocity[0], v[1] - w.last_velocity[1], v[2] - w.last_velocity[2]]).abs();
        let w = &mut self.list[i];
        w.last_velocity = v;
        if w.age > 60 && ((armed && dv >= w.impact_threshold) || around.damage > DAMAGE_FLOOR) {
            self.detonate(i, around, centre);
            self.list[i].state.is_detonated = true;
        }
    }

    /// `sub_14033CFA0`: a warhead, an EMP or a drum at its end goes off.
    fn detonate(&mut self, i: usize, around: &mut Around<'_>, centre: [f32; 3]) {
        if self.list[i].state.is_detonated || !around.dlc {
            return;
        }
        self.list[i].state.is_detonated = true;
        let Some(frame) = around.frame else { return };
        let w = &self.list[i];
        let local = [0, 1, 2].map(|k| w.voxel[k] as f32 * 0.25 - centre[k]);
        let position = Self::body_centre(frame, centre);
        let rel = frame.turn(local);
        let position = [0, 1, 2].map(|k| position[k] + f64::from(rel[k]));
        let up = [0.0, 1.0, 0.0];
        match w.weapon_type {
            0 => {
                if around.host {
                    self.fired.push(Fired::Emp { position });
                }
            }
            1 => {
                if around.host {
                    let energy = match w.weapon_class {
                        3 => 2.0,
                        4 => 4.0,
                        _ => 1.0,
                    };
                    self.fired.push(Fired::Impact { body: w.body, ammo: 14, kind: projectile::kind::HIGH_EXPLOSIVE, position, direction: up, energy, destroys: w.destroy_vehicles, local });
                }
            }
            5 => {
                let rounds = w.state.ammo_storage.iter().fold(0u32, |a, b| a.wrapping_add(*b));
                if rounds != 0 && w.weapon_class != 0 {
                    if around.host {
                        let mut e = rounds as f32 * 0.001;
                        match w.weapon_class {
                            2 => e += e,
                            3 => e *= 5.0,
                            _ => {}
                        }
                        let e = if e > 0.1 { e.min(1.0) } else { 0.1 };
                        self.fired.push(Fired::Impact { body: w.body, ammo: 12, kind: projectile::kind::FRAGMENTATION, position, direction: up, energy: e, destroys: true, local });
                    }
                    self.list[i].state.ammo_storage = [0; 5];
                }
            }
            _ => {}
        }
    }

    /// Weapon type 2, the breech (0x14033A0D9..0x14033B5CF).
    fn tick_gun(&mut self, i: usize, around: &mut Around<'_>, trigger: &mut bool, open_input: bool, centre: [f32; 3]) {
        let class = class_of(self.list[i].weapon_class);
        let cls = self.list[i].weapon_class as usize;
        {
            let w = &mut self.list[i];
            w.state.reload_counter = w.state.reload_counter.saturating_sub(1);
            w.state.ammo_shift_counter = w.state.ammo_shift_counter.saturating_sub(1);
            w.capped = self.shots.get(cls).is_some_and(|n| *n >= class.shot_cap);
        }
        if around.damage > DAMAGE_FLOOR {
            self.cool(i);
            return;
        }
        let w = &mut self.list[i];
        if *trigger {
            if w.ammo_feed && w.weapon_class != 0 {
                if consume(around.power, w.electric, 0.049999997) < 0.0099999998 {
                    *trigger = false;
                }
                if w.overheated {
                    *trigger = false;
                }
            } else if w.overheated {
                *trigger = false;
            }
        }
        // Large calibres shorten a half-done move of an empty breech.
        if matches!(w.weapon_class, 5 | 6) && w.state.ammo_loaded == 0 {
            let half = class.reload >> 1;
            if w.state.breech_open_target {
                if !w.state.breech_open && w.state.reload_counter < half {
                    w.state.reload_counter = 0;
                }
            } else if w.state.breech_open && w.state.reload_counter > half {
                w.state.reload_counter = half;
            }
        }
        if w.state.breech_open != w.state.breech_open_target && w.state.reload_counter == 0 && w.state.ammo_shift_counter == 0 {
            w.state.breech_open = w.state.breech_open_target;
            if w.state.breech_open {
                if w.state.is_detonated {
                    self.eject(i, around, centre);
                }
                let w = &self.list[i];
                if w.ammo_feed && w.state.ammo_loaded == 0 {
                    self.pull(i, None, around);
                }
            }
        }
        let w = &mut self.list[i];
        if w.state.reload_counter == 0 && w.state.ammo_shift_counter == 0 && w.state.breech_open != open_input {
            load(w, open_input, around.infinite_ammo);
        }
        if w.weapon_class == 2 && !w.state.breech_open_target {
            w.state.breech_open = false;
        }
        let ready = w.state.reload_counter == 0
            && w.state.ammo_shift_counter == 0
            && !w.state.breech_open
            && w.state.ammo_loaded != 0
            && !w.state.is_detonated;
        set_bool(around.bools, w.places[3], ready);
        if !*trigger || around.ceasefire || !around.dlc {
            if w.spinup_counter < class.spin_up {
                w.spinup_counter += 1;
            }
            self.cool(i);
            return;
        }
        if w.spinup_counter > 0 {
            w.spinup_counter -= 1;
        }
        if w.state.reload_counter != 0 || w.state.ammo_shift_counter != 0 || w.spinup_counter != 0 || !ready {
            if w.capped {
                self.cool(i);
                return;
            }
        } else if self.shots[cls] >= class.shot_cap {
            w.capped = true;
            self.cool(i);
            return;
        } else {
            w.capped = false;
            self.fire(i, around, centre);
        }
        let w = &mut self.list[i];
        if w.ammo_feed && w.spinup_counter == 0 {
            let to = !w.state.breech_open;
            load(w, to, around.infinite_ammo);
        }
        self.cool(i);
    }

    /// The shot of a breech (0x14033A9B4..0x14033B5A7).
    fn fire(&mut self, i: usize, around: &mut Around<'_>, centre: [f32; 3]) {
        let cls = self.list[i].weapon_class as usize;
        let class = class_of(cls as u32);
        {
            let w = &mut self.list[i];
            w.state.is_detonated = true;
            self.shots[cls] += 1;
            if matches!(w.weapon_class, 5 | 6) {
                w.state.ammo_loaded = 0;
            }
        }
        let Some(frame) = around.frame else { return };
        let placed = self.placed(i, frame);
        let s = self.signs(i);
        let w = &mut self.list[i];
        let z_off = if w.weapon_class != 0 { 0.0 } else { -0.029999999 };
        let muzzle = placed.point([f64::from(s[0] * 0.0), f64::from(s[1] * (w.muzzle - 0.050000001)), f64::from(s[2] * z_off)]);
        // The spread: two numbers of the weapon's own LCG.
        let half = (class.spread * w.spread) * 0.25;
        let range = half - -half;
        let first = lcg(w.state.rng);
        let second = lcg(first);
        w.state.rng = second;
        let m = euler(unit(second) * range + -half, 0.0, unit(first) * range + -half);
        let local = [f64::from(m[3] * s[0]), f64::from(m[4] * s[1]), f64::from(m[5] * s[2])];
        let dir = placed.turn(local).map(|v| v as f32);
        let body_v = Self::body_velocity(frame, centre);
        let velocity = [dir[0] * class.muzzle_speed + body_v[0], dir[1] * class.muzzle_speed + body_v[1], dir[2] * class.muzzle_speed + body_v[2]];
        let along = if body_v[0] * body_v[0] + body_v[1] * body_v[1] + body_v[2] * body_v[2] > 0.0 { projectile::normalized(body_v) } else { body_v };
        let ahead = f64::from(dir[1] * along[1] + dir[0] * along[0] + dir[2] * along[2]);
        w.heat += class.heat;
        let mut fuse = 0.0f32;
        let kind = w.state.ammo_damage;
        if (w.weapon_class >= 3 && kind == 1) || kind == 2 {
            fuse = around.numbers.get(w.places[2] as usize).copied().unwrap_or(0.0);
            if fuse > 0.0 {
                w.state.rng = lcg(w.state.rng);
                fuse = (((unit(w.state.rng) * 0.02) - 0.0099999998) + fuse).max(0.016666668);
            }
        }
        let position = [0, 1, 2].map(|k| f64::from(body_v[k] / 60.0) * ahead + muzzle[k]);
        self.fired.push(Fired::Projectile { ammo: class.ammo, kind: kind as u32, position, velocity, direction: dir, fuse, scripted: false });
        let recoil = crate::constants::get().recoil(w.weapon_class);
        let force = velocity.map(|v| (-v * recoil) * w.recoil);
        if force != [0.0; 3] {
            self.fired.push(Fired::Push { body: w.body, force, at: muzzle, wake: true });
        }
    }

    /// `sub_14033DBF0`: the breech opens after a shot; the host throws
    /// out the casing of a round still loaded.
    fn eject(&mut self, i: usize, around: &mut Around<'_>, _centre: [f32; 3]) {
        let w = &self.list[i];
        if around.host && w.state.ammo_loaded != 0 {
            if let Some(frame) = around.frame {
                let placed = self.placed(i, frame);
                let s = self.signs(i);
                let w = &self.list[i];
                let at = placed.point([0, 1, 2].map(|k| f64::from(s[k] * w.cart_position[k])));
                let velocity = placed.turn([0, 1, 2].map(|k| f64::from(s[k] * w.cart_velocity[k]))).map(|v| v as f32);
                let mut columns = placed.columns;
                // A gun mirrored along y turns its casing half round z.
                if s[1] < 0.0 {
                    columns[0] = columns[0].map(|v| -v);
                    columns[1] = columns[1].map(|v| -v);
                }
                self.fired.push(Fired::Casing { body: w.body, ammo: class_of(w.weapon_class).ammo, transform: [columns[0], columns[1], columns[2], at], velocity });
            }
        }
        let w = &mut self.list[i];
        w.state.ammo_loaded = 0;
        w.state.is_detonated = false;
    }

    /// The overheating and cooling at `LABEL_213`.
    fn cool(&mut self, i: usize) {
        let w = &mut self.list[i];
        if !w.overheated && w.heat >= 1.0 {
            w.overheated = true;
        }
        if w.overheated && w.heat < 0.25 {
            w.overheated = false;
        }
        let mut h = w.heat - 0.0020000001;
        if h < 0.001 {
            h = 0.0;
        }
        w.heat = h.max(0.0).min(1.0);
    }

    /// Weapon type 6, the rocket launcher (0x14033A1A9..0x14033AE6B).
    fn tick_launcher(&mut self, i: usize, around: &mut Around<'_>, trigger: bool, centre: [f32; 3]) {
        let w = &mut self.list[i];
        w.state.reload_counter = w.state.reload_counter.saturating_sub(1);
        if around.damage > DAMAGE_FLOOR {
            return;
        }
        w.capped = self.shots[7] != 0;
        let ready = w.state.reload_counter == 0 && w.state.ammo_loaded != 0 && !w.state.is_detonated;
        set_bool(around.bools, w.places[3], ready);
        let passthrough = if w.state.ammo_loaded != 0 || w.state.reload_counter != 0 { false } else { trigger };
        set_bool(around.bools, w.places[4], passthrough);
        if !trigger || around.ceasefire || !around.dlc {
            return;
        }
        if around.infinite_ammo {
            w.state.ammo_loaded = w.state.ammo_loaded.max(1);
        }
        if w.state.reload_counter != 0 || !ready || w.capped {
            return;
        }
        self.shots[7] += 1;
        let Some(frame) = around.frame else { return };
        let placed = self.placed(i, frame);
        let s = self.signs(i);
        let w = &mut self.list[i];
        let muzzle = placed.point([f64::from(s[0] * 0.0), f64::from(s[1] * w.muzzle), f64::from(s[2] * 0.0)]);
        let first = lcg(w.state.rng);
        let second = lcg(first);
        w.state.rng = second;
        let m = euler(unit(second) * 0.029999999 - 0.015, 0.0, unit(first) * 0.029999999 - 0.015);
        let dir = placed.turn([f64::from(m[3] * s[0]), f64::from(m[4] * s[1]), f64::from(m[5] * s[2])]).map(|v| v as f32);
        let body_v = Self::body_velocity(frame, centre);
        let velocity = [dir[0] * 50.0 + body_v[0], dir[1] * 50.0 + body_v[1], dir[2] * 50.0 + body_v[2]];
        let along = projectile::normalized(body_v);
        let ahead = f64::from(dir[0] * along[0] + along[1] * dir[1] + along[2] * dir[2]);
        let position = [0, 1, 2].map(|k| muzzle[k] + f64::from(body_v[k] / 60.0) * ahead);
        let (ammo, reload) = if w.weapon_class == 3 { (11, 60) } else { (10, 40) };
        self.fired.push(Fired::Projectile { ammo, kind: w.state.ammo_damage as u32, position, velocity, direction: dir, fuse: 0.0, scripted: false });
        w.state.reload_counter = reload;
        let recoil = crate::constants::get().recoil_rocket_launcher;
        let force = velocity.map(|v| (recoil * -v) * w.recoil);
        if force != [0.0; 3] {
            self.fired.push(Fired::Push { body: w.body, force, at: muzzle, wake: true });
        }
        if !around.infinite_ammo {
            w.state.ammo_loaded = w.state.ammo_loaded.wrapping_sub(1);
        }
    }

    /// Weapon type 3, a belt part (0x14033A0EB..0x14033BB8D).
    fn tick_belt(&mut self, i: usize, around: &mut Around<'_>, trigger: &mut bool) {
        let w = &mut self.list[i];
        if w.state.ammo_shift_counter > 0 {
            w.state.ammo_shift_counter -= 1;
        }
        if w.state.ammo_shift_counter == 0 {
            w.state.ammo_shift_offset = [0.0; 3];
        }
        if w.belt_type == 1 {
            if *trigger && consume(around.power, w.electric, 0.049999997) < 0.0099999998 {
                *trigger = false;
            }
            if *trigger && self.list[i].state.ammo_shift_counter == 0 {
                self.push(i, None, around);
            }
        }
        let w = &self.list[i];
        if w.belt_type == 2 {
            set_bool(around.bools, w.places[4], w.peer.is_some());
        }
        set_bool(around.bools, w.places[3], w.state.ammo_loaded != 0);
    }

    /// `sub_14033E030`: whether a junction lets rounds through the coupling
    /// of this name: switched on, not `b1`; off, not `b2`.
    fn lets_through(&self, i: usize, name: &str, around: &Around<'_>) -> bool {
        let w = &self.list[i];
        if w.belt_type != 3 {
            return true;
        }
        let switch = around.bools.get(w.places[0] as usize).copied().unwrap_or(false);
        !(if switch { name == "b1" } else { name == "b2" })
    }

    /// The first joined weapon a coupling of `i` leads to, as the feed's
    /// walks take them: `own_not` and `their_not` the genders left out.
    fn next(&self, i: usize, from: Option<usize>, own_not: u32, their_not: Option<u32>, around: &Around<'_>) -> Option<usize> {
        for port in &self.list[i].ports {
            let Some((other, ref name, gender)) = port.joined else { continue };
            let other = other as usize;
            if port.gender == own_not || their_not == Some(gender) || Some(other) == from {
                continue;
            }
            if self.lets_through(i, &port.name, around) && self.lets_through(other, name, around) {
                return Some(other);
            }
        }
        None
    }

    /// `sub_14033E0C0`: `i` takes a round from what feeds it.
    fn pull(&mut self, i: usize, from: Option<usize>, around: &mut Around<'_>) -> bool {
        if self.list[i].pulling {
            return false;
        }
        self.list[i].pulling = true;
        let mut done = false;
        if let Some(other) = self.next(i, from, 1, Some(2), around) {
            done = self.transfer(i, other, around);
        }
        if let Some(peer) = self.list[i].peer.filter(|p| *p != FOREIGN).map(|p| p as usize) {
            if Some(peer) != from {
                return self.transfer(i, peer, around);
            }
        }
        done
    }

    /// `sub_14033E5E0`: a loader moves its rounds along: the part at the
    /// head of the line takes first, back to the loader.
    fn push(&mut self, i: usize, from: Option<usize>, around: &mut Around<'_>) -> bool {
        if self.list[i].pushing {
            return false;
        }
        let w = &self.list[i];
        let can = matches!(w.weapon_type, 3 | 5) || (w.weapon_type == 2 && w.weapon_class >= 4 && w.state.breech_open && w.state.breech_open_target);
        if !can {
            return false;
        }
        self.list[i].pushing = true;
        let mut done = false;
        if let Some(other) = self.next(i, from, 2, None, around) {
            done = self.push(other, Some(i), around);
        }
        if let Some(peer) = self.list[i].peer.filter(|p| *p != FOREIGN).map(|p| p as usize) {
            if Some(peer) != from {
                done |= self.push(peer, Some(i), around);
            }
        }
        if !done {
            return self.pull(i, None, around);
        }
        done
    }

    /// `sub_14033E2B0`: `me` takes one round from `src`, which then takes
    /// one from behind.
    fn transfer(&mut self, me: usize, src: usize, around: &mut Around<'_>) -> bool {
        let mut done = false;
        let sum = |w: &Weapon| w.state.ammo_storage.iter().fold(0u32, |a, b| a.wrapping_add(*b));
        if self.list[me].weapon_type == 5 {
            let s = &self.list[src];
            let src_count = if s.weapon_type == 5 { sum(s) } else { s.state.ammo_loaded };
            if src_count != 0 && self.list[me].property_ammo_type != s.state.ammo_type {
                return false;
            }
            let m = &self.list[me];
            let cap = match m.property_ammo_type {
                8 => m.capacity >> 1,
                9 => m.capacity / 5,
                _ => m.capacity,
            };
            if sum(m) < cap {
                if self.list[src].weapon_type == 5 && sum(&self.list[src]) != 0 {
                    if let Some(k) = self.list[src].state.ammo_storage.iter().position(|n| *n != 0) {
                        self.list[src].state.ammo_storage[k] -= 1;
                        let store = &mut self.list[me].state.ammo_storage[k];
                        *store = store.wrapping_add(1);
                        done = true;
                    }
                } else if self.list[src].state.ammo_loaded != 0 {
                    let k = self.list[src].state.ammo_damage;
                    if let Some(slot) = self.list[me].state.ammo_storage.get_mut(k as usize) {
                        *slot = slot.wrapping_add(1);
                    }
                    self.list[src].state.ammo_loaded = 0;
                    done = true;
                }
            }
            return self.pull(src, Some(me), around) | done;
        }
        let m = &self.list[me];
        if m.state.ammo_loaded == 0 && m.state.reload_counter == 0 && m.state.ammo_shift_counter == 0 {
            let me_type = m.weapon_type;
            if self.list[src].weapon_type == 5 && sum(&self.list[src]) != 0 {
                if me_type != 2 || self.list[me].state.ammo_type == self.list[src].state.ammo_type {
                    let Some(k) = self.list[src].state.ammo_storage.iter().position(|n| *n != 0) else {
                        return self.pull(src, Some(me), around) | done;
                    };
                    if me_type != 2 || !around.infinite_ammo {
                        self.list[src].state.ammo_storage[k] -= 1;
                    }
                    let ammo_type = self.list[src].state.ammo_type;
                    let w = &mut self.list[me];
                    w.state.ammo_loaded = 1;
                    w.state.ammo_type = ammo_type;
                    w.state.ammo_damage = k as i32;
                    done = true;
                    return self.pull(src, Some(me), around) | done;
                }
                return false;
            }
            let s = &self.list[src];
            if s.state.reload_counter == 0 && s.state.ammo_shift_counter == 0 {
                if me_type == 2 && s.state.ammo_loaded != 0 && self.list[me].state.ammo_type != s.state.ammo_type {
                    return false;
                }
                let (loaded, ammo_type, ammo_damage) = (s.state.ammo_loaded, s.state.ammo_type, s.state.ammo_damage);
                let w = &mut self.list[me];
                w.state.ammo_loaded = loaded;
                if loaded != 0 {
                    w.state.ammo_type = ammo_type;
                    w.state.ammo_damage = ammo_damage;
                }
                if me_type != 2 || !around.infinite_ammo {
                    self.list[src].state.ammo_loaded = 0;
                }
                let w = &mut self.list[me];
                if w.state.ammo_loaded != 0 {
                    w.state.ammo_shift_counter = match w.weapon_class {
                        4 => 30,
                        5 => 90,
                        6 => 240,
                        _ if w.state.ammo_type == 9 => 6,
                        _ => 0,
                    };
                }
                done = true;
            }
        }
        self.pull(src, Some(me), around) | done
    }

    /// `sub_14033CBF0`, host: what the rounds weigh pushes down on the
    /// body, less with height, none without gravity [I: `byte_140ABF4E8`,
    /// not set here]; at most 100 m/s^2 of the vehicle's mass.
    fn weigh(&mut self, i: usize, around: &mut Around<'_>, centre: [f32; 3]) {
        let w = &self.list[i];
        let rounds = match w.weapon_type {
            6 => w.state.ammo_loaded,
            5 => w.state.ammo_storage.iter().fold(0u32, |a, b| a.wrapping_add(*b)),
            3 if w.state.ammo_loaded != 0 && (w.weapon_class as i32) >= 4 => w.state.ammo_loaded,
            _ => return,
        };
        if rounds == 0 {
            return;
        }
        let Some(frame) = around.frame else { return };
        let weight = if w.weapon_type == 6 { rounds as f32 * -10.0 } else { -class_of(w.weapon_class).round_mass * rounds as f32 };
        let rel = frame.turn([0, 1, 2].map(|k| w.voxel[k] as f32 * 0.25 - centre[k]));
        let com = Self::body_centre(frame, centre);
        let y = f64::from(rel[1]) + com[1];
        let falloff = (1.0 - (y / 40000.0) as f32).max(0.0).min(1.0);
        let mut force = [0.0, weight * falloff, 0.0];
        // `sub_1400F82C0`: |F / M| at most 100.
        if frame.mass > 0.0 {
            let a = force.map(|f| f / frame.mass);
            if a[0] * a[0] + a[1] * a[1] + a[2] * a[2] > 100.0 * 100.0 {
                force = projectile::normalized(a).map(|v| v * 100.0 * frame.mass);
            }
        }
        let at = [0, 1, 2].map(|k| com[k] + f64::from(rel[k]));
        self.fired.push(Fired::Push { body: w.body, force, at, wake: false });
    }

    /// The host's drum cook-off (0x14033C206..0x14033C3F4): a drum damaged
    /// past 10 is told (event 165), then fires its rounds off one burst
    /// at a time, and at the end goes off.
    fn cook_off(&mut self, i: usize, around: &mut Around<'_>, centre: [f32; 3]) {
        let w = &mut self.list[i];
        if !w.cooking {
            if w.weapon_type != 5 || around.damage <= DRUM_COOK_OFF || w.state.is_detonated {
                return;
            }
            w.cooking = true;
            let mut cap = w.capacity;
            match w.property_ammo_type {
                8 => cap >>= 1,
                9 => cap /= 5,
                _ => {}
            }
            w.bursts = ((cap / 10) as i32).max(12).min(50);
            w.burst_wait = 0;
            self.fired.push(Fired::Detonate { body: w.body, voxel: w.voxel });
        }
        let w = &mut self.list[i];
        w.burst_wait -= 1;
        if w.bursts > 0 {
            if w.burst_wait > 0 {
                return;
            }
            let count = if w.weapon_type == 5 { w.state.ammo_storage.iter().fold(0u32, |a, b| a.wrapping_add(*b)) } else { w.state.ammo_loaded };
            // A count of -1, which money below 0 buys, is a division by 0 in
            // the original (`idiv` at 0x140390705), whose server ends there;
            // here nothing flies off.
            if count != 0 && count as i16 != -1 {
                w.state.rng = lcg(w.state.rng);
                let mut left = ((w.state.rng >> 16) & 0x7FFF) as i32 % ((count as i16 as i32) + 1);
                for slot in 0..5 {
                    let n = self.list[i].state.ammo_storage[slot];
                    if n == 0 {
                        continue;
                    }
                    left = left.wrapping_sub(n as i32);
                    if left > 0 {
                        continue;
                    }
                    self.list[i].state.ammo_storage[slot] = n - 1;
                    if !around.host {
                        continue;
                    }
                    let Some(frame) = around.frame else { continue };
                    let w = &mut self.list[i];
                    let a = lcg(w.state.rng);
                    let b = lcg(a);
                    let c = lcg(b);
                    w.state.rng = c;
                    let tau = 6.2831855f32;
                    let pi = 3.1415927f32;
                    let m = euler(unit(c) * tau - pi, unit(b) * tau - pi, unit(a) * tau - pi);
                    let d = [m[3], m[4], m[5]];
                    let rel = frame.turn([0, 1, 2].map(|k| w.voxel[k] as f32 * 0.25 - centre[k]));
                    let com = Self::body_centre(frame, centre);
                    let position = [0, 1, 2].map(|k| com[k] + f64::from(rel[k]));
                    self.fired.push(Fired::Burst { ammo: w.state.ammo_type as u32, kind: slot as u32, position, velocity: d.map(|v| v * 500.0), direction: d });
                }
            }
            let w = &mut self.list[i];
            w.state.rng = lcg(w.state.rng);
            let mut wait = ((((w.state.rng >> 16) & 0x7FFF) as i32) % 9 + 2) as i16 as i32;
            match class_of(w.weapon_class).ammo {
                8 => wait *= 2,
                9 => wait *= 5,
                _ => {}
            }
            w.burst_wait = wait;
            w.bursts -= 1;
            if w.bursts > 0 {
                return;
            }
        }
        self.detonate(i, around, centre);
        self.list[i].state.is_detonated = true;
    }
}

/// `sub_14033DB60`: the breech is told to open or close; closing an empty
/// one with infinite ammunition loads a round. It takes the class's
/// reload time either way.
fn load(w: &mut Weapon, open: bool, infinite_ammo: bool) {
    if w.state.reload_counter != 0 || w.state.ammo_shift_counter != 0 || w.state.breech_open == open {
        return;
    }
    if w.state.breech_open && !open && w.state.ammo_loaded == 0 && infinite_ammo {
        w.state.ammo_loaded = 1;
    }
    w.state.breech_open_target = open;
    w.state.reload_counter = class_of(w.weapon_class).reload;
}

/// `sub_140203BB0` on the weapon's electric slot: the share of what it
/// asked for that it got.
fn consume(power: &mut Grid, slot: u32, amount: f32) -> f32 {
    power.consume(slot, amount)
}

fn set_bool(bools: &mut [bool], at: u32, value: bool) {
    if let Some(v) = bools.get_mut(at as usize) {
        *v = value;
    }
}

fn set_number(numbers: &mut [f32], at: u32, value: f32) {
    if let Some(v) = numbers.get_mut(at as usize) {
        *v = value;
    }
}

impl Weapon {
    /// What it has loaded (`+1000`, `ammo_type`).
    pub(super) fn loaded_type(&self) -> i32 {
        self.state.ammo_type
    }

    fn read_state(&mut self, state: &[u8]) {
        let Some(fields) = classes::state_fields(CLASS_WEAPON) else { return };
        let expected = 4 + fields.iter().map(|field| field.kind.size()).sum::<usize>();
        if state.len() < expected {
            return;
        }

        let mut at = 4;
        let mut storage = 0;
        for field in fields {
            match field.name {
                "reload_counter" => self.state.reload_counter = u32_at(state, at),
                "breech_open" => self.state.breech_open = state[at] != 0,
                "breech_open_target" => self.state.breech_open_target = state[at] != 0,
                "ammo_shift_counter" => self.state.ammo_shift_counter = u32_at(state, at),
                "ammo_type" => self.state.ammo_type = i32_at(state, at),
                "ammo_damage" => self.state.ammo_damage = i32_at(state, at),
                "ammo_loaded" => self.state.ammo_loaded = u32_at(state, at),
                "ammo_storage" if storage < self.state.ammo_storage.len() => {
                    self.state.ammo_storage[storage] = u32_at(state, at);
                    storage += 1;
                }
                "ammo_shift_offset" => {
                    for (i, value) in self.state.ammo_shift_offset.iter_mut().enumerate() {
                        *value = f32_at(state, at + 4 * i);
                    }
                }
                "is_detonated" => self.state.is_detonated = state[at] != 0,
                "rng" => self.state.rng = u32_at(state, at),
                _ => {}
            }
            at += field.kind.size();
        }
        self.state.has_state = true;
    }

    fn write_state(&self, state: &mut [u8], bools: &[bool], numbers: &[f32]) {
        let Some(fields) = classes::state_fields(CLASS_WEAPON) else { return };
        let mut at = 4;
        let mut storage = 0;
        for field in fields {
            if let Some(slot) = field.slot.and_then(|slot| self.places.get(slot)).copied() {
                match field.kind {
                    StateKind::SlotBool => {
                        if let (Some(value), Some(out)) = (bools.get(slot as usize), state.get_mut(at + 4)) {
                            *out = u8::from(*value);
                        }
                    }
                    StateKind::SlotFloat => {
                        if let (Some(value), Some(out)) = (numbers.get(slot as usize), state.get_mut(at + 4..at + 8)) {
                            out.copy_from_slice(&value.to_le_bytes());
                        }
                    }
                    _ => {}
                }
            }

            if self.state.has_state {
                match field.name {
                    "reload_counter" => put_u32(state, at, self.state.reload_counter),
                    "breech_open" => put_bool(state, at, self.state.breech_open),
                    "breech_open_target" => put_bool(state, at, self.state.breech_open_target),
                    "ammo_shift_counter" => put_u32(state, at, self.state.ammo_shift_counter),
                    "ammo_type" => put_u32(state, at, self.state.ammo_type as u32),
                    "ammo_damage" => put_u32(state, at, self.state.ammo_damage as u32),
                    "ammo_loaded" => put_u32(state, at, self.state.ammo_loaded),
                    "ammo_storage" if storage < self.state.ammo_storage.len() => {
                        put_u32(state, at, self.state.ammo_storage[storage]);
                        storage += 1;
                    }
                    "ammo_shift_offset" => {
                        for (i, value) in self.state.ammo_shift_offset.iter().enumerate() {
                            put_f32(state, at + 4 * i, *value);
                        }
                    }
                    "is_detonated" => put_bool(state, at, self.state.is_detonated),
                    "rng" => put_u32(state, at, self.state.rng),
                    _ => {}
                }
            }
            at += field.kind.size();
        }
    }

    /// The values of its slots as a state has them; its own fields are
    /// read before every tick ([`Part::read_state`]).
    fn read_slots(&self, state: &[u8], bools: &mut [bool], numbers: &mut [f32]) {
        let mut at = 4;
        for field in classes::state_fields(CLASS_WEAPON).unwrap_or_default() {
            if let Some(slot) = field.slot.and_then(|slot| self.places.get(slot)).copied().filter(|_| at + field.kind.size() <= state.len()) {
                match field.kind {
                    StateKind::SlotBool => {
                        if let Some(value) = bools.get_mut(slot as usize) {
                            *value = state[at + 4] != 0;
                        }
                    }
                    StateKind::SlotFloat => {
                        if let Some(value) = numbers.get_mut(slot as usize) {
                            *value = f32_at(state, at + 4);
                        }
                    }
                    _ => {}
                }
            }
            at += field.kind.size();
        }
    }
}

fn u32_at(state: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(state[at..at + 4].try_into().expect("class-44 u32 field"))
}

fn i32_at(state: &[u8], at: usize) -> i32 {
    i32::from_le_bytes(state[at..at + 4].try_into().expect("class-44 i32 field"))
}

fn f32_at(state: &[u8], at: usize) -> f32 {
    f32::from_le_bytes(state[at..at + 4].try_into().expect("class-44 f32 field"))
}

fn put_u32(state: &mut [u8], at: usize, value: u32) {
    if let Some(out) = state.get_mut(at..at + 4) {
        out.copy_from_slice(&value.to_le_bytes());
    }
}

fn put_bool(state: &mut [u8], at: usize, value: bool) {
    if let Some(out) = state.get_mut(at) {
        *out = u8::from(value);
    }
}

fn put_f32(state: &mut [u8], at: usize, value: f32) {
    if let Some(out) = state.get_mut(at..at + 4) {
        out.copy_from_slice(&value.to_le_bytes());
    }
}

#[cfg(test)]
mod tests;
