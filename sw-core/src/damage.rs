//! What damages a vehicle's components, and what mends them
//! (`reference/notes/damage_weapons.md`, 1).
//!
//! The original keeps one counter per component, `damage` (`comp+8`), the
//! first field of every class in the state block, and no health per voxel
//! or per definition. The counter only ever changes through the class's
//! setter (vtable +32), which keeps it at 50 at most: `sub_140239AD0`,
//! shared by 62 of the component vtables, does nothing else; seven classes
//! have their own, which also set or clear a flag of the class when the
//! damage goes from or to 0 ([`Setter`]). Three things change it here, as
//! every peer does to its own copy of the vehicle. A kind-1 contact
//! changes only the class-2 blade state, not component damage:
//!
//! * damage in a sphere (event 53 `add_vehicle_damage`, `sub_1403B03C0`):
//!   [`Damage::apply`];
//! * a hard contact (event 52 `add_vehicle_physics_contact` of kind 0,
//!   put on the body's list by `sub_1403B1DC0` and turned into damage by
//!   the body's tick, `sub_1403AF550`): the same sphere, less the
//!   `phys_collision_dampen` of the component at its centre,
//!   [`Damage::contact`];
//! * a repair (request 9, relayed to everybody as event 25,
//!   `sub_1405F46E0` -> `sub_1403B14C0`): [`Damage::repair`] and class-2
//!   blade restoration through [`crate::logic::Logic::repair_damage`];
//! * an already-received event 52 of kind 1 removes the blade sector
//!   selected by its contact point ([`crate::logic::Logic::strike_rotor_blade`]).
//!
//! Each component whose damage changes by a non-zero amount is told to the
//! addons as `onVehicleDamaged(vehicle_id, amount, x, y, z, body_index)`
//! (`sub_1405A3C50` skips 0, `sub_1404C4650`), the voxel being the
//! component's own place (`comp+24`): [`Changed`], in the order the
//! original meets the components (x, then y, then z of the sphere, each
//! from `-R` up to `R - 1`).
//!
//! Positions here are in a body's grid, in metres: the original's
//! body-space position plus the body's offset `body+1824..+1832`, which is
//! where its centre of mass is in its grid; the caller adds that.
//!
//! Not here: the hole faces each sphere records for flooding (`body+544`,
//! no reader of them was traced), the rebuild of the body's shape inside
//! the touched box (`sub_1403B35C0`, `sub_1403B3AF0`), repair particles,
//! and the rotor's separate physics-body rebuild (`comp+836`) after a
//! blade mask change. The floor `comp+12` a repair stops at is 0 from the
//! component's constructor (`sub_140370470`, 0x1403704CB); no writer of it
//! was looked for.

use crate::blueprint::Blueprint;
use crate::definition::Catalog;

/// The most damage a component holds: the setter's bound.
pub const MAX_DAMAGE: u32 = 50;
/// The largest sphere, in voxels (4 m).
pub const MAX_RADIUS_VOXELS: i32 = 16;
/// A repair's sphere: 0.5 m (`sub_1405F46E0`), so 3 voxels.
pub const REPAIR_RADIUS: f32 = 0.5;
/// A steam part of these types (`def+11412`) is set burning by damage
/// when hotter than [`STEAM_BURNS_ABOVE`] (`sub_14031F270`).
pub const STEAM_BURNING_TYPES: [u32; 3] = [4, 11, 12];
pub const STEAM_BURNS_ABOVE: f32 = 150.0;

/// What a component's damage setter (its vtable +32) does besides keeping
/// the damage at 50 at most. `new` is the value it is given, before that
/// bound, `old` the damage it had; the two bytes are the class's flag and
/// the byte after it, which some setters clear with it as a word.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Setter {
    /// `sub_140239AD0`: nothing more.
    #[default]
    Plain,
    /// Class 5 engine (`sub_14025F670`, byte +1481; +1482 is its state's
    /// `fire`), 54 nuclear (`sub_140330420`, +1104), 52 modular engine
    /// (`sub_14035BD40`, +1700; +1701 is `fire`): damaged from 0, the flag
    /// is set; damage 0 clears the flag and the next byte.
    Latch,
    /// Class 31 electric (`sub_1403143E0`, +687): damaged from 0, set when
    /// `electric_type` (`def+5104`) is 2, a battery; damage 0 clears it.
    Electric { battery: bool },
    /// Class 34 jet engine (`sub_140264420`): damage 0 clears +1241, its
    /// state's `fire`.
    Jet,
    /// Class 53 steam (`sub_14031F270`), of a type of
    /// [`STEAM_BURNING_TYPES`]: damage other than 0 sets +1968 when the
    /// part is hotter than 150 (+1880); damage 0 clears +1968 and +1969,
    /// its state's `fire`.
    Steam,
    /// Class 48 rope hook (`sub_1402C8E10`, +4744): set by damage that
    /// does not fall and is not 0, cleared by damage that falls.
    RopeHook,
}

impl Setter {
    /// The setter of a component of a definition.
    pub fn of(definition: &crate::definition::ComponentDefinition) -> Setter {
        match definition.class {
            5 | 52 | 54 => Setter::Latch,
            31 => Setter::Electric { battery: definition.drive.electric_type == 2 },
            34 => Setter::Jet,
            53 if STEAM_BURNING_TYPES.contains(&definition.steam_component_type) => Setter::Steam,
            48 => Setter::RopeHook,
            _ => Setter::Plain,
        }
    }

    /// The flags after the damage `old` was set to `new`; `heat` is the
    /// part's temperature (a steam part's +1880).
    pub fn flags(self, old: u32, new: u32, heat: f32, mut flags: [u8; 2]) -> [u8; 2] {
        match self {
            Setter::Plain => {}
            Setter::Latch => {
                if new == 0 {
                    flags = [0, 0];
                } else if old == 0 {
                    flags[0] = 1;
                }
            }
            Setter::Electric { battery } => {
                if new == 0 {
                    flags[0] = 0;
                } else if old == 0 && battery {
                    flags[0] = 1;
                }
            }
            Setter::Jet => {
                if new == 0 {
                    flags[0] = 0;
                }
            }
            Setter::Steam => {
                if new == 0 {
                    flags = [0, 0];
                } else if heat > STEAM_BURNS_ABOVE {
                    flags[0] = 1;
                }
            }
            Setter::RopeHook => {
                if new < old {
                    flags[0] = 0;
                } else if new != 0 {
                    flags[0] = 1;
                }
            }
        }
        flags
    }
}
/// A contact of this kind damages (what the server sends).
pub const CONTACT_DAMAGES: u32 = 0;
/// A contact of this kind strikes a blade off a rotor; every other kind
/// damages (`sub_1403AF550`, `*rec == 1` at 0x1403AF7F1).
pub const CONTACT_STRIKES_BLADE: u32 = 1;

/// `cvttss2si` / `cvttsd2si`: toward zero, and `i32::MIN` for what does
/// not fit or is no number.
fn truncated(x: f64) -> i32 {
    if x > -2_147_483_649.0 && x < 2_147_483_648.0 {
        x as i32
    } else {
        i32::MIN
    }
}

/// The voxel a coordinate of a body's grid (metres) is in, as
/// `sub_1403B03C0` rounds it: to the nearest quarter metre, then to the
/// voxel.
pub fn voxel_of(at: f32) -> i32 {
    let snapped = (f64::from(at) * 4.0 + 0.5).floor() * 0.25;
    truncated((snapped * 4.0 + 0.5).floor())
}

/// The voxel of a position in a body's grid.
pub fn voxel(at: [f32; 3]) -> [i32; 3] {
    at.map(voxel_of)
}

/// A sphere's half width in voxels for a radius in metres: written
/// `1 - (int)(radius * -4.0)`, then kept within 0 and 16.
pub fn radius_voxels(radius: f32) -> i32 {
    1i32.wrapping_sub(truncated(f64::from(radius * -4.0))).clamp(0, MAX_RADIUS_VOXELS)
}

/// The depth of an amount: `4 * (int)(amount / 2000)`.
pub fn depth(amount: f32) -> i32 {
    truncated(f64::from(amount / 2000.0)).wrapping_mul(4)
}

/// What a component gets whose nearest voxel is `d2` (a square, in
/// voxels) from the centre: `(depth - dist) / 3 + 1`, C's division, at
/// least 0, `dist = floorf(sqrtf(d2) + 0.5)`.
pub fn increment(depth: i32, d2: i32) -> u32 {
    let dist = truncated(f64::from(((d2 as f32).sqrt() + 0.5).floor()));
    (depth.wrapping_sub(dist) / 3 + 1).max(0) as u32
}

/// The radius the original's callers give with an amount:
/// `min(amount / 2000, 4)`.
pub fn radius_of(amount: f32) -> f32 {
    (amount / 2000.0).min(4.0)
}

/// A component whose damage changed, for `onVehicleDamaged`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Changed {
    pub body: u32,
    /// Its place among its body's components.
    pub component: u32,
    /// Its place in its body's grid (`comp+24`).
    pub voxel: [i32; 3],
    /// What the callback is given: the increase, at most 50, or the
    /// decrease of a repair, below 0.
    pub amount: i32,
}

/// A voxel as one number that sorts fast.
fn key([x, y, z]: [i32; 3]) -> u64 {
    let part = |v: i32| (i64::from(v) + (1 << 20)) as u64 & 0x1F_FFFF;
    part(x) << 42 | part(y) << 21 | part(z)
}

/// One body of a vehicle, for damage.
#[derive(Debug, Clone, PartialEq, Default)]
struct Body {
    /// Its voxels by [`key`], sorted, each with its component.
    voxels: Vec<(u64, u32)>,
    /// For each component, in the body's order: its damage, its place,
    /// its `phys_collision_dampen`, its setter, the flags its setter keeps
    /// and its temperature as a steam part's setter reads it.
    damage: Vec<u32>,
    places: Vec<[i32; 3]>,
    dampen: Vec<f32>,
    setters: Vec<Setter>,
    flags: Vec<[u8; 2]>,
    heat: Vec<f32>,
    /// Each component's mass (its vt+664) and its definition's voxel
    /// count (`def+184`): what an armour-piercing round loses in it.
    mass: Vec<(f32, u32)>,
}

impl Body {
    fn at(&self, voxel: [i32; 3]) -> Option<u32> {
        self.voxels.binary_search_by_key(&key(voxel), |(k, _)| *k).ok().map(|i| self.voxels[i].1)
    }

    /// The setter (vtable +32) of component `c` given `new`: whether the
    /// damage changed.
    fn store(&mut self, c: usize, new: u32) -> bool {
        let old = self.damage[c];
        self.flags[c] = self.setters[c].flags(old, new, self.heat[c], self.flags[c]);
        let now = new.min(MAX_DAMAGE);
        self.damage[c] = now;
        now != old
    }
}

/// The damage of one vehicle's components.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Damage {
    bodies: Vec<Body>,
    /// Some component's damage changed since [`Damage::take_changed`].
    changed: bool,
    /// Room for a sphere's work: the components met, in the order met,
    /// with the square of the distance of the nearest voxel of each.
    met: Vec<(u32, i32)>,
    seen: Seen,
}

/// Room for [`Damage::gather`]: for each component of a body, its place in
/// `met` plus one, 0 when not met. All 0 between spheres; it makes no
/// difference to what a damage is.
#[derive(Debug, Clone, Default)]
struct Seen(Vec<u32>);

impl PartialEq for Seen {
    fn eq(&self, _: &Seen) -> bool {
        true
    }
}

impl Damage {
    /// A vehicle as built, nothing damaged. Every voxel of the
    /// definition of every component is its component's, whatever its
    /// flags, in the body's order (`sub_1403BEDE0`): a component with a
    /// voxel another has already is given none of its voxels (the original
    /// takes back what it entered and leaves the component out of the
    /// body, `sub_1403BA8B0`).
    pub fn of(plan: &Blueprint, catalog: &mut Catalog) -> Damage {
        let mut damage = Damage::default();
        let mut taken = crate::hash::HashSet::default();
        let mut mine = Vec::new();
        for body in &plan.bodies {
            let mut b = Body::default();
            taken.clear();
            for (c, component) in body.components.iter().enumerate() {
                b.damage.push(0);
                b.places.push(component.position);
                b.flags.push([0; 2]);
                b.heat.push(0.0);
                let Ok(definition) = catalog.get(&component.definition) else {
                    b.mass.push((0.0, 0));
                    b.dampen.push(0.0);
                    b.setters.push(Setter::Plain);
                    continue;
                };
                b.dampen.push(definition.collision_dampen);
                b.mass.push((definition.mass, definition.voxels.len() as u32));
                b.setters.push(Setter::of(&definition));
                mine.clear();
                mine.extend(definition.voxels.iter().map(|v| key(component.place(v.position))));
                if mine.iter().any(|k| taken.contains(k)) {
                    continue;
                }
                taken.extend(mine.iter().copied());
                b.voxels.extend(mine.iter().map(|k| (*k, c as u32)));
            }
            b.voxels.sort_by_key(|&(k, c)| (k, c));
            b.voxels.dedup_by_key(|(k, _)| *k);
            damage.bodies.push(b);
        }
        damage
    }

    /// A component's mass and its definition's voxel count.
    pub fn mass(&self, body: u32, component: u32) -> Option<(f32, u32)> {
        self.bodies.get(body as usize)?.mass.get(component as usize).copied()
    }

    /// The damage of a component.
    pub fn value(&self, body: u32, component: u32) -> u32 {
        self.bodies.get(body as usize).and_then(|b| b.damage.get(component as usize)).copied().unwrap_or(0)
    }

    /// Sets a component's damage through its setter (at most 50): as a
    /// part's own tick sets it, or as it was kept.
    pub fn set(&mut self, body: u32, component: u32, value: u32) {
        if let Some(b) = self.bodies.get_mut(body as usize) {
            if (component as usize) < b.damage.len() {
                self.changed |= b.store(component as usize, value);
            }
        }
    }

    /// The two flag bytes a component's setter keeps ([`Setter`]).
    pub fn flags(&self, body: u32, component: u32) -> [u8; 2] {
        self.bodies.get(body as usize).and_then(|b| b.flags.get(component as usize)).copied().unwrap_or([0; 2])
    }

    /// Sets a flag byte as the class's own tick does (an engine's `fire`,
    /// +1482, is the second).
    pub fn set_flag(&mut self, body: u32, component: u32, which: usize, on: bool) {
        if let Some(f) = self.bodies.get_mut(body as usize).and_then(|b| b.flags.get_mut(component as usize)) {
            f[which & 1] = u8::from(on);
        }
    }

    /// The temperature of a steam part, which its setter reads.
    pub fn set_heat(&mut self, body: u32, component: u32, heat: f32) {
        if let Some(h) = self.bodies.get_mut(body as usize).and_then(|b| b.heat.get_mut(component as usize)) {
            *h = heat;
        }
    }

    /// Whether any component's damage changed since this was last asked.
    pub fn take_changed(&mut self) -> bool {
        std::mem::take(&mut self.changed)
    }

    /// Whether any component is damaged.
    pub fn any(&self) -> bool {
        self.bodies.iter().any(|b| b.damage.iter().any(|d| *d != 0))
    }

    /// Every component's damage: body, component, damage.
    pub fn values(&self) -> impl Iterator<Item = (u32, u32, u32)> + '_ {
        self.bodies.iter().enumerate().flat_map(|(b, body)| body.damage.iter().enumerate().map(move |(c, d)| (b as u32, c as u32, *d)))
    }

    /// The component of `body` that has the voxel `voxel`.
    pub fn component_at(&self, body: u32, voxel: [i32; 3]) -> Option<u32> {
        self.bodies.get(body as usize)?.at(voxel)
    }

    /// A component's place in its body's grid.
    pub fn place(&self, body: u32, component: u32) -> Option<[i32; 3]> {
        self.bodies.get(body as usize)?.places.get(component as usize).copied()
    }

    /// Every component with a voxel in the sphere of `r` voxels about
    /// `centre`, once, in the order met, with the square of its nearest
    /// voxel's distance, into `self.met`.
    ///
    /// The same walk as the original's, x, then y, then z, faster: away
    /// from the edges of [`key`]'s range the voxels of one x and y are one
    /// run of keys, found once and walked; a component met is found again
    /// by `seen`, not by a search of `met`. A sphere of 16 voxels in a
    /// body of thousands of components took most of a millisecond, and a
    /// blast of thousands of warheads makes tens of thousands of them.
    fn gather(&mut self, body: u32, centre: [i32; 3], r: i32) {
        self.met.clear();
        let Some(b) = self.bodies.get(body as usize) else { return };
        if b.voxels.is_empty() {
            return;
        }
        let (met, seen) = (&mut self.met, &mut self.seen.0);
        if seen.len() < b.damage.len() {
            seen.resize(b.damage.len(), 0);
        }
        let mut note = |c: u32, d2: i32| match seen[c as usize] {
            0 => {
                met.push((c, d2));
                seen[c as usize] = met.len() as u32;
            }
            at => {
                let nearest = &mut met[at as usize - 1].1;
                *nearest = (*nearest).min(d2);
            }
        };
        const SAFE: i32 = 1 << 19;
        if r <= MAX_RADIUS_VOXELS && centre.iter().all(|&v| v > -SAFE && v < SAFE) {
            for dx in -r..r {
                for dy in -r..r {
                    if dx * dx + dy * dy >= r * r {
                        continue;
                    }
                    let row = key([centre[0] + dx, centre[1] + dy, centre[2] - r]);
                    let end = row + 2 * r as u64;
                    let mut at = b.voxels.partition_point(|(k, _)| *k < row);
                    while let Some(&(k, c)) = b.voxels.get(at) {
                        if k >= end {
                            break;
                        }
                        let dz = (k - row) as i32 - r;
                        let d2 = dx * dx + dy * dy + dz * dz;
                        if d2 < r * r {
                            note(c, d2);
                        }
                        at += 1;
                    }
                }
            }
        } else {
            for dx in -r..r {
                for dy in -r..r {
                    for dz in -r..r {
                        let d2 = dx * dx + dy * dy + dz * dz;
                        if d2 >= r * r {
                            continue;
                        }
                        let voxel = [centre[0].wrapping_add(dx), centre[1].wrapping_add(dy), centre[2].wrapping_add(dz)];
                        if let Some(c) = b.at(voxel) {
                            note(c, d2);
                        }
                    }
                }
            }
        }
        for &(c, _) in met.iter() {
            seen[c as usize] = 0;
        }
    }

    /// Event 53 applied (`sub_1403B03C0`): `amount` in a sphere of
    /// `radius` metres about `at` (the body's grid, metres). Each
    /// component met gets `increment(depth(amount), d2)`; those it changed
    /// are added to `out`. Whether any component was met.
    pub fn apply(&mut self, body: u32, at: [f32; 3], amount: f32, radius: f32, out: &mut Vec<Changed>) -> bool {
        self.gather(body, voxel(at), radius_voxels(radius));
        let depth = depth(amount);
        let met = std::mem::take(&mut self.met);
        let Some(b) = self.bodies.get_mut(body as usize) else { return false };
        for &(c, d2) in &met {
            let inc = increment(depth, d2);
            let new = b.damage[c as usize].wrapping_add(inc);
            let stored = b.store(c as usize, new);
            self.changed |= stored;
            // Not the original's (which lists every component given some):
            // only those whose damage changed. One at its most (50) taking
            // more is nothing new, and the list marks the vehicle to be
            // written again and told the addons - a grid grinding on
            // another hit the same full components every tick.
            if inc != 0 && stored {
                out.push(Changed { body, component: c, voxel: b.places[c as usize], amount: inc.min(MAX_DAMAGE) as i32 });
            }
        }
        let any = !met.is_empty();
        self.met = met;
        any
    }

    /// A contact of any kind but 1 turned into damage by the body's tick
    /// (`sub_1403AF550`): the amount less the `phys_collision_dampen` of
    /// the component at the contact's voxel, if there is one; nothing
    /// when that leaves nothing, else the sphere of [`Damage::apply`].
    /// The test is `comiss amount, 0; jbe` (0x1403B0072), which jumps for
    /// no number too: a contact of no number does nothing.
    pub fn contact(&mut self, body: u32, at: [f32; 3], amount: f32, radius: f32, out: &mut Vec<Changed>) {
        let dampen = self.bodies.get(body as usize).and_then(|b| Some(b.dampen[b.at(voxel(at))? as usize])).unwrap_or(0.0);
        let amount = amount - dampen;
        if amount > 0.0 {
            self.apply(body, at, amount, radius, out);
        }
    }

    /// Components met by a repair sphere, in the original's x/y/z walk
    /// order. Blade restoration uses this list even when a component has
    /// no damage to mend (`sub_1403B14C0`).
    pub fn components_to_repair(&mut self, body: u32, voxel: [i32; 3], radius: f32) -> Vec<u32> {
        let Some(found) = self.component_at(body, voxel) else { return Vec::new() };
        let Some(centre) = self.place(body, found) else { return Vec::new() };
        self.gather(body, centre, radius_voxels(radius));
        std::mem::take(&mut self.met).into_iter().map(|(component, _)| component).collect()
    }

    /// Event 25 applied (`sub_1405F46E0`, `sub_1403B14C0` with a radius
    /// of [`REPAIR_RADIUS`]; `server.addDamage` below 0 passes its own):
    /// the component with the voxel `voxel` of `body` is found; every
    /// component within the radius of that one's place that is damaged
    /// loses `amount`, down to 0. Whether a component was there.
    pub fn repair(&mut self, body: u32, voxel: [i32; 3], amount: i32, radius: f32, out: &mut Vec<Changed>) -> bool {
        let Some(found) = self.component_at(body, voxel) else { return false };
        let centre = self.bodies[body as usize].places[found as usize];
        self.gather(body, centre, radius_voxels(radius));
        let met = std::mem::take(&mut self.met);
        let b = &mut self.bodies[body as usize];
        for &(c, _) in &met {
            // `damage > comp+12`, the floor being 0.
            if b.damage[c as usize] > 0 {
                let old = b.damage[c as usize] as i32;
                let new = old.wrapping_sub(amount).max(0);
                b.store(c as usize, new as u32);
                self.changed = true;
                let amount = new.wrapping_sub(old);
                if amount != 0 {
                    out.push(Changed { body, component: c, voxel: b.places[c as usize], amount });
                }
            }
        }
        self.met = met;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{ComponentDefinition, Voxel};

    /// A plate of blocks `n` by 1 by `n` voxels from the origin, one block
    /// a voxel; the block at the origin `soft` (a dampen of 2000) when
    /// asked.
    fn plate(n: i32, soft: bool) -> Damage {
        let mut catalog = Catalog::empty();
        let cell = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: cell.clone(), ..Default::default() });
        catalog.insert("soft", ComponentDefinition { class: 0, mass: 1.0, voxels: cell, collision_dampen: 2000.0, ..Default::default() });
        let mut text = String::from("<vehicle><bodies><body><components>");
        for x in 0..n {
            for z in 0..n {
                let d = if soft && x == 0 && z == 0 { "soft" } else { "01_block" };
                text += &format!(r#"<c d="{d}"><o><vp x="{x}" z="{z}"/></o></c>"#);
            }
        }
        text += "</components></body></bodies></vehicle>";
        Damage::of(&Blueprint::parse(&text).unwrap(), &mut catalog)
    }

    fn at(d: &Damage, x: i32, z: i32) -> u32 {
        d.value(0, d.component_at(0, [x, 0, z]).unwrap())
    }

    #[test]
    fn the_numbers_round_and_cut_as_the_original_does() {
        assert_eq!(voxel([0.124, -0.125, 0.126]), [0, 0, 1]);
        assert_eq!(voxel([-0.126, 1.0, -1.0]), [-1, 4, -4]);
        assert_eq!(voxel_of(f32::NAN), i32::MIN);
        // `1 - (int)(r * -4)`: 0 m is one voxel, 2.5 m eleven, 4 m and
        // more sixteen; no number is none.
        assert_eq!([0.0, 0.2, 0.5, 1.0, 2.5, 4.0, 100.0, -1.0, f32::NAN].map(radius_voxels), [1, 1, 3, 5, 11, 16, 16, 0, 0]);
        // 4 * (int)(amount / 2000); what does not fit is 0 after the
        // multiplication wraps, as no number is.
        assert_eq!([0.0, 1999.0, 2000.0, 10000.0, 1e12, 1e13, f32::NAN].map(depth), [0, 0, 4, 20, 2_000_000_000, 0, 0]);
        // (D - dist) / 3 + 1 toward zero, at least 0.
        assert_eq!([0, 36, 225].map(|d2| increment(20, d2)), [7, 5, 2]);
        assert_eq!([0, 1, 4, 9].map(|d2| increment(0, d2)), [1, 1, 1, 0]);
        assert_eq!(increment(0, 2), 1);
        assert_eq!(radius_of(10000.0), 4.0);
    }

    #[test]
    fn a_sphere_damages_each_component_by_its_nearest_voxel() {
        let mut d = plate(40, false);
        let mut out = Vec::new();
        // 10000 at the middle of the plate: depth 20, 16 voxels.
        assert!(d.apply(0, [5.0, 0.0, 5.0], 10000.0, 4.0, &mut out));
        assert_eq!(at(&d, 20, 20), 7);
        assert_eq!(at(&d, 26, 20), 5);
        assert_eq!(at(&d, 35, 20), 2);
        // |d|^2 < R^2 with d from -16 to 15: 15 either way is in, 16 not.
        assert_eq!((at(&d, 5, 20), at(&d, 4, 20), at(&d, 36, 20)), (2, 0, 0));
        // The first met is the lowest x, then y, then z.
        assert_eq!(out[0].voxel, [5, 0, 15]);
        assert!(out.iter().all(|c| c.amount > 0));
        // The counter stops at 50; the callback is given the increase, at
        // most 50.
        out.clear();
        for _ in 0..10 {
            d.apply(0, [5.0, 0.0, 5.0], 10000.0, 4.0, &mut out);
        }
        assert_eq!(at(&d, 20, 20), 50);
        assert!(d.take_changed());
        // A small hit, 400 within 0.2 m: the voxel hit alone, by 1.
        let mut small = plate(9, false);
        out.clear();
        small.apply(0, [1.0, 0.0, 1.0], 400.0, radius_of(400.0), &mut out);
        assert_eq!(out, [Changed { body: 0, component: small.component_at(0, [4, 0, 4]).unwrap(), voxel: [4, 0, 4], amount: 1 }]);
        // Nothing there: nothing met.
        assert!(!small.apply(0, [50.0, 0.0, 50.0], 400.0, 0.2, &mut out));
    }

    #[test]
    fn a_contact_loses_the_dampen_of_what_it_meets() {
        let mut d = plate(9, true);
        let mut out = Vec::new();
        // 1500 at the soft block is nothing at all.
        d.contact(0, [0.0, 0.0, 0.0], 1500.0, 0.75, &mut out);
        assert!(out.is_empty() && !d.any());
        // 4100 there is 2100: depth 4, so 2 at the voxel hit.
        d.contact(0, [0.0, 0.0, 0.0], 4100.0, 2.05, &mut out);
        assert_eq!(at(&d, 0, 0), 2);
        // Away from it the whole amount counts.
        let mut e = plate(9, true);
        e.contact(0, [1.0, 0.0, 1.0], 2000.0, 1.0, &mut out);
        assert_eq!(at(&e, 4, 4), 2);
    }

    #[test]
    fn a_repair_mends_within_three_voxels_of_the_part_found() {
        let mut d = plate(9, false);
        let mut out = Vec::new();
        d.apply(0, [1.0, 0.0, 1.0], 10000.0, 4.0, &mut out);
        assert_eq!((at(&d, 4, 4), at(&d, 4, 7), at(&d, 4, 8)), (7, 6, 6));
        out.clear();
        assert!(d.repair(0, [4, 0, 4], 5, REPAIR_RADIUS, &mut out));
        // Within 3 voxels (|d|^2 < 9): lowered by 5; at 3: as it was.
        assert_eq!((at(&d, 4, 4), at(&d, 4, 6), at(&d, 4, 7)), (2, 2, 6));
        assert!(out.iter().all(|c| c.amount == -5));
        // Down to 0, told by what it lost.
        out.clear();
        d.repair(0, [4, 0, 4], 100, REPAIR_RADIUS, &mut out);
        assert_eq!(at(&d, 4, 4), 0);
        assert!(out.contains(&Changed { body: 0, component: d.component_at(0, [4, 0, 4]).unwrap(), voxel: [4, 0, 4], amount: -2 }));
        // Undamaged parts are not told; no part there, nothing done.
        out.clear();
        d.repair(0, [4, 0, 4], 100, REPAIR_RADIUS, &mut out);
        assert!(out.is_empty());
        assert!(!d.repair(0, [40, 0, 4], 1, REPAIR_RADIUS, &mut out));
    }

    /// The seven setters of their own (`sub_14025F670` and kin).
    #[test]
    fn the_setters_of_their_own_set_and_clear_their_flags() {
        let latch = Setter::Latch;
        // Damaged from 0: the flag; more damage keeps both bytes; 0 clears
        // both.
        assert_eq!(latch.flags(0, 3, 0.0, [0, 0]), [1, 0]);
        assert_eq!(latch.flags(3, 5, 0.0, [1, 1]), [1, 1]);
        assert_eq!(latch.flags(5, 0, 0.0, [1, 1]), [0, 0]);
        assert_eq!(latch.flags(5, 2, 0.0, [0, 1]), [0, 1]);
        // A battery is flagged, a motor not; 0 clears.
        assert_eq!(Setter::Electric { battery: true }.flags(0, 1, 0.0, [0, 0]), [1, 0]);
        assert_eq!(Setter::Electric { battery: false }.flags(0, 1, 0.0, [0, 0]), [0, 0]);
        assert_eq!(Setter::Electric { battery: true }.flags(1, 0, 0.0, [1, 1]), [0, 1]);
        // A jet's fire only goes out.
        assert_eq!(Setter::Jet.flags(0, 4, 0.0, [0, 0]), [0, 0]);
        assert_eq!(Setter::Jet.flags(4, 0, 0.0, [1, 0]), [0, 0]);
        // A steam part burns when hot.
        assert_eq!(Setter::Steam.flags(0, 1, 150.0, [0, 0]), [0, 0]);
        assert_eq!(Setter::Steam.flags(2, 3, 151.0, [0, 0]), [1, 0]);
        assert_eq!(Setter::Steam.flags(2, 0, 151.0, [1, 1]), [0, 0]);
        // A rope hook: set while damage does not fall, cleared when it does.
        assert_eq!(Setter::RopeHook.flags(2, 2, 0.0, [0, 0]), [1, 0]);
        assert_eq!(Setter::RopeHook.flags(2, 1, 0.0, [1, 0]), [0, 0]);
        assert_eq!(Setter::RopeHook.flags(0, 0, 0.0, [0, 0]), [0, 0]);
        // Through the damage: an engine block hit, then mended to 0.
        let mut catalog = Catalog::empty();
        let cell = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        catalog.insert("engine", ComponentDefinition { class: 5, mass: 1.0, voxels: cell, ..Default::default() });
        let text = r#"<vehicle><bodies><body><components><c d="engine"><o/></c></components></body></bodies></vehicle>"#;
        let mut d = Damage::of(&Blueprint::parse(text).unwrap(), &mut catalog);
        let mut out = Vec::new();
        d.apply(0, [0.0; 3], 400.0, 0.0, &mut out);
        assert_eq!((d.value(0, 0), d.flags(0, 0)), (1, [1, 0]));
        d.set_flag(0, 0, 1, true);
        d.repair(0, [0; 3], 5, REPAIR_RADIUS, &mut out);
        assert_eq!((d.value(0, 0), d.flags(0, 0)), (0, [0, 0]));
    }

    /// A component with a voxel that one before it has is given none.
    #[test]
    fn a_component_that_overlaps_one_before_it_has_no_voxels() {
        let mut catalog = Catalog::empty();
        let one = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        let two = vec![Voxel { position: [0; 3], flags: 1, shape: 0 }, Voxel { position: [1, 0, 0], flags: 0, shape: 0 }];
        catalog.insert("one", ComponentDefinition { class: 0, mass: 1.0, voxels: one, ..Default::default() });
        catalog.insert("two", ComponentDefinition { class: 0, mass: 1.0, voxels: two, ..Default::default() });
        let text = r#"<vehicle><bodies><body><components><c d="one"><o/></c><c d="two"><o/></c><c d="two"><o><vp x="5" y="5" z="5"/></o></c></components></body></bodies></vehicle>"#;
        let plan = Blueprint::parse(text).unwrap();
        let d = Damage::of(&plan, &mut catalog);
        let place = |c: usize, v: [i32; 3]| plan.bodies[0].components[c].place(v);
        assert_eq!(d.component_at(0, place(0, [0; 3])), Some(0));
        assert_eq!(d.component_at(0, place(1, [1, 0, 0])), None);
        // Flags do not matter: the second voxel of the third is its own.
        assert_eq!((d.component_at(0, place(2, [0; 3])), d.component_at(0, place(2, [1, 0, 0]))), (Some(2), Some(2)));
    }
}
