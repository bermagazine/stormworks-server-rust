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
//! A sphere that reaches a compartment also records the hole it makes
//! ([`Breach`]), which water and gas go through from then on
//! ([`crate::logic::flooding`]).
//!
//! Not here: the rebuild of the body's shape inside the touched box
//! (`sub_1403B35C0`, `sub_1403B3AF0`), repair particles, and the rotor's
//! separate physics-body rebuild (`comp+836`) after a blade mask change.
//! The floor `comp+12` a repair stops at is 0 from the component's
//! constructor (`sub_140370470`, 0x1403704CB); no writer of it was looked
//! for.

use std::sync::Arc;

use crate::blueprint::Blueprint;
use crate::definition::Catalog;
use crate::state::Inside;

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
    /// its `phys_collision_dampen`, its setter and the flags its setter
    /// keeps.
    damage: Vec<u32>,
    places: Vec<[i32; 3]>,
    dampen: Vec<f32>,
    setters: Vec<Setter>,
    flags: Vec<[u8; 2]>,
    /// Each component's mass (its vt+664) and its definition's voxel
    /// count (`def+184`): what an armour-piercing round loses in it.
    mass: Vec<(f32, u32)>,
    /// Whether each component is a plain block (class 0, `def+684`): only
    /// those let water through when damaged.
    plain: Vec<bool>,
    /// The cells inside the hull (`body+3904`), and the boxes of the
    /// body's compartments.
    inside: Arc<Inside>,
    rooms: Vec<([i32; 3], [i32; 3])>,
    /// The holes made in it (`body+456`).
    breaches: Vec<Breach>,
    /// Some component's damage went to 0 since the holes were last gone
    /// over.
    mended: bool,
    /// The lowest and the highest cell of its voxels, on each axis.
    span: Option<[[i32; 3]; 2]>,
}

/// A hole that damage made (a record of `body+456`, 0x40 bytes, pushed by
/// `sub_140404210` for each sphere of damage): the box of the voxels with
/// a component in the sphere, and what the damaged blocks in it lie
/// between, in the order the sphere met them. Every two sides exchange
/// water and gas.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Breach {
    pub low: [i32; 3],
    pub high: [i32; 3],
    pub sides: Vec<Shore>,
    /// How many of the original's records it stands for ([`Body::keep`]).
    pub times: u32,
}

/// One side of a [`Breach`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Shore {
    /// The compartment, counted within the body, or -1 for the outside. A
    /// cell of the hull's own blocks is of no compartment, so that it
    /// counts as the outside too: a hit on an inner wall lets the outside
    /// in as well, the original's way.
    pub room: i32,
    /// How many damaged voxels of blocks its cells touch.
    pub count: u32,
    /// The same by component, in order.
    faces: Vec<(u32, u32)>,
}

impl Shore {
    fn add(&mut self, component: u32, count: u32) {
        self.count = self.count.saturating_add(count);
        match self.faces.binary_search_by_key(&component, |(c, _)| *c) {
            Ok(i) => self.faces[i].1 = self.faces[i].1.saturating_add(count),
            Err(i) => self.faces.insert(i, (component, count)),
        }
    }
}

/// Not the original's: of holes between the same rooms a body keeps this
/// many apart. The original works through one for every sphere of damage
/// ever made, and a hull that grinds on a rock makes one a contact without
/// end; here those past this many make the nearest larger.
pub const HOLES_KEPT: usize = 64;

/// Room for the work of [`Damage::record`]: what each cell of the
/// sphere's box is of (a compartment, [`OUTSIDE`] or [`SOLID`]), the voxels
/// in it that let water through with their components, and the rooms those
/// touch. It makes no difference to what a damage is.
#[derive(Debug, Clone, Default)]
struct Sphere {
    cells: Vec<i32>,
    blocks: Vec<([i32; 3], u32)>,
    faces: Vec<(i32, u32)>,
}

impl PartialEq for Sphere {
    fn eq(&self, _: &Sphere) -> bool {
        true
    }
}

/// What a cell of a [`Sphere`] is of when it is of no compartment: the
/// outside, or a component's own.
const OUTSIDE: i32 = -1;
const SOLID: i32 = i32::MIN;

impl Body {
    fn at(&self, voxel: [i32; 3]) -> Option<u32> {
        self.voxels.binary_search_by_key(&key(voxel), |(k, _)| *k).ok().map(|i| self.voxels[i].1)
    }

    /// The setter (vtable +32) of component `c` given `new`: whether the
    /// damage changed, and whether it or a flag did. How hot a steam part
    /// is is not known here: its flag is set as if it were hot, and looked
    /// at again when the part is handed its damage.
    fn store(&mut self, c: usize, new: u32) -> (bool, bool) {
        let old = self.damage[c];
        let flags = self.setters[c].flags(old, new, f32::INFINITY, self.flags[c]);
        let now = new.min(MAX_DAMAGE);
        let marked = std::mem::replace(&mut self.flags[c], flags) != flags;
        self.damage[c] = now;
        self.mended |= now == 0 && old != 0;
        (now != old, now != old || marked)
    }

    /// A new hole. One with the box and the rooms of an older one makes that
    /// larger, and so does one past [`HOLES_KEPT`] the nearest between the
    /// same rooms: what goes through is by the area.
    fn keep(&mut self, hole: Breach) {
        let mut alike = 0;
        let mut nearest: Option<(i32, usize)> = None;
        for (i, old) in self.breaches.iter().enumerate() {
            if old.sides.len() == hole.sides.len() && hole.sides.iter().all(|side| old.sides.iter().any(|o| o.room == side.room)) {
                alike += 1;
                let apart = (0..3).map(|i| (old.low[i] - hole.low[i]).abs() + (old.high[i] - hole.high[i]).abs()).sum();
                if nearest.map_or(true, |(least, _)| apart < least) {
                    nearest = Some((apart, i));
                }
            }
        }
        let Some((_, i)) = nearest.filter(|(apart, _)| *apart == 0 || alike >= HOLES_KEPT) else {
            self.breaches.push(hole);
            return;
        };
        let old = &mut self.breaches[i];
        old.times = old.times.saturating_add(hole.times);
        for side in hole.sides {
            if let Some(old) = old.sides.iter_mut().find(|o| o.room == side.room) {
                side.faces.iter().for_each(|&(c, n)| old.add(c, n));
            }
        }
    }
}

/// The damage of one vehicle's components.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Damage {
    bodies: Vec<Body>,
    /// Some component's damage or flag changed since
    /// [`Damage::take_changed`].
    changed: bool,
    /// Room for a sphere's work: the components met, in the order met,
    /// with the square of the distance of the nearest voxel of each.
    met: Vec<(u32, i32)>,
    seen: Seen,
    sphere: Sphere,
    /// The last sphere made a hole.
    holed: bool,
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
                let Ok(definition) = catalog.get(&component.definition) else {
                    b.mass.push((0.0, 0));
                    b.dampen.push(0.0);
                    b.setters.push(Setter::Plain);
                    b.plain.push(false);
                    continue;
                };
                b.dampen.push(definition.collision_dampen);
                b.plain.push(definition.class == 0);
                b.mass.push((definition.mass, definition.voxels.len() as u32));
                b.setters.push(Setter::of(&definition));
                mine.clear();
                mine.extend(definition.voxels.iter().map(|v| key(component.place(v.position))));
                if mine.iter().any(|k| taken.contains(k)) {
                    continue;
                }
                for v in &definition.voxels {
                    let at = component.place(v.position);
                    let [low, high] = b.span.get_or_insert([at; 2]);
                    for i in 0..3 {
                        low[i] = low[i].min(at[i]);
                        high[i] = high[i].max(at[i]);
                    }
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

    /// What the state's layout knows of the bodies' hulls, for the holes.
    pub(crate) fn fit(&mut self, layout: &crate::state::Layout) {
        for (index, (body, inside)) in self.bodies.iter_mut().zip(&layout.inside).enumerate() {
            body.inside = inside.clone();
            body.rooms = layout.compartments.iter().filter(|c| c.body == index as u32).map(|c| (c.low, c.high)).collect();
        }
    }

    /// The holes in a body, those whose damage is mended gone
    /// (`sub_140402010`: a voxel whose component has no damage goes, a side
    /// without voxels, a hole with one side).
    pub fn breaches(&mut self, body: u32) -> &[Breach] {
        let Some(b) = self.bodies.get_mut(body as usize) else { return &[] };
        if std::mem::take(&mut b.mended) {
            let damage = &b.damage;
            for breach in &mut b.breaches {
                for side in &mut breach.sides {
                    side.faces.retain(|(c, _)| damage[*c as usize] != 0);
                    side.count = side.faces.iter().map(|(_, n)| n).sum();
                }
                breach.sides.retain(|side| side.count > 0);
            }
            b.breaches.retain(|breach| breach.sides.len() > 1);
        }
        &b.breaches
    }

    /// Whether some body has a hole.
    pub fn is_breached(&self) -> bool {
        self.bodies.iter().any(|b| !b.breaches.is_empty())
    }

    /// No holes in any body, as a vehicle has none that is loaded again.
    pub fn close_breaches(&mut self) {
        self.bodies.iter_mut().for_each(|b| b.breaches.clear());
    }

    /// The box about a body's voxels in its grid (metres), a voxel's cell
    /// being its centre +-0.125 m (`body+800..+840` of v1.15.33, there less
    /// the centre of mass); `None` for a body without voxels.
    pub fn extent(&self, body: u32) -> Option<[[f64; 3]; 2]> {
        let [low, high] = self.bodies.get(body as usize)?.span?;
        Some([low.map(|v| f64::from(v) * 0.25 - 0.125), high.map(|v| f64::from(v) * 0.25 + 0.125)])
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
                self.changed |= b.store(component as usize, value).1;
            }
        }
    }

    /// A component's damage as a vehicle's state has it, which is read
    /// past its setter: the flags stay (what a class keeps of them has a
    /// field of its own in the state).
    pub(crate) fn restore(&mut self, body: u32, component: u32, value: u32) {
        if let Some(damage) = self.bodies.get_mut(body as usize).and_then(|b| b.damage.get_mut(component as usize)) {
            self.changed |= *damage != value;
            *damage = value;
        }
    }

    /// The two flag bytes a component's setter keeps ([`Setter`]).
    pub fn flags(&self, body: u32, component: u32) -> [u8; 2] {
        self.bodies.get(body as usize).and_then(|b| b.flags.get(component as usize)).copied().unwrap_or([0; 2])
    }

    /// Takes note of a component's first flag as its class's step C does:
    /// whether it was set, which it is no more.
    pub fn spend_flag(&mut self, body: u32, component: u32) -> bool {
        let flag = self.bodies.get_mut(body as usize).and_then(|b| b.flags.get_mut(component as usize));
        flag.is_some_and(|f| std::mem::take(&mut f[0]) == 1)
    }

    /// Sets a flag byte as the class's own tick does (an engine's `fire`,
    /// +1482, is the second).
    pub fn set_flag(&mut self, body: u32, component: u32, which: usize, on: bool) {
        if let Some(f) = self.bodies.get_mut(body as usize).and_then(|b| b.flags.get_mut(component as usize)) {
            f[which & 1] = u8::from(on);
        }
    }

    /// Whether any component's damage, or a flag its setter keeps, changed
    /// since this was last asked.
    pub fn take_changed(&mut self) -> bool {
        std::mem::take(&mut self.changed)
    }

    /// The same without taking note of it.
    pub fn is_changed(&self) -> bool {
        self.changed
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
        let (centre, r) = (voxel(at), radius_voxels(radius));
        self.gather(body, centre, r);
        let depth = depth(amount);
        let met = std::mem::take(&mut self.met);
        let Some(b) = self.bodies.get_mut(body as usize) else { return false };
        for &(c, d2) in &met {
            let inc = increment(depth, d2);
            let new = b.damage[c as usize].wrapping_add(inc);
            let (stored, noted) = b.store(c as usize, new);
            self.changed |= noted;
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
        self.holed = self.record(body, centre, r);
        any
    }

    /// The hole a sphere of damage makes (the end of `sub_140404210`, the
    /// damage given): every cell of the sphere that is of a compartment, or
    /// of none, or empty, with the damaged blocks' voxels in the sphere on
    /// its six sides, each voxel once for a side of the hole. Whether there
    /// is one: the original makes one of every sphere, also of one that
    /// changed no damage.
    fn record(&mut self, body: u32, centre: [i32; 3], r: i32) -> bool {
        let Some(b) = self.bodies.get_mut(body as usize) else { return false };
        const SAFE: i32 = 1 << 19;
        // Without a cell of a compartment in the sphere it has one side.
        let near = |(low, high): &([i32; 3], [i32; 3])| (0..3).all(|i| centre[i] - r <= high[i] && low[i] < centre[i] + r);
        let leaks = |c: u32| b.plain[c as usize] && b.damage[c as usize] != 0;
        if r < 2 || b.inside.is_empty() || !self.met.iter().any(|(c, _)| leaks(*c)) || centre.iter().any(|v| !(-SAFE..SAFE).contains(v)) || !b.rooms.iter().any(near) {
            return false;
        }
        let wide = 2 * r;
        let place = |[x, y, z]: [i32; 3]| (((x + r) * wide + (y + r)) * wide + (z + r)) as usize;
        let within_sphere = |[x, y, z]: [i32; 3]| x * x + y * y + z * z < r * r;
        let Sphere { cells, blocks, faces } = &mut self.sphere;
        cells.clear();
        cells.resize((wide * wide * wide) as usize, OUTSIDE);
        blocks.clear();
        faces.clear();
        let mut bounds: Option<([i32; 3], [i32; 3])> = None;
        for dx in -r..r {
            for dy in (-r..r).filter(|dy| dx * dx + dy * dy < r * r) {
                let row = key([centre[0] + dx, centre[1] + dy, centre[2] - r]);
                let from = b.voxels.partition_point(|(k, _)| *k < row);
                for &(k, c) in b.voxels[from..].iter().take_while(|(k, _)| *k < row + wide as u64) {
                    let d = [dx, dy, (k - row) as i32 - r];
                    if within_sphere(d) {
                        cells[place(d)] = SOLID;
                        if leaks(c) {
                            blocks.push((d, c));
                        }
                        let (low, high) = bounds.get_or_insert((d, d));
                        for i in 0..3 {
                            low[i] = low[i].min(d[i]);
                            high[i] = high[i].max(d[i]);
                        }
                    }
                }
            }
        }
        let Some((low, high)) = bounds else { return false };
        // The rooms, each with its first cell: the sides go by those.
        let mut rooms: Vec<(usize, i32)> = Vec::new();
        let on_map = centre.iter().all(|v| *v - r >= -256 && *v + r <= 256);
        for dy in -r..r {
            for dz in (-r..r).filter(|dz| dy * dy + dz * dz < r * r) {
                let mut fill = |dx: i32, room: i32| {
                    if within_sphere([dx, dy, dz]) {
                        let at = place([dx, dy, dz]);
                        cells[at] = room;
                        match rooms.iter_mut().find(|(_, known)| *known == room) {
                            Some((first, _)) => *first = (*first).min(at),
                            None => rooms.push((at, room)),
                        }
                    }
                };
                if on_map {
                    b.inside.row([centre[0] - r, centre[1] + dy, centre[2] + dz], wide as u32).for_each(|(along, room)| fill(along as i32 - r, room));
                } else {
                    (-r..r).for_each(|dx| if let Some(room) = b.inside.at([centre[0] + dx, centre[1] + dy, centre[2] + dz]) { fill(dx, room) });
                }
            }
        }
        let within = |at: usize| within_sphere([at as i32 / (wide * wide) - r, at as i32 / wide % wide - r, at as i32 % wide - r]);
        if let Some(first) = (0..cells.len()).find(|&at| cells[at] == OUTSIDE && within(at)) {
            rooms.retain(|(_, room)| *room != OUTSIDE);
            rooms.push((first, OUTSIDE));
        }
        if rooms.len() < 2 {
            return false;
        }
        rooms.sort_unstable();
        for &(d, c) in blocks.iter() {
            let mut known = [SOLID; 6];
            for (i, [x, y, z]) in [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]].into_iter().enumerate() {
                let next = [d[0] + x, d[1] + y, d[2] + z];
                if within_sphere(next) {
                    let room = cells[place(next)];
                    if room != SOLID && !known.contains(&room) {
                        known[i] = room;
                        faces.push((room, c));
                    }
                }
            }
        }
        faces.sort_unstable();
        let mut sides: Vec<Shore> = rooms.into_iter().map(|(_, room)| Shore { room, ..Shore::default() }).collect();
        for side in &mut sides {
            let room = side.room;
            let from = faces.partition_point(|(of, _)| *of < room);
            for &(_, c) in faces[from..].iter().take_while(|(of, _)| *of == room) {
                side.add(c, 1);
            }
        }
        sides.retain(|side| side.count > 0);
        if sides.len() < 2 {
            return false;
        }
        let at = |d: [i32; 3]| [0, 1, 2].map(|i| centre[i] + d[i]);
        b.keep(Breach { low: at(low), high: at(high), sides, times: 1 });
        true
    }

    /// A contact of any kind but 1 turned into damage by the body's tick
    /// (`sub_1403AF550`): the amount less the `phys_collision_dampen` of
    /// the component at the contact's voxel, if there is one; nothing
    /// when that leaves nothing, else the sphere of [`Damage::apply`].
    /// The test is `comiss amount, 0; jbe` (0x1403B0072), which jumps for
    /// no number too: a contact of no number does nothing.
    /// Whether it made a hole, which it also does when it changes no damage.
    pub fn contact(&mut self, body: u32, at: [f32; 3], amount: f32, radius: f32, out: &mut Vec<Changed>) -> bool {
        let dampen = self.bodies.get(body as usize).and_then(|b| Some(b.dampen[b.at(voxel(at))? as usize])).unwrap_or(0.0);
        let amount = amount - dampen;
        amount > 0.0 && self.apply(body, at, amount, radius, out) && self.holed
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

    impl Damage {
        /// The sides of the hole of a sphere, cell by cell as
        /// `sub_140404210` finds them.
        pub(crate) fn sides_by_cells(&self, body: u32, centre: [i32; 3], r: i32) -> Vec<(i32, u32)> {
            let b = &self.bodies[body as usize];
            let within = |d: [i32; 3]| d.iter().all(|v| (-r..r).contains(v)) && d.iter().map(|v| v * v).sum::<i32>() < r * r;
            let cell = |d: [i32; 3]| [0, 1, 2].map(|i| centre[i] + d[i]);
            let mut sides: Vec<(i32, std::collections::BTreeSet<[i32; 3]>)> = Vec::new();
            for at in 0..8 * r * r * r {
                let d = [at / (4 * r * r) - r, at / (2 * r) % (2 * r) - r, at % (2 * r) - r];
                let room = b.inside.at(cell(d)).or_else(|| b.at(cell(d)).is_none().then_some(-1));
                let Some(room) = room.filter(|_| within(d)) else { continue };
                let side = sides.iter().position(|side| side.0 == room).unwrap_or_else(|| {
                    sides.push((room, Default::default()));
                    sides.len() - 1
                });
                for (i, by) in [(0, 1), (0, -1), (1, 1), (1, -1), (2, 1), (2, -1)] {
                    let mut next = d;
                    next[i] += by;
                    if within(next) && b.at(cell(next)).is_some_and(|c| b.damage[c as usize] != 0 && b.plain[c as usize]) {
                        sides[side].1.insert(next);
                    }
                }
            }
            sides.into_iter().map(|(room, voxels)| (room, voxels.len() as u32)).filter(|side| side.1 > 0).collect()
        }
    }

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
