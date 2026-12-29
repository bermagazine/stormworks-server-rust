//! Where a body's weight is: its mass, its centre of mass and the cells of
//! its grid that are solid.
//!
//! The rules are the original's (`reference/notes/physics_overview.md`, 2.2
//! and 2.3; `sub_1403CF170`, `sub_1403BB1A0`):
//!
//! * a body weighs what the definitions of its components say, a
//!   microprocessor its width times its length;
//! * each component's weight sits in the middle of its solid voxels, and
//!   the body's centre of mass is the mean of those points.
//!
//! They matter beyond the forces. The original tells clients where a
//! body's **centre of mass** is, not where the origin of its grid is, and a
//! client works the same centre out for itself to draw the body around it:
//! a server whose centre differs draws every vehicle shifted. Checked
//! against the original: it put the game's tractor, spawned with the origin
//! of its grid at (-50.565155, 27.946033, -0.520383), at
//! (-50.56320, 28.84976, 0.57936) - and this module has the tractor's
//! centre of mass at (0.00195, 0.90373, 1.09974) from that origin.

use crate::blueprint::{Blueprint, BodyPlan, ComponentPlan, Link};
use crate::cells::CellGrid;
use crate::definition::{self, Catalog, CLASS_MICROPROCESSOR};
use crate::shape;

/// The largest microprocessor taken from a document, in voxels a side. The
/// game's editor stops well short of it.
const CHIP_LIMIT: u32 = 64;

/// A solid cell of a body's grid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Solid {
    pub position: [i32; 3],
    /// The voxel's [`definition::Voxel::shape`] in the lowest byte, and in
    /// the next how it lies in the body's grid - turned by its definition,
    /// mirrored and turned by its component ([`crate::shape::pack`]). 0 is
    /// a cube.
    pub shape: u32,
}

/// The weight of one body.
#[derive(Debug, Clone, PartialEq)]
pub struct BodyMass {
    /// In kilograms. A static vehicle's first body is given none by the
    /// original, whatever it is built from; that is for the caller.
    pub mass: f32,
    /// In metres from the origin of the body's grid.
    pub centre: [f32; 3],
    /// In the body's grid, component by component.
    pub solid: Vec<Solid>,
    /// The wheels the body stands on.
    pub wheels: Vec<WheelShape>,
    /// The cells components keep free for their moving parts - the leaf of
    /// a door, a hatch, a wheel. Not solid, but no way in for water either:
    /// a hull is as tight with its doors as without.
    pub reserved: Vec<[i32; 3]>,
    /// The cells that displace water, as the original's hull generator
    /// finds them for this body (`crate::state::displacing`), each with how
    /// many halves of it count: 2 for a whole cell, 1 where a slope cuts
    /// it. `None` where the generator could not be run (a vehicle the
    /// original would drop a part of, or one it would not get through):
    /// the hull is then worked out as before ([`crate::hull`]). [`weigh`]
    /// fills it in, [`BodyMass::of`] does not.
    pub displaced: Option<Vec<([i32; 3], u8)>>,
    /// What else the same generator gives the body's water
    /// (`crate::state::Water`: the faces of its skin, whether a face looks
    /// down, the voxel lists' entries, its compartments; its `displaced` is
    /// left empty, being [`BodyMass::displaced`]). `None` as
    /// [`BodyMass::displaced`].
    pub skin: Option<crate::state::Water>,
    /// What the body's tanks hold at the spawn, as forces down: where (in
    /// metres in the body's grid) and how many newtons. [`weigh`] fills it
    /// in.
    pub carried: Vec<([f32; 3], f32)>,
    /// The boxes that components of the kinds with definition flag 0x400
    /// (seats, the winch's and hose's second halves) add to the body's
    /// shape (`bb_physics`; `read_body_build.md` 4.1).
    pub boxes: Vec<ExtraBox>,
    /// The whole turns of the sloped voxels whose turn is none of the 48
    /// (`shape::pack_turn`), each once: the original cuts such a voxel's
    /// collision piece by its plane turned by the component's matrix as it
    /// is (`sub_140382A60`), so a flattened wedge may keep nothing of its
    /// cell.
    pub turns: Vec<[i32; 9]>,
}

/// A box a component adds to its body's shape, in the body's grid: its
/// middle `R (min + max) / 2 + 0.25 vp` in metres, its half sizes
/// `(max - min) / 2` (not scaled, should the component be stretched), and
/// the columns of the component's `R`, as they are (`sub_1403B9660`
/// 0x1403B986A..0x1403B9ACC). The shape at `def+240` is a `btBoxShape` of
/// those half sizes, worked out in `f32` (`sub_1402305F0`, the definition's
/// finish for flag 0x400: `(max - min) * 0.5` per axis, `sub_140779F90`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ExtraBox {
    pub centre: [f32; 3],
    pub half: [f32; 3],
    pub axes: [[f32; 3]; 3],
}

/// The definition flag of a kind whose `bb_physics` box is part of its
/// body's shape.
pub const FLAG_EXTRA_BOX: u64 = 0x400;

/// The original weighs what a tank holds at 10 N for each unit of it, a
/// unit being 15.625 l (`fluids.md`, 5.1: `sub_140200040`, the tank's case
/// in `sub_140302340`): a tenth of real water, liquids and gases alike.
const NEWTONS_PER_UNIT: f32 = 10.0;
/// Units of fluid a tank holds per voxel of its definition (`comp+1440`).
const UNITS_PER_VOXEL: f32 = 1.5625;
/// How full the spawn fills a tank: its `fluid_fill` times this
/// (`sub_1403C85E0`; `fluids.md`, 2.2).
const FILL: f32 = 0.99;
/// How full a tank of diesel or jet fuel is at the spawn. The original's
/// fill at load skips them (`fluids.md`, 2.2), but the recorded tractor's
/// tank held diesel and air 59.4 to 1, i.e. `0.99 cap` and `cap / 60`, the
/// same rule at a fill of 1, so fuel is filled somewhere else. UNVERIFIED
/// where, and whether a server set to limited fuel leaves it empty.
const FUEL_FILL: f32 = 1.0;
/// `fluid_type` of diesel and jet fuel, and of the gases (`fluids.md`,
/// 1.4): 3 air, 4 CO2, 7 steam, 10 O2, 11 N2, 12 H2.
const FUELS: [u32; 2] = [1, 2];
const GASES: [u32; 6] = [3, 4, 7, 10, 11, 12];
/// The fluid a tank holds when its document does not say.
const DEFAULT_FLUID: u32 = 1;
/// Class 24 (fluid parts), and its `water_component_type`s that weigh what
/// they hold: tanks (8) and compressed-gas tanks (20).
const CLASS_FLUID: u32 = 24;
const TANK: u32 = 8;
const GAS_TANK: u32 = 20;

/// The weight of the bodies of a vehicle, with what the original adds to
/// [`BodyMass::of`] for its buoyancy and its weight: the cells that
/// displace water and what its tanks hold.
///
/// The bodies are weighed side by side when [`crate::par`] has threads to
/// spare (the largest first), and come out as one after the other: in
/// their order, the error that of the first body with one.
pub fn weigh(plan: &Blueprint, catalog: &mut Catalog) -> Result<Vec<BodyMass>, String> {
    let dropped = dropped(plan, catalog)?;
    weigh_without(plan, &dropped, catalog)
}

/// [`weigh`] of a plan the components the loader drops are already left
/// out of ([`Blueprint::leave_out`]).
pub fn weigh_kept(plan: &Blueprint, catalog: &mut Catalog) -> Result<Vec<BodyMass>, String> {
    let none: Vec<Vec<bool>> = plan.bodies.iter().map(|b| vec![false; b.components.len()]).collect();
    weigh_without(plan, &none, catalog)
}

fn weigh_without(plan: &Blueprint, dropped: &[Vec<bool>], catalog: &mut Catalog) -> Result<Vec<BodyMass>, String> {
    let n = plan.bodies.len();
    let each = crate::par::map_with(
        catalog,
        n,
        || crate::par::largest_first(n, |b| plan.bodies[b].components.len()),
        Catalog::clone,
        |catalog, index| weigh_body(plan, index, &dropped[index], catalog),
    );
    let mut bodies = Vec::with_capacity(n);
    for (index, (failed, weighed)) in each.into_iter().enumerate() {
        if let Some((kept, e)) = failed {
            failed_once(index, kept, &e);
        }
        bodies.push(weighed?);
    }
    Ok(bodies)
}

/// One body of [`weigh`]: what the hull generator failed with, if it was
/// run and failed (how many components it was given, and why), and the
/// body weighed.
fn weigh_body(plan: &Blueprint, index: usize, gone: &[bool], catalog: &mut Catalog) -> (Option<(usize, String)>, Result<BodyMass, String>) {
    let body = &plan.bodies[index];
    let mut failed = None;
    let mut weighed = match BodyMass::of_kept(body, catalog, gone) {
        Ok(weighed) => weighed,
        Err(e) => return (failed, Err(e)),
    };
    let kept: Vec<ComponentPlan> = body.components.iter().zip(gone).filter(|(_, g)| !**g).map(|(c, _)| c.clone()).collect();
    let kinds = match kept.iter().map(|c| catalog.get(&c.definition)).collect::<Result<Vec<_>, _>>() {
        Ok(kinds) => kinds,
        Err(e) => return (failed, Err(e)),
    };
    let plates: Vec<[u32; 2]> =
        kept.iter().zip(&kinds).map(|(c, k)| if k.class == CLASS_MICROPROCESSOR { c.chip.unwrap_or([1, 1]) } else { [0, 0] }).collect();
    // The original's generator does not fail on a vehicle that floats
    // there (`read_volumes_fluids.md` 0.6): an error here is the
    // rewrite's, said once, and the body gets no inside cells and no
    // skin - nothing else is put in their place. It sees the
    // components the loader keeps ([`dropped`]).
    let water = crate::state::water_shared(catalog.hull_runs().as_deref(), &kept, &kinds, &plates).unwrap_or_else(|e| {
        failed = Some((kept.len(), e));
        crate::state::Water { entries: crate::state::entries(&kept, &kinds, &plates), components: kept.len(), ..crate::state::Water::default() }
    });
    let mut water = water;
    weighed.displaced = Some(std::mem::take(&mut water.displaced));
    weighed.skin = Some(water);
    for (place, component) in body.components.iter().enumerate() {
        if gone[place] {
            continue;
        }
        let kind = match catalog.get(&component.definition) {
            Ok(kind) => kind,
            Err(e) => return (failed, Err(e)),
        };
        if kind.class != CLASS_FLUID || !matches!(kind.water_component_type, TANK | GAS_TANK) {
            continue;
        }
        let settings = plan.drive(index, place);
        let held = contents(kind.water_component_type, kind.voxels.len(), settings.fluid_type.unwrap_or(DEFAULT_FLUID), settings.fluid_fill.unwrap_or(1.0));
        if held > 0.0 {
            // At the component's origin (`sub_1401AEA40(comp+24, com)`:
            // `0.25 vp - com`).
            weighed.carried.push((component.place_point([0.0; 3]), held * NEWTONS_PER_UNIT));
        }
    }
    (failed, Ok(weighed))
}

/// Says, once for each different message, that the hull generator failed
/// for a body: a defect of the rewrite, which leaves the body without
/// water.
fn failed_once(body: usize, components: usize, error: &str) {
    static SAID: std::sync::Mutex<Vec<String>> = std::sync::Mutex::new(Vec::new());
    let Ok(mut said) = SAID.lock() else { return };
    if said.iter().any(|s| s == error) {
        return;
    }
    said.push(error.to_owned());
    eprintln!("vehicle body {body} ({components} components): the hull generator failed, the body has no water (a defect of the rewrite): {error}");
}

/// How many units a tank holds at the spawn (`sub_1403C85E0`; `fluids.md`,
/// 2.2): `0.99 cap fill` of its fluid and one atmosphere (`cap / 60`) of
/// air above a liquid; a gas tank of the plain kind holds its gas at one
/// atmosphere, a compressed-gas tank at sixty.
fn contents(kind: u32, voxels: usize, fluid: u32, fill: f32) -> f32 {
    let capacity = UNITS_PER_VOXEL * voxels as f32;
    let fill = fill.clamp(0.0, 1.0);
    let fill = if FUELS.contains(&fluid) { fill * FUEL_FILL } else { fill };
    // Beyond the known fluids ("none" is 13) only the air.
    let mut held = if fluid < 13 { capacity * fill * FILL } else { 0.0 };
    let mut air = capacity / 60.0;
    if GASES.contains(&fluid) {
        air = 0.0;
        if kind == TANK {
            held /= 60.0;
        }
    }
    held + air
}

/// What a tank (class 24 of `water_component_type` 8 or 20) holds at the
/// spawn, fluid by fluid, by the rule [`contents`] weighs it by - air as
/// what it is made of (0.7896 N2, 0.21 O2, 0.0004 CO2) - with its
/// capacity; `None` for anything else. Its `fluid_type` and `fluid_fill`
/// are what the vehicle states (diesel and full when it states none).
pub fn tank(class: u32, kind: u32, voxels: usize, fluid: Option<u32>, fill: Option<f32>) -> Option<crate::drive::engine::Volume> {
    if class != CLASS_FLUID || !matches!(kind, TANK | GAS_TANK) {
        return None;
    }
    let capacity = UNITS_PER_VOXEL * voxels as f32;
    let fluid = fluid.unwrap_or(DEFAULT_FLUID);
    let fill = fill.unwrap_or(1.0).clamp(0.0, 1.0);
    let fill = if FUELS.contains(&fluid) { fill * FUEL_FILL } else { fill };
    let mut held = if fluid < 13 { capacity * fill * FILL } else { 0.0 };
    let mut air = capacity / 60.0;
    if GASES.contains(&fluid) {
        air = 0.0;
        if kind == TANK {
            held /= 60.0;
        }
    }
    let mut volume = crate::drive::engine::Volume::empty(capacity);
    for (fluid, amount) in [(fluid as usize, held), (3, air)] {
        if fluid == 3 {
            volume.held[11] += amount * 0.7896;
            volume.held[10] += amount * 0.21;
            volume.held[4] += amount * 0.0004;
        } else if let Some(at) = volume.held.get_mut(fluid) {
            *at += amount;
        }
    }
    Some(volume)
}

/// A wheel as a shape: a disc, in metres in the body's grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelShape {
    pub centre: [f32; 3],
    /// The direction of its axle, of length one.
    pub axle: [f32; 3],
    pub radius: f32,
    pub width: f32,
}

/// The cells of its body's voxel octree a component takes: one for each
/// voxel of its definition, solid or not, at `vp + R v` (`sub_1403BEDE0`;
/// a microprocessor its plate), into `cells`.
fn octree_cells(component: &ComponentPlan, kind: &crate::definition::ComponentDefinition, cells: &mut Vec<[i32; 3]>) {
    cells.clear();
    if kind.class == CLASS_MICROPROCESSOR {
        let [width, length] = component.chip.unwrap_or([1, 1]).map(|n| n.clamp(1, CHIP_LIMIT) as i32);
        cells.extend((0..width).flat_map(|x| (0..length).map(move |z| [x, 0, z])).map(|cell| component.place(cell)));
    } else {
        cells.extend(kind.voxels.iter().map(|v| component.place(v.position)));
    }
}

/// Which components of each body the original's loader takes out before
/// anything is built of them (`read_body_build.md` 3.2,
/// `vehicle_state_layout.md` 8.3):
///
/// * a component joins its body only when every one of its voxels takes a
///   cell of the body's octree no other voxel has taken - neither one of
///   an earlier component nor one of its own (a stretched component whose
///   voxels fall together) - and is dropped whole otherwise
///   (`sub_1403BA8B0` -> `sub_1403BEDE0`);
/// * then, body by body, a component of two voxels or more that has a
///   voxel in a cell another body holds is taken out (`sub_1403D9F90`,
///   `sub_1403BAA10`; the bodies share one grid as long as none starts
///   with a place of its own);
/// * last, a half of a joint or a winch without its other half goes.
///
/// A component of a kind the catalog does not have stops it.
pub fn dropped(plan: &Blueprint, catalog: &mut Catalog) -> Result<Vec<Vec<bool>>, String> {
    Ok(cleaned(plan, catalog, true)?.gone)
}

/// What `server.getVehicleComponents` calls `voxels` (1.15.27
/// `sub_1405AAE20`): the sum over the bodies of the count at `body+936`,
/// the voxel octree's own counter. `sub_1406F76A0` adds one for each cell
/// entered and the removal (`sub_140702400`) never takes one off, so a
/// component that `sub_1403BEDE0` fails part way keeps the cells it had
/// entered in the count though they are taken out again, and the
/// components the loader removes later (`sub_1403BAA10`) are still
/// counted. Per component, in the body's order: one of two voxels or more
/// (not a microprocessor) whose voxels 1.. meet a taken cell is dropped
/// before anything is entered (`sub_1403BA8B0`); then each cell in turn
/// stops the component when it is taken - by an earlier component or one
/// of its own - or lies outside -255..255 (`sub_1403BAF30`), else it is
/// entered and counted. A kind the catalog does not have is passed over,
/// as the XML reader skips it.
pub fn voxel_count(bodies: &[BodyPlan], catalog: &mut Catalog) -> u32 {
    let counts = each_body(bodies, catalog, |catalog, body| {
        let mut count = 0u32;
        let mut octree = CellGrid::new(false);
        let mut own = Vec::new();
        for component in &body.components {
            let Ok(kind) = catalog.get(&component.definition) else { continue };
            octree_cells(component, &kind, &mut own);
            if kind.voxels.len() >= 2 && kind.class != CLASS_MICROPROCESSOR && own.iter().skip(1).any(|c| octree.contains(*c)) {
                continue;
            }
            let mut entered = 0;
            let mut failed = false;
            for cell in &own {
                if octree.contains(*cell) || cell.iter().any(|v| v.wrapping_add(255) as u32 > 510) {
                    failed = true;
                    break;
                }
                octree.insert(*cell, true);
                entered += 1;
                count = count.wrapping_add(1);
            }
            if failed {
                // Taken out again, still counted.
                for cell in &own[..entered] {
                    octree.remove(*cell);
                }
            }
        }
        count
    });
    counts.into_iter().fold(0, u32::wrapping_add)
}

/// `work` for each body, the largest first when they are worked out side
/// by side, in the bodies' order.
fn each_body<T: Send>(bodies: &[BodyPlan], catalog: &mut Catalog, work: impl Fn(&mut Catalog, &BodyPlan) -> T + Sync) -> Vec<T> {
    let n = bodies.len();
    crate::par::map_with(catalog, n, || crate::par::largest_first(n, |b| bodies[b].components.len()), Catalog::clone, |catalog, b| work(catalog, &bodies[b]))
}

/// How much there may be of a vehicle, in [`ComponentDefinition::places`]
/// of its components and the cells of its microprocessors: a bound of this
/// server's. A player's ship of 65 738 blocks has a fifth of it.
///
/// [`ComponentDefinition::places`]: crate::definition::ComponentDefinition::places
const PLACES_MOST: usize = 8_000_000;
/// How many bodies a document may have: another of this server's. Each that
/// nothing joins to the others is a vehicle of its own, to be told of, loaded
/// and simulated, for a few bytes. The largest builds have some sixty.
const BODIES_MOST: usize = 1000;
/// The bytes of mods' packs that go with one vehicle: a client's message of
/// them holds no more unpacked.
const PACKS_MOST: usize = 16 << 20;

/// Refuses a vehicle that is too large to be read. A vehicle names a large
/// kind in a few bytes, a hundred thousand times; everything made of it
/// grows with the kind too.
pub fn measure(plan: &Blueprint, catalog: &mut Catalog) -> Result<(), String> {
    if plan.bodies.len() > BODIES_MOST {
        return Err(format!("it has {} bodies: more than {BODIES_MOST} are not taken", plan.bodies.len()));
    }
    let (mut places, mut packs, mut seen) = (0usize, 0usize, crate::hash::HashSet::default());
    for component in plan.bodies.iter().flat_map(|body| &body.components) {
        let Ok(kind) = catalog.get(&component.definition) else { continue };
        if let Some(pack) = kind.pack.as_ref().filter(|pack| seen.insert(std::sync::Arc::as_ptr(pack))) {
            packs += pack.data.len();
            if packs > PACKS_MOST {
                return Err(format!("its parts of mods take up more than {PACKS_MOST} bytes"));
            }
        }
        let chip = component.chip.filter(|_| kind.class == CLASS_MICROPROCESSOR).unwrap_or([0, 0]);
        places = places.saturating_add(kind.places()).saturating_add(chip.map(|n| n.min(CHIP_LIMIT) as usize).iter().product());
        if places > PLACES_MOST {
            return Err(format!("its components take up more than {PLACES_MOST} cells and faces"));
        }
    }
    Ok(())
}

/// [`dropped`] for these bodies of a vehicle, without what the loader does
/// once it has them all ([`cleaned`]).
pub fn dropped_in(bodies: &[BodyPlan], catalog: &mut Catalog) -> Result<Vec<Vec<bool>>, String> {
    let mut taken = Taken::first(bodies, catalog)?;
    for body in 0..bodies.len() {
        taken.across(body);
    }
    Ok(taken.gone)
}

/// What the loader makes of a document before anything is built of it.
#[derive(Debug, Clone, PartialEq)]
pub struct Cleaned {
    /// The components it takes out, body by body.
    pub gone: Vec<Vec<bool>>,
    /// The links it changes, by their places in the document.
    pub links: Vec<(usize, Link)>,
}

impl Cleaned {
    /// Nothing taken out and no link changed.
    pub fn none(plan: &Blueprint) -> Cleaned {
        Cleaned { gone: plan.bodies.iter().map(|b| vec![false; b.components.len()]).collect(), links: Vec::new() }
    }

    /// Puts the changed links into the plan they are of. The components
    /// stay ([`Blueprint::leave_out`]).
    pub fn relink(&self, plan: &mut Blueprint) {
        for &(place, link) in &self.links {
            plan.links[place] = link;
        }
    }
}

/// An end of a link the loader deleted: a cell nothing can be in.
const NOWHERE: [i32; 3] = [i32::MAX; 3];
/// How much may be gone through for the links and the halves of joints,
/// bodies and nodes: a bound of this server's, less than a second. The
/// game's vehicles need some thousands.
const STEPS_MOST: usize = 1 << 28;

/// The loader's cleaning of a whole document (`sub_14042DC00`, then
/// `sub_140427830`, of v1.15.33). Body by body the components that reach
/// into another body go ([`dropped`]), and after each body the links are
/// gone through: one with no component at an end is deleted; one with a
/// component at both and a node at only one end has its other end moved to
/// that component's first node of the same type and the other direction,
/// and is deleted when there is none. At the end each half of a joint or a
/// winch without its other half goes. A deleted link keeps its place in the
/// list and leads nowhere.
///
/// The original takes the links between the vehicles a document is cut into
/// out of it before that; here they stay in the document of one of them. So
/// unless `whole` says that the document is all of a spawn, a link with
/// something at one end only is left as it is.
pub fn cleaned(plan: &Blueprint, catalog: &mut Catalog, whole: bool) -> Result<Cleaned, String> {
    Cleaning::of(plan, catalog)?.done(whole)
}

/// [`cleaned`] in its two steps: a spawn (`sub_1404B4E10`, `sub_140654240`)
/// reads the whole document and takes out the lone halves of joints only,
/// and then cuts it. The rest is done as each of the vehicles is loaded
/// from a document of its own (`sub_140420BF0`): a component that reaches
/// into a body of another one of them stays.
pub struct Cleaning<'a> {
    plan: &'a Blueprint,
    taken: Taken<'a>,
}

impl<'a> Cleaning<'a> {
    pub fn of(plan: &'a Blueprint, catalog: &mut Catalog) -> Result<Cleaning<'a>, String> {
        Ok(Cleaning { plan, taken: Taken::first(&plan.bodies, catalog)? })
    }

    /// The components taken out before the document is cut.
    pub fn before_cut(&self) -> Result<Vec<Vec<bool>>, String> {
        let mut gone = self.taken.gone.clone();
        self.taken.lone_halves(&self.plan.bodies, &mut gone)?;
        Ok(gone)
    }

    /// Of a document that is one vehicle.
    pub fn done(self, whole: bool) -> Result<Cleaned, String> {
        let Cleaning { plan, mut taken } = self;
        let mut links = plan.links.clone();
        for body in 0..plan.bodies.len() {
            // The same bodies give the same links.
            if taken.across(body) || body == 0 {
                for link in links.iter_mut().filter(|l| l.from != NOWHERE) {
                    *link = taken.mended(plan, link, whole).unwrap_or(Link { kind: link.kind, from: NOWHERE, to: NOWHERE });
                    taken.bounded()?;
                }
            }
        }
        let mut gone = std::mem::take(&mut taken.gone);
        taken.lone_halves(&plan.bodies, &mut gone)?;
        let changed = links.into_iter().enumerate().filter(|(i, link)| *link != plan.links[*i]).collect();
        Ok(Cleaned { gone, links: changed })
    }
}

/// The bodies as the loader has them: what each cell of each octree holds.
struct Taken<'a> {
    bodies: &'a [BodyPlan],
    kinds: Vec<Vec<std::sync::Arc<definition::ComponentDefinition>>>,
    gone: Vec<Vec<bool>>,
    octrees: Vec<CellGrid<u32>>,
    /// The box around each octree's cells.
    bounds: Vec<[[i32; 3]; 2]>,
    /// With several bodies, each body's components that fit by themselves:
    /// which, whether it could go for another body's, and where its cells
    /// are in the body's of `cells`.
    fitting: Vec<Vec<(usize, bool, std::ops::Range<usize>)>>,
    cells: Vec<Vec<[i32; 3]>>,
    /// How many bodies hold each cell, with several.
    holders: CellGrid<u32>,
    /// Bodies and nodes gone through ([`STEPS_MOST`]).
    steps: std::cell::Cell<usize>,
}

impl<'a> Taken<'a> {
    /// Each body by itself.
    fn first(bodies: &'a [BodyPlan], catalog: &mut Catalog) -> Result<Taken<'a>, String> {
        let (n, several) = (bodies.len(), bodies.len() > 1);
        let too_many = || format!("the vehicle takes up more than {CELL_LIMIT} voxels");
        let each = each_body(bodies, catalog, |catalog, body| {
            let mut octree = CellGrid::new(u32::MAX);
            let mut bounds = [[i32::MAX; 3], [i32::MIN; 3]];
            let count = body.components.len();
            let (mut out, mut kinds) = (Vec::with_capacity(count), Vec::with_capacity(count));
            let (mut own, mut fitting, mut cells) = (Vec::new(), Vec::new(), Vec::new());
            let mut looked_at = 0;
            for (index, component) in body.components.iter().enumerate() {
                let kind = catalog.get(&component.definition)?;
                octree_cells(component, &kind, &mut own);
                looked_at += own.len();
                if looked_at > CELL_LIMIT {
                    return Err(too_many());
                }
                // The octree holds -255..255 (`sub_1403BAF30`).
                let inside = |c: &[i32; 3]| c.iter().all(|v| (-255..=255).contains(v));
                let mut entered = 0;
                while entered < own.len() && inside(&own[entered]) && !octree.contains(own[entered]) {
                    octree.insert(own[entered], index as u32);
                    entered += 1;
                }
                let fits = entered == own.len();
                if fits {
                    for c in &own {
                        for k in 0..3 {
                            bounds[0][k] = bounds[0][k].min(c[k]);
                            bounds[1][k] = bounds[1][k].max(c[k]);
                        }
                    }
                    if several {
                        let from = cells.len();
                        cells.extend_from_slice(&own);
                        fitting.push((index, kind.voxels.len() >= 2 && kind.class != CLASS_MICROPROCESSOR, from..cells.len()));
                    }
                } else {
                    // The one it stopped at is another's, or its own twice.
                    for cell in &own[..entered] {
                        octree.remove(*cell);
                    }
                }
                out.push(!fits);
                kinds.push(kind);
            }
            Ok((kinds, out, octree, bounds, fitting, cells, looked_at))
        });
        let mut taken = Taken {
            bodies,
            kinds: Vec::with_capacity(n),
            gone: Vec::with_capacity(n),
            octrees: Vec::with_capacity(n),
            bounds: Vec::with_capacity(n),
            fitting: Vec::with_capacity(n),
            cells: Vec::with_capacity(n),
            holders: CellGrid::new(0),
            steps: Default::default(),
        };
        let mut all = 0;
        for body in each {
            let (kinds, out, octree, bounds, fitting, cells, looked_at) = body?;
            all += looked_at;
            taken.kinds.push(kinds);
            taken.gone.push(out);
            taken.octrees.push(octree);
            taken.bounds.push(bounds);
            taken.fitting.push(fitting);
            taken.cells.push(cells);
        }
        if all > CELL_LIMIT {
            return Err(too_many());
        }
        for cell in taken.cells.iter().flatten() {
            match taken.holders.get_mut(*cell) {
                Some(n) => *n += 1,
                None => {
                    taken.holders.insert(*cell, 1);
                }
            }
        }
        Ok(taken)
    }

    fn stepped(&self, by: usize) {
        self.steps.set(self.steps.get().saturating_add(by));
    }

    fn bounded(&self) -> Result<(), String> {
        if self.steps.get() > STEPS_MOST {
            return Err("its links take too long to go through".to_owned());
        }
        Ok(())
    }

    fn holds(&self, body: usize, cell: &[i32; 3]) -> Option<usize> {
        let [low, high] = &self.bounds[body];
        if (0..3).any(|k| cell[k] < low[k] || cell[k] > high[k]) {
            return None;
        }
        self.octrees[body].get(*cell).map(|c| c as usize)
    }

    /// The component in a cell: the first body's that has one there.
    fn at(&self, cell: [i32; 3]) -> Option<(usize, usize)> {
        self.stepped(self.octrees.len());
        (0..self.octrees.len()).find_map(|b| Some((b, self.holds(b, &cell)?)))
    }

    /// Takes out the components of a body that reach into another one - one
    /// of two voxels or more goes when another body holds one of its cells
    /// too -, and says whether there were any.
    fn across(&mut self, body: usize) -> bool {
        let (octree, holders) = (&mut self.octrees[body], &mut self.holders);
        let mut any = false;
        for (index, _, own) in self.fitting[body].iter().filter(|(_, big, _)| *big) {
            let own = &self.cells[body][own.clone()];
            if !own.iter().any(|cell| holders.get(*cell).is_some_and(|n| n > 1)) {
                continue;
            }
            self.gone[body][*index] = true;
            any = true;
            for cell in own {
                octree.remove(*cell);
                match holders.get_mut(*cell) {
                    Some(n) if *n > 1 => *n -= 1,
                    _ => {
                        holders.remove(*cell);
                    }
                }
            }
        }
        any
    }

    /// A component's nodes in their order (a microprocessor's are its own):
    /// where each is in the grid, its type and whether it gives.
    fn nodes(&self, plan: &Blueprint, (b, c): (usize, usize)) -> Vec<([i32; 3], u32, bool)> {
        let component = &self.bodies[b].components[c];
        let kind = &self.kinds[b][c];
        self.stepped(kind.nodes.len());
        if kind.class != CLASS_MICROPROCESSOR {
            return kind.nodes.iter().map(|n| (component.place(n.position), n.kind, n.is_output)).collect();
        }
        let Some(chip) = plan.chip(b, c) else { return Vec::new() };
        // Mirrored as its own definition says.
        let own = ComponentPlan { mirror: chip.transform_index, ..component.clone() };
        self.stepped(chip.nodes.len());
        chip.nodes.iter().filter(|n| chip.is_valid(n)).map(|n| (own.place(n.position), n.kind, n.mode == 0)).collect()
    }

    /// Whether a component has a node in a cell.
    fn has_node(&self, plan: &Blueprint, (b, c): (usize, usize), cell: [i32; 3]) -> bool {
        let component = &self.bodies[b].components[c];
        let kind = &self.kinds[b][c];
        if kind.class != CLASS_MICROPROCESSOR {
            self.stepped(kind.nodes.len());
            return kind.nodes.iter().any(|n| component.place(n.position) == cell);
        }
        let own = |chip: &crate::chip::plan::ChipPlan| ComponentPlan { mirror: chip.transform_index, ..component.clone() };
        plan.chip(b, c).is_some_and(|chip| {
            let own = own(chip);
            self.stepped(chip.nodes.len());
            chip.nodes.iter().any(|n| own.place(n.position) == cell && chip.is_valid(n))
        })
    }

    /// A link as the loader leaves it, `None` for one it deletes.
    fn mended(&self, plan: &Blueprint, link: &Link, whole: bool) -> Option<Link> {
        let (from, to) = match (self.at(link.from), self.at(link.to)) {
            (Some(from), Some(to)) => (from, to),
            (None, None) => return None,
            _ => return (!whole).then_some(*link),
        };
        // The component with a node there and its cell, and the other.
        let (with, cell, without, is_from) = match (self.has_node(plan, from, link.from), self.has_node(plan, to, link.to)) {
            (true, true) => return Some(*link),
            (false, false) => return None,
            (true, false) => (from, link.from, to, false),
            (false, true) => (to, link.to, from, true),
        };
        let found = self.nodes(plan, with).into_iter().find(|n| n.0 == cell)?;
        // Of the types without a direction (torque, fluid, electricity) the
        // first there is, of rope the first that takes.
        let (_, kind, gives) = found;
        let gives = kind != 8 && !gives;
        let first = self.nodes(plan, without).into_iter().find(|n| n.1 == kind && (matches!(kind, 2..=4) || n.2 == gives))?;
        if kind > 8 || (with == without && first == found) {
            return None;
        }
        Some(if is_from { Link { from: first.0, ..*link } } else { Link { to: first.0, ..*link } })
    }

    /// Takes out the halves of joints and winches that have no other half
    /// (`sub_140427830`): each "a" half looks once for what is in the cell
    /// it names; then those go that found no half, and the "b" halves none
    /// of them found.
    fn lone_halves(&self, bodies: &[BodyPlan], gone: &mut [Vec<bool>]) -> Result<(), String> {
        use crate::joint::{is_half, FLAG_A};
        let mut halves = Vec::new();
        for (b, kinds) in self.kinds.iter().enumerate() {
            halves.extend(kinds.iter().enumerate().filter(|(c, k)| is_half(k) && !gone[b][*c]).map(|(c, k)| ((b, c), k.flags & FLAG_A != 0)));
        }
        if halves.is_empty() {
            return Ok(());
        }
        let mut found = crate::hash::HashSet::default();
        let mut paired = Vec::with_capacity(halves.len());
        for &((b, c), first) in &halves {
            let other = first
                .then(|| self.at(bodies[b].components[c].place(self.kinds[b][c].voxel_location_child)))
                .flatten()
                .filter(|&(b, c)| is_half(&self.kinds[b][c]));
            self.bounded()?;
            paired.push(other.is_some());
            found.extend(other);
        }
        for (&((b, c), first), paired) in halves.iter().zip(&paired) {
            if !(if first { *paired } else { found.contains(&(b, c)) }) {
                gone[b][c] = true;
            }
        }
        Ok(())
    }
}

impl BodyMass {
    /// Works a body's weight out from the definitions of its components,
    /// leaving out those the original's octree does not take (see
    /// [`dropped`]; within the body only). A component of a kind the
    /// catalog does not have stops it: the original refuses such a
    /// vehicle altogether.
    pub fn of(body: &BodyPlan, catalog: &mut Catalog) -> Result<BodyMass, String> {
        let gone = dropped_in(std::slice::from_ref(body), catalog)?.remove(0);
        BodyMass::of_kept(body, catalog, &gone)
    }

    /// As [`BodyMass::of`], leaving out the components `gone` says.
    pub fn of_kept(body: &BodyPlan, catalog: &mut Catalog, gone: &[bool]) -> Result<BodyMass, String> {
        let (mut mass, mut moment) = (0.0f32, [0.0f32; 3]);
        let mut solid = Vec::new();
        let mut wheels = Vec::new();
        let mut reserved = Vec::new();
        let mut boxes = Vec::new();
        let mut turns: Vec<[i32; 9]> = Vec::new();
        for (place, component) in body.components.iter().enumerate() {
            if gone.get(place).copied().unwrap_or(false) {
                continue;
            }
            let kind = catalog.get(&component.definition)?;
            if kind.flags & FLAG_EXTRA_BOX != 0 {
                let [low, high] = kind.bb_physics;
                if (0..3).any(|i| high[i] != low[i]) {
                    let middle = [0, 1, 2].map(|i| (low[i] + high[i]) / 2.0);
                    // The columns of `R`: a box is the same mirrored.
                    let r = component.rotation;
                    let axes = [0, 1, 2].map(|k| [r[3 * k] as f32, r[3 * k + 1] as f32, r[3 * k + 2] as f32]);
                    boxes.push(ExtraBox {
                        centre: component.place_point(middle),
                        half: [0, 1, 2].map(|i| (high[i] - low[i]).abs() / 2.0),
                        axes,
                    });
                }
            }
            if let Some(wheel) = &kind.wheel {
                let (origin, along) = (component.place_point([0.0; 3]), component.place_point([0.0, 1.0, 0.0]));
                let axle = [0, 1, 2].map(|i| along[i] - origin[i]);
                let length = axle.iter().map(|v| v * v).sum::<f32>().sqrt();
                if length > 0.0 {
                    wheels.push(WheelShape {
                        centre: component.place_point(wheel.centre),
                        axle: axle.map(|v| v / length),
                        radius: wheel.radius,
                        width: wheel.width,
                    });
                }
            }
            let (weight, centre) = if kind.class == CLASS_MICROPROCESSOR {
                // A plate one voxel thick, as wide and as long as the
                // component says: the width along the definition's x (the
                // recorded tractor's centre of mass needs its 2 by 1 chip
                // that way), the length along z (with it along y, chips of
                // the game's semi-trailer would sit inside other parts).
                let [width, length] = component.chip.unwrap_or([1, 1]);
                if !(1..=CHIP_LIMIT).contains(&width) || !(1..=CHIP_LIMIT).contains(&length) {
                    return Err(format!("a microprocessor is {width} by {length} voxels"));
                }
                let cells = || (0..width).flat_map(move |x| (0..length).map(move |z| [x as i32, 0, z as i32]));
                solid.extend(cells().map(|cell| Solid { position: component.place(cell), shape: 0 }));
                ((width * length) as f32, definition::centre(cells()))
            } else {
                // How the component turns and mirrors its voxels, when it
                // does nothing else to them.
                let axes: Vec<i32> = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
                    .iter()
                    .flat_map(|&axis| component.turn(axis))
                    .collect();
                let turn: [i32; 9] = axes.try_into().expect("nine");
                for (index, voxel) in kind.voxels.iter().enumerate() {
                    // Every voxel takes its own cell `vp + R v` and no more,
                    // stretched or not (`sub_1403BEDE0`, `sub_1403B9660`;
                    // `read_body_build.md` 1.4): what a stretched voxel
                    // seems to cover is neither solid nor kept free.
                    let position = component.place(voxel.position);
                    if voxel.is_solid() {
                        // The piece's plane is the definition's turned by
                        // the voxel's `physics_shape_rotation`, mirrored and
                        // turned by the component's `r` - whatever `r` is:
                        // nothing checks it is a rotation (`sub_140382A60`;
                        // `read_body_build.md` 1.4).
                        let shape = match voxel.shape {
                            0 => 0,
                            id => {
                                let own = kind.shape_rotations.get(index).copied().unwrap_or(definition::IDENTITY_ROTATION);
                                let whole = shape::compose(&turn, &own);
                                match shape::orientation(&whole) {
                                    Some(orientation) => shape::pack(id, orientation),
                                    None => {
                                        let at = turns.iter().position(|t| *t == whole).unwrap_or_else(|| {
                                            turns.push(whole);
                                            turns.len() - 1
                                        });
                                        shape::pack_turn(id, at)
                                    }
                                }
                            }
                        };
                        solid.push(Solid { position, shape });
                    } else {
                        reserved.push(position);
                    }
                }
                if solid.len() + reserved.len() > CELL_LIMIT {
                    return Err(format!("the body takes up more than {CELL_LIMIT} voxels"));
                }
                (kind.mass, kind.centre())
            };
            let at = component.place_point(centre);
            mass += weight;
            for (sum, v) in moment.iter_mut().zip(at) {
                *sum += v * weight;
            }
        }
        let centre = if mass > 0.0 { moment.map(|sum| sum / mass) } else { [0.0; 3] };
        Ok(BodyMass { mass, centre, solid, wheels, reserved, displaced: None, skin: None, carried: Vec::new(), boxes, turns })
    }
}

/// The solid cells of one component in its body's grid, as
/// [`BodyMass::of`] counts them (a stretched voxel its own cell only): for
/// finding which parts of two bodies fill the same cells.
pub fn solid_cells(component: &ComponentPlan, kind: &crate::definition::ComponentDefinition) -> Result<Vec<[i32; 3]>, String> {
    let mut cells = Vec::new();
    if kind.class == CLASS_MICROPROCESSOR {
        let [width, length] = component.chip.unwrap_or([1, 1]).map(|n| n.clamp(1, CHIP_LIMIT) as i32);
        cells.extend((0..width).flat_map(|x| (0..length).map(move |z| [x, 0, z])).map(|cell| component.place(cell)));
    } else {
        cells.extend(kind.voxels.iter().filter(|v| v.is_solid()).map(|v| component.place(v.position)));
    }
    Ok(cells)
}

/// The most cells a body may take.
const CELL_LIMIT: usize = 16_000_000;

#[cfg(test)]
mod tests {
    use crate::hash::HashMap;
    use std::path::Path;

    use super::*;
    use crate::blueprint::{Blueprint, ComponentPlan, DEFAULT_ROTATION};
    use crate::definition::tests::definition;
    use crate::definition::ComponentDefinition;

    /// A large kind, many times: refused before anything is made of it.
    #[test]
    fn a_vehicle_out_of_all_measure_is_refused() {
        let mut catalog = Catalog::empty();
        let voxels = vec![crate::definition::Voxel { position: [0; 3], flags: 1, shape: 0 }; 5745];
        catalog.insert("large", ComponentDefinition { voxels, ..Default::default() });
        let plan = |count: usize| {
            let components: String = (0..count).map(|_| "<c d=\"large\"/>").collect();
            Blueprint::parse(&format!("<vehicle><bodies><body><components>{components}</components></body></bodies></vehicle>")).unwrap()
        };
        assert_eq!(measure(&plan(1000), &mut catalog), Ok(()));
        assert!(measure(&plan(100_000), &mut catalog).unwrap_err().contains("more than 8000000 cells"));
        assert!(dropped(&plan(3000), &mut catalog).unwrap_err().contains("voxels"));
    }

    /// So is one of more loose bodies than anybody builds.
    #[test]
    fn a_vehicle_of_thousands_of_bodies_is_refused() {
        let plan = |count: usize| {
            let bodies: String = (0..count).map(|n| format!("<body unique_id=\"{n}\"><components><c/></components></body>")).collect();
            Blueprint::parse(&format!("<vehicle><bodies>{bodies}</bodies></vehicle>")).unwrap()
        };
        assert_eq!(measure(&plan(1000), &mut Catalog::empty()), Ok(()));
        assert!(measure(&plan(1001), &mut Catalog::empty()).unwrap_err().contains("1001 bodies"));
    }

    fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", definition(0, 1.0, &[([0, 0, 0], 1)]));
        // A wheel with its suspension, as the game's `wheel_advanced_3_sus`.
        catalog.insert("wheel", definition(41, 15.0, &[([0, 0, 0], 1), ([0, 1, -1], 1), ([0, 1, 0], 1), ([0, 2, 0], 2)]));
        catalog.insert("microprocessor", definition(37, 1.0, &[([0, 0, 0], 1)]));
        catalog
    }

    fn part(name: &str, mirror: u8, position: [i32; 3], rotation: [i32; 9]) -> ComponentPlan {
        ComponentPlan { definition: name.into(), custom_name: None, mirror, position, rotation, chip: None }
    }

    fn body(components: Vec<ComponentPlan>) -> BodyPlan {
        BodyPlan { unique_id: 1, local_transform: [0.0; 16], components }
    }

    fn close(a: [f32; 3], b: [f32; 3]) -> bool {
        a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-5)
    }

    #[test]
    fn a_body_weighs_what_its_components_weigh_where_they_are() {
        // The front axle of the game's tractor: a wheel on each side, the
        // right one the mirror of the left, neither stating a rotation.
        let axle = body(vec![part("wheel", 0, [-1, 3, 8], DEFAULT_ROTATION), part("wheel", 2, [1, 3, 8], DEFAULT_ROTATION)]);
        let m = BodyMass::of(&axle, &mut catalog()).unwrap();
        assert_eq!(m.mass, 30.0);
        // Each wheel's weight is a sixth of a metre out from its origin and
        // a twelfth up; between them, in the middle.
        assert!(close(m.centre, [0.0, 0.75 + 1.0 / 12.0, 2.0]), "{:?}", m.centre);
        let cells: Vec<[i32; 3]> = m.solid.iter().map(|s| s.position).collect();
        assert_eq!(cells, [[-1, 3, 8], [-2, 4, 8], [-2, 3, 8], [1, 3, 8], [2, 4, 8], [2, 3, 8]]);
        // A block on one side pulls the centre over.
        let mut loaded = axle.clone();
        loaded.components.push(part("01_block", 0, [8, 3, 8], [1, 0, 0, 0, 1, 0, 0, 0, 1]));
        let m = BodyMass::of(&loaded, &mut catalog()).unwrap();
        assert_eq!((m.mass, m.solid.len()), (31.0, 7));
        assert!(close(m.centre, [2.0 / 31.0, (30.0 * (0.75 + 1.0 / 12.0) + 0.75) / 31.0, 2.0]), "{:?}", m.centre);
    }

    #[test]
    fn a_microprocessor_weighs_its_size() {
        // Two wide and three long, its x along the body's z and its z
        // against the body's x.
        let mut chip = part("microprocessor", 0, [-2, 2, 0], [0, 0, 1, 0, 1, 0, -1, 0, 0]);
        chip.chip = Some([2, 3]);
        let m = BodyMass::of(&body(vec![chip.clone()]), &mut catalog()).unwrap();
        assert_eq!((m.mass, m.solid.len()), (6.0, 6));
        assert!(close(m.centre, [-0.5 - 0.25, 0.5, 0.125]), "{:?}", m.centre);
        assert!(m.solid.iter().any(|s| s.position == [-4, 2, 1]));
        // One that states no size is one voxel.
        chip.chip = None;
        assert_eq!(BodyMass::of(&body(vec![chip.clone()]), &mut catalog()).unwrap().mass, 1.0);
        chip.chip = Some([2, 4000]);
        assert_eq!(BodyMass::of(&body(vec![chip]), &mut catalog()).unwrap_err(), "a microprocessor is 2 by 4000 voxels");
    }

    /// The loader's last steps (`sub_14042DC00`'s second half and
    /// `sub_140427830` of v1.15.33).
    #[test]
    fn the_loader_mends_links_and_takes_lone_halves_out() {
        use crate::definition::LogicNode;
        const I: [i32; 9] = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        let node = |is_output, kind, position| LogicNode { is_output, kind, position };
        let mut catalog = catalog();
        let long = [([0, 0, 0], 1), ([1, 0, 0], 1), ([2, 0, 0], 1)];
        let with = |nodes: Vec<LogicNode>| ComponentDefinition { nodes, ..definition(16, 1.0, &long) };
        catalog.insert("gives", with(vec![node(false, 1, [0, 0, 0]), node(true, 1, [1, 0, 0]), node(true, 0, [2, 0, 0])]));
        catalog.insert("takes", with(vec![node(true, 0, [0, 0, 0]), node(false, 0, [1, 0, 0]), node(false, 1, [2, 0, 0])]));
        catalog.insert("wire", with(vec![node(true, 4, [1, 0, 0])]));
        catalog.insert("both", with(vec![node(true, 1, [1, 0, 0]), node(false, 1, [0, 0, 0])]));
        let half = |flags| ComponentDefinition { flags, voxel_location_child: [0, 1, 0], ..definition(crate::joint::CLASS_JOINT, 1.0, &[([0, 0, 0], 1)]) };
        catalog.insert("a", half(crate::joint::FLAG_A));
        catalog.insert("b", half(crate::joint::FLAG_B));
        let plan = |bodies: Vec<BodyPlan>, links: &[(u32, [i32; 3], [i32; 3])]| {
            let mut plan = Blueprint::parse("<vehicle><bodies><body unique_id=\"1\"><components><c><o/></c></components></body></bodies></vehicle>").unwrap();
            plan.bodies = bodies;
            plan.links = links.iter().map(|&(kind, from, to)| Link { kind, from, to }).collect();
            plan
        };
        // "gives" at y 0, "takes" at y 5, wires at y 7 and 9, a block at y 3.
        let bodies = vec![body(vec![part("gives", 0, [0, 0, 0], I), part("takes", 0, [0, 5, 0], I), part("wire", 0, [0, 7, 0], I), part("01_block", 0, [0, 3, 0], I)]), body(vec![part("wire", 0, [0, 9, 0], I)])];
        let links = [
            (0, [2, 0, 0], [1, 5, 0]), // both ends right
            (0, [2, 0, 0], [5, 5, 0]), // nothing there
            (1, [1, 0, 0], [2, 3, 0]), // nothing there either
            (1, [1, 0, 0], [0, 3, 0]), // a block has no nodes
            (0, [1, 7, 0], [2, 9, 0]), // the wire's one node, though it gives
            (4, [0, 7, 0], [2, 9, 0]), // neither end on a node
        ];
        let p = plan(bodies, &links);
        let lost = |kind| Link { kind, from: NOWHERE, to: NOWHERE };
        let c = cleaned(&p, &mut catalog, true).unwrap();
        assert_eq!(c.links, [(1, lost(0)), (2, lost(1)), (3, lost(1)), (4, Link { kind: 0, from: [1, 7, 0], to: [1, 9, 0] }), (5, lost(4))]);
        // The other ends of the second and third may be in another vehicle
        // of the spawn.
        let piece = cleaned(&p, &mut catalog, false).unwrap();
        assert_eq!(piece.links, c.links[2..]);
        // Mirrored in x the parts run the other way: each lost end goes to
        // the first node of the type and the other direction. On one part
        // the end may not come to the node it starts from.
        let p = plan(vec![body(vec![part("gives", 1, [0, 0, 0], I), part("takes", 1, [0, 5, 0], I)])], &[(1, [-1, 0, 0], [0, 5, 0]), (0, [-1, 0, 0], [-1, 5, 0]), (4, [0, 0, 0], [-1, 5, 0])]);
        let c = cleaned(&p, &mut catalog, true).unwrap();
        // The second and third have a node at both ends and stay, whatever
        // the nodes are.
        assert_eq!(c.links, []);
        let q = plan(vec![body(vec![part("wire", 0, [0, 0, 0], I), part("takes", 0, [0, 5, 0], I)])], &[(4, [1, 0, 0], [2, 0, 0]), (4, [1, 0, 0], [2, 5, 0]), (4, [0, 0, 0], [2, 5, 0])]);
        // Onto itself: deleted; nodes at both ends: stays; the wire at 0
        // has no node, and is asked for a number out, which it has not.
        assert_eq!(cleaned(&q, &mut catalog, true).unwrap().links, [(0, lost(4)), (2, lost(4))]);
        // The other direction of the same type, on a part mirrored in x.
        let r = plan(vec![body(vec![part("both", 1, [0, 0, 0], I), part("gives", 0, [0, 5, 0], I), part("takes", 0, [0, 7, 0], I)])], &[(1, [1, 5, 0], [-2, 0, 0]), (1, [-2, 0, 0], [2, 7, 0])]);
        let c = cleaned(&r, &mut catalog, true).unwrap();
        assert_eq!(c.links, [(0, Link { kind: 1, from: [1, 5, 0], to: [0, 0, 0] }), (1, Link { kind: 1, from: [-1, 0, 0], to: [2, 7, 0] })]);
        let mut again = r.clone();
        c.relink(&mut again);
        assert_eq!((again.links[0].to, again.links[1].from), ([0, 0, 0], [-1, 0, 0]));

        // Halves: a pair, an "a" that names nothing, one that names a
        // block, a "b" nobody names; in a second body one whose other half
        // was dropped for lying in a taken cell.
        let bodies = vec![
            body(vec![part("a", 0, [0, 0, 0], I), part("a", 0, [2, 0, 0], I), part("a", 0, [4, 0, 0], I), part("01_block", 0, [4, 1, 0], I), part("b", 0, [6, 0, 0], I)]),
            body(vec![part("b", 0, [0, 1, 0], I), part("01_block", 0, [8, 1, 0], I), part("b", 0, [8, 1, 0], I), part("a", 0, [8, 0, 0], I)]),
        ];
        let p = plan(bodies, &[]);
        assert_eq!(dropped(&p, &mut catalog).unwrap(), [vec![false, true, true, false, true], vec![false, false, true, true]]);
        let mut kept = p.clone();
        kept.leave_out(&dropped(&p, &mut catalog).unwrap());
        assert_eq!(crate::joint::pairs(&kept, &mut catalog).len(), 1);
    }

    /// Each link asks every body what is in its two cells: a document of
    /// very many of both is not gone through to the end.
    #[test]
    fn very_many_links_between_very_many_bodies_are_not_gone_through() {
        let mut catalog = catalog();
        let mut plan = Blueprint::parse("<vehicle><bodies><body unique_id=\"1\"><components><c><o/></c></components></body></bodies></vehicle>").unwrap();
        plan.bodies = (0..8000).map(|i| body(vec![part("01_block", 0, [i % 200, i / 200, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1])])).collect();
        plan.links = vec![Link { kind: 0, from: [0, 100, 0], to: [0, 0, 0] }; 100_000];
        let started = std::time::Instant::now();
        assert!(cleaned(&plan, &mut catalog, true).unwrap_err().contains("too long"));
        assert!(started.elapsed().as_secs() < 20);
        plan.links.truncate(100);
        assert_eq!(cleaned(&plan, &mut catalog, true).unwrap().links.len(), 100);
    }

    /// The game's own vehicles (`SW_GAME_ROM`) have both halves of every
    /// joint but two of a debris crane, whose first halves lie in taken
    /// cells, and all links on nodes but a few.
    #[test]
    fn the_games_vehicles_lose_no_half_and_few_links() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let (mut folders, mut files) = (vec![rom.join("data")], Vec::new());
        while let Some(folder) = folders.pop() {
            for path in std::fs::read_dir(folder).unwrap().flatten().map(|e| e.path()) {
                if path.is_dir() {
                    folders.push(path);
                } else if path.extension().is_some_and(|e| e == "xml") {
                    files.push(path);
                }
            }
        }
        files.sort();
        let (mut vehicles, mut halves, mut links, mut moved, mut lost) = (0, 0, 0, Vec::new(), Vec::new());
        let mut spent = [std::time::Duration::ZERO; 2];
        for file in files {
            let Ok(text) = std::fs::read(&file) else { continue };
            let text = String::from_utf8_lossy(&text);
            if !text.contains("<bodies") {
                continue;
            }
            let Ok(plan) = Blueprint::parse(&text) else { continue };
            let Ok(first) = dropped_in(&plan.bodies, &mut catalog) else { continue };
            let started = std::time::Instant::now();
            dropped_in(&plan.bodies, &mut catalog).unwrap();
            spent[0] += started.elapsed();
            let started = std::time::Instant::now();
            let cleaned = cleaned(&plan, &mut catalog, true).unwrap();
            spent[1] += started.elapsed();
            vehicles += 1;
            links += plan.links.len();
            for (b, body) in plan.bodies.iter().enumerate() {
                for (c, component) in body.components.iter().enumerate() {
                    let half = crate::joint::is_half(&catalog.get(&component.definition).unwrap());
                    halves += usize::from(half);
                    assert!(first[b][c] == cleaned.gone[b][c] || half);
                    if cleaned.gone[b][c] && !first[b][c] {
                        lost.push(format!("{} {}", file.file_stem().unwrap().to_string_lossy(), component.definition));
                    }
                }
            }
            moved.extend(cleaned.links.into_iter().map(|(i, link)| (file.file_stem().unwrap().to_owned(), plan.links[i], link)));
        }
        println!("{vehicles} vehicle(s), {halves} half(s) of joints, {links} link(s); {moved:?}; without and with the links: {spent:.2?}");
        assert_eq!(lost, ["ultimate_crane multibody_piston_suspension_b"; 2]);
        assert!(vehicles > 300 && moved.len() < 20, "{moved:?}");
    }

    /// A microprocessor's voxel list is its own, an entry for each cell of
    /// its plate: they count in the damping's test (`B+1948`), and a small
    /// vehicle full of chips is braked twice as much in the air.
    #[test]
    fn a_microprocessor_counts_every_cell_of_its_plate() {
        let mut chip = part("microprocessor", 0, [0, 0, 0], DEFAULT_ROTATION);
        chip.chip = Some([2, 5]);
        let block = part("01_block", 0, [0, 4, 0], DEFAULT_ROTATION);
        let mut catalog = catalog();
        let kinds: Vec<_> = [&chip, &block].iter().map(|c| catalog.get(&c.definition).unwrap()).collect();
        assert_eq!(crate::state::entries(&[chip, block], &kinds, &[[2, 5], [0, 0]]), 11);
    }

    /// Counting the bodies that hold each cell drops what looking the cell
    /// up in every other body does.
    #[test]
    fn dropped_as_by_looking_in_every_other_body() {
        fn looked_up(bodies: &[BodyPlan], catalog: &mut Catalog) -> Vec<Vec<bool>> {
            let own = |b: usize, c: usize, catalog: &mut Catalog| {
                let (part, mut cells) = (&bodies[b].components[c], Vec::new());
                octree_cells(part, &catalog.get(&part.definition).unwrap(), &mut cells);
                cells
            };
            let mut octrees = vec![std::collections::HashSet::new(); bodies.len()];
            let mut gone: Vec<Vec<bool>> = bodies.iter().map(|b| vec![false; b.components.len()]).collect();
            for b in 0..bodies.len() {
                for c in 0..gone[b].len() {
                    let cells = own(b, c, catalog);
                    let once: std::collections::HashSet<_> = cells.iter().copied().collect();
                    gone[b][c] = once.len() < cells.len() || cells.iter().any(|cell| octrees[b].contains(cell) || cell.iter().any(|v| v.abs() > 255));
                    if !gone[b][c] {
                        octrees[b].extend(cells);
                    }
                }
            }
            for b in 0..bodies.len() {
                for c in 0..gone[b].len() {
                    let cells = own(b, c, catalog);
                    if !gone[b][c] && cells.len() > 1 && cells.iter().any(|cell| (0..bodies.len()).any(|other| other != b && octrees[other].contains(cell))) {
                        gone[b][c] = true;
                        octrees[b].retain(|cell| !cells.contains(cell));
                    }
                }
            }
            gone
        }
        let mut seed = 7u32;
        let mut next = |below: u32| {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            (seed >> 16) % below
        };
        let (mut kept, mut dropped) = (0, 0);
        for _ in 0..60 {
            let bodies: Vec<BodyPlan> = (0..4)
                .map(|_| {
                    let parts = (0..40).map(|_| {
                        let edge = if next(20) == 0 { 250 } else { 0 };
                        let at = [next(8) as i32 + edge, next(6) as i32, next(8) as i32];
                        // Flattened, some cells of a wheel fall together.
                        let turn = if next(10) == 0 { [1, 0, 0, 0, 0, 0, 0, 0, 1] } else { DEFAULT_ROTATION };
                        part(if next(2) == 0 { "wheel" } else { "01_block" }, next(8) as u8, at, turn)
                    });
                    body(parts.collect())
                })
                .collect();
            let gone = dropped_in(&bodies, &mut catalog()).unwrap();
            assert_eq!(gone, looked_up(&bodies, &mut catalog()));
            dropped += gone.iter().flatten().filter(|out| **out).count();
            kept += gone.iter().flatten().filter(|out| !**out).count();
        }
        assert!(kept > 500 && dropped > 500, "{kept} {dropped}");
    }

    #[test]
    fn a_stretched_component_takes_its_own_cells_or_is_dropped() {
        // A block three times as long along x and twice along z: its one
        // voxel in its own cell and no more, weighing what one block
        // weighs; nothing around it is solid or kept free.
        let wall = part("01_block", 0, [10, 0, 0], [3, 0, 0, 0, 1, 0, 0, 0, 2]);
        let m = BodyMass::of(&body(vec![wall]), &mut catalog()).unwrap();
        assert_eq!(m.solid, [Solid { position: [10, 0, 0], shape: 0 }]);
        assert!(m.reserved.is_empty());
        assert_eq!(m.mass, 1.0);
        // However far it is stretched.
        let absurd = part("01_block", 0, [0, 0, 0], [9000, 0, 0, 0, 9000, 0, 0, 0, 9000]);
        assert_eq!(BodyMass::of(&body(vec![absurd]), &mut catalog()).unwrap().solid.len(), 1);
        // A wheel stretched as the players' rockets are (`m5 = -10`, the
        // rest 0): its voxels at (0, 1, -1) and (0, 1, 0) fall into one
        // cell, and the original drops the whole component.
        let squashed = part("wheel", 0, [0, 0, 0], [0, 0, 0, 0, 0, -10, 0, 0, 0]);
        let block = part("01_block", 0, [5, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1]);
        let m = BodyMass::of(&body(vec![squashed, block.clone()]), &mut catalog()).unwrap();
        assert_eq!((m.mass, m.solid.len(), m.wheels.len()), (1.0, 1, 0));
        // A component in a cell an earlier one has taken is dropped, the
        // earlier one kept.
        let m = BodyMass::of(&body(vec![block.clone(), block.clone()]), &mut catalog()).unwrap();
        assert_eq!((m.mass, m.solid.len()), (1.0, 1));
        // Of two bodies, a part of two voxels or more reaching into a cell
        // of the other is taken out; one of a single voxel is not.
        let wheel = part("wheel", 0, [5, 0, 0], DEFAULT_ROTATION);
        let mut bodies = vec![body(vec![block.clone()]), body(vec![wheel, part("01_block", 0, [9, 9, 9], DEFAULT_ROTATION)])];
        assert_eq!(dropped_in(&bodies, &mut catalog()).unwrap(), [vec![false], vec![true, false]]);
        bodies[1] = body(vec![block]);
        assert_eq!(dropped_in(&bodies, &mut catalog()).unwrap(), [vec![false], vec![false]]);
    }

    /// `voxels` of `server.getVehicleComponents`: the octree's counter, which
    /// keeps what a failed component entered before it failed.
    #[test]
    fn the_voxel_counter_keeps_the_cells_of_a_component_that_failed() {
        const I: [i32; 9] = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        let block = part("01_block", 0, [5, 0, 0], I);
        let wheel = part("wheel", 0, [0, 0, 0], I);
        assert_eq!(voxel_count(&[body(vec![block.clone(), wheel.clone()])], &mut catalog()), 5);
        // The squashed wheel enters (0, 0, 0) and (0, 0, -10), then meets
        // its own cell: both stay counted, and taken out they do not keep
        // the block after it from its cell.
        let squashed = part("wheel", 0, [0, 0, 0], [0, 0, 0, 0, 0, -10, 0, 0, 0]);
        let after = part("01_block", 0, [0, 0, 0], I);
        assert_eq!(voxel_count(&[body(vec![squashed, after])], &mut catalog()), 3);
        // A wheel whose cells 1.. meet a block's is dropped before it
        // enters any; one whose first cell does enters none either.
        let under = part("01_block", 0, [0, 1, -1], I);
        assert_eq!(voxel_count(&[body(vec![under, wheel.clone()])], &mut catalog()), 1);
        let at = part("01_block", 0, [0, 0, 0], I);
        assert_eq!(voxel_count(&[body(vec![at, wheel])], &mut catalog()), 1);
        // Out of -255..255 a cell fails; the cells before it count.
        let far = part("wheel", 0, [0, 254, 0], I);
        assert_eq!(voxel_count(&[body(vec![far])], &mut catalog()), 3);
        let past = part("01_block", 0, [256, 0, 0], I);
        assert_eq!(voxel_count(&[body(vec![past])], &mut catalog()), 0);
        // A chip its plate; each body its own octree.
        let mut chip = part("microprocessor", 0, [0, 0, 0], I);
        chip.chip = Some([2, 3]);
        assert_eq!(voxel_count(&[body(vec![chip]), body(vec![block])], &mut catalog()), 7);
    }

    #[test]
    fn a_sloped_voxel_lies_as_its_definition_and_component_turn_it() {
        // A wedge whose definition turns it a quarter about z, in a
        // component mirrored along x and turned a quarter about y.
        let own = [0, 1, 0, -1, 0, 0, 0, 0, 1];
        let mut wedge = definition(0, 0.5, &[([0, 0, 0], 1)]);
        wedge.voxels[0].shape = 1;
        wedge.shape_rotations = vec![own];
        let mut catalog = catalog();
        catalog.insert("02_wedge", wedge);
        let turn = [0, 0, -1, 0, 1, 0, 1, 0, 0];
        let m = BodyMass::of(&body(vec![part("02_wedge", 1, [3, 1, 2], turn)]), &mut catalog).unwrap();
        let mirror = [-1, 0, 0, 0, 1, 0, 0, 0, 1];
        let whole = shape::compose(&turn, &shape::compose(&mirror, &own));
        assert_eq!(m.solid, [Solid { position: [3, 1, 2], shape: shape::pack(1, shape::orientation(&whole).unwrap()) }]);
        // Its slope's normal, (0, 1, -1) as the definition has it: (-1, 0,
        // -1) turned by `own`, (1, 0, -1) mirrored, (-1, 0, -1) turned.
        assert_eq!(shape::plane(&m.solid[0]).unwrap().0, [-1, 0, -1]);
        // Stretched, it is a cube for everything but its collision piece,
        // which keeps the whole turn (one entry for the two alike).
        let stretched = [2, 0, 0, 0, 1, 0, 0, 0, 1];
        let two = vec![part("02_wedge", 0, [0; 3], stretched), part("02_wedge", 0, [1, 0, 0], stretched)];
        let m = BodyMass::of(&body(two), &mut catalog).unwrap();
        assert!(m.solid.iter().all(|s| shape::plane(s).is_none() && shape::unpack(s.shape) == (1, shape::NO_ORIENTATION)));
        assert!(m.solid.iter().all(|s| shape::turn_of(s.shape) == Some(0)));
        assert_eq!(m.turns, [shape::compose(&stretched, &own)]);
        // A document may state any numbers.
        for wild in [i32::MIN, i32::MAX, 1 << 30] {
            let m = BodyMass::of(&body(vec![part("02_wedge", 1, [3, 1, 2], [wild; 9])]), &mut catalog).unwrap();
            assert_eq!((m.solid.len(), m.turns.len()), (1, 1));
        }
        // A cube stays 0.
        let m = BodyMass::of(&body(vec![part("01_block", 0, [0; 3], turn)]), &mut catalog).unwrap();
        assert_eq!(m.solid[0].shape, 0);
    }

    #[test]
    fn a_body_of_nothing_or_of_something_unknown() {
        let m = BodyMass::of(&body(Vec::new()), &mut catalog()).unwrap();
        assert_eq!((m.mass, m.centre, m.solid.len()), (0.0, [0.0; 3], 0));
        let unknown = body(vec![part("mod_part", 0, [0; 3], DEFAULT_ROTATION)]);
        assert_eq!(BodyMass::of(&unknown, &mut catalog()).unwrap_err(), "there is no component definition \"mod_part\"");
    }

    /// Against the game's own files: point `SW_GAME_ROM` at the `rom`
    /// folder of a Stormworks installation (v1.15.26). Without the
    /// variable nothing is checked.
    #[test]
    fn the_games_vehicles_weigh_what_the_original_made_of_them() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = Path::new(&rom);
        // Every definition of the game is read.
        let definitions = rom.join("data/definitions");
        let mut read = 0;
        for entry in std::fs::read_dir(&definitions).unwrap_or_else(|e| panic!("{}: {e}", definitions.display())) {
            let path = entry.unwrap().path();
            if path.extension().is_some_and(|e| e == "xml") {
                let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
                ComponentDefinition::parse(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
                read += 1;
            }
        }
        assert!(read >= 700, "{read} definitions in {}", definitions.display());

        let mut catalog = Catalog::new(&definitions);
        let vehicles = rom.join("data/preset_vehicles_advanced");
        let load = |name: &str| {
            let path = vehicles.join(name);
            let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))).into_owned();
            Blueprint::parse(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
        };

        // The tractor, as the original placed it (see the module's notes).
        let tractor = load("preset_tractor.xml");
        let m = BodyMass::of(&tractor.bodies[0], &mut catalog).unwrap();
        assert_eq!(m.mass, 576.5);
        let recorded = [-50.56320 + 50.565155, 28.84976 - 27.946033, 0.57936 + 0.520383];
        for (ours, theirs) in m.centre.iter().zip(recorded) {
            assert!((f64::from(*ours) - theirs).abs() < 2e-5, "{:?} against {recorded:?}", m.centre);
        }

        // Every vehicle that comes with the game: each body has a weight,
        // and no two components are in the same place - which they would
        // be if a rotation or a mirror were read the wrong way.
        let mut names: Vec<String> = std::fs::read_dir(&vehicles)
            .unwrap()
            .filter_map(|e| e.unwrap().file_name().into_string().ok())
            .filter(|n| n.ends_with(".xml"))
            .collect();
        names.sort();
        assert!(names.len() >= 10, "{names:?}");
        for name in &names {
            let vehicle = load(name);
            let (mut total, mut cells, mut shared) = (0.0, 0, 0);
            for body in &vehicle.bodies {
                let m = BodyMass::of(body, &mut catalog).unwrap_or_else(|e| panic!("{name}: {e}"));
                assert!(m.mass > 0.0 && m.centre.iter().all(|v| v.is_finite()), "{name}: {m:?}");
                total += m.mass;
                let mut taken: HashMap<[i32; 3], usize> = HashMap::default();
                for (index, s) in m.solid.iter().enumerate() {
                    if taken.insert(s.position, index).is_some() {
                        shared += 1;
                    }
                }
                cells += m.solid.len();
            }
            eprintln!(
                "{name}: {} body(ies), {} component(s), {total} kg, {cells} solid voxel(s), {shared} of them shared",
                vehicle.bodies.len(),
                vehicle.components()
            );
            assert_eq!(shared, 0, "{name}");
        }
    }
}
