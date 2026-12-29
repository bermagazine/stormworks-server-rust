//! The state of a vehicle as clients are sent it: one block of bytes with
//! every network's and every component's state in it, and where in it
//! each field is.
//!
//! The block has no counts, lengths or names
//! (`reference/notes/vehicle_state_layout.md`): a client takes it apart
//! by what it made of the vehicle's definition. So the layout has to be
//! worked out the way the original's loader does - the networks ("islands")
//! of pipes and of engine parts first, then for each body the spaces its
//! hull closes in ("volumes") and every component in order with the
//! fields its class writes - and a layout that is off by one byte
//! garbles everything after it. [`Layout::of`] therefore refuses, with the
//! reason, every vehicle it cannot be sure of.
//!
//! What it covers: vehicles of any number of bodies. The original's
//! loader takes the bodies and their components as the document has them
//! (section 8 of the note), so the block is: each kind of network for all
//! bodies, body after body, then each body's volumes and its components
//! in the document's order. How many volumes a body has is what the
//! original's walk over its hull comes to, which [`volumes`] does after
//! it. The classes are those whose state was read to the last byte in
//! a recording of the original (blocks, pipes, seats, buttons, lights,
//! logic gates, connectors, indicators, the fluid class, signs, custom
//! doors, electric parts, equipment holders, microprocessors, heaters,
//! advanced wheels, rope hooks, manual doors, modular engines), those
//! that write nothing but their damage (46, 55 and 65 among them, whose
//! code has no part for the state), and those whose table fits what
//! clients send from their workbenches - a vehicle comes from there with
//! every component's state in it, and the test at the end of this file
//! holds the tables against 9 such vehicles, 114 000 components:
//! propellers and rotors (2), engines (5), joints (7), turning lights
//! (11, a light with three numbers more), gyros (14), rudders (18),
//! handles (22), pumps (25), gearboxes and clutches (33), jet engine
//! parts (34), instrument panels (38, read by hand: `sub_1402B24B0`),
//! cameras (42), monitors (43), weapons (44), antennas (45), solid
//! rockets (47, with their networks), flare launchers (49), radars (56)
//! and scopes (64), coaster wheels (4), tools (58) and fish finders (62).
//! The classes of [`UNVERIFIED`] - steam engines (53, with their networks
//! of coal and of pistons), oil rigs, reactors, sonars and the rest - were
//! read in the original's serializers but never seen whole in what a
//! client sent; they are laid out all the same, since a vehicle refused
//! gets no state at all.
//!
//! What it refuses:
//!
//! * what would make the original drop a component or a body, and so
//!   read the block in another order: two components in one cell of a
//!   body, a voxel further than 255 cells from the grid's origin, a
//!   part of several voxels reaching into a cell of another
//!   body, a body without components or with a place of its own to
//!   start from, half a joint without its other half where it belongs;
//! * a component of any other class - the class numbers no definition has
//!   (15, 23) - or of a kind the catalog does not have;
//! * a body whose hull the original itself would not get through - its
//!   walk goes round for ever, or reads what it has freed - or that has
//!   faces where the original's grids end, 510 cells from the origin;
//!   the module of the volumes lists the cases. No stock vehicle is one;
//! * a hose pulley (its fluid network was not checked), a torque and a
//!   fluid connection in one place;
//! * a microprocessor with a part inside that is not known, or with
//!   something among its groups that is no group.
//!
//! A part with a script (66) ends with what the script keeps
//! (`lua_booleans`, `lua_numbers`, `lua_strings`: `sub_14029ED40`), three
//! lists as long as the script makes them. Here they are empty; who sends
//! the block puts them in (`crate::logic::lua_part::LuaPart::write_kept`).
//!
//! What a microprocessor has inside and which of its nodes get a slot is
//! [`crate::chip::plan`]'s to say, which also runs them: a node off the
//! microprocessor, or on top of another of its kind, gets none
//! (`reference/notes/microprocessor_logic.md`, 2.3 and 3.1).
//!
//! The block is the one of a vehicle that was just spawned and not yet
//! run, as far as the rules are known: which slots are connected, 1 for
//! `factor` and `ratio` of every torque connection, 20 degrees in every
//! volume of fluid (those of the bodies among them, which start empty:
//! `sub_1403A1560`), `spawner_pending`, `is_attracting`, the item of a
//! holder of equipment with its uses and its charge ([`crate::item`]) and
//! the holder's colour, a seat's trims, the water of radiators
//! and of an engine's cooling, tanks of anything but fuel, the fuel of a
//! solid rocket, and the ammo fields and RNG of a weapon.
//!
//! Left at 0 because the rule is not known: the `mass` of torque
//! connections, the `p_capacity` and `p_charge` of electric ones (a
//! battery's charge among them), diesel and jet fuel in tanks (the
//! loader passes them over; who fills them was not found), a rocket's
//! `fuel_factor`,
//! `editor_connected` of the slots of custom doors and of
//! microprocessors, and everything that only running the vehicle
//! produces. Trims 0 to 2 of a seat, the number and composite connections
//! of a microprocessor and the networks of rockets follow the code and
//! were not in a recording; a microprocessor the document says nothing
//! about is taken to be empty.

use std::collections::VecDeque;
use crate::hash::HashMap;
use std::sync::Arc;

use crate::blueprint::{Blueprint, ComponentPlan};
use crate::chip::plan::Value;
use crate::classes;
pub use crate::classes::StateKind as Kind;
use crate::definition::{Catalog, ComponentDefinition, CLASS_MICROPROCESSOR};
use crate::item;
use crate::xml;

mod volumes;
pub use volumes::{DoorObject, Inside, PanelMount, Portal, Source};
pub(crate) use volumes::{fold as fold_cell, spread_rows};

/// The classes that write their damage and nothing else: blocks and
/// basic parts, the three of the `dynamic_base` (buoyancy, pipes,
/// ladders) and the two of the bare `extended_base`.
const DAMAGE_ONLY: [u32; 10] = [0, 3, 6, 9, 12, 19, 26, 46, 55, 65];
/// The classes laid out by their table in `classes.in` (50 shares its
/// code with 51). Those of [`UNVERIFIED`] were read in the original's
/// serializer only; the others were checked against a recording or
/// against what clients sent.
const TABLED: [u32; 51] = [
    1, 2, 4, 5, 7, 8, 10, 11, 13, 14, 16, 17, 18, 20, 21, 22, 24, 25, 27, 29, 30, 31, 32, 33, 34, 35, 36, 39, 40, 41, 42, 43, 44, 45, 47, 48, 49,
    50, 51, 52, 53, 54, 56, 57, 58, 59, 60, 61, 62, 63, 64,
];
/// Of [`TABLED`], the classes whose state was read in the original's
/// serializer (`vehicle_state_layout.md`, 12.1) but never seen whole in
/// a vehicle a client sent: winches (20), magnets (27), docking doors
/// (29), parachutes (35), train wheels (36), skis (40), steam engines
/// (53), reactors (54), sonars (57), oil rigs (59), stabilisers (60), data
/// loggers (61) and lobster pots (63). A wrong length would garble the
/// block after them, but a vehicle without a state at all is worse for
/// its players. The door (13) was read again in its serializer
/// `sub_1402E99E0` (vtable 0x14094C1D8 +608) [D]: damage, `input_bool`
/// (`sub_140719E90`), `input_electric` (`sub_14071A560`), `is_on` (one
/// byte), with the same helpers as the classes checked against clients'
/// vehicles; `door_physics` is behind flag 2, not in the state.
pub const UNVERIFIED: [u32; 13] = [20, 27, 29, 35, 36, 40, 53, 54, 57, 59, 60, 61, 63];
/// Steam engines (`steam_component_type` 3 the pistons).
const CLASS_STEAM: u32 = 53;
/// The instrument panel, whose four instruments have state of their own.
const CLASS_PANEL: u32 = 38;
const CLASS_ROCKET: u32 = 47;
/// The parts of mods with a script ([`crate::logic::lua_part`]): their
/// state has a field for every node, so no table.
pub const CLASS_LUA: u32 = 66;
const CLASS_SIGN: u32 = 28;
/// Classes without connections of any kind: they are not among the parts
/// the networks are made of.
const INERT: [u32; 2] = [0, 9];
/// The classes of the `dynamic_base`, which have no slots.
const SLOTLESS: [u32; 3] = [3, 6, 19];
const CLASS_PIPE: u32 = 6;
const CLASS_FLUID: u32 = 24;
const CLASS_WEAPON: u32 = 44;
const CLASS_ENGINE: u32 = 52;
/// Holders of equipment (`inventory_equipment_*`, the lockers of outfits).
pub const CLASS_HOLDER: u32 = 32;

/// One component's place in the block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Part {
    /// Index of its body in the vehicle, and its own in the body.
    pub body: u32,
    pub component: u32,
    pub class: u32,
    pub at: usize,
    pub len: usize,
    /// Its fields: the first, and how many.
    fields: (u32, u32),
}

/// A network of a vehicle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Network {
    /// Parts joined by fluid pipes: a volume of fluid, 64 bytes.
    Fluid,
    /// Parts joined by shafts: how fast they turn, 4 bytes.
    Torque,
    /// A modular engine's crankshafts and what they drive: 12 bytes.
    Engine,
    /// A modular engine's cylinders and manifolds: a temperature and the
    /// coolant, 68 bytes.
    Manifold,
    /// A steam engine's parts that hold coal, joined by their chutes:
    /// what they hold, 81 counts, 324 bytes.
    Coal,
    /// A steam engine's pistons, joined to each other: 12 bytes.
    Piston,
    /// A solid rocket, nozzle and fuel: 16 bytes.
    Rocket,
}

/// One network's place in the block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Island {
    pub kind: Network,
    pub at: usize,
    pub len: usize,
}

/// A space that a body closes in, of air or of water: a volume of fluid,
/// 64 bytes, where the block has it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Volume {
    /// Index of its body in the vehicle.
    pub body: u32,
    pub at: usize,
    pub len: usize,
    /// What made the original look for it.
    pub source: Source,
    /// How many whole cells of the body's grid are its own.
    pub cells: u32,
}

/// A volume of [`Layout::volumes`] as its fluid needs it
/// (`crate::fluid::net`): where its cells are.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Compartment {
    /// Index of its body in the vehicle, and where its record is in the
    /// block.
    pub body: u32,
    pub at: usize,
    /// How many whole cells it has, and half cells besides.
    pub cells: u32,
    pub halves: u32,
    /// The middle of its cells, metres from the origin of the grid.
    pub centre: [f32; 3],
    /// The lowest and highest of its cells.
    pub low: [i32; 3],
    pub high: [i32; 3],
    /// The lowest and highest of the cells its faces are on, its walls:
    /// the box `Cv+0..20` its water stands in.
    pub walls: [[i32; 3]; 2],
}

impl Compartment {
    /// What it holds when full, in the units of `crate::fluid` (10 l):
    /// 1.5625 a whole cell, half that a half cell
    /// (`reference/notes/fluids.md` 1.3; the half cells' share is the
    /// note's reading).
    pub fn capacity(&self) -> f32 {
        1.5625 * self.cells as f32 + 0.781_25 * self.halves as f32
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Field {
    name: &'static str,
    kind: Kind,
    at: u32,
}

/// The state block of a vehicle and what is where in it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Layout {
    /// The state as of the spawn; see the module's notes for what of it
    /// is filled in.
    pub block: Vec<u8>,
    /// In the block's order, which is the vehicle's.
    pub components: Vec<Part>,
    /// The networks, which come before the components.
    pub islands: Vec<Island>,
    /// The spaces the bodies close in, each ahead of the components of
    /// its body.
    pub volumes: Vec<Volume>,
    /// The same volumes, where their cells are.
    pub compartments: Vec<Compartment>,
    /// The fluid ports, measures and spawners whose mouth is in one of
    /// them: body, component, and the volume's index in
    /// [`Layout::volumes`].
    pub mouths: Vec<(u32, u32, u32)>,
    /// Class-39 heater links from vt+456: body, component, and global
    /// compartment index. The heater warms this volume in step B.
    pub heaters: Vec<(u32, u32, u32)>,
    /// Class-54 reactor parts' compartments from vt+424 (`comp+1056`):
    /// body, component, global compartment index.
    pub reactors: Vec<(u32, u32, u32)>,
    /// Class-16 temperature probes, player sensors and radiation detectors
    /// linked to a closed air volume by sub_1402D5EC0, and the steam parts
    /// and class-5 engines in one: body, component, global compartment
    /// index.
    pub temperature_probes: Vec<(u32, u32, u32)>,
    /// The base colour of each sail hook (class 48, subtype 10): body,
    /// component, `comp+96`.
    pub sail_colours: Vec<(u32, u32, [u8; 4])>,
    /// The door objects of custom frames (class 30), body after body,
    /// with the panels of other bodies matched to them
    /// (`crate::custom_door`).
    pub door_seals: Vec<crate::custom_door::Seal>,
    /// Each body's door objects and panel mounts as the hull made them
    /// (the mounts as the pairing left them).
    pub door_objects: Vec<Vec<DoorObject>>,
    pub panel_mounts: Vec<Vec<PanelMount>>,
    /// Each body's doors as its hull has them between its compartments and
    /// the outside, with the compartments counted within the body.
    pub portals: Vec<Vec<Portal>>,
    /// Each body's cells inside its hull, with their compartments; none for
    /// a body without compartments.
    pub inside: Vec<Arc<Inside>>,
    /// What each body's fire goes by ([`crate::fire::Geometry`]).
    pub fire: Vec<std::sync::Arc<crate::fire::Geometry>>,
    fields: Vec<Field>,
    /// The first component of each body in [`Layout::components`].
    starts: Vec<u32>,
    /// Where the item of each holder of equipment is in the block, by
    /// the body and the cells of the holder.
    holders: HashMap<(u32, [i32; 3]), usize>,
}

/// What a component's element in the vehicle's document says that its
/// state needs.
#[derive(Debug, Clone, Default)]
struct Extra {
    /// Its `logic_slots`: the first in the list of all, and how many.
    slots: (usize, usize),
    colour: [u8; 4],
    trims: [f32; 4],
    fluid_type: Option<u32>,
    fluid_fill: f32,
    property_ammo_type: i32,
    property_ammo_damage: i32,
    chip: Option<usize>,
}

impl Layout {
    /// The layout of a vehicle's state and the state it is spawned with.
    /// `text` is the vehicle's document and `plan` what
    /// [`Blueprint::parse`] made of the same text.
    pub fn of(text: &str, plan: &Blueprint, catalog: &mut Catalog) -> Result<Layout, String> {
        Layout::of_kept(text, plan, &[], catalog)
    }

    /// [`Layout::of`] of a document some components were left out of the
    /// reading of: `gone`, a list for each body of the text's components
    /// ([`Blueprint::leave_out`]), or nothing for none.
    pub fn of_kept(text: &str, plan: &Blueprint, gone: &[Vec<bool>], catalog: &mut Catalog) -> Result<Layout, String> {
        let (mut extras, connected, mut listed) = extras(text)?;
        if !gone.is_empty() {
            if gone.len() != listed.len() || gone.iter().map(Vec::len).sum::<usize>() != extras.len() {
                return Err("the document has other components than were left out of".into());
            }
            for (body, left) in listed.iter_mut().enumerate() {
                left.0 = gone[..body].iter().flatten().filter(|out| !**out).count();
            }
            let mut out = gone.iter().flatten();
            extras.retain(|_| out.next() == Some(&false));
        }
        if listed.len() != plan.bodies.len() {
            return Err(format!("the document has {} bodies and the plan {}", listed.len(), plan.bodies.len()));
        }
        for (index, chip) in plan.chips.iter().enumerate() {
            if let Some(extra) = listed.get(chip.body).and_then(|body| extras.get_mut(body.0 + chip.component)) {
                extra.chip = Some(index);
            }
        }
        // The original's loader takes bodies and components as the
        // document has them, except where it drops one; what would make
        // it drop one refuses the vehicle.
        //
        // Each body's work needs no other body's: with threads to spare
        // ([`crate::par`]) the bodies are worked on side by side, the
        // largest first, and come out in their order, the error that of
        // the first body with one, as one after the other.
        let order = || crate::par::largest_first(plan.bodies.len(), |b| plan.bodies[b].components.len());
        let made = crate::par::map_with(catalog, plan.bodies.len(), order, Catalog::clone, |catalog, index| -> Result<Body, String> {
            let body = &plan.bodies[index];
            let (first, upright) = listed[index];
            let end = listed.get(index + 1).map_or(extras.len(), |next| next.0);
            if end - first != body.components.len() {
                return Err(format!("the document has {} components in a body and the plan {}", end - first, body.components.len()));
            }
            if body.components.is_empty() {
                return Err("a body of the vehicle has no components: the original takes it out and puts the last body in its place".into());
            }
            if !upright {
                return Err("a body starts turned or moved against the others (initial_local_transform)".into());
            }
            let mut kinds: Vec<Arc<ComponentDefinition>> = Vec::with_capacity(body.components.len());
            let mut plates = vec![[0u32; 2]; body.components.len()];
            for (place, component) in body.components.iter().enumerate() {
                let kind = catalog.get(&component.definition)?;
                let class = kind.class;
                if !(DAMAGE_ONLY.contains(&class) || TABLED.contains(&class) || [CLASS_SIGN, CLASS_PANEL, CLASS_MICROPROCESSOR, CLASS_LUA].contains(&class)) {
                    return Err(format!("{:?} is of class {class}, whose state was never checked", &*component.definition));
                }
                if class == 48 && kind.logic_gate_subtype == 8 {
                    return Err(format!("{:?} is a hose pulley, whose fluid network was never checked", &*component.definition));
                }
                if class == CLASS_MICROPROCESSOR {
                    // A microprocessor the document says nothing about
                    // would, from the way the original's reader is built,
                    // be as it is made - two cells by two, nothing inside,
                    // nothing to connect, 8 bytes of state. That was not
                    // read to the end, and a wrong guess garbles every
                    // component after it, so such a vehicle is left
                    // without a layout. It comes up when a microprocessor
                    // of a workbench vehicle could not be read. A width
                    // or a length that is not stated is 0, and the plate
                    // has no cell then.
                    let Some(chip) = extras[first + place].chip else {
                        return Err("a microprocessor came without what it is made of".into());
                    };
                    plates[place] = [plan.chips[chip].width, plan.chips[chip].length];
                }
                kinds.push(kind);
            }
            let grid = {
                let _z = crate::prof::zone(crate::prof::Zone::ReadGrid);
                Grid::of(&body.components, &kinds, &plates)?
            };
            Ok(Body { components: &body.components, kinds, grid, first, plates })
        });
        let bodies: Vec<Body> = made.into_iter().collect::<Result<_, _>>()?;
        overlaps(&bodies)?;
        joints(&bodies)?;

        // The networks of each body, and the spaces it closes in.
        let runs = catalog.hull_runs();
        let each = crate::par::map(bodies.len(), order, |index| -> Result<_, String> {
            let body = &bodies[index];
            let timed = crate::prof::zone(crate::prof::Zone::ReadInside);
            let run = HullRuns::run(runs.as_deref(), body.components, &body.plates, || volumes::run(body.components, &body.kinds, &body.plates, &body.grid))?;
            let (found, inside, fire) = volumes::with_inside_of(&run)?;
            let objects = volumes::door_objects(body.components, &body.kinds, &body.grid)?;
            let (portals, cells) = volumes::portals(&run, &objects)?;
            drop(timed);
            let _z = crate::prof::zone(crate::prof::Zone::ReadNetworks);
            let mouths = volumes::mouths(body.components, &body.kinds, &inside);
            let heaters = volumes::heaters(body.components, &body.kinds, &inside);
            let reactors = volumes::reactors(body.components, &body.kinds, &inside);
            let temperature_probes = volumes::temperature_probes(body.components, &body.kinds, &inside);
            let fluid = body.grid.networks(body.components, &body.kinds, 2, 3)?;
            let torque = body.grid.networks(body.components, &body.kinds, 1, 2)?;
            let coupled = body.grid.engines(body.components, &body.kinds)?;
            Ok((found, std::sync::Arc::new(fire), mouths, heaters, reactors, temperature_probes, (fluid, torque, coupled), (objects, portals, cells)))
        });
        let mut networks: Vec<(usize, usize, Coupled)> = Vec::with_capacity(bodies.len());
        let mut spaces: Vec<Vec<volumes::Found>> = Vec::with_capacity(bodies.len());
        let mut mouths: Vec<Vec<(u32, u32)>> = Vec::with_capacity(bodies.len());
        let mut heaters: Vec<Vec<(u32, u32)>> = Vec::with_capacity(bodies.len());
        let mut reactors: Vec<Vec<(u32, u32)>> = Vec::with_capacity(bodies.len());
        let mut temperature_probes: Vec<Vec<(u32, u32)>> = Vec::with_capacity(bodies.len());
        let mut fires = Vec::with_capacity(bodies.len());
        let mut objects = Vec::with_capacity(bodies.len());
        let mut portals = Vec::with_capacity(bodies.len());
        let mut inside = Vec::with_capacity(bodies.len());
        for body in each {
            let (found, fire, m, h, r, t, n, (o, p, c)) = body?;
            objects.push(o);
            portals.push(p);
            inside.push(c);
            spaces.push(found);
            fires.push(fire);
            mouths.push(m);
            heaters.push(h);
            reactors.push(r);
            temperature_probes.push(t);
            networks.push(n);
        }
        // The hull's panel mounts (`sub_1403C5CF0` with the door objects, per
        // body in `sub_1403B90E0`), then the panels paired across bodies
        // (`sub_1403D3950`, after every body's hull).
        let each = crate::par::map(bodies.len(), order, |index| -> Result<_, String> {
            let body = &bodies[index];
            volumes::panel_mounts(body.components, &body.kinds, &body.grid)
        });
        let mut mounts = Vec::with_capacity(bodies.len());
        for body in each {
            mounts.push(body?);
        }
        let panels = crate::custom_door::pair(&objects, &mut mounts);
        let mut door_seals = Vec::new();
        for (b, of_body) in objects.iter().enumerate() {
            for (d, object) in of_body.iter().enumerate().filter(|(_, o)| o.custom) {
                let panel = panels[b][d].map(|(pb, m)| (pb, &mounts[pb as usize][m as usize]));
                door_seals.push(crate::custom_door::Seal::of(b as u32, d as u32, object, panel));
            }
        }

        // Each kind of network for all bodies, body after body.
        let mut layout = Layout { door_seals, door_objects: objects, panel_mounts: mounts, portals, inside, fire: fires, ..Layout::default() };
        let block = &mut layout.block;
        let mut island = |block: &mut Vec<u8>, kind: Network, len: usize| {
            let at = block.len();
            block.resize(at + len, 0);
            layout.islands.push(Island { kind, at, len });
            at
        };
        for of_body in &networks {
            for _ in 0..of_body.0 {
                let at = island(block, Network::Fluid, 64);
                put(block, at + 4, 20.0);
            }
        }
        for of_body in &networks {
            for _ in 0..of_body.1 {
                island(block, Network::Torque, 4);
            }
        }
        for of_body in &networks {
            for has_cylinders in &of_body.2.engines {
                // Its temperature is that of its cylinders' network.
                let at = island(block, Network::Engine, 12);
                if *has_cylinders {
                    put(block, at + 8, 20.0);
                }
            }
        }
        for of_body in &networks {
            for coolant in &of_body.2.manifolds {
                let at = island(block, Network::Manifold, 68);
                put(block, at, 20.0);
                put(block, at + 4, *coolant);
                put(block, at + 8, 20.0);
                put(block, at + 16, *coolant);
            }
        }
        // A steam engine's networks start empty (`sub_1403C5570`).
        for of_body in &networks {
            for _ in 0..of_body.2.coal {
                island(block, Network::Coal, 324);
            }
        }
        for of_body in &networks {
            for _ in 0..of_body.2.pistons {
                island(block, Network::Piston, 12);
            }
        }
        for of_body in &networks {
            for fuel in &of_body.2.rockets {
                // How much fuel there is to burn; the factor that goes
                // with it is not known.
                let at = island(block, Network::Rocket, 16);
                block[at + 8..at + 12].copy_from_slice(&fuel.to_le_bytes());
            }
        }

        // Then the components, body after body, each body's volumes
        // ahead of them: empty and at 20 degrees, as the original makes
        // them.
        for (body_index, body) in bodies.iter().enumerate() {
            let first = layout.volumes.len() as u32;
            for (component, volume) in &mouths[body_index] {
                layout.mouths.push((body_index as u32, *component, first + volume));
            }
            for (component, volume) in &heaters[body_index] {
                layout.heaters.push((body_index as u32, *component, first + volume));
            }
            for (component, volume) in &reactors[body_index] {
                layout.reactors.push((body_index as u32, *component, first + volume));
            }
            for (component, volume) in &temperature_probes[body_index] {
                layout.temperature_probes.push((body_index as u32, *component, first + volume));
            }
            for found in &spaces[body_index] {
                let at = layout.block.len();
                layout.block.resize(at + 64, 0);
                put(&mut layout.block, at + 4, 20.0);
                layout.volumes.push(Volume { body: body_index as u32, at, len: 64, source: found.source, cells: found.cells });
                let shape = &found.shape;
                let middle = |axis: usize| if shape.weight > 0 { (shape.sum[axis] as f64 / shape.weight as f64) as f32 * crate::definition::VOXEL } else { 0.0 };
                layout.compartments.push(Compartment {
                    body: body_index as u32,
                    at,
                    cells: found.cells,
                    halves: shape.halves,
                    centre: [middle(0), middle(1), middle(2)],
                    low: shape.low,
                    high: shape.high,
                    walls: shape.walls,
                });
            }
            layout.starts.push(layout.components.len() as u32);
            for (index, kind) in body.kinds.iter().enumerate() {
                let extra = &extras[body.first + index];
                let (at, first) = (layout.block.len(), layout.fields.len());
                let class = kind.class;
                if class == crate::logic::hook::CLASS_ROPE_HOOK && kind.logic_gate_subtype == crate::logic::hook::subtypes::SAIL {
                    layout.sail_colours.push((body_index as u32, index as u32, extra.colour));
                }
                // What a microprocessor is made of; none comes this far
                // without.
                let chip = if class == CLASS_MICROPROCESSOR { extra.chip.map(|chip| &plan.chips[chip]) } else { None };
                // A microprocessor's parts come before everything else of it.
                if let Some(chip) = chip {
                    for field in chip.state()? {
                        let kind = match field.value {
                            Value::Bool => Kind::Bool,
                            Value::Number => Kind::F32,
                            Value::Word => Kind::U32,
                            _ => Kind::Composite,
                        };
                        layout.push(field.name, kind);
                    }
                }
                layout.push("damage", Kind::U32);
                if class == CLASS_MICROPROCESSOR {
                    // One for each node that gets a connection, which not
                    // every node does; in the order they are written.
                    for slot in chip.map(|chip| chip.slots()).unwrap_or_default() {
                        match (slot.kind, slot.is_output) {
                            (0, false) => layout.push("ib", Kind::SlotBool),
                            (0, true) => layout.push("ob", Kind::SlotBool),
                            (1, false) => layout.push("if", Kind::SlotFloat),
                            (1, true) => layout.push("of", Kind::SlotFloat),
                            (_, false) => layout.push("ic", Kind::SlotComposite),
                            (_, true) => layout.push("oc", Kind::SlotComposite),
                        };
                    }
                    layout.push("damage_counter", Kind::U32);
                } else if class == CLASS_SIGN {
                    // A sign that lights up; the plain one has no state.
                    if kind.flags & 0x40_0000 == 0 {
                        let slot = layout.push("input_on_off", Kind::SlotBool);
                        if extra.slots.1 == 1 && connected[extra.slots.0] {
                            layout.block[slot] = 1;
                        }
                        layout.push("input_electric", Kind::Electric);
                        layout.push("value_bool", Kind::Bool);
                    }
                } else if class == CLASS_PANEL {
                    // What each of its four instruments shows - a panel
                    // of another `composite_type` than 2 has none - then
                    // its slots in the order of its list.
                    for _ in 0..if kind.composite_type == 2 { 4 } else { 0 } {
                        layout.push("val_float", Kind::F32);
                        layout.push("val_bool", Kind::Bool);
                        layout.push("val_bits", Kind::U32);
                    }
                    let slots = [("input_value", Kind::SlotComposite), ("output_value", Kind::SlotComposite), ("input_bool", Kind::SlotBool)];
                    for (place, (name, kind)) in slots.into_iter().enumerate() {
                        let slot = layout.push(name, kind);
                        if extra.slots.1 == 3 && connected[extra.slots.0 + place] {
                            layout.block[slot] = 1;
                        }
                    }
                    layout.push("input_electric", Kind::Electric);
                    layout.push("light_is_on", Kind::Bool);
                    layout.push("damage_counter", Kind::U32);
                } else if class == CLASS_LUA {
                    // For every node a slot, by kind (`sub_14029ED40`).
                    let nodes = |out: bool, wanted: u32| kind.nodes.iter().filter(|n| n.is_output == out && n.kind == wanted).count();
                    let logic = [(false, 0), (false, 1), (false, 5), (true, 0), (true, 1), (true, 5)];
                    let kinds = [Kind::SlotBool, Kind::SlotFloat, Kind::SlotComposite];
                    let mut listed = connected[extra.slots.0..extra.slots.0 + extra.slots.1].iter();
                    for (k, (out, wanted)) in logic.into_iter().enumerate() {
                        for _ in 0..nodes(out, wanted) {
                            let slot = layout.push(["ib", "if", "ic", "ob", "of", "oc"][k], kinds[k % 3]);
                            if listed.next() == Some(&true) {
                                layout.block[slot] = 1;
                            }
                        }
                    }
                    let every = |wanted: u32| kind.nodes.iter().filter(|n| n.kind == wanted).count();
                    for _ in 0..every(2) {
                        let at = layout.push("slot_torque", Kind::Torque);
                        put(&mut layout.block, at + 16, 1.0);
                        put(&mut layout.block, at + 20, 1.0);
                    }
                    for _ in 0..every(3) {
                        layout.push("slot_fluid", Kind::Fluid);
                    }
                    for _ in 0..every(4) {
                        layout.push("slot_electric", Kind::Electric);
                    }
                    for _ in 0..4 {
                        let at = layout.push("fluid_volume", Kind::Volume);
                        put(&mut layout.block, at + 4, 20.0);
                    }
                    layout.push("lua_kept", Kind::Raw(6));
                } else if TABLED.contains(&class) {
                    let table = classes::state_fields(class).ok_or_else(|| format!("class {class} has no table of its state"))?;
                    // Which of the document's slots each of the table's is,
                    // looked up only when one of them is connected at all.
                    let listed = &connected[extra.slots.0..extra.slots.0 + extra.slots.1];
                    let kept = if listed.contains(&true) { classes::slots_kept_as(&classes::Sort::of(kind), listed.len()) } else { None };
                    let turns = kind.flags & 0x4_0000 != 0;
                    let weapon = (class == CLASS_WEAPON)
                        .then(|| weapon_spawn_fields(kind, extra, body.components[index].position))
                        .transpose()?;
                    let mut composites = 0;
                    let mut storage = 0usize;
                    for field in table {
                        let wanted = match (class, field.name) {
                            // A light that can be turned writes its composite
                            // slot a second time, and where it points.
                            (10 | 11, "input_composite") => {
                                composites += 1;
                                composites == 1 || turns
                            }
                            (10 | 11 | 16, "pivot") | (16, "input_composite") => turns,
                            (16, "output_composite") => kind.logic_gate_type == 48,
                            (16, "rail_node_state") => kind.logic_gate_type == 46,
                            _ => true,
                        };
                        if !wanted {
                            continue;
                        }
                        let at = layout.push(field.name, field.kind);
                        let block = &mut layout.block;
                        let is_connected = || {
                            let place = kept.as_ref()?.iter().position(|slot| Some(*slot) == field.slot)?;
                            listed.get(place).copied()
                        };
                        match (field.kind, field.name) {
                            (Kind::SlotBool | Kind::SlotFloat | Kind::SlotComposite | Kind::SlotSignal, _) => {
                                if is_connected() == Some(true) {
                                    block[at] = 1;
                                }
                            }
                            (Kind::Torque, _) => {
                                put(block, at + 16, 1.0);
                                put(block, at + 20, 1.0);
                            }
                            (Kind::Volume, name) => {
                                put(block, at + 4, 20.0);
                                if class == CLASS_FLUID && name == "contained_volume" {
                                    fill(&mut block[at..at + 64], kind, extra);
                                }
                            }
                            // The weapon's bind/reset sets these before its first state.
                            (Kind::I32, "ammo_type") if class == CLASS_WEAPON => block[at..at + 4].copy_from_slice(&weapon.expect("weapon class").0.to_le_bytes()),
                            (Kind::I32, "ammo_damage") if class == CLASS_WEAPON => block[at..at + 4].copy_from_slice(&weapon.expect("weapon class").1.to_le_bytes()),
                            (Kind::U32, "rng") if class == CLASS_WEAPON => block[at..at + 4].copy_from_slice(&weapon.expect("weapon class").2.to_le_bytes()),
                            // The loader's fill of the ammunition (`sub_1403C8C10`).
                            (Kind::U32, "ammo_loaded") if class == CLASS_WEAPON => block[at..at + 4].copy_from_slice(&weapon.expect("weapon class").3.to_le_bytes()),
                            (Kind::U32, "ammo_storage") if class == CLASS_WEAPON => {
                                let held = weapon.expect("weapon class").4.get(storage).copied().unwrap_or(0);
                                block[at..at + 4].copy_from_slice(&held.to_le_bytes());
                                storage += 1;
                            }
                            // Original class-24 reset `sub_140301A60` copies
                            // interactive_default_state (+2356) to the live
                            // input_interactive byte (+2357) before state send.
                            (Kind::Bool, "input_interactive") if class == CLASS_FLUID => {
                                block[at] = u8::from(plan.drive(body_index, index).interactive_default_state);
                            }
                            // Set until the loader has filled what it fills.
                            (Kind::Bool, "spawner_pending") => block[at] = u8::from(!matches!(kind.water_component_type, 7 | 8 | 9 | 20)),
                            (Kind::Bool, "is_attracting") if class == 17 => block[at] = 1,
                            // What the serializers of these classes take as
                            // the value a new one has: they leave it out of
                            // the text form when it is that.
                            (Kind::Bool, "fluid_spawner_pending") if class == CLASS_STEAM => block[at] = 1,
                            (Kind::F32, "temperature") if class == CLASS_STEAM => put(block, at, 20.0),
                            (Kind::U32, "last_active_tick") if class == 63 => block[at..at + 4].copy_from_slice(&u32::MAX.to_le_bytes()),
                            // Every blade of a rotor or propeller whole: its
                            // bind writes all ones (`sub_140251D30`,
                            // 0x140251E7A), after whatever was read. Clients
                            // draw only the blades whose bit is set.
                            (Kind::U32, "active_rotors") if class == 2 => block[at..at + 4].copy_from_slice(&u32::MAX.to_le_bytes()),
                            (Kind::U32, "current_tick") if class == 63 => block[at..at + 4].copy_from_slice(&1u32.to_le_bytes()),
                            (Kind::Raw(128), "well_head_constraint_transform") => {
                                for diagonal in 0..4 {
                                    block[at + 40 * diagonal..at + 40 * diagonal + 8].copy_from_slice(&1.0f64.to_le_bytes());
                                }
                            }
                            // A holder of equipment comes with its item,
                            // and the item with its uses and its charge
                            // (`sub_1402A9230`; `crate::item`).
                            (Kind::I32, "item") if class == CLASS_HOLDER => {
                                block[at..at + 4].copy_from_slice(&kind.inventory_default_item.to_le_bytes());
                                for voxel in &kind.voxels {
                                    layout.holders.insert((body_index as u32, body.components[index].place(voxel.position)), at);
                                }
                            }
                            (Kind::F32, "oxygen") if class == CLASS_HOLDER => {
                                put(block, at, item::kind(kind.inventory_default_item).map_or(0.0, |k| k.charge));
                            }
                            (Kind::I32, "uses") if class == CLASS_HOLDER => {
                                let uses = item::kind(kind.inventory_default_item).map_or(0, |k| k.uses);
                                block[at..at + 4].copy_from_slice(&uses.to_le_bytes());
                            }
                            (Kind::Rgba, "color") if class == CLASS_HOLDER => block[at..at + 4].copy_from_slice(&extra.colour),
                            (Kind::F32, "trim0") if class == 1 => put(block, at, extra.trims[0]),
                            (Kind::F32, "trim1") if class == 1 => put(block, at, extra.trims[1]),
                            (Kind::F32, "trim2") if class == 1 => put(block, at, extra.trims[2]),
                            (Kind::F32, "trim3") if class == 1 => put(block, at, extra.trims[3]),
                            _ => {}
                        }
                    }
                }
                layout.components.push(Part {
                    body: body_index as u32,
                    component: index as u32,
                    class,
                    at,
                    len: layout.block.len() - at,
                    fields: (first as u32, (layout.fields.len() - first) as u32),
                });
            }
        }
        if layout.block.len() > u32::MAX as usize {
            return Err("the state is too large".into());
        }
        Ok(layout)
    }

    /// Adds a field at the end of the block; where it is.
    fn push(&mut self, name: &'static str, kind: Kind) -> usize {
        let at = self.block.len();
        self.fields.push(Field { name, kind, at: at as u32 });
        self.block.resize(at + kind.size(), 0);
        at
    }

    /// Where the field `name` of the component `part` (an index into
    /// [`Layout::components`]) is in the block, and what it is. The names
    /// are the original's, as in
    /// `reference/notes/vehicle_state_layout.md`, 3.3; `damage` is every
    /// component's first.
    pub fn field(&self, part: usize, name: &str) -> Option<(usize, Kind)> {
        self.field_nth(part, name, 0)
    }

    /// The same for the `nth` field of that name, counted from 0. Some
    /// names come more than once: a button's `output_float` is a slot and
    /// then the number shown, a seat has eight `value` and `axis_input`,
    /// a microprocessor an `ib` for each of its on/off inputs.
    pub fn field_nth(&self, part: usize, name: &str, nth: usize) -> Option<(usize, Kind)> {
        self.fields(part).filter(|(n, _, _)| *n == name).nth(nth).map(|(_, at, kind)| (at, kind))
    }

    /// The fields of a component in the block's order: name, place in the
    /// block, kind.
    pub fn fields(&self, part: usize) -> impl Iterator<Item = (&'static str, usize, Kind)> + '_ {
        let (first, count) = self.components.get(part).map_or((0, 0), |p| p.fields);
        self.fields[first as usize..(first + count) as usize].iter().map(|f| (f.name, f.at as usize, f.kind))
    }

    /// Where in the block the item (22 bytes, [`item::Item`]) is of the
    /// holder of equipment that has a voxel in the cell `voxel` of the
    /// body `body` - what a player who takes from it or puts into it
    /// points at (event 32, `sub_1403BB080`).
    pub fn holder_at(&self, body: u32, voxel: [i32; 3]) -> Option<usize> {
        self.holders.get(&(body, voxel)).copied()
    }

    /// All of [`Layout::holder_at`]: the body and a cell of a holder,
    /// where its item is.
    pub fn holders(&self) -> &HashMap<(u32, [i32; 3]), usize> {
        &self.holders
    }

    /// The index in [`Layout::components`] of a component of the vehicle.
    pub fn part(&self, body: u32, component: u32) -> Option<usize> {
        let first = *self.starts.get(body as usize)? as usize;
        let end = self.starts.get(body as usize + 1).map_or(self.components.len(), |next| *next as usize);
        ((component as usize) < end - first).then_some(first + component as usize)
    }
}

/// The class-44 bind/reset values from `sub_140337070` and
/// `sub_140337C50`, after the constructor's `ammo_type = 7`; then the
/// loader's fill of the ammunition (`sub_1403C8C10`; what a career world
/// pays for it is [`crate::logic::weapon::Weapons::pay_for_fill`]): a drum
/// full of the kind `property_ammo_damage` unless that is 5 (none), its
/// capacity halved for ammunition 8 and a fifth for 9; a launcher full; a
/// large belt part (class 4 to 6) with a round unless the kind is 5.
fn weapon_spawn_fields(kind: &ComponentDefinition, extra: &Extra, [x, y, z]: [i32; 3]) -> Result<(i32, i32, u32, u32, [u32; 5]), String> {
    // `unk_140A8A480`: the second word of each 13-word class record.
    const AMMO_BY_CLASS: [i32; 7] = [6, 7, 8, 9, 12, 13, 14];
    let from_class = || AMMO_BY_CLASS.get(kind.weapon_class as usize).copied()
        .ok_or_else(|| format!("weapon class {} has no original ammo table entry", kind.weapon_class));
    let mut ammo_type = 7;
    if matches!(kind.weapon_type, 2 | 5) || (kind.weapon_type == 3 && (kind.weapon_class as i32) >= 4) {
        ammo_type = from_class()?;
    }
    let mut ammo_damage = 1;
    if kind.weapon_type == 5 {
        if kind.weapon_class == 1 {
            ammo_type = extra.property_ammo_type;
        }
        ammo_damage = extra.property_ammo_damage;
    } else if kind.weapon_type == 3 && (kind.weapon_class as i32) >= 4 {
        ammo_damage = extra.property_ammo_damage;
    }
    let seed = (x as u32).wrapping_mul(7)
        .wrapping_add((y as u32).wrapping_mul(11))
        .wrapping_add((z as u32).wrapping_mul(13))
        .wrapping_add(31744);
    let (mut loaded, mut storage) = (0u32, [0u32; 5]);
    match kind.weapon_type {
        5 if extra.property_ammo_damage != 5 => {
            let capacity = match extra.property_ammo_type {
                8 => kind.weapon_ammo_capacity >> 1,
                9 => kind.weapon_ammo_capacity / 5,
                _ => kind.weapon_ammo_capacity,
            };
            if let Some(slot) = usize::try_from(extra.property_ammo_damage).ok().and_then(|k| storage.get_mut(k)) {
                *slot = capacity;
            }
        }
        6 => loaded = kind.weapon_ammo_capacity,
        // `sub_14033E900` costs every ammunition at least 1: always loaded.
        3 if (kind.weapon_class as i32) >= 4 && extra.property_ammo_damage != 5 => loaded = 1,
        _ => {}
    }
    Ok((ammo_type, ammo_damage, seed % 30, loaded, storage))
}

fn put(block: &mut [u8], at: usize, value: f32) {
    block[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

/// What the loader puts into a part of the fluid class
/// (`sub_1403C85E0`): `volume` is its first record of 64 bytes - total,
/// temperature, radiation, thirteen fluids.
fn fill(volume: &mut [u8], kind: &ComponentDefinition, extra: &Extra) {
    let cells = kind.voxels.len() as f32;
    let mut add = |fluid: usize, amount: f32| {
        for at in [0, 12 + 4 * fluid] {
            let now = f32::from_le_bytes(volume[at..at + 4].try_into().expect("4 bytes"));
            put(volume, at, now + amount);
        }
    };
    match kind.water_component_type {
        // Radiators and heat sinks are full of fresh water.
        9 => add(0, cells),
        // Tanks. One built for gas holds air where another holds diesel.
        8 | 20 => {
            let capacity = 1.5625 * cells;
            let is_gas_tank = kind.water_component_type == 20;
            // Diesel is what a tank holds that says nothing.
            let fluid = match extra.fluid_type.unwrap_or(1) {
                1 if is_gas_tank => 3,
                fluid => fluid,
            };
            // Fuel is not the loader's to give, and it is not known whose.
            if fluid == 1 || fluid == 2 || fluid > 12 {
                return;
            }
            let mut amount = capacity * extra.fluid_fill * 0.99;
            let mut air = capacity / 60.0;
            if matches!(fluid, 3 | 4 | 7 | 10 | 11 | 12) {
                air = 0.0;
                if !is_gas_tank {
                    amount /= 60.0;
                }
            }
            // Air is kept as what it is made of.
            for (fluid, amount) in [(fluid as usize, amount), (3, air)] {
                if fluid == 3 {
                    add(11, amount * 0.7896);
                    add(10, amount * 0.21);
                    add(4, amount * 0.0004);
                } else {
                    add(fluid, amount);
                }
            }
        }
        _ => {}
    }
}

/// Parses the base colour with the original reader's strtoul prefix rules and RGBA byte order.
fn base_colour(value: Option<&str>) -> [u8; 4] {
    // The base reader appends FF, limits this to eight bytes, and uses
    // strtoul(..., 16). Keep its prefix parsing and byte order.
    let value = value.unwrap_or("FFFFFF").as_bytes();
    let copied = value.len().min(8);
    let mut text = [0u8; 8];
    text[..copied].copy_from_slice(&value[..copied]);
    let appended = 2.min(8 - copied);
    text[copied..copied + appended].copy_from_slice(&b"FF"[..appended]);
    let len = value.len().saturating_add(2).min(8);

    let mut i = 0;
    while i < len && text[i].is_ascii_whitespace() {
        i += 1;
    }
    let negative = if i < len && matches!(text[i], b'-' | b'+') {
        let negative = text[i] == b'-';
        i += 1;
        negative
    } else {
        false
    };
    if i + 2 < len && text[i] == b'0' && matches!(text[i + 1], b'x' | b'X') && text[i + 2].is_ascii_hexdigit() {
        i += 2;
    }
    let digits = i;
    let mut packed = 0u32;
    while i < len {
        let digit = match text[i] {
            b'0'..=b'9' => u32::from(text[i] - b'0'),
            b'a'..=b'f' => u32::from(text[i] - b'a' + 10),
            b'A'..=b'F' => u32::from(text[i] - b'A' + 10),
            _ => break,
        };
        packed = packed.wrapping_mul(16).wrapping_add(digit);
        i += 1;
    }
    if i == digits {
        packed = 0;
    } else if negative {
        packed = packed.wrapping_neg();
    }
    [(packed >> 24) as u8, (packed >> 16) as u8, (packed >> 8) as u8, packed as u8]
}

/// Reads out of a vehicle's document what [`Layout::of`] needs beyond the
/// plan: for each component of the bodies in order its [`Extra`], then
/// whether each slot of all the lists is connected, then for each body
/// its first component among all and whether it starts where the
/// vehicle's grid is. What microprocessors are made of is the plan's.
fn extras(text: &str) -> Result<(Vec<Extra>, Vec<bool>, Vec<(usize, bool)>), String> {
    let (mut extras, mut connected): (Vec<Extra>, Vec<bool>) = (Vec::new(), Vec::new());
    let mut bodies: Vec<(usize, bool)> = Vec::new();
    xml::walk(text, |path, tag| {
        match (path, tag.name) {
            (["vehicle", "bodies"], "body") => bodies.push((extras.len(), true)),
            (["vehicle", "bodies", "body"], "initial_local_transform") => {
                // Attributes are named by row and column; those left out
                // are the identity's.
                let is_identity = tag.attributes.iter().all(|(name, value)| match name.as_bytes() {
                    [row @ b'0'..=b'3', column @ b'0'..=b'3'] => value.trim().parse() == Ok(if row == column { 1.0f32 } else { 0.0 }),
                    _ => false,
                });
                bodies.last_mut().expect("inside a body").1 &= is_identity;
            }
            _ => {}
        }
        let [ "vehicle", "bodies", "body", "components", within @ ..] = path else { return Ok(()) };
        let [_, within @ ..] = within else {
            extras.push(Extra { slots: (connected.len(), 0), colour: [255; 4], fluid_fill: 1.0, property_ammo_type: 7, ..Extra::default() });
            return Ok(());
        };
        let extra = extras.last_mut().expect("inside a component");
        match (within, tag.name) {
            ([], "o") => {
                extra.colour = base_colour(tag.get("bc"));
                extra.fluid_type = tag.get("fluid_type").and_then(|t| t.trim().parse().ok());
                extra.fluid_fill = tag.number("fluid_fill", 1.0)?;
                extra.property_ammo_type = tag.number("property_ammo_type", 7)?;
                extra.property_ammo_damage = tag.number("property_ammo_damage", 0)?;
            }
            (["o", "logic_slots"], "slot") => {
                connected.push(tag.number("editor_connected", 0i32)? != 0);
                extra.slots.1 += 1;
            }
            (["o"], "trim_x_display") => extra.trims[0] = tag.number("value", 0.0)?,
            (["o"], "trim_y_display") => extra.trims[1] = tag.number("value", 0.0)?,
            (["o"], "trim_z_display") => extra.trims[2] = tag.number("value", 0.0)?,
            (["o"], "trim_w_display") => extra.trims[3] = tag.number("value", 0.0)?,
            _ => {}
        }
        Ok(())
    })?;
    Ok((extras, connected, bodies))
}

/// Which way an orientation of a definition faces.
fn facing(orientation: u32) -> [i32; 3] {
    match orientation {
        1 => [-1, 0, 0],
        2 => [0, 1, 0],
        3 => [0, -1, 0],
        4 => [0, 0, 1],
        5 => [0, 0, -1],
        _ => [1, 0, 0],
    }
}

/// A direction of a component's definition in the body's grid.
fn turned(component: &ComponentPlan, direction: [i32; 3]) -> [i32; 3] {
    component.turn(direction)
}

fn step(from: [i32; 3], by: [i32; 3]) -> [i32; 3] {
    [from[0] + by[0], from[1] + by[1], from[2] + by[2]]
}

fn against(direction: [i32; 3]) -> [i32; 3] {
    direction.map(i32::wrapping_neg)
}

/// One body of the vehicle being laid out.
struct Body<'a> {
    components: &'a [ComponentPlan],
    kinds: Vec<Arc<ComponentDefinition>>,
    grid: Grid,
    /// Where its components begin among those of all bodies.
    first: usize,
    /// For each component the width and length it has as a
    /// microprocessor.
    plates: Vec<[u32; 2]>,
}

/// The two classes whose parts come in halves, one in each of two bodies:
/// pivots, pistons and the like, and winches.
const JOINTS: [u32; 2] = [7, 20];

/// Refuses a vehicle with a part of several voxels in a cell that another
/// body has a part in: the original takes such a part out
/// (`reference/notes/vehicle_state_layout.md`, 8.3). The bodies share one
/// grid as long as none starts with a place of its own.
fn overlaps(bodies: &[Body]) -> Result<(), String> {
    if bodies.len() < 2 {
        return Ok(());
    }
    for (index, body) in bodies.iter().enumerate() {
        for (component, kind) in body.components.iter().zip(&body.kinds) {
            if kind.voxels.len() < 2 || kind.class == CLASS_MICROPROCESSOR {
                continue;
            }
            for voxel in &kind.voxels {
                let cell = component.place(voxel.position);
                if bodies.iter().enumerate().any(|(other, body)| other != index && body.grid.cells.contains(cell)) {
                    return Err(format!("{:?} reaches into the cell {cell:?} of another body: the original takes it out", &*component.definition));
                }
            }
        }
    }
    Ok(())
}

/// Refuses a vehicle with half a joint: the original takes out a half
/// whose other half is not in the cell it names, and a second half that
/// no first half names (8.4 of the same note).
fn joints(bodies: &[Body]) -> Result<(), String> {
    let is_half = |kind: &ComponentDefinition, first: bool| JOINTS.contains(&kind.class) && (kind.flags & 0x40 != 0) == first;
    let mut held: Vec<(usize, usize)> = Vec::new();
    for body in bodies {
        for (component, kind) in body.components.iter().zip(&body.kinds) {
            if !is_half(kind, true) {
                continue;
            }
            // The first body in order with anything in that cell.
            let cell = component.place(kind.voxel_location_child);
            let found = bodies.iter().enumerate().find_map(|(index, body)| body.grid.owner(cell).map(|owner| (index, owner)));
            match found {
                Some((index, owner)) if is_half(&bodies[index].kinds[owner], false) && !held.contains(&(index, owner)) => held.push((index, owner)),
                _ => return Err(format!("{:?} is one half of a joint, and its other half is not at {cell:?}", &*component.definition)),
            }
        }
    }
    let seconds: usize = bodies.iter().map(|body| body.kinds.iter().filter(|kind| is_half(kind, false)).count()).sum();
    if seconds != held.len() {
        return Err("the vehicle has the second half of a joint without its first".into());
    }
    Ok(())
}

/// The cells of one body that displace water, as the original's hull
/// generator has them, each with how many halves of it count (1 or 2; see
/// `volumes::displacing`). `plates` has for each component the width and
/// length it has as a microprocessor. An error where the original would
/// drop a component or not come to an end.
pub fn displacing(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]]) -> Result<Vec<([i32; 3], u8)>, String> {
    let grid = Grid::of(components, kinds, plates)?;
    volumes::displacing(components, kinds, plates, &grid)
}

/// The faces of one body's skin, as the original's hull generator has them
/// (see `volumes::skin`): by cell, a bit for each of the 58 types of face.
pub fn skin(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]]) -> Result<Vec<([i32; 3], u64)>, String> {
    let grid = Grid::of(components, kinds, plates)?;
    volumes::skin(components, kinds, plates, &grid)
}

/// What the hull generator gives one body's water (`read_water.md` 1, 2.1,
/// 3.1, 7.5), from one run of it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Water {
    /// [`displacing`]: the inside cells, each with its halves (`B+32`).
    pub displaced: Vec<([i32; 3], u8)>,
    /// [`skin`]: the faces of the outside, by cell, a bit for each of the
    /// 58 types (`B+208`; their areas summed are `B+1944`).
    pub faces: Vec<([i32; 3], u64)>,
    /// Whether a face looking down (the grid's -z, after the component's
    /// rotation) was entered (`B+1556`; `read_water.md` 7.3).
    pub down: bool,
    /// How many entries the voxel lists of the body's components have,
    /// solid or not, of the components turned onto the axes only (`n` of
    /// `B+1948`: raised at 0x140395c22 inside the test of `sub_140239780`
    /// at 0x140395b99 [D]).
    pub entries: usize,
    /// The cells of the body's closed compartments ([`compartments`]),
    /// sorted, with which of them it is: a body whose centre lies in one is
    /// carried (7.5).
    pub compartments: Vec<([i32; 3], u32)>,
    /// How many components the body has (the ring `body+1008`'s count
    /// `+1024`, which `sub_1403BA8B0` raises; `body+936` in v1.15.33): only
    /// a body with more of them carries another (7.5).
    pub components: usize,
    /// Whole cells of volumes marked by class-24 type-19 physics_flooder;
    /// collision only, with no added mass or water displacement.
    pub collision: Vec<[i32; 3]>,
}

/// [`Water`] for one body. An error where the original would drop a
/// component or not come to an end.
pub fn water(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]]) -> Result<Water, String> {
    water_shared(None, components, kinds, plates)
}

/// [`water`], taking the generator's run from `runs` when another reader
/// of the same body made it there.
pub fn water_shared(runs: Option<&HullRuns>, components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]]) -> Result<Water, String> {
    let _z = crate::prof::zone(crate::prof::Zone::ReadWater);
    let run = HullRuns::run(runs, components, plates, || {
        let grid = Grid::of(components, kinds, plates)?;
        volumes::run(components, kinds, plates, &grid)
    })?;
    let generated = volumes::displacing_and_skin_of(&run)?;
    Ok(Water {
        displaced: generated.displaced,
        faces: generated.skin,
        down: generated.down,
        entries: entries(components, kinds, plates),
        compartments: generated.compartments,
        components: components.len(),
        collision: generated.collision,
    })
}

/// How many entries the voxel lists of a body's components have, of the
/// components turned onto the axes ([`Water::entries`]). A microprocessor
/// has a list of its own (`vt+288`, `comp+792`), an entry for each cell of
/// its plate, not the one of its definition (`sub_140395B00`).
pub fn entries(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]]) -> usize {
    let of = |(index, kind): (usize, &Arc<ComponentDefinition>)| match (kind.class, plates.get(index)) {
        (CLASS_MICROPROCESSOR, Some([width, length])) => *width as usize * *length as usize,
        _ => kind.voxels.len(),
    };
    kinds.iter().enumerate().filter(|(index, _)| volumes::is_turn(&components[*index].rotation)).map(of).sum()
}

/// Which way a type of face (0..58) looks, outward.
pub fn face_normal(t: u8) -> [i32; 3] {
    volumes::face_normal(t)
}

/// Where the original takes a type of face to be from the middle of its
/// cell, in metres: twice as far out as it is. `sub_1402058A0` adds up both
/// ends of every edge of the face and divides by the number of edges
/// (0.25 m for a block's side, not 0.125), and the water and the air push
/// there (`sub_140396FB0`, `sub_14039E7E0`).
pub fn face_middle(t: u8) -> [f32; 3] {
    volumes::face_middle(t).map(|v| v * 0.125 * 2.0)
}

/// The area of a type of face, m2 (`sub_1402046E0`, read 2026-11-18 [D]).
pub fn face_area(t: u8) -> f32 {
    match t {
        0..=5 => 0.0625,
        6..=29 => 0.015625,
        30..=41 => 0.125,
        // 0.5 * sqrt(0.25) * sqrt(0.125), the code's (0.0884; a corner
        // slope is in fact 0.054 m2).
        42..=57 => 0.5 * 0.25f32.sqrt() * 0.125f32.sqrt(),
        _ => 0.0,
    }
}

/// The cells of one body that are in its closed compartments - its
/// volumes - as the original's hull generator leaves them (`B+2144`),
/// sorted; for [`in_compartment`]. An error where the original would
/// drop a component or not come to an end.
pub fn compartments(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]]) -> Result<Vec<[i32; 3]>, String> {
    compartments_shared(None, components, kinds, plates)
}

/// [`compartments`], taking the generator's run from `runs` when another
/// reader of the same body made it there.
pub fn compartments_shared(runs: Option<&HullRuns>, components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]]) -> Result<Vec<[i32; 3]>, String> {
    let run = HullRuns::run(runs, components, plates, || {
        let grid = Grid::of(components, kinds, plates)?;
        volumes::run(components, kinds, plates, &grid)
    })?;
    volumes::compartments_of(&run)
}

/// The hull generator's runs made while one vehicle is read, for its three
/// readers of a body's hull - the state's layout, the weighing's water and
/// the logic's compartments - which used to run it each on the same body
/// (`perf_plan.md` 5). A run is kept by exactly what it was made of: the
/// body's components and the microprocessors' plates (the readers take the
/// plates from different places, and the weighing leaves out what the
/// loader drops: where they differ, so does the key, and each has its own
/// run as before). The component definitions are the catalog's, the same
/// for the same names. One reader waits while another makes the run it
/// wants. Put into the catalog for one vehicle's reading
/// ([`Catalog::share_hull_runs`]), which copies of it share.
#[derive(Default)]
pub struct HullRuns(std::sync::Mutex<Vec<HullRunEntry>>);

type HullRunCell = Arc<std::sync::OnceLock<Result<Arc<volumes::Run>, String>>>;

struct HullRunEntry {
    components: Vec<ComponentPlan>,
    plates: Vec<[u32; 2]>,
    run: HullRunCell,
}

impl std::fmt::Debug for HullRuns {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let n = self.0.lock().map_or(0, |entries| entries.len());
        write!(f, "HullRuns({n})")
    }
}

impl HullRuns {
    /// The run of the generator on these components and plates: `make`'s,
    /// made here or by the reader that asked first; without `runs`, made
    /// here.
    fn run(runs: Option<&HullRuns>, components: &[ComponentPlan], plates: &[[u32; 2]], make: impl FnOnce() -> Result<volumes::Run, String>) -> Result<Arc<volumes::Run>, String> {
        let Some(runs) = runs else { return make().map(Arc::new) };
        let cell: HullRunCell = {
            let Ok(mut entries) = runs.0.lock() else { return make().map(Arc::new) };
            match entries.iter().find(|e| e.plates.len() == plates.len() && e.plates == plates && e.components == components) {
                Some(entry) => entry.run.clone(),
                None => {
                    let cell = HullRunCell::default();
                    entries.push(HullRunEntry { components: components.to_vec(), plates: plates.to_vec(), run: cell.clone() });
                    cell
                }
            }
        };
        cell.get_or_init(|| make().map(Arc::new)).clone()
    }
}

/// Which of a body's compartments a cell is in ([`Water::compartments`]).
pub fn compartment_at(compartments: &[([i32; 3], u32)], cell: [i32; 3]) -> Option<u32> {
    volumes::volume_at(compartments, cell)
}

/// Whether a cell of a body is in one of its [`compartments`]: what a
/// component's `vt+808` (`sub_14023D6F0`) asks for its sample cell.
pub fn in_compartment(compartments: &[[i32; 3]], cell: [i32; 3]) -> bool {
    volumes::in_compartment(compartments, cell)
}

/// Which component is in each cell of a body's grid, and whether a solid
/// voxel of it.
struct Grid {
    cells: crate::cells::CellGrid<u32>,
}

/// Set for a cell with a solid voxel.
const SOLID: u32 = 1 << 31;
/// A microprocessor is at most this many voxels wide and long.
const CHIP_LIMIT: u32 = 64;
/// The furthest cell from the origin that the original's grid of voxels
/// holds (`sub_1403BAF30`).
const EDGE: i32 = 255;
/// Further out than this, or turned by numbers larger than the second,
/// nothing is placed at all: the sums would not fit.
const FAR: (u32, u32) = (1 << 20, 1 << 10);

impl Grid {
    /// A component with a voxel in a cell that is taken - by an earlier
    /// component or by a voxel of its own - or further than 255 cells
    /// from the origin is dropped by the original (8.2 of the note;
    /// `sub_1403CABD0`, `sub_1403BEDE0`, `sub_1403BAF30`), so a vehicle
    /// with one is refused. `plates` has for each component the width
    /// and length it has as a microprocessor.
    fn of(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]]) -> Result<Grid, String> {
        let mut cells = crate::cells::CellGrid::new(u32::MAX);
        for (index, (component, kind)) in components.iter().zip(kinds).enumerate() {
            let name = &*component.definition;
            if component.position.iter().any(|v| v.unsigned_abs() > FAR.0) || component.rotation.iter().any(|v| v.unsigned_abs() > FAR.1) {
                return Err(format!("{name:?} is placed at {:?} and turned by {:?}, beyond anything the grid holds", component.position, component.rotation));
            }
            let mut claim = |cell: [i32; 3], solid: bool| -> Result<(), String> {
                if cell.iter().any(|v| !(-EDGE..=EDGE).contains(v)) {
                    return Err(format!("{name:?} has a voxel in the cell {cell:?}, beyond the grid: the original drops it"));
                }
                match cells.insert(cell, index as u32 | if solid { SOLID } else { 0 }) {
                    None => Ok(()),
                    Some(owner) if (owner & !SOLID) as usize == index => Err(format!("{name:?} has two voxels in the cell {cell:?}: the original drops it")),
                    Some(owner) => {
                        let other = &components[(owner & !SOLID) as usize].definition;
                        Err(format!("{:?} and {name:?} are both in the cell {cell:?}: the original drops one", &**other))
                    }
                }
            };
            if kind.class == CLASS_MICROPROCESSOR {
                // A plate as wide and long as the component says, which
                // may be nothing; what its definition has is only looked
                // at when that is more than one voxel.
                let [width, length] = plates[index];
                if width > CHIP_LIMIT || length > CHIP_LIMIT {
                    return Err(format!("a microprocessor is {width} by {length} voxels"));
                }
                if kind.voxels.len() > 1 {
                    return Err(format!("the definition of the microprocessor {name:?} has more than one voxel, which the original tests in a way of its own"));
                }
                for x in 0..width {
                    for z in 0..length {
                        claim(component.place([x as i32, 0, z as i32]), true)?;
                    }
                }
            } else {
                for voxel in &kind.voxels {
                    claim(component.place(voxel.position), voxel.is_solid())?;
                }
            }
        }
        if components.len() as u64 >= u64::from(SOLID) {
            return Err("the body has too many components".into());
        }
        Ok(Grid { cells })
    }

    /// The component in a cell.
    fn owner(&self, cell: [i32; 3]) -> Option<usize> {
        self.cells.get(cell).map(|owner| (owner & !SOLID) as usize)
    }

    /// The component in a cell, for the networks.
    fn at(&self, cell: [i32; 3]) -> Result<Option<usize>, String> {
        Ok(self.owner(cell))
    }

    /// How many networks of one kind a body has
    /// (`reference/notes/vehicle_state_layout.md`, 2.2): of torque with
    /// `passes` 1 and `node_kind` 2, of fluid with 2 and 3. A network is
    /// two or more connections that face each other or are joined by
    /// pipes.
    fn networks(&self, components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], passes: u32, node_kind: u32) -> Result<usize, String> {
        // The connections: where each is and which way it faces.
        let mut ports: Vec<([i32; 3], [i32; 3])> = Vec::new();
        for (component, kind) in components.iter().zip(kinds) {
            if INERT.contains(&kind.class) || SLOTLESS.contains(&kind.class) {
                continue;
            }
            for surface in kind.surfaces.iter().filter(|s| s.shape == 3 && s.trans_type == passes) {
                let towards = turned(component, facing(surface.orientation));
                // The connection of the class that has its node here; the
                // last of them, if there are several.
                let (mut found, mut other, mut rank) = (None, false, 0);
                for (node, orientation) in kind.nodes.iter().zip(&kind.node_orientations) {
                    let here = node.position == surface.position && turned(component, facing(*orientation)) == towards;
                    if node.kind == node_kind {
                        if here {
                            found = Some(rank);
                        }
                        rank += 1;
                    } else if here && matches!(node.kind, 2 | 3) {
                        other = true;
                    }
                }
                match found {
                    Some(_) if other => {
                        return Err(format!("{:?} has a torque and a fluid connection in one place", &*component.definition));
                    }
                    // A part of the fluid class has four fluid slots.
                    // One half of a joint has one slot of each kind, for
                    // the first node of the kind (`sub_14026A3C0`); what
                    // passes the joint passes from that slot to the other
                    // half's, each in a network of its own body.
                    Some(rank) if JOINTS.contains(&kind.class) && rank >= 1 => {}
                    Some(rank) if !(kind.class == CLASS_FLUID && node_kind == 3 && rank >= 4) => {
                        ports.push((component.place(surface.position), towards));
                    }
                    _ => {}
                }
            }
        }
        let mut waiting: VecDeque<usize> = (0..ports.len()).collect();
        let mut networks = 0;
        let mut search: VecDeque<([i32; 3], [i32; 3])> = VecDeque::new();
        let mut pipes: Vec<usize> = Vec::new();
        while let Some(first) = waiting.pop_front() {
            let mut members = 1;
            search.clear();
            pipes.clear();
            search.push_back(ports[first]);
            while let Some((from, towards)) = search.pop_front() {
                let cell = step(from, towards);
                let Some(index) = self.at(cell)? else { continue };
                let (component, kind) = (&components[index], &kinds[index]);
                if kind.class == CLASS_PIPE {
                    if pipes.contains(&index) {
                        continue;
                    }
                    pipes.push(index);
                    // In through one round face, out through the others.
                    let round = || kind.surfaces.iter().enumerate().filter(|(_, s)| s.shape == 3);
                    if let Some((entry, _)) = round().find(|(_, s)| turned(component, facing(s.orientation)) == against(towards)) {
                        search.extend(round().filter(|(i, _)| *i != entry).map(|(_, s)| (cell, turned(component, facing(s.orientation)))));
                    }
                } else if let Some(place) = waiting.iter().position(|p| ports[*p] == (cell, against(towards))) {
                    waiting.remove(place);
                    members += 1;
                }
            }
            // A connection with nothing at its other end is no network.
            if members >= 2 {
                networks += 1;
            }
        }
        Ok(networks)
    }

    /// The networks of a body's modular engines
    /// (`reference/notes/vehicle_state_layout.md`, 2.3 and 2.4): for each
    /// group of crankshafts whether it has cylinders, and for each group
    /// of cylinders and manifolds the coolant it starts with.
    fn engines(&self, components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>]) -> Result<Coupled, String> {
        const CYLINDERS: [u32; 4] = [1, 2, 22, 27];
        const CRANKSHAFTS: [u32; 4] = [0, 18, 19, 25];
        const DRIVES: [&str; 7] = ["crankshaft", "belt", "cylinder", "cylinder_3", "cylinder_5", "crankshaft_3", "crankshaft_5"];
        if !kinds.iter().any(|k| [CLASS_ENGINE, CLASS_ROCKET, CLASS_STEAM].contains(&k.class)) {
            return Ok(Coupled::default());
        }
        // Where a coupling is, the cell it reaches into, and how it has
        // to be turned if that matters.
        let reach = |index: usize, coupling: usize| {
            let (component, c) = (&components[index], &kinds[index].couplings[coupling]);
            let at = component.place(c.position);
            let aligned = if c.alignment_required { turned(component, facing(c.alignment)) } else { [0; 3] };
            (at, step(at, turned(component, facing(c.orientation))), aligned)
        };
        // Couplings that face each other and fit are joined, each once.
        let mut joined: Vec<Vec<Option<usize>>> = kinds.iter().map(|k| vec![None; k.couplings.len()]).collect();
        for index in 0..components.len() {
            if INERT.contains(&kinds[index].class) {
                continue;
            }
            for coupling in 0..kinds[index].couplings.len() {
                if joined[index][coupling].is_some() {
                    continue;
                }
                let (at, into, aligned) = reach(index, coupling);
                let Some(other) = self.at(into)? else { continue };
                if other == index || INERT.contains(&kinds[other].class) {
                    continue;
                }
                let mine = &kinds[index].couplings[coupling];
                let fits = (0..kinds[other].couplings.len()).find(|&theirs| {
                    let c = &kinds[other].couplings[theirs];
                    let (their_at, their_into, their_aligned) = reach(other, theirs);
                    let turned_right = match (mine.alignment_required || c.alignment_required, mine.allow_bipolar_alignment || c.allow_bipolar_alignment) {
                        (false, _) => true,
                        (true, false) => their_aligned == aligned,
                        (true, true) => their_aligned == aligned || their_aligned == against(aligned),
                    };
                    joined[other][theirs].is_none()
                        && c.kind == mine.kind
                        && matches!((c.gender, mine.gender), (0, _) | (_, 0) | (1, 2) | (2, 1))
                        && their_at == into
                        && their_into == at
                        && turned_right
                });
                if let Some(theirs) = fits {
                    joined[index][coupling] = Some(other);
                    joined[other][theirs] = Some(index);
                }
            }
        }
        // A group: everything reached from a part through couplings of
        // some kinds, among the parts of engines of its class.
        let flood = |taken: &mut [bool], from: usize, through: &dyn Fn(&str) -> bool| -> Vec<usize> {
            let mut members = vec![from];
            taken[from] = true;
            let mut next = 0;
            let class = kinds[from].class;
            while let Some(&index) = members.get(next) {
                next += 1;
                for (coupling, other) in joined[index].iter().enumerate() {
                    let Some(other) = *other else { continue };
                    if through(&kinds[index].couplings[coupling].kind) && kinds[other].class == class && !taken[other] {
                        taken[other] = true;
                        members.push(other);
                    }
                }
            }
            members
        };
        let is_engine = |index: usize, types: &[u32]| kinds[index].class == CLASS_ENGINE && types.contains(&kinds[index].engine_module_type);
        let (mut manifolds, mut engines) = (Vec::new(), Vec::new());
        let mut taken = vec![false; components.len()];
        for index in 0..components.len() {
            if is_engine(index, &CYLINDERS) && !taken[index] {
                let members = flood(&mut taken, index, &|kind| kind == "manifold");
                // A litre for each coolant manifold, and what the
                // cylinders hold.
                let coolers = members.iter().filter(|m| kinds[**m].engine_module_type == 8).count();
                let cells: usize = members.iter().filter(|m| is_engine(**m, &CYLINDERS)).map(|m| kinds[*m].voxels.len()).sum();
                manifolds.push(coolers as f32 + 0.01 * (1.0 + 40.0 * cells as f32));
            }
        }
        let mut taken = vec![false; components.len()];
        for index in 0..components.len() {
            if is_engine(index, &CRANKSHAFTS) && !taken[index] {
                let members = flood(&mut taken, index, &|kind| DRIVES.contains(&kind));
                engines.push(members.iter().any(|m| is_engine(*m, &CYLINDERS)));
            }
        }
        // A steam engine (2.5 of the note; `sub_1403C5570`, `sub_1403C58F0`):
        // each part that holds coal and is in no network yet starts one,
        // which takes in every part of a steam engine its coal chutes
        // reach; the pistons likewise through theirs. A part alone is a
        // network of its own.
        let steam = |index: usize, types: &dyn Fn(u32) -> bool| kinds[index].class == CLASS_STEAM && types(kinds[index].steam_component_type);
        let (mut coal, mut pistons) = (0, 0);
        let (mut coaled, mut pushed) = (vec![false; components.len()], vec![false; components.len()]);
        for index in 0..components.len() {
            if steam(index, &|t| (4..=9).contains(&t) || (13..=15).contains(&t)) && !coaled[index] {
                flood(&mut coaled, index, &|kind| kind == "coal");
                coal += 1;
            }
            if steam(index, &|t| t == 3) && !pushed[index] {
                flood(&mut pushed, index, &|kind| kind == "steam_piston");
                pistons += 1;
            }
        }
        // A rocket: a nozzle and all parts of rockets coupled to it, one
        // after the other (2.6 of the note). What it has to burn is what
        // the nozzle and the bodies of fuel hold, each by its size.
        let mut rockets = Vec::new();
        let mut taken = vec![false; components.len()];
        for index in 0..components.len() {
            if kinds[index].class != CLASS_ROCKET || kinds[index].rocket_type != 0 || taken[index] {
                continue;
            }
            let (mut members, mut next, mut fuel) = (vec![index], 0, 0u32);
            taken[index] = true;
            while let Some(&member) = members.get(next) {
                next += 1;
                let size = kinds[member].door;
                if member == index || kinds[member].rocket_type == 1 {
                    fuel = fuel.wrapping_add(size.side_dist.wrapping_mul(size.up_dist).wrapping_mul(size.side_dist));
                }
                for other in joined[member].iter().flatten() {
                    if kinds[*other].class == CLASS_ROCKET && !taken[*other] {
                        taken[*other] = true;
                        members.push(*other);
                    }
                }
            }
            rockets.push(fuel);
        }
        Ok(Coupled { engines, manifolds, coal, pistons, rockets })
    }
}

/// The networks of a body that couplings make, in the block's order: for
/// each group of crankshafts whether it has cylinders, for each group of
/// cylinders and manifolds its coolant, how many networks of coal and of
/// steam pistons, and for each rocket the fuel it has to burn.
#[derive(Debug, Default)]
struct Coupled {
    engines: Vec<bool>,
    manifolds: Vec<f32>,
    coal: usize,
    pistons: usize,
    rockets: Vec<u32>,
}

/// The numbers of a state at a place in it; 0 past its end.
pub(crate) fn u32_at(state: &[u8], at: usize) -> u32 {
    state.get(at..at + 4).map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

pub(crate) fn i32_at(state: &[u8], at: usize) -> i32 {
    u32_at(state, at) as i32
}

pub(crate) fn f32_at(state: &[u8], at: usize) -> f32 {
    f32::from_bits(u32_at(state, at))
}

pub(crate) fn f64_at(state: &[u8], at: usize) -> f64 {
    f64::from_bits(u64::from(u32_at(state, at)) | u64::from(u32_at(state, at + 4)) << 32)
}

/// A composite's value: its on/off channels, then its numbers.
pub(crate) fn composite_at(state: &[u8], at: usize) -> crate::chip::Composite {
    let mut value = crate::chip::Composite { bools: u32_at(state, at), ..Default::default() };
    for (channel, number) in value.numbers.iter_mut().enumerate() {
        *number = f32_at(state, at + 4 + 4 * channel);
    }
    value
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{LogicNode, Surface, Voxel};
    use std::path::Path;

    fn cell(position: [i32; 3]) -> Voxel {
        Voxel { position, flags: 1, shape: 0 }
    }

    fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        let one = || vec![cell([0, 0, 0])];
        // A block keeps water out on all six sides.
        let sides = (0..6).map(|orientation| Surface { position: [0, 0, 0], orientation, rotation: 0, shape: 1, trans_type: 0 }).collect();
        catalog.insert("01_block", ComponentDefinition { class: 0, voxels: one(), buoyancy: sides, buoyancy_surfaces: 6, ..Default::default() });
        catalog.insert("boiler", ComponentDefinition { class: 53, voxels: one(), ..Default::default() });
        catalog.insert("script", ComponentDefinition { class: 15, voxels: one(), ..Default::default() });
        catalog.insert("button", ComponentDefinition { class: 8, voxels: one(), ..Default::default() });
        catalog.insert("light", ComponentDefinition { class: 10, voxels: one(), ..Default::default() });
        catalog.insert("spotlight", ComponentDefinition { class: 10, flags: 0x4_0000, voxels: one(), ..Default::default() });
        catalog.insert("gate", ComponentDefinition { class: 16, voxels: one(), ..Default::default() });
        catalog.insert("propeller", ComponentDefinition { class: 2, voxels: one(), ..Default::default() });
        // A motor with its shaft out of +y, and a pipe for torque along y.
        let shaft = |orientation| Surface { position: [0, 0, 0], orientation, rotation: 0, shape: 3, trans_type: 1 };
        catalog.insert(
            "motor",
            ComponentDefinition {
                class: 31,
                voxels: one(),
                surfaces: vec![shaft(2)],
                nodes: vec![LogicNode { is_output: false, kind: 2, position: [0, 0, 0] }],
                node_orientations: vec![2],
                ..Default::default()
            },
        );
        catalog.insert("pipe", ComponentDefinition { class: 6, voxels: one(), surfaces: vec![shaft(2), shaft(3)], ..Default::default() });
        catalog
    }

    fn vehicle(components: &str) -> String {
        format!("<vehicle><bodies><body><components>{components}</components></body></bodies></vehicle>")
    }

    fn layout(text: &str) -> Result<Layout, String> {
        Layout::of(text, &Blueprint::parse(text)?, &mut catalog())
    }

    const UPRIGHT: &str = "r=\"1,0,0,0,1,0,0,0,1\"";

    /// A rotor or propeller comes with all its blades: clients draw only
    /// those whose bit of `active_rotors` is set.
    #[test]
    fn a_rotor_starts_with_every_blade() {
        let l = layout(&vehicle(&format!("<c d=\"propeller\"><o {UPRIGHT}/></c>"))).unwrap();
        let (at, kind) = l.field(0, "active_rotors").unwrap();
        assert_eq!(kind, Kind::U32);
        assert_eq!(l.block[at..at + 4], [0xFF; 4]);
        assert_eq!(l.field(0, "rotor_repair_ticks").map(|(at, _)| l.block[at..at + 4].to_vec()), Some(vec![0; 4]));
    }

    #[test]
    fn components_follow_each_other_with_the_fields_of_their_classes() {
        let text = vehicle(&format!(
            "<c><o {UPRIGHT}/></c>\
             <c d=\"button\"><o {UPRIGHT}><vp x=\"1\"/><logic_slots><slot/><slot editor_connected=\"1\"/><slot/><slot/><slot/></logic_slots></o></c>\
             <c d=\"light\"><o {UPRIGHT}><vp x=\"2\"/><logic_slots><slot editor_connected=\"1\"/><slot/></logic_slots></o></c>\
             <c d=\"spotlight\"><o {UPRIGHT}><vp x=\"3\"/></o></c>\
             <c d=\"gate\"><o {UPRIGHT}><vp x=\"4\"/></o></c>"
        ));
        let l = layout(&text).unwrap();
        let places: Vec<(u32, usize, usize)> = l.components.iter().map(|p| (p.class, p.at, p.len)).collect();
        assert_eq!(places, [(0, 0, 4), (8, 4, 69), (10, 73, 166), (10, 239, 310), (16, 549, 167)]);
        assert_eq!(l.block.len(), 716);
        assert!(l.islands.is_empty());
        // A button: what is pressed, its slots, then what it shows.
        assert_eq!(l.field(1, "damage"), Some((4, Kind::U32)));
        assert_eq!(l.field(1, "button_is_on"), Some((8, Kind::Bool)));
        assert_eq!(l.field(1, "input_value"), Some((9, Kind::SlotBool)));
        assert_eq!(l.field(1, "output_press"), Some((19, Kind::SlotBool)));
        assert_eq!(l.field(1, "output_float"), Some((24, Kind::SlotFloat)));
        assert_eq!(l.field_nth(1, "output_float", 1), Some((56, Kind::F32)));
        assert_eq!(l.field(1, "key_anim_value"), Some((69, Kind::F32)));
        assert_eq!(l.field(1, "light_is_on"), None);
        // The second slot of its list is the one it gives a press on.
        assert_eq!(l.block[19..24], [1, 0, 0, 0, 0]);
        assert_eq!(l.block[9..19], [0; 10]);
        // A light, and one that turns: that has its composite slot twice
        // and a pivot.
        assert_eq!(l.field(2, "input_value"), Some((77, Kind::SlotBool)));
        assert_eq!(l.block[77], 1);
        assert_eq!(l.field(2, "light_is_on"), Some((73 + 161, Kind::Bool)));
        assert_eq!(l.field(2, "pivot"), None);
        assert_eq!(l.field_nth(3, "input_composite", 1), Some((239 + 161, Kind::SlotComposite)));
        assert_eq!(l.field(3, "light_is_on"), Some((239 + 305, Kind::Bool)));
        // A gate has a torque connection, which starts at one to one.
        let (torque, kind) = l.field(4, "output_torque").unwrap();
        assert_eq!((torque, kind), (549 + 80, Kind::Torque));
        assert_eq!(l.block[torque + 16..torque + 24], [0, 0, 0x80, 0x3F, 0, 0, 0x80, 0x3F]);
        assert_eq!(l.field(4, "damage_counter"), Some((549 + 163, Kind::U32)));
        assert_eq!(l.fields(0).collect::<Vec<_>>(), [("damage", 0, Kind::U32)]);
        assert_eq!((l.part(0, 4), l.part(0, 5), l.part(1, 0)), (Some(4), None, None));
    }

    #[test]
    fn a_holder_of_equipment_comes_with_its_item_charged_and_is_found_by_its_cells() {
        let mut catalog = catalog();
        let holder = |item| ComponentDefinition { class: CLASS_HOLDER, voxels: vec![cell([0, 0, 0]), cell([0, 1, 0])], inventory_default_item: item, ..Default::default() };
        // A fire extinguisher (10), a pistol (35), an empty locker.
        catalog.insert("inventory_equipment_fire_extinguisher", holder(10));
        catalog.insert("inventory_equipment_pistol", holder(35));
        catalog.insert("inventory_medium", holder(0));
        let text = vehicle(&format!(
            "<c d=\"inventory_equipment_fire_extinguisher\"><o {UPRIGHT} bc=\"E1E1E1\"/></c>\
             <c d=\"inventory_equipment_pistol\"><o {UPRIGHT}><vp x=\"1\"/></o></c>\
             <c d=\"inventory_medium\"><o {UPRIGHT}><vp x=\"2\"/></o></c>"
        ));
        let l = Layout::of(&text, &Blueprint::parse(&text).unwrap(), &mut catalog).unwrap();
        // Damage, the item (22 bytes), an electric and a fluid slot.
        assert_eq!(l.components.iter().map(|p| (p.at, p.len)).collect::<Vec<_>>(), [(0, 54), (54, 54), (108, 54)]);
        let held = |part: usize| item::Item::read(&l.block[l.field(part, "item").unwrap().0..]).unwrap();
        // The extinguisher full, as the original's tractor has it.
        let first = held(0);
        assert_eq!((first.item, first.oxygen, first.uses, first.color), (10, 9.0, 0, [0xE1, 0xE1, 0xE1, 255]));
        assert_eq!(first, item::Item::new(10, [0xE1, 0xE1, 0xE1, 255]));
        // The pistol with a full magazine.
        assert_eq!((held(1).item, held(1).uses, held(1).oxygen), (35, 17, 0.0));
        assert_eq!((held(2).item, held(2).uses), (0, 0));
        // Each holder by any of its cells; nothing elsewhere.
        assert_eq!(l.holder_at(0, [0, 0, 0]), Some(4));
        assert_eq!(l.holder_at(0, [0, 1, 0]), Some(4));
        assert_eq!(l.holder_at(0, [1, 1, 0]), Some(58));
        assert_eq!((l.holder_at(0, [3, 0, 0]), l.holder_at(1, [0, 0, 0])), (None, None));
    }

    #[test]
    fn base_colour_matches_the_original_hex_reader() {
        assert_eq!(base_colour(None), [0xFF; 4]);
        assert_eq!(base_colour(Some("9E1D")), [0x00, 0x9E, 0x1D, 0xFF]);
        assert_eq!(base_colour(Some("ABC")), [0x00, 0x0A, 0xBC, 0xFF]);
        assert_eq!(base_colour(Some("1G")), [0x00, 0x00, 0x00, 0x01]);
        assert_eq!(base_colour(Some("G")), [0x00; 4]);
    }

    #[test]
    fn a_short_component_base_colour_reaches_holder_state() {
        let mut catalog = catalog();
        catalog.insert(
            "inventory_equipment_defibrillator",
            ComponentDefinition { class: CLASS_HOLDER, voxels: vec![cell([0, 0, 0])], inventory_default_item: 9, ..Default::default() },
        );
        let text = vehicle(&format!(r#"<c d="inventory_equipment_defibrillator"><o {UPRIGHT} bc="9E1D"/></c>"#));
        let blueprint = Blueprint::parse(&text).unwrap();
        let layout = Layout::of(&text, &blueprint, &mut catalog).unwrap();
        let at = layout.field(0, "item").unwrap().0;
        let held = item::Item::read(&layout.block[at..]).unwrap();
        assert_eq!(held.color, [0x00, 0x9E, 0x1D, 0xFF]);
    }

    #[test]
    fn shafts_that_meet_are_a_network_ahead_of_the_components() {
        // Two motors facing each other through a pipe, and one alone.
        let text = vehicle(&format!(
            "<c d=\"motor\"><o {UPRIGHT}/></c>\
             <c d=\"pipe\"><o {UPRIGHT}><vp y=\"1\"/></o></c>\
             <c d=\"motor\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"2\"/></o></c>\
             <c d=\"motor\"><o {UPRIGHT}><vp x=\"5\"/></o></c>"
        ));
        let l = layout(&text).unwrap();
        assert_eq!(l.islands, [Island { kind: Network::Torque, at: 0, len: 4 }]);
        assert_eq!((l.components[0].at, l.components[0].len, l.block.len()), (4, 83, 4 + 3 * 83 + 4));
        // Without the pipe nothing meets.
        let apart = text.replace("d=\"pipe\"", "");
        assert!(layout(&apart).unwrap().islands.is_empty());
    }

    #[test]
    fn the_classes_read_in_the_serializers_have_the_lengths_read_there() {
        // After the damage, by the serializers (`vehicle_state_layout.md`,
        // 12.1): the coaster wheel, the door, the winch (a joint's 130
        // and 46 more), the magnet, the docking door, the parachute (its
        // trail a place of three f64), the train wheel, the ski, the
        // steam engine, the reactor, the sonar, the tool, the oil rig
        // (its anchor a matrix of f64), the stabiliser, the data logger,
        // the fish finder, the lobster pot.
        let lengths = [
            (4, 58), (13, 22), (20, 176), (27, 35), (29, 59), (35, 51), (36, 62), (40, 8), (53, 262), (54, 37), (57, 298), (58, 29), (59, 361),
            (60, 24), (61, 13), (62, 157), (63, 117),
        ];
        for (class, length) in lengths {
            assert!(TABLED.contains(&class), "class {class}");
            let fields = classes::state_fields_as(&classes::Sort::class_only(class)).unwrap_or_else(|| panic!("class {class} has no table"));
            assert_eq!(fields.iter().map(|f| f.kind.size()).sum::<usize>(), length, "class {class}");
        }
        for class in UNVERIFIED {
            assert!(TABLED.contains(&class) && lengths.iter().any(|l| l.0 == class), "class {class}");
        }
    }

    #[test]
    fn a_steam_engine_has_networks_of_coal_and_of_pistons() {
        let mut catalog = catalog();
        let steam = |kind| ComponentDefinition { class: 53, steam_component_type: kind, voxels: vec![cell([0, 0, 0])], ..Default::default() };
        catalog.insert("firebox", steam(4));
        catalog.insert("piston", steam(3));
        let text = vehicle(&format!(
            "<c d=\"firebox\"><o {UPRIGHT}/></c><c d=\"piston\"><o {UPRIGHT}><vp x=\"3\"/></o></c><c d=\"boiler\"><o {UPRIGHT}><vp x=\"6\"/></o></c>"
        ));
        let l = Layout::of(&text, &Blueprint::parse(&text).unwrap(), &mut catalog).unwrap();
        // One network of coal, one of pistons; the boiler (type 0) has
        // neither. Then three parts of 266 bytes, which are new: their
        // spawner pending and at 20 degrees.
        assert_eq!(l.islands, [Island { kind: Network::Coal, at: 0, len: 324 }, Island { kind: Network::Piston, at: 324, len: 12 }]);
        assert_eq!(l.components.iter().map(|p| (p.at, p.len)).collect::<Vec<_>>(), [(336, 266), (602, 266), (868, 266)]);
        let (pending, _) = l.field(0, "fluid_spawner_pending").unwrap();
        let (degrees, _) = l.field(0, "temperature").unwrap();
        assert_eq!((l.block[pending], &l.block[degrees..degrees + 4]), (1, &20.0f32.to_le_bytes()[..]));
        assert!(l.block[..336].iter().all(|b| *b == 0));
    }

    #[test]
    fn what_cannot_be_laid_out_for_certain_is_refused() {
        let refused = |text: &str| layout(text).unwrap_err();
        assert_eq!(refused(&vehicle("<c d=\"script\"/>")), "\"script\" is of class 15, whose state was never checked");
        assert_eq!(refused(&vehicle("<c d=\"rudder\"/>")), "there is no component definition \"rudder\"");
        // Two parts in one cell: the original drops the second.
        assert_eq!(
            refused(&vehicle("<c/><c d=\"button\"/>")),
            "\"01_block\" and \"button\" are both in the cell [0, 0, 0]: the original drops one"
        );
        // A part beyond the grid: the original drops it too.
        assert_eq!(
            refused(&vehicle("<c><o><vp x=\"256\"/></o></c>")),
            "\"01_block\" has a voxel in the cell [256, 0, 0], beyond the grid: the original drops it"
        );
        // One at its very edge is in.
        assert_eq!(layout(&vehicle("<c><o><vp x=\"255\" y=\"-255\"/></o></c>")).unwrap().block.len(), 4);
    }

    /// A component the loader drops is in nothing (`sub_1403BA8B0`): the
    /// reading without it and its layout are those of a document that
    /// never had it.
    #[test]
    fn what_the_loader_drops_leaves_the_rest_as_if_it_never_was() {
        let mut catalog = catalog();
        catalog.insert("beam", ComponentDefinition { class: 0, voxels: vec![cell([0, 0, 0]), cell([1, 0, 0])], ..Default::default() });
        let document = |dropped: [&str; 3]| {
            format!(
                "<vehicle><bodies><body><components><c/>{}<c d=\"button\"><o hold_duration=\"2\" bc=\"102030\"><vp x=\"1\"/></o></c>{}</components></body>\
                 <body><components>{}<c d=\"light\"><o bc=\"405060\"><vp x=\"9\"/></o></c></components></body></bodies></vehicle>",
                dropped[0], dropped[1], dropped[2]
            )
        };
        // In the block's cell; out of the grid; and in the second body a
        // part of two voxels that reaches into the first.
        let whole = document([
            "<c d=\"button\"><o hold_duration=\"7\" bc=\"ff0000\"/></c>",
            "<c d=\"button\"><o hold_duration=\"8\"><vp x=\"256\"/></o></c>",
            "<c d=\"beam\"><o><vp y=\"0\"/></o></c>",
        ]);
        let without = document([""; 3]);
        let mut plan = Blueprint::parse(&whole).unwrap();
        assert!(Layout::of(&whole, &plan, &mut catalog).is_err());
        let gone = crate::mass::dropped(&plan, &mut catalog).unwrap();
        assert_eq!(gone, [vec![false, true, false, true], vec![true, false]]);
        plan.leave_out(&gone);
        let expected = Blueprint::parse(&without).unwrap();
        assert_eq!(plan, expected);
        assert_eq!(Layout::of_kept(&whole, &plan, &gone, &mut catalog).unwrap(), Layout::of(&without, &expected, &mut catalog).unwrap());
        // A list that is not of this document's components.
        assert!(Layout::of_kept(&without, &plan, &gone, &mut catalog).is_err());
    }

    #[test]
    fn the_space_a_body_closes_in_comes_ahead_of_its_components() {
        // A box of blocks with one cell left free inside: a volume, empty
        // and at 20 degrees.
        let mut walls = String::new();
        for (x, y, z) in (0..27).map(|i| (i % 3, i / 3 % 3, i / 9)).filter(|c| *c != (1, 1, 1)) {
            walls += &format!("<c><o><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        }
        let l = layout(&vehicle(&walls)).unwrap();
        assert_eq!(l.volumes, [Volume { body: 0, at: 0, len: 64, source: Source::Cell, cells: 1 }]);
        assert_eq!((l.block.len(), l.components[0].at), (64 + 26 * 4, 64));
        let mut empty = [0u8; 64];
        empty[4..8].copy_from_slice(&20.0f32.to_le_bytes());
        assert_eq!(l.block[..64], empty);
        // With a hole in a wall it is open; and with a pipe in the
        // middle, which keeps no water out but leaves no cell empty,
        // nothing looks for a space.
        let open = walls.replace("<c><o><vp x=\"1\" y=\"1\" z=\"0\"/></o></c>", "");
        let l = layout(&vehicle(&open)).unwrap();
        assert_eq!((l.block.len(), l.volumes.len()), (25 * 4, 0));
        let filled = format!("{walls}<c d=\"pipe\"><o><vp x=\"1\" y=\"1\" z=\"1\"/></o></c>");
        assert_eq!(layout(&vehicle(&filled)).unwrap().block.len(), 27 * 4);
        // The networks of all bodies come first, then each body's
        // volumes and components.
        let boxed = format!(
            "<vehicle><bodies><body><components>{walls}<c d=\"motor\"><o {UPRIGHT}><vp x=\"5\"/></o></c><c d=\"motor\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp x=\"5\" y=\"1\"/></o></c>\
             </components></body><body><components>{}</components></body></bodies></vehicle>",
            walls.replace("<vp x=\"", "<vp x=\"2")
        );
        let l = layout(&boxed).unwrap();
        assert_eq!(l.islands, [Island { kind: Network::Torque, at: 0, len: 4 }]);
        let second = 4 + 64 + 26 * 4 + 2 * 83;
        assert_eq!(l.volumes.iter().map(|v| (v.body, v.at)).collect::<Vec<_>>(), [(0, 4), (1, second)]);
        assert_eq!((l.components[0].at, l.components[28].at, l.block.len()), (68, second + 64, second + 64 + 26 * 4));
    }

    #[test]
    fn the_bodies_of_a_vehicle_follow_each_other() {
        // A motor and half a pivot; the other half and a motor with a
        // pipe and a motor on it: the second body has a network.
        let pivot = |flags, child| ComponentDefinition { class: 7, flags, voxels: vec![cell([0, 0, 0])], voxel_location_child: child, ..Default::default() };
        let mut catalog = catalog();
        catalog.insert("pivot_a", pivot(0x40, [0, 1, 0]));
        catalog.insert("pivot_b", pivot(0x80, [0, 0, 0]));
        catalog.insert("beam", ComponentDefinition { class: 0, voxels: vec![cell([0, 0, 0]), cell([1, 0, 0])], ..Default::default() });
        let body = |components: &str| format!("<body><components>{components}</components></body>");
        let first = format!("<c d=\"motor\"><o {UPRIGHT}><vp x=\"5\"/></o></c><c d=\"pivot_a\"><o {UPRIGHT}/></c>");
        let second = format!(
            "<c d=\"pivot_b\"><o {UPRIGHT}><vp y=\"1\"/></o></c><c d=\"motor\"><o {UPRIGHT}><vp y=\"2\"/></o></c>\
             <c d=\"pipe\"><o {UPRIGHT}><vp y=\"3\"/></o></c><c d=\"motor\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"4\"/></o></c>"
        );
        let vehicle = |bodies: &str| format!("<vehicle><bodies>{bodies}</bodies></vehicle>");
        let text = vehicle(&(body(&first) + &body(&second)));
        let mut of = |text: &str| Layout::of(text, &Blueprint::parse(text).unwrap(), &mut catalog);
        let l = of(&text).unwrap();
        assert_eq!(l.islands, [Island { kind: Network::Torque, at: 0, len: 4 }]);
        let places: Vec<(u32, u32, u32, usize)> = l.components.iter().map(|p| (p.body, p.component, p.class, p.at)).collect();
        let joint = 4 + classes::state_fields(7).unwrap().iter().map(|f| f.kind.size()).sum::<usize>();
        assert_eq!(joint, 134);
        let expected = [(0, 0, 31, 4), (0, 1, 7, 87), (1, 0, 7, 87 + joint), (1, 1, 31, 87 + 2 * joint), (1, 2, 6, 170 + 2 * joint)];
        assert_eq!(places[..5], expected);
        assert_eq!((l.part(0, 1), l.part(1, 0), l.part(1, 3), l.part(1, 4), l.part(2, 0)), (Some(1), Some(2), Some(5), None, None));
        assert_eq!(l.field(l.part(1, 3).unwrap(), "damage"), Some((174 + 2 * joint, Kind::U32)));
        // The halves of a joint have to be where each other says.
        let apart = text.replace("<vp y=\"1\"/>", "<vp y=\"1\" z=\"1\"/>");
        assert_eq!(of(&apart).unwrap_err(), "\"pivot_a\" is one half of a joint, and its other half is not at [0, 1, 0]");
        let alone = vehicle(&(body("<c/>") + &body(&second)));
        assert_eq!(of(&alone).unwrap_err(), "the vehicle has the second half of a joint without its first");
        // No body may be empty, start with a place of its own, or reach
        // into another with a part of several cells.
        assert!(of(&vehicle(&(body(&first) + &body("")))).unwrap_err().starts_with("a body of the vehicle has no components"));
        let moved = text.replacen("<body>", "<body><initial_local_transform 30=\"1\"/>", 1);
        assert_eq!(of(&moved).unwrap_err(), "a body starts turned or moved against the others (initial_local_transform)");
        let still = text.replacen("<body>", "<body><initial_local_transform 00=\"1\" 30=\"-0\"/><local_transform 30=\"2\"/>", 1);
        assert!(of(&still).is_ok());
        let reaching = text.replace("<c d=\"pivot_a\">", "<c d=\"beam\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"-1\" y=\"3\"/></o></c><c d=\"pivot_a\">");
        assert_eq!(of(&reaching).unwrap_err(), "\"beam\" reaches into the cell [0, 3, 0] of another body: the original takes it out");
    }

    /// What clients sent from their workbenches, with `SW_DUMP_DIR` (all
    /// `spawn-*.bin` in it and its folders) and `SW_GAME_ROM`: such a
    /// vehicle has every component's state in it, in place, so the tables
    /// of the classes can be held against it - a torque connection that
    /// was never run has 1 for its factor and its ratio, and a slot is
    /// connected where the component's own list of slots says. And each
    /// vehicle is laid out or refused; what refuses them is printed.
    #[test]
    fn the_vehicles_clients_sent_fit_the_tables_and_are_laid_out_or_refused() {
        let (Ok(dump), Ok(rom)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM")) else {
            eprintln!("SW_DUMP_DIR and SW_GAME_ROM are not both set: nothing checked");
            return;
        };
        let mut catalog = Catalog::new(Path::new(&rom).join("data/definitions"));
        let (mut files, mut folders) = (Vec::new(), vec![std::path::PathBuf::from(&dump)]);
        while let Some(folder) = folders.pop() {
            for entry in std::fs::read_dir(&folder).unwrap().flatten() {
                let path = entry.path();
                if path.is_dir() {
                    folders.push(path);
                } else if path.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("spawn-") && n.ends_with(".bin")) {
                    files.push(path);
                }
            }
        }
        files.sort();
        // Per class: components, those read to their exact end, torque
        // connections and how many are not at one to one, slots and how
        // many differ from the list, how many are connected, volumes and
        // how many are at 20 degrees.
        let mut seen: std::collections::BTreeMap<u32, [usize; 9]> = Default::default();
        let (mut lines, mut laid_out) = (Vec::new(), 0);
        let mut blocking: std::collections::BTreeMap<u32, usize> = Default::default();
        let mut sample_classes: std::collections::BTreeMap<u32, usize> = Default::default();
        // Holders of equipment: sent, sent with an item, laid out, laid
        // out with the item sent, laid out with uses or a charge the
        // editor's holder does not have.
        let mut holders = [0usize; 5];
        let mut tanks_told = 0;
        for file in &files {
            let name = file.strip_prefix(&dump).unwrap_or(file).display().to_string();
            let sent = std::fs::read(file).unwrap();
            let t = match crate::binary::to_xml_as(&sent, &mut |name| catalog.get(name).ok().map(|d| classes::Sort::of(&d))) {
                Ok(t) => t,
                Err(why) => {
                    lines.push(format!("vehicle {name}: not read: {why}"));
                    continue;
                }
            };
            let plan = Blueprint::parse(&t.xml).unwrap();
            classes_of(&plan, &mut catalog, &mut sample_classes);
            let made = Layout::of(&t.xml, &plan, &mut catalog);

            // Where each component begins in what was sent: its name, its
            // mirroring and its place say; then six texts and the damage.
            let mut starts: Vec<(usize, Option<usize>, classes::Sort)> = Vec::new();
            let mut unchecked: std::collections::BTreeMap<u32, usize> = Default::default();
            let mut at = 0;
            'walk: for body in &plan.bodies {
                for component in &body.components {
                    let sort = classes::Sort::of(&catalog.get(&component.definition).unwrap());
                    let class = sort.class;
                    if !(DAMAGE_ONLY.contains(&class) || TABLED.contains(&class) || [CLASS_SIGN, CLASS_PANEL, CLASS_MICROPROCESSOR].contains(&class)) {
                        *unchecked.entry(class).or_default() += 1;
                    }
                    let mut header = (component.definition.len() as u16).to_le_bytes().to_vec();
                    header.extend(component.definition.as_bytes());
                    header.push(component.mirror);
                    if class != CLASS_MICROPROCESSOR {
                        header.extend(component.position.iter().flat_map(|v| v.to_le_bytes()));
                    }
                    let Some(found) = sent[at..].windows(header.len()).position(|w| w == header) else {
                        starts.clear();
                        break 'walk;
                    };
                    let begins = at + found;
                    at = begins + header.len();
                    if class == CLASS_MICROPROCESSOR {
                        starts.push((begins, None, sort));
                        continue;
                    }
                    for _ in 0..6 {
                        at += 2 + u16::from_le_bytes([sent[at], sent[at + 1]]) as usize;
                    }
                    at += 4;
                    starts.push((begins, Some(at), sort));
                }
            }
            for (index, &(_, from, sort)) in starts.iter().enumerate() {
                let class = sort.class;
                let (Some(from), true) = (from, classes::has_table(class)) else { continue };
                // The fields this component's definition asks for.
                let Some(table) = classes::state_fields_as(&sort) else { continue };
                let counts = seen.entry(class).or_default();
                counts[0] += 1;
                let Some((end, settings)) = classes::read_as(&sort, &sent, from) else { continue };
                // The next component, or the end of the body (6 bytes) and
                // the head of the next (136).
                let next = starts.get(index + 1).map(|s| s.0);
                let whole = next.is_none_or(|next| end == next || end + 142 == next);
                if !whole || settings.state.len() != table.iter().map(|f| f.kind.size()).sum::<usize>() {
                    continue;
                }
                counts[1] += 1;
                if let Ok(layout) = &made {
                    // What was laid out for it is as long as what it sent.
                    let part = layout.components[index];
                    assert_eq!(part.class, class);
                    assert_eq!(part.len, 4 + settings.state.len(), "{name}: component {index} of class {class}");
                }
                if class == CLASS_HOLDER {
                    // The item a holder came with from the editor: the
                    // definition's, with nothing counted and white (the
                    // editor's holder is made by `sub_1402A92A0`). The
                    // first spawn fills it in (`sub_1402A9230`).
                    let sent_item = item::Item::read(&settings.state).unwrap();
                    holders[0] += 1;
                    holders[1] += usize::from(sent_item.item != 0);
                    if let Ok(layout) = &made {
                        let ours = item::Item::read(&layout.block[layout.components[index].at + 4..]).unwrap();
                        holders[2] += 1;
                        holders[3] += usize::from(ours.item == sent_item.item);
                        holders[4] += usize::from((ours.uses, ours.oxygen) != (sent_item.uses, sent_item.oxygen));
                    }
                }
                let list: Vec<bool> = match settings.children.split_once("</logic_slots>") {
                    Some((list, _)) => list.split("<slot").skip(1).map(|slot| slot.starts_with(" editor_connected")).collect(),
                    None => Vec::new(),
                };
                let kept = classes::slots_kept_as(&sort, list.len());
                let mut offset = 0;
                for field in table {
                    let bytes = &settings.state[offset..offset + field.kind.size()];
                    offset += field.kind.size();
                    match field.kind {
                        Kind::Torque => {
                            counts[2] += 1;
                            counts[3] += usize::from(bytes[16..24] != [0, 0, 0x80, 0x3F, 0, 0, 0x80, 0x3F]);
                        }
                        Kind::SlotBool | Kind::SlotFloat | Kind::SlotComposite | Kind::SlotSignal => {
                            let place = kept.as_ref().zip(field.slot).and_then(|(kept, slot)| kept.iter().position(|k| *k == slot));
                            if let Some(listed) = place.map(|place| list[place]) {
                                let connected = bytes[..4] != [0; 4];
                                counts[4] += 1;
                                counts[5] += usize::from(listed != connected);
                                counts[6] += usize::from(connected);
                            }
                        }
                        Kind::Volume => {
                            counts[7] += 1;
                            counts[8] += usize::from(bytes[4..8] == 20.0f32.to_le_bytes());
                            // What a tank holds as the client sent it: the
                            // fuel the loader does not give (`fluids.md`
                            // 2.2) is not here - every tank of the samples
                            // came empty, at 20 degrees.
                            if class == CLASS_FLUID && field.name == "contained_volume" && tanks_told < 40 {
                                let def = catalog.get(&plan.bodies.iter().flat_map(|b| &b.components).nth(index).unwrap().definition).unwrap();
                                if matches!(def.water_component_type, 8 | 20) {
                                    tanks_told += 1;
                                    let f = |at: usize| f32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
                                    let vols: Vec<String> = (0..13).map(|i| format!("{:.3}", f(12 + 4 * i))).collect();
                                    println!("vehicle {name}: tank {index} type {} of {} voxels sent with total {:.4} temp {:.2} [{}]", def.water_component_type, def.voxels.len(), f(0), f(4), vols.join(" "));
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
            let size = format!("{} bodies, {} components", plan.bodies.len(), plan.components());
            lines.push(match &made {
                Ok(layout) => {
                    laid_out += 1;
                    // Which bodies have volumes, and how many.
                    let mut volumes = String::new();
                    for body in 0..plan.bodies.len() as u32 {
                        let count = layout.volumes.iter().filter(|v| v.body == body).count();
                        if count > 0 && volumes.len() < 120 {
                            volumes += &format!(" {body}:{count}");
                        }
                    }
                    let walked = if starts.is_empty() { ", not walked" } else { "" };
                    format!("vehicle {name}: {size}: laid out, {} bytes, {} networks, {} volumes [body:volumes{volumes}]{walked}", layout.block.len(), layout.islands.len(), layout.volumes.len())
                }
                Err(why) => {
                    // The volumes it would have all the same, were that
                    // all that stood in the way.
                    let volumes = match volumes_anyway(&plan, &mut catalog) {
                        Ok((volumes, 0)) => format!("volumes{volumes}"),
                        Ok((volumes, without)) => format!("volumes, {without} microprocessors taken to have no plate,{volumes}"),
                        Err(why) => format!("no volumes: {}", &why[..why.len().min(160)]),
                    };
                    format!("vehicle {name}: {size}: refused: {}; {volumes}; unchecked classes: {unchecked:?}", &why[..why.len().min(80)])
                }
            });
            for class in unchecked.keys() {
                *blocking.entry(*class).or_default() += 1;
            }
        }
        let classes: Vec<String> = seen
            .iter()
            .map(|(class, c)| {
                let checked = if TABLED.contains(class) && !UNVERIFIED.contains(class) { "" } else { "?" };
                format!("{class}{checked}: {}/{} whole, torque {} ({} off), slots {} ({} off, {} on), volumes {} ({} at 20)", c[1], c[0], c[2], c[3], c[4], c[5], c[6], c[7], c[8])
            })
            .collect();
        for few in classes.chunks(3) {
            println!("vehicle classes: {}", few.join("; "));
        }
        for line in &lines {
            println!("{line}");
        }
        for (class, count) in &sample_classes {
            println!("vehicle state: class {class} in samples: {count} components ({})", if TABLED.contains(class) { "unverified" } else { "refused" });
        }
        println!("vehicle states: {laid_out} of {} sent vehicles laid out; vehicles with an unchecked class, by class: {blocking:?}", files.len());
        println!(
            "vehicle holders of equipment: {} sent, {} with an item; {} laid out, {} with the item sent, {} filled with uses or a charge",
            holders[0], holders[1], holders[2], holders[3], holders[4]
        );
        assert_eq!(holders[2], holders[3], "a holder laid out with another item than its editor gave it");
        for (class, c) in &seen {
            assert!(!TABLED.contains(class) || (c[3], c[5]) == (0, 0), "class {class}: {c:?}");
        }
    }

    /// Counts the components of a vehicle whose class is not laid out or
    /// is laid out unverified, by class.
    fn classes_of(plan: &Blueprint, catalog: &mut Catalog, counts: &mut std::collections::BTreeMap<u32, usize>) {
        for component in plan.bodies.iter().flat_map(|b| &b.components) {
            let Ok(kind) = catalog.get(&component.definition) else { continue };
            let known = DAMAGE_ONLY.contains(&kind.class) || TABLED.contains(&kind.class) || [CLASS_SIGN, CLASS_PANEL, CLASS_MICROPROCESSOR].contains(&kind.class);
            if !known || UNVERIFIED.contains(&kind.class) {
                *counts.entry(kind.class).or_default() += 1;
            }
        }
    }

    /// How many volumes each body of a vehicle has, whatever else may
    /// keep it from being laid out: ` body:volumes` for each body that
    /// has any. A microprocessor that came without what it is made of is
    /// taken to have no plate; how many there are of those.
    fn volumes_anyway(plan: &Blueprint, catalog: &mut Catalog) -> Result<(String, usize), String> {
        let (mut volumes, mut without) = (String::new(), 0);
        for (index, body) in plan.bodies.iter().enumerate() {
            let kinds = body.components.iter().map(|c| catalog.get(&c.definition)).collect::<Result<Vec<_>, _>>()?;
            let mut plates = vec![[0u32; 2]; kinds.len()];
            for (place, _) in kinds.iter().enumerate().filter(|(_, kind)| kind.class == CLASS_MICROPROCESSOR) {
                match plan.chip(index, place) {
                    Some(chip) => plates[place] = [chip.width, chip.length],
                    None => without += 1,
                }
            }
            let grid = Grid::of(&body.components, &kinds, &plates)?;
            let count = volumes::of(&body.components, &kinds, &plates, &grid)?.len();
            if count > 0 && volumes.len() < 100 {
                volumes += &format!(" {index}:{count}");
            }
        }
        Ok((volumes, without))
    }

    #[test]
    fn a_microprocessor_has_the_state_of_what_is_inside_it_first() {
        let mut catalog = catalog();
        catalog.insert("microprocessor", ComponentDefinition { class: CLASS_MICROPROCESSOR, voxels: vec![cell([0, 0, 0])], ..Default::default() });
        // A pulse between an input and an output, as the recorded
        // tractor has one; then one with a group inside and a part whose
        // size is its own.
        let pulse = "<microprocessor_definition width=\"3\" length=\"1\"><nodes><n id=\"1\"><node mode=\"1\"/></n>\
            <n id=\"2\"><node><position x=\"1\"/></node></n><n id=\"3\"><node type=\"1\"><position x=\"2\"/></node></n>\
            <n id=\"4\"><node type=\"5\"><position x=\"3\"/></node></n><n id=\"5\"><node mode=\"1\" type=\"5\"/></n><n id=\"6\"><node type=\"5\"/></n>\
            </nodes><group><data/><components><c type=\"48\"><object id=\"7\"/></c></components>\
            <components_bridge><c><object id=\"1\"/></c><c type=\"1\"><object id=\"8\"/></c></components_bridge><groups/>\
            <component_states><c0 id=\"7\"/></component_states></group></microprocessor_definition>";
        let nested = "<microprocessor_definition><nodes/><group><components_bridge><c type=\"2\"><object/></c></components_bridge>\
            <groups><g><components><c type=\"40\"><object count=\"3\" offset=\"-1\"/></c></components></g><g><components><c type=\"16\"/>\
            </components></g></groups><components><c type=\"29\"><object i=\"-1\"/></c><c type=\"58\"><object/></c></components>\
            </group></microprocessor_definition>";
        let text = vehicle(&format!("<c d=\"microprocessor\"><o>{pulse}</o></c><c d=\"microprocessor\"><o>{nested}<vp y=\"3\"/></o></c>"));
        let l = Layout::of(&text, &Blueprint::parse(&text).unwrap(), &mut catalog).unwrap();
        // Three bytes of the pulse, two of each connection, the damage,
        // an on/off slot each way and a number out, the damage counter.
        // The node off the microprocessor and the two composites in one
        // place have no slot.
        assert_eq!((l.components[0].at, l.components[0].len), (0, 7 + 4 + 5 + 5 + 8 + 4));
        let names: Vec<&str> = l.fields(0).map(|f| f.0).collect();
        assert_eq!(names, ["in1", "out1", "p", "in1", "out1", "in1", "out1", "damage", "ib", "ob", "of", "damage_counter"]);
        assert_eq!(l.field(0, "damage"), Some((7, Kind::U32)));
        // The group's own parts, its connections, then the groups in it.
        let names: Vec<(&str, Kind)> = l.fields(1).map(|f| (f.0, f.2)).collect();
        let c = Kind::Composite;
        let expected = [("in1", c), ("out1", Kind::Bool), ("in2", Kind::F32), ("in1", Kind::F32), ("out1", Kind::F32), ("inc", c)];
        let large = [("in", Kind::F32), ("in", Kind::F32), ("in", Kind::F32), ("inoff", Kind::F32), ("out1", c), ("out1", Kind::Bool)];
        let own = [("damage", Kind::U32), ("damage_counter", Kind::U32)];
        assert_eq!(names, [&expected[..], &large[..], &own[..]].concat());
        // A part that is not known.
        let unknown = text.replace("type=\"58\"", "type=\"60\"");
        let refused = Layout::of(&unknown, &Blueprint::parse(&unknown).unwrap(), &mut catalog).unwrap_err();
        assert_eq!(refused, "a microprocessor has a part of type 60, which is not known");
    }

    /// `sub_140301A60` copies the editor's initial manual-valve state
    /// into the runtime state before the first state block is sent.
    #[test]
    fn the_original_manual_valve_starts_at_its_document_state() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
        let rom = Path::new(&rom);
        let text = std::fs::read_to_string(rom.join("data/preset_vehicles_advanced/preset_sailboat.xml")).unwrap();
        let plan = Blueprint::parse(&text).unwrap();
        assert!(plan.drive(0, 1715).interactive_default_state);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let mut logic = crate::logic::Logic::of(&plan, &mut catalog);
        let layout = Layout::of(&text, &plan, &mut catalog).unwrap();
        let part = layout.part(0, 1715).unwrap();
        let (at, _) = layout.field(part, "input_interactive").unwrap();
        assert_eq!(layout.block[at], 1);
        logic.fit_state(&layout);
        let valve = logic.drive().fluids.parts.iter().find(|p| p.body == 0 && p.component == 1715).unwrap();
        assert!(matches!(valve.kind, crate::fluid::net::Kind::Valve { pressed: true, .. }));
    }

    /// `sub_140337070`/`sub_140337C50` give the torpedo's warhead its
    /// ammo fields and position-seeded RNG before the first state packet.
    #[test]
    fn the_original_torpedo_warhead_starts_with_its_ammo_fields() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
        let rom = Path::new(&rom);
        let text = std::fs::read_to_string(rom.join("data/preset_vehicles_advanced/torpedo_example.xml")).unwrap();
        let plan = Blueprint::parse(&text).unwrap();
        assert_eq!(plan.bodies[0].components[85].position, [0, -3, 14]);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let warhead = catalog.get("warhead_medium").unwrap();
        assert_eq!((warhead.class, warhead.weapon_type, warhead.weapon_class), (44, 1, 3));
        let layout = Layout::of(&text, &plan, &mut catalog).unwrap();
        let part = layout.part(0, 85).unwrap();
        let word = |field| {
            let (at, _) = layout.field(part, field).unwrap();
            u32::from_le_bytes(layout.block[at..at + 4].try_into().unwrap())
        };
        assert_eq!((word("ammo_type"), word("ammo_damage"), word("rng")), (7, 1, 3));
    }

    /// The game's own vehicles, with `SW_GAME_ROM` the game's `rom` folder:
    /// each is laid out or refused, and the tractor's file comes to the
    /// block that the original's own rewriting of it does (the second
    /// half needs `SW_DUMP_DIR`).
    #[test]
    fn the_games_vehicles_are_laid_out_or_refused() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let vehicles = rom.join("data/preset_vehicles_advanced");
        let (mut laid_out, mut refused): (Vec<String>, std::collections::BTreeMap<&str, usize>) = Default::default();
        let mut unverified: std::collections::BTreeMap<u32, usize> = Default::default();
        for entry in std::fs::read_dir(&vehicles).unwrap_or_else(|e| panic!("{}: {e}", vehicles.display())).flatten() {
            let path = entry.path();
            if path.extension().is_none_or(|e| e != "xml") {
                continue;
            }
            let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
            let Ok(plan) = Blueprint::parse(&text) else { continue };
            classes_of(&plan, &mut catalog, &mut unverified);
            match Layout::of(&text, &plan, &mut catalog) {
                Ok(layout) => {
                    let end = layout.components.last().map_or(0, |p| p.at + p.len);
                    assert_eq!(end, layout.block.len(), "{}", path.display());
                    laid_out.push(format!("{} ({} bytes)", path.file_stem().unwrap().to_string_lossy(), layout.block.len()));
                }
                Err(why) => {
                    println!("vehicle preset {} refused: {}", path.file_stem().unwrap().to_string_lossy(), &why[..why.len().min(160)]);
                    let reasons = ["whose state was never checked", "closed in", "fluid port", "door", "too large", "joint", "pulley", "both in the cell", "another body", "in more than one piece"];
                    let reason = reasons.into_iter().find(|r| why.contains(r)).unwrap_or("something else");
                    *refused.entry(reason).or_default() += 1;
                }
            }
        }
        laid_out.sort();
        for (class, count) in &unverified {
            println!("vehicle state: class {class} in presets: {count} components ({})", if TABLED.contains(class) { "unverified" } else { "refused" });
        }
        println!("vehicle presets: {} laid out, refused: {refused:?}", laid_out.len());
        for few in laid_out.chunks(6) {
            println!("vehicle presets laid out: {}", few.join(", "));
        }
        assert!(refused.is_empty(), "presets refused: {refused:?}");

        // The vehicles of the game's missions, which a server spawns
        // itself: how many are laid out, and what refuses the others.
        let (mut folders, mut missions, mut done) = (vec![rom.join("data/missions")], 0, 0);
        let mut why_not: std::collections::BTreeMap<String, usize> = Default::default();
        let mut classes: std::collections::BTreeMap<u32, usize> = Default::default();
        while let Some(folder) = folders.pop() {
            let Ok(entries) = std::fs::read_dir(&folder) else { continue };
            for path in entries.flatten().map(|e| e.path()) {
                if path.is_dir() {
                    folders.push(path);
                    continue;
                }
                let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
                if !(name.starts_with("vehicle_") && name.ends_with(".xml")) {
                    continue;
                }
                let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
                let Ok(plan) = Blueprint::parse(&text) else { continue };
                missions += 1;
                classes_of(&plan, &mut catalog, &mut classes);
                match Layout::of(&text, &plan, &mut catalog) {
                    Ok(_) => done += 1,
                    Err(why) => *why_not.entry(why.chars().take(70).collect()).or_default() += 1,
                }
            }
        }
        for (class, count) in &classes {
            println!("vehicle state: class {class} in missions: {count} components ({})", if TABLED.contains(class) { "unverified" } else { "refused" });
        }
        println!("vehicle missions: {done} of {missions} laid out");
        for (why, count) in &why_not {
            println!("vehicle missions refused {count}: {why}");
        }

        let Ok(dump) = std::env::var("SW_DUMP_DIR") else { return };
        let Ok(rewritten) = std::fs::read(Path::new(&dump).join("state/vehicle-9-1-definition.xml")) else { return };
        let mut of = |text: &str| Layout::of(text, &Blueprint::parse(text).unwrap(), &mut catalog).unwrap();
        let file = of(&String::from_utf8_lossy(&std::fs::read(vehicles.join("preset_tractor.xml")).unwrap()));
        let sent = of(&String::from_utf8_lossy(&rewritten));
        assert_eq!(file.components, sent.components);
        assert!(file.block == sent.block, "the tractor's file and the original's rewriting of it give different states");
    }

    /// The hull generator's run shared by the readers of a body gives each
    /// what its own run gave it: the game's preset vehicles, each body's
    /// water and compartments, and each vehicle's layout, with and
    /// without the runs shared (`SW_GAME_ROM`; nothing checked without).
    #[test]
    fn a_shared_hull_run_gives_each_reader_what_its_own_gave() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let vehicles = rom.join("data/preset_vehicles_advanced");
        let (mut bodies, mut shared) = (0, 0);
        for entry in std::fs::read_dir(&vehicles).unwrap_or_else(|e| panic!("{}: {e}", vehicles.display())).flatten() {
            let path = entry.path();
            if path.extension().is_none_or(|e| e != "xml") {
                continue;
            }
            let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
            let Ok(plan) = Blueprint::parse(&text) else { continue };
            let alone = format!("{:?}", Layout::of(&text, &plan, &mut catalog));
            catalog.share_hull_runs();
            let together = format!("{:?}", Layout::of(&text, &plan, &mut catalog));
            let runs = catalog.hull_runs().unwrap();
            assert!(alone == together, "{}: the layout differs with the runs shared", path.display());
            for body in &plan.bodies {
                let Ok(kinds) = body.components.iter().map(|c| catalog.get(&c.definition)).collect::<Result<Vec<_>, _>>() else { continue };
                let plates: Vec<[u32; 2]> = body.components.iter().zip(&kinds).map(|(c, k)| if k.class == CLASS_MICROPROCESSOR { c.chip.unwrap_or([1, 1]) } else { [0, 0] }).collect();
                let before = runs.0.lock().unwrap().len();
                assert_eq!(water(&body.components, &kinds, &plates), water_shared(Some(&runs), &body.components, &kinds, &plates), "{}", path.display());
                assert_eq!(compartments(&body.components, &kinds, &plates), compartments_shared(Some(&runs), &body.components, &kinds, &plates), "{}", path.display());
                bodies += 1;
                shared += usize::from(runs.0.lock().unwrap().len() == before);
            }
            catalog.end_hull_runs();
        }
        println!("hull runs: {bodies} bodies, {shared} of them took the layout's run");
        assert!(bodies > 0 && shared > 0);
    }

    /// Against what the original sent: `SW_DUMP_DIR` has `state/` with the
    /// definition and the state block of two vehicles as a client got
    /// them (`reference/notes/vehicle_state_layout.md`), `SW_GAME_ROM` is
    /// the game's `rom` folder. Without them nothing is checked.
    #[test]
    fn the_recorded_states_are_laid_out_as_the_original_sent_them() {
        let (Ok(dump), Ok(rom)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM")) else {
            eprintln!("SW_DUMP_DIR and SW_GAME_ROM are not both set: nothing checked");
            return;
        };
        let state = Path::new(&dump).join("state");
        if !state.join("vehicle-9-1-state.bin").exists() {
            eprintln!("{} has no recorded states: nothing checked", state.display());
            return;
        }
        let mut catalog = Catalog::new(Path::new(&rom).join("data/definitions"));
        let mut load = |name: &str| {
            let read = |file: String| std::fs::read(state.join(&file)).unwrap_or_else(|e| panic!("{file}: {e}"));
            let text = String::from_utf8_lossy(&read(format!("{name}-definition.xml"))).into_owned();
            let plan = Blueprint::parse(&text).unwrap();
            (Layout::of(&text, &plan, &mut catalog).unwrap_or_else(|e| panic!("{name}: {e}")), read(format!("{name}-state.bin")))
        };

        // One bed: a seat's state and nothing in it.
        let (bed, recorded) = load("vehicle-1-1");
        assert_eq!(bed.block, recorded);
        assert_eq!((bed.block.len(), bed.components.len(), bed.islands.len()), (446, 1, 0));
        assert_eq!(bed.field(0, "input_fluid"), Some((434, Kind::Fluid)));

        // The tractor.
        let (l, recorded) = load("vehicle-9-1");
        assert_eq!(l.block.len(), recorded.len());
        assert_eq!((l.block.len(), l.components.len()), (14067, 155));
        let islands: Vec<(Network, usize)> = l.islands.iter().map(|i| (i.kind, i.at)).collect();
        let fluid = (0..8).map(|i| (Network::Fluid, 64 * i));
        let rest = [(Network::Torque, 512), (Network::Torque, 516), (Network::Torque, 520), (Network::Engine, 524), (Network::Manifold, 536)];
        assert_eq!(islands, fluid.chain(rest).collect::<Vec<_>>());
        // Where components are, by the table of the note's section 4.
        for (index, class, at, len) in [
            (0, 31, 604, 83),
            (2, 0, 770, 4),
            (6, 16, 786, 167),
            (7, 41, 953, 62),
            (12, 10, 1205, 310),
            (14, 48, 1825, 407),
            (16, 52, 2639, 166),
            (23, 24, 3801, 583),
            (44, 37, 7564, 25),
            (45, 21, 7589, 58),
            (48, 8, 7763, 69),
            (152, 24, 12734, 583),
            (154, 16, 13900, 167),
        ] {
            let part = l.components[index];
            assert_eq!((part.component as usize, part.class, part.at, part.len), (index, class, at, len), "component {index}");
        }
        let total: usize = l.components.iter().map(|p| p.len).sum();
        assert_eq!(total + 604, 14067);
        assert_eq!(l.field(45, "value_f32"), Some((7589 + 45, Kind::F32)));
        assert_eq!(l.field(12, "light_is_on"), Some((1205 + 305, Kind::Bool)));
        assert_eq!(l.field(48, "button_is_on"), Some((7763 + 4, Kind::Bool)));

        // What is claimed of a fresh vehicle is what the original had,
        // wherever running the vehicle does not change it.
        let (mut slots, mut connected, mut torques) = (0, 0, 0);
        for part in 0..l.components.len() {
            for (name, at, kind) in l.fields(part) {
                let same = |range: std::ops::Range<usize>| {
                    assert_eq!(l.block[range.clone()], recorded[range.clone()], "{name} of component {part} at {range:?}")
                };
                match (kind, name) {
                    (Kind::SlotBool | Kind::SlotFloat | Kind::SlotComposite | Kind::SlotSignal | Kind::Fluid | Kind::Electric, _) => {
                        same(at..at + 4);
                        slots += 1;
                        connected += usize::from(recorded[at] != 0);
                    }
                    (Kind::Torque, _) => {
                        same(at..at + 4);
                        same(at + 16..at + 24);
                        torques += 1;
                    }
                    (_, "damage" | "spawner_pending" | "is_attracting" | "item" | "color" | "uses" | "oxygen" | "trim0" | "trim1" | "trim2" | "trim3") => {
                        same(at..at + kind.size())
                    }
                    _ => {}
                }
            }
        }
        assert_eq!((connected, torques), (26, 67));
        // The pipes from the exhaust manifold to the catalytic converters
        // had not been reached by anything yet.
        assert_eq!(l.block[192..256], recorded[192..256]);
        // The water the radiator and the engine's cooling start with is
        // what was found spread over them and the pipes between.
        let number = |block: &[u8], at: usize| f32::from_le_bytes(block[at..at + 4].try_into().unwrap());
        let (radiator, _) = l.field(23, "contained_volume").unwrap();
        let ours = number(&l.block, radiator) + number(&l.block, 540);
        let theirs: f32 = [radiator, 0, 64, 320, 540].iter().map(|at| number(&recorded, *at)).sum();
        assert_eq!(number(&l.block, radiator), 9.0);
        assert!((number(&l.block, 540) - 3.61).abs() < 1e-5, "{} litres of coolant", number(&l.block, 540));
        assert!((ours - theirs).abs() < 1e-3, "{ours} litres against {theirs}");
        // Nothing is claimed where the original had nothing.
        let (mut ours, mut theirs, mut both) = (0, 0, 0);
        for (at, (a, b)) in l.block.iter().zip(&recorded).enumerate() {
            assert!(*a == 0 || *b != 0, "byte {at} is {a} and was 0");
            ours += usize::from(*a != 0);
            theirs += usize::from(*b != 0);
            both += usize::from(*a != 0 && a == b);
        }
        println!(
            "vehicle 9 state: {} bytes in {} parts, {slots} slots; of {theirs} bytes that were not 0 the layout sets {ours}, {both} of them to the same",
            l.block.len(),
            l.islands.len() + l.components.len()
        );
    }
}
