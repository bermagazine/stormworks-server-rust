//! Vehicles the server puts into the world itself.
//!
//! A vehicle reaches a client in three steps, each asked for by the one
//! before (`reference/notes/vehicle_spawn.md`):
//!
//! 1. `add_vehicle`: there is a vehicle, here. The client asks what it is
//!    made of.
//! 2. `s2c_set_vehicle_data`: its definition, which is the XML text of a
//!    `<vehicle>` document as a vehicle file has it. The client builds the
//!    vehicle from it and asks for its state.
//! 3. `set_initial_vehicle_state` and `sync_vehicle_physics`: the state of
//!    its components, as a difference from the state sent in step 2, and
//!    where its bodies are. The vehicle is then live on that client.
//!
//! The original runs every vehicle itself, and a client does not: seen with
//! v1.15.26, a vehicle that is not static stays where the server put it,
//! hanging in the air if that is where it was put. It goes where the server
//! says its bodies are (`set_vehicle_body_motion_state`, every few ticks
//! while it moves), and a client follows that smoothly - provided the event
//! has as many elements as the client counts bodies and parts that move by
//! themselves on its own copy (see [`MOVING_PART_DEFINITIONS`]); otherwise
//! it drops the event without a word. So whatever is to move a vehicle has
//! to happen on the server: [`crate::physics`] does, with the vehicle's
//! logic for what drives it; and there is a test motion
//! ([`Vehicle::circles`]).
//!
//! What the components start with - fuel in the tanks, charge in the
//! batteries - the original works out when it loads a vehicle for the first
//! time and sends as the state; here the clients are asked to do that
//! themselves (`is_first_spawn`), and the state block is left empty, which
//! a client takes as "what you make of the definition".

use std::borrow::Cow;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use sw_core::blueprint::Blueprint;
use sw_core::definition::Catalog;
use sw_core::drive::{BodyFrame, Surroundings};
use sw_core::hull::Hull;
use sw_core::item::Item;
use sw_core::logic::weapon::Ammunition;
use sw_core::logic::Logic;
use sw_proto::pack::pack;
use sw_proto::world::{AddVehicle, BodyPhysics, PartPhysics, RigidBody, RopeLink, RopeNode, VehiclePhysics};
use sw_proto::{Event, SetVehicleData, Transform};

/// `--client-no-scripts` (an experiment, not the original's): clients are
/// sent each vehicle's document with its microcontrollers' Lua script texts
/// emptied, so a client does not load and first-run hundreds of scripts when
/// a big build spawns. The server still runs them. What they draw on
/// monitors (`onDraw`, which only clients run) stays blank on clients.
pub static CLIENT_NO_SCRIPTS: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// With `--scripts-near` alone, a vehicle with fewer scripts to empty than
/// this goes to every client whole and is never swapped: the flag is for
/// the builds of hundreds of scripts that make clients lag, while a small
/// drone's or a missile's few scripts are what makes it work on its pilot's
/// client - an FPV drone's video frequency, latched once at its launch by a
/// script's `onTick`, was lost by the copy without scripts (and by the
/// fresh copy that came back within the distance, whose Lua began again).
/// `SW_SCRIPTS_NEAR_LEAST` sets it.
const SCRIPTS_NEAR_LEAST: usize = 50;

fn scripts_near_least() -> usize {
    static LEAST: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *LEAST.get_or_init(|| std::env::var("SW_SCRIPTS_NEAR_LEAST").ok().and_then(|v| v.parse().ok()).unwrap_or(SCRIPTS_NEAR_LEAST))
}

/// With [`CLIENT_NO_SCRIPTS`], the packed document for clients; with
/// `--scripts-near`, for a vehicle of at least [`SCRIPTS_NEAR_LEAST`]
/// scripts to empty.
fn client_document(text: &str) -> Option<Vec<u8>> {
    let every = CLIENT_NO_SCRIPTS.load(std::sync::atomic::Ordering::Relaxed);
    if !every && crate::sparse::scripts_near() <= 0.0 {
        return None;
    }
    let (stripped, emptied) = without_scripts(text);
    (emptied > 0 && (every || emptied >= scripts_near_least())).then(|| pack(stripped.as_bytes()))
}

/// The text with every ` script="..."` / ` script='...'` attribute's value
/// emptied (the attribute is kept, so the microcontroller is the same to the
/// client but for what its scripts do), and how many were emptied. A script
/// that draws (`onDraw`, which only clients run: HUDs, monitors) is kept
/// whole.
fn without_scripts(text: &str) -> (String, usize) {
    let mut out = String::with_capacity(text.len());
    let mut emptied = 0;
    let mut rest = text;
    loop {
        let found = [" script=\"", " script='"].iter().filter_map(|key| rest.find(key).map(|at| (at, *key))).min_by_key(|(at, _)| *at);
        let Some((at, key)) = found else {
            out.push_str(rest);
            return (out, emptied);
        };
        let value = at + key.len();
        let quote = &key[key.len() - 1..];
        let Some(len) = rest[value..].find(quote) else {
            out.push_str(rest);
            return (out, emptied);
        };
        if rest[value..value + len].contains("onDraw") {
            out.push_str(&rest[..value + len + 1]);
        } else {
            out.push_str(&rest[..value]);
            out.push_str(quote);
            emptied += usize::from(len > 0);
        }
        rest = &rest[value + len + 1..];
    }
}

/// Radios (class 45, `rx_*`) and transponders: a piece with one keeps its
/// microprocessors in the far copy, since what they feed its transmitters
/// is what the other players' vehicles hear (every client works the radios
/// out itself).
const RADIO_DEFINITIONS: &[&str] = &[
    "rx_directional_large", "rx_directional", "rx_huge_v2", "rx_huge", "rx_large_v2", "rx_large", "rx_med_v2", "rx_med",
    "rx_small_v2", "rx_small", "rx_video_r", "rx_video_x", "transponder", "transponder_locator",
];

/// Not the original's (`--scripts-near`, `SW_FAR_NO_CHIPS` not "0"): the
/// packed document for players far from the vehicle - without scripts and
/// without its microprocessors, whose inner networks a client otherwise
/// ticks for nothing it can see. `None` when there is none to leave out,
/// when the piece has a radio, or when a body would be left empty (its
/// motion would no longer fit the copy). It goes with an empty state
/// (`vehicle_spawn.md` 6.4: accepted, the loader's state).
fn far_document_packed(text: &str) -> Option<Vec<u8>> {
    if crate::sparse::scripts_near() <= 0.0 || std::env::var("SW_FAR_NO_CHIPS").is_ok_and(|v| v == "0") {
        return None;
    }
    let (stripped, _) = without_scripts(text);
    far_document(&stripped).map(|doc| pack(doc.as_bytes()))
}

fn far_document(text: &str) -> Option<String> {
    if RADIO_DEFINITIONS.iter().any(|d| text.contains(&format!("d=\"{d}\"")) || text.contains(&format!("d='{d}'"))) {
        return None;
    }
    let (out, removed) = without_components(text, "microprocessor");
    if removed == 0 || has_empty_components(&out) {
        return None;
    }
    Some(out)
}

/// The end of the tag that starts at `at` (the index after its `>`),
/// stepping over quoted attribute values (a script kept for drawing may
/// hold a `>`).
fn tag_end(text: &str, at: usize) -> Option<usize> {
    let bytes = text.as_bytes();
    let mut quote: Option<u8> = None;
    let mut i = at;
    while i < bytes.len() {
        let b = bytes[i];
        match quote {
            Some(q) if b == q => quote = None,
            Some(_) => {}
            None if b == b'"' || b == b'\'' => quote = Some(b),
            None if b == b'>' => return Some(i + 1),
            None => {}
        }
        i += 1;
    }
    None
}

/// The text with every `<c d="name" ...>...</c>` element left out (inner
/// `<c>` of a microprocessor's own network included), and how many.
fn without_components(text: &str, name: &str) -> (String, usize) {
    let keys = [format!("<c d=\"{name}\""), format!("<c d='{name}'")];
    let mut out = String::with_capacity(text.len());
    let mut rest = 0;
    let mut removed = 0;
    loop {
        let found = keys.iter().filter_map(|k| text[rest..].find(k.as_str()).map(|i| rest + i)).min();
        let Some(start) = found else {
            out.push_str(&text[rest..]);
            return (out, removed);
        };
        let Some(open_end) = tag_end(text, start) else {
            out.push_str(&text[rest..]);
            return (out, removed);
        };
        let mut end = open_end;
        if !text[..open_end].ends_with("/>") {
            // Walk to the matching </c>.
            let mut depth = 1;
            let mut i = open_end;
            let mut done = false;
            while let Some(lt) = text[i..].find('<').map(|j| i + j) {
                if text[lt..].starts_with("</c>") {
                    depth -= 1;
                    i = lt + 4;
                    if depth == 0 {
                        end = i;
                        done = true;
                        break;
                    }
                } else if text[lt..].starts_with("<c ") || text[lt..].starts_with("<c>") || text[lt..].starts_with("<c/") {
                    let Some(e) = tag_end(text, lt) else { break };
                    if !text[..e].ends_with("/>") {
                        depth += 1;
                    }
                    i = e;
                } else {
                    i = lt + 1;
                }
            }
            if !done {
                out.push_str(&text[rest..]);
                return (out, removed);
            }
        }
        out.push_str(&text[rest..start]);
        rest = end;
        removed += 1;
    }
}

/// Whether some `<components>` list is left with nothing in it.
fn has_empty_components(text: &str) -> bool {
    let mut from = 0;
    while let Some(i) = text[from..].find("<components>").map(|j| from + j) {
        let after = &text[i + "<components>".len()..];
        if after.trim_start().starts_with("</components>") {
            return true;
        }
        from = i + 1;
    }
    text.contains("<components/>")
}

#[cfg(test)]
mod client_script_tests {
    #[test]
    fn scripts_are_emptied_and_nothing_else_changes() {
        let text = "<o id=\"9\" script=\"-- a\nfunction onTick() end\"><o id=\"16\" script='local x = \"1\"' b=\"2\"/><c d=\"script\"/>";
        assert_eq!(super::without_scripts(text), ("<o id=\"9\" script=\"\"><o id=\"16\" script='' b=\"2\"/><c d=\"script\"/>".to_owned(), 2));
        assert_eq!(super::without_scripts("<v/>"), ("<v/>".to_owned(), 0));
        let draws = "<o script=\"function onDraw() screen.drawText(1,1,'x') end\"/><o script=\"function onTick() end\"/>";
        assert_eq!(super::without_scripts(draws), ("<o script=\"function onDraw() screen.drawText(1,1,'x') end\"/><o script=\"\"/>".to_owned(), 1));
    }
}

#[cfg(test)]
const IDENTITY: [f32; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// What a vehicle is made of: a `<vehicle>` document.
#[derive(Clone, PartialEq)]
pub struct Definition {
    /// The document, packed for `s2c_set_vehicle_data`.
    packed: Arc<Vec<u8>>,
    /// With [`CLIENT_NO_SCRIPTS`]: the document clients are sent instead,
    /// its microcontrollers' Lua script texts emptied (made off the tick,
    /// with the reading). The full one stays for saves and the workbench.
    client_packed: Option<Arc<Vec<u8>>>,
    /// With `--scripts-near`: the document players far from the vehicle get
    /// ([`far_document`]): without scripts and without microprocessors.
    far_packed: Option<Arc<Vec<u8>>>,
    /// Length of the document's text.
    pub text_len: usize,
    /// Fixed in place, by its document's `is_static` or by the addon
    /// component or tile it is of ([`Definition::cut_fixed`]).
    pub is_static: bool,
    /// The document this vehicle was cut from is fixed in place: the
    /// group's `structure` flag of `add_vehicle` (`G+192 = L0+668`,
    /// `vehicle_spawn.md` 3.3), which every vehicle of a cut document has,
    /// while only the first has [`Definition::is_static`].
    pub structure: bool,
    /// The document has a keep-active block (`no_sleep`: class 46,
    /// `metadata_component_type` 0): the streamer never lets the vehicle
    /// go, and it keeps the tiles and the vehicles around it loaded as a
    /// player does (`L+670`, set by `sub_1403D3B80` over the whole document
    /// a spawn reads, which every vehicle it is cut into takes;
    /// `vehicle_spawn.md` 3.3, 3.4).
    pub no_sleep: bool,
    /// Where each body is within the vehicle, in the document's order: a
    /// 4x4 matrix, rows are the axes, the fourth row the translation. A
    /// vehicle file from the editor states none, and they are all identity:
    /// the bodies share the vehicle's grid.
    pub bodies: Vec<[f32; 16]>,
    /// Each body's `unique_id` (`body+5164`), what events name a body by
    /// (`sub_1403CC790`).
    pub body_ids: Vec<u32>,
    /// Every component in document order, by body. The original add-on
    /// component searches walk this order and use each component's local
    /// `vp` and supported `custom_name` (`sub_1405B3060`, `sub_1405B3120`).
    pub component_plans: Arc<Vec<Vec<sw_core::blueprint::ComponentPlan>>>,
    /// How many components the bodies have between them.
    pub components: usize,
    /// For each body, the records its components add to event 47 after
    /// the body's own (the flags-2 state, [`PhysicsRecord`]), in the
    /// body's component order. Without the game's definitions: one
    /// [`PhysicsRecord::Unknown`] in each body.
    pub physics_records: Vec<Vec<PhysicsRecord>>,
    /// How many of the components are parts that move by themselves; see
    /// [`MOVING_PART_DEFINITIONS`].
    pub moving_parts: usize,
    /// Where each body's centre of mass is, in metres from the origin of
    /// its grid. This is the point the original tells clients the place of
    /// (`sync_vehicle_physics`, `set_vehicle_body_motion_state`), and a
    /// client draws the body around it, having worked the same point out
    /// for itself (`reference/notes/vehicle_recording.md`).
    pub centres: Vec<[f32; 3]>,
    /// What the bodies weigh between them, in kilograms; 0 when not
    /// weighed.
    pub mass: f32,
    /// The document's `<authors>` (`L+688`, copied to the record's `V+168`
    /// by `sub_1405FF0A0`): each one's username and Steam id, in order.
    pub authors: Vec<(String, u64)>,
    /// What a workbench spawn names its record (`V+192`, `sub_1405FF0A0`):
    /// the custom name of the vehicle's first map icon (class 46,
    /// `metadata_component_type` 1, `sub_1403D3E40`), empty when it shows
    /// none; `None` without an icon.
    pub icon_name: Option<String>,
    /// `L+664` as `server.getVehicleComponents` gives it: the bodies'
    /// final masses after the mass-ratio rule and its extra masses, which
    /// keeps each group's total (`sub_1403CF170`): the raw masses of the
    /// bodies, a static vehicle's first body left out (it weighs 0), and
    /// of the extra masses. 0 when not weighed.
    pub total_mass: f32,
    /// The voxel octrees' counters summed over the bodies
    /// (`sw_core::mass::voxel_count`), `voxels` of
    /// `server.getVehicleComponents`; 0 without the definitions.
    pub voxels: u32,
    /// Why the bodies were not weighed, when they were not: the centres are
    /// then the origins, and clients show the vehicle off its place by as
    /// much as its real centre is from there.
    pub unweighed: Option<String>,
    /// The vehicle as the physics takes it: weight, shape and volume.
    /// `None` for a vehicle that was not weighed: nothing moves it.
    pub hull: Option<Arc<Hull>>,
    /// For a vehicle whose bodies are joined by pivots, pistons and the
    /// like: its bodies as pieces that move each on their own, and the
    /// joints between them (`sw_core::joint::Assembly`). `None` for one
    /// that is all one rigid body, which `hull` is then.
    pub assembly: Option<Arc<sw_core::joint::Assembly>>,
    /// The vehicle's logic as built: buttons, links, lamps. `None` without
    /// the game's definitions, or when nothing of the vehicle takes part.
    /// The vehicle that is spawned from this takes it over.
    pub logic: Option<Logic>,
    /// How the vehicle's state is laid out as clients keep it, with the
    /// state of a vehicle just spawned; the spawned vehicle takes it over.
    /// `None` when that could not be worked out for certain - `stateless`
    /// then says why - and clients are told nothing of what its buttons
    /// and lamps do.
    pub state: Option<sw_core::state::Layout>,
    /// [`Definition::logic`] and [`Definition::state`] of a definition that
    /// many vehicles are made of ([`Definition::shared`]): a vehicle copies
    /// them only when it is loaded ([`Vehicle::wake`]).
    pub parts: Option<Arc<Parts>>,
    pub stateless: Option<String>,
    /// What the mass-ratio rule makes of the bodies the vehicle's
    /// components own, and of a vehicle of one piece ([`Weights`]).
    pub weights: Weights,
    /// The document's logic links of type 8 (ropes): the two rope nodes'
    /// cells each joins (`sw_core::blueprint::Link`).
    pub rope_links: Vec<[[i32; 3]; 2]>,
    /// The packs of the mods' parts it has (`sw_core::mods`), as clients
    /// are sent them with its data; empty without one.
    pub bins: Vec<u8>,
    /// The same, as they are: a pack a vehicle has stays with the server
    /// (`sw_core::brought`).
    pub packs: Vec<Arc<sw_core::mods::Pack>>,
    /// What each body weighs by itself, kg (0 when not weighed): the
    /// heaviest is the reference body of message 18 (`L+660`).
    pub body_masses: Vec<f32>,
    /// The lowest and highest voxel of each body's grid, solid or not
    /// (`B+936`, what `sub_1406FE180` finds in it; v1.15.33 `B+848`,
    /// `sub_140754620`); `None` for an empty grid, or one not weighed.
    pub body_boxes: Vec<Option<([i32; 3], [i32; 3])>>,
    /// Its lights (classes 10 and 11, `vt+128`) and its monitors (class 43,
    /// `vt+336`), for the notices of a load (`session/load_notices.rs`).
    pub lights: u32,
    pub monitors: u32,
    /// The shapes of its pieces in the world, made as it was read
    /// ([`Shapes`]).
    pub shapes: Shapes,
    /// Of `state` and `logic` as they were read; the spawned vehicle takes
    /// it over with them.
    pub state_places: Option<StatePlaces>,
}

/// The logic and the state's layout a vehicle makes a copy of for itself
/// when it is loaded, and where the state has what is written of it.
pub struct Parts(std::sync::Mutex<(Option<Logic>, Option<sw_core::state::Layout>, Option<StatePlaces>)>);

// They are made of the rest of the definition, as its shapes.
impl PartialEq for Parts {
    fn eq(&self, _: &Parts) -> bool {
        true
    }
}

// What `#[derive(Debug)]` writes, without the shapes and places made ahead:
// they are made of what is written (and the fingerprints of spawns compare
// this).
impl std::fmt::Debug for Definition {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Definition")
            .field("packed", &self.packed)
            .field("text_len", &self.text_len)
            .field("is_static", &self.is_static)
            .field("structure", &self.structure)
            .field("no_sleep", &self.no_sleep)
            .field("bodies", &self.bodies)
            .field("body_ids", &self.body_ids)
            .field("component_plans", &self.component_plans)
            .field("components", &self.components)
            .field("moving_parts", &self.moving_parts)
            .field("centres", &self.centres)
            .field("mass", &self.mass)
            .field("unweighed", &self.unweighed)
            .field("hull", &self.hull)
            .field("assembly", &self.assembly)
            .field("logic", &self.logic)
            .field("state", &self.state)
            .field("stateless", &self.stateless)
            .field("weights", &self.weights)
            .field("rope_links", &self.rope_links)
            .field("body_masses", &self.body_masses)
            .field("body_boxes", &self.body_boxes)
            .finish()
    }
}

/// The shapes of a vehicle's pieces in the world - each piece's children
/// and, under Bullet, its compound with them (`sw_core::space::PieceShapes`)
/// - made on the thread that reads the vehicle, so that the tick that puts
/// it into the world does not make them (`perf_plan.md` 6). One for each
/// piece of its assembly, or one for its hull; none for a vehicle with no
/// hull. Made for the wheels its logic has as it is read
/// ([`crate::physics::piece_wheels`]): the world takes them only for the
/// same hull and wheels, the compound only once; otherwise it makes them
/// itself, as before. Copies of the definition share them.
#[derive(Clone, Default)]
pub struct Shapes(Vec<Arc<sw_core::space::PieceShapes>>);

impl Shapes {
    /// The shapes made for one piece.
    pub fn piece(&self, piece: usize) -> Option<&sw_core::space::PieceShapes> {
        self.0.get(piece).map(|s| &**s)
    }

    /// Those of a vehicle read: its hull, its assembly and its logic. With
    /// threads to spare (`sw_core::par`), pieces are made side by side, and
    /// kept in their order.
    fn of(hull: &Hull, assembly: Option<&sw_core::joint::Assembly>, logic: Option<&Logic>) -> Shapes {
        let bullet = sw_core::space::backend() == sw_core::space::Backend::Bullet;
        let wheels = crate::physics::piece_wheels(logic, hull, assembly, bullet);
        let hulls: Vec<&Hull> = match assembly {
            Some(assembly) => assembly.pieces.iter().map(|p| &p.hull).collect(),
            None => vec![hull],
        };
        let make = |p: usize| Arc::new(sw_core::space::PieceShapes::of(hulls[p], wheels[p].wheels()));
        // The largest first.
        Shapes(sw_core::par::map(hulls.len(), || sw_core::par::largest_first(hulls.len(), |p| hulls[p].regions.len()), make))
    }
}

// They are made of the rest of the definition.
impl PartialEq for Shapes {
    fn eq(&self, _: &Shapes) -> bool {
        true
    }
}

/// The mass-ratio rule's result for what is not a piece of the vehicle's
/// [`sw_core::joint::Assembly`] (`sw_core::joint::mass_ratio`): each
/// (mass in the world, share of gravity).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Weights {
    /// The vehicle's one piece, when it is all one and its extra masses
    /// change it; `None` to take the hull as it weighs.
    pub body: Option<(f64, f64)>,
    /// Each of its older wheels' balls (`Logic::moving().discs`, in their
    /// order).
    pub discs: Vec<(f64, f64)>,
    /// For each of its rotors (`drive().rotors`), its blades, when it has
    /// a body of blades.
    pub blades: Vec<Option<(f64, f64)>>,
    /// Likewise for each water propeller (`drive().propellers`).
    pub propeller_blades: Vec<Option<(f64, f64)>>,
    /// Each of its skis' bodies (`Logic::moving().skis`).
    pub skis: Vec<(f64, f64)>,
}

/// The `<author steam_id username/>` of a document's `<authors>`
/// (`sub_140726320`), the username's entities read back.
pub fn authors_of(text: &str) -> Vec<(String, u64)> {
    let Some(start) = text.find("<authors") else { return Vec::new() };
    let rest = &text[start..];
    let end = rest.find("</authors>").map_or_else(|| rest.find("/>").map_or(rest.len(), |e| e + 2), |e| e + 10);
    let Ok(tags) = sw_core::xml::tags(&rest[..end]) else { return Vec::new() };
    tags.iter()
        .filter(|t| t.opens && t.name == "author")
        .map(|t| {
            let name = t.get("username").unwrap_or_default();
            let name = name.replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&apos;", "'").replace("&amp;", "&");
            (name, t.get("steam_id").and_then(|v| v.trim().parse().ok()).unwrap_or(0))
        })
        .collect()
}

/// The bodies components own, as extra masses of the mass-ratio rule
/// (`sub_1403CFBC0`, vt+776): each one's body and raw mass - wheels'
/// balls, rotors' blades, skis.
fn extra_masses(logic: &Logic) -> Vec<(usize, f64)> {
    let discs = logic.moving().discs.iter().map(|d| (d.body as usize, f64::from(d.params.mass.max(DISC_MASS_LEAST))));
    // Every class-2 part is one, with or without a body of blades - fans
    // and water propellers too (vt+776 = `sub_1400C5A80` for the whole
    // class; `read_aero.md` 4.4, 4.7).
    let rotors = logic.drive().rotors.iter().map(|r| (r.body as usize, sw_core::joint::BLADE_MASS));
    let propellers = logic.drive().propellers.iter().map(|p| (p.body as usize, sw_core::joint::BLADE_MASS));
    // A ski: 10 kg (vt+784 `sub_140334350`).
    let skis = logic.moving().skis.iter().map(|k| (k.body as usize, sw_core::drive::ski::MASS));
    discs.chain(rotors).chain(propellers).chain(skis).collect()
}

/// What the raw mass of an older wheel's ball is taken as at the least,
/// for a definition that states none.
pub const DISC_MASS_LEAST: f32 = 0.1;

/// The class of the components that have an element of their own in
/// `set_vehicle_body_motion_state`, after those of the bodies: the
/// ray-cast wheels (`wheel_advanced`). A client drops the event
/// when the number of elements is not what it counts on its own copy of
/// the vehicle, so the server has to know them.
///
/// That it is this class and no other is read from the original
/// (`reference/notes/drive_chain.md`, 4.5): the event's builder
/// `sub_1405C5F20` asks every component of every body, through the entry
/// at +816 of its class's table, whether it has an element, and of the 62
/// classes' tables only that of class 41 (0x14096F0B8, `sub_1402BCE80`)
/// has an entry of its own there - it says yes when the wheel has its ball
/// in the world; the older wheels (class 4), train wheels (36), skis (40),
/// rotors, doors and seats have the common one, which says no. It fits
/// what was seen: the original told its tractor with the body and four
/// wheels, never the sliding door, and a v1.15.26 client followed the
/// tractor only when told with four, and a helicopter with none
/// (`reference/notes/vehicle_recording.md`). It was read once and not gone
/// over again, and no vehicle with wheels of the other classes was tried
/// on a client: should such a vehicle stand still on clients while it
/// moves here, this is the place.
pub const MOVING_PART_CLASS: u32 = 41;
/// The game's definitions of that class, for when the server has none of
/// them to look the class up in.
pub const MOVING_PART_DEFINITIONS: &[&str] = &[
    // wheel_advanced (41)
    "wheel_advanced_3", "wheel_advanced_3_sus", "wheel_advanced_5", "wheel_advanced_5_sus",
    "wheel_advanced_7", "wheel_advanced_7_sus", "wheel_advanced_9", "wheel_advanced_9_sus", "wheel_tank_1",
    "wheel_tank_1_wide", "wheel_tank_5", "wheel_tank_5_2", "wheel_tank_7", "wheel_tank_drive_1",
    "wheel_tank_drive_1_wide", "wheel_tank_drive_5", "wheel_tank_drive_5_2", "wheel_tank_drive_7",
];

/// What a component adds to event 47 after its body's `local_transform`
/// and rigid body (its class serializer, vtable +608, with flag 2; the
/// pointer each tests is set by the class's physics build, vtable +736,
/// for every component of a vehicle put into the world):
///
/// * a harness seat (`seat_pose` 4): `hanging_physics` (`sub_14025BC50`,
///   `comp+5640` of `sub_140259980`);
/// * wheels 4 and 41, skis 40: `body` (`sub_1402B7910` / `sub_1402B7DB0`
///   `+336`, `sub_1402BBB30` / `sub_1402BC300` `+912`, `sub_1403336F0` /
///   `sub_140333870` `+336`);
/// * doors 13, 29, 50, 51: `door_physics` (`sub_1402E99E0`,
///   `sub_1402EB560`, `sub_1402EF020`; `+368` of `sub_1402E9CF0` (13, 51)
///   or `sub_1402EB880` (29, 50));
/// * train wheels 36: `body` (`sub_140315A00`) of the bogie box, which
///   the host builds (`sub_140315CB0`) for the two train wheels of a body
///   that the loader (`sub_1403C5B40`) marks `+864`: the first with the
///   largest cell z and the first with the smallest (the same one when
///   there is one);
/// * the "a" half of a winch (20): `cable_position` and its rope's soft
///   body (`sub_1402F5780`, `sub_14014CFA0`), made by the pairing
///   (`sub_1402F5B50`: 10 nodes, 9 links); an "a" half without its "b" is
///   taken out of the vehicle by the loader, and writes nothing.
///
/// Each rigid body is 64 bytes (`sub_14014DDB0`). No other class writes
/// anything with flag 2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhysicsRecord {
    /// A rigid body of the component at this place in its body's list.
    Rigid(usize),
    /// A winch's "a" half at this place, and which of the vehicle's joints
    /// ([`sw_core::joint::pairs`]) it is.
    Winch { component: usize, pair: usize },
    /// What is not known (a component of a kind the server has no
    /// definition of): the block stops before it, and a client that runs
    /// out of bytes keeps what it has for the rest.
    Unknown,
}

/// The nodes and links of a winch's rope (`sub_1402F5B50`: `create_rope`
/// of resolution 8).
pub const WINCH_ROPE_NODES: usize = 10;

impl PhysicsRecord {
    /// What the component at `index` of its body adds, by its definition,
    /// leaving out the classes that depend on more than it (36, 20): `None`
    /// when nothing.
    pub fn of(definition: Option<&sw_core::definition::ComponentDefinition>, index: usize) -> Option<PhysicsRecord> {
        let Some(definition) = definition else { return Some(PhysicsRecord::Unknown) };
        match definition.class {
            1 => (definition.seat_pose == 4).then_some(PhysicsRecord::Rigid(index)),
            4 | 41 | 40 | 13 | 29 | 50 | 51 => Some(PhysicsRecord::Rigid(index)),
            _ => None,
        }
    }

    /// Every body's records, in its components' order.
    pub fn of_plan(plan: &Blueprint, catalog: &mut Catalog) -> Vec<Vec<PhysicsRecord>> {
        let kinds: Vec<Vec<Option<Arc<sw_core::definition::ComponentDefinition>>>> =
            plan.bodies.iter().map(|b| b.components.iter().map(|c| catalog.get(&c.definition).ok()).collect()).collect();
        let class = |b: usize, c: usize| kinds[b][c].as_ref().map(|d| d.class);
        let winches = kinds.iter().flatten().flatten().any(|d| d.class == sw_core::rope::CLASS_WINCH);
        let pairs = if winches { sw_core::joint::pairs(plan, catalog) } else { Vec::new() };
        plan.bodies
            .iter()
            .enumerate()
            .map(|(b, body)| {
                // sub_1403C5B40: the train wheels that get a bogie.
                let trains: Vec<usize> = (0..body.components.len()).filter(|&c| class(b, c) == Some(36)).collect();
                let z = |c: &usize| body.components[*c].position[2];
                let mut highest: Option<usize> = None;
                let mut lowest: Option<usize> = None;
                for c in &trains {
                    if highest.is_none_or(|h| z(c) > z(&h)) {
                        highest = Some(*c);
                    }
                    if lowest.is_none_or(|l| z(c) < z(&l)) {
                        lowest = Some(*c);
                    }
                }
                (0..body.components.len())
                    .filter_map(|c| match class(b, c) {
                        Some(36) => (Some(c) == highest || Some(c) == lowest).then_some(PhysicsRecord::Rigid(c)),
                        Some(20) => pairs.iter().position(|p| p.a == (b, c) && p.class == sw_core::rope::CLASS_WINCH).map(|pair| PhysicsRecord::Winch { component: c, pair }),
                        _ => PhysicsRecord::of(kinds[b][c].as_deref(), c),
                    })
                    .collect()
            })
            .collect()
    }
}

/// What a document is of, as it is read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Of {
    /// A spawn: cut into its vehicles.
    Spawn,
    /// A spawn, or one of the vehicles it was cut into: a save's of before
    /// documents were cut.
    Either,
    /// One vehicle.
    Vehicle,
}

/// Which components of a document the original's loader drops
/// ([`sw_core::mass::cleaned`]), the links it moves put into the plan;
/// none when a component is of a kind the catalog does not have, which
/// stops the weighing later. Those that lead to other vehicles stay.
fn left_out(plan: &mut Blueprint, catalog: &mut Catalog) -> Vec<Vec<bool>> {
    let cleaned = sw_core::mass::cleaned(plan, catalog, false).unwrap_or_else(|_| sw_core::mass::Cleaned::none(plan));
    cleaned.relink(plan);
    cleaned.gone
}

impl Definition {
    /// Reads a vehicle document: a vehicle file of the game, what the
    /// original sends as a vehicle's definition, or what was made of a
    /// vehicle from a workbench. With the game's component definitions at
    /// hand (`catalog`) each body is weighed, which is what tells where its
    /// centre of mass is; without them, or with a component of a kind they
    /// do not have, the vehicle is taken as is and its bodies are told as
    /// if their weight were at the origin of their grids.
    pub fn parse(text: &str, catalog: Option<&mut Catalog>) -> Result<Definition, String> {
        Definition::parse_timed(text, catalog, &mut Stages::default())
    }

    /// [`Definition::parse`], writing down how long each stage took.
    pub fn parse_timed(text: &str, catalog: Option<&mut Catalog>, stages: &mut Stages) -> Result<Definition, String> {
        read_threads();
        let plan = stages.time("blueprint", || Blueprint::parse(text))?;
        let mut catalog = catalog;
        if let Some(catalog) = catalog.as_deref_mut() {
            sw_core::mass::measure(&plan, catalog)?;
        }
        Ok(Definition::of_plan(text, plan, None, catalog, stages))
    }

    /// Reads a vehicle document as the original's spawn takes it: cut into
    /// one vehicle for each group of bodies that joints, winches and
    /// flexible belts join (`sw_core::cut`), in the groups' order, each
    /// read as [`Definition::parse`] reads a document. Without the game's
    /// component definitions nothing is known of what joins the bodies,
    /// and the document is one vehicle.
    pub fn cut(text: &str, catalog: Option<&mut Catalog>) -> Result<Vec<Definition>, String> {
        Definition::cut_timed(text, catalog, &mut Stages::default())
    }

    /// [`Definition::cut`], writing down how long each stage took (those
    /// of the vehicles it is cut into added up).
    pub fn cut_timed(text: &str, catalog: Option<&mut Catalog>, stages: &mut Stages) -> Result<Vec<Definition>, String> {
        Definition::cut_as(text, None, Of::Spawn, catalog, stages)
    }

    /// The same of a document whose first vehicle is fixed in place or not
    /// by the addon component it is of (`V+210 = vehicle_is_static`, its
    /// `L+673`): static when either says so (`sub_140420BF0`: `L+672` or
    /// `L+673`), it is weighed and joined as such. A structure it is only
    /// by its document (`L+672`, the group's `G+192`; `sub_1404B4E10`).
    pub fn cut_fixed(text: &str, fixed: Option<bool>, catalog: Option<&mut Catalog>, stages: &mut Stages) -> Result<Vec<Definition>, String> {
        Definition::cut_as(text, fixed, Of::Spawn, catalog, stages)
    }

    /// [`Definition::cut_fixed`] of a saved document, which may be one of
    /// those a spawn's was cut into: its links to the others stay.
    pub fn cut_saved(text: &str, fixed: Option<bool>, catalog: Option<&mut Catalog>) -> Result<Vec<Definition>, String> {
        Definition::cut_as(text, fixed, Of::Either, catalog, &mut Stages::default())
    }

    /// The vehicle of a document a spawn's was cut into, or that was never
    /// to be cut: one, whatever joins its bodies. The original's streamer
    /// loads a record from its own document and cuts nothing
    /// (`sub_140420BF0`): a half of a joint left without its other half by
    /// the cut takes no body with it.
    pub fn of_record(text: &str, fixed: Option<bool>, catalog: Option<&mut Catalog>) -> Result<Definition, String> {
        Definition::cut_as(text, fixed, Of::Vehicle, catalog, &mut Stages::default()).map(|mut one| one.remove(0))
    }

    fn cut_as(text: &str, fixed: Option<bool>, of: Of, catalog: Option<&mut Catalog>, stages: &mut Stages) -> Result<Vec<Definition>, String> {
        let threads = read_threads();
        let mut plan = stages.time("blueprint", || Blueprint::parse(text))?;
        let structure = plan.is_static;
        plan.is_static |= fixed == Some(true);
        let Some(catalog) = catalog else { return Ok(vec![Definition { structure, ..Definition::of_plan(text, plan, None, None, stages) }]) };
        sw_core::mass::measure(&plan, catalog)?;
        catalog.begin_document();
        let definitions = Definition::cut_plan(text, plan, structure, of, catalog, stages, threads);
        catalog.end_document();
        definitions
    }

    /// The rest of [`Definition::cut_as`], with the document read.
    fn cut_plan(text: &str, mut plan: Blueprint, structure: bool, of: Of, catalog: &mut Catalog, stages: &mut Stages, threads: usize) -> Result<Vec<Definition>, String> {
        // The spawn takes the lone halves of joints out of the whole document
        // and cuts it; the rest goes as each vehicle is loaded from its own.
        let none = |plan: &Blueprint| sw_core::mass::Cleaned::none(plan);
        let several = plan.bodies.len() > 1 && of != Of::Vehicle;
        let cleaning = sw_core::mass::Cleaning::of(&plan, catalog).ok();
        let gone = cleaning.as_ref().filter(|_| several).and_then(|c| c.before_cut().ok()).unwrap_or_default();
        let kept = gone.iter().flatten().any(|out| *out).then(|| {
            let mut kept = plan.clone();
            kept.leave_out(&gone);
            kept
        });
        let cut = (of != Of::Vehicle).then(|| stages.time("cut", || sw_core::cut::Cut::of(kept.as_ref().unwrap_or(&plan), catalog)));
        let Some(cut) = cut.filter(|cut| cut.count > 1) else {
            let cleaned = cleaning.and_then(|c| c.done(of == Of::Spawn).ok()).unwrap_or_else(|| none(&plan));
            drop(kept);
            cleaned.relink(&mut plan);
            return Ok(vec![Definition { structure, ..Definition::of_plan(text, plan, Some(cleaned.gone), Some(catalog), stages) }]);
        };
        drop(cleaning);
        // Each document's text, and its reading made of the whole one's:
        // what reading it again would give (`Blueprint::part`); side by
        // side when there is a thread to spare.
        let ((documents, documents_took), (plans, plans_took)) = sw_core::par::join(|| timed(|| cut.documents(text)), || timed(|| cut.plans(&plan)));
        stages.0.push(("cut", documents_took));
        stages.0.push(("cut", plans_took));
        let documents = documents?;
        let no_sleep = keeps_active(kept.as_ref().unwrap_or(&plan), Some(&mut *catalog));
        drop((plan, kept));
        let mut each = Stages::default();
        let mut definitions = Definition::read_documents(&documents, plans, catalog, &mut each, threads)?;
        for definition in &mut definitions {
            definition.structure = structure;
            definition.no_sleep = no_sleep;
        }
        stages.merge(&each);
        Ok(definitions)
    }

    /// Each of the documents a spawn was cut into, read as
    /// [`Definition::parse_timed`] reads it, in their order. With more than
    /// one thread they are read side by side (`sw_core::par`, the largest
    /// first), each thread with a copy of the component definitions: what
    /// each is made into is the same as one after the other (nothing is
    /// shared but what is only read, and the catalog only caches what its
    /// files say), and so is the error given back - that of the first
    /// document that has one. A document that holds half of all the text or
    /// more is read first, by itself, with the threads on its stages and
    /// bodies ([`Definition::of_plan`]).
    fn read_documents(
        documents: &[String],
        plans: Vec<Blueprint>,
        catalog: &mut Catalog,
        stages: &mut Stages,
        threads: usize,
    ) -> Result<Vec<Definition>, String> {
        let mut read: Vec<Option<Result<Definition, String>>> = (0..documents.len()).map(|_| None).collect();
        let plans: Vec<std::sync::Mutex<Option<Blueprint>>> = plans.into_iter().map(|p| std::sync::Mutex::new(Some(p))).collect();
        let plan = |k: usize| plans[k].lock().ok().and_then(|mut p| p.take()).expect("each document's plan taken once");
        let total: usize = documents.iter().map(String::len).sum();
        let mut left: Vec<usize> = (0..documents.len()).collect();
        if threads > 1 {
            if let Some(big) = (0..documents.len()).find(|&k| 2 * documents[k].len() >= total) {
                read[big] = Some(Ok(Definition::of_plan(&documents[big], plan(big), None, Some(catalog), stages)));
                left.retain(|&k| k != big);
            }
        }
        // The largest first, so that no thread is left with a large one at
        // the end while the others wait.
        let order = || sw_core::par::largest_first(left.len(), |j| documents[left[j]].len());
        let done = sw_core::par::map_with(catalog, left.len(), order, Catalog::clone, |catalog, j| {
            let k = left[j];
            let mut own = Stages::default();
            let definition = Ok::<_, String>(Definition::of_plan(&documents[k], plan(k), None, Some(catalog), &mut own));
            (definition, own)
        });
        for (j, (definition, own)) in done.into_iter().enumerate() {
            stages.merge(&own);
            read[left[j]] = Some(definition);
        }
        read.into_iter().map(|r| r.expect("every document read")).collect()
    }

    /// [`Definition::parse_timed`] of a document already read. The
    /// components the original's loader drops (`gone`, when it was worked
    /// out already: [`left_out`]) are in no body, no logic and no state
    /// (`sub_1403BA8B0`); the text keeps them, and each client's loader
    /// drops them itself.
    fn of_plan(text: &str, mut plan: Blueprint, gone: Option<Vec<Vec<bool>>>, mut catalog: Option<&mut Catalog>, stages: &mut Stages) -> Definition {
        let mut voxels = 0;
        let mut gone = gone.unwrap_or_default();
        if let Some(catalog) = catalog.as_deref_mut() {
            voxels = sw_core::mass::voxel_count(&plan.bodies, catalog);
            if gone.is_empty() {
                gone = left_out(&mut plan, catalog);
            }
            if gone.iter().flatten().any(|out| *out) {
                plan.leave_out(&gone);
            } else {
                gone.clear();
            }
        }
        let moving_parts = plan
            .bodies
            .iter()
            .flat_map(|b| &b.components)
            .filter(|c| MOVING_PART_DEFINITIONS.contains(&&*c.definition))
            .count();
        let mut component_plans: Vec<Vec<_>> = plan.bodies.iter().map(|body| body.components.clone()).collect();
        if let Some(catalog) = catalog.as_deref_mut() {
            for component in component_plans.iter_mut().flatten() {
                if component.custom_name.as_ref().is_some_and(|name| !name.is_empty())
                    && !catalog.get(&component.definition).is_ok_and(|definition| definition.flags & 0x2000 != 0)
                {
                    // sub_14023D610 only exposes a custom name when the
                    // component definition has flag 0x2000.
                    component.custom_name = None;
                }
            }
        }
        let no_sleep = keeps_active(&plan, catalog.as_deref_mut());
        let icon_name = catalog
            .as_deref_mut()
            .and_then(|catalog| {
                let icon = component_plans.iter().flatten().find(|c| catalog.get(&c.definition).is_ok_and(|d| d.class == 46 && d.metadata_component_type == 1))?;
                Some(icon.custom_name.as_deref().unwrap_or_default().to_owned())
            });
        // With the definitions at hand the text is packed while the logic
        // is read, below.
        let packed = if catalog.is_some() { Vec::new() } else { stages.time("packing", || pack(text.as_bytes())) };
        let client_packed = if catalog.is_some() { None } else { client_document(text) };
        let far_packed = if catalog.is_some() { None } else { far_document_packed(text) };
        let mut definition = Definition {
            packed: Arc::new(packed),
            client_packed: client_packed.map(Arc::new),
            far_packed: far_packed.map(Arc::new),
            text_len: text.len(),
            is_static: plan.is_static,
            structure: plan.is_static,
            no_sleep,
            bodies: plan.bodies.iter().map(|b| b.local_transform).collect(),
            body_ids: plan.bodies.iter().map(|b| b.unique_id).collect(),
            component_plans: Arc::new(component_plans),
            components: plan.components(),
            physics_records: vec![vec![PhysicsRecord::Unknown]; plan.bodies.len()],
            moving_parts,
            centres: vec![[0.0; 3]; plan.bodies.len()],
            mass: 0.0,
            total_mass: 0.0,
            voxels,
            authors: authors_of(text),
            icon_name,
            unweighed: Some("the server has no component definitions".to_owned()),
            hull: None,
            assembly: None,
            logic: None,
            state: None,
            parts: None,
            stateless: Some("the server has no component definitions".to_owned()),
            weights: Weights::default(),
            bins: Vec::new(),
            packs: Vec::new(),
            rope_links: plan.links.iter().filter(|l| l.kind == sw_core::cut::LINK_ROPE).map(|l| [l.from, l.to]).collect(),
            body_masses: vec![0.0; plan.bodies.len()],
            body_boxes: vec![None; plan.bodies.len()],
            lights: 0,
            monitors: 0,
            shapes: Shapes::default(),
            state_places: None,
        };
        if let Some(catalog) = catalog {
            for component in plan.bodies.iter().flat_map(|b| &b.components) {
                match catalog.get(&component.definition).map_or(0, |d| d.class) {
                    10 | 11 => definition.lights += 1,
                    43 => definition.monitors += 1,
                    _ => {}
                }
            }
            // With the definitions at hand the parts that have an element
            // of their own in the motion event are known by their class,
            // whatever they are called.
            let wheels = plan.bodies.iter().flat_map(|b| &b.components);
            definition.moving_parts = wheels.filter(|c| catalog.get(&c.definition).is_ok_and(|d| d.class == MOVING_PART_CLASS)).count();
            definition.physics_records = PhysicsRecord::of_plan(&plan, catalog);
            definition.packs = packs_of(&plan, catalog);
            if !definition.packs.is_empty() {
                definition.bins = pack(&sw_core::mods::write_list(&definition.packs));
            }
            // What does not need the others: the logic, the state's layout,
            // and the weighing with what follows from it alone (the hull,
            // the joints' pairs). Each is made of the document and the
            // component definitions only; with threads to spare
            // (`sw_core::par`) they are made side by side, each thread with
            // a copy of the definitions, the layout's and the weighing's
            // bodies side by side as well, and come out as one after the
            // other. What joins them follows in the order it always had.
            let identity = plan.bodies.iter().all(|b| b.local_transform == sw_core::blueprint::IDENTITY);
            // The three read the same bodies' hulls: the generator runs once
            // for each body, for whichever asks first (`sw_core::state::HullRuns`).
            catalog.share_hull_runs();
            let weigh = |catalog: &mut Catalog| {
                let (weighed, took) = timed(|| sw_core::mass::weigh_kept(&plan, catalog));
                let mut hull = None;
                let mut pairs = None;
                let mut pieces = None;
                if let (Ok(weighed), true) = (&weighed, identity) {
                    // The hull, beside the joints' pairs and the pieces they
                    // make with their hulls (what of the assembly needs
                    // nothing of the logic: made while it is read).
                    // What the hull takes of each body, made once for its
                    // hull and its pieces'.
                    let (parts, parts_took) = timed(|| Hull::parts(weighed));
                    let (made, (paired, cut)) = sw_core::par::join(
                        || {
                            let (hull, took) = timed(|| Hull::of_parts(weighed, &parts).map(Arc::new));
                            (hull, took + parts_took)
                        },
                        || {
                            let (paired, took) = timed(|| sw_core::joint::pairs(&plan, catalog));
                            let cut = timed(|| sw_core::joint::Assembly::pieces_of(&plan, catalog, weighed, Some(&parts), &paired, plan.is_static));
                            ((paired, took), cut)
                        },
                    );
                    (hull, pairs, pieces) = (Some(made), Some(paired), Some(cut));
                }
                (weighed, took, hull, pairs, pieces)
            };
            // The logic first to a helper: it is most often the longest.
            let (mut for_logic, mut for_layout) = (catalog.clone(), catalog.clone());
            let ((logic, logic_took), (((layout, layout_took), (packed, packing_took)), (weighed, weigh_took, hull, pairs, pieces))) = sw_core::par::join(
                || timed(|| Logic::of(&plan, &mut for_logic)),
                || {
                    sw_core::par::join(
                        || {
                            let layout = timed(|| sw_core::state::Layout::of_kept(text, &plan, &gone, &mut for_layout));
                            // What clients are sent of it, made of the text
                            // alone, after the layout, which is seldom the
                            // longest.
                            (layout, timed(|| (pack(text.as_bytes()), client_document(text), far_document_packed(text))))
                        },
                        || weigh(catalog),
                    )
                },
            );
            catalog.end_hull_runs();
            stages.0.push(("packing", packing_took));
            let (packed, client_packed, far_packed) = packed;
            definition.packed = Arc::new(packed);
            definition.client_packed = client_packed.map(Arc::new);
            definition.far_packed = far_packed.map(Arc::new);
            // Kept for a vehicle without parts too: every component of
            // every vehicle takes damage (`sw_core::damage`), which the
            // logic holds.
            stages.0.push(("logic", logic_took));
            definition.logic = Some(logic);
            stages.0.push(("state layout", layout_took));
            match layout {
                Ok(layout) => {
                    // The fluids take the hull's compartments from it.
                    if let Some(logic) = definition.logic.as_mut() {
                        logic.fit_state(&layout);
                    }
                    (definition.state, definition.stateless) = (Some(layout), None)
                }
                Err(reason) => definition.stateless = Some(reason),
            }
            if let Some(state) = &definition.state {
                definition.state_places = Some(stages.time("state layout", || StatePlaces::of(state, definition.logic.as_ref())));
            }
            stages.0.push(("weighing", weigh_took));
            match weighed {
                Ok(weighed) => {
                    definition.centres = weighed.iter().map(|m| m.centre).collect();
                    definition.body_masses = weighed.iter().map(|m| m.mass).collect();
                    definition.body_boxes = weighed.iter().map(|m| voxel_box(m.solid.iter().map(|s| s.position).chain(m.reserved.iter().copied()))).collect();
                    if let Some(logic) = definition.logic.as_mut() {
                        logic.set_centres(&definition.centres);
                    }
                    definition.mass = weighed.iter().map(|m| m.mass).sum();
                    let extra: f64 = definition.logic.as_ref().map_or_else(Vec::new, extra_masses).iter().map(|e| e.1).sum();
                    let skip = usize::from(plan.is_static);
                    definition.total_mass = weighed.iter().skip(skip).map(|m| m.mass).sum::<f32>() + extra as f32;
                    definition.unweighed = None;
                    // The bodies are simulated as one, in the vehicle's
                    // grid; a vehicle whose bodies have places of their own
                    // is left where it is put.
                    if let (Some((hull, hull_took)), Some((pairs, pairs_took)), Some((pieces, pieces_took))) = (hull, pairs, pieces) {
                        stages.0.push(("hull", hull_took));
                        definition.hull = hull;
                        // Bodies joined by joints move each on their own.
                        stages.0.push(("joints", pairs_took));
                        // The bodies components own are extra masses of
                        // the mass-ratio rule (`sub_1403CFBC0`, vt+776):
                        // wheels' balls and rotors' blades.
                        let extras = definition.logic.as_ref().map_or_else(Vec::new, extra_masses);
                        if let Some(hull) = definition.hull.as_ref() {
                            // (`Assembly::of_with`, its first part made above.)
                            stages.0.push(("assembly's pieces", pieces_took));
                            definition.assembly = stages.time("assembly", || pieces.and_then(|p| p.finish(&plan, catalog, &pairs, &extras)).map(Arc::new));
                            let (body, weights) = match &definition.assembly {
                                Some(assembly) => (None, assembly.extras.clone()),
                                None => {
                                    // All one piece: the rule over it and
                                    // its extras; a static one is left out.
                                    let raw = Some(hull.mass).filter(|_| !plan.is_static);
                                    let (bodies, extras) = sw_core::joint::mass_ratio(&[raw], &extras.iter().map(|e| e.1).collect::<Vec<_>>());
                                    (raw.map(|_| bodies[0]).filter(|(m, g)| (*m - hull.mass).abs() > 1e-9 || *g != 1.0), extras)
                                }
                            };
                            definition.weights.body = body;
                            let discs = definition.logic.as_ref().map_or(0, |l| l.moving().discs.len());
                            definition.weights.discs = weights[..discs.min(weights.len())].to_vec();
                            let mut each = weights.get(discs..).unwrap_or(&[]).iter();
                            if let Some(l) = definition.logic.as_ref() {
                                definition.weights.blades = l.drive().rotors.iter().map(|r| each.next().copied().filter(|_| r.blades.is_some())).collect();
                                definition.weights.propeller_blades = l.drive().propellers.iter().map(|p| each.next().copied().filter(|_| p.blades.is_some())).collect();
                                definition.weights.skis = l.moving().skis.iter().map(|_| each.next().copied().unwrap_or((sw_core::drive::ski::MASS, 1.0))).collect();
                            }
                        }
                    }
                }
                Err(reason) => definition.unweighed = Some(reason),
            }
            if let Some(hull) = definition.hull.clone() {
                let assembly = definition.assembly.clone();
                definition.shapes = stages.time("shapes", || Shapes::of(&hull, assembly.as_deref(), definition.logic.as_ref()));
            }
        }
        definition
    }

    /// The document as `s2c_set_vehicle_data` carries it.
    pub fn packed(&self) -> &[u8] {
        &self.packed
    }

    /// The same, for a save to keep: vehicles made of one definition share it.
    pub fn document(&self) -> Arc<Vec<u8>> {
        self.packed.clone()
    }

    /// The same definition for many vehicles to be made of: a copy costs
    /// little, and the logic and the state are made as one is loaded.
    pub fn shared(mut self) -> Definition {
        let (logic, state, places) = (self.logic.take(), self.state.take(), self.state_places.take());
        if logic.is_some() || state.is_some() {
            self.parts = Some(Arc::new(Parts(std::sync::Mutex::new((logic, state, places)))));
        }
        self
    }
}

/// Set in [`Vehicle::payer`] of a vehicle that no player answers for.
pub const NOBODYS: u64 = 1 << 63;

/// What a vehicle's logic and state are made of again, as they were when it
/// was spawned: its document, and what is put in by hand.
#[derive(Debug, Clone)]
pub struct AsBuilt {
    vehicle: u32,
    owner: u64,
    packed: Arc<Vec<u8>>,
    is_static: bool,
    centres: Vec<[f32; 3]>,
    signs: sw_core::drive::Signs,
}

/// What comes of it.
#[derive(Debug)]
pub struct Made {
    logic: Logic,
    state: Option<VehicleState>,
}

impl AsBuilt {
    pub fn of(vehicle: &Vehicle, signs: sw_core::drive::Signs) -> AsBuilt {
        let definition = &vehicle.definition;
        AsBuilt { vehicle: vehicle.id, owner: vehicle.owner, packed: definition.document(), is_static: definition.is_static, centres: definition.centres.clone(), signs }
    }

    /// Those of one spawn, whose scripts share the time they may take to
    /// load as they did then; none for one whose document does not read.
    pub fn make_all(vehicles: &[AsBuilt], catalog: Option<&mut Catalog>) -> Vec<(u32, Option<Made>)> {
        let Some(catalog) = catalog else { return vehicles.iter().map(|one| (one.vehicle, None)).collect() };
        // The mods' parts it has are there as long as it has them.
        catalog.see_all();
        catalog.begin_document();
        let mut make = |one: &AsBuilt| {
            catalog.read_for(one.owner);
            sw_core::caught::catch(|| one.make(catalog)).ok().flatten()
        };
        let made = vehicles.iter().map(|one| (one.vehicle, make(one))).collect();
        catalog.read_for(0);
        catalog.end_document();
        made
    }

    fn make(&self, catalog: &mut Catalog) -> Option<Made> {
        let text = String::from_utf8(sw_proto::pack::unpack_own(&self.packed)?).ok()?;
        let mut plan = Blueprint::parse(&text).ok()?;
        plan.is_static |= self.is_static;
        let mut gone = left_out(&mut plan, catalog);
        if gone.iter().flatten().any(|out| *out) {
            plan.leave_out(&gone);
        } else {
            gone.clear();
        }
        let mut logic = Logic::of(&plan, catalog);
        let layout = sw_core::state::Layout::of_kept(&text, &plan, &gone, catalog).ok();
        if let Some(layout) = &layout {
            logic.fit_state(layout);
        }
        logic.set_centres(&self.centres);
        logic.drive_mut().set_signs(self.signs);
        if sw_core::drive::power::FREE_POWER.load(std::sync::atomic::Ordering::Relaxed) {
            logic.set_infinite_batteries(true);
        }
        let state = layout.map(|layout| VehicleState::new(layout, Some(&logic)));
        Some(Made { logic, state })
    }
}

/// How many bodies the document of a recorded message 12 has; `None` for
/// one that cannot be read.
pub fn bodies_in(packed: &[u8]) -> Option<usize> {
    let text = sw_proto::pack::unpack(packed)?;
    let named = |rest: &[u8]| rest.get(5).is_some_and(|c| matches!(c, b' ' | b'>' | b'/' | b'\t' | b'\r' | b'\n'));
    Some(text.windows(6).filter(|w| w.starts_with(b"<body") && named(w)).count()).filter(|n| *n > 0)
}

/// Whether a document has a keep-active block (`sub_1403D3B80`: a
/// component whose class's vt+352 answers - only class 46, `metadata` -
/// and whose definition's `metadata_component_type` (def+11448) is 0;
/// the map icon is 1). Without the game's definitions the stock block is
/// known by its file's name (UNVERIFIED for a mod's block of that class).
fn keeps_active(plan: &Blueprint, mut catalog: Option<&mut Catalog>) -> bool {
    plan.bodies.iter().flat_map(|b| &b.components).any(|c| match catalog.as_deref_mut() {
        Some(catalog) => catalog.get(&c.definition).is_ok_and(|d| d.class == METADATA_CLASS && d.metadata_component_type == 0),
        None => &*c.definition == "no_sleep",
    })
}

/// The packs of the mods' parts of a vehicle, each once, which clients are
/// given with its data (`sub_140653720`).
fn packs_of(plan: &Blueprint, catalog: &mut Catalog) -> Vec<Arc<sw_core::mods::Pack>> {
    let mut packs: Vec<Arc<sw_core::mods::Pack>> = Vec::new();
    let mut seen = sw_core::hash::HashSet::default();
    for component in plan.bodies.iter().flat_map(|b| &b.components) {
        let Some(pack) = catalog.get(&component.definition).ok().and_then(|d| d.pack.clone()) else { continue };
        if seen.insert(Arc::as_ptr(&pack)) {
            packs.push(pack);
        }
    }
    packs
}

/// The class of the metadata blocks: the map icon and the keep-active
/// block (`no_sleep`).
const METADATA_CLASS: u32 = 46;

/// How many threads may read vehicles at once, those that read them
/// included ([`Definition::cut`]: the vehicles a spawn is cut into side by
/// side, the independent stages of each and their bodies; one budget for
/// all the spawns being read, `sw_core::par`); 0, the default, is
/// `SW_READ_THREADS` when that is set, else one fewer than the machine has
/// cores (one is left to the tick), at most 8. Set from the server's
/// options; 1 reads everything on one thread.
pub static READ_THREADS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// [`READ_THREADS`] as it is now, given to `sw_core::par`'s budget.
pub(crate) fn read_threads() -> usize {
    let n = match READ_THREADS.load(std::sync::atomic::Ordering::Relaxed) {
        0 => {
            static DEFAULT: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
            *DEFAULT.get_or_init(|| {
                std::env::var("SW_READ_THREADS").ok().and_then(|v| v.parse().ok()).filter(|n| *n >= 1).unwrap_or_else(|| {
                    std::thread::available_parallelism().map_or(1, |n| n.get().saturating_sub(1)).clamp(1, 8)
                })
            })
        }
        n => n,
    };
    sw_core::par::set_limit(n);
    n
}

/// `work`'s value and how long it took.
fn timed<T>(work: impl FnOnce() -> T) -> (T, std::time::Duration) {
    let started = std::time::Instant::now();
    let done = work();
    (done, started.elapsed())
}

/// How long each stage of reading a vehicle took, in the order they ran.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Stages(pub Vec<(&'static str, std::time::Duration)>);

impl Stages {
    /// Runs `work` and writes down how long it took as `name`.
    pub fn time<T>(&mut self, name: &'static str, work: impl FnOnce() -> T) -> T {
        let started = std::time::Instant::now();
        let done = work();
        self.0.push((name, started.elapsed()));
        done
    }

    /// All of it.
    pub fn total(&self) -> std::time::Duration {
        self.0.iter().map(|(_, d)| *d).sum()
    }

    /// The slowest `n` stages, as `name 12 ms, ...`.
    pub fn slowest(&self, n: usize) -> String {
        let mut by = self.0.clone();
        by.sort_by(|a, b| b.1.cmp(&a.1));
        by.iter().take(n).map(|(name, d)| format!("{name} {} ms", d.as_millis())).collect::<Vec<_>>().join(", ")
    }

    /// Adds what `other` took to the stages of the same name, and those
    /// it has that these have not.
    pub fn merge(&mut self, other: &Stages) {
        for (name, took) in &other.0 {
            match self.0.iter_mut().find(|(n, _)| n == name) {
                Some((_, sum)) => *sum += *took,
                None => self.0.push((name, *took)),
            }
        }
    }

    /// Every stage, as `name 12.3 ms, ...`.
    pub fn all(&self) -> String {
        self.0.iter().map(|(name, d)| format!("{name} {:.1} ms", d.as_secs_f64() * 1000.0)).collect::<Vec<_>>().join(", ")
    }
}

/// A directory of vehicle files (`<name>.xml`) the server can spawn from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Library {
    dir: PathBuf,
}

impl Library {
    pub fn new(dir: impl Into<PathBuf>) -> Self {
        Library { dir: dir.into() }
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// The vehicle file of that name. Names are those of files in the
    /// directory without their extension, made of letters, digits, `_` and
    /// `-` only: a name is typed by a player and must not lead elsewhere.
    /// The vehicles the original's spawn makes of it ([`Definition::cut`]).
    pub fn load(&self, name: &str, catalog: Option<&mut Catalog>) -> Result<Vec<Definition>, String> {
        let plain = !name.is_empty()
            && name.len() <= 64
            && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-');
        if !plain {
            return Err(format!("{name:?} is not a vehicle name (letters, digits, _ and - only)"));
        }
        let path = self.dir.join(format!("{name}.xml"));
        let text = std::fs::read_to_string(&path).map_err(|e| match e.kind() {
            std::io::ErrorKind::NotFound => format!("there is no vehicle {name:?}"),
            _ => format!("{}: {e}", path.display()),
        })?;
        Definition::cut(&text, catalog).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// The names that can be spawned, in order.
    pub fn names(&self) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(&self.dir)
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|entry| {
                let path = entry.path();
                let is_xml = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("xml"));
                path.file_stem().and_then(|s| s.to_str()).filter(|_| is_xml).map(str::to_owned)
            })
            .collect();
        names.sort();
        names
    }
}

/// A vehicle the server has put into the world.
#[derive(Debug, Clone, PartialEq)]
pub struct Vehicle {
    pub id: u32,
    /// What one spawn made is a group: the vehicles a document is cut
    /// into ([`Definition::cut`]) share it.
    pub group_id: u32,
    /// The account of the player who spawned it; 0 when nobody did, or a
    /// save from before it was kept has it.
    pub owner: u64,
    /// The original's one-time `is_first_spawn` (vehicle record+212):
    /// the loader samples ambient temperature only while this is set.
    /// It is cleared when the vehicle is first taken into physics.
    pub first_spawn: bool,
    /// Where it was put. Nothing moves it afterwards on the server.
    pub transform: Transform,
    pub definition: Definition,
    /// The name it was spawned by, for the log.
    pub name: String,
    /// The custom tooltip carried by add_vehicle and event 149.
    pub custom_tooltip: Vec<u8>,
    /// For seeing what a client makes of a vehicle the server moves
    /// (`--move-spawned`): the vehicle flies a circle around this point.
    pub circles: Option<[f64; 3]>,
    /// For a vehicle a player spawned from a workbench.
    pub workbench: Option<FromWorkbench>,
    /// Its buttons, links and lamps, as they are now.
    pub logic: Option<Logic>,
    /// Its state as clients keep it, when that is known.
    pub state: Option<VehicleState>,
    /// Where each of its bodies is in the world - the place of its centre
    /// of mass, and how it is turned - when they move each on their own
    /// (`Definition::assembly`); empty when they are where the vehicle's
    /// transform puts them.
    pub poses: Vec<([f64; 3], [f32; 4])>,
    /// What the streamer keeps with it: the distance it was loaded at, the
    /// state it was let go in (`crate::streamer`).
    pub streamed: crate::streamer::Kept,
    /// What the vehicle record keeps beside its place, as addons set it
    /// (`vehicle_spawn.md` 2: `V+208 on_map`, `+214 is_editable`, `+215
    /// is_invulnerable`, `+216 is_mission`, `+288 addon_tags`).
    pub record: Record,
    /// Whom message 18 told of it, and when ([`crate::motion`]).
    pub told: crate::motion::Records,
    /// Where the bodies and parts were after the last step that moved
    /// them, for message 18; `None` until the physics has worked it out
    /// (it is then worked out from where the vehicle is put).
    pub last_poses: Option<crate::motion::Poses>,
}

/// The lowest and highest voxel of a body's grid, `None` without any.
pub fn voxel_box(cells: impl Iterator<Item = [i32; 3]>) -> Option<([i32; 3], [i32; 3])> {
    let (mut lo, mut hi) = ([i32::MAX; 3], [i32::MIN; 3]);
    for c in cells {
        for k in 0..3 {
            lo[k] = lo[k].min(c[k]);
            hi[k] = hi[k].max(c[k]);
        }
    }
    (lo[0] <= hi[0]).then_some((lo, hi))
}

impl Definition {
    /// The vehicle's voxel box over its bodies (`sub_1403D00B0`): from
    /// `+-DBL_MAX`, each body's lowest and highest voxel taken in with
    /// `fmin` / `fmax` - an empty grid's as 0, 0, 0 (the original's: its
    /// search leaves them so). Min x, y, z, max x, y, z, in voxels.
    pub fn voxel_bounds(&self) -> [f64; 6] {
        let mut b = [f64::MAX, f64::MAX, f64::MAX, -f64::MAX, -f64::MAX, -f64::MAX];
        for body in 0..self.bodies.len() {
            let (lo, hi) = self.body_boxes.get(body).copied().flatten().unwrap_or(([0; 3], [0; 3]));
            for k in 0..3 {
                b[k] = b[k].min(f64::from(lo[k] as f32));
                b[3 + k] = b[3 + k].max(f64::from(hi[k] as f32));
            }
        }
        b
    }
}

/// The flags and tags of a vehicle record (`V`, ctor `sub_140454CF0`) that
/// addons spawn and set: a vehicle a player spawns is on the map, editable,
/// not invulnerable, no mission's, without tags.
#[derive(Debug, Clone, PartialEq)]
pub struct Record {
    /// `V+208 on_map`.
    pub on_map: bool,
    /// `V+209 player_created`: 1 when made, 0 for the vehicle of an
    /// addon's component (`sub_1405F84D0`, `sub_14052C080`) and for a
    /// tile's own (`sub_1404D0840`), which "clear all vehicles" and
    /// `server.cleanVehicles` leave.
    pub player_created: bool,
    /// `V+214 is_editable`.
    pub editable: bool,
    /// `V+215 is_invulnerable`.
    pub invulnerable: bool,
    /// `V+216 is_mission`: spawned by an addon's component.
    pub mission: bool,
    /// `V+211 is_render_vehicle`: off for a tile's vehicle whose edit area
    /// says `is_invisible_vehicle` (the beds: the tile has the picture).
    pub render: bool,
    /// `V+288 addon_tags`, the component's tags as written.
    pub tags_full: String,
    /// `V+232`: the bounds of the addon component it was spawned of (min
    /// x, y, z, max x, y, z); 0 for every other.
    pub bounds: [f64; 6],
    /// The addon transponder of `server.setVehicleTransponder`
    /// (`sub_1405AB9B0`, the `V+328` record with body `-1`): whether there
    /// is one, and whether it sends.
    pub transponder: Option<bool>,
}

impl Default for Record {
    fn default() -> Record {
        Record { on_map: true, player_created: true, editable: true, invulnerable: false, mission: false, render: true, tags_full: String::new(), bounds: [0.0; 6], transponder: None }
    }
}

impl Record {
    /// The `map_code` of `add_vehicle` (`sub_1404DFCE0`): 0 off the map,
    /// else 1 + is_mission.
    pub fn map_code(&self) -> u32 {
        if self.on_map { 1 + u32::from(self.mission) } else { 0 }
    }
}

/// A vehicle's state block: what a client starts its own copy of the
/// vehicle from. A client is given the block as it was at the spawn with
/// the vehicle's data and the difference to how it is now when it asks for
/// the state (`reference/notes/vehicle_spawn.md`, 6.2).
///
/// After that a client works the vehicle out for itself, every tick, with
/// the game's own code - logic, electricity, fluids, engines, scripts -
/// and is sent what players do to it (presses, keys of a seat) as events
/// (`reference/notes/client_simulation.md`). The original still sends the
/// whole state now and then, a vehicle every few seconds, as a correction
/// ([`crate::sparse::Scheduler`]); every such sending puts the client's
/// whole copy back to the server's block.
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleState {
    /// As it is now.
    block: Vec<u8>,
    /// Where each part of the vehicle's logic has its state in the block:
    /// place and length.
    places: Vec<(usize, usize)>,
    /// What each peer knows of the state: the original's known-vehicle
    /// record (`P+328`, `vehicle_spawn.md` 3.4, 6.3).
    told: Vec<Known>,
    /// The tick the scheduler last told it in (`S+56`); 0 until then.
    pub last_told: u32,
    /// Where each torque island's speed is in the block, in the islands'
    /// order.
    islands: Vec<usize>,
    /// Where the item of each holder of equipment is in the block, by
    /// the body and a cell of the holder
    /// (`sw_core::state::Layout::holder_at`).
    holders: sw_core::hash::HashMap<(u32, [i32; 3]), usize>,
    /// Where each component's `damage` is in the block: body, component,
    /// place (`sw_core::logic::Logic::write_damage`).
    damage: Vec<(u32, u32, usize)>,
    /// What the scripts of mods' parts keep, part by part: where the
    /// empty lists of each are in the block, and its lists
    /// (`sw_core::logic::lua_part::LuaPart::write_kept`).
    lists: Vec<(usize, Vec<u8>)>,
    /// [`StatePlaces::layout`].
    layout: u32,
}

/// Bytes of a part's three lists when they are empty.
const EMPTY_LISTS: usize = 6;

/// A vehicle's state as a save keeps it: what the original's
/// `<id>_state.xml` has with flag 4 (`sub_140429D70`, written by
/// `sub_140425E60`) - every tank and compartment with its temperature, the
/// charges, the components' own fields and damage, the scripts' kept
/// values - as the block has it. Not in it, there nor here: fires on the
/// bodies, holes, a script's own variables.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct KeptState {
    /// Which layout it is of ([`StatePlaces::layout`]).
    pub layout: u32,
    pub block: Vec<u8>,
    /// What the scripts of mods' parts keep, part by part.
    pub lists: Vec<Vec<u8>>,
}

/// A peer's record of a vehicle (32 bytes in the original): made empty
/// with `add_vehicle` (`sub_1404E45B0`); the block it was last given
/// (`+8`), set by the vehicle's data (message 12, `sub_140600E10`
/// 0x14060165B), by the answer to request 41 and by every run of the
/// scheduler that tells the vehicle; and whether it asked for the state
/// (`+24`, set by request 41 only), which the scheduler tells to.
#[derive(Debug, Clone, PartialEq)]
struct Known {
    peer: u16,
    baseline: Vec<u8>,
    asked: bool,
}

/// Where a vehicle's state has what the server writes and reads of it
/// ([`VehicleState`]'s fields of these names): made as the vehicle is read,
/// so that the tick that spawns it does not look for them.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct StatePlaces {
    places: Vec<(usize, usize)>,
    islands: Vec<usize>,
    holders: sw_core::hash::HashMap<(u32, [i32; 3]), usize>,
    damage: Vec<(u32, u32, usize)>,
    /// A sum over every place and length of the layout: a kept state of
    /// another one is not read.
    layout: u32,
}

impl StatePlaces {
    fn of(layout: &sw_core::state::Layout, logic: Option<&Logic>) -> StatePlaces {
        let places = logic.map_or_else(Vec::new, |logic| {
            let place = |p: &sw_core::logic::Part| {
                layout.part(p.body, p.component).map_or((usize::MAX, 0), |i| (layout.components[i].at, layout.components[i].len))
            };
            logic.parts().iter().map(place).collect()
        });
        // The torque islands, then the modular engines' groups, a steam
        // engine's networks of coal and of pistons and the solid rockets',
        // in the block's order (the last three written only when they are
        // as many as the logic has).
        use sw_core::state::Network;
        let islands: Vec<usize> = layout.islands.iter().filter(|i| matches!(i.kind, Network::Torque | Network::Engine | Network::Manifold | Network::Coal | Network::Piston | Network::Rocket)).map(|i| i.at).collect();
        let holders = layout.holders().clone();
        let damage: Vec<(u32, u32, usize)> =
            layout.components.iter().enumerate().filter_map(|(i, p)| Some((p.body, p.component, layout.field(i, "damage")?.0))).collect();
        let mut sum = 0x811C_9DC5u32;
        let mut add = |v: usize| sum = (sum ^ v as u32).wrapping_mul(0x0100_0193).rotate_left(5);
        add(layout.block.len());
        layout.components.iter().for_each(|c| [c.class as usize, c.at, c.len].into_iter().for_each(&mut add));
        layout.islands.iter().for_each(|i| add(i.at));
        layout.compartments.iter().for_each(|c| add(c.at));
        StatePlaces { places, islands, holders, damage, layout: sum }
    }
}

impl VehicleState {
    /// The current client-visible state block, for differential tests.
    #[cfg(test)]
    pub(crate) fn bytes(&self) -> &[u8] {
        &self.block
    }

    /// The state of a vehicle just spawned, with what its logic starts as.
    pub fn new(layout: sw_core::state::Layout, logic: Option<&Logic>) -> VehicleState {
        VehicleState::with(layout, None, logic)
    }

    /// The same, `places` made before of the same layout and logic.
    pub fn with(layout: sw_core::state::Layout, places: Option<StatePlaces>, logic: Option<&Logic>) -> VehicleState {
        let StatePlaces { places, islands, holders, damage, layout: sum } = places.unwrap_or_else(|| StatePlaces::of(&layout, logic));
        let lists = layout.components.iter().filter(|p| p.class == sw_core::state::CLASS_LUA).map(|p| (p.at + p.len - EMPTY_LISTS, vec![0; EMPTY_LISTS])).collect();
        let mut block = layout.block;
        if let Some(logic) = logic {
            logic.write_state(&places, &mut block);
            logic.write_islands(&islands, &mut block);
            logic.write_damage(&damage, &mut block);
        }
        VehicleState { block, places, told: Vec::new(), last_told: 0, islands, holders, damage, lists, layout: sum }
    }

    /// The block with what the scripts keep put in: what clients are told.
    fn now(&self) -> Cow<'_, [u8]> {
        if self.lists.iter().all(|(_, list)| list.len() == EMPTY_LISTS) {
            return Cow::Borrowed(&self.block);
        }
        let mut all = Vec::with_capacity(self.block.len() + self.lists.iter().map(|(_, list)| list.len()).sum::<usize>());
        let mut from = 0;
        for (at, list) in &self.lists {
            all.extend(&self.block[from..*at]);
            all.extend(list);
            from = at + EMPTY_LISTS;
        }
        all.extend(&self.block[from..]);
        Cow::Owned(all)
    }

    /// A state of `len` zero bytes: for the tests of [`crate::sparse`].
    #[cfg(test)]
    pub(crate) fn for_tests(len: usize) -> VehicleState {
        let block = vec![0u8; len];
        VehicleState { block, places: Vec::new(), told: Vec::new(), last_told: 0, islands: Vec::new(), holders: Default::default(), damage: Vec::new(), lists: Vec::new(), layout: 0 }
    }

    /// `peer` asked for the state and was given the block as it is.
    #[cfg(test)]
    pub(crate) fn given(&mut self, peer: u16) {
        let baseline = self.block.clone();
        self.told.retain(|k| k.peer != peer);
        self.told.push(Known { peer, baseline, asked: true });
    }

    /// Which bytes of the block the server writes with `logic`
    /// ([`Vehicle::write_state`]): those it changes in a block of all
    /// zeros or in one of all ones.
    #[cfg(test)]
    pub(crate) fn written_by(&self, logic: &Logic) -> Vec<bool> {
        let mut written = vec![false; self.block.len()];
        for fill in [0u8, 0xFF] {
            let mut block = vec![fill; self.block.len()];
            logic.write_state(&self.places, &mut block);
            logic.write_islands(&self.islands, &mut block);
            logic.write_damage(&self.damage, &mut block);
            for (w, b) in written.iter_mut().zip(&block) {
                *w |= *b != fill;
            }
        }
        written
    }

    /// The peer's record, made as `add_vehicle` makes it when there is
    /// none: this server tells every vehicle to every peer in the game.
    fn known(&mut self, peer: u16) -> &mut Known {
        let at = match self.told.iter().position(|k| k.peer == peer) {
            Some(at) => at,
            None => {
                self.told.push(Known { peer, baseline: Vec::new(), asked: false });
                self.told.len() - 1
            }
        };
        &mut self.told[at]
    }

    /// The peer is given the block as it is with the vehicle's data
    /// (message 12): its record holds it from now on, and whether it asked
    /// for the state stays as it was (`sub_140600E10`).
    pub fn give(&mut self, peer: u16) -> Vec<u8> {
        let block = self.now().into_owned();
        self.known(peer).baseline.clone_from(&block);
        block
    }

    /// The answer to request 41 (0x14069B298): the change from the
    /// block the peer was last given to the block as it is - none at all
    /// when it was given none - which it is told from now on, and the
    /// scheduler tells it the vehicle from now on.
    pub fn ask(&mut self, peer: u16) -> Vec<u8> {
        let block = self.now().into_owned();
        let known = self.known(peer);
        let delta = sw_proto::delta::make(&known.baseline, &block);
        known.baseline = block;
        known.asked = true;
        delta
    }

    /// The peer has left: its records go with it (`sub_1401723C0`).
    pub fn forget(&mut self, peer: u16) {
        self.told.retain(|k| k.peer != peer);
    }

    pub(crate) fn block_mut(&mut self) -> &mut [u8] {
        &mut self.block
    }

    /// The block as the server has it now.
    pub fn block(&self) -> &[u8] {
        &self.block
    }

    /// Length of the block: what a client reads back into the vehicle
    /// with each block it is told.
    pub fn block_len(&self) -> usize {
        self.block.len()
    }

    /// Whether `peer` asked for the state and was last told something other
    /// than the block as it is now.
    pub fn differs_for(&self, peer: u16) -> bool {
        let now = self.now();
        self.told.iter().any(|k| k.peer == peer && k.asked && k.baseline[..] != now[..])
    }

    /// The change that brings `peer` from the block it was last told to
    /// the block as it is, which it is told from now on (`sub_14014E6E0`
    /// over the whole block; `00 len` when nothing changed). `None` when
    /// it has not asked for the state.
    pub fn change_for(&mut self, peer: u16) -> Option<Vec<u8>> {
        let at = self.told.iter().position(|k| k.peer == peer && k.asked)?;
        let now = self.now();
        let delta = sw_proto::delta::make(&self.told[at].baseline, &now);
        if self.lists.is_empty() {
            self.told[at].baseline.clone_from(&self.block);
        } else {
            self.told[at].baseline = now.into_owned();
        }
        Some(delta)
    }

    /// The item in the holder of equipment that has a voxel in the cell
    /// `voxel` of the body `body`.
    pub fn held(&self, body: u32, voxel: [i32; 3]) -> Option<Item> {
        Item::read(&self.block[*self.holders.get(&(body, voxel))?..])
    }

    /// A player used a holder with `carried` in hand (event 32
    /// `use_vehicle_inventory`, which every client applies to its own
    /// copy itself: `sw_core::item::used`). The server's block follows;
    /// what each client was last told does not, as on the original, so
    /// the next change carries it too. What the holder has now, or `None`
    /// when nothing changed or there is no holder there.
    pub fn use_holder(&mut self, body: u32, voxel: [i32; 3], carried: Item) -> Option<Item> {
        let at = *self.holders.get(&(body, voxel))?;
        let now = sw_core::item::used(Item::read(&self.block[at..])?, carried)?;
        self.block[at..at + sw_core::item::ITEM_LEN].copy_from_slice(&now.bytes());
        Some(now)
    }

    /// What every holder of equipment has, for keeping between runs: by
    /// the body and one cell of the holder (the lowest), in that order.
    pub fn holders_held(&self) -> Vec<(u32, [i32; 3], Item)> {
        let mut first: std::collections::BTreeMap<usize, (u32, [i32; 3])> = std::collections::BTreeMap::new();
        for (&(body, cell), &at) in &self.holders {
            let entry = first.entry(at).or_insert((body, cell));
            *entry = (*entry).min((body, cell));
        }
        let mut held: Vec<(u32, [i32; 3], Item)> =
            first.into_iter().filter_map(|(at, (body, cell))| Some((body, cell, Item::read(self.block.get(at..)?)?))).collect();
        held.sort_by_key(|(body, cell, _)| (*body, *cell));
        held
    }

    /// Puts an item into a holder as it was kept: clients are given it with
    /// the state, as they are given what players put in since the spawn.
    /// Whether there is a holder there.
    pub fn set_held(&mut self, body: u32, voxel: [i32; 3], item: Item) -> bool {
        let Some(&at) = self.holders.get(&(body, voxel)) else { return false };
        if self.block.len() < at + sw_core::item::ITEM_LEN {
            return false;
        }
        self.block[at..at + sw_core::item::ITEM_LEN].copy_from_slice(&item.bytes());
        true
    }

    pub fn len(&self) -> usize {
        self.block.len()
    }
}

/// What is kept of a vehicle that came from a workbench, to give it back
/// when a player takes it into the workbench again.
#[derive(Debug, Clone, PartialEq)]
pub struct FromWorkbench {
    /// Where the workbench put the vehicle: where it goes when it is sent
    /// back to its workbench (`teleport_vehicle`).
    pub home: Transform,
    /// Where the player stood who spawned it: beside the workbench.
    pub stood: Option<[f64; 3]>,
    /// The workbench's zone, when the player had opened one before
    /// spawning. The vehicle is taken to stand in that workbench wherever
    /// it is: nothing moves it yet.
    pub zone_id: Option<u32>,
    /// The workbench area's name and the place the spawn named to find
    /// its tile by, as the spawn request has them (`str@176`, `raw24@208`):
    /// what the group keeps (`G+24`, `G+40`..`G+56`, `sub_1405FE700`) and
    /// `edit_vehicle` looks the workbench up by. Empty and zero for a
    /// vehicle saved before they were kept.
    pub area: Vec<u8>,
    pub place: [f64; 3],
    /// The vehicle as the client sent it (binary form, packed). The
    /// original gives an editor the vehicle in this same form
    /// (`sub_1405FD800`: written in binary with the definition and state
    /// flags, as a client writes it), so it goes back as it came. Every
    /// vehicle of a spawn has the same.
    pub packed: Arc<Vec<u8>>,
}

/// The test circle: 3 m wide, once round in 20 seconds.
const CIRCLE_RADIUS: f64 = 3.0;
const CIRCLE_TICKS: u32 = 1250;
/// How often the bodies of a moving vehicle are told to the clients. The
/// original gave "5 ticks from now" as the time by which the recorded
/// vehicles nearest the player would be where it said.
pub const MOTION_PERIOD_TICKS: u32 = 5;

impl Vehicle {
    /// A vehicle just spawned of `definition`, whose logic and state it
    /// takes over.
    pub(crate) fn new(id: u32, group_id: u32, name: &str, mut definition: Definition, transform: Transform) -> Vehicle {
        let logic = definition.logic.take();
        let places = definition.state_places.take();
        let state = definition.state.take().map(|layout| VehicleState::with(layout, places, logic.as_ref()));
        Vehicle {
            logic,
            state,
            id,
            group_id,
            owner: 0,
            first_spawn: true,
            transform,
            definition,
            name: name.to_owned(),
            custom_tooltip: Vec::new(),
            circles: None,
            workbench: None,
            poses: Vec::new(),
            streamed: Default::default(),
            record: Record::default(),
            told: Default::default(),
            last_poses: None,
        }
    }

    /// The logic and the state of a vehicle made of a shared definition
    /// ([`Definition::shared`]), copied for it as it is first needed: when
    /// the streamer loads it, or a save gives it back what it held.
    pub fn wake(&mut self, signs: sw_core::drive::Signs) {
        let Some(parts) = self.definition.parts.take() else { return };
        let (layout, places);
        // The last that is made of it takes it as it is: a copy runs every
        // script's text again.
        (self.logic, layout, places) = match Arc::try_unwrap(parts) {
            Ok(last) => last.0.into_inner().unwrap_or_default(),
            Err(parts) => parts.0.lock().map(|p| p.clone()).unwrap_or_default(),
        };
        if let Some(logic) = &mut self.logic {
            logic.drive_mut().set_signs(signs);
            if sw_core::drive::power::FREE_POWER.load(std::sync::atomic::Ordering::Relaxed) {
                logic.set_infinite_batteries(true);
            }
        }
        self.state = layout.map(|layout| VehicleState::with(layout, places, self.logic.as_ref()));
    }

    /// Who answers for what it takes of what the server has for all: its
    /// spawner's account, else its group.
    pub fn payer(&self) -> u64 {
        if self.owner != 0 { self.owner } else { NOBODYS | u64::from(self.group_id) }
    }

    /// It is no more. Its scripts are let go apart from the tick.
    pub fn gone(mut self) {
        if let Some(logic) = self.logic.take().filter(|logic| logic.has_scripts()) {
            sw_script::bin::drop_later(logic);
        }
    }

    /// As it was spawned, from now on ([`AsBuilt`]); as it is, when that
    /// could not be made.
    pub fn is_made(&mut self, made: Option<Made>) {
        (self.streamed.fresh, self.streamed.making, self.streamed.was_made) = (false, false, true);
        if let Some(Made { logic, state }) = made {
            if let Some(was) = self.logic.replace(logic).filter(|logic| logic.has_scripts()) {
                sw_script::bin::drop_later(was);
            }
            self.state = state;
            self.definition.parts = None;
        }
    }

    /// Whether [`Vehicle::wake`] would run scripts' texts: that is better
    /// done as for a vehicle to be as built.
    pub fn wakes_scripts(&self) -> bool {
        let scripted = |parts: &Parts| parts.0.lock().is_ok_and(|p| p.0.as_ref().is_some_and(|logic| logic.has_scripts()));
        self.definition.parts.as_ref().is_some_and(|parts| Arc::strong_count(parts) > 1 && scripted(parts))
    }

    /// Whether it is still only a record: nothing of it was ever used.
    pub fn asleep(&self) -> bool {
        self.definition.parts.is_some()
    }

    /// `add_vehicle`. `first` is for the announcement right after the spawn;
    /// somebody who joins later is told without it.
    pub fn added(&self, first: bool) -> Event {
        // The original tells where the first body's centre of mass is, as
        // it does for the body's motion: its `add_vehicle` for a starter
        // boat asked for at (-50.57, 27.95, -0.52) said (-50.57, 26.10,
        // -0.81), the place its first motion event then gave the hull
        // (recorded 2026-11-17).
        let (pos, rot) = self.pose(0);
        Event::AddVehicle(AddVehicle {
            transform: Transform { pos, rot },
            edit_grid_id: Vec::new(),
            custom_tooltip: self.custom_tooltip.clone(),
            edit_grid_pos: [0.0; 3],
            group_id: self.group_id,
            vehicle_id: self.id,
            // `0 if !on_map else 1 + is_mission` (`sub_1404DFCE0`): 1 for
            // what a player spawns.
            map_code: self.record.map_code(),
            is_static: self.definition.is_static,
            is_render_vehicle: self.record.render,
            is_first_spawn: first,
            is_editable: self.record.editable,
            is_invulnerable: self.record.invulnerable,
            structure: self.definition.structure,
        })
    }

    /// `add_map_vehicle`: what puts the vehicle on the players' maps, which
    /// are drawn from these and not from `add_vehicle`
    /// (`reference/notes/map_vehicles.md`), with the record's own name and
    /// its first author (v1.15.33 `sub_140538AF0`).
    pub fn on_map(&self) -> Event {
        let at = self.frame();
        Event::AddMapVehicle {
            vehicle_id: self.id,
            position: at.pos,
            rotation: at.rot,
            // `1 + (V.is_mission != 0)` (`map_vehicles.md` 1.1).
            code: 1 + u8::from(self.record.mission),
            // `V+214`, as `add_vehicle` (`map_vehicles.md` +65).
            is_editable: self.record.editable,
            map_name: self.map_name().as_bytes().to_vec(),
            author: self.definition.authors.first().map(|a| a.0.clone().into_bytes()).unwrap_or_default(),
        }
    }

    /// The record's name (`V+192`): a workbench spawn's is its map icon's
    /// custom name or empty (`sub_140654240` of v1.15.33), the only place
    /// that writes it: any other vehicle has none.
    pub fn map_name(&self) -> &str {
        self.workbench.as_ref().and(self.definition.icon_name.as_deref()).unwrap_or_default()
    }

    /// `update_map_vehicle`: where it is now, for the map.
    pub fn map_place(&self) -> Event {
        let at = self.frame();
        Event::UpdateMapVehicle {
            vehicle_id: self.id,
            position: at.pos.map(|v| v as f32),
            rotation: at.rot,
        }
    }

    /// Whether clients are sent this vehicle without its microcontrollers'
    /// Lua scripts (`--client-no-scripts`): they then hold whatever the
    /// server's state block says the scripts' outputs are.
    pub fn scripts_stripped(&self) -> bool {
        self.definition.client_packed.is_some()
    }

    /// Whether players far from it get another copy than the near ones
    /// (`--scripts-near`): without scripts, or without microprocessors.
    pub fn has_far_copy(&self) -> bool {
        self.definition.client_packed.is_some() || self.definition.far_packed.is_some()
    }

    /// The answer to `get_vehicle_data` with the state as the block has it
    /// now, which nobody is told by it.
    pub fn data(&self) -> SetVehicleData {
        SetVehicleData {
            vehicle_id: self.id,
            // See the module's description.
            is_first_spawn: true,
            // Not `V+209`: all a client's load does with it is to pay for
            // the first fill of the ammunition out of its own copy of the
            // money (`sub_14041CB20` of v1.15.33, with both flags). The
            // original never sends the two together: the server's load has
            // cleared `is_first_spawn` by then, and has paid.
            player_created: false,
            definition: self.definition.client_packed.as_ref().unwrap_or(&self.definition.packed).to_vec(),
            bins: self.definition.bins.clone(),
            state: self.state.as_ref().map_or_else(Vec::new, |s| s.now().into_owned()),
        }
    }

    /// The answer to `get_vehicle_data` for one client (`sub_140600E10`):
    /// the state as it is now (serialised anew, 0x140601605), which the
    /// client's record holds from then on (0x14060165B).
    pub fn data_for(&mut self, peer: u16) -> SetVehicleData {
        self.data_for_at(peer, None)
    }

    /// [`Vehicle::data_for`] for a peer who sees from `view`. With
    /// `--scripts-near` (not the original's) a vehicle that has Lua scripts
    /// goes with them only to a peer that near it, and without them to the
    /// others (`crate::sparse::reload_by_distance` swaps a copy that does
    /// not fit any more); with `--client-no-scripts`, without them to all.
    pub fn data_for_at(&mut self, peer: u16, view: Option<[f64; 3]>) -> SetVehicleData {
        self.write_state();
        let mut data = self.data();
        let has_scripts = self.has_far_copy();
        let near = crate::sparse::scripts_near();
        let full = if has_scripts && near > 0.0 {
            let at = crate::sparse::place(self);
            let full = view.is_some_and(|v| ((v[0] - at[0]).powi(2) + (v[1] - at[1]).powi(2) + (v[2] - at[2]).powi(2)).sqrt() < near)
                || (crate::sparse::owned_by(self.id, peer) && crate::sparse::small_for_owner(self.state.as_ref().map_or(0, |s| s.block_len())));
            crate::sparse::note_given(self.id, peer, full);
            full
        } else {
            !has_scripts
        };
        let far = !full && near > 0.0 && self.definition.far_packed.is_some();
        if full {
            data.definition = self.burning_document().unwrap_or_else(|| self.definition.packed.to_vec());
        } else if far {
            data.definition = self.definition.far_packed.as_ref().map_or_else(Vec::new, |d| d.to_vec());
        }
        if let Some(state) = &mut self.state {
            data.state = state.give(peer);
        }
        // The far copy has other parts than the state's layout: it goes with
        // none, and what is told later of the state applies to nothing on it.
        if far {
            data.state = Vec::new();
        }
        data
    }

    /// The document with the fires of its bodies, when one burns: the
    /// original prints the vehicle anew for `get_vehicle_data` with the
    /// flags 5 (`sub_140600E10` -> `sub_1407260E0`), whose `[4]` part of a
    /// body (`sub_1403BEB10`) is its fire records (`sub_1403A1940`), so a
    /// player who joins sees it burn and its fires spread on its copy.
    /// `None` when nothing burns: the document as it is then says the same
    /// (records with nothing in them).
    fn burning_document(&self) -> Option<Vec<u8>> {
        let fires = self.logic.as_ref()?.fires();
        let ids = &self.definition.body_ids;
        if !(0..ids.len()).any(|b| fires.body(b as u32).is_some_and(sw_core::fire::BodyFire::burns)) {
            return None;
        }
        let text = String::from_utf8(sw_proto::pack::unpack_own(&self.definition.packed)?).ok()?;
        let records = |unique_id: u32| {
            let index = ids.iter().position(|id| *id == unique_id)?;
            fires.body(index as u32).map(sw_core::fire::BodyFire::to_xml)
        };
        Some(sw_proto::pack::pack(with_fire_records(&text, &records).as_bytes()))
    }

    /// What radars and sonars get of it while it is not loaded.
    pub fn as_unloaded(&self) -> sw_core::logic::sensor::Unloaded {
        sw_core::logic::sensor::Unloaded::new(self.pose(0).0, self.record_box())
    }

    /// The record's box (`V+232`) about its transform ([`Vehicle::frame`]):
    /// before the first load its addon component's, a point for any other;
    /// from then on its bodies' (`sub_140538AF0` as it is loaded and
    /// `sub_1404B77C0` every tick write it).
    pub fn record_box(&self) -> [f64; 6] {
        self.streamed.placed.then(|| self.body_box()).flatten().unwrap_or(self.record.bounds)
    }

    /// Its box in the world (`V+232` through `V+16`; `sub_1403D0310` makes
    /// it of the bodies' boxes): the box of its voxels, a voxel 0.25 m
    /// about its point (UNVERIFIED: the per-body box `body+840` was not
    /// read), turned and put where the vehicle is. Its place alone when it
    /// was not weighed.
    pub fn world_bounds(&self) -> crate::streamer::Aabb {
        let Some(hull) = &self.definition.hull else { return crate::streamer::Aabb::at(self.transform.pos) };
        let half = f64::from(sw_core::definition::VOXEL) / 2.0;
        let lo = hull.bounds.0.map(|v| f64::from(v) * f64::from(sw_core::definition::VOXEL) - half);
        let hi = hull.bounds.1.map(|v| f64::from(v) * f64::from(sw_core::definition::VOXEL) + half);
        let mut out = crate::streamer::Aabb::EMPTY;
        for corner in 0..8 {
            let c = [0, 1, 2].map(|k| if corner & (1 << k) == 0 { lo[k] } else { hi[k] });
            let w = rotate(self.transform.rot, c);
            for k in 0..3 {
                let v = self.transform.pos[k] + w[k];
                out.min[k] = out.min[k].min(v);
                out.max[k] = out.max[k].max(v);
            }
        }
        out
    }

    /// The middle of its box ([`Vehicle::body_box`]), for a vehicle whose
    /// bodies are there.
    pub fn middle(&self) -> Option<[f64; 3]> {
        self.body_box().map(|b| [0, 1, 2].map(|k| (b[k + 3] - b[k]) * 0.5 + b[k]))
    }

    /// Its box as its first body's rigid body sees it, lowest then highest
    /// corner (`sub_140424040` of 1.15.33: the bodies' voxel boxes,
    /// `sub_1403FD950`, each as its body stands to the first).
    pub fn body_box(&self) -> Option<[f64; 6]> {
        if self.definition.bodies.is_empty() {
            return None;
        }
        let (first, turn) = self.pose(0);
        let back = [-turn[0], -turn[1], -turn[2], turn[3]];
        let mut out = crate::streamer::Aabb::EMPTY;
        for body in 0..self.definition.bodies.len() {
            let (at, rot) = self.pose(body);
            let centre = self.definition.centres[body].map(f64::from);
            // UNVERIFIED: a body without a voxel (the original's box stays
            // as it was made) is left out.
            let Some((lo, hi)) = self.definition.body_boxes.get(body).copied().flatten() else { continue };
            for corner in 0..8 {
                let c = [0, 1, 2].map(|k| {
                    let edge = if corner & (1 << k) == 0 { f64::from(lo[k]) * 0.25 - 0.125 } else { f64::from(hi[k]) * 0.25 + 0.125 };
                    edge - centre[k]
                });
                let turned = rotate(rot, c);
                let w = rotate(back, [0, 1, 2].map(|k| at[k] + turned[k] - first[k]));
                for k in 0..3 {
                    out.min[k] = out.min[k].min(w[k]);
                    out.max[k] = out.max[k].max(w[k]);
                }
            }
        }
        let ([a, b, c], [d, e, f]) = (out.min, out.max);
        (a <= d).then_some([a, b, c, d, e, f])
    }

    /// Let go: no peer knows it any more (`sub_140170BC0` for each), and
    /// the container it is given next tells its state afresh (`S+56`).
    pub fn forget_everyone(&mut self) {
        if let Some(state) = &mut self.state {
            state.told.clear();
            state.last_told = 0;
        }
    }

    /// The peer has left the game.
    pub fn forget(&mut self, peer: u16) {
        if let Some(state) = &mut self.state {
            state.forget(peer);
        }
    }

    /// The original loader seeds every class-24 volume from its body's
    /// world temperature before the first state is sent (`sub_1403C8E40`).
    pub fn initialize_temperature(&mut self, by_body: &[f32]) {
        if let Some(logic) = self.logic.as_mut() {
            let block = self.state.as_mut().map(|state| state.block.as_mut_slice());
            logic.drive_mut().fluids.initialize_temperature(by_body, block);
            logic.initialize_temperature(by_body);
        }
    }

    /// The first-spawn path (`sub_1404E45B0`): the spawners of diesel and
    /// jet fuel fill their compartments, then each hull compartment
    /// without gas gets one atmosphere of air.
    pub fn initialize_compartment_air(&mut self) {
        if let Some(logic) = self.logic.as_mut() {
            let block = self.state.as_mut().map(|state| state.block.as_mut_slice());
            logic.drive_mut().fluids.initialize_air(block, None);
        }
    }

    /// The rounds its weapons are filled with, paid out of `money` (see
    /// [`sw_core::logic::weapon::Weapons::pay_for_fill`], and `pay_for_refill`
    /// for one with a state file); the money left.
    pub fn pay_for_ammunition(&mut self, money: i32, charge: bool, state_file: bool) -> i32 {
        let (Some(logic), Some(state)) = (self.logic.as_mut(), self.state.as_mut()) else { return money };
        if !logic.has_weapons() {
            return money;
        }
        logic.read_weapon_state(&state.places, &state.block);
        let weapons = logic.weapons_mut();
        let left = if state_file { weapons.pay_for_refill(money, charge) } else { weapons.pay_for_fill(money, charge) };
        logic.write_weapon_state(&state.places, &mut state.block);
        left
    }

    /// The rounds of its weapons, from its state block (its logic has them
    /// only once it has ticked).
    pub fn ammunition(&self) -> Vec<Ammunition> {
        let (Some(logic), Some(state)) = (self.logic.as_ref(), self.state.as_ref()) else { return Vec::new() };
        logic.ammunition(&state.places, &state.block)
    }

    /// Puts the rounds back as [`Vehicle::ammunition`] had them; how many
    /// weapons are no longer there.
    pub fn set_ammunition(&mut self, kept: &[Ammunition]) -> usize {
        let (Some(logic), Some(state)) = (self.logic.as_mut(), self.state.as_mut()) else { return kept.len() };
        if kept.is_empty() {
            return 0;
        }
        logic.read_weapon_state(&state.places, &state.block);
        let lost = kept.iter().filter(|a| !logic.weapons_mut().set_ammunition(a)).count();
        logic.write_weapon_state(&state.places, &mut state.block);
        lost
    }

    /// What a workbench return gives the tile's warehouse (`sub_1405FD1D0`,
    /// which runs this only without `infinite_money`) and the ammunition's
    /// money: diesel and jet fuel of the hull compartments and type-8 tanks
    /// (emptied), the coal, uranium and solid counts of the hoppers' and
    /// ducts' networks (zeroed), the fuel rods' uranium and the solid
    /// rockets' fuel (both left as they are), and the price of the rounds
    /// the weapons hold (left in them).
    pub fn take_workbench_resources(&mut self) -> (sw_script::addon::TileInventory, u32) {
        self.write_state();
        let mut inventory = sw_script::addon::TileInventory::default();
        let mut money = 0u32;
        if let Some(logic) = self.logic.as_mut() {
            let fuel = logic.drive_mut().fluids.take_warehouse_fuel();
            inventory.diesel += fuel[0];
            inventory.jet += fuel[1];
            let resources = logic.steam_mut().take_warehouse_resources();
            inventory.coal = inventory.coal.wrapping_add(resources[0]);
            inventory.uranium = inventory.uranium.wrapping_add(resources[1]);
            inventory.solid = inventory.solid.wrapping_add(resources[2]);
            inventory.uranium = inventory.uranium.wrapping_add(logic.nuclear_mut().take_warehouse_uranium());
            for island in &logic.drive().islands {
                inventory.solid = inventory.solid.wrapping_add(island.warehouse_return());
            }
            money = logic.weapons().warehouse_refund();
        }
        self.write_state();
        (inventory, money)
    }

    /// Writes what the server works out of the state into its block: the
    /// parts of its logic, the speeds of its shafts and every component's
    /// damage. The original serialises the vehicle whenever it tells the
    /// state (`sub_1403D60C0`).
    pub fn write_state(&mut self) {
        if let (Some(logic), Some(state)) = (self.logic.as_ref(), self.state.as_mut()) {
            logic.write_state(&state.places, &mut state.block);
            logic.write_islands(&state.islands, &mut state.block);
            logic.write_damage(&state.damage, &mut state.block);
        }
        self.write_lists();
    }

    /// What the scripts of mods' parts keep, as the next save has it.
    pub fn write_lists(&mut self) {
        let (Some(logic), Some(state)) = (self.logic.as_mut(), self.state.as_mut()) else { return };
        if state.lists.is_empty() {
            return;
        }
        for ((_, list), (_, _, part)) in state.lists.iter_mut().zip(logic.lua_parts()) {
            if let Some(kept) = part.write_kept() {
                *list = kept;
            }
        }
    }

    /// Its state as it is now, for a save; `None` when it has none. The
    /// scripts' lists are those of the last [`Vehicle::write_lists`].
    pub fn state_to_keep(&self) -> Option<KeptState> {
        let state = self.state.as_ref()?;
        let mut block = state.block.clone();
        if let Some(logic) = &self.logic {
            logic.write_state(&state.places, &mut block);
            logic.write_islands(&state.islands, &mut block);
            logic.write_damage(&state.damage, &mut block);
        }
        Some(KeptState { layout: state.layout, block, lists: state.lists.iter().map(|(_, list)| list.clone()).collect() })
    }

    /// Gives a vehicle just made of its definition the state it was saved
    /// with, as the original reads `<id>_state.xml` into it
    /// (`sub_140538AF0`). `false`, and nothing done, for a state of another
    /// layout.
    pub fn take_state(&mut self, kept: &KeptState) -> bool {
        let Some(state) = self.state.as_mut().filter(|s| (s.layout, s.block.len(), s.lists.len()) == (kept.layout, kept.block.len(), kept.lists.len())) else {
            return false;
        };
        state.block.clone_from(&kept.block);
        for ((_, list), kept) in state.lists.iter_mut().zip(&kept.lists) {
            list.clone_from(kept);
        }
        if let Some(logic) = &mut self.logic {
            logic.read_state(sw_core::logic::state_read::Places { parts: &state.places, islands: &state.islands, damage: &state.damage }, &state.block);
            for ((_, _, part), (_, list)) in logic.lua_parts().zip(&state.lists) {
                part.read_kept(list);
            }
        }
        true
    }

    /// What the scripts of its mods' parts have gone wrong with, for the
    /// players: a chat message for each error, in the part's name
    /// (`sub_140295050`).
    pub fn script_errors(&mut self, players: &[u16]) -> Vec<(Vec<u16>, Event)> {
        let mut told = Vec::new();
        let plans = &self.definition.component_plans;
        for (body, component, part) in self.logic.iter_mut().flat_map(|l| l.lua_parts()) {
            let Some((errors, first)) = part.take_errors(players.len()) else { continue };
            let name = plans.get(body as usize).and_then(|b| b.get(component as usize)).map(|c| c.definition.as_bytes().to_vec()).unwrap_or_default();
            let to = if first { players[..1].to_vec() } else { players.to_vec() };
            told.extend(errors.into_iter().map(|e| (to.clone(), Event::ChatMessage { text: e.into_bytes(), sender: name.clone() })));
        }
        told
    }

    /// The answer to `get_vehicle_state` for one client (the handler at
    /// 0x14069B298): the change from the block it was last told - the one
    /// it got with the vehicle's data, or nothing when it got none - to
    /// the block as it is, which it is told from now on and which the
    /// scheduler's changes start from; where the bodies are; an event 50
    /// for each train bogie on a rail (after the bodies, as the handler's
    /// walk over the components sends them). Last, the handler drops the
    /// player's record of the vehicle (`sub_1404A98E0` of v1.15.33), and
    /// the pass over the vehicles later in the same tick tells him where it
    /// is ([`crate::motion`]).
    pub fn state_for(&mut self, peer: u16, tick: u32) -> Vec<Event> {
        let [_, physics, _] = self.state(tick);
        self.write_state();
        let delta = self.state.as_mut().map_or_else(Vec::new, |state| state.ask(peer));
        let mut all = vec![Event::SetInitialVehicleState { vehicle_id: self.id, delta }, physics];
        if let Some(logic) = self.logic.as_ref() {
            all.extend(crate::physics::rail_state_events(self.id, logic.rail_wheels()));
        }
        self.told.forget(peer);
        all
    }

    /// Event 31 `set_vehicle_gun` applied: the count of a gun part, kept in
    /// the state block too, from which each tick takes the weapons.
    pub fn set_ammo(&mut self, body: u32, component: u32, ammo: i32) {
        let Some(logic) = self.logic.as_mut() else { return };
        logic.weapons_mut().set_ammo(body, component, ammo);
        if let Some(state) = self.state.as_mut() {
            logic.write_weapon_state(&state.places, &mut state.block);
        }
    }

    /// One tick of the vehicle's logic. The class-53 mineral converter
    /// sends event 29 when a recipe changes hopper levels. Other component
    /// state reaches clients through the world's scheduler
    /// ([`crate::sparse::Scheduler`]).
    ///
    /// `place` is where the vehicle's body is and what is around it, for
    /// the parts that drive it - `None` for a vehicle the world does not
    /// move - and `stir` that the body moves
    /// (`sw_core::logic::Logic::tick_in`). What those parts push with is
    /// the logic's to give afterwards.
    pub fn tick_logic<W: Surroundings>(&mut self, tick: u32, place: Option<(&BodyFrame, &W)>, stir: bool) -> Vec<(Vec<u16>, Event)> {
        self.tick_logic_bodies(tick, place.map(|(frame, world)| (std::slice::from_ref(frame), world)), stir)
    }

    /// The same with a frame for each body of the vehicle
    /// (`sw_core::logic::Logic::tick_bodies`).
    pub fn tick_logic_bodies<W: Surroundings>(&mut self, _tick: u32, place: Option<(&[BodyFrame], &W)>, stir: bool) -> Vec<(Vec<u16>, Event)> {
        // The holders of equipment charge what the block says they hold
        // (players change it between ticks), and the block keeps it.
        if let (Some(logic), Some(state)) = (self.logic.as_mut(), self.state.as_ref()) {
            logic.read_holders(&state.places, &state.block);
            logic.read_weapon_state(&state.places, &state.block);
        }
        if let (Some(logic), Some(state)) = (self.logic.as_mut(), self.state.as_ref()) {
            logic.seed_misc(&state.places, &state.block);
        }
        let Some(logic) = self.logic.as_mut() else { return Vec::new() };
        logic.run_bodies(place, stir);
        let levels = logic.take_hopper_levels();
        // What the lobster pots did: the session sends event 194 to each
        // peer and makes the released fish (`session::fish`).
        let catches = logic.take_catches();
        if let Some(state) = self.state.as_mut() {
            logic.write_holders(&state.places, &mut state.block);
            logic.write_weapon_state(&state.places, &mut state.block);
        }
        // The reports the server's own peer receives it applies to its copy
        // (event 29's apply `sub_1405F5490`): the converter's recipes take
        // effect so. UNVERIFIED: when the original's own peer handles its
        // queue; here at once, after the vehicle's tick.
        for level in levels.iter().filter(|l| l.to_host) {
            logic.apply_hopper_level(level.body, level.voxel, level.level, level.item_kind);
        }
        let mut told: Vec<(Vec<u16>, Event)> = levels.into_iter().map(|level| (
            Vec::new(),
            Event::SetVehicleHopperLevel {
                word_10: level.word_10,
                vehicle_id: self.id,
                body_index: level.body,
                voxel: level.voxel,
                level: level.level,
                item_kind: level.item_kind,
            },
        )).collect();
        for catch in catches {
            let event = match catch {
                sw_core::logic::misc::Catch::Caught { body, voxel, kind } => {
                    Event::GenerateFish { peer_id: 0, vehicle_id: self.id, body_id: body, voxel, kind }
                }
                sw_core::logic::misc::Catch::Released { kind, at, heading } => {
                    Event::SpawnFish { dword_10: kind, dword_14: 0, position: at, direction: heading, float_3c: 1.0 }
                }
            };
            told.push((Vec::new(), event));
        }
        for (body, voxel) in logic.take_locator_pulses() {
            let body_id = self.definition.body_ids.get(body as usize).copied().unwrap_or(body);
            told.push((Vec::new(), Event::UpdateTransponderLocator { voxel, vehicle_id: self.id, body_id }));
        }
        told
    }

    /// The answer to `get_vehicle_state`: nothing has changed in the state
    /// (an empty difference), where the bodies are, and that they are at
    /// rest there.
    pub fn state(&self, tick: u32) -> [Event; 3] {
        [
            Event::SetInitialVehicleState { vehicle_id: self.id, delta: Vec::new() },
            Event::SyncVehiclePhysics { vehicle_id: self.id, data: pack(&self.physics().encode()) },
            self.at_rest(tick),
        ]
    }

    /// Moves a vehicle that flies the test circle to where it is at `tick`,
    /// nose along its way. Returns whether this is such a vehicle.
    pub fn step(&mut self, tick: u32) -> bool {
        let Some([x, y, z]) = self.circles else { return false };
        let angle = (tick % CIRCLE_TICKS) as f64 / CIRCLE_TICKS as f64 * std::f64::consts::TAU;
        self.transform.pos = [x + CIRCLE_RADIUS * angle.cos(), y, z + CIRCLE_RADIUS * angle.sin()];
        // A turn about the vertical axis: x, y, z, w.
        let half = -angle / 2.0;
        self.transform.rot = [0.0, half.sin() as f32, 0.0, half.cos() as f32];
        true
    }

    /// `set_vehicle_body_motion_state` with every body and part where it
    /// is: the reference body in the world (kind 1), the rest from there
    /// (kind 2), as a player who has never been told of the vehicle is
    /// told it. What a player is sent goes by [`crate::motion`]; this is
    /// for the comparisons and diagnostics.
    pub fn at_rest(&self, tick: u32) -> Event {
        self.motion(tick, self.definition.moving_parts)
    }

    /// As Vehicle::at_rest, using the frames of class-41 wheel balls
    /// after the world's Bullet step (sub_1402BCF00 copies these into the
    /// message 18 records). Frames are in drive-wheel order; None keeps the
    /// modelled pose for a ball that is not in the world.
    #[cfg(test)]
    pub(crate) fn at_rest_with_wheel_poses(&self, tick: u32, wheel_frames: &[Option<([f64; 3], [f32; 4])>]) -> Event {
        self.motion_with_wheel_poses(tick, self.definition.moving_parts, wheel_frames)
    }

    /// The same with a given number of moving parts. After the bodies the
    /// event has one element for each part of them that moves by itself (a
    /// wheel, a door), and a client drops the event unless the number of
    /// elements is what it counts on its own copy (`sub_1406A2AD0`, case
    /// 129). The parts are told as unchanged: they stay where the client
    /// has them on their bodies.
    pub fn motion(&self, tick: u32, moving_parts: usize) -> Event {
        self.motion_with_wheel_poses(tick, moving_parts, &[])
    }

    fn motion_with_wheel_poses(
        &self,
        tick: u32,
        moving_parts: usize,
        wheel_frames: &[Option<([f64; 3], [f32; 4])>],
    ) -> Event {
        let bodies = self.motion_poses(moving_parts, wheel_frames).motions();
        Event::SetVehicleBodyMotionState { vehicle_id: self.id, due_tick: tick.wrapping_add(MOTION_PERIOD_TICKS), bodies }
    }

    /// The reference body of message 18: the one whose `unique_id` is
    /// `L+660`, which the mass-ratio rule sets to the heaviest body's
    /// (`read_body_build.md` 5.3) - the first of the heaviest. The rule
    /// leaves out a static vehicle's first body, so a static vehicle of
    /// one body has none (the recorded beds were told in world
    /// coordinates, the tractor and the boats with their body as kind 1).
    /// For bodies that move each on their own, the assembly's reference.
    pub fn reference_body(&self) -> Option<usize> {
        let count = self.definition.bodies.len();
        if count == 0 {
            return None;
        }
        if let (Some(assembly), true) = (&self.definition.assembly, self.poses.len() == count) {
            return Some(assembly.reference.min(count - 1));
        }
        let mass = |b: usize| self.definition.body_masses.get(b).copied().unwrap_or(0.0);
        (usize::from(self.definition.is_static)..count).fold(None, |best, b| match best {
            Some(heaviest) if mass(heaviest) >= mass(b) => Some(heaviest),
            _ => Some(b),
        })
    }

    /// Where each body and each ray-cast wheel is in the world, for event
    /// 129 ([`crate::motion`]): the bodies at their centres of mass, the
    /// wheels where their balls are after the world's step (`wheel_frames`,
    /// in drive-wheel order; `sub_1402BCF00` copies these into the
    /// records), else where the vehicle's logic has them on their bodies.
    /// The wheels are known for a vehicle whose bodies share its grid or
    /// move each on their own; for any other they are told as unchanged.
    pub fn motion_poses(&self, moving_parts: usize, wheel_frames: &[Option<([f64; 3], [f32; 4])>]) -> crate::motion::Poses {
        let count = self.definition.bodies.len();
        let bodies = (0..count)
            .map(|b| {
                let (at, rotation) = self.pose(b);
                // The box of its voxels, from its centre of mass.
                let centre = self.definition.centres.get(b).copied().unwrap_or([0.0; 3]);
                let (low, high) = match self.definition.body_boxes.get(b).copied().flatten() {
                    Some((lo, hi)) => (
                        [0, 1, 2].map(|k| lo[k] as f32 * 0.25 - 0.125 - centre[k]),
                        [0, 1, 2].map(|k| hi[k] as f32 * 0.25 + 0.125 - centre[k]),
                    ),
                    None => ([0.0; 3], [0.0; 3]),
                };
                crate::motion::Body { at, rotation, low, high }
            })
            .collect();
        let wheels: Vec<(u32, [f32; 3], [f32; 9])> = self.logic.as_ref().map_or_else(Vec::new, |logic| logic.wheel_poses().collect());
        let assembled = count > 0 && self.poses.len() == count;
        let shared = self.definition.bodies.iter().all(|b| *b == sw_core::blueprint::IDENTITY);
        let parts = if count > 0 && !wheels.is_empty() && wheels.len() == moving_parts && (assembled || shared) {
            wheels
                .into_iter()
                .enumerate()
                .map(|(index, (body, at, wheel_turn))| {
                    if let Some(frame) = wheel_frames.get(index).copied().flatten() {
                        return Some(frame);
                    }
                    let b = (body as usize).min(count - 1);
                    let (centre, rotation) = self.pose(b);
                    // The origin of the grid as the wheel's body carries it.
                    let c = rotate(rotation, self.definition.centres[b].map(f64::from));
                    let off = rotate(rotation, at.map(f64::from));
                    let world = [0, 1, 2].map(|i| centre[i] - c[i] + off[i]);
                    let mut matrix = sw_core::blueprint::IDENTITY;
                    for (axis, image) in wheel_turn.chunks_exact(3).enumerate() {
                        matrix[4 * axis..4 * axis + 3].copy_from_slice(image);
                    }
                    let own = Some(quaternion(&matrix)).filter(|q| q.iter().all(|v| v.is_finite())).unwrap_or([0.0, 0.0, 0.0, 1.0]);
                    Some((world, multiply(rotation, own)))
                })
                .collect()
        } else {
            vec![None; moving_parts]
        };
        crate::motion::Poses { bodies, parts, reference: self.reference_body(), fast: false }
    }

    /// Where a body's grid is within the vehicle now: in the frame of the
    /// first body's grid, as the original recomputes `local_transform`
    /// every tick (`joints.md`, 5); the document's own when the bodies
    /// move as one.
    pub fn local_transform(&self, body: usize) -> [f32; 16] {
        let count = self.definition.bodies.len();
        if self.poses.len() != count || body >= count {
            return self.definition.bodies[body];
        }
        let origin = |b: usize| {
            let (at, rotation) = self.poses[b];
            let c = rotate(rotation, self.definition.centres[b].map(f64::from));
            ([0, 1, 2].map(|i| at[i] - c[i]), rotation)
        };
        let ((first, turn), (here, rotation)) = (origin(0), origin(body));
        let back = [-turn[0], -turn[1], -turn[2], turn[3]];
        let pos = rotate(back, [0, 1, 2].map(|i| here[i] - first[i]));
        matrix(&Transform { pos, rot: multiply(back, rotation) }).map(|v| v as f32)
    }

    /// Where a body is in the world: the place of its centre of mass, and
    /// how it is turned (x, y, z, w). The vehicle's transform is where the
    /// origin of its grid is; a body's own matrix places the body's grid in
    /// the vehicle's, and the centre of mass is a point of the body's grid.
    pub fn pose(&self, body: usize) -> ([f64; 3], [f32; 4]) {
        if let Some(pose) = self.poses.get(body) {
            return *pose;
        }
        let local = &self.definition.bodies[body];
        let centre = self.definition.centres[body].map(f64::from);
        let row = |r: usize| [local[4 * r], local[4 * r + 1], local[4 * r + 2]].map(f64::from);
        let (x, y, z, origin) = (row(0), row(1), row(2), row(3));
        let in_vehicle = [0, 1, 2].map(|i| centre[0] * x[i] + centre[1] * y[i] + centre[2] * z[i] + origin[i]);
        let turned = rotate(self.transform.rot, in_vehicle);
        ([0, 1, 2].map(|i| self.transform.pos[i] + turned[i]), multiply(self.transform.rot, quaternion(local)))
    }

    /// The record's transform (`V+16`), which addons and the map are told and
    /// the streamer measures from: where the vehicle was put, and from its
    /// first load on where its first body's rigid body is, its centre of
    /// mass (`V+16 = L+400`, `sub_140538AF0`; seen on 1.15.33). `transform`
    /// is always the place of the document's origin.
    pub fn frame(&self) -> Transform {
        if let Some(home) = self.streamed.home {
            return home;
        }
        if !self.streamed.placed || self.definition.bodies.is_empty() {
            return self.transform;
        }
        let (pos, rot) = self.pose(0);
        Transform { pos, rot }
    }

    /// Moves the vehicle as a whole so that its record's transform is `at`
    /// (the original writes `V+16`; the bodies follow at the next load).
    pub fn put(&mut self, at: Transform) {
        self.streamed.home = None;
        let (was, old) = (self.frame(), self.transform);
        let back = |r: [f32; 4]| [-r[0], -r[1], -r[2], r[3]];
        let turn = multiply(at.rot, back(was.rot));
        let moved = |pos: [f64; 3], rot: [f32; 4]| {
            let from = rotate(turn, [0, 1, 2].map(|k| pos[k] - was.pos[k]));
            ([0, 1, 2].map(|k| at.pos[k] + from[k]), multiply(turn, rot))
        };
        if self.streamed.placed {
            self.poses.iter_mut().for_each(|pose| *pose = moved(pose.0, pose.1));
            let (pos, rot) = moved(old.pos, old.rot);
            self.transform = Transform { pos, rot };
        } else {
            self.poses.clear();
            self.transform = at;
        }
        self.circles = None;
    }

    /// Where a voxel of the vehicle is (`sub_1405FE630`): on the body that
    /// has it, turned as the body is; `None` where no body has one, and for
    /// a vehicle that is not loaded.
    pub fn voxel_frame(&self, voxel: [i32; 3]) -> Option<Transform> {
        let damage = self.logic.as_ref()?.damage();
        let body = (0..self.definition.bodies.len()).find(|b| damage.component_at(*b as u32, voxel).is_some())?;
        let (centre, rot) = self.pose(body);
        let from = [0, 1, 2].map(|k| f64::from(voxel[k] as f32 * 0.25 - self.definition.centres[body][k]));
        let turned = rotate(rot, from);
        Some(Transform { pos: [0, 1, 2].map(|k| centre[k] + turned[k]), rot })
    }

    /// Where the vehicle, its bodies and their parts are, for
    /// `sync_vehicle_physics` (the flags-2 state, `sub_1403D60C0`): the
    /// vehicle's matrix, then for each body (`sub_1403C82B0`) its
    /// `local_transform`, its rigid body and the records of its components
    /// in their order ([`PhysicsRecord`]).
    ///
    /// The block has no counts: the client reads it by walking its own copy,
    /// and a record left out puts everything after it in the wrong place
    /// (bodies read as a seat's or a door's rigid body: on the players'
    /// ships, 2026-11-22, bodies at the world's origin and the ropes hanging
    /// from them running there). So it ends before the first record that
    /// is not known ([`PhysicsRecord::Unknown`]: a component of a kind the
    /// server has no definition of): a reader that runs out of bytes keeps
    /// what it has for the rest.
    ///
    /// A part's rigid body is told where its component sits on its body
    /// (the cell of its origin, turned as the component is), at rest; the
    /// original tells where its own part bodies are, which the wheels'
    /// suspension and the doors' hinges move.
    pub fn physics(&self) -> VehiclePhysics {
        let mut bodies = Vec::new();
        for index in 0..self.definition.bodies.len() {
            let (position, rotation) = self.pose(index);
            let rigid = RigidBody { position, rotation, ..RigidBody::default() };
            let mut body = BodyPhysics { local_transform: self.local_transform(index), rigid: Some(rigid), parts: Vec::new() };
            let records = self.definition.physics_records.get(index).map_or(&[][..], |r| &r[..]);
            let mut ended = false;
            for record in records {
                match record {
                    PhysicsRecord::Rigid(component) => body.parts.push(PartPhysics::Rigid(self.part_rigid(index, *component))),
                    PhysicsRecord::Winch { pair, .. } => body.parts.push(self.winch_rope(*pair)),
                    PhysicsRecord::Unknown => {
                        ended = true;
                        break;
                    }
                }
            }
            bodies.push(body);
            if ended {
                break;
            }
        }
        VehiclePhysics { transform: matrix(&self.transform), bodies }
    }

    /// A winch's record of event 47: its `cable_position` and its rope, 10
    /// nodes in a line from the anchor on the winch's body to the one on
    /// its hook's, at rest, and the 9 links between them: rest length
    /// `cable_position / 9` (the rope's rest length is the cable,
    /// `sub_1400F8A80` sharing it among the links), `c0` the two nodes'
    /// inverse masses (2 kg each of 20) over a stiffness of 1, `c1` the rest
    /// length squared (`btSoftBody::updateLinkConstants`); `c2` and `c3`,
    /// which Bullet works out again before each solve, 0.
    fn winch_rope(&self, pair: usize) -> PartPhysics {
        let winch = self.logic.as_ref().and_then(|l| l.moving().winches.iter().find(|w| w.pair as usize == pair).copied());
        let Some(winch) = winch else {
            return PartPhysics::Winch { cable_position: 0.0, nodes: vec![RopeNode::default(); WINCH_ROPE_NODES], links: vec![RopeLink::default(); WINCH_ROPE_NODES - 1] };
        };
        let world = |b: u32, at: [f32; 3]| {
            let b = (b as usize).min(self.definition.bodies.len().saturating_sub(1));
            let (centre, rotation) = self.pose(b);
            let com = self.definition.centres.get(b).copied().unwrap_or([0.0; 3]);
            let off = rotate(rotation, [0, 1, 2].map(|i| f64::from(at[i]) - f64::from(com[i])));
            [0, 1, 2].map(|i| centre[i] + off[i])
        };
        let (a, b) = (world(winch.bodies[0], winch.params.anchors[0]), world(winch.bodies[1], winch.params.anchors[1]));
        let last = (WINCH_ROPE_NODES - 1) as f64;
        let nodes = (0..WINCH_ROPE_NODES)
            .map(|k| {
                let t = k as f64 / last;
                let x = [0, 1, 2].map(|i| a[i] + (b[i] - a[i]) * t);
                RopeNode { x, q: x, n: [0.0; 3], v: [0.0; 3] }
            })
            .collect();
        let cable = winch.state.cable_position;
        let rl = cable / (WINCH_ROPE_NODES - 1) as f32;
        let im = 1.0 / (sw_core::rope::ROPE_MASS / WINCH_ROPE_NODES as f32);
        let links = vec![RopeLink { rl, c0: im + im, c1: rl * rl, c2: 0.0, c3: [0.0; 3] }; WINCH_ROPE_NODES - 1];
        PartPhysics::Winch { cable_position: cable, nodes, links }
    }

    /// The rigid body of event 47 of the component at `component` of body
    /// `body`: at the cell of its origin, turned as the body and then as
    /// the component, not moving.
    fn part_rigid(&self, body: usize, component: usize) -> RigidBody {
        let (centre, rotation) = self.pose(body);
        let Some(plan) = self.definition.component_plans.get(body).and_then(|c| c.get(component)) else {
            return RigidBody { position: centre, rotation, ..RigidBody::default() };
        };
        let com = self.definition.centres.get(body).copied().unwrap_or([0.0; 3]);
        let at = [0, 1, 2].map(|i| f64::from(plan.position[i]) * 0.25 - f64::from(com[i]));
        let off = rotate(rotation, at);
        let mut turn = sw_core::blueprint::IDENTITY;
        for (axis, image) in plan.rotation.chunks_exact(3).enumerate() {
            for (k, v) in image.iter().enumerate() {
                turn[4 * axis + k] = *v as f32;
            }
        }
        let own = Some(quaternion(&turn)).filter(|q| q.iter().all(|v| v.is_finite())).unwrap_or([0.0, 0.0, 0.0, 1.0]);
        RigidBody { position: [0, 1, 2].map(|i| centre[i] + off[i]), rotation: multiply(rotation, own), ..RigidBody::default() }
    }
}

/// A vector turned by a rotation (x, y, z, w).
pub(crate) fn rotate(q: [f32; 4], v: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = q.map(f64::from);
    let t = [2.0 * (y * v[2] - z * v[1]), 2.0 * (z * v[0] - x * v[2]), 2.0 * (x * v[1] - y * v[0])];
    [
        v[0] + w * t[0] + (y * t[2] - z * t[1]),
        v[1] + w * t[1] + (z * t[0] - x * t[2]),
        v[2] + w * t[2] + (x * t[1] - y * t[0]),
    ]
}

/// The rotation that is `b` followed by `a`.
pub(crate) fn multiply(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let ([ax, ay, az, aw], [bx, by, bz, bw]) = (a, b);
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

/// The rotation of a matrix laid out as the game's are (see [`matrix`]).
pub(crate) fn quaternion(m: &[f32; 16]) -> [f32; 4] {
    // Element (i, j) of the rotation as a matrix that turns column vectors.
    let r = |i: usize, j: usize| f64::from(m[4 * j + i]);
    let trace = r(0, 0) + r(1, 1) + r(2, 2);
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [(r(2, 1) - r(1, 2)) / s, (r(0, 2) - r(2, 0)) / s, (r(1, 0) - r(0, 1)) / s, 0.25 * s]
    } else if r(0, 0) > r(1, 1) && r(0, 0) > r(2, 2) {
        let s = (1.0 + r(0, 0) - r(1, 1) - r(2, 2)).sqrt() * 2.0;
        [0.25 * s, (r(0, 1) + r(1, 0)) / s, (r(0, 2) + r(2, 0)) / s, (r(2, 1) - r(1, 2)) / s]
    } else if r(1, 1) > r(2, 2) {
        let s = (1.0 + r(1, 1) - r(0, 0) - r(2, 2)).sqrt() * 2.0;
        [(r(0, 1) + r(1, 0)) / s, 0.25 * s, (r(1, 2) + r(2, 1)) / s, (r(0, 2) - r(2, 0)) / s]
    } else {
        let s = (1.0 + r(2, 2) - r(0, 0) - r(1, 1)).sqrt() * 2.0;
        [(r(0, 2) + r(2, 0)) / s, (r(1, 2) + r(2, 1)) / s, 0.25 * s, (r(1, 0) - r(0, 1)) / s]
    };
    // A matrix that is not a turn at all.
    let length = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    match length {
        0.9..=1.1 => q.map(|v| v as f32),
        1e-9..=1e30 => q.map(|v| (v / length) as f32),
        _ => [0.0, 0.0, 0.0, 1.0],
    }
}

/// A vehicle document's text with the fire records of each body
/// (`records` by its `unique_id`, absent 0) in the place of what follows
/// its components: the `[4]` part, the last of a body (`sub_1403BEB10`).
/// A body `records` gives nothing for is left as it is.
pub(crate) fn with_fire_records(text: &str, records: &dyn Fn(u32) -> Option<String>) -> String {
    let mut out = String::with_capacity(text.len() + 256);
    let mut at = 0;
    while let Some(found) = text[at..].find("<body") {
        let start = at + found;
        let after = text.as_bytes().get(start + 5).copied();
        if !matches!(after, Some(b' ' | b'>' | b'\t' | b'\n' | b'\r')) {
            out += &text[at..start + 5];
            at = start + 5;
            continue;
        }
        let Some(close) = text[start..].find("</body>").map(|i| start + i) else { break };
        let body = &text[start..close];
        let open_end = body.find('>').map_or(body.len(), |i| i + 1);
        let unique_id = sw_core::xml::tags(&body[..open_end])
            .ok()
            .and_then(|t| t.first().map(|t| t.number("unique_id", 0u32)))
            .and_then(Result::ok)
            .unwrap_or(0);
        let tail = body
            .rfind("</components>")
            .map(|i| i + "</components>".len())
            .or_else(|| body.find("<components/>").map(|i| i + "<components/>".len()))
            .unwrap_or(open_end);
        out += &text[at..start];
        match records(unique_id) {
            Some(r) => {
                out += &body[..tail];
                out += &r;
            }
            None => out += body,
        }
        at = close;
        out += "</body>";
        at += "</body>".len();
    }
    out += &text[at..];
    out
}

/// The 4x4 matrix of a position and a rotation (x, y, z, w) as the game
/// lays it out: the first three rows are the axes, the fourth the position.
pub fn matrix(t: &Transform) -> [f64; 16] {
    let [x, y, z, w] = t.rot.map(f64::from);
    let [px, py, pz] = t.pos;
    [
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y + z * w),
        2.0 * (x * z - y * w),
        0.0,
        2.0 * (x * y - z * w),
        1.0 - 2.0 * (x * x + z * z),
        2.0 * (y * z + x * w),
        0.0,
        2.0 * (x * z + y * w),
        2.0 * (y * z - x * w),
        1.0 - 2.0 * (x * x + y * y),
        0.0,
        px,
        py,
        pz,
        1.0,
    ]
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use sw_proto::world::BodyMotion;
    use sw_proto::pack::unpack;

    /// A vehicle file in the editor's form: one body, two components.
    pub(crate) const SMALL: &str = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\
        <vehicle data_version=\"3\" bodies_id=\"2\"><authors/><bodies><body unique_id=\"1\"><components>\
        <c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\" sc=\"6\"><vp y=\"1\"/></o></c>\
        <c d=\"seat_small\"><o r=\"1,0,0,0,1,0,0,0,1\" sc=\"6\"><vp y=\"2\"/></o></c>\
        </components></body></bodies><logic_node_links/></vehicle>";

    #[test]
    fn a_vehicle_file_becomes_a_definition() {
        let d = Definition::parse(SMALL, None).unwrap();
        assert_eq!((d.bodies.len(), d.components, d.is_static, d.text_len), (1, 2, false, SMALL.len()));
        assert_eq!(d.bodies[0], IDENTITY);
        assert_eq!(unpack(d.packed()).as_deref(), Some(SMALL.as_bytes()), "the text goes out as it is");
        // What the original sends about a bed of the starting base: static,
        // and the body's place stated with what differs from the identity.
        let sent = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<vehicle data_version=\"3\" is_static=\"true\">\n\
            \t<authors/>\n\t<bodies>\n\t\t<body unique_id=\"2\">\n\t\t\t<local_transform 02=\"0.5\" 30=\"1\" 32=\"-2.25\"/>\n\
            \t\t\t<components>\n\t\t\t\t<c d=\"seat_bed\"><o/></c>\n\t\t\t</components>\n\t\t</body>\n\
            \t\t<body unique_id=\"3\"><components/></body>\n\t</bodies>\n</vehicle>\n\n";
        let d = Definition::parse(sent, None).unwrap();
        assert_eq!((d.bodies.len(), d.components, d.is_static), (2, 1, true));
        let mut expected = IDENTITY;
        (expected[2], expected[12], expected[14]) = (0.5, 1.0, -2.25);
        assert_eq!(d.bodies, [expected, IDENTITY]);
    }

    /// The original's loader drops a component one of whose cells is taken
    /// (`sub_1403BA8B0`): such a vehicle has a state all the same, and no
    /// part of it counts the component. A part that reaches into another
    /// body goes only when that body is of its own vehicle: each is loaded
    /// from its own document, at the spawn as at a restart.
    #[test]
    fn a_component_in_a_taken_cell_is_in_no_part_of_the_vehicle() {
        use sw_core::definition::{Catalog, ComponentDefinition, Voxel};
        let voxel = |x| Voxel { position: [x, 0, 0], flags: 1, shape: 0 };
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: vec![voxel(0)], ..Default::default() });
        catalog.insert("beam", ComponentDefinition { class: 0, mass: 50.0, voxels: vec![voxel(0), voxel(1)], ..Default::default() });
        catalog.insert("button", ComponentDefinition { class: 8, mass: 2.0, voxels: vec![voxel(0)], ..Default::default() });
        let text = "<vehicle><bodies><body><components><c/><c d=\"button\"/><c d=\"button\"><o><vp x=\"1\"/></o></c></components></body>\
                    <body><components><c><o><vp x=\"5\"/></o></c><c d=\"beam\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"-1\"/></o></c></components></body></bodies></vehicle>";
        let one = Definition::parse(text, Some(&mut catalog)).unwrap();
        assert_eq!((one.components, one.mass, one.stateless.as_deref()), (3, 4.0, None));
        assert_eq!(one.component_plans.iter().map(Vec::len).collect::<Vec<_>>(), [2, 1]);
        let cut = Definition::cut(text, Some(&mut catalog)).unwrap();
        assert_eq!(cut.iter().map(|d| (d.components, d.mass, d.state.is_some())).collect::<Vec<_>>(), [(2, 3.0, true), (2, 51.0, true)]);
        for d in &cut {
            let text = String::from_utf8(unpack(d.packed()).unwrap()).unwrap();
            let again = Definition::cut_saved(&text, None, Some(&mut catalog)).unwrap();
            assert_eq!((again.len(), again[0].components), (1, d.components));
            let sum = |d: &Definition| StatePlaces::of(d.state.as_ref().unwrap(), None).layout;
            assert_eq!(sum(&again[0]), sum(d));
        }
    }

    /// Three halves of winches, each naming the next one's cell: the last
    /// has no other half and goes before the cut, so the first two are one
    /// vehicle and the third body another. In the first one's own document
    /// the second half is alone now and goes as the vehicle is loaded, but
    /// its body stays with it, at a restart too.
    #[test]
    fn a_vehicle_of_a_cut_document_is_one_vehicle_at_a_restart() {
        use sw_core::definition::{Catalog, ComponentDefinition, Voxel};
        let mut catalog = Catalog::empty();
        let block = |class| ComponentDefinition { class, mass: 1.0, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], ..Default::default() };
        catalog.insert("01_block", block(0));
        catalog.insert("half", ComponentDefinition { flags: sw_core::joint::FLAG_A, voxel_location_child: [2, 0, 0], ..block(7) });
        let body = |x: i32| format!("<body><components><c><o><vp x=\"{x}\" y=\"1\"/></o></c><c d=\"half\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\"/></o></c></components></body>");
        let text = format!("<vehicle><bodies>{}{}{}</bodies></vehicle>", body(0), body(2), body(4));
        let cut = Definition::cut(&text, Some(&mut catalog)).unwrap();
        assert_eq!(cut.iter().map(|d| (d.bodies.len(), d.components, d.mass)).collect::<Vec<_>>(), [(2, 3, 3.0), (1, 1, 1.0)]);
        let first = String::from_utf8(unpack(cut[0].packed()).unwrap()).unwrap();
        assert_eq!(Definition::cut_saved(&first, None, Some(&mut catalog)).unwrap().len(), 2, "cut once more");
        for d in &cut {
            let text = String::from_utf8(unpack(d.packed()).unwrap()).unwrap();
            let again = Definition::of_record(&text, None, Some(&mut catalog)).unwrap();
            assert_eq!((again.bodies.len(), again.components, again.mass), (d.bodies.len(), d.components, d.mass));
        }
    }

    /// The fire records of a body take the place of what follows its
    /// components (`sub_1403BEB10`'s `[4]` part), by its `unique_id`.
    #[test]
    fn fire_records_go_after_the_components_of_their_body() {
        let text = "<vehicle><bodies><body unique_id=\"2\">\n\t<components><c><o/></c></components>\n\t<compartment_fires/>\n</body>\
            <body><components/></body><body unique_id=\"5\"><components/></body></bodies></vehicle>";
        let records = |id: u32| match id {
            2 => Some("<compartment_fires size=\"1\"><f><f count=\"1\"/></f></compartment_fires>".to_owned()),
            0 => Some("<compartment_fires/>".to_owned()),
            _ => None,
        };
        assert_eq!(
            with_fire_records(text, &records),
            "<vehicle><bodies><body unique_id=\"2\">\n\t<components><c><o/></c></components>\
             <compartment_fires size=\"1\"><f><f count=\"1\"/></f></compartment_fires></body>\
             <body><components/><compartment_fires/></body><body unique_id=\"5\"><components/></body></bodies></vehicle>"
        );
    }

    #[test]
    fn what_is_not_a_vehicle_is_refused_with_a_reason() {
        let reason = |text: &str| Definition::parse(text, None).unwrap_err();
        assert_eq!(reason("vehicle"), "the vehicle has no <bodies>");
        assert_eq!(reason("<scene/>"), "the root element is <scene>, not <vehicle>");
        assert_eq!(reason("<vehicle/>"), "the vehicle has no <bodies>");
        assert_eq!(reason("<vehicle><bodies/></vehicle>"), "the vehicle has no bodies");
        assert_eq!(reason("<vehicle><bodies><body>"), "the document ends with <body> still open");
        assert_eq!(reason("<vehicle><bodies></body></bodies></vehicle>"), "the document closes <body> where it is not open");
        assert_eq!(reason("<vehicle><bodies><body unique_id=\"1"), "the document ends inside a tag");
        assert_eq!(reason("<vehicle a=1/>"), "the attribute \"a\" of <vehicle> has no quoted value");
        assert!(reason("<vehicle><bodies><body><local_transform x=\"1\"/></body></bodies></vehicle>")
            .contains("an attribute \"x\""));
        assert!(reason("<vehicle><bodies><body><local_transform 30=\"far\"/></body></bodies></vehicle>")
            .contains("the value \"far\""));
    }

    #[test]
    fn tags_are_read_as_the_game_reads_them() {
        // Comments and declarations are passed over, a quoted value may hold
        // anything, either quote will do, and a body deeper down is no body
        // of the vehicle.
        let text = "<?xml version='1.0'?><!-- a <body> in a comment --><vehicle is_static='true' note=\"a > b\">\
            <bodies><body unique_id = \"1\" ><components><c d=\"x\"><o><body/></o></c><c d=\"y\"/></components></body>\
            </bodies></vehicle>";
        let d = Definition::parse(text, None).unwrap();
        assert_eq!((d.bodies.len(), d.components, d.is_static), (1, 2, true));
    }

    #[test]
    fn a_library_spawns_by_plain_names_only() {
        let dir = std::env::temp_dir().join(format!("sw-vehicles-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("small.xml"), SMALL).unwrap();
        std::fs::write(dir.join("broken.xml"), "<vehicle>").unwrap();
        std::fs::write(dir.join("notes.txt"), "not a vehicle").unwrap();
        let library = Library::new(&dir);
        assert_eq!(library.names(), ["broken", "small"]);
        assert_eq!(library.load("small", None).unwrap()[0].components, 2);
        assert_eq!(library.load("large", None).unwrap_err(), "there is no vehicle \"large\"");
        assert!(library.load("broken", None).unwrap_err().ends_with("the document ends with <vehicle> still open"));
        for name in ["", "../small", "small.xml", "a/b", "sm all", "c:\\x"] {
            assert!(library.load(name, None).unwrap_err().contains("is not a vehicle name"), "{name:?}");
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Reads every vehicle file of a directory, for trying the reader on the
    /// game's own files: point `SW_VEHICLES_DIR` at, say, the game's
    /// `rom/data/preset_vehicles_advanced`. Without the variable nothing is
    /// checked.
    #[test]
    fn the_games_vehicle_files_are_read() {
        let Ok(dir) = std::env::var("SW_VEHICLES_DIR") else {
            eprintln!("SW_VEHICLES_DIR is not set: nothing checked");
            return;
        };
        let library = Library::new(&dir);
        let names = library.names();
        assert!(!names.is_empty(), "no vehicle files in {dir}");
        for name in &names {
            let text = std::fs::read_to_string(library.dir().join(format!("{name}.xml"))).unwrap();
            let d = Definition::parse(&text, None).unwrap_or_else(|e| panic!("{name}: {e}"));
            eprintln!(
                "{name}: {} bytes ({} packed), {} body(ies), {} component(s), {} moving part(s){}",
                d.text_len,
                d.packed().len(),
                d.bodies.len(),
                d.components,
                d.moving_parts,
                if d.is_static { ", static" } else { "" }
            );
            assert!(d.components > 0, "{name} has no components");
        }
    }

    /// Every preset of the game read on one thread and on eight
    /// (`sw_core::par`: the stages and the bodies side by side) is the
    /// same, to the bit: the definitions, and as many shapes' children.
    #[test]
    fn a_vehicle_reads_alike_on_any_number_of_threads() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let dir = rom.join("data/preset_vehicles_advanced");
        let Ok(files) = std::fs::read_dir(&dir) else {
            eprintln!("no {}: nothing checked", dir.display());
            return;
        };
        let mut files: Vec<PathBuf> = files.filter_map(|f| f.ok().map(|f| f.path())).filter(|p| p.extension().is_some_and(|e| e == "xml")).collect();
        files.sort();
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let read = |text: &str, catalog: &mut Catalog, threads: usize| {
            READ_THREADS.store(threads, std::sync::atomic::Ordering::Relaxed);
            // As a spawn's thread reads.
            let _reading = sw_core::par::reading();
            let cut = Definition::cut(text, Some(catalog));
            READ_THREADS.store(0, std::sync::atomic::Ordering::Relaxed);
            cut.map(|cut| cut.iter().map(|d| format!("{d:?} {:?}", d.shapes.0)).collect::<Vec<_>>())
        };
        let mut checked = 0;
        for path in &files {
            let text = String::from_utf8_lossy(&std::fs::read(path).unwrap()).into_owned();
            let alone = read(&text, &mut catalog, 1);
            let together = read(&text, &mut catalog, 8);
            assert!(alone == together, "{}: read differently on 8 threads", path.display());
            checked += 1;
        }
        eprintln!("vehicle: {checked} preset(s) read alike on 1 and on 8 threads");
    }

    /// The game's presets whose bodies are held only by hardpoints: the
    /// original's spawn made three vehicles of `space_rocket` with states
    /// of 12692, 3260 and 3260 bytes, and two of `missile_laser` with 3874
    /// and 3451 (its recordings, `read_drive_logic.md` 3.5). The links
    /// cross no group in either, as the note counts.
    #[test]
    fn the_games_rockets_are_cut_into_the_originals_vehicles() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        for (name, lengths) in [("space_rocket.xml", vec![12692, 3260, 3260]), ("missile_laser.xml", vec![3874, 3451])] {
            let path = rom.join("data/preset_vehicles_advanced").join(name);
            let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
            let mut catalog = Catalog::new(rom.join("data/definitions"));
            let started = std::time::Instant::now();
            let cut = Definition::cut(&text, Some(&mut catalog)).unwrap();
            let ours: Vec<usize> = cut.iter().map(|d| d.state.as_ref().map_or(0, |s| s.block.len())).collect();
            let links: Vec<usize> = cut.iter().map(|d| d.logic.as_ref().map_or(0, |l| l.links())).collect();
            let loose: Vec<usize> = cut.iter().map(|d| d.logic.as_ref().map_or(0, |l| l.loose_links)).collect();
            eprintln!(
                "vehicle {name}: {} vehicle(s), states {ours:?} (the original's {lengths:?}), bodies {:?}, links {links:?}, loose {loose:?}, static {:?}, in {} ms",
                cut.len(),
                cut.iter().map(|d| d.bodies.len()).collect::<Vec<_>>(),
                cut.iter().map(|d| (d.is_static, d.structure)).collect::<Vec<_>>(),
                started.elapsed().as_millis()
            );
            assert_eq!(ours, lengths, "{name}");
        }
    }

    /// The vehicle the tests of the session spawn.
    pub(crate) fn small(id: u32) -> Vehicle {
        Vehicle {
            id,
            group_id: id,
            owner: 0,
            first_spawn: true,
            transform: Transform { pos: [-57.25, 24.5, 0.5], rot: [0.0, 0.91355, 0.0, -0.40674] },
            definition: Definition::parse(SMALL, None).unwrap(),
            name: "small".into(),
            custom_tooltip: Vec::new(),
            circles: None,
            workbench: None,
            logic: None,
            state: None,
            poses: Vec::new(),
            streamed: Default::default(),
            record: Record::default(),
            told: Default::default(),
            last_poses: None,
        }
    }

    /// A vehicle that was weighed and has a hull: a plate of three by
    /// three blocks, a kilogram each, around the origin of its grid.
    pub(crate) fn weighed_small(id: u32) -> Vehicle {
        use sw_core::definition::{ComponentDefinition, Surface, Voxel};
        let mut catalog = Catalog::empty();
        let cell = Voxel { position: [0, 0, 0], flags: 1, shape: 0 };
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: vec![cell], buoyancy: Surface::squares([0; 3]), ..Default::default() });
        let mut text = String::from("<vehicle><bodies><body unique_id=\"1\"><components>");
        for (x, z) in (-1..=1).flat_map(|x| (-1..=1).map(move |z| (x, z))) {
            text += &format!("<c><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" z=\"{z}\"/></o></c>");
        }
        text += "</components></body></bodies></vehicle>";
        let definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
        assert!(definition.hull.is_some() && definition.mass == 9.0 && definition.centres == [[0.0; 3]]);
        Vehicle { definition, name: "plate".into(), ..small(id) }
    }

    #[test]
    fn parts_that_move_by_themselves_are_counted_and_told_after_the_bodies() {
        // Two ray-cast wheels, a sliding door and a seat on one body, a
        // wheel of the older kind on another.
        let text = "<vehicle><bodies>\
            <body unique_id=\"1\"><components><c d=\"wheel_advanced_3_sus\"/><c d=\"wheel_advanced_3_sus\"/>\
            <c d=\"door_manual_sliding_small\"/><c d=\"seat_racing\"/><c/></components></body>\
            <body unique_id=\"2\"><components><c d=\"wheel_small\"/><c d=\"02_wedge\"/></components></body>\
            </bodies></vehicle>";
        let definition = Definition::parse(text, None).unwrap();
        // The ray-cast wheels count; the door, the seat and the older
        // wheel do not.
        assert_eq!((definition.bodies.len(), definition.components, definition.moving_parts), (2, 7, 2));
        let v = Vehicle { definition, ..small(3) };
        let Event::SetVehicleBodyMotionState { bodies, .. } = v.at_rest(10) else { panic!() };
        // The bodies - the first of the heaviest (here all weigh nothing)
        // the reference, in the world - then one element for each such
        // part, told as unchanged.
        assert_eq!(bodies.len(), 2 + 2);
        assert!(matches!(bodies[0], BodyMotion::Absolute { .. }) && matches!(bodies[1], BodyMotion::Relative { .. }), "{bodies:?}");
        assert!(bodies[2..].iter().all(|b| *b == BodyMotion::Unchanged { kind: 0 }));
        // A vehicle without such parts has its bodies only.
        let Event::SetVehicleBodyMotionState { bodies, .. } = small(3).at_rest(10) else { panic!() };
        assert_eq!(bodies.len(), 1);
    }

    #[test]
    fn a_circling_vehicle_goes_round_its_point_nose_first() {
        let mut v = small(9);
        assert!(!v.step(100), "a vehicle that does not circle stays");
        assert_eq!(v.transform.pos, [-57.25, 24.5, 0.5]);
        v.circles = Some([10.0, 5.0, -20.0]);
        // A quarter of the way round: 3 m along z, turned a quarter.
        assert!(v.step(CIRCLE_TICKS / 4 + CIRCLE_TICKS * 3));
        let [x, y, z] = v.transform.pos;
        assert!((x - 10.0).abs() < 0.02 && y == 5.0 && (z + 17.0).abs() < 0.02, "at {:?}", v.transform.pos);
        let [qx, qy, qz, qw] = v.transform.rot;
        assert!(qx == 0.0 && qz == 0.0 && (qy * qy + qw * qw - 1.0).abs() < 1e-6);
        assert!((qy.abs() - std::f32::consts::FRAC_1_SQRT_2).abs() < 0.01, "a quarter turn: {:?}", v.transform.rot);
        // Its bodies are told where it is now.
        let Event::SetVehicleBodyMotionState { due_tick, bodies, .. } = v.at_rest(40) else { panic!() };
        assert_eq!(due_tick, 40 + MOTION_PERIOD_TICKS);
        assert_eq!(bodies, [BodyMotion::Absolute { rotation: v.transform.rot, position: [x, 5.0, z] }]);
    }

    #[test]
    fn a_peers_record_follows_the_data_the_question_and_its_leaving() {
        let mut s = VehicleState::for_tests(8);
        s.block_mut()[0] = 1;
        // Request 41 before the data: no change at all, and from then on
        // the scheduler tells it.
        assert_eq!(s.ask(7), Vec::<u8>::new());
        assert_eq!(s.change_for(7), Some(vec![0, 8, 0, 0, 0]));
        // The data gives the block as it is now and is the baseline from
        // then on; the scheduler goes on telling the peer.
        s.block_mut()[1] = 2;
        assert_eq!(s.give(7), [1, 2, 0, 0, 0, 0, 0, 0]);
        assert_eq!(s.change_for(7), Some(vec![0, 8, 0, 0, 0]));
        // One who was only given the data is not told by the scheduler
        // until it asks; its answer starts from what the data gave.
        assert_eq!(s.give(8), [1, 2, 0, 0, 0, 0, 0, 0]);
        s.block_mut()[2] = 3;
        assert_eq!(s.change_for(8), None);
        assert_eq!(s.ask(8), [&[0u8, 2, 0, 0, 0][..], &[1, 1, 0, 0, 0, 3], &[0, 5, 0, 0, 0]].concat());
        assert!(s.change_for(8).is_some());
        // Gone: nothing is kept of it.
        s.forget(8);
        assert_eq!(s.change_for(8), None);
        assert_eq!(s.ask(8), Vec::<u8>::new());
    }

    #[test]
    fn a_vehicle_is_told_in_the_originals_three_steps() {
        let v = small(9);
        // 1. That it is there: on the map, editable, a player's.
        let Event::AddVehicle(added) = v.added(true) else { panic!() };
        assert_eq!((added.vehicle_id, added.group_id, added.map_code), (9, 9, 1));
        assert_eq!(added.transform, v.transform);
        assert!(added.is_first_spawn && added.is_render_vehicle && added.is_editable);
        assert!(!added.is_static && !added.structure && !added.is_invulnerable);
        let Event::AddVehicle(later) = v.added(false) else { panic!() };
        assert!(!later.is_first_spawn);
        // 2. What it is made of; the client is to set it up itself.
        let data = v.data();
        assert_eq!(unpack(&data.definition).as_deref(), Some(SMALL.as_bytes()));
        assert!(data.is_first_spawn && !data.player_created && data.bins.is_empty() && data.state.is_empty());
        // 3. Its state: unchanged, its body where the vehicle is, at rest.
        let [Event::SetInitialVehicleState { vehicle_id: 9, delta }, Event::SyncVehiclePhysics { vehicle_id: 9, data }, Event::SetVehicleBodyMotionState { vehicle_id: 9, due_tick: 105, bodies }] =
            v.state(100)
        else {
            panic!()
        };
        assert!(delta.is_empty());
        let physics = VehiclePhysics::decode(&unpack(&data).unwrap(), &[(true, 0)]).unwrap();
        assert_eq!(physics, v.physics());
        assert_eq!(physics.bodies.len(), 1);
        assert_eq!(physics.bodies[0].rigid.unwrap().position, v.transform.pos);
        assert_eq!(bodies, [BodyMotion::Absolute { rotation: v.transform.rot, position: [-57.25, 24.5, 0.5] }]);
    }

    /// Event 47: every body's `local_transform` and rigid body, each
    /// followed by its components' records; the block ends before a
    /// record that is not written (a client reads it by its own copy, so a
    /// body put where a seat's record belongs would be read as that seat's
    /// and every body after it out of place).
    #[test]
    fn sync_vehicle_physics_tells_each_body_with_its_parts() {
        let two = SMALL.replace(
            "</components></body></bodies>",
            "</components></body><body unique_id=\"2\"><local_transform 30=\"3\"/><components>\
             <c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\" sc=\"6\"><vp x=\"12\" y=\"1\"/></o></c></components></body></bodies>",
        );
        let mut v = Vehicle { definition: Definition::parse(&two, None).unwrap(), ..small(4) };
        assert_eq!(v.definition.bodies.len(), 2);
        // Without the definitions nothing is known of the parts: the first
        // body, and nothing after it.
        assert_eq!(v.definition.physics_records, [[PhysicsRecord::Unknown], [PhysicsRecord::Unknown]]);
        let physics = v.physics();
        assert_eq!(physics.bodies.len(), 1);
        assert_eq!(physics.bodies[0].rigid.unwrap().position, v.pose(0).0);
        assert_eq!(physics.encode().len(), 128 + 64 + 64);
        // Bodies without parts: both, 128 bytes each.
        v.definition.physics_records = vec![Vec::new(), Vec::new()];
        assert_eq!(v.physics().encode().len(), 128 + 2 * 128);
        // A harness seat (the second component of the first body) adds its
        // rigid body after the first body's, at its cell.
        v.definition.physics_records = vec![vec![PhysicsRecord::Rigid(1)], Vec::new()];
        let physics = v.physics();
        assert_eq!(physics.encode().len(), 128 + (128 + 64) + 128);
        assert_eq!(physics.bodies[0].parts.len(), 1);
        let (centre, rotation) = v.pose(0);
        let expected = [0, 1, 2].map(|i| centre[i] + rotate(rotation, [0.0, 0.5, 0.0])[i]);
        let PartPhysics::Rigid(told) = physics.bodies[0].parts[0] else { panic!() };
        let told = told.position;
        assert!((0..3).all(|i| (told[i] - expected[i]).abs() < 1e-9), "{told:?} {expected:?}");
        // A component of a kind not known in the second body: the block
        // ends before it.
        v.definition.physics_records = vec![vec![PhysicsRecord::Rigid(1)], vec![PhysicsRecord::Unknown]];
        assert_eq!(v.physics().encode().len(), 128 + (128 + 64) + 128);
        // A winch: its cable_position, 10 nodes of 72 bytes and 9 links of
        // 28 (976 bytes, as each of the five winches of a recorded vehicle).
        v.definition.physics_records = vec![vec![PhysicsRecord::Winch { component: 0, pair: 0 }], Vec::new()];
        assert_eq!(v.physics().encode().len(), 128 + (128 + 4 + 10 * 72 + 9 * 28) + 128);
        // The classes (sub_14025BC50, sub_1402B7910, sub_1402BBB30,
        // sub_1403336F0, sub_1402E99E0, sub_1402EB560, sub_1402EF020,
        // sub_1402F5780, sub_140315A00).
        let def = |class: u32, seat_pose: u32| sw_core::definition::ComponentDefinition { class, seat_pose, ..Default::default() };
        for class in [4, 41, 40, 13, 29, 50, 51] {
            assert_eq!(PhysicsRecord::of(Some(&def(class, 0)), 3), Some(PhysicsRecord::Rigid(3)), "{class}");
        }
        assert_eq!(PhysicsRecord::of(Some(&def(1, 4)), 2), Some(PhysicsRecord::Rigid(2)));
        assert_eq!(PhysicsRecord::of(Some(&def(1, 1)), 2), None);
        for class in [0, 7, 17, 48, 5, 2] {
            assert_eq!(PhysicsRecord::of(Some(&def(class, 0)), 0), None, "{class}");
        }
        // Winches and train wheels depend on the vehicle: `of_plan`.
        assert_eq!(PhysicsRecord::of(Some(&def(20, 0)), 0), None);
        assert_eq!(PhysicsRecord::of(Some(&def(36, 0)), 0), None);
        assert_eq!(PhysicsRecord::of(None, 0), Some(PhysicsRecord::Unknown));
    }

    /// Event 47 against recordings of the original:
    ///
    /// ```text
    /// SW_GAME_ROM=<rom> SW_P47_CAPTURES=<a.jsonl>;<b.jsonl>|<folder> cargo test -p sw-server \
    ///     event_47_has_the_length_the_original_gave_it -- --nocapture
    /// ```
    ///
    /// For each `sync_vehicle_physics` of a recording, the vehicle as the
    /// original described it in its last `set_vehicle_data` (the document
    /// it wrote out again), read here with the game's definitions: the
    /// block written here must be as long as the recorded one, or - where
    /// it ends early on a record it does not write - no longer. Prints a
    /// line per vehicle (the recordings name the player: keep them out of
    /// git). `SW_P47_DEFINITIONS=<folder>,..`: folders of
    /// `vehicle-V-definition.xml` (a vehicle's `set_vehicle_data` text, for
    /// those split over several packets) with `ev47-N-vehicle-V-*.hex`
    /// beside them, whose third line ends with the block's length.
    #[test]
    fn event_47_has_the_length_the_original_gave_it() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("physics: event 47: SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut wrong_definitions = Vec::new();
        for folder in std::env::var("SW_P47_DEFINITIONS").unwrap_or_default().split([',', ';']).filter(|s| !s.is_empty()) {
            let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
            let mut entries: Vec<_> = std::fs::read_dir(folder).unwrap().filter_map(|e| e.ok().map(|e| e.path())).collect();
            entries.sort();
            for hex in entries.iter().filter(|p| p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("ev47-"))) {
                let name = hex.file_name().unwrap().to_string_lossy().into_owned();
                let Some(vehicle) = name.split("-vehicle-").nth(1).and_then(|r| r.split('-').next()) else { continue };
                let text = std::fs::read_to_string(hex).unwrap_or_default();
                let Some(recorded) = text.lines().nth(2).and_then(|l| l.split_whitespace().last()).and_then(|n| n.parse::<usize>().ok()) else { continue };
                let document = std::fs::read_to_string(std::path::Path::new(folder).join(format!("vehicle-{vehicle}-definition.xml"))).unwrap_or_default();
                let definition = Definition::parse(&document, Some(&mut catalog)).unwrap();
                let (bodies, parts) = (definition.bodies.len(), definition.physics_records.iter().flatten().count());
                // The recorded block read by the records here: every body's
                // local_transform must come out a turn (rows of length 1, the
                // fourth column 0, 0, 0, 1), which a record put on the wrong
                // body would not.
                let shape: Vec<(bool, usize)> = definition.physics_records.iter().map(|r| (true, r.len())).collect();
                let block = text.lines().nth(3).map(|h| (0..h.len() / 2).map(|i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap_or(0)).collect::<Vec<u8>>()).unwrap_or_default();
                let winches = definition.physics_records.iter().flatten().any(|r| matches!(r, PhysicsRecord::Winch { .. }));
                let turns = if winches || block.is_empty() {
                    None
                } else {
                    VehiclePhysics::decode(&block, &shape).map(|read| {
                        read.bodies.iter().all(|b| {
                            let m = b.local_transform;
                            let row = |r: usize| (m[4 * r] * m[4 * r] + m[4 * r + 1] * m[4 * r + 1] + m[4 * r + 2] * m[4 * r + 2]).sqrt();
                            (0..3).all(|r| (row(r) - 1.0).abs() < 1e-3) && [m[3], m[7], m[11]].iter().all(|v| v.abs() < 1e-6) && (m[15] - 1.0).abs() < 1e-6
                        })
                    })
                };
                let v = Vehicle { definition, ..small(vehicle.parse().unwrap_or(0)) };
                let ours = v.physics().encode().len();
                eprintln!("physics: event 47: {folder} vehicle {vehicle}: {bodies} bodies, {parts} part records: recorded {recorded} bytes, here {ours}; every body's local transform a turn where the records here put them: {turns:?}");
                if ours != recorded || turns == Some(false) {
                    wrong_definitions.push((folder.to_owned(), vehicle.to_owned(), recorded, ours));
                }
            }
        }
        assert!(wrong_definitions.is_empty(), "{wrong_definitions:?}");
        let Ok(list) = std::env::var("SW_P47_CAPTURES") else {
            eprintln!("physics: event 47: SW_P47_CAPTURES is not set: no recordings checked");
            return;
        };
        let mut files: Vec<std::path::PathBuf> = Vec::new();
        for item in list.split(';').filter(|s| !s.is_empty()) {
            let path = std::path::PathBuf::from(item);
            if path.is_dir() {
                let mut found: Vec<_> = std::fs::read_dir(&path).unwrap().filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|x| x == "jsonl")).collect();
                found.sort();
                files.extend(found);
            } else {
                files.push(path);
            }
        }
        let field = |line: &str, key: &str| -> Option<String> {
            let marker = format!("\"{key}\": ");
            let start = line.find(&marker)? + marker.len();
            let rest = &line[start..];
            let rest = rest.strip_prefix('"').unwrap_or(rest);
            let end = rest.find(['"', ',', '}'])?;
            Some(rest[..end].to_owned())
        };
        let unhex = |s: &str| (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap_or(0)).collect::<Vec<u8>>();
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let (mut same, mut shorter, mut wrong) = (0, 0, Vec::new());
        let mut seen = std::collections::BTreeSet::new();
        for file in &files {
            let text = std::fs::read_to_string(file).unwrap_or_default();
            let mut documents: sw_core::hash::HashMap<u32, String> = Default::default();
            for line in text.lines() {
                if field(line, "dir").as_deref() != Some("s2c") {
                    continue;
                }
                let Some(hex) = field(line, "hex") else { continue };
                for m in sw_proto::decode(&unhex(&hex)).messages {
                    match m {
                        sw_proto::Message::SetVehicleData(d) => {
                            if let Some(t) = unpack(&d.definition).and_then(|t| String::from_utf8(t).ok()) {
                                documents.insert(d.vehicle_id, t);
                            }
                        }
                        sw_proto::Message::Update(u) => {
                            let Some(events) = u.events.events() else { continue };
                            for e in events {
                                let Event::SyncVehiclePhysics { vehicle_id, data } = e else { continue };
                                let Some(document) = documents.get(&vehicle_id) else { continue };
                                let recorded = unpack(&data).map_or(0, |b| b.len());
                                let Ok(definition) = Definition::parse(document, Some(&mut catalog)) else { continue };
                                let ended = definition.physics_records.iter().flatten().any(|r| *r == PhysicsRecord::Unknown);
                                let (bodies, parts) = (definition.bodies.len(), definition.physics_records.iter().flatten().count());
                                // Where it ends: the components not written.
                                let unknown: Vec<String> = definition
                                    .component_plans
                                    .iter()
                                    .flatten()
                                    .filter(|c| catalog.get(&c.definition).map_or(true, |d| matches!(d.class, 20 | 36)))
                                    .map(|c| c.definition.to_string())
                                    .collect();
                                if ended && seen.insert((format!("{unknown:?}"), 0, 0)) {
                                    eprintln!("physics: event 47: ends before {unknown:?}");
                                }
                                let v = Vehicle { definition, ..small(vehicle_id) };
                                let ours = v.physics().encode().len();
                                let name = file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                                if seen.insert((name.clone(), vehicle_id, recorded)) {
                                    eprintln!(
                                        "physics: event 47: {name} vehicle {vehicle_id}: {bodies} bodies, {parts} part records{}: recorded {recorded} bytes, here {ours}",
                                        if ended { " (ends early)" } else { "" }
                                    );
                                }
                                if ours == recorded {
                                    same += 1;
                                } else if ended && ours < recorded {
                                    shorter += 1;
                                } else {
                                    wrong.push((name, vehicle_id, bodies, recorded, ours));
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        eprintln!("physics: event 47: {same} the same length, {shorter} shorter where they end early, {} wrong", wrong.len());
        assert!(wrong.is_empty(), "{wrong:?}");
    }

    /// The train wheels that write a record (`sub_1403C5B40`): of each
    /// body, the first with the largest cell z and the first with the
    /// smallest; doors and wheels each theirs; a seat only as a harness.
    #[test]
    fn the_records_of_a_bodys_components() {
        let mut catalog = Catalog::empty();
        let def = |class: u32, seat_pose: u32| sw_core::definition::ComponentDefinition { class, seat_pose, mass: 1.0, ..Default::default() };
        catalog.insert("train_wheels", def(36, 0));
        catalog.insert("door", def(13, 0));
        catalog.insert("seat", def(1, 1));
        catalog.insert("seat_harness", def(1, 4));
        catalog.insert("01_block", def(0, 0));
        let c = |d: &str, z: i32| format!("<c d=\"{d}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp z=\"{z}\"/></o></c>");
        let text = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components>{}{}{}{}{}{}{}</components></body></bodies><logic_node_links/></vehicle>",
            c("train_wheels", 3),
            c("seat", 1),
            c("train_wheels", 7),
            c("door", 2),
            c("train_wheels", -2),
            c("train_wheels", 7),
            c("seat_harness", 4),
        );
        let plan = Blueprint::parse(&text).unwrap();
        assert_eq!(
            PhysicsRecord::of_plan(&plan, &mut catalog),
            [[PhysicsRecord::Rigid(2), PhysicsRecord::Rigid(3), PhysicsRecord::Rigid(4), PhysicsRecord::Rigid(6)]]
        );
    }

    /// What a vehicle does, made of its document again, is what it did when
    /// it was spawned: without the parts that were left out of it then.
    #[test]
    fn as_built_is_as_spawned() {
        let mut catalog = crate::session::tests::definitions();
        let c = |d: &str, z: i32| format!("<c d=\"{d}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp z=\"{z}\"/></o></c>");
        let text = format!("<vehicle><bodies><body unique_id=\"1\"><components>{}{}{}{}</components></body></bodies></vehicle>", c("01_block", 0), c("seat", 0), c("seat", 1), c("01_block", 2));
        let mut definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
        assert_eq!(definition.components, 3, "one of two in a cell");
        let logic = definition.logic.take().unwrap();
        let state = VehicleState::new(definition.state.take().unwrap(), Some(&logic));
        let vehicle = Vehicle { definition, ..small(3) };
        let made = AsBuilt::make_all(&[AsBuilt::of(&vehicle, Default::default())], Some(&mut catalog)).remove(0).1.unwrap();
        assert!(made.logic == logic && made.state == Some(state));
    }

    #[test]
    fn a_body_is_told_where_its_weight_is() {
        use sw_core::definition::{ComponentDefinition, Voxel};
        let cell = |position| Voxel { position, flags: 1, shape: 0 };
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: vec![cell([0, 0, 0])], ..Default::default() });
        // Without the seat's definition the vehicle is taken as it is.
        let d = Definition::parse(SMALL, Some(&mut catalog)).unwrap();
        assert_eq!((d.centres.clone(), d.mass), (vec![[0.0; 3]], 0.0));
        assert_eq!(d.unweighed.as_deref(), Some("there is no component definition \"seat_small\""));
        assert_eq!(Definition::parse(SMALL, None).unwrap().unweighed.as_deref(), Some("the server has no component definitions"));
        // With it: a kilogram one voxel up, three more in the two voxels
        // above that.
        catalog.insert("seat_small", ComponentDefinition { class: 1, mass: 3.0, voxels: vec![cell([0, 0, 0]), cell([0, 1, 0])], ..Default::default() });
        let d = Definition::parse(SMALL, Some(&mut catalog)).unwrap();
        assert_eq!((d.centres.clone(), d.mass, d.unweighed.clone()), (vec![[0.0, (0.25 + 3.0 * 0.625) / 4.0, 0.0]], 4.0, None));

        // Standing upright, the body is that much above the vehicle's place.
        let mut v = Vehicle { definition: d, transform: Transform { pos: [10.0, 2.0, -4.0], ..Transform::default() }, ..small(3) };
        assert_eq!(v.pose(0), ([10.0, 2.53125, -4.0], [0.0, 0.0, 0.0, 1.0]));
        let physics = v.physics();
        assert_eq!(physics.transform[12..15], [10.0, 2.0, -4.0], "the vehicle itself is where it was put");
        assert_eq!(physics.bodies[0].rigid.unwrap().position, [10.0, 2.53125, -4.0]);
        let Event::SetVehicleBodyMotionState { bodies, .. } = v.at_rest(0) else { panic!() };
        assert_eq!(bodies, [BodyMotion::Absolute { rotation: [0.0, 0.0, 0.0, 1.0], position: [10.0, 2.53125, -4.0] }]);
        // A static vehicle of one body has no reference body: it is told in
        // the world's frame (the recorded beds).
        v.definition.is_static = true;
        let Event::SetVehicleBodyMotionState { bodies, .. } = v.at_rest(0) else { panic!() };
        assert_eq!(bodies, [BodyMotion::Relative { rotation: [0.0, 0.0, 0.0, 1.0], position: [10.0, 2.53125, -4.0] }]);
        v.definition.is_static = false;
        // Lying on its side - a quarter turn about z, its up along -x - the
        // weight is to the side.
        let half = std::f32::consts::FRAC_1_SQRT_2;
        v.transform.rot = [0.0, 0.0, half, half];
        let (at, turn) = v.pose(0);
        assert!((at[0] - (10.0 - 0.53125)).abs() < 1e-6 && (at[1] - 2.0).abs() < 1e-6 && at[2] == -4.0, "{at:?}");
        assert_eq!(turn, v.transform.rot);
        // A body that has a place of its own within the vehicle: moved one
        // metre along x and turned a quarter about y there.
        let mut local = IDENTITY;
        (local[0], local[2], local[8], local[10], local[12]) = (0.0, -1.0, 1.0, 0.0, 1.0);
        v.definition.bodies[0] = local;
        v.transform.rot = [0.0, 0.0, 0.0, 1.0];
        let (at, turn) = v.pose(0);
        assert_eq!(at, [11.0, 2.53125, -4.0]);
        assert!(turn[0] == 0.0 && (turn[1] - half).abs() < 1e-6 && turn[2] == 0.0 && (turn[3] - half).abs() < 1e-6, "{turn:?}");
    }

    #[test]
    fn the_matrix_is_laid_out_as_the_original_sends_it() {
        // A recorded vehicle: its add_vehicle transform and the matrix of
        // its sync_vehicle_physics.
        let t = Transform { pos: [-57.25957, 24.48356, 0.55927], rot: [0.0, 0.91355, 0.0, -0.40674] };
        let recorded = [
            [-0.66913, 0.0, 0.74314, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-0.74314, 0.0, -0.66913, 0.0],
            [-57.25957, 24.48356, 0.55927, 1.0],
        ];
        for (ours, theirs) in matrix(&t).iter().zip(recorded.iter().flatten()) {
            assert!((ours - theirs).abs() < 2e-5, "{ours} against {theirs}");
        }
    }
}
