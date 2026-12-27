//! A tracer of the drive chain of vehicles real clients sent: where
//! between a player's keys and a moving vehicle the chain breaks.
//!
//! Each `spawn-*.bin` under `SW_DUMP_DIR` (with `SW_GAME_ROM`) is put on
//! a floor, or afloat when it has water propellers and no wheels, with
//! infinite batteries (as the live world's `infinite_batteries`); somebody
//! sits in every seat and does what a player would: holds the throttle
//! (and W where there is a propeller or a wheel), turns every key, presses
//! every toggle that is off and every hotkey that is linked once, holds
//! every push button for four seconds and every lever up. Then it prints,
//! as short `vehicle ` lines, what the controls reach, what feeds the
//! parts that make torque, and at 2, 5 and 10 seconds how the torque
//! islands turn and what pushes; at the end where a producer's torque does
//! not reach anything that pushes, and why.
//!
//! One test per sample (`drive_trace_s<N>`, N its place among the files),
//! since the test script keeps only so many lines. Prints, checks nothing.

use std::collections::BTreeMap;
use sw_core::hash::{HashMap, HashSet};
use std::path::{Path, PathBuf};

use sw_core::blueprint::Blueprint;
use sw_core::definition::Catalog;
use sw_core::drive::seat::{button, feed, InputBlock};
use sw_core::drive::torque::NONE;
use sw_core::drive::BodyFrame;
use sw_core::logic::{Kind, Logic, NUMBER, ON_OFF};
use sw_proto::Transform;

use crate::physics::Physics;
use crate::vehicle::{Definition, Vehicle};

/// The sample at `index` among the files, unless it is the same as one
/// before it.
fn load(index: usize) -> Option<(PathBuf, Catalog, Blueprint, Definition)> {
    let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
        eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing traced");
        return None;
    };
    let rom = PathBuf::from(rom);
    let mut catalog = Catalog::new(rom.join("data/definitions"));
    let mut files: Vec<PathBuf> = std::fs::read_dir(&dump).into_iter().flatten().flatten().map(|e| e.path()).collect();
    files.retain(|p| p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("spawn-") && n.to_string_lossy().ends_with(".bin")));
    files.sort();
    let mut seen = HashSet::default();
    for (at, file) in files.iter().enumerate() {
        let sent = std::fs::read(file).ok()?;
        if !seen.insert(sent.len()) || at != index {
            continue;
        }
        eprintln!("vehicle s{index} is {}", file.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned()));
        let read = sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))).ok()?;
        let plan = Blueprint::parse(&read.xml).ok()?;
        if std::env::var("SW_TRACE_PANELS").is_ok() || index_wants_scripts(index) {
            for (at, _) in read.xml.match_indices("d=\"instrument_display\"").take(3) {
                let text = &read.xml[at..];
                let end = text.find("</c>").unwrap_or(text.len());
                // The displays' kinds, names and channels only.
                let mut shown = String::new();
                for (d, _) in text[..end].match_indices("<display_") {
                    let tag: String = text[d..].chars().take_while(|c| *c != '>').collect();
                    shown.push_str(&tag.replace("display_", "d"));
                    shown.push(' ');
                }
                eprintln!("vehicle s{index} panel: {}", shown.chars().take(280).collect::<String>());
            }
        }
        let definition = Definition::parse(&read.xml, Some(&mut catalog)).ok()?;
        return Some((rom, catalog, plan, definition));
    }
    None
}

/// The game's presets the tracer is run on as well, as samples 100 on.
const PRESETS: [&str; 8] = [
    "preset_tractor.xml",
    "preset_helicopter.xml",
    "starter_boat.xml",
    "data/missions/dlc_weapons_ai/vehicle_72.xml",
    "data/missions/dlc_weapons_ai/vehicle_80.xml",
    "data/missions/dlc_weapons_ai/vehicle_9.xml",
    "missile_laser.xml",
    "space_rocket.xml",
];

fn load_preset(file: &str) -> Option<(PathBuf, Catalog, Blueprint, Definition)> {
    let rom = PathBuf::from(std::env::var("SW_GAME_ROM").ok()?);
    let mut catalog = Catalog::new(rom.join("data/definitions"));
    let path = if file.starts_with("data/") { rom.join(file) } else { rom.join("data/preset_vehicles_advanced").join(file) };
    let text = String::from_utf8_lossy(&std::fs::read(path).ok()?).into_owned();
    let plan = Blueprint::parse(&text).ok()?;
    let definition = Definition::parse(&text, Some(&mut catalog)).ok()?;
    Some((rom, catalog, plan, definition))
}

/// Names counted: "a x3, b".
#[derive(Default)]
struct Tally(BTreeMap<String, usize>);

impl Tally {
    fn add(&mut self, name: impl Into<String>) {
        *self.0.entry(name.into()).or_default() += 1;
    }

    fn show(&self) -> String {
        if self.0.is_empty() {
            return "none".into();
        }
        let mut all: Vec<(&String, &usize)> = self.0.iter().collect();
        all.sort_by(|a, b| b.1.cmp(a.1));
        all.iter().map(|(n, c)| if **c > 1 { format!("{n} x{c}") } else { (*n).clone() }).collect::<Vec<_>>().join(", ")
    }
}

/// The lines of a vehicle, each at most so long, each starting with the
/// same words.
fn say(head: &str, items: &[String], most_lines: usize) {
    let mut line = String::new();
    let mut lines = 0;
    for item in items {
        if !line.is_empty() && line.len() + item.len() > 230 {
            eprintln!("{head}: {line}");
            lines += 1;
            line.clear();
            if lines == most_lines {
                return;
            }
        }
        if !line.is_empty() {
            line.push_str("; ");
        }
        line.push_str(item);
    }
    if !line.is_empty() {
        eprintln!("{head}: {line}");
    }
}

/// Short names of the game's definitions, for lines that have to be short.
fn short(name: &str) -> String {
    let mut s = name.to_owned();
    for (from, to) in [("modular_engine_", "me_"), ("microprocessor", "mc"), ("button_", "b_"), ("propeller", "prop"), ("_advanced", "_adv")] {
        s = s.replace(from, to);
    }
    s
}

/// What the vehicle's nodes are: which component has a node at a voxel,
/// and the voxels of each component's nodes, by kind and direction.
struct Nodes {
    owner: HashMap<([i32; 3], u32, bool), String>,
    links: Vec<sw_core::blueprint::Link>,
    /// Each microprocessor's slots, in its order: voxel, kind, gives.
    chips: Vec<Vec<([i32; 3], u32, bool)>>,
}

impl Nodes {
    fn of(plan: &Blueprint, catalog: &mut Catalog) -> Nodes {
        let mut owner = HashMap::default();
        let mut chips = Vec::new();
        for (b, body) in plan.bodies.iter().enumerate() {
            for (c, component) in body.components.iter().enumerate() {
                let Ok(kind) = catalog.get(&component.definition) else { continue };
                // A microprocessor's nodes are its own, where it is turned
                // to and not mirrored.
                if kind.class == sw_core::definition::CLASS_MICROPROCESSOR {
                    let Some(inside) = plan.chip(b, c) else { continue };
                    let chip = sw_core::chip::Chip::new(inside);
                    let (m, p) = (&component.rotation, &component.position);
                    let mut slots = Vec::new();
                    for slot in chip.slots() {
                        let [x, y, z] = slot.position;
                        let voxel = [p[0] + m[0] * x + m[3] * y + m[6] * z, p[1] + m[1] * x + m[4] * y + m[7] * z, p[2] + m[2] * x + m[5] * y + m[8] * z];
                        owner.entry((voxel, slot.kind, slot.is_output)).or_insert_with(|| format!("mc{}", chips.len()));
                        slots.push((voxel, slot.kind, slot.is_output));
                    }
                    chips.push(slots);
                    continue;
                }
                for node in &kind.nodes {
                    owner.entry((component.place(node.position), node.kind, node.is_output)).or_insert_with(|| short(&component.definition));
                }
            }
        }
        Nodes { owner, links: plan.links.clone(), chips }
    }

    /// The voxels of a component's nodes of a kind and direction, in their
    /// order.
    fn voxels(plan: &Blueprint, catalog: &mut Catalog, (b, c): (u32, u32), kind: u32, output: bool) -> Vec<[i32; 3]> {
        let component = &plan.bodies[b as usize].components[c as usize];
        let Ok(definition) = catalog.get(&component.definition) else { return Vec::new() };
        definition.nodes.iter().filter(|n| n.kind == kind && n.is_output == output).map(|n| component.place(n.position)).collect()
    }

    /// What feeds an input at `voxel`.
    fn feeders(&self, voxel: [i32; 3], kind: u32) -> Vec<String> {
        self.links
            .iter()
            .filter(|l| l.kind == kind && l.to == voxel)
            .map(|l| self.owner.get(&(l.from, kind, true)).cloned().unwrap_or_else(|| "nothing".into()))
            .collect()
    }

    /// What an output at `voxel` feeds.
    fn reached(&self, voxel: [i32; 3], kind: u32) -> Vec<String> {
        self.links
            .iter()
            .filter(|l| l.kind == kind && l.from == voxel)
            .map(|l| self.owner.get(&(l.to, kind, false)).cloned().unwrap_or_else(|| "nothing".into()))
            .collect()
    }
}

/// Where each part of the drive is in the vehicle's document.
#[derive(Default)]
struct Places {
    seats: Vec<(u32, u32)>,
    motors: Vec<(u32, u32)>,
    engines: Vec<(u32, u32)>,
    wheels: Vec<(u32, u32)>,
    propellers: Vec<(u32, u32)>,
    rotors: Vec<(u32, u32)>,
    gears: Vec<(u32, u32)>,
    jets: Vec<(u32, u32)>,
    modules: Vec<(u32, u32)>,
}

impl Places {
    fn of(logic: &Logic) -> Places {
        let mut p = Places::default();
        for part in logic.parts() {
            let at = (part.body, part.component);
            match part.kind {
                Kind::Seat { .. } => p.seats.push(at),
                Kind::Motor { .. } => p.motors.push(at),
                Kind::Engine { .. } => p.engines.push(at),
                Kind::Wheel { .. } => p.wheels.push(at),
                Kind::Propeller { .. } => p.propellers.push(at),
                Kind::Rotor { .. } => p.rotors.push(at),
                Kind::Gear { .. } => p.gears.push(at),
                Kind::Jet { .. } => p.jets.push(at),
                Kind::Module { .. } => p.modules.push(at),
                _ => {}
            }
        }
        p
    }
}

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

/// Which component fills each cell of each body.
fn cells(plan: &Blueprint, catalog: &mut Catalog) -> Vec<HashMap<[i32; 3], u32>> {
    plan.bodies
        .iter()
        .map(|body| {
            let mut cells = HashMap::default();
            for (c, component) in body.components.iter().enumerate() {
                let Ok(kind) = catalog.get(&component.definition) else { continue };
                for voxel in &kind.voxels {
                    cells.entry(component.place(voxel.position)).or_insert(c as u32);
                }
            }
            cells
        })
        .collect()
}

fn name(plan: &Blueprint, (b, c): (u32, u32)) -> String {
    short(&plan.bodies[b as usize].components[c as usize].definition)
}

/// Where the origin of the vehicle's grid is as body `b` carries it.
fn frame_of(vehicle: &Vehicle, b: u32) -> BodyFrame {
    let (centre, rot) = vehicle.pose(b as usize);
    let c = vehicle.definition.centres.get(b as usize).copied().unwrap_or([0.0; 3]).map(f64::from);
    let turned = crate::vehicle::rotate(rot, c);
    BodyFrame::new([0, 1, 2].map(|i| centre[i] - turned[i]), rot, [0.0; 3], [0.0; 3], 0.0)
}

/// The thrust a propeller or rotor gave in its last tick: what it lost of
/// its speed, times its inertia, 1500 and its efficiency.
fn thrust(before: f32, after: f32, inertia: f32, efficiency: f32) -> f32 {
    (before * 0.9999 - after) * inertia * 1500.0 * efficiency
}

/// The samples whose scripts are looked into while a break is sought.
fn index_wants_scripts(index: usize) -> bool {
    [1, 2].contains(&index)
}

/// What a player's controls are to reach, put straight into the inputs of
/// the parts that make torque, past whatever logic stands before them: every
/// motor's and engine's throttle full, every clutch in, every fuel and air
/// manifold open, starters held while `starting`. What the logic linked
/// there is overwritten each tick, after the links carried it.
fn force(logic: &mut Logic, starting: bool) {
    let d = logic.drive().clone();
    let (bools, numbers, _) = logic.values_mut();
    for m in d.motors.iter().filter(|m| !m.generator) {
        numbers[m.axis as usize] = 1.0;
    }
    for e in &d.engines {
        numbers[e.axis as usize] = 1.0;
        bools[e.starter as usize] = starting;
    }
    for g in d.gears.iter().filter(|g| g.kind == 0) {
        numbers[g.input as usize] = 1.0;
    }
    use sw_core::drive::modular::{AIR, CLUTCHES, INTAKE, STARTER};
    for m in &d.modular.modules {
        match m.kind {
            STARTER => bools[m.bool_in as usize] = starting,
            k if k == INTAKE || k == AIR || CLUTCHES.contains(&k) => numbers[m.float_in as usize] = 1.0,
            _ => {}
        }
    }
}

fn trace(index: usize, forced: bool) {
    let loaded = match index.checked_sub(100) {
        Some(preset) => load_preset(PRESETS[preset]),
        None => load(index),
    };
    let Some((_rom, mut catalog, plan, mut definition)) = loaded else { return };
    let head = format!("vehicle s{index}{}", if forced { "f" } else { "" });
    let nodes = Nodes::of(&plan, &mut catalog);
    let Some(mut logic) = definition.logic.take() else {
        eprintln!("{head}: no logic");
        return;
    };
    logic.set_infinite_batteries(true);
    let places = Places::of(&logic);
    let d = logic.drive();
    let afloat = d.wheels.is_empty() && !d.propellers.is_empty();
    let hull = definition.hull.clone().expect("a hull");
    let pieces = definition.assembly.as_ref().map_or(1, |a| a.pieces.len());
    let radios = logic.signals().iter().filter(|s| matches!(s, sw_core::logic::signal::Signal::Radio(_))).count();
    let starters = d.modular.modules.iter().filter(|m| m.kind == sw_core::drive::modular::STARTER).count();
    eprintln!(
        "{head}: {} bodies, {pieces} piece(s), {:.0} kg, {}; seats {}, motors {}, engines {}, modules {} ({} crank groups, {starters} starters), props {}, rotors {}, wheels {}, gears {}, jets {}, rockets {}, radios {radios}; {} torque islands",
        plan.bodies.len(),
        hull.mass,
        if afloat { "afloat" } else { "on a floor" },
        d.seats.len(),
        d.motors.len(),
        d.engines.len(),
        d.modular.modules.len(),
        d.modular.e.len(),
        d.propellers.len(),
        d.rotors.len(),
        d.wheels.len(),
        d.gears.len(),
        d.jet_parts.len(),
        d.rockets.len(),
        d.net.islands.len(),
    );

    // What the controls reach.
    let mut controls: BTreeMap<String, Tally> = BTreeMap::new();
    let mut buttons: Vec<(u32, [i32; 3], bool)> = Vec::new();
    for part in logic.parts() {
        let Kind::Button(b) = part.kind else { continue };
        let kind = ["push", "toggle", "key", "lock", "lever", "keypad", "keypad"].get(b.kind as usize).copied().unwrap_or("?");
        let at = (part.body, part.component);
        let mut reach = Tally::default();
        for kind_of in [ON_OFF, NUMBER] {
            for voxel in Nodes::voxels(&plan, &mut catalog, at, kind_of, true) {
                nodes.reached(voxel, kind_of).into_iter().for_each(|r| reach.add(r));
            }
        }
        let entry = controls.entry(kind.to_owned()).or_default();
        if reach.0.is_empty() {
            entry.add("(nothing)");
        }
        for (n, c) in reach.0 {
            *entry.0.entry(n).or_default() += c;
        }
        buttons.push((b.kind, plan.bodies[part.body as usize].components[part.component as usize].position, b.button_is_on));
    }
    let lines: Vec<String> = controls.iter().map(|(k, t)| format!("{k}({}) -> {}", buttons.iter().filter(|b| ["push", "toggle", "key", "lock", "lever"].get(b.0 as usize) == Some(&k.as_str())).count(), t.show())).collect();
    if !forced {
        say(&format!("{head} controls"), &lines, 3);
    }
    // The seats: which axes and hotkeys are linked, and to what.
    let mut hotkeys_linked: Vec<u32> = Vec::new();
    for (s, &at) in places.seats.iter().enumerate() {
        let mut items = Vec::new();
        let numbers = Nodes::voxels(&plan, &mut catalog, at, NUMBER, true);
        for (n, voxel) in numbers.iter().enumerate() {
            let reach = nodes.reached(*voxel, NUMBER);
            if !reach.is_empty() {
                let label = if n < 2 { format!("look{}", n) } else { format!("axis{}", n - 1) };
                let mut t = Tally::default();
                reach.into_iter().for_each(|r| t.add(r));
                items.push(format!("{label}->{}", t.show()));
            }
        }
        let bools = Nodes::voxels(&plan, &mut catalog, at, ON_OFF, true);
        for (n, voxel) in bools.iter().enumerate() {
            let reach = nodes.reached(*voxel, ON_OFF);
            if !reach.is_empty() {
                let label = match n {
                    0 => "occupied".to_owned(),
                    1 => "trigger".to_owned(),
                    n => {
                        hotkeys_linked.push(n as u32 - 2);
                        format!("hk{}", n - 1)
                    }
                };
                let mut t = Tally::default();
                reach.into_iter().for_each(|r| t.add(r));
                items.push(format!("{label}->{}", t.show()));
            }
        }
        for voxel in Nodes::voxels(&plan, &mut catalog, at, sw_core::logic::COMPOSITE, true) {
            let reach = nodes.reached(voxel, sw_core::logic::COMPOSITE);
            if !reach.is_empty() {
                let mut t = Tally::default();
                reach.into_iter().for_each(|r| t.add(r));
                items.push(format!("composite->{}", t.show()));
            }
        }
        if items.is_empty() {
            items.push("nothing linked".into());
        }
        let takes = logic.drive().seats[s].params.takes_input();
        if !forced && takes {
            say(&format!("{head} seat {s} {}", name(&plan, at)), &items, 2);
        }
    }
    hotkeys_linked.sort();
    hotkeys_linked.dedup();

    // What feeds the parts that make torque, and the pitch of what pushes.
    let mut feeds: Vec<String> = Vec::new();
    let mut watch: Vec<usize> = Vec::new();
    let mut fed =|what: &str, at: &[(u32, u32)], kind: u32, nth: usize, catalog: &mut Catalog| {
        let mut by: BTreeMap<String, Tally> = BTreeMap::new();
        for &p in at {
            let voxels = Nodes::voxels(&plan, catalog, p, kind, false);
            let t = by.entry(name(&plan, p)).or_default();
            match voxels.get(nth) {
                Some(v) => {
                    let f = nodes.feeders(*v, kind);
                    if f.is_empty() {
                        t.add("-");
                    }
                    watch.extend(f.iter().filter_map(|f| f.strip_prefix("mc")).filter_map(|k| k.parse::<usize>().ok()));
                    f.into_iter().for_each(|f| t.add(f));
                }
                None => t.add("no node"),
            }
        }
        for (n, t) in by {
            feeds.push(format!("{n} {what}<-[{}]", t.show()));
        }
    };
    let pitched: Vec<(u32, u32)> = places.propellers.iter().zip(&logic.drive().propellers).filter(|(_, p)| p.pitch.is_some()).map(|(p, _)| *p).collect();
    fed("pitch", &pitched, NUMBER, 0, &mut catalog);
    let motors: Vec<(u32, u32)> = places.motors.iter().zip(&logic.drive().motors).filter(|(_, m)| !m.generator).map(|(p, _)| *p).collect();
    fed("thr", &motors, NUMBER, 0, &mut catalog);
    fed("thr", &places.engines, NUMBER, 0, &mut catalog);
    fed("start", &places.engines, ON_OFF, 0, &mut catalog);
    let modules = &logic.drive().modular.modules;
    use sw_core::drive::modular::{AIR, CLUTCHES, INTAKE, STARTER};
    let of_kind = |kinds: &[u32]| -> Vec<(u32, u32)> { places.modules.iter().zip(modules).filter(|(_, m)| kinds.contains(&m.kind)).map(|(p, _)| *p).collect() };
    fed("start", &of_kind(&[STARTER]), ON_OFF, 0, &mut catalog);
    fed("thr", &of_kind(&[INTAKE, AIR]), NUMBER, 0, &mut catalog);
    fed("press", &of_kind(&CLUTCHES), NUMBER, 0, &mut catalog);
    let gears = &logic.drive().gears;
    let clutches: Vec<(u32, u32)> = places.gears.iter().zip(gears).filter(|(_, g)| g.kind == 0).map(|(p, _)| *p).collect();
    let boxes: Vec<(u32, u32)> = places.gears.iter().zip(gears).filter(|(_, g)| g.kind == 1).map(|(p, _)| *p).collect();
    fed("in", &clutches, NUMBER, 0, &mut catalog);
    fed("shift", &boxes, ON_OFF, 0, &mut catalog);
    fed("in0", &places.rotors, NUMBER, 0, &mut catalog);
    fed("in2", &places.rotors, NUMBER, 2, &mut catalog);
    fed("on", &places.jets, ON_OFF, 0, &mut catalog);
    fed("thr", &places.jets, NUMBER, 0, &mut catalog);
    if !forced {
        say(&format!("{head} feeds"), &feeds, 4);
    }
    // The microprocessors: what is in them, and their scripts' errors.
    let chips = logic.chips();
    if !chips.is_empty() && !forced {
        let scripts: usize = chips.iter().map(|c| c.scripts().len()).sum();
        let errors: Vec<String> = chips.iter().flat_map(|c| c.scripts()).filter_map(|s| s.error()).map(|e| e.chars().take(90).collect()).take(2).collect();
        eprintln!("{head} mcs: {} with {scripts} script(s), {} loose link(s); errors: {}", chips.len(), logic.loose_links, if errors.is_empty() { "none".into() } else { errors.join(" | ") });
    }
    // Why what makes or takes torque is in no island: what its torque
    // faces meet, in its own body and in the others.
    let d = logic.drive();
    let mut loose: Vec<(u32, u32)> = Vec::new();
    let joined = |slot: u32| d.net.slots.get(slot as usize).is_some_and(|s| s.joined());
    loose.extend(places.motors.iter().zip(&d.motors).filter(|(_, m)| !joined(m.slot)).map(|(p, _)| *p));
    loose.extend(places.engines.iter().zip(&d.engines).filter(|(_, m)| !joined(m.slot)).map(|(p, _)| *p));
    loose.extend(places.propellers.iter().zip(&d.propellers).filter(|(_, m)| !joined(m.slot)).map(|(p, _)| *p));
    loose.extend(places.rotors.iter().zip(&d.rotors).filter(|(_, m)| !joined(m.slot)).map(|(p, _)| *p));
    loose.extend(places.wheels.iter().zip(&d.wheels).filter(|(_, m)| !joined(m.slot)).map(|(p, _)| *p));
    if !loose.is_empty() && !forced {
        let cells = cells(&plan, &mut catalog);
        let mut why = Tally::default();
        for &(b, c) in &loose {
            let component = &plan.bodies[b as usize].components[c as usize];
            let Ok(kind) = catalog.get(&component.definition) else { continue };
            for surface in kind.surfaces.iter().filter(|s| s.shape == 3 && s.trans_type == 1) {
                let to = component.place(facing(surface.orientation));
                let towards = [0, 1, 2].map(|i| to[i] - component.position[i]);
                let at = component.place(surface.position);
                let cell = [0, 1, 2].map(|i| at[i] + towards[i]);
                let mine = cells[b as usize].get(&cell).map_or("nothing".to_owned(), |c| name(&plan, (b, *c)));
                let others: Vec<String> = (0..plan.bodies.len() as u32).filter(|o| *o != b).filter_map(|o| cells[o as usize].get(&cell).map(|c| format!("b{o} {}", name(&plan, (o, *c))))).collect();
                why.add(format!("{} b{b} meets {mine}{}", name(&plan, (b, c)), if others.is_empty() { String::new() } else { format!(" (other bodies: {})", others.join(",")) }));
            }
        }
        let items: Vec<String> = why.show().split(", ").map(str::to_owned).collect();
        say(&format!("{head} unjoined faces"), &items, 3);
    }

    // In the world.
    let lo = f64::from(hull.bounds.0[1]) * 0.25;
    let (mut physics, floor) = if afloat {
        (Physics::new(None, Vec::new()), None)
    } else {
        let floor = crate::physics::tests::floored(&format!("trace{index}"), 20.0);
        (Physics::new(Some(floor.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]), Some(floor))
    };
    let y = if afloat { 1.0 } else { 20.0 - lo + 0.3 };
    let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, y, 0.0], ..Transform::default() }, definition, logic: Some(logic), ..crate::vehicle::tests::small(3) }];
    assert!(physics.add(&mut vehicles[0]));
    let logic = vehicles[0].logic.as_mut().unwrap();
    let seats = logic.drive().seats.len() as u32;
    for s in 0..seats {
        logic.occupy(s, true);
    }
    let d = logic.drive();
    let keys = if !d.propellers.is_empty() || !d.wheels.is_empty() { button::UP | button::THROTTLE_UP } else { button::THROTTLE_UP };
    let mut last = vehicles[0].transform.pos;
    let start = last;
    let mut stopped_at: Vec<(usize, u32)> = Vec::new();
    for tick in 1..=600u32 {
        let logic = vehicles[0].logic.as_mut().unwrap();
        let mut held = if tick >= 60 { keys } else { 0 };
        if (60..66).contains(&tick) {
            for k in hotkeys_linked.iter().copied().chain(0..6) {
                held |= 1 << (button::HOTKEY_SHIFT + k);
            }
        }
        for s in 0..seats {
            if let Some(input) = logic.seat_input(s) {
                feed(&InputBlock { buttons: [held, 0], ..InputBlock::default() }, false, input);
            }
        }
        for &(kind, voxel, on) in &buttons {
            match (kind, tick) {
                // Keys held for two seconds; toggles that are off pressed
                // once; push buttons held four seconds; levers pushed up.
                (2, 60) | (0, 60) => _ = logic.press(voxel, [0.5, 0.0, 0.0], true, false),
                (2, 180) | (0, 300) => _ = logic.press(voxel, [0.5, 0.0, 0.0], false, false),
                (1, 60) if !on => _ = logic.press(voxel, [0.5, 0.0, 0.0], true, false),
                (4, 60) => _ = logic.press(voxel, [0.5, 0.0, 0.0], true, false),
                (4, 420) => _ = logic.press(voxel, [0.5, 0.0, 0.0], false, false),
                _ => {}
            }
        }
        physics.tick_logic(&mut vehicles, tick);
        for (k, chip) in vehicles[0].logic.as_ref().unwrap().chips().iter().enumerate() {
            if chip.scripts().iter().any(|s| s.error().is_some()) && !stopped_at.iter().any(|(c, _)| *c == k) {
                stopped_at.push((k, tick));
            }
        }
        if forced {
            force(vehicles[0].logic.as_mut().unwrap(), (60..300).contains(&tick));
        }
        let pushed: [f32; 3] = vehicles[0].logic.as_ref().unwrap().drive().pushes().iter().fold([0.0; 3], |s, p| [s[0] + p.force[0], s[1] + p.force[1], s[2] + p.force[2]]);
        physics.step(&mut vehicles, tick);
        if [120, 300, 600].contains(&tick) {
            let v = &vehicles[0];
            let pos = v.transform.pos;
            let secs = if tick == 120 { 2.0 } else if tick == 300 { 3.0 } else { 5.0 };
            let moved = [0, 1, 2].map(|i| (pos[i] - last[i]) as f32 / secs);
            last = pos;
            let body = BodyFrame::new([0.0; 3], v.transform.rot, [0.0; 3], [0.0; 3], 0.0);
            let lean = f64::from(body.axes[1][1]).clamp(-1.0, 1.0).acos();
            let fwd = sw_core::drive::dot(moved, body.axes[2]);
            let horizontal = (pushed[0] * pushed[0] + pushed[2] * pushed[2]).sqrt();
            let push_fwd = sw_core::drive::dot(pushed, body.axes[2]);
            let drive = v.logic.as_ref().unwrap().drive();
            eprintln!(
                "{head} t{}: speed {:.2} m/s (along its z {fwd:+.2}, up {:+.2}), {:.1} m from start, height {:.2}, lean {lean:.2}; pushes up {:.0} N, level {horizontal:.0} N (along z {push_fwd:+.0}); ticked {}",
                tick / 60,
                sw_core::drive::length(moved),
                moved[1],
                ((pos[0] - start[0]).powi(2) + (pos[2] - start[2]).powi(2)).sqrt(),
                pos[1] - y,
                pushed[1],
                drive.ticked()
            );
            // What the world pushes back with: contacts by kind, newtons
            // over the last step, total and level.
            let mut kinds: BTreeMap<&str, (usize, f64, f64)> = BTreeMap::new();
            for (core, other, i, _) in physics.touching(v.id) {
                let key = match (core, other) {
                    (true, false) => "wheel cores on ground",
                    (true, true) => "wheel cores on bodies",
                    (false, false) => "hull on ground",
                    (false, true) => "hull on bodies",
                };
                let e = kinds.entry(key).or_default();
                e.0 += 1;
                e.1 += (i[0] * i[0] + i[1] * i[1] + i[2] * i[2]).sqrt() * 60.0;
                e.2 += f64::from(sw_core::drive::dot([i[0] as f32, i[1] as f32, i[2] as f32], body.axes[2])) * 60.0;
            }
            let wheel_info = {
                let logic = v.logic.as_ref().unwrap();
                let d = logic.drive();
                let braked = d.wheels.iter().filter(|w| logic.on_off(w.brake) || logic.number(w.variable_brake) > 0.0).count();
                let rims: Vec<f32> = d.wheels.iter().map(|w| 2.0 * std::f32::consts::PI * w.params.radius * w.state.rotation_speed).collect();
                let mean = if rims.is_empty() { 0.0 } else { rims.iter().map(|r| r.abs()).sum::<f32>() / rims.len() as f32 };
                format!("wheels braked {braked}/{}, mean rim speed {mean:.2} m/s", d.wheels.len())
            };
            // The pieces that bear on what is not a wheel, heaviest first.
            let mut by_piece: BTreeMap<usize, (usize, f64, f64)> = BTreeMap::new();
            for (k, core, _, i, at) in physics.touching_pieces(v.id) {
                if !core {
                    let e = by_piece.entry(k).or_default();
                    e.0 += 1;
                    e.1 += (i[0] * i[0] + i[1] * i[1] + i[2] * i[2]).sqrt() * 60.0;
                    e.2 = e.2.min(at[1]);
                }
            }
            let mut heavy: Vec<(usize, (usize, f64, f64))> = by_piece.into_iter().collect();
            heavy.sort_by(|a, b| b.1 .1.total_cmp(&a.1 .1));
            let heavy: Vec<String> = heavy.iter().take(5).map(|(k, (n, total, low))| format!("piece {k}: {n} contact(s) {:.0} kN, lowest at y {low:+.2}", total / 1000.0)).collect();
            if !heavy.is_empty() {
                eprintln!("{head} t{} hull contacts by piece: {}", tick / 60, heavy.join("; "));
            }
            let contacts: Vec<String> = kinds.iter().map(|(k, (n, total, along))| format!("{k} {n} ({:.0} kN, along z {:+.0} kN)", total / 1000.0, along / 1000.0)).collect();
            eprintln!("{head} t{} world: {}; {wheel_info}", tick / 60, if contacts.is_empty() { "no contacts".into() } else { contacts.join(", ") });
            report(&head, tick / 60, v, &plan, &places, tick == 600);
        }
    }
    if let Some(floor) = floor {
        std::fs::remove_dir_all(&floor).ok();
    }
    // The scripts' worst calls over the run, in Lua VM instructions observed by the hook.
    {
        let chips = vehicles[0].logic.as_ref().unwrap().chips();
        let mut worst: Vec<(i64, usize, bool)> = chips.iter().enumerate().flat_map(|(k, c)| c.scripts().iter().map(move |s| (s.worst_call(), k, s.error().is_some()))).collect();
        worst.sort_by(|a, b| b.0.cmp(&a.0));
        if !worst.is_empty() {
            let top: Vec<String> = worst.iter().take(4).map(|(w, k, e)| format!("mc{k} {w}{}", if *e { " (stopped)" } else { "" })).collect();
            eprintln!("{head} scripts' worst calls (instructions): {}; stopped {}", top.join(", "), worst.iter().filter(|w| w.2).count());
        }
    }
    // The microprocessors that feed the drive: what each has at its slots,
    // and what feeds its inputs.
    if index >= 100 {
        watch.extend(0..nodes.chips.len());
    }
    // Looked at first, whatever they feed.
    watch.splice(0..0, EXTRA_WATCH.iter().copied());
    let mut seen = HashSet::default();
    watch.retain(|k| seen.insert(*k));
    let logic = vehicles[0].logic.as_ref().unwrap();
    for &k in watch.iter().take(if forced { 0 } else { 2 }) {
        let (Some(chip), Some(slots)) = (logic.chips().get(k), nodes.chips.get(k)) else { continue };
        let places = chip.places();
        let mut rank = [0u32; 3];
        let (mut ins, mut outs) = (Vec::new(), Vec::new());
        for &(voxel, kind, output) in slots {
            let of = match kind {
                ON_OFF => 0,
                NUMBER => 1,
                _ => 2,
            };
            let at = places[of] + rank[of];
            rank[of] += 1;
            let value = match of {
                0 => format!("{}", logic.on_off(at) as u8),
                1 => format!("{:.2}", logic.number(at)),
                _ => {
                    let c = logic.composite(at);
                    let odd: Vec<usize> = (0..c.numbers.len()).filter(|i| !c.numbers[*i].is_finite()).collect();
                    format!("c{:.2?}{}", &c.numbers[..4], if odd.is_empty() { String::new() } else { format!("!{odd:?}") })
                }
            };
            if output {
                outs.push(value);
            } else {
                let from = nodes.feeders(voxel, kind);
                ins.push(format!("{value}<{}", if from.is_empty() { "-".to_owned() } else { from.join("+") }));
            }
        }
        let stopped = stopped_at.iter().find(|(c, _)| *c == k).map_or(String::new(), |(_, t)| format!(", a script stopped at tick {t}"));
        say(&format!("{head} mc{k} ({} script(s){stopped})", chip.scripts().len()), &[format!("in [{}]", ins.join(" ")), format!("out [{}]", outs.join(" "))], 2);
        // For finding what a script waits for: where it sets its first
        // on/off output. (Printed only, for whoever reads the trace.)
        for (n, c) in chip.script_inputs().iter().enumerate() {
            eprintln!("{head} mc{k} script {n} reads bools {:b}, numbers {:.2?}", c.bools, &c.numbers[..10]);
        }
        if std::env::var("SW_TRACE_SCRIPTS").is_ok() || index_wants_scripts(index) {
            for script in chip.scripts() {
                let text = String::from_utf8_lossy(script.source()).replace(['\n', '\r', '\t'], " ");
                eprintln!("{head} mc{k} script of {} bytes", text.len());
                if index == 1 {
                    let chars: Vec<char> = text.chars().collect();
                    for (n, piece) in chars.chunks(200).enumerate() {
                        eprintln!("{head} mc{k} text {n}: {}", piece.iter().collect::<String>());
                    }
                }
                let mut found: Vec<usize> = ["start=t", "sb(1", "start=", "gb("].iter().flat_map(|p| text.match_indices(p).map(|(at, _)| at).take(2)).collect();
                found.sort();
                found.dedup_by(|a, b| a.abs_diff(*b) < 200);
                for at in found.into_iter().take(6) {
                    let from = text[..at].char_indices().rev().nth(60).map_or(0, |(i, _)| i);
                    let window: String = text[from..].chars().take(240).collect();
                    eprintln!("{head} mc{k} script: {window}");
                }
            }
        }
    }
}

/// How the drive stands: producers, consumers, and at the end the breaks.
fn report(head: &str, second: u32, v: &Vehicle, plan: &Blueprint, places: &Places, last: bool) {
    let logic = v.logic.as_ref().unwrap();
    let d = logic.drive();
    let net = &d.net;
    let turns = |rps: f32| rps.abs() > 0.1;
    // Producers.
    let mut items = Vec::new();
    let mut seats = d.seats.iter().filter(|s| s.params.takes_input());
    let first = seats.next();
    let more = seats.count();
    let seat_line = first.map(|s| format!("seat axes {:.2?} hk {:b} (+{more} seats)", &s.state.output[..4], s.state.hotkeys & 0x3f));
    let motors: Vec<_> = d.motors.iter().filter(|m| !m.generator).collect();
    if !motors.is_empty() {
        let running = motors.iter().filter(|m| turns(m.state.rotations_per_second)).count();
        let thr = motors.iter().map(|m| logic.number(m.axis)).fold(0.0f32, |a, t| a.max(t.abs()));
        let rps = motors.iter().map(|m| m.state.rotations_per_second.abs()).fold(0.0f32, f32::max);
        items.push(format!("motors {running}/{} turn, |thr| max {thr:.2}, rps max {rps:.1}", motors.len()));
    }
    if !d.engines.is_empty() {
        let e: Vec<String> = d.engines.iter().map(|e| format!("{:.1}rps thr {:.2} st {}", e.state.rps, logic.number(e.axis), logic.on_off(e.starter) as u8)).collect();
        items.push(format!("engines [{}]", e.join(", ")));
    }
    if !d.modular.e.is_empty() {
        let e: Vec<String> = d.modular.e.iter().take(8).map(|e| format!("{:.1}", e.rps)).collect();
        let m = &d.modular;
        let st: Vec<String> = m.modules.iter().filter(|x| x.kind == sw_core::drive::modular::STARTER).map(|x| format!("{}", logic.on_off(x.bool_in) as u8)).collect();
        let cl: Vec<String> = m.modules.iter().filter(|x| sw_core::drive::modular::CLUTCHES.contains(&x.kind)).take(8).map(|x| format!("{:.2}/{}", x.clutch, if net.slots.get(x.torque as usize).is_some_and(|s| s.joined()) { "j" } else { "-" })).collect();
        let thr: Vec<String> = m.m.iter().take(8).map(|g| format!("{:.2}", g.thr_fuel)).collect();
        items.push(format!("crank rps [{}], starters on [{}], fuel thr [{}], clutches [{}]", e.join(" "), st.join(""), thr.join(" "), cl.join(" ")));
    }
    if !d.jets.is_empty() {
        let r: Vec<String> = d.jets.iter().map(|c| format!("{:.1}", c.parts.iter().map(|p| p.rps).fold(0.0f32, f32::max))).collect();
        items.push(format!("jet chains rps max [{}]", r.join(" ")));
    }
    // Consumers.
    let mut consumers: Vec<String> = Vec::new();
    // The speed a propeller or rotor had before its load: its island's.
    let before = |slot: u32, own: f32| net.slots.get(slot as usize).filter(|s| s.joined()).map_or(own, |s| s.flow);
    let frames: HashMap<u32, BodyFrame> = places.propellers.iter().chain(&places.rotors).map(|(b, _)| (*b, frame_of(v, *b))).collect();
    if !d.propellers.is_empty() {
        let mut wet = 0;
        let mut sum = 0.0;
        let mut turning = 0;
        let (mut ahead, mut astern, mut along) = (0, 0, 0.0f32);
        let nose = BodyFrame::new([0.0; 3], v.transform.rot, [0.0; 3], [0.0; 3], 0.0).axes[2];
        for (p, at) in d.propellers.iter().zip(&places.propellers) {
            let frame = &frames[&at.0];
            let h = sw_core::drive::propeller::place(&p.params, frame)[1];
            wet += usize::from(h < 0.0);
            turning += usize::from(turns(p.state.prop_vel));
            let t = thrust(before(p.slot, p.state.render_rotation_vel), p.state.prop_vel, p.params.inertia, p.params.efficiency);
            let pitch = (p.state.blade_pitch + p.state.collective).clamp(-1.0, 1.0);
            let pushed = sw_core::drive::scale(frame.turn(p.params.direction), t.abs() * if pitch >= 0.0 { 1.0 } else { -1.0 } * t.signum());
            let z = sw_core::drive::dot(pushed, nose);
            if z > 1.0 {
                ahead += 1;
            } else if z < -1.0 {
                astern += 1;
            }
            along += z;
            sum += t;
        }
        // One that turns fastest, in full.
        if let Some((p, at)) = d.propellers.iter().zip(&places.propellers).max_by(|a, b| a.0.state.prop_vel.abs().total_cmp(&b.0.state.prop_vel.abs())) {
            let slot = net.slots.get(p.slot as usize).copied().unwrap_or_default();
            let h = sw_core::drive::propeller::place(&p.params, &frames[&at.0])[1];
            consumers.push(format!(
                "fastest prop b{}: flow {:.3} vel {:.3} render {:.3} pitch {:.2}+{:.2} inflow {:.2} I {} blades {} adv {:.2} eff {:.3}/{:.2} water {} h {h:.2} slot mass {:.1} demand {:.2}",
                at.0,
                slot.flow,
                p.state.prop_vel,
                p.state.render_rotation_vel,
                p.state.blade_pitch,
                p.state.collective,
                p.state.inflow,
                p.params.inertia,
                p.params.blades,
                p.params.advance,
                p.params.blade_efficiency,
                p.params.efficiency,
                p.params.water,
                slot.mass,
                slot.demand
            ));
        }
        let rps = d.propellers.iter().map(|p| p.state.prop_vel.abs()).fold(0.0f32, f32::max);
        let negative = d.propellers.iter().filter(|p| p.state.prop_vel < -0.1).count();
        let pitches: Vec<f32> = d.propellers.iter().map(|p| (p.state.blade_pitch + p.state.collective).clamp(-1.0, 1.0)).collect();
        let (low, high) = pitches.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(*p), b.max(*p)));
        consumers.push(format!(
            "props {turning}/{} turn ({negative} backwards, max {rps:.1}), pitch {low:.2}..{high:.2}, {wet} under water, thrust ~{sum:.0} N, along its z {along:+.0} N ({ahead} ahead, {astern} astern)",
            d.propellers.len()
        ));
    }
    if !d.rotors.is_empty() {
        let mut sum = 0.0;
        let r: Vec<String> = d
            .rotors
            .iter()
            .zip(&places.rotors)
            .map(|(r, at)| {
                let h = sw_core::flight::rotor::place(&r.params, &frames[&at.0])[1];
                let t = thrust(before(r.slot, r.state.render_rotation_vel), r.state.prop_vel, r.params.inertia, r.params.efficiency);
                sum += t;
                format!("{:.1}/{:+.2}/{}{:.0}", r.state.prop_vel, r.taken[2], if h < 0.0 { "w" } else { "" }, t)
            })
            .collect();
        consumers.push(format!("rotors (rps/coll/thrust) [{}] sum ~{sum:.0} N", r.join(" ")));
    }
    if !d.wheels.is_empty() {
        let turning = d.wheels.iter().filter(|w| turns(w.state.rotation_speed)).count();
        consumers.push(format!("wheels {turning}/{} turn", d.wheels.len()));
    }
    // What pushes first: it is what the lines are for.
    let producers = items.split_off(0);
    let mut items = Vec::new();
    items.extend(consumers);
    items.extend(producers);
    items.extend(seat_line);
    if !last {
        items.truncate(1);
    }
    say(&format!("{head} t{second} chain"), &items, 3);
    if !last {
        return;
    }
    breaks(head, logic, plan, places, v.definition.assembly.as_deref());
}

/// Where a producer's torque does not get to what pushes: the torque
/// islands joined by bridges (gearboxes, clutches, joints) into groups,
/// each with what makes torque on it and what takes it.
fn breaks(head: &str, logic: &Logic, plan: &Blueprint, places: &Places, assembly: Option<&sw_core::joint::Assembly>) {
    let d = logic.drive();
    let net = &d.net;
    let islands = net.islands.len();
    let mut producers: Vec<Vec<(String, bool)>> = vec![Vec::new(); islands];
    let mut consumers: Vec<Vec<(String, bool)>> = vec![Vec::new(); islands];
    let mut loose_producers = Tally::default();
    let mut loose_consumers = Tally::default();
    let turns = |rps: f32| rps.abs() > 0.1;
    let mut put = |slot: u32, what: String, running: bool, producer: bool| {
        let island = net.slots.get(slot as usize).map_or(NONE, |s| s.island);
        match (island == NONE, producer) {
            (true, true) => loose_producers.add(what),
            (true, false) => loose_consumers.add(what),
            (false, true) => producers[island as usize].push((what, running)),
            (false, false) => consumers[island as usize].push((what, running)),
        }
    };
    for (m, at) in d.motors.iter().zip(&places.motors) {
        put(m.slot, name(plan, *at), turns(m.state.rotations_per_second), !m.generator);
    }
    for (e, at) in d.engines.iter().zip(&places.engines) {
        put(e.slot, name(plan, *at), turns(e.state.rps), true);
    }
    for (m, at) in d.modular.modules.iter().zip(&places.modules) {
        if sw_core::drive::modular::CLUTCHES.contains(&m.kind) {
            let running = m.e != NONE && turns(d.modular.e[m.e as usize].rps);
            put(m.torque, name(plan, *at), running, true);
        }
    }
    for (j, at) in d.jet_parts.iter().zip(&places.jets) {
        if net.slots.get(j.slot as usize).is_some_and(|s| s.joined()) {
            put(j.slot, name(plan, *at), turns(d.jets[j.chain as usize].parts[j.part as usize].rps), true);
        }
    }
    for (p, at) in d.propellers.iter().zip(&places.propellers) {
        put(p.slot, name(plan, *at), turns(p.state.prop_vel), false);
    }
    for (r, at) in d.rotors.iter().zip(&places.rotors) {
        put(r.slot, name(plan, *at), turns(r.state.prop_vel), false);
    }
    for (w, at) in d.wheels.iter().zip(&places.wheels) {
        put(w.slot, name(plan, *at), turns(w.state.rotation_speed), false);
    }
    // Groups of islands, by every bridge; and by those that hold now.
    let mut group: Vec<usize> = (0..islands).collect();
    fn find(set: &mut [usize], mut at: usize) -> usize {
        while set[at] != at {
            set[at] = set[set[at]];
            at = set[at];
        }
        at
    }
    let mut weak: Vec<String> = Vec::new();
    let gear_of: HashMap<u32, usize> = d.gears.iter().enumerate().flat_map(|(g, gear)| gear.slots.map(|s| (s, g))).collect();
    for (s, slot) in net.slots.iter().enumerate() {
        if slot.partner == NONE || slot.island == NONE {
            continue;
        }
        let other = net.slots[slot.partner as usize].island;
        if other == NONE {
            continue;
        }
        let (x, y) = (find(&mut group, slot.island as usize), find(&mut group, other as usize));
        group[x.max(y)] = x.min(y);
        if slot.factor <= 0.001 && (s as u32) < slot.partner {
            let what = gear_of.get(&(s as u32)).map_or("joint".to_owned(), |g| name(plan, places.gears[*g]));
            weak.push(format!("{what} I{}-I{other} holds {:.3}", slot.island, slot.factor));
        }
    }
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..islands {
        groups.entry(find(&mut group, i)).or_default().push(i);
    }
    // Each group said once, those alike counted.
    let mut alike: BTreeMap<String, (usize, String)> = BTreeMap::new();
    for members in groups.values() {
        let (mut p, mut c) = (Tally::default(), Tally::default());
        let (mut p_run, mut c_run) = (0, 0);
        for &i in members {
            for (n, r) in &producers[i] {
                p.add(n.clone());
                p_run += usize::from(*r);
            }
            for (n, r) in &consumers[i] {
                c.add(n.clone());
                c_run += usize::from(*r);
            }
        }
        if p.0.is_empty() && c.0.is_empty() {
            continue;
        }
        let verdict = match (p.0.is_empty(), c.0.is_empty(), p_run > 0, c_run > 0) {
            (true, _, _, _) => "NO PRODUCER",
            (_, true, _, _) => "NO CONSUMER",
            (_, _, false, _) => "producer stands",
            (_, _, true, false) => "BREAK: producer runs, consumer stands",
            _ => "turns",
        };
        let key = format!("{verdict}: {} island(s), makes [{}], takes [{}]", members.len(), p.show(), c.show());
        let rps: Vec<String> = members.iter().map(|i| format!("{:.1}", net.islands[*i].rps)).collect();
        let entry = alike.entry(key).or_insert((0, format!("{p_run} running, {c_run} turning, rps [{}]", rps.join(" "))));
        entry.0 += 1;
    }
    let items: Vec<String> = alike.iter().map(|(k, (n, ex))| format!("{}{k} ({ex})", if *n > 1 { format!("{n} x ") } else { String::new() })).collect();
    say(&format!("{head} groups"), &items, 6);
    if !loose_producers.0.is_empty() || !loose_consumers.0.is_empty() {
        eprintln!("{head} unjoined: makes torque into no shaft [{}]; takes from no shaft [{}]", loose_producers.show(), loose_consumers.show());
    }
    if !weak.is_empty() {
        weak.truncate(8);
        say(&format!("{head} bridges that hold nothing"), &weak, 2);
    }
    // Rotors and propellers on bodies other than the main one: they push
    // the piece they are on.
    if let Some(a) = assembly {
        let main = a.piece_of[a.reference];
        let off = |at: &[(u32, u32)]| at.iter().filter(|(b, _)| a.piece_of.get(*b as usize).is_some_and(|p| *p != main)).count();
        let (p, r, w) = (off(&places.propellers), off(&places.rotors), off(&places.wheels));
        if p + r + w > 0 {
            let masses: Vec<String> = places
                .rotors
                .iter()
                .chain(&places.propellers)
                .filter_map(|(b, _)| a.piece_of.get(*b as usize))
                .filter(|p| **p != main)
                .map(|p| format!("p{p} {:.0}", a.pieces[*p].hull.mass))
                .take(12)
                .collect();
            eprintln!(
                "{head} off the main piece (p{main} of {}, {:.0} kg): props {p}, rotors {r}, wheels {w}; their pieces weigh [{}] kg",
                a.pieces.len(),
                a.pieces[main].hull.mass,
                masses.join(" ")
            );
        }
    }
}

/// A rotorcraft among the samples (`SW_TRACE_ROTOR`, the sample's index; 1
/// when not set) run as a pilot would: its engines started with their
/// clutches out, the clutches let in over two seconds from the fifth, and
/// then its rotors' collectives (their third inputs) at `collective` from
/// the tenth second. Every half second: the crank groups, the islands, each
/// rotor (speed, pitch, whether in a compartment, its pushes on its body),
/// how high the vehicle is and how fast it climbs.
fn rotorcraft(index: usize, collective: f32) {
    let Some((_rom, _catalog, _plan, mut definition)) = load(index) else { return };
    let head = format!("vehicle rotorcraft s{index} at {collective:+.1}");
    let Some(mut logic) = definition.logic.take() else { return };
    logic.set_infinite_batteries(true);
    let hull = definition.hull.clone().expect("a hull");
    let floor = crate::physics::tests::floored(&format!("rotorcraft{index}"), 20.0);
    let mut physics = Physics::new(Some(floor.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
    let y = 20.0 - f64::from(hull.bounds.0[1]) * 0.25 + 0.3;
    let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, y, 0.0], ..Transform::default() }, definition, logic: Some(logic), ..crate::vehicle::tests::small(3) }];
    assert!(physics.add(&mut vehicles[0]));
    eprintln!("{head}: {:.0} kg, {} rotor(s), {} crank group(s), {} motor(s)", hull.mass, vehicles[0].logic.as_ref().unwrap().drive().rotors.len(), vehicles[0].logic.as_ref().unwrap().drive().modular.e.len(), vehicles[0].logic.as_ref().unwrap().drive().motors.len());
    {
        let d = vehicles[0].logic.as_ref().unwrap().drive();
        let places = Places::of(vehicles[0].logic.as_ref().unwrap());
        for (g, at) in d.gears.iter().zip(&places.gears) {
            let slots = g.slots.map(|s| d.net.slots.get(s as usize).map(|s| (s.island, s.factor)));
            eprintln!("{head} gear {}: kind {} gears {:?} slots (island, factor) {slots:?}", name(&_plan, *at), g.kind, g.gears);
        }
        for (r, at) in d.rotors.iter().zip(&places.rotors) {
            eprintln!("{head} rotor {}: island {:?} blade_pitch {} blades {} inertia {} advance {:.2} rotation_speed {} cyclic {} couple {}", name(&_plan, *at), d.net.slots.get(r.slot as usize).map(|s| s.island), r.state.blade_pitch, r.params.blades, r.params.inertia, r.params.advance, r.params.rotation_speed, r.params.cyclic, r.params.couple);
        }
    }
    let mut last = y;
    for tick in 1..=1500u32 {
        physics.tick_logic(&mut vehicles, tick);
        {
            let logic = vehicles[0].logic.as_mut().unwrap();
            let d = logic.drive().clone();
            let (bools, numbers, _) = logic.values_mut();
            use sw_core::drive::modular::{AIR, CLUTCHES, INTAKE, STARTER};
            let clutch = ((f64::from(tick) / 60.0 - 5.0) / 2.0).clamp(0.0, 1.0) as f32;
            for m in &d.modular.modules {
                match m.kind {
                    STARTER => bools[m.bool_in as usize] = (60..300).contains(&tick),
                    k if k == INTAKE || k == AIR => numbers[m.float_in as usize] = 1.0,
                    k if CLUTCHES.contains(&k) => numbers[m.float_in as usize] = clutch,
                    _ => {}
                }
            }
            for e in &d.engines {
                numbers[e.axis as usize] = 1.0;
                bools[e.starter as usize] = (60..300).contains(&tick);
            }
            for m in d.motors.iter().filter(|m| !m.generator) {
                numbers[m.axis as usize] = 1.0;
            }
            for g in d.gears.iter().filter(|g| g.kind == 0) {
                numbers[g.input as usize] = clutch;
            }
            if tick >= 600 {
                for r in &d.rotors {
                    let at = r.inputs as usize + if r.params.cyclic { 2 } else { 0 };
                    numbers[at] = collective;
                    if r.params.cyclic {
                        numbers[r.inputs as usize] = 0.0;
                        numbers[r.inputs as usize + 1] = 0.0;
                    }
                }
            }
        }
        let d = vehicles[0].logic.as_ref().unwrap().drive();
        let mut rotor_up = vec![0.0f32; d.rotors.len()];
        let pushed: f32 = d.pushes().iter().map(|p| p.force[1]).sum();
        physics.step(&mut vehicles, tick);
        let pos = vehicles[0].transform.pos;
        let climb = (pos[1] - last) * 60.0;
        last = pos[1];
        if tick % 30 == 0 {
            let d = vehicles[0].logic.as_ref().unwrap().drive();
            for (i, r) in d.rotors.iter().enumerate() {
                let slot = d.net.slots.get(r.slot as usize).copied().unwrap_or_default();
                let lost = slot.flow * 0.9999 - r.state.prop_vel;
                rotor_up[i] = lost * r.params.inertia * 1500.0 * r.params.efficiency;
            }
            let rotors: Vec<String> = d
                .rotors
                .iter()
                .zip(&rotor_up)
                .map(|(r, t)| format!("{:.2}rps p{:.2} I{:.0} {}{:.0}N", r.state.prop_vel, r.state.pitch(), r.params.inertia, if r.inside { "INSIDE " } else { "" }, t))
                .collect();
            eprintln!(
                "{head} {:.1}s: y {:+.2} climb {:+.2} m/s; cranks {:.2?} clutches {:.2?}; islands {:.2?}; rotors [{}]; pushes up {pushed:.0} N",
                f64::from(tick) / 60.0,
                pos[1] - y,
                climb,
                d.modular.e.iter().map(|e| e.rps).collect::<Vec<_>>(),
                d.modular.modules.iter().filter(|m| sw_core::drive::modular::CLUTCHES.contains(&m.kind)).map(|m| m.clutch).collect::<Vec<_>>(),
                d.net.islands.iter().map(|i| i.rps).collect::<Vec<_>>(),
                rotors.join(", ")
            );
        }
    }
    std::fs::remove_dir_all(&floor).ok();
}

#[test]
fn drive_trace_rotorcraft() {
    for collective in [0.1, 0.5] {
        rotorcraft(1, collective);
    }
}

macro_rules! samples {
    ($($name:ident $forced:ident $index:literal),*) => {
        $(
            #[test]
            fn $name() {
                trace($index, false);
            }

            /// The same with the producers' inputs forced ([`force`]).
            #[test]
            fn $forced() {
                trace($index, true);
            }
        )*
    };
}

samples!(
    drive_trace_s0 drive_force_s0 0,
    drive_trace_s1 drive_force_s1 1,
    drive_trace_s2 drive_force_s2 2,
    drive_trace_s3 drive_force_s3 3,
    drive_trace_s4 drive_force_s4 4,
    drive_trace_s5 drive_force_s5 5,
    drive_trace_s6 drive_force_s6 6,
    drive_trace_s7 drive_force_s7 7,
    drive_trace_p0 drive_force_p0 100,
    drive_trace_p1 drive_force_p1 101,
    drive_trace_p2 drive_force_p2 102,
    drive_trace_m72 drive_force_m72 103,
    drive_trace_m80 drive_force_m80 104,
    drive_trace_m9 drive_force_m9 105
);

/// The game's tractor where the original's recording of it was driven
/// (`reference/notes/ground_truth.md`, `preset_tractor_drive`): on the
/// starting island, sat in as a client sits, its key held three seconds,
/// then W. Every second: the seat, the motors, the wheels.
#[test]
fn drive_trace_tractor_on_its_island() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let rom = PathBuf::from(rom);
    let mut catalog = Catalog::new(rom.join("data/definitions"));
    let mut text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_tractor.xml")).unwrap()).into_owned();
    // Without the frames by its front wheels, to see what they cost.
    while TRACTOR_WITHOUT_FRAMES {
        let Some(at) = text.find("<c d=\"door_frame_straight\"") else { break };
        let end = at + text[at..].find("</c>").unwrap() + 4;
        text.replace_range(at..end, "");
    }
    let mut definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
    let mut logic = definition.logic.take();
    let mut wheels_line = String::new();
    if let (Some(hull), Some(l)) = (definition.hull.as_ref(), logic.as_ref()) {
        wheels_line = format!(
            "physics: tractor hull wheels {:.3?}; ray wheels' cores at {:.3?}",
            hull.wheels.iter().map(|w| (w.centre, w.radius)).collect::<Vec<_>>(),
            l.drive().wheels.iter().map(|w| w.params.seat).collect::<Vec<_>>()
        );
    }
    if std::env::var("SW_TRACE_FREE").is_ok() || TRACTOR_FREE {
        logic.iter_mut().for_each(|l| l.set_infinite_batteries(true));
    }
    // On the island where the original drove it, or on a flat floor as
    // far under it as the yard is.
    let (transform, mut physics) = if TRACTOR_FLOOR {
        let floor = crate::physics::tests::floored("tractor-island", 20.0);
        let transform = Transform { pos: [0.0, 20.0 + 27.946033 - 23.79, 0.0], ..Transform::default() };
        (transform, Physics::new(Some(floor), vec![(0, 0, "data/tiles/yard.xml".to_owned())]))
    } else {
        let tiles = vec![(0, -1, "data/tiles/island11.xml".to_owned()), (0, 0, "data/tiles/island12.xml".to_owned())];
        (Transform { pos: [-50.565155, 27.946033, -0.520383], ..Transform::default() }, Physics::new(Some(rom), tiles))
    };
    let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(9) }];
    assert!(physics.add(&mut vehicles[0]));
    let mut seat = None;
    let from = std::cell::Cell::new([0.0f64; 3]);
    for tick in 1..=1500u32 {
        let logic = vehicles[0].logic.as_mut().unwrap();
        match tick {
            480 => {
                seat = logic.seat_at(0, [0, 5, -1]);
                logic.occupy(seat.expect("the seat"), true);
            }
            540 => _ = logic.press([1, 6, 1], [0.0; 3], true, false),
            720 => _ = logic.press([1, 6, 1], [0.0; 3], false, false),
            _ => {}
        }
        let keys = if tick > 900 { button::UP } else { 0 };
        if let Some(input) = seat.and_then(|s| logic.seat_input(s)) {
            feed(&InputBlock { buttons: [keys, 0], ..InputBlock::default() }, false, input);
        }
        physics.tick_logic(&mut vehicles, tick);
        physics.step(&mut vehicles, tick);
        if tick == 900 {
            from.set(vehicles[0].transform.pos);
        }
        if tick == 900 && TRACTOR_GROUND {
            let p = vehicles[0].transform.pos;
            for dx in [-1.25, -0.75, 0.0, 0.75, 1.25] {
                let row: Vec<String> = (0..20).map(|k| physics.ground_under(p[0] + dx, p[2] - 1.0 + 0.5 * f64::from(k), p[1] + 5.0).map_or("-".into(), |h| format!("{:.2}", h - 23.68))).collect();
                eprintln!("vehicle tractor ground x{dx:+} from z-1 by 0.5: {}", row.join(" "));
            }
        }
        if tick % 60 == 0 && (900..=1260).contains(&tick) {
            let body = BodyFrame::new([0.0; 3], vehicles[0].transform.rot, [0.0; 3], [0.0; 3], 0.0);
            let local = |w: [f64; 3]| [0, 1, 2].map(|a| (sw_core::drive::dot(w.map(|v| v as f32), body.axes[a]) * 60.0).round());
            let c: Vec<String> = physics.touching(9).iter().map(|(core, other, i, at)| format!("{}{} {:?} at {:.2?}", if *core { "core" } else { "hull" }, if *other { "/body" } else { "" }, local(*i), at)).collect();
            say(&format!("vehicle tractor t{} contacts (N, body axes)", tick / 60), &c, 2);
            if tick == 1080 {
                // What of the tractor is where its hull touches.
                let centre = vehicles[0].definition.hull.as_ref().unwrap().centre;
                let plan = Blueprint::parse(&text).unwrap();
                for (_, _, _, at) in physics.touching(9) {
                    let p = [0, 1, 2].map(|i| centre[i] + at[i]);
                    let near: Vec<String> = plan.bodies[0]
                        .components
                        .iter()
                        .filter(|c| {
                            let Ok(kind) = catalog.get(&c.definition) else { return false };
                            kind.voxels.iter().any(|v| {
                                let q = c.place(v.position);
                                (0..3).all(|i| (f64::from(q[i]) * 0.25 - p[i]).abs() <= 0.2)
                            })
                        })
                        .map(|c| format!("{}@{:?}", c.definition, c.position))
                        .collect();
                    eprintln!("vehicle tractor hull touches at grid {:.2?} (centre {:.2?}): {}", p, centre, near.join(" "));
                }
            }
        }
        if tick == 1200 {
            let v = &vehicles[0];
            let d = v.logic.as_ref().unwrap().drive();
            let body = BodyFrame::new([0.0; 3], v.transform.rot, [0.0; 3], [0.0; 3], 0.0);
            for (k, (_, p)) in d.pushes_on_bodies().enumerate() {
                let rel = [0, 1, 2].map(|i| (p.at[i] - v.transform.pos[i]) as f32);
                let local = |w: [f32; 3]| [0, 1, 2].map(|a| (sw_core::drive::dot(w, body.axes[a]) * 100.0).round() / 100.0);
                eprintln!("vehicle tractor push {k}: force (body axes) {:?} at {:?}", local(p.force).map(|f| f.round()), local(rel));
            }
            for w in &d.wheels {
                eprintln!("vehicle tractor wheel at {:?} axle {:?} rim {} spin_rev {} rps {:.2}", w.params.hub, w.params.axle, w.params.rim, w.params.spin_reversed, w.state.rotation_speed);
            }
        }
        if tick % 60 == 0 && (900..=1260).contains(&tick) {
            let v = &vehicles[0];
            let logic = v.logic.as_ref().unwrap();
            let d = logic.drive();
            let p = v.transform.pos;
            let f = from.get();
            eprintln!(
                "vehicle tractor t{}: moved {:.2} m, y {:.2}, crank {:.1}; motors (thr, rps, level) {:.2?}; wheels (rps, hit, brake, steer) {:.2?}; pushes (f, at x, z) {:?}",
                tick / 60,
                ((p[0] - f[0]).powi(2) + (p[2] - f[2]).powi(2)).sqrt(),
                p[1],
                d.modular.e.first().map_or(0.0, |e| e.rps),
                d.motors.iter().filter(|m| !m.generator).map(|m| (logic.number(m.axis), m.state.rotations_per_second, d.power.held_level(m.electric))).collect::<Vec<_>>(),
                d.wheels.iter().map(|w| (w.state.rotation_speed, w.state.hit_distance, logic.on_off(w.brake), w.state.steering_rotation)).collect::<Vec<_>>(),
                d.pushes_on_bodies().map(|(_, p)| [p.force[0].round(), p.force[1].round(), p.force[2].round(), ((p.at[0] - v.transform.pos[0]) * 10.0).round() as f32 / 10.0, ((p.at[2] - v.transform.pos[2]) * 10.0).round() as f32 / 10.0]).collect::<Vec<_>>()
            );
        }
    }
    eprintln!("{wheels_line}");
}

/// The tractor's electric networks: which component's node is in which,
/// and the wires that end on no node.
#[test]
fn drive_trace_tractor_wiring() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let rom = PathBuf::from(rom);
    let mut catalog = Catalog::new(rom.join("data/definitions"));
    let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_tractor.xml")).unwrap()).into_owned();
    let plan = Blueprint::parse(&text).unwrap();
    let wiring = sw_core::drive::power::Wiring::of(&plan, &mut catalog);
    let mut nets: BTreeMap<u32, Vec<String>> = BTreeMap::new();
    for (b, body) in plan.bodies.iter().enumerate() {
        for (c, component) in body.components.iter().enumerate() {
            for k in 0..4 {
                let slot = wiring.slot(b, c, k);
                if slot == sw_core::drive::power::NONE {
                    break;
                }
                let net = wiring.grid.slots[slot as usize].net;
                nets.entry(net).or_default().push(format!("{}#{k}@{:?}", short(&component.definition), component.position));
            }
        }
    }
    for (net, members) in nets {
        say(&format!("vehicle tractor net {}", if net == sw_core::drive::power::NONE { "none".to_owned() } else { net.to_string() }), &members, 3);
    }
    let nodes = Nodes::of(&plan, &mut catalog);
    let loose: Vec<String> = plan.links.iter().filter(|l| l.kind == 4).filter(|l| !nodes.owner.contains_key(&(l.from, 4, true)) && !nodes.owner.contains_key(&(l.from, 4, false)) || !nodes.owner.contains_key(&(l.to, 4, false)) && !nodes.owner.contains_key(&(l.to, 4, true))).map(|l| format!("{:?}->{:?}", l.from, l.to)).collect();
    say("vehicle tractor wires on no node", &loose, 2);
}

/// The tractor's diagnostic with infinite batteries: what its drive does
/// when the electricity is taken out of the question.
const TRACTOR_FREE: bool = false;

/// The state blocks the original sent of a vehicle in a recording
/// (`state` lines of a trajectory under `SW_TRUTH`, written by
/// `tools/extract_trajectory.py`), read with our layout of that vehicle,
/// beside what our physics has at the same ticks with the same inputs:
/// the torque and engine islands, the motors and generators (throttle,
/// speed, charge), the batteries. Prints, checks nothing but that the
/// blocks are as long as our layout.
#[test]
fn drive_trace_original_states() {
    let (Ok(rom), Ok(truth)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_TRUTH")) else { return };
    let rom = PathBuf::from(rom);
    let mut files: Vec<PathBuf> = std::fs::read_dir(&truth).into_iter().flatten().flatten().map(|e| e.path()).collect();
    files.sort();
    for path in files {
        let Ok(text) = std::fs::read_to_string(&path) else { continue };
        let lines: Vec<Vec<&str>> = text.lines().map(|l| l.split(' ').collect()).collect();
        let get = |key: &str| lines.iter().find(|w| w[0] == key).map(|w| w[1..].join(" "));
        let (Some(name), Some(file)) = (get("scenario"), get("file")) else { continue };
        let states: Vec<(u32, Vec<u8>)> = lines
            .iter()
            .filter(|w| w[0] == "state" && w.len() == 5)
            .filter_map(|w| Some((w[1].parse().ok()?, (0..w[4].len() / 2).map(|i| u8::from_str_radix(&w[4][2 * i..2 * i + 2], 16).unwrap_or(0)).collect())))
            .collect();
        // The test aircraft (`aircraft_files.rs`) come with their files
        // beside the trajectories, captured with infinite batteries.
        let air = name.starts_with("air_");
        if states.is_empty() || !(air || PRESETS.iter().any(|p| file.ends_with(p))) || !(air || STATE_SCENARIOS.iter().any(|s| name.contains(s))) {
            continue;
        }
        let head = format!("vehicle {name}");
        let at = if air { Path::new(&truth).join(Path::new(&file).file_name().unwrap_or_default()) } else { rom.join(&file) };
        let whole = String::from_utf8_lossy(&std::fs::read(at).unwrap()).into_owned();
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        // The original cuts a document whose bodies are not all joined into
        // a vehicle per group, each with a state of its own: read each
        // block with the layout of the group it is as long as. Ours below
        // is the first vehicle, run beside the others.
        let groups = group_documents(&whole, &Blueprint::parse(&whole).unwrap(), &mut catalog);
        let doc = first_document(&whole, &mut catalog);
        let plan = Blueprint::parse(&doc).unwrap();
        let layout = match sw_core::state::Layout::of(&doc, &plan, &mut catalog) {
            Ok(layout) => layout,
            Err(e) => {
                eprintln!("{head}: no layout: {e:?}");
                continue;
            }
        };
        if groups.len() > 1 {
            let sizes: Vec<usize> = groups.iter().map(|(_, l)| l.block.len()).collect();
            let lengths: BTreeMap<usize, usize> = states.iter().fold(BTreeMap::new(), |mut m, (_, b)| {
                *m.entry(b.len()).or_default() += 1;
                m
            });
            eprintln!("{head}: {} group(s) laid out as {sizes:?} bytes (whole {}); the original's blocks by length {lengths:?}", groups.len(), layout.block.len());
            for (g, (bodies, group_layout)) in groups.iter().enumerate() {
                for (tick, block) in states.iter().filter(|(_, b)| b.len() == group_layout.block.len()).step_by(4).take(6) {
                    let rockets: Vec<String> = group_layout.islands.iter().filter(|i| i.kind == sw_core::state::Network::Rocket).map(|i| format!("{}/{}", u32::from_le_bytes(block[i.at + 4..i.at + 8].try_into().unwrap()), u32::from_le_bytes(block[i.at + 12..i.at + 16].try_into().unwrap()))).collect();
                    let torque: Vec<String> = group_layout.islands.iter().filter(|i| i.kind == sw_core::state::Network::Torque).map(|i| format!("{:.2}", f32::from_le_bytes(block[i.at..i.at + 4].try_into().unwrap()))).collect();
                    eprintln!("{head} group {g} (bodies {bodies:?}) t{tick}: rockets (capacity/burned) {rockets:?} torque {torque:?}");
                }
            }
        }
        let states: Vec<(u32, Vec<u8>)> = states.into_iter().filter(|(_, b)| b.len() == layout.block.len()).collect();
        if states.is_empty() {
            eprintln!("{head}: no block of the original is as long as our layout ({} bytes)", layout.block.len());
            continue;
        }
        let f32_at = |b: &[u8], at: usize| f32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        // Our run with the same inputs, the original's first motion at our
        // tick 1.
        let first = lines.iter().find(|w| w[0] == "motion").and_then(|w| w[1].parse::<u32>().ok()).unwrap();
        let spawn: Vec<f64> = get("spawn").unwrap().split(' ').map(|v| v.parse().unwrap()).collect();
        let tiles: Vec<(i32, i32, String)> = lines.iter().filter(|w| w[0] == "tile").map(|w| (w[1].parse().unwrap(), w[2].parse().unwrap(), w[3].to_owned())).collect();
        let transform = Transform { pos: [spawn[12], spawn[13], spawn[14]], ..Transform::default() };
        let mut vehicles: Vec<Vehicle> = Definition::cut(&whole, Some(&mut catalog))
            .unwrap()
            .into_iter()
            .enumerate()
            .map(|(n, mut definition)| {
                let mut logic = definition.logic.take();
                if air {
                    logic.iter_mut().for_each(|l| l.set_infinite_batteries(true));
                }
                Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(9 + n as u32) }
            })
            .collect();
        let mut physics = Physics::new(Some(rom.clone()), tiles);
        assert!(physics.add(&mut vehicles[0]));
        for vehicle in &mut vehicles[1..] {
            physics.add(vehicle);
        }
        let inputs: Vec<(u32, Vec<&str>)> = lines.iter().filter(|w| w[0] == "input").map(|w| (w[1].parse::<u32>().unwrap() + 1 - first, w[2..].to_vec())).collect();
        let (mut seat, mut keys) = (None, 0u64);
        let last = states.last().unwrap().0 + 1 - first;
        let mut ours: HashMap<u32, String> = HashMap::default();
        for tick in 1..=last {
            let logic = vehicles[0].logic.as_mut().unwrap();
            for (_, w) in inputs.iter().filter(|(t, _)| *t == tick) {
                let n = |i: usize| w[i].parse::<i32>().unwrap();
                match w[0] {
                    "seat" => {
                        seat = logic.seat_at(n(1) as u32, [n(2), n(3), n(4)]);
                        if let Some(s) = seat {
                            logic.occupy(s, true);
                        }
                    }
                    "unseat" => {
                        if let Some(s) = seat.take() {
                            logic.occupy(s, false);
                        }
                    }
                    "press" => _ = logic.press([n(2), n(3), n(4)], [0.0; 3], n(5) != 0, false),
                    "buttons" => keys = w[1].parse().unwrap(),
                    _ => {}
                }
            }
            if let Some(input) = seat.and_then(|s| logic.seat_input(s)) {
                feed(&InputBlock { buttons: [keys, 0], ..InputBlock::default() }, false, input);
            }
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if states.iter().any(|(t, _)| *t + 1 - first == tick) {
                let d = vehicles[0].logic.as_ref().unwrap().drive();
                let logic = vehicles[0].logic.as_ref().unwrap();
                let charge = |slot: u32| d.power.slots.get(slot as usize).map_or(-1.0, |s| s.p_charge);
                ours.insert(
                    tick,
                    format!(
                        "at {:.2?} rotors {:.3?} rockets {:?} torque {:.2?} engine {:.2?} motors {:.2?} cells {:.3?} wheels (rps, var brake, brake) {:.2?}",
                        vehicles[0].transform.pos,
                        d.rotors.iter().map(|r| r.state.prop_vel).collect::<Vec<_>>(),
                        d.islands.iter().map(|i| format!("{:?}", i)).collect::<Vec<_>>(),
                        d.net.islands.iter().map(|i| i.rps).collect::<Vec<_>>(),
                        d.modular.e.iter().map(|e| e.rps).collect::<Vec<_>>(),
                        d.motors.iter().map(|m| (logic.number(m.axis), m.state.rotations_per_second, charge(m.electric))).collect::<Vec<_>>(),
                        d.cells.iter().filter(|c| c.kind == 2).map(|c| charge(c.a)).collect::<Vec<_>>(),
                        d.wheels.iter().map(|w| (w.state.rotation_speed, logic.number(w.variable_brake), logic.on_off(w.brake) as u8)).collect::<Vec<_>>()
                    ),
                );
            }
        }
        for (tick, block) in states.iter().filter(|(t, _)| STATE_WINDOW.contains(t)) {
            let torque: Vec<f32> = layout.islands.iter().filter(|i| i.kind == sw_core::state::Network::Torque).map(|i| f32_at(block, i.at)).collect();
            let engine: Vec<String> = layout.islands.iter().filter(|i| i.kind == sw_core::state::Network::Engine).map(|i| format!("{:.2}/{:.2}/{:.2}", f32_at(block, i.at), f32_at(block, i.at + 4), f32_at(block, i.at + 8))).collect();
            let mut electric = Vec::new();
            for (p, part) in layout.components.iter().enumerate().filter(|(_, p)| p.class == 31) {
                let thr = layout.field(p, "throttle").map(|(at, _)| f32_at(block, at));
                let rps = layout.field(p, "rotations_per_second").map(|(at, _)| f32_at(block, at));
                let charge = layout.field(p, "electric_a").map(|(at, _)| f32_at(block, at + 8));
                electric.push(format!("{}:{:.2?}/{:.2?}/{:.3?}", short(&plan.bodies[part.body as usize].components[part.component as usize].definition), thr.unwrap_or(f32::NAN), rps.unwrap_or(f32::NAN), charge.unwrap_or(f32::NAN)));
            }
            let rockets: Vec<String> = layout.islands.iter().filter(|i| i.kind == sw_core::state::Network::Rocket).map(|i| format!("{}/{}", u32::from_le_bytes(block[i.at + 4..i.at + 8].try_into().unwrap()), u32::from_le_bytes(block[i.at + 12..i.at + 16].try_into().unwrap()))).collect();
            eprintln!("{head} t{tick} original: torque {torque:.2?} engine {engine:?} rockets (capacity/burned) {rockets:?}");
            eprintln!("{head} t{tick} original electric: {}", electric.join(" "));
            eprintln!("{head} t{tick} ours: {}", ours.get(&(tick + 1 - first)).cloned().unwrap_or_default());
            // The wheels: every number they keep.
            let wheels: Vec<String> = layout
                .components
                .iter()
                .enumerate()
                .filter(|(_, p)| p.class == 41)
                .map(|(p, _)| {
                    layout.fields(p).filter(|(n, at, _)| *n != "damage" && *at + 4 <= block.len()).map(|(n, at, _)| format!("{n}={:.2}", f32_at(block, at))).collect::<Vec<_>>().join(",")
                })
                .collect();
            say(&format!("{head} t{tick} original wheels"), &wheels, 2);
            // The force emitters (class 2): every number they keep.
            let rotors: Vec<String> = layout
                .components
                .iter()
                .enumerate()
                .filter(|(_, p)| p.class == 2)
                .map(|(p, _)| layout.fields(p).filter(|(n, at, _)| *n != "damage" && *at + 4 <= block.len()).map(|(n, at, _)| format!("{n}={:.3}", f32_at(block, at))).collect::<Vec<_>>().join(","))
                .collect();
            say(&format!("{head} t{tick} original rotors"), &rotors, 4);
        }
    }
}

/// The ticks of the recording whose states [drive_trace_original_states]
/// prints (the test script keeps only so many lines).
const STATE_WINDOW: std::ops::RangeInclusive<u32> = 0..=u32::MAX;
/// The scenarios [drive_trace_original_states] looks at.
const STATE_SCENARIOS: [&str; 4] = ["weapons_ai_vehicle_72", "missile_laser_fire", "space_rocket_fire", "preset_tractor_drive2"];

/// The tractor's diagnostic on a flat floor instead of the island.
const TRACTOR_FLOOR: bool = false;

/// The tractor's diagnostic without its door frames.
const TRACTOR_WITHOUT_FRAMES: bool = false;

/// How fast the starter boat's pods swing when the helm is put over (the
/// original's, read from its recording: 0.057, 0.214, 0.370, 0.451 rad at
/// 30-tick steps, i.e. 0.31 rad/s up to 0.451).
#[test]
fn drive_trace_boat_pods_swing() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let rom = PathBuf::from(rom);
    let mut catalog = Catalog::new(rom.join("data/definitions"));
    let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/starter_boat.xml")).unwrap()).into_owned();
    let plan = Blueprint::parse(&text).unwrap();
    let mut definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
    let logic = definition.logic.take();
    let mut vehicles = vec![Vehicle { definition, logic, ..crate::vehicle::tests::small(3) }];
    let mut physics = Physics::new(None, Vec::new());
    assert!(physics.add(&mut vehicles[0]));
    let logic = vehicles[0].logic.as_mut().unwrap();
    let seat = (0..logic.drive().seats.len() as u32).find(|s| logic.seat_input(*s).is_some()).unwrap();
    logic.occupy(seat, true);
    let key = logic.parts().iter().find(|p| matches!(p.kind, Kind::Button(b) if b.kind == 2)).map(|p| plan.bodies[p.body as usize].components[p.component as usize].position).unwrap();
    let mut seen = Vec::new();
    for tick in 1..=900u32 {
        let logic = vehicles[0].logic.as_mut().unwrap();
        if tick == 60 {
            logic.press(key, [0.0; 3], true, false);
        }
        if tick == 240 {
            logic.press(key, [0.0; 3], false, false);
        }
        let keys = if tick > 300 { button::UP } else { 0 } | if tick > 600 { button::LEFT } else { 0 };
        feed(&InputBlock { buttons: [keys, 0], ..InputBlock::default() }, false, logic.seat_input(seat).unwrap());
        physics.tick_logic(&mut vehicles, tick);
        physics.step(&mut vehicles, tick);
        if tick > 600 && (tick - 600) % 30 == 0 && tick <= 780 {
            let d = vehicles[0].logic.as_ref().unwrap().drive();
            let logic = vehicles[0].logic.as_ref().unwrap();
            seen.push(format!("{}: {:.3?} asked {:.2?}", tick - 600, d.joints.iter().map(|j| j.state.reading).collect::<Vec<_>>(), d.joints.iter().map(|j| logic.number(j.input)).collect::<Vec<_>>()));
        }
    }
    say("vehicle starter boat pods after A (ticks: reading, input)", &seen, 3);
}

/// The tractor's diagnostic prints the ground ahead of it.
const TRACTOR_GROUND: bool = false;

/// What a microprocessor's first script reads and divides by (for finding
/// where a "no number" comes from; prints single expressions only).
#[test]
fn drive_trace_script_reads() {
    let Some((_rom, _catalog, plan, mut definition)) = load(0) else { return };
    let Some(logic) = definition.logic.take() else { return };
    for k in [93usize] {
        let Some(chip) = logic.chips().get(k) else { continue };
        let Some(script) = chip.scripts().first() else { continue };
        let text = String::from_utf8_lossy(script.source()).into_owned();
        let mut seen: Vec<String> = text
            .lines()
            .map(str::trim)
            .filter(|l| l.contains("pgn(") || l.contains("ign("))
            .map(|l| l.chars().take(90).collect())
            .collect();
        seen.dedup();
        for line in seen.iter().take(28) {
            eprintln!("vehicle mc{k} reads: {line}");
        }
    }
    for part in logic.parts() {
        let Kind::Chip { chip: 93 } = part.kind else { continue };
        let Some(inside) = plan.chip(part.body as usize, part.component as usize) else { continue };
        let props: Vec<String> = inside.root.properties().iter().filter_map(|p| p.property()).map(|(label, number, _, on)| format!("{label}={number}/{on}")).collect();
        say("vehicle mc93 properties", &props, 4);
    }
}

/// Microprocessors the tracer prints first, whatever they feed.
const EXTRA_WATCH: [usize; 1] = [93];

/// The tractor on the multiplayer base's runway, where the original's
/// `preset_tractor_drive2` was recorded (390, 8275, heading +z): sat in,
/// key held three seconds, then W for 12 s. Every second: speed, the
/// islands, the wheels' rim speed against the ground's, what the wheels
/// push forward with in all, and what of the hull touches the ground.
#[test]
fn drive_trace_tractor_runway() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let rom = PathBuf::from(rom);
    let mut catalog = Catalog::new(rom.join("data/definitions"));
    let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_tractor.xml")).unwrap()).into_owned();
    let mut definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
    let logic = definition.logic.take();
    let tiles = vec![
        (0, 6, "data/tiles/island_25.xml".to_owned()),
        (0, 8, "data/tiles/island_31_playerbase_combo.xml".to_owned()),
        (1, 6, "data/tiles/seabed_island_19.xml".to_owned()),
    ];
    let mut physics = Physics::new(Some(rom), tiles);
    let transform = Transform { pos: [390.0, 16.86, 8275.0], ..Transform::default() };
    let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(9) }];
    assert!(physics.add(&mut vehicles[0]));
    let mut seat = None;
    let mut last = vehicles[0].transform.pos;
    for tick in 1..=1700u32 {
        let logic = vehicles[0].logic.as_mut().unwrap();
        match tick {
            480 => {
                seat = logic.seat_at(0, [0, 5, -1]);
                logic.occupy(seat.expect("the seat"), true);
            }
            540 => _ = logic.press([1, 6, 1], [0.0; 3], true, false),
            720 => _ = logic.press([1, 6, 1], [0.0; 3], false, false),
            _ => {}
        }
        let keys = if (900..1624).contains(&tick) { button::UP } else { 0 };
        if let Some(input) = seat.and_then(|s| logic.seat_input(s)) {
            feed(&InputBlock { buttons: [keys, 0], ..InputBlock::default() }, false, input);
        }
        physics.tick_logic(&mut vehicles, tick);
        physics.step(&mut vehicles, tick);
        if tick % 60 == 0 && (840..=1680).contains(&tick) {
            let v = &vehicles[0];
            let p = v.transform.pos;
            let speed = ((p[0] - last[0]).powi(2) + (p[2] - last[2]).powi(2)).sqrt();
            last = p;
            let body = BodyFrame::new([0.0; 3], v.transform.rot, [0.0; 3], [0.0; 3], 0.0);
            let logic = v.logic.as_ref().unwrap();
            let d = logic.drive();
            let forward: f32 = d.pushes_on_bodies().map(|(_, q)| sw_core::drive::dot(q.force, body.axes[2])).sum();
            let up: f32 = d.pushes_on_bodies().map(|(_, q)| sw_core::drive::dot(q.force, body.axes[1])).sum();
            let rims: Vec<String> = d.wheels.iter().map(|w| format!("{:.2}", 2.0 * std::f32::consts::PI * w.params.radius * w.state.rotation_speed)).collect();
            let local = |w: [f64; 3]| [0, 1, 2].map(|a| (sw_core::drive::dot(w.map(|v| v as f32), body.axes[a]) * 60.0).round());
            let hull: Vec<String> = physics.touching(9).iter().map(|(core, other, i, at)| format!("{}{} {:?} at {:.2?}", if *core { "core" } else { "hull" }, if *other { "/body" } else { "" }, local(*i), at)).collect();
            eprintln!(
                "vehicle runway t{:.0} (mass {:.0} kg): speed {:.2} m/s, y {:.2}; islands {:.2?}; motors {:.2?}; wheel rims {} m/s; wheel pushes forward {:.0} N up {:.0} N; contacts {}",
                f64::from(tick) / 60.0,
                v.definition.mass,
                speed,
                p[1],
                d.net.islands.iter().map(|i| i.rps).collect::<Vec<_>>(),
                d.motors.iter().filter(|m| !m.generator).map(|m| (logic.number(m.axis), m.state.rotations_per_second, d.power.held_level(m.electric))).collect::<Vec<_>>(),
                rims.join(" "),
                forward,
                up,
                hull.join("; ")
            );
        }
    }
}
/// Each solid rocket nozzle of the samples and presets: whether its
/// `compartment_sample_pos` cell (`vp + R * (mirror * sample)`, the cell
/// `sub_1403490E0` asks `sub_14023D6F0` for, which sets `comp+2144`) is a
/// cell the vehicle's hull encloses. UNVERIFIED stand-in: our hull's
/// enclosed cells, not the original's compartments.
#[test]
fn drive_trace_nozzles_in_compartments() {
    let mut seen: Vec<(String, Blueprint, Definition, Catalog)> = Vec::new();
    for index in 0..40 {
        if let Some((_, catalog, plan, definition)) = load(index) {
            seen.push((format!("s{index}"), plan, definition, catalog));
        }
    }
    if let Ok(rom) = std::env::var("SW_GAME_ROM") {
        let rom = PathBuf::from(rom);
        for name in ["missile_laser.xml", "space_rocket.xml"] {
            let Some(path) = ["data/preset_vehicles_advanced", "data/preset_vehicles", "data/debris"].iter().map(|d| rom.join(d).join(name)).find(|p| p.exists()) else { continue };
            let text = String::from_utf8_lossy(&std::fs::read(path).unwrap()).into_owned();
            let mut catalog = Catalog::new(rom.join("data/definitions"));
            let (Ok(plan), Ok(definition)) = (Blueprint::parse(&text), Definition::parse(&text, Some(&mut Catalog::new(rom.join("data/definitions"))))) else { continue };
            let _ = &mut catalog;
            seen.push((name.to_owned(), plan, definition, catalog));
        }
    }
    for (name, plan, definition, mut catalog) in seen {
        let Some(hull) = definition.hull.as_ref() else { continue };
        let enclosed: Vec<[f32; 3]> = hull.cells[hull.solid..].to_vec();
        let mut lines = Vec::new();
        for (b, body) in plan.bodies.iter().enumerate() {
            for component in &body.components {
                let Ok(kind) = catalog.get(&component.definition) else { continue };
                if kind.class != 47 || kind.rocket_type != 0 {
                    continue;
                }
                let mount = sw_core::drive::Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
                let signs = mount.signs();
                let s = kind.drive.compartment_sample_pos;
                let turned = mount.turn([s[0] * signs[0], s[1] * signs[1], s[2] * signs[2]]);
                let cell = [0, 1, 2].map(|i| (component.position[i] as f32 + turned[i]) * 0.25);
                let inside = enclosed.iter().any(|c| (0..3).all(|i| (c[i] - cell[i]).abs() < 0.01));
                lines.push(format!("body {b} {} sample {:?} -> {}", component.definition, s, if inside { "enclosed" } else { "open" }));
            }
        }
        if !lines.is_empty() {
            say(&format!("vehicle {name} nozzles ({} enclosed cells, generated {})", enclosed.len(), hull.generated), &lines, 3);
        }
    }
}
/// A vehicle document cut as the original cuts it at the spawn
/// (`sw_core::cut`): each group's bodies and the layout of its state, the
/// first body's group first; one entry when all are joined.
fn group_documents(doc: &str, plan: &Blueprint, catalog: &mut Catalog) -> Vec<(Vec<usize>, sw_core::state::Layout)> {
    let cut = sw_core::cut::Cut::of(plan, catalog);
    let documents = if cut.count <= 1 { vec![doc.to_owned()] } else { cut.documents(doc).unwrap_or_default() };
    let mut out = Vec::new();
    for (g, text) in documents.iter().enumerate() {
        let Ok(sub) = Blueprint::parse(text) else { continue };
        if let Ok(layout) = sw_core::state::Layout::of(text, &sub, catalog) {
            out.push((cut.bodies(g), layout));
        }
    }
    out
}

/// The document of the first vehicle a document is cut into.
fn first_document(doc: &str, catalog: &mut Catalog) -> String {
    let Ok(plan) = Blueprint::parse(doc) else { return doc.to_owned() };
    let cut = sw_core::cut::Cut::of(&plan, catalog);
    if cut.count <= 1 {
        return doc.to_owned();
    }
    cut.documents(doc).map_or_else(|_| doc.to_owned(), |mut d| d.swap_remove(0))
}

/// What a state block says of a vehicle, in counts: torque islands
/// turning (and the fastest), engine groups running, rocket fuel,
/// motors turning, instrument panels showing a number, numbers that are
/// no number.
fn state_summary(layout: &sw_core::state::Layout, block: &[u8]) -> [f64; 9] {
    use sw_core::state::{Kind as K, Network};
    let f = |at: usize| block.get(at..at + 4).map_or(0.0, |b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]));
    let u = |at: usize| block.get(at..at + 4).map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
    let mut s = [0.0f64; 9];
    for i in &layout.islands {
        match i.kind {
            Network::Torque => {
                let r = f(i.at).abs();
                if r > 0.5 {
                    s[0] += 1.0;
                }
                s[1] = s[1].max(f64::from(r));
            }
            Network::Engine if f(i.at) > 1.0 => s[2] += 1.0,
            Network::Rocket => {
                s[3] += f64::from(u(i.at + 4));
                s[4] += f64::from(u(i.at + 12));
            }
            _ => {}
        }
    }
    for (p, part) in layout.components.iter().enumerate() {
        if part.class == 31 {
            if let Some((at, _)) = layout.field(p, "rotations_per_second") {
                if f(at).abs() > 0.5 {
                    s[5] += 1.0;
                }
            }
        }
        for (name, at, kind) in layout.fields(p) {
            if kind == K::F32 {
                let v = f(at);
                if v.is_nan() {
                    s[7] += 1.0;
                }
                if name == "val_float" && v != 0.0 && v.is_finite() {
                    s[6] += 1.0;
                }
            }
        }
    }
    s[8] = block.len() as f64;
    s
}

/// The players' vehicles as the original had them right after the spawn
/// and some 20 s later (`state` lines of the trajectories under
/// `SW_TRUTH`, read with the layout of each vehicle the original cut the
/// document into), beside ours over the same 20 s afloat: counts only.
#[test]
fn drive_trace_player_states() {
    let (Ok(rom), Ok(truth)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_TRUTH")) else { return };
    let rom = PathBuf::from(rom);
    let truth = PathBuf::from(truth);
    let mut files: Vec<PathBuf> = std::fs::read_dir(&truth).into_iter().flatten().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    let show = |s: &[f64; 9]| format!("islands turning {} (max {:.1}), engines {}, rockets {}/{}, motors {}, panels {}, NaN {}", s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]);
    for path in files {
        let Ok(text) = std::fs::read_to_string(&path) else { continue };
        let lines: Vec<Vec<&str>> = text.lines().map(|l| l.split(' ').collect()).collect();
        let get = |key: &str| lines.iter().find(|w| w[0] == key).map(|w| w[1..].join(" "));
        let (Some(name), Some(file)) = (get("scenario"), get("file")) else { continue };
        let doc_path = truth.join(Path::new(&file).file_name().unwrap_or_default());
        let Ok(bytes) = std::fs::read(&doc_path) else { continue };
        let doc = String::from_utf8_lossy(&bytes).into_owned();
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let Ok(plan) = Blueprint::parse(&doc) else { continue };
        let groups = group_documents(&doc, &plan, &mut catalog);
        let states: Vec<(u32, Vec<u8>)> = lines
            .iter()
            .filter(|w| w[0] == "state" && w.len() == 5)
            .filter_map(|w| Some((w[1].parse().ok()?, (0..w[4].len() / 2).map(|i| u8::from_str_radix(&w[4][2 * i..2 * i + 2], 16).unwrap_or(0)).collect())))
            .collect();
        let Some(&(t0, _)) = states.first() else { continue };
        // The original's: for each vehicle of the document, its block
        // nearest after the start and nearest 20 s on, summed.
        let at = |tick: u32| {
            let mut sum = [0.0f64; 9];
            let mut found = 0;
            for (_, layout) in &groups {
                let best = states.iter().filter(|(_, b)| b.len() == layout.block.len()).min_by_key(|(t, _)| t.abs_diff(tick));
                if let Some((_, b)) = best {
                    found += 1;
                    let s = state_summary(layout, b);
                    for i in 0..8 {
                        sum[i] = if i == 1 { sum[i].max(s[i]) } else { sum[i] + s[i] };
                    }
                }
            }
            (sum, found)
        };
        let (start, found) = at(t0);
        let (later, _) = at(t0 + 1200);
        // Ours: the vehicles the document is cut into, as the original's
        // spawn makes them, afloat, 20 s.
        let Ok(cut) = Definition::cut(&doc, Some(&mut catalog)) else { continue };
        let spawn: Vec<f64> = get("spawn").map(|s| s.split(' ').filter_map(|v| v.parse().ok()).collect()).unwrap_or_default();
        let pos = if spawn.len() >= 15 { [spawn[12], spawn[13], spawn[14]] } else { [0.0, 1.0, 0.0] };
        let tiles: Vec<(i32, i32, String)> = lines.iter().filter(|w| w[0] == "tile" && w.len() >= 4).map(|w| (w[1].parse().unwrap_or(0), w[2].parse().unwrap_or(0), w[3].to_owned())).collect();
        let mut layouts = Vec::new();
        let mut vehicles: Vec<Vehicle> = cut
            .into_iter()
            .enumerate()
            .map(|(n, mut definition)| {
                let logic = definition.logic.take();
                layouts.push(definition.state.clone());
                Vehicle { transform: Transform { pos, ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(9 + n as u32) }
            })
            .collect();
        let mut physics = Physics::new(Some(rom.clone()), tiles);
        for vehicle in &mut vehicles {
            physics.add(vehicle);
        }
        // Each vehicle's block as our logic has it, summed as the
        // original's are.
        let blocks = |vehicles: &Vec<Vehicle>| -> Vec<(sw_core::state::Layout, Vec<u8>)> {
            let mut out = Vec::new();
            for (vehicle, layout) in vehicles.iter().zip(&layouts) {
                let (Some(logic), Some(layout)) = (vehicle.logic.as_ref(), layout.as_ref()) else { continue };
                let places: Vec<(usize, usize)> = logic.parts().iter().map(|p| layout.part(p.body, p.component).map_or((usize::MAX, 0), |i| (layout.components[i].at, layout.components[i].len))).collect();
                let islands: Vec<usize> = layout.islands.iter().filter(|i| matches!(i.kind, sw_core::state::Network::Torque | sw_core::state::Network::Engine | sw_core::state::Network::Manifold)).map(|i| i.at).collect();
                let mut block = layout.block.clone();
                logic.write_state(&places, &mut block);
                logic.write_islands(&islands, &mut block);
                out.push((layout.clone(), block));
            }
            out
        };
        let ours_at = |vehicles: &Vec<Vehicle>| {
            let mut sum = [0.0f64; 9];
            for (layout, block) in blocks(vehicles) {
                let s = state_summary(&layout, &block);
                for i in 0..8 {
                    sum[i] = if i == 1 { sum[i].max(s[i]) } else { sum[i] + s[i] };
                }
            }
            // The rocket islands as our logic has them.
            let rockets: (u64, u64) = vehicles.iter().filter_map(|v| v.logic.as_ref()).flat_map(|l| l.drive().islands.iter()).fold((0, 0), |(c, b), i| (c + u64::from(i.fuel_capacity), b + u64::from(i.fuel_burned)));
            (sum[3], sum[4]) = (rockets.0 as f64, rockets.1 as f64);
            sum
        };
        if vehicles.iter().all(|v| v.logic.is_none()) {
            eprintln!("vehicle {name}: no logic");
            continue;
        }
        for tick in 1..=1200u32 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if tick == 5 {
                eprintln!("vehicle {name} ours at 0 s: {}", show(&ours_at(&vehicles)));
            }
        }
        eprintln!("vehicle {name}: {} group(s), {} vehicle(s) of ours, original's blocks of {found}; original at 0 s: {}", groups.len(), vehicles.len(), show(&start));
        eprintln!("vehicle {name} original at 20 s: {}", show(&later));
        eprintln!("vehicle {name} ours at 20 s: {}", show(&ours_at(&vehicles)));
        // Which of our vehicles has islands turning, and what of it drives
        // them: its motors (throttle, speed, what feeds the throttle), its
        // engines' islands, and what feeds each engine part, gearbox and
        // jet (`nothing`: no link, the input stays 0 / off).
        {
            let cut = sw_core::cut::Cut::of(&plan, &mut catalog);
            let documents = if cut.count <= 1 { vec![doc.clone()] } else { cut.documents(&doc).unwrap_or_default() };
            for (n, vehicle) in vehicles.iter().enumerate() {
                let Some(logic) = vehicle.logic.as_ref() else { continue };
                let d = logic.drive();
                let turning: Vec<f32> = d.net.islands.iter().map(|i| i.rps).filter(|r| r.abs() > 0.5).collect();
                if turning.is_empty() {
                    continue;
                }
                let Some(sub) = documents.get(n).and_then(|t| Blueprint::parse(t).ok()) else { continue };
                let nodes = Nodes::of(&sub, &mut catalog);
                let places = Places::of(logic);
                let named = |at: (u32, u32)| short(&sub.bodies[at.0 as usize].components[at.1 as usize].definition);
                let mut feeds = |at: (u32, u32)| -> String {
                    let mut said = Vec::new();
                    for (kind, label) in [(0u32, "on"), (1u32, "num")] {
                        for voxel in Nodes::voxels(&sub, &mut catalog, at, kind, false) {
                            said.push(format!("{label}<-{}", nodes.feeders(voxel, kind).join("+")));
                        }
                    }
                    said.join(" ")
                };
                eprintln!(
                    "vehicle {name} cut vehicle {n} ({} bodies): {} torque island(s) turning {:.1?}; engine islands {:.1?}",
                    sub.bodies.len(),
                    turning.len(),
                    turning,
                    d.modular.e.iter().map(|e| e.rps).collect::<Vec<_>>()
                );
                for (m, at) in d.motors.iter().zip(&places.motors) {
                    eprintln!(
                        "vehicle {name} cut vehicle {n} motor {}{}: throttle {:.2}, {:.2} rps; {}",
                        named(*at),
                        if m.generator { " (generator)" } else { "" },
                        logic.number(m.axis),
                        m.state.rotations_per_second,
                        feeds(*at)
                    );
                }
                for (what, list) in [("engine part", &places.modules), ("gearbox", &places.gears), ("engine", &places.engines), ("jet", &places.jets)] {
                    for at in list.iter().take(12) {
                        eprintln!("vehicle {name} cut vehicle {n} {what} {}: {}", named(*at), feeds(*at));
                    }
                }
            }
        }
        // Which numbers of ours are no number, and how long our panels'
        // states are.
        {
            let mut nan: BTreeMap<String, usize> = BTreeMap::new();
            let mut panels: BTreeMap<usize, usize> = BTreeMap::new();
            for (layout, block) in blocks(&vehicles) {
                for (p, part) in layout.components.iter().enumerate() {
                    if part.class == 38 {
                        *panels.entry(part.len).or_default() += 1;
                    }
                    for (field, at, kind) in layout.fields(p) {
                        if kind == sw_core::state::Kind::F32 && block.get(at..at + 4).is_some_and(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]).is_nan()) {
                            *nan.entry(format!("class {} {field}", part.class)).or_default() += 1;
                        }
                    }
                }
            }
            eprintln!("vehicle {name} ours: NaN in {nan:?}; panel state lengths {panels:?}");
        }
    }
}
/// The game's tractor driven as the original's recording `preset_tractor_drive3`
/// drives it (`SW_GAME_ROM`), on flat ground at the runway's height under
/// each library: sat in 481 ticks after the spawn, the starter held from
/// 542 to 723, W from 905, W+A from 1631, W+D from 2113 to 2596. Prints the
/// speed 5 and 10 s after W, at the end of W, and speed and turn rate at the
/// end of W+A and W+D, beside the recording's (4.10, 12.00; 14.05; 8.59 m/s
/// -45.84 deg/s; 8.32 m/s +50.63 deg/s). The recording's own runway puts
/// the tractor's right rear wheel over a 1.35 m step of our ground there,
/// which the original's tractor does not stand on (`groundtruth`).
#[test]
fn the_tractor_driven_as_recorded_on_flat_ground() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else { return };
    let rom = PathBuf::from(rom);
    for backend in [sw_core::space::Backend::Rapier, sw_core::space::Backend::Bullet] {
        sw_core::space::with_backend(backend, || {
            let mut catalog = Catalog::new(rom.join("data/definitions"));
            let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_tractor.xml")).unwrap()).into_owned();
            let mut definition = Definition::parse(&text, Some(&mut catalog)).unwrap();
            let logic = definition.logic.take();
            let mut physics = Physics::new(None, Vec::new());
            physics.add_flat_ground([0.0, 0.0], 500.0, 13.856);
            let transform = Transform { pos: [0.0, 16.86, 0.0], ..Transform::default() };
            let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(9) }];
            assert!(physics.add(&mut vehicles[0]));
            let mut seat = None;
            let mut track: Vec<([f64; 3], f64)> = Vec::new();
            for tick in 1..=2600u32 {
                let logic = vehicles[0].logic.as_mut().unwrap();
                match tick {
                    481 => {
                        seat = logic.seat_at(0, [0, 5, -1]);
                        logic.occupy(seat.expect("the seat"), true);
                    }
                    542 => _ = logic.press([1, 6, 1], [0.0; 3], true, false),
                    723 => _ = logic.press([1, 6, 1], [0.0; 3], false, false),
                    _ => {}
                }
                let keys = match tick {
                    905..=1630 => button::UP,
                    1631..=2112 => button::UP | button::LEFT,
                    2113..=2595 => button::UP | button::RIGHT,
                    _ => 0,
                };
                if let Some(input) = seat.and_then(|s| logic.seat_input(s)) {
                    feed(&InputBlock { buttons: [keys, 0], ..InputBlock::default() }, false, input);
                }
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
                let r = vehicles[0].transform.rot.map(f64::from);
                // Heading of the body's z in the world, degrees.
                let z = [2.0 * (r[0] * r[2] + r[3] * r[1]), 2.0 * (r[1] * r[2] - r[3] * r[0]), 1.0 - 2.0 * (r[0] * r[0] + r[1] * r[1])];
                track.push((vehicles[0].transform.pos, z[0].atan2(z[2]).to_degrees()));
            }
            let speed = |tick: usize| {
                let (a, b) = (track[tick - 61].0, track[tick - 1].0);
                ((b[0] - a[0]).powi(2) + (b[2] - a[2]).powi(2)).sqrt()
            };
            // Over the second half of the window ending at `tick`, as the
            // comparison with the recordings takes it.
            let turn = |from: usize, tick: usize| {
                let half = (from + tick) / 2;
                let mut sum = 0.0;
                for t in half..tick {
                    let mut d = track[t].1 - track[t - 1].1;
                    if d > 180.0 {
                        d -= 360.0;
                    }
                    if d < -180.0 {
                        d += 360.0;
                    }
                    sum += d;
                }
                sum / ((tick - half) as f64 / 60.0)
            };
            let (p, r) = (vehicles[0].transform.pos, vehicles[0].transform.rot);
            eprintln!(
                "vehicle tractor drive3 on flat ground under {backend:?}: speed 5 s / 10 s after W {:.2} / {:.2} m/s (recorded 4.10 / 12.00); end of W {:.2} (14.05); end of W+A {:.2} m/s turning {:.2} deg/s (8.59, -45.84); end of W+D {:.2} m/s turning {:.2} deg/s (8.32, +50.63); at {p:.2?} turned {r:.3?}",
                speed(1205),
                speed(1505),
                speed(1631),
                speed(2113),
                turn(1631, 2113),
                speed(2596),
                turn(2113, 2596)
            );
            // Under Bullet, a live server's: the speeds within 5 % of the
            // recording's, the turns the right way and within 20 % (they
            // are about 11 % fast: not traced).
            if backend == sw_core::space::Backend::Bullet {
                let near = |ours: f64, theirs: f64, share: f64| (ours - theirs).abs() <= share * theirs.abs();
                assert!(near(speed(1505), 12.00, 0.05) && near(speed(1631), 14.05, 0.05), "{} {}", speed(1505), speed(1631));
                assert!(near(turn(1631, 2113), -45.84, 0.2) && near(turn(2113, 2596), 50.63, 0.2), "{} {}", turn(1631, 2113), turn(2113, 2596));
            }
        });
    }
}

/// A line of [`drive_trace_mi2_forward`]: printed, and added to the file
/// `SW_MI2_OUT` when that is set (the test script cuts long lines).
fn say_mi2(line: &str) {
    eprintln!("{line}");
    if let Ok(out) = std::env::var("SW_MI2_OUT") {
        use std::io::Write;
        if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(out) {
            writeln!(f, "{line}").ok();
        }
    }
}

/// The Mi-2 of the players (`SW_MI2_BIN`: a `spawn-*.bin`, git-ignored):
/// what its pilot's W reaches. Prints the rotors and their inputs' feeders,
/// the seats' links, the microprocessors' links, then on a floor with the
/// engine forced on and the clutches in, W held from the tenth second: the
/// rotors' inputs, the pushes, and how the vehicle pitches and moves.
/// `SW_MI2_SEAT=N` sits in that seat only; `SW_MI2_COLLECTIVE=c` forces
/// the rotors' collectives; `SW_MI2_LIFT=T` holds the lift from tick T,
/// `SW_MI2_W=T` W from tick T (600), `SW_MI2_TICKS` how long (1500);
/// `SW_MI2_OUT` a file for the lines; `SW_MI2_BACK=1` S for W. Checks, with every seat sat in, that
/// W reaches the main rotor's "Pitch" input.
#[test]
fn drive_trace_mi2_forward() {
    let (Ok(rom), Ok(bin)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_MI2_BIN")) else {
        eprintln!("SW_GAME_ROM and SW_MI2_BIN are not both set: nothing traced");
        return;
    };
    let rom = PathBuf::from(rom);
    let mut catalog = Catalog::new(rom.join("data/definitions"));
    let sent = std::fs::read(&bin).unwrap();
    let read = sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))).unwrap();
    if let Ok(out) = std::env::var("SW_MI2_XML") {
        std::fs::write(out, &read.xml).unwrap();
    }
    let plan = Blueprint::parse(&read.xml).unwrap();
    let mut definition = Definition::parse(&read.xml, Some(&mut catalog)).unwrap();
    let nodes = Nodes::of(&plan, &mut catalog);
    let head = "vehicle mi2";
    let mut logic = definition.logic.take().unwrap();
    logic.set_infinite_batteries(true);
    let places = Places::of(&logic);
    let piece_of = |b: u32| definition.assembly.as_ref().and_then(|a| a.piece_of.get(b as usize).copied());
    for (r, at) in logic.drive().rotors.iter().zip(&places.rotors) {
        let component = &plan.bodies[at.0 as usize].components[at.1 as usize];
        let ins = Nodes::voxels(&plan, &mut catalog, *at, NUMBER, false);
        let feeds: Vec<String> = (0..3).map(|n| ins.get(n).map_or("no node".into(), |v| nodes.feeders(*v, NUMBER).join("+"))).collect();
        say_mi2(&format!(
            "{head} rotor {} body {} piece {:?} voxel {:?} rot {:?}: position {:?} direction {:?} sense {} roll {:?} pitch {:?} cyclic {} couple {} sign {} inputs at {} fed by [{}]",
            name(&plan, *at),
            at.0,
            piece_of(at.0),
            component.position,
            component.rotation,
            r.params.position,
            r.params.direction,
            r.params.sense,
            r.params.roll,
            r.params.pitch,
            r.params.cyclic,
            r.params.couple,
            r.params.couple_sign,
            r.inputs,
            feeds.join(" | ")
        ));
    }
    for (s, &at) in places.seats.iter().enumerate() {
        let mut items = Vec::new();
        for (n, voxel) in Nodes::voxels(&plan, &mut catalog, at, NUMBER, true).iter().enumerate() {
            let reach = nodes.reached(*voxel, NUMBER);
            if !reach.is_empty() {
                items.push(format!("num{n}->{}", reach.join("+")));
            }
        }
        for (n, voxel) in Nodes::voxels(&plan, &mut catalog, at, ON_OFF, true).iter().enumerate() {
            let reach = nodes.reached(*voxel, ON_OFF);
            if !reach.is_empty() {
                items.push(format!("bool{n}->{}", reach.join("+")));
            }
        }
        let position = plan.bodies[at.0 as usize].components[at.1 as usize].position;
        say_mi2(&format!("{head} seat {s} {} body {} piece {:?} voxel {position:?} takes input {}: {}", name(&plan, at), at.0, piece_of(at.0), logic.drive().seats[s].params.takes_input(), items.join("; ")));
    }
    for (k, chip) in logic.chips().iter().enumerate() {
        let slots = &nodes.chips[k];
        let ins: Vec<String> = slots.iter().filter(|s| !s.2).map(|s| format!("k{}<{}", s.1, nodes.feeders(s.0, s.1).join("+"))).collect();
        let outs: Vec<String> = slots.iter().filter(|s| s.2).map(|s| format!("k{}->{}", s.1, nodes.reached(s.0, s.1).join("+"))).collect();
        say_mi2(&format!("{head} mc{k} ({} scripts): in [{}] out [{}]", chip.scripts().len(), ins.join(" "), outs.join(" ")));
        if std::env::var("SW_TRACE_SCRIPTS").is_ok() {
            for script in chip.scripts() {
                say_mi2(&format!("{head} mc{k} script: {}", String::from_utf8_lossy(script.source()).replace(['\n', '\r'], " ~ ")));
            }
        }
    }
    let hull = definition.hull.clone().expect("a hull");
    let floor = crate::physics::tests::floored("mi2", 20.0);
    let mut physics = Physics::new(Some(floor.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
    let y = 20.0 - f64::from(hull.bounds.0[1]) * 0.25 + 0.3;
    let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, y, 0.0], ..Transform::default() }, definition, logic: Some(logic), ..crate::vehicle::tests::small(3) }];
    assert!(physics.add(&mut vehicles[0]));
    let seats = vehicles[0].logic.as_ref().unwrap().drive().seats.len() as u32;
    let pilot: Option<u32> = std::env::var("SW_MI2_SEAT").ok().and_then(|s| s.parse().ok());
    for s in 0..seats {
        if pilot.map_or(true, |p| p == s) {
            vehicles[0].logic.as_mut().unwrap().occupy(s, true);
        }
    }
    let collective: Option<f32> = std::env::var("SW_MI2_COLLECTIVE").ok().and_then(|s| s.parse().ok());
    let w_from: u32 = std::env::var("SW_MI2_W").ok().and_then(|s| s.parse().ok()).unwrap_or(600);
    let lift_from: Option<u32> = std::env::var("SW_MI2_LIFT").ok().and_then(|s| s.parse().ok());
    let ticks: u32 = std::env::var("SW_MI2_TICKS").ok().and_then(|s| s.parse().ok()).unwrap_or(1500);
    // `SW_MI2_BACK=1`: S instead of W (a plane's stick pulled back).
    let key = if std::env::var("SW_MI2_BACK").is_ok_and(|v| v == "1") { button::DOWN } else { button::UP };
    let start = vehicles[0].transform.pos;
    // The pilot's "Pitch" (W/S) as the main rotor takes it, with W held.
    let mut pitch_taken = 0.0f32;
    for tick in 1..=ticks {
        {
            let logic = vehicles[0].logic.as_mut().unwrap();
            // `SW_MI2_LIFT=T`: the lift (throttle up) held from tick T on.
            let lift = lift_from.is_some_and(|t| tick >= t);
            let held = if tick >= w_from { key } else { 0 } | if lift { button::THROTTLE_UP } else { 0 };
            for s in 0..seats {
                if pilot.map_or(true, |p| p == s) {
                    if let Some(input) = logic.seat_input(s) {
                        feed(&InputBlock { buttons: [held, 0], ..InputBlock::default() }, false, input);
                    }
                }
            }
        }
        physics.tick_logic(&mut vehicles, tick);
        {
            let logic = vehicles[0].logic.as_mut().unwrap();
            let d = logic.drive().clone();
            let (bools, numbers, _) = logic.values_mut();
            use sw_core::drive::modular::{AIR, CLUTCHES, INTAKE, STARTER};
            let clutch = ((f64::from(tick) / 60.0 - 3.0) / 2.0).clamp(0.0, 1.0) as f32;
            for m in &d.modular.modules {
                match m.kind {
                    STARTER => bools[m.bool_in as usize] = (60..240).contains(&tick),
                    k if k == INTAKE || k == AIR => numbers[m.float_in as usize] = 1.0,
                    k if CLUTCHES.contains(&k) => numbers[m.float_in as usize] = clutch,
                    _ => {}
                }
            }
            for e in &d.engines {
                numbers[e.axis as usize] = 1.0;
                bools[e.starter as usize] = (60..240).contains(&tick);
            }
            if let Some(c) = collective {
                for r in &d.rotors {
                    numbers[r.inputs as usize + 2] = c;
                }
            }
        }
        physics.step(&mut vehicles, tick);
        if tick == w_from + 300 {
            let d = vehicles[0].logic.as_ref().unwrap().drive();
            if let Some(main) = d.rotors.iter().max_by(|a, b| a.params.inertia.total_cmp(&b.params.inertia)) {
                pitch_taken = main.state.cyclic[1];
            }
        }
        if tick % 30 == 0 {
            let v = &vehicles[0];
            let d = v.logic.as_ref().unwrap().drive();
            let body = BodyFrame::new([0.0; 3], v.transform.rot, [0.0; 3], [0.0; 3], 0.0);
            let pos = v.transform.pos;
            let moved = [0, 1, 2].map(|i| (pos[i] - start[i]) as f32);
            let along = sw_core::drive::dot(moved, body.axes[2]);
            let nose_up = body.axes[2][1].clamp(-1.0, 1.0).asin().to_degrees();
            let roll = body.axes[0][1].clamp(-1.0, 1.0).asin().to_degrees();
            // The pushes' sum and moment about the vehicle's origin, in its
            // own axes.
            let (mut moment, mut force) = ([0.0f32; 3], [0.0f32; 3]);
            for (_, p) in d.pushes_on_bodies() {
                let r = [0, 1, 2].map(|i| (p.at[i] - pos[i]) as f32);
                let m = sw_core::drive::cross(r, p.force);
                for i in 0..3 {
                    moment[i] += m[i];
                    force[i] += p.force[i];
                }
            }
            let local = |w: [f32; 3]| [0, 1, 2].map(|i| sw_core::drive::dot(w, body.axes[i]));
            let rotors: Vec<String> = d.rotors.iter().map(|r| format!("{:.1}rps taken {:+.2?} cyc {:+.2?} col {:+.2}", r.state.prop_vel, r.taken, r.state.cyclic, r.state.collective)).collect();
            let sat: Vec<String> = d.seats.iter().filter(|s| s.occupied).map(|s| format!("{:+.2?}", &s.state.output[..4])).collect();
            say_mi2(&format!(
                "{head} {:.1}s: moved {moved:+.2?} (along nose {along:+.2}), nose up {nose_up:+.1} deg, roll {roll:+.1}; force local {:+.0?} moment local {:+.0?}; rotors [{}]; seats {}; cranks {:.1?}",
                f64::from(tick) / 60.0,
                local(force),
                local(moment),
                rotors.join(", "),
                sat.join(" "),
                d.modular.e.iter().map(|e| e.rps).collect::<Vec<_>>()
            ));
        }
    }
    std::fs::remove_dir_all(&floor).ok();
    // Five seconds of W reach the main rotor's "Pitch" through the pilot's
    // seat (its W/S sensitivity left out of the document, 0.1) and the
    // script of `mc21`. With a sensitivity of 0 nothing came.
    if pilot.is_none() && ticks >= w_from + 300 {
        say_mi2(&format!("{head}: the main rotor's pitch input after 5 s of W: {pitch_taken:+.3}"));
        assert!(pitch_taken.abs() > 0.05, "W does not reach the rotor: {pitch_taken}");
    }
}
