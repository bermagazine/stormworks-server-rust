//! Aircraft that fly by themselves, as vehicle files for the original.
//!
//! The game's own planes and helicopters want a pilot who starts them the
//! way a player does, which the scripted client cannot do for most of them;
//! these need nobody. They are built of the game's stock definitions, their
//! throttles and pitches fed by `gate_float_constant`s (the "Constant
//! Number" gate, `property_output_float_val`), their motors by a battery
//! wired to them:
//!
//! * `air_plane`: the propeller plane of `physics::tests::
//!   a_built_propeller_plane_takes_off` (a `motor_medium` turning an
//!   `aircraft_propeller` in the nose, four `wing_xxl`, block skids), its
//!   throttle a constant 1 instead of a lever;
//! * `air_plane_elevator`: the same with two `control_surface_small` behind
//!   the rear wings held at a constant 0.2 or -0.2, whichever climbs higher
//!   in this server's physics (see the printed value);
//! * `air_quad`: four `motor_small` turning `aircraft_propeller`s upward at
//!   the ends of a cross of blocks, throttle 1, the propellers' collective a
//!   constant chosen so that this server's physics lifts it at about 1.3
//!   times its weight;
//! * `air_coaxial`: a `rotor_coaxial_small` on a `motor_medium`;
//! * `air_tail_rotor`: a `heavy_rotor` on a `motor_medium`, a `tail_rotor`
//!   on a `motor_small` at the end of a boom, its yaw a constant chosen so
//!   that the craft turns least in this server's physics.
//!
//! No jet: a jet engine of the game is assembled of intake, compressor,
//! combustion chamber, turbine and exhaust with fuel piped to it and a
//! starter; there is no part that is a jet on its own.
//!
//! Each document is written to `SW_XML_OUT` (when set), read back and
//! checked to be the vehicle it was built as (as `player_files` does); then
//! flown here for a few seconds on a floor, with infinite electricity (as
//! the capture server is set for them), and what it does is printed.
//!
//! ```text
//! SW_GAME_ROM=<rom> SW_XML_OUT=<folder> cargo test -p sw-server aircraft_files -- --nocapture
//! ```

use std::path::Path;

use sw_proto::Transform;

use crate::physics::Physics;
use crate::vehicle::{rotate, Definition, Vehicle};

const UPRIGHT: &str = "1,0,0,0,1,0,0,0,1";
/// Turned so that a part's -y (where a motor's shaft and a propeller's or
/// rotor's drive node face) points up: half a turn about x.
const UPSIDE_DOWN: &str = "1,0,0,0,-1,0,0,0,-1";
/// Lying with its +y along +z: a motor's shaft out toward +z (the plane's).
const SHAFT_FORWARD: &str = "1,0,0,0,0,-1,0,1,0";
/// A propeller pushing along +z.
const PUSHING_FORWARD: &str = "1,0,0,0,0,1,0,-1,0";
/// A motor whose shaft points along -z.
const SHAFT_BACK: &str = "1,0,0,0,0,1,0,-1,0";
/// The preset helicopter's tail rotor: driven from +z, pushing sideways.
const TAIL: &str = "0,1,0,-1,0,0,0,0,1";
/// The wings of the built plane: lifting along +y, their span along x.
const WING: &str = "0,1,0,-1,0,0,0,0,1";

/// A vehicle document being put together.
#[derive(Default)]
struct Doc {
    parts: String,
    links: String,
}

impl Doc {
    fn put(&mut self, d: &str, r: &str, mirror: u8, [x, y, z]: [i32; 3], inside: &str) {
        let t = if mirror != 0 { format!(" t=\"{mirror}\"") } else { String::new() };
        self.parts.push_str(&format!("<c d=\"{d}\"{t}><o r=\"{r}\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/>{inside}</o></c>"));
    }

    fn block(&mut self, at: [i32; 3]) {
        self.put("01_block", UPRIGHT, 0, at, "");
    }

    /// A constant number at a voxel.
    fn constant(&mut self, at: [i32; 3], value: f32) {
        self.put("gate_float_constant", UPRIGHT, 0, at, &format!("<property_output_float_val text=\"{value}\" value=\"{value}\"/>"));
    }

    /// A link: 1 number, 4 electric.
    fn link(&mut self, kind: u32, [a, b, c]: [i32; 3], [d, e, f]: [i32; 3]) {
        self.links.push_str(&format!(
            "<logic_node_link type=\"{kind}\"><voxel_pos_0 x=\"{a}\" y=\"{b}\" z=\"{c}\"/><voxel_pos_1 x=\"{d}\" y=\"{e}\" z=\"{f}\"/></logic_node_link>"
        ));
    }

    fn text(&self) -> String {
        format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?><vehicle data_version=\"3\" bodies_id=\"1\"><authors/><bodies><body unique_id=\"1\"><components>{}</components></body></bodies><logic_node_links>{}</logic_node_links></vehicle>",
            self.parts, self.links
        )
    }
}

/// The built plane; with `elevator`, two control surfaces behind its rear
/// wings held at that; with `fin`, a tail of a vertical fin and two
/// tailplanes (`wing_small`s, nothing driving them).
fn plane(elevator: Option<f32>, fin: bool) -> String {
    let mut doc = Doc::default();
    for x in [-12, 0, 12] {
        for z in [-33, -11, 11, 33] {
            doc.block([x, 0, z]);
        }
    }
    for (x, z) in [(-6, 14), (6, 14), (-6, -14), (6, -14)] {
        doc.put("wing_xxl", WING, if x < 0 { 2 } else { 0 }, [x, 7, z], "");
    }
    let nose = 21;
    doc.put("motor_medium", SHAFT_FORWARD, 0, [0, 6, nose], "");
    doc.put("aircraft_propeller", PUSHING_FORWARD, 0, [0, 6, nose + 2], "");
    // Throttle: a constant 1 into the motor's middle; electricity: a small
    // battery into the motor's "Electric", a voxel behind its middle.
    doc.constant([3, 6, nose], 1.0);
    doc.link(1, [3, 6, nose], [0, 6, nose]);
    doc.put("battery_small", UPRIGHT, 0, [0, 1, 0], "");
    doc.link(4, [0, 1, 0], [0, 6, nose - 1]);
    if let Some(value) = elevator {
        // Behind the rear wings (which reach back to z -40), lying as the
        // wings do; their "Rotation" a voxel ahead of their middle, their
        // "Electric" at it.
        for (x, mirror) in [(3, 0), (-3, 2)] {
            doc.put("control_surface_small", WING, mirror, [x, 7, -44], "");
            doc.link(1, [0, 3, -44], [x, 7, -43]);
            doc.link(4, [0, 1, 0], [x, 7, -44]);
        }
        doc.constant([0, 3, -44], value);
        doc.block([0, 2, -44]);
    }
    if fin {
        // The fin upright at the tail's middle (its lift sideways), the
        // tailplanes lying as the wings do beside it, behind the rear
        // wings.
        doc.put("wing_small", UPRIGHT, 0, [0, 9, -44], "");
        for (x, mirror) in [(3, 0), (-3, 2)] {
            doc.put("wing_small", WING, mirror, [x, 7, -44], "");
        }
        doc.block([0, 7, -44]);
    }
    doc.text()
}

/// How far from the middle the quad's propellers are, in voxels: their
/// blades reach 5 out, so two neighbours 11 along x and z stay clear of
/// each other.
const ARM: i32 = 11;

/// Four motors with propellers at the ends of a cross of blocks.
fn quad(collective: f32) -> String {
    let mut doc = Doc::default();
    for i in -ARM..=ARM {
        doc.block([i, 0, 0]);
        if i != 0 {
            doc.block([0, 0, i]);
        }
    }
    doc.put("battery_small", UPRIGHT, 0, [0, 1, 0], "");
    doc.constant([1, 1, 0], 1.0);
    doc.constant([0, 1, 1], collective);
    for at in [[ARM, 0, 0], [-ARM, 0, 0], [0, 0, ARM], [0, 0, -ARM]] {
        let motor = [at[0], 1, at[2]];
        let prop = [at[0], 2, at[2]];
        // The motor's shaft (its -y) turned up, into the propeller above,
        // which is driven from its -y and pushes along its +y.
        doc.put("motor_small", UPSIDE_DOWN, 0, motor, "");
        doc.put("aircraft_propeller", UPRIGHT, 0, prop, "");
        doc.link(4, [0, 1, 0], motor);
        doc.link(1, [1, 1, 0], motor);
        doc.link(1, [0, 1, 1], prop);
    }
    doc.text()
}

/// A platform of blocks under a `motor_medium` (middle at (0, 2, 0), shaft
/// up out of (0, 3, 0)) turning `rotor` at (0, 4, 0), whose collective is
/// at `collective_at` (from the rotor's place); with a tail, a boom along
/// -z to a `tail_rotor` on a `motor_small`. With a tail the platform is
/// 3 by 3 blocks (the first recording's 5 by 5 helicopter only flopped on
/// the runway), else 5 by 5.
fn rotorcraft(rotor: &str, collective_at: [i32; 3], collective: f32, tail: Option<f32>) -> String {
    let mut doc = Doc::default();
    let half = if tail.is_some() { 1 } else { 2 };
    for x in -half..=half {
        for z in -half..=half {
            doc.block([x, 0, z]);
        }
    }
    doc.put("motor_medium", UPSIDE_DOWN, 0, [0, 2, 0], "");
    doc.put(rotor, UPRIGHT, 0, [0, 4, 0], "");
    doc.put("battery_small", UPRIGHT, 0, [2, 1, 2], "");
    doc.constant([-2, 1, 0], 1.0);
    doc.constant([-2, 1, 1], collective);
    // The motor's "Electric" is a voxel under its middle (turned over).
    doc.link(4, [2, 1, 2], [0, 1, 0]);
    doc.link(1, [-2, 1, 0], [0, 2, 0]);
    doc.link(1, [-2, 1, 1], [collective_at[0], 4 + collective_at[1], collective_at[2]]);
    if let Some(yaw) = tail {
        for z in -16..=-(half + 1) {
            doc.block([0, 0, z]);
        }
        doc.block([1, 0, -16]);
        doc.block([2, 0, -16]);
        // The tail rotor as the preset helicopter has it (driven from +z,
        // its disc in the y-z plane over x 1..2), its motor behind it with
        // the shaft along -z; its "Yaw" (its +y) a voxel toward -x.
        doc.put("motor_small", SHAFT_BACK, 0, [2, 1, -16], "");
        doc.put("tail_rotor", TAIL, 0, [2, 1, -17], "");
        doc.constant([-1, 1, -16], 1.0);
        doc.constant([-1, 1, -15], yaw);
        doc.block([-1, 0, -16]);
        doc.block([-1, 0, -15]);
        doc.link(4, [2, 1, 2], [2, 1, -16]);
        doc.link(1, [-1, 1, -16], [2, 1, -16]);
        doc.link(1, [-1, 1, -15], [1, 1, -17]);
    }
    doc.text()
}

/// What a flight on the floor came to.
#[derive(Debug, Default, Clone, Copy)]
struct Flight {
    /// Highest climb over the start, metres.
    rose: f64,
    /// Thrust over weight, from the upward acceleration once off the floor.
    lift: f64,
    /// Heading turned per second at the end, degrees.
    yaw_rate: f64,
    /// Pitch and roll at the end, degrees.
    pitch: f64,
    roll: f64,
    /// Along its nose, metres.
    along: f64,
    /// When and how fast it left the floor (2 m up), seconds and m/s.
    lifted: Option<(f64, f64)>,
}

fn parse_with(text: &str, rom: &Path) -> Result<(Definition, sw_core::blueprint::Blueprint), String> {
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    Ok((Definition::parse(text, Some(&mut catalog))?, sw_core::blueprint::Blueprint::parse(text)?))
}

/// Flies a document on a floor for `seconds`.
fn fly(text: &str, rom: &Path, floor: &Path, seconds: u32) -> Flight {
    // The vehicles a spawn cuts it into (`sw_core::cut`); the first is
    // the one flown.
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    let definitions = Definition::cut(text, Some(&mut catalog)).expect("an aircraft that reads");
    let transform = Transform { pos: [0.0, 20.6, 0.0], ..Transform::default() };
    let mut vehicles: Vec<Vehicle> = definitions
        .into_iter()
        .enumerate()
        .map(|(n, mut definition)| {
            let mut logic = definition.logic.take();
            logic.iter_mut().for_each(|l| l.set_infinite_batteries(true));
            Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(40 + n as u32) }
        })
        .collect();
    let mut physics = Physics::new(Some(floor.to_path_buf()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
    assert!(physics.add(&mut vehicles[0]));
    for vehicle in &mut vehicles[1..] {
        physics.add(vehicle);
    }
    let mut out = Flight::default();
    let (mut ground, mut heights, mut last) = (0.0, Vec::new(), [0.0f64; 3]);
    let heading = |rot: [f32; 4]| {
        let nose = rotate(rot, [0.0, 0.0, 1.0]);
        nose[0].atan2(nose[2]).to_degrees()
    };
    let mut headings = Vec::new();
    for tick in 1..=seconds * 60 {
        physics.tick_logic(&mut vehicles, tick);
        physics.step(&mut vehicles, tick);
        let pos = vehicles[0].transform.pos;
        if tick == 60 {
            ground = pos[1];
        }
        if tick > 60 {
            heights.push(pos[1] - ground);
            if out.lifted.is_none() && pos[1] - ground > 2.0 {
                let v = [0, 1, 2].map(|i| (pos[i] - last[i]) * 60.0);
                out.lifted = Some((f64::from(tick) / 60.0, (v[0] * v[0] + v[2] * v[2]).sqrt()));
            }
        }
        headings.push(heading(vehicles[0].transform.rot));
        last = pos;
    }
    out.rose = heights.iter().copied().fold(0.0, f64::max);
    // Thrust over weight from the first second over 0.5 m: h = a t^2 / 2.
    if let Some(start) = heights.iter().position(|h| *h > 0.5) {
        if let Some(h) = heights.get(start + 60) {
            let a = 2.0 * (h - heights[start]) / 1.0;
            out.lift = 1.0 + a / 9.81;
        }
    }
    let n = headings.len();
    if n > 61 {
        let d = headings[n - 1] - headings[n - 61];
        out.yaw_rate = (d + 540.0).rem_euclid(360.0) - 180.0;
    }
    let rot = vehicles[0].transform.rot;
    let (nose, right) = (rotate(rot, [0.0, 0.0, 1.0]), rotate(rot, [1.0, 0.0, 0.0]));
    out.pitch = nose[1].clamp(-1.0, 1.0).asin().to_degrees();
    out.roll = right[1].clamp(-1.0, 1.0).asin().to_degrees();
    out.along = vehicles[0].transform.pos[2];
    out
}

/// Writes a document, reads it back and checks it is the vehicle built.
fn write_checked(name: &str, text: &str, rom: &Path, out: Option<&Path>) {
    let (built, built_plan) = parse_with(text, rom).unwrap_or_else(|e| panic!("{name}: {e}"));
    let back = match out {
        Some(folder) => {
            let path = folder.join(format!("{name}.xml"));
            std::fs::write(&path, text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            std::fs::read_to_string(&path).unwrap()
        }
        None => text.to_owned(),
    };
    roxmltree::Document::parse(&back).unwrap_or_else(|e| panic!("{name}: not well-formed: {e}"));
    let (filed, filed_plan) = parse_with(&back, rom).unwrap_or_else(|e| panic!("{name}: {e}"));
    // No two parts in one cell, nothing the original would drop: the state
    // layout applies the original's rule (each voxel of a part, turned,
    // must take a free cell) and refuses the vehicle otherwise.
    let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
    if let Err(e) = sw_core::state::Layout::of(&back, &filed_plan, &mut catalog) {
        panic!("{name}: {e}");
    }
    assert_eq!(crate::player_files::shape(&filed, &filed_plan), crate::player_files::shape(&built, &built_plan), "{name}");
    let drive = filed.logic.as_ref().map(|l| l.drive());
    eprintln!(
        "vehicle file {name}: {} components, {} links, {:.0} kg; {} motor(s), {} rotor(s), {} surface(s), flies {}",
        built.components,
        built_plan.links.len(),
        built.mass,
        drive.map_or(0, |d| d.motors.len()),
        drive.map_or(0, |d| d.rotors.len()),
        drive.map_or(0, |d| d.rudders.len()),
        drive.is_some_and(|d| d.flies())
    );
}

/// The value of a constant, among `candidates`, whose flight is best by
/// `score` (smallest).
fn tune(candidates: &[f32], build: &dyn Fn(f32) -> String, rom: &Path, floor: &Path, seconds: u32, score: &dyn Fn(&Flight) -> f64) -> (f32, Flight) {
    candidates
        .iter()
        .map(|c| (*c, fly(&build(*c), rom, floor, seconds)))
        .min_by(|a, b| score(&a.1).total_cmp(&score(&b.1)))
        .expect("candidates")
}

#[test]
fn documents_are_well_formed() {
    for text in [plane(None, false), plane(Some(0.2), false), plane(None, true), quad(0.5), rotorcraft("heavy_rotor", [0, 0, -1], 0.5, Some(0.0))] {
        roxmltree::Document::parse(&text).unwrap();
        assert!(text.contains("gate_float_constant") && text.contains("battery_small"));
    }
    assert_eq!(plane(Some(0.2), false).matches("control_surface_small").count(), 2);
    assert_eq!(plane(None, true).matches("wing_small").count(), 3);
    assert_eq!(quad(0.5).matches("aircraft_propeller").count(), 4);
}

/// Writes the aircraft into `SW_XML_OUT` (when set) and flies each here.
#[test]
fn test_aircraft_files() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing built");
        return;
    };
    let rom = std::path::PathBuf::from(rom);
    let out = std::env::var("SW_XML_OUT").ok().map(std::path::PathBuf::from);
    if let Some(folder) = &out {
        std::fs::create_dir_all(folder).unwrap_or_else(|e| panic!("{}: {e}", folder.display()));
    }
    let floor = crate::physics::tests::floored("aircraft", 20.0);
    let report = |name: &str, f: &Flight, what: &str| {
        eprintln!(
            "physics: aircraft {name}{what}: rose {:.1} m, thrust/weight {:.2}, left the floor {}, yaw {:.1} deg/s, pitch {:.1}, roll {:.1} deg, {:.0} m along",
            f.rose,
            f.lift,
            f.lifted.map_or("never".to_owned(), |(t, v)| format!("at {t:.1} s going {v:.1} m/s")),
            f.yaw_rate,
            f.pitch,
            f.roll,
            f.along
        )
    };
    // The plane, plain and with its elevator up: the sign that lifts the
    // nose here is the one written.
    let text = plane(None, false);
    write_checked("air_plane", &text, &rom, out.as_deref());
    report("air_plane", &fly(&text, &rom, &floor, 12), "");
    let (up, flight) = tune(&[0.2, -0.2], &|v| plane(Some(v), false), &rom, &floor, 12, &|f| -f.rose);
    write_checked("air_plane_elevator", &plane(Some(up), false), &rom, out.as_deref());
    report("air_plane_elevator", &flight, &format!(" (elevator {up})"));
    // The first plane rolled up to 77 degrees in the original: one with a
    // fin and tailplanes, to fly straight.
    let text = plane(None, true);
    write_checked("air_plane_fin", &text, &rom, out.as_deref());
    report("air_plane_fin", &fly(&text, &rom, &floor, 12), "");
    // Rotorcraft: the collective that lifts at about 1.3 times the weight.
    let collectives: Vec<f32> = (-10..=10).map(|i| i as f32 / 10.0).collect();
    let lift_of = |f: &Flight| if f.lift > 0.0 { (f.lift - 1.3).abs() } else { 10.0 - f.rose };
    let (c, flight) = tune(&collectives, &|c| quad(c), &rom, &floor, 6, &lift_of);
    write_checked("air_quad", &quad(c), &rom, out.as_deref());
    report("air_quad", &flight, &format!(" (collective {c})"));
    // A slow one: about 1.1 times its weight, so that it climbs slowly and
    // its turning can be measured.
    let hover = |f: &Flight| if f.lift > 0.0 { (f.lift - 1.1).abs() } else { 10.0 - f.rose };
    let (c, flight) = tune(&collectives, &|c| quad(c), &rom, &floor, 8, &hover);
    write_checked("air_quad_hover", &quad(c), &rom, out.as_deref());
    report("air_quad_hover", &flight, &format!(" (collective {c})"));
    let (c, flight) = tune(&collectives, &|c| rotorcraft("rotor_coaxial_small", [0, 0, 0], c, None), &rom, &floor, 6, &lift_of);
    write_checked("air_coaxial", &rotorcraft("rotor_coaxial_small", [0, 0, 0], c, None), &rom, out.as_deref());
    report("air_coaxial", &flight, &format!(" (collective {c})"));
    // The first recording's tail-rotor craft (lifting 1.6 times its weight
    // here) did not leave the runway in the original: more collective, for
    // about twice its weight here, on a lighter frame.
    let strong = |f: &Flight| if f.lift > 0.0 { (f.lift - 2.0).abs() } else { 10.0 - f.rose };
    let (c, _) = tune(&collectives, &|c| rotorcraft("heavy_rotor", [0, 0, -1], c, Some(0.0)), &rom, &floor, 6, &strong);
    let yaws: Vec<f32> = (-4..=4).map(|i| i as f32 / 4.0).collect();
    let (yaw, flight) = tune(&yaws, &|y| rotorcraft("heavy_rotor", [0, 0, -1], c, Some(y)), &rom, &floor, 6, &|f| f.yaw_rate.abs());
    write_checked("air_tail_rotor", &rotorcraft("heavy_rotor", [0, 0, -1], c, Some(yaw)), &rom, out.as_deref());
    report("air_tail_rotor", &flight, &format!(" (collective {c}, tail yaw {yaw})"));
    std::fs::remove_dir_all(&floor).unwrap();
}

/// The states the original sent of the aircraft (`state` lines of their
/// trajectory files in `SW_TRUTH`, the vehicle files beside them), read
/// with this server's state layout: for each motor, rotor, propeller and
/// battery, how its numbers went. What the engineers want of a recording
/// is a motor's rps over time; this says whether the recording has it.
#[test]
fn aircraft_states_by_field() {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
    let (folder, rom) = (std::path::PathBuf::from(folder), std::path::PathBuf::from(rom));
    let mut files: Vec<_> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    for file in files {
        let text = std::fs::read_to_string(&file).unwrap();
        let Some(vehicle) = text.lines().find_map(|l| l.strip_prefix("file ")) else { continue };
        let Some(name) = Path::new(vehicle).file_stem().map(|s| s.to_string_lossy().into_owned()) else { continue };
        let Ok(xml) = std::fs::read_to_string(folder.join(format!("{name}.xml"))) else { continue };
        let states: Vec<(u32, Vec<u8>)> = text
            .lines()
            .filter_map(|l| l.strip_prefix("state "))
            .filter_map(|l| {
                let w: Vec<&str> = l.split(' ').collect();
                let hex = w.get(3)?;
                let bytes: Vec<u8> = (0..hex.len()).step_by(2).filter_map(|i| u8::from_str_radix(&hex[i..i + 2], 16).ok()).collect();
                Some((w[0].parse().ok()?, bytes))
            })
            .collect();
        let Ok(plan) = sw_core::blueprint::Blueprint::parse(&xml) else { continue };
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let layout = match sw_core::state::Layout::of(&xml, &plan, &mut catalog) {
            Ok(layout) => layout,
            Err(e) => {
                eprintln!("vehicle state {name}: no layout: {e}");
                continue;
            }
        };
        let sizes: Vec<usize> = states.iter().map(|(_, s)| s.len()).collect();
        eprintln!("vehicle state {name}: {} block(s) of {:?} bytes, the layout has {}", states.len(), sizes.first(), layout.block.len());
        for (part, p) in layout.components.iter().enumerate() {
            let definition = &plan.bodies[p.body as usize].components[p.component as usize].definition;
            if !["motor", "rotor", "propeller", "battery"].iter().any(|k| definition.contains(k)) {
                continue;
            }
            for (field, at, kind) in layout.fields(part) {
                if kind != sw_core::state::Kind::F32 {
                    continue;
                }
                let values: Vec<f32> = states.iter().filter(|(_, s)| s.len() >= at + 4).map(|(_, s)| f32::from_le_bytes(s[at..at + 4].try_into().unwrap())).collect();
                let changes = values.windows(2).filter(|w| w[0] != w[1]).count();
                let shown: Vec<String> = values.iter().step_by((values.len() / 8).max(1)).map(|v| format!("{v:.3}")).collect();
                eprintln!("vehicle state {name} {definition} {field}: {changes} change(s); {}", shown.join(" "));
            }
        }
    }
}
