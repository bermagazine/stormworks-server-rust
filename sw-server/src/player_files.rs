//! Players' own vehicles as vehicle files, for the original server.
//!
//! What a client sends when its player spawns a vehicle at a workbench is the
//! binary form of the vehicle (`spawn-N.bin` under `SW_DUMP_DIR`, as
//! `recorded_client_packets_survive_a_round_trip` and the server's dumps write
//! them, unpacked). The original's `debug_spawn_vehicle` (request 35) loads
//! the text form, the `<vehicle>` document the game saves: this writes that
//! form for each one, through the same transcoding this server spawns a
//! player's vehicle with (`prepare::prepare`, `sw_core::binary::to_xml_as`),
//! with its authors (the players' names and ids) left out. Then it reads the
//! written file back as a vehicle file and checks that it is the same vehicle
//! this server makes of the spawn: bodies, every component's definition,
//! mirroring, place and rotation, the logic links, components and mass.
//!
//! ```text
//! SW_DUMP_DIR=<folders searched for spawn-*.bin, ':' between> SW_GAME_ROM=<rom> SW_XML_OUT=<folder> \
//!     cargo test -p sw-server player_files -- --nocapture
//! ```
//!
//! What the transcoding passes over (settings of a few component classes it
//! cannot read for certain) is missing from the file as it is from what this
//! server spawns; the count is printed per vehicle.

use sw_core::hash::HashSet;
use std::path::{Path, PathBuf};

use crate::vehicle::Definition;

/// The text of a vehicle document without its authors.
fn without_authors(xml: &str) -> String {
    match (xml.find("<authors>"), xml.find("</authors>")) {
        (Some(start), Some(end)) if end > start => format!("{}<authors/>{}", &xml[..start], &xml[end + "</authors>".len()..]),
        _ => xml.to_owned(),
    }
}

/// Every spawn-*.bin under a folder, depth first, sorted.
fn spawns(folder: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let mut folders = vec![folder.to_path_buf()];
    while let Some(folder) = folders.pop() {
        for entry in std::fs::read_dir(&folder).into_iter().flatten().flatten() {
            let path = entry.path();
            let name = entry.file_name().to_string_lossy().into_owned();
            if path.is_dir() {
                folders.push(path);
            } else if name.starts_with("spawn-") && name.ends_with(".bin") {
                out.push(path);
            }
        }
    }
    out.sort();
    out
}

/// A file name for a spawn: the last two folders of the dump folder, its
/// folders under it and its own name, joined with `-`.
fn file_name(dump: &Path, spawn: &Path) -> String {
    let relative = spawn.strip_prefix(dump).unwrap_or(spawn);
    let mut parts: Vec<String> = dump.iter().rev().take(2).map(|p| p.to_string_lossy().into_owned()).collect();
    parts.reverse();
    parts.extend(relative.with_extension("").iter().map(|p| p.to_string_lossy().into_owned()));
    let parts: Vec<String> = parts.iter().filter(|p| *p != "/").map(|p| p.replace(|c: char| !c.is_ascii_alphanumeric() && c != '_', "_")).collect();
    format!("{}.xml", parts.join("-"))
}

/// What of a vehicle must be the same whichever form it was read from.
pub(crate) fn shape(definition: &Definition, plan: &sw_core::blueprint::Blueprint) -> String {
    let mut out = format!("{} bodies, {} components, {} links, mass {:.3}, static {}\n", plan.bodies.len(), definition.components, plan.links.len(), definition.mass, plan.is_static);
    for body in &plan.bodies {
        out += &format!("body {} {:?}\n", body.unique_id, body.components.len());
        for c in &body.components {
            out += &format!("{} {} {:?} {:?} {:?}\n", c.definition, c.mirror, c.position, c.rotation, c.chip);
        }
    }
    for link in &plan.links {
        out += &format!("{link:?}\n");
    }
    out
}

#[test]
fn authors_are_left_out() {
    let xml = "<?xml version=\"1.0\"?><vehicle><authors><author steam_id=\"1\" username=\"x\"/></authors><bodies/></vehicle>";
    assert_eq!(without_authors(xml), "<?xml version=\"1.0\"?><vehicle><authors/><bodies/></vehicle>");
    assert_eq!(without_authors("<vehicle><bodies/></vehicle>"), "<vehicle><bodies/></vehicle>");
    let dump = Path::new("/opt/tmp/dumps-now/r1");
    assert_eq!(file_name(dump, Path::new("/opt/tmp/dumps-now/r1/spawn-12.bin")), "dumps_now-r1-spawn_12.xml");
    assert_eq!(file_name(Path::new("/opt/tmp"), Path::new("/opt/tmp/a/spawn-1.bin")), "opt-tmp-a-spawn_1.xml");
}

/// Writes every spawn under `SW_DUMP_DIR` as a vehicle file into
/// `SW_XML_OUT` and checks that the file reads as the same vehicle.
#[test]
fn player_files_from_spawns() {
    let (Ok(dump), Ok(rom), Ok(out)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM"), std::env::var("SW_XML_OUT")) else {
        eprintln!("SW_DUMP_DIR, SW_GAME_ROM and SW_XML_OUT are not all set: nothing written");
        return;
    };
    // Several dump folders may be given, separated by ':'.
    let (dumps, out): (Vec<PathBuf>, PathBuf) = (dump.split(':').filter(|d| !d.is_empty()).map(PathBuf::from).collect(), PathBuf::from(out));
    std::fs::create_dir_all(&out).unwrap_or_else(|e| panic!("{}: {e}", out.display()));
    let mut catalog = sw_core::definition::Catalog::new(Path::new(&rom).join("data/definitions"));
    let (mut written, mut unread, mut same) = (0, 0, HashSet::default());
    for (dump, spawn) in dumps.iter().flat_map(|d| spawns(d).into_iter().map(move |s| (d.clone(), s))) {
        let sent = std::fs::read(&spawn).unwrap();
        // The same vehicle spawned again is written once.
        if !same.insert(sent.clone()) {
            continue;
        }
        let name = file_name(&dump, &spawn);
        let read = match sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))) {
            Ok(read) => read,
            Err(e) => {
                eprintln!("vehicle file {name}: not read: {e}");
                unread += 1;
                continue;
            }
        };
        let Ok(spawned) = Definition::parse(&read.xml, Some(&mut catalog)) else {
            unread += 1;
            continue;
        };
        let plan = sw_core::blueprint::Blueprint::parse(&read.xml).expect("what this server spawns parses");
        let text = without_authors(&read.xml);
        let path = out.join(&name);
        std::fs::write(&path, &text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        // The file, read back as any vehicle file.
        let back = std::fs::read_to_string(&path).unwrap();
        roxmltree::Document::parse(&back).unwrap_or_else(|e| panic!("{name}: not well-formed: {e}"));
        let filed = Definition::parse(&back, Some(&mut catalog)).unwrap_or_else(|e| panic!("{name}: {e}"));
        let filed_plan = sw_core::blueprint::Blueprint::parse(&back).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(shape(&filed, &filed_plan), shape(&spawned, &plan), "{name}: the file is another vehicle than the spawn");
        let passed: usize = read.passed_over.values().map(|(n, _)| n).sum();
        eprintln!(
            "vehicle file {name}: {} bodies, {} components, {} links, {:.0} kg, {passed} component(s) with settings passed over, {} bytes",
            read.bodies,
            read.components,
            read.links,
            spawned.mass,
            text.len()
        );
        written += 1;
    }
    eprintln!("vehicle files: {written} written to {}, {unread} not read", out.display());
    assert!(written > 0 || unread > 0, "no spawn-*.bin under {dumps:?}");
}
