//! The original's `state` lines in the trajectory files of its recordings
//! (`SW_TRUTH`, written by `tools/extract_trajectory.py`: tick, length of
//! the change, event 45 or 46, the whole block after it) held against the
//! send rule and against what this server writes of a vehicle's state.
//!
//! ```text
//! SW_TRUTH=<folder of *.traj> SW_GAME_ROM=<rom> cargo test -p sw-server recorded_state -- --nocapture
//! ```

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use super::countdown;
use crate::vehicle::{Definition, VehicleState};

/// One `state` line: a change the original sent the recording client.
struct Sent {
    tick: u32,
    len: usize,
    event: u32,
    block: Vec<u8>,
}

/// The lines that say their event and carry the block.
fn sent(text: &str) -> Vec<Sent> {
    text.lines()
        .filter_map(|line| {
            let w: Vec<&str> = line.split(' ').collect();
            if w[0] != "state" || w.len() != 5 {
                return None;
            }
            let hex = w[4].as_bytes();
            let block = hex.chunks(2).map(|pair| u8::from_str_radix(std::str::from_utf8(pair).unwrap_or("00"), 16).unwrap_or(0)).collect();
            Some(Sent { tick: w[1].parse().ok()?, len: w[2].parse().ok()?, event: w[3].parse().ok()?, block })
        })
        .collect()
}

fn files() -> Option<(Vec<PathBuf>, PathBuf)> {
    let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return None };
    let mut files: Vec<PathBuf> = std::fs::read_dir(&folder).ok()?.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "traj")).collect();
    files.sort();
    Some((files, PathBuf::from(rom)))
}

fn word<'a>(text: &'a str, key: &str) -> Option<&'a str> {
    text.lines().find_map(|l| l.strip_prefix(key).and_then(|rest| rest.strip_prefix(' ')))
}

/// The send rule against the recordings: after the original told the
/// recorded vehicle a change of `len` bytes, nothing is told for
/// `countdown(len)` ticks (`sub_1404E9220`), so its next event 46 comes
/// that many ticks later at the soonest - exactly then when nothing else
/// competed. Events 45 answer requests and do not count.
#[test]
fn recorded_state_sends_keep_the_countdown() {
    let Some((files, _)) = files() else { return };
    let (mut pairs, mut exact) = (0, 0);
    for path in &files {
        let text = std::fs::read_to_string(path).unwrap();
        let name = word(&text, "scenario").unwrap_or("?").to_owned();
        let all = sent(&text);
        let told: Vec<&Sent> = all.iter().filter(|s| s.event == 46).collect();
        let mut on_time = 0;
        for pair in told.windows(2) {
            let (this, next) = (pair[0], pair[1]);
            let soonest = this.tick + countdown(this.len) + 1;
            assert!(next.tick >= soonest, "{name}: told {} bytes at {}, again at {} - the countdown allows {soonest} at the soonest", this.len, this.tick, next.tick);
            on_time += usize::from(next.tick == soonest);
        }
        if told.len() > 1 {
            println!("vehicle {name}: {} event(s) 46, {on_time} of {} gaps exactly the countdown", told.len(), told.len() - 1);
        }
        pairs += told.len().saturating_sub(1);
        exact += on_time;
    }
    println!("vehicle state sends of {} recording(s): {pairs} gap(s), {exact} exactly the countdown, the others longer", files.len());
}

/// What a byte of the block is: the class and field of the component it
/// belongs to, or the network or space.
fn label(layout: &sw_core::state::Layout, at: usize) -> String {
    if let Some(part) = layout.components.iter().position(|p| (p.at..p.at + p.len).contains(&at)) {
        let class = layout.components[part].class;
        let field = layout.fields(part).find(|(_, f, kind)| (*f..*f + kind.size()).contains(&at)).map_or("?", |(name, _, _)| name);
        return format!("{class}.{field}");
    }
    if let Some(island) = layout.islands.iter().find(|i| (i.at..i.at + i.len).contains(&at)) {
        return format!("{:?} island", island.kind);
    }
    if layout.volumes.iter().any(|v| (v.at..v.at + v.len).contains(&at)) {
        return "volume".to_owned();
    }
    "?".to_owned()
}

/// The ranges the original changed between the blocks it told, by field,
/// beside the bytes this server writes: which of what the original's
/// simulation moved is written here, which is not. Checks that every
/// recorded block is as long as our layout of the vehicle; prints the rest.
#[test]
fn recorded_state_changes_against_what_this_server_writes() {
    let Some((files, rom)) = files() else { return };
    let mut compared = 0;
    for path in &files {
        let text = std::fs::read_to_string(path).unwrap();
        let all = sent(&text);
        let (Some(name), Some(file)) = (word(&text, "scenario"), word(&text, "file")) else { continue };
        let at = rom.join(file);
        if all.is_empty() || !Path::new(&at).is_file() {
            continue;
        }
        let whole = String::from_utf8_lossy(&std::fs::read(&at).unwrap()).into_owned();
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let Ok(cut) = Definition::cut(&whole, Some(&mut catalog)) else { continue };
        let lengths: Vec<usize> = cut.iter().filter_map(|d| d.state.as_ref().map(|l| l.block.len())).collect();
        let Some(mut definition) = cut.into_iter().find(|d| d.state.as_ref().is_some_and(|l| l.block.len() == all[0].block.len())) else {
            panic!("{name}: the original's block is {} bytes, ours {lengths:?}", all[0].block.len());
        };
        let layout = definition.state.take().expect("found by it");
        let mut logic = definition.logic.take();
        if let Some(logic) = logic.as_mut() {
            // Vehicle construction calls this after Layout::of; without it
            // the fluid writer has no state offsets or compartments.
            logic.fit_state(&layout);
        }
        let state = VehicleState::new(layout.clone(), logic.as_ref());
        let written = logic.as_ref().map_or_else(|| vec![false; layout.block.len()], |l| state.written_by(l));
        // A file cut into several vehicles has the others' blocks too;
        // each is as long as one of ours.
        for s in &all {
            assert!(lengths.contains(&s.block.len()), "{name}: a block of {} bytes at {}, ours {lengths:?}", s.block.len(), s.tick);
        }
        let blocks: Vec<&Sent> = all.iter().filter(|s| s.block.len() == layout.block.len()).collect();
        compared += 1;
        // By field: bytes the original changed, and of those, ours.
        let mut fields: BTreeMap<String, (usize, usize)> = BTreeMap::new();
        for pair in blocks.windows(2) {
            for (i, (a, b)) in pair[0].block.iter().zip(&pair[1].block).enumerate() {
                if a != b {
                    let entry = fields.entry(label(&layout, i)).or_default();
                    entry.0 += 1;
                    entry.1 += usize::from(written[i]);
                }
            }
        }
        let fluid_fields = |field: &str| field.starts_with("24.") || field.starts_with("25.") || field.starts_with("52.slot_fluid_");
        let fluid_changes: usize = fields.iter().filter(|(field, _)| fluid_fields(field)).map(|(_, (n, _))| *n).sum();
        let fluid_written: usize = fields.iter().filter(|(field, _)| fluid_fields(field)).map(|(_, (_, w))| *w).sum();
        let fluid_uncovered: Vec<String> = fields
            .iter()
            .filter(|(field, (n, w))| fluid_fields(field) && n != w)
            .map(|(field, (n, w))| format!("{field} x{}", n - w))
            .collect();
        if !fluid_uncovered.is_empty() {
            if let Some(logic) = logic.as_ref() {
                let blueprint = sw_core::blueprint::Blueprint::parse(&whole).ok();
                for part in &logic.drive().fluids.parts {
                    if part.state == usize::MAX { continue; }
                    let mut changed = 0;
                    let mut uncovered = 0;
                    for pair in blocks.windows(2) {
                        for at in part.state..part.state.saturating_add(64).min(layout.block.len()) {
                            if pair[0].block[at] != pair[1].block[at] {
                                changed += 1;
                                uncovered += usize::from(!written[at]);
                            }
                        }
                    }
                    if changed > 0 && uncovered > 0 {
                        let definition = blueprint.as_ref()
                            .and_then(|plan| plan.bodies.get(part.body as usize))
                            .and_then(|body| body.components.get(part.component as usize));
                        let name = definition.map(|component| component.definition.as_ref()).unwrap_or("?");
                        let water_type = definition.and_then(|component| catalog.get(&component.definition).ok())
                            .map(|kind| kind.water_component_type);
                        eprintln!("fluid volume comp {} {name} water_type {water_type:?} kind {:?} at {} changed {changed} uncovered {uncovered}", part.component, part.kind, part.state);
                    }
                }
            }
        }
        if !fluid_uncovered.is_empty() {
            if let Some(logic) = logic.as_ref() {
                let blueprint = sw_core::blueprint::Blueprint::parse(&whole).ok();
                for part in &logic.drive().fluids.parts {
                    if part.state == usize::MAX { continue; }
                    let mut changed = 0;
                    let mut uncovered = 0;
                    for pair in blocks.windows(2) {
                        for at in part.state..part.state.saturating_add(64).min(layout.block.len()) {
                            if pair[0].block[at] != pair[1].block[at] {
                                changed += 1;
                                uncovered += usize::from(!written[at]);
                            }
                        }
                    }
                    if changed > 0 && uncovered > 0 {
                        let definition = blueprint.as_ref()
                            .and_then(|plan| plan.bodies.get(part.body as usize))
                            .and_then(|body| body.components.get(part.component as usize));
                        let name = definition.map(|component| component.definition.as_ref()).unwrap_or("?");
                        let water_type = definition.and_then(|component| catalog.get(&component.definition).ok())
                            .map(|kind| kind.water_component_type);
                        eprintln!("fluid volume comp {} {name} water_type {water_type:?} kind {:?} at {} changed {changed} uncovered {uncovered}", part.component, part.kind, part.state);
                    }
                }
            }
        }
        assert!(
            fluid_uncovered.is_empty(),
            "{name}: original fluid-state bytes changed but are not written here: {fluid_uncovered:?}"
        );
        if fluid_changes > 0 {
            println!("vehicle {name}: fluid state {fluid_written}/{fluid_changes} changed bytes covered across {} field(s)", fields.iter().filter(|(field, _)| fluid_fields(field)).count());
        }
        let ours: Vec<String> = fields.iter().filter(|(_, (_, w))| *w > 0).map(|(f, _)| f.clone()).collect();
        let not: Vec<String> = fields.iter().filter(|(_, (_, w))| *w == 0).map(|(f, (n, _))| format!("{f} x{n}")).collect();
        println!("vehicle {name}: {} blocks of {} bytes; the original changed {} field(s), {} of them written here: {ours:?}", blocks.len(), layout.block.len(), fields.len(), ours.len());
        println!("vehicle {name}: changed by the original, not written here: {not:?}");
        // The first block the client was given against ours at the spawn.
        let first = &blocks[0].block;
        let mut differ: BTreeMap<String, usize> = BTreeMap::new();
        for (i, (a, b)) in first.iter().zip(state.block()).enumerate() {
            if a != b {
                *differ.entry(label(&layout, i)).or_default() += 1;
            }
        }
        println!("vehicle {name}: the original's first block (tick {}, event {}) against ours at the spawn, bytes apart by field: {differ:?}", blocks[0].tick, blocks[0].event);
    }
    println!("vehicle states compared: {compared} recording(s)");
}
