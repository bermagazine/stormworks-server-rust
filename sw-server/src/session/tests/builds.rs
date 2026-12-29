//! A fuzzer of vehicle documents, players' parts and microprocessors: what
//! it makes of a seed is read, spawned beside an honest vehicle, ticked with
//! everything pressed and turned, saved, restored and taken away.
//!
//! ```text
//! SW_GAME_ROM=<rom> [SW_BUILDS_FROM=<seed>] [SW_BUILDS_COUNT=<n>] [SW_BUILDS_MODE=<name>]
//! [SW_BUILDS_TICKS=60] [SW_BUILDS_OUT=<folder for the documents that fail>]
//!     <test program> session::tests::builds::fuzz --exact --ignored --nocapture
//! SW_BUILDS_FILE=<document> [SW_BUILDS_CUT=<text of the failure>] ... session::tests::builds::again
//! ```
//!
//! The modes: `single`, `assembly`, `file`, `mass`, `chips`, `parts` (these
//! by turns when none is given), `plain`, `large`, `kinds`, and `bytes`, the
//! binary form a client sends (with `SW_CAPTURES`, a folder of recordings,
//! also what is in those: it is kept in memory only).

use super::*;
use std::collections::HashMap as Map;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use sw_core::definition::ComponentDefinition;
use sw_core::space::{set_backend, Backend};

use crate::soak::{alone, doing, idle, live, longer, number, peak, var, watch, watch_peak, what, worked, Rng, AT};
use crate::prepare::{prepare_safely, Came, Ready};
use super::hostile::packs;
use crate::session::lab::{Lab, HERE};

// ---------------------------------------------------------------- numbers

const FLOATS: [&str; 34] = [
    "0", "-1", "1", "1e30", "-1e30", "NaN", "inf", "-inf", "2147483647", "-2147483648", "4294967295", "1e-45", "-1e-45", "3.4028235e38", "-3.4028235e38", "255", "65535", "100000", "0.5", "-0.5", "1e9", "1e-6",
    "2", "3", "7", "-0", "1000", "-1000", "1e15", "1e20", "0.1", "10", "100", "1e6",
];
const INTS: [&str; 26] = [
    "0", "-1", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "15", "16", "31", "32", "33", "63", "64", "127", "255", "256", "65535", "100000", "2147483647", "-2147483648",
];
const COUNTS: [&str; 14] = ["0", "1", "2", "3", "4", "5", "7", "8", "16", "255", "65535", "2147483647", "2147483648", "4294967295"];

// --------------------------------------------------------------- documents

#[derive(Clone, Debug, Default)]
struct El {
    name: String,
    attrs: Vec<(String, String)>,
    kids: Vec<El>,
}

impl El {
    fn new(name: &str) -> El {
        El { name: name.into(), ..El::default() }
    }
    fn with(mut self, name: &str, value: impl ToString) -> El {
        self.set(name, value);
        self
    }
    fn child(mut self, kid: El) -> El {
        self.kids.push(kid);
        self
    }
    fn set(&mut self, name: &str, value: impl ToString) {
        match self.attrs.iter_mut().find(|(n, _)| n == name) {
            Some((_, v)) => *v = value.to_string(),
            None => self.attrs.push((name.into(), value.to_string())),
        }
    }
    fn get(&self, name: &str) -> Option<&str> {
        self.attrs.iter().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }
    fn kid(&mut self, name: &str) -> &mut El {
        if let Some(i) = self.kids.iter().position(|k| k.name == name) {
            return &mut self.kids[i];
        }
        self.kids.push(El::new(name));
        self.kids.last_mut().unwrap()
    }
    fn write(&self, out: &mut String) {
        out.push('<');
        out.push_str(&self.name);
        for (n, v) in &self.attrs {
            let _ = write!(out, " {n}=\"{v}\"");
        }
        if self.kids.is_empty() {
            return out.push_str("/>");
        }
        out.push('>');
        self.kids.iter().for_each(|k| k.write(out));
        let _ = write!(out, "</{}>", self.name);
    }
    fn parse(text: &str) -> Option<El> {
        let mut stack = vec![El::default()];
        for tag in sw_core::xml::tags(text).ok()? {
            if tag.opens {
                let el = El { name: tag.name.into(), attrs: tag.attributes.iter().map(|(n, v)| (n.to_string(), v.to_string())).collect(), kids: Vec::new() };
                stack.push(el);
            }
            if tag.closes {
                let el = stack.pop()?;
                stack.last_mut()?.kids.push(el);
            }
        }
        stack.pop()?.kids.into_iter().next_back()
    }
    fn each(&mut self, depth: usize, f: &mut impl FnMut(&mut El, usize)) {
        f(self, depth);
        self.kids.iter_mut().for_each(|k| k.each(depth + 1, f));
    }
    /// Without its places, colours and numbers.
    fn shape(&self) -> String {
        let mut bare = self.clone();
        bare.each(0, &mut |e, _| {
            e.kids.retain(|k| k.name != "vp");
            e.attrs.retain(|(n, _)| !["ac", "sc", "r"].contains(&n.as_str()) && !n.starts_with("bc"));
        });
        let mut out = String::new();
        bare.write(&mut out);
        out.chars().map(|c| if c.is_ascii_digit() { '0' } else { c }).take(400).collect()
    }
    fn count(&self) -> usize {
        1 + self.kids.iter().map(El::count).sum::<usize>()
    }
}

fn whole(vehicle: &El) -> String {
    let mut text = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>".to_owned();
    vehicle.write(&mut text);
    text
}

fn xyz(name: &str, at: [i32; 3]) -> El {
    El::new(name).with("x", at[0]).with("y", at[1]).with("z", at[2])
}

fn link(kind: u32, from: [i32; 3], to: [i32; 3]) -> El {
    El::new("logic_node_link").with("type", kind).child(xyz("voxel_pos_0", from)).child(xyz("voxel_pos_1", to))
}

fn escaped(text: &str) -> String {
    text.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;").replace('\n', "&#10;")
}

type Turn = [i32; 9];
const STRAIGHT: Turn = [1, 0, 0, 0, 1, 0, 0, 0, 1];

/// The 24 turns of a cube, each axis' row.
fn turns() -> Vec<Turn> {
    let axes: Vec<[i32; 3]> = vec![[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
    let mut out = Vec::new();
    for a in &axes {
        for b in &axes {
            if (0..3).map(|k| a[k] * b[k]).sum::<i32>() == 0 {
                let c = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
                out.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
            }
        }
    }
    out
}

fn turned(m: &Turn, [x, y, z]: [i32; 3]) -> [i32; 3] {
    [0, 1, 2].map(|k| m[k].wrapping_mul(x).wrapping_add(m[3 + k].wrapping_mul(y)).wrapping_add(m[6 + k].wrapping_mul(z)))
}

fn plus(a: [i32; 3], b: [i32; 3]) -> [i32; 3] {
    [0, 1, 2].map(|k| a[k].wrapping_add(b[k]))
}

const WAYS: [[i32; 3]; 6] = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];

// ------------------------------------------------------------------ corpus

/// The game's vehicle documents: their size and place.
fn documents(data: &std::path::Path) -> Vec<(usize, String)> {
    let within = |folder: PathBuf| std::fs::read_dir(folder).into_iter().flatten().flatten().map(|e| e.path()).collect::<Vec<_>>();
    let mut folders: Vec<PathBuf> = within(data.to_owned());
    folders.retain(|f| f.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("preset_vehicles") || n == "debris"));
    folders.extend(within(data.join("missions")));
    let files = folders.into_iter().flat_map(within).filter(|f| f.extension().is_some_and(|e| e == "xml"));
    let mut all: Vec<(usize, String)> = files.filter_map(|f| Some((f.metadata().ok()?.len() as usize, f.to_str()?.to_owned()))).collect();
    all.sort();
    all
}

struct Corpus {
    names: Vec<String>,
    by_class: Vec<(u32, Vec<String>)>,
    samples: Map<String, Vec<El>>,
    /// The other half's name, for the first halves of joints.
    halves: Map<String, String>,
    /// What each class's `<o>` may state: (kind, name, whether a child).
    states: Map<u32, Vec<(String, String, bool)>>,
    docs: Vec<(usize, String)>,
    /// What the game's definitions state in numbers, and in vectors.
    numbers: std::collections::BTreeSet<String>,
    vectors: std::collections::BTreeSet<String>,
    turns: Vec<Turn>,
    catalog: Catalog,
}

impl Corpus {
    fn new(rom: &std::path::Path) -> Corpus {
        let folder = rom.join("data/definitions");
        let mut catalog = Catalog::new(folder.clone());
        let mut names: Vec<String> = std::fs::read_dir(&folder).unwrap().flatten().filter_map(|f| Some(f.file_name().to_str()?.strip_suffix(".xml")?.to_owned())).collect();
        names.sort();
        let mut halves = Map::new();
        let (mut numbers, mut vectors) = (std::collections::BTreeSet::new(), std::collections::BTreeSet::new());
        let mut by: std::collections::BTreeMap<u32, Vec<String>> = Default::default();
        names.retain(|name| {
            let Ok(kind) = catalog.get(name) else { return false };
            let mut key = kind.class;
            if key == 0 && !kind.nodes.is_empty() {
                key = 1000;
            }
            // The families of a class with many kinds count as classes.
            if [16, 24, 44].contains(&key) {
                key = key * 100 + kind.engine_module_type.max(kind.water_component_type).max(kind.weapon_type) % 100;
            }
            by.entry(key).or_default().push(name.clone());
            let text = std::fs::read_to_string(folder.join(format!("{name}.xml"))).unwrap_or_default();
            if let Some(child) = text.split("child_name=\"").nth(1).and_then(|t| t.split('"').next()).filter(|c| !c.is_empty()) {
                halves.insert(name.clone(), child.to_owned());
            }
            if let Some(d) = El::parse(&text) {
                let stated = d.attrs.iter().filter(|(n, v)| v.parse::<f64>().is_ok() && !["type", "flags", "mass"].contains(&n.as_str()));
                numbers.extend(stated.map(|(n, _)| n.clone()));
                vectors.extend(d.kids.iter().filter(|k| k.get("x").or(k.get("y")).or(k.get("z")).is_some()).map(|k| k.name.clone()));
            }
            true
        });
        let mut states: Map<u32, Vec<(String, String, bool)>> = Map::new();
        let mut class = 0;
        for line in include_str!("../../../../sw-core/src/classes.in").lines() {
            let words: Vec<&str> = line.split_whitespace().collect();
            match words[..] {
                ["class", n, ..] => class = n.parse().unwrap(),
                [_, kind, "a", name, ..] => states.entry(class).or_default().push((kind.into(), name.into(), false)),
                [_, kind, "c", name, ..] => states.entry(class).or_default().push((kind.into(), name.into(), true)),
                _ => {}
            }
        }
        // The game's own documents and samples of their parts, as many of a
        // kind as differ in more than numbers and colours.
        let mut docs: Vec<(usize, String)> = documents(&rom.join("data"));
        docs.retain(|(n, _)| *n <= 700_000);
        let mut samples: Map<String, Vec<El>> = Map::new();
        let mut seen: std::collections::HashSet<(String, String)> = Default::default();
        docs.retain(|(_, file)| {
            let text = std::fs::read_to_string(file).unwrap_or_default();
            if !text.contains("<bodies") {
                return false;
            }
            let Some(mut v) = El::parse(&text) else { return true };
            for part in v.kid("bodies").kids.iter_mut().flat_map(|b| std::mem::take(&mut b.kid("components").kids)) {
                let kind = part.get("d").unwrap_or("01_block").to_owned();
                let of = samples.entry(kind.clone()).or_default();
                if of.len() < 40 && seen.insert((kind, part.shape())) {
                    of.push(part);
                }
            }
            true
        });
        Corpus { names, by_class: by.into_iter().collect(), samples, halves, states, docs, numbers, vectors, turns: turns(), catalog }
    }

    fn any(&self, r: &mut Rng) -> String {
        let (_, of) = r.pick(&self.by_class);
        r.pick(of).clone()
    }

    fn kind(&mut self, name: &str) -> Arc<ComponentDefinition> {
        self.catalog.get(name).unwrap_or_default()
    }

    /// A component as some document of the game's has it, or a bare one.
    fn part(&self, r: &mut Rng, name: &str) -> El {
        let sample = self.samples.get(name).filter(|s| !r.one_in(4) && !s.is_empty()).map(|s| r.pick(s).clone());
        let mut el = sample.unwrap_or_else(|| El::new("c").with("d", name).child(El::new("o")));
        el.set("d", name);
        el.attrs.retain(|(n, _)| n != "t");
        el
    }
}

fn put(el: &mut El, at: [i32; 3], turn: &Turn, mirror: u32) {
    if mirror != 0 {
        el.set("t", mirror);
    }
    let o = el.kid("o");
    o.set("r", turn.map(|v| v.to_string()).join(","));
    *o.kid("vp") = xyz("vp", at);
}

// ------------------------------------------------------------- the changes

impl Corpus {
    fn number_for(&self, r: &mut Rng, kind: &str) -> String {
        match kind {
            "f32" | "f64" => (*r.pick(&FLOATS)).into(),
            "bool" => ["true", "false"][r.below(2)].into(),
            "u32" | "u16" | "u8" => (*r.pick(&COUNTS)).into(),
            "str" => ["", "x", "%s%n", "1,2,3", "x*y+z", "(((((((((("][r.below(6)].into(),
            _ => (*r.pick(&INTS)).into(),
        }
    }

    /// Changes something a component states.
    fn tweak(&mut self, r: &mut Rng, c: &mut El) {
        let name = c.get("d").unwrap_or("01_block").to_owned();
        let class = self.kind(&name).class;
        match r.below(12) {
            // One its class has.
            0..=6 => {
                let Some(states) = self.states.get(&class).filter(|s| !s.is_empty()) else { return };
                let (kind, name, child) = r.pick(states).clone();
                let value = self.number_for(r, &kind);
                let o = c.kid("o");
                if child {
                    let o = o.kid(&name);
                    if kind.starts_with("vec") || kind.starts_with("ivec") {
                        for k in ["x", "y", "z", "w"] {
                            let v = self.number_for(r, if kind.starts_with("ivec") { "i32" } else { "f32" });
                            o.set(k, v);
                        }
                    } else {
                        let value = if value.parse::<f32>().is_ok() { self.number_for(r, "f32") } else { value };
                        o.set("value", value.clone());
                        o.set("text", value);
                    }
                } else {
                    o.set(&name, value);
                }
            }
            // One that is there.
            7..=9 => {
                let mut all = 0;
                c.each(0, &mut |e, _| all += e.attrs.len());
                let mut which = r.below(all);
                let (mut a, mut b) = (Rng(r.next()), r.below(8));
                if b == 7 && which == 0 {
                    b = 0;
                }
                c.each(0, &mut |e, _| {
                    if which < e.attrs.len() && which != usize::MAX {
                        if e.attrs[which].0 != "d" && e.attrs[which].0 != "script" {
                            let v = &mut e.attrs[which].1;
                            if v.parse::<i64>().is_ok() && b > 1 {
                                *v = (*a.pick(&INTS)).into();
                            } else if v.parse::<f64>().is_ok() || b == 1 {
                                *v = (*a.pick(&FLOATS)).into();
                            } else if v == "true" || v == "false" {
                                *v = if v == "true" { "false" } else { "true" }.into();
                            }
                        }
                        which = usize::MAX;
                    } else if which != usize::MAX {
                        which -= e.attrs.len();
                    }
                });
            }
            // A child gone, or doubled.
            10 => {
                let o = c.kid("o");
                if !o.kids.is_empty() {
                    let i = r.below(o.kids.len());
                    if r.one_in(2) {
                        o.kids.remove(i);
                    } else {
                        let again = o.kids[i].clone();
                        o.kids.push(again);
                    }
                }
            }
            _ => {
                let o = c.kid("o");
                if o.attrs.len() > 1 {
                    let i = r.below(o.attrs.len());
                    o.attrs.remove(i);
                }
            }
        }
    }

    fn any_turn(&self, r: &mut Rng) -> Turn {
        match r.below(12) {
            0 => [0; 9],
            1 => [0, 1, 2, 3, 4, 5, 6, 7, 8].map(|_| r.around(1)),
            2 => {
                let mut m = *r.pick(&self.turns);
                m[r.below(9)] = r.pick(&INTS).parse().unwrap();
                m
            }
            // Mirrored.
            3 => (*r.pick(&self.turns)).map(|v| -v),
            4..=7 => STRAIGHT,
            _ => *r.pick(&self.turns),
        }
    }

    /// Whole documents changed.
    fn change(&mut self, r: &mut Rng, v: &mut El) {
        let bodies = v.kid("bodies").kids.len();
        if bodies == 0 {
            return;
        }
        let b = r.below(bodies);
        let what = r.below(22);
        let vehicle = v;
        let body = &mut vehicle.kid("bodies").kids[b];
        let n = body.kid("components").kids.len();
        let c = r.below(n);
        match what {
            0..=6 if n > 0 => self.tweak(r, &mut body.kid("components").kids[c]),
            7 if n > 0 => {
                let name = self.any(r);
                body.kid("components").kids[c].set("d", name);
            }
            8 if n > 0 => {
                let turn = self.any_turn(r);
                body.kid("components").kids[c].kid("o").set("r", turn.map(|v| v.to_string()).join(","));
            }
            9 if n > 0 => {
                let far = *r.pick(&[1, 1, 2, 5, 30, 300, 100_000]);
                let at = [r.around(far), r.around(far), r.around(far)];
                *body.kid("components").kids[c].kid("o").kid("vp") = xyz("vp", at);
            }
            10 if n > 0 => {
                let times = *r.pick(&[1, 1, 2, 10, 100]);
                let again = body.kid("components").kids[c].clone();
                body.kid("components").kids.extend(std::iter::repeat_n(again, times));
            }
            11 if n > 0 => {
                body.kid("components").kids.remove(c);
            }
            12 if n > 0 => {
                // Into another body.
                let moved = body.kid("components").kids.remove(c);
                let to = r.below(bodies);
                vehicle.kid("bodies").kids[to].kid("components").kids.push(moved);
            }
            13 if n > 0 => {
                let part = body.kid("components").kids.remove(c);
                let id = 100_000 + r.below(1000);
                let new = El::new("body").with("unique_id", id).child(El::new("components").child(part));
                vehicle.kid("bodies").kids.push(new);
            }
            14 => {
                let new = El::new("body").with("unique_id", r.below(5)).child(El::new("components"));
                let at = r.below(bodies + 1);
                vehicle.kid("bodies").kids.insert(at, new);
            }
            15 => {
                let m = body.kid("local_transform");
                let (row, col) = (r.below(4), r.below(4));
                m.set(&format!("{row}{col}"), r.pick(&FLOATS));
            }
            16 if n > 0 => {
                let t = r.below(9);
                body.kid("components").kids[c].set("t", t);
            }
            17 => {
                body.kids.retain(|k| k.name != "components");
            }
            18 => vehicle.set("is_static", ["true", "false"][r.below(2)]),
            19 => {
                let again = body.clone();
                let times = *r.pick(&[1, 1, 1, 1, 3, 3, 12, 40]);
                vehicle.kid("bodies").kids.extend(std::iter::repeat_n(again, times));
            }
            _ => {
                // The links.
                let mut places = Vec::new();
                for body in &mut vehicle.kid("bodies").kids {
                    for c in &mut body.kid("components").kids {
                        let at = c.kid("o").kid("vp").clone();
                        places.push(["x", "y", "z"].map(|k| at.get(k).and_then(|v| v.parse().ok()).unwrap_or(0)));
                    }
                }
                let links = &mut vehicle.kid("logic_node_links").kids;
                let end = |r: &mut Rng| if places.is_empty() || r.one_in(6) { [r.around(100), r.around(100), r.around(100)] } else { *r.pick(&places) };
                match r.below(4) {
                    0 if !links.is_empty() => {
                        let i = r.below(links.len());
                        links.remove(i);
                    }
                    1 if !links.is_empty() => {
                        let i = r.below(links.len());
                        links[i].set("type", r.below(11));
                    }
                    2 if !links.is_empty() => {
                        let i = r.below(links.len());
                        let to = end(r);
                        *links[i].kid("voxel_pos_1") = xyz("voxel_pos_1", to);
                    }
                    _ => {
                        for _ in 0..*r.pick(&[1, 2, 10, 200]) {
                            let kind = r.below(10) as u32;
                            let (a, b) = (end(r), end(r));
                            links.push(link(kind, a, if r.one_in(5) { a } else { b }));
                        }
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------- new vehicles

struct Placed {
    kind: Arc<ComponentDefinition>,
    el: El,
    at: [i32; 3],
    turn: Turn,
    body: usize,
}

#[derive(Default)]
struct Build {
    parts: Vec<Placed>,
    cells: Map<[i32; 3], usize>,
    bodies: usize,
    links: Vec<El>,
    /// Nodes of what has none in its definition: (kind, gives, place).
    nodes: Vec<(u32, bool, [i32; 3])>,
}

impl Build {
    fn free(&self, kind: &ComponentDefinition, at: [i32; 3], turn: &Turn) -> bool {
        kind.voxels.iter().all(|v| !self.cells.contains_key(&plus(at, turned(turn, v.position))))
    }

    fn add(&mut self, r: &mut Rng, corpus: &mut Corpus, name: &str, at: [i32; 3], turn: Turn, body: usize) {
        let kind = corpus.kind(name);
        let mut el = corpus.part(r, name);
        put(&mut el, at, &turn, 0);
        for v in &kind.voxels {
            self.cells.insert(plus(at, turned(&turn, v.position)), self.parts.len());
        }
        self.bodies = self.bodies.max(body + 1);
        self.parts.push(Placed { kind: kind.clone(), el, at, turn, body });
        if let Some(other) = corpus.halves.get(name).cloned() {
            if r.one_in(12) {
                return;
            }
            let there = plus(at, turned(&turn, kind.voxel_location_child));
            let body = if r.one_in(10) { body } else { self.bodies };
            self.add(r, corpus, &other, there, turn, body);
        }
    }

    /// Puts a part beside one that is there, where the two pass torque,
    /// fluid or the like to each other when there is such a place.
    fn join(&mut self, r: &mut Rng, corpus: &mut Corpus, name: &str) {
        let kind = corpus.kind(name);
        for _ in 0..12 {
            let on = r.below(self.parts.len());
            let there = &self.parts[on];
            let (body, turn, at) = (there.body, there.turn, there.at);
            let (cell, way, passes);
            if !there.kind.couplings.is_empty() && !kind.couplings.is_empty() && r.one_in(2) {
                let c = r.pick(&there.kind.couplings);
                (cell, way, passes) = (c.position, c.orientation, 1000);
            } else if !there.kind.surfaces.is_empty() {
                let s = r.pick(&there.kind.surfaces);
                if s.trans_type == 0 && r.one_in(2) {
                    continue;
                }
                (cell, way, passes) = (s.position, s.orientation, s.trans_type);
            } else {
                let cells = &there.kind.voxels;
                (cell, way, passes) = (if cells.is_empty() { [0; 3] } else { r.pick(cells).position }, r.below(6) as u32, 0);
            }
            let out = turned(&turn, WAYS[way as usize % 6]);
            let cell = plus(plus(at, turned(&turn, cell)), out);
            let mine: Vec<([i32; 3], u32)> = if passes == 1000 {
                kind.couplings.iter().map(|c| (c.position, c.orientation)).collect()
            } else {
                kind.surfaces.iter().filter(|s| s.trans_type == passes).map(|s| (s.position, s.orientation)).collect()
            };
            let (from, facing) = if mine.is_empty() { ([0; 3], r.below(6) as u32) } else { *r.pick(&mine) };
            let back = out.map(|v| -v);
            let fitting: Vec<Turn> = corpus.turns.iter().filter(|t| turned(t, WAYS[facing as usize % 6]) == back).copied().collect();
            let turn = if fitting.is_empty() { STRAIGHT } else { *r.pick(&fitting) };
            let at = plus(cell, turned(&turn, from).map(|v| -v));
            if self.free(&kind, at, &turn) || r.one_in(30) {
                return self.add(r, corpus, name, at, turn, body);
            }
        }
    }

    fn all_nodes(&self) -> Vec<(u32, bool, [i32; 3])> {
        let mut nodes = self.nodes.clone();
        for p in &self.parts {
            nodes.extend(p.kind.nodes.iter().map(|n| (n.kind, n.is_output, plus(p.at, turned(&p.turn, n.position)))));
        }
        nodes
    }

    /// Links from a node that gives to one that takes, of each kind.
    fn wire(&mut self, r: &mut Rng) {
        let nodes = self.all_nodes();
        for (i, &(kind, gives, at)) in nodes.iter().enumerate() {
            if gives && kind != 4 && kind != 3 && kind != 8 || r.one_in(4) {
                continue;
            }
            let others: Vec<[i32; 3]> = nodes.iter().enumerate().filter(|(k, n)| *k != i && n.0 == kind && (n.1 || matches!(kind, 3 | 4 | 8))).map(|(_, n)| n.2).collect();
            if let Some(from) = (!others.is_empty()).then(|| *r.pick(&others)) {
                self.links.push(link(kind, from, at));
            }
        }
        if !nodes.is_empty() && r.one_in(3) {
            for _ in 0..r.below(8) {
                let (a, b) = (*r.pick(&nodes), *r.pick(&nodes));
                let far = [r.around(200), r.around(200), r.around(200)];
                self.links.push(link(if r.one_in(3) { r.below(11) as u32 } else { a.0 }, a.2, if r.one_in(4) { far } else { b.2 }));
            }
        }
    }

    fn vehicle(self) -> El {
        let mut bodies: Vec<El> = (0..self.bodies).map(|i| El::new("body").with("unique_id", i + 1).child(El::new("components"))).collect();
        for p in self.parts {
            bodies[p.body].kids[0].kids.push(p.el);
        }
        let mut all = El::new("bodies");
        all.kids = bodies;
        let mut links = El::new("logic_node_links");
        links.kids = self.links;
        El::new("vehicle").with("data_version", 3).with("bodies_id", self.bodies + 1).child(El::new("authors")).child(all).child(links)
    }
}

/// A script that gives out what no wire should carry.
const DRIVER: &str = "t=0 v={0,1,-1,1e30,-1e30,0/0,1/0,-1/0,1e-45,0.5,3,100,2^31,-2^31,2^32,1e9}\nfunction onTick() t=t+1 for i=1,32 do local x=v[(t//(5+i)+i*SEED)%#v+1] output.setNumber(i,x) output.setBool(i,(t//(3+i)+SEED)%3>0) end end\nfunction onDraw() for i=1,20 do screen.drawText(t*i,i,\"x\") screen.drawTriangleF(v[i%#v+1],2,3,4,5,6) end end";

/// A microprocessor of `nodes` (kind, gives) with `components` in it.
fn chip(at: [i32; 3], nodes: &[(u32, bool)], components: Vec<El>, bridges: Vec<El>) -> (El, Vec<(u32, bool, [i32; 3])>) {
    let wide = 8;
    let long = nodes.len().div_ceil(wide).max(1);
    let mut list = El::new("nodes");
    let mut places = Vec::new();
    for (i, (kind, gives)) in nodes.iter().enumerate() {
        let place = [(i % wide) as i32, 0, (i / wide) as i32];
        places.push((*kind, *gives, plus(at, place)));
        let node = El::new("node").with("orientation", 0).with("label", "n").with("mode", u32::from(!*gives)).with("type", kind).with("description", "").with("flags", 0).child(xyz("position", place));
        list.kids.push(El::new("n").with("id", i + 1).with("component_id", i + 1).child(node));
    }
    let mut inside = El::new("components");
    inside.kids = components;
    let mut bridge = El::new("components_bridge");
    bridge.kids = bridges;
    let group = El::new("group").with("id", 0).child(inside).child(bridge).child(El::new("groups"));
    let definition = El::new("microprocessor_definition").with("name", "m").with("width", wide).with("length", long).with("id_counter", 1000).with("id_counter_node", nodes.len() + 1).child(list).child(group);
    let mut el = El::new("c").with("d", "microprocessor").child(El::new("o").child(definition));
    put(&mut el, at, &STRAIGHT, 0);
    (el, places)
}

fn object(kind: u32, id: usize) -> El {
    El::new("c").with("type", kind).child(El::new("object").with("id", id))
}

fn source(name: &str, id: usize, node: usize) -> El {
    El::new(name).with("component_id", id).with("node_index", node)
}

/// The bridge's kind of a node.
fn bridge(kind: u32, gives: bool) -> u32 {
    let pair = match kind {
        0 => 0,
        1 => 2,
        5 => 4,
        6 => 6,
        _ => 8,
    };
    pair + u32::from(gives)
}

fn driver(r: &mut Rng, at: [i32; 3], script: &str) -> (El, Vec<(u32, bool, [i32; 3])>) {
    let mut nodes = vec![(5, true), (5, false), (6, false), (6, true)];
    nodes.extend((0..28).map(|i| (u32::from(i % 2 == 0), true)));
    let bridges: Vec<El> = nodes
        .iter()
        .enumerate()
        .map(|(i, (kind, gives))| {
            let mut c = object(bridge(*kind, *gives), i + 1);
            let from = match (kind, gives) {
                (5, true) => source("in1", 100, 0),
                (6, true) => source("in1", 100, 1),
                (_, true) => source("in1", 101 + i, 0),
                _ => return c,
            };
            c.kids[0].kids.push(from);
            c
        })
        .collect();
    let mut inside = Vec::new();
    let mut script_part = object(56, 100);
    script_part.kids[0].set("script", escaped(&script.replace("SEED", &r.below(97).to_string())));
    script_part.kids[0].kids.push(source("in1", 2, 0));
    script_part.kids[0].kids.push(source("in2", 3, 0));
    inside.push(script_part);
    for i in 4..32 {
        // Readers of its composite: numbers are 31, on/off 29.
        let mut reader = object(if i % 2 == 0 { 31 } else { 29 }, 101 + i);
        reader.kids[0].set("i", i - 4);
        reader.kids[0].kids.push(source("in1", 100, 0));
        inside.push(reader);
    }
    chip(at, &nodes, inside, bridges)
}

const EXPRESSIONS: [&str; 18] = [
    "x+y", "x/0", "x%0", "sin(x)/y", "((((((((((x))))))))))", "x^y^z^w", "-----x", "clamp(x,y,z)", "min(x,", "lerp(a,b)", "1e999", "x*(", ")", "", "atan(y,x)*1e38*1e38", "x|y|z", "pi2*len(x,y)", "a b c d e f",
];

impl Corpus {
    fn single(&mut self, r: &mut Rng) -> El {
        let name = self.any(r);
        let mut b = Build::default();
        let how = r.below(6);
        let count = [1, 1, 2, 3, 5, 2][how];
        let turn = if how == 1 { [1, 0, 0, 0, -1, 0, 0, 0, -1] } else { self.any_turn(r) };
        let step = if how == 5 { [0; 3] } else { [r.around(1), r.around(1), r.around(1)] };
        b.add(r, self, "01_block", [0, -1, 0], STRAIGHT, 0);
        for i in 0..count {
            b.add(r, self, &name, step.map(|v| v * i), turn, 0);
        }
        let (chip, nodes) = driver(r, [0, -20, 0], DRIVER);
        b.nodes = nodes;
        for _ in 0..3 {
            b.wire(r);
        }
        let mut v = b.vehicle();
        v.kids[1].kids[0].kids[0].kids.push(chip);
        for _ in 0..r.below(4) {
            let parts = &mut v.kids[1].kids[0].kids[0].kids;
            let i = r.below(parts.len());
            self.tweak(r, &mut parts[i]);
        }
        v
    }

    fn assembly(&mut self, r: &mut Rng) -> El {
        let mut b = Build::default();
        let first = if r.one_in(2) { "01_block".to_owned() } else { self.any(r) };
        b.add(r, self, &first, [0; 3], STRAIGHT, 0);
        // A family together, or anything.
        let family: Option<Vec<String>> = (!r.one_in(3)).then(|| (0..1 + r.below(3)).flat_map(|_| r.pick(&self.by_class).1.clone()).collect());
        let most = *r.pick(&[6, 20, 60]);
        for _ in 0..2 + r.below(most) {
            let name = match &family {
                Some(f) if !r.one_in(5) => r.pick(f).clone(),
                _ => self.any(r),
            };
            b.join(r, self, &name);
        }
        let mut chips = Vec::new();
        for i in 0..r.below(3) {
            let (chip, nodes) = driver(r, [i as i32 * 9, -40, 0], DRIVER);
            b.nodes.extend(nodes);
            chips.push(chip);
        }
        b.wire(r);
        let mut v = b.vehicle();
        v.kids[1].kids[0].kids[0].kids.extend(chips);
        if r.one_in(2) {
            let n = r.below(6);
            for _ in 0..n {
                let body = r.below(v.kids[1].kids.len());
                let parts = &mut v.kids[1].kids[body].kids[0].kids;
                if !parts.is_empty() {
                    let i = r.below(parts.len());
                    self.tweak(r, &mut parts[i]);
                }
            }
        }
        if r.one_in(6) {
            self.change(r, &mut v);
        }
        v
    }

    fn file(&mut self, r: &mut Rng, most: usize) -> El {
        loop {
            let (n, name) = r.pick(&self.docs).clone();
            if n > most {
                continue;
            }
            let Some(mut v) = std::fs::read(&name).ok().and_then(|t| El::parse(&String::from_utf8_lossy(&t))) else { continue };
            if r.one_in(8) {
                // Two of them in one.
                let (n, other) = r.pick(&self.docs).clone();
                if n <= most {
                    if let Some(mut o) = std::fs::read(&other).ok().and_then(|t| El::parse(&String::from_utf8_lossy(&t))) {
                        let bodies = std::mem::take(&mut o.kid("bodies").kids);
                        v.kid("bodies").kids.extend(bodies);
                        let links = std::mem::take(&mut o.kid("logic_node_links").kids);
                        v.kid("logic_node_links").kids.extend(links);
                    }
                }
            }
            let most = *r.pick(&[2, 6, 30]);
            for _ in 0..r.below(most) + 1 {
                self.change(r, &mut v);
            }
            return v;
        }
    }

    /// Many of one kind.
    fn mass(&mut self, r: &mut Rng) -> El {
        let name = self.any(r);
        let count = *r.pick(&[50, 200, 600, 1500, 3000]);
        self.mass_of(r, &name, count, None)
    }

    fn mass_of(&mut self, r: &mut Rng, name: &str, count: usize, apart: Option<bool>) -> El {
        let kind = self.kind(name);
        let span = |k: usize| (kind.voxel_max[k] - kind.voxel_min[k] + 1).clamp(1, 40);
        let gap = i32::from(r.one_in(3));
        let mut b = Build::default();
        let side = [(count as f64).cbrt().ceil() as i32, (count as f64).sqrt().ceil() as i32, count as i32][r.below(3)].clamp(1, 200 / span(0).max(1));
        let apart = apart.unwrap_or_else(|| r.one_in(4));
        for i in 0..count as i32 {
            let cell = [i % side, i / (side * side), i / side % side];
            let at = [0, 1, 2].map(|k| cell[k] * (span(k) + gap));
            let body = if apart { b.bodies } else { 0 };
            b.add(r, self, name, at, STRAIGHT, body);
        }
        let (chip, nodes) = driver(r, [0, -60, 0], DRIVER);
        b.nodes = nodes;
        match r.below(4) {
            0 => {}
            1 if count <= 600 => b.wire(r),
            _ => {
                // A ring, or a star.
                let nodes = b.all_nodes();
                let kinds: Vec<u32> = nodes.iter().map(|n| n.0).collect();
                for kind in [0, 1, 3, 4, 5, 6, 7, 8] {
                    if !kinds.contains(&kind) {
                        continue;
                    }
                    let these: Vec<_> = nodes.iter().filter(|n| n.0 == kind).collect();
                    let star = r.one_in(2);
                    for (i, n) in these.iter().enumerate() {
                        let from = these[if star { 0 } else { (i + 1) % these.len() }];
                        b.links.push(link(kind, from.2, n.2));
                    }
                }
            }
        }
        let mut v = b.vehicle();
        v.kids[1].kids[0].kids[0].kids.push(chip);
        v
    }

    /// A microprocessor with anything in it.
    fn chips(&mut self, r: &mut Rng) -> El {
        let count = *r.pick(&[3, 20, 100, 800]);
        let nodes: Vec<(u32, bool)> = (0..2 + r.below(14)).map(|_| (*r.pick(&[0, 1, 5, 5, 6, 7]), r.one_in(2))).collect();
        let ids = count + nodes.len();
        let any = |r: &mut Rng, name: &str| source(name, if r.one_in(20) { 0 } else { 1 + r.below(ids) }, if r.one_in(10) { r.below(40) } else { r.below(2) });
        let bridges = nodes
            .iter()
            .enumerate()
            .map(|(i, (kind, gives))| {
                let mut c = object(bridge(*kind, *gives), i + 1);
                let from = any(r, "in1");
                c.kids[0].kids.push(from);
                c
            })
            .collect();
        let mut inside = Vec::new();
        for i in 0..count {
            let kind = r.below(61) as u32;
            let mut c = object(kind, nodes.len() + 1 + i);
            let o = &mut c.kids[0];
            for k in 1..=8 {
                let from = any(r, &format!("in{k}"));
                o.kids.push(from);
            }
            for name in ["inc", "inoff"] {
                let from = any(r, name);
                o.kids.push(from);
            }
            for name in ["min", "max", "n", "v", "r", "i", "kp", "ki", "kd", "e"] {
                if r.one_in(2) {
                    let v = *r.pick(&FLOATS);
                    o.kids.push(El::new(name).with("text", v).with("value", v));
                }
            }
            for name in ["ct", "dt", "on", "off", "memory"] {
                o.set(name, r.pick(&FLOATS));
            }
            for name in ["i", "count", "offset", "m", "u"] {
                if r.one_in(2) {
                    o.set(name, r.pick(&INTS));
                }
            }
            o.set("e", escaped(r.pick(&EXPRESSIONS)));
            o.set("name", "p");
            if kind == 56 {
                if r.one_in(4) || inside.len() < 3 {
                    let script = r.pick(&SCRIPTS).replace("SEED", "3");
                    o.set("script", escaped(&script));
                } else {
                    c.set("type", 6);
                }
            }
            inside.push(c);
        }
        let mut b = Build::default();
        b.add(r, self, "01_block", [0; 3], STRAIGHT, 0);
        for i in 0..3 {
            let name = self.any(r);
            b.add(r, self, &name, [i * 6 - 6, 4, 0], STRAIGHT, 0);
        }
        let (chip, places) = chip([0, 1, 0], &nodes, inside, bridges);
        b.nodes = places;
        b.wire(r);
        let mut v = b.vehicle();
        v.kids[1].kids[0].kids[0].kids.push(chip);
        v
    }
}

/// Hostile, but within what a script may do; none is to last long.
const SCRIPTS: [&str; 16] = [
    DRIVER,
    "function onTick() x=nil+1 end",
    "function onTick() output.setNumber(1,string.rep) output.setBool({},{}) end",
    "function f(n) return f(n+1)+1 end function onTick() f(0) end",
    "function onTick() for i=1,32 do output.setNumber(i,input.getNumber(33-i)*1e30) output.setBool(i,not input.getBool(i)) end end",
    "t={} for i=1,100 do t={t} end function onTick() output.setNumber(1,t) end",
    "function onTick() output.setNumber(0/0,1) output.setNumber(1e30,1) output.setBool(-1,true) output.setNumber(33,1) end",
    "function onTick() for i=1,200 do async.httpGet(i*1000,'/'..string.rep('x',i)) end end function httpReply(p,r,s) end",
    "function onDraw() for i=1,3000 do screen.drawLine(0/0,1e30,-1e30,i) end screen.drawMap(0/0,1/0,-1/0) screen.setColor(0/0,1e30,-5) screen.drawTextBox(1,1,1e30,-1,string.rep('a',9999)) end",
    "a='' function onTick() a=a..string.rep('y',1000) if #a>1e6 then a='' end end",
    "function onTick() local s=string.format('%99.99f',1e300) string.format('%s',nil) end",
    "function onTick() local x=property.getNumber(string.rep('p',5000)) local y=property.getText(nil) output.setNumber(1,input.getNumber(-5) or 0) end",
    "function onTick() table.sort({3,1,2,5,4,9,8,7},function(a,b) return true end) end",
    "function onTick() local t={} t[0/0]=1 end",
    "while true do end",
    "function onTick() local a,b=pcall and 1 or 2 string.gsub(string.rep('a',300),'a*a*b','x') end",
];

// ---------------------------------------------------------- players' parts

fn definition_text(r: &mut Rng, corpus: &Corpus) -> String {
    let class = r.below(68);
    let mut d = El::new("definition").with("name", "z").with("category", 0).with("type", class).with("mass", if r.one_in(3) { r.pick(&FLOATS) } else { "3" }).with("value", 1);
    d.set("flags", if r.one_in(2) { "0".to_owned() } else { (r.next() & 0xFFFF_FFFF & r.next()).to_string() });
    // Every other number a definition may state.
    for name in &corpus.numbers {
        if r.one_in(10) || name.ends_with("_type") && r.one_in(2) {
            let v = if r.one_in(2) { r.below(12).to_string() } else if r.one_in(2) { (*r.pick(&INTS)).to_owned() } else { (*r.pick(&FLOATS)).to_owned() };
            d.set(name, v);
        }
    }
    let side = *r.pick(&[1, 1, 2, 3, 6]);
    let mut cells = El::new("voxels");
    for _ in 0..1 + r.below(side * side) {
        let far = if r.one_in(40) { 1000 } else { side as i32 };
        let at = [r.around(far), r.around(far), r.around(far)];
        cells.kids.push(El::new("voxel").with("flags", r.below(3)).with("physics_shape", r.below(12)).child(xyz("position", at)));
    }
    let place = |r: &mut Rng, name: &str| if r.one_in(30) { xyz(name, [r.around(1000), 0, 0]) } else { xyz(name, [r.around(side as i32), r.around(side as i32), r.around(side as i32)]) };
    let mut faces = El::new("surfaces");
    let mut wet = El::new("buoyancy_surfaces");
    for _ in 0..r.below(12) {
        let kind = |r: &mut Rng, p: El| El::new("surface").with("orientation", r.below(7)).with("rotation", r.below(5)).with("shape", r.below(10)).with("trans_type", r.below(6)).child(p);
        let p = place(r, "position");
        faces.kids.push(kind(r, p));
        let p = place(r, "position");
        wet.kids.push(kind(r, p));
    }
    let mut nodes = El::new("logic_nodes");
    for _ in 0..r.below(9) {
        let p = place(r, "position");
        nodes.kids.push(El::new("logic_node").with("orientation", r.below(6)).with("label", "l").with("mode", r.below(2)).with("type", r.below(10)).child(p));
    }
    let mut joins = El::new("couplings");
    for _ in 0..r.below(4) {
        let p = place(r, "position");
        joins.kids.push(El::new("coupling").with("orientation", r.below(7)).with("alignment", r.below(4)).with("coupling_type", ["crankshaft", "manifold", "belt", "x"][r.below(4)]).with("coupling_name", ["a", "b", "in", "out"][r.below(4)]).with("coupling_gender", r.below(3)).child(p));
    }
    d.kids = vec![faces, wet, nodes, joins, cells];
    for name in &corpus.vectors {
        if !r.one_in(4) {
            continue;
        }
        let v = [0, 1, 2].map(|_| if r.one_in(3) { (*r.pick(&FLOATS)).to_owned() } else { r.around(2).to_string() });
        d.kids.push(El::new(name).with("x", &v[0]).with("y", &v[1]).with("z", &v[2]));
    }
    let mut out = "<?xml version=\"1.0\"?>".to_owned();
    d.write(&mut out);
    out
}

/// Parts of a player's own and a vehicle of them.
fn own_parts(r: &mut Rng, corpus: &mut Corpus) -> (El, Vec<u8>) {
    static NAMES: AtomicU64 = AtomicU64::new(0);
    let base = NAMES.fetch_add(1, Relaxed);
    let count = 1 + r.below(3);
    let mut texts: Vec<(String, String, String)> = Vec::new();
    for i in 0..count {
        let text = if r.one_in(2) {
            // One of the game's, with numbers changed.
            let name = corpus.any(r);
            let folder = corpus.catalog.dir().unwrap().join(format!("{name}.xml"));
            let mut d = El::parse(&std::fs::read_to_string(folder).unwrap()).unwrap_or_default();
            for _ in 0..1 + r.below(6) {
                let mut all = 0;
                d.each(0, &mut |e, _| all += e.attrs.len());
                let most = if r.one_in(2) { d.attrs.len() } else { all };
                let mut which = r.below(most);
                let mut a = Rng(r.next());
                d.each(0, &mut |e, _| {
                    if which == usize::MAX {
                    } else if which < e.attrs.len() {
                        if e.attrs[which].1.parse::<f64>().is_ok() {
                            e.attrs[which].1 = if a.one_in(3) { a.below(70).to_string() } else if a.one_in(2) { (*a.pick(&INTS)).into() } else { (*a.pick(&FLOATS)).into() };
                        }
                        which = usize::MAX;
                    } else {
                        which -= e.attrs.len();
                    }
                });
            }
            let mut text = "<?xml version=\"1.0\"?>".to_owned();
            d.write(&mut text);
            text
        } else {
            definition_text(r, corpus)
        };
        let script = r.pick(&["", "function onTick() end", "function onParse() a=parser.parseNumber('a',0/0) end function onTick() component.setOutputLogicSlotFloat(0,0/0) end"]).to_string();
        texts.push((format!("z{base}.{i}"), text, script));
    }
    let list: Vec<(&str, &str, &str)> = texts.iter().map(|(a, b, c)| (&a[..], &b[..], &c[..])).collect();
    let packed = packs(&list);
    let mut components = El::new("components").child(corpus.part(r, "01_block"));
    let mut links = El::new("logic_node_links");
    for i in 0..1 + r.below(8) as i32 {
        let mut el = El::new("c").with("d", &r.pick(&texts).0).child(El::new("o"));
        let turn = corpus.any_turn(r);
        put(&mut el, [r.around(3), i, r.around(3)], &turn, if r.one_in(6) { r.below(8) as u32 } else { 0 });
        components.kids.push(el);
    }
    for _ in 0..r.below(12) {
        let kind = r.below(9) as u32;
        let (a, b) = ([r.around(4), r.around(8), r.around(4)], [r.around(4), r.around(8), r.around(4)]);
        links.kids.push(link(kind, a, b));
    }
    let v = El::new("vehicle").with("data_version", 3).with("bodies_id", 2).child(El::new("authors")).child(El::new("bodies").child(El::new("body").with("unique_id", 1).child(components))).child(links);
    (v, packed)
}

/// What a seed stands for.
fn made(corpus: &mut Corpus, seed: u64, mode: Option<&str>) -> (&'static str, El, Vec<u8>) {
    let mut r = Rng(seed);
    let r = &mut r;
    let dice = r.below(100);
    let mode = mode.unwrap_or(match dice {
        0..=24 => "single",
        25..=54 => "assembly",
        55..=74 => "file",
        75 => "mass",
        76..=84 => "chips",
        _ => "parts",
    });
    match mode {
        "single" => ("single", corpus.single(r), Vec::new()),
        "assembly" => ("assembly", corpus.assembly(r), Vec::new()),
        "file" => ("file", corpus.file(r, 40_000), Vec::new()),
        // The game's own as they are, for comparison.
        "plain" => {
            let (_, name) = &corpus.docs[seed as usize % corpus.docs.len()];
            ("plain", std::fs::read(name).ok().and_then(|t| El::parse(&String::from_utf8_lossy(&t))).unwrap(), Vec::new())
        }
        "large" => ("large", corpus.file(r, 700_000), Vec::new()),
        // A thousand of each kind in turn.
        "kinds" => {
            let name = corpus.names[seed as usize % corpus.names.len()].clone();
            ("kinds", corpus.mass_of(r, &name, 1000, Some(false)), Vec::new())
        }
        "mass" => ("mass", corpus.mass(r), Vec::new()),
        "chips" => ("chips", corpus.chips(r), Vec::new()),
        "parts" => {
            let (v, packed) = own_parts(r, corpus);
            ("parts", v, packed)
        }
        other => panic!("{other}?"),
    }
}

// --------------------------------------------------------------- the world

const HONEST: &str = r#"<?xml version="1.0" encoding="UTF-8"?><vehicle data_version="3" bodies_id="2"><authors/><bodies><body unique_id="1"><components><c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp/></o></c><c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp x="1"/></o></c><c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp x="2"/></o></c><c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp z="1"/></o></c><c d="01_block"><o r="1,0,0,0,1,0,0,0,1"><vp z="2"/></o></c></components></body></bodies><logic_node_links/></vehicle>"#;

struct Scene {
    s: Sessions,
    cfg: ServerConfig,
    honest: u32,
    stood: [f64; 3],
}

static LAST: Mutex<String> = Mutex::new(String::new());
static HELD: AtomicUsize = AtomicUsize::new(0);
static TRACE: AtomicBool = AtomicBool::new(false);

/// Since when, by the clock and by the processor.
#[derive(Clone, Copy)]
struct Since(Instant, u64);

impl Since {
    fn now() -> Since {
        Since(Instant::now(), worked())
    }
}

/// How long each step took in all, ms of the clock.
static SPENT: Mutex<Vec<(String, f64)>> = Mutex::new(Vec::new());

fn read(catalog: &mut Catalog, text: &[u8], packed: &[u8]) -> Result<Ready, String> {
    let sent = sw_proto::pack::pack(text);
    let order = catalog.brought().next();
    let packs = if packed.is_empty() { Vec::new() } else { sw_proto::pack::pack(packed) };
    // As on the thread that reads: 2 MB of stack.
    let done = std::thread::scope(|scope| {
        let work = || {
            let mut stages = Default::default();
            let done = prepare_safely(&sent, &Came { packs, by: 42, order }, Some(catalog), &mut stages, || (), || ());
            if var("SW_BUILDS_STAGES").is_some() {
                println!("read: {}", stages.slowest(6));
            }
            done
        };
        std::thread::Builder::new().stack_size(2 << 20).spawn_scoped(scope, work).unwrap().join().unwrap()
    });
    catalog.brought().taken(order);
    done
}

impl Scene {
    fn new(rom: &std::path::Path, war: bool, rich: bool) -> Scene {
        let cfg = ServerConfig {
            vehicle_damage: war, player_damage: war, npc_damage: war, ceasefire: !war,
            infinite_batteries: rich, infinite_fuel: rich, infinite_ammo: rich, infinite_money: true,
            dlc_weapons: true, dlc_arid: true, dlc_space: true,
            ..ServerConfig::default()
        };
        let mut s = Sessions::new();
        s.weapon_dlc_enabled = true;
        let mut world = crate::world::tests::sample();
        world.set_settings(&cfg.game_settings(Default::default())).unwrap();
        s.set_world(world);
        s.set_definitions(Catalog::new(rom.join("data/definitions")));
        s.set_game(Some(rom), false, 30);
        s.set_physics(Some(rom.to_owned()));
        let mut hello = good_handshake();
        hello.dlc_flags = handshake::DLC_WEAPONS | handshake::DLC_ARID | handshake::DLC_SPACE;
        tick(&mut s, &cfg, 1, 42, &[Message::Handshake(hello)]);
        tick(&mut s, &cfg, 1, 42, &[Message::SetLoaded]);
        for _ in 0..30 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        let ready = read(s.catalog.as_mut().unwrap(), HONEST.as_bytes(), &[]).unwrap();
        let place = Transform { pos: [HERE[0] + 6.0, HERE[1] + 0.5, HERE[2] + 6.0], ..Default::default() };
        let honest = s.spawn_vehicles("honest", ready.definitions, place).unwrap()[0];
        s.stream_now();
        for _ in 0..60 {
            tick(&mut s, &cfg, 1, 42, &[]);
        }
        let stood = s.world.as_ref().unwrap().record(honest).unwrap().pose(0).0;
        let player = s.peers[0].character.as_ref().map(Object::position);
        let told = texts(&mut s);
        assert_eq!(s.world.as_ref().unwrap().spawned().len(), 1, "the honest vehicle is not loaded, the player at {player:?}: {told:#?}");
        s.take_log();
        Scene { s, cfg, honest, stood }
    }

    fn ids(&self) -> Vec<u32> {
        self.s.world.as_ref().unwrap().records().map(|v| v.id).filter(|id| *id != self.honest).collect()
    }

    fn clear(&mut self) {
        for id in self.ids() {
            self.s.despawn_vehicle(id);
        }
    }
}

#[derive(Default)]
struct Found {
    notes: Vec<String>,
    refused: Option<String>,
    parts: usize,
    loaded: usize,
    /// Bytes the vehicles held at their last tick.
    held: usize,
}

/// Whether what a client is sent has a place that is no number (NOWHERE), or
/// far out of the world (FAR: a tank filled with 1e20 flies there, and would
/// in the original).
fn told_nowhere(out: &[Outgoing], found: &mut Found) {
    fn bad(v: impl IntoIterator<Item = f64>) -> bool {
        v.into_iter().any(|v| !v.is_finite())
    }
    let mut note = |sort: &str, what: String| {
        let kind: String = what.chars().take_while(|c| *c != '{' && *c != '(').collect();
        if !found.notes.iter().any(|n| n.starts_with(&format!("{sort} {kind}"))) {
            found.notes.push(format!("{sort} {what}"));
        }
    };
    for m in out.iter().flat_map(|o| o.messages.iter().chain(&o.bulk)) {
        match m {
            Message::TransformStream(t) => {
                for v in &t.vehicles {
                    let (q, p) = v.place;
                    if bad(p) || bad(q.map(f64::from)) || v.others.iter().any(|(q, p)| bad(q.map(f64::from)) || bad(p.map(f64::from))) {
                        note("NOWHERE", format!("in the stream (vehicle {}): {:?}", v.vehicle_id, v.place));
                    } else if p.iter().any(|v| v.abs() > 1e12) {
                        note("FAR", format!("in the stream (vehicle {}): {:?}", v.vehicle_id, v.place));
                    }
                }
            }
            Message::Update(u) => {
                let Pool::Items(items) = &u.events else { continue };
                for item in items.iter().filter(|i| ![27, 45, 50].contains(&i.type_id)) {
                    let Some(e) = Event::decode_body(item.type_id, &mut sw_proto::Reader::new(&item.body)) else { continue };
                    let text = format!("{e:?}");
                    if text.contains("NaN") || text.contains("inf") && !text.contains("info") {
                        note("NOWHERE", format!("in event {}: {}", item.type_id, &text[..text.len().min(300)]));
                    }
                }
            }
            _ => {}
        }
    }
}

struct Run<'a> {
    ticks: usize,
    seed: u64,
    again: Option<&'a mut Scene>,
    /// Long steps are measured a second time by whoever asks.
    slow: u128,
    /// The plain vehicle after one that came to nowhere.
    probe: bool,
}

/// A tick; the player's client says something now and then.
fn turn(s: &mut Sessions, cfg: &ServerConfig) -> Vec<Outgoing> {
    let says = [request(1, Vec::new())];
    let says = if s.network_tick() % 40 == 0 { &says[..] } else { &[] };
    tick(s, cfg, 1, 42, says)
}

/// Spawns, ticks, saves, restores and takes away.
fn play(scene: &mut Scene, text: &[u8], packed: &[u8], run: Run) -> Found {
    let mut found = Found::default();
    let r = &mut Rng(run.seed ^ 0xABCD);
    let slow = run.slow;
    let long = |what: &str, since: Since, most: u128, found: &mut Found| {
        let took = since.0.elapsed();
        {
            let mut spent = SPENT.lock().unwrap();
            let key: String = what.chars().filter(|c| !c.is_ascii_digit()).collect();
            match spent.iter_mut().find(|(n, _)| *n == key) {
                Some((_, ms)) => *ms += took.as_secs_f64() * 1e3,
                None => spent.push((key, took.as_secs_f64() * 1e3)),
            }
        }
        let ms = took.as_millis();
        if ms > most && found.notes.len() < 12 {
            let work = worked() - since.1;
            if u128::from(work) * 10 > most * 7 {
                let mut zones = sw_core::prof::take();
                zones.sort_by_key(|z| std::cmp::Reverse(z.1));
                let zones: Vec<String> = zones.iter().take(7).map(|(n, t, c)| format!("{}: {} ms/{c}", n.split('(').next().unwrap().trim(), t.as_millis())).collect();
                found.notes.push(format!("SLOW {what}: {ms} ms, {work} ms of work; {}", zones.join(", ")));
            }
        }
    };
    doing("read");
    let empty = live().0;
    let since = Since::now();
    LAST.lock().unwrap().clear();
    let read = read(scene.s.catalog.as_mut().unwrap(), text, packed);
    long("read", since, 1500 + text.len() as u128 / 50, &mut found);
    let ready = match read {
        Ok(ready) => ready,
        Err(e) => {
            let panic = LAST.lock().unwrap().clone();
            if !panic.is_empty() {
                found.notes.push(format!("CAUGHT {panic}"));
            }
            found.refused = Some(e);
            return found;
        }
    };
    if ready.definitions.is_empty() {
        found.refused = Some("nothing in it".into());
        return found;
    }
    found.parts = ready.definitions.iter().map(|d| d.components).sum();
    let at = if r.one_in(3) { [HERE[0] + 900.0, 2.0, HERE[2] + 900.0] } else { [HERE[0] + 4.0 + r.below(20) as f64, HERE[1] + 2.0 + r.below(4) as f64, HERE[2] - 8.0] };
    doing("spawn");
    let since = Since::now();
    let ids = scene.s.spawn_vehicles("built", ready.definitions, Transform { pos: at, ..Default::default() }).unwrap();
    long("spawn", since, slow, &mut found);
    let since = Since::now();
    scene.s.stream_now();
    long("load", since, slow, &mut found);
    let (s, cfg) = (&mut scene.s, &scene.cfg);
    found.loaded = s.world.as_ref().unwrap().spawned().len() - 1;
    for t in 0..run.ticks {
        if t % 8 == 3 {
            doing("press");
            for v in s.world.as_mut().unwrap().spawned_mut().iter_mut().filter(|v| v.id != scene.honest).take(30) {
                let Some(logic) = v.logic.as_mut() else { continue };
                press(logic, r, t);
            }
        }
        if scene.cfg.vehicle_damage && t % 40 == 25 && r.one_in(2) {
            doing("damage");
            let id = *r.pick(&ids);
            let voxel = [r.around(4), r.around(4), r.around(4)];
            s.add_damage(id, *r.pick(&[1.0, 50.0, 1e6, 1e30]), *r.pick(&[0.1, 1.0, 5.0]), voxel);
        }
        doing("tick");
        sw_core::prof::take();
        let since = Since::now();
        let out = turn(s, cfg);
        long(&format!("tick {t}"), since, slow, &mut found);
        told_nowhere(&out, &mut found);
        if found.notes.iter().filter(|n| n.starts_with("SLOW tick")).count() > 2 && !TRACE.load(Relaxed) {
            break;
        }
        if TRACE.load(Relaxed) {
            let all: Vec<_> = s.world.as_ref().unwrap().spawned().iter().take(12).map(|v| (v.id, v.pose(0).0.map(|x| (x * 100.0).round() / 100.0), s.physics.as_ref().unwrap().heaviest_speed(v.id))).collect();
            println!("tick {t}: {all:?}");
        }
    }
    found.held = live().0.saturating_sub(empty);
    // A client asks for them.
    doing("data");
    for v in s.world.as_mut().unwrap().spawned_mut().iter_mut().take(5) {
        let data = v.data_for(1);
        if let Err(e) = sw_proto::encode(&[Message::SetVehicleData(data)]) {
            found.notes.push(format!("DATA {e:?}"));
        }
    }
    doing("save");
    let since = Since::now();
    let save = s.world_to_keep(None, &[scene.honest]).unwrap();
    let there = save.vehicles.len();
    let bytes = save.encode();
    long("save", since, slow * 3, &mut found);
    doing("decode");
    let (save, unread) = match crate::save::WorldSave::decode(&bytes) {
        Ok(done) => done,
        Err(e) => {
            found.notes.push(format!("SAVE not read again: {e}"));
            scene.clear();
            return found;
        }
    };
    if unread > 0 {
        found.notes.push(format!("SAVE {unread} vehicle(s) not read again"));
    }
    doing("despawn");
    let since = Since::now();
    scene.clear();
    long("despawn", since, slow * 3, &mut found);
    if let Some(again) = run.again {
        doing("restore");
        let s = &mut again.s;
        let done = save.restore(s.world.as_mut().unwrap(), s.catalog.as_mut(), None);
        if done.vehicles.len() != there || done.notes.iter().any(|n| n.contains("left out")) {
            found.notes.push(format!("SAVE {there} vehicles, {} back: {:?}", done.vehicles.len(), done.notes.first()));
        }
        s.stream_now();
        for t in 0..run.ticks / 4 {
            doing("tick after restore");
            sw_core::prof::take();
            let since = Since::now();
            let out = turn(s, &again.cfg);
            long(&format!("tick {t} after restore"), since, slow, &mut found);
            told_nowhere(&out, &mut found);
            if found.notes.iter().filter(|n| n.starts_with("SLOW tick")).count() > 2 {
                break;
            }
        }
        doing("clear");
        let all: Vec<u32> = s.world.as_ref().unwrap().records().map(|v| v.id).collect();
        for id in all {
            s.despawn_vehicle(id);
        }
        turn(s, &again.cfg);
    }
    if var("SW_BUILDS_LOUD").is_some() {
        texts(&mut scene.s).iter().for_each(|t| println!("{t}"));
    }
    doing("after");
    for _ in 0..3 {
        turn(&mut scene.s, &scene.cfg);
    }
    scene.clear();
    let world = scene.s.world.as_ref().unwrap();
    match world.record(scene.honest) {
        None => found.notes.push("HONEST gone".into()),
        Some(v) => {
            let at = v.pose(0).0;
            let far: f64 = (0..3).map(|k| (at[k] - scene.stood[k]).powi(2)).sum::<f64>().sqrt();
            if far < 3.0 {
                scene.stood = at;
            } else {
                found.notes.push(format!("HONEST {} {far:.2} m, to {at:?}", if far < 1e4 { "moved" } else { "FLUNG" }));
            }
        }
    }
    if found.notes.iter().any(|n| n.starts_with("NOWHERE") || n.starts_with("FAR")) && !run.probe {
        // Whether the world itself is spoilt for the next one.
        let plain = "<vehicle><bodies><body><components><c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"0\" y=\"0\" z=\"0\"/></o></c></components></body></bodies></vehicle>";
        let after = play(scene, plain.as_bytes(), &[], Run { ticks: 20, seed: 1, again: None, slow: 1000, probe: true });
        for note in after.notes.into_iter().filter(|n| n.starts_with("NOWHERE") || n.starts_with("HONEST")) {
            found.notes.push(format!("SPOILT for the next vehicle: {note}"));
        }
    }
    let left = scene.s.physics.as_ref().unwrap().counts().0;
    if left > 1 {
        found.notes.push(format!("LEFT {left} vehicles in the physics"));
    }
    idle();
    found
}

fn press(logic: &mut sw_core::logic::Logic, r: &mut Rng, t: usize) {
    let parts: Vec<(u32, u32)> = logic.parts().iter().map(|p| (p.body, p.component)).collect();
    for _ in 0..parts.len().min(40) {
        let (body, component) = *r.pick(&parts);
        let Some(at) = logic.damage_mut().place(body, component) else { continue };
        let point = [r.below(5) as f32 * 0.25, r.below(5) as f32 * 0.25, r.below(5) as f32 * 0.25];
        match r.below(8) {
            0..=3 => {
                logic.press_on(body, at, point, true, false);
            }
            4 => {
                logic.press_on(body, at, point, false, r.one_in(2));
            }
            5 => {
                let v: f32 = r.pick(&FLOATS).parse().unwrap();
                logic.set_float_input_on(body, at, v, r.below(3) as u32);
            }
            6 => {
                logic.set_manual_door(body, at, r.one_in(2));
            }
            _ => {
                logic.grab(body, at, 1, r.one_in(2), true);
            }
        }
    }
    let seats = logic.drive().seats.len().min(40);
    for seat in 0..seats as u32 {
        if t < 8 || r.one_in(3) {
            logic.occupy(seat, !r.one_in(4));
        }
        let axes = [0; 4].map(|_| *r.pick(&[0.0f32, 1.0, -1.0, 0.3]));
        logic.set_seat_controls(seat, axes, r.next(), r.one_in(2));
    }
    if r.one_in(6) {
        logic.let_go(1, None);
    }
}

// -------------------------------------------------------------- the runner

fn as_the_server() {
    crate::soak::count();
    set_backend(Backend::Bullet);
    sw_core::space::backend::FAST_CONTACTS.store(0.25f64.to_bits(), Relaxed);
    crate::motion::LIVE_VIDEO.store(true, Relaxed);
    crate::sparse::SCRIPTS_NEAR.store(100, Relaxed);
    sw_script::TIME_LIMIT_MS.store(50, Relaxed);
    sw_core::logic::screens::DRAW_NEAR.store(sw_core::logic::screens::NEAR, Relaxed);
    sw_core::chip::LUA_GUARD.store(true, Relaxed);
    crate::physics::LOGIC_THREADS.store(number("SW_LOGIC_THREADS", 1), Relaxed);
    crate::vehicle::READ_THREADS.store(1, Relaxed);
    sw_core::prof::set_on(true);
    watch(Duration::from_secs(number("SW_BUILDS_HANG", 40)));
    std::panic::set_hook(Box::new(|p| {
        let text = p.payload().downcast_ref::<String>().cloned().or_else(|| p.payload().downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
        let place = p.location().map(|l| format!("{}:{}", l.file(), l.line())).unwrap_or_default();
        let trace = std::backtrace::Backtrace::force_capture().to_string();
        let ours: Vec<&str> = trace.lines().filter_map(|l| l.split_once(": ").map(|(_, f)| f.trim())).filter(|f| f.starts_with("sw_") && !f.contains("builds::") && !f.contains("caught")).take(6).collect();
        if var("SW_BUILDS_LOUD").is_some() {
            eprintln!("{place} {text}\n{trace}");
        }
        let mut last = LAST.lock().unwrap_or_else(|e| e.into_inner());
        if crate::soak::is_idle() {
            println!("PANIC of the fuzzer's own: {place} {text}");
        }
        if last.is_empty() {
            *last = format!("{place} {text} [{}]", ours.join(" < "));
        }
    }));
}

/// What the binary form is made of: what clients sent of their vehicles,
/// unpacked, from the recordings in the folder `SW_CAPTURES` (never written
/// anywhere), and how many bytes each kind of component has of its own.
struct Bytes {
    sent: Vec<Vec<u8>>,
    kinds: Vec<(String, usize)>,
}

impl Bytes {
    fn new(corpus: &Corpus) -> Bytes {
        let mut sent: Vec<Vec<u8>> = Vec::new();
        if let Ok(folder) = std::env::var("SW_CAPTURES") {
            let mut files: Vec<(u64, PathBuf)> = std::fs::read_dir(folder).unwrap().flatten().filter_map(|f| Some((f.metadata().ok()?.len(), f.path()))).collect();
            files.retain(|(n, f)| *n < 20 << 20 && f.extension().is_some_and(|e| e == "jsonl"));
            files.sort();
            for (_, file) in files.iter().rev() {
                for (_, spawn) in crate::spawn_tests::recorded_spawns(&file.to_string_lossy()) {
                    let Some(data) = sw_proto::pack::unpack(&spawn.blob_90).filter(|d| d.len() < 150_000) else { continue };
                    if !sent.contains(&data) {
                        sent.push(data);
                    }
                }
                if sent.len() > 80 {
                    break;
                }
            }
        }
        let mut catalog = corpus.catalog.clone();
        let kinds: Vec<_> = corpus.names.iter().map(|name| (name.clone(), super::fuzz::settings(&mut catalog, name))).collect();
        println!("{} vehicles sent, {} kinds, {} of them with settings", sent.len(), kinds.len(), kinds.iter().filter(|k| k.1 > 0).count());
        Bytes { sent, kinds }
    }

    /// A vehicle of some parts with settings of any numbers, or one that was
    /// sent; at times with bytes changed, doubled or left out anywhere.
    /// Says whether it was.
    fn vehicle(&self, r: &mut Rng) -> (bool, Vec<u8>) {
        let recorded = !self.sent.is_empty() && r.one_in(8);
        let mut d = if recorded {
            r.pick(&self.sent).clone()
        } else {
            let parts: Vec<(&str, [i32; 3], Vec<u8>)> = (0..1 + r.below(16) as i32)
                .map(|i| {
                    let (name, own) = r.pick(&self.kinds);
                    let mut settings = vec![0; *own];
                    for _ in 0..r.below(8) {
                        bite(&mut settings, r, false);
                    }
                    (&name[..], [i * (1 + r.below(3) as i32), r.around(2), 0], settings)
                })
                .collect();
            workbench_vehicle(&parts)
        };
        if recorded || r.one_in(4) {
            for _ in 0..*r.pick(&[1, 1, 2, 4, 12, 40]) {
                bite(&mut d, r, true);
            }
        }
        (recorded, d)
    }
}

/// Changes a number somewhere; with `length` at times how many bytes there
/// are as well.
fn bite(d: &mut Vec<u8>, r: &mut Rng, length: bool) {
    let n = d.len();
    if n < 16 {
        if let Some(b) = d.get_mut(r.below(16)) {
            *b = *r.pick(&[0, 1, 2, 3, 5, 127, 128, 255]);
        }
        return;
    }
    let at = r.below(n - 4);
    match r.below(if length { 12 } else { 10 }) {
        0..=4 => {
            let v: f32 = r.pick(&FLOATS).parse().unwrap();
            d[at..at + 4].copy_from_slice(&v.to_le_bytes());
        }
        5 | 6 => {
            let v = *r.pick(&[0u32, 1, 2, 255, 65535, 65536, 0x7FFF_FFFF, 0x8000_0000, 0xFFFF_FFFF, 1000]);
            d[at..at + 4].copy_from_slice(&v.to_le_bytes());
        }
        7 | 8 => d[at] = *r.pick(&[0, 1, 2, 5, 127, 128, 255]),
        9 => d[at] ^= 1 << r.below(8),
        10 => {
            let len = (r.below(200) + 1).min(n - at);
            let part = d[at..at + len].to_vec();
            let to = r.below(n);
            d.splice(to..to, part);
        }
        _ => {
            let len = (r.below(60) + 1).min(n - at);
            d.drain(at..at + len);
        }
    }
}

/// The world a seed is tried in: with damage or without, and with all that
/// runs out given or not.
fn world_of(seed: u64) -> (bool, bool) {
    let which = seed / 100 % 4;
    (which & 1 != 0, which != 0)
}

/// What a run may not come to: the rest (slow steps, much memory, what is far
/// out of the world, the honest vehicle blown away) is told only.
const BAD: [&str; 7] = ["PANIC", "CAUGHT", "SAVE", "LEFT", "DATA", "NOWHERE", "SPOILT"];

#[test]
#[ignore = "one run of the fuzzer, its settings in the environment"]
fn fuzz() {
    let Some(rom) = Lab::rom() else { return };
    as_the_server();
    let out = var("SW_BUILDS_OUT").map(PathBuf::from);
    let shard = var("SW_BUILDS_SHARD").unwrap_or_else(|| "0".into());
    let (from, count) = (number("SW_BUILDS_FROM", 1), number("SW_BUILDS_COUNT", 100));
    let mode = var("SW_BUILDS_MODE");
    let ticks = number("SW_BUILDS_TICKS", 60);
    let mut corpus = Corpus::new(&rom);
    println!("{} kinds in {} classes, {} samples, {} documents", corpus.names.len(), corpus.by_class.len(), corpus.samples.values().map(Vec::len).sum::<usize>(), corpus.docs.len());
    let bytes = (mode.as_deref() == Some("bytes")).then(|| Bytes::new(&corpus));
    let begun = Instant::now();
    let mut state: Option<(Scene, Scene)> = None;
    let mut within = (false, false);
    let mut refused: Map<String, usize> = Map::new();
    let (mut done, mut spawned, mut parts, mut simulated) = (0, 0, 0, 0);
    let mut bad = Vec::new();
    for seed in from..from + count {
        AT.store(seed, Relaxed);
        let (kind, text, packed, sent) = match &bytes {
            Some(bytes) => {
                let (sent, data) = bytes.vehicle(&mut Rng(seed));
                ("bytes", data, Vec::new(), sent)
            }
            None => {
                let (kind, vehicle, packed) = made(&mut corpus, seed, mode.as_deref());
                (kind, whole(&vehicle).into_bytes(), packed, false)
            }
        };
        // What was sent by players is written nowhere.
        let file = out.as_ref().filter(|_| !sent).map(|out| out.join(format!("cur.{shard}.xml")));
        if let Some(file) = &file {
            let read = bytes.as_ref().and_then(|_| sw_core::binary::to_xml_of(&text, &mut corpus.catalog).ok()).map(|t| t.xml.into_bytes());
            std::fs::write(file, read.as_ref().unwrap_or(&text)).unwrap();
            std::fs::write(file.with_extension("packs"), &packed).unwrap();
        }
        if let Some(out) = &out {
            std::fs::write(out.join(format!("cur.{shard}.seed")), format!("{seed} {kind}")).unwrap();
        }
        if state.is_none() || within != world_of(seed) {
            drop(state.take());
            within = world_of(seed);
            watch_peak(None);
            doing("scene");
            state = Some((Scene::new(&rom, within.0, within.1), Scene::new(&rom, within.0, within.1)));
        }
        watch_peak(Some(1500 << 20));
        let before = live().0;
        let (scene, again) = state.as_mut().unwrap();
        LAST.lock().unwrap_or_else(|e| e.into_inner()).clear();
        let since = Instant::now();
        let ended = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| play(scene, &text, &packed, Run { ticks, seed, again: Some(again), slow: 100, probe: false })));
        idle();
        done += 1;
        let mut lines = Vec::new();
        match ended {
            Err(_) => {
                lines.push(format!("PANIC in {}: {}", what(), LAST.lock().unwrap_or_else(|e| e.into_inner())));
                std::mem::forget(state.take());
            }
            Ok(found) => {
                if found.notes.iter().any(|n| ["HONEST", "LEFT", "NOWHERE", "FAR"].iter().any(|w| n.starts_with(w))) {
                    state = None;
                }
                lines.extend(found.notes);
                match found.refused {
                    Some(why) => *refused.entry(why.chars().filter(|c| !c.is_ascii_digit()).take(60).collect()).or_default() += 1,
                    None => {
                        spawned += 1;
                        parts += found.parts;
                        simulated += usize::from(found.loaded > 0);
                    }
                }
            }
        }
        let most = peak().saturating_sub(before) >> 20;
        if most > 300 && most > text.len() >> 9 {
            lines.push(format!("MEMORY {most} MB for {} KB, {} s", text.len() >> 10, since.elapsed().as_secs()));
        }
        for line in &lines {
            println!("{seed} {kind} {line}");
        }
        bad.extend(lines.iter().filter(|l| BAD.iter().any(|b| l.starts_with(b))).map(|l| format!("{seed} {kind} {l}")));
        if let (Some(out), Some(file), false) = (&out, &file, lines.is_empty()) {
            for end in ["xml", "packs"] {
                let _ = std::fs::copy(file.with_extension(end), out.join(format!("{seed}.{kind}.{end}")));
            }
        }
        if done % 200 == 0 {
            println!("{done} done, {spawned} spawned, {simulated} simulated, {parts} parts, {} s, {} MB now", begun.elapsed().as_secs(), live().0 >> 20);
        }
    }
    let mut refused: Vec<_> = refused.into_iter().collect();
    refused.sort_by_key(|(_, n)| std::cmp::Reverse(*n));
    let spent: Vec<String> = SPENT.lock().unwrap().iter().map(|(n, ms)| format!("{n} {:.1} s", ms / 1e3)).collect();
    println!("spent: {}", spent.join(", "));
    println!("DONE from {from}: {done} documents, {spawned} spawned, {simulated} simulated, {parts} parts, {} s; refused {:?}", begun.elapsed().as_secs(), &refused[..refused.len().min(12)]);
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Documents of any kind end nothing, hang nothing, spoil no save and stay
/// nowhere once they are taken away.
#[test]
fn no_document_harms_the_server_or_the_others() {
    let run = |mode: &str, from: u64, count: u64| alone("session::tests::builds::fuzz", &[("SW_BUILDS_MODE", mode.into()), ("SW_BUILDS_FROM", from.to_string()), ("SW_BUILDS_COUNT", count.to_string()), ("SW_BUILDS_TICKS", "20".into())]);
    for (mode, count) in [("", 60), ("bytes", 60)] {
        let Some(said) = run(mode, 90, count) else { return };
        let spawned: u64 = said.split(" documents, ").nth(1).and_then(|s| s.split(' ').next()?.parse().ok()).unwrap();
        assert!(spawned * 4 > count, "{spawned} of {count} spawned");
    }
    for k in 0..4 * longer() {
        run(["", "", "bytes", "chips"][k as usize % 4], 1_000_000 + 500 * k, 500);
    }
}

/// One document again; with `SW_BUILDS_CUT` cut down as long as what it
/// notes or panics with holds that text.
#[test]
#[ignore = "plays the document SW_BUILDS_FILE again"]
fn again() {
    let Some(rom) = Lab::rom() else { return };
    as_the_server();
    let file = PathBuf::from(std::env::var("SW_BUILDS_FILE").unwrap());
    let text = std::fs::read_to_string(&file).unwrap();
    let packed = std::fs::read(file.with_extension("packs")).unwrap_or_default();
    let (seed, ticks) = (number("SW_BUILDS_FROM", 1), number("SW_BUILDS_TICKS", 100) as usize);
    let slow = number("SW_BUILDS_SLOW", 100);
    let within = world_of(seed);
    let restore = std::env::var("SW_BUILDS_RESTORE").as_deref() != Ok("0");
    let mut scenes: Option<(Scene, Scene)> = None;
    let mut once = |text: &str, loud: bool| -> String {
        let (scene, other) = scenes.get_or_insert_with(|| {
            doing("scene");
            (Scene::new(&rom, within.0, within.1), Scene::new(&rom, within.0, within.1))
        });
        LAST.lock().unwrap_or_else(|e| e.into_inner()).clear();
        // The parts are taken once only: each try gives them new names.
        static TRY: AtomicU64 = AtomicU64::new(0);
        let n = TRY.fetch_add(1, Relaxed);
        let (text, packed) = renamed(text, &packed, n);
        let done = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| play(scene, text.as_bytes(), &packed, Run { ticks, seed, again: restore.then_some(other), slow, probe: false })));
        idle();
        let said = match done {
            Ok(found) => {
                HELD.store(found.held, Relaxed);
                let said = found.notes.join("\n") + &found.refused.map(|r| format!("\nrefused: {r}")).unwrap_or_default();
                if ["HONEST", "LEFT", "NOWHERE", "FAR"].iter().any(|n| said.contains(n)) {
                    scenes = None;
                }
                said
            }
            Err(_) => {
                std::mem::forget(scenes.take());
                format!("PANIC in {}: {}", what(), LAST.lock().unwrap_or_else(|e| e.into_inner()))
            }
        };
        if loud {
            println!("{said}");
        }
        said
    };
    println!("a Vehicle is {} bytes", std::mem::size_of::<crate::vehicle::Vehicle>());
    TRACE.store(var("SW_BUILDS_TRACE").is_some(), Relaxed);
    for _ in 0..number("SW_BUILDS_TIMES", 1) {
        println!("--- {} bytes", text.len());
        watch_peak(None);
        let before = live().0;
        once(&text, true);
        println!("{} MB held, {} MB at most", HELD.load(Relaxed) >> 20, peak().saturating_sub(before) >> 20);
    }
    let Ok(want) = std::env::var("SW_BUILDS_CUT") else { return };
    let mut best = El::parse(&text).unwrap();
    let mut holds = |v: &El| once(&whole(v), false).contains(&want);
    assert!(holds(&best), "it does not do that");
    let until = Instant::now() + Duration::from_secs(number("SW_BUILDS_SECONDS", 240));
    let mut size = usize::MAX;
    while best.count() < size && Instant::now() < until {
        size = best.count();
        cut_lists(&mut best, &mut holds, until);
    }
    let end = whole(&best);
    std::fs::write(file.with_extension("cut.xml"), &end).unwrap();
    std::fs::write(file.with_extension("cut.packs"), &packed).unwrap();
    println!("cut to {} bytes, {} elements:\n{}\n{}", end.len(), best.count(), &end[..end.len().min(3000)], once(&end, false));
}

/// The players' parts under names of their own.
fn renamed(text: &str, packed: &[u8], n: u64) -> (String, Vec<u8>) {
    if packed.is_empty() || n == 0 {
        return (text.to_owned(), packed.to_vec());
    }
    let at = packed.windows(2).position(|w| w[0] == b'z' && w[1].is_ascii_digit()).unwrap();
    let old: String = packed[at..].iter().take_while(|b| **b != b'.').map(|b| *b as char).collect();
    let new = format!("z{:0width$}", 9_000_000_000 + n, width = old.len() - 1);
    // Of another length: the lengths before each part change with it.
    let mut out = packed[..2].to_vec();
    let mut rest = &packed[2..];
    while rest.len() >= 4 {
        let len = u32::from_le_bytes(rest[..4].try_into().unwrap()) as usize;
        let part = &rest[4..4 + len];
        let part = [&part[..4], new.as_bytes(), &part[4 + old.len()..]].concat();
        out.extend((part.len() as u32).to_le_bytes());
        out.extend(part);
        rest = &rest[4 + len..];
    }
    (text.replace(&format!("\"{old}."), &format!("\"{new}.")), out)
}

/// Takes out of `v` what can go: runs of the longest lists first.
fn cut_lists(v: &mut El, holds: &mut impl FnMut(&El) -> bool, until: Instant) {
    fn paths(v: &El, at: &mut Vec<usize>, out: &mut Vec<(usize, Vec<usize>)>) {
        if !v.kids.is_empty() {
            out.push((v.kids.len(), at.clone()));
        }
        for (i, k) in v.kids.iter().enumerate() {
            at.push(i);
            paths(k, at, out);
            at.pop();
        }
    }
    fn get<'a>(v: &'a mut El, path: &[usize]) -> Option<&'a mut El> {
        path.iter().try_fold(v, |v, i| v.kids.get_mut(*i))
    }
    let mut all = Vec::new();
    paths(v, &mut Vec::new(), &mut all);
    all.sort_by_key(|(n, _)| std::cmp::Reverse(*n));
    for (_, path) in all {
        let Some(n) = get(v, &path).map(|e| e.kids.len()) else { continue };
        let mut size = n;
        while size > 0 {
            let mut from = 0;
            while let Some(have) = get(v, &path).map(|e| e.kids.len()).filter(|have| from < *have) {
                if Instant::now() > until {
                    return;
                }
                let mut less = v.clone();
                get(&mut less, &path).unwrap().kids.drain(from..(from + size).min(have));
                if holds(&less) {
                    *v = less;
                } else {
                    from += size;
                }
            }
            size /= 2;
        }
    }
    // What the elements left state.
    let mut all = Vec::new();
    paths(v, &mut Vec::new(), &mut all);
    let mut leaves: Vec<Vec<usize>> = all.iter().flat_map(|(n, p)| (0..*n).map(|i| [&p[..], &[i]].concat())).collect();
    leaves.push(Vec::new());
    for path in leaves {
        let mut i = 0;
        while let Some(e) = get(v, &path) {
            if i >= e.attrs.len() || Instant::now() > until {
                break;
            }
            let mut less = v.clone();
            get(&mut less, &path).unwrap().attrs.remove(i);
            if holds(&less) {
                *v = less;
            } else {
                i += 1;
            }
        }
    }
}
