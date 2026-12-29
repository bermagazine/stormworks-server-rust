//! The binary form of a vehicle document, and its translation into text.
//!
//! A vehicle has two written forms that say the same
//! (`reference/notes/vehicle_binary_format.md`): the text one of vehicle
//! files, which is also what a server gives clients as a vehicle's
//! definition, and a binary one, which is what a client sends when its
//! player presses "spawn" at a workbench. So the server has to turn the
//! second into the first.
//!
//! The binary form has no lengths in it: every class of component writes
//! its settings in a layout of its own (60 of them in v1.15.26), and only
//! one who knows the layout knows where a component ends. What is known
//! here is what all classes share - which definition, mirrored how, where,
//! turned how, which colours - and the whole of the classes that have no
//! more than that (blocks, windows, pipes and the like: most of any
//! vehicle). The settings of the other classes - names, key bindings, the
//! insides of microprocessors - are **passed over**, and the text form
//! goes without them: a client then builds those components as they come
//! out of the editor's box. Where such a component ends is found by looking
//! for what must follow it, the next component or the end of its body,
//! which is told from other bytes with certainty enough: a known
//! definition's name, then a place and a rotation that read as such.
//!
//! Since then the insides of microprocessors are read ([`chip`]): one comes
//! out with all it is made of, and is passed over only where that cannot
//! be read for certain.
//!
//! Checked against a real client's packets: the vehicle it sent for the
//! game's starter boat (1205 components of 82 kinds in three bodies) reads
//! to its last byte and gives the bodies and the placement of every
//! component that the game's own file for that boat has.

use std::collections::BTreeMap;
use std::fmt::Write;

use crate::classes::{self, escape, float};
use crate::definition::CLASS_MICROPROCESSOR;

mod chip;

/// The format the game writes (`data_version`).
const VERSION: u32 = 3;
/// The classes that add nothing to what all components are written with
/// (block, basic), and those that add only a name (buoyancy,
/// transmission_line, ladder). A component of these is read whole.
const PLAIN: [u32; 2] = [0, 9];
const NAMED: [u32; 3] = [3, 6, 19];
/// More than any vehicle has; a count beyond is a misread.
const MAX_COUNT: u32 = 1 << 20;

const IDENTITY: [f32; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// A vehicle turned into its text form.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Translation {
    /// The `<vehicle>` document.
    pub xml: String,
    pub bodies: usize,
    pub components: usize,
    pub links: usize,
    /// The components whose own settings were passed over: per definition,
    /// how many components and how many bytes.
    pub passed_over: BTreeMap<String, (usize, usize)>,
}

/// Turns the binary form of a vehicle into its text form. `class_of` gives
/// the class of a component definition by its name, `None` for a name that
/// is none; a vehicle with a component of an unknown kind cannot be read.
/// Knowing no more of the definitions than their classes, it passes over
/// the settings of the components whose fields depend on their
/// definition ([`to_xml_as`] reads those).
pub fn to_xml(data: &[u8], class_of: &mut dyn FnMut(&str) -> Option<u32>) -> Result<Translation, String> {
    to_xml_as(data, &mut |name| class_of(name).map(classes::Sort::class_only))
}

/// [`to_xml`], with what of a definition decides how its components are
/// written (`classes::Sort::of` a definition), by its name.
pub fn to_xml_as(data: &[u8], sort_of: &mut dyn FnMut(&str) -> Option<classes::Sort>) -> Result<Translation, String> {
    translate(data, sort_of, &mut Ready::default()).map(|(translation, _)| translation)
}

/// Removes the live resources refunded when this vehicle is returned to its
/// workbench. The binary table is parsed with the same boundaries as the XML
/// reader, so an unknown or ambiguous component is left untouched.
pub fn clear_returned_resources(data: &[u8], sort_of: &mut dyn FnMut(&str) -> Option<classes::Sort>) -> Result<Vec<u8>, String> {
    let (_, patches) = translate(data, sort_of, &mut Ready::default())?;
    let mut returned = data.to_vec();
    for patch in patches {
        match patch.kind {
            PatchKind::FuelVolume => clear_fuel_volume(&mut returned[patch.at..patch.at + patch.len]),
        }
    }
    Ok(returned)
}

#[derive(Clone, Copy)]
enum PatchKind {
    FuelVolume,
}

#[derive(Clone, Copy)]
struct Patch {
    at: usize,
    len: usize,
    kind: PatchKind,
}

/// A type-8 tank's volume as `sub_1405FD1D0` leaves it: its total (the
/// first four bytes) and its 13 fluids (`+12..+64`) zeroed, the rest kept.
fn clear_fuel_volume(bytes: &mut [u8]) {
    if bytes.len() != 64 {
        return;
    }
    bytes[..4].fill(0);
    bytes[12..12 + 4 * crate::fluid::FLUIDS].fill(0);
}

/// [`to_xml_as`] with the game's component definitions (`classes::Sort::of`
/// each): the same text, worked out on more threads when
/// [`crate::par`] has them to spare. The components are read ahead side by
/// side, each stretch of the bytes from the first place a component can be
/// told to begin at, one after the other as the reading goes on; then the
/// whole is read once more in order as one thread reads it, taking what
/// was read ahead wherever a component is begun at a place where one was
/// (a component's reading is made of the bytes from its place alone, the
/// definitions of its kind, and whether another component follows it). A
/// component that does not end in another, or that was not read ahead from
/// its place, is read there as before.
pub fn to_xml_of(data: &[u8], catalog: &mut crate::definition::Catalog) -> Result<Translation, String> {
    to_xml_with(data, catalog, crate::definition::Catalog::clone, |catalog, name| catalog.get(name).ok().map(|d| classes::Sort::of(&d)))
}

/// [`to_xml_of`], each thread asking its own `state` (`fork`ed for the
/// helpers) what of a definition decides how its components are written.
fn to_xml_with<S: Send>(data: &[u8], state: &mut S, fork: impl Fn(&S) -> S, sort: impl Fn(&mut S, &str) -> Option<classes::Sort> + Sync) -> Result<Translation, String> {
    let mut ready = Ready::default();
    let threads = crate::par::limit();
    if threads > 1 && data.len() >= AHEAD_LEAST {
        let stretches = (threads * 4).min(data.len() / (AHEAD_LEAST / 4)).max(2);
        let size = data.len().div_ceil(stretches);
        let read = crate::par::map_helped(state, stretches, || (0..stretches).collect(), fork, |state, k| {
            let mut class_of = |name: &str| sort(state, name);
            let mut r = Reader { data, at: 0, class_of: &mut class_of, patches: Vec::new() };
            r.ahead(k * size, ((k + 1) * size).min(data.len()))
        });
        if let Some(read) = read {
            ready.0 = read.into_iter().flatten().collect();
        }
    }
    translate(data, &mut |name| sort(state, name), &mut ready).map(|(translation, _)| translation)
}

/// Below this many bytes a vehicle is read on one thread.
const AHEAD_LEAST: usize = 1 << 18;

/// Components read ahead ([`to_xml_of`]), by the place they begin at: each
/// read as one that another component follows.
#[derive(Default)]
struct Ready<'a>(crate::hash::HashMap<usize, Step<'a>>);

/// Why a component could not be read: its own error, or (its kind's name,
/// where its unread rest began) when its end was not found.
enum Failed<'a> {
    Component(String),
    NoEnd(&'a str, usize),
}

/// What one component of a body comes to: where what follows it begins,
/// its text, and the bytes of it that were passed over, by its kind's name.
struct Step<'a> {
    end: usize,
    text: String,
    passed: Option<(&'a str, usize)>,
    /// What of its state a workbench return clears
    /// ([`clear_returned_resources`]).
    patches: Vec<Patch>,
}

fn translate<'a>(
    data: &'a [u8],
    sort_of: &mut dyn FnMut(&str) -> Option<classes::Sort>,
    ready: &mut Ready<'a>,
) -> Result<(Translation, Vec<Patch>), String> {
    let mut r = Reader { data, at: 0, class_of: sort_of, patches: Vec::new() };
    let version = r.u32("the format version")?;
    if version != VERSION {
        return Err(format!("the vehicle is in format {version}, not {VERSION}"));
    }
    let mut out = Translation { xml: String::new(), bodies: 0, components: 0, links: 0, passed_over: BTreeMap::new() };
    let x = &mut out.xml;
    let is_modded = r.u8("the header")? == 1;
    let offset = [r.f32("the header")?, r.f32("the header")?, r.f32("the header")?];
    let mut authors = String::new();
    for _ in 0..r.u16("the authors")? {
        let id = u64::from_le_bytes(r.take(8, "the authors")?.try_into().expect("8 bytes"));
        let _ = write!(authors, "<author steam_id=\"{id}\" username=\"{}\"/>", escape(r.text("the authors")?));
    }
    let map_name = r.text("the header")?;
    // The rest of the root's attributes come after the bodies; the text
    // form has them first.
    let mut bodies = String::new();
    let count = r.u16("the bodies")?;
    if count == 0 {
        return Err("the vehicle has no bodies".into());
    }
    for index in 0..count {
        r.body(&mut bodies, index + 1 == count, &mut out.components, &mut out.passed_over, ready)?;
    }
    out.bodies = count as usize;
    let mut links = String::new();
    out.links = r.u16("the links")? as usize;
    for _ in 0..out.links {
        let (from, to) = (r.vec3i("the links")?, r.vec3i("the links")?);
        let kind = r.u32("the links")?;
        links += "<logic_node_link";
        if kind != 0 {
            let _ = write!(links, " type=\"{kind}\"");
        }
        links += ">";
        vec3i(&mut links, "voxel_pos_0", from);
        vec3i(&mut links, "voxel_pos_1", to);
        links += "</logic_node_link>";
    }
    let is_static = r.u8("the end")? == 1;
    let bodies_id = r.u32("the end")?;
    if r.at != data.len() {
        return Err(format!("{} byte(s) follow the vehicle", data.len() - r.at));
    }

    *x += "<?xml version=\"1.0\" encoding=\"UTF-8\"?><vehicle data_version=\"3\"";
    if is_modded {
        *x += " is_modded=\"true\"";
    }
    if is_static {
        *x += " is_static=\"true\"";
    }
    let _ = write!(x, " bodies_id=\"{bodies_id}\"");
    if !map_name.is_empty() {
        let _ = write!(x, " map_name=\"{}\"", escape(map_name));
    }
    *x += ">";
    if offset != [0.0; 3] {
        let _ = write!(x, "<editor_placement_offset x=\"{}\" y=\"{}\" z=\"{}\"/>", float(offset[0]), float(offset[1]), float(offset[2]));
    }
    element(x, "authors", &authors);
    element(x, "bodies", &bodies);
    element(x, "logic_node_links", &links);
    *x += "</vehicle>";
    Ok((out, r.patches))
}

struct Reader<'a, 'f> {
    data: &'a [u8],
    at: usize,
    class_of: &'f mut dyn FnMut(&str) -> Option<classes::Sort>,
    patches: Vec<Patch>,
}

/// A component as far as it was read.
struct Part<'a> {
    name: &'a str,
    /// Bytes passed over before the part all components share.
    before: usize,
    /// Nothing follows what was read: the class has no more.
    whole: bool,
    /// The text form up to the attributes of its settings.
    open: String,
    position: [i32; 3],
    /// What a class that adds only a name adds.
    settings: classes::Settings,
    sort: classes::Sort,
    /// What the class's table makes of the rest, and where that ends.
    table: Option<(usize, classes::Settings)>,
    /// What the text form has before the place: the definition of a
    /// microprocessor that was read ([`chip`]), which then ends where
    /// `table` says.
    first: String,
}

/// What all components are written with.
struct Base<'a> {
    position: [i32; 3],
    rotation: &'a str,
    /// `bc`, `bc2`, `bc3`, `ac`, `sc`.
    colours: [&'a str; 5],
    end: usize,
}

/// What of a component's state a workbench return clears
/// (`sub_1405FD1D0`, without `infinite_money`): a type-8 tank's volume.
/// The hull compartments it empties are not in the components' tables;
/// coal networks, rods, rockets and weapons it reads without clearing, and
/// it changes none of the vehicle's settings (`fluid_fill`, `coal_fill`,
/// `fuel_spawn` stay, so the next spawn fills again from the stock).
fn return_resource_patches(sort: classes::Sort, fields: &[classes::RawField]) -> Vec<Patch> {
    fields.iter().filter_map(|field| {
        let kind = match (sort.class, field.name.as_str(), field.state) {
            (24, "contained_volume", true) if sort.water_component_type == 8 && field.len == 64 => PatchKind::FuelVolume,
            _ => return None,
        };
        Some(Patch { at: field.at, len: field.len, kind })
    }).collect()
}

impl<'a> Reader<'a, '_> {
    fn take(&mut self, n: usize, what: &str) -> Result<&'a [u8], String> {
        let bytes = self.data.get(self.at..).and_then(|rest| rest.get(..n)).ok_or_else(|| format!("the vehicle ends inside {what}"))?;
        self.at += n;
        Ok(bytes)
    }

    fn u8(&mut self, what: &str) -> Result<u8, String> {
        Ok(self.take(1, what)?[0])
    }

    fn u16(&mut self, what: &str) -> Result<u16, String> {
        Ok(u16::from_le_bytes(self.take(2, what)?.try_into().expect("2 bytes")))
    }

    fn u32(&mut self, what: &str) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4, what)?.try_into().expect("4 bytes")))
    }

    fn f32(&mut self, what: &str) -> Result<f32, String> {
        Ok(f32::from_bits(self.u32(what)?))
    }

    fn vec3i(&mut self, what: &str) -> Result<[i32; 3], String> {
        Ok([self.u32(what)? as i32, self.u32(what)? as i32, self.u32(what)? as i32])
    }

    /// A string: its length in two bytes, then its bytes.
    fn text(&mut self, what: &str) -> Result<&'a str, String> {
        let len = self.u16(what)? as usize;
        std::str::from_utf8(self.take(len, what)?).map_err(|_| format!("{what} has text that is not text"))
    }

    fn matrix(&mut self, what: &str) -> Result<[f32; 16], String> {
        let mut m = [0.0; 16];
        for v in &mut m {
            *v = self.f32(what)?;
        }
        // Clients are given the text that is made of it.
        Ok(crate::blueprint::placed(m))
    }

    fn body(
        &mut self,
        x: &mut String,
        last: bool,
        components: &mut usize,
        passed_over: &mut BTreeMap<String, (usize, usize)>,
        ready: &mut Ready<'a>,
    ) -> Result<(), String> {
        let unique_id = self.u32("a body")?;
        let (initial, local) = (self.matrix("a body")?, self.matrix("a body")?);
        let count = self.u32("a body")?;
        if count > MAX_COUNT {
            return Err(format!("a body says it has {count} components"));
        }
        let _ = write!(x, "<body unique_id=\"{unique_id}\">");
        matrix(x, "initial_local_transform", &initial);
        matrix(x, "local_transform", &local);
        let mut inner = String::new();
        for index in 0..count {
            let after = if index + 1 < count { After::Component } else { After::Body { last } };
            let step = match (after, ready.0.remove(&self.at)) {
                (After::Component, Some(step)) => step,
                _ => self.step(after).map_err(|failed| match failed {
                    Failed::Component(e) => e,
                    Failed::NoEnd(name, from) => {
                        let shown: String = self.data[from..].iter().take(24).map(|b| format!("{b:02x}")).collect();
                        format!(
                            "the end of a component {name:?} was not found (component {} of {count} of body {unique_id}, {}, byte {from}: {shown}...)",
                            index + 1,
                            if last { "the last body" } else { "not the last body" }
                        )
                    }
                })?,
            };
            self.at = step.end;
            if let Some((name, passed)) = step.passed {
                let entry = passed_over.entry(name.to_owned()).or_default();
                *entry = (entry.0 + 1, entry.1 + passed);
            }
            inner += &step.text;
            self.patches.extend(step.patches);
        }
        *components += count as usize;
        if count == 0 && !self.is_at(After::Body { last }) {
            return Err("a body without components is not followed by what follows a body".into());
        }
        // Nothing burns in a workbench: the fire records are all empty.
        let tail = fireless(self.data, self.at).ok_or("a body ends with fires, which this server does not read")?;
        self.take(tail, "a body")?;
        element(x, "components", &inner);
        *x += "</body>";
        Ok(())
    }

    /// One component of a body, `after` being what follows it, read from
    /// the reader's place: its [`Step`].
    fn step(&mut self, after: After) -> Result<Step<'a>, Failed<'a>> {
        let part = self.component(after).map_err(Failed::Component)?;
        let (name, before, whole, sort) = (part.name, part.before, part.whole, part.sort);
        // Whatever else the component has is passed over, up to what
        // follows it. One that was read whole has nothing else.
        let from = self.at;
        // A microprocessor that was read is one that was seen to end
        // where the next thing begins.
        if let (false, Some((end, _))) = (part.first.is_empty(), &part.table) {
            self.at = *end;
        } else if let Some((end, _)) = &part.table {
            // Not the original's: where the class's table ends is tried
            // first, when what follows can begin there. Looked for from the
            // shared part on, the end is the first place that reads as
            // one, and a component's own last bytes can: a hardpoint
            // attachment of ordinance type 2 that is the last of its body
            // ends `00 00 00 00 02 00 00 00`, which reads as the end of a
            // body with two empty compartments 8 bytes early - at the very
            // place where the next body begins. Its settings were passed
            // over, and the pylon holding it read ordinance type 0.
            if *end > self.at {
                let here = self.at;
                self.at = *end;
                if !self.is_at(after) {
                    self.at = here;
                }
            }
        }
        while !self.is_at(after) {
            if whole || self.at + 1 >= self.data.len() {
                return Err(Failed::NoEnd(name, from));
            }
            self.at += 1;
        }
        // What the class's table made of the component is believed when
        // it ends where the component was found to end, and not
        // otherwise: most of the tables were never checked by eye.
        // (Bytes before the shared part are those of a microprocessor's
        // definition: passed over unless it was read.)
        // Only a table whose end matches the component boundary is safe to
        // use for state edits as well as for its text settings.
        let (settings, first, passed, patches) = match part.table {
            Some((end, settings)) if end == self.at => {
                let patches = return_resource_patches(sort, &settings.raw_fields);
                (settings, part.first, 0, patches)
            }
            _ => (part.settings, String::new(), before + self.at - from, Vec::new()),
        };
        let mut text = String::with_capacity(part.open.len() + settings.attributes.len() + first.len() + settings.children.len() + 48);
        text += &part.open;
        text += &settings.attributes;
        text += ">";
        text += &first;
        vec3i(&mut text, "vp", part.position);
        text += &settings.children;
        text += "</o></c>";
        Ok(Step { end: self.at, text, passed: (passed > 0).then_some((name, passed)), patches })
    }

    /// Components read ahead from the first place in `from..to` that one
    /// can be told to begin at ([`Reader::is_at`]), each as one that another
    /// follows, on from where each ends while that is before `to`; past
    /// what cannot be read so, on from the next such place.
    fn ahead(&mut self, from: usize, to: usize) -> Vec<(usize, Step<'a>)> {
        let mut read = Vec::new();
        let mut at = from;
        while at < to {
            self.at = at;
            if !self.is_at(After::Component) {
                at += 1;
                continue;
            }
            match self.step(After::Component) {
                Ok(step) => {
                    let begun = at;
                    at = step.end.max(begun + 1);
                    read.push((begun, step));
                }
                Err(_) => at += 1,
            }
        }
        read
    }

    /// One component, as far as it is known; leaves the reader after that.
    /// Returns its definition's name, how many bytes before the known part
    /// were passed over, and whether that is all of the component. `after`
    /// is what follows the component.
    fn component(&mut self, after: After) -> Result<Part<'a>, String> {
        let Some((name, mirror, sort, after_header)) = self.header_at(self.at) else {
            let shown: String = self.data[self.at..].iter().take(12).map(|b| format!("{b:02x}")).collect();
            return Err(format!("no component is at byte {} ({shown}...)", self.at));
        };
        let class = sort.class;
        // A microprocessor writes what it is made of before anything else.
        // That is read where it can be read for certain, to where what
        // follows the microprocessor begins; where it cannot, the shared
        // part is looked for behind it and the rest is passed over.
        let chip = match class {
            CLASS_MICROPROCESSOR => chip::read(self, after_header)
                .and_then(|chip| {
                    self.at = chip.end;
                    self.is_at(after).then_some(chip).ok_or_else(|| "it does not end where the next thing begins".to_owned())
                })
                .map_err(chip::doubted)
                .ok(),
            _ => None,
        };
        let mut at = chip.as_ref().map_or(after_header, |chip| chip.base);
        let base = loop {
            match self.base_at(at) {
                Some(base) => break base,
                None if class == CLASS_MICROPROCESSOR && at < self.data.len() => at += 1,
                None => return Err(format!("a component {name:?} does not say where it is")),
            }
        };
        self.at = base.end;
        let mut settings = classes::Settings::default();
        let mut whole = PLAIN.contains(&class);
        if NAMED.contains(&class) {
            let custom_name = self.text("a component's name")?;
            if !custom_name.is_empty() {
                let _ = write!(settings.attributes, " custom_name=\"{}\"", escape(custom_name));
            }
            whole = true;
        }
        let (first, table) = match chip {
            Some(chip) => (chip.definition, Some((chip.end, chip.settings))),
            None if whole => (String::new(), None),
            None => (String::new(), classes::read_as(&sort, self.data, base.end)),
        };
        let mut open = format!("<c d=\"{}\"", escape(name));
        if mirror != 0 {
            let _ = write!(open, " t=\"{mirror}\"");
        }
        let _ = write!(open, "><o r=\"{}\"", escape(base.rotation));
        for (attribute, value) in ["bc", "bc2", "bc3", "ac", "sc"].iter().zip(base.colours) {
            let _ = write!(open, " {attribute}=\"{}\"", escape(value));
        }
        Ok(Part { name, before: at - after_header, whole, open, position: base.position, settings, sort, table, first })
    }

    /// Whether what follows a component begins at the reader's place.
    fn is_at(&mut self, after: After) -> bool {
        let at = self.at;
        match after {
            After::Component => match self.header_at(at) {
                Some((_, _, sort, end)) => sort.class == CLASS_MICROPROCESSOR || self.base_at(end).is_some(),
                None => false,
            },
            After::Body { last } => {
                let Some(tail) = fireless(self.data, at) else { return false };
                let Some(rest) = self.data.get(at + tail..) else { return false };
                if last {
                    // The links, a flag and a number, to the last byte.
                    let Some(count) = rest.first_chunk::<2>().map(|c| u16::from_le_bytes(*c) as usize) else { return false };
                    rest.len() == 2 + count * LINK + 5
                        && rest[2..].chunks_exact(LINK).take(count).all(|link| link[25..28] == [0, 0, 0])
                } else {
                    // Another body: an id, two matrices that are those of a
                    // place - axes of length one, nothing in the fourth
                    // column - a count, and a component if it has any.
                    // (Zeros with a 1.0 here and there are common inside
                    // components; a looser test takes them for a body.)
                    let Some(header) = rest.first_chunk::<136>() else { return false };
                    let float = |i: usize| f32::from_le_bytes(header[4 + i * 4..8 + i * 4].try_into().expect("4 bytes"));
                    let place = |m: usize| {
                        (0..3).all(|row| {
                            let axis = [float(m + 4 * row), float(m + 4 * row + 1), float(m + 4 * row + 2)];
                            (axis.iter().map(|v| v * v).sum::<f32>() - 1.0).abs() < 0.01 && float(m + 4 * row + 3) == 0.0
                        }) && (12..15).all(|i| float(m + i).is_finite() && float(m + i).abs() < 1e6)
                            && float(m + 15) == 1.0
                    };
                    let id = u32::from_le_bytes(header[..4].try_into().expect("4 bytes"));
                    let count = u32::from_le_bytes(header[132..].try_into().expect("4 bytes"));
                    let after = at + tail + 136;
                    id != 0
                        && place(0)
                        && place(16)
                        && count <= MAX_COUNT
                        && match count {
                            0 => fireless(self.data, after).is_some(),
                            _ => self.header_at(after).is_some(),
                        }
                }
            }
        }
    }

    /// The start of a component at `at`: its definition's name, how it is
    /// mirrored, what of its definition decides how it is written, and where
    /// the header ends.
    fn header_at(&mut self, at: usize) -> Option<(&'a str, u8, classes::Sort, usize)> {
        let rest = self.data.get(at..)?;
        let len = u16::from_le_bytes(*rest.first_chunk::<2>()?) as usize;
        if !(1..=96).contains(&len) {
            return None;
        }
        let name = rest.get(2..2 + len)?;
        let mirror = *rest.get(2 + len)?;
        // A mod's part is named by its author's file: dots, spaces and
        // other letters occur.
        if mirror > 7 || name.iter().any(u8::is_ascii_control) {
            return None;
        }
        let name = std::str::from_utf8(name).ok()?;
        let sort = (self.class_of)(name)?;
        Some((name, mirror, sort, at + 2 + len + 1))
    }

    /// What all components share, if that is what is at `at`: a place, a
    /// rotation of nine small numbers, five short texts and, with the state
    /// a client sends along, the damage.
    fn base_at(&self, at: usize) -> Option<Base<'a>> {
        let mut r = Reader { data: self.data, at, class_of: &mut |_: &str| -> Option<classes::Sort> { None }, patches: Vec::new() };
        let position = r.vec3i("").ok()?;
        let rotation = r.text("").ok()?;
        // Nine whole numbers. Mostly 0, 1 and -1; players also shear and
        // stretch parts by editing their files, which puts in anything up
        // to a few hundred (a rocket of a recorded vehicle had
        // `-1,1,0,48,0,-349,-1,-1,0`), and further, to make a part
        // vanish (a rocket nozzle of a recorded vehicle had
        // `0,0,0,0,0,-10000000,0,0,0`): any whole number the game keeps.
        let small = |n: &str| n.len() <= 11 && n.parse::<i32>().is_ok();
        let numbers = rotation.split(',').filter(|n| small(n)).count();
        if numbers != 9 || rotation.split(',').count() != 9 || position.iter().any(|v| v.unsigned_abs() > 100_000) {
            return None;
        }
        let mut colours = [""; 5];
        for colour in &mut colours {
            *colour = r.text("").ok()?;
            if colour.len() > 4096 || !colour.bytes().all(|b| b.is_ascii_graphic()) {
                return None;
            }
        }
        let _damage = r.u32("").ok()?;
        Some(Base { position, rotation, colours, end: r.at })
    }
}

/// How long the end of a body at `at` is when nothing in it burns: its
/// fires (`sub_1403BEB10`, flags 4), the outer compartment's fire record
/// (`sub_1407253F0`: a `u32` count of fires, 0) and the compartments' list
/// (`sub_140725630`: a `u16` size, then that many records, each a `u32`
/// count of 0). A vehicle that was never built with compartments has
/// none of them (6 bytes); a player's helicopter has six (30 bytes). `None`
/// where a count is not 0 or the data ends.
fn fireless(data: &[u8], at: usize) -> Option<usize> {
    let word = |i: usize| data.get(i..i + 4).map(|b| u32::from_le_bytes(b.try_into().expect("4 bytes")));
    if word(at)? != 0 {
        return None;
    }
    let size = data.get(at + 4..at + 6).map(|b| u16::from_le_bytes([b[0], b[1]]) as usize)?;
    (0..size).all(|k| word(at + 6 + 4 * k) == Some(0)).then_some(6 + 4 * size)
}
/// A link between two logic nodes: two places and a kind.
const LINK: usize = 28;

#[derive(Clone, Copy)]
enum After {
    Component,
    Body { last: bool },
}

/// `<name>inner</name>`, or `<name/>` for nothing.
fn element(x: &mut String, name: &str, inner: &str) {
    if inner.is_empty() {
        let _ = write!(x, "<{name}/>");
    } else {
        let _ = write!(x, "<{name}>{inner}</{name}>");
    }
}

/// `<name x y z/>` with what is zero left out, as the game writes it.
fn vec3i(x: &mut String, name: &str, v: [i32; 3]) {
    let _ = write!(x, "<{name}");
    for (axis, v) in ["x", "y", "z"].iter().zip(v) {
        if v != 0 {
            let _ = write!(x, " {axis}=\"{v}\"");
        }
    }
    *x += "/>";
}

/// A matrix as the game writes one: nothing for the identity, else the
/// elements that are not the identity's, named by row and column.
fn matrix(x: &mut String, name: &str, m: &[f32; 16]) {
    if *m == IDENTITY {
        return;
    }
    let _ = write!(x, "<{name}");
    for (index, (v, identity)) in m.iter().zip(IDENTITY).enumerate() {
        if *v != identity {
            let _ = write!(x, " {}{}=\"{}\"", index / 4, index % 4, float(*v));
        }
    }
    *x += "/>";
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::blueprint::Blueprint;

    /// Writes the binary form, for the tests: what a client would send.
    #[derive(Default)]
    pub(crate) struct Writer(pub Vec<u8>);

    impl Writer {
        pub(crate) fn text(&mut self, text: &str) -> &mut Self {
            self.0.extend((text.len() as u16).to_le_bytes());
            self.0.extend(text.as_bytes());
            self
        }

        pub(crate) fn u32(&mut self, v: u32) -> &mut Self {
            self.0.extend(v.to_le_bytes());
            self
        }

        pub(crate) fn bytes(&mut self, bytes: &[u8]) -> &mut Self {
            self.0.extend(bytes);
            self
        }

        pub(crate) fn header(&mut self, bodies: u16) -> &mut Self {
            // Version, not modded, no offset, no authors, no map name.
            self.u32(3).bytes(&[0; 13]).bytes(&[0, 0]).text("").bytes(&bodies.to_le_bytes())
        }

        pub(crate) fn body(&mut self, unique_id: u32, local: &[f32; 16], components: u32) -> &mut Self {
            self.u32(unique_id);
            for v in IDENTITY.iter().chain(local) {
                self.bytes(&v.to_le_bytes());
            }
            self.u32(components)
        }

        /// A component up to its damage.
        pub(crate) fn component(&mut self, name: &str, mirror: u8, position: [i32; 3], rotation: &str) -> &mut Self {
            self.text(name).bytes(&[mirror]);
            self.base(position, rotation)
        }

        pub(crate) fn base(&mut self, position: [i32; 3], rotation: &str) -> &mut Self {
            for v in position {
                self.bytes(&v.to_le_bytes());
            }
            self.text(rotation).text("FF7F27").text("FF7F27").text("FF7F27").text("FFFFFF").text("6").u32(0)
        }

        pub(crate) fn end(&mut self, links: &[([i32; 3], [i32; 3], u32)], bodies_id: u32) -> Vec<u8> {
            self.bytes(&(links.len() as u16).to_le_bytes());
            for (from, to, kind) in links {
                for v in from.iter().chain(to) {
                    self.bytes(&v.to_le_bytes());
                }
                self.u32(*kind);
            }
            self.bytes(&[0]).u32(bodies_id);
            std::mem::take(&mut self.0)
        }
    }

    const UPRIGHT: &str = "1,0,0,0,1,0,0,0,1";

    fn classes(name: &str) -> Option<u32> {
        Some(match name {
            "01_block" | "02_wedge" => 0,
            "window" => 9,
            "trans_straight" => 6,
            "seat" => 1,
            "microprocessor" => 37,
            _ => return None,
        })
    }

    /// The text every client is sent has none of the numbers that are none
    /// which the sender's had.
    #[test]
    fn a_body_that_is_nowhere_is_where_its_vehicle_is() {
        for (at, wild) in [(13, f32::NAN), (14, f32::MAX), (5, -f32::MAX), (0, f32::INFINITY)] {
            let mut matrix = IDENTITY;
            matrix[12] = 3.0;
            let plan = |matrix: &[f32; 16]| {
                let mut w = Writer::default();
                w.header(1).body(12, matrix, 1).component("01_block", 0, [0, 0, 0], UPRIGHT);
                w.bytes(&[0; 6]);
                let sent = w.end(&[], 77);
                let xml = to_xml(&sent, &mut |_| Some(0)).unwrap().xml;
                (Blueprint::parse(&xml).unwrap().bodies[0].local_transform, xml)
            };
            assert_eq!(plan(&matrix).0, matrix);
            matrix[at] = wild;
            let (placed, xml) = plan(&matrix);
            assert_eq!(placed, IDENTITY);
            assert!(!xml.contains("local_transform") && !xml.to_lowercase().contains("nan"), "{xml}");
        }
    }

    #[test]
    fn a_mods_part_may_have_any_name() {
        for name in ["lab.part", "Big pump (v2)", "nuts & \"bolts\"", "\u{43d}\u{430}\u{441}\u{43e}\u{441}"] {
            let mut w = Writer::default();
            w.header(1).body(12, &IDENTITY, 2).component("01_block", 0, [0, 0, 0], UPRIGHT).component(name, 0, [1, 0, 0], UPRIGHT);
            w.bytes(&[0; 6]);
            let sent = w.end(&[], 77);
            let mut of = |asked: &str| (asked == name || asked == "01_block").then_some(0);
            let plan = Blueprint::parse(&to_xml(&sent, &mut of).unwrap().xml).unwrap();
            assert_eq!(plan.bodies[0].components.iter().map(|c| &*c.definition).collect::<Vec<_>>(), ["01_block", name]);
        }
    }

    #[test]
    fn returning_a_tank_empties_its_volume_and_keeps_every_setting() {
        // Type 8: the primary volume emptied whole (`sub_1405FD1D0`); type
        // 7: nothing of the component changes. The fill setting stays.
        for (water_type, cleared) in [(8u32, true), (7, false)] {
            let mut sort = classes::Sort::class_only(24);
            sort.water_component_type = water_type;
            let mut w = Writer::default();
            w.header(1).body(12, &IDENTITY, 1).component("fuel_part", 0, [0, 0, 0], UPRIGHT);
            let table_at = w.0.len();
            w.0.resize(table_at + 4096, 0);
            let (end, settings) = classes::read_as(&sort, &w.0, table_at).expect("synthetic class-24 table");
            w.0.truncate(end);
            let mut expected_fields = 0;
            for field in settings.raw_fields.iter().filter(|field| field.state && field.name.starts_with("contained_volume")) {
                assert_eq!(field.len, 64);
                let volume = &mut w.0[field.at..field.at + field.len];
                volume[..4].copy_from_slice(&12.0f32.to_le_bytes());
                for (fluid, value) in [(crate::fluid::WATER, 7.0f32), (crate::fluid::DIESEL, 2.0), (crate::fluid::JET_FUEL, 3.0)] {
                    let at = 12 + 4 * fluid;
                    volume[at..at + 4].copy_from_slice(&value.to_le_bytes());
                }
                expected_fields += 1;
            }
            assert_eq!(expected_fields, 3);
            let fill = settings.raw_fields.iter().find(|field| field.name == "fluid_fill" && !field.state).unwrap();
            w.0[fill.at..fill.at + 4].copy_from_slice(&0.5f32.to_le_bytes());
            w.bytes(&[0; 6]);
            let sent = w.end(&[], 77);

            let returned = clear_returned_resources(&sent, &mut |name| (name == "fuel_part").then_some(sort)).unwrap();
            let (_, returned_settings) = classes::read_as(&sort, &returned, table_at).unwrap();
            let fill = returned_settings.raw_fields.iter().find(|field| field.name == "fluid_fill" && !field.state).unwrap();
            assert_eq!(f32::from_le_bytes(returned[fill.at..fill.at + 4].try_into().unwrap()), 0.5);
            for field in returned_settings.raw_fields.iter().filter(|field| field.state && field.name.starts_with("contained_volume")) {
                let volume = &returned[field.at..field.at + field.len];
                let value = |at: usize| f32::from_le_bytes(volume[at..at + 4].try_into().unwrap());
                let emptied = cleared && field.name == "contained_volume";
                let [total, water, diesel, jet] = if emptied { [0.0; 4] } else { [12.0, 7.0, 2.0, 3.0] };
                assert_eq!(value(0), total, "{water_type} {}", field.name);
                assert_eq!(value(12 + 4 * crate::fluid::WATER), water);
                assert_eq!(value(12 + 4 * crate::fluid::DIESEL), diesel);
                assert_eq!(value(12 + 4 * crate::fluid::JET_FUEL), jet);
            }
            assert_eq!(to_xml_as(&returned, &mut |name| (name == "fuel_part").then_some(sort)).unwrap().components, 1);
        }
    }

    /// Two bodies: blocks, a pipe with a name, a seat and a microprocessor
    /// with settings of their own, the seat the last of its body.
    fn sample() -> Vec<u8> {
        let mut moved = IDENTITY;
        moved[12..15].copy_from_slice(&[1.5, -0.25, 0.0]);
        let mut w = Writer::default();
        w.header(2).body(12, &IDENTITY, 5);
        w.component("01_block", 0, [0, 0, 0], UPRIGHT);
        w.component("trans_straight", 0, [0, 1, 0], "0,0,1,0,1,0,-1,0,0").text("Fuel <main>");
        // What a microprocessor is made of, then where it is, then more.
        w.text("microprocessor").bytes(&[0]).text("Pulse").u32(2).u32(3).bytes(&[0xAA; 40]);
        w.base([-2, 2, 0], UPRIGHT).text("").bytes(&[1, 2, 3, 4, 5, 6, 7]);
        // Sheared by hand in its file: such rotations exist.
        w.component("02_wedge", 4, [1, 0, -3], "-1,0,0,0,1,-2,0,0,-1");
        w.component("seat", 0, [0, 5, -1], UPRIGHT).text("Driver").bytes(&[0x11; 300]);
        w.bytes(&[0; 6]);
        w.body(13, &moved, 2);
        w.component("seat", 2, [3, 0, 0], UPRIGHT).text("").bytes(&[0x22; 90]);
        w.component("window", 0, [4, 0, 0], UPRIGHT);
        w.bytes(&[0; 6]);
        w.end(&[([0, 1, 0], [0, 5, -1], 4), ([1, 0, 0], [2, 0, 0], 0)], 77)
    }

    #[test]
    fn a_vehicle_from_a_workbench_becomes_a_vehicle_document() {
        let t = to_xml(&sample(), &mut classes).unwrap();
        let colours = "bc=\"FF7F27\" bc2=\"FF7F27\" bc3=\"FF7F27\" ac=\"FFFFFF\" sc=\"6\"";
        let expected = format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?><vehicle data_version=\"3\" bodies_id=\"77\"><authors/><bodies>\
             <body unique_id=\"12\"><components>\
             <c d=\"01_block\"><o r=\"{UPRIGHT}\" {colours}><vp/></o></c>\
             <c d=\"trans_straight\"><o r=\"0,0,1,0,1,0,-1,0,0\" {colours} custom_name=\"Fuel &lt;main&gt;\"><vp y=\"1\"/></o></c>\
             <c d=\"microprocessor\"><o r=\"{UPRIGHT}\" {colours}><vp x=\"-2\" y=\"2\"/></o></c>\
             <c d=\"02_wedge\" t=\"4\"><o r=\"-1,0,0,0,1,-2,0,0,-1\" {colours}><vp x=\"1\" z=\"-3\"/></o></c>\
             <c d=\"seat\"><o r=\"{UPRIGHT}\" {colours}><vp y=\"5\" z=\"-1\"/></o></c>\
             </components></body>\
             <body unique_id=\"13\"><local_transform 30=\"1.5\" 31=\"-0.25\"/><components>\
             <c d=\"seat\" t=\"2\"><o r=\"{UPRIGHT}\" {colours}><vp x=\"3\"/></o></c>\
             <c d=\"window\"><o r=\"{UPRIGHT}\" {colours}><vp x=\"4\"/></o></c>\
             </components></body></bodies>\
             <logic_node_links><logic_node_link type=\"4\"><voxel_pos_0 y=\"1\"/><voxel_pos_1 y=\"5\" z=\"-1\"/></logic_node_link>\
             <logic_node_link><voxel_pos_0 x=\"1\"/><voxel_pos_1 x=\"2\"/></logic_node_link></logic_node_links></vehicle>"
        );
        assert_eq!(t.xml, expected);
        assert_eq!((t.bodies, t.components, t.links), (2, 7, 2));
        // What was passed over: the settings of the seats (a name's length
        // and the rest) and of the microprocessor, before and after where
        // it is.
        let passed: Vec<(&str, (usize, usize))> = t.passed_over.iter().map(|(k, v)| (k.as_str(), *v)).collect();
        assert_eq!(passed, [("microprocessor", (1, 7 + 8 + 40 + 9)), ("seat", (2, 8 + 300 + 2 + 90))]);
        // And the document reads as a vehicle.
        let v = Blueprint::parse(&t.xml).unwrap();
        assert_eq!((v.bodies.len(), v.components()), (2, 7));
        assert_eq!((v.bodies[0].components[3].mirror, v.bodies[0].components[3].position), (4, [1, 0, -3]));
        assert_eq!(v.bodies[1].local_transform[12..], [1.5, -0.25, 0.0, 1.0]);
    }

    /// A body built with compartments ends with a record for each, all
    /// without fires (a player's helicopter: six): it reads as the same body
    /// without them. A fire in one is not read, and says so.
    #[test]
    fn a_body_ends_with_a_fireless_record_for_each_compartment() {
        let vehicle = |tail: &[u8]| {
            let mut w = Writer::default();
            w.header(2).body(12, &IDENTITY, 1);
            w.component("01_block", 0, [0, 0, 0], UPRIGHT);
            w.bytes(tail);
            w.body(13, &IDENTITY, 1);
            w.component("window", 0, [4, 0, 0], UPRIGHT);
            w.bytes(tail);
            w.end(&[], 77)
        };
        let plain = to_xml(&vehicle(&[0; 6]), &mut classes).unwrap();
        let mut three = vec![0, 0, 0, 0, 3, 0];
        three.extend([0; 12]);
        let compartments = to_xml(&vehicle(&three), &mut classes).unwrap();
        assert_eq!(compartments.xml, plain.xml);
        assert_eq!((compartments.bodies, compartments.components), (2, 2));
        let mut burning = vec![0, 0, 0, 0, 1, 0];
        burning.extend([1, 0, 0, 0]);
        assert!(to_xml(&vehicle(&burning), &mut classes).is_err());
    }

    /// A part made to vanish by editing its file has a rotation of big
    /// numbers (a player's plane: two rocket nozzles at
    /// `0,0,0,0,0,-10000000,0,0,0`), in a body of twelve compartments that
    /// is not the last. The part is read as a part: taken for none, it was
    /// passed over, its body was counted short and the reading ran into
    /// the next body.
    #[test]
    fn a_part_with_a_huge_rotation_in_a_body_of_twelve_compartments_is_read() {
        let mut twelve = vec![0, 0, 0, 0, 12, 0];
        twelve.extend([0; 48]);
        let huge = "0,0,0,0,0,-10000000,0,0,0";
        let mut w = Writer::default();
        w.header(2).body(12, &IDENTITY, 3);
        w.component("01_block", 0, [0, 0, 0], UPRIGHT);
        w.component("01_block", 0, [1, 0, 0], huge);
        w.component("window", 0, [2, 0, 0], UPRIGHT);
        w.bytes(&twelve);
        w.body(13, &IDENTITY, 1);
        w.component("window", 0, [4, 0, 0], UPRIGHT);
        w.bytes(&twelve);
        let t = to_xml(&w.end(&[], 77), &mut classes).unwrap();
        assert_eq!((t.bodies, t.components), (2, 4));
        assert!(t.xml.contains(&format!("<c d=\"01_block\"><o r=\"{huge}\"")), "{}", t.xml);
        let v = Blueprint::parse(&t.xml).unwrap();
        assert_eq!(v.bodies[0].components[1].rotation, [0, 0, 0, 0, 0, -10_000_000, 0, 0, 0]);
        assert_eq!(v.bodies[1].components[0].position, [4, 0, 0]);
    }

    #[test]
    fn what_is_not_a_vehicle_is_refused_with_a_reason() {
        let refused = |data: &[u8]| to_xml(data, &mut classes).unwrap_err();
        let whole = sample();
        assert_eq!(refused(&[]), "the vehicle ends inside the format version");
        assert_eq!(refused(&[2, 0, 0, 0]), "the vehicle is in format 2, not 3");
        assert_eq!(refused(&whole[..20]), "the vehicle ends inside the header");
        assert_eq!(refused(&whole[..30]), "the vehicle ends inside a body");
        // Cut anywhere, it is not taken for a shorter vehicle.
        for cut in (21..whole.len()).step_by(7) {
            assert!(to_xml(&whole[..cut], &mut classes).is_err(), "cut at {cut}");
        }
        let mut longer = whole.clone();
        longer.push(0);
        assert!(to_xml(&longer, &mut classes).is_err());
        // A kind of component nobody knows.
        let mut w = Writer::default();
        w.header(1).body(1, &IDENTITY, 1).component("mod_part", 0, [0; 3], UPRIGHT).bytes(&[0; 6]);
        let unknown = w.end(&[], 1);
        assert!(refused(&unknown).starts_with("no component is at byte 159 (08006d6f645f706172740000"), "{}", refused(&unknown));
        let mut w = Writer::default();
        w.header(0);
        assert_eq!(refused(&w.end(&[], 1)), "the vehicle has no bodies");
    }

    /// A vehicle large enough to be read ahead on threads ([`to_xml_of`])
    /// reads to the same text, counts and passed-over bytes.
    #[test]
    fn a_vehicle_read_ahead_on_threads_reads_the_same() {
        let bodies = 300u16;
        let mut w = Writer::default();
        w.header(bodies);
        for b in 0..bodies {
            w.body(100 + u32::from(b), &IDENTITY, 20);
            for c in 0..20 {
                match c % 4 {
                    0 => w.component("01_block", 0, [c, i32::from(b % 7), 0], UPRIGHT),
                    1 => w.component("trans_straight", 0, [c, 1, 0], UPRIGHT).text("pipe"),
                    2 => w.component("seat", 0, [c, 2, 0], UPRIGHT).text("Driver").bytes(&[0x11; 120]),
                    _ => w.component("window", 0, [c, 3, 0], UPRIGHT),
                };
            }
            w.bytes(&[0; 6]);
        }
        let data = w.end(&[([0, 1, 0], [1, 1, 0], 0)], 5);
        assert!(data.len() >= AHEAD_LEAST);
        let alone = to_xml(&data, &mut classes).unwrap();
        let _reading = crate::par::reading();
        crate::par::set_limit(6);
        let together = to_xml_with(&data, &mut (), |_| (), |_, n| classes(n).map(classes::Sort::class_only));
        crate::par::set_limit(0);
        assert_eq!(together.unwrap(), alone);
        assert_eq!((alone.bodies, alone.components), (300, 6000));
    }

    #[test]
    fn numbers_are_printed_as_the_game_prints_them() {
        assert_eq!(float(1.0), "1");
        assert_eq!(float(-0.25), "-0.25");
        assert_eq!(float(24.483_561), "24.483561");
        assert_eq!(float(0.1), "0.1");
        assert_eq!(float(-0.0), "-0");
    }

    /// Every vehicle a real client sent, as far as there are any: all
    /// `spawn-*.bin` under `SW_DUMP_DIR` and the folders in it are read to
    /// their last byte, with the definitions of `SW_GAME_ROM`.
    #[test]
    fn every_recorded_vehicle_reads_to_its_end() {
        let (Ok(dump), Ok(rom)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM")) else {
            eprintln!("SW_DUMP_DIR and SW_GAME_ROM are not both set: nothing checked");
            return;
        };
        let mut catalog = crate::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut files = Vec::new();
        let mut folders = vec![std::path::PathBuf::from(dump)];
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
        assert!(!files.is_empty());
        // What was passed over in all the vehicles: by class and definition,
        // how many components and bytes.
        let mut all: BTreeMap<(u32, String), (usize, usize)> = BTreeMap::new();
        let mut components = 0;
        for file in &files {
            let sent = std::fs::read(file).unwrap();
            let t = to_xml_as(&sent, &mut |name| catalog.get(name).ok().map(|d| classes::Sort::of(&d))).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
            // Read ahead on eight threads, the same.
            let _reading = crate::par::reading();
            crate::par::set_limit(8);
            let together = to_xml_of(&sent, &mut catalog);
            crate::par::set_limit(0);
            assert!(together.as_ref() == Ok(&t), "{}: read otherwise on eight threads", file.display());
            components += t.components;
            for (name, (parts, bytes)) in &t.passed_over {
                let class = catalog.get(name).map_or(u32::MAX, |d| d.class);
                let entry = all.entry((class, name.clone())).or_default();
                *entry = (entry.0 + parts, entry.1 + bytes);
            }
            let (parts, bytes) = t.passed_over.values().fold((0, 0), |(p, b), v| (p + v.0, b + v.1));
            eprintln!(
                "vehicle {}: {} bytes, {} body(ies), {} component(s), {} link(s); passed over: {bytes} byte(s) of {parts} component(s)",
                file.display(),
                sent.len(),
                t.bodies,
                t.components,
                t.links
            );
            let plan = Blueprint::parse(&t.xml).unwrap();
            // What the physics makes of it: does it float?
            let own_places = plan.bodies.iter().filter(|b| b.local_transform != crate::blueprint::IDENTITY).count();
            let weighed = crate::mass::weigh(&plan, &mut catalog);
            match weighed.map(|w| crate::hull::Hull::of(&w)) {
                Ok(Some(hull)) => {
                    let size = [0, 1, 2].map(|i| hull.bounds.1[i] - hull.bounds.0[i] + 1);
                    eprintln!(
                        "vehicle   hull: {:.0} kg, {} box(es), {} solid voxel(s) + {} enclosed cell(s) = {:.0} m3, carrying {:.0} kg; {} x {} x {} voxels, {} wheel(s), {} body(ies) with a place of their own",
                        hull.mass,
                        hull.boxes.len(),
                        hull.solid,
                        hull.cells.len() - hull.solid,
                        hull.volume(),
                        hull.volume() * crate::space::water_density(hull.mass),
                        size[0],
                        size[1],
                        size[2],
                        hull.wheels.len(),
                        own_places
                    );
                }
                Ok(None) => eprintln!("vehicle   hull: none"),
                Err(e) => eprintln!("vehicle   hull: not weighed: {e}"),
            }
        }
        let (parts, bytes) = all.values().fold((0, 0), |(p, b), v| (p + v.0, b + v.1));
        let mut by_class: BTreeMap<u32, (usize, usize)> = BTreeMap::new();
        for ((class, _), (n, b)) in &all {
            let entry = by_class.entry(*class).or_default();
            *entry = (entry.0 + n, entry.1 + b);
        }
        let classes: Vec<String> = by_class.iter().map(|(class, (n, b))| format!("{class} {n}/{b}")).collect();
        let each: Vec<String> = all.iter().map(|((class, name), (n, b))| format!("{class} {name} {n}/{b}")).collect();
        eprintln!(
            "vehicle passed over in {} vehicles: {parts} of {components} components, {bytes} bytes; components/bytes by class: [{}], by class and definition: [{}]",
            files.len(),
            classes.join(", "),
            each.join(", ")
        );
    }

    /// Against what a real client sent: point `SW_DUMP_DIR` at a folder
    /// with the starter boat as a client sent it from a workbench
    /// (`spawn-1.bin`, written by sw-proto's capture test) and
    /// `SW_GAME_ROM` at the game's `rom` folder. Without them nothing is
    /// checked.
    #[test]
    fn the_starter_boat_a_client_sent_is_the_starter_boat() {
        let (Ok(dump), Ok(rom)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM")) else {
            eprintln!("SW_DUMP_DIR and SW_GAME_ROM are not both set: nothing checked");
            return;
        };
        let sent = std::fs::read(std::path::Path::new(&dump).join("spawn-1.bin")).unwrap();
        let rom = std::path::Path::new(&rom);
        let mut catalog = crate::definition::Catalog::new(rom.join("data/definitions"));
        let t = to_xml_as(&sent, &mut |name| catalog.get(name).ok().map(|d| classes::Sort::of(&d))).unwrap();
        eprintln!(
            "{} bytes in, {} of text out: {} body(ies), {} component(s), {} link(s)",
            sent.len(),
            t.xml.len(),
            t.bodies,
            t.components,
            t.links
        );
        let (kinds, parts, bytes) = t.passed_over.iter().fold((0, 0, 0), |(k, p, b), (_, v)| (k + 1, p + v.0, b + v.1));
        eprintln!("settings passed over: {bytes} byte(s) of {parts} component(s) of {kinds} kind(s)");
        let ours = Blueprint::parse(&t.xml).unwrap();
        let file = rom.join("data/preset_vehicles_advanced/starter_boat.xml");
        let theirs = Blueprint::parse(&String::from_utf8_lossy(&std::fs::read(file).unwrap())).unwrap();
        assert_eq!(ours.bodies.len(), theirs.bodies.len());
        for (a, b) in ours.bodies.iter().zip(&theirs.bodies) {
            assert_eq!((a.unique_id, a.local_transform, a.components.len()), (b.unique_id, b.local_transform, b.components.len()));
            for (index, (x, y)) in a.components.iter().zip(&b.components).enumerate() {
                // The sizes of microprocessors are among what is passed over.
                let x = crate::blueprint::ComponentPlan { chip: y.chip, ..x.clone() };
                assert_eq!(&x, y, "component {index} of body {}", a.unique_id);
            }
        }
        // And what the components are set to: every setting the file
        // states - it leaves out what is the default - is in the
        // translation with the same value, for the components whose
        // settings were not passed over. Those of the elements inside a
        // component (an instrument's `display_1`, its `col`, the n-th
        // `slot`) go by where they are; a microprocessor's insides are
        // compared elsewhere (`binary::chip`).
        let settings = |text: &str| {
            let mut components: Vec<(String, Vec<(String, String)>)> = Vec::new();
            let mut seen: BTreeMap<String, usize> = BTreeMap::new();
            crate::xml::walk(text, |path, tag| {
                match (path, tag.name) {
                    (["vehicle", "bodies", "body", "components"], _) => {
                        components.push((tag.get("d").unwrap_or("01_block").to_owned(), Vec::new()));
                        seen.clear();
                    }
                    (["vehicle", "bodies", "body", "components", _], "o") => {
                        let last = &mut components.last_mut().unwrap().1;
                        last.extend(tag.attributes.iter().map(|(n, v)| (n.to_string(), v.to_string())));
                    }
                    (["vehicle", "bodies", "body", "components", _, "o", inner @ ..], name)
                        if name != "vp" && !inner.contains(&"microprocessor_definition") && name != "microprocessor_definition" =>
                    {
                        let at = format!("{}/{name}", inner.join("/"));
                        let nth = seen.entry(at.clone()).or_default();
                        *nth += 1;
                        let last = &mut components.last_mut().unwrap().1;
                        last.extend(tag.attributes.iter().map(|(n, v)| (format!("{at}#{nth}.{n}"), v.to_string())));
                    }
                    _ => {}
                }
                Ok(())
            })
            .unwrap();
            components
        };
        let file = rom.join("data/preset_vehicles_advanced/starter_boat.xml");
        let theirs = settings(&String::from_utf8_lossy(&std::fs::read(file).unwrap()));
        let ours = settings(&t.xml);
        let (mut same, mut absent, mut differ) = (0, Vec::new(), Vec::new());
        for ((kind, a), (_, b)) in ours.iter().zip(&theirs) {
            for (name, value) in b {
                match a.iter().find(|(n, _)| n == name) {
                    Some((_, ours)) if ours == value => same += 1,
                    Some((_, ours)) => differ.push(format!("{kind}: {name}={ours:?}, the file has {value:?}")),
                    None => absent.push(format!("{kind} {name}")),
                }
            }
        }
        absent.dedup();
        eprintln!("settings of the file: {same} are in the translation with the same value, {} are not in it: {:?}", absent.len(), &absent[..absent.len().min(8)]);
        // What the translation states that the file does not: a default
        // the file leaves out, where the table does not know it is one.
        let mut extra: BTreeMap<String, usize> = BTreeMap::new();
        for ((kind, a), (_, b)) in ours.iter().zip(&theirs) {
            // (What all components share is not what this is about.)
            let shared = |n: &str| ["r", "bc", "bc2", "bc3", "ac", "sc"].contains(&n);
            for (name, _) in a.iter().filter(|(n, _)| !shared(n) && !b.iter().any(|(m, _)| m == n)) {
                let name: String = name.chars().filter(|c| !c.is_ascii_digit()).collect();
                *extra.entry(format!("{kind} {name}")).or_default() += 1;
            }
        }
        let mut most: Vec<(&String, &usize)> = extra.iter().collect();
        most.sort_by(|a, b| b.1.cmp(a.1));
        eprintln!("settings of the translation not in the file: {}", extra.values().sum::<usize>());
        for (k, n) in most.iter().take(12) {
            eprintln!("settings   {k} x{n}");
        }
        assert!(differ.is_empty(), "{} differ: {:?}", differ.len(), &differ[..differ.len().min(12)]);
    }
}
