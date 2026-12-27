//! A microprocessor in the binary form of a vehicle.
//!
//! A microprocessor is the one component that writes something before what
//! all components share: its definition - its name and size, the nodes on
//! its outside, and the group of parts inside it with their wiring and
//! settings (`reference/notes/microprocessor_logic.md`, section 7). A client
//! writes a vehicle with its state, and the parts write theirs in between
//! their settings: the values on their inputs and outputs, their counters.
//! Then, as the state of the group, every part is written a second time,
//! whole. After the definition come the place and the colours as for any
//! component, a name, the slots the nodes make, the slots once more as
//! state, and a counter.
//!
//! All of this is read here and what is of the definition is written out
//! as the `<microprocessor_definition>` element the game itself writes for
//! it; the starter boat's four come out letter for letter as the game's
//! file has them. Nothing is guessed: a part of a kind that is not known, a
//! second writing that differs from the first, a text longer than the
//! original takes, slots that are not what the nodes make - and the
//! microprocessor is not read at all, and passed over as it was before
//! this was known.

use crate::hash::HashMap;
use std::fmt::Write;

use super::{element, Reader};
use crate::classes;

/// A microprocessor as a client wrote it.
pub(super) struct Chip {
    /// Where what all components share begins: its definition ends there.
    pub base: usize,
    /// Where the component ends.
    pub end: usize,
    /// Its `<microprocessor_definition>`.
    pub definition: String,
    /// Its name and its slots.
    pub settings: classes::Settings,
}

/// The longest text the original's reader of the binary form takes; with a
/// longer one it loses its place.
const TEXT_LIMIT: usize = 8192;
/// The most entries its reader of a list counted in two bytes takes.
const LIST_LIMIT: u16 = 0x8000;
/// Groups inside groups: no vehicle has even one.
const DEPTH_LIMIT: usize = 8;
/// More nodes than a microprocessor has room for: none of the game's own
/// is larger than 6 by 5 voxels or has more than 42 nodes, and a voxel
/// takes four nodes that count. One with more is passed over, so that
/// nobody can have the simulation make its slots out of 32 768 nodes.
const NODE_LIMIT: u16 = 1024;

/// What a value on a node is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Bool,
    Number,
    Composite,
    Video,
    Audio,
}

impl Kind {
    /// Bytes of the value in the state: a byte, a number, 32 switches and
    /// 32 numbers; video and audio have none.
    fn size(self) -> usize {
        match self {
            Kind::Bool => 1,
            Kind::Number => 4,
            Kind::Composite => 132,
            Kind::Video | Kind::Audio => 0,
        }
    }
}

const B: Kind = Kind::Bool;
const F: Kind = Kind::Number;
const C: Kind = Kind::Composite;
const V: Kind = Kind::Video;
const A: Kind = Kind::Audio;

/// One thing a part writes, in the order the original's code writes them.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Item {
    /// An input: where it takes its value from (definition), then its
    /// value (state). In the text an element of this name, left out when
    /// it says nothing.
    In(&'static str, Kind),
    /// An output: its value (state). The text form of a definition has
    /// nothing of it.
    Out(Kind),
    /// So many bytes that are state and nothing else.
    State(usize),
    /// A number with the text that was typed for it: an element.
    Number(&'static str),
    /// Attributes, each with the value at which it is left out.
    Text(&'static str, &'static str),
    Float(&'static str, f32),
    Word(&'static str, u32),
    /// Left out when off.
    Switch(&'static str),
    /// A signed number, left out at 0, that says a channel; a negative one
    /// means "as an input says".
    Channel(&'static str),
    /// How many inputs a large writer shows (`count`), left out at 32.
    Count,
    /// The items of a dropdown.
    Items,
    /// A number input that is only there with a negative channel.
    Told(&'static str),
    /// As many inputs as the count says, 32 at most: `in1`, `in2`.. These
    /// stay in the text when they say nothing.
    Inputs(Kind),
}

/// What a part of a kind writes; `None` for a kind that is not known. The
/// kinds are those of `reference/notes/microprocessor_logic.md` 2.2, the
/// order that of each kind's serializer (Parts A to D there).
fn items(kind: u32, is_bridge: bool) -> Option<&'static [Item]> {
    use Item::*;
    let table: &'static [Item] = match (is_bridge, kind) {
        (true, 0 | 1) | (false, 0) => &[In("in1", B), Out(B)],
        (true, 2 | 3) | (false, 14) => &[In("in1", F), Out(F)],
        (true, 4 | 5) => &[In("in1", C), Out(C)],
        (true, 6 | 7) => &[In("in1", V), Out(V)],
        (true, 8 | 9) => &[In("in1", A), Out(A)],
        (true, _) => return None,
        (false, 1..=5) => &[In("in1", B), In("in2", B), Out(B)],
        (false, 6..=8 | 38) => &[In("in1", F), In("in2", F), Out(F)],
        (false, 9) => &[In("in1", F), In("in2", F), Out(F), Out(B)],
        (false, 10) => &[In("in1", F), In("in2", F), In("in3", F), Out(F), Text("e", ""), State(12)],
        (false, 11) => &[In("in1", F), Out(F), Number("min"), Number("max")],
        (false, 12) => &[In("in1", F), Out(B), Number("min"), Number("max")],
        // What the register holds is written whatever is asked for.
        (false, 13) => &[In("in1", B), In("in2", B), In("in3", F), Out(F), Float("memory", 0.0), Number("r")],
        (false, 15) => &[Out(F), Number("n")],
        (false, 16) => &[Out(B)],
        (false, 17 | 18) => &[In("in1", F), In("in2", F), Out(B)],
        (false, 19) => &[Out(F), Text("name", "value"), Number("min"), Number("max"), Number("int"), Number("v")],
        (false, 20) => &[Out(F), Text("name", "value"), Items, Float("v", 0.0), Word("i", 0)],
        (false, 21) => &[In("in1", F), In("in2", B), Out(F), Out(F)],
        (false, 22) => &[In("in1", F), In("in2", F), In("in3", B), Out(F)],
        (false, 23) => &[In("in1", F), In("in2", F), In("in3", B), Out(F), Number("kp"), Number("ki"), Number("kd"), State(9)],
        (false, 24 | 25) => &[In("in1", B), In("in2", B), Out(B), Out(B), State(2)],
        (false, 26) => &[In("in1", B), Out(B), Float("ct", 1.0), Float("dt", 1.0), State(9)],
        (false, 27) => &[In("in1", B), Out(B), Float("on", 1.0), Float("off", 1.0), State(4)],
        (false, 28) => &[In("in1", B), Out(B), State(1)],
        (false, 29) => &[In("in1", C), Out(B), Channel("i"), Told("in2")],
        (false, 30) => &[In("in1", C), In("in2", B), Out(C), Channel("i")],
        (false, 31) => &[In("in1", C), Out(F), Channel("i"), Told("in2")],
        (false, 32) => &[In("in1", C), In("in2", F), Out(C), Channel("i")],
        (false, 33) => &[Out(B), Text("n", "toggle"), Text("on", "on"), Text("off", "off"), Switch("v")],
        (false, 34) => &[Out(F), Text("n", "number"), Number("v")],
        (false, 35) => &[In("in1", F), Out(F), State(5)],
        (false, 36) => &[
            In("in1", F),
            In("in2", F),
            In("in3", F),
            In("in4", F),
            In("in5", F),
            In("in6", F),
            In("in7", F),
            In("in8", F),
            Out(F),
            Text("e", ""),
        ],
        (false, 37) => &[
            In("in1", B),
            In("in2", B),
            In("in3", B),
            Out(F),
            Number("r"),
            Number("i"),
            Word("m", 0),
            Number("min"),
            Number("max"),
            State(1),
        ],
        (false, 39) => &[In("in1", F), In("in2", F), In("in3", F), In("in4", F), In("in5", F), In("in6", B), Out(F), State(9)],
        (false, 40) => &[In("inc", C), Count, Channel("offset"), Inputs(F), Told("inoff"), Out(C)],
        (false, 41) => &[In("inc", C), Count, Channel("offset"), Inputs(B), Told("inoff"), Out(C)],
        (false, 42) => &[In("in1", F), In("in2", F), Out(B), Number("e")],
        (false, 43) => &[In("in1", F), In("in2", B), Text("l", ""), Word("m", 0)],
        (false, 44) => &[In("in1", B), Text("l", ""), Text("on", ""), Text("off", ""), Word("m", 0)],
        (false, 45) => &[In("in1", F), Out(F), Text("e", "")],
        (false, 46) => &[In("in1", B), In("in2", B), In("in3", B), In("in4", B), Out(B), Text("e", "")],
        (false, 47) => &[
            In("in1", B),
            In("in2", B),
            In("in3", B),
            In("in4", B),
            In("in5", B),
            In("in6", B),
            In("in7", B),
            In("in8", B),
            Out(B),
            Text("e", ""),
        ],
        (false, 48) => &[In("in1", B), Out(B), Word("m", 1), State(1)],
        (false, 49 | 50) => &[In("in1", B), In("in2", F), Out(B), Word("u", 0), State(4)],
        (false, 51 | 52) => &[In("in1", B), In("in2", F), In("in3", B), Out(B), Word("u", 0), State(4)],
        (false, 53) => &[In("in1", C), In("in2", C), In("in3", B), Out(C)],
        (false, 54) => &[In("in1", F), Out(C)],
        (false, 55) => &[In("in1", C), Out(F)],
        (false, 56) => &[In("in1", C), In("in2", V), Out(C), Out(V), Text("script", "")],
        (false, 57) => &[In("in1", V), In("in2", V), In("in3", B), Out(V)],
        (false, 58) => &[Text("n", "number"), Text("v", "")],
        (false, 59) => &[In("in1", A), In("in2", A), In("in3", B), Out(A)],
        (false, _) => return None,
    };
    Some(table)
}

struct Cursor<'a> {
    data: &'a [u8],
    at: usize,
}

impl<'a> Cursor<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        let bytes = self.data.get(self.at..).and_then(|rest| rest.get(..n)).ok_or("the vehicle ends inside it")?;
        self.at += n;
        Ok(bytes)
    }

    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().expect("4 bytes")))
    }

    fn f32(&mut self) -> Result<f32, String> {
        Ok(f32::from_bits(self.u32()?))
    }

    /// A switch: the original writes 0 or 1 and nothing else.
    fn switch(&mut self) -> Result<bool, String> {
        match self.take(1)?[0] {
            0 => Ok(false),
            1 => Ok(true),
            other => Err(format!("a switch is {other}")),
        }
    }

    /// The length of a list that is counted in two bytes.
    fn count(&mut self, what: &str) -> Result<u16, String> {
        let count = u16::from_le_bytes(self.take(2)?.try_into().expect("2 bytes"));
        match count > LIST_LIMIT {
            true => Err(format!("{count} {what}")),
            false => Ok(count),
        }
    }

    fn text(&mut self) -> Result<&'a str, String> {
        let len = u16::from_le_bytes(self.take(2)?.try_into().expect("2 bytes")) as usize;
        if len > TEXT_LIMIT {
            return Err(format!("a text of {len} bytes"));
        }
        std::str::from_utf8(self.take(len)?).map_err(|_| "a text that is not text".into())
    }
}

/// A number as the game prints one, also where it is none.
fn number(v: f32) -> String {
    match (v.is_finite(), v.is_nan(), v.is_sign_negative()) {
        (true, ..) => classes::float(v),
        (_, true, false) => "nan".into(),
        (_, true, true) => "-nan(ind)".into(),
        (_, false, false) => "inf".into(),
        (_, false, true) => "-inf".into(),
    }
}

/// ` name="value"`.
fn attribute(x: &mut String, name: &str, value: impl std::fmt::Display) {
    let _ = write!(x, " {name}=\"{value}\"");
}

/// A text as the game's writer of documents puts one: between double
/// quotes, or between single ones when it has a double quote in it, and
/// with references for `&`, `<`, `>` and the quote it stands between.
/// Line ends and tabs stay as they are.
fn text_attribute(x: &mut String, name: &str, value: &str) {
    let quote = if value.contains('"') { '\'' } else { '"' };
    let _ = write!(x, " {name}={quote}");
    for c in value.chars() {
        match c {
            '&' => *x += "&amp;",
            '<' => *x += "&lt;",
            '>' => *x += "&gt;",
            '\'' if quote == '\'' => *x += "&apos;",
            c => x.push(c),
        }
    }
    x.push(quote);
}

/// A place on the editor's sheet: `<pos x y/>`, nothing where it is the
/// corner.
fn place(r: &mut Cursor, x: &mut String) -> Result<(), String> {
    let (px, py) = (r.f32()?, r.f32()?);
    if px != 0.0 || py != 0.0 {
        *x += "<pos";
        if px != 0.0 {
            attribute(x, "x", number(px));
        }
        if py != 0.0 {
            attribute(x, "y", number(py));
        }
        *x += "/>";
    }
    Ok(())
}

/// A number with its text: `<name text value/>`.
fn number_field(r: &mut Cursor, x: &mut String, name: &str) -> Result<(), String> {
    let (text, value) = (r.text()?, r.f32()?);
    let _ = write!(x, "<{name}");
    if !text.is_empty() {
        text_attribute(x, "text", text);
    }
    if value != 0.0 {
        attribute(x, "value", number(value));
    }
    *x += "/>";
    Ok(())
}

/// An input: what it is wired to, and its value.
fn input(r: &mut Cursor, x: &mut String, name: &str, kind: Kind, kept_empty: bool) -> Result<(), String> {
    let (component_id, node_index, disabled) = (r.u32()?, r.u32()?, r.switch()?);
    r.take(kind.size())?;
    if component_id == 0 && node_index == 0 && !disabled && !kept_empty {
        return Ok(());
    }
    let _ = write!(x, "<{name}");
    if component_id != 0 {
        attribute(x, "component_id", component_id);
    }
    if node_index != 0 {
        attribute(x, "node_index", node_index);
    }
    if disabled {
        attribute(x, "disabled", "true");
    }
    *x += "/>";
    Ok(())
}

/// One part, or one of the microprocessor's own connections: `<c type>
/// <object ..>..</object></c>`.
fn part(r: &mut Cursor, x: &mut String, kind: u32, is_bridge: bool) -> Result<(), String> {
    let Some(items) = items(kind, is_bridge) else {
        return Err(format!("a {} of type {kind}", if is_bridge { "connection" } else { "part" }));
    };
    let (mut attributes, mut inside) = (String::new(), String::new());
    let id = r.u32()?;
    if id != 0 {
        attribute(&mut attributes, "id", id);
    }
    place(r, &mut inside)?;
    let (mut channel, mut count) = (0i32, 0u32);
    for item in items {
        match *item {
            Item::In(name, kind) => input(r, &mut inside, name, kind, false)?,
            Item::Out(kind) => {
                r.take(kind.size())?;
            }
            Item::State(bytes) => {
                r.take(bytes)?;
            }
            Item::Number(name) => number_field(r, &mut inside, name)?,
            Item::Text(name, default) => {
                let text = r.text()?;
                if text != default {
                    text_attribute(&mut attributes, name, text);
                }
            }
            Item::Float(name, default) => {
                let value = r.f32()?;
                if value != default {
                    attribute(&mut attributes, name, number(value));
                }
            }
            Item::Word(name, default) => {
                let value = r.u32()?;
                if value != default {
                    attribute(&mut attributes, name, value);
                }
            }
            Item::Switch(name) => {
                if r.switch()? {
                    attribute(&mut attributes, name, "true");
                }
            }
            Item::Channel(name) => {
                channel = r.u32()? as i32;
                if channel != 0 {
                    attribute(&mut attributes, name, channel);
                }
            }
            Item::Count => {
                count = r.u32()?;
                if count != 32 {
                    attribute(&mut attributes, "count", count);
                }
            }
            Item::Items => {
                let mut list = String::new();
                for _ in 0..r.count("items of a dropdown")? {
                    let label = r.text()?;
                    list += "<i";
                    if label != "label" {
                        text_attribute(&mut list, "l", label);
                    }
                    list += ">";
                    number_field(r, &mut list, "v")?;
                    list += "</i>";
                }
                element(&mut inside, "items", &list);
            }
            Item::Told(name) => {
                if channel < 0 {
                    input(r, &mut inside, name, F, false)?;
                }
            }
            Item::Inputs(kind) => {
                for n in 1..=count.min(32) {
                    input(r, &mut inside, &format!("in{n}"), kind, true)?;
                }
            }
        }
    }
    *x += "<c";
    if kind != 0 {
        attribute(x, "type", kind);
    }
    let _ = match inside.is_empty() {
        true => write!(x, "><object{attributes}/></c>"),
        false => write!(x, "><object{attributes}>{inside}</object></c>"),
    };
    Ok(())
}

/// A group: what it is made of, then - its state - every part of it once
/// more as it was just written, and every group in it.
fn group(r: &mut Cursor, x: &mut String, name: &str, depth: usize) -> Result<(), String> {
    if depth > DEPTH_LIMIT {
        return Err("groups too deep inside groups".into());
    }
    let _ = write!(x, "<{name}");
    let id = r.u32()?;
    if id != 0 {
        attribute(x, "id", id);
    }
    *x += ">";
    place(r, x)?;
    // What the group is to the editor: a kind, a name, a description and
    // the inputs and outputs it would have as a part.
    let kind = r.u32()? as i32;
    let (title, description) = (r.text()?, r.text()?);
    *x += "<data";
    if kind != 0 {
        attribute(x, "type", kind);
    }
    if !title.is_empty() {
        text_attribute(x, "name", title);
    }
    if !description.is_empty() {
        text_attribute(x, "desc", description);
    }
    *x += ">";
    for (list, entry) in [("inputs", "i"), ("outputs", "o")] {
        let mut inner = String::new();
        for _ in 0..r.count(list)? {
            let (name, kind) = (r.text()?, r.u32()? as i32);
            let _ = write!(inner, "<{entry}");
            if !name.is_empty() {
                text_attribute(&mut inner, "name", name);
            }
            if kind != 0 {
                attribute(&mut inner, "type", kind);
            }
            inner += "/>";
        }
        element(x, list, &inner);
    }
    *x += "</data>";
    let mut written: Vec<(usize, usize)> = Vec::new();
    for (list, is_bridge) in [("components", false), ("components_bridge", true)] {
        let mut inner = String::new();
        for _ in 0..r.u32()? {
            let kind = r.u32()?;
            let from = r.at;
            part(r, &mut inner, kind, is_bridge)?;
            written.push((from, r.at));
        }
        element(x, list, &inner);
    }
    let mut inner = String::new();
    for _ in 0..r.count("groups")? {
        let from = r.at;
        group(r, &mut inner, "g", depth + 1)?;
        written.push((from, r.at));
    }
    element(x, "groups", &inner);
    let _ = write!(x, "</{name}>");
    for (from, to) in written {
        if r.take(to - from)? != &r.data[from..to] {
            return Err("what is written a second time is not what was written the first".into());
        }
    }
    Ok(())
}

/// Takes note of why a microprocessor was not read: the tests on recorded
/// vehicles show it.
pub(super) fn doubted(_why: String) {
    #[cfg(test)]
    eprintln!("vehicle   a microprocessor is not read: {_why}");
}

/// A node on the outside, as far as its slot goes.
struct Node {
    position: [i32; 3],
    mode: u32,
    kind: u32,
}

/// Reads the microprocessor whose definition begins at `at`, after the
/// component's own first bytes. An error says what was in the way.
pub(super) fn read(reader: &Reader, at: usize) -> Result<Chip, String> {
    let mut r = Cursor { data: reader.data, at };
    let mut x = String::from("<microprocessor_definition");
    let (name, description) = (r.text()?, r.text()?);
    let (width, length, id_counter, id_counter_node) = (r.u32()?, r.u32()?, r.u32()?, r.u32()?);
    let transform_index = r.take(1)?[0];
    if !name.is_empty() {
        text_attribute(&mut x, "name", name);
    }
    if !description.is_empty() {
        text_attribute(&mut x, "description", description);
    }
    for (name, value) in [("width", width), ("length", length), ("id_counter", id_counter)] {
        if value != 0 {
            attribute(&mut x, name, value);
        }
    }
    if id_counter_node != id_counter {
        attribute(&mut x, "id_counter_node", id_counter_node);
    }
    if transform_index != 0 {
        attribute(&mut x, "transform_index", transform_index);
    }
    // The picture on its top, row by row.
    for row in 0..16 {
        let bits = r.u32()?;
        if bits != 0 {
            attribute(&mut x, &format!("sym{row}"), bits);
        }
    }
    x += ">";
    let mut nodes: Vec<Node> = Vec::new();
    let mut inner = String::new();
    let count = r.count("nodes")?;
    if count > NODE_LIMIT {
        return Err(format!("{count} nodes"));
    }
    for _ in 0..count {
        let position = [r.u32()? as i32, r.u32()? as i32, r.u32()? as i32];
        let orientation = r.u32()?;
        let label = r.text()?;
        let (mode, kind) = (r.u32()?, r.u32()?);
        let description = r.text()?;
        let flags = r.u32()?;
        inner += "<n";
        for name in ["id", "component_id", "built_slot_index"] {
            let value = r.u32()?;
            if value != 0 {
                attribute(&mut inner, name, value);
            }
        }
        inner += "><node";
        if orientation != 0 {
            attribute(&mut inner, "orientation", orientation);
        }
        if !label.is_empty() {
            text_attribute(&mut inner, "label", label);
        }
        if mode != 0 {
            attribute(&mut inner, "mode", mode);
        }
        if kind != 0 {
            attribute(&mut inner, "type", kind);
        }
        if !description.is_empty() {
            text_attribute(&mut inner, "description", description);
        }
        if flags != 0 {
            attribute(&mut inner, "flags", flags);
        }
        if position == [0; 3] {
            inner += "/></n>";
        } else {
            inner += "><position";
            for (axis, v) in ["x", "y", "z"].iter().zip(position) {
                if v != 0 {
                    attribute(&mut inner, axis, v);
                }
            }
            inner += "/></node></n>";
        }
        nodes.push(Node { position, mode, kind });
    }
    element(&mut x, "nodes", &inner);
    group(&mut r, &mut x, "group", 0)?;
    x += "</microprocessor_definition>";

    // What all components share, and a name.
    let base_at = r.at;
    let base = reader.base_at(base_at).ok_or("its definition is not followed by where it is")?;
    r.at = base.end;
    let mut settings = classes::Settings::default();
    let custom_name = r.text()?;
    if !custom_name.is_empty() {
        text_attribute(&mut settings.attributes, "custom_name", custom_name);
    }
    // Its slots: one for each node that lies on it with no other of its
    // kind at the same place (on/off and number count as one kind there),
    // in this order of kinds, taking before giving, each kind in the order
    // of the nodes.
    let mut placed: HashMap<([i32; 3], u32), usize> = HashMap::default();
    for node in &nodes {
        *placed.entry((node.position, node.kind)).or_default() += 1;
    }
    let there = |node: &Node, kind: u32| placed.get(&(node.position, kind)).copied().unwrap_or(0);
    let valid = |node: &Node| {
        let [px, py, pz] = node.position;
        let on_it = (0..i64::from(width as i32)).contains(&i64::from(px)) && py == 0 && (0..i64::from(length as i32)).contains(&i64::from(pz));
        let paired = match node.kind {
            0 => there(node, 1),
            1 => there(node, 0),
            _ => 0,
        };
        on_it && there(node, node.kind) == 1 && paired == 0
    };
    // The kinds that have a slot, each with the bytes of one: whether it
    // is wired in the editor, and its value.
    const KINDS: [(u32, usize); 5] = [(0, 5), (1, 8), (5, 136), (6, 4), (7, 4)];
    // Of each kind: how many take a value (mode 1), how many give one (0).
    let mut counts = [[0usize; 2]; 5];
    for node in &nodes {
        let kind = KINDS.iter().position(|(kind, _)| *kind == node.kind);
        if let (Some(kind), 0 | 1, true) = (kind, node.mode, valid(node)) {
            counts[kind][usize::from(node.mode == 0)] += 1;
        }
    }
    let stated = r.u32()? as usize;
    let made: usize = counts.iter().flatten().sum();
    if stated != made {
        return Err(format!("it has {stated} slots where its nodes make {made}"));
    }
    let mut list = String::new();
    for (count, (_, size)) in counts.iter().zip(KINDS) {
        for _ in 0..count[0] + count[1] {
            match i32::from_le_bytes(r.take(size)?[..4].try_into().expect("4 bytes")) {
                0 => list += "<slot/>",
                connected => {
                    let _ = write!(list, "<slot editor_connected=\"{connected}\"/>");
                }
            }
        }
    }
    element(&mut settings.children, "logic_slots", &list);
    // Its state: the slots that carry a value once more, and the count of
    // its flicker when it is damaged.
    for (count, (_, size)) in counts.iter().zip(KINDS).take(3) {
        r.take((count[0] + count[1]) * size)?;
    }
    r.take(4)?;
    Ok(Chip { base: base_at, end: r.at, definition: x, settings })
}

#[cfg(test)]
mod tests {
    use super::super::tests::Writer;
    use super::super::{to_xml, IDENTITY};
    use super::*;
    use crate::chip::plan::{chips_in, Value};

    const UPRIGHT: &str = "1,0,0,0,1,0,0,0,1";

    /// What the bytes of a microprocessor are written with.
    trait Inside {
        fn f32(&mut self, v: f32) -> &mut Self;
        fn wired(&mut self, from: u32, size: usize) -> &mut Self;
        fn number(&mut self, text: &str, value: f32) -> &mut Self;
        fn part(&mut self, id: u32, x: f32, y: f32) -> &mut Self;
        fn node(&mut self, x: i32, label: &str, mode: u32, kind: u32, id: u32, bridge: u32) -> &mut Self;
    }

    impl Inside for Writer {
        fn f32(&mut self, v: f32) -> &mut Self {
            self.bytes(&v.to_le_bytes())
        }

        /// An input that takes from `from`, with a value of `size` bytes.
        fn wired(&mut self, from: u32, size: usize) -> &mut Self {
            self.u32(from).u32(0).bytes(&[0]).bytes(&vec![0; size])
        }

        fn number(&mut self, text: &str, value: f32) -> &mut Self {
            self.text(text).f32(value)
        }

        /// What begins a part: its id and its place on the sheet.
        fn part(&mut self, id: u32, x: f32, y: f32) -> &mut Self {
            self.u32(id).f32(x).f32(y)
        }

        /// A node on the outside.
        fn node(&mut self, x: i32, label: &str, mode: u32, kind: u32, id: u32, bridge: u32) -> &mut Self {
            self.u32(x as u32).u32(0).u32(0).u32(0).text(label).u32(mode).u32(kind).text("").u32(0);
            self.u32(id).u32(bridge).u32(0)
        }
    }

    /// The parts of the pulse below as a group writes them: their kinds
    /// between them the first time, and without the second.
    fn parts(with_kinds: bool) -> Vec<u8> {
        let mut w = Writer::default();
        let kind = |w: &mut Writer, kind: u32| {
            if with_kinds {
                w.u32(kind);
            }
        };
        if with_kinds {
            w.u32(4);
        }
        // A pulse on the falling edge, a threshold, a dropdown, a script.
        kind(&mut w, 48);
        w.part(7, 1.25, 0.0).wired(1, 1).bytes(&[0]).u32(0).bytes(&[1]);
        kind(&mut w, 12);
        w.part(9, -0.5, 2.0).wired(0, 4).bytes(&[0]).number("-100", -100.0).number("0.45", 0.45);
        kind(&mut w, 20);
        w.part(10, 0.0, 0.0).f32(2.0).text("Units <m>").bytes(&2u16.to_le_bytes());
        w.text("label").number("1", 1.0).text("Knots").number("1.94384", 1.943_84).f32(1.943_84).u32(1);
        kind(&mut w, 56);
        w.part(11, 0.0, -1.0).wired(3, 132).wired(0, 0).bytes(&[0; 132]).text("function onTick()\n\toutput.setBool(1, \"a\" < 'b')\nend");
        if with_kinds {
            w.u32(3);
        }
        // Its connections: on/off in, on/off out, composite in.
        kind(&mut w, 0);
        w.part(1, 0.0, 0.0).wired(0, 1).bytes(&[0]);
        kind(&mut w, 1);
        w.part(8, 2.5, 0.0).wired(7, 1).bytes(&[1]);
        kind(&mut w, 4);
        w.part(3, 0.0, 0.0).wired(0, 132).bytes(&[0; 132]);
        w.0
    }

    /// A microprocessor of 3 by 1 from its definition to its last byte:
    /// three nodes, the parts above.
    fn pulse(w: &mut Writer) {
        w.text("microprocessor").bytes(&[0]);
        w.text("Toggle \"to\" Push").text("").u32(3).u32(1).u32(12).u32(4).bytes(&[0]);
        w.u32(37449).bytes(&[0; 60]);
        w.bytes(&3u16.to_le_bytes());
        w.node(0, "Signal", 1, 0, 1, 1).node(1, "Pulse", 0, 0, 2, 8).node(2, "Data", 1, 5, 3, 3);
        // The group: no id, no place, nothing for the editor.
        w.u32(0).f32(0.0).f32(0.0).u32(0).text("").text("").bytes(&[0; 4]);
        w.bytes(&parts(true)).bytes(&[0, 0]).bytes(&parts(false));
        // Where it is, its name, its three slots (on/off in, on/off out,
        // composite in), those again as state, the count of its flicker.
        w.base([-2, 2, 0], UPRIGHT).text("ECU");
        w.u32(3).bytes(&[0; 5]).bytes(&[1, 0, 0, 0, 0]).bytes(&[0; 136]);
        w.bytes(&[0; 5 + 5 + 136]).u32(0);
    }

    const PULSE: &str = "<microprocessor_definition name='Toggle \"to\" Push' width=\"3\" length=\"1\" id_counter=\"12\" \
        id_counter_node=\"4\" sym0=\"37449\"><nodes>\
        <n id=\"1\" component_id=\"1\"><node label=\"Signal\" mode=\"1\"/></n>\
        <n id=\"2\" component_id=\"8\"><node label=\"Pulse\"><position x=\"1\"/></node></n>\
        <n id=\"3\" component_id=\"3\"><node label=\"Data\" mode=\"1\" type=\"5\"><position x=\"2\"/></node></n>\
        </nodes><group><data><inputs/><outputs/></data><components>\
        <c type=\"48\"><object id=\"7\" m=\"0\"><pos x=\"1.25\"/><in1 component_id=\"1\"/></object></c>\
        <c type=\"12\"><object id=\"9\"><pos x=\"-0.5\" y=\"2\"/><min text=\"-100\" value=\"-100\"/><max text=\"0.45\" value=\"0.45\"/></object></c>\
        <c type=\"20\"><object id=\"10\" name=\"Units &lt;m&gt;\" v=\"1.94384\" i=\"1\"><items><i><v text=\"1\" value=\"1\"/></i>\
        <i l=\"Knots\"><v text=\"1.94384\" value=\"1.94384\"/></i></items></object></c>\
        <c type=\"56\"><object id=\"11\" script='function onTick()\n\toutput.setBool(1, \"a\" &lt; &apos;b&apos;)\nend'>\
        <pos y=\"-1\"/><in1 component_id=\"3\"/></object></c>\
        </components><components_bridge>\
        <c><object id=\"1\"/></c>\
        <c type=\"1\"><object id=\"8\"><pos x=\"2.5\"/><in1 component_id=\"7\"/></object></c>\
        <c type=\"4\"><object id=\"3\"/></c>\
        </components_bridge><groups/></group></microprocessor_definition>";

    fn classes(name: &str) -> Option<u32> {
        Some(match name {
            "01_block" => 0,
            "microprocessor" => 37,
            _ => return None,
        })
    }

    /// A vehicle of a block, the microprocessor `chip` writes, and a block.
    fn vehicle(chip: impl Fn(&mut Writer)) -> Vec<u8> {
        let mut w = Writer::default();
        w.header(1).body(5, &IDENTITY, 3);
        w.component("01_block", 0, [0, 0, 0], UPRIGHT);
        chip(&mut w);
        w.component("01_block", 0, [1, 0, 0], UPRIGHT);
        w.bytes(&[0; 6]);
        w.end(&[], 9)
    }

    #[test]
    fn a_microprocessor_comes_out_with_what_it_is_made_of() {
        let t = to_xml(&vehicle(pulse), &mut classes).unwrap();
        let colours = "bc=\"FF7F27\" bc2=\"FF7F27\" bc3=\"FF7F27\" ac=\"FFFFFF\" sc=\"6\"";
        let expected = format!(
            "<c d=\"microprocessor\"><o r=\"{UPRIGHT}\" {colours} custom_name=\"ECU\">{PULSE}<vp x=\"-2\" y=\"2\"/>\
             <logic_slots><slot/><slot editor_connected=\"1\"/><slot/></logic_slots></o></c>"
        );
        let from = t.xml.find("<c d=\"microprocessor\"").unwrap();
        assert_eq!(&t.xml[from..from + expected.len()], expected);
        // Nothing of it was passed over, and the blocks around it are there.
        assert!(t.passed_over.is_empty(), "{:?}", t.passed_over);
        assert_eq!((t.components, t.xml.matches("<vp").count()), (3, 3));
        // And it is a microprocessor that runs.
        let plans = crate::blueprint::Blueprint::parse(&t.xml).unwrap().chips;
        assert_eq!(plans.len(), 1);
        let plan = &plans[0];
        assert_eq!((plan.body, plan.component, plan.width, plan.length, plan.nodes.len()), (0, 1, 3, 1, 3));
        assert_eq!((plan.root.components.len(), plan.root.bridges.len(), plan.doubt.as_deref()), (4, 3, None));
        assert_eq!(plan.root.components[2].property(), Some(("Units <m>", 1.943_84, "Knots", false)));
        let mut chip = crate::chip::Chip::new(plan);
        assert_eq!((chip.slot_counts(), chip.scripts().len()), ([2, 0, 1], 1));
        let (mut bools, mut numbers, mut composites) = (vec![false; 2], Vec::<f32>::new(), vec![crate::chip::Composite::default(); 1]);
        for _ in 0..60 {
            chip.tick(&mut bools, &mut numbers, &mut composites);
        }
    }

    /// The microprocessor above with one of its bytes changed or its end
    /// cut is one that cannot be read for certain.
    #[test]
    fn what_is_not_certain_is_passed_over_as_before() {
        let whole = vehicle(pulse);
        let read = to_xml(&whole, &mut classes).unwrap();
        let chip_at = whole.windows(14).position(|w| w == b"microprocessor").unwrap() + 15;
        let doubted = |change: &dyn Fn(&mut Vec<u8>)| {
            let mut data = whole.clone();
            change(&mut data);
            let t = to_xml(&data, &mut classes).unwrap();
            assert_eq!((t.components, t.passed_over.keys().map(String::as_str).collect::<Vec<_>>()), (3, vec!["microprocessor"]));
            assert!(!t.xml.contains("<microprocessor_definition"));
            // The rest of the vehicle is as it was.
            assert!(t.xml.ends_with(&read.xml[read.xml.find("</o></c><c d=\"01_block\"").unwrap()..]));
            t.passed_over["microprocessor"]
        };
        let find = |data: &[u8], what: &[u8]| data.windows(what.len()).position(|w| w == what).unwrap();
        // A part of a kind nobody knows (the pulse's 48 becomes 60).
        let kind_at = find(&whole, &[4, 0, 0, 0, 48, 0, 0, 0]) + 4;
        // All of it but what all components share (70 bytes here) is passed
        // over: to the block behind it, which with the end of the body and
        // of the vehicle is 11 + 70 + 6 + 7 bytes.
        assert_eq!(doubted(&|d| d[kind_at] = 60), (1, whole.len() - chip_at - 70 - (11 + 70 + 6 + 7)));
        // The second writing of a part is not the first: a value on a node
        // differs.
        let second = find(&whole, &parts(false));
        doubted(&|d| d[second + 12 + 9] = 1);
        // One slot more than the nodes make.
        let slots = find(&whole, b"\x03\0ECU") + 5;
        doubted(&|d| d[slots] = 4);
        // A switch that is neither on nor off.
        let disabled = find(&whole, &[7, 0, 0, 0, 0, 0, 0xA0, 0x3F, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]) + 20;
        doubted(&|d| d[disabled] = 2);
        // A byte gone from its end: what follows is not where it ends.
        let end = find(&whole[slots..], b"\x08\x0001_block") + slots;
        doubted(&|d| drop(d.remove(end - 1)));
        // On its own the reader says what was in the way.
        let mut cut = whole.clone();
        cut[kind_at] = 60;
        let reader = Reader { data: &cut, at: 0, class_of: &mut |n: &str| classes(n).map(crate::classes::Sort::class_only), patches: Vec::new() };
        assert_eq!(read_err(&reader, chip_at), "a part of type 60");
        cut[kind_at] = 48;
        cut[slots] = 2;
        let reader = Reader { data: &cut, at: 0, class_of: &mut |n: &str| classes(n).map(crate::classes::Sort::class_only), patches: Vec::new() };
        assert_eq!(read_err(&reader, chip_at), "it has 2 slots where its nodes make 3");
        let reader = Reader { data: &whole[..end - 20], at: 0, class_of: &mut |n: &str| classes(n).map(crate::classes::Sort::class_only), patches: Vec::new() };
        assert_eq!(read_err(&reader, chip_at), "the vehicle ends inside it");
    }

    fn read_err(reader: &Reader, at: usize) -> String {
        read(reader, at).err().expect("not read")
    }

    /// Nodes off the microprocessor, or on top of each other, make no slot.
    #[test]
    fn slots_are_made_by_the_nodes_that_count() {
        let chip = |nodes: &[(i32, u32, u32)], slots: &[u8]| {
            let (nodes, slots) = (nodes.to_vec(), slots.to_vec());
            vehicle(move |w: &mut Writer| {
                w.text("microprocessor").bytes(&[0]).text("").text("").u32(2).u32(1).u32(0).u32(0).bytes(&[0; 65]);
                w.bytes(&(nodes.len() as u16).to_le_bytes());
                for (x, mode, kind) in &nodes {
                    w.node(*x, "", *mode, *kind, 0, 0);
                }
                w.bytes(&[0; 12 + 12 + 8 + 2]);
                w.base([0, 1, 0], UPRIGHT).text("").bytes(&slots);
            })
        };
        let slots = |nodes: &[(i32, u32, u32)], bytes: &[u8]| {
            let t = to_xml(&chip(nodes, bytes), &mut classes).unwrap();
            t.passed_over.is_empty().then(|| t.xml.matches("<slot").count())
        };
        // A number in and an on/off out: 8 + 5 bytes, again as state, the
        // counter.
        let two: Vec<u8> = [&[2u8, 0, 0, 0][..], &[0; 13 + 13 + 4]].concat();
        assert_eq!(slots(&[(0, 1, 1), (1, 0, 0)], &two), Some(2));
        // Video and audio have a slot and no state.
        let four: Vec<u8> = [&[4u8, 0, 0, 0][..], &[0; 13 + 8 + 13 + 4]].concat();
        assert_eq!(slots(&[(0, 1, 1), (1, 0, 0), (0, 0, 6), (1, 1, 7)], &four), Some(4));
        // One beside the microprocessor, one that is neither in nor out,
        // one of a kind that has no slot: none.
        assert_eq!(slots(&[(0, 1, 1), (1, 0, 0), (2, 1, 0), (1, 2, 5), (0, 1, 3)], &two), Some(2));
        // An on/off and a number at one place: neither.
        let none: Vec<u8> = vec![0; 4 + 4];
        assert_eq!(slots(&[(0, 1, 1), (0, 0, 0)], &none), Some(0));
        assert_eq!(slots(&[(0, 1, 1), (0, 0, 0)], &two), None);
        // A number and a composite at one place: both.
        let both: Vec<u8> = [&[2u8, 0, 0, 0][..], &[0; 144 + 144 + 4]].concat();
        assert_eq!(slots(&[(1, 1, 1), (1, 1, 5)], &both), Some(2));
        // More nodes than a microprocessor has room for: not read.
        let many = vec![(5, 1, 0); 1025];
        assert_eq!(slots(&many[..1024], &none), Some(0));
        assert_eq!(slots(&many, &none), None);
    }

    /// A part with everything at nothing, as the table has it.
    fn blank(items: &[Item], channel: i32, count: u32) -> Vec<u8> {
        let mut bytes = vec![0; 12];
        let input = |kind: Kind| 9 + kind.size();
        for item in items {
            let size = match *item {
                Item::In(_, kind) => input(kind),
                Item::Out(kind) => kind.size(),
                Item::State(n) => n,
                Item::Number(_) => 6,
                Item::Text(..) | Item::Items => 2,
                Item::Float(..) | Item::Word(..) => 4,
                Item::Switch(_) => 1,
                Item::Channel(_) => {
                    bytes.extend(channel.to_le_bytes());
                    0
                }
                Item::Count => {
                    bytes.extend(count.to_le_bytes());
                    0
                }
                Item::Told(_) => usize::from(channel < 0) * input(F),
                Item::Inputs(kind) => count.min(32) as usize * input(kind),
            };
            bytes.resize(bytes.len() + size, 0);
        }
        bytes
    }

    /// Every kind of part and of connection: what the table here says it
    /// writes as state is what the simulation (`chip::plan`) has as its
    /// state, and its text form is read back as a part of that kind with
    /// those inputs.
    #[test]
    fn every_kind_of_part_has_the_state_the_simulation_knows() {
        let size = |value: Value| match value {
            Value::Bool => 1,
            Value::Composite => 132,
            Value::Video | Value::Audio => 0,
            Value::Number | Value::Word => 4,
        };
        for (is_bridge, kinds) in [(false, 60), (true, 10)] {
            for kind in 0..kinds {
                for (channel, count) in [(0, 0), (-1, 3), (7, 40)] {
                    let table = items(kind, is_bridge).unwrap();
                    let bytes = blank(table, channel, count);
                    let mut r = Cursor { data: &bytes, at: 0 };
                    let mut x = String::from("<microprocessor_definition><group><components>");
                    if is_bridge {
                        x += "</components><components_bridge>";
                    }
                    part(&mut r, &mut x, kind, is_bridge).unwrap_or_else(|e| panic!("type {kind}: {e}"));
                    assert_eq!(r.at, bytes.len(), "type {kind}");
                    x += if is_bridge { "</components_bridge></group></microprocessor_definition>" } else { "</components></group></microprocessor_definition>" };
                    let plan = chips_in(&x).unwrap().remove(0);
                    let read = plan.root.parts()[0];
                    assert_eq!((read.kind, read.is_bridge), (kind, is_bridge), "{x}");
                    let fields = read.fields().unwrap();
                    // In the table: the values on the nodes and what is
                    // state only; the register's `memory` is the one
                    // setting that is state too.
                    let ours: usize = table
                        .iter()
                        .map(|item| match *item {
                            Item::In(_, kind) | Item::Out(kind) => kind.size(),
                            Item::State(n) => n,
                            Item::Float("memory", _) => 4,
                            Item::Told(_) => usize::from(channel < 0) * 4,
                            Item::Inputs(kind) => count.min(32) as usize * kind.size(),
                            _ => 0,
                        })
                        .sum();
                    assert_eq!(ours, fields.iter().map(|f| size(f.value)).sum::<usize>(), "type {kind} with {channel} and {count}");
                    let inputs = table
                        .iter()
                        .map(|item| match *item {
                            Item::In(..) => 1,
                            Item::Told(_) => usize::from(channel < 0),
                            Item::Inputs(_) => count.min(32) as usize,
                            _ => 0,
                        })
                        .sum::<usize>();
                    assert_eq!(inputs, read.inputs.len(), "type {kind} with {channel} and {count}");
                }
            }
        }
        assert!(items(60, false).is_none() && items(10, true).is_none());
    }

    /// Where the vehicles real clients sent are, and the game's definitions
    /// to read them with: `SW_DUMP_DIR` and `SW_GAME_ROM`, as for the tests
    /// of the whole vehicle. `None` when they are not both set.
    fn recorded() -> Option<(std::path::PathBuf, std::path::PathBuf)> {
        let (Ok(dump), Ok(rom)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM")) else {
            eprintln!("SW_DUMP_DIR and SW_GAME_ROM are not both set: nothing checked");
            return None;
        };
        Some((dump.into(), rom.into()))
    }

    /// The starter boat as a client sent it (`spawn-1.bin`) against the
    /// game's file of it: its four microprocessors are all read, each is
    /// made of what the file says, and each is written as the file writes
    /// it, to the letter.
    #[test]
    fn the_starter_boats_microprocessors_are_those_of_its_file() {
        let Some((dump, rom)) = recorded() else { return };
        let mut catalog = crate::definition::Catalog::new(rom.join("data/definitions"));
        let sent = std::fs::read(dump.join("spawn-1.bin")).unwrap();
        let t = to_xml(&sent, &mut |name| catalog.get(name).ok().map(|d| d.class)).unwrap();
        let file = rom.join("data/preset_vehicles_advanced/starter_boat.xml");
        let text = String::from_utf8_lossy(&std::fs::read(file).unwrap()).into_owned();
        let (ours, theirs) = (crate::blueprint::Blueprint::parse(&t.xml).unwrap(), crate::blueprint::Blueprint::parse(&text).unwrap());
        assert_eq!((ours.chips.len(), t.passed_over.get("microprocessor")), (4, None));
        assert_eq!(ours.chips, theirs.chips);
        // Their sizes, which say what room they take in the vehicle.
        let sizes = |plan: &crate::blueprint::Blueprint| -> Vec<Option<[u32; 2]>> {
            plan.bodies.iter().flat_map(|b| b.components.iter().map(|c| c.chip)).filter(Option::is_some).collect()
        };
        assert_eq!(sizes(&ours), sizes(&theirs));
        let definitions = |text: &str| -> Vec<String> {
            let ends = |from: usize| from + text[from..].find("</microprocessor_definition>").expect("the end of a definition");
            text.match_indices("<microprocessor_definition").map(|(from, _)| text[from..ends(from)].to_owned()).collect()
        };
        assert_eq!(definitions(&t.xml), definitions(&text));
        // And each stands where the file has it: first in its component.
        assert_eq!(t.xml.matches("</microprocessor_definition><vp").count(), 4);
        let inside: usize = ours.chips.iter().map(|chip| chip.root.parts().len()).sum();
        eprintln!("boat's microprocessors: 4 read, {inside} part(s) and connection(s) inside them, written as the game's file writes them");
    }

    /// Every vehicle a real client sent (all `spawn-*.bin` under
    /// `SW_DUMP_DIR`): how many of its microprocessors are read and how
    /// many passed over; each that is read is one the simulation builds
    /// and runs for a second. Says, too, what is still passed over of the
    /// other classes.
    #[test]
    fn the_microprocessors_of_recorded_vehicles_are_read_and_run() {
        let Some((dump, rom)) = recorded() else { return };
        let mut catalog = crate::definition::Catalog::new(rom.join("data/definitions"));
        let (mut files, mut folders) = (Vec::new(), vec![dump.clone()]);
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
        let (mut all_read, mut all_skipped, mut all_parts, mut all_scripts) = (0, 0, 0, 0);
        let (mut kinds, mut bridges) = ([0usize; 60], [0usize; 10]);
        // By class: how many components were passed over, and of which
        // definitions.
        let mut left: std::collections::BTreeMap<u32, (usize, Vec<String>)> = Default::default();
        for file in &files {
            let sent = std::fs::read(file).unwrap();
            let t = to_xml(&sent, &mut |name| catalog.get(name).ok().map(|d| d.class)).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
            let mut skipped = 0;
            for (name, passed) in &t.passed_over {
                let class = catalog.get(name).unwrap().class;
                if class == crate::definition::CLASS_MICROPROCESSOR {
                    skipped += passed.0;
                }
                let entry = left.entry(class).or_default();
                entry.0 += passed.0;
                if !entry.1.contains(name) {
                    entry.1.push(name.clone());
                }
            }
            let plan = crate::blueprint::Blueprint::parse(&t.xml).unwrap();
            let (mut parts, mut scripts) = (0, 0);
            for chip in &plan.chips {
                assert_eq!(chip.doubt, None, "{}", file.display());
                chip.state().unwrap_or_else(|e| panic!("{}: {e}", file.display()));
                for part in chip.root.parts() {
                    match part.is_bridge {
                        true => bridges[part.kind as usize] += 1,
                        false => {
                            kinds[part.kind as usize] += 1;
                            parts += 1;
                            scripts += usize::from(part.kind == 56);
                        }
                    }
                }
                let mut built = crate::chip::Chip::new(chip);
                let [b, f, c] = built.slot_counts();
                let (mut bools, mut numbers, mut composites) = (vec![false; b], vec![0.0f32; f], vec![crate::chip::Composite::default(); c]);
                for _ in 0..60 {
                    built.tick(&mut bools, &mut numbers, &mut composites);
                }
            }
            let shown = file.strip_prefix(&dump).unwrap_or(file);
            eprintln!(
                "vehicle {}: {} microprocessor(s) read, with {parts} part(s) inside and {scripts} Lua block(s); {skipped} passed over",
                shown.display(),
                plan.chips.len()
            );
            all_read += plan.chips.len();
            all_skipped += skipped;
            all_parts += parts;
            all_scripts += scripts;
        }
        eprintln!(
            "vehicle microprocessors of {} vehicle(s): {all_read} read, with {all_parts} part(s) and {all_scripts} Lua block(s); {all_skipped} passed over",
            files.len()
        );
        // Which kinds of part there were, each with how many: "48x3".
        let seen = |counts: &[usize], first: usize| -> String {
            let there = counts.iter().enumerate().filter(|(_, n)| **n > 0);
            there.map(|(kind, n)| format!("{}x{n}", kind + first)).collect::<Vec<_>>().join(" ")
        };
        eprintln!("vehicle microprocessors, kinds of part: {}", seen(&kinds[..30], 0));
        eprintln!("vehicle microprocessors, kinds of part: {}", seen(&kinds[30..], 30));
        eprintln!("vehicle microprocessors, kinds of connection: {}", seen(&bridges, 0));
        let mut line = String::new();
        for (class, (count, names)) in &left {
            let entry = format!("class {class} x{count} ({}); ", names.join(", "));
            if line.len() + entry.len() > 250 && !line.is_empty() {
                eprintln!("vehicle passed over: {line}");
                line.clear();
            }
            line += &entry;
        }
        eprintln!("vehicle passed over: {}", if line.is_empty() { "nothing" } else { &line });
    }

    #[test]
    fn numbers_that_are_none_are_printed_as_the_game_prints_them() {
        assert_eq!(number(-0.25), "-0.25");
        assert_eq!(number(f32::INFINITY), "inf");
        assert_eq!(number(f32::NEG_INFINITY), "-inf");
        assert_eq!(number(f32::NAN), "nan");
        assert_eq!(number(-f32::NAN), "-nan(ind)");
    }

    /// A group inside the group is written whole where it stands and whole
    /// again as state, each time with its own parts twice.
    #[test]
    fn groups_inside_the_group_are_read() {
        // A group with one `not` and nothing else: its head, its part,
        // no connections, no groups, its part again.
        let not: Vec<u8> = [&[0u8; 12][..], &[0; 9 + 1 + 1]].concat();
        let mut inner = Writer::default();
        inner.u32(5).f32(1.0).f32(0.0).u32(0).text("In").text("").bytes(&[0; 4]);
        inner.u32(1).u32(0).bytes(&not).u32(0).bytes(&[0, 0]).bytes(&not);
        let inner = inner.0;
        let data = vehicle(|w: &mut Writer| {
            w.text("microprocessor").bytes(&[0]).text("").text("").u32(1).u32(1).u32(0).u32(0).bytes(&[0; 65]);
            w.bytes(&[0, 0]);
            w.bytes(&[0; 12 + 12 + 4 + 4]).bytes(&[1, 0]).bytes(&inner).bytes(&inner);
            w.base([0, 1, 0], UPRIGHT).text("").bytes(&[0; 8]);
        });
        let t = to_xml(&data, &mut classes).unwrap();
        assert!(t.passed_over.is_empty());
        assert!(t.xml.contains(
            "<microprocessor_definition width=\"1\" length=\"1\"><nodes/><group><data><inputs/><outputs/></data><components/>\
             <components_bridge/><groups><g id=\"5\"><pos x=\"1\"/><data name=\"In\"><inputs/><outputs/></data>\
             <components><c><object/></c></components><components_bridge/><groups/></g></groups></group></microprocessor_definition>"
        ));
        let plan = chips_in(&t.xml).unwrap().remove(0);
        assert_eq!((plan.root.groups.len(), plan.root.groups[0].components.len(), plan.doubt), (1, 1, None));
    }
}
