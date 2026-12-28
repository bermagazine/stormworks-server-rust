//! What each class of component writes of its own, after what all
//! components share.
//!
//! The layouts are in `classes.in`, a table made by
//! `tools/dev/gen_classes.py` from what a scanner took out of the
//! original's 60 serializers (`reference/notes/vehicle_binary_format.md`).
//! Most of that was never checked by eye, so nothing here is trusted
//! blindly: the reader of a vehicle ([`crate::binary`]) takes what this
//! module makes of a component only when it ends exactly where the next
//! component begins. Classes whose table is wrong, or stops short, fail
//! that test and their components keep being passed over.
//!
//! Some fields a component writes only as its definition says - a light
//! that can be turned, a logic gate of a given type, a sign that lights
//! up, the slot of a part of a modular engine - so those are read with
//! the definition at hand ([`Sort`]); without it a component of such a
//! class is not read.
//!
//! Against the starter boat a real client sent, the tables read whole:
//! seats, propellers, engines, pivots, buttons, searchlights, gyros,
//! connectors, rudders, indicators, handles, tanks, batteries, clutches,
//! heaters, antennas, rope hooks and the parts of modular engines.

use crate::hash::HashMap;
use std::fmt::Write;
use std::sync::OnceLock;

use crate::definition::ComponentDefinition;

/// What a component's own settings come to in the text form: attributes
/// for its `<o>` element and elements to go inside it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Settings {
    pub attributes: String,
    pub children: String,
    /// The fields of the component's state, as they came, one after the
    /// other in the class's order. With the component's damage in front
    /// this is what the component has in its vehicle's state.
    pub state: Vec<u8>,
    /// Where each field of the state begins in [`Settings::state`], by
    /// the table's name for it.
    pub state_fields: Vec<(&'static str, usize)>,
    /// The raw byte ranges from the binary component table, for fields
    /// that need to be updated when a vehicle is returned.
    pub(crate) raw_fields: Vec<RawField>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct RawField {
    pub name: String,
    pub at: usize,
    pub len: usize,
    pub state: bool,
}

/// What of a component's definition decides which fields its class
/// writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Sort {
    pub class: u32,
    /// Whether the rest is known: false when only the class is.
    pub known: bool,
    /// The definition's `flags`.
    pub flags: u64,
    pub logic_gate_type: u32,
    pub engine_module_type: u32,
    pub composite_type: u32,
    pub water_component_type: u32,
    pub electric_type: u32,
    pub steam_component_type: u32,
    pub nuclear_component_type: u32,
    /// Of a mod's part with a script, how many nodes it has of each kind,
    /// in the order of [`LUA_NODES`].
    pub lua_nodes: [u16; 9],
}

/// The class of the mods' parts with a script, which have a slot for every
/// node of their definition.
const LUA: u32 = 66;
/// Their slots in the order they are written (`sub_14029ED40`): which way
/// and of what kind the node is, for shafts, pipes and wires either way,
/// and the bytes of one.
const LUA_NODES: [(Option<bool>, u32, usize); 9] = [
    (Some(false), 0, 5),
    (Some(false), 1, 8),
    (Some(false), 5, 136),
    (Some(true), 0, 5),
    (Some(true), 1, 8),
    (Some(true), 5, 136),
    (None, 2, 24),
    (None, 3, 12),
    (None, 4, 16),
];

impl Sort {
    pub fn of(definition: &ComponentDefinition) -> Sort {
        Sort {
            class: definition.class,
            known: true,
            flags: definition.flags,
            logic_gate_type: definition.logic_gate_type,
            engine_module_type: definition.engine_module_type,
            composite_type: definition.composite_type,
            water_component_type: definition.water_component_type,
            electric_type: definition.drive.electric_type,
            steam_component_type: definition.steam_component_type,
            nuclear_component_type: definition.nuclear_component_type,
            lua_nodes: match definition.class {
                LUA => LUA_NODES.map(|(out, kind, _)| definition.nodes.iter().filter(|n| n.kind == kind && out.map_or(true, |o| o == n.is_output)).count() as u16),
                _ => [0; 9],
            },
        }
    }

    /// A component of which only the class is known.
    pub fn class_only(class: u32) -> Sort {
        Sort { class, ..Sort::default() }
    }
}

/// A test of a component's definition.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Cond {
    /// These bits of `flags` are set, or clear.
    Set(u64),
    Clear(u64),
    Gate(Vec<u32>),
    Engine(Vec<u32>),
    Panel(Vec<u32>),
}

impl Cond {
    fn parse(text: &str) -> Cond {
        let hex = |t: &str| u64::from_str_radix(t, 16).expect("a hexadecimal number");
        let list = |t: &str| t.split(',').map(|n| n.parse().expect("a number")).collect();
        match text.split_once('=') {
            Some(("gate", values)) => Cond::Gate(list(values)),
            Some(("engine", values)) => Cond::Engine(list(values)),
            Some(("panel", values)) => Cond::Panel(list(values)),
            _ => match (text.strip_prefix("!flags&"), text.strip_prefix("flags&")) {
                (Some(bits), _) => Cond::Clear(hex(bits)),
                (_, Some(bits)) => Cond::Set(hex(bits)),
                _ => panic!("classes.in: condition {text:?}"),
            },
        }
    }

    /// Whether a component of `sort` meets it; `None` when that is not
    /// known.
    fn holds(&self, sort: &Sort) -> Option<bool> {
        if !sort.known {
            return None;
        }
        Some(match self {
            Cond::Set(bits) => sort.flags & bits != 0,
            Cond::Clear(bits) => sort.flags & bits == 0,
            Cond::Gate(values) => values.contains(&sort.logic_gate_type),
            Cond::Engine(values) => values.contains(&sort.engine_module_type),
            Cond::Panel(values) => values.contains(&sort.composite_type),
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Slot {
    Bool,
    Float,
    Composite,
    Audio,
    Video,
    Unknown,
}

impl Slot {
    fn parse(text: &str) -> Slot {
        match text {
            "bool" => Slot::Bool,
            "f32" => Slot::Float,
            "composite" => Slot::Composite,
            "audio" => Slot::Audio,
            "video" => Slot::Video,
            _ => Slot::Unknown,
        }
    }

    /// Bytes of a slot: whether it is connected in the editor, then its
    /// value - a byte, a number, 32 switches and 32 numbers, or nothing.
    fn size(self) -> Option<usize> {
        Some(match self {
            Slot::Bool => 5,
            Slot::Float => 8,
            Slot::Composite => 4 + 4 + 32 * 4,
            Slot::Audio | Slot::Video => 4,
            Slot::Unknown => return None,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    F32,
    Bool,
    U32,
    I32,
    U8,
    U16,
    U64,
    Str,
    /// A text and the number it stands for.
    Display,
    /// So many numbers: `vec2f`, `vec3f`, `vec4f`.
    Floats(usize),
    Vec3i,
    Rgba,
    /// So many colours, four bytes each; in the text form a list.
    Colours(usize),
    /// So many pairs of colours; in the text form two lists, of the
    /// first and of the second of each pair.
    ColourPairs(usize),
    /// A count in two bytes and so many colours; in the text form an
    /// element with one element for each.
    ColourList,
    Raw(usize),
    /// Where the fields of a child element begin and end.
    Open,
    Close,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Place {
    Attribute,
    Child,
    Nowhere,
}

#[derive(Debug, Clone)]
struct Field {
    /// 1: part of the definition; 4: of the state.
    flags: u8,
    kind: Kind,
    place: Place,
    name: String,
    /// Written only by components whose definition meets this.
    cond: Option<Cond>,
    /// What the text form leaves out, as the table has it.
    default: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Base {
    Plain,
    Named,
    Extended,
    Own,
}

#[derive(Debug, Clone)]
struct Class {
    base: Base,
    slots: Vec<Slot>,
    /// For a class whose slots depend on the definition: which entries
    /// of `slots` a component has, by the first condition it meets, and
    /// none if it meets none.
    variants: Vec<(Cond, Vec<usize>)>,
    fields: Vec<Field>,
    /// The table ends before the class does.
    stops: bool,
    /// The fields of the state in order; `None` when one of them has no
    /// size of its own or the table stops.
    state: Option<Vec<(StateField, Option<Cond>)>>,
}

/// What a field of a component's state is, which says how many bytes it
/// has (`reference/notes/vehicle_state_layout.md`, 1.2). A slot begins
/// with four bytes that say whether it is connected in the editor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StateKind {
    Bool,
    F32,
    U32,
    I32,
    /// Two numbers.
    Vec2,
    /// Three numbers, and four.
    Vec3,
    Vec4,
    /// Four bytes: red, green, blue, alpha.
    Rgba,
    /// Connected, then a byte.
    SlotBool,
    /// Connected, then a number.
    SlotFloat,
    /// Connected, then 32 switches in four bytes and 32 numbers.
    SlotComposite,
    /// Connected and nothing else: audio, video, rope.
    SlotSignal,
    /// Connected, demand, flow.
    Fluid,
    /// Connected, emp, charge, capacity.
    Electric,
    /// Connected, mass, demand, flow, factor, ratio.
    Torque,
    /// Total, temperature, radiation and thirteen fluids.
    Volume,
    /// The value of a composite without a slot around it: 32 switches
    /// and 32 numbers.
    Composite,
    Raw(usize),
}

impl StateKind {
    pub fn size(self) -> usize {
        match self {
            StateKind::Bool => 1,
            StateKind::F32 | StateKind::U32 | StateKind::I32 | StateKind::Rgba | StateKind::SlotSignal => 4,
            StateKind::Vec2 | StateKind::SlotFloat => 8,
            StateKind::SlotBool => 5,
            StateKind::Vec3 => 12,
            StateKind::SlotComposite => 136,
            StateKind::Fluid => 12,
            StateKind::Electric | StateKind::Vec4 => 16,
            StateKind::Torque => 24,
            StateKind::Volume => 64,
            StateKind::Composite => 132,
            StateKind::Raw(n) => n,
        }
    }

    fn parse(word: &str) -> Option<StateKind> {
        Some(match word {
            "bool" => StateKind::Bool,
            "f32" => StateKind::F32,
            "u32" | "enum" => StateKind::U32,
            "i32" => StateKind::I32,
            "vec2f" => StateKind::Vec2,
            "vec3f" => StateKind::Vec3,
            "vec4f" => StateKind::Vec4,
            "rgba" => StateKind::Rgba,
            "slot_bool" => StateKind::SlotBool,
            "slot_f32" => StateKind::SlotFloat,
            "slot_composite" => StateKind::SlotComposite,
            "slot_audio" | "slot_video" | "raw4" => StateKind::SlotSignal,
            "raw12" => StateKind::Fluid,
            "raw16" => StateKind::Electric,
            "raw24" => StateKind::Torque,
            "raw64" => StateKind::Volume,
            // Three f64 (a place), and a matrix of 16 f64.
            "vec3d" => StateKind::Raw(24),
            "mat4d" => StateKind::Raw(128),
            raw => StateKind::Raw(raw.strip_prefix("raw")?.parse().ok()?),
        })
    }
}

/// One field of a class's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StateField {
    pub name: &'static str,
    pub kind: StateKind,
    /// For a slot: which entry of the class's list of slots it is, where
    /// that is known.
    pub slot: Option<usize>,
}

fn table() -> &'static HashMap<u32, Class> {
    static TABLE: OnceLock<HashMap<u32, Class>> = OnceLock::new();
    TABLE.get_or_init(|| {
        let mut classes: HashMap<u32, Class> = HashMap::default();
        let mut current = None;
        // The conditions of the child elements the fields being read are in.
        let mut blocks: Vec<Option<Cond>> = Vec::new();
        for line in include_str!("classes.in").lines() {
            let words: Vec<&str> = line.split_whitespace().collect();
            match words[..] {
                [] => {}
                [first, ..] if first.starts_with('#') => {}
                ["class", id, _name, base, ref rest @ ..] => {
                    let id: u32 = id.parse().expect("a class id");
                    let base = match base {
                        "P" => Base::Plain,
                        "N" => Base::Named,
                        "E" => Base::Extended,
                        _ => Base::Own,
                    };
                    let slots = match rest {
                        [list] if *list != "-" => list.split(',').map(Slot::parse).collect(),
                        _ => Vec::new(),
                    };
                    let state = Some(Vec::new());
                    classes.insert(id, Class { base, slots, variants: Vec::new(), fields: Vec::new(), stops: false, state });
                    current = Some(id);
                }
                ["stop"] => {
                    let class = classes.get_mut(&current.expect("a class before its fields")).expect("the class");
                    class.stops = true;
                    class.state = None;
                }
                ["slots", cond, entries] => {
                    let class = classes.get_mut(&current.expect("a class before its fields")).expect("the class");
                    let cond = Cond::parse(cond.strip_prefix('?').expect("a condition"));
                    let entries: Vec<usize> = entries.split(',').map(|n| n.parse().expect("an entry")).collect();
                    assert!(entries.iter().all(|e| *e < class.slots.len()), "classes.in: {line:?}");
                    class.variants.push((cond, entries));
                }
                [flags, word, place, name, ref rest @ ..] => {
                    let class = classes.get_mut(&current.expect("a class before its fields")).expect("the class");
                    let (mut slot, mut cond, mut default) = (None, None, None);
                    for extra in rest {
                        match extra.split_at(1) {
                            ("@", at) => slot = Some(at.parse().expect("a place")),
                            ("?", test) => cond = Some(Cond::parse(test)),
                            ("=", value) => default = Some(value.to_owned()),
                            _ => panic!("classes.in: {line:?}"),
                        }
                    }
                    // A field inside a child element is written as that is.
                    match word {
                        "open" => blocks.push(cond.clone()),
                        "close" => drop(blocks.pop().expect("an element that was opened")),
                        _ => {}
                    }
                    if flags == "4" {
                        let cond = cond.clone().or_else(|| blocks.iter().rev().flatten().next().cloned());
                        match StateKind::parse(word) {
                            Some(kind) => class.state.iter_mut().for_each(|s| s.push((StateField { name, kind, slot }, cond.clone()))),
                            None => class.state = None,
                        }
                    }
                    let kind = match word {
                        "f32" => Kind::F32,
                        "bool" => Kind::Bool,
                        "u32" | "enum" => Kind::U32,
                        "i32" => Kind::I32,
                        "u8" => Kind::U8,
                        "u16" => Kind::U16,
                        "u64" => Kind::U64,
                        "str" => Kind::Str,
                        "display" => Kind::Display,
                        "vec2f" => Kind::Floats(2),
                        "vec3f" => Kind::Floats(3),
                        "vec4f" => Kind::Floats(4),
                        "vec3i" => Kind::Vec3i,
                        "rgba" => Kind::Rgba,
                        "mat4f" => Kind::Raw(64),
                        "mat4d" => Kind::Raw(128),
                        "vec3d" => Kind::Raw(24),
                        "mat3i" => Kind::Raw(36),
                        "slot_bool" => Kind::Raw(5),
                        "slot_f32" => Kind::Raw(8),
                        "slot_composite" => Kind::Raw(136),
                        "slot_audio" | "slot_video" => Kind::Raw(4),
                        "colourlist" => Kind::ColourList,
                        "open" => Kind::Open,
                        "close" => Kind::Close,
                        list if list.starts_with("colourpairs") => Kind::ColourPairs(list[11..].parse().expect("a count")),
                        list if list.starts_with("colours") => Kind::Colours(list[7..].parse().expect("a count")),
                        raw => Kind::Raw(raw.strip_prefix("raw").and_then(|n| n.parse().ok()).expect("a field kind")),
                    };
                    let place = match place {
                        "a" => Place::Attribute,
                        "c" => Place::Child,
                        _ => Place::Nowhere,
                    };
                    class.fields.push(Field { flags: flags.parse().expect("flags"), kind, place, name: name.to_owned(), cond, default });
                }
                _ => panic!("classes.in: {line:?}"),
            }
        }
        classes
    })
}

/// Whether a class has anything of its own to read, as far as the tables
/// go. Plain and named classes are read by [`crate::binary`] itself.
pub fn has_table(class: u32) -> bool {
    table().get(&class).is_some_and(|c| c.base == Base::Extended && !c.stops)
}

/// The fields a component of `class` has in its vehicle's state after
/// its damage, as the table has them: every field the class's code can
/// write, of which a component writes those its definition asks for
/// ([`state_fields_as`] says which; [`crate::state`] knows it too).
/// `None` for a class without a table that can be followed.
pub fn state_fields(class: u32) -> Option<Vec<StateField>> {
    Some(table().get(&class)?.state.as_ref()?.iter().map(|(field, _)| *field).collect())
}

/// The fields of the state that a component of `sort` writes; `None`
/// also where that depends on a definition that is not known.
pub fn state_fields_as(sort: &Sort) -> Option<Vec<StateField>> {
    let mut fields = Vec::new();
    for (field, cond) in table().get(&sort.class)?.state.as_ref()? {
        if cond.as_ref().map_or(Some(true), |cond| cond.holds(sort))? {
            fields.push(*field);
        }
    }
    Some(fields)
}

/// Which entries of the class's list of slots a component of `sort`
/// with `count` slots has, in order. For most classes the list is the
/// class's, and one that is shorter than the table's keeps first what is
/// known: the entries of unknown kind go first, then the last. Where the
/// list depends on the definition, the definition says.
pub fn slots_kept_as(sort: &Sort, count: usize) -> Option<Vec<usize>> {
    entries(table().get(&sort.class)?, sort, count)
}

fn entries(class: &Class, sort: &Sort, count: usize) -> Option<Vec<usize>> {
    if !class.variants.is_empty() {
        let mut kept = Vec::new();
        for (cond, entries) in &class.variants {
            if cond.holds(sort)? {
                kept = entries.clone();
                break;
            }
        }
        return (kept.len() == count).then_some(kept);
    }
    let mut kept: Vec<usize> = (0..class.slots.len()).collect();
    while kept.len() > count {
        match kept.iter().position(|i| class.slots[*i] == Slot::Unknown) {
            Some(unknown) => kept.remove(unknown),
            None => kept.pop()?,
        };
    }
    (kept.len() == count).then_some(kept)
}

/// [`read_as`] for a mod's part with a script: its name and the slots of
/// its nodes, then its state - every slot once more, four volumes, and the
/// three lists the script keeps -, which is left.
fn read_lua(sort: &Sort, data: &[u8], at: usize) -> Option<(usize, Settings)> {
    if !sort.known {
        return None;
    }
    let mut r = Cursor { data, at };
    let mut out = Settings::default();
    let name = r.text()?;
    if !name.is_empty() {
        let _ = write!(out.attributes, " custom_name=\"{}\"", escape(name));
    }
    if r.u32()? != sort.lua_nodes[..6].iter().map(|n| u32::from(*n)).sum::<u32>() {
        return None;
    }
    out.children += "<logic_slots>";
    for ((_, _, size), count) in LUA_NODES.iter().zip(sort.lua_nodes).take(6) {
        for _ in 0..count {
            match i32::from_le_bytes(r.take(*size)?[..4].try_into().ok()?) {
                0 => out.children += "<slot/>",
                n => {
                    let _ = write!(out.children, "<slot editor_connected=\"{n}\"/>");
                }
            }
        }
    }
    out.children += "</logic_slots>";
    for ((_, _, size), count) in LUA_NODES.iter().zip(sort.lua_nodes) {
        r.take(size * usize::from(count))?;
    }
    r.take(4 * 64)?;
    fn text(r: &mut Cursor<'_>) -> Option<()> {
        let len = u16::from_le_bytes(r.take(2)?.try_into().ok()?);
        r.take(usize::from(len)).map(|_| ())
    }
    for value in [Some(1), Some(4), None] {
        let count = u16::from_le_bytes(r.take(2)?.try_into().ok()?);
        for _ in 0..count {
            text(&mut r)?;
            match value {
                Some(bytes) => {
                    r.take(bytes)?;
                }
                None => text(&mut r)?,
            }
        }
    }
    Some((r.at, out))
}

/// Reads what a component of `sort` has after its damage, from `at`.
/// Returns where it ends and what it comes to in the text form; `None`
/// when the class has no table that can be followed, when what the
/// component writes depends on a definition that is not known, or when
/// the data ends first. Whether the end is right is for the caller to
/// check.
pub fn read_as(sort: &Sort, data: &[u8], at: usize) -> Option<(usize, Settings)> {
    if sort.class == LUA {
        return read_lua(sort, data, at);
    }
    let class = table().get(&sort.class).filter(|c| c.base == Base::Extended && !c.stops)?;
    let mut r = Cursor { data, at };
    let mut out = Settings::default();
    let name = r.text()?;
    if !name.is_empty() {
        let _ = write!(out.attributes, " custom_name=\"{}\"", escape(name));
    }
    // The slots: as many as the component says, of the kinds of the
    // entries of the class's list it has.
    let count = r.u32()? as usize;
    let mut list = String::new();
    for entry in entries(class, sort, count)? {
        let bytes = r.take(class.slots[entry].size()?)?;
        let connected = i32::from_le_bytes(bytes[..4].try_into().expect("4 bytes"));
        match connected {
            0 => list += "<slot/>",
            n => {
                let _ = write!(list, "<slot editor_connected=\"{n}\"/>");
            }
        }
    }
    let _ = match list.is_empty() {
        true => write!(out.children, "<logic_slots/>"),
        false => write!(out.children, "<logic_slots>{list}</logic_slots>"),
    };
    // The child elements being filled: name, attributes, children.
    let mut open: Vec<(&str, String, String)> = Vec::new();
    let mut fields = class.fields.iter();
    while let Some(field) = fields.next() {
        if !field.cond.as_ref().map_or(Some(true), |cond| cond.holds(sort))? {
            // Not written: a child element, with all that is in it.
            if field.kind == Kind::Open {
                let mut depth = 1;
                while depth > 0 {
                    match fields.next()?.kind {
                        Kind::Open => depth += 1,
                        Kind::Close => depth -= 1,
                        _ => {}
                    }
                }
            }
            continue;
        }
        let name = field.name.as_str();
        match field.kind {
            Kind::Open => {
                open.push((name, String::new(), String::new()));
                continue;
            }
            Kind::Close => {
                let (name, attributes, children) = open.pop()?;
                let element = element(name, &attributes, &children);
                match open.last_mut() {
                    Some((_, _, outer)) => *outer += &element,
                    None => out.children += &element,
                }
                continue;
            }
            _ => {}
        }
        // What is of the state is read and left: the text form a client is
        // given says what a vehicle is, not how it is.
        let keep = field.flags != 4;
        let from = r.at;
        let default = field.default.as_deref();
        let number = |value: &str| default.is_some_and(|d| d.parse::<i128>().ok() == value.parse::<i128>().ok());
        let (attributes, child): (String, String) = match field.kind {
            Kind::F32 => {
                let v = r.f32()?;
                let same = default.and_then(|d| d.parse::<f32>().ok()).is_some_and(|d| d == v);
                (attribute(name, &float(v), same), String::new())
            }
            Kind::Bool => {
                let v = r.take(1)?[0] == 1;
                let same = default.is_some_and(|d| (d == "1") == v);
                (attribute(name, if v { "true" } else { "false" }, same), String::new())
            }
            Kind::U32 | Kind::I32 | Kind::U8 | Kind::U16 | Kind::U64 => {
                let text = match field.kind {
                    Kind::U32 => r.u32()?.to_string(),
                    Kind::I32 => (r.u32()? as i32).to_string(),
                    Kind::U8 => r.take(1)?[0].to_string(),
                    Kind::U16 => u16::from_le_bytes(r.take(2)?.try_into().ok()?).to_string(),
                    _ => u64::from_le_bytes(r.take(8)?.try_into().ok()?).to_string(),
                };
                (attribute(name, &text, number(&text)), String::new())
            }
            Kind::Str => {
                let text = r.text()?;
                (attribute(name, &escape(text), default == Some(text)), String::new())
            }
            Kind::Display => {
                // The text when there is one, the number when it is not
                // 0, and nothing at all when neither is there.
                let (text, value) = (r.text()?, r.f32()?);
                let mut attributes = attribute("text", &escape(text), text.is_empty());
                attributes += &attribute("value", &float(value), value == 0.0);
                (String::new(), element(name, &attributes, ""))
            }
            Kind::Floats(n) => {
                let mut values = Vec::with_capacity(n);
                for _ in 0..n {
                    values.push(r.f32()?);
                }
                let defaults: Option<Vec<f32>> = default.map(|d| d.split(',').map(|v| v.parse().expect("a number")).collect());
                (String::new(), vector(name, AXES, &values, defaults.as_deref(), |v| float(*v)))
            }
            Kind::Vec3i => {
                let values = [r.u32()? as i32, r.u32()? as i32, r.u32()? as i32];
                let defaults: Option<Vec<i32>> = default.map(|d| d.split(',').map(|v| v.parse().expect("a number")).collect());
                (String::new(), vector(name, AXES, &values, defaults.as_deref(), i32::to_string))
            }
            Kind::Rgba => {
                let c = r.take(4)?;
                let defaults = default.map(|d| u32::from_str_radix(d, 16).expect("a colour").to_be_bytes());
                (String::new(), rgba(name, c, defaults.as_ref().map(|d| &d[..])))
            }
            Kind::Colours(n) => (attribute(name, &cells(r.take(n * 4)?.chunks(4)), false), String::new()),
            Kind::ColourPairs(n) => {
                let bytes = r.take(n * 8)?;
                let (first, second) = name.split_once('+').expect("two names");
                let mut attributes = attribute(first, &cells(bytes.chunks(8).map(|c| &c[..4])), false);
                attributes += &attribute(second, &cells(bytes.chunks(8).map(|c| &c[4..])), false);
                (attributes, String::new())
            }
            Kind::ColourList => {
                let count = u16::from_le_bytes(r.take(2)?.try_into().ok()?) as usize;
                if count > 0x8000 {
                    return None;
                }
                let (list, item) = name.split_once('/').expect("a list and its items");
                let mut items = String::new();
                for colour in r.take(count * 4)?.chunks(4) {
                    items += &element(item, "", &rgba("value", colour, Some(&[255; 4])));
                    if colour == [255; 4] {
                        // An item is written whether it has anything or not.
                        let _ = write!(items, "<{item}/>");
                    }
                }
                let size = attribute("size", &count.to_string(), count == 0);
                (String::new(), if items.is_empty() { format!("<{list}{size}/>") } else { format!("<{list}{size}>{items}</{list}>") })
            }
            Kind::Raw(n) => {
                r.take(n)?;
                (String::new(), String::new())
            }
            Kind::Open | Kind::Close => unreachable!(),
        };
        if !keep {
            out.raw_fields.push(RawField { name: name.to_owned(), at: from, len: r.at - from, state: true });
            out.state_fields.push((name, out.state.len()));
            out.state.extend(&data[from..r.at]);
            continue;
        }
        out.raw_fields.push(RawField { name: name.to_owned(), at: from, len: r.at - from, state: false });
        let (target_attributes, target_children) = match open.last_mut() {
            Some((_, attributes, children)) => (attributes, children),
            None => (&mut out.attributes, &mut out.children),
        };
        match field.place {
            Place::Attribute => *target_attributes += &attributes,
            Place::Child => *target_children += &child,
            Place::Nowhere => {}
        }
    }
    if !open.is_empty() {
        return None;
    }
    Some((r.at, out))
}

/// Reads what a component of `class` has after its damage, knowing no
/// more of it than its class ([`read_as`]).
pub fn read(class: u32, data: &[u8], at: usize) -> Option<(usize, Settings)> {
    read_as(&Sort::class_only(class), data, at)
}

/// ` name="value"`, or nothing when the value is the default.
fn attribute(name: &str, value: &str, is_default: bool) -> String {
    if is_default {
        return String::new();
    }
    format!(" {name}=\"{value}\"")
}

/// `<name attributes>children</name>`, `<name attributes/>`, or nothing
/// for an element that would have neither: the original drops those.
fn element(name: &str, attributes: &str, children: &str) -> String {
    match (attributes.is_empty(), children.is_empty()) {
        (true, true) => String::new(),
        (_, true) => format!("<{name}{attributes}/>"),
        _ => format!("<{name}{attributes}>{children}</{name}>"),
    }
}

/// An element of numbers `x`, `y`, `z`, `w`: nothing when all are their
/// defaults, else those that are not. Without defaults, all of them.
fn vector<T: PartialEq>(name: &str, axes: [&str; 4], values: &[T], defaults: Option<&[T]>, show: impl Fn(&T) -> String) -> String {
    if defaults.is_some_and(|d| d == values) {
        return String::new();
    }
    let mut attributes = String::new();
    for (index, (axis, v)) in axes.iter().zip(values).enumerate() {
        attributes += &attribute(axis, &show(v), defaults.is_some_and(|d| d[index] == *v));
    }
    format!("<{name}{attributes}/>")
}

const AXES: [&str; 4] = ["x", "y", "z", "w"];

/// An element of a colour's `r`, `g`, `b`, `a`, as [`vector`].
fn rgba(name: &str, colour: &[u8], defaults: Option<&[u8]>) -> String {
    vector(name, ["r", "g", "b", "a"], colour, defaults, u8::to_string)
}

/// A list of colours as the text form has it (`sub_140310D00`): each the
/// hexadecimal number of its four bytes without leading zeros, `xFF` for
/// white, less its last two digits - the alpha - unless it has but one.
fn cells<'a>(colours: impl Iterator<Item = &'a [u8]>) -> String {
    let cell = |c: &[u8]| {
        let mut text = format!("{:X}", u32::from_be_bytes(c.try_into().expect("4 bytes")));
        if text == "FFFFFFFF" {
            text = "xFF".to_owned();
        }
        let keep = if text.len() == 1 { 1 } else { text.len() - 2 };
        text.truncate(keep);
        text
    };
    colours.map(cell).collect::<Vec<String>>().join(",")
}

struct Cursor<'a> {
    data: &'a [u8],
    at: usize,
}

impl<'a> Cursor<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let bytes = self.data.get(self.at..)?.get(..n)?;
        self.at += n;
        Some(bytes)
    }

    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }

    fn f32(&mut self) -> Option<f32> {
        Some(f32::from_bits(self.u32()?))
    }

    fn text(&mut self) -> Option<&'a str> {
        let len = u16::from_le_bytes(self.take(2)?.try_into().ok()?) as usize;
        std::str::from_utf8(self.take(len)?).ok()
    }
}

/// A number as the game prints one: six decimals, the zeros at the end cut.
pub(crate) fn float(v: f32) -> String {
    let text = format!("{v:.6}");
    text.trim_end_matches('0').trim_end_matches('.').to_owned()
}

pub(crate) fn escape(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => out += "&amp;",
            '<' => out += "&lt;",
            '>' => out += "&gt;",
            '"' => out += "&quot;",
            c => out.push(c),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_is_read_and_knows_the_classes() {
        let t = table();
        assert!(t.len() >= 60, "{} classes", t.len());
        assert_eq!((t[&0].base, t[&6].base, t[&37].base, t[&8].base), (Base::Plain, Base::Named, Base::Own, Base::Extended));
        // The button: three switches and two numbers to wire, and its
        // settings.
        assert_eq!(t[&8].slots.len(), 5);
        assert!(t[&8].fields.iter().any(|f| f.name == "hold_duration" && f.flags == 1 && f.kind == Kind::F32));
        assert!(has_table(8) && !has_table(0) && !has_table(37) && !has_table(999));
    }

    /// A button as a client sends one: no name, five slots of which the
    /// second is wired, its settings, its state.
    fn button() -> Vec<u8> {
        let mut d = vec![0, 0, 5, 0, 0, 0];
        d.extend([0; 5]);
        d.extend([1, 0, 0, 0, 0]);
        d.extend([0; 5 + 8 + 8]);
        d.extend(1.0f32.to_le_bytes());
        d.push(0);
        d.extend(0.2f32.to_le_bytes());
        for (text, value) in [("0", 0.0f32), ("1", 1.0), ("0", 0.0)] {
            d.extend((text.len() as u16).to_le_bytes());
            d.extend(text.as_bytes());
            d.extend(value.to_le_bytes());
        }
        d.extend([3, 0, b'R', b'P', b'S', 0, 0]);
        d.extend([0; 65]);
        d
    }

    #[test]
    fn a_mods_part_with_a_script_is_read_to_its_end() {
        let node = |is_output, kind| crate::definition::LogicNode { is_output, kind, position: [0; 3] };
        let nodes = vec![node(true, 1), node(false, 5), node(false, 2), node(false, 0), node(true, 3)];
        let sort = Sort::of(&ComponentDefinition { class: 66, nodes, ..Default::default() });
        assert_eq!(sort.lua_nodes, [1, 0, 1, 0, 1, 0, 1, 1, 0]);
        let mut data = vec![9, 9, 2, 0, b'h', b'i', 3, 0, 0, 0];
        let slots = [vec![1, 0, 0, 0, 1], vec![0; 136], vec![2, 0, 0, 0, 0, 0, 0, 0]].concat();
        data.extend(&slots);
        data.extend(&slots);
        data.extend([0; 24 + 12 + 256]);
        data.extend([1, 0, 1, 0, b'a', 1, 0, 0, 1, 0, 1, 0, b'b', 2, 0, b'c', b'd']);
        let end = data.len();
        data.extend([7; 40]);
        let (at, settings) = read_as(&sort, &data, 2).unwrap();
        assert_eq!((at, settings.attributes.as_str()), (end, " custom_name=\"hi\""));
        assert_eq!(settings.children, "<logic_slots><slot editor_connected=\"1\"/><slot/><slot editor_connected=\"2\"/></logic_slots>");
        assert_eq!(read_as(&sort, &data[..end - 1], 2), None);
        assert_eq!(read_as(&Sort::class_only(66), &data, 2), None);
    }

    #[test]
    fn a_buttons_settings_come_out_as_its_file_has_them() {
        let mut data = vec![0xEE; 7];
        data.extend(button());
        let (end, settings) = read(8, &data, 7).unwrap();
        assert_eq!(end, data.len());
        // What is the default is left out: `default_state` false, an
        // empty `val_2_name`.
        assert_eq!(settings.attributes, " hold_duration=\"1\" sensitivity=\"0.2\" val_1_name=\"RPS\"");
        // And of a number to show, a value of 0.
        assert_eq!(
            settings.children,
            "<logic_slots><slot/><slot editor_connected=\"1\"/><slot/><slot/><slot/></logic_slots>\
             <min_lever_value text=\"0\"/><max_lever_value text=\"1\" value=\"1\"/>\
             <starting_lever_value text=\"0\"/>"
        );
        // Cut short, or with more slots than a button has, it is not read.
        assert_eq!(read(8, &data[..data.len() - 1], 7), None);
        data[9] = 6;
        assert_eq!(read(8, &data, 7), None);
        assert_eq!(read(0, &data, 7), None);
    }

    /// A logic gate: what it writes depends on its type and its flags.
    #[test]
    fn a_gate_writes_what_its_definition_asks_for() {
        let gate = |logic_gate_type, flags| Sort { class: 16, known: true, flags, logic_gate_type, ..Sort::default() };
        let names = |sort: &Sort| state_fields_as(sort).unwrap().iter().map(|f| f.name).collect::<Vec<_>>();
        let plain = names(&gate(0, 0));
        // 163 bytes (reference/notes/vehicle_state_layout.md, 3.3).
        assert_eq!(state_fields_as(&gate(0, 0)).unwrap().iter().map(|f| f.kind.size()).sum::<usize>(), 163);
        assert!(!plain.contains(&"pivot") && !plain.contains(&"rail_node_state"));
        assert_eq!(names(&gate(46, 0)).len(), plain.len() + 1);
        assert!(names(&gate(48, 0x4_0000)).contains(&"output_composite"));
        assert_eq!(state_fields_as(&Sort::class_only(16)), None);
        assert_eq!(state_fields_as(&Sort::class_only(18)).map(|f| f.len()), state_fields(18).map(|f| f.len()));
        // The settings of special types: a microphone has `is_inverted`,
        // a radar its field of view and turn.
        let settings = |sort: &Sort| {
            table()[&16].fields.iter().filter(|f| f.flags == 1 && f.cond.as_ref().is_none_or(|c| c.holds(sort) == Some(true))).count()
        };
        assert_eq!((settings(&gate(0, 0)) + 1, settings(&gate(50, 0))), (settings(&gate(51, 0)), settings(&gate(0, 0)) + 2));
    }

    #[test]
    fn colours_are_written_as_the_game_writes_them() {
        let list = [[0x14, 0x14, 0x14, 0xFF], [255; 4], [0, 0, 0, 255], [0, 0x12, 0x34, 0xFF], [0, 0, 0, 0]];
        assert_eq!(cells(list.iter().map(|c| &c[..])), "141414,x,,1234,0");
    }

    /// The parts of a modular engine have one slot or none, as their
    /// definition says.
    #[test]
    fn the_slots_of_a_part_of_an_engine_are_its_definitions() {
        let part = |engine_module_type| Sort { class: 52, known: true, engine_module_type, ..Sort::default() };
        assert_eq!(slots_kept_as(&part(3), 1), Some(vec![6]));
        assert_eq!(slots_kept_as(&part(1), 1), Some(vec![0]));
        assert_eq!(slots_kept_as(&part(8), 0), Some(vec![]));
        assert_eq!(slots_kept_as(&part(8), 1), None);
        assert_eq!(slots_kept_as(&Sort::class_only(52), 1), None);
        // A clutch: its one number in, then its state.
        let mut data = vec![0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0];
        data.extend([0; 162]);
        let (end, settings) = read_as(&part(3), &data, 0).unwrap();
        assert_eq!((end, settings.children.as_str(), settings.state.len()), (data.len(), "<logic_slots><slot editor_connected=\"1\"/></logic_slots>", 162));
        assert_eq!(read(52, &data, 0), None);
    }
}
