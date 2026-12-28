//! What a microprocessor is made of, as its `<microprocessor_definition>`
//! states it (`reference/notes/microprocessor_logic.md`, section 2).
//!
//! Read the way the original reads it: what is left out is the default, a
//! number is what `atof` makes of its text (so one that is no number is 0
//! and nothing is refused), every text ends after 8 192 bytes. Nothing
//! here decides what a part does; that is [`super::Chip`]'s.

use crate::xml::Tag;

/// The longest text the original's reader of a vehicle keeps.
pub const TEXT_LIMIT: usize = 8192;

/// What a value inside a microprocessor is. Video and audio are places
/// where a link can end and carry nothing here; they have no state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Value {
    Bool,
    Number,
    /// 32 bits: a count of ticks.
    Word,
    Composite,
    Video,
    Audio,
}

/// The `type` of a script block, of a video and an audio switchbox, and of a
/// microprocessor's connections that carry a picture (in, out).
pub const SCRIPT: u32 = 56;
pub const VIDEO_SWITCHBOX: u32 = 57;
pub const AUDIO_SWITCHBOX: u32 = 59;

/// What each kind of part has, by `type`, in the order its state is
/// written: its inputs (`in..`), its outputs (`out..`) and what else it
/// keeps from tick to tick. `b` on/off, `f` a number, `u` a count, `C` a
/// composite, `V` video, `A` audio; `?` a number that is only there with
/// a negative `i`; `LARGE` a composite, as many inputs as `count`, a
/// number with a negative `offset`, a composite.
const BLOCKS: [&str; 60] = [
    "b:in1 b:out1",
    "b:in1 b:in2 b:out1",
    "b:in1 b:in2 b:out1",
    "b:in1 b:in2 b:out1",
    "b:in1 b:in2 b:out1",
    "b:in1 b:in2 b:out1",
    "f:in1 f:in2 f:out1",
    "f:in1 f:in2 f:out1",
    "f:in1 f:in2 f:out1",
    "f:in1 f:in2 f:out1 b:out2",
    "f:in1 f:in2 f:in3 f:out1 f:p1 f:p2 f:p3",
    "f:in1 f:out1",
    "f:in1 b:out1",
    "b:in1 b:in2 f:in3 f:out1 f:memory",
    "f:in1 f:out1",
    "f:out1",
    "b:out1",
    "f:in1 f:in2 b:out1",
    "f:in1 f:in2 b:out1",
    "f:out1",
    "f:out1",
    "f:in1 b:in2 f:out1 f:out2",
    "f:in1 f:in2 b:in3 f:out1",
    "f:in1 f:in2 b:in3 f:out1 f:te f:pe b:pes",
    "b:in1 b:in2 b:out1 b:out2 b:p1 b:p2",
    "b:in1 b:in2 b:out1 b:out2 b:p1 b:p2",
    "b:in1 b:out1 u:c1 u:c2 b:p",
    "b:in1 b:out1 u:c",
    "b:in1 b:out1 b:p",
    "C:in1 b:out1 ?:in2",
    "C:in1 b:in2 C:out1",
    "C:in1 f:out1 ?:in2",
    "C:in1 f:in2 C:out1",
    "b:out1",
    "f:out1",
    "f:in1 f:out1 f:vp b:ip",
    "f:in1 f:in2 f:in3 f:in4 f:in5 f:in6 f:in7 f:in8 f:out1",
    "b:in1 b:in2 b:in3 f:out1 b:is",
    "f:in1 f:in2 f:out1",
    "f:in1 f:in2 f:in3 f:in4 f:in5 b:in6 f:out1 f:te f:pe b:pes",
    "LARGE:f",
    "LARGE:b",
    "f:in1 f:in2 b:out1",
    "f:in1 b:in2",
    "b:in1",
    "f:in1 f:out1",
    "b:in1 b:in2 b:in3 b:in4 b:out1",
    "b:in1 b:in2 b:in3 b:in4 b:in5 b:in6 b:in7 b:in8 b:out1",
    "b:in1 b:out1 b:p",
    "b:in1 f:in2 b:out1 f:t",
    "b:in1 f:in2 b:out1 f:t",
    "b:in1 f:in2 b:in3 b:out1 f:t",
    "b:in1 f:in2 b:in3 b:out1 f:t",
    "C:in1 C:in2 b:in3 C:out1",
    "f:in1 C:out1",
    "C:in1 f:out1",
    "C:in1 V:in2 C:out1 V:out2",
    "V:in1 V:in2 b:in3 V:out1",
    "",
    "A:in1 A:in2 b:in3 A:out1",
];
/// The same for the parts that are a microprocessor's own connections.
const BRIDGES: [&str; 10] = [
    "b:in1 b:out1",
    "b:in1 b:out1",
    "f:in1 f:out1",
    "f:in1 f:out1",
    "C:in1 C:out1",
    "C:in1 C:out1",
    "V:in1 V:out1",
    "V:in1 V:out1",
    "A:in1 A:out1",
    "A:in1 A:out1",
];

/// One thing a part has: an input, an output, or something it keeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Field {
    pub name: &'static str,
    pub value: Value,
}

impl Field {
    pub fn is_input(&self) -> bool {
        self.name.starts_with("in")
    }

    pub fn is_output(&self) -> bool {
        self.name.starts_with("out")
    }
}

/// Where an input takes its value from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Source {
    /// The `id` of the part or connection; 0 for none.
    pub component_id: u32,
    /// Which of that part's outputs, counted from 0.
    pub node_index: u32,
    /// Set: the input keeps what it has.
    pub disabled: bool,
}

/// What a part is set to, for the kinds that are set to anything a server
/// needs.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum Settings {
    #[default]
    None,
    /// The function blocks: the text of the expression (`e`).
    Expression(String),
    /// Clamp and threshold.
    Range { min: f32, max: f32 },
    /// The memory register: its reset value (`r`) and what it holds.
    Memory { reset: f32, memory: f32 },
    /// A constant number (`n`).
    Constant(f32),
    /// A slider the builder sets (`v`, kept between `min` and `max`).
    Slider { label: String, min: f32, max: f32, value: f32, text: String },
    /// A dropdown: its items, each a label and a number, and which is
    /// chosen (`i`).
    Selector { label: String, items: Vec<(String, f32)>, index: u32 },
    Pid { kp: f32, ki: f32, kd: f32 },
    /// Capacitor (`ct`, `dt`) and blinker (`on`, `off`): two times in
    /// seconds.
    Times { first: f32, second: f32 },
    /// The composite readers and writers of one channel: which (`i`,
    /// counted from 0; negative for "as an input says").
    Channel(i32),
    /// A switch the builder sets.
    Toggle { label: String, on: String, off: String, value: bool },
    /// A number the builder sets.
    Number { label: String, value: f32, text: String },
    /// The counter: reset value, step, mode (1 keeps it between `min` and
    /// `max`).
    Counter { reset: f32, step: f32, mode: u32, min: f32, max: f32 },
    /// The composite writers of many channels: how many inputs they have
    /// and the first channel (negative for "as an input says").
    Large { count: u32, offset: i32 },
    /// Equal: how close counts (`e`).
    Epsilon(f32),
    /// Pulse: which change it answers (`m`). Timers: seconds or ticks
    /// (`u`).
    Mode(u32),
    /// The Lua block: its text, as bytes because the cut after 8 192 may
    /// fall inside a character.
    Script(Vec<u8>),
    /// A text the builder sets.
    Text { label: String, value: String },
}

/// One part inside a microprocessor, or one of its own connections.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PartPlan {
    /// `type`: which of the 60 blocks, or of the 10 connections, it is.
    pub kind: u32,
    /// One of the microprocessor's own connections (a "bridge").
    pub is_bridge: bool,
    pub id: u32,
    /// One for each of its inputs, in their order.
    pub inputs: Vec<Source>,
    pub settings: Settings,
}

impl PartPlan {
    /// A part as its constructor makes it, before anything is read.
    fn new(kind: u32, is_bridge: bool) -> PartPlan {
        let range = |min, max| Settings::Range { min, max };
        let settings = match (is_bridge, kind) {
            (true, _) => Settings::None,
            (_, 10 | 36 | 45 | 46 | 47) => Settings::Expression(String::new()),
            (_, 11 | 12) => range(0.0, 1.0),
            (_, 13) => Settings::Memory { reset: 0.0, memory: 0.0 },
            (_, 15) => Settings::Constant(0.0),
            (_, 19) => Settings::Slider { label: "value".into(), min: 0.0, max: 10.0, value: 0.0, text: "0".into() },
            (_, 20) => Settings::Selector { label: "value".into(), items: Vec::new(), index: 0 },
            (_, 23) => Settings::Pid { kp: 0.0, ki: 0.0, kd: 0.0 },
            (_, 26 | 27) => Settings::Times { first: 1.0, second: 1.0 },
            (_, 29..=32) => Settings::Channel(0),
            (_, 33) => Settings::Toggle { label: "toggle".into(), on: "on".into(), off: "off".into(), value: false },
            (_, 34) => Settings::Number { label: "number".into(), value: 0.0, text: "0".into() },
            (_, 37) => Settings::Counter { reset: 0.0, step: 1.0, mode: 0, min: 0.0, max: 0.0 },
            (_, 40 | 41) => Settings::Large { count: 32, offset: 0 },
            (_, 42) => Settings::Epsilon(0.0001),
            (_, 48) => Settings::Mode(1),
            (_, 49..=52) => Settings::Mode(0),
            (_, 56) => Settings::Script(Vec::new()),
            (_, 58) => Settings::Text { label: "number".into(), value: String::new() },
            _ => Settings::None,
        };
        let mut part = PartPlan { kind, is_bridge, id: 0, inputs: Vec::new(), settings };
        part.inputs = vec![Source::default(); part.input_count()];
        part
    }

    /// What the `<object>` element's own attributes say.
    fn read(&mut self, tag: &Tag) {
        self.id = integer(tag, "id", 0) as u32;
        match &mut self.settings {
            Settings::Expression(e) => *e = text(tag, "e", ""),
            Settings::Memory { memory, .. } => *memory = float(tag, "memory", 0.0),
            Settings::Slider { label, .. } => *label = text(tag, "name", "value"),
            Settings::Selector { label, index, .. } => {
                *label = text(tag, "name", "value");
                *index = integer(tag, "i", 0) as u32;
            }
            Settings::Times { first, second } => {
                let names = if self.kind == 26 { ["ct", "dt"] } else { ["on", "off"] };
                *first = float(tag, names[0], 1.0);
                *second = float(tag, names[1], 1.0);
            }
            Settings::Channel(i) => *i = integer(tag, "i", 0) as i32,
            Settings::Toggle { label, on, off, value } => {
                *label = text(tag, "n", "toggle");
                *on = text(tag, "on", "on");
                *off = text(tag, "off", "off");
                *value = tag.get("v") == Some("true");
            }
            Settings::Number { label, .. } => *label = text(tag, "n", "number"),
            Settings::Counter { mode, .. } => *mode = integer(tag, "m", 0) as u32,
            Settings::Large { count, offset } => {
                *count = integer(tag, "count", 32) as u32;
                *offset = integer(tag, "offset", 0) as i32;
            }
            Settings::Mode(mode) => *mode = integer(tag, if self.kind == 48 { "m" } else { "u" }, i64::from(*mode)) as u32,
            Settings::Script(script) => {
                *script = unescape(tag.get("script").unwrap_or("")).into_bytes();
                script.truncate(TEXT_LIMIT);
            }
            Settings::Text { label, value } => {
                *label = text(tag, "n", "number");
                *value = text(tag, "v", "");
            }
            _ => {}
        }
        // Which inputs there are may depend on what was just read.
        self.inputs = vec![Source::default(); self.input_count()];
    }

    /// What an element inside the `<object>` says: where an input takes
    /// its value from, or a number with its text.
    fn read_child(&mut self, tag: &Tag) {
        if let Some(input) = self.input_named(tag.name) {
            self.inputs[input] = Source {
                component_id: integer(tag, "component_id", 0) as u32,
                node_index: integer(tag, "node_index", 0) as u32,
                disabled: tag.get("disabled") == Some("true"),
            };
            return;
        }
        // The number is the `value`; the `text` beside it is what the
        // builder typed and is read by nothing but a script.
        let number = float(tag, "value", 0.0);
        match (&mut self.settings, tag.name) {
            (Settings::Range { min, .. }, "min") => *min = number,
            (Settings::Range { max, .. }, "max") => *max = number,
            (Settings::Memory { reset, .. }, "r") => *reset = number,
            (Settings::Constant(n), "n") => *n = number,
            (Settings::Slider { min, .. }, "min") => *min = number,
            (Settings::Slider { max, .. }, "max") => *max = number,
            (Settings::Slider { value, text: shown, .. }, "v") | (Settings::Number { value, text: shown, .. }, "v") => {
                *value = number;
                *shown = text(tag, "text", "");
            }
            (Settings::Pid { kp, .. }, "kp") => *kp = number,
            (Settings::Pid { ki, .. }, "ki") => *ki = number,
            (Settings::Pid { kd, .. }, "kd") => *kd = number,
            (Settings::Counter { reset, .. }, "r") => *reset = number,
            (Settings::Counter { step, .. }, "i") => *step = number,
            (Settings::Counter { min, .. }, "min") => *min = number,
            (Settings::Counter { max, .. }, "max") => *max = number,
            (Settings::Epsilon(e), "e") => *e = number,
            _ => {}
        }
    }

    /// Everything the part has, in the order its state is written. `None`
    /// for a `type` that is not known.
    pub fn fields(&self) -> Option<Vec<Field>> {
        let table: &[&'static str] = if self.is_bridge { &BRIDGES } else { &BLOCKS };
        let spec = *table.get(self.kind as usize)?;
        let value = |letter: &str| match letter {
            "b" => Value::Bool,
            "f" | "?" => Value::Number,
            "u" => Value::Word,
            "V" => Value::Video,
            "A" => Value::Audio,
            _ => Value::Composite,
        };
        let mut fields = Vec::new();
        if let Some(letter) = spec.strip_prefix("LARGE:") {
            let (count, offset) = match self.settings {
                Settings::Large { count, offset } => (count.min(32), offset),
                _ => (32, 0),
            };
            fields.push(Field { name: "inc", value: Value::Composite });
            fields.extend((0..count).map(|_| Field { name: "in", value: value(letter) }));
            if offset < 0 {
                fields.push(Field { name: "inoff", value: Value::Number });
            }
            fields.push(Field { name: "out1", value: Value::Composite });
            return Some(fields);
        }
        for item in spec.split_whitespace() {
            let (letter, name) = item.split_once(':').expect("a kind and a name");
            if letter != "?" || matches!(self.settings, Settings::Channel(i) if i < 0) {
                fields.push(Field { name, value: value(letter) });
            }
        }
        Some(fields)
    }

    fn input_count(&self) -> usize {
        self.fields().map_or(0, |fields| fields.iter().filter(|f| f.is_input()).count())
    }

    /// Which of the inputs an element's name means.
    fn input_named(&self, name: &str) -> Option<usize> {
        if let Settings::Large { count, offset } = self.settings {
            let count = count.min(32) as usize;
            return match name {
                "inc" => Some(0),
                "inoff" => (offset < 0).then_some(count + 1),
                _ => name.strip_prefix("in")?.parse().ok().filter(|n| (1..=count).contains(n)),
            };
        }
        self.fields()?.iter().filter(|f| f.is_input()).position(|f| f.name == name)
    }

    /// For the kinds a builder sets by a label: the label and what a
    /// script is told under it - a number, a text, on or off.
    pub fn property(&self) -> Option<(&str, f32, &str, bool)> {
        match &self.settings {
            Settings::Slider { label, text, .. } => Some((label.as_str(), self.number()?, text.as_str(), false)),
            Settings::Selector { label, items, index } => {
                Some((label.as_str(), self.number()?, items.get(*index as usize).map_or("", |item| item.0.as_str()), false))
            }
            Settings::Toggle { label, on, off, value } => Some((label.as_str(), 0.0, if *value { on.as_str() } else { off.as_str() }, *value)),
            Settings::Number { label, text, .. } => Some((label.as_str(), self.number()?, text.as_str(), false)),
            Settings::Text { label, value } => Some((label.as_str(), 0.0, value.as_str(), false)),
            _ => None,
        }
    }

    /// The number a part the builder sets a number on gives out: a
    /// slider's, kept within its ends as the original does when it reads
    /// one; the chosen item's of a dropdown, 0 when there is no such
    /// item; a number's.
    pub fn number(&self) -> Option<f32> {
        match &self.settings {
            Settings::Slider { min, max, value, .. } => {
                let (low, high) = (if min < max { *min } else { *max }, if min > max { *min } else { *max });
                let raised = if *value > low { *value } else { low };
                Some(if raised < high { raised } else { high })
            }
            Settings::Selector { items, index, .. } => Some(items.get(*index as usize).map_or(0.0, |item| item.1)),
            Settings::Number { value, .. } => Some(*value),
            _ => None,
        }
    }
}

/// A group of parts. A microprocessor has one, which may hold more
/// (`<groups>`): the original ticks and writes the state of those too, but
/// connects nothing inside them, and no vehicle of the game has one.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct GroupPlan {
    pub components: Vec<PartPlan>,
    pub bridges: Vec<PartPlan>,
    pub groups: Vec<GroupPlan>,
}

impl GroupPlan {
    /// The parts in the order their state is written and their hooks are
    /// run: its own, its connections, then the same of each group in it.
    pub fn parts(&self) -> Vec<&PartPlan> {
        let mut parts: Vec<&PartPlan> = self.components.iter().chain(&self.bridges).collect();
        for group in &self.groups {
            parts.extend(group.parts());
        }
        parts
    }

    /// What the builder set, in the order a script's question is
    /// answered from: the group's own parts, then each group in it.
    pub fn properties(&self) -> Vec<&PartPlan> {
        let mut found: Vec<&PartPlan> = self.components.iter().filter(|p| p.property().is_some()).collect();
        for group in &self.groups {
            found.extend(group.properties());
        }
        found
    }
}

/// A place on the microprocessor where a link of the vehicle's logic can
/// end (`<nodes>`).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct NodePlan {
    pub id: u32,
    /// The `id` of the connection inside that it belongs to; 0 for none.
    pub component_id: u32,
    /// 1 takes a value from the vehicle, 0 gives one.
    pub mode: u32,
    /// What it carries: 0 on/off, 1 a number, 5 composite, 6 video,
    /// 7 audio.
    pub kind: u32,
    /// Where on the microprocessor, in voxels: x below its width, z below
    /// its length, y 0.
    pub position: [i32; 3],
}

/// One of a microprocessor's connections to the vehicle's logic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlotPlan {
    /// Which of [`ChipPlan::nodes`] it is made for.
    pub node: usize,
    /// What it carries: 0 on/off, 1 a number, 5 composite.
    pub kind: u32,
    /// Gives a value to the vehicle.
    pub is_output: bool,
    /// Where it is on the microprocessor, mirrored as the microprocessor
    /// is.
    pub position: [i32; 3],
}

/// One microprocessor.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ChipPlan {
    /// Which component of the vehicle: index of its body, and its own in
    /// the body.
    pub body: usize,
    pub component: usize,
    /// In voxels, along its own x and z.
    pub width: u32,
    pub length: u32,
    /// Which of its axes are mirrored: 1 x, 2 y, 4 z.
    pub transform_index: u8,
    pub nodes: Vec<NodePlan>,
    pub root: GroupPlan,
    /// What in the document could not be read for certain, if anything:
    /// something among the `<groups>` that is no group.
    pub doubt: Option<String>,
}

impl ChipPlan {
    /// Whether a node gets a connection: it has to lie on the
    /// microprocessor, and no other node at its place may carry the same,
    /// or a number where it carries on/off or the other way round.
    pub fn is_valid(&self, node: &NodePlan) -> bool {
        let [x, y, z] = node.position;
        let on_it = (0..i64::from(self.width)).contains(&i64::from(x)) && y == 0 && (0..i64::from(self.length)).contains(&i64::from(z));
        let clashes = |other: &NodePlan| other.kind == node.kind || matches!((other.kind, node.kind), (0, 1) | (1, 0));
        on_it && !self.nodes.iter().any(|other| !std::ptr::eq(other, node) && other.position == node.position && clashes(other))
    }

    /// The connections to the vehicle's logic, in the order of the
    /// vehicle's state: on/off in, on/off out, numbers in, numbers out,
    /// composites in, composites out, each kind in the order of
    /// `<nodes>`. Video and audio have connections in the original that
    /// carry nothing a server makes, and none here.
    pub fn slots(&self) -> Vec<SlotPlan> {
        let mut slots = Vec::new();
        for (kind, is_output) in [(0, false), (0, true), (1, false), (1, true), (5, false), (5, true)] {
            for (index, node) in self.nodes.iter().enumerate() {
                if node.kind == kind && node.mode == u32::from(!is_output) && self.is_valid(node) {
                    let [x, y, z] = node.position;
                    let sign = |bit: u8| if self.transform_index & bit != 0 { -1 } else { 1 };
                    slots.push(SlotPlan { node: index, kind, is_output, position: [x * sign(1), y * sign(2), z * sign(4)] });
                }
            }
        }
        slots
    }

    /// The state of what is inside, field by field in the order it is
    /// written: the parts of the group, its connections, then the same of
    /// every group in it. Video and audio have none. Refused when a part
    /// is of a kind that is not known, or the document left a doubt.
    pub fn state(&self) -> Result<Vec<Field>, String> {
        if let Some(doubt) = &self.doubt {
            return Err(doubt.clone());
        }
        let mut state = Vec::new();
        for part in self.root.parts() {
            let fields = part.fields().ok_or_else(|| {
                format!("a microprocessor has a {} of type {}, which is not known", if part.is_bridge { "connection" } else { "part" }, part.kind)
            })?;
            state.extend(fields.into_iter().filter(|f| !matches!(f.value, Value::Video | Value::Audio)));
        }
        Ok(state)
    }
}

/// Reads microprocessors out of a document, element by element as a walk
/// of the document comes to them.
#[derive(Debug, Default)]
pub struct Reader {
    chip: ChipPlan,
    /// Which group of each open level of `<groups>` the walk is in.
    inside: Vec<usize>,
}

impl Reader {
    /// Begins a microprocessor: `tag` is its `<microprocessor_definition>`.
    pub fn begin(body: usize, component: usize, tag: &Tag) -> Reader {
        let chip = ChipPlan {
            body,
            component,
            width: integer(tag, "width", 0) as u32,
            length: integer(tag, "length", 0) as u32,
            transform_index: integer(tag, "transform_index", 0) as u8,
            ..ChipPlan::default()
        };
        Reader { chip, ..Reader::default() }
    }

    /// One element inside the definition: `within` are the names of the
    /// elements it is in, from the definition's children on.
    pub fn visit(&mut self, within: &[&str], tag: &Tag) {
        match (within, tag.name) {
            (["nodes"], "n") => self.chip.nodes.push(NodePlan {
                id: integer(tag, "id", 0) as u32,
                component_id: integer(tag, "component_id", 0) as u32,
                ..NodePlan::default()
            }),
            (["nodes", "n"], "node") => {
                if let Some(node) = self.chip.nodes.last_mut() {
                    node.mode = integer(tag, "mode", 0) as u32;
                    node.kind = integer(tag, "type", 0) as u32;
                }
            }
            (["nodes", "n", "node"], "position") => {
                if let Some(node) = self.chip.nodes.last_mut() {
                    node.position = ["x", "y", "z"].map(|axis| integer(tag, axis, 0) as i32);
                }
            }
            (["group", groups @ ..], name) => self.visit_group(groups, name, tag),
            _ => {}
        }
    }

    fn visit_group(&mut self, within: &[&str], name: &str, tag: &Tag) {
        // The groups the element is in, and what is left of its path.
        let mut depth = 0;
        let mut rest = within;
        while let ["groups", "g", more @ ..] = rest {
            depth += 1;
            rest = more;
        }
        let mut group = &mut self.chip.root;
        for index in self.inside.iter().take(depth) {
            let Some(inner) = group.groups.get_mut(*index) else { return };
            group = inner;
        }
        match (rest, name) {
            // How the original names a group among `<groups>` was not
            // read (no vehicle has one); `g` follows its other lists.
            (["groups"], "g") => {
                self.inside.truncate(depth);
                self.inside.push(group.groups.len());
                group.groups.push(GroupPlan::default());
            }
            (["groups"], other) => {
                self.chip.doubt.get_or_insert_with(|| format!("a microprocessor has a <{other}> among its groups"));
            }
            ([list @ ("components" | "components_bridge")], "c") => {
                let is_bridge = *list == "components_bridge";
                let parts = if is_bridge { &mut group.bridges } else { &mut group.components };
                parts.push(PartPlan::new(integer(tag, "type", 0) as u32, is_bridge));
            }
            ([list @ ("components" | "components_bridge"), "c", inner @ ..], name) => {
                let parts = if *list == "components_bridge" { &mut group.bridges } else { &mut group.components };
                let Some(part) = parts.last_mut() else { return };
                match (inner, name) {
                    ([], "object") => part.read(tag),
                    (["object"], _) => part.read_child(tag),
                    (["object", "items"], "i") => {
                        if let Settings::Selector { items, .. } = &mut part.settings {
                            items.push((text(tag, "l", "label"), 0.0));
                        }
                    }
                    (["object", "items", "i"], "v") => {
                        if let Settings::Selector { items, .. } = &mut part.settings {
                            if let Some(item) = items.last_mut() {
                                item.1 = float(tag, "value", 0.0);
                            }
                        }
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    /// Which component the microprocessor is: index of its body, and its
    /// own in the body.
    pub fn place(&self) -> (usize, usize) {
        (self.chip.body, self.chip.component)
    }

    /// The microprocessor as read.
    pub fn finish(self) -> ChipPlan {
        self.chip
    }
}

/// Every microprocessor of a document, whatever the document is; `body`
/// and `component` count the microprocessors themselves here.
pub fn chips_in(text: &str) -> Result<Vec<ChipPlan>, String> {
    let mut chips: Vec<ChipPlan> = Vec::new();
    let mut reader: Option<(usize, Reader)> = None;
    crate::xml::walk(text, |path, tag| {
        // Inside the definition last begun, or past its end.
        match &mut reader {
            Some((depth, inside)) if path.len() > *depth => {
                inside.visit(&path[*depth + 1..], tag);
                return Ok(());
            }
            _ => chips.extend(reader.take().map(|(_, done)| done.finish())),
        }
        if tag.name == "microprocessor_definition" {
            reader = Some((path.len(), Reader::begin(0, chips.len(), tag)));
        }
        Ok(())
    })?;
    chips.extend(reader.map(|(_, r)| r.finish()));
    Ok(chips)
}

/// A text as the document's reader hands it on: with what the document
/// escapes put back, and cut after [`TEXT_LIMIT`] bytes.
fn text(tag: &Tag, name: &str, default: &str) -> String {
    let mut text = tag.get(name).map_or_else(|| default.to_owned(), unescape);
    if text.len() > TEXT_LIMIT {
        // Where the cut falls inside a character, that goes too.
        let end = (0..=TEXT_LIMIT).rev().find(|at| text.is_char_boundary(*at)).unwrap_or(0);
        text.truncate(end);
    }
    text
}

/// A number as `atof` reads one: as much of the start of the text as is a
/// number, 0 when none of it is.
fn float(tag: &Tag, name: &str, default: f32) -> f32 {
    let Some(text) = tag.get(name) else { return default };
    let text = text.trim_start();
    let bytes = text.as_bytes();
    let mut end = usize::from(matches!(bytes.first(), Some(b'+' | b'-')));
    let digits = |from: usize| bytes[from..].iter().take_while(|b| b.is_ascii_digit()).count();
    let whole = digits(end);
    end += whole;
    let mut fraction = 0;
    if bytes.get(end) == Some(&b'.') {
        fraction = digits(end + 1);
        end += 1 + fraction;
    }
    if whole + fraction == 0 {
        return 0.0;
    }
    if matches!(bytes.get(end), Some(b'e' | b'E')) {
        let sign = usize::from(matches!(bytes.get(end + 1), Some(b'+' | b'-')));
        let exponent = digits(end + 1 + sign);
        if exponent > 0 {
            end += 1 + sign + exponent;
        }
    }
    text[..end].parse::<f64>().map_or(0.0, |v| v as f32)
}

/// A whole number the same way; the original keeps 32 bits of it.
fn integer(tag: &Tag, name: &str, default: i64) -> i64 {
    let Some(text) = tag.get(name) else { return default };
    let text = text.trim_start();
    let bytes = text.as_bytes();
    let sign = usize::from(matches!(bytes.first(), Some(b'+' | b'-')));
    let digits = bytes[sign..].iter().take_while(|b| b.is_ascii_digit()).count();
    // What is too long for 64 bits ends where the original's ends.
    text[..sign + digits].parse::<i64>().unwrap_or(match (digits, bytes.first()) {
        (0, _) => 0,
        (_, Some(b'-')) => i64::MIN,
        _ => i64::MAX,
    })
}

/// Puts back what a document escapes: `&amp;`, `&lt;`, `&gt;`, `&quot;`,
/// `&apos;` and characters by number (`&#10;`, `&#x41;`). What looks like
/// one and is none stays as it is.
pub fn unescape(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(at) = rest.find('&') {
        out.push_str(&rest[..at]);
        rest = &rest[at..];
        let end = rest.bytes().take(12).position(|b| b == b';');
        let character = end.and_then(|end| match &rest[1..end] {
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            code => {
                let code = code.strip_prefix('#')?;
                let number = match code.strip_prefix(['x', 'X']) {
                    Some(hex) => u32::from_str_radix(hex, 16).ok()?,
                    None => code.parse().ok()?,
                };
                char::from_u32(number)
            }
        });
        match (character, end) {
            (Some(character), Some(end)) => {
                out.push(character);
                rest = &rest[end + 1..];
            }
            _ => {
                out.push('&');
                rest = &rest[1..];
            }
        }
    }
    out + rest
}

#[cfg(test)]
mod tests {
    use super::*;

    fn chip(inner: &str) -> ChipPlan {
        let text = format!("<microprocessor_definition width=\"3\" length=\"2\">{inner}</microprocessor_definition>");
        chips_in(&text).unwrap().remove(0)
    }

    #[test]
    fn a_definition_gives_its_nodes_and_its_parts_with_their_settings() {
        // The tractor's "Toggle to Push", and a few parts beside it.
        let c = chip(
            "<nodes><n id=\"1\" component_id=\"1\"><node label=\"Signal\" mode=\"1\" type=\"0\" description=\"in\"/></n>\
             <n id=\"2\" component_id=\"8\"><node label=\"Pulse\" description=\"A single tick.\"><position x=\"1\"/></node></n></nodes>\
             <group><data type=\"127\"><inputs/><outputs/></data><components>\
             <c type=\"48\"><object id=\"7\"><pos x=\"1.25\"/><in1 component_id=\"1\"/></object></c>\
             <c type=\"48\"><object id=\"9\" m=\"0\"><in1 component_id=\"7\" node_index=\"1\" disabled=\"true\"/></object></c>\
             <c><object id=\"10\"><in1 component_id=\"9\"/></object></c>\
             <c type=\"11\"><object id=\"124\"><pos x=\"0.75\" y=\"7.75\"/><in1 component_id=\"46\"/><min text=\"0\"/><max text=\"0.45\" value=\"0.45\"/></object></c>\
             <c type=\"12\"><object id=\"25\"><in1 component_id=\"4\"/></object></c>\
             <c type=\"15\"><object id=\"47\"><n text=\"5\"/></object></c>\
             <c type=\"10\"><object id=\"144\" e=\"clamp(x+y/100,-1,1)\"><in1 component_id=\"148\"/><in2 component_id=\"147\"/><in3/><out1/></object></c>\
             <c type=\"46\"><object id=\"5\" e=\"(x&amp;!y)|(!x&amp;y)\"/></c>\
             <c type=\"26\"><object id=\"42\" ct=\"0\" dt=\"10\"/></c><c type=\"27\"><object id=\"40\" on=\"3\"/></c>\
             <c type=\"37\"><object id=\"66\" m=\"1\"><r text=\"0\"/><i text=\"1\" value=\"1\"/><min text=\"0\"/><max text=\"9\" value=\"9\"/></object></c>\
             <c type=\"42\"><object/></c><c type=\"51\"><object id=\"37\" u=\"1\"/></c><c type=\"16\"/>\
             <c type=\"56\"><object id=\"9\" script=\"-- Tick&#10;function onTick()&#10;&#9;x = &quot;a&quot; &lt; 'b'&#10;end\"><in1 component_id=\"10\"/></object></c>\
             </components><components_bridge><c><object id=\"1\"/></c>\
             <c type=\"1\"><object id=\"8\"><pos x=\"2.5\"/><in1 component_id=\"7\"/></object></c></components_bridge><groups/></group>",
        );
        assert_eq!((c.width, c.length, c.transform_index, c.doubt.is_none()), (3, 2, 0, true));
        let signal = NodePlan { id: 1, component_id: 1, mode: 1, kind: 0, position: [0; 3] };
        assert_eq!(c.nodes, [signal, NodePlan { id: 2, component_id: 8, mode: 0, kind: 0, position: [1, 0, 0] }]);
        let from = |component_id| Source { component_id, node_index: 0, disabled: false };
        let parts = &c.root.components;
        assert_eq!(parts[0], PartPlan { kind: 48, is_bridge: false, id: 7, inputs: vec![from(1)], settings: Settings::Mode(1) });
        assert_eq!(parts[1].inputs, [Source { component_id: 7, node_index: 1, disabled: true }]);
        assert_eq!((parts[1].settings.clone(), parts[2].kind, parts[2].id), (Settings::Mode(0), 0, 10));
        // A number is its `value`: one that has only a text is 0, one
        // that is not there at all is what the part starts with.
        assert_eq!(parts[3].settings, Settings::Range { min: 0.0, max: 0.45 });
        assert_eq!(parts[4].settings, Settings::Range { min: 0.0, max: 1.0 });
        assert_eq!(parts[5].settings, Settings::Constant(0.0));
        assert_eq!(parts[6].settings, Settings::Expression("clamp(x+y/100,-1,1)".into()));
        assert_eq!(parts[6].inputs, [from(148), from(147), from(0)]);
        assert_eq!(parts[7].settings, Settings::Expression("(x&!y)|(!x&y)".into()));
        assert_eq!(parts[8].settings, Settings::Times { first: 0.0, second: 10.0 });
        assert_eq!(parts[9].settings, Settings::Times { first: 3.0, second: 1.0 });
        assert_eq!(parts[10].settings, Settings::Counter { reset: 0.0, step: 1.0, mode: 1, min: 0.0, max: 9.0 });
        assert_eq!((parts[11].settings.clone(), parts[12].settings.clone()), (Settings::Epsilon(0.0001), Settings::Mode(1)));
        // A part without anything in it is as it starts.
        assert_eq!(parts[13], PartPlan { kind: 16, ..PartPlan::default() });
        assert_eq!(parts[14].settings, Settings::Script(b"-- Tick\nfunction onTick()\n\tx = \"a\" < 'b'\nend".to_vec()));
        assert_eq!(parts[14].inputs, [from(10), from(0)]);
        let bridges = &c.root.bridges;
        assert_eq!((bridges.len(), bridges[0].kind, bridges[0].id, bridges[0].is_bridge), (2, 0, 1, true));
        assert_eq!((bridges[1].kind, bridges[1].id, bridges[1].inputs.clone()), (1, 8, vec![from(7)]));
        // Both nodes lie on the microprocessor: an on/off in and one out.
        let slots = c.slots();
        assert_eq!(slots.len(), 2);
        assert_eq!((slots[0].node, slots[0].kind, slots[0].is_output, slots[0].position), (0, 0, false, [0, 0, 0]));
        assert_eq!((slots[1].node, slots[1].kind, slots[1].is_output, slots[1].position), (1, 0, true, [1, 0, 0]));
    }

    #[test]
    fn what_a_builder_sets_is_read_with_its_label() {
        let c = chip(
            "<group><components>\
             <c type=\"19\"><object id=\"23\" name=\"Idle RPS\"><min text=\"4\" value=\"4\"/><max text=\"20\" value=\"20\"/><int text=\"1\" value=\"1\"/><v text=\"26\" value=\"26\"/></object></c>\
             <c type=\"19\"><object/></c>\
             <c type=\"20\"><object id=\"6\" name=\"Convert To\" v=\"9\" i=\"2\"><out1/><items><i l=\"Pass Through\"><v text=\"1\" value=\"1\"/></i>\
             <i l=\"Knots\"><v text=\"1.94384\" value=\"1.94384\"/></i><i><v text=\"2.23694\" value=\"2.23694\"/></i></items></object></c>\
             <c type=\"20\"><object i=\"7\"><items><i l=\"only\"/></items></object></c>\
             <c type=\"33\"><object v=\"true\" on=\"armed\"/></c><c type=\"33\"><object n=\"Safe\"/></c>\
             <c type=\"34\"><object n=\"Gain\"><v text=\"1.50\" value=\"1.5\"/></object></c><c type=\"34\"><object/></c>\
             <c type=\"58\"><object id=\"30\" n=\"resource\" v=\"diesel &amp; oil\"/></c><c type=\"6\"><object/></c>\
             </components></group>",
        );
        let told: Vec<_> = c.root.components.iter().map(|p| p.property()).collect();
        assert_eq!(
            told,
            [
                // A slider's value is kept between its ends.
                Some(("Idle RPS", 20.0, "26", false)),
                Some(("value", 0.0, "0", false)),
                // A dropdown gives its chosen item's number and label,
                // whatever its `v` says.
                Some(("Convert To", 2.23694, "label", false)),
                Some(("value", 0.0, "", false)),
                Some(("toggle", 0.0, "armed", true)),
                Some(("Safe", 0.0, "off", false)),
                Some(("Gain", 1.5, "1.50", false)),
                Some(("number", 0.0, "0", false)),
                Some(("resource", 0.0, "diesel & oil", false)),
                None,
            ]
        );
        assert_eq!(c.root.properties().len(), 9);
    }

    #[test]
    fn inputs_and_state_follow_what_a_part_is_set_to() {
        let c = chip(
            "<group><components>\
             <c type=\"29\"><object i=\"30\"><in1 component_id=\"3\"/><in2 component_id=\"4\"/></object></c>\
             <c type=\"31\"><object i=\"-1\"><in1 component_id=\"3\"/><in2 component_id=\"4\"/></object></c>\
             <c type=\"40\"><object id=\"69\" count=\"2\" offset=\"30\"><inc component_id=\"77\"/><in1 component_id=\"70\"/><in2 component_id=\"71\"/>\
             <in3 component_id=\"72\"/><inoff component_id=\"73\"/><out1/></object></c>\
             <c type=\"41\"><object count=\"40\" offset=\"-1\"><in32 component_id=\"5\"/><inoff component_id=\"6\"/></object></c>\
             <c type=\"57\"><object><in1 component_id=\"1\"/><in3 component_id=\"2\"/></object></c><c type=\"77\"><object id=\"3\"/></c>\
             </components><components_bridge><c type=\"6\"><object id=\"1\"/></c></components_bridge></group>",
        );
        let ids = |part: &PartPlan| part.inputs.iter().map(|s| s.component_id).collect::<Vec<_>>();
        let parts = &c.root.components;
        // The channel's own input is only there with a negative channel.
        assert_eq!((ids(&parts[0]), parts[0].settings.clone()), (vec![3], Settings::Channel(30)));
        assert_eq!((ids(&parts[1]), parts[1].settings.clone()), (vec![3, 4], Settings::Channel(-1)));
        // As many inputs as `count`, at most 32, and one for the first
        // channel when `offset` is negative.
        assert_eq!(ids(&parts[2]), [77, 70, 71]);
        assert_eq!(parts[3].inputs.len(), 34);
        assert_eq!((parts[3].inputs[32].component_id, parts[3].inputs[33].component_id), (5, 6));
        assert_eq!(ids(&parts[4]), [1, 0, 2]);
        let names = |part: &PartPlan| part.fields().unwrap().iter().map(|f| f.name).collect::<Vec<_>>().join(" ");
        assert_eq!(names(&parts[0]), "in1 out1");
        assert_eq!(names(&parts[1]), "in1 out1 in2");
        assert_eq!(names(&parts[2]), "inc in in out1");
        assert_eq!(names(&parts[4]), "in1 in2 in3 out1");
        // The state has no video, and a kind that is not known has none.
        assert!(parts[5].fields().is_none() && parts[5].inputs.is_empty());
        assert_eq!(c.state().unwrap_err(), "a microprocessor has a part of type 77, which is not known");
        let mut known = c.clone();
        known.root.components.pop();
        let state = known.state().unwrap();
        assert_eq!(state.len(), 2 + 3 + 4 + (1 + 32 + 1 + 1) + 1);
        assert_eq!(state.last(), Some(&Field { name: "in3", value: Value::Bool }));
    }

    #[test]
    fn nodes_off_the_microprocessor_or_on_top_of_each_other_get_no_connection() {
        let node = |id: u32, mode: u32, kind: u32, x: i32, z: i32| {
            format!("<n id=\"{id}\" component_id=\"{id}\"><node mode=\"{mode}\" type=\"{kind}\"><position x=\"{x}\" z=\"{z}\"/></node></n>")
        };
        let nodes = [
            node(1, 1, 0, 0, 0),
            node(2, 0, 1, 1, 0),
            // Off it: too far along x, along z, below 0.
            node(3, 1, 1, 3, 0),
            node(4, 0, 0, 0, 2),
            node(5, 0, 0, -1, 0),
            // Two of a kind in one place, and on/off with a number.
            node(6, 1, 5, 2, 0),
            node(7, 0, 5, 2, 0),
            node(8, 1, 0, 2, 1),
            node(9, 0, 1, 2, 1),
            // A composite shares a place with a number, and video with
            // on/off: video gets no connection here anyway.
            node(10, 1, 5, 1, 0),
            node(11, 1, 6, 0, 0),
            node(12, 0, 0, 1, 1),
            node(13, 1, 1, 0, 1),
        ];
        let c = chip(&format!("<nodes>{}</nodes><group/>", nodes.concat()));
        let slots: Vec<(u32, u32, bool)> = c.slots().iter().map(|s| (c.nodes[s.node].id, s.kind, s.is_output)).collect();
        assert_eq!(slots, [(1, 0, false), (12, 0, true), (13, 1, false), (2, 1, true), (10, 5, false)]);
        // A mirrored microprocessor has its connections on the other
        // side.
        let text = format!("<microprocessor_definition width=\"3\" length=\"2\" transform_index=\"5\"><nodes>{}</nodes></microprocessor_definition>", node(1, 0, 0, 2, 1));
        assert_eq!(chips_in(&text).unwrap()[0].slots()[0].position, [-2, 0, -1]);
    }

    #[test]
    fn groups_inside_the_group_are_read_and_come_after_it() {
        let c = chip(
            "<group><components_bridge><c type=\"2\"><object id=\"1\"/></c></components_bridge>\
             <groups><g><components><c type=\"40\"><object count=\"3\" offset=\"-1\"/></c></components>\
             <groups><g><components><c type=\"33\"><object n=\"deep\"/></c></components></g></groups></g>\
             <g><components><c type=\"16\"/></components></g></groups>\
             <components><c type=\"29\"><object i=\"-1\"/></c><c type=\"58\"><object n=\"top\"/></c></components></group>",
        );
        assert_eq!((c.root.components.len(), c.root.bridges.len(), c.root.groups.len()), (2, 1, 2));
        assert_eq!((c.root.groups[0].components[0].kind, c.root.groups[0].groups[0].components[0].kind, c.root.groups[1].components[0].kind), (40, 33, 16));
        let order: Vec<u32> = c.root.parts().iter().map(|p| p.kind).collect();
        assert_eq!(order, [29, 58, 2, 40, 33, 16]);
        let labels: Vec<&str> = c.root.properties().iter().map(|p| p.property().unwrap().0).collect();
        assert_eq!(labels, ["top", "deep"]);
        // Something else among the groups leaves a doubt, which the
        // layout of the state refuses.
        let odd = chip("<group><groups><h/></groups></group>");
        assert_eq!(odd.state().unwrap_err(), "a microprocessor has a <h> among its groups");
    }

    #[test]
    fn numbers_and_texts_are_taken_as_the_original_takes_them() {
        let tag = |attributes: &str| format!("<a {attributes}/>");
        let read = |attributes: &str, name: &str| {
            let text = tag(attributes);
            let tags = crate::xml::tags(&text).unwrap();
            (float(&tags[0], name, 7.0), integer(&tags[0], name, 7))
        };
        assert_eq!(read("v=\"2.5\"", "v"), (2.5, 2));
        assert_eq!(read("v=\" -3e2x\"", "v"), (-300.0, -3));
        assert_eq!(read("v=\".5\"", "v"), (0.5, 0));
        assert_eq!(read("v=\"5.\"", "v"), (5.0, 5));
        assert_eq!(read("v=\"1e\"", "v"), (1.0, 1));
        assert_eq!(read("v=\"abc\"", "v"), (0.0, 0));
        assert_eq!(read("v=\"\"", "v"), (0.0, 0));
        assert_eq!(read("w=\"1\"", "v"), (7.0, 7));
        assert_eq!(read("v=\"4294967295\"", "v").1 as u32 as i32, -1);
        assert_eq!(read("v=\"99999999999999999999\"", "v").1, i64::MAX);
        assert_eq!(unescape("a &amp;&amp; b &lt;&#62; &quot;c&apos; &#x41;&#10;& &bogus; &#xZZ; &"), "a && b <> \"c' A\n& &bogus; &#xZZ; &");
        // A text ends after 8 192 bytes, a script's in the middle of a
        // character if need be.
        let long = format!("<microprocessor_definition><group><components><c type=\"56\"><object script=\"{0}\"/></c>\
            <c type=\"58\"><object v=\"{0}\"/></c></components></group></microprocessor_definition>", "é".repeat(5000));
        let c = chips_in(&long).unwrap().remove(0);
        assert!(matches!(&c.root.components[0].settings, Settings::Script(s) if s.len() == 8192));
        assert!(matches!(&c.root.components[1].settings, Settings::Text { value, .. } if value.len() == 8192));
        let odd = long.replace("script=\"", "script=\"x").replace("v=\"", "v=\"x");
        let c = chips_in(&odd).unwrap().remove(0);
        assert!(matches!(&c.root.components[0].settings, Settings::Script(s) if s.len() == 8192));
        assert!(matches!(&c.root.components[1].settings, Settings::Text { value, .. } if value.len() == 8191));
    }
}
