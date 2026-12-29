//! Microprocessors: the small networks of logic a builder draws inside a
//! component, and what running one comes to each tick.
//!
//! As the original runs one (`reference/notes/microprocessor_logic.md`):
//! every input and every output of every part inside holds a value of its
//! own. A tick takes the values of the microprocessor's input connections
//! from the vehicle, lets **every** part's inputs take over what the
//! outputs they are wired to held - the outputs of the tick before - and
//! only then lets the parts work, one after the other in the document's
//! order; last, the output connections hand their values to the vehicle.
//! So a value takes one tick for each part it passes through, whatever
//! order the parts are in, and a part wired to itself sees what it gave
//! the tick before. Nothing cleans numbers that are not numbers.
//!
//! [`plan`] reads what a microprocessor is made of; [`Chip::new`] builds
//! of that what is run. Built once into flat lists: the values by kind,
//! the copies a tick makes as pairs of places, the parts with where their
//! values begin, the steps of every expression. A tick walks them and
//! allocates nothing; only a Lua block ([`sw_script`]) does more.
//!
//! A copy of a microprocessor has everything the original has but what
//! its scripts keep in their variables: those start anew, as they do
//! when the game loads a vehicle it saved.
//!
//! Left out because a server has nothing of them: video and audio. Their
//! places exist so that wiring counts as in the original, and carry
//! nothing; the two switchboxes for them and the tooltips do nothing.
//!
//! Where the original was not read to the end, and what is done here:
//!
//! * when the memory register's reset value becomes its content (its
//!   hook is run by the microprocessor's vt+968, whose caller was not
//!   found): never here; a register starts with what its `memory`
//!   attribute holds, as the original's start (vt+1072) leaves it;
//! * what gives a damaged microprocessor's flicker its period: nothing
//!   here does, and nothing here damages one yet;
//! * a node without a connection inside (`component_id` 0; the original
//!   makes one for old files): it stays unconnected;
//! * groups inside the group: ticked, but nothing in them is wired, as
//!   the original's linking was read.

pub(crate) mod expr;
pub mod plan;
pub mod players;

use std::sync::Arc;

use sw_script::room::{Loading, Room};
use sw_script::{Property, Script};

use crate::hash::HashMap;

/// `--lua-guard` (not the original's): a microcontroller one of whose
/// scripts ran over the time limit has all its scripts stopped.
pub static LUA_GUARD: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// The time one vehicle's scripts may take (`--lua-guard`, not the
/// original's): [`Purse::PAY`] a tick on average and [`Purse::BURST`] at
/// once. Over it, the scripts that did not get their turn keep what they
/// gave last, and are the first to run once the time is paid back, so all
/// of a vehicle's scripts go on, only slower.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Purse {
    /// What the scripts took and is not paid back yet, in microseconds.
    owed: i64,
    /// How many scripts came by in this tick, and the first one whose turn
    /// it is.
    seen: u32,
    turn: u32,
    /// The first script put off in this tick.
    put_off: Option<u32>,
    /// Without `--lua-guard`: only the scripts of mods' parts draw on it,
    /// and may take more.
    wide: bool,
    /// What the scripts took in this tick, and in the one before, if they
    /// all ran in it.
    spent: i64,
    last: Option<i64>,
    /// Of one of [`Purse::parts`]: what is owed with all parts together.
    together: Together,
    /// What it has of the time of its player's vehicles.
    share: players::Share,
}

/// What the parts of a purse owe together: nothing of what a purse is, any
/// two are equal.
#[derive(Debug, Clone, Default)]
struct Together(Option<std::sync::Arc<std::sync::atomic::AtomicI64>>);

impl PartialEq for Together {
    fn eq(&self, _: &Together) -> bool {
        true
    }
}

impl Purse {
    const PAY: i64 = 8_000;
    const BURST: i64 = 24_000;
    /// The same for the scripts of mods' parts without `--lua-guard`: a
    /// whole tick on average, and half a second at once. Any player may
    /// bring them with a vehicle, as many as it has room for, so they are
    /// never without a limit.
    const WIDE_PAY: i64 = 16_000;
    const WIDE_BURST: i64 = 500_000;

    /// A new tick of the vehicle.
    pub fn begin(&mut self, guarded: bool) {
        let all_ran = self.seen != 0 && self.turn == 0 && self.put_off.is_none();
        self.last = Some(std::mem::take(&mut self.spent)).filter(|_| all_ran);
        self.wide = !guarded;
        self.owed = (self.owed - self.share.of(Purse::of(self.wide))[0]).max(0);
        self.turn = self.put_off.take().unwrap_or(0);
        self.seen = 0;
    }

    /// What a vehicle is paid a tick, and what may be owed before the next
    /// script is put off.
    fn of(wide: bool) -> [i64; 2] {
        if wide { [Purse::WIDE_PAY, Purse::WIDE_BURST] } else { [Purse::PAY, Purse::BURST] }
    }

    /// Whether what is owed and `more` leaves room for a script.
    fn has(&self, more: i64) -> bool {
        let own = Purse::of(self.wide);
        self.owes() + more < self.share.of(own)[1] && self.share.has(own[1], more)
    }

    /// What it would take of a tick, to its pay.
    fn wants(&self) -> i64 {
        let pay = Purse::of(self.wide)[0];
        if self.is_behind() { pay } else { self.spent.min(pay) }
    }

    /// Whether every script will get its turn in this tick whatever the
    /// order, even if they take twice as long as in the last one: then the
    /// microprocessors may run side by side, each with one of
    /// [`Purse::parts`].
    pub fn has_room(&self) -> bool {
        self.turn == 0 && self.last.is_some_and(|last| self.has(2 * last))
    }

    /// The purse for each of `count` microprocessors side by side. What one
    /// takes all of them owe: scripts that suddenly take far longer than in
    /// the last tick are put off as they are one after the other, but for
    /// those already begun on the other threads.
    pub fn parts(&self, count: usize) -> Vec<Purse> {
        let together = Together(Some(std::sync::Arc::new(self.owed.into())));
        vec![Purse { wide: self.wide, together, share: self.share.clone(), ..Purse::default() }; count]
    }

    fn owes(&self) -> i64 {
        self.together.0.as_ref().map_or(self.owed, |all| all.load(std::sync::atomic::Ordering::Relaxed))
    }

    /// Takes back the parts of the microprocessors, in their order.
    pub fn take_back(&mut self, part: &Purse) {
        self.owed += part.spent;
        self.spent += part.spent;
        self.put_off = self.put_off.or(part.put_off.map(|one| self.seen + one));
        self.seen += part.seen;
    }

    /// Whether the next script runs in this tick.
    fn lets(&mut self) -> bool {
        let one = self.seen;
        self.seen += 1;
        if one < self.turn || self.put_off.is_some() {
            return false;
        }
        if !self.has(0) {
            self.put_off = Some(one);
        }
        self.put_off.is_none()
    }

    fn took(&mut self, time: std::time::Duration) {
        let time = time.as_micros() as i64;
        self.spent += time;
        self.share.took(time);
        match &self.together.0 {
            Some(all) => _ = all.fetch_add(time, std::sync::atomic::Ordering::Relaxed),
            None => self.owed += time,
        }
    }

    /// What it takes to run something, without the waits for this thread's
    /// turn.
    fn timed(work: impl FnOnce()) -> std::time::Duration {
        let (started, waited) = (std::time::Instant::now(), sw_script::turn::waited());
        work();
        started.elapsed().saturating_sub(sw_script::turn::waited() - waited)
    }

    /// Runs one script outside a microcontroller, a mod's part's: in its
    /// turn where there is a purse.
    pub fn run(purse: Option<&mut Purse>, script: impl FnOnce()) {
        let Some(purse) = purse else { return script() };
        if purse.lets() {
            purse.took(Purse::timed(script));
        }
    }

    #[cfg(test)]
    pub(crate) fn owing(micros: i64) -> Purse {
        Purse { owed: micros, ..Purse::default() }
    }

    /// Whether some script waits for a later tick.
    pub fn is_behind(&self) -> bool {
        self.put_off.is_some()
    }
}

/// The time the pictures of one vehicle may take ([`crate::logic::screens`]):
/// [`Drawing::PAY`] a tick on average and [`Drawing::BURST`] at once, twice
/// that for one that is touched. Always, since the original's server draws
/// none: what this one does for them is not to hold it up. Apart from
/// [`Purse`], so that what a vehicle shows does not slow what it does.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct Drawing {
    /// What is not paid back yet, in microseconds.
    owed: i64,
    /// What they took in this tick, and whether one was put off.
    spent: i64,
    behind: bool,
    share: players::Share,
}

impl Drawing {
    const PAY: i64 = 4_000;
    const BURST: i64 = 24_000;

    /// A new tick of the vehicle.
    pub(crate) fn begin(&mut self) {
        (self.spent, self.behind) = (0, false);
        self.owed = (self.owed - self.share.of([Drawing::PAY, Drawing::BURST])[0]).max(0);
    }

    pub(crate) fn has_room(&mut self, touched: bool) -> bool {
        let own = [Drawing::PAY, if touched { 2 * Drawing::BURST } else { Drawing::BURST }];
        let room = self.owed < self.share.of(own)[1] && self.share.has(own[1], 0);
        self.behind |= !room;
        room
    }

    /// What they would take of a tick, to its pay.
    fn wants(&self) -> i64 {
        if self.behind { Drawing::PAY } else { self.spent.min(Drawing::PAY) }
    }

    /// Runs one script's `onDraw`; how many microseconds it took.
    pub(crate) fn run(&mut self, script: impl FnOnce()) -> u32 {
        let took = Purse::timed(script).as_micros() as u32;
        self.owed += i64::from(took);
        self.spent += i64::from(took);
        self.share.took(took.into());
        took
    }
}

pub use plan::ChipPlan;
use plan::{GroupPlan, PartPlan, Settings, SlotPlan, Source, Value};
pub use sw_script::Composite;

/// No place: an input that nothing is wired to.
const NONE: u32 = u32::MAX;
/// Ticks in a second.
const TICKS: f32 = 60.0;

/// What a part does each tick, with what it is set to. The values it
/// works on are in the microprocessor's lists, from [`Part`]'s places on,
/// in the order [`plan::PartPlan::fields`] gives.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Block {
    /// Tooltips, the video and audio switchboxes, a text property, and
    /// whatever is not known.
    Nothing,
    Not,
    And,
    Or,
    Xor,
    Nand,
    Nor,
    Add,
    Subtract,
    Multiply,
    Divide,
    /// The function blocks: where their steps are among the
    /// microprocessor's, and how many; none when the text is no
    /// expression. The one of three inputs works only when an input
    /// changes.
    Function3 { first: u32, len: u32 },
    Function8 { first: u32, len: u32 },
    Function1 { first: u32, len: u32 },
    FunctionBool { first: u32, len: u32, inputs: u32 },
    Clamp { low: f32, high: f32 },
    Threshold { low: f32, high: f32 },
    Memory { reset: f32 },
    Abs,
    /// A constant, and the number a builder set.
    Number(f32),
    /// The constant "on", and the switch a builder set.
    Switch(bool),
    Greater,
    Less,
    Junction,
    Switchbox,
    Pid { kp: f32, ki: f32, kd: f32 },
    AdvancedPid,
    SrLatch,
    JkFlipFlop,
    /// Ticks to charge and to discharge.
    Capacitor { charge: u32, discharge: u32 },
    /// Ticks on and off.
    Blinker { on: u32, off: u32 },
    PushToToggle,
    /// The channel, counted from 0; negative for "as the input says".
    ReadBool { channel: i32 },
    ReadNumber { channel: i32 },
    WriteBool { channel: u32 },
    WriteNumber { channel: u32 },
    Delta,
    Counter { reset: f32, step: f32, clamps: bool, low: f32, high: f32 },
    Modulo,
    /// How many inputs, the first channel (negative for "as the input
    /// says"), and which of the inputs are wired to anything: only those
    /// are written.
    WriteNumbers { count: u32, offset: i32, wired: u32 },
    WriteBools { count: u32, offset: i32, wired: u32 },
    Equal { epsilon: f32 },
    Pulse { mode: u32 },
    /// The timers: what a tick adds to their time.
    Ton { step: f32 },
    Tof { step: f32 },
    Rto { step: f32 },
    Rtf { step: f32 },
    CompositeSwitchbox,
    NumberToBits,
    BitsToNumber,
    /// Which of the microprocessor's scripts.
    Lua { script: u32 },
}

/// One part inside: what it does, and where what it has begins among the
/// on/off values, the numbers, the counts and the composites.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Part {
    block: Block,
    b: u32,
    f: u32,
    u: u32,
    c: u32,
}

/// The copies a tick makes of the values of one kind, as places in the
/// microprocessor's list of them and in the vehicle's list of slots.
#[derive(Debug, Clone, PartialEq, Default)]
struct Wires {
    /// From a slot of the vehicle into an input connection: slot, inside.
    read: Vec<(u32, u32)>,
    /// Through an input connection: from its inner side to its outer.
    pass_in: Vec<(u32, u32)>,
    /// Into the inputs of the parts, before any part works: from, to.
    pull: Vec<(u32, u32)>,
    /// After the parts have worked, through an output connection: the
    /// output it is wired to (or [`NONE`]), its inner side, its outer.
    pass_out: Vec<(u32, u32, u32)>,
    /// From an output connection into a slot of the vehicle: inside, slot.
    write: Vec<(u32, u32)>,
    /// The vehicle's slots of this kind that are the microprocessor's:
    /// the first, how many take a value from the vehicle, and how many
    /// give one.
    slots: (u32, u32, u32),
}

/// One of a microprocessor's connections to the vehicle's logic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot {
    /// What it carries: 0 on/off, 1 a number, 5 composite.
    pub kind: u32,
    /// Gives a value to the vehicle.
    pub is_output: bool,
    /// Where on the microprocessor a link ends that means it, in voxels
    /// of the microprocessor's own grid.
    pub position: [i32; 3],
}

/// What the state has in a place: which kind of value, and which of them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stored {
    Bool(u32),
    Number(u32),
    Word(u32),
    Composite(u32),
}

/// One microprocessor as it runs.
#[derive(Debug, PartialEq, Default)]
pub struct Chip {
    /// 0 is whole. A damaged one flickers (1) or is dark (more): its
    /// outputs are 0 then, and nothing inside moves.
    pub damage: u32,
    damage_counter: u32,
    /// The length of a flicker; what sets it in the original was not
    /// found.
    flicker_period: u32,
    /// The parts in the order they work in.
    parts: Vec<Part>,
    /// Everything the parts have, by kind.
    bools: Vec<bool>,
    numbers: Vec<f32>,
    words: Vec<u32>,
    composites: Vec<Composite>,
    /// The same as it was before the tick, to tell whether it changed.
    before: (Vec<bool>, Vec<f32>, Vec<u32>, Vec<Composite>),
    /// On/off, numbers, composites.
    wires: [Wires; 3],
    /// The steps of all expressions.
    program: Vec<expr::Op>,
    scripts: Vec<Script>,
    slots: Vec<Slot>,
    /// What is inside, in the order of the vehicle's state.
    state: Vec<Stored>,
    /// For tracing: of each of [`Chip::state`], the part's place in
    /// [`Chip::parts`], or the connection's kind with [`BRIDGE`] set.
    owners: Vec<u32>,
    /// For tracing: the name of each of [`Chip::state`].
    names: Vec<&'static str>,
    /// Where the on/off value of each video switchbox of the group itself
    /// is, in the parts' order ([`Chip::video_switch`]).
    video_switches: Vec<u32>,
    /// The same of the audio switchboxes ([`Chip::audio_switch`]).
    audio_switches: Vec<u32>,
    /// Whether its last tick found it damaged and dark.
    dark: bool,
}

/// A copy is another vehicle's: its scripts begin anew ([`Script::again`]).
impl Clone for Chip {
    fn clone(&self) -> Chip {
        self.again(&Default::default(), &Default::default())
    }
}

/// The microprocessors of one vehicle. The scripts of a copy of them share
/// what those of one vehicle may take, as they do when they are first
/// loaded.
#[derive(Debug, PartialEq, Default)]
pub(crate) struct Chips(pub(crate) Vec<Chip>);

impl Clone for Chips {
    fn clone(&self) -> Chips {
        let (room, loading) = Default::default();
        Chips(self.0.iter().map(|chip| chip.again(&room, &loading)).collect())
    }
}

impl std::ops::Deref for Chips {
    type Target = Vec<Chip>;

    fn deref(&self) -> &Vec<Chip> {
        &self.0
    }
}

impl std::ops::DerefMut for Chips {
    fn deref_mut(&mut self) -> &mut Vec<Chip> {
        &mut self.0
    }
}

/// A script block's script before it is loaded ([`Chip::new_without_scripts`]).
#[derive(Debug, Clone)]
pub struct ScriptLoad {
    text: Vec<u8>,
    properties: std::sync::Arc<[Property]>,
}

impl ScriptLoad {
    /// Loads it: runs its text once ([`Script::within`]).
    pub fn load(&self, room: &Arc<Room>, loading: &Loading) -> Script {
        let _z = crate::prof::zone(crate::prof::Zone::ReadLua);
        Script::within(&self.text, self.properties.clone(), room, loading)
    }
}

/// Marks a connection in [`Chip::owners`].
const BRIDGE: u32 = 1 << 31;

/// A part as it is being built: its inputs and outputs in their order,
/// each with what it holds and where.
struct Laid {
    inputs: Vec<(Value, u32)>,
    outputs: Vec<(Value, u32)>,
}

impl Chip {
    /// Builds a microprocessor, as the original does when a vehicle is
    /// put into the world: the parts with their settings, the wiring by
    /// the parts' ids, the connections to the vehicle in the order of the
    /// nodes, every expression turned into steps and every script loaded
    /// and run once.
    pub fn new(plan: &ChipPlan) -> Chip {
        Chip::build(plan, None)
    }

    /// [`Chip::new`] with its scripts not yet loaded: their texts and
    /// properties, in the order [`Chip::new`] would load them, to be loaded
    /// elsewhere (side by side, [`ScriptLoad::load`]) and given back with
    /// [`Chip::give_scripts`]. Loading a script needs nothing but its text
    /// and properties, so the chip comes out as [`Chip::new`] makes it.
    pub fn new_without_scripts(plan: &ChipPlan) -> (Chip, Vec<ScriptLoad>) {
        let mut later = Vec::new();
        let chip = Chip::build(plan, Some(&mut later));
        (chip, later)
    }

    /// The scripts [`Chip::new_without_scripts`] left out, loaded, in its
    /// order.
    pub fn give_scripts(&mut self, scripts: Vec<Script>) {
        debug_assert!(self.scripts.is_empty());
        self.scripts = scripts;
    }

    fn build(plan: &ChipPlan, mut later: Option<&mut Vec<ScriptLoad>>) -> Chip {
        let mut chip = Chip::default();
        let slots = plan.slots();
        chip.slots = slots.iter().map(|s| Slot { kind: s.kind, is_output: s.is_output, position: s.position }).collect();
        for (kind, wires) in [0, 1, 5].into_iter().zip(&mut chip.wires) {
            let count = |is_output: bool| slots.iter().filter(|s| s.kind == kind && s.is_output == is_output).count() as u32;
            wires.slots = (0, count(false), count(true));
        }
        // What a script may ask for, in the order it is looked up in.
        let properties: std::sync::Arc<[Property]> = plan
            .root
            .properties()
            .iter()
            .filter_map(|part| part.property())
            .map(|(label, number, text, on)| Property { label: label.to_owned(), number, text: text.to_owned(), on })
            .collect();
        let (components, bridges) = chip.lay(&plan.root, &properties, &mut later);
        let switches = |kind: u32| {
            let of_kind = plan.root.components.iter().zip(&components).filter(move |(part, _)| part.kind == kind);
            of_kind.map(|(_, laid)| laid.inputs.iter().find(|(holds, _)| *holds == Value::Bool).map_or(NONE, |(_, place)| *place)).collect()
        };
        chip.video_switches = switches(plan::VIDEO_SWITCHBOX);
        chip.audio_switches = switches(plan::AUDIO_SWITCHBOX);

        // The wiring, of the group itself only. An input takes from the
        // first part of the id it names that has such an output - parts
        // before connections - if that output holds what the input does.
        let root = &plan.root;
        // Each id's parts, then its connections, in their order: what a
        // walk over all of them for every input would meet first, found
        // without the walk (a microprocessor of thousands of parts made
        // that walk quadratic: seconds for one ship).
        let mut by_id: HashMap<u32, Vec<&Laid>> = HashMap::default();
        for (part, laid) in root.components.iter().zip(&components).chain(root.bridges.iter().zip(&bridges)) {
            by_id.entry(part.id).or_default().push(laid);
        }
        let source = |from: Source, holds: Value| -> u32 {
            let found = by_id.get(&from.component_id).and_then(|all| all.iter().find(|laid| (from.node_index as usize) < laid.outputs.len()));
            match found.map(|laid| laid.outputs[from.node_index as usize]) {
                Some((value, place)) if value == holds && from.component_id != 0 => place,
                _ => NONE,
            }
        };
        for (part, laid) in root.components.iter().zip(&components) {
            for (from, (holds, to)) in part.inputs.iter().zip(&laid.inputs) {
                let place = source(*from, *holds);
                if let (false, Some(wires)) = (from.disabled || place == NONE, chip.wires_of(*holds)) {
                    wires.pull.push((place, *to));
                }
            }
        }
        // Which connection each node is for, and with it which slot: the
        // n-th node of a direction whose connection holds a kind of value
        // gets the n-th slot of that direction and kind.
        let mut bound: Vec<[Option<u32>; 2]> = vec![[None; 2]; bridges.len()];
        let mut taken = [[0usize; 3]; 2];
        // The first connection of each id.
        let mut first_bridge: HashMap<u32, usize> = HashMap::default();
        for (k, b) in root.bridges.iter().enumerate() {
            first_bridge.entry(b.id).or_insert(k);
        }
        for node in &plan.nodes {
            let bridge = first_bridge.get(&node.component_id).copied().filter(|_| node.component_id != 0);
            let (true, Some(bridge)) = (plan.is_valid(node), bridge) else { continue };
            let gives = usize::from(node.mode != 1);
            let side = if gives == 1 { bridges[bridge].outputs.first() } else { bridges[bridge].inputs.first() };
            let Some((kind, which)) = side.and_then(|(holds, _)| Some(match holds {
                Value::Bool => (0, 0),
                Value::Number => (1, 1),
                Value::Composite => (5, 2),
                _ => return None,
            })) else {
                continue;
            };
            let nth = taken[gives][which];
            taken[gives][which] += 1;
            // Its place among the slots of its kind, those that take
            // first.
            let of_kind = |s: &&SlotPlan| s.kind == kind && s.is_output == (gives == 1);
            let takers = chip.wires[which].slots.1;
            bound[bridge][gives] = slots.iter().filter(of_kind).nth(nth).map(|_| nth as u32 + if gives == 1 { takers } else { 0 });
        }
        for ((part, laid), bound) in root.bridges.iter().zip(&bridges).zip(&bound) {
            let (Some((holds, inner)), Some((_, outer))) = (laid.inputs.first(), laid.outputs.first()) else { continue };
            let from = source(part.inputs[0], *holds);
            let Some(wires) = chip.wires_of(*holds) else { continue };
            if let Some(slot) = bound[0] {
                wires.read.push((slot, *inner));
            }
            match part.kind % 2 {
                0 => wires.pass_in.push((*inner, *outer)),
                _ => wires.pass_out.push((from, *inner, *outer)),
            }
            if let Some(slot) = bound[1] {
                wires.write.push((*outer, slot));
            }
        }
        chip.before = (chip.bools.clone(), chip.numbers.clone(), chip.words.clone(), chip.composites.clone());
        chip
    }

    /// The lists of copies for a kind of value; none for video and audio.
    fn wires_of(&mut self, holds: Value) -> Option<&mut Wires> {
        match holds {
            Value::Bool => Some(&mut self.wires[0]),
            Value::Number => Some(&mut self.wires[1]),
            Value::Composite => Some(&mut self.wires[2]),
            _ => None,
        }
    }

    /// Gives every part of a group its places, in the order of the
    /// state: the group's parts, its connections, then the groups in it.
    /// Returns the group's own parts and connections.
    fn lay(&mut self, group: &GroupPlan, properties: &std::sync::Arc<[Property]>, later: &mut Option<&mut Vec<ScriptLoad>>) -> (Vec<Laid>, Vec<Laid>) {
        let mut components = Vec::with_capacity(group.components.len());
        for plan in &group.components {
            let part = Part { block: Block::Nothing, b: self.bools.len() as u32, f: self.numbers.len() as u32, u: self.words.len() as u32, c: self.composites.len() as u32 };
            components.push(self.lay_part(plan));
            self.owners.resize(self.state.len(), self.parts.len() as u32);
            let block = self.block(plan, &part, properties, later);
            self.parts.push(Part { block, ..part });
        }
        let bridges = group
            .bridges
            .iter()
            .map(|plan| {
                let laid = self.lay_part(plan);
                self.owners.resize(self.state.len(), BRIDGE | plan.kind);
                laid
            })
            .collect();
        for inner in &group.groups {
            self.lay(inner, properties, later);
        }
        (components, bridges)
    }

    fn lay_part(&mut self, plan: &PartPlan) -> Laid {
        let mut laid = Laid { inputs: Vec::new(), outputs: Vec::new() };
        for field in plan.fields().unwrap_or_default() {
            let place = match field.value {
                Value::Bool => {
                    self.bools.push(false);
                    self.state.push(Stored::Bool(self.bools.len() as u32 - 1));
                    self.bools.len() as u32 - 1
                }
                Value::Number => {
                    self.numbers.push(0.0);
                    self.state.push(Stored::Number(self.numbers.len() as u32 - 1));
                    self.numbers.len() as u32 - 1
                }
                Value::Word => {
                    self.words.push(0);
                    self.state.push(Stored::Word(self.words.len() as u32 - 1));
                    self.words.len() as u32 - 1
                }
                Value::Composite => {
                    self.composites.push(Composite::default());
                    self.state.push(Stored::Composite(self.composites.len() as u32 - 1));
                    self.composites.len() as u32 - 1
                }
                Value::Video | Value::Audio => NONE,
            };
            if place != NONE {
                self.names.push(field.name);
            }
            if field.is_input() {
                laid.inputs.push((field.value, place));
            } else if field.is_output() {
                laid.outputs.push((field.value, place));
            }
        }
        laid
    }

    /// What a part does, with what its hooks do when a vehicle is put
    /// into the world: an expression is turned into steps and run once
    /// with nothing coming in, a memory register takes its content, a
    /// script is loaded.
    fn block(&mut self, plan: &PartPlan, part: &Part, properties: &std::sync::Arc<[Property]>, later: &mut Option<&mut Vec<ScriptLoad>>) -> Block {
        let (b, f) = (part.b as usize, part.f as usize);
        let low_high = |min: f32, max: f32| (if min < max { min } else { max }, if min > max { min } else { max });
        match (plan.kind, &plan.settings) {
            (0, _) => Block::Not,
            (1, _) => Block::And,
            (2, _) => Block::Or,
            (3, _) => Block::Xor,
            (4, _) => Block::Nand,
            (5, _) => Block::Nor,
            (6, _) => Block::Add,
            (7, _) => Block::Subtract,
            (8, _) => Block::Multiply,
            (9, _) => Block::Divide,
            (10 | 36 | 45, Settings::Expression(text)) => {
                let (first, len) = expr::numeric(text, &mut self.program).unwrap_or((0, 0));
                let inputs = match plan.kind {
                    10 => 3,
                    36 => 8,
                    _ => 1,
                };
                if len > 0 {
                    self.numbers[f + inputs] = expr::number(&self.program[first as usize..][..len as usize], &[0.0; 8]);
                }
                match plan.kind {
                    10 => {
                        // What it last worked on: nothing yet, so the
                        // first tick finds its inputs changed.
                        self.numbers[f + 4..f + 7].fill(f32::MAX);
                        Block::Function3 { first, len }
                    }
                    36 => Block::Function8 { first, len },
                    _ => Block::Function1 { first, len },
                }
            }
            (46 | 47, Settings::Expression(text)) => {
                let (first, len) = expr::boolean(text, &mut self.program).unwrap_or((0, 0));
                let inputs = if plan.kind == 46 { 4 } else { 8 };
                if len > 0 {
                    self.bools[b + inputs] = expr::truth(&self.program[first as usize..][..len as usize], &[false; 8]);
                }
                Block::FunctionBool { first, len, inputs: inputs as u32 }
            }
            (11, Settings::Range { min, max }) => {
                let (low, high) = low_high(*min, *max);
                Block::Clamp { low, high }
            }
            (12, Settings::Range { min, max }) => {
                let (low, high) = low_high(*min, *max);
                Block::Threshold { low, high }
            }
            (13, Settings::Memory { reset, memory }) => {
                // Put into the world, the original runs every part's
                // slot 7 (`sub_1402A5430` -> `sub_1402A04C0`, vt+56), which
                // for the register shows what it holds: `out1 = memory`
                // (0x140288680). Its reset hook (slot 6, `memory = r`) is
                // not run there, only by the microprocessor's vt+968.
                self.numbers[f + 2] = *memory;
                self.numbers[f + 1] = *memory;
                Block::Memory { reset: *reset }
            }
            (14, _) => Block::Abs,
            (15, Settings::Constant(n)) => Block::Number(*n),
            (16, _) => Block::Switch(true),
            (17, _) => Block::Greater,
            (18, _) => Block::Less,
            (19 | 20 | 34, _) => Block::Number(plan.number().unwrap_or(0.0)),
            (21, _) => Block::Junction,
            (22, _) => Block::Switchbox,
            (23, Settings::Pid { kp, ki, kd }) => Block::Pid { kp: *kp, ki: *ki, kd: *kd },
            (24, _) => Block::SrLatch,
            (25, _) => Block::JkFlipFlop,
            (26, Settings::Times { first, second }) => {
                Block::Capacitor { charge: whole(first * TICKS) as u32, discharge: whole(second * TICKS) as u32 }
            }
            (27, Settings::Times { first, second }) => {
                Block::Blinker { on: whole(first * TICKS) as u32, off: whole(second * TICKS) as u32 }
            }
            (28, _) => Block::PushToToggle,
            (29, Settings::Channel(i)) => Block::ReadBool { channel: *i },
            (30, Settings::Channel(i)) => Block::WriteBool { channel: *i as u32 & 31 },
            (31, Settings::Channel(i)) => Block::ReadNumber { channel: *i },
            (32, Settings::Channel(i)) => Block::WriteNumber { channel: *i as u32 & 31 },
            (33, Settings::Toggle { value, .. }) => Block::Switch(*value),
            (35, _) => Block::Delta,
            (37, Settings::Counter { reset, step, mode, min, max }) => {
                let (low, high) = low_high(*min, *max);
                Block::Counter { reset: *reset, step: *step, clamps: *mode == 1, low, high }
            }
            (38, _) => Block::Modulo,
            (39, _) => Block::AdvancedPid,
            (40 | 41, Settings::Large { count, offset }) => {
                // The first input is the composite passed through.
                let count = (*count).min(32);
                let wired = (0..count).filter(|k| plan.inputs[1 + *k as usize].component_id != 0).fold(0u32, |all, k| all | 1u32 << k);
                match plan.kind {
                    40 => Block::WriteNumbers { count, offset: *offset, wired },
                    _ => Block::WriteBools { count, offset: *offset, wired },
                }
            }
            (42, Settings::Epsilon(epsilon)) => Block::Equal { epsilon: *epsilon },
            (48, Settings::Mode(mode)) => Block::Pulse { mode: *mode },
            (49..=52, Settings::Mode(unit)) => {
                let step = if *unit != 0 { 1.0 } else { 1.0 / TICKS };
                match plan.kind {
                    49 => Block::Ton { step },
                    50 => Block::Tof { step },
                    51 => Block::Rto { step },
                    _ => Block::Rtf { step },
                }
            }
            (53, _) => Block::CompositeSwitchbox,
            (54, _) => Block::NumberToBits,
            (55, _) => Block::BitsToNumber,
            (56, Settings::Script(text)) => match later {
                Some(later) => {
                    later.push(ScriptLoad { text: text.clone(), properties: properties.clone() });
                    Block::Lua { script: later.len() as u32 - 1 }
                }
                None => {
                    let _z = crate::prof::zone(crate::prof::Zone::ReadLua);
                    self.scripts.push(Script::new(text, properties.clone()));
                    Block::Lua { script: self.scripts.len() as u32 - 1 }
                }
            },
            _ => Block::Nothing,
        }
    }

    /// The connections to the vehicle's logic, in the order of the
    /// vehicle's state: on/off in and out, numbers in and out, composites
    /// in and out.
    pub fn slots(&self) -> &[Slot] {
        &self.slots
    }

    /// How many slots of the vehicle the microprocessor has of each kind:
    /// on/off, numbers, composites. Those that take a value come first.
    pub fn slot_counts(&self) -> [usize; 3] {
        [0, 1, 2].map(|kind| (self.wires[kind].slots.1 + self.wires[kind].slots.2) as usize)
    }

    /// Says where in the vehicle's lists of values the microprocessor's
    /// slots are: the first of each kind, the others following it. To be
    /// said once, before the first tick.
    pub fn place(&mut self, first: [u32; 3]) {
        for (wires, first) in self.wires.iter_mut().zip(first) {
            wires.slots.0 += first;
            wires.read.iter_mut().for_each(|(slot, _)| *slot += first);
            wires.write.iter_mut().for_each(|(_, slot)| *slot += first);
        }
    }

    /// Where its first slot of each kind is in the vehicle's lists of
    /// values (on/off, numbers, composites), as [`Chip::place`] said; the
    /// others follow in the order of [`Chip::slots`].
    pub fn places(&self) -> [u32; 3] {
        [0, 1, 2].map(|kind| self.wires[kind].slots.0)
    }

    /// For tracing: the numbers inside that are no number now, each with
    /// the part it belongs to (its place in the working order, what it
    /// is) and which of the part's numbers or composite channels it is.
    pub fn no_numbers(&self) -> Vec<String> {
        let mut found = Vec::new();
        for (i, v) in self.numbers.iter().enumerate().filter(|(_, v)| !v.is_finite()) {
            let owner = self.parts.iter().enumerate().filter(|(_, p)| p.f as usize <= i).max_by_key(|(_, p)| p.f);
            found.push(match owner {
                Some((n, p)) => format!("part {n} {:?} number {} is {v}", p.block, i - p.f as usize),
                None => format!("number {i} is {v}"),
            });
        }
        for (i, c) in self.composites.iter().enumerate() {
            let Some(channel) = c.numbers.iter().position(|v| !v.is_finite()) else { continue };
            let owner = self.parts.iter().enumerate().filter(|(_, p)| p.c as usize <= i).max_by_key(|(_, p)| p.c);
            found.push(match owner {
                Some((n, p)) => format!("part {n} {:?} composite {} channel {channel} is {}", p.block, i - p.c as usize, c.numbers[channel]),
                None => format!("composite {i} channel {channel}"),
            });
        }
        found
    }

    /// For checking against the original's state: takes the values of
    /// everything inside from the microprocessor's stretch of a state
    /// block (as [`Chip::write_state`] writes it), lets every part work
    /// once on them without taking anything over, and returns the
    /// stretch of the inside as it is then. A part that keeps nothing
    /// of its own gives the outputs the block holds when it computes as
    /// the original does. The scripts are those of a copy, started anew.
    pub fn rework(&self, state: &[u8]) -> Option<Vec<u8>> {
        self.rework_times(state, 1)
    }

    /// The same with the parts working `times` times, their inputs held.
    pub fn rework_times(&self, state: &[u8], times: usize) -> Option<Vec<u8>> {
        if state.len() != self.state_len() {
            return None;
        }
        let mut copy = self.clone();
        let mut at = 0;
        for stored in &copy.state {
            match *stored {
                Stored::Bool(i) => {
                    copy.bools[i as usize] = state[at] != 0;
                    at += 1;
                }
                Stored::Number(i) => {
                    copy.numbers[i as usize] = f32::from_le_bytes(state[at..at + 4].try_into().unwrap());
                    at += 4;
                }
                Stored::Word(i) => {
                    copy.words[i as usize] = u32::from_le_bytes(state[at..at + 4].try_into().unwrap());
                    at += 4;
                }
                Stored::Composite(i) => {
                    let value = &mut copy.composites[i as usize];
                    value.bools = u32::from_le_bytes(state[at..at + 4].try_into().unwrap());
                    for (n, number) in value.numbers.iter_mut().enumerate() {
                        *number = f32::from_le_bytes(state[at + 4 + 4 * n..at + 8 + 4 * n].try_into().unwrap());
                    }
                    at += 132;
                }
            }
        }
        let Chip { parts, bools, numbers, words, composites, program, scripts, .. } = &mut copy;
        for _ in 0..times {
            work(parts, bools, numbers, words, composites, program, scripts, None);
        }
        let mut out = state.to_vec();
        copy.write_inside(&mut out);
        Some(out)
    }

    /// For tracing: what each stretch of [`Chip::write_state`]'s output
    /// is, in its order: the part it belongs to (its place in the working
    /// order and what it is, or a connection), and its length in bytes.
    pub fn state_labels(&self) -> Vec<(String, usize)> {
        let mut labels: Vec<(String, usize)> = Vec::new();
        for ((stored, owner), name) in self.state.iter().zip(&self.owners).zip(&self.names) {
            let (kind, len) = match stored {
                Stored::Bool(_) => ("b", 1),
                Stored::Number(_) => ("f", 4),
                Stored::Word(_) => ("u", 4),
                Stored::Composite(_) => ("c", 132),
            };
            let who = match owner {
                o if o & BRIDGE != 0 => format!("bridge{}", o & !BRIDGE),
                o => format!("part{o} {:?}", self.parts[*o as usize].block),
            };
            labels.push((format!("{who} {kind} {name}"), len));
        }
        labels.push(("damage".into(), 4));
        let [b, f, c] = self.slot_counts();
        labels.extend((0..b).map(|_| ("slot bool".to_owned(), 5)));
        labels.extend((0..f).map(|_| ("slot number".to_owned(), 8)));
        labels.extend((0..c).map(|_| ("slot composite".to_owned(), 136)));
        labels.push(("damage_counter".into(), 4));
        labels
    }

    /// What each Lua block inside was given in the last tick: the
    /// composite it reads with `input`, in the order of [`Chip::scripts`].
    pub fn script_inputs(&self) -> Vec<Composite> {
        self.parts.iter().filter(|p| matches!(p.block, Block::Lua { .. })).map(|p| self.composites[p.c as usize]).collect()
    }

    /// The scripts of the Lua blocks inside, in the parts' order.
    pub fn scripts(&self) -> &[Script] {
        &self.scripts
    }

    /// A copy whose scripts share `room` and `loading` with others.
    fn again(&self, room: &Arc<Room>, loading: &Loading) -> Chip {
        Chip {
            damage: self.damage,
            damage_counter: self.damage_counter,
            flicker_period: self.flicker_period,
            parts: self.parts.clone(),
            bools: self.bools.clone(),
            numbers: self.numbers.clone(),
            words: self.words.clone(),
            composites: self.composites.clone(),
            before: self.before.clone(),
            wires: self.wires.clone(),
            program: self.program.clone(),
            scripts: self.scripts.iter().map(|script| script.again(room, loading)).collect(),
            slots: self.slots.clone(),
            state: self.state.clone(),
            owners: self.owners.clone(),
            names: self.names.clone(),
            video_switches: self.video_switches.clone(),
            audio_switches: self.audio_switches.clone(),
            dark: self.dark,
        }
    }

    /// Calls the `onDraw` of one of [`Chip::scripts`] ([`Script::draw`]);
    /// a microprocessor that is damaged draws nothing.
    pub fn draw(&mut self, script: u32, [width, height]: [u32; 2]) {
        if self.damage != 0 {
            return;
        }
        if let Some(script) = self.scripts.get_mut(script as usize) {
            script.draw(width, height);
        }
    }

    /// Whether the n-th video switchbox of the group itself passes its
    /// first input on (else its second).
    pub fn video_switch(&self, n: u32) -> bool {
        self.video_switches.get(n as usize).and_then(|place| self.bools.get(*place as usize)).copied().unwrap_or(false)
    }

    /// The same of the n-th audio switchbox.
    pub fn audio_switch(&self, n: u32) -> bool {
        self.audio_switches.get(n as usize).and_then(|place| self.bools.get(*place as usize)).copied().unwrap_or(false)
    }

    /// Whether it was damaged and dark in its last tick.
    pub fn is_dark(&self) -> bool {
        self.dark
    }

    /// How many parts work each tick, and how many values they have
    /// between them.
    pub fn size(&self) -> (usize, usize) {
        (self.parts.len(), self.bools.len() + self.numbers.len() + self.words.len() + self.composites.len())
    }

    /// One tick, with the vehicle's slots: their values by kind, the
    /// microprocessor's among them where [`Chip::place`] said. Returns
    /// whether anything of its state or of its output slots is other than
    /// before.
    pub fn tick(&mut self, bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite]) -> bool {
        self.tick_within(bools, numbers, composites, None)
    }

    pub(crate) fn has_scripts(&self) -> bool {
        !self.scripts.is_empty()
    }

    /// [`Chip::tick`], its scripts within a vehicle's [`Purse`].
    pub fn tick_within(&mut self, bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite], purse: Option<&mut Purse>) -> bool {
        let changed = self.run::<true>(bools, numbers, composites, purse);
        self.hand_out::<true>(bools, numbers, composites) | changed
    }

    /// The first half of a tick: everything inside works on what the
    /// vehicle's slots hold. It only reads them, so a vehicle's
    /// microprocessors can do it side by side; what comes out goes into the
    /// slots with [`Chip::hand_out`]. With `TELL`, whether anything inside
    /// is other than before.
    pub(crate) fn run<const TELL: bool>(&mut self, bools: &[bool], numbers: &[f32], composites: &[Composite], purse: Option<&mut Purse>) -> bool {
        let mut runs = self.damage == 0;
        if self.damage == 1 {
            // Flickering, in the lamp's pattern.
            self.damage_counter += 1;
            let (n, period) = (self.damage_counter, self.flicker_period);
            if n > period + 5 * (period % 5 + 2) {
                self.damage_counter = 0;
            }
            runs = n <= period + 5;
        }
        self.dark = !runs;
        if !runs {
            return self.damage == 1;
        }
        let Chip { parts, bools: b, numbers: f, words: u, composites: c, before, wires, program, scripts, .. } = self;
        let (b, f, u, c) = (b.as_mut_slice(), f.as_mut_slice(), u.as_mut_slice(), c.as_mut_slice());
        let program: &[expr::Op] = program;
        if TELL {
            before.0.copy_from_slice(b);
            before.1.copy_from_slice(f);
            before.2.copy_from_slice(u);
            before.3.copy_from_slice(c);
        }
        wires[0].take_in(bools, b);
        wires[1].take_in(numbers, f);
        wires[2].take_in(composites, c);
        work(parts, b, f, u, c, program, scripts, purse);
        wires[0].pass_out(b);
        wires[1].pass_out(f);
        wires[2].pass_out(c);
        TELL && (differs(b, &before.0) || differs(f, &before.1) || differs(u, &before.2) || differs(c, &before.3))
    }

    /// The second half of a tick: what came out of [`Chip::run`] into the
    /// vehicle's slots - nothing, of a dark one. With `TELL`, whether a
    /// slot is other than before.
    pub(crate) fn hand_out<const TELL: bool>(&self, bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite]) -> bool {
        if self.dark {
            return clear(&self.wires[0], bools) | clear(&self.wires[1], numbers) | clear(&self.wires[2], composites);
        }
        self.wires[0].give_out::<_, TELL>(&self.bools, bools)
            | self.wires[1].give_out::<_, TELL>(&self.numbers, numbers)
            | self.wires[2].give_out::<_, TELL>(&self.composites, composites)
    }

    /// How long the microprocessor's state is in a vehicle's state block.
    pub fn state_len(&self) -> usize {
        let inside: usize = self.state.iter().map(|stored| match stored {
            Stored::Bool(_) => 1,
            Stored::Number(_) | Stored::Word(_) => 4,
            Stored::Composite(_) => 132,
        }).sum();
        let [bools, numbers, composites] = self.slot_counts();
        inside + 4 + 5 * bools + 8 * numbers + 136 * composites + 4
    }

    /// Writes the values of everything inside, from the front of
    /// `state`; returns how many bytes that is.
    fn write_inside(&self, state: &mut [u8]) -> usize {
        let mut end = 0;
        for stored in &self.state {
            match *stored {
                Stored::Bool(place) => {
                    state[end] = u8::from(self.bools[place as usize]);
                    end += 1;
                }
                Stored::Number(place) => {
                    state[end..end + 4].copy_from_slice(&self.numbers[place as usize].to_le_bytes());
                    end += 4;
                }
                Stored::Word(place) => {
                    state[end..end + 4].copy_from_slice(&self.words[place as usize].to_le_bytes());
                    end += 4;
                }
                Stored::Composite(place) => {
                    let value = &self.composites[place as usize];
                    state[end..end + 4].copy_from_slice(&value.bools.to_le_bytes());
                    for (n, number) in value.numbers.iter().enumerate() {
                        state[end + 4 + 4 * n..end + 8 + 4 * n].copy_from_slice(&number.to_le_bytes());
                    }
                    end += 132;
                }
            }
        }
        end
    }

    /// Writes the microprocessor's state as a vehicle's state block has
    /// it (`reference/notes/vehicle_state_layout.md`, 3.4): everything
    /// inside, the damage, the slots, the flicker's count. `state` is
    /// the microprocessor's stretch of the block and has to be of
    /// [`Chip::state_len`], or nothing is written; the slots' values are
    /// the vehicle's. Whether a slot is connected in the editor, which
    /// stands in front of its value, is left as it is.
    pub fn write_state(&self, state: &mut [u8], bools: &[bool], numbers: &[f32], composites: &[Composite]) {
        if state.len() != self.state_len() {
            return;
        }
        let mut end = self.write_inside(state);
        let mut put = |bytes: &[u8]| {
            state[end..end + bytes.len()].copy_from_slice(bytes);
            end += bytes.len();
        };
        put(&self.damage.to_le_bytes());
        let mine = |wires: &Wires| wires.slots.0 as usize..(wires.slots.0 + wires.slots.1 + wires.slots.2) as usize;
        for value in &bools[mine(&self.wires[0])] {
            end += 4;
            state[end] = u8::from(*value);
            end += 1;
        }
        for value in &numbers[mine(&self.wires[1])] {
            end += 4;
            state[end..end + 4].copy_from_slice(&value.to_le_bytes());
            end += 4;
        }
        for value in &composites[mine(&self.wires[2])] {
            end += 4;
            state[end..end + 4].copy_from_slice(&value.bools.to_le_bytes());
            for (n, number) in value.numbers.iter().enumerate() {
                state[end + 4 + 4 * n..end + 8 + 4 * n].copy_from_slice(&number.to_le_bytes());
            }
            end += 132;
        }
        state[end..end + 4].copy_from_slice(&self.damage_counter.to_le_bytes());
    }

    /// The other way about: what is inside, the damage, the slots and the
    /// flicker's count as a state of the same microprocessor has them.
    pub fn read_state(&mut self, state: &[u8], bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite]) {
        use crate::state::{composite_at, f32_at, u32_at};
        if state.len() != self.state_len() {
            return;
        }
        let mut at = 0;
        for stored in &self.state {
            at += match *stored {
                Stored::Bool(place) => {
                    self.bools[place as usize] = state[at] != 0;
                    1
                }
                Stored::Number(place) => {
                    self.numbers[place as usize] = f32_at(state, at);
                    4
                }
                Stored::Word(place) => {
                    self.words[place as usize] = u32_at(state, at);
                    4
                }
                Stored::Composite(place) => {
                    self.composites[place as usize] = composite_at(state, at);
                    132
                }
            };
        }
        self.damage = u32_at(state, at);
        at += 4;
        let mine = |wires: &Wires| wires.slots.0 as usize..(wires.slots.0 + wires.slots.1 + wires.slots.2) as usize;
        for value in &mut bools[mine(&self.wires[0])] {
            *value = state[at + 4] != 0;
            at += 5;
        }
        for value in &mut numbers[mine(&self.wires[1])] {
            *value = f32_at(state, at + 4);
            at += 8;
        }
        for value in &mut composites[mine(&self.wires[2])] {
            *value = composite_at(state, at + 4);
            at += 136;
        }
        self.damage_counter = u32_at(state, at);
    }
}

/// What the parts do in a tick, one after the other, on the values they
/// have (their inputs already taken over).
#[allow(clippy::too_many_arguments)]
fn work(parts: &[Part], b: &mut [bool], f: &mut [f32], u: &mut [u32], c: &mut [Composite], program: &[expr::Op], scripts: &mut [Script], mut purse: Option<&mut Purse>) {
    let steps = |first: u32, len: u32| steps_of(program, first, len);
    for part in parts.iter() {
        match part.block {
            Block::Nothing => {}
            Block::Not => {
                let [in1, out1] = at(b, part.b);
                *out1 = !*in1;
            }
            Block::And => {
                let [in1, in2, out1] = at(b, part.b);
                *out1 = *in1 && *in2;
            }
            Block::Or => {
                let [in1, in2, out1] = at(b, part.b);
                *out1 = *in1 || *in2;
            }
            Block::Xor => {
                let [in1, in2, out1] = at(b, part.b);
                *out1 = *in1 != *in2;
            }
            Block::Nand => {
                let [in1, in2, out1] = at(b, part.b);
                *out1 = !*in1 || !*in2;
            }
            Block::Nor => {
                let [in1, in2, out1] = at(b, part.b);
                *out1 = !*in1 && !*in2;
            }
            Block::Add => {
                let [in1, in2, out1] = at(f, part.f);
                *out1 = *in2 + *in1;
            }
            Block::Subtract => {
                let [in1, in2, out1] = at(f, part.f);
                *out1 = *in1 - *in2;
            }
            Block::Multiply => {
                let [in1, in2, out1] = at(f, part.f);
                *out1 = *in2 * *in1;
            }
            Block::Divide => {
                let [in1, in2, out1] = at(f, part.f);
                let [by_zero] = at(b, part.b);
                *by_zero = !(in2.abs() > 1e-6);
                *out1 = if *by_zero { 0.0 } else { *in1 / *in2 };
            }
            Block::Function3 { first, len } => {
                let [in1, in2, in3, out1, p1, p2, p3] = at(f, part.f);
                // Only when an input is other than last time; one
                // that is not a number always is.
                if *in1 != *p1 || *in2 != *p2 || *in3 != *p3 {
                    (*p1, *p2, *p3) = (*in1, *in2, *in3);
                    if len > 0 {
                        *out1 = expr::number(steps(first, len), &[*in1, *in2, *in3, 0.0, 0.0, 0.0, 0.0, 0.0]);
                    }
                }
            }
            Block::Function8 { first, len } => {
                let values: &mut [f32; 9] = at(f, part.f);
                if len > 0 {
                    let inputs: [f32; 8] = std::array::from_fn(|n| values[n]);
                    values[8] = expr::number(steps(first, len), &inputs);
                }
            }
            Block::Function1 { first, len } => {
                let [in1, out1] = at(f, part.f);
                if len > 0 {
                    *out1 = expr::number(steps(first, len), &[*in1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
                }
            }
            Block::FunctionBool { first, len, inputs } => {
                if len > 0 {
                    let values = &mut b[part.b as usize..][..inputs as usize + 1];
                    let given: [bool; 8] = std::array::from_fn(|n| n < inputs as usize && values[n]);
                    values[inputs as usize] = expr::truth(steps(first, len), &given);
                }
            }
            Block::Clamp { low, high } => {
                let [in1, out1] = at(f, part.f);
                let raised = if *in1 > low { *in1 } else { low };
                *out1 = if raised < high { raised } else { high };
            }
            Block::Threshold { low, high } => {
                let [in1] = at(f, part.f);
                let [out1] = at(b, part.b);
                *out1 = *in1 >= low && *in1 <= high;
            }
            Block::Memory { reset } => {
                let [set, reset_now] = at(b, part.b);
                let [in3, out1, memory] = at(f, part.f);
                if *reset_now {
                    (*out1, *memory) = (reset, reset);
                } else if *set {
                    (*out1, *memory) = (*in3, *in3);
                }
            }
            Block::Abs => {
                let [in1, out1] = at(f, part.f);
                *out1 = in1.abs();
            }
            Block::Number(value) => {
                let [out1] = at(f, part.f);
                *out1 = value;
            }
            Block::Switch(value) => {
                let [out1] = at(b, part.b);
                *out1 = value;
            }
            Block::Greater => {
                let [in1, in2] = at(f, part.f);
                let [out1] = at(b, part.b);
                *out1 = *in1 > *in2;
            }
            Block::Less => {
                let [in1, in2] = at(f, part.f);
                let [out1] = at(b, part.b);
                *out1 = *in2 > *in1;
            }
            Block::Junction => {
                let [in1, on_path, off_path] = at(f, part.f);
                let [switch] = at(b, part.b);
                (*on_path, *off_path) = if *switch { (*in1, 0.0) } else { (0.0, *in1) };
            }
            Block::Switchbox => {
                let [in1, in2, out1] = at(f, part.f);
                let [switch] = at(b, part.b);
                *out1 = if *switch { *in1 } else { *in2 };
            }
            Block::Pid { kp, ki, kd } => {
                let [setpoint, value, out1, te, pe] = at(f, part.f);
                let [active, pes] = at(b, part.b);
                pid(*active, *setpoint - *value, [kp, ki, kd], out1, te, pe, pes);
            }
            Block::AdvancedPid => {
                let [setpoint, value, kp, ki, kd, out1, te, pe] = at(f, part.f);
                let [active, pes] = at(b, part.b);
                pid(*active, *setpoint - *value, [*kp, *ki, *kd], out1, te, pe, pes);
            }
            Block::SrLatch => {
                let [set, reset, out1, out2, p1, p2] = at(b, part.b);
                // Looked at only in a tick in which an input changed;
                // reset wins.
                if *p1 != *set || *p2 != *reset {
                    if *reset {
                        *out1 = false;
                    } else if *set {
                        *out1 = true;
                    }
                }
                (*p1, *p2, *out2) = (*set, *reset, !*out1);
            }
            Block::JkFlipFlop => {
                let [j, k, out1, out2, p1, p2] = at(b, part.b);
                if *p1 != *j || *p2 != *k {
                    match (*j, *k) {
                        (true, true) => *out1 = !*out1,
                        (true, false) => *out1 = true,
                        (false, true) => *out1 = false,
                        (false, false) => {}
                    }
                }
                (*p1, *p2, *out2) = (*j, *k, !*out1);
            }
            Block::Capacitor { charge, discharge } => {
                let [in1, out1, previous] = at(b, part.b);
                let [charged, discharged] = at(u, part.u);
                if *previous != *in1 {
                    (*previous, *charged, *discharged) = (*in1, 0, 0);
                }
                if *out1 {
                    if *in1 {
                        *discharged = 0;
                    } else {
                        *out1 = *discharged != discharge;
                        *discharged = discharged.wrapping_add(1);
                    }
                } else if *in1 {
                    *out1 = *charged == charge;
                    *charged = charged.wrapping_add(1);
                }
            }
            Block::Blinker { on, off } => {
                let [in1, out1] = at(b, part.b);
                let [count] = at(u, part.u);
                *out1 = false;
                if !*in1 {
                    *count = 0;
                } else if *count < on {
                    *out1 = true;
                    *count = count.wrapping_add(1);
                } else {
                    // The tick that starts anew is still off.
                    if *count >= off.wrapping_add(on) {
                        *count = 0;
                    }
                    *count = count.wrapping_add(1);
                }
            }
            Block::PushToToggle => {
                let [in1, out1, previous] = at(b, part.b);
                if !*previous && *in1 {
                    *out1 = !*out1;
                }
                *previous = *in1;
            }
            Block::ReadBool { channel } => {
                let [in1] = at(c, part.c);
                let [out1] = at(b, part.b);
                let channel = if channel < 0 { told_channel(f[part.f as usize]) } else { channel.min(31) as usize };
                *out1 = in1.bools >> channel & 1 == 1;
            }
            Block::ReadNumber { channel } => {
                let [in1] = at(c, part.c);
                let channel = if channel < 0 { told_channel(f[part.f as usize + 1]) } else { channel.min(31) as usize };
                f[part.f as usize] = in1.numbers[channel];
            }
            Block::WriteBool { channel } => {
                let [in1, out1] = at(c, part.c);
                let [in2] = at(b, part.b);
                *out1 = *in1;
                out1.bools = out1.bools & !(1 << channel) | u32::from(*in2) << channel;
            }
            Block::WriteNumber { channel } => {
                let [in1, out1] = at(c, part.c);
                let [in2] = at(f, part.f);
                *out1 = *in1;
                out1.numbers[channel as usize] = *in2;
            }
            Block::Delta => {
                let [in1, out1, previous] = at(f, part.f);
                let [has_previous] = at(b, part.b);
                *out1 = if *has_previous { *in1 - *previous } else { 0.0 };
                (*previous, *has_previous) = (*in1, true);
            }
            Block::Counter { reset, step, clamps, low, high } => {
                let [up, down, reset_now, started] = at(b, part.b);
                let [out1] = at(f, part.f);
                if !*started {
                    (*out1, *started) = (reset, true);
                }
                if *reset_now {
                    *out1 = reset;
                } else if *up {
                    *out1 += step;
                } else if *down {
                    *out1 -= step;
                }
                if clamps {
                    let raised = if *out1 > low { *out1 } else { low };
                    *out1 = if raised < high { raised } else { high };
                }
            }
            Block::Modulo => {
                let [in1, in2, out1] = at(f, part.f);
                *out1 = if in2.abs() > 1e-6 { *in1 % *in2 } else { 0.0 };
            }
            Block::WriteNumbers { count, offset, wired } => {
                let [inc, out1] = at(c, part.c);
                let inputs = &f[part.f as usize..][..count as usize + usize::from(offset < 0)];
                let start = if offset < 0 { told_channel(inputs[count as usize]) } else { offset.min(31) as usize };
                *out1 = *inc;
                for k in (0..count as usize).filter(|k| wired >> k & 1 == 1) {
                    out1.numbers[(start + k) & 31] = inputs[k];
                }
            }
            Block::WriteBools { count, offset, wired } => {
                let [inc, out1] = at(c, part.c);
                let inputs = &b[part.b as usize..][..count as usize];
                let start = if offset < 0 { told_channel(f[part.f as usize]) } else { offset.min(31) as usize };
                *out1 = *inc;
                for k in (0..count as usize).filter(|k| wired >> k & 1 == 1) {
                    let channel = (start + k) & 31;
                    out1.bools = out1.bools & !(1 << channel) | u32::from(inputs[k]) << channel;
                }
            }
            Block::Equal { epsilon } => {
                let [in1, in2] = at(f, part.f);
                let [out1] = at(b, part.b);
                *out1 = epsilon > (*in1 - *in2).abs();
            }
            Block::Pulse { mode } => {
                let [in1, out1, previous] = at(b, part.b);
                *out1 = *previous != *in1
                    && match mode {
                        0 => *previous,
                        1 => !*previous,
                        2 => true,
                        _ => false,
                    };
                *previous = *in1;
            }
            Block::Ton { step } => {
                let [in1, out1] = at(b, part.b);
                let [duration, time] = at(f, part.f);
                if !*in1 {
                    (*out1, *time) = (false, 0.0);
                } else {
                    // Once on it stays on while the input does.
                    *time += step;
                    if *time >= *duration {
                        (*time, *out1) = (*duration, true);
                    }
                }
            }
            Block::Tof { step } => {
                let [in1, out1] = at(b, part.b);
                let [duration, time] = at(f, part.f);
                *out1 = *in1;
                if !*in1 {
                    *time = 0.0;
                } else {
                    *time += step;
                    if *time >= *duration {
                        (*time, *out1) = (*duration, false);
                    }
                }
            }
            Block::Rto { step } | Block::Rtf { step } => {
                let [in1, reset_now, out1] = at(b, part.b);
                let [duration, time] = at(f, part.f);
                // On when the time is up, or until it is; the time is
                // kept while the input is off.
                let until = matches!(part.block, Block::Rtf { .. });
                *out1 = *in1 && until;
                if *in1 {
                    *time += step;
                    if *time >= *duration {
                        (*time, *out1) = (*duration, !until);
                    }
                }
                if *reset_now {
                    *time = 0.0;
                }
            }
            Block::CompositeSwitchbox => {
                let [in1, in2, out1] = at(c, part.c);
                let [switch] = at(b, part.b);
                *out1 = if *switch { *in1 } else { *in2 };
            }
            Block::NumberToBits => {
                let [in1] = at(f, part.f);
                let [out1] = at(c, part.c);
                // The bits the number is kept in, not its digits.
                out1.bools = in1.to_bits();
            }
            Block::BitsToNumber => {
                let [in1] = at(c, part.c);
                let [out1] = at(f, part.f);
                *out1 = f32::from_bits(in1.bools);
            }
            Block::Lua { script } => {
                let [in1, out1] = at(c, part.c);
                let _timed = crate::prof::zone(crate::prof::Zone::PartsLua);
                let one = &mut scripts[script as usize];
                let was_running = one.error().is_none();
                match purse.as_deref_mut().filter(|_| was_running) {
                    None => one.tick(in1, out1),
                    Some(purse) => {
                        if !purse.lets() {
                            continue;
                        }
                        purse.took(Purse::timed(|| one.tick(in1, out1)));
                    }
                }
                // The guard (`--lua-guard`, not the original's): one script
                // of a microcontroller that ran too long stops all of them,
                // so 1512 endless scripts cost one time limit, not 1512.
                if was_running && one.timed_out() && LUA_GUARD.load(std::sync::atomic::Ordering::Relaxed) {
                    for other in scripts.iter_mut() {
                        other.stop("stopped: another script of this microcontroller ran too long");
                    }
                }
            }
        }
    }
}

impl Wires {
    /// What a tick copies before the parts work: the vehicle's slots into
    /// the input connections, through them, and every wired input of
    /// every part from the output it is wired to.
    fn take_in<T: Copy>(&self, slots: &[T], values: &mut [T]) {
        for &(slot, inner) in &self.read {
            values[inner as usize] = slots[slot as usize];
        }
        for &(inner, outer) in &self.pass_in {
            values[outer as usize] = values[inner as usize];
        }
        for &(from, to) in &self.pull {
            values[to as usize] = values[from as usize];
        }
    }

    /// What a tick copies after the parts have worked: through the
    /// output connections, one after the other.
    fn pass_out<T: Copy>(&self, values: &mut [T]) {
        for &(from, inner, outer) in &self.pass_out {
            if from != NONE {
                values[inner as usize] = values[from as usize];
            }
            values[outer as usize] = values[inner as usize];
        }
    }

    /// And into the vehicle's slots; with `TELL`, whether one is other than
    /// before.
    fn give_out<T: Copy + Same, const TELL: bool>(&self, values: &[T], slots: &mut [T]) -> bool {
        let mut changed = false;
        for &(outer, slot) in &self.write {
            changed |= TELL && !slots[slot as usize].same(&values[outer as usize]);
            slots[slot as usize] = values[outer as usize];
        }
        changed
    }
}

/// Sets the slots that give a value to the vehicle to nothing; whether
/// one was something.
fn clear<T: Copy + Same + Default>(wires: &Wires, slots: &mut [T]) -> bool {
    let (first, takers, givers) = wires.slots;
    let mut changed = false;
    for slot in &mut slots[(first + takers) as usize..(first + takers + givers) as usize] {
        changed |= !slot.same(&T::default());
        *slot = T::default();
    }
    changed
}

/// Bit for bit the same: a number that is not a number is the same as
/// itself here.
trait Same {
    fn same(&self, other: &Self) -> bool;
}

impl Same for bool {
    fn same(&self, other: &bool) -> bool {
        self == other
    }
}

impl Same for u32 {
    fn same(&self, other: &u32) -> bool {
        self == other
    }
}

impl Same for f32 {
    fn same(&self, other: &f32) -> bool {
        self.to_bits() == other.to_bits()
    }
}

impl Same for Composite {
    fn same(&self, other: &Composite) -> bool {
        self.bools == other.bools && self.numbers.iter().zip(&other.numbers).all(|(a, b)| a.to_bits() == b.to_bits())
    }
}

fn differs<T: Same>(now: &[T], before: &[T]) -> bool {
    now.iter().zip(before).any(|(now, before)| !now.same(before))
}

/// The steps of one expression among all of a microprocessor's.
fn steps_of(program: &[expr::Op], first: u32, len: u32) -> &[expr::Op] {
    &program[first as usize..][..len as usize]
}

/// The values of a part of one kind, from its first on.
fn at<T, const N: usize>(values: &mut [T], first: u32) -> &mut [T; N] {
    values[first as usize..].first_chunk_mut().expect("laid out when the microprocessor was built")
}

/// Both controllers: the sum of all errors, the error, and its change
/// since the tick before, each times its gain - per tick, with no time in
/// it and no limit. Switched off, everything is forgotten.
fn pid(active: bool, error: f32, [kp, ki, kd]: [f32; 3], out: &mut f32, sum: &mut f32, previous: &mut f32, has_previous: &mut bool) {
    if !active {
        (*sum, *out, *previous, *has_previous) = (0.0, 0.0, 0.0, false);
        return;
    }
    *sum += error;
    let change = if *has_previous { error - *previous } else { 0.0 };
    *out = (*sum * ki + error * kp) + change * kd;
    (*previous, *has_previous) = (error, true);
}

/// A number cut to a whole one as the processor does it into 32 bits:
/// what does not fit, and what is no number, is the lowest there is.
fn whole(value: f32) -> i32 {
    if value >= -2_147_483_648.0 && value < 2_147_483_648.0 {
        value as i32
    } else {
        i32::MIN
    }
}

/// The channel an input names: counted from 1 and rounded, as a place
/// from 0 to 31. What is no number, or far too large either way, comes
/// out as the last.
fn told_channel(input: f32) -> usize {
    whole((input + 0.5).floor()).wrapping_sub(1).clamp(0, 31) as usize
}

#[cfg(test)]
mod tests;
