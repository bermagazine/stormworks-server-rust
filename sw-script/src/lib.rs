//! Scripts of microprocessors: the Lua a player writes into a script block.
//!
//! In the game a script block of a microprocessor takes a composite signal
//! in - 32 on/off channels and 32 numbers - and gives one out. Its script
//! defines `onTick()`, which is called once a tick, and reads and writes
//! the channels through the tables `input` and `output`; `property` gives
//! it what the builder set on the microprocessor. What a script sees and
//! what each function does is the original's, as
//! `reference/notes/microprocessor_logic.md`, Part D, has it:
//!
//! * the globals are `ipairs next pairs tonumber tostring type`, the
//!   libraries `math`, `table` and `string` of Lua 5.3, and the game's
//!   tables `input output property screen map async debug` - nothing else,
//!   so no `pcall`, `error`, `select`, `load`, `setmetatable`, `_G`;
//! * `input` and `output` work only inside `onTick` and are an error
//!   anywhere else; channels are counted from 1, and one that is not there
//!   reads as off or 0 and is not written;
//! * `screen` is for a client that draws a monitor in `onDraw`, which a
//!   server never calls: here every function of it is an error when it is
//!   given the arguments it wants, as it is in the original outside
//!   `onDraw`, and nothing when it is not. [`Script::draw`] calls `onDraw`
//!   all the same, for what a script works out in it: `getWidth` and
//!   `getHeight` answer there, and the rest draws nothing;
//! * `map` is two calculations; `debug.log` goes nowhere;
//! * `async.httpGet` asks a port of this machine for something and
//!   `httpReply` gets the answer ([`requests`]);
//! * the first error - in the text, while it is first run, in `onTick` -
//!   stops the script for good: `onTick` is not called again and its
//!   outputs stay as they were.
//!
//! Each load and `onTick` call has the original's wall-clock limit: a
//! wrapping `u32` millisecond difference greater than 1000. The hook checks
//! every 100 Lua instructions and on function returns. Lua's C library is
//! checked only after the call returns, as in the original; with a lowered
//! limit ([`TIME_LIMIT_MS`]) also inside it. What scripts hold in memory is
//! bounded always, which the original's is not ([`room`]).

use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU32, Ordering::Relaxed};
use std::sync::Arc;
use std::time::Instant;

use mlua::{ffi, ChunkMode, Lua, LuaOptions, MultiValue, StdLib, Table, Value};

/// The scripts of addons (`script.lua` of a playlist), which run on the
/// server with the `server.*` functions; see the module.
/// The Lua binding, for those who read an addon's values.
pub use mlua;
pub mod addon;
pub mod component;
pub mod playlist;
pub mod requests;
pub mod bin;
pub mod room;
pub mod savedata;
pub mod turn;

/// Channels of a composite signal, of each kind.
pub const CHANNELS: usize = 32;
/// How often the original checks the script's wall-clock limit.
const HOOK_EVERY: u32 = 100;
pub(crate) const SCRIPT_TIMEOUT_MS: u32 = 1000;
thread_local! {
    /// From when this thread's clock runs, and what it had waited by then.
    static CLOCK_ORIGIN: (Instant, std::time::Duration) = (Instant::now(), turn::waited());
}

/// The clock scripts' time is taken by: it stands while this thread waits
/// for its turn ([`turn::waited`]).
fn monotonic_millis() -> u32 {
    #[cfg(test)]
    if let Some(looks) = tests::LOOKS.get() {
        tests::LOOKS.set(Some(looks + 1));
        return looks;
    }
    CLOCK_ORIGIN.with(|(origin, waited)| origin.elapsed().saturating_sub(turn::waited() - *waited).as_millis() as u32)
}

/// The wall-clock limit of one load or `onTick` call, in ms: the original's
/// 1000 unless the server lowers it (`--lua-guard`, not the original's: a
/// "lag machine" of 1512 endless scripts froze a server for 1512 s).
pub static TIME_LIMIT_MS: AtomicU32 = AtomicU32::new(SCRIPT_TIMEOUT_MS);

fn time_limit() -> u32 {
    #[cfg(test)]
    if let Some(limit) = tests::LIMIT.get() {
        return limit;
    }
    TIME_LIMIT_MS.load(Relaxed)
}

fn time_limit_exceeded(now: u32, started: u32) -> bool {
    now.wrapping_sub(started) > time_limit()
}

/// Whether the limit is a lowered one: only then is anything stopped that
/// the original would let go on.
fn guarded() -> bool {
    time_limit() < SCRIPT_TIMEOUT_MS
}

thread_local! {
    /// The shared values of the script whose text or `onTick` runs on this
    /// thread now, for [`limit_hook`].
    static RUNNING: Cell<*const Shared> = const { Cell::new(std::ptr::null()) };
    /// Whether it was stopped for its time already: what Lua still does then
    /// (the trace of the error) is not stopped again.
    static STOPPED: Cell<bool> = const { Cell::new(false) };
}

/// Marks a script as the one running on this thread while it lives.
struct Running(*const Shared);

impl Running {
    fn new(shared: &Arc<Shared>) -> Running {
        STOPPED.set(false);
        Running(RUNNING.with(|r| r.replace(Arc::as_ptr(shared))))
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        RUNNING.with(|r| r.set(self.0));
    }
}

/// The wall-clock limit, every [`HOOK_EVERY`] instructions and at every
/// return: Lua's own hook, called straight from the interpreter (it is
/// called at each return of every function, the script's calls of
/// `input` and `output` too, and mlua's way through Rust cost a script
/// a third of its time). The error is the text mlua's hook raised before.
unsafe extern "C-unwind" fn limit_hook(state: *mut ffi::lua_State, ar: *mut ffi::lua_Debug) {
    let shared = RUNNING.with(Cell::get);
    if shared.is_null() {
        return;
    }
    // SAFETY: set by `Running` from an `Arc` that outlives the call.
    let shared = unsafe { &*shared };
    if unsafe { (*ar).event } == ffi::LUA_HOOKCOUNT {
        shared.instructions.fetch_add(i64::from(HOOK_EVERY), Relaxed);
    }
    // SAFETY: `ar` is the hook's own record.
    unsafe { look(state, shared, || {
        ffi::lua_getinfo(state, c"l".as_ptr(), ar);
        (*ar).currentline
    }) }
}

/// The error a script ends with when its time is over, if it is; `line`
/// tells where it was.
///
/// SAFETY: `state` is the running script's, and nothing that needs dropping
/// is alive in the caller, since `lua_error` jumps.
unsafe fn look(state: *mut ffi::lua_State, shared: &Shared, line: impl FnOnce() -> std::ffi::c_int) {
    if !time_limit_exceeded(monotonic_millis(), shared.started.load(Relaxed)) || STOPPED.replace(true) {
        return;
    }
    let text = format!("max execution time exceeded (1000ms). stopped at line {}", line());
    // SAFETY: what is pushed is a copy, and the text is gone then.
    unsafe { raise(state, text) }
}

/// SAFETY: as [`look`].
pub(crate) unsafe fn raise(state: *mut ffi::lua_State, text: String) {
    // SAFETY: by the caller. In the middle of an instruction there is no
    // place on the stack yet.
    unsafe {
        ffi::lua_checkstack(state, 4);
        ffi::lua_pushlstring(state, text.as_ptr().cast(), text.len());
        drop(text);
        ffi::lua_error(state);
    }
}

/// The line the innermost function of the script's own is at.
///
/// SAFETY: `state` is a running one.
pub(crate) unsafe fn script_line(state: *mut ffi::lua_State) -> std::ffi::c_int {
    // SAFETY: the record is filled by `lua_getstack` before it is read.
    unsafe {
        let mut ar: ffi::lua_Debug = std::mem::zeroed();
        for level in 0..3 {
            if ffi::lua_getstack(state, level, &mut ar) == 0 {
                break;
            }
            ffi::lua_getinfo(state, c"l".as_ptr(), &mut ar);
            if ar.currentline >= 0 {
                return ar.currentline;
            }
        }
        -1
    }
}

extern "C" {
    /// Called now and then by what may take long inside Lua
    /// (`lua-src/lua-5.3.6/lstrlib.c`).
    static mut sw_lua_steps: Option<unsafe extern "C-unwind" fn(*mut ffi::lua_State)>;
    /// Asked where Lua cannot be left by an error (`ltable.c`).
    static mut sw_lua_over: Option<extern "C" fn() -> std::ffi::c_int>;
}

/// Whether [`library_steps`] would stop the script that runs on this thread,
/// or did.
extern "C" fn library_over() -> std::ffi::c_int {
    let shared = RUNNING.with(Cell::get);
    // SAFETY: as in `limit_hook`.
    let over = !shared.is_null() && guarded() && unsafe { &*shared }.leaves_off();
    std::ffi::c_int::from(over || component::is_over())
}

/// The time of the script that runs on this thread, looked at inside Lua's
/// own functions: always of a mod's part's ([`component`]), of a
/// microprocessor's only with a lowered limit - the original looks at it
/// between instructions, and a pattern that takes minutes holds its server.
unsafe extern "C-unwind" fn library_steps(state: *mut ffi::lua_State) {
    // SAFETY: Lua calls it with the running state; `RUNNING` as in
    // `limit_hook`.
    unsafe {
        component::look(state);
        let shared = RUNNING.with(Cell::get);
        if !shared.is_null() && guarded() {
            look(state, &*shared, || script_line(state));
        }
    }
}

/// Has [`library_steps`] called from now on.
pub(crate) fn watch_library() {
    static SET: std::sync::Once = std::sync::Once::new();
    // SAFETY: set once; Lua reads it on any thread, where a state that is
    // neither's finds nothing and goes on.
    SET.call_once(|| unsafe {
        sw_lua_steps = Some(library_steps);
        sw_lua_over = Some(library_over);
    });
}

/// The longest script: the original's reader of a vehicle cuts every text
/// off after this many bytes.
pub const SOURCE_LIMIT: usize = 8192;

/// The script was stopped by an error in `onTick`, or ran for too long.
pub const STOPPED_IN_TICK: u32 = 2;
/// The script's text is no Lua, or failed when it was first run.
pub const STOPPED_AT_LOAD: u32 = 3;
/// The script was stopped by an error in `httpReply` (0x14024D080).
pub const STOPPED_IN_REPLY: u32 = 5;

/// What a script sees besides the three libraries.
pub(crate) const GLOBALS: [&str; 9] = ["ipairs", "next", "pairs", "tonumber", "tostring", "type", "math", "table", "string"];
pub(crate) const MATH: [&str; 27] = [
    "abs", "acos", "asin", "atan", "ceil", "cos", "deg", "exp", "tointeger", "floor", "fmod", "ult", "log", "max", "min", "modf", "rad",
    "random", "randomseed", "sin", "sqrt", "tan", "type", "pi", "huge", "maxinteger", "mininteger",
];
pub(crate) const TABLE: [&str; 7] = ["concat", "insert", "pack", "unpack", "remove", "move", "sort"];
pub(crate) const STRING: [&str; 17] = [
    "byte", "char", "dump", "find", "format", "gmatch", "gsub", "len", "lower", "match", "rep", "reverse", "sub", "upper", "pack",
    "packsize", "unpack",
];
/// The functions of `screen` with how many arguments each takes, fewest
/// and most; `None` for those that take any number.
const SCREEN: [(&str, Option<(usize, usize)>); 22] = [
    ("drawLine", Some((4, 4))),
    ("setColor", Some((3, 4))),
    ("setMapColorOcean", Some((3, 4))),
    ("setMapColorShallows", Some((3, 4))),
    ("setMapColorLand", Some((3, 4))),
    ("setMapColorGrass", Some((3, 4))),
    ("setMapColorSand", Some((3, 4))),
    ("setMapColorSnow", Some((3, 4))),
    ("setMapColorRock", Some((3, 4))),
    ("setMapColorGravel", Some((3, 4))),
    ("drawCircle", Some((3, 3))),
    ("drawCircleF", Some((3, 3))),
    ("drawRect", Some((4, 4))),
    ("drawRectF", Some((4, 4))),
    ("drawTriangle", Some((6, 6))),
    ("drawTriangleF", Some((6, 6))),
    ("drawClear", None),
    ("getWidth", None),
    ("getHeight", None),
    ("drawText", Some((3, 3))),
    ("drawTextBox", Some((5, 7))),
    ("drawMap", Some((3, 3))),
];

/// A composite signal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Composite {
    /// Bit `n` is on/off channel `n + 1`.
    pub bools: u32,
    pub numbers: [f32; CHANNELS],
}

impl Default for Composite {
    fn default() -> Self {
        Composite { bools: 0, numbers: [0.0; CHANNELS] }
    }
}

/// What a builder set on a microprocessor, under its label. Every kind of
/// property answers all three questions a script can ask, with nothing
/// where it has no answer: a slider has a number and that number's text, a
/// toggle is on or off and has the text of the side it is on.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Property {
    pub label: String,
    pub number: f32,
    pub text: String,
    pub on: bool,
}

/// What the script's tables read and write, shared with the functions the
/// script calls. Numbers are kept as their bits.
struct Shared {
    /// Inside `onTick`: the only place `input` and `output` work.
    in_tick: AtomicBool,
    /// Inside `onDraw` ([`Script::draw`]): the only place `screen` works,
    /// and the screen's width and height in pixels.
    in_draw: AtomicBool,
    screen: [AtomicU32; 2],
    /// Whether something was left undone in an `onDraw` ([`library_over`]).
    left_off: AtomicBool,
    input_bools: AtomicU32,
    input_numbers: [AtomicU32; CHANNELS],
    output_bools: AtomicU32,
    output_numbers: [AtomicU32; CHANNELS],
    /// Instructions observed by the count hook, for diagnostics only.
    instructions: AtomicI64,
    /// Start time of the current load or onTick call, in wrapping milliseconds.
    started: AtomicU32,
    properties: Arc<[Property]>,
    /// What `async.httpGet` asked for, and whether it ever did: a script
    /// that never does pays for it with one look at this.
    asked: requests::Asked,
    asks: AtomicBool,
}

impl Shared {
    fn new(properties: Arc<[Property]>, room: Arc<room::Room>) -> Shared {
        Shared {
            in_tick: AtomicBool::new(false),
            in_draw: AtomicBool::new(false),
            screen: [AtomicU32::new(0), AtomicU32::new(0)],
            left_off: AtomicBool::new(false),
            input_bools: AtomicU32::new(0),
            input_numbers: std::array::from_fn(|_| AtomicU32::new(0)),
            output_bools: AtomicU32::new(0),
            output_numbers: std::array::from_fn(|_| AtomicU32::new(0)),
            instructions: AtomicI64::new(0),
            started: AtomicU32::new(0),
            properties,
            asked: requests::Asked::new(room),
            asks: AtomicBool::new(false),
        }
    }

    /// Whether what cannot be stopped is to be left undone. The script goes
    /// on after an `onDraw` that took too long, and would miss it: there it
    /// has the same time once more, and is stopped for good after that.
    fn leaves_off(&self) -> bool {
        let taken = monotonic_millis().wrapping_sub(self.started.load(Relaxed));
        if !self.in_draw.load(Relaxed) {
            return taken > time_limit();
        }
        let over = taken > 2 * time_limit();
        self.left_off.fetch_or(over, Relaxed);
        over
    }
}

/// A script's state, and what is looked up in it every tick.
struct State {
    lua: Lua,
    globals: Table,
    on_tick: mlua::String,
}

impl State {
    fn new(shared: &Arc<Shared>) -> mlua::Result<State> {
        let lua = sandbox(shared)?;
        Ok(State { globals: lua.globals(), on_tick: lua.create_string("onTick")?, lua })
    }
}

/// One script block.
pub struct Script {
    /// None of one that was stopped, unless it still waits for answers.
    state: Option<State>,
    /// What it holds of its vehicle's memory, and what its state is allowed.
    held: room::Held,
    limit: usize,
    shared: Arc<Shared>,
    /// The text as it was run.
    source: Arc<[u8]>,
    /// Why the script was stopped, once it has been, and when:
    /// [`STOPPED_IN_TICK`] or [`STOPPED_AT_LOAD`].
    failed: Option<String>,
    stopped: u32,
    /// The most Lua VM instructions observed in one entry point.
    worst: i64,
    /// Its `onDraw` failed once and is not called again.
    draw_failed: Option<String>,
    under_way: requests::UnderWay,
}

impl std::fmt::Debug for Script {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Script {{ {} bytes, failed: {:?} }}", self.source.len(), self.failed)
    }
}

impl Drop for Script {
    fn drop(&mut self) {
        self.let_go();
    }
}

/// A copy starts anew, as the script of a vehicle that is put into the
/// world does: the same text and properties and a state of its own, in
/// which the text is run again. What the script had in its variables is
/// not copied (the original keeps nothing of it either when it saves a
/// vehicle). One that was stopped stays stopped.
impl Clone for Script {
    fn clone(&self) -> Script {
        self.again(&Default::default(), &Default::default())
    }
}

/// Two scripts are the same when they run the same text with the same
/// properties and are both running or both stopped for the same reason;
/// what they have in their variables is not looked at.
impl PartialEq for Script {
    fn eq(&self, other: &Script) -> bool {
        self.source == other.source && self.failed == other.failed && self.shared.properties == other.shared.properties
    }
}

impl Script {
    /// Loads a script: runs its text once, which is what defines `onTick`.
    /// The text is cut off after [`SOURCE_LIMIT`] bytes and at the first
    /// zero byte, as the original takes it. `properties` are looked up by
    /// label in the order given, the first of a label counting. A script
    /// that cannot be loaded is there all the same, stopped, with the
    /// reason in [`Script::error`].
    pub fn new(source: impl AsRef<[u8]>, properties: impl Into<Arc<[Property]>>) -> Script {
        Script::within(source, properties, &Default::default(), &Default::default())
    }

    /// [`Script::new`] for one of a vehicle's scripts, which share `room`,
    /// and of a document's, which share the time they may take to load.
    pub fn within(source: impl AsRef<[u8]>, properties: impl Into<Arc<[Property]>>, room: &Arc<room::Room>, loading: &room::Loading) -> Script {
        let source = source.as_ref();
        let source = &source[..source.len().min(SOURCE_LIMIT)];
        let source: Arc<[u8]> = source[..source.iter().position(|b| *b == 0).unwrap_or(source.len())].into();
        let mut script = Script::unborn(source, properties.into(), room);
        if !script.held.has_room() {
            script.fail("not enough memory for another script".into(), STOPPED_AT_LOAD);
            return script;
        }
        if guarded() && loading.is_over() {
            script.fail("stopped: the scripts of this vehicle take too long to load".into(), STOPPED_AT_LOAD);
            return script;
        }
        match State::new(&script.shared) {
            Ok(state) => script.state = Some(state),
            Err(e) => {
                script.fail(format!("the script's state could not be made: {e}"), STOPPED_AT_LOAD);
                return script;
            }
        }
        let (started, waited) = (Instant::now(), turn::waited());
        // Text only: a compiled chunk can be made to do anything.
        let loaded = script.run(|state, source| state.lua.load(source).set_name("=script").set_mode(ChunkMode::Text).exec());
        if let Err(e) = loaded {
            script.fail(reason(&e), STOPPED_AT_LOAD);
        }
        loading.took(started.elapsed().saturating_sub(turn::waited() - waited), script.timed_out());
        // However little it is: there may be thousands of them.
        if let Some(state) = &script.state {
            script.held.hold(state.lua.used_memory());
        }
        script
    }

    /// Without a state yet.
    fn unborn(source: Arc<[u8]>, properties: Arc<[Property]>, room: &Arc<room::Room>) -> Script {
        Script {
            state: None,
            held: room::Held::none(room.clone()),
            limit: 0,
            shared: Arc::new(Shared::new(properties, room.clone())),
            source,
            failed: None,
            stopped: 0,
            worst: 0,
            draw_failed: None,
            under_way: Default::default(),
        }
    }

    /// A copy of it (see [`Clone`]) for another vehicle, whose scripts
    /// share `room`. The text of one that was stopped is not run again,
    /// unless it asks for something as it is.
    pub fn again(&self, room: &Arc<room::Room>, loading: &room::Loading) -> Script {
        let properties = self.shared.properties.clone();
        let mut copy = if self.failed.is_none() || self.shared.asks.load(Relaxed) && !self.timed_out() {
            Script::within(&self.source[..], properties, room, loading)
        } else {
            Script::unborn(self.source.clone(), properties, room)
        };
        if let Some(why) = &self.failed {
            copy.fail(why.clone(), self.stopped);
        }
        copy
    }

    /// Runs something of the script with its bounds: its time runs from now
    /// on.
    fn run<R>(&mut self, work: impl FnOnce(&State, &[u8]) -> mlua::Result<R>) -> mlua::Result<R> {
        self.shared.started.store(monotonic_millis(), Relaxed);
        self.go_on(work)
    }

    /// The same without its time beginning anew.
    fn go_on<R>(&mut self, work: impl FnOnce(&State, &[u8]) -> mlua::Result<R>) -> mlua::Result<R> {
        let Some(state) = &self.state else { return Err(mlua::Error::runtime("no script")) };
        let limit = self.held.limit();
        if limit != self.limit {
            let _ = state.lua.set_memory_limit(limit);
            self.limit = limit;
        }
        self.shared.instructions.store(0, Relaxed);
        let running = Running::new(&self.shared);
        let result = work(state, &self.source);
        drop(running);
        self.held.hold_about(state.lua.used_memory());
        self.worst = self.worst.max(self.shared.instructions.load(Relaxed));
        result
    }

    /// It is stopped for good, and what it holds goes, unless answers to
    /// its requests may still come.
    fn fail(&mut self, why: String, stopped: u32) {
        (self.failed, self.stopped) = (Some(why), stopped);
        if !self.shared.asks.load(Relaxed) {
            self.let_go();
        }
    }

    /// Its state goes, with what it holds.
    fn let_go(&mut self) {
        let none = room::Held::none(self.held.room().clone());
        let held = std::mem::replace(&mut self.held, none);
        if let Some(state) = self.state.take() {
            bin::close(state, held);
        }
    }

    /// Why the script does not run any more, if it does not.
    pub fn error(&self) -> Option<&str> {
        self.failed.as_deref()
    }

    /// 0 while the script runs, else when it was stopped:
    /// [`STOPPED_IN_TICK`] or [`STOPPED_AT_LOAD`] (the numbers are the
    /// original's).
    pub fn stopped(&self) -> u32 {
        self.stopped
    }

    /// Whether it was stopped for running too long.
    pub fn timed_out(&self) -> bool {
        self.failed.as_deref().is_some_and(|f| f.contains("max execution time exceeded"))
    }

    /// Stops it for good, as an error in `onTick` would (the guard's: its
    /// microcontroller had a script that ran too long).
    pub fn stop(&mut self, why: &str) {
        if self.failed.is_none() {
            self.fail(why.to_owned(), STOPPED_IN_TICK);
        }
    }

    /// The most instructions one call of the script has taken so far, its
    /// load included.
    pub fn worst_call(&self) -> i64 {
        self.worst
    }

    /// The text the script runs.
    pub fn source(&self) -> &[u8] {
        &self.source
    }

    /// One tick: the script's `onTick` is called with `input` to read and
    /// `output` to write. What it does not set in `output` stays as it
    /// was. A script without `onTick`, or one that was stopped, does
    /// nothing but wait for the answers to its requests.
    pub fn tick(&mut self, input: &Composite, output: &mut Composite) {
        self.call_tick(input, output);
        if self.shared.asks.load(Relaxed) {
            self.requests();
        }
    }

    /// The script's requests, after its `onTick` (0x14024CD20). The time
    /// limit of `httpReply` runs from the last `onTick` on, as the
    /// original's does: a stopped script's is over at its first return.
    fn requests(&mut self) {
        self.under_way.start(&self.shared.asked);
        while let Some((port, request, reply)) = self.under_way.answered() {
            // One without `httpReply` is not told.
            let Some(Ok(Value::Function(told))) = self.state.as_ref().map(|state| state.globals.get::<Value>("httpReply")) else { continue };
            let called = self.go_on(|State { lua, .. }, _| told.call::<()>((port, lua.create_string(&request)?, lua.create_string(&reply)?)));
            if let Err(e) = called {
                self.fail(reason(&e), STOPPED_IN_REPLY);
            }
        }
    }

    fn call_tick(&mut self, input: &Composite, output: &mut Composite) {
        if self.failed.is_some() {
            return;
        }
        self.shared.started.store(monotonic_millis(), Relaxed);
        // Looked up by its name every tick: a script may define it late,
        // or put something else in its place.
        let on_tick = match self.state.as_ref().map(|state| state.globals.get::<Value>(&state.on_tick)) {
            Some(Ok(Value::Function(on_tick))) => on_tick,
            _ => return,
        };
        let shared = &self.shared;
        shared.input_bools.store(input.bools, Relaxed);
        shared.output_bools.store(output.bools, Relaxed);
        for channel in 0..CHANNELS {
            shared.input_numbers[channel].store(input.numbers[channel].to_bits(), Relaxed);
            shared.output_numbers[channel].store(output.numbers[channel].to_bits(), Relaxed);
        }
        shared.in_tick.store(true, Relaxed);
        let called = self.run(|_, _| on_tick.call::<()>(()));
        let shared = &self.shared;
        shared.in_tick.store(false, Relaxed);
        output.bools = shared.output_bools.load(Relaxed);
        for channel in 0..CHANNELS {
            output.numbers[channel] = f32::from_bits(shared.output_numbers[channel].load(Relaxed));
        }
        if let Err(e) = called {
            self.fail(reason(&e), STOPPED_IN_TICK);
        }
    }

    /// One picture on a screen of `width` times `height` pixels: the
    /// script's `onDraw` is called, and draws nothing. Not the original
    /// server's, which has no such call: there only the clients (and the
    /// host of a game of its own) draw, so what a script decides in its
    /// `onDraw` - a target picked by a touch, a button drawn and pressed
    /// there - never reaches the dedicated server's copy of it. An error in
    /// it ends the drawing, not the script: its `onTick` goes on as on the
    /// original server.
    pub fn draw(&mut self, width: u32, height: u32) {
        if self.failed.is_some() || self.draw_failed.is_some() {
            return;
        }
        let on_draw = match self.state.as_ref().map(|state| state.globals.get::<Value>("onDraw")) {
            Some(Ok(Value::Function(on_draw))) => on_draw,
            _ => return,
        };
        let shared = &self.shared;
        shared.screen[0].store(width, Relaxed);
        shared.screen[1].store(height, Relaxed);
        shared.in_draw.store(true, Relaxed);
        let called = self.run(|_, _| on_draw.call::<()>(()));
        self.shared.in_draw.store(false, Relaxed);
        if let Err(e) = called {
            self.draw_failed = Some(reason(&e));
            if self.shared.left_off.load(Relaxed) {
                self.fail(reason(&e), STOPPED_IN_TICK);
            }
        }
    }

    /// Why its `onDraw` is not called any more, if it is not.
    pub fn draw_error(&self) -> Option<&str> {
        self.draw_failed.as_deref()
    }

    /// Whether the script's text defines an `onDraw`, by its name in it.
    pub fn draws(&self) -> bool {
        self.source.windows(6).any(|w| w == b"onDraw")
    }
}

/// A Lua state with what a script block's script may see.
fn sandbox(shared: &Arc<Shared>) -> mlua::Result<Lua> {
    watch_library();
    let lua = Lua::new_with(StdLib::MATH | StdLib::STRING | StdLib::TABLE, LuaOptions::new())?;
    // SAFETY: the hook is a plain function of the interpreter's own kind.
    unsafe {
        lua.exec_raw::<()>((), |state| {
            ffi::lua_sethook(state, Some(limit_hook), ffi::LUA_MASKCOUNT | ffi::LUA_MASKRET, HOOK_EVERY as std::ffi::c_int);
        })?;
    }
    // The original never puts the rest of the base library there; here it
    // is taken out again, and with it every way to bring in other code, to
    // catch the error that stops a script, or to look at the machine.
    let globals = lua.globals();
    only(&globals, &GLOBALS)?;
    only(&globals.get::<Table>("math")?, &MATH)?;
    only(&globals.get::<Table>("table")?, &TABLE)?;
    only(&globals.get::<Table>("string")?, &STRING)?;

    let input = lua.create_table()?;
    let io = shared.clone();
    input.set(
        "getBool",
        lua.create_function(move |lua, args: MultiValue| {
            if args.len() != 1 {
                return Ok(MultiValue::new());
            }
            inside_tick(lua, &io, "input")?;
            let on = channel(number(lua, &args[0])).is_some_and(|n| io.input_bools.load(Relaxed) >> n & 1 == 1);
            Ok(one(Value::Boolean(on)))
        })?,
    )?;
    let io = shared.clone();
    input.set(
        "getNumber",
        lua.create_function(move |lua, args: MultiValue| {
            if args.len() != 1 {
                return Ok(MultiValue::new());
            }
            inside_tick(lua, &io, "input")?;
            let value = channel(number(lua, &args[0])).map_or(0.0, |n| f32::from_bits(io.input_numbers[n].load(Relaxed)));
            Ok(one(Value::Number(f64::from(value))))
        })?,
    )?;
    globals.set("input", input)?;

    let output = lua.create_table()?;
    let io = shared.clone();
    output.set(
        "setBool",
        lua.create_function(move |lua, args: MultiValue| {
            if args.len() == 2 {
                inside_tick(lua, &io, "output")?;
                // In Lua only nil and false are not true.
                let on = !matches!(args[1], Value::Nil | Value::Boolean(false));
                if let Some(n) = channel(number(lua, &args[0])) {
                    let bools = io.output_bools.load(Relaxed);
                    io.output_bools.store(bools & !(1 << n) | u32::from(on) << n, Relaxed);
                }
            }
            Ok(())
        })?,
    )?;
    let io = shared.clone();
    output.set(
        "setNumber",
        lua.create_function(move |lua, args: MultiValue| {
            if args.len() == 2 {
                inside_tick(lua, &io, "output")?;
                // As it comes: what is no number is 0, and infinities and
                // what is not a number at all go out as they are.
                if let Some(n) = channel(number(lua, &args[0])) {
                    io.output_numbers[n].store((number(lua, &args[1]) as f32).to_bits(), Relaxed);
                }
            }
            Ok(())
        })?,
    )?;
    globals.set("output", output)?;

    let property = lua.create_table()?;
    let io = shared.clone();
    property.set(
        "getNumber",
        lua.create_function(move |lua, args: MultiValue| {
            if args.len() != 1 {
                return Ok(MultiValue::new());
            }
            let number = found(lua, &io, &args[0]).map_or(0.0, |p| p.number);
            Ok(one(Value::Number(f64::from(number))))
        })?,
    )?;
    let io = shared.clone();
    property.set(
        "getBool",
        lua.create_function(move |lua, args: MultiValue| {
            if args.len() != 1 {
                return Ok(MultiValue::new());
            }
            Ok(one(Value::Boolean(found(lua, &io, &args[0]).is_some_and(|p| p.on))))
        })?,
    )?;
    let io = shared.clone();
    property.set(
        "getText",
        lua.create_function(move |lua, args: MultiValue| {
            if args.len() != 1 {
                return Ok(MultiValue::new());
            }
            let text = found(lua, &io, &args[0]).map_or("", |p| p.text.as_str());
            Ok(one(Value::String(lua.create_string(text)?)))
        })?,
    )?;
    globals.set("property", property)?;

    // For a client that draws. Inside `onDraw` ([`Script::draw`]) the
    // screen's size is told and everything else draws nothing.
    let screen = lua.create_table()?;
    for (name, takes) in SCREEN {
        let io = shared.clone();
        let size = ["getWidth", "getHeight"].iter().position(|n| *n == name);
        screen.set(
            name,
            lua.create_function(move |lua, args: MultiValue| {
                if takes.is_some_and(|(fewest, most)| args.len() < fewest || args.len() > most) {
                    return Ok(MultiValue::new());
                }
                if !io.in_draw.load(Relaxed) {
                    return Err(outside(lua, "attempting to use screen function outside onDraw"));
                }
                // A number of Lua's, not an integer (0x1401FBF30).
                Ok(size.map_or_else(MultiValue::new, |k| one(Value::Number(f64::from(io.screen[k].load(Relaxed))))))
            })?,
        )?;
    }
    globals.set("screen", screen)?;

    let map = lua.create_table()?;
    map.set(
        "screenToMap",
        lua.create_function(|lua, args: MultiValue| {
            let Some(([map_x, map_y, _, _, _, pixel_x, pixel_y], [w, h, k, kh])) = map_arguments(lua, &args) else {
                return Ok(MultiValue::new());
            };
            let x = (map_x - k * 0.5) + (pixel_x / w) * k;
            let y = (map_y - kh * 0.5) + ((h - pixel_y) / h) * kh;
            Ok(MultiValue::from_vec(vec![Value::Number(f64::from(x)), Value::Number(f64::from(y))]))
        })?,
    )?;
    map.set(
        "mapToScreen",
        lua.create_function(|lua, args: MultiValue| {
            let Some(([map_x, map_y, _, _, _, world_x, world_y], [w, h, k, kh])) = map_arguments(lua, &args) else {
                return Ok(MultiValue::new());
            };
            let x = ((world_x - map_x) + k * 0.5) / k * w;
            let y = h - ((world_y - map_y) + kh * 0.5) / kh * h;
            Ok(MultiValue::from_vec(vec![Value::Number(f64::from(x)), Value::Number(f64::from(y))]))
        })?,
    )?;
    globals.set("map", map)?;

    let r#async = lua.create_table()?;
    let io = shared.clone();
    r#async.set(
        "httpGet",
        lua.create_function(move |lua, args: MultiValue| {
            if args.len() == 2 {
                let request = match &args[1] {
                    Value::String(text) => Some(text.clone()),
                    Value::Integer(_) | Value::Number(_) => lua.coerce_string(args[1].clone())?,
                    _ => None,
                };
                if let Some(request) = request {
                    io.asked.ask(addon::cvt64(number(lua, &args[0])), &request.as_bytes());
                    io.asks.store(true, Relaxed);
                }
            }
            Ok(())
        })?,
    )?;
    globals.set("async", r#async)?;
    // The original hands the text to a debugger, if one listens.
    let debug = lua.create_table()?;
    debug.set("log", lua.create_function(|_, _: MultiValue| Ok(()))?)?;
    globals.set("debug", debug)?;
    drop(globals);
    Ok(lua)
}

/// Takes out of a table everything but what is named.
pub(crate) fn only(table: &Table, names: &[&str]) -> mlua::Result<()> {
    let mut others = Vec::new();
    for pair in table.pairs::<Value, Value>() {
        let (key, _) = pair?;
        let kept = match &key {
            Value::String(name) => name.to_str().is_ok_and(|name| names.contains(&&*name)),
            _ => false,
        };
        if !kept {
            others.push(key);
        }
    }
    for key in others {
        table.raw_set(key, Value::Nil)?;
    }
    Ok(())
}

fn one(value: Value) -> MultiValue {
    MultiValue::from_vec(vec![value])
}

/// The error of a function used where it does not work, with the line of
/// the script that called it in front, as the original words it.
fn outside(lua: &Lua, what: &str) -> mlua::Error {
    // `%u`: 4294967295 where a function of Lua's own called it.
    let line = lua.inspect_stack(1).map_or(0, |caller| caller.curr_line()) as u32;
    mlua::Error::runtime(format!("{line}: {what}"))
}

/// `input` and `output` are an error anywhere but inside `onTick`.
fn inside_tick(lua: &Lua, io: &Shared, table: &str) -> mlua::Result<()> {
    match io.in_tick.load(Relaxed) {
        true => Ok(()),
        false => Err(outside(lua, &format!("attempting to use {table} function outside onTick"))),
    }
}

/// A value as a number, the way the game's functions take every argument:
/// a number, a text that reads as one, and 0 for anything else.
fn number(lua: &Lua, value: &Value) -> f64 {
    match value {
        Value::Integer(n) => *n as f64,
        Value::Number(n) => *n,
        Value::String(_) => lua.coerce_number(value.clone()).ok().flatten().unwrap_or(0.0),
        _ => 0.0,
    }
}

/// A channel number a script gave, as a place in a signal: 1 to 32, cut
/// to a whole number towards 0. The original (v1.15.33, all four functions)
/// converts to 64 bits and looks at the lower half: 2^32 + 1 is channel 1.
fn channel(index: f64) -> Option<usize> {
    let place = addon::cvt64(index).wrapping_sub(1);
    (place < CHANNELS as u32).then_some(place as usize)
}

/// The property a script asks for by its label: a text, or a number as
/// Lua writes it. The label is taken up to its first zero byte, and none
/// is found for an empty one.
fn found<'a>(lua: &Lua, io: &'a Shared, label: &Value) -> Option<&'a Property> {
    let label = match label {
        Value::String(text) => text.clone(),
        Value::Integer(_) | Value::Number(_) => lua.coerce_string(label.clone()).ok().flatten()?,
        _ => return None,
    };
    let label = label.as_bytes();
    let label = &label[..label.iter().position(|b| *b == 0).unwrap_or(label.len())];
    if label.is_empty() {
        return None;
    }
    io.properties.iter().find(|p| p.label.as_bytes() == label)
}

/// The seven arguments of the functions of `map`, and what both make of
/// them: the screen's width and height, at least 1, and how many metres
/// it shows across and down.
fn map_arguments(lua: &Lua, args: &MultiValue) -> Option<([f32; 7], [f32; 4])> {
    if args.len() != 7 {
        return None;
    }
    let given: [f32; 7] = std::array::from_fn(|at| number(lua, &args[at]) as f32);
    let zoom = match given[2] {
        zoom if zoom >= 50.0 => 50.0,
        zoom if zoom > 0.1 => zoom,
        // What is no number too.
        _ => 0.1,
    };
    // `maxss`: what is no number stays so.
    let at_least_one = |v: f32| if v < 1.0 { 1.0 } else { v };
    let (w, h) = (at_least_one(given[3]), at_least_one(given[4]));
    let k = zoom * 1000.0;
    Some((given, [w, h, k, k / (w / h)]))
}

/// An error as the original keeps it: the first line of what Lua says,
/// from the number of the script's line on (what follows the last colon
/// but one), without the interpreter's trace.
pub(crate) fn reason(error: &mlua::Error) -> String {
    let mut error = error;
    while let mlua::Error::CallbackError { cause, .. } = error {
        error = cause;
    }
    let text = match error {
        mlua::Error::RuntimeError(text) | mlua::Error::MemoryError(text) => text.clone(),
        mlua::Error::SyntaxError { message, .. } => message.clone(),
        other => other.to_string(),
    };
    let line = text.lines().next().unwrap_or("").trim();
    let from = line.rmatch_indices(':').nth(1).map_or(0, |(at, _)| at + 1);
    line[from..].trim().chars().take(300).collect()
}

/// What loading the scripts of a vehicle costs, part by part: the script's
/// state made (`sandbox`), its text compiled, and all of [`Script::new`]
/// (which runs the text). `SW_BENCH_LUA=<vehicle.xml>`: every script of
/// that vehicle file; prints `physics: lua` lines.
#[cfg(test)]
mod bench {
    use super::*;

    fn unescape(text: &str) -> String {
        let mut out = String::with_capacity(text.len());
        let mut rest = text;
        while let Some(at) = rest.find('&') {
            out.push_str(&rest[..at]);
            rest = &rest[at..];
            let end = rest.find(';').unwrap_or(rest.len() - 1);
            let entity = &rest[1..end];
            match entity {
                "lt" => out.push('<'),
                "gt" => out.push('>'),
                "amp" => out.push('&'),
                "quot" => out.push('"'),
                "apos" => out.push('\''),
                _ if entity.starts_with("#x") => out.extend(u32::from_str_radix(&entity[2..], 16).ok().and_then(char::from_u32)),
                _ if entity.starts_with('#') => out.extend(entity[1..].parse().ok().and_then(char::from_u32)),
                _ => out.push_str(&rest[..=end]),
            }
            rest = &rest[end + 1..];
        }
        out.push_str(rest);
        out
    }

    #[test]
    fn what_loading_scripts_costs() {
        let Ok(path) = std::env::var("SW_BENCH_LUA") else { return };
        let text = std::fs::read_to_string(&path).unwrap();
        let scripts: Vec<String> = text.split("script=\"").skip(1).map(|s| unescape(&s[..s.find('"').unwrap_or(0)])).collect();
        let bytes: usize = scripts.iter().map(String::len).sum();
        let shared = || Arc::new(Shared::new(Arc::from(Vec::new()), Default::default()));
        let ms = |d: std::time::Duration| d.as_secs_f64() * 1e3;
        let started = Instant::now();
        let states: Vec<Lua> = scripts.iter().map(|_| sandbox(&shared()).unwrap()).collect();
        let made = started.elapsed();
        let started = Instant::now();
        for (lua, script) in states.iter().zip(&scripts) {
            let _ = lua.load(script.as_bytes()).set_mode(ChunkMode::Text).into_function();
        }
        let compiled = started.elapsed();
        drop(states);
        let started = Instant::now();
        let all: Vec<Script> = scripts.iter().map(|s| Script::new(s.as_bytes(), Vec::new())).collect();
        let whole = started.elapsed();
        let mut sources: Vec<&[u8]> = all.iter().map(|s| s.source()).collect();
        sources.sort();
        sources.dedup();
        eprintln!(
            "physics: lua: {} script(s), {bytes} bytes, {} different: states made {:.1} ms, texts compiled {:.1} ms, Script::new in all {:.1} ms",
            scripts.len(),
            sources.len(),
            ms(made),
            ms(compiled),
            ms(whole)
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    thread_local! {
        /// This thread's own [`TIME_LIMIT_MS`].
        pub(super) static LIMIT: Cell<Option<u32>> = const { Cell::new(None) };
        /// How often the clock was looked at, which it goes by then instead
        /// of the time.
        pub(super) static LOOKS: Cell<Option<u32>> = const { Cell::new(None) };
    }

    extern "C" {
        /// The nodes this thread went through in tables on long ways.
        fn sw_lua_ways() -> usize;
    }

    /// One `onTick` that is stopped when the clock was looked at more than
    /// ten times, and how far it went through tables.
    fn looked_at_tick(load: &str, tick: &str) -> (Script, usize) {
        let mut script = Script::new(format!("{load}\nfunction onTick()\n{tick}\nend"), Vec::new());
        assert_eq!(script.error(), None, "{load:.200}");
        // SAFETY: a counter of this thread's.
        let before = unsafe { sw_lua_ways() };
        LIMIT.set(Some(10));
        LOOKS.set(Some(0));
        script.tick(&Composite::default(), &mut Composite::default());
        LOOKS.set(None);
        LIMIT.set(None);
        (script, unsafe { sw_lua_ways() } - before)
    }

    /// One `onTick` of a script with a limit of `limit` ms, which it is
    /// loaded without.
    fn guarded_tick(source: &str, limit: u32) -> Script {
        let mut script = Script::new(source, Vec::new());
        assert_eq!(script.error(), None, "{source:.60}");
        LIMIT.set(Some(limit));
        script.tick(&Composite::default(), &mut Composite::default());
        LIMIT.set(None);
        script
    }

    /// With `--lua-guard` a script is stopped inside Lua's own functions
    /// too, with the words it is stopped with elsewhere. Every one of these
    /// takes seconds.
    #[test]
    fn a_long_call_inside_luas_library_is_stopped_with_the_guard() {
        for call in [
            "string.find(('a'):rep(150), '.-.-.-.-b')",
            "string.match(('a'):rep(150), '.-.-.-.-b')",
            "string.gsub(('a'):rep(1500), 'a-a-b', '')",
            "('('):rep(1 << 21):find('%b()')",
            "table.move({}, 1, 1 << 28, 2)",
        ] {
            let script = guarded_tick(&format!("function onTick()\n{call}\nend"), 20);
            assert_eq!(script.error(), Some("max execution time exceeded (1000ms). stopped at line 2"), "{call}");
            assert!(script.timed_out() && script.stopped() == STOPPED_IN_TICK, "{call}");
        }
        // Nothing else of a script changes: what ends in time ends as ever.
        let quick = guarded_tick("function onTick() a = ('a'):rep(120):find('.-b') b = ('ab'):rep(3, ',') end", 500);
        assert_eq!(quick.error(), None);
    }

    /// So it is between the instructions of which each goes through a long
    /// text: none of these gets to the hundredth, where the hook looks.
    #[test]
    fn instructions_on_long_texts_look_at_the_time_themselves() {
        for (what, texts) in [
            ("x = a < b", "a = ('a'):rep(1 << 24) b = a .. 'b'"),
            ("x = a <= b", "a = ('a'):rep(1 << 24) b = a .. 'b'"),
            ("x = a == b", "a = ('a'):rep(1 << 24) b = ('a'):rep(1 << 24)"),
            ("x = a + 1", "a = ('0'):rep(1 << 24) .. '1'"),
            ("x = a | 1", "a = ('0'):rep(1 << 24) .. '1'"),
            ("x = a .. 'b'", "a = ('a'):rep(1 << 24)"),
        ] {
            let script = guarded_tick(&format!("{texts} function onTick() {} end", format!("{what} ").repeat(400)), 1);
            // Its load took a few hundred instructions at the most, and is
            // counted in the longest call.
            assert!(script.timed_out(), "{what}: {:?}", script.error());
            assert_eq!(script.shared.instructions.load(Relaxed), 0, "{what}");
        }
    }

    /// A number whose hash is `u`, of 2^30 to 2^31.
    const HASHED: &str = "function hashed(u) return (u + 0.25) / 2^31 end\n";

    /// Keys that all come to one place when their table grows were put into
    /// it by going through all of them for each: 5 s within an instruction.
    #[test]
    fn a_table_grows_in_as_many_steps_as_it_has_keys() {
        // 2^n keys, each in a place of its own among as many.
        let load = |n: u32| format!("{HASHED} t, m = {{}}, 2^{} - 1 for j = 0, 2^{} - 1 do for r = 0, 15 do t[hashed(2^30 + j * m) + r / 2^45] = r end end", n + 1, n - 4);
        let (script, ways) = looked_at_tick(&load(16), "t[0.3] = 1");
        assert_eq!(script.error(), None);
        assert!((1 << 16..1 << 19).contains(&ways), "{ways}");
        // All of them are there. (To walk through them is long in the
        // original too.)
        let mut script = Script::new(format!("{} function onTick() t[0.3] = 0 n, s = 0, 0 for k, v in next, t do n = n + 1 s = s + v end output.setNumber(1, n) output.setNumber(2, s) end", load(13)), Vec::new());
        let mut output = Composite::default();
        script.tick(&Composite::default(), &mut output);
        assert_eq!(output.numbers[..2], [8193.0, 512.0 * 120.0], "{:?}", script.error());
    }

    /// Nor do keys that take each other's places hold it up: for each of the
    /// second half all of the first are gone through.
    #[test]
    fn a_table_that_grows_too_long_is_left_off() {
        let load = format!(
            "{HASHED} t, m, old = {{}}, 2^15 - 1, 2^14 - 1\n\
             -- One place in the new table, the upper half of the old one.\n\
             base = 2^30 // m + 1\n\
             for j = 0, 2^13 - 2 do u = (base + j) * m + 7 while (u % old) < 2^13 do u = u + m * 2^13 end t[hashed(u)] = 1 end\n\
             -- The places those take there, the lower half.\n\
             for q = 1, 2^13 - 1 do u = (base + 1) * m - q u = u + m * ((q - u) % old) t[hashed(u)] = 1 end\n"
        );
        let (script, ways) = looked_at_tick(&load, "for i = 1, 9 do t[i + 0.3] = 1 end");
        assert!(script.timed_out(), "{ways} {:?}", script.error());
        assert!(ways < 1 << 20, "{ways}");
    }

    /// A drawing whose time is up does not cost the script what is in a table
    /// that grows then: its `onTick` goes on with it. Only what would take
    /// too long all the same is left off, and the script stopped.
    #[test]
    fn a_table_that_grows_in_a_drawing_stays_whole() {
        // It is full, with 2^15 keys.
        let source = "t = {} for i = 1, 1 << 15 do t['k' .. i] = i end
            function onDraw() t.one = 1 end
            function onTick() local n = 0 for i = 1, 1 << 15 do if t['k' .. i] == i then n = n + 1 end end output.setNumber(1, n) end";
        let (mut stopped, mut drawn) = (0, 0);
        for limit in 0..12 {
            let mut script = Script::new(source, Vec::new());
            LIMIT.set(Some(limit));
            LOOKS.set(Some(0));
            script.draw(32, 32);
            LOOKS.set(None);
            LIMIT.set(None);
            if script.error().is_some() {
                stopped += 1;
                continue;
            }
            drawn += u32::from(script.draw_error().is_none());
            let mut output = Composite::default();
            script.tick(&Composite::default(), &mut output);
            assert_eq!((script.error(), output.numbers[0]), (None, 32768.0), "a limit of {limit}, {:?}", script.draw_error());
        }
        assert!(stopped < 4 && (1..12 - stopped).contains(&drawn), "{stopped} stopped, {drawn} drawn");
    }

    /// And every way through a chain of keys is seen before the next
    /// instruction, or the next element in a library: none of these comes to
    /// its hundredth.
    #[test]
    fn long_ways_through_a_table_are_looked_at() {
        let numbers = "t = {} for i = 1, 1 << 14 do t[i << 32] = i end ";
        let long = "t = {} a = ('a'):rep(1 << 16) for i = 1, 400 do t[a .. (' '):rep(31) .. i // 100 .. i // 10 % 10 .. i % 10 .. (' '):rep(31)] = i end \
                    b = a .. ('b'):rep(65)";
        for (what, load, tick) in [
            ("a number", numbers, "x = t[1 << 50] ".repeat(16)),
            ("a new number", numbers, (0..16).map(|i| format!("t[{}] = 1 ", (100_000u64 + i) << 32)).collect()),
            ("text", long, "x = t[b] ".repeat(16)),
            ("unpack", numbers, "table.unpack(t, 101, 200)".into()),
            ("move", numbers, "table.move(t, 101, 200, 1, {})".into()),
            ("gsub", numbers, "string.gsub(s, '.', t)".into()),
            ("the end", "t = {} for i = 1, 1 << 16 do t[i + 0.5] = i end for i = 1, 1 << 16 do t[i + 0.5] = nil end", "x = next(t) ".repeat(16)),
            ("all arguments", &format!("t = {{}} for i = 1, 4000 do t[i] = i end function f(...) local x {} end", "x = {...} ".repeat(16)), "f(table.unpack(t))".into()),
        ] {
            let (script, ways) = looked_at_tick(&format!("{load} s = ('x'):rep(100)"), &tick);
            assert!(script.timed_out(), "{what}: {ways} {:?}", script.error());
        }
        // What every script does is not concerned.
        let honest = "t = {} for i = 1, 2000 do t[i] = i t['k' .. i] = i t[i + 0.5] = i end";
        let (script, ways) = looked_at_tick(honest, "for i = 1, 20 do x = t[i] + t['k' .. i] + t[i + 0.5] end");
        assert_eq!((script.error(), ways), (None, 0));
    }

    /// Short texts of the same hash are one list in Lua's own table, gone
    /// through for each new one and for each that is freed.
    #[test]
    fn texts_of_one_hash_are_not_one_list() {
        // Pieces of three letters that lead from one hash to the same other.
        let step = |mut h: u32, piece: [u8; 3]| {
            for c in piece.into_iter().rev() {
                h ^= (h << 5).wrapping_add(h >> 2).wrapping_add(u32::from(c));
            }
            h
        };
        let mut h = 0x5753 ^ 39;
        let mut pieces = Vec::new();
        for _ in 0..13 {
            let mut seen = std::collections::HashMap::new();
            let (a, b, next) = (0u32..)
                .find_map(|i| {
                    let piece = [i, i / 60, i / 3600].map(|k| b'0' + (k % 60) as u8);
                    let after = step(h, piece);
                    seen.insert(after, piece).filter(|p| *p != piece).map(|p| (p, piece, after))
                })
                .unwrap();
            pieces.insert(0, format!("{{[[{}]],[[{}]]}}", String::from_utf8_lossy(&a), String::from_utf8_lossy(&b)));
            h = next;
        }
        let load = format!(
            "p, all = {{{}}}, {{}} function text(n) local q = {{}} for i = 1, 13 do q[i] = p[i][1 + (n >> i - 1 & 1)] end return table.concat(q) end",
            pieces.join(",")
        );
        // SAFETY: a counter of this thread's.
        let before = unsafe { sw_lua_ways() };
        let script = Script::new(format!("{load} for n = 1, 8000 do all[n] = text(n) end"), Vec::new());
        assert_eq!(script.error(), None);
        let ways = unsafe { sw_lua_ways() } - before;
        assert!((1..100_000).contains(&ways), "{ways}");
        // They are the same texts still, and walked in the same order.
        let same = "for n = 1, 8000 do assert(all[n] == text(n)) end";
        assert_eq!(Script::new(format!("assert = function(x) if not x then x() end end {load} for n = 1, 8000 do all[n] = text(n) end {same}"), Vec::new()).error(), None);
    }

    /// 844 bytes of a vehicle held 953 MB for as long as it was there.
    #[test]
    fn a_scripts_memory_has_an_end() {
        // Of the memory only: on a busy machine its scripts take their second.
        LIMIT.set(Some(60_000));
        let room = Arc::new(room::Room::default());
        let new = |source: &str| Script::within(source, Vec::new(), &room, &Default::default());
        let at_once = new("s = string.rep('x', 1000000000)");
        let out = |script: &Script| script.error().is_some_and(|why| why.contains("not enough memory"));
        assert!(out(&at_once), "{:?}", at_once.error());
        assert_eq!((at_once.stopped(), room.held()), (STOPPED_AT_LOAD, 0));
        let mut slowly = new("t = {} function onTick() t[#t + 1] = string.rep('x', 1000000) end");
        let ticks = (1..200).find(|_| {
            slowly.tick(&Composite::default(), &mut Composite::default());
            assert!(room.held() <= room::CHIPS.script);
            slowly.error().is_some()
        });
        assert!(ticks.is_some_and(|n| (100..=135).contains(&n)), "{ticks:?}");
        assert!(out(&slowly), "{:?}", slowly.error());
        bin::emptied();
        assert_eq!((slowly.stopped(), room.held()), (STOPPED_IN_TICK, 0));
        // What is thrown away does not count.
        let mut wasteful = new("function onTick() for i = 1, 100 do s = string.rep('x', 1000000 + i) end end");
        for _ in 0..3 {
            wasteful.tick(&Composite::default(), &mut Composite::default());
        }
        assert_eq!(wasteful.error(), None);
        // One that keeps nearly all it may would collect the whole of it
        // again for every little it throws away.
        let mut full = new("s = 'x' for i = 1, 26 do s = s .. s end t = s:sub(1, 52 << 20) function onTick() for i = 1, 100 do x = string.rep('x', 3000000 + i) end end");
        assert_eq!(full.error(), None);
        full.tick(&Composite::default(), &mut Composite::default());
        assert!(out(&full), "{:?}", full.error());
    }

    #[test]
    fn a_vehicles_scripts_share_their_memory() {
        let room = Arc::new(room::Room::default());
        let source = "s = string.rep('x', 50 << 20)";
        let all: Vec<Script> = (0..10).map(|_| Script::within(source, Vec::new(), &room, &Default::default())).collect();
        assert_eq!(all.iter().filter(|s| s.error().is_none()).count(), 4);
        assert!(room.held() <= 256 << 20 && room.held() >= 200 << 20);
        // Another vehicle's are not concerned.
        assert_eq!(Script::new(source, Vec::new()).error(), None);
        let copies = Arc::new(room::Room::default());
        assert_eq!(all[0].again(&copies, &Default::default()).error(), None);
        drop(all);
        bin::emptied();
        assert_eq!((room.held(), copies.held()), (0, 0));
        // Nor is there no end of scripts that hold nothing.
        let small: Vec<Script> = (0..200).map(|_| Script::within("", Vec::new(), &room, &Default::default())).collect();
        assert!(room.held() >= 200 * 10_000, "{}", room.held());
        drop(small);
    }

    /// The scripts of a document whose texts do not end cost a few limits,
    /// not one each; and none of them costs one again in a copy.
    #[test]
    fn endless_texts_share_the_time_to_load() {
        LIMIT.set(Some(5));
        let loading = room::Loading::default();
        let load = |text: &str| Script::within(text, Vec::new(), &Default::default(), &loading);
        let honest = load("function onTick() end");
        let all: Vec<Script> = (0..40).map(|_| load("while true do end")).collect();
        let late = load("function onTick() end");
        LIMIT.set(None);
        assert_eq!(honest.error(), None);
        let ran = all.iter().filter(|s| s.timed_out()).count();
        assert!((1..=8).contains(&ran), "{ran}");
        let why = Some("stopped: the scripts of this vehicle take too long to load");
        assert!(all[ran..].iter().all(|s| s.error() == why && s.stopped() == STOPPED_AT_LOAD && s.worst_call() == 0));
        assert_eq!(late.error(), why);
        let copy = all[0].clone();
        assert!(copy.timed_out() && copy.worst_call() == 0 && copy == all[0]);
        // Without the guard every one of them has the original's second.
        let loading = room::Loading::default();
        (0..9).for_each(|_| loading.took(std::time::Duration::ZERO, true));
        assert_eq!(Script::within("", Vec::new(), &Default::default(), &loading).error(), None);
    }

    /// `luaL_traceback` walks to the last calls in its own way
    /// (`lua-src/lua-5.3.6/lauxlib.c`): what it says is as before.
    #[test]
    fn a_trace_has_the_first_and_the_last_calls() {
        // SAFETY: the test's own text.
        let lua = unsafe { Lua::unsafe_new_with(StdLib::ALL, LuaOptions::new()) };
        let lines: mlua::Function = lua
            .load(
                "local function both()
                    local trace, there = {}, {}
                    for line in debug.traceback('', 1):gmatch('\\n\\t([^\\n]*)') do trace[#trace + 1] = line:match('^.-:%d*:?') or line end
                    local level = 1
                    while true do
                        local at = debug.getinfo(level, 'Sl')
                        if not at then break end
                        there[level] = at.short_src .. ':' .. (at.currentline > 0 and at.currentline .. ':' or '')
                        level = level + 1
                    end
                    return trace, there
                end
                local function deep(n)
                    local a, b
                    if n == 0 then
                        a, b = both()
                        return a, b
                    end
                    if n % 2 == 0 then
                        a, b = deep(n - 1)
                    else
                        a, b = deep(n - 1)
                    end
                    return a, b
                end
                return deep",
            )
            .set_name("=trace")
            .eval()
            .unwrap();
        for depth in [0, 1, 5, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 50, 1001] {
            let (trace, there): (Vec<String>, Vec<String>) = lines.call(depth).unwrap();
            let expected = if there.len() > 22 {
                let mut some = there[..10].to_vec();
                some.push("...".into());
                some.extend_from_slice(&there[there.len() - 11..]);
                some
            } else {
                there.clone()
            };
            // The first is where each of the two was asked for.
            assert_eq!(trace[1..], expected[1..], "{depth}");
        }
    }

    #[test]
    fn the_original_clock_checks_more_than_1000_wrapping_milliseconds() {
        assert!(!time_limit_exceeded(1000, 0));
        assert!(time_limit_exceeded(1001, 0));
        assert!(!time_limit_exceeded(499, u32::MAX - 500));
        assert!(time_limit_exceeded(500, u32::MAX - 500));
    }

    /// Lua 5.3 seeds its string hashes with the time and four addresses
    /// (`makeseed`), so two states walked the same table in different
    /// orders; with the seed fixed (`lua-src/lua-5.3.6/lstate.c`) every
    /// state walks it in one order, in every run.
    #[test]
    fn tables_are_walked_in_the_same_order_by_every_state() {
        let order = || -> String {
            let lua = Lua::new_with(StdLib::MATH | StdLib::STRING | StdLib::TABLE, LuaOptions::new()).unwrap();
            // A heap of other states in between moves this one's address.
            let _others: Vec<Lua> = (0..3).map(|_| Lua::new()).collect();
            lua.load(
                "local t = {} for i = 1, 40 do t['key' .. i] = i end
                 local s = '' for k in pairs(t) do s = s .. k .. ',' end return s",
            )
            .eval::<String>()
            .unwrap()
        };
        let first = order();
        for _ in 0..8 {
            assert_eq!(order(), first);
        }
    }

    fn signal(bools: u32, numbers: &[(usize, f32)]) -> Composite {
        let mut signal = Composite { bools, ..Composite::default() };
        for (channel, value) in numbers {
            signal.numbers[channel - 1] = *value;
        }
        signal
    }

    fn property(label: &str, number: f32, text: &str, on: bool) -> Property {
        Property { label: label.into(), number, text: text.into(), on }
    }

    fn plain(source: &str) -> Script {
        Script::new(source, Vec::new())
    }

    /// One tick with nothing coming in, starting from nothing going out.
    fn run(script: &mut Script) -> Composite {
        let mut out = Composite::default();
        script.tick(&Composite::default(), &mut out);
        out
    }

    /// Makes the requests of port 7 at once and those of 8 never; the
    /// other ports' are the other tests'.
    fn fake_server() {
        requests::serve(|port, request, reply| {
            if port == 7 {
                let _ = reply.set([b"got ", request].concat());
            } else if port == 9 {
                ASKED.lock().unwrap().push(String::from_utf8_lossy(request).into_owned());
                let _ = reply.set(Vec::new());
            }
        });
    }
    static ASKED: std::sync::Mutex<Vec<String>> = std::sync::Mutex::new(Vec::new());

    /// Scripts run side by side ask in their order, however long each takes.
    #[test]
    fn requests_of_scripts_side_by_side_go_out_in_their_order() {
        fake_server();
        let mut scripts: Vec<Script> = (0..4)
            .map(|k| plain(&format!("function onTick() local a = 0 for i = 1, {} do a = a + i end async.httpGet(9, '/{k}') end", (4 - k) * 30_000)))
            .collect();
        for _ in 0..10 {
            let turns = turn::Turns::new(scripts.len());
            std::thread::scope(|scope| {
                for (k, script) in scripts.iter_mut().enumerate() {
                    let turns = &turns;
                    scope.spawn(move || turns.run_as(k, || run(script)));
                }
            });
            drop(turns);
            assert_eq!(std::mem::take(&mut *ASKED.lock().unwrap()), ["/0", "/1", "/2", "/3"]);
        }
    }

    /// The clock of a thread that waited for turns before its first script
    /// runs from then on like any other.
    #[test]
    fn time_waited_before_the_first_script_is_not_taken_off_later_ones() {
        let turns = turn::Turns::new(2);
        std::thread::scope(|scope| {
            scope.spawn(|| turns.run_as(0, || std::thread::sleep(std::time::Duration::from_millis(400))));
            scope.spawn(|| {
                turns.run_as(1, || turn::ordered(|| ()));
                assert!(turn::waited().as_millis() > 200);
                let began = monotonic_millis();
                std::thread::sleep(std::time::Duration::from_millis(100));
                assert!(monotonic_millis() - began >= 90);
            });
        });
    }

    #[test]
    fn a_request_is_answered_after_a_tick() {
        fake_server();
        let mut script = plain(
            "n = 0 told = {} seen = 0
             async.httpGet(7, '/load')
             async.httpGet(7) async.httpGet(7, '/x', 1) async.httpGet(0, '/x') async.httpGet(65536, '/x') async.httpGet(7, '')
             async.httpGet(7, 'a\\nb') async.httpGet(7, '\\127') async.httpGet(7, string.rep('a', 4001)) async.httpGet(7, {})
             function onTick()
               n = n + 1
               if n == 1 then async.httpGet('7.9', 12) async.httpGet(7, string.rep('a', 4000)) end
               output.setNumber(1, #told)
               output.setNumber(2, #(told[3] or ''))
               output.setBool(1, told[1] == '7 /load got /load' and told[2] == '7 12 got 12')
             end
             function httpReply(port, request, reply) told[#told + 1] = port .. ' ' .. request .. ' ' .. reply end",
        );
        assert_eq!(script.error(), None);
        // One is set off a tick, after the script's own; what was refused
        // is no request.
        let told: Vec<f32> = (0..6).map(|_| run(&mut script).numbers[0]).collect();
        assert_eq!(told, [0.0, 1.0, 2.0, 3.0, 3.0, 3.0]);
        let out = run(&mut script);
        assert_eq!((out.bools, out.numbers[1]), (1, 2.0 + 4000.0 + 1.0 + 4.0 + 4000.0));
    }

    #[test]
    fn four_requests_are_under_way_at_most_and_a_wrong_reply_stops_the_script() {
        fake_server();
        let mut script = plain("for i = 1, 4 do async.httpGet(8, '/slow') end async.httpGet(7, '/late') function onTick() output.setNumber(1, t or 0) end function httpReply() t = 1 end");
        for _ in 0..20 {
            assert_eq!(run(&mut script).numbers[0], 0.0);
        }
        assert_eq!(script.under_way.len(), requests::MOST_UNDER_WAY);
        // `output` works in `onTick` only, and an error is an error.
        let mut script = plain("async.httpGet(7, '/') function onTick() end function httpReply() output.setNumber(1, 1) end");
        run(&mut script);
        assert_eq!(script.stopped(), STOPPED_IN_REPLY);
        // What waits is bounded.
        let mut script = plain("function onTick() for i = 1, 5000 do async.httpGet(8, string.rep('a', 4000)) end end");
        run(&mut script);
        let waiting = std::iter::from_fn(|| script.shared.asked.take()).count();
        assert!((4000..4200).contains(&waiting), "{waiting}");
        // One that has no `httpReply` goes on.
        let mut script = plain("async.httpGet(7, '/') function onTick() output.setNumber(1, 5) end");
        run(&mut script);
        assert_eq!((run(&mut script).numbers[0], script.stopped()), (5.0, 0));
    }

    #[test]
    fn a_script_reads_its_inputs_and_sets_its_outputs_each_tick() {
        let mut script = Script::new(
            "count = 0\n\
             function onTick()\n\
               count = count + 1\n\
               output.setNumber(1, input.getNumber(3) * 2 + count)\n\
               output.setBool(2, input.getBool(1) and not input.getBool(32))\n\
               output.setNumber(32, property.getNumber('Gain'))\n\
               output.setBool(32, property.getBool('Armed'))\n\
               if property.getText('Name') == 'pump' then output.setNumber(5, 7) end\n\
             end",
            vec![property("Gain", 1.5, "1.5", false), property("Armed", 0.0, "on", true), property("Name", 0.0, "pump", false)],
        );
        assert_eq!((script.error(), script.stopped()), (None, 0));
        let mut out = Composite::default();
        script.tick(&signal(1, &[(3, 10.0)]), &mut out);
        assert_eq!((out.numbers[0], out.numbers[4], out.numbers[31]), (21.0, 7.0, 1.5));
        assert_eq!(out.bools, 1 << 1 | 1 << 31);
        // Its own variables last from tick to tick; so does what it put
        // out and does not set again.
        script.tick(&signal(1 | 1 << 31, &[(3, 0.5)]), &mut out);
        assert_eq!((out.numbers[0], out.numbers[4]), (3.0, 7.0));
        assert_eq!(out.bools, 1 << 31);
        // What is going out is the caller's: the script only writes what
        // it sets.
        out.numbers[4] = -1.0;
        out.numbers[9] = 4.0;
        script.tick(&signal(0, &[]), &mut out);
        assert_eq!((out.numbers[0], out.numbers[4], out.numbers[9]), (3.0, 7.0, 4.0));
    }

    #[test]
    fn channels_that_are_none_and_values_that_are_no_numbers_do_nothing() {
        let mut script = plain(
            "function onTick()\n\
               output.setNumber(0, 5) output.setNumber(33, 5) output.setNumber('x', 5) output.setBool(40, true)\n\
               output.setNumber(1, input.getNumber(0) + input.getNumber(99) + 1)\n\
               output.setNumber(2, 1 / 0) output.setNumber(3, 'text') output.setNumber(4.9, 8) output.setNumber('6', '2.5')\n\
               output.setBool(1, input.getBool(-1)) output.setBool(2, 0) output.setBool(2 ^ 32 + 3, true)\n\
               output.setNumber(11, input.getNumber(2 ^ 32 + 1)) output.setBool(12, input.getBool(2 ^ 32 + 1))\n\
               output.setNumber(2 ^ 32 + 7, 1) output.setBool(0 / 0, true) output.setBool(nil, true)\n\
               output.setNumber(5, property.getNumber('missing')) output.setNumber(8, #property.getText(nil))\n\
               output.setNumber(9) output.setBool(9) output.setNumber(9, 1, 2)\n\
               async.httpGet(80, '/') debug.log('x')\n\
             end\n\
             function onDraw() screen.drawClear() end\n\
             function httpReply(port, request, reply) output.setNumber(10, 1) end",
        );
        let mut out = Composite::default();
        script.tick(&signal(1, &[(1, 7.0)]), &mut out);
        assert_eq!(script.error(), None);
        // A number that is not finite goes out as it is; a channel number
        // is taken modulo 2^32.
        assert_eq!(out.numbers[..11], [1.0, f32::INFINITY, 0.0, 8.0, 0.0, 2.5, 1.0, 0.0, 0.0, 0.0, 7.0]);
        // In Lua only nil and false are not true.
        assert_eq!(out.bools, 1 << 1 | 1 << 2 | 1 << 11);
        // A script that defines no onTick is quiet, and so is none at all.
        for source in ["x = 1", "", "onTick = 5"] {
            let mut idle = plain(source);
            assert_eq!((run(&mut idle), idle.error()), (Composite::default(), None), "{source:?}");
        }
    }

    #[test]
    fn a_function_given_the_wrong_number_of_arguments_gives_nothing() {
        let mut script = plain(
            "function onTick()\n\
               local a, b = input.getNumber(), input.getBool(1, 2)\n\
               local c, d = property.getNumber(), property.getText('a', 'b')\n\
               local e, f = map.screenToMap(1, 2, 3), map.mapToScreen()\n\
               output.setBool(1, a == nil and b == nil and c == nil and d == nil and e == nil and f == nil)\n\
               screen.drawLine(1, 2) screen.setColor(1) screen.drawTextBox(1, 2, 3, 4) screen.drawText()\n\
             end",
        );
        assert_eq!((run(&mut script).bools, script.error()), (1, None));
    }

    #[test]
    fn a_script_sees_what_the_original_shows_it_and_nothing_of_the_machine() {
        let gone = [
            "os", "io", "package", "require", "dofile", "loadfile", "load", "loadstring", "collectgarbage", "coroutine", "utf8", "print",
            "pcall", "xpcall", "error", "assert", "select", "setmetatable", "getmetatable", "rawget", "rawset", "rawequal", "rawlen",
            "_G", "_VERSION", "unpack", "bit32", "debug.getinfo", "debug.sethook", "debug.traceback", "math.pow", "table.maxn",
            "string.gfind",
        ];
        for name in gone {
            let mut script = plain(&format!("function onTick() output.setBool(1, {name} == nil) end"));
            assert_eq!((run(&mut script).bools, script.error()), (1, None), "{name}");
        }
        // Everything a script has, by name: the functions of the base
        // library the original leaves it, the three libraries, the game's
        // seven tables.
        let mut script = plain(
            "local names = {}\n\
             for name, value in pairs(_ENV) do\n\
               if type(value) == 'table' then for inner in pairs(value) do names[#names + 1] = name .. '.' .. inner end\n\
               else names[#names + 1] = name end\n\
             end\n\
             table.sort(names)\n\
             all = table.concat(names, ' ')\n\
             function onTick() output.setNumber(1, #names) output.setBool(1, all == property.getText('all')) end",
        );
        let mut all: Vec<String> = GLOBALS[..6].iter().map(|name| (*name).to_owned()).collect();
        let tables: [(&str, &[&str]); 3] = [("math", &MATH), ("table", &TABLE), ("string", &STRING)];
        for (table, names) in tables {
            all.extend(names.iter().map(|name| format!("{table}.{name}")));
        }
        all.extend(SCREEN.iter().map(|(name, _)| format!("screen.{name}")));
        for name in ["input.getBool", "input.getNumber", "output.setBool", "output.setNumber", "map.screenToMap", "map.mapToScreen"] {
            all.push(name.to_owned());
        }
        for name in ["property.getNumber", "property.getBool", "property.getText", "async.httpGet", "debug.log"] {
            all.push(name.to_owned());
        }
        all.sort();
        script = Script::new(script.source().to_vec(), vec![property("all", 0.0, &all.join(" "), false)]);
        let out = run(&mut script);
        assert_eq!((out.numbers[0], out.bools, script.error()), (all.len() as f32, 1, None));
        // The functions of string, table and math work, and a text has
        // its methods.
        let mut script = plain(
            "function onTick() output.setNumber(1, math.floor(math.pi) + #string.rep('ab', 3) + #table.pack(1, 2) + tonumber('4') + ('abc'):len()) end",
        );
        assert_eq!(run(&mut script).numbers[0], 18.0);
    }

    #[test]
    fn properties_answer_by_label_with_what_their_kind_has() {
        let properties = vec![
            property("Idle RPS", 6.0, "6", false),
            property("Mode", 2.5, "Knots", false),
            property("Armed", 0.0, "yes", true),
            property("Armed", 9.0, "second", false),
            property("12", 1.0, "", false),
            property("", 5.0, "nameless", true),
        ];
        let mut script = Script::new(
            "rps = property.getNumber('Idle RPS')\n\
             function onTick()\n\
               output.setNumber(1, rps) output.setNumber(2, property.getNumber('Mode')) output.setNumber(3, property.getNumber('Armed'))\n\
               output.setNumber(4, property.getNumber(12)) output.setNumber(5, property.getNumber('')) output.setNumber(6, property.getNumber('mode'))\n\
               output.setNumber(7, property.getNumber('Mode\\0x'))\n\
               output.setBool(1, property.getBool('Armed')) output.setBool(2, property.getBool('Mode')) output.setBool(3, property.getBool(''))\n\
               output.setBool(4, property.getText('Mode') == 'Knots' and property.getText('Armed') == 'yes' and property.getText('none') == '')\n\
             end",
            properties,
        );
        let out = run(&mut script);
        assert_eq!(script.error(), None);
        // Asked for while the text is first run; the first of a label
        // counts; a number is a label as Lua writes it; no label is no
        // property; labels are told apart by their case, and end where a
        // zero byte is.
        assert_eq!(out.numbers[..7], [6.0, 2.5, 0.0, 1.0, 0.0, 0.0, 2.5]);
        assert_eq!(out.bools, 1 | 1 << 3);
    }

    #[test]
    fn the_maps_two_functions_turn_places_into_pixels_and_back() {
        let mut script = plain(
            "function onTick()\n\
               local x, y = map.screenToMap(1000, 2000, 2, 64, 32, 16, 8)\n\
               output.setNumber(1, x) output.setNumber(2, y)\n\
               local px, py = map.mapToScreen(1000, 2000, 2, 64, 32, x, y)\n\
               output.setNumber(3, px) output.setNumber(4, py)\n\
               local far = map.screenToMap(0, 0, 900, 0, 0, 0.5, 0)\n\
               output.setNumber(5, far)\n\
               output.setNumber(6, (map.screenToMap(0, 0, 0 / 0, 1, 1, 0, 0)))\n\
               output.setNumber(7, (map.screenToMap(0, 0, 1, 0 / 0, 1, 0, 0)))\n\
             end",
        );
        let out = run(&mut script);
        assert_eq!(script.error(), None);
        // No number is a zoom of 0.1, but a width of none.
        assert_eq!((out.numbers[5], out.numbers[6].is_nan()), (-50.0, true));
        // Two kilometres across 64 pixels, one down 32: a quarter in from
        // the left and a quarter down from the top.
        assert_eq!(out.numbers[..4], [500.0, 2250.0, 16.0, 8.0]);
        // The zoom ends at 50, and a screen is at least a pixel wide.
        assert_eq!(out.numbers[4], -25000.0 + 0.5 * 50000.0);
    }

    /// `onDraw` on a server draws nothing, but what it leaves in the
    /// script's variables stays; an error or an endless loop in it ends
    /// the drawing and not the script.
    #[test]
    fn drawing_runs_on_draw_and_leaves_the_ticks_alone() {
        let mut script = plain(
            "function onTick() output.setNumber(1, w or 0) output.setNumber(2, h or 0) output.setNumber(3, n or 0) end
             function onDraw()
               w, h = screen.getWidth(), screen.getHeight()
               kind = math.type(w)
               screen.setColor(255, 0, 0) screen.drawText(1, 1, 'x') screen.drawMap(0, 0, 1)
               n = (n or 0) + (kind == 'float' and 1 or 100)
             end",
        );
        assert!(script.draws());
        assert_eq!(run(&mut script).numbers[..3], [0.0; 3]);
        script.draw(96, 64);
        script.draw(96, 64);
        assert_eq!(run(&mut script).numbers[..3], [96.0, 64.0, 2.0]);
        assert_eq!((script.error(), script.draw_error()), (None, None));

        for wrong in ["local x = nil + 1", "input.getBool(1)", "output.setNumber(1, 5)"] {
            let mut script = plain(&format!("function onTick() output.setNumber(1, n or 0) end function onDraw() n = (n or 0) + 1 {wrong} end"));
            script.draw(32, 32);
            script.draw(32, 32);
            assert!(script.draw_error().is_some(), "{wrong}");
            assert_eq!((run(&mut script).numbers[0], script.error()), (1.0, None), "{wrong}");
        }

        let mut without = plain("function onTick() output.setNumber(1, 3) end");
        assert!(!without.draws());
        without.draw(32, 32);
        assert_eq!((run(&mut without).numbers[0], without.draw_error()), (3.0, None));
    }

    #[test]
    fn inputs_outputs_and_the_screen_are_errors_where_they_do_not_work() {
        // While the text is first run nothing is inside onTick.
        for source in ["x = input.getNumber(1)", "output.setBool(1, true)", "\n\nlocal on = input.getBool(1)"] {
            let mut script = plain(source);
            assert_eq!(script.stopped(), STOPPED_AT_LOAD, "{source}");
            assert!(script.error().is_some_and(|e| e.contains("outside onTick")), "{:?}", script.error());
            assert_eq!(run(&mut script), Composite::default());
        }
        assert_eq!(plain("\n\nlocal on = input.getBool(1)").error(), Some("3: attempting to use input function outside onTick"));
        // The screen is never there on a server: a script that draws from
        // onTick is stopped by it, what it set before stays.
        for call in ["screen.setColor(1, 2, 3)", "screen.drawText(0, 0, 'x')", "local w = screen.getWidth()", "screen.drawClear()"] {
            let mut script = plain(&format!("function onTick() output.setBool(3, true) {call} output.setBool(4, true) end"));
            assert_eq!(run(&mut script).bools, 1 << 2, "{call}");
            assert_eq!(script.stopped(), STOPPED_IN_TICK, "{call}");
            assert!(script.error().is_some_and(|e| e.contains("outside onDraw")), "{:?}", script.error());
        }
        // Properties, the map and the two that do nothing work anywhere.
        let fine = plain("a = property.getNumber('x') b = map.screenToMap(0, 0, 1, 1, 1, 0, 0) async.httpGet(1, '/') debug.log(2)");
        assert_eq!(fine.error(), None);
    }

    #[test]
    fn a_script_that_fails_is_stopped_and_its_outputs_stay() {
        // A mistake in the text.
        let mut broken = plain("function onTick( output.setNumber(1, 1) end");
        assert!(broken.error().is_some_and(|e| e.starts_with("1: ")), "{:?}", broken.error());
        assert_eq!(broken.stopped(), STOPPED_AT_LOAD);
        assert_eq!(run(&mut broken), Composite::default());
        // A mistake while running, in the third tick.
        let mut script = plain("n = 0 function onTick()\n n = n + 1 output.setNumber(1, n)\n if n == 3 then local x = nil + 1 end end");
        let mut out = Composite::default();
        for expected in [1.0, 2.0, 3.0] {
            script.tick(&Composite::default(), &mut out);
            assert_eq!(out.numbers[0], expected);
        }
        assert!(script.error().is_some_and(|e| e.starts_with("3: ") && e.contains("arithmetic")), "{:?}", script.error());
        assert_eq!(script.stopped(), STOPPED_IN_TICK);
        script.tick(&Composite::default(), &mut out);
        assert_eq!(out.numbers[0], 3.0);
        // A script cannot catch what stops it, having neither pcall nor
        // error.
        let mut script = plain("function onTick() output.setBool(1, true) pcall(function() end) output.setBool(2, true) end");
        assert_eq!((run(&mut script).bools, script.stopped()), (1, STOPPED_IN_TICK));
        // A call is stopped after the source's one-second wall-clock limit.
        let endless = plain("while true do end");
        assert!(endless.error().is_some_and(|e| e.starts_with("max execution time exceeded (1000ms). stopped at line 1")), "{:?}", endless.error());
        let mut endless = plain("function onTick() output.setBool(1, true) while true do end end");
        assert_eq!(run(&mut endless).bools, 1);
        assert!(endless.error().is_some_and(|e| e.contains("max execution time exceeded")), "{:?}", endless.error());
        // Pattern functions keep their ordinary Lua behavior, both as
        // functions and as methods of a text.
        let mut parser = plain(
            "function onTick()\n\
               local s = 'speed=12.5;gear=3'\n\
               local speed = tonumber(s:match('speed=([%d.]+)'))\n\
               local pairs_found = 0 for k, v in s:gmatch('(%a+)=([%d.]+)') do pairs_found = pairs_found + 1 end\n\
               local masked = string.gsub(s, '%d', '#')\n\
               output.setNumber(1, speed + pairs_found + #masked + string.find(s, 'gear', 1, true))\n\
             end",
        );
        for _ in 0..1000 {
            assert_eq!(run(&mut parser).numbers[0], 12.5 + 2.0 + 17.0 + 12.0);
        }
        assert_eq!(parser.error(), None);
        // A costly-looking pattern that fails on its first character is not
        // precharged; the original checks the clock only after the C call.
        let mut quick_failure = plain(
            "local subject = string.rep('a', 4000) \
             function onTick() output.setBool(1, subject:find('b.-.-.-.-.-.-.-') ~= nil) end",
        );
        assert_eq!(run(&mut quick_failure).bools, 0);
        assert_eq!(quick_failure.error(), None);
        // The original has no Lua allocator cap, and the one here is far off.
        let mut large = plain("local data = string.rep('x', 40 * 1024 * 1024) function onTick() output.setNumber(1, #data) end");
        assert_eq!(large.error(), None);
        assert_eq!(run(&mut large).numbers[0], (40 * 1024 * 1024) as f32);
        // A compiled chunk is not taken for a script, and a text ends at
        // its first zero byte.
        let compiled = Script::new(b"\x1bLua\x53\0\x19\x93\r\n\x1a\n", Vec::new());
        assert!(compiled.error().is_some());
        assert_eq!(compiled.source(), b"\x1bLua\x53");
        let cut = Script::new(b"x = 1\0 this is no Lua", Vec::new());
        assert_eq!((cut.error(), cut.source()), (None, &b"x = 1"[..]));
    }

    #[test]
    fn a_text_is_cut_off_where_the_original_cuts_it() {
        // 8 192 bytes are kept: here the cut falls into a comment, and
        // the function behind it is never seen.
        let mut long = String::from("function onTick() output.setNumber(1, 1) end\n--");
        long += &"x".repeat(SOURCE_LIMIT);
        long += "\nfunction onTick() output.setNumber(1, 2) end";
        let mut script = plain(&long);
        assert_eq!((script.source().len(), script.error()), (SOURCE_LIMIT, None));
        assert_eq!(run(&mut script).numbers[0], 1.0);
    }

    #[test]
    fn a_copy_starts_anew_and_a_stopped_one_stays_stopped() {
        let mut script = Script::new("n = 0 function onTick() n = n + 1 output.setNumber(1, n) end", vec![property("a", 1.0, "", false)]);
        run(&mut script);
        run(&mut script);
        let mut copy = script.clone();
        assert!(copy == script);
        assert_eq!((run(&mut script).numbers[0], run(&mut copy).numbers[0]), (3.0, 1.0));
        let mut stopped = plain("function onTick() local x = nil + 1 end");
        run(&mut stopped);
        let mut copy = stopped.clone();
        assert!(copy == stopped && copy != script);
        assert_eq!((copy.stopped(), copy.error() == stopped.error()), (STOPPED_IN_TICK, true));
        assert_eq!(run(&mut copy), Composite::default());
    }
}
