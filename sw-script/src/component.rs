//! The scripts of component mods: the Lua of a part a mod brings (a
//! definition of class 66), which runs on the server.
//!
//! What such a script sees and what is done with its errors is the
//! original's (`server64.exe` v1.15.33, the state's functions are put in
//! by `sub_1402942F0`):
//!
//! * the base functions and libraries of an addon's script, and the tables
//!   `debug` (`log`), `matrix`, `parser` and `component`; no `server`;
//! * a function given another number of arguments than it takes is an
//!   error ("Wrong number of args"); what is no number reads as 0;
//! * `component.*` acts on the part at once, and gives whether there is
//!   such a slot or volume as its last value. Slots count from 0;
//! * the server calls `onAddToSimulation` when the vehicle is put into the
//!   world and `onRemoveFromSimulation` when it leaves it, `onParse`
//!   whenever the part's state is written or read, and `onTick(1)` every
//!   tick. `onRender` is a client's;
//! * the text is run anew each time the part comes into the world
//!   (`sub_14029E450`); a text that fails stops the script for good, an
//!   error in `onTick` too, one in the others is only told
//!   (`sub_140295050`);
//! * the hook that watches the time says so and does not stop a script
//!   (`sub_140294DB0`); here it does after a longer while ([`Watch`]), and
//!   the script is then not called again, whatever for. Lua's own functions
//!   are watched too (`lua-src/lua-5.3.6/lstrlib.c`, `sw_lua_steps`), and
//!   so is the reading of its text; and a script's memory is bounded. None of that is the original's: any player
//!   may bring a script with a vehicle.
//!
//! What a function does to the part is a [`Host`]'s, lent for each call.

use std::cell::Cell;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::sync::Arc;

use mlua::{ffi, ChunkMode, Lua, LuaOptions, MultiValue, StdLib, Table, Value};

use crate::addon::{arity, int, matrix_arg, matrix_library, matrix_value, num, text_bytes, truthy, Matrix};
use crate::room::{Held, Room, PARTS};
use crate::Composite;

/// How often the original looks at the time a call has taken.
const HOOK_EVERY: u32 = 1000;
/// Why a script does not tick: the numbers of `+104` of the original's.
const FAILED_IN_TICK: u32 = 2;
const FAILED_AT_LOAD: u32 = 3;
const FAILED_ELSEWHERE: u32 = 5;
/// The errors it keeps until they are told (`sub_14016F570`).
const ERRORS: usize = 11;

/// After how many ms a call is stopped ([`Component::patience`]) at first,
/// and at the least. The original never does, and one script that does not
/// end freezes it for good.
const PATIENCE_MS: u32 = 10 * crate::SCRIPT_TIMEOUT_MS;
const PATIENCE_LEAST_MS: u32 = 20;
/// A call that ends by itself after so many ms has used its vehicle's
/// patience up by as much: one that always stays just under it does not
/// hold the server for good either. Each quicker call gives 1 ms back.
const PATIENCE_TRIED_MS: u32 = 100;
/// The bytes of state a script may keep with `parser`: every player near
/// the vehicle is sent them. What does not fit is not kept.
pub const KEPT_MOST: usize = 64 << 10;

/// The functions of `component` with how many arguments each takes.
const COMPONENT: [(&str, usize); 47] = [
    ("setOutputLogicSlotBool", 2),
    ("setOutputLogicSlotFloat", 2),
    ("setOutputLogicSlotComposite", 2),
    ("getInputLogicSlotBool", 1),
    ("getInputLogicSlotFloat", 1),
    ("getInputLogicSlotComposite", 1),
    ("slotTorqueIsConnected", 1),
    ("slotTorqueApplyMomentum", 3),
    ("slotTorqueCreateBridge", 2),
    ("slotTorqueDestroyBridge", 1),
    ("slotTorqueSetBridgeFactor", 2),
    ("slotTorqueSetBridgeRatio", 2),
    ("slotFluidResolveFlow", 8),
    ("slotFluidResolveFlowToSlot", 7),
    ("slotElectricIsConnected", 1),
    ("slotElectricAddCharge", 2),
    ("slotElectricRemoveCharge", 2),
    ("slotElectricGetChargeFactor", 1),
    ("sfxPlayOnce", 10),
    ("sfxPlayLoop", 10),
    ("sfxUpdate", 8),
    ("sfxStop", 1),
    ("fluidContentsTransferVolume", 3),
    ("fluidContentsTransferVolumeExceptType", 4),
    ("fluidContentsSetFluidTypeVolume", 3),
    ("fluidContentsGetFluidTypeVolume", 2),
    ("fluidContentsGetVolume", 1),
    ("fluidContentsSetCapacity", 2),
    ("fluidContentsGetCapacity", 1),
    ("fluidContentsGetPressure", 1),
    // The last argument of the two shapes is counted and not read.
    ("heaterSetSphere", 5),
    ("heaterSetOrientedBox", 5),
    ("heaterSetTemperature", 1),
    ("heaterSetFactor", 2),
    ("renderMesh0", 1),
    ("renderMesh1", 1),
    ("renderMesh2", 1),
    ("renderLight", 9),
    ("renderLaser", 3),
    ("physicsImpulse", 7),
    ("physicsRaycast", 6),
    ("physicsGetLinearVelocity", 0),
    ("physicsGetLinearVelocityAtPoint", 3),
    ("physicsGetAngularVelocity", 0),
    ("spawnProjectile", 8),
    ("getSubmergenceFactor", 4),
    ("getWindVelocity", 0),
];

/// The part a script belongs to, and what is round it. Every function that
/// can fail gives `false` or `None` for a slot or volume that is not
/// there, and has then done nothing. Places and directions are the part's
/// own, in metres.
#[allow(unused_variables)]
pub trait Host {
    fn set_bool(&mut self, slot: u32, value: bool) -> bool;
    fn set_number(&mut self, slot: u32, value: f32) -> bool;
    fn set_composite(&mut self, slot: u32, value: &Composite) -> bool;
    fn bool(&mut self, slot: u32) -> Option<bool>;
    fn number(&mut self, slot: u32) -> Option<f32>;
    fn composite(&mut self, slot: u32) -> Option<Composite>;

    fn torque_connected(&mut self, slot: u32) -> Option<bool>;
    /// Proposes a speed with a weight; the shaft's speed, 0 for one that
    /// is joined to nothing.
    fn torque_momentum(&mut self, slot: u32, mass: f32, speed: f32) -> Option<f32>;
    fn torque_bridge(&mut self, a: u32, b: u32) -> bool;
    fn torque_unbridge(&mut self, slot: u32) -> bool;
    fn torque_factor(&mut self, slot: u32, factor: f32) -> bool;
    fn torque_ratio(&mut self, slot: u32, ratio: f32) -> bool;

    fn fluid_flow(&mut self, slot: u32, volume: u32, flow: Flow) -> bool;
    fn fluid_flow_to_slot(&mut self, from: u32, to: u32, flow: Flow) -> bool;

    fn electric_connected(&mut self, slot: u32) -> Option<bool>;
    fn electric_add(&mut self, slot: u32, charge: f32) -> bool;
    /// The share of what was asked that was there.
    fn electric_remove(&mut self, slot: u32, charge: f32) -> Option<f32>;
    fn electric_level(&mut self, slot: u32) -> Option<f32>;

    /// The sounds a client plays: whether there is such a source (0 to 3)
    /// and the definition has such a sound.
    fn sound(&mut self, source: u32, sound: u32) -> bool;
    /// Whether that source plays: nothing does on a server.
    fn sound_plays(&mut self, source: u32) -> bool {
        false
    }

    /// One of the four fluid volumes of the part.
    fn transfer(&mut self, from: u32, to: u32, amount: f32) -> bool;
    fn transfer_except(&mut self, from: u32, to: u32, fluid: u32, amount: f32) -> bool;
    fn set_fluid(&mut self, volume: u32, fluid: u32, amount: f32) -> bool;
    fn fluid(&mut self, volume: u32, fluid: u32) -> Option<f32>;
    fn volume(&mut self, volume: u32) -> Option<f32>;
    fn set_capacity(&mut self, volume: u32, capacity: f32) -> bool;
    fn capacity(&mut self, volume: u32) -> Option<f32>;
    fn pressure(&mut self, volume: u32) -> Option<f32>;

    fn heater_sphere(&mut self, at: [f32; 3], radius: f32) -> bool;
    fn heater_box(&mut self, at: &Matrix, size: [f32; 3]) -> bool;
    fn heater_temperature(&mut self, temperature: f32) -> bool;
    fn heater_factor(&mut self, up: f32, down: f32) -> bool;

    fn impulse(&mut self, impulse: [f32; 3], at: [f32; 3], wake: bool) -> bool;
    /// The first thing between two places: how far it is.
    fn raycast(&mut self, from: [f32; 3], to: [f32; 3]) -> Option<f32>;
    fn velocity(&mut self) -> Option<[f32; 3]>;
    fn velocity_at(&mut self, at: [f32; 3]) -> Option<[f32; 3]>;
    fn spin(&mut self) -> Option<[f32; 3]>;
    fn projectile(&mut self, kind: u32, variant: u32, at: [f32; 3], toward: [f32; 3]) -> bool;
    fn submergence(&mut self, at: [f32; 3], radius: f32) -> Option<f32>;
    fn wind(&mut self) -> Option<[f32; 3]>;
}

/// What a script says of a flow between a slot and something else.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flow {
    pub pressure: f32,
    pub opening: f32,
    /// Nothing comes out of the part's volume, nothing goes into it. From
    /// slot to slot there is only the first: nothing flows back.
    pub flags: [bool; 2],
    /// Which fluids, a bit each.
    pub filter: i32,
    /// The volume of the part in which what moved is put down, if there is
    /// one of that number.
    pub record: u32,
}

/// What `parser` keeps for the state of the part: a name and a value each,
/// in the order the script first gave them.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Parsed {
    pub bools: Vec<(Vec<u8>, bool)>,
    pub numbers: Vec<(Vec<u8>, f32)>,
    pub texts: Vec<(Vec<u8>, Vec<u8>)>,
}

/// The longest text in a part's state: the rest of a longer one is cut off.
pub const TEXT_MOST: usize = 0x2000;

/// While `onParse` runs: what is written or read, and the bytes of state
/// that may still be written.
struct Parsing {
    values: Parsed,
    writing: bool,
    room: usize,
}

/// What watches the time of the call that runs on this thread.
struct Watch {
    started: u32,
    /// Over the first it is told, once; over the second the call is stopped.
    told_after: u32,
    stopped_after: u32,
    told: Cell<bool>,
    stopped: Cell<bool>,
}

thread_local! {
    static WATCH: Cell<*const Watch> = const { Cell::new(std::ptr::null()) };
}

impl Watch {
    /// `work` watched, and whether it was stopped.
    fn during<R>(patience: u32, work: impl FnOnce() -> R) -> (R, bool) {
        struct Until(*const Watch);
        impl Drop for Until {
            fn drop(&mut self) {
                WATCH.set(self.0);
            }
        }
        let limit = crate::TIME_LIMIT_MS.load(Relaxed);
        let watch = Watch {
            started: crate::monotonic_millis(),
            told_after: crate::SCRIPT_TIMEOUT_MS.min(limit),
            // A lower limit for microcontrollers (`--lua-guard`) holds for
            // parts as well.
            stopped_after: if limit < crate::SCRIPT_TIMEOUT_MS { limit.min(patience) } else { patience },
            told: Cell::new(false),
            stopped: Cell::new(false),
        };
        let until = Until(WATCH.replace(&watch));
        let result = work();
        drop(until);
        (result, watch.stopped.get())
    }

    fn is_over(&self) -> bool {
        crate::monotonic_millis().wrapping_sub(self.started) > self.stopped_after
    }

    /// Looks at the time: an error in the script when it has run out.
    ///
    /// SAFETY: `state` is the running script's; nothing that needs dropping
    /// may be alive in the caller, since `lua_error` jumps.
    unsafe fn look(state: *mut ffi::lua_State) {
        let watch = WATCH.get();
        if watch.is_null() {
            return;
        }
        // SAFETY: set by `during`, which outlives the call.
        let watch = unsafe { &*watch };
        let taken = crate::monotonic_millis().wrapping_sub(watch.started);
        if taken <= watch.told_after.min(watch.stopped_after) {
            return;
        }
        // SAFETY: by the caller.
        let line = unsafe { crate::script_line(state) };
        if taken > watch.stopped_after {
            // What Lua still does then (the trace of the error) goes on.
            if !watch.stopped.replace(true) {
                // SAFETY: by the caller.
                unsafe { crate::raise(state, format!("max execution time exceeded. stopped at line {line}")) }
            }
        } else if !watch.told.replace(true) {
            let message = format!("component max execution time exceeded (1000ms) at line {line}\n");
            let _ = std::io::Write::write_all(&mut std::io::stderr().lock(), message.as_bytes());
        }
    }
}

unsafe extern "C-unwind" fn watch_hook(state: *mut ffi::lua_State, _: *mut ffi::lua_Debug) {
    // SAFETY: Lua calls it with the running state.
    unsafe { Watch::look(state) }
}

/// Whether [`look`] would stop a part's script, or did.
pub(crate) fn is_over() -> bool {
    let watch = WATCH.get();
    // SAFETY: as in `Watch::look`.
    !watch.is_null() && unsafe { (*watch).is_over() }
}

/// [`Watch::look`], for [`crate::library_steps`]; nothing where no part's
/// script runs.
///
/// SAFETY: as there.
pub(crate) unsafe fn look(state: *mut ffi::lua_State) {
    // SAFETY: by the caller.
    unsafe { Watch::look(state) }
}

/// A part's script.
pub struct Component {
    /// Its state and the table its functions find the part in, from
    /// [`Component::enter`] on; none of one that is stopped for good.
    lua: Option<(Lua, Table)>,
    source: Arc<[u8]>,
    state: u32,
    errors: Vec<String>,
    told: bool,
    /// Its text was run since it came into the world.
    running: bool,
    /// A call of it did not end: nothing of it is called any more.
    dead: bool,
    vehicle: Arc<Vehicle>,
    /// What it had after its last call.
    held: Held,
}

/// What one vehicle's scripts share.
struct Vehicle {
    /// After how many ms a call is stopped: halved by each that is, and
    /// see [`PATIENCE_TRIED_MS`].
    patience: AtomicU32,
    room: Arc<Room>,
}

impl Drop for Component {
    fn drop(&mut self) {
        self.close();
    }
}

impl std::fmt::Debug for Component {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Component {{ {} bytes, state: {}, errors: {:?} }}", self.source.len(), self.state, self.errors)
    }
}

/// A copy starts anew, as a part of a vehicle put into the world does.
impl Clone for Component {
    fn clone(&self) -> Component {
        self.beside(self.source.clone())
    }
}

impl PartialEq for Component {
    fn eq(&self, other: &Component) -> bool {
        self.source == other.source && self.state == other.state
    }
}

/// Lends the part to the functions of `component` for one call.
fn lend<R>(lua: &Lua, slot: &Table, mut host: Option<&mut dyn Host>, mut parsing: Option<&mut Parsing>, call: impl FnOnce() -> mlua::Result<R>) -> mlua::Result<R> {
    lua.scope(|scope| {
        let work = scope.create_function_mut(|lua, mut args: MultiValue| {
            let Some(Value::Integer(id)) = args.pop_front() else { return Ok(MultiValue::new()) };
            let args = args.into_vec();
            match (id as usize).checked_sub(1) {
                Some(k) if k < COMPONENT.len() => component(lua, host.as_mut().map(|h| &mut **h as &mut dyn Host), k, &args),
                Some(k) => parse(lua, parsing.as_deref_mut(), k - COMPONENT.len(), &args),
                None => Ok(MultiValue::new()),
            }
        })?;
        slot.raw_set(1, work)?;
        let result = call();
        slot.raw_set(1, Value::Nil)?;
        result
    })
}

impl Component {
    /// A script that is not in the world yet: its text is run by
    /// [`Component::enter`].
    pub fn new(source: impl Into<Arc<[u8]>>) -> Component {
        Component::of_player(source, 0)
    }

    /// The same of a vehicle that `payer` spawned ([`crate::room::Memory::room`]).
    pub fn of_player(source: impl Into<Arc<[u8]>>, payer: u64) -> Component {
        Component::of(source, Arc::new(Vehicle { patience: AtomicU32::new(PATIENCE_MS), room: PARTS.room(payer) }))
    }

    /// [`Component::new`] for another part of the same vehicle. They share
    /// their patience: however many scripts of a vehicle do not end,
    /// together they take little more than twice as long as one. And they
    /// share the memory a vehicle's may have.
    pub fn beside(&self, source: impl Into<Arc<[u8]>>) -> Component {
        Component::of(source, self.vehicle.clone())
    }

    fn of(source: impl Into<Arc<[u8]>>, vehicle: Arc<Vehicle>) -> Component {
        let held = Held::none(vehicle.room.clone());
        Component { lua: None, source: source.into(), state: 0, errors: Vec::new(), told: false, running: false, dead: false, vehicle, held }
    }

    /// Its state goes, with what it holds.
    fn close(&mut self) {
        let held = std::mem::replace(&mut self.held, Held::none(self.vehicle.room.clone()));
        if let Some(state) = self.lua.take() {
            crate::bin::close(state, held);
        }
    }

    pub fn source(&self) -> &Arc<[u8]> {
        &self.source
    }

    /// Whether it was put into the world.
    pub fn is_running(&self) -> bool {
        self.running
    }

    /// Whether it was stopped for good: a call of it did not end.
    pub fn is_dead(&self) -> bool {
        self.dead
    }

    /// Whether its `onTick` is still called.
    pub fn ticks(&self) -> bool {
        self.running && self.state == 0
    }

    /// Comes into the world: its text is run in a new state, then its
    /// `onAddToSimulation` (`sub_14029E450`).
    pub fn enter(&mut self, host: &mut dyn Host) {
        self.running = true;
        if self.dead {
            return;
        }
        (self.state, self.told) = (0, false);
        self.errors.clear();
        self.close();
        if !self.held.has_room() {
            return self.fail(FAILED_AT_LOAD, &mlua::Error::MemoryError("not enough memory for a script".into()));
        }
        match sandbox() {
            Ok(made) => self.lua = Some(made),
            Err(e) => return self.fail(FAILED_AT_LOAD, &e),
        }
        let source = self.source.clone();
        let text = source.split(|b| *b == 0).next().unwrap_or_default();
        let ran = self.watched(|lua, slot| lend(lua, slot, Some(&mut *host), None, || lua.load(text).set_name("=script").set_mode(ChunkMode::Text).exec()));
        if let Err(e) = ran {
            self.fail(FAILED_AT_LOAD, &e);
        }
        if let Err(e) = self.call("onAddToSimulation", Some(host), None, ()) {
            self.fail(FAILED_ELSEWHERE, &e);
        }
    }

    /// Leaves the world (`sub_14029E6A0`).
    pub fn leave(&mut self, host: &mut dyn Host) {
        if self.running {
            let room = self.vehicle.room.clone();
            if let Some(Err(e)) = room.aside(|| self.call("onRemoveFromSimulation", Some(host), None, ())) {
                self.fail(FAILED_ELSEWHERE, &e);
            }
            self.running = false;
        }
    }

    /// One tick (`sub_140295050`); `ticks` is how many the step stands for.
    pub fn tick(&mut self, host: &mut dyn Host, ticks: i64) {
        if self.ticks() {
            if let Err(e) = self.call("onTick", Some(host), None, ticks) {
                self.fail(FAILED_IN_TICK, &e);
            }
        }
    }

    /// The part's state is written: what its `onParse` gives `parser`
    /// (`sub_14029D730`), at most [`KEPT_MOST`] bytes. `None` when it does
    /// not run any more, or while its player's took too long at this
    /// ([`Room::aside`]): what it gave last holds.
    pub fn save(&mut self) -> Option<Parsed> {
        let room = self.vehicle.room.clone();
        let values = room.aside(|| self.parse(Parsing { values: Parsed::default(), writing: true, room: KEPT_MOST }))?;
        (!self.dead).then_some(values)
    }

    /// The part's state was read: its `onParse` gets it back.
    pub fn restore(&mut self, values: Parsed) {
        self.parse(Parsing { values, writing: false, room: 0 });
    }

    fn parse(&mut self, mut parsing: Parsing) -> Parsed {
        if self.running {
            if let Err(e) = self.call("onParse", None, Some(&mut parsing), ()) {
                self.fail(FAILED_ELSEWHERE, &e);
            }
        }
        parsing.values
    }

    /// Calls a function of the script's, if it has it (`sub_14016F1B0`).
    fn call(&mut self, name: &str, host: Option<&mut dyn Host>, parsing: Option<&mut Parsing>, args: impl mlua::IntoLuaMulti) -> mlua::Result<()> {
        let Some(Ok(Value::Function(f))) = self.lua.as_ref().map(|(lua, _)| lua.globals().get::<Value>(name)) else { return Ok(()) };
        self.watched(|lua, slot| lend(lua, slot, host, parsing, || f.call::<()>(args)))
    }

    /// Runs something of the script with its bounds of memory and time.
    /// (Scripts that run side by side do not see what the others take until
    /// their calls are over.)
    fn watched<R>(&mut self, work: impl FnOnce(&Lua, &Table) -> mlua::Result<R>) -> mlua::Result<R> {
        let Some((lua, slot)) = &self.lua else { return Err(mlua::Error::runtime("no script")) };
        let _ = lua.set_memory_limit(self.held.limit());
        let patience = self.vehicle.patience.load(Relaxed);
        let started = crate::monotonic_millis();
        let (result, stopped) = Watch::during(patience, || work(lua, slot));
        let took = crate::monotonic_millis().wrapping_sub(started);
        let left = if stopped {
            Some((patience / 2).max(PATIENCE_LEAST_MS))
        } else if took >= PATIENCE_TRIED_MS {
            Some(patience.saturating_sub(took).max(PATIENCE_LEAST_MS))
        } else {
            Some(patience + 1).filter(|left| *left <= PATIENCE_MS)
        };
        if let Some(left) = left {
            self.vehicle.patience.store(left, Relaxed);
        }
        self.held.hold(lua.used_memory());
        if stopped {
            self.dead = true;
            self.close();
        }
        result
    }

    fn fail(&mut self, state: u32, e: &mlua::Error) {
        // One that is stopped for good is told to everybody.
        self.state = if self.dead { FAILED_IN_TICK } else { state };
        if self.errors.len() >= ERRORS {
            self.errors.remove(0);
        }
        self.errors.push(crate::reason(e));
    }

    /// What `players` of them are to be told: the errors not told yet
    /// (`sub_140295050`, in the part's tick, one chat message each), and
    /// whether only the first of them hears it. After an error outside
    /// `onTick` and the load the script goes on, and the original empties
    /// the list once the first player of its own has it - and, with a
    /// second one there, takes everything that comes after as told.
    pub fn take_errors(&mut self, players: usize) -> Option<(Vec<String>, bool)> {
        if self.told || self.state == 0 || players == 0 {
            return None;
        }
        if self.state == FAILED_ELSEWHERE {
            (self.state, self.told) = (0, players > 1);
            return Some((std::mem::take(&mut self.errors), true));
        }
        self.told = true;
        Some((self.errors.clone(), false))
    }
}

/// One function of `component`.
fn component(lua: &Lua, host: Option<&mut dyn Host>, k: usize, args: &[Value]) -> mlua::Result<MultiValue> {
    let (name, count) = COMPONENT[k];
    arity(lua, args.len(), &[count])?;
    let whole = |k: usize| int(lua, &args[k]) as u32;
    let number = |k: usize| num(lua, &args[k]) as f32;
    let on = |k: usize| truthy(&args[k]);
    let three = |k: usize| [number(k), number(k + 1), number(k + 2)];
    let flow = |k: usize, both: bool| Flow {
        pressure: number(k),
        opening: number(k + 1),
        flags: [on(k + 2), both && on(k + 3)],
        filter: whole(k + 3 + usize::from(both)) as i32,
        record: whole(k + 4 + usize::from(both)),
    };
    let given = if name == "setOutputLogicSlotComposite" { Some(composite_arg(lua, &args[1])?) } else { None };
    // Read whether there is a part or not: a bad one is an error of the
    // drawing functions too.
    let takes_matrix = matches!(name, "heaterSetOrientedBox" | "renderMesh0" | "renderMesh1" | "renderMesh2" | "renderLaser");
    let placed = if takes_matrix { Some(matrix_arg(lua, args.first())?) } else { None };
    // Without a part - while the text is run in a test, or in `onParse` -
    // every function finds nothing, as with the original's `*v4` 0.
    let mut nothing = Nothing;
    let host: &mut dyn Host = match host {
        Some(host) => host,
        None => &mut nothing,
    };
    let ok = |ok: bool| Ok(MultiValue::from_vec(vec![Value::Boolean(ok)]));
    let float = |v: Option<f32>| Ok(MultiValue::from_vec(vec![Value::Number(f64::from(v.unwrap_or(0.0))), Value::Boolean(v.is_some())]));
    let flag = |v: Option<bool>| Ok(MultiValue::from_vec(vec![Value::Boolean(v.unwrap_or(false)), Value::Boolean(v.is_some())]));
    let vector = |v: Option<[f32; 3]>| {
        let mut out: Vec<Value> = v.unwrap_or([0.0; 3]).iter().map(|v| Value::Number(f64::from(*v))).collect();
        out.push(Value::Boolean(v.is_some()));
        Ok(MultiValue::from_vec(out))
    };
    match name {
        "setOutputLogicSlotBool" => ok(host.set_bool(whole(0), on(1))),
        "setOutputLogicSlotFloat" => ok(host.set_number(whole(0), number(1))),
        "setOutputLogicSlotComposite" => ok(host.set_composite(whole(0), &given.unwrap_or_default())),
        "getInputLogicSlotBool" => flag(host.bool(whole(0))),
        "getInputLogicSlotFloat" => float(host.number(whole(0))),
        "getInputLogicSlotComposite" => {
            let value = host.composite(whole(0));
            let table = composite_value(lua, &value.unwrap_or_default())?;
            Ok(MultiValue::from_vec(vec![Value::Table(table), Value::Boolean(value.is_some())]))
        }
        "slotTorqueIsConnected" => flag(host.torque_connected(whole(0))),
        "slotTorqueApplyMomentum" => float(host.torque_momentum(whole(0), number(1), number(2))),
        "slotTorqueCreateBridge" => ok(host.torque_bridge(whole(0), whole(1))),
        "slotTorqueDestroyBridge" => ok(host.torque_unbridge(whole(0))),
        "slotTorqueSetBridgeFactor" => ok(host.torque_factor(whole(0), number(1))),
        "slotTorqueSetBridgeRatio" => ok(host.torque_ratio(whole(0), number(1))),
        "slotFluidResolveFlow" => ok(host.fluid_flow(whole(0), whole(1), flow(2, true))),
        "slotFluidResolveFlowToSlot" => ok(host.fluid_flow_to_slot(whole(0), whole(1), flow(2, false))),
        "slotElectricIsConnected" => flag(host.electric_connected(whole(0))),
        "slotElectricAddCharge" => ok(host.electric_add(whole(0), number(1))),
        "slotElectricRemoveCharge" => float(host.electric_remove(whole(0), number(1))),
        "slotElectricGetChargeFactor" => float(host.electric_level(whole(0))),
        "sfxPlayOnce" | "sfxPlayLoop" => ok(host.sound(whole(0), whole(1))),
        "sfxUpdate" | "sfxStop" => ok(host.sound_plays(whole(0))),
        "fluidContentsTransferVolume" => ok(host.transfer(whole(0), whole(1), number(2))),
        "fluidContentsTransferVolumeExceptType" => ok(host.transfer_except(whole(0), whole(1), whole(2), number(3))),
        "fluidContentsSetFluidTypeVolume" => ok(host.set_fluid(whole(0), whole(1), number(2))),
        "fluidContentsGetFluidTypeVolume" => float(host.fluid(whole(0), whole(1))),
        "fluidContentsGetVolume" => float(host.volume(whole(0))),
        "fluidContentsSetCapacity" => ok(host.set_capacity(whole(0), number(1))),
        "fluidContentsGetCapacity" => float(host.capacity(whole(0))),
        "fluidContentsGetPressure" => float(host.pressure(whole(0))),
        "heaterSetSphere" => ok(host.heater_sphere(three(0), number(3))),
        "heaterSetOrientedBox" => ok(host.heater_box(&placed.unwrap_or([0.0; 16]), three(1))),
        "heaterSetTemperature" => ok(host.heater_temperature(number(0))),
        "heaterSetFactor" => ok(host.heater_factor(number(0), number(1))),
        "physicsImpulse" => ok(host.impulse(three(0), three(3), on(6))),
        "physicsRaycast" => float(host.raycast(three(0), three(3))),
        "physicsGetLinearVelocity" => vector(host.velocity()),
        "physicsGetLinearVelocityAtPoint" => vector(host.velocity_at(three(0))),
        "physicsGetAngularVelocity" => vector(host.spin()),
        "spawnProjectile" => ok(host.projectile(whole(0), whole(1), three(2), three(5))),
        "getSubmergenceFactor" => float(host.submergence(three(0), number(3))),
        "getWindVelocity" => vector(host.wind()),
        // The drawing ones: the scene they draw into is there only while a
        // client calls `onRender`.
        _ => ok(false),
    }
}

/// One function of `parser`: gives the value and whether it was kept.
fn parse(lua: &Lua, parsing: Option<&mut Parsing>, k: usize, args: &[Value]) -> mlua::Result<MultiValue> {
    arity(lua, args.len(), &[2])?;
    let name = text_bytes(lua, &args[0]);
    /// `sub_140770EC0` and its two brothers. `size`: the bytes of a value in
    /// the state.
    fn keep<T: Clone>(list: &mut Vec<(Vec<u8>, T)>, writing: bool, room: &mut usize, mut name: Vec<u8>, value: &mut T, size: impl Fn(&T) -> usize) -> bool {
        let known = list.iter_mut().find(|v| v.0 == name);
        if !writing {
            return known.map(|known| *value = known.1.clone()).is_some();
        }
        let freed = known.as_ref().map_or(0, |known| size(&known.1));
        name.truncate(TEXT_MOST);
        let needed = size(value) + if known.is_none() { text_size(&name) } else { 0 };
        let Some(left) = (*room + freed).checked_sub(needed) else { return false };
        *room = left;
        match known {
            Some(known) => known.1 = value.clone(),
            None => list.push((name, value.clone())),
        }
        true
    }
    let (value, ok) = match k {
        0 => {
            let mut value = truthy(&args[1]);
            let ok = parsing.is_some_and(|p| keep(&mut p.values.bools, p.writing, &mut p.room, name, &mut value, |_| 1));
            (Value::Boolean(value), ok)
        }
        1 => {
            let mut value = num(lua, &args[1]) as f32;
            let ok = parsing.is_some_and(|p| keep(&mut p.values.numbers, p.writing, &mut p.room, name, &mut value, |_| 4));
            (Value::Number(f64::from(value)), ok)
        }
        _ => {
            let mut value = text_bytes(lua, &args[1]);
            match parsing {
                // What is kept of it is what the state holds.
                Some(p) if p.writing => {
                    let mut kept = value[..value.len().min(TEXT_MOST)].to_vec();
                    let ok = keep(&mut p.values.texts, true, &mut p.room, name, &mut kept, |v| text_size(v));
                    (Value::String(lua.create_string(&value)?), ok)
                }
                parsing => {
                    let ok = parsing.is_some_and(|p| keep(&mut p.values.texts, false, &mut 0, name, &mut value, |v| text_size(v)));
                    (Value::String(lua.create_string(&value)?), ok)
                }
            }
        }
    };
    Ok(MultiValue::from_vec(vec![value, Value::Boolean(ok)]))
}

/// The bytes of a text in a part's state.
fn text_size(text: &[u8]) -> usize {
    2 + text.len().min(TEXT_MOST)
}

/// A composite as a script gets one (`sub_140293BC0`).
fn composite_value(lua: &Lua, value: &Composite) -> mlua::Result<Table> {
    let (bools, floats) = (lua.create_table_with_capacity(32, 0)?, lua.create_table_with_capacity(32, 0)?);
    for (k, number) in value.numbers.iter().enumerate() {
        bools.raw_set(k + 1, value.bools >> k & 1 != 0)?;
        floats.raw_set(k + 1, f64::from(*number))?;
    }
    let table = lua.create_table_with_capacity(0, 2)?;
    table.raw_set("bool_values", bools)?;
    table.raw_set("float_values", floats)?;
    Ok(table)
}

/// A composite as a script gives one (`sub_140293DD0`): what is no boolean
/// among the first, and no number among the second, is off or 0.
fn composite_arg(lua: &Lua, value: &Value) -> mlua::Result<Composite> {
    let Value::Table(table) = value else { return Err(mlua::Error::runtime("lua_table_to_composite: invalid table")) };
    let mut out = Composite::default();
    if let Value::Table(bools) = table.get::<Value>("bool_values")? {
        for k in 0..32 {
            if let Value::Boolean(true) = bools.get::<Value>(k + 1)? {
                out.bools |= 1 << k;
            }
        }
    }
    if let Value::Table(floats) = table.get::<Value>("float_values")? {
        for (k, number) in out.numbers.iter_mut().enumerate() {
            *number = num(lua, &floats.get::<Value>(k + 1)?) as f32;
        }
    }
    Ok(out)
}

/// A state with what a part's script may see, and the slot its functions
/// find the part in.
fn sandbox() -> mlua::Result<(Lua, Table)> {
    crate::watch_library();
    let lua = Lua::new_with(StdLib::MATH | StdLib::STRING | StdLib::TABLE, LuaOptions::new())?;
    // SAFETY: the hook is a plain function of the interpreter's own kind.
    unsafe {
        lua.exec_raw::<()>((), |state| {
            ffi::lua_sethook(state, Some(watch_hook), ffi::LUA_MASKCOUNT, HOOK_EVERY as std::ffi::c_int);
        })?;
    }
    let slot = lua.create_table()?;
    let parser = ["parseBool", "parseNumber", "parseString"];
    let names = lua.create_sequence_from(COMPONENT.iter().map(|c| c.0).chain(parser))?;
    let (component, parser): (Table, Table) = lua
        .load(
            "local slot, names, count = ...\nlocal c, p = {}, {}\n\
             for i = 1, #names do (i <= count and c or p)[names[i]] = function(...) return slot[1](i, ...) end end\nreturn c, p",
        )
        .set_name("=component")
        .set_mode(ChunkMode::Text)
        .call((slot.clone(), names, COMPONENT.len()))?;
    let globals = lua.globals();
    crate::only(&globals, &crate::GLOBALS)?;
    crate::only(&globals.get::<Table>("math")?, &crate::MATH)?;
    crate::only(&globals.get::<Table>("table")?, &crate::TABLE)?;
    crate::only(&globals.get::<Table>("string")?, &crate::STRING)?;
    globals.set("component", component)?;
    globals.set("parser", parser)?;
    let matrix = matrix_library(&lua)?;
    // Only here, not in an addon's (`sub_140295E30`).
    matrix.set(
        "scale",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[3])?;
            let mut m = [0.0; 16];
            for k in 0..3 {
                m[k * 5] = num(lua, &args[k]);
            }
            m[15] = 1.0;
            matrix_value(lua, &m)
        })?,
    )?;
    globals.set("matrix", matrix)?;
    // Given to a debugger, if one listens.
    let debug = lua.create_table()?;
    debug.set("log", lua.create_function(|lua, args: MultiValue| arity(lua, args.len(), &[1]))?)?;
    globals.set("debug", debug)?;
    drop(globals);
    Ok((lua, slot))
}

/// No part: nothing is there.
pub struct Nothing;

#[rustfmt::skip]
impl Host for Nothing {
    fn set_bool(&mut self, _: u32, _: bool) -> bool { false }
    fn set_number(&mut self, _: u32, _: f32) -> bool { false }
    fn set_composite(&mut self, _: u32, _: &Composite) -> bool { false }
    fn bool(&mut self, _: u32) -> Option<bool> { None }
    fn number(&mut self, _: u32) -> Option<f32> { None }
    fn composite(&mut self, _: u32) -> Option<Composite> { None }
    fn torque_connected(&mut self, _: u32) -> Option<bool> { None }
    fn torque_momentum(&mut self, _: u32, _: f32, _: f32) -> Option<f32> { None }
    fn torque_bridge(&mut self, _: u32, _: u32) -> bool { false }
    fn torque_unbridge(&mut self, _: u32) -> bool { false }
    fn torque_factor(&mut self, _: u32, _: f32) -> bool { false }
    fn torque_ratio(&mut self, _: u32, _: f32) -> bool { false }
    fn fluid_flow(&mut self, _: u32, _: u32, _: Flow) -> bool { false }
    fn fluid_flow_to_slot(&mut self, _: u32, _: u32, _: Flow) -> bool { false }
    fn electric_connected(&mut self, _: u32) -> Option<bool> { None }
    fn electric_add(&mut self, _: u32, _: f32) -> bool { false }
    fn electric_remove(&mut self, _: u32, _: f32) -> Option<f32> { None }
    fn electric_level(&mut self, _: u32) -> Option<f32> { None }
    fn sound(&mut self, _: u32, _: u32) -> bool { false }
    fn transfer(&mut self, _: u32, _: u32, _: f32) -> bool { false }
    fn transfer_except(&mut self, _: u32, _: u32, _: u32, _: f32) -> bool { false }
    fn set_fluid(&mut self, _: u32, _: u32, _: f32) -> bool { false }
    fn fluid(&mut self, _: u32, _: u32) -> Option<f32> { None }
    fn volume(&mut self, _: u32) -> Option<f32> { None }
    fn set_capacity(&mut self, _: u32, _: f32) -> bool { false }
    fn capacity(&mut self, _: u32) -> Option<f32> { None }
    fn pressure(&mut self, _: u32) -> Option<f32> { None }
    fn heater_sphere(&mut self, _: [f32; 3], _: f32) -> bool { false }
    fn heater_box(&mut self, _: &Matrix, _: [f32; 3]) -> bool { false }
    fn heater_temperature(&mut self, _: f32) -> bool { false }
    fn heater_factor(&mut self, _: f32, _: f32) -> bool { false }
    fn impulse(&mut self, _: [f32; 3], _: [f32; 3], _: bool) -> bool { false }
    fn raycast(&mut self, _: [f32; 3], _: [f32; 3]) -> Option<f32> { None }
    fn velocity(&mut self) -> Option<[f32; 3]> { None }
    fn velocity_at(&mut self, _: [f32; 3]) -> Option<[f32; 3]> { None }
    fn spin(&mut self) -> Option<[f32; 3]> { None }
    fn projectile(&mut self, _: u32, _: u32, _: [f32; 3], _: [f32; 3]) -> bool { false }
    fn submergence(&mut self, _: [f32; 3], _: f32) -> Option<f32> { None }
    fn wind(&mut self) -> Option<[f32; 3]> { None }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A part with two slots of a kind that keeps what it is told.
    struct Part {
        inner: Nothing,
        bools: [bool; 2],
        numbers: [f32; 2],
        composite: Composite,
        calls: Vec<String>,
        /// How many ms the setting of a switch takes.
        takes: u64,
    }

    impl Default for Part {
        fn default() -> Part {
            Part { inner: Nothing, bools: [false; 2], numbers: [0.0; 2], composite: Composite::default(), calls: Vec::new(), takes: 0 }
        }
    }

    macro_rules! pass {
        ($($name:ident($($a:ident: $t:ty),*) -> $r:ty;)*) => { $(fn $name(&mut self, $($a: $t),*) -> $r { self.inner.$name($($a),*) })* };
    }

    impl Host for Part {
        fn set_bool(&mut self, slot: u32, value: bool) -> bool {
            std::thread::sleep(std::time::Duration::from_millis(self.takes));
            self.bools.get_mut(slot as usize).map(|v| *v = value).is_some()
        }
        fn set_number(&mut self, slot: u32, value: f32) -> bool {
            self.numbers.get_mut(slot as usize).map(|v| *v = value).is_some()
        }
        fn set_composite(&mut self, slot: u32, value: &Composite) -> bool {
            self.composite = *value;
            slot == 0
        }
        fn number(&mut self, slot: u32) -> Option<f32> {
            self.numbers.get(slot as usize).copied()
        }
        fn composite(&mut self, slot: u32) -> Option<Composite> {
            (slot == 0).then_some(self.composite)
        }
        fn fluid_flow(&mut self, slot: u32, volume: u32, flow: Flow) -> bool {
            self.calls.push(format!("{slot} {volume} {flow:?}"));
            true
        }
        fn fluid_flow_to_slot(&mut self, from: u32, to: u32, flow: Flow) -> bool {
            self.calls.push(format!("{from} {to} {flow:?}"));
            true
        }
        fn wind(&mut self) -> Option<[f32; 3]> {
            Some([1.0, 2.0, 3.0])
        }
        pass! {
            bool(a: u32) -> Option<bool>;
            torque_connected(a: u32) -> Option<bool>;
            torque_momentum(a: u32, b: f32, c: f32) -> Option<f32>;
            torque_bridge(a: u32, b: u32) -> bool;
            torque_unbridge(a: u32) -> bool;
            torque_factor(a: u32, b: f32) -> bool;
            torque_ratio(a: u32, b: f32) -> bool;
            electric_connected(a: u32) -> Option<bool>;
            electric_add(a: u32, b: f32) -> bool;
            electric_remove(a: u32, b: f32) -> Option<f32>;
            electric_level(a: u32) -> Option<f32>;
            sound(a: u32, b: u32) -> bool;
            transfer(a: u32, b: u32, c: f32) -> bool;
            transfer_except(a: u32, b: u32, c: u32, d: f32) -> bool;
            set_fluid(a: u32, b: u32, c: f32) -> bool;
            fluid(a: u32, b: u32) -> Option<f32>;
            volume(a: u32) -> Option<f32>;
            set_capacity(a: u32, b: f32) -> bool;
            capacity(a: u32) -> Option<f32>;
            pressure(a: u32) -> Option<f32>;
            heater_sphere(a: [f32; 3], b: f32) -> bool;
            heater_box(a: &Matrix, b: [f32; 3]) -> bool;
            heater_temperature(a: f32) -> bool;
            heater_factor(a: f32, b: f32) -> bool;
            impulse(a: [f32; 3], b: [f32; 3], c: bool) -> bool;
            raycast(a: [f32; 3], b: [f32; 3]) -> Option<f32>;
            velocity() -> Option<[f32; 3]>;
            velocity_at(a: [f32; 3]) -> Option<[f32; 3]>;
            spin() -> Option<[f32; 3]>;
            projectile(a: u32, b: u32, c: [f32; 3], d: [f32; 3]) -> bool;
            submergence(a: [f32; 3], b: f32) -> Option<f32>;
        }
    }

    #[test]
    fn a_parts_script_ticks_on_its_slots() {
        let source = "local n = 0
            function onAddToSimulation() component.setOutputLogicSlotFloat(1, 7) end
            function onTick(ticks)
                n = n + ticks
                local v, ok = component.getInputLogicSlotFloat(1)
                local w, no = component.getInputLogicSlotFloat(2)
                local c = component.getInputLogicSlotComposite(0)
                c.bool_values[32] = ok and not no and w == 0
                c.float_values[1] = v + n
                component.setOutputLogicSlotComposite(0, c)
                local x, y, z, there = component.getWindVelocity()
                component.setOutputLogicSlotBool(1, there and x == 1 and y == 2 and z == 3)
                component.slotFluidResolveFlow(0, 1, 5.5, 0.5, true, false, 6, 4)
                component.slotFluidResolveFlowToSlot(0, 1, 5.5, 0.5, true, 6, 4)
                component.setOutputLogicSlotFloat(\"0\", 0.1)
            end";
        let (mut part, mut script) = (Part::default(), Component::new(source.as_bytes()));
        script.tick(&mut part, 1);
        assert_eq!(part.numbers, [0.0, 0.0], "not in the world yet");
        script.enter(&mut part);
        assert_eq!(part.numbers, [0.0, 7.0]);
        script.tick(&mut part, 1);
        script.tick(&mut part, 1);
        assert_eq!((part.composite.bools, part.composite.numbers[0]), (1 << 31, 9.0));
        assert_eq!((part.bools, part.numbers), ([false, true], [0.1, 7.0]));
        assert_eq!(part.calls[0], "0 1 Flow { pressure: 5.5, opening: 0.5, flags: [true, false], filter: 6, record: 4 }");
        assert_eq!(part.calls[1], part.calls[0]);
        assert!(script.ticks() && script.take_errors(1).is_none());
        // Put into the world again it begins anew.
        script.leave(&mut part);
        script.enter(&mut part);
        script.tick(&mut part, 1);
        assert_eq!(part.composite.numbers[0], 8.0);
    }

    #[test]
    fn an_error_is_told_once_and_ends_the_tick_only_there() {
        let mut part = Part::default();
        let mut script = Component::new(&b"function onTick() component.getWindVelocity(1) end"[..]);
        script.enter(&mut part);
        script.tick(&mut part, 1);
        assert!(script.take_errors(0).is_none(), "nobody to tell");
        let (errors, first) = script.take_errors(2).unwrap();
        assert!(!first && errors.len() == 1 && errors[0].contains("Wrong number of args"), "{errors:?}");
        assert!(!script.ticks() && script.take_errors(2).is_none());
        // One in another function only delays the tick until it is told.
        let mut script = Component::new(&b"function onTick() component.setOutputLogicSlotFloat(0, 3) end function onAddToSimulation() local a = nil + 1 end"[..]);
        script.enter(&mut part);
        script.tick(&mut part, 1);
        assert_eq!(part.numbers[0], 0.0);
        assert!(script.take_errors(1).unwrap().1);
        script.tick(&mut part, 1);
        assert_eq!(part.numbers[0], 3.0);
        // A text that is none.
        let mut script = Component::new(&b"function onTick("[..]);
        script.enter(&mut part);
        assert!(!script.ticks() && script.take_errors(1).is_some());
    }

    /// `sub_14029B770` and its kin read the matrix before they look whether
    /// there is anything to draw into.
    #[test]
    fn a_bad_matrix_is_an_error_of_the_drawing_functions_too() {
        for call in ["renderMesh0({})", "renderLaser(matrix.identity(), 1, 2)"] {
            let mut script = Component::new(format!("function onTick() component.{call} end").into_bytes());
            script.enter(&mut Part::default());
            script.tick(&mut Part::default(), 1);
            assert!(script.ticks(), "{call}");
        }
        for call in ["renderMesh0(1)", "renderMesh1(nil)", "renderMesh2({x = 1})", "renderLaser(true, 1, 2)"] {
            let mut script = Component::new(format!("function onTick() component.{call} end").into_bytes());
            script.enter(&mut Part::default());
            script.tick(&mut Part::default(), 1);
            assert!(!script.ticks(), "{call}");
        }
    }

    #[test]
    fn a_parts_script_keeps_what_it_parses() {
        let source = "a, b, c = 1.5, true, \"x\"
            function onTick() a, b, c = 2.5, false, \"longer\" end
            function onParse()
                a = parser.parseNumber(\"a\", a)
                b = parser.parseBool(\"b\", b)
                c = parser.parseString(\"c\", c)
            end";
        let (mut part, mut one) = (Part::default(), Component::new(source.as_bytes()));
        one.enter(&mut part);
        one.tick(&mut part, 1);
        let kept = one.save().unwrap();
        assert_eq!(kept, Parsed { bools: vec![(b"b".to_vec(), false)], numbers: vec![(b"a".to_vec(), 2.5)], texts: vec![(b"c".to_vec(), b"longer".to_vec())] });
        let mut two = one.clone();
        two.enter(&mut part);
        assert_ne!(two.save().as_ref(), Some(&kept));
        two.restore(kept.clone());
        assert_eq!(two.save(), Some(kept));
        // Outside of it the value comes back as it was given, not kept.
        let mut out = Component::new(&b"function onTick() local v, ok = parser.parseNumber(\"a\", 4) component.setOutputLogicSlotFloat(0, ok and 1 or v) end"[..]);
        out.enter(&mut part);
        out.tick(&mut part, 1);
        assert_eq!(part.numbers[0], 4.0);
    }

    /// A call that does not end is stopped - in one of Lua's own functions
    /// too - and nothing of the script is called after that: not even its
    /// `onParse`, which is otherwise called at every telling of its state.
    #[test]
    fn a_script_that_does_not_end_is_stopped_once() {
        // Lua takes such a table for 5 << 59 long.
        let sparse: String = (0..60).map(|k| format!(",[{}]=1", 5u64 << k)).collect();
        let endless = [
            "function onTick() while true do end end".to_owned(),
            "function onParse() while true do end end".to_owned(),
            "function onTick() (''):rep(1 << 60) end".to_owned(),
            "function onTick() table.move({}, 1, 1 << 60, 2) end".to_owned(),
            format!("t = {{1,1,1,1{sparse}}} function onTick() table.insert(t, 1, 0) end"),
            format!("t = {{1,1,1,1{sparse}}} function onTick() table.remove(t, 1) end"),
            "function onTick() ('a'):rep(3000):find(('.-'):rep(8) .. 'b') end".to_owned(),
            "function onTick() ('a'):rep(3000):gsub(('a*'):rep(8) .. 'b', '') end".to_owned(),
            "function onTick() ('('):rep(1 << 21):find('%b()') end".to_owned(),
            "function onTick() ('a'):rep(1 << 22):find(('a'):rep(1 << 21) .. 'b', 1, true) end".to_owned(),
        ];
        for source in endless {
            let (mut part, mut script) = (Part::default(), Component::new(source.as_bytes()));
            script.vehicle.patience.store(60, Relaxed);
            script.enter(&mut part);
            let began = std::time::Instant::now();
            for _ in 0..50 {
                script.tick(&mut part, 1);
                script.save();
            }
            assert!(began.elapsed().as_millis() < 1500, "{source}: {:?}", began.elapsed());
            assert!(script.is_dead() && !script.ticks() && script.save().is_none(), "{source}");
            let (errors, first) = script.take_errors(2).unwrap();
            assert!(!first && errors.len() == 1 && errors[0].contains("max execution time exceeded"), "{source}: {errors:?}");
            // Not when it comes into the world again, either.
            script.leave(&mut part);
            script.enter(&mut part);
            assert!(!script.ticks() && script.take_errors(2).is_none());
        }
    }

    /// Nor does reading a text take longer than running it may, however its
    /// author has made it: each of these took seconds, the square of its
    /// length, with no instruction run yet.
    #[test]
    fn a_text_that_is_long_to_read_is_stopped() {
        let functions = "function f() ".repeat(150);
        for (what, source) in [
            ("elseif", format!("local a if a then {} end", "elseif a then ".repeat(80_000))),
            ("goto", format!("do {} ::a:: end ", "goto a ".repeat(32_000)).repeat(8)),
            ("or", format!("local a x = {} a", "a or ".repeat(80_000))),
            ("names", format!("{functions} {} {}", "x = y ".repeat(400_000), "end ".repeat(150))),
        ] {
            let (mut part, mut script) = (Part::default(), Component::new(source.as_bytes()));
            script.vehicle.patience.store(60, Relaxed);
            let began = std::time::Instant::now();
            script.enter(&mut part);
            assert!(began.elapsed().as_millis() < 600, "{what}: {:?}", began.elapsed());
            let (errors, _) = script.take_errors(1).expect(what);
            assert!(script.is_dead() && errors[0].contains("max execution time exceeded"), "{what}: {errors:?}");
        }
        // What is only long is read as ever.
        let mut script = Component::new(format!("t = {{{}}} function onTick() component.setOutputLogicSlotFloat(0, #t) end", "1,".repeat(200_000)).as_bytes());
        let mut part = Part::default();
        script.enter(&mut part);
        script.tick(&mut part, 1);
        assert_eq!(part.numbers[0], 200_000.0);
    }

    /// Told, saved and let go, all scripts of a vehicle's parts are called:
    /// not for longer than all may take together.
    #[test]
    fn scripts_have_a_time_together_aside_of_their_ticks() {
        let mut part = Part::default();
        let source = &b"n = 0 function onParse() n = parser.parseNumber('n', n + 1) end function onRemoveFromSimulation() component.setOutputLogicSlotFloat(0, n) end"[..];
        let mut one = Component::new(source);
        let mut two = one.beside(source);
        one.enter(&mut part);
        two.enter(&mut part);
        assert!(one.save().is_some() && one.save().is_some() && two.save().is_some());
        one.vehicle.room.owe(std::time::Duration::from_secs(1000));
        assert!(one.save().is_none() && two.save().is_none() && !one.is_dead());
        two.leave(&mut part);
        assert_eq!((part.numbers[0], two.ticks()), (0.0, false));
        // Another vehicle's are not concerned.
        let mut other = Component::new(source);
        other.enter(&mut part);
        assert!(other.save().is_some());
        other.leave(&mut part);
        assert_eq!(part.numbers[0], 1.0);
    }

    /// The more scripts of a vehicle do not end, the sooner they are
    /// stopped; another vehicle's are not concerned.
    #[test]
    fn a_vehicles_scripts_share_their_patience() {
        let source = &b"function onTick() while true do end end"[..];
        let mut one = Component::new(source);
        one.vehicle.patience.store(80, Relaxed);
        let mut others: Vec<Component> = (0..20).map(|_| one.beside(source)).collect();
        let mut part = Part::default();
        let began = std::time::Instant::now();
        for script in std::iter::once(&mut one).chain(&mut others) {
            script.enter(&mut part);
            script.tick(&mut part, 1);
            assert!(script.is_dead());
        }
        // 80 + 40 + 20 and nineteen times 20 again.
        assert!(began.elapsed().as_millis() < 2000, "{:?}", began.elapsed());
        assert_eq!((one.vehicle.patience.load(Relaxed), Component::new(source).vehicle.patience.load(Relaxed)), (PATIENCE_LEAST_MS, PATIENCE_MS));
    }

    /// One that always ends just before it would be stopped does not go on
    /// so for ever: what it took is gone from the patience.
    #[test]
    fn a_script_just_under_its_limit_is_stopped_in_the_end() {
        let mut part = Part { takes: 150, ..Part::default() };
        let mut script = Component::new(&b"function onTick() component.setOutputLogicSlotBool(0, true) for i = 1, 5000 do end end"[..]);
        script.vehicle.patience.store(400, Relaxed);
        script.enter(&mut part);
        let calls = (1..10).find(|_| {
            script.tick(&mut part, 1);
            script.is_dead()
        });
        assert!(calls.is_some_and(|n| n <= 4), "{calls:?}");
    }

    /// 400 parts of one vehicle that each keep 4 MB: they take what a
    /// vehicle may and the rest say why they do not run; the script of
    /// another vehicle runs all the same.
    #[test]
    fn a_vehicles_scripts_share_their_memory() {
        let mut part = Part::default();
        let one = Component::new(&b"keep = ('x'):rep(3900000) function onTick() component.setOutputLogicSlotBool(0, true) end"[..]);
        let mut all: Vec<Component> = (0..400).map(|_| one.clone()).collect();
        all.iter_mut().for_each(|script| script.enter(&mut part));
        let has: usize = all.iter().map(|script| script.held.bytes()).sum();
        assert!(has <= 128 << 20 && has > 120 << 20, "{has}");
        assert_eq!(one.vehicle.room.held(), has);
        let running = all.iter().filter(|script| script.ticks()).count();
        assert!((25..=33).contains(&running), "{running}");
        let (errors, _) = all[399].take_errors(1).unwrap();
        assert!(errors[0].contains("not enough memory"), "{errors:?}");
        let mut other = Component::new(&b"function onTick() component.setOutputLogicSlotBool(1, true) end"[..]);
        other.enter(&mut part);
        other.tick(&mut part, 1);
        assert!(part.bools[1] && other.ticks());
        drop(all);
        crate::bin::emptied();
        assert_eq!(one.vehicle.room.held(), 0);
    }

    #[test]
    fn a_scripts_memory_and_what_it_keeps_have_their_bounds() {
        let mut part = Part::default();
        for source in ["function onTick() local s = 'x' while true do s = s .. s end end", "function onTick() ('x'):rep(1 << 30) end", "function onTick() local t = {} while true do t[#t + 1] = {} end end"] {
            let mut script = Component::new(source.as_bytes());
            script.enter(&mut part);
            script.tick(&mut part, 1);
            let (errors, _) = script.take_errors(1).expect(source);
            assert!(errors[0].contains("memory") && !script.is_dead(), "{source}: {errors:?}");
        }
        let source = "function onParse()
            for i = 1, 100000 do all = parser.parseNumber('number ' .. i, i) == i end
            _, more = parser.parseString('number 1', 'text')
            _, known = parser.parseNumber('number 1', 2)
        end
        function onTick() component.setOutputLogicSlotBool(0, all and not more and known) end";
        let mut script = Component::new(source.as_bytes());
        script.enter(&mut part);
        let kept = script.save().unwrap();
        let size: usize = kept.numbers.iter().map(|(name, _)| 2 + name.len() + 4).sum();
        assert!(size <= KEPT_MOST && size > KEPT_MOST - 20 && kept.texts.is_empty(), "{size}");
        assert_eq!(kept.numbers[0], (b"number 1".to_vec(), 2.0));
        script.tick(&mut part, 1);
        assert!(part.bools[0], "every value was given back, kept or not");
    }

    /// A microcontroller's script is not watched inside Lua's functions, as
    /// in the original: it is stopped as they return.
    #[test]
    fn a_pattern_that_ends_late_is_only_stopped_for_a_part() {
        let mut part = Part::default();
        let text = "function onTick() found = ('a'):rep(120):find(('.-'):rep(3) .. 'b') end";
        let mut script = Component::new(text.as_bytes());
        script.vehicle.patience.store(20, Relaxed);
        script.enter(&mut part);
        script.tick(&mut part, 1);
        assert!(script.is_dead());
        let mut chip = crate::Script::new(text, Vec::new());
        chip.tick(&Composite::default(), &mut Composite::default());
        assert_eq!(chip.error(), None);
    }
}
