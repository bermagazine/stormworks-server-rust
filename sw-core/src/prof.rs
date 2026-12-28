//! Where a tick's time goes: the server's phases, timed when asked
//! ([`set_on`]), for benchmarks and hunts for lost TPS. Off it costs a
//! relaxed load and a branch at each zone; it never changes what is
//! computed.
//!
//! ```ignore
//! let _z = sw_core::prof::zone(sw_core::prof::Zone::Water);
//! ```
//!
//! Zones may nest: each counts its own time, its children's included.

use std::cell::RefCell;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

static ON: AtomicBool = AtomicBool::new(false);

macro_rules! zones {
    ($($name:ident => $label:literal,)*) => {
        /// A phase of the tick.
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        #[repr(usize)]
        pub enum Zone { $($name,)* }
        /// Each zone's name, in the order of [`Zone`].
        pub const NAMES: &[&str] = &[$($label,)*];
    };
}

zones! {
    Logic => "logic (Physics::tick_logic)",
    LogicBefore => "  logic: connections, docks, magalls, sonar, rigs, radar",
    LogicFrames => "  logic: body frames",
    LogicVehicle => "  logic: vehicles' tick (Logic::tick_bodies)",
    DriveBegin => "    drive begin (torque net, power A, fluids begin)",
    Compartments => "    compartments (fluids.tick_compartments)",
    Flooding => "    water through doors and holes (logic::flooding)",
    PartsChip => "    parts: microcontrollers",
    PartsLua => "      of them Lua scripts",
    PartsGate => "    parts: gates and sensors",
    PartsWheel => "    parts: wheels",
    PartsThrust => "    parts: propellers, rudders, rotors, jets, rockets",
    PartsEngine => "    parts: engines, modular, motors, gears, cells",
    PartsDrive => "    parts: seats, gyros, joints, stabilizers, parachutes",
    PartsFluid => "    parts: fluid (pumps, tanks, valves)",
    PartsSteam => "    parts: steam and nuclear",
    PartsMisc => "    parts: misc, moving, weapons, hooks, connectors",
    PartsOther => "    parts: lamps, buttons, panels, signals, holders",
    DriveEnd => "    drive end (props, rotors, modular, fluids end, power pay-back)",
    Links => "    links",
    LogicPush => "  logic: pushes, joints, part commands",
    LogicSide => "  logic: vehicles ticked side by side (each, on its thread)",
    LogicBatch => "  logic: runs of vehicles ticked side by side",
    LogicAfter => "  logic: magalls/welds, ropes, connections, rails, rigs",
    Ropes => "    ropes, nets, sails",
    Drops => "drops of what sprays (spray_step, hand_drops_step, douse)",
    Forest => "forest (Sessions::forest_step)",
    Trees => "trees (Physics::keep_trees)",
    Step => "step (Physics::step)",
    StepBefore => "  step: connections, docks, reactors, tools, vacuums",
    Space => "  space step (Space::step)",
    Water => "    water and air on hulls",
    SeaAhead => "    the sea's next mesh, while the step is in the air",
    Pushes => "    pushes",
    BulletIn => "    to Bullet",
    BulletStep => "    Bullet stepSimulation",
    BulletOut => "    from Bullet",
    StepAfter => "  step: poses, joints read, motion events",
    State => "state blocks (write_state)",
    Motion => "motion events (encode)",
    TakeIn => "spawn: taken in from the threads (take_in_prepared)",
    SpawnOnTick => "spawn: read on the tick (no threads)",
    Streamer => "streamer (streamer_step)",
    StreamerPass => "  streamer: pass",
    StreamerLoad => "  streamer: loads finished",
    Add => "    physics.add",
    AddGround => "      ground wanted (want_ground)",
    SeaWait => "        waited for the tiles' thread (islands, rails)",
    SeaFloor => "        sea floor patches",
    GroundRead => "        tile files read (ground::tile_ground)",
    GroundMake => "        meshes made (their trees)",
    GroundWait => "        waited for the ground's thread",
    GroundAdd => "        meshes into the space",
    AddBodies => "      bodies into the space",
    PieceShapes => "        a piece's shapes (regions, hulls)",
    PieceRapier => "        a piece into rapier's world",
    PieceBullet => "        a piece into Bullet (and its water)",
    PieceCompound => "          its compound built (boxes, hulls)",
    PieceBody => "          its body made and into Bullet's world",
    AddParts => "      parts and bogies",
    AddFirst => "      first spawn (temperatures, rods, resources)",
    AddIndex => "      index, connections, ropes",
    Added => "    event 43 (Vehicle::added)",
    VehicleData => "vehicle data and state asked for",
    EndTick => "end of the tick (addons, updates)",
    ReadShafts => "read: logic: shafts",
    ReadPairs => "read: logic: joint pairs",
    ReadWiring => "read: logic: jets, rockets, electric wiring",
    ReadEngines => "read: logic: modular engines, steam",
    ReadFluids => "read: logic: fluid networks",
    ReadParts => "read: logic: the parts",
    ReadChips => "read: logic: parts: microcontrollers (Chip::new)",
    ReadLua => "read: logic: parts: of them Lua loaded (Script::new)",
    ReadGrid => "read: state layout: grids",
    ReadInside => "read: state layout: what each body encloses (with_inside)",
    ReadNetworks => "read: state layout: the rest per body",
    ReadWater => "read: weighing: the hull generator (state::water)",
}

const COUNT: usize = NAMES.len();

/// What a thread spent in each zone, in [`clock`]'s ticks, and how often it
/// went in.
pub type Spent = [(u64, u64); COUNT];

thread_local! {
    static SPENT: RefCell<Spent> = const { RefCell::new([(0, 0); COUNT]) };
}

/// The time as the zones take it: the processor's own counter where there
/// is one, for the parts' zones are gone into ten thousand times a tick, and
/// on a live server they are always on.
#[cfg(target_arch = "x86_64")]
#[inline]
pub(crate) fn clock() -> u64 {
    // SAFETY: every x86-64 processor has the instruction.
    unsafe { std::arch::x86_64::_rdtsc() }
}

#[cfg(not(target_arch = "x86_64"))]
#[inline]
pub(crate) fn clock() -> u64 {
    static FIRST: OnceLock<Instant> = OnceLock::new();
    FIRST.get_or_init(Instant::now).elapsed().as_nanos() as u64
}

/// When the timing was first turned on, by the system's clock and by
/// [`clock`].
fn began() -> &'static (Instant, u64) {
    static BEGAN: OnceLock<(Instant, u64)> = OnceLock::new();
    BEGAN.get_or_init(|| (Instant::now(), clock()))
}

/// Nanoseconds in one of [`clock`]'s ticks, by all the time since
/// [`began`].
fn tick_ns() -> f64 {
    let (instant, count) = *began();
    loop {
        let (passed, counted) = (instant.elapsed(), clock().wrapping_sub(count));
        if passed >= Duration::from_millis(1) && counted > 0 {
            return passed.as_nanos() as f64 / counted as f64;
        }
        std::hint::spin_loop();
    }
}

fn spend(zone: Zone, since: u64, now: u64, times: u64) {
    SPENT.with(|s| {
        let slot = &mut s.borrow_mut()[zone as usize];
        // Two processors' counters may be a few ticks apart.
        slot.0 += now.saturating_sub(since);
        slot.1 += times;
    });
}

/// Turns the timing on or off, for every thread.
pub fn set_on(on: bool) {
    began();
    ON.store(on, Relaxed);
}

/// Whether zones are timed.
#[inline]
pub fn on() -> bool {
    ON.load(Relaxed)
}

/// A zone being timed: its time is counted when it is dropped.
#[must_use]
pub struct Timed(Option<(Zone, u64)>);

/// Starts timing `zone`, when timing is on.
#[inline]
pub fn zone(zone: Zone) -> Timed {
    Timed(on().then(|| (zone, clock())))
}

impl Drop for Timed {
    #[inline]
    fn drop(&mut self) {
        if let Some((zone, started)) = self.0 {
            spend(zone, started, clock(), 1);
        }
    }
}

/// Zones that follow one another without a gap, each until the next: the
/// clock is read once where one ends and the other begins, and not at all
/// between two of the same.
#[must_use]
pub struct Laps {
    on: bool,
    /// The zone it is in, since when, and how often it was gone into.
    now: Option<(Zone, u64, u64)>,
}

impl Laps {
    #[inline]
    pub fn new() -> Laps {
        Laps { on: on(), now: None }
    }

    /// The time from here on is `zone`'s.
    #[inline]
    pub fn to(&mut self, zone: Zone) {
        if !self.on {
            return;
        }
        match &mut self.now {
            Some((now, _, times)) if *now == zone => *times += 1,
            _ => self.turn(Some(zone)),
        }
    }

    fn turn(&mut self, zone: Option<Zone>) {
        let at = clock();
        if let Some((was, since, times)) = self.now.take() {
            spend(was, since, at, times);
        }
        self.now = zone.map(|zone| (zone, at, 1));
    }
}

impl Default for Laps {
    fn default() -> Laps {
        Laps::new()
    }
}

impl Drop for Laps {
    #[inline]
    fn drop(&mut self) {
        if self.now.is_some() {
            self.turn(None);
        }
    }
}

/// Bullet's own profile (its zones) kept from now on, or not (the default:
/// it costs the step time); nothing computed changes.
pub fn set_bullet_on(on: bool) {
    #[cfg(feature = "bullet")]
    sw_bullet::profile_enable(on);
    #[cfg(not(feature = "bullet"))]
    let _ = on;
}

/// Worlds made from now on collide bodies with the ground's meshes by
/// Bullet's own algorithms (on) or by sw-bullet's cheaper copies of them
/// (the default), which compute the same; for timing the two.
pub fn set_bullet_stock_mesh(on: bool) {
    #[cfg(feature = "bullet")]
    sw_bullet::set_stock_mesh(on);
    #[cfg(not(feature = "bullet"))]
    let _ = on;
}

/// Bullet's own profile of this thread since the last call (its zones,
/// indented, in ms and calls), then started again; empty without Bullet.
pub fn take_bullet() -> String {
    #[cfg(feature = "bullet")]
    {
        let text = sw_bullet::profile_text();
        sw_bullet::profile_reset();
        text
    }
    #[cfg(not(feature = "bullet"))]
    String::new()
}

/// What this thread spent in each zone since the last take, and how often
/// it went in, in the order of [`Zone`]; then starts again from nothing.
pub fn take() -> Vec<(&'static str, Duration, u64)> {
    let ns = tick_ns();
    NAMES.iter().zip(take_spent()).map(|(name, (d, n))| (*name, Duration::from_nanos((d as f64 * ns) as u64), n)).collect()
}

/// What this thread spent since the last take, as it is kept, then starts
/// again from nothing: for a thread that works for another
/// ([`add_spent`]). (Zones nest by thread: a helper's zones are its own.)
pub fn take_spent() -> Spent {
    SPENT.with(|s| std::mem::replace(&mut *s.borrow_mut(), [(0, 0); COUNT]))
}

/// Adds what another thread spent ([`take_spent`]) to this thread's.
pub fn add_spent(spent: &Spent) {
    SPENT.with(|s| {
        for (mine, (d, n)) in s.borrow_mut().iter_mut().zip(spent) {
            mine.0 += d;
            mine.1 += n;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Laps count each zone's time once, and the counter's time is the
    /// clock's.
    #[test]
    fn laps_follow_one_another() {
        take();
        let started = Instant::now();
        let mut laps = Laps { on: true, now: None };
        for zone in [Zone::PartsGate, Zone::PartsGate, Zone::PartsWheel, Zone::PartsGate] {
            laps.to(zone);
            std::thread::sleep(Duration::from_millis(5));
        }
        drop(laps);
        let whole = started.elapsed();
        let spent = take();
        let of = |zone: Zone| (spent[zone as usize].1, spent[zone as usize].2);
        assert_eq!((of(Zone::PartsGate).1, of(Zone::PartsWheel).1), (3, 1));
        let both = of(Zone::PartsGate).0 + of(Zone::PartsWheel).0;
        assert!(of(Zone::PartsGate).0.as_millis() >= 14 && of(Zone::PartsWheel).0.as_millis() >= 4, "{spent:?}");
        assert!(both.as_secs_f64() > 0.019 && both.as_secs_f64() < whole.as_secs_f64() * 1.05, "{both:?} of {whole:?}");
    }
}
