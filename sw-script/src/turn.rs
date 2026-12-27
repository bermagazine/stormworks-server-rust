//! Turns: vehicles whose logic is ticked side by side, on several
//! threads, do what depends on the order of the vehicles in the order they
//! would one after another (`reference/notes/perf_plan.md` 5).
//!
//! What draws on a state shared by all of them - Lua's `math.random` (the
//! C library's generator, patched in `lua-src/lua-5.3.6/lmathlib.c` to ask
//! for its turn), the original's `rand()` (`sw_core::fish::crt_rand`), the
//! serial numbers of drills and vacuums - goes through [`ordered`]. On a
//! thread that ticks the `k`-th vehicle of a batch ([`Turns::run_as`]),
//! that waits until every vehicle before it in the batch is done; the
//! vehicles after it wait in turn until it is done. A vehicle that never
//! draws never waits. Vehicles are handed out in their order, so the one
//! waited for is always running: nothing waits for ever. Outside a batch
//! nothing waits.
//!
//! On Windows the generator of Lua is MSVC's `rand()` written out, one
//! state a thread as the C library has it; a batch's threads draw from the
//! state of the thread that made the batch, as they would have, ticking
//! there one after another.

use std::cell::Cell;
use std::sync::{Condvar, Mutex};

/// The vehicles of one batch: how many of them, from the first, are done.
pub struct Turns {
    state: Mutex<(usize, Vec<bool>)>,
    moved: Condvar,
    /// The Lua generator's state of the thread that made the batch.
    seed: usize,
}

thread_local! {
    /// The batch and the place in it of the vehicle this thread ticks.
    static MINE: Cell<Option<(*const Turns, usize)>> = const { Cell::new(None) };
    /// The Lua generator's state to draw from instead of this thread's.
    static SEED: Cell<usize> = const { Cell::new(0) };
}

extern "C" {
    static mut sw_lua_rand_turn: Option<unsafe extern "C" fn()>;
    static mut sw_lua_rand_state: Option<unsafe extern "C" fn() -> *mut u32>;
    fn sw_lua_rand_own() -> *mut u32;
}

unsafe extern "C" fn lua_turn() {
    wait_for_turn();
}

unsafe extern "C" fn lua_state() -> *mut u32 {
    SEED.with(Cell::get) as *mut u32
}

fn hooks() {
    static SET: std::sync::Once = std::sync::Once::new();
    SET.call_once(|| {
        // SAFETY: set once, before any batch, and only read by Lua after;
        // both functions are sound on any thread.
        unsafe {
            sw_lua_rand_turn = Some(lua_turn);
            sw_lua_rand_state = Some(lua_state);
        }
    });
}

/// Runs `work` when it is the turn of this thread's vehicle (at once
/// outside a batch).
pub fn ordered<T>(work: impl FnOnce() -> T) -> T {
    wait_for_turn();
    work()
}

fn wait_for_turn() {
    let Some((turns, k)) = MINE.with(Cell::get) else { return };
    // SAFETY: set by `run_as` from a batch that outlives the call.
    let turns = unsafe { &*turns };
    let mut state = turns.state.lock().unwrap_or_else(|e| e.into_inner());
    while state.0 < k {
        state = turns.moved.wait(state).unwrap_or_else(|e| e.into_inner());
    }
}

// SAFETY: the raw seed address is only used by the batch's threads, one at
// a time (each draws in its turn), while the thread it belongs to waits for
// them.
unsafe impl Sync for Turns {}
unsafe impl Send for Turns {}

impl Turns {
    /// A batch of `count` vehicles, made by the thread whose Lua generator
    /// they draw from.
    pub fn new(count: usize) -> Turns {
        hooks();
        // SAFETY: the address of this thread's own state.
        let seed = unsafe { sw_lua_rand_own() } as usize;
        Turns { state: Mutex::new((0, vec![false; count])), moved: Condvar::new(), seed }
    }

    /// Ticks the `k`-th vehicle of the batch on this thread: [`ordered`]
    /// waits for the vehicles before it. Done when `work` returns or
    /// panics.
    pub fn run_as<T>(&self, k: usize, work: impl FnOnce() -> T) -> T {
        struct Done<'a>(&'a Turns, usize, Option<(*const Turns, usize)>, usize);
        impl Drop for Done<'_> {
            fn drop(&mut self) {
                MINE.with(|m| m.set(self.2));
                SEED.with(|s| s.set(self.3));
                let mut state = self.0.state.lock().unwrap_or_else(|e| e.into_inner());
                state.1[self.1] = true;
                while state.0 < state.1.len() && state.1[state.0] {
                    state.0 += 1;
                }
                self.0.moved.notify_all();
            }
        }
        let before = MINE.with(|m| m.replace(Some((self as *const Turns, k))));
        let seed = SEED.with(|s| s.replace(self.seed));
        let _done = Done(self, k, before, seed);
        work()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    /// What each vehicle drew, in turn, is what it would have drawn ticked
    /// one after another, however the threads run.
    #[test]
    fn vehicles_draw_in_their_order_whatever_the_threads() {
        let counter = Arc::new(std::sync::atomic::AtomicU32::new(0));
        for _ in 0..20 {
            counter.store(0, std::sync::atomic::Ordering::SeqCst);
            let turns = Turns::new(6);
            let next = std::sync::atomic::AtomicUsize::new(0);
            let drawn: Vec<Mutex<Vec<u32>>> = (0..6).map(|_| Mutex::new(Vec::new())).collect();
            std::thread::scope(|scope| {
                for _ in 0..3 {
                    scope.spawn(|| loop {
                        let k = next.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                        if k >= 6 {
                            break;
                        }
                        turns.run_as(k, || {
                            std::thread::sleep(std::time::Duration::from_micros(((6 - k) * 200) as u64));
                            if k != 2 {
                                for _ in 0..3 {
                                    let n = ordered(|| counter.fetch_add(1, std::sync::atomic::Ordering::SeqCst));
                                    drawn[k].lock().unwrap().push(n);
                                }
                            }
                        });
                    });
                }
            });
            let all: Vec<u32> = drawn.iter().flat_map(|d| d.lock().unwrap().clone()).collect();
            assert_eq!(all, (0..15).collect::<Vec<u32>>());
        }
    }

    #[cfg(windows)]
    extern "C" {
        fn rand() -> i32;
        fn srand(seed: u32);
    }

    /// Lua's `math.random` on Windows is MSVC's `rand()`, written out: the
    /// same numbers from the same seed, one state a thread.
    #[cfg(windows)]
    #[test]
    fn luas_generator_is_the_c_librarys() {
        let lua = || {
            let lua = mlua::Lua::new_with(mlua::StdLib::MATH, mlua::LuaOptions::new()).unwrap();
            lua.load("math.randomseed(7) local t = {} for i = 1, 20 do t[i] = math.random() end return t").eval::<Vec<f64>>().unwrap()
        };
        let ours = std::thread::spawn(lua).join().unwrap();
        let theirs = std::thread::spawn(|| unsafe {
            srand(7);
            rand();
            (0..20).map(|_| f64::from(rand()) * (1.0 / (f64::from(0x7fff) + 1.0))).collect::<Vec<f64>>()
        })
        .join()
        .unwrap();
        assert_eq!(ours, theirs);
        // Unseeded, as a thread starts.
        let fresh = std::thread::spawn(|| {
            let lua = mlua::Lua::new_with(mlua::StdLib::MATH, mlua::LuaOptions::new()).unwrap();
            lua.load("return math.random()").eval::<f64>().unwrap()
        })
        .join()
        .unwrap();
        let crt = std::thread::spawn(|| f64::from(unsafe { rand() }) / 32768.0).join().unwrap();
        assert_eq!(fresh, crt);
    }
}
