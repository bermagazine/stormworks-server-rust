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
//! Turns go into one another: a vehicle whose microprocessors are run side
//! by side makes turns of its own for them, and each waits for those before
//! it and for the vehicles before its own.
//!
//! What needs that order but nothing of whose result is asked for in the
//! tick - a script's HTTP request - waits for nobody: it is put aside
//! ([`after`]) and done in the vehicles' order once the batch is.
//!
//! On Windows the generator of Lua is MSVC's `rand()` written out, one
//! state a thread as the C library has it; a batch's threads draw from the
//! state of the thread that made the batch, as they would have, ticking
//! there one after another.

use std::cell::Cell;
use std::sync::{Condvar, Mutex};
use std::time::{Duration, Instant};

/// The vehicles of one batch: how many of them, from the first, are done.
pub struct Turns {
    state: Mutex<(usize, Vec<bool>)>,
    moved: Condvar,
    /// The Lua generator's state of the thread that made the batch, or that
    /// it draws from itself.
    seed: usize,
    /// The turn of the thread that made the batch, when it has one.
    outer: Option<(*const Turns, usize)>,
    /// What was put aside, and by whose turn.
    after: Mutex<Vec<(usize, Box<dyn FnOnce() + Send>)>>,
}

thread_local! {
    /// The batch and the place in it of the vehicle this thread ticks.
    static MINE: Cell<Option<(*const Turns, usize)>> = const { Cell::new(None) };
    /// The Lua generator's state to draw from instead of this thread's.
    static SEED: Cell<usize> = const { Cell::new(0) };
    /// See [`waited`].
    static WAITED: Cell<Duration> = const { Cell::new(Duration::ZERO) };
}

/// How long this thread has waited for its turns altogether: what a limit
/// on a script's time leaves out, for one after the other nothing waits.
pub fn waited() -> Duration {
    WAITED.with(Cell::get)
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

/// Runs `work` once the batch is done, after what the vehicles before this
/// thread's put aside and what its own did before (at once outside a batch).
pub fn after(work: impl FnOnce() + Send + 'static) {
    match MINE.with(Cell::get) {
        None => work(),
        // SAFETY: as in `wait_for_turn`.
        Some((turns, k)) => unsafe { &*turns }.after.lock().unwrap_or_else(|e| e.into_inner()).push((k, Box::new(work))),
    }
}

fn wait_for_turn() {
    let mut mine = MINE.with(Cell::get);
    while let Some((turns, k)) = mine {
        // SAFETY: set by `run_as` from a batch that outlives the call; the
        // outer one outlives that.
        let turns = unsafe { &*turns };
        let mut state = turns.state.lock().unwrap_or_else(|e| e.into_inner());
        if state.0 < k {
            let began = Instant::now();
            while state.0 < k {
                state = turns.moved.wait(state).unwrap_or_else(|e| e.into_inner());
            }
            WAITED.with(|w| w.set(w.get() + began.elapsed()));
        }
        mine = turns.outer;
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
        let seed = match SEED.with(Cell::get) {
            // SAFETY: the address of this thread's own state.
            0 => unsafe { sw_lua_rand_own() as usize },
            seed => seed,
        };
        Turns { state: Mutex::new((0, vec![false; count])), moved: Condvar::new(), seed, outer: MINE.with(Cell::get), after: Mutex::default() }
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

/// The batch is over: what was put aside, now or, when the batch was made
/// within another's turn, once that one is done.
impl Drop for Turns {
    fn drop(&mut self) {
        let mut all = std::mem::take(self.after.get_mut().unwrap_or_else(|e| e.into_inner()));
        if std::thread::panicking() {
            return;
        }
        all.sort_by_key(|(k, _)| *k);
        for (_, work) in all {
            after(work);
        }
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

    /// The same with turns inside turns: each vehicle's parts draw in their
    /// order, after every vehicle before it.
    #[test]
    fn parts_draw_in_their_order_within_their_vehicles_turn() {
        for _ in 0..20 {
            let drawn = Mutex::new(Vec::new());
            let turns = Turns::new(4);
            std::thread::scope(|scope| {
                for k in 0..4usize {
                    let (turns, drawn) = (&turns, &drawn);
                    scope.spawn(move || {
                        turns.run_as(k, || {
                            let parts = Turns::new(3);
                            std::thread::scope(|scope| {
                                for j in 0..3usize {
                                    let parts = &parts;
                                    scope.spawn(move || {
                                        parts.run_as(j, || {
                                            std::thread::sleep(std::time::Duration::from_micros(((12 - 3 * k - j) * 50) as u64));
                                            ordered(|| drawn.lock().unwrap().push((k, j)));
                                        })
                                    });
                                }
                            });
                            ordered(|| drawn.lock().unwrap().push((k, 3)));
                        })
                    });
                }
            });
            let wanted: Vec<(usize, usize)> = (0..4).flat_map(|k| (0..4).map(move |j| (k, j))).collect();
            assert_eq!(*drawn.lock().unwrap(), wanted);
        }
    }

    /// What is put aside is done in the order of the vehicles and, within
    /// one, of its parts, when all are done; and nobody waits for it.
    #[test]
    fn what_is_put_aside_is_done_in_order_once_the_batch_is() {
        static DONE: Mutex<Vec<(usize, usize)>> = Mutex::new(Vec::new());
        let aside = |k: usize, j: usize| after(move || DONE.lock().unwrap().push((k, j)));
        for _ in 0..20 {
            let turns = Turns::new(4);
            std::thread::scope(|scope| {
                for k in 0..4usize {
                    let turns = &turns;
                    scope.spawn(move || {
                        turns.run_as(k, || {
                            aside(k, 0);
                            let parts = Turns::new(3);
                            std::thread::scope(|scope| {
                                for j in 0..3usize {
                                    let parts = &parts;
                                    scope.spawn(move || {
                                        parts.run_as(j, || {
                                            std::thread::sleep(Duration::from_micros(((12 - 3 * k - j) * 50) as u64));
                                            aside(k, 2 * j + 1);
                                            aside(k, 2 * j + 2);
                                        })
                                    });
                                }
                            });
                            drop(parts);
                            aside(k, 7);
                            assert_eq!(waited(), Duration::ZERO);
                        })
                    });
                }
            });
            assert!(DONE.lock().unwrap().is_empty());
            drop(turns);
            let wanted: Vec<(usize, usize)> = (0..4).flat_map(|k| (0..8).map(move |j| (k, j))).collect();
            assert_eq!(std::mem::take(&mut *DONE.lock().unwrap()), wanted);
        }
        after(|| DONE.lock().unwrap().push((9, 9)));
        assert_eq!(*DONE.lock().unwrap(), [(9, 9)]);
    }

    /// The time a thread waits for its turn is told apart.
    #[test]
    fn waiting_for_a_turn_is_counted() {
        let turns = Turns::new(2);
        std::thread::scope(|scope| {
            scope.spawn(|| turns.run_as(0, || std::thread::sleep(Duration::from_millis(60))));
            let second = scope.spawn(|| {
                assert_eq!(waited(), Duration::ZERO);
                turns.run_as(1, || {
                    ordered(|| ());
                    let once = waited();
                    ordered(|| ());
                    assert_eq!(waited(), once);
                    once
                })
            });
            assert!(second.join().unwrap() >= Duration::from_millis(10));
        });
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
