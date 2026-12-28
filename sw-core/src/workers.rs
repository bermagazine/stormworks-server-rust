//! A few threads kept for the tick's work that splits into independent
//! pieces (the water and the air on each body, [`crate::space::Space::step`]).
//!
//! [`each`] runs `work(i)` for every `i` below a count, spread over the
//! kept threads and the calling one, and returns once all are done. Which
//! thread does which piece changes from run to run, so a piece must not
//! depend on another's: each writes only what is its own, and whatever is
//! summed over the pieces is summed afterwards, in their order, by the
//! caller. That way the result is the same bits as one thread doing the
//! pieces one after the other.
//!
//! How many threads: [`THREADS`] (0, the default: one fewer than the
//! machine's cores, at most 7; 1: no threads, everything on the caller's).
//!
//! [`crew`] is for pieces that differ much in length (the runs of vehicles
//! whose logic is ticked side by side): a thread left without a piece helps
//! with what a piece still at work gives to be shared ([`share`]).

use std::cell::Cell;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};

/// How many threads [`each`] uses, the caller's included; 0 is the
/// machine's cores less one, at most 7 (`--physics-threads`).
pub static THREADS: AtomicUsize = AtomicUsize::new(0);

/// The threads [`each`] would use now (and Bullet's narrow phase,
/// `space::bullet`). With [`THREADS`] at 0, `SW_PHYSICS_THREADS` (for the
/// tests: the same as `--physics-threads`) or the default.
pub fn threads() -> usize {
    match THREADS.load(Ordering::Relaxed) {
        0 => {
            static DEFAULT: OnceLock<usize> = OnceLock::new();
            *DEFAULT.get_or_init(|| {
                std::env::var("SW_PHYSICS_THREADS")
                    .ok()
                    .and_then(|v| v.parse::<usize>().ok())
                    .filter(|&n| n > 0)
                    .map_or_else(|| std::thread::available_parallelism().map_or(1, |n| n.get()).saturating_sub(1).clamp(1, 7), |n| n.min(64))
            })
        }
        n => n.min(64),
    }
}

/// One run of [`each`]: the work, how many pieces, the next one to take,
/// and how many threads are still in it.
struct Job {
    /// The caller's closure with its lifetime taken off: it lives as long
    /// as [`each`] does, which does not return before every thread is out
    /// of it (`busy` back at 0).
    work: &'static (dyn Fn(usize) + Sync),
    count: usize,
    /// How many of the kept threads may work on it, from the first.
    helpers: usize,
    next: AtomicUsize,
    busy: AtomicUsize,
    /// Whether the caller's panics are taken as errors ([`crate::caught`]),
    /// and whether a piece panicked.
    caught: bool,
    panicked: std::sync::atomic::AtomicBool,
}

impl Job {
    /// SAFETY: whoever makes one sees to it that `work` is not called after
    /// it is gone (see `Job::work`).
    unsafe fn new(count: usize, helpers: usize, work: &(dyn Fn(usize) + Sync)) -> Arc<Job> {
        let work: &'static (dyn Fn(usize) + Sync) = unsafe { std::mem::transmute::<&(dyn Fn(usize) + Sync), &'static (dyn Fn(usize) + Sync)>(work) };
        Arc::new(Job { work, count, helpers, next: AtomicUsize::new(0), busy: AtomicUsize::new(1), caught: crate::caught::here(), panicked: std::sync::atomic::AtomicBool::new(false) })
    }
}

struct Pool {
    /// The job being run, and a number that changes with each new one.
    job: Mutex<(Option<Arc<Job>>, u64)>,
    start: Condvar,
    done: Mutex<()>,
    finished: Condvar,
    spawned: AtomicUsize,
}

fn pool() -> &'static Pool {
    static POOL: OnceLock<Pool> = OnceLock::new();
    POOL.get_or_init(|| Pool { job: Mutex::new((None, 0)), start: Condvar::new(), done: Mutex::new(()), finished: Condvar::new(), spawned: AtomicUsize::new(0) })
}

/// Takes pieces of `job` until none are left.
fn work_on(job: &Job) {
    loop {
        let i = job.next.fetch_add(1, Ordering::Relaxed);
        if i >= job.count {
            break;
        }
        // The caller panics in its turn, where the process lives on: the
        // server ends at once, for other pieces may wait for what this one
        // would have done.
        if crate::caught::catch_for(job.caught, || (job.work)(i)).is_err() {
            job.panicked.store(true, Ordering::Relaxed);
        }
    }
}

fn worker(pool: &'static Pool, number: usize) {
    let mut seen = 0u64;
    loop {
        let job = {
            let mut slot = pool.job.lock().unwrap_or_else(|e| e.into_inner());
            while slot.1 == seen {
                slot = pool.start.wait(slot).unwrap_or_else(|e| e.into_inner());
            }
            seen = slot.1;
            slot.0.clone()
        };
        let Some(job) = job.filter(|job| number < job.helpers) else { continue };
        // A thread that comes late to a job already done takes nothing.
        if job.busy.fetch_add(1, Ordering::AcqRel) == usize::MAX {
            continue;
        }
        work_on(&job);
        if job.busy.fetch_sub(1, Ordering::AcqRel) == 1 {
            let _guard = pool.done.lock().unwrap_or_else(|e| e.into_inner());
            pool.finished.notify_all();
        }
    }
}

/// Runs `work(i)` for each `i` in `0..count`, on up to [`threads`]
/// threads; returns when every piece is done. A piece that panics makes
/// this panic once all are done (in the server the process ends at once,
/// outside [`crate::caught::catch`]).
pub fn each(count: usize, work: &(dyn Fn(usize) + Sync)) {
    each_on(threads(), count, work);
}

/// [`each`] on up to `threads` threads.
fn each_on(threads: usize, count: usize, work: &(dyn Fn(usize) + Sync)) {
    let threads = threads.min(count);
    if threads <= 1 {
        (0..count).for_each(work);
        return;
    }
    let pool = pool();
    // The threads, made the first time they are wanted, and more if
    // `THREADS` grew.
    while pool.spawned.load(Ordering::Relaxed) < threads - 1 {
        let n = pool.spawned.fetch_add(1, Ordering::Relaxed);
        if std::thread::Builder::new().name(format!("sw-work-{n}")).spawn(move || worker(pool, n)).is_err() {
            pool.spawned.fetch_sub(1, Ordering::Relaxed);
            break;
        }
    }
    // SAFETY: `work` is only called through `job` while `busy` is above 0
    // (the caller counts itself in), and this function does not return
    // before `busy` is 0 again and the job is taken out of the pool; a
    // worker that sees the job after that finds no piece left and never
    // calls it (`next` is past `count` once `busy` reached 0).
    let job = unsafe { Job::new(count, threads - 1, work) };
    {
        let mut slot = pool.job.lock().unwrap_or_else(|e| e.into_inner());
        slot.0 = Some(job.clone());
        slot.1 = slot.1.wrapping_add(1);
        pool.start.notify_all();
    }
    work_on(&job);
    // Out of it; then wait for any worker still in a piece.
    if job.busy.fetch_sub(1, Ordering::AcqRel) != 1 {
        let mut guard = pool.done.lock().unwrap_or_else(|e| e.into_inner());
        while job.busy.load(Ordering::Acquire) != 0 {
            guard = pool.finished.wait(guard).unwrap_or_else(|e| e.into_inner());
        }
    }
    // A worker that wakes from now on must not enter: `busy` is set to a
    // value it cannot add to without wrapping, and the slot is emptied.
    if job.busy.compare_exchange(0, usize::MAX, Ordering::AcqRel, Ordering::Acquire).is_err() {
        // A worker entered between the wait and here: it finds no piece
        // left (`next` is past `count`) and leaves; wait for it.
        let mut guard = pool.done.lock().unwrap_or_else(|e| e.into_inner());
        while job.busy.compare_exchange(0, usize::MAX, Ordering::AcqRel, Ordering::Acquire).is_err() {
            guard = pool.finished.wait(guard).unwrap_or_else(|e| e.into_inner());
        }
    }
    pool.job.lock().unwrap_or_else(|e| e.into_inner()).0 = None;
    if job.panicked.load(Ordering::Relaxed) {
        panic!("a piece of the tick's work on the workers panicked");
    }
}

/// [`each`] over a slice: `work(i, &mut items[i])` for each item, every
/// item to one thread only.
pub fn each_mut<T: Send>(items: &mut [T], work: impl Fn(usize, &mut T) + Sync) {
    let slots: Vec<Mutex<&mut T>> = items.iter_mut().map(Mutex::new).collect();
    each(slots.len(), &|i| {
        let mut item = slots[i].lock().unwrap_or_else(|e| e.into_inner());
        work(i, &mut item);
    });
}

/// The threads of one [`crew`]: the runs not done yet, and what the runs at
/// work have given to be shared.
struct Crew {
    state: Mutex<(usize, Vec<Arc<Job>>)>,
    changed: Condvar,
}

thread_local! {
    /// The crew this thread works in.
    static CREW: Cell<*const Crew> = const { Cell::new(std::ptr::null()) };
}

impl Crew {
    fn state(&self) -> std::sync::MutexGuard<'_, (usize, Vec<Arc<Job>>)> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Works on what the runs share out until every run is done.
    fn help(&self) {
        let mut state = self.state();
        loop {
            let job = state.1.iter().find(|job| job.next.load(Ordering::Relaxed) < job.count).cloned();
            if let Some(job) = job {
                // Counted in and out under the lock, as `share` looks.
                job.busy.fetch_add(1, Ordering::AcqRel);
                drop(state);
                work_on(&job);
                state = self.state();
                job.busy.fetch_sub(1, Ordering::AcqRel);
                self.changed.notify_all();
            } else if state.0 == 0 {
                return;
            } else {
                state = self.changed.wait(state).unwrap_or_else(|e| e.into_inner());
            }
        }
    }
}

/// Runs `run(i)` for each `i` in `0..count` on up to `threads` threads,
/// begun in their order; returns when all are done. A thread that finds none
/// left helps those at work with what they [`share`]. Each calls `leave`
/// at its end.
pub fn crew(threads: usize, count: usize, run: &(dyn Fn(usize) + Sync), leave: &(dyn Fn() + Sync)) {
    /// A run done, also when it panicked.
    struct Done<'a>(&'a Crew);
    impl Drop for Done<'_> {
        fn drop(&mut self) {
            self.0.state().0 -= 1;
            self.0.changed.notify_all();
        }
    }
    struct Member(*const Crew);
    impl Drop for Member {
        fn drop(&mut self) {
            CREW.with(|c| c.set(self.0));
        }
    }
    let crew = Crew { state: Mutex::new((count, Vec::new())), changed: Condvar::new() };
    let next = AtomicUsize::new(0);
    each_on(threads, threads, &|_| {
        let _member = Member(CREW.with(|c| c.replace(&crew)));
        loop {
            let i = next.fetch_add(1, Ordering::SeqCst);
            if i >= count {
                break;
            }
            let _done = Done(&crew);
            run(i);
        }
        crew.help();
        leave();
    });
}

/// Whether this thread works in a [`crew`], whose threads may help it.
pub fn crewed() -> bool {
    !CREW.with(Cell::get).is_null()
}

/// Runs `work(i)` for each `i` in `0..count`, begun in their order, with
/// the threads of the [`crew`] that have nothing else to do; returns when
/// all are done. Outside a crew, on this thread.
pub fn share(count: usize, work: &(dyn Fn(usize) + Sync)) {
    let crew = CREW.with(Cell::get);
    if crew.is_null() || count < 2 {
        (0..count).for_each(work);
        return;
    }
    // SAFETY: a thread's crew outlives its work in it ([`crew`]).
    let crew = unsafe { &*crew };
    // SAFETY: helpers take it from the crew's list under its lock; it is
    // taken off the list, and nobody is in it any more, before this returns.
    let job = unsafe { Job::new(count, usize::MAX, work) };
    crew.state().1.push(job.clone());
    crew.changed.notify_all();
    work_on(&job);
    let mut state = crew.state();
    state.1.retain(|other| !Arc::ptr_eq(other, &job));
    while job.busy.load(Ordering::Acquire) != 1 {
        state = crew.changed.wait(state).unwrap_or_else(|e| e.into_inner());
    }
    drop(state);
    if job.panicked.load(Ordering::Relaxed) {
        panic!("a piece of a run's shared work panicked");
    }
}

/// [`share`] over a slice: `work(i, &mut items[i])` for each item.
pub fn share_mut<T: Send>(items: &mut [T], work: impl Fn(usize, &mut T) + Sync) {
    let slots: Vec<Mutex<&mut T>> = items.iter_mut().map(Mutex::new).collect();
    share(slots.len(), &|i| {
        let mut item = slots[i].lock().unwrap_or_else(|e| e.into_inner());
        work(i, &mut item);
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every piece is done once, whatever the threads, and a sum taken in
    /// order afterwards is the same bits as one thread's.
    #[test]
    fn every_piece_once_and_the_same_sum() {
        let values: Vec<f64> = (0..1000).map(|i| (i as f64 * 0.37).sin() * 1e3 + 1e-7 * i as f64).collect();
        let serial: f64 = values.iter().map(|v| v * v * 1.0001).fold(0.0, |a, b| a + b);
        for threads in [1, 2, 3, 8] {
            THREADS.store(threads, Ordering::Relaxed);
            for _ in 0..20 {
                let mut out = vec![(0.0f64, 0u32); values.len()];
                each_mut(&mut out, |i, o| {
                    o.0 = values[i] * values[i] * 1.0001;
                    o.1 += 1;
                });
                assert!(out.iter().all(|o| o.1 == 1));
                let sum: f64 = out.iter().map(|o| o.0).fold(0.0, |a, b| a + b);
                assert_eq!(sum.to_bits(), serial.to_bits());
            }
        }
        THREADS.store(0, Ordering::Relaxed);
    }

    /// A piece's panic is taken as the caller's would be, on whichever
    /// thread it is.
    #[test]
    fn a_piece_is_caught_as_its_caller_is() {
        use crate::caught::{catch, here};
        let all = |caught: bool| {
            let seen = AtomicUsize::new(0);
            let look = |_: usize| {
                assert_eq!(here(), caught);
                std::thread::sleep(std::time::Duration::from_micros(100));
                seen.fetch_add(1, Ordering::Relaxed);
            };
            each_on(4, 40, &look);
            crew(4, 3, &|_| share(20, &look), &|| {});
            assert_eq!(seen.load(Ordering::Relaxed), 100);
            assert_eq!(here(), caught);
        };
        all(false);
        catch(|| all(true)).unwrap();
        all(false);
        // Passed on to the caller once all are done.
        let done = AtomicUsize::new(0);
        assert!(catch(|| each_on(4, 40, &|i| {
            assert!(i != 7, "one piece");
            done.fetch_add(1, Ordering::Relaxed);
        }))
        .is_err());
        assert_eq!(done.load(Ordering::Relaxed), 39);
    }

    /// Every run and every piece shared out in one is done once, whoever
    /// does it, and all are done when [`crew`] returns.
    #[test]
    fn a_crew_does_every_run_and_every_shared_piece_once() {
        for threads in [1, 2, 4, 6] {
            for round in 0..200usize {
                let runs = round % 7;
                let done: Vec<Vec<AtomicUsize>> = (0..runs).map(|r| (0..(r * 5) % 11).map(|_| AtomicUsize::new(0)).collect()).collect();
                crew(threads, runs, &|r| {
                    assert!(crewed());
                    share(done[r].len(), &|i| {
                        if (r + i + round) % 5 == 0 {
                            std::thread::sleep(std::time::Duration::from_micros(50));
                        }
                        done[r][i].fetch_add(1, Ordering::SeqCst);
                    });
                    assert!(done[r].iter().all(|n| n.load(Ordering::SeqCst) == 1));
                }, &|| {});
                assert!(!crewed());
                assert!(done.iter().flatten().all(|n| n.load(Ordering::SeqCst) == 1));
            }
        }
    }
}
