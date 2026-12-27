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

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Condvar, Mutex, OnceLock};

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
    next: AtomicUsize,
    busy: AtomicUsize,
    panicked: std::sync::atomic::AtomicBool,
}

struct Pool {
    /// The job being run, and a number that changes with each new one.
    job: Mutex<(Option<std::sync::Arc<Job>>, u64)>,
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
        if std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| (job.work)(i))).is_err() {
            job.panicked.store(true, Ordering::Relaxed);
        }
    }
}

fn worker(pool: &'static Pool) {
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
        let Some(job) = job else { continue };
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
/// this panic once all are done.
pub fn each(count: usize, work: &(dyn Fn(usize) + Sync)) {
    let threads = threads().min(count);
    if threads <= 1 {
        (0..count).for_each(work);
        return;
    }
    let pool = pool();
    // The threads, made the first time they are wanted, and more if
    // `THREADS` grew.
    while pool.spawned.load(Ordering::Relaxed) < threads - 1 {
        let n = pool.spawned.fetch_add(1, Ordering::Relaxed);
        if std::thread::Builder::new().name(format!("sw-work-{n}")).spawn(move || worker(pool)).is_err() {
            pool.spawned.fetch_sub(1, Ordering::Relaxed);
            break;
        }
    }
    // SAFETY: `work` is only called through `job` while `busy` is above 0
    // (the caller counts itself in), and this function does not return
    // before `busy` is 0 again and the job is taken out of the pool; a
    // worker that sees the job after that finds no piece left and never
    // calls it (`next` is past `count` once `busy` reached 0).
    let work: &'static (dyn Fn(usize) + Sync) = unsafe { std::mem::transmute::<&(dyn Fn(usize) + Sync), &'static (dyn Fn(usize) + Sync)>(work) };
    let job = std::sync::Arc::new(Job { work, count, next: AtomicUsize::new(0), busy: AtomicUsize::new(1), panicked: std::sync::atomic::AtomicBool::new(false) });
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
}
