//! A few threads for one vehicle's reading (`perf_plan.md`, 3): its stages
//! that do not need each other side by side, and the work of each body.
//!
//! One budget for the whole process: how many threads may read vehicles at
//! once ([`set_limit`]; none beside the readers by default). A reader counts
//! itself while it reads ([`Reading`]); a helper is started only while the
//! budget has room, and gives its place back as soon as it runs out of work.
//! Helpers run at a lower priority than the tick where the system allows.
//! Only a reader and its helpers take helpers: any other thread - the
//! tick's above all - does its work itself and never waits for one.
//!
//! What is worked out side by side comes back in the order it would have
//! been worked out in on one thread, and the work given here must make the
//! same whichever thread does it (made of what it is given, and of caches
//! that only keep what their sources say): the result is then the same, bit
//! for bit, with any number of threads.

use std::cell::Cell;
use std::sync::atomic::{AtomicUsize, Ordering};

thread_local! {
    /// Whether this thread reads a vehicle ([`reading`]) or helps one that
    /// does: only such a thread takes helpers.
    static READS: Cell<bool> = const { Cell::new(false) };
}

/// How many threads may read vehicles at once, readers and helpers together.
static LIMIT: AtomicUsize = AtomicUsize::new(0);
/// How many do now.
static BUSY: AtomicUsize = AtomicUsize::new(0);

/// Lets up to `threads` threads read vehicles at once, those that read them
/// included (0 or 1: no helpers; everything on the reader's thread).
pub fn set_limit(threads: usize) {
    LIMIT.store(threads, Ordering::Relaxed);
}

/// The limit [`set_limit`] set.
pub fn limit() -> usize {
    LIMIT.load(Ordering::Relaxed)
}

/// A thread reading a vehicle, counted in the budget until dropped
/// (whether there was room or not: a reader is never kept waiting).
#[must_use]
pub struct Reading(bool);

/// This thread reads a vehicle from now until the value is dropped, and
/// may take helpers for it. Not for the tick's thread once it ticks.
pub fn reading() -> Reading {
    BUSY.fetch_add(1, Ordering::AcqRel);
    Reading(READS.with(|r| r.replace(true)))
}

impl Drop for Reading {
    fn drop(&mut self) {
        READS.with(|r| r.set(self.0));
        BUSY.fetch_sub(1, Ordering::AcqRel);
    }
}

/// A helper's place in the budget, given back when dropped.
struct Place(());

impl Drop for Place {
    fn drop(&mut self) {
        BUSY.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Up to `want` places, as many as the budget has room for; none for a
/// thread that does not read ([`reading`]) or help.
fn places(want: usize) -> Vec<Place> {
    if !READS.with(Cell::get) {
        return Vec::new();
    }
    let mut busy = BUSY.load(Ordering::Relaxed);
    loop {
        // The thread asking is counted already.
        let free = LIMIT.load(Ordering::Relaxed).saturating_sub(busy);
        let n = want.min(free);
        if n == 0 {
            return Vec::new();
        }
        match BUSY.compare_exchange_weak(busy, busy + n, Ordering::AcqRel, Ordering::Relaxed) {
            Ok(_) => return (0..n).map(|_| Place(())).collect(),
            Err(now) => busy = now,
        }
    }
}

/// Lowers the calling thread's priority below the tick's, where the system
/// lets a thread do that by itself.
pub fn lower_priority() {
    #[cfg(target_os = "linux")]
    {
        extern "C" {
            fn setpriority(which: i32, who: u32, prio: i32) -> i32;
        }
        // PRIO_PROCESS with 0: on Linux, the calling thread only.
        // SAFETY: a plain system call on the calling thread.
        unsafe {
            setpriority(0, 0, 10);
        }
    }
    #[cfg(windows)]
    {
        #[link(name = "kernel32")]
        extern "system" {
            fn GetCurrentThread() -> isize;
            fn SetThreadPriority(thread: isize, priority: i32) -> i32;
        }
        // THREAD_PRIORITY_BELOW_NORMAL.
        // SAFETY: the pseudo handle of the calling thread.
        unsafe {
            SetThreadPriority(GetCurrentThread(), -1);
        }
    }
}

/// A helper's thread: below the tick, and helped in turn.
fn helping() {
    lower_priority();
    READS.with(|r| r.set(true));
}

/// A thread's panic, carried on in the thread that waited for it.
fn rejoin<T>(panic: Box<dyn std::any::Any + Send>) -> T {
    std::panic::resume_unwind(panic)
}

/// `a` and `b`, `a` on a helper when the budget has room for one, else
/// `a` and then `b` on this thread.
pub fn join<A: Send, B>(a: impl FnOnce() -> A + Send, b: impl FnOnce() -> B) -> (A, B) {
    let Some(place) = places(1).pop() else {
        let a = a();
        return (a, b());
    };
    let caught = crate::caught::here();
    std::thread::scope(|scope| {
        let helper = scope.spawn(move || {
            let _place = place;
            helping();
            crate::caught::helper(caught);
            a()
        });
        let b = b();
        (helper.join().unwrap_or_else(rejoin), b)
    })
}

/// [`join`] when it is `worth` a thread, else `a` and then `b` on this one.
pub fn join_if<A: Send, B>(worth: bool, a: impl FnOnce() -> A + Send, b: impl FnOnce() -> B) -> (A, B) {
    if worth {
        return join(a, b);
    }
    let a = a();
    (a, b())
}

/// `work(state, i)` for each `i` of `0..n`, given back in that order. With
/// room in the budget, helpers take part, each with a state of its own made
/// by `fork`; the items are then taken in `order` (the largest first, say),
/// which holds each of `0..n` once. Without, they are worked out here one
/// after the other, from 0.
pub fn map_with<S: Send, T: Send>(
    state: &mut S,
    n: usize,
    order: impl FnOnce() -> Vec<usize>,
    fork: impl Fn(&S) -> S,
    work: impl Fn(&mut S, usize) -> T + Sync,
) -> Vec<T> {
    let places = if n > 1 { places(n - 1) } else { Vec::new() };
    if places.is_empty() {
        return (0..n).map(|i| work(state, i)).collect();
    }
    spread(state, places, n, order, fork, work)
}

/// [`map_with`] when at least one helper takes part; `None`, with nothing
/// worked out, when the budget has no room for one: for work that is
/// worth doing only side by side.
pub fn map_helped<S: Send, T: Send>(
    state: &mut S,
    n: usize,
    order: impl FnOnce() -> Vec<usize>,
    fork: impl Fn(&S) -> S,
    work: impl Fn(&mut S, usize) -> T + Sync,
) -> Option<Vec<T>> {
    let places = if n > 1 { places(n - 1) } else { Vec::new() };
    if places.is_empty() {
        return None;
    }
    Some(spread(state, places, n, order, fork, work))
}

fn spread<S: Send, T: Send>(
    state: &mut S,
    places: Vec<Place>,
    n: usize,
    order: impl FnOnce() -> Vec<usize>,
    fork: impl Fn(&S) -> S,
    work: impl Fn(&mut S, usize) -> T + Sync,
) -> Vec<T> {
    let order = order();
    debug_assert_eq!(order.len(), n);
    let next = AtomicUsize::new(0);
    let take = |state: &mut S| {
        let mut done = Vec::new();
        while let Some(&i) = order.get(next.fetch_add(1, Ordering::Relaxed)) {
            done.push((i, work(state, i)));
        }
        done
    };
    let caught = crate::caught::here();
    let mut done: Vec<(usize, T)> = std::thread::scope(|scope| {
        let helpers: Vec<_> = places
            .into_iter()
            .map(|place| {
                let mut own = fork(state);
                let take = &take;
                scope.spawn(move || {
                    helping();
                    crate::caught::helper(caught);
                    let done = take(&mut own);
                    // Out of work: its place goes back at once.
                    drop(place);
                    done
                })
            })
            .collect();
        let mut done = take(state);
        for helper in helpers {
            done.extend(helper.join().unwrap_or_else(rejoin));
        }
        done
    });
    done.sort_unstable_by_key(|(i, _)| *i);
    done.into_iter().map(|(_, t)| t).collect()
}

/// [`map_with`] without a state.
pub fn map<T: Send>(n: usize, order: impl FnOnce() -> Vec<usize>, work: impl Fn(usize) -> T + Sync) -> Vec<T> {
    map_with(&mut (), n, order, |_| (), |_, i| work(i))
}

/// `0..n` the largest first by `size`, equal sizes in their order.
pub fn largest_first(n: usize, size: impl Fn(usize) -> usize) -> Vec<usize> {
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(size(i)));
    order
}

#[cfg(test)]
mod tests {
    use super::*;

    // The budget is the process's: one test changes it.
    #[test]
    fn side_by_side_as_one_after_the_other() {
        let square = |i: usize| (i * i) as u64;
        set_limit(1);
        let alone = map(50, || largest_first(50, |i| i % 7), square);
        set_limit(4);
        let together = map(50, || largest_first(50, |i| i % 7), square);
        assert_eq!(alone, together);
        // A thread that reads takes helpers; one that does not, none.
        assert!(places(1).is_empty());
        let _reading = reading();
        let together = map(50, || largest_first(50, |i| i % 7), square);
        assert_eq!(alone, together);
        assert_eq!(alone, (0..50).map(square).collect::<Vec<_>>());
        // Each helper with its own state, the caller with the one given.
        let mut calls = 0usize;
        let seen = map_with(&mut calls, 20, || (0..20).rev().collect(), |_| 0, |c, i| {
            *c += 1;
            i
        });
        assert_eq!(seen, (0..20).collect::<Vec<_>>());
        // (The helpers may have taken every item before this thread did.)
        assert!(calls <= 20);
        let (a, b) = join(|| 1, || 2);
        assert_eq!((a, b), (1, 2));
        // Nested, within the budget.
        let nested = map(4, || vec![0, 1, 2, 3], |i| map(5, || (0..5).collect(), |j| i * 10 + j));
        assert_eq!(nested[3], vec![30, 31, 32, 33, 34]);
        // A panic on a helper goes on in the caller.
        let caught = std::panic::catch_unwind(|| map(8, || (0..8).collect(), |i| if i == 5 { panic!("five") } else { i }));
        assert!(caught.is_err());
        // (Other tests of this process may read vehicles meanwhile: the
        // budget is left as it was, nothing on top.)
        set_limit(0);
    }
}
