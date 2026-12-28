//! Panics that are taken as an error.
//!
//! A panic anywhere is a fault of this server, and it ends the process
//! ([`end_with_any_other`]): a thread that is gone without a word would be
//! worse. What is excepted runs in [`catch`]: the reading of what players
//! send, where one vehicle nobody thought of must not take everybody's
//! world down.

#[cfg(panic = "abort")]
compile_error!("a panic in the reading of a player's vehicle is caught: build with panic = \"unwind\"");

use std::cell::Cell;
use std::panic::{catch_unwind, AssertUnwindSafe};

thread_local! {
    static CAUGHT: Cell<bool> = const { Cell::new(false) };
}

/// Runs `work`; an error when it panics.
pub fn catch<R>(work: impl FnOnce() -> R) -> std::thread::Result<R> {
    catch_for(true, work)
}

/// Runs a piece of the work of a thread of which [`here`] said `caught`: a
/// panic in it ends the process at once if one there would, and otherwise
/// (and in the tests) is an error to be passed on to that thread.
pub fn catch_for<R>(caught: bool, work: impl FnOnce() -> R) -> std::thread::Result<R> {
    let before = CAUGHT.replace(caught);
    let done = catch_unwind(AssertUnwindSafe(work));
    CAUGHT.set(before);
    done
}

/// Whether a panic on this thread is taken as an error now. A helper thread
/// that passes its panics on to its caller is told it ([`helper`]).
pub fn here() -> bool {
    CAUGHT.get()
}

/// This thread helps one of which [`here`] said `caught`.
pub fn helper(caught: bool) {
    CAUGHT.set(caught);
}

/// From now on a panic outside [`catch`] ends the process, once it is told.
pub fn end_with_any_other() {
    let tell = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |panic| {
        tell(panic);
        if !here() {
            std::process::abort();
        }
    }));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_panic_is_caught_where_it_is_asked_for() {
        assert!(!here());
        let inner = catch(|| {
            assert!(here());
            assert!(catch(|| panic!("inside")).is_err());
            // Helpers of a reader pass theirs on.
            let helped = crate::par::map(4, || (0..4).collect(), |i| (i, here()));
            assert!(helped.iter().all(|(_, caught)| *caught));
            here()
        });
        assert!(inner.unwrap() && !here());
    }
}
