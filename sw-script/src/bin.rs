//! Where what a vehicle's scripts held goes: closing a state of Lua's frees
//! each thing in it by itself, 100 ms for the 128 MB one script may have,
//! which would hold up the tick that takes a vehicle out of the world. So
//! that is done on a thread of its own, one after the other. It counts as
//! held until it is gone.

use std::sync::mpsc::{channel, Sender};
use std::sync::LazyLock;

use crate::room::Held;

/// States with less than this are let go where they are.
const LITTLE: usize = 256 << 10;

type Thing = Box<dyn Send>;

/// The way there; none when there is no thread for it.
static BIN: LazyLock<Option<Sender<Thing>>> = LazyLock::new(|| {
    let (to, things) = channel::<Thing>();
    let work = move || things.into_iter().for_each(drop);
    std::thread::Builder::new().name("scripts-bin".to_owned()).spawn(work).ok().map(|_| to)
});

/// Lets go of it, not here and now.
pub fn drop_later(thing: impl Send + 'static) {
    if let Some(bin) = &*BIN {
        // (One that cannot be sent comes back, and goes here.)
        let _ = bin.send(Box::new(thing));
    }
}

/// A script's state and what it held.
pub(crate) fn close(state: impl Send + 'static, held: Held) {
    if held.bytes() >= LITTLE {
        drop_later((state, held));
    }
}

/// Waits until all that was let go is gone.
#[cfg(test)]
pub(crate) fn emptied() {
    let (gone, told) = channel::<()>();
    drop_later(gone);
    let _ = told.recv();
}
