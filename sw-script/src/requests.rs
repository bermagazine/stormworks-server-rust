//! `async.httpGet(port, request)` of a script block (v1.15.33 0x14024DA80,
//! 0x14024CB60, 0x14024CD20): a GET to `127.0.0.1` on a port, whose answer
//! the script gets by `httpReply(port, request, reply)`.
//!
//! * It takes exactly two arguments: a port of 1 to 65535 and a request of
//!   1 to 4000 characters, none below a space nor 127. Anything else is
//!   passed over without an error.
//! * After every `onTick`, of a stopped script too, one waiting request is
//!   set off while fewer than 4 are under way; those answered are handed to
//!   `httpReply`, in their order. An error there stops the script.
//!
//! The requests themselves are the server's to make ([`serve`]): without
//! it nothing is asked.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex, OnceLock};

use crate::room::{Held, Room};

/// Requests of one script under way at most.
pub const MOST_UNDER_WAY: usize = 4;
/// The longest request.
pub const LONGEST: usize = 4000;
/// How much one script may have waiting, in bytes. Not the original's,
/// which has no bound: a script that asks faster than one a tick would fill
/// the server's memory. What is dropped would have waited for over a minute.
const MOST_WAITING: usize = 16 << 20;

/// Where the answer to a request is put.
pub type Reply = Arc<OnceLock<Vec<u8>>>;
/// Makes a request: a port of 127.0.0.1, what is asked, and the place for
/// the answer. It does not wait for it.
pub type Maker = fn(u16, &[u8], Reply);

static MAKER: OnceLock<Maker> = OnceLock::new();

/// Has the scripts' requests made by `maker`, from now on and for good.
pub fn serve(maker: Maker) {
    let _ = MAKER.set(maker);
}

/// What a script asked for and was not set off yet: written by its
/// `async.httpGet`. It counts as memory of its vehicle's scripts.
pub(crate) struct Asked(Mutex<Waiting>);

struct Waiting {
    requests: VecDeque<(u16, Vec<u8>)>,
    held: Held,
}

/// What a request that waits takes, its place among them included.
fn size(request: &[u8]) -> usize {
    request.len() + std::mem::size_of::<(u16, Vec<u8>)>()
}

impl Asked {
    pub(crate) fn new(room: Arc<Room>) -> Asked {
        Asked(Mutex::new(Waiting { requests: VecDeque::new(), held: Held::none(room) }))
    }

    /// Takes a request, if it is one and somebody makes them.
    pub(crate) fn ask(&self, port: u32, request: &[u8]) {
        if MAKER.get().is_none() {
            return;
        }
        let request = &request[..request.iter().position(|b| *b == 0).unwrap_or(request.len())];
        let sound = (1..=LONGEST).contains(&request.len()) && request.iter().all(|b| *b >= 0x20 && *b != 127);
        if let (Ok(port @ 1..), true) = (u16::try_from(port), sound) {
            let mut waiting = self.0.lock().unwrap_or_else(|e| e.into_inner());
            let more = size(request);
            if waiting.held.bytes() < MOST_WAITING && waiting.held.fits(more) {
                let held = waiting.held.bytes() + more;
                waiting.held.hold(held);
                waiting.requests.push_back((port, request.to_vec()));
            }
        }
    }

    pub(crate) fn take(&self) -> Option<(u16, Vec<u8>)> {
        let mut waiting = self.0.lock().unwrap_or_else(|e| e.into_inner());
        let next = waiting.requests.pop_front()?;
        let held = waiting.held.bytes() - size(&next.1);
        waiting.held.hold(held);
        Some(next)
    }
}

/// A script's requests under way.
#[derive(Default)]
pub(crate) struct UnderWay(Vec<(u16, Vec<u8>, Reply)>);

impl UnderWay {
    #[cfg(test)]
    pub(crate) fn len(&self) -> usize {
        self.0.len()
    }

    /// Sets one more off when there is room.
    pub(crate) fn start(&mut self, asked: &Asked) {
        let Some(maker) = MAKER.get().filter(|_| self.0.len() < MOST_UNDER_WAY) else { return };
        if let Some((port, request)) = asked.take() {
            let reply = Reply::default();
            self.0.push((port, request.clone(), reply.clone()));
            // In the vehicles' and their microprocessors' order.
            crate::turn::after(move || maker(port, &request, reply));
        }
    }

    /// The first that is answered, taken out.
    pub(crate) fn answered(&mut self) -> Option<(u16, Vec<u8>, Vec<u8>)> {
        let at = self.0.iter().position(|(_, _, reply)| reply.get().is_some())?;
        let (port, request, reply) = self.0.remove(at);
        Some((port, request, reply.get().cloned().unwrap_or_default()))
    }
}
