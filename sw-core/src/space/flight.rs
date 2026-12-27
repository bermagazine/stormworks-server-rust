//! The world's step on a thread of its own while the tick goes on, as the
//! original's (`c_scene::update_thread_task`, run function `sub_1404ED200`:
//! started at the end of the scene tick `sub_1405BF0C0`, waited for at its
//! next start; `physics_overview.md` 1.4).
//!
//! A [`Flight`] is the one step a space may have in the air: Bullet's
//! `stepSimulation` and then where it left the bodies put into the shadow
//! bodies (`sub_1400F44D0`). Everything the step touches - Bullet's world
//! and the shadow bodies - is held behind a [`Held`], whose `Deref` and
//! `DerefMut` wait for the step to land first. So whatever the tick does in
//! the meantime, it never sees a half-made step: what does not touch the
//! space runs beside the step, and the first thing that does waits for it
//! and then finds the space exactly as a step on the tick's own thread
//! would have left it.

use std::cell::UnsafeCell;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// What the step thread is handed: the step and the putting back, as one
/// closure over the space's parts (raw pointers: see [`Held`]).
type Job = Box<dyn FnOnce() -> Duration + Send>;

/// The thread a space's steps are made on, and whether one is in the air.
#[derive(Default)]
pub(crate) struct Flight {
    running: AtomicBool,
    thread: Mutex<Option<StepThread>>,
    /// How long the last step that landed took on its thread, ns.
    last: AtomicU64,
}

struct StepThread {
    go: Sender<Job>,
    done: Receiver<Duration>,
    handle: Option<std::thread::JoinHandle<()>>,
}

impl Flight {
    pub(crate) fn new() -> Arc<Flight> {
        Arc::new(Flight::default())
    }

    /// Whether a step is in the air.
    pub(crate) fn running(&self) -> bool {
        self.running.load(Ordering::Acquire)
    }

    /// Waits for the step in the air, if there is one, to land.
    pub(crate) fn wait(&self) {
        if !self.running() {
            return;
        }
        let thread = self.thread.lock().unwrap_or_else(|e| e.into_inner());
        let took = thread.as_ref().expect("a step in the air has its thread").done.recv().expect("the step thread ended");
        self.last.store(took.as_nanos() as u64, Ordering::Relaxed);
        self.running.store(false, Ordering::Release);
    }

    /// How long the last step that landed took on its thread.
    pub(crate) fn last(&self) -> Duration {
        Duration::from_nanos(self.last.load(Ordering::Relaxed))
    }

    /// Hands `job` to the step thread.
    ///
    /// # Safety
    /// Whatever `job` touches must be reached by the tick's thread only
    /// through a [`Held`] of this flight (which waits) until it lands.
    pub(crate) unsafe fn launch(&self, job: Job) {
        self.wait();
        let mut thread = self.thread.lock().unwrap_or_else(|e| e.into_inner());
        let thread = thread.get_or_insert_with(|| {
            let (go, work) = channel::<Job>();
            let (tell, done) = channel();
            let handle = std::thread::Builder::new()
                .name("sw-physics-step".into())
                .spawn(move || {
                    while let Ok(job) = work.recv() {
                        if tell.send(job()).is_err() {
                            break;
                        }
                    }
                })
                .expect("the physics step thread");
            StepThread { go, done, handle: Some(handle) }
        });
        thread.go.send(job).expect("the step thread ended");
        self.running.store(true, Ordering::Release);
    }
}

impl Drop for Flight {
    fn drop(&mut self) {
        self.wait();
        if let Some(mut thread) = self.thread.get_mut().unwrap_or_else(|e| e.into_inner()).take() {
            let handle = thread.handle.take();
            drop(thread);
            if let Some(handle) = handle {
                let _ = handle.join();
            }
        }
    }
}

/// A part of the space a step in the air works on: reached only after the
/// step landed.
pub(crate) struct Held<T> {
    value: UnsafeCell<T>,
    flight: Arc<Flight>,
}

// SAFETY: the value is only reached through `Deref` / `DerefMut`, which
// wait for the step thread to be done with it; `T` is moved between
// threads as a whole.
unsafe impl<T: Send> Send for Held<T> {}

impl<T> Held<T> {
    pub(crate) fn new(value: T, flight: Arc<Flight>) -> Held<T> {
        Held { value: UnsafeCell::new(value), flight }
    }

    /// The value for a step to work on from its thread.
    pub(crate) fn as_ptr(&self) -> *mut T {
        self.value.get()
    }

    pub(crate) fn flight(&self) -> &Arc<Flight> {
        &self.flight
    }
}

impl<T> std::ops::Deref for Held<T> {
    type Target = T;
    fn deref(&self) -> &T {
        self.flight.wait();
        // SAFETY: no step is in the air (waited for); one is launched only
        // by the tick's thread, which is here.
        unsafe { &*self.value.get() }
    }
}

impl<T> std::ops::DerefMut for Held<T> {
    fn deref_mut(&mut self) -> &mut T {
        self.flight.wait();
        self.value.get_mut()
    }
}

impl<T> Drop for Held<T> {
    fn drop(&mut self) {
        self.flight.wait();
    }
}

/// A pointer handed to the step thread ([`Flight::launch`]).
pub(crate) struct Sent<T>(pub(crate) *mut T);
// SAFETY: see `Flight::launch`.
unsafe impl<T> Send for Sent<T> {}
