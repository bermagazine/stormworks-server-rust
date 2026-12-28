//! The ground of tiles read and made ahead, on a thread of its own
//! (`reference/notes/perf_plan.md` 7): the tile's files read
//! (`ground::tile_ground`) and its meshes made - rapier's trees and
//! Bullet's `btBvhTriangleMeshShape`s ([`GroundMade`]) - before a vehicle
//! wants the tile, so that the tick it first does only puts them into the
//! space ([`Physics::want_ground`](super::Physics)), at the same moment and
//! in the same order as when they are made there.
//!
//! Asked for (`ask`) when a player comes near a tile - the original's
//! streamer loads the five by five tiles around each player and each
//! no-sleep vehicle, and their collision with them (`tile_streamer.md`
//! 2.2: `thread_task_load_file_to_simulating` reads the tile's files on a
//! thread, `sub_1404797B0` makes its ground meshes when it activates it) -
//! and, first in line, when a vehicle is spawned or loaded there or comes
//! near its edge. What a tick wants that is not made yet: made there, as
//! before, or, when this thread is making it now, waited for.
//!
//! Made ground is let go (on this thread) when its tile is ([`Ahead::forget`]),
//! and beyond [`KEPT`] tiles made and not taken, the oldest first.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use sw_core::ground::{self, MeshKey};
use sw_core::space::GroundMade;

/// At most this many tiles made and not taken are kept: a few players'
/// surroundings (most tiles are open sea, which has no ground of its own).
pub(super) const KEPT: usize = 48;

/// How the ground is made for the space it goes into.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Way {
    /// For a space Bullet steps (else rapier's alone).
    pub bullet: bool,
    /// Bullet's one object of each file in world coordinates
    /// (`SW_GROUND_PER_FILE`, for comparisons only).
    pub per_file: bool,
}

/// A tile's ground made: what the tick puts into the space.
pub(super) struct Made {
    pub way: Way,
    /// The tile's file it was read from.
    pub name: String,
    pub ground: Result<Ground, String>,
    /// How long the reading and the making took.
    pub took: Duration,
}

pub(super) struct Ground {
    /// Its objects, in the order they go in.
    pub objects: Vec<GroundMade>,
    /// The meshes that could not be read.
    pub unread: Vec<String>,
    /// What hangs on doors and moves with them, each a piece of its own.
    pub pieces: Vec<(MeshKey, GroundMade)>,
    pub missing: Vec<String>,
}

/// Reads the ground of tile `(x, y)` from its file `name` and makes it for
/// the space `way` says, on any thread: what `want_ground` puts in.
pub(super) fn make(rom: &Path, name: &str, x: i32, y: i32, way: Way) -> Made {
    let started = Instant::now();
    // The tile's file read once for both kinds of mesh.
    let read = {
        let _z = sw_core::prof::zone(sw_core::prof::Zone::GroundRead);
        ground::tile_ground(rom, name, x, y)
    };
    let _z = sw_core::prof::zone(sw_core::prof::Zone::GroundMake);
    let ground = read.map(|((meshes, unread), (pieces, missing))| {
        // Under Bullet each sub-mesh an object of its own, its triangles in
        // the mesh's frame and the object at it, as the original's (the
        // wheels hold on to points in it); rapier keeps the tile's meshes of
        // one friction as one. All are taken as they come, the meshes at
        // friction 0.5, the objects 0.8 (`ground::MESH_FRICTION`).
        let objects: Vec<GroundMade> = if way.bullet {
            // Diagnostics: `SW_GROUND_PER_FILE=1` makes one object of each
            // file in world coordinates, as before 923db6f (for
            // comparisons only).
            if way.per_file {
                meshes.iter().map(|m| GroundMade::object(&m.corners, Some((m.origin, m.axes)), false, m.friction, true)).collect()
            } else {
                meshes.iter().map(|m| GroundMade::meshes(&m.corners, &m.sub_meshes, (m.origin, m.axes), m.friction, true)).collect()
            }
        } else {
            [ground::MESH_FRICTION, ground::OBJECT_FRICTION]
                .into_iter()
                .map(|friction| {
                    let corners: Vec<[f64; 3]> = meshes.iter().filter(|m| m.friction == friction).flat_map(|m| m.corners.iter().copied()).collect();
                    GroundMade::object(&corners, None, false, friction, false)
                })
                .collect()
        };
        let pieces = pieces.iter().map(|(key, corners)| (*key, GroundMade::piece(corners, key.friction(), way.bullet))).collect();
        Ground { objects, unread, pieces, missing }
    });
    Made { way, name: name.to_owned(), ground, took: started.elapsed() }
}

struct Job {
    at: (i32, i32),
    name: String,
    way: Way,
}

#[derive(Default)]
struct State {
    /// The tiles to make, the first first.
    queue: VecDeque<Job>,
    /// The tile being made now.
    making: Option<(i32, i32)>,
    /// Made and not taken, the oldest first.
    made: Vec<((i32, i32), Made)>,
    /// Made ground let go, to be freed on the thread.
    trash: Vec<Made>,
    stop: bool,
    /// For tests: nothing more is made while this is set.
    #[cfg(test)]
    held: bool,
}

#[derive(Default)]
struct Shared {
    state: Mutex<State>,
    changed: Condvar,
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
    }
}

/// The ground's thread and what it has made.
pub(super) struct Ahead {
    rom: PathBuf,
    shared: Arc<Shared>,
    /// Whether the thread runs (it is started at the first ask).
    running: bool,
}

impl std::fmt::Debug for Ahead {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = self.shared.lock();
        write!(f, "Ahead({} queued, {} made)", s.queue.len(), s.made.len())
    }
}

impl Ahead {
    pub(super) fn new(rom: PathBuf) -> Ahead {
        Ahead { rom, shared: Arc::default(), running: false }
    }

    /// Tile `at` (its file `name`) to be made for `way`, unless it is in line,
    /// being made or made; `first` puts it (or moves it) at the front of the
    /// line: a vehicle is there or nearly.
    pub(super) fn ask(&mut self, at: (i32, i32), name: &str, way: Way, first: bool) {
        if !self.running {
            self.start();
            if !self.running {
                return;
            }
        }
        let mut s = self.shared.lock();
        if s.making == Some(at) || s.made.iter().any(|(t, m)| *t == at && m.way == way) {
            return;
        }
        if let Some(k) = s.queue.iter().position(|j| j.at == at) {
            if first && k > 0 {
                let job = s.queue.remove(k).expect("in line");
                s.queue.push_front(job);
            }
            return;
        }
        let job = Job { at, name: name.to_owned(), way };
        if first {
            s.queue.push_front(job);
        } else {
            s.queue.push_back(job);
        }
        drop(s);
        self.shared.changed.notify_all();
    }

    /// The ground of tile `at` made for `way`: when it is made, taken; when
    /// it is being made, waited for; else none (and it is no longer in
    /// line): the caller makes it.
    pub(super) fn take(&mut self, at: (i32, i32), way: Way) -> Option<Made> {
        let mut s = self.shared.lock();
        if let Some(k) = s.queue.iter().position(|j| j.at == at) {
            s.queue.remove(k);
            return None;
        }
        while s.making == Some(at) {
            s = self.shared.changed.wait(s).unwrap_or_else(std::sync::PoisonError::into_inner);
        }
        let k = s.made.iter().position(|(t, _)| *t == at)?;
        let (_, made) = s.made.remove(k);
        if made.way == way {
            return Some(made);
        }
        s.trash.push(made);
        drop(s);
        self.shared.changed.notify_all();
        None
    }

    /// Whether tile `at` is made and not taken.
    pub(super) fn has(&self, at: (i32, i32)) -> bool {
        self.shared.lock().made.iter().any(|(t, _)| *t == at)
    }

    /// Tile `at` is no longer wanted ahead: out of line, and what was made
    /// of it let go (freed on the thread).
    pub(super) fn forget(&mut self, at: (i32, i32)) {
        let mut s = self.shared.lock();
        s.queue.retain(|j| j.at != at);
        let (gone, kept): (Vec<_>, Vec<_>) = std::mem::take(&mut s.made).into_iter().partition(|(t, _)| *t == at);
        s.made = kept;
        if gone.is_empty() {
            return;
        }
        s.trash.extend(gone.into_iter().map(|(_, m)| m));
        drop(s);
        self.shared.changed.notify_all();
    }

    /// For tests: waits until nothing is in line or being made.
    #[cfg(test)]
    pub(super) fn wait_idle(&self) {
        let mut s = self.shared.lock();
        while !s.queue.is_empty() || s.making.is_some() {
            s = self.shared.changed.wait(s).unwrap_or_else(std::sync::PoisonError::into_inner);
        }
    }

    /// For tests: holds the thread before its next tile, or lets it go on.
    #[cfg(test)]
    pub(super) fn hold(&self, held: bool) {
        self.shared.lock().held = held;
        self.shared.changed.notify_all();
    }

    /// For tests: the tiles made and not taken.
    #[cfg(test)]
    pub(super) fn made(&self) -> Vec<(i32, i32)> {
        self.shared.lock().made.iter().map(|(t, _)| *t).collect()
    }

    fn start(&mut self) {
        let (rom, shared) = (self.rom.clone(), Arc::clone(&self.shared));
        self.running = std::thread::Builder::new().name("ground".into()).spawn(move || work(&rom, &shared)).is_ok();
    }
}

impl Drop for Ahead {
    fn drop(&mut self) {
        self.shared.lock().stop = true;
        self.shared.changed.notify_all();
    }
}

/// The thread: each tile in line made, the first first; what was let go
/// freed.
fn work(rom: &Path, shared: &Shared) {
    let mut s = shared.lock();
    loop {
        if !s.trash.is_empty() {
            let trash = std::mem::take(&mut s.trash);
            drop(s);
            drop(trash);
            s = shared.lock();
            continue;
        }
        if s.stop {
            return;
        }
        #[cfg(test)]
        if s.held {
            s = shared.changed.wait(s).unwrap_or_else(std::sync::PoisonError::into_inner);
            continue;
        }
        let Some(job) = s.queue.pop_front() else {
            s = shared.changed.wait(s).unwrap_or_else(std::sync::PoisonError::into_inner);
            continue;
        };
        s.making = Some(job.at);
        drop(s);
        // A tile that cannot be made here is not made: the tick that wants
        // it makes it, as without this thread.
        let made = sw_core::caught::catch(|| make(rom, &job.name, job.at.0, job.at.1, job.way));
        s = shared.lock();
        s.making = None;
        if let Ok(made) = made {
            s.made.push((job.at, made));
        }
        while s.made.len() > KEPT {
            let (_, old) = s.made.remove(0);
            s.trash.push(old);
        }
        shared.changed.notify_all();
    }
}
