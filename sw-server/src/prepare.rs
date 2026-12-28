//! Getting a vehicle from a workbench ready to spawn, away from the tick.
//!
//! Reading a vehicle a player spawns takes time in proportion to its size:
//! unpacking it, turning its binary form into text ([`sw_core::binary`]),
//! reading that ([`Definition::parse`]: its components, its logic, the
//! layout of its state, its weight, what its hull encloses, its joints) and
//! packing the text for the clients. For a large ship that is seconds, and
//! none of it needs the world. So it is done on threads of its own
//! ([`Preparer`]); the tick only hands the request over and, some ticks
//! later, takes the finished definition in: the vehicle is given its id,
//! put into the physics and announced then, as it was before.
//!
//! * There are few threads (two), each with its own copy of the game's
//!   component definitions ([`Catalog`], which caches what it has read):
//!   nothing slows the tick.
//! * The mods' parts that come with vehicles are shared
//!   ([`sw_core::brought`]): they are read here, and put in in the order of
//!   the requests ([`Turns`]), whichever thread each is on.
//! * A player's requests all go to the same thread and come back in the
//!   order they were made.
//! * A player who leaves has what he asked for and was not begun dropped
//!   ([`Preparer::cancel`]); what was begun is finished and thrown away.
//! * When the preparer goes, its threads are told to stop and waited for:
//!   none is left behind.

use std::collections::BTreeMap;
use sw_core::hash::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Condvar, Mutex, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use sw_core::definition::Catalog;

use crate::session::PeerId;
use crate::vehicle::{Definition, Stages};

/// The most a game client sends of a vehicle from a workbench, unpacked.
pub const CLIENT_VEHICLE_LIMIT: usize = 15 << 20;

/// A vehicle read and ready to be put into the world: the vehicles the
/// original's spawn cuts its document into ([`Definition::cut`]), in
/// their order.
#[derive(Debug)]
pub struct Ready {
    pub definitions: Vec<Definition>,
    /// The components whose settings the translation passed over, by
    /// kind: (how many, bytes).
    pub passed_over: BTreeMap<String, (usize, usize)>,
    /// What the server's log is told besides.
    pub notes: Vec<String>,
}

/// The mods' parts that came with a vehicle, packed as the vehicle (the
/// request's second blob), whose it is and the request's number.
#[derive(Debug, Clone, Default)]
pub struct Came {
    pub packs: Vec<u8>,
    pub by: u64,
    pub order: u64,
}

/// Reads a vehicle as a client sends it from a workbench (packed, in its
/// binary form). Needs nothing of the world; writes down in `stages` how
/// long each step took. An error is what the player is told.
pub fn prepare(packed: &[u8], catalog: Option<&mut Catalog>, stages: &mut Stages) -> Result<Ready, String> {
    crate::vehicle::read_threads();
    let data = stages.time("unpacking", || sw_proto::pack::unpack(packed)).ok_or("the vehicle does not unpack")?;
    let catalog = catalog.ok_or("this server does not have the game's component definitions")?;
    // For the tests: a vehicle's file, as text.
    #[cfg(test)]
    if data.starts_with(b"<?xml") {
        let definitions = Definition::cut_timed(&String::from_utf8_lossy(&data), Some(catalog), stages)?;
        return Ok(Ready { definitions, passed_over: BTreeMap::new(), notes: Vec::new() });
    }
    // A client sends at most 15 MB of a vehicle and cuts a longer one off
    // there (seen with a vehicle of 65 738 components): what cannot be
    // read then is not misread, it is missing.
    let translation = stages
        .time("transcoding", || sw_core::binary::to_xml_of(&data, catalog))
        .map_err(|reason| {
            if data.len() == CLIENT_VEHICLE_LIMIT {
                "it is too large: the game sends at most 15 MB of a vehicle, and this one is cut off there".to_owned()
            } else {
                reason
            }
        })?;
    drop(data);
    let definitions = Definition::cut_timed(&translation.xml, Some(catalog), stages)?;
    Ok(Ready { definitions, passed_over: translation.passed_over, notes: Vec::new() })
}

/// [`prepare`] with the mods' parts that came with the vehicle, and with a
/// panic in it taken as an error: one bad vehicle does not take the server
/// down with it ([`sw_core::caught`]). `turn` is called once the parts are
/// read, and returns when those of all earlier requests are in; `passed`
/// when these are.
pub fn prepare_safely(packed: &[u8], came: &Came, mut catalog: Option<&mut Catalog>, stages: &mut Stages, turn: impl FnOnce(), passed: impl FnOnce()) -> Result<Ready, String> {
    let parts = catalog.as_deref_mut().filter(|_| !came.packs.is_empty()).and_then(|catalog| {
        let read = || sw_proto::pack::unpack(&came.packs).map(|packs| catalog.unpack(came.order, &packs));
        sw_core::caught::catch(read).ok().flatten()
    });
    turn();
    let full = catalog.as_deref().zip(parts).map_or(Vec::new(), |(catalog, parts)| catalog.brought().bring(came.order, came.by, parts));
    passed();
    if let Some(catalog) = catalog.as_deref_mut() {
        catalog.see(came.order);
    }
    let read = sw_core::caught::catch(|| prepare(packed, catalog.as_deref_mut(), stages));
    let mut read = read.unwrap_or_else(|_| Err("the server failed reading it".to_owned()));
    match &mut read {
        Ok(ready) => {
            if let Some(catalog) = catalog {
                let packs: Vec<_> = ready.definitions.iter().flat_map(|d| &d.packs).cloned().collect();
                ready.notes = catalog.brought().keep(&packs);
            }
            if !full.is_empty() {
                ready.notes.push(format!("there was no room for {} of the mods' parts that came with a vehicle ({:?} ..)", full.len(), full[0]));
            }
        }
        Err(reason) if !full.is_empty() => {
            *reason += &format!("; there is no room for {} of the mods' parts that came with it ({:?} ..): the server keeps {} MB of them for a player", full.len(), full[0], sw_core::brought::ROOM_EACH >> 20);
        }
        Err(_) => {}
    }
    read
}

/// Whose turn it is to put in the mods' parts that came with a vehicle.
#[derive(Debug, Default)]
struct Turns {
    /// The last request whose parts are in, and whether the threads stop.
    state: Mutex<(u64, bool)>,
    changed: Condvar,
}

impl Turns {
    /// Waits until the parts of request `order` are in. It is on a thread
    /// that waits, if at all, for one made earlier still.
    fn wait(&self, order: u64) {
        let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        drop(self.changed.wait_while(state, |(last, stop)| *last < order && !*stop));
    }

    fn passed(&self, order: u64) {
        self.state.lock().unwrap_or_else(PoisonError::into_inner).0 = order;
        self.changed.notify_all();
    }

    fn stop(&self) {
        self.state.lock().unwrap_or_else(PoisonError::into_inner).1 = true;
        self.changed.notify_all();
    }
}

/// A request to prepare, with what the tick wants back with it.
struct Job<T> {
    order: u64,
    peer: PeerId,
    packed: Vec<u8>,
    came: Came,
    /// The last request before it that came with parts, 0 for none.
    after: u64,
    with: T,
    asked: Instant,
}

/// What a thread made of a request.
#[derive(Debug)]
pub struct Done<T> {
    /// Its number among all requests, from 1, as [`Preparer::send`] gave it.
    pub order: u64,
    pub peer: PeerId,
    /// The vehicle as it was sent.
    pub packed: Vec<u8>,
    pub with: T,
    /// Whether it was read at all: not when its player had left first.
    pub begun: bool,
    pub result: Result<Ready, String>,
    pub stages: Stages,
    /// How long it waited for its thread before it was begun.
    pub waited: Duration,
    /// How long it took from then (the stages ran partly side by side:
    /// this is less than theirs added up).
    pub took: Duration,
}

/// Threads that prepare vehicles. See the module's description.
pub struct Preparer<T> {
    queues: Vec<Sender<Job<T>>>,
    done: Receiver<Done<T>>,
    threads: Vec<JoinHandle<()>>,
    /// For each player who left: the last of his requests not to begin.
    cancelled: Arc<Mutex<HashMap<PeerId, u64>>>,
    stop: Arc<AtomicBool>,
    turns: Arc<Turns>,
    sent: u64,
    /// The last request that came with parts of mods.
    with_parts: u64,
    pending: usize,
    /// What the threads finished ahead of an earlier request, held back
    /// until that one is done too, and the number of the next to give
    /// back: the tick takes vehicles in in the order they were asked for,
    /// whichever thread was quicker (ids and the order of the spawns
    /// then do not depend on the threads' timing).
    /// (`None` for a request no thread took.)
    early: BTreeMap<u64, Option<Done<T>>>,
    next: u64,
}

impl<T> std::fmt::Debug for Preparer<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Preparer with {} thread(s), {} request(s) pending", self.threads.len(), self.pending)
    }
}

impl<T: Send + 'static> Preparer<T> {
    /// `threads` threads (at least one), each with a copy of `catalog`.
    pub fn new(threads: usize, catalog: Option<&Catalog>) -> std::io::Result<Preparer<T>> {
        let (finished, done) = mpsc::channel();
        let cancelled = Arc::new(Mutex::new(HashMap::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let turns = Arc::new(Turns::default());
        let mut queues = Vec::new();
        let mut handles = Vec::new();
        for index in 0..threads.max(1) {
            let (queue, jobs) = mpsc::channel::<Job<T>>();
            let (finished, cancelled, stop, turns) = (finished.clone(), Arc::clone(&cancelled), Arc::clone(&stop), Arc::clone(&turns));
            let mut catalog = catalog.cloned();
            let handle = std::thread::Builder::new().name(format!("spawn-{index}")).spawn(move || {
                // Below the tick, as its helpers are (`sw_core::par`).
                sw_core::par::lower_priority();
                while let Ok(job) = jobs.recv() {
                    if stop.load(Ordering::Relaxed) {
                        break;
                    }
                    let gone = cancelled.lock().map_or(false, |c| c.get(&job.peer).is_some_and(|last| job.order <= *last));
                    let waited = job.asked.elapsed();
                    let mut stages = Stages::default();
                    let begun = Instant::now();
                    let turn = || turns.wait(job.after);
                    let passed = || {
                        if !job.came.packs.is_empty() {
                            turns.passed(job.order);
                        }
                    };
                    let result = if gone {
                        if !job.came.packs.is_empty() {
                            turn();
                            passed();
                        }
                        Err("the player left before it was read".to_owned())
                    } else {
                        // This thread reads, and counts in the threads'
                        // budget for it (`sw_core::par`); the tick's never
                        // takes helpers.
                        let _reading = sw_core::par::reading();
                        prepare_safely(&job.packed, &job.came, catalog.as_mut(), &mut stages, turn, passed)
                    };
                    if let Some(catalog) = &mut catalog {
                        catalog.look_away();
                    }
                    let took = begun.elapsed();
                    let done = Done { order: job.order, peer: job.peer, packed: job.packed, with: job.with, begun: !gone, result, stages, waited, took };
                    if finished.send(done).is_err() {
                        break;
                    }
                }
            })?;
            queues.push(queue);
            handles.push(handle);
        }
        Ok(Preparer { queues, done, threads: handles, cancelled, stop, turns, sent: 0, with_parts: 0, pending: 0, early: BTreeMap::new(), next: 1 })
    }

    /// Hands a request of the player `by` over, with the mods' parts that
    /// came with it. Returns its number.
    pub fn send(&mut self, peer: PeerId, by: u64, packed: Vec<u8>, packs: Vec<u8>, with: T) -> u64 {
        self.sent += 1;
        let came = Came { packs, by, order: self.sent };
        let brings = !came.packs.is_empty();
        let job = Job { order: self.sent, peer, packed, came, after: self.with_parts, with, asked: Instant::now() };
        // The same player, the same thread: his requests stay in order.
        let queue = &self.queues[usize::from(peer) % self.queues.len()];
        if queue.send(job).is_ok() {
            self.pending += 1;
            if brings {
                self.with_parts = self.sent;
            }
        } else {
            self.early.insert(self.sent, None);
        }
        self.sent
    }

    /// What was finished since the last call, without waiting, in the
    /// order it was asked for: a request finished before an earlier one
    /// waits for it.
    pub fn finished(&mut self) -> Vec<Done<T>> {
        for done in self.done.try_iter() {
            self.early.insert(done.order, Some(done));
        }
        let mut out = Vec::new();
        while let Some(done) = self.early.remove(&self.next) {
            self.next += 1;
            out.extend(done);
        }
        self.pending = self.pending.saturating_sub(out.len());
        out
    }

    /// Requests handed over and not yet taken back with [`Preparer::finished`]
    /// (those of players who left included: they come back not begun).
    pub fn pending(&self) -> usize {
        self.pending
    }

    /// Waits until the threads have finished everything handed over (for
    /// tests that must not depend on how fast the threads are: the next
    /// [`Preparer::finished`] then gives all of it back).
    #[cfg(test)]
    pub fn wait(&mut self) {
        let mut have = self.early.values().filter(|d| d.is_some()).count();
        while have < self.pending {
            let Ok(done) = self.done.recv() else { break };
            self.early.insert(done.order, Some(done));
            have += 1;
        }
    }

    /// A player has left: what he asked for and is not begun is not done.
    pub fn cancel(&mut self, peer: PeerId) {
        if let Ok(mut cancelled) = self.cancelled.lock() {
            cancelled.insert(peer, self.sent);
        }
    }
}

impl<T> Drop for Preparer<T> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        self.turns.stop();
        // With their queues gone the threads stop at the next request, or
        // when the one they are at is done.
        self.queues.clear();
        for thread in self.threads.drain(..) {
            let _ = thread.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sw_core::hash::HashSet;

    #[test]
    fn requests_come_back_in_order_and_errors_as_errors() {
        let mut preparer: Preparer<&'static str> = Preparer::new(2, None).unwrap();
        preparer.send(3, 3, b"not packed".to_vec(), Vec::new(), "first");
        preparer.send(3, 3, sw_proto::pack::pack(b"whatever"), Vec::new(), "second");
        preparer.send(4, 4, Vec::new(), Vec::new(), "other");
        let mut done = Vec::new();
        let until = Instant::now() + Duration::from_secs(20);
        while done.len() < 3 && Instant::now() < until {
            done.extend(preparer.finished());
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(preparer.pending(), 0);
        let of_3: Vec<&str> = done.iter().filter(|d| d.peer == 3).map(|d| d.with).collect();
        assert_eq!(of_3, ["first", "second"]);
        assert_eq!(done.iter().find(|d| d.with == "first").unwrap().result.as_ref().unwrap_err(), "the vehicle does not unpack");
        // Without the game's definitions nothing is read.
        let second = done.iter().find(|d| d.with == "second").unwrap();
        assert_eq!(second.result.as_ref().unwrap_err(), "this server does not have the game's component definitions");
        assert_eq!(second.packed, sw_proto::pack::pack(b"whatever"));
    }

    /// A small vehicle asked for after a large one on the other thread is
    /// done first, and still given back second.
    #[test]
    fn what_was_asked_first_is_given_back_first() {
        let mut preparer: Preparer<&'static str> = Preparer::new(2, None).unwrap();
        // Peer 6 on thread 0 (a whole 15 MB to unpack), peer 3 on thread 1.
        preparer.send(6, 6, sw_proto::pack::pack(&vec![0; CLIENT_VEHICLE_LIMIT]), Vec::new(), "large");
        preparer.send(3, 3, Vec::new(), Vec::new(), "small");
        let mut done = Vec::new();
        let until = Instant::now() + Duration::from_secs(60);
        while done.len() < 2 && Instant::now() < until {
            done.extend(preparer.finished());
            std::thread::sleep(Duration::from_millis(1));
        }
        let order: Vec<&str> = done.iter().map(|d| d.with).collect();
        assert_eq!(order, ["large", "small"]);
        assert_eq!(preparer.pending(), 0);
    }

    #[test]
    fn a_player_who_left_has_nothing_begun_and_nothing_hangs() {
        let mut preparer: Preparer<u32> = Preparer::new(1, None).unwrap();
        preparer.cancel(5);
        // Asked for after the cancelling: done.
        preparer.send(5, 5, Vec::new(), Vec::new(), 1);
        let until = Instant::now() + Duration::from_secs(20);
        let mut done = Vec::new();
        while done.is_empty() && Instant::now() < until {
            done.extend(preparer.finished());
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(done.len(), 1);
        // Asked for and then cancelled while the thread is at a large one
        // of somebody else's: what was not begun is never done.
        preparer.send(6, 6, sw_proto::pack::pack(&vec![0; CLIENT_VEHICLE_LIMIT]), Vec::new(), 100);
        for i in 0..50 {
            preparer.send(5, 5, Vec::new(), Vec::new(), i);
        }
        preparer.cancel(5);
        let until = Instant::now() + Duration::from_secs(60);
        let mut left = Vec::new();
        while preparer.pending() > 0 && Instant::now() < until {
            left.extend(preparer.finished());
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(left.len(), 51);
        assert!(left.iter().any(|d| d.with == 100 && d.begun));
        let begun = left.iter().filter(|d| d.peer == 5 && d.begun).count();
        assert!(begun < 10, "{begun}");
        // Going away waits for the threads.
        drop(preparer);
    }

    /// Two players bring a part of the same name: it is the first one's for
    /// everybody, though his takes far longer to read, on another thread.
    #[test]
    fn a_mods_part_is_that_of_the_request_made_first() {
        use crate::session::tests::{definitions, workbench_vehicle};
        let pack = |name: &str, mass: u32, script: usize| {
            let definition = format!("<definition type=\"66\" mass=\"{mass}\" lua_filename=\"s\"><voxels><voxel flags=\"1\"><position/></voxel></voxels></definition>");
            [&1u32.to_le_bytes()[..], name.as_bytes(), b".xml\0", definition.as_bytes(), &[0, 1, 0], b"s\0", &(script as u32).to_le_bytes(), &vec![b' '; script]].concat()
        };
        let packs = |packs: &[Vec<u8>]| {
            let mut out = (packs.len() as u16).to_le_bytes().to_vec();
            for pack in packs {
                out.extend((pack.len() as u32).to_le_bytes());
                out.extend(pack);
            }
            sw_proto::pack::pack(&out)
        };
        let settings = [&[0u8; 2][..], &0u32.to_le_bytes(), &[0; 256 + 6]].concat();
        let sent = sw_proto::pack::pack(&workbench_vehicle(&[("part", [0, 0, 0], settings)]));
        for _ in 0..5 {
            let catalog = definitions();
            let mut preparer: Preparer<u32> = Preparer::new(2, Some(&catalog)).unwrap();
            preparer.send(6, 60, sent.clone(), packs(&[pack("filler", 1, 6 << 20), pack("part", 11, 0)]), 11);
            preparer.send(3, 30, sent.clone(), packs(&[pack("part", 12, 0)]), 11);
            // One who brings none has the others' too.
            preparer.send(5, 50, sent.clone(), Vec::new(), 11);
            preparer.wait();
            let done = preparer.finished();
            assert_eq!(done.len(), 3);
            for one in done {
                let ready = one.result.unwrap();
                let packs = &ready.definitions[0].packs;
                assert_eq!((packs.len(), packs[0].name.as_str()), (1, "part"));
                assert!(String::from_utf8_lossy(&packs[0].data).contains(&format!("mass=\"{}\"", one.with)));
            }
            // Not seen before the world takes the vehicle in.
            assert!(catalog.clone().get("part").is_err());
        }
        // Threads that wait for their turn do not hold the server's end up.
        let mut preparer: Preparer<u32> = Preparer::new(2, Some(&definitions())).unwrap();
        preparer.send(6, 60, sent.clone(), packs(&[pack("filler", 1, 6 << 20)]), 0);
        preparer.send(3, 30, sent, packs(&[pack("part", 12, 0)]), 0);
        drop(preparer);
    }

    /// How long each stage of reading the vehicles real clients sent takes
    /// (`spawn-*.bin` under `SW_DUMP_DIR` and its folders, with
    /// `SW_GAME_ROM`), and how long a tick of each on the open sea takes:
    /// the water, the logic and drive, and the rest of the world's step.
    /// Ticks: `SW_FLOAT_TICKS`, 125 unless set.
    #[test]
    fn what_a_spawn_and_a_tick_of_each_vehicle_cost() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("physics: SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing measured");
            return;
        };
        let ticks: u32 = std::env::var("SW_FLOAT_TICKS").ok().and_then(|t| t.parse().ok()).unwrap_or(125);
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut files = Vec::new();
        let mut folders = vec![std::path::PathBuf::from(&dump)];
        while let Some(folder) = folders.pop() {
            let entries = match std::fs::read_dir(&folder) {
                Ok(entries) => entries,
                Err(e) => {
                    eprintln!("physics: {}: {e}", folder.display());
                    continue;
                }
            };
            for entry in entries.flatten() {
                let (path, name) = (entry.path(), entry.file_name().to_string_lossy().into_owned());
                if path.is_dir() {
                    folders.push(path);
                } else if name.starts_with("spawn-") && name.ends_with(".bin") {
                    files.push(path);
                }
            }
        }
        files.sort();
        eprintln!("physics: {} sample(s) of vehicles under {dump}", files.len());
        // Read once, so the definitions are cached as on a server that
        // has run a while; then timed.
        let mut seen = HashSet::default();
        for (index, file) in files.iter().enumerate() {
            let sent = std::fs::read(file).unwrap();
            if !seen.insert(sent.len()) {
                continue;
            }
            let packed = sw_proto::pack::pack(&sent);
            let _ = prepare(&packed, Some(&mut catalog), &mut Stages::default());
            let mut stages = Stages::default();
            let Ok(ready) = prepare(&packed, Some(&mut catalog), &mut stages) else { continue };
            let definitions = ready.definitions;
            let cells: usize = definitions.iter().map(|d| d.hull.as_ref().map_or(0, |h| h.cells.len())).sum();
            eprintln!(
                "physics: sample {index}: {} vehicle(s), {} body(ies), {} component(s), {} bytes of text, {cells} cell(s); read in {:.0} ms: {}",
                definitions.len(),
                definitions.iter().map(|d| d.bodies.len()).sum::<usize>(),
                definitions.iter().map(|d| d.components).sum::<usize>(),
                definitions.iter().map(|d| d.text_len).sum::<usize>(),
                stages.total().as_secs_f64() * 1000.0,
                stages.all()
            );
            if definitions.iter().all(|d| d.hull.is_none()) || ticks == 0 {
                continue;
            }
            // What the tick does with them when they are taken in: their
            // states made, and the vehicles put into the physics.
            let transform = sw_proto::Transform { pos: [0.0, 1.0, 0.0], ..sw_proto::Transform::default() };
            let made = Instant::now();
            let mut vehicles: Vec<crate::vehicle::Vehicle> = definitions
                .into_iter()
                .enumerate()
                .map(|(n, mut definition)| {
                    let logic = definition.logic.take();
                    let state = definition.state.take().map(|layout| crate::vehicle::VehicleState::new(layout, logic.as_ref()));
                    crate::vehicle::Vehicle { transform, definition, logic, state, ..crate::vehicle::tests::small(3 + n as u32) }
                })
                .collect();
            let made = made.elapsed();
            let mut physics = crate::physics::Physics::new(None, Vec::new());
            let added = Instant::now();
            for vehicle in &mut vehicles {
                physics.add(vehicle);
            }
            let added = added.elapsed();
            eprintln!(
                "physics: sample {index}: on the tick, the states made in {:.1} ms, taken into the physics in {:.1} ms",
                made.as_secs_f64() * 1000.0,
                added.as_secs_f64() * 1000.0
            );
            let (mut logic, mut water, mut rest, mut worst) = (Duration::ZERO, Duration::ZERO, Duration::ZERO, Duration::ZERO);
            for tick in 1..=ticks {
                let started = Instant::now();
                physics.tick_logic(&mut vehicles, tick);
                let ticked = started.elapsed();
                physics.step(&mut vehicles, tick);
                let [w, r] = physics.spent();
                logic += ticked;
                water += w;
                rest += r;
                worst = worst.max(started.elapsed());
            }
            let per = |d: Duration| d.as_secs_f64() * 1000.0 / f64::from(ticks);
            eprintln!(
                "physics: sample {index}: a tick afloat {:.2} ms: water {:.2}, logic and drive {:.2}, the rest of the step {:.2}; worst {:.1} ms; at {:.1} m after {ticks} ticks",
                per(logic + water + rest),
                per(water),
                per(logic),
                per(rest),
                worst.as_secs_f64() * 1000.0,
                vehicles[0].transform.pos[1]
            );
        }
    }
}
