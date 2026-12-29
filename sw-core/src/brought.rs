//! The parts of mods that players' vehicles brought ([`crate::mods`]): one
//! table for every copy of a [`crate::definition::Catalog`].
//!
//! The original puts what a client sends at the end of its list of
//! definitions (`sub_140653720`) and never takes it out, so the first part
//! of a name is everybody's. Here vehicles are read on several threads, and
//! the first is that of the request begun first: requests are numbered as
//! they are begun and put their parts in in that order ([`Shelf::bring`]),
//! and a reader sees those of the requests up to its own ([`View`]).
//!
//! How much there may be is this server's own bound, for one player and for
//! all. When it is reached, parts that no vehicle has make room, the longest
//! unused first. A folder may keep the parts vehicles have, one file each as
//! in a mod's `data/components/`, for the next run.

use std::path::PathBuf;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use crate::definition::ComponentDefinition;
use crate::hash::{HashMap, HashSet};
use crate::mods::Pack;

/// Bytes, about, that all parts may take, and those one player brought.
pub const ROOM: usize = 256 << 20;
pub const ROOM_EACH: usize = 64 << 20;
/// What a part takes at least: so many files are never kept.
const LEAST: usize = 16 << 10;

#[derive(Debug)]
struct Part {
    definition: Arc<ComponentDefinition>,
    /// The request that brought it, and whose it was.
    order: u64,
    by: u64,
    room: usize,
}

type Parts = HashMap<String, Arc<Part>>;

/// The table as one reader sees it.
#[derive(Debug, Clone, Default)]
pub struct View {
    parts: Arc<Parts>,
    order: u64,
}

impl View {
    pub(crate) fn order(&self) -> u64 {
        self.order
    }

    pub fn get(&self, name: &str) -> Option<&Arc<ComponentDefinition>> {
        self.parts.get(name).filter(|p| p.order <= self.order).map(|p| &p.definition)
    }
}

#[derive(Debug, Default)]
struct Held {
    /// Taken apart when it changes: readers keep the one they look at.
    parts: Arc<Parts>,
    /// The last request that asked for each.
    last: HashMap<String, u64>,
    room: usize,
    rooms: HashMap<u64, usize>,
    /// The world has the vehicles of the requests up to this one.
    taken: u64,
}

#[derive(Debug, Default)]
struct Files {
    dir: Option<PathBuf>,
    /// The hashes of the packs that are there.
    there: HashSet<String>,
}

/// The table. See the module's description.
#[derive(Debug, Default)]
pub struct Shelf {
    held: Mutex<Held>,
    /// Taken before `held` where both are.
    files: Mutex<Files>,
}

fn locked<T>(lock: &Mutex<T>) -> MutexGuard<'_, T> {
    lock.lock().unwrap_or_else(PoisonError::into_inner)
}

fn room_of(definition: &ComponentDefinition) -> usize {
    let pack = definition.pack.as_ref().map_or(0, |p| p.data.len());
    let script = definition.script.as_ref().map_or(0, |s| s.len());
    // A voxel with its turn and pipes is the largest of its places.
    (pack + script + 64 * definition.places() + std::mem::size_of::<ComponentDefinition>()).max(LEAST)
}

impl Held {
    /// Whether nothing has the part: no vehicle its pack, and no request
    /// that is still being read has asked for it.
    fn idle(&self, name: &str, part: &Part) -> bool {
        let last = self.last.get(name).copied().unwrap_or(0);
        last <= self.taken && part.definition.pack.as_ref().is_none_or(|pack| Arc::strong_count(pack) == 1)
    }

    fn remove(&mut self, name: &str) -> Option<Arc<Part>> {
        let part = Arc::make_mut(&mut self.parts).remove(name)?;
        self.last.remove(name);
        self.room -= part.room;
        if let Some(room) = self.rooms.get_mut(&part.by) {
            *room -= part.room;
            if *room == 0 {
                self.rooms.remove(&part.by);
            }
        }
        Some(part)
    }
}

impl Shelf {
    /// What a reader of request `order` sees.
    pub fn view(&self, order: u64) -> View {
        View { parts: locked(&self.held).parts.clone(), order }
    }

    /// Which of these names are not there. Those that are stay until
    /// request `order` is [`Shelf::taken`].
    pub fn missing(&self, order: u64, names: &[String]) -> Vec<bool> {
        let mut held = locked(&self.held);
        let held = &mut *held;
        names
            .iter()
            .map(|name| {
                let there = held.parts.contains_key(name);
                if there {
                    let last = held.last.entry(name.clone()).or_default();
                    *last = order.max(*last);
                }
                !there
            })
            .collect()
    }

    /// Puts in what came with request `order` of the player `by`; the first
    /// of a name keeps it. To be called in the requests' order. The names of
    /// those there is no room for.
    pub fn bring(&self, order: u64, by: u64, parts: Vec<ComponentDefinition>) -> Vec<String> {
        let mut full = Vec::new();
        let mut gone = Vec::new();
        {
            let mut held = locked(&self.held);
            // What may make room, the longest unused last: this player's,
            // and the others'.
            let mut idle: Option<[Vec<(u64, String)>; 2]> = None;
            for definition in parts {
                let Some(name) = definition.pack.as_ref().map(|p| p.name.clone()) else { continue };
                if held.parts.contains_key(&name) {
                    let last = held.last.entry(name).or_default();
                    *last = order.max(*last);
                    continue;
                }
                let room = room_of(&definition);
                let fits = (by == 0 || room <= ROOM_EACH) && loop {
                    let own = by != 0 && held.rooms.get(&by).copied().unwrap_or(0) + room > ROOM_EACH;
                    if !own && held.room + room <= ROOM {
                        break true;
                    }
                    let idle = idle.get_or_insert_with(|| {
                        let mut idle = [Vec::new(), Vec::new()];
                        for (name, part) in held.parts.iter().filter(|(name, part)| held.idle(name, part)) {
                            idle[usize::from(part.by != by)].push((held.last.get(name).copied().unwrap_or(0), name.clone()));
                        }
                        idle.iter_mut().for_each(|list| list.sort_by(|a, b| b.cmp(a)));
                        idle
                    });
                    let older = match (idle[0].last(), idle[1].last()) {
                        (Some(a), Some(b)) => usize::from(b < a),
                        (None, Some(_)) => 1,
                        _ => 0,
                    };
                    let Some((_, name)) = idle[if own { 0 } else { older }].pop() else { break false };
                    let pack = held.remove(&name).and_then(|part| part.definition.pack.clone());
                    gone.extend(pack.map(|p| p.hash.clone()));
                };
                if !fits {
                    full.push(name);
                    continue;
                }
                held.room += room;
                *held.rooms.entry(by).or_default() += room;
                held.last.insert(name.clone(), order);
                Arc::make_mut(&mut held.parts).insert(name, Arc::new(Part { definition: Arc::new(definition), order, by, room }));
            }
        }
        if !gone.is_empty() {
            self.forget(&gone);
        }
        full
    }

    /// The world has the vehicles of the requests up to `order`, or never
    /// will.
    pub fn taken(&self, order: u64) {
        let mut held = locked(&self.held);
        held.taken = order.max(held.taken);
    }

    /// The number of a request made when no other is being read.
    pub fn next(&self) -> u64 {
        locked(&self.held).taken + 1
    }

    /// The parts of these packs are written to `dir` from now on, where
    /// `there` are already.
    pub fn keep_in(&self, dir: PathBuf, there: impl IntoIterator<Item = String>) {
        let mut files = locked(&self.files);
        files.dir = Some(dir);
        files.there.extend(there);
    }

    fn has(&self, name: &str, hash: &str) -> bool {
        locked(&self.held).parts.get(name).and_then(|p| p.definition.pack.as_ref()).is_some_and(|p| p.hash == hash)
    }

    /// A vehicle has these packs: those of this table are written to the
    /// folder, if there is one. What went wrong.
    pub fn keep(&self, packs: &[Arc<Pack>]) -> Vec<String> {
        let mut files = locked(&self.files);
        let Some(dir) = files.dir.clone() else { return Vec::new() };
        let mut errors = Vec::new();
        for pack in packs {
            if files.there.contains(&pack.hash) || !self.has(&pack.name, &pack.hash) {
                continue;
            }
            let file = [&(pack.data.len() as u32).to_le_bytes()[..], &pack.data[..]].concat();
            let (path, unfinished) = (dir.join(format!("{}.bin", pack.hash)), dir.join(format!("{}.new", pack.hash)));
            let written = std::fs::create_dir_all(&dir).and_then(|()| std::fs::write(&unfinished, file)).and_then(|()| std::fs::rename(&unfinished, &path));
            match written {
                Ok(()) => {
                    files.there.insert(pack.hash.clone());
                }
                Err(e) => errors.push(format!("the part {:?} of a mod is not kept: {}: {e}", pack.name, path.display())),
            }
        }
        errors
    }

    /// Takes the files of packs that are out of the table away.
    fn forget(&self, hashes: &[String]) {
        let mut files = locked(&self.files);
        let Some(dir) = files.dir.clone() else { return };
        let held: HashSet<String> = locked(&self.held).parts.values().filter_map(|p| Some(p.definition.pack.as_ref()?.hash.clone())).collect();
        for hash in hashes {
            if !held.contains(hash) && files.there.remove(hash) {
                let _ = std::fs::remove_file(dir.join(format!("{hash}.bin")));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A part whose pack has `size` bytes.
    fn part(name: &str, size: usize, mass: f32) -> ComponentDefinition {
        let data: Arc<[u8]> = vec![0; size].into();
        let pack = Pack { name: name.to_owned(), hash: format!("{name}-{mass}"), data };
        ComponentDefinition { mass, pack: Some(Arc::new(pack)), ..Default::default() }
    }

    const MIB: usize = 1 << 20;

    #[test]
    fn a_name_is_the_first_requests_and_later_ones_are_not_seen() {
        let shelf = Shelf::default();
        assert!(shelf.bring(1, 7, vec![part("a", 1, 1.0)]).is_empty());
        assert!(shelf.bring(3, 8, vec![part("a", 1, 2.0), part("b", 1, 3.0)]).is_empty());
        let mass = |order: u64, name: &str| shelf.view(order).get(name).map(|d| d.mass);
        assert_eq!([mass(1, "a"), mass(2, "a"), mass(3, "a")], [Some(1.0); 3]);
        assert_eq!([mass(0, "a"), mass(2, "b"), mass(3, "b")], [None, None, Some(3.0)]);
        assert_eq!(shelf.missing(4, &["a".to_owned(), "c".to_owned()]), [false, true]);
    }

    #[test]
    fn what_no_vehicle_has_makes_room_for_its_players_next() {
        let shelf = Shelf::default();
        let there = |name: &str| shelf.view(99).get(name).is_some();
        // Another's, long unused, stays: this player's own room is short.
        shelf.bring(1, 8, vec![part("other", 30 * MIB, 1.0)]);
        shelf.bring(2, 7, vec![part("first", 30 * MIB, 1.0)]);
        shelf.bring(3, 7, vec![part("second", 30 * MIB, 1.0)]);
        // Nothing gives way to a request while others are being read.
        assert_eq!(shelf.bring(4, 7, vec![part("third", 30 * MIB, 1.0)]), ["third"]);
        shelf.taken(4);
        // Nor what a vehicle has.
        let vehicle = shelf.view(4).get("first").unwrap().pack.clone();
        assert!(shelf.bring(5, 7, vec![part("third", 30 * MIB, 1.0)]).is_empty());
        assert!(there("other") && there("first") && !there("second") && there("third"));
        assert_eq!(shelf.bring(6, 7, vec![part("huge", 65 * MIB, 1.0)]), ["huge"]);
        drop(vehicle);
        // All together: whoever's is the longest unused.
        shelf.taken(6);
        for by in 10..13 {
            assert!(shelf.bring(7, by, vec![part(&format!("of {by}"), 60 * MIB, 1.0)]).is_empty());
        }
        assert!(!there("other") && there("first") && there("third") && there("of 10") && there("of 12"));
    }

    #[test]
    fn a_folder_has_the_parts_vehicles_have() {
        let dir = std::env::temp_dir().join(format!("sw-shelf-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let shelf = Shelf::default();
        shelf.keep_in(dir.clone(), []);
        shelf.bring(1, 7, vec![part("used", 40 * MIB, 1.0), part("unused", 1, 1.0)]);
        let packs: Vec<Arc<Pack>> = ["used", "unused"].iter().map(|name| shelf.view(1).get(name).unwrap().pack.clone().unwrap()).collect();
        // One of the server's own mods is not this table's.
        let own = Arc::new(Pack { name: "own".to_owned(), hash: "own".to_owned(), data: vec![1].into() });
        assert!(shelf.keep(&[packs[0].clone(), own]).is_empty());
        let files = || -> Vec<String> { std::fs::read_dir(&dir).unwrap().map(|f| f.unwrap().file_name().to_string_lossy().into_owned()).collect() };
        assert_eq!(files(), ["used-1.bin"]);
        assert_eq!(std::fs::metadata(dir.join("used-1.bin")).unwrap().len(), 4 + 40 * MIB as u64);
        // It makes room: its file goes too.
        drop(packs);
        shelf.taken(1);
        assert!(shelf.bring(2, 7, vec![part("next", 40 * MIB, 1.0)]).is_empty());
        assert!(files().is_empty());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
