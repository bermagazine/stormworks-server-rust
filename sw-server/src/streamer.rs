//! The vehicle manager's streamer: which vehicles the server has loaded -
//! simulated, with bodies in the physics and a logic that ticks - and
//! which it has let go, as the original decides it
//! (`reference/notes/vehicle_streamer.md`).
//!
//! Once in 61 ticks (`sub_1404DF200`: `mgr+128` counts 60 down to 0, the
//! pass runs at 0):
//!
//! 1. `sub_1404DFCE0`: every vehicle that is not loaded is loaded when the
//!    nearest player (or loaded keep-active vehicle) is closer than 1900 m,
//!    or when it is keep-active itself; every loaded vehicle that is not
//!    keep-active is let go when the nearest is further than 2100 m and
//!    than 1.1 times (of the squares) as far as when it was loaded, or
//!    further than 2500 m. Each gets a batch of its own.
//! 2. `sub_1404E2750`: a batch to load takes in every vehicle not loaded,
//!    within 2500 m (a box) of the tile a player was last counted on, whose
//!    box meets the batch's; a batch to let go takes in every loaded
//!    vehicle whose box meets its own - and is given up, everything in it
//!    kept, when a player or a loaded keep-active vehicle is within 1900 m
//!    (a box) of it.
//! 3. The batches of each kind that meet are merged (`sub_1404E4370`), and
//!    step 2 runs again on them.
//!
//! A batch let go is let go in the same tick (`sub_1404E45B0`): each of its
//! vehicles is taken off every client (event 44), its state is written out
//! (`<id>_state.xml`, flags 6) and the vehicle unmade. A batch to load is
//! read on another thread; once every vehicle of it is read, each is
//! announced to every client (event 43) as at its spawn, with the state it
//! was let go in read back.
//!
//! This module decides; `crate::session` does what is decided.

use sw_proto::object::Object;

/// Ticks between two passes: the pass runs when the counter is 0, which
/// then starts again from 60 (`sub_1404DF200`).
pub const PASS_EVERY: u32 = 60;

/// The streamer's distances (`mgr+0..+36`, set at 0x1404ED4BE; each with
/// its square): load within 1900 m, let go beyond 2100 m (and 1.1 times
/// the load distance) or beyond 2500 m. The 2500 m is also the half size of
/// a player's box (`mgr+16`), the 1900 m that within which a player keeps a
/// batch (`mgr+0`). `mgr+24` (1600 m) and `mgr+32` (1800 m) are not read by
/// the passes.
pub const LOAD: f32 = 1900.0;
pub const KEEP: f32 = 2100.0;
pub const FAR: f32 = 2500.0;
const LOAD2: f32 = LOAD * LOAD;
const KEEP2: f32 = KEEP * KEEP;
const FAR2: f32 = FAR * FAR;

/// How much a batch's box is grown around each thing in it (batch `+72`,
/// 1.0f).
const MARGIN: f32 = 1.0;
/// The most a loaded vehicle's speed grows its box by, per axis
/// (`sub_1404EA2A0`).
const SPEED_CAP: f64 = 500.0;

/// A box in the world: lowest and highest corner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl Aabb {
    /// What a batch starts with (`+128..+168`): nothing in it.
    pub const EMPTY: Aabb = Aabb { min: [f64::MAX; 3], max: [f64::MIN; 3] };

    /// A point.
    pub fn at(p: [f64; 3]) -> Aabb {
        Aabb { min: p, max: p }
    }

    /// Whether the two meet, edges included.
    fn meets(&self, o: &Aabb) -> bool {
        (0..3).all(|k| self.min[k] <= o.max[k] && o.min[k] <= self.max[k])
    }

    /// Whether a point is in it, edges included.
    fn holds(&self, p: [f64; 3]) -> bool {
        (0..3).all(|k| p[k] >= self.min[k] && self.max[k] >= p[k])
    }

    /// Whether a point is within `r` of it along every axis.
    fn near(&self, p: [f64; 3], r: f64) -> bool {
        (0..3).all(|k| self.min[k] <= p[k] + r && p[k] - r <= self.max[k])
    }
}

/// A player as the vehicle manager sees one: the peer's id (0 is the
/// host's own peer), whether it has a character, where it is (`P.view`,
/// `P+64..+80`) and the tile the tile streamer last counted it on
/// (`+352`, `+356`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Viewer {
    pub peer_id: u16,
    pub character: bool,
    pub view: [f64; 3],
    /// Where its client last said it is in the world (`P+24..+40`): the
    /// far corner of the box the objects about it are looked for in.
    pub raw: [f64; 3],
    pub tile: (i32, i32),
}

/// Where a vehicle is in the streamer's eyes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    /// A record without a container (`V+224 == 0`).
    Unloaded,
    /// Its container is being read (`S+16` 2 or 6).
    Loading,
    /// Loaded and simulated (`S+16 == 5`).
    Active,
    /// In a batch to be let go (`S+16 == 3`).
    Unloading,
}

/// A vehicle record as the streamer sees it.
#[derive(Debug, Clone, PartialEq)]
pub struct Record {
    pub id: u32,
    pub stage: Stage,
    /// Where it is: its first body's centre of mass (`L+496` loaded; the
    /// record's `V+112`, the same once synced, `sub_1404637F0`).
    pub at: [f64; 3],
    /// Keep-active (`V+213`; `S+70` of a loaded one).
    pub no_sleep: bool,
    /// The square of the distance it was loaded at (`V+280`).
    pub load_d2: f32,
    /// Its box in the world (`V+232` through `V+16`).
    pub bounds: Aabb,
    /// How fast its heaviest body moves along each axis (the rigid body of
    /// the body `L+660`); zero for one that is not loaded.
    pub speed: [f64; 3],
    /// The tile the tile streamer last counted it on (`S+76`, `S+80`).
    pub tile: (i32, i32),
}

/// An object of the object manager (`game+95040`) as the streamer sees
/// it: `obj+152` its id, `obj+0` its state (0 in the tree of those not
/// loaded `+80`, 1 being loaded, 4 loaded `+32`, 3 being let go), `+112`
/// where it is, its box (`+1424` through `+16`, `sub_1400D74B0`) and `+156`
/// the square of the distance it was loaded at.
#[derive(Debug, Clone, PartialEq)]
pub struct Thing {
    pub id: u32,
    pub stage: Stage,
    pub at: [f64; 3],
    pub bounds: Aabb,
    pub load_d2: f32,
    /// A player's character (`+8 == 1` and `+296` `char_type` 0): never
    /// let go nor taken into a batch to let go.
    pub player: bool,
    /// The peer whose character this is while it stands free (its entity
    /// `+144` with `+648` 0, the peer `+128` its `+8984`): the space push
    /// measures from that peer's `P+64` instead.
    pub peer: Option<u16>,
}

/// What the tree of objects not loaded (`+80`, `sub_1404525C0`) holds
/// each by: a box 10 m about where it was put in.
const TREE_MARGIN: f64 = 10.0;

/// The space worlds (`sub_1404DFCE0` 0x1404E1A5D ..; `dword_140AC06A8`,
/// `dword_140AC06AC`): above y 128000, whatever is within 60 km (in x and
/// y, `f32`) of (100000, 128000) is moved 40 km straight away from it.
const SPACE_X: f32 = 100_000.0;
const SPACE_Y: f32 = 128_000.0;
const SPACE_R2: f32 = 3_600_000_000.0;
const SPACE_PUSH: f64 = 40_000.0;

/// A batch to move (`mgr+88`): the objects and vehicles that go together,
/// by how much (batch `+48..+64`).
#[derive(Debug, Clone, PartialEq)]
pub struct Move {
    pub offset: [f64; 3],
    pub objects: Vec<u32>,
    pub vehicles: Vec<u32>,
}

/// A vehicle to load: its id, the square of the distance it is loaded at
/// (`V+280`), and whether the first pass chose it (`sub_1404DFCE0` clears
/// its `is_first_spawn` as it starts the load) rather than its batch taking
/// it in (`sub_1404E2750`, which does not).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Load {
    pub id: u32,
    pub d2: f32,
    pub direct: bool,
}

/// What a pass decided, batch by batch.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Plan {
    pub loads: Vec<Vec<Load>>,
    pub unloads: Vec<Vec<u32>>,
    /// The objects of each batch of `loads` (the same index; they come
    /// first when the batch is finished, `sub_1404E45B0`).
    pub object_loads: Vec<Vec<u32>>,
    /// The objects of each batch of `unloads`.
    pub object_unloads: Vec<Vec<u32>>,
    /// The batches to move (the space worlds).
    pub moves: Vec<Move>,
}

/// A batch (0xB0 bytes): the vehicles in it, in the order they came, and
/// its box.
#[derive(Debug, Clone)]
struct Batch {
    /// Its objects (`+0` their ids, `+80` the objects).
    objects: Vec<u32>,
    /// Its vehicles (`+24`, `+104`).
    ids: Vec<u32>,
    bounds: Aabb,
    /// How far a batch to move moves (`+48..+64`).
    offset: [f64; 3],
}

impl Batch {
    fn new() -> Batch {
        Batch { objects: Vec::new(), ids: Vec::new(), bounds: Aabb::EMPTY, offset: [0.0; 3] }
    }

    /// `sub_1404EA080`: the object joins, unless it is in already; its box
    /// and the margin grow the batch's.
    fn add_object(&mut self, t: &Thing) -> bool {
        if self.objects.contains(&t.id) {
            return false;
        }
        self.objects.push(t.id);
        let m = f64::from(MARGIN);
        for k in 0..3 {
            self.bounds.min[k] = self.bounds.min[k].min(t.bounds.min[k] - m);
            self.bounds.max[k] = self.bounds.max[k].max(m + t.bounds.max[k]);
        }
        true
    }

    /// `sub_1404EA2A0`: the vehicle joins, unless it is in already; its box
    /// - grown by its speed when it is loaded - and the margin grow the
    /// batch's.
    fn add(&mut self, r: &Record) -> bool {
        if self.ids.contains(&r.id) {
            return false;
        }
        self.ids.push(r.id);
        let (mut lo, mut hi) = (r.bounds.min, r.bounds.max);
        if matches!(r.stage, Stage::Active | Stage::Unloading) {
            for k in 0..3 {
                let v = r.speed[k].abs();
                let v = if v <= 0.0 {
                    0.0
                } else if v >= SPEED_CAP {
                    SPEED_CAP
                } else {
                    v
                };
                lo[k] -= v;
                hi[k] += v;
            }
        }
        let m = f64::from(MARGIN);
        for k in 0..3 {
            self.bounds.min[k] = self.bounds.min[k].min(lo[k] - m);
            self.bounds.max[k] = self.bounds.max[k].max(hi[k] + m);
        }
        true
    }
}

/// The streamer's counter (`mgr+128`), the batches being loaded
/// (`mgr+40`: the tick each was started in, its vehicles and its objects)
/// and the objects not loaded (the object manager's `+56`, its tree `+80`).
#[derive(Debug, Default, Clone)]
pub struct Streamer {
    counter: u32,
    pub loading: Vec<Pending>,
    /// The objects not loaded, in the order they were put in the tree.
    pub away: Away,
    /// The objects an addon despawned (those not loaded, and any at once):
    /// they go at the end of the tick.
    pub discarded: Vec<u32>,
    /// The vehicles an addon despawned (`V+0`): so do they.
    pub despawned: Vec<u32>,
    /// `obj+156` of each object loaded by the streamer: the square of the
    /// distance it was loaded at (0 for one made loaded, as the
    /// constructor leaves it).
    pub object_d2: sw_core::hash::HashMap<u32, f32>,
    /// The objects loaded again that are still to sit down where their
    /// attach state has them.
    pub to_sit: Vec<u32>,
    /// What a creature had in its mouth when it unloaded: the thing, and
    /// the creature.
    pub finds: Vec<(u32, u32)>,
}

/// The objects not loaded. A new world has thousands of them, and what
/// looks for one by its number (the addons' functions, each call) goes
/// through the numbers only.
#[derive(Debug, Default, Clone)]
pub struct Away {
    ids: Vec<u32>,
    objects: Vec<Box<Object>>,
}

impl Away {
    pub fn push(&mut self, object: Object) {
        self.ids.push(object.id as u32);
        self.objects.push(Box::new(object));
    }

    pub fn len(&self) -> usize {
        self.ids.len()
    }

    pub fn is_empty(&self) -> bool {
        self.ids.is_empty()
    }

    pub fn iter(&self) -> impl Iterator<Item = &Object> {
        self.objects.iter().map(|o| &**o)
    }

    fn position(&self, id: u32) -> Option<usize> {
        self.ids.iter().position(|i| *i == id)
    }

    pub fn get(&self, id: u32) -> Option<&Object> {
        self.position(id).map(|at| &*self.objects[at])
    }

    pub fn get_mut(&mut self, id: u32) -> Option<&mut Object> {
        self.position(id).map(|at| &mut *self.objects[at])
    }

    /// Takes one out; the others keep their order.
    pub fn take(&mut self, id: u32) -> Option<Object> {
        let at = self.position(id)?;
        self.ids.remove(at);
        Some(*self.objects.remove(at))
    }
}

/// A batch being loaded: since which tick, its vehicles and its objects.
#[derive(Debug, Clone, Default)]
pub struct Pending {
    pub since: u32,
    pub vehicles: Vec<u32>,
    pub objects: Vec<Object>,
}

impl Streamer {
    /// The next tick of the counter runs the pass.
    pub fn pass_next_tick(&mut self) {
        self.counter = 0;
    }

    /// One tick of the counter: whether the pass runs in this tick.
    pub fn due(&mut self) -> bool {
        if self.counter == 0 {
            self.counter = PASS_EVERY;
            true
        } else {
            self.counter -= 1;
            false
        }
    }
}

/// `sub_1404E9CE0`: the square of the distance from `at` to the nearest
/// player with a character (peer id not 0), or loaded keep-active vehicle;
/// `f32::MAX` when there is none. Each square is summed in `f64` (y, then
/// x, then z) and rounded to `f32`.
pub fn nearest(at: [f64; 3], viewers: &[Viewer], records: &[Record]) -> f32 {
    let d2 = |p: [f64; 3]| {
        let (dx, dy, dz) = (p[0] - at[0], p[1] - at[1], p[2] - at[2]);
        (dy * dy + dx * dx + dz * dz) as f32
    };
    let mut best = f32::MAX;
    for v in viewers.iter().filter(|v| v.peer_id != 0 && v.character) {
        best = d2(v.view).min(best);
    }
    for r in records.iter().filter(|r| r.stage == Stage::Active && r.no_sleep) {
        best = d2(r.at).min(best);
    }
    best
}

/// One pass over the vehicles alone (see [`pass_with`]).
pub fn pass(viewers: &[Viewer], records: &mut [Record], containers: &[usize]) -> Plan {
    pass_with(viewers, records, containers, &mut [], &mut Vec::new(), &mut Vec::new())
}

/// The box the tree holds an object not loaded by.
fn tree_box(t: &Thing) -> Aabb {
    Aabb { min: t.at.map(|v| v - TREE_MARGIN), max: t.at.map(|v| v + TREE_MARGIN) }
}

/// The objects not loaded whose tree boxes meet `query`, in the order
/// they went in (UNVERIFIED: the tree's own order, `sub_1406FD650`, is not
/// read; it is the order the hits are taken in).
fn in_tree(things: &[Thing], stored: &[usize], query: &Aabb) -> Vec<usize> {
    stored.iter().copied().filter(|&i| tree_box(&things[i]).meets(query)).collect()
}

/// `sub_1404DFCE0` 0x1404E1A5D ..: whether a thing at `(x, y)` is in the
/// space worlds' ring, and how far it is pushed out: the differences in
/// `f32`, their squares summed in `f32`; the direction in `f64`, (1, 0, 0)
/// from the very centre.
fn space_push(x: f32, y: f32) -> Option<[f64; 3]> {
    let dy = y - SPACE_Y;
    let dx = x - SPACE_X;
    if dy * dy + dx * dx >= SPACE_R2 {
        return None;
    }
    let (dx, dy) = (f64::from(dx), f64::from(dy));
    let len = (dx * dx + dy * dy + 0.0).sqrt();
    let n = if len <= 0.0 { [1.0, 0.0, 0.0] } else { [dx / len, dy / len, 0.0 / len] };
    Some(n.map(|v| v * SPACE_PUSH))
}

/// The objects in the tree about `from` (`query`) closer than 1900 m to
/// it (the square in `f64`): each loaded into a batch of its own and out
/// of the tree (`sub_1404526C0`), `obj+156` the square.
fn take_near(query: &Aabb, from: [f64; 3], things: &mut [Thing], stored: &mut Vec<usize>, loads: &mut Vec<Batch>) {
    for i in in_tree(things, stored, query) {
        let (dx, dy, dz) = (things[i].at[0] - from[0], things[i].at[1] - from[1], things[i].at[2] - from[2]);
        let d2 = dy * dy + dx * dx + dz * dz;
        if f64::from(LOAD2) > d2 {
            things[i].stage = Stage::Loading;
            things[i].load_d2 = d2 as f32;
            let mut batch = Batch::new();
            batch.add_object(&things[i]);
            loads.push(batch);
            stored.retain(|&s| s != i);
        }
    }
}

/// One pass (`sub_1404DFCE0`, `sub_1404E2750`, `sub_1404E4370`,
/// `sub_1404E2750`). `records` are the vehicle records in the order they
/// were made (`M+32`), `containers` the loaded ones (as indices into
/// `records`) in the order their containers were made (`W+15384`);
/// `things` the objects, `stored` those not loaded in the tree's order
/// (`+56`) and `loaded` the loaded ones in theirs (`+32`). The records'
/// and the objects' stages and load distances and the two lists are
/// changed as decided.
pub fn pass_with(viewers: &[Viewer], records: &mut [Record], containers: &[usize], things: &mut [Thing], stored: &mut Vec<usize>, loaded: &mut Vec<usize>) -> Plan {
    let mut loads: Vec<Batch> = Vec::new();
    let mut unloads: Vec<Batch> = Vec::new();
    let mut moves: Vec<Batch> = Vec::new();
    let mut info: Vec<Load> = Vec::new();
    let r = f64::from(LOAD);
    // The objects not loaded about every player with a character: the box
    // from its `P+64` less 1900 m to its `P+24` plus 1900 m, the distance
    // from its `P+64`.
    for v in viewers.iter().filter(|v| v.peer_id != 0 && v.character) {
        take_near(&Aabb { min: v.view.map(|p| p - r), max: v.raw.map(|p| p + r) }, v.view, things, stored, &mut loads);
    }
    // .. and about every loaded keep-active vehicle (its `L+496`).
    for &c in containers {
        if records[c].stage == Stage::Active && records[c].no_sleep {
            let at = records[c].at;
            take_near(&Aabb { min: at.map(|p| p - r), max: at.map(|p| p + r) }, at, things, stored, &mut loads);
        }
    }
    // The records not loaded.
    for r in 0..records.len() {
        if records[r].stage != Stage::Unloaded {
            continue;
        }
        let d2 = nearest(records[r].at, viewers, records);
        if LOAD2 > d2 || records[r].no_sleep {
            records[r].stage = Stage::Loading;
            records[r].load_d2 = d2;
            info.push(Load { id: records[r].id, d2, direct: true });
            let mut batch = Batch::new();
            batch.add(&records[r]);
            loads.push(batch);
        }
    }
    // The loaded objects (0x1404E0A3F ..): a player's character stays;
    // any other goes beyond 2100 m and 1.1 times (of the squares) its load
    // distance, or beyond 2500 m.
    let mut k = 0;
    while k < loaded.len() {
        let i = loaded[k];
        let d2 = nearest(things[i].at, viewers, records);
        let was = (f64::from(things[i].load_d2) * 1.1) as f32;
        if things[i].player || ((d2 <= KEEP2 || d2 <= was) && d2 <= FAR2) {
            k += 1;
            continue;
        }
        things[i].stage = Stage::Unloading;
        loaded.remove(k);
        let mut batch = Batch::new();
        batch.add_object(&things[i]);
        unloads.push(batch);
    }
    // The loaded vehicles (0x1404E0B53 ..): keep-active ones never go.
    for &c in containers {
        if records[c].stage != Stage::Active || records[c].no_sleep {
            continue;
        }
        let d2 = nearest(records[c].at, viewers, records);
        let was = (f64::from(records[c].load_d2) * 1.1) as f32;
        if (d2 > KEEP2 && d2 > was) || d2 > FAR2 {
            records[c].stage = Stage::Unloading;
            let mut batch = Batch::new();
            batch.add(&records[c]);
            unloads.push(batch);
        }
    }
    // The batches to move: the wrap boxes (`mgr+216`; nothing ported fills
    // them [?]), then the space worlds' push - the loaded objects (a
    // free-standing player's character where its peer's `P+64` is), then
    // the loaded vehicles (`L+496`).
    for &i in loaded.iter() {
        let t = &things[i];
        let at = t.peer.and_then(|p| viewers.iter().find(|v| v.peer_id == p && v.peer_id != 0)).map_or(t.at, |v| v.view);
        if at[1] <= 128_000.0 {
            continue;
        }
        if let Some(push) = space_push(at[0] as f32, at[1] as f32) {
            let mut batch = Batch::new();
            batch.add_object(t);
            batch.offset = [0, 1, 2].map(|k| push[k] + batch.offset[k]);
            moves.push(batch);
        }
    }
    for &c in containers {
        let rec = &records[c];
        if rec.stage != Stage::Active || rec.at[1] <= 128_000.0 {
            continue;
        }
        if let Some(push) = space_push(rec.at[0] as f32, rec.at[1] as f32) {
            let mut batch = Batch::new();
            batch.add(rec);
            batch.offset = [0, 1, 2].map(|k| push[k] + batch.offset[k]);
            moves.push(batch);
        }
    }
    if loads.is_empty() && unloads.is_empty() && moves.is_empty() {
        return Plan::default();
    }
    let mut lists = Lists { viewers, containers, stored, loaded, info: &mut info };
    lists.grow(records, things, &mut loads, &mut unloads, &mut moves);
    merge(records, things, &mut loads);
    merge(records, things, &mut unloads);
    merge(records, things, &mut moves);
    lists.grow(records, things, &mut loads, &mut unloads, &mut moves);
    let load_of = |id: u32| info.iter().find(|l| l.id == id).copied();
    Plan {
        loads: loads.iter().map(|b| b.ids.iter().filter_map(|id| load_of(*id)).collect()).collect(),
        object_loads: loads.iter().map(|b| b.objects.clone()).collect(),
        object_unloads: unloads.iter().map(|b| b.objects.clone()).collect(),
        unloads: unloads.into_iter().map(|b| b.ids).collect(),
        moves: moves.into_iter().map(|b| Move { offset: b.offset, objects: b.objects, vehicles: b.ids }).collect(),
    }
}

/// What [`Lists::grow`] reads and keeps besides the batches.
struct Lists<'a> {
    viewers: &'a [Viewer],
    containers: &'a [usize],
    stored: &'a mut Vec<usize>,
    loaded: &'a mut Vec<usize>,
    info: &'a mut Vec<Load>,
}

impl Lists<'_> {
    /// `sub_1404E2750`: the batches grow by what touches them.
    fn grow(&mut self, records: &mut [Record], things: &mut [Thing], loads: &mut [Batch], unloads: &mut Vec<Batch>, moves: &mut [Batch]) {
        let (viewers, containers) = (self.viewers, self.containers);
        // The boxes within which things are taken into a batch to load:
        // 2500 m about the middle of the tile each player was last counted
        // on (every peer but the host's, with a character or not), and
        // about that of each loaded keep-active vehicle; 2500 m up and down
        // from 0.
        let r = f64::from(FAR);
        let around = |t: (i32, i32)| {
            let (x, z) = (f64::from(t.0.wrapping_mul(1000)), f64::from(t.1.wrapping_mul(1000)));
            Aabb { min: [x - r, 0.0 - r, z - r], max: [x + r, r + 0.0, z + r] }
        };
        let mut boxes: Vec<Aabb> = viewers.iter().filter(|v| v.peer_id != 0).map(|v| around(v.tile)).collect();
        boxes.extend(containers.iter().map(|&c| &records[c]).filter(|c| c.stage == Stage::Active && c.no_sleep).map(|c| around(c.tile)));
        for batch in loads.iter_mut() {
            loop {
                let mut added = false;
                // The objects in the tree within each box whose boxes meet
                // the batch's, then the records likewise.
                for b in &boxes {
                    for i in in_tree(things, self.stored, b) {
                        if !things[i].bounds.meets(&batch.bounds) {
                            continue;
                        }
                        let d2 = nearest(things[i].at, viewers, records);
                        things[i].stage = Stage::Loading;
                        things[i].load_d2 = d2;
                        added = batch.add_object(&things[i]);
                        self.stored.retain(|&s| s != i);
                    }
                }
                for i in 0..records.len() {
                    if records[i].stage != Stage::Unloaded {
                        continue;
                    }
                    if !boxes.iter().any(|b| b.holds(records[i].at)) || !records[i].bounds.meets(&batch.bounds) {
                        continue;
                    }
                    let d2 = nearest(records[i].at, viewers, records);
                    records[i].stage = Stage::Loading;
                    records[i].load_d2 = d2;
                    self.info.push(Load { id: records[i].id, d2, direct: false });
                    added = batch.add(&records[i]);
                }
                if !added {
                    break;
                }
            }
        }
        let keep = f64::from(LOAD);
        let mut k = 0;
        while k < unloads.len() {
            loop {
                let mut added = false;
                // The loaded objects, players' characters aside.
                let mut j = 0;
                while j < self.loaded.len() {
                    let i = self.loaded[j];
                    if things[i].player || !things[i].bounds.meets(&unloads[k].bounds) {
                        j += 1;
                        continue;
                    }
                    things[i].stage = Stage::Unloading;
                    self.loaded.remove(j);
                    added = unloads[k].add_object(&things[i]);
                }
                for &c in containers {
                    let rec = &records[c];
                    if rec.stage != Stage::Active || rec.no_sleep || !rec.bounds.meets(&unloads[k].bounds) {
                        continue;
                    }
                    records[c].stage = Stage::Unloading;
                    added = unloads[k].add(&records[c]);
                }
                if !added {
                    break;
                }
            }
            let bounds = unloads[k].bounds;
            let by_player = viewers.iter().any(|v| v.peer_id != 0 && bounds.near(v.view, keep));
            let by_vehicle = containers.iter().map(|&c| &records[c]).any(|c| c.stage == Stage::Active && c.no_sleep && bounds.near(c.at, keep));
            if by_player || by_vehicle {
                // Given up: its objects loaded again at the end of the list
                // (state 4), its vehicles too (S+16 = 5).
                for id in &unloads[k].objects {
                    if let Some(i) = things.iter().position(|t| t.id == *id) {
                        things[i].stage = Stage::Active;
                        self.loaded.push(i);
                    }
                }
                for id in &unloads[k].ids {
                    if let Some(rec) = records.iter_mut().find(|r| r.id == *id) {
                        rec.stage = Stage::Active;
                    }
                }
                unloads.remove(k);
            } else {
                k += 1;
            }
        }
        // A batch to move takes every loaded object and loaded vehicle that
        // touches it, players' characters and keep-active vehicles too.
        for batch in moves.iter_mut() {
            loop {
                let mut added = false;
                for &i in self.loaded.iter() {
                    if things[i].bounds.meets(&batch.bounds) {
                        added = batch.add_object(&things[i]);
                    }
                }
                for &c in containers {
                    let rec = &records[c];
                    if rec.stage == Stage::Active && rec.bounds.meets(&batch.bounds) {
                        added = batch.add(rec);
                    }
                }
                if !added {
                    break;
                }
            }
        }
    }
}

/// `sub_1404E4370`: a batch takes in every later one whose box meets its
/// own (their objects last first, then their vehicles last first), over
/// again until none does.
fn merge(records: &[Record], things: &[Thing], batches: &mut Vec<Batch>) {
    let mut i = 0;
    while i < batches.len() {
        loop {
            let mut merged = false;
            let mut j = i + 1;
            while j < batches.len() {
                if !batches[i].bounds.meets(&batches[j].bounds) {
                    j += 1;
                    continue;
                }
                let taken = batches.remove(j);
                for id in taken.objects.iter().rev() {
                    if let Some(t) = things.iter().find(|t| t.id == *id) {
                        batches[i].add_object(t);
                    }
                }
                for id in taken.ids.iter().rev() {
                    if let Some(rec) = records.iter().find(|r| r.id == *id) {
                        batches[i].add(rec);
                    }
                }
                merged = true;
            }
            if !merged {
                break;
            }
        }
        i += 1;
    }
}

/// A number as the original's XML state file has it and reads it back:
/// six decimals (`working_server/vehicles/<id>_state.xml`, e.g.
/// `30="-57.259571"`).
pub fn through_text(v: f64) -> f64 {
    format!("{v:.6}").parse().unwrap_or(v)
}

/// The same for a number kept in `f32`.
pub fn through_text32(v: f32) -> f32 {
    through_text(f64::from(v)) as f32
}

/// What is kept of a vehicle let go, to be read back when it is loaded
/// again: its `<id>_state.xml` (`sub_1403D2180`, flags 2 and 4; read back
/// by `sub_1403D60C0` with flags 6 in `sub_1404E45B0`). Its components'
/// state stays with the vehicle's logic (UNVERIFIED: the original writes
/// it as text and reads it back, every float of it to six decimals, and
/// what its serializer leaves out starts afresh); the bodies are kept as
/// written.
#[derive(Debug, Clone, PartialEq)]
pub struct Saved {
    /// The vehicle's transform when it was let go, as read back.
    pub transform: sw_proto::Transform,
    /// Each piece's rigid body (`physics`: place, turn, speed, spin), as
    /// read back.
    pub pieces: Vec<Piece>,
    pub parts: Parts,
}

impl Saved {
    /// What a file has of this: written and read back. Of a file already,
    /// it is the same again.
    pub fn written(&self) -> Saved {
        Saved {
            transform: sw_proto::Transform { pos: self.transform.pos.map(through_text), rot: self.transform.rot.map(through_text32) },
            pieces: self.pieces.iter().map(Piece::written).collect(),
            parts: Parts {
                bodies: self.parts.bodies.iter().map(|(kind, index, body)| (*kind, *index, body.written())).collect(),
                ropes: self.parts.ropes.iter().map(|(index, nodes)| (*index, nodes.iter().map(|(at, v)| (at.map(through_text), v.map(through_text32))).collect())).collect(),
            },
        }
    }
}

/// What the state file has of the physics of a vehicle's parts: the rigid
/// body of each that writes one (`sub_14019E9A0`: "body" of the wheels, the
/// skis and the bogies, "door_physics"), by its place in the list of its
/// kind, and the nodes of each winch's rope (`sub_14019DBA0`, "rope"): where
/// they are and how fast they go. A rotor's blades and a pressure plate
/// write nothing.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Parts {
    pub bodies: Vec<(PartKind, u32, Piece)>,
    pub ropes: Vec<(u32, Vec<RopeNode>)>,
}

pub type RopeNode = ([f64; 3], [f32; 3]);

/// A kind of part with a rigid body of its own in the state file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PartKind {
    /// Class 4, a wheel on a hinge.
    Disc,
    /// Class 41, a ray-cast wheel's ball.
    Ball,
    /// Classes 13, 29, 50 and 51.
    Door,
    /// Class 40.
    Ski,
    /// Class 36, a train wheel assembly.
    Bogie,
}

impl PartKind {
    /// In their numbers' order in `world.bin`.
    pub const ALL: [PartKind; 5] = [PartKind::Disc, PartKind::Ball, PartKind::Door, PartKind::Ski, PartKind::Bogie];
}

/// A rigid body as the state file has it: position (`f64`), quaternion,
/// velocity and spin (`f32`), each through text.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Piece {
    pub centre: [f64; 3],
    pub rotation: [f32; 4],
    pub velocity: [f32; 3],
    pub spin: [f32; 3],
}

impl Piece {
    /// The same, written and read back.
    fn written(&self) -> Piece {
        Piece {
            centre: self.centre.map(through_text),
            rotation: self.rotation.map(through_text32),
            velocity: self.velocity.map(through_text32),
            spin: self.spin.map(through_text32),
        }
    }

    /// The same moved as the vehicle was between `from` and `to` while it
    /// was let go; its speeds stay.
    pub fn moved(&self, from: &sw_proto::Transform, to: &sw_proto::Transform) -> Piece {
        let turn = turn_between(from, to);
        Piece { centre: moved(self.centre, turn, from, to), rotation: crate::vehicle::multiply(turn, self.rotation), ..*self }
    }
}

fn turn_between(from: &sw_proto::Transform, to: &sw_proto::Transform) -> [f32; 4] {
    let [x, y, z, w] = from.rot;
    crate::vehicle::multiply(to.rot, [-x, -y, -z, w])
}

fn moved(at: [f64; 3], turn: [f32; 4], from: &sw_proto::Transform, to: &sw_proto::Transform) -> [f64; 3] {
    let w = crate::vehicle::rotate(turn, [0, 1, 2].map(|k| at[k] - from.pos[k]));
    [0, 1, 2].map(|k| to.pos[k] + w[k])
}

impl Saved {
    /// The same moved to where the vehicle is now (`sub_140538AF0`: each
    /// body, and by vt+808 each component's own, times the record's
    /// transform and the inverse of the one read). As it is when the
    /// vehicle was not moved.
    pub fn put_at(self, now: &sw_proto::Transform) -> Saved {
        let was = self.transform;
        if was == *now {
            return self;
        }
        let turn = turn_between(&was, now);
        let mut to = self;
        to.pieces.iter_mut().chain(to.parts.bodies.iter_mut().map(|(_, _, body)| body)).for_each(|p| *p = p.moved(&was, now));
        to.parts.ropes.iter_mut().flat_map(|(_, nodes)| nodes).for_each(|(at, _)| *at = moved(*at, turn, &was, now));
        to.transform = *now;
        to
    }
}

/// What the streamer keeps with a vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Kept {
    /// The square of the distance it was last loaded at (`V+280`).
    pub load_d2: f32,
    /// Its state file, once it has been let go.
    pub saved: Option<Saved>,
    /// Being loaded: since which tick, whether the load is a first spawn
    /// (the container's `S+69`, the record's `V+212` when it began), and
    /// whether the record's first-spawn flag stays set after it (a load its
    /// batch took it into, `sub_1404E2750`, leaves it).
    pub loading: Option<(u32, bool, bool)>,
    /// The container's unload byte (`S+0`): let go at the top of the next
    /// manager tick (a vehicle sent back to its workbench, `sub_140602A30`).
    pub unload_now: bool,
    /// Where a loaded vehicle sent back to its workbench, or put somewhere
    /// by an addon, is to be loaded again: the original puts it in the
    /// record (`V+16`) while the container, which keeps moving until the
    /// next manager tick lets it go, has the bodies' place; here one
    /// transform is both, and the bodies' would win, so it waits here until
    /// the vehicle is let go.
    pub home: Option<sw_proto::Transform>,
    /// The record is where the first body is, not where the vehicle was put:
    /// so from its first load on (`V+16 = L+400`, the first body's rigid
    /// body, `sub_140538AF0`); see [`crate::vehicle::Vehicle::frame`].
    pub placed: bool,
    /// One of the recorded world's own vehicles, whoever made it there
    /// ([`crate::world::World::adopt_recorded`]).
    pub recorded: bool,
    /// `V+1` `is_discard` (`server.despawnVehicle(id, false)`): despawned
    /// when it is let go.
    pub discard: bool,
    /// Loaded again from its document, as spawned (`server.resetVehicleState`,
    /// `sub_1405A7030`: its state file is deleted when it is let go, and the
    /// original reads the vehicle's file again).
    pub fresh: bool,
    /// In whose turn that is done ([`crate::vehicle::Vehicle::payer`]), and
    /// whether it is being read: it is not loaded before.
    pub fresh_for: u64,
    pub making: bool,
    /// It was read since its batch began to be loaded: whoever has it read
    /// again and again does not hold up the others of the batch.
    pub was_made: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(id: u32, stage: Stage, at: [f64; 3]) -> Record {
        let half = 2.0;
        Record {
            id,
            stage,
            at,
            no_sleep: false,
            load_d2: 0.0,
            bounds: Aabb { min: [at[0] - half, at[1] - half, at[2] - half], max: [at[0] + half, at[1] + half, at[2] + half] },
            speed: [0.0; 3],
            tile: (0, 0),
        }
    }

    fn player(id: u16, at: [f64; 3]) -> Viewer {
        let tile = ((at[0] * 0.001 + 0.5).floor() as i32, (at[2] * 0.001 + 0.5).floor() as i32);
        Viewer { peer_id: id, character: true, view: at, raw: at, tile }
    }

    fn active(records: &[Record]) -> Vec<usize> {
        (0..records.len()).filter(|&i| matches!(records[i].stage, Stage::Active | Stage::Unloading)).collect()
    }

    #[test]
    fn what_is_not_loaded_is_found_by_its_number() {
        let mut away = Away::default();
        for id in [7, 3, 9] {
            away.push(Object::new(id, sw_proto::object::Body::Other(2), [0.0; 16]));
        }
        assert_eq!(away.take(3).map(|o| o.id), Some(3));
        assert!(away.take(3).is_none() && away.get(3).is_none());
        away.get_mut(9).unwrap().transform[12] = 5.0;
        assert_eq!(away.iter().map(|o| (o.id, o.position()[0])).collect::<Vec<_>>(), [(7, 0.0), (9, 5.0)], "in their order");
        assert_eq!((away.len(), away.is_empty()), (2, false));
    }

    #[test]
    fn the_counter_runs_the_pass_once_in_61_ticks() {
        let mut s = Streamer::default();
        let runs: Vec<usize> = (0..200).filter(|_| s.due()).collect();
        assert_eq!(runs, [0, 61, 122, 183]);
    }

    #[test]
    fn a_vehicle_is_loaded_within_1900_m_and_kept_to_2100_m() {
        let near = [1000.0, 0.0, 0.0];
        let mut records = vec![record(1, Stage::Unloaded, [0.0; 3])];
        // 1900 m exactly: not closer, not loaded.
        let plan = pass(&[player(1, [1900.0, 0.0, 0.0])], &mut records, &[]);
        assert!(plan.loads.is_empty());
        let plan = pass(&[player(1, near)], &mut records, &[]);
        assert_eq!(plan.loads, [vec![Load { id: 1, d2: 1.0e6, direct: true }]]);
        assert_eq!(records[0].stage, Stage::Loading);
        records[0].stage = Stage::Active;
        // Between 1900 and 2100 m it stays; beyond, it goes.
        assert_eq!(pass(&[player(1, [2099.0, 0.0, 0.0])], &mut records, &[0]), Plan::default());
        let plan = pass(&[player(1, [2101.0, 0.0, 0.0])], &mut records, &[0]);
        assert_eq!(plan.unloads, [vec![1]]);
        assert_eq!(records[0].stage, Stage::Unloading);
    }

    #[test]
    fn nobody_in_the_game_lets_every_vehicle_go_but_a_keep_active_one() {
        let mut records = vec![record(1, Stage::Active, [0.0; 3]), record(2, Stage::Active, [10_000.0, 0.0, 0.0])];
        records[1].no_sleep = true;
        let plan = pass(&[], &mut records, &[0, 1]);
        assert_eq!(plan.unloads, [vec![1]]);
        // A keep-active vehicle is loaded wherever it is, and keeps loaded
        // what is near it as a player does.
        let mut records = vec![record(1, Stage::Unloaded, [10_100.0, 0.0, 0.0]), record(2, Stage::Active, [10_000.0, 0.0, 0.0])];
        records[1].no_sleep = true;
        records[1].tile = (10, 0);
        let plan = pass(&[], &mut records, &[1]);
        assert_eq!(plan.loads, [vec![Load { id: 1, d2: 10_000.0, direct: true }]]);
    }

    #[test]
    fn a_vehicle_loaded_far_is_kept_to_1_1_times_its_distance() {
        // A vehicle loaded with its player 2200 m away (by a keep-active
        // vehicle that has gone since, say) stays until 1.1 times that
        // square, or 2500 m.
        let mut records = vec![record(1, Stage::Active, [0.0; 3])];
        records[0].load_d2 = 2200.0 * 2200.0;
        assert_eq!(pass(&[player(1, [2300.0, 0.0, 0.0])], &mut records, &[0]), Plan::default());
        let plan = pass(&[player(1, [2310.0, 0.0, 0.0])], &mut records, &[0]);
        assert_eq!(plan.unloads, [vec![1]]);
    }

    #[test]
    fn a_vehicle_let_go_takes_what_touches_it_and_a_player_near_the_batch_keeps_all() {
        // Two vehicles side by side, 3 m apart; the player 2102 m from the
        // first and 2099 m from the second: only the first is due to go,
        // but it takes the second with it, as their boxes meet.
        let mut records = vec![record(1, Stage::Active, [0.0; 3]), record(2, Stage::Active, [3.0, 0.0, 0.0])];
        let plan = pass(&[player(1, [2102.0, 0.0, 0.0])], &mut records, &[0, 1]);
        assert_eq!(plan.unloads, [vec![1, 2]]);
        // A player within 1900 m of the batch's box keeps the whole batch:
        // the second vehicle's box reaches 400 m out.
        let mut records = vec![record(1, Stage::Active, [0.0; 3]), record(2, Stage::Active, [3.0, 0.0, 0.0])];
        records[1].bounds.max[0] = 400.0;
        let plan = pass(&[player(1, [2102.0, 0.0, 0.0])], &mut records, &[0, 1]);
        assert_eq!(plan, Plan::default());
        assert!(records.iter().all(|r| r.stage == Stage::Active));
    }

    #[test]
    fn a_batch_to_load_takes_in_what_touches_it_within_a_players_box() {
        // A trailer touching a truck 1950 m away: the truck is not loaded
        // (beyond 1900 m) but the trailer is, and takes the truck.
        let mut records = vec![record(1, Stage::Unloaded, [0.0; 3]), record(2, Stage::Unloaded, [3.0, 0.0, 0.0])];
        let plan = pass(&[player(1, [1902.0, 0.0, 0.0])], &mut records, &[]);
        assert_eq!(plan.loads, [vec![Load { id: 2, d2: 1899.0 * 1899.0, direct: true }, Load { id: 1, d2: 1902.0 * 1902.0, direct: false }]]);
        let ids: Vec<Stage> = records.iter().map(|r| r.stage).collect();
        assert_eq!(ids, [Stage::Loading, Stage::Loading]);
    }

    #[test]
    fn a_moving_vehicle_grows_its_batch_by_its_speed() {
        let mut b = Batch::new();
        let mut r = record(1, Stage::Active, [0.0; 3]);
        r.speed = [-30.0, 0.0, 900.0];
        b.add(&r);
        assert_eq!(b.bounds.min, [-33.0, -3.0, -503.0]);
        assert_eq!(b.bounds.max, [33.0, 3.0, 503.0]);
        assert!(!b.add(&r), "once");
    }

    /// Five rocket darts of ours, burning on under the sea and through its
    /// floor at 600 m/s on the original (v1.15.33, 2026-12-28; places from
    /// the player, metres, and metres a second at four passes): each was
    /// let go at the pass the rules here say, 2.5 to 4.2 km away - three
    /// kept each other for two passes as their boxes met. Nothing but this
    /// takes a vehicle out of the depth.
    #[test]
    fn the_original_lets_rockets_under_the_sea_floor_go_by_their_distance() {
        type Dart = (u32, [f64; 3], [f64; 3]);
        let passes: [(&[Dart], &[u32]); 4] = [
            (
                &[
                    (1, [1512.2, -98.5, -1910.0], [410.5, -13.0, -475.8]),
                    (2, [1899.3, -98.5, -1402.4], [515.0, -8.6, -359.2]),
                    (3, [2219.5, -28.2, -645.8], [609.2, 25.4, -180.1]),
                    (4, [1311.0, -92.6, -1758.1], [370.9, -7.1, -512.2]),
                    (5, [539.5, -80.6, -1635.5], [140.0, -1.0, -603.9]),
                ],
                &[],
            ),
            (
                &[
                    (1, [1929.0, -104.3, -2391.4], [405.3, 0.5, -467.0]),
                    (2, [2427.5, -109.6, -1773.1], [520.3, -15.3, -369.0]),
                    (3, [2838.6, -8.4, -831.1], [608.9, 14.0, -183.6]),
                    (4, [1687.5, -105.1, -2278.3], [367.0, -6.9, -507.2]),
                    (5, [684.4, -82.1, -2244.9], [164.7, 69.2, -523.1]),
                ],
                &[3],
            ),
            (
                &[
                    (1, [2323.2, -104.4, -2845.6], [342.6, -2.8, -394.6]),
                    (2, [2925.4, -128.2, -2128.8], [428.3, -20.7, -307.9]),
                    (4, [2034.5, -97.3, -2735.2], [304.1, 5.7, -376.3]),
                    (5, [867.6, -86.8, -2412.4], [155.5, 2.6, -120.5]),
                ],
                &[5],
            ),
            (
                &[
                    (1, [2635.1, -109.9, -3203.8], [275.1, -8.2, -315.3]),
                    (2, [3313.1, -151.4, -2408.2], [340.9, -24.4, -246.2]),
                    (4, [2313.6, -96.4, -3082.6], [246.8, -1.4, -311.8]),
                ],
                &[1, 2, 4],
            ),
        ];
        for (n, (darts, gone)) in passes.iter().enumerate() {
            let mut records: Vec<Record> = darts
                .iter()
                .map(|(id, at, speed)| Record { speed: *speed, ..record(*id, Stage::Active, *at) })
                .collect();
            let all: Vec<usize> = (0..records.len()).collect();
            let mut let_go: Vec<u32> = pass(&[player(1, [0.0; 3])], &mut records, &all).unloads.into_iter().flatten().collect();
            let_go.sort_unstable();
            assert_eq!(let_go, *gone, "pass {n}");
        }
    }

    #[test]
    fn the_state_file_keeps_six_decimals() {
        assert_eq!(through_text(-57.2595714), -57.259571);
        assert_eq!(through_text(0.0000004), 0.0);
        let p = Piece { centre: [1.23456789, 0.0, -2.0], rotation: [0.9135461, 0.0, 0.0, -0.4067366], velocity: [0.1234567, 0.0, 0.0], spin: [0.0; 3] }.written();
        assert_eq!(p.centre, [1.234568, 0.0, -2.0]);
        assert_eq!(p.rotation, [0.913546, 0.0, 0.0, -0.406737]);
        assert_eq!(p.velocity, [0.123457, 0.0, 0.0]);
    }

    /// What the original told its client of the vehicles in a recording:
    /// (tick, event 43 or 44, vehicle id). `SW_STREAM_CAPTURE` names the
    /// capture (`client-20261117-125230.jsonl`, the `state` batch: a
    /// tractor on the base and the starter boat on the sea, the character
    /// 500, 1500, 2500 m away 20 s each, then back).
    fn recorded_announcements(path: &str) -> Vec<(u32, u32, u32)> {
        let replay = crate::replay::Replay::load(std::path::Path::new(path)).expect("the capture reads");
        let mut out = Vec::new();
        for packet in &replay.later {
            for message in sw_proto::decode(&packet.bytes).messages {
                let sw_proto::Message::Update(update) = message else { continue };
                let sw_proto::Pool::Items(items) = update.events else { continue };
                for item in items.iter().filter(|i| i.type_id == 43 || i.type_id == 44) {
                    let id = u32::from_le_bytes(match item.type_id {
                        44 => item.body[..4].try_into().unwrap(),
                        _ => match sw_proto::Event::decode_body(43, &mut sw_proto::Reader::new(&item.body)) {
                            Some(sw_proto::Event::AddVehicle(a)) => a.vehicle_id.to_le_bytes(),
                            _ => continue,
                        },
                    });
                    out.push((update.tick, item.type_id, id));
                }
            }
        }
        out
    }

    /// The original lets the parked vehicle go once the character is
    /// 2500 m off (beyond 2100 m: not at 500 or 1500 m) within a pass, and
    /// announces it again within a pass and its load when the character is
    /// back. The scenario's ticks are in `client-20261117-125230.scenarios.json`.
    #[test]
    fn the_original_lets_a_parked_vehicle_go_past_2100_m_and_loads_it_again() {
        let Ok(path) = std::env::var("SW_STREAM_CAPTURE") else {
            eprintln!("SW_STREAM_CAPTURE is not set: the recorded streaming is not checked");
            return;
        };
        let told = recorded_announcements(&path);
        // The tractor (vehicle 9): away 500 m at 4026, 1500 m at 5232,
        // 2500 m at 6440, back at 7649. The boat (10): 12006, 13216,
        // 14423, 15632.
        for (id, far, back, end) in [(9u32, 6440u32, 7649u32, 8614u32), (10, 14423, 15632, 16598)] {
            let of: Vec<(u32, u32)> = told.iter().filter(|(_, _, v)| *v == id).map(|(t, e, _)| (*t, *e)).collect();
            let gone: Vec<u32> = of.iter().filter(|(_, e)| *e == 44).map(|(t, _)| *t).collect();
            let again: Vec<u32> = of.iter().filter(|(t, e)| *e == 43 && *t > far).map(|(t, _)| *t).collect();
            assert!(gone.len() == 1 && gone[0] > far && gone[0] <= far + 2 * 61, "vehicle {id}: {of:?}");
            assert!(again.first().is_some_and(|t| *t > back && *t <= back + 2 * 61 && *t < end), "vehicle {id}: {of:?}");
        }
    }

    fn thing(id: u32, stage: Stage, at: [f64; 3]) -> Thing {
        Thing { id, stage, at, bounds: Aabb { min: [at[0] - 0.5, at[1] - 0.5, at[2] - 0.5], max: [at[0] + 0.5, at[1] + 0.5, at[2] + 0.5] }, load_d2: 0.0, player: false, peer: None }
    }

    #[test]
    fn an_object_in_the_tree_is_loaded_within_1900_m_of_a_player() {
        let mut things = vec![thing(7, Stage::Unloaded, [0.0; 3]), thing(8, Stage::Unloaded, [5000.0, 0.0, 0.0])];
        let (mut stored, mut loaded) = (vec![0, 1], vec![]);
        let plan = pass_with(&[player(1, [1000.0, 0.0, 0.0])], &mut [], &[], &mut things, &mut stored, &mut loaded);
        assert_eq!(plan.object_loads, [vec![7]]);
        assert_eq!(plan.loads, [Vec::<Load>::new()]);
        assert_eq!((things[0].stage, things[0].load_d2), (Stage::Loading, 1.0e6));
        assert_eq!(stored, [1], "out of the tree");
        // A player without a character loads nothing.
        let mut things = vec![thing(7, Stage::Unloaded, [0.0; 3])];
        let mut nobody = player(1, [0.0; 3]);
        nobody.character = false;
        let plan = pass_with(&[nobody], &mut [], &[], &mut things, &mut vec![0], &mut vec![]);
        assert_eq!(plan, Plan::default());
    }

    #[test]
    fn a_loaded_object_goes_past_2100_m_but_a_players_character_never() {
        let mut things = vec![thing(7, Stage::Active, [0.0; 3]), thing(9, Stage::Active, [10.0, 0.0, 0.0])];
        things[1].player = true;
        let (mut stored, mut loaded) = (vec![], vec![0, 1]);
        assert_eq!(pass_with(&[player(1, [2099.0, 0.0, 0.0])], &mut [], &[], &mut things, &mut stored, &mut loaded), Plan::default());
        let plan = pass_with(&[player(1, [2200.0, 0.0, 0.0])], &mut [], &[], &mut things, &mut stored, &mut loaded);
        assert_eq!(plan.object_unloads, [vec![7]]);
        assert_eq!(loaded, [1]);
        assert_eq!(things[0].stage, Stage::Unloading);
    }

    #[test]
    fn an_object_let_go_beside_a_kept_player_is_given_up_to_the_end_of_the_list() {
        // 2546 m away (beyond 2500 m) it is due to go, but the player is
        // within 1900 m of its batch's box along each axis.
        let mut things = vec![thing(7, Stage::Active, [0.0; 3]), thing(8, Stage::Active, [1800.0, 0.0, 1800.0])];
        let (mut stored, mut loaded) = (vec![], vec![0, 1]);
        let plan = pass_with(&[player(1, [1800.0, 0.0, 1800.0])], &mut [], &[], &mut things, &mut stored, &mut loaded);
        assert_eq!(plan, Plan::default());
        assert_eq!(things[0].stage, Stage::Active);
        assert_eq!(loaded, [1, 0]);
    }

    #[test]
    fn the_space_worlds_push_what_is_near_their_middle_40_km_out() {
        assert_eq!(space_push(100_000.0, 130_000.0), Some([0.0, 40_000.0, 0.0]));
        assert_eq!(space_push(100_000.0, 128_000.0), Some([40_000.0, 0.0, 0.0]));
        assert_eq!(space_push(160_001.0, 128_000.0), None);
        let mut records = vec![record(1, Stage::Active, [100_000.0, 130_000.0, 0.0]), record(2, Stage::Active, [100_002.0, 130_000.0, 0.0])];
        let plan = pass(&[player(1, [100_000.0, 130_000.0, 0.0])], &mut records, &[0, 1]);
        assert_eq!(plan.moves.len(), 1, "merged: their boxes meet");
        assert_eq!(plan.moves[0].vehicles, [1, 2]);
        assert_eq!(plan.moves[0].offset, [0.0, 40_000.0, 0.0]);
    }

    #[test]
    fn records_already_loading_or_loaded_are_not_loaded_again() {
        let mut records = vec![record(1, Stage::Loading, [0.0; 3]), record(2, Stage::Active, [5.0, 0.0, 0.0])];
        let containers = active(&records);
        let plan = pass(&[player(1, [0.0; 3])], &mut records, &containers);
        assert_eq!(plan, Plan::default());
    }
}

#[cfg(test)]
impl Streamer {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        vec![
            ("Streamer.loading", self.loading.len()),
            ("Streamer.away", self.away.len()),
            ("Streamer.discarded", self.discarded.len()),
            ("Streamer.despawned", self.despawned.len()),
            ("Streamer.object_d2", self.object_d2.len()),
            ("Streamer.to_sit", self.to_sit.len()),
            ("Streamer.finds", self.finds.len()),
        ]
    }
}
