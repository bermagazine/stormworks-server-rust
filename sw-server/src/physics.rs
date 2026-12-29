//! What moves the vehicles the server has spawned.
//!
//! A game client does not simulate vehicles, so the server does: every
//! tick the [`Space`] goes a sixtieth of a second on, the vehicles are put
//! where their bodies now are, and the clients are told of those that
//! moved. The ground under a vehicle is read from the game's files when a
//! vehicle first comes near it, a tile at a time.
//!
//! What is simulated is in `sw_core::space`: gravity, the ground of the
//! tiles, a flat sea. Vehicles are single rigid things - nothing turns or
//! slides on them.
//!
//! What drives a vehicle is its logic (`sw_core::logic`, with the parts
//! of `sw_core::drive`): each tick, before the world steps, the logic of
//! every vehicle runs ([`Physics::tick_logic`]) - its wheels look for
//! the ground with rays into the world, and what its wheels, propellers,
//! rudders, wings, rotors, jets and rockets push with is put on its body
//! for the step that follows. A vehicle with parts that fly gets the air's
//! slowing and the gravity of its height from the world as well.
//!
//! **A vehicle at rest costs nothing of that.** The drive of a vehicle is
//! worked out in a tick only when its body moves, when somebody sits in
//! one of its seats, when something of it turns or is asked to (a motor's
//! throttle, an engine's starter, a wheel's steering or brake, a rudder),
//! or once in [`LOOK_PERIOD_TICKS`] ticks, to notice that what it stands
//! on has gone or moves. Otherwise none of its wheels casts a ray and no
//! such part is ticked; its buttons, lamps, microprocessors and sensors
//! run as ever.

use sw_core::hash::{HashMap, HashSet};

use sw_core::drive::wheel::Contact;
use sw_core::drive::{BodyFrame, Nowhere, Surroundings};
use sw_core::space::{Core, Wheels, CORE_RADIUS};
use std::path::PathBuf;

use sw_core::ground::{self, TILE};
use sw_core::space::{BodyId, GroundPiece, JointId, Space};
use sw_core::logic::sensor::SonarSource;
use sw_proto::Event;

use crate::sensing::{Board, Looking, SonarBody, BOXES, CAPSULES, COMPOUNDS};

pub(crate) mod angling;
mod animals;
pub(crate) mod bombs;
mod by_id;
mod carrying;
mod characters;
mod creatures;
mod movables;
mod rooms;
pub(crate) use animals::Struck;
pub(crate) use characters::{extinguisher, Place as CharacterPlace};
pub(crate) use movables::{has_movable, placeable, placeable_as, read_movable_blob, throwable};
pub(crate) use characters::Live as CharacterLive;
pub(crate) use characters::SeatAt;
pub(crate) use characters::seat_at_of;
pub(crate) use characters::Keys as CharacterKeys;
mod connection;
mod ground_ahead;
mod hazards;
mod late;
mod crossing;
mod damage;
mod docks;
mod driver;
mod fishes;
mod magall;
mod pads;
mod parts;
mod pictures;
mod welds;
mod rails;
mod ropes;
pub(crate) use ropes::UseHook;
pub use rails::state_events as rail_state_events;
mod tools;
mod seekers;
mod trees;
mod vacuum;
pub mod oil_rig;
pub(crate) use damage::{pair_contacts, Met, VehicleHit};
pub use vacuum::LoosePiece;
mod weapons;
pub(crate) mod volcano;
#[cfg(test)]
pub(crate) mod struck;
#[cfg(test)]
mod weapons_truth;
pub(crate) use weapons::{Field, Range};
use crate::vehicle::{Vehicle, MOTION_PERIOD_TICKS};

/// How near the edge of a tile a vehicle has to be for the tile beyond it
/// to be wanted too, in metres.
const TILE_MARGIN: f64 = 150.0;
/// How often it is looked at which tiles the vehicles need.
const TILES_PERIOD_TICKS: u32 = 60;
/// How near the edge of a tile a vehicle has to be for the ground beyond
/// it to be read ahead (`ground_ahead`), in metres; and how far ahead of
/// a moving vehicle, in seconds of its speed, it is looked.
const AHEAD_MARGIN: f64 = 400.0;
const AHEAD_SECONDS: f64 = 4.0;
/// How often a vehicle at rest looks around all the same.
pub const LOOK_PERIOD_TICKS: u32 = 32;
/// For diagnosis only: whether rotors and propellers get their blades as
/// bodies of their own (`parts`), as the original gives them.
#[doc(hidden)]
pub static FIT_BLADE_BODIES: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);
/// What a wheel's ray names the ground as, and the first of the numbers
/// it names vehicles by.
const GROUND: u32 = 1;
const FIRST_VEHICLE: u32 = 2;
/// The first number of the bodies of moving parts, and the bit of the
/// objects of the ground under Bullet (with their number).
const FIRST_PART: u32 = 0x4000_0000;
const GROUND_OBJECT: u32 = 0x8000_0000;

/// A vehicle in the world: one rigid body, or one for each piece of it
/// when its bodies move each on their own (`sw_core::joint::Assembly`).
struct Body {
    /// The vehicle it is of.
    vehicle: u32,
    /// The rigid bodies; the first is the one of the vehicle's first body.
    pieces: Vec<Piece>,
    /// Their ids, for the rays of its wheels to pass through.
    ids: Vec<BodyId>,
    /// For each body of the vehicle's document, its piece.
    piece_of: Vec<usize>,
    /// The joints between the pieces, by the place of their pair among
    /// the vehicle's joints (`sw_core::joint::pairs`).
    joints: Vec<Option<JointId>>,
    /// The pairs of pieces a joint joins, whose collisions do not damage
    /// (`physics::damage`).
    links: Vec<[usize; 2]>,
    /// Its older wheels, doors' leaves and winches' ropes (`parts`).
    parts: parts::Placed,
    /// What the last message 18 told (or would have told) of its ray-cast
    /// wheels ([`parts::Placed::wheel_ball_poses`]).
    #[cfg_attr(not(test), allow(dead_code))]
    told_wheels: Vec<Option<([f64; 3], [f32; 4])>>,
    /// The welds of its custom doors' panels, by the place of the door
    /// object among the logic's seals (`welds`).
    welds: Vec<Option<JointId>>,
    /// Its Mag-Alls' ghosts and sockets (`magall`).
    magalls: Vec<magall::Held>,
    /// What its friction pads hold on to (`pads`), in the logic's order.
    pads: Vec<sw_core::drive::pad::State>,
    /// Its train bogies' boxes and their sliders to the rails (`rails`).
    bogies: rails::Bogies,

    /// Its drive sits out, and the world was told its pushes stand.
    held: bool,
    /// Whether it moved when last looked at: the clients are told once
    /// more when it has come to rest.
    moving: bool,
}

/// Where to find the vehicles and their pieces: there may be hundreds, each
/// looked for in every tick.
#[derive(Default)]
struct Places {
    vehicles: HashMap<u32, usize>,
    pieces: HashMap<BodyId, usize>,
}

impl Places {
    fn of(&self, vehicle: u32) -> Option<usize> {
        self.vehicles.get(&vehicle).copied()
    }

    fn piece(&self, id: BodyId) -> Option<usize> {
        self.pieces.get(&id).copied()
    }
}

struct Piece {
    id: BodyId,
    /// Its centre of mass, in the vehicle's grid, and what it weighs.
    centre: [f64; 3],
    mass: f64,
    /// Its share of gravity by the mass-ratio rule (1 for a vehicle of
    /// one piece): `obj+16` is 10 times it.
    gravity: f64,
    fixed: bool,
    /// What the vehicle of the original it is part of weighs: the pieces
    /// that joints join to it, itself among them. The original cuts a
    /// document into a vehicle for each such set at the spawn, and what
    /// its parts push with is bounded by that vehicle's mass, the
    /// wheels' springs scaled by it (`joints.md`, 3.1: `L+48`).
    group: f64,
}

impl Body {
    fn ids(&self) -> impl Iterator<Item = BodyId> + '_ {
        self.ids.iter().copied()
    }

    /// Whether the world moves anything of it: not a static vehicle of
    /// one piece without moving parts (`parts`).
    fn moves(&self) -> bool {
        self.pieces.iter().any(|p| !p.fixed) || !self.parts.is_empty() || !self.bogies.is_empty()
    }
}

pub struct Physics {
    space: Space,
    /// The game's `rom` folder, where the tiles and their meshes are.
    rom: Option<PathBuf>,
    /// The tiles of the world by their place in its grid, and in the
    /// order the world lists them.
    tiles: HashMap<(i32, i32), String>,
    tile_order: Vec<(i32, i32)>,
    /// Whether the world's rails were built ([`Physics::ensure_rails`];
    /// they are in [`Board::rails`]).
    rails_built: bool,
    /// The rails [`Physics::prepare`] read, not yet taken.
    rails_ready: Option<(sw_core::rail::Rails, usize)>,
    /// The tiles whose ground was asked for, read or not.
    wanted: HashSet<(i32, i32)>,
    /// The islands that shape the floor of the sea, once they were looked
    /// up in the tiles' files.
    islands: Option<Vec<ground::sea_floor::Island>>,
    /// The islands and the rails being read from the tiles' files on a
    /// thread of their own ([`Physics::prepare`]), so that the tick that
    /// first needs them does not wait a third of a second for the disk.
    prepared: Option<std::thread::JoinHandle<Prepared>>,
    /// In the order the vehicles were taken in, which is the order the
    /// world has them in.
    bodies: Vec<Body>,
    /// Every piece of every vehicle, as (vehicle's place in `bodies`,
    /// piece): what a wheel's ray names a vehicle it meets by.
    rigid: Vec<(usize, usize)>,
    /// Where each of these is in `rigid`, and each vehicle in `bodies`.
    places: Places,
    /// Every body of the vehicles' moving parts (balls, leaves, blades),
    /// which a wheel's ray names from [`FIRST_PART`] on.
    part_bodies: Vec<BodyId>,
    /// How many of these are vehicles'; the trees' follow.
    vehicle_parts: usize,
    /// How many bodies were put into these lists so far.
    #[cfg(test)]
    pub(crate) indexed: usize,
    /// Room for the frames of a vehicle's pieces and bodies, kept from
    /// tick to tick.
    piece_frames: Vec<BodyFrame>,
    frames: Vec<BodyFrame>,
    /// The presses the tools sent through the server's own peer, not yet
    /// applied ([`tools`]).
    tool_presses: Vec<tools::Press>,
    /// The tools' other requests waiting in the server's own peer, and
    /// those it hands on now ([`Physics::take_own_requests`]).
    own_requests: Vec<tools::OwnRequest>,
    own_due: Vec<tools::OwnRequest>,
    /// What there is to say in the server's log: (is a warning, text).
    notes: Vec<(bool, String)>,
    /// What the vehicles' sensors see of the world (`crate::sensing`).
    board: Board,
    /// Which connectors hold which (`connection`).
    connections: connection::Connections,
    /// Pairs of vehicles (one whose balls moved, one whose ray met them)
    /// that tick one after the other, and the tick they met
    /// ([`Physics::tick_batch`]).
    logic_pairs: sw_core::hash::HashMap<(u32, u32), u32>,
    /// The time the scripts of each player's vehicles may take together.
    players: sw_core::chip::players::Players,
    /// The world's drill rods and the oil rigs' grips on them (`oil_rig`).
    pub(crate) rigs: oil_rig::Rigs,
    /// The world's oil deposits, which the well heads draw from; the
    /// session lends its own for the tick.
    pub oil: sw_core::oil::Oil,
    /// Bullet's sub-steps a second, chosen as the original chooses them
    /// ([`Physics::paced`]).
    pace: Pace,
    /// The collision meshes of each tile read that hang on something and
    /// move with it (`sw_core::tile_scene`), and the tiles read since last
    /// asked ([`Physics::take_new_ground`]).
    ground_pieces: HashMap<(i32, i32), Vec<(ground::MeshKey, GroundPiece)>>,
    new_ground: Vec<(i32, i32)>,
    /// The ground of tiles read and made ahead on a thread of its own
    /// (`ground_ahead`); started when first asked.
    ahead: Option<ground_ahead::Ahead>,
    /// How many ticks each vehicle has been in the world (`damage`).
    ages: damage::Ages,
    /// What the weapons made in the last logic tick, besides forces
    /// (`weapons`).
    fired: Vec<(u32, sw_core::logic::weapon::Fired)>,
    /// The ropes between rope hooks (`ropes`).
    ropes: ropes::Ropes,
    /// The players' characters' bodies (`characters`).
    characters: characters::Characters,
    /// The host's loose objects' bodies (`movables`).
    movables: movables::Movables,
    /// The animals of the sea near a player.
    pub(crate) animals: by_id::ById<animals::Beast>,
    /// The land animals near a player.
    pub(crate) creatures: by_id::ById<creatures::Walker>,
    /// The bones of the creatures' models read so far, by file.
    creature_bones: std::collections::HashMap<&'static str, Option<std::sync::Arc<sw_core::skeleton::Skeleton>>>,
    /// What was heard this tick of the characters: where, and how far.
    pub(crate) heard: Vec<([f64; 3], f32)>,
    /// The bodies of the world's fish, by the fish's id.
    pub(crate) fishes: HashMap<u32, BodyId>,
    /// The lines of the fishing rods in hands ([`angling`]).
    lines: Vec<angling::Line>,
    /// The trees in the world (`trees`).
    trees: trees::Trees,
    /// What the characters' hands hold (`carrying`).
    carrying: carrying::Carrying,
    /// A step launched and not yet finished: its tick and what was to be
    /// told before it ([`Physics::step_launch`]).
    launched: Option<(u32, Vec<Event>)>,
}

/// The original's automatic `physics_timestep` (`physics_overview.md` 1.4,
/// the end of the tick, `sub_1405BF0C0`): Bullet's rate, 180, 120 or 60
/// sub-steps a second, looked at again every 900 ticks by how long the last
/// 120 ticks waited for the physics on average. It starts with 180 and is
/// first looked at after 1800 ticks (`+3232`, `+3236` of the scene, made by
/// `sub_1405BE590`).
#[derive(Debug, Clone, Copy)]
struct Pace {
    rate: u32,
    /// Milliseconds the last ticks waited (`+3208`), and the place of the
    /// next.
    waits: [f64; PACE_WAITS],
    next: usize,
    /// Ticks until the rate is looked at again (`+3236`).
    left: u32,
    /// A fixed `physics_timestep` from the config (60, 120 or 180): the
    /// rate is never looked at again (`physics_overview.md` 1.4).
    fixed: bool,
}

/// How many ticks until the rate is first looked at, and from one look to
/// the next; how many waits the mean is taken over; the mean (ms) above
/// which the rate goes down a step and the one below which it goes up.
const PACE_FIRST: u32 = 1800;
const PACE_TICKS: u32 = 900;
const PACE_WAITS: usize = 120;
const PACE_SLOW: f64 = 1.0;
const PACE_QUICK: f64 = 0.5;

impl Pace {
    fn new(rate: u32, fixed: bool) -> Pace {
        Pace { rate, waits: [0.0; PACE_WAITS], next: 0, left: PACE_FIRST, fixed }
    }

    /// One more tick, which waited `waited` ms; the new rate when it
    /// changes.
    fn tick(&mut self, waited: f64) -> Option<(u32, f64)> {
        if self.fixed {
            return None;
        }
        self.waits[self.next] = waited;
        self.next = (self.next + 1) % PACE_WAITS;
        self.left -= 1;
        if self.left > 0 {
            return None;
        }
        self.left = PACE_TICKS;
        let mean = self.waits.iter().sum::<f64>() / PACE_WAITS as f64;
        let rate = match self.rate {
            180 if mean > PACE_SLOW => 120,
            120 if mean > PACE_SLOW => 60,
            120 if mean < PACE_QUICK => 180,
            60 if mean < PACE_QUICK => 120,
            same => same,
        };
        if rate == self.rate {
            return None;
        }
        self.rate = rate;
        Some((rate, mean))
    }
}

#[cfg(test)]
mod pace_tests {
    use super::*;

    /// A fixed `physics_timestep` keeps its rate whatever the ticks wait.
    #[test]
    fn a_fixed_rate_never_changes() {
        let mut pace = Pace::new(120, true);
        for _ in 0..(3 * PACE_FIRST) {
            assert!(pace.tick(5.0).is_none());
        }
        assert_eq!(pace.rate, 120);
    }

    /// The rate steps down while the ticks wait, first after 1800 ticks,
    /// then one step each 900, and up again when they do not; between the
    /// two bounds it stays. Only the last 120 ticks count.
    #[test]
    fn the_rate_follows_the_wait_as_the_originals_automatic_one() {
        let mut pace = Pace::new(180, false);
        let run = |pace: &mut Pace, waited: f64| (0..PACE_TICKS).filter_map(|_| pace.tick(waited)).map(|(rate, _)| rate).collect::<Vec<_>>();
        assert_eq!(run(&mut pace, 3.0), Vec::<u32>::new());
        assert_eq!(run(&mut pace, 3.0), vec![120]);
        assert_eq!(run(&mut pace, 3.0), vec![60]);
        assert_eq!(run(&mut pace, 3.0), Vec::<u32>::new());
        assert_eq!(run(&mut pace, 0.7), Vec::<u32>::new());
        assert_eq!(run(&mut pace, 0.1), vec![120]);
        assert_eq!(run(&mut pace, 0.1), vec![180]);
        for n in 0..PACE_TICKS {
            assert!(pace.tick(if n < PACE_TICKS - PACE_WAITS as u32 { 50.0 } else { 0.7 }).is_none());
        }
    }
}

impl std::fmt::Debug for Physics {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Physics of {} vehicle(s), {} tile(s) of ground", self.bodies.len(), self.wanted.len())
    }
}

/// A component's step A (`sub_1403264D0` and its like): multiply the
/// component's voxel place by 0.25 (already in `voxel`), subtract the
/// piece's local origin as f32, then transform it through the piece's
/// double pose.
/// Keep the source's distinct term order for x versus y and z.
fn acoustic_source(voxel: [f64; 3], origin: [f64; 3], centre: [f64; 3], rotation: [f64; 4], strength: f32) -> SonarSource {
    let v = [0, 1, 2].map(|i| voxel[i] - f64::from(origin[i] as f32));
    let [x, y, z, w] = rotation;
    let xx = 1.0 - 2.0 * (y * y + z * z);
    let xy = 2.0 * (x * y + z * w);
    let xz = 2.0 * (x * z - y * w);
    let yx = 2.0 * (x * y - z * w);
    let yy = 1.0 - 2.0 * (x * x + z * z);
    let yz = 2.0 * (y * z + x * w);
    let zx = 2.0 * (x * z + y * w);
    let zy = 2.0 * (y * z - x * w);
    let zz = 1.0 - 2.0 * (x * x + y * y);
    SonarSource {
        at: [
            v[0] * xx + v[1] * yx + v[2] * zx + centre[0],
            v[1] * yy + v[0] * xy + v[2] * zy + centre[1],
            v[1] * yz + v[0] * xz + v[2] * zz + centre[2],
        ],
        strength,
    }
}

/// What a vehicle's logic tick was planned with ([`Physics::plan_logic`]).
struct Plan {
    /// Its body in the world, if any.
    at: Option<usize>,
    /// Its body, when its drive is worked out this tick (it moves).
    full: Option<usize>,
    /// Where each of its bodies is, when its sensors or drive read it.
    frames: Option<Vec<BodyFrame>>,
    stir: bool,
}

/// The world as the vehicles of a batch read it on their threads
/// ([`Physics::tick_batch`]).
struct Shared<'a>(&'a Physics);

// SAFETY: while a batch ticks, nothing changes the physics: each thread
// only reads it (the space, its bodies, the board), as `Physics::tick_batch`
// and `perf_plan.md` 5 say; the connections' hand-over is taken out of it
// for the batch, behind a lock of its own. What is changed by a
// read is safe to share: Bullet's rays each walk with their own stack
// (`sw-bullet/src/shim.cpp`, `sw_ray_test`), the sea's mesh is behind a
// lock (`sw_core::waves::Ocean`); the board's lists are written into each
// vehicle's own (`sensing::Left`).
unsafe impl Sync for Shared<'_> {}

/// How many threads tick the vehicles' logic: 1 (the default) ticks them
/// one after another on the tick's thread, as ever; more ticks runs of
/// vehicles nothing joins side by side ([`Physics::tick_batch`]), with the
/// same results. Set from the server's options (`--logic-threads`) or, for
/// tests, `SW_LOGIC_THREADS`.
/// At most this many vehicles in one batch ticked side by side
/// ([`Physics::tick_batch`]).
const BATCH_MOST: usize = 256;

/// How many times a vehicle's ray, ticked side by side, passed a ball that
/// a vehicle before it in its batch moved (`take_logic_met_balls`): that
/// tick it met the ball where it was, not where it was moved to; the pair
/// ticks one after the other for [`PAIRS_KEPT`] ticks after.
static LOGIC_MET_BALLS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// How long two vehicles whose rays and balls met stay one after the other.
const PAIRS_KEPT: u32 = 600;

/// [`LOGIC_MET_BALLS`] since the last call, for the status line.
pub fn take_logic_met_balls() -> u64 {
    LOGIC_MET_BALLS.swap(0, std::sync::atomic::Ordering::Relaxed)
}

/// Whether the segment `from`-`to` passes within `radius` (and a margin)
/// of `centre`.
fn passes(from: [f64; 3], to: [f64; 3], centre: [f64; 3], radius: f64) -> bool {
    let d = [0, 1, 2].map(|k| to[k] - from[k]);
    let w = [0, 1, 2].map(|k| centre[k] - from[k]);
    let dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    let t = if dd > 0.0 { ((w[0] * d[0] + w[1] * d[1] + w[2] * d[2]) / dd).clamp(0.0, 1.0) } else { 0.0 };
    let near = [0, 1, 2].map(|k| from[k] + d[k] * t - centre[k]);
    let r = radius + 0.05;
    !(near[0] * near[0] + near[1] * near[1] + near[2] * near[2] > r * r)
}

pub static LOGIC_THREADS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

fn logic_threads() -> usize {
    match LOGIC_THREADS.load(std::sync::atomic::Ordering::Relaxed) {
        0 => {
            let n = std::env::var("SW_LOGIC_THREADS").ok().and_then(|v| v.parse().ok()).unwrap_or(1usize).max(1);
            LOGIC_THREADS.store(n, std::sync::atomic::Ordering::Relaxed);
            n
        }
        n => n,
    }
}
/// What one piece of a vehicle has of its hull's wheels in the world
/// ([`Physics::add`]).
pub(crate) struct PieceWheels {
    /// Every wheel a disc ([`Wheels::Discs`]).
    plain: bool,
    discs: Vec<usize>,
    cores: Vec<Core>,
}

impl PieceWheels {
    pub(crate) fn wheels(&self) -> Wheels<'_> {
        if self.plain {
            Wheels::Discs
        } else {
            Wheels::Mixed { discs: &self.discs, cores: &self.cores }
        }
    }
}

/// The wheels of each piece of a vehicle in the world: of its assembly's
/// pieces in their order, or of its one hull. Wheels that are worked out
/// with rays are no discs in the world: each is the slippery ball it has
/// inside - under Bullet a body of its own on a hinge, as the original's
/// (`parts`), under rapier a ball fixed in the vehicle's body. The hull's
/// other wheels stay the discs the vehicle stands on.
pub(crate) fn piece_wheels(logic: Option<&sw_core::logic::Logic>, hull: &sw_core::hull::Hull, assembly: Option<&sw_core::joint::Assembly>, bullet: bool) -> Vec<PieceWheels> {
    let wheels: Vec<(u32, Core)> = logic.filter(|_| !bullet).map_or_else(Vec::new, |logic| {
        let wheels = logic.drive().wheels.iter();
        wheels.map(|w| (w.body, Core { centre: w.params.seat, radius: CORE_RADIUS as f32 * w.params.radius })).collect()
    });
    let near = |a: [f32; 3], b: [f32; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 0.01);
    // The older wheels are balls of their own (`parts`): no discs; nor
    // are the ray-cast wheels' balls under Bullet.
    let mut hubs = parts::hubs(logic.map(|logic| logic.moving()));
    if bullet {
        hubs.extend(logic.map_or_else(Vec::new, |logic| logic.drive().wheels.iter().map(|w| w.params.seat).collect::<Vec<_>>()));
    }
    let disc = |centre: [f32; 3], cores: &[Core]| !cores.iter().any(|c| near(c.centre, centre)) && !hubs.iter().any(|h| near(*h, centre));
    let of = |hull: &sw_core::hull::Hull, cores: Vec<Core>| {
        let discs: Vec<usize> = (0..hull.wheels.len()).filter(|i| disc(hull.wheels[*i].centre, cores.as_slice())).collect();
        PieceWheels { plain: cores.is_empty() && hubs.is_empty(), discs, cores }
    };
    match assembly {
        Some(assembly) => (0..assembly.pieces.len())
            .map(|piece| {
                let cores = wheels.iter().filter(|(b, _)| assembly.piece_of.get(*b as usize) == Some(&piece)).map(|(_, core)| *core).collect();
                of(&assembly.pieces[piece].hull, cores)
            })
            .collect(),
        None => vec![of(hull, wheels.iter().map(|(_, core)| *core).collect())],
    }
}
impl Physics {
    /// `tiles` are the world's: place in the grid and file, as the world
    /// names it (`data/tiles/island12.xml`). Without `rom` there is no
    /// ground but the floor of the sea.
    pub fn new(rom: Option<PathBuf>, tiles: impl IntoIterator<Item = (i32, i32, String)>) -> Physics {
        let tiles: Vec<(i32, i32, String)> = tiles.into_iter().collect();
        Physics {
            space: Space::new(),
            rom,
            tile_order: tiles.iter().map(|(x, y, _)| (*x, *y)).collect(),
            rails_built: false,
            rails_ready: None,
            tiles: tiles.into_iter().map(|(x, y, name)| ((x, y), name)).collect(),
            wanted: HashSet::default(),
            islands: None,
            prepared: None,
            bodies: Vec::new(),
            rigid: Vec::new(),
            places: Places::default(),
            part_bodies: Vec::new(),
            vehicle_parts: 0,
            #[cfg(test)]
            indexed: 0,
            piece_frames: Vec::new(),
            frames: Vec::new(),
            tool_presses: Vec::new(),
            own_requests: Vec::new(),
            own_due: Vec::new(),
            notes: Vec::new(),
            board: Board::default(),
            connections: connection::Connections::default(),
            logic_pairs: Default::default(),
            players: Default::default(),
            rigs: oil_rig::Rigs::default(),
            oil: sw_core::oil::Oil::default(),
            pace: Pace::new(sw_core::space::backend::bullet_rate(), false),
            ground_pieces: HashMap::default(),
            new_ground: Vec::new(),
            ahead: None,
            ages: damage::Ages::default(),
            fired: Vec::new(),
            ropes: ropes::Ropes::default(),
            characters: characters::Characters::default(),
            movables: movables::Movables::default(),
            animals: by_id::ById::default(),
            creatures: by_id::ById::default(),
            creature_bones: Default::default(),
            heard: Vec::new(),
            fishes: HashMap::default(),
            lines: Vec::new(),
            trees: trees::Trees::default(),
            carrying: carrying::Carrying::default(),
            launched: None,
        }
    }

    /// Starts reading what the world's tiles give the whole world - the
    /// islands under the sea floor and the rails - on a thread of its own:
    /// the same files in the same order, and the same result, as when the
    /// first vehicle that needs them comes ([`Physics::want_sea_floor`],
    /// [`Physics::ensure_rails`]), which then only takes it. For the
    /// server, as it starts.
    pub fn prepare(&mut self) {
        let Some(rom) = self.rom.clone() else { return };
        if self.prepared.is_some() || self.islands.is_some() || self.rails_built {
            return;
        }
        // A clone iterates in the same order as the map it was made from.
        let tiles = self.tiles.clone();
        let order = self.tile_order.clone();
        self.prepared = std::thread::Builder::new()
            .name("tiles".into())
            .spawn(move || Prepared { islands: read_islands(&rom, &tiles, &order), rails: read_rails(&rom, &tiles, &order) })
            .ok();
    }

    /// What [`Physics::prepare`] read, once it is done (waited for).
    fn take_prepared(&mut self) {
        let Some(handle) = self.prepared.take() else { return };
        if let Ok(prepared) = handle.join() {
            if self.islands.is_none() {
                self.islands = Some(prepared.islands.0);
                self.notes.push((false, prepared.islands.1));
            }
            self.rails_ready = Some(prepared.rails);
        }
    }

    /// The tiles whose ground was read since last asked: their moving
    /// pieces stand where the tile's file puts them until placed
    /// ([`Physics::place_ground_pieces`]).
    pub fn take_new_ground(&mut self) -> Vec<(i32, i32)> {
        std::mem::take(&mut self.new_ground)
    }

    /// Puts the moving pieces of the ground of tile `(x, y)` where they now
    /// are: each by how far it is from where the tile's file puts it, as a
    /// transform of the game (`p` goes to `p D`).
    pub fn place_ground_pieces(&mut self, x: i32, y: i32, offsets: &[(ground::MeshKey, sw_core::tile_scene::Matrix)]) {
        let Some(pieces) = self.ground_pieces.get(&(x, y)) else { return };
        for (key, offset) in offsets {
            let Some(&(_, piece)) = pieces.iter().find(|(k, _)| k == key) else { continue };
            let (rotation, translation) = sw_core::tile_scene::rigid(offset);
            self.space.place_ground_piece(piece, rotation, translation);
        }
    }

    /// Tells the physics how long the tick that just ended ran over its
    /// time, which is what the original's ticks wait for their physics
    /// task (it runs beside the tick there, within it here). Under Bullet
    /// the sub-steps follow as the original's automatic rate does: fewer
    /// when the ticks wait more than a millisecond on average, more again
    /// under half of one ([`Pace`]).
    /// A fixed `physics_timestep` (60, 120 or 180 sub-steps a second) from
    /// the config: Bullet takes it, and the automatic rate is off.
    pub fn fix_rate(&mut self, rate: u32) {
        self.pace = Pace::new(rate, true);
        if self.space.stepped_by() == sw_core::space::Backend::Bullet {
            self.space.set_bullet_rate(rate);
        }
        self.notes.push((false, format!("physics: Bullet takes {} sub-step(s) a tick, as the config's physics_timestep {rate} sets", rate / 60)));
    }

    pub fn paced(&mut self, over: std::time::Duration) {
        if self.space.stepped_by() != sw_core::space::Backend::Bullet {
            return;
        }
        if let Some((rate, mean)) = self.pace.tick(over.as_secs_f64() * 1000.0) {
            self.space.set_bullet_rate(rate);
            self.notes.push((false, format!("physics: Bullet now takes {} sub-step(s) a tick: the ticks ran {mean:.2} ms over their time on average", rate / 60)));
        }
    }

    /// How high the sea stands at a place (`sub_1401D2B30`).
    pub fn water_height(&self, x: f64, z: f64) -> f64 {
        self.space.water_height(x, z)
    }

    /// How far a ray from `from` along the unit `direction` goes within
    /// `length` before it meets anything (`sub_1400F4A50`, the closest hit).
    pub fn ray_distance(&self, from: [f64; 3], direction: [f64; 3], length: f64) -> Option<f64> {
        self.space.cast_ray(from, direction, length, None).map(|hit| hit.distance)
    }

    /// Every hit of the segment from `from` to `to` (group 127, mask 255,
    /// `sub_1400F4BF0`), in the order Bullet gives them: the point and
    /// whether it is not a body of a vehicle.
    pub fn hits(&self, from: [f64; 3], to: [f64; 3]) -> Vec<([f64; 3], bool)> {
        self.space.ray_all(from, to, 127, 255).into_iter().map(|h| (h.point, h.body.is_none())).collect()
    }

    /// The closest hit of the segment (`sub_1400F4A50`, group 127, mask
    /// 255): its point and whether it is not a body of a vehicle.
    pub fn closest_hit(&self, from: [f64; 3], to: [f64; 3]) -> Option<([f64; 3], bool)> {
        self.space.ray_first(from, to, 127, 255).map(|h| (h.point, h.body.is_none()))
    }

    /// The water at a place with the special waves (`sub_1401D2B30`): its
    /// height; 0 for a flat sea.
    pub fn water_at(&self, at: [f64; 3]) -> f32 {
        self.space.sea().map_or(0.0, |sea| sea.water(at).height)
    }

    /// The rogue wave or whirlpool of the sea (`O+736188`), when the world
    /// has waves.
    pub fn special(&self) -> Option<&sw_core::waves::Special> {
        self.space.sea().map(|sea| &sea.special)
    }

    pub fn special_mut(&mut self) -> Option<&mut sw_core::waves::Special> {
        self.space.sea_mut().map(|sea| &mut sea.special)
    }

    /// The sea's tick (`O+522420`): the network tick of its last advance.
    pub fn sea_tick(&self) -> u32 {
        self.space.sea().map_or(0, sw_core::waves::Ocean::tick)
    }

    /// The scale of the waves at a place (`sub_1401D3580`): 1 while the
    /// map of it is not known (`weather_waves.md` 2.5).
    pub fn wave_scale(&self, at: [f64; 3]) -> f32 {
        self.space.sea().map_or(sw_core::waves::WAVE_SCALE, |sea| sea.scale_at(at[0], at[2]))
    }

    /// The game's data, when there is one.
    pub fn rom(&self) -> Option<&std::path::Path> {
        self.rom.as_deref()
    }

    /// What the sensors are told of the world beyond the physics: the
    /// clock and where the players are, to be set before each tick.
    pub fn board_mut(&mut self) -> &mut Board {
        &mut self.board
    }

    pub fn board(&self) -> &Board {
        &self.board
    }

    /// Gives the world the sea of a world with this seed, its waves first
    /// driven by `params` (event 138's three values): from now on bodies
    /// float on its waves and every question for the water's height is
    /// answered from them (`sw_core::waves`).
    ///
    /// The waves are scaled over the world by the map the original makes
    /// from the world's island tiles when the world is made or loaded
    /// (`sub_140485E40`, `sw_core::waves::WaveScale`): a tenth of their
    /// height at an island, all of it 6 km away. Clients draw them scaled
    /// by the map they make from event 67's islands, the same tiles. So
    /// the islands are read here, before the first tick (without the
    /// game's files there are none, and the waves are full everywhere).
    pub fn set_sea(&mut self, seed: u32, params: [f32; 3]) {
        let mut ocean = sw_core::waves::Ocean::new(seed);
        ocean.set_params(params);
        let scale = self.islands_now().map(|islands| std::sync::Arc::new(sw_core::waves::WaveScale::of_host(islands.iter().map(|&(x, y, _)| (x, y)))));
        ocean.set_scale(scale);
        self.space.set_sea(Some(ocean));
    }

    /// Turns the original's water and air forces on the hulls' faces on or
    /// off (`sw_core::space::SKIN_FORCES`, `sw_core::skin`).
    pub fn set_skin_forces(&mut self, on: bool) {
        self.space.set_skin_forces(on);
    }

    /// The weather's wind at sea level, m/s along x and z
    /// (`sw_core::space::Space::set_wind`).
    pub fn set_wind(&mut self, wind: [f32; 2]) {
        self.space.set_wind(wind);
    }

    /// The ocean's wind now (`O+49168`, m/s along x and z), when there is a
    /// sea of waves.
    pub fn sea_wind(&self) -> Option<[f32; 2]> {
        self.space.sea().map(sw_core::waves::Ocean::wind)
    }

    /// The weather with its tornadoes, for the wind they add at each
    /// body (`sw_core::space::Space::set_tornadoes`); none while it has
    /// none.
    pub fn set_tornadoes(&mut self, weather: &sw_core::weather::Weather) {
        self.space.set_tornadoes((!weather.tornadoes.is_empty()).then(|| weather.clone()));
    }

    /// The game's weather as the world step finds it, of which every
    /// body's wind is sampled at the body, for the parts and the faces
    /// alike (`sw_core::space::Space::set_weather`); `None` goes back to
    /// the flat wind of [`Physics::set_wind`].
    pub fn set_weather(&mut self, weather: Option<&sw_core::weather::Weather>) {
        self.space.set_weather(weather.cloned());
    }

    /// The weather the bodies' wind is sampled of ([`Physics::set_weather`]).
    pub fn body_weather(&self) -> Option<&sw_core::weather::Weather> {
        self.space.weather()
    }

    /// Takes the waves away: a flat sea at 0 from now on, whatever the
    /// weather (for tests of what drives a boat, not of the sea).
    pub fn flat_sea(&mut self) {
        self.space.set_sea(None);
    }

    /// One tick of the sea, before the vehicles' logic and the step: the
    /// weather's wind for its waves (event 138's values) and the network
    /// tick, whose time the waves are of (`weather_waves.md` 2.3).
    pub fn sea_step(&mut self, params: [f32; 3], tick: u32) {
        if let Some(sea) = self.space.sea_mut() {
            sea.set_params(params);
            sea.advance(tick);
        }
    }

    fn index_rigid(&mut self) {
        self.rigid.clear();
        self.places.vehicles.clear();
        self.places.pieces.clear();
        self.vehicle_parts = 0;
        self.board.owners.clear();
        self.index_from(0);
    }

    /// The same when only the vehicles from this place on are new.
    fn index_from(&mut self, first: usize) {
        self.part_bodies.truncate(self.vehicle_parts);
        #[cfg(test)]
        {
            self.indexed += self.bodies.len() - first;
        }
        for (at, body) in self.bodies.iter().enumerate().skip(first) {
            self.places.vehicles.entry(body.vehicle).or_insert(at);
            for (piece, p) in body.pieces.iter().enumerate() {
                self.places.pieces.insert(p.id, self.rigid.len());
                self.rigid.push((at, piece));
            }
            self.part_bodies.extend(body.parts.bodies());
            // Every body of a vehicle carries an owner record with the
            // vehicle's id, its parts' too (`parts::Placed::vehicle_kind_bodies`).
            self.board.owners.extend(body.ids.iter().copied().chain(body.parts.bodies()).map(|id| (id, body.vehicle)));
        }
        self.vehicle_parts = self.part_bodies.len();
        // A fallen tree gives under a wheel as a part's body does.
        self.part_bodies.extend(self.trees.trunks());
    }

    /// Consume class 2's pending blade-body rebuild after its logic step.
    /// The part arrays and all body-ID indexes must change together because
    /// wheel rays and the hard-contact callback identify these bodies by ID.
    fn rebuild_blades(&mut self, at: usize, vehicle: &mut Vehicle) {
        let Some(logic) = vehicle.logic.as_mut() else { return };
        let bullet = self.space.is_bullet();
        let changed = {
            let body = &mut self.bodies[at];
            let rebuilt = parts::rebuild_blades(
                &mut self.space,
                &mut body.parts,
                &body.pieces,
                &body.piece_of,
                logic.drive_mut(),
                &vehicle.definition.weights,
                bullet,
            );
            if rebuilt {
                body.ids.truncate(body.pieces.len());
                body.ids.extend(body.parts.bodies());
                body.ids.extend(body.bogies.bodies());
            }
            rebuilt
        };
        if changed {
            self.index_rigid();
        }
    }

    /// Takes a vehicle into the simulation. Returns whether it was taken:
    /// one that was not weighed has no hull and stays where it is put.
    pub fn add(&mut self, vehicle: &mut Vehicle) -> bool {
        let _z = sw_core::prof::zone(sw_core::prof::Zone::Add);
        // Message 18 is told from where it is put until the world has
        // stepped it.
        vehicle.last_poses = None;
        self.board.drop_beacons(vehicle.id);
        let Some(hull) = vehicle.definition.hull.clone() else { return false };
        {
            let _z = sw_core::prof::zone(sw_core::prof::Zone::AddGround);
            self.want_ground(vehicle.transform.pos);
        }
        let bullet = self.space.is_bullet();
        let fixed = vehicle.definition.is_static;
        let bodies = vehicle.definition.bodies.len();
        let timed = sw_core::prof::zone(sw_core::prof::Zone::AddBodies);
        let wheels = piece_wheels(vehicle.logic.as_ref(), &hull, vehicle.definition.assembly.as_deref(), bullet);
        // The pieces' shapes made when the vehicle was read, when they were
        // made for these hulls and wheels (`sw_core::space::PieceShapes`).
        let ahead: Vec<Option<&sw_core::space::PieceShapes>> = (0..wheels.len()).map(|p| vehicle.definition.shapes.piece(p)).collect();
        let body = match vehicle.definition.assembly.clone() {
            // Bodies that move each on their own, joined by their joints.
            Some(assembly) => {
                let piece_of = assembly.piece_of.clone();
                let worlds: Vec<Wheels> = wheels.iter().map(PieceWheels::wheels).collect();
                let placed = self.space.add_assembly_ahead(&assembly, vehicle.transform.pos, vehicle.transform.rot, fixed, &worlds, &ahead);
                // The groups of pieces that joints and winches join - the
                // bodies of one vehicle of the original, which is all of a
                // vehicle cut as its spawn cuts (`sw_core::cut`) - and what
                // each weighs after the mass-ratio rule (`L+48[g]`, the
                // summed final mass of the group's bodies, `sub_1403CF170`).
                let mut set: Vec<usize> = (0..assembly.pieces.len()).collect();
                let root = |set: &[usize], mut at: usize| {
                    while set[at] != at {
                        at = set[at];
                    }
                    at
                };
                for ends in assembly.links.iter().map(|l| l.pieces).chain(assembly.ropes.iter().map(|r| r.1)) {
                    let (a, b) = (root(&set, ends[0]), root(&set, ends[1]));
                    set[a.max(b)] = a.min(b);
                }
                let mut weighs = vec![0.0; assembly.pieces.len()];
                for (p, piece) in assembly.pieces.iter().enumerate() {
                    weighs[root(&set, p)] += piece.mass;
                }
                let pieces = placed
                    .pieces
                    .iter()
                    .zip(&assembly.pieces)
                    .enumerate()
                    .map(|(p, (id, piece))| Piece {
                        id: *id,
                        centre: piece.hull.centre,
                        // What the original's object weighs (`obj+8`): the
                        // body's final mass after the mass-ratio rule,
                        // `body+1836` (`read_body_build.md`: the object is
                        // made with it; `joints.md`: `set_mass(.., body+1836)`),
                        // not its components' sum - what a wing's strength
                        // (`read_aero.md` 5.1), a compartment's divisor and a
                        // wheel's contact go by.
                        mass: piece.mass,
                        gravity: piece.gravity,
                        fixed: fixed && piece.bodies.contains(&0),
                        group: weighs[root(&set, p)],
                    })
                    .collect();
                let mut joints = vec![None; placed.joints.iter().map(|(pair, _)| pair + 1).max().unwrap_or(0)];
                for (pair, id) in placed.joints {
                    joints[pair] = Some(id);
                }
                let links = assembly.links.iter().map(|l| l.pieces).collect();
                Body { vehicle: vehicle.id, pieces, ids: placed.pieces.clone(), piece_of, joints, links, parts: parts::Placed::default(), told_wheels: Vec::new(), welds: Vec::new(), magalls: Vec::new(), pads: Vec::new(), bogies: rails::Bogies::default(), held: false, moving: true }
            }
            None => {
                let world = wheels[0].wheels();
                // As the mass-ratio rule leaves it with its extra masses.
                let (id, mass) = match vehicle.definition.weights.body {
                    Some((mass, gravity)) => {
                        let weight = sw_core::space::Weight { mass, gravity, iterations: 0 };
                        (self.space.add_piece_ahead(&hull, vehicle.transform.pos, vehicle.transform.rot, fixed, world, weight, ahead[0]), mass)
                    }
                    None => (self.space.add_vehicle_ahead(&hull, vehicle.transform.pos, vehicle.transform.rot, fixed, world, ahead[0]), hull.mass),
                };
                let piece = Piece { id, centre: hull.centre, mass, gravity: 1.0, fixed, group: mass };
                Body {
                    vehicle: vehicle.id,
                    pieces: vec![piece],
                    ids: vec![id],
                    piece_of: vec![0; bodies],
                    joints: Vec::new(),
                    links: Vec::new(),
                    parts: parts::Placed::default(),
                    told_wheels: Vec::new(),
                    welds: Vec::new(),
                    magalls: Vec::new(),
                    pads: Vec::new(),
                    bogies: rails::Bogies::default(),
                    held: false,
                    moving: true,
                }
            }
        };
        let mut body = body;
        drop(timed);
        let timed = sw_core::prof::zone(sw_core::prof::Zone::AddParts);
        // A vehicle loaded again: its bodies where its state file has them,
        // moving as they did (`sub_1404E45B0`: the state read with flags 6,
        // then each rigid body moved by the record's transform times the
        // inverse of the one read, 0x1404E4FB0 ..), before its parts are
        // put on them.
        let reloaded = vehicle.streamed.saved.take().map(|saved| saved.put_at(&vehicle.transform));
        for (piece, kept) in reloaded.iter().flat_map(|saved| body.pieces.iter().zip(&saved.pieces)) {
            self.put_body(piece.id, kept);
        }
        if let Some(logic) = vehicle.logic.as_ref().filter(|logic| parts::any(logic.moving(), logic.drive(), bullet)) {
            let ropes = vehicle.definition.assembly.as_ref().map_or(&[][..], |a| &a.ropes[..]);
            body.parts = parts::place(&mut self.space, &body.pieces, &body.piece_of, logic.moving(), ropes, logic.drive(), &vehicle.definition.weights);
            let more: Vec<BodyId> = body.parts.bodies().collect();
            body.ids.extend(more);
        }
        // Its train bogies, each a box on a hinge (`rails`; host only).
        if let Some(logic) = vehicle.logic.as_ref().filter(|logic| !logic.rail_wheels().is_empty()) {
            body.bogies = rails::place(&mut self.space, &body.pieces, &body.piece_of, logic.rail_wheels());
            let more: Vec<BodyId> = body.bogies.bodies().collect();
            body.ids.extend(more);
        }
        // The parts' own bodies too, once their joints are made.
        if let (Some(saved), Some(logic)) = (&reloaded, vehicle.logic.as_mut()) {
            for (kind, index, kept) in &saved.parts.bodies {
                let index = *index as usize;
                let id = if *kind == crate::streamer::PartKind::Bogie { body.bogies.body(index) } else { body.parts.body(*kind, index) };
                if let Some(id) = id {
                    self.put_body(id, kept);
                }
            }
            parts::put_back(&mut self.space, &body.parts, &saved.parts.ropes, logic.moving_mut());
        }
        // A vehicle that flies gets the air's slowing and the gravity of
        // its height (`sw_core::space::Space::set_flying`).
        if vehicle.logic.as_ref().is_some_and(|logic| logic.drive().flies()) {
            for id in body.ids() {
                self.space.set_flying(id, true);
            }
        }
        for id in body.ids() {
            self.space.set_owner(id, vehicle.payer());
        }
        self.bodies.push(body);
        self.index_from(self.bodies.len() - 1);
        self.place_magalls(self.bodies.len() - 1, vehicle);
        drop(timed);
        let timed = sw_core::prof::zone(sw_core::prof::Zone::AddFirst);
        let first_spawn = vehicle.first_spawn;
        // sub_1403C8E40 samples sub_1402251E0 at each body's origin
        // only for the original record's one-time is_first_spawn flag.
        if vehicle.first_spawn {
            self.ask_for_rods(vehicle);
            let frames = self.body_frames(self.bodies.len() - 1);
            let temperatures: Vec<f32> = frames.iter().map(|frame| {
                let at = frame.centre;
                sw_core::logic::sensor::temperature(
                    self.board.weather.field(at[0], at[2]),
                    self.space.water_height(at[0], at[2]),
                    at,
                )
            }).collect();
            // The loader's temperatures (`sub_1403C8E40`) come before the
            // state file is read back, which sets them as they were: only a
            // vehicle without one starts from the weather's.
            if reloaded.is_none() {
                vehicle.initialize_temperature(&temperatures);
            }
            vehicle.initialize_compartment_air();
            // sub_1404E45B0, also only for is_first_spawn (the spawn
            // record's +69, add_vehicle's byte 214): coal into hoppers and
            // ducts, fuel into fuel rods.
            if let Some(logic) = vehicle.logic.as_mut() {
                logic.fill_resources();
            }
            self.frames = frames;
            vehicle.first_spawn = false;
        }
        drop(timed);
        let _timed = sw_core::prof::zone(sw_core::prof::Zone::AddIndex);
        self.connections.add(vehicle);
        if let Some(body) = self.bodies.last() {
            self.ropes.add(vehicle, body, first_spawn, &mut self.space);
        }
        true
    }

    /// A vehicle put into the world for the first time: each rod storage
    /// with `spawn_rod` asks for a rod (`sub_1403CD6E0`, request 107 on the
    /// server's own queue).
    fn ask_for_rods(&mut self, vehicle: &Vehicle) {
        let Some(logic) = vehicle.logic.as_ref() else { return };
        for (_, part, kind, _, rig) in logic.misc().rigs() {
            if kind == oil_rig::STORAGE && rig.spawn_rod {
                self.rigs.requests.push(oil_rig::RodRequest::Storage { vehicle: vehicle.id, body: part.body, voxel: part.voxel });
            }
        }
    }

    /// For diagnosis: the spin (world, rad/s) and centre of every rigid
    /// body of a vehicle - its pieces, then its parts' (blades last).
    #[cfg(test)]
    pub(crate) fn spins(&self, vehicle_id: u32) -> Vec<([f64; 3], [f64; 3])> {
        let Some(body) = self.places.of(vehicle_id).map(|at| &self.bodies[at]) else { return Vec::new() };
        body.ids().filter_map(|id| self.space.frame(id)).map(|f| (f.spin, f.centre)).collect()
    }

    /// Each body of a vehicle (pieces, then parts): its mass and inertia
    /// diagonal as Bullet holds them.
    #[cfg(test)]
    pub(crate) fn inertias(&self, vehicle_id: u32) -> Vec<Option<(f64, [f64; 3])>> {
        let Some(body) = self.places.of(vehicle_id).map(|at| &self.bodies[at]) else { return Vec::new() };
        body.ids().map(|id| self.space.bullet_inertia(id)).collect()
    }

    /// Whether each body of a vehicle (pieces, then parts) is asleep.
    #[cfg(test)]
    pub(crate) fn asleep(&self, vehicle_id: u32) -> Vec<bool> {
        let Some(body) = self.places.of(vehicle_id).map(|at| &self.bodies[at]) else { return Vec::new() };
        body.ids().filter_map(|id| self.space.frame(id)).map(|f| f.asleep).collect()
    }

    /// A vehicle gone for good, not only let go by the streamer: its rope
    /// records, those of scripts too, and its transponders go with it, its
    /// number is not used again.
    pub fn forget(&mut self, vehicle_id: u32) {
        self.forget_all(&[vehicle_id]);
    }

    /// The same of all of these.
    pub fn forget_all(&mut self, vehicles: &[u32]) {
        self.remove_all(vehicles);
        for &vehicle_id in vehicles {
            self.ropes.forget(vehicle_id);
            self.board.drop_beacons(vehicle_id);
        }
    }

    pub fn remove(&mut self, vehicle_id: u32) {
        self.remove_all(&[vehicle_id]);
    }

    /// Takes these vehicles out, one after the other.
    pub fn remove_all(&mut self, vehicles: &[u32]) {
        let mut gone = Vec::new();
        if vehicles.len() > 1 {
            let bodies: Vec<BodyId> = vehicles.iter().filter_map(|v| self.places.of(*v)).flat_map(|at| self.bodies[at].ids()).collect();
            self.space.forget_pairs(&bodies);
        }
        for &vehicle_id in vehicles {
            self.set_age(vehicle_id, 0);
            self.connections.remove(vehicle_id, &mut self.space);
            // Its oil rig parts let go of their rods (`sub_1404521B0`'s side).
            self.rigs_forget(vehicle_id);
            self.ropes.remove(vehicle_id, &mut self.space);
            self.board.keep_beacons(vehicle_id);
            let Some(at) = self.places.vehicles.remove(&vehicle_id) else { continue };
            self.drop_magalls(at);
            for weld in self.bodies[at].welds.drain(..).flatten() {
                self.space.remove_joint(weld);
            }
            for id in self.bodies[at].ids() {
                self.space.remove(id);
            }
            gone.push(at);
        }
        if gone.is_empty() {
            return;
        }
        gone.sort_unstable();
        let (mut at, mut next) = (0, gone.iter().peekable());
        self.bodies.retain(|_| {
            at += 1;
            next.next_if(|gone| **gone == at - 1).is_none()
        });
        self.index_rigid();
    }

    /// What a vehicle's state file keeps of its rigid bodies: its pieces'
    /// (`physics` of each body, `sub_1403C82B0` with flags 2) and its
    /// parts', not yet through text ([`crate::streamer::Saved::written`]).
    /// `None` for a vehicle not in the world.
    pub fn bodies_to_keep(&self, vehicle_id: u32) -> Option<(Vec<crate::streamer::Piece>, crate::streamer::Parts)> {
        self.places.of(vehicle_id).map(|at| self.kept_of(&self.bodies[at]))
    }

    /// The same of every vehicle in the world.
    pub fn all_bodies_to_keep(&self) -> impl Iterator<Item = (u32, (Vec<crate::streamer::Piece>, crate::streamer::Parts))> + '_ {
        self.bodies.iter().map(|body| (body.vehicle, self.kept_of(body)))
    }

    fn kept_of(&self, body: &Body) -> (Vec<crate::streamer::Piece>, crate::streamer::Parts) {
        let of = |id: BodyId| {
            let f = self.space.frame(id)?;
            Some(crate::streamer::Piece { centre: f.centre, rotation: f.rotation, velocity: f.velocity.map(|v| v as f32), spin: f.spin.map(|v| v as f32) })
        };
        let bogies = body.bogies.boxes.iter().enumerate().filter_map(|(i, made)| Some((crate::streamer::PartKind::Bogie, i as u32, made.as_ref()?.0)));
        let bodies = body.parts.kept_bodies().chain(bogies).filter_map(|(kind, index, id)| Some((kind, index, of(id)?))).collect();
        (body.pieces.iter().filter_map(|p| of(p.id)).collect(), crate::streamer::Parts { bodies, ropes: body.parts.kept_ropes(&self.space) })
    }

    /// How fast a vehicle's heaviest piece moves (the body `L+660`'s
    /// rigid body), for the streamer's boxes; zero for one not in the
    /// world. The first of equal ones.
    pub fn heaviest_speed(&self, vehicle_id: u32) -> [f64; 3] {
        let Some(body) = self.places.of(vehicle_id).map(|at| &self.bodies[at]) else { return [0.0; 3] };
        let mut heaviest: Option<&Piece> = None;
        for p in &body.pieces {
            if heaviest.map_or(true, |h| p.mass > h.mass) {
                heaviest = Some(p);
            }
        }
        heaviest.and_then(|p| self.space.frame(p.id)).map_or([0.0; 3], |f| f.velocity.map(|v| f64::from(v as f32)))
    }

    /// Puts a body where a state file has it, going as it did.
    fn put_body(&mut self, id: BodyId, kept: &crate::streamer::Piece) {
        self.space.set_frame(id, kept.centre, kept.rotation, kept.velocity.map(f64::from), kept.spin.map(f64::from));
    }

    /// The body of a vehicle: the one at `next` when the vehicles come in
    /// the order they were taken in, which they do unless one was put in
    /// between; looked for otherwise.
    fn body_of(&self, next: usize, vehicle_id: u32) -> Option<usize> {
        match self.bodies.get(next) {
            Some(body) if body.vehicle == vehicle_id => Some(next),
            _ => self.places.of(vehicle_id),
        }
    }

    /// Where each body of a vehicle is (the origins of their grids), as
    /// its parts are handed them; `None` for one not in the world.
    pub(crate) fn frames_of(&mut self, vehicle_id: u32) -> Option<Vec<BodyFrame>> {
        let at = self.body_of(0, vehicle_id)?;
        Some(self.body_frames(at))
    }

    /// The sea's patch over a box of the world (`sub_140209C70`), or none
    /// above the highest any water stands or without a sea.
    pub(crate) fn sea_patch(&self, low: [f64; 3], high: [f64; 3]) -> Option<sw_core::waves::Patch> {
        sea_patch(&self.space, low, high)
    }

    /// What this tick's sonars hear and what their pings come back from:
    /// each only when a sonar of some vehicle is going to ask for it.
    fn collect_for_sonars(&mut self, vehicles: &[Vehicle]) {
        for list in &mut self.board.sonar_bodies {
            list.clear();
        }
        let wants = vehicles.iter().filter_map(|v| v.logic.as_ref()).map(|l| l.sonars_want());
        let (listens, pings) = wants.fold((false, false), |all, one| (all.0 || one.0, all.1 || one.1));
        if listens {
            self.collect_acoustic_sources(vehicles);
        }
        if pings {
            self.collect_for_pings();
        }
    }

    fn collect_for_pings(&mut self) {
        let lists = &mut self.board.sonar_bodies;
        // The vehicles' own bodies are compounds (`sub_140106DD0`), in the
        // vehicles' order.
        for body in &self.bodies {
            lists[COMPOUNDS].extend(body.pieces.iter().filter(|p| !p.fixed).map(|p| SonarBody::Of(body.vehicle, p.id)));
            body.parts.sonar_bodies(body.vehicle, lists);
            lists[BOXES].extend(body.bogies.bodies().map(|id| SonarBody::Of(body.vehicle, id)));
        }
        self.movables.sonar_bodies(lists);
        self.characters.sonar_bodies(lists);
        for a in self.animals.iter() {
            a.sonar_bodies(lists);
        }
        for c in self.creatures.iter() {
            c.sonar_bodies(lists);
        }
        // (A crab is a box in the original, which only matters to which of
        // two echoes from one way takes the other.)
        lists[CAPSULES].extend(self.board.fish.iter().map(|&(id, at)| SonarBody::Fish(id, at)));
    }

    /// Everything a ping can come back from.
    #[cfg(test)]
    pub(crate) fn pinged(&mut self) -> Vec<sw_core::logic::sensor::Target> {
        self.board.sonar_bodies.iter_mut().for_each(Vec::clear);
        self.collect_for_pings();
        let looking = Looking { space: &self.space, board: &self.board, own: &[], piece_of: &[], vehicle: 0, wind_seen: Default::default(), out: Default::default() };
        let mut found = Vec::new();
        sw_core::logic::sensor::Sensing::sonar_targets(&looking, &mut |t| found.push(*t));
        found
    }

    /// All vehicles' step A runs before any step B. The manager's list was
    /// cleared by `Board::turn`; jammer and sonar flags are those left by
    /// their previous step B (`sub_1403CE920`).
    fn collect_acoustic_sources(&mut self, vehicles: &[Vehicle]) {
        let mut next = 0;
        for vehicle in vehicles {
            let Some(at) = self.body_of(next, vehicle.id) else { continue };
            next = at + 1;
            let Some(logic) = vehicle.logic.as_ref() else { continue };
            for noise in logic.acoustic_sources() {
                let Some(piece_index) = self.bodies[at].piece_of.get(noise.body as usize) else { continue };
                let Some(piece) = self.bodies[at].pieces.get(*piece_index) else { continue };
                if let Some((centre, rotation)) = self.space.pose64(piece.id) {
                    // UNVERIFIED for a crank group on a piece of several
                    // bodies held stiffly: the centre is the piece's.
                    let origin = if noise.off_centre { [0.0; 3] } else { piece.centre };
                    self.board.sonar_sources.push(acoustic_source(noise.at, origin, centre, rotation, noise.strength));
                }
            }
        }
    }

    /// One tick of every vehicle's logic, before the world steps: the
    /// parts that drive ask the world what is around them and push on
    /// their vehicle's body for the step that follows. Returns what
    /// [`Vehicle::tick_logic`] has to tell of each. See the module's
    /// description for when a vehicle's drive is worked out at all.
    pub fn tick_logic(&mut self, vehicles: &mut [Vehicle], tick: u32) -> Vec<(Vec<u16>, Event)> {
        let _whole = sw_core::prof::zone(sw_core::prof::Zone::Logic);
        let before = sw_core::prof::zone(sw_core::prof::Zone::LogicBefore);
        let mut told = Vec::new();
        let mut next = 0;
        self.players.begin(vehicles, |v| Some((v.payer(), v.logic.as_mut()?)));
        self.ensure_rails(vehicles);
        self.pass_connections(vehicles);
        self.pass_docks(vehicles);
        // What the Mag-Alls' ghosts overlapped and their sockets applied in
        // the last step (`magall`).
        let mut sensed = 0;
        for vehicle in vehicles.iter_mut() {
            let Some(at) = self.body_of(sensed, vehicle.id) else { continue };
            sensed = at + 1;
            self.sense_magalls(at, vehicle);
        }
        self.board.turn(tick);
        if !self.board.wishes.is_empty() {
            self.pass_wishes(vehicles);
        }
        self.collect_for_sonars(vehicles);
        self.collect_hazards(vehicles, tick);
        // The oil rigs' parts and the world's drill rods, before the parts'
        // own ticks (`oil_rig`).
        self.rigs_before(vehicles);
        if vehicles.iter().any(|v| v.logic.as_ref().is_some_and(|l| l.radars())) {
            self.collect_targets();
        }
        if vehicles.iter().any(|v| v.logic.as_ref().is_some_and(|l| l.counts_people())) {
            self.collect_persons(vehicles);
        }
        drop(before);
        // Each vehicle in turn: what its tick needs worked out, its tick,
        // then what follows from it in the world. With threads, a run of
        // vehicles that nothing in the loop joins is ticked side by side
        // (`tick_batch`) and comes out as one after another.
        let threads = logic_threads();
        let groups = if threads > 1 { self.joined_groups(vehicles) } else { Vec::new() };
        if threads > 1 && !self.logic_pairs.is_empty() {
            self.logic_pairs.retain(|_, at| tick.wrapping_sub(*at) < PAIRS_KEPT);
        }
        let mut k = 0;
        while k < vehicles.len() {
            if threads > 1 {
                k = self.tick_batch(vehicles, k, &groups, tick, &mut next, &mut told, threads);
                continue;
            }
            let vehicle = &mut vehicles[k];
            k += 1;
            let Some(plan) = self.plan_logic(vehicle, tick, &mut next) else { continue };
            self.connections.before_tick(vehicle);
            let (said, left) = self.vehicle_tick(vehicle, tick, &plan);
            told.extend(said);
            self.board.take_in(left);
            let _timed = sw_core::prof::zone(sw_core::prof::Zone::LogicPush);
            self.connections.after_tick(vehicle);
            self.after_logic(vehicle, plan);
        }
        self.late_pass(vehicles);
        self.pads_tick(vehicles);
        // The custom doors' panels: shut or apart, welded or not
        // (`welds`).
        let _after = sw_core::prof::zone(sw_core::prof::Zone::LogicAfter);
        let mut next = 0;
        for vehicle in vehicles.iter_mut() {
            let Some(at) = self.body_of(next, vehicle.id) else { continue };
            next = at + 1;
            told.extend(self.work_magalls(at, vehicle).into_iter().map(|event| (Vec::new(), event)));
            told.extend(self.weld_doors(at, vehicle).into_iter().map(|event| (Vec::new(), event)));
        }
        // The ropes' tick, after every vehicle's logic (`sub_140433E50`
        // from the world's tick `sub_1404F34E0`).
        let ropes = sw_core::prof::zone(sw_core::prof::Zone::Ropes);
        let weather = &self.board.weather;
        let rooms = if self.ropes.any() { self.rooms(vehicles) } else { Default::default() };
        self.ropes.tick(vehicles, &mut self.space, &rooms, &|at| weather.wind_at(at));
        drop(ropes);
        // The stores connections share between vehicles are paid back.
        self.settle_connections(vehicles);
        // The electric links of ropes between two vehicles, as the ropes
        // now want them (step B's `+472` with a partner of another vehicle).
        let wanted = self.ropes.electric(vehicles);
        if !wanted.is_empty() || self.connections.has_rope_electric() {
            self.connections.sync_rope_electric(vehicles, &wanted);
        }
        // The world's rails, after every vehicle's logic (`sub_140458460`
        // 0x14045894B: `sub_1403D7990` for each vehicle).
        self.rail_pass(vehicles, &mut told);
        // A drill driver turns its rod at the speed its tick gave it.
        self.rigs_after(vehicles);
        told
    }

    /// What one vehicle's logic tick needs worked out first, in the
    /// vehicles' order (the original loop's head): `None` for a vehicle
    /// without logic. A vehicle at rest has its pushes held here.
    fn plan_logic(&mut self, vehicle: &mut Vehicle, tick: u32, next: &mut usize) -> Option<Plan> {
        if let Some(logic) = vehicle.logic.as_mut() {
            logic.drive_mut().rules = self.board.rules;
        }
        let logic = vehicle.logic.as_ref()?;
        let at = self.body_of(*next, vehicle.id);
        if let Some(at) = at {
            *next = at + 1;
        }
        // A vehicle the world moves: not one that is fixed, nor one
        // that flies the test circle.
        let body = at.filter(|at| self.bodies[*at].moves() && vehicle.circles.is_none());
        let look = logic.drive().is_bodily() && tick.wrapping_add(vehicle.id) % LOOK_PERIOD_TICKS == 0
            || self.oil_reaches(vehicle, logic);
        let stir = body.is_some_and(|at| self.bodies[at].moving || look);
        let due = logic.drive_due(stir);
        let Some(full) = body.filter(|_| due) else {
            // Not in the world, or at rest: nothing is asked of the
            // world, and what was last pushed stands.
            if let Some(at) = body.filter(|at| !self.bodies[*at].held) {
                for id in self.bodies[at].ids() {
                    self.space.hold(id);
                }
                self.bodies[at].held = true;
            }
            // Its sensors still read where its body is; compartments
            // also advance before the parts, even if the drive is not
            // due. Fixed vehicles likewise need their world frame: an
            // altimeter or GPS on a base reads its place from the first
            // tick in the original (read_drive_logic.md 3.8).
            // The original also samples each compartment every tick,
            // including fixed bodies and moving bodies at rest
            // (`sub_1403AE9C0`, before the component loop).
            // A weapon fires from where its body is, at rest too, and a
            // nozzle sprays from there. A fixed one's pipes open where they
            // are.
            let sensed = at.filter(|_| {
                let fluids = &logic.drive().fluids;
                vehicle.circles.is_none()
                    && (logic.senses() || logic.has_weapons() || fluids.sprays() || !fluids.compartments.is_empty() || body.is_none() && fluids.opens_outside())
            });
            let frames = sensed.map(|at| self.body_frames(at));
            return Some(Plan { at, full: None, frames, stir });
        };
        self.bodies[full].held = false;
        let frames = Some(self.body_frames(full));
        Some(Plan { at, full: Some(full), frames, stir })
    }

    /// Whether oil on the sea may come to the open pipes of a vehicle, which
    /// it does at rest too.
    pub(crate) fn oil_reaches(&self, vehicle: &Vehicle, logic: &sw_core::logic::Logic) -> bool {
        if self.board.spill.is_empty() || !logic.drive().fluids.opens_outside() {
            return false;
        }
        // Its box, and as much again for what swings on its joints.
        let bounds = vehicle.world_bounds();
        let reach = (0..3).map(|k| bounds.max[k] - bounds.min[k]).fold(0.0, f64::max);
        let (low, high) = (bounds.min.map(|v| v - reach), bounds.max.map(|v| v + reach));
        self.space.sea().is_some_and(|sea| low[1] <= sea.highest()) && self.board.spill.may_reach(low, high)
    }

    /// One vehicle's logic tick, which reads the world and changes only the
    /// vehicle: what it tells, and what its sensors left for the next tick.
    fn vehicle_tick(&self, vehicle: &mut Vehicle, tick: u32, plan: &Plan) -> (Vec<(Vec<u16>, Event)>, crate::sensing::Left) {
        let _timed = sw_core::prof::zone(sw_core::prof::Zone::LogicVehicle);
        #[cfg(test)]
        connection::tests::in_a_tick(vehicle.id);
        match (plan.full, plan.at, &plan.frames) {
            (Some(at), _, Some(frames)) | (None, Some(at), Some(frames)) => {
                let own = &self.bodies[at].ids;
                let looking = Looking { space: &self.space, board: &self.board, own, piece_of: &self.bodies[at].piece_of, vehicle: vehicle.id, wind_seen: Default::default(), out: Default::default() };
                let around = Around { space: &self.space, own, bodies: &self.bodies, rigid: &self.rigid, places: &self.places, parts: &self.part_bodies, looking };
                let stir = plan.full.is_some() && plan.stir;
                let said = vehicle.tick_logic_bodies(tick, Some((&frames[..], &around)), stir);
                (said, around.looking.out)
            }
            _ => (vehicle.tick_logic(tick, None::<(&BodyFrame, &Nowhere)>, false), Default::default()),
        }
    }

    /// What follows a vehicle's logic tick in the world, in the vehicles'
    /// order (the original loop's tail).
    /// Returns the class-41 wheels' balls it moved.
    fn after_logic(&mut self, vehicle: &mut Vehicle, plan: Plan) -> Vec<parts::Moved> {
        if let Some(frames) = plan.frames {
            self.frames = frames;
        }
        let Some(at) = plan.full else {
            self.weapon_fire(plan.at, vehicle);
            if let Some(at) = plan.at {
                self.rebuild_blades(at, vehicle);
            }
            return Vec::new();
        };
        self.weapon_fire(Some(at), vehicle);
        self.rebuild_blades(at, vehicle);
        // The class-4 wheels' tyres over what their ghosts overlapped.
        if let Some(logic) = vehicle.logic.as_ref() {
            let body = &mut self.bodies[at];
            if !body.parts.is_empty() {
                parts::slip(&mut self.space, &mut body.parts, &body.ids, &body.pieces, &body.piece_of, logic.moving());
                parts::skis(&mut self.space, &mut body.parts, &body.ids, &body.pieces, &body.piece_of, logic.moving());
            }
        }
        // What its tanks hold now weighs on its bodies where the
        // spawn's estimate stood (`sw_core::fluid::net::Fluids::weights`).
        if let Some(weights) = vehicle.logic.as_mut().and_then(|logic| logic.drive_mut().fluids.weights()) {
            let body = &self.bodies[at];
            for (piece, part) in body.pieces.iter().enumerate() {
                let carried: Vec<([f32; 3], f32)> = weights.iter().filter(|(b, _, _)| body.piece_of.get(*b as usize).copied().unwrap_or(0) == piece).map(|(_, at, n)| (*at, *n)).collect();
                self.space.set_carried(part.id, &carried);
            }
        }
        let Some(drive) = vehicle.logic.as_ref().map(|logic| logic.drive()) else { return Vec::new() };
        let body = &self.bodies[at];
        for (on, push) in drive.pushes_on_bodies() {
            let piece = body.piece_of.get(on as usize).copied().unwrap_or(0);
            self.space.push(body.pieces[piece].id, push.force.map(f64::from), push.at, push.wake);
        }
        for (ground, push) in drive.ground_pushes() {
            let ground = *ground;
            let hit = match ground {
                _ if ground & GROUND_OBJECT != 0 => None,
                _ if ground >= FIRST_PART => self.part_bodies.get((ground - FIRST_PART) as usize).copied(),
                _ => ground.checked_sub(FIRST_VEHICLE).and_then(|index| self.rigid.get(index as usize)).map(|&(other, piece)| self.bodies[other].pieces[piece].id),
            };
            if let Some(id) = hit {
                self.space.push(id, push.force.map(f64::from), push.at, push.wake);
            }
        }
        // What the joints' motors are to do now.
        if drive.ticked() && !body.joints.is_empty() {
            for joint in &drive.joints {
                if let Some(Some(id)) = body.joints.get(joint.pair as usize) {
                    let c = joint.state.command;
                    self.space.drive_joint(*id, c.on, f64::from(c.strength), f64::from(c.target), joint.wake);
                }
            }
            if let Some(logic) = vehicle.logic.as_mut() {
                logic.drive_mut().joints.iter_mut().for_each(|joint| joint.wake = false);
            }
        }
        // And those of its older wheels, doors and winches.
        let body = &mut self.bodies[at];
        let mut moved = Vec::new();
        if !body.parts.is_empty() {
            if let Some(logic) = vehicle.logic.as_mut() {
                parts::command(&mut self.space, &body.parts, logic.moving_mut());
                if logic.drive().ticked() {
                    parts::command_rotors(&mut self.space, &body.parts, logic.drive());
                    moved = parts::move_balls(&mut self.space, &mut body.parts, &body.pieces, &body.piece_of, logic.drive());
                }
            }
        }
        moved
    }

    /// For each vehicle, the first of the vehicles the loop joins to it
    /// through others or directly (`Connections::joined_pairs`: what
    /// `before_tick` hands one's tick to the next's): their ticks go in
    /// their order, on one thread ([`Physics::tick_batch`]).
    fn joined_groups(&self, vehicles: &[Vehicle]) -> Vec<usize> {
        let mut up: Vec<usize> = (0..vehicles.len()).collect();
        fn root(up: &mut [usize], mut i: usize) -> usize {
            while up[i] != i {
                up[i] = up[up[i]];
                i = up[i];
            }
            i
        }
        let index: sw_core::hash::HashMap<u32, usize> = vehicles.iter().enumerate().map(|(i, v)| (v.id, i)).collect();
        let infinite = |id: u32| index.get(&id).and_then(|&i| vehicles[i].logic.as_ref()).is_some_and(|l| l.drive().power.infinite);
        let launching = |(id, connector): (u32, u32)| index.get(&id).and_then(|&i| vehicles[i].logic.as_ref()).is_some_and(|l| l.connector_launches(connector));
        for (a, b) in self.connections.joined_pairs(infinite, launching) {
            if let (Some(&a), Some(&b)) = (index.get(&a), index.get(&b)) {
                let (ra, rb) = (root(&mut up, a), root(&mut up, b));
                // The first vehicle stays the group's name.
                if ra != rb {
                    up[ra.max(rb)] = ra.min(rb);
                }
            }
        }
        (0..vehicles.len()).map(|i| root(&mut up, i)).collect()
    }

    /// Whether what follows a vehicle's tick ([`Physics::after_logic`])
    /// moves something a later vehicle's tick can meet in the world that
    /// the batch does not hold its rays against: its tyres' and skis'
    /// ghosts when its drive is worked out, its blades when they are to be
    /// made again (a strike or a repair marked them, between the ticks).
    /// Its class-41 wheels' balls are held against the rays of the
    /// vehicles after it ([`Physics::tick_batch`]). Nothing else of the
    /// world changes in the loop that a vehicle's tick reads
    /// (`perf_plan.md` 5).
    fn moves_what_others_read(&self, vehicle: &Vehicle, plan: &Plan) -> bool {
        let Some(at) = plan.at else { return false };
        let parts = &self.bodies[at].parts;
        if plan.full.is_some() && parts.has_ghosts() {
            return true;
        }
        FIT_BLADE_BODIES.load(std::sync::atomic::Ordering::Relaxed)
            && vehicle.logic.as_ref().is_some_and(|logic| {
                let drive = logic.drive();
                drive.rotors.iter().any(|r| r.blade_state.rebuild) || drive.propellers.iter().any(|p| p.blade_state.rebuild)
            })
    }

    /// The vehicles from `start` ticked side by side, with the same results
    /// as one after another; returns where the batch ended.
    ///
    /// They are planned in order ([`Physics::plan_logic`]). The batch ends
    /// after a vehicle whose tick moves what another's tick can read
    /// ([`Physics::moves_what_others_read`]): the ones after it tick once
    /// that is done, as one after another. The vehicles of the batch that
    /// the loop joins ([`Physics::joined_groups`]) make a run that one
    /// thread ticks in their order, each between the hand-over of what the
    /// one before it left (`Connections::before_tick` / `after_tick`); a
    /// group's run is unbroken in a batch (one of its vehicles after another
    /// group's ends the batch), so a run that waits for a vehicle before it
    /// waits for a run handed out earlier. The runs go to `threads`
    /// threads in their order; what is drawn at random or numbered goes in
    /// the vehicles' order (`sw_script::turn`). Then, in the vehicles'
    /// order, what each told and left, and what follows its tick in the
    /// world ([`Physics::after_logic`]).
    #[allow(clippy::too_many_arguments)]
    fn tick_batch(&mut self, vehicles: &mut [Vehicle], start: usize, groups: &[usize], tick: u32, next: &mut usize, told: &mut Vec<(Vec<u16>, Event)>, threads: usize) -> usize {
        let _batch = sw_core::prof::zone(sw_core::prof::Zone::LogicBatch);
        let mut plans: Vec<Option<Plan>> = Vec::new();
        // Each group's run in the batch: its group, its first vehicle and
        // the one after its last.
        let mut runs: Vec<(usize, usize, usize)> = Vec::new();
        // The vehicles of the batch whose balls move this tick.
        let mut ball_movers: Vec<u32> = Vec::new();
        let mut end = start;
        while end < vehicles.len() && end - start < BATCH_MOST {
            let group = groups[end];
            if runs.last().is_some_and(|r| r.0 != group) && runs.iter().any(|r| r.0 == group) {
                break;
            }
            // A vehicle whose rays met the balls of one before it in a
            // batch lately ticks after that one's are moved.
            let id = vehicles[end].id;
            if ball_movers.iter().any(|m| self.logic_pairs.contains_key(&(*m, id))) {
                break;
            }
            let plan = self.plan_logic(&mut vehicles[end], tick, next);
            if let Some(p) = &plan {
                if p.full.is_some() && p.at.is_some_and(|at| self.bodies[at].parts.has_balls()) {
                    ball_movers.push(id);
                }
            }
            let ends = plan.as_ref().is_some_and(|p| self.moves_what_others_read(&vehicles[end], p));
            match runs.last_mut() {
                Some(run) if run.0 == group => run.2 = end + 1,
                _ => runs.push((group, end, end + 1)),
            }
            plans.push(plan);
            end += 1;
            if ends {
                break;
            }
        }
        let count = end - start;
        let mut results: Vec<Option<(Vec<(Vec<u16>, Event)>, crate::sensing::Left)>> = Vec::new();
        let helped = vehicles[start..end].iter().any(|v| v.logic.as_ref().is_some_and(|l| l.wants_help()));
        if runs.len() <= 1 && !helped {
            // One run: as ever, on this thread.
            for (k, plan) in plans.iter().enumerate() {
                let vehicle = &mut vehicles[start + k];
                results.push(plan.as_ref().map(|plan| {
                    self.connections.before_tick(vehicle);
                    let done = self.vehicle_tick(vehicle, tick, plan);
                    self.connections.after_tick(vehicle);
                    done
                }));
            }
        } else {
            let turns = sw_script::turn::Turns::new(count);
            let connections = std::sync::Mutex::new(std::mem::take(&mut self.connections));
            let slots: Vec<std::sync::Mutex<Option<&mut Vehicle>>> = vehicles[start..end].iter_mut().map(|v| std::sync::Mutex::new(Some(v))).collect();
            let done: Vec<std::sync::Mutex<Option<(Vec<(Vec<u16>, Event)>, crate::sensing::Left)>>> = (0..count).map(|_| std::sync::Mutex::new(None)).collect();
            let world = Shared(&*self);
            // What the zones on the other threads took, for this one's.
            let spent: std::sync::Mutex<Vec<sw_core::prof::Spent>> = std::sync::Mutex::new(Vec::new());
            let here = std::thread::current().id();
            /// A run whose vehicle panicked: the rest of it is done, so that
            /// nobody waits for them and the panic is passed on.
            struct Rest<'a>(&'a sw_script::turn::Turns, std::ops::Range<usize>);
            impl Drop for Rest<'_> {
                fn drop(&mut self) {
                    self.1.clone().for_each(|k| self.0.run_as(k, || ()));
                }
            }
            sw_core::workers::crew(threads, runs.len(), &|r| {
                let world = &world;
                let (_, from, to) = runs[r];
                let mut rest = Rest(&turns, from - start..to - start);
                while let Some(k) = rest.1.next() {
                    // Every vehicle takes its turn, one without logic
                    // too: the turns go on only past those done.
                    turns.run_as(k, || {
                        let (Some(plan), Some(vehicle)) = (&plans[k], slots[k].lock().unwrap_or_else(|e| e.into_inner()).take()) else { return };
                        let _side = sw_core::prof::zone(sw_core::prof::Zone::LogicSide);
                        connections.lock().unwrap_or_else(|e| e.into_inner()).before_tick(vehicle);
                        let result = world.0.vehicle_tick(vehicle, tick, plan);
                        connections.lock().unwrap_or_else(|e| e.into_inner()).after_tick(vehicle);
                        *done[k].lock().unwrap_or_else(|e| e.into_inner()) = Some(result);
                    });
                }
            }, &|| {
                if sw_core::prof::on() && std::thread::current().id() != here {
                    spent.lock().unwrap_or_else(|e| e.into_inner()).push(sw_core::prof::take_spent());
                }
            });
            for s in spent.into_inner().unwrap_or_else(|e| e.into_inner()).iter() {
                sw_core::prof::add_spent(s);
            }
            drop(slots);
            self.connections = connections.into_inner().unwrap_or_else(|e| e.into_inner());
            results = done.into_iter().map(|d| d.into_inner().unwrap_or_else(|e| e.into_inner())).collect();
        }
        let _timed = sw_core::prof::zone(sw_core::prof::Zone::LogicPush);
        // The balls the vehicles before moved, as `after_logic` goes on:
        // a vehicle that ticked one after another would have met them where
        // they were moved to, side by side it met them where they were. A
        // ray of its that passes neither place met nothing of them.
        let mut moved: Vec<(u32, parts::Moved)> = Vec::new();
        for (k, (plan, result)) in plans.into_iter().zip(results).enumerate() {
            let Some(plan) = plan else { continue };
            let id = vehicles[start + k].id;
            if let Some((said, left)) = result {
                if !moved.is_empty() {
                    for (from, to) in left.rays.borrow().iter() {
                        for (mover, m) in &moved {
                            if *mover != id && (passes(*from, *to, m.from, m.radius) || passes(*from, *to, m.to, m.radius)) {
                                self.logic_pairs.insert((*mover, id), tick);
                                LOGIC_MET_BALLS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            }
                        }
                    }
                }
                told.extend(said);
                self.board.take_in(left);
            }
            let balls = self.after_logic(&mut vehicles[start + k], plan);
            moved.extend(balls.into_iter().map(|m| (id, m)));
        }
        end
    }

    /// The world's rails, built from its tiles the first time a vehicle
    /// that uses them is in the world (`sw_core::rail`; the original
    /// builds them as it loads the tiles, `sub_1404868C0`).
    fn ensure_rails(&mut self, vehicles: &[Vehicle]) {
        if self.rails_built || !vehicles.iter().any(|v| v.logic.as_ref().is_some_and(|l| l.uses_rails())) {
            return;
        }
        self.rails_built = true;
        self.take_prepared();
        let (rails, count) = match self.rails_ready.take() {
            Some(ready) => ready,
            None => {
                let Some(rom) = &self.rom else { return };
                read_rails(rom, &self.tiles, &self.tile_order)
            }
        };
        self.board.rails = rails;
        self.notes.push((false, format!("rails: {} nodes, {} segments from {} tiles", self.board.rails.nodes.len(), self.board.rails.segments.len(), count)));
    }

    /// Gives the world rails of its own (tests), in place of its tiles'.
    pub fn set_rails(&mut self, rails: sw_core::rail::Rails) {
        self.board.rails = rails;
        self.rails_built = true;
    }

    /// The world's rails.
    pub fn rails(&self) -> &sw_core::rail::Rails {
        &self.board.rails
    }

    /// The rail junctions' switches the vehicles set, then each vehicle's
    /// train wheels on the rails (`rails::tick`).
    fn rail_pass(&mut self, vehicles: &mut [Vehicle], told: &mut Vec<(Vec<u16>, Event)>) {
        for vehicle in vehicles.iter_mut() {
            if let Some(logic) = vehicle.logic.as_mut() {
                for (node, on) in logic.take_rail_switches() {
                    self.board.rails.set_switch(node, on);
                }
            }
        }
        let mut next = 0;
        for vehicle in vehicles.iter_mut() {
            let Some(at) = self.body_of(next, vehicle.id) else { continue };
            next = at + 1;
            let Some(logic) = vehicle.logic.as_mut() else { continue };
            if logic.rail_wheels().is_empty() {
                continue;
            }
            let frames = self.body_frames(at);
            let body = &mut self.bodies[at];
            let vehicle_damage = self.board.rules.vehicle_damage;
            told.extend(rails::tick(&mut self.space, &mut body.bogies, &body.pieces, &body.piece_of, &frames, logic.rail_wheels_mut(), &self.board.rails, vehicle_damage, vehicle.id));
            self.frames = frames;
        }
    }

    /// The box around a vehicle's pieces in the world: the union of their
    /// bodies' boxes (`None` for a vehicle without bodies here). What
    /// `use_workbench` tests against the workbench's area: the original
    /// takes the union of its bodies' boxes in the vehicle's frame
    /// (`sub_1403D0310`) and tests that box turned with the vehicle; this
    /// box, in the world's axes, holds that one - for a turned vehicle a
    /// little more (UNVERIFIED by how much, at the area's edge).
    pub fn vehicle_box(&self, vehicle_id: u32) -> Option<([f64; 3], [f64; 3])> {
        let body = self.places.of(vehicle_id).map(|at| &self.bodies[at])?;
        let mut out: Option<([f64; 3], [f64; 3])> = None;
        for piece in &body.pieces {
            let Some((low, high)) = self.space.bounds(piece.id) else { continue };
            out = Some(match out {
                None => (low, high),
                Some((a, b)) => ([0, 1, 2].map(|k| a[k].min(low[k])), [0, 1, 2].map(|k| b[k].max(high[k]))),
            });
        }
        out
    }

    /// The bodies a radar can see (`sub_140722490` over the scene's
    /// object lists: every object with mass whose owner is not of kind 3,
    /// 5, 7 or 11): every piece of a vehicle the world moves (one that is
    /// fixed has no mass), and its parts' bodies of an owner of kind 1
    /// (not the blades, kind 5). Bodies at rest are in the lists as any
    /// other.
    fn collect_targets(&mut self) {
        use sw_core::logic::sensor::Target;
        let targets = &mut self.board.targets;
        targets.clear();
        for body in &self.bodies {
            let pieces = body.pieces.iter().filter(|p| !p.fixed).map(|p| p.id);
            for id in pieces.chain(body.parts.vehicle_kind_bodies()) {
                let vehicle = body.vehicle;
                let Some(f) = self.space.frame(id) else { continue };
                if !(f.mass > 0.0) {
                    continue;
                }
                let [below, above] = Target::REACH;
                let (under, over) = self.space.reaches(id, below, above).unwrap_or_else(|| Target::reaching(f.centre[1], f.centre[1]));
                targets.push(Target { vehicle, key: id.key(), centre: f.centre, mass: f.mass as f32, under, over });
            }
        }
        self.collect_people_targets();
    }

    /// Each body of a vehicle where its piece is: a frame for each body of
    /// the vehicle's document, in the room kept for it from tick to tick
    /// (to be handed back to `self.frames`).
    fn body_frames(&mut self, at: usize) -> Vec<BodyFrame> {
        let _timed = sw_core::prof::zone(sw_core::prof::Zone::LogicFrames);
        let mut piece_frames = std::mem::take(&mut self.piece_frames);
        let mut frames = std::mem::take(&mut self.frames);
        piece_frames.clear();
        frames.clear();
        let body = &self.bodies[at];
        piece_frames.extend(body.pieces.iter().map(|piece| self.frame(piece, piece.group).unwrap_or(STILL)));
        frames.extend(body.piece_of.iter().map(|piece| piece_frames.get(*piece).copied().unwrap_or(STILL)));
        if frames.is_empty() {
            frames.push(STILL);
        }
        self.piece_frames = piece_frames;
        frames
    }

    /// Where the origin of a vehicle's grid is as a piece of the vehicle
    /// carries it, how the piece is turned and how that point moves: what
    /// the parts of its drive on that piece count from. `group` is what
    /// the vehicle of the original the piece is part of weighs
    /// ([`Piece::group`]).
    fn frame(&self, piece: &Piece, group: f64) -> Option<BodyFrame> {
        let f = self.space.frame(piece.id)?;
        let motion = self.space.motion(piece.id, piece.centre)?;
        let velocity = self.space.velocity_at(piece.id, motion.position)?;
        // The body's own mass: UNVERIFIED for a piece of several bodies
        // held stiffly, whose mass is all of theirs.
        let frame = BodyFrame::new(motion.position, f.rotation, velocity.map(|v| v as f32), f.spin.map(|v| v as f32), group as f32);
        // The frame stands at the grid's origin; the body's centre of mass
        // from there.
        let com = self.space.mass_centre(piece.id).unwrap_or(f.centre);
        let mass_centre = [0, 1, 2].map(|i| (com[i] - motion.position[i]) as f32);
        Some(BodyFrame { body_mass: piece.mass as f32, gravity: (sw_core::space::GRAVITY * piece.gravity) as f32, carried: self.space.carried(piece.id), waters: self.space.waters(piece.id), mass_centre, ..frame })
    }

    /// One tick. The vehicles are moved to where their bodies are; returned
    /// is what the clients are to be told: every few ticks where the bodies
    /// of each vehicle that moves are, and once more when one has stopped.
    pub fn step(&mut self, vehicles: &mut [Vehicle], tick: u32) -> Vec<Event> {
        self.step_launch(vehicles, tick);
        self.step_finish(vehicles)
    }

    /// The first half of [`Physics::step`]: what goes before the world's
    /// step, and the step started (on its own thread under Bullet, as the
    /// original's at the end of its scene tick, `physics_overview.md` 1.4;
    /// [`sw_core::space::Space::step_launch`]). Whatever touches the world
    /// before [`Physics::step_finish`] waits for the step to land first.
    pub fn step_launch(&mut self, vehicles: &mut [Vehicle], tick: u32) {
        self.step_finish(vehicles);
        let _whole = sw_core::prof::zone(sw_core::prof::Zone::Step);
        let before = sw_core::prof::zone(sw_core::prof::Zone::StepBefore);
        if tick % TILES_PERIOD_TICKS == 0 {
            let moving = |v: &&Vehicle| self.places.of(v.id).is_some_and(|at| self.bodies[at].moving);
            let places: Vec<[f64; 3]> = vehicles.iter().filter(moving).map(|v| v.transform.pos).collect();
            // Where their speed takes them in a few seconds.
            let soon: Vec<[f64; 3]> = match self.rom {
                Some(_) => vehicles
                    .iter()
                    .filter(moving)
                    .filter_map(|v| {
                        let body = self.places.of(v.id).map(|at| &self.bodies[at])?;
                        let velocity = self.space.frame(body.pieces.first()?.id)?.velocity;
                        Some(std::array::from_fn(|k| v.transform.pos[k] + velocity[k] * AHEAD_SECONDS))
                    })
                    .collect(),
                None => Vec::new(),
            };
            // Characters that are no player's and animals stand on the
            // ground too, whether a vehicle is there or not.
            let others: Vec<[f64; 3]> = self.npc_places().chain(self.animal_places()).chain(self.creature_places()).collect();
            for place in places.iter().chain(&others) {
                self.want_ground(*place);
            }
            self.ground_for_movables();
            // The ground they will want soon, read ahead: near the edges,
            // and where they are going.
            if self.rom.is_some() {
                for place in places.into_iter().chain(soon).chain(others) {
                    self.ground_ahead(place);
                }
            }
        }
        // The receivers join first, then connectors let go and lock
        // before the world steps (`sub_140458460`: `sub_14045A130`, then
        // `sub_14045B0D0`).
        self.pair_receivers(vehicles);
        // The ropes the spawns' links made since the last tick (event 184).
        let mut told = self.ropes.take_told();
        told.extend(self.scan_connections(vehicles));
        told.extend(self.scan_docks(vehicles));
        // And the reactor parts, in the same scan of the original.
        told.extend(self.scan_reactors(vehicles));
        // The tools press what is in front of them and the coal vacuums
        // take in what is (`sub_1405E7B70`, after the vehicles' ticks).
        self.tool_pass(vehicles);
        told.extend(self.vacuum_pass(vehicles, tick));
        drop(before);
        {
            let _timed = sw_core::prof::zone(sw_core::prof::Zone::Space);
            // How high the water stands in the compartments others are in.
            let bodies = &self.bodies;
            let vehicles = &*vehicles;
            self.space.step_launch_in(&|id, index, room, frame| {
                let found = bodies.iter().find_map(|body| Some((body, body.pieces.iter().position(|piece| piece.id == id)?)));
                let level = found.and_then(|(body, piece)| {
                    let of = body.piece_of.iter().enumerate().filter(|(_, p)| **p == piece).nth(index)?.0;
                    let logic = vehicles.iter().find(|v| v.id == body.vehicle)?.logic.as_ref()?;
                    logic.compartment_level(of as u32, room, frame)
                });
                level.unwrap_or(frame.centre[1] as f32 - 1000.0)
            });
        }
        self.launched = Some((tick, told));
    }

    /// Whether a step was launched and not finished ([`Physics::step_launch`]).
    pub fn step_pending(&self) -> bool {
        self.launched.is_some()
    }

    /// The second half of [`Physics::step`]: the step waited for, then where
    /// the vehicles' bodies now are, read for each vehicle (its transform,
    /// poses and joints), and what the clients are to be told of it (the
    /// original's `sub_1400F44D0` and message 18 to 132 at the start of the
    /// next scene tick). Nothing when no step was launched.
    pub fn step_finish(&mut self, vehicles: &mut [Vehicle]) -> Vec<Event> {
        let Some((tick, mut told)) = self.launched.take() else { return Vec::new() };
        let _whole = sw_core::prof::zone(sw_core::prof::Zone::Step);
        {
            let _timed = sw_core::prof::zone(sw_core::prof::Zone::Space);
            self.space.step_finish();
        }
        let _after = sw_core::prof::zone(sw_core::prof::Zone::StepAfter);
        self.update_rods();
        self.characters_follow();
        let due = tick % MOTION_PERIOD_TICKS == 0;
        let mut next = 0;
        for vehicle in vehicles {
            let Some(at) = self.body_of(next, vehicle.id) else { continue };
            next = at + 1;
            let body = &mut self.bodies[at];
            // One that flies the test circle is moved by that.
            if vehicle.circles.is_some() || !body.moves() {
                continue;
            }
            let Some(motion) = self.space.motion(body.pieces[0].id, body.pieces[0].centre) else { continue };
            let mut asleep = motion.asleep;
            if body.pieces.iter().all(|p| p.fixed) {
                // A static vehicle that moves only by its parts.
                asleep = body.parts.bodies().all(|id| self.space.frame(id).map_or(true, |f| f.asleep));
            }
            if body.pieces.len() > 1 {
                // Every body where its piece now is, and where each joint
                // now stands for its logic.
                asleep = body.pieces.iter().all(|p| p.fixed || self.space.frame(p.id).map_or(true, |f| f.asleep));
                if !(body.moving || !asleep) {
                    continue;
                }
                let centres = &vehicle.definition.centres;
                vehicle.poses.resize(centres.len(), ([0.0; 3], [0.0, 0.0, 0.0, 1.0]));
                for (b, pose) in vehicle.poses.iter_mut().enumerate() {
                    let piece = &body.pieces[body.piece_of.get(b).copied().unwrap_or(0)];
                    let Some(f) = self.space.frame(piece.id) else { continue };
                    let from = [0, 1, 2].map(|i| f64::from(centres[b][i]) - piece.centre[i]);
                    let turned = crate::vehicle::rotate(f.rotation, from);
                    *pose = ([0, 1, 2].map(|i| f.centre[i] + turned[i]), f.rotation);
                }
                if let Some(logic) = vehicle.logic.as_mut() {
                    for joint in &mut logic.drive_mut().joints {
                        if let Some(Some(id)) = body.joints.get(joint.pair as usize) {
                            joint.state.reading = self.space.joint_position(*id).unwrap_or(joint.state.reading);
                        }
                    }
                }
            }
            if !asleep && !body.parts.is_empty() {
                if let Some(logic) = vehicle.logic.as_mut() {
                    parts::read(&self.space, &body.parts, logic.moving_mut());
                    parts::read_plates(&self.space, &body.parts, logic);
                }
            }
            let stopped = body.moving && asleep;
            if !asleep {
                vehicle.transform.pos = motion.position;
                vehicle.transform.rot = motion.rotation;
            }
            body.moving = !asleep;
            // Where the bodies and wheels now are, for message 18, which
            // the session sends to each player as the original does
            // (`crate::motion`); the event returned here, every few ticks
            // while it moves, is for the comparisons and diagnostics. The
            // wheels as the step before left their balls; then this step's
            // copied for the next tick (`parts::Placed::copy_ball_poses`).
            let wheel_frames = body.parts.wheel_ball_poses(&self.space);
            if !asleep || stopped || vehicle.last_poses.is_none() {
                let mut poses = vehicle.motion_poses(vehicle.definition.moving_parts, &wheel_frames);
                poses.fast = body.pieces.iter().any(|p| {
                    !p.fixed && self.space.frame(p.id).is_some_and(|f| crate::motion::Poses::is_fast(f.velocity, f.spin))
                });
                if (body.moving && due) || stopped {
                    told.push(Event::SetVehicleBodyMotionState { vehicle_id: vehicle.id, due_tick: tick.wrapping_add(MOTION_PERIOD_TICKS), bodies: poses.motions() });
                }
                vehicle.last_poses = Some(poses);
            }
            body.parts.copy_ball_poses(&self.space);
            body.told_wheels = wheel_frames;
        }
        told
    }

    /// How long the world's last step took: working out the water, then
    /// the rest ([`Space::spent`]).
    pub fn spent(&self) -> [std::time::Duration; 2] {
        self.space.spent()
    }

    /// What happened that the log should have, since last asked.
    pub fn take_notes(&mut self) -> Vec<(bool, String)> {
        std::mem::take(&mut self.notes)
    }

    /// Where the balls of a vehicle's ray-cast wheels are and how they are
    /// turned, in the drive's order (`None` for a wheel without one): what
    /// [`Physics::step`] puts in the message 18 it sends.
    #[cfg(test)]
    pub(crate) fn wheel_frames(&self, vehicle: u32) -> Vec<Option<([f64; 3], [f32; 4])>> {
        let Some(body) = self.places.of(vehicle).map(|at| &self.bodies[at]) else { return Vec::new() };
        body.told_wheels.clone()
    }

    /// Not the original's (`SW_UNSTICK_JOINTS` not "0"), called every 10
    /// ticks: a vehicle joint whose two pieces stand off each other by more
    /// than 0.25 m at three checks in a row may be held apart by their own
    /// collision - a ram drove one grid into the other, the contact pushes
    /// it out as the joint pulls it in. The two pieces stop meeting for a
    /// while, so the joint can bring the grid back, and meet again once it
    /// is back (under 5 cm at three checks), or after 20 checks if it does
    /// not come back (something else holds it; the clients, which know
    /// nothing of this, would be left with two pieces in each other); that
    /// joint is not tried again for a minute. What was done, for the log.
    pub(crate) fn unstick_joints(&mut self) -> Vec<String> {
        fn entry_back(e: f64) -> bool {
            e < 0.05
        }
        type Key = (u32, usize);
        struct Unstick {
            loose: std::collections::HashMap<Key, u32>,
            apart: std::collections::HashMap<Key, (sw_core::space::BodyId, sw_core::space::BodyId, u32, u32)>,
            rest: std::collections::HashMap<Key, u32>,
            /// When each joint was last back in place.
            recent: std::collections::HashMap<Key, u32>,
            /// Joints whose pieces overlap where it holds them: apart for good.
            forever: std::collections::HashSet<Key>,
            calls: u32,
        }
        static STATE: std::sync::Mutex<Option<Unstick>> = std::sync::Mutex::new(None);
        let mut guard = STATE.lock().unwrap_or_else(|e| e.into_inner());
        let s = guard.get_or_insert_with(|| Unstick { loose: Default::default(), apart: Default::default(), rest: Default::default(), recent: Default::default(), forever: Default::default(), calls: 0 });
        s.calls = s.calls.wrapping_add(1);
        let calls = s.calls;
        s.rest.retain(|_, until| calls.wrapping_sub(*until) > u32::MAX / 2);
        let error = |key: &Key| -> Option<f64> {
            let body = self.places.of(key.0).map(|at| &self.bodies[at])?;
            let j = (*body.joints.get(key.1)?)?;
            Some(self.space.joint_error(j)?[0])
        };
        // Those apart: meet again when back, or when given up on.
        let mut meet = Vec::new();
        let keys: Vec<Key> = s.apart.keys().copied().collect();
        for key in keys {
            let Some(e) = error(&key) else {
                s.apart.remove(&key);
                continue;
            };
            let entry = s.apart.get_mut(&key).expect("listed");
            entry.2 += 1;
            entry.3 = if e < 0.05 { entry.3 + 1 } else { 0 };
            if entry.3 >= 3 || entry.2 >= 20 {
                let (a, b, checks, _) = *entry;
                s.apart.remove(&key);
                if entry_back(e) {
                    s.recent.insert(key, calls);
                    meet.push((key, a, b, format!("vehicle {}: joint {} is back in place after {} check(s): its pieces meet again", key.0, key.1, checks)));
                } else {
                    s.rest.insert(key, calls.wrapping_add(360));
                    meet.push((key, a, b, format!("vehicle {}: joint {} did not come back ({e:.2} m off): its pieces meet again, not tried again for a minute", key.0, key.1)));
                }
            }
        }
        // New ones.
        let mut unmet = Vec::new();
        for body in &self.bodies {
            for (i, j) in body.joints.iter().enumerate() {
                let key = (body.vehicle, i);
                if s.apart.contains_key(&key) || s.rest.contains_key(&key) || s.forever.contains(&key) {
                    continue;
                }
                let Some(e) = j.and_then(|j| self.space.joint_error(j)) else { continue };
                if e[0] > 0.25 {
                    let n = s.loose.entry(key).or_insert(0);
                    *n += 1;
                    if *n >= 3 {
                        s.loose.remove(&key);
                        if let Some([pa, pb]) = body.links.get(i).copied() {
                            if let (Some(a), Some(b)) = (body.pieces.get(pa), body.pieces.get(pb)) {
                                if pa != pb {
                                    unmet.push((key, pa, pb, a.id, b.id, e[0]));
                                }
                            }
                        }
                    }
                } else {
                    s.loose.remove(&key);
                }
            }
        }
        if s.loose.len() > 10_000 {
            s.loose.clear();
        }
        if s.recent.len() > 10_000 {
            s.recent.clear();
        }
        let mut for_good = Vec::new();
        for (key, _, _, a, b, _) in &unmet {
            // Loose again within 10 s (60 checks) of being back: the two
            // pieces overlap where the joint holds them (our shapes are not
            // quite the original's), and meeting again only throws one off.
            if s.recent.get(key).is_some_and(|t| calls.wrapping_sub(*t) <= 60) {
                s.forever.insert(*key);
                for_good.push(*key);
            } else {
                s.apart.insert(*key, (*a, *b, 0, 0));
            }
        }
        drop(guard);
        let mut out = Vec::new();
        for (_, a, b, line) in meet {
            self.space.ignore_pair_off(a, b);
            out.push(line);
        }
        for ((vehicle, joint), pa, pb, a, b, off) in unmet {
            self.space.ignore_pair(a, b);
            if for_good.contains(&(vehicle, joint)) {
                out.push(format!("vehicle {vehicle}: joint {joint} came loose again ({off:.2} m): pieces {pa} and {pb} overlap where it holds them and no longer meet"));
            } else {
                out.push(format!("vehicle {vehicle}: joint {joint} stood {off:.2} m off: pieces {pa} and {pb} stop meeting while it pulls them together"));
            }
        }
        out
    }

    /// Not the original's, for diagnosis: the joints of every vehicle that
    /// stand off what they hold by more than 0.3 m, with the damage of the
    /// joint's part (0 whole, 1 half its force, 2 none; a damaged hinge
    /// swings free).
    pub(crate) fn loose_joints(&self, vehicles: &[Vehicle]) -> Vec<String> {
        let mut out = Vec::new();
        for body in &self.bodies {
            if body.joints.is_empty() {
                continue;
            }
            let drive = vehicles.iter().find(|v| v.id == body.vehicle).and_then(|v| v.logic.as_ref()).map(|l| l.drive());
            for (i, j) in body.joints.iter().enumerate() {
                let Some(e) = j.and_then(|j| self.space.joint_error(j)) else { continue };
                if e[0] > 0.3 {
                    let damage = drive.and_then(|d| d.joints.iter().find(|k| k.pair as usize == i)).map(|k| k.state.damage);
                    out.push(format!("vehicle {}: joint {i} of pieces {:?} is off by {:.2} m and {:.2} rad, damage {:?}", body.vehicle, body.links.get(i), e[0], e[1], damage));
                }
            }
        }
        out
    }

    /// How far each joint of a vehicle is from what it holds (metres,
    /// radians): its links', then its class-4 wheels' hinges. For prints.
    #[cfg(test)]
    pub(crate) fn joint_errors(&self, vehicle: u32) -> (Vec<(Option<[usize; 2]>, Option<[f64; 2]>)>, Vec<Option<[f64; 2]>>) {
        let Some(body) = self.places.of(vehicle).map(|at| &self.bodies[at]) else { return Default::default() };
        let links = body.joints.iter().enumerate().map(|(i, j)| (body.links.get(i).copied(), j.and_then(|j| self.space.joint_error(j)))).collect();
        let discs = body.parts.disc_joints().map(|j| j.and_then(|j| self.space.joint_error(j))).collect();
        (links, discs)
    }

    /// The class-4 wheels' hinge motors as Bullet holds them.
    #[cfg(test)]
    pub(crate) fn disc_motors(&self, vehicle: u32) -> Vec<Option<[f64; 7]>> {
        let Some(body) = self.places.of(vehicle).map(|at| &self.bodies[at]) else { return Vec::new() };
        body.parts.disc_joints().map(|j| j.and_then(|j| self.space.motor_state(j))).collect()
    }

    /// Each body's damping (pieces, then parts), as the world holds it.
    #[cfg(test)]
    pub(crate) fn dampings(&self, vehicle: u32) -> Vec<Option<(f64, f64)>> {
        let Some(body) = self.places.of(vehicle).map(|at| &self.bodies[at]) else { return Vec::new() };
        body.ids().map(|id| self.space.damping_of(id)).collect()
    }

    /// What was pushed since last asked (`sw_core::space::PUSH_LOG`).
    #[cfg(test)]
    pub(crate) fn take_push_log(&self) -> Vec<(BodyId, [f64; 3], [f64; 3])> {
        self.space.take_push_log()
    }

    /// Of each body of a vehicle in the world (pieces, then parts): its
    /// frame, its inertia as Bullet holds it, what its skin felt (per
    /// original body: centre in the grid, force, moment) and its contact
    /// points. For the replay's prints.
    #[cfg(test)]
    #[allow(clippy::type_complexity)]
    pub(crate) fn budget(&self, vehicle: u32) -> Vec<(BodyId, bool, Option<[f64; 3]>, Option<sw_core::space::Frame>, Option<(f64, [f64; 3])>, Vec<([f64; 3], [f64; 3], [f64; 3])>, Vec<([f64; 3], [f64; 3], Option<BodyId>)>, Option<([f64; 3], [f64; 3])>)> {
        let Some(body) = self.places.of(vehicle).map(|at| &self.bodies[at]) else { return Vec::new() };
        body.ids()
            .map(|id| {
                let piece = body.pieces.iter().find(|p| p.id == id);
                (id, piece.is_some(), piece.map(|p| p.centre), self.space.frame(id), self.space.bullet_inertia(id), self.space.skin_felt(id), self.space.contact_forces(id), self.space.contact_sum(id))
            })
            .collect()
    }

    /// How many players' vehicles share the time for their scripts.
    #[cfg(test)]
    pub(crate) fn players_sharing(&self) -> usize {
        self.players.sharing()
    }

    /// The marks of a vehicle's bodies' owner (`Space::owner_mark`).
    #[cfg(test)]
    pub(crate) fn owner_marks(&self, vehicle: u32) -> Vec<u32> {
        self.bodies.iter().filter(|b| b.vehicle == vehicle).flat_map(|b| b.ids()).map(|id| self.space.owner_mark(id)).collect()
    }

    /// Of each piece of a vehicle: the mass its parts' forces are bounded
    /// by (`M`), its own mass and the mass the world gives its body. For
    /// prints.
    #[cfg(test)]
    pub(crate) fn masses(&self, vehicle: u32) -> Vec<[f64; 3]> {
        let Some(body) = self.places.of(vehicle).map(|at| &self.bodies[at]) else { return Vec::new() };
        body.pieces.iter().map(|p| [p.group, p.mass, self.space.frame(p.id).map_or(0.0, |f| f.mass)]).collect()
    }

    /// Event 184 for the ropes of a spawn's vehicles, at the spawn
    /// ([`ropes::Ropes::tell_spawn`]).
    pub(crate) fn tell_spawn_ropes(&mut self, vehicles: &[&Vehicle]) -> Vec<Event> {
        self.ropes.tell_spawn(vehicles)
    }

    /// The events that tell of the ropes, nets and sails there are on
    /// `vehicle` ([`ropes::Ropes::tell_again`]).
    pub fn ropes_on(&self, vehicle: u32) -> Vec<sw_proto::Event> {
        self.ropes.tell_again(vehicle)
    }

    /// Every rope, net and sail, for who joins (event 65).
    pub(crate) fn ropes_blob(&self, peer_of: impl Fn(u32) -> Option<u16>) -> sw_proto::ropes::RopesBlob {
        self.ropes.blob(&self.space, peer_of)
    }

    /// [`ropes::Ropes::to_keep`].
    pub(crate) fn ropes_to_keep<'v>(&self, vehicles: impl Iterator<Item = &'v Vehicle>, leave_out: &[u32]) -> Option<crate::save::KeptRopes> {
        self.ropes.to_keep(&self.space, vehicles, leave_out)
    }

    /// [`ropes::Ropes::restore`].
    pub(crate) fn restore_ropes(&mut self, kept: &crate::save::KeptRopes, vehicles: impl Iterator<Item = u32>) -> Option<usize> {
        self.ropes.restore(kept, vehicles)
    }

    /// Event 186 for the ropes of vehicles that are put somewhere else
    /// ([`ropes::Ropes::part`]).
    pub(crate) fn part_ropes(&mut self, group: &[u32], moved: &[u32]) -> Vec<Event> {
        self.ropes.part(group, moved, &mut self.space)
    }

    /// Event 185 for each rope with an end on a vehicle the event-46
    /// scheduler just picked (`sub_14042EC20`, [`ropes::Ropes::sync`]).
    pub(crate) fn sync_ropes(&self, vehicle: u32) -> Vec<Event> {
        self.ropes.sync(vehicle)
    }

    /// Every rope of the world, described. For prints.
    #[cfg(test)]
    pub(crate) fn ropes_described(&self) -> Vec<String> {
        self.ropes.describe(&self.space)
    }

    /// Every rope as numbers ([`ropes::Ropes::numbers`]). For prints.
    #[cfg(test)]
    pub(crate) fn ropes_told(&self) -> Vec<String> {
        self.ropes.numbers(&self.space)
    }

    /// The ropes with an end on a vehicle: hooks, length, mass. For prints.
    #[cfg(test)]
    pub(crate) fn ropes_of(&self, vehicle: u32) -> Vec<([u32; 2], f32, f32)> {
        self.ropes.of(vehicle)
    }

    /// What the world's contacts pushed a vehicle's pieces with in the last
    /// step ([`Space::touching`]), for tests and prints.
    #[cfg(test)]
    pub(crate) fn touching(&self, vehicle: u32) -> Vec<(bool, bool, [f64; 3], [f64; 3])> {
        self.bodies.iter().filter(|b| b.vehicle == vehicle).flat_map(|b| b.ids()).flat_map(|id| self.space.touching(id)).collect()
    }

    /// The same, with the place of the piece among the vehicle's pieces.
    #[cfg(test)]
    pub(crate) fn touching_pieces(&self, vehicle: u32) -> Vec<(usize, bool, bool, [f64; 3], [f64; 3])> {
        let ids: Vec<BodyId> = self.bodies.iter().filter(|b| b.vehicle == vehicle).flat_map(|b| b.ids()).collect();
        ids.iter().enumerate().flat_map(|(k, id)| self.space.touching(*id).into_iter().map(move |(c, o, i, at)| (k, c, o, i, at))).collect()
    }

    /// For prints: every contact point of each body of a vehicle (pieces
    /// first, then the parts), as `Space::bullet_contact_points` gives them.
    #[cfg(test)]
    pub(crate) fn contact_points(&self, vehicle: u32) -> Vec<(usize, [f64; 3], i32, i32, bool, f64, [f64; 3])> {
        let ids: Vec<BodyId> = self.bodies.iter().filter(|b| b.vehicle == vehicle).flat_map(|b| b.ids()).collect();
        ids.iter().enumerate().flat_map(|(k, id)| self.space.bullet_contact_points(*id).into_iter().map(move |(p, a, b, g, i, n)| (k, p, a, b, g, i, n))).collect()
    }

    /// How high the ground is at a place, under `top`, the vehicles not
    /// counted: for tests and prints.
    #[cfg(test)]
    pub(crate) fn ground_under(&self, x: f64, z: f64, top: f64) -> Option<f64> {
        let all: Vec<BodyId> = self.bodies.iter().flat_map(|b| b.ids()).collect();
        self.space.cast_ray_past([x, top, z], [0.0, -1.0, 0.0], 100.0, &all).map(|hit| top - hit.distance)
    }

    /// A ghost sphere of the vehicle's first body with its middle at `at`,
    /// as a wheel's is made.
    #[cfg(test)]
    pub(crate) fn put_ghost(&mut self, vehicle: u32, at: [f64; 3], radius: f64) -> bool {
        let Some(id) = self.places.of(vehicle).map(|at| &self.bodies[at]).and_then(|b| b.pieces.first()).map(|p| p.id) else { return false };
        self.space.add_ghost(id, radius, at, &[id]).is_some()
    }

    /// For tests: flat ground, a square of `half` metres around `centre`
    /// at the height `y`.
    #[cfg(test)]
    pub(crate) fn add_flat_ground(&mut self, centre: [f64; 2], half: f64, y: f64) {
        let at = |dx: f64, dz: f64| [centre[0] + dx, y, centre[1] + dz];
        let h = half;
        self.space.add_ground(&[at(-h, -h), at(h, h), at(h, -h), at(-h, -h), at(-h, h), at(h, h)]);
    }

    /// How many vehicles are simulated, and how many of them move.
    pub fn counts(&self) -> (usize, usize) {
        (self.bodies.len(), self.bodies.iter().filter(|b| b.moving).count())
    }

    /// Lays the floor of the sea under a tile, as the original makes it up
    /// from the islands of the world (`sw_core::ground::sea_floor`). With
    /// the game's files only: which tiles are islands and how deep the sea
    /// is at each is in the tiles' files.
    fn want_sea_floor(&mut self, x: i32, y: i32) {
        if self.islands_now().is_none() {
            return;
        }
        let _z = sw_core::prof::zone(sw_core::prof::Zone::SeaFloor);
        // Under Bullet four objects, each at its patch's middle, unturned.
        // Their contacts are taken as they come (flags 1), at Bullet's
        // default friction.
        let islands = self.islands.as_deref().unwrap_or(&[]);
        let friction = ground::SEA_FLOOR_FRICTION;
        if self.space.is_bullet() {
            for (corners, origin) in ground::sea_floor::patches(islands, x, y) {
                self.space.add_ground_as(&corners, Some((origin, sw_core::space::GroundObject::PLAIN.axes)), false, friction);
            }
        } else {
            self.space.add_ground_as(&ground::sea_floor::triangles(islands, x, y), None, false, friction);
        }
    }

    /// The world's island tiles: what [`Physics::prepare`] read, or read
    /// now; none without the game's files.
    fn islands_now(&mut self) -> Option<&[ground::sea_floor::Island]> {
        self.rom.as_ref()?;
        if self.islands.is_none() {
            self.take_prepared();
        }
        if self.islands.is_none() {
            let rom = self.rom.as_ref()?;
            let (islands, note) = read_islands(rom, &self.tiles, &self.tile_order);
            self.notes.push((false, note));
            self.islands = Some(islands);
        }
        self.islands.as_deref()
    }

    /// Reads the ground of the tile `place` is on, and of those next to it
    /// when it is near their edge, unless that was done before. What the
    /// ground's thread made of a tile ahead ([`ground_ahead`]) is put in,
    /// what it is making now waited for, the rest read and made here: the
    /// same objects into the space, in the same order, either way.
    fn want_ground(&mut self, place: [f64; 3]) {
        for x in tiles_near(place[0], TILE_MARGIN) {
            for y in tiles_near(place[2], TILE_MARGIN) {
                if !self.wanted.insert((x, y)) {
                    continue;
                }
                self.want_sea_floor(x, y);
                let (Some(rom), Some(name)) = (&self.rom, self.tiles.get(&(x, y))) else { continue };
                let started = std::time::Instant::now();
                let way = self.ground_way();
                let ahead = {
                    let _z = sw_core::prof::zone(sw_core::prof::Zone::GroundWait);
                    self.ahead.as_mut().and_then(|a| a.take((x, y), way)).filter(|m| m.name == *name)
                };
                let (made, early) = match ahead {
                    Some(made) => (made, true),
                    None => (ground_ahead::make(rom, name, x, y, way), false),
                };
                let (name, took) = (made.name, made.took);
                let _z = sw_core::prof::zone(sw_core::prof::Zone::GroundAdd);
                match made.ground {
                    Ok(ground_ahead::Ground { objects, mut unread, pieces, missing }) => {
                        let taken: usize = objects.into_iter().map(|o| self.space.add_ground_made(o)).sum();
                        // What hangs on doors and moves with them: each a
                        // piece of its own.
                        {
                            let made: Vec<(ground::MeshKey, GroundPiece)> =
                                pieces.into_iter().filter_map(|(key, piece)| Some((key, self.space.add_ground_piece_made(piece)?))).collect();
                            if !made.is_empty() {
                                self.notes.push((false, format!("physics: tile ({x}, {y}): {} collision mesh(es) that move with doors", made.len())));
                                self.ground_pieces.insert((x, y), made);
                            }
                            unread.extend(missing);
                        }
                        self.new_ground.push((x, y));
                        let here = started.elapsed().as_secs_f64() * 1000.0;
                        let how = if early { format!("ahead, {here:.1} ms on the tick") } else { format!("on the tick, {here:.1} ms with putting it in") };
                        self.notes.push((false, format!("physics: the ground of tile ({x}, {y}) {name}: {taken} triangle(s), read in {} ms ({how})", took.as_millis())));
                        if !unread.is_empty() {
                            self.notes.push((
                                true,
                                format!("physics: tile ({x}, {y}): {} mesh(es) could not be read and are not there for vehicles: {}", unread.len(), unread.join("; ")),
                            ));
                        }
                    }
                    Err(reason) => self.notes.push((
                        true,
                        format!("physics: tile ({x}, {y}) has no ground for vehicles: {reason}"),
                    )),
                }
            }
        }
    }

    /// Whether the ground around `place` is in the space, put there now
    /// when it is made; else asked for, first in line.
    pub(crate) fn ground_ready(&mut self, place: [f64; 3]) -> bool {
        let Err(missing) = self.ground_made(place) else { return true };
        for (x, y) in missing {
            self.tile_ahead(x, y, true);
        }
        false
    }

    /// The same without asking for it: the tiles that are missing.
    fn ground_made(&mut self, place: [f64; 3]) -> Result<(), Vec<(i32, i32)>> {
        let tiles: Vec<(i32, i32)> = tiles_near(place[0], TILE_MARGIN).into_iter().flat_map(|x| tiles_near(place[2], TILE_MARGIN).into_iter().map(move |y| (x, y))).collect();
        if tiles.iter().all(|t| self.wanted.contains(t)) {
            return Ok(());
        }
        let known = self.rom.is_some();
        let missing: Vec<(i32, i32)> = tiles.into_iter().filter(|t| known && !self.wanted.contains(t) && self.tiles.contains_key(t)).collect();
        if missing.iter().all(|t| self.ahead.as_ref().is_some_and(|a| a.has(*t))) {
            self.want_ground(place);
            return Ok(());
        }
        Err(missing)
    }

    /// How the ground is made for this space ([`ground_ahead::Way`]).
    fn ground_way(&self) -> ground_ahead::Way {
        ground_ahead::Way { bullet: self.space.is_bullet(), per_file: std::env::var_os("SW_GROUND_PER_FILE").is_some() }
    }

    /// The ground of tile `(x, y)` to be read and made ahead on the
    /// ground's thread, unless it is in the space; `first`: before the
    /// tiles asked for without (a vehicle is there or nearly).
    fn tile_ahead(&mut self, x: i32, y: i32, first: bool) {
        if self.wanted.contains(&(x, y)) {
            return;
        }
        let way = self.ground_way();
        let (Some(rom), Some(name)) = (&self.rom, self.tiles.get(&(x, y))) else { return };
        self.ahead.get_or_insert_with(|| ground_ahead::Ahead::new(rom.clone())).ask((x, y), name, way, first);
    }

    /// The ground a vehicle at `place` will want, read ahead, first in
    /// line: the tiles [`Physics::want_ground`] would take, and those
    /// within [`AHEAD_MARGIN`] of the edge. For a vehicle being spawned or
    /// loaded there.
    pub fn ground_ahead(&mut self, place: [f64; 3]) {
        for x in tiles_near(place[0], AHEAD_MARGIN) {
            for y in tiles_near(place[2], AHEAD_MARGIN) {
                self.tile_ahead(x, y, true);
            }
        }
    }

    /// The ground of a tile a player (or a no-sleep vehicle) has come near,
    /// read ahead behind what vehicles asked for: the tiles the original's
    /// streamer loads, and their collision with them (`crate::tiles`).
    pub fn tile_near(&mut self, x: i32, y: i32) {
        self.tile_ahead(x, y, false);
    }

    /// A tile let go: what was read ahead of it and not put in goes too
    /// (freed on the ground's thread). Ground in the space stays.
    pub fn tile_gone(&mut self, x: i32, y: i32) {
        if let Some(ahead) = &mut self.ahead {
            ahead.forget((x, y));
        }
    }

    /// For tests: holds the ground's thread, or lets it go on.
    #[cfg(test)]
    pub(crate) fn hold_ground(&mut self, held: bool) {
        let Some(rom) = &self.rom else { return };
        self.ahead.get_or_insert_with(|| ground_ahead::Ahead::new(rom.clone())).hold(held);
    }

    /// For tests: waits until the ground's thread has made what it was
    /// asked for.
    #[cfg(test)]
    pub(crate) fn wait_for_ground(&self) {
        if let Some(ahead) = &self.ahead {
            ahead.wait_idle();
        }
    }
}

/// How far from the middle of the world, in tiles, there is ground: the
/// farthest of its two maps ends at 248. What is flung out of it at any
/// speed has no sea floor made under every tile it passes.
const LAST_TILE: f64 = 1000.0;

/// The tiles along one axis a place at `v` is on, and the one beyond the
/// edge it is within `margin` of; none out of the world.
fn tiles_near(v: f64, margin: f64) -> Vec<i32> {
    let tile = (v / TILE).round();
    if !(tile.abs() <= LAST_TILE) {
        return Vec::new();
    }
    let from_middle = v - tile * TILE;
    let mut tiles = vec![tile as i32];
    if from_middle > TILE / 2.0 - margin {
        tiles.push(tile as i32 + 1);
    }
    if from_middle < -TILE / 2.0 + margin {
        tiles.push(tile as i32 - 1);
    }
    tiles
}

/// What [`Physics::prepare`] reads on its thread.
struct Prepared {
    islands: (Vec<ground::sea_floor::Island>, String),
    rails: (sw_core::rail::Rails, usize),
}

/// The islands that shape the floor of the sea, looked up in the tiles'
/// files, and the note for the log. In the order the world's tiles were
/// made: the original pushes a record for each island tile as its slot is
/// created (`sub_140480690`, `sea_floor.md` 3), and the heights add the
/// islands up in that order in f32.
fn read_islands(rom: &std::path::Path, tiles: &HashMap<(i32, i32), String>, order: &[(i32, i32)]) -> (Vec<ground::sea_floor::Island>, String) {
    let started = std::time::Instant::now();
    // The moon's thousand files are each of nine tiles.
    let mut read: HashMap<&str, Option<f32>> = HashMap::default();
    let islands: Vec<ground::sea_floor::Island> = order
        .iter()
        .filter_map(|&(x, y)| {
            let name = tiles.get(&(x, y))?;
            let depth = *read.entry(name).or_insert_with(|| {
                let text = std::fs::read(sw_core::mods::file(rom, name)).ok()?;
                ground::sea_floor::island_depth(&String::from_utf8_lossy(&text))
            });
            Some((x, y, depth?))
        })
        .collect();
    let note = format!(
        "physics: the sea floor is shaped by {} island(s) of the world's {} tile(s), looked up in {} ms",
        islands.len(),
        tiles.len(),
        started.elapsed().as_millis()
    );
    (islands, note)
}

/// The world's rails from its tiles' files, in the world's order, and how
/// many files were read.
fn read_rails(rom: &std::path::Path, tiles: &HashMap<(i32, i32), String>, order: &[(i32, i32)]) -> (sw_core::rail::Rails, usize) {
    let mut texts: HashMap<&str, Option<String>> = HashMap::default();
    for name in order.iter().filter_map(|at| tiles.get(at)) {
        texts.entry(name).or_insert_with(|| std::fs::read_to_string(sw_core::mods::file(rom, name)).ok());
    }
    let of = |(x, z): (i32, i32)| Some((x, z, texts[tiles.get(&(x, z))?.as_str()].as_deref()?));
    (sw_core::rail::Rails::of_tiles(order.iter().filter_map(|&at| of(at))), texts.values().flatten().count())
}

/// The sea's patch over a box of the world (`sub_140209C70`), or none above
/// the highest any water stands or without a sea.
fn sea_patch(space: &Space, low: [f64; 3], high: [f64; 3]) -> Option<sw_core::waves::Patch> {
    space.sea().filter(|sea| low[1] <= sea.highest()).map(|sea| sea.patch(low, high))
}

/// The world around one vehicle, as the parts of its drive ask for it.
struct Around<'a> {
    space: &'a Space,
    /// The vehicle's own pieces.
    own: &'a [BodyId],
    bodies: &'a [Body],
    rigid: &'a [(usize, usize)],
    places: &'a Places,
    parts: &'a [BodyId],
    /// What its sensors see.
    looking: Looking<'a>,
}

/// A frame for a piece the world does not have.
const STILL: BodyFrame =
    BodyFrame { centre: [0.0; 3], axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], velocity: [0.0; 3], spin: [0.0; 3], mass: 0.0, body_mass: 0.0, gravity: 10.0, carried: false, waters: sw_core::drive::Waters::Patch, mass_centre: [0.0; 3] };

impl Surroundings for Around<'_> {
    /// What a wheel's ray meets: the ground, or a vehicle - which then
    /// moves under the wheel, and is pushed back by it unless it is fixed.
    /// Under Bullet the vehicle's own pieces are met as any other, as the
    /// original's ray meets them (`read_wheels.md` 2.3.7: a block of its
    /// own below the hub is the ground then); under rapier they are passed
    /// through ([`Space::wheel_ray`]).
    fn ray(&self, from: [f64; 3], direction: [f32; 3], length: f32) -> Option<Contact> {
        let (direction64, length64) = (direction.map(f64::from), f64::from(length));
        let (hit, ground) = self.space.wheel_ray(from, direction64, length64, self.own)?;
        let mut contact = Contact { distance: hit.distance as f32, direction, velocity: [0.0; 3], mass: 0.0, ground: GROUND, place: None };
        // Under Bullet the ground is many objects, each with its frame
        // (a tile mesh, a sea-floor patch): the brake's anchor is kept in
        // the one met, and lost on coming onto another (2.1 step 16).
        if let Some(g) = ground.filter(|g| g.id != 0) {
            contact.ground = GROUND_OBJECT | g.id;
            contact.place = Some((g.origin, g.rotation()));
        }
        let at = [0, 1, 2].map(|i| from[i] + f64::from(direction[i]) * hit.distance);
        let found = hit.body.and_then(|other| self.places.piece(other));
        if let Some(index) = found {
            let (at_body, piece) = self.rigid[index];
            let piece = &self.bodies[at_body].pieces[piece];
            contact.ground = FIRST_VEHICLE + index as u32;
            if !piece.fixed {
                contact.velocity = self.space.velocity_at(piece.id, at).map_or([0.0; 3], |v| v.map(|v| v as f32));
                contact.mass = piece.mass as f32;
                contact.place = self.space.frame(piece.id).map(|f| (f.centre, f.rotation.map(f64::from)));
            }
        } else if let Some(index) = hit.body.and_then(|other| self.parts.iter().position(|p| *p == other)) {
            // The body of a moving part (a class-4 wheel's ball, a door's
            // leaf, a rotor's blades): its own motion and mass `obj+8`, and
            // the wheel's reactions go to it (2.1 step 12, 18).
            let id = self.parts[index];
            contact.ground = FIRST_PART + index as u32;
            if let Some(f) = self.space.frame(id) {
                contact.velocity = self.space.velocity_at(id, at).map_or([0.0; 3], |v| v.map(|v| v as f32));
                contact.mass = f.mass as f32;
                contact.place = Some((f.centre, f.rotation.map(f64::from)));
            }
        }
        Some(contact)
    }

    fn water(&self, x: f64, z: f64) -> f64 {
        self.space.water_height(x, z)
    }

    fn dry(&self, at: [f64; 3]) -> bool {
        self.space.dry(at)
    }

    fn sea(&self, low: [f64; 3], high: [f64; 3]) -> Option<sw_core::waves::Patch> {
        sea_patch(self.space, low, high)
    }

    fn sensing(&self) -> &dyn sw_core::logic::sensor::Sensing {
        &self.looking
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::vehicle::tests::weighed_small;
    use sw_proto::world::BodyMotion;
    use sw_proto::Transform;

    /// A 120-degree turn about (1,1,1) cycles the body's x/y/z axes.
    /// The piece's nonzero local origin must be subtracted before it turns.
    #[test]
    fn sonar_jammer_step_a_transforms_voxel_from_piece_origin() {
        let source = acoustic_source(
            [3.0, 5.0, -4.0],
            [1.0, -2.0, 3.0],
            [10.0, 20.0, 30.0],
            [0.5, 0.5, 0.5, 0.5],
            170.0,
        );
        assert_eq!(source.at, [3.0, 22.0, 37.0]);
        assert_eq!(source.strength.to_bits(), 170.0f32.to_bits());
    }

    /// How long a plate dropped into the water is given to come to rest.
    const TICKS_TO_REST: u32 = 3600;

    /// For the wheels' port: every vehicle file (`*.xml`) in `SW_TRUTH`
    /// (with `SW_GAME_ROM`) put on flat dry ground under Bullet for four
    /// seconds; then what each ray-cast wheel's ray meets from its hub -
    /// the vehicle's own body, as the original's ray may (`read_wheels.md`
    /// 2.3.7), against the ground the ray would meet past it. Prints.
    #[test]
    #[ignore = "a diagnosis: run with --ignored, SW_TRUTH and SW_GAME_ROM"]
    fn what_the_wheels_rays_meet_on_the_recorded_vehicles() {
        let (Ok(folder), Ok(rom)) = (std::env::var("SW_TRUTH"), std::env::var("SW_GAME_ROM")) else { return };
        let rom = PathBuf::from(rom);
        let mut files: Vec<PathBuf> = std::fs::read_dir(&folder).unwrap().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|x| x == "xml")).collect();
        files.sort();
        for file in files {
            sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
                let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
                let text = String::from_utf8_lossy(&std::fs::read(&file).unwrap()).into_owned();
                let Ok(mut definition) = crate::vehicle::Definition::parse(&text, Some(&mut catalog)) else { return };
                let logic = definition.logic.take();
                let mut physics = Physics::new(None, Vec::new());
                physics.add_flat_ground([0.0, 0.0], 300.0, 5.0);
                let transform = Transform { pos: [0.0, 9.0, 0.0], ..Transform::default() };
                let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(1) }];
                if !physics.add(&mut vehicles[0]) {
                    return;
                }
                for tick in 1..=240 {
                    physics.tick_logic(&mut vehicles, tick);
                    physics.step(&mut vehicles, tick);
                }
                let Some(at) = physics.bodies.iter().position(|b| b.vehicle == 1) else { return };
                let frames = physics.body_frames(at);
                let own = physics.bodies[at].ids.clone();
                let Some(logic) = vehicles[0].logic.as_ref() else { return };
                for (i, w) in logic.drive().wheels.iter().enumerate() {
                    let Some(frame) = frames.get(w.body as usize) else { continue };
                    let Some(r) = sw_core::drive::wheel::rays(&w.params, frame) else { continue };
                    let down = r.down.map(f64::from);
                    let length = f64::from(r.length);
                    let met = physics.space.wheel_ray(r.from, down, length, &own);
                    let past = physics.space.cast_ray_past(r.from, down, length, &own);
                    let own_hit = met.as_ref().is_some_and(|(h, _)| h.body.is_some_and(|b| own.contains(&b)));
                    eprintln!(
                        "physics: {} wheel {i} (body {}, r {:.3}, reach {:.3}) hub {:.2?} {:.2} m above the ground: ray meets {} at {:?}, the ground past it at {:?}",
                        file.file_name().unwrap().to_string_lossy(),
                        w.body,
                        w.params.radius,
                        w.params.reach,
                        r.from,
                        r.from[1] - 5.0,
                        if own_hit { "its own vehicle" } else { "other" },
                        met.map(|(h, _)| (h.distance * 1000.0).round() / 1000.0),
                        past.map(|h| (h.distance * 1000.0).round() / 1000.0)
                    );
                }
            });
        }
    }

    #[test]
    fn a_spawned_vehicle_falls_and_the_clients_are_told_until_it_rests() {
        // No game files: the sea and its floor only. The vehicle is put
        // two metres above the water.
        let mut physics = Physics::new(None, Vec::new());
        let mut vehicles = vec![Vehicle { transform: Transform { pos: [10.0, 2.0, -4.0], ..Transform::default() }, ..weighed_small(7) }];
        assert!(physics.add(&mut vehicles[0]));
        assert_eq!(physics.counts(), (1, 1));
        let mut told = Vec::new();
        for tick in 1..=TICKS_TO_REST {
            for event in physics.step(&mut vehicles, tick) {
                let Event::SetVehicleBodyMotionState { vehicle_id: 7, due_tick, bodies } = event else { panic!() };
                assert_eq!(due_tick, tick + MOTION_PERIOD_TICKS);
                let [BodyMotion::Absolute { position, .. }] = bodies[..] else { panic!() };
                told.push((tick, position[1] as f32));
            }
        }
        // Told every five ticks while it fell, from the first on.
        assert_eq!(told[0].0, 5);
        assert_eq!(told[1].0, 10);
        assert!(told[1].1 < told[0].1 && told[0].1 < 2.6, "{:?}", &told[..3]);
        // It is of blocks that weigh a kilogram a voxel: it floats, most of
        // it under water. OPEN: under the original's water as read (the
        // damping of 0.1 a second, the trees rooted in 512 cells) such a
        // light plate on a flat sea is never put to sleep here - it bobs a
        // few centimetres for minutes, or lies still to the millimetre yet
        // awake - so the telling does not stop; with the share rule and the
        // trees around the hull it rested after 20 s. Whether the
        // original's comes to rest is not recorded.
        let last = told.last().unwrap();
        eprintln!("physics: a dropped plate last told at tick {}", last.0);
        let y = vehicles[0].transform.pos[1];
        assert!((-0.6..0.2).contains(&y), "it floats at {y}");
        // A vehicle that was not weighed is not taken.
        let mut empty = crate::vehicle::tests::small(8);
        assert!(!physics.add(&mut empty));
        physics.remove(7);
        assert_eq!(physics.counts(), (0, 0));
        assert!(physics.take_notes().is_empty());
    }

    /// A vehicle let go while it falls and loaded again (`crate::streamer`):
    /// its body is put back where the state file has it - six decimals - and
    /// falls on at the speed it had, as the original's state read back with
    /// flags 6 leaves it; not at rest where it was spawned.
    #[test]
    fn a_vehicle_loaded_again_goes_on_as_it_was_let_go() {
        let mut physics = Physics::new(None, Vec::new());
        let mut vehicles = vec![Vehicle { transform: Transform { pos: [10.0, 30.0, -4.0], ..Transform::default() }, ..weighed_small(7) }];
        assert!(physics.add(&mut vehicles[0]));
        for tick in 1..=30 {
            physics.step(&mut vehicles, tick);
        }
        let id = physics.bodies[0].pieces[0].id;
        let before = physics.space.frame(id).unwrap();
        assert!(before.velocity[1] < -3.0, "it falls: {:?}", before.velocity);
        let (pieces, parts) = physics.bodies_to_keep(7).unwrap();
        let saved = crate::streamer::Saved { transform: vehicles[0].transform, pieces, parts }.written();
        assert_eq!(saved.pieces.len(), 1);
        assert_eq!(saved.pieces[0].centre, before.centre.map(crate::streamer::through_text));
        physics.remove(7);
        vehicles[0].streamed.saved = Some(saved);
        vehicles[0].first_spawn = false;
        assert!(physics.add(&mut vehicles[0]));
        assert!(vehicles[0].streamed.saved.is_none(), "read once");
        let after = physics.space.frame(physics.bodies[0].pieces[0].id).unwrap();
        for k in 0..3 {
            assert!((after.centre[k] - before.centre[k]).abs() < 2e-6, "{:?} {:?}", after.centre, before.centre);
            assert!((after.velocity[k] - before.velocity[k]).abs() < 1e-5, "{:?} {:?}", after.velocity, before.velocity);
        }
        // It goes on falling from there.
        physics.step(&mut vehicles, 31);
        let next = physics.space.frame(physics.bodies[0].pieces[0].id).unwrap();
        assert!(next.centre[1] < after.centre[1] - 0.05, "{} then {}", after.centre[1], next.centre[1]);
    }

    /// Against the game's own ground: point `SW_GAME_ROM` at a `rom` folder
    /// with `data/tiles` and `meshes`. Things are dropped on the starting
    /// island where the original's recorded tractor landed and at the
    /// island's boat workbench, and where they end up is printed. Without
    /// the variable nothing is checked.
    #[test]
    fn the_starting_island_holds_what_is_dropped_on_it() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let tiles = vec![(0, 0, "data/tiles/island12.xml".to_owned())];
        let mut physics = Physics::new(Some(rom.into()), tiles);
        let at = |pos: [f64; 3], id: u32| Vehicle { transform: Transform { pos, ..Transform::default() }, ..weighed_small(id) };
        // Where the original put its tractor, and the yard's height there
        // from its recording: the tractor's body came to rest with its
        // centre of mass at 24.57, 0.90 above the origin of its grid, on
        // wheels.
        let mut vehicles = vec![at([-50.565, 27.946, -0.52], 1), at([-27.77, 1.39, -4.16], 2), at([-27.77, 6.0, -4.16], 3)];
        for v in &mut vehicles {
            physics.add(v);
        }
        for (_, note) in physics.take_notes() {
            eprintln!("{note}");
        }
        // A plate dropped into the water bobs for long: up and down only
        // the original's damping (0.1 of the speed a second) and its faces
        // slow it.
        let started = std::time::Instant::now();
        let mut rested = None;
        for tick in 1..=TICKS_TO_REST {
            physics.step(&mut vehicles, tick);
            if rested.is_none() && physics.counts().1 == 0 {
                rested = Some(tick);
            }
        }
        eprintln!("{TICKS_TO_REST} ticks in {} ms; simulated and moving: {:?}, all at rest from tick {rested:?}", started.elapsed().as_millis(), physics.counts());
        for v in &vehicles {
            eprintln!("plate {} rests at {:?} turned {:?}", v.id, v.transform.pos.map(|p| (p * 1000.0).round() / 1000.0), v.transform.rot);
        }
        // The yard holds the plate at 23.92, i.e. the ground there is at
        // 23.79: a quarter of a metre under the tractor's lowest voxels as
        // the original had them at rest (24.57 - 0.90 + 0.375), which is
        // the clearance its wheels give it.
        let yard = vehicles[0].transform.pos[1];
        // (Less the contact slop it sinks into the ground by.)
        assert!((yard - (23.92 - sw_core::space::CONTACT_SLOP)).abs() < 0.05, "the plate in the yard is at {yard}");
        // At the workbench by the water there is no ground to hold it: it
        // floats, wherever it was let go from.
        // (OPEN, as in the test above: the floating ones are not put to
        // sleep under the original's water as read; the one on the ground
        // is.)
        for v in &vehicles[1..] {
            assert!((-0.3..0.2).contains(&v.transform.pos[1]), "plate {} is at {:?}", v.id, v.transform.pos);
        }
        assert!(physics.counts().1 <= 2, "the plate in the yard at rest: {:?}", physics.counts());
    }

    /// The starter boat as a real client sent it, put where the starting
    /// island's boat workbench puts it: needs `SW_GAME_ROM` and, in
    /// `SW_DUMP_DIR`, `spawn-1.bin`. Prints what becomes of it.
    #[test]
    fn the_starter_boat_floats_at_its_workbench() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let sent = std::fs::read(std::path::Path::new(&dump).join("spawn-1.bin")).unwrap();
        let xml = sw_core::binary::to_xml(&sent, &mut |n| catalog.get(n).ok().map(|d| d.class)).unwrap().xml;
        let definition = crate::vehicle::Definition::parse(&xml, Some(&mut catalog)).unwrap();
        let hull = definition.hull.clone().expect("a hull");
        eprintln!(
            "boat: {} kg, centre {:?}, {} box(es), {} cell(s) of which {} solid, {:.1} m3, bounds {:?}",
            hull.mass, hull.centre, hull.boxes.len(), hull.cells.len(), hull.solid, hull.volume(), hull.bounds
        );
        let mut physics = Physics::new(Some(rom), vec![(0, 0, "data/tiles/island12.xml".to_owned())]);
        let transform = Transform { pos: [-27.770796, 1.391634, -4.158787], rot: [0.0, 1.0, 0.0, 0.0] };
        let mut vehicles = vec![Vehicle { transform, definition, ..crate::vehicle::tests::small(9) }];
        assert!(physics.add(&mut vehicles[0]));
        let started = std::time::Instant::now();
        let mut told = 0;
        for tick in 1..=1800 {
            told += physics.step(&mut vehicles, tick).len();
            if [1, 5, 30, 60, 120, 300, 600, 1200, 1800].contains(&tick) {
                let t = &vehicles[0].transform;
                eprintln!("boat tick {tick}: at ({:.3}, {:.3}, {:.3}) turned {:?}, moving {:?}, told {told}", t.pos[0], t.pos[1], t.pos[2], t.rot, physics.counts());
            }
        }
        eprintln!("boat: 1800 ticks in {} ms", started.elapsed().as_millis());
        let y = vehicles[0].transform.pos[1];
        assert!(y.is_finite() && (-3.0..3.0).contains(&y), "the boat is at {y}");
        assert!(told > 20, "the clients were told {told} time(s)");
    }

    /// Vehicles real clients sent (`spawn-*.bin` under `SW_DUMP_DIR` and
    /// the folders in it, with `SW_GAME_ROM`), those whose bodies move each
    /// on their own: in pieces they displace what they displace as one, and
    /// what becomes of them on the open sea is printed - where they are
    /// heavy and where carried, and how far they lean in ten seconds.
    #[test]
    fn a_vehicle_in_pieces_floats_on_what_it_encloses_as_one() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut files = Vec::new();
        let mut folders = vec![std::path::PathBuf::from(dump)];
        while let Some(folder) = folders.pop() {
            for entry in std::fs::read_dir(&folder).into_iter().flatten().flatten() {
                let (path, name) = (entry.path(), entry.file_name().to_string_lossy().into_owned());
                if path.is_dir() {
                    folders.push(path);
                } else if name.starts_with("spawn-") && name.ends_with(".bin") {
                    files.push(path);
                }
            }
        }
        files.sort();
        let mut seen = HashSet::default();
        for (index, file) in files.iter().enumerate() {
            let sent = std::fs::read(file).unwrap();
            // The same vehicle spawned twice is looked at once.
            if !seen.insert(sent.len()) {
                continue;
            }
            let Ok(read) = sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))) else { continue };
            let Ok(definition) = crate::vehicle::Definition::parse(&read.xml, Some(&mut catalog)) else { continue };
            let (Some(assembly), Some(hull)) = (definition.assembly.clone(), definition.hull.clone()) else { continue };
            let carried: Vec<usize> = assembly.pieces.iter().map(|p| p.hull.cells.len() - p.hull.solid).collect();
            let main = assembly.piece_of[assembly.reference];
            let (enclosed, in_pieces) = (hull.cells.len() - hull.solid, carried.iter().sum::<usize>());
            // (A voxel two bodies both fill is solid in both their pieces.
            // Each set of pieces that joints join encloses for itself, so
            // a document of several vehicles need not enclose in sum what
            // all its bodies would as one.)
            if in_pieces != enclosed {
                eprintln!("vehicle sample {index}: its vehicles enclose {in_pieces} cell(s) each for itself, {enclosed} as one");
            }
            // (By the original's generator only the solid voxels inside a
            // body's skin displace water, each body's own.)
            if !hull.generated && assembly.pieces.iter().all(|p| !p.hull.generated) {
                assert!(assembly.pieces.iter().map(|p| p.hull.solid).sum::<usize>() >= hull.solid, "sample {index}");
            }
            let afloat = hull.volume() * sw_core::space::water_density(hull.mass) >= hull.mass;
            // What displaces water by the original's hull generator, and
            // what did by the flood from outside before it.
            if let Ok(weighed) = sw_core::blueprint::Blueprint::parse(&read.xml).and_then(|plan| sw_core::mass::weigh(&plan, &mut catalog)) {
                let refused = weighed.iter().filter(|b| b.displaced.is_none()).count();
                let flooded: Vec<sw_core::mass::BodyMass> = weighed.iter().cloned().map(|b| sw_core::mass::BodyMass { displaced: None, ..b }).collect();
                let volume = |bodies: &[sw_core::mass::BodyMass]| sw_core::hull::Hull::of(bodies).map_or(0.0, |h| h.volume());
                eprintln!(
                    "vehicle sample {index}: displaces {:.1} m3 by the original's generator ({refused} of {} bodies not generated), {:.1} m3 by the flood",
                    volume(&weighed),
                    weighed.len(),
                    volume(&flooded)
                );
            }
            eprintln!(
                "vehicle sample {index}: {} bodies in {} pieces, {:.0} kg, encloses {enclosed} cell(s), of them the main piece carries {} and {} other piece(s) {}; {}",
                assembly.piece_of.len(),
                assembly.pieces.len(),
                hull.mass,
                carried[main],
                carried.iter().enumerate().filter(|(piece, cells)| *piece != main && **cells > 0).count(),
                in_pieces - carried[main],
                if afloat { "floats" } else { "sinks" },
            );
            // Where it is heavy and where it is carried, in metres in its grid.
            let middle = |cells: &[[f32; 3]]| {
                let mut sum = [0.0f64; 3];
                for cell in cells {
                    for i in 0..3 {
                        sum[i] += f64::from(cell[i]) / cells.len().max(1) as f64;
                    }
                }
                sum.map(|v| (v * 100.0).round() / 100.0)
            };
            let lo = hull.bounds.0.map(|v| f64::from(v) * 0.25);
            let hi = hull.bounds.1.map(|v| f64::from(v) * 0.25);
            eprintln!(
                "vehicle sample {index}: from {lo:?} to {hi:?}; centre of mass {:?}, middle of its solid voxels {:?}, of what it encloses {:?}",
                hull.centre.map(|v| (v * 100.0).round() / 100.0),
                middle(&hull.cells[..hull.solid]),
                middle(&hull.cells[hull.solid..])
            );
            // The largest take minutes to float in a test build.
            if hull.cells.len() > 300_000 && std::env::var("SW_FLOAT_ALL").is_err() {
                continue;
            }
            // As it is; with nothing working in it; and held stiff as one.
            for (name, pieces, working) in [("in pieces", true, true), ("in pieces, nothing working", true, false), ("as one", false, true)] {
                let mut definition = definition.clone();
                if !pieces {
                    definition.assembly = None;
                }
                let logic = definition.logic.take().filter(|_| working);
                let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, 1.0, 0.0], ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(3) }];
                let mut physics = Physics::new(None, Vec::new());
                assert!(physics.add(&mut vehicles[0]));
                let started = std::time::Instant::now();
                let lean_of = |rot: [f32; 4]| f64::from(1.0 - 2.0 * (rot[0] * rot[0] + rot[2] * rot[2])).clamp(-1.0, 1.0).acos();
                let mut leans = Vec::new();
                for tick in 1..=1250 {
                    physics.tick_logic(&mut vehicles, tick);
                    physics.step(&mut vehicles, tick);
                    if tick % 250 == 0 {
                        leans.push(((lean_of(vehicles[0].transform.rot) * 100.0).round() / 100.0, (vehicles[0].transform.pos[1] * 10.0).round() / 10.0));
                    }
                }
                eprintln!("vehicle sample {index} {name}: (lean in rad, height) every 4 s {leans:?} ({} ms)", started.elapsed().as_millis());
            }
        }
    }

    /// What clients are told of the starter boat's three bodies right
    /// after it is put into the world, to hold against what the original
    /// told of the same boat (recorded 2026-11-17: the hull by its place,
    /// then the two pods as kind 2 at (-0.49, 0.00, -4.09) and
    /// (0.51, 0.00, -4.09)). Needs `SW_GAME_ROM`.
    #[test]
    fn what_clients_are_told_of_the_starter_boats_bodies() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/starter_boat.xml")).unwrap()).into_owned();
        let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
        let logic = definition.logic.take();
        eprintln!("physics: boat told: centres of mass of its bodies in the grid {:?}", definition.centres);
        let transform = Transform { pos: [-50.573649665846226, 26.104369639404297, -0.8091358240680695], ..Transform::default() };
        let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(9) }];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        for tick in 1..=2 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if let Event::SetVehicleBodyMotionState { bodies, .. } = vehicles[0].at_rest(tick) {
                for (b, body) in bodies.iter().enumerate() {
                    eprintln!("physics: boat told at tick {tick}: element {b}: {body:?}");
                }
            }
        }
    }

    /// A document of two vehicles of the original - a heavy body, and a
    /// light one that no joint joins to it - lying side by side: what the
    /// parts of each push with is bounded by its own mass, as the
    /// original's spawn makes each a vehicle of its own (`L+48`). With
    /// the mass of the whole document, a 39-body vehicle's wheels on its
    /// lighter half pushed with three times their weight.
    #[test]
    fn the_parts_of_a_body_push_by_the_mass_of_its_own_vehicle() {
        use sw_core::definition::{Catalog, ComponentDefinition, Voxel};
        let mut catalog = Catalog::empty();
        let block = |mass: f32| ComponentDefinition { mass, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], ..Default::default() };
        catalog.insert("heavy", block(100.0));
        catalog.insert("light", block(10.0));
        let text = "<vehicle><bodies>\
            <body><components><c d=\"heavy\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"0\" y=\"0\" z=\"0\"/></o></c></components></body>\
            <body><components><c d=\"light\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"4\" y=\"0\" z=\"0\"/></o></c></components></body>\
            </bodies></vehicle>";
        let definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
        assert_eq!(definition.assembly.as_ref().map(|a| a.pieces.len()), Some(2));
        let mut vehicle = Vehicle { transform: Transform { pos: [0.0, 5.0, 0.0], ..Transform::default() }, definition, ..crate::vehicle::tests::small(4) };
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicle));
        let frames = physics.body_frames(0);
        assert_eq!(frames.iter().map(|f| f.mass).collect::<Vec<_>>(), [100.0, 10.0]);
    }

    /// A vehicle a real client sent, read for the tracers below.
    struct Sent {
        index: usize,
        xml: String,
        plan: sw_core::blueprint::Blueprint,
        pairs: Vec<sw_core::joint::Pair>,
    }

    /// The vehicles real clients sent (`spawn-*.bin` in `SW_DUMP_DIR`, not
    /// the folders in it) whose bodies move each on their own, each once.
    fn sent_in_pieces(catalog: &mut sw_core::definition::Catalog, dump: &str) -> Vec<Sent> {
        let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(dump).into_iter().flatten().flatten().map(|e| e.path()).collect();
        files.retain(|p| p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("spawn-") && n.to_string_lossy().ends_with(".bin")));
        files.sort();
        let mut seen = HashSet::default();
        let mut sent = Vec::new();
        for (index, file) in files.iter().enumerate() {
            let bytes = std::fs::read(file).unwrap();
            if !seen.insert(bytes.len()) {
                continue;
            }
            let Ok(read) = sw_core::binary::to_xml_as(&bytes, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))) else { continue };
            let Ok(plan) = sw_core::blueprint::Blueprint::parse(&read.xml) else { continue };
            let pairs = sw_core::joint::pairs(&plan, catalog);
            sent.push(Sent { index, xml: read.xml, plan, pairs });
        }
        sent
    }

    /// What is switched off in a vehicle for the tracers: its logic, its
    /// joints' motors, its rocket nozzles, its wheels; or what is held
    /// otherwise: groups that nothing joins held stiffly, no contacts
    /// within a set of pieces, every piece's full gravity, no floor to
    /// the masses.
    #[derive(Debug, Clone, Copy, Default, PartialEq)]
    struct Off {
        logic: bool,
        motors: bool,
        rockets: bool,
        wheels: bool,
        groups: bool,
        contacts: bool,
        gravity: bool,
        floor: bool,
    }

    /// A sent vehicle put into a world of its own: on a floor at 10 m when
    /// it has wheels or sinks, afloat otherwise. `None` for one that is
    /// all one piece.
    fn put_sent(sent: &Sent, catalog: &mut sw_core::definition::Catalog, off: Off) -> Option<(Physics, Vec<Vehicle>, bool)> {
        use std::sync::atomic::Ordering::Relaxed;
        sw_core::joint::LOOSE_GROUPS.store(!off.groups, Relaxed);
        let definition = crate::vehicle::Definition::parse(&sent.xml, Some(catalog));
        sw_core::joint::LOOSE_GROUPS.store(true, Relaxed);
        let mut definition = definition.ok()?;
        let assembly = definition.assembly.as_mut()?;
        if off.gravity || off.floor {
            for piece in &mut std::sync::Arc::make_mut(assembly).pieces {
                if off.floor {
                    piece.mass *= piece.gravity;
                }
                piece.gravity = 1.0;
            }
        }
        let wheeled = definition.logic.as_ref().is_some_and(|l| !l.drive().wheels.is_empty());
        let mut logic = definition.logic.take().filter(|_| !off.logic);
        if let Some(drive) = logic.as_mut().map(|l| l.drive_mut()) {
            if off.rockets {
                for rocket in &mut drive.rockets {
                    if let sw_core::drive::train::RocketKind::Nozzle { seed, .. } = &mut rocket.kind {
                        *seed = false;
                    }
                }
            }
            if off.wheels {
                drive.wheels.iter_mut().for_each(|w| w.params.enabled = false);
            }
        }
        let hull = definition.hull.clone();
        let floats = hull.as_ref().is_some_and(|h| h.volume() * sw_core::space::water_density(h.mass) >= h.mass);
        let low = hull.as_ref().map_or(0.0, |h| f64::from(h.bounds.0[1]) * 0.25);
        let floored_here = wheeled || !floats;
        let (mut physics, height) = if floored_here {
            let rom = floored(&format!("moves{}", sent.index), 10.0);
            (Physics::new(Some(rom), vec![(0, 0, "data/tiles/yard.xml".to_owned())]), 10.6 - low)
        } else {
            (Physics::new(None, Vec::new()), 1.0)
        };
        let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, height, 0.0], ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(3) }];
        assert!(physics.add(&mut vehicles[0]));
        Some((physics, vehicles, floored_here))
    }

    /// One tick of a vehicle put by [`put_sent`], with what `off` switches
    /// off of it.
    fn tick_sent(physics: &mut Physics, vehicles: &mut [Vehicle], tick: u32, off: Off) {
        use std::sync::atomic::Ordering::Relaxed;
        physics.tick_logic(vehicles, tick);
        if off.motors {
            let joints: Vec<JointId> = physics.bodies[0].joints.iter().flatten().copied().collect();
            for id in joints {
                physics.space.drive_joint(id, false, 0.0, 0.0, false);
            }
        }
        sw_core::space::SET_COLLIDES.store(!off.contacts, Relaxed);
        physics.step(vehicles, tick);
        sw_core::space::SET_COLLIDES.store(true, Relaxed);
    }

    /// Where each piece of the first vehicle is, from the piece of its
    /// reference body and in that piece's directions: its centre, and how
    /// it is turned against that piece.
    fn piece_places(physics: &Physics, reference: usize) -> Vec<([f64; 3], [f64; 4])> {
        let body = &physics.bodies[0];
        let Some(r) = physics.space.frame(body.pieces[reference].id) else { return Vec::new() };
        let back = [-r.rotation[0], -r.rotation[1], -r.rotation[2], r.rotation[3]];
        body.pieces
            .iter()
            .map(|p| {
                let f = physics.space.frame(p.id).unwrap();
                let at = crate::vehicle::rotate(back, [0, 1, 2].map(|i| f.centre[i] - r.centre[i]));
                (at, quat_mul(back.map(f64::from), f.rotation.map(f64::from)))
            })
            .collect()
    }

    fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
        let ([ax, ay, az, aw], [bx, by, bz, bw]) = (a, b);
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    }

    /// The pieces that fill the same cells at the spawn, by the kinds of
    /// component on each side at those cells: one line for each pair of
    /// pieces, `a-b: cells [kinds of a | kinds of b]`, the most first.
    fn overlaps_by_kind(plan: &sw_core::blueprint::Blueprint, catalog: &mut sw_core::definition::Catalog, piece_of: &[usize]) -> Vec<String> {
        let mut owners: HashMap<[i32; 3], Vec<(usize, String)>> = HashMap::default();
        for (b, body) in plan.bodies.iter().enumerate() {
            for c in &body.components {
                let Ok(kind) = catalog.get(&c.definition) else { continue };
                let stretched = c.rotation.iter().any(|v| v.abs() > 1);
                let name = if stretched { format!("{}(stretched)", c.definition) } else { c.definition.to_string() };
                for cell in sw_core::mass::solid_cells(c, &kind).unwrap_or_default() {
                    owners.entry(cell).or_default().push((piece_of[b], name.clone()));
                }
            }
        }
        let mut pairs: HashMap<(usize, usize), (usize, HashMap<String, usize>, HashMap<String, usize>)> = HashMap::default();
        for found in owners.values() {
            for (i, (a, ka)) in found.iter().enumerate() {
                for (b, kb) in &found[i + 1..] {
                    if a == b {
                        continue;
                    }
                    let ((a, ka), (b, kb)) = if a < b { ((a, ka), (b, kb)) } else { ((b, kb), (a, ka)) };
                    let entry = pairs.entry((*a, *b)).or_default();
                    entry.0 += 1;
                    *entry.1.entry(ka.clone()).or_default() += 1;
                    *entry.2.entry(kb.clone()).or_default() += 1;
                }
            }
        }
        let top = |kinds: &HashMap<String, usize>| {
            let mut kinds: Vec<(&String, &usize)> = kinds.iter().collect();
            kinds.sort_by(|x, y| y.1.cmp(x.1).then(x.0.cmp(y.0)));
            kinds.iter().take(3).map(|(k, n)| format!("{n} {k}")).collect::<Vec<_>>().join(", ")
        };
        let mut pairs: Vec<_> = pairs.into_iter().collect();
        pairs.sort_by(|x, y| y.1 .0.cmp(&x.1 .0).then(x.0.cmp(&y.0)));
        pairs.iter().map(|((a, b), (n, ka, kb))| format!("{a}-{b}: {n} [{} | {}]", top(ka), top(kb))).collect()
    }

    /// How far each piece has gone from where it was against the
    /// reference piece: metres, and radians turned.
    fn gone_from(built: &[([f64; 3], [f64; 4])], now: &[([f64; 3], [f64; 4])]) -> Vec<(f64, f64)> {
        built
            .iter()
            .zip(now)
            .map(|((a, qa), (b, qb))| {
                let d = (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt();
                let dot = (0..4).map(|i| qa[i] * qb[i]).sum::<f64>().abs().min(1.0);
                (d, 2.0 * dot.acos())
            })
            .collect()
    }

    /// A sent vehicle's first two seconds, tick by tick where it matters
    /// (`SW_DUMP_DIR`, `SW_GAME_ROM`), and then every two seconds to
    /// twenty, with its logic working: which piece leaves its place first
    /// and how fast, which joint is furthest from what it holds, what the
    /// parts push with. Prints, checks nothing: for finding what throws a
    /// vehicle about.
    #[test]
    fn what_moves_in_a_sent_vehicle_afloat() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        for sent in sent_in_pieces(&mut catalog, &dump) {
            let index = sent.index;
            let Some((mut physics, mut vehicles, on_floor)) = put_sent(&sent, &mut catalog, Off::default()) else { continue };
            let assembly = vehicles[0].definition.assembly.clone().unwrap();
            let reference = assembly.piece_of[assembly.reference];
            let name = |pair: usize| sent.plan.bodies[sent.pairs[pair].a.0].components[sent.pairs[pair].a.1].definition.to_string();
            eprintln!(
                "vehicle sample {index}: {} bodies in {} pieces, {} joint(s), {}; piece masses {:?}",
                sent.plan.bodies.len(),
                assembly.pieces.len(),
                assembly.links.len(),
                if on_floor { "on a floor" } else { "afloat" },
                assembly.pieces.iter().map(|p| p.mass.round() as i64).collect::<Vec<_>>()
            );
            // Which pieces joints join to the reference piece, how many
            // joints each has, and the wheels on each.
            let mut set: Vec<usize> = (0..assembly.pieces.len()).collect();
            fn root(set: &[usize], mut at: usize) -> usize {
                while set[at] != at {
                    at = set[at];
                }
                at
            }
            for link in &assembly.links {
                let (a, b) = (root(&set, link.pieces[0]), root(&set, link.pieces[1]));
                set[a.max(b)] = a.min(b);
            }
            let main = root(&set, reference);
            let wheels: Vec<usize> = vehicles[0].logic.as_ref().map_or_else(Vec::new, |l| l.drive().wheels.iter().map(|w| assembly.piece_of[w.body as usize]).collect());
            // Solid cells two pieces both fill.
            let key = |c: &[f32; 3]| c.map(|v| (v * 4.0).round() as i32);
            let mut owners: HashMap<[i32; 3], Vec<usize>> = HashMap::default();
            for (p, piece) in assembly.pieces.iter().enumerate() {
                for cell in &piece.hull.cells[..piece.hull.solid] {
                    owners.entry(key(cell)).or_default().push(p);
                }
            }
            let pieces: Vec<String> = (0..assembly.pieces.len())
                .map(|p| {
                    let joints = assembly.links.iter().filter(|l| l.pieces.contains(&p)).count();
                    let free = if root(&set, p) == main { "" } else { "F" };
                    let piece = &assembly.pieces[p].hull;
                    let shared = piece.cells[..piece.solid].iter().filter(|c| owners[&key(c)].len() > 1).count();
                    format!("{p}{free}:j{joints}w{}o{shared}/{}", wheels.iter().filter(|w| **w == p).count(), piece.solid)
                })
                .collect();
            // What the pieces outside the reference piece's set are made
            // of: the three commonest kinds of component, pieces alike
            // put together.
            let mut alike: std::collections::BTreeMap<String, Vec<usize>> = std::collections::BTreeMap::new();
            for p in (0..assembly.pieces.len()).filter(|p| root(&set, *p) != main) {
                let mut kinds: HashMap<&str, usize> = HashMap::default();
                for b in &assembly.pieces[p].bodies {
                    for c in &sent.plan.bodies[*b].components {
                        *kinds.entry(&c.definition).or_default() += 1;
                    }
                }
                let mut kinds: Vec<(&str, usize)> = kinds.into_iter().collect();
                kinds.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(b.0)));
                let said: Vec<String> = kinds.iter().take(3).map(|(k, n)| format!("{n} {k}")).collect();
                alike.entry(said.join(", ")).or_default().push(p);
            }
            for (kinds, pieces) in &alike {
                eprintln!("vehicle sample {index} free pieces {pieces:?}: {kinds}");
            }
            for few in pieces.chunks(13) {
                eprintln!("vehicle sample {index} pieces (F free; joints, wheels; ref {reference}): {}", few.join(" "));
            }
            // The joints as built: how far each is from what it holds, and
            // where it stands against its limits.
            let ids: Vec<Option<JointId>> = physics.bodies[0].joints.clone();
            let mut built_wrong = Vec::new();
            for (l, link) in assembly.links.iter().enumerate() {
                let Some(Some(id)) = ids.get(link.pair) else { continue };
                let [lin, ang] = physics.space.joint_error(*id).unwrap();
                let at = physics.space.joint_position(*id).unwrap();
                let outside = link.limits.is_some_and(|[lo, hi]| at < lo - 1e-3 || at > hi + 1e-3);
                if lin > 0.01 || ang > 0.01 || outside {
                    built_wrong.push(format!("{l}:{} p{}-{} {lin:.2}m {ang:.2}rad at {at:.2} in {:?}", name(link.pair), link.pieces[0], link.pieces[1], link.limits.map(|l| l.map(|v| (v * 100.0).round() / 100.0))));
                }
            }
            eprintln!("vehicle sample {index} built: {} of {} joint(s) off: {}", built_wrong.len(), assembly.links.len(), built_wrong.iter().take(4).cloned().collect::<Vec<_>>().join("; "));
            let built = piece_places(&physics, reference);
            let lean_of = |rot: [f32; 4]| f64::from(1.0 - 2.0 * (rot[0] * rot[0] + rot[2] * rot[2])).clamp(-1.0, 1.0).acos();
            let shown = [1u32, 2, 5, 10, 20, 60];
            for tick in 1..=1250u32 {
                tick_sent(&mut physics, &mut vehicles, tick, Off::default());
                if tick == 1 {
                    eprintln!("vehicle sample {index}: {} connection(s) after tick 1", physics.connections());
                    // The pieces fastest after the first step, and the
                    // pieces each shares solid cells with.
                    let mut fast: Vec<(f64, f64, usize)> = physics.bodies[0]
                        .pieces
                        .iter()
                        .enumerate()
                        .map(|(p, piece)| {
                            let f = physics.space.frame(piece.id).unwrap();
                            let len = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                            (len(f.velocity), len(f.spin), p)
                        })
                        .collect();
                    fast.sort_by(|a, b| b.0.total_cmp(&a.0));
                    let said: Vec<String> = fast.iter().take(10).map(|(v, w, p)| format!("p{p} {v:.1} m/s {w:.1} rad/s")).collect();
                    eprintln!("vehicle sample {index} fastest after tick 1: {}", said.join(", "));
                    // The joints of the five that spin fastest: what they
                    // are, where, and what their motors were told.
                    let mut spinning = fast.clone();
                    spinning.sort_by(|a, b| b.1.total_cmp(&a.1));
                    let spinning: Vec<usize> = spinning.iter().take(5).map(|f| f.2).collect();
                    let drive = vehicles[0].logic.as_ref().map(|l| l.drive());
                    for (l, link) in assembly.links.iter().enumerate().filter(|(_, l)| l.pieces.iter().any(|p| spinning.contains(p))) {
                        let j = drive.and_then(|d| d.joints.iter().find(|j| j.pair as usize == link.pair));
                        let r = |v: [f64; 3]| v.map(|x| (x * 100.0).round() / 100.0);
                        let axis = if link.motion == sw_core::joint::Motion::Slider { link.frames[0].axes[0] } else { link.frames[0].axes[2] };
                        eprintln!(
                            "vehicle sample {index} joint {l} {} p{}-{} {:?} at {:?} axis {:?}; {}",
                            name(link.pair),
                            link.pieces[0],
                            link.pieces[1],
                            link.motion,
                            r(link.frames[0].origin),
                            r(axis),
                            j.map_or("not driven".to_owned(), |j| format!(
                                "{:?} sgn {} in {:.2} told {:.2} with {:.0} reads {:.3}",
                                j.params.mode, j.params.sign, j.state.axis_value, j.state.command.target, j.state.command.strength, j.state.reading
                            ))
                        );
                    }
                    let mut shared: std::collections::BTreeMap<(usize, usize), usize> = std::collections::BTreeMap::new();
                    for owners in owners.values().filter(|o| o.len() > 1) {
                        for (i, a) in owners.iter().enumerate() {
                            for b in &owners[i + 1..] {
                                *shared.entry((*a.min(b), *a.max(b))).or_default() += 1;
                            }
                        }
                    }
                    let said: Vec<String> = shared.iter().map(|((a, b), n)| format!("{a}-{b}:{n}")).collect();
                    for few in said.chunks(16) {
                        eprintln!("vehicle sample {index} pieces that share cells: {}", few.join(" "));
                    }
                    // Each connector: its piece, whether it holds and
                    // attracts, and the nearest one it could mate with.
                    if let Some(logic) = vehicles[0].logic.as_ref().filter(|_| std::env::var("SW_TRACE_CONNECTORS").is_ok()) {
                        let all = logic.connectors();
                        let said: Vec<String> = all
                            .iter()
                            .map(|c| {
                                let near = all
                                    .iter()
                                    .filter(|o| o.body != c.body && sw_core::logic::connector::mates(c.kind, o.kind))
                                    .map(|o| ((0..3).map(|i| (o.point[i] - c.point[i]).powi(2)).sum::<f64>().sqrt(), assembly.piece_of[o.body as usize]))
                                    .min_by(|a, b| a.0.total_cmp(&b.0));
                                let near = near.map_or("-".to_owned(), |(d, p)| format!("p{p} {d:.2}"));
                                format!("k{} p{}{}{} {near}", c.kind, assembly.piece_of[c.body as usize], if c.connected { "C" } else { "" }, if c.is_attracting { "A" } else { "" })
                            })
                            .collect();
                        for few in said.chunks(10) {
                            eprintln!("vehicle sample {index} connectors: {}", few.join("; "));
                        }
                    }
                }
                if tick == 2 {
                    // The nozzles that burn, and what their triggers are
                    // linked from.
                    let drive = vehicles[0].logic.as_ref().map(|l| l.drive());
                    for r in drive.map_or(&[][..], |d| &d.rockets[..]) {
                        let sw_core::drive::train::RocketKind::Nozzle { state, params, .. } = &r.kind else { continue };
                        if !state.triggered {
                            continue;
                        }
                        let body = &sent.plan.bodies[r.body as usize];
                        let near = |c: &&sw_core::blueprint::ComponentPlan| {
                            let at = c.place_point([0.0; 3]);
                            (0..3).map(|i| (at[i] - r.position[i] as f32).powi(2)).sum::<f32>()
                        };
                        let Some(nozzle) = body.components.iter().filter(|c| c.definition.contains("nozzle")).min_by(|a, b| near(a).total_cmp(&near(b))) else { continue };
                        let kind = catalog.get(&nozzle.definition).unwrap();
                        let mut from = Vec::new();
                        for node in kind.nodes.iter().filter(|n| n.kind == 0 && !n.is_output) {
                            let cell = nozzle.place(node.position);
                            for link in sent.plan.links.iter().filter(|l| l.kind == 0 && l.to == cell) {
                                let source = sent.plan.bodies.iter().flat_map(|b| &b.components).find(|c| {
                                    catalog.get(&c.definition).is_ok_and(|k| k.nodes.iter().any(|n| n.is_output && n.kind == 0 && c.place(n.position) == link.from))
                                });
                                from.push(source.map_or("nothing".to_owned(), |c| c.definition.to_string()));
                            }
                        }
                        let island = r.island.and_then(|i| drive.map(|d| &d.islands[i as usize]));
                        eprintln!(
                            "vehicle sample {index} lit nozzle {} (r {:?}) on piece {}: trigger linked from {from:?}; {} units a tick, thrust {} N; island {:?}",
                            nozzle.definition,
                            nozzle.rotation,
                            assembly.piece_of[r.body as usize],
                            params.per_tick,
                            params.thrust(),
                            island.map(|i| (i.fuel_capacity, i.fuel_burned))
                        );
                    }
                }
                if !(shown.contains(&tick) || tick % 300 == 0) {
                    continue;
                }
                let gone = gone_from(&built, &piece_places(&physics, reference));
                let (worst, &(d, turned)) = gone.iter().enumerate().max_by(|a, b| (a.1 .0 + a.1 .1).total_cmp(&(b.1 .0 + b.1 .1))).unwrap();
                let body = &physics.bodies[0];
                let speed = |p: usize| {
                    let (f, r) = (physics.space.frame(body.pieces[p].id).unwrap(), physics.space.frame(body.pieces[reference].id).unwrap());
                    let v = (0..3).map(|i| (f.velocity[i] - r.velocity[i]).powi(2)).sum::<f64>().sqrt();
                    let w = (0..3).map(|i| (f.spin[i] - r.spin[i]).powi(2)).sum::<f64>().sqrt();
                    (v, w)
                };
                let (v, w) = speed(worst);
                // The joint furthest from what it holds.
                let mut joint = String::from("-");
                let mut most = 0.0;
                for (l, link) in assembly.links.iter().enumerate() {
                    let Some(Some(id)) = ids.get(link.pair) else { continue };
                    let [lin, ang] = physics.space.joint_error(*id).unwrap();
                    if lin + ang > most {
                        most = lin + ang;
                        let at = physics.space.joint_position(*id).unwrap();
                        joint = format!("{l}:{} p{}-{} {lin:.3}m {ang:.3}rad at {at:.2}", name(link.pair), link.pieces[0], link.pieces[1]);
                    }
                }
                // What the parts pushed with, most on one piece.
                let v0 = &vehicles[0];
                let mut on = vec![[0.0f64; 3]; body.pieces.len()];
                let mut lit = 0;
                if let Some(drive) = v0.logic.as_ref().map(|l| l.drive()) {
                    for (b, push) in drive.pushes_on_bodies() {
                        let p = body.piece_of.get(b as usize).copied().unwrap_or(0);
                        (0..3).for_each(|i| on[p][i] += f64::from(push.force[i]));
                    }
                    lit = drive.rockets.iter().filter(|r| matches!(&r.kind, sw_core::drive::train::RocketKind::Nozzle { state, .. } if state.triggered)).count();
                }
                let (pushed, force) = on.iter().enumerate().map(|(p, f)| (p, (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt())).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap_or((0, 0.0));
                let motors = v0.logic.as_ref().map_or(0, |l| l.drive().joints.iter().filter(|j| j.state.command.on).count());
                eprintln!(
                    "vehicle sample {index} tick {tick}: lean {:.2} h {:.1}; piece {worst} ({:.0} kg) gone {d:.3} m {turned:.3} rad at {v:.2} m/s {w:.2} rad/s; worst joint {joint}; most push {force:.0} N on piece {pushed}; {motors} motors, {lit} lit",
                    lean_of(v0.transform.rot),
                    v0.transform.pos[1],
                    assembly.pieces[worst].mass
                );
            }
        }
    }

    /// The first second of a sent vehicle (`SW_DUMP_DIR`, `SW_GAME_ROM`)
    /// with its rockets switched off: after a few ticks, the pieces that
    /// move fastest, the joint furthest from what it holds, what pushes
    /// most, and the joints of the fastest piece with what drives them.
    /// Prints, checks nothing.
    #[test]
    fn what_moves_first_in_a_sent_vehicle_with_switches() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let none = Off::default();
        for sent in sent_in_pieces(&mut catalog, &dump) {
            for (name, off) in [("rockets off", Off { rockets: true, ..none })] {
                let Some((mut physics, mut vehicles, _)) = put_sent(&sent, &mut catalog, off) else { break };
                let assembly = vehicles[0].definition.assembly.clone().unwrap();
                let ids: Vec<Option<JointId>> = physics.bodies[0].joints.clone();
                for tick in 1..=60u32 {
                    tick_sent(&mut physics, &mut vehicles, tick, off);
                    if ![1, 3, 10, 14, 18, 22, 26, 30, 60].contains(&tick) {
                        continue;
                    }
                    let body = &physics.bodies[0];
                    let mut fast: Vec<(f64, usize)> = body
                        .pieces
                        .iter()
                        .enumerate()
                        .map(|(p, piece)| {
                            let f = physics.space.frame(piece.id).unwrap();
                            ((0..3).map(|i| f.velocity[i].powi(2)).sum::<f64>().sqrt(), p)
                        })
                        .collect();
                    fast.sort_by(|a, b| b.0.total_cmp(&a.0));
                    let mut worst = (0.0, String::new());
                    for (l, link) in assembly.links.iter().enumerate() {
                        let Some(Some(id)) = ids.get(link.pair) else { continue };
                        let [lin, ang] = physics.space.joint_error(*id).unwrap();
                        if lin + ang > worst.0 {
                            worst = (lin + ang, format!("{l} p{}-{} {lin:.3} m {ang:.3} rad", link.pieces[0], link.pieces[1]));
                        }
                    }
                    let said: Vec<String> = fast.iter().take(4).map(|(v, p)| format!("p{p} {v:.1}")).collect();
                    let mut on = vec![0.0f64; body.pieces.len()];
                    if let Some(drive) = vehicles[0].logic.as_ref().map(|l| l.drive()) {
                        for (b, push) in drive.pushes_on_bodies() {
                            let p = body.piece_of.get(b as usize).copied().unwrap_or(0);
                            on[p] += push.force.iter().map(|f| f64::from(*f).powi(2)).sum::<f64>().sqrt();
                        }
                    }
                    let (most, pushed) = on.iter().enumerate().fold((0.0, 0), |m, (p, f)| if *f > m.0 { (*f, p) } else { m });
                    if tick == 18 || tick == 22 {
                        let drive = vehicles[0].logic.as_ref().map(|l| l.drive());
                        for link in assembly.links.iter().filter(|l| l.pieces.contains(&fast[0].1)) {
                            let j = drive.and_then(|d| d.joints.iter().find(|j| j.pair as usize == link.pair));
                            let half = &sent.plan.bodies[sent.pairs[link.pair].a.0].components[sent.pairs[link.pair].a.1];
                            let name = &half.definition;
                            // Where its number input is linked from.
                            let kind = catalog.get(name).unwrap();
                            for node in kind.nodes.iter().filter(|n| n.kind == 1 && !n.is_output) {
                                let cell = half.place(node.position);
                                for link in sent.plan.links.iter().filter(|l| l.kind == 1 && l.to == cell) {
                                    let source = sent.plan.bodies.iter().flat_map(|b| &b.components).find(|c| {
                                        catalog.get(&c.definition).is_ok_and(|k| {
                                            sw_core::mass::solid_cells(c, &k).unwrap_or_default().contains(&link.from)
                                                || k.voxels.iter().any(|v| c.place(v.position) == link.from)
                                        })
                                    });
                                    eprintln!("vehicle sample {} {name}: number input from {}", sent.index, source.map_or("nothing".to_owned(), |c| c.definition.to_string()));
                                }
                            }
                            eprintln!(
                                "vehicle sample {} {name} p{}-{}: {}",
                                sent.index,
                                link.pieces[0],
                                link.pieces[1],
                                j.map_or("not driven".to_owned(), |j| format!(
                                    "{:?} gear {} iv {} in {:.2} told {:.2} with {:.0} reads {:.3} limits {:?}",
                                    j.params.mode, j.params.gear, j.params.input_velocity, j.state.axis_value, j.state.command.target, j.state.command.strength, j.state.reading, j.params.limits
                                ))
                            );
                        }
                    }
                    eprintln!(
                        "vehicle sample {} {name} tick {tick}: fastest (m/s) {}; worst joint {}; pushes most {most:.0} N on p{pushed}; {} connection(s)",
                        sent.index,
                        said.join(", "),
                        worst.1,
                        physics.connections()
                    );
                }
            }
        }
    }

    /// For each piece of an assembly, the heaviest piece of the set that
    /// joints join it to: what it is measured against, as one vehicle of
    /// the original.
    fn set_references(assembly: &sw_core::joint::Assembly) -> Vec<usize> {
        let mut set: Vec<usize> = (0..assembly.pieces.len()).collect();
        let root = |set: &[usize], mut at: usize| {
            while set[at] != at {
                at = set[at];
            }
            at
        };
        for link in &assembly.links {
            let (a, b) = (root(&set, link.pieces[0]), root(&set, link.pieces[1]));
            set[a.max(b)] = a.min(b);
        }
        let mut heaviest: HashMap<usize, usize> = HashMap::default();
        for p in 0..assembly.pieces.len() {
            let r = root(&set, p);
            let best = heaviest.entry(r).or_insert(p);
            if assembly.pieces[p].mass > assembly.pieces[*best].mass {
                *best = p;
            }
        }
        (0..assembly.pieces.len()).map(|p| heaviest[&root(&set, p)]).collect()
    }

    /// How far each piece is from where it was built against the heaviest
    /// piece of its set (`references`), now: metres, radians.
    fn gone_in_sets(physics: &Physics, references: &[usize], built: &[([f64; 3], [f64; 4])]) -> Vec<(f64, f64)> {
        let now: Vec<([f64; 3], [f64; 4])> = (0..references.len()).map(|p| piece_places(physics, references[p])[p]).collect();
        gone_from(built, &now)
    }

    /// Sent vehicles (`SW_DUMP_DIR`, `SW_GAME_ROM`) left alone for twenty
    /// seconds, with their logic and without: how far their pieces go from
    /// where they were built, each against the heaviest piece of its set,
    /// and how far the heaviest piece goes in the world. Prints, checks
    /// nothing.
    #[test]
    fn which_sent_vehicles_stand_still() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let none = Off::default();
        // Under each library this program has (`SW_BACKENDS=rapier` for
        // rapier alone).
        let mut backends = vec![("rapier", sw_core::space::Backend::Rapier)];
        if sw_core::space::backend::BULLET_BUILT && std::env::var("SW_BACKENDS").map_or(true, |b| b.contains("bullet")) {
            backends.push(("bullet", sw_core::space::Backend::Bullet));
        }
        for sent in sent_in_pieces(&mut catalog, &dump) {
            for &(label, backend) in &backends {
            sw_core::space::with_backend(backend, || {
            for (name, off) in [("as it is", none), ("logic off", Off { logic: true, ..none })] {
                let Some((mut physics, mut vehicles, floor)) = put_sent(&sent, &mut catalog, off) else { break };
                let assembly = vehicles[0].definition.assembly.clone().unwrap();
                let references = set_references(&assembly);
                let built: Vec<([f64; 3], [f64; 4])> = (0..references.len()).map(|p| piece_places(&physics, references[p])[p]).collect();
                let main = assembly.piece_of[assembly.reference];
                let start = physics.space.frame(physics.bodies[0].pieces[main].id).unwrap();
                let mut said = Vec::new();
                for tick in 1..=1200u32 {
                    tick_sent(&mut physics, &mut vehicles, tick, off);
                    if [60, 300, 1200].contains(&tick) {
                        let gone = gone_in_sets(&physics, &references, &built);
                        let (worst, most) = gone.iter().enumerate().fold((0, 0.0), |m, (p, g)| if g.0 > m.1 { (p, g.0) } else { m });
                        let turned = gone.iter().map(|g| g.1).fold(0.0, f64::max);
                        let far = gone.iter().filter(|g| g.0 > 0.05).count();
                        let f = physics.space.frame(physics.bodies[0].pieces[main].id).unwrap();
                        let moved = (0..3).map(|i| (f.centre[i] - start.centre[i]).powi(2)).sum::<f64>().sqrt();
                        said.push(format!("{}s {most:.2} m (p{worst}) {turned:.2} rad, {far} > 5 cm, main moved {moved:.2} m", tick / 60));
                    }
                }
                eprintln!("vehicle sample [{label}] {} {} {name}: {}", sent.index, if floor { "floor" } else { "afloat" }, said.join("; "));
            }
            });
            }
        }
    }

    /// The game's propeller, rudder and aircraft propeller (`SW_GAME_ROM`) in a
    /// closed box of blocks are inside (`vt+808`), each with its sample
    /// cell in the box's volume; on the box's floor outside, not. Inside,
    /// a propeller and a rotor push nothing (`sub_140252E50`, the gates
    /// at 0x140253753 and 0x140253BB2) and a rudder's plate pushes
    /// nothing (`sub_1402F2810`, every force behind `comp+376 == 0`).
    #[test]
    fn a_part_in_a_closed_compartment_is_inside_and_one_outside_is_not() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let c = |name: &str, [x, y, z]: [i32; 3]| format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        // A box of 31: its inside is the cells 1 to 29 of each axis, room
        // for a propeller's blades.
        let size = 31;
        let on = |v: i32| v == 0 || v == size - 1;
        let shell: String = (0..size)
            .flat_map(|x| (0..size).flat_map(move |y| (0..size).map(move |z| [x, y, z])))
            .filter(|[x, y, z]| on(*x) || on(*y) || on(*z))
            .map(|cell| c("01_block", cell))
            .collect();
        for part in ["propeller", "rudder", "aircraft_propeller"] {
            let mut seen = Vec::new();
            for (place, want) in [([15, 3, 15], true), ([15, 32, 15], false)] {
                let text = format!("<vehicle><bodies><body><components>{shell}{}</components></body></bodies></vehicle>", c(part, place));
                let plan = sw_core::blueprint::Blueprint::parse(&text).unwrap();
                let logic = sw_core::logic::Logic::of(&plan, &mut catalog);
                let d = logic.drive();
                let inside: Vec<bool> = d.propellers.iter().map(|p| p.inside).chain(d.rotors.iter().map(|r| r.inside)).chain(d.rudders.iter().map(|r| r.inside)).collect();
                assert_eq!(inside, [want], "{part} at {place:?}");
                seen.push(inside[0]);
            }
            eprintln!("physics: compartments {part}: in the box {}, on top of it {}", seen[0], seen[1]);
        }
    }

    /// Which rocket parts sit in a closed compartment of their body
    /// (`comp+2144`): of the game's own vehicles with rockets
    /// (`SW_GAME_ROM`) and of sent ones (`SW_DUMP_DIR`, if set). The
    /// game's presets' nozzles all fire in the original's recordings
    /// (`space_rocket_fire`, `missile_*_fire`): none of theirs is inside.
    #[test]
    fn which_rocket_nozzles_sit_in_a_compartment() {
        use sw_core::drive::train::RocketKind;
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let told = |name: &str, logic: &sw_core::logic::Logic| -> (usize, usize) {
            let rockets = &logic.drive().rockets;
            let nozzles: Vec<&sw_core::drive::train::Rocket> = rockets.iter().filter(|r| matches!(r.kind, RocketKind::Nozzle { .. })).collect();
            let inside = nozzles.iter().filter(|r| r.inside).count();
            let fins = rockets.iter().filter(|r| r.fins.is_some());
            let fins_inside = fins.clone().filter(|r| r.inside).count();
            eprintln!("physics: rockets {name}: {} nozzle(s), {inside} in a compartment; {} with fins, {fins_inside} in one; at {:?}", nozzles.len(), fins.count(), nozzles.iter().map(|r| (r.body, r.position, r.inside)).collect::<Vec<_>>());
            let d = logic.drive();
            let count = |all: usize, inside: usize| format!("{inside} of {all}");
            eprintln!(
                "physics: compartments {name}: inside are propellers {}, rotors {}, rudders {}, jet parts {}",
                count(d.propellers.len(), d.propellers.iter().filter(|p| p.inside).count()),
                count(d.rotors.len(), d.rotors.iter().filter(|r| r.inside).count()),
                count(d.rudders.len(), d.rudders.iter().filter(|r| r.inside).count()),
                count(d.jet_parts.len(), d.jet_parts.iter().filter(|j| j.inside).count())
            );
            let intake = |j: &&sw_core::drive::train::JetPart| d.jets[j.chain as usize].params[j.part as usize].kind == sw_core::flight::attributes::JET_INTAKE;
            eprintln!(
                "physics: compartments {name}: jet intakes inside {}",
                count(d.jet_parts.iter().filter(intake).count(), d.jet_parts.iter().filter(intake).filter(|j| j.inside).count())
            );
            (nozzles.len(), inside)
        };
        let mut presets = 0;
        for dir in ["data/preset_vehicles_advanced", "data/missions/default_ai_aircraft", "data/missions/default_mission_locations", "data/missions/dlc_weapons_ai"] {
            let Ok(entries) = std::fs::read_dir(rom.join(dir)) else { continue };
            let mut files: Vec<_> = entries.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "xml")).collect();
            files.sort();
            for file in files {
                let text = String::from_utf8_lossy(&std::fs::read(&file).unwrap()).into_owned();
                if !text.contains("rocket") {
                    continue;
                }
                let Ok(definition) = crate::vehicle::Definition::parse(&text, Some(&mut catalog)) else { continue };
                let Some(logic) = definition.logic.as_ref() else { continue };
                if logic.drive().rockets.is_empty() {
                    continue;
                }
                let name = format!("{}/{}", dir.rsplit('/').next().unwrap(), file.file_stem().unwrap().to_string_lossy());
                let (nozzles, inside) = told(&name, logic);
                if dir.ends_with("advanced") {
                    presets += nozzles;
                    assert_eq!(inside, 0, "{name}: the original's recordings show its nozzles fire");
                }
            }
        }
        assert!(presets > 0, "the game's presets have nozzles");
        // Every vehicle sent, each file once, with its bodies' compartments.
        if let Ok(dump) = std::env::var("SW_DUMP_DIR") {
            let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(&dump).into_iter().flatten().flatten().map(|e| e.path()).collect();
            files.retain(|p| p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("spawn-") && n.to_string_lossy().ends_with(".bin")));
            files.sort();
            for (index, file) in files.iter().enumerate() {
                let bytes = std::fs::read(file).unwrap();
                let Ok(read) = sw_core::binary::to_xml_as(&bytes, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))) else { continue };
                let Ok(plan) = sw_core::blueprint::Blueprint::parse(&read.xml) else { continue };
                let logic = sw_core::logic::Logic::of(&plan, &mut catalog);
                let d = logic.drive();
                if d.rockets.is_empty() && d.propellers.is_empty() && d.rotors.is_empty() && d.rudders.is_empty() && d.jet_parts.is_empty() {
                    continue;
                }
                told(&format!("sample {index} ({})", file.file_name().unwrap().to_string_lossy()), &logic);
                for (b, body) in plan.bodies.iter().enumerate() {
                    let nozzles: Vec<String> = body
                        .components
                        .iter()
                        .filter(|c| c.definition.contains("rocket_nozzle"))
                        .map(|c| format!("{}@{:?} r{:?}", c.definition, c.position, c.rotation))
                        .collect();
                    if nozzles.is_empty() {
                        continue;
                    }
                    let Ok(kinds) = body.components.iter().map(|c| catalog.get(&c.definition)).collect::<Result<Vec<_>, _>>() else { continue };
                    let plates: Vec<[u32; 2]> = body.components.iter().zip(&kinds).map(|(c, k)| if k.class == sw_core::definition::CLASS_MICROPROCESSOR { c.chip.unwrap_or([1, 1]) } else { [0, 0] }).collect();
                    let cells = sw_core::state::compartments(&body.components, &kinds, &plates);
                    let mass: f32 = kinds.iter().map(|k| k.mass).sum();
                    eprintln!(
                        "physics: rockets sample {index} body {b}: {} component(s), {mass:.0} kg, compartment cells {}; nozzles {}",
                        body.components.len(),
                        cells.as_ref().map_or_else(|e| format!("none ({e})"), |c| c.len().to_string()),
                        nozzles.join(", ")
                    );
                }
            }
        }
    }

    /// Sent vehicles (`SW_DUMP_DIR`, `SW_GAME_ROM`) left alone for twenty
    /// seconds: the first tick at which anything of the drive, the logic's
    /// numbers or the bodies' places is no number, and what it is. Prints,
    /// checks nothing.
    #[test]
    fn what_is_first_no_number_in_a_sent_vehicle() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let none = Off::default();
        for sent in sent_in_pieces(&mut catalog, &dump) {
            let Some((mut physics, mut vehicles, _)) = put_sent(&sent, &mut catalog, none) else { continue };
            let mut numbers_bad = 0usize;
            let mut found = Vec::new();
            for tick in 1..=1200u32 {
                tick_sent(&mut physics, &mut vehicles, tick, none);
                let Some(logic) = vehicles[0].logic.as_mut() else { break };
                let bad: Vec<usize> = logic.values_mut().1.iter().enumerate().filter(|(_, v)| !v.is_finite()).map(|(i, _)| i).collect();
                if bad.len() != numbers_bad {
                    eprintln!("vehicle sample {} tick {tick}: {} number(s) of the logic are no number, the first at {:?}", sent.index, bad.len(), &bad[..bad.len().min(8)]);
                    // The parts that name those places (by how they print).
                    if numbers_bad == 0 {
                        for place in bad.iter().take(20) {
                            // The gate whose seven number slots hold it, or
                            // the microprocessor whose slots start nearest
                            // below it.
                            let place = *place as u32;
                            let gate = logic.gates().iter().enumerate().find(|(_, g)| (g.numbers..g.numbers + 7).contains(&place));
                            let chip = logic.chips().iter().enumerate().filter(|(_, c)| c.places()[1] <= place).max_by_key(|(_, c)| c.places()[1]);
                            let named = match (gate, chip) {
                                (Some((i, g)), _) => format!("gate {i} of type {} mode {} slot {} ({g:?})", g.gate_type, g.mode, place - g.numbers),
                                (None, Some((i, c))) => format!("microprocessor {i}, {} past its first number slot; {} part(s) inside, {} script(s)", place - c.places()[1], c.size().0, c.scripts().len()),
                                (None, None) => String::from("neither a gate's nor a microprocessor's"),
                            };
                            eprintln!("vehicle sample {} tick {tick}: place {place}: {}", sent.index, &named[..named.len().min(330)]);
                        }
                    }
                    if numbers_bad == 0 {
                        for (i, chip) in logic.chips().iter().enumerate() {
                            let inside = chip.no_numbers();
                            // Only where it begins: a microprocessor whose
                            // first such part is a script, not one that was
                            // handed it.
                            let Some(first) = inside.iter().min_by_key(|line| line.split(' ').nth(1).and_then(|n| n.parse::<u32>().ok()).unwrap_or(u32::MAX)) else { continue };
                            if !first.contains("Lua") {
                                continue;
                            }
                            eprintln!("vehicle sample {} tick {tick}: begins in microprocessor {i} ({} bad): {}", sent.index, inside.len(), &first[..first.len().min(200)]);
                            for (n, given) in chip.script_inputs().iter().enumerate() {
                                let numbers: Vec<String> = given.numbers.iter().enumerate().filter(|(_, v)| **v != 0.0).map(|(c, v)| format!("{}={v}", c + 1)).collect();
                                let script = &chip.scripts()[n];
                                eprintln!("vehicle sample {} tick {tick}:   script {n} of microprocessor {i}: {} byte(s), error {:?}; given numbers [{}]", sent.index, script.source().len(), script.error(), numbers.join(" "));
                                // The lines of it that divide or call the
                                // mathematics, to see what makes the
                                // number: shown, not kept.
                                let text = String::from_utf8_lossy(script.source());
                                for line in text.lines().filter(|l| l.contains("0/0") || text.len() < 200).take(6) {
                                    let line = line.trim();
                                    eprintln!("vehicle sample {} tick {tick}:     | {}", sent.index, &line[..line.char_indices().nth(160).map_or(line.len(), |(at, _)| at)]);
                                }
                            }
                        }
                    }
                    numbers_bad = bad.len();
                }
                let number = |place: u32| logic.number(place);
                let drive = logic.drive();
                for (i, w) in drive.wheels.iter().enumerate() {
                    let s = &w.state;
                    if ![s.prev_rotation, s.rotation_speed, s.steering_rotation, s.hit_distance, s.suspension_offset].iter().all(|v| v.is_finite()) {
                        found.push(format!("wheel {i} on body {}: {s:?}; steering in {} brake in {}", w.body, number(w.steering), number(w.variable_brake)));
                    }
                }
                for (i, r) in drive.rudders.iter().enumerate() {
                    if !(r.state.input_rotation.is_finite() && r.state.rotation.is_finite()) {
                        found.push(format!("rudder {i} on body {}: {:?}; in {}", r.body, r.state, number(r.input)));
                    }
                }
                for (i, island) in drive.net.islands.iter().enumerate() {
                    if !island.rps.is_finite() {
                        found.push(format!("torque island {i}: rps {}", island.rps));
                    }
                }
                for (i, slot) in drive.net.slots.iter().enumerate() {
                    if !(slot.demand.is_finite() && slot.mass.is_finite()) {
                        found.push(format!("torque slot {i} of island {}: mass {} demand {}", slot.island, slot.mass, slot.demand));
                    }
                }
                for (b, push) in drive.pushes_on_bodies() {
                    if !(push.force.iter().all(|v| v.is_finite()) && push.at.iter().all(|v| v.is_finite())) {
                        found.push(format!("push on body {b}: {:?} at {:?}", push.force, push.at));
                    }
                }
                for (p, piece) in physics.bodies[0].pieces.iter().enumerate() {
                    let f = physics.space.frame(piece.id).unwrap();
                    if !(f.centre.iter().all(|v| v.is_finite()) && f.rotation.iter().all(|v| v.is_finite())) {
                        found.push(format!("piece {p} is at {:?} turned {:?}", f.centre, f.rotation));
                    }
                }
                if !found.is_empty() {
                    eprintln!("vehicle sample {} tick {tick}: {} thing(s) are no number", sent.index, found.len());
                    for line in found.iter().take(14) {
                        eprintln!("vehicle sample {} tick {tick}: {line}", sent.index);
                    }
                    break;
                }
            }
            if found.is_empty() {
                eprintln!("vehicle sample {}: nothing became no number in 20 s ({numbers_bad} of the logic's numbers are)", sent.index);
            }
        }
    }

    /// The pieces of sent vehicles (`SW_DUMP_DIR`, `SW_GAME_ROM`) that fill
    /// the same cells at the spawn, by the kinds of component on each side.
    /// Prints, checks nothing.
    #[test]
    fn which_pieces_of_a_sent_vehicle_overlap() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        for sent in sent_in_pieces(&mut catalog, &dump) {
            let Ok(definition) = crate::vehicle::Definition::parse(&sent.xml, Some(&mut catalog)) else { continue };
            let Some(assembly) = definition.assembly else { continue };
            let lines = overlaps_by_kind(&sent.plan, &mut catalog, &assembly.piece_of);
            eprintln!("vehicle sample {}: {} pair(s) of pieces share cells", sent.index, lines.len());
            for line in lines.iter().take(24) {
                eprintln!("vehicle sample {} overlap {line}", sent.index);
            }
        }
    }

    /// A sent vehicle with one thing after another switched off
    /// (`SW_DUMP_DIR`, `SW_GAME_ROM`): how far its pieces have gone from
    /// their places after 1, 3 and 10 s with each. Prints, checks nothing.
    #[test]
    fn which_switch_holds_a_sent_vehicle_together() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let none = Off::default();
        let variants = [
            ("as it is", none),
            ("logic off", Off { logic: true, ..none }),
            ("motors off", Off { motors: true, ..none }),
            ("rockets off", Off { rockets: true, ..none }),
            ("wheels off", Off { wheels: true, ..none }),
            ("groups stiff", Off { groups: true, ..none }),
            ("no set contacts", Off { contacts: true, ..none }),
            ("gravity 1", Off { gravity: true, ..none }),
            ("no mass floor", Off { floor: true, ..none }),
            ("groups stiff, no set contacts", Off { groups: true, contacts: true, ..none }),
            ("logic off, groups stiff, no set contacts", Off { logic: true, groups: true, contacts: true, ..none }),
        ];
        for sent in sent_in_pieces(&mut catalog, &dump) {
            for (name, off) in variants {
                let Some((mut physics, mut vehicles, _)) = put_sent(&sent, &mut catalog, off) else { break };
                let assembly = vehicles[0].definition.assembly.clone().unwrap();
                let reference = assembly.piece_of[assembly.reference];
                let built = piece_places(&physics, reference);
                let mut said = Vec::new();
                for tick in 1..=600u32 {
                    tick_sent(&mut physics, &mut vehicles, tick, off);
                    if [60, 180, 600].contains(&tick) {
                        let gone = gone_from(&built, &piece_places(&physics, reference));
                        let most = gone.iter().map(|g| g.0).fold(0.0, f64::max);
                        let turned = gone.iter().map(|g| g.1).fold(0.0, f64::max);
                        let far = gone.iter().filter(|g| g.0 > 0.1).count();
                        let rot = vehicles[0].transform.rot;
                        let lean = f64::from(1.0 - 2.0 * (rot[0] * rot[0] + rot[2] * rot[2])).clamp(-1.0, 1.0).acos();
                        said.push(format!("{}s {most:.2} m {turned:.2} rad ({far} > 0.1 m) lean {lean:.3}", tick / 60));
                    }
                }
                eprintln!("vehicle sample {} {name}: {}", sent.index, said.join(", "));
            }
        }
    }

    /// A vehicle of `xml` with water propellers, afloat on a flat sea,
    /// everything powered: every seat that takes input held at "up" (W),
    /// every key turned on at the first second, every push button held
    /// from the first to the fifth (starters, as a player would). Prints
    /// the speed it makes over seconds 25 to 30, with the water's forces on
    /// the hull's faces off or on (`skin`), and what its propellers are
    /// doing at the end: how deep each is under the water as the world
    /// sees it, how fast it turns, how fast the engines turn.
    fn under_way(name: &str, xml: &str, catalog: &mut sw_core::definition::Catalog, skin: bool) {
        use sw_core::drive::seat::{button, feed, InputBlock};
        use sw_core::logic::Kind;
        let Ok(plan) = sw_core::blueprint::Blueprint::parse(xml) else { return };
        let Ok(mut definition) = crate::vehicle::Definition::parse(xml, Some(catalog)) else { return };
        let Some(mut logic) = definition.logic.take() else { return };
        if !logic.drive().propellers.iter().any(|p| p.params.water) {
            return;
        }
        logic.set_infinite_batteries(true);
        let seats: Vec<u32> = (0..logic.drive().seats.len() as u32).filter(|s| logic.seat_input(*s).is_some()).collect();
        for seat in &seats {
            logic.occupy(*seat, true);
        }
        let place = |body: u32, component: u32| plan.bodies.get(body as usize).and_then(|b| b.components.get(component as usize)).map(|c| c.position);
        let buttons = |kind: u32| -> Vec<[i32; 3]> {
            logic.parts().iter().filter(|p| matches!(p.kind, Kind::Button(b) if b.kind == kind)).filter_map(|p| place(p.body, p.component)).collect()
        };
        let (keys, pushes) = (buttons(2), buttons(0));
        let transform = Transform { pos: [0.0, 1.0, 0.0], ..Transform::default() };
        let mut vehicles = vec![Vehicle { transform, definition, logic: Some(logic), ..crate::vehicle::tests::small(3) }];
        let mut physics = Physics::new(None, Vec::new());
        physics.set_skin_forces(skin);
        if !physics.add(&mut vehicles[0]) {
            return;
        }
        let started = std::time::Instant::now();
        let mut from = None;
        let mut props = Vec::new();
        for tick in 1..=1800u32 {
            let logic = vehicles[0].logic.as_mut().unwrap();
            let block = InputBlock { buttons: [button::UP, 0], ..InputBlock::default() };
            for seat in &seats {
                if let Some(input) = logic.seat_input(*seat) {
                    feed(&block, false, input);
                }
            }
            if tick == 60 {
                for at in keys.iter().chain(&pushes) {
                    logic.press(*at, [0.0; 3], true, false);
                }
            }
            if tick == 300 {
                for at in &pushes {
                    logic.press(*at, [0.0; 3], false, false);
                }
            }
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if tick == 1500 {
                from = Some(vehicles[0].transform.pos);
            }
        }
        // Where the propellers are now, as the parts see it.
        if let Some(at) = physics.body_of(0, vehicles[0].id) {
            let frames = physics.body_frames(at);
            let drive = vehicles[0].logic.as_ref().unwrap().drive();
            for p in drive.propellers.iter().filter(|p| p.params.water) {
                let Some(frame) = frames.get(p.body as usize) else { continue };
                let spot = sw_core::drive::propeller::place(&p.params, frame);
                props.push(((spot[1] - physics.space.water_height(spot[0], spot[2])) as f32, p.state.prop_vel));
            }
            physics.frames = frames;
        }
        let to = vehicles[0].transform.pos;
        let speed = from.map_or(f64::NAN, |f| (to[0] - f[0]).hypot(to[2] - f[2]) / 5.0);
        let drive = vehicles[0].logic.as_ref().unwrap().drive();
        let wet = props.iter().filter(|(depth, _)| *depth < 0.0).count();
        let (shallowest, deepest) = props.iter().fold((f32::MIN, f32::MAX), |(hi, lo), (d, _)| (hi.max(*d), lo.min(*d)));
        let turning = props.iter().filter(|(_, rps)| rps.abs() > 0.1).count();
        let fastest = props.iter().fold(0.0f32, |m, (_, rps)| m.max(rps.abs()));
        let engines: Vec<f32> = drive.engines.iter().map(|e| (e.state.rps * 10.0).round() / 10.0).take(8).collect();
        // The turning propellers by the way they would push in the world
        // (their direction times the sign of their turning) and their
        // blades' pitch: whether they work against each other, or turn
        // with blades that bite nothing.
        if let Some(at) = physics.body_of(0, vehicles[0].id) {
            let frames = physics.body_frames(at);
            let mut ways: std::collections::BTreeMap<String, (usize, f32, f32)> = std::collections::BTreeMap::new();
            for p in drive.propellers.iter().filter(|p| p.params.water && p.state.prop_vel.abs() > 0.1) {
                let Some(frame) = frames.get(p.body as usize) else { continue };
                let d = frame.turn(p.params.direction);
                let s = p.state.prop_vel.signum();
                let key = format!("({:+.1}, {:+.1}, {:+.1}) pitch {:.2}{}", d[0] * s, d[1] * s, d[2] * s, p.state.blade_pitch + p.state.collective, if p.pitch.is_some() { " adjustable" } else { "" });
                let entry = ways.entry(key).or_insert((0, 0.0, 0.0));
                entry.0 += 1;
                entry.1 += p.state.prop_vel.abs();
                entry.2 += p.state.inflow;
            }
            let ways: Vec<String> = ways.iter().map(|(k, (n, rps, inflow))| format!("{n} x {k} at {:.2} rps, inflow {:.2}", rps / *n as f32, inflow / *n as f32)).collect();
            eprintln!("vehicle {name}, skin forces {skin}: turning propellers by push and pitch: {}; {} electric motor(s)", ways.join("; "), drive.motors.len());
            physics.frames = frames;
        }
        eprintln!(
            "vehicle {name}, skin forces {skin}: {speed:.2} m/s over seconds 25..30, height {:.2} m; {} seat(s) held at W, {} key(s), {} push button(s); {} water propeller(s): {wet} under the water (from {deepest:.2} to {shallowest:.2} m about it), {turning} turning, fastest {fastest:.2} turns a second; engines {} of them, turning {engines:?} ({} ms)",
            to[1],
            seats.len(),
            keys.len(),
            pushes.len(),
            props.len(),
            drive.engines.len(),
            started.elapsed().as_millis()
        );
    }

    /// The waves a client draws against those the physics floats bodies
    /// on, over the whole world's islands (`SW_GAME_ROM`, the world of
    /// `tests/data/world_tiles.txt`). A client (`stormworks64.exe` joined
    /// to a server: `byte_140CEF64E` = 1 at 0x140844294) works its waves
    /// out with the same function (`sub_1401D2B30`) of the same inputs: the
    /// seed of message 7, the network tick of each update (0x1405ECD94:
    /// `[srv+0x33C]`, set from the update at 0x1406AF050), the wind and
    /// amplitude of event 138 (`sub_1401D3790`), and the map of the waves'
    /// scale it makes from event 67's islands (`sub_140485C70`). Before the
    /// map, the physics had the waves at full height everywhere: twice the
    /// height a client draws 2 km from the islands of the start, five times
    /// at an island.
    #[test]
    fn the_client_draws_the_waves_the_physics_floats_on() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing compared");
            return;
        };
        let text = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/world_tiles.txt")).unwrap();
        let tiles: Vec<(i32, i32, String)> = text
            .lines()
            .filter_map(|line| match line.split_whitespace().collect::<Vec<_>>()[..] {
                ["tile", x, y, name] => Some((x.parse().ok()?, y.parse().ok()?, name.to_owned())),
                _ => None,
            })
            .collect();
        let seed = 29_718;
        let mut physics = Physics::new(Some(std::path::PathBuf::from(&rom)), tiles);
        physics.set_sea(seed, [0.0, 0.07, 5.0e-5]);
        // The islands event 67 tells a client: the island tiles (532 in the
        // original's recording of this world).
        let islands: Vec<(i32, i32)> = physics.islands.as_deref().unwrap_or(&[]).iter().map(|&(x, y, _)| (x, y)).collect();
        assert_eq!(islands.len(), 532, "the original's event 67 had 532 islands");
        let client_map = sw_core::waves::WaveScale::of_client(islands.iter().copied());
        let host_map = sw_core::waves::WaveScale::of_host(islands.iter().copied());
        let mut client = sw_core::waves::Ocean::new(seed);
        client.set_scale(Some(std::sync::Arc::new(client_map.clone())));
        // What the physics was before: the same sea without the map.
        let mut before = sw_core::waves::Ocean::new(seed);
        // A texel the host lowers and the client does not (the middle of
        // an island group), as a place in the world.
        let lowered = (0..256usize).flat_map(|z| (0..256usize).map(move |x| (x, z))).find(|&(x, z)| host_map.texel(x, z) != client_map.texel(x, z));
        let middle = |i: usize| ((i as f64 + 0.5) / 256.0 - 0.5) / f64::from(f32::from_bits(0x3683_126F));
        let mut places = vec![("the sea scenes' start", -2000.0, 3000.0), ("their end", 200.0, 3000.0), ("an island's edge", -500.0, -500.0), ("100 km out", 100_000.0, 100_000.0)];
        if let Some((x, z)) = lowered {
            places.push(("a lowered middle", middle(x), middle(z)));
        }
        let mut most = vec![(0.0f64, 0.0f64, 0.0f64); places.len()];
        for tick in 1..=1200u32 {
            // Event 138 as told: the least breeze, then a 30 % wind.
            let told = if tick < 600 { [0.0, 0.07, 5.0e-5] } else { [-0.1, 0.06, 5.0e-5] };
            physics.sea_step(told, tick);
            for sea in [&mut client, &mut before] {
                sea.set_params(told);
                sea.advance(tick);
            }
            for (n, &(_, x, z)) in places.iter().enumerate() {
                let drawn = client.height(x, z);
                let m = &mut most[n];
                m.0 = m.0.max((physics.water_height(x, z) - drawn).abs());
                m.1 = m.1.max((before.height(x, z) - drawn).abs());
                m.2 = m.2.max(drawn.abs());
            }
        }
        for (n, &(name, x, z)) in places.iter().enumerate() {
            let (now, then, drawn) = most[n];
            eprintln!(
                "physics: waves at {name} ({x:.0}, {z:.0}): scale host {:.3} client {:.3}; drawn at most {drawn:.3} m; the physics off the drawn by at most {then:.3} m before the map, {now:.4} m with it",
                host_map.at(x, z),
                client_map.at(x, z),
            );
            if name != "a lowered middle" {
                assert_eq!(now, 0.0, "{name}: the physics' waves are the drawn ones");
            }
        }
        // Near the islands the old waves were well off; far out not at all.
        assert!(most[0].1 > 0.3 * most[0].2, "{:?}", most[0]);
        assert_eq!(most[3].1, 0.0);
    }

    /// What the sea costs a tick: the largest vehicle a real client sent
    /// (`SW_DUMP_DIR`, `SW_GAME_ROM`), afloat, on a flat sea and on the
    /// sea of the weather's least breeze; and the breeze's sea alone (its
    /// mesh and one height). Prints, checks nothing but that it floats.
    #[test]
    #[ignore = "heavy (the largest sample floated twice): run with --ignored"]
    fn what_the_sea_costs_a_tick() {
        let ticks = 600u32;
        // The sea alone.
        let mut sea = sw_core::waves::Ocean::new(29_718);
        sea.set_params([0.0, 0.07, 5.0e-5]);
        let started = std::time::Instant::now();
        let mut sum = 0.0;
        for tick in 1..=ticks {
            sea.advance(tick);
            sum += sea.height(1.0, 2.0);
        }
        eprintln!("physics: sea of the least breeze alone: {:.1} us a tick (mesh and one height; {sum:.1})", started.elapsed().as_secs_f64() * 1e6 / f64::from(ticks));
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: no vehicle");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut files = Vec::new();
        let mut folders = vec![std::path::PathBuf::from(dump)];
        while let Some(folder) = folders.pop() {
            for entry in std::fs::read_dir(&folder).into_iter().flatten().flatten() {
                let (path, name) = (entry.path(), entry.file_name().to_string_lossy().into_owned());
                if path.is_dir() {
                    folders.push(path);
                } else if name.starts_with("spawn-") && name.ends_with(".bin") {
                    files.push(path);
                }
            }
        }
        // The largest by its file of those that can be read.
        files.sort_by_key(|f| std::cmp::Reverse(std::fs::metadata(f).map_or(0, |m| m.len())));
        let found = files.iter().find_map(|file| {
            let sent = std::fs::read(file).ok()?;
            let read = sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))).ok()?;
            let definition = crate::vehicle::Definition::parse(&read.xml, Some(&mut catalog)).ok()?;
            let hull = definition.hull.clone()?;
            Some((definition, hull))
        });
        let Some((definition, hull)) = found else {
            eprintln!("physics: none of them could be read");
            return;
        };
        for breeze in [false, true] {
            let mut vehicles = vec![Vehicle { transform: Transform { pos: [0.0, 1.0, 0.0], ..Transform::default() }, definition: definition.clone(), ..crate::vehicle::tests::small(3) }];
            let mut physics = Physics::new(None, Vec::new());
            if breeze {
                physics.set_sea(29_718, [0.0, 0.07, 5.0e-5]);
            }
            assert!(physics.add(&mut vehicles[0]));
            let (mut water, mut rest) = (std::time::Duration::ZERO, std::time::Duration::ZERO);
            for tick in 1..=ticks {
                physics.sea_step([0.0, 0.07, 5.0e-5], tick);
                physics.step(&mut vehicles, tick);
                if tick > ticks / 2 {
                    let [w, r] = physics.spent();
                    water += w;
                    rest += r;
                }
            }
            let per = |d: std::time::Duration| d.as_secs_f64() * 1e6 / f64::from(ticks / 2);
            eprintln!(
                "physics: the largest sample ({} cells, {:.0} kg, {} m long) on {}: water {:.1} us a tick, the rest {:.1} us; height {:.2} m",
                hull.cells.len(),
                hull.mass,
                (hull.bounds.1[2] - hull.bounds.0[2] + 1) / 4,
                if breeze { "the least breeze's sea" } else { "a flat sea" },
                per(water),
                per(rest),
                vehicles[0].transform.pos[1]
            );
            assert!(vehicles[0].transform.pos[1].is_finite());
        }
    }

    /// The game's starter boat and the vehicles real clients sent
    /// (`SW_GAME_ROM`, `SW_DUMP_DIR`) that have water propellers, under
    /// power with the water's forces on their hulls' faces off and on
    /// ([`under_way`]). Prints, checks nothing.
    #[test]
    #[ignore = "heavy (every sent boat under way twice): run with --ignored"]
    fn boats_under_way_with_and_without_the_water_on_their_faces() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let boat = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/starter_boat.xml")).unwrap()).into_owned();
        for skin in [false, true] {
            under_way("starter boat", &boat, &mut catalog, skin);
        }
        let Ok(dump) = std::env::var("SW_DUMP_DIR") else { return };
        let mut files = Vec::new();
        let mut folders = vec![std::path::PathBuf::from(dump)];
        while let Some(folder) = folders.pop() {
            for entry in std::fs::read_dir(&folder).into_iter().flatten().flatten() {
                let (path, name) = (entry.path(), entry.file_name().to_string_lossy().into_owned());
                if path.is_dir() {
                    folders.push(path);
                } else if name.starts_with("spawn-") && name.ends_with(".bin") {
                    files.push(path);
                }
            }
        }
        files.sort();
        let mut seen = HashSet::default();
        for (index, file) in files.iter().enumerate() {
            let sent = std::fs::read(file).unwrap();
            if !seen.insert(sent.len()) {
                continue;
            }
            let Ok(read) = sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))) else { continue };
            let bodies = sw_core::blueprint::Blueprint::parse(&read.xml).map_or(0, |plan| plan.bodies.len());
            for skin in [false, true] {
                under_way(&format!("sample {index} ({bodies} bodies)"), &read.xml, &mut catalog, skin);
            }
        }
    }

    /// What was flung out of the world has no sea floor laid out under it:
    /// the numbers of its tiles, by four, are more than an i32 holds.
    #[test]
    fn no_ground_is_laid_out_of_the_world() {
        assert_eq!(tiles_near(248_000.0, TILE_MARGIN), [248]);
        let rom = std::env::var("SW_GAME_ROM").ok().map(std::path::PathBuf::from);
        let mut physics = Physics::new(rom, Vec::new());
        for far in [1e12, -1e12, 1_000_600.0, 1e300, f64::INFINITY, f64::NAN] {
            assert_eq!(tiles_near(far, TILE_MARGIN), [], "{far}");
            for place in [[far, 0.0, 0.0], [0.0, 0.0, far], [far; 3]] {
                physics.want_ground(place);
                physics.ground_ahead(place);
                assert!(physics.wanted.is_empty(), "{far}");
            }
        }
    }

    /// What of the vehicles real clients sent (`spawn-*.bin` under
    /// `SW_DUMP_DIR`, with `SW_GAME_ROM`) is not worked out: the kinds of
    /// component that have logic nodes and are no part of the logic, and
    /// the links that end on nothing. Prints, checks nothing.
    #[test]
    fn what_of_a_sent_vehicle_is_not_worked_out() {
        use std::collections::BTreeMap;
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let mut files = Vec::new();
        let mut folders = vec![std::path::PathBuf::from(dump)];
        while let Some(folder) = folders.pop() {
            for entry in std::fs::read_dir(&folder).into_iter().flatten().flatten() {
                let (path, name) = (entry.path(), entry.file_name().to_string_lossy().into_owned());
                if path.is_dir() {
                    folders.push(path);
                } else if name.starts_with("spawn-") && name.ends_with(".bin") {
                    files.push(path);
                }
            }
        }
        files.sort();
        let mut seen = HashSet::default();
        // The wheels of all of them, said last (the test script keeps the
        // last lines).
        let mut wheel_lines = Vec::new();
        for (index, file) in files.iter().enumerate() {
            let sent = std::fs::read(file).unwrap();
            if !seen.insert(sent.len()) {
                continue;
            }
            let Ok(read) = sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))) else { continue };
            let Ok(plan) = sw_core::blueprint::Blueprint::parse(&read.xml) else { continue };
            let Ok(definition) = crate::vehicle::Definition::parse(&read.xml, Some(&mut catalog)) else { continue };
            let Some(logic) = &definition.logic else { continue };
            let parts: HashSet<(u32, u32)> = logic.parts().iter().map(|p| (p.body, p.component)).collect();
            // Every node of every component: (voxel, kind, gives) -> whose.
            let mut nodes: HashMap<([i32; 3], u32, bool), (String, u32, bool)> = HashMap::default();
            let mut left_out: BTreeMap<(u32, String), usize> = BTreeMap::new();
            let mut classes: BTreeMap<u32, usize> = BTreeMap::new();
            for (b, body) in plan.bodies.iter().enumerate() {
                for (c, component) in body.components.iter().enumerate() {
                    let Ok(kind) = catalog.get(&component.definition) else { continue };
                    *classes.entry(kind.class).or_default() += 1;
                    let worked = parts.contains(&(b as u32, c as u32));
                    if !worked && kind.nodes.iter().any(|n| matches!(n.kind, 0 | 1 | 5)) {
                        *left_out.entry((kind.class, component.definition.to_string())).or_default() += 1;
                    }
                    for node in &kind.nodes {
                        nodes.entry((component.place(node.position), node.kind, node.is_output)).or_insert((component.definition.to_string(), kind.class, worked));
                    }
                }
            }
            let mut loose: BTreeMap<String, usize> = BTreeMap::new();
            let mut carried = [0usize; 9];
            for link in &plan.links {
                carried[(link.kind as usize).min(8)] += 1;
            }
            for link in &logic.loose {
                let end = |at: [i32; 3], gives: bool| match nodes.get(&(at, link.kind, gives)) {
                    Some((name, class, true)) => format!("{name}({class})"),
                    Some((name, class, false)) => format!("{name}({class}, left out)"),
                    None => "nothing".to_owned(),
                };
                let (from, to) = (end(link.from, true), end(link.to, false));
                *loose.entry(format!("{} {from} -> {to}", ["on/off", "number", "", "", "", "composite"][link.kind as usize])).or_default() += 1;
            }
            let most = |counts: Vec<(String, usize)>, n: usize| {
                let mut counts = counts;
                counts.sort_by(|a, b| b.1.cmp(&a.1));
                counts.into_iter().take(n).map(|(what, count)| format!("{count} x {what}")).collect::<Vec<_>>()
            };
            let d = logic.drive();
            let pieces = definition.assembly.as_ref().map_or("one piece".to_owned(), |a| {
                format!("{} pieces, {} joint(s) worked, {} held stiff, {} group(s) stuck on stiffly", a.pieces.len(), a.links.len(), a.held, a.stiff)
            });
            // What joins its bodies, by kind, and how many sets of pieces
            // nothing joins to each other.
            let mut joins: BTreeMap<String, usize> = BTreeMap::new();
            for pair in sw_core::joint::pairs(&plan, &mut catalog) {
                let name = plan.bodies[pair.a.0].components[pair.a.1].definition.to_string();
                let kind = catalog.get(&name).map_or(99, |k| k.drive.constraint_type);
                let across = if pair.a.0 == pair.b.0 { "in one body" } else { "between bodies" };
                *joins.entry(format!("{name}(class {}, constraint {kind}, {across})", pair.class)).or_default() += 1;
            }
            if let Some(a) = &definition.assembly {
                let mut set: Vec<usize> = (0..a.pieces.len()).collect();
                fn find(set: &mut [usize], mut at: usize) -> usize {
                    while set[at] != at {
                        at = set[at];
                    }
                    at
                }
                for link in &a.links {
                    let (x, y) = (find(&mut set, link.pieces[0]), find(&mut set, link.pieces[1]));
                    set[x.max(y)] = x.min(y);
                }
                let roots: HashSet<usize> = (0..a.pieces.len()).map(|p| find(&mut set, p)).collect();
                let main = find(&mut set, a.piece_of[a.reference]);
                let loose: Vec<String> = (0..a.pieces.len())
                    .filter(|p| find(&mut set, *p) != main)
                    .map(|p| format!("{:.0} kg of {} voxel(s)", a.pieces[p].hull.mass, a.pieces[p].hull.solid))
                    .collect();
                eprintln!(
                    "vehicle sample {index} pieces: {} set(s) that nothing joins to each other; outside the main set {} piece(s): {}",
                    roots.len(),
                    loose.len(),
                    loose.iter().take(12).cloned().collect::<Vec<_>>().join(", ")
                );
            }
            for few in most(joins.into_iter().collect(), 30).chunks(3) {
                eprintln!("vehicle sample {index} joins: {}", few.join("; "));
            }
            eprintln!(
                "vehicle sample {index} ({} bytes): {} bodies, {pieces}; {} kg; links by kind {carried:?}; logic {} part(s), {} link(s), {} loose",
                sent.len(),
                plan.bodies.len(),
                definition.mass,
                logic.parts().len(),
                logic.links(),
                logic.loose_links
            );
            eprintln!(
                "vehicle sample {index} drive: {} seat(s), {} motor(s), {} engine(s), {} wheel(s), {} propeller(s), {} rotor(s), {} rudder(s)/wing(s), {} gear(s), {} joint(s), {} gyro(s), {} jet part(s), {} rocket(s); state {}",
                d.seats.len(),
                d.motors.len(),
                d.engines.len(),
                d.wheels.len(),
                d.propellers.len(),
                d.rotors.len(),
                d.rudders.len(),
                d.gears.len(),
                d.joints.len(),
                d.gyros.len(),
                d.jet_parts.len(),
                d.rockets.len(),
                definition.stateless.as_deref().unwrap_or("told")
            );
            // (The test script cuts long lines.)
            for few in most(left_out.into_iter().map(|((class, name), n)| (format!("{name}({class})"), n)).collect(), 40).chunks(6) {
                eprintln!("vehicle sample {index} with nodes but left out: {}", few.join("; "));
            }
            for few in most(loose.into_iter().collect(), 40).chunks(3) {
                eprintln!("vehicle sample {index} loose links: {}", few.join("; "));
            }
            eprintln!("vehicle sample {index} classes: {classes:?}");
            // Everything that looks like a wheel: by class and definition,
            // whether the logic works it, and whether it is on the piece of
            // the heaviest body or on another (behind a joint, a
            // suspension, or loose).
            let mut wheels: BTreeMap<(u32, String, bool, bool), usize> = BTreeMap::new();
            for (b, body) in plan.bodies.iter().enumerate() {
                for (c, component) in body.components.iter().enumerate() {
                    let Ok(kind) = catalog.get(&component.definition) else { continue };
                    let name = component.definition.to_lowercase();
                    let wheelish = matches!(kind.class, 4 | 36 | 40 | 41)
                        || kind.wheel.is_some()
                        || (kind.class != 7 && ["wheel", "track", "ski", "bogie"].iter().any(|w| name.contains(w)));
                    if !wheelish {
                        continue;
                    }
                    let worked = parts.contains(&(b as u32, c as u32));
                    let elsewhere = definition.assembly.as_ref().is_some_and(|a| a.piece_of[b] != a.piece_of[a.reference]);
                    *wheels.entry((kind.class, name, worked, elsewhere)).or_default() += 1;
                }
            }
            let listed: Vec<(String, usize)> = wheels
                .into_iter()
                .map(|((class, name, worked, elsewhere), n)| {
                    let worked = if worked { "worked" } else { "LEFT OUT" };
                    (format!("{name}(class {class}, {worked}, {})", if elsewhere { "on another piece" } else { "on the main piece" }), n)
                })
                .collect();
            for few in most(listed, 40).chunks(3) {
                wheel_lines.push(format!("vehicle sample {index} wheels: {}", few.join("; ")));
            }
            wheel_lines.push(format!(
                "vehicle sample {index} message 18: {} body element(s) + {} moving part(s) (class 41); the logic has {} ray-cast wheel(s) and {} class-4 wheel(s)",
                plan.bodies.len(),
                definition.moving_parts,
                d.wheels.len(),
                logic.moving().discs.len()
            ));
        }
        for line in wheel_lines {
            eprintln!("{line}");
        }
    }

    /// A game folder with one tile at (0, 0) whose ground is a floor 900 m
    /// square at `height`.
    pub(crate) fn floored(name: &str, height: f32) -> std::path::PathBuf {
        // Two tests may ask for the same name at once.
        static MADE: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let made = MADE.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let rom = std::env::temp_dir().join(format!("sw-floor-{name}-{}-{made}", std::process::id()));
        std::fs::create_dir_all(rom.join("data/tiles")).unwrap();
        std::fs::create_dir_all(rom.join("meshes")).unwrap();
        let mut mesh = b"phys".to_vec();
        mesh.extend([2, 0, 1, 0, 6, 0]);
        let far = 450.0f32;
        for corner in [[-far, height, -far], [far, height, far], [-far, height, far], [-far, height, -far], [far, height, -far], [far, height, far]] {
            mesh.extend(corner.iter().flat_map(|v| v.to_le_bytes()));
        }
        mesh.extend([0, 0]);
        std::fs::write(rom.join("meshes/floor.phys"), mesh).unwrap();
        std::fs::write(rom.join("data/tiles/yard.xml"), "<definition><physics_meshes><physics_mesh file_name=\"meshes/floor.phys\"/></physics_meshes></definition>").unwrap();
        rom
    }

    /// The ray of a mod's script (v1.15.33 `sub_1402A2750`, by 0x1401053D0
    /// with the group 127, the mask 255 and the back faces left out): the
    /// ground is met from above and not from below, a wheel's ghost and the
    /// script's own vehicle are met as well.
    #[test]
    fn a_scripts_ray_meets_what_the_originals_does() {
        use sw_core::logic::sensor::Sensing;
        if !sw_core::space::backend::BULLET_BUILT {
            return;
        }
        let mut physics = sw_core::space::with_backend(sw_core::space::Backend::Bullet, || Physics::new(None, Vec::new()));
        physics.add_flat_ground([0.0, 0.0], 50.0, 10.0);
        let mut vehicle = Vehicle { transform: Transform { pos: [0.0, 100.0, 0.0], ..Transform::default() }, ..weighed_small(1) };
        assert!(physics.add(&mut vehicle));
        assert!(physics.put_ghost(1, [30.0, 40.0, 0.0], 1.0));
        let met = |from: [f64; 3], to: [f64; 3]| {
            let own = &physics.bodies[0];
            let looking = Looking { space: &physics.space, board: &physics.board, own: &own.ids, piece_of: &own.piece_of, vehicle: 1, wind_seen: Default::default(), out: Default::default() };
            looking.nearest(from, to)
        };
        assert_eq!(met([20.0, 30.0, 0.0], [20.0, 0.0, 0.0]).map(f64::round), Some(20.0));
        assert_eq!(met([20.0, 0.0, 0.0], [20.0, 30.0, 0.0]), None);
        assert_eq!(met([30.0, 60.0, 0.0], [30.0, 0.0, 0.0]).map(f64::round), Some(19.0));
        assert!(met([0.0, 150.0, 0.0], [0.0, 50.0, 0.0]).is_some_and(|d| (40.0..60.0).contains(&d)));
        assert_eq!(met([20.0; 3], [20.0; 3]), None);
    }

    /// The game's tractor (`SW_GAME_ROM`, under Bullet) falling: its wheels
    /// are told where step B put their balls, from the body's pose before
    /// the step, the body where the step left it (`parts::move_balls`,
    /// `read_wheels.md` 1.4) - so each wheel's element lies above its hub by
    /// what the body fell in that tick, as the original's do (1.4 cm at
    /// 0.83 m/s in `preset_tractor_drive3`). And its mirrored wheels' balls,
    /// made a float's half turn from their hinges, have turned over onto
    /// them before it lands: their axles are the body's -x like the others'.
    #[test]
    fn a_falling_tractors_wheels_are_told_a_tick_behind_and_its_mirrored_balls_turn_over() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        sw_core::space::with_backend(sw_core::space::Backend::Bullet, || {
            let rom = std::path::PathBuf::from(rom);
            let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
            let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_tractor.xml")).unwrap()).into_owned();
            let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
            let logic = definition.logic.take();
            let mut physics = Physics::new(None, Vec::new());
            physics.add_flat_ground([0.0, 0.0], 300.0, 0.0);
            let transform = Transform { pos: [0.0, 30.0, 0.0], ..Transform::default() };
            let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(1) }];
            assert!(physics.add(&mut vehicles[0]));
            let mut checked = 0;
            for tick in 1..=90 {
                physics.tick_logic(&mut vehicles, tick);
                let before = vehicles[0].transform.pos[1];
                let told = physics.step(&mut vehicles, tick);
                let fell = before - vehicles[0].transform.pos[1];
                let Some(Event::SetVehicleBodyMotionState { bodies, .. }) = told.into_iter().next() else { continue };
                if tick < 10 {
                    continue;
                }
                // The rear wheels have no suspension: their hubs are 0.154
                // below the centre of mass.
                for wheel in &bodies[3..5] {
                    let BodyMotion::Relative { position, .. } = wheel else { panic!("{wheel:?}") };
                    let above = f64::from(position[1]) + 0.154;
                    assert!(fell > 0.02 && (above - fell).abs() < 0.003, "tick {tick}: a wheel {above:.4} m above its hub, the body fell {fell:.4}");
                }
                checked += 1;
                if tick >= 85 {
                    for wheel in &bodies[1..5] {
                        let BodyMotion::Relative { rotation, .. } = wheel else { panic!() };
                        let axle = crate::vehicle::rotate(*rotation, [0.0, 1.0, 0.0]);
                        assert!(axle[0] < -0.99, "tick {tick}: an axle along {axle:?}");
                    }
                }
            }
            assert!(checked >= 8, "{checked}");
        });
    }

    /// The game's own tractor on the game's own ground: needs
    /// `SW_GAME_ROM`. It is put where the original put the one that was
    /// recorded (`reference/notes/vehicle_recording.md`), which came to
    /// rest on its wheels with its centre of mass at 24.57; then somebody
    /// sits in its seat and holds keys, and what comes of each is printed
    /// - which is what to hold against the game.
    #[test]
    fn the_games_tractor_stands_where_the_original_stood_and_drives() {
        use sw_core::drive::seat::{button, feed, InputBlock};
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_tractor.xml")).unwrap()).into_owned();
        let tractor = |physics: &mut Physics, catalog: &mut sw_core::definition::Catalog| {
            let mut definition = crate::vehicle::Definition::parse(&text, Some(catalog)).unwrap();
            let logic = definition.logic.take();
            let transform = Transform { pos: [-50.565155, 27.946033, -0.520383], ..Transform::default() };
            let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(1) }];
            assert!(physics.add(&mut vehicles[0]));
            for tick in 1..=600 {
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
            }
            vehicles
        };
        let tiles = || vec![(0, 0, "data/tiles/island12.xml".to_owned())];
        let mut physics = Physics::new(Some(rom.clone()), tiles());
        let vehicles = tractor(&mut physics, &mut catalog);
        let drive = vehicles[0].logic.as_ref().unwrap().drive();
        let centre = vehicles[0].pose(0).0;
        eprintln!(
            "vehicle tractor at rest: centre of mass at {:.3} (recorded: 24.57), moving {:?}; {} seat(s), {} motor(s), {} wheel(s), {} island(s); hubs {:.3?} m above the ground",
            centre[1],
            physics.counts(),
            drive.seats.len(),
            drive.motors.len(),
            drive.wheels.len(),
            drive.net.islands.len(),
            drive.wheels.iter().map(|w| w.state.hit_distance).collect::<Vec<_>>()
        );
        // The recordings of the original put it at rest at 24.51 to 24.57
        // (24.542 dropped from 5 m on the base, 24.506 from 8 m; the
        // "for sale" sign it once stood on is gone, as in the original).
        assert!((centre[1] - 24.54).abs() < 0.05, "{centre:?}");
        assert_eq!((drive.seats.len(), drive.wheels.len()), (1, 4));
        // Its event has the body and four wheels, each where the recorded
        // ones were (to the centimetre the recording was noted to, with
        // the front suspension as far in as it stands here).
        let Event::SetVehicleBodyMotionState { bodies, .. } = vehicles[0].at_rest(0) else { panic!() };
        let [BodyMotion::Absolute { .. }, wheels @ ..] = &bodies[..] else { panic!("got {bodies:?}") };
        let places: Vec<[f32; 3]> = wheels.iter().map(|w| if let BodyMotion::Relative { position, .. } = w { *position } else { panic!() }).collect();
        eprintln!("vehicle tractor wheels from the body: {places:.2?} (recorded: -0.75 -0.38 0.90 / 0.75 .. / -0.50 -0.14 -1.10 / 0.50 ..)");
        for (place, recorded) in places.iter().zip([[-0.75, -0.38, 0.90], [0.75, -0.38, 0.90], [-0.50, -0.14, -1.10], [0.50, -0.14, -1.10]]) {
            assert!((place[0] - recorded[0]).abs() < 0.01 && (place[2] - recorded[2]).abs() < 0.01 && (place[1] - recorded[1]).abs() < 0.15, "{places:?}");
        }
        // Somebody sits down and holds a key for three seconds: where the
        // tractor goes, in its own directions.
        // On a floor of its own: the yard is no place to drive in.
        let floor = floored("tractor", 27.0);
        for (name, keys) in [("nothing", 0), ("W", button::UP), ("S", button::DOWN), ("W and D", button::UP | button::RIGHT), ("W and A", button::UP | button::LEFT)] {
            let mut physics = Physics::new(Some(floor.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
            let mut vehicles = tractor(&mut physics, &mut catalog);
            let (from, turn) = (vehicles[0].transform.pos, vehicles[0].transform.rot);
            let logic = vehicles[0].logic.as_mut().unwrap();
            let seat = (0..1).find(|s| logic.seat_input(*s).is_some()).expect("a seat that takes input");
            logic.occupy(seat, true);
            let block = InputBlock { buttons: [keys, 0], ..InputBlock::default() };
            for tick in 601..=780 {
                feed(&block, false, vehicles[0].logic.as_mut().unwrap().seat_input(seat).unwrap());
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
            }
            let frame = BodyFrame::new([0.0; 3], turn, [0.0; 3], [0.0; 3], 0.0);
            let moved = [0, 1, 2].map(|i| (vehicles[0].transform.pos[i] - from[i]) as f32);
            let along = |axis: usize| sw_core::drive::dot(moved, frame.axes[axis]);
            let now = BodyFrame::new([0.0; 3], vehicles[0].transform.rot, [0.0; 3], [0.0; 3], 0.0);
            let heading = f64::from(sw_core::drive::dot(now.axes[2], frame.axes[0])).atan2(f64::from(sw_core::drive::dot(now.axes[2], frame.axes[2]))).to_degrees();
            let drive = vehicles[0].logic.as_ref().unwrap().drive();
            eprintln!(
                "vehicle tractor, 3 s of {name}: {:.2} m along its z, {:.2} m along its x, nose turned {heading:.1} deg toward its x; seat axes {:.2?}, islands {:.2?} turns a second",
                along(2),
                along(0),
                &drive.seats[0].state.output[..4],
                drive.net.islands.iter().map(|i| i.rps).filter(|rps| rps.abs() > 0.01).collect::<Vec<_>>()
            );
            assert!(vehicles[0].transform.pos.iter().all(|v| v.is_finite()));
            // Steered, both front wheels are turned, and the same way:
            // one by the seat's axis, the other - which is not mirrored
            // - by what a gate on the vehicle makes of it.
            let turned: Vec<f32> = drive.wheels.iter().map(|w| w.state.steering_rotation).filter(|turn| turn.abs() > 0.05).collect();
            if keys & (button::LEFT | button::RIGHT) == 0 {
                assert!(turned.is_empty(), "{name}: {turned:?}");
            } else {
                assert!(turned.len() == 2 && (turned[0] - turned[1]).abs() < 0.05, "{name}: {turned:?}");
            }
        }
        std::fs::remove_dir_all(&floor).unwrap();
    }

    /// The game's starter boat (`SW_GAME_ROM`) steers only by turning its
    /// two propeller pods, bodies of their own on robotic hinges that the
    /// helm's first axis drives. On the open sea, its engines started by
    /// its key and the throttle held, then the helm held one way or the
    /// other: the pods turn, their thrust turns with them, and the hull
    /// yaws, the one way and then the other.
    #[test]
    fn the_starter_boat_turns_by_its_propeller_pods() {
        use sw_core::drive::seat::{button, feed, InputBlock};
        use sw_core::logic::Kind;
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/starter_boat.xml")).unwrap()).into_owned();
        let plan = sw_core::blueprint::Blueprint::parse(&text).unwrap();
        let hinges = plan.bodies[0].components.iter().filter(|c| &*c.definition == "multibody_robotic_hinge_01_a").map(|c| c.position).collect::<Vec<_>>();
        assert_eq!(hinges, [[-2, -8, -15], [2, -8, -15]], "the preset's hinges are where they were");
        let heading = |rot: [f32; 4]| {
            let nose = BodyFrame::new([0.0; 3], rot, [0.0; 3], [0.0; 3], 0.0).axes[2];
            f64::from(nose[0]).atan2(f64::from(nose[2]))
        };
        let mut rates = Vec::new();
        for (name, steer) in [("ahead", 0), ("D", button::RIGHT), ("A", button::LEFT)] {
            let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
            let assembly = definition.assembly.clone().expect("the boat's bodies move each on their own");
            let logic = definition.logic.take();
            let transform = Transform { pos: [0.0, 0.0, 0.0], ..Transform::default() };
            let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(3) }];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            let logic = vehicles[0].logic.as_mut().unwrap();
            let seat = (0..logic.drive().seats.len() as u32).find(|s| logic.seat_input(*s).is_some()).expect("a seat that takes input");
            logic.occupy(seat, true);
            let key = logic.parts().iter().find(|p| matches!(p.kind, Kind::Button(b) if b.kind == 2)).map(|p| (p.body, p.component)).expect("the key");
            let key = Some(plan.bodies[key.0 as usize].components[key.1 as usize].position);
            let (mut poses, mut started_at) = (Vec::new(), None);
            for tick in 1..=1200 {
                // The throttle from the start, the key at the second, the
                // helm from the eighth.
                let keys = button::UP | if tick > 480 { steer } else { 0 };
                let block = InputBlock { buttons: [keys, 0], ..InputBlock::default() };
                let logic = vehicles[0].logic.as_mut().unwrap();
                feed(&block, false, logic.seat_input(seat).unwrap());
                if tick == 120 {
                    logic.press(key.expect("the boat's plan"), [0.0; 3], true, false);
                }
                physics.tick_logic(&mut vehicles, tick);
                for event in physics.step(&mut vehicles, tick) {
                    if let Event::SetVehicleBodyMotionState { bodies, .. } = event {
                        poses.push((tick, bodies));
                    }
                }
                if tick == 900 {
                    started_at = Some((heading(vehicles[0].transform.rot), vehicles[0].transform.pos));
                }
            }
            let (from, at) = started_at.unwrap();
            let rate = (heading(vehicles[0].transform.rot) - from) / 5.0;
            let moved = [0, 2].map(|i| vehicles[0].transform.pos[i] - at[i]);
            let drive = vehicles[0].logic.as_ref().unwrap().drive();
            let logic = vehicles[0].logic.as_ref().unwrap();
            let pods: Vec<(f64, f32)> = drive.joints.iter().map(|j| (j.state.reading, j.state.command.target)).collect();
            let inputs: Vec<f32> = drive.joints.iter().map(|j| logic.number(j.input)).collect();
            // What the clients were last told of the pods: each from the
            // hull, turned about its own up.
            let (last, bodies) = poses.last().expect("the clients were told");
            let pod_turns: Vec<f64> = bodies[1..3]
                .iter()
                .map(|b| match b {
                    BodyMotion::Relative { rotation, .. } => 2.0 * f64::from(rotation[1]).atan2(f64::from(rotation[3])),
                    _ => f64::NAN,
                })
                .collect();
            let told = format!("tick {last}: {} elements, pods turned {pod_turns:.3?} rad from the hull", bodies.len());
            eprintln!(
                "vehicle starter boat {name}: {:.2} m/s over the last 5 s (skin forces {})",
                moved[0].hypot(moved[1]) / 5.0,
                sw_core::space::SKIN_FORCES
            );
            eprintln!(
                "boat {name}: yaw {rate:.4} rad/s over the last 5 s, moved {moved:.2?} m; {} pieces, {} joint(s), reference body {}; hinges asked {inputs:.2?}, at (angle, motor) {pods:.3?}; seat axes {:.2?}; engines {:.2?} rps; propellers {:.2?}; last told {told}",
                assembly.pieces.len(),
                assembly.links.len(),
                assembly.reference,
                &drive.seats[0].state.output[..2],
                drive.engines.iter().map(|e| e.state.rps).collect::<Vec<_>>(),
                drive.propellers.iter().map(|p| p.state.prop_vel).collect::<Vec<_>>()
            );
            assert!(vehicles[0].transform.pos.iter().all(|v| v.is_finite()));
            assert!(matches!(bodies[0], BodyMotion::Absolute { .. }), "{bodies:?}");
            if steer == 0 {
                assert!(pod_turns.iter().all(|t| t.abs() < 0.02), "{pod_turns:?}");
            } else {
                assert!(pod_turns.iter().all(|t| t.abs() > 0.2), "{pod_turns:?}");
            }
            rates.push(rate);
        }
        // Straight on it hardly turns; steered, clearly, and the other way
        // for the other key.
        assert!(rates[1].abs() > 0.05 && rates[2].abs() > 0.05, "{rates:?}");
        assert!(rates[1].signum() != rates[2].signum(), "{rates:?}");
        assert!(rates[0].abs() < 0.3 * rates[1].abs().min(rates[2].abs()), "{rates:?}");
    }

    /// A vehicle of the game's own definitions (`SW_GAME_ROM`), from the
    /// text of its document, put with the origin of its grid at `pos` in
    /// a world whose ground is a floor at `floor`.
    fn flown(text: &str, rom: &std::path::Path, floor: &std::path::Path, pos: [f64; 3], id: u32) -> (Physics, Vec<Vehicle>) {
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let mut definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
        let logic = definition.logic.take();
        let transform = Transform { pos, ..Transform::default() };
        let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(id) }];
        let mut physics = Physics::new(Some(floor.to_path_buf()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        assert!(physics.add(&mut vehicles[0]));
        (physics, vehicles)
    }

    /// The players' "drag glitch" (`sw_core::state::volumes`, the test
    /// `a_first_block_on_its_own_is_the_whole_skin`): a cube of 4 x 4 x 4
    /// blocks falling from 1 km, alone, with a block that touches nothing
    /// as its first component, and with that block last. With the block
    /// first the body's skin is that block's six squares (0.375 m2) and
    /// nothing else - every face of the cube goes without air - and its
    /// skin under 90 % of a cube of 65 cells makes it "compact" (`D` 0.2,
    /// `read_aero.md` 1.2); last, it changes nothing. Prints the speeds.
    #[test]
    fn a_first_block_on_its_own_takes_the_air_off_the_whole_body() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let c = |[x, y, z]: [i32; 3]| format!("<c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>");
        let cube: String = (0..4).flat_map(|x| (0..4).flat_map(move |y| (0..4).map(move |z| [x, y, z]))).map(c).collect();
        let lone = c([12, 12, 12]);
        let text = |components: &str| format!("<vehicle data_version=\"3\" bodies_id=\"1\"><bodies><body unique_id=\"1\"><components>{components}</components></body></bodies></vehicle>");
        let mut results = Vec::new();
        for (name, components) in [("cube", cube.clone()), ("lone first", format!("{lone}{cube}")), ("lone last", format!("{cube}{lone}"))] {
            let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
            let mut definition = crate::vehicle::Definition::parse(&text(&components), Some(&mut catalog)).unwrap();
            let skin = definition.hull.as_ref().map_or(0.0, |h| h.waters.iter().map(|w| w.skin.area).sum::<f32>());
            let logic = definition.logic.take();
            let transform = Transform { pos: [0.0, 1000.0, 0.0], ..Transform::default() };
            let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(7) }];
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            let mut speeds = Vec::new();
            let mut last = vehicles[0].transform.pos[1];
            for tick in 1..=900u32 {
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
                let y = vehicles[0].transform.pos[1];
                if tick % 180 == 0 {
                    speeds.push((last - y) * 60.0);
                }
                last = y;
            }
            eprintln!("physics: drag glitch, {name}: skin {skin:.3} m2, falling at {:.2?} m/s at 3, 6, 9, 12, 15 s", speeds);
            results.push((skin, speeds));
        }
        let (cube_skin, cube_speeds) = &results[0];
        let (first_skin, first_speeds) = &results[1];
        let (last_skin, last_speeds) = &results[2];
        assert!((first_skin - 0.375).abs() < 1e-6 && *cube_skin > 5.0 && (last_skin - cube_skin).abs() < 1e-6, "{results:?}");
        // Last, the lone block changes the fall by its kilogram only, until
        // the moment of the faces about the centre it moves turns the cube
        // (after about 6 s).
        assert!(cube_speeds.iter().zip(last_speeds).take(2).all(|(a, b)| (a - b).abs() < 0.02 * a.abs()), "{results:?}");
        assert!(first_speeds.iter().zip(cube_speeds).skip(1).all(|(a, b)| (a - b).abs() > 1.0), "{results:?}");
    }

    /// The game's helicopter spun up on a floor, its starter held 4 s and
    /// no "up": in the open it stays where it stands; with a wall within
    /// its blades' reach the blades' body (`sw_core::flight::rotor::
    /// RotorBlades`) strikes it and throws the helicopter about, as the
    /// original's was thrown at the cottage (up 1.9 m within a second of
    /// the starter, 8 m aside within 5 s). Prints what one rotor's blades
    /// cost a tick.
    #[test]
    fn a_helicopters_blades_strike_a_wall_and_throw_it() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_helicopter.xml")).unwrap()).into_owned();
        let plan = sw_core::blueprint::Blueprint::parse(&text).unwrap();
        let starter = plan.bodies[0].components.iter().find(|c| &*c.definition == "button_push").map(|c| c.position).unwrap();
        let mut results = Vec::new();
        for (bare, wall) in [(true, false), (false, false), (false, true)] {
            let floor = floored(if wall { "blades-wall" } else if bare { "blades-bare" } else { "blades-open" }, 20.0);
            let (mut physics, mut vehicles) = flown(&text, &rom, &floor, [0.0, 22.5, 0.0], 6);
            if bare {
                // The same without the blades' bodies, to hold the rest against.
                let id = vehicles[0].id;
                physics.remove(id);
                for r in &mut vehicles[0].logic.as_mut().unwrap().drive_mut().rotors {
                    r.blades = None;
                }
                assert!(physics.add(&mut vehicles[0]));
            }
            let blades = vehicles[0].logic.as_ref().unwrap().drive().rotors.iter().filter_map(|r| r.blades).collect::<Vec<_>>();
            assert_eq!(blades.len(), if bare { 0 } else { 2 }, "the main rotor and the tail rotor");
            if wall {
                // A wall 3 m to the side of the main rotor's hub, 6 m high:
                // inside the reach of its 4 m blades.
                let x = f64::from(blades[0].hub[0]) + 3.0;
                let quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| [a, b, c, a, c, d];
                let w = quad([x, 19.0, -10.0], [x, 26.0, -10.0], [x, 26.0, 10.0], [x, 19.0, 10.0]);
                let back = quad([x, 19.0, -10.0], [x, 19.0, 10.0], [x, 26.0, 10.0], [x, 26.0, -10.0]);
                physics.space.add_ground(&[w, back].concat());
            }
            let logic = vehicles[0].logic.as_mut().unwrap();
            let seat = (0..logic.drive().seats.len() as u32).find(|s| logic.seat_input(*s).is_some()).expect("a pilot's seat");
            logic.occupy(seat, true);
            let start = vehicles[0].transform.pos;
            let (mut moved, mut tilted, mut spent) = (0.0f64, 0.0f64, std::time::Duration::ZERO);
            for tick in 1..=720u32 {
                let logic = vehicles[0].logic.as_mut().unwrap();
                if tick == 60 || tick == 300 {
                    logic.press(starter, [0.0; 3], tick == 60, false);
                }
                physics.tick_logic(&mut vehicles, tick);
                let t = std::time::Instant::now();
                physics.step(&mut vehicles, tick);
                spent += t.elapsed();
                let p = vehicles[0].transform.pos;
                moved = moved.max(((p[0] - start[0]).powi(2) + (p[1] - start[1]).powi(2) + (p[2] - start[2]).powi(2)).sqrt());
                let r = vehicles[0].transform.rot;
                tilted = tilted.max(f64::from(1.0 - 2.0 * (r[0] * r[0] + r[2] * r[2])).clamp(-1.0, 1.0).acos().to_degrees());
                if tick % 60 == 0 {
                    let rotors = &vehicles[0].logic.as_ref().unwrap().drive().rotors;
                    eprintln!("physics:   t {:>2}s at {:?} rot {:?} rps {:?}", tick / 60, p.map(|v| (v * 100.0).round() / 100.0), r.map(|v| (v * 1000.0).round() / 1000.0), rotors.iter().map(|r| (r.state.prop_vel, r.state.render_rotation_vel, r.params.rotation_speed)).collect::<Vec<_>>());
                }
            }
            let rps = vehicles[0].logic.as_ref().unwrap().drive().rotors[0].state.prop_vel;
            eprintln!("physics: helicopter spun up {}{}: moved at most {moved:.2} m, tilted at most {tilted:.1} deg, main rotor {rps:.2} rps; {:.0} us a step with its blades", if wall { "beside a wall" } else { "in the open" }, if bare { " without blades" } else { "" }, spent.as_micros() as f64 / 720.0);
            std::fs::remove_dir_all(&floor).unwrap();
            results.push((moved, tilted, rps));
        }
        let [(bare_moved, bare_tilted, _), (open_moved, open_tilted, rps), (wall_moved, wall_tilted, _)] = results[..] else { panic!() };
        assert!(rps > 1.0, "the rotor turned: {rps}");
        // On the tile's ground (friction 0.5, `ground::MESH_FRICTION`) the
        // helicopter slides about while its rotor spins up, with blades and
        // without - as the original's did on the base (truth3
        // preset_helicopter_fly: some 30 m in the 8 s between the starter
        // and the collective). The margin is this test's own: with the
        // blades' bodies it drifts 1-2 m more than without them.
        assert!(open_moved < bare_moved + 3.0 && open_tilted < bare_tilted + 5.0, "{results:?}");
        assert!(wall_moved > open_moved + 1.5 || wall_tilted > 20.0, "{results:?}");
    }

    /// The game's helicopter (`preset_helicopter.xml`, `SW_GAME_ROM`): a
    /// `rotor_coaxial_small` driven by an old engine through a gearbox,
    /// steered by a gyro that the pilot's seat feeds, and a tail rotor. On
    /// a floor: somebody sits down, holds its "Starter" for four seconds
    /// with the throttle lever where the preset has it (full); then holds
    /// "up" (the seat's fourth axis, which the gyro makes the collective
    /// of). It leaves the ground and climbs.
    #[test]
    fn the_games_helicopter_starts_lifts_off_and_climbs() {
        use sw_core::drive::seat::{button, feed, InputBlock};
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/preset_helicopter.xml")).unwrap()).into_owned();
        let plan = sw_core::blueprint::Blueprint::parse(&text).unwrap();
        let starter = plan.bodies[0].components.iter().find(|c| &*c.definition == "button_push").map(|c| c.position).unwrap();
        let floor = floored("helicopter", 20.0);
        let (mut physics, mut vehicles) = flown(&text, &rom, &floor, [0.0, 22.5, 0.0], 5);
        let drive = vehicles[0].logic.as_ref().unwrap().drive();
        eprintln!(
            "physics: helicopter: {} rotor(s) {:?}, {} gyro(s), {} engine(s), {} gear(s), {} island(s), flies {}",
            drive.rotors.len(),
            drive.rotors.iter().map(|r| (r.params.couple, r.params.cyclic, r.state.blade_pitch, drive.net.slots[r.slot as usize].island)).collect::<Vec<_>>(),
            drive.gyros.len(),
            drive.engines.len(),
            drive.gears.len(),
            drive.net.islands.len(),
            drive.flies()
        );
        assert_eq!((drive.rotors.len(), drive.gyros.len()), (2, 1));
        let logic = vehicles[0].logic.as_mut().unwrap();
        let seat = (0..logic.drive().seats.len() as u32).find(|s| logic.seat_input(*s).is_some()).expect("a pilot's seat");
        logic.occupy(seat, true);
        let (mut ground, mut highest, mut last_y, mut climb) = (0.0, f64::MIN, 0.0, 0.0f64);
        for tick in 1..=1500u32 {
            let logic = vehicles[0].logic.as_mut().unwrap();
            // Let it settle for a second, the starter for four, "up" from
            // the eighth.
            if tick == 60 {
                logic.press(starter, [0.0; 3], true, false);
            }
            if tick == 300 {
                logic.press(starter, [0.0; 3], false, false);
            }
            let keys = if tick > 480 { button::THROTTLE_UP } else { 0 };
            feed(&InputBlock { buttons: [keys, 0], ..InputBlock::default() }, false, logic.seat_input(seat).unwrap());
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            let y = vehicles[0].transform.pos[1];
            if tick == 59 {
                ground = y;
            }
            if tick > 480 {
                highest = highest.max(y);
            }
            let speed = (y - last_y) * 60.0;
            last_y = y;
            if tick > 480 {
                climb = climb.max(speed);
            }
            if tick % 60 == 0 {
                let drive = vehicles[0].logic.as_ref().unwrap().drive();
                eprintln!(
                    "physics: helicopter t {:.0} s: altitude {:.2} m above where it stood, vertical {:+.2} m/s; engine {:.2} rps, islands {:.2?}, rotors (rps, collective, cyclic) {:.2?}, gyro out {:.2?}",
                    f64::from(tick) / 60.0,
                    y - ground,
                    speed,
                    drive.engines.first().map_or(0.0, |e| e.state.rps),
                    drive.net.islands.iter().map(|i| i.rps).collect::<Vec<_>>(),
                    drive.rotors.iter().map(|r| (r.state.prop_vel, r.state.collective, r.state.cyclic)).collect::<Vec<_>>(),
                    drive.gyros.first().map(|g| g.state.outputs)
                );
            }
        }
        std::fs::remove_dir_all(&floor).unwrap();
        assert!(vehicles[0].transform.pos.iter().all(|v| v.is_finite()));
        assert!(highest - ground > 5.0 && climb > 1.0, "it rose {:.2} m, at most {climb:.2} m/s", highest - ground);
    }

    /// A propeller plane built of the game's definitions (`SW_GAME_ROM`): a
    /// `motor_medium` turning an `aircraft_propeller` in its nose, its
    /// throttle from a lever that stands at full, four `wing_xxl` (the
    /// two on the left mirrored; a pair ahead of the centre of mass and a
    /// pair behind it, as the game's wings push at their front end), and
    /// skids. On a long floor it gathers speed and leaves the ground once
    /// the wings carry it - which they do only above 15 m/s, and fully
    /// some 25 m/s above that - and climbs.
    ///
    /// Ignored: with its blades weighing the original's 10 kg (an extra
    /// mass of the mass-ratio rule, `sw_core::joint::BLADE_MASS`) it skims
    /// the floor and does not climb. The cause is rapier, not the weight:
    /// the reaction of the blades' hinge motor on the airframe is there
    /// about 3.5 times what conservation of angular momentum gives
    /// (measured on the Bullet branch with a 10 kg four-blade body at 58
    /// rad/s on a 325 kg box); Bullet 2.87, the original's, does not do
    /// that.
    #[test]
    #[ignore = "rapier's hinge motor reaction on the airframe is ~3.5x what angular momentum gives; with 10 kg blades the plane does not climb"]
    fn a_built_propeller_plane_takes_off() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut parts = String::new();
        // A component: its definition, rotation, mirroring, place, and
        // what its `<o>` has besides.
        let mut put = |d: &str, r: &str, t: u8, [x, y, z]: [i32; 3], (attributes, inside): (&str, &str)| {
            let mirror = if t != 0 { format!(" t=\"{t}\"") } else { String::new() };
            parts.push_str(&format!("<c d=\"{d}\"{mirror}><o r=\"{r}\"{attributes}><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/>{inside}</o></c>"));
        };
        const NOTHING: (&str, &str) = ("", "");
        const UPRIGHT: &str = "1,0,0,0,1,0,0,0,1";
        for x in [-12, 0, 12] {
            for z in [-33, -11, 11, 33] {
                put("01_block", UPRIGHT, 0, [x, 0, z], NOTHING);
            }
        }
        // Lifting along the body's +y, their fronts along +z; the force of
        // each acts at its front end, so one pair ahead of the centre of
        // mass and one as far behind it; a little above the propeller's
        // shaft, so that its thrust, under the centre of mass, lifts the
        // nose.
        for (x, z) in [(-6, 14), (6, 14), (-6, -14), (6, -14)] {
            put("wing_xxl", "0,1,0,-1,0,0,0,0,1", if x < 0 { 2 } else { 0 }, [x, 7, z], NOTHING);
        }
        // The motor's shaft out of its face toward +z, into the
        // propeller's, which pushes along +z; so far forward that the
        // centre of mass is a little behind the middle of the wings: their
        // lift lifts the nose too.
        let nose = 21;
        put("motor_medium", "1,0,0,0,0,-1,0,1,0", 0, [0, 6, nose], NOTHING);
        put("aircraft_propeller", "1,0,0,0,0,1,0,-1,0", 0, [0, 6, nose + 2], NOTHING);
        let lever = "<max_lever_value text=\"1\" value=\"1\"/><starting_lever_value text=\"1\" value=\"1\"/>";
        put("button_throttle_lever", UPRIGHT, 0, [3, 6, nose], (" sensitivity=\"0.5\"", lever));
        // Its electricity: a small battery, wired to the motor's
        // "Electric" (a voxel behind the middle of the motor).
        put("battery_small", UPRIGHT, 0, [0, 1, 0], NOTHING);
        let text = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies>\
             <logic_node_links><logic_node_link type=\"1\"><voxel_pos_0 x=\"3\" y=\"6\" z=\"{nose}\"/><voxel_pos_1 y=\"6\" z=\"{nose}\"/></logic_node_link>\
             <logic_node_link type=\"4\"><voxel_pos_0 y=\"1\"/><voxel_pos_1 y=\"6\" z=\"{}\"/></logic_node_link></logic_node_links></vehicle>",
            nose - 1
        );
        let floor = floored("plane", 20.0);
        let (mut physics, mut vehicles) = flown(&text, &rom, &floor, [0.0, 20.2, -420.0], 6);
        let drive = vehicles[0].logic.as_ref().unwrap().drive();
        let mass: f64 = vehicles[0].definition.hull.as_ref().map_or(0.0, |h| h.mass);
        eprintln!(
            "physics: plane of {mass:.0} kg: {} motor(s), {} rotor(s) on island(s) {:?}, {} surface(s) of which wings {}, flies {}",
            drive.motors.len(),
            drive.rotors.len(),
            drive.rotors.iter().map(|r| drive.net.slots[r.slot as usize].island).collect::<Vec<_>>(),
            drive.rudders.len(),
            drive.rudders.iter().filter(|r| r.air.wing).count(),
            drive.flies()
        );
        assert_eq!((drive.motors.len(), drive.rotors.len(), drive.rudders.len()), (1, 1, 4));
        let (mut ground, mut last, mut lifted) = (0.0, [0.0f64; 3], None);
        for tick in 1..=900u32 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            let pos = vehicles[0].transform.pos;
            let velocity = [0, 1, 2].map(|i| (pos[i] - last[i]) * 60.0);
            last = pos;
            if tick == 30 {
                ground = pos[1];
            }
            if tick > 30 && lifted.is_none() && pos[1] - ground > 2.0 {
                lifted = Some((tick, velocity[2]));
            }
            if tick % 30 == 0 {
                let drive = vehicles[0].logic.as_ref().unwrap().drive();
                let turn = BodyFrame::new([0.0; 3], vehicles[0].transform.rot, [0.0; 3], [0.0; 3], 0.0);
                eprintln!(
                    "physics: plane t {:.1} s: {:.1} m along, {:.2} m up, speed {:.1} m/s along, {:+.2} up; nose up {:.3}, motor {:.2} rps, propeller {:.2} rps",
                    f64::from(tick) / 60.0,
                    pos[2] + 420.0,
                    pos[1] - ground,
                    velocity[2],
                    velocity[1],
                    turn.axes[2][1],
                    drive.motors[0].state.rotations_per_second,
                    drive.rotors[0].state.prop_vel
                );
            }
            if pos[2] > 400.0 {
                break;
            }
        }
        std::fs::remove_dir_all(&floor).unwrap();
        let (tick, speed) = lifted.expect("the plane left the ground");
        eprintln!("physics: plane left the ground at {:.1} s, going {speed:.1} m/s", f64::from(tick) / 60.0);
        assert!(speed > 15.0, "it left the ground at {speed} m/s");
        // And it goes on climbing.
        assert!(last[1] - ground > 10.0, "it ended {:.2} m up", last[1] - ground);
    }

    /// A solid booster built of the game's definitions (`SW_GAME_ROM`): a
    /// `solid_rocket_nozzle_medium` under six `solid_rocket_medium`
    /// coupled to it, at a `burn_rate` of 0.05, and a push button wired to
    /// its trigger. Standing on a floor it does nothing; pressed, it
    /// rises, faster and faster.
    #[test]
    fn a_built_booster_rises_when_fired() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut parts = String::from(
            "<c d=\"solid_rocket_nozzle_medium\"><o r=\"-1,0,0,0,-1,0,0,0,1\" burn_rate=\"0.05\"><vp/></o></c>\
             <c d=\"button_push\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\"/></o></c>",
        );
        for k in 1..=6 {
            parts.push_str(&format!("<c d=\"solid_rocket_medium\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"{}\"/></o></c>", 3 * k));
        }
        let text = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies>\
             <logic_node_links><logic_node_link type=\"0\"><voxel_pos_0 x=\"2\"/><voxel_pos_1/></logic_node_link></logic_node_links></vehicle>"
        );
        let floor = floored("booster", 20.0);
        let (mut physics, mut vehicles) = flown(&text, &rom, &floor, [0.0, 20.6, 0.0], 7);
        // Its button has no battery: the game's infinite batteries.
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        let drive = vehicles[0].logic.as_ref().unwrap().drive();
        eprintln!(
            "physics: booster: {} rocket part(s), islands {:?}, flies {}",
            drive.rockets.len(),
            drive.islands.iter().map(|i| (i.fuel_count, i.fuel_capacity)).collect::<Vec<_>>(),
            drive.flies()
        );
        assert_eq!(drive.islands.len(), 1);
        assert_eq!(drive.islands[0].fuel_count, 7 * 27, "the nozzle and six bodies in one island");
        let (mut ground, mut last_y, mut speeds) = (0.0, 0.0, Vec::new());
        for tick in 1..=300u32 {
            if tick == 60 {
                vehicles[0].logic.as_mut().unwrap().press([2, 0, 0], [0.0; 3], true, false);
            }
            if tick == 70 {
                vehicles[0].logic.as_mut().unwrap().press([2, 0, 0], [0.0; 3], false, false);
            }
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            let y = vehicles[0].transform.pos[1];
            if tick == 59 {
                ground = y;
            }
            let speed = (y - last_y) * 60.0;
            last_y = y;
            if tick % 30 == 0 {
                let drive = vehicles[0].logic.as_ref().unwrap().drive();
                eprintln!(
                    "physics: booster t {:.1} s: {:.2} m up, {:+.2} m/s; fuel {} of {}",
                    f64::from(tick) / 60.0,
                    y - ground,
                    speed,
                    drive.islands[0].remaining(),
                    drive.islands[0].fuel_capacity
                );
                speeds.push((tick, y - ground, speed));
            }
        }
        std::fs::remove_dir_all(&floor).unwrap();
        // Still before the press, rising after it, and faster each second.
        let at = |t: u32| speeds.iter().find(|s| s.0 == t).copied().unwrap();
        assert!(at(60).1.abs() < 0.05, "{speeds:?}");
        assert!(at(180).2 > 10.0 && at(300).2 > at(180).2 + 10.0 && at(300).1 > 20.0, "{speeds:?}");
    }

    /// The players' "infinite booster" (`SW_GAME_ROM`): the booster above
    /// with its nozzle's `fuel_factor` XML-edited to -1. The original's
    /// capacity is `(int64)(189 * -1 * 20000)` kept in a u32, 2^32 - 3 780
    /// 000 units, burnt while `burned < capacity` unsigned: it lights and
    /// climbs faster than the plain one (it used to get 0 units and sit).
    /// Its fuel's weight lifts instead (`-10 * -1 * 27` N a part): unlit,
    /// it floats up.
    #[test]
    fn a_booster_with_a_negative_fuel_factor_flies() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let mut parts = String::from(
            "<c d=\"solid_rocket_nozzle_medium\"><o r=\"-1,0,0,0,-1,0,0,0,1\" burn_rate=\"0.05\" fuel_factor=\"-1\"><vp/></o></c>\
             <c d=\"button_push\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\"/></o></c>",
        );
        for k in 1..=6 {
            parts.push_str(&format!("<c d=\"solid_rocket_medium\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"{}\"/></o></c>", 3 * k));
        }
        let text = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components>{parts}</components></body></bodies>\
             <logic_node_links><logic_node_link type=\"0\"><voxel_pos_0 x=\"2\"/><voxel_pos_1/></logic_node_link></logic_node_links></vehicle>"
        );
        let floor = floored("endless", 20.0);
        let (mut physics, mut vehicles) = flown(&text, &rom, &floor, [0.0, 20.6, 0.0], 7);
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        let island = vehicles[0].logic.as_ref().unwrap().drive().islands[0];
        assert_eq!((island.fuel_count, island.fuel_capacity), (189, 4_291_187_296));
        let (mut ground, mut last_y, mut speeds) = (0.0, 0.0, Vec::new());
        for tick in 1..=300u32 {
            if tick == 60 {
                vehicles[0].logic.as_mut().unwrap().press([2, 0, 0], [0.0; 3], true, false);
            }
            if tick == 70 {
                vehicles[0].logic.as_mut().unwrap().press([2, 0, 0], [0.0; 3], false, false);
            }
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            let y = vehicles[0].transform.pos[1];
            if tick == 59 {
                ground = y;
            }
            let speed = (y - last_y) * 60.0;
            last_y = y;
            if tick % 30 == 0 {
                let island = vehicles[0].logic.as_ref().unwrap().drive().islands[0];
                eprintln!("physics: endless booster t {:.1} s: {:.2} m up, {:+.2} m/s; burnt {} of {}", f64::from(tick) / 60.0, y - ground, speed, island.fuel_burned, island.fuel_capacity);
                speeds.push((tick, y - ground, speed));
            }
        }
        std::fs::remove_dir_all(&floor).unwrap();
        let at = |t: u32| speeds.iter().find(|s| s.0 == t).copied().unwrap();
        // Unlit it already rises: its "fuel" lifts 7 x 270 N, more than
        // its 145 kg weigh. Lit, it burns on and climbs.
        assert!(at(30).2 > 0.5 && at(60).2 > 0.5, "{speeds:?}");
        assert!(at(180).2 > 30.0 && at(300).2 > at(180).2 + 30.0 && at(300).1 > 200.0, "{speeds:?}");
        assert!(vehicles[0].logic.as_ref().unwrap().drive().islands[0].remaining() > 4_000_000_000);
    }

    /// The smallest jet of the game's definitions (`SW_GAME_ROM`) standing
    /// on its exhaust: compressor, combustion chamber, small turbine and
    /// basic exhaust stacked so that each part's face toward the exhaust
    /// meets the next one's face toward the intake, a toggle on the
    /// compressor's starter and a lever at 0.6 on the chamber's throttle.
    /// Switched on, the starter spins it up until the chamber burns, the
    /// turbine takes over, and the exhaust lifts it.
    #[test]
    fn a_built_jet_spools_up_and_lifts_itself() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        const DOWN: &str = "-1,0,0,0,-1,0,0,0,1";
        const UPRIGHT: &str = "1,0,0,0,1,0,0,0,1";
        let text = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components>\
             <c d=\"jet_engine_compressor\"><o r=\"{DOWN}\"><vp/></o></c>\
             <c d=\"jet_engine_combustion_chamber\"><o r=\"{DOWN}\"><vp y=\"-4\"/></o></c>\
             <c d=\"jet_engine_turbine_small\"><o r=\"{DOWN}\"><vp y=\"-6\"/></o></c>\
             <c d=\"jet_engine_exhaust_basic\"><o r=\"{DOWN}\"><vp y=\"-8\"/></o></c>\
             <c d=\"button_toggle\"><o r=\"{UPRIGHT}\" hold_duration=\"1\"><vp x=\"3\"/></o></c>\
             <c d=\"button_throttle_lever\"><o r=\"{UPRIGHT}\" sensitivity=\"0.5\"><vp x=\"3\" y=\"-3\"/>\
             <max_lever_value text=\"1\" value=\"1\"/><starting_lever_value text=\"0.6\" value=\"0.6\"/></o></c>\
             </components></body></bodies><logic_node_links>\
             <logic_node_link type=\"0\"><voxel_pos_0 x=\"3\"/><voxel_pos_1 y=\"-1\"/></logic_node_link>\
             <logic_node_link type=\"1\"><voxel_pos_0 x=\"3\" y=\"-3\"/><voxel_pos_1 y=\"-3\"/></logic_node_link>\
             </logic_node_links></vehicle>"
        );
        let floor = floored("jet", 20.0);
        let (mut physics, mut vehicles) = flown(&text, &rom, &floor, [0.0, 22.4, 0.0], 9);
        let drive = vehicles[0].logic.as_ref().unwrap().drive();
        eprintln!(
            "physics: jet: {} part(s) in {} chain(s), joined {:?}, flies {}",
            drive.jet_parts.len(),
            drive.jets.len(),
            (0..drive.jets.first().map_or(0, |c| c.parts.len())).map(|i| drive.jets[0].neighbours(i).1.to_vec()).collect::<Vec<_>>(),
            drive.flies()
        );
        assert_eq!((drive.jet_parts.len(), drive.jets.len()), (4, 1));
        let (mut ground, mut last_y, mut highest) = (0.0, 0.0, f64::MIN);
        for tick in 1..=1500u32 {
            if tick == 60 {
                vehicles[0].logic.as_mut().unwrap().press([3, 0, 0], [0.0; 3], true, false);
            }
            if tick == 65 {
                vehicles[0].logic.as_mut().unwrap().press([3, 0, 0], [0.0; 3], false, false);
            }
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            let y = vehicles[0].transform.pos[1];
            if tick == 59 {
                ground = y;
            }
            highest = highest.max(y - ground);
            let speed = (y - last_y) * 60.0;
            last_y = y;
            if tick % 120 == 0 {
                let drive = vehicles[0].logic.as_ref().unwrap().drive();
                let parts = &drive.jets[0].parts;
                eprintln!(
                    "physics: jet t {:.0} s: {:.2} m up, {:+.2} m/s; rps {:.2?}, air out {:.0?}",
                    f64::from(tick) / 60.0,
                    y - ground,
                    speed,
                    parts.iter().map(|p| p.rps).collect::<Vec<_>>(),
                    parts.iter().map(|p| p.air_out).collect::<Vec<_>>()
                );
            }
        }
        std::fs::remove_dir_all(&floor).unwrap();
        assert!(highest > 10.0, "it rose {highest:.2} m at most");
    }

    /// The game's `space_rocket.xml` (`SW_GAME_ROM`): its two boosters, each
    /// a `solid_rocket_nozzle_medium` with six `solid_rocket_medium` on a
    /// body of its own, are two islands of 189 units of size, and two
    /// pieces of their own held to the core by `connector_hardpoint`
    /// pairs (class 17), which the first scan locks. Its "SRB Fire"
    /// button reaches the boosters through microprocessors and the
    /// hardpoints' composite: both light. Five seconds later its "SRB
    /// Release" button lets go of both pairs, and the boosters part from
    /// the core. (Its liquid core needs the space DLC and stays off.)
    #[test]
    fn the_games_space_rocket_has_its_boosters() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = std::path::PathBuf::from(rom);
        let text = String::from_utf8_lossy(&std::fs::read(rom.join("data/preset_vehicles_advanced/space_rocket.xml")).unwrap()).into_owned();
        let floor = floored("space-rocket", 20.0);
        let (mut physics, mut vehicles) = flown(&text, &rom, &floor, [0.0, 27.0, 0.0], 8);
        let drive = vehicles[0].logic.as_ref().unwrap().drive();
        let pieces = vehicles[0].definition.assembly.as_ref().map_or(1, |a| a.pieces.len());
        eprintln!(
            "physics: space rocket: {} piece(s), {} rocket part(s), islands {:?}, {} joint(s)",
            pieces,
            drive.rockets.len(),
            drive.islands.iter().map(|i| (i.fuel_count, i.fuel_capacity)).collect::<Vec<_>>(),
            drive.joints.len()
        );
        assert_eq!(drive.islands.iter().map(|i| i.fuel_count).collect::<Vec<_>>(), [189, 189]);
        assert_eq!(pieces, 3, "the boosters are pieces of their own");
        let (fire, release) = ([2, 24, 2], [2, 25, 2]);
        let (mut ground, mut heights, mut events, mut lit, mut apart) = (0.0, Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for tick in 1..=600u32 {
            if tick == 60 {
                vehicles[0].logic.as_mut().unwrap().press(fire, [0.0; 3], true, false);
            }
            if tick == 75 {
                vehicles[0].logic.as_mut().unwrap().press(fire, [0.0; 3], false, false);
            }
            if tick == 360 {
                vehicles[0].logic.as_mut().unwrap().press(release, [0.0; 3], true, false);
            }
            if tick == 375 {
                vehicles[0].logic.as_mut().unwrap().press(release, [0.0; 3], false, false);
            }
            physics.tick_logic(&mut vehicles, tick);
            let told = physics.step(&mut vehicles, tick);
            events.extend(told.into_iter().filter(|e| matches!(e, Event::CreateConnection { .. } | Event::DestroyConnection { .. })).map(|e| (tick, e)));
            // Where each booster's body is from the core's, in the core's
            // own directions.
            let poses = &vehicles[0].poses;
            let from_core = |b: usize| {
                poses.get(b).zip(poses.first()).map_or([f64::NAN; 3], |(p, q)| {
                    let [x, y, z, w] = q.1;
                    crate::vehicle::rotate([-x, -y, -z, w], [0, 1, 2].map(|i| p.0[i] - q.0[i]))
                })
            };
            if tick == 30 || tick == 300 || tick == 600 {
                apart.push((tick, from_core(1), from_core(2)));
            }
            let y = vehicles[0].transform.pos[1];
            if tick == 59 {
                ground = y;
            }
            if tick % 60 == 0 {
                let drive = vehicles[0].logic.as_ref().unwrap().drive();
                let burning: Vec<bool> = drive
                    .rockets
                    .iter()
                    .filter_map(|r| match r.kind {
                        sw_core::drive::train::RocketKind::Nozzle { state, seed: true, .. } => Some(state.triggered),
                        _ => None,
                    })
                    .collect();
                eprintln!(
                    "physics: space rocket t {:.0} s: first body {:.2} m up; nozzles lit {burning:?}; fuel left {:?}",
                    f64::from(tick) / 60.0,
                    y - ground,
                    drive.islands.iter().map(|i| i.remaining()).collect::<Vec<_>>()
                );
                heights.push(y - ground);
                lit.push((tick, burning.iter().filter(|b| **b).count()));
            }
        }
        std::fs::remove_dir_all(&floor).unwrap();
        let summary: Vec<(u32, u32)> = events.iter().map(|(t, e)| (*t, e.type_id())).collect();
        eprintln!("physics: space rocket: events 48 / 49 at ticks {summary:?}; booster bodies from the core's {apart:.2?}");
        assert!(vehicles[0].transform.pos.iter().all(|v| v.is_finite()));
        assert_eq!(events.iter().filter(|(t, e)| *t == 1 && matches!(e, Event::CreateConnection { .. })).count(), 2, "{events:?}");
        assert_eq!(events.iter().filter(|(t, e)| *t > 360 && matches!(e, Event::DestroyConnection { .. })).count(), 2, "{events:?}");
        assert_eq!(events.len(), 4, "no other connection made or let go: {summary:?}");
        assert!(lit.iter().any(|(t, n)| *t <= 300 && *n == 2), "both boosters lit: {lit:?}");
        // Held while they burn (to a millimetre), moving off the core
        // after the release. Slowly: still burning, they push along the
        // core where they touch it (1.5 and 2.3 m in four seconds when
        // last run; the core has no thrust of its own).
        let [(_, a0, b0), (_, a1, b1), (_, a2, b2)] = apart[..] else { panic!("{apart:?}") };
        let moved = |p: [f64; 3], q: [f64; 3]| (0..3).map(|i| (p[i] - q[i]).powi(2)).sum::<f64>().sqrt();
        assert!(moved(a0, a1) < 0.01 && moved(b0, b1) < 0.01, "{apart:?}");
        assert!(moved(a1, a2) > 1.0 && moved(b1, b2) > 1.0, "{apart:?}");
    }

    /// A static vehicle with a turret ring on it, turned by a lever that
    /// stands at full: the clients are told the ring's body turning
    /// against the other, every few ticks, in the event that has one
    /// element for each body; and the ring's state as it turns.
    #[test]
    fn the_clients_are_told_how_a_second_body_turns() {
        use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
        use sw_core::drive::attributes::Attributes;
        let cell = || vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        let node = |is_output, kind| LogicNode { is_output, kind, position: [0; 3] };
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: cell(), ..Default::default() });
        catalog.insert("lever", ComponentDefinition { class: 8, button_type: 4, mass: 1.0, voxels: cell(), nodes: vec![node(true, 1)], node_orientations: vec![0], ..Default::default() });
        let drive = Attributes { constraint_axis: 1, max_motor_force: 1000.0, max_motor_speed: 1.0, constraint_pos_parent: [0.0, 0.25, 0.0], ..Attributes::default() };
        catalog.insert(
            "turret_a",
            ComponentDefinition {
                class: 7,
                flags: 0x340,
                mass: 5.0,
                voxels: cell(),
                nodes: vec![node(false, 1), node(false, 4)],
                node_orientations: vec![0, 0],
                voxel_location_child: [0, 1, 0],
                drive,
                ..Default::default()
            },
        );
        // Its motor's electricity, from a battery (a static vehicle's is
        // kept full).
        let battery = Attributes { electric_type: 2, electric_charge_capacity: 1600.0, ..Attributes::default() };
        catalog.insert("battery", ComponentDefinition { class: 31, mass: 0.0, voxels: cell(), nodes: vec![node(false, 4)], node_orientations: vec![0], drive: battery, ..Default::default() });
        catalog.insert("turret_b", ComponentDefinition { class: 7, flags: 0x80, mass: 5.0, voxels: cell(), ..Default::default() });
        let o = "r=\"1,0,0,0,1,0,0,0,1\"";
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>\
             <c><o {o}/></c><c d=\"turret_a\"><o {o} gear_ratio=\"0\"><vp y=\"1\"/></o></c>\
             <c d=\"lever\"><o {o}><starting_lever_value value=\"1\"/><max_lever_value value=\"1\"/><vp x=\"2\" y=\"1\"/></o></c>\
             <c d=\"battery\"><o {o}><vp x=\"-2\" y=\"1\"/></o></c></components></body>\
             <body unique_id=\"2\"><components><c d=\"turret_b\"><o {o}><vp y=\"2\"/></o></c>\
             <c><o {o}><vp x=\"1\" y=\"2\"/></o></c><c><o {o}><vp x=\"2\" y=\"2\"/></o></c></components></body></bodies>\
             <logic_node_links><logic_node_link type=\"1\"><voxel_pos_0 x=\"2\" y=\"1\"/><voxel_pos_1 y=\"1\"/></logic_node_link>\
             <logic_node_link type=\"4\"><voxel_pos_0 x=\"-2\" y=\"1\"/><voxel_pos_1 y=\"1\"/></logic_node_link></logic_node_links></vehicle>"
        );
        let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
        let assembly = definition.assembly.clone().expect("two pieces");
        assert_eq!((assembly.pieces.len(), assembly.links.len()), (2, 1));
        let logic = definition.logic.take();
        let transform = Transform { pos: [0.0, 20.0, 0.0], ..Transform::default() };
        let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(4) }];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let mut turns = Vec::new();
        for tick in 1..=120 {
            physics.tick_logic(&mut vehicles, tick);
            for event in physics.step(&mut vehicles, tick) {
                let Event::SetVehicleBodyMotionState { bodies, .. } = event else { continue };
                assert_eq!(bodies.len(), 2);
                // The ring is the heaviest body of a static vehicle (whose
                // first body weighs nothing): it is the reference, and
                // the plate is told from it.
                let [BodyMotion::Relative { rotation, .. }, BodyMotion::Absolute { .. }] = bodies[..] else { panic!("{bodies:?}") };
                turns.push((tick, 2.0 * f64::from(rotation[1]).atan2(f64::from(rotation[3]))));
            }
        }
        let joint = vehicles[0].logic.as_ref().unwrap().drive().joints[0];
        eprintln!("physics: turret ring on a static plate, told every 5 ticks: the plate turned {:.3?} rad about y from the ring; joint output {:.3} turns", &turns[..6.min(turns.len())], joint.state.output);
        assert!(turns.len() >= 20, "{turns:?}");
        // A turn a second: 0.52 rad in five ticks, about y, each time.
        let steps: Vec<f64> = turns.windows(2).map(|w| (w[1].1 - w[0].1).rem_euclid(std::f64::consts::TAU)).collect();
        let step = steps[steps.len() - 1].min(std::f64::consts::TAU - steps[steps.len() - 1]);
        assert!((step - std::f64::consts::TAU / 12.0).abs() < 0.03, "{steps:?}");
        assert!(joint.state.output.abs() > 1.5, "{joint:?}");
        // The state's joint fields follow: the ring's output and rotation.
        let layout_text = text.clone();
        let layout = sw_core::state::Layout::of(&layout_text, &sw_core::blueprint::Blueprint::parse(&layout_text).unwrap(), &mut catalog);
        eprintln!("physics: the turret vehicle's state {}", layout.as_ref().map_or_else(|e| e.clone(), |l| format!("is {} bytes", l.block.len())));
    }

    /// A seat whose "Look X" is linked to a turret ring's number input:
    /// its occupant looks a quarter turn aside (request 102), the seat
    /// gives 0.25 and the ring turns.
    #[test]
    fn a_seats_look_turns_a_pivot() {
        use sw_core::definition::{Catalog, ComponentDefinition, LogicNode, Voxel};
        use sw_core::drive::attributes::Attributes;
        use sw_core::drive::seat::{feed, InputBlock};
        let cell = || vec![Voxel { position: [0; 3], flags: 1, shape: 0 }];
        let node = |is_output, kind| LogicNode { is_output, kind, position: [0; 3] };
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: cell(), ..Default::default() });
        // seat_compact's first nodes: occupied, trigger, look x, look y,
        // axis 1.
        let nodes = vec![node(true, 0), node(true, 0), node(true, 1), node(true, 1), node(true, 1)];
        catalog.insert("seat", ComponentDefinition { class: 1, mass: 1.0, voxels: cell(), node_orientations: vec![0; nodes.len()], nodes, ..Default::default() });
        let drive = Attributes { constraint_axis: 1, max_motor_force: 1000.0, max_motor_speed: 1.0, constraint_pos_parent: [0.0, 0.25, 0.0], ..Attributes::default() };
        catalog.insert(
            "turret_a",
            ComponentDefinition {
                class: 7,
                flags: 0x340,
                mass: 5.0,
                voxels: cell(),
                nodes: vec![node(false, 1), node(false, 4)],
                node_orientations: vec![0, 0],
                voxel_location_child: [0, 1, 0],
                drive,
                ..Default::default()
            },
        );
        // The ring's electricity, from a battery (a static vehicle's is
        // kept full).
        let battery = Attributes { electric_type: 2, electric_charge_capacity: 1600.0, ..Attributes::default() };
        catalog.insert("battery", ComponentDefinition { class: 31, mass: 0.0, voxels: cell(), nodes: vec![node(false, 4)], node_orientations: vec![0], drive: battery, ..Default::default() });
        catalog.insert("turret_b", ComponentDefinition { class: 7, flags: 0x80, mass: 5.0, voxels: cell(), ..Default::default() });
        let o = "r=\"1,0,0,0,1,0,0,0,1\"";
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>\
             <c><o {o}/></c><c d=\"turret_a\"><o {o} gear_ratio=\"0\"><vp y=\"1\"/></o></c>\
             <c d=\"seat\"><o {o}><vp x=\"2\" y=\"1\"/></o></c>\
             <c d=\"battery\"><o {o}><vp x=\"-2\" y=\"1\"/></o></c></components></body>\
             <body unique_id=\"2\"><components><c d=\"turret_b\"><o {o}><vp y=\"2\"/></o></c>\
             <c><o {o}><vp x=\"1\" y=\"2\"/></o></c><c><o {o}><vp x=\"2\" y=\"2\"/></o></c></components></body></bodies>\
             <logic_node_links><logic_node_link type=\"1\"><voxel_pos_0 x=\"2\" y=\"1\"/><voxel_pos_1 y=\"1\"/></logic_node_link>\
             <logic_node_link type=\"4\"><voxel_pos_0 x=\"-2\" y=\"1\"/><voxel_pos_1 y=\"1\"/></logic_node_link></logic_node_links></vehicle>"
        );
        let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
        let logic = definition.logic.take();
        let transform = Transform { pos: [0.0, 20.0, 0.0], ..Transform::default() };
        let mut vehicles = vec![Vehicle { transform, definition, logic, ..crate::vehicle::tests::small(5) }];
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let logic = vehicles[0].logic.as_mut().unwrap();
        assert_eq!(logic.loose_links, 0);
        logic.occupy(0, true);
        // Request 102: walking stick, then the look in radians.
        let mut block = InputBlock::default();
        let body: Vec<u8> = [0.0f32, 0.0, std::f32::consts::FRAC_PI_2, 0.0].iter().flat_map(|v| v.to_le_bytes()).collect();
        assert!(crate::seat::write(&mut block, crate::seat::SET_INPUT_MOVE, &body));
        for tick in 1..=120 {
            feed(&block, false, vehicles[0].logic.as_mut().unwrap().seat_input(0).expect("a seat that takes input"));
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        let logic = vehicles[0].logic.as_ref().unwrap();
        let seat = logic.drive().seats[0];
        let joint = logic.drive().joints[0];
        eprintln!(
            "physics: a seated player looks a quarter turn aside: seat look x {:.3} (number slot {:.3}), the ring's input {:.3}, its output after 2 s {:.3}",
            seat.state.look[0],
            logic.number(seat.numbers),
            logic.number(joint.input),
            joint.state.output
        );
        assert!((logic.number(seat.numbers) - 0.25).abs() < 1e-5);
        assert!((logic.number(joint.input) - 0.25).abs() < 1e-5);
        assert!(joint.state.output.abs() > 0.1, "{joint:?}");
    }

    #[test]
    fn the_ground_of_a_tile_is_read_when_a_vehicle_comes_to_it() {
        let rom = std::env::temp_dir().join(format!("sw-physics-{}", std::process::id()));
        std::fs::create_dir_all(rom.join("data/tiles")).unwrap();
        std::fs::create_dir_all(rom.join("meshes")).unwrap();
        // A floor 40 m square at height 20, in the middle of its tile.
        let mut mesh = b"phys".to_vec();
        mesh.extend([2, 0, 1, 0, 6, 0]);
        for corner in [[-20.0f32, 20.0, -20.0], [20.0, 20.0, 20.0], [-20.0, 20.0, 20.0], [-20.0, 20.0, -20.0], [20.0, 20.0, -20.0], [20.0, 20.0, 20.0]] {
            mesh.extend(corner.iter().flat_map(|v| v.to_le_bytes()));
        }
        mesh.extend([0, 0]);
        std::fs::write(rom.join("meshes/floor.phys"), mesh).unwrap();
        std::fs::write(
            rom.join("data/tiles/yard.xml"),
            "<definition><physics_meshes><physics_mesh file_name=\"meshes/floor.phys\"/>\
             <physics_mesh file_name=\"meshes/gone.phys\"/></physics_meshes></definition>",
        )
        .unwrap();
        let tiles = vec![(1, 0, "data/tiles/yard.xml".to_owned()), (2, 0, "data/tiles/none.xml".to_owned())];
        let mut physics = Physics::new(Some(rom.clone()), tiles);
        // Near the east edge of tile (1, 0): the tile beyond is wanted too.
        let mut vehicles = vec![Vehicle { transform: Transform { pos: [1005.0, 22.0, 3.0], ..Transform::default() }, ..weighed_small(1) }];
        physics.add(&mut vehicles[0]);
        let notes = physics.take_notes();
        assert_eq!(notes.len(), 3, "{notes:?}");
        // Neither tile's file says it is an island: the sea floor under
        // them is the open sea's, far below.
        assert!(notes[0].1.starts_with("physics: the sea floor is shaped by 0 island(s) of the world's 2 tile(s)"), "{notes:?}");
        assert!(notes[1].1.starts_with("physics: the ground of tile (1, 0) data/tiles/yard.xml: 2 triangle(s), read in "), "{notes:?}");
        assert!(notes[2].0 && notes[2].1.contains("1 mesh(es) could not be read") && notes[2].1.contains("meshes/gone.phys"), "{notes:?}");
        // It lands on the floor and lies there.
        for tick in 1..=900 {
            physics.step(&mut vehicles, tick);
        }
        let [x, y, z] = vehicles[0].transform.pos;
        assert!((y - (20.125 - sw_core::space::CONTACT_SLOP)).abs() < 0.03 && (x - 1005.0).abs() < 0.5 && (z - 3.0).abs() < 0.5, "at ({x}, {y}, {z})");
        assert_eq!(physics.counts(), (1, 0));
        // Brought near the edge, the next tile is asked for once, and said
        // to have no ground.
        vehicles.push(Vehicle { transform: Transform { pos: [1400.0, 50.0, 0.0], ..Transform::default() }, ..weighed_small(2) });
        physics.add(&mut vehicles[1]);
        let notes = physics.take_notes();
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].0 && notes[0].1.starts_with("physics: tile (2, 0) has no ground for vehicles: "), "{notes:?}");
        std::fs::remove_dir_all(&rom).unwrap();
    }

    /// The ground of a tile read and made ahead on the ground's thread is
    /// the ground read on the tick: a vehicle dropped onto a tilted,
    /// bumpy floor goes the same way to the bit. What is read ahead of a
    /// tile let go is let go; a tile in the space is not read again.
    #[test]
    fn the_ground_read_ahead_is_the_ground_read_on_the_tick() {
        let rom = std::env::temp_dir().join(format!("sw-physics-ahead-{}", std::process::id()));
        std::fs::create_dir_all(rom.join("data/tiles")).unwrap();
        std::fs::create_dir_all(rom.join("meshes")).unwrap();
        // 12 x 12 cells of 5 m about the middle of tile (1, 0), sloping
        // along x, with bumps; one sub-mesh.
        let height = |i: i32, k: i32| 20.0 + 0.15 * i as f32 + 0.3 * ((i as f32 * 1.7).sin() * (k as f32 * 0.9).cos());
        let mut corners: Vec<[f32; 3]> = Vec::new();
        for i in -6..6 {
            for k in -6..6 {
                let p = |a: i32, b: i32| [5.0 * a as f32, height(a, b), 5.0 * b as f32];
                corners.extend([p(i, k), p(i, k + 1), p(i + 1, k + 1), p(i, k), p(i + 1, k + 1), p(i + 1, k)]);
            }
        }
        let mut mesh = b"phys".to_vec();
        mesh.extend([2, 0, 1, 0]);
        mesh.extend((corners.len() as u16).to_le_bytes());
        for corner in &corners {
            mesh.extend(corner.iter().flat_map(|v| v.to_le_bytes()));
        }
        mesh.extend([0, 0]);
        std::fs::write(rom.join("meshes/floor.phys"), mesh).unwrap();
        std::fs::write(rom.join("data/tiles/yard.xml"), "<definition><physics_meshes><physics_mesh file_name=\"meshes/floor.phys\"/></physics_meshes></definition>").unwrap();
        let tiles = || vec![(1, 0, "data/tiles/yard.xml".to_owned()), (3, 0, "data/tiles/yard.xml".to_owned())];
        let at = [1003.0, 26.0, 2.0];
        let run = |ahead: bool| {
            let mut physics = Physics::new(Some(rom.clone()), tiles());
            if ahead {
                physics.ground_ahead(at);
                physics.wait_for_ground();
                assert_eq!(physics.ahead.as_ref().unwrap().made(), vec![(1, 0)]);
            }
            let mut vehicles = vec![Vehicle { transform: Transform { pos: at, rot: [0.2, 0.1, 0.0, 0.97], ..Transform::default() }, ..weighed_small(1) }];
            assert!(physics.add(&mut vehicles[0]));
            let notes = physics.take_notes();
            let ground = notes.iter().find(|(_, n)| n.starts_with("physics: the ground of tile (1, 0) data/tiles/yard.xml: 288 triangle(s), read in "));
            assert!(ground.is_some_and(|(_, n)| n.contains("(ahead, ") == ahead), "{notes:?}");
            if ahead {
                assert!(physics.ahead.as_ref().unwrap().made().is_empty());
            }
            let mut track = Vec::new();
            for tick in 1..=300 {
                physics.step(&mut vehicles, tick);
                let v = &vehicles[0];
                track.push(format!("{:?} {:?}", v.transform, v.poses));
            }
            (track, physics)
        };
        let (on_tick, _) = run(false);
        let (read_ahead, mut physics) = run(true);
        assert_eq!(read_ahead.len(), on_tick.len());
        for (k, (a, b)) in read_ahead.iter().zip(&on_tick).enumerate() {
            assert_eq!(a, b, "tick {}", k + 1);
        }
        // It fell, landed and slid down the slope.
        assert_ne!(on_tick[0], on_tick[299]);
        // Tile (1, 0) is in the space: not read ahead again. Tile (3, 0) is
        // read ahead behind it, and let go with its tile.
        physics.tile_near(1, 0);
        physics.tile_near(3, 0);
        physics.wait_for_ground();
        assert_eq!(physics.ahead.as_ref().unwrap().made(), vec![(3, 0)]);
        physics.tile_gone(3, 0);
        assert!(physics.ahead.as_ref().unwrap().made().is_empty());
        drop(physics);
        std::fs::remove_dir_all(&rom).unwrap();
    }
}

/// Parts players make invisible by editing their matrix (`r`), on a real
/// player's vehicle.
#[cfg(test)]
mod invisible_parts {
    use sw_core::blueprint::Blueprint;
    use sw_core::hull::Hull;
    use sw_core::mass::{self, BodyMass};
    use sw_core::space::Space;

    fn det(m: &[i32; 9]) -> i64 {
        let m = m.map(i64::from);
        m[0] * (m[4] * m[8] - m[7] * m[5]) - m[3] * (m[1] * m[8] - m[7] * m[2]) + m[6] * (m[1] * m[5] - m[4] * m[2])
    }

    /// Whether `p` is inside the convex hull of `points` (a supporting plane
    /// through any three of them that has all the others on one side must
    /// have `p` there too).
    fn inside(points: &[[f64; 3]], p: [f64; 3]) -> bool {
        let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let n = points.len();
        for i in 0..n {
            for j in i + 1..n {
                for k in j + 1..n {
                    let (u, v) = (sub(points[j], points[i]), sub(points[k], points[i]));
                    let normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
                    if dot(normal, normal) < 1e-12 {
                        continue;
                    }
                    let side = |q: [f64; 3]| dot(normal, sub(q, points[i]));
                    let (above, below) = points.iter().fold((false, false), |(a, b), q| (a || side(*q) > 1e-9, b || side(*q) < -1e-9));
                    if above && below {
                        continue;
                    }
                    let s = side(p);
                    if (above && s < -1e-9) || (below && s > 1e-9) {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// The vehicle in `SW_INVISIBLE_VEHICLE` (a `request_spawn_vehicle`'s
    /// vehicle as a client sent it, unpacked; with `SW_GAME_ROM`): its
    /// sloped parts whose `r` is flat (a determinant of 0, as `02_wedge`
    /// at `0,0,0,0,1,0,0,0,0`) keep their mass and their place in the
    /// centre of mass, while the original's pieces of them may leave
    /// nothing of their cells (`sub_140382A60`, `sub_14038EE50`,
    /// `sub_1403B9B70`): what of those cells a child of the body's shape
    /// still covers is printed, and those parts alone, dropped on a floor
    /// under Bullet, touch it only with what is left of them.
    #[test]
    fn flattened_sloped_parts_of_a_real_vehicle_weigh_but_do_not_collide() {
        let (Ok(rom), Ok(files)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_INVISIBLE_VEHICLE")) else {
            eprintln!("SW_GAME_ROM and SW_INVISIBLE_VEHICLE are not both set: nothing checked");
            return;
        };
        // Several, `;` between them.
        for file in files.split(';').filter(|f| !f.is_empty()) {
            eprintln!("vehicle invisible: {file}");
            check(&rom, file);
        }
    }

    fn check(rom: &str, file: &str) {
        let mut catalog = sw_core::definition::Catalog::new(std::path::Path::new(rom).join("data/definitions"));
        let sent = std::fs::read(file).unwrap();
        let read = sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))).unwrap();
        let plan = Blueprint::parse(&read.xml).unwrap();
        let weighed = mass::weigh(&plan, &mut catalog).unwrap();
        let dropped = mass::dropped(&plan, &mut catalog).unwrap();
        // The flattened sloped parts and the cells of their solid sloped
        // voxels.
        let mut flat: Vec<(usize, usize)> = Vec::new();
        let mut cells: Vec<[i32; 3]> = Vec::new();
        // Flattened parts of whole cubes (`01_block_weight` at
        // `0,0,0,0,0,0,0,0,1`): a cube's piece never reads `r`
        // (`sub_140382A60` with shape 0), so they collide in the original.
        let mut cubes: Vec<[i32; 3]> = Vec::new();
        for (b, body) in plan.bodies.iter().enumerate() {
            for (c, component) in body.components.iter().enumerate() {
                let kind = catalog.get(&component.definition).unwrap();
                if !dropped[b][c] && det(&component.rotation) == 0 && kind.class != sw_core::definition::CLASS_MICROPROCESSOR {
                    cubes.extend(kind.voxels.iter().filter(|v| v.is_solid() && v.shape == 0).map(|v| component.place(v.position)));
                }
                if dropped[b][c] || det(&component.rotation) != 0 || !kind.voxels.iter().any(|v| v.is_solid() && v.shape != 0) {
                    continue;
                }
                flat.push((b, c));
                cells.extend(kind.voxels.iter().filter(|v| v.is_solid() && v.shape != 0).map(|v| component.place(v.position)));
            }
        }
        let mut kinds: std::collections::BTreeMap<String, usize> = Default::default();
        for (b, c) in &flat {
            let component = &plan.bodies[*b].components[*c];
            *kinds.entry(format!("{} t={} r={:?}", component.definition, component.mirror, component.rotation)).or_default() += 1;
        }
        eprintln!("vehicle invisible: {} body(ies); {} flattened sloped part(s), {} cell(s): {kinds:?}", plan.bodies.len(), flat.len(), cells.len());
        assert!(!flat.is_empty(), "the vehicle has no flattened sloped part");
        // As the rewrite had them before: cubes.
        let before: Vec<BodyMass> = weighed.iter().cloned().map(|b| BodyMass { turns: Vec::new(), ..b }).collect();
        let (now, then) = (Hull::of(&weighed).unwrap(), Hull::of(&before).unwrap());
        eprintln!("vehicle invisible: mass {} kg, centre {:?}; {} region(s) now, {} before", now.mass, now.centre, now.regions.len(), then.regions.len());
        assert_eq!((now.mass, now.centre), (then.mass, then.centre));
        assert_eq!(weighed.iter().map(|b| (b.mass, b.centre)).collect::<Vec<_>>(), before.iter().map(|b| (b.mass, b.centre)).collect::<Vec<_>>());
        // Which of their cells a child of the shape covers (at the cell's
        // middle).
        let covered = |hull: &Hull, cell: [i32; 3]| {
            hull.regions.iter().any(|r| {
                if (0..3).any(|i| cell[i] < r.lo[i] || cell[i] > r.hi[i]) {
                    return false;
                }
                match &r.points {
                    None => true,
                    Some(points) => {
                        let middle = r.middle();
                        inside(points, [0, 1, 2].map(|i| f64::from(cell[i]) * 0.25 - middle[i]))
                    }
                }
            })
        };
        let (still, were) = (cells.iter().filter(|c| covered(&now, **c)).count(), cells.iter().filter(|c| covered(&then, **c)).count());
        eprintln!("vehicle invisible: of their cells a child of the shape covers {still} now, {were} before");
        assert_eq!(were, cells.len());
        let solid_cubes = cubes.iter().filter(|c| covered(&now, **c)).count();
        eprintln!("vehicle invisible: flattened cube cells {}, a child covers {solid_cubes} (as in the original)", cubes.len());
        assert_eq!(solid_cubes, cubes.len());
        // Those parts alone, on a floor, as the vehicle's bodies have them.
        let mut alone = plan.clone();
        for (b, body) in alone.bodies.iter_mut().enumerate() {
            let keep: Vec<_> = body.components.iter().enumerate().filter(|(c, _)| flat.contains(&(b, *c))).map(|(_, x)| x.clone()).collect();
            body.components = keep;
        }
        alone.bodies.retain(|b| !b.components.is_empty());
        let parts: Vec<BodyMass> = alone.bodies.iter().map(|b| BodyMass::of(b, &mut catalog).unwrap()).collect();
        let hull = Hull::of(&parts).unwrap();
        assert!(hull.mass > 0.0);
        let left = cells.iter().filter(|c| covered(&hull, **c)).count();
        if !Space::new().is_bullet() {
            eprintln!("not under Bullet (SW_PHYSICS=bullet): the drop is not checked");
            return;
        }
        // Let go with the bottom of their lowest cells 2 cm over a floor:
        // the contacts with it in 10 s, and how far the centre went down.
        let drop = |hull: &Hull| {
            let mut space = Space::new();
            let low = f64::from(hull.bounds.0[1]) * 0.25 - 0.125;
            // (A floor 50 m over the sea, out of the water.)
            let h = 50.0;
            space.add_ground_plain(&[[-500.0, h, -500.0], [500.0, h, 500.0], [500.0, h, -500.0], [-500.0, h, -500.0], [-500.0, h, 500.0], [500.0, h, 500.0]]);
            let body = space.add_vehicle(hull, [0.0, h + 0.02 - low, 0.0], [0.0, 0.0, 0.0, 1.0], false);
            // Coming down at 3 m/s (from rest they sink too slowly through
            // the air's damping to tell before they fall asleep).
            let frame = space.frame(body).unwrap();
            space.set_frame(body, frame.centre, frame.rotation, [0.0, -3.0, 0.0], [0.0; 3]);
            let start = frame.centre[1];
            let mut touched = 0;
            for _ in 0..600 {
                space.step();
                touched += space.hard_contacts().iter().filter(|c| c.bodies.contains(&Some(body))).count();
            }
            (touched, start - space.frame(body).unwrap().centre[1])
        };
        let (touched, down) = drop(&hull);
        // As the rewrite had them before: cubes, standing on the floor.
        let cubed: Vec<BodyMass> = parts.iter().cloned().map(|b| BodyMass { turns: Vec::new(), ..b }).collect();
        let (touched_before, down_before) = drop(&Hull::of(&cubed).unwrap());
        eprintln!(
            "vehicle invisible: the flattened parts alone: {} kg, {} region(s), {left} of their cells covered; {touched} hard contact(s) with the floor in 10 s, {down:.2} m down (before: {touched_before}, {down_before:.2} m down)",
            hull.mass,
            hull.regions.len(),
        );
        // As cubes they stood on it.
        assert!(down_before < 0.15, "{down_before}");
        if left == 0 && hull.extra.is_empty() {
            assert_eq!(touched, 0);
            // Now through it.
            assert!(down > 1.0, "they stood on the floor: {down} m down");
        }
    }
}

#[cfg(test)]
impl Physics {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        let b = &self.board;
        let mut out = vec![
            ("Physics.space vehicles", self.space.counts().0),
            ("Physics.space moving", self.space.counts().1),
            ("Physics.wanted", self.wanted.len()),
            ("Physics.bodies", self.bodies.len()),
            ("Physics.rigid", self.rigid.len()),
            ("Physics.part_bodies", self.part_bodies.len()),
            ("Physics.tool_presses", self.tool_presses.len()),
            ("Physics.own_requests", self.own_requests.len()),
            ("Physics.own_due", self.own_due.len()),
            ("Physics.notes", self.notes.len()),
            ("Physics.logic_pairs", self.logic_pairs.len()),
            ("Physics.ground_pieces", self.ground_pieces.len()),
            ("Physics.new_ground", self.new_ground.len()),
            ("Physics.fired", self.fired.len()),
            ("Physics.animals", self.animals.iter().count()),
            ("Physics.creatures", self.creatures.iter().count()),
            ("Physics.heard", self.heard.len()),
            ("Physics.fishes", self.fishes.len()),
            ("Physics.lines", self.lines.len()),
            ("Physics.stuck", damage::stuck_len()),
            ("Board.persons", b.persons.len()),
            ("Board.targets", b.targets.len()),
            ("Board.blasts", b.blasts.len()),
            ("Board.sonar_sources", b.sonar_sources.len()),
            ("Board.owners", b.owners.len()),
        ];
        out.extend(self.connections.sizes());
        out.extend(self.rigs.sizes());
        out.extend(self.ropes.sizes());
        out.extend(self.characters.sizes());
        out.extend(self.movables.sizes());
        out.extend(self.trees.sizes());
        out.extend(self.carrying.sizes());
        out
    }

    pub(crate) fn rate(&self) -> u32 {
        self.pace.rate
    }
}
