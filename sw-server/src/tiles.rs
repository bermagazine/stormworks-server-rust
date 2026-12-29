//! The tiles of the world as the original's tile streamer runs them
//! (`reference/notes/tile_streamer.md`): which are loaded on the server
//! (active), their scenes - doors, hangar doors, the switches that work
//! them (`sw_core::tile_scene`) - while they are, and what clients are told
//! of it.
//!
//! Each tick (`sub_140492620`, then `sub_1404920E0` for both worlds):
//!
//! 1. every 61st tick, a tile wanted that no player (and no loaded
//!    no-sleep vehicle) is within three tiles of any more is no longer
//!    wanted: every client is told `remove_tile`;
//! 2. around each player in the game, the five by five tiles are wanted
//!    (each discovered and revealed first, if it was not), every client
//!    told `add_tile` - when the player came below 8000 m, went over it or
//!    left the 1100 m square around the middle of the tile it was last
//!    counted on;
//! 3. the same around loaded no-sleep vehicles;
//! 4. the states clients asked for (request 40) of tiles that are active
//!    are answered (event 71);
//!
//! and each tile's record goes from one stage to the next
//! (`sub_14047CB20`): a wanted tile is read (its file and the state it was
//! left in), then activated; an active tile no longer wanted is saved and
//! then let go, its scene with it. At most one tile is activated or let go
//! every five ticks of a world (`sub_140482630`, `+424`). Only active
//! tiles tick and take uses of their interactables.
//!
//! The state a tile is left in is what the original writes to
//! `working_server/tiles/tile_XXXX_YYYY.bin` and reads back when the tile
//! is activated again (`tile+632`, applied when its length is the tile's).
//! Until a tile is let go here, it is the recorded world's (the original's
//! live state of it); the server's own are kept by the world for
//! `--persist` ([`Tiles::take_let_go`]).

use sw_core::hash::{HashMap, HashSet};
use std::path::PathBuf;

use sw_core::ground::{MeshKey, PROPERTIES_BOUGHT, TILE};
use sw_core::tile_scene::{Matrix, TileScene};
use sw_proto::Event;

/// Whether tile x is in the second world (the moon's): the original picks
/// that world's tiles there (`sub_1405F2F60`, `sub_140492280`:
/// `(float)(1000 x) > 156000.0f`, the product in 32 bits).
pub(crate) fn in_second_world(x: i32) -> bool {
    x.wrapping_mul(1000) as f32 > 156_000.0
}

/// The world of tile x: 0, or 1 for the second.
fn world_of(x: i32) -> usize {
    usize::from(in_second_world(x))
}

/// The two worlds' grids, as the scene's constructor makes them (1.15.27
/// lines 787579-787587, `reference/notes/addon_lua.md` 3.2): 256 x 256
/// tiles about (0, 0) at height 0, and 96 x 96 about (200, 0) at 80,000 m.
/// `(centre x, centre y, width, depth, height)`: grid `+48`, `+52`, `+40`,
/// `+44`, `+56`.
const GRIDS: [(i32, i32, i32, i32, f64); 2] = [(0, 0, 256, 256, 0.0), (200, 0, 96, 96, 80_000.0)];

/// The height the tiles of column `x` are at: their world's.
pub(crate) fn world_height(x: i32) -> f64 {
    GRIDS[world_of(x)].4
}

/// Whether a tile is on its world's grid (`sub_140481E00`, `sub_140482320`):
/// `x` from the centre less half the width, up to and without the centre
/// plus half; `y` the same.
fn on_grid(world: usize, x: i32, y: i32) -> bool {
    let (cx, cy, w, d, _) = GRIDS[world];
    x >= cx - w / 2 && x < cx + w / 2 && y >= cy - d / 2 && y < cy + d / 2
}

/// How many ticks the keep check waits: the vehicle streamer's counter
/// (`mgr+128`, game `+74032`), which `sub_1404DF200` counts from 60 down
/// to 0 after the tiles' pass; the check is made when it is 0.
const KEEP_EVERY: u32 = 60;

/// Ticks between two tiles of a world activated or let go (`+424`).
const SPACING: u32 = 5;

/// Heights (above the world's) under which a player counts: wanting tiles
/// at all (`+40000`), being near (`+8000`, a change of which looks again),
/// keeping them (`+8200`).
const WITHIN: f64 = 40_000.0;
const NEAR: f64 = 8_000.0;
const KEEP: f64 = 8_200.0;

/// Tiles wanted around a player, each way; kept within.
const AROUND: i32 = 2;
const KEPT: i32 = 3;

/// How far from the middle of the tile a player was last counted on he
/// goes before he is counted again (`550.0`, f32 corners).
const MOVED: f32 = 550.0;

/// A tile's stage (`record+0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stage {
    /// 0: not loaded.
    Idle,
    /// 1: loaded and run.
    Active,
    /// 2: being read (`thread_task_load_file_to_simulating`).
    Reading,
    /// 3: being saved (`thread_task_save_simulating_to_file`).
    Saving,
}

/// A tile of a world (`c_pseudo_data_tile`, `sub_14047AF20`).
#[derive(Debug)]
struct Record {
    x: i32,
    y: i32,
    /// The tile's file (`+216`); empty for the open sea.
    name: String,
    stage: Stage,
    /// Whether it is wanted (`+4`).
    wanted: bool,
    /// Its scene while active, and while being read; `None` for a tile
    /// that could not be read (or without the game's files).
    scene: Option<TileScene>,
}

/// One of the two worlds' tile streamers (`+624` bytes each).
#[derive(Debug, Default)]
struct Grid {
    /// Every record, in the order they were made (`+112`): the world's
    /// tiles first, the open sea's as they are wanted.
    records: Vec<Record>,
    at: HashMap<(i32, i32), usize>,
    /// The wanted, in the order they were wanted (`+88`).
    wanted: Vec<usize>,
    /// The tiles discovered (`+312`).
    discovered: HashSet<(i32, i32)>,
    /// The states asked for and not answered yet (`+376`): peer, tile.
    asked: Vec<(u16, i32, i32)>,
    /// Ticks until the next tile may be activated or let go (`+424`).
    wait: u32,
}

/// What the streamer knows of a player (peer `+352`..`+361`).
#[derive(Debug, Clone, Copy)]
struct Watch {
    /// The tile he was last counted on.
    tile: (i32, i32),
    /// Whether he was below the world's height + 8000 m then.
    near: bool,
    /// Whether he is to be counted again however far he went.
    again: bool,
}

/// A player as the streamer sees him.
#[derive(Debug, Clone, Copy)]
pub struct Viewer {
    pub peer_id: u16,
    /// In the game with a character (peer `+280 == 2`, `+152`).
    pub in_game: bool,
    /// Where he is (peer `+64`..`+80`).
    pub at: Option<[f64; 3]>,
}

/// What clients are to be told.
#[derive(Debug, Clone, PartialEq)]
pub enum Told {
    /// Every client.
    All(Event),
    /// One.
    Peer(u16, Event),
}

/// A fluid trade marker of a tile that was activated (`tile+128`, entries
/// of 56 bytes, `sub_1404CF020` case 14 of v1.15.33).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FluidTrade {
    pub tile: (i32, i32),
    pub marker: sw_core::tile_scene::FluidMarker,
    /// The vehicle it trades with (`+24`), 0 for none yet.
    pub vehicle: u32,
    /// Whether the tile is active.
    pub active: bool,
    /// The tile was activated since it was last looked for a vehicle.
    pub look: bool,
}

#[derive(Debug, Default)]
pub struct Tiles {
    rom: Option<PathBuf>,
    /// The season's flags the tiles are read under (settings `+260`).
    season: u32,
    worlds: [Grid; 2],
    /// The state each tile was last left in, as event 71 carries it; and
    /// whether it is the server's own (a tile it let go) rather than the
    /// recorded world's.
    left: HashMap<(i32, i32), (Vec<u8>, bool)>,
    /// The tiles the players own (`record+205`), told with `add_tile`.
    owned: HashSet<(i32, i32)>,
    /// The players, by peer.
    watched: HashMap<u16, Watch>,
    /// Loaded no-sleep vehicles (container `+73`, `+76`/`+80`), by id.
    kept_by: HashMap<u32, (bool, (i32, i32))>,
    /// The keep check's counter.
    counter: u32,
    /// The ocean's wind now (`O+49168`), which turns what turns with the
    /// wind ([`Tiles::set_wind`]).
    wind: [f32; 2],
    /// The `rand()` the lights' flicker draws from. UNVERIFIED: the
    /// original's is the process's one `rand`, which much else draws from
    /// too; this one is the tiles' own, seeded as MSVC's (1).
    rand: sw_core::fish::Lcg,
    /// The records made since last asked for wanted tiles of the open sea:
    /// world, tile ([`Tiles::take_made`]).
    made: Vec<(usize, i32, i32)>,
    /// The tiles activated since last asked, the open sea's too: their
    /// static vehicles are put there then, and animals of the sea may come
    /// with each (0x1404D0840; [`Tiles::take_activated`]).
    activated: Vec<(i32, i32)>,
    /// The tiles let go since last asked, with the state they were left in.
    let_go: Vec<((i32, i32), Vec<u8>)>,
    /// Collision that moved since last asked, by tile.
    moved: HashMap<(i32, i32), Vec<(MeshKey, Matrix)>>,
    /// The tiles wanted (true) and let go while not wanted (false) since
    /// last asked: the original makes a tile's collision as it activates
    /// it and removes it as it lets it go (`sub_1404797B0`,
    /// `sub_140479D90`), so the physics reads ahead the ground of those
    /// ([`Tiles::take_ground_changes`]).
    ground_changes: Vec<((i32, i32), bool)>,
    /// The markers that trade fluid, of every tile activated so far; empty
    /// with the game's own tiles.
    pub trades: Vec<FluidTrade>,
    /// The heated rooms of the active tiles, by tile
    /// ([`TileScene::halls`]).
    halls: Vec<((i32, i32), sw_core::hazards::Hall)>,
    /// What there is to say in the server's log: (is a warning, text).
    notes: Vec<(bool, String)>,
}

/// The tile of the grid a place is on (`sub_1405F2F60`, 0x1405f2fd7 to
/// 0x1405f3059): `floor(v * 0.001 + 0.5)`, half up; the second rounding
/// there (`* 1000 / 1000`, `+ 0.5`, floor) leaves a whole number as it is;
/// then `cvttsd2si`, which gives `i32::MIN` for what does not fit.
pub fn tile_of(at: [f64; 3]) -> (i32, i32) {
    let round = |v: f64| {
        let t = (v * 0.001 + 0.5).floor();
        let t = (t * TILE / TILE + 0.5).floor();
        if t.is_nan() || t >= 2_147_483_648.0 || t < -2_147_483_648.0 {
            i32::MIN
        } else {
            t as i32
        }
    };
    (round(at[0]), round(at[2]))
}

impl Tiles {
    /// `tiles` are the world's: place in the grid and file, as the world
    /// names it (`data/tiles/island12.xml`), read from `rom`, in the
    /// world's order (`sub_140480690`). `left` is the state the world has
    /// of each (event 71's form), `discovered` the tiles discovered, and
    /// `season` the season's flags.
    pub fn new(
        rom: Option<PathBuf>,
        tiles: impl IntoIterator<Item = (i32, i32, String)>,
        left: impl IntoIterator<Item = ((i32, i32), Vec<u8>, bool)>,
        discovered: impl IntoIterator<Item = (i32, i32)>,
        season: u32,
    ) -> Tiles {
        // The ocean's first wind (0, 5), as sub_1404EEB40 sets it.
        let mut t = Tiles { rom, season, counter: 0, wind: [0.0, 5.0], rand: sw_core::fish::Lcg(1), ..Tiles::default() };
        for (x, y, name) in tiles {
            // By the grid, not `world_of`: the second one's begins at 152.
            let Some(w) = (0..2).find(|&w| on_grid(w, x, y)) else { continue };
            if !t.worlds[w].at.contains_key(&(x, y)) {
                t.worlds[w].add(x, y, name);
            }
        }
        t.left = left.into_iter().filter(|(_, data, _)| !data.is_empty()).map(|(at, data, ours)| (at, (data, ours))).collect();
        for (x, y) in discovered {
            t.worlds[world_of(x)].discovered.insert((x, y));
        }
        t
    }

    /// The tiles the players own: `add_tile` says so.
    pub fn set_owned(&mut self, owned: &HashSet<(i32, i32)>) {
        self.owned.clone_from(owned);
    }

    /// The tile a player was last counted on (peer `+352`, `+356`); 0, 0
    /// for one never counted, as the peer starts.
    pub fn peer_tile(&self, peer: u16) -> (i32, i32) {
        self.watched.get(&peer).map_or((0, 0), |w| w.tile)
    }

    /// The tile a loaded keep-active vehicle was last counted on (`S+76`,
    /// `S+80`); 0, 0 for one never counted.
    pub fn vehicle_tile(&self, vehicle_id: u32) -> (i32, i32) {
        self.kept_by.get(&vehicle_id).map_or((0, 0), |(_, tile)| *tile)
    }

    /// The ocean's wind now, m/s along x and z (`O+49168`): the tiles'
    /// tick turns what turns with the wind by its speed / 60.
    pub fn set_wind(&mut self, wind: [f32; 2]) {
        self.wind = wind;
    }

    /// One tick of the streamer: `players` as they are now, the loaded
    /// no-sleep vehicles by id and place. What clients are to be told.
    pub fn step(&mut self, players: &[Viewer], keepers: &[(u32, [f64; 3])]) -> Vec<Told> {
        let mut told = Vec::new();
        self.watched.retain(|id, _| players.iter().any(|p| p.peer_id == *id));
        self.kept_by.retain(|id, _| keepers.iter().any(|(k, _)| k == id));
        // sub_140492620 (its last argument: the counter is 0).
        if self.counter == 0 {
            self.keep_check(players, keepers, &mut told);
        }
        for p in players.iter().filter(|p| p.peer_id != 0 && p.in_game) {
            let Some(at) = p.at else { continue };
            self.watch(p.peer_id, at, &mut told);
        }
        for (id, at) in keepers {
            self.watch_vehicle(*id, *at, &mut told);
        }
        self.answer(players, &mut told);
        // sub_1404920E0: both worlds' records.
        for w in 0..2 {
            self.run(w);
        }
        // sub_1404DF200, after: the counter goes down, or round to 60.
        self.counter = if self.counter == 0 { KEEP_EVERY } else { self.counter - 1 };
        told
    }

    /// Part 1 of `sub_140492620`: the wanted tiles nobody keeps any more
    /// are not.
    fn keep_check(&mut self, players: &[Viewer], keepers: &[(u32, [f64; 3])], told: &mut Vec<Told>) {
        for w in 0..2 {
            let mut k = 0;
            while k < self.worlds[w].wanted.len() {
                let r = self.worlds[w].wanted[k];
                let (x, y) = (self.worlds[w].records[r].x, self.worlds[w].records[r].y);
                if self.kept(w, x, y, players, keepers) {
                    k += 1;
                    continue;
                }
                self.worlds[w].records[r].wanted = false;
                told.push(Told::All(Event::RemoveTile { x, y }));
                self.worlds[w].wanted.remove(k);
            }
        }
    }

    /// Whether a player or a loaded no-sleep vehicle keeps tile `(x, y)` of
    /// world `w`: below the world's height + 8200 m and within three tiles
    /// of the tile it was last counted on; for the second world, also
    /// across its edges 32 tiles away (0x140492790 .. 0x140492a2c).
    fn kept(&self, w: usize, x: i32, y: i32, players: &[Viewer], keepers: &[(u32, [f64; 3])]) -> bool {
        let within = |t: (i32, i32), x: i32, y: i32| x.abs_diff(t.0) <= KEPT as u32 && y.abs_diff(t.1) <= KEPT as u32;
        for p in players.iter().filter(|p| p.peer_id != 0) {
            let (Some(watch), Some(at)) = (self.watched.get(&p.peer_id), p.at) else { continue };
            if GRIDS[w].4 + KEEP > at[1] && within(watch.tile, x, y) {
                return true;
            }
            if w == 1
                && GRIDS[1].4 + KEEP > at[1]
                && (within(watch.tile, x - 32, y) || within(watch.tile, x + 32, y) || within(watch.tile, x, y - 32) || within(watch.tile, x, y + 32))
            {
                return true;
            }
        }
        // The vehicles' height is their body's now (L+504); the tile the one
        // they were last counted on (S+76, S+80).
        keepers.iter().any(|(id, at)| GRIDS[w].4 + KEEP > at[1] && self.kept_by.get(id).is_some_and(|(_, tile)| within(*tile, x, y)))
    }

    /// Part 2 of `sub_140492620` for one player in the game at `at`.
    fn watch(&mut self, peer: u16, at: [f64; 3], told: &mut Vec<Told>) {
        let tile = tile_of(at);
        let w = world_of(tile.0);
        let near = GRIDS[w].4 + NEAR > at[1];
        let within = GRIDS[w].4 + WITHIN > at[1];
        let watch = self.watched.entry(peer).or_insert(Watch { tile: (0, 0), near: false, again: true });
        if near != watch.near {
            watch.near = near;
            watch.again = true;
        } else if !watch.again && !moved(watch.tile, at) {
            return;
        }
        watch.tile = tile;
        watch.again = false;
        // None around i32::MIN, the tile of a place no int holds.
        for x in tile.0.wrapping_sub(AROUND)..=tile.0.wrapping_add(AROUND) {
            for y in tile.1.wrapping_sub(AROUND)..=tile.1.wrapping_add(AROUND) {
                if within && !self.is_wanted(w, x, y) {
                    self.discover(w, x, y, told);
                    self.want(w, x, y, told);
                }
                if w == 1 {
                    // The second world's tiles repeat 32 apart beyond its
                    // middle (0x140493108 ..): x below 184 is also x + 32,
                    // from 216 x - 32; y below -16 also y + 32, above 15
                    // y - 32.
                    let wx = if x + 32 > 247 { x - 32 } else if x + 32 < 216 { x + 32 } else { x };
                    let wy = if y > 15 { y - 32 } else if y < -16 { y + 32 } else { y };
                    // Revealed only within two tiles of the player, which a
                    // tile 32 away never is (0x140493193).
                    if within && !self.is_wanted(1, wx, wy) {
                        if (wx - tile.0).abs() <= AROUND && (wy - tile.1).abs() <= AROUND {
                            self.discover(1, wx, wy, told);
                        }
                        self.want(1, wx, wy, told);
                    }
                }
            }
        }
    }

    /// Part 3 of `sub_140492620`: a loaded no-sleep vehicle wants the tiles
    /// around it as a player does, in both worlds' grids, clipped to
    /// -256..=256.
    fn watch_vehicle(&mut self, id: u32, at: [f64; 3], told: &mut Vec<Told>) {
        let tile = tile_of(at);
        let w = world_of(tile.0);
        let near = GRIDS[w].4 + NEAR > at[1];
        let within = GRIDS[w].4 + WITHIN > at[1];
        let (was_near, was_at) = self.kept_by.get(&id).copied().unwrap_or((false, (0, 0)));
        if near == was_near && !moved(was_at, at) {
            return;
        }
        self.kept_by.insert(id, (near, tile));
        for x in tile.0.saturating_sub(AROUND).max(-256)..=tile.0.saturating_add(AROUND).min(256) {
            for y in tile.1.saturating_sub(AROUND).max(-256)..=tile.1.saturating_add(AROUND).min(256) {
                for k in 0..2 {
                    if within && !self.is_wanted(k, x, y) {
                        self.discover(k, x, y, told);
                        self.want(k, x, y, told);
                    }
                }
            }
        }
    }

    fn is_wanted(&self, w: usize, x: i32, y: i32) -> bool {
        let g = &self.worlds[w];
        g.wanted.iter().any(|&r| (g.records[r].x, g.records[r].y) == (x, y))
    }

    /// A tile discovered, and every client told so, when it was not. Not the
    /// original's: none far off the grids, which end at 248. One who is
    /// somewhere else every tick had 1500 a second kept and told.
    fn discover(&mut self, w: usize, x: i32, y: i32, told: &mut Vec<Told>) {
        if x.unsigned_abs() <= 300 && y.unsigned_abs() <= 300 && self.worlds[w].discovered.insert((x, y)) {
            told.push(Told::All(Event::RevealTile { x, y }));
        }
    }

    /// `sub_140482320`: tile `(x, y)` of world `w` wanted - its record made
    /// for the open sea when there is none (`sub_1404824F0`) - and every
    /// client told `add_tile`. Nothing off the grid.
    fn want(&mut self, w: usize, x: i32, y: i32, told: &mut Vec<Told>) {
        if !on_grid(w, x, y) {
            return;
        }
        let g = &mut self.worlds[w];
        let r = match g.at.get(&(x, y)) {
            Some(&r) => r,
            None => {
                self.made.push((w, x, y));
                g.add(x, y, String::new())
            }
        };
        g.wanted.push(r);
        g.records[r].wanted = true;
        self.ground_changes.push(((x, y), true));
        told.push(Told::All(Event::AddTile { x, y, flag: self.owned.contains(&(x, y)) }));
    }

    /// Part 4 of `sub_140492620`: the states asked for of active tiles, to
    /// those who asked. What is asked of a tile off the grid is dropped;
    /// the rest waits.
    fn answer(&mut self, players: &[Viewer], told: &mut Vec<Told>) {
        for w in 0..2 {
            let mut k = 0;
            while k < self.worlds[w].asked.len() {
                let (peer, x, y) = self.worlds[w].asked[k];
                if !on_grid(w, x, y) {
                    self.worlds[w].asked.remove(k);
                    continue;
                }
                let active = self.worlds[w].at.get(&(x, y)).is_some_and(|&r| self.worlds[w].records[r].stage == Stage::Active);
                if !active || !players.iter().any(|p| p.peer_id == peer) {
                    k += 1;
                    continue;
                }
                let data = self.state_now(w, x, y);
                told.push(Told::Peer(peer, Event::UpdateTileState { x, y, data }));
                self.worlds[w].asked.remove(k);
            }
        }
    }

    /// Request 40 `update_tile_state` (`sub_140492280`): the state of the
    /// tile is told once it is active; the same ask twice is kept once.
    pub fn ask(&mut self, peer: u16, x: i32, y: i32) {
        let asked = &mut self.worlds[world_of(x)].asked;
        if !asked.contains(&(peer, x, y)) {
            asked.push((peer, x, y));
        }
    }

    /// Forgets what a player who has gone asked for. The original keeps it
    /// for ever, to no effect a client could see; here it would be looked
    /// up every tick, and one client can ask for all 74 752 tiles.
    pub fn forget_peer(&mut self, peer: u16) {
        for grid in &mut self.worlds {
            grid.asked.retain(|a| a.0 != peer);
        }
    }

    /// `sub_140482630` for world `w`: each record a stage on, one tile at
    /// most activated or let go every five ticks; the active ones tick.
    fn run(&mut self, w: usize) {
        if self.worlds[w].wait > 0 {
            self.worlds[w].wait -= 1;
        }
        for r in 0..self.worlds[w].records.len() {
            let before = self.worlds[w].records[r].stage;
            let may = self.worlds[w].wait == 0;
            self.stage(w, r, may);
            let after = self.worlds[w].records[r].stage;
            if (after == Stage::Active && before != Stage::Active) || (after == Stage::Idle && before != Stage::Idle) {
                self.worlds[w].wait = SPACING;
            }
        }
    }

    /// `sub_14047CB20` on the server for one record. The reading and the
    /// saving the original does on threads are done at once here, and
    /// taken as finished the next time the record is looked at.
    fn stage(&mut self, w: usize, r: usize, may: bool) {
        let rec = &self.worlds[w].records[r];
        let (x, y) = (rec.x, rec.y);
        match (rec.stage, rec.wanted) {
            (Stage::Idle, true) => {
                let scene = self.read(x, y);
                let rec = &mut self.worlds[w].records[r];
                rec.scene = scene;
                rec.stage = Stage::Reading;
            }
            (Stage::Active, false) => {
                // thread_task_save_simulating_to_file (sub_14047A020): the
                // tile's name and its state written out; the scene goes
                // with the task and ticks no more.
                let rec = &mut self.worlds[w].records[r];
                rec.stage = Stage::Saving;
                self.trades.iter_mut().filter(|t| t.tile == (x, y)).for_each(|t| t.active = false);
                let state = match &rec.scene {
                    Some(scene) => {
                        let state = scene.state();
                        self.left.insert((x, y), (state.clone(), true));
                        state
                    }
                    // A tile not run here is left as it was.
                    None => self.left.get(&(x, y)).map_or_else(Vec::new, |(d, _)| d.clone()),
                };
                self.let_go.push(((x, y), state));
            }
            (Stage::Saving, _) if may => {
                // sub_140479D90, then the scene destroyed.
                let rec = &mut self.worlds[w].records[r];
                rec.scene = None;
                rec.stage = Stage::Idle;
                self.halls.retain(|(tile, _)| *tile != (x, y));
                if !rec.wanted {
                    self.ground_changes.push(((x, y), false));
                }
                let name = if rec.name.is_empty() { "the open sea" } else { rec.name.as_str() };
                self.notes.push((false, format!("tiles: ({x}, {y}) {name} let go")));
            }
            (Stage::Reading, _) if may => {
                self.activate(w, r);
                self.tick_one(w, r);
            }
            (Stage::Active, true) => self.tick_one(w, r),
            _ => {}
        }
    }

    /// `sub_1404797B0` and the rest of `sub_14047CB20`'s stage 2: the tile
    /// placed and its state read back, the signs of bought properties
    /// taken away.
    fn activate(&mut self, w: usize, r: usize) {
        let rec = &mut self.worlds[w].records[r];
        rec.stage = Stage::Active;
        let (x, y) = (rec.x, rec.y);
        self.activated.push((x, y));
        let Some(scene) = rec.scene.as_mut() else { return };
        let (left, ours) = self.left.get(&(x, y)).map_or((&[][..], false), |(d, o)| (d.as_slice(), *o));
        let taken = match scene.restore(left) {
            Ok(taken) => taken,
            Err(reason) => {
                self.notes.push((true, format!("tiles: ({x}, {y}) {}: the state it was left in is not taken: {reason}", rec.name)));
                false
            }
        };
        // The original takes the signs away at every activation, after the
        // state read back (and so once more each time a tile it left is
        // activated again: they go down by 1000 m each time). The recorded
        // world's state is the original's own of a tile it has active,
        // signs already gone: a tile in that state is not done again.
        if PROPERTIES_BOUGHT && (ours || !taken) {
            scene.take_signs_away();
        }
        let moved = scene.take_moved();
        if !moved.is_empty() {
            self.moved.entry((x, y)).or_default().extend(moved);
        }
        if self.trades.iter().any(|t| t.tile == (x, y)) {
            self.trades.iter_mut().filter(|t| t.tile == (x, y)).for_each(|t| (t.active, t.look) = (true, true));
        } else {
            let markers = scene.fluid_markers();
            self.trades.extend(markers.into_iter().map(|marker| FluidTrade { tile: (x, y), marker, vehicle: 0, active: true, look: true }));
        }
        self.halls.extend(scene.halls().map(|hall| ((x, y), hall)));
        let open = scene.doors.iter().filter(|d| d.pos_index == 1).count();
        self.notes.push((
            false,
            format!("tiles: ({x}, {y}) {} active: {} door(s), {open} of them open or opening, {} switch(es)", rec.name, scene.doors.len(), scene.switches.len()),
        ));
    }

    /// The heated rooms of the active tiles, for the parts that read the
    /// temperature and for the people.
    pub fn halls(&self) -> impl Iterator<Item = sw_core::hazards::Hall> + '_ {
        self.halls.iter().map(|(_, hall)| *hall)
    }

    /// The scene's tick (`sub_140474B90`), and what it moved of the ground.
    fn tick_one(&mut self, w: usize, r: usize) {
        let rec = &mut self.worlds[w].records[r];
        let Some(scene) = rec.scene.as_mut() else { return };
        scene.tick_in(self.wind, &mut self.rand);
        let moved = scene.take_moved();
        if !moved.is_empty() {
            self.moved.entry((rec.x, rec.y)).or_default().extend(moved);
        }
    }

    /// The scene of a tile from its file, as the reading task makes it
    /// (`sub_14047ADF0` -> `sub_140471C30`); none for the open sea or
    /// without the game's files.
    fn read(&mut self, x: i32, y: i32) -> Option<TileScene> {
        let name = self.worlds[world_of(x)].at.get(&(x, y)).map(|&r| self.worlds[world_of(x)].records[r].name.clone())?;
        if name.is_empty() {
            return None;
        }
        let rom = self.rom.as_ref()?;
        let read = std::fs::read(sw_core::mods::file(rom, &name)).map_err(|e| e.to_string());
        match read.and_then(|text| TileScene::parse_in(&String::from_utf8_lossy(&text), x, y, self.season)) {
            Ok(scene) => Some(scene),
            Err(reason) => {
                self.notes.push((true, format!("tiles: ({x}, {y}) {name} is not run: {reason}")));
                None
            }
        }
    }

    /// The record of an active tile with a scene.
    fn active(&mut self, x: i32, y: i32) -> Option<&mut TileScene> {
        let g = &mut self.worlds[world_of(x)];
        let &r = g.at.get(&(x, y))?;
        let rec = &mut g.records[r];
        if rec.stage != Stage::Active {
            return None;
        }
        rec.scene.as_mut()
    }

    /// A player at `at` used the interactable `number` of the tile he is on
    /// (event 22 as the server's own peer applies it, `sub_1405F2F60`):
    /// only an active tile has its scene. Whether there was such an
    /// interactable.
    pub fn use_interactable(&mut self, at: [f64; 3], number: u32, press: bool) -> bool {
        let (x, y) = tile_of(at);
        let used = self.active(x, y).is_some_and(|scene| scene.use_interactable(number, press));
        if let Some(scene) = self.active(x, y) {
            let moved = scene.take_moved();
            if !moved.is_empty() {
                self.moved.entry((x, y)).or_default().extend(moved);
            }
        }
        used
    }

    /// The workbench of that name on the tile a place is on
    /// (`sub_1406018E0`: the tile of the grid by `floor(v / 1000 + 0.5)`,
    /// `sub_140481E00`, and its scene's area of that name): only an active
    /// tile has its scene.
    pub fn workbench(&mut self, place: [f64; 3], name: &[u8]) -> Option<sw_core::tile_scene::Workbench> {
        let (x, y) = tile_of(place);
        self.active(x, y)?.workbench(name)
    }

    /// The edit area `number` of the tile a place is on (`sub_1405FD800`:
    /// the tile under the sender's character, `floor(v * 0.001 + 0.5)`):
    /// where it is and its size; only an active tile has its scene.
    pub fn edit_area(&mut self, place: [f64; 3], number: u32) -> Option<(sw_core::tile_scene::Matrix, [f32; 3])> {
        let (x, y) = tile_of(place);
        self.active(x, y)?.edit_area(number)
    }

    /// The edit area of a name on the tile a place is on
    /// (`sub_140604FD0`: the tile of the group's place, its scene's object
    /// of that name); only an active tile has its scene.
    pub fn edit_area_named(&mut self, place: [f64; 3], name: &[u8]) -> Option<(sw_core::tile_scene::Matrix, [f32; 3])> {
        let (x, y) = tile_of(place);
        self.active(x, y)?.edit_area_named(name)
    }

    /// Where `teleport_vehicle` puts its sender (`sub_140602A30`, its
    /// end): the record of the tile a place is on
    /// (`sub_140481E00`), nothing without one; then, of the workbenches its
    /// loads listed (`tile+80`, `sub_14047B300`: per edit area the first
    /// interactable of `interact_type` 2 naming it, with its transform and
    /// box), the last of that area's name, a metre off its side. With none
    /// of that name the place is that of an empty entry
    /// (`sub_14060E3D0`: identity, size 0), `(1, 0, 0)`: the original's.
    /// The list is filled by every load of the tile and never emptied, so
    /// a tile not active now is read from its file.
    pub fn beside_workbench(&mut self, place: [f64; 3], name: &[u8]) -> Option<[f64; 3]> {
        let (x, y) = tile_of(place);
        self.worlds[world_of(x)].at.get(&(x, y))?;
        let found = match self.active(x, y).map(|scene| scene.workbench(name)) {
            Some(found) => found,
            None => self.read(x, y).and_then(|scene| scene.workbench(name)),
        };
        Some(found.and_then(|w| w.beside).unwrap_or([1.0, 0.0, 0.0]))
    }

    /// The records made for tiles of the open sea since last asked (world,
    /// tile), in that order: who joins later is told of them.
    pub fn take_made(&mut self) -> Vec<(usize, i32, i32)> {
        std::mem::take(&mut self.made)
    }

    /// The tiles activated since last asked, in that order.
    pub fn take_activated(&mut self) -> Vec<(i32, i32)> {
        std::mem::take(&mut self.activated)
    }

    /// The collision meshes moved since last asked, by tile.
    pub fn take_moved(&mut self) -> Vec<((i32, i32), Vec<(MeshKey, Matrix)>)> {
        let mut moved: Vec<_> = std::mem::take(&mut self.moved).into_iter().collect();
        moved.sort_unstable_by_key(|(at, _)| *at);
        moved
    }

    /// Where every collision mesh of a tile that hangs on something now is:
    /// as its scene has it while it is active, else as the state it was
    /// left in puts it (read for the asking, nothing kept).
    pub fn pieces(&mut self, x: i32, y: i32) -> Vec<(MeshKey, Matrix)> {
        if let Some(scene) = self.active(x, y) {
            return scene.pieces();
        }
        let Some(mut scene) = self.read(x, y) else { return Vec::new() };
        let (left, ours) = self.left.get(&(x, y)).map_or((&[][..], false), |(d, o)| (d.as_slice(), *o));
        let taken = scene.restore(left).unwrap_or(false);
        if PROPERTIES_BOUGHT && (ours || !taken) {
            scene.take_signs_away();
        }
        scene.pieces()
    }

    /// The state of an active tile as event 71 carries it; the state it
    /// was left in otherwise.
    fn state_now(&mut self, w: usize, x: i32, y: i32) -> Vec<u8> {
        let left = self.left.get(&(x, y)).map_or_else(Vec::new, |(d, _)| d.clone());
        let g = &self.worlds[w];
        let scene = g.at.get(&(x, y)).and_then(|&r| g.records[r].scene.as_ref());
        scene.map_or(left, TileScene::state)
    }

    /// The tiles wanted, both worlds', in the order they were: what a
    /// joining client is told to load (`sub_1406961B0`, 0x14069a1f0).
    pub fn wanted(&self) -> Vec<Event> {
        let mut out = Vec::new();
        for g in &self.worlds {
            for &r in &g.wanted {
                let (x, y) = (g.records[r].x, g.records[r].y);
                out.push(Event::AddTile { x, y, flag: self.owned.contains(&(x, y)) });
            }
        }
        out
    }

    /// Whether a tile is active.
    pub fn is_active(&self, x: i32, y: i32) -> bool {
        let g = &self.worlds[world_of(x)];
        g.at.get(&(x, y)).is_some_and(|&r| g.records[r].stage == Stage::Active)
    }

    /// The tiles discovered since the start, both worlds'.
    pub fn discovered(&self) -> Vec<(i32, i32)> {
        let mut out: Vec<_> = self.worlds.iter().flat_map(|g| g.discovered.iter().copied()).collect();
        out.sort_unstable();
        out
    }

    /// The tiles let go since last asked, with the state each was left in:
    /// the files `working_server/tiles/tile_XXXX_YYYY.bin` of the original,
    /// which its save copies (`--persist` keeps them in the world).
    pub fn take_let_go(&mut self) -> Vec<((i32, i32), Vec<u8>)> {
        std::mem::take(&mut self.let_go)
    }

    /// The tiles wanted (true) and let go while no longer wanted (false)
    /// since last asked, in that order.
    pub fn take_ground_changes(&mut self) -> Vec<((i32, i32), bool)> {
        std::mem::take(&mut self.ground_changes)
    }

    /// What happened that the log should have, since last asked.
    pub fn take_notes(&mut self) -> Vec<(bool, String)> {
        std::mem::take(&mut self.notes)
    }
}

impl Grid {
    /// A record for tile `(x, y)` at the end of the list (`sub_1404824F0`).
    fn add(&mut self, x: i32, y: i32, name: String) -> usize {
        self.records.push(Record { x, y, name, stage: Stage::Idle, wanted: false, scene: None });
        self.at.insert((x, y), self.records.len() - 1);
        self.records.len() - 1
    }
}

/// Whether a place is out of the 1100 m square about the middle of a tile
/// (`(float)(1000 x) -+ 550.0f` against the f64 place).
fn moved(tile: (i32, i32), at: [f64; 3]) -> bool {
    let (mx, mz) = (tile.0.wrapping_mul(1000) as f32, tile.1.wrapping_mul(1000) as f32);
    f64::from(mx - MOVED) > at[0] || at[0] > f64::from(mx + MOVED) || f64::from(mz - MOVED) > at[2] || at[2] > f64::from(mz + MOVED)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn player(peer_id: u16, at: [f64; 3]) -> Viewer {
        Viewer { peer_id, in_game: true, at: Some(at) }
    }

    fn adds(told: &[Told]) -> Vec<(i32, i32)> {
        told.iter().filter_map(|t| matches!(t, Told::All(Event::AddTile { .. })).then(|| t)).map(|t| match t {
            Told::All(Event::AddTile { x, y, .. }) => (*x, *y),
            _ => unreachable!(),
        }).collect()
    }

    fn removes(told: &[Told]) -> Vec<(i32, i32)> {
        told.iter().filter_map(|t| match t {
            Told::All(Event::RemoveTile { x, y }) => Some((*x, *y)),
            _ => None,
        }).collect()
    }

    fn world() -> Tiles {
        Tiles::new(None, [(0, 0, "data/tiles/island12.xml".to_owned()), (0, -1, "data/tiles/island11.xml".to_owned())], [((0, 0), vec![0, 1, 0, 0, 0], false)], [(0, 0)], 0)
    }

    /// Somebody flung out of the world, as far as a number goes, wants no
    /// tiles there, nor does a no-sleep vehicle.
    #[test]
    fn nobody_is_near_the_tiles_of_nowhere() {
        for far in [2_147_483_647_000.0, -2_147_483_647_000.0, 1e300, f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
            let mut tiles = world();
            let mut told = Vec::new();
            for at in [[far, 10.0, 0.0], [0.0, 10.0, far], [far; 3]] {
                tiles.watch(2, at, &mut told);
                tiles.watch_vehicle(7, at, &mut told);
                tiles.kept(0, 5, 5, &[player(2, at)], &[(7, at)]);
            }
            assert!(adds(&told).iter().all(|t| on_grid(0, t.0, t.1) || on_grid(1, t.0, t.1)), "{far}: {told:?}");
        }
        // Nor does he discover them, one after the other.
        let mut tiles = world();
        let (known, mut told) = (tiles.discovered().len(), Vec::new());
        for step in 0..1000 {
            tiles.watch(2, [1e6 + 5000.0 * f64::from(step), 10.0, 0.0], &mut told);
        }
        assert_eq!((tiles.discovered().len(), told.len()), (known, 0));
    }

    /// A player in the game wants the five by five around him at once,
    /// each revealed unless discovered; the tiles become active one every
    /// five ticks of the world (read on one tick, activated on the next
    /// when the world waits for nothing, then a wait of five), and the
    /// states asked are told once they are.
    #[test]
    fn the_tiles_around_a_player_are_wanted_then_activated_one_by_one() {
        let mut tiles = world();
        let bob = [player(2, [10.0, 5.0, -20.0])];
        let told = tiles.step(&bob, &[]);
        let added = adds(&told);
        assert_eq!(added.len(), 25);
        assert_eq!(added[0], (-2, -2));
        // Revealed: all but the one discovered, each before its add_tile.
        let reveals = told.iter().filter(|t| matches!(t, Told::All(Event::RevealTile { .. }))).count();
        assert_eq!(reveals, 24);
        // The open sea's got their records, which who joins later is told.
        let made = tiles.take_made();
        assert_eq!((made.len(), made[0]), (23, (0, -2, -2)));
        assert!(!made.contains(&(0, 0, -1)) && tiles.take_made().is_empty());
        assert_eq!(told[0], Told::All(Event::RevealTile { x: -2, y: -2 }));
        assert_eq!(told[1], Told::All(Event::AddTile { x: -2, y: -2, flag: false }));
        assert!(!told.contains(&Told::All(Event::RevealTile { x: 0, y: 0 })));
        // The world's tiles first in the records, the open sea after: the
        // two islands are activated first.
        tiles.ask(2, 0, 0);
        tiles.ask(2, 0, 0);
        tiles.ask(2, 0, -1);
        let mut first_active = Vec::new();
        let mut answers = Vec::new();
        for tick in 1..200 {
            let told = tiles.step(&bob, &[]);
            assert!(adds(&told).is_empty(), "staying, nothing more is wanted");
            for t in told {
                if let Told::Peer(2, Event::UpdateTileState { x, y, data }) = t {
                    answers.push((tick, x, y, data));
                }
            }
            for x in -2..=2 {
                for y in -2..=2 {
                    if tiles.is_active(x, y) && !first_active.iter().any(|(_, a)| *a == (x, y)) {
                        first_active.push((tick, (x, y)));
                    }
                }
            }
        }
        assert_eq!(first_active.len(), 25);
        assert_eq!(first_active[0], (1, (0, 0)));
        assert_eq!(first_active[1], (6, (0, -1)));
        assert_eq!(first_active[2].0, 11);
        assert_eq!(first_active[24].0, 1 + 24 * 5);
        // Told once each, the tick after the tile is active, with the state
        // it was left in.
        assert_eq!(answers, [(2, 0, 0, vec![0, 1, 0, 0, 0]), (7, 0, -1, vec![])]);
    }

    /// Away from them, the tiles stay wanted until the next keep check (one
    /// tick in 61), then each is told removed and let go, one every five
    /// ticks, its state kept and taken back when it is activated again.
    #[test]
    fn tiles_nobody_is_near_are_let_go_at_the_keep_check() {
        let mut tiles = world();
        let mut bob = [player(2, [0.0, 5.0, 0.0])];
        for _ in 0..200 {
            tiles.step(&bob, &[]);
        }
        assert!(tiles.is_active(0, 0));
        // Ten kilometres east: tiles 8..12 wanted, the old ones kept until
        // the check.
        bob[0].at = Some([10_000.0, 5.0, 0.0]);
        let mut removed = Vec::new();
        let mut checked_at = None;
        for tick in 0..61 {
            let told = tiles.step(&bob, &[]);
            if tick == 0 {
                assert_eq!(adds(&told).len(), 25);
            }
            if !removes(&told).is_empty() {
                checked_at.get_or_insert(tick);
            }
            removed.extend(removes(&told));
        }
        assert_eq!(removed.len(), 25, "{removed:?}");
        assert!(removed.contains(&(0, 0)) && removed.contains(&(-2, 2)));
        assert!(checked_at.is_some());
        // Let go a while later, the state written out.
        for _ in 0..400 {
            tiles.step(&bob, &[]);
        }
        assert!(!tiles.is_active(0, 0));
        assert!(tiles.is_active(10, 0));
        let let_go = tiles.take_let_go();
        assert_eq!(let_go.len(), 25);
        assert!(let_go.contains(&((0, 0), vec![0, 1, 0, 0, 0])));
    }

    /// Kept within three tiles of where a player was last counted, below
    /// 8200 m; a player 3 tiles off keeps them, 4 does not.
    #[test]
    fn a_player_keeps_the_tiles_within_three() {
        let mut tiles = world();
        let mut bob = [player(2, [0.0, 5.0, 0.0])];
        tiles.step(&bob, &[]);
        bob[0].at = Some([3_000.0, 5.0, 0.0]);
        let mut removed = Vec::new();
        for _ in 0..61 {
            removed.extend(removes(&tiles.step(&bob, &[])));
        }
        // Columns -2 and -1 go (5 + 5), 0..2 stay.
        assert_eq!(removed.len(), 10, "{removed:?}");
        assert!(removed.iter().all(|(x, _)| *x < 0));
        // High above: wanting needs below 40 km, keeping below 8.2 km; all
        // he wanted go, the 15 he wanted at 3 km along too.
        bob[0].at = Some([3_000.0, 9_000.0, 0.0]);
        let mut removed = Vec::new();
        for _ in 0..61 {
            removed.extend(removes(&tiles.step(&bob, &[])));
        }
        assert_eq!(removed.len(), 30);
    }

    /// Counted again only past 550 m from the middle of the tile he was
    /// last counted on (f32 corners), or when he crosses 8000 m.
    #[test]
    fn a_player_is_counted_again_when_he_leaves_his_tiles_square() {
        assert!(!moved((0, 0), [549.0, 0.0, -550.0]));
        assert!(moved((0, 0), [550.001, 0.0, 0.0]));
        assert!(moved((1, 0), [449.0, 0.0, 0.0]));
        assert!(!moved((1, 0), [450.0, 0.0, 0.0]));
        let mut tiles = world();
        let mut bob = [player(2, [0.0, 5.0, 0.0])];
        tiles.step(&bob, &[]);
        // Into tile (1, 0) but within 550 m of (0, 0): nothing.
        bob[0].at = Some([540.0, 5.0, 0.0]);
        assert!(adds(&tiles.step(&bob, &[])).is_empty());
        bob[0].at = Some([560.0, 5.0, 0.0]);
        assert_eq!(adds(&tiles.step(&bob, &[])), [(3, -2), (3, -1), (3, 0), (3, 1), (3, 2)]);
    }

    /// The moon's grid begins at x 152: its first columns are its tiles
    /// too, not records of the open sea.
    #[test]
    fn the_first_columns_of_the_moon_are_the_moons() {
        let names = (-2..=2).map(|y| (155, y, "data/tiles/moon_surface_2_0.xml".to_owned()));
        let mut tiles = Tiles::new(None, names, [], [], 0);
        let told = tiles.step(&[player(2, [157_000.0, 80_005.0, 0.0])], &[]);
        assert!(adds(&told).contains(&(155, 0)));
        let made = tiles.take_made();
        assert!(made.contains(&(1, 156, 0)) && made.iter().all(|(w, x, _)| *w == 1 && *x != 155), "{made:?}");
    }

    /// Without the game's files the tiles are still streamed: an active
    /// tile's state is the one it was left in; uses find no scene.
    #[test]
    fn a_tile_without_its_file_tells_the_state_it_was_left_in() {
        let mut tiles = world();
        let bob = [player(2, [0.0, 5.0, 0.0])];
        tiles.ask(2, 0, 0);
        let mut told = Vec::new();
        for _ in 0..3 {
            told.extend(tiles.step(&bob, &[]));
        }
        assert!(told.contains(&Told::Peer(2, Event::UpdateTileState { x: 0, y: 0, data: vec![0, 1, 0, 0, 0] })));
        assert!(!tiles.use_interactable([0.0; 3], 5, true));
        assert_eq!(tile_of([-7_600.0, 0.0, 11_499.0]), (-8, 11));
        // Half up, as floor(v * 0.001 + 0.5) has it.
        assert_eq!(tile_of([-8_500.0, 0.0, 500.0]), (-8, 1));
        assert_eq!(tile_of([f64::NAN, 0.0, 1e300]), (i32::MIN, i32::MIN));
        assert!(in_second_world(157) && !in_second_world(156));
        assert!(on_grid(0, -128, 127) && !on_grid(0, 128, 0) && !on_grid(0, 0, -129));
        assert!(on_grid(1, 152, -48) && !on_grid(1, 248, 0));
    }

    /// Players not in the game, or of peer 0, want nothing; a state asked
    /// for a tile off the grid is dropped.
    #[test]
    fn only_players_in_the_game_want_tiles() {
        let mut tiles = world();
        let waiting = [Viewer { peer_id: 2, in_game: false, at: Some([0.0; 3]) }, player(0, [0.0; 3])];
        assert!(tiles.step(&waiting, &[]).is_empty());
        tiles.ask(2, 500, 0);
        tiles.step(&waiting, &[]);
        assert!(tiles.worlds.iter().all(|g| g.asked.is_empty()));
    }

    /// What a player asked for goes with the player, what others asked stays.
    #[test]
    fn who_goes_leaves_no_questions_behind() {
        let mut tiles = world();
        for (peer, x) in [(2, 90), (3, 90), (2, 91), (2, 160)] {
            tiles.ask(peer, x, 0);
        }
        tiles.forget_peer(2);
        let left: Vec<_> = tiles.worlds.iter().flat_map(|g| &g.asked).copied().collect();
        assert_eq!(left, [(3, 90, 0)]);
    }

    /// A loaded no-sleep vehicle wants and keeps tiles as a player does.
    #[test]
    fn a_no_sleep_vehicle_keeps_its_tiles() {
        let mut tiles = world();
        let told = tiles.step(&[], &[(7, [0.0, 5.0, 0.0])]);
        assert_eq!(adds(&told).len(), 25);
        let mut removed = Vec::new();
        for _ in 0..200 {
            removed.extend(removes(&tiles.step(&[], &[(7, [0.0, 5.0, 0.0])])));
        }
        assert!(removed.is_empty());
        for _ in 0..61 {
            removed.extend(removes(&tiles.step(&[], &[])));
        }
        assert_eq!(removed.len(), 25);
    }

    /// The arctic base's heated rooms (its zones of type 4) are there from
    /// the tile's activation until it is let go.
    #[test]
    fn a_tiles_heated_rooms_are_there_while_it_is_active() {
        let Some(rom) = std::env::var_os("SW_GAME_ROM").map(PathBuf::from) else { return };
        let name = "data/tiles/arctic_island_playerbase.xml";
        let Ok(text) = std::fs::read_to_string(rom.join(name)) else { return };
        let mut tiles = Tiles::new(Some(rom), [(3, 4, name.to_owned())], [], [], 0);
        let bob = [player(2, [3000.0, 20.0, 4000.0])];
        tiles.step(&bob, &[]);
        assert_eq!(tiles.halls().count(), 0, "still read");
        tiles.step(&bob, &[]);
        assert!(tiles.is_active(3, 4));
        let halls: Vec<_> = tiles.halls().collect();
        assert_eq!(halls.len(), text.matches("zone_type=\"4\"").count());
        assert!(!halls.is_empty());
        let scene = tiles.active(3, 4).unwrap();
        let zone = scene.objects.iter().find(|o| o.id == "heater_zone").unwrap().world;
        let hazards = sw_core::hazards::Hazards { halls, ..Default::default() };
        assert_eq!(hazards.heat([zone[12], zone[13], zone[14]], None).0, 40.0);
        assert_eq!(hazards.heat([zone[12] - 3000.0, zone[13], zone[14] - 4000.0], None).0, 0.0);
        for _ in 0..2000 {
            tiles.step(&[player(2, [30000.0, 20.0, 40000.0])], &[]);
        }
        assert!(!tiles.is_active(3, 4));
        assert_eq!(tiles.halls().count(), 0);
    }

    /// The multiplayer base's hangar from the game's own files, when they
    /// are at hand (`SW_GAME_ROM`): its "Doors" switch opens the six left
    /// doors over 750 ticks, and the collision of each goes from the
    /// opening to where the door stands open; let go and activated again,
    /// the doors are where they were.
    #[test]
    fn the_hangar_doors_of_the_multiplayer_base_open_and_take_their_collision_along() {
        let Some(rom) = std::env::var_os("SW_GAME_ROM").map(PathBuf::from) else { return };
        let name = "data/tiles/island_43_multiplayer_base.xml";
        if !rom.join(name).is_file() {
            return;
        }
        let mut tiles = Tiles::new(Some(rom.clone()), [(-8, 11, name.to_owned())], [], [], 0);
        // Standing in the hangar: the tile is activated two ticks on.
        let probe = TileScene::parse(&std::fs::read_to_string(rom.join(name)).unwrap(), -8, 11).unwrap();
        let switch = probe.find("hangar_left_doors_logic").unwrap();
        let at = [probe.objects[switch].world[12], 20.0, probe.objects[switch].world[14]];
        let bob = [player(2, at)];
        tiles.step(&bob, &[]);
        tiles.step(&bob, &[]);
        assert!(tiles.is_active(-8, 11));
        tiles.take_moved();
        let scene = tiles.active(-8, 11).unwrap();
        let interact = scene.find("hangar_doors_left_interact").unwrap();
        let number = scene.objects[interact].number;
        let phys = scene.find("door_01_phys").unwrap();
        let shut = scene.objects[phys].world;
        let open_marker = scene.objects[scene.find("door_01_open").unwrap()].world;
        let shut_marker = scene.objects[scene.find("door_01_closed").unwrap()].world;
        println!("physics: base tile: {} objects, state {} bytes, {} doors, interactable {number}", scene.objects.len(), scene.state_len, scene.doors.len());
        assert_eq!(scene.state_len, sw_core::tile_scene::decode_changes(&scene.state()).1);
        assert!(tiles.use_interactable(at, number, true));
        let mut ticks = 0;
        loop {
            tiles.step(&bob, &[]);
            ticks += 1;
            let scene = tiles.active(-8, 11).unwrap();
            let door = scene.doors.iter().find(|d| scene.objects[d.object].id == "logic3").unwrap();
            if door.pos_factor >= 1.0 || ticks > 2000 {
                break;
            }
        }
        // One tick for the switch, 750 for the door.
        println!("physics: base tile: door_01 open after {ticks} ticks");
        assert_eq!(ticks, 751);
        let scene = tiles.active(-8, 11).unwrap();
        let now = scene.objects[phys].world;
        let moved = [now[12] - shut[12], now[14] - shut[14]];
        let want = [open_marker[12] - shut_marker[12], open_marker[14] - shut_marker[14]];
        println!("physics: base tile: door_01_phys moved by {moved:?}, the markers are {want:?} apart");
        assert!((moved[0] - want[0]).abs() < 1e-3 && (moved[1] - want[1]).abs() < 1e-3);
        // The physics is told where the collision went.
        let moved = tiles.take_moved();
        assert!(moved.iter().any(|(at, m)| *at == (-8, 11) && m.len() >= 6));
        // In a world of the doors' collision only: a ray across door_01's
        // opening, from 5 m inside, meets the door while it is shut and
        // nothing once the pieces are where the scene has them.
        let mut space = sw_core::space::Space::new();
        let (pieces, unread) = sw_core::ground::tile_pieces(&rom, name, -8, 11).unwrap();
        assert!(unread.is_empty(), "{unread:?}");
        let made: Vec<_> = pieces.iter().map(|(key, corners)| (*key, space.add_ground_piece(corners).unwrap())).collect();
        let w = shut;
        let normal = [w[0], w[1], w[2]];
        let middle = [0, 1, 2].map(|k| w[12 + k] + 6.0 * w[4 + k] - 0.15 * w[8 + k]);
        let from = [0, 1, 2].map(|k| middle[k] - 5.0 * normal[k]);
        space.step();
        let hit = |space: &sw_core::space::Space| space.cast_ray_past(from, normal, 10.0, &[]).map(|h| h.distance);
        println!("physics: base tile: ray across the shut door_01 meets at {:?}", hit(&space));
        assert!(hit(&space).is_some_and(|d| (d - 5.0).abs() < 0.2));
        for (key, offset) in tiles.pieces(-8, 11) {
            if let Some((_, piece)) = made.iter().find(|(k, _)| *k == key) {
                let (rotation, translation) = sw_core::tile_scene::rigid(&offset);
                space.place_ground_piece(*piece, rotation, translation);
            }
        }
        space.step();
        println!("physics: base tile: ray across the opened door_01 meets at {:?}", hit(&space));
        assert_eq!(hit(&space), None);
        // Gone away and back: let go with its state, which is taken back.
        let away = [player(2, [-30_000.0, 20.0, 11_000.0])];
        for _ in 0..200 {
            tiles.step(&away, &[]);
        }
        assert!(!tiles.is_active(-8, 11));
        let left = tiles.take_let_go();
        assert!(left.iter().any(|(at, _)| *at == (-8, 11)));
        // Its ground, asked for while it is not active, as it was left.
        assert!(tiles.pieces(-8, 11).iter().any(|(_, m)| m != &sw_core::tile_scene::IDENTITY));
        for _ in 0..200 {
            tiles.step(&bob, &[]);
        }
        let scene = tiles.active(-8, 11).unwrap();
        let door = scene.doors.iter().find(|d| scene.objects[d.object].id == "logic3").unwrap();
        assert_eq!((door.pos_index, door.pos_factor), (1, 1.0));
        assert!(tiles.take_notes().iter().all(|(warn, _)| !warn));
    }
}

#[cfg(test)]
impl Tiles {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        vec![
            ("Tiles.left", self.left.len()),
            ("Tiles.owned", self.owned.len()),
            ("Tiles.watched", self.watched.len()),
            ("Tiles.kept_by", self.kept_by.len()),
            ("Tiles.made", self.made.len()),
            ("Tiles.activated", self.activated.len()),
            ("Tiles.let_go", self.let_go.len()),
            ("Tiles.moved", self.moved.len()),
            ("Tiles.ground_changes", self.ground_changes.len()),
            ("Tiles.trades", self.trades.len()),
        ]
    }
}
