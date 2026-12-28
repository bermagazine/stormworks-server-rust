//! The world the original makes for a seed (v1.15.33): which tile stands
//! where, and what the host puts into a new world from the tiles' files -
//! objects, oil, minerals, volcanos, trees, loot and fishing hotspots.
//! `reference/notes/world_generation.md` has what was read and what a
//! recorded world confirms.
//!
//! * [`layout`] is `sub_1404DAAC0`: fixed tiles about the start island, the
//!   mainland, the volcanic and (DLC) arid lands, the arctic, islands near
//!   given places, the railway (`sub_1404E1B90`) and 256 islands and 512
//!   ice shelves at random. Everything random comes from the seed plus a
//!   number of its own, through the MSVC recurrence, so the order of the
//!   draws is the world.
//! * [`Definition`] is what a tile's file gives its record
//!   (`sub_1404CF020`).
//! * [`oil`], [`loot`] and [`hotspots`] are `sub_1404E13C0`,
//!   `sub_1404E58E0` and `sub_1404EC0F0`.
//!
//! The order of the tiles is the order they are made in; clients are told
//! them in it, objects are numbered and islands added up in it.

use crate::fish::{Hotspot, Lcg, FIRST_CRAB, SPECIES};
use crate::ground::sea_floor::{self, Island};
use crate::hash::HashMap;
use crate::oil::Oil;
use crate::tile_scene::{atof, atoi64, Matrix, IDENTITY};
use crate::xml;

/// The size of a tile, in metres.
const TILE: f64 = 1000.0;
/// The two worlds' middles in tiles, how many tiles they are wide, and
/// their heights (`sub_1404DAAC0`'s grids, 624 bytes each).
const GRIDS: [((i32, i32), i32, f64); 2] = [((0, 0), 256, 0.0), ((200, 0), 96, 80_000.0)];

/// The DLCs a world is made for: more land each (`dword_140B21018`,
/// `word_140B2101C`; the weapons' changes no tile).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Dlc {
    pub arid: bool,
    pub space: bool,
}

/// A tile of the world.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Tile {
    pub x: i32,
    pub y: i32,
    /// Its file: `data/tiles/island12.xml`.
    pub name: String,
}

impl Tile {
    /// The world it is in: 0, or 1 for the moon's.
    pub fn world(&self) -> usize {
        usize::from(self.x >= GRIDS[1].0 .0 - GRIDS[1].1 / 2)
    }

    /// The middle tile of its world and how many tiles wide that is.
    pub fn grid(&self) -> ((i32, i32), i32) {
        let (middle, wide, _) = GRIDS[self.world()];
        (middle, wide)
    }

    /// The place of its middle.
    pub fn origin(&self) -> [f64; 3] {
        [f64::from(self.x) * TILE, GRIDS[self.world()].2, f64::from(self.y) * TILE]
    }
}

/// The tiles of a world.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Layout {
    /// In the order they were made.
    pub tiles: Vec<Tile>,
    at: HashMap<(i32, i32), usize>,
    /// The middle of the arctic, and the tile of the oil rig that can be
    /// bought: the oil is spread around them.
    pub arctic: (i32, i32),
    pub oil_rig: (i32, i32),
}

impl Layout {
    /// The tile at a place of the grid.
    pub fn tile(&self, x: i32, y: i32) -> Option<&Tile> {
        self.at.get(&(x, y)).map(|&i| &self.tiles[i])
    }

    /// Whether the tile a point is on is in the world (`sub_1404D5A20`).
    fn holds(&self, x: f64, z: f64) -> bool {
        let tile = |v: f64| (v * 0.001 + 0.5).floor() as i32;
        self.at.contains_key(&(tile(x), tile(z)))
    }

    /// Places a tile, unless its file is not there (`sub_1404D4340`,
    /// `sub_1404D4430`). It may be off the grid: the host's `sub_1404D6290`
    /// does not look, only a client leaves such a tile out
    /// (`sub_1404D7B10`).
    fn put(&mut self, known: &dyn Fn(&str) -> bool, name: &str, x: i32, y: i32) {
        let name = format!("data/tiles/{name}.xml");
        if !known(&name) {
            return;
        }
        match self.at.get(&(x, y)) {
            Some(&i) => self.tiles[i].name = name,
            None => {
                self.at.insert((x, y), self.tiles.len());
                self.tiles.push(Tile { x, y, name });
            }
        }
    }

    /// Whether there is a tile within `margin` tiles of a place.
    fn near(&self, x: i32, y: i32, margin: i32) -> bool {
        (-margin..=margin).any(|i| (-margin..=margin).any(|j| self.at.contains_key(&(x + i, y + j))))
    }

    /// A tile at random, `min` to about `max` tiles from `centre`, with no
    /// other within `margin` (`sub_1404D47E0`): up to 1000 places are
    /// tried, and (0, 0) is said when none was free.
    fn put_near(&mut self, known: &dyn Fn(&str) -> bool, name: &str, (min, max): (i32, i32), seed: u32, centre: (i32, i32), margin: i32) -> (i32, i32) {
        let mut rng = Lcg(seed);
        for _ in 0..1000 {
            let (mut x, mut y) = (0, 0);
            if max > 0 {
                x = rng.next() as i32 % (max + 2);
                let low = if x < min { min } else { 0 };
                y = low + rng.next() as i32 % (max + 1 - low + 1);
                if rng.next() & 1 == 0 {
                    x = -x;
                }
                if rng.next() & 1 == 0 {
                    y = -y;
                }
            }
            let (x, y) = (x + centre.0, y + centre.1);
            if self.near(x, y, margin) {
                continue;
            }
            self.put(known, name, x, y);
            return (x, y);
        }
        (0, 0)
    }

    /// The tile a new game starts on: the nearest to the middle of the
    /// world with the file the settings name (`sub_1404D6F00` as
    /// `sub_1406E7570` calls it: within 200 tiles, column by column, the
    /// first of the nearest).
    pub fn start(&self, base_island: &str) -> Option<&Tile> {
        let mut best: Option<(&Tile, i64)> = None;
        for tile in self.tiles.iter().filter(|t| t.world() == 0 && t.name == base_island) {
            let d2 = i64::from(tile.x).pow(2) + i64::from(tile.y).pow(2);
            if best.is_none_or(|(b, d)| (d2, tile.x, tile.y) < (d, b.x, b.y)) {
                best = Some((tile, d2));
            }
        }
        best.map(|(t, _)| t)
    }
}

/// `lo..=hi` (`sub_1400D86C0`, `sub_1400D8690`).
fn between(rng: &mut Lcg, lo: i32, hi: i32) -> i32 {
    lo + rng.next() as i32 % (hi - lo + 1)
}

/// `a..b` in `float` (`sub_1400D8650`).
fn between_f32(rng: &mut Lcg, a: f32, b: f32) -> f32 {
    rng.unit() * (b - a) + a
}

/// The order the world's quadtree gives its tiles in (`sub_140729220`):
/// by halves of 256 tiles, 128 .. 1; the lower x first, then the lower y.
fn quadtree_key((x, y): (i32, i32)) -> u32 {
    let (x, y) = ((x + 128) as u32, (y + 128) as u32);
    (0..8).rev().fold(0, |key, bit| key * 4 + (x >> bit & 1) * 2 + (y >> bit & 1))
}

/// The tiles of the world a seed gives (`sub_1404DAAC0`). `known` says
/// whether the game has a tile's file, `kind` a tile's `tile_type`.
pub fn layout(seed: u32, dlc: Dlc, known: &dyn Fn(&str) -> bool, kind: &dyn Fn(&str) -> i32) -> Layout {
    let mut w = Layout::default();
    let seeded = |offset: u32| seed.wrapping_add(offset);

    if dlc.space {
        // The moon: 32 by 32 tiles, nine times over. Its last column and
        // row are off the grid.
        let (cx, cy) = GRIDS[1].0;
        for i in 0..32 {
            for j in 0..32 {
                for dx in [-32, 0, 32] {
                    for dy in [0, 32, 64] {
                        w.put(known, &format!("moon_surface_{i}_{j}"), cx + i - 15 + dx, cy + j - 47 + dy);
                    }
                }
            }
        }
    }

    w.put(known, "island12", 0, 0);
    for (part, x, y) in [
        ("11", -21, -3),
        ("12", -20, -3),
        ("13", -19, -3),
        ("21", -21, -4),
        ("22", -20, -4),
        ("23", -19, -4),
        ("31", -21, -5),
        ("32", -20, -5),
        ("33", -19, -5),
        ("03", -19, -2),
        ("04", -18, -2),
        ("05", -17, -2),
        ("06", -16, -2),
        ("07", -15, -2),
        ("08", -14, -2),
        ("09", -13, -2),
        ("end", -13, -3),
        ("end_1", -12, -3),
        ("end_2", -12, -4),
    ] {
        w.put(known, &format!("island_33_tile_{part}"), x, y);
    }
    let land = |w: &mut Layout, what: &str, (columns, rows): (i32, i32), (x, y): (i32, i32)| {
        for i in 0..columns {
            for j in 0..rows {
                w.put(known, &format!("{what}_{i}_{j}"), i + x, j + y);
            }
        }
    };
    land(&mut w, "mega_island", (21, 11), (-8, -12));
    if dlc.arid {
        land(&mut w, "arid_island", (31, 16), (-24, -40));
    } else {
        w.put(known, "mainland_container_depot", -3, -15);
    }
    land(&mut w, "volcanic", (31, 16), (-28, -25));

    // The arctic, at the same place in every world.
    let mut rng = Lcg(0);
    let dy = between(&mut rng, -5, 5);
    let dx = between(&mut rng, -20, 20);
    let arctic = (-20 + dx, 90 + dy);
    w.arctic = arctic;
    for (part, x, y) in [
        ("tile_11", -1, 1),
        ("tile_12_oilrig", 0, 1),
        ("tile_13", 1, 1),
        ("tile_21", -1, 0),
        ("tile_22", 0, 0),
        ("tile_23", 1, 0),
        ("tile_31", -1, -1),
        ("tile_32", 0, -1),
        ("tile_33", 1, -1),
        ("island_playerbase", -2, 1),
    ] {
        w.put(known, &format!("arctic_{part}"), arctic.0 + x, arctic.1 + y);
    }
    w.put_near(known, "arctic_island_survey", (0, 5), seeded(9067), arctic, 2);
    w.put(known, "island11", 0, -1);
    railway::lay(&mut w, known, seeded(7192), dlc.arid);

    let middle = (0, if dlc.arid { -15 } else { 0 });
    for (name, min, max, offset) in [
        ("island_15", 4, 18, 3911),
        ("test_tile", 2, 18, 8520),
        ("island_13", 1, 18, 9032),
        ("wind_turbine", 3, 18, 7509),
        ("oil_rig", 1, 18, 997),
        ("island_17", 1, 18, 3657),
        ("island_18", 3, 18, 1880),
        ("island_24", 4, 18, 7531),
        ("island_25", 3, 18, 218),
        ("island_26_fishing", 3, 18, 7915),
        ("island_27_airbase", 3, 18, 9626),
        ("island_28_windfarm", 4, 18, 337),
        ("island_29_playerbase_submarine", 4, 18, 591),
        ("island_30_playerbase_boat", 4, 18, 1564),
        ("island_31_playerbase_combo", 4, 18, 6792),
        ("island_32_playerbase_heli", 4, 18, 6333),
        ("oil_rig_playerbase", 4, 18, 3701),
        ("island_34_military", 4, 18, 1830),
        ("island_35_seafort", 4, 18, 5531),
        ("island_36_oil_refinery", 4, 18, 305),
        ("island_38_lighthouse", 4, 18, 6304),
        ("island_39_observatory", 4, 18, 4254),
        ("oil_rig_medium", 4, 18, 5072),
        ("island_43_multiplayer_base", 4, 18, 3236),
        ("island_40_castle_tourism", 4, 18, 2498),
    ] {
        let at = w.put_near(known, name, (min, max), seeded(offset), middle, 0);
        if name == "oil_rig_playerbase" {
            w.oil_rig = at;
        }
    }
    let volcano = w.put_near(known, "island_42_volcano_tile_22", (4, 10), seeded(7362), arctic, 1);
    for (part, x, y) in [(11, -1, 1), (12, 0, 1), (13, 1, 1), (21, -1, 0), (23, 1, 0), (31, -1, -1), (32, 0, -1), (33, 1, -1)] {
        w.put(known, &format!("island_42_volcano_tile_{part}"), volcano.0 + x, volcano.1 + y);
    }
    for (part, offset) in [
        ("island_14", 9913),
        ("island_19", 9095),
        ("island_20", 5505),
        ("island_21", 4270),
        ("island_22", 8606),
        ("island_23", 7521),
        ("island_38", 7430),
        ("cave_system", 714),
        ("shipwreck", 6889),
        ("shipwreck_02", 923),
    ] {
        w.put_near(known, &format!("seabed_{part}"), (4, 8), seeded(offset), middle, 0);
    }

    // Islands all over the sea; in the south those of the arid lands.
    const ISLANDS: [&str; 10] =
        ["island_2", "island_4", "island_14", "island_16", "island_19", "island_20", "island_21", "island_22", "island_23", "wind_turbine"];
    let mut rng = Lcg(seeded(194));
    let mut left = 256;
    while left > 0 {
        let x = between(&mut rng, -63, 64);
        let y = between(&mut rng, -63, 64);
        let island = between(&mut rng, 0, 9);
        let arid = between(&mut rng, 0, 14);
        if w.at.contains_key(&(x, y)) {
            continue;
        }
        if y < -22 && dlc.arid {
            let name = if arid == 0 { "wind_turbine".to_owned() } else { format!("arid_{arid:02}") };
            w.put(known, &name, x, y);
        } else {
            w.put(known, ISLANDS[island as usize], x, y);
        }
        left -= 1;
    }
    // A wind turbine by every tile of type 8.
    let mut places: Vec<(i32, i32)> = w
        .tiles
        .iter()
        .filter(|t| (-63..=64).contains(&t.x) && (-63..=64).contains(&t.y) && kind(&t.name) == 8)
        .map(|t| (t.x, t.y))
        .collect();
    places.sort_by_key(|&p| quadtree_key(p));
    for place in places {
        w.put_near(known, "wind_turbine", (1, 2), seeded(6116), place, 0);
    }
    // The ice about the arctic.
    let mut rng = Lcg(seeded(6923));
    for _ in 0..512 {
        let r = between_f32(&mut rng, 1.0, 6.0);
        let turn = between_f32(&mut rng, 0.0, std::f32::consts::TAU);
        let shelf = rng.next() % 12 + 1;
        let rotated = rng.next() & 3;
        let far = r * r;
        let x = (far * f64::from(turn).cos() as f32 + 0.5).floor() as i32;
        let y = (-far * f64::from(turn).sin() as f32 + 0.5).floor() as i32;
        let (x, y) = (arctic.0 + x, arctic.1 + y);
        if !w.at.contains_key(&(x, y)) {
            w.put(known, &format!("ice_shelf_{shelf:02}_rot_{rotated}"), x, y);
        }
    }
    w
}

/// The railway (`sub_1404E1B90`): seven lines between stations, laid piece
/// by piece towards where they go, back ten pieces wherever none fits;
/// begun anew, up to 127 times, until all seven are laid.
mod railway {
    use super::{quadtree_key, Layout};
    use crate::fish::Lcg;
    use crate::hash::HashMap;

    type At = (i32, i32);

    /// The eight ways a track leaves its tile: bit `i` of a piece's ways.
    const WAYS: [At; 8] = [(0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1)];

    /// A kind of track tile.
    #[derive(Debug, Clone, PartialEq)]
    struct Piece {
        name: String,
        /// How often it is taken.
        weight: i32,
        ways: u8,
        /// Whether another line may join it.
        joins: bool,
        /// Whether it may lie in the arctic (y above 70).
        arctic: bool,
        /// Whether the tile is the railway's to place: the others are of
        /// the land, and only where a line ends.
        laid: bool,
    }

    /// The kinds, in the original's order: which piece is taken goes by it.
    fn pieces() -> Vec<Piece> {
        let mut out = Vec::new();
        let mut add = |name: String, weight: i32, ways: u8, joins: bool, arctic: bool, laid: bool| {
            out.push(Piece { name, weight, ways, joins, arctic, laid });
        };
        for (way, ways) in [("straight", 17), ("straight_horizontal", 68), ("diagonal_right", 34), ("diagonal_left", 136)] {
            add(format!("track_{way}"), 6, ways, true, true, true);
            add(format!("track_bridge_{way}"), 2, ways, true, true, true);
        }
        for (name, weight, turns, arctic) in [
            ("curve_left_diagonal", 8, [144, 66, 9, 36], true),
            ("curve_right_diagonal", 8, [18, 72, 33, 132], true),
            ("curve_right_diagonal_variant", 1, [18, 72, 33, 132], false),
            ("diagonal_left_fork_straight", 8, [137, 38, 152, 98], true),
            ("diagonal_right_fork_straight", 8, [35, 140, 50, 200], true),
            ("diagonal_variant", 1, [136, 34, 136, 34], false),
            ("straight_fork_left", 1, [145, 70, 25, 100], true),
            ("straight_fork_right", 1, [19, 76, 49, 196], true),
            ("straight_variant", 1, [17, 68, 17, 68], false),
        ] {
            for (turn, ways) in turns.into_iter().enumerate() {
                add(format!("track_{name}_rot_{turn}"), weight, ways, true, arctic, true);
            }
        }
        for (name, ways, arctic, laid) in [
            ("arctic_tile_32", 16, true, false),
            ("island_33_tile_04", 1, false, false),
            ("island_41_underwater_mining", 32, true, true),
            ("island_37_container_depot", 8, true, true),
            ("arctic_island_oil_refinery", 32, true, true),
            ("arctic_island_shipbreaking", 17, true, true),
            ("mega_island_0_4", 64, false, false),
            ("mega_island_8_0", 16, false, false),
            ("arid_island_21_15", 1, false, false),
            ("island_33_tile_end_2", 16, false, false),
            ("mainland_container_depot", 2, false, false),
        ] {
            add(name.to_owned(), 0, ways, false, arctic, laid);
        }
        for (way, ways) in [("straight", 17), ("straight_horizontal", 68), ("diagonal_right", 34), ("diagonal_left", 136)] {
            add(format!("track_bridge_{way}"), 4, ways, true, true, true);
        }
        out
    }

    /// The way nearest a direction (`sub_1404D4080`): the first of the
    /// largest dot products, in `float`; the third for no direction.
    fn towards((x, y): At) -> usize {
        let unit = |x: f32, y: f32| {
            let length = (y * y + x * x).sqrt();
            if length <= 0.0 {
                (1.0, 0.0)
            } else {
                (x / length, y / length)
            }
        };
        let to = unit(x as f32, y as f32);
        let (mut best, mut way) = (-1.0f32, 0);
        for (i, &(x, y)) in WAYS.iter().enumerate() {
            let u = unit(x as f32, y as f32);
            let dot = u.1 * to.1 + u.0 * to.0;
            if dot > best {
                (best, way) = (dot, i);
            }
        }
        way
    }

    struct Laying<'a> {
        world: &'a Layout,
        pieces: &'a [Piece],
        rng: Lcg,
        /// This try's pieces.
        laid: HashMap<At, usize>,
    }

    impl Laying<'_> {
        /// A place for a station near `centre`, two tiles clear of all
        /// others (`sub_1404D4C50`); (0, 0) when none was found.
        fn station(&mut self, centre: At, max: i32) -> At {
            for _ in 0..1000 {
                let mut x = self.rng.next() as i32 % (max + 2);
                let mut y = self.rng.next() as i32 % (max + 2);
                if self.rng.next() & 1 == 0 {
                    x = -x;
                }
                if self.rng.next() & 1 == 0 {
                    y = -y;
                }
                let (x, y) = (x + centre.0, y + centre.1);
                if !self.world.near(x, y, 2) && !(-2..=2).any(|i| (-2..=2).any(|j| self.laid.contains_key(&(x + i, y + j)))) {
                    return (x, y);
                }
            }
            (0, 0)
        }

        /// A piece with `count` ways for `at`: those of `want`, and others
        /// only within one of the way to go.
        fn pick(&mut self, want: u8, count: u32, to_go: At, at: At) -> Option<usize> {
            let way = towards(to_go);
            let near = 1u8 << ((way + 7) % 8) | 1 << way | 1 << ((way + 1) % 8);
            let fits: Vec<usize> = (0..self.pieces.len())
                .filter(|&i| {
                    let p = &self.pieces[i];
                    p.ways & want == want && p.ways.count_ones() == count && (p.ways ^ want) & !near == 0 && (at.1 <= 70 || p.arctic)
                })
                .collect();
            let total: i32 = fits.iter().map(|&i| self.pieces[i].weight).sum();
            if total == 0 {
                return None;
            }
            let mut k = self.rng.next() as i32 % (total + 1);
            for i in fits {
                if k <= self.pieces[i].weight {
                    return Some(i);
                }
                k -= self.pieces[i].weight;
            }
            None
        }

        /// A line from the station `from`, leaving it by `way`, to `target`.
        fn line(&mut self, way: usize, from: At, target: At) -> bool {
            let (mut way, mut at) = (way, from);
            // Each piece laid, and where the line was before it.
            let mut trail: Vec<(At, usize, At)> = Vec::new();
            for _ in 0..2048 {
                let next = (at.0 + WAYS[way].0, at.1 + WAYS[way].1);
                let back_way = (way + 4) % 8;
                let to_go = (target.0 - at.0, target.1 - at.1);
                let mut stuck = next.1 < target.1;
                if !stuck && way % 2 == 1 {
                    // A diagonal may not cross another.
                    for (side, crossing) in [((way + 7) % 8, (way + 2) % 8), ((way + 1) % 8, (way + 6) % 8)] {
                        let beside = (at.0 + WAYS[side].0, at.1 + WAYS[side].1);
                        if self.laid.get(&beside).is_some_and(|&p| self.pieces[p].ways >> crossing & 1 == 1) {
                            stuck = true;
                        }
                    }
                }
                if !stuck {
                    if let Some(&there) = self.laid.get(&next) {
                        let (ways, joins) = (self.pieces[there].ways, self.pieces[there].joins);
                        if ways >> back_way & 1 == 1 && next == target {
                            return true;
                        }
                        if joins {
                            if let Some(fork) = self.pick(ways | 1 << back_way, 3, to_go, next) {
                                self.laid.insert(next, fork);
                                return true;
                            }
                        }
                        stuck = true;
                    } else if self.world.at.contains_key(&next) {
                        stuck = true;
                    } else if let Some(piece) = self.pick(1 << back_way, 2, to_go, next) {
                        self.laid.insert(next, piece);
                        trail.push((next, way, at));
                        at = next;
                        way = (0..8).find(|&i| i != back_way && self.pieces[piece].ways >> i & 1 == 1).unwrap_or(way);
                    } else {
                        stuck = true;
                    }
                }
                if stuck {
                    for _ in 0..10 {
                        let Some((piece, was, from)) = trail.pop() else { break };
                        self.laid.remove(&piece);
                        (way, at) = (was, from);
                    }
                }
            }
            false
        }
    }

    /// Lays the railway, and says in how many tries.
    pub(super) fn lay(world: &mut Layout, known: &dyn Fn(&str) -> bool, seed: u32, arid: bool) -> usize {
        let pieces = pieces();
        let named = |name: &str| pieces.iter().position(|p| p.name == name).expect("a piece of the table");
        let arctic = world.arctic;
        let harbour = (arctic.0, arctic.1 - 1);
        let mainland = (-3, if arid { -25 } else { -15 });
        let mut laying = Laying { world, pieces: &pieces, rng: Lcg(seed), laid: HashMap::default() };
        // 127 tries: they are counted from 1 (0x1404E269E) while under 128
        // (0x1404E5623).
        let mut tries = 0;
        for _ in 1..128 {
            tries += 1;
            laying.laid.clear();
            for (at, name) in [
                (harbour, "arctic_tile_32"),
                ((-18, -2), "island_33_tile_04"),
                ((-8, -9), "mega_island_0_4"),
                ((0, -12), "mega_island_8_0"),
                ((-12, -4), "island_33_tile_end_2"),
                (mainland, if arid { "arid_island_21_15" } else { "mainland_container_depot" }),
            ] {
                laying.laid.insert(at, named(name));
            }
            let mut stations = [(0, 0); 4];
            for (station, (centre, max, name)) in stations.iter_mut().zip([
                ((arctic.0, arctic.1 - 5), 4, "arctic_island_shipbreaking"),
                (arctic, 5, "island_41_underwater_mining"),
                (arctic, 5, "island_37_container_depot"),
                (arctic, 5, "arctic_island_oil_refinery"),
            ]) {
                *station = laying.station(centre, max);
                laying.laid.insert(*station, named(name));
            }
            let [shipbreaking, mine, depot, refinery] = stations;
            // Every line is tried, also after one that failed.
            let mut all = true;
            for (way, from, to) in [
                (4, shipbreaking, (-18, -2)),
                (4, harbour, shipbreaking),
                (5, mine, shipbreaking),
                (3, depot, shipbreaking),
                (5, refinery, shipbreaking),
                (4, (0, -12), mainland),
                (4, (-12, -4), (-8, -9)),
            ] {
                all &= laying.line(way, from, to);
            }
            if all {
                break;
            }
        }
        // As laid at the last try, whether it was all of it or not.
        let mut laid: Vec<(At, usize)> = laying.laid.into_iter().filter(|&(_, p)| pieces[p].laid).collect();
        laid.sort_by_key(|&(at, _)| quadtree_key(at));
        for ((x, y), piece) in laid {
            world.put(known, &pieces[piece].name, x, y);
        }
        tries
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn a_way_is_the_nearest_of_eight() {
            assert_eq!(towards((0, 5)), 0);
            assert_eq!(towards((3, 3)), 1);
            assert_eq!(towards((-7, -1)), 6);
            assert_eq!(towards((0, 0)), 2, "no direction counts as +x");
        }

        #[test]
        fn a_line_that_cannot_be_laid_is_tried_127_times() {
            let known = |_: &str| true;
            let empty = Layout { arctic: (-20, 90), ..Layout::default() };
            let mut world = empty.clone();
            // The mainland's port, shut in on all sides.
            for (x, y) in (-1..=1).flat_map(|x| (-13..=-11).map(move |y| (x, y))) {
                world.put(&known, "mega_island_8_0", x, y);
            }
            let before = world.tiles.len();
            assert_eq!(lay(&mut world, &known, 5, false), 127);
            assert!(world.tiles.len() > before, "the last try is laid as far as it went");
            assert!(lay(&mut empty.clone(), &known, 5, false) < 127);
        }

        /// Every way of a piece meets one of the pieces the table has for
        /// going on from it.
        #[test]
        fn every_way_out_can_be_gone_on_from() {
            let pieces = pieces();
            for way in 0..8u8 {
                let back = 1u8 << ((way + 4) % 8);
                assert!(pieces.iter().any(|p| p.weight > 0 && p.ways.count_ones() == 2 && p.ways & back != 0), "nothing goes on from way {way}");
            }
            assert_eq!(pieces.len(), 59);
        }
    }
}

/// The components a new game has unlocked: those the tech tree
/// (`sub_1403C73E0`) hangs on its root and not on a piece of research, and
/// those it does not know, which `sub_1403D55D0` hangs there too;
/// `sub_1403D6050` unlocks what is on the root. Sorted. Only the game's own:
/// a component of a mod is not among them, though the original would unlock
/// it.
const UNLOCKED: [&str; 183] = [
    "01_block", "01_block_weight", "02_wedge", "03_pyramid", "04_invpyramid", "05_wedge_2", "06_pyramid_2", "07_invpyramid_2", "08_wedge_4",
    "09_pyramid_4", "10_invpyramid_4", "11_pyramid_2x2", "12_pyramid_2x4", "13_pyramid_4x4", "14_invpyramid_2x2", "15_invpyramid_2x4",
    "16_invpyramid_4x4", "barometer", "battery_small", "buoyancy_float_block", "buoyancy_float_pyramid", "buoyancy_float_wedge", "button_push",
    "button_throttle_lever", "button_toggle", "catalytic_converter", "connector_electric", "connector_hardpoint_a", "connector_hardpoint_b",
    "connector_hardpoint_b_round", "connector_small", "connector_torque", "connector_water", "dial", "digital_display", "electric_curcuit_breaker",
    "engine", "flag_large", "flag_medium", "flag_small", "fluid_exhaust", "fluid_port_end", "fluid_radiator", "fluid_tank_compressed_gas_1_3",
    "fluid_tank_compressed_gas_1_7", "fluid_tank_compressed_gas_3_7", "fluid_tank_compressed_gas_5_9", "fluid_tank_medium", "fluid_tank_small",
    "fluid_valve_on_off_manual", "friction_block", "gas_measure", "gate_bool_and", "gate_bool_constant", "gate_bool_not", "gate_bool_or",
    "gate_float_constant", "generator_small", "handle", "indicator", "inventory_equipment_binoculars", "inventory_equipment_cable",
    "inventory_equipment_compass", "inventory_equipment_defibrillator", "inventory_equipment_dog_whistle", "inventory_equipment_fire_extinguisher",
    "inventory_equipment_first_aid", "inventory_equipment_fishing_rod", "inventory_equipment_flare", "inventory_equipment_flaregun",
    "inventory_equipment_flaregun_ammo", "inventory_equipment_flashlight", "inventory_equipment_glowstick", "inventory_equipment_hose",
    "inventory_equipment_night_vision_binoculars", "inventory_equipment_oxygen_mask", "inventory_equipment_radio",
    "inventory_equipment_radio_signal_locator", "inventory_equipment_remote_control", "inventory_equipment_rope", "inventory_equipment_strobe_light",
    "inventory_equipment_strobe_light_infrared", "inventory_equipment_transponder", "inventory_equipment_underwater_welding_torch",
    "inventory_equipment_welding_torch", "inventory_medium", "inventory_outfit", "inventory_small", "ladder_small", "map_icon",
    "modular_engine_gearbox_1x1", "motor_small", "multibody_turret_small_a", "physics_flooder", "propeller", "radar_advanced_missile_laser",
    "relief_valve_gas", "relief_valve_liquid", "rope_hook", "rope_hook_composite", "rope_hook_fluid", "rudder", "rudder_surface", "rx_directional",
    "rx_directional_large", "searchlight", "seat", "seat_bed", "seat_compact", "seat_handle", "seat_hotas", "seat_padded", "seat_passenger",
    "seat_racing", "seat_saddle", "seat_saddle_passenger", "small_light", "torque_clutch", "torque_crank", "torque_meter", "trans_angle",
    "trans_block_angle", "trans_block_corner", "trans_block_cross", "trans_block_cross_corner", "trans_block_omni", "trans_block_straight",
    "trans_block_t", "trans_block_t_corner", "trans_corner", "trans_cross", "trans_cross_corner", "trans_omni", "trans_straight", "trans_t",
    "trans_t_corner", "water_inlet", "water_pump_manual", "wheel_advanced_3", "wheel_coaster", "winch_pulley_cable", "winch_pulley_cable_corner",
    "winch_pulley_hose", "winch_pulley_hose_corner", "window_1x1", "window_1x1_inv_pyramid", "window_1x1_pyramid", "window_1x1_wedge", "window_2x1",
    "window_2x2", "window_2x2_inv_pyramid", "window_2x2_pyramid", "window_3x2", "window_angle_l_2x3x3", "window_angle_m_1x2x2",
    "window_angle_m_2x2x2", "window_angle_m_3x2x2", "window_angle_s_1x2", "window_angle_xl_1x4x4", "window_angle_xl_2x4x4", "window_angle_xl_3x4x4",
    "window_corner", "window_corner_2", "window_corner_full_1x1", "window_corner_full_large", "window_corner_full_medium",
    "window_corner_full_small", "window_corner_small", "window_diamond_l_1x3x4", "window_diamond_l_2x3x4", "window_diamond_l_3x3x4",
    "window_diamond_m_1x2x3", "window_diamond_m_2x2x3", "window_diamond_m_3x2x3", "window_diamond_s_1x1", "window_diamond_xl_1x4x5",
    "window_diamond_xl_2x4x5", "window_diamond_xl_3x4x5", "window_large", "window_large_angle", "window_narrow", "window_narrow_angle",
    "window_small_angle",
];

/// Whether a new game has a component of the game unlocked.
pub fn unlocked_at_start(name: &str) -> bool {
    UNLOCKED.binary_search(&name).is_ok()
}

/// What a tile's file says that its record and the world are made from
/// (`sub_1404C7A90`, `sub_1404CF020`). Objects of a season are not left
/// out here: the original takes them in (a recorded map has such a label).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Definition {
    pub is_island: bool,
    pub is_purchasable: bool,
    pub sea_floor: f32,
    pub kind: i32,
    pub cost: u32,
    /// Where a player who starts here appears (`marker_type` 5).
    pub spawns: Vec<[f64; 3]>,
    /// The map's labels (`marker_type` 13): place, text, icon.
    pub labels: Vec<([f64; 3], String, u32)>,
    /// Where loot may lie (`marker_type` 9), and its `loot_type`.
    pub loot: Vec<([f64; 3], u32)>,
    /// The objects that lie about (`<dynamic_markers>`): type, place.
    pub objects: Vec<(u32, Matrix)>,
    pub volcanos: Vec<Volcano>,
    /// The mineral deposits: `ore_type`, place.
    pub rocks: Vec<(i32, Matrix)>,
    /// The vehicles that belong to the tile (`<edit_areas>` that are
    /// `is_static` and have a `default_vehicle`).
    pub vehicles: Vec<StaticVehicle>,
}

/// A volcano of a tile (`<volcano_markers>`).
#[derive(Debug, Clone, PartialEq)]
pub struct Volcano {
    pub at: [f64; 3],
    pub radius: f32,
    pub heightmap: String,
    pub heightmap_size: [f32; 3],
    pub eruption_radius: f32,
}

/// A vehicle the game puts on a tile when it loads it (`sub_1404D0840`).
#[derive(Debug, Clone, PartialEq)]
pub struct StaticVehicle {
    /// Its file: `data/debris/<name>.xml`.
    pub name: String,
    pub at: Matrix,
    /// `is_invisible_vehicle`: not drawn.
    pub invisible: bool,
    pub seasonal_flags: Option<String>,
}

/// The inside of the first `<name>` of a text from `from` on.
fn section<'a>(text: &'a str, name: &str) -> &'a str {
    let Some(start) = text.find(&format!("<{name}>")) else { return "" };
    let inside = &text[start + name.len() + 2..];
    &inside[..inside.find(&format!("</{name}>")).unwrap_or(0)]
}

/// The elements of a section, each its own tag and those inside it.
fn elements(section: &str) -> Result<Vec<Vec<xml::Tag<'_>>>, String> {
    let mut out: Vec<Vec<xml::Tag>> = Vec::new();
    let mut depth = 0;
    for tag in xml::tags(section)? {
        let (opens, closes) = (tag.opens, tag.closes);
        if opens {
            if depth == 0 {
                out.push(Vec::new());
            }
            out.last_mut().ok_or("an element ends that did not begin")?.push(tag);
            depth += 1;
        }
        if closes {
            depth -= 1;
        }
    }
    Ok(out)
}

fn whole(tag: &xml::Tag, name: &str, default: i64) -> i64 {
    tag.get(name).map_or(default, atoi64)
}

fn single(tag: &xml::Tag, name: &str, default: f32) -> f32 {
    tag.get(name).map_or(default, |v| atof(v) as f32)
}

fn transform(element: &[xml::Tag]) -> Matrix {
    let mut m = IDENTITY;
    if let Some(t) = element.iter().find(|t| t.name == "transform") {
        for (name, value) in &t.attributes {
            if let [row @ b'0'..=b'3', column @ b'0'..=b'3'] = name.as_bytes() {
                m[usize::from(4 * (row - b'0') + column - b'0')] = atof(value);
            }
        }
    }
    m
}

fn sizes(element: &[xml::Tag], name: &str) -> [f32; 3] {
    element.iter().find(|t| t.name == name).map_or([0.0; 3], |t| ["x", "y", "z"].map(|k| single(t, k, 0.0)))
}

/// The depth of the sea floor at a tile that says none.
const SEA_FLOOR: f32 = -6.0;

/// The tag a definition's file begins with.
fn root(text: &str) -> Result<xml::Tag<'_>, String> {
    let from = text.find("<definition").ok_or("it has no <definition>")?;
    let end = from + text[from..].find('>').ok_or("its <definition> does not end")? + 1;
    xml::tags(&text[from..end])?.into_iter().next().ok_or_else(|| "it has no <definition>".to_owned())
}

/// The `flags` of a component's definition.
pub fn root_flags(text: &str) -> i64 {
    root(text).map_or(0, |tag| whole(&tag, "flags", 0))
}

impl Definition {
    /// What a tile's file that does not read gives (`sub_1404D26A0` goes on
    /// whatever `sub_1400F2CA0` says): a tile with nothing on it.
    pub fn empty() -> Definition {
        Definition { sea_floor: SEA_FLOOR, ..Definition::default() }
    }

    /// A tile's `tile_type`, from the start of its file.
    pub fn read_kind(text: &str) -> i32 {
        root(text).map_or(0, |tag| whole(&tag, "tile_type", 0) as i32)
    }

    /// Reads a tile's file. Only the parts named here are looked into: the
    /// files are large.
    pub fn read(text: &str) -> Result<Definition, String> {
        let root = &root(text)?;
        let mut d = Definition {
            is_island: root.get("is_island") == Some("true"),
            is_purchasable: root.get("is_purchasable") == Some("true"),
            sea_floor: single(root, "sea_floor_height", SEA_FLOOR),
            kind: whole(root, "tile_type", 0) as i32,
            cost: whole(root, "purchase_cost", 0) as u32,
            ..Definition::default()
        };
        let place = |m: &Matrix| [m[12], m[13], m[14]];
        for element in elements(section(text, "edit_areas"))? {
            let area = &element[0];
            let name = area.get("default_vehicle").unwrap_or("");
            if area.get("is_static") == Some("true") && !name.is_empty() {
                d.vehicles.push(StaticVehicle {
                    name: name.to_owned(),
                    at: transform(&element),
                    invisible: area.get("is_invisible_vehicle") == Some("true"),
                    seasonal_flags: area.get("seasonal_flags").map(str::to_owned),
                });
            }
        }
        for element in elements(section(text, "tile_markers"))? {
            let (marker, m) = (&element[0], transform(&element));
            match whole(marker, "marker_type", 0) {
                5 => d.spawns.push(place(&m)),
                9 => d.loot.push((place(&m), whole(marker, "loot_type", 0) as u32)),
                13 => d.labels.push((place(&m), marker.get("string_data").unwrap_or("").to_owned(), whole(marker, "icon", 0) as u32)),
                _ => {}
            }
        }
        for element in elements(section(text, "dynamic_markers"))? {
            let kind = whole(&element[0], "item_type", 0) as u32;
            d.objects.push((kind, transform(&element)));
        }
        for element in elements(section(text, "volcano_markers"))? {
            let v = &element[0];
            d.volcanos.push(Volcano {
                at: place(&transform(&element)),
                radius: single(v, "radius", 0.0),
                heightmap: v.get("heightmap_filename").unwrap_or("").to_owned(),
                heightmap_size: sizes(&element, "heightmap_size"),
                eruption_radius: single(v, "eruption_radius", 0.0),
            });
        }
        for element in elements(section(text, "mineral_rocks"))? {
            d.rocks.push((whole(&element[0], "ore_type", 0) as i32, transform(&element)));
        }
        Ok(d)
    }
}

/// An object's transform in the world: its own on a tile (`sub_1400DD9F0`
/// with the tile's, which is not turned). Zeros lose their sign, as they do
/// in the original's sums.
pub fn on_tile(tile: &Tile, own: &Matrix) -> Matrix {
    let mut m = own.map(|v| v + 0.0);
    for (v, o) in m[12..15].iter_mut().zip(tile.origin()) {
        *v += o;
    }
    m
}

/// The first world's islands, which shape its sea floor, in the order of
/// its tiles. Each world has a list of its own (`sub_1404D4430`); clients
/// are told the first's (`sub_1406EC5A0`), and nothing asks for the moon's,
/// where every tile is an island.
pub fn islands<'a>(layout: &Layout, definition: &impl Fn(&str) -> Option<&'a Definition>) -> Vec<Island> {
    layout
        .tiles
        .iter()
        .filter(|t| t.world() == 0)
        .filter_map(|t| definition(&t.name).filter(|d| d.is_island).map(|d| (t.x, t.y, d.sea_floor)))
        .collect()
}

/// The world's oil (`sub_1404E13C0`): a deposit under the oil rig that can
/// be bought, four fixed ones in the arid lands, and up to 100 about the
/// middle of the world and the arctic, where no tile is.
pub fn oil(seed: u32, layout: &Layout, islands: &[Island], arid: bool) -> Oil {
    let mut oil = Oil::default();
    let radius = |amount: f32| (amount / 400.0).clamp(100.0, 300.0);
    let depth = |rng: &mut Lcg| rng.unit() * 25.0 + 25.0;

    let mut rng = Lcg(seed.wrapping_add(1911));
    let amount = rng.unit() * 20_000.0 + 40_000.0;
    let r = radius(amount);
    let (x, z) = (f64::from(layout.oil_rig.0) * TILE, f64::from(layout.oil_rig.1) * TILE);
    let mut y = -r - depth(&mut rng);
    if layout.tile(layout.oil_rig.0, layout.oil_rig.1).is_some() {
        y = sea_floor::height_at(islands, x, z) - r - depth(&mut rng);
    }
    oil.add([x, f64::from(y), z], amount, r);

    if arid {
        let mut rng = Lcg(seed.wrapping_add(5475));
        for (x, z) in [(-20_588.0, -27_988.0), (-15_629.0, -29_001.0), (-1_291.0, -26_363.0), (-172.0, -36_084.0)] {
            let amount = rng.unit() * 20_000.0 + 40_000.0;
            let r = radius(amount);
            oil.add([x, f64::from(-r - depth(&mut rng)), z], amount, r);
        }
    }

    let mut rng = Lcg(seed.wrapping_add(2143));
    for _ in 0..100 {
        let mut centre = (0.0, 0.0);
        if rng.next() & 1 == 1 {
            centre = (f64::from(layout.arctic.0) * TILE, f64::from(layout.arctic.1) * TILE);
        }
        if arid && rng.next() % 3 == 1 {
            centre = (0.0, -25_000.0);
        }
        let x = centre.0 + f64::from(rng.unit() * 40_000.0 - 20_000.0);
        let z = centre.1 + f64::from(rng.unit() * 40_000.0 - 20_000.0);
        let amount = rng.unit() * 60_000.0 + 80_000.0;
        let r = radius(amount);
        if !layout.holds(x, z) {
            let y = sea_floor::height_at(islands, x, z) - r - depth(&mut rng);
            oil.add([x, f64::from(y), z], amount, r);
        }
    }
    oil
}

/// The loot of the world (`sub_1404E58E0`), its places and `loot_type`s:
/// up to two of each tile's markers, and one in ten squares of open sea.
pub fn loot<'a>(seed: u32, layout: &Layout, definition: &impl Fn(&str) -> Option<&'a Definition>) -> Vec<([f64; 3], u32)> {
    let mut out = Vec::new();
    let mut rng = Lcg(seed);
    for x in -64..=64 {
        for y in -64..=64 {
            let Some(tile) = layout.tile(x, y) else {
                if rng.unit() <= 0.1 {
                    let mut off = || {
                        let u = rng.unit();
                        f64::from(((u + u) - 1.0) * 450.0)
                    };
                    let dz = off();
                    let dx = off();
                    out.push(([f64::from(x) * TILE + dx, 0.0, dz + f64::from(y) * TILE], rng.next() & 1));
                }
                continue;
            };
            // Each tile's draws begin anew.
            rng = Lcg(seed.wrapping_add(8315));
            let mut places: Vec<([f64; 3], u32)> = definition(&tile.name).map_or_else(Vec::new, |d| d.loot.clone());
            if places.is_empty() {
                continue;
            }
            for _ in 0..(rng.next() as usize % (places.len() + 1)).min(2) {
                if places.is_empty() {
                    break;
                }
                let (at, kind) = places.remove(rng.next() as usize % places.len());
                let o = tile.origin();
                out.push((std::array::from_fn(|k| at[k] + o[k]), kind));
            }
        }
    }
    out
}

/// The fishing hotspots of a new world (`sub_1404EC0F0`): for each kind of
/// fish as many as its entry says (`+56`), each at the first of five random
/// places of its waters that is off the tiles and not in the ground.
pub fn hotspots(seed: u32, layout: &Layout, islands: &[Island]) -> Vec<Hotspot> {
    let mut out = Vec::new();
    let mut rng = Lcg(seed);
    for (kind, fish) in SPECIES.iter().enumerate().take(FIRST_CRAB as usize) {
        let [north, deep] = fish.band;
        let shallow = deep - 0.2;
        let from = (north - 0.25) * 100_000.0;
        let depths = (deep + 0.2) - shallow;
        let reach = (north + 0.25) * 100_000.0 - from;
        for _ in 0..fish.d56 {
            for _ in 0..5 {
                let mut x = f64::from(rng.unit() * 50_000.0 - 25_000.0);
                let mut z = f64::from(rng.unit() * reach + from).clamp(0.0, 100_000.0);
                if z <= 50_000.0 {
                    z = z - 25_000.0 - 8_000.0;
                } else {
                    x += -30_000.0;
                    z = z - 75_000.0 + 90_000.0;
                }
                let y = f64::from((rng.unit() * depths + shallow) * -300.0).clamp(-300.0, 0.0);
                if !layout.holds(x, z) && y >= f64::from(sea_floor::height_at(islands, x, z) - 10.0) {
                    out.push(Hotspot { at: [x, y, z], weight: 4.0, radius: 2000.0, depth: 60.0, kind: kind as u32 });
                    break;
                }
            }
        }
    }
    out
}

/// How many trees of a tile stand in each 500 m cell of the world, cells in
/// the order they are first met, added to those of the tiles before
/// (`sub_1404BB880`). `text` is the tile's `<name>_instances.xml`
/// (`<Trees><T><p x y z w/>..`); every `<p>` in it is a tree.
pub fn count_trees(tile: &Tile, trees: &[(f32, f32)], cells: &mut Vec<((i32, i32), u32)>, at: &mut HashMap<(i32, i32), usize>) {
    let origin = ((tile.x * 1000) as f32, (tile.y * 1000) as f32);
    let cell = |origin: f32, v: f32| (((f64::from(origin) + f64::from(v)) * 0.002 + 0.5).floor() + 0.5).floor() as i32;
    for &(x, z) in trees {
        let key = (cell(origin.0, x), cell(origin.1, z));
        let i = *at.entry(key).or_insert_with(|| {
            cells.push((key, 0));
            cells.len() - 1
        });
        cells[i].1 += 1;
    }
}

/// The trees of a tile's `<name>_instances.xml`: x and z of each.
pub fn read_trees(text: &str) -> Vec<(f32, f32)> {
    let mut out = Vec::new();
    for piece in text.split("<p ").skip(1) {
        let tag = &piece[..piece.find('>').unwrap_or(0)];
        let value = |name: &str| {
            let quoted = tag.split_once(name).map_or("", |(_, rest)| rest);
            atof(quoted.split('"').next().unwrap_or("")) as f32
        };
        out.push((value("x=\""), value("z=\"")));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A world of a game that has every file, none of them of type 8.
    fn world(seed: u32, dlc: Dlc) -> Layout {
        layout(seed, dlc, &|_| true, &|_| 0)
    }

    fn file(name: &str) -> String {
        format!("data/tiles/{name}.xml")
    }

    #[test]
    fn a_seed_gives_its_world_and_another_another() {
        let a = world(5, Dlc::default());
        assert_eq!(a, world(5, Dlc::default()));
        assert_ne!(a, world(6, Dlc::default()));
        assert_eq!(a.tiles[0], Tile { x: 0, y: 0, name: file("island12") }, "the start island is made first, in the middle");
        let mut places: Vec<_> = a.tiles.iter().map(|t| (t.x, t.y)).collect();
        places.sort_unstable();
        places.dedup();
        assert_eq!(places.len(), a.tiles.len(), "one tile to a place");
        assert!(a.tiles.iter().enumerate().all(|(i, t)| a.at[&(t.x, t.y)] == i));
        let count = |name: &str| a.tiles.iter().filter(|t| t.name == file(name)).count();
        for (name, n) in [("arctic_tile_22", 1), ("island_33_tile_33", 1), ("mega_island_20_10", 1), ("island_42_volcano_tile_22", 1), ("arid_island_0_0", 0)] {
            assert_eq!(count(name), n, "{name}");
        }
        assert!(a.tiles.iter().any(|t| t.name.contains("track_")), "there is a railway");
        assert!(a.tiles.iter().all(|t| t.world() == 0), "no moon without its DLC");
    }

    #[test]
    fn a_dlc_adds_its_land() {
        let arid = world(5, Dlc { arid: true, space: false });
        assert_eq!(arid.tile(-24, -40).map(|t| t.name.clone()), Some(file("arid_island_0_0")));
        let space = world(5, Dlc { arid: false, space: true });
        let moon: Vec<&Tile> = space.tiles.iter().filter(|t| t.world() == 1).collect();
        assert_eq!(moon.len(), 96 * 96, "the last column and row are off its grid, and made all the same");
        assert!(space.tile(248, 48).is_some() && space.tile(152, 0).is_none());
        // Every tile of the moon is an island, and none of the sea's.
        let island = Definition { is_island: true, ..Definition::default() };
        let islands = islands(&space, &|_| Some(&island));
        assert_eq!(islands.len(), space.tiles.len() - moon.len());
        assert!(islands.iter().all(|&(x, ..)| x < 128));
        assert_eq!(space.tile(200, 0).expect("the middle").origin(), [200_000.0, 80_000.0, 0.0]);
        // The first world is the same as without it.
        let without = world(5, Dlc::default());
        assert!(space.tiles.iter().filter(|t| t.world() == 0).eq(&without.tiles));
    }

    #[test]
    fn a_tile_the_game_does_not_have_is_left_out() {
        let w = layout(5, Dlc::default(), &|name| !name.contains("mega_island"), &|_| 0);
        assert!(w.tiles.iter().all(|t| !t.name.contains("mega_island")));
        assert!(w.tile(0, 0).is_some());
    }

    #[test]
    fn the_start_is_the_nearest_tile_of_the_name() {
        let mut w = Layout::default();
        let known = |_: &str| true;
        for (name, x, y) in [("a", 5, 5), ("b", 3, 0), ("b", 0, 3), ("b", 0, -3), ("b", 9, 9)] {
            w.put(&known, name, x, y);
        }
        assert_eq!(w.start(&file("b")).map(|t| (t.x, t.y)), Some((0, -3)), "the lowest x, then y, of the nearest");
        assert_eq!(w.start(&file("a")).map(|t| (t.x, t.y)), Some((5, 5)));
        assert_eq!(w.start(&file("c")), None);
    }

    #[test]
    fn a_place_near_another_keeps_its_distances() {
        let known = |_: &str| true;
        for seed in 0..200 {
            let mut w = Layout::default();
            w.put(&known, "middle", 10, 20);
            let (x, y) = w.put_near(&known, "island", (4, 18), seed, (10, 20), 2);
            let (dx, dy) = ((x - 10).abs(), (y - 20).abs());
            assert!(dx.max(dy) >= 4 && dx <= 19 && dy <= 19, "{dx}, {dy}");
            assert_eq!(w.tiles.len(), 2);
        }
        // No room: a thousand tries, and nothing placed.
        let mut w = Layout::default();
        w.put(&known, "middle", 0, 0);
        assert_eq!(w.put_near(&known, "island", (0, 0), 1, (0, 0), 0), (0, 0));
        assert_eq!(w.tiles.len(), 1);
    }

    const TILE_FILE: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<definition tile_type="8" is_island="true" is_purchasable="true" purchase_cost="30000" sea_floor_height="-40">
  <edit_areas>
    <edit_area id="1" default_vehicle="lift" is_static="true"><transform 30="1" 31="2" 32="3"/></edit_area>
    <edit_area id="2" default_vehicle="ghost" is_static="true" is_invisible_vehicle="true" seasonal_flags="2"/>
    <edit_area id="3" default_vehicle="boat"/>
    <edit_area id="4" is_static="true"/>
  </edit_areas>
  <tile_markers>
    <tile_marker marker_type="5"><transform 30="-56.5" 31="24" 32="-0.5"/></tile_marker>
    <tile_marker marker_type="9" loot_type="3"><transform 30="7"/></tile_marker>
    <tile_marker marker_type="13" string_data="Dock" icon="11"><transform 32="-8"/></tile_marker>
    <tile_marker marker_type="2"/>
  </tile_markers>
  <dynamic_markers><dynamic_marker item_type="25"><transform 00="-1" 22="-1" 30="4"/></dynamic_marker></dynamic_markers>
  <volcano_markers><volcano_marker radius="50" heightmap_filename="h.txtr" eruption_radius="3000"><transform 31="370"/><heightmap_size x="5000" y="600" z="5000"/></volcano_marker></volcano_markers>
  <mineral_rocks><mineral_rock ore_type="2"><transform 30="9"/></mineral_rock><mineral_rock/></mineral_rocks>
</definition>
"#;

    #[test]
    fn a_tiles_file_says_what_is_on_it() {
        let d = Definition::read(TILE_FILE).unwrap();
        assert_eq!((d.kind, d.is_island, d.is_purchasable, d.cost, d.sea_floor), (8, true, true, 30_000, -40.0));
        assert_eq!(Definition::read_kind(TILE_FILE), 8);
        assert_eq!(d.vehicles.iter().map(|v| (v.name.as_str(), v.invisible, v.at[13])).collect::<Vec<_>>(), [("lift", false, 2.0), ("ghost", true, 0.0)], "the static ones that have a vehicle");
        assert_eq!(d.vehicles[1].seasonal_flags.as_deref(), Some("2"));
        assert_eq!(d.spawns, [[-56.5, 24.0, -0.5]]);
        assert_eq!(d.loot, [([7.0, 0.0, 0.0], 3)]);
        assert_eq!(d.labels, [([0.0, 0.0, -8.0], "Dock".to_owned(), 11)]);
        assert_eq!((d.objects.len(), d.objects[0].0, d.objects[0].1[0], d.objects[0].1[12]), (1, 25, -1.0, 4.0));
        assert_eq!(d.rocks.iter().map(|(kind, m)| (*kind, m[12])).collect::<Vec<_>>(), [(2, 9.0), (0, 0.0)]);
        assert_eq!((d.volcanos[0].radius, d.volcanos[0].heightmap_size, d.volcanos[0].at[1]), (50.0, [5000.0, 600.0, 5000.0], 370.0));
        let empty = Definition::read("<definition/>").unwrap();
        assert_eq!(empty, Definition::empty());
        assert!(Definition::read("<tile/>").is_err());
    }

    #[test]
    fn what_a_seed_strews_lies_where_it_may() {
        let w = world(7, Dlc::default());
        let d = Definition { loot: vec![([1.0, 2.0, 3.0], 5), ([4.0, 5.0, 6.0], 6), ([7.0, 8.0, 9.0], 7)], is_island: true, sea_floor: -20.0, ..Definition::default() };
        let definition = |name: &str| (name == file("island12")).then_some(&d);
        let islands = islands(&w, &definition);
        assert_eq!(islands, [(0, 0, -20.0)]);

        let oil = oil(7, &w, &islands, false);
        assert!((1..=101).contains(&oil.deposits.len()));
        assert_eq!(oil.deposits[0].position[0], f64::from(w.oil_rig.0) * TILE, "the first is under the rig that can be bought");
        assert!(oil.deposits.iter().all(|o| (100.0..=300.0).contains(&o.radius) && o.position[1] < 0.0));
        assert!(oil.deposits[1..].iter().all(|o| !w.holds(o.position[0], o.position[2])));

        let loot = loot(7, &w, &definition);
        let ashore: Vec<_> = loot.iter().filter(|(_, kind)| *kind > 1).collect();
        assert!(ashore.len() <= 2, "at most two of a tile's places");
        assert!(loot.len() > 1000, "a tenth of the open sea");

        let hotspots = hotspots(7, &w, &islands);
        assert!(!hotspots.is_empty());
        assert!(hotspots.iter().all(|h| !w.holds(h.at[0], h.at[2]) && (-300.0..=0.0).contains(&h.at[1])));
    }

    #[test]
    fn trees_are_counted_by_cells_in_the_order_met() {
        let text = r#"<Trees><T id="1"><p x="10" y="3" z="-20" w="1"/><p x="300.5" y="0" z="0"/></T><T><p y="1"/></T></Trees>"#;
        let trees = read_trees(text);
        assert_eq!(trees, [(10.0, -20.0), (300.5, 0.0), (0.0, 0.0)]);
        let (mut cells, mut at) = (Vec::new(), HashMap::default());
        count_trees(&Tile { x: 0, y: 0, name: String::new() }, &trees, &mut cells, &mut at);
        count_trees(&Tile { x: 1, y: 0, name: String::new() }, &trees[..1], &mut cells, &mut at);
        assert_eq!(cells, [((0, 0), 2), ((1, 0), 1), ((2, 0), 1)]);
    }

    #[test]
    fn a_new_game_has_the_simplest_components() {
        assert!(UNLOCKED.windows(2).all(|w| w[0] < w[1]), "sorted");
        assert!(unlocked_at_start("01_block") && unlocked_at_start("seat"));
        assert!(!unlocked_at_start("microprocessor") && !unlocked_at_start("jet_engine"));
        assert_eq!(root_flags("<?xml?>\n<definition name=\"x\" flags=\"536870912\">"), 0x2000_0000);
    }
}
