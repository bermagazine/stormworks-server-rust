//! The trees of the tiles, as the server knows them (`c_tree_manager`,
//! server object +765632; v1.15.33 addresses).
//!
//! * Where they stand: beside a tile's file `<tile>.xml` its
//!   `<tile>_instances.xml`, `<Trees><T><p x y z w/></T>...`, read when the
//!   world is made, tile after tile in the world's order
//!   (`sub_1404D4430` -> `sub_1404D4AF0`): each at the tile's middle
//!   (1000 m a tile) plus `x y z`, not turned with the tile, its size `w`
//!   (10 m of height to 1).
//! * They are kept in cells of 500 m about the world's origin
//!   (`sub_1404BB880`), in the order they came, and known by their cell and
//!   their number in it: events 62 and 63 name them so. The cells' order,
//!   keys and counts were compared with a `tree_state.bin` the original
//!   saved: 376 cells, all the same.
//! * Two bytes a tree: `+0` how it burns, `+1` bit 0 burnt, bit 1 down
//!   ([`DOWN`]). `tree_state.bin` and event 62 hold them
//!   (`sub_1404B9DC0` writes, `sub_1404B99E0` reads): the number of cells,
//!   then of each its key (two i32), its number of trees and their bytes.

use std::path::Path;

use crate::hash::HashMap;

/// The flag of a tree that is down (`cell+24`, byte 1, bit 1).
pub const DOWN: u16 = 0x200;

/// The side of a cell and of a tile, in metres.
const CELL: f64 = 500.0;
const TILE: f32 = 1000.0;

/// Metres of height to a size of 1.
pub const HEIGHT: f32 = 10.0;

/// The eight turns the trees lean by, the tree's number modulo 8
/// (`sub_1404B91A0`, `rand` being `rand()`, drawn as the program starts):
/// up to 0.05 about x, any about y, up to 0.05 about z, in this order. Every
/// machine draws its own, so a client's trees lean otherwise. As
/// quaternions, x y z w.
pub fn leans(mut rand: impl FnMut() -> u32) -> [[f64; 4]; 8] {
    std::array::from_fn(|_| {
        let mut draw = |width: f32, less: f32| f64::from((rand() & 0x7FFF) as f32 / 32767.0 * width - less) * 0.5;
        let [a, b, c] = [draw(0.1, 0.050000001), draw(6.2831855, 3.1415927), draw(0.1, 0.050000001)].map(f64::sin_cos);
        // About z times about y times about x.
        [
            c.1 * b.1 * a.0 - c.0 * b.0 * a.1,
            c.1 * b.0 * a.1 + c.0 * b.1 * a.0,
            c.0 * b.1 * a.1 - c.1 * b.0 * a.0,
            c.1 * b.1 * a.1 + c.0 * b.0 * a.0,
        ]
    })
}

/// One cell (344 bytes in the original).
#[derive(Debug, Clone, PartialEq)]
pub struct Cell {
    /// Its place in the grid (`+80`).
    pub key: [i32; 2],
    /// `x y z` from the cell's middle at sea level, and the size (`+0`).
    pub trees: Vec<[f32; 4]>,
    /// `+24`.
    pub flags: Vec<u16>,
    /// The box of its trees, each a line 10 m high (`+216`, `+240`).
    pub low: [f64; 3],
    pub high: [f64; 3],
}

impl Cell {
    /// Where the foot of a tree is, and its height.
    pub fn tree(&self, tree: usize) -> Option<([f64; 3], f32)> {
        let [x, y, z, size] = *self.trees.get(tree)?;
        let middle = self.key.map(|k| f64::from(k) * CELL);
        Some(([f64::from(x) + middle[0], f64::from(y), f64::from(z) + middle[1]], size * HEIGHT))
    }

    pub fn is_down(&self, tree: usize) -> bool {
        self.flags.get(tree).map_or(true, |f| f & DOWN != 0)
    }

    /// Whether a box meets that of its trees (`sub_1404BA380`).
    pub fn meets(&self, low: [f64; 3], high: [f64; 3]) -> bool {
        (0..3).all(|k| self.low[k] <= high[k] && low[k] <= self.high[k])
    }
}

/// All trees of a world.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Forest {
    pub cells: Vec<Cell>,
    by_key: HashMap<[i32; 2], u32>,
}

/// The cell a place is in, along one axis.
fn cell_of(v: f64) -> i32 {
    ((v * 0.002 + 0.5).floor() + 0.5).floor() as i32
}

/// The `<p>` of a tile's `_instances.xml`, in its order: `x y z w`, 0 where
/// one is not stated.
fn places(text: &str) -> impl Iterator<Item = [f32; 4]> + '_ {
    text.split("<p ").skip(1).map(|rest| {
        let element = &rest[..rest.find('>').unwrap_or(rest.len())];
        [" x=\"", " y=\"", " z=\"", " w=\""].map(|name| {
            // The first attribute has lost its blank to the split.
            let from = if element.starts_with(&name[1..]) { Some(name.len() - 1) } else { element.find(name).map(|at| at + name.len()) };
            let value = from.and_then(|from| element[from..].split('"').next());
            value.and_then(|v| v.parse().ok()).unwrap_or(0.0)
        })
    })
}

impl Forest {
    /// The trees of the world's tiles (place in the grid, file), read from
    /// the game's data in the world's order.
    pub fn read<'a>(rom: &Path, tiles: impl IntoIterator<Item = (i32, i32, &'a str)>) -> Forest {
        let mut forest = Forest::default();
        // The moon's thousand files are each of nine tiles.
        let mut read: HashMap<&str, Vec<[f32; 4]>> = HashMap::default();
        for (x, y, name) in tiles {
            let trees = read.entry(name).or_insert_with(|| {
                let file = format!("{}_instances.xml", name.rsplit_once('.').map_or(name, |(stem, _)| stem));
                std::fs::read(rom.join(file)).map_or_else(|_| Vec::new(), |text| places(&String::from_utf8_lossy(&text)).collect())
            });
            forest.add_trees(x, y, trees.iter().copied());
        }
        forest
    }

    /// Adds the trees of the tile at `(x, y)` from its file's text.
    pub fn add_tile(&mut self, x: i32, y: i32, text: &str) {
        self.add_trees(x, y, places(text));
    }

    fn add_trees(&mut self, x: i32, y: i32, trees: impl Iterator<Item = [f32; 4]>) {
        let middle = [x, y].map(|v| f64::from(v as f32 * TILE));
        for [px, py, pz, size] in trees {
            self.add([middle[0] + f64::from(px), f64::from(py), middle[1] + f64::from(pz)], size);
        }
    }

    /// One tree (`sub_1404BB880`).
    fn add(&mut self, at: [f64; 3], size: f32) {
        let key = [cell_of(at[0]), cell_of(at[2])];
        let cells = &mut self.cells;
        let cell = *self.by_key.entry(key).or_insert_with(|| {
            let far = f64::from(f32::MAX);
            cells.push(Cell { key, trees: Vec::new(), flags: Vec::new(), low: [far; 3], high: [-far; 3] });
            cells.len() as u32 - 1
        });
        let cell = &mut self.cells[cell as usize];
        let middle = [f64::from(key[0]) * CELL, 0.0, f64::from(key[1]) * CELL];
        let local = [0, 1, 2].map(|k| (at[k] - middle[k]) as f32);
        cell.trees.push([local[0], local[1], local[2], size]);
        cell.flags.push(0);
        let foot = [0, 1, 2].map(|k| f64::from(local[k]) + middle[k]);
        let top = [foot[0], foot[1] + f64::from(HEIGHT), foot[2]];
        cell.low = [0, 1, 2].map(|k| cell.low[k].min(foot[k]));
        cell.high = [0, 1, 2].map(|k| cell.high[k].max(top[k]));
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    /// The cell with this key, by its place in [`Forest::cells`].
    pub fn cell(&self, key: [i32; 2]) -> Option<usize> {
        self.by_key.get(&key).map(|c| *c as usize)
    }

    /// The cells whose trees' box a box meets (`sub_1404BA380`).
    pub fn met(&self, low: [f64; 3], high: [f64; 3]) -> impl Iterator<Item = usize> + '_ {
        let (from, to) = ([cell_of(low[0]), cell_of(low[2])], [cell_of(high[0]), cell_of(high[2])]);
        let (width, depth) = (i64::from(to[0]) - i64::from(from[0]), i64::from(to[1]) - i64::from(from[1]));
        // Places that are no numbers meet nothing.
        let any = (0..16).contains(&width) && (0..16).contains(&depth);
        let keys = (from[0]..=if any { to[0] } else { from[0] - 1 }).flat_map(move |x| (from[1]..=to[1]).map(move |z| [x, z]));
        keys.filter_map(|key| self.cell(key)).filter(move |c| self.cells[*c].meets(low, high))
    }

    /// The cells a square about a place lies in, in the order the
    /// original's quadtree gives them (`sub_140751EF0`): the halves along
    /// x, then along z.
    pub fn about(&self, at: [f64; 3], reach: f64) -> Vec<usize> {
        let span = |v: f64| cell_of(v - reach).max(-256)..=cell_of(v + reach).min(255);
        let mut found: Vec<_> = span(at[0]).flat_map(|x| span(at[2]).map(move |z| [x, z])).filter_map(|key| Some((key, self.cell(key)?))).collect();
        found.sort_by(|([ax, az], _), ([bx, bz], _)| {
            // The first half they differ in; of two the same, x is first.
            if (ax ^ bx).leading_zeros() <= (az ^ bz).leading_zeros() { ax.cmp(bx) } else { az.cmp(bz) }
        });
        found.into_iter().map(|(_, cell)| cell).collect()
    }

    /// Whether any tree is down or has burnt.
    pub fn is_changed(&self) -> bool {
        self.cells.iter().any(|c| c.flags.iter().any(|f| *f != 0))
    }

    /// What event 62 and `tree_state.bin` hold (`sub_1404B9DC0`).
    pub fn state(&self) -> Vec<u8> {
        let trees: usize = self.cells.iter().map(|c| c.flags.len()).sum();
        let mut out = Vec::with_capacity(4 + self.cells.len() * 12 + trees * 2);
        out.extend((self.cells.len() as u32).to_le_bytes());
        for cell in &self.cells {
            cell.key.iter().for_each(|k| out.extend(k.to_le_bytes()));
            out.extend((cell.flags.len() as u32).to_le_bytes());
            cell.flags.iter().for_each(|f| out.extend(f.to_le_bytes()));
        }
        out
    }

    /// [`Forest::is_changed`] of such a state.
    pub fn state_is_changed(state: &[u8]) -> bool {
        let mut rest = state.get(4..).unwrap_or(&[]);
        while let Some((head, more)) = rest.split_at_checked(12) {
            let count = u32::from_le_bytes([head[8], head[9], head[10], head[11]]) as usize;
            let Some((flags, more)) = more.split_at_checked(count.saturating_mul(2)) else { return false };
            if flags.iter().any(|b| *b != 0) {
                return true;
            }
            rest = more;
        }
        false
    }

    /// Takes such a state over (`sub_1404B99E0`): of the cells that are
    /// there with as many trees; the others are passed over. Whether the
    /// whole of it could be read.
    pub fn set_state(&mut self, state: &[u8]) -> bool {
        let word = |at: usize| state.get(at..at + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()));
        let Some(cells) = word(0) else { return state.is_empty() };
        let mut at = 4;
        for _ in 0..cells {
            let (Some(x), Some(z), Some(count)) = (word(at), word(at + 4), word(at + 8)) else { return false };
            at += 12;
            let Some(flags) = (count as usize).checked_mul(2).and_then(|n| state.get(at..at.checked_add(n)?)) else { return false };
            at += flags.len();
            if let Some(cell) = self.cell([x as i32, z as i32]).map(|c| &mut self.cells[c]).filter(|c| c.flags.len() == count as usize) {
                cell.flags = flags.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]])).collect();
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TEXT: &str = "<Trees>\n<T>\n<p x=\"10.5\" y=\"3\" z=\"-20\" w=\"0.8\"/>\n</T><T><p x=\"-260\" y=\"4\" z=\"0\"/></T><T><p x=\"11\" y=\"-1\" z=\"5\" w=\"1.25\"/></T></Trees>";

    #[test]
    fn a_tiles_trees_go_into_cells_of_500_metres() {
        let mut forest = Forest::default();
        forest.add_tile(-1, 2, TEXT);
        assert_eq!(forest.cells.iter().map(|c| (c.key, c.trees.len())).collect::<Vec<_>>(), [([-2, 4], 2), ([-3, 4], 1)]);
        let cell = &forest.cells[0];
        assert_eq!(cell.tree(0), Some(([-989.5, 3.0, 1980.0], 8.0)));
        assert_eq!(cell.tree(1), Some(([-989.0, -1.0, 2005.0], 12.5)));
        // One that states no size is there all the same, in the next cell.
        assert_eq!(forest.cells[1].tree(0), Some(([-1260.0, 4.0, 2000.0], 0.0)));
        // Their box: 10 m over the highest foot.
        assert_eq!((cell.low, cell.high), ([-989.5, -1.0, 1980.0], [-989.0, 13.0, 2005.0]));
        let near = |x: f64, y: f64, z: f64| forest.met([x - 10.0, y - 10.0, z - 10.0], [x + 10.0, y + 10.0, z + 10.0]).collect::<Vec<_>>();
        assert_eq!(near(-985.0, 0.0, 1990.0), [0]);
        assert_eq!(near(-985.0, 40.0, 1990.0), [], "above them");
        assert_eq!(near(-1255.0, 0.0, 2000.0), [1]);
        assert_eq!(near(f64::NAN, 0.0, 0.0), []);
    }

    #[test]
    fn the_cells_about_a_place_come_by_halves() {
        let mut forest = Forest::default();
        for (x, z) in [(1, 1), (0, 1), (-1, 0), (1, 0), (0, 0), (0, -1)] {
            forest.add([f64::from(x) * 500.0, 0.0, f64::from(z) * 500.0], 1.0);
        }
        let about = |x: f64, z: f64, reach: f64| forest.about([x, 0.0, z], reach).into_iter().map(|c| forest.cells[c].key).collect::<Vec<_>>();
        assert_eq!(about(250.0, 250.0, 200.0), [[0, 0], [0, 1], [1, 0], [1, 1]]);
        assert_eq!(about(0.0, 0.0, 300.0), [[-1, 0], [0, -1], [0, 0], [0, 1], [1, 0], [1, 1]]);
        assert_eq!(about(0.0, 0.0, 200.0), [[0, 0]]);
        assert!(about(1e300, 0.0, 200.0).is_empty() && about(f64::INFINITY, 0.0, 200.0).is_empty());
    }

    #[test]
    fn trees_lean_by_no_more_than_the_originals() {
        // The middle of every draw: upright.
        let still = leans(|| 0x3FFF);
        assert!(still.iter().all(|q| q[0].abs() < 1e-5 && q[1].abs() < 1e-4 && q[2].abs() < 1e-5 && q[3] > 0.999));
        // The ends: Rz(-0.05) Ry(-pi) Rx(-0.05), its y axis (sin 0.05,
        // cos^2 0.05, ..) as `sub_1400DABE0` multiplies them.
        let [x, y, z, w] = leans(|| 0)[0];
        let up = [2.0 * (x * y - w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + w * x)];
        let (s, c) = 0.05f64.sin_cos();
        let expected = [s * c, c * c, s];
        assert!((0..3).all(|k| (up[k] - expected[k]).abs() < 1e-6), "{up:?} {expected:?}");
    }

    /// The state with none down.
    fn other_state() -> Vec<u8> {
        let mut forest = Forest::default();
        forest.add_tile(0, 0, TEXT);
        forest.state()
    }

    #[test]
    fn the_trees_that_are_down_are_kept_and_taken_back() {
        let mut forest = Forest::default();
        forest.add_tile(0, 0, TEXT);
        assert!(!forest.is_changed());
        forest.cells[0].flags[1] = DOWN;
        let state = forest.state();
        assert_eq!(state.len(), 4 + 2 * 12 + 3 * 2);
        assert_eq!(state[..20], [2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 2]);
        let mut again = Forest::default();
        again.add_tile(0, 0, TEXT);
        assert!(again.set_state(&state));
        assert_eq!(again, forest);
        assert!(again.cells[0].is_down(1) && !again.cells[0].is_down(0) && again.cells[0].is_down(9));
        assert!(!again.set_state(&state[..state.len() - 1]));
        assert!(Forest::state_is_changed(&state) && !Forest::state_is_changed(&other_state()));
        // Of a world with other trees nothing is taken.
        let mut other = Forest::default();
        other.add_tile(0, 0, "<Trees><T><p x=\"1\" w=\"1\"/></T></Trees>");
        assert!(other.set_state(&state));
        assert!(!other.is_changed());
    }
}
