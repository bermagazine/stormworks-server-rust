//! A value for each of some cells of a vehicle's grid, for walks that look
//! up cells next to each other: kept in cubes of 8 cells each way, of which
//! a hull touches few, so that most lookups stay in the cube of the last.
//!
//! Players may stretch a part until each of its cells is in a cube of its
//! own, and a cube takes a hundred times what a cell does: a small document
//! would fill the memory. So cubes are only made while they are filled to
//! [`FILLED`] cells on the average; until then, and from when they are not
//! any more, the cells are kept one by one in a hash table.

use std::hash::BuildHasherDefault;
use std::sync::atomic::{AtomicU32, Ordering};

/// The cells of a cube.
const CUBE: usize = 512;
/// With fewer cells than this for each cube there are none, nor with fewer
/// than [`FEW`] cells altogether.
const FILLED: usize = 12;
const FEW: usize = 64;

/// Cells by themselves, spread over a hash table.
#[derive(Default, Clone)]
struct CellHasher(u64);

impl std::hash::Hasher for CellHasher {
    fn finish(&self) -> u64 {
        // The table takes its place from the low bits and its tag from the
        // highest; the multiplication mixes upward.
        self.0 ^ self.0 >> 32
    }
    fn write(&mut self, bytes: &[u8]) {
        for word in bytes.chunks(4) {
            let word = word.iter().rev().fold(0u32, |sum, byte| sum << 8 | u32::from(*byte));
            self.0 = (self.0.rotate_left(23) ^ u64::from(word)).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        }
    }
    /// The length of the array: always 3.
    fn write_usize(&mut self, _: usize) {}
}

/// See the module. `none`, the value of a cell that has none, is never put
/// in.
pub struct CellGrid<V> {
    /// The cells one by one, when they are not in cubes.
    single: Option<Table<V>>,
    /// How many there are when cubes are tried next.
    cubes_from: usize,
    /// Where each cube is in `lowest` and `values`.
    cubes: Table<u32>,
    /// Each cube's place, in cubes.
    lowest: Vec<[i32; 3]>,
    values: Vec<V>,
    /// The cube looked up last.
    last: AtomicU32,
    none: V,
    len: usize,
}

type Table<V> = std::collections::HashMap<[i32; 3], V, BuildHasherDefault<CellHasher>>;

impl<V: Copy + PartialEq> CellGrid<V> {
    pub fn new(none: V) -> CellGrid<V> {
        CellGrid { single: Some(Table::default()), cubes_from: FEW, cubes: Table::default(), lowest: Vec::new(), values: Vec::new(), last: AtomicU32::new(0), none, len: 0 }
    }

    fn split(cell: [i32; 3]) -> ([i32; 3], usize) {
        (cell.map(|v| v >> 3), (cell[0] & 7 | (cell[1] & 7) << 3 | (cell[2] & 7) << 6) as usize)
    }

    fn start(&self, cube: [i32; 3]) -> Option<usize> {
        let last = self.last.load(Ordering::Relaxed);
        if self.lowest.get(last as usize) == Some(&cube) {
            return Some(last as usize * CUBE);
        }
        let found = *self.cubes.get(&cube)?;
        self.last.store(found, Ordering::Relaxed);
        Some(found as usize * CUBE)
    }

    pub fn get(&self, cell: [i32; 3]) -> Option<V> {
        if let Some(single) = &self.single {
            return single.get(&cell).copied();
        }
        let (cube, place) = Self::split(cell);
        let value = self.values[self.start(cube)? + place];
        (value != self.none).then_some(value)
    }

    pub fn contains(&self, cell: [i32; 3]) -> bool {
        self.get(cell).is_some()
    }

    pub fn get_mut(&mut self, cell: [i32; 3]) -> Option<&mut V> {
        if self.single.is_some() {
            return self.single.as_mut()?.get_mut(&cell);
        }
        let (cube, place) = Self::split(cell);
        let at = self.start(cube)? + place;
        let none = self.none;
        Some(&mut self.values[at]).filter(|v| **v != none)
    }

    /// Puts a value in, and gives the one the cell had.
    pub fn insert(&mut self, cell: [i32; 3], value: V) -> Option<V> {
        debug_assert!(value != self.none);
        if let Some(single) = &mut self.single {
            let was = single.insert(cell, value);
            self.len = single.len();
            if self.len >= self.cubes_from {
                self.try_cubes();
            }
            return was;
        }
        let (cube, place) = Self::split(cell);
        let start = match self.start(cube) {
            Some(start) => start,
            None if (self.lowest.len() + 1) * FILLED > self.len => {
                self.leave_cubes();
                return self.insert(cell, value);
            }
            None => self.add_cube(cube),
        };
        let was = std::mem::replace(&mut self.values[start + place], value);
        let had = was != self.none;
        self.len += usize::from(!had);
        had.then_some(was)
    }

    fn add_cube(&mut self, cube: [i32; 3]) -> usize {
        let new = self.lowest.len() as u32;
        self.cubes.insert(cube, new);
        self.lowest.push(cube);
        self.values.resize(self.values.len() + CUBE, self.none);
        self.last.store(new, Ordering::Relaxed);
        new as usize * CUBE
    }

    /// Puts the cells into cubes if these are filled well enough.
    fn try_cubes(&mut self) {
        let Some(single) = &self.single else { return };
        self.cubes_from = self.len + self.len / 2;
        let most = self.len / (2 * FILLED);
        for cell in single.keys() {
            let next = self.cubes.len() as u32;
            self.cubes.entry(Self::split(*cell).0).or_insert(next);
            if self.cubes.len() > most {
                self.cubes = Table::default();
                return;
            }
        }
        self.lowest = vec![[0; 3]; self.cubes.len()];
        self.cubes.iter().for_each(|(cube, at)| self.lowest[*at as usize] = *cube);
        self.values = vec![self.none; self.cubes.len() * CUBE];
        for (cell, value) in self.single.take().into_iter().flatten() {
            let (cube, place) = Self::split(cell);
            self.values[self.cubes[&cube] as usize * CUBE + place] = value;
        }
    }

    /// Back to the cells one by one.
    fn leave_cubes(&mut self) {
        self.single = Some(self.iter().collect());
        self.cubes_from = self.len + self.len / 2;
        (self.cubes, self.lowest, self.values) = Default::default();
        self.last = AtomicU32::new(0);
    }

    /// Puts a value in where there is none yet.
    pub fn or_insert(&mut self, cell: [i32; 3], value: V) {
        if !self.contains(cell) {
            self.insert(cell, value);
        }
    }

    pub fn remove(&mut self, cell: [i32; 3]) -> Option<V> {
        if let Some(single) = &mut self.single {
            let was = single.remove(&cell);
            self.len = single.len();
            return was;
        }
        let (cube, place) = Self::split(cell);
        let at = self.start(cube)? + place;
        let was = std::mem::replace(&mut self.values[at], self.none);
        let had = was != self.none;
        self.len -= usize::from(had);
        had.then_some(was)
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// The cells with a value, in an order that says nothing.
    pub fn iter(&self) -> impl Iterator<Item = ([i32; 3], V)> + '_ {
        let single = self.single.iter().flatten().map(|(cell, value)| (*cell, *value));
        single.chain(self.lowest.iter().zip(self.values.chunks_exact(CUBE)).flat_map(move |(cube, values)| {
            values.iter().enumerate().filter(move |(_, v)| **v != self.none).map(move |(place, v)| {
                let place = place as i32;
                ([cube[0] << 3 | place & 7, cube[1] << 3 | place >> 3 & 7, cube[2] << 3 | place >> 6], *v)
            })
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Against a plain map, with cells on both sides of the origin and far
    /// off, put in, replaced and taken out.
    #[test]
    fn it_holds_what_a_map_holds() {
        let mut grid = CellGrid::new(u32::MAX);
        let mut map = std::collections::BTreeMap::new();
        let mut seed = 1u32;
        let mut next = |below: u32| {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            (seed >> 16) % below
        };
        for step in 0..40_000u32 {
            let far = if next(50) == 0 { 1 << 20 } else { 1 };
            let cell = [0; 3].map(|_: i32| (next(23) as i32 - 11) * far);
            match next(5) {
                4 => {
                    grid.or_insert(cell, step);
                    map.entry(cell).or_insert(step);
                }
                0 => assert_eq!(grid.remove(cell), map.remove(&cell)),
                1 => assert_eq!(grid.get_mut(cell).copied(), map.get(&cell).copied()),
                _ => assert_eq!(grid.insert(cell, step), map.insert(cell, step)),
            }
            let other = [0; 3].map(|_: i32| next(25) as i32 - 12);
            assert_eq!(grid.get(other), map.get(&other).copied());
            assert_eq!((grid.len(), grid.contains(cell)), (map.len(), map.contains_key(&cell)));
        }
        let mut all: Vec<_> = grid.iter().collect();
        all.sort_unstable();
        assert_eq!(all, map.into_iter().collect::<Vec<_>>());
    }

    /// Cells far from each other take no cubes, those of a hull do, and
    /// nothing is lost when that changes: never more room than [`FILLED`]
    /// cells to a cube take.
    #[test]
    fn cells_far_from_each_other_take_no_cubes() {
        let hull = |size: i32| (0..size * size * size).map(move |k| [k % size, k / size % size, k / size / size]);
        let far = |from: i32| (from..from + 3000).map(|k| [k * 64, 5 - k, k * 300]);
        let mut grid = CellGrid::new(u32::MAX);
        let mut n = 0;
        let mut put = |grid: &mut CellGrid<u32>, cells: &mut dyn Iterator<Item = [i32; 3]>| {
            for cell in cells {
                grid.insert(cell, n);
                n += 1;
                assert!(grid.values.len() * FILLED <= grid.len() * CUBE);
            }
        };
        put(&mut grid, &mut far(1000));
        assert!(grid.values.is_empty());
        let mut grid = CellGrid::new(u32::MAX);
        put(&mut grid, &mut hull(20));
        assert_eq!(grid.values.len(), 27 * CUBE);
        put(&mut grid, &mut far(1000));
        assert!(grid.values.is_empty());
        put(&mut grid, &mut hull(48));
        assert!(!grid.values.is_empty());
        assert_eq!(grid.len(), 3000 + 48 * 48 * 48);
        assert!(far(1000).zip(11_000..).chain(hull(48).zip(14_000..)).all(|(cell, value)| grid.get(cell) == Some(value)));
    }
}
