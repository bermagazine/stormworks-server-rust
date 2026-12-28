//! The oil on the sea (`game+767496`; addresses of 1.15.33): 256 by 256
//! cells of a kilometre, in two grids. Every tick one block of 8 by 8 cells
//! goes from one grid into the other, spreading as it goes
//! (`sub_1402791D0`); after the last of the 1024 blocks the grids change
//! places. What changed is told to addons (`onOilSpill`), never to clients:
//! those get the grids when they join (events 65 and 66) and work on their
//! own.
//!
//! While there is no oil only the block is counted.

/// Cells along a side.
const SIDE: usize = 256;
const CELLS: usize = SIDE * SIDE;
/// Blocks in the grid, and along a side.
const BLOCKS: u32 = 1024;
const BLOCK_SIDE: u32 = 32;
/// Oil a cell keeps to itself.
const STAYS: f32 = 200.0;
/// What of a cell's oil goes into each cell about it, by
/// `(dx + 1) * 3 + dz + 1`: a little everywhere, 0.02 with the drift to +x.
const SPREAD: [f32; 9] = [0.0003125, 0.000625, 0.0003125, 0.000625, 0.99625 - 0.02, 0.000625, 0.0003125, 0.000625 + 0.02, 0.0003125];

/// A change to tell addons of.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Change {
    /// The cell, from -128.
    pub cell: (i32, i32),
    pub delta: f32,
    pub total: f32,
    /// The vehicle that spilt it, -1 for none.
    pub vehicle: i32,
}

/// The oil on the sea.
#[derive(Debug, Clone, PartialEq)]
pub struct OilSpill {
    /// Both grids, by `x + 256 * z`; none while there is no oil.
    grids: Option<Box<[Vec<f32>; 2]>>,
    /// The block next to go over.
    block: u32,
    /// Which grid is gone from and which into.
    data: [u32; 2],
    /// The same of a client's three textures, kept for joining clients.
    textures: [u32; 3],
    changes: Vec<Change>,
}

impl Default for OilSpill {
    fn default() -> OilSpill {
        OilSpill { grids: None, block: 0, data: [0, 1], textures: [0, 1, 2], changes: Vec::new() }
    }
}

/// The cell of a place; `None` outside the grid or above 10 km.
fn cell([x, y, z]: [f64; 3]) -> Option<(usize, usize)> {
    let inside = |v: f64| (-128_000.0..=128_000.0).contains(&v);
    if y > 10_000.0 || !inside(x) || !inside(z) {
        return None;
    }
    let of = |v: f64| (((v / 1000.0) as f32 + 128.0).floor() as i32).rem_euclid(SIDE as i32) as usize;
    Some((of(x), of(z)))
}

impl OilSpill {
    /// The grid a cell's oil is in now: gone over already or not.
    fn grid_of(&self, x: usize, z: usize) -> usize {
        let block = (x / 8 + BLOCK_SIDE as usize * (z / 8)) as u32;
        self.data[usize::from(block < self.block)] as usize
    }

    /// `sub_1402788F0`.
    pub fn at(&self, at: [f64; 3]) -> f32 {
        let (Some((x, z)), Some(grids)) = (cell(at), &self.grids) else { return 0.0 };
        grids[self.grid_of(x, z)][x + SIDE * z] + 0.0
    }

    /// `sub_140278E70`: the oil of a place, as told; addons hear of it when
    /// it is more than none.
    pub fn set(&mut self, at: [f64; 3], amount: f32) {
        self.put(at, amount, -1, |_| amount.max(0.0));
    }

    /// `sub_140278B00`: oil spilt by a vehicle.
    pub fn add(&mut self, at: [f64; 3], amount: f32, vehicle: i32) {
        self.put(at, amount, vehicle, |held| (amount + held).max(0.0));
    }

    fn put(&mut self, at: [f64; 3], amount: f32, vehicle: i32, total: impl Fn(f32) -> f32) {
        let Some((x, z)) = cell(at) else { return };
        let grid = self.grid_of(x, z);
        if self.grids.is_none() {
            if total(0.0) == 0.0 {
                return;
            }
            self.grids = Some(Box::new([vec![0.0; CELLS], vec![0.0; CELLS]]));
        }
        let Some(grids) = &mut self.grids else { return };
        let held = &mut grids[grid][x + SIDE * z];
        *held = total(*held);
        if amount > 0.0 {
            self.changes.push(Change { cell: (x as i32 - 128, z as i32 - 128), delta: amount, total: *held, vehicle });
        }
    }

    /// `sub_140605780`: no oil anywhere; the block and the changes not told
    /// yet stay.
    pub fn clear(&mut self) {
        self.grids = None;
    }

    /// One tick (`sub_1402791D0`): the changes to tell addons of, those
    /// since the last one first.
    pub fn tick(&mut self) -> Vec<Change> {
        if self.block >= BLOCKS {
            self.block = 0;
            self.data.swap(0, 1);
            self.textures.rotate_left(1);
            if let Some(grids) = &mut self.grids {
                grids[self.data[1] as usize].fill(0.0);
            }
        }
        if let Some(grids) = &mut self.grids {
            let (first, second) = grids.split_at_mut(1);
            let (from, into) = if self.data[0] == 0 { (&first[0], &mut second[0]) } else { (&second[0], &mut first[0]) };
            let (x0, z0) = ((8 * (self.block % BLOCK_SIDE)) as usize, (8 * (self.block / BLOCK_SIDE)) as usize);
            for z in z0..z0 + 8 {
                for x in x0..x0 + 8 {
                    let oil = from[x + SIDE * z];
                    if oil <= STAYS {
                        let held = &mut into[x + SIDE * z];
                        *held = (oil + *held).max(0.0);
                        continue;
                    }
                    for dz in 0..3 {
                        for dx in 0..3 {
                            let to = (x + dx + SIDE - 1) % SIDE + SIDE * ((z + dz + SIDE - 1) % SIDE);
                            into[to] = (oil * SPREAD[dx * 3 + dz] + into[to]).max(0.0);
                        }
                    }
                }
            }
            // The cell is made from its middle, rounded towards zero: those
            // below zero are named one too high, as the original does.
            let name = |v: usize| ((v as i32 - 128) as f32 + 0.5) as i32;
            for z in z0..z0 + 8 {
                for x in x0..x0 + 8 {
                    let (was, is) = (from[x + SIDE * z], into[x + SIDE * z]);
                    if was != is {
                        self.changes.push(Change { cell: (name(x), name(z)), delta: is - was, total: is, vehicle: -1 });
                    }
                }
            }
        }
        self.block += 1;
        std::mem::take(&mut self.changes)
    }

    /// Event 65's last blob: the block, the grids and the textures.
    pub fn write_blob(&self) -> Vec<u8> {
        [self.block].iter().chain(&self.data).chain(&self.textures).flat_map(|v| v.to_le_bytes()).collect()
    }

    /// The body of event 66: both grids.
    pub fn write_grids(&self) -> Vec<u8> {
        match &self.grids {
            None => vec![0; 8 * CELLS],
            Some(grids) => grids.iter().flatten().flat_map(|v| v.to_le_bytes()).collect(),
        }
    }

    /// Whether there is oil anywhere.
    pub fn is_empty(&self) -> bool {
        self.grids.is_none()
    }

    /// The oil of a world, from the last blob of its event 65 and the two
    /// grids of its event 66; what does not read is as in a new world.
    pub fn read(blob: &[u8], grids: &[u8]) -> OilSpill {
        let mut spill = OilSpill::default();
        let words: Vec<u32> = blob.chunks_exact(4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect();
        if let [block, from, into, a, b, c] = words[..] {
            if block <= BLOCKS && from < 2 && into < 2 && from != into {
                spill.block = block;
                spill.data = [from, into];
                spill.textures = [a, b, c];
            }
        }
        if grids.len() == 8 * CELLS && grids.iter().any(|b| *b != 0) {
            let read = |bytes: &[u8]| bytes.chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect();
            spill.grids = Some(Box::new([read(&grids[..4 * CELLS]), read(&grids[4 * CELLS..])]));
        }
        spill
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A whole round of the blocks.
    fn round(spill: &mut OilSpill) -> Vec<Change> {
        (0..BLOCKS).flat_map(|_| spill.tick()).collect()
    }

    #[test]
    fn oil_is_set_where_told_and_read_back() {
        let mut spill = OilSpill::default();
        let at = [1500.0, 0.0, -2500.0];
        spill.set(at, 50.0);
        assert_eq!(spill.at(at), 50.0);
        assert_eq!(spill.at([1999.0, 0.0, -2001.0]), 50.0);
        assert_eq!(spill.at([2001.0, 0.0, -2001.0]), 0.0);
        assert_eq!(spill.tick()[0], Change { cell: (1, -3), delta: 50.0, total: 50.0, vehicle: -1 });
        spill.add(at, 25.0, 7);
        assert_eq!(spill.tick()[0], Change { cell: (1, -3), delta: 25.0, total: 75.0, vehicle: 7 });
        // Less than none is none, and nobody hears of it.
        spill.set(at, -5.0);
        assert_eq!(spill.at(at), 0.0);
        assert_eq!(spill.tick(), []);
        // Outside the grid and high above it there is no sea.
        for at in [[128_001.0, 0.0, 0.0], [0.0, 10_001.0, 0.0], [0.0, 0.0, -128_001.0]] {
            spill.set(at, 5.0);
            assert_eq!(spill.at(at), 0.0);
        }
    }

    /// Up to 200 the oil stays in its cell; more of it spreads, most to +x,
    /// and none of it is lost.
    #[test]
    fn much_oil_spreads() {
        let mut spill = OilSpill::default();
        let at = [500.0, 0.0, 500.0];
        spill.set(at, 200.0);
        round(&mut spill);
        assert_eq!(spill.at(at), 200.0);
        assert_eq!(spill.at([1500.0, 0.0, 500.0]), 0.0);
        spill.set(at, 1000.0);
        round(&mut spill);
        assert!((spill.at(at) - 976.25).abs() < 0.01, "{}", spill.at(at));
        assert!((spill.at([1500.0, 0.0, 500.0]) - 20.625).abs() < 0.01);
        assert!((spill.at([-500.0, 0.0, 500.0]) - 0.625).abs() < 0.001);
        assert!((spill.at([-500.0, 0.0, -500.0]) - 0.3125).abs() < 0.001);
        spill.clear();
        assert!(spill.is_empty());
        assert_eq!(spill.at(at), 0.0);
        assert_eq!(round(&mut spill), []);
    }

    /// What a joining client is told reads back as the same oil, in the
    /// middle of a round too.
    #[test]
    fn the_events_carry_all_of_it() {
        let mut spill = OilSpill::default();
        spill.set([500.0, 0.0, 500.0], 1000.0);
        for _ in 0..1500 {
            spill.tick();
        }
        let (blob, grids) = (spill.write_blob(), spill.write_grids());
        assert_eq!((blob.len(), grids.len()), (24, 524_288));
        assert_eq!(OilSpill::read(&blob, &grids), spill);
        assert_eq!(OilSpill::read(&[], &[]), OilSpill::default());
    }

    /// The numbers go on while there is no oil: a client's do.
    #[test]
    fn the_blocks_are_counted_without_oil() {
        let mut spill = OilSpill::default();
        for _ in 0..1025 {
            assert_eq!(spill.tick(), []);
        }
        let words: Vec<u8> = [1u32, 1, 0, 1, 2, 0].iter().flat_map(|v| v.to_le_bytes()).collect();
        assert_eq!(spill.write_blob(), words);
    }
}
