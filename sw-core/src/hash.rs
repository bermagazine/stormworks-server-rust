//! Hash maps and sets that go through their entries in the same order in
//! every run.
//!
//! The standard library's `HashMap` seeds its hasher from the operating
//! system's random source, so walking a map (`iter`, `values`, `drain`, a
//! `for` over it) gives its entries in another order each time the server
//! starts. Where such a walk adds numbers up or decides which of two things
//! comes first, two runs of the same build on the same input came apart: a
//! float's last bits, then a body's place (the steam boat of the recordings
//! differed by 3484 or 3486 state bytes from run to run). The original keeps
//! its lists in the order things were made; what is kept in a map here is
//! walked in an order that depends only on what was put in and how, the
//! same in every run of a build.
//!
//! The hasher is the standard library's own (SipHash-1-3), with the keys
//! fixed at zero. Use these in place of `std::collections::{HashMap,
//! HashSet}`; `HashMap::default()` in place of `HashMap::new()`.

use std::hash::BuildHasherDefault;

/// The standard library's hasher with its keys fixed (0, 0).
pub type Fixed = BuildHasherDefault<std::collections::hash_map::DefaultHasher>;

/// `std::collections::HashMap` with the fixed hasher.
pub type HashMap<K, V> = std::collections::HashMap<K, V, Fixed>;

/// Things by an id of the game's: looked up many times a tick.
pub type IdMap<V> = std::collections::HashMap<u32, V, BuildHasherDefault<Id>>;

/// A hasher for ids, which are numbers already.
#[derive(Default)]
pub struct Id(u64);

impl std::hash::Hasher for Id {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for byte in bytes {
            self.write_u32(u32::from(*byte));
        }
    }
    fn write_u32(&mut self, value: u32) {
        let mixed = (u64::from(value) ^ self.0).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        self.0 = mixed ^ (mixed >> 29);
    }
}

/// `std::collections::HashSet` with the fixed hasher.
pub type HashSet<K> = std::collections::HashSet<K, Fixed>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_order_does_not_change_from_run_to_run() {
        // The same entries, put in the same way, are walked in the same
        // order; and the hash of a key is the unseeded hasher's, which
        // depends on nothing of the process.
        let map: HashMap<u32, ()> = (0..8).map(|k| (k, ())).collect();
        let order: Vec<u32> = map.keys().copied().collect();
        let again: HashMap<u32, ()> = (0..8).map(|k| (k, ())).collect();
        assert_eq!(order, again.keys().copied().collect::<Vec<u32>>());
        let mut h = std::collections::hash_map::DefaultHasher::default();
        std::hash::Hasher::write_u32(&mut h, 7);
        let fixed = std::hash::BuildHasher::hash_one(&Fixed::default(), 7u32);
        assert_eq!(fixed, std::hash::Hasher::finish(&h), "the keys are the default hasher's (0, 0)");
    }
}
