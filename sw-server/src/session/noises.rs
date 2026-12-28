//! The noises that wake what hunts and scare the fish (v1.15.33: the ring
//! `game+767104`, 40 bytes each: where, how far it is heard, its square
//! and its age). Whoever makes one adds it (`sub_14073B320`); the ring's
//! owner drops it after 65 ticks (`sub_1404532C0`), so that a creature,
//! which listens every 64th, hears each once.
//!
//! Heard here: the shells (`sub_1404F01C0`), the blasts (`sub_1404F2E50`),
//! the steps (`sub_14043AC90`), jumps (`sub_140447370`) and landings of the
//! characters. Not here: what the parts of vehicles and the tools in a hand
//! make, whose reach is their sound's in the game's own files times how
//! loud they are just then.

use std::collections::HashSet;

/// How far a shell and a blast are heard for a strength of 1.
const REACH: f32 = 500.0;
/// The age at which a noise is over.
const OVER: u32 = 0x40;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Noise {
    pub at: [f64; 3],
    pub reach: f32,
    age: u32,
}

#[derive(Debug, Default)]
pub(crate) struct Noises {
    list: Vec<Noise>,
    /// Those of this tick, by the metre and the reach.
    new: HashSet<([i64; 3], u32)>,
}

impl Noises {
    /// Not the original's, which keeps all: of those as loud in the same
    /// metre and tick one is enough. A ship's magazine throws hundreds of
    /// thousands of fragments.
    pub fn make(&mut self, at: [f64; 3], reach: f32) {
        if self.new.insert((at.map(|v| v.floor() as i64), reach.to_bits())) {
            self.list.push(Noise { at, reach, age: 0 });
        }
    }

    pub fn shell(&mut self, at: [f64; 3], strength: f32) {
        self.make(at, strength * REACH);
    }

    /// The end of a tick.
    pub fn age(&mut self) {
        self.new.clear();
        self.list.retain_mut(|n| {
            n.age += 1;
            n.age <= OVER + 1
        });
    }

    pub fn iter(&self) -> impl Iterator<Item = &Noise> {
        self.list.iter()
    }

    /// The nearest that is heard at a place, and the square of how far off
    /// it is.
    pub fn nearest(&self, to: [f64; 3]) -> Option<([f64; 3], f32)> {
        let far = |n: &Noise| {
            let d = [0, 1, 2].map(|k| n.at[k] - to[k]);
            (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) as f32
        };
        self.list.iter().map(|n| (n, far(n))).filter(|(n, far)| n.reach * n.reach > *far).min_by(|a, b| a.1.total_cmp(&b.1)).map(|(n, far)| (n.at, far))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// It is heard within its reach, for 65 ticks.
    #[test]
    fn a_noise_is_heard_for_a_while() {
        let mut n = Noises::default();
        n.make([10.0, 0.0, 0.0], 5.0);
        n.make([10.2, 0.0, 0.0], 5.0);
        n.shell([100.0, 0.0, 0.0], 0.1);
        assert_eq!(n.iter().count(), 2);
        assert_eq!(n.nearest([0.0; 3]), None);
        assert_eq!(n.nearest([6.0, 0.0, 0.0]), Some(([10.0, 0.0, 0.0], 16.0)));
        assert_eq!(n.nearest([60.0, 0.0, 0.0]), Some(([100.0, 0.0, 0.0], 1600.0)));
        (0..65).for_each(|_| n.age());
        assert_eq!(n.iter().count(), 2);
        n.age();
        assert_eq!(n.iter().count(), 0);
    }
}
