//! The noises that wake what hunts and scare the fish (v1.15.33: the ring
//! `game+767104`, 40 bytes each: where, how far it is heard, its square
//! and its age). Whoever makes one adds it (`sub_14073B320`); the ring's
//! owner drops it after 65 ticks (`sub_1404532C0`), so that a creature,
//! which listens every 64th, hears each once.
//!
//! Heard here: the shells (`sub_1404F01C0`), every impact, an explosion's
//! too, as far as 500 m for each unit of its energy (`sub_1404F2E50`,
//! 0x1404F33B7..0x1404F33F4),
//! the steps (`sub_14043AC90`), jumps (`sub_140447370`) and landings of the
//! characters. Not here: what the parts of vehicles and the tools in a hand
//! make, whose reach is their sound's in the game's own files times how
//! loud they are just then.

use sw_core::hash::HashMap;

/// How far a shell and an impact are heard for a strength of 1.
const REACH: f32 = 500.0;
/// The age at which a noise is over.
const OVER: u32 = 0x40;
/// With more than so many new ones in a tick those near each other for how
/// far they are heard are one.
const CROWD: u32 = 1024;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Noise {
    pub at: [f64; 3],
    pub reach: f32,
    age: u32,
}

#[derive(Debug, Default)]
pub(crate) struct Noises {
    list: Vec<Noise>,
    /// The newest of each place: the cell, and how wide it is.
    places: HashMap<([i64; 3], u32), usize>,
    /// How many of this tick there are.
    new: u32,
}

impl Noises {
    /// Not the original's, which keeps all: of those in the same metre one
    /// that is neither newer nor louder than another is left out. A ship's
    /// magazine throws hundreds of thousands of fragments.
    pub fn make(&mut self, at: [f64; 3], reach: f32) {
        let wide = if self.new < CROWD { 1 } else { (reach * 0.5).clamp(1.0, 1024.0).ceil() as u32 }.next_power_of_two();
        let place = at.map(|v| (v / f64::from(wide)).floor() as i64);
        let one = Noise { at, reach, age: 0 };
        let next = self.list.len();
        let newest = self.places.entry((place, wide)).or_insert(next);
        match self.list.get_mut(*newest) {
            Some(known) if known.age == 0 && known.reach >= reach => return,
            Some(known) if known.reach <= reach => *known = one,
            _ => {
                *newest = next;
                self.list.push(one);
            }
        }
        self.new += 1;
    }

    pub fn shell(&mut self, at: [f64; 3], strength: f32) {
        self.make(at, strength * REACH);
    }

    /// The end of a tick.
    pub fn age(&mut self) {
        self.new = 0;
        let mut went = false;
        for n in &mut self.list {
            n.age += 1;
            went |= n.age > OVER + 1;
        }
        if went {
            let mut left = 0;
            let now: Vec<Option<usize>> = self
                .list
                .iter()
                .map(|n| {
                    let stays = n.age <= OVER + 1;
                    left += usize::from(stays);
                    stays.then(|| left - 1)
                })
                .collect();
            self.list.retain(|n| n.age <= OVER + 1);
            self.places.retain(|_, at| now[*at].is_some_and(|to| {
                *at = to;
                true
            }));
        }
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
        assert!(n.places.is_empty());
    }

    /// What a louder or a newer one in the same metre leaves nothing of is
    /// not kept; the rest is.
    #[test]
    fn one_noise_of_many_in_a_place_is_enough() {
        let mut n = Noises::default();
        let heard = |n: &Noises| n.iter().map(|n| (n.at[0], n.reach, n.age)).collect::<Vec<_>>();
        n.make([1.0, 0.0, 0.0], 5.0);
        n.make([1.5, 0.0, 0.0], 9.0);
        n.make([1.2, 0.0, 0.0], 8.0);
        assert_eq!(heard(&n), [(1.5, 9.0, 0)]);
        n.age();
        n.make([1.7, 0.0, 0.0], 8.0);
        n.make([3.0, 0.0, 0.0], 8.0);
        assert_eq!(heard(&n), [(1.5, 9.0, 1), (1.7, 8.0, 0), (3.0, 8.0, 0)]);
        (0..65).for_each(|_| n.age());
        assert_eq!(heard(&n), [(1.7, 8.0, 65), (3.0, 8.0, 65)]);
        n.make([1.1, 0.0, 0.0], 8.0);
        assert_eq!(heard(&n), [(1.1, 8.0, 0), (3.0, 8.0, 65)]);
        // A magazine's: a square of 200 m full of them.
        let mut many = Noises::default();
        for k in 0..400_000u32 {
            let at = [f64::from(k % 632) * 0.316, 0.0, f64::from(k / 632) * 0.316];
            many.make(at, 10.0 + (k % 7) as f32 * 0.1);
        }
        assert!(many.iter().count() < 4000, "{}", many.iter().count());
        assert!(many.nearest([100.0, 3.0, 100.0]).is_some());
    }
}
