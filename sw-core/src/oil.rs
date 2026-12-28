//! The world's oil deposits (the environment manager `game+835240`, its
//! list `+496` and loose octree `+520`; `reference/notes/fish.md` 5 and the
//! note of this port, `reference/notes/oil.md`).
//!
//! * A deposit (40 bytes, `sub_1402242A0`): its place (3 f64), its radius
//!   (f32), the oil in it and the most it held (f32). The host makes them
//!   once, for a new world, from its seed (`sub_14048D1C0`); they are saved
//!   as `env_data/oil_data` and told to clients only in the first blob of
//!   event 65 (its third array, `sub_140716B30`: `u16` count, 36 bytes
//!   each). Nothing fills them again.
//! * A class-59 well head takes oil every tick from the deposit with the
//!   most oil whose sphere holds the bottom of its bore (`sub_1403623D0`);
//!   a deposit found empty there is taken out of the world.

/// One deposit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Deposit {
    pub position: [f64; 3],
    pub radius: f32,
    pub oil: f32,
    pub oil_max: f32,
}

/// The bytes of one deposit in event 65's first blob (`sub_1402218B0`).
const RECORD: usize = 36;
/// The bytes of one meteor (`sub_140221AE0`: pos, vel, scale,
/// tsunami_impact) and of one fallout record (`sub_1402216F0`: pos,
/// radius, rad) before the deposits in that blob.
pub(crate) const METEOR: usize = 24 + 24 + 4 + 1;
pub(crate) const FALLOUT: usize = 24 + 4 + 4;

/// The deposits of a world, in the order of the manager's list.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Oil {
    pub deposits: Vec<Deposit>,
}

/// Where the deposits are in event 65's first blob: the count's place and
/// the end of the records.
fn span(blob: &[u8]) -> Option<(usize, usize)> {
    let count = |at: usize| -> Option<usize> { Some(u16::from_le_bytes(blob.get(at..at + 2)?.try_into().ok()?) as usize) };
    let meteors = count(0)?;
    let fallout_at = 2 + METEOR * meteors;
    let fallout = count(fallout_at)?;
    let oil_at = fallout_at + 2 + FALLOUT * fallout;
    let n = count(oil_at)?;
    let end = oil_at + 2 + RECORD * n;
    (end <= blob.len()).then_some((oil_at, end))
}

impl Oil {
    /// The deposits from event 65's first blob (the meteors and the fallout
    /// records before them skipped); `None` when it does not read.
    pub fn read_blob(blob: &[u8]) -> Option<Oil> {
        let (at, end) = span(blob)?;
        let n = u16::from_le_bytes(blob[at..at + 2].try_into().ok()?) as usize;
        if !(1..=0x8000).contains(&n) {
            return Some(Oil::default());
        }
        let f64_at = |o: usize| f64::from_le_bytes(blob[o..o + 8].try_into().expect("8 bytes"));
        let f32_at = |o: usize| f32::from_le_bytes(blob[o..o + 4].try_into().expect("4 bytes"));
        let deposits = (0..n)
            .map(|i| {
                let o = at + 2 + RECORD * i;
                Deposit { position: [f64_at(o), f64_at(o + 8), f64_at(o + 16)], radius: f32_at(o + 24), oil: f32_at(o + 28), oil_max: f32_at(o + 32) }
            })
            .collect();
        debug_assert!(at + 2 + RECORD * n == end);
        Some(Oil { deposits })
    }

    /// Event 65's first blob with its deposits as they are now; `None` when
    /// the blob does not read.
    pub fn write_blob(&self, blob: &[u8]) -> Option<Vec<u8>> {
        let (at, end) = span(blob)?;
        let mut out = blob[..at].to_vec();
        out.extend((self.deposits.len() as u16).to_le_bytes());
        for d in &self.deposits {
            for v in d.position {
                out.extend(v.to_le_bytes());
            }
            for v in [d.radius, d.oil, d.oil_max] {
                out.extend(v.to_le_bytes());
            }
        }
        out.extend(&blob[end..]);
        Some(out)
    }

    /// The deposits whose boxes (`position +- radius`, bounds included)
    /// hold a point: what the octree query `sub_1406FD650` over the point's
    /// box gives, in the list's order (the octree's own order was not
    /// read).
    fn boxes_at(&self, p: [f64; 3]) -> impl Iterator<Item = usize> + '_ {
        self.deposits.iter().enumerate().filter_map(move |(i, d)| {
            let r = f64::from(d.radius);
            (0..3).all(|k| d.position[k] - r <= p[k] && p[k] <= d.position[k] + r).then_some(i)
        })
    }

    /// A new deposit (`sub_1402242A0`) **[D]**: one whose box holds the
    /// place, within 100 m of it (squared distance below 10000), the
    /// nearest, takes the oil in (its `oil` and `oil_max` both grow);
    /// else it is a deposit of its own, full.
    pub fn add(&mut self, position: [f64; 3], oil: f32, radius: f32) {
        let mut best: Option<(usize, f64)> = None;
        for i in self.boxes_at(position) {
            let d = &self.deposits[i];
            let d2 = (0..3).map(|k| (d.position[k] - position[k]).powi(2)).sum::<f64>();
            if d2 < best.map_or(f64::INFINITY, |b| b.1) && d2 < 10000.0 {
                best = Some((i, d2));
            }
        }
        match best {
            Some((i, _)) => {
                self.deposits[i].oil += oil;
                self.deposits[i].oil_max += oil;
            }
            None => self.deposits.push(Deposit { position, radius, oil, oil_max: oil }),
        }
    }

    /// The deposit a well head draws from at `p` (`sub_1403623D0`, the
    /// query of type 5) **[D]**: of those whose sphere holds the point
    /// (`(f32)(r * r) > d2`, the distance in f64), the one with the most
    /// oil (the first on a tie); one with no oil left found so is taken
    /// out of the world (`sub_1406E4CE0`; the original leaves its freed
    /// entry in the manager's list, here it leaves the list too).
    pub fn at(&mut self, p: [f64; 3]) -> Option<usize> {
        let hits: Vec<usize> = self.boxes_at(p).collect();
        let mut best: Option<usize> = None;
        let mut empty = Vec::new();
        for i in hits {
            let d = &self.deposits[i];
            let d2 = (0..3).map(|k| (d.position[k] - p[k]) * (d.position[k] - p[k])).sum::<f64>();
            if f64::from(d.radius * d.radius) > d2 {
                if d.oil <= 0.0 {
                    empty.push(i);
                } else if best.map_or(true, |b| d.oil > self.deposits[b].oil) {
                    best = Some(i);
                }
            }
        }
        for &i in empty.iter().rev() {
            self.deposits.remove(i);
            best = best.map(|b| if b > i { b - 1 } else { b });
        }
        best
    }

    /// A well head with `room` (its capacity less what its volume holds,
    /// at least 0) draws from a deposit: `min(room * 0.05, oil)`, when it
    /// is more than 0, leaves the deposit. What it drew.
    pub fn draw(&mut self, index: usize, room: f32) -> f32 {
        let Some(d) = self.deposits.get_mut(index) else { return 0.0 };
        let v = (room * 0.050000001).min(d.oil);
        if v > 0.0 {
            d.oil -= v;
            v
        } else {
            0.0
        }
    }

    /// The share past 97 % of its most a deposit holds (the swivel's
    /// blowout, `sub_1403623D0` type 4): `clamp((oil - 0.97 max) / (max -
    /// 0.97 max), 0, 1)`, all f32.
    pub fn pressure(&self, index: usize) -> f32 {
        let Some(d) = self.deposits.get(index) else { return 0.0 };
        let low = d.oil_max * 0.97000003;
        ((d.oil - low) / (d.oil_max - low)).clamp(0.0, 1.0)
    }

    /// A blowout takes one of oil a tick from the deposit.
    pub fn blow(&mut self, index: usize) {
        if let Some(d) = self.deposits.get_mut(index) {
            d.oil -= 1.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn deposit(position: [f64; 3], radius: f32, oil: f32) -> Deposit {
        Deposit { position, radius, oil, oil_max: oil }
    }

    #[test]
    fn the_deposits_read_back_from_the_first_blob_after_meteors_and_fallout() {
        let mut blob = 1u16.to_le_bytes().to_vec();
        blob.extend([7u8; METEOR]);
        blob.extend(2u16.to_le_bytes());
        blob.extend([8u8; 2 * FALLOUT]);
        blob.extend(0u16.to_le_bytes());
        blob.extend([1, 0, 9, 9]);
        let empty = Oil::read_blob(&blob).unwrap();
        assert!(empty.deposits.is_empty());
        let oil = Oil { deposits: vec![deposit([1.0, -300.0, 2.0], 150.0, 50000.0), deposit([3.0, 4.0, 5.0], 100.0, 0.5)] };
        let written = oil.write_blob(&blob).unwrap();
        assert_eq!(written.len(), blob.len() + 2 * RECORD);
        assert_eq!(&written[written.len() - 4..], [1, 0, 9, 9]);
        assert_eq!(Oil::read_blob(&written).unwrap(), oil);
    }

    #[test]
    fn a_well_head_draws_from_the_fullest_deposit_around_it() {
        let mut oil = Oil { deposits: vec![deposit([0.0, -50.0, 0.0], 100.0, 10.0), deposit([30.0, -50.0, 0.0], 100.0, 20.0)] };
        assert_eq!(oil.at([10.0, -60.0, 0.0]), Some(1));
        // Outside both spheres but in the boxes: none.
        assert_eq!(oil.at([90.0, -140.0, 90.0]), None);
        assert_eq!(oil.draw(1, 100.0), 5.0);
        assert_eq!(oil.deposits[1].oil, 15.0);
        // A little left: what is left.
        oil.deposits[1].oil = 2.0;
        assert_eq!(oil.draw(1, 100.0), 2.0);
        // No room: nothing.
        assert_eq!(oil.draw(0, 0.0), 0.0);
        // The empty one is gone once a well head finds it.
        assert_eq!(oil.at([10.0, -60.0, 0.0]), Some(0));
        assert_eq!(oil.deposits.len(), 1);
    }

    #[test]
    fn a_deposit_made_near_another_inside_its_box_joins_it() {
        let mut oil = Oil::default();
        oil.add([0.0, -300.0, 0.0], 40000.0, 100.0);
        oil.add([50.0, -300.0, 50.0], 1000.0, 100.0);
        assert_eq!(oil.deposits, [Deposit { position: [0.0, -300.0, 0.0], radius: 100.0, oil: 41000.0, oil_max: 41000.0 }]);
        // Within the box but 100 m away or more: a deposit of its own.
        oil.add([90.0, -300.0, 90.0], 1000.0, 100.0);
        assert_eq!(oil.deposits.len(), 2);
    }

    #[test]
    fn a_blowout_runs_past_97_percent() {
        let mut oil = Oil { deposits: vec![Deposit { position: [0.0; 3], radius: 1.0, oil: 100.0, oil_max: 100.0 }] };
        assert_eq!(oil.pressure(0), 1.0);
        oil.deposits[0].oil = 97.0;
        assert!(oil.pressure(0) < 0.1);
        oil.blow(0);
        assert_eq!(oil.deposits[0].oil, 96.0);
        assert_eq!(oil.pressure(0), 0.0);
    }
}
