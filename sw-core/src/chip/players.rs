//! What the scripts of all vehicles of one player may take together, of
//! time: not the original's, and with [`Purse`] and [`Drawing`], which are
//! each vehicle's. One document may be cut into hundreds of vehicles, and
//! one player may spawn many: each with a purse of its own they took 175 ms
//! of a tick.
//!
//! Up to [`VEHICLES`] vehicles with scripts are not touched by this: they
//! may take that much by themselves. Of more, those that want little get
//! it, and the others the same each, so that all together are paid for what
//! that many vehicles are. What they take at once has its bound besides,
//! which holds while the vehicles tick side by side.

use std::sync::atomic::{AtomicI64, Ordering::Relaxed};
use std::sync::Arc;

use super::{Drawing, Purse};
use crate::hash::HashMap;
use crate::logic::Logic;

/// So many vehicles' time a player's have together.
const VEHICLES: i64 = 3;

/// What a vehicle has of its player's time.
#[derive(Debug, Clone, Default)]
pub(super) struct Share {
    /// What it is paid, when that is less than another vehicle.
    pay: Option<i64>,
    /// What all of them owe.
    all: Option<Arc<AtomicI64>>,
}

/// It is nothing of what a vehicle is: any two are equal.
impl PartialEq for Share {
    fn eq(&self, _: &Share) -> bool {
        true
    }
}

impl Share {
    /// What it is paid a tick, and what it may owe at once, where a vehicle
    /// by itself has these.
    pub(super) fn of(&self, [pay, burst]: [i64; 2]) -> [i64; 2] {
        self.pay.map_or([pay, burst], |own| [own, burst * own / pay])
    }

    /// Whether all of them may take `more`: those that want little even when
    /// the others have taken all they may at once.
    pub(super) fn has(&self, burst: i64, more: i64) -> bool {
        let most = VEHICLES * burst * if self.pay.is_none() { 2 } else { 1 };
        self.all.as_ref().is_none_or(|all| all.load(Relaxed) + more < most)
    }

    pub(super) fn took(&self, micros: i64) {
        if let Some(all) = &self.all {
            all.fetch_add(micros, Relaxed);
        }
    }
}

/// The most each may have, where all want what `wants` has and there is
/// `whole` for them: whoever wants less leaves the rest to the others.
/// `None` when it is enough for all.
fn level(wants: &mut [i64], whole: i64) -> Option<i64> {
    wants.sort_unstable();
    let mut left = whole;
    for (k, want) in wants.iter().enumerate() {
        let each = left / (wants.len() - k) as i64;
        if *want > each {
            return Some(each.max(1));
        }
        left -= want;
    }
    None
}

/// What one player's vehicles owe for one kind of work, and want.
#[derive(Debug, Default)]
struct Work {
    owed: Arc<AtomicI64>,
    wants: Vec<i64>,
    level: Option<i64>,
}

impl Work {
    fn begin(&mut self, pay: i64) {
        self.level = level(&mut self.wants, VEHICLES * pay);
        // A little more than they are paid themselves: this holds what they
        // take at once, not which of them has its turn.
        let owed = self.owed.load(Relaxed) - VEHICLES * pay * 5 / 4;
        self.owed.store(owed.max(0), Relaxed);
    }

    fn share(&self, wants: i64) -> Share {
        Share { pay: self.level.filter(|level| wants > *level), all: Some(self.owed.clone()) }
    }
}

/// The players with more than [`VEHICLES`] vehicles that have scripts.
#[derive(Debug, Default)]
pub struct Players(HashMap<u64, [Work; 2]>);

impl Players {
    /// How many players' vehicles share their time.
    pub fn sharing(&self) -> usize {
        self.0.len()
    }

    /// Before the vehicles tick: `of` gives whose each is and its logic.
    pub fn begin<V>(&mut self, vehicles: &mut [V], of: impl Fn(&mut V) -> Option<(u64, &mut Logic)>) {
        let guarded = super::LUA_GUARD.load(Relaxed);
        let mut count: HashMap<u64, i64> = HashMap::default();
        for (whose, logic) in vehicles.iter_mut().filter_map(&of) {
            if logic.has_scripts() {
                *count.entry(whose).or_default() += 1;
            }
        }
        count.retain(|_, vehicles| *vehicles > VEHICLES);
        if count.is_empty() && self.0.is_empty() {
            return;
        }
        for work in self.0.values_mut().flatten() {
            work.wants.clear();
        }
        let own = [Purse::of(!guarded)[0], Drawing::PAY];
        let mut many: Vec<(u64, &mut Logic, [i64; 2])> = Vec::new();
        for (whose, logic) in vehicles.iter_mut().filter_map(&of) {
            if !count.contains_key(&whose) {
                if self.0.contains_key(&whose) {
                    shares(logic, Share::default(), Share::default());
                }
            } else if logic.has_scripts() {
                let (purse, pictures) = logic.time_mut();
                let wants = [purse.wants(), pictures.wants()];
                let work = self.0.entry(whose).or_default();
                (0..2).for_each(|k| work[k].wants.push(wants[k]));
                many.push((whose, logic, wants));
            }
        }
        self.0.retain(|whose, _| count.contains_key(whose));
        for works in self.0.values_mut() {
            works.iter_mut().zip(own).for_each(|(work, pay)| work.begin(pay));
        }
        for (whose, logic, wants) in many {
            let [scripts, pictures] = &self.0[&whose];
            shares(logic, scripts.share(wants[0]), pictures.share(wants[1]));
        }
    }
}

fn shares(logic: &mut Logic, scripts: Share, pictures: Share) {
    let (purse, drawing) = logic.time_mut();
    (purse.share, drawing.share) = (scripts, pictures);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn who_wants_little_has_it() {
        let level = |wants: &[i64], whole| super::level(&mut wants.to_vec(), whole);
        assert_eq!([level(&[], 9), level(&[5, 3, 1], 9)], [None, None]);
        assert_eq!([level(&[9, 1, 9], 9), level(&[9; 9], 9), level(&[9; 99], 9)], [Some(4), Some(1), Some(1)]);
    }

    /// 200 vehicles of a player's whose scripts want 5 ms each and one that
    /// wants a little: together they get three vehicles' time, each its part
    /// of it, and the little one all it wants; and there is a bound to what
    /// they take in any one tick.
    #[test]
    fn a_players_vehicles_share_the_time_of_three() {
        let mut work = Work::default();
        let mut purses = vec![Purse::default(); 201];
        let (mut spent, mut runs) = (Vec::new(), vec![0u32; 201]);
        for _ in 0..4000 {
            work.wants = purses.iter().map(Purse::wants).collect();
            work.begin(Purse::PAY);
            let mut took = 0;
            for (k, purse) in purses.iter_mut().enumerate() {
                purse.share = work.share(purse.wants());
                purse.begin(true);
                let cost = if k == 200 { 100 } else { 5_000 };
                if purse.lets() {
                    purse.took(Duration::from_micros(cost));
                    took += cost as i64;
                    runs[k] += 1;
                }
            }
            spent.push(took);
        }
        let mean = spent.iter().sum::<i64>() / 4000;
        assert!((20_000..=24_500).contains(&mean), "{mean} us a tick");
        assert!(spent[0] <= 150_000 && *spent[1..].iter().max().unwrap() <= 77_000, "{:?}", spent.iter().max());
        let (least, most) = (runs[..200].iter().min().unwrap(), runs[..200].iter().max().unwrap());
        assert!(*least > 80 && most - least <= most / 5, "{least} to {most} runs");
        assert!(runs[200] > 3_900, "{} runs of the little one", runs[200]);
    }

    /// Those of three vehicles and fewer are left to themselves.
    #[test]
    fn a_players_few_vehicles_have_their_own_time() {
        use crate::definition::{Catalog, ComponentDefinition};
        let mut catalog = Catalog::empty();
        catalog.insert("scripted", ComponentDefinition { class: 66, script: Some(b"function onTick() end"[..].into()), ..Default::default() });
        let text = "<vehicle><bodies><body><components><c d=\"scripted\"><o r=\"1,0,0,0,1,0,0,0,1\"/></c></components></body></bodies></vehicle>";
        let plan = crate::blueprint::Blueprint::parse(text).unwrap();
        let mut logic: Vec<(u64, Logic)> = [1, 1, 1, 2, 2, 2, 2].map(|whose| (whose, Logic::of(&plan, &mut catalog))).into();
        assert!(logic.iter().all(|(_, logic)| logic.has_scripts()));
        let mut players = Players::default();
        players.begin(&mut logic, |(whose, logic)| Some((*whose, logic)));
        let shared = |logic: &mut Logic| logic.time_mut().0.share.all.is_some();
        assert!(logic.iter_mut().all(|(whose, logic)| shared(logic) == (*whose == 2)));
        // One of the four goes: the others have their own again.
        logic.pop();
        players.begin(&mut logic, |(whose, logic)| Some((*whose, logic)));
        assert!(players.0.is_empty() && !logic.iter_mut().any(|(_, logic)| shared(logic)));
    }
}
