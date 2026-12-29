//! A vehicle's electricity: the electric networks its wires make, the
//! store each tick lends from the batteries, and what a part gets when it
//! asks (`reference/notes/power_fluids_engines.md`, part A).
//!
//! The original keeps an electric slot for every electric node of every
//! component (`c_vehicle_electric_slot`), and joins slots into islands
//! once, when the vehicle is loaded, by the vehicle's wires (links of type
//! 4) and by nothing else: touching components are not joined, and a slot
//! no wire reaches is in no island (`sub_1403DBC10`). Here the slots are
//! one flat list and each network a run of a second list, built once
//! ([`Wiring::of`]); a tick touches nothing else and allocates nothing.
//!
//! Each tick, in step A ([`Grid::begin`], `sub_1403DAC10` /
//! `sub_1403DA9F0`), every network - with those a closed relay joins to it
//! - gets one store: each store slot (a battery, a generator, an
//! alternator, a solar panel, both ends of a diode) lends at most 10 units
//! of what it holds. Every part then takes from that store with
//! [`Grid::consume`] (`sub_140203BB0`) and producers add to it
//! ([`Grid::add`]); after the tick the store is shared back out at its
//! level ([`Grid::end`], `sub_1403DBAA0`). There is no sharing out by
//! demand: a part gets the network's fill level times what it asks.
//!
//! With the game's `infinite_batteries` ([`Grid::infinite`]) every part
//! gets all it asks and nothing is drawn; the stores are lent and paid
//! back all the same, so generators and diodes still fill batteries
//! (`reference/notes/read_drive_logic.md` 3.12: only consume, the power
//! tests and the diode's draw read the setting).

use super::Electricity;
use crate::blueprint::Blueprint;
use crate::definition::{Catalog, CLASS_MICROPROCESSOR};
use crate::logic::connector;
use crate::hash::HashMap;

/// No network, no slot, no partner.
pub const NONE: u32 = u32::MAX;
/// The most a store slot lends to its network's store each tick
/// (0x1409ADE9C).
pub const SHARE: f32 = 10.0;
/// EMP damage at which a slot gives nothing (`(300 - emp) / 300`).
const EMP_FULL: f32 = 300.0;
/// What passes a diode at most each tick (`sub_1403132A0`, type 6).
pub const DIODE_MOST: f32 = 0.01;
/// The class of the electric parts, and of the modular engine.
const CLASS_ELECTRIC: u32 = 31;
const CLASS_MODULAR: u32 = 52;
/// What a node of electricity is (`LogicNode::kind`).
pub const ELECTRIC_NODE: u32 = 4;

/// Every vehicle read from now on has the game's `infinite_batteries`:
/// for a server whose owner wants parts to work whether or not their
/// wires are worked out (`--free-power`, the admin's `?power`).
pub static FREE_POWER: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// An electric slot (72 bytes in the original; what of it counts here).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ESlot {
    /// Its network in [`Grid`]: [`NONE`] for a slot no wire reaches.
    pub net: u32,
    /// EMP damage (`+40`); 0 here, as nothing deals any.
    pub emp: i32,
    /// Whether it lends to and is paid back from its network's store
    /// (`+56`).
    pub store: bool,
    /// The slot a closed relay or breaker joins it to (`+48`).
    pub partner: u32,
    /// How full it is, 0 to 1, and how much it holds when full (`+64`,
    /// `+68`): what a vehicle's state has of the slot.
    pub p_charge: f32,
    pub p_capacity: f32,
}

impl Default for ESlot {
    fn default() -> ESlot {
        ESlot { net: NONE, emp: 0, store: false, partner: NONE, p_charge: 0.0, p_capacity: 0.0 }
    }
}

/// The store of a network during a tick (`E+24`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Store {
    pub capacity: f32,
    pub charge: f32,
}

/// A network of this vehicle that a connection joins to one of another
/// vehicle for the tick (`reference/notes/joints.md`, 4.4: connected
/// electric connectors and hardpoints are relay partners, and the islands
/// on both sides share one store). The store both share is lent and paid
/// back by whoever holds the connection ([`Grid::lend`], [`Grid::repay`]);
/// in this vehicle's tick it stands in for what the network's own store
/// slots would lend, and what the tick left of it is written back here.
/// Nothing of it is rebuilt: the list is filled before the vehicles tick
/// and emptied after.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Foreign {
    pub net: u32,
    pub store: Store,
}

/// The electric slots and networks of one vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Grid {
    /// Networks joined to another vehicle's this tick ([`Foreign`]).
    pub foreign: Vec<Foreign>,
    pub slots: Vec<ESlot>,
    /// Each network's slots: a run of `members`, in the order the wires
    /// put them in.
    runs: Vec<(u32, u32)>,
    members: Vec<u32>,
    /// Each network's own store, and which network's store it uses this
    /// tick ([`NONE`] between ticks; another network's when a relay joins
    /// them, `E+32`).
    stores: Vec<Store>,
    store_of: Vec<u32>,
    /// Each network's fill level as of step A (`slot+60`), the same for
    /// every slot of it.
    ratio: Vec<f32>,
    /// Room for the walk over relays.
    queue: Vec<u32>,
    /// The game's `infinite_batteries`.
    pub infinite: bool,
    /// Between [`Grid::begin`] and [`Grid::end`].
    active: bool,
}

impl Grid {
    /// How many networks the wires made.
    pub fn nets(&self) -> usize {
        self.runs.len()
    }

    /// Whether the vehicle has any store slot: without, nothing of this
    /// runs.
    pub fn has_stores(&self) -> bool {
        self.slots.iter().any(|s| s.store && s.net != NONE)
    }

    /// The slots of a network.
    pub fn members(&self, net: u32) -> &[u32] {
        let (first, count) = self.runs[net as usize];
        &self.members[first as usize..(first + count) as usize]
    }

    /// Adds a slot, in no network yet; its index.
    pub fn add_slot(&mut self, store: bool, p_charge: f32, p_capacity: f32) -> u32 {
        self.slots.push(ESlot { store, p_charge, p_capacity, ..ESlot::default() });
        self.slots.len() as u32 - 1
    }

    /// Joins slots by wires, each a pair of slot indices, as the loader
    /// does (`sub_1403DBC10`): the first network that has either end
    /// takes both; a second one that has the other end is emptied into
    /// it and goes; with neither, a new network. Called once, with all
    /// the wires.
    pub fn wire(&mut self, wires: &[(u32, u32)]) {
        let mut nets: Vec<Option<Vec<u32>>> = Vec::new();
        let mut of: Vec<u32> = vec![NONE; self.slots.len()];
        for &(a, b) in wires {
            let (na, nb) = (of[a as usize], of[b as usize]);
            match (na, nb) {
                (NONE, NONE) => {
                    let mut net = vec![a];
                    if b != a {
                        net.push(b);
                    }
                    for s in &net {
                        of[*s as usize] = nets.len() as u32;
                    }
                    nets.push(Some(net));
                }
                (n, NONE) | (NONE, n) => {
                    let other = if n == na { b } else { a };
                    of[other as usize] = n;
                    nets[n as usize].as_mut().expect("a network in use").push(other);
                }
                (x, y) if x == y => {}
                (x, y) => {
                    let (keep, gone) = (x.min(y), x.max(y));
                    let moved = nets[gone as usize].take().expect("a network in use");
                    for s in &moved {
                        of[*s as usize] = keep;
                    }
                    nets[keep as usize].as_mut().expect("a network in use").extend(moved);
                }
            }
        }
        self.runs.clear();
        self.members.clear();
        for net in nets.into_iter().flatten() {
            let index = self.runs.len() as u32;
            self.runs.push((self.members.len() as u32, net.len() as u32));
            for s in net {
                self.slots[s as usize].net = index;
                self.members.push(s);
            }
        }
        let n = self.runs.len();
        self.stores = vec![Store::default(); n];
        self.store_of = vec![NONE; n];
        self.ratio = vec![0.0; n];
        self.queue = Vec::with_capacity(n);
    }

    /// Step A: every network's store is made from its store slots and
    /// those of the networks closed relays join to it; each slot lends at
    /// most [`SHARE`] at its own level (`sub_1403DAC10`). Then every
    /// network's level (`sub_1403DA9F0`).
    pub fn begin(&mut self) {
        if self.runs.is_empty() {
            return;
        }
        self.active = true;
        for e in 0..self.runs.len() {
            if self.store_of[e] != NONE {
                continue;
            }
            self.store_of[e] = e as u32;
            let mut store = Store::default();
            self.queue.clear();
            self.queue.push(e as u32);
            let mut next = 0;
            while let Some(&t) = self.queue.get(next) {
                next += 1;
                // A network joined to another vehicle's brings the store
                // both share instead of lending from its own slots.
                let mut foreign = false;
                for f in self.foreign.iter().filter(|f| f.net == t) {
                    foreign = true;
                    store.capacity += f.store.capacity;
                    store.charge += f.store.charge;
                }
                let (first, count) = self.runs[t as usize];
                for &s in &self.members[first as usize..(first + count) as usize] {
                    let slot = self.slots[s as usize];
                    if slot.partner != NONE {
                        let there = self.slots[slot.partner as usize].net;
                        if there != NONE && self.store_of[there as usize] == NONE {
                            self.store_of[there as usize] = e as u32;
                            self.queue.push(there);
                        }
                    }
                    // Every store slot lends, one without capacity too
                    // (no `p_cap > 0` test in `sub_1403DAC10`): it lends
                    // nothing and its `p` becomes no number, which the
                    // pay-back's `maxss` turns into 0.
                    if slot.store && !foreign {
                        let c = slot.p_capacity.min(SHARE);
                        store.capacity += c;
                        store.charge += c * slot.p_charge;
                        let slot = &mut self.slots[s as usize];
                        slot.p_charge -= c * slot.p_charge / slot.p_capacity;
                    }
                }
            }
            self.stores[e] = store;
        }
        for e in 0..self.runs.len() {
            let store = self.stores[self.store_of[e] as usize];
            self.ratio[e] = if store.capacity > 0.0 { store.charge / store.capacity } else { 0.0 };
        }
    }

    /// After the tick: every store slot is paid back its share at the
    /// level its store has come to, kept within 0 and 1; what generators
    /// made beyond that is lost (`sub_1403DBAA0`).
    pub fn end(&mut self) {
        if !self.active {
            return;
        }
        self.active = false;
        // What the tick left of a shared store, at the level of the store
        // its network used.
        for f in &mut self.foreign {
            let store = self.stores[self.store_of[f.net as usize] as usize];
            if store.capacity > 0.0 {
                f.store.charge = f.store.capacity * store.charge / store.capacity;
            }
        }
        for e in 0..self.runs.len() {
            let store = self.stores[self.store_of[e] as usize];
            self.store_of[e] = NONE;
            // A joined network's slots are paid back by whoever lent.
            if self.foreign.iter().any(|f| f.net == e as u32) {
                continue;
            }
            // `p += (charge / cap) * min(p_cap, 10) / p_cap`, then `maxss
            // 0`, `minss 1` (`sub_1403DBAA0`): what is no number is 0.
            let r = store.charge / store.capacity;
            let (first, count) = self.runs[e];
            for &s in &self.members[first as usize..(first + count) as usize] {
                let slot = &mut self.slots[s as usize];
                if slot.store {
                    slot.p_charge = (slot.p_charge + r * slot.p_capacity.min(SHARE) / slot.p_capacity).max(0.0).min(1.0);
                }
            }
        }
    }

    /// What a slot gives of what is asked of it, without drawing: its
    /// network's level as of the last step A (`slot+60`, which the slot
    /// keeps between ticks), less for EMP damage (the power test of
    /// clutches, gearboxes and joints). 1 with infinite batteries, 0 for a
    /// slot in no network.
    pub fn level(&self, slot: u32) -> f32 {
        if self.infinite {
            return 1.0;
        }
        let Some(s) = self.slots.get(slot as usize) else { return 0.0 };
        if s.net == NONE {
            return 0.0;
        }
        ((EMP_FULL - s.emp as f32) / EMP_FULL).max(0.0) * self.ratio[s.net as usize]
    }

    /// The store a network uses: its own between ticks, as the last step A
    /// left it, or the one a relay joins it to in a tick.
    fn root(&self, net: u32) -> usize {
        match self.store_of[net as usize] {
            NONE => net as usize,
            root => root as usize,
        }
    }

    /// Asks a slot for `amount`; the share of it that was there
    /// (`sub_140203BB0`): the network's level times the amount, as long as
    /// its store holds that much. Parts that ask first are served first
    /// only when the store runs dry.
    ///
    /// The original does not look at the amount's sign: `taken =
    /// fminf(charge, level * amount)`, `charge -= taken`. A negative
    /// amount - an electric pump whose `max_force_scale` is below 0 asks
    /// `0.001 * scale` - takes a negative share and so adds the network's
    /// level to its store every tick: the players' infinite generator,
    /// kept as the original's. Only an amount of 0 is answered 0 here,
    /// where the original divides 0 by 0.
    pub fn consume(&mut self, slot: u32, amount: f32) -> f32 {
        if self.infinite {
            return 1.0;
        }
        let net = self.slots.get(slot as usize).map_or(NONE, |s| s.net);
        if net == NONE || amount == 0.0 {
            return 0.0;
        }
        let avail = self.level(slot);
        let root = self.root(net);
        let store = &mut self.stores[root];
        let taken = store.charge.min(avail * amount);
        store.charge -= taken;
        taken / amount
    }

    /// Adds what a producer made to its slot's network, without limit.
    pub fn add(&mut self, slot: u32, amount: f32) {
        if !self.active {
            return;
        }
        if let Some(s) = self.slots.get(slot as usize).filter(|s| s.net != NONE) {
            let root = self.store_of[s.net as usize];
            self.stores[root as usize].charge += amount;
        }
    }

    /// A relay or breaker closes (`a` and `b` become partners) or opens.
    pub fn relay(&mut self, a: u32, b: u32, closed: bool) {
        if a == NONE || b == NONE {
            return;
        }
        let (pa, pb) = if closed { (b, a) } else { (NONE, NONE) };
        self.slots[a as usize].partner = pa;
        self.slots[b as usize].partner = pb;
    }

    /// One slot alone again (a rope hook's `+472 = 0`, `sub_1402C7010`).
    pub fn unpartner(&mut self, a: u32) {
        if let Some(s) = self.slots.get_mut(a as usize) {
            s.partner = NONE;
        }
    }

    /// Whether a slot has a partner (`slot+48 != 0`).
    pub fn has_partner(&self, a: u32) -> bool {
        self.slots.get(a as usize).is_some_and(|s| s.partner != NONE)
    }

    /// A diode's tick (type 6, `sub_1403132A0` 0x140313DBF..): `x = min(0.01,
    /// 1 - level_b, level_a)` passes from the network of `a` into that of
    /// `b`, as far as `a`'s store holds it; with infinite batteries `x`
    /// passes and nothing is drawn from `a`.
    pub fn diode(&mut self, a: u32, b: u32) {
        if !self.active || a == NONE || b == NONE {
            return;
        }
        let (na, nb) = (self.slots[a as usize].net, self.slots[b as usize].net);
        if na == NONE || nb == NONE {
            return;
        }
        let (ra, rb) = (self.ratio[na as usize], self.ratio[nb as usize]);
        let x = DIODE_MOST.min(1.0 - rb).min(ra);
        let passed = if self.infinite {
            x
        } else {
            let emp = ((EMP_FULL - self.slots[a as usize].emp as f32) / EMP_FULL).max(0.0);
            let from = self.root(na);
            let taken = self.stores[from].charge.min(ra * emp * x);
            self.stores[from].charge -= taken;
            // What arrives is `(taken / x) * x` (0x140313E6A, 0x140313E7F),
            // as the original rounds it; nothing for `x` of 0.
            taken / x * x
        };
        if passed > 0.0 {
            let to = self.root(nb);
            self.stores[to].charge += passed;
        }
    }

    /// The store a slot's network uses this tick (for tests and prints).
    pub fn store(&self, slot: u32) -> Option<Store> {
        let net = self.slots.get(slot as usize)?.net;
        (net != NONE && self.active).then(|| self.stores[self.store_of[net as usize] as usize])
    }

    /// The network of a slot ([`NONE`] for none).
    pub fn net_of(&self, slot: u32) -> u32 {
        self.slots.get(slot as usize).map_or(NONE, |s| s.net)
    }

    /// What a slot's network was at in the last step A, less for EMP
    /// damage, also between ticks (`slot+60`, which the original keeps):
    /// whether a magnet has power (`sub_1402E6C20`). 1 with infinite
    /// batteries.
    pub fn held_level(&self, slot: u32) -> f32 {
        if self.infinite {
            return 1.0;
        }
        let Some(s) = self.slots.get(slot as usize).filter(|s| s.net != NONE) else { return 0.0 };
        ((EMP_FULL - s.emp as f32) / EMP_FULL).max(0.0) * self.ratio.get(s.net as usize).copied().unwrap_or(0.0)
    }

    /// What the store slots of a network lend for a tick, taken from them
    /// as step A takes it ([`Grid::begin`]): for a store a connection
    /// shares with another vehicle's network ([`Foreign`]).
    pub fn lend(&mut self, net: u32) -> Store {
        let mut store = Store::default();
        if self.infinite || net as usize >= self.runs.len() {
            return store;
        }
        let (first, count) = self.runs[net as usize];
        for &s in &self.members[first as usize..(first + count) as usize] {
            let slot = &mut self.slots[s as usize];
            if slot.store && slot.p_capacity > 0.0 {
                let c = slot.p_capacity.min(SHARE);
                store.capacity += c;
                store.charge += c * slot.p_charge;
                slot.p_charge -= c * slot.p_charge / slot.p_capacity;
            }
        }
        store
    }

    /// Pays a network's store slots back what [`Grid::lend`] took, at the
    /// level `ratio` the shared store came to ([`Grid::end`]).
    pub fn repay(&mut self, net: u32, ratio: f32) {
        if self.infinite || net as usize >= self.runs.len() {
            return;
        }
        let (first, count) = self.runs[net as usize];
        for &s in &self.members[first as usize..(first + count) as usize] {
            let slot = &mut self.slots[s as usize];
            if slot.store && slot.p_capacity > 0.0 {
                slot.p_charge = (slot.p_charge + ratio * slot.p_capacity.min(SHARE) / slot.p_capacity).clamp(0.0, 1.0);
            }
        }
    }
}

/// One slot of a [`Grid`], for a part's tick that asks through
/// [`Electricity`].
pub struct Tap<'a> {
    pub grid: &'a mut Grid,
    pub slot: u32,
}

impl Electricity for Tap<'_> {
    fn consume(&mut self, amount: f32) -> f32 {
        self.grid.consume(self.slot, amount)
    }
}

/// A generator's take of its own speed (class 31 type 1, the modular
/// alternator likewise): at most a quarter of it a tick, all of that from
/// 140 turns a second (0x1409AE038). `scale` is `electric_magnitude *
/// force_emitter_max_force * 0.1` (an alternator has another 0.1 in it).
/// Returns the charge it makes and what is left of the speed.
pub fn generate(scale: f32, rps: f32, damaged: bool) -> (f32, f32) {
    let k = (rps.abs() / 560.0).min(0.25);
    let charge = if damaged { 0.0 } else { scale * rps.abs() * k };
    (charge, (1.0 - k) * rps)
}

/// What a solar panel makes in a tick (type 5, `sub_1403132A0`
/// 0x1403139C0..0x140313D9D): `voxels` its size, `facing` its normal (its
/// +y, -y when its y is mirrored) and `sun` the direction the sunlight
/// goes, from the sun ([`sun`]), both in the world; `rain` and `fog` the
/// weather's at the body (`sub_1401D81F0` `out[1]`, `out[2]`, faded with
/// height), `shade` the planets' shadow (`sub_1401D6BF0`).
pub fn solar(voxels: f32, facing: [f32; 3], sun: [f32; 3], rain: f32, fog: f32, shade: f32) -> f32 {
    let lit = super::bounded(-super::dot(sun, facing), 0.0, 1.0);
    (1.0 - rain) * (1.0 - fog) * ((1.0 - shade) * lit * 0.0001) * voxels * 0.5
}

/// The direction the sunlight goes at a time of day, `day` 0 to 1 from
/// midnight (`sub_1401D6390`): `(0, -sin 2, cos 2)` turned right-handed by
/// `2 pi (day - 0.5)` about `(0, -0.5, 1)` made one long; at noon
/// `(0, -0.909, -0.416)`, from high in the sky. The argument is the
/// fraction of the day [D]: `xmm0 = (f32)CL+8 / (f32)(u32)(i64)(f32)(3600
/// * day_length)` at 0x140313C14..0x140313C46 (and again for the shadow,
/// 0x140313C84..).
pub fn sun(day: f32) -> [f32; 3] {
    let axis = super::unit([0.0, -0.5, 1.0]);
    let turn = (day - 0.5) * std::f32::consts::PI;
    super::turned([0.0, -(2.0f32).sin(), (2.0f32).cos()], axis, turn + turn)
}

/// The places of the two bodies that can stand between a point and the
/// sun - the earth's and the moon's centres, as the world has them around
/// the point (`sub_1401D66A0`, read [D]). Below 128 km the earth's lies
/// 227 535 m under the sea's level - or, at `x` of 100 km and more, the
/// moon's under the point and the earth's a million metres off - and the
/// other body is toward `(100 km, 128 km)` from the point; above it both
/// go round that place by the point's angle about it.
pub fn planets(at: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    // Function statics: `(100000, 128000)` (0x1401D67C3) and the first
    // double of 0x1409AF280, 200000.
    const CENTRE: (f32, f32) = (100_000.0, 128_000.0);
    const SPLIT: f64 = 200_000.0;
    let (x, y) = (at[0], at[1]);
    let dx = x as f32 - CENTRE.0;
    let dy = y as f32 - CENTRE.1;
    let r = (dy * dy + dx * dx).sqrt();
    let (ux, uy) = (dx / r, dy / r);
    let (near, far, share, across, along): (f64, f64, f32, f64, f64);
    if y >= 128_000.0 {
        let turn = angle_between([ux, uy], [-1.0, 0.0]).abs();
        share = turn / std::f32::consts::PI;
        let (s, c) = (-turn).sin_cos();
        near = f64::from(share) * 1_000_000.0 + 355_535.0;
        far = (1.0 - f64::from(share)) * 1_000_000.0 + 234_100.0;
        across = f64::from(c * 0.0 - s + 0.0);
        along = f64::from(s * 0.0 + c + 0.0);
    } else {
        let (mut n, mut f) = (y + 227_535.0, y + 186_100.0 - 80_000.0);
        if SPLIT * 0.5 <= x {
            share = 1.0;
            n += 1_000_000.0;
            along = -1.0;
        } else {
            share = 0.0;
            f += 1_000_000.0;
            along = 1.0;
        }
        (near, far, across) = (n, f, 0.0);
    }
    let (px, py) = if r >= 100_000.0 {
        (f64::from(ux * 200.0 * 1000.0 * 0.5 + CENTRE.0), f64::from(uy * 200.0 * 1000.0 * 0.5 + CENTRE.1))
    } else {
        (x, y)
    };
    let back = -near;
    let (ax, ay, az) = (back * across + x, back * along + y, back * 0.0 + at[2]);
    let (bx, by, bz) = (across * far + x, along * far + y, far * 0.0 + at[2]);
    let k = f64::from(share);
    let one = ((back * across + px - ax) * k + ax, (back * along + py - ay) * k + ay, (az - az) * k + az);
    let rest = f64::from(1.0 - share);
    let two = ((across * far + px - bx) * rest + bx, (along * far + py - by) * rest + by, (bz - bz) * rest + bz);
    ([one.0, one.1, one.2], [two.0, two.1, two.2])
}

/// The signed angle that turns `a` onto `b`, both one long
/// (`sub_1400C83C0`): `acos` of their product bounded to -1..1, with the
/// sign whose turn lands nearer to `b`.
fn angle_between(a: [f32; 2], b: [f32; 2]) -> f32 {
    let mut d = a[1] * b[1] + a[0] * b[0];
    d = if d > -1.0 { if d >= 1.0 { 1.0 } else { d } } else { -1.0 };
    let turn = d.acos();
    let (s, c) = (turn.sin(), turn.cos());
    let back = -turn;
    let (s2, c2) = (back.sin(), back.cos());
    let miss_back = (b[0] - (a[0] * c2 - a[1] * s2)).abs() + (b[1] - (a[0] * s2 + a[1] * c2)).abs();
    let miss = (b[0] - (a[0] * c - a[1] * s)).abs() + (b[1] - (a[0] * s + a[1] * c)).abs();
    if miss_back <= miss {
        back
    } else {
        turn
    }
}

/// How much of the sunlight the earth and the moon take from a point
/// (`sub_1401D6BF0`, read [D]), 0 to 1: for each, how deep the way from the
/// point toward the sun - 37 449 100 m long - passes into it, over its
/// last hundredth (radii 227 535 and 186 100 m), the larger of the two.
/// At night on the earth's surface that way goes through the earth: 1.
pub fn shade(at: [f64; 3], sun: [f32; 3]) -> f32 {
    const REACH: f64 = 37_449_100.0;
    let (earth, moon) = planets(at);
    let way = [0, 1, 2].map(|i| at[i] - f64::from(sun[i]) * REACH - at[i]);
    let dir = way.map(|w| w / REACH);
    let into = |c: [f64; 3], radius: f64, edge: f64| {
        let mut t = (((c[1] - at[1]) * dir[1] + (c[0] - at[0]) * dir[0] + (c[2] - at[2]) * dir[2]) / REACH) as f32;
        t = if t > 0.0 { if t >= 1.0 { 1.0 } else { t } } else { 0.0 };
        let t = f64::from(t);
        let d = ((c[1] - (t * way[1] + at[1])).powi(2) + (c[0] - (t * way[0] + at[0])).powi(2) + (c[2] - (t * way[2] + at[2])).powi(2)).sqrt();
        let k = (radius - d) / edge;
        if k > 0.0 { if k >= 1.0 { 1.0 } else { k } } else { 0.0 }
    };
    into(earth, 227_535.0, 2_275.35).max(into(moon, 186_100.0, 1_861.0)) as f32
}

/// The electric slots of a vehicle, and which belong to which component,
/// as built from its plan.
#[derive(Debug, Clone, Default)]
pub struct Wiring {
    pub grid: Grid,
    /// The first slot of each component that has any, and how many: one
    /// for each of its electric nodes, in their order.
    of: HashMap<(usize, usize), (u32, u32)>,
}

impl Wiring {
    /// The slots of each component, by body: (body, first slot, count).
    pub fn slots_by_body(&self) -> Vec<(u32, u32, u32)> {
        let mut v: Vec<(u32, u32, u32)> = self.of.iter().map(|(&(b, _), &(first, n))| (b as u32, first, n)).collect();
        v.sort_unstable();
        v
    }

    /// Every electric node of every component gets a slot; the class says
    /// which are stores and what they start with (`sub_140312F60`,
    /// `sub_140353F10`); the vehicle's wires join them.
    pub fn of(plan: &Blueprint, catalog: &mut Catalog) -> Wiring {
        let mut wiring = Wiring::default();
        let grid = &mut wiring.grid;
        // (voxel) -> slot, and whether its component is at that voxel.
        let mut at: HashMap<[i32; 3], (u32, bool)> = HashMap::default();
        for (b, body) in plan.bodies.iter().enumerate() {
            for (c, component) in body.components.iter().enumerate() {
                let Ok(definition) = catalog.get(&component.definition) else { continue };
                if definition.class == CLASS_MICROPROCESSOR {
                    continue;
                }
                let first = grid.slots.len() as u32;
                let drive = &definition.drive;
                let voxels = definition.voxels.len() as f32;
                for (k, node) in definition.nodes.iter().filter(|n| n.kind == ELECTRIC_NODE).enumerate() {
                    let (store, charge, capacity) = match (definition.class, drive.electric_type, definition.engine_module_type) {
                        // A generator, battery, solar panel, diode.
                        (CLASS_ELECTRIC, 1, _) => (true, 0.0, 0.1 * voxels),
                        (CLASS_ELECTRIC, 2, _) if k == 0 => {
                            let charge = plan.drive(b, c).spawn_charge.unwrap_or(1.0);
                            (true, charge, drive.electric_charge_capacity)
                        }
                        (CLASS_ELECTRIC, 5 | 6, _) => (true, 0.0, 0.01),
                        // The alternator of a modular engine: a store of a
                        // tenth a voxel, as a generator (`sub_140353F10`
                        // case 5; the recorded tractor's 0.1). Its starter
                        // and temperature sensor are given no capacity.
                        (CLASS_MODULAR, _, 5) => (true, 0.0, 0.1 * voxels),
                        // A hardpoint attachment: a store of 300, full when
                        // made (`sub_1402E31A0` sets the store flag for
                        // type 8, the reset `sub_1402E3580` charge 1 and
                        // capacity 300).
                        (connector::CLASS_CONNECTOR, _, _) if k == 0 && definition.connector.connector_type == connector::types::HARDPOINT_ATTACHMENT => {
                            (true, 1.0, connector::ATTACHMENT_STORE)
                        }
                        _ => (false, 0.0, 0.0),
                    };
                    let slot = grid.add_slot(store, charge, capacity);
                    let voxel = component.place(node.position);
                    let here = definition.voxels.iter().any(|v| component.place(v.position) == voxel);
                    match at.get(&voxel) {
                        Some((_, true)) => {}
                        Some(_) if !here => {}
                        _ => {
                            at.insert(voxel, (slot, here));
                        }
                    }
                }
                let count = grid.slots.len() as u32 - first;
                if count > 0 {
                    wiring.of.insert((b, c), (first, count));
                }
            }
        }
        let wires: Vec<(u32, u32)> = plan
            .links
            .iter()
            .filter(|l| l.kind == ELECTRIC_NODE)
            .filter_map(|l| Some((at.get(&l.from)?.0, at.get(&l.to)?.0)))
            .collect();
        grid.wire(&wires);
        wiring
    }

    /// The `k`-th electric slot of a component; [`NONE`] when it has no
    /// such node.
    pub fn slot(&self, body: usize, component: usize, k: u32) -> u32 {
        self.of.get(&(body, component)).filter(|(_, count)| k < *count).map_or(NONE, |(first, _)| first + k)
    }
}

/// An electric slot as a vehicle's state has it after its first four
/// bytes: `emp`, `p_charge`, `p_capacity`.
pub fn write_slot(state: &mut [u8], at: usize, slot: Option<&ESlot>) {
    let Some(slot) = slot else { return };
    let Some(place) = state.get_mut(at + 4..at + 16) else { return };
    place[0..4].copy_from_slice(&slot.emp.to_le_bytes());
    place[4..8].copy_from_slice(&slot.p_charge.to_le_bytes());
    place[8..12].copy_from_slice(&slot.p_capacity.to_le_bytes());
}

/// The other way about: the slot as a state has it.
pub fn read_slot(state: &[u8], at: usize, slot: Option<&mut ESlot>) {
    let (Some(slot), Some(place)) = (slot, state.get(at + 4..at + 16)) else { return };
    slot.emp = crate::state::i32_at(place, 0);
    slot.p_charge = crate::state::f32_at(place, 4);
    slot.p_capacity = crate::state::f32_at(place, 8);
}

#[cfg(test)]
mod tests {
    use super::super::motor::{self, MotorParams, MotorState};
    use super::super::torque::Net;
    use super::*;

    const MOTOR_SMALL: MotorParams = MotorParams { max_force: 2.0, magnitude: 1.2 };
    const BATTERY_SMALL: f32 = 1600.0;

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-6
    }

    /// A battery of `charge` wired to a motor; the motor's slot second.
    fn battery_and_motor(charge: f32) -> Grid {
        let mut grid = Grid::default();
        grid.add_slot(true, charge, BATTERY_SMALL);
        grid.add_slot(false, 0.0, 0.0);
        grid.wire(&[(0, 1)]);
        grid
    }

    /// One tick of a motor from rest on its own island, its electricity
    /// from `grid`'s slot 1; the speed the motor proposes to its island.
    fn motor_tick(grid: &mut Grid, motor: &mut MotorState, net: &mut Net) -> f32 {
        net.solve();
        grid.begin();
        motor::tick(&MOTOR_SMALL, motor, 1.0, false, &mut net.slots[0], &mut Tap { grid, slot: 1 });
        grid.end();
        net.slots[0].demand
    }

    #[test]
    fn a_small_battery_runs_a_small_motor_as_the_note_works_out() {
        // D.1, 1: the motor wants 2 * 1.2 * 2 * 0.1 = 0.48 the first tick,
        // gets all of it; the battery is at 1 - 0.48 / 1600 after.
        let mut grid = battery_and_motor(1.0);
        let (mut motor, mut net) = (MotorState::default(), Net::new(&[0], 1));
        net.solve();
        grid.begin();
        // Lent: the store is 10 units at the battery's level.
        assert_eq!(grid.store(0), Some(Store { capacity: 10.0, charge: 10.0 }));
        assert!(close(grid.slots[0].p_charge, 0.99375) && grid.level(1) == 1.0);
        motor::tick(&MOTOR_SMALL, &mut motor, 1.0, false, &mut net.slots[0], &mut Tap { grid: &mut grid, slot: 1 });
        assert!(close(grid.store(0).unwrap().charge, 9.52), "{:?}", grid.store(0));
        grid.end();
        assert!(close(grid.slots[0].p_charge, 1.0 - 0.48 / 1600.0), "{}", grid.slots[0].p_charge);
        assert!(close(net.slots[0].demand, 2.0 * 0.995));
        eprintln!("physics: battery_small + motor_small after one tick: battery {:.6} (note 0.9997), motor {:.4} rps", grid.slots[0].p_charge, net.slots[0].demand);
        // D.1, 2: half full, the motor gets half of what it asks.
        let mut grid = battery_and_motor(0.5);
        let (mut motor, mut net) = (MotorState::default(), Net::new(&[0], 1));
        assert!(close(motor_tick(&mut grid, &mut motor, &mut net), 1.0 * 0.995));
        // D.1, 6: unwired, it does not move; with infinite batteries it
        // does.
        let mut grid = Grid::default();
        grid.add_slot(false, 0.0, 0.0);
        grid.wire(&[]);
        let tick = |grid: &mut Grid| {
            let (mut motor, mut net) = (MotorState::default(), Net::new(&[0], 1));
            net.solve();
            grid.begin();
            motor::tick(&MOTOR_SMALL, &mut motor, 1.0, false, &mut net.slots[0], &mut Tap { grid: &mut *grid, slot: 0 });
            grid.end();
            net.slots[0].demand
        };
        assert_eq!(tick(&mut grid), 0.0);
        grid.infinite = true;
        assert!(close(tick(&mut grid), 2.0 * 0.995));
    }

    #[test]
    fn two_batteries_on_one_wire_even_out() {
        // D.1, 3: 5 units move the first tick; after that the difference
        // shrinks by 1 - 10/1600 a tick.
        let mut grid = Grid::default();
        grid.add_slot(true, 1.0, BATTERY_SMALL);
        grid.add_slot(true, 0.0, BATTERY_SMALL);
        grid.wire(&[(0, 1)]);
        grid.begin();
        grid.end();
        let (a, b) = (grid.slots[0].p_charge, grid.slots[1].p_charge);
        eprintln!("physics: two battery_small at 1 and 0 after one tick: {a:.6} / {b:.6} (note 0.996875 / 0.003125)");
        assert!(close(a, 0.996875) && close(b, 0.003125), "{a} {b}");
        let before = a - b;
        grid.begin();
        grid.end();
        let after = grid.slots[0].p_charge - grid.slots[1].p_charge;
        assert!((after / before - (1.0 - 10.0 / 1600.0)).abs() < 1e-5, "{}", after / before);
        // The sum stays what it was.
        assert!(close(grid.slots[0].p_charge + grid.slots[1].p_charge, 1.0));
    }

    #[test]
    fn a_generator_charges_at_the_rate_the_note_gives() {
        // D.1, 4: generator_medium (0.75, 30) at 10 rps.
        let (charge, rps) = generate(0.75 * 30.0 * 0.1, 10.0, false);
        eprintln!("physics: generator_medium at 10 rps: {charge:.4} a tick (note 0.4018), speed to {rps:.4}");
        assert!((charge - 0.75 * 30.0 * 0.1 * 10.0 * (10.0 / 560.0)).abs() < 1e-6 && (charge - 0.4018).abs() < 1e-4);
        assert!(close(rps, 10.0 * (1.0 - 10.0 / 560.0)));
        assert_eq!(generate(1.0, 1000.0, false).1, 750.0);
        // Into a battery that is half full, through the generator's own
        // store slot (2.7, empty): what is held in all grows by the charge.
        let mut grid = Grid::default();
        grid.add_slot(true, 0.5, BATTERY_SMALL);
        grid.add_slot(true, 0.0, 0.1 * 27.0);
        grid.wire(&[(0, 1)]);
        grid.begin();
        grid.add(1, charge);
        grid.end();
        let held = grid.slots[0].p_charge * BATTERY_SMALL + grid.slots[1].p_charge * 2.7;
        assert!((held - (0.5 * BATTERY_SMALL + charge)).abs() < 1e-3, "{held} {:?}", grid.slots);
    }

    #[test]
    fn a_relay_joins_stores_and_a_diode_passes_a_trickle() {
        // D.1, 5: a full battery on one side, an empty one on the other.
        let mut grid = Grid::default();
        let full = grid.add_slot(true, 1.0, BATTERY_SMALL);
        let empty = grid.add_slot(true, 0.0, BATTERY_SMALL);
        let (ra, rb) = (grid.add_slot(false, 0.0, 0.0), grid.add_slot(false, 0.0, 0.0));
        grid.wire(&[(full, ra), (rb, empty)]);
        assert_eq!(grid.nets(), 2);
        // Open: nothing passes.
        grid.begin();
        grid.end();
        assert!(close(grid.slots[full as usize].p_charge, 1.0) && grid.slots[empty as usize].p_charge == 0.0);
        // Closed: one store, as if one wire.
        grid.relay(ra, rb, true);
        grid.begin();
        assert_eq!(grid.store(empty), grid.store(full));
        grid.end();
        assert!(close(grid.slots[empty as usize].p_charge, 0.003125));
        // A diode: at most 0.01 a tick, one way.
        let mut grid = Grid::default();
        let full = grid.add_slot(true, 1.0, BATTERY_SMALL);
        let empty = grid.add_slot(true, 0.0, BATTERY_SMALL);
        let (d_in, d_out) = (grid.add_slot(true, 0.0, 0.01), grid.add_slot(true, 0.0, 0.01));
        grid.wire(&[(full, d_in), (d_out, empty)]);
        grid.begin();
        let before = grid.store(empty).unwrap().charge;
        grid.diode(d_in, d_out);
        let passed = grid.store(empty).unwrap().charge - before;
        assert!(passed > 0.0 && passed <= DIODE_MOST + 1e-7, "{passed}");
        grid.end();
        // Backwards: nothing.
        grid.begin();
        let before = grid.store(full).unwrap().charge;
        grid.diode(d_out, d_in);
        assert!(grid.store(full).unwrap().charge - before < 1e-4);
        grid.end();
    }

    /// An electric pump with a `max_force_scale` of -1000 asks -1 a tick:
    /// the original's `consume` takes a negative share and fills the
    /// store (`sub_140203BB0`), the generator players build of it.
    #[test]
    fn a_negative_draw_fills_the_store() {
        let mut grid = Grid::default();
        let store = grid.add_slot(true, 0.5, 300.0);
        let pump = grid.add_slot(false, 0.0, 0.0);
        grid.wire(&[(store, pump)]);
        let before = grid.slots[store as usize].p_charge * 300.0;
        for _ in 0..60 {
            grid.begin();
            let level = grid.level(pump);
            let got = grid.consume(pump, -1.0);
            assert!(close(got, level), "{got} {level}");
            grid.end();
        }
        let after = grid.slots[store as usize].p_charge * 300.0;
        // About the level a tick: 0.5 rising.
        assert!(after - before > 25.0 && after - before < 40.0, "{before} -> {after}");
        // Nothing asked, nothing given; no network, nothing.
        grid.begin();
        assert_eq!(grid.consume(pump, 0.0), 0.0);
        grid.end();
        let mut lone = Grid::default();
        let part = lone.add_slot(false, 0.0, 0.0);
        lone.begin();
        assert_eq!(lone.consume(part, -1.0), 0.0);
        lone.end();
    }

    /// What a connection between two vehicles does each tick: both
    /// networks lend into one store, each vehicle's tick uses it in turn,
    /// and both are paid back at the level it came to.
    fn shared_tick(a: &mut Grid, b: &mut Grid, draw_b: f32) -> f32 {
        let lent = [a.lend(0), b.lend(0)];
        let mut store = Store { capacity: lent[0].capacity + lent[1].capacity, charge: lent[0].charge + lent[1].charge };
        a.foreign.push(Foreign { net: 0, store });
        b.foreign.push(Foreign { net: 0, store });
        a.begin();
        a.end();
        store = a.foreign[0].store;
        b.foreign[0].store = store;
        b.begin();
        let got = b.consume(1, draw_b);
        b.end();
        store = b.foreign[0].store;
        let ratio = if store.capacity > 0.0 { store.charge / store.capacity } else { 0.0 };
        a.repay(0, ratio);
        b.repay(0, ratio);
        a.foreign.clear();
        b.foreign.clear();
        got
    }

    #[test]
    fn a_connection_between_two_vehicles_shares_their_stores_as_a_relay_would() {
        // A full battery on one vehicle, an empty one on the other: the
        // first tick moves 5 units, as over a closed relay.
        let mut a = Grid::default();
        a.add_slot(true, 1.0, BATTERY_SMALL);
        a.add_slot(false, 0.0, 0.0);
        a.wire(&[(0, 1)]);
        let mut b = Grid::default();
        b.add_slot(true, 0.0, BATTERY_SMALL);
        b.add_slot(false, 0.0, 0.0);
        b.wire(&[(0, 1)]);
        shared_tick(&mut a, &mut b, 0.0);
        let (pa, pb) = (a.slots[0].p_charge, b.slots[0].p_charge);
        eprintln!("physics: two battery_small at 1 and 0 on two connected vehicles after one tick: {pa:.6} / {pb:.6} (relay 0.996875 / 0.003125)");
        assert!(close(pa, 0.996875) && close(pb, 0.003125), "{pa} {pb}");
        // A motor on a vehicle with no battery of its own gets what it asks
        // at the other's battery's level, which pays for it.
        let mut b = Grid::default();
        b.add_slot(false, 0.0, 0.0);
        b.add_slot(false, 0.0, 0.0);
        b.wire(&[(0, 1)]);
        let before = a.slots[0].p_charge;
        let got = shared_tick(&mut a, &mut b, 0.48);
        assert!(close(got, before), "{got} {before}");
        assert!(close(a.slots[0].p_charge, before - 0.48 * before / BATTERY_SMALL), "{}", a.slots[0].p_charge);
        // Parted (no shared store), it has nothing.
        b.begin();
        assert_eq!(b.consume(1, 0.48), 0.0);
        b.end();
        // A hardpoint attachment's store: 300, lent 10 a tick like any.
        assert_eq!(connector::ATTACHMENT_STORE, 300.0);
    }

    /// Electricity across a joint (`reference/notes/joints.md`, 3.4): no
    /// joint's "b" half has an electric node, and joints set no relay
    /// partners; what passes is a wire drawn from a node on one body to a
    /// node on another, which joins both slots in one network. A battery on
    /// the hull, a robotic pivot, a motor on the body behind it: the motor
    /// wired to the pivot's electric node, or to the battery itself, is on
    /// the battery's network.
    #[test]
    fn a_wire_across_a_joint_joins_the_two_bodies_networks() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let up = "r=\"1,0,0,0,1,0,0,0,1\"";
        let link = |from: [i32; 3], to: [i32; 3]| {
            format!(
                "<logic_node_link type=\"4\"><voxel_pos_0 x=\"{}\" y=\"{}\" z=\"{}\"/><voxel_pos_1 x=\"{}\" y=\"{}\" z=\"{}\"/></logic_node_link>",
                from[0], from[1], from[2], to[0], to[1], to[2]
            )
        };
        let vehicle = |links: &str| {
            format!(
                "<vehicle><bodies><body unique_id=\"1\"><components>\
                 <c d=\"battery_small\"><o {up}><vp x=\"3\"/></o></c>\
                 <c d=\"multibody_robotic_pivot_01_a\"><o {up}><vp y=\"1\"/></o></c></components></body>\
                 <body unique_id=\"2\"><components>\
                 <c d=\"multibody_robotic_pivot_01_b\"><o {up}><vp y=\"2\"/></o></c>\
                 <c d=\"motor_small\"><o {up}><vp y=\"3\"/></o></c></components></body></bodies>\
                 <logic_node_links>{links}</logic_node_links></vehicle>"
            )
        };
        let battery = (0, 0);
        let motor = (1, 1);
        for (what, links) in [
            ("through the pivot's node", link([3, 0, 0], [0, 1, 0]) + &link([0, 3, 0], [0, 1, 0])),
            ("straight to the battery", link([0, 3, 0], [3, 0, 0])),
        ] {
            let plan = Blueprint::parse(&vehicle(&links)).unwrap();
            let wiring = Wiring::of(&plan, &mut catalog);
            let [b, m] = [battery, motor].map(|(body, c)| wiring.slot(body, c, 0));
            let grid = &wiring.grid;
            eprintln!("physics: electric across a joint, {what}: battery slot {b} net {}, motor slot {m} net {}", grid.net_of(b), grid.net_of(m));
            assert!(b != NONE && m != NONE && grid.net_of(b) != NONE && grid.net_of(b) == grid.net_of(m), "{what}");
        }
    }

    /// In what clients sent (`SW_DUMP_DIR`, `SW_GAME_ROM`): the electric
    /// parts on bodies other than the first, and where their electricity
    /// comes from - a store on their own body, one on another body (over
    /// a wire across a joint), none on their network, or no wire at all.
    /// Prints counts and component names only.
    #[test]
    fn where_the_electricity_of_bodies_behind_joints_comes_from() {
        let (Ok(dump), Ok(rom)) = (std::env::var("SW_DUMP_DIR"), std::env::var("SW_GAME_ROM")) else {
            eprintln!("SW_DUMP_DIR and SW_GAME_ROM are not both set: nothing checked");
            return;
        };
        let mut catalog = Catalog::new(std::path::Path::new(&rom).join("data/definitions"));
        let (mut files, mut folders) = (Vec::new(), vec![std::path::PathBuf::from(dump)]);
        while let Some(folder) = folders.pop() {
            let Ok(entries) = std::fs::read_dir(&folder) else { continue };
            for path in entries.flatten().map(|e| e.path()) {
                if path.is_dir() {
                    folders.push(path);
                } else if path.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("spawn-") && n.ends_with(".bin")) {
                    files.push(path);
                }
            }
        }
        files.sort();
        for path in &files {
            let sent = std::fs::read(path).unwrap_or_default();
            let Ok(t) = crate::binary::to_xml_as(&sent, &mut |name| catalog.get(name).ok().map(|d| crate::classes::Sort::of(&d))) else { continue };
            let Ok(plan) = Blueprint::parse(&t.xml) else { continue };
            let wiring = Wiring::of(&plan, &mut catalog);
            let grid = &wiring.grid;
            // The body of every slot, and for every network the bodies of
            // its stores.
            let mut body_of = vec![usize::MAX; grid.slots.len()];
            for (&(b, _), &(first, count)) in &wiring.of {
                for s in first..first + count {
                    body_of[s as usize] = b;
                }
            }
            let mut stores: Vec<Vec<usize>> = vec![Vec::new(); grid.nets()];
            for (s, slot) in grid.slots.iter().enumerate() {
                if slot.store && slot.p_capacity > 0.0 && slot.net != NONE {
                    stores[slot.net as usize].push(body_of[s]);
                }
            }
            // name -> (fed by its own body, fed across bodies, no store, unwired)
            let mut tally: std::collections::BTreeMap<String, [usize; 4]> = Default::default();
            for (b, body) in plan.bodies.iter().enumerate().skip(1) {
                for (c, component) in body.components.iter().enumerate() {
                    let Some(&(first, count)) = wiring.of.get(&(b, c)) else { continue };
                    let nets: Vec<u32> = (first..first + count).map(|s| grid.slots[s as usize].net).filter(|n| *n != NONE).collect();
                    let kind = if nets.is_empty() {
                        3
                    } else if nets.iter().any(|n| stores[*n as usize].contains(&b)) {
                        0
                    } else if nets.iter().any(|n| !stores[*n as usize].is_empty()) {
                        1
                    } else {
                        2
                    };
                    tally.entry(component.definition.to_string()).or_default()[kind] += 1;
                }
            }
            let total = tally.values().fold([0; 4], |t, v| [t[0] + v[0], t[1] + v[1], t[2] + v[2], t[3] + v[3]]);
            let unfed: Vec<String> =
                tally.iter().filter(|(_, v)| v[2] + v[3] > 0).map(|(name, v)| format!("{name} {}/{}", v[2], v[3])).collect();
            let name = path.components().rev().take(2).map(|c| c.as_os_str().to_string_lossy().into_owned()).collect::<Vec<_>>();
            eprintln!(
                "vehicle electric behind joints {}/{}: {} bodies; parts on bodies 1..: own store {}, across bodies {}, no store {}, unwired {}; unfed (no store/unwired): {}",
                name.get(1).map_or("", |s| s.as_str()),
                name[0],
                plan.bodies.len(),
                total[0],
                total[1],
                total[2],
                total[3],
                unfed.join(", ")
            );
        }
    }

    #[test]
    fn wires_merge_networks_as_the_loader_does() {
        let mut grid = Grid::default();
        for _ in 0..6 {
            grid.add_slot(false, 0.0, 0.0);
        }
        // 0-1 and 2-3 apart, then 1-3 joins them into the first; 4-5 a
        // third that ends up second.
        grid.wire(&[(0, 1), (2, 3), (4, 5), (1, 3)]);
        assert_eq!(grid.nets(), 2);
        assert_eq!(grid.members(0), [0, 1, 2, 3]);
        assert_eq!(grid.members(1), [4, 5]);
        assert_eq!(grid.slots[5].net, 1);
        // Without stores a level is 0.
        grid.begin();
        assert_eq!(grid.level(0), 0.0);
        assert_eq!(grid.consume(0, 1.0), 0.0);
        grid.end();
    }

    /// `sub_1403DAC10` / `sub_1403DBAA0` (3.12): a store slot without
    /// capacity lends nothing and ends the tick at 0; the level a slot
    /// holds from step A is read between ticks too.
    #[test]
    fn a_store_without_capacity_ends_at_nothing_and_the_level_is_held() {
        let mut grid = Grid::default();
        let battery = grid.add_slot(true, 0.5, BATTERY_SMALL);
        let bare = grid.add_slot(true, 0.7, 0.0);
        let part = grid.add_slot(false, 0.0, 0.0);
        grid.wire(&[(battery, bare), (bare, part)]);
        grid.begin();
        assert_eq!(grid.store(part), Some(Store { capacity: 10.0, charge: 5.0 }));
        grid.end();
        assert_eq!(grid.slots[bare as usize].p_charge, 0.0);
        assert!(close(grid.slots[battery as usize].p_charge, 0.5));
        // Between ticks: the level of the last step A, and what its store
        // has left.
        assert!(close(grid.level(part), 0.5) && close(grid.consume(part, 1.0), 0.5));
    }

    /// The diode with infinite batteries (0x140313DFD): `x` passes, nothing
    /// is drawn; generators still fill the store.
    #[test]
    fn with_infinite_batteries_a_diode_passes_without_drawing() {
        let mut grid = Grid::default();
        let full = grid.add_slot(true, 1.0, BATTERY_SMALL);
        let empty = grid.add_slot(true, 0.0, BATTERY_SMALL);
        let (d_in, d_out) = (grid.add_slot(true, 0.0, 0.01), grid.add_slot(true, 0.0, 0.01));
        grid.wire(&[(full, d_in), (d_out, empty)]);
        grid.infinite = true;
        grid.begin();
        let (a, b) = (grid.store(full).unwrap().charge, grid.store(empty).unwrap().charge);
        grid.diode(d_in, d_out);
        assert_eq!(grid.store(full).unwrap().charge, a);
        assert!(close(grid.store(empty).unwrap().charge - b, DIODE_MOST));
        assert_eq!(grid.consume(full, 5.0), 1.0);
        grid.end();
        assert!(grid.slots[empty as usize].p_charge > 0.0 && grid.slots[full as usize].p_charge > 0.9999);
    }

    /// `sub_1401D6390` and the solar panel's law (0x1403139C0..).
    #[test]
    fn the_sun_and_a_solar_panel() {
        let noon = sun(0.5);
        assert!(close(noon[0], 0.0) && close(noon[1], -(2.0f32).sin()) && close(noon[2], (2.0f32).cos()), "{noon:?}");
        // At midnight the light comes from below.
        assert!(sun(0.0)[1] > 0.0, "{:?}", sun(0.0));
        let up = [0.0, 1.0, 0.0];
        let made = solar(9.0, up, noon, 0.0, 0.0, 0.0);
        assert!(close(made, 0.909297 * 0.0001 * 9.0 * 0.5), "{made}");
        assert!(close(solar(9.0, up, noon, 0.5, 0.5, 0.0), made * 0.25));
        assert_eq!(solar(9.0, [0.0, -1.0, 0.0], noon, 0.0, 0.0, 0.0), 0.0);
        // The earth's shadow: none at noon on the sea, all of it at
        // midnight, the earth 227 535 m under the sea's level.
        let (earth, _) = planets([0.0, 10.0, 0.0]);
        assert!((earth[1] + 227_535.0).abs() < 1e-6 && earth[0] == 0.0, "{earth:?}");
        assert_eq!(shade([0.0, 10.0, 0.0], noon), 0.0);
        assert_eq!(shade([0.0, 10.0, 0.0], sun(0.0)), 1.0);
        // The angle helper turns the right way.
        assert!((angle_between([1.0, 0.0], [0.0, 1.0]) - std::f32::consts::FRAC_PI_2).abs() < 1e-6);
        assert!((angle_between([1.0, 0.0], [0.0, -1.0]) + std::f32::consts::FRAC_PI_2).abs() < 1e-6);
    }
}
