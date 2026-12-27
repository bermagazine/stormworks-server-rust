//! The torque network: shafts that turn together.
//!
//! In the original this is no solver of torques (`drive_chain.md`, 2). The
//! components joined by shafts form an *island* with one speed, in turns a
//! second. Every tick each component proposes a speed (`demand`) with a
//! weight (`mass`), the island takes the weighted mean of the proposals
//! and of its own old speed (weight 1), and every component reads the
//! result back (`flow`):
//!
//! ```text
//! rps = (rps + sum(mass * demand)) / (1 + sum(mass))
//! ```
//!
//! All that makes a thing turn or stop is in the components' own one-line
//! models: "my speed is what I read back, changed by my model, proposed
//! again". The settling runs first in a tick (step A: `sub_1403DAC10`, then
//! `sub_1403DA9F0`), on what the components proposed the tick before.
//!
//! Two islands can be joined by a *bridge*: the two torque slots of a
//! gearbox or a clutch (class 33) are each other's partner, and an island
//! pushes its fresh speed over every bridge into the islands beyond.

/// No island, no partner.
pub const NONE: u32 = u32::MAX;

/// How much of a speed gets across each bridge (0x1409AD750): even a
/// clutch that is fully in is not rigid.
const BRIDGE_LOSS: f32 = 0.95;
/// A bridge weaker than this carries nothing (0x1409AD2A8).
const BRIDGE_LEAST: f32 = 0.001;
/// A ring of gears is jammed when the ratios around it disagree by more
/// than this (0x1409AD71C, 0x1409AD7DC).
const JAM: (f32, f32) = (0.9, 1.1);

/// Where a component meets a shaft (`c_vehicle_torque_slot`, serializer
/// `sub_140203620`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slot {
    /// Index of its island in [`Net::islands`]; [`NONE`] for a port
    /// nothing is joined to.
    pub island: u32,
    /// The weight of the component's proposal (`S+40`).
    pub mass: f32,
    /// The speed it proposes, in turns a second (`S+44`).
    pub demand: f32,
    /// The island's speed after the last settling (`S+48`).
    pub flow: f32,
    /// The island's effective mass after the last settling (`S+52`).
    pub effective: f32,
    /// The other torque slot of the same gearbox or clutch, as an index
    /// into [`Net::slots`]; [`NONE`] for none (`S+56`).
    pub partner: u32,
    /// How firmly the bridge holds, 0 to 1 (`S+64`).
    pub factor: f32,
    /// The partner's island turns this many times for each turn of this
    /// one (`S+68`).
    pub ratio: f32,
}

impl Default for Slot {
    /// As after a spawn: weightless, joined to nothing.
    fn default() -> Slot {
        Slot { island: NONE, mass: 0.0, demand: 0.0, flow: 0.0, effective: 0.0, partner: NONE, factor: 1.0, ratio: 1.0 }
    }
}

impl Slot {
    /// The whole of what a component does with its island
    /// (`sub_140203600`): proposes `speed` with `weight`, and gets the
    /// island's speed back - or its own, when it is joined to nothing.
    pub fn exchange(&mut self, weight: f32, speed: f32) -> f32 {
        if self.island == NONE {
            return speed;
        }
        self.mass = weight;
        self.demand = speed;
        self.flow
    }

    pub fn joined(&self) -> bool {
        self.island != NONE
    }
}

/// Shafts that turn as one.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Island {
    /// Turns a second: the `t_island_%u` of a vehicle's state.
    pub rps: f32,
    /// 1 + the weights of its slots (`I+4`).
    pub mass: f32,
    /// The mass of the last settling, bridges included (`I+8`).
    pub effective: f32,
    /// Its speed after the first settling of the last step A (`I+0`
    /// before the bridges came in): what a bridge to another vehicle
    /// pushes over.
    pub settled: f32,
    /// What came over bridges this tick: momentum and mass (`I+40`,
    /// `I+44`).
    bridged: (f32, f32),
    /// Its slots: a run of [`Net::members`].
    first: u32,
    count: u32,
}

/// An island bridged by a connection to an island of another vehicle
/// (`reference/notes/joints.md` 4.4: connected large and torque connectors
/// are torque partners, factor 1, ratio 1): that island's speed after its
/// first settling and its mass (`I+0`, `I+4`), which whoever holds the
/// connection writes before this vehicle ticks. It comes over as a
/// bridge's partner does, at [`BRIDGE_LOSS`]. As in the original, whose
/// step A runs vehicle by vehicle and writes straight into the other
/// vehicle's island (`read_drive_logic.md` 3.13), a vehicle ticked after
/// the other gets its speed of the same tick, one ticked before gets it a
/// tick late. UNVERIFIED (left out): the original's walk goes on into the
/// other vehicle's gearboxes; here it stops at the island across.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Foreign {
    pub island: u32,
    pub rps: f32,
    pub mass: f32,
}

/// The torque slots and islands of a vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Net {
    pub slots: Vec<Slot>,
    pub islands: Vec<Island>,
    /// Islands bridged to another vehicle's this tick ([`Foreign`]).
    pub foreign: Vec<Foreign>,
    /// Slot indices, island by island.
    members: Vec<u32>,
    /// Whether any slot has a partner: without, the settling is two lines.
    bridges: bool,
    /// Room for the walk over bridges, kept between ticks: the islands
    /// reached with the ratio they were reached at, and what is still to
    /// be followed (slot, strength, ratio).
    visited: Vec<(u32, f32)>,
    queue: Vec<(u32, f32, f32)>,
}

impl Net {
    /// A net of `islands` islands; `slot_islands` says for each slot which
    /// island it is in ([`NONE`] for none). How islands are found is the
    /// vehicle's layout (`vehicle_state_layout.md`, 2.2).
    pub fn new(slot_islands: &[u32], islands: usize) -> Net {
        let mut net = Net {
            slots: slot_islands
                .iter()
                .map(|&island| Slot { island: if (island as usize) < islands { island } else { NONE }, ..Slot::default() })
                .collect(),
            islands: vec![Island::default(); islands],
            ..Net::default()
        };
        net.index();
        net
    }

    /// Adds a slot in an island ([`NONE`] for none) and says which it is;
    /// [`Net::index`] is to be called when all are there.
    pub fn add_slot(&mut self, island: u32) -> usize {
        self.slots.push(Slot { island, ..Slot::default() });
        self.slots.len() - 1
    }

    /// Makes the net one of so many islands, each at rest; slots that name
    /// an island beyond them are joined to nothing by [`Net::index`].
    pub fn set_islands(&mut self, count: usize) {
        self.islands = vec![Island::default(); count];
    }

    /// Lists each island's slots again; to be called when slots were moved
    /// between islands or given partners by hand.
    pub fn index(&mut self) {
        let count = self.islands.len() as u32;
        self.slots.iter_mut().filter(|s| s.island >= count).for_each(|s| s.island = NONE);
        let (slots, members) = (&self.slots, &mut self.members);
        members.clear();
        for (i, island) in self.islands.iter_mut().enumerate() {
            island.first = members.len() as u32;
            members.extend((0..slots.len() as u32).filter(|&s| slots[s as usize].island == i as u32));
            island.count = members.len() as u32 - island.first;
        }
        self.bridges = self.slots.iter().any(|s| s.partner != NONE);
        self.visited.clear();
        self.queue.clear();
        self.visited.reserve(self.islands.len());
        self.queue.reserve(self.slots.len());
    }

    /// Makes two slots of one component each other's partner, as the setup
    /// of a gearbox or clutch does (`sub_14030D7D0`): `b`'s island turns
    /// `ratio` times for each turn of `a`'s.
    pub fn bridge(&mut self, a: usize, b: usize, ratio: f32) {
        self.slots[a].partner = b as u32;
        self.slots[b].partner = a as u32;
        self.set_ratio(a, b, ratio);
        self.bridges = true;
        self.queue.reserve(self.slots.len());
    }

    /// Two partners part again, as a connection's release clears its
    /// torque partners (`sub_1402E3ED0`).
    pub fn unbridge(&mut self, a: usize, b: usize) {
        for s in [a, b] {
            if let Some(slot) = self.slots.get_mut(s) {
                slot.partner = NONE;
                slot.factor = 1.0;
                slot.ratio = 1.0;
            }
        }
        self.bridges = self.slots.iter().any(|s| s.partner != NONE);
    }

    /// Whether an island bridged to another vehicle's, or that one, turns:
    /// the drive is then to tick.
    pub fn foreign_turning(&self, least: f32) -> bool {
        self.foreign.iter().any(|f| f.rps.abs() > least || self.islands.get(f.island as usize).is_some_and(|i| i.rps.abs() > least))
    }

    /// `torque_1.ratio = r`, `torque_2.ratio = 1 / r`.
    pub fn set_ratio(&mut self, a: usize, b: usize, ratio: f32) {
        self.slots[a].ratio = ratio;
        self.slots[b].ratio = 1.0 / ratio;
    }

    /// Step A of the vehicle tick: every island settles on what its slots
    /// proposed (`sub_1403DAC10`, torque part), speeds cross the bridges,
    /// and every slot is told the result (`sub_1403DA9F0`).
    pub fn solve(&mut self) {
        for i in 0..self.islands.len() {
            let island = self.islands[i];
            let (mut sum, mut mass) = (island.rps, 1.0f32);
            for &s in &self.members[island.first as usize..(island.first + island.count) as usize] {
                let slot = &self.slots[s as usize];
                sum += slot.mass * slot.demand;
                mass += slot.mass;
            }
            let rps = sum / mass;
            self.islands[i].rps = rps;
            self.islands[i].settled = rps;
            self.islands[i].mass = mass;
            if self.bridges {
                self.cross(i, rps, mass);
            }
            for f in self.foreign.iter().filter(|f| f.island == i as u32) {
                let there = &mut self.islands[i].bridged;
                there.0 += f.rps * f.mass * BRIDGE_LOSS;
                there.1 += f.mass * BRIDGE_LOSS;
            }
        }
        for island in &mut self.islands {
            island.effective = island.mass + island.bridged.1;
            island.rps = (island.mass * island.rps + island.bridged.0) / island.effective;
            island.bridged = (0.0, 0.0);
            for &s in &self.members[island.first as usize..(island.first + island.count) as usize] {
                let slot = &mut self.slots[s as usize];
                slot.flow = island.rps;
                slot.effective = island.effective;
            }
        }
    }

    /// Pushes the fresh speed of island `from` into every island that can
    /// be reached from it over partner slots.
    fn cross(&mut self, from: usize, rps: f32, mass: f32) {
        self.visited.clear();
        self.queue.clear();
        self.visited.push((from as u32, 1.0));
        let island = self.islands[from];
        for &s in &self.members[island.first as usize..(island.first + island.count) as usize] {
            let slot = &self.slots[s as usize];
            if slot.partner != NONE {
                self.queue.push((slot.partner, slot.factor * BRIDGE_LOSS, slot.ratio));
            }
        }
        let mut next = 0;
        while next < self.queue.len() {
            let (slot, strength, ratio) = self.queue[next];
            next += 1;
            let to = self.slots[slot as usize].island;
            // `comiss` + `jbe` (0x1409AD2A8): a strength that is no number
            // stops as a weak one does.
            if to == NONE || !(strength > BRIDGE_LEAST) {
                continue;
            }
            if let Some(&(_, reached_at)) = self.visited.iter().find(|(island, _)| *island == to) {
                // A ring of gears whose ratios disagree jams all of it.
                if reached_at / ratio < JAM.0 || reached_at / ratio > JAM.1 {
                    for &(island, _) in &self.visited {
                        let island = &mut self.islands[island as usize];
                        island.bridged.0 = 0.0;
                        island.bridged.1 += mass;
                    }
                    return;
                }
                continue;
            }
            self.visited.push((to, ratio));
            let there = &mut self.islands[to as usize];
            // `s = +1` when `r >= 0`, -0 too (where `signum` gives -1).
            there.bridged.0 += if ratio >= 0.0 { 1.0 } else { -1.0 } * rps * mass * strength;
            there.bridged.1 += mass * strength / ratio.abs();
            let there = *there;
            for &s in &self.members[there.first as usize..(there.first + there.count) as usize] {
                let onward = &self.slots[s as usize];
                if onward.partner != NONE {
                    self.queue.push((onward.partner, strength * onward.factor * BRIDGE_LOSS, ratio * onward.ratio));
                }
            }
        }
    }
}

/// The ratios a gearbox can be set to (`sub_14030E1F0`), by the index a
/// vehicle states as `gear_ratio_1` / `gear_ratio_2`: 0 reverse, 2 to 7
/// the table, 1 and anything above 7 one to one.
pub fn gear_ratio(index: u32) -> f32 {
    const TABLE: [f32; 8] = [-1.0, 1.0, 5.0 / 6.0, 2.0 / 3.0, 5.0 / 9.0, 1.0 / 2.0, 2.0 / 5.0, 1.0 / 3.0];
    TABLE.get(index as usize).copied().unwrap_or(1.0)
}

/// A gearbox changes its ratio only when the new one is farther than this
/// from the one it has (0x14030DC0F), and draws [`GEAR_CHANGE_DRAW`] for
/// the change (0x14030DC44).
pub const GEAR_TOLERANCE: f32 = 0.001;
pub const GEAR_CHANGE_DRAW: f32 = 0.001;

/// How much electricity a clutch needs to hold fully (`sub_14030D950`).
const CLUTCH_POWER: f32 = 0.01;

/// What a clutch's electricity draw goes by (`sub_14030D950` 0x14030DE9E):
/// `c * min(1, p / 0.01)` with `c` the cube of its bounded input.
pub fn clutch_reach(input: f32, power: f32) -> f32 {
    super::bounded(input, 0.0, 1.0).powf(3.0) * (power / CLUTCH_POWER).min(1.0)
}

/// A clutch's tick (class 33, `torque_component_type` 0; `sub_14030D950`):
/// how firmly both of its slots hold. `input` is its number input,
/// `power` what its electricity gives, 0 to 1 (1 with infinite
/// electricity). A damaged clutch lets go.
pub fn clutch(input: f32, power: f32, damaged: bool) -> f32 {
    if damaged {
        return 0.0;
    }
    // `powf(fminf(fmaxf(input, 0), 1), 3)` (0x14030DE26): no number is 0;
    // `powf`, as the original, not two products. Read again [D]
    // 2026-11-18: `c * c * min(1, p / 0.01)` (0x14030DEA7).
    let c = super::bounded(input, 0.0, 1.0).powf(3.0);
    c * c * (power / CLUTCH_POWER).min(1.0)
}

/// A gearbox's tick (class 33, `torque_component_type` 1): the ratio of
/// its first slot - its second has one over it - or `None` while it has no
/// electricity or is damaged, when the ratio stays what it was. `shift` is
/// its on/off input, `gears` the two indices the vehicle states.
pub fn gearbox(shift: bool, gears: [u32; 2], power: f32, damaged: bool) -> Option<f32> {
    (!damaged && power > 0.0).then(|| gear_ratio(gears[usize::from(shift)]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_island_bridged_to_another_vehicles_takes_its_speed_at_the_bridge_loss() {
        // An island at rest, weighing 1; the other vehicle's turns 10 with
        // weight 1: (1 * 0 + 0.95 * 1 * 10) / (1 + 0.95).
        let mut net = Net::new(&[0], 1);
        net.foreign.push(Foreign { island: 0, rps: 10.0, mass: 1.0 });
        assert!(net.foreign_turning(1e-3));
        net.solve();
        let expected = 0.95 * 10.0 / 1.95;
        assert!((net.islands[0].rps - expected).abs() < 1e-5, "{}", net.islands[0].rps);
        assert!((net.slots[0].flow - expected).abs() < 1e-5);
        // Parted, it keeps what it has and takes nothing more.
        net.foreign.clear();
        net.solve();
        assert!((net.islands[0].rps - expected).abs() < 1e-5);
        // Two slots of one net bridged by a connection, and parted again.
        let mut net = Net::new(&[0, 1], 2);
        net.bridge(0, 1, 1.0);
        assert_eq!(net.slots[0].partner, 1);
        net.unbridge(0, 1);
        assert_eq!((net.slots[0].partner, net.slots[1].partner, net.bridges), (NONE, NONE, false));
    }

    /// The bridge walk (`sub_1403DAC10`, 0x1409AD2A8): a strength that is
    /// no number carries nothing.
    #[test]
    fn a_bridge_of_no_strength_carries_nothing() {
        let mut net = bridged(1.0);
        net.slots[1].factor = f32::NAN;
        net.slots[0].exchange(50.0, 10.0);
        net.solve();
        assert_eq!(net.islands[1].rps, 0.0);
        // What a connection to another vehicle pushes: the first settling.
        assert_eq!(net.islands[0].settled, 500.0 / 51.0);
    }

    /// A clutch told no number lets go, as the original's bound makes it.
    #[test]
    fn a_clutch_told_no_number_lets_go() {
        assert_eq!(clutch(f32::NAN, 1.0, false), 0.0);
        assert_eq!(clutch(2.0, 1.0, false), 1.0);
    }

    #[test]
    fn an_island_takes_the_weighted_mean_of_what_is_proposed() {
        let mut net = Net::new(&[0, 0, NONE], 1);
        // Two slots: 2 kg proposing 10 turns a second, 6 proposing 2.
        assert_eq!(net.slots[0].exchange(2.0, 10.0), 0.0);
        assert_eq!(net.slots[1].exchange(6.0, 2.0), 0.0);
        // The one that is joined to nothing keeps its own speed.
        assert_eq!(net.slots[2].exchange(5.0, 7.0), 7.0);
        assert_eq!((net.slots[2].mass, net.slots[2].joined()), (0.0, false));
        net.solve();
        // (0 + 2 * 10 + 6 * 2) / (1 + 8).
        let first = 32.0 / 9.0;
        assert_eq!(net.islands[0].rps, first);
        assert_eq!((net.slots[0].flow, net.slots[1].flow, net.slots[1].effective), (first, first, 9.0));
        // Nothing is cleared: left alone, the proposals stand, and the
        // island's own speed counts with weight 1.
        net.solve();
        assert!((net.islands[0].rps - (first + 32.0) / 9.0).abs() < 1e-6);
        // An island without slots keeps turning as it did.
        let mut lone = Net::new(&[], 1);
        lone.islands[0].rps = 3.0;
        lone.solve();
        assert_eq!((lone.islands[0].rps, lone.islands[0].effective), (3.0, 1.0));
    }

    /// A motor's slot on one island, a load's on another, a bridge of two
    /// slots between them: slots 0 (motor), 1 and 2 (the bridge), 3 (load).
    fn bridged(ratio: f32) -> Net {
        let mut net = Net::new(&[0, 0, 1, 1], 2);
        net.bridge(1, 2, ratio);
        net
    }

    #[test]
    fn a_bridge_carries_speed_from_island_to_island() {
        let mut net = bridged(1.0);
        for _ in 0..400 {
            net.slots[0].exchange(50.0, 10.0);
            let turning = net.slots[3].flow;
            net.slots[3].exchange(1.0, turning);
            net.solve();
        }
        // Both sides settle on the motor's speed: the 95 % a bridge passes
        // is of the weight behind a speed, not of the speed.
        let (near, far) = (net.islands[0].rps, net.islands[1].rps);
        assert!((near - 10.0).abs() < 0.01 && (far - 10.0).abs() < 0.01, "{near} {far}");
        // One tick by hand, from rest: island 0 settles at 500 / 51 and
        // sends that over with its mass, 51, times 0.95.
        let mut net = bridged(1.0);
        net.slots[0].exchange(50.0, 10.0);
        net.solve();
        let own = 500.0f32 / 51.0;
        let sent = (own * 51.0 * 0.95, 51.0 * 0.95);
        assert!((net.islands[1].rps - sent.0 / (1.0 + sent.1)).abs() < 1e-4, "{}", net.islands[1].rps);
        // Island 1, at rest with mass 1, pulls island 0 back a little.
        assert!((net.islands[0].rps - 51.0 * own / (51.0 + 0.95)).abs() < 1e-4, "{}", net.islands[0].rps);
        assert!((net.slots[3].effective - (1.0 + sent.1)).abs() < 1e-4);
    }

    #[test]
    fn a_gear_changes_speed_and_direction() {
        // Reverse gear: the far side turns the other way.
        let mut net = bridged(gear_ratio(0));
        // Third of the table: two turns out for three in.
        let mut slow = bridged(gear_ratio(3));
        for net in [&mut net, &mut slow] {
            for _ in 0..600 {
                net.slots[0].exchange(50.0, 10.0);
                net.solve();
            }
        }
        assert!((net.islands[1].rps + 10.0).abs() < 0.01, "{}", net.islands[1].rps);
        let (near, far) = (slow.islands[0].rps, slow.islands[1].rps);
        assert!((near - 10.0).abs() < 0.01 && (far - 10.0 * 2.0 / 3.0).abs() < 0.01, "{near} {far}");
        assert!((slow.slots[2].ratio - 1.5).abs() < 1e-6);
        // A clutch that is out carries nothing.
        let mut open = bridged(1.0);
        open.slots[1].factor = clutch(0.0, 1.0, false);
        open.slots[2].factor = open.slots[1].factor;
        open.slots[0].exchange(50.0, 10.0);
        open.solve();
        assert_eq!(open.islands[1].rps, 0.0);
    }

    #[test]
    fn gears_that_disagree_jam() {
        // Two bridges between the same two islands, one 1:1 and one 1:2.
        let mut net = Net::new(&[0, 0, 1, 0, 1], 2);
        net.bridge(1, 2, 1.0);
        net.bridge(3, 4, 0.5);
        for _ in 0..200 {
            net.slots[0].exchange(50.0, 10.0);
            net.solve();
        }
        // The motor's island is held back hard by the mass piled on it.
        assert!(net.islands[0].rps < 6.0, "{}", net.islands[0].rps);
        assert!(net.islands.iter().all(|i| i.rps.is_finite()));
    }

    #[test]
    fn clutch_and_gearbox_follow_their_inputs() {
        assert_eq!(clutch(1.0, 1.0, false), 1.0);
        // The sixth power of the input.
        assert!((clutch(0.5, 1.0, false) - 1.0 / 64.0).abs() < 1e-7);
        assert_eq!(clutch(2.0, 1.0, false), 1.0);
        assert_eq!(clutch(1.0, 1.0, true), 0.0);
        // Little electricity, little hold.
        assert!((clutch(1.0, 0.005, false) - 0.5).abs() < 1e-6);
        assert_eq!(gearbox(false, [1, 5], 1.0, false), Some(1.0));
        assert_eq!(gearbox(true, [1, 5], 1.0, false), Some(0.5));
        assert_eq!(gearbox(true, [1, 5], 0.0, false), None);
        assert_eq!(gearbox(true, [1, 5], 1.0, true), None);
        // `sub_14030E1F0`: index 1 and every index above 7 is 1.0.
        assert_eq!((gear_ratio(0), gear_ratio(1), gear_ratio(7), gear_ratio(8), gear_ratio(99)), (-1.0, 1.0, 1.0 / 3.0, 1.0, 1.0));
    }
}
