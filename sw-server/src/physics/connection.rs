//! The connections between connectors (class 17), as the original's
//! vehicle manager keeps them (`reference/notes/joints.md`, section 4):
//! which connector holds which, what passes between the two, and the scan
//! that locks free ones together and lets go of those that no longer
//! attract.
//!
//! * Before the vehicles' logic ticks, every connected end is given what
//!   its partner sends (on/off, number, composite, a hardpoint's launch):
//!   what the original writes in each end's step B, read from the slots as
//!   the last tick's links left them, so the links of this tick carry it
//!   on as there.
//! * Electricity and torque pass as the original's relay and bridge
//!   partners do (`sw_core::logic::connector::RELAYS`, `TORQUE_BRIDGES`).
//!   Two ends of one vehicle are made partners in its own grid and net
//!   when they lock and parted when they let go. Between two vehicles,
//!   before their logic ticks, the store slots of the two networks lend
//!   into one store the connection keeps; each vehicle's tick uses it in
//!   turn as its network's store (`sw_core::drive::power::Foreign`), and
//!   after all have ticked the slots of both are paid back at the level it
//!   came to - as one network over a closed relay. The two torque islands
//!   are each given the other's speed and mass as of its last settling
//!   (`sw_core::drive::torque::Foreign`). Nothing is rebuilt for it: the
//!   lists are filled and emptied each tick, only for vehicles that have
//!   such connections.
//! * Once a tick, before the world steps (the original scans after every
//!   vehicle's tick): ends that no longer attract let go - the joint goes,
//!   the bodies are roused, what they received is cleared, and everyone is
//!   told with event 49; free attracting ends near each other pull (the
//!   magnets) and lock when the lock test passes - a joint between their
//!   pieces, event 48 to everyone.
//!
//! The connectors of one document start out apart like any others: the
//! original makes no connection at spawn and stores none in a document
//! (the partner is no part of a connector's state); the first scan finds
//! the pairs built mated (part C of the working notes, 6). Here that
//! scan comes before the vehicle's first step.
//!
//! Fluid: a connected pair's fluid slots pass `sub_1402027B0(made end,
//! other, 0, open 0.5, two-way, all)` once a tick from the end that made
//! the connection, before the vehicles tick ([`exchange_fluid`]).
//!
//! Slider grippers: a free gripper locks onto the head of a chain of tracks
//! of another body ([`lock_grippers`]); the link holds a slider from the
//! track's piece to the gripper's. Before the vehicles tick the gripper is
//! told where it is on the slider; its tick says whether it lets go (off
//! the chain) and what the slider's motor is to do (its brake), which the
//! scan then tells the slider.
//!
//! Cost: only vehicles that have connectors take part. A scan looks at
//! the free attracting ends only, sorted into cells of a metre; an end on
//! a body at rest that did not just begin to attract looks for nothing,
//! though it can be found. Nothing is allocated once the lists have grown.

use sw_core::drive::power::{self, Foreign, Store};
use sw_core::hash::HashMap;
use sw_core::drive::torque;
use sw_core::logic::connector::{self, Bond};
use sw_core::space::{BodyId, BondSpec, JointId, Space, Wake};
use sw_proto::Event;

use super::{Body, Physics, Places};
use crate::vehicle::{rotate, Vehicle};

/// How many reactor parts that meet one the clients are told of in a tick.
const MEETINGS: usize = 16;

/// The side of the cells free ends are sorted into, in metres: no less
/// than the farthest a magnet pulls (1 m) or a connector locks (0.5 m).
const CELL: f64 = 1.0;

#[derive(Default)]
pub(super) struct Connections {
    /// The vehicles that have connectors, with theirs.
    fleets: Vec<Fleet>,
    links: Vec<Link>,
    /// Ends whose partner went with its vehicle: what they received is
    /// cleared at the next pass.
    orphans: Vec<(u32, u32)>,
    /// The free attracting ends of the scan, kept from tick to tick.
    free: Vec<Free>,
    /// How many links join two vehicles' electricity or torque.
    crossing: usize,
    /// The joined networks of this tick, each one store ([`Pool`]).
    pools: Vec<Pool>,
    /// The docked dock doors (class 29, `docks`), each end (vehicle, door
    /// of its logic): electricity only, as a closed relay.
    docks: Vec<Link>,
    /// The electric slots of two rope hooks on two vehicles whose rope
    /// joins them (step B's `+472` / `+544` with a partner of another
    /// vehicle, `sub_1402C8E40` 0x1402C8EB4..): each end (vehicle, electric
    /// slot), as one network over a closed relay, like a dock's.
    ropes: Vec<Link>,
    /// Docks whose partner went with its vehicle.
    dock_orphans: Vec<(u32, u32)>,
    /// The vehicles that have reactor parts (class 54), in the order they
    /// came: the original's list of them (`MGR+88`) in the scan's order.
    reactors: Vec<u32>,
    /// How many pairs of their free ends were looked at.
    #[cfg(test)]
    looked: usize,
    /// Reactor parts that hold each other.
    grips: Vec<Grip>,
    /// Reactor parts whose partner went with its vehicle: they let go of
    /// its stand-in at the next pass.
    grip_orphans: Vec<(u32, u32)>,
    /// Hardpoint attachments of other vehicles launched in this tick, until
    /// their vehicle's turn comes or the scan.
    launched: Vec<(u32, u32)>,
}

/// Two reactor parts that hold each other (`comp+1176` both ways), each
/// (vehicle, place in its `Nuclear`); the host's constraint between their
/// pieces (`sub_140331650`, `sub_1400F6A80`); and, across two vehicles,
/// the stand-ins: `guests[0]` is `b`'s in `a`'s vehicle, `guests[1]`
/// `a`'s in `b`'s.
#[derive(Debug, Clone, Copy)]
struct Grip {
    a: (u32, u32),
    b: (u32, u32),
    joint: Option<JointId>,
    guests: Option<[u32; 2]>,
    /// What each end's own vehicle left of it after its tick, for its
    /// stand-in in the other vehicle.
    state: [Option<sw_core::nuclear::GuestState>; 2],
    /// What the other vehicle's tick wrote into each end's stand-in, to be
    /// put on the end before its own vehicle ticks.
    written: [Option<(f32, f32)>; 2],
}

struct Fleet {
    vehicle: u32,
    /// Each connector of the vehicle's logic, and whether it looked for a
    /// partner at the last scan.
    searching: Vec<bool>,
}

/// Two connected ends, each (vehicle, connector of its logic). `a` made
/// the connection (`+2416`). A gripper's link has the gripper as `a` and
/// the head of its chain of tracks as `b`: the head is no partner of the
/// gripper's (`sub_1402E44B0` leaves `+2384` of a type-5 partner alone),
/// so values go from the gripper to the head only, and only the gripper
/// lets go.
#[derive(Debug, Clone, Copy)]
pub(super) struct Link {
    pub(super) a: (u32, u32),
    pub(super) b: (u32, u32),
    pub(super) joint: Option<JointId>,
    /// A gripper on its track: the joint is the slider.
    pub(super) slider: bool,
    /// Both ends have a fluid slot: `a` moves fluid against `b`'s.
    pub(super) fluid: bool,
    /// Between two vehicles: the store their two networks share, with
    /// each side's network and its place in that vehicle's
    /// [`power::Grid::foreign`] during the tick.
    electric: Option<Shared>,
    /// Between two vehicles: their torque islands are bridged.
    torque: bool,
    /// What each side's island last pushed over (its speed after the first
    /// settling and its mass), written after that side's vehicle ticked;
    /// and each side's place in its vehicle's `torque::Net::foreign`.
    sent: [Option<(f32, f32)>; 2],
    torque_entries: [usize; 2],
    /// A hardpoint and an attachment of another vehicle.
    launches: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Shared {
    nets: [u32; 2],
}

/// The networks of several vehicles that connections join this tick, as
/// one store: the original walks the relay partners when it makes a tick's
/// island stores (`sub_1403DAC10`), so the networks a vehicle's hardpoints
/// join to six missiles are one island, and each store slot of it lends
/// once, however many links reach its network.
#[derive(Debug, Clone, Default)]
struct Pool {
    /// Each network: its vehicle, the network, and where its stand-in is
    /// in that vehicle's `Grid::foreign`.
    members: Vec<(u32, u32, usize)>,
    store: Store,
}

impl Link {
    /// Two docked docks (`docks`), with what joins their electricity
    /// between two vehicles.
    pub(super) fn dock(a: (u32, u32), b: (u32, u32), joint: Option<JointId>, electric: Option<Shared>) -> Link {
        Link { a, b, joint, slider: false, fluid: false, electric, torque: false, sent: [None; 2], torque_entries: [0; 2], launches: false }
    }

    fn crosses(&self) -> bool {
        self.electric.is_some() || self.torque
    }
}

#[derive(Debug, Clone, Copy)]
struct Free {
    cell: [i64; 3],
    vehicle: u32,
    connector: u32,
    /// Its body in the vehicle's document, its piece in the world and
    /// where it is in `Physics::bodies`.
    body: u32,
    piece: usize,
    at: usize,
    id: BodyId,
    mass: f64,
    point: [f64; 3],
    sides: [[f64; 3]; 4],
    side_count: usize,
    kind: u32,
    releases: bool,
    magnet_force: f32,
    /// Its network's level: what its pull is scaled by.
    power: f32,
    /// How many targets it pulled toward in this scan.
    targets: u32,
    active: bool,
    taken: bool,
}

pub(super) fn logic_of(vehicles: &[Vehicle], id: u32) -> Option<&sw_core::logic::Logic> {
    vehicles.iter().find(|v| v.id == id).and_then(|v| v.logic.as_ref())
}

pub(super) fn logic_mut(vehicles: &mut [Vehicle], id: u32) -> Option<&mut sw_core::logic::Logic> {
    vehicles.iter_mut().find(|v| v.id == id).and_then(|v| v.logic.as_mut())
}

/// The fluid of a connected pair (`sub_1402E6C20` 0x1402E6F00..): the end
/// `made` moves its fluid slot's against `other`'s, a valve half open both
/// ways, once a tick. UNVERIFIED in its timing: the original does it in the
/// made end's step B, after its vehicle's islands were solved; here it is
/// done before the vehicles tick, which keeps the same order of request,
/// solve and move from one tick to the next (as the joints' fluid,
/// `sw_core::drive::train::Train::begin`).
fn exchange_fluid(vehicles: &mut [Vehicle], made: (u32, u32), other: (u32, u32)) {
    let slot = |vehicles: &[Vehicle], end: (u32, u32)| logic_of(vehicles, end.0).and_then(|l| l.connectors().get(end.1 as usize)).map(|c| c.fluid);
    let (Some(mine), Some(theirs)) = (slot(vehicles, made), slot(vehicles, other)) else { return };
    if made.0 == other.0 {
        if let Some(logic) = logic_mut(vehicles, made.0) {
            logic.drive_mut().fluids.exchange(mine, None, theirs, connector::FLUID_OPENING);
        }
        return;
    }
    let (Some(i), Some(j)) = (vehicles.iter().position(|v| v.id == made.0), vehicles.iter().position(|v| v.id == other.0)) else { return };
    let (va, vb) = if i < j {
        let (low, high) = vehicles.split_at_mut(j);
        (&mut low[i], &mut high[0])
    } else {
        let (low, high) = vehicles.split_at_mut(i);
        (&mut high[0], &mut low[j])
    };
    if let (Some(la), Some(lb)) = (va.logic.as_mut(), vb.logic.as_mut()) {
        let theirs_fluids = &mut lb.drive_mut().fluids;
        la.drive_mut().fluids.exchange(mine, Some(theirs_fluids), theirs, connector::FLUID_OPENING);
    }
}

/// What a link between two vehicles carries, as their connectors are
/// (`sub_1402E44B0`): electricity when both are of [`connector::RELAYS`]
/// and both slots are in a network; torque when both are of
/// [`connector::TORQUE_BRIDGES`] and both slots are in an island.
fn crossing(vehicles: &[Vehicle], a: (u32, u32), b: (u32, u32)) -> (Option<Shared>, bool) {
    let (Some(la), Some(lb)) = (logic_of(vehicles, a.0), logic_of(vehicles, b.0)) else { return (None, false) };
    let (ca, cb) = (la.connectors()[a.1 as usize], lb.connectors()[b.1 as usize]);
    let nets = [la.drive().power.net_of(ca.electric), lb.drive().power.net_of(cb.electric)];
    let electric = (connector::RELAYS.contains(&ca.kind) && connector::RELAYS.contains(&cb.kind) && nets.iter().all(|n| *n != power::NONE))
        .then_some(Shared { nets, ..Shared::default() });
    let joined = |logic: &sw_core::logic::Logic, slot: u32| logic.drive().net.slots.get(slot as usize).is_some_and(|s| s.joined());
    let torque = connector::TORQUE_BRIDGES.contains(&ca.kind) && connector::TORQUE_BRIDGES.contains(&cb.kind) && joined(la, ca.shaft) && joined(lb, cb.shaft);
    (electric, torque)
}

impl Connections {
    /// A vehicle comes into the world.
    pub(super) fn add(&mut self, vehicle: &Vehicle) {
        if vehicle.logic.as_ref().is_some_and(|l| !l.nuclear().is_empty()) {
            self.reactors.retain(|v| *v != vehicle.id);
            self.reactors.push(vehicle.id);
        }
        let Some(logic) = vehicle.logic.as_ref().filter(|l| l.has_connectors()) else { return };
        self.fleets.retain(|f| f.vehicle != vehicle.id);
        self.fleets.push(Fleet { vehicle: vehicle.id, searching: vec![false; logic.connectors().len()] });
    }

    /// A vehicle goes: its connections end without a word to anybody, as
    /// at the original's teardown (`sub_1403D4290`).
    pub(super) fn remove(&mut self, vehicle: u32, space: &mut Space) {
        let mut i = 0;
        while i < self.links.len() {
            let link = self.links[i];
            if link.a.0 != vehicle && link.b.0 != vehicle {
                i += 1;
                continue;
            }
            if let Some(joint) = link.joint {
                space.remove_joint(joint);
            }
            // Both ends: the vehicle may be taken in again. An end on
            // another vehicle is parted from it at the next pass; one of
            // the same vehicle goes with it.
            self.orphans.extend([link.a, link.b]);
            self.crossing -= usize::from(link.crosses());
            self.links.swap_remove(i);
        }
        self.fleets.retain(|f| f.vehicle != vehicle);
        // Reactor parts are let go silently too (`sub_1403D4290` clears
        // both ends' `+1176`).
        let mut i = 0;
        while i < self.grips.len() {
            let g = self.grips[i];
            if g.a.0 != vehicle && g.b.0 != vehicle {
                i += 1;
                continue;
            }
            if let Some(joint) = g.joint {
                space.remove_joint(joint);
            }
            for end in [g.a, g.b] {
                if end.0 != vehicle {
                    self.grip_orphans.push(end);
                }
            }
            self.grips.swap_remove(i);
        }
        self.reactors.retain(|v| *v != vehicle);
        let mut i = 0;
        while i < self.docks.len() {
            let link = self.docks[i];
            if link.a.0 != vehicle && link.b.0 != vehicle {
                i += 1;
                continue;
            }
            if let Some(joint) = link.joint {
                space.remove_joint(joint);
            }
            self.dock_orphans.extend([link.a, link.b]);
            self.crossing -= usize::from(link.crosses());
            self.docks.swap_remove(i);
        }
    }

    /// Two docks are docked (`docks`).
    pub(super) fn add_dock(&mut self, link: Link) {
        self.crossing += usize::from(link.crosses());
        self.docks.push(link);
    }

    /// The rope hooks whose electricity is joined across two vehicles,
    /// as the rope manager wants them now: each pair of ends (vehicle,
    /// electric slot). Links no longer wanted go, new ones are made with
    /// the two slots' networks; one whose slot is in no network carries
    /// nothing, as a dock's.
    pub(super) fn has_rope_electric(&self) -> bool {
        !self.ropes.is_empty()
    }

    pub(super) fn sync_rope_electric(&mut self, vehicles: &[Vehicle], wanted: &[[(u32, u32); 2]]) {
        let mut i = 0;
        while i < self.ropes.len() {
            let l = &self.ropes[i];
            if wanted.iter().any(|w| *w == [l.a, l.b]) {
                i += 1;
            } else {
                let link = self.ropes.swap_remove(i);
                self.crossing -= usize::from(link.crosses());
            }
        }
        for &[a, b] in wanted {
            if self.ropes.iter().any(|l| [l.a, l.b] == [a, b]) {
                continue;
            }
            let net = |end: (u32, u32)| logic_of(vehicles, end.0).map_or(power::NONE, |l| l.drive().power.net_of(end.1));
            let nets = [net(a), net(b)];
            let electric = nets.iter().all(|n| *n != power::NONE).then_some(Shared { nets, ..Shared::default() });
            let link = Link::dock(a, b, None, electric);
            self.crossing += usize::from(link.crosses());
            self.ropes.push(link);
        }
    }

    /// The link of a docked dock, taken out.
    pub(super) fn take_dock(&mut self, end: (u32, u32)) -> Option<Link> {
        let at = self.docks.iter().position(|l| l.a == end || l.b == end)?;
        let link = self.docks.swap_remove(at);
        self.crossing -= usize::from(link.crosses());
        Some(link)
    }

    pub(super) fn docks(&self) -> Vec<Link> {
        self.docks.clone()
    }

    /// Docks whose partner went, to be cleared.
    pub(super) fn take_dock_orphans(&mut self) -> Vec<(u32, u32)> {
        std::mem::take(&mut self.dock_orphans)
    }

    /// What joins the electricity of two docks (`sub_1402ECDD0`
    /// 0x1402ED330: each one's link `+464` the other's slot `+416`): one
    /// network within a vehicle (`Grid::relay`), a shared store between
    /// two.
    pub(super) fn dock_electric(&mut self, vehicles: &mut [Vehicle], a: (u32, u32), b: (u32, u32)) -> Option<Shared> {
        let slot = |vehicles: &[Vehicle], end: (u32, u32)| logic_of(vehicles, end.0).and_then(|l| l.moving().doors.get(end.1 as usize)).map(|d| d.electric);
        let (sa, sb) = (slot(vehicles, a)?, slot(vehicles, b)?);
        if a.0 == b.0 {
            if let Some(logic) = logic_mut(vehicles, a.0) {
                logic.drive_mut().power.relay(sa, sb, true);
            }
            return None;
        }
        let nets = [logic_of(vehicles, a.0)?.drive().power.net_of(sa), logic_of(vehicles, b.0)?.drive().power.net_of(sb)];
        nets.iter().all(|n| *n != power::NONE).then_some(Shared { nets, ..Shared::default() })
    }

    /// The same parted (`sub_1402EDE20`: both links null).
    pub(super) fn dock_unlink(vehicles: &mut [Vehicle], a: (u32, u32), b: (u32, u32)) {
        if a.0 != b.0 {
            return;
        }
        let slot = |vehicles: &[Vehicle], end: (u32, u32)| logic_of(vehicles, end.0).and_then(|l| l.moving().doors.get(end.1 as usize)).map(|d| d.electric);
        if let (Some(sa), Some(sb)) = (slot(vehicles, a), slot(vehicles, b)) {
            if let Some(logic) = logic_mut(vehicles, a.0) {
                logic.drive_mut().power.relay(sa, sb, false);
            }
        }
    }

    /// Event 48 for every connected end of a vehicle: the answer to
    /// `get_vehicle_state` tells a client that joins late of them.
    pub(super) fn told_of(&self, vehicle: u32, vehicles_voxel: impl Fn(u32, u32) -> Option<[i32; 3]>) -> Vec<Event> {
        let mut told = Vec::new();
        for link in &self.links {
            for (this, other) in [(link.a, link.b), (link.b, link.a)] {
                // A track's head has no partner: only the gripper tells.
                if this.0 != vehicle || (link.slider && this == link.b) {
                    continue;
                }
                if let (Some(voxel_a), Some(voxel_b)) = (vehicles_voxel(this.0, this.1), vehicles_voxel(other.0, other.1)) {
                    told.push(Event::CreateConnection { vehicle_a: this.0, voxel_a, vehicle_b: other.0, voxel_b });
                }
            }
        }
        told
    }

    /// The connector a connector is connected to (a gripper and its track
    /// hand each other no picture).
    pub(super) fn partner(&self, end: (u32, u32)) -> Option<(u32, u32)> {
        self.links.iter().filter(|l| !l.slider).find_map(|l| if l.a == end { Some(l.b) } else { (l.b == end).then_some(l.a) })
    }

    /// Two connectors held together, for tests.
    #[cfg(test)]
    pub(super) fn join(&mut self, a: (u32, u32), b: (u32, u32)) {
        self.links.push(Link::dock(a, b, None, None));
    }

    /// How many connections there are.
    pub(super) fn count(&self) -> usize {
        self.links.len()
    }

    /// Every pair of vehicles whose ticks [`Connections::before_tick`] and
    /// [`Connections::after_tick`] hand something from one to the other:
    /// a reactor grip that holds a part of the other, a connector's or a
    /// dock's link that bridges their torque islands, a hardpoint that
    /// launches the other's attachment in this tick (`launching`: its input
    /// says so before the tick), or, a cable's too, their electric networks -
    /// unless
    /// both have infinite batteries (`infinite`): then every store slot
    /// lends nothing (`Grid::lend`), the shared store has no capacity and no
    /// tick writes it back (`Grid::end`), and what is handed over is
    /// nothing, always the same. A link of values or fluids
    /// only hands nothing over in the loop (`pass_connections` before it).
    pub(super) fn joined_pairs<'a>(&'a self, infinite: impl Fn(u32) -> bool + 'a, launching: impl Fn((u32, u32)) -> bool + 'a) -> impl Iterator<Item = (u32, u32)> + 'a {
        let grips = self.grips.iter().filter(|g| g.guests.is_some()).map(|g| (g.a.0, g.b.0));
        let links = self.links.iter().chain(&self.docks).chain(&self.ropes).filter(move |l| l.torque || (l.launches && (launching(l.a) || launching(l.b))) || (l.electric.is_some() && !(infinite(l.a.0) && infinite(l.b.0))));
        grips.chain(links.map(|l| (l.a.0, l.b.0)))
    }

    /// Before a vehicle's logic ticks: the stores it shares with other
    /// vehicles, as the vehicles that ticked before it left them.
    pub(super) fn before_tick(&mut self, vehicle: &mut Vehicle) {
        let id = vehicle.id;
        // Reactor parts held across two vehicles: an end takes what the
        // other vehicle's tick wrote into its stand-in there, and the
        // stand-in here of the other end is what that end's vehicle left
        // of it.
        if let Some(nuclear) = vehicle.logic.as_mut().map(|l| l.nuclear_mut()) {
            for g in self.grips.iter_mut() {
                let Some(guests) = g.guests else { continue };
                for (side, end) in [g.a, g.b].into_iter().enumerate() {
                    if end.0 != id {
                        continue;
                    }
                    if let Some(w) = g.written[side].take() {
                        nuclear.put_written(end.1, w);
                    }
                    if let Some(state) = g.state[1 - side] {
                        nuclear.set_guest(guests[side], state);
                    }
                }
            }
        }
        // A hardpoint that ticked before this vehicle launched its
        // attachment (step B sets the partner's `+2724`, v1.15.33
        // `sub_14033AEC0`): it says "Launched" in this very tick.
        if !self.launched.is_empty() {
            if let Some(logic) = vehicle.logic.as_mut() {
                self.launched.iter().filter(|end| end.0 == id).for_each(|end| logic.connector_launched(end.1));
            }
        }
        if self.crossing == 0 {
            return;
        }
        let Some(logic) = vehicle.logic.as_mut() else { return };
        // The islands across: what the other side pushed when its vehicle
        // last ticked - in this tick when it ticked before this one.
        let net = &mut logic.drive_mut().net;
        for link in self.links.iter().filter(|l| l.torque) {
            for (side, end) in [link.a, link.b].into_iter().enumerate() {
                let (Some((rps, mass)), Some(f)) = (link.sent[1 - side], (end.0 == id).then(|| net.foreign.get_mut(link.torque_entries[side])).flatten()) else { continue };
                f.rps = rps;
                f.mass = mass;
            }
        }
        let grid = &mut logic.drive_mut().power;
        for pool in &self.pools {
            for &(vehicle, _, entry) in &pool.members {
                if let Some(f) = (vehicle == id).then(|| grid.foreign.get_mut(entry)).flatten() {
                    f.store = pool.store;
                }
            }
        }
    }

    /// After a vehicle's logic ticked: what its tick left of the stores
    /// it shares.
    pub(super) fn after_tick(&mut self, vehicle: &Vehicle) {
        let Some(logic) = vehicle.logic.as_ref() else { return };
        for g in self.grips.iter_mut() {
            let Some(guests) = g.guests else { continue };
            for (side, end) in [g.a, g.b].into_iter().enumerate() {
                if end.0 == vehicle.id {
                    g.state[side] = logic.nuclear().guest_state(end.1);
                    g.written[1 - side] = logic.nuclear().written(guests[side]);
                }
            }
        }
        if !self.links.is_empty() {
            for (k, _) in logic.connectors().iter().enumerate().filter(|(_, c)| c.launching) {
                let end = (vehicle.id, k as u32);
                let other = self.links.iter().filter(|l| l.launches).find_map(|l| if l.a == end { Some(l.b) } else { (l.b == end).then_some(l.a) });
                self.launched.extend(other);
            }
        }
        if self.crossing == 0 {
            return;
        }
        for link in self.links.iter_mut().filter(|l| l.torque) {
            for (side, end) in [link.a, link.b].into_iter().enumerate() {
                if end.0 == vehicle.id {
                    if let Some((island, _, _)) = shaft_island(logic, end.1) {
                        let i = logic.drive().net.islands[island as usize];
                        link.sent[side] = Some((i.settled, i.mass));
                    }
                }
            }
        }
        let grid = &logic.drive().power;
        for pool in &mut self.pools {
            // A vehicle has one stand-in for each of its networks in the
            // pool, all of them its store as its tick left it.
            if let Some(f) = pool.members.iter().find(|m| m.0 == vehicle.id).and_then(|m| grid.foreign.get(m.2)) {
                pool.store = f.store;
            }
        }
    }
}

/// Where a vehicle's piece puts a point of the vehicle's grid in the world,
/// and a direction.
fn placed(space: &Space, body: &Body, grid_body: u32) -> Option<(BodyId, usize, [f64; 3], sw_core::space::Frame)> {
    let piece = body.piece_of.get(grid_body as usize).copied().unwrap_or(0);
    let p = body.pieces.get(piece)?;
    Some((p.id, piece, p.centre, space.frame(p.id)?))
}

/// The grippers' half of the scan's second pass (`sub_14045B0D0`
/// 0x14045B500..0x14045BF2D): each free gripper that attracts, against
/// the heads of the chains of tracks of other bodies (the original asks
/// its tree of every track's point, 10 m about it, and goes to each
/// one's head; a gripper that passes the test below is within a cell of
/// a track of the chain, so every head is looked at here). It locks
/// when its up and the head's are along each other (either way), its
/// mating axis against the head's, and its point within 0.1 m of the
/// chain's segment, strictly between its ends: the slider from the
/// head's body to the gripper's (`sub_1402E44B0` case 5,
/// `create_constraint_slider`, collisions on), event 48 (gripper, head).
/// Event 48 goes out for each track of a passing chain within 10 m of the
/// gripper (each axis), as the original's tree finds them.
fn lock_grippers(space: &mut Space, bodies: &[Body], places: &Places, connections: &mut Connections, vehicles: &mut [Vehicle], told: &mut Vec<Event>) {
    struct Head {
        vehicle: u32,
        connector: u32,
        body: u32,
        id: BodyId,
        centre: [f64; 3],
        start: [f64; 3],
        end: [f64; 3],
        length: f32,
        up: [f64; 3],
        axis: [f64; 3],
        /// The head's piece in the world.
        rotation: [f32; 4],
        at: [f64; 3],
    }
    let mut heads = Vec::new();
    for fleet in &connections.fleets {
        let Some(logic) = logic_of(vehicles, fleet.vehicle) else { continue };
        let Some(at) = places.of(fleet.vehicle) else { continue };
        for (index, c) in logic.connectors().iter().enumerate() {
            let Some(chain) = c.chain else { continue };
            let Some((id, _, centre, frame)) = placed(space, &bodies[at], c.body) else { continue };
            let world = |v: [f64; 3]| {
                let turned = rotate(frame.rotation, [0, 1, 2].map(|i| v[i] - centre[i]));
                [0, 1, 2].map(|i| frame.centre[i] + turned[i])
            };
            heads.push(Head {
                vehicle: fleet.vehicle,
                connector: index as u32,
                body: c.body,
                id,
                centre,
                start: world(chain.start.map(f64::from)),
                end: world(chain.end.map(f64::from)),
                length: chain.length,
                up: rotate(frame.rotation, c.up),
                axis: rotate(frame.rotation, c.axis),
                rotation: frame.rotation,
                at: frame.centre,
            });
        }
    }
    if heads.is_empty() {
        return;
    }
    for f in 0..connections.free.len() {
        let g = connections.free[f];
        if g.kind != connector::types::GRIPPER || g.taken {
            continue;
        }
        let Some(cg) = logic_of(vehicles, g.vehicle).map(|l| l.connectors()[g.connector as usize]) else { continue };
        let Some(frame) = space.frame(g.id) else { continue };
        let (up, axis) = (rotate(frame.rotation, cg.up), rotate(frame.rotation, cg.axis));
        let passes = |h: &&Head| (h.vehicle, h.body) != (g.vehicle, g.body) && connector::gripper_aligned(up, axis, h.up, h.axis) && connector::on_track(h.start, h.end, h.length, g.point);
        // The original sends event 48 for every track of the tree that
        // passes, i.e. for each track of a passing chain whose box (its
        // point +-10 m) holds the gripper's point; the first locks, the
        // others find the gripper taken (`sub_140456F30` does nothing).
        let near = |h: &Head| {
            let Some(logic) = logic_of(vehicles, h.vehicle) else { return 0 };
            let tracks = logic.connectors().iter().filter(|c| c.kind == connector::types::TRACK && c.head == h.connector);
            tracks
                .filter(|c| {
                    let turned = rotate(h.rotation, [0, 1, 2].map(|i| c.point[i] - h.centre[i]));
                    (0..3).all(|i| (h.at[i] + turned[i] - g.point[i]).abs() <= connector::TRACK_REACH)
                })
                .count()
        };
        let mut passing = heads.iter().filter(passes);
        let Some(h) = passing.next() else { continue };
        let Some(ch) = logic_of(vehicles, h.vehicle).map(|l| l.connectors()[h.connector as usize]) else { continue };
        for other in std::iter::once(h).chain(passing) {
            let Some(voxel_b) = logic_of(vehicles, other.vehicle).map(|l| l.connectors()[other.connector as usize].voxel) else { continue };
            for _ in 0..near(other) {
                told.push(Event::CreateConnection { vehicle_a: g.vehicle, voxel_a: cg.voxel, vehicle_b: other.vehicle, voxel_b });
            }
        }
        let joint = (h.id != g.id).then(|| {
            let opposite = up[0] * h.up[0] + up[1] * h.up[1] + up[2] * h.up[2] < 0.0;
            let axes = connector::gripper_frames(&cg, &ch, opposite);
            // The head's frame at its cell (no magnet offset), the gripper's
            // at its connector point, each from its body's centre of mass.
            let head_at = ch.voxel.map(|v| f64::from(v) * f64::from(sw_core::definition::VOXEL));
            let gripper_centre = bodies[g.at].pieces[g.piece].centre;
            let spec = sw_core::space::JointSpec {
                slider: true,
                origins: [[0, 1, 2].map(|k| head_at[k] - h.centre[k]), [0, 1, 2].map(|k| cg.point[k] - gripper_centre[k])],
                axes,
                limits: None,
            };
            let joint = space.add_joint(h.id, g.id, &spec);
            space.wake(h.id);
            space.wake(g.id);
            joint
        });
        let (gripper, head) = ((g.vehicle, g.connector), (h.vehicle, h.connector));
        connections.links.push(Link { a: gripper, b: head, joint, slider: true, fluid: false, electric: None, torque: false, sent: [None; 2], torque_entries: [0; 2], launches: false });
        connections.free[f].taken = true;
        if let Some(logic) = logic_mut(vehicles, g.vehicle) {
            logic.set_connected(g.connector, true);
            logic.set_made(g.connector);
        }
    }
}

/// The torque island a connector's shaft is in, with its speed and mass.
fn shaft_island(logic: &sw_core::logic::Logic, connector: u32) -> Option<(u32, f32, f32)> {
    let net = &logic.drive().net;
    let slot = net.slots.get(logic.connectors().get(connector as usize)?.shaft as usize)?;
    let i = net.islands.get(slot.island as usize)?;
    Some((slot.island, i.rps, i.mass))
}

impl Physics {
    /// Every connected end is given what its partner sends; the networks
    /// and islands that connections join between vehicles are set up for
    /// the tick.
    pub(super) fn pass_connections(&mut self, vehicles: &mut [Vehicle]) {
        let c = &mut self.connections;
        for (vehicle, part) in c.grip_orphans.drain(..) {
            if let Some(logic) = logic_mut(vehicles, vehicle) {
                logic.nuclear_mut().drop_guest(part);
            }
        }
        for (vehicle, connector) in c.orphans.drain(..) {
            if let Some(logic) = logic_mut(vehicles, vehicle) {
                logic.connector_receive(connector, None);
                logic.set_connected(connector, false);
            }
        }
        for link in &c.links {
            let (Some(a), Some(b)) = (logic_of(vehicles, link.a.0), logic_of(vehicles, link.b.0)) else { continue };
            let (from_a, from_b) = (a.connector_sends(link.a.1), b.connector_sends(link.b.1));
            // Where a gripper is on its slider (`J+288`, after the last
            // step), shifted by its chain's limits for a head mirrored in z
            // (`sub_1402E6C20` 0x1402E6DF8).
            let slide = link.slider.then(|| {
                let chain = b.connectors().get(link.b.1 as usize)?.chain?;
                let mut position = self.space.joint_position(link.joint?)? as f32;
                if chain.flipped {
                    position = position + (chain.lower + chain.upper);
                }
                Some(connector::Slide { position, upper: chain.upper, lower: chain.lower })
            });
            if let Some(logic) = logic_mut(vehicles, link.b.0) {
                logic.connector_receive(link.b.1, Some(&from_a));
            }
            if let Some(logic) = logic_mut(vehicles, link.a.0) {
                match slide {
                    Some(slide) => logic.set_slide(link.a.1, slide),
                    None => logic.connector_receive(link.a.1, Some(&from_b)),
                }
            }
            // The fluid, moved by the end that made the connection.
            if link.fluid {
                exchange_fluid(vehicles, link.a, link.b);
            }
        }
        if c.crossing == 0 {
            return;
        }
        // The networks the links join, gathered into pools: a network two
        // links reach is in one pool with all their other ends.
        c.pools.clear();
        let mut pool_of: HashMap<(u32, u32), usize> = HashMap::default();
        for link in c.links.iter().chain(c.docks.iter()).chain(c.ropes.iter()) {
            let Some(shared) = link.electric else { continue };
            let ends = [(link.a.0, shared.nets[0]), (link.b.0, shared.nets[1])];
            match (pool_of.get(&ends[0]).copied(), pool_of.get(&ends[1]).copied()) {
                (None, None) => {
                    let at = c.pools.len();
                    let mut members = vec![(ends[0].0, ends[0].1, 0)];
                    if ends[1] != ends[0] {
                        members.push((ends[1].0, ends[1].1, 0));
                    }
                    c.pools.push(Pool { members, store: Store::default() });
                    for end in ends {
                        pool_of.insert(end, at);
                    }
                }
                (Some(at), None) | (None, Some(at)) => {
                    let other = if pool_of.get(&ends[0]) == Some(&at) { ends[1] } else { ends[0] };
                    c.pools[at].members.push((other.0, other.1, 0));
                    pool_of.insert(other, at);
                }
                (Some(x), Some(y)) if x == y => {}
                (Some(x), Some(y)) => {
                    let moved = std::mem::take(&mut c.pools[y].members);
                    for m in &moved {
                        pool_of.insert((m.0, m.1), x);
                    }
                    c.pools[x].members.extend(moved);
                }
            }
        }
        c.pools.retain(|p| !p.members.is_empty());
        // Each network lends into its pool's store once; with infinite
        // batteries on any of them nothing is lent nor needed. Each
        // vehicle's network then has one stand-in with that store.
        for pool in &mut c.pools {
            if !pool.members.iter().all(|m| logic_of(vehicles, m.0).is_some_and(|l| !l.drive().power.infinite)) {
                pool.members.clear();
                continue;
            }
            let mut store = Store::default();
            for m in &pool.members {
                if let Some(grid) = logic_mut(vehicles, m.0).map(|l| &mut l.drive_mut().power) {
                    let s = grid.lend(m.1);
                    store.capacity += s.capacity;
                    store.charge += s.charge;
                }
            }
            pool.store = store;
            for m in &mut pool.members {
                if let Some(grid) = logic_mut(vehicles, m.0).map(|l| &mut l.drive_mut().power) {
                    m.2 = grid.foreign.len();
                    grid.foreign.push(Foreign { net: m.1, store });
                }
            }
        }
        for link in c.links.iter_mut().chain(c.docks.iter_mut()).chain(c.ropes.iter_mut()) {
            let ends = [link.a, link.b];
            if link.torque {
                // Each island is given what the other pushed when its
                // vehicle last ticked ([`Connections::before_tick`] puts in
                // this tick's for a vehicle that ticks after the other).
                let island = |vehicles: &[Vehicle], end: (u32, u32)| shaft_island(logic_of(vehicles, end.0)?, end.1);
                if let (Some(x), Some(y)) = (island(vehicles, ends[0]), island(vehicles, ends[1])) {
                    for (side, (end, mine, theirs)) in [(ends[0], x, y), (ends[1], y, x)].into_iter().enumerate() {
                        let (rps, mass) = link.sent[1 - side].unwrap_or((theirs.1, theirs.2));
                        if let Some(logic) = logic_mut(vehicles, end.0) {
                            let net = &mut logic.drive_mut().net;
                            link.torque_entries[side] = net.foreign.len();
                            net.foreign.push(torque::Foreign { island: mine.0, rps, mass });
                        }
                    }
                }
            }
        }
    }

    /// After every vehicle's logic ticked: the store slots that lent to a
    /// shared store are paid back at the level it came to, and the
    /// networks and islands are parted again until the next tick.
    pub(super) fn settle_connections(&mut self, vehicles: &mut [Vehicle]) {
        let c = &mut self.connections;
        // Every network of a pool is paid back once, at the level its one
        // store came to (also when the last link went in this tick).
        for pool in c.pools.drain(..) {
            let ratio = if pool.store.capacity > 0.0 { pool.store.charge / pool.store.capacity } else { 0.0 };
            for &(vehicle, net, _) in &pool.members {
                if let Some(logic) = logic_mut(vehicles, vehicle) {
                    logic.drive_mut().power.repay(net, ratio);
                }
            }
        }
        if c.crossing == 0 {
            return;
        }
        for link in c.links.iter_mut().chain(c.docks.iter_mut()).chain(c.ropes.iter_mut()) {
            let ends = [link.a, link.b];
            if link.crosses() {
                for end in ends {
                    if let Some(logic) = logic_mut(vehicles, end.0) {
                        let drive = logic.drive_mut();
                        drive.power.foreign.clear();
                        drive.net.foreign.clear();
                    }
                }
            }
        }
    }

    /// The scan (`sub_14045B0D0`): releases, pulls and locks. Returns what
    /// everyone is to be told.
    pub(super) fn scan_connections(&mut self, vehicles: &mut [Vehicle]) -> Vec<Event> {
        let mut told = Vec::new();
        if self.connections.fleets.is_empty() {
            return told;
        }
        let Physics { space, bodies, places, connections, .. } = self;
        connections.launched.clear();
        // Pass 1: an end that no longer attracts lets go.
        let mut i = 0;
        while i < connections.links.len() {
            let link = connections.links[i];
            // A hardpoint body that launched in its tick set its partner's
            // `is_launch` there (step B, `sub_1402E6C20`: `partner+... =
            // 1` before this scan lets the pair go), so the missile is told
            // "Launched" though the link goes now. What `pass_connections`
            // hands on comes a tick late and would find no link.
            // One whose vehicle ticks after the launcher's had it already
            // (`before_tick`).
            let launching = |end: (u32, u32)| logic_of(vehicles, end.0).and_then(|l| l.connectors().get(end.1 as usize)).is_some_and(|c| c.launching);
            let launched = [launching(link.a), launching(link.b)];
            for (from, to) in [(0, link.b), (1, link.a)] {
                if !link.slider && launched[from] {
                    if let Some(logic) = logic_mut(vehicles, to.0) {
                        logic.connector_launched(to.1);
                    }
                }
            }
            let attracts = |end: (u32, u32)| logic_of(vehicles, end.0).and_then(|l| l.connectors().get(end.1 as usize)).map(|c| (c.is_attracting, c.voxel));
            let (Some(a), Some(mut b)) = (attracts(link.a), attracts(link.b)) else {
                i += 1;
                continue;
            };
            // A track's head is no partner: only the gripper lets go
            // (the scan's first loop stops at type 6 before its test).
            if link.slider {
                b.0 = true;
            }
            if a.0 && b.0 {
                // A gripper's brake, as its tick told it (`sub_1400F8FB0`,
                // applied before the next step).
                if let (true, Some(joint)) = (link.slider, link.joint) {
                    if let Some((on, force, speed)) = logic_mut(vehicles, link.a.0).and_then(|l| l.take_motor(link.a.1)) {
                        space.drive_slider(joint, on, f64::from(force), f64::from(speed));
                    }
                }
                i += 1;
                continue;
            }
            if let Some(joint) = link.joint {
                space.remove_joint(joint);
            }
            // Within one vehicle the relay and the bridge part.
            if link.a.0 == link.b.0 {
                if let Some(logic) = logic_mut(vehicles, link.a.0) {
                    logic.connector_couple(link.a.1, link.b.1, false);
                }
            }
            for end in [link.a, link.b] {
                if let Some(logic) = logic_mut(vehicles, end.0) {
                    logic.connector_receive(end.1, None);
                    logic.set_connected(end.1, false);
                }
            }
            let (vehicle_id, voxel) = if !a.0 { (link.a.0, a.1) } else { (link.b.0, b.1) };
            told.push(Event::DestroyConnection { vehicle_id, voxel });
            connections.crossing -= usize::from(link.crosses());
            connections.links.swap_remove(i);
        }
        // Targets are counted anew.
        for fleet in &connections.fleets {
            if let Some(logic) = logic_mut(vehicles, fleet.vehicle) {
                for index in 0..logic.connectors().len() as u32 {
                    if logic.connectors()[index as usize].targets != 0 {
                        logic.set_targets(index, 0);
                    }
                }
            }
        }
        // The free attracting ends, where they are now.
        let free = &mut connections.free;
        free.clear();
        for fleet in &mut connections.fleets {
            let Some(logic) = logic_of(vehicles, fleet.vehicle) else { continue };
            let Some(at) = places.of(fleet.vehicle) else { continue };
            let body: &Body = &bodies[at];
            for (index, c) in logic.connectors().iter().enumerate() {
                let searching = c.searching();
                let fresh = searching && !fleet.searching.get(index).copied().unwrap_or(false);
                if let Some(s) = fleet.searching.get_mut(index) {
                    *s = searching;
                }
                if !searching {
                    continue;
                }
                let piece = body.piece_of.get(c.body as usize).copied().unwrap_or(0);
                let Some(p) = body.pieces.get(piece) else { continue };
                let Some(frame) = space.frame(p.id) else { continue };
                let world = |v: [f64; 3]| {
                    let turned = rotate(frame.rotation, [0, 1, 2].map(|i| v[i] - p.centre[i]));
                    [0, 1, 2].map(|i| frame.centre[i] + turned[i])
                };
                let point = world(c.point);
                let mut sides = [[0.0; 3]; 4];
                for (k, s) in c.side_points().iter().enumerate() {
                    sides[k] = world(*s);
                }
                free.push(Free {
                    cell: point.map(|v| (v / CELL).floor() as i64),
                    vehicle: fleet.vehicle,
                    connector: index as u32,
                    body: c.body,
                    piece,
                    at,
                    id: p.id,
                    mass: p.mass,
                    point,
                    sides,
                    side_count: c.side_points().len(),
                    kind: c.kind,
                    releases: c.releases,
                    magnet_force: c.magnet_force,
                    power: logic.drive().power.held_level(c.electric),
                    targets: 0,
                    active: fresh || !frame.asleep,
                    taken: false,
                });
            }
        }
        // The free grippers look for tracks.
        if free.iter().any(|f| f.kind == connector::types::GRIPPER) {
            lock_grippers(space, bodies, places, connections, vehicles, &mut told);
        }
        let free = &mut connections.free;
        if free.len() < 2 {
            return told;
        }
        free.sort_unstable_by_key(|f| f.cell);
        // Pass 2: from every end that moves or just began to attract, to
        // those near it.
        for i in 0..free.len() {
            if !free[i].active || free[i].taken {
                continue;
            }
            'near: for d in 0..27i64 {
                let cell = [d % 3 - 1, d / 3 % 3 - 1, d / 9 - 1];
                let cell: [i64; 3] = std::array::from_fn(|k| free[i].cell[k].saturating_add(cell[k]));
                let start = free.partition_point(|f| f.cell < cell);
                let end = start + free[start..].partition_point(|f| f.cell == cell);
                for j in start..end {
                    let (a, b) = (&free[i], &free[j]);
                    // A pair of two that move is looked at once.
                    if j == i || b.taken || (b.active && j < i) {
                        continue;
                    }
                    if !connector::mates(a.kind, b.kind) || (a.vehicle == b.vehicle && a.body == b.body) {
                        continue;
                    }
                    let (a, b) = (*a, *b);
                    // The pulls (step C): the scan records each pair as a
                    // target of both ends each time it visits either, so
                    // twice for each.
                    let d = [0, 1, 2].map(|k| b.point[k] - a.point[k]);
                    let lighter = if a.mass.min(b.mass) > 0.0 { a.mass.min(b.mass) } else { a.mass.max(b.mass) };
                    let times = f64::from(connector::PULLS_PER_PAIR);
                    // Only magnets (the kinds without the release flag)
                    // pull and draw for it.
                    if d.iter().map(|v| v * v).sum::<f64>() < connector::PULL_SQUARED {
                        if !a.releases {
                            free[i].targets += connector::PULLS_PER_PAIR;
                        }
                        if !b.releases {
                            free[j].targets += connector::PULLS_PER_PAIR;
                        }
                    }
                    for (me, there, from) in [(&a, &b, a.point), (&b, &a, b.point)] {
                        let towards = [0, 1, 2].map(|k| there.point[k] - from[k]);
                        if let Some(f) = connector::pull(me.releases, me.magnet_force, towards, lighter, me.power, 1.0) {
                            space.push(me.id, f.map(|v| v * times), from, Wake::Always);
                        }
                        if connector::pulls_by_sides(me.kind) {
                            for s in &me.sides[..me.side_count] {
                                for t in &there.sides[..there.side_count] {
                                    let towards = [0, 1, 2].map(|k| t[k] - s[k]);
                                    if let Some(f) = connector::pull(me.releases, me.magnet_force, towards, lighter, me.power, connector::SIDE_PULL) {
                                        space.push(me.id, f.map(|v| v * times), *s, Wake::Always);
                                    }
                                }
                            }
                        }
                    }
                    if !connector::locks(a.kind, a.point, &a.sides[..a.side_count], b.point, &b.sides[..b.side_count]) {
                        continue;
                    }
                    // They lock: `a` made the connection.
                    let (Some(ca), Some(cb)) = (
                        logic_of(vehicles, a.vehicle).map(|l| l.connectors()[a.connector as usize]),
                        logic_of(vehicles, b.vehicle).map(|l| l.connectors()[b.connector as usize]),
                    ) else {
                        continue;
                    };
                    let joint = if a.id == b.id {
                        None
                    } else {
                        let (pa, pb) = (&bodies[a.at].pieces[a.piece], &bodies[b.at].pieces[b.piece]);
                        // The two connectors' own points, as the original
                        // gives them to its constraint (`sub_1402E44B0`): a
                        // pair locked apart is pulled together by the
                        // joint, at the rate Bullet's rows take an error
                        // back - a fifth a sub-step (`m_erp` 0.2; fixed:
                        // Spring2 stop ERP 0.2, ball: tau 0.3 within the
                        // solver's 0.2), which the bond's softness
                        // (`joint_softness`) is set to. Without the
                        // velocity Bullet's Baumgarte leaves: the library
                        // takes its correction back out.
                        let origins = [[0, 1, 2].map(|k| ca.point[k] - pa.centre[k]), [0, 1, 2].map(|k| cb.point[k] - pb.centre[k])];
                        let spec = match connector::bond(a.kind) {
                            Bond::Fixed => {
                                // The quarter-turn snap: the partner's
                                // axis against this one's, its up at the
                                // nearest quarter turn.
                                let align = space.frame(a.id).zip(space.frame(b.id)).map(|(fa, fb)| {
                                    let [axis_a, up_a] = [ca.axis, ca.up].map(|v| rotate(fa.rotation, v));
                                    let [axis_b, up_b] = [cb.axis, cb.up].map(|v| rotate(fb.rotation, v));
                                    [axis_b, up_b, axis_a.map(|v| -v), connector::snapped_up(axis_a, up_a, up_b, ca.mirror, cb.mirror)]
                                });
                                BondSpec::Fixed { origins, align }
                            }
                            Bond::Ball => BondSpec::Ball { origins },
                            Bond::Hinge => BondSpec::Hinge { origins, axis: ca.pin },
                        };
                        space.add_bond(a.id, b.id, &spec)
                    };
                    let (ends_a, ends_b) = ((a.vehicle, a.connector), (b.vehicle, b.connector));
                    let (electric, torque) = if a.vehicle == b.vehicle {
                        if let Some(logic) = logic_mut(vehicles, a.vehicle) {
                            logic.connector_couple(a.connector, b.connector, true);
                        }
                        (None, false)
                    } else {
                        crossing(vehicles, ends_a, ends_b)
                    };
                    let fluid = ca.fluid != connector::NONE && cb.fluid != connector::NONE;
                    let launches = ends_a.0 != ends_b.0 && [ca.kind, cb.kind].contains(&connector::types::HARDPOINT_BODY);
                    let link = Link { a: ends_a, b: ends_b, joint, slider: false, fluid, electric, torque, sent: [None; 2], torque_entries: [0; 2], launches };
                    connections.crossing += usize::from(link.crosses());
                    connections.links.push(link);
                    free[i].taken = true;
                    free[j].taken = true;
                    told.push(Event::CreateConnection { vehicle_a: a.vehicle, voxel_a: ca.voxel, vehicle_b: b.vehicle, voxel_b: cb.voxel });
                    for end in [ends_a, ends_b] {
                        if let Some(logic) = logic_mut(vehicles, end.0) {
                            logic.set_connected(end.1, true);
                        }
                    }
                    if let Some(logic) = logic_mut(vehicles, a.vehicle) {
                        logic.set_made(a.connector);
                    }
                    break 'near;
                }
            }
        }
        // What each end pulled toward, for what it draws.
        for f in free.iter().filter(|f| f.targets > 0 && !f.taken) {
            if let Some(logic) = logic_mut(vehicles, f.vehicle) {
                logic.set_targets(f.connector, f.targets);
            }
        }
        told
    }

    /// What a client that asks for a vehicle's state is told of its
    /// connections: event 48 for each connected end of it.
    pub fn connection_events(&self, vehicles: &[Vehicle], vehicle: u32) -> Vec<Event> {
        let mut told = self.connections.told_of(vehicle, |v, c| logic_of(vehicles, v).and_then(|l| l.connectors().get(c as usize)).map(|c| c.voxel));
        // The docked docks too (0x14069B553..: connectors, class 29).
        let voxel = |v: u32, d: u32| logic_of(vehicles, v).and_then(|l| l.moving().doors.get(d as usize)).and_then(|d| d.dock).map(|k| k.voxel);
        for link in &self.connections.docks {
            for (this, other) in [(link.a, link.b), (link.b, link.a)] {
                if this.0 != vehicle {
                    continue;
                }
                if let (Some(voxel_a), Some(voxel_b)) = (voxel(this.0, this.1), voxel(other.0, other.1)) {
                    told.push(Event::CreateConnection { vehicle_a: this.0, voxel_a, vehicle_b: other.0, voxel_b });
                }
            }
        }
        // And the reactor parts that hold each other (request 41 names
        // class 54 among those it tells of, `joints.md` 4.5).
        let voxel = |v: u32, p: u32| logic_of(vehicles, v).and_then(|l| l.nuclear().parts.get(p as usize)?.mount.map(|m| m.voxel));
        for g in &self.connections.grips {
            for (this, other) in [(g.a, g.b), (g.b, g.a)] {
                if this.0 != vehicle {
                    continue;
                }
                if let (Some(voxel_a), Some(voxel_b)) = (voxel(this.0, this.1), voxel(other.0, other.1)) {
                    told.push(Event::CreateConnection { vehicle_a: this.0, voxel_a, vehicle_b: other.0, voxel_b });
                }
            }
        }
        told
    }

    /// The reactor parts' half of the scan (`sub_14045B0D0`, its last two
    /// loops over the list `MGR+88`; `reference/notes/steam.md` 4.1) **[D]**. Over every
    /// class-54 part, in the list's order: one that grips and holds nothing
    /// is a free end, its connector point `P = M (0.25 voxel - com + 0.25 R
    /// magnet_offset)` in the world; one that holds something and no longer
    /// grips (an assembly damaged or told to release) lets go
    /// (`sub_140457270`: both bodies roused, the constraint gone, both ends'
    /// `+1176` cleared) and everyone but the host is told with event 49
    /// (its vehicle, its voxel). Then each free end that still holds
    /// nothing looks at every other free end that holds nothing, of
    /// another body: within 0.15 m (`d^2 < 0.0225`) and with each of its
    /// four side points (`magnet_offset + (0,0,1), (1,0,0), (0,0,-1),
    /// (-1,0,0)`, 0x1409AED70 / 0 / 0x1409AE810) within `sqrt(0.0045)` of
    /// one of the other's, they lock (`sub_140456F30` -> `sub_140331650`,
    /// when neither holds anything yet; the host's fixed constraint
    /// between their bodies, as the large connector's) and everyone but
    /// the host is told with event 48 - whether they locked or not, as the
    /// original. The attraction targets the scan records within 10 m and
    /// 5 m (`+1192`, `+1216`) are read by nothing else in the server and are
    /// left out.
    pub(super) fn scan_reactors(&mut self, vehicles: &mut [Vehicle]) -> Vec<Event> {
        let mut told = Vec::new();
        if self.connections.reactors.is_empty() {
            return told;
        }
        let Physics { space, bodies, places, connections, .. } = self;
        struct FreeEnd {
            vehicle: u32,
            part: u32,
            body: u32,
            voxel: [i32; 3],
            id: BodyId,
            at: usize,
            piece: usize,
            point: [f64; 3],
            sides: [[f64; 3]; 4],
        }
        let mut free: Vec<FreeEnd> = Vec::new();
        let reactors = connections.reactors.clone();
        let slots: HashMap<u32, usize> = vehicles.iter().enumerate().map(|(slot, v)| (v.id, slot)).collect();
        fn part_of<'a>(vehicles: &'a [Vehicle], slots: &HashMap<u32, usize>, vehicle: u32, part: u32) -> Option<&'a sw_core::nuclear::Part> {
            let logic = vehicles[*slots.get(&vehicle)?].logic.as_ref()?;
            logic.nuclear().parts.get(part as usize)
        }
        // Pass 1.
        for vehicle in reactors {
            let Some(at) = places.of(vehicle) else { continue };
            let count = slots.get(&vehicle).and_then(|slot| vehicles[*slot].logic.as_ref()).map_or(0, |l| l.nuclear().parts.len());
            for part in 0..count as u32 {
                let Some(p) = part_of(vehicles, &slots, vehicle, part).filter(|p| !p.guest) else { continue };
                let Some(m) = p.mount else { continue };
                if p.grip && p.core == sw_core::nuclear::NONE {
                    let body: &Body = &bodies[at];
                    let piece = body.piece_of.get(m.body as usize).copied().unwrap_or(0);
                    let Some(pc) = body.pieces.get(piece) else { continue };
                    let Some(frame) = space.frame(pc.id) else { continue };
                    let world = |v: [f64; 3]| {
                        let turned = rotate(frame.rotation, [0, 1, 2].map(|i| v[i] - pc.centre[i]));
                        [0, 1, 2].map(|i| frame.centre[i] + turned[i])
                    };
                    let mut sides = [[0.0; 3]; 4];
                    for (k, s) in m.side_points().iter().take(4).enumerate() {
                        sides[k] = world(*s);
                    }
                    free.push(FreeEnd { vehicle, part, body: m.body, voxel: m.voxel, id: pc.id, at, piece, point: world(m.point), sides });
                } else if p.core != sw_core::nuclear::NONE && !p.grip {
                    let voxel = m.voxel;
                    release_grip(connections, space, vehicles, (vehicle, part));
                    told.push(Event::DestroyConnection { vehicle_id: vehicle, voxel });
                }
            }
        }
        // Pass 2: of each end those in the cells around its own, wider than
        // two that lock are apart, in their order.
        let holds = |vehicles: &[Vehicle], e: &FreeEnd| part_of(vehicles, &slots, e.vehicle, e.part).map_or(true, |p| p.core != sw_core::nuclear::NONE);
        let cell = |e: &FreeEnd| e.point.map(|v| (v / 0.2).floor() as i64);
        let mut cells: Vec<([i64; 3], usize)> = free.iter().enumerate().map(|(i, e)| (cell(e), i)).collect();
        cells.sort_unstable();
        let mut near = Vec::new();
        for i in 0..free.len() {
            if holds(vehicles, &free[i]) {
                continue;
            }
            let own = cell(&free[i]);
            near.clear();
            for d in 0..27i64 {
                let cell = [d % 3 - 1, d / 3 % 3 - 1, d / 9 - 1];
                let cell: [i64; 3] = std::array::from_fn(|k| own[k].saturating_add(cell[k]));
                let from = cells.partition_point(|c| c.0 < cell);
                near.extend(cells[from..].iter().take_while(|c| c.0 == cell).map(|c| c.1));
            }
            near.sort_unstable();
            let mut met = 0;
            for &j in &near {
                #[cfg(test)]
                {
                    connections.looked += 1;
                }
                let (a, b) = (&free[i], &free[j]);
                if i == j || (a.vehicle == b.vehicle && a.body == b.body) {
                    continue;
                }
                let dx = b.point[0] - a.point[0];
                let d2 = (b.point[1] - a.point[1]) * (b.point[1] - a.point[1]) + dx * dx + (b.point[2] - a.point[2]) * (b.point[2] - a.point[2]);
                if !(d2 < 25.0 && d2 < f64::from(0.0225f32)) {
                    continue;
                }
                let matched = a.sides.iter().all(|s| {
                    b.sides.iter().any(|t| {
                        let d = ((t[1] - s[1]) * (t[1] - s[1]) + (t[0] - s[0]) * (t[0] - s[0]) + (t[2] - s[2]) * (t[2] - s[2])) as f32;
                        d < 0.0045f32
                    })
                });
                if !matched || holds(vehicles, b) {
                    continue;
                }
                // Not the original's: more than a few in one place are the
                // work of somebody who wants everybody told of all of them.
                met += 1;
                if met > MEETINGS {
                    break;
                }
                let (ea, eb) = ((a.vehicle, a.part), (b.vehicle, b.part));
                let (va, vb) = ((a.vehicle, a.voxel), (b.vehicle, b.voxel));
                let pieces = [(a.id, a.at, a.piece), (b.id, b.at, b.piece)];
                lock_grip(connections, space, bodies, vehicles, ea, eb, pieces);
                told.push(Event::CreateConnection { vehicle_a: va.0, voxel_a: va.1, vehicle_b: vb.0, voxel_b: vb.1 });
            }
        }
        told
    }

    /// How many connections are made now.
    pub fn connections(&self) -> usize {
        self.connections.count()
    }
}

/// A reactor part lets go of what it holds (the class-54 branch of
/// `sub_140457270`): the constraint goes (which rouses both bodies), and
/// both ends hold nothing.
fn release_grip(connections: &mut Connections, space: &mut Space, vehicles: &mut [Vehicle], end: (u32, u32)) {
    match connections.grips.iter().position(|g| g.a == end || g.b == end) {
        Some(i) => {
            let g = connections.grips.swap_remove(i);
            if let Some(joint) = g.joint {
                space.remove_joint(joint);
            }
            match g.guests {
                Some(_) => {
                    for e in [g.a, g.b] {
                        if let Some(logic) = logic_mut(vehicles, e.0) {
                            logic.nuclear_mut().drop_guest(e.1);
                        }
                    }
                }
                None => {
                    if let Some(logic) = logic_mut(vehicles, end.0) {
                        logic.nuclear_mut().release(end.1);
                    }
                }
            }
        }
        None => {
            if let Some(logic) = logic_mut(vehicles, end.0) {
                logic.nuclear_mut().release(end.1);
            }
        }
    }
}

/// Two reactor parts lock (`sub_140456F30`: both found and neither holding
/// anything; `sub_140331650`): each holds the other - across two vehicles
/// through stand-ins - and the host holds their bodies together with a
/// fixed constraint on frames at each one's connector point, the second's
/// turned as the large connector's partner is (`connector::snapped_up`;
/// the same `R1` and quarter-turn steps on `connector_up` and
/// `connector_axis`, 0x140331650). `pieces` are each end's rigid body, its
/// place in `bodies` and its piece.
fn lock_grip(
    connections: &mut Connections,
    space: &mut Space,
    bodies: &[Body],
    vehicles: &mut [Vehicle],
    a: (u32, u32),
    b: (u32, u32),
    pieces: [(BodyId, usize, usize); 2],
) {
    let part = |vehicles: &[Vehicle], e: (u32, u32)| logic_of(vehicles, e.0).and_then(|l| l.nuclear().parts.get(e.1 as usize)).cloned();
    let (Some(pa), Some(pb)) = (part(vehicles, a), part(vehicles, b)) else { return };
    if pa.core != sw_core::nuclear::NONE || pb.core != sw_core::nuclear::NONE {
        return;
    }
    let (Some(ma), Some(mb)) = (pa.mount, pb.mount) else { return };
    let guests = if a.0 == b.0 {
        if !logic_mut(vehicles, a.0).is_some_and(|l| l.nuclear_mut().lock(a.1, b.1)) {
            return;
        }
        None
    } else {
        let ga = logic_mut(vehicles, a.0).and_then(|l| l.nuclear_mut().add_guest(a.1, &pb));
        let gb = logic_mut(vehicles, b.0).and_then(|l| l.nuclear_mut().add_guest(b.1, &pa));
        match (ga, gb) {
            (Some(ga), Some(gb)) => Some([ga, gb]),
            _ => {
                // Undo the half that was made.
                for (e, g) in [(a, ga), (b, gb)] {
                    if g.is_some() {
                        if let Some(logic) = logic_mut(vehicles, e.0) {
                            logic.nuclear_mut().drop_guest(e.1);
                        }
                    }
                }
                return;
            }
        }
    };
    let [(ida, at_a, piece_a), (idb, at_b, piece_b)] = pieces;
    let joint = if ida == idb {
        None
    } else {
        let (qa, qb) = (&bodies[at_a].pieces[piece_a], &bodies[at_b].pieces[piece_b]);
        let origins = [[0, 1, 2].map(|k| ma.point[k] - qa.centre[k]), [0, 1, 2].map(|k| mb.point[k] - qb.centre[k])];
        let align = space.frame(ida).zip(space.frame(idb)).map(|(fa, fb)| {
            let [axis_a, up_a] = [ma.axis, ma.up].map(|v| rotate(fa.rotation, v));
            let [axis_b, up_b] = [mb.axis, mb.up].map(|v| rotate(fb.rotation, v));
            [axis_b, up_b, axis_a.map(|v| -v), connector::snapped_up(axis_a, up_a, up_b, ma.mirror, mb.mirror)]
        });
        space.add_bond(ida, idb, &BondSpec::Fixed { origins, align })
    };
    let state = [
        logic_of(vehicles, a.0).and_then(|l| l.nuclear().guest_state(a.1)),
        logic_of(vehicles, b.0).and_then(|l| l.nuclear().guest_state(b.1)),
    ];
    connections.grips.push(Grip { a, b, joint, guests, state, written: [None; 2] });
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::physics::tests::floored;
    use sw_proto::Transform;

    const UP: &str = "r=\"1,0,0,0,1,0,0,0,1\"";

    fn rom() -> Option<std::path::PathBuf> {
        match std::env::var("SW_GAME_ROM") {
            Ok(rom) => Some(rom.into()),
            Err(_) => {
                eprintln!("SW_GAME_ROM is not set: nothing checked");
                None
            }
        }
    }

    fn vehicle(text: &str, rom: &std::path::Path, pos: [f64; 3], id: u32) -> Vehicle {
        let mut catalog = sw_core::definition::Catalog::new(rom.join("data/definitions"));
        let mut definition = crate::vehicle::Definition::parse(text, Some(&mut catalog)).unwrap();
        assert!(definition.hull.is_some(), "not weighed: {:?}", definition.unweighed);
        let logic = definition.logic.take();
        Vehicle { transform: Transform { pos, ..Transform::default() }, definition, logic, ..crate::vehicle::tests::small(id) }
    }

    /// Whether the vehicles of `a_fault_in_a_joined_run_is_passed_on` have
    /// theirs now.
    static FAULT: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

    /// Called in every vehicle's tick.
    pub(in crate::physics) fn in_a_tick(vehicle: u32) {
        match vehicle {
            987_001 if FAULT.load(std::sync::atomic::Ordering::Relaxed) => panic!("a fault in a vehicle's tick"),
            987_003 => sw_script::turn::ordered(|| ()),
            _ => {}
        }
    }

    /// A static vehicle with a battery and a hook for electric cables, and
    /// `rope`, a rope link of its document.
    fn cabled(rom: &std::path::Path, id: u32, x: i32, rope: &str) -> Vehicle {
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"{id}\"><components><c d=\"battery_medium\"><o {UP}><vp x=\"{x}\" y=\"9\"/></o></c>\
             <c d=\"rope_hook_composite\"><o {UP}><vp x=\"{x}\" y=\"5\"/></o></c></components></body></bodies><logic_node_links>{rope}\
             <logic_node_link type=\"4\"><voxel_pos_0 x=\"{x}\" y=\"5\"/><voxel_pos_1 x=\"{x}\" y=\"10\" z=\"1\"/></logic_node_link></logic_node_links></vehicle>"
        );
        let mut v = vehicle(&text, rom, [0.0, 50.0, 0.0], id);
        v.group_id = 7;
        v
    }

    const CABLE: &str = "<logic_node_link type=\"8\"><voxel_pos_0 y=\"6\"/><voxel_pos_1 x=\"30\" y=\"6\"/></logic_node_link>";

    /// Two vehicles that only an electric cable joins hand each other their
    /// networks' store: one thread ticks them, in their order. With
    /// infinite batteries nothing goes across.
    #[test]
    fn an_electric_cable_joins_two_vehicles_ticks() {
        let Some(rom) = rom() else { return };
        let mut vehicles = vec![cabled(&rom, 1, 0, CABLE), cabled(&rom, 2, 30, ""), cabled(&rom, 3, 60, "")];
        let mut physics = Physics::new(None, Vec::new());
        assert!(vehicles.iter_mut().all(|v| physics.add(v)));
        for tick in 1..=3 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
        }
        assert!(physics.connections.has_rope_electric());
        assert_eq!(physics.joined_groups(&vehicles), [0, 0, 2]);
        for v in &mut vehicles {
            v.logic.as_mut().unwrap().set_infinite_batteries(true);
        }
        assert_eq!(physics.joined_groups(&vehicles), [0, 1, 2]);
    }

    /// A panic in the tick of the first of two joined vehicles, while a
    /// third on another thread waits for its turn after both: the tick ends
    /// and panics as well (the server's own threads end the process at
    /// once).
    #[test]
    fn a_fault_in_a_joined_run_is_passed_on() {
        let Some(rom) = rom() else { return };
        let (ended, end) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut vehicles = vec![cabled(&rom, 987_001, 0, CABLE), cabled(&rom, 987_002, 30, ""), cabled(&rom, 987_003, 60, "")];
            let mut physics = Physics::new(None, Vec::new());
            assert!(vehicles.iter_mut().all(|v| physics.add(v)));
            for tick in 1..=3 {
                physics.tick_logic(&mut vehicles, tick);
                physics.step(&mut vehicles, tick);
            }
            let groups = physics.joined_groups(&vehicles);
            assert_eq!(groups, [0, 0, 2]);
            let mut batch = |tick| physics.tick_batch(&mut vehicles, 0, &groups, tick, &mut 0, &mut Vec::new(), 4);
            assert_eq!(batch(4), 3);
            FAULT.store(true, std::sync::atomic::Ordering::Relaxed);
            let done = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| batch(5)));
            let _ = ended.send(done.is_err());
        });
        assert_eq!(end.recv_timeout(std::time::Duration::from_secs(60)), Ok(true), "the tick did not end, or was taken for done");
    }

    /// A static plate with a fuel assembly on it and, a vehicle of its own
    /// (the loader drops a part that reaches into another body of its
    /// document), a fuel rod standing in the assembly so that their
    /// connector points and side points meet: the first scan
    /// locks them (event 48), each holds the other, and the rod, fuelled by
    /// the first spawn, warms; the assembly shows its rod's temperature. A
    /// late joiner is told of the connection.
    #[test]
    fn a_fuel_assembly_grips_the_rod_standing_in_it() {
        let Some(rom) = rom() else { return };
        let mut plate = String::new();
        for x in -1..=1 {
            for z in -1..=1 {
                plate += &format!("<c><o {UP}><vp x=\"{x}\" y=\"17\" z=\"{z}\"/></o></c>");
            }
        }
        // The assembly's point is 3 below its origin, the rod's 5 above.
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{plate}\
             <c d=\"steam_nuclear_fuel_assembly\"><o {UP}><vp y=\"10\"/></o></c></components></body></bodies></vehicle>"
        );
        let rod = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components><c d=\"steam_nuclear_fuel_rod\"><o {UP}><vp y=\"2\"/></o></c>\
             </components></body></bodies></vehicle>"
        );
        let mut vehicles = vec![vehicle(&text, &rom, [0.0, 20.0, 0.0], 5), vehicle(&rod, &rom, [0.0, 20.0, 0.0], 6)];
        let mut physics = Physics::new(None, Vec::new());
        assert!(vehicles.iter_mut().all(|v| physics.add(v)));
        let rod = |vehicles: &[Vehicle]| vehicles[1].logic.as_ref().unwrap().nuclear().parts[0].clone();
        assert_eq!(rod(&vehicles).fuel_factor, 1.0, "fuelled by fuel_spawn at the first spawn");
        let mut events = Vec::new();
        for tick in 1..=60u32 {
            physics.tick_logic(&mut vehicles, tick);
            events.extend(physics.step(&mut vehicles, tick).into_iter().filter(|e| matches!(e, Event::CreateConnection { .. } | Event::DestroyConnection { .. })));
        }
        assert_eq!(events, [Event::CreateConnection { vehicle_a: 5, voxel_a: [0, 10, 0], vehicle_b: 6, voxel_b: [0, 2, 0] }]);
        // Each holds the other as a guest, after the one part of its own.
        assert_eq!((vehicles[0].logic.as_ref().unwrap().nuclear().parts[0].core, rod(&vehicles).core), (1, 1));
        assert!(rod(&vehicles).temp > 0.0 && rod(&vehicles).react_next > 0.0, "{:?}", rod(&vehicles));
        assert_eq!([5, 6].map(|v| physics.connection_events(&vehicles, v).len()), [1, 1]);
    }

    /// Forty of the same, two metres apart: each rod is held by the
    /// assembly it stands in, told in their order, and none is measured
    /// against the parts at the others (80 x 79 pairs every tick).
    #[test]
    fn reactor_parts_look_only_at_those_beside_them() {
        let Some(rom) = rom() else { return };
        let one = |of: &str, more: &str, y: i32| {
            format!("<vehicle{more}><bodies><body unique_id=\"1\"><components><c d=\"{of}\"><o {UP}><vp y=\"{y}\"/></o></c></components></body></bodies></vehicle>")
        };
        let assembly = one("steam_nuclear_fuel_assembly", " is_static=\"true\"", 10);
        let rod = one("steam_nuclear_fuel_rod", "", 2);
        let place = |n: u32| [f64::from(n % 8) * 2.0, 20.0, f64::from(n / 8) * 2.0];
        let mut vehicles: Vec<Vehicle> = (0..40).map(|n| vehicle(&assembly, &rom, place(n), 100 + n)).collect();
        vehicles.extend((0..40).rev().map(|n| vehicle(&rod, &rom, place(n), 200 + n)));
        let mut physics = Physics::new(None, Vec::new());
        assert!(vehicles.iter_mut().all(|v| physics.add(v)));
        let told = physics.scan_reactors(&mut vehicles);
        let each: Vec<Event> = (0..40).map(|n| Event::CreateConnection { vehicle_a: 100 + n, voxel_a: [0, 10, 0], vehicle_b: 200 + n, voxel_b: [0, 2, 0] }).collect();
        assert_eq!(told, each);
        assert!(physics.connections.looked <= 4 * 80, "{} looked at", physics.connections.looked);
        // A tick later nothing is free.
        assert!(physics.scan_reactors(&mut vehicles).is_empty());
    }

    /// A static plate with a hardpoint body under it, facing down, and a
    /// toggle on its "Release"; held by it, a second body: the
    /// attachment, facing up, with three blocks under it. Nothing else
    /// joins the two bodies: the part is a piece of its own, which the
    /// first scan locks to the plate. It hangs there until the toggle is
    /// switched on, and then falls by itself; whoever asks for the
    /// vehicle's state meanwhile is told of the connection.
    #[test]
    fn a_hardpoint_holds_its_part_until_released_and_the_part_falls_away() {
        let Some(rom) = rom() else { return };
        let mut plate = String::new();
        for x in -1..=1 {
            for z in -1..=1 {
                plate += &format!("<c><o {UP}><vp x=\"{x}\" y=\"5\" z=\"{z}\"/></o></c>");
            }
        }
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{plate}\
             <c d=\"connector_hardpoint_a\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"4\"/></o></c>\
             <c d=\"button_toggle\"><o {UP}><vp x=\"3\" y=\"5\"/></o></c></components></body>\
             <body unique_id=\"2\"><components><c d=\"connector_hardpoint_b\"><o {UP}><vp y=\"2\"/></o></c>\
             <c><o {UP}><vp x=\"-1\" y=\"0\"/></o></c><c><o {UP}><vp y=\"0\"/></o></c><c><o {UP}><vp x=\"1\" y=\"0\"/></o></c>\
             </components></body></bodies><logic_node_links>\
             <logic_node_link type=\"0\"><voxel_pos_0 x=\"3\" y=\"5\"/><voxel_pos_1 y=\"4\"/></logic_node_link>\
             </logic_node_links></vehicle>"
        );
        let mut vehicles = vec![vehicle(&text, &rom, [0.0, 20.0, 0.0], 5)];
        // Its toggle has no battery: the game's infinite batteries.
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        let pieces = vehicles[0].definition.assembly.as_ref().map_or(1, |a| a.pieces.len());
        assert_eq!(pieces, 2, "the part is a piece of its own");
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let mut events = Vec::new();
        let (mut start, mut told, mut heights) = (0.0, Vec::new(), Vec::new());
        for tick in 1..=240u32 {
            if tick == 90 {
                vehicles[0].logic.as_mut().unwrap().press([3, 5, 0], [0.0; 3], true, false);
            }
            physics.tick_logic(&mut vehicles, tick);
            events.extend(physics.step(&mut vehicles, tick).into_iter().filter(|e| matches!(e, Event::CreateConnection { .. } | Event::DestroyConnection { .. })));
            let y = vehicles[0].poses.get(1).map_or(f64::NAN, |p| p.0[1]);
            if tick == 2 {
                start = y;
            }
            if tick == 60 {
                told = physics.connection_events(&vehicles, 5);
            }
            if tick % 30 == 0 {
                heights.push((tick, y - start, physics.connections()));
            }
        }
        eprintln!("physics: hardpoint: events {events:?}; told a late joiner {told:?}; the part's height from where it started, connections: {heights:?}");
        assert_eq!(
            events,
            [
                Event::CreateConnection { vehicle_a: 5, voxel_a: [0, 4, 0], vehicle_b: 5, voxel_b: [0, 2, 0] },
                Event::DestroyConnection { vehicle_id: 5, voxel: [0, 4, 0] }
            ]
        );
        assert_eq!(told.len(), 2, "one event 48 per connected end");
        let at = |t: u32| *heights.iter().find(|h| h.0 == t).unwrap();
        assert!(at(60).1.abs() < 0.05 && at(60).2 == 1, "held: {heights:?}");
        assert!(at(240).1 < -3.0 && at(240).2 == 0, "falls away: {heights:?}");
        assert!(physics.connection_events(&vehicles, 5).is_empty());
    }

    /// The hardpoint's "Launch" (`input_bool`) held on for a tick: the
    /// pair lets go in that tick's scan, and the attachment is launched
    /// all the same (step B sets the partner's `is_launch` before the scan),
    /// so its "Launched" output comes on and stays on - what a missile's
    /// logic lights its booster by.
    #[test]
    fn a_launched_hardpoint_tells_its_part_it_was_launched_as_it_lets_go() {
        let Some(rom) = rom() else { return };
        let text = "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>\
             <c><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"5\"/></o></c>\
             <c d=\"connector_hardpoint_a\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"4\"/></o></c></components></body>\
             <body unique_id=\"2\"><components><c d=\"connector_hardpoint_b\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"2\"/></o></c>\
             <c><o r=\"1,0,0,0,1,0,0,0,1\"><vp y=\"0\"/></o></c></components></body></bodies></vehicle>";
        let mut vehicles = vec![vehicle(text, &rom, [0.0, 20.0, 0.0], 5)];
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let mut events = Vec::new();
        let launched = |vehicles: &[Vehicle]| {
            let logic = vehicles[0].logic.as_ref().unwrap();
            let c = logic.connectors().iter().find(|c| c.kind == connector::types::HARDPOINT_ATTACHMENT).unwrap();
            (c.is_launch, logic.on_off(c.slots.connected))
        };
        for tick in 1..=30u32 {
            if tick == 10 {
                let logic = vehicles[0].logic.as_mut().unwrap();
                let slot = logic.connectors().iter().find(|c| c.kind == connector::types::HARDPOINT_BODY).unwrap().slots.input_bool;
                logic.values_mut().0[slot as usize] = true;
            }
            physics.tick_logic(&mut vehicles, tick);
            events.extend(physics.step(&mut vehicles, tick).into_iter().filter(|e| matches!(e, Event::CreateConnection { .. } | Event::DestroyConnection { .. })).map(|e| (tick, e)));
            if tick == 9 {
                assert_eq!(launched(&vehicles), (false, false), "not launched yet");
            }
        }
        eprintln!("physics: launched hardpoint: events {events:?}, the part's is_launch and \"Launched\" {:?}", launched(&vehicles));
        assert_eq!(events.len(), 2, "{events:?}");
        assert_eq!(events[1], (10, Event::DestroyConnection { vehicle_id: 5, voxel: [0, 4, 0] }));
        assert_eq!(launched(&vehicles), (true, true));
    }

    /// The same plate with its hardpoint mirrored in x (`t="1"`), as a
    /// builder's mirror tool makes the left pylons of a launcher, and the
    /// attachment as before: built as they mate, they lock and the part
    /// hangs as it was built, not turned half round about the mating axis
    /// (a BUK launcher's two missiles on mirrored pylons were, and threw
    /// the launcher about).
    #[test]
    fn a_mirrored_hardpoint_holds_its_part_as_it_was_built() {
        let Some(rom) = rom() else { return };
        let mut plate = String::new();
        for x in -1..=1 {
            for z in -1..=1 {
                plate += &format!("<c><o {UP}><vp x=\"{x}\" y=\"5\" z=\"{z}\"/></o></c>");
            }
        }
        // A long part, so that a turn about the mating axis shows.
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{plate}\
             <c d=\"connector_hardpoint_a\" t=\"1\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"4\"/></o></c></components></body>\
             <body unique_id=\"2\"><components><c d=\"connector_hardpoint_b\"><o {UP}><vp y=\"2\"/></o></c>\
             <c><o {UP}><vp x=\"-1\" y=\"0\"/></o></c><c><o {UP}><vp y=\"0\"/></o></c><c><o {UP}><vp x=\"1\" y=\"0\"/></o></c>\
             <c><o {UP}><vp x=\"2\" y=\"0\"/></o></c><c><o {UP}><vp x=\"3\" y=\"0\"/></o></c>\
             </components></body></bodies></vehicle>"
        );
        let mut vehicles = vec![vehicle(&text, &rom, [0.0, 20.0, 0.0], 5)];
        vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let mut events = Vec::new();
        let mut start: Option<[f32; 4]> = None;
        let mut worst = 0.0f64;
        for tick in 1..=120u32 {
            physics.tick_logic(&mut vehicles, tick);
            events.extend(physics.step(&mut vehicles, tick).into_iter().filter(|e| matches!(e, Event::CreateConnection { .. } | Event::DestroyConnection { .. })));
            let Some(&(_, turn)) = vehicles[0].poses.get(1) else { continue };
            let q0 = *start.get_or_insert(turn);
            let dot: f64 = (0..4).map(|i| f64::from(q0[i]) * f64::from(turn[i])).sum();
            worst = worst.max(2.0 * dot.abs().min(1.0).acos().to_degrees());
        }
        eprintln!("physics: mirrored hardpoint: events {events:?}; the part turned at most {worst:.2} deg");
        assert_eq!(events, [Event::CreateConnection { vehicle_a: 5, voxel_a: [0, 4, 0], vehicle_b: 5, voxel_b: [0, 2, 0] }]);
        assert!(worst < 1.0, "turned {worst} deg");
    }

    /// A static plate with an electric connector facing down, and a part
    /// of its own hanging under it with one facing up, built a cell apart:
    /// close enough to lock, not touching. As in the original, the lock's
    /// constraint pulls the two points together at Bullet's rate (a fifth
    /// of the gap a sub-step); the part comes up to the plate and stays
    /// there, without being thrown.
    #[test]
    fn connectors_that_lock_apart_are_pulled_together() {
        let Some(rom) = rom() else { return };
        let mut plate = String::new();
        for x in -1..=1 {
            for z in -1..=1 {
                plate += &format!("<c><o {UP}><vp x=\"{x}\" y=\"5\" z=\"{z}\"/></o></c>");
            }
        }
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{plate}\
             <c d=\"connector_electric\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"4\"/></o></c></components></body>\
             <body unique_id=\"2\"><components><c d=\"connector_electric\"><o {UP}><vp y=\"1\"/></o></c>\
             <c><o {UP}><vp x=\"-1\" y=\"0\"/></o></c><c><o {UP}><vp y=\"0\"/></o></c><c><o {UP}><vp x=\"1\" y=\"0\"/></o></c>\
             </components></body></bodies></vehicle>"
        );
        let mut vehicles = vec![vehicle(&text, &rom, [0.0, 20.0, 0.0], 6)];
        let points: Vec<[f64; 3]> = vehicles[0].logic.as_ref().unwrap().connectors().iter().map(|c| c.point).collect();
        let gap = (0..3).map(|i| (points[0][i] - points[1][i]).powi(2)).sum::<f64>().sqrt();
        let mut physics = Physics::new(None, Vec::new());
        assert!(physics.add(&mut vehicles[0]));
        let part = physics.bodies[0].pieces[1].id;
        let start = physics.space.frame(part).unwrap().centre[1];
        let mut fastest = 0.0f64;
        let mut last = 0.0f64;
        let mut closing = Vec::new();
        for tick in 1..=120u32 {
            physics.tick_logic(&mut vehicles, tick);
            physics.step(&mut vehicles, tick);
            if tick <= 4 {
                closing.push(format!("{:.3}", physics.space.frame(part).unwrap().centre[1] - start));
            }
            last = physics.space.frame(part).unwrap().velocity.iter().map(|v| v * v).sum::<f64>().sqrt();
            fastest = fastest.max(last);
        }
        let moved = physics.space.frame(part).unwrap().centre[1] - start;
        eprintln!(
            "physics: connectors {gap:.3} m apart: {} connection(s); the part moved {moved:.4} m ({} after the first ticks), at most {fastest:.3} m/s, at the end {last:.3} m/s",
            physics.connections(),
            closing.join(", ")
        );
        assert!(gap > 0.1 && gap < 0.5, "{gap}");
        assert_eq!(physics.connections(), 1);
        assert!((moved - gap).abs() < 0.03 && last < 0.05, "{moved} {fastest} {last}");
    }

    /// Two vehicles on a floor, each a plate of blocks with an electric
    /// connector (ball and socket, always attracting) at one edge, facing
    /// each other a metre apart. The first is pushed toward the second:
    /// within half a metre the two lock. Then it is pulled back, and the
    /// second follows.
    #[test]
    fn two_vehicles_driven_together_connect_and_the_towed_one_follows() {
        let Some(rom) = rom() else { return };
        let side = |xs: std::ops::RangeInclusive<i32>, r: &str| {
            let mut text = String::from("<vehicle><bodies><body unique_id=\"1\"><components>");
            for x in xs {
                for z in -1..=1 {
                    text += &format!("<c><o {UP}><vp x=\"{x}\" z=\"{z}\"/></o></c>");
                }
            }
            text + &format!("<c d=\"connector_electric\"><o r=\"{r}\"><vp/></o></c></components></body></bodies></vehicle>")
        };
        let floor = floored("connect", 20.0);
        let mut vehicles = vec![
            vehicle(&side(-3..=-1, "0,-1,0,1,0,0,0,0,1"), &rom, [0.0, 20.2, 0.0], 1),
            vehicle(&side(1..=3, "0,1,0,-1,0,0,0,0,1"), &rom, [1.5, 20.2, 0.0], 2),
        ];
        let mut physics = Physics::new(Some(floor.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let (mut locked, mut trail) = (None, Vec::new());
        let start_b = vehicles[1].transform.pos[0];
        for tick in 1..=360u32 {
            physics.tick_logic(&mut vehicles, tick);
            // Pushed on until locked; pulled back for three seconds after.
            let id = physics.bodies[0].pieces[0].id;
            let at = physics.space.frame(id).unwrap().centre;
            let pull = match locked {
                None if tick > 30 => 300.0,
                Some(when) if tick > when + 30 && tick <= when + 210 => -300.0,
                _ => 0.0,
            };
            if pull != 0.0 {
                physics.space.push(id, [pull, 0.0, 0.0], at, Wake::Always);
            }
            for event in physics.step(&mut vehicles, tick) {
                if let Event::CreateConnection { vehicle_a, vehicle_b, .. } = event {
                    assert!(locked.is_none() && vehicle_a != vehicle_b);
                    locked = Some(tick);
                }
            }
            if tick % 30 == 0 {
                trail.push((tick, vehicles[0].transform.pos[0], vehicles[1].transform.pos[0], physics.connections()));
            }
        }
        std::fs::remove_dir_all(&floor).unwrap();
        eprintln!("physics: towing: locked at tick {locked:?}; (tick, x of the first, x of the second, connections): {trail:.2?}");
        let when = locked.expect("they lock");
        assert!(when < 200, "{trail:?}");
        let end_b = vehicles[1].transform.pos[0];
        assert!(end_b < start_b - 1.0, "the second follows back: from {start_b:.2} to {end_b:.2}; {trail:?}");
        assert_eq!(physics.connections(), 1);
    }

    /// A battery on one vehicle and a motor on another, each wired to an
    /// electric connector; the two vehicles stand with their connectors
    /// together, and a constant number gives the motor full throttle. The
    /// first scan connects them: the motor's network has the battery's
    /// electricity and the battery is drawn on. A toggle on the second
    /// vehicle's "Release Connector" lets go: the motor has none, and the
    /// battery is left as it is.
    #[test]
    fn a_battery_powers_a_motor_on_another_vehicle_until_released() {
        let Some(rom) = rom() else { return };
        let plate = |xs: std::ops::RangeInclusive<i32>| {
            let mut text = String::new();
            for x in xs {
                for z in -1..=1 {
                    text += &format!("<c><o {UP}><vp x=\"{x}\" z=\"{z}\"/></o></c>");
                }
            }
            text
        };
        let link = |kind: u32, from: [i32; 3], to: [i32; 3]| {
            format!(
                "<logic_node_link type=\"{kind}\"><voxel_pos_0 x=\"{}\" y=\"{}\" z=\"{}\"/><voxel_pos_1 x=\"{}\" y=\"{}\" z=\"{}\"/></logic_node_link>",
                from[0], from[1], from[2], to[0], to[1], to[2]
            )
        };
        let first = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components>{}             <c d=\"battery_small\"><o {UP}><vp x=\"-2\" y=\"1\"/></o></c>             <c d=\"connector_electric\"><o r=\"0,-1,0,1,0,0,0,0,1\"><vp/></o></c></components></body></bodies>             <logic_node_links>{}</logic_node_links></vehicle>",
            plate(-3..=-1),
            link(4, [-2, 1, 0], [0, 0, 0])
        );
        let second = format!(
            "<vehicle><bodies><body unique_id=\"1\"><components>{}             <c d=\"connector_electric\"><o r=\"0,1,0,-1,0,0,0,0,1\"><vp/></o></c>             <c d=\"button_toggle\"><o {UP}><vp x=\"1\" y=\"1\"/></o></c>             <c d=\"motor_small\"><o {UP}><vp x=\"2\" y=\"1\"/></o></c>             <c d=\"gate_float_constant\"><o {UP}><property_output_float_val text=\"1\" value=\"1\"/><vp x=\"3\" y=\"1\"/></o></c>             </components></body></bodies><logic_node_links>{}{}{}</logic_node_links></vehicle>",
            plate(1..=3),
            link(4, [0, 0, 0], [2, 1, 0]),
            link(1, [3, 1, 0], [2, 1, 0]),
            link(0, [1, 1, 0], [0, 0, 0])
        )
        .replace("</logic_node_links>", &(link(4, [0, 0, 0], [1, 1, 0]) + "</logic_node_links>"));
        let floor = floored("electric", 20.0);
        // The connector points meet: a quarter of a metre out of each.
        let mut vehicles = vec![vehicle(&first, &rom, [0.0, 20.2, 0.0], 1), vehicle(&second, &rom, [0.5, 20.2, 0.0], 2)];
        let mut physics = Physics::new(Some(floor.clone()), vec![(0, 0, "data/tiles/yard.xml".to_owned())]);
        for v in &mut vehicles {
            assert!(physics.add(v));
        }
        let charge = |vehicles: &[Vehicle]| {
            let drive = vehicles[0].logic.as_ref().unwrap().drive();
            drive.power.slots[drive.cells[0].a as usize].p_charge
        };
        let level = |vehicles: &[Vehicle]| {
            let drive = vehicles[1].logic.as_ref().unwrap().drive();
            (drive.power.held_level(drive.motors[0].electric), drive.motors[0].state.rotations_per_second)
        };
        let mut readings = Vec::new();
        let mut events = Vec::new();
        for tick in 1..=180u32 {
            if tick == 90 {
                vehicles[1].logic.as_mut().unwrap().press([1, 1, 0], [0.0; 3], true, false);
            }
            physics.tick_logic(&mut vehicles, tick);
            events.extend(physics.step(&mut vehicles, tick).into_iter().filter(|e| matches!(e, Event::CreateConnection { .. } | Event::DestroyConnection { .. })));
            if tick % 30 == 0 {
                let (l, rps) = level(&vehicles);
                readings.push((tick, physics.connections(), charge(&vehicles), l, rps));
            }
        }
        std::fs::remove_dir_all(&floor).unwrap();
        eprintln!("physics: electric across: events {events:?}; (tick, connections, battery, motor's level, motor rps): {readings:?}");
        let at = |t: u32| *readings.iter().find(|r| r.0 == t).unwrap();
        assert!(matches!(events.first(), Some(Event::CreateConnection { vehicle_a, vehicle_b, .. }) if vehicle_a != vehicle_b), "{events:?}");
        // Connected: the motor has the battery's electricity, and the
        // battery is drawn on.
        assert!(at(60).1 == 1 && at(60).3 > 0.9 && at(60).4 > 0.0, "{readings:?}");
        assert!(at(60).2 < at(30).2 && at(30).2 < 1.0, "{readings:?}");
        // Released: no electricity for the motor, the battery as it was.
        assert!(matches!(events.last(), Some(Event::DestroyConnection { vehicle_id: 2, .. })), "{events:?}");
        assert!(at(150).1 == 0 && at(150).3 == 0.0, "{readings:?}");
        assert!((at(180).2 - at(150).2).abs() < 1e-6, "{readings:?}");
    }

    /// A static plate tilted 25 degrees about x, with nine slider tracks
    /// along z under it, facing down; under the middle one, in a body of
    /// its own, a gripper facing up with three blocks under it and a
    /// toggle on its "Brake". The first scan puts the gripper on the chain
    /// (event 48: gripper, head of the chain, once for each track near); it hangs on the slider and
    /// slides down the slope, off the chain's end (event 49), and falls.
    /// With the brake on from the start it stays where it locked.
    #[test]
    fn a_gripper_slides_along_its_track_off_the_end_unless_braked() {
        let Some(rom) = rom() else { return };
        let mut plate = String::new();
        for z in -4..=4 {
            plate += &format!("<c><o {UP}><vp y=\"6\" z=\"{z}\"/></o></c><c d=\"connector_slider_track\"><o r=\"1,0,0,0,-1,0,0,0,-1\"><vp y=\"5\" z=\"{z}\"/></o></c>");
        }
        let text = format!(
            "<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{plate}</components></body>\
             <body unique_id=\"2\"><components><c d=\"connector_slider_gripper\"><o {UP}><vp y=\"3\"/></o></c>\
             <c><o {UP}><vp x=\"-1\" y=\"2\"/></o></c><c><o {UP}><vp y=\"2\"/></o></c><c><o {UP}><vp x=\"1\" y=\"2\"/></o></c>\
             <c d=\"button_toggle\"><o {UP}><vp x=\"1\" y=\"4\"/></o></c>\
             </components></body></bodies><logic_node_links>\
             <logic_node_link type=\"0\"><voxel_pos_0 x=\"1\" y=\"4\"/><voxel_pos_1 y=\"4\"/></logic_node_link>\
             </logic_node_links></vehicle>"
        );
        let half = 25.0f32.to_radians() / 2.0;
        let run = |brake: bool| {
            let mut vehicles = vec![vehicle(&text, &rom, [0.0, 20.0, 0.0], 5)];
            vehicles[0].transform.rot = [half.sin(), 0.0, 0.0, half.cos()];
            vehicles[0].logic.as_mut().unwrap().set_infinite_batteries(true);
            let mut physics = Physics::new(None, Vec::new());
            assert!(physics.add(&mut vehicles[0]));
            if brake {
                vehicles[0].logic.as_mut().unwrap().press_on(1, [1, 4, 0], [0.0; 3], true, false);
            }
            let (mut events, mut start, mut seen) = (Vec::new(), [0.0; 3], Vec::new());
            for tick in 1..=240u32 {
                physics.tick_logic(&mut vehicles, tick);
                events.extend(physics.step(&mut vehicles, tick).into_iter().filter(|e| matches!(e, Event::CreateConnection { .. } | Event::DestroyConnection { .. })));
                let p = vehicles[0].poses.get(1).map_or([f64::NAN; 3], |p| p.0);
                if tick == 2 {
                    start = p;
                }
                if tick % 20 == 0 {
                    let d = [0, 1, 2].map(|k| p[k] - start[k]);
                    seen.push((tick, (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt(), physics.connections()));
                }
            }
            eprintln!("physics: gripper (brake {brake}): events {events:?}; (tick, moved m, connections): {seen:?}");
            (events, seen)
        };
        let (events, seen) = run(false);
        let at = |seen: &[(u32, f64, usize)], t: u32| *seen.iter().find(|s| s.0 == t).unwrap();
        // Event 48 once for each of the nine tracks within 10 m, as the
        // original's tree finds them, all naming the chain's head.
        let lock = Event::CreateConnection { vehicle_a: 5, voxel_a: [0, 3, 0], vehicle_b: 5, voxel_b: [0, 5, -4] };
        assert!(events.len() == 10 && events[..9].iter().all(|e| *e == lock), "{events:?}");
        assert_eq!(events[9], Event::DestroyConnection { vehicle_id: 5, voxel: [0, 3, 0] }, "{events:?}");
        assert!(at(&seen, 240).1 > 3.0 && at(&seen, 240).2 == 0, "{seen:?}");
        let (events, seen) = run(true);
        assert_eq!(events.len(), 9, "{events:?}");
        assert!(at(&seen, 240).1 < 0.05 && at(&seen, 240).2 == 1, "{seen:?}");
    }

}

#[cfg(test)]
impl Connections {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        vec![
            ("Connections.fleets", self.fleets.len()),
            ("Connections.links", self.links.len()),
            ("Connections.orphans", self.orphans.len()),
            ("Connections.free", self.free.len()),
            ("Connections.pools", self.pools.len()),
            ("Connections.docks", self.docks.len()),
            ("Connections.ropes", self.ropes.len()),
            ("Connections.dock_orphans", self.dock_orphans.len()),
            ("Connections.reactors", self.reactors.len()),
            ("Connections.grips", self.grips.len()),
            ("Connections.grip_orphans", self.grip_orphans.len()),
            ("Connections.launched", self.launched.len()),
        ]
    }
}
