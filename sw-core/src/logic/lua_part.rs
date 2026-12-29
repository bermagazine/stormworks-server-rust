//! The parts of component mods (class 66): a part whose working is a Lua
//! script the mod brings (`crate::mods`), run by the server as by every
//! client (`sw_script::component`).
//!
//! The component of the original (`c_scene_vehicle_component_lua`, vtable
//! 0x140965B30 of v1.15.33) has a slot for every node of its definition, in
//! the nodes' order: switches, numbers and composites in and out, shafts,
//! pipes and wires (`sub_1402A0650`), and four volumes of fluid of its
//! own. Its tick (`sub_14029FF90`) works out where the part is and calls
//! the script's `onTick`; everything the script asks for acts at once, so
//! what follows here is one function of the original's for each function
//! of `component` (vtable +1168 to +1560).
//!
//! Not here, since only clients have it: sounds, meshes, lights and lasers.
//! The heat a script sets with `heater*` is one more of the world's
//! ([`crate::hazards::ScriptHeat`]).

use sw_script::component::{Component, Flow, Host, Parsed};

use crate::chip::Composite;
use crate::definition::ComponentDefinition;
use crate::drive::power::Grid;
use crate::drive::torque::Net;
use crate::drive::{limited, BodyFrame, Mount, Push, V3};
use crate::fluid::net::Fluids;
use crate::hazards::{Hall, ScriptHeat, Shape};
use crate::fluid::{self, Volume, FLUIDS, NONE, ROOM};
use crate::space::Wake;

use super::sensor::Sensing;
use super::weapon::Fired;

pub use crate::state::CLASS_LUA;
/// How many volumes, and sources of sound, a part has.
const VOLUMES: usize = 4;
/// The least acceleration that is cut down, `a_max` of `sub_140108CB0`.
const IMPULSE_MOST: f32 = 100.0;
/// The rounds a part's script may make in a tick: a bound of this server's.
/// The original has none, and one loop of a script would have it follow a
/// million of them for seconds.
const ROUNDS_MOST: usize = 64;

/// A part with a script.
#[derive(Debug, Clone, PartialEq)]
pub struct LuaPart {
    pub body: u32,
    ends: Ends,
    script: Component,
    /// What a kept state had for the script, given to it when it comes
    /// into the world; from then on what it last gave for one.
    kept: Option<Parsed>,
}

/// What the script's functions work on. The slots are places in the
/// vehicle's lists of values and of connections, in the nodes' order.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Ends {
    /// Switches, numbers and composites.
    pub inputs: [Vec<u32>; 3],
    pub outputs: [Vec<u32>; 3],
    pub shafts: Vec<u32>,
    pub pipes: Vec<u32>,
    pub wires: Vec<u32>,
    pub contents: [Volume; VOLUMES],
    /// How many sounds the definition has.
    pub sounds: u32,
    pub mount: Option<Mount>,
    /// `+1688`.
    pub heat: ScriptHeat,
}

/// What is round a part while its script runs.
pub struct Around<'a> {
    pub bools: &'a mut [bool],
    pub numbers: &'a mut [f32],
    pub composites: &'a mut [Composite],
    pub net: &'a mut Net,
    pub fluids: &'a mut Fluids,
    pub power: &'a mut Grid,
    /// Where its body is and what is there, when it is in the world.
    pub place: Option<(&'a BodyFrame, &'a dyn Sensing)>,
    pub pushes: Vec<Push>,
    pub fired: Vec<Fired>,
}

struct Lent<'a, 'b> {
    ends: &'a mut Ends,
    around: &'a mut Around<'b>,
}

impl LuaPart {
    /// `beside`: another part of the vehicle's, if it has one; `payer`: who
    /// answers for the memory of them all, 0 for nobody.
    pub fn new(body: u32, source: std::sync::Arc<[u8]>, ends: Ends, beside: Option<&LuaPart>, payer: u64) -> LuaPart {
        let script = match beside {
            Some(other) => other.script.beside(source),
            None => Component::of_player(source, payer),
        };
        LuaPart { body, ends, script, kept: None }
    }

    /// One tick. The script is run first when it was not yet: the
    /// original does that as the vehicle is put into the world.
    pub fn tick(&mut self, around: &mut Around<'_>) {
        let host = &mut Lent { ends: &mut self.ends, around };
        if !self.script.is_running() {
            self.script.enter(host);
            if let Some(kept) = self.kept.take() {
                self.script.restore(kept);
            }
        }
        self.script.tick(host, 1);
    }

    /// Whether its script has something to do in a tick.
    pub fn ticks(&self) -> bool {
        self.script.ticks() || !self.script.is_running()
    }

    /// The vehicle leaves the world. What the script then does to its part
    /// is seen by nobody.
    pub fn leave(&mut self) {
        self.script.leave(&mut sw_script::component::Nothing);
    }

    /// The vehicle is let go, to come back later: its script keeps what it
    /// has for the state, leaves, and is run anew then.
    pub fn put_away(&mut self) {
        if self.script.is_running() {
            let last = self.kept.take().filter(|_| !self.script.is_dead());
            self.kept = self.script.save().or(last);
        }
        self.leave();
        self.ends.heat = ScriptHeat::default();
    }

    /// What its script gives out, if it is any heat.
    pub fn heat(&self) -> Option<ScriptHeat> {
        Some(self.ends.heat).filter(|heat| heat.factor != 0.0)
    }

    /// What players are to be told of its errors
    /// ([`Component::take_errors`]).
    pub fn take_errors(&mut self, players: usize) -> Option<(Vec<String>, bool)> {
        self.script.take_errors(players)
    }

    /// The part's state but for its damage and what the script keeps
    /// itself, in the original's order (`sub_14029ED40`).
    pub fn write_state(&self, state: &mut [u8], bools: &[bool], numbers: &[f32], composites: &[Composite], net: &Net, fluids: &Fluids, power: &Grid) {
        if state.len() != 4 + self.ends.state_len() + 6 {
            return;
        }
        let mut at = 4;
        for slots in [&self.ends.inputs, &self.ends.outputs] {
            for place in &slots[0] {
                state[at + 4] = u8::from(bools[*place as usize]);
                at += 5;
            }
            for place in &slots[1] {
                state[at + 4..at + 8].copy_from_slice(&numbers[*place as usize].to_le_bytes());
                at += 8;
            }
            for place in &slots[2] {
                let value = &composites[*place as usize];
                state[at + 4..at + 8].copy_from_slice(&value.bools.to_le_bytes());
                for (k, number) in value.numbers.iter().enumerate() {
                    state[at + 8 + 4 * k..at + 12 + 4 * k].copy_from_slice(&number.to_le_bytes());
                }
                at += 136;
            }
        }
        for slot in &self.ends.shafts {
            if let Some(slot) = net.slots.get(*slot as usize) {
                crate::drive::train::write_slot(state, at, slot);
            }
            at += 24;
        }
        for slot in &self.ends.pipes {
            Fluids::write_slot_state(state, at, fluids.slots.get(*slot as usize));
            at += 12;
        }
        for slot in &self.ends.wires {
            crate::drive::power::write_slot(state, at, power.slots.get(*slot as usize));
            at += 16;
        }
        for volume in &self.ends.contents {
            volume.write(&mut state[at..at + 64]);
            at += 64;
        }
    }

    /// The other way about, but for what the script keeps
    /// ([`LuaPart::read_kept`]).
    #[allow(clippy::too_many_arguments)]
    pub fn read_state(&mut self, state: &[u8], bools: &mut [bool], numbers: &mut [f32], composites: &mut [Composite], net: &mut Net, fluids: &mut Fluids, power: &mut Grid) {
        if state.len() != 4 + self.ends.state_len() + 6 {
            return;
        }
        let mut at = 4;
        for slots in [&self.ends.inputs, &self.ends.outputs] {
            for place in &slots[0] {
                bools[*place as usize] = state[at + 4] != 0;
                at += 5;
            }
            for place in &slots[1] {
                numbers[*place as usize] = crate::state::f32_at(state, at + 4);
                at += 8;
            }
            for place in &slots[2] {
                composites[*place as usize] = crate::state::composite_at(state, at + 4);
                at += 136;
            }
        }
        for slot in &self.ends.shafts {
            crate::drive::train::read_slot(state, at, net.slots.get_mut(*slot as usize));
            at += 24;
        }
        for slot in &self.ends.pipes {
            Fluids::read_slot_state(state, at, fluids.slots.get_mut(*slot as usize));
            at += 12;
        }
        for slot in &self.ends.wires {
            crate::drive::power::read_slot(state, at, power.slots.get_mut(*slot as usize));
            at += 16;
        }
        for volume in &mut self.ends.contents {
            volume.read(&state[at..at + 64]);
            at += 64;
        }
    }

    /// What the script keeps in the part's state, as it stands at the end
    /// of it: three lists - switches, numbers, texts - of a u16 count and
    /// the names with their values (`sub_140770050`, `sub_140770540`,
    /// `sub_140770A30`); there are never more than fit into
    /// [`sw_script::component::KEPT_MOST`]. `None` when the script was
    /// stopped for good, was never run or is not called now
    /// ([`Component::save`]): the lists stay as they were.
    pub fn write_kept(&mut self) -> Option<Vec<u8>> {
        if self.script.is_running() {
            self.kept = Some(self.script.save()?);
        }
        let kept = self.kept.as_ref()?;
        let text = |out: &mut Vec<u8>, text: &[u8]| {
            let text = &text[..text.len().min(sw_script::component::TEXT_MOST)];
            out.extend((text.len() as u16).to_le_bytes());
            out.extend(text);
        };
        let mut out = (kept.bools.len() as u16).to_le_bytes().to_vec();
        for (name, value) in &kept.bools {
            text(&mut out, name);
            out.push(u8::from(*value));
        }
        out.extend((kept.numbers.len() as u16).to_le_bytes());
        for (name, value) in &kept.numbers {
            text(&mut out, name);
            out.extend(value.to_le_bytes());
        }
        out.extend((kept.texts.len() as u16).to_le_bytes());
        for (name, value) in &kept.texts {
            text(&mut out, name);
            text(&mut out, value);
        }
        Some(out)
    }

    /// Gives the script what it kept, as [`LuaPart::write_kept`] wrote it.
    pub fn read_kept(&mut self, mut bytes: &[u8]) {
        fn take<'a>(rest: &mut &'a [u8], n: usize) -> Option<&'a [u8]> {
            let (taken, after) = (rest.get(..n)?, rest.get(n..)?);
            *rest = after;
            Some(taken)
        }
        fn count(rest: &mut &[u8]) -> Option<usize> {
            take(rest, 2).map(|b| usize::from(u16::from_le_bytes([b[0], b[1]])))
        }
        fn text(rest: &mut &[u8]) -> Option<Vec<u8>> {
            let n = count(rest)?;
            take(rest, n).map(<[u8]>::to_vec)
        }
        let rest = &mut bytes;
        let mut kept = Parsed::default();
        let read = |kept: &mut Parsed, rest: &mut &[u8]| -> Option<()> {
            for _ in 0..count(rest)? {
                kept.bools.push((text(rest)?, take(rest, 1)?[0] == 1));
            }
            for _ in 0..count(rest)? {
                let name = text(rest)?;
                let b = take(rest, 4)?;
                kept.numbers.push((name, f32::from_le_bytes([b[0], b[1], b[2], b[3]])));
            }
            for _ in 0..count(rest)? {
                kept.texts.push((text(rest)?, text(rest)?));
            }
            Some(())
        };
        read(&mut kept, rest);
        if self.script.is_running() {
            self.script.restore(kept);
        } else {
            self.kept = Some(kept);
        }
    }
}

/// The slots of a part's values: those of its nodes, the switches, numbers
/// and composites it takes, then those it gives.
pub(super) fn slots(definition: &ComponentDefinition) -> Vec<(bool, u32)> {
    let kinds = [super::ON_OFF, super::NUMBER, super::COMPOSITE];
    [false, true]
        .into_iter()
        .flat_map(|out| kinds.map(|kind| (out, kind)))
        .flat_map(|(out, kind)| definition.nodes.iter().filter(move |n| n.is_output == out && n.kind == kind).map(move |_| (out, kind)))
        .collect()
}

impl Ends {
    /// `places`: where the values of [`slots`] are.
    pub(super) fn of(definition: &ComponentDefinition, places: &[u32]) -> Ends {
        let mut ends = Ends::default();
        for ((out, kind), place) in slots(definition).into_iter().zip(places) {
            let of_kind = [super::ON_OFF, super::NUMBER].iter().position(|k| *k == kind).unwrap_or(2);
            let side = if out { &mut ends.outputs } else { &mut ends.inputs };
            side[of_kind].push(*place);
        }
        ends
    }

    /// Bytes of the part's state before what the script keeps, without the
    /// damage.
    fn state_len(&self) -> usize {
        let values = |slots: &[Vec<u32>; 3]| 5 * slots[0].len() + 8 * slots[1].len() + 136 * slots[2].len();
        values(&self.inputs) + values(&self.outputs) + 24 * self.shafts.len() + 12 * self.pipes.len() + 16 * self.wires.len() + 64 * VOLUMES
    }

    fn volume(&mut self, k: u32) -> Option<&mut Volume> {
        self.contents.get_mut(k as usize)
    }
}

impl Lent<'_, '_> {
    /// A direction of the part, in the world.
    fn turn(&self, v: V3) -> Option<V3> {
        let (frame, _) = self.around.place?;
        Some(frame.turn(self.ends.mount.as_ref()?.turn(v)))
    }

    /// A place of the part, in the world.
    fn point(&self, at: V3) -> Option<[f64; 3]> {
        let (frame, _) = self.around.place?;
        let mount = self.ends.mount.as_ref()?;
        let turned = mount.turn(at);
        Some(frame.point(frame.turn([0, 1, 2].map(|k| mount.position[k] + turned[k]))))
    }

    /// A direction of the world, in the part's own.
    fn back(&self, v: V3) -> Option<V3> {
        let axes = [self.turn([1.0, 0.0, 0.0])?, self.turn([0.0, 1.0, 0.0])?, self.turn([0.0, 0.0, 1.0])?];
        Some(axes.map(|a| (a[0] * v[0] + a[1] * v[1]) + a[2] * v[2]))
    }

    /// Two of the part's volumes, which may be the same one: the first is
    /// then a copy that is dropped, the second keeps what the original
    /// writes last.
    fn two(&mut self, from: u32, to: u32, work: impl FnOnce(&mut Volume, &mut Volume)) -> bool {
        let (Some(mut a), Some(mut b)) = (self.ends.contents.get(from as usize).copied(), self.ends.contents.get(to as usize).copied()) else { return false };
        if from == to {
            return true;
        }
        work(&mut a, &mut b);
        self.ends.contents[from as usize] = a;
        self.ends.contents[to as usize] = b;
        true
    }

    /// What a flow puts down what it moved in: a volume of the part the
    /// script names, as it stands (what is in it counts,
    /// [`fluid::to_volume_noted`]), or none of its own.
    fn record(&mut self, flow: &Flow, work: impl FnOnce(&mut Self, &mut Volume)) {
        let mut record = self.ends.volume(flow.record).map_or(Volume::empty(0.0), |v| *v);
        work(self, &mut record);
        if let Some(volume) = self.ends.volume(flow.record) {
            *volume = record;
        }
    }
}

/// `sub_140253B60`: so much of everything in `a` goes to `b`, as much as is
/// there and as `b` has room for.
fn pour(a: &mut Volume, b: &mut Volume, amount: f32) {
    let amount = amount.min((b.cap - b.total).max(0.0)).min(a.total);
    if amount > 0.0 {
        let part = amount / a.total;
        for k in 0..FLUIDS {
            let moved = part * a.vol[k];
            b.vol[k] += moved;
            a.vol[k] -= moved;
        }
        b.recount();
        a.recount();
    }
}

/// `sub_140253DF0`: that share of every fluid but `kept`, one after
/// another while there is room.
fn pour_but(a: &mut Volume, b: &mut Volume, kept: u32, share: f32) {
    let mut room = b.cap - b.total;
    for k in (0..FLUIDS).filter(|k| *k != kept as usize) {
        let moved = room.min(share * a.vol[k]);
        room -= moved;
        b.vol[k] += moved;
        a.vol[k] -= moved;
    }
    b.recount();
    a.recount();
}

impl Host for Lent<'_, '_> {
    fn set_bool(&mut self, slot: u32, value: bool) -> bool {
        let Some(at) = self.ends.outputs[0].get(slot as usize) else { return false };
        self.around.bools[*at as usize] = value;
        true
    }

    fn set_number(&mut self, slot: u32, value: f32) -> bool {
        let Some(at) = self.ends.outputs[1].get(slot as usize) else { return false };
        self.around.numbers[*at as usize] = value;
        true
    }

    fn set_composite(&mut self, slot: u32, value: &Composite) -> bool {
        let Some(at) = self.ends.outputs[2].get(slot as usize) else { return false };
        self.around.composites[*at as usize] = *value;
        true
    }

    fn bool(&mut self, slot: u32) -> Option<bool> {
        self.ends.inputs[0].get(slot as usize).map(|at| self.around.bools[*at as usize])
    }

    fn number(&mut self, slot: u32) -> Option<f32> {
        self.ends.inputs[1].get(slot as usize).map(|at| self.around.numbers[*at as usize])
    }

    fn composite(&mut self, slot: u32) -> Option<Composite> {
        self.ends.inputs[2].get(slot as usize).map(|at| self.around.composites[*at as usize])
    }

    fn torque_connected(&mut self, slot: u32) -> Option<bool> {
        let at = self.ends.shafts.get(slot as usize)?;
        Some(self.around.net.slots.get(*at as usize).is_some_and(|s| s.joined()))
    }

    fn torque_momentum(&mut self, slot: u32, mass: f32, speed: f32) -> Option<f32> {
        let at = self.ends.shafts.get(slot as usize)?;
        let slot = self.around.net.slots.get_mut(*at as usize).filter(|s| s.joined());
        Some(slot.map_or(0.0, |s| s.exchange(mass, speed)))
    }

    /// The ratio stays what it was, 1 until the script sets one.
    fn torque_bridge(&mut self, a: u32, b: u32) -> bool {
        let (Some(&a), Some(&b)) = (self.ends.shafts.get(a as usize), self.ends.shafts.get(b as usize)) else { return false };
        let net = &mut *self.around.net;
        if let (Some(ratios), true) = (net.slots.get(a as usize).map(|s| s.ratio).zip(net.slots.get(b as usize).map(|s| s.ratio)), a != b) {
            net.bridge(a as usize, b as usize, 1.0);
            (net.slots[a as usize].ratio, net.slots[b as usize].ratio) = ratios;
        }
        true
    }

    fn torque_unbridge(&mut self, slot: u32) -> bool {
        let Some(&at) = self.ends.shafts.get(slot as usize) else { return false };
        let net = &mut *self.around.net;
        if let Some(partner) = net.slots.get(at as usize).map(|s| s.partner).filter(|p| *p != crate::drive::torque::NONE) {
            let kept = [at, partner].map(|s| net.slots.get(s as usize).map(|s| (s.factor, s.ratio)));
            net.unbridge(at as usize, partner as usize);
            for (s, was) in [at, partner].into_iter().zip(kept) {
                if let (Some(slot), Some(was)) = (net.slots.get_mut(s as usize), was) {
                    (slot.factor, slot.ratio) = was;
                }
            }
        }
        true
    }

    fn torque_factor(&mut self, slot: u32, factor: f32) -> bool {
        let Some(&at) = self.ends.shafts.get(slot as usize) else { return false };
        let slots = &mut self.around.net.slots;
        if let Some(partner) = slots.get_mut(at as usize).map(|s| {
            s.factor = factor;
            s.partner
        }) {
            if let Some(other) = slots.get_mut(partner as usize) {
                other.factor = factor;
            }
        }
        true
    }

    fn torque_ratio(&mut self, slot: u32, ratio: f32) -> bool {
        let Some(&at) = self.ends.shafts.get(slot as usize) else { return false };
        let slots = &mut self.around.net.slots;
        if let Some(partner) = slots.get_mut(at as usize).map(|s| {
            s.ratio = ratio;
            s.partner
        }) {
            if let Some(other) = slots.get_mut(partner as usize) {
                other.ratio = 1.0 / ratio;
            }
        }
        true
    }

    /// `sub_1402A1470`: the island at the slot and a volume of the part
    /// even out. A record that is none of the four is a fresh one.
    fn fluid_flow(&mut self, slot: u32, volume: u32, flow: Flow) -> bool {
        let Some(&at) = self.ends.pipes.get(slot as usize) else { return false };
        if volume as usize >= VOLUMES {
            return false;
        }
        self.record(&flow, |part, record| {
            let fluids = &mut *part.around.fluids;
            let Some(slot) = fluids.slots.get_mut(at as usize) else { return };
            let Some(island) = fluids.islands.get_mut(slot.island as usize).filter(|_| slot.island != NONE) else { return };
            let ([back, forth], mask) = (flow.flags, flow.filter as u32);
            if flow.record == volume {
                fluid::to_volume_noted_in_itself(slot, island, record, flow.pressure, flow.opening, back, forth, mask);
            } else {
                fluid::to_volume_noted(slot, island, &mut part.ends.contents[volume as usize], flow.pressure, flow.opening, back, forth, mask, record);
            }
        });
        true
    }

    fn fluid_flow_to_slot(&mut self, from: u32, to: u32, flow: Flow) -> bool {
        let (Some(&a), Some(&b)) = (self.ends.pipes.get(from as usize), self.ends.pipes.get(to as usize)) else { return false };
        self.record(&flow, |part, record| {
            let fluids = &mut *part.around.fluids;
            fluid::between_noted(&mut fluids.slots, &mut fluids.islands, a, b, flow.pressure, flow.opening, flow.flags[0], flow.filter as u32, record);
        });
        true
    }

    fn electric_connected(&mut self, slot: u32) -> Option<bool> {
        self.ends.wires.get(slot as usize).map(|at| self.around.power.net_of(*at) != crate::drive::power::NONE)
    }

    fn electric_add(&mut self, slot: u32, charge: f32) -> bool {
        let Some(at) = self.ends.wires.get(slot as usize) else { return false };
        if charge > 0.0 {
            self.around.power.add(*at, charge);
        }
        true
    }

    fn electric_remove(&mut self, slot: u32, charge: f32) -> Option<f32> {
        self.ends.wires.get(slot as usize).map(|at| self.around.power.consume(*at, charge))
    }

    fn electric_level(&mut self, slot: u32) -> Option<f32> {
        self.ends.wires.get(slot as usize).map(|at| self.around.power.held_level(*at))
    }

    fn sound(&mut self, source: u32, sound: u32) -> bool {
        source < VOLUMES as u32 && sound < self.ends.sounds
    }

    fn transfer(&mut self, from: u32, to: u32, amount: f32) -> bool {
        self.two(from, to, |a, b| pour(a, b, amount))
    }

    fn transfer_except(&mut self, from: u32, to: u32, fluid: u32, amount: f32) -> bool {
        self.two(from, to, |a, b| pour_but(a, b, fluid, amount))
    }

    fn set_fluid(&mut self, volume: u32, fluid: u32, amount: f32) -> bool {
        let Some(v) = self.ends.volume(volume).filter(|_| (fluid as usize) < FLUIDS) else { return false };
        v.vol[fluid as usize] = amount;
        v.recount();
        true
    }

    fn fluid(&mut self, volume: u32, fluid: u32) -> Option<f32> {
        self.ends.volume(volume)?.vol.get(fluid as usize).copied()
    }

    fn volume(&mut self, volume: u32) -> Option<f32> {
        self.ends.volume(volume).map(|v| v.push())
    }

    fn set_capacity(&mut self, volume: u32, capacity: f32) -> bool {
        self.ends.volume(volume).map(|v| v.cap = capacity).is_some()
    }

    fn capacity(&mut self, volume: u32) -> Option<f32> {
        // `sub_1402A1D90`.
        self.ends.volume(volume).map(|v| v.cap.min(ROOM))
    }

    fn pressure(&mut self, volume: u32) -> Option<f32> {
        self.ends.volume(volume).map(|v| v.level())
    }

    /// `sub_1402A1E40`.
    fn heater_sphere(&mut self, at: V3, radius: f32) -> bool {
        if let Some(at) = self.point(at) {
            self.ends.heat.shape = Shape::Ball { at, radius };
        }
        true
    }

    /// `sub_1402A1F40`: a box about the place `at` is in the part.
    fn heater_box(&mut self, at: &sw_script::addon::Matrix, size: V3) -> bool {
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|axis| self.turn(axis));
        if let ([Some(x), Some(y), Some(z)], Some(middle)) = (axes, self.point([0.0; 3])) {
            let mut part = crate::tile_scene::IDENTITY;
            for (row, axis) in part.chunks_exact_mut(4).zip([x, y, z]) {
                row[..3].copy_from_slice(&axis.map(f64::from));
            }
            part[12..15].copy_from_slice(&middle);
            self.ends.heat.shape = Shape::Box(Hall::new(&crate::tile_scene::mul(at, &part), size));
        }
        true
    }

    fn heater_temperature(&mut self, temperature: f32) -> bool {
        self.ends.heat.heat = temperature;
        true
    }

    fn heater_factor(&mut self, factor: f32, _: f32) -> bool {
        self.ends.heat.factor = factor;
        true
    }

    /// `sub_1402A25B0`: both only turned as the part is, the place from
    /// the body's centre of mass.
    fn impulse(&mut self, impulse: V3, at: V3, wake: bool) -> bool {
        let (Some((frame, _)), Some(force), Some(lever)) = (self.around.place, self.turn(impulse), self.turn(at)) else { return false };
        let middle = frame.mass_point();
        let wake = if wake { Wake::Always } else { Wake::Never };
        self.around.pushes.push(Push { force: limited(force, IMPULSE_MOST, frame.mass), at: frame.point([0, 1, 2].map(|k| middle[k] + lever[k])), wake });
        true
    }

    /// `sub_1402A2750`: the vehicle itself is met as well.
    fn raycast(&mut self, from: V3, to: V3) -> Option<f32> {
        let (_, world) = self.around.place?;
        world.nearest(self.point(from)?, self.point(to)?).map(|d| d as f32)
    }

    fn velocity(&mut self) -> Option<V3> {
        self.back(self.around.place?.0.mass_velocity())
    }

    /// `sub_1402A2B90`: that of the body's centre of mass and what its
    /// spin adds at the place, which is only turned, not moved to the
    /// part.
    fn velocity_at(&mut self, at: V3) -> Option<V3> {
        let frame = self.around.place?.0;
        let (v, w, r) = (frame.mass_velocity(), frame.spin, self.turn(at)?);
        self.back([v[0] + (w[1] * r[2] - w[2] * r[1]), v[1] + (w[2] * r[0] - w[0] * r[2]), v[2] + (w[0] * r[1] - w[1] * r[0])])
    }

    fn spin(&mut self) -> Option<V3> {
        self.back(self.around.place?.0.spin)
    }

    /// `sub_1402A2E70`: a round as a gun's, which every peer makes for
    /// itself. The direction is its velocity.
    fn projectile(&mut self, kind: u32, variant: u32, at: V3, toward: V3) -> bool {
        if self.around.fired.len() >= ROUNDS_MOST {
            return true;
        }
        if let (Some(position), Some(velocity)) = (self.point(at), self.turn(toward)) {
            let length = ((velocity[0] * velocity[0] + velocity[1] * velocity[1]) + velocity[2] * velocity[2]).sqrt();
            let direction = if length > 0.0 { velocity.map(|v| v / length) } else { velocity };
            self.around.fired.push(Fired::Projectile { ammo: kind, kind: variant, position, velocity, direction, fuse: 0.0, scripted: true });
        }
        true
    }

    fn submergence(&mut self, at: V3, radius: f32) -> Option<f32> {
        let Some((at, (_, world))) = self.point(at).zip(self.around.place) else { return Some(0.0) };
        let over = (at[1] - world.water_height(at[0], at[2])) as f32;
        Some(((radius - over) / (radius + radius)).max(0.0).min(1.0))
    }

    fn wind(&mut self) -> Option<V3> {
        let Some((frame, world)) = self.around.place else { return Some([0.0; 3]) };
        self.back(frame.wind(world))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::blueprint::Blueprint;
    use crate::definition::{Catalog, LogicNode, Voxel};
    use crate::drive::Nowhere;
    use crate::logic::Logic;
    use crate::state::Layout;

    /// A row of parts, each with its nodes (given out, kind) one cell after
    /// another and its script, joined by links of (kind, from cell, to
    /// cell). The parts are `cells` apart.
    fn row(parts: &[(&[(bool, u32)], &str)], cells: i32, links: &[(u32, i32, i32)]) -> (Logic, Layout) {
        let mut catalog = Catalog::empty();
        let mut text = String::from("<vehicle><bodies><body><components>");
        for (k, (nodes, script)) in parts.iter().enumerate() {
            let voxels = (0..nodes.len().max(1) as i32).map(|x| Voxel { position: [x, 0, 0], flags: 1, shape: 0 }).collect();
            let nodes: Vec<_> = nodes.iter().zip(0..).map(|(&(is_output, kind), x)| LogicNode { is_output, kind, position: [x, 0, 0] }).collect();
            let definition = ComponentDefinition {
                class: CLASS_LUA,
                mass: 1.0,
                voxels,
                node_orientations: vec![0; nodes.len()],
                nodes,
                script: Some(script.as_bytes().into()),
                sounds: 2,
                ..Default::default()
            };
            catalog.insert(&format!("part{k}"), definition);
            text += &format!("<c d=\"part{k}\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{}\"/></o></c>", k as i32 * cells);
        }
        text += "</components></body></bodies><logic_node_links>";
        for (kind, from, to) in links {
            text += &format!("<logic_node_link type=\"{kind}\"><voxel_pos_0 x=\"{from}\"/><voxel_pos_1 x=\"{to}\"/></logic_node_link>");
        }
        text += "</logic_node_links></vehicle>";
        let plan = Blueprint::parse(&text).unwrap();
        let layout = Layout::of(&text, &plan, &mut catalog).unwrap();
        (Logic::of(&plan, &mut catalog), layout)
    }

    fn step(logic: &mut Logic, ticks: usize) {
        let frame = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        for _ in 0..ticks {
            logic.tick_bodies(Some((&[frame], &Nowhere)), false);
        }
    }

    const COUNTS: &str = "n = 0\n\
        function onParse() n = parser.parseNumber('n', n) name = parser.parseString('name', 'x') end\n\
        function onTick(ticks)\n\
          n = n + ticks\n\
          component.setOutputLogicSlotBool(0, n % 2 == 1)\n\
          component.setOutputLogicSlotFloat(0, n)\n\
          component.setOutputLogicSlotComposite(0, {bool_values = {[3] = true}, float_values = {n * 2}})\n\
          missing = component.setOutputLogicSlotFloat(1, n)\n\
        end";

    /// The scripts of a vehicle's parts share a purse without the guard too:
    /// while more is owed than there may be none of them runs, then they go
    /// on where they were.
    #[test]
    fn a_vehicles_scripts_wait_until_their_time_is_paid_back() {
        let (mut logic, _) = row(&[(&[(true, 1)], COUNTS), (&[(true, 1)], COUNTS)], 10, &[]);
        let numbers = |logic: &mut Logic| {
            let of: Vec<u32> = logic.lua_parts().map(|(_, _, part)| part.ends.outputs[1][0]).collect();
            of.iter().map(|at| logic.values().1[*at as usize]).collect::<Vec<_>>()
        };
        step(&mut logic, 3);
        assert_eq!(numbers(&mut logic), [3.0, 3.0]);
        *logic.purse_mut() = crate::chip::Purse::owing(660_000);
        step(&mut logic, 9);
        assert_eq!(numbers(&mut logic), [3.0, 3.0]);
        step(&mut logic, 9);
        let after = numbers(&mut logic);
        assert!(after.iter().all(|n| (4.0..=12.0).contains(n)), "{after:?}");
    }

    #[test]
    fn scripts_hand_each_other_switches_numbers_and_composites() {
        let sums = "function onTick()\n\
              local v, there = component.getInputLogicSlotFloat(0)\n\
              local c = component.getInputLogicSlotComposite(0)\n\
              local none = component.getInputLogicSlotFloat(1)\n\
              component.setOutputLogicSlotFloat(0, v + c.float_values[1])\n\
              component.setOutputLogicSlotFloat(1, component.getInputLogicSlotBool(0) and v or -v)\n\
              component.setOutputLogicSlotBool(0, there and c.bool_values[3] and not c.bool_values[2])\n\
            end";
        let given = [(true, 0), (true, 1), (true, 5)];
        let taken = [(false, 0), (false, 1), (false, 5), (true, 1), (true, 1), (true, 0)];
        let (mut logic, layout) = row(&[(&given, COUNTS), (&taken, sums)], 10, &[(0, 0, 10), (1, 1, 11), (5, 2, 12)]);
        step(&mut logic, 9);
        let of = |logic: &mut Logic, k: usize| logic.lua_parts().nth(k).unwrap().2.ends.clone();
        let (a, b) = (of(&mut logic, 0), of(&mut logic, 1));
        let (bools, numbers, composites) = logic.values();
        assert_eq!((numbers[a.outputs[1][0] as usize], composites[a.outputs[2][0] as usize].numbers[0]), (9.0, 18.0));
        assert_eq!(composites[a.outputs[2][0] as usize].bools, 4);
        // What it reads is what the wires brought with the last pass.
        let seen = numbers[b.inputs[1][0] as usize];
        assert!(seen == 9.0 || seen == 8.0, "{seen}");
        let sum = numbers[b.outputs[1][0] as usize];
        assert!([24.0, 27.0].contains(&sum), "{sum}");
        let n = sum / 3.0;
        assert_eq!(numbers[b.outputs[1][1] as usize], if n % 2.0 == 1.0 { n } else { -n });
        assert!(bools[b.outputs[0][0] as usize]);

        // The state has every slot where the layout says, and the lists
        // the script keeps come after it.
        let mut block = layout.block.clone();
        let places: Vec<_> = layout.components.iter().map(|p| (p.body, p.component, p.at, p.len)).collect();
        assert_eq!(places.iter().map(|p| p.3).collect::<Vec<_>>(), [4 + 5 + 8 + 136 + 256 + 6, 4 + 5 + 8 + 136 + 16 + 5 + 256 + 6]);
        let numbers = [numbers[a.outputs[1][0] as usize], sum];
        for (k, part) in logic.lua_parts.iter().enumerate() {
            let (at, len) = (places[k].2, places[k].3);
            let (b, n, c) = logic.values();
            part.write_state(&mut block[at..at + len], b, n, c, &logic.drive.net, &logic.drive.fluids, &logic.drive.power);
        }
        let float = |at: usize| f32::from_le_bytes(block[at..at + 4].try_into().unwrap());
        assert_eq!(float(places[0].2 + 4 + 5 + 4), numbers[0]);
        assert_eq!(float(places[1].2 + 4 + 5 + 8 + 136 + 5 + 4), numbers[1]);
        // Twenty degrees in each of the volumes.
        assert_eq!(float(places[0].2 + 4 + 5 + 8 + 136 + 4), 20.0);
    }

    #[test]
    fn what_a_script_keeps_goes_with_the_state_and_comes_back() {
        let nodes = [(true, 0), (true, 1), (true, 5)];
        let (mut logic, _) = row(&[(&nodes, COUNTS)], 1, &[]);
        step(&mut logic, 5);
        let (_, _, part) = logic.lua_parts().next().unwrap();
        let kept = part.write_kept().unwrap();
        let mut wanted = vec![0, 0, 1, 0, 1, 0, b'n'];
        wanted.extend(5f32.to_le_bytes());
        wanted.extend([1, 0, 4, 0, b'n', b'a', b'm', b'e', 1, 0, b'x']);
        assert_eq!(kept, wanted);
        // Let go and streamed in again, it counts on.
        part.put_away();
        step(&mut logic, 1);
        let at = logic.lua_parts[0].ends.outputs[1][0] as usize;
        assert_eq!(logic.values().1[at], 6.0);
        // Another of its kind given that state does too.
        let (mut other, _) = row(&[(&nodes, COUNTS)], 1, &[]);
        other.lua_parts().next().unwrap().2.read_kept(&kept);
        step(&mut other, 2);
        assert_eq!(other.values().1[at], 7.0);
        // A state cut short gives what it has.
        other.lua_parts().next().unwrap().2.read_kept(&kept[..5]);
    }

    /// A script warms a ball, then a box, about its part (`sub_1402A1E40`,
    /// `sub_1402A1F40`): so many degrees by the factor, nothing an eighth
    /// of the degrees in metres away, and nothing in a compartment.
    #[test]
    fn a_script_warms_the_place_about_it() {
        let script = "n = 0\n\
            function onTick()\n\
              n = n + 1\n\
              if n == 1 then component.heaterSetSphere(1, 0, 0, 2, 0) component.heaterSetTemperature(80) component.heaterSetFactor(0.5, 9) end\n\
              if n == 2 then component.heaterSetOrientedBox(matrix.translation(0, 3, 0), 2, 4, 6, 0) end\n\
            end";
        // The second part of the row, 10 cells along.
        let (mut logic, _) = row(&[(&[(true, 0)], "function onTick() end"), (&[(true, 0)], script)], 10, &[]);
        let warmth = |logic: &Logic, x: f64, y: f64| {
            let hazards = crate::hazards::Hazards { scripts: logic.script_heat().collect(), ..Default::default() };
            assert_eq!(hazards.heat([x, y, 0.0], Some((1, 0))).0, 0.0);
            hazards.heat([x, y, 0.0], None).0
        };
        let part = f64::from(logic.lua_parts[1].ends.mount.as_ref().unwrap().position[0]);
        assert_eq!(logic.script_heat().count(), 0);
        step(&mut logic, 1);
        // Ten metres past the ball's edge there is none.
        assert_eq!([1.0, 3.0, 8.0, 13.0].map(|x| warmth(&logic, part + x, 0.0)), [40.0, 40.0, 20.0, 0.0]);
        step(&mut logic, 1);
        assert_eq!([3.0, 5.0, 10.0, 15.0].map(|y| warmth(&logic, part, y)), [40.0, 40.0, 20.0, 0.0]);
        assert_eq!(warmth(&logic, part + 6.0, 3.0), 20.0);
        logic.lua_parts[1].put_away();
        assert_eq!(logic.script_heat().count(), 0);
    }

    #[test]
    fn a_script_has_four_volumes_shafts_and_wires() {
        let script = "function onTick()\n\
              local c = component\n\
              if not done then\n\
                done = true\n\
                c.fluidContentsSetCapacity(0, 100) c.fluidContentsSetCapacity(1, 10)\n\
                c.fluidContentsSetFluidTypeVolume(0, 1, 60) c.fluidContentsSetFluidTypeVolume(0, 0, 20)\n\
                c.fluidContentsTransferVolume(0, 1, 40)\n\
                c.fluidContentsTransferVolumeExceptType(0, 1, 1, 1)\n\
                c.slotTorqueCreateBridge(0, 1) c.slotTorqueSetBridgeRatio(0, 2)\n\
              end\n\
              local _, no = c.fluidContentsGetVolume(4)\n\
              local out = {c.fluidContentsGetFluidTypeVolume(0, 1), c.fluidContentsGetFluidTypeVolume(1, 1), c.fluidContentsGetFluidTypeVolume(1, 0),\n\
                c.fluidContentsGetCapacity(0), c.slotElectricGetChargeFactor(0), c.slotElectricRemoveCharge(0, 0.1), no and 1 or 0}\n\
              for i = 1, 7 do component.setOutputLogicSlotFloat(i - 1, (out[i])) end\n\
            end";
        let mut nodes = vec![(false, 2), (false, 2), (false, 4)];
        nodes.extend([(true, 1); 7]);
        let (mut logic, layout) = row(&[(&nodes, script)], 1, &[]);
        logic.set_infinite_batteries(true);
        step(&mut logic, 2);
        let ends = logic.lua_parts[0].ends.clone();
        let out: Vec<f32> = ends.outputs[1].iter().map(|at| logic.values().1[*at as usize]).collect();
        // Ten of the eighty went over, three quarters of them of the first.
        // A capacity is told as 8 at most (`sub_1402A1D90`).
        assert_eq!(out[..4], [52.5, 7.5, 2.5, 8.0], "{out:?}");
        assert_eq!(out[4..], [1.0, 1.0, 0.0], "{out:?}");
        let slots = [0, 1].map(|k| logic.drive.net.slots[ends.shafts[k] as usize]);
        assert_eq!((slots[0].partner, slots[1].partner), (ends.shafts[1], ends.shafts[0]));
        assert_eq!((slots[0].ratio, slots[1].ratio), (2.0, 0.5));
        assert_eq!(layout.components[0].len, 4 + 7 * 8 + 2 * 24 + 16 + 256 + 6);
    }

    /// Water up to 10 m, and something a metre below everything.
    struct Sea;
    impl Sensing for Sea {
        fn water_height(&self, _x: f64, _z: f64) -> f64 {
            10.0
        }
        fn nearest(&self, from: [f64; 3], to: [f64; 3]) -> Option<f64> {
            (to[1] < from[1]).then(|| from[1] - 1.0)
        }
    }

    #[test]
    fn a_script_pushes_its_body_and_looks_round() {
        let script = "function onTick()\n\
              local v = component\n\
              local out = {}\n\
              v.physicsImpulse(0, 30, 0, 1, 0, 0, true)\n\
              out[1], out[2], out[3] = v.physicsGetLinearVelocity()\n\
              out[4] = v.physicsRaycast(0, 0, 0, 0, -20, 0)\n\
              out[5] = v.getSubmergenceFactor(0, 0, 0, 0.5)\n\
              out[6] = v.getSubmergenceFactor(0, 40, 0, 0.5)\n\
              v.spawnProjectile(0, 1, 0, 1, 0, 0, 0, 800)\n\
              for i = 1, 6 do v.setOutputLogicSlotFloat(i - 1, out[i]) end\n\
            end";
        let mut ends = Ends { mount: Some(Mount::new([4, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3])), ..Ends::default() };
        ends.outputs[1] = (0..6).collect();
        let mut part = LuaPart::new(0, script.as_bytes().into(), ends, None, 0);
        // A quarter turn about y, falling.
        let half = std::f32::consts::FRAC_1_SQRT_2;
        let frame = BodyFrame::new([100.0, 5.0, 0.0], [0.0, half, 0.0, half], [3.0, -2.0, 0.0], [0.0; 3], 10.0);
        let mut numbers = [0.0; 6];
        let (mut net, mut fluids, mut power) = (Net::default(), Fluids::default(), Grid::default());
        let mut around = Around {
            bools: &mut [],
            numbers: &mut numbers,
            composites: &mut [],
            net: &mut net,
            fluids: &mut fluids,
            power: &mut power,
            place: Some((&frame, &Sea)),
            pushes: Vec::new(),
            fired: Vec::new(),
        };
        part.tick(&mut around);
        let Around { pushes, fired, .. } = around;
        assert_eq!(part.take_errors(1), None);
        let near = |a: [f64; 3], b: [f64; 3]| a.iter().zip(&b).all(|(a, b)| (a - b).abs() < 1e-3);
        assert_eq!((pushes.len(), pushes[0].force, pushes[0].wake), (1, [0.0, 30.0, 0.0], Wake::Always));
        // From the middle of the mass, turned as the part is.
        assert!(near(pushes[0].at, [100.0, 5.0, -1.0]), "{:?}", pushes[0].at);
        // The world's +x is the part's +z.
        assert!(near([0, 1, 2].map(|k| f64::from(numbers[k])), [0.0, -2.0, 3.0]), "{numbers:?}");
        assert_eq!(numbers[3..], [4.0, 1.0, 0.0]);
        let [Fired::Projectile { ammo: 0, kind: 1, position, velocity, direction, .. }] = fired[..] else { panic!("{fired:?}") };
        assert!(near(position, [100.0, 5.25, -1.0]) || near(position, [100.0, 6.0, -1.0]), "{position:?}");
        assert!((velocity[0] - 800.0).abs() < 0.1 && (direction[0] - 1.0).abs() < 1e-4);
    }

    /// A loop that makes rounds makes as many as this server follows.
    #[test]
    fn a_tick_makes_only_so_many_rounds() {
        let script = "function onTick() for i = 1, 5000 do component.spawnProjectile(0, 1, 0, 1, 0, 0, 0, 800) end end";
        let ends = Ends { mount: Some(Mount::new([4, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3])), ..Ends::default() };
        let mut part = LuaPart::new(0, script.as_bytes().into(), ends, None, 0);
        let frame = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 10.0);
        let (mut net, mut fluids, mut power) = (Net::default(), Fluids::default(), Grid::default());
        for _ in 0..2 {
            let mut around = Around {
                bools: &mut [],
                numbers: &mut [],
                composites: &mut [],
                net: &mut net,
                fluids: &mut fluids,
                power: &mut power,
                place: Some((&frame, &Sea)),
                pushes: Vec::new(),
                fired: Vec::new(),
            };
            part.tick(&mut around);
            assert_eq!(around.fired.len(), ROUNDS_MOST);
            assert!(around.fired.iter().all(|f| matches!(f, Fired::Projectile { scripted: true, .. })));
        }
        assert_eq!(part.take_errors(1), None);
    }

    #[test]
    fn a_script_that_fails_says_so_once_and_rests() {
        let (mut logic, _) = row(&[(&[(true, 1)], "function onTick() component.setOutputLogicSlotFloat(0, 1) broken() end")], 1, &[]);
        step(&mut logic, 3);
        let (_, _, part) = logic.lua_parts().next().unwrap();
        let (errors, _) = part.take_errors(2).unwrap();
        assert!(errors.len() == 1 && errors[0].contains("broken"), "{errors:?}");
        assert_eq!(part.take_errors(2), None);
        // One that is no Lua at all is a part that does nothing.
        let (mut logic, _) = row(&[(&[], "function onTick( ")], 1, &[]);
        step(&mut logic, 2);
        assert!(logic.lua_parts().next().unwrap().2.take_errors(1).is_some());
    }
}
