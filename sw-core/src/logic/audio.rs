//! The sound of a vehicle's logic: who is heard through which microphone,
//! radio, wire and speaker (`reference/notes/audio.md`).
//!
//! The server plays nothing. An audio slot holds the peers whose voices it
//! carries and how clean they are; the voice packets themselves go from
//! player to player, and the server routes each through the speaker that
//! carries its talker loudest (`sw-server`'s `session::voice`).
//!
//! In v1.15.33: a microphone (class 16 type 51) and a speaker (52) are the
//! cases 0x33 and 0x34 of `sub_14032B9B0`, the seat's headset is the end of
//! `sub_1402AE500`, a hook's step C `sub_14031D590`, the radios' matching
//! `sub_1404AD7C0`, a microprocessor's audio switchbox `sub_1402F1F30`.
//! What a microphone picks up is gathered at the end of the session's tick
//! (`sub_140702510`).
//!
//! All of it is a pass of its own after the parts have worked and before
//! the links carry, as the values are the business of nothing else; a
//! vehicle where nothing is said, in a world where nobody talks, skips it.
//! The place an audio value says it comes from (`+16`) is the clients'.

use super::hook::{subtypes, Hook};
use super::signal::{place as place_of, RadioKey, Signal};
use super::{turned, Kind, Part, Surroundings};
use crate::blueprint::Blueprint;
use crate::chip::plan::{ChipPlan, PartPlan, Source, Value, AUDIO_SWITCHBOX};
use crate::chip::Chip;
use crate::definition::Catalog;
use crate::drive::{train, BodyFrame, Mount};
use crate::hash::HashMap;
use crate::logic::gate::Gate;

/// What a node or link of sound carries
/// ([`crate::definition::LogicNode::kind`]).
pub const AUDIO: u32 = 7;
/// How near a player has to be to a microphone to be picked up, metres
/// (`sub_140702510`).
pub const PICK_UP: f64 = 20.0;
/// What a sink or a microphone hears or is heard by: everybody, nobody.
pub const ALL: i32 = -1;
pub const NOBODY: i32 = -2;

/// An audio value (48 bytes): whose voices, and how clean (`+40`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Voice {
    pub peers: Vec<u32>,
    pub quality: f32,
}

/// A microphone's record (`sub_140275740`), a component's or a headset's.
#[derive(Debug, Clone, PartialEq)]
struct Mic {
    at: [f64; 3],
    /// The one peer it hears, or [`ALL`] or [`NOBODY`].
    only: i32,
    on: bool,
    /// Whom it picked up ([`Net::gather`]).
    peers: Vec<u32>,
}

impl Default for Mic {
    fn default() -> Mic {
        Mic { at: [0.0; 3], only: ALL, on: false, peers: Vec::new() }
    }
}

/// A speaker's record (`sub_140275820`), a component's, a headset's or a
/// handheld radio's: what the voices are routed through.
#[derive(Debug, Clone, PartialEq)]
pub struct Sink {
    pub peers: Vec<u32>,
    pub range: f32,
    pub quality: f32,
    pub at: [f32; 3],
    /// The one peer that hears it, or [`ALL`].
    pub only: i32,
    /// `+40`: whether it carried somebody at the end of the last session
    /// tick.
    pub carries: bool,
}

impl Default for Sink {
    fn default() -> Sink {
        Sink { peers: Vec::new(), range: 20.0, quality: 0.0, at: [0.0; 3], only: ALL, carries: false }
    }
}

/// What is said in the world as the vehicles' ticks ask it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Said {
    /// Whether any player holds the key to talk.
    pub talking: bool,
    /// What the transmitting radios have on their audio inputs, those with
    /// a voice, by the radio.
    pub on_air: Vec<(RadioKey, Voice)>,
}

pub(super) static SILENCE: Said = Said { talking: false, on_air: Vec::new() };

impl Said {
    fn of(&self, key: RadioKey) -> Option<&Voice> {
        self.on_air.iter().find(|(k, _)| *k == key).map(|(_, voice)| voice)
    }
}

/// How well a match of this strength (2.4 of `radio_radar_io.md`) sounds.
pub fn clearness(strength: f32) -> f32 {
    (strength + strength).max(0.0).min(1.0)
}

#[derive(Debug, Clone, PartialEq)]
enum What {
    Mic { gate: u32, inverted: bool, output: u32, mic: Mic },
    Speaker { gate: u32, input: u32, sink: Sink },
    /// `peer` is the one in the seat.
    Headset { peer: Option<u16>, input: u32, output: u32, range: f32, mic: Mic, sink: Sink },
    Radio { signal: u32, input: u32, output: u32 },
    /// A cable pulley keeps what came from each side: from "Rope 1" (`+4080`)
    /// and from "Rope 2" (`+4128`).
    Hook { hook: u32, input: Option<u32>, output: Option<u32>, through: [Voice; 2] },
    Chip { chip: u32, wiring: Wiring },
}

#[derive(Debug, Clone, PartialEq)]
struct Piece {
    body: u32,
    component: u32,
    mount: Mount,
    seat: Option<u32>,
    what: What,
}

/// The copies a microprocessor makes, in the order of its tick
/// ([`Chip::tick`]), as places among [`Net::values`].
#[derive(Debug, Clone, PartialEq, Default)]
struct Wiring {
    before: Vec<(u32, u32)>,
    /// The audio switchboxes: which of the chip's, first and second input,
    /// output.
    switches: Vec<(u32, u32, u32, u32)>,
    after: Vec<(u32, u32)>,
    /// The vehicle's slots it gives to.
    outputs: Vec<u32>,
}

/// The audio parts and links of a vehicle.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Net {
    pieces: Vec<Piece>,
    links: Vec<(u32, u32)>,
    values: Vec<Voice>,
    /// Whether anything of it carries a voice or shows that it does.
    busy: bool,
}

/// The vehicle's lists the pass works with.
pub(super) struct Around<'a> {
    pub gates: &'a mut [Gate],
    pub signals: &'a [Signal],
    pub hooks: &'a [Hook],
    pub chips: &'a [Chip],
    pub bools: &'a mut [bool],
    pub damage: &'a crate::damage::Damage,
}

impl Net {
    pub(super) fn of(plan: &Blueprint, catalog: &mut Catalog, parts: &[Part], gates: &[Gate], signals: &[Signal], hooks: &[Hook]) -> Net {
        let mut net = Net::default();
        // Without a wire of sound nothing of it does anything but a cable
        // pulley, which hands on what another vehicle's hook sends.
        let pulley = |p: &Part| matches!(p.kind, Kind::Hook { hook, .. } if hooks[hook as usize].subtype == subtypes::CABLE_PULLEY);
        if !plan.links.iter().any(|l| l.kind == AUDIO) && !parts.iter().any(pulley) {
            return net;
        }
        // The places of the slots by voxel: outputs, inputs.
        let mut slots: [HashMap<[i32; 3], u32>; 2] = Default::default();
        for part in parts {
            let (b, c) = (part.body as usize, part.component as usize);
            let component = &plan.bodies[b].components[c];
            let Ok(definition) = catalog.get(&component.definition) else { continue };
            let mut slot = |net: &mut Net, is_output: bool, voxel: [i32; 3]| {
                let at = net.value();
                slots[usize::from(!is_output)].entry(voxel).or_insert(at);
                at
            };
            let mut node = |net: &mut Net, is_output: bool| {
                let node = definition.nodes.iter().find(|n| n.kind == AUDIO && n.is_output == is_output)?;
                Some(slot(net, is_output, component.place(node.position)))
            };
            let mut seat = None;
            let what = match part.kind {
                Kind::Gate { gate } if gates[gate as usize].gate_type == 51 => {
                    let Some(output) = node(&mut net, true) else { continue };
                    let inverted = plan.gate(b, c).is_some_and(|g| g.is_inverted);
                    What::Mic { gate, inverted, output, mic: Mic::default() }
                }
                Kind::Gate { gate } if gates[gate as usize].gate_type == 52 => {
                    let Some(input) = node(&mut net, false) else { continue };
                    What::Speaker { gate, input, sink: Sink { range: definition.radar_range, ..Sink::default() } }
                }
                // A seat's headset, once a hat is chosen for it.
                Kind::Seat { seat: which } if plan.drive(b, c).hat_mesh.unwrap_or(0) != 0 => {
                    let (output, input) = (node(&mut net, true), node(&mut net, false));
                    if output.is_none() && input.is_none() {
                        continue;
                    }
                    seat = Some(which);
                    let (output, input) = (output.unwrap_or_else(|| net.value()), input.unwrap_or_else(|| net.value()));
                    What::Headset { peer: None, input, output, range: definition.radar_range, mic: Mic { only: NOBODY, ..Mic::default() }, sink: Sink::default() }
                }
                Kind::Signal { signal } if matches!(signals[signal as usize], Signal::Radio(_)) => {
                    let (Some(output), Some(input)) = (node(&mut net, true), node(&mut net, false)) else { continue };
                    What::Radio { signal, input, output }
                }
                Kind::Hook { hook, .. } => {
                    let (output, input) = (node(&mut net, true), node(&mut net, false));
                    if output.is_none() && input.is_none() && !pulley(part) {
                        continue;
                    }
                    What::Hook { hook, input, output, through: Default::default() }
                }
                Kind::Chip { chip: which } => {
                    let Some(chip) = plan.chip(b, c) else { continue };
                    let mirror = chip.transform_index;
                    let sign = |bit: u8| if mirror & bit != 0 { -1 } else { 1 };
                    let voxel = |[x, y, z]: [i32; 3]| turned(component, [x * sign(1), y * sign(2), z * sign(4)]);
                    let Some(wiring) = net.wire(chip, |net, is_output, at| slot(net, is_output, voxel(at))) else { continue };
                    What::Chip { chip: which, wiring }
                }
                _ => continue,
            };
            let mount = Mount::new(component.position, component.rotation, component.mirror, [0.0; 3]);
            net.pieces.push(Piece { body: part.body, component: part.component, mount, seat, what });
        }
        for link in plan.links.iter().filter(|l| l.kind == AUDIO) {
            if let (Some(from), Some(to)) = (slots[0].get(&link.from), slots[1].get(&link.to)) {
                net.links.push((*from, *to));
            }
        }
        net
    }

    fn value(&mut self) -> u32 {
        self.values.push(Voice::default());
        self.values.len() as u32 - 1
    }

    /// The sound inside a microprocessor's own group; none when it has no
    /// connection for it.
    fn wire(&mut self, plan: &ChipPlan, mut slot: impl FnMut(&mut Net, bool, [i32; 3]) -> u32) -> Option<Wiring> {
        if !plan.nodes.iter().any(|n| n.kind == AUDIO && plan.is_valid(n)) {
            return None;
        }
        let root = &plan.root;
        let mut wiring = Wiring::default();
        // The inputs and the output of every part that has sound.
        let audio = |p: &PartPlan| p.fields().unwrap_or_default().into_iter().any(|f| f.is_output() && f.value == Value::Audio);
        let lay = |net: &mut Net, p: &PartPlan| audio(p).then(|| if p.is_bridge { [net.value(), u32::MAX, net.value()] } else { [net.value(), net.value(), net.value()] });
        let components: Vec<_> = root.components.iter().map(|p| lay(self, p)).collect();
        let bridges: Vec<_> = root.bridges.iter().map(|p| lay(self, p)).collect();
        // The output a wire names: of the first part of its id that has
        // one of that place, parts before connections.
        let output = |p: &PartPlan, n: u32| p.fields().unwrap_or_default().into_iter().filter(|f| f.is_output()).nth(n as usize).is_some();
        let from = |source: Option<&Source>| {
            let source = source.filter(|s| s.component_id != 0 && !s.disabled)?;
            let all = root.components.iter().zip(&components).chain(root.bridges.iter().zip(&bridges));
            let (_, laid) = all.into_iter().find(|(p, _)| p.id == source.component_id && output(p, source.node_index))?;
            laid.map(|[_, _, out]| out)
        };
        let node = |p: &PartPlan, takes: bool| plan.nodes.iter().find(|n| n.component_id == p.id && n.kind == AUDIO && (n.mode == 1) == takes && plan.is_valid(n));
        let (mut pulls, mut outer) = (Vec::new(), Vec::new());
        for (p, laid) in root.bridges.iter().zip(&bridges) {
            let Some([inner, _, out]) = *laid else { continue };
            if p.kind % 2 == 0 {
                if let Some(n) = node(p, true) {
                    wiring.before.push((slot(self, false, n.position), inner));
                }
                pulls.push((inner, out));
            } else {
                if let Some(from) = from(p.inputs.first()) {
                    wiring.after.push((from, inner));
                }
                wiring.after.push((inner, out));
                if let Some(n) = node(p, false) {
                    let place = slot(self, true, n.position);
                    outer.push((out, place));
                    wiring.outputs.push(place);
                }
            }
        }
        wiring.before.append(&mut pulls);
        for (n, (p, laid)) in root.components.iter().zip(&components).filter(|(p, _)| p.kind == AUDIO_SWITCHBOX).enumerate() {
            let Some([first, second, out]) = *laid else { continue };
            for (input, place) in [(0, first), (1, second)] {
                if let Some(from) = from(p.inputs.get(input)) {
                    wiring.before.push((from, place));
                }
            }
            wiring.switches.push((n as u32, first, second, out));
        }
        wiring.after.append(&mut outer);
        Some(wiring)
    }

    pub fn is_empty(&self) -> bool {
        self.pieces.is_empty()
    }

    /// Who sits in a seat, for its headset.
    pub(super) fn sit(&mut self, seat: u32, by: Option<u16>) {
        for piece in self.pieces.iter_mut().filter(|p| p.seat == Some(seat)) {
            if let What::Headset { peer, .. } = &mut piece.what {
                *peer = by;
            }
        }
    }

    /// The pass; whether a slot or a state other than sound changed.
    pub(super) fn tick<W: Surroundings>(&mut self, around: Around, place: Option<(&[BodyFrame], &W)>) -> bool {
        let Some((frames, world)) = place else { return false };
        let sensing = world.sensing();
        let said = sensing.said();
        if !self.busy && !said.talking && said.on_air.is_empty() {
            return false;
        }
        let Around { gates, signals, hooks, chips, bools, damage } = around;
        let Net { pieces, links, values, .. } = self;
        let mut changed = false;
        let mut show = |gate: &mut Gate, bools: &mut [bool], on: bool| {
            let slot = &mut bools[gate.bools as usize + 2];
            changed |= *slot != on || gate.output_bool_val != on;
            (*slot, gate.output_bool_val) = (on, on);
        };
        for piece in pieces.iter_mut() {
            let damage = damage.value(piece.body, piece.component);
            let at = || place_of(&piece.mount, train::frame(frames, piece.body)).0;
            match &mut piece.what {
                What::Mic { gate, inverted, output, mic } => {
                    let gate = &mut gates[*gate as usize];
                    if damage != 0 && gate.off {
                        continue;
                    }
                    let on = gate.input_bool_1_val != *inverted;
                    let out = &mut values[*output as usize];
                    if damage == 0 {
                        if gate.powered {
                            out.quality = 1.0;
                        }
                        if gate.powered && on {
                            mic.at = at();
                            out.peers.clone_from(&mic.peers);
                        } else {
                            out.peers.clear();
                        }
                    }
                    mic.on = on;
                    show(gate, bools, !out.peers.is_empty());
                }
                What::Speaker { gate, input, sink } => {
                    let gate = &mut gates[*gate as usize];
                    if damage != 0 && gate.off {
                        continue;
                    }
                    let heard = &values[*input as usize];
                    sink.peers.clear();
                    if damage == 0 && gate.powered {
                        sink.peers.extend_from_slice(&heard.peers);
                        sink.at = at().map(|v| v as f32);
                    }
                    show(gate, bools, sink.carries);
                    sink.quality = heard.quality;
                }
                What::Headset { peer, input, output, range, mic, sink } => {
                    if damage != 0 {
                        continue;
                    }
                    let out = &mut values[*output as usize];
                    out.quality = 1.0;
                    if let Some(peer) = peer {
                        mic.at = at();
                        out.peers.clone_from(&mic.peers);
                        mic.only = i32::from(*peer);
                    } else {
                        out.peers.clear();
                        mic.only = NOBODY;
                    }
                    mic.on = peer.is_some();
                    let heard = &values[*input as usize];
                    sink.peers.clear();
                    (sink.range, sink.quality) = (*range, heard.quality);
                    if let Some(peer) = peer {
                        sink.only = i32::from(*peer);
                        sink.peers.extend_from_slice(&heard.peers);
                        sink.at = at().map(|v| v as f32);
                    } else {
                        sink.only = ALL;
                        sink.at = [0.0, -100.0, 0.0];
                    }
                }
                What::Radio { signal, output, .. } => {
                    let Signal::Radio(radio) = &signals[*signal as usize] else { continue };
                    let heard = sensing.heard((sensing.vehicle(), radio.index));
                    let out = &mut values[*output as usize];
                    match heard {
                        Some(heard) => match said.of(heard.from) {
                            Some(voice) => {
                                out.clone_from(voice);
                                out.quality *= clearness(heard.strength);
                            }
                            None => *out = Voice::default(),
                        },
                        None => *out = Voice::default(),
                    }
                }
                What::Chip { chip, wiring } => {
                    if chips.get(*chip as usize).is_some_and(Chip::is_dark) {
                        for place in &wiring.outputs {
                            values[*place as usize] = Voice::default();
                        }
                        continue;
                    }
                    wiring.before.iter().for_each(|&(from, to)| copy(values, from, to));
                    for &(n, first, second, out) in &wiring.switches {
                        let on = chips.get(*chip as usize).is_some_and(|c| c.audio_switch(n));
                        copy(values, if on { first } else { second }, out);
                    }
                    wiring.after.iter().for_each(|&(from, to)| copy(values, from, to));
                }
                What::Hook { .. } => {}
            }
        }
        // Step C of the hooks: what each hands a partner on this vehicle.
        for i in 0..pieces.len() {
            let What::Hook { hook, .. } = pieces[i].what else { continue };
            if damage.value(pieces[i].body, pieces[i].component) >= 5 {
                continue;
            }
            for k in 0..2 {
                let Some(partner) = hooks[hook as usize].partners[k].filter(|p| p.local) else { continue };
                let there = |p: &Piece| matches!(p.what, What::Hook { hook, .. } if hook == partner.hook) && damage.value(p.body, p.component) < 5;
                let Some(to) = pieces.iter().position(there) else { continue };
                let Some(voice) = sends(&pieces[i], values, hooks, k) else { continue };
                receives(&mut pieces[to], values, hooks, partner.second, voice);
            }
        }
        for &(from, to) in links.iter() {
            copy(values, from, to);
        }
        // What the radios send is on the air as the links left it: the
        // matching comes after every vehicle's tick.
        for piece in pieces.iter() {
            if let What::Radio { signal, input, .. } = &piece.what {
                let voice = &values[*input as usize];
                if let (Signal::Radio(radio), false) = (&signals[*signal as usize], voice.peers.is_empty()) {
                    sensing.put_voice((sensing.vehicle(), radio.index), voice.clone());
                }
            }
        }
        self.busy = self.values.iter().any(|v| !v.peers.is_empty())
            || self.pieces.iter().any(|p| match &p.what {
                What::Mic { gate, mic, .. } => !mic.peers.is_empty() || gates[*gate as usize].output_bool_val,
                What::Speaker { gate, sink, .. } => !sink.peers.is_empty() || sink.carries || gates[*gate as usize].output_bool_val,
                What::Headset { mic, sink, .. } => !mic.peers.is_empty() || !sink.peers.is_empty(),
                What::Hook { through, .. } => through.iter().any(|v| !v.peers.is_empty()),
                _ => false,
            });
        changed
    }

    /// The end of the session's tick: every microphone that is on picks up
    /// the talking players near it, and every speaker knows whether it
    /// carries somebody.
    pub fn gather(&mut self, talkers: &[(u16, [f64; 3])]) {
        if !self.busy && talkers.is_empty() {
            return;
        }
        for piece in &mut self.pieces {
            let (mic, sink) = match &mut piece.what {
                What::Mic { mic, .. } => (Some(mic), None),
                What::Speaker { sink, .. } => (None, Some(sink)),
                What::Headset { mic, sink, .. } => (Some(mic), Some(sink)),
                _ => continue,
            };
            if let Some(mic) = mic {
                mic.peers.clear();
                if mic.on {
                    let near = |at: [f64; 3]| {
                        let d = [0, 1, 2].map(|k| at[k] - mic.at[k]);
                        (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() < PICK_UP
                    };
                    let heard = talkers.iter().filter(|(peer, at)| (mic.only == ALL || mic.only == i32::from(*peer)) && near(*at));
                    mic.peers.extend(heard.map(|(peer, _)| u32::from(*peer)));
                    self.busy |= !mic.peers.is_empty();
                }
            }
            if let Some(sink) = sink {
                sink.carries = !sink.peers.is_empty();
            }
        }
    }

    /// The speakers that carry somebody.
    pub fn sinks(&self) -> impl Iterator<Item = &Sink> {
        self.pieces.iter().filter_map(|p| match &p.what {
            What::Speaker { sink, .. } | What::Headset { sink, .. } => Some(sink),
            _ => None,
        })
        .filter(|s| !s.peers.is_empty())
    }

    /// What a hook hands the partner of its `k`-th rope on another vehicle.
    pub fn hook_sends(&self, hooks: &[Hook], hook: u32, k: usize) -> Option<Voice> {
        let piece = self.pieces.iter().find(|p| matches!(p.what, What::Hook { hook: h, .. } if h == hook))?;
        sends(piece, &self.values, hooks, k)
    }

    /// Its rope went: what it got is reset (`sub_14048F220`).
    pub(super) fn hook_resets(&mut self, hook: u32) {
        for piece in &self.pieces {
            if let What::Hook { hook: h, output: Some(at), .. } = piece.what {
                if h == hook {
                    self.values[at as usize] = Voice::default();
                }
            }
        }
    }

    /// And what it takes from one.
    pub fn hook_receives(&mut self, hooks: &[Hook], hook: u32, second: bool, voice: Voice) {
        self.busy |= !voice.peers.is_empty();
        if let Some(piece) = self.pieces.iter_mut().find(|p| matches!(p.what, What::Hook { hook: h, .. } if h == hook)) {
            receives(piece, &mut self.values, hooks, second, voice);
        }
    }
}

fn copy(values: &mut [Voice], from: u32, to: u32) {
    if from != to {
        let mut out = std::mem::take(&mut values[to as usize]);
        out.clone_from(&values[from as usize]);
        values[to as usize] = out;
    }
}

/// What a hook gives its first or its second partner: its audio input to
/// the first; a cable pulley what came from the other side.
fn sends(piece: &Piece, values: &[Voice], hooks: &[Hook], k: usize) -> Option<Voice> {
    let What::Hook { hook, input, through, .. } = &piece.what else { return None };
    match (hooks[*hook as usize].subtype == subtypes::CABLE_PULLEY, k) {
        (true, 0) => Some(through[1].clone()),
        (true, _) => Some(through[0].clone()),
        (false, 0) => input.map(|at| values[at as usize].clone()),
        _ => None,
    }
}

fn receives(piece: &mut Piece, values: &mut [Voice], hooks: &[Hook], second: bool, voice: Voice) {
    let What::Hook { hook, output, through, .. } = &mut piece.what else { return };
    if hooks[*hook as usize].subtype == subtypes::CABLE_PULLEY {
        through[usize::from(second)] = voice;
    } else if let Some(at) = output {
        values[*at as usize] = voice;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::definition::{ComponentDefinition, LogicNode, Voxel};
    use crate::drive::Surroundings;
    use crate::logic::sensor::Sensing;
    use crate::logic::signal::Heard;
    use crate::logic::Logic;
    use std::cell::RefCell;

    /// The connections of a microprocessor that take sound.
    const AUDIO_IN: u32 = 8;

    /// A world where only sound is of interest.
    #[derive(Default)]
    struct Air {
        said: Said,
        heard: Option<Heard>,
        sent: RefCell<Vec<(RadioKey, Voice)>>,
    }

    impl Sensing for Air {
        fn vehicle(&self) -> u32 {
            7
        }
        fn said(&self) -> &Said {
            &self.said
        }
        fn heard(&self, _key: RadioKey) -> Option<Heard> {
            self.heard
        }
        fn put_voice(&self, key: RadioKey, voice: Voice) {
            self.sent.borrow_mut().push((key, voice));
        }
    }

    impl Surroundings for Air {
        fn ray(&self, _from: [f64; 3], _direction: [f32; 3], _length: f32) -> Option<crate::drive::wheel::Contact> {
            None
        }
        fn water(&self, _x: f64, _z: f64) -> f64 {
            -100.0
        }
        fn sensing(&self) -> &dyn Sensing {
            self
        }
    }

    fn talk() -> Air {
        Air { said: Said { talking: true, on_air: Vec::new() }, ..Air::default() }
    }

    fn catalog() -> Catalog {
        let node = |is_output, kind, x| LogicNode { is_output, kind, position: [x, 0, 0] };
        let part = |class, nodes: Vec<LogicNode>| ComponentDefinition {
            class,
            mass: 1.0,
            voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }],
            node_orientations: vec![0; nodes.len()],
            nodes,
            ..Default::default()
        };
        let mut catalog = Catalog::empty();
        catalog.insert("mic", ComponentDefinition { logic_gate_type: 51, ..part(16, vec![node(true, AUDIO, 0), node(false, 0, 0), node(true, 0, 1)]) });
        catalog.insert("speaker", ComponentDefinition { logic_gate_type: 52, radar_range: 100.0, ..part(16, vec![node(false, AUDIO, 0), node(true, 0, 0)]) });
        catalog.insert("button", ComponentDefinition { button_type: 1, ..part(8, vec![node(true, 0, 0)]) });
        catalog.insert("microprocessor", part(super::super::CLASS_MICROPROCESSOR, Vec::new()));
        catalog
    }

    /// Parts in a row by name and further attributes, joined by links.
    fn row(parts: &[(&str, i32, &str)], links: &[(u32, i32, i32)]) -> Logic {
        let mut text = String::from("<vehicle><bodies><body><components>");
        for (name, x, more) in parts {
            text += &format!("<c d=\"{name}\"><o r=\"1,0,0,0,1,0,0,0,1\" {more}><vp x=\"{x}\"/></o></c>");
        }
        text += "</components></body></bodies><logic_node_links>";
        for (kind, from, to) in links {
            text += &format!("<logic_node_link type=\"{kind}\"><voxel_pos_0 x=\"{from}\"/><voxel_pos_1 x=\"{to}\"/></logic_node_link>");
        }
        text += "</logic_node_links></vehicle>";
        let mut logic = Logic::of(&Blueprint::parse(&text).unwrap(), &mut catalog());
        logic.set_infinite_batteries(true);
        logic
    }

    /// A tick of the vehicle at rest at the origin, then the session's.
    fn step(logic: &mut Logic, air: &Air, talkers: &[(u16, [f64; 3])]) {
        let frame = BodyFrame::new([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0);
        logic.tick_bodies(Some((&[frame], air)), false);
        logic.gather_voices(talkers);
    }

    /// The peers of its speakers, and whether each gate says it carries.
    fn state(logic: &Logic) -> (Vec<u32>, Vec<bool>) {
        let heard = logic.audio().sinks().flat_map(|s| s.peers.clone()).collect();
        (heard, logic.gates().iter().map(|g| g.output_bool_val).collect())
    }

    const NEAR: &[(u16, [f64; 3])] = &[(3, [5.0, 0.0, 0.0]), (4, [19.9, 0.0, 0.0]), (5, [20.1, 0.0, 0.0])];

    #[test]
    fn a_voice_goes_from_the_microphone_to_the_speaker() {
        // Not switched on, so inverted.
        let mut logic = row(&[("mic", 0, "is_inverted=\"true\""), ("speaker", 4, "")], &[(AUDIO, 0, 4)]);
        let air = talk();
        // Picked up at the end of the first tick, given in the second,
        // played in the third; that it is, the speaker says in the fourth.
        let expected: [(&[u32], [bool; 2]); 4] = [(&[], [false, false]), (&[], [true, false]), (&[3, 4], [true, false]), (&[3, 4], [true, true])];
        for (tick, (heard, on)) in expected.into_iter().enumerate() {
            step(&mut logic, &air, NEAR);
            assert_eq!(state(&logic), (heard.to_vec(), on.to_vec()), "tick {tick}");
        }
        let sink = logic.audio().sinks().next().unwrap().clone();
        assert_eq!((sink.range, sink.quality, sink.at, sink.only), (100.0, 1.0, [1.0, 0.0, 0.0], ALL));
        // Quiet again: it goes the same way, and then the pass has nothing
        // left to do.
        let quiet = Air::default();
        for _ in 0..5 {
            step(&mut logic, &quiet, &[]);
        }
        assert_eq!(state(&logic), (vec![], vec![false, false]));
        assert!(!logic.audio.busy);
    }

    #[test]
    fn a_microphone_works_switched_on_and_undamaged() {
        let mut logic = row(&[("mic", 0, ""), ("speaker", 4, "")], &[(AUDIO, 0, 4)]);
        let air = talk();
        for _ in 0..4 {
            step(&mut logic, &air, NEAR);
        }
        assert_eq!(state(&logic), (vec![], vec![false, false]), "its input is off");
        let input = logic.gates()[0].bools as usize;
        logic.values_mut().0[input] = true;
        for _ in 0..4 {
            step(&mut logic, &air, NEAR);
        }
        assert_eq!(state(&logic), (vec![3, 4], vec![true, true]));
        // Without electricity both are silent.
        logic.set_infinite_batteries(false);
        for _ in 0..3 {
            step(&mut logic, &air, NEAR);
        }
        assert_eq!(state(&logic), (vec![], vec![false, false]));
    }

    #[test]
    fn a_microprocessors_audio_switchbox_picks_the_microphone() {
        let node = |id: u32, mode: u32, kind: u32, x: i32| format!("<n id=\"{id}\" component_id=\"{id}\"><node mode=\"{mode}\" type=\"{kind}\"><position x=\"{x}\"/></node></n>");
        let inner = |kind: u32, id: u32, inputs: &[(u32, u32)]| {
            let inputs: String = inputs.iter().map(|(n, from)| format!("<in{n} component_id=\"{from}\"/>")).collect();
            format!("<c type=\"{kind}\"><object id=\"{id}\">{inputs}</object></c>")
        };
        let chip = format!(
            "><microprocessor_definition width=\"4\" length=\"1\"><nodes>{}</nodes><group><components>{}</components><components_bridge>{}</components_bridge></group></microprocessor_definition",
            [node(1, 1, AUDIO, 0), node(2, 1, AUDIO, 1), node(3, 1, 0, 2), node(4, 0, AUDIO, 3)].concat(),
            inner(AUDIO_SWITCHBOX, 5, &[(1, 1), (2, 2), (3, 3)]),
            [inner(AUDIO_IN, 1, &[]), inner(AUDIO_IN, 2, &[]), inner(0, 3, &[]), inner(AUDIO_IN + 1, 4, &[(1, 5)])].concat(),
        );
        let mut logic = row(
            &[("mic", 0, "is_inverted=\"true\""), ("mic", 40, "is_inverted=\"true\""), ("microprocessor", 10, &chip), ("speaker", 20, ""), ("button", 30, "")],
            &[(AUDIO, 0, 10), (AUDIO, 40, 11), (0, 30, 12), (AUDIO, 13, 20)],
        );
        let air = talk();
        // Player 3 stands where only the first is in reach, 5 by the second.
        let talkers = [(3, [-15.0, 0.0, 0.0]), (5, [25.0, 0.0, 0.0])];
        for _ in 0..5 {
            step(&mut logic, &air, &talkers);
        }
        assert_eq!(state(&logic).0, [5], "off: the second input");
        logic.press([30, 0, 0], [0.0; 3], true, false);
        for _ in 0..5 {
            step(&mut logic, &air, &talkers);
        }
        assert_eq!(state(&logic).0, [3], "on: the first");
    }
}
