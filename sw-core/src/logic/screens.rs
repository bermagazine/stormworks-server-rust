//! Which scripts draw on which monitor, and drawing with them.
//!
//! In the original a script block hands its picture on by its video
//! output, and only a client that shows a monitor calls the scripts behind
//! it, one after another (`onDraw`,
//! `reference/notes/microprocessor_logic.md` D 10); the dedicated server
//! has no such call. Many a player's screen decides things there all the
//! same: a target picked by touching it, a button drawn and pressed in one
//! function. In a game of one's own the host draws, so its copy of the
//! script knows; on a dedicated server each client's copy knows and the
//! server's, which steers the missile, does not.
//!
//! With [`DRAW_NEAR`] set, this server calls `onDraw` too, at the end of a
//! vehicle's tick, for every monitor that is on and has a player within
//! that many metres. Nothing is drawn
//! ([`sw_script::Script::draw`]); what the scripts keep in their variables
//! is the point. The same is done for the headset of a seat a player sits
//! in and for a viewing scope somebody looks through.
//!
//! Followed are the links that carry a picture, the script blocks and
//! video switchboxes of a microprocessor's own group; a script that draws
//! over a camera's picture draws, the camera behind it has none.
//!
//! A picture that comes from elsewhere - over a radio, a connector or a
//! cable (an [`End`]) - is asked for: the screen leaves a [`Wish`] at the
//! end it comes in by, the world hands it to the end that sends it
//! (`sw-server`'s `physics::pictures`), and the vehicle that one is on
//! draws what it sends in its next tick, or asks further on.

use std::sync::atomic::{AtomicU32, Ordering::Relaxed};

use super::sensor::Sensing;
use super::signal::{Signal, REC_VIDEO};
use super::{turned, Kind, Part};
use crate::blueprint::Blueprint;
use crate::chip::plan::{ChipPlan, PartPlan, Source, Value, SCRIPT, VIDEO_SWITCHBOX};
use crate::chip::{Chip, Drawing};
use crate::definition::Catalog;
use crate::drive::BodyFrame;
use crate::hash::HashMap;

/// How near a player has to be to a monitor for its scripts to draw, in
/// metres; 0 (the original's: a server never draws) for none.
/// The server program sets it to [`NEAR`], `--draw-scripts` to another.
pub static DRAW_NEAR: AtomicU32 = AtomicU32::new(0);
pub const NEAR: u32 = 15;

/// What a node or link of a picture carries
/// ([`crate::definition::LogicNode::kind`]).
const VIDEO: u32 = 6;
/// The most scripts one picture goes through: the original's list
/// (`microprocessor_logic.md` D 6).
const LIST: usize = 32;
/// How long a screen that costs more than [`CHEAP_MICROS`] a picture
/// rests: one tick for each of these it cost, up to [`MOST_REST`]. Not
/// while it is touched, nor in the [`AFTER_TOUCH`] ticks after: a press is
/// one tick long for most scripts.
const CHEAP_MICROS: u32 = 500;
const MOST_REST: u32 = 30;
const AFTER_TOUCH: u32 = 30;
/// How many ends a wish is handed on by at most, so that one among radios
/// that relay each other's picture ends.
pub const HOPS: u8 = 8;
/// The screen a headset's and a scope's scripts are told. UNVERIFIED:
/// neither the server nor the definitions name it.
const VISOR: [u32; 2] = [256, 192];

/// Where a picture leaves a vehicle's wires or comes into them, by the
/// part's place in its list: a radio (among [`super::Logic::signals`]), a
/// connector, a hook, winch or other end of a rope.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum End {
    Radio(u32),
    Connector(u32),
    Hook(u32),
}

/// That what comes in by an end is looked at: on a screen of this size,
/// how often it can still be handed on, and whether the screen is touched
/// or was lately.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wish {
    pub vehicle: u32,
    pub end: End,
    pub size: [u32; 2],
    pub hops: u8,
    pub touched: bool,
}

/// Where a picture comes from.
#[derive(Debug, Clone, PartialEq)]
enum Feed {
    /// Another end's, wherever that is.
    End(End),
    /// A script of a microprocessor, which draws over what comes to it.
    Script { chip: u32, script: u32, behind: Option<Box<Feed>> },
    /// A video switchbox: its picture while it is on, and while it is off.
    Switch { chip: u32, switch: u32, on: Option<Box<Feed>>, off: Option<Box<Feed>> },
}

/// What shows a picture.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Shown {
    /// A monitor, by its place among [`super::Logic::signals`].
    Monitor { signal: u32, body: u32, position: [f32; 3] },
    /// A seat's headset, and whether a player sits there.
    Headset { seat: u32, worn: bool },
    Scope { signal: u32 },
}

/// A screen some script draws on, or whose picture comes from elsewhere.
#[derive(Debug, Clone, PartialEq)]
struct Screen {
    on: Shown,
    feed: Feed,
    begun: Begun,
    /// Ticks it rests, and ticks since it was last touched.
    rest: u32,
    untouched: u32,
}

/// A picture whose scripts did not all get their time in one tick: how many
/// did, and what they took in microseconds. It goes on there.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Begun {
    scripts: u32,
    micros: u32,
}

/// What an end sends.
#[derive(Debug, Clone, PartialEq)]
struct Sent {
    end: End,
    feed: Feed,
    begun: Begun,
    rest: u32,
    /// What is asked of it, each size once.
    wanted: Vec<Wish>,
}

/// The pictures of a vehicle that have scripts behind them.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Screens {
    shown: Vec<Screen>,
    sent: Vec<Sent>,
    /// Whether anything of `sent` is asked for.
    asked: bool,
    /// The time the pictures may take, and the first of `shown` that did
    /// not get any in the last tick.
    time: Drawing,
    next: usize,
}

/// The chips of a vehicle as [`super::Logic`] has them: which component
/// each is of.
type Chips = [(usize, usize)];

/// The picture links and the microprocessors' picture outputs.
struct Wiring<'a> {
    plan: &'a Blueprint,
    chips: &'a Chips,
    /// From the voxel a link ends at to the one it starts at.
    links: HashMap<[i32; 3], [i32; 3]>,
    outputs: HashMap<[i32; 3], Gives>,
}

/// What is behind an output that gives a picture.
#[derive(Debug, Clone, Copy)]
enum Gives {
    /// A microprocessor's connection, by the chip and its `id`.
    Chip(u32, u32),
    End(End),
}

impl Wiring<'_> {
    fn chip(&self, chip: u32) -> Option<&ChipPlan> {
        let (b, c) = *self.chips.get(chip as usize)?;
        self.plan.chip(b, c)
    }

    /// What comes to the voxel of an input that takes a picture.
    fn arriving(&self, voxel: [i32; 3], left: usize) -> Option<Feed> {
        let (chip, id) = match *self.outputs.get(self.links.get(&voxel)?)? {
            Gives::Chip(chip, id) => (chip, id),
            Gives::End(end) => return Some(Feed::End(end)),
        };
        let bridge = self.chip(chip)?.root.bridges.iter().find(|b| b.id == id)?;
        self.given(chip, *bridge.inputs.first()?, left)
    }

    /// What an input inside a microprocessor takes: the first part of the
    /// id it names that has such an output, parts before connections.
    fn given(&self, chip: u32, source: Source, left: usize) -> Option<Feed> {
        if source.component_id == 0 || source.disabled || left == 0 {
            return None;
        }
        let plan = self.chip(chip)?;
        let output = |p: &PartPlan| p.fields().unwrap_or_default().into_iter().filter(|f| f.is_output()).nth(source.node_index as usize).map(|f| f.value);
        let part = plan.root.components.iter().chain(&plan.root.bridges).find(|p| p.id == source.component_id && output(p).is_some())?;
        if output(part) != Some(Value::Video) {
            return None;
        }
        let behind = |input: usize| part.inputs.get(input).and_then(|s| self.given(chip, *s, left - 1)).map(Box::new);
        // How many of its kind come before it: the chip's own count.
        let nth = || plan.root.components.iter().take_while(|p| !std::ptr::eq(*p, part)).filter(|p| p.kind == part.kind).count() as u32;
        match (part.is_bridge, part.kind) {
            (false, SCRIPT) => Some(Feed::Script { chip, script: nth(), behind: behind(1) }),
            (false, VIDEO_SWITCHBOX) => Some(Feed::Switch { chip, switch: nth(), on: behind(0), off: behind(1) }),
            (true, _) => {
                let node = plan.nodes.iter().find(|n| n.component_id == part.id && n.kind == VIDEO && n.mode == 1 && plan.is_valid(n))?;
                self.arriving(self.voxel(chip, node.position)?, left - 1)
            }
            _ => None,
        }
    }

    /// Where a node of a microprocessor is in the vehicle's grid, mirrored
    /// as the microprocessor is.
    fn voxel(&self, chip: u32, [x, y, z]: [i32; 3]) -> Option<[i32; 3]> {
        let (b, c) = *self.chips.get(chip as usize)?;
        let mirror = self.plan.chip(b, c)?.transform_index;
        let sign = |bit: u8| if mirror & bit != 0 { -1 } else { 1 };
        Some(turned(&self.plan.bodies[b].components[c], [x * sign(1), y * sign(2), z * sign(4)]))
    }
}

/// The pictures of a vehicle. Left out are those no script with an
/// `onDraw` is behind, here or by what is known here.
pub(super) fn of(plan: &Blueprint, catalog: &mut Catalog, parts: &[Part], signals: &[Signal], made: &[Chip]) -> Screens {
    let mut screens = Screens::default();
    if !plan.links.iter().any(|l| l.kind == VIDEO) {
        return screens;
    }
    let chips: Vec<_> = parts.iter().filter(|p| matches!(p.kind, Kind::Chip { .. })).map(|p| (p.body as usize, p.component as usize)).collect();
    let links = plan.links.iter().filter(|l| l.kind == VIDEO).map(|l| (l.to, l.from)).collect();
    let mut wiring = Wiring { plan, chips: &chips, links, outputs: HashMap::default() };
    for k in 0..chips.len() as u32 {
        let Some(chip) = wiring.chip(k) else { continue };
        let outs: Vec<_> = chip.nodes.iter().filter(|n| n.kind == VIDEO && n.mode != 1 && chip.is_valid(n)).map(|n| (n.position, n.component_id)).collect();
        for (at, id) in outs {
            if let Some(voxel) = wiring.voxel(k, at) {
                wiring.outputs.entry(voxel).or_insert(Gives::Chip(k, id));
            }
        }
    }
    // The voxel each screen and each end takes its picture at.
    let (mut shown, mut ends) = (Vec::new(), Vec::new());
    for part in parts {
        let component = &plan.bodies[part.body as usize].components[part.component as usize];
        let (screen, end) = match part.kind {
            Kind::Signal { signal } => match &signals[signal as usize] {
                Signal::Monitor(_) => (Some(Shown::Monitor { signal, body: part.body, position: component.position.map(|v| v as f32 * 0.25) }), None),
                Signal::Scope { .. } => (Some(Shown::Scope { signal }), None),
                Signal::Radio(r) if r.flags & REC_VIDEO != 0 => (None, Some(End::Radio(signal))),
                _ => continue,
            },
            Kind::Seat { seat } => (Some(Shown::Headset { seat, worn: false }), None),
            Kind::Connector { connector } => (None, Some(End::Connector(connector))),
            Kind::Hook { hook, .. } => (None, Some(End::Hook(hook))),
            _ => continue,
        };
        let Ok(definition) = catalog.get(&component.definition) else { continue };
        let node = |output: bool| definition.nodes.iter().find(|n| n.kind == VIDEO && n.is_output == output).map(|n| component.place(n.position));
        if let Some(end) = end {
            if let Some(voxel) = node(true) {
                wiring.outputs.entry(voxel).or_insert(Gives::End(end));
            }
            ends.extend(node(false).map(|voxel| (end, voxel)));
        }
        if let Some(screen) = screen {
            shown.extend(node(false).map(|voxel| (screen, voxel)));
        }
    }
    let feed = |voxel| wiring.arriving(voxel, LIST).filter(|f| f.draws(made));
    screens.shown.extend(shown.into_iter().filter_map(|(on, voxel)| Some(Screen { on, feed: feed(voxel)?, begun: Begun::default(), rest: 0, untouched: AFTER_TOUCH })));
    screens.sent.extend(ends.into_iter().filter_map(|(end, voxel)| Some(Sent { end, feed: feed(voxel)?, begun: Begun::default(), rest: 0, wanted: Vec::new() })));
    screens
}

impl Screens {
    /// Whether there is nothing to draw for.
    pub(super) fn is_idle(&self) -> bool {
        self.shown.is_empty() && !self.asked || DRAW_NEAR.load(Relaxed) == 0
    }

    /// How many screens have a script behind them, or one elsewhere.
    pub fn count(&self) -> usize {
        self.shown.len()
    }

    /// A player sits down in a seat, or gets up from it.
    pub(super) fn sit(&mut self, of: u32, sits: bool) {
        for screen in &mut self.shown {
            if let Shown::Headset { seat, worn } = &mut screen.on {
                if *seat == of {
                    *worn = sits;
                }
            }
        }
    }

    /// What one of this vehicle's ends sends is looked at: it is drawn in
    /// the next tick.
    pub(super) fn want(&mut self, wish: Wish) {
        let Some(sent) = self.sent.iter_mut().find(|s| s.end == wish.end) else { return };
        self.asked = true;
        match sent.wanted.iter_mut().find(|w| w.size == wish.size) {
            Some(w) => {
                w.hops = w.hops.max(wish.hops);
                w.touched |= wish.touched;
            }
            None => sent.wanted.push(wish),
        }
    }
}

impl Feed {
    /// Whether any script in it has an `onDraw`, or may have one elsewhere.
    fn draws(&self, chips: &[Chip]) -> bool {
        let any = |f: &Option<Box<Feed>>| f.as_ref().is_some_and(|f| f.draws(chips));
        match self {
            Feed::End(_) => true,
            Feed::Script { chip, script, behind } => {
                chips.get(*chip as usize).and_then(|c| c.scripts().get(*script as usize)).is_some_and(sw_script::Script::draws) || any(behind)
            }
            Feed::Switch { on, off, .. } => any(on) || any(off),
        }
    }

    /// The scripts of the picture as it is switched now, the one furthest
    /// behind first; a script that is in it already is not in it again.
    /// `ends` are those it comes in by.
    fn list(&self, chips: &[Chip], out: &mut Vec<(u32, u32)>, ends: &mut Vec<End>) {
        match self {
            Feed::End(end) => ends.push(*end),
            Feed::Script { chip, script, behind } => {
                if let Some(behind) = behind {
                    behind.list(chips, out, ends);
                }
                if !out.contains(&(*chip, *script)) {
                    out.push((*chip, *script));
                }
            }
            Feed::Switch { chip, switch, on, off } => {
                let is_on = chips.get(*chip as usize).is_some_and(|c| c.video_switch(*switch));
                if let Some(feed) = if is_on { on } else { off } {
                    feed.list(chips, out, ends);
                }
            }
        }
    }
}

impl Screens {
    /// The time the pictures may take.
    pub(crate) fn time_mut(&mut self) -> &mut Drawing {
        &mut self.time
    }
}

/// Draws the scripts of a picture; how many ticks it then rests, or `None`
/// when there was no time for all of them. The ends it comes in by are
/// asked for theirs.
fn show(feed: &Feed, begun: &mut Begun, wish: Wish, chips: &mut [Chip], world: &dyn Sensing, time: &mut Drawing, list: &mut Vec<(u32, u32)>, ends: &mut Vec<End>) -> Option<u32> {
    if !time.has_room(wish.touched) {
        return None;
    }
    list.clear();
    ends.clear();
    feed.list(chips, list, ends);
    if wish.hops > 0 {
        ends.iter().for_each(|&end| world.put_wish(Wish { vehicle: world.vehicle(), end, ..wish }));
    }
    for &(chip, script) in list.iter().skip(begun.scripts as usize) {
        if !time.has_room(wish.touched) {
            return None;
        }
        begun.micros = begun.micros.saturating_add(time.run(|| chips[chip as usize].draw(script, wish.size)));
        begun.scripts += 1;
    }
    Some((std::mem::take(begun).micros / CHEAP_MICROS).min(MOST_REST))
}

/// Draws on every monitor that is on and has a player near it, on the
/// headsets that are worn and in the scopes that are looked through, and
/// what the ends send that was asked for; what there is no time for
/// ([`Drawing`]) comes first in the next tick.
pub(super) fn draw(screens: &mut Screens, signals: &[Signal], bools: &[bool], chips: &mut [Chip], world: &dyn Sensing, frame: impl Fn(u32) -> BodyFrame) {
    let near = f64::from(DRAW_NEAR.load(Relaxed));
    let (mut list, mut ends) = (Vec::new(), Vec::new());
    let time = &mut screens.time;
    time.begin();
    if std::mem::take(&mut screens.asked) {
        for sent in &mut screens.sent {
            let mut wanted = std::mem::take(&mut sent.wanted);
            if sent.rest > 0 && !wanted.iter().any(|w| w.touched) {
                sent.rest -= u32::from(!wanted.is_empty());
            } else if near > 0.0 {
                sent.rest = 0;
                for wish in &wanted {
                    let Some(rest) = show(&sent.feed, &mut sent.begun, *wish, chips, world, time, &mut list, &mut ends) else { break };
                    sent.rest = sent.rest.max(rest);
                }
            }
            wanted.clear();
            sent.wanted = wanted;
        }
    }
    let people = world.people();
    if near <= 0.0 || people.is_empty() {
        return;
    }
    let count = screens.shown.len();
    let first = std::mem::take(&mut screens.next);
    let mut waits = None;
    for at in (first.min(count)..count).chain(0..first.min(count)) {
        let screen = &mut screens.shown[at];
        let size = match screen.on {
            Shown::Monitor { signal, .. } => {
                let Some(Signal::Monitor(m)) = signals.get(signal as usize) else { continue };
                if !bools.get(m.power as usize).copied().unwrap_or(false) {
                    continue;
                }
                screen.untouched = if m.touches.iter().any(|t| t.1) { 0 } else { screen.untouched.saturating_add(1) };
                m.size.map(|v| v.max(0) as u32)
            }
            Shown::Headset { worn: true, .. } => VISOR,
            Shown::Scope { signal } if matches!(signals.get(signal as usize), Some(Signal::Scope { by: Some(_), .. })) => VISOR,
            _ => continue,
        };
        if screen.untouched >= AFTER_TOUCH && screen.rest > 0 {
            screen.rest -= 1;
            continue;
        }
        if let Shown::Monitor { body, position, .. } = screen.on {
            let frame = frame(body);
            let at = frame.point(frame.turn(position));
            let within = |p: &[f64; 3]| [0, 1, 2].map(|k| (p[k] - at[k]) * (p[k] - at[k])).iter().sum::<f64>() <= near * near;
            if !people.iter().any(within) {
                continue;
            }
        }
        let wish = Wish { vehicle: 0, end: End::Radio(0), size, hops: HOPS, touched: screen.untouched < AFTER_TOUCH };
        match show(&screen.feed, &mut screen.begun, wish, chips, world, time, &mut list, &mut ends) {
            Some(rest) => screen.rest = rest,
            None => {
                screen.rest = 0;
                waits.get_or_insert(at);
            }
        }
    }
    screens.next = waits.unwrap_or(0);
}
