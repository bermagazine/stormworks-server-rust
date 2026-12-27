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
//! is the point.
//!
//! Followed are the links that carry a picture, the script blocks and
//! video switchboxes of a microprocessor's own group. Not followed are
//! cameras, radios, connectors and ropes, nor the pictures shown to a
//! seat or in a scope.

use std::sync::atomic::{AtomicU32, Ordering::Relaxed};

use super::signal::Signal;
use super::turned;
use crate::blueprint::Blueprint;
use crate::chip::plan::{ChipPlan, PartPlan, Source, Value, SCRIPT, VIDEO_SWITCHBOX};
use crate::chip::Chip;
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

/// Where a picture comes from.
#[derive(Debug, Clone, PartialEq)]
enum Feed {
    /// A script of a microprocessor, which draws over what comes to it.
    Script { chip: u32, script: u32, behind: Option<Box<Feed>> },
    /// A video switchbox: its picture while it is on, and while it is off.
    Switch { chip: u32, switch: u32, on: Option<Box<Feed>>, off: Option<Box<Feed>> },
}

/// A monitor some script draws on.
#[derive(Debug, Clone, PartialEq)]
pub struct Screen {
    /// Its place among [`super::Logic::signals`].
    signal: u32,
    body: u32,
    position: [f32; 3],
    feed: Feed,
    /// Ticks it rests, and ticks since it was last touched.
    rest: u32,
    untouched: u32,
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
    /// The connection behind each output: the chip and the `id`.
    outputs: HashMap<[i32; 3], (u32, u32)>,
}

impl Wiring<'_> {
    fn chip(&self, chip: u32) -> Option<&ChipPlan> {
        let (b, c) = *self.chips.get(chip as usize)?;
        self.plan.chip(b, c)
    }

    /// What comes to the voxel of an input that takes a picture.
    fn arriving(&self, voxel: [i32; 3], left: usize) -> Option<Feed> {
        let (chip, id) = *self.outputs.get(self.links.get(&voxel)?)?;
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

/// The monitors of a vehicle that scripts draw on: `chips` and `monitors`
/// say which component each chip and each monitor (by its place among the
/// signals) is of. Left out are those no script with an `onDraw` is behind.
pub(super) fn of(plan: &Blueprint, catalog: &mut Catalog, chips: &Chips, monitors: &[(u32, usize, usize)], made: &[Chip]) -> Vec<Screen> {
    if monitors.is_empty() || !plan.links.iter().any(|l| l.kind == VIDEO) {
        return Vec::new();
    }
    let links = plan.links.iter().filter(|l| l.kind == VIDEO).map(|l| (l.to, l.from)).collect();
    let mut wiring = Wiring { plan, chips, links, outputs: HashMap::default() };
    for k in 0..chips.len() as u32 {
        let Some(chip) = wiring.chip(k) else { continue };
        let outs: Vec<_> = chip.nodes.iter().filter(|n| n.kind == VIDEO && n.mode != 1 && chip.is_valid(n)).map(|n| (n.position, n.component_id)).collect();
        for (at, id) in outs {
            if let Some(voxel) = wiring.voxel(k, at) {
                wiring.outputs.entry(voxel).or_insert((k, id));
            }
        }
    }
    let mut screens = Vec::new();
    for &(signal, b, c) in monitors {
        let component = &plan.bodies[b].components[c];
        let Ok(definition) = catalog.get(&component.definition) else { continue };
        let Some(node) = definition.nodes.iter().find(|n| n.kind == VIDEO && !n.is_output) else { continue };
        let Some(feed) = wiring.arriving(component.place(node.position), LIST) else { continue };
        if !feed.draws(made) {
            continue;
        }
        let position = component.position.map(|v| v as f32 * 0.25);
        screens.push(Screen { signal, body: b as u32, position, feed, rest: 0, untouched: AFTER_TOUCH });
    }
    screens
}

impl Feed {
    /// Whether any script in it has an `onDraw`.
    fn draws(&self, chips: &[Chip]) -> bool {
        let any = |f: &Option<Box<Feed>>| f.as_ref().is_some_and(|f| f.draws(chips));
        match self {
            Feed::Script { chip, script, behind } => {
                chips.get(*chip as usize).and_then(|c| c.scripts().get(*script as usize)).is_some_and(sw_script::Script::draws) || any(behind)
            }
            Feed::Switch { on, off, .. } => any(on) || any(off),
        }
    }

    /// The scripts of the picture as it is switched now, the one furthest
    /// behind first; a script that is in it already is not in it again.
    fn list(&self, chips: &[Chip], out: &mut Vec<(u32, u32)>) {
        match self {
            Feed::Script { chip, script, behind } => {
                if let Some(behind) = behind {
                    behind.list(chips, out);
                }
                if !out.contains(&(*chip, *script)) {
                    out.push((*chip, *script));
                }
            }
            Feed::Switch { chip, switch, on, off } => {
                let is_on = chips.get(*chip as usize).is_some_and(|c| c.video_switch(*switch));
                if let Some(feed) = if is_on { on } else { off } {
                    feed.list(chips, out);
                }
            }
        }
    }
}

/// Draws on every monitor that is on and has one of `people` near it.
pub(super) fn draw(screens: &mut [Screen], signals: &[Signal], bools: &[bool], chips: &mut [Chip], people: &[[f64; 3]], frame: impl Fn(u32) -> BodyFrame) {
    let near = f64::from(DRAW_NEAR.load(Relaxed));
    if near <= 0.0 || people.is_empty() {
        return;
    }
    let mut list = Vec::new();
    for screen in screens {
        let Some(Signal::Monitor(m)) = signals.get(screen.signal as usize) else { continue };
        if !bools.get(m.power as usize).copied().unwrap_or(false) {
            continue;
        }
        screen.untouched = if m.touches.iter().any(|t| t.1) { 0 } else { screen.untouched.saturating_add(1) };
        if screen.untouched >= AFTER_TOUCH && screen.rest > 0 {
            screen.rest -= 1;
            continue;
        }
        let frame = frame(screen.body);
        let at = frame.point(frame.turn(screen.position));
        let within = |p: &[f64; 3]| [0, 1, 2].map(|k| (p[k] - at[k]) * (p[k] - at[k])).iter().sum::<f64>() <= near * near;
        if !people.iter().any(within) {
            continue;
        }
        list.clear();
        screen.feed.list(chips, &mut list);
        let started = std::time::Instant::now();
        for &(chip, script) in &list {
            chips[chip as usize].draw(script, m.size.map(|v| v.max(0) as u32));
        }
        screen.rest = (started.elapsed().as_micros() as u32 / CHEAP_MICROS).min(MOST_REST);
    }
}
