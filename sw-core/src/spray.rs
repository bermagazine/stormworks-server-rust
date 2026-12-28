//! What sprays: the drops a nozzle, a fluid cannon, a fire extinguisher
//! and a hose throw, and the fires they put out (v1.15.33; every peer
//! flies them on its own, the fires of the world are the host's).
//!
//! * A system (`+0` a list of streams) is part of every body of a vehicle
//!   (`body+1576`) and one is the scene's, for what the characters hold
//!   (`scene+25304`).
//! * A stream is a list of drops one mouth lets go. Its drops
//!   (`sub_140268F70`): the newest is held at the mouth, moved with it
//!   every tick, until it is more than 3 m from the one before it (the
//!   first is let go at once); the next emission makes the next. A drop
//!   takes half the velocity it is given, metres a tick. A mouth that
//!   stops leaves its stream: the drop it held stays where it was for
//!   good, and can still put out a fire of the world that comes near.
//! * A tick (`sub_140269D30`): a drop in the air looks four ticks ahead
//!   with a ray (group 127, mask 255); what it meets stops it there,
//!   and a body of a vehicle is reported with the point; else it moves
//!   and, above y = 0, falls by 0.01 more a tick. It lasts 300 ticks, one
//!   that met something an eighth of what it had left.
//! * Drops against a fire of the world (`sub_14026A400`, the world step
//!   `sub_140547AD0` on the host): each drop within 3 m of a lit fire (or
//!   within twice its size times its magnitude), held, flying or landed,
//!   takes `0.06 / size` off its magnitude, once in its life.
//!
//! Which liquid it is does not matter: diesel puts a fire out as water
//! does. The drops' kind, scale and colour and the mist at the mouth
//! (`sub_140266D00`, `sub_140266D30`) are only drawn and are not kept.
//!
//! Not the original's: the rays are cast only while something burns that
//! the drops could reach (`near`). A drop that flew without flies its way
//! again when that changes, with them: what it meets there stopped it
//! then, and is not reported.

use std::collections::VecDeque;

use crate::drive::{add, scale, BodyFrame, Mount, V3};
use crate::forest::Forest;
use crate::world_fire::Fire;

/// The ticks a drop lasts (`+40`).
pub const LIFE: u32 = 300;
/// What a drop that met something loses of them a tick.
pub const LANDED: u32 = 8;
/// The square of the distance at which the held drop is let go.
const APART: f64 = 9.0;
/// The share of the velocity given that a drop takes.
const HALF: f32 = 0.5;
/// How many ticks ahead a drop looks.
const AHEAD: u32 = 4;
/// How many ticks of its way a drop that looks back asks for at once: in
/// that time it falls 0.3 m off a straight line.
const BACK: usize = 12;
/// What a drop's upward velocity loses a tick above y = 0.
const FALL: f32 = 0.009_999_999_8;
/// How near a drop puts a fire of the world out, at least.
pub const REACH: f32 = 3.0;
/// What a drop takes off a fire of size 1.
pub const DOUSE: f32 = 0.059_999_999;
/// How far beyond its drops the box of a system reaches (`+24`, of a
/// body's `sub_1403FCAD0` and of the scene's `sub_140541990`).
const MARGIN: f64 = 1.0;
/// The drops stopped mouths left behind that are kept; the original keeps
/// them all for as long as the body or the scene lives.
const LEFT_MOST: usize = 1024;
/// The farthest a drop gets from its mouth: a cannon's fastest, 1.38 m a
/// tick for 300 ticks, and what it falls.
pub const FARTHEST: f64 = 600.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// At the mouth.
    Held,
    Flying,
    /// It met something.
    Landed,
}

/// A drop (72 bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Drop {
    at: [f64; 3],
    /// Metres a tick.
    velocity: V3,
    state: State,
    life: u32,
    /// It took from a fire of the world already (`+56`).
    used: bool,
    /// Since when it flies without its rays: its place, velocity and life
    /// then.
    unseen: Option<([f64; 3], V3, u32)>,
}

impl Drop {
    /// Where its ray ends.
    fn ahead(&self) -> [f64; 3] {
        [0, 1, 2].map(|i| f64::from(self.velocity[i] * AHEAD as f32) + self.at[i])
    }

    /// A tick of flight in which it meets nothing.
    fn fly(&mut self) {
        self.at = [0, 1, 2].map(|i| f64::from(self.velocity[i]) + self.at[i]);
        if self.at[1] > 0.0 {
            self.velocity[1] -= FALL;
        }
    }

    /// Flies again what it flew without its rays: where it would have met
    /// something it landed then, and has aged since as what landed does.
    /// [`BACK`] ticks are asked for at once, and one by one where they meet
    /// something.
    fn look_back(&mut self, meets: &mut dyn FnMut([f64; 3], [f64; 3]) -> bool) {
        let Some((at, velocity, life)) = self.unseen.take() else { return };
        let mut then = Drop { at, velocity, life, ..*self };
        let mut steps = Vec::with_capacity(BACK);
        while then.life > self.life {
            steps.clear();
            while steps.len() < BACK && then.life > self.life {
                then.life -= 1;
                steps.push(then);
                then.fly();
            }
            if !meets(steps[0].at, steps[steps.len() - 1].ahead()) {
                continue;
            }
            if let Some(landed) = steps.iter().find(|s| meets(s.at, s.ahead())) {
                let life = landed.life.saturating_sub((landed.life - self.life) * LANDED);
                *self = Drop { at: landed.ahead(), state: State::Landed, life, ..*landed };
                return;
            }
        }
    }
}

/// A stream (32 bytes) and the mouth it is of, if it still sprays.
#[derive(Debug, Clone, PartialEq)]
struct Stream {
    mouth: Option<u32>,
    /// `+25`: its drops look for what is in their way.
    looks: bool,
    drops: VecDeque<Drop>,
}

/// A nozzle's or a fluid cannon's mouth on its body (class 24 type 2,
/// v1.15.33 `sub_1403561D0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Barrel {
    pub mount: Mount,
    /// `dynamic_body_position`, metres: what a cannon turns about.
    pub pivot: V3,
}

/// What a mouth throws out in a tick, in the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sprayed {
    pub body: u32,
    pub component: u32,
    pub at: [f64; 3],
    /// Which way, times how hard: metres a tick, before the share a drop
    /// takes.
    along: V3,
    /// A nozzle opened wide throws sideways too: its two other axes, and
    /// how far (its input, 0 to 1).
    across: [V3; 2],
    spread: f32,
    strength: f32,
}

/// What less liquid than makes no spray, and what more adds nothing.
pub const LEAST: f32 = 0.001;
const MOST: f32 = 0.02;

/// `rand` between two values (`sub_1400D85A0`).
fn between(low: f32, high: f32, rand: &mut dyn FnMut() -> u32) -> f32 {
    (rand() & 0x7FFF) as f32 / 32767.0 * (high - low) + low
}

impl Barrel {
    /// The spray of `liquid` (what left in the tick, any liquid): none for
    /// 0.001 or less. A cannon turns by `rotation` (pivot, pitch, radians)
    /// about its pivot and half a metre above it; a nozzle's first is how
    /// wide it is.
    pub fn spray(&self, body: u32, component: u32, frame: &BodyFrame, rotation: [f32; 2], cannon: bool, liquid: f32) -> Option<Sprayed> {
        if !(liquid > LEAST) {
            return None;
        }
        let strength = (liquid.max(0.0).min(MOST) - LEAST).powf(0.5);
        let signs = self.mount.signs();
        let turn = |v: V3| frame.turn(self.mount.turn(v));
        let point = |v: V3| frame.point(add(frame.turn(self.mount.position), turn(v)));
        if cannon {
            let (sy, cy) = rotation[0].sin_cos();
            let (sp, cp) = rotation[1].sin_cos();
            let pitched = |v: V3| [v[0], v[1] * cp - v[2] * sp, v[1] * sp + v[2] * cp];
            let turned = |v: V3| [v[0] * cy + v[2] * sy, v[1], v[2] * cy - v[0] * sy];
            let mouth = add([0.0, 0.5 * signs[1], 0.0], pitched([0.0, 0.0, 0.2 * signs[2]]));
            return Some(Sprayed {
                body,
                component,
                at: point(add(self.pivot, turned(mouth))),
                along: turn(turned(pitched([0.0, 0.0, signs[2]]))),
                across: [[0.0; 3]; 2],
                spread: 0.0,
                strength,
            });
        }
        let wide = rotation[0] > 0.009_999_999_8;
        Some(Sprayed {
            body,
            component,
            at: point([0.0; 3]),
            along: turn([0.0, signs[1], 0.0]),
            across: [turn([0.0, 0.0, signs[2]]), turn([signs[0], 0.0, 0.0])],
            spread: if wide { rotation[0] } else { 0.0 },
            strength: if wide { strength * (1.0 - rotation[0] * 0.5) } else { strength },
        })
    }
}

impl Sprayed {
    /// The velocity its drops are given (`sub_140268F70`'s argument); a
    /// wide nozzle draws two `rand()`.
    pub fn velocity(&self, rand: &mut dyn FnMut() -> u32) -> V3 {
        let mut along = self.along;
        if self.spread > 0.0 {
            for axis in self.across {
                along = add(along, scale(axis, between(-0.5, 0.5, rand) * self.spread));
            }
        }
        along.map(|v| v * self.strength * 20.0)
    }
}

/// A box, by its lowest and its highest corner.
type Span = ([f64; 3], [f64; 3]);

fn spread(span: &mut Option<Span>, at: [f64; 3]) {
    let (low, high) = span.get_or_insert((at, at));
    for k in 0..3 {
        low[k] = low[k].min(at[k]);
        high[k] = high[k].max(at[k]);
    }
}

/// A system of streams.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sprays {
    streams: Vec<Stream>,
    /// Where the drops are that stopped mouths left behind and that took
    /// from nothing yet.
    left: VecDeque<[f64; 3]>,
    /// The box of all that were left behind: they hang there for good,
    /// used or not.
    hanging: Option<Span>,
    /// `+56`, `+80` without the margin: the box of all its drops, used or
    /// not, as they were before the last tick moved them.
    span: Option<Span>,
}

/// What a drop's ray met: where, and `on` what if that is to be known.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Met<T> {
    pub at: [f64; 3],
    pub on: Option<T>,
}

fn apart(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [0, 1, 2].map(|i| a[i] - b[i]);
    d[1] * d[1] + d[0] * d[0] + d[2] * d[2]
}

impl Sprays {
    /// Nothing sprays and no drop is left.
    pub fn is_empty(&self) -> bool {
        self.streams.is_empty() && self.hanging.is_none()
    }

    /// Whether some drop still moves or a mouth sprays.
    pub fn moves(&self) -> bool {
        !self.streams.is_empty()
    }

    /// How many drops there are.
    pub fn drops(&self) -> usize {
        self.left.len() + self.streams.iter().map(|s| s.drops.len()).sum::<usize>()
    }

    /// Where the drops are, stream by stream, the oldest first.
    pub fn places(&self) -> impl Iterator<Item = [f64; 3]> + '_ {
        self.left.iter().copied().chain(self.streams.iter().flat_map(|s| s.drops.iter().map(|d| d.at)))
    }

    /// Whether some stream is within `reach` of a place, by its newest
    /// drop.
    pub fn within(&self, of: [f64; 3], reach: f64) -> bool {
        self.streams.iter().filter_map(|s| s.drops.back()).any(|d| apart(d.at, of) < reach * reach)
    }

    /// The mouth `mouth` sprays from `at` with `velocity` this tick
    /// (`sub_140268F70`; its stream made when it has none). A new drop
    /// draws two `rand()`.
    pub fn emit(&mut self, mouth: u32, at: [f64; 3], velocity: V3, rand: &mut dyn FnMut() -> u32) {
        self.let_go(mouth, true, at, velocity, rand);
    }

    /// The same of a mouth whose drops nothing stops (the blowout of an oil
    /// rig, `sub_1403B6400`).
    pub fn gush(&mut self, mouth: u32, at: [f64; 3], velocity: V3, rand: &mut dyn FnMut() -> u32) {
        self.let_go(mouth, false, at, velocity, rand);
    }

    fn let_go(&mut self, mouth: u32, looks: bool, at: [f64; 3], velocity: V3, rand: &mut dyn FnMut() -> u32) {
        if !at.iter().all(|v| v.is_finite()) || !velocity.iter().all(|v| v.is_finite()) {
            return;
        }
        let velocity = velocity.map(|v| v * HALF);
        let i = match self.streams.iter().position(|s| s.mouth == Some(mouth)) {
            Some(i) => i,
            None => {
                self.streams.push(Stream { mouth: Some(mouth), looks, drops: VecDeque::new() });
                self.streams.len() - 1
            }
        };
        let drops = &mut self.streams[i].drops;
        let before = drops.len().checked_sub(2).map(|k| drops[k].at);
        match drops.back_mut().filter(|d| d.state == State::Held) {
            Some(held) => {
                *held = Drop { at, velocity, state: State::Held, life: LIFE, used: false, unseen: None };
                if before.is_none_or(|b| apart(at, b) > APART) {
                    held.state = State::Flying;
                }
            }
            None => {
                drops.push_back(Drop { at, velocity, state: State::Held, life: LIFE, used: false, unseen: None });
                // Two shades of it (`+48`, `+44`).
                rand();
                rand();
            }
        }
    }

    /// The mouths for which `sprays` is false stop: each leaves its
    /// stream (`stream+24`).
    pub fn stop(&mut self, sprays: &dyn Fn(u32) -> bool) {
        for s in &mut self.streams {
            if s.mouth.is_some_and(|m| !sprays(m)) {
                s.mouth = None;
            }
        }
    }

    /// One tick of the drops (`sub_140269D30`). `near`: something burns
    /// that they could reach, so that their rays matter; `ray` is the
    /// first thing a segment meets; what was met goes on `hits`.
    pub fn tick<T>(&mut self, near: bool, ray: &mut dyn FnMut([f64; 3], [f64; 3]) -> Option<Met<T>>, hits: &mut Vec<T>) {
        self.span = self.hanging;
        // The oldest drop counts for the box though it is over.
        if let (None, Some(d)) = (self.span, self.streams.iter().find_map(|s| s.drops.front())) {
            spread(&mut self.span, d.at);
        }
        for s in &mut self.streams {
            let near = near && s.looks;
            if near {
                for d in &mut s.drops {
                    d.look_back(&mut |from, to| ray(from, to).is_some());
                }
            }
            while s.drops.front().is_some_and(|d| d.life == 0) {
                s.drops.pop_front();
            }
            for d in &mut s.drops {
                spread(&mut self.span, d.at);
                match d.state {
                    State::Held => {}
                    State::Flying => {
                        if !near && s.looks && d.unseen.is_none() {
                            d.unseen = Some((d.at, d.velocity, d.life));
                        }
                        d.life = d.life.saturating_sub(1);
                        if near {
                            let ahead = d.ahead();
                            if let Some(met) = ray(d.at, ahead) {
                                d.state = State::Landed;
                                d.at = ahead;
                                hits.extend(met.on);
                                continue;
                            }
                        }
                        d.fly();
                    }
                    State::Landed => d.life = d.life.saturating_sub(LANDED),
                }
            }
        }
        // A stream without a mouth goes with its last drop; the one that
        // was held never ages, and is kept only while it can do something.
        let (left, hanging) = (&mut self.left, &mut self.hanging);
        self.streams.retain(|s| match (s.mouth, s.drops.front()) {
            (_, None) => false,
            (None, Some(d)) if d.state == State::Held => {
                spread(hanging, d.at);
                if !d.used {
                    left.push_back(d.at);
                }
                false
            }
            _ => true,
        });
        while self.left.len() > LEFT_MOST {
            self.left.pop_front();
        }
    }

    /// The drops against a lit fire of the world (`sub_14026A400`).
    /// Whether they took the last of it.
    pub fn douse(&mut self, fire: &mut Fire) -> bool {
        let reach = REACH.max(fire.size * fire.magnitude + fire.size * fire.magnitude);
        let reach = reach * reach;
        let place = fire.position;
        let mut out = false;
        let mut take = |at: [f64; 3]| -> bool {
            if !(reach > apart(at, place) as f32) {
                return false;
            }
            let burnt = fire.magnitude != 0.0;
            fire.magnitude = (fire.magnitude - DOUSE / fire.size).max(0.0).min(1.0);
            out |= burnt && fire.magnitude == 0.0;
            fire.warmth = 0.0;
            true
        };
        self.left.retain(|at| !take(*at));
        for d in self.streams.iter_mut().flat_map(|s| &mut s.drops).filter(|d| !d.used) {
            d.used = take(d.at);
        }
        out
    }

    /// The drops that took from no fire yet, against the burning trees
    /// (`sub_1404BC730`).
    pub fn douse_trees(&mut self, forest: &mut Forest) {
        let mut drops: Vec<([f64; 3], bool)> = self.left.iter().copied().chain(self.streams.iter().flat_map(|s| &s.drops).filter(|d| !d.used).map(|d| d.at)).map(|at| (at, false)).collect();
        if drops.is_empty() {
            return;
        }
        // With nothing but what was left behind no tick is made.
        let span = if self.streams.is_empty() { self.hanging } else { self.span };
        let Some((low, high)) = span else { return };
        forest.douse(&mut drops, low.map(|v| v - MARGIN), high.map(|v| v + MARGIN));
        let mut used = drops.into_iter().map(|d| d.1);
        self.left.retain(|_| !used.next().unwrap_or(false));
        for d in self.streams.iter_mut().flat_map(|s| &mut s.drops).filter(|d| !d.used) {
            d.used = used.next().unwrap_or(false);
        }
    }
}

#[cfg(test)]
mod tests;
