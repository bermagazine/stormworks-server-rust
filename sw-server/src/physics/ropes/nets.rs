//! The nets (`reference/notes/read_other_forces.md` 1.5, 1.8): four net
//! hooks (class 48, subtype 7) whose rope links close a ring of four, as
//! the sails' ([`super::sails`]). Read in the original (v1.15.26):
//!
//! * the spawn (`sub_140460E20`) gathers the links of type 7 into graphs of
//!   their own (`sub_1404631A0`) and makes a net record (`sub_1404411E0`,
//!   0x1498 bytes: `+320 = 1` its spread, `+324 = 1` fresh, `+360 = 512` what
//!   it holds at most) of every ring of four (`sub_14042C350`, the sails'
//!   search over the nets' list `+80`), event 187 `create_net` to the peers;
//! * when its corners' vehicles are all in the world (`sub_14042CF50` ->
//!   `sub_140432970`): the corners' anchors as a hook's (`sub_1403D4B40`),
//!   fresh: each side `gap + 0.25` (`+304..+316`); then `sub_140429D90`:
//!   four ropes `+48..+72`, corner 0 to 1, 1 to 2, 2 to 3, 3 to 0, each of
//!   resolution 8 (10 nodes), 20 kg, that side's length, damping 0.01
//!   (`sub_1400F7E90`);
//! * each tick, after the ropes and before the sails (`sub_14043B900`), a
//!   net whose four corners are there: its spread `+320` grows by 0.0025
//!   while a corner's "down" latch (`+2624`) is on and none's "up"
//!   (`+2664`), shrinks by as much the other way, held to 0.25 .. 4; each
//!   rope's rest length `spread * side` (`sub_1400F8A80`); the corners'
//!   bodies' mean velocity `v` (`+340`, each `0.25 v_k` added in turn);
//!   `s = min(50 |v|^2, 1000)`, and when `s > 150` each corner deeper than
//!   0.2 in the water (`+4780`, the hook's step B) has its body pushed
//!   away from the corners' middle: `depth * s * unit(corner - middle)` at
//!   the corner's cell (`event_set_impulse`, no waking) - a net dragged
//!   through the sea opens.
//!
//! Not ported: the net's cloth (the 10 x 10 points `+2808` between its
//! ropes' nodes, sagging by `+328..+336`, its mesh `+392` and box
//! `+5208..`), which only draws it and catches; what it catches (the
//! creatures of the world inside its box, through its triangles, events
//! 190 `net_capture` / 191 `net_release`, the fish it lets go by its
//! hooks' input `+4776` as request 39): the world's creatures are not
//! ported (NPCs last); the counts it writes into its hooks (`+756` fish,
//! `+760` spread) are no state and no output. The clients have the net from
//! event 187 `create_net` and its sides' lengths from 188 `sync_net`
//! ([`super::told`]).

use sw_core::space::{RopeId, Space, Wake};
use sw_proto::ropes::NetRecord;
use sw_proto::Event;

use super::sails::{self, Corner, Graph};
use super::{logic_of, End};
use crate::vehicle::Vehicle;

/// A net's spread: its start, the step a tick, and its bounds.
pub const SPREAD: f32 = 1.0;
/// How many fish it holds at most (`+360`).
pub const CAPACITY: u32 = 512;
pub const SPREAD_STEP: f32 = 0.002_499_999_9;
pub const SPREAD_LEAST: f32 = 0.25;
pub const SPREAD_MOST: f32 = 4.0;
/// The ropes' damping (`sub_140429D90`: `sub_1400F7E90(.., 0.0099999998)`).
pub const DAMPING: f64 = 0.009_999_999_776_482_582;
/// The drag that opens a net: `min(|v|^2 * 50, 1000)`, only above 150,
/// for a corner deeper than 0.2.
pub const OPEN_PER_SPEED2: f32 = 50.0;
pub const OPEN_MOST: f32 = 1000.0;
pub const OPEN_LEAST: f32 = 150.0;
pub const OPEN_DEPTH: f32 = 0.2;

/// A net (the original's 0x1498-byte record).
#[derive(Debug, Clone, PartialEq)]
struct Net {
    corners: [Corner; 4],
    /// The corners as the clients were told them.
    told: [sw_proto::ropes::Corner; 4],
    /// Its sides are to be as long as its corners are apart (`+324`).
    fresh: bool,
    ends: Option<[End; 4]>,
    ropes: [Option<RopeId>; 4],
    /// The sides' lengths (`+304..+316`) and the spread (`+320`).
    lengths: [f32; 4],
    spread: f32,
}

/// The world's nets.
#[derive(Debug, Default)]
pub(super) struct Nets {
    graphs: Vec<Graph>,
    nets: Vec<Net>,
}

impl Nets {
    /// A link between two net hooks of a spawn (`sub_1404631A0`).
    pub(super) fn link(&mut self, group: u32, a: (u32, u32, [i32; 3]), b: (u32, u32, [i32; 3])) {
        sails::link(&mut self.graphs, group, a, b);
    }

    /// The new rings of four of every graph that changed
    /// (`sub_140460E20` with `sub_14042C350`).
    pub(super) fn gather(&mut self) -> Vec<[Corner; 4]> {
        sails::gather(&mut self.graphs, self.nets.iter().map(|n| n.corners))
    }

    /// A net's record, not made yet, and event 187 `create_net` (v1.15.33
    /// `sub_1404B4E10`).
    pub(super) fn record(&mut self, corners: [Corner; 4], told: [sw_proto::ropes::Corner; 4]) -> Event {
        self.nets.push(Net { corners, told, fresh: true, ends: None, ropes: [None; 4], lengths: [0.0; 4], spread: SPREAD });
        Event::CreateNet { corners: told }
    }

    /// The nets of a save, which wait for their vehicles.
    pub(super) fn restore(&mut self, nets: impl Iterator<Item = NetRecord>) {
        for n in nets {
            self.record(n.corners.map(sails::waits), n.corners);
            let made = self.nets.last_mut().expect("just recorded");
            (made.lengths, made.spread, made.fresh) = (n.lengths, n.spread, n.set_length);
        }
    }

    /// Event 188 `sync_net` for each made net with a corner on the vehicle.
    pub(super) fn sync(&self, vehicle: u32) -> impl Iterator<Item = Event> + '_ {
        let made = self.nets.iter().filter(move |n| n.ends.is_some() && n.corners.iter().any(|c| c.vehicle == vehicle));
        made.map(|n| Event::SyncNet { corners: n.told, lengths: n.lengths })
    }

    /// The records for who joins, the made ones second.
    pub(super) fn records(&self) -> [Vec<NetRecord>; 2] {
        [false, true].map(|made| {
            let of = self.nets.iter().filter(|n| n.ends.is_some() == made);
            of.map(|n| NetRecord { corners: n.told, lengths: n.lengths, spread: n.spread, capacity: CAPACITY, set_length: n.fresh }).collect()
        })
    }

    /// The nets whose corners are all in the world now get their ropes
    /// (`sub_14042CF50` -> `sub_140432970`, `sub_140429D90`).
    pub(super) fn make(&mut self, space: &mut Space, find: impl Fn(u32, [i32; 3]) -> Option<End>, fresh: Option<u32>) {
        for n in self.nets.iter_mut().filter(|n| n.ends.is_none()) {
            n.fresh |= n.corners.iter().any(|c| Some(c.vehicle) == fresh);
            let kept = (!n.fresh).then_some(n.lengths);
            if let Some((ends, ropes, lengths)) = sails::corner_ropes(space, &n.corners, &find, Some(DAMPING), kept) {
                sails::hooked(&mut n.corners, &ends);
                (n.ends, n.ropes, n.lengths, n.fresh) = (Some(ends), ropes, lengths, false);
            }
        }
    }

    /// How many corners of made nets are on a body.
    pub(super) fn corners_on(&self, piece: sw_core::space::BodyId) -> usize {
        self.nets.iter().filter_map(|n| n.ends.as_ref()).flatten().filter(|e| e.piece == piece).count()
    }

    /// A vehicle left: the ropes of the nets with a corner on it go, and
    /// the nets wait for it.
    pub(super) fn remove(&mut self, vehicle: u32, space: &mut Space) {
        for n in self.nets.iter_mut().filter(|n| n.ends.is_some() && n.corners.iter().any(|c| c.vehicle == vehicle)) {
            for r in n.ropes.iter_mut().filter_map(Option::take) {
                space.remove_soft_rope(r);
            }
            n.ends = None;
        }
        sails::forget(&mut self.graphs, vehicle);
    }

    /// The vehicle is gone for good.
    pub(super) fn forget(&mut self, vehicle: u32) {
        self.nets.retain(|n| n.corners.iter().all(|c| c.vehicle != vehicle));
    }

    /// The nets' tick (`sub_14043B900`), its physics.
    pub(super) fn tick(&mut self, vehicles: &[Vehicle], space: &mut Space) {
        for n in &mut self.nets {
            let (Some(ends), [Some(r0), Some(r1), Some(r2), Some(r3)]) = (n.ends, n.ropes) else { continue };
            let hooks: Vec<sw_core::logic::hook::Hook> =
                n.corners.iter().filter_map(|c| logic_of(vehicles, c.vehicle).and_then(|l| l.hooks().get(c.hook as usize)).cloned()).collect();
            let Ok(hooks) = <[sw_core::logic::hook::Hook; 4]>::try_from(hooks) else { continue };
            // 0x14043B9E0..: "down" spreads it, "up" draws it in.
            let down = hooks.iter().any(|h| h.down);
            let up = hooks.iter().any(|h| h.up);
            if down && !up {
                n.spread += SPREAD_STEP;
            } else if up && !down {
                n.spread -= SPREAD_STEP;
            }
            n.spread = n.spread.max(SPREAD_LEAST).min(SPREAD_MOST);
            for (k, r) in [r0, r1, r2, r3].into_iter().enumerate() {
                space.set_soft_rope_length(r, f64::from(n.spread * n.lengths[k]));
            }
            // The corners' bodies' mean velocity, each a quarter in turn.
            let mut v = [0.0f32; 3];
            for e in &ends {
                let u = space.frame(e.piece).map_or([0.0; 3], |f| f.velocity.map(|c| c as f32));
                for k in 0..3 {
                    v[k] += u[k] * 0.25;
                }
            }
            let s = (((v[1] * v[1]) + (v[0] * v[0])) + (v[2] * v[2])) * OPEN_PER_SPEED2;
            let s = s.min(OPEN_MOST);
            if s <= OPEN_LEAST {
                continue;
            }
            // The corners' middle (`+4752` of each hook, step B).
            let middle = [0, 1, 2].map(|k| (((hooks[0].world[k] + hooks[1].world[k]) + hooks[2].world[k]) + hooks[3].world[k]) * 0.25);
            for (e, h) in ends.iter().zip(&hooks) {
                let depth = h.net_depth;
                if depth <= OPEN_DEPTH {
                    continue;
                }
                let away = unit([0, 1, 2].map(|k| (h.world[k] - middle[k]) as f32));
                let force = away.map(|c| f64::from(depth * (c * s)));
                if let Some(at) = space.world_point(e.piece, e.cell) {
                    space.push(e.piece, force, at, Wake::Never);
                }
            }
        }
    }

    /// Of each net: its corners' hooks and its spread. For prints.
    #[cfg(test)]
    pub(super) fn of(&self) -> Vec<([u32; 4], f32, bool)> {
        self.nets.iter().map(|n| (n.corners.map(|c| c.hook), n.spread, n.ends.is_some())).collect()
    }
}

/// `sub_1400C8770`: a vector of floats made a unit long; (1, 0, 0) when
/// it has no length.
fn unit(v: [f32; 3]) -> [f32; 3] {
    let l = ((v[0] * v[0]) + (v[1] * v[1]) + (v[2] * v[2])).sqrt();
    if l <= 0.0 {
        [1.0, 0.0, 0.0]
    } else {
        [v[0] / l, v[1] / l, v[2] / l]
    }
}
