//! The sails (`reference/notes/read_other_forces.md` 1.4, 1.7): four sail
//! hooks (class 48, subtype 10) whose rope links close a ring of four.
//! Read in the original (v1.15.26):
//!
//! * the spawn (`sub_140460E20`) gathers the links of type 10 into a graph
//!   of hooks (`sub_1404631A0`: a hook is a node the first time a link
//!   names it, with that rope node's cell; each link an edge both ways),
//!   then from each node in turn looks for a ring of four (`sub_14042C6A0`:
//!   depth first, the neighbours in the order their links came; a ring all
//!   of whose corners a sail already has is passed over) and makes a sail
//!   record of it (`+128`, `+320 = 1`; event 191 to the peers);
//! * when its corners' vehicles are all in the world (`sub_14042CF50` ->
//!   `sub_140433040`): the corners' anchors as a hook's (`sub_1403D4B40`),
//!   the four sides each `gap + 0.25` long (`+304..+316`), and four ropes
//!   (`sub_14042B030`): corner 0 to 1, 1 to 2, 2 to 3, 3 to 0, each a soft
//!   body of resolution 8 (10 nodes) and 20 kg, its first and last nodes
//!   held to the corners, the damping left as made (0.01);
//! * each tick, after the ropes and nets (`sub_14043E880`): while a
//!   corner's hook has its input on (`+4784`) each side's length follows
//!   its gap, `L += 0.02 (gap + 0.25 - L)`, at most 50; the lengths are set;
//!   the wind at the cloth's middle point (`sub_1401D81F0(.., 1)`, times
//!   `1 - shelter`, `sub_1401D7AA0`) is kept (`+348`); the cloth, a grid of
//!   10 x 10 points between the four ropes' nodes, bulges by the push of
//!   the last tick; its area and facing are those of the two triangles of
//!   its corner points (`+360`, `+324`); the corners' bodies' mean
//!   velocity (`+368`); how full it is from its area against its longer
//!   diagonal (`+364`); every node of the four ropes pushed by
//!   `100 m / n * fill * (0.05 w + lift)`; the lift (`+336`) eased towards
//!   `fill * 0.05 area c(a) |w - v| n` (a sail's lift curve of the angle
//!   between the wind it meets and its facing); and each corner's body
//!   pushed by `750 lift` at the corner's cell (`event_set_impulse`, no
//!   waking).
//!
//! The cloth's mesh (`+384`), its normals and the event that draws it are
//! the client's and not made here. The clients have the sail from event 191
//! `create_sail` and its sides' lengths from 192 `sync_sail`
//! ([`super::told`]).

use sw_core::space::{RopeId, Space, Wake};
use sw_proto::ropes::SailRecord;
use sw_proto::Event;

use super::{logic_of, End};
use crate::vehicle::Vehicle;

/// A sail's rope (`sub_14042B030`): resolution 8, 10 nodes, 20 kg.
pub const RES: u32 = 8;
pub const MASS: f64 = 20.0;
/// The cloth's grid: 10 x 10 points.
const GRID: usize = 10;
/// What is added to a corner's gap for its side's length, how fast the
/// length follows the gap and the longest it gets.
pub const SLACK: f32 = 0.25;
pub const FOLLOW: f32 = 0.02;
pub const LONGEST: f32 = 50.0;
/// The share of the wind and of the lift in a node's push, and the push
/// per kilogram of rope.
pub const WIND_SHARE: f32 = 0.050_000_001;
pub const NODE_PUSH: f32 = 100.0;
/// A corner's push: `lift * 3000 * 0.25`.
pub const CORNER_PUSH: f32 = 3000.0;
/// How fast the lift eases towards what the wind gives.
pub const LIFT_EASE: f32 = 0.02;
/// How much of the push the cloth bulges by, per its points' weight.
const BULGE: f32 = 0.1;

/// A hook of the sails' graph (`sub_1404631A0`'s 80-byte entry).
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Node {
    vehicle: u32,
    hook: u32,
    cell: [i32; 3],
    next: Vec<usize>,
}

/// The sail hooks of one spawn and their links.
#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct Graph {
    group: u32,
    nodes: Vec<Node>,
    dirty: bool,
}

/// A corner of a sail: the hook, the cell of its rope node, and once its
/// vehicle is in the world where its rope hangs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Corner {
    pub(super) vehicle: u32,
    pub(super) hook: u32,
    pub(super) cell: [i32; 3],
}

/// A corner of a save's record, whose hook [`hooked`] finds.
pub(super) fn waits(at: sw_proto::ropes::Corner) -> Corner {
    Corner { vehicle: at.vehicle, hook: u32::MAX, cell: at.voxel }
}

/// Notes the hooks a net's or a sail's corners were found at.
pub(super) fn hooked(corners: &mut [Corner; 4], ends: &[End; 4]) {
    for (corner, end) in corners.iter_mut().zip(ends) {
        if let Some((hook, _)) = end.hook() {
            corner.hook = hook;
        }
    }
}

/// A sail (the original's 0x1498-byte record).
#[derive(Debug, Clone, PartialEq)]
struct Sail {
    corners: [Corner; 4],
    /// The corners as the clients were told them, and its colour
    /// (`+5248`).
    told: [sw_proto::ropes::Corner; 4],
    colour: [u8; 4],
    /// Its sides are to be as long as its corners are apart (`+320`).
    fresh: bool,
    /// The corners' anchors once made (`+104` .. `+272`).
    ends: Option<[End; 4]>,
    ropes: [Option<RopeId>; 4],
    /// The sides' lengths (`+304..+316`).
    lengths: [f32; 4],
    /// The lift (`+336`), the wind it met (`+348`), its facing (`+324`),
    /// area (`+360`), fill (`+364`) and the corners' mean velocity (`+368`).
    lift: [f32; 3],
    wind: [f32; 3],
    normal: [f32; 3],
    area: f32,
    fill: f32,
    velocity: [f32; 3],
    /// The cloth's points (`+2800`, by row and column).
    grid: Vec<[f64; 3]>,
}

/// The world's sails.
#[derive(Debug, Default)]
pub(super) struct Sails {
    graphs: Vec<Graph>,
    sails: Vec<Sail>,
}

impl Sails {
    /// A link between two sail hooks of a spawn (`sub_1404631A0`).
    pub(super) fn link(&mut self, group: u32, a: (u32, u32, [i32; 3]), b: (u32, u32, [i32; 3])) {
        link(&mut self.graphs, group, a, b);
    }

    /// The new rings of four of every graph that changed
    /// (`sub_140460E20` with `sub_14042C6A0`): from each node in turn.
    pub(super) fn gather(&mut self) -> Vec<[Corner; 4]> {
        gather(&mut self.graphs, self.sails.iter().map(|s| s.corners))
    }

    /// A sail's record, not made yet, and event 191 `create_sail`
    /// (v1.15.33 `sub_1404B4E10`).
    pub(super) fn record(&mut self, corners: [Corner; 4], told: [sw_proto::ropes::Corner; 4], colour: [u8; 4]) -> Event {
        self.sails.push(Sail {
            corners,
            told,
            colour,
            fresh: true,
            ends: None,
            ropes: [None; 4],
            lengths: [0.0; 4],
            lift: [0.0; 3],
            wind: [0.0; 3],
            normal: [0.0; 3],
            area: 0.0,
            fill: 0.0,
            velocity: [0.0; 3],
            grid: vec![[0.0; 3]; GRID * GRID],
        });
        Event::CreateSail { corners: told, color: colour }
    }

    /// The sails of a save, which wait for their vehicles.
    pub(super) fn restore(&mut self, sails: impl Iterator<Item = SailRecord>) {
        for s in sails {
            self.record(s.corners.map(waits), s.corners, s.color);
            let made = self.sails.last_mut().expect("just recorded");
            (made.lengths, made.fresh) = (s.lengths, s.set_length);
        }
    }

    /// Event 192 `sync_sail` for each made sail with a corner on the
    /// vehicle.
    pub(super) fn sync(&self, vehicle: u32) -> impl Iterator<Item = Event> + '_ {
        let made = self.sails.iter().filter(move |s| s.ends.is_some() && s.corners.iter().any(|c| c.vehicle == vehicle));
        made.map(|s| Event::SyncSail { corners: s.told, lengths: s.lengths })
    }

    /// The records for who joins, the made ones second.
    pub(super) fn records(&self) -> [Vec<SailRecord>; 2] {
        [false, true].map(|made| {
            let of = self.sails.iter().filter(|s| s.ends.is_some() == made);
            of.map(|s| SailRecord { corners: s.told, lengths: s.lengths, color: s.colour, set_length: s.fresh }).collect()
        })
    }

    /// The sails whose corners are all in the world now get their ropes
    /// (`sub_14042CF50` -> `sub_140433040`, `sub_14042B030`). `find` gives
    /// a corner's end by its vehicle and rope node's cell.
    pub(super) fn make(&mut self, space: &mut Space, find: impl Fn(u32, [i32; 3]) -> Option<End>, fresh: Option<u32>) {
        for s in self.sails.iter_mut().filter(|s| s.ends.is_none()) {
            s.fresh |= s.corners.iter().any(|c| Some(c.vehicle) == fresh);
            let kept = (!s.fresh).then_some(s.lengths);
            if let Some((ends, ropes, lengths)) = corner_ropes(space, &s.corners, &find, None, kept) {
                hooked(&mut s.corners, &ends);
                (s.ends, s.ropes, s.lengths, s.fresh) = (Some(ends), ropes, lengths, false);
            }
        }
    }

    /// How many corners of made sails are on a body.
    pub(super) fn corners_on(&self, piece: sw_core::space::BodyId) -> usize {
        self.sails.iter().filter_map(|s| s.ends.as_ref()).flatten().filter(|e| e.piece == piece).count()
    }

    /// A vehicle left: the ropes of the sails with a corner on it go, and
    /// the sails wait for it.
    pub(super) fn remove(&mut self, vehicle: u32, space: &mut Space) {
        for s in self.sails.iter_mut().filter(|s| s.ends.is_some() && s.corners.iter().any(|c| c.vehicle == vehicle)) {
            for r in s.ropes.iter_mut().filter_map(Option::take) {
                space.remove_soft_rope(r);
            }
            s.ends = None;
        }
        forget(&mut self.graphs, vehicle);
    }

    /// The vehicle is gone for good.
    pub(super) fn forget(&mut self, vehicle: u32) {
        self.sails.retain(|s| s.corners.iter().all(|c| c.vehicle != vehicle));
    }

    /// The sails' tick (`sub_14043E880`).
    pub(super) fn tick(&mut self, vehicles: &[Vehicle], space: &mut Space, wind: &dyn Fn([f64; 3]) -> [f32; 3]) {
        // Diagnostics: `SW_SAIL_TRACE=N` appends every sail every N ticks to
        // the file `SW_SAIL_TRACE_TO`.
        static TRACE: std::sync::OnceLock<(u32, Option<std::sync::Mutex<std::fs::File>>)> = std::sync::OnceLock::new();
        static TICKS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let (every, to) = TRACE.get_or_init(|| {
            let every = std::env::var("SW_SAIL_TRACE").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
            let to = std::env::var("SW_SAIL_TRACE_TO").ok().and_then(|p| std::fs::File::create(p).ok()).map(std::sync::Mutex::new);
            (every, to)
        });
        if let (true, Some(to)) = (*every > 0 && TICKS.fetch_add(1, std::sync::atomic::Ordering::Relaxed) % every == 0, to) {
            use std::io::Write;
            let mut out = to.lock().expect("the trace file");
            let _ = writeln!(out, "sails: {} graph(s) {:?}, {} sail(s)", self.graphs.len(), self.graphs.iter().map(|g| g.nodes.len()).collect::<Vec<_>>(), self.sails.len());
            for s in &self.sails {
                let nodes: Vec<usize> = s.ropes.iter().map(|r| r.map_or(0, |r| space.soft_rope_nodes(r).len())).collect();
                let _ = writeln!(
                    out,
                    "sail: corners {:?} ends {} nodes {nodes:?} lengths {:?} area {:.2} fill {:.3} lift {:?} wind {:?}",
                    s.corners.map(|c| (c.vehicle, c.hook)),
                    s.ends.is_some(),
                    s.lengths,
                    s.area,
                    s.fill,
                    s.lift,
                    s.wind
                );
            }
        }
        for s in &mut self.sails {
            let (Some(ends), [Some(r0), Some(r1), Some(r2), Some(r3)]) = (s.ends, s.ropes) else { continue };
            let ropes = [r0, r1, r2, r3];
            let raised = s.corners.iter().any(|c| logic_of(vehicles, c.vehicle).and_then(|l| l.hooks().get(c.hook as usize)).is_some_and(|h| h.sail_input));
            // Each side's anchors in the world now.
            let anchor = |k: usize| space.world_point(ends[k].piece, ends[k].local);
            let Some(points) = (0..4).map(anchor).collect::<Option<Vec<_>>>() else { continue };
            if raised {
                for k in 0..4 {
                    let gap = super::distance(points[k], points[(k + 1) % 4]) as f32;
                    s.lengths[k] = ((((gap + SLACK) - s.lengths[k]) * FOLLOW) + s.lengths[k]).min(LONGEST);
                }
            }
            for k in 0..4 {
                space.set_soft_rope_length(ropes[k], f64::from(s.lengths[k]));
            }
            let nodes: Vec<Vec<[f64; 3]>> = ropes.iter().map(|r| space.soft_rope_nodes(*r)).collect();
            if nodes.iter().any(|n| n.len() != GRID) {
                continue;
            }
            // The wind at the cloth's middle point of the last tick.
            let middle = s.grid[5 * GRID + 5];
            let w = wind(middle).map(|c| c * (1.0 - sw_core::space::SHELTER));
            s.wind = w;
            // What the nodes and the cloth are pushed by: the fill and the
            // lift of the last tick.
            let push = [0, 1, 2].map(|i| ((w[i] * WIND_SHARE) + s.lift[i]) * s.fill);
            // The cloth: row i between rope 0's node i and rope 2's node
            // 9 - i, column j between rope 3's node 9 - j and rope 1's node
            // j, weighed by how far the point is from either pair of sides,
            // bulged by the push.
            for i in 0..GRID {
                let a = (i.min(GRID - 1 - i)) as f32;
                let a2 = a.powf(2.0);
                let ti = i as f32 / 9.0;
                for j in 0..GRID {
                    let tj = j as f32 / 9.0;
                    let p = nodes[0][i];
                    let q = nodes[2][GRID - 1 - i];
                    let row = [0, 1, 2].map(|k| p[k] + f64::from(tj) * (q[k] - p[k]));
                    let u = nodes[3][GRID - 1 - j];
                    let v = nodes[1][j];
                    let column = [0, 1, 2].map(|k| (v[k] - u[k]) * f64::from(ti) + u[k]);
                    let b = (j.min(GRID - 1 - j)) as f32;
                    let sum = b.powf(2.0) + a2;
                    let weight = if sum <= 0.0 { 0.0 } else { ((a2 - 0.0) / (sum - 0.0)).max(0.0).min(1.0) };
                    let bulge = ((b * a) / 5.0).powf(0.300_000_01);
                    s.grid[i * GRID + j] = [0, 1, 2].map(|k| f64::from(weight) * (row[k] - column[k]) + column[k] + f64::from((bulge * push[k]) * BULGE));
                }
            }
            // Its area and facing: the triangles (0,0)-(9,0)-(0,9) and
            // (9,9)-(0,9)-(9,0).
            let g = |i: usize, j: usize| s.grid[i * GRID + j];
            let (p00, p90, p09, p99) = (g(0, 0), g(9, 0), g(0, 9), g(9, 9));
            let triangle = |o: [f64; 3], a: [f64; 3], b: [f64; 3]| -> (f32, [f32; 3]) {
                let a = [0, 1, 2].map(|k| (a[k] - o[k]) as f32);
                let b = [0, 1, 2].map(|k| (b[k] - o[k]) as f32);
                let c = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
                let l = ((c[1] * c[1] + c[0] * c[0]) + c[2] * c[2]).sqrt();
                let n = if l <= 0.0 { [1.0, 0.0, 0.0] } else { c.map(|x| x / l) };
                (l * 0.5, n)
            };
            let (s1, n1) = triangle(p00, p90, p09);
            let (s2, n2) = triangle(p99, p09, p90);
            s.area = s2 + s1;
            let n = [0, 1, 2].map(|k| n1[k] * s1 + n2[k] * s2);
            s.normal = normalized(n);
            // The corners' bodies' mean velocity.
            let mut velocity = [0.0f32; 3];
            for e in &ends {
                let v = space.frame(e.piece).map_or([0.0; 3], |f| f.velocity.map(|c| c as f32));
                for k in 0..3 {
                    velocity[k] += v[k] * 0.25;
                }
            }
            s.velocity = velocity;
            // How full: its area against its longer diagonal (corner 0 to
            // 2, 1 to 3).
            let d = (super::distance(points[2], points[0]) as f32).max(super::distance(points[1], points[3]) as f32);
            s.fill = ((s.area - d * 0.25) / ((d * 0.5) - (d * 0.25))).max(0.0).min(1.0);
            // Every node of the four ropes.
            for r in ropes.into_iter().filter(|_| !sw_core::space::backend::off(sw_core::space::backend::OFF_SAIL_NODES)) {
                let count = GRID as f32;
                let f = push.map(|c| f64::from(((c * NODE_PUSH) * MASS as f32) / count));
                for k in 0..GRID {
                    space.soft_rope_force(r, k as u32, f);
                }
            }
            // The lift: the wind it meets, against its facing turned to it.
            let rel = [0, 1, 2].map(|k| s.wind[k] - s.velocity[k]);
            let speed = ((rel[0] * rel[0] + rel[1] * rel[1]) + rel[2] * rel[2]).sqrt();
            let mut facing = s.normal;
            if (rel[0] * facing[0] + rel[1] * facing[1]) + rel[2] * facing[2] < 0.0 {
                facing = facing.map(|c| -c);
            }
            let cos = (((rel[1] / speed) * facing[1]) + (facing[0] * (rel[0] / speed)) + ((rel[2] / speed) * facing[2])).max(-1.0).min(1.0);
            let angle = cos.acos();
            let half = std::f32::consts::FRAC_PI_2;
            let twice = (half - angle) + (half - angle);
            let e = ((-((half - angle) + 0.259_999_99) * ((half - angle) + 0.259_999_99)) * 3.0).exp();
            let c2 = twice.cos();
            let lift = (c2 * (e * twice.sin())) + (((1.0 - c2) * 0.1) * (1.0 - c2));
            for k in 0..3 {
                let want = (s.area * (lift * (speed * facing[k]))) * WIND_SHARE;
                s.lift[k] = (((s.fill * want) - s.lift[k]) * LIFT_EASE) + s.lift[k];
            }
            // Each corner's body, at the corner's cell.
            let corner = s.lift.map(|c| (c * CORNER_PUSH) * 0.25);
            if corner.iter().any(|c| *c != 0.0) && !sw_core::space::backend::off(sw_core::space::backend::OFF_SAIL_CORNERS) {
                for e in &ends {
                    if let Some(at) = space.world_point(e.piece, e.cell) {
                        space.push(e.piece, corner.map(f64::from), at, Wake::Never);
                    }
                }
            }
        }
    }

    /// Of each sail: its corners' hooks, area, fill and lift. For prints.
    #[cfg(test)]
    pub(super) fn of(&self) -> Vec<([u32; 4], f32, f32, [f32; 3])> {
        self.sails.iter().map(|s| (s.corners.map(|c| c.hook), s.area, s.fill, s.lift)).collect()
    }
}

fn normalized(v: [f32; 3]) -> [f32; 3] {
    let l = ((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]).sqrt();
    if l > 0.0 {
        v.map(|c| c / l)
    } else {
        v
    }
}

/// A link of two hooks into the graphs of their spawn (`sub_1404631A0`:
/// a hook is a node the first time a link names it - the last node of
/// that hook is taken -, each link an edge both ways). Nets and sails each
/// have graphs of their own.
pub(super) fn link(graphs: &mut Vec<Graph>, group: u32, a: (u32, u32, [i32; 3]), b: (u32, u32, [i32; 3])) {
    let at = match graphs.iter().position(|g| g.group == group) {
        Some(at) => at,
        None => {
            graphs.push(Graph { group, ..Graph::default() });
            graphs.len() - 1
        }
    };
    let g = &mut graphs[at];
    let mut index = |(vehicle, hook, cell): (u32, u32, [i32; 3])| -> usize {
        match g.nodes.iter().rposition(|n| n.vehicle == vehicle && n.hook == hook) {
            Some(i) => i,
            None => {
                g.nodes.push(Node { vehicle, hook, cell, next: Vec::new() });
                g.nodes.len() - 1
            }
        }
    };
    let i = index(a);
    let j = index(b);
    g.nodes[i].next.push(j);
    g.nodes[j].next.push(i);
    g.dirty = true;
}

/// The new rings of four of the graphs that changed, from each node in
/// turn (`sub_140460E20`: `sub_14042C350` for nets, `sub_14042C6A0` for
/// sails - the same search, each over its own records); each one found is
/// taken at once, so that the next start passes over it.
pub(super) fn rings(graphs: &mut [Graph], taken: &mut Vec<[Corner; 4]>) -> Vec<[Corner; 4]> {
    let mut out = Vec::new();
    for g in graphs.iter_mut().filter(|g| g.dirty) {
        g.dirty = false;
        for start in 0..g.nodes.len() {
            let mut path = Vec::with_capacity(4);
            if ring(g, start, &mut path, taken) {
                let corners = [0, 1, 2, 3].map(|k| {
                    let n = &g.nodes[path[k]];
                    Corner { vehicle: n.vehicle, hook: n.hook, cell: n.cell }
                });
                taken.push(corners);
                out.push(corners);
            }
        }
    }
    out
}

/// The new rings of the graphs, those of the records `have` passed over.
pub(super) fn gather(graphs: &mut [Graph], have: impl Iterator<Item = [Corner; 4]>) -> Vec<[Corner; 4]> {
    if graphs.iter().all(|g| !g.dirty) {
        return Vec::new();
    }
    let mut taken: Vec<[Corner; 4]> = have.collect();
    rings(graphs, &mut taken)
}

/// The graphs with a node on a vehicle that left are forgotten.
pub(super) fn forget(graphs: &mut Vec<Graph>, vehicle: u32) {
    for g in graphs.iter_mut() {
        if g.nodes.iter().any(|n| n.vehicle == vehicle) {
            g.nodes.clear();
        }
    }
    graphs.retain(|g| !g.nodes.is_empty());
}

/// What a record's corners hang four ropes from.
pub(super) type CornerRopes = ([End; 4], [Option<RopeId>; 4], [f32; 4]);

/// The four ropes of a record whose corners are all in the world
/// (`sub_140433040` / `sub_140432970`): the corners' anchors as a hook's
/// (`sub_1403D4B40`), each side `gap + 0.25` long (`+304..+316`, the record
/// being fresh), corner `k` to `k + 1` (`sub_14042B030` / `sub_140429D90`:
/// a soft body of resolution 8 and 20 kg each, its first and last nodes
/// held to the corners); a net's ropes are given the damping `damping`
/// (`sub_1400F7E90`), a sail's keep what they are made with. A record that
/// was made before has its sides `kept`.
pub(super) fn corner_ropes(space: &mut Space, corners: &[Corner; 4], find: &impl Fn(u32, [i32; 3]) -> Option<End>, damping: Option<f64>, kept: Option<[f32; 4]>) -> Option<CornerRopes> {
    let ends: Vec<End> = corners.iter().filter_map(|c| find(c.vehicle, c.cell)).collect();
    let ends = <[End; 4]>::try_from(ends).ok()?;
    let points: Vec<[f64; 3]> = ends.iter().filter_map(|e| space.world_point(e.piece, e.local)).collect();
    let points = <[[f64; 3]; 4]>::try_from(points).ok()?;
    let lengths = kept.unwrap_or_else(|| std::array::from_fn(|k| (super::distance(points[k], points[(k + 1) % 4]) as f32) + SLACK));
    let mut ropes = [None; 4];
    for k in 0..4 {
        let (a, b) = (ends[k], ends[(k + 1) % 4]);
        ropes[k] = space.add_soft_rope([a.piece, b.piece], [a.local, b.local], [points[k], points[(k + 1) % 4]], RES, MASS, f64::from(lengths[k]));
        if let (Some(r), Some(d)) = (ropes[k], damping) {
            space.set_soft_rope_damping(r, d);
        }
    }
    Some((ends, ropes, lengths))
}

/// A ring of four from `at` (`sub_14042C6A0`, `sub_14042C350`): depth
/// first; at four, the last must reach the first, and a ring every corner
/// of which a record already has is passed over.
fn ring(g: &Graph, at: usize, path: &mut Vec<usize>, taken: &[[Corner; 4]]) -> bool {
    path.push(at);
    let last = *path.last().expect("pushed");
    if path.len() < 4 {
        for &next in &g.nodes[last].next {
            if !path.contains(&next) && ring(g, next, path, taken) {
                return true;
            }
        }
        path.pop();
        return false;
    }
    if !g.nodes[last].next.contains(&path[0]) {
        path.pop();
        return false;
    }
    // The cell of a rope node is one hook's: a save's record has no more.
    let same = |c: &Corner, n: &Node| c.vehicle == n.vehicle && c.cell == n.cell;
    let is_taken = taken.iter().any(|t| t.iter().all(|c| path.iter().any(|&p| same(c, &g.nodes[p]))));
    if is_taken {
        path.pop();
        return false;
    }
    true
}
