//! How a fish swims and a crab walks: the tick of each on every peer, the
//! host's included, before the world's step (`sub_140478ED0` for fish,
//! `sub_14047A630` for crabs and lobsters, `sub_14047B610` the water on
//! both). Addresses are those of v1.15.33.
//!
//! A fish pushes itself along by what its velocity changed in the last
//! tick - the water's push and its own strokes keep that going - and one
//! whose velocity did not change at all lies on the dry. The words the
//! host tells the players for it are left in [`Word`]s.

use super::{crt_rand, walks, Fish, SPECIES};
use crate::animal::{Push, Water};

type V3 = [f32; 3];

pub const SWIMS: u32 = 0;
pub const FLEES: u32 = 1;
pub const DRY: u32 = 2;
pub const CAUGHT: u32 = 3;

/// What of a fish is not told to who joins.
#[derive(Debug, Clone, PartialEq)]
pub struct Swim {
    /// +180 `flee_heading`: where it flees to; where a crab goes.
    pub flee: V3,
    /// +488 to +512: the float it hangs on by its hook, and where the
    /// angler is.
    pub hook: Option<Hook>,
    /// +528: ticks it has hung on the hook.
    pub hung: i32,
    /// +520: ticks before it looks at a lure again.
    pub lure_wait: i32,
    /// +524: how rested it is, 180 at most.
    pub rested: i32,
    /// +544: its velocity in the last tick.
    pub velocity: V3,
    /// +608.
    pub pace: f32,
    /// +664: ticks before it is heard again.
    pub quiet: i32,
    /// +668: how deep it is in the water, 0 to 1 (what `sub_14047B610`
    /// gives back).
    pub wet: f32,
    /// +672: ticks out of the water.
    pub aired: i32,
}

/// A hooked fish's line.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hook {
    pub character: u32,
    pub float: u32,
    pub hook: u32,
    /// Where the angler is (+496).
    pub at: [f64; 3],
}

impl Swim {
    /// `sub_1404EFC30`, then the state as its body is made
    /// (`sub_14047B390`).
    pub(super) fn new(state: u32) -> Swim {
        Swim { flee: [0.0, 0.0, 1.0], hook: None, hung: 0, lure_wait: 0, rested: 180, velocity: [0.0; 3], pace: pace_of(state), quiet: 0, wet: 1.0, aired: 0 }
    }
}

/// `sub_14047B390`.
fn pace_of(state: u32) -> f32 {
    match state {
        SWIMS => 1.0,
        CAUGHT => 0.0,
        _ => 2.0,
    }
}

/// Something that scares the fish near it for a tick (`sub_1404ED550`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Scare {
    pub at: [f64; 3],
    pub radius: f32,
    /// Of a character, the square of how far it went in the tick: that
    /// takes the radius' place.
    pub quick: Option<f32>,
}

impl Scare {
    fn reaches(&self, at: [f64; 3], most: f32) -> bool {
        let d = [self.at[0] - at[0], self.at[1] - at[1], self.at[2] - at[2]];
        let far = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        let square = match self.quick {
            Some(quick) => (quick.min(most) * (1.0 / most)) * 800.0 + 100.0,
            None => self.radius * self.radius,
        };
        f64::from(square) > far
    }
}

/// A lure in the water (`+1784` of the manager, request 109): kept 90
/// ticks after it was last told of.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lure {
    pub at: [f64; 3],
    /// A fish took it.
    pub taken: bool,
    pub character: u32,
    pub float: u32,
    pub hook: u32,
    pub ticks: i32,
}

/// What the host tells of a fish.
#[derive(Debug, Clone, PartialEq)]
pub enum Word {
    /// Event 106 to every peer.
    Behaves,
    /// Event 179 `hook_fish` to every peer: the lure, whether it took it
    /// (0) or only bit (2), and its matrix as seen from the lure.
    Hooks { lure: Lure, kind: u32, from: [f32; 16] },
}

/// What its tick puts on its body.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Strokes {
    pub pushes: Vec<Push>,
    /// Linear and angular.
    pub damping: [f32; 2],
}

/// `rand()` as a part of 1.
fn part() -> f32 {
    (crt_rand() & 0x7FFF) as f32 / 32767.0
}

/// `sub_1400D8F20`.
fn unit(v: V3) -> V3 {
    let l = ((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]).sqrt();
    if l <= 0.0 { [1.0, 0.0, 0.0] } else { [v[0] / l, v[1] / l, v[2] / l] }
}

/// The unit vector `a` turned towards `b` by a part of the angle between
/// them (`sub_1400D9500`).
fn towards(a: V3, b: V3, part: f32) -> V3 {
    let dot = ((b[0] * a[0] + b[1] * a[1]) + b[2] * a[2]).clamp(-1.0, 1.0);
    let angle = dot.acos() * part;
    let mut off = [0, 1, 2].map(|k| b[k] - a[k] * dot);
    if (off[1] * off[1] + off[0] * off[0]) + off[2] * off[2] > 0.0 {
        off = unit(off);
    }
    let (s, c) = (angle.sin(), angle.cos());
    [0, 1, 2].map(|k| c * a[k] + s * off[k])
}

/// Turned about y.
fn about_y(v: V3, angle: f32) -> V3 {
    let (c, s) = (angle.cos(), angle.sin());
    [v[0] * c + v[2] * s, v[1], v[2] * c - v[0] * s]
}

/// The angle that turns `a` onto `b` in a plane, by the better of its two
/// signs (`sub_1400D8B70`).
fn angle_onto(a: [f32; 2], b: [f32; 2]) -> f32 {
    let angle = (a[1] * b[1] + a[0] * b[0]).clamp(-1.0, 1.0).acos();
    let off = |t: f32| (b[0] - (a[0] * t.cos() - a[1] * t.sin())).abs() + (b[1] - (a[0] * t.sin() + a[1] * t.cos())).abs();
    if off(-angle) <= off(angle) { -angle } else { angle }
}

impl Fish {
    fn row(&self, k: usize) -> [f64; 3] {
        [self.transform[4 * k], self.transform[4 * k + 1], self.transform[4 * k + 2]]
    }

    /// Its body: a fish a capsule (radius, length), a crab a box (its half
    /// sizes) (`sub_140478660`). Both weigh 10.
    pub fn body(&self) -> Result<(f32, f32), V3> {
        let s = &SPECIES[self.kind as usize % SPECIES.len()];
        if walks(self.kind) {
            return Err(s.size.map(|v| ((s.f44 * v) * self.scale) * 0.5));
        }
        let length = (s.size[1] * s.f44) * self.scale;
        Ok(((length * 0.25).max(0.2), length))
    }

    /// `sub_14047B390`, which starts nothing anew for the state it has.
    fn becomes(&mut self, state: u32) {
        if self.state != state {
            if state == FLEES {
                self.timers[0] = 300;
            }
            self.swim.pace = pace_of(state);
            self.state_ticks = 0;
        }
        self.state = state;
    }

    /// It tears itself off the hook (event 179, kind 3).
    pub fn breaks_free(&mut self) {
        self.swim.hook = None;
        self.timers[0] = 300;
        self.swim.pace = pace_of(FLEES);
        self.state_ticks = 0;
        self.state = FLEES;
    }

    /// `sub_14047B610`: how deep it is in the water.
    fn soak(&mut self, water: Water, out: &mut Strokes) -> f32 {
        let s = &SPECIES[self.kind as usize % SPECIES.len()];
        let crab = walks(self.kind);
        let (mut up, mut drag, mut lever) = if crab { (0.9f32, 0.3f32, 0.1f64) } else { (0.5, 0.6, 0.1) };
        if self.state == CAUGHT {
            (up, drag, lever) = (0.0, 0.8, -0.1);
        }
        lever = f64::from(lever as f32);
        let v = self.swim.velocity;
        let size = (s.f44 * s.size[1]) * self.scale;
        let y = self.transform[13];
        let height = f64::from(water.height);
        let sunk = |over: f32| (-(over - size) / (size + size)).clamp(0.0, 1.0);
        let raised = sunk((f64::from(up) + y - height) as f32);
        let over = (y - height) as f32;
        let sub = sunk(over);
        if over > -5.0 {
            drag = 0.45;
        }
        let fade = ((1.0 - (height - y) / 10.0) as f32).clamp(0.0, 1.0) * raised;
        let mut d = [0, 1, 2].map(|k| water.flow[k] * fade - v[k]);
        let rise = d[1];
        d = d.map(|v| v * sub + v * sub);
        if (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2] > 0.00001 {
            let row = self.row(2);
            let lift = (raised * 3.0) * drag;
            out.pushes.push(Push { force: [d[0] * 60.0, (lift + d[1]) * 60.0, d[2] * 60.0], at: row.map(|r| (lever * r) as f32) });
        }
        if !crab && raised > 0.0 && rise > 2.0 && self.swim.aired > 30 {
            // A splash on the clients.
            crt_rand();
        }
        out.damping = [sub * 0.5 + 0.05, 0.8];
        self.swim.aired = if raised <= 0.0 { self.swim.aired + 1 } else { 0 };
        sub
    }

    /// Its tick. `velocity` is its body's, `below` whether the way half a
    /// metre down meets anything.
    pub fn tick(&mut self, velocity: V3, water: Water, scares: &[Scare], lures: &mut [Lure], below: &mut dyn FnMut([f64; 3], [f64; 3]) -> bool, words: &mut Vec<Word>) -> Strokes {
        let mut out = Strokes::default();
        if walks(self.kind) {
            self.swim.velocity = velocity;
            self.walk(water, scares, &mut out);
            return out;
        }
        let before = std::mem::replace(&mut self.swim.velocity, velocity);
        let d = [0, 1, 2].map(|k| velocity[k] - before[k]);
        let moved = ((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2]).sqrt();
        if moved > (if self.state == DRY { 1.0 } else { 2.0 }) && self.swim.quiet == 0 {
            // A sound on the clients.
            crt_rand();
            crt_rand();
            self.swim.quiet = 30;
        }
        self.swim.quiet -= i32::from(self.swim.quiet != 0);
        self.swim.lure_wait -= i32::from(self.swim.lure_wait > 0);
        let wet = self.soak(water, &mut out);
        self.swim.wet = wet;
        let at = self.position();
        let hooked = self.swim.hook;
        if self.state != CAUGHT {
            if wet > 0.0 {
                if let Some(hook) = hooked {
                    self.swim.hung = self.swim.hung.wrapping_add(1);
                    if self.timers[0] <= 0 {
                        self.fight(at, hook.at);
                        words.push(Word::Behaves);
                    }
                } else if let Some(scare) = scares.iter().find(|s| s.reaches(at, 64.0)) {
                    self.shy(at, scare);
                }
            }
            if self.state <= FLEES && wet == 0.0 && hooked.is_none() {
                self.becomes(DRY);
            } else if wet > 0.0 && self.state == DRY {
                self.becomes(SWIMS);
            }
        }
        if wet > 0.0 {
            self.timers[2] = 2000;
        }
        self.timers[0] -= i32::from(self.timers[0] > 0);
        if self.state == FLEES && self.timers[0] == 0 && hooked.is_none() {
            self.becomes(SWIMS);
        }
        if self.state >= DRY {
            if self.state == DRY {
                self.gasp(at, below, &mut out);
            }
            self.state_ticks = self.state_ticks.wrapping_add(1);
            return out;
        }
        let ahead = self.row(1).map(|v| v as f32);
        if self.state == FLEES {
            self.heading = towards(self.heading, self.swim.flee, 0.025);
            if hooked.is_some() {
                self.swim.pace = 3.0;
            }
        } else {
            match (hooked.is_none() && self.swim.lure_wait <= 0).then(|| self.lured(at, ahead, lures, words)).flatten() {
                Some(way) => self.heading = towards(self.heading, way, 0.01),
                None => self.heading[1] = 0.0,
            }
            if hooked.is_some() {
                self.swim.pace = 0.5;
            }
        }
        let s = &SPECIES[self.kind as usize % SPECIES.len()];
        let pace = self.swim.pace;
        let (way, off) = self.steers(ahead);
        let push = (1.0 - off / std::f32::consts::PI) * ((((wet * 250.0) * s.size[1]) * s.f44 * pace) * pace);
        out.pushes.push(Push { force: way.map(|v| v * push), at: ahead.map(|v| (self.scale * (s.f44 * (s.size[1] * v))) / (pace * 5.0)) });
        self.state_ticks = self.state_ticks.wrapping_add(1);
        out
    }

    /// Its heading turned by what the round robin's probes made of what is
    /// ahead: the way it goes, and how far off that its body points.
    fn steers(&mut self, ahead: V3) -> (V3, f32) {
        self.heading = about_y(self.heading, self.steer[1] + self.steer[0]);
        let h = self.heading;
        let off = ((ahead[1] * h[1] + h[0] * ahead[0]) + ahead[2] * h[2]).clamp(-1.0, 1.0).acos();
        let way = if (h[0] * h[0] + h[1] * h[1]) + h[2] * h[2] > 0.0 { unit(h) } else { h };
        self.steer = [self.steer[0] * 0.99, self.steer[1] * 0.98];
        (way, off)
    }

    /// On the hook with its last turn over: one that flees may tire, one
    /// that swims makes off again, away from the angler.
    fn fight(&mut self, at: [f64; 3], from: [f64; 3]) {
        if self.state != SWIMS && crt_rand() % 2 != 0 {
            self.becomes(SWIMS);
            let rested = self.swim.rested;
            // The original divides by nought here for a fish that never
            // fled on the hook.
            let mut ticks = ((crt_rand() & 0x7FFF) as i32 % (180 - rested).max(1)).max(60);
            if rested + ticks < 0 {
                ticks -= 2 * rested;
            }
            self.timers[0] = ticks;
            self.swim.rested = (rested + ticks).min(180);
            return;
        }
        self.becomes(FLEES);
        let ticks = (crt_rand() % 60 + 60) as i32;
        self.timers[0] = ticks;
        self.swim.rested -= ticks;
        let away = [0, 1, 2].map(|k| (at[k] - from[k]) as f32);
        let far = ((away[1] * away[1] + away[0] * away[0]) + away[2] * away[2]).sqrt();
        let most = ((far - 5.0) / 25.0).clamp(0.0, 1.0) * 0.628_318_6 + 0.314_159_27;
        let mut way = about_y(unit(away), part() * (most + most) - most);
        way[1] = -1.0;
        self.swim.flee = unit(way);
    }

    /// Away from what scared it, on the level.
    fn shy(&mut self, at: [f64; 3], scare: &Scare) {
        self.swim.flee = unit([(at[0] - scare.at[0]) as f32, 0.0, (at[2] - scare.at[2]) as f32]);
        self.becomes(FLEES);
    }

    /// On the dry: it throws itself about every three seconds, and dies.
    fn gasp(&mut self, at: [f64; 3], below: &mut dyn FnMut([f64; 3], [f64; 3]) -> bool, out: &mut Strokes) {
        self.timers[1] -= 1;
        if self.timers[1] <= 0 {
            if below(at, [at[0], at[1] - 0.5, at[2]]) {
                let lever = part() * 0.2 - 0.1;
                let z = part() * 100.0 - 50.0;
                let y = part() * 200.0 + 200.0;
                let x = part() * 100.0 - 50.0;
                out.pushes.push(Push { force: [x * 10.0, y * 10.0, z * 10.0], at: self.row(1).map(|v| (f64::from(lever) * v) as f32) });
            }
            self.timers[1] = 180;
        }
        self.timers[2] -= 1;
        if self.timers[2] <= 0 {
            self.becomes(CAUGHT);
        }
    }

    /// The way to the first lure it goes for: within 10 m, or ahead of it
    /// within 25. Within one metre of any before that it bites.
    fn lured(&mut self, at: [f64; 3], ahead: V3, lures: &mut [Lure], words: &mut Vec<Word>) -> Option<V3> {
        for lure in lures {
            let d = [0, 1, 2].map(|k| (lure.at[k] - at[k]) as f32);
            let far = (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2];
            if far < 1.0 {
                let mut m = self.transform;
                for k in 0..3 {
                    m[12 + k] -= lure.at[k];
                }
                let from = m.map(|v| v as f32);
                if crt_rand() % 3 != 0 {
                    self.swim.lure_wait = 180;
                    words.push(Word::Hooks { lure: *lure, kind: 2, from });
                } else {
                    lure.taken = true;
                    words.push(Word::Behaves);
                    words.push(Word::Hooks { lure: *lure, kind: 0, from });
                }
            }
            if far < 100.0 || far < 625.0 && (d[1] * ahead[1] + ahead[0] * d[0]) + ahead[2] * d[2] > 0.0 {
                return Some(if far > 0.0 { unit(d) } else { d });
            }
        }
        None
    }

    /// `sub_14047A630`: a crab's tick.
    fn walk(&mut self, water: Water, scares: &[Scare], out: &mut Strokes) {
        let wet = self.soak(water, out);
        self.swim.wet = wet;
        let at = self.position();
        if self.state != CAUGHT {
            if let Some(scare) = scares.iter().find(|s| s.reaches(at, 4.0)) {
                self.shy(at, scare);
            }
        }
        if wet > 0.0 {
            self.timers[2] = 200_000;
        }
        if self.state == FLEES {
            self.timers[0] -= i32::from(self.timers[0] > 0);
            if self.timers[0] == 0 {
                self.becomes(SWIMS);
                self.swim.flee = self.heading;
            }
        }
        if self.state > FLEES {
            return;
        }
        let ahead = self.row(1).map(|v| v as f32);
        let (flee, h) = (self.swim.flee, self.heading);
        self.heading = about_y([h[0], 0.0, h[2]], angle_onto([flee[0], flee[2]], [h[0], h[2]]) * 0.025);
        let (way, off) = self.steers(ahead);
        // On land it needs its legs under it.
        let legs = if wet >= 0.25 { 1.0 } else { (self.transform[9] as f32).max(0.0) };
        let s = &SPECIES[self.kind as usize % SPECIES.len()];
        let pace = self.swim.pace;
        let push = ((1.0 - off / std::f32::consts::PI) * (((wet + 0.12).min(1.0) * 105.0) * pace)) * legs;
        out.pushes.push(Push { force: way.map(|v| v * push), at: ahead.map(|v| (self.scale * (s.f44 * (s.size[1] * v))) / pace) });
        self.timers[2] -= 1;
        if self.timers[2] <= 0 {
            self.becomes(CAUGHT);
        }
    }
}

#[cfg(all(test, feature = "bullet"))]
mod tests {
    use super::*;
    use crate::fish::Wildlife;
    use crate::space::{with_backend, Backend, BodyId, Space};

    struct Tank {
        space: Space,
        body: BodyId,
        fish: Fish,
        lures: Vec<Lure>,
        scares: Vec<Scare>,
        words: Vec<Word>,
    }

    impl Tank {
        fn new(kind: u32, at: [f64; 3], heading: V3) -> Tank {
            let mut wildlife = Wildlife::new();
            wildlife.add(kind, SWIMS, at, heading, 1.0);
            let fish = wildlife.fish.remove(0);
            let mut space = Space::new();
            let body = space.add_fish(fish.body(), &fish.transform);
            Tank { space, body, fish, lures: Vec::new(), scares: Vec::new(), words: Vec::new() }
        }

        fn step(&mut self) {
            let b = self.space.npc_body(self.body).unwrap();
            self.fish.transform = b.matrix();
            let water = Water { height: 0.0, flow: [0.0; 3] };
            let strokes = self.fish.tick(b.velocity.map(|v| v as f32), water, &self.scares, &mut self.lures, &mut |_, _| false, &mut self.words);
            for p in strokes.pushes {
                self.space.npc_push_at(self.body, p.force, p.at);
            }
            self.space.npc_damping(self.body, strokes.damping[0], strokes.damping[1]);
            self.space.step();
        }
    }

    /// A halibut the original server spawned (event 104) and where it told
    /// it was (event 131, by tick) as it swam straight on: its pace, and
    /// how it settles five metres down.
    #[test]
    fn a_halibut_swims_as_fast_as_the_originals() {
        const TOLD: [(i32, [f64; 3]); 7] = [
            (604, [-108.071, -7.891, -6.002]),
            (1113, [-96.808, -7.306, -6.320]),
            (1549, [-87.090, -6.855, -6.697]),
            (1929, [-78.622, -6.545, -7.042]),
            (2270, [-71.083, -6.199, -7.267]),
            (2584, [-64.182, -5.764, -7.365]),
            (2885, [-57.452, -5.303, -7.645]),
        ];
        with_backend(Backend::Bullet, || {
            let mut tank = Tank::new(31, [-113.034, -8.199, -5.831], [0.999, 0.0, -0.041]);
            // It had swum for some ticks when it was first told of.
            let mut ran = 0;
            while tank.fish.position()[0] < TOLD[0].1[0] {
                tank.step();
                ran += 1;
                assert!(ran < 1000, "{:?} {:?}", tank.fish.position(), tank.fish.swim);
            }
            println!("first told after {ran} ticks at {:.3?}", tank.fish.position());
            for pair in TOLD.windows(2) {
                let from = tank.fish.position();
                for _ in pair[0].0..pair[1].0 {
                    tank.step();
                }
                let at = tank.fish.position();
                let (went, theirs) = (at[0] - from[0], pair[1].1[0] - pair[0].1[0]);
                println!("{} went {went:.3}, the original's {theirs:.3}; {at:.3?}", pair[1].0);
                assert!((went - theirs).abs() < 0.05 * theirs, "{went} {theirs}");
                assert!((at[1] - pair[1].1[1]).abs() < 0.8, "{at:?}");
            }
        });
    }

    /// Near a lure it bites or takes it, and a character near it makes it
    /// flee.
    #[test]
    fn a_fish_goes_for_a_lure_and_flees_from_people() {
        with_backend(Backend::Bullet, || {
            let mut tank = Tank::new(27, [0.0, -5.0, 0.0], [0.0, 0.0, 1.0]);
            tank.lures.push(Lure { at: [1.0, -5.0, 12.0], taken: false, character: 7, float: 8, hook: 9, ticks: 90 });
            let hooked = |t: &Tank| t.words.iter().any(|w| matches!(w, Word::Hooks { .. }));
            for _ in 0..3000 {
                tank.step();
                if hooked(&tank) {
                    break;
                }
            }
            assert!(hooked(&tank), "{:?} {:?}", tank.fish.position(), tank.fish);
            tank.lures.clear();
            let at = tank.fish.position();
            tank.scares.push(Scare { at: [at[0], at[1], at[2] + 4.0], radius: 5.0, quick: Some(0.0) });
            tank.step();
            assert_eq!((tank.fish.state, tank.fish.timers[0]), (FLEES, 299));
            assert!(tank.fish.swim.flee[2] < -0.9);
        });
    }

    /// Out of the water it lies still, and dies after 2000 ticks.
    #[test]
    fn a_fish_on_the_dry_dies() {
        let mut wildlife = Wildlife::new();
        wildlife.add(27, SWIMS, [0.0, 5.0, 0.0], [0.0, 0.0, 1.0], 1.0);
        let mut fish = wildlife.fish.remove(0);
        let water = Water { height: 0.0, flow: [0.0; 3] };
        let mut thrown = 0;
        for tick in 0..2000 {
            let strokes = fish.tick([0.0; 3], water, &[], &mut [], &mut |_, _| true, &mut Vec::new());
            thrown += strokes.pushes.len();
            assert_eq!(fish.state, if tick < 1999 { DRY } else { CAUGHT }, "{tick}");
        }
        assert_eq!(thrown, 11);
    }
}
