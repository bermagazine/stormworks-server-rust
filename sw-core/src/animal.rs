//! The animals of the sea (object type 59, `mm_animal`): the shark, the
//! megalodon (a shark of scale over 10) and the whale - how the water
//! bears them, how they swim and what they are up to. Addresses are those
//! of v1.15.33.
//!
//! An animal is one capsule along its own Y, which is the way it swims;
//! its X is its up (`sub_14044B5A0`'s end). Its tick (`sub_14044CC30`)
//! pushes the body where the state it is in tells it to go, away from what
//! its feelers touch; the scene's tick then decides where that is
//! (`sub_14062B970` for sharks, `sub_14062B550` for whales) and tells the
//! players with event 108 `set_shark_state`. Every client swims its own
//! copy by the same rules, so the direction and the place are all it is
//! told between two synchronisations.
//!
//! The kraken (kind 4, `sub_140451980`, `sub_1406296D0`) is a trunk, a head
//! and eight arms on joints ([`kraken`]). It swims head first, rowing with
//! its arms, and at a hull turns about: there its trunk leads.

use std::collections::VecDeque;

pub mod kraken;

use kraken::Stir;

/// `rand()` of the original: 15 bits.
pub type Rand<'a> = &'a mut dyn FnMut() -> i32;

/// `H1+520`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Shark,
    Whale,
    Kraken,
}

impl Kind {
    /// `animal_type` of a component or of `server.spawnAnimal`.
    pub fn of(kind: u32) -> Option<Kind> {
        match kind {
            0 => Some(Kind::Shark),
            1 => Some(Kind::Whale),
            4 => Some(Kind::Kraken),
            _ => None,
        }
    }
}

/// `H1+524`: what it is up to.
pub mod state {
    pub const ROAM: u32 = 0;
    pub const CIRCLE: u32 = 1;
    pub const CHARGE: u32 = 2;
    pub const BITE: u32 = 3;
    pub const DRAG: u32 = 4;
    /// It goes about as with [`ROAM`], but looks for nobody.
    pub const FLEE: u32 = 5;
}

/// `H1+632`: the mass of one of scale 1 and length 1.
const MASS: f32 = 500.0;
/// The most a push gives it, m/s² (`sub_140108CB0`), and a kraken's thrust.
const MOST: f32 = 20.0;
const MOST_THRUST: f32 = 40.0;
/// How many feelers it remembers.
const FEELERS: usize = 10;

/// Where its body is: `at`, and the columns of its turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub at: [f64; 3],
    pub axes: [[f64; 3]; 3],
    pub velocity: [f32; 3],
}

/// A force for the next step at a point counted from the body's centre.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Push {
    pub force: [f32; 3],
    pub at: [f32; 3],
}

/// The water at an animal: its surface, and how it flows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Water {
    pub height: f32,
    pub flow: [f32; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct Animal {
    pub kind: Kind,
    /// `+640`.
    pub scale: f32,
    /// `+524`, `+528`: the state and the ticks it has left.
    pub state: u32,
    pub timer: u32,
    /// `+536`: whom it is after: a character, a creature, or for a
    /// megalodon a vehicle. 0: nobody.
    pub prey: u32,
    /// `+544`: how far off it circles.
    pub range: f32,
    /// `+5664`, `+5680`: which way it wants to swim, and to where.
    pub heading: [f32; 3],
    pub goal: [f64; 3],
    /// `+864`: how much of it is in the water.
    pub sunk: f32,
    /// `+549`.
    pub alive: bool,
    /// `+576`: it has a character by the leg.
    pub holds: Option<u32>,
    /// `+568`: it holds on to something, a character or a hull.
    pub tied: bool,
    /// `+5720`: what its last feelers felt: to its right, up, and whether
    /// something was there.
    felt: VecDeque<(f32, f32, bool)>,
    pub arms: kraken::Arms,
}

/// `sub_1400D8F20`: a length of 0 or less gives X.
fn unit(v: [f32; 3]) -> [f32; 3] {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if n > 0.0 {
        v.map(|c| c / n)
    } else {
        [1.0, 0.0, 0.0]
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[1] * b[1] + a[0] * b[0] + a[2] * b[2]
}

fn square_between(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [0, 1, 2].map(|i| a[i] - b[i]);
    d[1] * d[1] + d[0] * d[0] + d[2] * d[2]
}

/// The turn by `angle` about `axis`, for a row times a matrix
/// (`sub_1400DA860`).
fn turn(angle: f32, [x, y, z]: [f32; 3]) -> [[f32; 3]; 3] {
    let (s, c) = angle.sin_cos();
    let k = 1.0 - c;
    [
        [x * k * x + c, x * k * y + z * s, x * k * z - y * s],
        [y * k * x - z * s, y * k * y + c, y * k * z + x * s],
        [z * k * x + y * s, z * k * y - x * s, z * k * z + c],
    ]
}

/// `a` then `b` (`sub_1400DABE0(b, a)`): rows of `a` times `b`.
fn times(a: [[f32; 3]; 3], b: [[f32; 3]; 3]) -> [[f32; 3]; 3] {
    a.map(|r| [0, 1, 2].map(|j| r[1] * b[1][j] + r[0] * b[0][j] + r[2] * b[2][j]))
}

/// `sub_140108CB0`: at most `most` for each kilogram.
fn limited(force: [f32; 3], mass: f32, most: f32) -> [f32; 3] {
    let a = force.map(|f| f / mass);
    let a = if a[0] * a[0] + a[1] * a[1] + a[2] * a[2] > most * most { unit(a).map(|v| v * most) } else { a };
    a.map(|v| v * mass)
}

/// How much the air of a height damps.
fn air_at(y: f64) -> f32 {
    if y <= 40000.0 { (1.0 - (y as f32 - 0.0) * 0.000_022_413_793).powf(5.359_502_3) } else { 0.0 }
}

/// `rand()` over 0 to 1.
fn share(rand: Rand) -> f32 {
    (rand() & 0x7FFF) as f32 / 32767.0
}

/// ±200 m.
fn off(rand: Rand) -> f32 {
    share(rand) * 400.0 - 200.0
}

/// One of the living an animal may be after.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Prey {
    pub id: u32,
    /// Where its entity is, or a vehicle's first body.
    pub at: [f64; 3],
    /// How deep in the water it is, 0 to 1 (`entity+1548`,
    /// `creature+3516`): on land nobody is hunted.
    pub wet: f32,
    pub creature: bool,
    /// A creature's health is not gone (`object+1012`); a character's is
    /// not asked for.
    pub alive: bool,
    /// Somebody carries it, or an animal has it (`entity+652` 4 or 6).
    pub held: bool,
}

/// What an animal's mind asks of the world.
pub trait Sea {
    fn rand(&mut self) -> i32;
    /// The height of the sea's floor (`sub_14054E790`).
    fn floor(&self, x: f64, z: f64) -> f32;
    /// Where the centre of the island is whose tile `at` is on, and where
    /// the nearest tile of open sea is, both in the world
    /// (`sub_14062E2E0`).
    fn island(&self, at: [f64; 3]) -> Option<[f64; 3]>;
    fn open_sea(&self, at: [f64; 3]) -> Option<[f64; 2]>;
    /// The settings `sharks` and `megalodon`.
    fn sharks(&self) -> bool;
    fn megalodon(&self) -> bool;
    /// The characters with an entity and the creatures, in the order of
    /// the objects.
    fn people(&self) -> &[Prey];
    fn person(&self, id: u32) -> Option<Prey>;
    /// The vehicles it may be after: loaded, below 10 m, not static, 10 000
    /// kg or more, in the order they came.
    fn ships(&self) -> &[Prey];
    /// Any loaded vehicle.
    fn ship(&self, id: u32) -> Option<Prey>;
    /// The first thing between two points: the vehicle whose it is and the
    /// body, or `None` for anything else.
    fn hull_between(&self, from: [f64; 3], to: [f64; 3]) -> Option<(u32, u32)>;
    /// Whom the straight line between two points meets first, nothing but
    /// the animal `not` before it.
    fn whom_between(&self, from: [f64; 3], to: [f64; 3], not: u32) -> Option<u32>;
}

/// What an animal does to others.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Deed {
    /// Event 109 with its flag on: it has the character or the vehicle.
    Seize(u32),
    /// It has it no more.
    LetGo,
    /// It bites a creature: event 102 with 50.
    Bite(u32),
    /// Event 116 at a place, as it bites a hull (0x14062B970): half a
    /// second within 100 m, less to 300 m.
    Stun([f64; 3]),
    /// A hull is struck at a place of the world, within 4 m.
    Ram { vehicle: u32, body: u32, at: [f64; 3], amount: f32 },
    /// Event 162: one of the game's sounds, heard at 50 to 500 m.
    Cry(u32),
}

impl Animal {
    /// A new one at `at` (`sub_14044B070`).
    pub fn new(kind: Kind, scale: f32, at: [f64; 3]) -> Animal {
        Animal {
            kind,
            scale,
            state: state::ROAM,
            timer: 0,
            prey: 0,
            range: 100.0,
            heading: [1.0, 0.0, 0.0],
            goal: at,
            sunk: 0.0,
            alive: true,
            holds: None,
            tied: false,
            felt: VecDeque::new(),
            arms: Default::default(),
        }
    }

    /// `+636`.
    pub fn stretch(&self) -> f32 {
        match self.kind {
            Kind::Shark => 1.0,
            Kind::Whale => 5.0,
            Kind::Kraken => 10.0,
        }
    }

    /// The megalodon.
    pub fn is_mega(&self) -> bool {
        self.kind == Kind::Shark && self.scale > 10.0
    }

    /// It goes for vehicles, not for people.
    pub fn takes_ships(&self) -> bool {
        self.is_mega() || self.kind == Kind::Kraken
    }

    /// Its capsule's radius and length, and its mass (`sub_14044E0C0`); a
    /// kraken's bodies are [`kraken::limbs`].
    pub fn body(&self) -> (f32, f32, f32) {
        let (s, l) = (self.scale, self.stretch());
        (s * 0.38 * l, s * 2.74 * l, self.mass())
    }

    fn mass(&self) -> f32 {
        self.scale * MASS * self.scale * self.stretch()
    }

    /// The mass of its body, of a kraken's trunk.
    pub fn weighs(&self) -> f32 {
        if self.kind == Kind::Kraken { kraken::mass(0) } else { self.mass() }
    }

    /// A tick of its body (`sub_14044CC30`): what pushes it, and its linear
    /// and angular damping. `feel` is a ray that says whether something is
    /// there that it turns from; `tick` the network's.
    pub fn tick(&mut self, frame: &Frame, water: Water, tick: u32, feel: &mut dyn FnMut([f64; 3], [f64; 3]) -> bool) -> (Vec<Push>, [f32; 2]) {
        let mut pushes = Vec::with_capacity(9);
        if self.alive && self.sunk > 0.0 {
            self.swim(frame, tick, [0.0; 3], feel, &mut pushes);
        }
        let (s, l) = (self.scale, self.stretch());
        let (half, most) = (s * 0.5 * l, s * 0.8 * l);
        // `sub_14044D6A0`.
        let over = (frame.at[1] - f64::from(water.height)) as f32;
        let sunk = (-(over - half) / (half + half)).clamp(0.0, 1.0);
        let still = ((1.0 - (f64::from(water.height) - frame.at[1]) / 10.0) as f32).clamp(0.0, 1.0) * sunk;
        let flow = water.flow.map(|v| still * v);
        let wet = (-((over - 1.0) - most) / (most + most)).clamp(0.0, 1.0);
        self.sunk = sunk;
        let v = frame.velocity;
        let up = sunk * 82.0 * s * s * l;
        pushes.push(Push {
            force: [
                ((flow[0] - v[0]) * (sunk * 2.0) + 0.0) * 60.0,
                (sunk * 2.0 * (flow[1] - v[1]) + up) * 60.0,
                (sunk * 2.0 * (flow[2] - v[2]) + 0.0) * 60.0,
            ],
            at: [0.0; 3],
        });
        (pushes, [air_at(frame.at[1]) * (wet * 0.7 + 0.05), wet * 0.93 + 0.05])
    }

    /// A kraken's tick (`sub_140451980`, then `sub_14044A7A0`), its bodies
    /// being `parts`: it is swum by its head, and by its trunk when it is at
    /// a hull; the feelers start at the trunk either way.
    pub fn tick_arms(&mut self, parts: &[Frame], tick: u32, water: &mut dyn FnMut([f64; 3]) -> Water, feel: &mut dyn FnMut([f64; 3], [f64; 3]) -> bool) -> Stir {
        let mut stir = Stir::default();
        if parts.len() < kraken::PARTS {
            return stir;
        }
        let leads = self.leads();
        if self.alive {
            if self.state == state::BITE {
                self.arms.grip = if square_between(self.goal, parts[0].at) < 1000.0 { 2 } else { 1 };
            } else {
                (self.arms.grip, self.arms.cries) = (0, true);
            }
            let anger = &mut self.arms.anger;
            if *anger > 0.5 {
                *anger -= 0.5;
            } else if *anger < -0.5 {
                *anger += 0.5;
            }
            let mut arms = self.arms;
            let drawn = arms.stir(parts, tick, self.goal, &mut stir.pushes);
            self.arms = arms;
            if self.sunk > 0.0 {
                let mut pushes = Vec::with_capacity(8);
                self.swim(&Frame { at: parts[0].at, ..parts[leads] }, tick, drawn, feel, &mut pushes);
                stir.pushes.extend(pushes.into_iter().map(|p| (leads, p)));
            }
        }
        for (i, part) in parts.iter().enumerate() {
            let (push, damping, sunk) = kraken::bears(i, part, self.alive, water(part.at));
            stir.pushes.push((i, push));
            stir.damping.push(damping);
            // At a hull it is the head's that counts, though the trunk leads.
            if i == if self.state == state::BITE { kraken::HEAD } else { 0 } {
                self.sunk = sunk;
            }
        }
        stir
    }

    /// Which of a kraken's bodies leads it.
    fn leads(&self) -> usize {
        if self.state == state::BITE { 0 } else { kraken::HEAD }
    }

    /// `sub_14044ED30`, `sub_140450560` and `sub_140451980`: a tick of
    /// swimming. `drawn` is what a kraken's arms pull it.
    fn swim(&mut self, frame: &Frame, tick: u32, drawn: [f32; 3], feel: &mut dyn FnMut([f64; 3], [f64; 3]) -> bool, pushes: &mut Vec<Push>) {
        let (f, u) = (frame.axes[1], frame.axes[0]);
        let r = [u[1] * f[2] - u[2] * f[1], u[2] * f[0] - u[0] * f[2], u[0] * f[1] - u[1] * f[0]];
        let (scale, l) = (f64::from(self.scale), f64::from(self.stretch()));
        let mega = self.takes_ships();
        let arms = self.kind == Kind::Kraken;

        // One of sixteen feelers a tick, from its nose.
        let i = tick % 16;
        let mut right = ((i % 4) as f32 - 1.5) * 0.5;
        let mut above = ((i / 4) as f32 - 1.5) * 0.5;
        if mega {
            right *= 0.2;
            above *= 0.2;
        }
        let from = [0, 1, 2].map(|k| l * (f[k] * if arms { 1.5 } else { 2.75 } * scale) + frame.at[k]);
        let to = [0, 1, 2].map(|k| l * ((f64::from(above) * u[k] + f[k] + f64::from(right) * r[k]) * 10.0 * scale) + from[k]);
        self.felt.push_back((right, above, feel(from, to)));
        if self.felt.len() > FEELERS {
            self.felt.pop_front();
        }
        let (mut on_left, mut on_right, mut below, mut on_top, mut many) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for &(right, above, _) in self.felt.iter().filter(|f| f.2) {
            if right < 0.0 {
                on_left += 0.1;
            } else {
                on_right += 0.1;
            }
            many += 1.0;
            if above < 0.0 {
                below += 0.1;
            } else {
                on_top += 0.1;
            }
        }
        let blocked = many / self.felt.len() as f32;

        let mass = self.mass();
        let mut push = |force: f64, along: [f64; 3], at: [f64; 3]| {
            let force = along.map(|a| a * force * scale * scale * l);
            pushes.push(Push { force: limited(force.map(|f| f as f32), mass, MOST), at: at.map(|a| (a * scale * l) as f32) });
        };
        let fast = self.kind == Kind::Shark && matches!(self.state, state::CHARGE | state::BITE) && blocked < 0.5;
        let mut thrust = if fast { 12000.0 } else { 4000.0 };
        if mega {
            thrust *= 3.0;
        }
        if !arms {
            push(thrust * f64::from(self.sunk), f, [0.0; 3]);
        }

        // Where it wants to, or away from what it feels.
        let mut way = self.heading.map(f64::from);
        if on_right + on_left > 0.0 {
            let aside = if blocked > 0.5 {
                if on_right > on_left {
                    -on_right
                } else {
                    on_left
                }
            } else {
                on_left - on_right
            };
            let narrow = |v: [f64; 3]| v.map(|c| c as f32);
            let m = times(turn((on_top - below) * std::f32::consts::FRAC_PI_4, narrow(r)), turn(aside * std::f32::consts::FRAC_PI_4, narrow(u)));
            let a = narrow(f);
            way = [0, 1, 2].map(|j| f64::from(a[0] * m[0][j] + a[1] * m[1][j] + a[2] * m[2][j]));
            if frame.at[1] > -5.0 {
                way[1] = way[1].min(0.100_000_001_490_116_12);
                let n = dot(way, way).sqrt();
                way = if n <= 0.0 { [1.0, 0.0, 0.0] } else { way.map(|v| v / n) };
            }
        }
        let (mut yaw, mut pitch) = (dot(r, way), dot(u, way));
        if dot(f, way) < 0.0 {
            yaw = if yaw <= 0.0 { -1.0 } else { 1.0 };
            pitch = if pitch <= 0.0 { -1.0 } else { 1.0 };
        }
        let (yaw, pitch) = (yaw.clamp(-0.5, 0.5), pitch.clamp(-0.5, 0.5));
        let [turning, tilting, righting] = if mega { [7500.0, 3000.0, 300.0] } else { [5000.0, 1000.0, 200.0] };
        // Each a couple: at the nose, and the other way at the tail.
        let twice = |v: [f64; 3], by: f64| v.map(|c| c * by);
        for side in [1.0, -1.0] {
            push(yaw * turning * side, r, twice(f, 2.0 * side));
        }
        for side in [1.0, -1.0] {
            push(pitch * tilting * side, u, twice(f, 2.0 * side));
        }
        let lean = f64::from((1.0 - u[1] as f32) * 0.5) * if r[1] <= 0.0 { -1.0 } else { 1.0 };
        for side in [1.0, -1.0] {
            push(lean * righting * side, r, twice(u, 2.0 * side));
        }
        if arms {
            let thrust = if self.state == state::BITE { 16000.0 } else { f64::from((self.arms.stroke + 0.899_999_98) * 20000.0) };
            let force = [0, 1, 2].map(|k| (f[k] * thrust * f64::from(self.sunk) * scale * scale * l) as f32 - drawn[k]);
            pushes.push(Push { force: limited(force, mass, MOST_THRUST), at: f.map(|v| (v * 5.0) as f32) });
            if self.state == state::DRAG && self.tied {
                pushes.push(Push { force: [0.0, self.scale * -500.0 * self.stretch() * 60.0, 0.0], at: [0.0; 3] });
            }
        } else if mega && self.tied {
            pushes.push(Push { force: [0.0, self.scale * -75.0 * self.stretch() * 60.0, 0.0], at: [0.0; 3] });
        }
    }

    /// The nose: `by` along the way it swims.
    fn nose(&self, frame: &Frame, by: f64) -> [f64; 3] {
        [0, 1, 2].map(|k| frame.axes[1][k] * by * f64::from(self.scale) * f64::from(self.stretch()) + frame.at[k])
    }

    fn head_for(&mut self, frame: &Frame, goal: [f64; 3]) {
        self.goal = goal;
        self.heading = unit([0, 1, 2].map(|k| (goal[k] - frame.at[k]) as f32));
    }

    /// Toward [`Animal::goal`] with the climb `steep` times as steep.
    fn slope(&mut self, frame: &Frame, steep: f32) {
        let mut way = [0, 1, 2].map(|k| (self.goal[k] - frame.at[k]) as f32);
        way[1] *= steep;
        self.heading = unit(way);
    }

    fn give_up(&mut self) {
        (self.prey, self.state) = (0, state::ROAM);
    }

    /// How near under the surface it goes.
    fn ceiling(&self) -> f32 {
        self.scale * if self.kind == Kind::Kraken { -8.0 } else { -0.5 } * self.stretch()
    }

    /// A place somewhere around it, within its depths, for some seconds.
    fn roam(&mut self, frame: &Frame, sea: &mut dyn Sea) {
        let floor = sea.floor(frame.at[0], frame.at[2]);
        let z = off(&mut || sea.rand());
        let top = self.ceiling();
        let y = share(&mut || sea.rand()) * (top - floor) + floor;
        let x = off(&mut || sea.rand());
        self.goal = [f64::from(x) + frame.at[0], f64::from(y) + frame.at[1], f64::from(z) + frame.at[2]];
        self.timer = 60 * (sea.rand() % 8 + 2) as u32;
    }

    /// The scene's tick for it; `head` is a kraken's head. Whether the
    /// players are told where it means to go (event 108).
    pub fn think(&mut self, id: u32, frame: &Frame, head: Option<&Frame>, sea: &mut dyn Sea, deeds: &mut Vec<Deed>) -> bool {
        let before = (self.heading, self.goal, self.state);
        match self.kind {
            Kind::Shark => self.hunt(id, frame, sea, deeds),
            Kind::Whale => {
                self.timer = self.timer.saturating_sub(1);
                if self.state == state::ROAM && self.timer == 0 {
                    self.roam(frame, sea);
                    self.slope(frame, 2.0);
                }
            }
            Kind::Kraken => self.prowl(frame, head.unwrap_or(frame), sea, deeds),
        }
        before != (self.heading, self.goal, self.state)
    }

    /// `sub_14062B970`.
    fn hunt(&mut self, id: u32, frame: &Frame, sea: &mut dyn Sea, deeds: &mut Vec<Deed>) {
        let mega = self.is_mega();
        self.timer = self.timer.saturating_sub(1);
        if let Some(held) = self.holds.filter(|_| self.state != state::DRAG) {
            self.state = state::DRAG;
            self.timer = 60 * (sea.rand() % 9 + 1) as u32;
            self.prey = held;
        }
        // Too shallow for a megalodon.
        if mega && self.state != state::FLEE && sea.floor(frame.at[0], frame.at[2]) > -15.0 {
            self.state = state::FLEE;
        }
        let keeps_off = match self.state {
            state::ROAM | state::FLEE => {
                if self.timer == 0 {
                    self.look_about(frame, sea);
                    self.slope(frame, 2.0);
                }
                true
            }
            state::CIRCLE => {
                if self.timer != 0 {
                    true
                } else {
                    self.timer = 60;
                    if mega {
                        self.circle_ship(frame, sea);
                    } else {
                        self.circle(frame, sea);
                    }
                    mega
                }
            }
            state::CHARGE if mega => {
                self.charge_ship(frame, sea);
                true
            }
            state::CHARGE => {
                self.charge(frame, sea);
                false
            }
            state::BITE if mega => {
                self.bite_ship(frame, sea, deeds);
                true
            }
            state::BITE => {
                self.bite(id, frame, sea, deeds);
                false
            }
            state::DRAG => {
                if self.timer == 0 {
                    self.state = state::CIRCLE;
                    self.range = self.scale * 25.0 * self.stretch();
                    let there = if mega {
                        if sea.rand() % 4 == 0 {
                            self.state = state::FLEE;
                        }
                        self.prey != 0 && sea.ship(self.prey).is_some()
                    } else {
                        self.prey != 0 && sea.person(self.prey).is_some()
                    };
                    if there {
                        deeds.push(Deed::LetGo);
                    }
                }
                self.slope(frame, 6.0);
                true
            }
            _ => true,
        };
        if mega && keeps_off {
            self.keep_off(frame, sea);
        }
    }

    /// `sub_1406296D0`: a kraken goes about it as a megalodon does, but
    /// bites a hull again and again with its arms about it, and lets go and
    /// flees when it is hurt.
    fn prowl(&mut self, frame: &Frame, head: &Frame, sea: &mut dyn Sea, deeds: &mut Vec<Deed>) {
        self.timer = self.timer.saturating_sub(1);
        if self.arms.dies {
            deeds.push(Deed::Cry(142 + (sea.rand() % 2) as u32));
        }
        if self.arms.anger > 500.0 {
            deeds.push(Deed::Cry(142 + (sea.rand() % 2) as u32));
            deeds.push(Deed::LetGo);
            (self.state, self.timer, self.arms.anger) = (state::FLEE, 0, -999.0);
        }
        match self.state {
            state::ROAM if self.timer == 0 => {
                self.look_about(frame, sea);
                self.slope(frame, 2.0);
            }
            state::CIRCLE if self.timer == 0 => {
                self.timer = 60;
                // By the way its head is.
                self.circle_ship(&Frame { at: frame.at, ..*head }, sea);
                if self.state == state::BITE {
                    self.roar(sea, deeds);
                }
            }
            state::CHARGE => self.charge_ship(frame, sea),
            state::BITE => self.crush_ship(frame, sea, deeds),
            state::DRAG => {
                let ship = Some(self.prey).filter(|&p| p != 0).and_then(|p| sea.ship(p));
                if self.timer == 0 {
                    self.state = if sea.rand() % 8 == 0 { state::FLEE } else { state::CIRCLE };
                    self.range = self.scale * 25.0 * self.stretch();
                    if ship.is_some() {
                        deeds.push(Deed::LetGo);
                    }
                }
                if let Some(p) = ship {
                    self.goal = [p.at[0] + 0.0, p.at[1] + 2.0, p.at[2] + 0.0];
                }
                self.slope(frame, 6.0);
            }
            state::FLEE if self.timer == 0 => {
                // Along the floor.
                let (floor, size) = (sea.floor(frame.at[0], frame.at[2]), self.scale * self.stretch());
                let (low, high) = (floor + 5.0 + size, (floor + 25.0 + size).min(0.0));
                let z = off(&mut || sea.rand());
                let y = share(&mut || sea.rand()) * (high - low) + low;
                let x = off(&mut || sea.rand());
                self.goal = [f64::from(x) + frame.at[0], f64::from(y) + frame.at[1], f64::from(z) + frame.at[2]];
                self.timer = 60 * (sea.rand() % 5 + 5) as u32;
                self.widen();
                self.slope(frame, 2.0);
                if sea.rand() % 10 == 0 {
                    self.state = state::ROAM;
                }
            }
            _ => {}
        }
        self.keep_off(frame, sea);
    }

    fn roar(&self, sea: &mut dyn Sea, deeds: &mut Vec<Deed>) {
        deeds.push(Deed::Cry(144 + (sea.rand() % 4) as u32));
    }

    /// The circle widens: `+544`.
    fn widen(&mut self) {
        let size = |by: f32| self.scale * by * self.stretch();
        self.range = (self.range + 2.0).max(size(10.0)).min(size(150.0));
    }

    /// The way of one that roams, and whether it finds somebody.
    fn look_about(&mut self, frame: &Frame, sea: &mut dyn Sea) {
        self.roam(frame, sea);
        self.widen();
        let near = |p: &Prey, by: f64| square_between(p.at, frame.at) < by;
        if !self.takes_ships() {
            // One that flees looks as well (0x14062B970's `+77` branch asks
            // for no state).
            if sea.sharks() {
                if let Some(p) = sea.people().iter().find(|p| p.wet > 0.0 && p.alive && near(p, 1_000_000.0)) {
                    (self.prey, self.state) = (p.id, state::CIRCLE);
                }
            }
        } else if sea.megalodon() && self.state == state::ROAM {
            let ships: Vec<u32> = sea.ships().iter().filter(|p| near(p, 25_000_000.0)).map(|p| p.id).collect();
            if !ships.is_empty() {
                self.prey = ships[(sea.rand() as usize % ships.len()) & 0xFFFF];
                self.state = state::CIRCLE;
            }
        }
    }

    /// The circle closes: `+544`.
    fn close_in(&mut self) {
        let size = |by: f32| self.scale * by * self.stretch();
        let by = if size(30.0) <= self.range { 10.0 } else { 0.5 };
        self.range = (self.range - by).max(size(10.0)).min(size(150.0));
    }

    /// Its side, level.
    fn beside(&self, frame: &Frame) -> [f32; 3] {
        let (f, u) = (frame.axes[1].map(|v| v as f32), frame.axes[0]);
        let r = [
            (-(((u[2] as f32) * f[1]) - (u[1] as f32 * f[2]))),
            0.0,
            -((f[0] * u[1] as f32) - (u[0] as f32 * f[1])),
        ];
        if r[0] * r[0] + 0.0 + r[2] * r[2] <= 0.0001 {
            [1.0, 0.0, 0.0]
        } else {
            unit(r)
        }
    }

    fn circle(&mut self, frame: &Frame, sea: &mut dyn Sea) {
        let Some(p) = Some(self.prey).filter(|&p| p != 0).and_then(|p| sea.person(p)) else { return self.give_up() };
        if square_between(p.at, frame.at) as f32 > 1_000_000.0 || p.wet < 0.01 {
            return self.give_up();
        }
        self.close_in();
        let size = |by: f32| self.scale * by * self.stretch();
        let (near, deep, small) = (size(30.0), size(-0.5), self.scale * 5.0 * self.stretch() * 5.0 * self.scale * self.stretch());
        if near > self.range && sea.rand() % 10 == 0 {
            self.state = if sea.rand() % 4 != 0 { state::CHARGE } else { state::BITE };
        }
        let mut side = self.beside(frame);
        let to = [0, 1, 2].map(|k| (p.at[k] - frame.at[k]) as f32);
        let ahead = to[0] * side[0] + side[1] * to[1] + to[2] * side[2] > 0.0;
        if ahead {
            side = side.map(|v| v * -1.0);
        }
        let mut goal = [0, 1, 2].map(|k| f64::from(side[k] * self.range) + p.at[k]);
        goal[1] = f64::from((goal[1] as f32).min(deep));
        if small > square_between(frame.at, goal) as f32 {
            // It is there: an eighth of the circle on.
            let (s, c) = ((if ahead { 1.0f32 } else { -1.0 }) * std::f32::consts::PI * 0.25).sin_cos();
            let from = unit([0, 1, 2].map(|k| (frame.at[k] - p.at[k]) as f32));
            let on = [c * from[0] + from[1] * 0.0 + s * from[2], from[0] * 0.0 + from[1] + from[2] * 0.0, from[1] * 0.0 - s * from[0] + c * from[2]];
            goal = [0, 1, 2].map(|k| f64::from(on[k] * self.range) + p.at[k]);
        }
        self.head_for(frame, goal);
    }

    fn circle_ship(&mut self, frame: &Frame, sea: &mut dyn Sea) {
        let Some(p) = Some(self.prey).filter(|&p| p != 0).and_then(|p| sea.ship(p)) else { return self.give_up() };
        if square_between(p.at, frame.at) as f32 > 25_000_000.0 {
            return self.give_up();
        }
        self.close_in();
        if self.scale * 30.0 * self.stretch() > self.range && sea.rand() % 10 == 0 {
            if sea.rand() % 4 != 0 {
                self.state = state::CHARGE;
            } else {
                (self.state, self.timer) = (state::BITE, 3600);
            }
        }
        let mut side = self.beside(frame);
        let to = [0, 1, 2].map(|k| (p.at[k] - frame.at[k]) as f32);
        if to[0] * side[0] + side[1] * to[1] + side[2] * to[2] > 0.0 {
            side = side.map(|v| v * -1.0);
        }
        let f = frame.axes[1].map(|v| v as f32);
        let way = unit([f[0] + side[0], 0.0, side[2] + f[2]]);
        let mut goal = [0, 1, 2].map(|k| p.at[k] + f64::from(self.range * way[k]));
        goal[1] = f64::from((goal[1] as f32).min(self.ceiling()));
        self.head_for(frame, goal);
    }

    /// How far its nose, 2 m ahead whatever its size, is from `at`.
    fn reach(&self, frame: &Frame, at: [f64; 3]) -> f64 {
        square_between([0, 1, 2].map(|k| frame.axes[1][k] * 2.0 + frame.at[k]), at)
    }

    /// `(scale · by · stretch)²`.
    fn square_of(&self, by: f32) -> f64 {
        f64::from(self.scale * by * self.stretch() * by * self.scale * self.stretch())
    }

    fn charge(&mut self, frame: &Frame, sea: &mut dyn Sea) {
        let Some(p) = Some(self.prey).filter(|&p| p != 0).and_then(|p| sea.person(p)) else { return self.give_up() };
        if !p.creature {
            if !p.held && self.square_of(10.0) > self.reach(frame, p.at) {
                // It passes: on to the first character that is near.
                let near = self.square_of(250.0);
                let next = sea.people().iter().copied().find(|q| !q.creature && q.wet > 0.0 && near > square_between(q.at, frame.at));
                if let Some(next) = next {
                    (self.prey, self.state) = (next.id, state::CIRCLE);
                } else {
                    self.state = state::ROAM;
                }
                self.timer = 0;
                return;
            }
            if p.wet > 0.0 {
                self.head_for(frame, p.at);
                self.timer = 240;
                return;
            }
        }
        if self.timer == 0 {
            self.give_up();
        }
    }

    fn charge_ship(&mut self, frame: &Frame, sea: &mut dyn Sea) {
        let Some(p) = Some(self.prey).filter(|&p| p != 0).and_then(|p| sea.ship(p)) else { return self.give_up() };
        if self.square_of(10.0) <= self.reach(frame, p.at) {
            self.head_for(frame, p.at);
            self.timer = 240;
            return;
        }
        let near = self.square_of(250.0);
        if let Some(next) = sea.ships().iter().find(|q| near > square_between(q.at, frame.at)) {
            (self.prey, self.state) = (next.id, state::CIRCLE);
        } else {
            self.state = state::ROAM;
        }
        self.timer = 0;
    }

    /// Off with what it has, somewhere near and up.
    fn carry_off(&mut self, frame: &Frame, sea: &mut dyn Sea) {
        self.state = state::DRAG;
        let floor = sea.floor(frame.at[0], frame.at[2]);
        let z = off(&mut || sea.rand());
        let x = off(&mut || sea.rand());
        self.goal = [f64::from(x) + frame.at[0], f64::from(floor + 3.0) + frame.at[1], f64::from(z) + frame.at[2]];
    }

    fn bite(&mut self, id: u32, frame: &Frame, sea: &mut dyn Sea, deeds: &mut Vec<Deed>) {
        let Some(p) = Some(self.prey).filter(|&p| p != 0).and_then(|p| sea.person(p)) else { return self.give_up() };
        let (s, l) = (self.scale, self.stretch());
        let mouth = [0, 1, 2].map(|k| frame.axes[1][k] * f64::from(2.0 * s * l) + frame.at[k]);
        if f64::from(s * s * l * l) > square_between(mouth, p.at) && sea.whom_between(frame.at, p.at, id) == Some(p.id) {
            if p.creature {
                deeds.push(Deed::Bite(p.id));
                return;
            }
            if !p.held {
                self.carry_off(frame, sea);
                self.timer = 60 * (sea.rand() % 18 + 2) as u32;
                deeds.push(Deed::Seize(p.id));
                return;
            }
        }
        if p.wet > 0.0 {
            self.head_for(frame, p.at);
            self.timer = 240;
        } else if self.timer == 0 {
            self.give_up();
        }
    }

    fn bite_ship(&mut self, frame: &Frame, sea: &mut dyn Sea, deeds: &mut Vec<Deed>) {
        if self.timer == 0 {
            self.give_up();
            if sea.rand() % 20 == 0 {
                self.state = state::FLEE;
            }
            return;
        }
        self.timer -= 1;
        let Some(p) = Some(self.prey).filter(|&p| p != 0).and_then(|p| sea.ship(p)) else { return self.give_up() };
        let nose = self.nose(frame, 2.200_000_047_683_716);
        let to = [0, 1, 2].map(|k| p.at[k] - nose[k]);
        let far = dot(to, to).sqrt();
        let way = if far <= 0.0 { [1.0, 0.0, 0.0] } else { to.map(|v| v / far) };
        if dot(way, frame.axes[1]) as f32 > 0.6 {
            let to = [0, 1, 2].map(|k| way[k] * 0.150_000_005_960_464_5 * f64::from(self.scale) + nose[k]);
            if let Some((vehicle, body)) = sea.hull_between(nose, to) {
                self.carry_off(frame, sea);
                self.timer = 60 * (sea.rand() % 10 + 5) as u32;
                deeds.push(Deed::Seize(vehicle));
                deeds.push(Deed::Stun(frame.at));
                deeds.push(Deed::Ram { vehicle, body, at: nose, amount: 10_000.0 });
                return;
            }
        }
        self.head_for(frame, [p.at[0] + 0.0, p.at[1] + 2.0, p.at[2] + 0.0]);
    }

    /// A kraken at a hull: a minute, half of it as the count runs twice as
    /// fast, of bites one or two seconds apart; the last it drags off.
    fn crush_ship(&mut self, frame: &Frame, sea: &mut dyn Sea, deeds: &mut Vec<Deed>) {
        if self.timer == 0 {
            self.give_up();
            if self.arms.grip == 2 && std::mem::take(&mut self.arms.cries) {
                self.roar(sea, deeds);
            }
            if sea.rand() % 100 == 0 {
                self.state = state::FLEE;
            }
            return;
        }
        self.timer -= 1;
        let Some(p) = Some(self.prey).filter(|&p| p != 0).and_then(|p| sea.ship(p)) else { return self.give_up() };
        if self.arms.rests > 0 {
            self.arms.rests -= 1;
        } else {
            // From under its trunk, 5 m whatever way the hull is.
            let nose = [0, 1, 2].map(|k| frame.axes[1][k] * (f64::from(kraken::trunk_height()) * 0.9) + frame.at[k]);
            let to = [0, 1, 2].map(|k| p.at[k] - nose[k]);
            let far = dot(to, to).sqrt();
            let way = if far <= 0.0 { [1.0, 0.0, 0.0] } else { to.map(|v| v / far) };
            if dot(way, frame.axes[1]) > 0.1 {
                let to = [0, 1, 2].map(|k| f64::from(self.scale) * (way[k] * 5.0) + nose[k]);
                if let Some((vehicle, body)) = sea.hull_between(nose, to) {
                    deeds.push(Deed::Ram { vehicle, body, at: nose, amount: 15_000.0 });
                    self.arms.rests = 60 * (sea.rand() % 2 + 1) as u32;
                    if self.timer < 200 {
                        self.carry_off(frame, sea);
                        self.timer = 60 * (sea.rand() % 20 + 10) as u32;
                        deeds.push(Deed::Seize(vehicle));
                        deeds.push(Deed::Stun(frame.at));
                        self.roar(sea, deeds);
                    }
                    return;
                }
            }
        }
        self.head_for(frame, [p.at[0] + 0.0, p.at[1] + 2.0, p.at[2] + 0.0]);
    }

    /// `sub_14062E2E0`: a megalodon or a kraken that swims at an island it is
    /// within 450 m of turns to the nearest open sea, for half a minute or
    /// more.
    fn keep_off(&mut self, frame: &Frame, sea: &mut dyn Sea) {
        let Some(island) = sea.island(frame.at) else { return };
        let to = [0, 1, 2].map(|k| island[k] - frame.at[k]);
        let square = dot(to, to);
        if square >= 202_500.0 {
            return;
        }
        let far = square.sqrt();
        let way = if far <= 0.0 { [1.0, 0.0, 0.0] } else { to.map(|v| v / far) };
        if dot(self.heading.map(f64::from), way) <= 0.100_000_001_490_116_12 {
            return;
        }
        let Some(open) = sea.open_sea(frame.at) else { return };
        let mut about = || f64::from(share(&mut || sea.rand()) * 600.0 - 300.0);
        self.goal[0] = about() + open[0];
        self.goal[2] = about() + open[1];
        self.slope(frame, 2.0);
        self.timer = 60 * (sea.rand() % 30 + 30) as u32;
        self.give_up();
    }
}

#[cfg(all(test, feature = "bullet"))]
mod tests {
    use super::*;
    use crate::space::{with_backend, Backend, Space};

    fn frame_of(space: &Space, body: crate::space::BodyId) -> Frame {
        let b = space.npc_body(body).unwrap();
        let m = b.matrix();
        Frame { at: b.position, axes: [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]], velocity: b.velocity.map(|v| v as f32) }
    }

    /// A shark made by `server.spawnAnimal` on the original server at
    /// (1000, -20, 0), and the ways it told its players it would swim
    /// (event 108): the capsule stands on its tail at first, turns over and
    /// swims, then turns with each of them. The places are the script's,
    /// `getObjectPos` every 20 ticks; it first moved in its tick 61.
    #[test]
    fn a_shark_swims_as_the_originals() {
        const WAYS: [(i32, [f32; 3]); 3] = [
            (0, [-0.992_353_74, -0.042_686_727, -0.115_810_2]),
            (361, [-0.954_978_05, -0.294_419_02, 0.036_529_724]),
            (601, [0.593_043_33, -0.267_681_69, 0.759_372_17]),
        ];
        const PLACES: [(i32, [f64; 3]); 15] = [
            (80, [999.9931, -19.6960, -0.0326]),
            (100, [999.8941, -18.9057, -0.2871]),
            (120, [999.4830, -17.9282, -0.5760]),
            (140, [998.6523, -17.1295, -0.5608]),
            (160, [997.5041, -16.6031, -0.4383]),
            (200, [994.6976, -16.0843, -0.5542]),
            (240, [991.5956, -16.0716, -0.8352]),
            (300, [986.7798, -16.3182, -1.3761]),
            (360, [981.9124, -16.6147, -1.9399]),
            (400, [978.6634, -16.8861, -2.1860]),
            (440, [975.4585, -17.4992, -2.1369]),
            (500, [970.7360, -18.8841, -1.9950]),
            (600, [962.9116, -21.4374, -1.7046]),
            (620, [961.3580, -21.9584, -1.6019]),
            (640, [960.0681, -22.4868, -1.1119]),
        ];
        with_backend(Backend::Bullet, || {
            let mut space = Space::new();
            let at = [1000.0, -20.0, 0.0];
            let mut shark = Animal::new(Kind::Shark, 1.0, at);
            let (radius, length, mass) = shark.body();
            let mut matrix = [0.0; 16];
            (matrix[0], matrix[5], matrix[10], matrix[15]) = (1.0, 1.0, 1.0, 1.0);
            matrix[12..15].copy_from_slice(&at);
            let body = space.add_animal(radius, length, mass, &matrix);
            let mut worst = 0.0f64;
            for t in 61..=640 {
                if let Some(way) = WAYS.iter().rev().find(|w| w.0 <= t) {
                    shark.heading = way.1;
                }
                let (pushes, [linear, angular]) = shark.tick(&frame_of(&space, body), Water { height: 0.0, flow: [0.0; 3] }, t as u32, &mut |_, _| false);
                for p in pushes {
                    space.npc_push_at(body, p.force, p.at);
                }
                space.npc_damping(body, linear, angular);
                space.npc_rouse(body);
                space.step();
                if let Some((_, there)) = PLACES.iter().find(|p| p.0 == t) {
                    let f = frame_of(&space, body);
                    let far = square_between(f.at, *there).sqrt();
                    println!("{t} {:.4?} {:.4?} {far:.4} z {:.4?}", f.at, there, f.axes[2]);
                    worst = worst.max(far);
                }
            }
            assert!(worst < 0.5, "{worst}");
        });
    }

    /// A kraken made by `server.spawnAnimal` on the original server at
    /// (1000, -100, 0), its trunk 5 m over that, and the ways it told its
    /// players: it turns over with the head on the way and rows, 40 m with
    /// each stroke of ten seconds. `getObjectPos` is the trunk's place. The
    /// network's tick is the script's and 411.
    #[test]
    fn a_kraken_swims_as_the_originals() {
        const WAYS: [(i32, [f32; 3]); 5] = [
            (166, [-0.678_305, -0.428_237, -0.597_089]),
            (706, [-0.999_623, 0.026_346, -0.007_740]),
            (766, [-0.996_284, 0.026_005, 0.082_108]),
            (826, [-0.999_684, 0.024_297, 0.006_493]),
            (886, [-0.999_718, 0.023_327, 0.004_533]),
        ];
        const PLACES: [(i32, [f64; 3]); 17] = [
            (180, [1000.2841, -94.4170, 0.5830]),
            (200, [1000.6814, -88.4436, 0.8841]),
            (220, [999.2165, -80.7496, -2.2049]),
            (240, [995.7933, -76.3078, -9.0107]),
            (260, [991.2164, -75.7094, -17.2146]),
            (300, [980.3812, -81.2621, -31.3947]),
            (360, [963.7749, -94.0249, -46.9776]),
            (420, [948.7905, -105.6671, -59.5848]),
            (480, [934.8203, -115.8670, -71.3009]),
            (540, [922.8573, -124.3942, -81.5319]),
            (600, [916.1859, -129.3364, -87.1476]),
            (660, [914.9654, -130.7401, -88.1954]),
            (720, [917.1767, -130.5813, -87.1688]),
            (780, [913.7560, -131.3337, -87.2164]),
            (840, [891.5412, -126.7748, -80.9651]),
            (900, [871.0632, -125.1058, -77.8386]),
            (960, [851.4420, -124.3234, -76.5649]),
        ];
        with_backend(Backend::Bullet, || {
            let mut space = Space::new();
            let at = [1000.0, -100.0, 0.0];
            let mut animal = Animal::new(Kind::Kraken, 1.0, at);
            let mut matrix = crate::skeleton::IDENTITY64;
            matrix[12..15].copy_from_slice(&at);
            let mut bodies: Vec<crate::space::BodyId> = Vec::new();
            for limb in kraken::limbs(&matrix) {
                let body = space.add_kraken_limb(&limb, at);
                if let Some((from, frames, [swing, twist])) = limb.hangs {
                    space.keep_apart(bodies[from], body);
                    space.add_ragdoll_joint(bodies[from], body, frames, swing, twist);
                }
                bodies.push(body);
            }
            let mut worst = 0.0f64;
            for t in 166..=1000 {
                if let Some(way) = WAYS.iter().rev().find(|w| w.0 <= t) {
                    animal.heading = way.1;
                }
                let parts: Vec<Frame> = bodies.iter().map(|b| frame_of(&space, *b)).collect();
                let stir = animal.tick_arms(&parts, t as u32 + 411, &mut |_| Water { height: 0.0, flow: [0.0; 3] }, &mut |_, _| false);
                for (limb, p) in stir.pushes {
                    space.npc_push_at(bodies[limb], p.force, p.at);
                }
                for (body, [linear, angular]) in bodies.iter().zip(stir.damping) {
                    space.npc_damping(*body, linear, angular);
                }
                space.step();
                if let Some((_, there)) = PLACES.iter().find(|p| p.0 == t) {
                    let f = frame_of(&space, bodies[0]);
                    let far = square_between(f.at, *there).sqrt();
                    println!("{t} {:.4?} {:.4?} {far:.4} y {:.4?}", f.at, there, f.axes[1]);
                    worst = worst.max(far);
                }
            }
            assert!(worst < 1.0, "{worst}");
        });
    }

    /// Prey and a hull in the way, for a mind.
    struct Pool {
        people: Vec<Prey>,
        ships: Vec<Prey>,
        hull: Option<(u32, u32)>,
    }

    impl Sea for Pool {
        fn rand(&mut self) -> i32 {
            1
        }
        fn floor(&self, _: f64, _: f64) -> f32 {
            -300.0
        }
        fn island(&self, _: [f64; 3]) -> Option<[f64; 3]> {
            None
        }
        fn open_sea(&self, _: [f64; 3]) -> Option<[f64; 2]> {
            None
        }
        fn sharks(&self) -> bool {
            true
        }
        fn megalodon(&self) -> bool {
            true
        }
        fn people(&self) -> &[Prey] {
            &self.people
        }
        fn person(&self, id: u32) -> Option<Prey> {
            self.people.iter().find(|p| p.id == id).copied()
        }
        fn ships(&self) -> &[Prey] {
            &self.ships
        }
        fn ship(&self, id: u32) -> Option<Prey> {
            self.ships.iter().find(|p| p.id == id).copied()
        }
        fn hull_between(&self, _: [f64; 3], _: [f64; 3]) -> Option<(u32, u32)> {
            self.hull
        }
        fn whom_between(&self, _: [f64; 3], _: [f64; 3], _: u32) -> Option<u32> {
            self.people.first().map(|p| p.id)
        }
    }

    /// Where it is, its nose toward +Z.
    const THERE: Frame = Frame { at: [0.0, -10.0, 0.0], axes: [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]], velocity: [0.0; 3] };

    /// A megalodon that has a hull before its nose takes hold of it, and the
    /// players' instruments go for half a second (0x14062B970).
    #[test]
    fn a_megalodon_bites_a_ship() {
        let ship = Prey { id: 9, at: [0.0, -10.0, 60.0], wet: 1.0, creature: false, alive: true, held: false };
        let mut pool = Pool { people: Vec::new(), ships: vec![ship], hull: Some((9, 2)) };
        let mut mega = Animal::new(Kind::Shark, 11.0, THERE.at);
        assert!(mega.is_mega());
        (mega.prey, mega.state, mega.timer) = (9, state::BITE, 3600);
        let mut deeds = Vec::new();
        mega.think(1, &THERE, None, &mut pool, &mut deeds);
        assert!(matches!(deeds[..], [Deed::Seize(9), Deed::Stun(at), Deed::Ram { vehicle: 9, body: 2, .. }] if at == THERE.at), "{deeds:?}");
        assert_eq!(mega.state, state::DRAG);
    }

    /// A kraken at a hull strikes it every one or two seconds, in the last
    /// of its minute's half takes hold and drags it off, and lets go in the
    /// end (0x1406296D0). Hurt enough it lets go at once and flees.
    #[test]
    fn a_kraken_crushes_a_ship_and_drags_it_off() {
        let ship = Prey { id: 9, at: [0.0, -10.0, 20.0], wet: 1.0, creature: false, alive: true, held: false };
        let mut pool = Pool { people: Vec::new(), ships: vec![ship], hull: Some((9, 2)) };
        let mut kraken = Animal::new(Kind::Kraken, 1.0, THERE.at);
        (kraken.prey, kraken.state, kraken.timer, kraken.arms.grip, kraken.arms.rests) = (9, state::BITE, 3600, 2, 10);
        let (mut struck, mut ticks) = (Vec::new(), 0);
        while kraken.state == state::BITE {
            let mut deeds = Vec::new();
            kraken.think(1, &THERE, Some(&THERE), &mut pool, &mut deeds);
            ticks += 1;
            if deeds.is_empty() {
                continue;
            }
            struck.push(ticks);
            assert!(matches!(deeds[0], Deed::Ram { vehicle: 9, body: 2, amount: 15_000.0, .. }), "{deeds:?}");
            if kraken.state != state::BITE {
                assert!(matches!(deeds[1..], [Deed::Seize(9), Deed::Stun(at), Deed::Cry(144..=147)] if at == THERE.at), "{deeds:?}");
            } else {
                assert_eq!(deeds.len(), 1);
            }
        }
        // Two seconds apart, as this one's luck is always the same.
        assert_eq!((kraken.state, ticks, struck.len()), (state::DRAG, 1705, 15), "{struck:?}");
        assert!(struck.windows(2).all(|w| w[1] - w[0] == 121), "{struck:?}");
        let mut deeds = Vec::new();
        for _ in 0..1800 {
            kraken.think(1, &THERE, Some(&THERE), &mut pool, &mut deeds);
            if kraken.state != state::DRAG {
                break;
            }
            assert_eq!(kraken.goal, [0.0, -8.0, 20.0]);
        }
        assert_eq!(deeds, [Deed::LetGo]);
        assert!([state::CIRCLE, state::FLEE].contains(&kraken.state));

        (kraken.state, kraken.arms.anger) = (state::BITE, 501.0);
        let mut deeds = Vec::new();
        kraken.think(1, &THERE, Some(&THERE), &mut pool, &mut deeds);
        assert!(matches!(deeds[..], [Deed::Cry(142 | 143), Deed::LetGo]), "{deeds:?}");
        assert!([state::FLEE, state::ROAM].contains(&kraken.state) && kraken.arms.anger == -999.0);
    }

    /// One on its side is turned back up by a couple of 200, a megalodon by
    /// one of 300 (0x14044ED30), for its size.
    #[test]
    fn what_rights_an_animal() {
        for (scale, righting) in [(1.0, 200.0), (11.0, 300.0)] {
            let mut shark = Animal::new(Kind::Shark, scale, THERE.at);
            shark.heading = [0.0, 0.0, 1.0];
            let mut pushes = Vec::new();
            for tick in 0..2 {
                pushes = shark.tick(&THERE, Water { height: 0.0, flow: [0.0; 3] }, tick, &mut |_, _| false).0;
            }
            // Its up is +X.
            let force: f64 = pushes.iter().filter(|p| p.at[0] != 0.0).map(|p| p.force.map(f64::from)).map(|f| dot(f, f).sqrt()).sum();
            let size = f64::from(scale) * f64::from(scale) * f64::from(shark.stretch());
            assert!((force / size - righting).abs() < 0.01, "{scale}: {}", force / size);
        }
    }

    /// Creatures in the water are prey too: bitten, not dragged off.
    #[test]
    fn a_shark_bites_a_creature() {
        let goat = Prey { id: 7, at: [0.0, -10.0, 2.2], wet: 0.8, creature: true, alive: true, held: false };
        let mut pool = Pool { people: vec![goat], ships: Vec::new(), hull: None };
        let mut shark = Animal::new(Kind::Shark, 1.0, THERE.at);
        let mut deeds = Vec::new();
        shark.think(1, &THERE, None, &mut pool, &mut deeds);
        assert_eq!((shark.prey, shark.state), (7, state::CIRCLE));
        shark.state = state::BITE;
        shark.think(1, &THERE, None, &mut pool, &mut deeds);
        assert_eq!(deeds, [Deed::Bite(7)]);
    }
}
