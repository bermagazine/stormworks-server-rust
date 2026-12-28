//! The sonar (class 57): step B `sub_140326670` of v1.15.33 (was
//! `sub_1402D2480`).
//!
//! Listening, it hears the world's acoustic sources of this tick
//! ([`Sensing::sonar_sources`]): engines, propellers, motors, jets, crank
//! groups, other sonars' pings, jammers and explosions. When its mode
//! input goes on it pings once: every body within its range gives an echo
//! ([`Sensing::sonar_targets`]), told in the tick the ping reaches it,
//! 12.33 m a tick, whether the input is still on or not. What is heard
//! from nearly one way is one contact; up to 16 that nothing without an
//! owner hides are told, strongest first, with the noise of the original.
//!
//! Its rays are cast every tick it works, at rest too: the contacts' slots
//! are this tick's.
//!
//! Not here: the ping's sound (`+928`) and the boxes drawn at the echoes
//! (`+1000`), which are the client's own.

use super::gate::TURN;
use super::sensor::{Sensing, SonarSource};
use super::signal::place;
use crate::chip::Composite;
use crate::drive::{BodyFrame, Mount, V3};

/// How far a ping goes in a tick, metres.
pub const PING_STEP: f32 = 12.333_333;
/// The contacts told.
pub const CONTACTS: usize = 16;
/// How near a contact's angles (in turns, though the number is 30 degrees
/// in radians) have to be for the tracker to follow it.
const TRACKED: f32 = 0.523_598_79;

/// What a sonar hears of one thing: a record of 64 bytes of the lists at
/// `+896` (a ping's echoes) and of the step's own.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Echo {
    pub at: [f64; 3],
    pub distance: f32,
    pub strength: f32,
    /// From the sonar to it.
    pub direction: V3,
    /// The body it is of ([`super::sensor::Target::key`]), 0 for a sound.
    pub key: u64,
}

/// A sonar as it is.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Sonar {
    /// `radar_range` of its definition (def+11436).
    pub range: f32,
    /// `+885`: the mode input as its last working tick found it.
    pub active: bool,
    /// `+888`: ticks since the last ping.
    pub ticks: u32,
    /// Whether this tick's step B works: undamaged, switched on, powered.
    on: bool,
    /// Whether the mode input went on in this tick.
    pinged: bool,
    /// `+896`: the last ping's echoes, all of them.
    pub echoes: Vec<Echo>,
    /// `+872..+884`: the way to what it tracks, in the world.
    lock: Option<V3>,
    /// `+856`, `+860`: how fast that turns; `+864`, `+868`: what a
    /// missile's fins are told.
    rates: [f32; 2],
    command: [f32; 2],
}

impl Sonar {
    pub fn new(range: f32) -> Sonar {
        Sonar { range, ..Sonar::default() }
    }

    /// The step's beginning, which needs no world: the count of ticks, and
    /// the mode, taken only while it works. The mode is latched before the
    /// water is asked, so a ping in the air is lost.
    pub fn begin(&mut self, on: bool, mode: bool) {
        self.ticks = self.ticks.wrapping_add(1);
        self.on = on;
        self.pinged = false;
        if on && mode != self.active {
            self.active = mode;
            if mode {
                self.pinged = true;
                self.ticks = 0;
            }
        }
    }

    /// Whether it works this tick ([`Sonar::begin`]).
    pub fn on(&self) -> bool {
        self.on
    }

    /// Off or out of the water: nothing told, nothing tracked. The echoes
    /// of the last ping stay.
    pub fn clear(&mut self) {
        self.lock = None;
        self.command = [0.0; 2];
    }

    /// The rest of a working step: the two composites it gives.
    pub fn listen(&mut self, frame: &BodyFrame, mount: &Mount, world: &dyn Sensing) -> [Composite; 2] {
        let mut out = [Composite::default(); 2];
        let (own, axes) = place(mount, frame);
        let depth = (own[1] - world.water_height(own[0], own[2])) as f32;
        let wet = ((0.25 - depth) + (0.25 - depth)).max(0.0).min(1.0);
        if wet < 0.1 {
            self.clear();
            return out;
        }
        if self.pinged {
            self.ping(own, world);
        }
        let mut heard: Vec<Echo> = Vec::new();
        let front = self.ticks as i32 as f32 * PING_STEP;
        heard.extend(self.echoes.iter().filter(|e| e.distance >= front && front + PING_STEP > e.distance));
        if !self.active {
            heard.extend(world.sonar_sources().iter().filter_map(|s| sound(own, self.range, s)));
        }
        for e in &mut heard {
            // The sea's surface, for this, is at 0 whatever the waves do.
            // UNVERIFIED: the original still looks at the object of a body
            // that is gone since the ping; here its echo counts as a
            // sound's from the same place.
            let low = Some(e.key).filter(|key| *key != 0).and_then(|key| world.body_low(key));
            if low.unwrap_or(e.at[1] - 0.5) > 0.0 {
                e.strength = 0.0;
            }
            e.direction = [0, 1, 2].map(|k| ((e.at[k] - own[k]) / f64::from(e.distance)) as f32);
        }
        merge(&mut heard);
        let mut told = 0;
        let mut target = None;
        for e in &heard {
            if told >= CONTACTS {
                break;
            }
            if !(e.strength > 0.009_999_999_8) || !world.sonar_path_clear(own, e.at) {
                continue;
            }
            let [azimuth, elevation] = angles(e.direction, &axes);
            if azimuth.abs() < TRACKED && elevation.abs() < TRACKED {
                // The last of them.
                target = Some(e.direction);
            }
            out[0].bools |= 1 << told;
            out[0].numbers[2 * told] = azimuth;
            out[0].numbers[2 * told + 1] = elevation;
            told += 1;
        }
        self.track(target, &axes);
        out[1].numbers[0] = self.command[0];
        out[1].numbers[1] = self.command[1];
        // Every contact's angles with noise from the C runtime's `rand()`,
        // the azimuth's first.
        let noise = crate::constants::get().sonar_noise;
        let (least, span) = (-noise, noise - (-noise));
        for v in &mut out[0].numbers[..2 * told] {
            let unit = (f64::from((crate::fish::crt_rand() & 0x7FFF) as f32) / 32767.0) as f32;
            *v = (unit * span + least) + *v;
        }
        out
    }

    /// The echoes of a new ping, all at once: the bodies in its range, then
    /// every vehicle that is not loaded, however far.
    fn ping(&mut self, own: [f64; 3], world: &dyn Sensing) {
        self.echoes.clear();
        let (range, vehicle) = (self.range, world.vehicle());
        let unit = range / 10000.0;
        let echoes = &mut self.echoes;
        world.sonar_targets(&mut |t| {
            if !(t.mass > 0.0) || (vehicle != 0 && t.vehicle == vehicle) {
                return;
            }
            let distance = apart(own, t.centre);
            if distance > f64::from(range) || distance == 0.0 {
                return;
            }
            let strength = (f64::from(unit * t.mass) / distance) as f32;
            echoes.push(Echo { at: t.centre, distance: distance as f32, strength, direction: [0.0; 3], key: t.key });
        });
        for far in world.unloaded() {
            let distance = apart(own, far.at) as f32;
            if distance > 10.0 {
                echoes.push(Echo { at: far.at, distance, strength: (unit * far.size) / distance, direction: [0.0; 3], key: 0 });
            }
        }
    }

    /// The tracker: how much the way to the target turned since the last
    /// tick, seen from how the sonar is turned now.
    fn track(&mut self, target: Option<V3>, axes: &[V3; 3]) {
        let before = std::mem::replace(&mut self.rates, [0.0; 2]);
        self.command = [0.0; 2];
        if let (Some(now), Some(then)) = (target, self.lock) {
            let (then, now) = (angles(then, axes), angles(now, axes));
            for k in 0..2 {
                self.rates[k] = now[k] - then[k];
                self.command[k] = (self.rates[k] * 10000.0 - (self.rates[k] - before[k]) * 1000.0).max(-1.0).min(1.0);
            }
        }
        self.lock = target;
    }
}

fn apart(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [0, 1, 2].map(|k| a[k] - b[k]);
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// A source as a listening sonar hears it: from farther than a metre,
/// however far.
fn sound(own: [f64; 3], range: f32, source: &SonarSource) -> Option<Echo> {
    let distance = apart(own, source.at) as f32;
    (distance > 1.0).then(|| Echo {
        at: source.at,
        distance,
        strength: ((source.strength * range) * 0.000_019_999_999) / distance,
        direction: [0.0; 3],
        key: 0,
    })
}

/// What lies nearly one way (0.1 apart on the unit sphere) becomes one, in
/// the lists' order: the first takes a later one's strength and moves
/// towards it by its share. Two of no strength at all give a place that is
/// no number, as in the original; neither is told, and nothing is near the
/// first any more. Then the strongest first, ties in their order (its gnome
/// sort swaps only a weaker before a stronger, 0x14032811B: a strength
/// that is no number stays where it is, and nothing passes it).
fn merge(heard: &mut [Echo]) {
    let ways = [0, 1, 2].map(|k| heard.iter().map(|e| e.direction[k]).collect::<Vec<f32>>());
    for i in 0..heard.len() {
        let mut from = i + 1;
        while let Some(j) = near(&ways, from, heard[i].direction) {
            let (left, right) = heard.split_at_mut(j);
            let (a, b) = (&mut left[i], &mut right[0]);
            let share = b.strength / (b.strength + a.strength);
            for k in 0..3 {
                a.at[k] = (b.at[k] - a.at[k]) * f64::from(share) + a.at[k];
                a.direction[k] = (b.direction[k] - a.direction[k]) * share + a.direction[k];
            }
            a.strength += b.strength;
            b.strength = 0.0;
            // So the many of one vehicle, all one way, cost a pass over the
            // list or two, not one each.
            if a.direction.iter().any(|v| v.is_nan()) {
                break;
            }
            from = j + 1;
        }
    }
    for run in heard.split_mut(|e| e.strength.is_nan()) {
        run.sort_by(|a, b| b.strength.partial_cmp(&a.strength).expect("numbers"));
    }
}

/// The first of the ways from `from` on that is nearer to this one than 0.1.
/// There are as many pairs to look at as half the square of all that makes
/// noise in the world, so several are looked at in one go.
fn near(ways: &[Vec<f32>; 3], from: usize, way: V3) -> Option<usize> {
    const AT_ONCE: usize = 16;
    let [x, y, z] = ways.each_ref().map(|w| &w[from..]);
    let is_near = |x: f32, y: f32, z: f32| {
        let d = [x - way[0], y - way[1], z - way[2]];
        (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2] < 0.009_999_999_8
    };
    let runs = x.chunks_exact(AT_ONCE).zip(y.chunks_exact(AT_ONCE)).zip(z.chunks_exact(AT_ONCE));
    let far = runs.take_while(|((x, y), z)| (0..AT_ONCE).fold(0, |any, k| any | u32::from(is_near(x[k], y[k], z[k]))) == 0).count();
    (far * AT_ONCE..x.len()).find(|&j| is_near(x[j], y[j], z[j])).map(|j| from + j)
}

/// Azimuth (toward the sonar's +x positive, from its +z) and elevation of
/// a way, in turns. Unlike a radar's not bounded: a way that is a hair
/// longer than one straight up has an elevation that is no number.
fn angles(u: V3, [x, y, z]: &[V3; 3]) -> [f32; 2] {
    let along = |axis: &V3| (u[0] * axis[0] + u[1] * axis[1]) + u[2] * axis[2];
    let (a, b) = (along(x), along(z));
    let l = (a * a + b * b).sqrt();
    let (a, b) = if l > 0.0 { (a / l, b / l) } else { (1.0, 0.0) };
    [a.atan2(b) / TURN, 0.25 - along(y).acos() / TURN]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::logic::sensor::{Target, Unloaded};

    /// Still water up to 0, with these things in it; the wall hides what
    /// is farther along x than it.
    #[derive(Default)]
    struct Sea {
        sources: Vec<SonarSource>,
        targets: Vec<Target>,
        unloaded: Vec<Unloaded>,
        gone: bool,
        /// How low the bodies reach, when not 1 m below their centres.
        low: Option<f64>,
        wall: Option<f64>,
    }

    impl Sensing for Sea {
        fn vehicle(&self) -> u32 {
            7
        }
        fn water_height(&self, _x: f64, _z: f64) -> f64 {
            0.0
        }
        fn sonar_sources(&self) -> &[SonarSource] {
            &self.sources
        }
        fn sonar_targets(&self, each: &mut dyn FnMut(&Target)) {
            self.targets.iter().for_each(each);
        }
        fn unloaded(&self) -> &[Unloaded] {
            &self.unloaded
        }
        fn body_low(&self, key: u64) -> Option<f64> {
            self.targets.iter().find(|t| t.key == key && !self.gone).map(|t| self.low.unwrap_or(t.centre[1] - 1.0))
        }
        fn sonar_path_clear(&self, _from: [f64; 3], to: [f64; 3]) -> bool {
            self.wall.map_or(true, |x| to[0] < x)
        }
    }

    fn body(key: u64, vehicle: u32, centre: [f64; 3], mass: f32) -> Target {
        let (under, over) = Target::reaching(centre[1] - 1.0, centre[1] + 1.0);
        Target { vehicle, key, centre, mass, under, over }
    }

    fn mount() -> Mount {
        Mount::new([0; 3], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0, [0.0; 3])
    }

    fn at(y: f64) -> BodyFrame {
        BodyFrame::new([0.0, y, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0)
    }

    /// One working tick 5 m down.
    fn tick(sonar: &mut Sonar, mode: bool, sea: &Sea) -> [Composite; 2] {
        sonar.begin(true, mode);
        sonar.listen(&at(-5.0), &mount(), sea)
    }

    fn near(a: f32, b: f32) -> bool {
        (a - b).abs() <= crate::constants::DEFAULTS.sonar_noise * 1.02
    }

    #[test]
    fn it_hears_sources_strongest_first_with_noisy_angles() {
        let sea = Sea {
            sources: vec![
                SonarSource { at: [100.0, -5.0, 0.0], strength: 20.0 },
                SonarSource { at: [0.0, -5.0, 100.0], strength: 170.0 },
                SonarSource { at: [0.0, -105.0, 0.1], strength: 60.0 },
                // Too near, too weak, out of the water.
                SonarSource { at: [0.0, -5.0, 0.9], strength: 1e6 },
                SonarSource { at: [-100.0, -5.0, 0.0], strength: 0.4 },
                SonarSource { at: [0.0, 0.6, -100.0], strength: 1e6 },
            ],
            ..Sea::default()
        };
        let mut sonar = Sonar::new(60000.0);
        let [contacts, guide] = tick(&mut sonar, false, &sea);
        // 170 * 60000 * 0.00002 / 100 = 2.04, 0.72, 0.24; 0.4 gives 0.0048.
        assert_eq!(contacts.bools, 0b111);
        assert!(near(contacts.numbers[0], 0.0) && near(contacts.numbers[1], 0.0), "ahead: {:?}", contacts.numbers);
        // A tenth of a metre to the side at 100 m.
        assert!(near(contacts.numbers[3], -0.249_84), "below: {:?}", contacts.numbers);
        assert!(near(contacts.numbers[4], 0.25) && near(contacts.numbers[5], 0.0), "to +x: {:?}", contacts.numbers);
        assert!(contacts.numbers[6..].iter().all(|n| *n == 0.0));
        assert_eq!(guide, Composite::default(), "nothing was tracked before");
        let again = tick(&mut sonar, false, &sea)[0];
        assert_eq!(again.bools, 0b111);
        assert_ne!(again.numbers, contacts.numbers, "fresh noise every tick");
        for _ in 0..1000 {
            let n = tick(&mut sonar, false, &sea)[0].numbers;
            assert!(near(n[0], 0.0) && near(n[1], 0.0) && near(n[3], -0.249_84) && near(n[4], 0.25) && near(n[5], 0.0), "{n:?}");
        }
    }

    #[test]
    fn a_ping_comes_back_when_it_has_gone_that_far() {
        let sea = Sea {
            sources: vec![SonarSource { at: [0.0, -5.0, -50.0], strength: 1000.0 }],
            targets: vec![
                body(1, 3, [0.0, -5.0, 30.0], 5000.0),
                // Its own hull, and a body of no weight.
                body(2, 7, [3.0, -5.0, 0.0], 5000.0),
                body(3, 0, [0.0, -5.0, 20.0], 0.0),
                // Beyond its range.
                body(4, 3, [0.0, -5.0, 1001.0], 1e9),
            ],
            ..Sea::default()
        };
        let mut sonar = Sonar::new(1000.0);
        assert_eq!(tick(&mut sonar, false, &sea)[0].bools, 1, "it hears the source");
        assert_eq!(tick(&mut sonar, true, &sea)[0].bools, 0, "active, it hears nothing");
        assert_eq!(sonar.echoes.len(), 1);
        assert_eq!(sonar.echoes[0].strength, (0.1f32 * 5000.0) / 30.0);
        // 30 m: the third tick, 24.67 to 37 m.
        assert_eq!(tick(&mut sonar, true, &sea)[0].bools, 0);
        let back = tick(&mut sonar, true, &sea)[0];
        assert_eq!(back.bools, 1);
        assert!(near(back.numbers[0], 0.0));
        assert_eq!(tick(&mut sonar, true, &sea)[0].bools, 0, "one ping an edge");
        assert_eq!(tick(&mut sonar, false, &sea)[0].bools, 1, "listening again");
    }

    #[test]
    fn a_ping_comes_back_from_a_vehicle_that_is_not_loaded_however_far() {
        // A box of 3 x 4 x 12 m: 169 square metres.
        let far = |z: f64| Unloaded::new([0.0, -5.0, z], [-1.0, 0.0, -6.0, 2.0, 4.0, 6.0]);
        assert_eq!(far(0.0).size, 16900.0);
        let sea = Sea { unloaded: vec![far(2500.0), far(9.0)], ..Sea::default() };
        let mut sonar = Sonar::new(1000.0);
        tick(&mut sonar, true, &sea);
        assert_eq!(sonar.echoes.len(), 1, "not one within 10 m");
        assert_eq!((sonar.echoes[0].distance, sonar.echoes[0].strength), (2500.0, (0.1f32 * 16900.0) / 2500.0));
        // 2500 / 12.33 = 202.7: 203 ticks.
        let heard: Vec<u32> = (1..300).map(|n| (n, tick(&mut sonar, true, &sea)[0].bools)).filter(|(_, b)| *b != 0).map(|(n, _)| n).collect();
        assert_eq!(heard, [202]);
    }

    /// A scene of the original server (v1.15.33): a sonar 7.7 m down that is
    /// set to ping at the tick 402 of its vehicle and again at 702, a float
    /// 103 m to one side, a block 201 m ahead, a vehicle that is not loaded
    /// 2500 m to the other side. The chip behind it counted the contacts.
    #[test]
    fn echoes_come_back_when_they_did_on_the_original() {
        let own = [-1399.189, -7.697, 0.209];
        let seen = |at: [f64; 3]| [at[0] - own[0], at[1], at[2] - own[2]];
        let sea = Sea {
            targets: vec![body(1, 9, seen([-1296.2, -0.036, -0.8]), 900.0), body(2, 10, seen([-1398.0, 0.6, 201.0]), 300.0)],
            unloaded: vec![Unloaded::new(seen([-3900.0, -5.0, 0.0]), [-1.0, -1.0, -1.0, 1.0, 1.0, 1.0])],
            ..Sea::default()
        };
        let mut sonar = Sonar::new(60000.0);
        let mut heard = Vec::new();
        for tick in 390..960 {
            sonar.begin(true, matches!(tick, 402..=501 | 702..=761));
            let [contacts, _] = sonar.listen(&at(own[1]), &mount(), &sea);
            if contacts.bools != 0 {
                heard.push((tick, contacts.numbers[0], contacts.numbers[1]));
            }
        }
        // What the original's chip was given, an angle each.
        let original = [
            (410, 0.2514, 0.0114),
            (418, 0.0022, 0.0066),
            (604, -0.2508, 0.0003),
            (710, 0.2522, 0.0100),
            (718, 0.0022, 0.0066),
            (904, -0.2504, 0.0011),
        ];
        assert_eq!(heard.iter().map(|h| h.0).collect::<Vec<_>>(), original.map(|h| h.0));
        for (ours, theirs) in heard.iter().zip(&original) {
            assert!((ours.1 - theirs.1).abs() < 0.004 && (ours.2 - theirs.2).abs() < 0.004, "{ours:?} {theirs:?}");
        }
    }

    #[test]
    fn an_echo_arrives_after_the_input_went_off_and_when_off_or_dry_it_forgets_only_its_track() {
        let sea = Sea { targets: vec![body(1, 3, [0.0, -5.0, 30.0], 5000.0)], ..Sea::default() };
        let mut sonar = Sonar::new(1000.0);
        tick(&mut sonar, true, &sea);
        assert_eq!(tick(&mut sonar, false, &sea)[0].bools, 0);
        assert_eq!(tick(&mut sonar, false, &sea)[0].bools, 1);
        assert!(sonar.lock.is_some());
        sonar.begin(false, true);
        sonar.clear();
        assert!(sonar.lock.is_none() && !sonar.active && sonar.echoes.len() == 1 && sonar.ticks == 3);
        // A ping out of the water: the mode is taken, the old echoes stay
        // and come back with the new count.
        sonar.begin(true, true);
        assert_eq!(sonar.listen(&at(1.0), &mount(), &sea), [Composite::default(); 2]);
        assert!(sonar.active && sonar.ticks == 0 && sonar.echoes.len() == 1);
        tick(&mut sonar, true, &sea);
        assert_eq!(tick(&mut sonar, true, &sea)[0].bools, 1);
    }

    #[test]
    fn a_body_out_of_the_water_when_the_ping_returns_is_not_heard() {
        let mut sea = Sea { targets: vec![body(1, 3, [0.0, -5.0, 5.0], 5000.0)], ..Sea::default() };
        let mut sonar = Sonar::new(1000.0);
        assert_eq!(tick(&mut sonar, true, &sea)[0].bools, 1, "within the first step at once");
        sea.low = Some(0.1);
        tick(&mut sonar, false, &sea);
        assert_eq!(tick(&mut sonar, true, &sea)[0].bools, 0);
        sea.gone = true;
        tick(&mut sonar, false, &sea);
        assert_eq!(tick(&mut sonar, true, &sea)[0].bools, 1, "a body gone: where it was");
    }

    #[test]
    fn near_ways_merge_by_strength_and_the_ground_hides() {
        let source = |at, strength| SonarSource { at, strength };
        let mut sea = Sea { sources: vec![source([5.0, -5.0, 100.0], 100.0), source([-4.0, -5.0, 100.0], 300.0)], ..Sea::default() };
        let mut sonar = Sonar::new(60000.0);
        let one = tick(&mut sonar, false, &sea)[0];
        assert_eq!(one.bools, 1);
        // (5 - 3 * 4) / 4 = -1.75 to the side of 100.
        assert!(near(one.numbers[0], (-0.0175f32).atan() / TURN), "{}", one.numbers[0]);
        sea.wall = Some(-10.0);
        assert_eq!(tick(&mut sonar, false, &sea)[0].bools, 0);
    }

    /// The original's own sort over the same test, for lists with strengths
    /// that are no numbers; and the skipping changes nothing.
    #[test]
    fn the_order_is_the_originals_with_strengths_that_are_no_numbers_too() {
        fn as_the_original(heard: &mut [Echo]) {
            for i in 0..heard.len() {
                for j in i + 1..heard.len() {
                    let (a, b) = (heard[i], heard[j]);
                    let d = [0, 1, 2].map(|k| b.direction[k] - a.direction[k]);
                    if (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2] < 0.009_999_999_8 {
                        let share = b.strength / (b.strength + a.strength);
                        heard[i].at = [0, 1, 2].map(|k| (b.at[k] - a.at[k]) * f64::from(share) + a.at[k]);
                        heard[i].direction = [0, 1, 2].map(|k| (b.direction[k] - a.direction[k]) * share + a.direction[k]);
                        heard[i].strength += b.strength;
                        heard[j].strength = 0.0;
                    }
                }
            }
            let (mut at, mut next) = (0, 1);
            while next < heard.len() {
                if heard[next - 1].strength < heard[next].strength {
                    heard.swap(next - 1, next);
                    if at > 0 {
                        (at, next) = (at - 1, next - 1);
                    }
                } else {
                    (at, next) = (at + 1, next + 1);
                }
            }
        }
        let mut seed = 7u32;
        let mut random = |most: u32| {
            seed = seed.wrapping_mul(214013).wrapping_add(2531011);
            (seed >> 16) % most
        };
        for round in 0..200 {
            let mut heard: Vec<Echo> = (0..random(120))
                .map(|_| {
                    let strength = match random(6) {
                        0 if round % 2 == 0 => f32::NAN,
                        1 | 2 => 0.0,
                        _ => random(5) as f32 * 0.25,
                    };
                    let (sin, cos) = (random(40) as f32 * 0.157).sin_cos();
                    Echo { at: [f64::from(random(100)), 0.0, 1.0], distance: 1.0, strength, direction: [sin, 0.0, cos], key: 0 }
                })
                .collect();
            let mut wanted = heard.clone();
            as_the_original(&mut wanted);
            merge(&mut heard);
            let bits = |list: &[Echo]| list.iter().map(|e| (e.at.map(|v| v.is_nan().then_some(0).unwrap_or(v.to_bits())), e.strength.is_nan(), e.strength.max(-1.0))).collect::<Vec<_>>();
            assert_eq!(bits(&heard), bits(&wanted), "round {round}");
        }
    }

    #[test]
    fn sixteen_contacts_at_most() {
        let round = |i: usize| (i as f64 * std::f64::consts::TAU / 20.0).sin_cos();
        let sources = (0..20).map(|i| SonarSource { at: [round(i).0 * 100.0, -5.0, round(i).1 * 100.0], strength: 100.0 + i as f32 }).collect();
        let mut sonar = Sonar::new(60000.0);
        let out = tick(&mut sonar, false, &Sea { sources, ..Sea::default() })[0];
        assert_eq!(out.bools, 0xFFFF);
        assert!(near(out.numbers[0], -0.05), "the last source is the strongest: {}", out.numbers[0]);
    }

    #[test]
    fn the_tracker_tells_how_the_way_turns() {
        let mut sea = Sea { sources: vec![SonarSource { at: [0.0, -5.0, 100.0], strength: 1000.0 }], ..Sea::default() };
        let mut sonar = Sonar::new(60000.0);
        assert_eq!(tick(&mut sonar, false, &sea)[1], Composite::default());
        sea.sources[0].at[0] = 0.01;
        let turned = (0.01f64 / 100.0).atan() as f32 / TURN;
        let guide = tick(&mut sonar, false, &sea)[1];
        // The first tick's rate was 0: 10000 r - 1000 (r - 0).
        assert!((guide.numbers[0] - turned * 9000.0).abs() < 1e-3, "{}", guide.numbers[0]);
        assert_eq!((guide.bools, guide.numbers[1]), (0, 0.0));
        sea.sources[0].at[0] = 5.0;
        assert_eq!(tick(&mut sonar, false, &sea)[1].numbers[0], 1.0);
        sea.sources.clear();
        assert_eq!(tick(&mut sonar, false, &sea)[1], Composite::default());
        assert!(sonar.lock.is_none());
    }
}
