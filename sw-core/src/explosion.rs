//! The explosions of event 117 (`spawn_explosion`) as every peer works
//! them (`reference/notes/damage_weapons.md` 3.4): the record the event's
//! handler `sub_1405FAC80` puts on the scene's list (`sub_14049DEB0`,
//! `X+762384`) and its tick in the world step (`sub_14049E060`, called at
//! 0x1404F46E7 after the sea's tick).
//!
//! What makes event 117: `server.spawnExplosion` (the world step's list
//! `X+20080`, 0x1404F64DB), a meteor's fall (event 114, `sub_1405F9DF0`,
//! which calls `sub_1405FAC80` itself), an explosive world fire
//! (`sub_1403FF510`) and a volcano (`sub_14046D170`). Shells, warheads,
//! bombs and grenades do not: their blast is the impact's
//! (`sub_1404A1E80`, [`crate::projectile`]).
//!
//! A record (88 bytes): `+0` the place (f64 x3), `+24` the magnitude, at
//! most 10, `+28` ticks left (270), `+32` the time (s), `+36` loudness,
//! `+40` the radius, `+44` the size, `+48` a byte, `+56` / `+72` two sound
//! names picked by `rand() % 3`. Each tick, on every peer:
//!
//! * in its first tick (`+28 == 270`) an impact on the projectile system's
//!   list (`X+20320 + 72`): ammunition 14, kind 1, at the place, direction
//!   (0, -1, 0), no normal, energy `3 * magnitude`, whole vehicles may go,
//!   first impact - which the host then works as any shell's
//!   (`sub_14049EB80` -> `sub_1404A1E80`, the same world tick: its blast of
//!   `7.5 E` metres, event 53 of `5000 E`, the whole-vehicle test of
//!   ammunition >= 10, the fragments of ammunition 14). So
//!   `spawnExplosion` and meteors damage vehicles and characters on the
//!   host: the earlier reading that they do not (`damage_weapons.md` 8b)
//!   missed this record;
//! * the shell: `t += 0.01666`, radius `343 t`; every body of the scene's
//!   objects (`X+21216`: `+144` -> entity `+1144`, `+560`, `+544` loose
//!   objects, `+616`) whose centre is between `radius - 5.71438` and the
//!   radius is pushed away from the place by `min(magnitude / radius *
//!   500000, mass * 30000)` for one step (`sub_14049E9D0`,
//!   `event_set_impulse`, roused); vehicles are not among them;
//! * while the radius is below `20 magnitude`: the forest's trees within
//!   it (`sub_140469530`, [`crate::forest`]) and the world fires within it
//!   (`X+761416`: lit, `+0 += 0.4 + 0.2 rand01`, `+8 = 1`);
//! * the record goes after the tick its count reached 0 (271 ticks).

use crate::projectile::{kind, Projectiles};

type V3 = [f32; 3];

/// Ticks a record lives (`sub_14049DEB0`: `+28 = 270`).
pub const TICKS: u32 = 270;
/// The time a tick adds (`0.016659999f`, 0x14049E406).
pub const STEP: f32 = 0.016_659_999;
/// The speed of the shell, m/s (0x14049E413).
pub const SPEED: f32 = 343.0;
/// How thick the shell is: one tick of travel (0x14049E472).
pub const THICKNESS: f32 = 5.714_379_8;
/// The largest magnitude a record keeps (0x14049DEE3).
pub const MOST: f32 = 10.0;
/// The ammunition, kind and energy factor of the impact of a record's
/// first tick (0x14049E1FB, 0x14049E201, 0x14049E2B2).
pub const AMMO: u32 = 14;
pub const ENERGY_PER_MAGNITUDE: f32 = 3.0;

/// One explosion on the scene's list.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blast {
    pub position: [f64; 3],
    pub magnitude: f32,
    pub ticks: u32,
    pub time: f32,
    /// `+36`, what is heard: `(1 - clamp(radius / (250 m), 0, 1)) * size`.
    pub loudness: f32,
    pub radius: f32,
    pub size: f32,
    /// `+56` / `+72`: which of the three sounds (`rand() % 3`).
    pub sound: u16,
}

/// A body of the scene's objects that the shell may meet: its centre
/// (`wrapper+120`, f64) and its mass (`wrapper+8`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body<K> {
    pub key: K,
    pub centre: [f64; 3],
    pub mass: f32,
}

/// A push the shell gives a body for the next step, through its centre.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Push<K> {
    pub key: K,
    pub force: V3,
}

/// The scene's list of explosions (`X+762384`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Blasts {
    pub list: Vec<Blast>,
}

/// `sub_1400C8770`: of length one, (1, 0, 0) when it has none.
fn normalized(v: V3) -> V3 {
    crate::projectile::normalized(v)
}

impl Blasts {
    /// `sub_14049DEB0(list, place, magnitude, size, sounds)`: a record of
    /// the magnitude kept at 10 (a NaN stays), 270 ticks, and one `rand()`
    /// for its sounds.
    pub fn spawn(&mut self, position: [f64; 3], magnitude: f32, size: f32, rand: impl FnOnce() -> u32) {
        let magnitude = if magnitude >= MOST { MOST } else { magnitude };
        let sound = (rand() % 3) as u16;
        self.list.push(Blast { position, magnitude, ticks: TICKS, time: 0.0, loudness: 1.0, radius: 0.0, size, sound });
    }

    /// One tick of every record (`sub_14049E060`), in the list's order:
    /// the impact of a new one onto `projectiles`, then the shell's pushes
    /// on `bodies` into `pushes`. What it lights is the caller's
    /// ([`Blasts::shells`]).
    pub fn step<K: Copy>(&mut self, bodies: &[Body<K>], projectiles: &mut Projectiles, pushes: &mut Vec<Push<K>>) {
        let mut i = 0;
        while i < self.list.len() {
            let b = &mut self.list[i];
            if b.ticks == TICKS {
                // `+40 = (0, -1, 0)`; its length test reads the normal's
                // zeroed words, so it is kept as it is (0x14049E244).
                projectiles.push_impact(AMMO, kind::HIGH_EXPLOSIVE, b.position, [0.0, -1.0, 0.0], [0.0; 3], b.magnitude * ENERGY_PER_MAGNITUDE, true, None);
            }
            b.time += STEP;
            let radius = b.time * SPEED;
            b.radius = radius;
            b.loudness = (1.0 - ((radius - 0.0) / (b.magnitude * 250.0 - 0.0)).max(0.0).min(1.0)) * b.size;
            let inner = 0.0f32.max(radius - THICKNESS);
            let (inner2, outer2) = (inner * inner, radius * radius);
            for body in bodies {
                if let Some(force) = shove(b, body, inner2, outer2) {
                    pushes.push(Push { key: body.key, force });
                }
            }
            if b.ticks != 0 {
                b.ticks -= 1;
                i += 1;
            } else {
                self.list.remove(i);
            }
        }
    }

    /// Where the shells are that light what they reach: the place, radius
    /// and magnitude of each while it is below `20 magnitude`. For after
    /// [`Blasts::step`].
    pub fn shells(&self) -> impl Iterator<Item = ([f64; 3], f32, f32)> + '_ {
        self.list.iter().filter(|b| b.magnitude * 20.0 > b.radius).map(|b| (b.position, b.radius, b.magnitude))
    }
}

/// `sub_14049E9D0`: a body whose centre is strictly between the inner and
/// the outer radius (squared, `f32`) is pushed along the place -> centre
/// direction by `min(magnitude / radius * 500000, mass * 30000)`; a push
/// of nothing is not made.
fn shove<K>(b: &Blast, body: &Body<K>, inner2: f32, outer2: f32) -> Option<V3> {
    let d = [body.centre[0] - b.position[0], body.centre[1] - b.position[1], body.centre[2] - b.position[2]];
    let d2 = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) as f32;
    if outer2 <= d2 || d2 <= inner2 {
        return None;
    }
    let strength = (b.magnitude / b.radius) * 500_000.0;
    let n = normalized([d[0] as f32, d[1] as f32, d[2] as f32]);
    let m = strength.min(body.mass * 30_000.0);
    let force = [n[0] * m, n[1] * m, n[2] * m];
    (force != [0.0; 3]).then_some(force)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn one(magnitude: f32) -> Blasts {
        let mut b = Blasts::default();
        b.spawn([10.0, 0.0, -5.0], magnitude, 1.0, || 7);
        b
    }

    /// A new record keeps the magnitude to 10 and takes `rand() % 3`.
    #[test]
    fn a_record_keeps_ten_at_most_and_draws_its_sound() {
        let mut b = Blasts::default();
        b.spawn([0.0; 3], 25.0, 1.0, || 5);
        b.spawn([0.0; 3], 2.5, 0.5, || 3);
        assert_eq!((b.list[0].magnitude, b.list[0].sound, b.list[0].ticks), (10.0, 2, 270));
        assert_eq!((b.list[1].magnitude, b.list[1].sound, b.list[1].size), (2.5, 0, 0.5));
    }

    /// Its first tick puts one impact of ammunition 14, kind 1, energy
    /// three times the magnitude, straight down, on the projectiles' list;
    /// no later tick does.
    #[test]
    fn the_first_tick_makes_a_large_shell_impact() {
        let mut b = one(2.0);
        let mut p = Projectiles::default();
        let mut pushes: Vec<Push<u32>> = Vec::new();
        b.step(&[], &mut p, &mut pushes);
        assert_eq!(p.impacts.len(), 1);
        let i = p.impacts[0];
        assert_eq!((i.ammo, i.kind, i.energy, i.direction, i.normal, i.destroys, i.first, i.hit, i.on_vehicle), (14, 1, 6.0, [0.0, -1.0, 0.0], [0.0; 3], true, true, None, None));
        assert_eq!(i.position, [10.0, 0.0, -5.0]);
        b.step(&[], &mut p, &mut pushes);
        assert_eq!(p.impacts.len(), 1);
    }

    /// The shell runs at 343 m/s: after `n` ticks its radius is `343 *
    /// 0.01666 n`; the record lives 271 ticks.
    #[test]
    fn the_shell_grows_at_the_speed_of_sound_and_ends() {
        let mut b = one(1.0);
        let mut p = Projectiles::default();
        let mut pushes: Vec<Push<u32>> = Vec::new();
        for n in 1..=271 {
            assert_eq!(b.list.len(), 1, "alive in tick {n}");
            b.step(&[], &mut p, &mut pushes);
            if n == 60 {
                assert!((b.list[0].radius - 342.84).abs() < 0.05, "{}", b.list[0].radius);
            }
        }
        assert!(b.list.is_empty());
    }

    /// A body is pushed once, in the tick the shell passes it, away from
    /// the place, by `min(m / r * 500000, mass * 30000)`.
    #[test]
    fn a_body_is_pushed_once_as_the_shell_passes() {
        let mut b = one(1.0);
        let mut p = Projectiles::default();
        // 20 m east of the place: the shell passes it in tick 4 (17.1 to
        // 22.9 m).
        let bodies = [Body { key: 9u32, centre: [30.0, 0.0, -5.0], mass: 12.5 }];
        let mut seen = Vec::new();
        for n in 1..=10 {
            let mut pushes = Vec::new();
            b.step(&bodies, &mut p, &mut pushes);
            seen.extend(pushes.into_iter().map(|q| (n, q)));
        }
        assert_eq!(seen.len(), 1);
        let (n, q) = seen[0];
        assert_eq!(n, 4);
        let r = 4.0 * STEP * SPEED;
        let expect = (1.0 / r) * 500_000.0;
        assert_eq!(q.key, 9);
        assert!((q.force[0] - expect).abs() < 1.0 && q.force[1] == 0.0 && q.force[2] == 0.0, "{:?}", q.force);
    }

    /// A light body takes no more than 30000 times its mass.
    #[test]
    fn a_light_body_takes_at_most_thirty_thousand_times_its_mass() {
        let mut b = one(10.0);
        let mut p = Projectiles::default();
        let bodies = [Body { key: 1u32, centre: [10.0, 3.0, -5.0], mass: 0.5 }];
        let mut pushes = Vec::new();
        b.step(&bodies, &mut p, &mut pushes);
        assert_eq!(pushes.len(), 1);
        assert_eq!(pushes[0].force, [0.0, 15_000.0, 0.0]);
    }
}
