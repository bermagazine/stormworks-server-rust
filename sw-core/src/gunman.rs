//! An armed character on foot that an addon set against some teams
//! (`server.setAICharacterTargetTeam`): the end of the driver
//! `sub_14060D2D0`, for one that sits in no vehicle's seat. Every 32 ticks
//! it looks for the nearest of them it can see ([`seek`]), turns to where
//! that one will be and fires in bursts ([`Gunman::act`]). Addresses are
//! those of v1.15.33.
//!
//! Read, not measured: the original does none of it without the weapons
//! DLC, which the test client does not have.

use crate::drive::ai::{lead, off, Barrel, Target};

/// A gun an NPC can use (the end of `sub_14060D2D0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gun {
    /// What it fires (`sw_core::projectile`).
    pub ammo: u32,
    spread: f32,
    kick: f32,
    /// The round's speed, m/s.
    speed: f32,
    /// Ticks between two rounds, and to change the magazine.
    every: u32,
    pub reload: u32,
    /// The item that is its magazine.
    pub magazine: u32,
}

/// The gun an item is: the pistol, the submachine gun, the rifle. (The
/// speargun, 33, has its numbers in the original too, but is never taken
/// for a gun there.)
pub fn gun(item: i32) -> Option<Gun> {
    Some(match item {
        // Its 6 ticks are doubled (0x14060CC45).
        35 => Gun { ammo: 4, spread: 0.003, kick: 0.05, speed: 600.0, every: 12, reload: 80, magazine: 36 },
        37 => Gun { ammo: 4, spread: 0.005, kick: 0.015, speed: 650.0, every: 3, reload: 100, magazine: 38 },
        39 => Gun { ammo: 5, spread: 0.0025, kick: 0.015, speed: 800.0, every: 7, reload: 120, magazine: 40 },
        _ => return None,
    })
}

/// Whom or what it fires at (`+2052`, `+2056`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Prey {
    #[default]
    None,
    /// A character or a creature.
    Living(u32),
    Vehicle(u32),
}

/// Somebody it may fire at.
#[derive(Debug, Clone, Copy)]
pub struct Seen {
    pub who: Prey,
    pub at: [f64; 3],
    pub team: u32,
}

/// `sub_14060BF00`: of those of the teams `teams` that are ahead of it,
/// within 500 m and in plain sight, the nearest; a vehicle counts as half
/// as far again.
pub fn seek(at: [f64; 3], facing: [f32; 3], teams: u32, all: impl Iterator<Item = Seen>, mut plain: impl FnMut(&Seen) -> bool) -> Prey {
    let mut best = (f64::MAX, Prey::None);
    for seen in all {
        if seen.team >= 30 || teams >> seen.team & 1 == 0 {
            continue;
        }
        let d = [0, 1, 2].map(|k| seen.at[k] - at[k]);
        if f64::from(facing[1]) * d[1] + f64::from(facing[0]) * d[0] + f64::from(facing[2]) * d[2] < 0.0 {
            continue;
        }
        let far = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        let counts = if matches!(seen.who, Prey::Vehicle(_)) { far * 1.5 } else { far };
        // The original casts its ray first; who is no nearer changes nothing.
        if far <= 500.0 && best.0 > counts && plain(&seen) {
            best = (counts, seen.who);
        }
    }
    best.1
}

/// How it stands: where its entity is, how fast it goes, where it looks
/// (yaw, pitch: `+9200`, `+9204`) with the axes of that look, row by row,
/// and whether it runs (`+1128` 3).
#[derive(Debug, Clone, Copy)]
pub struct Stance {
    pub at: [f64; 3],
    pub velocity: [f32; 3],
    pub look: [f32; 2],
    pub axes: [f32; 9],
    pub runs: bool,
}

impl Stance {
    /// Where its rounds come from: by its shoulder, a metre back along its
    /// look, a thirtieth of a second ahead of it.
    fn barrel(&self, ammo: u32) -> Barrel {
        let m = &self.axes;
        let at = [0, 1, 2].map(|k| {
            let shoulder = f64::from((m[k] * 0.150_000_01 + m[3 + k] * 0.25) + m[6 + k] * 0.300_000_01) + self.at[k];
            f64::from(self.velocity[k]) / 30.0 - f64::from(m[6 + k]) + shoulder
        });
        Barrel { at, along: [m[6], m[7], m[8]].map(f64::from), kind: ammo as i32 }
    }
}

/// A round it fired.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shot {
    pub at: [f64; 3],
    pub velocity: [f32; 3],
    pub direction: [f32; 3],
}

/// What it does in a tick.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Act {
    /// Where it turns to look (event 195), when its prey is in range.
    pub aim: Option<[f32; 2]>,
    pub shot: Option<Shot>,
    /// Its magazine is empty: it wants to change it, for so many ticks
    /// (request 98).
    pub reload: Option<u32>,
}

/// What an armed character keeps, as the constructor leaves it
/// (`sub_140431580`, `sub_140435360`).
#[derive(Debug, Clone, Copy)]
pub struct Gunman {
    pub prey: Prey,
    /// `+2060`: rounds left of the burst.
    burst: i32,
    /// `+2064`: how much of its prey's speed it allows for.
    ahead: f32,
    /// `+2068`: where in a vehicle's box it aims, each 0 to 1.
    pub spot: [f32; 3],
    /// `+17604`.
    rng: u32,
    /// `+17608`, `+17612`: ticks before the next round, and before the next
    /// burst or the full magazine.
    wait: u32,
    pause: u32,
    /// `+17616`: how far the gun has kicked.
    kick: [f32; 3],
    /// Its hands are at the magazine (`+17648`).
    reloads: bool,
}

impl Default for Gunman {
    fn default() -> Gunman {
        Gunman { prey: Prey::None, burst: 5, ahead: 1.0, spot: [0.5; 3], rng: 0, wait: 0, pause: 0, kick: [0.0; 3], reloads: false }
    }
}

/// Of the pause of a change of magazine, what is left when the new one is in
/// (0x140613750: `(int)20.0 + 6`; its hands are there long before).
const MAGAZINE_IN: u32 = 26;

/// `sub_140204E60`: the least spread of any gun held in hands (settings
/// `+260`).
const LEAST_SPREAD: f32 = 0.002;

impl Gunman {
    /// The scene's tick of it (0x140613750). True when a full magazine is in
    /// the gun: an NPC's never run out.
    pub fn tick(&mut self) -> bool {
        self.kick = self.kick.map(|v| v * 0.899_999_98);
        self.wait = self.wait.saturating_sub(1);
        self.pause = self.pause.saturating_sub(1);
        self.reloads && self.pause <= MAGAZINE_IN && {
            self.reloads = false;
            true
        }
    }

    /// Event 158 on the host's copy (`sub_1406448C0`).
    pub fn reload(&mut self, ticks: u32) {
        self.pause = ticks;
        self.reloads = true;
    }

    /// Whether nothing is left to count down.
    pub fn rests(&self) -> bool {
        self.wait == 0 && self.pause == 0 && !self.reloads
    }

    fn draw(&mut self) -> u32 {
        self.rng = self.rng.wrapping_mul(214_013).wrapping_add(2_531_011);
        self.rng >> 16 & 0x7FFF
    }

    fn unit(&mut self) -> f32 {
        self.draw() as f32 / 32767.0
    }

    /// A tick with its prey at `target`: it turns to it (`sub_14060C950`) and,
    /// within 0.2 radians, fires (`sub_14060CB00`), a round of `rounds`.
    pub fn act(&mut self, gun: &Gun, rounds: &mut i32, stance: &Stance, target: &Target) -> Act {
        let barrel = stance.barrel(gun.ammo);
        let allowed = Target { at: target.at, velocity: target.velocity.map(|v| f64::from(v as f32 * self.ahead)) };
        let (at, reached) = lead(&barrel, &allowed, gun.speed);
        if !reached {
            return Act::default();
        }
        let turn = off(&barrel, at);
        let mut act = Act { aim: Some([turn[0] + stance.look[0], stance.look[1] - turn[1]]), ..Act::default() };
        if turn[0].abs() >= 0.2 || turn[1].abs() >= 0.2 || self.wait != 0 || self.pause != 0 || stance.runs {
            return act;
        }
        if *rounds <= 0 {
            act.reload = Some(gun.reload);
            return act;
        }
        *rounds -= 1;
        act.shot = Some(self.fire(gun, barrel.at, at, stance.velocity));
        act
    }

    fn fire(&mut self, gun: &Gun, from: [f64; 3], at: [f64; 3], velocity: [f32; 3]) -> Shot {
        self.wait = gun.every;
        let kicked = (self.kick[0] * self.kick[0] + self.kick[1] * self.kick[1] + self.kick[2] * self.kick[2]).sqrt();
        let spread = ((kicked * 0.5) + gun.spread) * 0.75 + LEAST_SPREAD;
        let mut angle = || self.unit() * (spread + spread) - spread;
        let (about_z, about_y, about_x) = (angle(), angle(), angle());
        let m = euler(about_x, about_y, about_z);
        let d = [0, 1, 2].map(|k| at[k] - from[k]);
        let d = [0, 1, 2].map(|k| ((f64::from(m[3 + k]) * d[1] + f64::from(m[k]) * d[0]) + f64::from(m[6 + k]) * d[2]) as f32);
        let long = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        let direction = if long > 0.0 { d.map(|v| v / long) } else { [1.0, 0.0, 0.0] };
        let shot = Shot { at: from, velocity: [0, 1, 2].map(|k| direction[k] * gun.speed + velocity[k]), direction };

        let side = self.unit() * (gun.kick + gun.kick) - gun.kick;
        let up = -(self.unit() * gun.kick + gun.kick) * 0.5;
        self.kick[1] += up;
        self.kick[2] += side;
        self.burst -= 1;
        let far = [0, 1, 2].map(|k| at[k] - from[k]);
        let far = (far[0] * far[0] + far[1] * far[1] + far[2] * far[2]).sqrt() as f32;
        self.ahead += (far / gun.speed) * 0.5;
        if self.burst == 0 {
            self.burst = (self.draw() % 5 + 3) as i32;
            self.pause = self.draw() % 21 + 20;
            self.ahead = 0.9;
            for k in [2, 1, 0] {
                self.spot[k] = self.unit() * 0.5 + 0.25;
            }
        }
        shot
    }
}

/// `sub_1400DA710`: the turn by three angles, row by row.
fn euler(x: f32, y: f32, z: f32) -> [f32; 9] {
    let ((sx, cx), (sy, cy), (sz, cz)) = (x.sin_cos(), y.sin_cos(), z.sin_cos());
    [
        cz * cy,
        sz * cy,
        -sy,
        (sx * cz) * sy - sz * cx,
        (sz * sx) * sy + cz * cx,
        sx * cy,
        (cz * cx) * sy + sz * sx,
        (sz * cx) * sy - sx * cz,
        cy * cx,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Looking along +Z, level, at the origin.
    const STANDS: Stance =
        Stance { at: [0.0; 3], velocity: [0.0; 3], look: [0.0; 2], axes: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], runs: false };

    #[test]
    fn it_takes_the_nearest_foe_ahead_in_plain_sight() {
        let seen = |who, z: f64, team| Seen { who, at: [0.0, 0.0, z], team };
        let all = [
            seen(Prey::Living(1), -5.0, 3),
            seen(Prey::Living(2), 4.0, 2),
            seen(Prey::Living(3), 10.0, 3),
            seen(Prey::Vehicle(4), 35.0, 3),
            seen(Prey::Living(5), 50.0, 3),
            seen(Prey::Living(6), 501.0, 3),
        ];
        let pick = |hidden: &[Prey]| seek([0.0; 3], [0.0, 0.0, 1.0], 1 << 3, all.into_iter(), |s| !hidden.contains(&s.who));
        assert_eq!(pick(&[]), Prey::Living(3));
        // 35 m to a vehicle count as 52.5.
        assert_eq!(pick(&[Prey::Living(3)]), Prey::Living(5));
        assert_eq!(pick(&[Prey::Living(3), Prey::Living(5)]), Prey::Vehicle(4));
        assert_eq!(pick(&[Prey::Living(3), Prey::Living(5), Prey::Vehicle(4)]), Prey::None);
    }

    /// One 20 m ahead: five rounds of an SMG, one every three ticks, then
    /// a pause of 20 to 40 ticks; with the magazine empty it asks for a new
    /// one, which is in after 100 - 26 ticks.
    #[test]
    fn it_fires_in_bursts_and_changes_the_magazine() {
        let smg = gun(37).unwrap();
        let target = Target { at: [0.0, 0.0, 20.0], velocity: [0.0; 3] };
        let (mut man, mut rounds) = (Gunman::default(), 7);
        let (mut shots, mut full) = (Vec::new(), None);
        for t in 0..200 {
            if man.tick() {
                full = Some(t);
                break;
            }
            let act = man.act(&smg, &mut rounds, &STANDS, &target);
            assert!(act.aim.is_some_and(|a| a.iter().all(|v| v.abs() < 0.2)), "{act:?}");
            if let Some(shot) = act.shot {
                assert!(shot.direction[2] > 0.999 && (shot.velocity[2] - 650.0).abs() < 1.0, "{shot:?}");
                assert_eq!(shot.at[2] as f32, -0.7);
                shots.push(t);
            }
            if let Some(ticks) = act.reload {
                assert_eq!((ticks, rounds), (100, 0));
                shots.push(-t);
                man.reload(ticks);
            }
        }
        assert_eq!(shots[..5], [0, 3, 6, 9, 12]);
        assert!((20..=40).contains(&(shots[5] - 12)) && shots[6] == shots[5] + 3, "{shots:?}");
        assert_eq!((shots.len(), shots[7]), (8, -(shots[6] + 3)));
        assert_eq!(full, Some(-shots[7] + 74));
        assert!(gun(33).is_none());
    }

    /// One to its side it only turns to; one out of the round's range it
    /// leaves alone.
    #[test]
    fn it_turns_before_it_fires() {
        let rifle = gun(39).unwrap();
        let side = Gunman::default().act(&rifle, &mut 30, &STANDS, &Target { at: [20.0, 0.0, 0.0], velocity: [0.0; 3] });
        assert!(side.shot.is_none() && side.aim.is_some_and(|a| a[0].abs() > 1.4), "{side:?}");
        let far = Gunman::default().act(&rifle, &mut 30, &STANDS, &Target { at: [0.0, 0.0, 330.0], velocity: [0.0; 3] });
        assert_eq!(far, Act::default());
    }
}
