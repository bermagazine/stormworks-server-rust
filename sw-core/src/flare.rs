//! The burning of a flare (`c_particle_effect_flare_object`): the hand
//! flare (object 57), a flare gun's flare (62 with a smoke cartridge, 63
//! without) and what the wind and the air do to its body meanwhile.
//!
//! Read in v1.15.33: the record's constructor `sub_1402737B0`, its tick
//! `sub_1402732A0` (from the object's tick `sub_1404962A0`, after the water
//! on its movable `sub_1404591E0`), the end of the object's own tick
//! `sub_14049BFF0`. A chaff cartridge (68) and a glowstick (71) have no
//! such record.

use crate::flight::air::air;

/// The states (`rec+0`, the object's `+276`).
pub const UNLIT: u32 = 1;
pub const FUSE: u32 = 2;
pub const BURNS: u32 = 3;
pub const OUT: u32 = 4;
pub const GONE: u32 = 5;

/// What a tick takes off each time, in seconds.
const TICK: f32 = 0.016659999;
/// How long a burnt out flare stays (`rec+72`).
const STAYS: f32 = 30.0;

/// The record, `rec` in what follows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Burn {
    pub state: u32,
    /// `+61`.
    parachute: bool,
    /// `+64`, `+68`, `+72`: until it lights, until it is out, until it
    /// goes.
    pub fuse: f32,
    pub burn: f32,
    pub stays: f32,
}

/// What a tick asks of the body: the forces for the step that follows, at
/// its centre, whether it is roused, and its damping.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Drift {
    pub push: [f32; 3],
    pub rouse: bool,
    pub damping: (f32, f32),
}

impl Burn {
    /// A new record. `cartridge` is type 62's (`a10`): a fuse half as long
    /// under its parachute and a fifth of the burning time. `rand` is the
    /// CRT's `rand()`.
    pub fn new(state: u32, smoke: bool, parachute: bool, cartridge: bool, mut rand: impl FnMut() -> u32) -> Burn {
        let mut about = |v: f32| (rand() & 0x7FFF) as f32 / 32767.0 * (v * 0.2) + v;
        let mut burn = about(if smoke { 300.0 } else { 180.0 });
        let fuse = about(match (parachute, cartridge) {
            (true, true) => 2.0,
            (true, false) => 4.0,
            (false, _) => 0.2,
        });
        if cartridge {
            burn *= 0.2;
        }
        Burn { state, parachute, fuse, burn, stays: STAYS }
    }

    /// How much it smokes this tick, before [`Burn::tick`]: what its effect
    /// has at `+148` (`sub_14026A9D0`), by which it warms the place around
    /// it.
    pub fn smoke(&self) -> f32 {
        match self.state {
            FUSE => 0.0099999998,
            BURNS => (self.burn * 0.5).min(1.0),
            _ => 0.0,
        }
    }

    /// One tick at the height `y` in the wind `wind`.
    pub fn tick(&mut self, y: f64, wind: [f32; 3]) -> Drift {
        let thick = air(y);
        let rouse = matches!(self.state, FUSE | BURNS);
        let mut drift = Drift { push: if rouse { wind.map(|w| w * 0.2) } else { [0.0; 3] }, rouse, damping: (thick * 0.2, 0.050000001) };
        match self.state {
            FUSE => {
                self.fuse -= TICK;
                if self.fuse <= 0.0 {
                    self.state = BURNS;
                }
            }
            BURNS => {
                if self.parachute {
                    drift.damping.0 = thick * 0.98000002;
                    for (p, w) in drift.push.iter_mut().zip(wind) {
                        *p += w * 5.0;
                    }
                }
                self.burn -= TICK;
                if self.burn <= 0.0 {
                    self.state = OUT;
                }
            }
            OUT => {
                self.stays -= TICK;
                if self.stays <= 0.0 {
                    self.state = GONE;
                }
            }
            _ => {}
        }
        drift
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Ticks until the state after `from` is reached.
    fn lasts(b: &mut Burn, from: u32) -> u32 {
        let mut n = 0;
        while b.state == from {
            b.tick(0.0, [0.0; 3]);
            n += 1;
        }
        n
    }

    #[test]
    fn a_flare_lights_burns_out_and_goes() {
        // The shortest of each: rand() = 0.
        let mut b = Burn::new(FUSE, false, false, false, || 0);
        assert_eq!((b.burn, b.fuse, b.stays), (180.0, 0.2, 30.0));
        assert_eq!(lasts(&mut b, FUSE), 13);
        let burn = lasts(&mut b, BURNS);
        assert!((10800..10810).contains(&burn), "{burn}");
        let stays = lasts(&mut b, OUT);
        assert!((1800..1802).contains(&stays), "{stays}");
        assert_eq!(b.state, GONE);
        // The longest, with smoke and a parachute.
        let b = Burn::new(FUSE, true, true, false, || 0xFFFF);
        assert_eq!((b.burn, b.fuse), (360.0, 4.8));
        // A smoke cartridge of a flare gun.
        let b = Burn::new(FUSE, true, true, true, || 0);
        assert_eq!((b.burn, b.fuse), (60.0, 2.0));
        // Unlit, it waits.
        let mut b = Burn::new(UNLIT, false, false, false, || 0);
        assert!(!b.tick(0.0, [1.0; 3]).rouse);
        assert_eq!((b.state, b.fuse), (UNLIT, 0.2));
    }

    #[test]
    fn a_parachute_opens_when_the_flare_lights() {
        let mut b = Burn::new(FUSE, false, true, false, || 0);
        let d = b.tick(0.0, [10.0, 0.0, -5.0]);
        assert_eq!((d.push, d.rouse, d.damping), ([2.0, 0.0, -1.0], true, (0.2, 0.050000001)));
        while b.state == FUSE {
            b.tick(0.0, [0.0; 3]);
        }
        let d = b.tick(0.0, [10.0, 0.0, -5.0]);
        assert_eq!((d.push, d.damping.0), ([52.0, 0.0, -26.0], 0.98000002));
        let high = b.tick(10_000.0, [0.0; 3]);
        assert!((high.damping.0 - 0.98 * air(10_000.0)).abs() < 1e-6);
    }
}
