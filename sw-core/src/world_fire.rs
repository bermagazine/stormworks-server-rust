//! The fires of the world (`reference/notes/damage_weapons.md` 2.8): the
//! fire manager of the scene (`scene+761416`, its tick `sub_1403FF510` in
//! the world step at 0x1404F4936, after the explosions and before the
//! meteors), not the fires of vehicles' bodies ([`crate::fire`]).
//!
//! A fire is a record of 224 bytes (`sub_140222B60`): magnitude `+0`, size
//! `+4`, the time it has been near a burning fire `+8`, the fire's and the
//! smoke's particle emitters `+16` / `+40`, its place `+64`, lit `+101`,
//! spreads `+102`, shows `+103`, explosive `+104`, gone off `+105`, the
//! magnitude it goes off at `+108`, its explosion's magnitude `+112`, the
//! vehicle it is fixed to `+132` and its frame there `+136`, and the
//! object (type 58) it belongs to `+216`. An object of type 58 makes its
//! record when it is loaded into the scene (`sub_140446830` ->
//! `sub_140441F10`) and takes the record's lit, magnitude and gone-off
//! back every tick (`sub_1404483E0`, 0x140448B3E): that is what a player
//! who joins is sent.
//!
//! The tick, for each record in order:
//!
//! * every 61st tick, the sea above its place (`sub_1401D2B30`; the
//!   compartments of the vehicles first, `sub_14039FDE0`) takes 0.1 off
//!   its magnitude;
//! * a fire of magnitude 0.2 or less that spreads catches from another
//!   that spreads and burns above 0.2 within `size * magnitude + size`
//!   of it (the product of the two such sums against the square of the
//!   distance): its time near grows by 0.0005 a tick, and reaching 1 it is
//!   lit and grows by 0.0001; with none near it dies down by 0.0001; above
//!   0.2 it grows by 0.0001 a tick, lit or not; kept within 0 and 1;
//! * a shown fire of magnitude above 0 emits fire particles
//!   (`sub_140217500` -> `sub_140214700`): `5 m` a tick are added to its
//!   emitter, which lets one particle go for each 30 it holds (taking only
//!   1 off for each), nine `rand()` a particle - so a fire draws from the
//!   C runtime's `rand` every tick it burns;
//! * an explosive fire that is lit and has not gone off smokes within 0.1
//!   of its ignition point (`sub_1402177B0` -> `sub_1402152E0`, 0.12 a
//!   tick, ten `rand()` a particle) and goes off at it: an explosion of its
//!   explosion magnitude on the scene's list (`sub_14021B4A0`, size 1, one
//!   tick: events 116 and 117 as `server.spawnExplosion`'s).
//!
//! Later in the world step (v1.15.33 `sub_140547AD0`, the host only) the
//! drops of what sprays ([`crate::spray`]) take from every lit fire; one
//! without magnitude is out, whether they did it or it died down, and a
//! fire that went out or lost more than 0.01 to them is told to everybody
//! (event 84 `sync_fire_magnitude`).
//!
//! Then the chaff clouds (`+248`, 32 bytes: a place and a strength `+24`):
//! three `rand()` each a tick for a point within 5 m of it, at which a
//! spark is emitted (`sub_140217DC0`), and the strength goes down by 1; at
//! 0 it leaves the list. A cloud is put on the list by event 118
//! `spawn_chaff` on every peer, the host's own too (`sub_1406A2AD0` case
//! 0x76: `scene+835488` there, the same `+761416 + 248`), which the host
//! sends when a launcher's chaff (object 68) has flown 30 ticks
//! (`sub_1404483E0`), at strength 360 (0x43B40000); the radars read the
//! list (`sub_1402CCBE0`, `sub_1402D7680` case 0x32; `world_sensors.md`
//! 7.3).

const IDENTITY: [f32; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// A fire of the world (`sub_140222B60`'s record).
#[derive(Debug, Clone, PartialEq)]
pub struct Fire {
    /// `+0`, 0 to 1.
    pub magnitude: f32,
    /// `+4`.
    pub size: f32,
    /// `+8`: how long a fire near it has kept it warm, 0 to 1.
    pub warmth: f32,
    /// `+64`.
    pub position: [f64; 3],
    /// `+101`.
    pub lit: bool,
    /// `+102`: takes fire from others and gives it.
    pub spreads: bool,
    /// `+103`: shows (and draws the particles' `rand()`).
    pub shows: bool,
    /// `+104`.
    pub explosive: bool,
    /// `+105`.
    pub detonated: bool,
    /// `+108`: the magnitude it goes off at.
    pub ignition: f32,
    /// `+112`.
    pub explosion: f32,
    /// `+132`: the vehicle it is fixed to, 0 for none.
    pub parent: u32,
    /// `+136`: its frame on that vehicle.
    pub local: [f32; 16],
    /// `+216`: the object it belongs to, -1 for none.
    pub object: i32,
    /// The fire particles' emitter's store (`effect+48`).
    flames: f32,
    /// The smoke's (`effect+48`).
    smoke: f32,
}

impl Default for Fire {
    /// A record as `sub_140222B60` makes it.
    fn default() -> Fire {
        Fire {
            magnitude: 0.0,
            size: 1.0,
            warmth: 0.0,
            position: [0.0; 3],
            lit: true,
            spreads: true,
            shows: true,
            explosive: false,
            detonated: false,
            ignition: 1.0,
            explosion: 1.0,
            parent: 0,
            local: IDENTITY,
            object: -1,
            flames: 0.0,
            smoke: 0.0,
        }
    }
}

/// What an object of type 58 holds of its fire (`+1308 ..`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FireObject {
    pub id: i32,
    pub position: [f64; 3],
    /// `+1308`.
    pub size: f32,
    /// `+1312`.
    pub magnitude: f32,
    /// `+1316`.
    pub lit: bool,
    /// `+1317`.
    pub explosive: bool,
    /// `+1318`.
    pub detonated: bool,
    /// `+1320`.
    pub parent: u32,
    /// `+1324`.
    pub local: [f32; 16],
    /// `+1388`.
    pub ignition: f32,
    /// `+1392`.
    pub explosion: f32,
}

impl Fire {
    /// The record an object of type 58 makes when it is loaded
    /// (`sub_140441F10`): what the object says, and lit, at least 0.20005
    /// and warm; unlit, 0 and cold.
    pub fn of_object(o: &FireObject) -> Fire {
        let mut fire = Fire {
            explosive: o.explosive,
            explosion: o.explosion,
            ignition: o.ignition,
            detonated: o.detonated,
            object: o.id,
            position: o.position,
            size: o.size,
            magnitude: o.magnitude,
            lit: o.lit,
            parent: o.parent,
            local: o.local,
            ..Fire::default()
        };
        fire.set_lit(o.lit);
        fire
    }

    /// Lit or put out (`sub_140441F10`'s end, `setFireData`'s
    /// `sub_1405AC910`).
    pub fn set_lit(&mut self, lit: bool) {
        self.lit = lit;
        if lit {
            self.magnitude = self.magnitude.max(0.200_05);
            self.warmth = 1.0;
        } else {
            self.magnitude = 0.0;
            self.warmth = 0.0;
        }
    }

    /// Whether its smoke is there (0x1404532C0, emitter `+48`): from a tenth
    /// under the magnitude it goes off at.
    pub fn smokes(&self) -> bool {
        self.explosive && self.lit && (self.detonated || self.magnitude >= self.ignition - 0.1)
    }

    /// Whether it is on fire, as `getFireData` tells it (`sub_1405ACB50`).
    pub fn burns(&self) -> bool {
        self.magnitude > 0.0
    }
}

/// A chaff cloud (`+248`, made by event 118).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Chaff {
    pub position: [f64; 3],
    /// `+24`: its strength, which is also the ticks it has left: a radar
    /// takes it while it is above 0.
    pub left: f32,
}

/// How strong an explosive fire smokes before it goes off.
pub const SMOKE: f32 = 0.60000002;

/// The strength a cloud of a launcher's chaff starts at (event 118's
/// `+40`, 0x43B40000 in `sub_1404483E0`).
pub const CHAFF_STRENGTH: f32 = 360.0;

/// A fire everybody is told of (event 84 `sync_fire_magnitude`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Told {
    pub object: i32,
    pub magnitude: f32,
    pub lit: bool,
}

/// An explosive fire that went off: an explosion for the scene's list.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detonation {
    pub position: [f64; 3],
    pub magnitude: f32,
}

/// The scene's fire manager (`scene+761416`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WorldFires {
    pub fires: Vec<Fire>,
    pub chaff: Vec<Chaff>,
    /// `+916`: 0 to 60, the sea's test when 0.
    every61: u32,
    /// `+912`: 0 to 64.
    every65: u32,
}

/// `(rand() & 0x7FFF) / 32767.0`, as the original writes it.
fn unit(rand: &mut dyn FnMut() -> u32) -> f32 {
    (rand() & 0x7FFF) as f32 / 32767.0
}

impl WorldFires {
    /// The record of an object.
    pub fn of_object(&self, object: i32) -> Option<&Fire> {
        self.fires.iter().find(|f| f.object == object)
    }

    pub fn of_object_mut(&mut self, object: i32) -> Option<&mut Fire> {
        self.fires.iter_mut().find(|f| f.object == object)
    }

    /// The object's record goes with it.
    pub fn remove_object(&mut self, object: i32) {
        self.fires.retain(|f| f.object != object);
    }

    /// One tick (`sub_1403FF510`). `sea` is the height of the water above
    /// a place (the ocean's, `sub_1401D2B30`), `rand` the C runtime's.
    pub fn tick(&mut self, sea: &dyn Fn([f64; 3]) -> f64, rand: &mut dyn FnMut() -> u32) -> Vec<Detonation> {
        self.every61 += 1;
        if self.every61 > 60 {
            self.every61 = 0;
        }
        self.every65 += 1;
        if self.every65 > 64 {
            self.every65 = 0;
        }
        let mut out = Vec::new();
        for i in 0..self.fires.len() {
            if self.every61 == 0 && sea(self.fires[i].position) > self.fires[i].position[1] {
                self.fires[i].magnitude -= 0.1;
            }
            let me = &self.fires[i];
            if me.magnitude <= 0.2 && me.spreads {
                let near = self.fires.iter().enumerate().any(|(j, other)| {
                    if j == i || !(other.magnitude > 0.2) || !other.spreads {
                        return false;
                    }
                    let d = [0, 1, 2].map(|k| other.position[k] - me.position[k]);
                    let distance = d[1] * d[1] + d[0] * d[0] + d[2] * d[2];
                    // `(o.size * o.magnitude + me.size)` twice, as written
                    // (0x1403FF8D5).
                    let reach = (other.size * other.magnitude + me.size) * (other.size * other.magnitude + me.size);
                    f64::from(reach) > distance
                });
                let me = &mut self.fires[i];
                if near {
                    me.warmth = (me.warmth + 0.000_5).clamp(0.0, 1.0);
                    if me.warmth >= 1.0 {
                        me.lit = true;
                        me.magnitude += 0.000_1;
                    }
                } else {
                    me.magnitude -= 0.000_1;
                }
            } else {
                self.fires[i].magnitude += 0.000_1;
            }
            let me = &mut self.fires[i];
            me.magnitude = me.magnitude.max(0.0).min(1.0);
            if me.magnitude > 0.0 && me.shows {
                me.flames = emit_flames(me.flames, me.magnitude, rand);
            }
            if me.explosive && me.lit && !me.detonated {
                if me.magnitude >= me.ignition - 0.1 {
                    me.smoke = emit_smoke(me.smoke, SMOKE, rand);
                }
                if me.magnitude >= me.ignition {
                    me.detonated = true;
                    out.push(Detonation { position: me.position, magnitude: me.explosion });
                }
            }
        }
        // The chaff clouds.
        let mut k = 0;
        while k < self.chaff.len() {
            // z, y, x within 5 m (0x1403FFC8B..): where the spark is
            // emitted (`sub_140217DC0`, which draws more - not ported).
            for _ in 0..3 {
                let _ = unit(rand) * 10.0 - 5.0;
            }
            self.chaff[k].left -= 1.0;
            if self.chaff[k].left > 0.0 {
                k += 1;
            } else {
                self.chaff.remove(k);
            }
        }
        out
    }
}

impl WorldFires {
    /// The drops against the lit fires (v1.15.33 `sub_140547AD0` after the
    /// manager's tick; the host only). `spray` lets every system of drops
    /// take from a fire ([`crate::spray::Sprays::douse`]). Which fires
    /// everybody is told of: those now without magnitude, which are out,
    /// and those that lost more than 0.01.
    pub fn douse(&mut self, spray: &mut dyn FnMut(&mut Fire)) -> Vec<Told> {
        let mut told = Vec::new();
        for fire in self.fires.iter_mut().filter(|f| f.lit) {
            let before = fire.magnitude;
            spray(fire);
            if fire.magnitude > 0.0 {
                if f64::from(fire.magnitude - before).abs() <= 0.009_999_999_8 {
                    continue;
                }
            } else {
                fire.lit = false;
            }
            told.push(Told { object: fire.object, magnitude: fire.magnitude, lit: fire.lit });
        }
        told
    }
}

/// The fire particles of a tick (`sub_140214700` with the magnitude, a
/// spread of 0.1 and not forced): the emitter's store after it.
fn emit_flames(store: f32, magnitude: f32, rand: &mut dyn FnMut() -> u32) -> f32 {
    let m = if magnitude > 0.0 { magnitude.min(1.0) } else { 0.0 };
    let v = m * 5.0 + store;
    let n = (v as i32 as u32) / 30;
    let store = v - n as i32 as f32;
    for _ in 0..n {
        // The place, the speed, the life, two shades.
        for _ in 0..9 {
            rand();
        }
    }
    store
}

/// The smoke particles of a tick (`sub_1402152E0`, `a6` the density).
fn emit_smoke(store: f32, density: f32, rand: &mut dyn FnMut() -> u32) -> f32 {
    let d = density.max(0.0).min(1.0);
    if !(d > 0.0) {
        return store;
    }
    let v = d * 0.2 + store;
    let n = v as i32;
    let store = v - n as f32;
    for _ in 0..n.max(0) {
        for _ in 0..10 {
            rand();
        }
    }
    store
}

#[cfg(test)]
mod tests;
