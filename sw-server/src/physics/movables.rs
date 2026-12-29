//! The loose objects the host keeps as physics bodies
//! (`sw_core::movable`, `space::movables`): its own casings (object 64),
//! dropped items (65), bombs (66, `bombs`), grenades (67), hand flares (57),
//! a flare launcher's flares (62, 63) and chaff (68), glowsticks (71),
//! pieces of coal and ore, loot crates and the props
//! (v1.15.33 `sub_14049A440`). Each tick before the
//! step the water acts on them (`sub_140405430`); after it the objects are
//! where their bodies are, which is what joiners are sent (`add_object`)
//! and what event 80 `sync_object_physics` tells (its 64-byte state,
//! `sub_14014DDB0`).
//!
//! A body needs the ground under it: an object on a tile whose ground is
//! not in the space yet asks for it (`physics::ground_ahead`) and gets its
//! body when it is made, staying where it is until then. The original's
//! tiles are all there before its objects are loaded. A bomb needs what it
//! hangs on instead ([`Physics::can_hang`]).
//!
//! Not given bodies here: the objects of a recorded world until one is
//! picked up (`session::carrying`).

use sw_core::flare::{self, Burn};
use sw_core::hash::IdMap;
use sw_core::movable::{self, Shape, Wet};
use sw_core::space::BodyId;
use sw_proto::object::{Body as ObjectBody, Object};

use super::by_id::{ById, Numbered};
use super::{bombs, Physics};
use crate::sensing::{SonarBody, BOXES, CYLINDERS};
use crate::vehicle::Vehicle;

/// A loose object's movable.
#[derive(Debug, Clone)]
pub(super) struct Loose {
    /// The object's id and type.
    pub(super) id: u32,
    object_type: u32,
    /// The movable type.
    kind: u32,
    pub(super) body: BodyId,
    shape: Shape,
    pub(super) wet: Wet,
    /// `+624`: what it loses of its speed, for the float and the hook of a
    /// line (`super::angling`); 0 for the others.
    pub(super) drag: f32,
    /// The body a bomb's constraint (`+944`) holds it to.
    pub(super) held: Option<BodyId>,
    /// A flare's burning; `None` for what is none, and before its first
    /// tick.
    burn: Option<Burn>,
}

impl Numbered for Loose {
    fn number(&self) -> u32 {
        self.id
    }
}

#[derive(Debug, Default)]
pub(crate) struct Movables {
    pub(super) list: ById<Loose>,
    /// The flares that smoke, as their last tick left them.
    smokes: Vec<sw_core::hazards::Smoke>,
}

impl Movables {
    /// The body, the movable type and the mass of an object that has one.
    pub(super) fn body_of(&self, id: u32) -> Option<(BodyId, u32, f32)> {
        self.list.of(id).map(|l| (l.body, l.kind, l.shape.mass))
    }
}

impl Movables {
    /// Their bodies as a sonar's ping meets them: a box, but type 163 a
    /// cylinder.
    pub(super) fn sonar_bodies(&self, lists: &mut [Vec<SonarBody>; 6]) {
        for l in self.list.iter() {
            lists[if l.kind == 163 { CYLINDERS } else { BOXES }].push(SonarBody::Other(l.body));
        }
    }
}

/// The movable type an object of the host's gets, when it gets one
/// (`sub_140446830`).
pub(crate) fn movable_of(object: &Object) -> Option<u32> {
    match &object.body {
        ObjectBody::Cartridge { cartridge_type, spent } => Some(movable::of_casing(*cartridge_type, *spent)),
        ObjectBody::Item(item) if item.item == PIECE => Some(movable::of_piece(item.uses)),
        ObjectBody::Item(item) => Some(movable::of_item(item.item, item.uses as i32)),
        ObjectBody::Loot { loot_type } => Some(movable::of_loot(*loot_type)),
        ObjectBody::Other(67) => Some(movable::GRENADE),
        // The chaff: a movable of type 53 at scale 1 with the object's
        // velocity (`sub_140446830` case 68 -> `sub_140441C80`).
        ObjectBody::Other(68) => Some(movable::CHAFF),
        ObjectBody::Other(74) => Some(super::angling::FLOAT),
        ObjectBody::Other(75) => Some(super::angling::HOOK),
        // The flares, and the glowstick (cases 57, 62, 63 and 71).
        ObjectBody::Other(57) => Some(movable::FLARE),
        ObjectBody::Other(62) => Some(movable::FLARE_CARTRIDGE),
        ObjectBody::Other(63) => Some(movable::CHAFF),
        ObjectBody::Other(71) => Some(movable::GLOWSTICK),
        ObjectBody::Bomb { .. } => Some(movable::BOMB),
        // Ore (69): its item's `uses` say of what, and this block of the
        // object is not written for its type.
        ObjectBody::Other(69) => Some(movable::of_piece(0)),
        // A fire has none.
        ObjectBody::Other(58) => None,
        ObjectBody::Other(kind) => Some(movable::of_prop(*kind)),
        _ => None,
    }
}

/// The item a piece of coal or ore is.
const PIECE: u32 = 28;

/// Whether the host keeps a movable for an object.
pub(crate) fn has_movable(object: &Object) -> bool {
    movable_of(object).is_some()
}

/// Event 80's blob of a loose object ([`Physics::movable_blob`]) as its
/// place, the game's 4x4, and its velocity.
pub(crate) fn read_movable_blob(data: &[u8]) -> Option<([f64; 16], [f32; 3])> {
    let mut r = sw_proto::Reader::new(data);
    let mut at = [0.0; 3];
    for v in &mut at {
        *v = r.f64()?;
    }
    let mut f = [0.0f32; 7];
    for v in &mut f {
        *v = r.f32()?;
    }
    let [x, y, z, w, vx, vy, vz] = f;
    let turn = [x, y, z, w].map(f64::from);
    Some((matrix_of(at, turn), [vx, vy, vz]))
}

/// Whether a body can be put at `at`: a number on every axis, within what
/// the physics library can add and square without losing its numbers (far
/// past the world's edge; the original looks for NaN only). Every place a
/// client states is held to it.
pub(crate) fn placeable(at: [f64; 3]) -> bool {
    at.iter().all(|v| v.abs() < 1e9)
}

/// Whether something may be let go at this speed: no number, or one that has
/// it at the end of all numbers in a while, is refused (the fastest things
/// in the game do some 10 km/s).
pub(crate) fn throwable(velocity: [f32; 3]) -> bool {
    velocity.iter().all(|v| v.abs() < 1e6)
}

/// Whether a matrix a client states is one a body can have.
pub(crate) fn placeable_as(m: &[f64; 16]) -> bool {
    m[..12].iter().all(|v| v.abs() < 10.0) && placeable([m[12], m[13], m[14]])
}

/// The scale an object's movable is made at: 1 for a dropped item, the
/// flares, the chaff and the glowstick, the object's `movable_scale` for
/// the others.
fn scale_of(object: &Object) -> f32 {
    match &object.body {
        ObjectBody::Item(item) if item.item != PIECE => 1.0,
        ObjectBody::Other(57 | 62 | 63 | 68 | 71 | 74 | 75) => 1.0,
        _ => object.movable_scale,
    }
}

/// The game's 4x4 (rows: the axes, then the place) as a place and a turn
/// (x, y, z, w).
pub(crate) fn pose_of(m: &[f64; 16]) -> ([f64; 3], [f64; 4]) {
    let rows = [0, 1, 2].map(|r| [m[r * 4], m[r * 4 + 1], m[r * 4 + 2]]);
    ([m[12], m[13], m[14]], movable::turn_of_rows(rows))
}

/// A place and a turn as the game's 4x4.
pub(crate) fn matrix_of(at: [f64; 3], q: [f64; 4]) -> [f64; 16] {
    let rows = movable::rows_of_turn(q);
    let mut m = [0.0; 16];
    for (r, v) in rows.iter().enumerate() {
        m[r * 4..r * 4 + 3].copy_from_slice(v);
    }
    m[12..15].copy_from_slice(&at);
    m[15] = 1.0;
    m
}

impl Physics {
    /// The host's loose objects now: each new one that gets a movable gets
    /// its body where it is, moving at its `movable_velocity`; one no
    /// longer there loses it.
    pub(crate) fn keep_movables(&mut self, objects: &[Object]) {
        let mut there = 0;
        for object in objects {
            let id = object.id as u32;
            if self.movables.list.place(id).is_some() {
                there += 1;
                continue;
            }
            let Some(kind) = movable_of(object) else { continue };
            // A client says where what it throws is, and how fast.
            if !(object.transform.iter().all(|v| v.is_finite()) && placeable(object.position()) && object.movable_velocity.iter().all(|v| v.is_finite())) {
                continue;
            }
            let (at, turn) = pose_of(&object.transform);
            // A turn that is no number would spoil the world.
            if !turn.iter().all(|v| v.is_finite()) {
                continue;
            }
            let ready = match &object.body {
                ObjectBody::Bomb { bomb, .. } => self.can_hang(bomb, objects),
                _ => self.ground_ready(at),
            };
            if !ready {
                continue;
            }
            let (body, shape) = self.space.add_movable(kind, scale_of(object), at, turn, object.movable_velocity);
            self.movables.list.push(Loose { id, object_type: object.kind(), kind, body, shape, wet: Wet::default(), drag: 0.0, held: None, burn: None });
            if let ObjectBody::Bomb { bomb, .. } = &object.body {
                self.space.set_movable_flags(body, bombs::flags_of(bomb));
            }
            there += 1;
        }
        if there == self.movables.list.len() {
            return;
        }
        // Some are gone.
        let here: IdMap<()> = objects.iter().map(|o| (o.id as u32, ())).collect();
        let space = &mut self.space;
        self.movables.list.retain(|l| {
            let keep = here.contains_key(&l.id);
            if !keep {
                space.remove(l.body);
            }
            keep
        });
    }

    /// The ground under the loose objects that move, as they come near a
    /// tile whose ground is not in the space ([`Physics::want_ground`] does
    /// it for the vehicles).
    pub(super) fn ground_for_movables(&mut self) {
        let moving: Vec<[f64; 3]> = self.movables.list.iter().filter_map(|l| self.space.frame(l.body)).filter(|f| !f.asleep).map(|f| f.centre).collect();
        for at in moving {
            self.ground_ready(at);
        }
    }

    /// Puts a loose object or a drill rod elsewhere, its turn, speed and
    /// spin kept (event 86 on the host's copy, v1.15.33 `sub_140650BE0`:
    /// event_set_transform).
    pub(crate) fn place_movable(&mut self, id: u32, at: [f64; 3]) {
        if !placeable(at) {
            return;
        }
        let rod = || self.rods().iter().find(|r| r.id == id).map(|r| r.body);
        let Some(body) = self.movables.list.of(id).map(|l| l.body).or_else(rod) else { return };
        let Some((_, turn)) = self.space.pose64(body) else { return };
        self.space.set_pose(body, at, turn);
    }

    /// The water on every movable, before the step (`sub_140405430`,
    /// v1.15.33 `sub_1404591E0`): in a closed compartment of a vehicle that
    /// one's, else the sea's.
    pub(crate) fn movables_tick(&mut self, vehicles: &[Vehicle]) {
        if self.movables.list.is_empty() {
            return;
        }
        let rooms = self.rooms(vehicles);
        for l in self.movables.list.iter_mut() {
            let within = |at| rooms.around(vehicles, at, at).map(|room| (room.height, room.flow));
            self.space.movable_tick(l.body, l.kind, l.shape, l.drag, &mut l.wet, within);
        }
    }

    pub(super) fn movable_body(&self, id: u32) -> Option<BodyId> {
        self.movables.list.of(id).map(|l| l.body)
    }

    /// The flares' tick (`sub_1402732A0`, after the water's): the wind and
    /// the air on each, and how it burns, which its object is told
    /// (`flare_state`). Returns the flares that are over: their objects go
    /// (the end of `sub_14049BFF0`). `rand` is the server's `rand()`, taken
    /// when a flare's record is made.
    pub(crate) fn flares_tick(&mut self, objects: &mut [Object], rand: &mut dyn FnMut() -> u32) -> Vec<u32> {
        let mut over = Vec::new();
        self.movables.smokes.clear();
        for object in objects.iter_mut().filter(|o| matches!(o.kind(), 57 | 62 | 63)) {
            let Some(l) = self.movables.list.of_mut(object.id as u32) else { continue };
            let burn = l.burn.get_or_insert_with(|| {
                // A hand flare's are constants whatever its object says
                // (v1.15.33 `sub_14049A440` case 57): smoke, no parachute.
                let (smoke, parachute) = if l.object_type == 57 { (true, false) } else { (object.flare_smoke, object.flare_parachute) };
                Burn::new(object.flare_state, smoke, parachute, l.object_type == 62, &mut *rand)
            });
            let Some(at) = self.space.mass_centre(l.body) else { continue };
            let strength = burn.smoke();
            if strength > 0.0 {
                self.movables.smokes.push(sw_core::hazards::Smoke { at, strength });
            }
            let drift = burn.tick(at[1], self.board.weather.wind_at(at));
            if drift.rouse {
                self.space.push(l.body, drift.push.map(f64::from), at, sw_core::space::Wake::Always);
            }
            self.space.set_movable_damping(l.body, drift.damping.0, drift.damping.1);
            // An unlit one is lit by its object's state.
            if object.flare_state == flare::FUSE && burn.state == flare::UNLIT {
                burn.state = flare::FUSE;
            }
            object.flare_state = burn.state;
            if burn.state == flare::GONE {
                over.push(l.id);
            }
        }
        over
    }

    /// The flares that smoke, as their last tick left them.
    pub(crate) fn smokes(&self) -> &[sw_core::hazards::Smoke] {
        &self.movables.smokes
    }

    /// Where a loose object's body is now, as the game's 4x4, and its
    /// velocity and spin (`f32`, as its wrapper keeps them).
    pub(crate) fn movable_state(&self, id: u32) -> Option<([f64; 16], [f32; 3], [f32; 3])> {
        let l = self.movables.list.of(id)?;
        let (at, turn) = self.space.pose64(l.body)?;
        let f = self.space.frame(l.body)?;
        Some((matrix_of(at, turn), f.velocity.map(|v| v as f32), f.spin.map(|v| v as f32)))
    }

    /// A loose object's body at a place at once (`sub_140107E50`).
    pub(crate) fn put_movable(&mut self, id: u32, at: &[f64; 16]) {
        if !placeable([at[12], at[13], at[14]]) {
            return;
        }
        if let Some(body) = self.movables.list.of(id).map(|l| l.body) {
            self.space.place_ragdoll_bone(body, at);
        }
    }

    /// Event 80's blob for a loose object (`sub_1404E9220`, `H[3]`): one
    /// rigid-body state, `sub_14014DDB0`: the place (3 x `f64`), the turn
    /// (4 x `f32`, x y z w), the velocity and the spin (3 x `f32` each).
    pub(crate) fn movable_blob(&self, id: u32) -> Option<Vec<u8>> {
        let l = self.movables.list.of(id)?;
        let (at, turn) = self.space.pose64(l.body)?;
        let f = self.space.frame(l.body)?;
        let mut blob = Vec::with_capacity(64);
        for v in at {
            blob.extend(v.to_le_bytes());
        }
        for v in turn {
            blob.extend((v as f32).to_le_bytes());
        }
        for v in f.velocity.into_iter().chain(f.spin) {
            blob.extend((v as f32).to_le_bytes());
        }
        Some(blob)
    }

    /// The loose object a body is, with its type.
    pub(crate) fn movable_of_body(&self, body: BodyId) -> Option<(u32, u32)> {
        self.movables.list.iter().find(|l| l.body == body).map(|l| (l.id, l.object_type))
    }

    /// The ids of the loose objects with bodies, in their order.
    pub(crate) fn movable_ids(&self) -> Vec<u32> {
        self.movables.list.iter().map(|l| l.id).collect()
    }

    /// A loose object's centre and mass, for a blast.
    pub(crate) fn movable_at(&self, id: u32) -> Option<([f64; 3], f32)> {
        let l = self.movables.list.of(id)?;
        Some((self.space.frame(l.body)?.centre, l.shape.mass))
    }

    /// A force on a loose object's body for the next step at a point of
    /// its box, `on` in parts of its half extents.
    pub(crate) fn throw_movable(&mut self, id: u32, force: [f32; 3], on: [f32; 3]) {
        let Some(l) = self.movables.list.iter().find(|l| l.id == id) else { return };
        let Some(f) = self.space.frame(l.body) else { return };
        let at = [0, 1, 2].map(|k| f.centre[k] + f64::from(on[k] * l.shape.size[k] * 0.5));
        self.space.push(l.body, force.map(f64::from), at, sw_core::space::Wake::Always);
    }

    /// A force on a loose object's body for the next step, at a world
    /// point (`sub_1400F7C60`, rousing it).
    pub(crate) fn push_movable(&mut self, id: u32, force: [f32; 3], at: [f64; 3]) {
        let Some(l) = self.movables.list.of(id) else { return };
        self.space.push(l.body, force.map(f64::from), at, sw_core::space::Wake::Always);
    }
}

#[cfg(test)]
mod tests {
    use super::super::Physics;
    use sw_proto::object::{Body as ObjectBody, Object};

    fn unturned(at: [f64; 3]) -> [f64; 16] {
        super::matrix_of(at, [0.0, 0.0, 0.0, 1.0])
    }

    /// Under Bullet: a hand flare falls, lights after its fuse and burns
    /// out; one with a parachute falls slowly once it is lit (at 3 km the
    /// air lets it fall at 10 / -ln(1 - 0.98 * 0.69) m/s, about 9).
    #[test]
    fn flares_fall_burn_and_go() {
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            let flare = |id, kind, parachute| Object { flare_state: 2, flare_parachute: parachute, ..Object::new(id, ObjectBody::Other(kind), unturned([id as f64 * 5.0, 3000.0, 0.0])) };
            // A hand flare has no parachute, whatever its object says.
            let mut loose = vec![flare(1, 57, true), flare(2, 62, true), Object::new(3, ObjectBody::Other(71), unturned([20.0, 3000.0, 0.0]))];
            let mut tick = |loose: &mut Vec<Object>| {
                physics.keep_movables(loose);
                physics.movables_tick(&[]);
                let over = physics.flares_tick(loose, &mut || 0);
                physics.step(&mut [], 1);
                let falls: Vec<f32> = [1, 2, 3].iter().map(|id| physics.movable_state(*id).map_or(f32::NAN, |s| s.1[1])).collect();
                (over, falls)
            };
            let mut seen = Vec::new();
            for _ in 0..600 {
                let (over, falls) = tick(&mut loose);
                assert!(over.is_empty());
                seen.push((loose[0].flare_state, loose[1].flare_state, falls));
            }
            assert_eq!((seen[11].0, seen[12].0), (2, 3), "0.2 s of fuse");
            assert_eq!((seen[119].1, seen[120].1), (2, 3), "2 s under a parachute");
            let f = &seen[599].2;
            println!("flares: falling at {f:?} after 10 s");
            assert!(f[0] < -25.0, "the hand flare: {f:?}");
            assert!(f[1] > -11.0 && f[1] < -7.0, "the parachute in the thin air: {f:?}");
            assert!(f[2] < -60.0, "the glowstick has no damping: {f:?}");
            // 60 s less than what has passed, 30 s more, and it goes.
            let mut left = 0;
            while tick(&mut loose).0 != [2] {
                left += 1;
                assert!(left < 6000);
            }
            assert_eq!((loose[0].flare_state, loose[1].flare_state), (3, 5));
            assert!((4900..5050).contains(&left), "{left}");
        });
    }

    /// How the original's fell from 400 m, let go at 1 m/s along z in calm
    /// air (v1.15.33, 2026-12-28): a glowstick with nothing to hold it, a
    /// flare of a gun and a hand flare in the air's damping. The hand
    /// flare's way along z had a little of the wind in it and is not looked
    /// at.
    #[test]
    fn flares_and_glowsticks_fall_as_the_originals() {
        use sw_core::space::{with_backend, Backend};
        // Metres fallen, 20 ticks apart.
        let stick = [0.0138, 0.7404, 2.5705, 5.5044, 9.5419, 14.6833, 20.9285, 28.2777, 36.7311, 46.2887];
        let flare = [0.0065, 0.6609, 2.3371, 4.9654, 8.4811, 12.8236, 17.9365, 23.7671, 30.2663, 37.3881];
        with_backend(Backend::Bullet, || {
            for (kind, first, seen) in [(71, 3, stick), (63, 2, flare), (57, 2, flare)] {
                let mut physics = Physics::new(None, Vec::new());
                let mut let_go = Object { flare_state: 2, ..Object::new(1, ObjectBody::Other(kind), unturned([0.0, 399.946, 0.0])) };
                let_go.movable_velocity = [0.0, 0.0, 1.0];
                let mut loose = vec![let_go];
                let mut fell = Vec::new();
                for tick in 1..=first + 180 {
                    physics.keep_movables(&loose);
                    physics.movables_tick(&[]);
                    physics.flares_tick(&mut loose, &mut || 0);
                    physics.step(&mut [], tick);
                    if tick % 20 == first {
                        fell.push(399.946 - physics.movable_state(1).unwrap().0[13]);
                    }
                }
                println!("flares: {kind} fell {fell:.4?}");
                assert_eq!(fell.len(), seen.len());
                for (f, s) in fell.iter().zip(seen) {
                    assert!((f - s).abs() < 0.002 + 0.002 * s, "{kind}: {f} for {s}");
                }
            }
        });
    }

    /// Under Bullet: a grenade let go 3 m above a calm sea falls into it
    /// and is held up by the water's push (`sub_140405430`: up to `0.3 m`
    /// times 60 while it moves through the water), staying near the
    /// surface instead of sinking to the floor; a projectile's ray meets its
    /// box (group 33) and a blast's overlap finds it; once gone, so is its
    /// body.
    #[test]
    fn a_grenade_falls_into_the_sea_and_floats() {
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            let mut m = [0.0f64; 16];
            m[0] = 1.0;
            m[5] = 1.0;
            m[10] = 1.0;
            m[15] = 1.0;
            m[13] = 3.0;
            let grenade = Object::new(9, ObjectBody::Other(67), m);
            let loose = vec![grenade];
            physics.keep_movables(&loose);
            let (_, mass) = physics.movable_at(9).unwrap();
            assert_eq!(mass, 25.0);
            let mut lowest = f64::MAX;
            for _ in 0..900 {
                physics.keep_movables(&loose);
                physics.movables_tick(&[]);
                physics.step(&mut [], 1);
                let (t, _, _) = physics.movable_state(9).unwrap();
                lowest = lowest.min(t[13]);
            }
            let (t, _, _) = physics.movable_state(9).unwrap();
            println!("movables: grenade lowest {lowest:.3}, at the end {:.3}", t[13]);
            assert!(lowest < 0.0 && lowest > -5.0, "{lowest}");
            assert!(t[13].abs() < 1.0, "{t:?}");
            let blob = physics.movable_blob(9).unwrap();
            assert_eq!(blob.len(), 64);
            let at = [t[12], t[13], t[14]];
            let rays = physics.space.ray_all([at[0] - 5.0, at[1], at[2]], [at[0] + 5.0, at[1], at[2]], 127, 3215);
            assert!(rays.iter().any(|h| h.body.and_then(|b| physics.movable_of_body(b)) == Some((9, 67))), "{rays:?}");
            let met = physics.space.sphere_overlaps(at, 2.0, 127, 255);
            assert!(met.iter().flatten().any(|b| physics.movable_of_body(*b) == Some((9, 67))));
            physics.keep_movables(&[]);
            assert!(physics.movable_at(9).is_none());
        });
    }

    /// Under Bullet: a grenade in a closed box five metres under the sea
    /// falls through the box's own water (`sub_1403F3700`), none in a dry
    /// one; the sea holds it back outside.
    #[test]
    fn a_grenade_in_a_closed_hull_has_the_hulls_water() {
        use sw_core::definition::{Catalog, ComponentDefinition, Surface, Voxel};
        use sw_core::space::{with_backend, Backend};
        let mut catalog = Catalog::default();
        catalog.insert("01_block", ComponentDefinition { mass: 1.0, voxels: vec![Voxel { position: [0; 3], flags: 1, shape: 0 }], buoyancy: Surface::squares([0; 3]), ..Default::default() });
        let shell: String = (0..13 * 13 * 13)
            .map(|i| [i % 13 - 6, i / 13 % 13 - 6, i / 169 - 6])
            .filter(|c: &[i32; 3]| c.iter().any(|v| v.abs() == 6))
            .map(|[x, y, z]| format!("<c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>"))
            .collect();
        let text = format!("<vehicle is_static=\"true\"><bodies><body unique_id=\"1\"><components>{shell}</components></body></bodies></vehicle>");
        // How far under water it is, and how fast it falls after 0.2 s.
        let mut fall = |aside: f64, full: f32| {
            with_backend(Backend::Bullet, || {
                let mut definition = crate::vehicle::Definition::parse(&text, Some(&mut catalog)).unwrap();
                let logic = definition.logic.take();
                let mut vehicles = [super::Vehicle { definition, logic, ..crate::vehicle::tests::small(1) }];
                vehicles[0].transform.pos = [0.0, -5.0, 0.0];
                let room = &mut vehicles[0].logic.as_mut().unwrap().drive_mut().fluids.compartments[0].v;
                room.vol[sw_core::fluid::SEA_WATER] = room.cap * full;
                room.recount();
                let mut physics = Physics::new(None, Vec::new());
                assert!(physics.add(&mut vehicles[0]));
                let loose = [Object::new(9, ObjectBody::Other(67), unturned([aside, -4.6, 0.0]))];
                for tick in 1..=12 {
                    physics.keep_movables(&loose);
                    physics.movables_tick(&vehicles);
                    physics.step(&mut vehicles, tick);
                }
                (physics.movables.list.of(9).unwrap().wet.submerged, physics.movable_state(9).unwrap().1[1])
            })
        };
        let (dry, wet, sea) = (fall(0.0, 0.0), fall(0.0, 0.99), fall(10.0, 0.0));
        println!("movables: in a dry hull {dry:?}, in a full one {wet:?}, in the sea {sea:?}");
        assert!(dry.0 == 0.0 && dry.1 < -1.95, "{dry:?}");
        assert!(wet.0 == 1.0 && sea.0 == 1.0, "{wet:?} {sea:?}");
        assert!(sea.1 > dry.1 + 0.3 && (wet.1 - sea.1).abs() < 0.01, "{dry:?} {wet:?} {sea:?}");
    }

    /// What a client says of what it throws may be no number or past every
    /// world: that gets no body, and nothing else is troubled by it.
    #[test]
    fn a_grenade_thrown_from_nowhere_has_no_body() {
        use sw_core::space::{with_backend, Backend};
        with_backend(Backend::Bullet, || {
            let mut physics = Physics::new(None, Vec::new());
            let at = |x: f64| std::array::from_fn(|i| if i == 12 { x } else { [1.0, 0.0, 0.0, 0.0, 0.0][i % 5] });
            let mut loose: Vec<Object> = [0.0, f64::NAN, f64::INFINITY, 1e300, -1e300].into_iter().zip(1..).map(|(x, id)| Object::new(id, ObjectBody::Other(67), at(x))).collect();
            loose.push(Object { movable_velocity: [0.0, f32::NAN, 0.0], ..Object::new(6, ObjectBody::Other(67), at(9.0)) });
            for _ in 0..3 {
                physics.keep_movables(&loose);
                physics.movables_tick(&[]);
                physics.step(&mut [], 1);
            }
            assert_eq!(physics.movable_ids(), [1]);
            physics.place_movable(1, [f64::NAN, 0.0, 0.0]);
            physics.place_movable(1, [0.0, 1e300, 0.0]);
            physics.step(&mut [], 2);
            let (t, _, _) = physics.movable_state(1).unwrap();
            assert!(t[12].abs() < 0.1 && t[13].abs() < 1.0, "{t:?}");
        });
    }
}

#[cfg(test)]
impl Movables {
    /// How many things each list has, for the long run.
    pub(crate) fn sizes(&self) -> Vec<(&'static str, usize)> {
        vec![
            ("Movables.smokes", self.smokes.len()),
            ("Movables.list", self.list.iter().count()),
        ]
    }
}
