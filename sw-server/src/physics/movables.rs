//! The loose objects the host keeps as physics bodies
//! (`sw_core::movable`, `space::movables`): its own casings (object 64),
//! dropped items (65, but item 28), grenades (67) and a flare launcher's
//! chaff (68). Each tick before the
//! step the water acts on them (`sub_140405430`); after it the objects are
//! where their bodies are, which is what joiners are sent (`add_object`)
//! and what event 80 `sync_object_physics` tells (its 64-byte state,
//! `sub_14014DDB0`).
//!
//! Not given bodies here: bombs (66: the host makes their movable with
//! collision flags 5 or 4 and holds them to what they hang on,
//! `sub_140451320`), flares and glowsticks (made by `sub_140442130`, not
//! read), the objects of a recorded world, and the other types of
//! `sub_140446830`.

use sw_core::movable::{self, Shape, Wet};
use sw_core::space::BodyId;
use sw_proto::object::{Body as ObjectBody, Object};

use super::Physics;

/// A loose object's movable.
#[derive(Debug, Clone)]
struct Loose {
    /// The object's id and type.
    id: u32,
    object_type: u32,
    /// The movable type.
    kind: u32,
    body: BodyId,
    shape: Shape,
    wet: Wet,
}

#[derive(Debug, Default)]
pub(crate) struct Movables {
    list: Vec<Loose>,
}

/// The movable type an object of the host's gets, when it gets one
/// (`sub_140446830`).
pub(crate) fn movable_of(object: &Object) -> Option<u32> {
    match &object.body {
        ObjectBody::Cartridge { cartridge_type, spent } => Some(movable::of_casing(*cartridge_type, *spent)),
        ObjectBody::Item(item) if item.item != 28 => Some(movable::of_item(item.item, item.uses as i32)),
        ObjectBody::Other(67) => Some(movable::GRENADE),
        // The chaff: a movable of type 53 at scale 1 with the object's
        // velocity (`sub_140446830` case 68 -> `sub_140441C80`).
        ObjectBody::Other(68) => Some(movable::CHAFF),
        _ => None,
    }
}

/// The scale an object's movable is made at: 1 for a dropped item and the
/// chaff, the object's `movable_scale` for the others.
fn scale_of(object: &Object) -> f32 {
    match object.body {
        ObjectBody::Item(_) | ObjectBody::Other(68) => 1.0,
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
        let space = &mut self.space;
        self.movables.list.retain(|l| {
            let keep = objects.iter().any(|o| o.id as u32 == l.id);
            if !keep {
                space.remove(l.body);
            }
            keep
        });
        for object in objects {
            let id = object.id as u32;
            if self.movables.list.iter().any(|l| l.id == id) {
                continue;
            }
            let Some(kind) = movable_of(object) else { continue };
            let (at, turn) = pose_of(&object.transform);
            let (body, shape) = self.space.add_movable(kind, scale_of(object), at, turn, object.movable_velocity);
            self.movables.list.push(Loose { id, object_type: object.kind(), kind, body, shape, wet: Wet::default() });
        }
    }

    /// The water on every movable, before the step (`sub_140405430`; the
    /// linear damping `+624` is 0 for them all).
    pub(crate) fn movables_tick(&mut self) {
        for l in &mut self.movables.list {
            self.space.movable_tick(l.body, l.kind, l.shape, 0.0, &mut l.wet);
        }
    }

    /// Where a loose object's body is now, as the game's 4x4, and its
    /// velocity and spin (`f32`, as its wrapper keeps them).
    pub(crate) fn movable_state(&self, id: u32) -> Option<([f64; 16], [f32; 3], [f32; 3])> {
        let l = self.movables.list.iter().find(|l| l.id == id)?;
        let (at, turn) = self.space.pose64(l.body)?;
        let f = self.space.frame(l.body)?;
        Some((matrix_of(at, turn), f.velocity.map(|v| v as f32), f.spin.map(|v| v as f32)))
    }

    /// Event 80's blob for a loose object (`sub_1404E9220`, `H[3]`): one
    /// rigid-body state, `sub_14014DDB0`: the place (3 x `f64`), the turn
    /// (4 x `f32`, x y z w), the velocity and the spin (3 x `f32` each).
    pub(crate) fn movable_blob(&self, id: u32) -> Option<Vec<u8>> {
        let l = self.movables.list.iter().find(|l| l.id == id)?;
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
        let l = self.movables.list.iter().find(|l| l.id == id)?;
        Some((self.space.frame(l.body)?.centre, l.shape.mass))
    }

    /// A force on a loose object's body for the next step, at a world
    /// point (`sub_1400F7C60`, rousing it).
    pub(crate) fn push_movable(&mut self, id: u32, force: [f32; 3], at: [f64; 3]) {
        let Some(l) = self.movables.list.iter().find(|l| l.id == id) else { return };
        self.space.push(l.body, force.map(f64::from), at, sw_core::space::Wake::Always);
    }
}

#[cfg(test)]
mod tests {
    use super::super::Physics;
    use sw_proto::object::{Body as ObjectBody, Object};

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
                physics.movables_tick();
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
}
