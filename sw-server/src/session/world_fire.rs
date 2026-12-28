//! The fires of the world on the server (`sw_core::world_fire`,
//! `reference/notes/damage_weapons.md` 2.8): each object of type 58 has a
//! record in the scene's fire manager, which burns, catches, dies down
//! under the sea, draws its particles' `rand()` and makes an explosive
//! fire go off; the object takes back what the record is, which is what a
//! player who joins is sent. `server.spawnFire`, `setFireData` and
//! `getFireData` work on them.

use sw_core::world_fire::{Fire, FireObject};
use sw_proto::object::Object;

use super::*;

/// The object type of a fire.
pub(super) const FIRE: u32 = 58;

/// What of a fire object its record is made from.
fn fire_object(o: &Object) -> FireObject {
    FireObject {
        id: o.id,
        position: [o.transform[12], o.transform[13], o.transform[14]],
        size: o.fire_size,
        magnitude: o.fire_magnitude,
        lit: o.is_fire_lit,
        explosive: o.is_explosion,
        detonated: o.is_explosion_detonated,
        parent: o.fire_vehicle_parent_id as u32,
        local: o.parent_relative_transform,
        ignition: o.explosion_ignition_point,
        explosion: o.explosion_magnitude,
    }
}

impl Sessions {
    /// The streamer's pass for the fire objects (`sub_1404DFCE0`,
    /// `vehicle_streamer.md` 2): one not loaded is loaded within 1900 m
    /// of a player with a character or a loaded keep-active vehicle
    /// (`sub_1404E9CE0`), and makes its record then (`sub_140446830` ->
    /// `sub_140441F10`); a loaded one is let go - its record with it -
    /// unless within 2100 m or 1.1 times the square it was loaded at, and
    /// within 2500 m. The original streams every object so; only the
    /// fires' records matter here (the other objects are always there).
    pub(super) fn stream_fire_objects(&mut self, viewers: &[crate::streamer::Viewer], records: &[crate::streamer::Record]) {
        use crate::streamer::{nearest, FAR, KEEP, LOAD};
        for o in self.loose.iter().filter(|o| o.kind() == FIRE) {
            let d2 = nearest([o.transform[12], o.transform[13], o.transform[14]], viewers, records);
            match self.world_fires.of_object(o.id).map(|f| f.load_d2) {
                None if d2 < LOAD * LOAD => {
                    let mut fire = Fire::of_object(&fire_object(o));
                    fire.load_d2 = d2;
                    self.world_fires.fires.push(fire);
                }
                Some(at) => {
                    let keep = (d2 <= KEEP * KEEP || f64::from(d2) <= (f64::from(at) * 1.1) as f32 as f64) && d2 <= FAR * FAR;
                    if !keep {
                        self.world_fires.remove_object(o.id);
                    }
                }
                None => {}
            }
        }
    }

    /// The fire manager's tick (`sub_1403FF510`, world step 0x1404F4936),
    /// with what comes before it in the world step: the loaded objects
    /// take their records' lit, magnitude and gone-off (`sub_1404483E0`,
    /// 0x140448B3E), and a record whose object is gone goes; then what
    /// the drops of what sprays do to them, and the forest's fires as the
    /// addons know them (v1.15.33 `sub_140547AD0`, in its order).
    pub(super) fn world_fire_step(&mut self) {
        self.fire_manager_tick();
        self.hand_drops_step();
        self.track_forest_fires();
        self.douse_world_fires();
        self.douse_trees();
        self.flares_light();
    }

    fn fire_manager_tick(&mut self) {
        let fires = &mut self.world_fires;
        fires.fires.retain(|f| f.object < 0 || self.loose.iter().any(|o| o.id == f.object && o.kind() == FIRE));
        for o in self.loose.iter_mut().filter(|o| o.kind() == FIRE) {
            if let Some(f) = fires.of_object(o.id) {
                o.is_fire_lit = f.lit;
                o.fire_magnitude = f.magnitude;
                o.is_explosion_detonated = f.detonated;
            }
        }
        if fires.fires.is_empty() && fires.chaff.is_empty() {
            return;
        }
        // A fire fixed to a vehicle is where its frame on the vehicle puts
        // it [I: the original's record keeps the vehicle `+132` and the
        // frame `+136`; who moves it was not read].
        if let Some(world) = &self.world {
            for f in fires.fires.iter_mut().filter(|f| f.parent != 0) {
                if let Some(v) = world.spawned().iter().find(|v| v.id == f.parent) {
                    let local = [f.local[12], f.local[13], f.local[14]].map(f64::from);
                    let turned = crate::vehicle::rotate(v.transform.rot, local);
                    f.position = [0, 1, 2].map(|k| v.transform.pos[k] + turned[k]);
                }
            }
        }
        let physics = self.physics.as_ref();
        let sea = |at: [f64; 3]| physics.map_or(0.0, |p| f64::from(p.water_at(at)));
        let mut rand = sw_core::fish::crt_rand;
        let gone_off = fires.tick(&sea, &mut rand);
        // Each on the scene's list of explosions (`sub_14021B4A0`, size 1,
        // one tick), as `server.spawnExplosion` puts it.
        for d in gone_off {
            self.spawn_explosion(d.position, d.magnitude);
        }
    }

    /// `server.spawnFire` (the host's vt+400, `sub_1405A4D60`): an object
    /// of type 58 with the next object id, at `at`, of the size and
    /// magnitude, lit or not, explosive or not, going off at `ignition`
    /// with an explosion of `explosion`; fixed to the vehicle `parent`
    /// (its frame there the vehicle's inverse times `at`) when that is a
    /// vehicle of the world. Its id.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn spawn_fire(&mut self, at: [f64; 16], size: f32, magnitude: f32, lit: bool, explosive: bool, parent: u32, ignition: f32, explosion: f32) -> Option<i32> {
        let id = self.world.as_mut()?.new_object_id();
        let mut object = Object::new(id, sw_proto::object::Body::Other(FIRE), at);
        object.fire_size = size;
        object.fire_magnitude = magnitude;
        object.is_fire_lit = lit;
        object.is_explosion = explosive;
        object.fire_vehicle_parent_id = parent as i32;
        object.explosion_ignition_point = ignition;
        object.explosion_magnitude = explosion;
        object.is_explosion_detonated = false;
        if parent != 0 {
            if let Some(v) = self.world.as_ref().and_then(|w| w.records().find(|v| v.id == parent)) {
                object.parent_relative_transform = relative(&v.transform, &at);
            }
        }
        self.add_loose(object);
        Some(id)
    }

    /// `server.setFireData` (the host's vt+408, `sub_1405AC910`): the fire
    /// object with the id is lit or put out (its record at once: lit, at
    /// least 0.20005 and warm; out, 0 and cold); made explosive when asked
    /// and it was not - its magnitude (and its record's) then 0, the
    /// record's own explosive mark left as it was (the original's); event
    /// 82 `set_fire_lit` to everybody. Nothing for an id that is no
    /// object.
    pub(crate) fn set_fire_data(&mut self, id: i32, lit: bool, explode: bool) {
        let Some(o) = self.loose.iter_mut().find(|o| o.id == id) else { return };
        if let Some(f) = self.world_fires.of_object_mut(id) {
            f.set_lit(lit);
        }
        o.is_fire_lit = lit;
        if explode && !o.is_explosion {
            o.fire_magnitude = 0.0;
            o.is_explosion = true;
            if let Some(f) = self.world_fires.of_object_mut(id) {
                f.magnitude = 0.0;
            }
        }
        let mut body = (id as u32).to_le_bytes().to_vec();
        body.push(u8::from(lit));
        self.tell_everyone_item(&PoolItem { type_id: 82, body });
    }

    /// `server.getFireData` (the host's vt+416, `sub_1405ACB50`): whether
    /// the object burns - its record's magnitude above 0, else its own
    /// lit - and whether there is such an object.
    pub(crate) fn fire_data(&self, id: i32) -> Option<bool> {
        let o = self.loose.iter().find(|o| o.id == id)?;
        Some(self.world_fires.of_object(id).map_or(o.is_fire_lit, Fire::burns))
    }
}

/// The frame of `at` on a vehicle placed at `v` (`sub_1400CBE20` the
/// inverse of the vehicle's matrix, times the fire's, `sub_1400CD240`,
/// into floats `sub_1400CCE30`).
fn relative(v: &sw_proto::Transform, at: &[f64; 16]) -> [f32; 16] {
    let m = crate::vehicle::matrix(v);
    // The vehicle's matrix is a rotation and a place: its inverse is the
    // rotation's transpose, then the place turned back.
    let mut inverse = [0.0f64; 16];
    for r in 0..3 {
        for c in 0..3 {
            inverse[4 * r + c] = m[4 * c + r];
        }
    }
    for c in 0..3 {
        inverse[12 + c] = -(m[12] * inverse[c] + m[13] * inverse[4 + c] + m[14] * inverse[8 + c]);
    }
    inverse[15] = 1.0;
    // Row vectors (the fourth row the place): the fire's then the inverse.
    let mut out = [0.0f32; 16];
    for r in 0..4 {
        for c in 0..4 {
            out[4 * r + c] = (0..4).map(|k| at[4 * r + k] * inverse[4 * k + c]).sum::<f64>() as f32;
        }
    }
    out
}
