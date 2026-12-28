//! The static vehicles of a new world's tiles: the beds of its houses, the
//! fuel store. A tile's file names them in its edit areas
//! (`default_vehicle` with `is_static`), and the original puts each there
//! as the tile is activated (`sub_1404D0840`, 0x1404D0840 ..), unless a
//! static vehicle already stands within a metre of the place - one put
//! there when the tile was active before, or one of the save.
//!
//! A recorded world has its own among what was recorded.

use super::*;

impl Sessions {
    /// Reads the files of the static vehicles the world's tiles name
    /// (`rom/data/debris/NAME.xml`), once each: the ticks only copy them.
    /// One the game does not have is no vehicle, in the original too
    /// (`signal`); they are named in the log, for a `rom` that was not
    /// copied whole.
    pub(super) fn read_tile_vehicles(&mut self, rom: Option<&std::path::Path>) {
        self.tile_definitions.clear();
        let (Some(world), Some(rom)) = (&self.world, rom) else { return };
        let (mut notes, mut absent) = (Vec::new(), Vec::new());
        for name in world.tile_vehicle_names() {
            let path = sw_core::mods::file(rom, &format!("data/debris/{name}.xml"));
            let Ok(text) = std::fs::read(&path) else {
                absent.push(name);
                continue;
            };
            // Its first vehicle is static whatever its document says
            // (`V+210 = 1`).
            match Definition::cut_fixed(&String::from_utf8_lossy(&text), Some(true), self.catalog.as_mut(), &mut Default::default()) {
                Ok(definitions) => drop(self.tile_definitions.insert(name, definitions.into_iter().map(Definition::shared).collect())),
                Err(reason) => notes.push(format!("tiles: the vehicle {name:?} is left out: {reason}")),
            }
        }
        for note in notes {
            self.warn(note);
        }
        if !absent.is_empty() {
            self.info(format!("tiles: the game has no data/debris file of the static vehicle(s) {}: they are left out", absent.join(", ")));
        }
    }

    /// The static vehicles of a tile just activated, put where they are
    /// missing: no player's (0x1404D0840's `V+209 = 0`), off the map, not
    /// to be edited, drawn unless the edit area says otherwise.
    pub(super) fn put_tile_vehicles(&mut self, x: i32, y: i32) {
        let Some(world) = &self.world else { return };
        let mut missing: Vec<sw_core::worldgen::StaticVehicle> = Vec::new();
        let mut extra: Vec<u32> = Vec::new();
        for v in world.tile_vehicles(x, y) {
            if sw_core::ground::out_of_season_in(v.seasonal_flags.as_deref(), self.event_flags) || !self.tile_definitions.contains_key(&v.name) {
                continue;
            }
            // 0x1404D0A60 ..: the distance of the places of the records with
            // `V+210`, `< 1.0`. Once loaded that is the centre of mass: one
            // that lies further from the place it was put at is not found,
            // and is put again with the tile (a tile let go keeps nothing of
            // the area's vehicle, `area+544`; `sub_1404D63D0`). Of several
            // only the first is left (`V+0 = 1`).
            let near = |at: [f64; 3]| (0..3).map(|k| (v.at[12 + k] - at[k]).powi(2)).sum::<f64>() < 1.0;
            let mut stand: Vec<u32> = world.records().filter(|r| r.definition.is_static && !extra.contains(&r.id) && near(r.frame().pos)).map(|r| r.id).collect();
            stand.sort_unstable();
            extra.extend(stand.iter().skip(1));
            if stand.is_empty() && !missing.iter().any(|m| near([m.at[12], m.at[13], m.at[14]])) {
                missing.push(v.clone());
            }
        }
        for id in extra {
            self.despawn_vehicle(id);
        }
        if missing.is_empty() {
            return;
        }
        let mut count = 0;
        for v in missing {
            let record =
                crate::vehicle::Record { on_map: false, player_created: false, editable: false, render: !v.invisible, ..crate::vehicle::Record::default() };
            let definitions = self.tile_definitions[&v.name].clone();
            // The others of its document keep the constructor's.
            let mut records = vec![crate::vehicle::Record { on_map: false, ..Default::default() }; definitions.len()];
            records[0] = record;
            count += self.put_vehicles(&v.name, definitions, addon::transform_of(&v.at), &records, false).map_or(0, |ids| ids.len());
        }
        self.info(format!("tiles: ({x}, {y}) has {count} static vehicle(s) put on it"));
    }
}
