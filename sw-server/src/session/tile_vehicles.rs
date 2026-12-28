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
            let path = rom.join("data").join("debris").join(format!("{name}.xml"));
            let Ok(text) = std::fs::read(&path) else {
                absent.push(name);
                continue;
            };
            match Definition::cut(&String::from_utf8_lossy(&text), self.catalog.as_mut()) {
                Ok(definitions) => drop(self.tile_definitions.insert(name, definitions)),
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
        for v in world.tile_vehicles(x, y) {
            if sw_core::ground::out_of_season_in(v.seasonal_flags.as_deref(), self.event_flags) || !self.tile_definitions.contains_key(&v.name) {
                continue;
            }
            // 0x1404D0A60 ..: the distance of the records' places, `< 1.0`.
            let near = |at: [f64; 3]| (0..3).map(|k| (v.at[12 + k] - at[k]).powi(2)).sum::<f64>() < 1.0;
            let stands = world.records().filter(|r| r.definition.structure).any(|r| near(r.transform.pos));
            if !stands && !missing.iter().any(|m| near([m.at[12], m.at[13], m.at[14]])) {
                missing.push(v.clone());
            }
        }
        if missing.is_empty() {
            return;
        }
        let mut count = 0;
        for v in missing {
            let record =
                crate::vehicle::Record { on_map: false, player_created: false, editable: false, render: !v.invisible, ..crate::vehicle::Record::default() };
            let definitions = self.tile_definitions[&v.name].clone();
            let records = vec![record; definitions.len()];
            count += self.put_vehicles(&v.name, definitions, addon::transform_of(&v.at), &records, false).map_or(0, |ids| ids.len());
        }
        self.info(format!("tiles: ({x}, {y}) has {count} static vehicle(s) put on it"));
    }
}
