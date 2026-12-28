//! Where a player who respawns stands again (v1.15.33 `sub_140658AB0`): the
//! nearest of the places the players own. Each tile file marks its places in
//! `<tile_markers>`; a marker of `marker_type` 5 is a place to spawn at
//! (`sub_1404CF020`: a spot of type 6 of the tile, `tile+56`, the tile's
//! transform times the marker's). Measured on the original (2026-12-28):
//! the place, bought or not, and the 60 ticks without the client's reports.

use super::*;

/// `marker_type` of a place to spawn at.
const MARKER_SPAWN: i64 = 5;

/// The places to spawn at of a tile, from its file, in the tile's frame.
pub(super) fn spots(bytes: &[u8]) -> Vec<[f64; 3]> {
    let text = String::from_utf8_lossy(bytes);
    let mut spots = Vec::new();
    let end = "</tile_markers>";
    let Some(from) = text.find("<tile_markers>") else { return spots };
    let Some(length) = text[from..].find(end) else { return spots };
    let mut here = false;
    // A file cut short or wrong further on gives what was read until there.
    let _ = sw_core::xml::walk(&text[from..from + length + end.len()], |path, tag| {
        match path {
            ["tile_markers"] => {
                here = tag.get("marker_type").is_some_and(|t| sw_core::tile_scene::atoi64(t) == MARKER_SPAWN);
                if here {
                    spots.push([0.0; 3]);
                }
            }
            ["tile_markers", _] if here && tag.name == "transform" => {
                let at = |name: &str| tag.get(name).map_or(0.0, sw_core::tile_scene::atof);
                *spots.last_mut().expect("inside a marker") = [at("30"), at("31"), at("32")];
            }
            _ => {}
        }
        Ok(())
    });
    spots
}

impl Sessions {
    /// Takes in the places ([`spots`]) of a tile that can be bought
    /// (`tile+204`), as the world's tiles are read at the start.
    pub(super) fn add_spawn_places(&mut self, spots: &[[f64; 3]], (x, y): (i32, i32)) {
        let height = crate::tiles::world_height(x);
        self.spawn_places.extend(spots.iter().map(|s| ((x, y), [f64::from(x) * 1000.0 + s[0], height + s[1], f64::from(y) * 1000.0 + s[2]])));
    }

    /// Where a player who is at `from` respawns: the nearest place of a tile
    /// the players own (`tile+205`), the first of equals; where he is when
    /// they own none. The distances are compared in single precision.
    ///
    /// Not the original's: with a spawn point of the server's own
    /// (`--spawn-at`), and on a server without the game's files, which does
    /// not know the places, it is the world's spawn point.
    pub(super) fn respawn_place(&self, from: [f64; 3]) -> Option<[f64; 3]> {
        if self.spawn_everyone_at_spawn || self.spawn_places.is_empty() {
            return self.world.as_ref().map(World::spawn_position);
        }
        let mut nearest = f32::MAX;
        let mut place = from;
        for (tile, at) in &self.spawn_places {
            if !self.owned.contains(tile) {
                continue;
            }
            let [dx, dy, dz] = [0, 1, 2].map(|k| at[k] - from[k]);
            let far = (dy * dy + dx * dx + dz * dz) as f32;
            if nearest > far {
                nearest = far;
                place = *at;
            }
        }
        Some(place)
    }
}

#[cfg(test)]
mod tests {
    use super::super::players::tests::{of_type, request, tick, two_in_the_world};
    use super::*;

    const TILE: &str = r#"<definition is_purchasable="true"><meshes><mesh id="m"><transform 00="1" 30="7"/></mesh></meshes>
        <tile_markers><markers id="a" marker_type="8"><transform 30="1" 31="2" 32="3"/></markers>
        <markers id="b" marker_type="5"><transform 00="-0.9" 30="-56.5" 31="24.5" 32="-0.5"/></markers>
        <markers id="c" marker_type="4" string_data="x"/></tile_markers></definition>"#;

    #[test]
    fn a_tiles_spawn_marker_is_read_with_the_tiles_place() {
        let mut s = Sessions::new();
        s.add_spawn_places(&spots(TILE.as_bytes()), (3, -2));
        // The second world's tiles are 80 km up.
        s.add_spawn_places(&spots(TILE.as_bytes()), (200, 0));
        assert_eq!(s.spawn_places, [((3, -2), [2943.5, 24.5, -2000.5]), ((200, 0), [199_943.5, 80_024.5, -0.5])]);
        assert!(spots(b"<definition><tile_markers>").is_empty());
        assert!(spots(b"nothing").is_empty());
    }

    /// Who respawns stands at the nearest place the players own, one bought
    /// since too; owning none, he stays where he was.
    #[test]
    fn a_player_respawns_at_the_nearest_owned_place() {
        let (mut s, cfg) = two_in_the_world();
        for x in [0, 4, 9] {
            s.add_spawn_places(&spots(TILE.as_bytes()), (x, 0));
            s.purchasable.insert((x, 0));
        }
        // Bob is at sea near the island at (9, 0), on a vehicle's deck.
        let at = [8500.0, 3.0, 100.0];
        let report = |parent_ids: [u32; 2]| request(2, vec![Request::SetAuthoritativeTransform { position: at, vec_28: at, parent_ids }]);
        let respawn = |s: &mut Sessions| {
            for p in &mut s.peers {
                p.hold_off_ticks = 0;
            }
            tick(s, &cfg, 2, 43, &[report([5, 0])]);
            let out = tick(s, &cfg, 2, 43, &[request(2, vec![Request::RespawnPlayer])]);
            let [told] = &of_type(&out, 1, 99)[..] else { panic!() };
            let place: [f64; 3] = std::array::from_fn(|k| f64::from_le_bytes(told[2 + k * 8..10 + k * 8].try_into().unwrap()));
            assert_eq!(s.peer(2).unwrap().character().unwrap().position(), place);
            place
        };
        assert_eq!(respawn(&mut s), at);
        s.owned.insert((0, 0));
        assert_eq!(respawn(&mut s), [-56.5, 24.5, -0.5]);
        s.owned.insert((4, 0));
        assert_eq!(respawn(&mut s), [3943.5, 24.5, -0.5]);
        // The island at (9, 0) is bought (free: the request's flag).
        let buy = [&9i32.to_le_bytes()[..], &0i32.to_le_bytes(), &[1]].concat();
        tick(&mut s, &cfg, 1, 42, &[request(1, vec![Request::Other { type_id: 25, body: buy }])]);
        assert_eq!(respawn(&mut s), [8943.5, 24.5, -0.5]);
        // A spawn point of the server's own goes before.
        s.spawn_everyone_at_spawn = true;
        assert_eq!(respawn(&mut s), s.world().unwrap().spawn_position());
    }

    /// What the addons hear of a respawn, in the order measured on the
    /// original: each drop, `onPlayerRespawn`, then the dropped objects as
    /// loaded.
    #[test]
    fn a_respawns_callbacks_come_in_the_originals_order() {
        let (mut s, cfg) = two_in_the_world();
        let script = b"seen = ''
            function onEquipmentDrop(c, o, item) seen = seen .. 'drop ' .. item .. ';' end
            function onObjectLoad(o) seen = seen .. 'load;' end
            function onPlayerRespawn(p) seen = seen .. 'respawn ' .. p .. ';' end";
        s.set_addons(&cfg, vec![("Watch".into(), "missions/watch".into(), script.to_vec())]);
        // A new player has a flashlight and binoculars.
        tick(&mut s, &cfg, 2, 43, &[request(2, vec![Request::RespawnPlayer])]);
        let seen = s.addons().unwrap().list()[0].global("seen").unwrap();
        let sw_script::mlua::Value::String(seen) = seen else { panic!("{seen:?}") };
        assert_eq!(seen.to_str().unwrap(), "drop 15;drop 6;respawn 2;load;load;");
    }

    /// The starter island's own file: where the original puts a new player.
    #[test]
    fn the_games_starter_island_has_its_place() {
        let Some(rom) = std::env::var_os("SW_GAME_ROM").map(std::path::PathBuf::from) else {
            return eprintln!("SW_GAME_ROM is not set: the game's tile is not read");
        };
        let bytes = std::fs::read(rom.join("data/tiles/island12.xml")).expect("the tile");
        assert_eq!(spots(&bytes), [[-56.565155, 24.946033, -0.520383]]);
    }
}
