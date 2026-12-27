//! A playlist's `playlist.xml` read as the original reads it, and the zones
//! the world makes of its environment locations when it is created
//! (1.15.27 addresses; `reference/notes/addon_lua.md`, 3.6).
//!
//! Reading: `sub_1404D62C0` (a location), `sub_1404D26A0` (a component). A
//! value that is not written is the default the readers are given; a
//! component of type 9 is dropped.
//!
//! The world's creation (`sub_1405BE9E0`, the branch without a saved
//! `scene.xml`) spawns the environment locations of every playlist
//! (`sub_1404F0070` -> `sub_1404F0FC0`) before any `onCreate`: for each
//! location with `is_env_mod`, on its tile nearest the map's origin, then on
//! the next nearest, `env_mod_spawn_num` times (all of them when 0); every
//! component of type 10 there becomes a zone of the world's list.

use sw_core::xml::{walk, Tag};
use sw_script::addon::{translation, AddonInfo};
use sw_script::playlist::{Component, Location, Zone};

/// What `playlist.xml` says of a playlist.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Playlist {
    /// `<playlist name=...>`.
    pub name: Option<String>,
    pub file_store: i32,
    pub locations: Vec<Location>,
}

/// An integer as the game's attribute reader takes one: the leading
/// digits, after an optional sign; nothing that reads is 0.
fn whole(text: &str) -> i64 {
    let t = text.trim();
    let (sign, digits) = match t.strip_prefix('-') {
        Some(rest) => (-1, rest),
        None => (1, t.strip_prefix('+').unwrap_or(t)),
    };
    let end = digits.find(|c: char| !c.is_ascii_digit()).unwrap_or(digits.len());
    sign * digits[..end].parse::<i64>().unwrap_or(0)
}

fn int(tag: &Tag, name: &str, default: i32) -> i32 {
    tag.get(name).map_or(default, |v| whole(v) as i32)
}

fn float(tag: &Tag, name: &str, default: f32) -> f32 {
    tag.get(name).map_or(default, |v| v.trim().parse().unwrap_or(0.0))
}

fn boolean(tag: &Tag, name: &str, default: bool) -> bool {
    tag.get(name).map_or(default, |v| v == "true")
}

fn text(tag: &Tag, name: &str) -> String {
    tag.get(name).map(unescape).unwrap_or_default()
}

/// The five entities XML writes.
fn unescape(s: &str) -> String {
    if !s.contains('&') {
        return s.to_owned();
    }
    s.replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&apos;", "'").replace("&amp;", "&")
}

/// A matrix written by row and column (`ij`: column `i`, row `j`), over
/// what it starts as (`sub_140725BC0`).
fn matrix_into(tag: &Tag, m: &mut [f32; 16]) {
    for (key, value) in &tag.attributes {
        let b = key.as_bytes();
        if b.len() == 2 && b[0].is_ascii_digit() && b[1].is_ascii_digit() && b[0] < b'4' && b[1] < b'4' {
            m[usize::from(b[0] - b'0') * 4 + usize::from(b[1] - b'0')] = value.trim().parse().unwrap_or(0.0);
        }
    }
}

/// Reads `playlist.xml`.
pub fn parse(xml: &str) -> Result<Playlist, String> {
    let mut playlist = Playlist::default();
    walk(xml, |path, tag| {
        match (path, tag.name) {
            ([], "playlist") => {
                playlist.name = tag.get("name").map(unescape);
                playlist.file_store = int(tag, "file_store", 0);
            }
            (["playlist", "locations", "locations"], "l") => playlist.locations.push(Location {
                id: int(tag, "id", 0) as u32,
                tile: text(tag, "tile"),
                name: text(tag, "name"),
                env_mod: boolean(tag, "is_env_mod", false),
                env_spawn_count: int(tag, "env_mod_spawn_num", 0) as u32,
                components: Vec::new(),
            }),
            ([.., "l", "components"], "c") => {
                let kind = int(tag, "component_type", 0);
                let component = Component {
                    kind,
                    id: int(tag, "id", 0) as u32,
                    vehicle_parent_id: int(tag, "vehicle_parent_id", 0) as u32,
                    // Type 10 keeps its tags where the others keep `name`.
                    name: text(tag, if kind == 10 { "cargo_zone_import_cargo_type" } else { "name" }),
                    display_name: text(tag, "display_name"),
                    sea_floor: boolean(tag, "is_sea_floor_object", false),
                    show_on_map: boolean(tag, "show_zone_on_map", false),
                    zone_type: int(tag, "zone_type", 0),
                    zone_radius: float(tag, "zone_radius", 2.5),
                    dynamic_object_type: int(tag, "dynamic_object_type", 0),
                    outfit: int(tag, "character_outfit_category", 0),
                    character_type: int(tag, "character_type", 0),
                    special_outfit: int(tag, "character_special_outfit", 0),
                    loot_type: int(tag, "loot_type", 0),
                    animal_type: int(tag, "animal_type", 0),
                    creature_type: int(tag, "creature_type", 0),
                    vehicle_file_name: text(tag, "vehicle_file_name"),
                    vehicle_file_store: int(tag, "vehicle_file_store", 0),
                    vehicle_flags: [
                        boolean(tag, "vehicle_is_static", false),
                        boolean(tag, "vehicle_is_editable", false),
                        boolean(tag, "vehicle_is_invulnerable", false),
                        boolean(tag, "vehicle_is_show_on_map", false),
                        boolean(tag, "vehicle_is_transponder_active", false),
                        boolean(tag, "vehicle_is_modded", false),
                        boolean(tag, "vehicle_is_component_modded", false),
                    ],
                    fire_lit: boolean(tag, "is_fire_lit", true),
                    explosion: boolean(tag, "is_explosion", false),
                    explosion_magnitude: float(tag, "explosion_magnitude", 1.0),
                    flare_hue: float(tag, "flare_hue", 0.0),
                    flare_lit: boolean(tag, "is_flare_lit", true),
                    vehicle_button_name: text(tag, "vehicle_button_name"),
                    ..Component::default()
                };
                if let Some(location) = playlist.locations.last_mut() {
                    location.components.push(component);
                }
            }
            ([.., "components", "c"], name) => {
                let Some(component) = playlist.locations.last_mut().and_then(|l| l.components.last_mut()) else { return Ok(()) };
                match name {
                    "spawn_transform" => matrix_into(tag, &mut component.transform),
                    "vehicle_parent_transform" => matrix_into(tag, &mut component.parent_transform),
                    "spawn_local_offset" => component.local_offset = [float(tag, "x", 0.0), float(tag, "y", 0.0), float(tag, "z", 0.0)],
                    _ => {}
                }
            }
            ([.., "c", "spawn_bounds"], corner @ ("min" | "max")) => {
                let Some(component) = playlist.locations.last_mut().and_then(|l| l.components.last_mut()) else { return Ok(()) };
                let at = if corner == "min" { 0 } else { 3 };
                for (k, axis) in ["x", "y", "z"].iter().enumerate() {
                    component.bounds[at + k] = f64::from(float(tag, axis, 0.0));
                }
            }
            _ => {}
        }
        Ok(())
    })?;
    // `sub_1404D62C0` drops what is of type 9.
    for location in &mut playlist.locations {
        location.components.retain(|c| c.kind != 9);
    }
    Ok(playlist)
}

use sw_script::playlist::northern;

/// The tiles of this exact file nearest `from` (`sub_140483230` with the
/// list of those already taken): the grid by the X of `from`, cells within
/// `range` / 1000 of it, the least f32 squared distance to the tile's
/// origin, scanned X then Z ascending. As the getTileTransform search in
/// `addon` (`nearest_tile_transform`), with the taken ones left out.
pub fn nearest_free_tile(tiles: &[(i32, i32, String)], from: [f64; 3], name: &str, range: f32, taken: &[(i32, i32)]) -> Option<(i32, i32, f64)> {
    let cx = (from[0] * 0.001 + 0.5).floor() as i32;
    let cz = (from[2] * 0.001 + 0.5).floor() as i32;
    let upper = (i64::from(cx) * 1000) as f32 > 156_000.0;
    let (min_x, max_x, min_z, max_z, y) = if upper { (152, 247, -48, 47, 80_000.0) } else { (-128, 127, -128, 127, 0.0) };
    let radius = (f64::from(range) / 1000.0).abs() as i64;
    let (cx, cz) = (i64::from(cx), i64::from(cz));
    let mut best: Option<(f32, i32, i32)> = None;
    for (x, z, tile_name) in tiles {
        let (x, z) = (*x, *z);
        if tile_name != name
            || x < min_x
            || x > max_x
            || z < min_z
            || z > max_z
            || (i64::from(x) - cx).abs() > radius
            || (i64::from(z) - cz).abs() > radius
            || taken.contains(&(x, z))
        {
            continue;
        }
        let dx = (from[0] - f64::from((x as f32) * 1000.0)) as f32;
        let dz = (from[2] - f64::from((z as f32) * 1000.0)) as f32;
        let distance = dx * dx + dz * dz;
        if distance < f32::MAX && best.is_none_or(|(d, bx, bz)| distance < d || (distance == d && (x, z) < (bx, bz))) {
            best = Some((distance, x, z));
        }
    }
    best.map(|(_, x, z)| (x, z, y))
}

/// What the world's creation spawns of the environment locations of one
/// playlist (`sub_1404F0FC0`): the zones, in the original's order - every
/// placement of every location first, then the components of each
/// placement. What else such a location holds (vehicles, characters, path
/// nodes) is not spawned here; how many were left is the second value.
/// Locations in open sea (no tile) or on `arctic_ocean` are placed by the
/// original on a random free cell (`sub_140483620`) and are left out.
pub fn environment_zones(info: &AddonInfo, tiles: &[(i32, i32, String)], dlc_arid: bool, dlc_space: bool) -> (Vec<Zone>, usize) {
    let mut placed: Vec<(&Location, [f64; 3])> = Vec::new();
    for location in info.locations.iter().filter(|l| l.env_mod) {
        let tile = location.tile.as_str();
        if tile.is_empty() || tile == "arctic_ocean" {
            continue;
        }
        if tile.contains("arid") && !dlc_arid {
            continue;
        }
        let mut from = [0.0; 3];
        if tile.contains("moon") {
            if !dlc_space {
                continue;
            }
            from[0] = 200_000.0;
        }
        if northern(tile) {
            from = [0.0, 0.0, 112_000.0];
        }
        let range = if tile.contains("track") { 150_000.0 } else { 50_000.0 };
        // 0 is "as many as the grid has" (`grid+128`): every instance.
        let count = if location.env_spawn_count == 0 { usize::MAX } else { location.env_spawn_count as usize };
        let mut taken = Vec::new();
        while taken.len() < count {
            let Some((x, z, y)) = nearest_free_tile(tiles, from, tile, range, &taken) else { break };
            taken.push((x, z));
            placed.push((location, [f64::from(x) * 1000.0, y, f64::from(z) * 1000.0]));
        }
    }
    let mut zones = Vec::new();
    let mut left = 0;
    for (location, at) in placed {
        let frame = translation(at);
        for component in &location.components {
            if component.kind == 10 {
                zones.push(Zone::new(component, &frame));
            } else {
                left += 1;
            }
        }
    }
    (zones, left)
}

#[cfg(test)]
mod tests {
    use super::*;

    const XML: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<playlist folder_path="data/missions/x" file_store="4" name="Zones &amp; more">
	<locations location_id_counter="3" component_id_counter="9">
		<locations>
			<l id="1" tile="data/tiles/island_1.xml" name="BASE" is_env_mod="true" env_mod_spawn_num="2">
				<components>
					<c component_type="10" id="7" cargo_zone_import_cargo_type="type=mission_zone,size=small" display_name="at base" dynamic_object_type="2">
						<spawn_transform 00="0" 02="-1" 20="1" 22="0" 30="15.5" 31="6" 32="-2"/>
						<spawn_bounds>
							<min x="-5" y="-4" z="-3"/>
							<max x="5" y="4" z="3"/>
						</spawn_bounds>
						<graph_links/>
					</c>
					<c component_type="9" id="8"/>
					<c component_type="3" id="9" name="boat" vehicle_file_store="4">
						<spawn_transform 30="1"/>
						<spawn_bounds><min x="-1"/><max x="1"/></spawn_bounds>
					</c>
				</components>
			</l>
			<l id="2" name="SEA" env_mod_spawn_num="1"><components/></l>
		</locations>
	</locations>
</playlist>"#;

    #[test]
    fn a_playlist_is_read_with_the_originals_defaults() {
        let p = parse(XML).unwrap();
        assert_eq!((p.name.as_deref(), p.file_store, p.locations.len()), (Some("Zones & more"), 4, 2));
        let base = &p.locations[0];
        assert_eq!((base.id, base.tile.as_str(), base.env_mod, base.env_spawn_count), (1, "data/tiles/island_1.xml", true, 2));
        // The ice component (type 9) is dropped.
        assert_eq!(base.components.iter().map(|c| c.id).collect::<Vec<_>>(), [7, 9]);
        let zone = &base.components[0];
        assert_eq!((zone.kind, zone.name.as_str(), zone.display_name.as_str(), zone.zone_radius), (10, "type=mission_zone,size=small", "at base", 2.5));
        assert_eq!(zone.transform, [0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 15.5, 6.0, -2.0, 1.0]);
        assert_eq!(zone.bounds, [-5.0, -4.0, -3.0, 5.0, 4.0, 3.0]);
        assert!(zone.fire_lit && zone.flare_lit);
        let sea = &p.locations[1];
        assert_eq!((sea.tile.as_str(), sea.env_mod, sea.components.len()), ("", false, 0));
    }

    #[test]
    fn environment_locations_go_to_the_tiles_nearest_the_origin() {
        let p = parse(XML).unwrap();
        let info = AddonInfo { name: "x".into(), path: "x".into(), file_store: 4, locations: p.locations, folder: None };
        let tile = "data/tiles/island_1.xml".to_owned();
        let tiles = vec![(3, 0, tile.clone()), (-1, 1, tile.clone()), (0, 2, tile.clone()), (1, 1, tile.clone()), (0, 0, "data/tiles/other.xml".into())];
        let (zones, left) = environment_zones(&info, &tiles, false, false);
        // Two of the three: (-1, 1) and (1, 1) are as near, X first.
        assert_eq!(zones.len(), 2);
        assert_eq!(left, 2);
        assert_eq!([zones[0].transform[12], zones[0].transform[14]], [-1000.0 + 15.5, 1000.0 - 2.0]);
        assert_eq!([zones[1].transform[12], zones[1].transform[14]], [1000.0 + 15.5, 1000.0 - 2.0]);
        assert_eq!((zones[0].name.as_str(), zones[0].tags.len()), ("at base", 2));
        // 0: on every one of them.
        let mut all = info.clone();
        all.locations[0].env_spawn_count = 0;
        assert_eq!(environment_zones(&all, &tiles, false, false).0.len(), 4);
    }

    #[test]
    fn the_game_reads_its_own_numbers() {
        assert_eq!([whole("12"), whole("-3"), whole(" 7x"), whole("x"), whole("")], [12, -3, 7, 0, 0]);
    }
}
