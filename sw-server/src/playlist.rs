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

use sw_core::hash::HashSet;
use sw_core::path_graph::PlacedNode;
use sw_core::xml::{walk, Tag};
use sw_script::addon::{multiply, translation, AddonInfo};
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
            ([.., "c", "graph_links"], "l") => {
                let Some(component) = playlist.locations.last_mut().and_then(|l| l.components.last_mut()) else { return Ok(()) };
                component.graph_links.push(int(tag, "value", 0) as u32);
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

use sw_script::playlist::{northern, NORTH};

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

/// A free cell of the first grid (256 x 256 cells about the origin;
/// `sub_1404D72F0`, 1.15.33): of every cell of the square of
/// `int(|max / 1000|)` cells about `from`'s that has no tile and is not
/// `taken`, at an f32 distance between `min` and `max`, in X then Z order,
/// one by `rand() % count` (both cut to 16 bits). A `max` that is no number
/// or more than an int holds in kilometres finds none, without a `rand()`.
pub fn random_free_cell(tiles: &HashSet<(i32, i32)>, from: [f64; 3], min: f32, max: f32, taken: &[(i32, i32)], rand: impl FnOnce() -> u32) -> Option<(i32, i32)> {
    let cx = (from[0] * 0.001 + 0.5).floor() as i32;
    let cz = (from[2] * 0.001 + 0.5).floor() as i32;
    let radius = (max / 1000.0).abs();
    // The cast gives -2^31, and with it a single cell far off the grid.
    if radius.is_nan() || radius >= 2_147_483_648.0 {
        return None;
    }
    let along = |c: i32| (i64::from(c) - radius as i64).max(-128) as i32..=(i64::from(c) + radius as i64).min(127) as i32;
    let mut cells = Vec::new();
    for x in along(cx) {
        for z in along(cz) {
            if tiles.contains(&(x, z)) || taken.contains(&(x, z)) {
                continue;
            }
            let dz = (from[2] - f64::from(z as f32 * 1000.0)) as f32;
            let dx = (from[0] - f64::from(x as f32 * 1000.0)) as f32;
            let d = dz * dz + dx * dx;
            if max * max >= d && d >= min * min {
                cells.push((x, z));
            }
        }
    }
    if cells.is_empty() {
        return None;
    }
    let pick = (rand() as u16) % (cells.len() as u16);
    Some(cells[usize::from(pick)])
}

/// What the world's creation makes of the environment locations of its
/// playlists.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Environment {
    pub zones: Vec<Zone>,
    /// The path nodes (components of type 11).
    pub nodes: Vec<PlacedNode>,
    /// What was made, in order, for `onSpawnAddonComponent`: the
    /// component's type and display name and the playlist's place.
    pub told: Vec<(i32, String, usize)>,
    /// How many of the last playlist's components were left out: vehicles,
    /// characters and the like are not spawned here.
    pub left: usize,
}

impl Environment {
    /// Spawns one playlist's environment locations (`sub_140545600`,
    /// 1.15.33), in the original's order - every placement of every location
    /// first, then the components of each placement. A location in open sea
    /// (no tile) goes to random free cells within 25 km of the origin, one on
    /// `arctic_ocean` within 20 km of (0, 0, 114 km). A location on the moon
    /// without the space DLC ends the whole playlist: nothing of it is
    /// spawned.
    pub fn spawn(&mut self, info: &AddonInfo, place: usize, tiles: &[(i32, i32, String)], [dlc_arid, dlc_space]: [bool; 2], floor: &dyn Fn(f64, f64) -> Option<f32>, rand: &mut dyn FnMut() -> u32) {
        self.left = 0;
        let mut placed: Vec<(&Location, [f64; 3])> = Vec::new();
        let mut cells: Option<HashSet<(i32, i32)>> = None;
        for location in info.locations.iter().filter(|l| l.env_mod) {
            let tile = location.tile.as_str();
            let mut from = [0.0; 3];
            let mut sea = None;
            if tile.is_empty() {
                sea = Some(25_000.0);
            } else if tile == "arctic_ocean" {
                from[2] = NORTH;
                sea = Some(20_000.0);
            } else {
                if tile.contains("arid") && !dlc_arid {
                    continue;
                }
                if tile.contains("moon") {
                    if !dlc_space {
                        return;
                    }
                    from[0] = 200_000.0;
                }
                if northern(tile) {
                    from = [0.0, 0.0, NORTH];
                }
            }
            let range = if tile.contains("track") { 150_000.0 } else { 50_000.0 };
            // 0 is "as many as the grid has" (`grid+128`): every instance.
            let count = match (location.env_spawn_count, sea) {
                (0, None) => usize::MAX,
                (0, Some(_)) => tiles.len(),
                (n, _) => n as usize,
            };
            let mut taken = Vec::new();
            while taken.len() < count {
                let found = match sea {
                    None => nearest_free_tile(tiles, from, tile, range, &taken),
                    Some(range) => {
                        let cells = cells.get_or_insert_with(|| tiles.iter().filter(|t| !t.2.is_empty()).map(|t| (t.0, t.1)).collect());
                        random_free_cell(cells, from, 0.0, range, &taken, &mut *rand).map(|(x, z)| (x, z, 0.0))
                    }
                };
                let Some((x, z, y)) = found else { break };
                taken.push((x, z));
                placed.push((location, [f64::from(x) * 1000.0, y, f64::from(z) * 1000.0]));
            }
        }
        for (location, at) in placed {
            let frame = translation(at);
            let nodes: Vec<&Component> = location.components.iter().filter(|c| c.kind == 11).collect();
            let first = self.nodes.len() as u32;
            for component in &location.components {
                match component.kind {
                    10 => self.zones.push(Zone::new(component, &frame, floor)),
                    11 => {
                        let at = multiply(&frame, &component.transform_f64());
                        // The links are to nodes of the same placement.
                        let links = component.graph_links.iter().filter_map(|id| nodes.iter().position(|n| n.id == *id).map(|k| first + k as u32)).collect();
                        self.nodes.push(PlacedNode { at: [at[12] as f32, at[14] as f32], tags: component.name.clone(), links });
                    }
                    _ => {
                        self.left += 1;
                        continue;
                    }
                }
                self.told.push((component.kind, component.display_name.clone(), place));
            }
        }
    }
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
					<c component_type="11" id="4" name="ocean_path"><spawn_transform 30="10"/><graph_links><l value="5"/><l value="99"/></graph_links></c>
					<c component_type="11" id="5" name="ocean_path,size=null"><spawn_transform 30="20" 32="3"/></c>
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
        assert_eq!(base.components.iter().map(|c| c.id).collect::<Vec<_>>(), [7, 4, 5, 9]);
        assert_eq!(base.components[1].graph_links, [5, 99]);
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
        let spawn = |info: &AddonInfo, tiles: &[(i32, i32, String)], dlc| {
            let mut env = Environment::default();
            env.spawn(info, 7, tiles, dlc, &|_, _| None, &mut || 5);
            env
        };
        let Environment { zones, nodes, left, told } = spawn(&info, &tiles, [false; 2]);
        // Two of the three: (-1, 1) and (1, 1) are as near, X first.
        assert_eq!(zones.len(), 2);
        assert_eq!(left, 2);
        // What is made is told of in the components' order, placement after
        // placement.
        let one = [(10, "at base".to_owned(), 7), (11, String::new(), 7), (11, String::new(), 7)];
        assert_eq!(told, [one.clone(), one].concat());
        assert_eq!([zones[0].transform[12], zones[0].transform[14]], [-1000.0 + 15.5, 1000.0 - 2.0]);
        assert_eq!([zones[1].transform[12], zones[1].transform[14]], [1000.0 + 15.5, 1000.0 - 2.0]);
        assert_eq!((zones[0].name.as_str(), zones[0].tags.len()), ("at base", 2));
        // Each placement's nodes lead to its own; an unknown one is dropped.
        assert_eq!(nodes.iter().map(|n| (n.at, n.links.clone())).collect::<Vec<_>>(), [
            ([-990.0, 1000.0], vec![1]), ([-980.0, 1003.0], vec![]), ([1010.0, 1000.0], vec![3]), ([1020.0, 1003.0], vec![]),
        ]);
        // 0: on every one of them.
        let mut all = info.clone();
        all.locations[0].env_spawn_count = 0;
        assert_eq!(spawn(&all, &tiles, [false; 2]).zones.len(), 4);
        // In open sea: on free cells, each once; `rand()` 5 is the sixth.
        let mut sea = info.clone();
        sea.locations[0].tile = String::new();
        let zones = spawn(&sea, &tiles, [false; 2]).zones;
        assert_eq!(zones.iter().map(|z| [z.transform[12], z.transform[14]]).collect::<Vec<_>>(), [[-23984.5, -3002.0], [-23984.5, -2002.0]]);
        // The moon without its DLC ends the playlist, what is before it too.
        let mut moon = info.clone();
        moon.locations.push(Location { tile: "data/tiles/moon_1.xml".into(), env_mod: true, ..Location::default() });
        assert_eq!(spawn(&moon, &tiles, [false; 2]).zones.len(), 0);
        assert_eq!(spawn(&moon, &tiles, [false, true]).zones.len(), 2);
    }

    /// However far a script asks to look, only the grid is searched, and
    /// what the original's cast to an int does not take finds nothing
    /// (`sub_1404D72F0`, 1.15.33).
    #[test]
    fn a_free_cell_is_looked_for_on_the_grid_only() {
        let tiles: HashSet<(i32, i32)> = [(0, 0)].into_iter().collect();
        let find = |from: f64, max: f32| random_free_cell(&tiles, [from, 0.0, 0.0], 0.0, max, &[], || 5);
        assert_eq!(find(0.0, 2.0e12), Some((-128, -123)));
        assert_eq!(find(0.0, 1.0e6), Some((-128, -123)));
        assert_eq!(find(0.0, 1500.0), Some((1, -1)));
        assert_eq!([find(0.0, 2.2e12), find(0.0, f32::INFINITY), find(0.0, f32::NAN), find(1.0e300, 5000.0), find(f64::NAN, 5000.0)], [None; 5]);
    }

    #[test]
    fn the_game_reads_its_own_numbers() {
        assert_eq!([whole("12"), whole("-3"), whole(" 7x"), whole("x"), whole("")], [12, -3, 7, 0, 0]);
    }
}
