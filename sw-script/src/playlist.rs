//! What an addon's `playlist.xml` holds - its locations and their
//! components - and the zones the world makes of them, as the original
//! keeps them (1.15.27 addresses).
//!
//! * The location record (`sub_1404D62C0`): `+0 id`, `+8 tile`, `+24 name`,
//!   `+40 is_env_mod`, `+44 env_mod_spawn_num`, `+48` the components;
//!   components of type 9 are dropped when read.
//! * The component record (`sub_1404D26A0`): see [`Component`]; the offsets
//!   are given with each field.
//! * The zone record (`sub_1404D7C80`, 0x1B0 bytes, kept in the game's ring
//!   at `game+763032`): one for each component of type 0 or 10 of a
//!   location the world spawns. `server.getZones` writes it with
//!   `sub_1404D75A0`; `server.isInZone` tests it with `sub_1405AC4D0`.
//!
//! The Lua tables are written in the original's order of keys (the order a
//! table's keys come out of `pairs` depends on it).

use mlua::{Lua, Table, Value};

use crate::addon::Matrix;

/// The identity in the f32 layout of a component's matrices.
pub const IDENTITY_F32: [f32; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// One component of a location (`sub_1404D26A0`).
#[derive(Debug, Clone, PartialEq)]
pub struct Component {
    /// `+0` `component_type`: 0 zone, 1 object, 2 character, 3 vehicle,
    /// 4 flare, 5 fire, 6 loot, 7 button, 8 animal, 10 cargo zone,
    /// 11 path node, 12 creature (`sub_1404D2460`).
    pub kind: i32,
    /// `+4` `spawn_transform`, 16 f32 column after column (key `ij` is
    /// column `i`, row `j`); what is not written is the identity's.
    pub transform: [f32; 16],
    /// `+72` `spawn_bounds`: min x, y, z, max x, y, z (f64).
    pub bounds: [f64; 6],
    /// `+120` `id`.
    pub id: u32,
    /// `+124` `vehicle_parent_id`.
    pub vehicle_parent_id: u32,
    /// `+128` `vehicle_parent_transform`.
    pub parent_transform: [f32; 16],
    /// `+192`: `name`, or `cargo_zone_import_cargo_type` for type 10 - the
    /// tags, comma separated (`tags_full`).
    pub name: String,
    /// `+208` `display_name`.
    pub display_name: String,
    /// `+224` `is_sea_floor_object`.
    pub sea_floor: bool,
    /// `+225` `show_zone_on_map`.
    pub show_on_map: bool,
    /// `+256` `zone_type`.
    pub zone_type: i32,
    /// `+260` `zone_radius`, 2.5 when not written.
    pub zone_radius: f32,
    /// `+264` `dynamic_object_type`.
    pub dynamic_object_type: i32,
    /// `+268` `character_outfit_category`.
    pub outfit: i32,
    /// `+272` `character_type` (2: not interactable).
    pub character_type: i32,
    /// `+276` `character_special_outfit`.
    pub special_outfit: i32,
    /// `+280` `loot_type`.
    pub loot_type: i32,
    /// `+284` `animal_type`.
    pub animal_type: i32,
    /// `+288` `creature_type`.
    pub creature_type: i32,
    /// `+292` `spawn_local_offset`.
    pub local_offset: [f32; 3],
    /// `+304` `vehicle_file_name`.
    pub vehicle_file_name: String,
    /// `+320` `vehicle_file_store`.
    pub vehicle_file_store: i32,
    /// `+324..+330` `vehicle_is_static`, `_editable`, `_invulnerable`,
    /// `_show_on_map`, `_transponder_active`, `_modded`,
    /// `_component_modded`.
    pub vehicle_flags: [bool; 7],
    /// `+331` `is_fire_lit`, true when not written.
    pub fire_lit: bool,
    /// `+332` `is_explosion`.
    pub explosion: bool,
    /// `+336` `explosion_magnitude`, 1 when not written.
    pub explosion_magnitude: f32,
    /// `+340` `flare_hue`.
    pub flare_hue: f32,
    /// `+344` `is_flare_lit`, true when not written.
    pub flare_lit: bool,
    /// `+352` `vehicle_button_name`.
    pub vehicle_button_name: String,
    /// `+232` `graph_links`: the ids of the path nodes a node leads to.
    pub graph_links: Vec<u32>,
}

impl Default for Component {
    fn default() -> Component {
        Component {
            kind: 0,
            transform: IDENTITY_F32,
            bounds: [0.0; 6],
            id: 0,
            vehicle_parent_id: 0,
            parent_transform: IDENTITY_F32,
            name: String::new(),
            display_name: String::new(),
            sea_floor: false,
            show_on_map: false,
            zone_type: 0,
            zone_radius: 2.5,
            dynamic_object_type: 0,
            outfit: 0,
            character_type: 0,
            special_outfit: 0,
            loot_type: 0,
            animal_type: 0,
            creature_type: 0,
            local_offset: [0.0; 3],
            vehicle_file_name: String::new(),
            vehicle_file_store: 0,
            vehicle_flags: [false; 7],
            fire_lit: true,
            explosion: false,
            explosion_magnitude: 1.0,
            flare_hue: 0.0,
            flare_lit: true,
            vehicle_button_name: String::new(),
            graph_links: Vec::new(),
        }
    }
}

impl Component {
    /// The tags: `name` cut at every comma, empty pieces kept
    /// (`sub_1400CF520`).
    pub fn tags(&self) -> Vec<&str> {
        self.name.split(',').collect()
    }

    /// The spawn transform as the f64 matrix scripts see.
    pub fn transform_f64(&self) -> Matrix {
        self.transform.map(f64::from)
    }

    /// Where a component put at `m` stands (`sub_14052C080`, 1.15.33): its
    /// `spawn_local_offset` further, turned as `m` is, and an
    /// `is_sea_floor_object` as high above the sea's floor there
    /// (`sub_14022B3B0`) as it was above 0.
    pub fn placed(&self, m: Matrix, floor: impl Fn(f64, f64) -> Option<f32>) -> Matrix {
        let [ox, oy, oz] = self.local_offset.map(f64::from);
        let mut at = m;
        at[12] = m[0] * ox + m[4] * oy + m[8] * oz + m[12];
        at[13] = m[1] * ox + m[5] * oy + m[9] * oz + m[13];
        at[14] = m[2] * ox + m[6] * oy + m[10] * oz + m[14];
        if self.sea_floor {
            at[13] += f64::from(floor(at[12], at[14]).unwrap_or(0.0));
        }
        at
    }
}

/// The z about which the northern tiles are looked for (the f64
/// 0x40FBD50000000000 in 1.15.33's `sub_140602680`, `sub_140603410` and
/// `sub_140545600`).
pub const NORTH: f64 = 114_000.0;

/// `sub_140492050`: the tiles whose locations are placed from the far
/// north of the map.
pub fn northern(tile: &str) -> bool {
    tile == "data/tiles/island_41_underwater_mining.xml"
        || tile == "data/tiles/island_37_container_depot.xml"
        || tile.contains("arctic")
        || tile.contains("ice_shelf")
        || tile.contains("volcano")
}

/// The name `server.getLocationComponentData` gives a component type
/// (`sub_1404D2460`); 9 and what is unknown are "".
pub fn component_type_name(kind: i32) -> &'static str {
    match kind {
        0 | 10 | 11 => "zone",
        1 => "object",
        2 => "character",
        3 => "vehicle",
        4 => "flare",
        5 => "fire",
        6 => "loot",
        7 => "button",
        8 => "animal",
        12 => "creature",
        _ => "",
    }
}

/// One location of a playlist (`sub_1404D62C0`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Location {
    pub id: u32,
    /// The tile file it is made for, `data/tiles/<name>.xml`; empty for one
    /// in open sea.
    pub tile: String,
    pub name: String,
    /// Spawned by the world itself when it is created.
    pub env_mod: bool,
    /// How many of its tile it is spawned on; 0 for all of them.
    pub env_spawn_count: u32,
    pub components: Vec<Component>,
}

/// A zone of the world (`sub_1404D7C80`, the record of 0x1B0 bytes).
#[derive(Debug, Clone, PartialEq)]
pub struct Zone {
    /// `+0` the component's id.
    pub component_id: u32,
    /// `+4` the component's type (0 or 10).
    pub kind: i32,
    /// `+8` the vehicle it is fixed to, 0 for none.
    pub parent_vehicle_id: u32,
    /// `+24` the component's `vehicle_parent_transform`.
    pub parent_transform: [f32; 16],
    /// `+88` the component's `display_name`.
    pub name: String,
    /// `+104` the component's `name` (the tags as written).
    pub tags_full: String,
    /// `+152` where it is: the location's tile matrix times the
    /// component's spawn transform (`sub_1400CD240`).
    pub transform: Matrix,
    /// `+280` the component's `zone_type`.
    pub zone_type: i32,
    /// `+288..+336` the component's spawn bounds, min then max.
    pub bounds: [f64; 6],
    /// `+336` the component's `zone_radius`.
    pub radius: f32,
    /// `+400` the tags.
    pub tags: Vec<String>,
    /// `+424` `show_zone_on_map`.
    pub show_on_map: bool,
}

impl Zone {
    /// The zone a component of a location spawned at `tile` (the
    /// instance's matrix: identity turned, at the tile) makes
    /// (`sub_1404D7C80` with its last argument 1).
    pub fn new(component: &Component, tile: &Matrix, floor: impl Fn(f64, f64) -> Option<f32>) -> Zone {
        Zone::at(component, component.placed(crate::addon::multiply(tile, &component.transform_f64()), floor))
    }

    /// The zone a component makes at the place found for it
    /// (`record+152`, [`Component::placed`]).
    pub fn at(component: &Component, transform: Matrix) -> Zone {
        Zone {
            component_id: component.id,
            kind: component.kind,
            parent_vehicle_id: 0,
            parent_transform: component.parent_transform,
            name: component.display_name.clone(),
            tags_full: component.name.clone(),
            transform,
            zone_type: component.zone_type,
            bounds: component.bounds,
            radius: component.zone_radius,
            tags: component.tags().into_iter().map(str::to_owned).collect(),
            show_on_map: component.show_on_map,
        }
    }

    /// Whether every tag of `wanted` is one of the zone's
    /// (`sub_1405ABD40`); an empty filter takes every zone.
    pub fn has_tags(&self, filter: &str) -> bool {
        filter.is_empty() || filter.split(',').all(|tag| self.tags.iter().any(|t| t == tag))
    }

    /// Whether a point is inside the zone's box (`sub_1405AC4D0`): the
    /// point brought into the zone's frame by the inverse of its matrix
    /// (`sub_1400CD3C0`), then compared with the bounds.
    pub fn contains(&self, at: [f64; 3]) -> bool {
        let inv = crate::addon::invert(&self.transform);
        let [x, y, z] = at;
        let ly = x * inv[1] + y * inv[5] + z * inv[9] + inv[13];
        let lx = y * inv[4] + x * inv[0] + z * inv[8] + inv[12];
        let lz = x * inv[2] + y * inv[6] + z * inv[10] + inv[14];
        let [min_x, min_y, min_z, max_x, max_y, max_z] = self.bounds;
        lx >= min_x && max_x >= lx && ly >= min_y && max_y >= ly && lz >= min_z && max_z >= lz
    }
}

fn text(lua: &Lua, s: &str) -> mlua::Result<Value> {
    Ok(Value::String(lua.create_string(s)?))
}

fn matrix(lua: &Lua, m: &Matrix) -> mlua::Result<Value> {
    let table = lua.create_table_with_capacity(16, 0)?;
    for (i, v) in m.iter().enumerate() {
        table.raw_set(i + 1, *v)?;
    }
    Ok(Value::Table(table))
}

fn tag_list<'a>(lua: &Lua, tags: impl IntoIterator<Item = &'a str>) -> mlua::Result<Table> {
    let table = lua.create_table()?;
    for (k, tag) in tags.into_iter().enumerate() {
        table.raw_set(k as i64 + 1, text(lua, tag)?)?;
    }
    Ok(table)
}

/// The table `server.getZones` gives a zone (`sub_1404D75A0`).
pub fn zone_table(lua: &Lua, zone: &Zone) -> mlua::Result<Table> {
    let table = lua.create_table()?;
    table.set("name", text(lua, &zone.name)?)?;
    table.set("transform", matrix(lua, &zone.transform)?)?;
    if zone.kind == 0 || zone.kind == 10 {
        let size = lua.create_table()?;
        let [min_x, min_y, min_z, max_x, max_y, max_z] = zone.bounds;
        size.set("x", Value::Number(max_x - min_x))?;
        size.set("y", Value::Number(max_y - min_y))?;
        size.set("z", Value::Number(max_z - min_z))?;
        table.set("size", size)?;
        table.set("radius", Value::Number(f64::from(zone.radius)))?;
        table.set("type", Value::Integer(i64::from(zone.zone_type)))?;
    }
    table.set("parent_vehicle_id", Value::Integer(i64::from(zone.parent_vehicle_id)))?;
    table.set("parent_relative_transform", matrix(lua, &zone.parent_transform.map(f64::from))?)?;
    table.set("tags_full", text(lua, &zone.tags_full)?)?;
    table.set("tags", tag_list(lua, zone.tags.iter().map(String::as_str))?)?;
    Ok(table)
}

/// The table `server.getLocationData` gives (`sub_1405AD5F0`).
pub fn location_table(lua: &Lua, location: &Location) -> mlua::Result<Table> {
    let table = lua.create_table()?;
    table.set("name", text(lua, &location.name)?)?;
    table.set("tile", text(lua, &location.tile)?)?;
    table.set("env_spawn_count", Value::Integer(i64::from(location.env_spawn_count)))?;
    table.set("env_mod", location.env_mod)?;
    table.set("component_count", Value::Integer(location.components.len() as i64))?;
    Ok(table)
}

/// The table `server.getLocationComponentData` gives (`sub_1405AD8C0`).
pub fn component_table(lua: &Lua, component: &Component) -> mlua::Result<Table> {
    let table = lua.create_table()?;
    table.set("display_name", text(lua, &component.display_name)?)?;
    table.set("type", text(lua, component_type_name(component.kind))?)?;
    table.set("id", Value::Integer(i64::from(component.id)))?;
    table.set("dynamic_object_type", Value::Integer(i64::from(component.dynamic_object_type)))?;
    table.set("tags", tag_list(lua, component.tags())?)?;
    table.set("tags_full", text(lua, &component.name)?)?;
    table.set("transform", matrix(lua, &component.transform_f64())?)?;
    table.set("vehicle_parent_component_id", Value::Integer(i64::from(component.vehicle_parent_id)))?;
    table.set("character_outfit_type", Value::Integer(i64::from(component.outfit)))?;
    let interactable = component.character_type != 2;
    table.set("interactable", interactable)?;
    table.set("interactible", interactable)?;
    table.set("creature_type", Value::Integer(i64::from(component.creature_type)))?;
    table.set("animal_type", Value::Integer(i64::from(component.animal_type)))?;
    Ok(table)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn zone_at(x: f64, z: f64, bounds: [f64; 6], name: &str) -> Zone {
        let component = Component { kind: 0, bounds, name: name.into(), display_name: "pad".into(), ..Component::default() };
        Zone::new(&component, &crate::addon::translation([x, 0.0, z]), |_, _| None)
    }

    #[test]
    fn a_zones_tags_filter_and_box_are_the_originals() {
        let zone = zone_at(1000.0, -2000.0, [-5.0, -1.0, -5.0, 5.0, 1.0, 5.0], "type=mission_zone,size=small,");
        assert_eq!(zone.tags, ["type=mission_zone", "size=small", ""]);
        assert!(zone.has_tags(""));
        assert!(zone.has_tags("size=small,type=mission_zone"));
        assert!(!zone.has_tags("size=small,biome=arid"));
        assert!(zone.contains([1004.0, 0.5, -2005.0]));
        assert!(!zone.contains([1006.0, 0.0, -2000.0]));
        assert!(!zone.contains([1000.0, 1.5, -2000.0]));
    }

    #[test]
    fn a_turned_zone_is_tested_in_its_own_frame() {
        // A quarter turn about y (rotationY layout: x goes to -z).
        let mut component = Component { bounds: [-10.0, -1.0, -1.0, 10.0, 1.0, 1.0], ..Component::default() };
        component.transform = [0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        let zone = Zone::new(&component, &crate::addon::IDENTITY, |_, _| None);
        assert!(zone.contains([0.0, 0.0, -9.0]));
        assert!(!zone.contains([9.0, 0.0, 0.0]));
    }

    /// The component's own offset turns with the place it is put, and one
    /// on the sea floor stands on it.
    #[test]
    fn a_component_is_placed_with_its_offset_and_on_the_sea_floor() {
        let mut component = Component { local_offset: [2.0, 1.0, 0.0], ..Component::default() };
        let mut turned = crate::addon::translation([100.0, 5.0, 0.0]);
        turned[..3].copy_from_slice(&[0.0, 0.0, -1.0]);
        turned[8..11].copy_from_slice(&[1.0, 0.0, 0.0]);
        let at = component.placed(turned, |_, _| Some(-40.0));
        assert_eq!(at[12..15], [100.0, 6.0, -2.0]);
        component.sea_floor = true;
        let at = component.placed(turned, |x, z| { assert_eq!((x, z), (100.0, -2.0)); Some(-40.0) });
        assert_eq!(at[12..15], [100.0, -34.0, -2.0]);
        assert_eq!(component.placed(turned, |_, _| None)[13], 6.0);
    }

    #[test]
    fn the_type_names_are_the_originals() {
        assert_eq!([0, 3, 9, 10, 11, 12, 13].map(component_type_name), ["zone", "vehicle", "", "zone", "zone", "creature", ""]);
    }
}
