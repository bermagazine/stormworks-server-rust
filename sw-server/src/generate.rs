//! A new world, made from the game's files alone: the seed of the
//! configuration gives the tiles (`sw_core::worldgen`), the tiles' files
//! what is on them, the settings the rest. What a joining client is told of
//! it is what the original tells (`sub_1406EC5A0`), event for event, as
//! `tests/generate.rs` compares with recordings and saves of the original;
//! `reference/notes/world_generation.md` says what was read where.
//!
//! Not made: the characters, animals and creatures the original puts on
//! tiles as it loads them (`sub_1404D0840`).

use std::cell::RefCell;
use std::path::Path;

use sw_core::fish::Wildlife;
use sw_core::hash::{HashMap, HashSet};
use sw_core::minerals::{Deposit, Minerals};
use sw_core::worldgen::{self, Definition, Dlc, Layout, StaticVehicle, Tile};
use sw_proto::object::Body;
use sw_proto::world::{GameSettings, InventoryItem, IslandPosition, MapLabel, MapTile, RogueWave};
use sw_proto::{Event, Object, PoolItem, ServerHandshake};

use crate::config::ServerConfig;
use crate::world::World;

/// Its date: day, month, year (`sub_140205560`, `sub_140542F70`).
const DATE: [u32; 3] = [0, 5, 2032];
/// Where a character appears when the start tile says no place
/// (`sub_1406E7570`).
const NOWHERE: [f64; 3] = [0.0, 8.0, 0.0];
/// The square metres of the oil spill grid the original tells in event 66,
/// a byte for each: clean.
const OIL_SPILL: usize = 524_288;
/// A mineral deposit's pieces and countdown when it is new.
const DEPOSIT: (u32, f32) = (100, 120.0);
/// The moon's tiles the map is told of (`sub_1406EC5A0`): 32 by 32 of them.
const MOON_MAP: (i32, i32) = (184, -16);
/// The object an item marker makes that is not kept among the world's
/// objects (`sub_1404CF020`).
const NO_OBJECT: u32 = 60;
/// The lands that are not whole rectangles: what of them has no file is
/// open sea.
const LANDS: [&str; 3] = ["data/tiles/mega_island_", "data/tiles/arid_island_", "data/tiles/volcanic_"];
/// The threads that read the tiles' files.
const READERS: usize = 4;

/// What is read of a tile's files.
#[derive(Default)]
struct Files {
    definition: Definition,
    /// Where its trees stand.
    trees: Vec<(f32, f32)>,
}

/// Whether the game's files a world is made from are in `rom`.
pub fn possible(rom: &Path) -> bool {
    rom.join("data").join("tiles").join("island12.xml").is_file()
}

/// What a new world is made for.
#[derive(Debug, Clone)]
pub struct Plan {
    pub seed: u32,
    pub dlc: Dlc,
    pub settings: GameSettings,
    pub wildlife: bool,
    /// The parts of the server's mods with their flags (`sw_core::mods::load`).
    pub mod_parts: Vec<(String, u64)>,
}

impl Plan {
    /// What the configuration asks for.
    pub fn of(cfg: &ServerConfig, event_flags: u32) -> Plan {
        Plan {
            seed: cfg.seed,
            dlc: Dlc { arid: cfg.dlc_arid, space: cfg.dlc_space },
            settings: cfg.game_settings(event_flags),
            wildlife: cfg.wildlife_enabled,
            mod_parts: Vec::new(),
        }
    }
}

/// Makes a new world. An error names the folder that could not be read; a
/// file that could not is as one with nothing in it, and is logged.
pub fn generate(rom: &Path, plan: &Plan) -> Result<World, String> {
    let Plan { seed, dlc, settings, wildlife, mod_parts } = plan;
    let (seed, dlc) = (*seed, *dlc);
    let layout = read_layout(rom, seed, dlc)?;
    let files = read_files(rom, &layout);
    let of = |tile: &Tile| &files[&tile.name];
    let definition = |name: &str| files.get(name).map(|f| &f.definition);

    // Whose the tiles are: the start tile, and with the setting every one
    // that can be bought.
    let start = layout.start(&String::from_utf8_lossy(&settings.base_island)).or_else(|| layout.tile(0, 0));
    let owned = |tile: &Tile| start == Some(tile) || (settings.unlock_all_islands && of(tile).definition.is_purchasable);
    let spawn = start.and_then(|t| Some(on(t, of(t).definition.spawns.first()?))).unwrap_or(NOWHERE);

    // Clients are told the tiles of the first world, then the moon's.
    let told: Vec<&Tile> = (0..2).flat_map(|w| layout.tiles.iter().filter(move |t| t.world() == w)).collect();
    let islands = worldgen::islands(&layout, &definition);

    let mut items: Vec<PoolItem> = Vec::new();
    let mut tell = |event: Event| event.to_item().map(|item| items.push(item)).map_err(|e| e.to_string());
    tell(Event::SetCurrency { dword_10: settings.starting_currency, dword_14: crate::session::STARTING_RESEARCH })?;
    // Noon.
    tell(Event::SetTimeOfDay { value: (settings.day_length.wrapping_mul(3600) as f32 * 0.5) as i32 as u32 })?;
    tell(Event::SetGameDate { dword_10: DATE[0], dword_14: DATE[1], dword_18: DATE[2] })?;
    tell(Event::SetWeatherStepping { on: !settings.override_weather })?;
    tell(Event::SetTimeOfDayStepping { on: !settings.override_time })?;
    tell(Event::SetWildlifeEnabled { on: *wildlife })?;
    tell(Event::SpawnRogueWave(RogueWave::IDLE))?;
    tell(Event::InitialiseIslandPositions {
        islands: islands.iter().map(|&(x, y, floor)| IslandPosition { x, y, map_x: x as f32 * 4.0, map_y: y as f32 * 4.0, float_10: floor }).collect(),
    })?;
    tell(Event::InitialiseMapData {
        tiles: told.iter().filter(|t| on_map(t)).map(|t| map_tile(t, &of(t).definition, owned(t))).collect(),
        discovered: Vec::new(),
    })?;
    for t in &told {
        tell(Event::InitTile { x: t.x, y: t.y, name: t.name.clone().into_bytes(), flag: owned(t) })?;
    }
    tell(Event::LoadTreeStates { data: tree_states(&layout, &files) })?;
    tell(Event::LoadOilSpillStates { data: vec![0; OIL_SPILL] })?;
    tell(Event::LoadEnvState { blobs: environment(seed, &layout, &files, &islands, dlc.arid)? })?;
    let environment_told = items.len();
    let mut tell = |event: Event| event.to_item().map(|item| items.push(item)).map_err(|e| e.to_string());
    tell(Event::SetInventory { items: components(rom, mod_parts) })?;
    tell(Event::SetSleep { on: false })?;
    tell(Event::SyncCreativeMenuSettings(settings.creative_menu_settings()))?;
    tell(Event::SetWeatherParameters { values: [0.0; 4] })?;
    // The waves of the least breeze there is, until the weather says else.
    tell(Event::SetOceanWaveParams { values: [0.0, 0.07, 5e-5] })?;
    // No research unlocked yet (event 122 `set_unlocked_research`: an empty
    // list).
    items.insert(environment_told, PoolItem { type_id: 122, body: vec![0, 0] });

    let handshake = ServerHandshake { seed, settings: settings.encode().map_err(|e| e.to_string())?, ..ServerHandshake::default() };
    let objects = objects(seed, &layout, &files);
    let vehicles: HashMap<(i32, i32), Vec<StaticVehicle>> = layout
        .tiles
        .iter()
        .filter(|t| !of(t).definition.vehicles.is_empty())
        .map(|t| ((t.x, t.y), of(t).definition.vehicles.iter().map(|v| StaticVehicle { at: worldgen::on_tile(t, &v.at), ..v.clone() }).collect()))
        .collect();
    Ok(World::new(handshake, items, spawn, objects, vehicles))
}

/// The tiles of the seed, from the names of the files there are. As in the
/// original (`sub_1404D4430`), one without a file is not there, and others
/// may then stand elsewhere: which ones is logged.
fn read_layout(rom: &Path, seed: u32, dlc: Dlc) -> Result<Layout, String> {
    let dir = rom.join("data").join("tiles");
    let listing = sw_core::mods::file_names(rom, "data/tiles").map_err(|e| format!("{}: {e}", dir.display()))?;
    let known: HashSet<String> = listing.into_iter().map(|name| format!("data/tiles/{name}")).collect();
    let kinds: RefCell<HashMap<String, i32>> = RefCell::default();
    let kind = |name: &str| {
        *kinds.borrow_mut().entry(name.to_owned()).or_insert_with(|| {
            use std::io::Read;
            // The root element is at the start of the file.
            let mut head = Vec::new();
            let read = std::fs::File::open(sw_core::mods::file(rom, name)).and_then(|f| f.take(4096).read_to_end(&mut head));
            read.map_or(0, |_| Definition::read_kind(&String::from_utf8_lossy(&head)))
        })
    };
    let missing: RefCell<Vec<String>> = RefCell::default();
    let there = |name: &str| {
        let there = known.contains(name);
        if !there && !LANDS.iter().any(|land| name.starts_with(land)) && !missing.borrow().iter().any(|m| m == name) {
            missing.borrow_mut().push(name.to_owned());
        }
        there
    };
    let layout = worldgen::layout(seed, dlc, &there, &kind);
    let missing = missing.into_inner();
    if let Some(first) = missing.first() {
        crate::log_warn!("world: {} file(s) of tiles this world has are not in {} ({first} is the first): the map is another than the original's", missing.len(), rom.display());
    }
    Ok(layout)
}

/// Every file the world's tiles are made of, each read once.
fn read_files(rom: &Path, layout: &Layout) -> HashMap<String, Files> {
    let mut names: Vec<&str> = layout.tiles.iter().map(|t| t.name.as_str()).collect();
    names.sort_unstable();
    names.dedup();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let read = |name: &str| -> Files {
        let path = sw_core::mods::file(rom, name);
        let text = std::fs::read(&path).map_err(|e| e.to_string());
        let definition = text.and_then(|text| Definition::read(&String::from_utf8_lossy(&text))).unwrap_or_else(|e| {
            crate::log_warn!("world: {}: {e}; the tile has nothing on it", path.display());
            Definition::empty()
        });
        let instances = sw_core::mods::file(rom, &name.replace(".xml", "_instances.xml"));
        let trees = std::fs::read(instances).map_or_else(|_| Vec::new(), |text| worldgen::read_trees(&String::from_utf8_lossy(&text)));
        Files { definition, trees }
    };
    std::thread::scope(|s| {
        let threads: Vec<_> = (0..READERS)
            .map(|_| {
                s.spawn(|| {
                    let mut out = Vec::new();
                    while let Some(name) = names.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                        out.push(((*name).to_owned(), read(name)));
                    }
                    out
                })
            })
            .collect();
        threads.into_iter().flat_map(|t| t.join().expect("the files' reader does not panic")).collect()
    })
}

fn on(tile: &Tile, own: &[f64; 3]) -> [f64; 3] {
    let o = tile.origin();
    std::array::from_fn(|k| own[k] + o[k])
}

/// Whether the map has a tile: all of the first world's, the middle of the
/// moon's (`sub_1406EC5A0`).
fn on_map(tile: &Tile) -> bool {
    tile.world() == 0 || ((0..32).contains(&(tile.x - MOON_MAP.0)) && (0..32).contains(&(tile.y - MOON_MAP.1)))
}

fn map_tile(tile: &Tile, d: &Definition, owned: bool) -> MapTile {
    let points: Vec<[f64; 3]> = if d.is_purchasable { d.spawns.iter().map(|p| on(tile, p)).collect() } else { Vec::new() };
    let (middle, _) = tile.grid();
    MapTile {
        name: tile.name.clone().into_bytes(),
        qword_10: u64::from(middle.0 as u32) | u64::from(middle.1 as u32) << 32,
        world: tile.world() as u32,
        x: tile.x,
        y: tile.y,
        points_40: points.clone(),
        points_28: points,
        flag_88: owned,
        dword_8c: d.cost,
        labels: d.labels.iter().map(|(p, text, kind)| MapLabel { position: on(tile, p), text: text.clone().into_bytes(), kind: *kind }).collect(),
        items_70: Vec::new(),
    }
}

/// Event 62: every 500 m cell with trees, how many it has, and their
/// states (`u16` each, 0 for a tree that stands).
fn tree_states(layout: &Layout, files: &HashMap<String, Files>) -> Vec<u8> {
    let (mut cells, mut at) = (Vec::new(), HashMap::default());
    for tile in &layout.tiles {
        worldgen::count_trees(tile, &files[&tile.name].trees, &mut cells, &mut at);
    }
    let mut out = (cells.len() as u32).to_le_bytes().to_vec();
    for ((x, y), count) in cells {
        out.extend(x.to_le_bytes());
        out.extend(y.to_le_bytes());
        out.extend(count.to_le_bytes());
        out.resize(out.len() + 2 * count as usize, 0);
    }
    out
}

/// Event 65's six blobs: meteors, fallout and oil; ropes and nets; the
/// fish; the volcanos; the minerals; the oil spill's own state.
fn environment(seed: u32, layout: &Layout, files: &HashMap<String, Files>, islands: &[sw_core::ground::sea_floor::Island], arid: bool) -> Result<[Vec<u8>; 6], String> {
    let oil = worldgen::oil(seed, layout, islands, arid).write_blob(&[0; 8]).ok_or("the oil could not be written")?;
    let mut wildlife = Wildlife::new();
    wildlife.hotspots = worldgen::hotspots(seed, layout, islands);
    let (mut volcanos, mut count) = (Vec::new(), 0u16);
    let mut deposits = Vec::new();
    for tile in &layout.tiles {
        let d = &files[&tile.name].definition;
        for v in &d.volcanos {
            count += 1;
            write_volcano(&mut volcanos, tile, v);
        }
        deposits.extend(d.rocks.iter().map(|(kind, m)| Deposit { matrix: worldgen::on_tile(tile, m), kind: *kind, count: DEPOSIT.0, timer: DEPOSIT.1 }));
    }
    let volcanos = [&count.to_le_bytes()[..], &volcanos].concat();
    // The spill's textures as they start (`oil_chunk_index` 0, `src` 0,
    // `dst` 1, `src` 0, `dst` 1, `upl` 2).
    let spill = [0u32, 0, 1, 0, 1, 2].map(u32::to_le_bytes).concat();
    Ok([oil, vec![0; 12], wildlife.write_blob(), volcanos, Minerals::new(deposits).write_blob(), spill])
}

/// A volcano as event 65 and the saves have it: its tile, its place
/// (rounded to `f32` on the tile), and that it sleeps.
fn write_volcano(out: &mut Vec<u8>, tile: &Tile, v: &worldgen::Volcano) {
    out.extend(tile.x.to_le_bytes());
    out.extend(tile.y.to_le_bytes());
    for (own, origin) in v.at.iter().zip(tile.origin()) {
        out.extend((f64::from(*own as f32) + origin).to_le_bytes());
    }
    out.extend(v.radius.to_le_bytes());
    out.extend([0; 18]);
    out.extend((v.heightmap.len() as u16).to_le_bytes());
    out.extend(v.heightmap.as_bytes());
    for size in v.heightmap_size {
        out.extend(size.to_le_bytes());
    }
    out.extend(v.eruption_radius.to_le_bytes());
    // Whether it can erupt at all.
    out.push(u8::from(v.eruption_radius >= 1.0));
    out.extend([0; 20]);
}

/// The objects that lie about, numbered from 1 as the original makes them:
/// the tiles' own in the order of the tiles, then the loot.
fn objects(seed: u32, layout: &Layout, files: &HashMap<String, Files>) -> Vec<Object> {
    let mut out: Vec<Object> = Vec::new();
    let mut add = |body: Body, m: sw_core::tile_scene::Matrix| out.push(Object::new(out.len() as i32 + 1, body, m));
    for tile in &layout.tiles {
        for (kind, m) in &files[&tile.name].definition.objects {
            if *kind != NO_OBJECT {
                add(Body::Other(*kind), worldgen::on_tile(tile, m));
            }
        }
    }
    for ([x, y, z], loot_type) in worldgen::loot(seed, layout, &|name| files.get(name).map(|f| &f.definition)) {
        let mut m = sw_core::tile_scene::IDENTITY;
        m[12..15].copy_from_slice(&[x, y, z]);
        add(Body::Loot { loot_type }, m);
    }
    out
}

/// Event 128: the components there are, in the order of their files (as
/// Windows lists a directory: by capitals, so `_` after the letters), and
/// whether each is unlocked. Left out are those the original's registry
/// passes over: flags 0x80, 0x800 and 0x2000_0000 (`sub_1406EC5A0`). Those
/// of the mods come first (`sub_1403D3CE0`, `sub_1403D2B40`), unlocked when
/// the game's tech tree has no such name (`sub_1403D55D0`); a name the game
/// has too is not told again.
fn components(rom: &Path, mod_parts: &[(String, u64)]) -> Vec<InventoryItem> {
    const PASSED_OVER: u64 = 0x80 | 0x800 | 0x2000_0000;
    let dir = rom.join("data").join("definitions");
    // Without the folder there are none, which `main` says.
    let mut names: Vec<String> = std::fs::read_dir(&dir).into_iter().flatten().flatten().filter_map(|f| Some(f.file_name().to_str()?.strip_suffix(".xml")?.to_owned())).collect();
    names.sort_by_key(|n| format!("{n}.xml").to_ascii_uppercase());
    let mut out = Vec::with_capacity(mod_parts.len() + names.len());
    for (name, _) in mod_parts.iter().filter(|(_, flags)| flags & PASSED_OVER == 0) {
        let flag = sw_core::worldgen::unlocked_at_start(name) || !names.contains(name);
        out.push(InventoryItem { flag, name: name.clone().into_bytes() });
    }
    for name in names.into_iter().filter(|name| !mod_parts.iter().any(|(of_mod, _)| of_mod == name)) {
        let path = dir.join(format!("{name}.xml"));
        let text = std::fs::read(&path).unwrap_or_else(|e| {
            crate::log_warn!("world: {}: {e}", path.display());
            Vec::new()
        });
        let flags = sw_core::worldgen::root_flags(&String::from_utf8_lossy(&text));
        if flags as u64 & PASSED_OVER == 0 {
            out.push(InventoryItem { flag: sw_core::worldgen::unlocked_at_start(&name), name: name.into_bytes() });
        }
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::path::PathBuf;

    /// A game of three tiles and three components, in a folder of its own.
    pub(crate) fn small_game(name: &str) -> PathBuf {
        let rom = std::env::temp_dir().join(format!("sw-generate-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&rom);
        let write = |path: &str, text: &str| {
            let path = rom.join("data").join(path);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, text).unwrap();
        };
        write(
            "tiles/island12.xml",
            r#"<?xml version="1.0" encoding="UTF-8"?>
<definition is_island="true" is_purchasable="true" purchase_cost="1000" sea_floor_height="-20">
  <edit_areas><edit_area id="1" default_vehicle="bed" is_static="true" is_invisible_vehicle="true"><transform 30="10" 31="2" 32="3"/></edit_area>
    <edit_area id="2" default_vehicle="gone" is_static="true"/></edit_areas>
  <tile_markers><tile_marker marker_type="5"><transform 30="5" 31="24" 32="-7"/></tile_marker>
    <tile_marker marker_type="13" string_data="Home" icon="4"><transform 30="1"/></tile_marker></tile_markers>
  <dynamic_markers><dynamic_marker item_type="25"><transform 30="8" 31="3"/></dynamic_marker><dynamic_marker item_type="60"/></dynamic_markers>
  <mineral_rocks><mineral_rock ore_type="2"><transform 30="9"/></mineral_rock></mineral_rocks>
</definition>"#,
        );
        write("tiles/island12_instances.xml", r#"<trees><t><p x="1" y="0" z="2"/></t></trees>"#);
        write("tiles/island11.xml", r#"<definition is_island="true" is_purchasable="true" purchase_cost="500"/>"#);
        write("tiles/arid_island_0_0.xml", "<definition/>");
        write("definitions/seat.xml", r#"<definition name="Seat" flags="0"/>"#);
        write("definitions/jet_engine.xml", r#"<definition name="Jet" flags="0"/>"#);
        write("definitions/seat_old.xml", r#"<definition name="Old" flags="536870912"/>"#);
        write(
            "debris/bed.xml",
            r#"<?xml version="1.0" encoding="UTF-8"?><vehicle data_version="2" is_static="true" bodies_id="1"><authors/><bodies><body unique_id="1"><components><c d="seat"><o r="1,0,0,0,1,0,0,0,1" sc="1"/></c></components></body></bodies></vehicle>"#,
        );
        rom
    }

    fn plan(cfg: &ServerConfig) -> Plan {
        Plan::of(&ServerConfig { base_island: "data/tiles/island11.xml".into(), ..cfg.clone() }, 0)
    }

    fn decoded(world: &World, type_id: u32) -> Event {
        Event::decode_body(type_id, &mut sw_proto::Reader::new(world.recorded(type_id).unwrap_or_else(|| panic!("event {type_id}")))).unwrap()
    }

    #[test]
    fn a_world_is_made_of_the_games_files() {
        let rom = small_game("made");
        assert!(possible(&rom) && !possible(&rom.join("data")));
        let cfg = ServerConfig { seed: 7, starting_currency: 1234, day_length: 30, ..ServerConfig::default() };
        let mut world = generate(&rom, &plan(&cfg)).unwrap();
        assert_eq!(world.seed(), 7);
        assert_eq!(world.tiles(), [(0, 0, "data/tiles/island12.xml".to_owned()), (0, -1, "data/tiles/island11.xml".to_owned())]);
        assert_eq!(world.owned_tiles(), [(0, -1)], "the start tile is the players'");
        assert_eq!(world.spawn_position(), NOWHERE, "it does not say where they appear");
        assert_eq!(decoded(&world, 98), Event::SetCurrency { dword_10: 1234, dword_14: 5 });
        assert_eq!(decoded(&world, 87), Event::SetTimeOfDay { value: 54_000 });
        let Event::InitialiseMapData { tiles, .. } = decoded(&world, 72) else { panic!() };
        assert_eq!(tiles.iter().map(|t| (t.dword_8c, t.points_28.len(), t.labels.len(), t.flag_88)).collect::<Vec<_>>(), [(1000, 1, 1, false), (500, 0, 0, true)]);
        assert_eq!(tiles[0].labels[0], MapLabel { position: [1.0, 0.0, 0.0], text: b"Home".to_vec(), kind: 4 });
        let Event::InitialiseIslandPositions { islands } = decoded(&world, 67) else { panic!() };
        assert_eq!(islands.iter().map(|i| (i.y, i.float_10)).collect::<Vec<_>>(), [(0, -20.0), (-1, -6.0)]);
        let Event::SetInventory { items } = decoded(&world, 128) else { panic!() };
        let items: Vec<(&str, bool)> = items.iter().map(|i| (std::str::from_utf8(&i.name).unwrap(), i.flag)).collect();
        assert_eq!(items, [("jet_engine", false), ("seat", true)]);
        let Event::LoadTreeStates { data } = decoded(&world, 62) else { panic!() };
        assert_eq!(data, [&1u32.to_le_bytes()[..], &[0; 8], &1u32.to_le_bytes(), &[0; 2]].concat());
        // The trees the fires go by are those.
        let mut forest = sw_core::forest::Forest::default();
        for (x, y, name) in world.tiles() {
            let trees = std::fs::read_to_string(rom.join(name.replace(".xml", "_instances.xml"))).unwrap_or_default();
            forest.plant((x, y), &sw_core::forest::read(&trees));
        }
        assert_eq!((forest.load(&data), forest.save()), (0, data));
        let Event::LoadEnvState { blobs } = decoded(&world, 65) else { panic!() };
        assert_eq!(Minerals::read_blob(&blobs[4]).unwrap().iter().map(|d| (d.kind, d.count, d.matrix[12])).collect::<Vec<_>>(), [(2, 100, 9.0)]);

        let objects = world.take_objects();
        assert_eq!((objects[0].id, objects[0].kind(), objects[0].position()), (1, 25, [8.0, 3.0, 0.0]));
        assert!(objects.len() > 1 && objects[1..].iter().all(|o| o.kind() == 24), "then the loot of the open sea");
        assert!(world.new_object_id() > objects.len() as i32);
        assert_eq!(world.tile_vehicle_names(), ["bed", "gone"]);
        assert_eq!(world.tile_vehicles(0, 0)[0].at[12..15], [10.0, 2.0, 3.0]);

        let all = Plan { settings: GameSettings { unlock_all_islands: true, ..plan(&cfg).settings }, ..plan(&cfg) };
        assert_eq!(generate(&rom, &all).unwrap().owned_tiles().len(), 2);

        // A game that was not copied whole: a tile cut short has nothing on
        // it, and there are no components.
        std::fs::write(rom.join("data/tiles/island12.xml"), "<definition is_island=\"true\"").unwrap();
        std::fs::remove_dir_all(rom.join("data/definitions")).unwrap();
        let world = generate(&rom, &all).unwrap();
        assert_eq!((world.tiles().len(), world.owned_tiles().len()), (2, 1));
        assert_eq!(decoded(&world, 128), Event::SetInventory { items: Vec::new() });
        std::fs::remove_dir_all(&rom).unwrap();
        assert!(generate(&rom, &all).is_err());
    }
}
