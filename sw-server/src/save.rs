//! What the server keeps between runs.
//!
//! The original writes its whole scene to `saves/<save_name>/scene.xml`,
//! and the characters of players are in it like every other object: that is
//! how a player finds his character as he left it after a restart. This
//! server's world is made again from its seed, or is a recording, so it
//! keeps what differs from that: the characters of the players, by Steam
//! account, each in the form it travels in (`Object::encode`). With `--persist`, event 98
//! also carries the shared money and research points in `world.bin`.
//!
//! The file is this server's own, not the original's, and has an entry for
//! each player; `addons.bin`, with one for each addon's `g_savedata`, is
//! made the same way:
//!
//! ```text
//! "stormworks-rs players 2\n" ("stormworks-rs g_savedata 2\n")
//! u32 count
//! count x { u32 length, u32 CRC-32 of the entry, the entry }
//! a player's entry: u64 account, the character
//! ```
//!
//! An entry that is damaged costs only itself: the file is copied aside
//! ([`open_players`], [`open_addons`]) and saving goes on.
//!
//! And, when asked for (`--persist`), what the players changed in the
//! world: the time of day and the menu's settings, the islands they own,
//! and the vehicles they put in - [`WorldSave`], in `world.bin` next to
//! the players' file. Its layout is in `reference/notes/save_format.md`,
//! 4.1. It is copied out of the world on the tick thread
//! ([`WorldSave::of`]) and written on a thread of its own ([`Saver`]).
//! Beside both, in [`MAP_FILE`], which map they are of ([`SavedMap`]).

use std::path::Path;
use std::sync::Arc;

use sw_core::definition::Catalog;
use sw_core::forest::ForestFire;
use sw_core::item::Item;
use sw_core::logic::weapon::Ammunition;
use sw_core::logic::{ButtonState, Logic};
use sw_core::path_graph::PlacedNode;
use sw_script::addon::TileInventory;
use sw_script::playlist::Zone;
use sw_proto::{Object, PoolItem, Transform};

use crate::config::ServerConfig;
use crate::handshake::{server_dlc_flags, DLC_ARID, DLC_SPACE, DLC_WEAPONS};
use crate::streamer;
use crate::vehicle::{Definition, FromWorkbench, KeptState, Record, Vehicle, VehicleState};
use crate::world::World;

const PLAYERS_MAGIC: &[u8] = b"stormworks-rs players 2\n";
const ADDONS_MAGIC: &[u8] = b"stormworks-rs g_savedata 2\n";
/// The players' file before its entries had checksums: count x { u64
/// account, u32 length, the character }.
const PLAYERS_MAGIC_OLD: &[u8] = b"stormworks-rs players 1\n";

/// The DLCs that are land.
const LANDS: u32 = DLC_ARID | DLC_SPACE;

/// A file of entries that do not depend on one another.
fn write_entries(magic: &[u8], entries: &[Vec<u8>]) -> Vec<u8> {
    let mut out = Out(magic.to_vec());
    out.u32(entries.len() as u32);
    for entry in entries {
        out.u32(entry.len() as u32);
        out.u32(crc32(entry));
        out.0.extend(entry);
    }
    out.0
}

/// The entries of [`write_entries`] after the magic that are as they were
/// written, and how many are not (at least 1 when anything is damaged).
/// Behind a damaged one the next is looked for byte by byte.
fn read_entries(rest: &[u8]) -> (Vec<&[u8]>, usize) {
    let Some((count, mut rest)) = rest.split_first_chunk::<4>() else { return (Vec::new(), 1) };
    // A count that is not to be believed is itself what is damaged.
    let count = Some(u32::from_le_bytes(*count) as usize).filter(|n| *n <= rest.len() / 9);
    // What may be summed in the search below: about a second's worth.
    let mut budget = (1usize << 28).max(4 * rest.len());
    let mut entry_at = |rest: &[u8]| -> (Option<usize>, bool) {
        let Some(head) = rest.first_chunk::<8>() else { return (None, false) };
        let word = |at: usize| u32::from_le_bytes([head[at], head[at + 1], head[at + 2], head[at + 3]]);
        let len = word(0) as usize;
        let Some(entry) = rest[8..].get(..len).filter(|e| !e.is_empty() && e.len() <= budget) else { return (None, false) };
        budget -= len;
        (Some(8 + len), crc32(entry) == word(4))
    };
    let (mut entries, mut skipped, mut searching) = (Vec::new(), false, false);
    while !rest.is_empty() {
        let (end, whole) = entry_at(rest);
        rest = match end {
            Some(end) if whole => {
                entries.push(&rest[8..end]);
                searching = false;
                &rest[end..]
            }
            // Its length holds good when a whole one follows, or nothing;
            // else the next whole one is looked for byte by byte.
            Some(end) if !searching && (end == rest.len() || entry_at(&rest[end..]).1) => {
                skipped = true;
                &rest[end..]
            }
            _ => {
                (skipped, searching) = (true, true);
                &rest[1..]
            }
        };
    }
    let missing = count.and_then(|n| n.checked_sub(entries.len())).unwrap_or(1);
    (entries, missing.max(usize::from(skipped)))
}

/// The file as bytes.
pub fn encode(characters: &[(u64, Object)]) -> Vec<u8> {
    let entry = |(account, character): &(u64, Object)| Some([&account.to_le_bytes()[..], &character.encode().ok()?].concat());
    write_entries(PLAYERS_MAGIC, &characters.iter().filter_map(entry).collect::<Vec<_>>())
}

/// Reads the file's bytes. An entry that is damaged, or not a character as
/// this version knows them, is left out and counted, so that one bad entry
/// does not cost everybody else theirs.
pub fn decode(data: &[u8]) -> Result<(Vec<(u64, Object)>, usize), String> {
    let (entries, mut bad) = match (data.strip_prefix(PLAYERS_MAGIC), data.strip_prefix(PLAYERS_MAGIC_OLD)) {
        (Some(rest), _) => {
            let (entries, bad) = read_entries(rest);
            (entries.into_iter().filter_map(|e| e.split_first_chunk::<8>()).map(|(account, character)| (*account, character)).collect(), bad)
        }
        (_, Some(rest)) => old_players(rest),
        _ => return Err("not a players file of this server".into()),
    };
    let mut characters: Vec<(u64, Object)> = Vec::new();
    for (account, bytes) in entries {
        let account = u64::from_le_bytes(account);
        match Object::decode(bytes) {
            Some(character) if characters.iter().all(|(a, _)| *a != account) => characters.push((account, character)),
            _ => bad += 1,
        }
    }
    Ok((characters, bad))
}

/// The entries of a file without checksums, up to where it is cut short.
fn old_players(rest: &[u8]) -> (Vec<([u8; 8], &[u8])>, usize) {
    let mut r = In(rest);
    let count = r.u32().map_or(1, |n| n as usize);
    let mut entries = Vec::new();
    while entries.len() < count {
        let entry = r.take::<8>().and_then(|account| Ok((account, r.bytes()?)));
        let Ok(entry) = entry else { break };
        entries.push(entry);
    }
    let missing = if count > rest.len() { 1 } else { count - entries.len() };
    (entries, missing.max(usize::from(!r.0.is_empty())))
}

/// The addons' `g_savedata` as a file.
pub fn encode_addons(addons: &[(String, sw_script::savedata::Saved)]) -> Vec<u8> {
    write_entries(ADDONS_MAGIC, &addons.iter().map(sw_script::savedata::encode).collect::<Vec<_>>())
}

/// Reads what [`encode_addons`] made, and how many entries do not read.
pub fn decode_addons(data: &[u8]) -> Result<(Vec<(String, sw_script::savedata::Saved)>, usize), String> {
    let Some(rest) = data.strip_prefix(ADDONS_MAGIC) else { return sw_script::savedata::decode_old(data) };
    let (entries, bad) = read_entries(rest);
    let count = entries.len();
    let addons: Vec<_> = entries.into_iter().filter_map(|e| sw_script::savedata::decode(e).ok()).collect();
    let bad = bad + count - addons.len();
    Ok((addons, bad))
}

/// Reads the players file. No file is no characters.
pub fn load(path: &Path) -> Result<(Vec<(u64, Object)>, usize), String> {
    match std::fs::read(path) {
        Ok(data) => decode(&data),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok((Vec::new(), 0)),
        Err(e) => Err(e.to_string()),
    }
}

/// What a start has of one of the files of entries.
#[derive(Debug)]
pub struct Opened<T> {
    pub entries: Vec<T>,
    /// What is wrong with it, for the log; nothing for a good one.
    pub notes: Vec<String>,
    /// Whether it may be written: not where that would be over a damaged
    /// one that could not be copied aside.
    pub writable: bool,
}

/// Reads the players' file at the start.
pub fn open_players(path: &Path) -> Opened<(u64, Object)> {
    open_entries(path, "character(s) of players", decode, encode)
}

/// The seats of characters whose world did not come back with them: its
/// vehicles' numbers mean others now.
pub fn without_seats(characters: &mut [(u64, Object)]) {
    for (_, character) in characters {
        if let sw_proto::object::Body::Character { vitals, .. } = &mut character.body {
            vitals.attach.vehicle_seat = Default::default();
        }
    }
}

/// Reads the addons' `g_savedata` at the start.
pub fn open_addons(path: &Path) -> Opened<(String, sw_script::savedata::Saved)> {
    open_entries(path, "addon(s)' g_savedata", decode_addons, encode_addons)
}

/// Reads a file of entries. A damaged one is copied aside, and what of it
/// still reads takes its place at once.
fn open_entries<T>(path: &Path, what: &str, decode: impl Fn(&[u8]) -> Result<(Vec<T>, usize), String>, encode: impl Fn(&[T]) -> Vec<u8>) -> Opened<T> {
    let data = match std::fs::read(path) {
        Ok(data) => data,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Opened { entries: Vec::new(), notes: Vec::new(), writable: true },
        Err(e) => {
            let (then, writable) = match put_aside(path) {
                Ok(aside) => (format!("it is {} now, and a new one is written from now on", aside.display()), true),
                Err(e) => (format!("it could not be moved aside ({e}) and is not written in this run"), false),
            };
            return Opened { entries: Vec::new(), notes: vec![format!("{} could not be read: {e}; {then}", path.display())], writable };
        }
    };
    let (entries, why) = match decode(&data) {
        Ok((entries, 0)) => return Opened { entries, notes: Vec::new(), writable: true },
        Ok((entries, bad)) => (entries, format!("{bad} entry(ies) could not be read")),
        Err(e) => (Vec::new(), e),
    };
    let found = format!("{} is damaged: {why}; {} {what} could be read and are kept", path.display(), entries.len());
    let aside = free_name(path);
    let (note, writable) = match write_whole(&aside, &data).and_then(|()| write_whole(path, &encode(&entries))) {
        Ok(()) => (format!("{found}. The damaged file is {} now, and saving goes on", aside.display()), true),
        Err(e) => (format!("{found}. It could not be copied to {} ({e}): it is left as it is and not written in this run", aside.display()), false),
    };
    Opened { entries, notes: vec![note], writable }
}

/// Writes the players file: next to it first, then in its place, so that a
/// crash while writing leaves the old file.
pub fn store(path: &Path, characters: &[(u64, Object)]) -> std::io::Result<()> {
    write_whole(path, &encode(characters))
}

/// Writes a file so that it is either the old one or the new one, never a
/// part of the new: next to it first (`<file>.new`), onto the disk, then
/// renamed over it. Whose it is and who may read it stay as they were: the
/// configuration has the server's password in it.
pub fn write_whole(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    use std::io::Write;
    let mut temporary = path.as_os_str().to_owned();
    temporary.push(".new");
    let temporary = Path::new(&temporary);
    let mut file = std::fs::File::create(temporary)?;
    #[cfg(unix)]
    if let Ok(old) = std::fs::metadata(path) {
        use std::os::unix::fs::{fchown, MetadataExt};
        // Another's stays another's only where root writes it.
        let _ = fchown(&file, Some(old.uid()), Some(old.gid()));
        file.set_permissions(old.permissions())?;
    }
    file.write_all(bytes)?;
    file.sync_all()?;
    drop(file);
    std::fs::rename(temporary, path)
}

/// The file beside `world.bin` and `players.bin` that says which map they
/// are of: [`SavedMap`], a line of text for each of its values.
pub const MAP_FILE: &str = "map.txt";

/// What makes a save's map. The original's `scene.xml` has it - `<scene
/// dlc>` (`sub_1405477A0`), `<tiles seed>`, `<game_mode_settings
/// base_island unlock_all_islands>` (`sub_140546A20`) - and a load takes
/// it from there, whatever the configuration says by then
/// (`sub_140613030`, `sub_1406E7570`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SavedMap {
    pub seed: u32,
    /// The DLCs, as the handshake has them (`server_dlc_flags`).
    pub dlc: u32,
    pub base_island: String,
    pub unlock_all_islands: bool,
}

impl SavedMap {
    /// The map the configuration asks for.
    pub fn of(cfg: &ServerConfig) -> SavedMap {
        SavedMap { seed: cfg.seed, dlc: server_dlc_flags(cfg), base_island: cfg.base_island.clone(), unlock_all_islands: cfg.unlock_all_islands }
    }

    /// The map of a recording, from its handshake; the weapons, which are
    /// no land, and what an older recording does not say are the
    /// configuration's.
    pub fn of_recording(world: &World, cfg: &ServerConfig) -> SavedMap {
        let mut map = SavedMap { seed: world.seed(), dlc: world.recorded_dlc() & LANDS | server_dlc_flags(cfg) & !LANDS, ..SavedMap::of(cfg) };
        if let Some(settings) = world.settings() {
            map.base_island = String::from_utf8_lossy(&settings.base_island).into_owned();
            map.unlock_all_islands = settings.unlock_all_islands;
        }
        map
    }

    /// Makes the configuration ask for this map.
    pub fn put_into(&self, cfg: &mut ServerConfig) {
        cfg.seed = self.seed;
        cfg.dlc_weapons = self.dlc & DLC_WEAPONS != 0;
        cfg.dlc_arid = self.dlc & DLC_ARID != 0;
        cfg.dlc_space = self.dlc & DLC_SPACE != 0;
        cfg.base_island.clone_from(&self.base_island);
        cfg.unlock_all_islands = self.unlock_all_islands;
    }

    /// The map to use with what is kept in a save's folder: `wanted`, the
    /// configuration's or that of a recording, when nothing is; else the
    /// one the save is of. An error is what to tell the operator when that
    /// is not known, or not the recording's.
    pub fn for_save(dir: &Path, wanted: SavedMap, recorded: bool) -> Result<SavedMap, String> {
        if !["world.bin", "players.bin"].iter().any(|file| dir.join(file).exists()) {
            return Ok(wanted);
        }
        let new_world = "for a new world give another save_name in the configuration, or move the folder away";
        match (SavedMap::load(dir)?, recorded) {
            (Some(map), false) => Ok(map),
            (Some(map), true) if (map.seed, map.dlc & LANDS) == (wanted.seed, wanted.dlc & LANDS) => Ok(map),
            (Some(map), true) => Err(format!(
                "{} is of another map (seed {}, dlc {}) than the recording (seed {}, dlc {}): start without --world; {new_world}",
                dir.display(),
                map.seed,
                map.dlc,
                wanted.seed,
                wanted.dlc
            )),
            (None, true) => Ok(wanted),
            (None, false) => Err(format!(
                "{} does not say which map it is of (there is no {MAP_FILE}): it was made in a recorded world. Start once more with that recording (--world), which writes it down; {new_world}",
                dir.display()
            )),
        }
    }

    /// Reads a save's [`MAP_FILE`]. No file is no map.
    pub fn load(dir: &Path) -> Result<Option<SavedMap>, String> {
        let path = dir.join(MAP_FILE);
        let text = match std::fs::read_to_string(&path) {
            Ok(text) => text,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(format!("{}: {e}", path.display())),
        };
        let value = |key: &str| {
            let of_key = |line: &str| line.strip_prefix(key)?.strip_prefix(' ').map(|v| v.trim().to_owned());
            text.lines().find_map(of_key).ok_or_else(|| format!("{} does not say its {key}", path.display()))
        };
        let number = |key: &str| value(key)?.parse().map_err(|_| format!("{}: its {key} is not a number", path.display()));
        let map = SavedMap { seed: number("seed")?, dlc: number("dlc")?, base_island: value("base_island")?, unlock_all_islands: value("unlock_all_islands")? == "true" };
        // Not in a file written before it was.
        if value("check").is_ok_and(|check| check != map.check()) {
            return Err(format!("{} is damaged: it is not what its last line, \"check\", was made of. If it was changed on purpose, take that line out", path.display()));
        }
        Ok(Some(map))
    }

    /// Writes a save's [`MAP_FILE`], unless it is there already.
    pub fn store(&self, dir: &Path) -> std::io::Result<()> {
        let (path, text) = (dir.join(MAP_FILE), format!("{self}\ncheck {}\n", self.check()));
        if std::fs::read(&path).is_ok_and(|there| there == text.as_bytes()) {
            return Ok(());
        }
        std::fs::create_dir_all(dir)?;
        write_whole(&path, text.as_bytes())
    }

    fn check(&self) -> String {
        format!("{:08x}", crc32(self.to_string().as_bytes()))
    }
}

impl std::fmt::Display for SavedMap {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let SavedMap { seed, dlc, base_island, unlock_all_islands } = self;
        write!(f, "seed {seed}\ndlc {dlc}\nbase_island {base_island}\nunlock_all_islands {unlock_all_islands}")
    }
}

/// Writes the addons' `g_savedata` beside a save's world file
/// (`addons.bin`): none at all takes away what an earlier save left there.
/// Without addons in this run (`None`) what the server's own save has stays
/// for later, and goes along into one of another name.
pub fn store_addons(world: &Path, own: &Path, saved: Option<&[(String, sw_script::savedata::Saved)]>) -> std::io::Result<()> {
    let path = world.with_file_name("addons.bin");
    let bytes = match saved {
        Some([]) => None,
        Some(saved) => Some(encode_addons(saved)),
        None if world == own => return Ok(()),
        None => std::fs::read(own.with_file_name("addons.bin")).ok(),
    };
    match bytes {
        Some(bytes) => write_whole(&path, &bytes),
        None => std::fs::remove_file(&path).or_else(|e| if e.kind() == std::io::ErrorKind::NotFound { Ok(()) } else { Err(e) }),
    }
}

// ---------------------------------------------------------------------
// The world: what players changed in it (`reference/notes/save_format.md`, 4).
// ---------------------------------------------------------------------

const WORLD_MAGIC: &[u8] = b"stormworks-rs world 1\n";
const WORLD_EXT_MAGIC: u32 = 0x5357_4631; // "SWF1", fuel-only stocks, day length, then rods.
const WORLD_EXT_V2_MAGIC: u32 = 0x5357_4632; // "SWF2", complete tile inventories, day length, then rods.
const WORLD_EXT_V3_MAGIC: u32 = 0x5357_4633; // "SWF3", as SWF2 with the vehicles' records before the rods.
const WORLD_EXT_V4_MAGIC: u32 = 0x5357_4634; // "SWF4", as SWF3 with the vehicles' ammunition and the researched components after the records.
const WORLD_EXT_V5_MAGIC: u32 = 0x5357_4635; // "SWF5", as SWF4 with the addons' part of the world before the rods.
const WORLD_EXT_V6_MAGIC: u32 = 0x5357_4636; // "SWF6", as SWF5 with the vehicles' ids and documents and the scene before the rods.
const WORLD_EXT_V7_MAGIC: u32 = 0x5357_4637; // "SWF7", as SWF6 with the ropes after the scene.

const WORLD_EXT_V8_MAGIC: u32 = 0x5357_4638; // "SWF8", as SWF7 with the weather's clock, the discovered tiles and the vehicles' states and bodies after the ropes.

/// The events of the world a player changes and the server keeps for who
/// joins later (`Sessions::menu`): the environment (65: the fish, the oil
/// and mineral deposits, the volcanoes, as `Sessions::world_to_keep` puts
/// them in; 66, the oil on the sea, is added there when there is any), the
/// time of day (87), the date (88: the original's save has `day`, `month`,
/// `year` of its clock, `sub_1401B3DA0`; the month is the season of the
/// weather's temperature), whether it goes on (89), the weather (90), the
/// menu's switches of the environment (93), currency/research (98), unlocked
/// research (122), active research (125), component inventory (128), and
/// custom menu settings (135).
pub const KEPT_EVENTS: [u32; 11] = [65, 87, 88, 89, 90, 93, 98, 122, 125, 128, 135];
const MENU_EVENT: u32 = 135;
/// The components and whether each is unlocked
/// ([`World::restore_components`]).
const COMPONENTS_EVENT: u32 = 128;
/// The state of the trees, kept once any burnt or fell
/// (`Sessions::world_to_keep`; the original's `tree_state.bin`).
const TREES_EVENT: u32 = 62;
/// The event of the oil on the sea (half a megabyte): kept only when a
/// world has or had some.
pub const OIL_SPILL_EVENT: u32 = 66;
/// The menu settings' number in the file: what it was up to v1.15.27, so
/// that saves made then still read.
const MENU_EVENT_IN_FILE: u32 = 136;
/// Not an event: the entry among them that has the forest fires the addons
/// know of ([`WorldSave::forest_fires`]); a server that does not know it
/// passes it over.
const FOREST_FIRES_IN_FILE: u32 = 0x5357_0001;

/// More than this many of anything is not a file of ours.
const MAX_ENTRIES: usize = 1_000_000;

/// What is kept of the world between runs.
#[derive(Debug, Clone, PartialEq)]
pub struct WorldSave {
    /// The time of day in ticks, and whether it stands.
    pub time_of_day: u32,
    pub time_stands: bool,
    /// The kept events ([`KEPT_EVENTS`]) as the world has them now.
    pub events: Vec<PoolItem>,
    /// The custom menu's settings as the configuration made them when this
    /// was saved: an admin who has changed the configuration since gets
    /// the configuration's, not the saved ones.
    pub config_menu: Option<Vec<u8>>,
    /// The tiles the players own.
    pub owned: Vec<(i32, i32)>,
    pub vehicles: Vec<SavedVehicle>,
    /// The state the server left each tile in when it let it go
    /// (`crate::tiles`; the original's `working_server/tiles/*.bin`), as
    /// event 71 carries it. Written after the vehicles: a file written
    /// before has none.
    pub tiles: Vec<((i32, i32), Vec<u8>)>,
    /// Diesel and jet fuel remaining in old fuel-only saves, in that order.
    /// New saves store the complete [`WorldSave::tile_inventory`] rows.
    pub tile_fuel: Vec<((i32, i32), [f32; 2])>,
    /// Complete per-tile warehouse contents: coal, uranium, diesel, jet, solid.
    pub tile_inventory: Vec<((i32, i32), TileInventory)>,
    /// The world's drill rods (objects of type 73, `oil.md` 3), where
    /// they lay: the original saves each rod's record (`drill_rod_data/d`)
    /// and its object, not what held it; the parts take hold again by
    /// their own ticks. The rods are the final section of a new file.
    pub rods: Vec<SavedRod>,
    /// The settings' `day_length` (minutes): the configuration's when this
    /// was saved, and the one the game had, as the menu (request 75) or an
    /// addon left it. The original's save has the game's (`<game_mode_settings
    /// day_length>`, `sub_1401B1430`) and a load takes it over the
    /// configuration's; here, as for the menu's settings, an admin who has
    /// changed the configuration since gets the configuration's. Written
    /// immediately before the final drill-rods section.
    pub day_length: Option<(u32, u32)>,
    /// What addons made of the world; `None` when none were loaded and in
    /// a file written before it was kept.
    pub addon_world: Option<AddonWorld>,
    /// The components researched by name that event 128 does not list
    /// ([`World::researched`]).
    pub researched: Vec<String>,
    /// The forest fires the addons were told of and that still burn (the
    /// original's `missions_global/tracked_fires`, v1.15.33
    /// `sub_140531A40`). Written among the events.
    pub forest_fires: Vec<ForestFire>,
    /// The world's objects and counters. With it the file holds all that
    /// stands in the world, and the vehicles keep their ids; `None` from a
    /// file written before, whose vehicles come back with new ones.
    pub scene: Option<Scene>,
    /// The weather's clock (the original's `game_data@weather`,
    /// `sub_140205E90`); `None` from a file written before it was kept.
    /// Written with the scene, as the next.
    pub weather_clock: Option<u32>,
    /// The tiles discovered, both worlds' (`<discovered_tiles>` of `<tiles>`
    /// and of its `<moon>`, `sub_1404D69B0`).
    pub discovered: Vec<(i32, i32)>,
}

/// What `scene.xml` has beside the vehicles' records and the addons' part
/// (1.15.33): `<vehicles vehicle_counter group_counter>` and `<dynamics
/// object_counter>` with every object. Loading it, the world is that and
/// nothing it was made with (`sub_140613030`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Scene {
    pub vehicle_counter: u32,
    pub group_counter: u32,
    pub next_object_id: i32,
    /// Every object but the players' characters (the players' file) and
    /// the drill rods ([`WorldSave::rods`]).
    pub objects: Vec<Object>,
    /// The names addons gave objects (`obj+1224`).
    pub names: Vec<(u32, String)>,
    /// The recorded vehicles that are still only what clients are told of
    /// them ([`World::ghosts`]): the others of the recording are among the
    /// vehicles, or gone.
    pub ghosts: Vec<u32>,
    /// [`AddonWorld::bare`], of a world no addon ran in since.
    pub bare: bool,
    /// How many objects of the file did not read and are not here.
    pub unread: usize,
    /// `None` from a file written before they were kept: the vehicles then
    /// have those of their documents.
    pub ropes: Option<KeptRopes>,
}

/// Every rope, net and sail, as the original's `<ropes>` has them.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct KeptRopes {
    /// In the form of event 65's second blob (`sub_14047FE20` writes both).
    pub records: Vec<u8>,
    /// The vehicles whose documents have links that were not looked at yet:
    /// they never were in the world.
    pub open: Vec<u32>,
}

/// The addons' part of the world that the original's `scene.xml` keeps
/// (1.15.33): every zone, those of the environment locations too
/// (`<cargo>`, `sub_14052B160`), the path nodes (`tiles/addon_nodes`) and
/// the counter of `server.getMapID` (`scene@script_ui_id_counter`). With
/// it the environment locations are not spawned again (`sub_140613030`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct AddonWorld {
    pub map_ids: i64,
    pub zones: Arc<Vec<Zone>>,
    pub nodes: Arc<Vec<PlacedNode>>,
    /// The ids the saved vehicles had, in their order: the vehicles come
    /// back with new ones, and a zone's parent is found by its old one.
    pub vehicles: Vec<u32>,
    /// The names addons gave objects ([`Scene::names`] in the file).
    pub object_names: Vec<(u32, String)>,
    /// It is from a file written when of the environment locations only
    /// the zones and the path nodes were made: the rest is still to be.
    pub bare: bool,
}

impl AddonWorld {
    /// The zones' parents by their vehicles' new ids (`sub_14052D320`); a
    /// vehicle that is gone is no parent.
    fn renumber(&mut self, new: &[(u32, u32)]) {
        if self.zones.iter().any(|z| z.parent_vehicle_id != 0) {
            for zone in Arc::make_mut(&mut self.zones).iter_mut().filter(|z| z.parent_vehicle_id != 0) {
                zone.parent_vehicle_id = new.iter().find(|(old, _)| *old == zone.parent_vehicle_id).map_or(0, |(_, id)| *id);
            }
        }
        self.vehicles.clear();
    }
}

/// A drill rod as it is kept: its object's transform (rows, its centre
/// last) and its length in 10 m segments.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SavedRod {
    pub transform: [f64; 16],
    pub segments: i32,
}

/// A vehicle a player put into the world.
#[derive(Debug, Clone, PartialEq)]
pub struct SavedVehicle {
    pub name: String,
    /// Its `<vehicle>` document, packed, as clients are sent it; vehicles
    /// made of one document share it, in the file too.
    pub definition: Arc<Vec<u8>>,
    pub transform: Transform,
    /// Where each of its bodies is: the place of its centre of mass and
    /// how it is turned.
    pub poses: Vec<([f64; 3], [f32; 4])>,
    pub workbench: Option<FromWorkbench>,
    pub buttons: Vec<ButtonState>,
    /// What each holder of equipment has: body, a cell of it, the item.
    pub holders: Vec<(u32, [i32; 3], Item)>,
    /// The group of vehicles one spawn made of a document, as it was
    /// numbered when saved: vehicles saved one after the other with the
    /// same group come back as one group again. 0 in a file written before
    /// documents were cut: each vehicle is a group of its own.
    pub group: u32,
    /// Its record's flags and tags (`V+208` on_map, `+209`
    /// player_created (`sub_1404A89D0`), `+214` is_editable,
    /// `+215` is_invulnerable, `+216` is_mission, the addon tags and
    /// bounds), which the original saves with the record (`is_editable`,
    /// decompile line 679003): a vehicle an addon locked is still locked
    /// after a restart. `None` from a file written before they were kept:
    /// it comes back as a player's fresh spawn has it.
    pub record: Option<Record>,
    /// The account of the player who spawned it ([`Vehicle::owner`]); 0 from
    /// a file written before it was kept.
    pub owner: u64,
    /// The rounds of its weapons, which the original keeps in the vehicle's
    /// state file. `None` from a file written before they were kept: they
    /// come back full.
    pub ammunition: Option<Vec<Ammunition>>,
    /// Its next load is a first spawn (`V+212`, which the original saves
    /// as `is_first_spawn`, `sub_1404A89D0`): so of one not loaded yet, and
    /// of one that only a batch ever loaded.
    pub to_load: bool,
    /// Its id (`V+4`), by which the addons' `g_savedata` name it; 0 from a
    /// file written before ids were kept, as with all that follows.
    pub id: u32,
    pub kept: KeptFlags,
    /// Its tooltip (`V+152`, saved as `custom_tooltip`, `sub_1404A89D0`).
    pub tooltip: Vec<u8>,
    /// Its `<id>_state.xml`: what flag 4 of it has, and what flag 2 has of
    /// its rigid bodies. `None` for a vehicle without any (a first spawn,
    /// one nothing was used of) and from a file written before they were
    /// kept, which has the buttons, the holders and the ammunition instead;
    /// those are written still, for a state that is of another layout by
    /// the time it is read.
    pub state: Option<KeptState>,
    pub bodies: Option<streamer::Saved>,
    /// The file has one of the two and it did not read.
    pub unread: bool,
}

/// What a file says of a vehicle since it keeps the ids.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct KeptFlags {
    /// [`Definition::is_static`], [`Definition::structure`] and
    /// [`Definition::no_sleep`]: an addon's component or the document the
    /// vehicle was cut from says them, not its own document.
    pub is_static: bool,
    pub structure: bool,
    pub no_sleep: bool,
    /// [`crate::streamer::Kept::placed`].
    pub placed: bool,
    /// Nothing of it was ever used ([`Vehicle::asleep`]): it has no state.
    pub asleep: bool,
    /// Its record has no authors, whatever its document says.
    pub no_authors: bool,
    /// It is one of the recorded world's own ([`World::adopt_recorded`]).
    pub recorded: bool,
    /// It goes for good when it is let go (`V+1`, saved as `is_discard`,
    /// `sub_1404A89D0`).
    pub discard: bool,
}

impl KeptFlags {
    fn all(&mut self) -> [&mut bool; 8] {
        [
            &mut self.is_static,
            &mut self.structure,
            &mut self.no_sleep,
            &mut self.placed,
            &mut self.asleep,
            &mut self.no_authors,
            &mut self.recorded,
            &mut self.discard,
        ]
    }
    fn bits(mut self) -> u8 {
        self.all().iter().rev().fold(0, |all, on| all << 1 | u8::from(**on))
    }
    fn of_bits(bits: u8) -> KeptFlags {
        let mut flags = KeptFlags::default();
        flags.all().into_iter().enumerate().for_each(|(i, on)| *on = bits >> i & 1 != 0);
        flags
    }
}

impl SavedVehicle {
    pub fn of(vehicle: &Vehicle) -> SavedVehicle {
        SavedVehicle {
            name: vehicle.name.clone(),
            definition: vehicle.definition.document(),
            transform: vehicle.transform,
            poses: (0..vehicle.definition.bodies.len()).map(|b| vehicle.pose(b)).collect(),
            workbench: vehicle.workbench.clone(),
            buttons: vehicle.logic.as_ref().map_or_else(Vec::new, Logic::button_states),
            holders: vehicle.state.as_ref().map_or_else(Vec::new, VehicleState::holders_held),
            group: vehicle.group_id,
            record: Some(vehicle.record.clone()),
            owner: vehicle.owner,
            ammunition: Some(vehicle.ammunition()),
            to_load: false,
            id: vehicle.id,
            kept: KeptFlags {
                is_static: vehicle.definition.is_static,
                structure: vehicle.definition.structure,
                no_sleep: vehicle.definition.no_sleep,
                placed: vehicle.streamed.placed,
                asleep: vehicle.asleep(),
                no_authors: vehicle.definition.authors.is_empty(),
                recorded: vehicle.streamed.recorded,
                discard: vehicle.streamed.discard,
            },
            tooltip: vehicle.custom_tooltip.clone(),
            state: vehicle.state_to_keep(),
            // Those of a vehicle in the world are the physics'
            // (`Sessions::world_to_keep`).
            bodies: vehicle.streamed.saved.clone(),
            unread: false,
        }
    }

    /// The vehicle's record again, under its id: of `definition`, not
    /// loaded, with what the save has of it. And what of that is lost.
    fn record_again(&self, mut definition: Definition) -> (Vehicle, Lost) {
        definition.structure = self.kept.structure;
        definition.no_sleep = self.kept.no_sleep;
        if self.kept.no_authors {
            definition.authors.clear();
        }
        let mut vehicle = Vehicle::new(self.id, self.group, &self.name, definition, self.transform);
        vehicle.owner = self.owner;
        vehicle.streamed.placed = self.kept.placed;
        vehicle.streamed.recorded = self.kept.recorded;
        vehicle.streamed.discard = self.kept.discard;
        vehicle.custom_tooltip.clone_from(&self.tooltip);
        vehicle.first_spawn = self.to_load;
        vehicle.workbench.clone_from(&self.workbench);
        if let Some(record) = &self.record {
            vehicle.record = record.clone();
        }
        let mut lost = Lost { state: self.unread, ..Lost::default() };
        if !self.kept.asleep {
            vehicle.wake(sw_core::drive::Signs::default());
            if !self.state.as_ref().is_some_and(|kept| vehicle.take_state(kept)) {
                lost.state |= self.state.is_some();
                lost.things = self.give_back(&mut vehicle);
            }
        }
        // A first spawn without a state file is put where a spawn puts it.
        if self.kept.placed && (!self.to_load || self.bodies.is_some()) {
            self.stand(&mut vehicle);
            lost.state |= self.bodies.is_some() && vehicle.streamed.saved.is_none();
        }
        (vehicle, lost)
    }

    /// Its bodies where they were, each turned and moving as it was, once
    /// it is loaded; at rest from a file that has only where they were.
    fn stand(&self, vehicle: &mut Vehicle) {
        let several = vehicle.definition.assembly.clone().filter(|a| a.pieces.len() > 1);
        let known = self.poses.len() == vehicle.definition.bodies.len();
        if let (Some(_), true) = (&several, known) {
            vehicle.poses.clone_from(&self.poses);
        }
        let count = several.as_ref().map_or(1, |a| a.pieces.len());
        vehicle.streamed.saved = match (&self.bodies, several) {
            (Some(bodies), _) => Some(bodies).filter(|b| b.pieces.len() == count).cloned(),
            (None, Some(several)) if known => {
                let centres = &vehicle.definition.centres;
                let piece = |p: &sw_core::joint::Piece| {
                    let of = *p.bodies.first()?;
                    let (at, rotation) = self.poses[of];
                    let from = crate::vehicle::rotate(rotation, [0, 1, 2].map(|k| p.hull.centre[k] - f64::from(centres[of][k])));
                    Some(streamer::Piece { centre: [0, 1, 2].map(|k| at[k] + from[k]), rotation, velocity: [0.0; 3], spin: [0.0; 3] })
                };
                several.pieces.iter().map(piece).collect::<Option<_>>().map(|pieces| streamer::Saved { transform: self.transform, pieces, parts: Default::default() })
            }
            _ => None,
        };
    }

    /// Gives `vehicle` its buttons, holders and ammunition back; how many
    /// of them it no longer has.
    fn give_back(&self, vehicle: &mut Vehicle) -> usize {
        let mut lost = self.ammunition.as_ref().map_or(0, |kept| vehicle.set_ammunition(kept));
        lost += match &mut vehicle.logic {
            Some(logic) => self.buttons.iter().filter(|b| !logic.set_button_state(b)).count(),
            None => self.buttons.len(),
        };
        lost
            + match &mut vehicle.state {
                Some(state) => self.holders.iter().filter(|(body, cell, item)| !state.set_held(*body, *cell, *item)).count(),
                None => self.holders.len(),
            }
    }
}

impl WorldSave {
    /// What of `world` is worth keeping. `config_menu` is the custom
    /// menu's settings as the configuration made them; the vehicles of
    /// `leave_out` are not kept (those put in at every start, `--spawn`).
    /// Meant to be quick: it copies, and the writing is done elsewhere.
    pub fn of(world: &World, time_of_day: u32, time_stands: bool, config_menu: Option<&[u8]>, leave_out: &[u32]) -> WorldSave {
        let mut events: Vec<PoolItem> =
            KEPT_EVENTS.iter().filter_map(|&type_id| Some(PoolItem { type_id, body: world.recorded(type_id)?.to_vec() })).collect();
        if let Some(time) = events.iter_mut().find(|e| e.type_id == 87) {
            time.body = time_of_day.to_le_bytes().to_vec();
        }
        let mut owned = world.owned_tiles();
        owned.sort_unstable();
        owned.dedup();
        WorldSave {
            time_of_day,
            time_stands,
            events,
            config_menu: config_menu.map(<[u8]>::to_vec),
            owned,
            // Loaded or not, in the order they were spawned: a group's
            // vehicles one after the other.
            vehicles: {
                let mut all: Vec<&crate::vehicle::Vehicle> = world.records().filter(|v| !leave_out.contains(&v.id)).collect();
                all.sort_by_key(|v| v.id);
                let first = |v: &Vehicle| v.streamed.loading.map_or(v.first_spawn, |(_, first, _)| first);
                all.into_iter()
                    .map(|v| {
                        let mut kept = SavedVehicle { to_load: first(v), ..SavedVehicle::of(v) };
                        // One never loaded, or to be made from its document
                        // again, has no state file; one that a batch loaded
                        // is a first spawn still (`sub_1404E2750`) and has.
                        if kept.to_load && (!v.streamed.placed || v.streamed.fresh) {
                            (kept.state, kept.bodies) = (None, None);
                            // Nor what stands for one: it is as built.
                            if v.streamed.fresh {
                                (kept.buttons, kept.holders, kept.ammunition) = (Vec::new(), Vec::new(), Some(Vec::new()));
                            }
                        }
                        kept
                    })
                    .collect()
            },
            tiles: world.tile_states().into_iter().filter(|(_, _, ours)| *ours).map(|(at, data, _)| (at, data)).collect(),
            tile_fuel: world.tile_fuel_stocks(),
            tile_inventory: world.tile_inventories(),
            // The rods are the physics' and the day the session's
            // (`Sessions::world_to_keep`).
            rods: Vec::new(),
            day_length: None,
            addon_world: None,
            researched: world.researched().to_vec(),
            forest_fires: world.forest_fires().to_vec(),
            // The objects are the session's, and so are these.
            scene: None,
            weather_clock: None,
            discovered: Vec::new(),
        }
    }

    /// The file as bytes.
    pub fn encode(&self) -> Vec<u8> {
        self.encode_counted().0
    }

    /// The same, and how many objects are not in it for want of a form.
    fn encode_counted(&self) -> (Vec<u8>, usize) {
        let mut unwritten = 0;
        let mut b = Out::default();
        b.u32(self.time_of_day);
        b.u8(u8::from(self.time_stands));
        b.u32(self.events.len() as u32 + u32::from(!self.forest_fires.is_empty()));
        for e in &self.events {
            b.u32(if e.type_id == MENU_EVENT { MENU_EVENT_IN_FILE } else { e.type_id });
            b.bytes(&e.body);
        }
        if !self.forest_fires.is_empty() {
            let mut fires = Out::default();
            for ((x, z), at, id) in &self.forest_fires {
                fires.i32(*x);
                fires.i32(*z);
                at.iter().for_each(|v| fires.f64(*v));
                fires.u32(*id);
            }
            b.u32(FOREST_FIRES_IN_FILE);
            b.bytes(&fires.0);
        }
        b.option(self.config_menu.as_ref(), |b, menu| b.bytes(menu));
        b.u32(self.owned.len() as u32);
        for (x, y) in &self.owned {
            b.i32(*x);
            b.i32(*y);
        }
        b.u32(self.vehicles.len() as u32);
        // Each document is in the file once, in the list after the scene's
        // magic; a vehicle has its number there.
        let mut documents: Vec<&Arc<Vec<u8>>> = Vec::new();
        let mut numbers = sw_core::hash::HashMap::default();
        let document_of: Vec<u32> = self
            .vehicles
            .iter()
            .map(|v| {
                *numbers.entry(&v.definition[..]).or_insert_with(|| {
                    documents.push(&v.definition);
                    documents.len() as u32 - 1
                })
            })
            .collect();
        for v in &self.vehicles {
            let mut one = Out::default();
            one.vehicle(v, if self.scene.is_some() { &[] } else { &v.definition });
            b.bytes(&one.0);
        }
        b.u32(self.tiles.len() as u32);
        for ((x, y), data) in &self.tiles {
            b.i32(*x);
            b.i32(*y);
            b.bytes(data);
        }
        // Keep the tail self-identifying so the old untagged fuel-only and
        // live rods/day-length(/records) tails remain unambiguous when read.
        b.u32(if self.scene.is_some() { WORLD_EXT_V8_MAGIC } else { WORLD_EXT_V5_MAGIC });
        // Keep old callers that only set `tile_fuel` writable during the
        // format transition; complete rows are authoritative when present.
        let legacy_rows: Vec<_> = if self.tile_inventory.is_empty() {
            self.tile_fuel.iter().map(|(tile, fuel)| (*tile, TileInventory { coal: 100, uranium: 0, diesel: fuel[0], jet: fuel[1], solid: 0 })).collect()
        } else {
            Vec::new()
        };
        let rows = if self.tile_inventory.is_empty() { &legacy_rows[..] } else { &self.tile_inventory[..] };
        b.u32(rows.len() as u32);
        for ((x, y), inventory) in rows {
            b.i32(*x);
            b.i32(*y);
            b.u32(inventory.coal);
            b.u32(inventory.uranium);
            b.f32(inventory.diesel);
            b.f32(inventory.jet);
            b.u32(inventory.solid);
        }
        b.option(self.day_length, |b, (config, game)| {
            b.u32(config);
            b.u32(game);
        });
        // The vehicles' records, one for each vehicle above in its order
        // (empty for one that keeps none).
        b.u32(self.vehicles.len() as u32);
        for v in &self.vehicles {
            let mut one = Out::default();
            if let Some(record) = &v.record {
                one.record(record);
            }
            b.bytes(&one.0);
        }
        // Their ammunition, in the same order (empty for one that has none
        // kept).
        b.u32(self.vehicles.len() as u32);
        for v in &self.vehicles {
            let mut one = Out::default();
            if let Some(ammunition) = &v.ammunition {
                one.u8(u8::from(v.to_load));
                one.ammunition(ammunition);
                // Versions before it was kept do not look behind the rounds.
                if v.owner != 0 {
                    one.0.extend(v.owner.to_le_bytes());
                }
            }
            b.bytes(&one.0);
        }
        b.u32(self.researched.len() as u32);
        for name in &self.researched {
            b.bytes(name.as_bytes());
        }
        b.option(self.addon_world.as_ref(), Out::addon_world);
        if let Some(scene) = &self.scene {
            b.u32(documents.len() as u32);
            documents.iter().for_each(|d| b.bytes(d));
            b.u32(self.vehicles.len() as u32);
            for (v, document) in self.vehicles.iter().zip(&document_of) {
                b.u32(v.id);
                b.u32(*document);
                b.u8(v.kept.bits());
                b.bytes(&v.tooltip);
            }
            unwritten = b.scene(scene);
            b.option(scene.ropes.as_ref(), |b, ropes| {
                b.bytes(&ropes.records);
                b.u32(ropes.open.len() as u32);
                ropes.open.iter().for_each(|id| b.u32(*id));
            });
            b.option(self.weather_clock, Out::u32);
            b.u32(self.discovered.len() as u32);
            for (x, y) in &self.discovered {
                b.i32(*x);
                b.i32(*y);
            }
            b.u32(self.vehicles.len() as u32);
            // Each by itself: what does not read costs its vehicle only.
            for v in &self.vehicles {
                b.option(v.state.as_ref(), |b, s| b.apart(|b| b.state(s)));
                b.option(v.bodies.as_ref(), |b, s| b.apart(|b| b.bodies(s)));
            }
        }
        // Last section in world.bin by design: tools and old loaders can
        // locate the complete rods payload at EOF.
        b.u32(self.rods.len() as u32);
        for rod in &self.rods {
            for v in rod.transform {
                b.f64(v);
            }
            b.i32(rod.segments);
        }
        let body = b.0;
        let mut out = WORLD_MAGIC.to_vec();
        out.extend((body.len() as u32).to_le_bytes());
        out.extend(&body);
        out.extend(crc32(&body).to_le_bytes());
        (out, unwritten)
    }

    /// Reads the file's bytes. A vehicle that does not read is left out
    /// and counted, one whose state does not is without
    /// ([`SavedVehicle::unread`]); anything else wrong refuses the whole
    /// file.
    pub fn decode(data: &[u8]) -> Result<(WorldSave, usize), String> {
        let rest = data.strip_prefix(WORLD_MAGIC).ok_or("not a world file of this server, or of another version")?;
        let (len, rest) = rest.split_first_chunk::<4>().ok_or("cut short before its length")?;
        let len = u32::from_le_bytes(*len) as usize;
        if rest.len() < len + 4 {
            return Err(format!("cut short: {} of {} byte(s)", rest.len().saturating_sub(4), len));
        }
        let (body, crc) = rest[..len + 4].split_at(len);
        if crc32(body).to_le_bytes() != crc {
            return Err("damaged: its checksum does not match".into());
        }
        let mut r = In(body);
        let time_of_day = r.u32()?;
        let time_stands = r.u8()? != 0;
        let (mut events, mut forest_fires) = (Vec::new(), Vec::new());
        for _ in 0..r.count()? {
            let type_id = match r.u32()? {
                MENU_EVENT_IN_FILE => MENU_EVENT,
                FOREST_FIRES_IN_FILE => {
                    let mut fires = In(r.bytes()?);
                    while !fires.0.is_empty() {
                        forest_fires.push(((fires.i32()?, fires.i32()?), [fires.f64()?, fires.f64()?, fires.f64()?], fires.u32()?));
                    }
                    continue;
                }
                other => other,
            };
            events.push(PoolItem { type_id, body: r.bytes()?.to_vec() });
        }
        let config_menu = r.option(|r| Ok(r.bytes()?.to_vec()))?;
        let mut owned = Vec::new();
        for _ in 0..r.count()? {
            owned.push((r.i32()?, r.i32()?));
        }
        let (mut vehicles, mut bad) = (Vec::new(), 0);
        // Where each vehicle read was in the file, for its record.
        let mut read_at = Vec::new();
        for at in 0..r.count()? {
            match In(r.bytes()?).vehicle() {
                Ok(v) => {
                    vehicles.push(v);
                    read_at.push(at);
                }
                Err(_) => bad += 1,
            }
        }
        let mut tiles = Vec::new();
        if !r.0.is_empty() {
            for _ in 0..r.count()? {
                tiles.push(((r.i32()?, r.i32()?), r.bytes()?.to_vec()));
            }
        }
        let (mut tile_fuel, mut tile_inventory, mut rods, mut day_length) = (Vec::new(), Vec::new(), Vec::new(), None);
        let mut records: Option<Vec<Option<Record>>> = None;
        let (mut ammunition, mut researched) = (Vec::new(), Vec::new());
        let mut addon_world: Option<AddonWorld> = None;
        let mut scene: Option<Scene> = None;
        let (mut weather_clock, mut discovered) = (None, Vec::new());
        // Each vehicle's state and bodies, in the file's order.
        let mut states = Vec::new();
        // Each vehicle's id, document and flags, in the file's order.
        let mut kept: Vec<(u32, Arc<Vec<u8>>, KeptFlags, Vec<u8>)> = Vec::new();
        // Whether the money was still counted up to 2^32 - 1 as it was written.
        let mut unsigned_money = true;
        if !r.0.is_empty() {
            let first = u32::from_le_bytes(r.0.get(..4).ok_or("cut short in world extension")?.try_into().expect("4 bytes"));
            if matches!(first, WORLD_EXT_V8_MAGIC | WORLD_EXT_V7_MAGIC | WORLD_EXT_V6_MAGIC | WORLD_EXT_V5_MAGIC | WORLD_EXT_V4_MAGIC | WORLD_EXT_V3_MAGIC | WORLD_EXT_V2_MAGIC) {
                r.u32()?;
                for _ in 0..r.count()? {
                    let tile = (r.i32()?, r.i32()?);
                    let inventory = TileInventory { coal: r.u32()?, uranium: r.u32()?, diesel: r.f32()?, jet: r.f32()?, solid: r.u32()? };
                    tile_fuel.push((tile, [inventory.diesel, inventory.jet]));
                    tile_inventory.push((tile, inventory));
                }
                day_length = r.option(|r| Ok((r.u32()?, r.u32()?)))?;
                if first != WORLD_EXT_V2_MAGIC {
                    records = Some(read_records(&mut r)?);
                }
                if matches!(first, WORLD_EXT_V8_MAGIC | WORLD_EXT_V7_MAGIC | WORLD_EXT_V6_MAGIC | WORLD_EXT_V5_MAGIC | WORLD_EXT_V4_MAGIC) {
                    unsigned_money = false;
                    for _ in 0..r.count()? {
                        let bytes = r.bytes()?;
                        let mut one = In(bytes);
                        ammunition.push(if bytes.is_empty() { (false, None, 0) } else { (one.u8()? != 0, Some(one.ammunition()?), one.take().map_or(0, u64::from_le_bytes)) });
                    }
                    for _ in 0..r.count()? {
                        researched.push(String::from_utf8(r.bytes()?.to_vec()).map_err(|_| "a component's name that is not text")?);
                    }
                }
                if matches!(first, WORLD_EXT_V8_MAGIC | WORLD_EXT_V7_MAGIC | WORLD_EXT_V6_MAGIC | WORLD_EXT_V5_MAGIC) {
                    addon_world = r.option(In::addon_world)?;
                }
                if matches!(first, WORLD_EXT_V8_MAGIC | WORLD_EXT_V7_MAGIC | WORLD_EXT_V6_MAGIC) {
                    let documents = r.list(|r| Ok(Arc::new(r.bytes()?.to_vec())))?;
                    kept = r.list(|r| {
                        let (id, document, flags) = (r.u32()?, r.u32()? as usize, r.u8()?);
                        Ok((id, documents.get(document).ok_or("a vehicle without its document")?.clone(), KeptFlags::of_bits(flags), r.bytes()?.to_vec()))
                    })?;
                    let mut read = r.scene()?;
                    if first != WORLD_EXT_V6_MAGIC {
                        read.ropes = r.option(|r| Ok(KeptRopes { records: r.bytes()?.to_vec(), open: r.list(In::u32)? }))?;
                    }
                    if first == WORLD_EXT_V8_MAGIC {
                        weather_clock = r.option(In::u32)?;
                        discovered = r.list(|r| Ok((r.i32()?, r.i32()?)))?;
                        states = r.list(|r| {
                            let state = r.option(In::bytes)?.map(|b| In(b).state());
                            let bodies = r.option(In::bytes)?.map(|b| In(b).bodies());
                            let unread = matches!(state, Some(Err(_))) || matches!(bodies, Some(Err(_)));
                            Ok((state.and_then(Result::ok), bodies.and_then(Result::ok), unread))
                        })?;
                    }
                    scene = Some(read);
                }
                rods = read_rods(&mut r)?;
                if !r.0.is_empty() {
                    return Err("trailing bytes after drill rods".into());
                }
            } else if first == WORLD_EXT_MAGIC {
                r.u32()?;
                for _ in 0..r.count()? {
                    tile_fuel.push(((r.i32()?, r.i32()?), [r.f32()?, r.f32()?]));
                }
                day_length = r.option(|r| Ok((r.u32()?, r.u32()?)))?;
                for _ in 0..r.count()? {
                    let mut transform = [0.0; 16];
                    for v in &mut transform {
                        *v = r.f64()?;
                    }
                    rods.push(SavedRod { transform, segments: r.i32()? });
                }
                if !r.0.is_empty() {
                    return Err("trailing bytes after drill rods".into());
                }
            } else {
                // Compatibility with the untagged tails already written: the
                // live format's 132-byte rods, then the day lengths (an
                // option) and, since the anti-steal work, the vehicles'
                // records; or Codex's 16-byte tile-fuel records. The live
                // reading is taken when it uses every byte, else the fuel
                // one when the size is exactly that.
                let live = |mut old: In| -> Result<_, String> {
                    let rods = read_rods(&mut old)?;
                    let day_length = if old.0.is_empty() { None } else { old.option(|r| Ok((r.u32()?, r.u32()?)))? };
                    let records = if old.0.is_empty() { None } else { Some(read_records(&mut old)?) };
                    if !old.0.is_empty() {
                        return Err("trailing bytes after legacy vehicle records".to_owned());
                    }
                    Ok((rods, day_length, records))
                };
                if let Ok((old_rods, old_day, old_records)) = live(In(r.0)) {
                    (rods, day_length, records) = (old_rods, old_day, old_records);
                } else {
                    let mut old = r;
                    let count = old.count()?;
                    if Some(old.0.len()) != count.checked_mul(16) {
                        return Err("unrecognized world extension".into());
                    }
                    for _ in 0..count {
                        tile_fuel.push(((old.i32()?, old.i32()?), [old.f32()?, old.f32()?]));
                    }
                }
            }
        }
        // The ids of the vehicles read, in their order.
        if let Some(addons) = &mut addon_world {
            addons.vehicles = read_at.iter().filter_map(|at| addons.vehicles.get(*at).copied()).collect();
        }
        if let Some(records) = records {
            for (v, at) in vehicles.iter_mut().zip(&read_at) {
                v.record = records.get(*at).cloned().flatten();
            }
        }
        if scene.is_some() {
            for (v, at) in vehicles.iter_mut().zip(&read_at) {
                (v.id, v.definition, v.kept, v.tooltip) = kept.get(*at).cloned().ok_or("a vehicle without its id")?;
                (v.state, v.bodies, v.unread) = states.get_mut(*at).map(std::mem::take).unwrap_or_default();
            }
        }
        for (v, at) in vehicles.iter_mut().zip(&read_at) {
            (v.to_load, v.ammunition, v.owner) = ammunition.get(*at).cloned().unwrap_or_default();
        }
        // The money and the points are an `i32` now, as the original's: what
        // was above that is the most there is, not a debt.
        for event in events.iter_mut().filter(|e| e.type_id == 98 && unsigned_money) {
            for value in event.body.chunks_exact_mut(4) {
                let most = u32::from_le_bytes((&*value).try_into().expect("4 bytes")).min(i32::MAX as u32);
                value.copy_from_slice(&most.to_le_bytes());
            }
        }
        Ok((WorldSave { time_of_day, time_stands, events, config_menu, owned, vehicles, tiles, tile_fuel, tile_inventory, rods, day_length, researched, addon_world, scene, forest_fires, weather_clock, discovered }, bad))
    }

    /// Puts what was kept into a world just made, or set up from a
    /// recording, before
    /// the server starts: the events of the world, the tiles the players
    /// own and the vehicles, spawned anew (with new ids) where they stood
    /// and at rest. `menu_now` is the custom menu's settings as this run's
    /// configuration makes them.
    pub fn restore(&self, world: &mut World, mut catalog: Option<&mut Catalog>, menu_now: Option<&[u8]>) -> Restored {
        let mut done = Restored::default();
        // One that is done by now is not begun again.
        world.set_research(self.events.iter().find(|e| e.type_id == 125).cloned());
        for event in &self.events {
            if !KEPT_EVENTS.contains(&event.type_id) && ![TREES_EVENT, OIL_SPILL_EVENT].contains(&event.type_id) || event.type_id == 125 {
                continue;
            }
            if event.type_id == MENU_EVENT && self.config_menu.as_deref() != menu_now {
                done.notes.push("the custom menu's settings are the configuration's: it was changed since the save".into());
                continue;
            }
            if event.type_id == COMPONENTS_EVENT {
                continue;
            }
            world.replace_or_add_recorded(event.clone());
            // The settings the server reads follow the menu, as they do when
            // it is changed (`sub_1406F8DF0` takes the event in).
            if let (MENU_EVENT, Some(sw_proto::Event::SyncCreativeMenuSettings(menu))) =
                (event.type_id, sw_proto::Event::decode_body(MENU_EVENT, &mut sw_proto::Reader::new(&event.body)))
            {
                world.take_menu_switches(&menu);
            }
        }
        world.set_researched(self.researched.clone());
        if let Some(event) = self.events.iter().find(|e| e.type_id == COMPONENTS_EVENT) {
            world.restore_components(event);
        }
        world.set_forest_fires(self.forest_fires.clone());
        world.add_met(&self.discovered, &[]);
        world.replace_recorded(PoolItem { type_id: 87, body: self.time_of_day.to_le_bytes().to_vec() });
        // The world's settings are the configuration's by now (`main`).
        if let Some((config, game)) = self.day_length {
            if world.day_length() == Some(config) {
                world.set_day_length(game);
            } else {
                done.notes.push("the day's length is the configuration's: it was changed since the save".into());
            }
        }
        if !self.owned.is_empty() {
            world.set_owned(&self.owned.iter().copied().collect());
        }
        for ((x, y), data) in &self.tiles {
            world.set_tile_state(*x, *y, data.clone());
        }
        if self.tile_inventory.is_empty() {
            world.set_tile_fuel_stocks(&self.tile_fuel);
        } else {
            world.set_tile_inventories(&self.tile_inventory);
        }
        if let Some(scene) = &self.scene {
            self.restore_scene(scene, world, catalog, &mut done);
            return done;
        }
        // The vehicles of one spawn, saved one after the other, come back
        // as one group: (definitions, what of the save each is).
        let mut group: Vec<(Definition, &SavedVehicle)> = Vec::new();
        // The old id of each of the group's vehicles, and of all their new.
        let (mut old, mut renumbered) = (Vec::new(), Vec::new());
        let old_ids = self.addon_world.as_ref().map_or(&[][..], |a| &a.vehicles[..]);
        for (at, saved) in self.vehicles.iter().enumerate() {
            let text = sw_proto::pack::unpack_own(&saved.definition).and_then(|t| String::from_utf8(t).ok());
            // A vehicle saved before documents were cut may be several now.
            match text.map(|t| Definition::cut_saved(&t, None, catalog.as_deref_mut())) {
                Some(Ok(definitions)) => {
                    old.extend(definitions.iter().map(|_| old_ids.get(at).copied()));
                    group.extend(definitions.into_iter().map(|d| (d, saved)));
                }
                Some(Err(reason)) => done.notes.push(format!("vehicle {:?} left out: {reason}", saved.name)),
                None => done.notes.push(format!("vehicle {:?} left out: its document does not unpack", saved.name)),
            }
            let next = self.vehicles.get(at + 1);
            if saved.group != 0 && next.is_some_and(|n| n.group == saved.group) {
                continue;
            }
            if !group.is_empty() {
                let before = done.vehicles.len();
                restore_group(world, std::mem::take(&mut group), &mut done);
                renumbered.extend(old.drain(..).zip(&done.vehicles[before..]).filter_map(|(old, new)| Some((old?, *new))));
            }
        }
        done.addon_world = self.addon_world.clone();
        if let Some(addons) = &mut done.addon_world {
            addons.renumber(&renumbered);
            addons.bare = true;
        }
        done
    }
}

impl WorldSave {
    /// All that stood in the world as it stood, under the ids it had, none
    /// of it loaded: what `world` was made or recorded with goes.
    fn restore_scene(&self, scene: &Scene, world: &mut World, mut catalog: Option<&mut Catalog>, done: &mut Restored) {
        world.keep_ghosts(&scene.ghosts);
        world.set_counters((scene.vehicle_counter, scene.group_counter, scene.next_object_id));
        world.set_objects(scene.objects.clone());
        if scene.unread > 0 {
            done.notes.push(format!("{} object(s) could not be read and are left out", scene.unread));
        }
        // Each document read once.
        let mut read: sw_core::hash::HashMap<(*const Vec<u8>, bool, u64), Result<Definition, String>> = Default::default();
        for saved in &self.vehicles {
            let definition = read.entry((Arc::as_ptr(&saved.definition), saved.kept.is_static, saved.owner)).or_insert_with(|| {
                // Its scripts take of what its player may have.
                if let Some(catalog) = catalog.as_deref_mut() {
                    catalog.read_for(saved.owner);
                }
                let text = sw_proto::pack::unpack_own(&saved.definition).and_then(|t| String::from_utf8(t).ok()).ok_or("its document does not unpack")?;
                Definition::of_record(&text, Some(saved.kept.is_static), catalog.as_deref_mut()).map(Definition::shared)
            });
            let definition = match definition {
                Ok(definition) => definition.clone(),
                Err(reason) => {
                    done.notes.push(format!("vehicle {:?} left out: {reason}", saved.name));
                    continue;
                }
            };
            let (vehicle, lost) = saved.record_again(definition);
            done.lost(vehicle.id, saved, lost);
            done.vehicles.push(vehicle.id);
            world.put_record(vehicle);
        }
        if let Some(catalog) = catalog {
            catalog.read_for(0);
        }
        // Without an addon so far there is nothing to be made for the first
        // ones: a loaded scene gets no environment locations (`sub_140613030`
        // makes them, `sub_1405446B0`, only in a new world).
        done.addon_world = Some(self.addon_world.clone().unwrap_or_default());
        if let Some(addons) = &mut done.addon_world {
            addons.object_names.clone_from(&scene.names);
            addons.bare = scene.bare;
            let there: sw_core::hash::HashSet<u32> = done.vehicles.iter().copied().collect();
            if addons.zones.iter().any(|z| z.parent_vehicle_id != 0 && !there.contains(&z.parent_vehicle_id)) {
                Arc::make_mut(&mut addons.zones).iter_mut().filter(|z| !there.contains(&z.parent_vehicle_id)).for_each(|z| z.parent_vehicle_id = 0);
            }
            addons.vehicles.clear();
        }
    }
}

/// Spawns the vehicles of one saved spawn again, as one group, each with
/// what was saved of it.
fn restore_group(world: &mut World, group: Vec<(Definition, &SavedVehicle)>, done: &mut Restored) {
    let name = group[0].1.name.clone();
    let transform = group[0].1.transform;
    let saved_all: Vec<&SavedVehicle> = group.iter().map(|(_, s)| *s).collect();
    let ids = world.spawn_group(&name, group.into_iter().map(|(d, _)| d).collect(), transform);
    for (id, saved) in ids.into_iter().zip(saved_all.iter().copied()) {
        if let Some(from) = &saved.workbench {
            world.set_workbench(id, from.clone());
        }
        let shared = saved_all.iter().filter(|s| std::ptr::eq(**s, saved)).count() > 1;
        let vehicle = world.spawned_mut().iter_mut().rev().find(|v| v.id == id).expect("just spawned");
        // Its record as it was: an addon's lock (`setVehicleEditable`)
        // holds across a restart, as the original's saved `is_editable`.
        if let Some(record) = &saved.record {
            vehicle.record = record.clone();
        }
        // sub_1404562F0 receives the saved record's is_first_spawn flag:
        // a restored vehicle does not get its ambient reseeded at load.
        vehicle.first_spawn = false;
        vehicle.owner = saved.owner;
        let lost;
        if shared {
            // A vehicle saved whole that is cut now: what was saved of its
            // buttons and holders is of the whole.
            lost = saved.buttons.len() + saved.holders.len() + saved.ammunition.as_ref().map_or(0, Vec::len);
        } else {
            lost = saved.give_back(vehicle);
        }
        done.lost(id, saved, Lost { things: lost, state: false });
        done.vehicles.push(id);
        if saved.to_load {
            vehicle.first_spawn = true;
            world.let_go(id);
        }
    }
}

/// What [`WorldSave::restore`] did.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Restored {
    /// The ids of the vehicles that came back.
    pub vehicles: Vec<u32>,
    /// The addons' part of the world, for the addons' load
    /// (`Sessions::set_addon_world`).
    pub addon_world: Option<AddonWorld>,
    /// What did not come back, and other things worth a line in the log.
    pub notes: Vec<String>,
}

/// What of a saved vehicle did not come back with it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Lost {
    /// Its buttons, holders and weapons that are no longer there.
    things: usize,
    /// Its state or its bodies: they did not read, or are of another build
    /// than its document makes now.
    state: bool,
}

impl Restored {
    fn lost(&mut self, id: u32, saved: &SavedVehicle, lost: Lost) {
        if lost.state {
            self.notes.push(format!("vehicle {id} ({:?}): its state does not read or is not of this build of it, and its parts start as new", saved.name));
        }
        if lost.things > 0 {
            self.notes.push(format!("vehicle {id} ({:?}): {} button(s), holder(s) or weapon(s) are no longer where they were and start as new", saved.name, lost.things));
        }
    }
}

/// Reads the world file. `Ok(None)` when there is none; with it, how many
/// vehicles in it did not read.
pub fn load_world(path: &Path) -> Result<Option<(WorldSave, usize)>, String> {
    match std::fs::read(path) {
        Ok(data) => WorldSave::decode(&data).map(Some),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e.to_string()),
    }
}

/// How one writing of the world went.
#[derive(Debug, Clone, PartialEq)]
pub struct Written {
    pub vehicles: usize,
    pub players: usize,
    pub bytes: usize,
    /// Milliseconds spent making the bytes and writing them.
    pub encode_ms: f64,
    pub write_ms: f64,
    /// Objects that have no written form and are not in the file.
    pub unwritten: usize,
}

/// The addons' `g_savedata`, by their paths; `None` without addons.
pub type AddonSavedata = Option<Vec<(String, sw_script::savedata::Saved)>>;

/// Writes the world file on a thread of its own, so that the tick loop
/// only pays for taking the copy ([`WorldSave::of`]).
pub struct Saver {
    path: std::path::PathBuf,
    running: Option<std::thread::JoinHandle<Result<Written, String>>>,
}

impl Saver {
    pub fn new(path: impl Into<std::path::PathBuf>) -> Saver {
        Saver { path: path.into(), running: None }
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Starts writing `save` and, once that is in its place, what goes
    /// beside it ([`write_save`]). `false`, and nothing done to either, while
    /// the last writing is still going on.
    pub fn start(&mut self, save: WorldSave, own: &Path, beside: Beside) -> bool {
        if self.running.is_some() {
            return false;
        }
        let (path, own) = (self.path.clone(), own.to_owned());
        self.running = Some(std::thread::spawn(move || {
            let written = write_save(&path, &save, &own, &beside);
            drop(beside);
            written
        }));
        true
    }

    /// Whether a writing is still going on.
    pub fn is_running(&self) -> bool {
        self.running.is_some()
    }

    /// How the last writing went, once it is done.
    pub fn finished(&mut self) -> Option<Result<Written, String>> {
        if !self.running.as_ref()?.is_finished() {
            return None;
        }
        self.wait()
    }

    /// Waits for the writing that is going on, if any.
    pub fn wait(&mut self) -> Option<Result<Written, String>> {
        let handle = self.running.take()?;
        Some(handle.join().unwrap_or_else(|_| Err("the writing thread failed".into())))
    }
}

/// What of the same moment is written beside the world.
#[derive(Debug, Default)]
pub struct Beside {
    pub addons: AddonSavedata,
    /// The players' characters (`players.bin`); `None` leaves the file.
    pub players: Option<Vec<(u64, Object)>>,
    /// The folder's, held until all is written, where it is not the
    /// server's own.
    pub lock: Option<FolderLock>,
}

/// Writes the world file and then the players' and the addons'
/// ([`store_addons`]) beside it, which are of one moment: a world that could
/// not be written keeps the ones of its last writing.
pub fn write_save(path: &Path, save: &WorldSave, own: &Path, beside: &Beside) -> Result<Written, String> {
    let mut written = write_world(path, save)?;
    if let Some(players) = &beside.players {
        let file = path.with_file_name("players.bin");
        store(&file, players).map_err(|e| format!("{}: {e}", file.display()))?;
        written.players = players.len();
    }
    store_addons(path, own, beside.addons.as_deref()).map_err(|e| format!("the addons' g_savedata beside {}: {e}", path.display()))?;
    Ok(written)
}

/// Writes the world file in its place, whole or not at all. One that would
/// not read again does not take the place of the last.
pub fn write_world(path: &Path, save: &WorldSave) -> Result<Written, String> {
    let started = std::time::Instant::now();
    let (bytes, unwritten) = save.encode_counted();
    WorldSave::decode(&bytes).map_err(|e| format!("{}: left as it was, what is to be written does not read again: {e}", path.display()))?;
    let encoded = started.elapsed();
    write_whole(path, &bytes).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(Written {
        vehicles: save.vehicles.len(),
        players: 0,
        bytes: bytes.len(),
        encode_ms: encoded.as_secs_f64() * 1000.0,
        write_ms: (started.elapsed() - encoded).as_secs_f64() * 1000.0,
        unwritten,
    })
}

/// A file that does not read is moved aside, so that the next save does not
/// write over what may still be of use. Where it went.
pub fn put_aside(path: &Path) -> std::io::Result<std::path::PathBuf> {
    let aside = free_name(path);
    std::fs::rename(path, &aside)?;
    Ok(aside)
}

/// `<file>.bad`, or `<file>.bad2` and so on: a name nothing has yet.
fn free_name(path: &Path) -> std::path::PathBuf {
    let name = |n: u32| {
        let mut name = path.as_os_str().to_owned();
        name.push(".bad");
        if n > 1 {
            name.push(n.to_string());
        }
        std::path::PathBuf::from(name)
    };
    (1..).map(name).find(|p| p.symlink_metadata().is_err()).expect("a free name")
}

/// The file in a save's folder that the server using it holds locked.
pub const LOCK_FILE: &str = "in_use.lock";

/// A save's folder held for this process: by the operating system's lock on
/// an open file, which is gone with the process however it ends; the file
/// itself, which stays, says nothing.
#[derive(Debug)]
pub struct FolderLock(#[allow(dead_code)] Option<std::fs::File>);

impl FolderLock {
    /// Takes the folder, made if need be. `Ok(None)` when another server
    /// has it after `patience` too. Where the file system has no locks the
    /// folder is used without, and the text says so.
    pub fn take(dir: &Path, patience: std::time::Duration) -> std::io::Result<Option<(FolderLock, Option<String>)>> {
        std::fs::create_dir_all(dir)?;
        let file = std::fs::File::options().create(true).truncate(false).write(true).open(dir.join(LOCK_FILE))?;
        let until = std::time::Instant::now() + patience;
        loop {
            match file.try_lock() {
                Ok(()) => return Ok(Some((FolderLock(Some(file)), None))),
                Err(std::fs::TryLockError::WouldBlock) if std::time::Instant::now() >= until => return Ok(None),
                Err(std::fs::TryLockError::WouldBlock) => std::thread::sleep(std::time::Duration::from_millis(100)),
                Err(std::fs::TryLockError::Error(e)) => return Ok(Some((FolderLock(None), Some(e.to_string())))),
            }
        }
    }
}

/// CRC-32 (IEEE), bit by bit: a file of a few megabytes takes a few
/// milliseconds, on the saving thread.
fn crc32(data: &[u8]) -> u32 {
    static TABLE: std::sync::OnceLock<[u32; 256]> = std::sync::OnceLock::new();
    let table = TABLE.get_or_init(|| {
        let mut t = [0u32; 256];
        for (i, v) in t.iter_mut().enumerate() {
            let mut c = i as u32;
            for _ in 0..8 {
                c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
            }
            *v = c;
        }
        t
    });
    !data.iter().fold(!0u32, |c, &b| table[((c ^ u32::from(b)) & 0xFF) as usize] ^ (c >> 8))
}

#[derive(Default)]
struct Out(Vec<u8>);

impl Out {
    fn u8(&mut self, v: u8) {
        self.0.push(v);
    }
    fn u32(&mut self, v: u32) {
        self.0.extend(v.to_le_bytes());
    }
    fn i32(&mut self, v: i32) {
        self.0.extend(v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.0.extend(v.to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.0.extend(v.to_le_bytes());
    }
    fn bytes(&mut self, v: &[u8]) {
        self.u32(v.len() as u32);
        self.0.extend(v);
    }
    /// What `write` writes, with its length before it.
    fn apart(&mut self, write: impl FnOnce(&mut Out)) {
        let mut one = Out::default();
        write(&mut one);
        self.bytes(&one.0);
    }
    fn option<T>(&mut self, v: Option<T>, write: impl FnOnce(&mut Out, T)) {
        self.u8(u8::from(v.is_some()));
        if let Some(v) = v {
            write(self, v);
        }
    }
    fn pose(&mut self, at: [f64; 3], rot: [f32; 4]) {
        at.iter().for_each(|v| self.f64(*v));
        rot.iter().for_each(|v| self.f32(*v));
    }
    fn record(&mut self, r: &Record) {
        let flags = [r.on_map, r.editable, r.invulnerable, r.mission, !r.render, !r.player_created];
        self.u8(flags.iter().rev().fold(0, |all, on| all << 1 | u8::from(*on)));
        self.bytes(r.tags_full.as_bytes());
        r.bounds.iter().for_each(|v| self.f64(*v));
        self.option(r.transponder, |b, on| b.u8(u8::from(on)));
    }
    fn ammunition(&mut self, kept: &[Ammunition]) {
        self.u32(kept.len() as u32);
        for a in kept {
            self.u32(a.body);
            self.u32(a.component);
            self.i32(a.ammo_type);
            self.i32(a.ammo_damage);
            self.u32(a.loaded);
            a.stored.iter().for_each(|n| self.u32(*n));
        }
    }
    fn addon_world(&mut self, a: &AddonWorld) {
        self.0.extend(a.map_ids.to_le_bytes());
        self.u32(a.vehicles.len() as u32);
        a.vehicles.iter().for_each(|id| self.u32(*id));
        self.u32(a.zones.len() as u32);
        for z in a.zones.iter() {
            self.u32(z.component_id);
            self.i32(z.kind);
            self.u32(z.parent_vehicle_id);
            z.parent_transform.iter().for_each(|v| self.f32(*v));
            self.bytes(z.name.as_bytes());
            self.bytes(z.tags_full.as_bytes());
            z.transform.iter().for_each(|v| self.f64(*v));
            self.i32(z.zone_type);
            z.bounds.iter().for_each(|v| self.f64(*v));
            self.f32(z.radius);
            self.u32(z.tags.len() as u32);
            z.tags.iter().for_each(|t| self.bytes(t.as_bytes()));
            self.u8(u8::from(z.show_on_map));
        }
        self.u32(a.nodes.len() as u32);
        for n in a.nodes.iter() {
            n.at.iter().for_each(|v| self.f32(*v));
            self.bytes(n.tags.as_bytes());
            self.u32(n.links.len() as u32);
            n.links.iter().for_each(|l| self.u32(*l));
        }
    }
    /// How many of the objects have no written form.
    fn scene(&mut self, s: &Scene) -> usize {
        self.u32(s.vehicle_counter);
        self.u32(s.group_counter);
        self.i32(s.next_object_id);
        let objects: Vec<Vec<u8>> = s.objects.iter().filter_map(|o| o.encode().ok()).collect();
        self.u32(objects.len() as u32);
        objects.iter().for_each(|o| self.bytes(o));
        self.u32(s.names.len() as u32);
        for (id, name) in &s.names {
            self.u32(*id);
            self.bytes(name.as_bytes());
        }
        self.u32(s.ghosts.len() as u32);
        s.ghosts.iter().for_each(|id| self.u32(*id));
        self.u8(u8::from(s.bare));
        s.objects.len() - objects.len()
    }
    fn vehicle(&mut self, v: &SavedVehicle, definition: &[u8]) {
        self.bytes(v.name.as_bytes());
        self.bytes(definition);
        self.pose(v.transform.pos, v.transform.rot);
        self.u32(v.poses.len() as u32);
        v.poses.iter().for_each(|(at, rot)| self.pose(*at, *rot));
        self.option(v.workbench.as_ref(), |b, w| {
            b.pose(w.home.pos, w.home.rot);
            b.option(w.stood, |b, at| at.iter().for_each(|v| b.f64(*v)));
            b.option(w.zone_id, Out::u32);
            b.bytes(&w.packed);
        });
        self.u32(v.buttons.len() as u32);
        for b in &v.buttons {
            self.u32(b.body);
            self.u32(b.component);
            self.u8(u8::from(b.on));
            self.f32(b.key);
            self.f32(b.lever);
        }
        self.u32(v.holders.len() as u32);
        for (body, cell, item) in &v.holders {
            self.u32(*body);
            cell.iter().for_each(|c| self.i32(*c));
            self.0.extend(item.bytes());
        }
        self.u32(v.group);
        let (area, place) = v.workbench.as_ref().map_or((&[][..], [0.0; 3]), |w| (&w.area[..], w.place));
        self.bytes(area);
        place.iter().for_each(|v| self.f64(*v));
    }
}

impl Out {
    fn state(&mut self, s: &KeptState) {
        self.u32(s.layout);
        // Most of it is the same from part to part: a tenth remains.
        self.bytes(&sw_proto::pack::pack(&s.block));
        self.u32(s.lists.len() as u32);
        s.lists.iter().for_each(|l| self.bytes(l));
    }
    /// Through text, as a state file has them.
    fn bodies(&mut self, s: &streamer::Saved) {
        let s = s.written();
        self.pose(s.transform.pos, s.transform.rot);
        self.u32(s.pieces.len() as u32);
        s.pieces.iter().for_each(|p| self.piece(p));
        self.u32(s.parts.bodies.len() as u32);
        for (kind, index, p) in &s.parts.bodies {
            self.u8(*kind as u8);
            self.u32(*index);
            self.piece(p);
        }
        self.u32(s.parts.ropes.len() as u32);
        for (index, nodes) in &s.parts.ropes {
            self.u32(*index);
            self.u32(nodes.len() as u32);
            for (at, velocity) in nodes {
                at.iter().for_each(|v| self.f64(*v));
                velocity.iter().for_each(|v| self.f32(*v));
            }
        }
    }
    fn piece(&mut self, p: &streamer::Piece) {
        self.pose(p.centre, p.rotation);
        p.velocity.iter().chain(&p.spin).for_each(|v| self.f32(*v));
    }
}

/// The drill rods' section: a count, then each rod's transform and segments.
fn read_rods(r: &mut In) -> Result<Vec<SavedRod>, String> {
    let mut rods = Vec::new();
    for _ in 0..r.count()? {
        let mut transform = [0.0; 16];
        for v in &mut transform {
            *v = r.f64()?;
        }
        rods.push(SavedRod { transform, segments: r.i32()? });
    }
    Ok(rods)
}

/// The vehicles' records: a count, then for each vehicle in the file's
/// order its record's bytes, empty for none.
fn read_records(r: &mut In) -> Result<Vec<Option<Record>>, String> {
    let mut records = Vec::new();
    for _ in 0..r.count()? {
        let bytes = r.bytes()?;
        records.push(if bytes.is_empty() { None } else { Some(In(bytes).record()?) });
    }
    Ok(records)
}

struct In<'a>(&'a [u8]);

impl<'a> In<'a> {
    fn take<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let (head, rest) = self.0.split_first_chunk::<N>().ok_or("cut short")?;
        self.0 = rest;
        Ok(*head)
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.take::<1>()?[0])
    }
    fn u32(&mut self) -> Result<u32, String> {
        self.take().map(u32::from_le_bytes)
    }
    fn i32(&mut self) -> Result<i32, String> {
        self.take().map(i32::from_le_bytes)
    }
    fn f32(&mut self) -> Result<f32, String> {
        self.take().map(f32::from_le_bytes)
    }
    fn f64(&mut self) -> Result<f64, String> {
        self.take().map(f64::from_le_bytes)
    }
    fn count(&mut self) -> Result<usize, String> {
        let n = self.u32()? as usize;
        if n > MAX_ENTRIES || n > self.0.len() {
            return Err(format!("{n} entries is not a number to believe"));
        }
        Ok(n)
    }
    fn bytes(&mut self) -> Result<&'a [u8], String> {
        let n = self.u32()? as usize;
        if n > self.0.len() {
            return Err("cut short".into());
        }
        let (head, rest) = self.0.split_at(n);
        self.0 = rest;
        Ok(head)
    }
    fn option<T>(&mut self, read: impl FnOnce(&mut Self) -> Result<T, String>) -> Result<Option<T>, String> {
        match self.u8()? {
            0 => Ok(None),
            1 => read(self).map(Some),
            other => Err(format!("{other} is neither yes nor no")),
        }
    }
    fn pose(&mut self) -> Result<([f64; 3], [f32; 4]), String> {
        Ok(([self.f64()?, self.f64()?, self.f64()?], [self.f32()?, self.f32()?, self.f32()?, self.f32()?]))
    }
    fn record(&mut self) -> Result<Record, String> {
        let flags = self.u8()?;
        let tags_full = String::from_utf8(self.bytes()?.to_vec()).map_err(|_| "tags that are not text")?;
        let mut bounds = [0.0; 6];
        for v in &mut bounds {
            *v = self.f64()?;
        }
        let transponder = self.option(|r| Ok(r.u8()? != 0))?;
        let (on_map, editable, invulnerable, mission, render) = (flags & 1 != 0, flags & 2 != 0, flags & 4 != 0, flags & 8 != 0, flags & 16 == 0);
        // Files written before the last flag: the missions' were no players'.
        let player_created = flags & 32 == 0 && !mission;
        Ok(Record { on_map, player_created, editable, invulnerable, mission, render, tags_full, bounds, transponder })
    }
    fn ammunition(&mut self) -> Result<Vec<Ammunition>, String> {
        let mut kept = Vec::new();
        for _ in 0..self.count()? {
            let (body, component) = (self.u32()?, self.u32()?);
            let (ammo_type, ammo_damage, loaded) = (self.i32()?, self.i32()?, self.u32()?);
            kept.push(Ammunition { body, component, ammo_type, ammo_damage, loaded, stored: [self.u32()?, self.u32()?, self.u32()?, self.u32()?, self.u32()?] });
        }
        Ok(kept)
    }
    fn floats<const N: usize>(&mut self) -> Result<[f32; N], String> {
        let mut all = [0.0; N];
        for v in &mut all {
            *v = self.f32()?;
        }
        Ok(all)
    }
    fn doubles<const N: usize>(&mut self) -> Result<[f64; N], String> {
        let mut all = [0.0; N];
        for v in &mut all {
            *v = self.f64()?;
        }
        Ok(all)
    }
    fn text(&mut self) -> Result<String, String> {
        String::from_utf8(self.bytes()?.to_vec()).map_err(|_| "text that is not text".into())
    }
    fn list<T>(&mut self, mut read: impl FnMut(&mut Self) -> Result<T, String>) -> Result<Vec<T>, String> {
        (0..self.count()?).map(|_| read(self)).collect()
    }
    fn addon_world(&mut self) -> Result<AddonWorld, String> {
        let map_ids = i64::from_le_bytes(self.take()?);
        let vehicles = self.list(In::u32)?;
        let zones = self.list(|r| {
            Ok(Zone {
                component_id: r.u32()?,
                kind: r.i32()?,
                parent_vehicle_id: r.u32()?,
                parent_transform: r.floats()?,
                name: r.text()?,
                tags_full: r.text()?,
                transform: r.doubles()?,
                zone_type: r.i32()?,
                bounds: r.doubles()?,
                radius: r.f32()?,
                tags: r.list(In::text)?,
                show_on_map: r.u8()? != 0,
            })
        })?;
        let nodes = self.list(|r| Ok(PlacedNode { at: r.floats()?, tags: r.text()?, links: r.list(In::u32)? }))?;
        Ok(AddonWorld { map_ids, zones: Arc::new(zones), nodes: Arc::new(nodes), vehicles, object_names: Vec::new(), bare: false })
    }
    /// An object that does not read is left out and counted.
    fn scene(&mut self) -> Result<Scene, String> {
        let (vehicle_counter, group_counter, next_object_id) = (self.u32()?, self.u32()?, self.i32()?);
        let objects = self.list(|r| Ok(Object::decode(r.bytes()?)))?;
        let unread = objects.iter().filter(|o| o.is_none()).count();
        let objects = objects.into_iter().flatten().collect();
        let names = self.list(|r| Ok((r.u32()?, r.text()?)))?;
        let ghosts = self.list(In::u32)?;
        Ok(Scene { vehicle_counter, group_counter, next_object_id, objects, names, ghosts, bare: self.u8()? != 0, unread, ropes: None })
    }
    fn vehicle(&mut self) -> Result<SavedVehicle, String> {
        let name = String::from_utf8(self.bytes()?.to_vec()).map_err(|_| "a name that is not text")?;
        let definition = Arc::new(self.bytes()?.to_vec());
        let (pos, rot) = self.pose()?;
        let mut poses = Vec::new();
        for _ in 0..self.count()? {
            poses.push(self.pose()?);
        }
        let workbench = self.option(|r| {
            let (pos, rot) = r.pose()?;
            let stood = r.option(|r| Ok([r.f64()?, r.f64()?, r.f64()?]))?;
            let zone_id = r.option(In::u32)?;
            Ok(FromWorkbench { home: Transform { pos, rot }, stood, zone_id, area: Vec::new(), place: [0.0; 3], packed: Arc::new(r.bytes()?.to_vec()) })
        })?;
        let mut buttons = Vec::new();
        for _ in 0..self.count()? {
            buttons.push(ButtonState { body: self.u32()?, component: self.u32()?, on: self.u8()? != 0, key: self.f32()?, lever: self.f32()? });
        }
        let mut holders = Vec::new();
        for _ in 0..self.count()? {
            let (body, cell) = (self.u32()?, [self.i32()?, self.i32()?, self.i32()?]);
            let item = Item::read(&self.take::<{ sw_core::item::ITEM_LEN }>()?).ok_or("an item that does not read")?;
            holders.push((body, cell, item));
        }
        // Written since documents are cut; a file of before has none.
        let group = if self.0.is_empty() { 0 } else { self.u32()? };
        // Written since the workbench's area is kept: its name and place.
        // A vehicle saved after group ids but before 672fed6 has no tail.
        let mut workbench = workbench;
        if !self.0.is_empty() {
            if self.0.len() < 28 {
                return Err("cut short in workbench area and place".into());
            }
            let area = self.bytes()?.to_vec();
            let place = [self.f64()?, self.f64()?, self.f64()?];
            if let Some(w) = workbench.as_mut() {
                (w.area, w.place) = (area, place);
            }
        }
        if !self.0.is_empty() {
            return Err("more than a vehicle".into());
        }
        Ok(SavedVehicle { name, definition, transform: Transform { pos, rot }, poses, workbench, buttons, holders, group, record: None, owner: 0, ammunition: None, to_load: false, id: 0, kept: KeptFlags::default(), tooltip: Vec::new(), state: None, bodies: None, unread: false })
    }
    fn state(&mut self) -> Result<KeptState, String> {
        let layout = self.u32()?;
        let block = sw_proto::pack::unpack_own(self.bytes()?).ok_or("a vehicle's state that does not unpack")?;
        Ok(KeptState { layout, block, lists: self.list(|r| Ok(r.bytes()?.to_vec()))? })
    }
    fn bodies(&mut self) -> Result<streamer::Saved, String> {
        let (pos, rot) = self.pose()?;
        let pieces = self.list(In::piece)?;
        let bodies = self.list(|r| Ok((*streamer::PartKind::ALL.get(usize::from(r.u8()?)).ok_or("a part of no kind")?, r.u32()?, r.piece()?)))?;
        let ropes = self.list(|r| Ok((r.u32()?, r.list(|r| Ok((r.doubles()?, r.floats()?)))?)))?;
        Ok(streamer::Saved { transform: Transform { pos, rot }, pieces, parts: streamer::Parts { bodies, ropes } })
    }
    fn piece(&mut self) -> Result<streamer::Piece, String> {
        let (centre, rotation) = self.pose()?;
        Ok(streamer::Piece { centre, rotation, velocity: self.floats()?, spin: self.floats()? })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn character(id: i32, account: u64, name: &[u8]) -> Object {
        Object::new_player(id, 3, account, name, [1.0, 2.0, 3.0], true)
    }

    /// A save is of the map it was made in, whatever the configuration or
    /// a recording says by then.
    #[test]
    fn a_save_keeps_its_map() {
        let dir = std::env::temp_dir().join(format!("sw-map-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let first = ServerConfig { seed: 4_000_000_001, dlc_space: true, base_island: "data/tiles/island 24.xml".into(), ..ServerConfig::default() };
        let map = SavedMap::of(&first);
        map.store(&dir).unwrap();
        assert_eq!(SavedMap::load(&dir), Ok(Some(map.clone())));
        let mut now = ServerConfig { seed: 5, dlc_arid: true, dlc_weapons: true, unlock_all_islands: true, ..first.clone() };
        now.base_island = "data/tiles/island12.xml".into();
        // Nothing is kept yet: the configuration's, or the recording's.
        for recorded in [false, true] {
            assert_eq!(SavedMap::for_save(&dir, SavedMap::of(&now), recorded), Ok(SavedMap::of(&now)));
        }
        for file in ["players.bin", "world.bin"] {
            std::fs::write(dir.join(file), b"").unwrap();
            assert_eq!(SavedMap::for_save(&dir, SavedMap::of(&now), false), Ok(map.clone()), "{file}");
            assert!(SavedMap::for_save(&dir, SavedMap::of(&now), true).unwrap_err().contains("another map"));
            std::fs::remove_file(dir.join(file)).unwrap();
        }
        std::fs::write(dir.join("world.bin"), b"").unwrap();
        let recording = SavedMap { base_island: String::new(), dlc: map.dlc | DLC_WEAPONS, ..map.clone() };
        assert_eq!(SavedMap::for_save(&dir, recording, true), Ok(map.clone()), "the same land");
        map.put_into(&mut now);
        assert_eq!(now, first);
        // A save from before the file, or with a damaged one.
        std::fs::write(dir.join(MAP_FILE), "seed 5\ndlc x\n").unwrap();
        assert!(SavedMap::for_save(&dir, map.clone(), false).is_err() && SavedMap::for_save(&dir, map.clone(), true).is_err());
        std::fs::remove_file(dir.join(MAP_FILE)).unwrap();
        assert!(SavedMap::for_save(&dir, map.clone(), false).unwrap_err().contains("--world"));
        assert_eq!(SavedMap::for_save(&dir, map.clone(), true), Ok(map), "the recording says it");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_recordings_map_is_the_one_it_was_made_in() {
        let mut world = crate::world::tests::sample();
        let cfg = ServerConfig { seed: 5, dlc_weapons: true, dlc_arid: true, ..ServerConfig::default() };
        let map = SavedMap::of_recording(&world, &cfg);
        assert_eq!(map, SavedMap { seed: 29718, dlc: DLC_WEAPONS, ..SavedMap::of(&cfg) }, "its settings do not decode");
        let theirs = ServerConfig { base_island: "data/tiles/island_24.xml".into(), unlock_all_islands: true, ..cfg.clone() };
        world.set_settings(&theirs.game_settings(0)).unwrap();
        let map = SavedMap::of_recording(&world, &cfg);
        assert_eq!((map.base_island.as_str(), map.unlock_all_islands), ("data/tiles/island_24.xml", true));
    }

    #[test]
    fn characters_come_back_as_they_were_saved() {
        let saved = vec![(42, character(3133, 42, b"alice")), (43, character(3140, 43, b"bob"))];
        let data = encode(&saved);
        assert!(data.starts_with(b"stormworks-rs players 2\n"));
        assert_eq!(decode(&data), Ok((saved.clone(), 0)));
        assert_eq!(decode(&encode(&[])), Ok((Vec::new(), 0)));

        let path = std::env::temp_dir().join(format!("sw-players-{}.bin", std::process::id()));
        assert_eq!(load(&path), Ok((Vec::new(), 0)), "no file, no characters");
        store(&path, &saved).unwrap();
        store(&path, &saved[..1]).unwrap();
        assert_eq!(load(&path), Ok((saved[..1].to_vec(), 0)), "the second writing took the place of the first");
        std::fs::remove_file(&path).unwrap();
    }

    /// A file as it was before the entries had checksums.
    fn old_file(entries: &[(u64, Vec<u8>)]) -> Vec<u8> {
        let mut out = Out(PLAYERS_MAGIC_OLD.to_vec());
        out.u32(entries.len() as u32);
        for (account, bytes) in entries {
            out.0.extend(account.to_le_bytes());
            out.bytes(bytes);
        }
        out.0
    }

    #[test]
    fn the_good_entries_of_a_damaged_file_are_kept() {
        let saved: Vec<(u64, Object)> = (0..4).map(|i| (42 + i, character(3133 + i as i32, 42 + i, b"alice"))).collect();
        let data = encode(&saved);
        let without = |gone: usize| [&saved[..gone], &saved[gone + 1..]].concat();
        assert_eq!(decode(b"something else"), Err("not a players file of this server".into()));
        assert_eq!(decode(&data[..PLAYERS_MAGIC.len() + 2]), Ok((Vec::new(), 1)));
        // Cut anywhere: those before the cut, and it is said.
        for n in (PLAYERS_MAGIC.len()..data.len()).step_by(7) {
            let (read, bad) = decode(&data[..n]).unwrap();
            assert!(read[..] == saved[..read.len()] && bad >= 1 && read.len() < 4, "cut at {n}");
        }
        // Any byte changed costs one entry at most, and it is said.
        let entry = (data.len() - PLAYERS_MAGIC.len() - 4) / 4;
        for at in PLAYERS_MAGIC.len()..data.len() {
            let mut odd = data.clone();
            odd[at] ^= 0x41;
            let (read, bad) = decode(&odd).unwrap();
            let expected = match at.checked_sub(PLAYERS_MAGIC.len() + 4) {
                None => saved.clone(),
                Some(in_entries) => without(in_entries / entry),
            };
            // Another count of them says how many it misses.
            let misses = if at < PLAYERS_MAGIC.len() + 4 { bad >= 1 } else { bad == 1 };
            assert!(read == expected && misses, "byte {at}: {} read, {bad} bad", read.len());
        }
        // A big one damaged does not hold the start up, wherever it is.
        let mut big: Vec<u8> = (0..6_000_000u32).map(|i| if i % 4 == 3 { 0 } else { (i.wrapping_mul(0x9E37_79B1) >> 13) as u8 }).collect();
        big[5] = 1;
        let mut file = write_entries(b"", &[vec![1; 9], big, vec![2; 9]]);
        file[3_000_000] ^= 1;
        assert_eq!(read_entries(&file), (vec![&[1u8; 9][..], &[2; 9]], 1));
        let started = std::time::Instant::now();
        file[4 + 17 + 3] ^= 0x40;
        assert_eq!(read_entries(&file).0[0], [1; 9]);
        assert!(started.elapsed().as_secs() < 20, "{:?}", started.elapsed());
        // A file of before: whole, cut short, and with an entry that is no
        // character and one for an account already read.
        let entries: Vec<(u64, Vec<u8>)> = saved.iter().map(|(a, c)| (*a, c.encode().unwrap())).collect();
        let old = old_file(&entries);
        assert_eq!(decode(&old), Ok((saved.clone(), 0)));
        assert_eq!(decode(&old[..old.len() - 1]), Ok((saved[..3].to_vec(), 1)));
        let odd = old_file(&[(7, vec![1, 2]), entries[0].clone(), entries[0].clone()]);
        assert_eq!(decode(&odd), Ok((saved[..1].to_vec(), 2)));
    }

    /// What a start does with damaged files: the good entries are used and
    /// written back, each damaged file stays under a name of its own.
    #[test]
    fn a_damaged_file_is_put_aside_and_saving_goes_on() {
        let dir = std::env::temp_dir().join(format!("sw-damaged-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let (players, addons) = (dir.join("players.bin"), dir.join("addons.bin"));
        assert!(matches!(open_players(&players), Opened { entries, notes, writable: true } if entries.is_empty() && notes.is_empty()));
        let saved = vec![(42, character(3133, 42, b"alice")), (43, character(3140, 43, b"bob"))];
        let data = encode(&saved);
        let mut damaged = Vec::new();
        for (cut, aside) in [(1, "players.bin.bad"), (2, "players.bin.bad2"), (3, "players.bin.bad3")] {
            std::fs::write(&players, &data[..data.len() - cut]).unwrap();
            let opened = open_players(&players);
            assert_eq!((&opened.entries[..], opened.writable, opened.notes.len()), (&saved[..1], true, 1));
            assert!(opened.notes[0].contains(aside) && opened.notes[0].contains("1 entry(ies)"), "{:?}", opened.notes);
            damaged.push((dir.join(aside), data[..data.len() - cut].to_vec()));
            assert_eq!(load(&players), Ok((saved[..1].to_vec(), 0)), "what was good is in its place at once");
            assert!(open_players(&players).notes.is_empty(), "and the next start has nothing to say");
        }
        for (aside, bytes) in damaged {
            assert_eq!(std::fs::read(aside).unwrap(), bytes);
        }
        let kept: Vec<(String, sw_script::savedata::Saved)> = ["one", "two"].map(|name| (name.to_owned(), Default::default())).to_vec();
        let data = encode_addons(&kept);
        assert_eq!(decode_addons(&data), Ok((kept.clone(), 0)));
        std::fs::write(&addons, &data[..data.len() - 1]).unwrap();
        let opened = open_addons(&addons);
        assert_eq!((opened.entries, opened.writable, opened.notes.len()), (kept[..1].to_vec(), true, 1));
        assert_eq!(std::fs::read(dir.join("addons.bin.bad")).unwrap(), data[..data.len() - 1]);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A line of a save's map that was damaged is not another map.
    #[test]
    fn a_damaged_map_is_not_another_one() {
        let dir = std::env::temp_dir().join(format!("sw-map-damaged-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let map = SavedMap { seed: 29718, ..SavedMap::of(&ServerConfig::default()) };
        // As it was written before there was a check: read, and written anew.
        std::fs::write(dir.join(MAP_FILE), format!("{map}\n")).unwrap();
        assert_eq!(SavedMap::load(&dir), Ok(Some(map.clone())));
        map.store(&dir).unwrap();
        assert_eq!(SavedMap::load(&dir), Ok(Some(map.clone())));
        let text = std::fs::read_to_string(dir.join(MAP_FILE)).unwrap();
        std::fs::write(dir.join(MAP_FILE), text.replace("29718", "29918")).unwrap();
        assert!(SavedMap::load(&dir).unwrap_err().contains("is damaged"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// This test program again with one test, told a folder in `var`.
    fn beside(test: &str, var: &str, dir: &Path) -> std::process::Child {
        std::process::Command::new(std::env::current_exe().unwrap())
            .args([&format!("save::tests::{test}"), "--exact"])
            .env(var, dir)
            .stdout(std::process::Stdio::null())
            .spawn()
            .unwrap()
    }

    fn wait_for(file: &Path) {
        let until = std::time::Instant::now() + std::time::Duration::from_secs(60);
        while !file.exists() && std::time::Instant::now() < until {
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }

    /// Only for the test after it, which runs it in a process of its own:
    /// writes one save after the other until it is killed.
    #[test]
    fn writes_saves_until_it_is_killed() {
        let Some(dir) = std::env::var_os("SW_TEST_WRITES").map(std::path::PathBuf::from) else { return };
        let mut world = WorldSave::of(&crate::world::tests::sample(), 0, false, None, &[]);
        world.tiles = vec![((0, 0), vec![7; 1 << 20])];
        for n in 0..5000u32 {
            world.time_of_day = n;
            let of_it = Beside {
                addons: Some(vec![(n.to_string(), Default::default())]),
                players: Some((0..200).map(|i| u64::from(n) << 32 | i).map(|a| (a, character(1, a, b"alice"))).collect()),
                lock: None,
            };
            write_save(&dir.join("world.bin"), &world, &dir.join("world.bin"), &of_it).unwrap();
            if n == 1 {
                std::fs::write(dir.join("writing"), "").unwrap();
            }
        }
    }

    /// Killed at any moment of the writing, each file is a whole one.
    #[test]
    fn a_kill_in_the_middle_of_writing_leaves_whole_files() {
        let dir = std::env::temp_dir().join(format!("sw-kill-{}", std::process::id()));
        for n in 0..8 {
            std::fs::create_dir_all(&dir).unwrap();
            let mut writer = beside("writes_saves_until_it_is_killed", "SW_TEST_WRITES", &dir);
            wait_for(&dir.join("writing"));
            std::thread::sleep(std::time::Duration::from_micros(3700 * n));
            writer.kill().unwrap();
            writer.wait().unwrap();
            let (world, bad) = load_world(&dir.join("world.bin")).unwrap().unwrap();
            assert_eq!((bad, world.tiles[0].1.len()), (0, 1 << 20));
            let players = open_players(&dir.join("players.bin"));
            let addons = open_addons(&dir.join("addons.bin"));
            assert!(players.notes.is_empty() && addons.notes.is_empty(), "{:?} {:?}", players.notes, addons.notes);
            // They are of the same save, or the later ones were not yet written.
            let addons: u32 = addons.entries[0].0.parse().unwrap();
            let players = (players.entries[0].0 >> 32) as u32;
            assert!(world.time_of_day - players <= 1 && players - addons <= 1, "{} {players} {addons}", world.time_of_day);
            std::fs::remove_dir_all(&dir).unwrap();
        }
    }

    /// Only for the test after it, which runs it in a process of its own:
    /// takes a folder, says so, and waits to be killed.
    #[test]
    fn holds_a_save_folder() {
        let Some(dir) = std::env::var_os("SW_TEST_HOLDS") else { return };
        let held = FolderLock::take(Path::new(&dir), std::time::Duration::ZERO).unwrap();
        std::fs::write(Path::new(&dir).join("held"), if held.is_some() { "yes" } else { "no" }).unwrap();
        std::thread::sleep(std::time::Duration::from_secs(60));
    }

    /// One server at a time has a save's folder; one that was killed has it
    /// no longer, though its file is still there.
    #[test]
    fn a_save_folder_is_one_servers_until_it_ends() {
        let zero = std::time::Duration::ZERO;
        let dir = std::env::temp_dir().join(format!("sw-lock-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut other = beside("holds_a_save_folder", "SW_TEST_HOLDS", &dir);
        wait_for(&dir.join("held"));
        let taken = FolderLock::take(&dir, zero).unwrap();
        other.kill().unwrap();
        other.wait().unwrap();
        assert!(taken.is_none(), "another process has it");
        let (mine, trouble) = FolderLock::take(&dir, std::time::Duration::from_secs(5)).unwrap().expect("nobody has it now");
        assert!(trouble.is_none() && dir.join(LOCK_FILE).exists());
        assert!(FolderLock::take(&dir, zero).unwrap().is_none());
        drop(mine);
        assert!(FolderLock::take(&dir, zero).unwrap().is_some());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    use sw_core::definition::{ComponentDefinition, LogicNode, Voxel};
    use sw_proto::Event;

    fn catalog() -> Catalog {
        let cell = |position| Voxel { position, flags: 1, shape: 0 };
        let node = |is_output| LogicNode { is_output, kind: 0, position: [0, 0, 0] };
        let mut catalog = Catalog::empty();
        catalog.insert("01_block", ComponentDefinition { class: 0, mass: 1.0, voxels: vec![cell([0, 0, 0])], ..Default::default() });
        catalog.insert("button_push", ComponentDefinition { class: 8, mass: 1.0, voxels: vec![cell([0, 0, 0])], nodes: vec![node(true)], ..Default::default() });
        catalog.insert("indicator", ComponentDefinition { class: 21, mass: 1.0, voxels: vec![cell([0, 0, 0])], nodes: vec![node(false)], ..Default::default() });
        let holder = ComponentDefinition { class: 32, mass: 1.0, voxels: vec![cell([0, 0, 0]), cell([0, 1, 0])], inventory_default_item: 10, ..Default::default() };
        catalog.insert("inventory_equipment_fire_extinguisher", holder);
        catalog
    }

    /// A button linked to a lamp, a block and a holder of equipment.
    const PANEL: &str = "<vehicle><bodies><body><components>\
        <c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c>\
        <c d=\"button_push\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"2\" y=\"1\"/></o></c>\
        <c d=\"indicator\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"5\" y=\"1\"/></o></c>\
        <c d=\"inventory_equipment_fire_extinguisher\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"1\"/></o></c>\
        </components></body></bodies><logic_node_links><logic_node_link>\
        <voxel_pos_0 x=\"2\" y=\"1\"/><voxel_pos_1 x=\"5\" y=\"1\"/></logic_node_link></logic_node_links></vehicle>";

    /// The recorded sample with an island the players do not own yet, a
    /// weather and a creative menu.
    fn base() -> World {
        let mut world = crate::world::tests::sample_with_contents();
        let tile = Event::InitTile { x: 3, y: 4, name: b"data/tiles/t.xml".to_vec(), flag: false };
        crate::world::tests::add_recorded(&mut world, tile.to_item().unwrap());
        crate::world::tests::add_recorded(&mut world, PoolItem { type_id: 90, body: vec![0; 16] });
        crate::world::tests::add_recorded(&mut world, PoolItem { type_id: 135, body: vec![1; 40] });
        world
    }

    /// A world players have changed: the island bought, the time and the
    /// weather set, two vehicles put in, one from a workbench with its
    /// button on and its holder emptied.
    fn played() -> (World, u32) {
        let mut catalog = catalog();
        let mut world = base();
        world.set_owned(&[(0, 0), (3, 4)].into_iter().collect());
        world.replace_recorded(PoolItem { type_id: 90, body: vec![7; 16] });
        world.replace_recorded(PoolItem { type_id: 135, body: vec![5; 40] });
        let at = Transform { pos: [10.0, 2.5, -4.0], rot: [0.0, 0.6, 0.0, 0.8] };
        let id = world.spawn_vehicle("panel", Definition::parse(PANEL, Some(&mut catalog)).unwrap(), at).id;
        let from = FromWorkbench {
            home: at,
            stood: Some([9.0, 2.0, -5.0]),
            zone_id: Some(28),
            area: b"hangar_edit".to_vec(),
            place: [-139.0, 24.5, 257.75],
            packed: Arc::new(vec![1, 2, 3]),
        };
        world.set_workbench(id, from);
        let panel = world.spawned_mut().last_mut().unwrap();
        // Locked and made invulnerable by an addon.
        (panel.record.editable, panel.record.invulnerable, panel.record.transponder) = (false, true, Some(false));
        let button = ButtonState { body: 0, component: 1, on: true, key: 1.0, lever: 0.25 };
        assert!(panel.logic.as_mut().expect("the panel has logic").set_button_state(&button));
        assert!(panel.state.as_mut().expect("the panel's state is known").set_held(0, [1, 0, 0], Item::EMPTY));
        let small = Definition::parse(crate::vehicle::tests::SMALL, Some(&mut catalog)).unwrap();
        world.spawn_vehicle("small", small, Transform { pos: [-3.0, 30.0, 1.5], ..Transform::default() });
        world.spawned_mut().iter_mut().for_each(|v| v.first_spawn = false);
        // A tile the server let go, in the state it left it in.
        world.set_tile_state(-8, 11, vec![0, 3, 0, 0, 0, 1, 1, 0, 0, 0, 7]);
        (world, id)
    }

    #[test]
    fn a_saved_world_comes_back_with_its_vehicles_islands_time_and_currency() {
        let (mut world, panel) = played();
        let currency = Event::SetCurrency { dword_10: 77, dword_14: 88 }.to_item().unwrap();
        let unlocked_research = Event::SetUnlockedResearch { ids: vec![7, 9] }.to_item().unwrap();
        let active_research = Event::AddLocalResearch { kind: 0, id: 8, name: vec![], ticks: 0 }.to_item().unwrap();
        let component_inventory = Event::SetInventory {
            items: vec![
                sw_proto::world::InventoryItem { name: b"01_block".to_vec(), flag: true },
                sw_proto::world::InventoryItem { name: b"02_wedge".to_vec(), flag: false },
            ],
        }
        .to_item()
        .unwrap();
        for event in [&currency, &unlocked_research, &active_research, &component_inventory] {
            world.replace_or_add_recorded(event.clone());
        }
        world.set_tile_inventory((3, 4), TileInventory { coal: 8, uranium: 9, diesel: 123.5, jet: 67.25, solid: 10 });
        world.set_tile_inventory((-2, 9), TileInventory { coal: 4, uranium: 5, diesel: 10.0, jet: 20.0, solid: 6 });
        let saved = WorldSave::of(&world, 12345, true, Some(&[1u8; 40][..]), &[]);
        for event in [&currency, &unlocked_research, &active_research, &component_inventory] {
            assert!(saved.events.contains(event));
        }
        assert_eq!(saved.vehicles.len(), 2);
        assert_eq!(saved.owned, [(0, 0), (3, 4)]);
        assert_eq!(saved.tile_fuel, [((-2, 9), [10.0, 20.0]), ((3, 4), [123.5, 67.25])]);
        assert_eq!(saved.tile_inventory, [
            ((-2, 9), TileInventory { coal: 4, uranium: 5, diesel: 10.0, jet: 20.0, solid: 6 }),
            ((3, 4), TileInventory { coal: 8, uranium: 9, diesel: 123.5, jet: 67.25, solid: 10 }),
        ]);
        assert_eq!(saved.vehicles[0].buttons.iter().find(|b| b.component == 1).map(|b| (b.on, b.lever)), Some((true, 0.25)));
        assert_eq!(saved.vehicles[0].holders, [(0, [1, 0, 0], Item::EMPTY)]);
        // Of the tiles, the one the server left; not the recorded ones.
        assert_eq!(saved.tiles, [((-8, 11), vec![0, 3, 0, 0, 0, 1, 1, 0, 0, 0, 7])]);
        // Those put in at every start are not kept.
        assert_eq!(WorldSave::of(&world, 0, false, None, &[panel]).vehicles.len(), 1);

        // Written whole, read back the same.
        let dir = std::env::temp_dir().join(format!("sw-world-save-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("world.bin");
        assert_eq!(load_world(&path), Ok(None), "no file, nothing to load");
        let written = write_world(&path, &saved).unwrap();
        assert_eq!((written.vehicles, written.bytes), (2, std::fs::metadata(&path).unwrap().len() as usize));
        let (read, bad) = load_world(&path).unwrap().unwrap();
        assert_eq!((&read, bad), (&sceneless(&saved), 0));

        // Everything dropped: the recorded world anew, and the save put
        // into it.
        let mut fresh = base();
        assert!(fresh.spawned().is_empty());
        let mut catalog = catalog();
        let done = read.restore(&mut fresh, Some(&mut catalog), Some(&[1u8; 40][..]));
        assert_eq!(done.notes, Vec::<String>::new());
        assert_eq!(done.vehicles.len(), 2);
        assert!(fresh.spawned().iter().all(|v| !v.first_spawn), "restored vehicles have already had their first load");
        assert_eq!(fresh.recorded(87), Some(&12345u32.to_le_bytes()[..]));
        assert_eq!(fresh.recorded(98), Some(&currency.body[..]));
        assert_eq!(fresh.recorded(122), Some(&unlocked_research.body[..]));
        assert_eq!(fresh.recorded(125), Some(&active_research.body[..]));
        assert_eq!(fresh.recorded(128), Some(&component_inventory.body[..]));
        assert_eq!(fresh.recorded(90), Some(&[7u8; 16][..]));
        assert_eq!(fresh.recorded(135), Some(&[5u8; 40][..]), "the menu as the players set it");
        let mut owned = fresh.owned_tiles();
        owned.sort_unstable();
        owned.dedup();
        assert_eq!(owned, [(0, 0), (3, 4)]);
        assert_eq!(fresh.tile_state(-8, 11), [0, 3, 0, 0, 0, 1, 1, 0, 0, 0, 7]);
        assert!(fresh.tile_states().iter().any(|(at, _, ours)| *at == (-8, 11) && *ours));
        assert_eq!(fresh.tile_fuel_stocks(), saved.tile_fuel);
        assert_eq!(fresh.tile_inventories(), saved.tile_inventory);
        let again: Vec<SavedVehicle> = fresh.spawned().iter().map(SavedVehicle::of).collect();
        assert_eq!(again, saved.vehicles, "the same vehicles, where they were, with their buttons and holders");
        // What clients are told of the panel: its holder as it was left.
        let panel = &fresh.spawned()[0];
        assert_eq!(panel.state.as_ref().unwrap().held(0, [1, 1, 0]), Some(Item::EMPTY));
        assert_eq!(panel.workbench.as_ref().map(|w| w.zone_id), Some(Some(28)));
        // Still locked: nobody takes it back into a workbench after the
        // restart either (`is_editable` of the original's save).
        assert_eq!((panel.record.editable, panel.record.invulnerable, panel.record.on_map, panel.record.transponder), (false, true, true, Some(false)));
        assert!(fresh.spawned()[1].record.editable, "the other as a fresh spawn");
        // And a save of the restored world is the save it came from.
        assert_eq!(WorldSave::of(&fresh, 12345, true, Some(&[1u8; 40][..]), &[]), saved);

        // A configuration changed since: its menu is kept.
        let mut fresh = base();
        let done = read.restore(&mut fresh, Some(&mut catalog), Some(&[2u8; 40][..]));
        assert_eq!(done.notes.len(), 1, "{:?}", done.notes);
        assert_eq!(fresh.recorded(135), Some(&[1u8; 40][..]), "as recorded, not as saved");

        // Saved with no research under way: the recording's is over.
        let mut fresh = base();
        fresh.set_research(Some(active_research.clone()));
        let idle = WorldSave { events: saved.events.iter().filter(|e| e.type_id != 125).cloned().collect(), ..saved.clone() };
        idle.restore(&mut fresh, Some(&mut catalog), Some(&[1u8; 40][..]));
        assert_eq!(fresh.recorded(125), None);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    fn empty_scene() -> Scene {
        Scene { vehicle_counter: 2, group_counter: 2, next_object_id: 1, objects: Vec::new(), names: Vec::new(), ghosts: Vec::new(), bare: true, unread: 0, ropes: None }
    }

    /// One sent back to its workbench is as built after a restart too, when
    /// it was saved before it was read again.
    #[test]
    fn a_vehicle_sent_home_is_saved_as_built() {
        let (mut world, panel) = played();
        for fresh in [false, true] {
            let vehicle = world.record_mut(panel).unwrap();
            (vehicle.first_spawn, vehicle.streamed.fresh) = (true, fresh);
            let saved = WorldSave { scene: Some(empty_scene()), ..WorldSave::of(&world, 0, false, None, &[]) };
            let (read, _) = WorldSave::decode(&saved.encode()).unwrap();
            let mut back = base();
            let done = read.restore(&mut back, Some(&mut catalog()), None);
            assert_eq!((read.vehicles[0].to_load, done.notes.len()), (true, 0));
            let back = back.record(panel).unwrap();
            let on = back.logic.as_ref().unwrap().button_states().iter().any(|b| b.on);
            let held = back.state.as_ref().unwrap().held(0, [1, 1, 0]).unwrap();
            assert_eq!((on, held == Item::EMPTY), (!fresh, !fresh), "to be read again: {fresh}");
        }
    }

    /// Whose a vehicle is is kept with it: after a restart he answers for it
    /// as before, not each spawn for itself. A file of before has nobody.
    #[test]
    fn a_vehicle_is_its_players_after_a_restart_too() {
        let (mut world, panel) = played();
        let payers = |world: &World| world.records().map(crate::vehicle::Vehicle::payer).collect::<Vec<_>>();
        let nobodys = payers(&world);
        for owner in [0, 43] {
            world.record_mut(panel).unwrap().owner = owner;
            let apart = WorldSave::of(&world, 0, false, None, &[]);
            for saved in [WorldSave { scene: Some(empty_scene()), ..apart.clone() }, apart] {
                let (read, bad) = WorldSave::decode(&saved.encode()).unwrap();
                assert_eq!((read.vehicles[0].owner, read.vehicles[1].owner, bad), (owner, 0, 0));
                assert_eq!(read.vehicles[0].ammunition, saved.vehicles[0].ammunition);
                let mut fresh = base();
                read.restore(&mut fresh, Some(&mut catalog()), None);
                assert_eq!(payers(&fresh), [if owner == 0 { nobodys[0] } else { owner }, nobodys[1]]);
            }
        }
    }

    /// Of the vehicles a spawn was cut into, one's document has the ropes
    /// to the others: they are read back with it, whether the world comes
    /// back whole or its vehicles are spawned anew.
    #[test]
    fn a_rope_to_another_vehicle_of_the_spawn_comes_back() {
        let mut catalog = catalog();
        let roped = "<vehicle><bodies><body><components><c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c></components></body></bodies>\
            <logic_node_links><logic_node_link type=\"8\"><voxel_pos_0/><voxel_pos_1 x=\"30\"/></logic_node_link></logic_node_links></vehicle>";
        let mut world = base();
        let one = |catalog: &mut Catalog| Definition::parse(roped, Some(catalog)).unwrap();
        world.spawn_group("towed", vec![one(&mut catalog), one(&mut catalog)], Transform::default());
        let apart = WorldSave::of(&world, 0, false, None, &[]);
        for saved in [WorldSave { scene: Some(empty_scene()), ..apart.clone() }, apart] {
            let mut fresh = base();
            saved.restore(&mut fresh, Some(&mut catalog), None);
            assert_eq!(fresh.records().map(|v| v.definition.rope_links.clone()).collect::<Vec<_>>(), [[[[0; 3], [30, 0, 0]]], [[[0; 3], [30, 0, 0]]]]);
        }
    }

    /// The day's length the menu set and the date are kept, as the
    /// original's save has them (`<game_mode_settings day_length>`, the
    /// clock's `day`, `month`, `year`); a configuration changed since keeps
    /// its own length.
    #[test]
    fn the_days_length_and_the_date_are_kept() {
        let config = crate::config::ServerConfig::default().game_settings(0);
        let fresh = || {
            let mut world = base();
            world.set_settings(&config).unwrap();
            crate::world::tests::add_recorded(&mut world, PoolItem { type_id: 88, body: [0i32, 5, 2032].map(i32::to_le_bytes).concat() });
            world
        };
        let mut world = fresh();
        let date = [3i32, 11, 2034].map(i32::to_le_bytes).concat();
        world.replace_recorded(PoolItem { type_id: 88, body: date.clone() });
        world.set_day_length(1);
        let mut saved = WorldSave::of(&world, 1800, true, None, &[]);
        saved.day_length = Some((30, 1));
        let (read, bad) = WorldSave::decode(&saved.encode()).unwrap();
        assert_eq!((&read, bad), (&saved, 0));

        let mut back = fresh();
        let done = read.restore(&mut back, None, None);
        assert_eq!(done.notes, Vec::<String>::new());
        assert_eq!((back.day_length(), back.recorded(88)), (Some(1), Some(&date[..])));
        let mut settings = back.settings().unwrap();
        settings.day_length = 30;
        assert_eq!(settings, config, "nothing else of the settings changed");

        let mut changed = fresh();
        changed.set_day_length(20);
        let done = read.restore(&mut changed, None, None);
        assert_eq!(done.notes.len(), 1, "{:?}", done.notes);
        assert_eq!(changed.day_length(), Some(20));
    }

    /// The drill rods are kept where they lay, with their lengths.
    #[test]
    fn drill_rods_are_kept_with_the_world() {
        let (world, _) = played();
        let mut saved = WorldSave::of(&world, 7, false, None, &[]);
        assert!(saved.rods.is_empty(), "the world alone knows no rods: the physics has them");
        let mut transform = [0.0; 16];
        for (k, v) in transform.iter_mut().enumerate() {
            *v = k as f64 * 0.5 - 3.25;
        }
        saved.rods = vec![SavedRod { transform, segments: 3 }, SavedRod { transform: [1.0; 16], segments: 1 }];
        let (read, bad) = WorldSave::decode(&saved.encode()).unwrap();
        assert_eq!((read, bad), (sceneless(&saved), 0));
    }

    /// The same as a file without a scene has it: the vehicles' ids and
    /// what is not of their documents are not in there.
    fn sceneless(saved: &WorldSave) -> WorldSave {
        let vehicles = saved.vehicles.iter().map(|v| SavedVehicle { id: 0, kept: KeptFlags::default(), tooltip: Vec::new(), state: None, bodies: None, ..v.clone() }).collect();
        WorldSave { scene: None, vehicles, weather_clock: None, discovered: Vec::new(), ..saved.clone() }
    }

    /// A `world.bin` with this body.
    fn frame(body: &[u8]) -> Vec<u8> {
        let mut data = WORLD_MAGIC.to_vec();
        data.extend((body.len() as u32).to_le_bytes());
        data.extend(body);
        data.extend(crc32(body).to_le_bytes());
        data
    }

    /// A build may have a state longer than what a peer may send; it is
    /// read back. One that does not read, or is of another build, costs
    /// its vehicle's state alone, and is told.
    #[test]
    fn a_state_of_any_length_is_read_back_and_a_bad_one_costs_itself() {
        let (world, _) = played();
        let mut saved = WorldSave::of(&world, 7, false, None, &[]);
        saved.scene.get_or_insert_default();
        let last = saved.vehicles.len() - 1;
        let long: Vec<u8> = (0..sw_proto::pack::MAX_UNPACKED + 4096).map(|i| (i / 4096) as u8).collect();
        saved.vehicles[last].state = Some(KeptState { layout: 7, block: long.clone(), lists: Vec::new() });
        assert!(saved.vehicles[0].state.is_some() && last > 0);
        let encoded = saved.encode();
        let (read, bad) = WorldSave::decode(&encoded).unwrap();
        assert!(bad == 0 && read == saved, "read back as it was");
        let notes = |read: &WorldSave| read.restore(&mut crate::world::tests::sample(), Some(&mut catalog()), None).notes.into_iter().filter(|n| n.contains("its state")).count();
        assert_eq!(notes(&read), 1, "it is of no build of that vehicle");

        let mut body = encoded[WORLD_MAGIC.len() + 4..encoded.len() - 4].to_vec();
        let packed = sw_proto::pack::pack(&long);
        let at = body.windows(64).position(|w| w == &packed[..64]).unwrap();
        body[at] ^= 1;
        let (read, bad) = WorldSave::decode(&frame(&body)).unwrap();
        assert_eq!(bad, 0);
        assert_eq!((read.vehicles[last].state.is_none(), read.vehicles[last].unread), (true, true));
        assert_eq!((&read.vehicles[0], &read.scene), (&saved.vehicles[0], &saved.scene));
        assert_eq!(notes(&read), 1);
    }

    /// What would not read again does not take the last save's place.
    #[test]
    fn a_save_that_would_not_read_leaves_the_last_one() {
        let dir = std::env::temp_dir().join(format!("sw-world-unread-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("world.bin");
        let mut good = WorldSave::of(&played().0, 7, false, None, &[]);
        good.scene.get_or_insert_default();
        write_world(&path, &good).unwrap();
        let mut bad = good.clone();
        bad.discovered = vec![(1, 2); MAX_ENTRIES + 1];
        assert!(write_world(&path, &bad).unwrap_err().contains("does not read again"));
        assert_eq!(load_world(&path).unwrap().unwrap(), (good, 0));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Before SWF4 the money went up to 2^32 - 1; read as the `i32` it is
    /// now, 2^31 and more would be a debt. Since then it can be one.
    #[test]
    fn money_above_2_31_of_an_older_save_is_not_read_as_a_debt() {
        let mut saved = WorldSave::of(&base(), 7, false, None, &[]);
        let currency = |money: u32, points: u32| Event::SetCurrency { dword_10: money, dword_14: points }.to_item().unwrap();
        saved.events = vec![currency(3_000_000_000, 12)];
        let encoded = saved.encode();
        assert_eq!(WorldSave::decode(&encoded).unwrap().0.events, saved.events);
        // SWF3: the same without the counts of the ammunition and of the
        // researched components, both 0, and the addons' "none", before the
        // rods' count.
        let body = &encoded[WORLD_MAGIC.len() + 4..encoded.len() - 4];
        let tag = body.windows(4).rposition(|w| w == WORLD_EXT_V5_MAGIC.to_le_bytes()).unwrap();
        let mut old = body[..body.len() - 9].to_vec();
        old[tag..tag + 4].copy_from_slice(&WORLD_EXT_V3_MAGIC.to_le_bytes());
        let read = WorldSave::decode(&frame(&old)).unwrap().0;
        assert_eq!(read.events, [currency(i32::MAX as u32, 12)]);
    }

    /// The switches of the menu a save has are those the server goes by
    /// (`sub_1406F8DF0` takes in event 135), not only what clients are told;
    /// those of a configuration changed since stay.
    #[test]
    fn the_menus_switches_of_a_save_are_the_servers_own() {
        let config = crate::config::ServerConfig::default().game_settings(0);
        let switches = |world: &World| world.settings().unwrap().creative_menu_settings();
        let menu = |of: &sw_proto::world::CreativeMenuSettings| Event::SyncCreativeMenuSettings(*of).to_item().unwrap();
        let fresh = || {
            let mut world = base();
            world.set_settings(&config).unwrap();
            world.replace_or_add_recorded(menu(&config.creative_menu_settings()));
            world
        };
        let mut set = config.clone();
        (set.vehicle_spawning, set.unlock_all_components) = (!config.vehicle_spawning, !config.unlock_all_components);
        let set = set.creative_menu_settings();
        let mut world = fresh();
        world.replace_recorded(menu(&set));
        let configured = menu(&config.creative_menu_settings()).body;
        let saved = WorldSave::of(&world, 7, false, Some(&configured), &[]);

        let mut back = fresh();
        saved.restore(&mut back, None, Some(&configured));
        assert_eq!(switches(&back), set);
        let mut changed = fresh();
        saved.restore(&mut changed, None, Some(&[2; 33]));
        assert_eq!(switches(&changed), config.creative_menu_settings());
    }

    /// The original lists the components anew at every start and takes only
    /// what is unlocked from its save (`sub_1403D2B40`, `sub_1403D6050`): a
    /// part of a mod that came later is there, and one new under a
    /// technology that is done is unlocked.
    #[test]
    fn parts_that_came_after_the_save_are_listed() {
        let list = |parts: &[(&str, bool)]| {
            let items = parts.iter().map(|(name, flag)| sw_proto::world::InventoryItem { name: name.as_bytes().to_vec(), flag: *flag }).collect();
            Event::SetInventory { items }.to_item().unwrap()
        };
        let mut world = base();
        world.replace_or_add_recorded(Event::SetUnlockedResearch { ids: vec![5] }.to_item().unwrap());
        world.replace_or_add_recorded(list(&[("01_block", true), ("Hatch", true), ("jet_engine", false), ("gone_part", true)]));
        let saved = WorldSave::of(&world, 7, false, None, &[]);
        let mut fresh = base();
        // `door_manual` is of the technology 5, `door_dock_small` is not.
        let now = [("mod_part", true), ("01_block", true), ("door_dock_small", false), ("door_manual", false), ("hatch", false), ("jet_engine", false), ("microprocessor", false)];
        fresh.replace_or_add_recorded(list(&now));
        saved.restore(&mut fresh, None, None);
        let open = [("mod_part", true), ("01_block", true), ("door_dock_small", false), ("door_manual", true), ("hatch", true), ("jet_engine", false), ("microprocessor", false)];
        assert_eq!(fresh.recorded(128), Some(&list(&open).body[..]));
        assert_eq!(fresh.researched(), ["gone_part"], "known by its name should its mod come back");
    }

    /// The rounds left in a vehicle's weapons are kept, as the original's
    /// state file keeps them; an older save's vehicles come back full.
    #[test]
    fn the_ammunition_and_the_researched_components_are_kept() {
        let armed = |ammunition: Option<Vec<Ammunition>>, saved: &WorldSave| {
            let mut catalog = armed_catalog();
            let mut fresh = base();
            let mut saved = saved.clone();
            saved.vehicles[0].ammunition = ammunition;
            let (read, _) = WorldSave::decode(&saved.encode()).unwrap();
            let done = read.restore(&mut fresh, Some(&mut catalog), None);
            (fresh.spawned()[0].ammunition().iter().map(|a| a.loaded).collect::<Vec<_>>(), done.notes.len(), fresh.researched().to_vec())
        };
        let mut world = base();
        let launcher = Definition::parse(LAUNCHER, Some(&mut armed_catalog())).unwrap();
        world.spawn_vehicle("launcher", launcher, Transform::default());
        let vehicle = world.spawned_mut().last_mut().unwrap();
        vehicle.first_spawn = false;
        let mut left = vehicle.ammunition();
        assert_eq!(left.iter().map(|a| a.loaded).collect::<Vec<_>>(), [4]);
        left[0].loaded = 1;
        assert_eq!(vehicle.set_ammunition(&left), 0);
        world.replace_or_add_recorded(Event::SetInventory { items: Vec::new() }.to_item().unwrap());
        world.unlock(None, &["large_rotor".into()]).unwrap();
        let saved = WorldSave::of(&world, 7, false, None, &[]);
        let names = vec!["large_rotor".to_string()];
        assert_eq!(saved.vehicles[0].ammunition, Some(left.clone()));
        assert_eq!(armed(Some(left.clone()), &saved), (vec![1], 0, names.clone()));
        assert_eq!(armed(None, &saved), (vec![4], 0, names.clone()));
        left[0].component = 9;
        assert_eq!(armed(Some(left), &saved), (vec![4], 1, names));

        // Saved before it was ever loaded: a first spawn still, which pays
        // as it is loaded.
        let id = world.spawned()[0].id;
        world.let_go(id).unwrap().first_spawn = true;
        let saved = WorldSave::of(&world, 7, false, None, &[]);
        assert!(saved.vehicles[0].to_load);
        let mut fresh = base();
        let (read, _) = WorldSave::decode(&saved.encode()).unwrap();
        read.restore(&mut fresh, Some(&mut armed_catalog()), None);
        assert!(fresh.spawned().is_empty() && fresh.unloaded()[0].first_spawn);
    }

    fn armed_catalog() -> Catalog {
        let mut catalog = catalog();
        let voxels = vec![Voxel { position: [0, 0, 0], flags: 1, shape: 0 }];
        catalog.insert("launcher", ComponentDefinition { class: 44, weapon_type: 6, weapon_ammo_capacity: 4, mass: 1.0, voxels, ..Default::default() });
        catalog
    }

    /// A launcher of four rockets on a block.
    const LAUNCHER: &str = "<vehicle><bodies><body><components>\
        <c d=\"01_block\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp/></o></c>\
        <c d=\"launcher\"><o r=\"1,0,0,0,1,0,0,0,1\"><vp x=\"1\"/></o></c>\
        </components></body></bodies></vehicle>";

    fn zone(parent_vehicle_id: u32) -> Zone {
        let component = sw_script::playlist::Component { kind: 10, id: 7, name: "type=mission_zone,size=small".into(), display_name: "pad".into(), show_on_map: true, ..Default::default() };
        Zone { parent_vehicle_id, ..Zone::new(&component, &sw_script::addon::translation([1000.0, 2.0, 3.0]), |_, _| None) }
    }

    /// The zones, path nodes and map id counter are read back as they were;
    /// put into a world, a zone's vehicle is the one that came back.
    #[test]
    fn the_addons_part_of_the_world_comes_back() {
        let (world, _) = played();
        let mut saved = WorldSave::of(&world, 7, false, None, &[]);
        let ids: Vec<u32> = { let mut ids: Vec<u32> = world.records().map(|v| v.id).collect(); ids.sort_unstable(); ids };
        let last = *ids.last().unwrap();
        let node = PlacedNode { at: [1.5, -2.5], tags: "ocean_path".into(), links: vec![0, 4] };
        saved.addon_world = Some(AddonWorld { map_ids: 41, zones: Arc::new(vec![zone(0), zone(last), zone(9999)]), nodes: Arc::new(vec![node.clone()]), vehicles: ids, object_names: Vec::new(), bare: false });
        let (read, bad) = WorldSave::decode(&saved.encode()).unwrap();
        assert_eq!((&read, bad), (&sceneless(&saved), 0));

        let mut fresh = base();
        // One more vehicle first, so that the ids differ.
        let panel = Definition::parse(PANEL, Some(&mut catalog())).unwrap();
        fresh.spawn_vehicle("other", panel, Transform::default());
        let done = read.restore(&mut fresh, Some(&mut catalog()), None);
        let addons = done.addon_world.unwrap();
        let new = *done.vehicles.last().unwrap();
        assert_ne!(new, last);
        assert_eq!(addons.zones.iter().map(|z| z.parent_vehicle_id).collect::<Vec<_>>(), [0, new, 0]);
        assert_eq!((addons.map_ids, &addons.nodes[..]), (41, &[node][..]));

        // The first vehicle does not read: the last is still the zone's.
        let encoded = saved.encode();
        let mut body = encoded[WORLD_MAGIC.len() + 4..encoded.len() - 4].to_vec();
        let mut first = Out::default();
        first.vehicle(&saved.vehicles[0], &saved.vehicles[0].definition);
        let at = body.windows(first.0.len()).position(|w| w == first.0).unwrap();
        body[at..at + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        let (read, bad) = WorldSave::decode(&frame(&body)).unwrap();
        assert_eq!((read.vehicles.len(), bad), (saved.vehicles.len() - 1, 1));
        let done = read.restore(&mut base(), Some(&mut catalog()), None);
        assert_eq!(done.addon_world.unwrap().zones[1].parent_vehicle_id, *done.vehicles.last().unwrap());
    }

    /// The addons' file beside a world is this save's: an older one's does
    /// not stay when the addons have nothing to keep, and a run without
    /// addons keeps its own.
    #[test]
    fn the_addons_file_is_of_the_save_it_is_beside() {
        let dir = std::env::temp_dir().join(format!("sw-addons-bin-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("own")).unwrap();
        std::fs::create_dir_all(dir.join("other")).unwrap();
        let (own, other) = (dir.join("own/world.bin"), dir.join("other/world.bin"));
        let read = |world: &Path| std::fs::read(world.with_file_name("addons.bin")).ok().map(|b| decode_addons(&b).unwrap().0.len());
        let lua = sw_script::mlua::Lua::new();
        let saved = sw_script::savedata::write(&lua, &lua.create_table().unwrap()).unwrap();
        store_addons(&own, &own, Some(&[("one".into(), saved)])).unwrap();
        assert_eq!((read(&own), read(&other)), (Some(1), None));
        store_addons(&own, &own, None).unwrap();
        store_addons(&other, &own, None).unwrap();
        assert_eq!((read(&own), read(&other)), (Some(1), Some(1)));
        store_addons(&own, &own, Some(&[])).unwrap();
        store_addons(&other, &own, None).unwrap();
        assert_eq!((read(&own), read(&other)), (None, None));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Who may read a file is not changed by writing it anew.
    #[cfg(unix)]
    #[test]
    fn a_file_written_anew_is_as_private_as_it_was() {
        use std::os::unix::fs::PermissionsExt;
        let path = std::env::temp_dir().join(format!("sw-private-{}", std::process::id()));
        std::fs::write(&path, "old").unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
        write_whole(&path, b"new").unwrap();
        assert_eq!(std::fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o600);
        std::fs::remove_file(&path).unwrap();
    }

    /// A file of before the addons' part (`SWF4`) reads as one without it.
    #[test]
    fn a_save_without_zones_still_reads() {
        let (world, _) = played();
        let saved = WorldSave::of(&world, 7, false, None, &[]);
        let encoded = saved.encode();
        let mut body = encoded[WORLD_MAGIC.len() + 4..encoded.len() - 4].to_vec();
        let tag = body.windows(4).rposition(|w| w == WORLD_EXT_V5_MAGIC.to_le_bytes()).unwrap();
        body[tag..tag + 4].copy_from_slice(&WORLD_EXT_V4_MAGIC.to_le_bytes());
        // The addons' "none", before the rods' count.
        assert_eq!(body.remove(body.len() - 5), 0);
        assert_eq!(WorldSave::decode(&frame(&body)).unwrap(), (sceneless(&saved), 0));
    }

    #[test]
    fn both_untagged_world_tail_formats_remain_readable() {
        let empty = WorldSave {
            time_of_day: 0,
            time_stands: false,
            events: Vec::new(),
            config_menu: None,
            owned: Vec::new(),
            vehicles: Vec::new(),
            tiles: Vec::new(),
            tile_fuel: Vec::new(),
            tile_inventory: Vec::new(),
            rods: Vec::new(),
            day_length: None,
            addon_world: None,
            researched: Vec::new(),
            forest_fires: Vec::new(),
            scene: None,
            weather_clock: None,
            discovered: Vec::new(),
        };
        let encoded = empty.encode();
        let body_start = WORLD_MAGIC.len() + 4;
        let body_len = u32::from_le_bytes(encoded[WORLD_MAGIC.len()..body_start].try_into().unwrap()) as usize;
        let prefix = &encoded[body_start..body_start + 22]; // base through the empty tiles count

        // Codex's earlier tail: count then 16-byte tile/fuel records.
        let mut old_fuel = prefix.to_vec();
        old_fuel.extend(1u32.to_le_bytes());
        old_fuel.extend((-3i32).to_le_bytes());
        old_fuel.extend(8i32.to_le_bytes());
        old_fuel.extend(12.5f32.to_le_bytes());
        old_fuel.extend(4.25f32.to_le_bytes());
        let (read, bad) = WorldSave::decode(&frame(&old_fuel)).unwrap();
        assert_eq!(bad, 0);
        assert_eq!(read.tile_fuel, [((-3, 8), [12.5, 4.25])]);
        assert!(read.rods.is_empty());

        // Live's earlier tail: rods, then the optional config/game day lengths.
        let transform = std::array::from_fn(|i| i as f64 * 0.25);
        let mut old_live = prefix.to_vec();
        old_live.extend(1u32.to_le_bytes());
        for value in transform {
            old_live.extend(value.to_le_bytes());
        }
        old_live.extend(7i32.to_le_bytes());
        old_live.push(1);
        old_live.extend(30u32.to_le_bytes());
        old_live.extend(1u32.to_le_bytes());
        let (read, bad) = WorldSave::decode(&frame(&old_live)).unwrap();
        assert_eq!(bad, 0);
        assert!(read.tile_fuel.is_empty());
        assert_eq!(read.rods, [SavedRod { transform, segments: 7 }]);
        assert_eq!(read.day_length, Some((30, 1)));
        assert_eq!(body_len, 48, "the v5 tagged writer appends a 26-byte empty tail");

        // The anti-steal tail (deploy-next16, a3f0648): rods, the day
        // lengths, then the vehicles' records - here none for no vehicles.
        let mut live_records = prefix.to_vec();
        live_records.extend(0u32.to_le_bytes());
        live_records.push(1);
        live_records.extend(45u32.to_le_bytes());
        live_records.extend(2u32.to_le_bytes());
        live_records.extend(0u32.to_le_bytes());
        let (read, bad) = WorldSave::decode(&frame(&live_records)).unwrap();
        assert_eq!(bad, 0);
        assert!(read.rods.is_empty() && read.tile_fuel.is_empty());
        assert_eq!(read.day_length, Some((45, 2)));

        // Codex's SWF2: rows, day length, rods; no records.
        let mut swf2 = prefix.to_vec();
        swf2.extend(WORLD_EXT_V2_MAGIC.to_le_bytes());
        swf2.extend(1u32.to_le_bytes());
        for word in [5u32, 6, 7, 8] {
            swf2.extend(word.to_le_bytes());
        }
        swf2.extend(10.5f32.to_le_bytes());
        swf2.extend(2.5f32.to_le_bytes());
        swf2.extend(9u32.to_le_bytes());
        swf2.push(0);
        swf2.extend(1u32.to_le_bytes());
        for value in transform {
            swf2.extend(value.to_le_bytes());
        }
        swf2.extend(4i32.to_le_bytes());
        let (read, bad) = WorldSave::decode(&frame(&swf2)).unwrap();
        assert_eq!(bad, 0);
        assert_eq!(read.tile_inventory, [((5, 6), TileInventory { coal: 7, uranium: 8, diesel: 10.5, jet: 2.5, solid: 9 })]);
        assert_eq!(read.rods, [SavedRod { transform, segments: 4 }]);
        assert_eq!(read.day_length, None);
    }

    /// Everything at once - vehicles with and without records, tile
    /// states, warehouse rows, the day's length and rods - comes back as it
    /// was; so does the anti-steal agent's untagged form of the same save.
    #[test]
    fn a_world_with_every_section_round_trips() {
        let (mut world, _) = played();
        world.set_tile_inventory((3, 4), TileInventory { coal: 8, uranium: 9, diesel: 123.5, jet: 67.25, solid: 10 });
        let first = world.spawned()[0].id;
        let vehicle = world.record_mut(first).unwrap();
        (vehicle.record.editable, vehicle.record.mission, vehicle.record.tags_full) = (false, true, "tag=1".into());
        (vehicle.streamed.discard, vehicle.custom_tooltip) = (true, b"a boat".to_vec());
        vehicle.record.player_created = false;
        vehicle.record.bounds = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        let mut saved = WorldSave::of(&world, 777, false, None, &[]);
        saved.day_length = Some((60, 30));
        saved.rods = vec![SavedRod { transform: [0.5; 16], segments: 2 }];
        saved.vehicles[1].record = None;
        saved.vehicles[0].ammunition = Some(vec![Ammunition { body: 0, component: 2, ammo_type: 8, ammo_damage: -1, loaded: 3, stored: [0, 1, u32::MAX, 3, 4] }]);
        saved.vehicles[1].ammunition = None;
        saved.researched = vec!["large_rotor".into()];
        let object = Object::new(77, sw_proto::object::Body::Other(9), sw_proto::object::translation([1.0, 2.0, 3.0]));
        saved.scene = Some(Scene { vehicle_counter: 12, group_counter: 9, next_object_id: 80, objects: vec![object], names: vec![(77, "crate".into())], ghosts: vec![3], bare: true, unread: 0, ropes: Some(KeptRopes { records: vec![0; 12], open: vec![4] }) });
        saved.weather_clock = Some(6274);
        saved.discovered = vec![(-1, 2), (200, 3)];
        saved.vehicles[0].state = Some(KeptState { layout: 7, block: vec![3; 1000], lists: vec![vec![0; 6], Vec::new()] });
        let piece = streamer::Piece { centre: [1.0, 2.0, 3.0], rotation: [0.0, 0.0, 0.0, 1.0], velocity: [0.5, 0.0, 0.0], spin: [0.0, 0.25, 0.0] };
        saved.vehicles[0].bodies = Some(streamer::Saved { transform: Transform::default(), pieces: vec![piece; 2], parts: streamer::Parts { bodies: streamer::PartKind::ALL.map(|kind| (kind, 3, piece)).to_vec(), ropes: vec![(1, vec![([1.0, 2.0, 0.5], [0.0, -0.5, 0.0]); 5])] } });
        assert!(!saved.tiles.is_empty() && !saved.tile_inventory.is_empty());
        let encoded = saved.encode();
        let (read, bad) = WorldSave::decode(&encoded).unwrap();
        assert_eq!((&read, bad), (&saved, 0));
        let mut fresh = crate::world::tests::sample();
        read.restore(&mut fresh, None, None);
        let boat = fresh.record(first).unwrap();
        assert_eq!((boat.streamed.discard, &boat.custom_tooltip[..]), (true, &b"a boat"[..]));
        assert!(!fresh.record(first + 1).unwrap().streamed.discard);
        // Objects that have no written form, or do not read, are counted.
        let mut odd = saved.clone();
        let mut named = Object::new(78, sw_proto::object::Body::Other(9), sw_proto::object::translation([1.0, 2.0, 3.0]));
        named.parent_mission_path = vec![b'x'; 70_000];
        odd.scene.as_mut().unwrap().objects.push(named);
        assert_eq!((odd.encode_counted().1, saved.encode_counted().1), (1, 0));
        let mut bytes = Out::default();
        bytes.scene(&Scene { objects: Vec::new(), ..saved.scene.clone().unwrap() });
        let bytes = [&bytes.0[..12], &1u32.to_le_bytes(), &2u32.to_le_bytes(), &[7, 7], &bytes.0[16..]].concat();
        let scene = In(&bytes).scene().unwrap();
        assert_eq!((scene.objects.len(), scene.unread, scene.ghosts.len()), (0, 1, 1));
        let odd = WorldSave { scene: Some(scene), ..saved.clone() };
        assert!(odd.restore(&mut crate::world::tests::sample(), None, None).notes.iter().any(|n| n.starts_with("1 object(s)")));
        assert_eq!(read.vehicles[0].record.as_ref().map(|r| (r.editable, r.mission, r.tags_full.as_str())), Some((false, true, "tag=1")));
        assert_eq!(read.vehicles[1].record, None);

        // The flags of a record: a tile's own vehicle is no player's, nor
        // is a mission's of a file from before that was written.
        let flags = |record: &Record| {
            let mut out = Out::default();
            out.record(record);
            out.0
        };
        let bed = Record { on_map: false, player_created: false, editable: false, render: false, ..Record::default() };
        let mut bytes = flags(&bed);
        assert_eq!((bytes[0], In(&bytes).record()), (0x30, Ok(bed)));
        for (old, player) in [(0x03, true), (0x0B, false)] {
            bytes[0] = old;
            assert_eq!(In(&bytes).record().unwrap().player_created, player);
        }

        // Without a scene, as before there were any.
        let mut saved = sceneless(&saved);
        let encoded = saved.encode();
        assert_eq!(WorldSave::decode(&encoded).unwrap(), (saved.clone(), 0));

        // The same save as deploy-next16 writes it: after the tiles, the
        // rods, the day's length and the records, with no warehouse rows.
        let body = &encoded[WORLD_MAGIC.len() + 4..encoded.len() - 4];
        let tag = body.windows(4).rposition(|w| w == WORLD_EXT_V5_MAGIC.to_le_bytes()).unwrap();
        let mut live = body[..tag].to_vec();
        live.extend(1u32.to_le_bytes());
        for v in [0.5f64; 16] {
            live.extend(v.to_le_bytes());
        }
        live.extend(2i32.to_le_bytes());
        live.push(1);
        live.extend(60u32.to_le_bytes());
        live.extend(30u32.to_le_bytes());
        let records = live.len();
        live.extend((saved.vehicles.len() as u32).to_le_bytes());
        for v in &saved.vehicles {
            let mut one = Out::default();
            if let Some(record) = &v.record {
                one.record(record);
            }
            live.extend((one.0.len() as u32).to_le_bytes());
            live.extend(&one.0);
        }
        let (read, bad) = WorldSave::decode(&frame(&live)).unwrap();
        assert_eq!(bad, 0);
        saved.vehicles[0].ammunition = None;
        assert_eq!(read, WorldSave { tile_fuel: Vec::new(), tile_inventory: Vec::new(), researched: Vec::new(), ..saved.clone() });

        // And as SWF3 has it: without the ammunition and the researched
        // components.
        let rods = &body[body.len() - (4 + 16 * 8 + 4)..];
        let mut swf3 = body[..tag].to_vec();
        swf3.extend(WORLD_EXT_V3_MAGIC.to_le_bytes());
        swf3.extend(0u32.to_le_bytes());
        swf3.push(0);
        swf3.extend(&live[records..]);
        swf3.extend(rods);
        let (read, bad) = WorldSave::decode(&frame(&swf3)).unwrap();
        assert_eq!(bad, 0);
        assert_eq!(read, WorldSave { tile_fuel: Vec::new(), tile_inventory: Vec::new(), researched: Vec::new(), day_length: None, ..saved });
    }

    #[test]
    fn a_damaged_world_file_is_refused_and_a_bad_vehicle_left_out() {
        let (world, _) = played();
        let saved = WorldSave::of(&world, 1, false, None, &[]);
        let data = saved.encode();
        // Before tile warehouses and the live state sections were added, tile states were final.
        let body_start = WORLD_MAGIC.len() + 4;
        let body_len = u32::from_le_bytes(data[WORLD_MAGIC.len()..body_start].try_into().unwrap()) as usize;
        // Omit the tagged inventory/day/records/rods extension.
        let old_body_len = data[body_start..body_start + body_len].windows(4).rposition(|w| w == WORLD_EXT_V5_MAGIC.to_le_bytes()).unwrap();
        let old_body = &data[body_start..body_start + old_body_len];
        let mut old = WORLD_MAGIC.to_vec();
        old.extend((old_body_len as u32).to_le_bytes());
        old.extend(old_body);
        old.extend(crc32(old_body).to_le_bytes());
        let (old, bad) = WorldSave::decode(&old).unwrap();
        assert_eq!(bad, 0);
        assert!(old.tile_fuel.is_empty());
        assert_eq!(old.tiles, saved.tiles);

        assert!(WorldSave::decode(b"stormworks-rs world 2\n....").unwrap_err().contains("another version"));
        assert!(WorldSave::decode(&data[..data.len() - 1]).unwrap_err().contains("cut short"));
        assert!(WorldSave::decode(&data[..WORLD_MAGIC.len() + 2]).unwrap_err().contains("cut short"));
        let mut flipped = data.clone();
        flipped[WORLD_MAGIC.len() + 30] ^= 0x40;
        assert!(WorldSave::decode(&flipped).unwrap_err().contains("checksum"));

        // A vehicle that does not read is left out, the rest kept.
        let mut body = WorldSave {
            vehicles: Vec::new(),
            tiles: Vec::new(),
            tile_fuel: Vec::new(),
            tile_inventory: Vec::new(),
            rods: Vec::new(),
            day_length: None,
            ..saved.clone()
        }
        .encode();
        let len = u32::from_le_bytes(body[WORLD_MAGIC.len()..WORLD_MAGIC.len() + 4].try_into().unwrap()) as usize;
        // Without the vehicle count, tile-state count and tagged extension
        // (tag, rows' count, day length none, the counts of the records, the
        // ammunition and the researched components, addons none, the rods'
        // count): this older file ends at its vehicle list.
        let mut inner = body[WORLD_MAGIC.len() + 4..WORLD_MAGIC.len() + 4 + len - 34].to_vec();
        inner.extend(2u32.to_le_bytes());
        inner.extend(3u32.to_le_bytes());
        inner.extend([9, 9, 9]);
        let mut good = Out::default();
        good.vehicle(&saved.vehicles[1], &saved.vehicles[1].definition);
        inner.extend((good.0.len() as u32).to_le_bytes());
        inner.extend(&good.0);
        body = WORLD_MAGIC.to_vec();
        body.extend((inner.len() as u32).to_le_bytes());
        body.extend(&inner);
        body.extend(crc32(&inner).to_le_bytes());
        let (read, bad) = WorldSave::decode(&body).unwrap();
        assert_eq!((read.vehicles.len(), bad), (1, 1));
        assert_eq!(read.vehicles[0], SavedVehicle { record: None, ammunition: None, ..sceneless(&saved).vehicles[1].clone() }, "an older file keeps no records and no ammunition");
        assert!(read.tiles.is_empty(), "an older file has no tiles");
        assert!(read.tile_fuel.is_empty(), "an older file has no tile-fuel section");
        assert!(read.rods.is_empty(), "nor drill rods");
        assert_eq!(read.day_length, None, "nor the day's length");

        // One whose document no longer reads comes not back; the others do.
        let mut broken = saved.clone();
        broken.vehicles[0].definition = Arc::new(sw_proto::pack::pack(b"<vehicle>"));
        broken.vehicles.push(SavedVehicle { definition: Arc::new(vec![1, 2, 3]), ..saved.vehicles[1].clone() });
        let mut fresh = base();
        let done = broken.restore(&mut fresh, Some(&mut catalog()), None);
        assert_eq!(done.vehicles.len(), 1);
        assert_eq!(done.notes.len(), 2, "{:?}", done.notes);
        assert!(done.notes[0].contains("left out"), "{:?}", done.notes);

        // A file that does not read is put aside, not written over.
        let dir = std::env::temp_dir().join(format!("sw-world-bad-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("world.bin");
        std::fs::write(&path, &flipped).unwrap();
        assert!(load_world(&path).is_err());
        let aside = put_aside(&path).unwrap();
        assert!(!path.exists() && aside.exists());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn the_saver_writes_on_its_own_thread_one_at_a_time() {
        let (world, _) = played();
        let dir = std::env::temp_dir().join(format!("sw-world-saver-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut saver = Saver::new(dir.join("world.bin"));
        assert!(saver.wait().is_none());
        let own = saver.path().to_owned();
        let account = |name: &str| name.len() as u64;
        let addons = |name: &str| Beside {
            addons: Some(vec![(name.to_owned(), Default::default())]),
            players: Some(vec![(account(name), character(1, account(name), b"alice"))]),
            lock: None,
        };
        let kept = || {
            let name = decode_addons(&std::fs::read(own.with_file_name("addons.bin")).unwrap()).unwrap().0[0].0.clone();
            assert_eq!(load(&own.with_file_name("players.bin")).unwrap().0[0].0, account(&name), "the players' are of the same moment");
            name
        };
        assert!(saver.start(WorldSave::of(&world, 1, false, None, &[]), &own, addons("first")));
        // While one writing is not taken back, no other starts, and the
        // addons' part stays the written world's.
        assert!(!saver.start(WorldSave::of(&world, 3, false, None, &[]), &own, addons("left out")));
        let written = saver.wait().unwrap().unwrap();
        assert_eq!((written.vehicles, kept().as_str()), (2, "first"));
        assert!(saver.start(WorldSave::of(&world, 2, false, None, &[]), &own, addons("second")));
        while saver.finished().is_none() {
            std::thread::yield_now();
        }
        assert_eq!((load_world(saver.path()).unwrap().unwrap().0.time_of_day, kept().as_str()), (2, "second"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// How long a save of a heavy world takes: every vehicle real clients
    /// sent (`spawn-*.bin` under `SW_DUMP_DIR`, with `SW_GAME_ROM`) put
    /// into the world from a workbench, saved, read back and put into a
    /// fresh world. Prints counts and times only.
    #[test]
    fn a_heavy_world_is_saved_in_time() {
        let (Ok(rom), Ok(dump)) = (std::env::var("SW_GAME_ROM"), std::env::var("SW_DUMP_DIR")) else {
            eprintln!("SW_GAME_ROM and SW_DUMP_DIR are not both set: nothing checked");
            return;
        };
        let mut catalog = Catalog::new(Path::new(&rom).join("data/definitions"));
        let mut files = Vec::new();
        let mut folders = vec![std::path::PathBuf::from(dump)];
        while let Some(folder) = folders.pop() {
            for entry in std::fs::read_dir(&folder).into_iter().flatten().flatten() {
                let (path, name) = (entry.path(), entry.file_name().to_string_lossy().into_owned());
                if path.is_dir() {
                    folders.push(path);
                } else if name.starts_with("spawn-") && name.ends_with(".bin") {
                    files.push(path);
                }
            }
        }
        files.sort();
        let mut world = base();
        let mut components = 0;
        for (index, file) in files.iter().enumerate() {
            let sent = std::fs::read(file).unwrap();
            let Ok(read) = sw_core::binary::to_xml_as(&sent, &mut |n| catalog.get(n).ok().map(|d| sw_core::classes::Sort::of(&d))) else { continue };
            // Cut as a spawn cuts it: a group of vehicles.
            let Ok(definitions) = Definition::cut(&read.xml, Some(&mut catalog)) else { continue };
            components += definitions.iter().map(|d| d.components).sum::<usize>();
            let at = Transform { pos: [index as f64 * 50.0, 5.0, 0.0], ..Transform::default() };
            for id in world.spawn_group("sample", definitions, at) {
                world.set_workbench(id, FromWorkbench { home: at, stood: None, zone_id: None, area: Vec::new(), place: [0.0; 3], packed: Arc::new(sw_proto::pack::pack(&sent)) });
            }
        }
        let started = std::time::Instant::now();
        let saved = WorldSave::of(&world, 1000, false, None, &[]);
        let copied = started.elapsed();
        let dir = std::env::temp_dir().join(format!("sw-world-heavy-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("world.bin");
        let written = write_world(&path, &saved).unwrap();
        let started = std::time::Instant::now();
        let (read, bad) = load_world(&path).unwrap().unwrap();
        let loaded = started.elapsed();
        assert_eq!((bad, &read), (0, &saved));
        // Reading the largest documents again takes minutes in a test
        // build (as their spawn does): put back only the smaller ones,
        // unless asked for all (`SW_SAVE_RESTORE_ALL`).
        let all = std::env::var("SW_SAVE_RESTORE_ALL").is_ok();
        let small = WorldSave { vehicles: read.vehicles.iter().filter(|v| all || v.definition.len() < 100_000).cloned().collect(), ..read.clone() };
        let started = std::time::Instant::now();
        let mut fresh = base();
        let done = small.restore(&mut fresh, Some(&mut catalog), None);
        let restored = started.elapsed();
        assert_eq!(done.vehicles.len(), small.vehicles.len(), "{:?}", done.notes);
        // Each spawn's vehicles come back as one group.
        let groups = |w: &World| w.spawned().iter().map(|v| v.group_id).collect::<std::collections::BTreeSet<_>>().len();
        let saved_groups = small.vehicles.iter().map(|v| v.group).collect::<std::collections::BTreeSet<_>>().len();
        assert_eq!(groups(&fresh), saved_groups);
        eprintln!(
            "vehicle save: {} vehicle(s) of {} file(s), {components} component(s): copied on the tick thread in {:.2} ms; \
             encoded in {:.1} ms and written in {:.1} ms on the saving thread, {} byte(s); read back in {:.1} ms; {} of them put into a fresh world in {:.0} ms",
            saved.vehicles.len(),
            files.len(),
            copied.as_secs_f64() * 1000.0,
            written.encode_ms,
            written.write_ms,
            written.bytes,
            loaded.as_secs_f64() * 1000.0,
            small.vehicles.len(),
            restored.as_secs_f64() * 1000.0
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
