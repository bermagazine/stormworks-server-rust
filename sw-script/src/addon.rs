//! The scripts of addons: the `script.lua` of each playlist a server runs.
//!
//! What an addon sees and does is the original's, as
//! `reference/notes/addon_lua.md` has it:
//!
//! * a Lua 5.3 state of its own with the base functions `ipairs next pairs
//!   tonumber tostring type`, the libraries `math`, `table`, `string`, and
//!   the game's tables `server` (179 functions), `matrix`, `property`,
//!   `debug`, and the global `g_savedata`;
//! * callbacks the server calls by name - `onCreate`, `onTick`,
//!   `onPlayerJoin` ... - which do nothing when the script does not define
//!   them;
//! * an error in `onTick` stops `onTick` for good; an error in any other
//!   callback is reported and the addon goes on;
//! * `server.*` functions that are not fully modeled are there all the same.
//!   [`IMPLEMENTED`] marks functions whose success behavior is modeled;
//!   unmarked functions can still have partial branches and count as stubs.
//!
//! The server's side is a [`Host`]: what the functions ask of the game and
//! what they change in it. It is lent to the addon for each call, so a
//! function acts at once and what it returns is so.
//!
//! The sandbox has no direct files, processes, modules or compiled chunks.
//! The original's clock is available through server.getTimeMillisec.
//!
//! As in the original, a count hook checks elapsed time every 1000 Lua
//! instructions. After more than 1000 ms it writes a diagnostic and keeps
//! running; it does not interrupt the callback. Lua allocation and pattern
//! calls are not capped here.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::sync::{Arc, Mutex};

use mlua::{ChunkMode, Function, HookTriggers, Lua, LuaOptions, MultiValue, StdLib, Table, Value, VmState};

const HOOK_EVERY: u32 = 1_000;

/// A position and a rotation as the game's scripts have them: 16 numbers,
/// column after column, the place at 12, 13, 14 (keys 13, 14, 15 in Lua).
pub type Matrix = [f64; 16];

pub const IDENTITY: Matrix = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// The place a matrix puts things at.
pub fn position(m: &Matrix) -> [f64; 3] {
    [m[12], m[13], m[14]]
}

/// An identity matrix moved to `at`.
pub fn translation(at: [f64; 3]) -> Matrix {
    let mut m = IDENTITY;
    m[12..15].copy_from_slice(&at);
    m
}

/// A value handed to a callback.
#[derive(Debug, Clone, PartialEq)]
pub enum Arg {
    Int(i64),
    Num(f64),
    Text(String),
    /// A text of bytes as they are (`httpReply`'s request and reply).
    Bytes(Vec<u8>),
    Bool(bool),
    Matrix(Matrix),
}

/// A record of the peer ring (every open connection, loading or not), as
/// `server.getPlayers` lists it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Player {
    pub peer_id: u16,
    pub name: String,
    pub steam_id: u64,
    pub admin: bool,
    pub auth: bool,
    /// The object id of the player's character, once it has one.
    pub object_id: Option<u32>,
    /// Where the character is.
    pub position: Option<[f64; 3]>,
}

/// A value of `server.getGameSettings`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Setting {
    Bool(bool),
    Number(f64),
}

/// The values that `c_scene_vehicle_component_button::getAddonData`
/// (`sub_140271940`) puts into its table.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum VehicleButtonValue {
    On(bool),
    Value(f32),
    Values(f32, f32),
}

/// What `server.setVehicleSeat` puts into a seat (host vt+688
/// `sub_140606CC0`, 1.15.33): the four axes as given, the six buttons and
/// the trigger.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SeatControls {
    pub axes: [f32; 4],
    pub buttons: [bool; 6],
    pub trigger: bool,
}

/// A volcano as `server.getVolcanos` lists it (`sub_1405F9EF0`, 1.15.33).
#[derive(Debug, Clone, PartialEq)]
pub struct Volcano {
    /// The name of the tile it is on, the key of its entry.
    pub tile_name: String,
    pub at: [f64; 3],
    pub tile: (i32, i32),
}

/// What `server.spawnAddonComponent` and the location spawns ask the game
/// to make of one component (`sub_1404D7C80`).
#[derive(Debug, Clone, PartialEq)]
pub struct ComponentSpawn<'a> {
    /// The addon whose component it is (`a18`, told to
    /// `onSpawnAddonComponent`).
    pub addon: usize,
    pub component: &'a crate::playlist::Component,
    /// Where it goes (`record+152`): the script's matrix as it is for
    /// `spawnAddonComponent` (`a21` 0), the placement times the
    /// component's spawn transform for a location (`a21` 1), moved by
    /// [`crate::playlist::Component::placed`].
    pub at: Matrix,
    /// A vehicle's file: `<addon folder>/vehicle_<component id>.xml`
    /// (`sub_1404D61E0`), when the addon has a folder.
    pub vehicle_file: Option<std::path::PathBuf>,
    /// The vehicle a zone, fire or button is fixed to (`record+8`), 0 for
    /// none.
    pub parent_vehicle: u32,
}

/// What came of a component the game spawned: the record's `+340` object
/// id (`+356` the first vehicle's id for a vehicle), `+352` the group,
/// and the vehicles.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SpawnedComponent {
    pub id: u32,
    pub group_id: u32,
    pub vehicle_ids: Vec<u32>,
}

/// An object of the world as `getObjectPos` / `getObjectData` read it
/// (the object ring at `game+21224`, by id; `sub_1404463E0` for the
/// table).
#[derive(Debug, Clone, PartialEq)]
pub struct ObjectData {
    /// `obj+16`.
    pub transform: Matrix,
    /// `obj+8`.
    pub kind: u32,
    /// `+1012` health (100 when the type has none).
    pub hp: f32,
    /// `+1048` the ticks it stays incapacitated (36000 when new).
    pub incapacitated_ticks: u32,
    /// `+296` the character type (1 when new; 2 is not interactable).
    pub character_type: u32,
    /// `+941`.
    pub ai: bool,
    /// `+1224`.
    pub name: String,
    /// `+1408` (28 when new), `+1412` (1).
    pub creature_type: i32,
    pub scale: f32,
    /// Loaded and simulating (`obj+0 == 4`).
    pub simulating: bool,
}

/// How a vehicle setter or getter names its component: by the custom
/// name's bytes, or by its origin voxel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ComponentKey {
    Name(Vec<u8>),
    Voxel([i32; 3]),
}

/// What a vehicle setter asks of a component: the record queued at
/// `game+496` (36 bytes, its type at `+32`), applied after every addon's
/// `onTick` (`sub_1404A3910`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum VehicleSet {
    /// Type 0, `pressVehicleButton`: pressed for six ticks.
    Press,
    /// Type 1, `setVehicleKeypad`: value, value2.
    Keypad(f32, f32),
    /// Type 2, `setVehicleTank`: litres, fluid type.
    Tank(f32, u32),
    /// Type 3, `setVehicleBattery`: charge.
    Battery(f32),
    /// Type 4, `setVehicleHopper`: amount, resource type.
    Hopper(f32, u32),
    /// Type 5, `setVehicleWeapon`: ammunition.
    Weapon(f32),
}

/// The class lists of the vehicle object a getter searches
/// (`sub_1403DCFF0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ComponentList {
    /// `L+792`, class 1.
    Seat,
    /// `L+816`, class 8.
    Button,
    /// `L+840`, class 28.
    Sign,
    /// `L+864`, class 21.
    Dial,
    /// `L+888`, class 24.
    Tank,
    /// `L+912`, class 31 with `electric_type` 2.
    Battery,
    /// `L+936`, class 53.
    Hopper,
    /// `L+984`, class 44.
    Weapon,
    /// `L+1008`, the rope hooks.
    RopeHook,
}

/// What a getter's table holds beyond `name` and `pos` (each class's
/// vt+1176).
#[derive(Debug, Clone, PartialEq)]
pub enum ComponentValues {
    /// `sub_14025E1E0`: `seated_id` (`comp+5656`, 4294967295 for none),
    /// `seated_peer_id` (-1 for 0xFFFF).
    Seat { seated_id: u32, seated_peer_id: Option<u16> },
    /// A sign has the base table only (`sub_14023D850`).
    Sign,
    /// `sub_1402FFAC0`: value, value2.
    Dial(f32, f32),
    /// `sub_14030C9B0`: the total in litres, each of the 13 (gases times
    /// 60 more), the capacity, the `fluid_type` attribute.
    Tank { value: f32, values: [f32; 13], capacity: f32, fluid_type: u32 },
    /// `sub_1403151B0`.
    Battery(f32),
    /// `sub_14032EF10`: the counts and the capacity of its coal network,
    /// when it has one.
    Hopper(Option<([i32; 81], i32)>),
    /// `sub_140344CA0`: ammunition, capacity.
    Weapon(u32, u32),
    /// A button (`sub_140271940`): `on`, or `value`, or `value` and
    /// `value2` by its `button_type`.
    Button(VehicleButtonValue),
    /// What has the base table only (`sub_14023D850`): a rope hook.
    Plain,
}

/// What `server.getVehicleComponents` tells of a loaded vehicle (host
/// vt+232 `sub_1405AAE20`), in the order the original fills its table.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct VehicleComponents {
    /// The bodies' voxel octree counters summed (`body+936`).
    pub voxels: u32,
    /// The class lists of the vehicle object, each in its ring's order:
    /// `signs` (`L+840`), `buttons` (`L+816`), `seats` (`L+792`), `dials`
    /// (`L+864`), `tanks` (`L+888`), `batteries` (`L+912`), `hoppers`
    /// (`L+936`), `guns` (`L+984`), `rope_hooks` (`L+1008`).
    pub signs: Vec<ComponentData>,
    pub buttons: Vec<ComponentData>,
    pub seats: Vec<ComponentData>,
    pub dials: Vec<ComponentData>,
    pub tanks: Vec<ComponentData>,
    pub batteries: Vec<ComponentData>,
    pub hoppers: Vec<ComponentData>,
    pub guns: Vec<ComponentData>,
    pub rope_hooks: Vec<ComponentData>,
    /// For each seat that has someone in it (`seat+328` or `+336`), in the
    /// seats' order, its `seat+5656`; an entry of 4294967295 is left out
    /// of the table, its key skipped.
    pub characters: Vec<u32>,
    /// `L+664`, an f32.
    pub mass: f32,
}

/// A getter's table: the component's name, its origin voxel, its values.
#[derive(Debug, Clone, PartialEq)]
pub struct ComponentData {
    pub name: String,
    pub position: [i32; 3],
    pub values: ComponentValues,
}

/// The record flags of a vehicle a script sets, as event 150 names them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VehicleFlag {
    /// Kind 0, `V+214`.
    Editable,
    /// Kind 1: `setVehicleShowOnMap`, which sets `V+214` too.
    ShowOnMap,
    /// Kind 2, `V+215`.
    Invulnerable,
}

/// What `server.getVehicleData` tells of a vehicle record (`sub_1405AA6B0`).
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleData {
    /// `V+8`.
    pub group_id: u32,
    /// The container is loaded and simulating (as `getVehicleSimulating`).
    pub simulating: bool,
    /// `V+16`.
    pub transform: Matrix,
    /// `V+288`, the addon's tags as written.
    pub tags_full: String,
    /// `V+214`, `V+215`, `V+210`.
    pub editable: bool,
    pub invulnerable: bool,
    pub is_static: bool,
    /// `V+192` `map_name`; `None` when the record has none.
    pub name: Option<String>,
    /// The ring at `V+168`: each author's name and Steam id.
    pub authors: Vec<(String, u64)>,
}

/// A kind of fish as `server.getFishData` lists it (`sub_1405B6860`, the
/// species table at `xmmword_140AB1550`).
#[derive(Debug, Clone, PartialEq)]
pub struct FishKind {
    /// `+4`, the key of its entry.
    pub resource_type: u32,
    pub name: String,
    /// `+52`.
    pub price: f32,
    /// `+8`, the item a caught one is.
    pub equipment_type: u32,
    /// `+73`, given as the integer 0 or 1.
    pub net_catchable: u8,
}

/// A fish hotspot as `server.getFishHotspots` lists it (`sub_140499BC0`).
#[derive(Debug, Clone, PartialEq)]
pub struct FishHotspot {
    pub at: [f64; 3],
    /// The `+4` of the species at the hotspot's `+36`.
    pub resource_type: u32,
    /// `+28`.
    pub radius: f32,
}

/// The exact integer expression in the original's date getter. Its month
/// input is the game's zero-based field; preserve the original arithmetic
/// and epoch constant.
fn date_value((day, month, year): (i32, i32, i32)) -> i32 {
    let (year, month) = if month < 3 { (year.wrapping_sub(1), month.wrapping_add(12)) } else { (year, month) };
    let month_term = 153i32.wrapping_mul(month).wrapping_sub(457) / 5;
    365i32
        .wrapping_mul(year)
        .wrapping_add(year / 400)
        .wrapping_add(day)
        .wrapping_add(month_term)
        .wrapping_sub(year / 100)
        .wrapping_add(year / 4)
        .wrapping_sub(742_234)
}

/// What the game does for an addon's functions. Every method has the
/// answer of a game that has nothing of the kind, so a host gives only
/// what it has.
pub trait Host {
    /// The peer ring: every open connection, in the order it opened.
    fn players(&self) -> Vec<Player> {
        Vec::new()
    }
    /// The one of them with that id: addons ask for it thousands of times
    /// in a tick.
    fn player(&self, peer_id: u16) -> Option<Player> {
        self.players().into_iter().find(|p| p.peer_id == peer_id)
    }
    /// A chat line under `name`, to one peer or everybody.
    fn announce(&mut self, _name: &str, _message: &str, _peer: Option<u16>) {}
    /// A notification, to one peer or everybody.
    fn notify(&mut self, _peer: Option<u16>, _title: &str, _text: &str, _kind: i64) {}
    /// Puts a player somewhere else; whether there was that player.
    fn set_player_pos(&mut self, _peer: u16, _at: [f64; 3]) -> bool {
        false
    }
    /// The normalized direction a player's character looks, if it has one.
    fn player_look_direction(&self, _peer: u16) -> Option<[f32; 3]> {
        None
    }
    /// The vehicle whose seat this character occupies, if it has a live character and seat.
    fn character_vehicle(&self, _object_id: u32) -> Option<u32> {
        None
    }
    /// Broadcasts the original recover-character event, without changing the server's copy.
    fn revive_character(&mut self, _object_id: u32) {}
    /// Where a vehicle is, if there is one with that id.
    fn vehicle_transform(&self, _vehicle_id: u32) -> Option<Matrix> {
        None
    }
    /// Where a voxel of a vehicle is, on the body that has it
    /// (`sub_1405FE630`); the vehicle's own place where none has.
    fn vehicle_voxel(&self, vehicle_id: u32, _voxel: [i32; 3]) -> Option<Matrix> {
        self.vehicle_transform(vehicle_id)
    }
    /// Of a vehicle there is: whether it has its container (it is loaded
    /// or being loaded) and whether it is simulated (`sub_1405AA390`).
    /// `None` for one there is not. A host that does not stream its
    /// vehicles has every one it has loaded.
    fn vehicle_streamed(&self, vehicle_id: u32) -> Option<(bool, bool)> {
        self.vehicle_transform(vehicle_id).map(|_| (true, true))
    }
    /// Puts a vehicle somewhere else; whether there was that vehicle.
    fn set_vehicle_transform(&mut self, _vehicle_id: u32, _at: Matrix) -> bool {
        false
    }
    /// `server.setVehiclePos` and its kin (the host's vt+136 `sub_1405A8710`
    /// to set, vt+152 `sub_1405A7BB0` to move, which keeps the vehicle's
    /// rotation): where the vehicle was put, if there was that vehicle.
    /// `safe` keeps it 100 m away from the others. A host that has nothing
    /// more puts it at `at`.
    fn place_vehicle(&mut self, vehicle_id: u32, at: Matrix, _moving: bool, _safe: bool) -> Option<Matrix> {
        self.set_vehicle_transform(vehicle_id, at).then_some(at)
    }
    /// `server.setGroupPos` and `moveGroup` and their `Safe` ones (the
    /// host's vt+144 `sub_1405FD7C0` and vt+160 `sub_1405FC650` of
    /// v1.15.33): the group goes as one, its first vehicle to `at`; the
    /// matrix a `Safe` one gives back, if there is that group. A host that
    /// has nothing more puts each vehicle at `at`.
    fn place_group(&mut self, group_id: u32, at: Matrix, moving: bool, safe: bool) -> Option<Matrix> {
        self.group_vehicles(group_id).into_iter().filter_map(|id| self.place_vehicle(id, at, moving, safe)).last()
    }
    /// Stores and broadcasts the tooltip; the result says whether the vehicle exists.
    fn set_vehicle_tooltip(&mut self, _vehicle_id: u32, _text: &[u8]) -> bool {
        false
    }
    /// The vehicles of a group.
    fn group_vehicles(&self, _group_id: u32) -> Vec<u32> {
        Vec::new()
    }
    /// Spawns the vehicle file `name` (`data/vehicles/<name>.xml` of the
    /// game) for addon `addon`: the ids of the vehicles it is cut into and
    /// their group.
    fn spawn_vehicle(&mut self, _addon: usize, _name: &str, _at: Matrix) -> Option<(Vec<u32>, u32)> {
        None
    }
    /// `server.spawnAddonVehicle`: spawns the vehicle file of an addon's
    /// component at `at`: the vehicles' ids and their group.
    fn spawn_addon_vehicle(&mut self, _addon: usize, _component: &crate::playlist::Component, _file: &std::path::Path, _at: Matrix) -> Option<(Vec<u32>, u32)> {
        None
    }
    /// Takes a vehicle out; whether there was one.
    fn despawn_vehicle(&mut self, _vehicle_id: u32, _instant: bool) -> bool {
        false
    }
    /// Money and research points.
    fn currency(&self) -> (i64, i64) {
        (0, 0)
    }
    fn set_currency(&mut self, _money: i64, _research: Option<i64>) {}
    /// The time of day in ticks and the ticks of a day.
    fn time_of_day(&self) -> (u32, u32) {
        (0, 0)
    }
    /// The tile at a place.
    fn tile(&self, _at: [f64; 3]) -> Option<Tile> {
        None
    }
    /// The nearest tile of this exact filename in the original map grid.
    fn tile_transform(&self, _at: [f64; 3], _name: &str, _range: f32) -> Option<[f64; 3]> {
        None
    }
    /// The tile players start on and where on it.
    fn start_tile(&self) -> Option<(String, [f64; 3])> {
        None
    }
    /// What `server.getGameSettings` lists.
    fn settings(&self) -> Vec<(&'static str, Setting)> {
        Vec::new()
    }
    /// Whether the three DLCs are there: weapons, arid, space.
    fn dlc(&self) -> [bool; 3] {
        [false; 3]
    }
    /// The seasonal flags word from the game's global settings.
    fn seasonal_event(&self) -> u32 {
        0
    }
    /// The current date as (day, month, year), copied from the game's
    /// calendar fields. Day and month are zero-based.
    fn game_date(&self) -> (i32, i32, i32) {
        (0, 5, 2032)
    }
    /// The original's date serial from sub_1405B6070, derived from the same
    /// fields returned by getDate.
    fn game_date_value(&self) -> i32 {
        date_value(self.game_date())
    }
    /// server.getWeather order: fog, rain, snow, wind strength, warmth.
    /// A host without a weather model keeps the zero placeholder; active
    /// tornadoes are not represented by this base API yet.
    fn addon_weather(&self, _at: [f64; 3]) -> [f32; 5] {
        [0.0; 5]
    }
    /// A clock in milliseconds.
    fn millis(&self) -> i64 {
        0
    }
    /// The sea-floor height under a matrix position, when the world has
    /// the original island list.
    fn ocean_floor(&self, _at: [f64; 3]) -> Option<f32> {
        None
    }
    /// A new id for something shown on the map.
    fn new_map_id(&mut self) -> i64 {
        0
    }
    /// `server.spawnExplosion`: an explosion of `magnitude` at a place.
    fn spawn_explosion(&mut self, _at: [f64; 3], _magnitude: f32) {}
    /// `server.spawnFire` (`sub_1404AF510` -> the host's vt+400
    /// `sub_1405A4D60`): a fire object at a matrix, of the size and
    /// magnitude, lit, explosive, fixed to a vehicle, with its explosion's
    /// magnitude; an explosive one starts at 0 and goes off at a point
    /// drawn with `rand()` (`0.4 + 0.4 * rand / 32767`, else 0.5). Its id.
    #[allow(clippy::too_many_arguments)]
    fn spawn_fire(&mut self, _at: &Matrix, _size: f32, _magnitude: f32, _lit: bool, _explosive: bool, _parent: u32, _explosion: f32) -> Option<i64> {
        None
    }
    /// `server.setFireData` (vt+408 `sub_1405AC910`).
    fn set_fire_data(&mut self, _id: u32, _lit: bool, _explode: bool) {}
    /// `server.getFireData` (vt+416 `sub_1405ACB50`): whether it burns,
    /// `None` for no such object.
    fn fire_data(&self, _id: u32) -> Option<bool> {
        None
    }
    /// `server.spawnTsunami` / `server.spawnWhirlpool` (the host's vt+424
    /// `sub_1405A4F60` / vt+432 `sub_1405A5160`): whether one was started.
    fn spawn_special_wave(&mut self, _whirlpool: bool, _at: &Matrix, _magnitude: f32) -> bool {
        false
    }
    /// `server.cancelGerstner` (`sub_1404AEAF0`): request 59 from the
    /// host's own peer.
    fn cancel_special_wave(&mut self) {}
    /// `server.spawnTornado` (vt+456 `sub_1405A6690`): whether one was.
    fn spawn_tornado(&mut self, _at: &Matrix) -> bool {
        false
    }
    /// `server.spawnMeteor` / `server.spawnMeteorShower` (vt+440
    /// `sub_1405A5CD0` / vt+448 `sub_1405A6030`): whether it was.
    fn spawn_meteor(&mut self, _shower: bool, _at: &Matrix, _magnitude: f32, _tsunami: bool) -> bool {
        false
    }
    /// `server.addDamage`: damage (a repair when below 0) of a vehicle at
    /// a voxel; whether a loaded vehicle has a component there.
    fn add_damage(&mut self, _vehicle_id: u32, _amount: f32, _radius: f32, _voxel: [i32; 3]) -> bool {
        false
    }
    /// Queues an event of the map and popup API (`type_id`, its body as the
    /// original writes it) to one peer in the game or, with `None`, to
    /// every one (the ring at `game+1088`).
    fn tell_item(&mut self, _peer: Option<u16>, _type_id: u32, _body: Vec<u8>) {}
    /// The callbacks the function just run brought about that the original
    /// calls from inside it, in every addon, before it returns.
    fn take_called(&mut self) -> Vec<(&'static str, Vec<Arg>)> {
        Vec::new()
    }
    /// The zones of the world (the ring at `game+763032`), in their order.
    fn zones(&self) -> &[crate::playlist::Zone] {
        &[]
    }
    /// A zone fixed to a vehicle is looked at: it is where the vehicle is
    /// now (`sub_14052D830` of 1.15.33).
    fn look_at_zone(&mut self, _index: usize) {}
    /// `server.getVehicleData` (host vt+216 `sub_1405AA6B0`): the record,
    /// if there is one with that id.
    fn vehicle_data(&self, _vehicle_id: u32) -> Option<VehicleData> {
        None
    }
    /// `server.resetVehicleState` (host vt+176 `sub_1405A7030`): the
    /// vehicle loaded again as it was spawned; whether its record exists
    /// (vt+1168).
    fn reset_vehicle_state(&mut self, vehicle_id: u32) -> bool {
        self.vehicle_transform(vehicle_id).is_some()
    }
    /// `server.httpGet` (host vt+560 `sub_1405B0600`): a GET of
    /// `127.0.0.1:<port><request>` to wait its turn; its answer comes back
    /// later as every addon's `httpReply`.
    fn http_get(&mut self, _port: u32, _request: Vec<u8>) {}
    /// `server.getVehicleComponents` (host vt+232 `sub_1405AAE20`): a
    /// vehicle whose record has its vehicle object (loaded); `None` else.
    fn vehicle_components(&mut self, _vehicle_id: u32) -> Option<VehicleComponents> {
        None
    }
    /// `server.setVehicleEditable` and its kin: sets the flag, tells every
    /// peer (event 150), and says whether the vehicle exists.
    fn set_vehicle_flag(&mut self, vehicle_id: u32, _flag: VehicleFlag, _on: bool) -> bool {
        self.vehicle_transform(vehicle_id).is_some()
    }
    /// Each vehicle record's bounds (`V+232`) in the world, through its
    /// transform (`V+16`), as `isLocationClear` takes them.
    fn vehicle_boxes(&self) -> Vec<[f64; 6]> {
        Vec::new()
    }
    /// An object (a player's character or anything else in the world).
    fn object(&self, _object_id: u32) -> Option<ObjectData> {
        None
    }
    /// `server.despawnObject` (vt+32 `sub_1405A4740`): marks the object to
    /// go (at once, or when it is let go), unless it is a player's
    /// character; whether there is such an object (vt+1176).
    fn despawn_object(&mut self, _object_id: u32, _instant: bool) -> bool {
        false
    }
    /// `server.setObjectPos` (vt+1048 `sub_1405B29F0`): the object put at
    /// `at`, its rotation kept; whether there is one.
    fn set_object_pos(&mut self, _object_id: u32, _at: [f64; 3]) -> bool {
        false
    }
    /// A vehicle setter: by name the component is looked up now and
    /// nothing is queued when there is none; by voxel it is queued as it is.
    fn set_vehicle_component(&mut self, _vehicle_id: u32, _key: ComponentKey, _set: VehicleSet) {}
    /// A vehicle getter: the first component of the list with that custom
    /// name or origin voxel (on any body).
    fn vehicle_component(&mut self, _vehicle_id: u32, _list: ComponentList, _key: ComponentKey) -> Option<ComponentData> {
        None
    }
    /// `server.setVehicleTransponder`: whether the vehicle exists.
    fn set_vehicle_transponder(&mut self, vehicle_id: u32, _on: bool) -> bool {
        self.vehicle_transform(vehicle_id).is_some()
    }
    /// The 67 kinds of fish, in the species table's order.
    fn fish_kinds(&self) -> Vec<FishKind> {
        Vec::new()
    }
    /// The world's fish hotspots (the wildlife manager's ring at `+1808`).
    fn fish_hotspots(&self) -> Vec<FishHotspot> {
        Vec::new()
    }
    /// A random cell of the first map grid with no tile on it, between
    /// `min` and `max` metres of `from` (`sub_140483620`): its place, at a
    /// height of 0.
    fn random_free_cell(&mut self, _from: [f64; 3], _min: f32, _max: f32) -> Option<[f64; 3]> {
        None
    }
    /// Spawns one component of an addon's location (`sub_1404D7C80`) and
    /// tells the addons `onSpawnAddonComponent`; `None` for what this game
    /// cannot make.
    fn spawn_component(&mut self, _spawn: &ComponentSpawn) -> Option<SpawnedComponent> {
        None
    }
    /// Fixes the zone, fire or button a location just spawned of component
    /// `component_id` (a fire: the object `object_id`) to a vehicle
    /// (`sub_1405AEEB0`: `record+8`, a fire's `+1320`).
    fn fix_to_vehicle(&mut self, _component_id: u32, _kind: i32, _object_id: u32, _vehicle_id: u32) {}
    /// `server.command` (host vt+8 `sub_1405A3BD0`): the text cut at every
    /// space and handed to every addon's `onCustomCommand` as from peer
    /// -1, an admin and authorised (`sub_1404DAD50`).
    fn custom_command(&mut self, _text: &str) {}
    /// `server.killCharacter` (`sub_1404A9650`): event 100 to every peer in
    /// the game; for an object there is, the player whose character it is
    /// dies (host vt+528, `onPlayerDie`).
    fn kill_character(&mut self, _object_id: u32) {}
    /// `server.setWeather` (vt+1088 `sub_1401D7DC0`): the sliders' targets,
    /// then event 90 to the peers in the game.
    fn set_weather(&mut self, _fog: f32, _rain: f32, _wind: f32) {}
    /// `server.setCharacterData` (vt+88 `sub_1405A6960`): whether there was
    /// the object.
    fn set_character_data(&mut self, _object_id: u32, _hp: f32, _interactable: bool, _ai: bool) -> bool {
        false
    }
    /// `server.setCharacterItem` (vt+96 `sub_1405A6BA0`): the item put into
    /// the slot of the object; whether there was the object and the item
    /// was taken.
    fn set_character_item(&mut self, _object_id: u32, _slot: u32, _item: u32, _active: bool, _int_value: u32, _float_value: f32) -> bool {
        false
    }
    /// `server.getCharacterItem` (vt+104 `sub_1405A6D60`): the item type in
    /// a slot of an object there is (`obj + 28 * (slot + 21)`).
    fn character_item(&self, _object_id: u32, _slot: u32) -> Option<u32> {
        None
    }
    /// `server.getOilDeposits` (vt+680, `sub_140224550`): each deposit's key
    /// in the list, place, radius and oil.
    fn oil_deposits(&self) -> Vec<(usize, [f64; 3], f32, f32)> {
        Vec::new()
    }
    /// The admin functions of `server` (`sub_140173580` and its kin, on
    /// the peer ring of `game+640`).
    fn player_access(&mut self, _peer: u16, _change: Access) {}
    /// `server.save` (`sub_1404C1250`): `?save` or `?save name` as the
    /// host's own chat command.
    fn save(&mut self, _name: Option<&str>) {}
    /// `server.getTileInventory` (vt+664 `sub_1405B1020`): coal, uranium,
    /// diesel, jet fuel (each as kept, a tenth), solid propellant of the
    /// tile of that place.
    fn tile_inventory(&mut self, _at: [f64; 3]) -> TileInventory {
        TileInventory::default()
    }
    /// `server.setTileInventory` (vt+672 `sub_1405B1270`).
    fn set_tile_inventory(&mut self, _at: [f64; 3], _inventory: TileInventory) {}
    /// `server.cleanVehicles` (vt+256 `sub_1405ABBB0`).
    fn clean_vehicles(&mut self) {}
    /// `server.spawnObject` (vt+24 `sub_1405A4690` -> `sub_140452B50`): a
    /// new object of that type at the matrix; its id.
    fn spawn_object(&mut self, _at: Matrix, _kind: u32) -> Option<u32> {
        None
    }
    /// The host's `rand()` (MSVC's LCG), 0 to 32767.
    fn rand(&mut self) -> u32 {
        0
    }
    /// `server.spawnCharacter` (vt+40 `sub_1405A4820` -> `sub_140452D80`):
    /// a character (type 1) of that outfit at the matrix, an NPC's
    /// (`+296 = 1`); its id.
    fn spawn_character(&mut self, _at: Matrix, _outfit: u32) -> Option<u32> {
        None
    }
    /// `server.spawnAnimal` (vt+48 `sub_1405A4880` -> `sub_140452F20`): an
    /// animal (type 59) of that kind and scale; its id.
    fn spawn_animal(&mut self, _at: Matrix, _kind: u32, _scale: f32) -> Option<u32> {
        None
    }
    /// `server.spawnCreature` (vt+56 `sub_1405A4890` -> `sub_140453060`): a
    /// creature (type 72) of that kind and scale, only with the arid DLC;
    /// its id.
    fn spawn_creature(&mut self, _at: Matrix, _kind: u32, _scale: f32) -> Option<u32> {
        None
    }
    /// `server.setCreatureMoveTarget` (vt+112 `sub_1405A4BC0`): the place a
    /// creature's AI walks to, for an object there is.
    fn set_creature_move_target(&mut self, _object_id: u32, _at: [f64; 3]) {}
    /// `server.spawnEquipment` (vt+64 `sub_1405A48A0`): a fish item makes a
    /// fish (event 104) and gives 0; any other a dropped item (type 65)
    /// with the two values, its id. `None` without a game.
    fn spawn_equipment(&mut self, _at: Matrix, _item: i32, _int_value: i32, _float_value: f32) -> Option<u32> {
        None
    }
    /// `server.getVehiclesByName` (vt+224 `sub_1405AA570`): the ids of the
    /// records whose `V+192` name is exactly that, in the ring's order.
    fn vehicles_by_name(&self, _name: &[u8]) -> Vec<u32> {
        Vec::new()
    }
    /// `server.clearOilSpill` (vt+632 `sub_1405B1220`): the spill grids
    /// emptied, then every addon's `onClearOilSpill` (vt+616
    /// `sub_1405B5F10`).
    fn clear_oil_spill(&mut self) {}
    /// `server.getOilSpill`: the oil on the sea in the cell of a place.
    fn oil_spill(&self, _at: [f64; 3]) -> f32 {
        0.0
    }
    /// `server.setOilSpill`: that cell's oil.
    fn set_oil_spill(&mut self, _at: [f64; 3], _amount: f32) {}
    /// `server.getVolcanos`: the volcanoes that have their tile, in the
    /// game's order.
    fn volcanos(&self) -> Vec<Volcano> {
        Vec::new()
    }
    /// `server.spawnVolcano`: the nearest volcano erupts; whether it can.
    fn spawn_volcano(&mut self, _at: &Matrix) -> bool {
        false
    }
    /// `server.pathfind` and `server.pathfindOcean`: the way between two
    /// places (x, z) over the world's path nodes that have every tag of
    /// `required` and none of `avoided`.
    fn path(&mut self, _from: [f32; 2], _to: [f32; 2], _required: &[String], _avoided: &[String]) -> Vec<[f32; 2]> {
        Vec::new()
    }
    /// `server.setVehicleSeat`: the controls of a loaded vehicle's seat,
    /// at once.
    fn set_vehicle_seat(&mut self, _vehicle_id: u32, _seat: ComponentKey, _controls: SeatControls) {}
    /// `server.spawnVehicleRope`: a rope, hose or cable (`kind`) between
    /// the hooks at two voxels, each of the vehicle named with it.
    fn spawn_vehicle_rope(&mut self, _a: (u32, [i32; 3]), _b: (u32, [i32; 3]), _length: f32, _kind: u32) {}
    /// The AI fields of an object there is (`obj+944..+988`, as the
    /// constructor `sub_140443120` leaves them until a script sets them).
    fn ai(&self, _object_id: u32) -> Option<AiRecord> {
        None
    }
    /// A `setAI*` function on an object: whether there is the object.
    fn set_ai(&mut self, _object_id: u32, _set: AiSet) -> bool {
        false
    }
    /// `server.setAIVehicleTeam` (vt+80 `sub_1405A6820`): whether the
    /// vehicle's record exists.
    fn set_ai_vehicle_team(&mut self, _vehicle_id: u32, _team: u32) -> bool {
        false
    }
    /// `server.setGameSetting` (`sub_1404B8230`): the setting of that name
    /// (exact bytes) in the game's settings - `on` for a switch, `number`
    /// for `day_length` - then request 72 with every switch as the host's
    /// own (with 75 before it for `day_length`, 26 for
    /// `unlock_all_islands` switched on).
    fn set_game_setting(&mut self, _name: &[u8], _on: bool, _number: i32) {}
    /// `server.getVehicleFireCount` (vt+1064 `sub_1405B59A0`): the burning
    /// cells of every body of a loaded vehicle (`sub_1403A2150`).
    fn vehicle_fire_count(&self, _vehicle_id: u32) -> u32 {
        0
    }
    /// `server.setCharacterSeated` and its kin: a character there is, into
    /// the seat of that name or origin voxel of a loaded vehicle that is
    /// free or its own - request 12 `attach_character_to_seat` as the
    /// host's own.
    fn set_character_seated(&mut self, _object_id: u32, _vehicle_id: u32, _seat: ComponentKey) {}
    /// `server.setCharacterTooltip` / `setCreatureTooltip`
    /// (`sub_1404B0250`): `obj+1224` of an object there is, unless it is a
    /// player's character; whether it was set.
    fn set_object_name(&mut self, _object_id: u32, _name: &[u8]) -> bool {
        false
    }
}

/// An object's AI fields (`obj+944` target x, y, z as f64, `+968` target
/// vehicle, `+972` target character, `+976` team, `+980` the teams it
/// targets as bits, `+984` state).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AiRecord {
    pub target: [f64; 3],
    pub vehicle: u32,
    pub character: u32,
    pub team: u32,
    pub target_teams: u32,
    pub state: u32,
}

impl Default for AiRecord {
    /// `sub_140443120`: 0, `+968` and `+972` all ones.
    fn default() -> Self {
        AiRecord { target: [0.0; 3], vehicle: u32::MAX, character: u32::MAX, team: 0, target_teams: 0, state: 0 }
    }
}

/// What a `setAI*` function writes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AiSet {
    Target([f64; 3]),
    TargetVehicle(u32),
    TargetCharacter(u32),
    Team(u32),
    TargetTeam(u32, bool),
    State(u32),
}

impl AiRecord {
    pub fn apply(&mut self, set: AiSet) {
        match set {
            AiSet::Target(at) => self.target = at,
            // `sub_1404BE340`: `+972 = -1`, `+968 = vehicle`.
            AiSet::TargetVehicle(v) => {
                self.character = u32::MAX;
                self.vehicle = v;
            }
            AiSet::TargetCharacter(c) => {
                self.vehicle = u32::MAX;
                self.character = c;
            }
            AiSet::Team(t) => self.team = t,
            AiSet::TargetTeam(t, on) => {
                if on {
                    self.target_teams |= 1 << t;
                } else {
                    self.target_teams &= !(1 << t);
                }
            }
            AiSet::State(s) => self.state = s,
        }
    }
}

/// A tile's stores as `getTileInventory` / `setTileInventory` keep them
/// (the tile record's `+8`, `+52`, `+336`, `+340`, `+56`): the fuels are
/// kept as a tenth of what a script gives.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TileInventory {
    pub coal: u32,
    pub uranium: u32,
    pub diesel: f32,
    pub jet: f32,
    pub solid: u32,
}

/// What an admin function of `server` does to a peer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    Kick,
    Ban,
    AddAdmin,
    RemoveAdmin,
    AddAuth,
    RemoveAuth,
}

/// The amount `server.addDamage` passes on (`sub_1404B8C00`,
/// 0x1404B8DEC..0x1404B8E09): kept above -100 and below 100, where no
/// number fails the first test and is -100, then times 800.
pub fn add_damage_amount(amount: f32) -> f32 {
    let kept = if amount > -100.0 {
        if amount < 100.0 {
            amount
        } else {
            100.0
        }
    } else {
        -100.0
    };
    kept * 800.0
}

/// The functions of `server`, in the order the original registers them
/// (`sub_1404A3EC0`).
pub const SERVER: &[&str] = &[
    "announce", "command", "notify", "getPlaylistPath", "getAddonPath", "getPlayers", "spawnAddonVehicle", "spawnVehicleSavefile",
    "spawnVehicle", "despawnVehicle", "despawnVehicleGroup", "getVehiclePos", "getAstroPos", "setVehiclePos", "setGroupPos",
    "resetVehicleState", "setVehiclePosSafe", "setGroupPosSafe", "moveVehicle", "moveGroup", "moveVehicleSafe", "moveGroupSafe",
    "getVehicleData", "getVehiclesByName", "getVehicleComponents", "getVehicleGroup", "setVehicleEditable", "setVehicleInvulnerable",
    "setVehicleShowOnMap", "cleanVehicles", "isLocationClear", "getPlayerName", "getPlayerPos", "setPlayerPos", "getPlayerCharacterID",
    "getPlayerLookDirection", "spawnCharacter", "spawnAnimal", "spawnCreature", "spawnEquipment", "spawnObject", "despawnObject",
    "getObjectPos", "setObjectPos", "getObjectSimulating", "getObjectData", "getCharacterData", "killCharacter", "reviveCharacter",
    "setCharacterData", "setCharacterItem", "getCharacterItem", "setCharacterSeated", "setCreatureSeated", "setSeated",
    "getCharacterVehicle", "setCreatureMoveTarget", "setCharacterTooltip", "setCreatureTooltip", "banPlayer", "kickPlayer", "addAdmin",
    "removeAdmin", "addAuth", "removeAuth", "save", "getVideoTutorial", "getTutorial", "setTutorial", "getMapID", "removeMapID",
    "addMapObject", "removeMapObject", "addMapLine", "removeMapLine", "addMapLabel", "removeMapLabel", "getZones",
    "spawnMissionLocation", "spawnAddonLocation", "spawnThisPlaylistMissionLocation", "spawnThisAddonLocation",
    "spawnNamedAddonLocation", "spawnMissionComponent", "spawnAddonComponent", "getPlaylistCount", "getAddonCount", "getPlaylistData",
    "getAddonData", "getLocationData", "getLocationComponentData", "spawnFire", "setFireData", "getFireData", "getGameSettings",
    "setGameSetting", "httpGet", "isInTransformArea", "isInZone", "setPopup", "setPopupScreen", "removePopup", "addDamage",
    "setCurrency", "getCurrency", "getResearchPoints", "getOceanTransform", "getTileTransform", "getTile", "getStartIsland",
    "getStartTile", "getVehicleFireCount", "setVehicleTooltip", "getDateValue", "getDate", "getWeather", "setWeather", "getTime",
    "getVehicleSimulating", "getVehicleLocal", "setVehicleTransponder", "getTimeMillisec", "getPlaylistIndexByName",
    "getPlaylistIndexCurrent", "getAddonIndex", "getLocationIndex", "getTilePurchased", "getOceanFloor", "pathfindOcean", "pathfind",
    "spawnVehicleRope", "setVehicleSeat", "getVehicleSeat", "getVehicleSign", "pressVehicleButton", "getVehicleButton",
    "setVehicleKeypad", "getVehicleDial", "setVehicleTank", "getVehicleTank", "setVehicleBattery", "getVehicleBattery",
    "setVehicleHopper", "getVehicleHopper", "setVehicleWeapon", "getVehicleWeapon", "getVehicleRopeHook", "setAITarget", "setAIState",
    "getAITarget", "setAITargetVehicle", "setAITargetCharacter", "setAICharacterTeam", "setAICharacterTargetTeam", "setAIVehicleTeam",
    "clearRadiation", "dlcWeapons", "dlcArid", "dlcSpace", "getSeasonalEvent", "isDev", "spawnExplosion", "spawnTsunami",
    "spawnWhirlpool", "cancelGerstner", "spawnTornado", "spawnMeteor", "spawnMeteorShower", "spawnVolcano", "getVolcanos",
    "getTileInventory", "setTileInventory", "setAudioMood", "getOilDeposits", "getOilSpill", "setOilSpill", "clearOilSpill",
    "getFishData", "getFishHotspots",
];

/// The functions of `server` whose original success behavior is modeled
/// (as far as the server has what they act on). Unlisted functions can still
/// have partial branches; they remain counted as stubs until that behavior is modeled.
pub const IMPLEMENTED: &[&str] = &[
    "announce", "notify", "getPlayers", "spawnVehicle", "spawnVehicleSavefile", "despawnVehicle", "despawnVehicleGroup",
    "getVehiclePos", "setVehiclePos", "setGroupPos", "setVehiclePosSafe", "setGroupPosSafe", "moveVehicle", "moveGroup",
    "moveVehicleSafe", "moveGroupSafe", "getVehicleGroup", "getPlayerName", "getPlayerPos", "setPlayerPos",
    "getPlayerCharacterID", "getPlayerLookDirection", "reviveCharacter",
    "getObjectPos", "getVideoTutorial", "getTutorial", "setTutorial", "getMapID", "getPlaylistCount", "getAddonCount",
    "getPlaylistData", "getAddonData", "getAddonIndex", "getPlaylistIndexByName", "getPlaylistIndexCurrent", "getGameSettings",
    "isInTransformArea", "setCurrency", "getCurrency", "getResearchPoints", "getTile", "getTileTransform", "getStartIsland", "getStartTile", "getTime",
    "getTimeMillisec", "getTilePurchased", "getDateValue", "getDate", "dlcWeapons", "dlcArid", "dlcSpace", "getSeasonalEvent", "isDev", "spawnExplosion",
    "getAstroPos", "getLocationData", "getLocationComponentData", "getLocationIndex", "getZones", "isInZone",
    "addMapObject", "removeMapObject", "addMapLine", "removeMapLine", "addMapLabel", "removeMapLabel", "removeMapID",
    "setPopup", "setPopupScreen", "removePopup", "getVehicleSimulating", "getVehicleLocal", "spawnAddonVehicle",
    "getWeather", "spawnTsunami", "spawnWhirlpool", "cancelGerstner", "spawnTornado", "getFishData", "getFishHotspots",
    "setVehicleEditable", "setVehicleInvulnerable", "setVehicleShowOnMap", "setVehicleTransponder", "pressVehicleButton",
    "setVehicleKeypad", "setVehicleTank", "setVehicleBattery", "setVehicleHopper", "setVehicleWeapon", "getOceanTransform",
    "isLocationClear", "setObjectPos", "getObjectData", "getCharacterData",
    // 2026-11-22
    "command", "getPlaylistPath", "getAddonPath", "killCharacter", "setAudioMood", "clearRadiation", "setWeather",
    "setCharacterData", "setCharacterItem", "getCharacterItem", "spawnFire", "setFireData", "getOilDeposits", "banPlayer",
    "kickPlayer", "addAdmin", "removeAdmin", "addAuth", "removeAuth", "save", "cleanVehicles", "spawnEquipment",
    "setAITarget", "setAITargetVehicle", "setAITargetCharacter", "setAICharacterTeam", "setAICharacterTargetTeam",
    "setAIState", "getAITarget", "setCharacterTooltip", "setCreatureTooltip", "setCharacterSeated", "setSeated", "getVehicleFireCount", "getFireData",
    // 2026-11-22, a server's addons
    "getVehicleComponents", "httpGet", "getVehicleData", "getCharacterVehicle", "getVehicleSeat", "despawnObject",
    "getObjectSimulating", "resetVehicleState", "setGameSetting", "addDamage", "setVehicleTooltip",
    // 2026-11-22, objects that live
    "spawnObject", "spawnCharacter", "spawnAnimal", "spawnCreature", "setCreatureMoveTarget", "getOceanFloor",
    "getVehicleRopeHook", "setAIVehicleTeam",
    // 2026-12-28, from v1.15.33
    "getVehiclesByName", "setCreatureSeated", "spawnMissionLocation", "spawnAddonLocation", "spawnThisPlaylistMissionLocation",
    "spawnThisAddonLocation", "spawnNamedAddonLocation", "spawnMissionComponent", "spawnAddonComponent", "pathfindOcean", "pathfind",
    "spawnVehicleRope", "setVehicleSeat", "getVehicleSign", "getVehicleButton", "getVehicleDial", "getVehicleTank",
    "getVehicleBattery", "getVehicleHopper", "getVehicleWeapon", "spawnMeteor", "spawnMeteorShower", "spawnVolcano", "getVolcanos",
    "getTileInventory", "setTileInventory", "getOilSpill", "setOilSpill", "clearOilSpill",
];

/// A tile as `server.getTile` tells it: its file's name, the file's
/// `sea_floor_height` and `purchase_cost` (`sub_1404CF020`, 1.15.33), and
/// whether the players own it.
#[derive(Debug, Clone, PartialEq)]
pub struct Tile {
    pub name: String,
    pub sea_floor: f32,
    pub cost: i32,
    pub purchased: bool,
}

impl Default for Tile {
    fn default() -> Self {
        Self { name: String::new(), sea_floor: -6.0, cost: 0, purchased: false }
    }
}

/// An addon of the list, as `server.getAddonData` and the indices see it.
#[derive(Debug, Clone, PartialEq)]
pub struct AddonInfo {
    pub name: String,
    /// The playlist's folder, as given.
    pub path: String,
    /// The playlist's `file_store` (`server.getAddonData` tells whether it
    /// is 4, the game's own folders).
    pub file_store: i32,
    /// The locations of its `playlist.xml`, in their order.
    pub locations: Vec<crate::playlist::Location>,
    /// Its folder on disk, where its vehicles (`vehicle_<component id>.xml`)
    /// are.
    pub folder: Option<std::path::PathBuf>,
}

/// What a call of an addon came to, for the log.
#[derive(Debug, Clone, PartialEq)]
pub struct Note {
    pub addon: usize,
    pub name: String,
    /// The callback, or `script.lua` for the text itself.
    pub callback: String,
    pub text: String,
    /// The first error of this callback of this addon.
    pub first: bool,
    /// The addon is switched off from now on.
    pub switched_off: bool,
}

/// What an addon's errors put into the chat of every player in the game
/// ([`Addons::tick`]): the messages, each under the addon's path and
/// followed by the hint about `?reload_scripts`.
#[derive(Debug, Clone, PartialEq)]
pub struct Told {
    pub path: String,
    pub messages: Vec<String>,
}

/// How an addon stands (the original's `+120`).
#[derive(Debug, Clone, Copy, PartialEq)]
enum Standing {
    /// 0.
    Runs,
    /// 2: its `onTick` failed.
    TickFailed,
    /// 3: its text failed.
    TextFailed,
    /// 5: another callback failed.
    CallFailed,
}

/// Most messages an addon keeps (`sub_14016F570`, 1.15.33: the oldest of
/// more than 10 goes before one is added).
const MESSAGES: usize = 11;

/// Most lines one addon puts into the server's log between two takes
/// ([`Addons::take_log`], once a tick); the others are counted.
pub const LOG_LINES_PER_TICK: usize = 50;
/// Most bytes of one text in such a line.
pub const LOG_TEXT_BYTES: usize = 500;

/// What one addon said since the log was last taken: its `debug.log`
/// texts (the original hands them to a debugger, if one listens) and what
/// it told players with `server.announce` and `server.notify`.
#[derive(Debug, Default)]
struct LogBuffer {
    lines: Vec<String>,
    dropped: u32,
}

impl LogBuffer {
    fn push(&mut self, line: String) {
        if self.lines.len() < LOG_LINES_PER_TICK {
            self.lines.push(line);
        } else {
            self.dropped += 1;
        }
    }
}

fn log_line(log: &Mutex<LogBuffer>, line: String) {
    if let Ok(mut log) = log.lock() {
        log.push(line);
    }
}

/// A text for the log: at most [`LOG_TEXT_BYTES`] of it (cut where a
/// character ends), with how long it was when cut.
pub fn log_text(text: &str) -> String {
    if text.len() <= LOG_TEXT_BYTES {
        return text.to_owned();
    }
    let mut end = LOG_TEXT_BYTES;
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    format!("{}... ({} bytes)", &text[..end], text.len())
}

/// One addon's part of the log since it was last taken.
#[derive(Debug, Clone, PartialEq)]
pub struct AddonLog {
    pub addon: usize,
    pub name: String,
    pub lines: Vec<String>,
    /// Lines past [`LOG_LINES_PER_TICK`], left out.
    pub dropped: u32,
}

/// Start of the original's wall-clock measurement for the current call.
#[derive(Debug)]
struct CallbackClock {
    started: AtomicU32,
    #[cfg(test)]
    warnings: AtomicU32,
}

/// One addon: its state and how it fares.
pub struct Addon {
    pub info: AddonInfo,
    lua: Lua,
    clock: Arc<CallbackClock>,
    /// Where the function that does the work of `server.*` is put for
    /// the time of a call.
    slot: Table,
    standing: Standing,
    /// Its failure is told (`+124`).
    told: bool,
    /// The messages of its failures (`+16`).
    messages: std::collections::VecDeque<String>,
    /// Its place among [`Addons::infos`].
    place: usize,
    /// Why the addon is switched off, once it is.
    off: Option<String>,
    /// The callbacks that have failed, and how often.
    errors: BTreeMap<String, u64>,
    /// The functions of `server` that are not implemented here, by how
    /// often the addon called them.
    pub stubs: BTreeMap<&'static str, u64>,
    /// Calls made, of callbacks the script defines.
    pub calls: u64,
    /// Its text has been run.
    loaded: bool,
    /// Its `onCreate` has been called.
    created: bool,
    /// The first error of each callback that failed.
    first_errors: BTreeMap<String, String>,
    /// What it said for the server's log.
    log: Arc<Mutex<LogBuffer>>,
}

impl std::fmt::Debug for Addon {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Addon {{ {:?}, off: {:?} }}", self.info.name, self.off)
    }
}

/// What the functions of one call need besides the host.
struct Ctx<'a> {
    index: usize,
    infos: &'a [AddonInfo],
    tutorial: &'a mut bool,
    stubs: &'a mut BTreeMap<&'static str, u64>,
    /// The calling addon's lines for the server's log.
    log: Arc<Mutex<LogBuffer>>,
    /// Every addon, for the callbacks called from inside a function.
    callees: &'a [Callee],
    /// What those came to, until it is in the addons' books.
    nested: &'a mut Vec<Nested>,
}

/// How deep an addon's callbacks are called one from inside another: a
/// `?deep` of `onCustomCommand` that gives itself with `server.command` got
/// 198 deep on the original, whose Lua then refuses (its 200 C calls).
const DEEPEST: u32 = 198;
/// And how deep in all, so that addons that command each other in a ring do
/// not use up the stack. The original has no such limit of its own.
const DEEPEST_OF_ALL: u32 = 1000;
/// The stack a thread that runs addons needs for [`DEEPEST_OF_ALL`] (some
/// 4 KB for each in an optimised build).
pub const STACK: usize = 32 << 20;

/// What a call from inside a function of `server` needs of an addon.
#[derive(Debug)]
struct Callee {
    lua: Lua,
    slot: Table,
    clock: Arc<CallbackClock>,
    place: usize,
    off: bool,
    log: Arc<Mutex<LogBuffer>>,
    /// How many of its callbacks are being called from inside a function.
    deep: AtomicU32,
}

/// What such a call of an addon's callback came to.
struct Nested {
    addon: usize,
    callback: &'static str,
    error: Option<mlua::Error>,
    stubs: BTreeMap<&'static str, u64>,
}

/// The addons a server runs.
#[derive(Debug, Default)]
pub struct Addons {
    list: Vec<Addon>,
    /// Beside [`Addons::list`].
    callees: Vec<Callee>,
    infos: Vec<AddonInfo>,
    tutorial: bool,
    /// The `g_savedata` of each addon of a saved world, by its path,
    /// handed to it after its text ran (`sub_1404A57B0` reading).
    saved: Vec<(String, crate::savedata::Saved)>,
}

impl Addons {
    pub fn new() -> Addons {
        Addons::default()
    }

    /// Adds an addon. Its complete text is run when the addons are loaded.
    pub fn add(&mut self, name: &str, path: &str, source: &[u8]) -> usize {
        self.add_playlist(AddonInfo { name: name.to_owned(), path: path.to_owned(), file_store: 0, locations: Vec::new(), folder: None }, source)
    }

    /// Adds a playlist with what its `playlist.xml` holds; `source` is its
    /// `script.lua`, empty for one without (it is in the list all the same,
    /// as the original's addon ring has every playlist of the world).
    pub fn add_playlist(&mut self, info: AddonInfo, source: &[u8]) -> usize {
        let index = self.list.len();
        self.infos.push(info.clone());
        let addon = Addon { place: index, ..Addon::new(info, source) };
        self.callees.push(Callee {
            lua: addon.lua.clone(),
            slot: addon.slot.clone(),
            clock: addon.clock.clone(),
            place: index,
            off: addon.off.is_some(),
            log: addon.log.clone(),
            deep: AtomicU32::new(0),
        });
        self.list.push(addon);
        index
    }

    /// The addons of a new world: those of the game's own folder are
    /// numbered in the order the folder lists them, by paths within it
    /// (`sub_140531C10`, `sub_140532060`, 1.15.33), the others after them;
    /// a loaded world's (and those read again by `?reload_scripts`) are in
    /// the configuration's order by its paths (`sub_140531DF0`). The scripts
    /// are run in the configuration's order either way (`sub_140544500`).
    /// UNVERIFIED: where the original would not find an addon of another
    /// folder in a new world, it is found here.
    pub fn number_as_new(&mut self) {
        let within = |path: &str| path.replace('\\', "/").strip_prefix("rom/").filter(|p| p.starts_with("data/missions/")).map(str::to_owned);
        let mut order: Vec<(usize, Option<String>)> = self.infos.iter().enumerate().map(|(k, info)| (k, within(&info.path))).collect();
        order.sort_by_key(|(_, path)| (path.is_none(), path.as_ref().map(|p| p.to_uppercase())));
        let mut infos = Vec::with_capacity(order.len());
        for (place, (k, path)) in order.into_iter().enumerate() {
            let addon = &mut self.list[k];
            if let Some(path) = path {
                (addon.info.path, addon.info.file_store) = (path, 1);
            }
            addon.place = place;
            self.callees[k].place = place;
            infos.push(addon.info.clone());
        }
        self.infos = infos;
    }

    pub fn list(&self) -> &[Addon] {
        &self.list
    }

    pub fn len(&self) -> usize {
        self.list.len()
    }

    pub fn is_empty(&self) -> bool {
        self.list.is_empty()
    }

    /// Runs the text of every addon not yet run, then the `onCreate` of each.
    pub fn load(&mut self, host: &mut dyn Host, is_world_create: bool) -> Vec<Note> {
        let mut notes = self.run_texts(host);
        notes.extend(self.create(host, is_world_create));
        notes
    }

    /// Runs the text of every addon not yet run (`sub_14052ECA0`, 1.15.33).
    pub fn run_texts(&mut self, host: &mut dyn Host) -> Vec<Note> {
        let mut notes = Vec::new();
        for index in (0..self.list.len()).filter(|&k| !self.list[k].loaded).collect::<Vec<_>>() {
            let saved = std::mem::take(&mut self.saved);
            notes.extend(self.lend(index, host, |addon, host, ctx| {
                addon.loaded = true;
                let note = addon.run_text(host, ctx);
                // What the text put into `g_savedata` is replaced by what
                // was saved (`sub_1404A57B0`, after the text).
                if let Some((_, saved)) = saved.iter().find(|(path, _)| same_folder(path, &addon.info.path)) {
                    if let Ok(table) = crate::savedata::read(&addon.lua, saved) {
                        let _ = addon.lua.globals().set("g_savedata", table);
                    }
                }
                note
            }));
            self.callees[index].off = self.list[index].off.is_some();
            self.saved = saved;
        }
        notes
    }

    /// The `onCreate` of every addon whose text has been run since
    /// (`sub_14052ED40`, 1.15.33).
    pub fn create(&mut self, host: &mut dyn Host, is_world_create: bool) -> Vec<Note> {
        let mut notes = Vec::new();
        for index in (0..self.list.len()).filter(|&k| self.list[k].loaded && !self.list[k].created).collect::<Vec<_>>() {
            notes.extend(self.lend(index, host, |addon, host, ctx| {
                addon.created = true;
                addon.call(host, ctx, "onCreate", &[Arg::Bool(is_world_create)])
            }));
        }
        notes
    }

    /// Lends the host to one addon for one call.
    fn lend(&mut self, index: usize, host: &mut dyn Host, call: impl FnOnce(&mut Addon, &mut dyn Host, &mut Ctx) -> Option<Note>) -> Vec<Note> {
        let addon = &mut self.list[index];
        let mut stubs = std::mem::take(&mut addon.stubs);
        let mut nested = Vec::new();
        let mut ctx = Ctx {
            index: addon.place,
            infos: &self.infos,
            tutorial: &mut self.tutorial,
            stubs: &mut stubs,
            log: addon.log.clone(),
            callees: &self.callees,
            nested: &mut nested,
        };
        let note = call(addon, host, &mut ctx);
        addon.stubs = stubs;
        let mut notes: Vec<Note> = note.map(|note| Note { addon: index, ..note }).into_iter().collect();
        for call in nested {
            let addon = &mut self.list[call.addon];
            addon.calls += 1;
            for (name, count) in call.stubs {
                *addon.stubs.entry(name).or_default() += count;
            }
            if let Some(e) = call.error {
                // The call this one was made from ended after it: a failure
                // of its own stands.
                let after = addon.standing;
                let note = addon.call_failed(call.callback, &e);
                if after != Standing::Runs {
                    addon.standing = after;
                }
                notes.push(Note { addon: call.addon, ..note });
            }
        }
        notes
    }

    /// The saved `g_savedata` of a world being loaded, by addon path, for
    /// [`Addons::load`].
    pub fn set_saved(&mut self, saved: Vec<(String, crate::savedata::Saved)>) {
        self.saved = saved;
    }

    /// Every addon's `g_savedata` as the save keeps it (`sub_1404A5FF0`,
    /// for every addon with a Lua state, `sub_1404A57B0`), by its path; an
    /// addon whose text was never run, or whose `g_savedata` is no table,
    /// has none.
    pub fn savedata(&self) -> Vec<(String, crate::savedata::Saved)> {
        self.list
            .iter()
            .filter(|a| a.loaded)
            .filter_map(|a| match a.lua.globals().get::<Value>("g_savedata") {
                Ok(Value::Table(t)) => crate::savedata::write(&a.lua, &t).ok().map(|s| (a.info.path.clone(), s)),
                _ => None,
            })
            .collect()
    }

    /// What each addon said for the server's log since the last take: its
    /// `debug.log` texts, its announcements and notifications. Only those
    /// that said something.
    pub fn take_log(&mut self) -> Vec<AddonLog> {
        let mut out = Vec::new();
        for (addon, a) in self.list.iter().enumerate() {
            let Ok(mut log) = a.log.lock() else { continue };
            if log.lines.is_empty() && log.dropped == 0 {
                continue;
            }
            let taken = std::mem::take(&mut *log);
            out.push(AddonLog { addon, name: a.info.name.clone(), lines: taken.lines, dropped: taken.dropped });
        }
        out
    }

    /// Whether an addon that runs has `callback` (a function of that
    /// name): [`Addons::fire`] of it would call something.
    pub fn handles(&self, callback: &str) -> bool {
        self.list.iter().any(|a| a.off.is_none() && matches!(a.lua.globals().get::<Value>(callback), Ok(Value::Function(_))))
    }

    /// Calls `callback` of every addon that runs, with `args`; `onTick` only
    /// of those that stand as [`Addons::tick`] wants it.
    pub fn fire(&mut self, host: &mut dyn Host, callback: &str, args: &[Arg]) -> Vec<Note> {
        let mut notes = Vec::new();
        for index in 0..self.list.len() {
            let addon = &self.list[index];
            if addon.off.is_some() || (callback == "onTick" && addon.standing != Standing::Runs) {
                continue;
            }
            notes.extend(self.lend(index, host, |addon, host, ctx| addon.call(host, ctx, callback, args)));
        }
        notes
    }

    /// `onTick` of every addon, with the `rate` of the world's clock, and
    /// what its failures come to
    /// (`sub_1404FAE30`, 1.15.33). `onTick` is called while nothing has
    /// failed; then, once per failure, every peer is told the messages kept
    /// and the failure of a callback other than `onTick` is forgiven. The
    /// first of the peers is the server's own, which reads nothing: the
    /// forgiving happens at it, so players are only told of a failed text or
    /// `onTick`, and with a player in the game the failure stays marked as
    /// told: the next one is not forgiven and ends the addon's `onTick`
    /// (until `?reload_scripts`). Both seen on the original.
    pub fn tick(&mut self, host: &mut dyn Host, players: usize, rate: i64) -> (Vec<Note>, Vec<Told>) {
        let mut notes = Vec::new();
        let mut told = Vec::new();
        for index in 0..self.list.len() {
            if self.list[index].standing == Standing::Runs {
                notes.extend(self.lend(index, host, |addon, host, ctx| addon.call(host, ctx, "onTick", &[Arg::Int(rate)])));
            }
            let addon = &mut self.list[index];
            if addon.told || addon.standing == Standing::Runs {
                continue;
            }
            addon.told = players > 0 || addon.standing != Standing::CallFailed;
            if addon.standing == Standing::CallFailed {
                addon.messages.clear();
                addon.standing = Standing::Runs;
            } else if players > 0 {
                told.push(Told { path: addon.info.path.clone(), messages: addon.messages.iter().cloned().collect() });
            }
        }
        (notes, told)
    }
}

/// Whether two paths of a playlist mean the same folder: the game's own has
/// `rom/` in front in the configuration and not in a new world, and a save
/// may have the path as the configuration writes it, with `\`.
fn same_folder(a: &str, b: &str) -> bool {
    let plain = |path: &str| {
        let path = path.replace('\\', "/");
        path.strip_prefix("rom/").unwrap_or(&path).to_owned()
    };
    plain(a) == plain(b)
}

impl Addon {
    fn new(info: AddonInfo, source: &[u8]) -> Addon {
        let clock = Arc::new(CallbackClock {
            started: AtomicU32::new(crate::monotonic_millis()),
            #[cfg(test)]
            warnings: AtomicU32::new(0),
        });
        let log = Arc::new(Mutex::new(LogBuffer::default()));
        let made = sandbox(&clock, &info.path, &log).and_then(|(lua, slot)| {
            // Text only: a compiled chunk can be made to do anything.
            let text = lua.load(source).set_name("=script").set_mode(ChunkMode::Text).into_function()?;
            lua.set_named_registry_value("script", text)?;
            Ok((lua, slot))
        });
        let (lua, slot, off) = match made {
            Ok((lua, slot)) => (lua, slot, None),
            Err(e) => {
                let lua = Lua::new();
                let slot = lua.create_table().expect("a table in an empty state");
                (lua, slot, Some(crate::reason(&e)))
            }
        };
        let errors = off.iter().map(|_| ("script.lua".to_owned(), 1)).collect();
        let (standing, messages) = if off.is_some() { (Standing::TextFailed, off.iter().cloned().collect()) } else { (Standing::Runs, std::collections::VecDeque::new()) };
        Addon { info, lua, clock, slot, standing, told: false, messages, place: 0, off, errors, stubs: BTreeMap::new(), calls: 0, loaded: false, created: false, first_errors: BTreeMap::new(), log }
    }

    /// Its place in the ring, the index scripts are told.
    pub fn place(&self) -> usize {
        self.place
    }

    /// Why the addon does not run, if it does not.
    pub fn off(&self) -> Option<&str> {
        self.off.as_deref()
    }

    /// Whether its `onTick` was stopped by an error.
    pub fn tick_stopped(&self) -> bool {
        matches!(self.standing, Standing::TickFailed | Standing::TextFailed) || (self.told && self.standing != Standing::Runs)
    }

    /// Marks a failure and keeps its message, as the original words it.
    fn failed(&mut self, standing: Standing, error: &mlua::Error) {
        self.standing = standing;
        if self.messages.len() >= MESSAGES {
            self.messages.pop_front();
        }
        self.messages.push_back(message(error));
    }

    /// The callbacks that failed, with how often.
    pub fn errors(&self) -> &BTreeMap<String, u64> {
        &self.errors
    }

    /// The first error of each callback that failed.
    pub fn first_errors(&self) -> &BTreeMap<String, String> {
        &self.first_errors
    }

    /// A global of the script, for tests and the log.
    pub fn global(&self, name: &str) -> Option<Value> {
        self.lua.globals().get::<Value>(name).ok()
    }

    /// A global of the script that is a number, for tests and the log.
    pub fn global_number(&self, name: &str) -> Option<f64> {
        match self.global(name)? {
            Value::Integer(n) => Some(n as f64),
            Value::Number(n) => Some(n),
            _ => None,
        }
    }

    /// Runs the script's text: what defines its callbacks.
    fn run_text(&mut self, host: &mut dyn Host, ctx: &mut Ctx) -> Option<Note> {
        if let Some(why) = &self.off {
            let text = format!("script.lua does not load: {why}");
            return Some(self.note("script.lua", text, true, true));
        }
        let Ok(text) = self.lua.named_registry_value::<Function>("script") else { return None };
        self.clock.started.store(crate::monotonic_millis(), Relaxed);
        let called = with_host(&self.lua, &self.slot, host, ctx, || text.call::<()>(()));
        let _ = self.lua.set_named_registry_value("script", Value::Nil);
        match called {
            Ok(()) => None,
            Err(e) => {
                // Nothing of a script whose text failed is called: what it
                // defined before the failure may not be what it needs.
                let why = crate::reason(&e);
                self.failed(Standing::TextFailed, &e);
                self.off = Some(why.clone());
                *self.errors.entry("script.lua".to_owned()).or_default() += 1;
                self.first_errors.insert("script.lua".to_owned(), why.clone());
                Some(self.note("script.lua", format!("script.lua failed and the addon is not run: {why}"), true, true))
            }
        }
    }

    /// Calls one callback, if the script defines it.
    fn call(&mut self, host: &mut dyn Host, ctx: &mut Ctx, callback: &str, args: &[Arg]) -> Option<Note> {
        let function = match self.lua.globals().get::<Value>(callback) {
            Ok(Value::Function(f)) => f,
            _ => return None,
        };
        self.calls += 1;
        self.clock.started.store(crate::monotonic_millis(), Relaxed);
        let called = arguments(&self.lua, args).and_then(|values| with_host(&self.lua, &self.slot, host, ctx, || function.call::<()>(values)));
        called.err().map(|e| self.call_failed(callback, &e))
    }

    /// Marks a failed callback and words it for the log.
    fn call_failed(&mut self, callback: &str, e: &mlua::Error) -> Note {
        let why = crate::reason(e);
        let count = self.errors.entry(callback.to_owned()).or_default();
        *count += 1;
        let first = *count == 1;
        if first {
            self.first_errors.insert(callback.to_owned(), why.clone());
        }
        self.failed(if callback == "onTick" { Standing::TickFailed } else { Standing::CallFailed }, e);
        let mut text = format!("{callback} failed: {why}");
        if callback == "onTick" {
            text += "; its onTick is not called again";
        }
        self.note(callback, text, first, false)
    }

    fn note(&self, callback: &str, text: String, first: bool, switched_off: bool) -> Note {
        Note { addon: 0, name: self.info.name.clone(), callback: callback.to_owned(), text, first, switched_off }
    }
}

/// An error as the original keeps it for the chat (`sub_14016F570`,
/// 1.15.33): from the last colon but one on. A function of `server` puts
/// the line in front of its text itself (`sub_14016E960`), and Lua once
/// more, which leaves a space there.
fn message(error: &mlua::Error) -> String {
    let space = if matches!(error, mlua::Error::CallbackError { .. }) { " " } else { "" };
    format!("{space}{}", crate::reason(error))
}

/// A callback's arguments as the script gets them.
fn arguments(lua: &Lua, args: &[Arg]) -> mlua::Result<MultiValue> {
    args.iter()
        .map(|a| {
            Ok(match a {
                Arg::Int(n) => Value::Integer(*n),
                Arg::Num(n) => Value::Number(*n),
                Arg::Text(t) => Value::String(lua.create_string(t)?),
                Arg::Bytes(t) => Value::String(lua.create_string(t)?),
                Arg::Bool(b) => Value::Boolean(*b),
                Arg::Matrix(m) => matrix_value(lua, m)?,
            })
        })
        .collect()
}

/// Calls, in every addon in order, the callbacks a function of `server`
/// brought about, from inside it (`sub_14052FF40` of `despawnVehicle`,
/// `sub_14052F1D0` of `command` and their kin, 1.15.33); the calling addon's
/// own too. One that fails ends itself only.
fn call_at_once(host: &mut dyn Host, ctx: &mut Ctx) {
    for (callback, args) in host.take_called() {
        for (addon, callee) in ctx.callees.iter().enumerate().filter(|(_, callee)| !callee.off) {
            let Ok(Value::Function(function)) = callee.lua.globals().get::<Value>(callback) else { continue };
            callee.clock.started.store(crate::monotonic_millis(), Relaxed);
            let mut stubs = BTreeMap::new();
            let all: u32 = ctx.callees.iter().map(|c| c.deep.load(Relaxed)).sum();
            let called = if callee.deep.load(Relaxed) >= DEEPEST || all >= DEEPEST_OF_ALL {
                Err(mlua::Error::runtime("C stack overflow"))
            } else {
                let mut inner = Ctx {
                    index: callee.place,
                    infos: ctx.infos,
                    tutorial: ctx.tutorial,
                    stubs: &mut stubs,
                    log: callee.log.clone(),
                    callees: ctx.callees,
                    nested: ctx.nested,
                };
                callee.deep.fetch_add(1, Relaxed);
                let called = arguments(&callee.lua, &args).and_then(|values| with_host(&callee.lua, &callee.slot, host, &mut inner, || function.call::<()>(values)));
                callee.deep.fetch_sub(1, Relaxed);
                called
            };
            ctx.nested.push(Nested { addon, callback, error: called.err(), stubs });
        }
    }
}

/// Runs `call` with the host lent to the functions of `server`: they find
/// it in `slot` for that time only.
fn with_host<R>(lua: &Lua, slot: &Table, host: &mut dyn Host, ctx: &mut Ctx, call: impl FnOnce() -> mlua::Result<R>) -> mlua::Result<R> {
    // Which of the functions are not in `IMPLEMENTED`, by place, and none.
    static STUBS: std::sync::LazyLock<Vec<bool>> =
        std::sync::LazyLock::new(|| SERVER.iter().map(|name| !IMPLEMENTED.contains(name)).chain([true]).collect());
    let stub = &STUBS[..];
    lua.scope(|scope| {
        let work = scope.create_function_mut(|lua, mut args: MultiValue| {
            let id = match args.pop_front() {
                Some(Value::Integer(id)) => id as usize,
                _ => return Ok(MultiValue::new()),
            };
            let name = SERVER.get(id.wrapping_sub(1)).copied().unwrap_or("");
            if stub[id.wrapping_sub(1).min(SERVER.len())] {
                *ctx.stubs.entry(name).or_default() += 1;
            }
            let result = server(lua, host, ctx, name, args.into_vec());
            call_at_once(host, ctx);
            result
        })?;
        // From inside a function of this addon's there is one already.
        let outer = slot.raw_get::<Value>(1)?;
        slot.raw_set(1, work)?;
        let result = call();
        slot.raw_set(1, outer)?;
        result
    })
}

/// A state with what an addon may see, and the slot of its `server`.
fn sandbox(clock: &Arc<CallbackClock>, source_path: &str, log: &Arc<Mutex<LogBuffer>>) -> mlua::Result<(Lua, Table)> {
    let lua = Lua::new_with(StdLib::MATH | StdLib::STRING | StdLib::TABLE, LuaOptions::new())?;
    // `server`: one small function for each name, which passes the call
    // on to whatever is in the slot. Made before the base library is taken
    // away; the slot is in no place a script can reach.
    let slot = lua.create_table()?;
    let names = lua.create_sequence_from(SERVER.iter().copied())?;
    let server: Table = lua
        .load("local slot, names = ...\nlocal t = {}\nfor i = 1, #names do t[names[i]] = function(...) return slot[1](i, ...) end end\nreturn t")
        .set_name("=server")
        .set_mode(ChunkMode::Text)
        .call((slot.clone(), names))?;
    let globals = lua.globals();
    crate::only(&globals, &crate::GLOBALS)?;
    crate::only(&globals.get::<Table>("math")?, &crate::MATH)?;
    crate::only(&globals.get::<Table>("table")?, &crate::TABLE)?;
    crate::only(&globals.get::<Table>("string")?, &crate::STRING)?;
    globals.set("server", server)?;
    globals.set("matrix", matrix_library(&lua)?)?;

    let property = lua.create_table()?;
    // The original gives the values the player set for the addon, one by
    // one; there are none here, so each gives its default.
    property.set(
        "checkbox",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[2])?;
            Ok(Value::Boolean(truthy(&args[1])))
        })?,
    )?;
    property.set(
        "slider",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[5])?;
            Ok(Value::Number(f64::from(num(lua, &args[4]) as f32)))
        })?,
    )?;
    globals.set("property", property)?;
    // The original hands the text to a debugger, if one listens; here it
    // goes into the server's log (`Addons::take_log`).
    let debug = lua.create_table()?;
    let debug_log = log.clone();
    debug.set(
        "log",
        lua.create_function(move |lua, args: MultiValue| {
            arity(lua, args.len(), &[1])?;
            log_line(&debug_log, format!("debug.log: {}", log_text(&text(lua, &args[0]))));
            Ok(())
        })?,
    )?;
    globals.set("debug", debug)?;
    globals.set("g_savedata", lua.create_table()?)?;
    drop(globals);
    let clock = clock.clone();
    let source_path = source_path.to_owned();
    lua.set_hook(HookTriggers::new().every_nth_instruction(HOOK_EVERY), move |_, _debug| {
        #[cfg(test)]
        let _ = &source_path;
        // Addons keep the original's 1000 ms whatever the microcontrollers'
        // guard sets.
        if crate::monotonic_millis().wrapping_sub(clock.started.load(Relaxed)) > crate::SCRIPT_TIMEOUT_MS {
            #[cfg(test)]
            clock.warnings.fetch_add(1, Relaxed);
            #[cfg(not(test))]
            let message = format!("{source_path} max execution time exceeded (1000ms) at line {}\n", _debug.curr_line());
            #[cfg(not(test))]
            let _ = std::io::Write::write_all(&mut std::io::stderr().lock(), message.as_bytes());
        }
        Ok(VmState::Continue)
    });
    Ok((lua, slot))
}

// ---------------------------------------------------------------------
// Arguments and results as the original's functions take and give them.

pub(crate) fn truthy(value: &Value) -> bool {
    !matches!(value, Value::Nil | Value::Boolean(false))
}

/// The line of the script that called the function running: past the
/// small function a name of `server` is here ([`sandbox`]).
fn line(lua: &Lua) -> u32 {
    let caller = (1..=2).filter_map(|level| lua.inspect_stack(level)).find(|c| c.source().source.as_deref() != Some("=server"));
    // `%u`: 4294967295 where a function of Lua's own called it.
    caller.map_or(0, |caller| caller.curr_line()) as u32
}

/// An error of a function of `server`, with the line in front
/// (`sub_14016E960`, 1.15.33).
fn fault(lua: &Lua, text: &str) -> mlua::Error {
    mlua::Error::runtime(format!("{}: {text}", line(lua)))
}

/// The original's "Wrong number of args", with the line in front.
fn wrong_count(lua: &Lua) -> mlua::Error {
    mlua::Error::runtime(format!("{}: Wrong number of args", line(lua)))
}

pub(crate) fn arity(lua: &Lua, given: usize, counts: &[usize]) -> mlua::Result<()> {
    if counts.contains(&given) {
        Ok(())
    } else {
        Err(wrong_count(lua))
    }
}

fn arity_range(lua: &Lua, given: usize, fewest: usize, most: usize) -> mlua::Result<()> {
    if (fewest..=most).contains(&given) {
        Ok(())
    } else {
        Err(wrong_count(lua))
    }
}

/// A number as the original reads one: what converts, else 0.
pub(crate) fn num(lua: &Lua, value: &Value) -> f64 {
    match value {
        Value::Integer(n) => *n as f64,
        Value::Number(n) => *n,
        Value::String(_) => lua.coerce_number(value.clone()).ok().flatten().unwrap_or(0.0),
        _ => 0.0,
    }
}

/// A whole number as the original reads one: what converts exactly, else 0.
pub(crate) fn int(lua: &Lua, value: &Value) -> i64 {
    match value {
        Value::Integer(n) => *n,
        Value::Number(_) | Value::String(_) => lua.coerce_integer(value.clone()).ok().flatten().unwrap_or(0),
        _ => 0,
    }
}

/// A double cut by a 64-bit `cvttsd2si`, of which the caller keeps the
/// low 32 bits: toward zero, and 0 (of 0x8000000000000000) for what does
/// not fit an i64 or is NaN.
pub fn cvt64(v: f64) -> u32 {
    if v.is_nan() || v >= 9_223_372_036_854_775_808.0 || v < -9_223_372_036_854_775_808.0 {
        0
    } else {
        v as i64 as u32
    }
}

/// A double cut to an int as MSVC's `(int)` does (`cvttsd2si`): toward
/// zero, and 0x80000000 for what does not fit or is NaN.
fn c_int(v: f64) -> i32 {
    if v.is_nan() || v >= 2_147_483_648.0 || v <= -2_147_483_649.0 {
        i32::MIN
    } else {
        v as i32
    }
}

/// A text as the original reads one: a string, a number written out, else
/// nothing. It copies a C string, so what stands behind the first NUL is
/// not there; the bytes are left as they are.
pub(crate) fn text_bytes(lua: &Lua, value: &Value) -> Vec<u8> {
    let before_nul = |s: mlua::String| s.as_bytes().split(|b| *b == 0).next().unwrap_or_default().to_vec();
    match value {
        Value::String(s) => before_nul(s.clone()),
        Value::Integer(_) | Value::Number(_) => lua.coerce_string(value.clone()).ok().flatten().map_or_else(Vec::new, before_nul),
        _ => Vec::new(),
    }
}

/// [`text_bytes`] for what is kept as a `String` here.
fn text(lua: &Lua, value: &Value) -> String {
    match String::from_utf8(text_bytes(lua, value)) {
        Ok(text) => text,
        Err(e) => String::from_utf8_lossy(e.as_bytes()).into_owned(),
    }
}

/// A peer id: the low 16 bits, and 0xFFFF (-1) for everybody.
fn peer(lua: &Lua, value: &Value) -> Option<u16> {
    let id = int(lua, value) as u16;
    (id != u16::MAX).then_some(id)
}

/// `strtoul` with base 10 of a 32-bit `unsigned long`.
fn strtoul(text: &[u8]) -> u32 {
    let blanks = text.iter().take_while(|b| b" \t\n\x0b\x0c\r".contains(b)).count();
    let (negative, digits) = match &text[blanks..] {
        [b'-', rest @ ..] => (true, rest),
        [b'+', rest @ ..] => (false, rest),
        rest => (false, rest),
    };
    let value = digits.iter().take_while(|b| b.is_ascii_digit()).try_fold(0u32, |v, b| v.checked_mul(10)?.checked_add(u32::from(b - b'0')));
    value.map_or(u32::MAX, |v| if negative { v.wrapping_neg() } else { v })
}

/// A matrix argument (`sub_14016EA40` of v1.15.33): a table whose keys,
/// written out as text, are read as whole numbers 1 to 16 after their value
/// was found to be a number. The original leaves what is not there as
/// whatever was in its memory; here it is 0.
pub(crate) fn matrix_arg(lua: &Lua, value: Option<&Value>) -> mlua::Result<Matrix> {
    let table = match value {
        Some(Value::Table(t)) => t,
        None | Some(Value::Nil) => return Err(fault(lua, "matrix was nil")),
        _ => return Err(fault(lua, "bad matrix input type")),
    };
    let mut m = [0.0; 16];
    table.for_each(|key: Value, value: Value| {
        let number = match &value {
            Value::Integer(n) => Some(*n as f64),
            Value::Number(n) => Some(*n),
            Value::String(_) => lua.coerce_number(value.clone()).ok().flatten(),
            _ => None,
        };
        let Some(number) = number else { return Err(fault(lua, &format!("bad value in matrix: {}", text(lua, &value)))) };
        // Scripts give thousands of these in a tick: the usual keys are not
        // written out.
        let index = match key {
            Value::Integer(k @ 1..=16) => k as usize - 1,
            _ => {
                let written = text_bytes(lua, &key);
                let index = strtoul(&written).wrapping_sub(1);
                if index >= 16 {
                    return Err(fault(lua, &format!("matrix index out of range: {}", String::from_utf8_lossy(&written))));
                }
                index as usize
            }
        };
        m[index] = number;
        Ok(())
    })?;
    Ok(m)
}

/// A matrix as the original gives one (`sub_14011F5A0`).
pub(crate) fn matrix_value(lua: &Lua, m: &Matrix) -> mlua::Result<Value> {
    Ok(Value::Table(lua.create_sequence_from(m.iter().copied())?))
}

fn many(values: Vec<Value>) -> mlua::Result<MultiValue> {
    Ok(MultiValue::from_vec(values))
}

fn none() -> mlua::Result<MultiValue> {
    Ok(MultiValue::new())
}

fn texts(lua: &Lua, s: &str) -> mlua::Result<Value> {
    Ok(Value::String(lua.create_string(s)?))
}

/// One function of `server`.
fn server(lua: &Lua, host: &mut dyn Host, ctx: &mut Ctx, name: &'static str, args: Vec<Value>) -> mlua::Result<MultiValue> {
    let a = &args[..];
    let n = |i: usize| a.get(i).map_or(0.0, |v| num(lua, v));
    let i = |k: usize| a.get(k).map_or(0, |v| int(lua, v));
    let t = |k: usize| a.get(k).map_or_else(String::new, |v| text(lua, v));
    let b = |k: usize| a.get(k).is_some_and(truthy);
    // The ids: the low 32 bits of a whole number.
    let id = |k: usize| i(k) as u32;
    // A place in a list, given as a number: cut, not refused.
    let place = |k: usize| cvt64(n(k)) as usize;
    use Value::{Boolean as B, Integer as I, Nil, Number as N};
    match name {
        // ---- players
        "announce" => {
            // `sub_1404FC070` (1.15.33): a wrong count is no error here, it
            // does nothing.
            if !matches!(a.len(), 2 | 3) {
                return none();
            }
            let to = if a.len() == 3 { peer(lua, &a[2]) } else { None };
            host.announce(&t(0), &t(1), to);
            // An empty line (a server's manager sends hundreds as spacing)
            // says nothing in the log.
            if !(t(0).is_empty() && t(1).is_empty()) {
                let to = to.map_or_else(|| "everybody".to_owned(), |p| format!("peer {p}"));
                log_line(&ctx.log, format!("announce to {to}: [{}] {}", log_text(&t(0)), log_text(&t(1))));
            }
            none()
        }
        "notify" => {
            arity(lua, a.len(), &[4])?;
            let to = peer(lua, &a[0]);
            host.notify(to, &t(1), &t(2), i(3));
            let to = to.map_or_else(|| "everybody".to_owned(), |p| format!("peer {p}"));
            log_line(&ctx.log, format!("notify to {to} (type {}): [{}] {}", i(3), log_text(&t(1)), log_text(&t(2))));
            none()
        }
        "getPlayers" => {
            arity(lua, a.len(), &[0])?;
            let list = lua.create_table()?;
            for (k, p) in host.players().iter().enumerate() {
                let entry = lua.create_table_with_capacity(0, 6)?;
                entry.raw_set("id", I(i64::from(p.peer_id)))?;
                entry.raw_set("name", texts(lua, &p.name)?)?;
                entry.raw_set("admin", p.admin)?;
                entry.raw_set("auth", p.auth)?;
                entry.raw_set("steam_id", I(p.steam_id as i64))?;
                entry.raw_set("object_id", p.object_id.map_or(Nil, |o| I(i64::from(o))))?;
                list.raw_set(k + 1, entry)?;
            }
            many(vec![Value::Table(list)])
        }
        "getPlayerName" => {
            arity(lua, a.len(), &[1])?;
            let id = int(lua, &a[0]) as u16;
            match host.player(id) {
                Some(p) => many(vec![texts(lua, &p.name)?, B(true)]),
                None => many(vec![texts(lua, "")?, B(false)]),
            }
        }
        "getPlayerPos" => {
            arity(lua, a.len(), &[1])?;
            let id = int(lua, &a[0]) as u16;
            match host.player(id).and_then(|p| p.position) {
                Some(at) => many(vec![matrix_value(lua, &translation(at))?, B(true)]),
                None => many(vec![matrix_value(lua, &IDENTITY)?, B(false)]),
            }
        }
        "setPlayerPos" => {
            arity(lua, a.len(), &[2])?;
            let mut at = position(&matrix_arg(lua, a.get(1))?);
            if !host.dlc()[2] {
                at[1] = clamp_height(at[1]);
            }
            let found = host.set_player_pos(int(lua, &a[0]) as u16, at);
            many(vec![B(found)])
        }
        "getPlayerCharacterID" => {
            arity(lua, a.len(), &[1])?;
            let id = int(lua, &a[0]) as u16;
            match host.player(id).and_then(|p| p.object_id) {
                Some(object) => many(vec![I(i64::from(object)), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        "getObjectPos" => {
            // `sub_1404AFC80` -> vt+72 `sub_1405A6790`: `obj+16`, true.
            arity(lua, a.len(), &[1])?;
            let object = id(0);
            let found = host.players().into_iter().find(|p| p.object_id == Some(object)).and_then(|p| p.position).map(translation);
            match found.or_else(|| host.object(object).map(|o| o.transform)) {
                Some(m) => many(vec![matrix_value(lua, &m)?, B(true)]),
                None => many(vec![matrix_value(lua, &IDENTITY)?, B(false)]),
            }
        }
        "getObjectData" | "getCharacterData" => {
            // `sub_1404B1170` -> `sub_1404463E0`, or nil.
            arity(lua, a.len(), &[1])?;
            let Some(o) = host.object(i(0) as u32) else { return many(vec![Nil]) };
            let table = lua.create_table()?;
            table.set("object_type", N(f64::from(o.kind as i32)))?;
            table.set("hp", N(f64::from(o.hp)))?;
            table.set("incapacitated", o.incapacitated_ticks.wrapping_sub(1) <= 0x8C9E)?;
            table.set("dead", o.incapacitated_ticks == 0)?;
            table.set("interactable", o.character_type != 2)?;
            table.set("interactible", o.character_type != 2)?;
            table.set("ai", o.ai)?;
            table.set("name", texts(lua, &o.name)?)?;
            table.set("creature_type", I(i64::from(o.creature_type)))?;
            table.set("scale", N(f64::from(o.scale)))?;
            many(vec![Value::Table(table)])
        }
        "getObjectSimulating" => {
            // `sub_1404AFAA0`: (`obj+0 == 4`, true), or (false, false).
            arity(lua, a.len(), &[1])?;
            match host.object(i(0) as u32) {
                Some(o) => many(vec![B(o.simulating), B(true)]),
                None => many(vec![B(false), B(false)]),
            }
        }
        "despawnObject" => {
            // `sub_1404AF8C0`: (object id, is_instant).
            arity(lua, a.len(), &[2])?;
            many(vec![B(host.despawn_object(i(0) as u32, b(1)))])
        }
        "setObjectPos" => {
            // `sub_1404AFEC0`: the height kept within -10000 and 20000
            // unless the space DLC is on.
            arity(lua, a.len(), &[2])?;
            let mut at = position(&matrix_arg(lua, a.get(1))?);
            if !host.dlc()[2] {
                at[1] = clamp_height(at[1]);
            }
            many(vec![B(host.set_object_pos(i(0) as u32, at))])
        }
        "getPlayerLookDirection" => {
            arity(lua, a.len(), &[1])?;
            match host.player_look_direction(i(0) as u16) {
                Some([x, y, z]) => many(vec![N(f64::from(x)), N(f64::from(y)), N(f64::from(z)), B(true)]),
                None => many(vec![N(0.0), N(0.0), N(0.0), B(false)]),
            }
        }
        // ---- vehicles
        "spawnVehicle" | "spawnVehicleSavefile" => {
            arity(lua, a.len(), &[2])?;
            let at = matrix_arg(lua, a.first())?;
            spawned_vehicles(lua, host.spawn_vehicle(ctx.index, &t(1), at))
        }
        "spawnAddonVehicle" => {
            // `sub_1404A9A70` -> host vt+128 `sub_1405A3F60`: the first
            // component of type 3 with that id in the addon's locations, its
            // file `<addon folder>/vehicle_<id>.xml` (`sub_1404D61E0`), at
            // the matrix with its place moved by the component's
            // `spawn_local_offset` turned as the matrix is; then (first
            // vehicle id, true, {vehicle ids}, group id), or (-1, false,
            // nil, -1).
            arity(lua, a.len(), &[3])?;
            let at = matrix_arg(lua, a.first())?;
            let (addon, wanted) = (place(1), cvt64(n(2)));
            let info = ctx.infos.get(addon);
            let component = info.and_then(|info| info.locations.iter().flat_map(|l| &l.components).find(|c| c.kind == 3 && c.id == wanted));
            let file = info.and_then(|info| info.folder.as_ref()).map(|folder| folder.join(format!("vehicle_{wanted}.xml")));
            let spawned = match (component, file) {
                (Some(component), Some(file)) => {
                    let [ox, oy, oz] = component.local_offset.map(f64::from);
                    let mut m = at;
                    m[12] = ox * at[0] + oy * at[4] + oz * at[8] + at[12];
                    m[13] = oy * at[5] + ox * at[1] + oz * at[9] + at[13];
                    m[14] = oy * at[6] + ox * at[2] + oz * at[10] + at[14];
                    host.spawn_addon_vehicle(addon, component, &file, m)
                }
                _ => None,
            };
            spawned_vehicles(lua, spawned)
        }
        "despawnVehicle" => {
            arity(lua, a.len(), &[2])?;
            many(vec![B(host.despawn_vehicle(id(0), b(1)))])
        }
        "despawnVehicleGroup" => {
            arity(lua, a.len(), &[2])?;
            let ids = host.group_vehicles(id(0));
            let mut any = false;
            for id in ids {
                any |= host.despawn_vehicle(id, b(1));
            }
            many(vec![B(any)])
        }
        "getVehiclePos" => {
            arity(lua, a.len(), &[1, 4])?;
            let voxel = if a.len() == 4 { Some([i(1) as i32, i(2) as i32, i(3) as i32]) } else { None };
            let at = match voxel {
                Some(voxel) => host.vehicle_voxel(id(0), voxel),
                None => host.vehicle_transform(id(0)),
            };
            match at {
                Some(m) => many(vec![matrix_value(lua, &m)?, B(true)]),
                None => many(vec![matrix_value(lua, &IDENTITY)?, B(false)]),
            }
        }
        "getAstroPos" => {
            arity(lua, a.len(), &[1])?;
            let mut m = matrix_arg(lua, a.first())?;
            let at = astro_place(position(&m)).map(f64::from);
            m[12..15].copy_from_slice(&at);
            many(vec![matrix_value(lua, &m)?])
        }
        "setVehiclePos" | "moveVehicle" | "setGroupPos" | "moveGroup" | "setVehiclePosSafe" | "moveVehiclePosSafe" | "moveVehicleSafe"
        | "setGroupPosSafe" | "moveGroupSafe" => {
            // `sub_1404ABDC0` and its kin: the height kept within -10000
            // and 20000 unless the space DLC is on (`sub_1401931C0`), then
            // the host's vt+136 (set), +144 (set group), +152 (move), +160
            // (move group), the last argument 1 for the `Safe` ones; a
            // `Safe` one also gives the matrix the host put it at (the
            // identity when there was nothing to move).
            arity(lua, a.len(), &[2])?;
            let mut at = matrix_arg(lua, a.get(1))?;
            if !host.dlc()[2] {
                at[13] = clamp_height(at[13]);
            }
            let (moving, safe) = (name.starts_with("move"), name.ends_with("Safe"));
            let placed = if name.contains("Group") { host.place_group(id(0), at, moving, safe) } else { host.place_vehicle(id(0), at, moving, safe) };
            if safe {
                many(vec![B(placed.is_some()), matrix_value(lua, placed.as_ref().unwrap_or(&IDENTITY))?])
            } else {
                many(vec![B(placed.is_some())])
            }
        }
        "getVehicleGroup" => {
            arity(lua, a.len(), &[1])?;
            // vt+240 `sub_1405FE990`: whole numbers, unlike `spawnVehicle`'s.
            let ids = host.group_vehicles(id(0));
            if ids.is_empty() {
                many(vec![Nil, B(false)])
            } else {
                let list = lua.create_sequence_from(ids.iter().map(|id| i64::from(*id)))?;
                many(vec![Value::Table(list), B(true)])
            }
        }
        "getVehicleSimulating" | "getVehicleLocal" => {
            arity(lua, a.len(), &[1])?;
            // `sub_1405AA390` gives (the container is there, the record is)
            // and (it is simulated); `getVehicleLocal` returns the first,
            // `getVehicleSimulating` the second, each with whether the
            // record is (`sub_1404C0710`, `sub_1404C0540`).
            let found = host.vehicle_streamed(id(0));
            let (local, simulating) = found.unwrap_or((false, false));
            let value = if name == "getVehicleLocal" { local } else { simulating };
            many(vec![B(value), B(found.is_some())])
        }
        "resetVehicleState" => {
            // `sub_1404ABC00`: vt+176 `sub_1405A7030`, then whether the
            // record exists (vt+1168).
            arity(lua, a.len(), &[1])?;
            many(vec![B(host.reset_vehicle_state(i(0) as u32))])
        }
        "setVehicleTooltip" => {
            arity(lua, a.len(), &[2])?;
            many(vec![B(host.set_vehicle_tooltip(i(0) as u32, &text_bytes(lua, &a[1])))])
        }
        "setVehicleEditable" | "setVehicleInvulnerable" | "setVehicleShowOnMap" => {
            // `sub_1404AB570` / `sub_1404AB7C0` / `sub_1404ABA10`: the
            // host's setter (vt+264 `sub_1405A6E20` editable, vt+272
            // `sub_1405A6ED0` invulnerable; `setVehicleShowOnMap` too calls
            // vt+264, the editable one, 0x1404ABB0B), then event 150 to
            // every peer (kind 0, 2, 1), then whether the record exists
            // (vt+1168).
            arity(lua, a.len(), &[2])?;
            let flag = match name {
                "setVehicleEditable" => VehicleFlag::Editable,
                "setVehicleInvulnerable" => VehicleFlag::Invulnerable,
                _ => VehicleFlag::ShowOnMap,
            };
            many(vec![B(host.set_vehicle_flag(i(0) as u32, flag, b(1)))])
        }
        "setVehicleTransponder" => {
            // `sub_1404C08E0` -> vt+248 `sub_1405AB9B0`: the vehicle's own
            // transponder (the `V+328` record of body -1) made or switched;
            // nothing is told. Whether the record exists.
            arity(lua, a.len(), &[2])?;
            many(vec![B(host.set_vehicle_transponder(i(0) as u32, b(1)))])
        }
        "getVehicleFireCount" => {
            // `sub_1404BF7A0` -> vt+1064 `sub_1405B59A0`: the burning cells
            // of every body of the loaded vehicle (`sub_1403A2150`, 0 for
            // one not loaded), then whether the record is (vt+1168).
            arity(lua, a.len(), &[1])?;
            let id = i(0) as u32;
            many(vec![I(i64::from(host.vehicle_fire_count(id))), B(host.vehicle_transform(id).is_some())])
        }
        "getVehicleData" => {
            // `sub_1404AB170` -> host vt+216 `sub_1405AA6B0`. Without the
            // record the host pushes nothing, so the script gets back its
            // own argument, then false.
            arity(lua, a.len(), &[1])?;
            let Some(data) = host.vehicle_data(i(0) as u32) else { return many(vec![a[0].clone(), B(false)]) };
            let table = lua.create_table()?;
            table.set("group_id", I(i64::from(data.group_id)))?;
            table.set("simulating", data.simulating)?;
            table.set("transform", matrix_value(lua, &data.transform)?)?;
            table.set("tags_full", texts(lua, &data.tags_full)?)?;
            let tags = lua.create_table()?;
            for (k, tag) in data.tags_full.split(',').enumerate() {
                tags.raw_set(k + 1, texts(lua, tag)?)?;
            }
            table.set("tags", tags)?;
            table.set("editable", data.editable)?;
            table.set("invulnerable", data.invulnerable)?;
            table.set("static", data.is_static)?;
            table.set("name", match &data.name { Some(name) => texts(lua, name)?, None => Nil })?;
            let authors = lua.create_table()?;
            for (k, (name, steam_id)) in data.authors.iter().enumerate() {
                let author = lua.create_table()?;
                author.set("name", texts(lua, name)?)?;
                author.set("steam_id", I(*steam_id as i64))?;
                authors.raw_set(k + 1, author)?;
            }
            table.set("authors", authors)?;
            many(vec![Value::Table(table), B(true)])
        }
        "setAITarget" | "setAITargetVehicle" | "setAITargetCharacter" | "setAICharacterTeam" | "setAICharacterTargetTeam" | "setAIState" => {
            // `sub_1404BE170` and its kin: (object id, ...); the object's
            // AI fields written. Each but `setAIState` gives true when
            // there is the object and nothing at all when not; the teams
            // from 30 up are the Lua error "Team index out of range
            // (0~29)" (looked at only once there is a game).
            arity(lua, a.len(), &[if name == "setAICharacterTargetTeam" { 3 } else { 2 }])?;
            let id = i(0) as u32;
            let team_check = |team: u32| -> mlua::Result<u32> {
                if team >= 30 {
                    Err(mlua::Error::runtime(format!("{}: Team index out of range (0~29)", line(lua))))
                } else {
                    Ok(team)
                }
            };
            let set = match name {
                "setAITarget" => AiSet::Target(position(&matrix_arg(lua, a.get(1))?)),
                "setAITargetVehicle" => AiSet::TargetVehicle(i(1) as u32),
                "setAITargetCharacter" => AiSet::TargetCharacter(i(1) as u32),
                "setAICharacterTeam" => AiSet::Team(team_check(i(1) as u32)?),
                "setAICharacterTargetTeam" => AiSet::TargetTeam(team_check(i(1) as u32)?, b(2)),
                _ => AiSet::State(i(1) as u32),
            };
            let found = host.set_ai(id, set);
            if found && name != "setAIState" {
                many(vec![B(true)])
            } else {
                none()
            }
        }
        "setAIVehicleTeam" => {
            // `sub_1404BEF40`: (vehicle id, team); a team that does not
            // convert is 0 and not looked at; then whether the vehicle's
            // record exists.
            arity(lua, a.len(), &[2])?;
            let team = match a.get(1).map(|v| lua.coerce_integer(v.clone()).ok().flatten()) {
                Some(Some(t)) if (t as u32) >= 30 => {
                    return Err(mlua::Error::runtime(format!("{}: Team index out of range (0~29)", line(lua))));
                }
                Some(Some(t)) => t as u32,
                _ => 0,
            };
            many(vec![B(host.set_ai_vehicle_team(i(0) as u32, team))])
        }
        "getAITarget" => {
            // `sub_1404BE720`: {character, vehicle, x, y, z} of an object
            // there is, else nil.
            arity(lua, a.len(), &[1])?;
            let Some(ai) = host.ai(i(0) as u32) else { return many(vec![Nil]) };
            let table = lua.create_table()?;
            table.set("character", I(i64::from(ai.character)))?;
            table.set("vehicle", I(i64::from(ai.vehicle)))?;
            table.set("x", N(ai.target[0]))?;
            table.set("y", N(ai.target[1]))?;
            table.set("z", N(ai.target[2]))?;
            many(vec![Value::Table(table)])
        }
        "setCharacterTooltip" | "setCreatureTooltip" => {
            // `sub_1404B0250`: (object id, text).
            arity(lua, a.len(), &[2])?;
            many(vec![B(host.set_object_name(i(0) as u32, &text_bytes(lua, &a[1])))])
        }
        "setCreatureMoveTarget" => {
            // `sub_1404B1A00`: only with the arid DLC (else false, the
            // arguments not read); then the id, the matrix; for an object
            // there is (vt+72) its creature's target is the matrix's place
            // (vt+112, whatever the type of the object) and true, else
            // false.
            arity(lua, a.len(), &[2])?;
            if !host.dlc()[1] {
                return many(vec![B(false)]);
            }
            let id = i(0) as u32;
            let at = position(&matrix_arg(lua, a.get(1))?);
            if host.object(id).is_none() {
                return many(vec![B(false)]);
            }
            host.set_creature_move_target(id, at);
            many(vec![B(true)])
        }
        "getVehiclesByName" => {
            // `sub_1404AAEB0`: the table {1 = id, 2 = id ...} and whether
            // it has any.
            arity(lua, a.len(), &[1])?;
            let ids = host.vehicles_by_name(&text_bytes(lua, &a[0]));
            let list = lua.create_table()?;
            for (k, id) in ids.iter().enumerate() {
                list.raw_set(k + 1, I(i64::from(*id)))?;
            }
            many(vec![Value::Table(list), B(!ids.is_empty())])
        }
        "getVehicleComponents" => {
            // `sub_1404AB370` -> host vt+232 `sub_1405AAE20`: the table and
            // true; without the record or its loaded vehicle the host
            // pushes nothing, and the script gets back its own argument,
            // then false.
            arity(lua, a.len(), &[1])?;
            let Some(data) = host.vehicle_components(i(0) as u32) else { return many(vec![a[0].clone(), B(false)]) };
            many(vec![Value::Table(vehicle_components_table(lua, &data)?), B(true)])
        }
        "isLocationClear" => {
            // `sub_1404ADCA0` -> vt+168 `sub_1405A79F0`: a box of the three
            // sizes (each a number cut to f32) about the matrix; whether no
            // vehicle record's bounds, in the world, overlap it.
            arity(lua, a.len(), &[4])?;
            let at = matrix_arg(lua, a.first())?;
            let size = [n(1) as f32, n(2) as f32, n(3) as f32].map(f64::from);
            let area = world_box(&at, [-size[0] * 0.5, -size[1] * 0.5, -size[2] * 0.5, size[0] * 0.5, size[1] * 0.5, size[2] * 0.5]);
            let clear = host.vehicle_boxes().iter().all(|b| !(area[0] <= b[3] && b[0] <= area[3] && area[1] <= b[4] && b[1] <= area[4] && area[2] <= b[5] && b[2] <= area[5]));
            many(vec![B(clear)])
        }
        // ---- money and the world
        "setCurrency" => {
            arity_range(lua, a.len(), 1, 2)?;
            host.set_currency(i(0), (a.len() == 2).then(|| i(1)));
            none()
        }
        "getCurrency" => {
            arity(lua, a.len(), &[0])?;
            many(vec![I(host.currency().0)])
        }
        "getResearchPoints" => {
            arity(lua, a.len(), &[0])?;
            many(vec![I(host.currency().1)])
        }
        "getTime" => {
            arity(lua, a.len(), &[0])?;
            let (tick, day) = host.time_of_day();
            let f = tick as f32 / (day.max(1) as f32);
            let table = lua.create_table()?;
            table.set("hour", N(f64::from((f * 24.0).floor() as i32)))?;
            table.set("minute", N(f64::from(((f64::from(f * 24.0) % 1.0) * 60.0) as i32)))?;
            table.set("percent", N(f64::from(f)))?;
            let daylight = (f * std::f32::consts::TAU - std::f32::consts::FRAC_PI_2).sin() * 0.5 + 0.5;
            table.set("daylight_factor", N(f64::from(daylight)))?;
            many(vec![Value::Table(table)])
        }
        "getTimeMillisec" => {
            arity(lua, a.len(), &[0])?;
            many(vec![I(host.millis())])
        }
        "getTile" => {
            arity(lua, a.len(), &[1])?;
            let at = position(&matrix_arg(lua, a.first())?);
            let table = lua.create_table()?;
            // `sub_140516310` (1.15.33): the default of each where no tile is.
            let found = host.tile(at);
            let there = found.is_some();
            let tile = found.unwrap_or_default();
            table.set("name", texts(lua, &tile.name)?)?;
            table.set("sea_floor", N(f64::from(tile.sea_floor)))?;
            table.set("cost", N(f64::from(tile.cost)))?;
            table.set("purchased", tile.purchased)?;
            many(vec![Value::Table(table), B(there)])
        }
        "getTilePurchased" => {
            arity(lua, a.len(), &[1])?;
            let at = position(&matrix_arg(lua, a.first())?);
            many(vec![B(host.tile(at).is_some_and(|t| t.purchased))])
        }
        "getStartIsland" | "getStartTile" => {
            arity(lua, a.len(), &[0])?;
            let table = lua.create_table()?;
            if let Some((name, [x, y, z])) = host.start_tile() {
                table.set("name", texts(lua, &name)?)?;
                table.set("x", x)?;
                table.set("y", y)?;
                table.set("z", z)?;
            }
            many(vec![Value::Table(table)])
        }
        "getGameSettings" => {
            arity(lua, a.len(), &[0])?;
            let table = lua.create_table()?;
            for (key, value) in host.settings() {
                match value {
                    Setting::Bool(on) => table.set(key, on)?,
                    Setting::Number(v) => table.set(key, v)?,
                }
            }
            many(vec![Value::Table(table)])
        }
        "isInTransformArea" => {
            arity(lua, a.len(), &[5])?;
            let point = matrix_arg(lua, a.first())?;
            let area = matrix_arg(lua, a.get(1))?;
            many(vec![B(in_box(&point, &area, [n(2), n(3), n(4)].map(|v| f64::from(v as f32))))])
        }
        "dlcWeapons" | "dlcArid" | "dlcSpace" => {
            let which = ["dlcWeapons", "dlcArid", "dlcSpace"].iter().position(|w| *w == name).unwrap_or(0);
            many(vec![B(host.dlc()[which])])
        }
        "isDev" => many(vec![B(true)]),
        "getSeasonalEvent" => many(vec![I(host.seasonal_event() as i64)]),
        "spawnExplosion" => {
            if !host.dlc()[0] {
                return Err(fault(lua, "DLC is not enabled"));
            }
            // `sub_1404AE540`: the place, the magnitude (0 when no number),
            // to the host's vt+392 (`sub_1405A4D30`).
            arity(lua, a.len(), &[2])?;
            let at = position(&matrix_arg(lua, a.first())?);
            host.spawn_explosion(at, n(1) as f32);
            none()
        }
        // ---- the addons themselves
        "getPlaylistCount" | "getAddonCount" => {
            arity(lua, a.len(), &[0])?;
            many(vec![I(ctx.infos.len() as i64)])
        }
        "getPlaylistData" | "getAddonData" => {
            // `sub_1404B6180` -> host vt+336 `sub_1405ACC60`: the index as
            // an unsigned 32-bit number below the count of addons. (It and
            // those of the next three are numbers cut to whole ones.)
            arity(lua, a.len(), &[1])?;
            let Some(info) = ctx.infos.get(place(0)) else { return many(vec![Nil]) };
            let table = lua.create_table()?;
            table.set("name", texts(lua, &info.name)?)?;
            table.set("path_id", texts(lua, &info.path)?)?;
            table.set("file_store", info.file_store == 4)?;
            table.set("location_count", I(info.locations.len() as i64))?;
            many(vec![Value::Table(table)])
        }
        "getLocationData" => {
            // `sub_1404B6C00` -> vt+344 `sub_1405AD5F0`.
            arity(lua, a.len(), &[2])?;
            let location = ctx.infos.get(place(0)).and_then(|info| info.locations.get(place(1)));
            match location {
                Some(location) => many(vec![Value::Table(crate::playlist::location_table(lua, location)?), B(true)]),
                None => many(vec![Nil, B(false)]),
            }
        }
        "getLocationComponentData" => {
            // `sub_1404B6DA0` -> vt+352 `sub_1405AD8C0`.
            arity(lua, a.len(), &[3])?;
            let component = ctx
                .infos
                .get(place(0))
                .and_then(|info| info.locations.get(place(1)))
                .and_then(|location| location.components.get(place(2)));
            match component {
                Some(component) => many(vec![Value::Table(crate::playlist::component_table(lua, component)?), B(true)]),
                None => many(vec![Nil, B(false)]),
            }
        }
        "getLocationIndex" => {
            // `sub_1404B6950` ("getLocationIndexByName"): the first location
            // of the addon with that exact name.
            arity(lua, a.len(), &[2])?;
            let wanted = text_bytes(lua, &a[1]);
            let found = ctx.infos.get(place(0)).and_then(|info| info.locations.iter().position(|l| l.name.as_bytes() == wanted.as_slice()));
            match found {
                Some(k) => many(vec![I(k as i64), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        "getZones" => {
            // `sub_1404B3D60`: no argument, every zone (vt+296
            // `sub_1405ABC40`); a number or a string, the zones that have
            // all of its comma-separated tags (vt+288 `sub_1405ABD40`); a
            // function, the zones for which it returns true when given
            // their tags (vt+304 `sub_1405ABF50`; an error counts as no).
            arity_range(lua, a.len(), 0, 1)?;
            if let Some(other @ (Value::Nil | Value::Boolean(_) | Value::Table(_) | Value::LightUserData(_) | Value::UserData(_) | Value::Thread(_))) = a.first() {
                // Any other value: the original pushes nothing and gives
                // back what is on the top of the stack, the argument.
                return many(vec![other.clone()]);
            }
            for index in fixed_zones(host) {
                host.look_at_zone(index);
            }
            let list = lua.create_table()?;
            let zones = host.zones();
            let mut k = 0;
            for zone in zones {
                let take = match a.first() {
                    None => true,
                    Some(Value::Function(f)) => {
                        let tags = lua.create_table()?;
                        for (n, tag) in zone.tags.iter().enumerate() {
                            tags.raw_set(n + 1, texts(lua, tag)?)?;
                        }
                        matches!(f.call::<Value>(tags), Ok(Value::Boolean(true)))
                    }
                    Some(v @ (Value::String(_) | Value::Integer(_) | Value::Number(_))) => zone.has_tags(&text(lua, v)),
                    Some(_) => false,
                };
                if take {
                    k += 1;
                    list.raw_set(k, crate::playlist::zone_table(lua, zone)?)?;
                }
            }
            many(vec![Value::Table(list)])
        }
        "isInZone" => {
            // `sub_1404B4350` -> vt+320 `sub_1405AC4D0`: (inside one of the
            // zones of that name, there is a zone of that name).
            arity(lua, a.len(), &[2])?;
            let at = position(&matrix_arg(lua, a.first())?);
            let wanted = text_bytes(lua, &a[1]);
            let (mut inside, mut found) = (false, false);
            for index in fixed_zones(host) {
                if host.zones()[index].name.as_bytes() == wanted.as_slice() {
                    host.look_at_zone(index);
                }
            }
            for zone in host.zones().iter().filter(|z| z.name.as_bytes() == wanted.as_slice()) {
                found = true;
                inside |= zone.contains(at);
            }
            many(vec![B(inside), B(found)])
        }
        "getAddonIndex" | "getPlaylistIndexByName" => {
            if name == "getAddonIndex" {
                arity_range(lua, a.len(), 0, 1)?;
                if a.is_empty() {
                    return many(vec![I(ctx.index as i64), B(true)]);
                }
            } else {
                arity(lua, a.len(), &[1])?;
            }
            let wanted = t(0);
            match ctx.infos.iter().position(|info| info.name == wanted) {
                Some(k) => many(vec![I(k as i64), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        "getPlaylistIndexCurrent" => {
            arity(lua, a.len(), &[0])?;
            many(vec![I(ctx.index as i64)])
        }
        "getVideoTutorial" => many(vec![B(true)]),
        "getTutorial" => many(vec![B(*ctx.tutorial)]),
        "setTutorial" => {
            arity(lua, a.len(), &[1])?;
            *ctx.tutorial = b(0);
            none()
        }
        "getMapID" => {
            arity(lua, a.len(), &[0])?;
            many(vec![I(host.new_map_id())])
        }
        "command" => {
            // `sub_1404A8090`: a wrong count is no error, it does nothing.
            if a.len() == 1 {
                host.custom_command(&text(lua, &a[0]));
            }
            none()
        }
        "killCharacter" => {
            arity(lua, a.len(), &[1])?;
            host.kill_character(i(0) as u32);
            none()
        }
        "setAudioMood" => {
            // `sub_140502440` (1.15.33): (peer, mood) as numbers cut to
            // whole ones, the peer by a 32-bit `cvttsd2si`, the mood by a
            // 64-bit one; event 174 `set_audio_mood` (u32 mood) to that peer
            // or all.
            arity(lua, a.len(), &[2])?;
            let to = c_int(n(0)) as u16;
            let mood = cvt64(n(1));
            host.tell_item((to != u16::MAX).then_some(to), 174, mood.to_le_bytes().to_vec());
            none()
        }
        "clearRadiation" => {
            // `sub_1404BF160`: event 159 `clear_radiation`, no body.
            arity(lua, a.len(), &[0])?;
            host.tell_item(None, 159, Vec::new());
            none()
        }
        "setWeather" => {
            // `sub_1404BFE90` [D]: fog, rain, wind, each cut to f32.
            arity(lua, a.len(), &[3])?;
            host.set_weather(n(0) as f32, n(1) as f32, n(2) as f32);
            none()
        }
        "setCharacterData" => {
            // `sub_1404B1310` [D]: (object id, hp, interactable, ai).
            arity(lua, a.len(), &[4])?;
            host.set_character_data(i(0) as u32, n(1) as f32, b(2), b(3));
            none()
        }
        "setCharacterItem" => {
            // `sub_1404B1520`: (object id, slot, equipment id, is_active
            // [, int value [, float value]]); slot and equipment are
            // numbers cut to whole ones.
            arity_range(lua, a.len(), 4, 6)?;
            let (slot, item) = (cvt64(n(1)), cvt64(n(2)));
            let int_value = if a.len() > 4 { i(4) as u32 } else { 0 };
            let float_value = if a.len() == 6 { n(5) as f32 } else { 0.0 };
            let done = host.set_character_item(i(0) as u32, slot, item, b(3), int_value, float_value);
            many(vec![B(done)])
        }
        "getCharacterItem" => {
            // `sub_1404B1830`: (object id, slot), the type in that slot,
            // true; or -1, false.
            arity(lua, a.len(), &[2])?;
            match host.character_item(i(0) as u32, cvt64(n(1))) {
                Some(item) => many(vec![I(i64::from(item)), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        "getFireData" => {
            arity(lua, a.len(), &[1])?;
            // `sub_1404B7170` -> vt+416 `sub_1405ACB50`.
            match host.fire_data(i(0) as u32) {
                Some(lit) => many(vec![B(lit), B(true)]),
                None => many(vec![B(false), B(false)]),
            }
        }
        "getOilDeposits" => {
            // `sub_140501AA0` (1.15.33) -> `sub_140224550`: keyed by the place in the
            // list, {x, y, z, r, oil * 10}.
            arity(lua, a.len(), &[0])?;
            let table = lua.create_table()?;
            for (key, at, radius, oil) in host.oil_deposits() {
                let entry = lua.create_table()?;
                entry.set("x", N(at[0]))?;
                entry.set("y", N(at[1]))?;
                entry.set("z", N(at[2]))?;
                entry.set("r", N(f64::from(radius)))?;
                entry.set("oil", N(f64::from(oil * 10.0)))?;
                table.raw_set(I(key as i64), entry)?;
            }
            many(vec![Value::Table(table)])
        }
        "banPlayer" | "kickPlayer" | "addAdmin" | "removeAdmin" | "addAuth" | "removeAuth" => {
            // `sub_1404C0B30` and its kin: one peer id; peer 0 (the host)
            // is nobody (`if (a3)` in each).
            arity(lua, a.len(), &[1])?;
            let change = match name {
                "banPlayer" => Access::Ban,
                "kickPlayer" => Access::Kick,
                "addAdmin" => Access::AddAdmin,
                "removeAdmin" => Access::RemoveAdmin,
                "addAuth" => Access::AddAuth,
                _ => Access::RemoveAuth,
            };
            let id = i(0) as u16;
            if id != 0 {
                host.player_access(id, change);
            }
            none()
        }
        "save" => {
            // `sub_1404C1250`: none or one argument; `?save` or `?save
            // <name>` from the host.
            arity_range(lua, a.len(), 0, 1)?;
            let name = (a.len() == 1).then(|| text(lua, &a[0]));
            host.save(name.as_deref());
            none()
        }
        "getTileInventory" => {
            // `sub_1404AD4A0`: coal, uranium, diesel * 10, jet * 10, solid.
            arity(lua, a.len(), &[1])?;
            let at = position(&matrix_arg(lua, a.first())?);
            let v = host.tile_inventory(at);
            many(vec![I(i64::from(v.coal)), I(i64::from(v.uranium)), N(f64::from(v.diesel * 10.0)), N(f64::from(v.jet * 10.0)), I(i64::from(v.solid))])
        }
        "setTileInventory" => {
            // `sub_1404AD1C0`: (matrix, coal, uranium, diesel, jet, solid);
            // the fuels kept as a tenth (`sub_1405B1270`: the float argument
            // times the double 0.1, stored as a float).
            arity(lua, a.len(), &[6])?;
            let at = position(&matrix_arg(lua, a.first())?);
            let tenth = |v: f64| (f64::from(v as f32) * 0.1) as f32;
            let v = TileInventory { coal: i(1) as u32, uranium: i(2) as u32, diesel: tenth(n(3)), jet: tenth(n(4)), solid: i(5) as u32 };
            host.set_tile_inventory(at, v);
            none()
        }
        "cleanVehicles" => {
            arity(lua, a.len(), &[0])?;
            host.clean_vehicles();
            none()
        }
        "spawnObject" => {
            // `sub_1404AE320` [D]: (matrix, type as a number cut to a
            // whole one by a 64-bit `cvttsd2si`, its low 32 bits); (id,
            // true) or (-1, false).
            arity(lua, a.len(), &[2])?;
            let at = matrix_arg(lua, a.first())?;
            match host.spawn_object(at, cvt64(n(1))) {
                Some(id) => many(vec![I(i64::from(id)), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        "spawnEquipment" => {
            // `sub_140504D90` (1.15.33): (matrix, type, int value, float
            // value); a type from 155 up (compared unsigned, so a negative
            // one too) is the Lua error "Invalid equipment type"; then
            // (what the host gave, true) - 0 for a fish.
            arity(lua, a.len(), &[4])?;
            let at = matrix_arg(lua, a.first())?;
            let item = cvt64(n(1)) as i32;
            if item as u32 >= 155 {
                return Err(mlua::Error::runtime(format!("{}: Invalid equipment type", line(lua))));
            }
            match host.spawn_equipment(at, item, i(2) as i32, n(3) as f32) {
                Some(id) => many(vec![I(i64::from(id)), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        // ---- what is not done here: the original's answers on failure
        "httpGet" => {
            // `sub_1405158B0` (1.15.33): (port, request); the port a number
            // cut to a whole one, the request a string or a number written
            // out (else empty), up to its first NUL; nothing comes back.
            // Only for a port from 1 to 65535 and 1 to 4000 characters, no
            // control one among them.
            arity(lua, a.len(), &[2])?;
            let (port, request) = (cvt64(n(0)), text_bytes(lua, &a[1]));
            if (1..=0xFFFF).contains(&port) && (1..=4000).contains(&request.len()) && !request.iter().any(u8::is_ascii_control) {
                host.http_get(port, request);
            }
            none()
        }
        "getPlaylistPath" | "getAddonPath" => {
            // `sub_1404A86C0` -> host vt+520 `sub_1405B0290`: (name,
            // is_rom); the path, and whether it is not "none".
            arity(lua, a.len(), &[2])?;
            let found = playlist_path(ctx.infos, text_bytes(lua, &a[0]).as_slice(), b(1));
            let ok = found != "none";
            many(vec![texts(lua, &found)?, B(ok)])
        }
        "spawnCharacter" => {
            // `sub_1404B0520` [D]: (matrix [, outfit]). Without the outfit
            // it is `rand() % 11`, drawn before the matrix is read; with it,
            // the number cut by a 64-bit `cvttsd2si` (low 32 bits), read
            // before the matrix, and 0 when above 11 (unsigned). (id, true)
            // or (-1, false).
            let outfit = match a.len() {
                1 => host.rand() % 11,
                2 => match cvt64(n(1)) {
                    o if o > 11 => 0,
                    o => o,
                },
                _ => return Err(wrong_count(lua)),
            };
            let at = matrix_arg(lua, a.first())?;
            match host.spawn_character(at, outfit) {
                Some(id) => many(vec![I(i64::from(id)), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        "spawnAnimal" => {
            // `sub_1404B0770` [D]: (matrix, type, scale); the type cut as
            // `spawnObject` cuts it, the scale `cvtpd2ps` of the number (0
            // when it is none); a type other than 0, 1 or 4 (`type &
            // 0xFFFFFFFA`, or 5) is the Lua error "Invalid animal type".
            arity(lua, a.len(), &[3])?;
            let at = matrix_arg(lua, a.first())?;
            let (kind, scale) = (cvt64(n(1)), n(2) as f32);
            if kind & 0xFFFF_FFFA != 0 || kind == 5 {
                return Err(mlua::Error::runtime(format!("{}: Invalid animal type", line(lua))));
            }
            match host.spawn_animal(at, kind, scale) {
                Some(id) => many(vec![I(i64::from(id)), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        "spawnCreature" => {
            // `sub_1404B0C90` [D]: (matrix, type, scale); without the arid
            // DLC (-1, false) before anything is read; a type from 105 up
            // (unsigned) is "Invalid creature type".
            arity(lua, a.len(), &[3])?;
            if !host.dlc()[1] {
                return many(vec![I(-1), B(false)]);
            }
            let at = matrix_arg(lua, a.first())?;
            let (kind, scale) = (cvt64(n(1)), n(2) as f32);
            if kind >= 105 {
                return Err(mlua::Error::runtime(format!("{}: Invalid creature type", line(lua))));
            }
            match host.spawn_creature(at, kind, scale) {
                Some(id) => many(vec![I(i64::from(id)), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        "reviveCharacter" => {
            arity(lua, a.len(), &[1])?;
            host.revive_character(i(0) as u32);
            none()
        }
        "setCharacterSeated" | "setCreatureSeated" | "setSeated" => {
            // `sub_1404B9420`: (object id, vehicle id, seat name) to vt+584
            // `sub_1405B1C20`, or (object id, vehicle id, x, y, z) to vt+576
            // `sub_1405B2090`; nothing comes back (the error text the host
            // gives is dropped).
            arity(lua, a.len(), &[3, 5])?;
            let key = if a.len() == 3 { ComponentKey::Name(text_bytes(lua, &a[2])) } else { ComponentKey::Voxel([i(2) as i32, i(3) as i32, i(4) as i32]) };
            host.set_character_seated(i(0) as u32, i(1) as u32, key);
            none()
        }
        "getCharacterVehicle" => {
            arity(lua, a.len(), &[1])?;
            match host.character_vehicle(i(0) as u32) {
                Some(vehicle_id) => many(vec![I(i64::from(vehicle_id)), B(true)]),
                None => many(vec![I(0), B(false)]),
            }
        }
        "removeMapID" | "removeMapObject" | "removeMapLine" | "removeMapLabel" | "removePopup" => {
            // `sub_1404B2020` (all four, in this order, to each peer),
            // `sub_1404B2C20` (59), `sub_1404B3BA0` (61), `sub_1404B34A0`
            // (76), `sub_1404B5150` (143): the ui id alone.
            arity(lua, a.len(), &[2])?;
            let to = peer(lua, &a[0]);
            let body = (i(1) as u32).to_le_bytes().to_vec();
            let kinds: &[u32] = match name {
                "removeMapID" => &[59, 76, 143, 61],
                "removeMapObject" => &[59],
                "removeMapLine" => &[61],
                "removeMapLabel" => &[76],
                _ => &[143],
            };
            map_events(host, to, kinds.iter().map(|k| (*k, body.clone())).collect());
            none()
        }
        "addMapObject" => {
            // `sub_1404B2280` -> event 58 (`sub_1401612E0`, serializer
            // `sub_140155A80`): both places at a height of 50; the colour
            // of the four last arguments, each given one above 255 being
            // 255, else (220, 0, 0, 255).
            if a.len() != 13 && a.len() != 17 {
                return Err(wrong_count(lua));
            }
            let mut color = [220u8, 0, 0, 255];
            if a.len() == 17 {
                for (k, c) in color.iter_mut().enumerate() {
                    if !matches!(a[13 + k], Nil) {
                        *c = color_byte(int(lua, &a[13 + k]));
                    }
                }
            }
            let mut w = Bytes::default();
            w.u32(i(2) as u32).u32(i(3) as u32);
            // The places go through an f32.
            let [x, z, local_x, local_z] = [n(4), n(5), n(6), n(7)].map(|v| f64::from(v as f32));
            w.f64(x).f64(50.0).f64(z);
            w.f64(local_x).f64(50.0).f64(local_z);
            w.u32(i(8) as u32).u32(i(9) as u32);
            w.string(&text_bytes(lua, &a[10])).string(&text_bytes(lua, &a[12]));
            w.f32(n(11) as f32).u32(i(1) as u32).raw(&color);
            map_events(host, peer(lua, &a[0]), vec![(58, w.0)]);
            none()
        }
        "addMapLine" => {
            // `sub_1404B3660` -> event 60 (serializer `sub_140155CB0`): the
            // two matrices' places with their heights times 0.0, the width
            // as f32; the colour as for `addMapObject`, each of the four
            // read even when nil (0).
            if a.len() != 5 && a.len() != 9 {
                return Err(wrong_count(lua));
            }
            let start = matrix_arg(lua, a.get(2))?;
            let end = matrix_arg(lua, a.get(3))?;
            let mut color = [220u8, 0, 0, 255];
            if a.len() == 9 {
                for (k, c) in color.iter_mut().enumerate() {
                    *c = color_byte(int(lua, &a[5 + k]));
                }
            }
            let mut w = Bytes::default();
            w.f64(start[12]).f64(start[13] * 0.0).f64(start[14]);
            w.f64(end[12]).f64(end[13] * 0.0).f64(end[14]);
            w.f32(n(4) as f32).u32(i(1) as u32).raw(&color);
            map_events(host, peer(lua, &a[0]), vec![(60, w.0)]);
            none()
        }
        "addMapLabel" => {
            // `sub_1404B2E30` -> event 75 `set_map_label` (serializer
            // `sub_140152310`, its one item `sub_140152210`): the place at
            // a height of 50, the name, the label type, the ui id, the
            // colour (0, 0, 0, 255) or arguments 7 to 10, each read even
            // when nil (0): `sub_140507200` (1.15.33) looks at 14 to 17
            // for the nil, `addMapObject`'s.
            if a.len() != 6 && a.len() != 10 {
                return Err(wrong_count(lua));
            }
            let mut color = [0u8, 0, 0, 255];
            if a.len() == 10 {
                for (k, c) in color.iter_mut().enumerate() {
                    *c = color_byte(int(lua, &a[6 + k]));
                }
            }
            let mut w = Bytes::default();
            w.u16(1);
            let [x, z] = [n(4), n(5)].map(|v| f64::from(v as f32));
            w.f64(x).f64(50.0).f64(z);
            w.string(&text_bytes(lua, &a[3])).u32(i(2) as u32).u32(i(1) as u32).raw(&color);
            map_events(host, peer(lua, &a[0]), vec![(75, w.0)]);
            none()
        }
        "setPopup" | "setPopupScreen" => {
            // `sub_1404B45F0` / `sub_1404B4C30` -> event 142 `set_popup`
            // (`sub_14015CDC0`, serializer `sub_14014F310`): name, shown,
            // in the world, text, x, y, z, render distance (f32), ui id,
            // vehicle and object it hangs on. A screen popup has its two
            // offsets as x and z and nothing else.
            let world = name == "setPopup";
            if world {
                if !(9..=11).contains(&a.len()) {
                    return Err(wrong_count(lua));
                }
            } else {
                arity(lua, a.len(), &[7])?;
            }
            let mut w = Bytes::default();
            w.string(&text_bytes(lua, &a[2])).u8(u8::from(b(3))).u8(u8::from(world)).string(&text_bytes(lua, &a[4]));
            if world {
                w.f32(n(5) as f32).f32(n(6) as f32).f32(n(7) as f32).f32(n(8) as f32);
                w.u32(i(1) as u32).u32(if a.len() > 9 { i(9) as u32 } else { 0 }).u32(if a.len() == 11 { i(10) as u32 } else { 0 });
            } else {
                w.f32(n(5) as f32).f32(0.0).f32(n(6) as f32).f32(0.0).u32(i(1) as u32).u32(0).u32(0);
            }
            map_events(host, peer(lua, &a[0]), vec![(142, w.0)]);
            none()
        }
        "getFishData" => {
            // `sub_1404C26F0` -> host vt+1192 `sub_1405B6860`: every kind,
            // keyed by its resource type.
            arity(lua, a.len(), &[0])?;
            let table = lua.create_table()?;
            for kind in host.fish_kinds() {
                let entry = lua.create_table()?;
                entry.set("name", texts(lua, &kind.name)?)?;
                entry.set("price", N(f64::from(kind.price)))?;
                entry.set("resource_type", I(i64::from(kind.resource_type)))?;
                entry.set("equipment_type", I(i64::from(kind.equipment_type)))?;
                entry.set("is_net_catchable", I(i64::from(kind.net_catchable)))?;
                table.raw_set(I(i64::from(kind.resource_type)), entry)?;
            }
            many(vec![Value::Table(table)])
        }
        "getFishHotspots" => {
            // `sub_1404C2850` -> vt+1200 `sub_1405B6BB0` -> `sub_140499BC0`:
            // {x, y, z, resource_type, r}, all floats.
            arity(lua, a.len(), &[0])?;
            let table = lua.create_table()?;
            for (k, spot) in host.fish_hotspots().iter().enumerate() {
                let entry = lua.create_table()?;
                entry.set("x", N(spot.at[0]))?;
                entry.set("y", N(spot.at[1]))?;
                entry.set("z", N(spot.at[2]))?;
                entry.set("resource_type", N(f64::from(spot.resource_type as i32)))?;
                entry.set("r", N(f64::from(spot.radius)))?;
                table.raw_set(k + 1, entry)?;
            }
            many(vec![Value::Table(table)])
        }
        "getVolcanos" => {
            // `sub_140503390` (1.15.33) -> vt+472 `sub_1405F9EF0`: no
            // argument; by the name of its tile, each {x, y, z, tile_x,
            // tile_z}, the place as floats, the tile as integers.
            arity(lua, a.len(), &[0])?;
            let table = lua.create_table()?;
            for volcano in host.volcanos() {
                let entry = lua.create_table()?;
                entry.set("x", N(volcano.at[0]))?;
                entry.set("y", N(volcano.at[1]))?;
                entry.set("z", N(volcano.at[2]))?;
                entry.set("tile_x", I(i64::from(volcano.tile.0)))?;
                entry.set("tile_z", I(i64::from(volcano.tile.1)))?;
                table.raw_set(texts(lua, &volcano.tile_name)?, entry)?;
            }
            many(vec![Value::Table(table)])
        }
        "pathfindOcean" | "pathfind" => {
            // `sub_1404FB5E0` / `sub_1404FBA70` (1.15.33) -> vt+1184
            // `sub_140606F20`: (matrix, matrix [, required tags, avoided
            // tags]), the tags cut at every "," with the empty ones kept
            // (`sub_1400DFD10`); the ocean one asks for `ocean_path` alone.
            // The list {{x = , z = }, ...}, floats.
            let ocean = name == "pathfindOcean";
            arity(lua, a.len(), if ocean { &[2] } else { &[4] })?;
            let xz = |m: Matrix| [m[12] as f32, m[14] as f32];
            let from = xz(matrix_arg(lua, a.first())?);
            let to = xz(matrix_arg(lua, a.get(1))?);
            let tags = |k: usize| String::from_utf8_lossy(&text_bytes(lua, &a[k])).split(',').map(str::to_owned).collect::<Vec<_>>();
            let (required, avoided) = if ocean { (vec!["ocean_path".to_owned()], Vec::new()) } else { (tags(2), tags(3)) };
            let list = lua.create_table()?;
            for (k, [x, z]) in host.path(from, to, &required, &avoided).into_iter().enumerate() {
                let entry = lua.create_table()?;
                entry.set("x", N(f64::from(x)))?;
                entry.set("z", N(f64::from(z)))?;
                list.raw_set(k + 1, entry)?;
            }
            many(vec![Value::Table(list)])
        }
        "spawnMissionLocation" | "spawnAddonLocation" => {
            // `sub_1404B5360` -> host vt+368 `sub_1405AEEB0`: (matrix,
            // addon index, location index), the two indices read as
            // numbers and cut to whole ones; (the placement, true) or
            // (identity, false).
            arity(lua, a.len(), &[3])?;
            let at = matrix_arg(lua, a.first())?;
            let (addon, location) = (place(1), place(2));
            match spawn_location(host, ctx, addon, location, at) {
                Some(placed) => many(vec![matrix_value(lua, &placed)?, B(true)]),
                None => many(vec![matrix_value(lua, &IDENTITY)?, B(false)]),
            }
        }
        "spawnThisPlaylistMissionLocation" | "spawnThisAddonLocation" | "spawnNamedAddonLocation" => {
            // `sub_1404B59E0` -> host vt+1144 `sub_1405AD230`: the
            // location of this addon with that exact name, at the matrix
            // given or else the identity (its tile), as vt+368.
            arity_range(lua, a.len(), 1, 2)?;
            let wanted = text_bytes(lua, &a[0]);
            let at = if a.len() == 2 { matrix_arg(lua, a.get(1))? } else { IDENTITY };
            let location = ctx.infos.get(ctx.index).and_then(|info| info.locations.iter().position(|l| l.name.as_bytes() == wanted.as_slice()));
            let spawned = location.and_then(|location| spawn_location(host, ctx, ctx.index, location, at));
            many(vec![B(spawned.is_some())])
        }
        "spawnMissionComponent" | "spawnAddonComponent" => {
            // `sub_1404B5D70` -> host vt+360 `sub_1405AE120`: (matrix,
            // addon, location, component [, parent vehicle id]).
            arity_range(lua, a.len(), 4, 5)?;
            let at = matrix_arg(lua, a.first())?;
            let (addon, location, index) = (i(1) as u32 as usize, i(2) as u32 as usize, i(3) as u32 as usize);
            let parent = if a.len() == 5 { i(4) as u32 } else { 0 };
            let Some(info) = ctx.infos.get(addon) else { return many(vec![Nil, B(false)]) };
            let Some(location) = info.locations.get(location) else { return many(vec![Nil, B(false)]) };
            let Some(component) = location.components.get(index) else { return many(vec![Nil, B(false)]) };
            let Some(placed) = placement(host, location, at) else { return many(vec![Nil, B(false)]) };
            // A creature needs the arid DLC (`BYTE2/HIBYTE(dword_140ABF3A8)`).
            if component.kind == 12 && !host.dlc()[1] {
                return many(vec![Nil, B(false)]);
            }
            let at = component.placed(placed, |x, z| host.ocean_floor([x, 0.0, z]));
            let spawn = ComponentSpawn { addon, component, at, vehicle_file: vehicle_file(info, component), parent_vehicle: parent };
            let Some(spawned) = host.spawn_component(&spawn) else { return many(vec![Nil, B(false)]) };
            many(vec![Value::Table(spawned_table(lua, component, &placed, &spawned)?), B(true)])
        }
        "spawnFire" => {
            // `sub_1404AF510`: the matrix, size, magnitude, lit, explosive,
            // the parent vehicle (truncated) and the explosion's
            // magnitude, numbers that are none being 0.
            arity(lua, a.len(), &[7])?;
            let at = matrix_arg(lua, a.first())?;
            match host.spawn_fire(&at, n(1) as f32, n(2) as f32, b(3), b(4), cvt64(n(5)), n(6) as f32) {
                Some(id) => many(vec![I(id), B(true)]),
                None => many(vec![I(-1), B(false)]),
            }
        }
        "setFireData" => {
            // `sub_1404B6F80`: the id, lit, explosive.
            arity(lua, a.len(), &[3])?;
            host.set_fire_data(i(0) as u32, b(1), b(2));
            none()
        }
        "pressVehicleButton" => {
            // `sub_1404B9AD0` -> vt+960 `sub_1405B0680`: the button of
            // that custom name, pressed for six ticks.
            arity(lua, a.len(), &[2])?;
            host.set_vehicle_component(i(0) as u32, ComponentKey::Name(text_bytes(lua, &a[1])), VehicleSet::Press);
            none()
        }
        "setGameSetting" => {
            // `sub_1404B8230`: (name, value); the value both as a boolean
            // and as a whole number (0 when it is none).
            arity(lua, a.len(), &[2])?;
            host.set_game_setting(&text_bytes(lua, &a[0]), b(1), i(1) as i32);
            none()
        }
        "setOilSpill" => {
            // `sub_140501D80` (1.15.33) -> vt+624 `sub_140605740`.
            arity(lua, a.len(), &[2])?;
            let at = position(&matrix_arg(lua, a.first())?);
            host.set_oil_spill(at, n(1) as f32);
            none()
        }
        "addDamage" => {
            // `sub_1404B8C00`: (vehicle_id, amount, voxel x, y, z [, radius]);
            // the amount kept within -100 and 100 (no number is -100) times
            // 800, the radius `min(|amount| / 2000, 4)` unless given; the
            // host's vt+512 (`sub_1405AFE10`) answers.
            arity_range(lua, a.len(), 5, 6)?;
            let amount = add_damage_amount(n(1) as f32);
            let radius = if a.len() == 5 { (amount.abs() / 2000.0).min(4.0) } else { n(5) as f32 };
            let voxel = [i(2) as i32, i(3) as i32, i(4) as i32];
            many(vec![B(host.add_damage(i(0) as u32, amount, radius, voxel))])
        }
        "getOceanTransform" => {
            // `sub_1404C16D0` -> vt+648 `sub_1405B0E20`: a random free cell
            // (`sub_140483620`) between the two distances (f32) of the
            // matrix's place, at a height of 0; else the identity, false.
            arity(lua, a.len(), &[3])?;
            let at = position(&matrix_arg(lua, a.first())?);
            match host.random_free_cell(at, n(1) as f32, n(2) as f32) {
                Some(cell) => many(vec![matrix_value(lua, &translation(cell))?, B(true)]),
                None => many(vec![matrix_value(lua, &IDENTITY)?, B(false)]),
            }
        }
        "getTileTransform" => {
            arity_range(lua, a.len(), 2, 3)?;
            let at = position(&matrix_arg(lua, a.first())?);
            let range = if a.len() == 3 { n(2) as f32 } else { 50_000.0 };
            match host.tile_transform(at, &t(1), range) {
                Some(tile) => many(vec![matrix_value(lua, &translation(tile))?, B(true)]),
                None => many(vec![matrix_value(lua, &IDENTITY)?, B(false)]),
            }
        }
        "getDateValue" => {
            arity(lua, a.len(), &[0])?;
            many(vec![I(i64::from(host.game_date_value()))])
        }
        "getDate" => {
            arity(lua, a.len(), &[0])?;
            let (day, month, year) = host.game_date();
            many(vec![I(i64::from(day)), I(i64::from(month)), I(i64::from(year))])
        }
        "getWeather" => {
            arity(lua, a.len(), &[1])?;
            let at = position(&matrix_arg(lua, a.first())?);
            let [fog, rain, snow, wind, temp] = host.addon_weather(at);
            let table = lua.create_table()?;
            for (key, value) in [("fog", fog), ("rain", rain), ("snow", snow), ("wind", wind), ("temp", temp)] {
                table.set(key, value)?;
            }
            many(vec![Value::Table(table)])
        }
        "getOceanFloor" => {
            arity(lua, a.len(), &[1])?;
            let at = position(&matrix_arg(lua, a.first())?);
            many(vec![N(f64::from(host.ocean_floor(at).unwrap_or(0.0)))])
        }
        "getOilSpill" => {
            // `sub_140501BF0` (1.15.33) -> vt+640 `sub_140605700`.
            arity(lua, a.len(), &[1])?;
            let at = position(&matrix_arg(lua, a.first())?);
            many(vec![N(f64::from(host.oil_spill(at)))])
        }
        "spawnVehicleRope" => {
            // `sub_14050E0E0` (1.15.33) -> vt+944 `sub_140609990`: (vehicle,
            // x, y, z, vehicle, x, y, z, length, type); nothing comes back.
            arity(lua, a.len(), &[10])?;
            let voxel = |k: usize| [i(k) as i32, i(k + 1) as i32, i(k + 2) as i32];
            host.spawn_vehicle_rope((i(0) as u32, voxel(1)), (i(4) as u32, voxel(5)), n(8) as f32, i(9) as u32);
            none()
        }
        "setVehicleSeat" => {
            // `sub_14050E490` (1.15.33) -> vt+696 `sub_140606AA0` by name,
            // vt+688 `sub_140606CC0` by voxel: (id, name | x, y, z, four
            // axes, six buttons, trigger); nothing comes back.
            arity(lua, a.len(), &[13, 15])?;
            let (key, first) = component_key(lua, a, a.len() == 15);
            let controls = SeatControls {
                axes: std::array::from_fn(|k| n(first + k) as f32),
                buttons: std::array::from_fn(|k| b(first + 4 + k)),
                trigger: b(first + 10),
            };
            host.set_vehicle_seat(i(0) as u32, key, controls);
            none()
        }
        "setVehicleKeypad" => {
            // `sub_1404BB710` [D]: (id, name, value [, value2]) or (id, x,
            // y, z, value [, value2]); value2 0 when not given.
            arity_range(lua, a.len(), 3, 6)?;
            let by_voxel = a.len() >= 5;
            let (key, first) = component_key(lua, a, by_voxel);
            let value2 = if a.len() == first + 2 { n(first + 1) as f32 } else { 0.0 };
            host.set_vehicle_component(i(0) as u32, key, VehicleSet::Keypad(n(first) as f32, value2));
            none()
        }
        "setVehicleTank" | "setVehicleHopper" => {
            // `sub_1404BC230` / `sub_1404BCA40`: (id, name | x, y, z,
            // amount, type).
            arity(lua, a.len(), &[4, 6])?;
            let (key, first) = component_key(lua, a, a.len() == 6);
            let (amount, kind) = (n(first) as f32, i(first + 1) as u32);
            let set = if name == "setVehicleTank" { VehicleSet::Tank(amount, kind) } else { VehicleSet::Hopper(amount, kind) };
            host.set_vehicle_component(i(0) as u32, key, set);
            none()
        }
        "setVehicleBattery" | "setVehicleWeapon" => {
            // `sub_1404BD250` / `sub_1404BD9E0`: (id, name | x, y, z,
            // value).
            arity(lua, a.len(), &[3, 5])?;
            let (key, first) = component_key(lua, a, a.len() == 5);
            let set = if name == "setVehicleBattery" { VehicleSet::Battery(n(first) as f32) } else { VehicleSet::Weapon(n(first) as f32) };
            host.set_vehicle_component(i(0) as u32, key, set);
            none()
        }
        "getVehicleSeat" | "getVehicleButton" | "getVehicleSign" | "getVehicleDial" | "getVehicleTank" | "getVehicleBattery"
        | "getVehicleHopper" | "getVehicleWeapon" | "getVehicleRopeHook" => {
            // `sub_1404BAC60`, `sub_1404BB380`, `sub_1404BBEA0`,
            // `sub_1404BC6B0`, `sub_1404BD650`, `sub_1404BCEC0`,
            // `sub_1404BDDE0`, `sub_1404BAFF0` (host vt+840 / vt+832
            // `sub_1405B3D80` / `sub_1405B3EB0`, the list `L+1008`), and the
            // button's `sub_14050ECA0` of 1.15.33 (vt+720 / vt+728, `L+816`):
            // (id, name) or (id, x, y, z); the class's table, true, or nil,
            // false.
            arity(lua, a.len(), &[2, 4])?;
            let list = match name {
                "getVehicleSeat" => ComponentList::Seat,
                "getVehicleButton" => ComponentList::Button,
                "getVehicleSign" => ComponentList::Sign,
                "getVehicleDial" => ComponentList::Dial,
                "getVehicleTank" => ComponentList::Tank,
                "getVehicleBattery" => ComponentList::Battery,
                "getVehicleHopper" => ComponentList::Hopper,
                "getVehicleRopeHook" => ComponentList::RopeHook,
                _ => ComponentList::Weapon,
            };
            let (key, _) = component_key(lua, a, a.len() == 4);
            match host.vehicle_component(i(0) as u32, list, key) {
                Some(data) => many(vec![Value::Table(component_data_table(lua, &data)?), B(true)]),
                None => many(vec![Nil, B(false)]),
            }
        }
        "cancelGerstner" => {
            arity(lua, a.len(), &[0])?;
            host.cancel_special_wave();
            none()
        }
        "clearOilSpill" => {
            // `sub_140501F30` (1.15.33) -> vt+632 `sub_140605780`.
            arity(lua, a.len(), &[0])?;
            host.clear_oil_spill();
            none()
        }
        // `sub_1404AE730` / `sub_1404AE910`: a matrix, a number (0 when it
        // is none).
        "spawnTsunami" | "spawnWhirlpool" => {
            arity(lua, a.len(), &[2])?;
            let at = matrix_arg(lua, a.first())?;
            many(vec![B(host.spawn_special_wave(name == "spawnWhirlpool", &at, n(1) as f32))])
        }
        "spawnTornado" => {
            arity(lua, a.len(), &[1])?;
            let at = matrix_arg(lua, a.first())?;
            many(vec![B(host.spawn_tornado(&at))])
        }
        "spawnVolcano" => {
            // `sub_1405031E0` (1.15.33) -> vt+464 `sub_1405F9AD0`.
            arity(lua, a.len(), &[1])?;
            let at = matrix_arg(lua, a.first())?;
            many(vec![B(host.spawn_volcano(&at))])
        }
        // `sub_1404AF310` / `sub_1404AF110`: a matrix, a number, whether
        // it may raise a tsunami where it falls into the sea.
        "spawnMeteor" | "spawnMeteorShower" => {
            arity(lua, a.len(), &[3])?;
            let at = matrix_arg(lua, a.first())?;
            many(vec![B(host.spawn_meteor(name == "spawnMeteorShower", &at, n(1) as f32, b(2)))])
        }
        _ => none(),
    }
}

/// `sub_1405B0290`: of every addon, the last piece of its path after the
/// last "/" is compared with `name`, and its store with `is_rom` (store 1
/// is the rom); the last that matches gives its path - as it is for store
/// 4, else through `sub_1400D5A80` (0 "system/", 1 and 5 "rom/", 2 and 3
/// as it is; any other store leaves "none") - with "\" made "/". "none"
/// when none matches.
fn playlist_path(infos: &[AddonInfo], name: &[u8], is_rom: bool) -> String {
    let mut found = "none".to_owned();
    for info in infos {
        let last = info.path.rsplit('/').next().unwrap_or("");
        if is_rom != (info.file_store == 1) || last.as_bytes() != name {
            continue;
        }
        let path = &info.path;
        found = match info.file_store {
            4 => path.clone(),
            0 => format!("system/{path}").replace('\\', "/"),
            // Store 5 also takes the copy in a mod's folder when there is
            // one (`sub_1400D5730`); this server has no mods.
            1 | 5 => format!("rom/{path}").replace('\\', "/"),
            2 | 3 => path.replace('\\', "/"),
            _ => found.replace('\\', "/"),
        };
    }
    found
}

/// The world box of a box in a frame (`sub_1400D74B0`): the eight
/// corners through the matrix, then their least and greatest x, y, z.
pub fn world_box(m: &Matrix, b: [f64; 6]) -> [f64; 6] {
    let mut out = [f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for k in 0..8 {
        let x = if k & 1 == 0 { b[0] } else { b[3] };
        let y = if k & 2 == 0 { b[1] } else { b[4] };
        let z = if k & 4 == 0 { b[2] } else { b[5] };
        let p = [
            x * m[0] + y * m[4] + z * m[8] + m[12],
            y * m[5] + x * m[1] + z * m[9] + m[13],
            y * m[6] + x * m[2] + z * m[10] + m[14],
        ];
        for axis in 0..3 {
            out[axis] = out[axis].min(p[axis]);
            out[axis + 3] = out[axis + 3].max(p[axis]);
        }
    }
    out
}

/// Where a location goes (`sub_1405AE120` and `sub_1405AEEB0` before
/// their components): a matrix that is not the identity as it is; else the
/// location's tile - the nearest of its file within 50 km of the origin
/// (150 km for a "track", from x = 200 km for the moon with the space DLC,
/// from z = 114 km for the northern ones, none for "arid" without the arid
/// DLC) - and for a location in open sea or on "arctic_ocean" a random free
/// cell within 8 km of the origin or of (0, 0, 114 km).
fn placement(host: &mut dyn Host, location: &crate::playlist::Location, at: Matrix) -> Option<Matrix> {
    if at != IDENTITY {
        return Some(at);
    }
    let tile = location.tile.as_str();
    if tile.is_empty() {
        return host.random_free_cell([0.0; 3], 0.0, 8000.0).map(translation);
    }
    if tile == "arctic_ocean" {
        return host.random_free_cell([0.0, 0.0, crate::playlist::NORTH], 0.0, 8000.0).map(translation);
    }
    let dlc = host.dlc();
    if tile.contains("arid") && !dlc[1] {
        return None;
    }
    let mut from = [0.0; 3];
    if tile.contains("moon") {
        if !dlc[2] {
            return None;
        }
        from[0] = 200_000.0;
    }
    if crate::playlist::northern(tile) {
        from = [0.0, 0.0, crate::playlist::NORTH];
    }
    let range = if tile.contains("track") { 150_000.0 } else { 50_000.0 };
    host.tile_transform(from, tile, range).map(translation)
}

/// A vehicle component's file (`sub_1405AE120`: the addon's path, "/",
/// `vehicle_<id>.xml`).
pub fn vehicle_file(info: &AddonInfo, component: &crate::playlist::Component) -> Option<std::path::PathBuf> {
    if component.kind != 3 {
        return None;
    }
    info.folder.as_ref().map(|folder| folder.join(format!("vehicle_{}.xml", component.id)))
}

/// `server.spawnAddonLocation` (host vt+368 `sub_1405AEEB0`): every
/// component of the location at the placement times its spawn transform
/// (creatures only with the arid DLC, `sub_1401931A0`), then the zones,
/// fires and buttons (types 0, 5, 7, 10) whose `vehicle_parent_id` names a
/// vehicle component of the location fixed to the first vehicle it made.
/// The placement, when the location could be placed.
fn spawn_location(host: &mut dyn Host, ctx: &mut Ctx, addon: usize, location: usize, at: Matrix) -> Option<Matrix> {
    let infos = ctx.infos;
    let info = infos.get(addon)?;
    let location = info.locations.get(location)?;
    let placed = placement(host, location, at)?;
    let mut vehicles: Vec<(u32, u32)> = Vec::new();
    let mut fixed: Vec<(&crate::playlist::Component, u32)> = Vec::new();
    for component in &location.components {
        if component.kind == 12 && !host.dlc()[1] {
            continue;
        }
        let spawn = ComponentSpawn {
            addon,
            component,
            at: component.placed(multiply(&placed, &component.transform_f64()), |x, z| host.ocean_floor([x, 0.0, z])),
            vehicle_file: vehicle_file(info, component),
            parent_vehicle: 0,
        };
        let spawned = host.spawn_component(&spawn);
        call_at_once(host, ctx);
        if component.kind == 3 {
            if let Some(first) = spawned.as_ref().and_then(|s| s.vehicle_ids.first()) {
                vehicles.push((component.id, *first));
            }
        }
        if matches!(component.kind, 0 | 5 | 7 | 10) && component.vehicle_parent_id != 0 {
            if let Some(spawned) = &spawned {
                fixed.push((component, spawned.id));
            }
        }
    }
    for (component, object) in fixed {
        if let Some((_, vehicle)) = vehicles.iter().find(|(id, _)| *id == component.vehicle_parent_id) {
            host.fix_to_vehicle(component.id, component.kind, object, *vehicle);
        }
    }
    Some(placed)
}

/// The component a vehicle setter or getter names - a custom name (the
/// second argument), or a voxel (the second to fourth) - and where the
/// arguments after it begin.
fn component_key(lua: &Lua, a: &[Value], by_voxel: bool) -> (ComponentKey, usize) {
    let int = |k: usize| a.get(k).map_or(0, |v| int(lua, v)) as i32;
    if by_voxel {
        (ComponentKey::Voxel([int(1), int(2), int(3)]), 4)
    } else {
        (ComponentKey::Name(a.get(1).map_or_else(Vec::new, |v| text_bytes(lua, v))), 2)
    }
}

/// A getter's table: `name`, `pos` {x, y, z} as floats (`sub_14023D850`),
/// then the class's own keys.
fn component_data_table(lua: &Lua, data: &ComponentData) -> mlua::Result<Table> {
    let table = lua.create_table()?;
    table.set("name", texts(lua, &data.name)?)?;
    let pos = lua.create_table()?;
    pos.set("x", Value::Number(f64::from(data.position[0])))?;
    pos.set("y", Value::Number(f64::from(data.position[1])))?;
    pos.set("z", Value::Number(f64::from(data.position[2])))?;
    table.set("pos", pos)?;
    match &data.values {
        ComponentValues::Seat { seated_id, seated_peer_id } => {
            table.set("seated_id", Value::Integer(i64::from(*seated_id)))?;
            table.set("seated_peer_id", Value::Integer(seated_peer_id.map_or(-1, i64::from)))?;
        }
        ComponentValues::Sign => {}
        ComponentValues::Dial(value, value2) => {
            table.set("value", Value::Number(f64::from(*value)))?;
            table.set("value2", Value::Number(f64::from(*value2)))?;
        }
        ComponentValues::Tank { value, values, capacity, fluid_type } => {
            table.set("value", Value::Number(f64::from(*value)))?;
            let each = lua.create_table()?;
            for (k, v) in values.iter().enumerate() {
                each.raw_set(k as i64, Value::Number(f64::from(*v)))?;
            }
            table.set("values", each)?;
            table.set("capacity", Value::Number(f64::from(*capacity)))?;
            // Pushed as a double (`sub_140360870`, 1.15.33).
            table.set("fluid_type", Value::Number(f64::from(*fluid_type as i32)))?;
        }
        ComponentValues::Battery(charge) => table.set("charge", Value::Number(f64::from(*charge)))?,
        ComponentValues::Hopper(Some((counts, capacity))) => {
            let each = lua.create_table()?;
            for (k, v) in counts.iter().enumerate() {
                each.raw_set(k as i64, Value::Number(f64::from(*v)))?;
            }
            table.set("values", each)?;
            table.set("capacity", Value::Number(f64::from(*capacity)))?;
        }
        ComponentValues::Hopper(None) => {}
        ComponentValues::Weapon(ammo, capacity) => {
            table.set("ammo", Value::Number(f64::from(*ammo as i32)))?;
            table.set("capacity", Value::Number(f64::from(*capacity as i32)))?;
        }
        ComponentValues::Button(VehicleButtonValue::On(on)) => table.set("on", *on)?,
        ComponentValues::Button(VehicleButtonValue::Value(value)) => table.set("value", Value::Number(f64::from(*value)))?,
        ComponentValues::Button(VehicleButtonValue::Values(value, value2)) => {
            table.set("value", Value::Number(f64::from(*value)))?;
            table.set("value2", Value::Number(f64::from(*value2)))?;
        }
        ComponentValues::Plain => {}
    }
    Ok(table)
}

/// The table of `server.getVehicleComponents` (`sub_1405AAE20`), its keys
/// set in the original's order: `voxels` (an integer), `components` with
/// its nine lists (each `{[1] = .., [2] = ..}` of the components' own
/// tables), `characters` (key `k` for the `k`-th occupied seat, an id of
/// -1 left out), `mass` (a float).
fn vehicle_components_table(lua: &Lua, data: &VehicleComponents) -> mlua::Result<Table> {
    let table = lua.create_table()?;
    table.set("voxels", Value::Integer(i64::from(data.voxels)))?;
    let components = lua.create_table()?;
    for (key, list) in [
        ("signs", &data.signs),
        ("buttons", &data.buttons),
        ("seats", &data.seats),
        ("dials", &data.dials),
        ("tanks", &data.tanks),
        ("batteries", &data.batteries),
        ("hoppers", &data.hoppers),
        ("guns", &data.guns),
        ("rope_hooks", &data.rope_hooks),
    ] {
        let each = lua.create_table()?;
        for (k, component) in list.iter().enumerate() {
            each.set(Value::Integer(k as i64 + 1), component_data_table(lua, component)?)?;
        }
        components.set(key, each)?;
    }
    table.set("components", components)?;
    let characters = lua.create_table()?;
    for (k, id) in data.characters.iter().enumerate() {
        if *id != u32::MAX {
            characters.set(Value::Integer(k as i64 + 1), Value::Integer(i64::from(*id)))?;
        }
    }
    table.set("characters", characters)?;
    table.set("mass", Value::Number(f64::from(data.mass)))?;
    Ok(table)
}

/// What `server.spawnVehicle` and `server.spawnAddonVehicle` give (v1.15.33
/// `sub_1404FE260`, `sub_1404FDE40`): the first vehicle's id, true, the ids
/// of all of them (floats, unlike the first), the group's id; or -1, false,
/// nil, -1.
fn spawned_vehicles(lua: &Lua, spawned: Option<(Vec<u32>, u32)>) -> mlua::Result<MultiValue> {
    let values = match spawned {
        Some((ids, group)) if !ids.is_empty() => {
            let list = lua.create_sequence_from(ids.iter().map(|id| f64::from(*id)))?;
            vec![Value::Integer(i64::from(ids[0])), Value::Boolean(true), Value::Table(list), Value::Integer(i64::from(group))]
        }
        _ => vec![Value::Integer(-1), Value::Boolean(false), Value::Nil, Value::Integer(-1)],
    };
    Ok(MultiValue::from_vec(values))
}

/// The table `server.spawnAddonComponent` gives (`sub_1405AE120`), in its
/// order: tags_full, tags, display_name, type, transform (the placement,
/// not moved by the component's own), id, object_id (both the record's id:
/// a vehicle's first vehicle, else the object), group_id, vehicle_ids.
fn spawned_table(lua: &Lua, component: &crate::playlist::Component, at: &Matrix, spawned: &SpawnedComponent) -> mlua::Result<Table> {
    let table = lua.create_table()?;
    table.set("tags_full", texts(lua, &component.name)?)?;
    let tags = lua.create_table()?;
    for (k, tag) in component.tags().into_iter().enumerate() {
        tags.raw_set(k + 1, texts(lua, tag)?)?;
    }
    table.set("tags", tags)?;
    table.set("display_name", texts(lua, &component.display_name)?)?;
    table.set("type", texts(lua, crate::playlist::component_type_name(component.kind))?)?;
    table.set("transform", matrix_value(lua, at)?)?;
    table.set("id", Value::Integer(i64::from(spawned.id)))?;
    table.set("object_id", Value::Integer(i64::from(spawned.id)))?;
    table.set("group_id", Value::Integer(i64::from(spawned.group_id)))?;
    let ids = lua.create_table()?;
    for (k, id) in spawned.vehicle_ids.iter().enumerate() {
        ids.raw_set(k + 1, Value::Integer(i64::from(*id)))?;
    }
    table.set("vehicle_ids", ids)?;
    Ok(table)
}

/// The bytes of an event as the original's serializers write them, little
/// endian; a text is its length in 16 bits and its bytes (`sub_1400DA960`).
#[derive(Default)]
struct Bytes(Vec<u8>);

impl Bytes {
    fn u8(&mut self, v: u8) -> &mut Self {
        self.0.push(v);
        self
    }
    fn u16(&mut self, v: u16) -> &mut Self {
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    fn u32(&mut self, v: u32) -> &mut Self {
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    fn f32(&mut self, v: f32) -> &mut Self {
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    fn f64(&mut self, v: f64) -> &mut Self {
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    fn raw(&mut self, v: &[u8]) -> &mut Self {
        self.0.extend_from_slice(v);
        self
    }
    fn string(&mut self, v: &[u8]) -> &mut Self {
        self.u16(v.len() as u16).raw(v)
    }
}

/// A colour component as the map functions read it: the low 32 bits
/// compared unsigned, above 255 is 255, else its low byte.
fn color_byte(v: i64) -> u8 {
    let low = v as u32;
    if low > 255 {
        255
    } else {
        low as u8
    }
}

fn map_events(host: &mut dyn Host, to: Option<u16>, events: Vec<(u32, Vec<u8>)>) {
    for (type_id, body) in events {
        host.tell_item(to, type_id, body);
    }
}

/// The original keeps what scripts put somewhere between these heights.
/// (`maxsd` and `minsd`: what is no number is at the least one.)
fn clamp_height(y: f64) -> f64 {
    y.max(-10_000.0).min(20_000.0)
}

/// Whether the place of `point` is in the box `size` wide around `area`
/// (`sub_1406008B0` of v1.15.33): brought into its frame by the inverse of
/// the matrix, so that one that scales makes the box larger.
fn in_box(point: &Matrix, area: &Matrix, size: [f64; 3]) -> bool {
    let inv = invert(area);
    let [x, y, z] = position(point);
    let at = [
        y * inv[4] + x * inv[0] + z * inv[8] + inv[12],
        x * inv[1] + y * inv[5] + z * inv[9] + inv[13],
        x * inv[2] + y * inv[6] + z * inv[10] + inv[14],
    ];
    (0..3).all(|axis| at[axis] >= size[axis] * -0.5 && size[axis] * 0.5 >= at[axis])
}

/// Where the map of space shows a place (`sub_1402441B0` of v1.15.33), as
/// f32: above 128 km what is round (100 km, 128 km) is rolled out, on the
/// moon's grid it is mirrored; else it is where it is.
fn astro_place([x, y, z]: [f64; 3]) -> [f32; 3] {
    if y > 128_000.0 {
        let (dx, dy) = (x as f32 - 100_000.0, y as f32 - 128_000.0);
        let r = (dy * dy + dx * dx).sqrt();
        // The angle to (-1, 0), whose sign is dropped (`sub_1400D8B70`).
        let dot = (dy / r) * 0.0 + (dx / r) * -1.0;
        let dot = if dot > -1.0 { dot.min(1.0) } else { -1.0 };
        [100_000.0 - r, (dot.acos().abs() / std::f32::consts::PI) * 314_159.28 + 128_000.0, z as f32]
    } else if x > 156_000.0 {
        [(200_000.0 - x) as f32, (570_159.25 - y) as f32, z as f32]
    } else {
        [x as f32, y as f32, z as f32]
    }
}

// ---------------------------------------------------------------------
// `matrix`

pub(crate) fn matrix_library(lua: &Lua) -> mlua::Result<Table> {
    let m = lua.create_table()?;
    m.set(
        "multiply",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[2])?;
            let (a, b) = (matrix_arg(lua, args.front())?, matrix_arg(lua, args.get(1))?);
            matrix_value(lua, &multiply(&a, &b))
        })?,
    )?;
    m.set(
        "multiplyXYZW",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[5])?;
            let m = matrix_arg(lua, args.front())?;
            let v: [f64; 4] = std::array::from_fn(|k| f64::from(num(lua, &args[k + 1]) as f32));
            let out: Vec<Value> =
                (0..4).map(|i| Value::Number(((v[1] * m[4 + i] + v[0] * m[i]) + v[2] * m[8 + i]) + v[3] * m[12 + i])).collect();
            many(out)
        })?,
    )?;
    m.set(
        "invert",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[1])?;
            matrix_value(lua, &invert(&matrix_arg(lua, args.front())?))
        })?,
    )?;
    m.set(
        "transpose",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[1])?;
            let a = matrix_arg(lua, args.front())?;
            matrix_value(lua, &std::array::from_fn(|k| a[4 * (k % 4) + k / 4]))
        })?,
    )?;
    m.set(
        "identity",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[0])?;
            matrix_value(lua, &IDENTITY)
        })?,
    )?;
    for (name, axis) in [("rotationX", 0), ("rotationY", 1), ("rotationZ", 2)] {
        m.set(
            name,
            lua.create_function(move |lua, args: MultiValue| {
                arity(lua, args.len(), &[1])?;
                matrix_value(lua, &rotation(axis, num(lua, &args[0])))
            })?,
        )?;
    }
    m.set(
        "translation",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[3])?;
            matrix_value(lua, &translation([num(lua, &args[0]), num(lua, &args[1]), num(lua, &args[2])]))
        })?,
    )?;
    m.set(
        "position",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[1])?;
            let [x, y, z] = position(&matrix_arg(lua, args.front())?);
            many(vec![Value::Number(x), Value::Number(y), Value::Number(z)])
        })?,
    )?;
    m.set(
        "distance",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[2])?;
            let (a, b) = (matrix_arg(lua, args.front())?, matrix_arg(lua, args.get(1))?);
            let d = [b[12] - a[12], b[13] - a[13], b[14] - a[14]];
            Ok(Value::Number(((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2]).sqrt()))
        })?,
    )?;
    m.set(
        "rotationToFaceXZ",
        lua.create_function(|lua, args: MultiValue| {
            arity(lua, args.len(), &[2])?;
            matrix_value(lua, &rotation(1, f64::from(face_xz(num(lua, &args[0]) as f32, num(lua, &args[1]) as f32))))
        })?,
    )?;
    Ok(m)
}

/// The zones that are fixed to a vehicle.
fn fixed_zones(host: &dyn Host) -> Vec<usize> {
    host.zones().iter().enumerate().filter(|(_, z)| z.parent_vehicle_id != 0).map(|(k, _)| k).collect()
}

/// `matrix.multiply`, in the original's order of operations.
pub fn multiply(a: &Matrix, b: &Matrix) -> Matrix {
    std::array::from_fn(|k| {
        let (r, c) = (k / 4, k % 4);
        ((a[c] * b[4 * r] + a[4 + c] * b[4 * r + 1]) + a[8 + c] * b[4 * r + 2]) + a[12 + c] * b[4 * r + 3]
    })
}

/// `matrix.invert`: cofactors, as the original (`sub_1400CBE20`), which
/// never looks whether there is an inverse.
pub fn invert(m: &Matrix) -> Matrix {
    let x = |i: usize, j: usize, k: usize, l: usize| m[i] * m[j] - m[k] * m[l];
    let a = x(10, 15, 11, 14);
    let b = x(9, 15, 13, 11);
    let c = x(8, 15, 12, 11);
    let d = x(8, 14, 12, 10);
    let e = x(9, 14, 13, 10);
    let f = x(8, 13, 12, 9);
    let g = x(6, 15, 7, 14);
    let h = x(6, 11, 7, 10);
    let i = x(5, 15, 7, 13);
    let j = x(5, 11, 7, 9);
    let k = x(5, 14, 6, 13);
    let l = x(5, 10, 6, 9);
    let n = x(4, 15, 7, 12);
    let o = x(4, 11, 7, 8);
    let p = x(4, 14, 6, 12);
    let q = x(4, 10, 6, 8);
    let s = x(4, 13, 5, 12);
    let u = x(4, 9, 5, 8);
    let c0 = (a * m[5] - b * m[6]) + e * m[7];
    let c8 = (b * m[4] - c * m[5]) + f * m[7];
    let c12 = -((e * m[4] - d * m[5]) + f * m[6]);
    let c4 = -((a * m[4] - c * m[6]) + d * m[7]);
    let det = ((m[0] * c0 + m[1] * c4) + m[2] * c8) + m[3] * c12;
    let inv = 1.0 / det;
    [
        c0 * inv,
        -((a * m[1] - b * m[2]) + e * m[3]) * inv,
        ((g * m[1] - i * m[2]) + k * m[3]) * inv,
        -((h * m[1] - j * m[2]) + l * m[3]) * inv,
        c4 * inv,
        ((a * m[0] - c * m[2]) + d * m[3]) * inv,
        -((g * m[0] - n * m[2]) + p * m[3]) * inv,
        ((h * m[0] - o * m[2]) + q * m[3]) * inv,
        c8 * inv,
        -((b * m[0] - c * m[1]) + f * m[3]) * inv,
        ((i * m[0] - n * m[1]) + s * m[3]) * inv,
        -((j * m[0] - o * m[1]) + u * m[3]) * inv,
        c12 * inv,
        ((e * m[0] - d * m[1]) + f * m[2]) * inv,
        -((k * m[0] - p * m[1]) + s * m[2]) * inv,
        ((l * m[0] - q * m[1]) + u * m[2]) * inv,
    ]
}

/// `matrix.rotationX`, `Y`, `Z`: the slots the original fills.
pub fn rotation(axis: usize, angle: f64) -> Matrix {
    let (s, c) = angle.sin_cos();
    let mut m = [0.0; 16];
    m[15] = 1.0;
    match axis {
        0 => {
            (m[0], m[5], m[6], m[9], m[10]) = (1.0, c, s, -s, c);
        }
        1 => {
            (m[0], m[2], m[5], m[8], m[10]) = (c, -s, 1.0, s, c);
        }
        _ => {
            (m[0], m[1], m[4], m[5], m[10]) = (c, s, -s, c, 1.0);
        }
    }
    m
}

/// The angle of `matrix.rotationToFaceXZ`: the signed angle, in f32, from
/// (0, 1) to the direction (x, z) - about `atan2(x, z)`; +pi/2 for none.
pub fn face_xz(x: f32, z: f32) -> f32 {
    let length = (z * z + x * x).sqrt();
    let d = if length <= 0.0 { (1.0f32, 0.0f32) } else { (x / length, z / length) };
    let theta = (d.1).clamp(-1.0, 1.0).acos();
    let error = |phi: f32| {
        let (s, c) = phi.sin_cos();
        let (rx, ry) = (d.0 * c - d.1 * s, d.0 * s + d.1 * c);
        (0.0 - rx).abs() + (1.0 - ry).abs()
    };
    if error(-theta) <= error(theta) {
        -theta
    } else {
        theta
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A game with two players and a vehicle, which notes what it is told.
    #[derive(Default)]
    struct Game {
        said: Vec<(String, String, Option<u16>)>,
        notified: Vec<(Option<u16>, String, String, i64)>,
        moved: Vec<(u16, [f64; 3])>,
        vehicles: Vec<(u32, Matrix)>,
        money: (i64, i64),
        map_ids: i64,
        weapons: bool,
        damaged: Vec<(u32, f32, f32, [i32; 3])>,
        blasts: Vec<([f64; 3], f32)>,
        seasonal_event: u32,
        disasters: Vec<(&'static str, [f64; 3], f32, bool)>,
    }

    impl Host for Game {
        fn players(&self) -> Vec<Player> {
            vec![
                Player { peer_id: 1, name: "ann".into(), steam_id: 7, admin: true, auth: true, object_id: Some(40), position: Some([1.0, 2.0, 3.0]) },
                Player { peer_id: 2, name: "bob".into(), steam_id: 8, ..Player::default() },
            ]
        }
        fn announce(&mut self, name: &str, message: &str, peer: Option<u16>) {
            self.said.push((name.into(), message.into(), peer));
        }
        fn notify(&mut self, peer: Option<u16>, title: &str, text: &str, kind: i64) {
            self.notified.push((peer, title.into(), text.into(), kind));
        }
        fn set_player_pos(&mut self, peer: u16, at: [f64; 3]) -> bool {
            self.moved.push((peer, at));
            peer <= 2
        }
        fn vehicle_transform(&self, id: u32) -> Option<Matrix> {
            self.vehicles.iter().find(|(v, _)| *v == id).map(|(_, m)| *m)
        }
        fn set_vehicle_transform(&mut self, id: u32, at: Matrix) -> bool {
            self.vehicles.iter_mut().find(|(v, _)| *v == id).map(|(_, m)| *m = at).is_some()
        }
        fn group_vehicles(&self, group: u32) -> Vec<u32> {
            self.vehicles.iter().filter(|(v, _)| *v == group).map(|(v, _)| *v).collect()
        }
        fn spawn_vehicle(&mut self, _addon: usize, name: &str, at: Matrix) -> Option<(Vec<u32>, u32)> {
            // A rocket's document is cut into two vehicles.
            let count = ["boat", "rocket"].iter().position(|n| *n == name)? as u32 + 1;
            let id = 10 + self.vehicles.len() as u32;
            self.vehicles.extend((0..count).map(|k| (id + k, at)));
            Some(((id..id + count).collect(), id))
        }
        fn despawn_vehicle(&mut self, id: u32, _instant: bool) -> bool {
            let before = self.vehicles.len();
            self.vehicles.retain(|(v, _)| *v != id);
            before != self.vehicles.len()
        }
        fn currency(&self) -> (i64, i64) {
            self.money
        }
        fn set_currency(&mut self, money: i64, research: Option<i64>) {
            self.money = (money, research.unwrap_or(self.money.1));
        }
        fn time_of_day(&self) -> (u32, u32) {
            (27_000, 108_000)
        }
        fn new_map_id(&mut self) -> i64 {
            self.map_ids += 1;
            self.map_ids
        }
        fn dlc(&self) -> [bool; 3] {
            [self.weapons, false, false]
        }
        fn seasonal_event(&self) -> u32 {
            self.seasonal_event
        }
        fn addon_weather(&self, at: [f64; 3]) -> [f32; 5] {
            [at[0] as f32, at[1] as f32, at[2] as f32, (at[0] + at[2]) as f32, 0.5]
        }
        fn spawn_explosion(&mut self, at: [f64; 3], magnitude: f32) {
            self.blasts.push((at, magnitude));
        }
        fn spawn_special_wave(&mut self, whirlpool: bool, at: &Matrix, magnitude: f32) -> bool {
            self.disasters.push((if whirlpool { "whirlpool" } else { "tsunami" }, position(at), magnitude, false));
            magnitude > 0.1
        }
        fn cancel_special_wave(&mut self) {
            self.disasters.push(("cancel", [0.0; 3], 0.0, false));
        }
        fn spawn_tornado(&mut self, at: &Matrix) -> bool {
            self.disasters.push(("tornado", position(at), 0.0, false));
            true
        }
        fn spawn_meteor(&mut self, shower: bool, at: &Matrix, magnitude: f32, tsunami: bool) -> bool {
            self.disasters.push((if shower { "shower" } else { "meteor" }, position(at), magnitude, tsunami));
            true
        }
        fn add_damage(&mut self, vehicle_id: u32, amount: f32, radius: f32, voxel: [i32; 3]) -> bool {
            self.damaged.push((vehicle_id, amount, radius, voxel));
            vehicle_id == 7
        }
    }

    fn one(source: &str) -> (Addons, Game, Vec<Note>) {
        let mut addons = Addons::new();
        addons.add("test", "missions/test", source.as_bytes());
        let mut game = Game::default();
        let notes = addons.load(&mut game, true);
        (addons, game, notes)
    }

    #[test]
    fn get_vehicle_button_returns_its_name_position_and_button_value() {
        #[derive(Default)]
        struct Buttons(Vec<(u32, ComponentList, ComponentKey)>);
        impl Host for Buttons {
            fn vehicle_component(&mut self, id: u32, list: ComponentList, key: ComponentKey) -> Option<ComponentData> {
                self.0.push((id, list, key.clone()));
                let (name, value) = match &key {
                    ComponentKey::Name(name) if name.as_slice() == b"Fire" => ("Fire", VehicleButtonValue::On(false)),
                    ComponentKey::Voxel([1, 2, 3]) => ("Keypad", VehicleButtonValue::Values(0.25, 0.75)),
                    _ => return None,
                };
                Some(ComponentData { name: name.into(), position: [1, 2, 3], values: ComponentValues::Button(value) })
            }
        }

        let mut addons = Addons::new();
        addons.add("test", "missions/test", b"function onCreate()
            local button, named_ok = server.getVehicleButton(7, 'Fire')
            name, x, y, z, on = button.name, button.pos.x, button.pos.y, button.pos.z, button.on
            local keypad, coord_ok = server.getVehicleButton(7, 1, 2, 3)
            value, value2 = keypad.value, keypad.value2
            local missing, missing_ok = server.getVehicleButton(9, 'Missing')
            missed = missing == nil and not missing_ok
            good = named_ok and coord_ok
        end" );
        let mut host = Buttons::default();
        assert_eq!(addons.load(&mut host, true), []);
        let n = |name: &str| number(global(&addons, name));
        let name = match global(&addons, "name") {
            Value::String(value) => value.to_string_lossy(),
            other => panic!("name: {other:?}"),
        };
        assert_eq!(name, "Fire");
        assert_eq!([n("x"), n("y"), n("z"), n("value"), n("value2")], [1.0, 2.0, 3.0, 0.25, 0.75]);
        assert_eq!(global(&addons, "on"), Value::Boolean(false));
        assert_eq!(global(&addons, "missed"), Value::Boolean(true));
        assert_eq!(global(&addons, "good"), Value::Boolean(true));
        assert_eq!(host.0, [
            (7, ComponentList::Button, ComponentKey::Name(b"Fire".to_vec())),
            (7, ComponentList::Button, ComponentKey::Voxel([1, 2, 3])),
            (9, ComponentList::Button, ComponentKey::Name(b"Missing".to_vec())),
        ]);
        assert_eq!(addons.list()[0].stubs.get("getVehicleButton"), None);
    }

    /// What the functions of 1.15.33 hand to the host and give back.
    #[test]
    fn oil_volcanoes_ways_ropes_and_seats_reach_the_host() {
        #[derive(Default)]
        struct Calls(Vec<String>);
        impl Host for Calls {
            fn oil_spill(&self, at: [f64; 3]) -> f32 {
                at[0] as f32 * 0.5
            }
            fn set_oil_spill(&mut self, at: [f64; 3], amount: f32) {
                self.0.push(format!("oil {at:?} {amount}"));
            }
            fn volcanos(&self) -> Vec<Volcano> {
                vec![Volcano { tile_name: "data/tiles/a.xml".into(), at: [1.0, 2.0, 3.0], tile: (4, -5) }]
            }
            fn spawn_volcano(&mut self, at: &Matrix) -> bool {
                self.0.push(format!("volcano {}", at[12]));
                at[12] < 10.0
            }
            fn path(&mut self, from: [f32; 2], to: [f32; 2], required: &[String], avoided: &[String]) -> Vec<[f32; 2]> {
                self.0.push(format!("path {from:?} {to:?} {required:?} {avoided:?}"));
                vec![from, to]
            }
            fn set_vehicle_seat(&mut self, id: u32, key: ComponentKey, controls: SeatControls) {
                self.0.push(format!("seat {id} {key:?} {:?} {:?} {}", controls.axes, controls.buttons, controls.trigger));
            }
            fn spawn_vehicle_rope(&mut self, a: (u32, [i32; 3]), b: (u32, [i32; 3]), length: f32, kind: u32) {
                self.0.push(format!("rope {a:?} {b:?} {length} {kind}"));
            }
        }
        let mut addons = Addons::new();
        addons.add("test", "missions/test", b"local t = matrix.translation
            oil = server.getOilSpill(t(7, 0, 0))
            server.setOilSpill(t(1, 2, 3), 40)
            local v = server.getVolcanos()['data/tiles/a.xml']
            volcano = v.x == 1 and v.y == 2 and v.z == 3 and v.tile_x == 4 and v.tile_z == -5
            woke, asleep = server.spawnVolcano(t(5, 0, 0)), server.spawnVolcano(t(50, 0, 0))
            local way = server.pathfindOcean(t(1, 9, 2), t(3, 9, 4))
            points, x, z = #way, way[2].x, way[2].z
            server.pathfind(t(1, 9, 2), t(3, 9, 4), 'ocean_path,', 'size=null')
            server.setVehicleSeat(3, 'Pilot', 0.1, 0.2, 0.3, 0.4, true, false, false, false, false, true, true)
            server.setVehicleSeat(3, 1, 2, 3, 0.1, 0.2, 0.3, 0.4, false, true, false, false, false, false, false)
            server.spawnVehicleRope(1, 2, 3, 4, 5, 6, 7, 8, 9.5, 2)" );
        let mut host = Calls::default();
        assert_eq!(addons.load(&mut host, true), []);
        let n = |name: &str| number(global(&addons, name));
        assert_eq!((n("oil"), n("points"), n("x"), n("z")), (3.5, 2.0, 3.0, 4.0));
        assert_eq!(["volcano", "woke", "asleep"].map(|k| global(&addons, k) == Value::Boolean(true)), [true, true, false]);
        assert_eq!(host.0, [
            "oil [1.0, 2.0, 3.0] 40",
            "volcano 5",
            "volcano 50",
            "path [1.0, 2.0] [3.0, 4.0] [\"ocean_path\"] []",
            "path [1.0, 2.0] [3.0, 4.0] [\"ocean_path\", \"\"] [\"size=null\"]",
            "seat 3 Name([80, 105, 108, 111, 116]) [0.1, 0.2, 0.3, 0.4] [true, false, false, false, false, true] true",
            "seat 3 Voxel([1, 2, 3]) [0.1, 0.2, 0.3, 0.4] [false, true, false, false, false, false] false",
            "rope (1, [2, 3, 4]) (5, [6, 7, 8]) 9.5 2",
        ]);
    }

    #[test]
    fn the_functions_of_1_15_33_count_their_arguments() {
        for call in [
            "server.getOilSpill()", "server.setOilSpill(matrix.identity())", "server.clearOilSpill(1)", "server.getVolcanos(1)",
            "server.spawnVolcano()", "server.pathfindOcean(matrix.identity())", "server.pathfind(matrix.identity(), matrix.identity())",
            "server.setVehicleSeat(1, 'a', 0, 0, 0, 0)", "server.spawnVehicleRope(1, 0, 0, 0, 2, 0, 0, 0, 1)", "server.getVehicleButton(1)",
        ] {
            let (_, _, notes) = one(call);
            assert!(notes.first().is_some_and(|n| n.text.contains("Wrong number of args")), "{call}: {notes:?}");
        }
    }

    #[test]
    fn ocean_floor_queries_the_host_at_the_matrix_translation() {
        use std::cell::RefCell;

        #[derive(Default)]
        struct Floor(RefCell<Vec<[f64; 3]>>);
        impl Host for Floor {
            fn ocean_floor(&self, at: [f64; 3]) -> Option<f32> {
                self.0.borrow_mut().push(at);
                Some(-9.75)
            }
        }

        let mut addons = Addons::new();
        addons.add(
            "test",
            "missions/test",
            b"floor = server.getOceanFloor(matrix.translation(125, 999, 8125))",
        );
        let mut host = Floor::default();
        assert_eq!(addons.load(&mut host, true), []);
        assert_eq!(host.0.borrow().as_slice(), &[[125.0, 999.0, 8125.0]]);
        assert_eq!(addons.list()[0].global_number("floor"), Some(-9.75));
        // 1.15.27's vt+1160 (`sub_1405AFC90`) is this query alone.
        assert_eq!(addons.list()[0].stubs.get("getOceanFloor"), None);
    }

    #[test]
    fn vehicle_tooltip_keeps_raw_lua_bytes_and_truncates_id() {
        struct Tooltip(Vec<(u32, Vec<u8>)>);
        impl Host for Tooltip {
            fn set_vehicle_tooltip(&mut self, vehicle_id: u32, text: &[u8]) -> bool {
                self.0.push((vehicle_id, text.to_vec()));
                vehicle_id == 7
            }
        }
        let mut addons = Addons::new();
        addons.add("tip", "missions/tip", b"ok = server.setVehicleTooltip(4294967303, string.char(255, 0, 66))\nmissing = server.setVehicleTooltip(2, 'x')");
        let mut host = Tooltip(Vec::new());
        assert_eq!(addons.load(&mut host, true), []);
        assert_eq!(host.0, [(7, vec![255]), (2, b"x".to_vec())]);
        assert!(matches!(global(&addons, "ok"), Value::Boolean(true)));
        assert!(matches!(global(&addons, "missing"), Value::Boolean(false)));
    }

    #[test]
    fn character_vehicle_uses_the_original_u32_id_and_failure_pair() {
        struct CharacterSeat;
        impl Host for CharacterSeat {
            fn character_vehicle(&self, object_id: u32) -> Option<u32> {
                (object_id == 1).then_some(77)
            }
        }
        let mut addons = Addons::new();
        addons.add("seat", "missions/seat", b"vehicle, found = server.getCharacterVehicle(4294967297)\nmissing, absent = server.getCharacterVehicle(2)");
        assert_eq!(addons.load(&mut CharacterSeat, true), []);
        assert_eq!(number(global(&addons, "vehicle")), 77.0);
        assert!(matches!(global(&addons, "found"), Value::Boolean(true)));
        assert_eq!(number(global(&addons, "missing")), 0.0);
        assert!(matches!(global(&addons, "absent"), Value::Boolean(false)));
    }

    #[test]
    fn revive_character_forwards_the_original_u32_object_id() {
        struct Revives(Vec<u32>);
        impl Host for Revives {
            fn revive_character(&mut self, object_id: u32) {
                self.0.push(object_id);
            }
        }
        let mut addons = Addons::new();
        addons.add("revive", "missions/revive", b"server.reviveCharacter(4294967297)\nserver.reviveCharacter(-1)");
        let mut host = Revives(Vec::new());
        assert_eq!(addons.load(&mut host, true), []);
        assert_eq!(host.0, [1, u32::MAX]);
        assert!(!addons.list()[0].stubs.contains_key("reviveCharacter"));
    }

    #[test]
    fn player_look_direction_returns_the_host_vector_and_original_failure_values() {
        struct Directions;
        impl Host for Directions {
            fn player_look_direction(&self, peer: u16) -> Option<[f32; 3]> {
                (peer == 1).then_some([0.25, -0.5, 1.0])
            }
        }

        let mut addons = Addons::new();
        addons.add(
            "test",
            "missions/test",
            b"x, y, z, found = server.getPlayerLookDirection(65537)\nmx, my, mz, missing = server.getPlayerLookDirection(2)",
        );
        let notes = addons.load(&mut Directions, true);
        assert_eq!(notes, []);
        assert_eq!(
            (number(global(&addons, "x")), number(global(&addons, "y")), number(global(&addons, "z"))),
            (0.25, -0.5, 1.0),
        );
        assert!(matches!(global(&addons, "found"), Value::Boolean(true)));
        assert_eq!(
            (number(global(&addons, "mx")), number(global(&addons, "my")), number(global(&addons, "mz"))),
            (0.0, 0.0, 0.0),
        );
        assert!(matches!(global(&addons, "missing"), Value::Boolean(false)));
        assert!(!addons.list()[0].stubs.contains_key("getPlayerLookDirection"));
    }

    #[test]
    fn tile_transform_passes_default_and_explicit_range_and_returns_identity_on_miss() {
        use std::cell::RefCell;
        #[derive(Default)]
        struct Tiles(RefCell<Vec<([f64; 3], String, f32)>>);
        impl Host for Tiles {
            fn tile_transform(&self, at: [f64; 3], name: &str, range: f32) -> Option<[f64; 3]> {
                self.0.borrow_mut().push((at, name.to_owned(), range));
                (name == "data/tiles/one.xml").then_some([1000.0, 80_000.0, -2000.0])
            }
        }
        let mut addons = Addons::new();
        addons.add("test", "missions/test", br#"
            q = matrix.translation(3000, 2, 4000)
            found, ok = server.getTileTransform(q, "data/tiles/one.xml")
            missing, no = server.getTileTransform(q, "data/tiles/absent.xml", 1250.5)
        "#);
        let mut host = Tiles::default();
        assert_eq!(addons.load(&mut host, true), []);
        assert_eq!(host.0.borrow().as_slice(), &[
            ([3000.0, 2.0, 4000.0], "data/tiles/one.xml".into(), 50_000.0),
            ([3000.0, 2.0, 4000.0], "data/tiles/absent.xml".into(), 1250.5),
        ]);
        assert!(matches!(global(&addons, "ok"), Value::Boolean(true)));
        assert!(matches!(global(&addons, "no"), Value::Boolean(false)));
        let Value::Table(found) = global(&addons, "found") else { panic!("tile matrix missing") };
        assert_eq!(found.raw_get::<f64>(13).unwrap(), 1000.0);
        assert_eq!(found.raw_get::<f64>(14).unwrap(), 80_000.0);
        assert_eq!(found.raw_get::<f64>(15).unwrap(), -2000.0);
        let Value::Table(missing) = global(&addons, "missing") else { panic!("identity matrix missing") };
        assert_eq!(missing.raw_get::<f64>(13).unwrap(), 0.0);
        assert_eq!(missing.raw_get::<f64>(1).unwrap(), 1.0);
        assert!(!addons.list()[0].stubs.contains_key("getTileTransform"));
    }

    #[test]
    fn seasonal_event_returns_host_flags_and_ignores_arguments() {
        let mut addons = Addons::new();
        addons.add("test", "missions/test", b"first = server.getSeasonalEvent(); second = server.getSeasonalEvent(1, 2)");
        let mut game = Game { seasonal_event: 2, ..Game::default() };
        addons.load(&mut game, true);
        assert_eq!(addons.list()[0].global_number("first"), Some(2.0));
        assert_eq!(addons.list()[0].global_number("second"), Some(2.0));
        assert!(!addons.list()[0].stubs.contains_key("getSeasonalEvent"));
    }

    struct Calendar((i32, i32, i32));

    impl Host for Calendar {
        fn game_date(&self) -> (i32, i32, i32) {
            self.0
        }
    }

    #[test]
    fn date_apis_return_the_original_fields_and_serial() {
        let mut addons = Addons::new();
        addons.add("test", "missions/test", b"day, month, year = server.getDate(); serial = server.getDateValue()");
        let mut calendar = Calendar((0, 5, 2032));
        let notes = addons.load(&mut calendar, true);
        assert_eq!(notes, []);
        assert_eq!(addons.list()[0].global_number("day"), Some(0.0));
        assert_eq!(addons.list()[0].global_number("month"), Some(5.0));
        assert_eq!(addons.list()[0].global_number("year"), Some(2032.0));
        assert_eq!(addons.list()[0].global_number("serial"), Some(0.0));
        assert!(!addons.list()[0].stubs.contains_key("getDate"));
        assert!(!addons.list()[0].stubs.contains_key("getDateValue"));

        calendar.0 = (0, 6, 2032);
        assert_eq!(calendar.game_date_value(), 31);
    }

    #[test]
    fn addon_script_text_after_four_mib_is_kept() {
        let mut source = String::from_utf8(vec![b' '; 4 * 1024 * 1024 + 1]).unwrap();
        source.push_str("loaded = 1");
        let (addons, _, notes) = one(&source);
        assert_eq!(notes, []);
        assert_eq!(number(global(&addons, "loaded")), 1.0);
    }

    fn global(addons: &Addons, name: &str) -> Value {
        addons.list()[0].global(name).unwrap_or(Value::Nil)
    }

    fn number(value: Value) -> f64 {
        match value {
            Value::Integer(n) => n as f64,
            Value::Number(n) => n,
            other => panic!("not a number: {other:?}"),
        }
    }

    #[test]
    fn g_savedata_is_kept_and_a_saved_world_gets_it_back_with_on_create_false() {
        let source = "g_savedata = { runs = 0, fresh = true }
                      function onCreate(is_world_create) created = is_world_create g_savedata.runs = g_savedata.runs + 1 end";
        let (addons, _, notes) = one(source);
        assert_eq!(notes, []);
        assert_eq!(global(&addons, "created"), Value::Boolean(true));
        let saved = addons.savedata();
        assert_eq!(saved.len(), 1);
        assert_eq!(saved[0].0, "missions/test");
        let bytes = crate::savedata::encode(&saved[0]);
        // The world is loaded again: the text's table is replaced by the
        // saved one before onCreate(false).
        let mut again = Addons::new();
        again.add("test", "missions/test", source.as_bytes());
        again.set_saved(vec![crate::savedata::decode(&bytes).unwrap()]);
        let mut game = Game::default();
        assert_eq!(again.load(&mut game, false), []);
        assert_eq!(global(&again, "created"), Value::Boolean(false));
        let t = match global(&again, "g_savedata") {
            Value::Table(t) => t,
            other => panic!("{other:?}"),
        };
        assert_eq!(number(t.get("runs").unwrap()), 2.0);
        assert!(t.get::<bool>("fresh").unwrap());
    }

    /// `server.command` calls every addon before it returns, as seen on the
    /// original: two addons ask and answer within one call; one that fails
    /// ends itself only; one that gives itself the same command gets 198
    /// deep.
    #[test]
    fn a_command_is_answered_before_it_returns() {
        #[derive(Default)]
        struct Commands(Vec<(&'static str, Vec<Arg>)>);
        impl Host for Commands {
            fn custom_command(&mut self, text: &str) {
                self.0.push(("onCustomCommand", vec![Arg::Text(text.to_owned())]));
            }
            fn take_called(&mut self) -> Vec<(&'static str, Vec<Arg>)> {
                std::mem::take(&mut self.0)
            }
        }
        let asks = "got = 'none' deep = 0 after = 0 pings = 0\n\
                    function onTick() server.command('?ask') before = got server.command('?bad') after = after + 1 server.command('?deep') server.command('?ping') end\n\
                    function onCustomCommand(text)\n\
                      if text == '?answer' then got = 'answer' end\n\
                      if text == '?deep' then deep = deep + 1 server.command('?deep') end\n\
                      if text == '?ping' then pings = pings + 1 server.command('?pong') end\n\
                    end";
        let answers = "function onCustomCommand(text) if text == '?ask' then server.command('?answer') end if text == '?bad' then local x = nil x.y = 1 end if text == '?pong' then server.command('?ping') end end";
        let run = move || {
            let (mut addons, mut host) = (Addons::new(), Commands::default());
            addons.add("asks", "missions/asks", asks.as_bytes());
            addons.add("answers", "missions/answers", answers.as_bytes());
            assert_eq!(addons.load(&mut host, true), []);
            let (notes, _) = addons.tick(&mut host, 0, 1);
            let failed: Vec<(usize, bool)> = notes.iter().map(|n| (n.addon, n.text.contains("stack overflow"))).collect();
            assert_eq!(failed[..2], [(1, false), (0, true)]);
            assert!(failed[2..].iter().all(|(_, deep)| *deep), "{failed:?}");
            let text = |name: &str| addons.list()[0].global(name).and_then(|v| v.as_string().map(|s| s.to_string_lossy()));
            assert_eq!(text("before").as_deref(), Some("answer"));
            assert_eq!(["after", "deep"].map(|n| addons.list()[0].global_number(n)), [Some(1.0), Some(198.0)]);
            // Two that give each other commands: each as deep.
            assert_eq!(addons.list()[0].global_number("pings"), Some(198.0));
            // Its bad line, and the 199th call it was given.
            assert_eq!(addons.list()[1].errors().get("onCustomCommand"), Some(&2));
            // The slot is its own again: the next call is taken as ever.
            addons.tick(&mut host, 0, 1);
            assert_eq!(addons.list()[0].global_number("after"), Some(2.0));
        };
        std::thread::Builder::new().stack_size(STACK).spawn(run).unwrap().join().unwrap();
    }

    /// The original's way with failures (`sub_1404FAE30`, 1.15.33), as it
    /// was seen on it: alone every failure of a callback is forgiven; with a
    /// player in the game the second one ends `onTick`, the other callbacks
    /// going on, and nobody is told.
    #[test]
    fn a_second_failure_of_a_callback_ends_on_tick_while_someone_plays() {
        let source = "ticks = 0 heard = 0\n\
                      function onTick() ticks = ticks + 1 end\n\
                      function onCustomCommand() heard = heard + 1 server.getPlayerName() end";
        let (mut addons, mut game, _) = one(source);
        for _ in 0..5 {
            assert_eq!(addons.fire(&mut game, "onCustomCommand", &[]).len(), 1);
            assert_eq!(addons.tick(&mut game, 0, 1), (vec![], vec![]));
        }
        // The tick right after a failure is left out.
        assert_eq!((number(global(&addons, "ticks")), number(global(&addons, "heard"))), (0.0, 5.0));
        for _ in 0..3 {
            assert_eq!(addons.tick(&mut game, 1, 1), (vec![], vec![]));
        }
        assert_eq!(number(global(&addons, "ticks")), 3.0);
        assert!(!addons.list()[0].tick_stopped());
        for _ in 0..2 {
            addons.fire(&mut game, "onCustomCommand", &[]);
            for _ in 0..3 {
                assert_eq!(addons.tick(&mut game, 1, 1), (vec![], vec![]));
            }
        }
        assert!(addons.list()[0].tick_stopped());
        assert_eq!((number(global(&addons, "ticks")), number(global(&addons, "heard"))), (5.0, 7.0));
    }

    /// A failed `onTick` is not called again, and the players are told of it
    /// once, in the original's words.
    #[test]
    fn the_players_are_told_once_of_a_failed_on_tick() {
        let source = "ticks = 0\nfunction onTick()\n  ticks = ticks + 1\n  server.getPlayerName()\nend";
        let (mut addons, mut game, _) = one(source);
        let (notes, told) = addons.tick(&mut game, 1, 1);
        assert_eq!(notes.len(), 1);
        assert_eq!(told, [Told { path: "missions/test".into(), messages: vec![" 4: Wrong number of args".into()] }]);
        assert_eq!(addons.tick(&mut game, 1, 1), (vec![], vec![]));
        assert_eq!(number(global(&addons, "ticks")), 1.0);
        // Nobody there: nobody is told, later neither.
        let (mut addons, mut game, _) = one(source);
        assert_eq!(addons.tick(&mut game, 0, 1).1, []);
        assert_eq!(addons.tick(&mut game, 1, 1), (vec![], vec![]));
        // An error of Lua's own has no space in front.
        let (mut addons, mut game, _) = one("function onTick() local a = nil + 1 end");
        let told = addons.tick(&mut game, 1, 1).1;
        assert!(told[0].messages[0].starts_with("1: attempt to perform arithmetic"), "{told:?}");
    }

    /// A new world numbers the game's own addons as their folder lists them;
    /// a loaded one, as the configuration does. The texts are run in the
    /// configuration's order, all before the first `onCreate`.
    #[test]
    fn a_new_world_numbers_the_addons_by_their_folders() {
        let source = b"mine = server.getAddonIndex()\n\
                       function onCreate() server.announce('x', 'create ' .. server.getAddonData(mine).path_id) end\n\
                       server.announce('x', 'text ' .. mine)";
        let made = |new: bool| {
            let mut addons = Addons::new();
            for name in ["b_second", "A_first"] {
                let info = AddonInfo { name: name.into(), path: format!("rom/data/missions/{name}"), file_store: 3, locations: Vec::new(), folder: None };
                addons.add_playlist(info, source);
            }
            if new {
                addons.number_as_new();
            }
            let mut game = Game::default();
            assert_eq!(addons.load(&mut game, new), []);
            game.said.into_iter().map(|(_, text, _)| text).collect::<Vec<_>>()
        };
        assert_eq!(made(true), ["text 1", "text 0", "create data/missions/b_second", "create data/missions/A_first"]);
        assert_eq!(made(false), ["text 0", "text 1", "create rom/data/missions/b_second", "create rom/data/missions/A_first"]);
        // A save of the one is found by the other.
        assert!(same_folder("rom/data/missions/a", "data/missions/a") && !same_folder("rom/data/missions/a", "data/missions/b"));
        assert!(same_folder("rom\\data\\missions\\a", "data/missions/a") && same_folder("addons\\mine", "addons/mine"));
    }

    #[test]
    fn callbacks_are_called_with_their_arguments_and_reach_the_game() {
        let (mut addons, mut game, notes) = one(
            "ticks = 0 created = nil\n\
             function onCreate(is_world_create) created = is_world_create server.announce('[Server]', 'up') end\n\
             function onTick(game_ticks) ticks = ticks + game_ticks end\n\
             function onPlayerJoin(steam_id, name, peer_id, admin, auth)\n\
               server.announce('[Server]', name .. ' joined as ' .. peer_id .. ' ' .. steam_id, peer_id)\n\
               server.notify(-1, 'hi', name, 7)\n\
             end\n\
             function onCustomCommand(full, peer_id, admin, auth, command, one, two)\n\
               if command == '?tp' then\n\
                 local m, ok = server.getPlayerPos(peer_id)\n\
                 local x, y, z = matrix.position(m)\n\
                 server.setPlayerPos(peer_id, matrix.translation(x + tonumber(one), y, z))\n\
               end\n\
             end",
        );
        assert_eq!(notes, []);
        assert_eq!(global(&addons, "created"), Value::Boolean(true));
        for _ in 0..3 {
            assert_eq!(addons.fire(&mut game, "onTick", &[Arg::Int(1)]), []);
        }
        assert_eq!(number(global(&addons, "ticks")), 3.0);
        addons.fire(&mut game, "onPlayerJoin", &[Arg::Int(7), Arg::Text("ann".into()), Arg::Int(1), Arg::Bool(true), Arg::Bool(true)]);
        let words = ["?tp", "5"].map(|w| Arg::Text(w.into()));
        let mut args = vec![Arg::Text("?tp 5".into()), Arg::Int(1), Arg::Bool(true), Arg::Bool(true)];
        args.extend(words);
        assert_eq!(addons.fire(&mut game, "onCustomCommand", &args), []);
        assert_eq!(
            game.said,
            [("[Server]".into(), "up".into(), None), ("[Server]".into(), "ann joined as 1 7".into(), Some(1))]
        );
        assert_eq!(game.notified, [(None, "hi".into(), "ann".into(), 7)]);
        assert_eq!(game.moved, [(1, [6.0, 2.0, 3.0])]);
        // Undefined callbacks are no error.
        assert_eq!(addons.fire(&mut game, "onVehicleSpawn", &[Arg::Int(3)]), []);
    }

    /// `addDamage` keeps the amount within +-100 and multiplies it by 800,
    /// the radius from the amount unless given; `spawnExplosion` needs the
    /// weapons DLC and passes the place and the magnitude.
    #[test]
    fn add_damage_and_spawn_explosion_reach_the_game_as_the_original_passes_them() {
        assert_eq!([0.5, 150.0, -150.0, f32::NAN, -100.0].map(add_damage_amount), [400.0, 80_000.0, -80_000.0, -80_000.0, -80_000.0]);
        let (mut addons, mut game, notes) = one(
            "function onTick()\n\
               a = server.addDamage(7, 2.5, 1, -2, 3)\n\
               b = server.addDamage(8, 0.5, 0, 0, 0, 0.75)\n\
               c = server.addDamage(7, -200, 4, 4, 4)\n\
               server.spawnExplosion(matrix.translation(1, 2, 3), 0.5)\n\
             end",
        );
        assert_eq!(notes, []);
        let errors = addons.fire(&mut game, "onTick", &[]);
        assert_eq!(game.damaged, [(7, 2000.0, 1.0, [1, -2, 3]), (8, 400.0, 0.75, [0, 0, 0]), (7, -80_000.0, 4.0, [4, 4, 4])]);
        assert_eq!([global(&addons, "a"), global(&addons, "b"), global(&addons, "c")], [Value::Boolean(true), Value::Boolean(false), Value::Boolean(true)]);
        // Without the DLC an error, and nothing spawned.
        assert!(errors.iter().any(|n| n.text.contains("DLC is not enabled")), "{errors:?}");
        assert!(game.blasts.is_empty());
        // With it, the place and the magnitude (a callback that failed is
        // not called again, so a fresh addon).
        let (mut addons, mut game, _) = one("function onTick() server.spawnExplosion(matrix.translation(1, 2, 3), 0.5) end");
        game.weapons = true;
        assert_eq!(addons.fire(&mut game, "onTick", &[]), []);
        assert_eq!(game.blasts, [([1.0, 2.0, 3.0], 0.5)]);
    }

    /// The disasters reach the host with their matrix's place, their
    /// number (0 when it is none) and the meteors' flag; what they answer
    /// is the host's.
    #[test]
    fn the_disasters_are_the_hosts() {
        let (mut addons, mut game, notes) = one(
            "function onTick()\n\
               a = server.spawnTsunami(matrix.translation(1, 2, 3), 0.5)\n\
               b = server.spawnWhirlpool(matrix.translation(4, 5, 6), 'x')\n\
               server.cancelGerstner()\n\
               c = server.spawnTornado(matrix.translation(7, 8, 9))\n\
               d = server.spawnMeteor(matrix.translation(1, 1, 1), 0.25, true)\n\
               e = server.spawnMeteorShower(matrix.translation(2, 2, 2), 1, nil)\n\
             end",
        );
        assert_eq!(notes, []);
        assert_eq!(addons.fire(&mut game, "onTick", &[]), []);
        assert_eq!(
            game.disasters,
            [
                ("tsunami", [1.0, 2.0, 3.0], 0.5, false),
                ("whirlpool", [4.0, 5.0, 6.0], 0.0, false),
                ("cancel", [0.0; 3], 0.0, false),
                ("tornado", [7.0, 8.0, 9.0], 0.0, false),
                ("meteor", [1.0, 1.0, 1.0], 0.25, true),
                ("shower", [2.0, 2.0, 2.0], 1.0, false),
            ]
        );
        let got: Vec<Value> = ["a", "b", "c", "d", "e"].iter().map(|k| global(&addons, k)).collect();
        assert_eq!(got, [Value::Boolean(true), Value::Boolean(false), Value::Boolean(true), Value::Boolean(true), Value::Boolean(true)]);
        let (_, _, notes) = one("server.spawnTornado()");
        assert!(notes[0].text.contains("Wrong number of args"), "{:?}", notes[0].text);
    }

    /// v1.15.33 `sub_1404FE260` (seen of `spawnAddonVehicle` too,
    /// `sub_1404FDE40`): the first id is an integer, the table's are floats.
    #[test]
    fn a_spawn_names_every_vehicle_it_is_cut_into() {
        let (addons, _, notes) = one(
            "local id, ok, ids, group = server.spawnVehicle(matrix.identity(), 'rocket')\n\
             told = tostring(id) .. ' ' .. tostring(ok) .. ' ' .. table.concat(ids, ' ') .. ' ' .. tostring(group)",
        );
        assert_eq!(notes, []);
        let Value::String(told) = global(&addons, "told") else { panic!("nothing told") };
        assert_eq!(told.to_string_lossy(), "10 true 10.0 11.0 10");
    }

    #[test]
    fn the_functions_give_what_the_original_gives() {
        let (addons, _, notes) = one(
            "local players = server.getPlayers()\n\
             n_players, second, admin, obj = #players, players[2].name, players[1].admin, players[1].object_id\n\
             name, ok = server.getPlayerName(2)\n\
             noname, notok = server.getPlayerName(9)\n\
             local m, found = server.getPlayerPos(9)\n\
             lost = (m[1] == 1 and m[16] == 1 and m[13] == 0 and found == false)\n\
             vid, spawned, ids, group = server.spawnVehicle(matrix.translation(1, 2, 3), 'boat')\n\
             local at = server.getVehiclePos(vid)\n\
             vx, vy, vz = matrix.position(at)\n\
             moved = server.setVehiclePos(vid, matrix.translation(4, 5e9, 6))\n\
             local _, high = matrix.position((server.getVehiclePos(vid)))\n\
             clamped = high\n\
             none_id, none_ok, none_ids, none_group = server.spawnVehicle(matrix.identity(), 'nothing')\n\
             gone, again = server.despawnVehicle(vid, true), server.despawnVehicle(vid, true)\n\
             server.setCurrency(500, 9) money, research = server.getCurrency(), server.getResearchPoints()\n\
             local t = server.getTime() hour, percent = t.hour, t.percent\n\
             map1, map2 = server.getMapID(), server.getMapID()\n\
             zones = #server.getZones()\n\
             data, data_ok = server.getVehicleData(1)\n\
             char_id, char_ok = server.spawnCharacter(matrix.identity())\n\
             volcanos = next(server.getVolcanos()) == nil and server.spawnVolcano(matrix.identity()) == false\n\
             count, index, addon_name = server.getAddonCount(), server.getAddonIndex(), server.getAddonData(0).name\n\
             dev = server.isDev()\n\
             server.httpGet(80, '/x')",
        );
        assert_eq!(notes, []);
        let n = |name: &str| number(global(&addons, name));
        let text = |name: &str| match global(&addons, name) {
            Value::String(s) => s.to_string_lossy(),
            other => panic!("{name}: {other:?}"),
        };
        let truth = |name: &str| global(&addons, name) == Value::Boolean(true);
        assert_eq!((n("n_players"), text("second"), truth("admin"), n("obj")), (2.0, "bob".into(), true, 40.0));
        assert_eq!((text("name"), truth("ok"), text("noname"), truth("notok")), ("bob".into(), true, "".into(), false));
        assert!(truth("lost"));
        assert_eq!((n("vid"), truth("spawned"), n("group")), (10.0, true, 10.0));
        assert_eq!((n("vx"), n("vy"), n("vz")), (1.0, 2.0, 3.0));
        assert!(truth("moved"));
        assert_eq!(n("clamped"), 20_000.0);
        assert_eq!((n("none_id"), truth("none_ok"), global(&addons, "none_ids"), n("none_group")), (-1.0, false, Value::Nil, -1.0));
        assert_eq!((truth("gone"), truth("again")), (true, false));
        assert_eq!((n("money"), n("research")), (500.0, 9.0));
        assert_eq!((n("hour"), n("percent")), (6.0, 0.25));
        assert_eq!((n("map1"), n("map2")), (1.0, 2.0));
        assert_eq!(n("zones"), 0.0);
        // No record: the host pushes nothing, the argument comes back.
        assert_eq!((global(&addons, "data"), truth("data_ok")), (Value::Integer(1), false));
        assert_eq!((n("char_id"), truth("char_ok")), (-1.0, false));
        assert_eq!((n("count"), n("index"), text("addon_name")), (1.0, 0.0, "test".into()));
        assert!(truth("dev") && truth("volcanos"));
        let stubs = &addons.list()[0].stubs;
        assert_eq!(stubs.keys().copied().collect::<Vec<_>>(), [""; 0]);
        // Every name the original registers is there, each once.
        assert_eq!(SERVER.len(), 179);
        let mut names = SERVER.to_vec();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), SERVER.len());
        assert!(IMPLEMENTED.iter().all(|name| SERVER.contains(name)), "an implemented function that is not registered");
        assert!(SERVER.iter().all(|name| IMPLEMENTED.contains(name)), "a registered function that is not implemented");
    }

    #[test]
    fn get_weather_reads_the_matrix_position_and_returns_named_fields() {
        let (addons, _, notes) = one(
            "local w = server.getWeather(matrix.translation(3, 7, 11)); fog, rain, snow, wind, temp = w.fog, w.rain, w.snow, w.wind, w.temp",
        );
        assert_eq!(notes, []);
        let n = |key: &str| number(global(&addons, key));
        assert_eq!((n("fog"), n("rain"), n("snow"), n("wind"), n("temp")), (3.0, 7.0, 11.0, 14.0, 0.5));
        // With the tornadoes in the host's weather (`sw_core::tornado`) the
        // call is the original's whole.
        assert_eq!(addons.list()[0].stubs.get("getWeather"), None);
    }

    #[test]
    fn a_wrong_number_of_arguments_is_the_originals_error() {
        let (mut addons, mut game, _) = one("function onTick()\n\n server.getPlayerPos() end\nfunction onChatMessage() server.command() matrix.identity(1) end");
        let notes = addons.fire(&mut game, "onTick", &[]);
        assert_eq!(notes.len(), 1);
        assert!(notes[0].text.contains("3: Wrong number of args"), "{:?}", notes[0].text);
        // `command` takes any number silently; `matrix` checks as well.
        let notes = addons.fire(&mut game, "onChatMessage", &[]);
        assert!(notes[0].text.contains("Wrong number of args"), "{:?}", notes[0].text);
        let (_, _, notes) = one("local m = matrix.multiply(matrix.identity(), nil)");
        assert!(notes[0].text.contains("matrix was nil"), "{:?}", notes[0].text);
        let (_, _, notes) = one("local m = matrix.invert({[17] = 1})");
        assert!(notes[0].text.contains("matrix index out of range: 17"), "{:?}", notes[0].text);
    }

    #[test]
    fn the_matrices_are_the_originals() {
        let (addons, _, notes) = one(
            "local a = matrix.multiply(matrix.translation(1, 2, 3), matrix.rotationY(math.pi / 2))\n\
             ax, ay, az = matrix.position(a)\n\
             r1, r3, r9 = a[1], a[3], a[9]\n\
             local b = matrix.invert(a)\n\
             local c = matrix.multiply(a, b)\n\
             err = 0 for k = 1, 16 do err = err + math.abs(c[k] - matrix.identity()[k]) end\n\
             d = matrix.distance(matrix.translation(0, 0, 0), matrix.translation(3, 4, 0))\n\
             x, y, z, w = matrix.multiplyXYZW(matrix.translation(1, 2, 3), 1, 1, 1, 1)\n\
             local f = matrix.rotationToFaceXZ(1, 0)\n\
             f1, f3 = f[1], f[3]\n\
             t2 = matrix.transpose(matrix.translation(5, 6, 7))[4]\n\
             rx7, rz2 = matrix.rotationX(1)[7], matrix.rotationZ(1)[2]",
        );
        assert_eq!(notes, []);
        let n = |name: &str| number(global(&addons, name));
        assert_eq!((n("ax"), n("ay"), n("az")), (1.0, 2.0, 3.0));
        assert!((n("r1")).abs() < 1e-12 && (n("r3") + 1.0).abs() < 1e-12 && (n("r9") - 1.0).abs() < 1e-12);
        assert!(n("err") < 1e-12, "{}", n("err"));
        assert_eq!(n("d"), 5.0);
        assert_eq!((n("x"), n("y"), n("z"), n("w")), (2.0, 3.0, 4.0, 1.0));
        assert!((n("f1")).abs() < 1e-6 && (n("f3") + 1.0).abs() < 1e-6, "{} {}", n("f1"), n("f3"));
        assert_eq!(n("t2"), 5.0);
        assert_eq!((n("rx7"), n("rz2")), (1f64.sin(), 1f64.sin()));
        assert!((face_xz(-1.0, 0.0) + std::f32::consts::FRAC_PI_2).abs() < 1e-6);
        assert!((face_xz(0.0, 0.0) - std::f32::consts::FRAC_PI_2).abs() < 1e-6);
    }

    #[test]
    fn addon_timeout_warning_does_not_interrupt_the_lua_callback() {
        let now = crate::monotonic_millis();
        let clock = Arc::new(CallbackClock {
            started: AtomicU32::new(now.wrapping_sub(1001)),
            warnings: AtomicU32::new(0),
        });
        let (lua, _) = sandbox(&clock, "test/addon", &Arc::default()).unwrap();
        lua.load("done = 0 for i = 1, 5000 do done = done + 1 end").exec().unwrap();
        let done: i64 = lua.globals().get("done").unwrap();
        assert_eq!(done, 5000);
        assert!(clock.warnings.load(Relaxed) > 0);
    }

    #[test]
    fn an_on_tick_error_stops_only_on_tick_and_other_callbacks_keep_running() {
        let (mut addons, mut game, _) = one(
            "n = 0 m = 0\n\
             function onTick() n = n + 1 if n == 2 then local x = nil + 1 end end\n\
             function onChatMessage(peer_id, name, text) m = m + 1 local y = {} y = y.z.w end",
        );
        for _ in 0..5 {
            addons.fire(&mut game, "onTick", &[Arg::Int(1)]);
        }
        assert_eq!(number(global(&addons, "n")), 2.0);
        assert!(addons.list()[0].tick_stopped() && addons.list()[0].off().is_none());
        let mut firsts = 0;
        let mut switched_off = 0;
        for _ in 0..30 {
            let notes = addons.fire(&mut game, "onChatMessage", &[Arg::Int(1), Arg::Text("a".into()), Arg::Text("b".into())]);
            assert_eq!(notes.len(), 1);
            firsts += notes.iter().filter(|n| n.first).count();
            switched_off += notes.iter().filter(|n| n.switched_off).count();
        }
        assert_eq!((firsts, switched_off), (1, 0));
        assert_eq!(number(global(&addons, "m")), 30.0);
        assert!(addons.list()[0].off().is_none());
        assert_eq!(addons.list()[0].errors().get("onChatMessage"), Some(&30));
    }

    #[test]
    fn addon_calls_have_no_instruction_allocator_pattern_or_failure_caps() {
        // A finite callback beyond the former instruction budget completes.
        let (mut addons, mut game, notes) = one("total = 0 function onTick() total = 0 for i = 1, 1000000 do total = total + i end end");
        assert_eq!(notes, []);
        assert_eq!(addons.fire(&mut game, "onTick", &[]), []);
        assert_eq!(number(global(&addons, "total")), 500000500000.0);
        assert!(addons.list()[0].off().is_none() && !addons.list()[0].tick_stopped());

        // A costly-looking pattern which fails on its first character is
        // not precharged before Lua's C library runs.
        let (mut addons, mut game, notes) = one(
            "subject = string.rep('a', 4000) function onTick() found = subject:find('b.-.-.-.-.-.-.-') end",
        );
        assert_eq!(notes, []);
        assert_eq!(addons.fire(&mut game, "onTick", &[]), []);
        assert!(matches!(global(&addons, "found"), Value::Nil));

        // The original does not set a Lua allocator cap.
        let (mut addons, mut game, notes) = one(
            "held = string.rep('x', 65 * 1024 * 1024) size = #held function onTick() size = #held end",
        );
        assert_eq!(notes, []);
        assert_eq!(number(global(&addons, "size")), (65 * 1024 * 1024) as f64);
        assert_eq!(addons.fire(&mut game, "onTick", &[]), []);
        assert_eq!(number(global(&addons, "size")), (65 * 1024 * 1024) as f64);

        // It sees what the original shows an addon and nothing else.
        let (addons, _, notes) = one(
            "names = {}\n\
             for _, name in ipairs({'os', 'io', 'require', 'load', 'loadstring', 'dofile', 'pcall', 'error', 'print', 'select', 'setmetatable', 'getmetatable', 'rawget', 'collectgarbage', 'coroutine', 'utf8', '_G'}) do\n\
               if _ENV[name] ~= nil then names[#names + 1] = name end\n\
             end\n\
             seen = table.concat(names, ' ')\n\
             have = type(server.announce) .. type(matrix.multiply) .. type(property.slider) .. type(debug.log) .. type(g_savedata) .. type(string.format)\n\
             slider, box = property.slider('a', 0, 10, 1, 4), property.checkbox('b', true)",
        );
        assert_eq!(notes, []);
        assert_eq!(global(&addons, "seen").as_string().map(|s| s.to_string_lossy()), Some(String::new()));
        assert_eq!(
            global(&addons, "have").as_string().map(|s| s.to_string_lossy()),
            Some("functionfunctionfunctionfunctiontablefunction".into())
        );
        assert_eq!((number(global(&addons, "slider")), global(&addons, "box")), (4.0, Value::Boolean(true)));
        // A compiled chunk is no script.
        let (addons, _, notes) = one("\x1bLua\x53\0");
        assert!(addons.list()[0].off().is_some() && notes[0].switched_off);
    }

    #[test]
    fn locations_components_and_zones_are_given_as_the_original_gives_them() {
        use crate::playlist::{Component, Location, Zone};
        struct Zones(Vec<Zone>);
        impl Host for Zones {
            fn zones(&self) -> &[Zone] {
                &self.0
            }
        }
        let pad = Component { kind: 0, id: 5, name: "type=pad,size=small".into(), display_name: "Pad".into(), bounds: [-1.0, -1.0, -1.0, 1.0, 1.0, 1.0], zone_type: 1, ..Component::default() };
        let boat = Component { kind: 3, id: 6, name: "boat".into(), character_type: 2, ..Component::default() };
        let location = Location { id: 1, tile: "data/tiles/island_1.xml".into(), name: "Base".into(), env_mod: true, env_spawn_count: 0, components: vec![pad.clone(), boat] };
        let zones = Zones(vec![Zone::new(&pad, &translation([1000.0, 0.0, 0.0]), |_, _| None)]);
        let mut addons = Addons::new();
        let info = AddonInfo { name: "test".into(), path: "missions/test".into(), file_store: 4, locations: vec![location], folder: None };
        addons.add_playlist(info, br#"
            d = server.getAddonData(0)
            l, l_ok = server.getLocationData(0, 0)
            nl, nl_ok = server.getLocationData(0, 1)
            c, c_ok = server.getLocationComponentData(0, 0, 1)
            nc, nc_ok = server.getLocationComponentData(0, 0, 2)
            li, li_ok = server.getLocationIndex(0, "Base")
            ni, ni_ok = server.getLocationIndex(0, "base")
            all = server.getZones()
            pads = server.getZones("size=small,type=pad")
            none = server.getZones("biome=arid")
            by_function = server.getZones(function(tags) return tags[1] == "type=pad" end)
            not_true = server.getZones(function(tags) return 1 end)
            back = server.getZones(nil)
            inside, found = server.isInZone(matrix.translation(1000.5, 0, 0), "Pad")
            outside, found2 = server.isInZone(matrix.translation(1002, 0, 0), "Pad")
            nowhere, missing = server.isInZone(matrix.translation(0, 0, 0), "None")
        "#);
        let mut host = zones;
        assert!(addons.load(&mut host, true).is_empty());
        let addon = &addons.list()[0];
        let get = |name: &str| addon.global(name).unwrap();
        let field = |t: &str, k: &str| match get(t) {
            Value::Table(t) => t.get::<Value>(k).unwrap(),
            other => panic!("{t} is {other:?}"),
        };
        assert_eq!(field("d", "file_store"), Value::Boolean(true));
        assert_eq!(field("d", "location_count"), Value::Integer(1));
        assert_eq!((field("l", "component_count"), field("l", "env_mod"), get("l_ok")), (Value::Integer(2), Value::Boolean(true), Value::Boolean(true)));
        assert_eq!((get("nl"), get("nl_ok")), (Value::Nil, Value::Boolean(false)));
        assert_eq!((field("c", "id"), field("c", "interactable"), get("c_ok")), (Value::Integer(6), Value::Boolean(false), Value::Boolean(true)));
        assert_eq!(field("c", "type").as_string().map(|s| s.to_string_lossy()), Some("vehicle".to_owned()));
        assert_eq!((get("nc"), get("nc_ok")), (Value::Nil, Value::Boolean(false)));
        assert_eq!((get("li"), get("li_ok"), get("ni"), get("ni_ok")), (Value::Integer(0), Value::Boolean(true), Value::Integer(-1), Value::Boolean(false)));
        let count = |t: &str| match get(t) {
            Value::Table(t) => t.raw_len(),
            other => panic!("{t} is {other:?}"),
        };
        assert_eq!([count("all"), count("pads"), count("none"), count("by_function"), count("not_true")], [1, 1, 0, 1, 0]);
        assert_eq!(get("back"), Value::Nil);
        let Value::Table(all) = get("all") else { unreachable!() };
        let zone: Table = all.get(1).unwrap();
        let size: Table = zone.get("size").unwrap();
        assert_eq!((size.get::<f64>("x").unwrap(), zone.get::<Value>("type").unwrap(), zone.get::<f64>("radius").unwrap()), (2.0, Value::Integer(1), 2.5));
        let transform: Table = zone.get("transform").unwrap();
        assert_eq!(transform.get::<f64>(13).unwrap(), 1000.0);
        assert_eq!([get("inside"), get("found"), get("outside"), get("found2"), get("nowhere"), get("missing")], [true, true, false, true, false, false].map(Value::Boolean));
        assert!(addon.stubs.is_empty(), "{:?}", addon.stubs);
    }

    #[test]
    fn the_map_and_popup_functions_send_the_originals_events() {
        #[derive(Default)]
        struct Told(Vec<(Option<u16>, u32, Vec<u8>)>);
        impl Host for Told {
            fn tell_item(&mut self, peer: Option<u16>, type_id: u32, body: Vec<u8>) {
                self.0.push((peer, type_id, body));
            }
        }
        let mut addons = Addons::new();
        addons.add("map", "missions/map", br#"
            server.addMapObject(-1, 9, 0, 2, 10.5, -20, 0, 0, 0, 0, "Pad", 25, "Hover")
            server.addMapObject(3, 9, 1, 2, 0, 0, 1, 2, 7, 8, "", 5, "", 300, 20, nil, -1)
            server.addMapLine(-1, 4, matrix.translation(1, 9, 2), matrix.translation(3, -9, 4), 0.5)
            server.addMapLabel(-1, 6, 3, "Base", 100, 200)
            server.setPopup(2, 5, "pop", true, "Hello", 1, 2, 3, 50, 77)
            server.setPopupScreen(-1, 5, "scr", false, "Hi", 0.25, -0.5)
            server.removeMapID(-1, 9)
        "#);
        let mut told = Told::default();
        assert!(addons.load(&mut told, true).is_empty());
        let t = &told.0;
        let kinds: Vec<(Option<u16>, u32)> = t.iter().map(|(p, k, _)| (*p, *k)).collect();
        assert_eq!(kinds, [(None, 58), (Some(3), 58), (None, 60), (None, 75), (Some(2), 142), (None, 142), (None, 59), (None, 76), (None, 143), (None, 61)]);
        let mut first = Vec::new();
        first.extend_from_slice(&0u32.to_le_bytes());
        first.extend_from_slice(&2u32.to_le_bytes());
        for v in [10.5f64, 50.0, -20.0, 0.0, 50.0, 0.0] {
            first.extend_from_slice(&v.to_le_bytes());
        }
        first.extend_from_slice(&[0; 8]);
        first.extend_from_slice(&[3, 0, b'P', b'a', b'd', 5, 0, b'H', b'o', b'v', b'e', b'r']);
        first.extend_from_slice(&25.0f32.to_le_bytes());
        first.extend_from_slice(&9u32.to_le_bytes());
        first.extend_from_slice(&[220, 0, 0, 255]);
        assert_eq!(t[0].2, first);
        // 300 is kept at 255, a nil leaves the default, -1 is 255.
        assert_eq!(t[1].2[t[1].2.len() - 4..], [255, 20, 0, 255]);
        // The line's heights are times 0.0: -9 gives -0.0.
        assert_eq!(f64::from_le_bytes(t[2].2[32..40].try_into().unwrap()).to_bits(), (-0.0f64).to_bits());
        assert_eq!(t[2].2.len(), 48 + 12);
        // A label is a list of one.
        assert_eq!(t[3].2[..2], [1, 0]);
        assert_eq!(t[3].2[t[3].2.len() - 4..], [0, 0, 0, 255]);
        let popup = &t[4].2;
        assert_eq!(popup[..7], [3, 0, b'p', b'o', b'p', 1, 1]);
        assert_eq!(popup[popup.len() - 8..popup.len() - 4], 77u32.to_le_bytes());
        let screen = &t[5].2;
        assert_eq!(screen[5..7], [0, 0]);
        assert!(t[6..].iter().all(|(_, _, body)| *body == 9u32.to_le_bytes()));
        assert!(addons.list()[0].stubs.is_empty(), "{:?}", addons.list()[0].stubs);
    }

    /// The functions ported 2026-11-22: what each hands the host and gives
    /// back, as the original's wrappers convert and answer.
    #[test]
    fn wave_three_functions_pass_the_original_arguments_and_answers() {
        #[derive(Default)]
        struct Rec {
            told: Vec<(Option<u16>, u32, Vec<u8>)>,
            commands: Vec<String>,
            killed: Vec<u32>,
            weather: Vec<[f32; 3]>,
            data: Vec<(u32, f32, bool, bool)>,
            items: Vec<(u32, u32, u32, bool, u32, f32)>,
            #[allow(clippy::type_complexity)]
            fires: Vec<(Matrix, f32, f32, bool, bool, u32, f32)>,
            fire_sets: Vec<(u32, bool, bool)>,
            access: Vec<(u16, Access)>,
            saves: Vec<Option<String>>,
            tiles: Vec<([f64; 3], TileInventory)>,
            cleaned: u32,
        }
        impl Host for Rec {
            fn tell_item(&mut self, peer: Option<u16>, type_id: u32, body: Vec<u8>) {
                self.told.push((peer, type_id, body));
            }
            fn custom_command(&mut self, text: &str) {
                self.commands.push(text.to_owned());
            }
            fn kill_character(&mut self, id: u32) {
                self.killed.push(id);
            }
            fn set_weather(&mut self, fog: f32, rain: f32, wind: f32) {
                self.weather.push([fog, rain, wind]);
            }
            fn set_character_data(&mut self, id: u32, hp: f32, interactable: bool, ai: bool) -> bool {
                self.data.push((id, hp, interactable, ai));
                true
            }
            fn set_character_item(&mut self, id: u32, slot: u32, item: u32, active: bool, int_value: u32, float_value: f32) -> bool {
                self.items.push((id, slot, item, active, int_value, float_value));
                id == 5
            }
            fn character_item(&self, id: u32, slot: u32) -> Option<u32> {
                (id == 5).then_some(slot * 10)
            }
            fn spawn_fire(&mut self, at: &Matrix, size: f32, magnitude: f32, lit: bool, explosive: bool, parent: u32, explosion: f32) -> Option<i64> {
                self.fires.push((*at, size, magnitude, lit, explosive, parent, explosion));
                Some(90 + self.fires.len() as i64)
            }
            fn fire_data(&self, id: u32) -> Option<bool> {
                (id == 91).then_some(true)
            }
            fn set_fire_data(&mut self, id: u32, lit: bool, explosive: bool) {
                self.fire_sets.push((id, lit, explosive));
            }
            fn oil_deposits(&self) -> Vec<(usize, [f64; 3], f32, f32)> {
                vec![(1, [1.0, 2.0, 3.0], 30.0, 0.5), (3, [4.0, 5.0, 6.0], 10.0, 2.0)]
            }
            fn player_access(&mut self, peer: u16, change: Access) {
                self.access.push((peer, change));
            }
            fn save(&mut self, name: Option<&str>) {
                self.saves.push(name.map(str::to_owned));
            }
            fn tile_inventory(&mut self, _at: [f64; 3]) -> TileInventory {
                TileInventory { coal: 3, uranium: 4, diesel: 1.5, jet: 0.25, solid: 6 }
            }
            fn set_tile_inventory(&mut self, at: [f64; 3], inventory: TileInventory) {
                self.tiles.push((at, inventory));
            }
            fn clean_vehicles(&mut self) {
                self.cleaned += 1;
            }
        }
        let mut addons = Addons::new();
        let rom = AddonInfo { name: "Default AI".into(), path: "data/missions/default_ai".into(), file_store: 1, locations: Vec::new(), folder: None };
        let own = AddonInfo { name: "mine".into(), path: "missions\\mine/test".into(), file_store: 2, locations: Vec::new(), folder: None };
        addons.add_playlist(
            own,
            b"rom_path, rom_ok = server.getPlaylistPath('default_ai', true)
            not_rom, not_rom_ok = server.getAddonPath('default_ai', false)
            own_path, own_ok = server.getAddonPath('test', false)
            server.command('?ai_summon  x')
            server.command('a', 'b')
            server.killCharacter(4294967301)
            server.setAudioMood(-1, 4.9)
            server.setAudioMood(2.7, 3)
            server.clearRadiation()
            server.setWeather(0.5, '0.25', 1)
            server.setCharacterData(5, 50.5, false, 1)
            given = server.setCharacterItem(5, 2.9, 15.2, true)
            refused = server.setCharacterItem(6, 1, 1, false, 7, 0.5)
            item, item_ok = server.getCharacterItem(5, 3.9)
            no_item, no_item_ok = server.getCharacterItem(6, 1)
            fire, fire_ok = server.spawnFire(matrix.translation(1, 2, 3), 2, 3, true, false, 4294967298, 5)
            blast = server.spawnFire(matrix.identity(), 1, 9, false, true, 0, 7)
            lit, lit_ok = server.getFireData(91)
            unlit, unlit_ok = server.getFireData(92)
            server.setFireData(91, false, true)
            local oil = server.getOilDeposits()
            oil1, oil3, oil2 = oil[1].oil, oil[3].x, oil[2]
            server.kickPlayer(3) server.banPlayer(0) server.addAdmin(4) server.removeAuth(5)
            server.save() server.save('other')
            coal, uranium, diesel, jet, solid = server.getTileInventory(matrix.translation(1000, 0, -2000))
            server.setTileInventory(matrix.translation(0, 0, 0), 1, 2, 30, 40, 5)
            server.cleanVehicles()",
        );
        addons.add_playlist(rom, b"");
        let mut host = Rec::default();
        assert_eq!(addons.load(&mut host, true), []);
        let s = |name: &str| match global(&addons, name) {
            Value::String(v) => v.to_string_lossy(),
            other => panic!("{name}: {other:?}"),
        };
        let yes = |name: &str| matches!(global(&addons, name), Value::Boolean(true));
        let n = |name: &str| number(global(&addons, name));
        // The playlist path: store 1 is the rom ("rom/" in front); asking
        // for a non-rom one of that name finds none; store 2 is as it is,
        // with "\" made "/".
        assert_eq!((s("rom_path"), yes("rom_ok")), ("rom/data/missions/default_ai".into(), true));
        assert_eq!((s("not_rom"), yes("not_rom_ok")), ("none".into(), false));
        assert_eq!((s("own_path"), yes("own_ok")), ("missions/mine/test".into(), true));
        // Two arguments: nothing, and no error.
        assert_eq!(host.commands, ["?ai_summon  x"]);
        assert_eq!(host.killed, [5]);
        assert_eq!(host.told, [(None, 174, 4i32.to_le_bytes().to_vec()), (Some(2), 174, 3i32.to_le_bytes().to_vec()), (None, 159, Vec::new())]);
        assert_eq!(host.weather, [[0.5, 0.25, 1.0]]);
        assert_eq!(host.data, [(5, 50.5, false, true)]);
        assert_eq!(host.items, [(5, 2, 15, true, 0, 0.0), (6, 1, 1, false, 7, 0.5)]);
        assert!(yes("given") && !yes("refused"));
        assert_eq!((n("item"), yes("item_ok"), n("no_item"), yes("no_item_ok")), (30.0, true, -1.0, false));
        assert_eq!((n("fire"), yes("fire_ok"), n("blast")), (91.0, true, 92.0));
        let (fire, blast) = (host.fires[0], host.fires[1]);
        assert_eq!((fire.1, fire.2, fire.3, fire.4, fire.5, fire.6), (2.0, 3.0, true, false, 2, 5.0));
        assert_eq!(position(&fire.0), [1.0, 2.0, 3.0]);
        // The magnitude goes to the host as given: the original's wrapper
        // zeroes an explosive one's and draws its ignition point
        // (0x1404AF739..), which the server's `Game::spawn_fire` does once.
        assert_eq!((blast.2, blast.4, blast.6), (9.0, true, 7.0));
        assert!(yes("lit") && yes("lit_ok") && !yes("unlit") && !yes("unlit_ok"));
        assert_eq!(host.fire_sets, [(91, false, true)]);
        // The deposits keep their keys: 1 and 3, no 2.
        assert_eq!((n("oil1"), n("oil3")), (5.0, 4.0));
        assert_eq!(global(&addons, "oil2"), Value::Nil);
        // Peer 0 is nobody.
        assert_eq!(host.access, [(3, Access::Kick), (4, Access::AddAdmin), (5, Access::RemoveAuth)]);
        assert_eq!(host.saves, [None, Some("other".to_owned())]);
        assert_eq!([n("coal"), n("uranium"), n("diesel"), n("jet"), n("solid")], [3.0, 4.0, 15.0, 2.5, 6.0]);
        assert_eq!(host.tiles, [([0.0; 3], TileInventory { coal: 1, uranium: 2, diesel: 30.0f32 * 0.1, jet: 40.0f32 * 0.1, solid: 5 })]);
        assert_eq!(host.cleaned, 1);
    }

    /// The AI setters answer true for an object there is and nothing at
    /// all for one there is not; a team from 30 up is a Lua error;
    /// `getAITarget` reads back what they set.
    #[test]
    fn ai_setters_answer_true_or_nothing_and_get_ai_target_reads_them_back() {
        #[derive(Default)]
        struct Ai(BTreeMap<u32, AiRecord>);
        impl Host for Ai {
            fn ai(&self, id: u32) -> Option<AiRecord> {
                (id == 5).then(|| self.0.get(&id).copied().unwrap_or_default())
            }
            fn set_ai(&mut self, id: u32, set: AiSet) -> bool {
                if id != 5 {
                    return false;
                }
                self.0.entry(id).or_default().apply(set);
                true
            }
            fn object(&self, id: u32) -> Option<ObjectData> {
                (id == 5).then(|| ObjectData {
                    transform: IDENTITY, kind: 1, hp: 100.0, incapacitated_ticks: 36000, character_type: 1, ai: false,
                    name: String::new(), creature_type: 28, scale: 1.0, simulating: true,
                })
            }
        }
        let mut addons = Addons::new();
        addons.add(
            "ai",
            "missions/ai",
            b"fresh = server.getAITarget(5)
            fresh_vehicle = fresh.vehicle
            t = server.setAITarget(5, matrix.translation(1, 2, 3))
            n = #{server.setAITarget(6, matrix.identity())}
            server.setAITargetVehicle(5, 9) server.setAICharacterTargetTeam(5, 3, true)
            st = #{server.setAIState(5, 2)}
            local g = server.getAITarget(5) gx, gv, gc = g.x, g.vehicle, g.character
            missing = server.getAITarget(6)
            move = server.setCreatureMoveTarget(5, matrix.identity())
            function onTick() server.setAICharacterTeam(5, 30) end",
        );
        let mut host = Ai::default();
        assert_eq!(addons.load(&mut host, true), []);
        let n = |name: &str| number(global(&addons, name));
        assert_eq!(n("fresh_vehicle"), f64::from(u32::MAX));
        assert!(matches!(global(&addons, "t"), Value::Boolean(true)));
        // Nothing at all for no object: no value, not even nil.
        assert_eq!((n("n"), n("st")), (0.0, 0.0));
        assert_eq!((n("gx"), n("gv"), n("gc")), (1.0, 9.0, f64::from(u32::MAX)));
        assert_eq!(global(&addons, "missing"), Value::Nil);
        // Without the arid DLC a creature takes no move target.
        assert!(matches!(global(&addons, "move"), Value::Boolean(false)));
        assert_eq!(host.0[&5], AiRecord { target: [1.0, 2.0, 3.0], vehicle: 9, character: u32::MAX, team: 0, target_teams: 8, state: 2 });
        let notes = addons.fire(&mut host, "onTick", &[Arg::Int(1)]);
        assert!(notes[0].text.contains("Team index out of range (0~29)"), "{notes:?}");
    }

    /// `spawnCharacter`, `spawnAnimal`, `spawnCreature` and
    /// `setCreatureMoveTarget` pass on what the original passes on, cut as
    /// it cuts it, and fail as it fails.
    #[test]
    fn living_objects_are_spawned_as_the_original_reads_their_arguments() {
        #[derive(Default)]
        struct Living {
            arid: bool,
            draws: u32,
            made: Vec<(&'static str, [f64; 3], u32, f32)>,
            moved: Vec<(u32, [f64; 3])>,
        }
        impl Host for Living {
            fn dlc(&self) -> [bool; 3] {
                [false, self.arid, false]
            }
            fn rand(&mut self) -> u32 {
                self.draws += 1;
                // 23 % 11 = 1.
                23
            }
            fn spawn_character(&mut self, at: Matrix, outfit: u32) -> Option<u32> {
                self.made.push(("character", position(&at), outfit, 0.0));
                Some(self.made.len() as u32)
            }
            fn spawn_animal(&mut self, at: Matrix, kind: u32, scale: f32) -> Option<u32> {
                self.made.push(("animal", position(&at), kind, scale));
                Some(self.made.len() as u32)
            }
            fn spawn_creature(&mut self, at: Matrix, kind: u32, scale: f32) -> Option<u32> {
                self.made.push(("creature", position(&at), kind, scale));
                Some(self.made.len() as u32)
            }
            fn object(&self, id: u32) -> Option<ObjectData> {
                (id == 7).then(|| ObjectData {
                    transform: IDENTITY, kind: 72, hp: 50.0, incapacitated_ticks: 36000, character_type: 1, ai: false,
                    name: String::new(), creature_type: 18, scale: 1.0, simulating: true,
                })
            }
            fn set_creature_move_target(&mut self, id: u32, at: [f64; 3]) {
                self.moved.push((id, at));
            }
        }
        let script: &[u8] = b"c1, c1ok = server.spawnCharacter(matrix.translation(1, 2, 3))
            c2 = server.spawnCharacter(matrix.identity(), 12)
            c3 = server.spawnCharacter(matrix.identity(), 11.9)
            c4 = server.spawnCharacter(matrix.identity(), -1)
            a1, a1ok = server.spawnAnimal(matrix.translation(4, 5, 6), 4, 2.5)
            a2 = server.spawnAnimal(matrix.identity(), 1, 'x')
            cr, crok = server.spawnCreature(matrix.identity(), 18, 0.8)
            mv = server.setCreatureMoveTarget(7, matrix.translation(9, 8, 7))
            mv_none = server.setCreatureMoveTarget(8, matrix.identity())
            function onTick(k)
                server.spawnAnimal(matrix.identity(), 2, 1)
            end
            function onCustomCommand() server.spawnCreature(matrix.identity(), 105, 1) end
            function onDestroy() server.spawnCharacter() end";
        // Without the arid DLC: no creature, no move target, nothing read.
        let mut addons = Addons::new();
        addons.add("living", "missions/living", script);
        let mut host = Living::default();
        assert_eq!(addons.load(&mut host, true), []);
        let n = |addons: &Addons, name: &str| number(global(addons, name));
        let truth = |addons: &Addons, name: &str| global(addons, name) == Value::Boolean(true);
        assert_eq!(host.draws, 1);
        assert_eq!(
            host.made,
            [
                ("character", [1.0, 2.0, 3.0], 1, 0.0),
                ("character", [0.0; 3], 0, 0.0),
                ("character", [0.0; 3], 11, 0.0),
                ("character", [0.0; 3], 0, 0.0),
                ("animal", [4.0, 5.0, 6.0], 4, 2.5),
                ("animal", [0.0; 3], 1, 0.0),
            ]
        );
        assert_eq!((n(&addons, "c1"), truth(&addons, "c1ok"), n(&addons, "a1"), truth(&addons, "a1ok")), (1.0, true, 5.0, true));
        assert_eq!((n(&addons, "cr"), truth(&addons, "crok")), (-1.0, false));
        assert!(matches!(global(&addons, "mv"), Value::Boolean(false)));
        assert!(host.moved.is_empty());
        let notes = addons.fire(&mut host, "onTick", &[Arg::Int(1)]);
        assert!(notes[0].text.contains("Invalid animal type"), "{notes:?}");
        // Without the DLC the creature's type is not looked at.
        assert_eq!(addons.fire(&mut host, "onCustomCommand", &[]), []);
        let notes = addons.fire(&mut host, "onDestroy", &[]);
        assert!(notes[0].text.contains("Wrong number of args"), "{notes:?}");
        // With it.
        let mut addons = Addons::new();
        addons.add("living", "missions/living", script);
        let mut host = Living { arid: true, ..Living::default() };
        assert_eq!(addons.load(&mut host, true), []);
        assert_eq!(host.made[6], ("creature", [0.0; 3], 18, 0.8));
        assert_eq!((n(&addons, "cr"), truth(&addons, "crok")), (7.0, true));
        assert!(truth(&addons, "mv"));
        assert!(matches!(global(&addons, "mv_none"), Value::Boolean(false)));
        assert_eq!(host.moved, [(7, [9.0, 8.0, 7.0])]);
        let notes = addons.fire(&mut host, "onCustomCommand", &[]);
        assert!(notes[0].text.contains("Invalid creature type"), "{notes:?}");
        // The 64-bit cut keeps the low 32 bits.
        assert_eq!((cvt64(4_294_967_297.0), cvt64(-1.0), cvt64(f64::NAN), cvt64(1e30)), (1, u32::MAX, 0, 0));
    }

    /// `sub_1404FC070` of v1.15.33: `if (args - 2 <= 1) { .. } return 0;`,
    /// so a wrong count says nothing and is no error.
    #[test]
    fn announce_with_a_wrong_count_does_nothing_and_the_script_goes_on() {
        let (addons, game, notes) = one("server.announce() server.announce('a') server.announce('a', 'b', -1, 4) went_on = true");
        assert_eq!(game.said, []);
        assert_eq!(notes, []);
        assert_eq!(global(&addons, "went_on"), Value::Boolean(true));
    }

    /// `sub_1404FD7A0` of v1.15.33 puts the height between -10 000 and
    /// 20 000 only `if (!space || !space)`, as `setVehiclePos` and
    /// `setObjectPos` do.
    #[test]
    fn with_the_space_dlc_a_player_can_be_put_on_the_moon() {
        #[derive(Default)]
        struct Space(bool, Vec<f64>);
        impl Host for Space {
            fn dlc(&self) -> [bool; 3] {
                [false, false, self.0]
            }
            fn set_player_pos(&mut self, _: u16, at: [f64; 3]) -> bool {
                self.1.push(at[1]);
                true
            }
        }
        for (space, height) in [(false, 20_000.0), (true, 80_000.0)] {
            let mut addons = Addons::new();
            addons.add("test", "missions/test", b"server.setPlayerPos(1, matrix.translation(0, 80000, 0))");
            let mut host = Space(space, Vec::new());
            assert_eq!(addons.load(&mut host, true), []);
            assert_eq!(host.1, [height], "space {space}");
        }
    }

    /// `sub_14050A550`, `sub_14050AFD0`, `sub_14050B170`, `sub_14050AD20` of
    /// v1.15.33 read their numbers as doubles and cut them: `(int)1.5` is 1.
    #[test]
    fn the_numbers_of_addons_locations_and_components_are_cut_not_refused() {
        use crate::playlist::{Component, Location};
        let part = |id: u32| Component { kind: 0, id, ..Component::default() };
        let place = |name: &str| Location { id: 1, tile: String::new(), name: name.into(), env_mod: false, env_spawn_count: 0, components: vec![part(5), part(6)] };
        let mut addons = Addons::new();
        for (name, places) in [("first", vec![place("a")]), ("second", vec![place("b"), place("c")])] {
            let source: &[u8] = if name == "second" {
                b"n = server.getAddonData(1.5).name l = server.getLocationData(1.5, 1.5) c = server.getLocationComponentData(1.5, 1.5, 1.5) i = server.getLocationIndex(1.5, 'c')"
            } else {
                b""
            };
            addons.add_playlist(AddonInfo { name: name.into(), path: name.into(), file_store: 4, locations: places, folder: None }, source);
        }
        assert_eq!(addons.load(&mut Game::default(), true), []);
        let get = |name: &str| addons.list()[1].global(name).unwrap();
        let of = |v: Value, k: &str| v.as_table().and_then(|t| t.get::<Value>(k).ok());
        let text = |v: Option<Value>| v.and_then(|v| v.as_string().map(|s| s.to_string_lossy()));
        assert_eq!(text(Some(get("n"))).as_deref(), Some("second"));
        assert_eq!(text(of(get("l"), "name")).as_deref(), Some("c"));
        assert_eq!(of(get("c"), "id"), Some(Value::Integer(6)));
        assert_eq!(get("i"), Value::Integer(1));
    }

    /// `sub_1405158B0` of v1.15.33: asked only of a port from 1 to 65535, with
    /// 1 to 4000 characters, none under 0x20 and no 0x7F; else nothing, and no
    /// `httpReply` either. (Microprocessors' `async.httpGet` has it already.)
    #[test]
    fn http_get_leaves_out_what_the_original_does() {
        #[derive(Default)]
        struct Asked(Vec<(u32, usize)>);
        impl Host for Asked {
            fn http_get(&mut self, port: u32, request: Vec<u8>) {
                self.0.push((port, request.len()));
            }
        }
        let mut addons = Addons::new();
        addons.add("test", "missions/test", b"server.httpGet(80, '/a') server.httpGet(80.9, 12) server.httpGet(80, string.rep('a', 4000)) server.httpGet(80, '\\200')
            server.httpGet(0, '/x') server.httpGet(65536 + 80, '/x') server.httpGet(-1, '/x') server.httpGet(80, '') server.httpGet(80, {})
            server.httpGet(80, '/a HTTP/1.1\\r\\nX: y') server.httpGet(80, '\\127') server.httpGet(80, string.rep('a', 4001))");
        let mut host = Asked::default();
        assert_eq!(addons.load(&mut host, true), []);
        assert_eq!(host.0, [(80, 2), (80, 2), (80, 4000), (80, 1)]);
    }

    /// Notes the numbers it is handed.
    #[derive(Default)]
    struct Handed {
        calls: Vec<String>,
        told: Vec<(Option<u16>, u32, Vec<u8>)>,
    }

    impl Host for Handed {
        fn set_player_pos(&mut self, _: u16, at: [f64; 3]) -> bool {
            self.calls.push(format!("player {at:?}"));
            true
        }
        fn place_vehicle(&mut self, id: u32, at: Matrix, _: bool, _: bool) -> Option<Matrix> {
            self.calls.push(format!("place {id} {}", at[13]));
            None
        }
        fn despawn_vehicle(&mut self, id: u32, _: bool) -> bool {
            self.calls.push(format!("despawn {id}"));
            true
        }
        fn group_vehicles(&self, group: u32) -> Vec<u32> {
            if group == 1 { vec![3, 4] } else { Vec::new() }
        }
        fn spawn_equipment(&mut self, _: Matrix, kind: i32, _: i32, _: f32) -> Option<u32> {
            self.calls.push(format!("equipment {kind}"));
            Some(9)
        }
        fn set_character_item(&mut self, id: u32, slot: u32, item: u32, _: bool, _: u32, _: f32) -> bool {
            self.calls.push(format!("item {id} {slot} {item}"));
            true
        }
        fn character_item(&self, _: u32, slot: u32) -> Option<u32> {
            Some(slot)
        }
        fn spawn_fire(&mut self, _: &Matrix, _: f32, _: f32, _: bool, _: bool, parent: u32, _: f32) -> Option<i64> {
            self.calls.push(format!("fire {parent}"));
            Some(1)
        }
        fn tell_item(&mut self, peer: Option<u16>, type_id: u32, body: Vec<u8>) {
            self.told.push((peer, type_id, body));
        }
    }

    fn handed(source: &str) -> (Addons, Handed, Vec<Note>) {
        let mut addons = Addons::new();
        addons.add("test", "missions/test", source.as_bytes());
        let mut host = Handed::default();
        let notes = addons.load(&mut host, true);
        (addons, host, notes)
    }

    /// `cvttsd2si` of 64 bits, of which the low 32 are used, where the
    /// original (v1.15.33) reads a number; the low 32 bits of a whole one
    /// where it reads an id.
    #[test]
    fn numbers_beyond_32_bits_are_cut_as_the_original_cuts_them() {
        let (_, host, notes) = handed("local t, nan, far = matrix.identity(), 0 / 0, 2 ^ 32
            server.setCharacterItem(1, far + 2, far + 15.5, true) server.setCharacterItem(1, nan, -1, true)
            server.spawnFire(t, 1, 1, true, false, far + 7, 0) server.spawnFire(t, 1, 1, true, false, 1e300, 0)
            server.despawnVehicle((1 << 32) + 5, true) server.despawnVehicle(-1, true) server.despawnVehicle(1.5, true)
            server.spawnEquipment(t, far + 3, 0, 0) server.spawnEquipment(t, nan, 0, 0)
            slot = server.getCharacterItem(1, far + 1)");
        assert_eq!(notes, []);
        assert_eq!(host.calls, [
            "item 1 2 15", "item 1 0 4294967295", "fire 7", "fire 0", "despawn 5", "despawn 4294967295", "despawn 0", "equipment 3", "equipment 0",
        ]);
        // `sub_140504D90` compares the type unsigned.
        let (_, host, notes) = handed("server.spawnEquipment(matrix.identity(), -1, 0, 0)");
        assert!(host.calls.is_empty() && notes[0].text.contains("Invalid equipment type"), "{notes:?}");
        // `sub_140502440`: the peer by a 32-bit cut, so that what does not
        // fit is peer 0 and not everybody; the mood by a 64-bit one.
        let (_, host, _) = handed("server.setAudioMood(0 / 0, 2 ^ 32 + 3) server.setAudioMood(1e30, 1e30) server.setAudioMood(-1.5, 2.5)");
        let mood = |to: Option<u16>, mood: u32| (to, 174, mood.to_le_bytes().to_vec());
        assert_eq!(host.told, [mood(Some(0), 3), mood(Some(0), 0), mood(None, 2)]);
    }

    /// `maxsd`, `minsd`: a height that is no number is the least one.
    #[test]
    fn a_height_that_is_no_number_is_the_least_one() {
        let (_, host, notes) = handed("local at = matrix.translation(1, 0 / 0, 2) server.setPlayerPos(1, at) server.setVehiclePos(1, at)
            server.setVehiclePos(1, matrix.translation(0, 1 / 0, 0))");
        assert_eq!(notes, []);
        assert_eq!(host.calls, ["player [1.0, -10000.0, 2.0]", "place 1 -10000", "place 1 20000"]);
    }

    /// `sub_1405FE990` pushes whole numbers.
    #[test]
    fn a_group_lists_its_vehicles_as_whole_numbers() {
        let (addons, _, _) = handed("local list, ok = server.getVehicleGroup(1) kind = math.type(list[2]) .. list[2] none, no = server.getVehicleGroup(2) no = no == false and none == nil");
        assert_eq!(global(&addons, "kind").as_string().map(|s| s.to_string_lossy()).as_deref(), Some("integer4"));
        assert_eq!(global(&addons, "no"), Value::Boolean(true));
    }

    /// `sub_140507200` (label) and `sub_140506650` (object) of v1.15.33.
    #[test]
    fn map_places_go_through_an_f32_and_a_labels_nil_colour_is_0() {
        let (_, host, notes) = handed("server.addMapLabel(-1, 1, 2, 'n', 0.1, 1e300, nil, 300, nil, nil) server.addMapLabel(-1, 1, 2, 'n', 1, 2)
            server.addMapObject(-1, 1, 0, 0, 0.1, 2, 0.3, 4, 0, 0, 'l', 5, 'h', nil, 7, nil, nil)");
        assert_eq!(notes, []);
        let f64_at = |k: usize, at: usize| f64::from_le_bytes(host.told[k].2[at..at + 8].try_into().unwrap());
        assert_eq!([f64_at(0, 2), f64_at(0, 10), f64_at(0, 18)], [f64::from(0.1f32), 50.0, f64::INFINITY]);
        assert!(host.told[0].2.ends_with(&[0, 255, 0, 0]) && host.told[1].2.ends_with(&[0, 0, 0, 255]));
        assert_eq!([f64_at(2, 8), f64_at(2, 24), f64_at(2, 32), f64_at(2, 48)], [f64::from(0.1f32), 2.0, f64::from(0.3f32), 4.0]);
        assert!(host.told[2].2.ends_with(&[220, 7, 0, 255]));
    }

    /// `sub_1406008B0`: the inverse of the matrix, not only its directions.
    #[test]
    fn a_transform_area_is_as_large_as_its_matrix_makes_it() {
        let (addons, _, notes) = handed("local big = matrix.identity() big[1] = 2
            local at = matrix.translation
            a = server.isInTransformArea(at(1.5, 0, 0), big, 2, 2, 2) b = server.isInTransformArea(at(1.5, 0, 0), matrix.identity(), 2, 2, 2)
            c = server.isInTransformArea(at(0, 0, 0), matrix.identity(), -1, 2, 2) d = server.isInTransformArea(at(0, 0, 0), at(0, 0, 0 / 0), 2, 2, 2)");
        assert_eq!(notes, []);
        assert_eq!(["a", "b", "c", "d"].map(|k| global(&addons, k) == Value::Boolean(true)), [true, false, false, false]);
    }

    /// `sub_1402441B0`: the place as f32, the moon's grid mirrored and what
    /// is above 128 km rolled out.
    #[test]
    fn the_place_in_space_is_the_maps() {
        let near = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(a, b)| (a - b).abs() <= 0.05);
        assert_eq!(astro_place([0.1, 5.0, -7.0]), [0.1, 5.0, -7.0]);
        assert_eq!(astro_place([190_000.0, 80_000.0, 3.0]), [10_000.0, 490_159.25, 3.0]);
        // Left of the middle is the start of the roll, right of it its end.
        assert!(near(astro_place([40_000.0, 128_000.01, 1.0]), [40_000.0, 128_000.0, 1.0]));
        assert!(near(astro_place([100_000.0, 188_000.0, 1.0]), [40_000.0, 285_079.63, 1.0]), "{:?}", astro_place([100_000.0, 188_000.0, 1.0]));
        assert!(astro_place([f64::NAN; 3]).iter().all(|v| v.is_nan()));
        let (addons, _, notes) = handed("x, y, z = matrix.position(server.getAstroPos(matrix.translation(190000, 80000, 3)))");
        assert_eq!((notes, number(global(&addons, "x")), number(global(&addons, "y"))), (vec![], 10_000.0, 490_159.25));
    }

    /// `sub_14016EA40`: the value is looked at first, the key is read by
    /// `strtoul`; a text ends at its first NUL.
    #[test]
    fn a_matrix_is_read_as_the_original_reads_it() {
        for (key, number) in [("7", 7), (" +3", 3), ("-1", u32::MAX), ("-4294967295", 1), ("4294967297", u32::MAX), ("1.5", 1), ("x", 0), ("", 0), ("\x0b\t2z", 2)] {
            assert_eq!(strtoul(key.as_bytes()), number, "{key:?}");
        }
        let failed = |table: &str| handed(&format!("matrix.position({table})")).2.first().map(|n| n.text.clone()).unwrap_or_default();
        assert!(failed("{x = 'y'}").contains("bad value in matrix: y"));
        assert!(failed("{true}").contains("bad value in matrix:"));
        assert!(failed("{[17] = 1}").contains("matrix index out of range: 17"));
        assert!(failed("{x = 1}").contains("matrix index out of range: x"));
        assert!(failed("nil").contains("matrix was nil") && failed("3").contains("bad matrix input type"));
        let (addons, _, notes) = handed("x, y, z = matrix.position({['+13'] = '4', [' 14'] = 5, ['15\\0x'] = 6})");
        assert_eq!((notes, ["x", "y", "z"].map(|k| number(global(&addons, k)))), (vec![], [4.0, 5.0, 6.0]));
        let (_, game, _) = one("server.announce('a\\0b', 'c\\0d')");
        assert_eq!(game.said, [("a".into(), "c".into(), None)]);
    }
}
