//! What moves on a tile of the world: its doors and hangar doors, the
//! switches that work them, the meshes they move and what hangs on those -
//! the collision meshes above all - as the original's scene of a tile runs
//! them (`reference/notes/tile_scene.md`).
//!
//! Read in IDA for this (v1.15.26):
//!
//! * the tile's file is read list by list (`sub_140473C40`), seasonal
//!   objects dropped (`sub_140471C30`); every object of every list is put
//!   where the tile is, `(1000 x, 0, 1000 y)` added to its place
//!   (`sub_1404704B0`); one with a `parent_id` that names an object of the
//!   tile hangs on it, kept as its own transform times the inverse of the
//!   parent's (`sub_1401C0CD0`);
//! * a door (`<door_logic_nodes>`, class `c_scene_object_logic_two_pos`,
//!   vtable 0x1409661C8): its movable is put between the transforms of the
//!   markers `target_a` (shut) and `target_b` (open) - the place along a
//!   straight line, the turn by a slerp of quaternions - by how far it is
//!   open, `pos_factor`, which moves `1 / anim_duration` a tick toward
//!   `pos_index` (`sub_1401C7DF0`, `sub_1401C7F70`); used (`sub_1401C7D30`)
//!   it turns toward the other end after `anim_delay` (`anim_delay_back`
//!   toward `target_a`) ticks, unless it is still moving;
//! * a switch (`<hangar_door_logic_nodes>`, `c_scene_object_logic_multi_switch`,
//!   vtable 0x14095EB70): used, it waits `trigger_on_delay` ticks, uses its
//!   eight targets and then ignores being used for `cooldown_time` ticks
//!   (`sub_1401CA8B0`, `sub_1401CA990`);
//! * an interactable passes being used on to its target
//!   (`sub_140228510`, `sub_140228530`): the server does that for the
//!   request `use_interactable` when its own peer gets the event it relays
//!   (`sub_1405F2F60`);
//! * every tick (`sub_140474B90`) the doors move their movables, the
//!   switches count, and then each object that hangs on nothing carries
//!   what hangs on it along (`sub_1401C0E10`); a collision mesh moved so is
//!   put where it now is in the physics as it is, a static body
//!   (`sub_1401C2A60`, `sub_1400F1C00`);
//! * the tile's state, as a joining client is told it (event 71), is what
//!   each object writes of itself (`sub_140478F90`), as a difference from
//!   what it wrote when the tile was made (`sub_14014E6E0`).
//!
//! * a tile activated with a saved state reads it back (`sub_1404797B0`),
//!   and a bought property's "for sale" sign is taken away
//!   (`sub_14047A140`).
//!
//! * a light's logic (`<light_logic_nodes>`, `c_scene_object_logic_light`)
//!   switches its light on and off when used, flickers it on the host's
//!   `rand()` for `flicker_duration` ticks after, and flashes it
//!   (`sub_1401C8DC0`, `sub_1401C8E10`, `sub_1401C8F30`);
//! * a turning object (`<rotation_logic_nodes>`,
//!   `c_scene_object_logic_rotation`: lighthouses, radars, windmills) turns
//!   its target by `delta_rotation` a tick, times the wind's speed / 60
//!   when `is_use_wind_speed` (`sub_1401C9760`); what hangs on the target
//!   - collision meshes too - goes with it.
//!
//! Not ported: the sounds' logic - its state is left as the world has it;
//! the tile's objects of other kinds are only counted for their place in
//! the state.

use crate::ground::{out_of_season_in, MeshKey, TILE};
use crate::xml;

/// A transform as the game keeps one: 16 numbers row by row; a point is a
/// row multiplied on the left (`p' = p M`), the fourth row is the place.
pub type Matrix = [f64; 16];

pub const IDENTITY: Matrix = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// The lists of a tile's scene, in the order its file is read
/// (`sub_140473C40`), with the section and element of each.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum List {
    Meshes,
    PhysicsObjects,
    PhysicsMeshes,
    PhysicsDynamics,
    LightsOmni,
    LightsSpot,
    LightsTube,
    Screens,
    EditAreas,
    Interactables,
    DoorLogic,
    LightLogic,
    RotationLogic,
    SwitchLogic,
    AudioLogic,
    TileMarkers,
    MissionZones,
    DynamicMarkers,
    Ladders,
    Perches,
    Fires,
    TrainTracks,
    VolcanoMarkers,
    MineralRocks,
}

const SECTIONS: [(&str, List); 24] = [
    ("meshes", List::Meshes),
    ("physics_objects", List::PhysicsObjects),
    ("physics_meshes", List::PhysicsMeshes),
    ("physics_dynamics", List::PhysicsDynamics),
    ("lights_omni", List::LightsOmni),
    ("lights_spot", List::LightsSpot),
    ("lights_tube", List::LightsTube),
    ("screens", List::Screens),
    ("edit_areas", List::EditAreas),
    ("interactables", List::Interactables),
    ("door_logic_nodes", List::DoorLogic),
    ("light_logic_nodes", List::LightLogic),
    ("rotation_logic_nodes", List::RotationLogic),
    ("hangar_door_logic_nodes", List::SwitchLogic),
    ("audio_logic_nodes", List::AudioLogic),
    ("tile_markers", List::TileMarkers),
    ("mission_zones", List::MissionZones),
    ("dynamic_markers", List::DynamicMarkers),
    ("ladders", List::Ladders),
    ("perches", List::Perches),
    ("fires", List::Fires),
    ("train_tracks", List::TrainTracks),
    ("volcano_markers", List::VolcanoMarkers),
    ("mineral_rocks", List::MineralRocks),
];

/// The lists whose objects write themselves into the tile's state, in the
/// order they do (`sub_140478F90`), and how many bytes each object writes
/// (vtable +368 of its class).
const STATE: [(List, usize); 14] = [
    (List::Interactables, 2), // sub_140228390: +624, +488
    (List::Meshes, 80),       // sub_1401C1A80: two transforms
    (List::PhysicsObjects, 80),
    (List::PhysicsMeshes, 80), // sub_1401C2340
    (List::PhysicsDynamics, 80),
    (List::LightsOmni, 1), // sub_1401C45A0
    (List::LightsSpot, 1), // sub_1401C4680
    (List::LightsTube, 1),
    (List::DoorLogic, 13),     // sub_1401C73B0
    (List::LightLogic, 10),    // sub_1401C8A00
    (List::RotationLogic, 26), // sub_1401C93E0
    (List::SwitchLogic, 9),    // sub_1401CA010
    (List::AudioLogic, 4),     // sub_1401CB2F0
    (List::Fires, 4),          // sub_140400E30
];

/// The order the objects are numbered in (`sub_140475740`): the number is
/// what `use_interactable` names an interactable by.
const NUMBERING: [List; 24] = [
    List::Meshes,
    List::LightsOmni,
    List::LightsSpot,
    List::LightsTube,
    List::EditAreas,
    List::Interactables,
    List::DoorLogic,
    List::LightLogic,
    List::SwitchLogic,
    List::RotationLogic,
    List::AudioLogic,
    List::Screens,
    List::PhysicsMeshes,
    List::PhysicsObjects,
    List::PhysicsDynamics,
    List::TileMarkers,
    List::MissionZones,
    List::DynamicMarkers,
    List::TrainTracks,
    List::Ladders,
    List::Perches,
    List::Fires,
    List::VolcanoMarkers,
    List::MineralRocks,
];

/// The lists whose objects carry what hangs on them along each tick, in
/// the order of the tile's tick (`sub_140474B90`, after the logic).
const CARRY: [List; 13] = [
    List::Meshes,
    List::PhysicsObjects,
    List::PhysicsMeshes,
    List::PhysicsDynamics,
    List::LightsOmni,
    List::LightsSpot,
    List::LightsTube,
    List::Screens,
    List::EditAreas,
    List::TileMarkers,
    List::MissionZones,
    List::Interactables,
    List::Fires,
];

/// The lists whose objects are activated (+344, which hangs them on their
/// parent) after the tile's offset is added, in `sub_1404704B0`'s order
/// (from 0x140471468). The collision objects and meshes were before it
/// (`sub_1401C2B30`); ladders get `sub_1404207F0` instead, and dynamic
/// markers, perches, volcano markers and rocks nothing.
const LINKED_AFTER: [List; 17] = [
    List::Meshes,
    List::PhysicsDynamics,
    List::Screens,
    List::LightsOmni,
    List::LightsSpot,
    List::LightsTube,
    List::EditAreas,
    List::Interactables,
    List::DoorLogic,
    List::LightLogic,
    List::SwitchLogic,
    List::AudioLogic,
    List::RotationLogic,
    List::TileMarkers,
    List::MissionZones,
    List::Fires,
    List::TrainTracks,
];

/// The world's height added to the meshes and collision of its tiles
/// (`sub_1404704B0`'s last argument: the double at `+0x38` of the world,
/// `sub_140483A70` at 0x140483b8e). UNVERIFIED that it is 0 for the main
/// world: inferred from the ground's collision, placed at the tiles' file
/// heights, matching the recorded vehicles.
const WORLD_HEIGHT: f64 = 0.0;

/// How far a bought property's "for sale" sign is moved down
/// (`sub_14047A140`).
const SOLD_DROP: f64 = 1000.0;

/// `interact_type` of the interactable that buys a property.
const INTERACT_PURCHASE: u32 = 3;

/// How deep uses may pass on from switch to switch: the original has no
/// bound; a tile whose switches use each other in a ring would never end.
const DEPTH: u32 = 16;

/// An object of the tile.
#[derive(Debug, Clone)]
pub struct Object {
    pub list: List,
    pub id: String,
    /// Its number in the tile (`+288`).
    pub number: u32,
    pub parent: Option<usize>,
    children: Vec<usize>,
    /// Where it is (`+8`), and where it is from what it hangs on (`+320`).
    pub world: Matrix,
    local: Matrix,
    /// For a collision mesh: where its body in the physics is, and where it
    /// was when the tile was made.
    body: Matrix,
    first: Matrix,
    /// Where it writes its state in the tile's state, how many bytes.
    state: Option<(usize, usize)>,
    /// What it wrote when the tile was made, for those this module writes.
    base: Vec<u8>,
    /// The server moved or changed it since.
    touched: bool,
    /// For an interactable: `is_purchased` (`+624`), and the object's
    /// `+488` (1 when made, `sub_1401C0060`; the bought "for sale" sign
    /// clears it - what it stands for was not read).
    pub purchased: bool,
    pub flag_488: bool,
    /// For a light: whether it shines (omni `+552`, spot and tube `+532`),
    /// once a light's logic has set it; `None` for a light no logic works,
    /// whose byte of the state is passed on as the world has it.
    pub lit: Option<u8>,
    attributes: Vec<(String, String)>,
    /// The first `<delta_rotation>` inside it: x, y, z as written.
    delta_rotation: Option<[Option<String>; 3]>,
    /// The first `<size>` inside it: x, y, z as written (a workbench's
    /// area and an interactable read it, `+512`).
    size: Option<[Option<String>; 3]>,
}

/// A light's logic: `c_scene_object_logic_light` (`<light_logic_nodes>`,
/// vtable 0x14095FAB0; XML `sub_1401C86E0`, state `sub_1401C8A00`, tick
/// `sub_1401C8E10`).
#[derive(Debug, Clone)]
pub struct LightLogic {
    pub object: usize,
    /// The light it switches (`+528`, found by `target`).
    target: Option<usize>,
    /// `+536`, `+537`.
    pub is_on: bool,
    pub is_flashing: bool,
    /// `+540`, `+544`, `+548`: ticks.
    pub flicker_duration: u32,
    pub flash_on_duration: u32,
    pub flash_off_duration: u32,
    /// `+552`: ticks left of the flash cycle; `+556`: of the flicker.
    pub flash: u32,
    pub flicker: u32,
}

/// A sound's logic: `c_scene_object_logic_audio` (`<audio_logic_nodes>`,
/// v1.15.33 vtable 0x1409832A0; XML `sub_14021D360`, state
/// `sub_14021D710`, tick `sub_14021DE80`): the hangar doors' motors. The
/// clients play it while its count runs.
#[derive(Debug, Clone)]
pub struct Sound {
    pub object: usize,
    /// `+524` `play_duration` and `+528`, what is left of it: ticks.
    pub play_duration: u32,
    pub left: u32,
}

/// A turning object's logic: `c_scene_object_logic_rotation`
/// (`<rotation_logic_nodes>`, vtable 0x140994A80; XML `sub_1401C9160`,
/// state `sub_1401C93E0`, tick `sub_1401C9760`).
#[derive(Debug, Clone)]
pub struct Rotation {
    pub object: usize,
    /// What it turns (`+528`, found by `target`) and how that was turned
    /// when the tile was made (`+564`, its 3x3 in f32).
    target: Option<usize>,
    base: [f32; 9],
    /// `+536`: the turn about x, y, z; `+548` `delta_rotation`, a tick.
    pub rotation: [f32; 3],
    pub delta: [f32; 3],
    /// `+560`: the wind's speed / 60, given each tick.
    pub wind: f32,
    /// `+600` `is_on`, `+601` `is_use_wind_speed`.
    pub is_on: bool,
    pub use_wind: bool,
}

/// 2 pi as the turning objects' tick has it (`dword_1409ADD70`).
const TURN: f32 = f32::from_bits(0x40C9_0FDB);

impl Object {
    fn get(&self, name: &str) -> Option<&str> {
        self.attributes.iter().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }

    /// A whole number as the original's reader takes one
    /// (`sub_140709450`): the default when the attribute is missing, else
    /// what `_atoi64` makes of it, kept to 32 bits.
    fn whole(&self, name: &str, default: u32) -> u32 {
        self.get(name).map_or(default, |v| atoi64(v) as u32)
    }

    /// A number (`sub_140709B70`): `atof`, then to single precision.
    fn number(&self, name: &str, default: f32) -> f32 {
        self.get(name).map_or(default, |v| atof(v) as f32)
    }

    /// A truth (`sub_1400E4780`): exactly the text `true`.
    fn truth(&self, name: &str) -> bool {
        self.get(name) == Some("true")
    }

    /// Its `<size>` (`sub_1400E2BF0` into `+512`): x, y, z, each `atof`
    /// to single precision, 0 where missing.
    pub fn size(&self) -> [f32; 3] {
        self.size.clone().map_or([0.0; 3], |d| d.map(|v| v.map_or(0.0, |v| atof(&v) as f32)))
    }
}

/// `marker_type` of a marker that trades fluid.
const MARKER_FLUID: u32 = 14;

/// A place where a tile trades fluid ([`TileScene::fluid_markers`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FluidMarker {
    pub at: [f64; 3],
    pub fluid: u32,
    /// Whether the players sell there (the fluid goes, money comes).
    pub sell: bool,
}

/// `interact_type` of the interactable that opens a workbench.
const INTERACT_WORKBENCH: u32 = 2;

/// A workbench of a tile as `edit_vehicle` finds it (`sub_1406018E0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Workbench {
    /// The area's number in the tile (`+288`): the zone id of
    /// `s2c_use_workbench`.
    pub number: u32,
    /// The area's size (`+512`).
    pub size: [f32; 3],
    /// Where the area is (`+104`).
    pub at: [f64; 3],
    /// A metre off the side of the first workbench interactable that opens
    /// it, where the player is put; `None` without one.
    pub beside: Option<[f64; 3]>,
}

/// The white space C skips before a number.
fn c_space(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\n' | '\u{b}' | '\u{c}' | '\r')
}

/// `_atoi64` (`unknown_libname_789`: the UCRT's `parse_integer`, base 10,
/// signed): white space, a sign, digits, as far as they go; past 64 bits
/// the nearest end of them; nothing a number gives 0.
pub fn atoi64(text: &str) -> i64 {
    let text = text.trim_start_matches(c_space);
    let bytes = text.as_bytes();
    let sign = usize::from(matches!(bytes.first(), Some(b'+' | b'-')));
    let digits = bytes[sign..].iter().take_while(|b| b.is_ascii_digit()).count();
    if digits == 0 {
        return 0;
    }
    text[..sign + digits].parse::<i64>().unwrap_or(if bytes[0] == b'-' { i64::MIN } else { i64::MAX })
}

/// `atof` (`sub_14082C550`): as much of the start of the text as is a
/// decimal number (or `inf`, `infinity`, `nan`), 0 when none of it is.
/// UNVERIFIED: hexadecimal numbers, which `atof` also takes, are read as 0.
pub fn atof(text: &str) -> f64 {
    let text = text.trim_start_matches(c_space);
    let bytes = text.as_bytes();
    let sign = usize::from(matches!(bytes.first(), Some(b'+' | b'-')));
    let rest = text[sign..].to_ascii_lowercase();
    for word in ["infinity", "inf", "nan"] {
        if rest.starts_with(word) {
            return text[..sign + word.len()].parse().unwrap_or(0.0);
        }
    }
    let digits = |from: usize| bytes[from.min(bytes.len())..].iter().take_while(|b| b.is_ascii_digit()).count();
    let mut end = sign;
    let whole = digits(end);
    end += whole;
    let mut fraction = 0;
    if bytes.get(end) == Some(&b'.') {
        fraction = digits(end + 1);
        end += 1 + fraction;
    }
    if whole + fraction == 0 {
        return 0.0;
    }
    if matches!(bytes.get(end), Some(b'e' | b'E')) {
        let sign = usize::from(matches!(bytes.get(end + 1), Some(b'+' | b'-')));
        let exponent = digits(end + 1 + sign);
        if exponent > 0 {
            end += 1 + sign + exponent;
        }
    }
    text[..end].parse().unwrap_or(0.0)
}

/// `maxss a, b` and `minss a, b`: the second when the first does not win
/// (when they are equal, or either is not a number).
fn maxss(a: f32, b: f32) -> f32 {
    if a > b {
        a
    } else {
        b
    }
}

fn minss(a: f32, b: f32) -> f32 {
    if a < b {
        a
    } else {
        b
    }
}

/// A door: `c_scene_object_logic_two_pos`.
#[derive(Debug, Clone)]
pub struct Door {
    /// The object it is, and the one it moves.
    pub object: usize,
    pub movable: Option<usize>,
    /// What it tells whether it stands still (`target_triggered`, `+584`).
    triggered: Option<usize>,
    /// The two ends: places (`+592`, `+616`) and turns (`+640`, `+656`).
    a: [f64; 3],
    b: [f64; 3],
    qa: [f32; 4],
    qb: [f32; 4],
    /// Which end it goes to (`+672`), how far it is there (`+676`).
    pub pos_index: u32,
    pub pos_factor: f32,
    pub anim_duration: u32,
    pub anim_delay: u32,
    pub anim_delay_back: u32,
    /// `+696`, `+692` ("play once" 0, "play oscillate" 1), `+700`.
    pub is_on: bool,
    pub behavior: u32,
    pub delay: u32,
}

/// A switch: `c_scene_object_logic_multi_switch`.
#[derive(Debug, Clone)]
pub struct Switch {
    pub object: usize,
    targets: [Option<usize>; 8],
    /// `+704`, `+708`, `+712`, `+716`, `+720`.
    pub delay: i32,
    pub trigger_on_delay: u32,
    pub cooldown: i32,
    pub cooldown_time: u32,
    pub pending: bool,
}

/// What an object is to the logic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Logic {
    Door(usize),
    Switch(usize),
    /// An interactable and the object it uses.
    Interactable(Option<usize>),
    Light(usize),
    Rotation(usize),
    Sound(usize),
    /// Anything else: workbenches - not run here.
    Other,
}

/// The scene of one tile.
#[derive(Debug, Clone)]
pub struct TileScene {
    pub x: i32,
    pub y: i32,
    pub objects: Vec<Object>,
    pub doors: Vec<Door>,
    pub switches: Vec<Switch>,
    pub lights: Vec<LightLogic>,
    pub rotations: Vec<Rotation>,
    pub sounds: Vec<Sound>,
    logic: Vec<Logic>,
    /// The objects of each list, in the list's order.
    lists: Vec<(List, Vec<usize>)>,
    /// The length of the tile's state.
    pub state_len: usize,
    /// The world's own state of the tile (as event 71 carries it), taken
    /// over where this does not write: (where, bytes).
    recorded: Vec<(usize, Vec<u8>)>,
    /// Collision meshes whose body moved since asked.
    moved: Vec<usize>,
}

/// `p M`: `a` applied first, then `b`.
pub fn mul(a: &Matrix, b: &Matrix) -> Matrix {
    // sub_1400CD240(out, b, a): out[r][c] = a[r][0] b[0][c] + ... in this
    // order of the sum.
    let mut out = [0.0; 16];
    for r in 0..4 {
        for c in 0..4 {
            out[r * 4 + c] = a[r * 4] * b[c] + a[r * 4 + 1] * b[4 + c] + a[r * 4 + 2] * b[8 + c] + a[r * 4 + 3] * b[12 + c];
        }
    }
    out
}

/// The inverse of a transform (general 4x4; `sub_1400CBE20` was not read
/// for its rounding).
pub fn inverse(m: &Matrix) -> Matrix {
    let mut inv = [0.0; 16];
    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] + m[9] * m[7] * m[14] + m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] - m[8] * m[7] * m[14] - m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] + m[8] * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] - m[8] * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] - m[9] * m[3] * m[14] - m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] + m[8] * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] - m[8] * m[3] * m[13] - m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] + m[8] * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] + m[5] * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] - m[4] * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] + m[4] * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] - m[4] * m[2] * m[13] - m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] - m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] + m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] - m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] + m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];
    let det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    if det == 0.0 || !det.is_finite() {
        return IDENTITY;
    }
    inv.map(|v| v / det)
}

/// A transform's turn as a quaternion (x, y, z, w): `sub_140708B30`.
pub fn quaternion_of(m: &Matrix) -> [f32; 4] {
    let (m0, m5, m10) = (m[0], m[5], m[10]);
    let x = (m0 - m5 - m10) as f32;
    let y = (m5 - m0 - m10) as f32;
    let z = (m10 - m0 - m5) as f32;
    let trace = (m5 + m0 + m10) as f32;
    let (mut best, mut which) = (trace, 0);
    if x > trace {
        best = x;
        which = 1;
    }
    if y > best {
        best = y;
        which = 2;
    }
    let mut q = [0.0f32; 4];
    let f = |v: f64| v as f32;
    if z > best {
        let half = (z + 1.0).sqrt() * 0.5;
        let s = 0.25 / half;
        q[3] = f(m[1] - m[4]) * s;
        q[0] = f(m[8] + m[2]) * s;
        q[2] = half;
        q[1] = f(m[9] + m[6]) * s;
        return q;
    }
    let half = (best + 1.0).sqrt() * 0.5;
    let s = 0.25 / half;
    match which {
        0 => {
            q[3] = half;
            q[0] = f(m[6] - m[9]) * s;
            q[1] = f(m[8] - m[2]) * s;
            q[2] = f(m[1] - m[4]) * s;
        }
        1 => {
            q[0] = half;
            q[3] = f(m[6] - m[9]) * s;
            q[1] = f(m[4] + m[1]) * s;
            q[2] = f(m[8] + m[2]) * s;
        }
        _ => {
            q[3] = f(m[8] - m[2]) * s;
            q[1] = half;
            q[0] = f(m[4] + m[1]) * s;
            q[2] = f(m[9] + m[6]) * s;
        }
    }
    q
}

/// The turn of a quaternion written into a transform's first three rows:
/// `sub_1400CDEF0`, in single precision.
pub fn turn_of(q: [f32; 4], m: &mut Matrix) {
    let [x, y, z, w] = q;
    let (wz, wy, yz, yy, xy, wx, xz) = (w * z, w * y, z * y, y * y, y * x, w * x, z * x);
    let zz = z * z;
    let xx = x * x;
    m[0] = f64::from(1.0 - ((zz + yy) + (zz + yy)));
    m[1] = f64::from((wz + xy) + (wz + xy));
    m[2] = f64::from((xz - wy) + (xz - wy));
    m[4] = f64::from((xy - wz) + (xy - wz));
    m[5] = f64::from(1.0 - ((zz + xx) + (zz + xx)));
    m[6] = f64::from((wx + yz) + (wx + yz));
    m[8] = f64::from((wy + xz) + (wy + xz));
    m[9] = f64::from((yz - wx) + (yz - wx));
    m[10] = f64::from(1.0 - ((yy + xx) + (yy + xx)));
}

/// Between two quaternions: `sub_1400CE060`.
/// `sub_1400C9F60`: the 3x3 (row by row) of turns `x`, `y`, `z` about the
/// three axes, f32, in the original's products. UNVERIFIED that Rust's
/// `sin`/`cos` of f32 give the CRT's `sinf`/`cosf` to the last bit.
pub fn euler(r: [f32; 3]) -> [f32; 9] {
    let (cx, cy, cz) = (r[0].cos(), r[1].cos(), r[2].cos());
    let (sx, sy, sz) = (r[0].sin(), r[1].sin(), r[2].sin());
    [
        cz * cy,
        sz * cy,
        -sy,
        sx * cz * sy - sz * cx,
        sz * sx * sy + cz * cx,
        sx * cy,
        cz * cx * sy + sz * sx,
        sz * cx * sy - sx * cz,
        cy * cx,
    ]
}

/// `sub_1400C9A70(e, b)`: `b e` row by row (each row of `b` times `e`),
/// the sums in the original's order.
pub fn turned(e: [f32; 9], b: &[f32; 9]) -> [f32; 9] {
    [
        e[3] * b[1] + e[0] * b[0] + e[6] * b[2],
        e[1] * b[0] + e[4] * b[1] + e[7] * b[2],
        e[5] * b[1] + e[2] * b[0] + e[8] * b[2],
        e[3] * b[4] + e[0] * b[3] + e[6] * b[5],
        e[1] * b[3] + e[4] * b[4] + e[7] * b[5],
        e[2] * b[3] + e[5] * b[4] + e[8] * b[5],
        e[3] * b[7] + e[0] * b[6] + e[6] * b[8],
        e[1] * b[6] + e[4] * b[7] + e[7] * b[8],
        e[5] * b[7] + e[2] * b[6] + e[8] * b[8],
    ]
}

pub fn slerp(a: [f32; 4], b: [f32; 4], t: f32) -> [f32; 4] {
    let mut b = b;
    let mut dot = b[0] * a[0] + b[1] * a[1] + b[2] * a[2] + b[3] * a[3];
    if dot < 0.0 {
        dot = -dot;
        b = b.map(|v| -v);
    }
    let (mut s0, mut s1) = (1.0 - t, t);
    if 1.0 - dot > 0.000_099_999_997 {
        let angle = dot.acos();
        let sin = angle.sin();
        s0 = (s0 * angle).sin() / sin;
        s1 = (angle * t).sin() / sin;
    }
    [a[0] * s0 + s1 * b[0], s1 * b[1] + s0 * a[1], s0 * a[2] + s1 * b[2], s0 * a[3] + s1 * b[3]]
}

/// A transform as an object writes it into the tile's state
/// (`sub_14014CA10`): its place, three `f64`, and its turn, four `f32`.
fn write_matrix(out: &mut Vec<u8>, m: &Matrix) {
    for v in &m[12..15] {
        out.extend(v.to_le_bytes());
    }
    for v in quaternion_of(m) {
        out.extend(v.to_le_bytes());
    }
}

/// A transform read back from the tile's state (`sub_14014CA10` reading):
/// the place as it is, the turn from the quaternion in single precision
/// (`sub_1400CDC70`, the same products as [`turn_of`]); the fourth column
/// is left as it was.
fn read_matrix(bytes: &[u8], m: &mut Matrix) {
    let f64_at = |k: usize| f64::from_le_bytes(bytes[k * 8..k * 8 + 8].try_into().expect("8 bytes"));
    let f32_at = |k: usize| f32::from_le_bytes(bytes[24 + k * 4..28 + k * 4].try_into().expect("4 bytes"));
    m[12] = f64_at(0);
    m[13] = f64_at(1);
    m[14] = f64_at(2);
    turn_of([f32_at(0), f32_at(1), f32_at(2), f32_at(3)], m);
}

/// The tile's state as event 71 carries it, made of what of each byte is
/// to be told (`None`: as the tile was made). The form of `sub_14014E6E0`:
/// runs of `0, u32 n` (n bytes as they were) and `1, u32 n, n bytes`.
pub fn encode_changes(bytes: &[Option<u8>]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut at = 0;
    while at < bytes.len() {
        let changed = bytes[at].is_some();
        let run = bytes[at..].iter().take_while(|b| b.is_some() == changed).count();
        out.push(u8::from(changed));
        out.extend((run as u32).to_le_bytes());
        if changed {
            out.extend(bytes[at..at + run].iter().map(|b| b.expect("a changed byte")));
        }
        at += run;
    }
    out
}

/// The changed runs of event 71's state, and how many bytes all its runs
/// cover (`sub_14014E900` reads it so).
pub fn decode_changes(data: &[u8]) -> (Vec<(usize, Vec<u8>)>, usize) {
    let (mut runs, mut at, mut pos) = (Vec::new(), 0usize, 0usize);
    while data.len() - pos >= 5 {
        let kind = data[pos];
        let n = u32::from_le_bytes(data[pos + 1..pos + 5].try_into().expect("4 bytes")) as usize;
        pos += 5;
        match kind {
            1 if n <= data.len() - pos => {
                runs.push((at, data[pos..pos + n].to_vec()));
                pos += n;
            }
            1 => break,
            0 => {}
            _ => break,
        }
        at += n;
    }
    (runs, at)
}

impl TileScene {
    /// The scene of the tile `(x, y)` from its file, as the original makes
    /// it when the tile is activated (`sub_1404797B0`).
    pub fn parse(text: &str, x: i32, y: i32) -> Result<TileScene, String> {
        TileScene::parse_in(text, x, y, crate::ground::season())
    }

    /// The same under the season's flags `season` (settings `+260`):
    /// objects of other seasons are left out (`sub_140471C30`).
    pub fn parse_in(text: &str, x: i32, y: i32, season: u32) -> Result<TileScene, String> {
        let mut objects: Vec<Object> = Vec::new();
        let mut parent_names: Vec<String> = Vec::new();
        let mut lists: Vec<(List, Vec<usize>)> = SECTIONS.iter().map(|(_, l)| (*l, Vec::new())).collect();
        let mut skipped = true;
        xml::walk(text, |path, tag| {
            match path {
                [] if tag.name != "definition" => return Err(format!("the root element is <{}>, not <definition>", tag.name)),
                ["definition", section] => {
                    skipped = true;
                    let Some(slot) = SECTIONS.iter().position(|(s, _)| s == section) else { return Ok(()) };
                    if out_of_season_in(tag.get("seasonal_flags"), season) {
                        return Ok(());
                    }
                    skipped = false;
                    lists[slot].1.push(objects.len());
                    parent_names.push(tag.get("parent_id").unwrap_or("").to_owned());
                    objects.push(Object {
                        list: SECTIONS[slot].1,
                        id: tag.get("id").unwrap_or("").to_owned(),
                        number: 0,
                        parent: None,
                        children: Vec::new(),
                        world: IDENTITY,
                        local: IDENTITY,
                        body: IDENTITY,
                        first: IDENTITY,
                        state: None,
                        base: Vec::new(),
                        touched: false,
                        // UNVERIFIED that a tile's interactables are read
                        // through sub_140227F10, where is_purchased is.
                        purchased: tag.get("is_purchased") == Some("true"),
                        flag_488: true,
                        lit: None,
                        attributes: tag.attributes.iter().map(|(n, v)| ((*n).to_owned(), (*v).to_owned())).collect(),
                        delta_rotation: None,
                        size: None,
                    });
                }
                // sub_1400E2BF0: the first child of that name, x y z.
                ["definition", _, _] if tag.name == "delta_rotation" && !skipped => {
                    let o = objects.last_mut().expect("inside an object");
                    if o.delta_rotation.is_none() {
                        o.delta_rotation = Some(["x", "y", "z"].map(|k| tag.get(k).map(str::to_owned)));
                    }
                }
                ["definition", _, _] if tag.name == "size" && !skipped => {
                    let o = objects.last_mut().expect("inside an object");
                    if o.size.is_none() {
                        o.size = Some(["x", "y", "z"].map(|k| tag.get(k).map(str::to_owned)));
                    }
                }
                ["definition", _, _] if tag.name == "transform" && !skipped => {
                    let matrix = &mut objects.last_mut().expect("inside an object").world;
                    for (name, value) in &tag.attributes {
                        if let [r @ b'0'..=b'3', c @ b'0'..=b'3'] = name.as_bytes() {
                            matrix[((r - b'0') * 4 + (c - b'0')) as usize] =
                                value.trim().parse().map_err(|_| format!("a transform has the value {value:?}"))?;
                        }
                    }
                }
                _ => {}
            }
            Ok(())
        })?;
        let count = objects.len();
        let mut scene = TileScene {
            x,
            y,
            objects,
            doors: Vec::new(),
            switches: Vec::new(),
            lights: Vec::new(),
            sounds: Vec::new(),
            rotations: Vec::new(),
            logic: vec![Logic::Other; count],
            lists,
            state_len: 0,
            recorded: Vec::new(),
            moved: Vec::new(),
        };
        // Numbers (sub_140475740).
        let mut number = 0;
        for list in NUMBERING {
            for &i in scene.list(list).to_vec().iter() {
                number += 1;
                scene.objects[i].number = number;
            }
        }
        // Where the tile is (sub_1404704B0). First the collision objects
        // and meshes hang on what their parent_id names, where the file
        // has both (sub_1401C2B30 -> +344, sub_1401C0CD0).
        for list in [List::PhysicsObjects, List::PhysicsMeshes] {
            for i in scene.list(list).to_vec() {
                scene.link(i, &parent_names[i]);
            }
        }
        // Then every list, in the order its loops go: (1000 x, 0, 1000 y)
        // added to the place; meshes and collision get the world's height
        // too, and `+ 0.0` in each coordinate.
        let (dx, dz) = (f64::from(x) * TILE, f64::from(y) * TILE);
        for (list, members) in &scene.lists {
            let terrain = matches!(list, List::Meshes | List::PhysicsObjects | List::PhysicsMeshes);
            for &i in members {
                let o = &mut scene.objects[i];
                if terrain {
                    o.world[12] = dx + o.world[12] + 0.0;
                    o.world[13] = o.world[13] + 0.0 + WORLD_HEIGHT;
                    o.world[14] = dz + o.world[14] + 0.0;
                } else {
                    o.world[12] = dx + o.world[12];
                    o.world[13] += 0.0;
                    o.world[14] = dz + o.world[14];
                }
                o.body = o.world;
                o.first = o.world;
            }
        }
        // Then the activation (+344) of the other lists, in this order: what
        // hangs on something is taken relative to it where both now are.
        for list in LINKED_AFTER {
            for i in scene.list(list).to_vec() {
                scene.link(i, &parent_names[i]);
            }
        }
        // Interactables' targets (sub_140228460).
        for i in scene.list(List::Interactables).to_vec() {
            let target = scene.objects[i].get("target_object_id").filter(|t| !t.is_empty()).and_then(|t| scene.find(t));
            scene.logic[i] = Logic::Interactable(target);
        }
        // Doors (sub_1401C6BF0, sub_140475D00).
        for i in scene.list(List::DoorLogic).to_vec() {
            let o = &scene.objects[i];
            let name = |n: &str| o.get(n).filter(|v| !v.is_empty()).map(str::to_owned);
            let (movable, a, b, triggered) = (name("target_movable"), name("target_a"), name("target_b"), name("target_triggered"));
            let mut door = Door {
                object: i,
                movable: movable.and_then(|n| scene.find(&n)),
                triggered: triggered.and_then(|n| scene.find(&n)),
                // The ends start at nothing, moved with the tile.
                a: [dx, 0.0, dz],
                b: [dx, 0.0, dz],
                qa: [0.0, 0.0, 0.0, 1.0],
                qb: [0.0, 0.0, 0.0, 1.0],
                // sub_1401C6BF0: every default is the reader's (0 for a
                // missing anim_duration too: the door then gets there in
                // one tick), not the constructor's 100.
                pos_index: o.whole("pos_index", 0),
                pos_factor: o.number("pos_factor", 0.0),
                anim_duration: o.whole("anim_duration", 0),
                anim_delay: o.whole("anim_delay", 0),
                anim_delay_back: o.whole("anim_delay_back", 0),
                is_on: o.truth("is_on"),
                behavior: o.whole("behavior", 0),
                delay: 0,
            };
            if let Some(a) = a.and_then(|n| scene.find(&n)) {
                let w = &scene.objects[a].world;
                door.a = [w[12], w[13], w[14]];
                door.qa = quaternion_of(w);
            }
            if let Some(b) = b.and_then(|n| scene.find(&n)) {
                let w = &scene.objects[b].world;
                door.b = [w[12], w[13], w[14]];
                door.qb = quaternion_of(w);
            }
            scene.logic[i] = Logic::Door(scene.doors.len());
            scene.doors.push(door);
            // Each door puts its movable where it is along (sub_1401C7F70,
            // in the same loop of sub_140475D00).
            scene.door_apply(scene.doors.len() - 1);
        }
        // Turning objects (sub_1401C9160; sub_140475D00's second loop):
        // the target, and how it is turned now, the 3x3 of its transform
        // in f32.
        for i in scene.list(List::RotationLogic).to_vec() {
            let o = &scene.objects[i];
            let target = o.get("target").filter(|v| !v.is_empty()).and_then(|n| scene.find(n));
            let delta = o.delta_rotation.clone().map_or([0.0; 3], |d| d.map(|v| v.map_or(0.0, |v| atof(&v) as f32)));
            let mut base = [0.0f32; 9];
            if let Some(t) = target {
                let w = &scene.objects[t].world;
                base = [w[0], w[1], w[2], w[4], w[5], w[6], w[8], w[9], w[10]].map(|v| v as f32);
            }
            let rotation = Rotation {
                object: i,
                target,
                base,
                rotation: [0.0; 3],
                delta,
                wind: 0.0,
                is_on: o.truth("is_on"),
                use_wind: o.truth("is_use_wind_speed"),
            };
            scene.logic[i] = Logic::Rotation(scene.rotations.len());
            scene.rotations.push(rotation);
        }
        // Lights' logic (sub_1401C86E0; the third loop): the target, then
        // the light put as the logic is (sub_1401C8F30).
        for i in scene.list(List::LightLogic).to_vec() {
            let o = &scene.objects[i];
            let light = LightLogic {
                object: i,
                target: o.get("target").filter(|v| !v.is_empty()).and_then(|n| scene.find(n)),
                is_on: o.truth("is_on"),
                is_flashing: o.truth("is_flashing"),
                flicker_duration: o.whole("flicker_duration", 0),
                flash_on_duration: o.whole("flash_on_duration", 0),
                flash_off_duration: o.whole("flash_off_duration", 0),
                flash: 0,
                flicker: 0,
            };
            let on = light.is_on;
            scene.logic[i] = Logic::Light(scene.lights.len());
            scene.lights.push(light);
            scene.light_set(scene.lights.len() - 1, on);
        }
        for i in scene.list(List::AudioLogic).to_vec() {
            let play_duration = scene.objects[i].whole("play_duration", 0);
            scene.logic[i] = Logic::Sound(scene.sounds.len());
            scene.sounds.push(Sound { object: i, play_duration, left: 0 });
        }
        // Switches (sub_1401C9CF0, sub_140475D00).
        for i in scene.list(List::SwitchLogic).to_vec() {
            let o = &scene.objects[i];
            let mut targets = [None; 8];
            for (k, t) in targets.iter_mut().enumerate() {
                *t = o.get(&format!("target_id_{k}")).filter(|v| !v.is_empty()).and_then(|n| scene.find(n));
            }
            let switch = Switch {
                object: i,
                targets,
                delay: 0,
                trigger_on_delay: o.whole("trigger_on_delay", 0),
                cooldown: 0,
                cooldown_time: o.whole("cooldown_time", 0),
                pending: false,
            };
            scene.logic[i] = Logic::Switch(scene.switches.len());
            scene.switches.push(switch);
        }
        // The state as the tile is now: what differences are taken from.
        let mut at = 0;
        for (list, size) in STATE {
            for i in scene.list(list).to_vec() {
                scene.objects[i].state = Some((at, size));
                at += size;
            }
        }
        scene.state_len = at;
        for i in 0..scene.objects.len() {
            scene.objects[i].base = scene.write(i).unwrap_or_default();
            scene.objects[i].touched = false;
        }
        scene.moved.clear();
        Ok(scene)
    }

    fn list(&self, list: List) -> &[usize] {
        self.lists.iter().find(|(l, _)| *l == list).map_or(&[], |(_, v)| v.as_slice())
    }

    /// The base activation `sub_1401C0CD0`: an object whose `parent_id`
    /// names one of the tile hangs on it, kept as where it is now times the
    /// inverse of where the parent is now.
    fn link(&mut self, i: usize, parent: &str) {
        if parent.is_empty() {
            return;
        }
        if let Some(p) = self.find(parent) {
            self.objects[i].parent = Some(p);
            self.objects[p].children.push(i);
            self.objects[i].local = mul(&self.objects[i].world, &inverse(&self.objects[p].world));
        }
    }

    /// The object a name names, the lists looked through in the order the
    /// file is read. UNVERIFIED: the order the scene's own look-up
    /// (its vtable +0) goes through them in; names repeat in few tiles.
    pub fn find(&self, name: &str) -> Option<usize> {
        self.lists.iter().flat_map(|(_, v)| v.iter().copied()).find(|&i| self.objects[i].id == name)
    }

    /// The workbench area of that name (the scene's look-up by name, which
    /// gives only an edit area, `vt+48`), and the place beside the first
    /// interactable of `interact_type` 2 whose `target_object_id` is its id
    /// (`sub_1406018E0`, 0x140602470..): the interactable's box is
    /// `+-size / 2` (`sub_140227F10`), and the place is `(half x + 1, 0,
    /// 0)` through its transform, the products in the original's order.
    pub fn workbench(&self, name: &[u8]) -> Option<Workbench> {
        let i = self.lists.iter().flat_map(|(_, v)| v.iter().copied()).find(|&i| self.objects[i].id.as_bytes() == name)?;
        let area = &self.objects[i];
        if area.list != List::EditAreas {
            return None;
        }
        let beside = self.list(List::Interactables).iter().map(|&k| &self.objects[k]).find(|o| {
            o.whole("interact_type", 0) == INTERACT_WORKBENCH && o.get("target_object_id").unwrap_or("").as_bytes() == area.id.as_bytes()
        });
        let beside = beside.map(|o| {
            let half = o.size()[0] * 0.5;
            let (min, max) = (f64::from(-half), f64::from(half));
            let out = f64::from(((max - min) * 0.5 + 1.0) as f32);
            let m = &o.world;
            [0, 1, 2].map(|k| out * m[k] + m[4 + k] * 0.0 + m[8 + k] * 0.0 + m[12 + k])
        });
        Some(Workbench { number: area.number, size: area.size(), at: [area.world[12], area.world[13], area.world[14]], beside })
    }

    /// The edit area of a name (the scene's look-up by name, `vt+48`):
    /// where it is (`+8`) and its size (`+512`).
    pub fn edit_area_named(&self, name: &[u8]) -> Option<(Matrix, [f32; 3])> {
        let area = self.objects.iter().find(|o| o.list == List::EditAreas && o.id.as_bytes() == name)?;
        Some((area.world, area.size()))
    }

    /// The places where the tile trades fluid for money: its markers of
    /// `marker_type` 14 (`sub_14021E1E0`, `sub_1404CF020` case 14 of
    /// v1.15.33) - where, `fluid_type` (1, diesel, when not said) and
    /// `fluid_is_sell`. No tile of the game has one; a mod's may.
    pub fn fluid_markers(&self) -> Vec<FluidMarker> {
        let markers = self.list(List::TileMarkers).iter().map(|&k| &self.objects[k]);
        markers
            .filter(|o| o.whole("marker_type", 0) == MARKER_FLUID)
            .map(|o| FluidMarker { at: [o.world[12], o.world[13], o.world[14]], fluid: o.whole("fluid_type", 1), sell: o.truth("fluid_is_sell") })
            .collect()
    }

    /// The edit area of a number (`+288`, the zone id `use_workbench`
    /// names, `sub_140475190` on the tile's scene): where it is (`+8`) and
    /// its size (`+512`).
    pub fn edit_area(&self, number: u32) -> Option<(Matrix, [f32; 3])> {
        let area = self.objects.iter().find(|o| o.list == List::EditAreas && o.number == number)?;
        Some((area.world, area.size()))
    }

    /// The rooms it heats: its mission zones of `zone_type` (`+512`) 4, by
    /// their place and `<size>` (`+516`), as its activation takes them
    /// (v1.15.33 0x1404C4350).
    pub fn halls(&self) -> impl Iterator<Item = crate::hazards::Hall> + '_ {
        let zones = self.objects.iter().filter(|o| o.list == List::MissionZones && o.whole("zone_type", 0) == 4);
        zones.map(|o| crate::hazards::Hall::new(&o.world, o.size()))
    }

    /// The interactable a number names: the object of that number, looked
    /// for in every list (`sub_140475190`), when it is one - its vtable +96
    /// gives itself (`sub_1400C5170`); that of the other 13 classes read
    /// gives nothing (`sub_1400C5160`). UNVERIFIED for screens, workbench
    /// areas, markers, zones, ladders, perches, tracks and rocks, whose
    /// vtables were not found: taken as giving nothing.
    pub fn interactable(&self, number: u32) -> Option<usize> {
        let i = self.objects.iter().position(|o| o.number == number)?;
        (self.objects[i].list == List::Interactables).then_some(i)
    }

    /// Someone used the interactable `number` (event 22, `sub_1405F2F60`):
    /// `press` (the event's flag) uses its target, else lets go of it.
    /// Whether there is such an interactable.
    pub fn use_interactable(&mut self, number: u32, press: bool) -> bool {
        let Some(i) = self.interactable(number) else { return false };
        if press {
            self.trigger(i, 0);
        } else {
            self.release(i, 0);
        }
        true
    }

    /// Vtable +264 of what an object is.
    fn trigger(&mut self, i: usize, depth: u32) {
        if depth > DEPTH {
            return;
        }
        match self.logic[i] {
            Logic::Door(d) => self.door_trigger(d, depth),
            Logic::Switch(s) => {
                // sub_1401CA8B0
                let sw = &mut self.switches[s];
                if sw.delay <= 0 && sw.cooldown <= 0 {
                    sw.delay = sw.trigger_on_delay as i32;
                    sw.pending = true;
                    self.objects[sw.object].touched = true;
                }
            }
            Logic::Interactable(Some(t)) => self.trigger(t, depth + 1),
            Logic::Light(l) => {
                // sub_1401C8DC0: switched over; switched on, it flickers
                // for its flicker duration first.
                let light = &mut self.lights[l];
                light.is_on = !light.is_on;
                if light.is_on {
                    light.flicker = light.flicker_duration;
                }
                let on = light.is_on;
                self.objects[light.object].touched = true;
                self.light_set(l, on);
            }
            Logic::Rotation(r) => {
                // sub_1401C9740
                let rotation = &mut self.rotations[r];
                rotation.is_on = !rotation.is_on;
                self.objects[rotation.object].touched = true;
            }
            Logic::Sound(s) => {
                // sub_14021DE50: one that plays plays on.
                let sound = &mut self.sounds[s];
                if sound.left == 0 {
                    sound.left = sound.play_duration;
                    self.objects[sound.object].touched = true;
                }
            }
            Logic::Interactable(None) | Logic::Other => {}
        }
    }

    /// `sub_1401C8F30`: the light a light's logic works on or off - an omni
    /// light's `+552`, a spot's or tube's `+532`; nothing else.
    fn light_set(&mut self, l: usize, on: bool) {
        let Some(t) = self.lights[l].target else { return };
        let o = &mut self.objects[t];
        if matches!(o.list, List::LightsOmni | List::LightsSpot | List::LightsTube) {
            o.lit = Some(u8::from(on));
            o.touched = true;
        }
    }

    /// Vtable +272.
    fn release(&mut self, i: usize, depth: u32) {
        if depth > DEPTH {
            return;
        }
        match self.logic[i] {
            Logic::Switch(s) => {
                // sub_1401CA8E0
                let sw = &self.switches[s];
                let (idle, targets) = (sw.delay <= 0 && sw.cooldown <= 0, sw.targets);
                if idle {
                    for t in targets.into_iter().flatten() {
                        self.release(t, depth + 1);
                    }
                }
            }
            Logic::Interactable(Some(t)) => self.release(t, depth + 1),
            // Lights', sounds' and turning objects' +272 do nothing
            // (0x1400C5150).
            Logic::Door(_) | Logic::Light(_) | Logic::Rotation(_) | Logic::Sound(_) | Logic::Interactable(None) | Logic::Other => {}
        }
    }

    /// Vtable +280: told whether what it watches stands still.
    fn set_on(&mut self, i: usize, on: bool, depth: u32) {
        if depth > DEPTH {
            return;
        }
        match self.logic[i] {
            Logic::Switch(s) => {
                // sub_1401CA940
                for t in self.switches[s].targets.into_iter().flatten() {
                    self.set_on(t, on, depth + 1);
                }
            }
            // sub_1401C8DF0: used when it is not so already.
            Logic::Light(l) if self.lights[l].is_on != on => self.trigger(i, depth + 1),
            // sub_14021DE70: used, whichever it is told.
            Logic::Sound(_) => self.trigger(i, depth + 1),
            // sub_1401C9590
            Logic::Rotation(r) => {
                self.rotations[r].is_on = on;
                self.objects[self.rotations[r].object].touched = true;
            }
            _ => {}
        }
    }

    /// Vtable +288: whether it is busy.
    fn busy(&self, i: usize, depth: u32) -> bool {
        if depth > DEPTH {
            return false;
        }
        match self.logic[i] {
            Logic::Door(d) => self.doors[d].busy(),
            // sub_1401CAA30
            Logic::Switch(s) => self.switches[s].targets.into_iter().flatten().any(|t| self.busy(t, depth + 1)),
            _ => false,
        }
    }

    /// `sub_1401C7D30`.
    fn door_trigger(&mut self, d: usize, depth: u32) {
        let door = &mut self.doors[d];
        self.objects[door.object].touched = true;
        match door.behavior {
            0 => {
                if door.busy() {
                    return;
                }
                if door.movable.is_some() {
                    door.turn();
                }
            }
            1 => {
                let was = door.is_on;
                door.is_on = !was;
                if was {
                    return;
                }
                if door.movable.is_some() {
                    door.turn();
                }
            }
            _ => return,
        }
        if let Some(t) = door.triggered {
            self.set_on(t, true, depth + 1);
        }
    }

    /// One tick of the tile (`sub_140474B90`) without wind, on a `rand` of
    /// its own (tests).
    pub fn tick(&mut self) {
        self.tick_in([0.0, 0.0], &mut crate::fish::Lcg(0));
    }

    /// One tick of the tile (`sub_140474B90`): `wind` is the ocean's wind
    /// now (`O+49168`, m/s along x and z), `rand` the host's `rand()` the
    /// lights' flicker draws from.
    pub fn tick_in(&mut self, wind: [f32; 2], rand: &mut crate::fish::Lcg) {
        for d in 0..self.doors.len() {
            self.door_tick(d);
        }
        for l in 0..self.lights.len() {
            self.light_tick(l, rand);
        }
        for s in 0..self.sounds.len() {
            // sub_14021DE80
            let object = self.sounds[s].object;
            if self.objects[object].parent.is_none() {
                self.carry(object);
            }
            if self.sounds[s].left != 0 {
                self.sounds[s].left -= 1;
                self.objects[object].touched = true;
            }
        }
        let speed = wind[0] * wind[0] + wind[1] * wind[1];
        let speed = (f64::from(speed.sqrt()) / 60.0) as f32;
        for r in 0..self.rotations.len() {
            self.rotations[r].wind = speed;
            self.rotation_tick(r);
        }
        for s in 0..self.switches.len() {
            self.switch_tick(s);
        }
        for list in CARRY {
            for i in self.list(list).to_vec() {
                if self.objects[i].parent.is_none() {
                    self.carry(i);
                }
            }
        }
    }

    /// `sub_1401C7DF0`.
    fn door_tick(&mut self, d: usize) {
        let object = self.doors[d].object;
        if self.objects[object].parent.is_none() {
            self.carry(object);
        }
        let door = &mut self.doors[d];
        // `cvtsi2ss` of the duration zero-extended to 64 bits: as unsigned;
        // 0 gives an infinite step.
        let step = 1.0f32 / door.anim_duration as f32;
        if door.delay != 0 {
            door.delay -= 1;
            return;
        }
        let moved = match door.pos_index {
            0 if door.pos_factor > 0.0 => {
                door.pos_factor = maxss(door.pos_factor - step, 0.0);
                true
            }
            1 if door.pos_factor < 1.0 => {
                door.pos_factor = minss(door.pos_factor + step, 1.0);
                true
            }
            _ => false,
        };
        if moved {
            self.objects[object].touched = true;
            self.door_apply(d);
        }
        let door = &mut self.doors[d];
        if door.busy() {
            return;
        }
        let on = door.is_on;
        if on && door.movable.is_some() {
            door.turn();
            self.objects[object].touched = true;
        }
        if let Some(t) = self.doors[d].triggered {
            self.set_on(t, on, 1);
        }
    }

    /// `sub_1401C7F70`: the movable where the door is along.
    fn door_apply(&mut self, d: usize) {
        let door = &self.doors[d];
        let Some(movable) = door.movable else { return };
        let q = slerp(door.qa, door.qb, door.pos_factor);
        let mut m = IDENTITY;
        turn_of(q, &mut m);
        let f = f64::from(door.pos_factor);
        m[12] = (door.b[0] - door.a[0]) * f + door.a[0];
        m[13] = (door.b[1] - door.a[1]) * f + door.a[1];
        m[14] = (door.b[2] - door.a[2]) * f + door.a[2];
        self.set_transform(movable, &m);
    }

    /// `sub_1401C8E10`: a light flickers after being switched on - each
    /// tick lit with a chance that grows as `2^(10 (done / duration - 1))`
    /// against `rand() / 32767` - and then is as its logic is; a flashing
    /// one is off for the last `flash_off_duration` ticks of every
    /// `flash_on_duration + flash_off_duration`.
    fn light_tick(&mut self, l: usize, rand: &mut crate::fish::Lcg) {
        let object = self.lights[l].object;
        if self.objects[object].parent.is_none() {
            self.carry(object);
        }
        let light = &mut self.lights[l];
        if light.target.is_none() {
            return;
        }
        if light.flicker != 0 {
            light.flicker -= 1;
            self.objects[object].touched = true;
            if light.flicker != 0 {
                let duration = light.flicker_duration as i32;
                let done = duration.wrapping_sub(light.flicker as i32) as f32 / duration as f32;
                let less = (f64::from(done) - 1.0) as f32;
                // UNVERIFIED that Rust's powf and the CRT's powf agree to
                // the last bit; the draw is the host's rand() anyway.
                let chance = 2.0f32.powf((f64::from(less) * 10.0) as f32);
                let draw = (f64::from(rand.next() as f32) / 32767.0) as f32;
                self.light_set(l, chance + 0.0 >= draw);
            } else {
                let on = light.is_on;
                self.light_set(l, on);
            }
            return;
        }
        if !light.is_flashing {
            return;
        }
        self.objects[object].touched = true;
        if light.flash == 0 {
            light.flash = light.flash_on_duration.wrapping_add(light.flash_off_duration);
            let on = light.is_on;
            self.light_set(l, on);
        } else {
            light.flash -= 1;
            if light.flash < light.flash_off_duration {
                let off = !light.is_on;
                self.light_set(l, off);
            }
        }
    }

    /// `sub_1401C9760`: a turning object turns its target by its delta a
    /// tick (times the wind's speed / 60 when it goes with the wind): the
    /// target's turn is `E(rotation) B`, `B` its turn when the tile was
    /// made, its place kept.
    fn rotation_tick(&mut self, r: usize) {
        let rot = &self.rotations[r];
        let Some(target) = rot.target else { return };
        let object = rot.object;
        if self.objects[object].parent.is_none() {
            self.carry(object);
        }
        let rot = &mut self.rotations[r];
        if !rot.is_on {
            return;
        }
        if rot.use_wind {
            let w = rot.wind;
            rot.rotation = [w * rot.delta[0] + rot.rotation[0], rot.delta[1] * w + rot.rotation[1], rot.delta[2] * w + rot.rotation[2]];
        } else {
            rot.rotation = [rot.delta[0] + rot.rotation[0], rot.delta[1] + rot.rotation[1], rot.delta[2] + rot.rotation[2]];
        }
        let m = turned(euler(rot.rotation), &rot.base);
        let mut t = self.objects[target].world;
        for (k, at) in [0, 1, 2, 4, 5, 6, 8, 9, 10].into_iter().enumerate() {
            t[at] = f64::from(m[k]);
        }
        self.set_transform(target, &t);
        self.objects[object].touched = true;
        // The original's wrap: past 2 pi less 2 pi - and below it plus
        // 2 pi (the same constant both ways, 0x1401c997c ..): every turn
        // under 2 pi is put a whole turn on, every tick. Kept as it is.
        let rot = &mut self.rotations[r];
        for a in &mut rot.rotation {
            if *a > TURN {
                *a -= TURN;
            } else if TURN > *a {
                *a += TURN;
            }
        }
    }

    /// `sub_1401CA990`.
    fn switch_tick(&mut self, s: usize) {
        let object = self.switches[s].object;
        if self.objects[object].parent.is_none() {
            self.carry(object);
        }
        let sw = &mut self.switches[s];
        if sw.delay > 0 {
            sw.delay -= 1;
        } else if sw.cooldown > 0 {
            sw.cooldown -= 1;
        } else if sw.pending {
            sw.cooldown = sw.cooldown_time as i32;
            sw.pending = false;
            for t in sw.targets.into_iter().flatten() {
                self.trigger(t, 1);
            }
        } else {
            return;
        }
        self.objects[object].touched = true;
    }

    /// `sub_1401C0E10`: what hangs on `i` put where it now is.
    fn carry(&mut self, i: usize) {
        for k in 0..self.objects[i].children.len() {
            let c = self.objects[i].children[k];
            let m = mul(&self.objects[c].local, &self.objects[i].world);
            self.set_transform(c, &m);
            self.carry(c);
        }
    }

    /// `sub_1401C05E0`: an object moved. Its place is taken as it is, its
    /// turn in single precision (vtable +296, then +312); a collision
    /// mesh's body is put where the object is between the two - the new
    /// place, the turn it had (`sub_1401C2A60`).
    fn set_transform(&mut self, i: usize, m: &Matrix) {
        // sub_140121390 refuses a matrix with an infinite element (_Dtest
        // == 1) or one that is not a number (ucomisd at 0x1401213ea).
        if !m.iter().all(|v| v.is_finite()) {
            return;
        }
        let o = &mut self.objects[i];
        if o.world == *m {
            return;
        }
        o.world[12..15].copy_from_slice(&m[12..15]);
        if matches!(o.list, List::PhysicsMeshes | List::PhysicsObjects) && o.body != o.world {
            o.body = o.world;
            self.moved.push(i);
        }
        for r in 0..3 {
            for c in 0..3 {
                o.world[r * 4 + c] = f64::from(m[r * 4 + c] as f32);
            }
        }
        o.touched = true;
    }

    /// What an object writes of itself into the tile's state, for those
    /// written here: interactables, transforms of meshes and collision
    /// meshes, doors and switches.
    fn write(&self, i: usize) -> Option<Vec<u8>> {
        let o = &self.objects[i];
        let mut out = Vec::new();
        match self.logic[i] {
            // sub_140228390
            Logic::Interactable(_) => {
                out.push(u8::from(o.purchased));
                out.push(u8::from(o.flag_488));
            }
            Logic::Door(d) => {
                let door = &self.doors[d];
                out.extend(door.pos_factor.to_le_bytes());
                out.extend(door.delay.to_le_bytes());
                out.push(u8::from(door.is_on));
                out.extend(door.pos_index.to_le_bytes());
            }
            Logic::Switch(s) => {
                let sw = &self.switches[s];
                out.extend(sw.delay.to_le_bytes());
                out.extend(sw.cooldown.to_le_bytes());
                out.push(u8::from(sw.pending));
            }
            Logic::Light(l) => {
                // sub_1401C8A00
                let light = &self.lights[l];
                out.push(u8::from(light.is_on));
                out.push(u8::from(light.is_flashing));
                out.extend(light.flash.to_le_bytes());
                out.extend(light.flicker.to_le_bytes());
            }
            Logic::Rotation(r) => {
                // sub_1401C93E0
                let rot = &self.rotations[r];
                for v in rot.rotation.iter().chain(&rot.delta) {
                    out.extend(v.to_le_bytes());
                }
                out.push(u8::from(rot.is_on));
                out.push(u8::from(rot.use_wind));
            }
            Logic::Sound(s) => out.extend(self.sounds[s].left.to_le_bytes()),
            // sub_1401C45A0, sub_1401C4680: a light's byte, where a light's
            // logic has set it.
            _ if matches!(o.list, List::LightsOmni | List::LightsSpot | List::LightsTube) => out.push(o.lit?),
            _ if matches!(o.list, List::Meshes | List::PhysicsMeshes | List::PhysicsObjects) => {
                write_matrix(&mut out, &o.world);
                write_matrix(&mut out, &o.local);
            }
            _ => return None,
        }
        Some(out)
    }

    /// Takes the world's own state of the tile (as event 71 carries it) as
    /// the original takes a tile's saved state when it activates the tile
    /// (`sub_1404797B0` at 0x140479969: `sub_140478F90` reading the whole
    /// state, the runs applied to what the tile wrote when made): every
    /// object written here reads its bytes back - interactables, the
    /// transforms of meshes and collision (a collision mesh's body put
    /// there at once, its +296), doors (their movable put where they are),
    /// switches. The bytes are kept to be told on as they are until the
    /// server changes the object. Whether a state was taken; fails, taking
    /// nothing, when its runs do not cover the tile's state as worked out
    /// here.
    pub fn restore(&mut self, data: &[u8]) -> Result<bool, String> {
        if data.is_empty() {
            return Ok(false);
        }
        let (runs, covered) = decode_changes(data);
        if covered != self.state_len {
            return Err(format!("the state covers {covered} byte(s), the tile has {}", self.state_len));
        }
        let mut bytes: Vec<Option<u8>> = vec![None; self.state_len];
        for (at, run) in &runs {
            for (k, b) in run.iter().enumerate() {
                bytes[at + k] = Some(*b);
            }
        }
        for (list, _) in STATE {
            for i in self.list(list).to_vec() {
                let Some(state) = self.read(i, &bytes) else { continue };
                match self.logic[i] {
                    Logic::Interactable(_) => {
                        // sub_140228390 reading.
                        let o = &mut self.objects[i];
                        o.purchased = state[0] == 1;
                        o.flag_488 = state[1] == 1;
                    }
                    Logic::Door(d) => {
                        // sub_1401C73B0 reading: then the movable put where
                        // it is.
                        let door = &mut self.doors[d];
                        door.pos_factor = f32::from_le_bytes(state[0..4].try_into().expect("4 bytes"));
                        door.delay = u32::from_le_bytes(state[4..8].try_into().expect("4 bytes"));
                        door.is_on = state[8] == 1;
                        door.pos_index = u32::from_le_bytes(state[9..13].try_into().expect("4 bytes"));
                        self.door_apply(d);
                    }
                    Logic::Switch(s) => {
                        // sub_1401CA010 reading.
                        let sw = &mut self.switches[s];
                        sw.delay = i32::from_le_bytes(state[0..4].try_into().expect("4 bytes"));
                        sw.cooldown = i32::from_le_bytes(state[4..8].try_into().expect("4 bytes"));
                        sw.pending = state[8] == 1;
                    }
                    Logic::Light(l) => {
                        // sub_1401C8A00 reading.
                        let light = &mut self.lights[l];
                        light.is_on = state[0] == 1;
                        light.is_flashing = state[1] == 1;
                        light.flash = u32::from_le_bytes(state[2..6].try_into().expect("4 bytes"));
                        light.flicker = u32::from_le_bytes(state[6..10].try_into().expect("4 bytes"));
                    }
                    Logic::Rotation(r) => {
                        // sub_1401C93E0 reading.
                        let rot = &mut self.rotations[r];
                        let f = |k: usize| f32::from_le_bytes(state[4 * k..4 * k + 4].try_into().expect("4 bytes"));
                        rot.rotation = [f(0), f(1), f(2)];
                        rot.delta = [f(3), f(4), f(5)];
                        rot.is_on = state[24] == 1;
                        rot.use_wind = state[25] == 1;
                    }
                    Logic::Sound(s) => self.sounds[s].left = u32::from_le_bytes(state[0..4].try_into().expect("4 bytes")),
                    Logic::Other if matches!(self.objects[i].list, List::LightsOmni | List::LightsSpot | List::LightsTube) => {
                        self.objects[i].lit = Some(state[0]);
                    }
                    Logic::Other => {
                        // sub_1401C1A80 (meshes), sub_1401C2340 (collision:
                        // then +296, which moves the body).
                        let o = &mut self.objects[i];
                        read_matrix(&state[0..40], &mut o.world);
                        read_matrix(&state[40..80], &mut o.local);
                        if matches!(o.list, List::PhysicsMeshes | List::PhysicsObjects) && o.body != o.world {
                            o.body = o.world;
                            self.moved.push(i);
                        }
                    }
                }
            }
        }
        for o in &mut self.objects {
            o.touched = false;
        }
        self.recorded = runs;
        Ok(true)
    }

    /// An object's bytes of a state: those the state has, the rest as the
    /// tile was made; for the objects written here.
    fn read(&self, i: usize, bytes: &[Option<u8>]) -> Option<Vec<u8>> {
        let (at, size) = self.objects[i].state?;
        let base = &self.objects[i].base;
        if base.len() != size {
            return None;
        }
        Some(bytes[at..at + size].iter().zip(base).map(|(g, b)| g.unwrap_or(*b)).collect())
    }

    /// A bought property's "for sale" sign taken away, as the original does
    /// when it activates a tile with the setting on (`sub_1404797B0` ->
    /// `sub_14047A140`, under byte +9 of `sub_1401B2F70`): each
    /// interactable of `interact_type` 3 is marked bought (`+624` 1, `+488`
    /// 0), and every mesh and collision mesh whose `parent_id` is its id
    /// moved 1000 m down (+296, and the y of where it is from its parent,
    /// `+424`). Physics objects are not looked at.
    pub fn take_signs_away(&mut self) {
        for sign in self.list(List::Interactables).to_vec() {
            let o = &self.objects[sign];
            if o.whole("interact_type", 0) != INTERACT_PURCHASE {
                continue;
            }
            let id = o.id.clone();
            let o = &mut self.objects[sign];
            o.flag_488 = false;
            o.purchased = true;
            o.touched = true;
            for list in [List::Meshes, List::PhysicsMeshes] {
                for i in self.list(list).to_vec() {
                    // The two texts compared as they are (memcmp of the
                    // same length), a missing parent_id as empty.
                    if self.objects[i].get("parent_id").unwrap_or("") != id {
                        continue;
                    }
                    let o = &mut self.objects[i];
                    o.world[12] -= 0.0;
                    o.world[13] -= SOLD_DROP;
                    o.world[14] -= 0.0;
                    o.local[13] -= SOLD_DROP;
                    o.touched = true;
                    if o.list == List::PhysicsMeshes && o.body != o.world {
                        o.body = o.world;
                        self.moved.push(i);
                    }
                }
            }
        }
    }

    /// The tile's state as event 71 carries it: for what the server
    /// changed, the bytes that differ from the tile as it was made; for the
    /// rest, the world's own state where it has one.
    pub fn state(&self) -> Vec<u8> {
        let mut bytes: Vec<Option<u8>> = vec![None; self.state_len];
        for (at, run) in &self.recorded {
            for (k, b) in run.iter().enumerate() {
                if let Some(slot) = bytes.get_mut(at + k) {
                    *slot = Some(*b);
                }
            }
        }
        for (i, o) in self.objects.iter().enumerate() {
            let (Some((at, size)), true) = (o.state, o.touched) else { continue };
            let Some(now) = self.write(i) else { continue };
            for k in 0..size {
                bytes[at + k] = (now[k] != o.base[k]).then_some(now[k]);
            }
        }
        encode_changes(&bytes)
    }

    /// The collision meshes that moved since last asked: for each, how far
    /// from where the tile's file put it (`p` there goes to `p D`).
    pub fn take_moved(&mut self) -> Vec<(MeshKey, Matrix)> {
        let mut moved = std::mem::take(&mut self.moved);
        moved.sort_unstable();
        moved.dedup();
        moved.into_iter().filter_map(|i| Some((self.mesh_key(i)?, self.offset(i)))).collect()
    }

    /// Every collision mesh that hangs on something, with how far it is
    /// from where the tile's file put it.
    pub fn pieces(&self) -> Vec<(MeshKey, Matrix)> {
        (0..self.objects.len()).filter(|&i| self.objects[i].parent.is_some()).filter_map(|i| Some((self.mesh_key(i)?, self.offset(i)))).collect()
    }

    fn mesh_key(&self, i: usize) -> Option<MeshKey> {
        let in_meshes = match self.objects[i].list {
            List::PhysicsMeshes => true,
            List::PhysicsObjects => false,
            _ => return None,
        };
        let list = self.list(self.objects[i].list);
        Some(MeshKey { in_meshes, index: list.iter().position(|&k| k == i)? })
    }

    fn offset(&self, i: usize) -> Matrix {
        let o = &self.objects[i];
        mul(&inverse(&o.first), &o.body)
    }
}

impl Door {
    /// `sub_1401C7F30`: still on its way.
    pub fn busy(&self) -> bool {
        match self.pos_index {
            1 => self.pos_factor != 1.0,
            0 => self.pos_factor != 0.0,
            _ => true,
        }
    }

    /// Toward the other end, after the wait for that way.
    fn turn(&mut self) {
        self.pos_index = self.pos_index.wrapping_sub(1) & 1;
        self.delay = if self.pos_index == 0 { self.anim_delay_back } else { self.anim_delay };
    }
}

/// A transform `p' = p D` as a turn (x, y, z, w) and a place, for a point
/// written as a column (`p' = R p + t`): the physics' form.
pub fn rigid(d: &Matrix) -> ([f64; 4], [f64; 3]) {
    // R's rows are D's columns.
    let r = |row: usize, col: usize| d[col * 4 + row];
    let trace = r(0, 0) + r(1, 1) + r(2, 2);
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [(r(2, 1) - r(1, 2)) / s, (r(0, 2) - r(2, 0)) / s, (r(1, 0) - r(0, 1)) / s, 0.25 * s]
    } else if r(0, 0) > r(1, 1) && r(0, 0) > r(2, 2) {
        let s = (1.0 + r(0, 0) - r(1, 1) - r(2, 2)).sqrt() * 2.0;
        [0.25 * s, (r(0, 1) + r(1, 0)) / s, (r(0, 2) + r(2, 0)) / s, (r(2, 1) - r(1, 2)) / s]
    } else if r(1, 1) > r(2, 2) {
        let s = (1.0 + r(1, 1) - r(0, 0) - r(2, 2)).sqrt() * 2.0;
        [(r(0, 1) + r(1, 0)) / s, 0.25 * s, (r(1, 2) + r(2, 1)) / s, (r(0, 2) - r(2, 0)) / s]
    } else {
        let s = (1.0 + r(2, 2) - r(0, 0) - r(1, 1)).sqrt() * 2.0;
        [(r(0, 2) + r(2, 0)) / s, (r(1, 2) + r(2, 1)) / s, 0.25 * s, (r(1, 0) - r(0, 1)) / s]
    };
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    let q = if n > 0.0 && n.is_finite() { q.map(|v| v / n) } else { [0.0, 0.0, 0.0, 1.0] };
    (q, [d[12], d[13], d[14]])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A tile with a sliding hangar door, its collision mesh hanging on it,
    /// a switch that works it and two interactables: one on the switch,
    /// one on the door; a mesh for sale and a seasonal one.
    const TILE_TEXT: &str = "<?xml version=\"1.0\"?>\n<definition>\
        <meshes>\
          <mesh id=\"door_01\" file_name=\"meshes/door.mesh\"><transform 00=\"0\" 02=\"-1\" 20=\"1\" 22=\"0\" 30=\"10\" 31=\"2\" 32=\"5\"/></mesh>\
          <mesh id=\"xmas\" seasonal_flags=\"2\" file_name=\"meshes/xmas.mesh\"/>\
          <mesh id=\"hall\" file_name=\"meshes/hall.mesh\"/>\
        </meshes>\
        <physics_objects/>\
        <physics_meshes>\
          <physics_mesh id=\"hall_phys\" file_name=\"meshes/hall.phys\"/>\
          <physics_mesh id=\"door_01_phys\" parent_id=\"door_01\" file_name=\"meshes/door.phys\"><transform 00=\"0\" 02=\"-1\" 20=\"1\" 22=\"0\" 30=\"10\" 31=\"2\" 32=\"5\"/></physics_mesh>\
        </physics_meshes>\
        <lights_omni><light id=\"l\"/></lights_omni>\
        <edit_areas><edit_area id=\"e\"/></edit_areas>\
        <interactables>\
          <interactable id=\"doors_interact\" target_object_id=\"doors_logic\" label=\"Doors\"/>\
          <interactable id=\"door_interact\" parent_id=\"door_01\" target_object_id=\"logic1\" label=\"Door\"/>\
        </interactables>\
        <door_logic_nodes>\
          <logic id=\"logic1\" target_a=\"door_01_closed\" target_b=\"door_01_open\" target_movable=\"door_01\" anim_duration=\"4\"/>\
        </door_logic_nodes>\
        <hangar_door_logic_nodes>\
          <logic id=\"doors_logic\" target_id_0=\"logic1\" cooldown_time=\"3\"/>\
        </hangar_door_logic_nodes>\
        <tile_markers>\
          <markers id=\"door_01_closed\" marker_type=\"8\"><transform 00=\"0\" 02=\"-1\" 20=\"1\" 22=\"0\" 30=\"10\" 31=\"2\" 32=\"5\"/></markers>\
          <markers id=\"door_01_open\" marker_type=\"8\"><transform 00=\"0\" 02=\"-1\" 20=\"1\" 22=\"0\" 30=\"10\" 31=\"2\" 32=\"13\"/></markers>\
        </tile_markers>\
        </definition>";

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-5
    }

    /// The heated zone where players of a new world come in (island12): 40
    /// degrees in its box, fewer outside. Six characters of a run on the
    /// original server v1.15.33 felt these over air of 23.9 (the third,
    /// 3 m higher, 22.9), one 5 m farther off in another run 7.5 over 13.5.
    #[test]
    fn a_heated_zone_warms_by_the_distance_from_its_box() {
        let text = "<definition><mission_zones><zone id=\"heater_zone\" zone_type=\"4\">\
            <transform 00=\"0.728361\" 02=\"-0.685193\" 20=\"0.685193\" 22=\"0.728361\" 30=\"-59.119316\" 31=\"24.265381\" 32=\"-1.91925\"/>\
            <size x=\"6.867218\" y=\"6\" z=\"10\"/></zone><zone id=\"other\" zone_type=\"1\"><size x=\"900\" y=\"900\" z=\"900\"/></zone></mission_zones></definition>";
        let scene = TileScene::parse_in(text, 0, 0, 0).unwrap();
        let felt = [
            ([-54.6599, 24.7933, 0.3045], 63.91 - 23.9),
            ([-55.9450, 25.8983, 2.3862], 61.32 - 23.9),
            ([-53.5806, 27.6805, -0.5094], 59.54 - 22.9),
            ([-55.0721, 25.3105, 2.4798], 56.07 - 23.9),
            ([-54.1688, 24.6270, 2.4811], 51.15 - 23.9),
            ([-53.2682, 24.6965, 2.4817], 46.15 - 23.9),
            ([-50.5704, 24.6924, 2.4805], 21.0 - 13.5),
            ([-40.0, 24.7, 2.5], 0.0),
        ];
        for (at, more) in felt {
            let adds = scene.halls().fold(0.0f32, |most, hall| most.max(hall.heat(at)));
            assert!((adds - more).abs() < 0.12, "{at:?}: {adds} and not {more}");
        }
    }

    /// In the season of its flags (settings `+260` bit 1, December) the
    /// seasonal mesh is read: it is numbered among the meshes and writes
    /// its 80 bytes into the tile's state.
    #[test]
    fn a_seasonal_object_is_in_the_tile_only_in_its_season() {
        let out = TileScene::parse_in(TILE_TEXT, 0, 0, 0).unwrap();
        let winter = TileScene::parse_in(TILE_TEXT, 0, 0, 2).unwrap();
        let halloween = TileScene::parse_in(TILE_TEXT, 0, 0, 1).unwrap();
        assert!(out.find("xmas").is_none() && halloween.find("xmas").is_none());
        let xmas = winter.find("xmas").unwrap();
        assert_eq!(winter.objects[xmas].number, 2);
        assert_eq!(winter.state_len, out.state_len + 80);
        assert_eq!(halloween.state_len, out.state_len);
    }

    /// Markers of type 14 trade fluid (`sub_14021E1E0` of v1.15.33): diesel
    /// (1) bought unless the marker says otherwise. No other marker does.
    #[test]
    fn a_tiles_fluid_trade_markers_are_read_with_their_place() {
        assert_eq!(TileScene::parse(TILE_TEXT, 0, 0).unwrap().fluid_markers(), []);
        let more = "<markers id=\"a\" marker_type=\"14\"/>\
          <markers id=\"b\" marker_type=\"14\" fluid_type=\"2\" fluid_is_sell=\"true\"><transform 30=\"7\" 31=\"1.5\" 32=\"-4\"/></markers></tile_markers>";
        let scene = TileScene::parse(&TILE_TEXT.replace("</tile_markers>", more), 2, 0).unwrap();
        let markers = scene.fluid_markers();
        assert_eq!(markers.len(), 2);
        assert_eq!((markers[0].fluid, markers[0].sell), (1, false));
        assert_eq!((markers[1].fluid, markers[1].sell), (2, true));
        assert_eq!([0, 1, 2].map(|i| markers[1].at[i] - markers[0].at[i]), [7.0, 1.5, -4.0]);
        assert_eq!(markers[0].at[0], 2000.0);
    }

    #[test]
    fn a_tiles_objects_are_numbered_placed_and_hung_as_the_original_has_them() {
        let scene = TileScene::parse(TILE_TEXT, -8, 11).unwrap();
        // Meshes first, then lights, workbenches' areas, interactables; the
        // seasonal mesh is gone.
        assert_eq!(scene.objects.iter().filter(|o| o.list == List::Meshes).count(), 2);
        assert_eq!(scene.interactable(5).map(|i| scene.objects[i].id.as_str()), Some("doors_interact"));
        assert_eq!(scene.interactable(6).map(|i| scene.objects[i].id.as_str()), Some("door_interact"));
        // Put where the tile is.
        let door = scene.find("door_01").unwrap();
        assert_eq!(scene.objects[door].world[12..15], [-7990.0, 2.0, 11005.0]);
        let phys = scene.find("door_01_phys").unwrap();
        assert_eq!(scene.objects[phys].parent, Some(door));
        // The state: 2 interactables, 2 meshes, 2 collision meshes, a
        // light, a door, a switch.
        assert_eq!(scene.state_len, 2 * 2 + 2 * 80 + 2 * 80 + 1 + 13 + 9);
        let pieces = scene.pieces();
        assert_eq!(pieces.len(), 1);
        assert_eq!(pieces[0].0, MeshKey { in_meshes: true, index: 1 });
        assert!(pieces[0].1.iter().zip(&IDENTITY).all(|(a, b)| close(*a, *b)), "{pieces:?}");
        // As the tile was made, nothing differs.
        assert_eq!(scene.state(), [&[0u8][..], &(scene.state_len as u32).to_le_bytes()].concat());
    }

    #[test]
    fn a_hangar_door_opens_over_its_time_and_its_collision_mesh_goes_with_it() {
        let mut scene = TileScene::parse(TILE_TEXT, 0, 0).unwrap();
        let phys = scene.find("door_01_phys").unwrap();
        // Used through the switch: it waits no ticks, uses the door and
        // cools down for 3 ticks.
        assert!(scene.use_interactable(5, true));
        assert!(!scene.use_interactable(99, true));
        scene.tick();
        assert_eq!(scene.doors[0].pos_index, 1);
        assert_eq!(scene.switches[0].cooldown, 3);
        // The door moves a quarter a tick (anim_duration 4) from the next
        // tick on, and what hangs on it with it in the same tick.
        let mut along = Vec::new();
        for _ in 0..5 {
            scene.tick();
            along.push((scene.doors[0].pos_factor, scene.objects[phys].world[14]));
        }
        assert_eq!(along.iter().map(|a| a.0).collect::<Vec<_>>(), [0.25, 0.5, 0.75, 1.0, 1.0]);
        assert!(along.iter().map(|a| a.1).zip([7.0, 9.0, 11.0, 13.0, 13.0]).all(|(z, want)| close(z, want)), "{along:?}");
        assert!(!scene.doors[0].busy());
        // The collision mesh is 8 m along z from where the file put it.
        let moved = scene.take_moved();
        assert_eq!(moved.len(), 1);
        let (key, d) = moved[0];
        assert_eq!(key, MeshKey { in_meshes: true, index: 1 });
        assert!(close(d[14], 8.0) && close(d[12], 0.0) && close(d[0], 1.0), "{d:?}");
        let (q, t) = rigid(&d);
        assert!(close(q[3].abs(), 1.0) && close(t[2], 8.0));
        // Used by its own interactable it shuts again.
        scene.use_interactable(6, true);
        assert_eq!(scene.doors[0].pos_index, 0);
        for _ in 0..4 {
            scene.tick();
        }
        assert!(close(scene.objects[phys].world[14], 5.0));
    }

    #[test]
    fn a_door_is_not_turned_while_it_moves_and_waits_its_delay() {
        let mut scene = TileScene::parse(TILE_TEXT, 0, 0).unwrap();
        scene.doors[0].anim_delay = 2;
        scene.use_interactable(6, true);
        assert_eq!((scene.doors[0].pos_index, scene.doors[0].delay), (1, 2));
        scene.tick();
        scene.tick();
        assert_eq!(scene.doors[0].pos_factor, 0.0);
        scene.tick();
        assert_eq!(scene.doors[0].pos_factor, 0.25);
        // Busy: used again, it goes on.
        scene.use_interactable(6, true);
        assert_eq!(scene.doors[0].pos_index, 1);
    }

    #[test]
    fn an_oscillating_door_turns_by_itself_at_each_end() {
        let text = TILE_TEXT.replace("anim_duration=\"4\"", "anim_duration=\"2\" is_on=\"true\" behavior=\"1\"");
        let mut scene = TileScene::parse(&text, 0, 0).unwrap();
        let mut seen = Vec::new();
        for _ in 0..6 {
            scene.tick();
            seen.push((scene.doors[0].pos_index, scene.doors[0].pos_factor));
        }
        assert_eq!(seen, [(1, 0.0), (1, 0.5), (0, 1.0), (0, 0.5), (1, 0.0), (1, 0.5)]);
        // Used, it stops where it is going.
        scene.use_interactable(6, true);
        assert!(!scene.doors[0].is_on);
    }

    #[test]
    fn the_state_tells_what_moved_and_is_taken_back() {
        let mut scene = TileScene::parse(TILE_TEXT, 0, 0).unwrap();
        scene.use_interactable(6, true);
        for _ in 0..4 {
            scene.tick();
        }
        let state = scene.state();
        let (runs, covered) = decode_changes(&state);
        assert_eq!(covered, scene.state_len);
        // The door's own bytes that differ are among those told: open, all
        // the way (1.0 differs from 0.0 in its two high bytes).
        let (at, _) = scene.objects[scene.doors[0].object].state.unwrap();
        let mut bytes = vec![None; scene.state_len];
        for (start, run) in &runs {
            for (k, b) in run.iter().enumerate() {
                bytes[start + k] = Some(*b);
            }
        }
        assert_eq!(bytes[at..at + 4], [None, None, Some(0x80), Some(0x3F)]);
        assert_eq!(bytes[at + 9..at + 13], [Some(1), None, None, None]);
        // A tile made again from it has the door open, its mesh there.
        let mut again = TileScene::parse(TILE_TEXT, 0, 0).unwrap();
        again.restore(&state).unwrap();
        assert_eq!((again.doors[0].pos_index, again.doors[0].pos_factor), (1, 1.0));
        again.tick();
        let phys = again.find("door_01_phys").unwrap();
        assert!(close(again.objects[phys].world[14], 13.0));
        // What it does not cover is not taken.
        assert!(again.restore(&[0, 1, 0, 0, 0]).is_err());
    }

    #[test]
    fn values_are_read_as_the_originals_reader_takes_them() {
        // A missing anim_duration is 0: the door is there in one tick.
        let text = TILE_TEXT.replace(" anim_duration=\"4\"", "");
        let mut scene = TileScene::parse(&text, 0, 0).unwrap();
        assert_eq!(scene.doors[0].anim_duration, 0);
        scene.use_interactable(6, true);
        scene.tick();
        assert_eq!(scene.doors[0].pos_factor, 1.0);
        // is_on only for exactly "true"; numbers as _atoi64 / atof take them.
        for (on, want) in [("true", true), ("1", false), (" true", false), ("True", false)] {
            let text = TILE_TEXT.replace("anim_duration=\"4\"", &format!("anim_duration=\" 12abc\" is_on=\"{on}\" anim_delay=\"-1\" pos_factor=\"0.5x\""));
            let scene = TileScene::parse(&text, 0, 0).unwrap();
            assert_eq!(scene.doors[0].is_on, want, "{on:?}");
            assert_eq!((scene.doors[0].anim_duration, scene.doors[0].anim_delay, scene.doors[0].pos_factor), (12, u32::MAX, 0.5));
        }
        assert_eq!(atoi64("99999999999999999999"), i64::MAX);
        assert_eq!(atoi64("-99999999999999999999") as u32, 0);
        assert_eq!(atoi64("x1"), 0);
        assert_eq!(atof("\t-2.5e1m"), -25.0);
        assert_eq!(atof("."), 0.0);
        // An infinite step is held at the end (minss / maxss).
        assert_eq!((minss(f32::NAN, 1.0), maxss(f32::NAN, 0.0), minss(f32::INFINITY, 1.0)), (1.0, 0.0, 1.0));
    }

    #[test]
    fn collision_hangs_on_its_parent_where_the_file_has_them_before_the_tile_is_placed() {
        // The door is turned, so that the order of placing and hanging
        // could show in the low bits.
        let text = TILE_TEXT.replace(
            "parent_id=\"door_01\" file_name=\"meshes/door.phys\"><transform 00=\"0\" 02=\"-1\" 20=\"1\" 22=\"0\" 30=\"10\" 31=\"2\" 32=\"5\"/>",
            "parent_id=\"door_01\" file_name=\"meshes/door.phys\"><transform 00=\"0\" 02=\"-1\" 20=\"1\" 22=\"0\" 30=\"10.1\" 31=\"2.3\" 32=\"5.7\"/>",
        );
        let mut scene = TileScene::parse(&text, 7, -3).unwrap();
        let phys = scene.find("door_01_phys").unwrap();
        let door = scene.find("door_01").unwrap();
        // As the file has both, before (7000, 0, -3000) is added.
        let mut door_file = IDENTITY;
        (door_file[0], door_file[2], door_file[8], door_file[10]) = (0.0, -1.0, 1.0, 0.0);
        let mut phys_file = door_file;
        (door_file[12], door_file[13], door_file[14]) = (10.0, 2.0, 5.0);
        (phys_file[12], phys_file[13], phys_file[14]) = (10.1, 2.3, 5.7);
        assert_eq!(scene.objects[phys].local, mul(&phys_file, &inverse(&door_file)));
        assert_eq!(scene.objects[phys].world[12..15], [7000.0 + 10.1, 2.3, -3000.0 + 5.7]);
        // A number that names something other than an interactable uses
        // nothing.
        assert!(!scene.use_interactable(scene.objects[door].number, true));
        scene.tick();
        assert_eq!(scene.doors[0].pos_index, 0);
    }

    #[test]
    fn a_saved_state_puts_the_collision_where_it_says_at_once() {
        let mut scene = TileScene::parse(TILE_TEXT, 0, 0).unwrap();
        scene.use_interactable(6, true);
        for _ in 0..4 {
            scene.tick();
        }
        let state = scene.state();
        let mut again = TileScene::parse(TILE_TEXT, 0, 0).unwrap();
        assert_eq!(again.restore(&state), Ok(true));
        // No tick: the collision mesh is open already, and its body moved.
        let phys = again.find("door_01_phys").unwrap();
        assert!(close(again.objects[phys].world[14], 13.0));
        let pieces = again.pieces();
        assert!(close(pieces[0].1[14], 8.0), "{pieces:?}");
        assert!(again.take_moved().iter().any(|(key, d)| key.index == 1 && close(d[14], 8.0)));
        // Told on as it was given.
        assert_eq!(again.state(), state);
        assert_eq!(again.restore(&[]), Ok(false));
    }

    #[test]
    fn a_bought_propertys_sign_goes_down_and_is_told() {
        let text = TILE_TEXT.replace(
            "<physics_mesh id=\"hall_phys\" file_name=\"meshes/hall.phys\"/>",
            "<physics_mesh id=\"hall_phys\" file_name=\"meshes/hall.phys\"/><physics_mesh id=\"sign_phys\" parent_id=\"buy\" file_name=\"meshes/sign.phys\"><transform 31=\"2\"/></physics_mesh>",
        );
        let text = text.replace("<interactables>", "<interactables><interactable id=\"buy\" interact_type=\"3\"/>");
        let mut scene = TileScene::parse(&text, 0, 0).unwrap();
        let sign = scene.find("sign_phys").unwrap();
        let buy = scene.find("buy").unwrap();
        scene.take_signs_away();
        assert_eq!(scene.objects[sign].world[13], 2.0 - 1000.0);
        assert!((scene.objects[buy].purchased, scene.objects[buy].flag_488) == (true, false));
        assert_eq!(scene.take_moved().len(), 1);
        // Told as "01 00" in the interactable's two bytes.
        let (runs, _) = decode_changes(&scene.state());
        let (at, _) = scene.objects[buy].state.unwrap();
        assert!(runs.iter().any(|(start, run)| *start <= at && at + 2 <= start + run.len() && run[at - start..at - start + 2] == [1, 0]), "{runs:?}");
    }

    #[test]
    fn changes_are_written_and_read_in_the_originals_form() {
        let bytes = [None, None, Some(7), Some(8), None];
        let data = encode_changes(&bytes);
        assert_eq!(data, [0, 2, 0, 0, 0, 1, 2, 0, 0, 0, 7, 8, 0, 1, 0, 0, 0]);
        assert_eq!(decode_changes(&data), (vec![(2, vec![7, 8])], 5));
        assert!(encode_changes(&[]).is_empty());
    }

    #[test]
    fn quaternions_go_both_ways_as_the_original_converts_them() {
        // A quarter turn about the vertical (x to -z).
        let mut m = IDENTITY;
        (m[0], m[2], m[8], m[10]) = (0.0, -1.0, 1.0, 0.0);
        let q = quaternion_of(&m);
        let mut back = IDENTITY;
        turn_of(q, &mut back);
        assert!(m.iter().zip(&back).all(|(a, b)| close(*a, *b)), "{back:?}");
        // Halfway between none and that: an eighth.
        let half = slerp([0.0, 0.0, 0.0, 1.0], q, 0.5);
        assert!(close(f64::from(half[3]), (std::f64::consts::PI / 8.0).cos()));
    }

    /// A switch starts a hangar door's sound: it plays its duration out
    /// whatever is pressed meanwhile, and who comes to the tile is told
    /// how much is left (`sub_14021DE50`, `sub_14021DE80`).
    #[test]
    fn a_sounds_logic_counts_its_duration_down() {
        let text = "<definition>\
            <interactables><interactable id=\"sw\" target_object_id=\"motor\"/></interactables>\
            <audio_logic_nodes><logic id=\"motor\" play_duration=\"5\"/></audio_logic_nodes></definition>";
        let mut scene = TileScene::parse(text, 0, 0).unwrap();
        assert_eq!(scene.state_len, 2 + 4);
        let number = scene.objects[scene.find("sw").unwrap()].number;
        scene.tick();
        assert_eq!(scene.sounds[0].left, 0);
        assert!(scene.use_interactable(number, true));
        (0..2).for_each(|_| scene.tick());
        assert!(scene.use_interactable(number, true));
        assert_eq!(scene.sounds[0].left, 3);
        let mut again = TileScene::parse(text, 0, 0).unwrap();
        assert!(again.restore(&scene.state()).unwrap());
        assert_eq!(again.sounds[0].left, 3);
        (0..4).for_each(|_| scene.tick());
        assert_eq!(scene.sounds[0].left, 0);
        assert!(scene.use_interactable(number, true));
        assert_eq!(scene.sounds[0].left, 5);
    }

    const LIGHTS_TEXT: &str = "<definition>\
        <lights_omni><light id=\"lamp\"/><light id=\"beacon\"/><light id=\"loose\"/></lights_omni>\
        <interactables><interactable id=\"sw\" target_object_id=\"lamp_logic\"/></interactables>\
        <light_logic_nodes>\
          <logic id=\"lamp_logic\" target=\"lamp\" flicker_duration=\"10\"/>\
          <logic id=\"beacon_logic\" target=\"beacon\" is_on=\"true\" is_flashing=\"true\" flash_on_duration=\"2\" flash_off_duration=\"3\"/>\
        </light_logic_nodes></definition>";

    /// A light's logic sets its light when the tile is made; used, it is
    /// on and flickers for `flicker_duration` ticks, then stays as its
    /// logic is; a flashing one goes round on and off. A light no logic
    /// works writes nothing of its own.
    #[test]
    fn a_lights_logic_switches_flickers_and_flashes_its_light() {
        let mut scene = TileScene::parse(LIGHTS_TEXT, 0, 0).unwrap();
        // 2 + 1 + 1 + 1 + 10 + 10.
        assert_eq!(scene.state_len, 25);
        let lamp = scene.find("lamp").unwrap();
        let beacon = scene.find("beacon").unwrap();
        assert_eq!((scene.objects[lamp].lit, scene.objects[beacon].lit, scene.objects[scene.find("loose").unwrap()].lit), (Some(0), Some(1), None));
        let number = scene.objects[scene.find("sw").unwrap()].number;
        assert!(scene.use_interactable(number, true));
        assert!(scene.lights[0].is_on);
        assert_eq!((scene.objects[lamp].lit, scene.lights[0].flicker), (Some(1), 10));
        let mut rand = crate::fish::Lcg(0);
        let mut beacon_lit = Vec::new();
        for _ in 0..12 {
            scene.tick_in([0.0, 0.0], &mut rand);
            beacon_lit.push(scene.objects[beacon].lit.unwrap());
        }
        // Nine flickering ticks drew from rand(), the tenth put it on.
        assert_eq!(rand, {
            let mut r = crate::fish::Lcg(0);
            (0..9).for_each(|_| {
                r.next();
            });
            r
        });
        assert_eq!((scene.lights[0].flicker, scene.objects[lamp].lit), (0, Some(1)));
        // Set on at 0 of the count, off for the last three of every six.
        assert_eq!(beacon_lit, [1, 1, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0]);
        // Told and taken back.
        let state = scene.state();
        let mut again = TileScene::parse(LIGHTS_TEXT, 0, 0).unwrap();
        assert!(again.restore(&state).unwrap());
        assert!(again.lights[0].is_on);
        assert_eq!(again.objects[lamp].lit, Some(1));
        assert_eq!(again.lights[1].flash, scene.lights[1].flash);
    }

    const TURNING_TEXT: &str = "<definition>\
        <meshes><mesh id=\"radar\" file_name=\"meshes/radar.mesh\"><transform 30=\"10\"/></mesh></meshes>\
        <physics_meshes><physics_mesh id=\"radar_phys\" parent_id=\"radar\" file_name=\"meshes/radar.phys\"><transform 30=\"15\"/></physics_mesh></physics_meshes>\
        <rotation_logic_nodes>\
          <logic id=\"turn\" target=\"radar\" is_on=\"true\"><transform/><delta_rotation y=\"0.5\"/><delta_rotation y=\"9\"/></logic>\
          <logic id=\"wind\" target=\"nothing\" is_on=\"true\" is_use_wind_speed=\"true\"><delta_rotation x=\"0.25\"/></logic>\
        </rotation_logic_nodes></definition>";

    /// A turning object turns its target by its delta a tick and its
    /// collision goes with it; its angle is put a whole turn on whenever
    /// it is under 2 pi (the original's wrap). One without a target does
    /// not turn.
    #[test]
    fn a_turning_object_turns_its_target_and_the_collision_on_it() {
        let mut scene = TileScene::parse(TURNING_TEXT, 0, 0).unwrap();
        // 2 meshes' 80 + 2 x 26.
        assert_eq!(scene.state_len, 160 + 52);
        assert_eq!(scene.rotations[0].delta, [0.0, 0.5, 0.0]);
        scene.take_moved();
        scene.tick_in([0.0, 60.0], &mut crate::fish::Lcg(0));
        // Every angle under 2 pi a whole turn on, the unturned too.
        assert_eq!(scene.rotations[0].rotation, [TURN, 0.5 + TURN, TURN]);
        assert_eq!(scene.rotations[1].rotation, [0.0; 3]);
        let radar = scene.find("radar").unwrap();
        let w = scene.objects[radar].world;
        assert_eq!((w[0], w[2], w[8], w[10]), (f64::from(0.5f32.cos()), f64::from(-0.5f32.sin()), f64::from(0.5f32.sin()), f64::from(0.5f32.cos())));
        assert_eq!(w[12..15], [10.0, 0.0, 0.0]);
        // The collision mesh 5 m out along the radar's x, carried round.
        let phys = scene.find("radar_phys").unwrap();
        let p = scene.objects[phys].world;
        assert!(close(p[12], 10.0 + 5.0 * f64::from(0.5f32.cos())) && close(p[14], -5.0 * f64::from(0.5f32.sin())), "{p:?}");
        assert_eq!(scene.take_moved().len(), 1);
        // The next tick: 0.5 + 2 pi + 0.5 is over 2 pi, less a turn.
        scene.tick_in([0.0, 0.0], &mut crate::fish::Lcg(0));
        assert_eq!(scene.rotations[0].rotation[1], 0.5 + TURN + 0.5 - TURN);
        // Told and taken back: the angle, and the radar where it is.
        let state = scene.state();
        let mut again = TileScene::parse(TURNING_TEXT, 0, 0).unwrap();
        assert!(again.restore(&state).unwrap());
        assert_eq!(again.rotations[0].rotation, scene.rotations[0].rotation);
        assert!(close(again.objects[radar].world[0], scene.objects[radar].world[0]));
        // Switched off (+264 flips it), it stands.
        let before = scene.objects[radar].world;
        scene.trigger(scene.rotations[0].object, 0);
        scene.tick();
        assert_eq!(scene.objects[radar].world, before);
    }

    /// The wind's speed / 60 a tick times the delta.
    #[test]
    fn a_turning_object_goes_with_the_wind() {
        let text = TURNING_TEXT.replace("target=\"nothing\"", "target=\"radar\"").replace("<logic id=\"turn\" target=\"radar\" is_on=\"true\">", "<logic id=\"turn\" target=\"radar\">");
        let mut scene = TileScene::parse(&text, 0, 0).unwrap();
        scene.tick_in([36.0, 48.0], &mut crate::fish::Lcg(0));
        // |(36, 48)| = 60: the delta once.
        assert_eq!(scene.rotations[1].rotation[0], 0.25 + TURN);
        assert_eq!(scene.rotations[0].rotation, [0.0; 3]);
    }

    pub(crate) const WORKBENCH_TEXT: &str = "<definition>\
        <meshes><mesh id=\"bench_mesh\" file_name=\"meshes/workbench.mesh\"><transform 30=\"1\"/></mesh></meshes>\
        <edit_areas>\
          <edit_area id=\"hangar_edit\" grid_size=\"4\"><transform 30=\"-154.5\" 31=\"28\" 32=\"275.25\"/><size x=\"36.5\" y=\"10\" z=\"35\"/></edit_area>\
          <edit_area id=\"dock_edit\"><transform 30=\"200\"/></edit_area>\
        </edit_areas>\
        <interactables>\
          <interactable id=\"sign\" target_object_id=\"hangar_edit\" interact_type=\"3\"><transform 30=\"5\"/><size x=\"9\"/></interactable>\
          <interactable id=\"bench\" target_object_id=\"hangar_edit\" label=\"Workbench\" interact_type=\"2\">\
            <transform 00=\"0\" 02=\"1\" 20=\"-1\" 22=\"0\" 30=\"-139\" 31=\"24.25\" 32=\"257.5\"/><size x=\"1.5\" y=\"1.8\" z=\"2\"/></interactable>\
        </interactables></definition>";

    /// A workbench is found by its area's name, with its number, size and
    /// place, and the place a metre off the side of the first interactable
    /// of type 2 that opens it, through that one's turn; an area without
    /// such an interactable has none, and a name that is not an area's
    /// gives nothing.
    #[test]
    fn a_workbench_is_its_area_and_the_place_beside_its_interactable() {
        let scene = TileScene::parse(WORKBENCH_TEXT, 1, -2).unwrap();
        let bench = scene.workbench(b"hangar_edit").unwrap();
        // Numbered after the one mesh: the areas 2 and 3.
        assert_eq!((bench.number, bench.size), (2, [36.5, 10.0, 35.0]));
        assert_eq!(bench.at, [1000.0 - 154.5, 28.0, -2000.0 + 275.25]);
        // Half of 1.5 plus a metre along the interactable's x axis, which
        // its turn points along the world's z.
        assert_eq!(bench.beside, Some([1000.0 - 139.0, 24.25, -2000.0 + 257.5 + 1.75]));
        let dock = scene.workbench(b"dock_edit").unwrap();
        assert_eq!((dock.number, dock.size, dock.beside), (3, [0.0; 3], None));
        assert!(scene.workbench(b"bench").is_none());
        assert!(scene.workbench(b"bench_mesh").is_none());
        assert!(scene.workbench(b"").is_none());
    }
}
