//! The volumes of a body: the spaces of air or water that its hull
//! closes in. Each has 64 bytes of state ahead of the body's components,
//! so a layout needs their number, and that is whatever the original's
//! hull generator comes to (`sub_140398270`;
//! `reference/notes/vehicle_state_layout.md`, section 9). This is that
//! generator, step for step, as far as it decides how many volumes there
//! are and which cells are theirs:
//!
//! 1. Every face that keeps water out is entered for its cell, and its
//!    other side for the cell it looks into: squares, quarters of squares,
//!    and slopes through a cell, 58 types in all. The faces of doors come
//!    after those of all components. A square that meets a slope or a
//!    quarter along a diagonal is cut into its four quarters.
//! 2. The outside is walked: from the lowest downward face in the column
//!    of the first one entered, from face to face over their edges, at
//!    each edge taking the first face there is in the order of the
//!    original's table (`faces.in`). Pipes carry the walk on from a face
//!    to the faces at their other ends.
//! 3. Every column of cells is gone up through: what lies between a
//!    downward face of the outside and the next upward one is inside. An
//!    inside cell with nothing in it, no slope and no ceiling gives a
//!    seed for each square around it; fluid ports that open into a space
//!    give one more each.
//! 4. Each seed whose face no walk has come to yet, and whose cell is in
//!    no volume yet, begins a volume: its walls are walked like the
//!    outside, and the cells between its floors and ceilings are its own.
//! 5. A door of which only one side was come to closes a space that got
//!    no seed, and that is a volume too.
//!
//! What is refused, because the original itself would not come to an end
//! or because what it does was not read:
//!
//! * a walk that arrives at an edge with no face to go on to, or at a
//!   face it knows whose edge is in none of its rings: the original goes
//!   round for ever there. It happens to faces that have no other side,
//!   which no component makes but a door whose normal is not along an
//!   axis does;
//! * two rings of edges joined of which one is a single edge, a ring
//!   left empty under another, a seed or a door's other side on a cell
//!   without faces, the walk around a door left without a ring: the
//!   original reads memory it has freed or that is not there;
//! * a face, a pipe or a port further than 510 cells from the grid's
//!   origin, which takes a door or a face far off its part (voxels end
//!   at 255): the widest of the original's grids end there. Beyond 256
//!   cells its narrower grids take a cell for the outermost one of its
//!   row, and so does this;
//! * a door frame whose pieces never come back to the first, a door
//!   whose opening is larger than the grid.
//!
//! Not checked against the original, which no recording of a vehicle
//! with a volume exists of: all of the above is a transcription of its
//! code. What is checked: the recorded tractor has none, and the port
//! agrees with the model the transcription was first made in (in
//! Python, by two readings of the code that were then put together; not
//! kept with the sources) on the game's own thirteen vehicles and on
//! made-up ones, cell for cell.

use std::collections::VecDeque;
use crate::hash::HashMap;
use std::hash::{BuildHasherDefault, Hasher};
use std::sync::Arc;

use super::{facing, step, Grid, INERT, JOINTS};
use crate::blueprint::ComponentPlan;
use crate::definition::{ComponentDefinition, CLASS_MICROPROCESSOR};

include!("faces.in");

type Cell = [i32; 3];

/// What made the original look for a volume.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// An empty cell inside the hull.
    Cell,
    /// A fluid port that opens into a closed space.
    Port,
    /// A door with a closed space behind it.
    Door,
}

/// One volume of a body.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Found {
    pub source: Source,
    /// How many whole cells it has.
    pub cells: u32,
    /// Where its cells are, for its fluid (`crate::fluid`).
    pub shape: Shape,
}

/// The cells of a volume as the fluids need them: the cells its column
/// pass found, in halves (a whole cell is two), their sum and their box.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(super) struct Shape {
    /// How many half cells it has besides its whole ones.
    pub halves: u32,
    pub weight: u64,
    pub sum: [i64; 3],
    pub low: Cell,
    pub high: Cell,
    /// The box of the cells its faces are on (`Cv+0..20`, grown by
    /// `sub_14025DEE0` with each face): of a room of blocks, its walls.
    pub walls: [Cell; 2],
}

impl Shape {
    fn wall(&mut self, faces: &[(Cell, u8)]) {
        let first = faces.first().map_or([0; 3], |(cell, _)| *cell);
        self.walls = faces.iter().fold([first; 2], |[low, high], (cell, _)| [[0, 1, 2].map(|i| low[i].min(cell[i])), [0, 1, 2].map(|i| high[i].max(cell[i]))]);
    }

    fn take(&mut self, cell: Cell, halves: u32) {
        if self.weight == 0 {
            (self.low, self.high) = (cell, cell);
        }
        for axis in 0..3 {
            self.sum[axis] += i64::from(cell[axis]) * i64::from(halves);
            self.low[axis] = self.low[axis].min(cell[axis]);
            self.high[axis] = self.high[axis].max(cell[axis]);
        }
        self.weight += u64::from(halves);
        self.halves += u32::from(halves == 1);
    }
}

const fn set(types: &[u8]) -> u64 {
    let (mut bits, mut i) = (0, 0);
    while i < types.len() {
        bits |= 1 << types[i];
        i += 1;
    }
    bits
}

/// The faces that look down: the walk of the outside starts from one.
const DOWN: u64 = set(&[5, 11, 17, 23, 29, 30, 34, 35, 38, 42, 43, 48, 49, 52, 53, 54, 55]);
/// A square or its quarters on top of a cell, and under it.
const FLOORS: u64 = set(&[4, 10, 16, 22, 28]);
const CEILINGS: u64 = set(&[5, 11, 17, 23, 29]);
/// Slopes that look down, and up.
const SLOPES_DOWN: u64 = set(&[30, 34, 35, 38, 42, 43, 48, 49, 52, 53, 54, 55]);
const SLOPES_UP: u64 = set(&[32, 36, 40, 41, 44, 45, 46, 47, 50, 51, 56, 57]);
/// The six ways a pipe can be open, by the bits of `buoy_pipes`.
const PIPE_WAYS: [Cell; 6] = [[-1, 0, 0], [0, -1, 0], [0, 0, -1], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
/// The side of a cell that a pipe comes in through, as a square's type,
/// by the bit of the way in.
const PIPE_SIDES: [u8; 6] = [1, 3, 5, 0, 2, 4];
/// After this many steps without a new face the walk around a door gives
/// up, and the generator with it.
const STEP_LIMIT: u32 = 1_000_000;
/// The furthest cell from the origin that may have a face: the grids of
/// faces, of doors, of pipes and of the outside are 1024 cells wide.
const REACH: i32 = 510;
/// No edge.
const NONE: u32 = u32::MAX;

const UNKNOWN: &str = "what the original does then is not known";

/// A square and a quarter of the same side in one cell become the four
/// quarters (`sub_140208260`).
fn settle(word: u64, t: u8) -> u64 {
    if t > 29 {
        return word;
    }
    let side = t % 6;
    let quarters = (1u64 << (6 + side)) | (1 << (12 + side)) | (1 << (18 + side)) | (1 << (24 + side));
    let square = 1u64 << side;
    let both = if t <= 5 { word & quarters != 0 } else { word & square != 0 };
    if both {
        (word & !square) | quarters
    } else {
        word
    }
}

/// A hasher for the keys of cells, which are numbers already.
#[derive(Default)]
struct Plain(u64);

impl Hasher for Plain {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for byte in bytes {
            self.write_u32(u32::from(*byte));
        }
    }
    fn write_u32(&mut self, value: u32) {
        let mixed = (u64::from(value) ^ self.0).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        self.0 = mixed ^ (mixed >> 29);
    }
}

type Map<V> = std::collections::HashMap<u32, V, BuildHasherDefault<Plain>>;

/// A cell as it is looked up in the grids that are 512 cells wide - of
/// voxels, of inside cells, of a volume's own faces: their descent has
/// no test of the range (`sub_1406F7570`), so what lies beyond falls on
/// their outermost cells.
fn folded(cell: Cell) -> Cell {
    cell.map(|v| v.clamp(-256, 255))
}

/// A cell as one number. Every cell that is looked up lies within 512 of
/// the origin, which [`Inputs::within_reach`] sees to.
fn key(cell: Cell) -> u32 {
    ((cell[0] + 512) as u32 & 1023) | ((cell[1] + 512) as u32 & 1023) << 10 | ((cell[2] + 512) as u32 & 1023) << 20
}

fn turn(m: &[i32; 9], v: Cell) -> Cell {
    [m[0] * v[0] + m[3] * v[1] + m[6] * v[2], m[1] * v[0] + m[4] * v[1] + m[7] * v[2], m[2] * v[0] + m[5] * v[1] + m[8] * v[2]]
}

fn dot(a: Cell, b: Cell) -> i32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn scaled(v: Cell, by: i32) -> Cell {
    [v[0] * by, v[1] * by, v[2] * by]
}

fn signs(mirror: u8) -> Cell {
    [if mirror & 1 != 0 { -1 } else { 1 }, if mirror & 2 != 0 { -1 } else { 1 }, if mirror & 4 != 0 { -1 } else { 1 }]
}

/// Whether a component is turned a way the original makes faces for:
/// each axis onto an axis (`sub_140239780`).
pub(super) fn is_turn(m: &[i32; 9]) -> bool {
    let a = m.map(|v| i64::from(v).abs());
    (0..3).all(|i| a[3 * i] + a[3 * i + 1] + a[3 * i + 2] == 1 && a[i] + a[i + 3] + a[i + 6] == 1)
}

/// The side a direction looks to, as the type of its square: the first
/// of x, y and z that says (`sub_1403921B0`).
fn side_of(n: Cell) -> Option<u8> {
    match n {
        [1, _, _] => Some(0),
        [-1, _, _] => Some(1),
        [_, 1, _] => Some(2),
        [_, -1, _] => Some(3),
        [_, _, 1] => Some(4),
        [_, _, -1] => Some(5),
        _ => None,
    }
}

/// The frame of a surface: what its own x, y and z are in its
/// definition, y being the way it faces (`sub_14020CD70`).
fn frame(orientation: u32, rotation: u32) -> [i32; 9] {
    let o: [i32; 9] = match orientation {
        0 => [0, -1, 0, 1, 0, 0, 0, 0, 1],
        1 => [0, 1, 0, -1, 0, 0, 0, 0, 1],
        3 => [-1, 0, 0, 0, -1, 0, 0, 0, 1],
        4 => [1, 0, 0, 0, 0, 1, 0, -1, 0],
        5 => [1, 0, 0, 0, 0, -1, 0, 1, 0],
        _ => [1, 0, 0, 0, 1, 0, 0, 0, 1],
    };
    let (c, s) = match rotation {
        1 => (0, 1),
        2 => (-1, 0),
        3 => (0, -1),
        _ => (1, 0),
    };
    let mut m = o;
    for i in 0..3 {
        m[i] = c * o[i] - s * o[6 + i];
        m[6 + i] = s * o[i] + c * o[6 + i];
    }
    m
}

/// A surface of a definition as its mirrored copy has it: which way it
/// faces and how it is turned (`sub_140238C00`, `sub_1402390D0`; one
/// axis after the other, x first).
fn mirrored(orientation: u32, rotation: u32, shape: u32, mirror: u8) -> (u32, u32) {
    const TURNS: [[u32; 4]; 5] = [[3, 2, 1, 0], [1, 0, 3, 2], [0, 3, 2, 1], [2, 1, 0, 3], [1, 0, 2, 3]];
    let (mut orientation, mut rotation) = (orientation, rotation);
    for axis in 0..3 {
        if mirror & (1 << axis) == 0 {
            continue;
        }
        let before = facing(orientation);
        let mut after = before;
        after[axis] = -after[axis];
        orientation = u32::from(side_of(after).unwrap_or(1));
        // Slopes through the middle, and those through corners, turn
        // their own ways.
        let (same, other) = if shape == 6 || (21..=26).contains(&shape) {
            (TURNS[2], TURNS[3])
        } else if matches!(shape, 7 | 8) || (27..=66).contains(&shape) {
            (TURNS[1], TURNS[0])
        } else {
            (TURNS[0], TURNS[1])
        };
        let table = match axis {
            0 => same,
            2 => other,
            _ if before[2] != 0 => other,
            _ => same,
        };
        rotation = table[if (1..=3).contains(&rotation) { rotation as usize } else { 0 }];
    }
    (orientation, rotation)
}

/// The types of face a surface makes on a component turned by `m`: none,
/// one, or two quarters for half a square (`sub_140391D90`,
/// `sub_1403921B0`).
fn types_of(shape: u32, orientation: u32, rotation: u32, m: &[i32; 9]) -> ([u8; 2], usize) {
    const NO: ([u8; 2], usize) = ([0; 2], 0);
    match shape {
        1 | 4 | 5 => side_of(turn(m, facing(orientation))).map_or(NO, |side| ([side, 0], 1)),
        2 => {
            let Some(side) = side_of(turn(m, facing(orientation))) else { return NO };
            let own = frame(orientation, rotation);
            let (x, z) = (turn(m, [own[0], own[1], own[2]]), turn(m, [own[6], own[7], own[8]]));
            // The third axis of the side's own frame.
            let third = match side {
                4 => [0, -1, 0],
                5 => [0, 1, 0],
                _ => [0, 0, 1],
            };
            let pair = match dot(third, z) {
                1 => (6, 12),
                -1 => (18, 24),
                _ if dot(third, x) == -1 => (12, 18),
                _ => (24, 6),
            };
            ([pair.0 + side, pair.1 + side], 2)
        }
        6..=8 => {
            let own = frame(orientation, rotation);
            let n = turn(m, turn(&own, if shape == 6 { [0, 1, 1] } else { [-1, 1, 1] }));
            let range = match shape {
                6 => 30..42,
                7 => 42..50,
                _ => 50..58,
            };
            range.into_iter().find(|t| NORMAL[*t] == n).map_or(NO, |t| ([t as u8, 0], 1))
        }
        _ => NO,
    }
}

/// The opening of a door: the faces it closes, in the order they are
/// entered.
struct Opening {
    faces: Vec<(Cell, u8)>,
    /// A door built from pieces is left out when something stands in its
    /// opening.
    tested: bool,
}

/// What the generator is handed of a body.
#[derive(Default)]
struct Inputs {
    /// The faces of the components in the order they are entered: each
    /// surface's own, then its other side.
    faces: Vec<(Cell, u8)>,
    doors: Vec<Opening>,
    /// The cells that are open as pipes, and to which sides: bit 0 -x,
    /// 1 -y, 2 -z, 3 +x, 4 +y, 5 +z.
    pipes: Vec<(Cell, u8)>,
    /// The seeds of fluid ports: the type of the face, its cell, and the
    /// cell it looks into.
    ports: Vec<(u8, Cell, Cell)>,
    /// Of each component, the other sides of its faces, which setting it
    /// alight lights (`sub_1403A22E0`): the component, the cell, the type.
    sides: Vec<(u32, Cell, u8)>,
}

impl Inputs {
    fn of(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]], grid: &Grid) -> Result<Inputs, String> {
        let mut inputs = Inputs::default();
        // What a kind of component turned one way enters, from where the
        // component is.
        let mut known: HashMap<(usize, u8, [i32; 9]), Vec<(Cell, u8)>> = HashMap::default();
        let enter = |faces: &mut Vec<(Cell, u8)>, at: Cell, t: u8| {
            faces.push((at, t));
            faces.push((if t < 30 { step(at, NORMAL[t as usize]) } else { at }, OPPOSITE[t as usize]));
        };
        for (index, (component, kind)) in components.iter().zip(kinds).enumerate() {
            let m = &component.rotation;
            if !is_turn(m) {
                continue;
            }
            let mirror = component.mirror & 7;
            let first = inputs.faces.len();
            if kind.class == CLASS_MICROPROCESSOR {
                // A plate with a square under each of its cells.
                let [width, length] = plates[index];
                let under = turn(m, [0, if mirror & 2 != 0 { 1 } else { -1 }, 0]);
                if let Some(t) = side_of(under) {
                    for x in 0..width {
                        for z in 0..length {
                            enter(&mut inputs.faces, component.place([x as i32, 0, z as i32]), t);
                        }
                    }
                }
                inputs.sides.extend(inputs.faces[first..].iter().skip(1).step_by(2).map(|(cell, t)| (index as u32, *cell, *t)));
                continue;
            }
            if !kind.buoyancy.is_empty() {
                let calls = known.entry((Arc::as_ptr(kind) as usize, mirror, *m)).or_insert_with(|| {
                    let mut calls = Vec::new();
                    let sign = signs(mirror);
                    for surface in &kind.buoyancy {
                        let (orientation, rotation) = mirrored(surface.orientation, surface.rotation, surface.shape, mirror);
                        let at = turn(m, [0, 1, 2].map(|axis| surface.position[axis] * sign[axis]));
                        let (types, count) = types_of(surface.shape, orientation, rotation, m);
                        for t in &types[..count] {
                            enter(&mut calls, at, *t);
                        }
                    }
                    calls
                });
                inputs.faces.extend(calls.iter().map(|(at, t)| (step(component.position, *at), *t)));
                inputs.sides.extend(inputs.faces[first..].iter().skip(1).step_by(2).map(|(cell, t)| (index as u32, *cell, *t)));
            }
            for (voxel, open) in kind.voxels.iter().zip(&kind.buoy_pipes) {
                if open & 63 == 0 {
                    continue;
                }
                // The ways it is open in the definition, mirrored and
                // turned with the component.
                let sign = signs(mirror);
                let mut ways = 0u8;
                for (bit, way) in PIPE_WAYS.iter().enumerate() {
                    if open >> bit & 1 != 0 {
                        let towards = turn(m, [0, 1, 2].map(|axis| way[axis] * sign[axis]));
                        ways |= 1 << PIPE_WAYS.iter().position(|w| *w == towards).unwrap_or(0);
                    }
                }
                inputs.pipes.push((component.place(voxel.position), ways));
            }
        }
        inputs.doors = openings(components, kinds, grid)?;
        for (component, kind) in components.iter().zip(kinds) {
            if kind.class == super::CLASS_FLUID && !kind.buoyancy.is_empty() && matches!(kind.water_component_type, 0 | 1 | 7) && is_turn(&component.rotation) {
                let m = &component.rotation;
                let out = scaled([m[3], m[4], m[5]], if component.mirror & 2 != 0 { -1 } else { 1 });
                inputs.ports.push((side_of(out).unwrap_or(0), component.position, step(component.position, out)));
            }
        }
        inputs.within_reach()?;
        Ok(inputs)
    }

    /// Refuses what lies where the original's grids end.
    fn within_reach(&self) -> Result<(), String> {
        let faces = self.faces.iter().chain(self.doors.iter().flat_map(|door| &door.faces)).map(|(cell, _)| cell);
        let ports = self.ports.iter().map(|(_, cell, _)| cell);
        let pipes = self.pipes.iter().map(|(cell, _)| cell);
        match faces.chain(pipes).chain(ports).find(|cell| cell.iter().any(|v| !(-REACH..=REACH).contains(v))) {
            Some(cell) => Err(format!("the hull has a face, a pipe or a port in the cell {cell:?}, where the original's grids end: {UNKNOWN}")),
            None => Ok(()),
        }
    }
}

/// A door object of a body's hull (`sub_1403C5CF0`, an 0x80-byte record
/// in `body+4896`), in the original's terms: the faces it closes run from
/// `base` (`D+92`) `side_dist` + 1 cells along `side` (`D+60`, `D+84`)
/// and `up_dist` + 1 along `up` (`D+72`, `D+88`), looking along `normal`
/// (`D+48`). A custom frame's object (`custom`, test flag `D+120`) is
/// given to the last controller piece (`custom_door_type` 4) its ring
/// passes (0x1403C68BE: `controller+328 = D`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DoorObject {
    pub normal: Cell,
    pub side: Cell,
    pub up: Cell,
    pub side_dist: i32,
    pub up_dist: i32,
    pub base: Cell,
    pub custom: bool,
    pub controller: Option<usize>,
    /// The component of a door that is one (classes 13, 29, 50, 51), whose
    /// tick says whether it is open (`[comp+752]+122`).
    pub door: Option<usize>,
    /// The joint half of a turret ring (`[comp+1008]`), which is open from
    /// the start and stays so (`D+122` = 1, 0x140419C00).
    pub ring: Option<usize>,
}

/// A door as the walks of a body's hull found it (0xB0 bytes, in
/// `B+2096` = `body+3856`, made in `sub_1403EC5A0`): the way of water and
/// gas between two volumes of the body, or a volume and the outside.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Portal {
    /// The volume of the walk that came to it first (`+72`) and of the one
    /// that came to its other side (`+80`), counted within the body;
    /// `None` for the outside - and for the other side of a door no walk
    /// came to but by that very face, as the original leaves it.
    pub a: Option<u32>,
    pub b: Option<u32>,
    /// Its door object (`+88`), counted within the body.
    pub door: u32,
    /// The corners of its opening (`+104..+148`), metres from the origin
    /// of the grid.
    pub corners: [[f32; 3]; 4],
    /// `D+84` and `D+88`: the cells of the opening each way, less one.
    pub side_dist: i32,
    pub up_dist: i32,
}

impl Portal {
    /// The record of a door that a walk came to, its other side not known
    /// yet. The corners in the original's order of f32 operations.
    fn of(a: Option<u32>, door: u32, object: &DoorObject) -> Portal {
        let f = |v: Cell| v.map(|v| v as f32);
        let (side, up, base) = (f(object.side), f(object.up), f(object.base));
        let (along, tall) = (object.side_dist as f32 + 1.0, object.up_dist as f32 + 1.0);
        let first = [0, 1, 2].map(|i| (base[i] - side[i] * 0.5) - up[i] * 0.5);
        let corners = [
            first.map(|v| v * 0.25),
            [0, 1, 2].map(|i| (first[i] + side[i] * along) * 0.25),
            [0, 1, 2].map(|i| (first[i] + up[i] * tall) * 0.25),
            [0, 1, 2].map(|i| (tall * up[i] + (first[i] + along * side[i])) * 0.25),
        ];
        Portal { a, b: None, door, corners, side_dist: object.side_dist, up_dist: object.up_dist }
    }
}

/// A panel mount of a body (`body+4872`, 0x50 bytes, 0x1403C7129): a
/// closed ring of door panels (`custom_door_type` 2, 3, or a joint's "b"
/// half of type 5) - `normal` `+16`, `side` `+28`, `up` `+40`,
/// `side_dist` `+52`, `up_dist` `+56`, `base` `+60` (the box's low
/// corner, not moved in as a frame's is).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PanelMount {
    pub normal: Cell,
    pub side: Cell,
    pub up: Cell,
    pub side_dist: i32,
    pub up_dist: i32,
    pub base: Cell,
}

/// A closed ring of pieces: the first corner's normal and two directions,
/// the box over every piece's ends, and the last controller met on the
/// way round.
struct Ring {
    normal: Cell,
    side: Cell,
    up: Cell,
    low: Cell,
    high: Cell,
    controller: Option<usize>,
}

/// The closed rings of frames (`panels` false: corners of type 1, pieces
/// of type 0, 1, 4 and joint "a" halves of type 5, geometry
/// `sub_1403C7AF0`) or of panels (`panels` true: corners of type 3,
/// pieces 2, 3 and joint "b" halves of type 5, `sub_1403C7F90`) of a
/// body, from each corner still in the list (functional-ring order) along
/// its pieces until it comes back to the corner's other end; a corner
/// passed is taken off the list (0x1403C5FCB.., 0x1403C6E0E..).
fn rings(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], grid: &Grid, panels: bool) -> Result<Vec<Ring>, String> {
    let corner_type = if panels { 3 } else { 1 };
    // (end A, end B, direction out of A, direction out of B, normal).
    let piece = |index: usize| -> (Cell, Cell, Cell, Cell, Cell) {
        let (component, m) = (&components[index], &components[index].rotation);
        let [sx, sy, sz] = signs(component.mirror & 7);
        let (x, y, z) = (scaled([m[0], m[1], m[2]], sx), scaled([m[3], m[4], m[5]], sy), scaled([m[6], m[7], m[8]], sz));
        let (at, back) = (component.position, |v: Cell| scaled(v, -1));
        match (panels, kinds[index].custom_door_type) {
            (false, 0) => (at, at, back(x), x, z),
            (false, 1) => (step(at, back(x)), step(at, y), back(x), y, z),
            (false, 4) => (at, step(at, back(x)), x, back(x), z),
            (false, 5) => (step(step(at, y), back(z)), step(step(at, y), z), back(z), z, x),
            (true, 2) => (at, at, back(x), x, z),
            (true, 3) => (at, at, back(x), y, z),
            // `a7 = (+48..+56) * (2 * (mirror x == 0) - 1)`: +X unmirrored.
            (true, 5) => (step(at, back(z)), step(at, z), back(z), z, x),
            _ => ([0; 3], [0; 3], [0; 3], [0; 3], [0; 3]),
        }
    };
    let functional = |index: &usize| !INERT.contains(&kinds[*index].class);
    let mut corners: Vec<usize> = (0..components.len()).filter(functional).filter(|i| kinds[*i].class == 30 && kinds[*i].custom_door_type == corner_type).collect();
    let mut rings = Vec::new();
    while let Some(&first) = corners.first() {
        let (mut a, end, mut along, up, normal) = piece(first);
        let side = along;
        let (mut low, mut high) = (components[first].position, components[first].position);
        let mut reach = |cells: [Cell; 2]| {
            for cell in cells {
                for axis in 0..3 {
                    low[axis] = low[axis].min(cell[axis]);
                    high[axis] = high[axis].max(cell[axis]);
                }
            }
        };
        reach([a, end]);
        let (mut closed, mut pieces, mut controller) = (true, 0, None);
        loop {
            let next = step(a, along);
            if next == end {
                break;
            }
            pieces += 1;
            if pieces > 100_000 {
                return Err("the pieces of a door frame never come back to the first: the original would not come to an end".into());
            }
            let Some(other) = grid.owner(next) else {
                closed = false;
                break;
            };
            let kind = &kinds[other];
            let fits = match (panels, kind.class) {
                (false, 30) => matches!(kind.custom_door_type, 0 | 1 | 4),
                (true, 30) => matches!(kind.custom_door_type, 2 | 3),
                (false, class) => JOINTS.contains(&class) && kind.custom_door_type == 5 && kind.flags & 0x40 != 0,
                (true, class) => JOINTS.contains(&class) && kind.custom_door_type == 5 && kind.flags & 0x80 != 0,
            };
            if !fits {
                closed = false;
                break;
            }
            // 0x1403C6546: the controller the ring is to be given to.
            if !panels && kind.class == 30 && kind.custom_door_type == 4 {
                controller = Some(other);
            }
            let (mut a2, mut b2, mut along2, mut out2, normal2) = piece(other);
            if next == b2 && along == scaled(out2, -1) {
                (a2, b2, along2, out2) = (b2, a2, out2, along2);
            }
            if next != a2 || along != scaled(along2, -1) || normal != normal2 {
                closed = false;
                break;
            }
            reach([a2, b2]);
            (a, along) = (b2, out2);
            if kind.class == 30 && kind.custom_door_type == corner_type {
                if let Some(place) = corners.iter().position(|c| *c == other) {
                    corners.remove(place);
                }
            }
        }
        if closed {
            rings.push(Ring { normal, side, up, low, high, controller });
        }
        if corners.first() == Some(&first) {
            corners.remove(0);
        }
    }
    Ok(rings)
}

/// A ring's extent along its two directions, each turned to point into
/// the box (`D+84`, `D+88`; `+52`, `+56` of a mount).
fn spans(ring: &Ring) -> (Cell, i32, Cell, i32) {
    let size = [ring.high[0] - ring.low[0], ring.high[1] - ring.low[1], ring.high[2] - ring.low[2]];
    let span = |v: Cell| -> i32 { (0..3).map(|axis| size[axis].wrapping_mul(v[axis])).fold(0i32, |a, b| a.wrapping_add(b)) };
    let (mut side, mut up) = (ring.side, ring.up);
    let (mut across, mut tall) = (span(side), span(up));
    if across < 0 {
        (side, across) = (scaled(side, -1), -across);
    }
    if tall < 0 {
        (up, tall) = (scaled(up, -1), -tall);
    }
    (side, across, up, tall)
}

/// The door objects of a body in the original's order (`sub_1403C5CF0`):
/// those of closed rings of frames, then the doors that are one component
/// (classes 13, 29, 50, 51), then turret rings.
pub(crate) fn door_objects(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], grid: &Grid) -> Result<Vec<DoorObject>, String> {
    const DOORS: [u32; 4] = [13, 29, 50, 51];
    let mut doors = Vec::new();
    for ring in rings(components, kinds, grid, false)? {
        let (side, across, up, tall) = spans(&ring);
        // 0x1403C6855..: moved in by one cell along both, two cells
        // shorter.
        let base = step(step(ring.low, side), up);
        doors.push(DoorObject { normal: ring.normal, side, up, side_dist: across - 2, up_dist: tall - 2, base, custom: true, controller: ring.controller, door: None, ring: None });
    }
    // Doors and turret rings: the opening is their definition's.
    let whole = |index: usize| -> DoorObject {
        let (component, door) = (&components[index], &kinds[index].door);
        let sign = signs(component.mirror & 7);
        let placed = |v: Cell| turn(&component.rotation, [0, 1, 2].map(|axis| v[axis] * sign[axis]));
        DoorObject {
            normal: placed(door.normal),
            side: placed(door.side),
            up: placed(door.up),
            side_dist: door.side_dist as i32,
            up_dist: door.up_dist as i32,
            base: component.place(door.base),
            custom: false,
            controller: None,
            door: None,
            ring: None,
        }
    };
    for index in (0..components.len()).filter(|i| DOORS.contains(&kinds[*i].class)) {
        doors.push(DoorObject { door: Some(index), ..whole(index) });
    }
    for index in (0..components.len()).filter(|i| JOINTS.contains(&kinds[*i].class) && components[*i].definition.contains("multibody_turret")) {
        doors.push(DoorObject { ring: Some(index), ..whole(index) });
    }
    Ok(doors)
}

/// The panel mounts of a body (0x1403C6E0E..0x1403C72C4): one for each
/// closed ring of panels.
pub(crate) fn panel_mounts(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], grid: &Grid) -> Result<Vec<PanelMount>, String> {
    Ok(rings(components, kinds, grid, true)?
        .iter()
        .map(|ring| {
            let (side, across, up, tall) = spans(ring);
            PanelMount { normal: ring.normal, side, up, side_dist: across, up_dist: tall, base: ring.low }
        })
        .collect())
}

/// The doors of a body in the original's order (see [`door_objects`]),
/// with the faces each closes.
fn openings(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], grid: &Grid) -> Result<Vec<Opening>, String> {
    // The faces of an opening: from `base`, `across` + 1 cells along
    // `side` and `high` + 1 along `up`, looking along `normal`.
    let faces = |normal: Cell, side: Cell, up: Cell, base: Cell, across: i64, high: i64| -> Result<Vec<(Cell, u8)>, String> {
        let mut faces = Vec::new();
        let Some(t) = side_of(normal) else { return Ok(faces) };
        if across > 2 * i64::from(REACH) || high > 2 * i64::from(REACH) {
            return Err(format!("a door's opening is {} by {} cells, more than the original's grids hold: {UNKNOWN}", across + 1, high + 1));
        }
        for i in 0..=across as i32 {
            for j in 0..=high as i32 {
                let at = step(step(base, scaled(side, i)), scaled(up, j));
                faces.push((at, t));
                faces.push((step(at, normal), OPPOSITE[t as usize]));
            }
        }
        Ok(faces)
    };
    door_objects(components, kinds, grid)?
        .into_iter()
        .map(|d| Ok(Opening { faces: faces(d.normal, d.side, d.up, d.base, i64::from(d.side_dist), i64::from(d.up_dist))?, tested: d.custom }))
        .collect()
}

// What is known of a cell with faces.
#[derive(Clone, Copy, Default)]
struct Node {
    /// The faces there are, a bit for each type.
    present: u64,
    /// Those a walk has come to: of the outside, or of a volume.
    assigned: u64,
    /// Those that are a door's, and those the walk around a door has
    /// come to.
    door: u64,
    taken: u64,
    /// Those of the outside.
    skin: u64,
}

/// An edge of a face in a ring of edges still to be gone over.
#[derive(Clone, Copy)]
struct Edge {
    id: u16,
    cell: Cell,
    prev: u32,
    next: u32,
}

/// The rings of a walk: only the last is worked on, at its head.
#[derive(Default)]
struct Rings {
    edges: Vec<Edge>,
    /// The head of each ring; [`NONE`] for one that is empty.
    heads: Vec<u32>,
}

impl Rings {
    fn clear(&mut self) {
        self.edges.clear();
        self.heads.clear();
    }

    /// A new ring of all the edges of a face, on top.
    fn begin(&mut self, cell: Cell, t: u8) {
        let first = self.edges.len() as u32;
        let ids = FACE_EDGES[t as usize];
        let count = ids.len() as u32;
        for (place, id) in ids.iter().enumerate() {
            let place = place as u32;
            self.edges.push(Edge { id: *id, cell, prev: first + (place + count - 1) % count, next: first + (place + 1) % count });
        }
        self.heads.push(first);
    }

    /// Takes an edge out of a ring.
    fn remove(&mut self, ring: usize, edge: u32) {
        let Edge { prev, next, .. } = self.edges[edge as usize];
        if next == edge {
            self.heads[ring] = NONE;
            return;
        }
        if self.heads[ring] == edge {
            self.heads[ring] = next;
        }
        self.edges[prev as usize].next = next;
        self.edges[next as usize].prev = prev;
    }

    /// Puts the other edges of a new face in the place of the edge it
    /// was come to over, beginning behind the edge of the face that lies
    /// on that one.
    fn expand(&mut self, ring: usize, edge: u32, cell: Cell, t: u8, twin: u16) {
        let ids = FACE_EDGES[t as usize];
        let at = ids.iter().position(|id| *id == twin).unwrap_or(0);
        let mut last = edge;
        for offset in 1..ids.len() {
            let new = self.edges.len() as u32;
            let next = self.edges[last as usize].next;
            self.edges.push(Edge { id: ids[(at + offset) % ids.len()], cell, prev: last, next });
            self.edges[last as usize].next = new;
            self.edges[next as usize].prev = new;
            last = new;
        }
        self.remove(ring, edge);
    }

    /// An edge has come to a face that a walk knows already: the edge of
    /// that face that lies on it is somewhere in the rings, and the two
    /// go. Whether it was found.
    fn meet(&mut self, ring: usize, edge: u32, twin: u16, cell: Cell) -> Result<bool, String> {
        let is_twin = |rings: &Rings, edge: u32| rings.edges[edge as usize].id == twin && rings.edges[edge as usize].cell == cell;
        let Edge { prev, next, .. } = self.edges[edge as usize];
        for beside in [prev, next] {
            if is_twin(self, beside) {
                self.remove(ring, beside);
                self.remove(ring, edge);
                return Ok(true);
            }
        }
        // Further along in its own ring: the ring falls in two.
        if next != edge && prev != edge && next != prev {
            let mut other = self.edges[next as usize].next;
            while other != prev {
                if is_twin(self, other) {
                    let (before, after) = (self.edges[other as usize].prev, self.edges[other as usize].next);
                    self.remove(ring, other);
                    self.remove(ring, edge);
                    self.edges[prev as usize].next = after;
                    self.edges[after as usize].prev = prev;
                    self.edges[before as usize].next = next;
                    self.edges[next as usize].prev = before;
                    self.heads.push(prev);
                    return Ok(true);
                }
                other = self.edges[other as usize].next;
            }
        }
        // In another ring, from the first: the two become one.
        for below in 0..self.heads.len() {
            if below == ring {
                continue;
            }
            let head = self.heads[below];
            if head == NONE {
                return Err("a walk of the hull leaves an empty ring of edges under another: the original reads what is not there".into());
            }
            let mut other = head;
            loop {
                if is_twin(self, other) {
                    let (before, after) = (self.edges[other as usize].prev, self.edges[other as usize].next);
                    if next == edge || after == other {
                        return Err("a walk of the hull joins two rings of edges of which one is a single edge: the original reads memory it has freed".into());
                    }
                    self.remove(ring, edge);
                    self.edges[prev as usize].next = after;
                    self.edges[after as usize].prev = prev;
                    self.edges[before as usize].next = next;
                    self.edges[next as usize].prev = before;
                    self.heads.remove(below);
                    return Ok(true);
                }
                other = self.edges[other as usize].next;
                if other == head {
                    break;
                }
            }
        }
        Ok(false)
    }

    fn len(&self, ring: usize) -> u32 {
        let head = self.heads[ring];
        if head == NONE {
            return 0;
        }
        let (mut count, mut edge) = (1, self.edges[head as usize].next);
        while edge != head {
            count += 1;
            edge = self.edges[edge as usize].next;
        }
        count
    }
}

/// A door in the making: its faces on the side a walk came from, and
/// what lies on their other side.
#[derive(Default)]
struct Doorway {
    near: Vec<(Cell, u8)>,
    /// Whether the cell has faces of a door at all, the cell, the type.
    far: Vec<(bool, Cell, u8)>,
    done: bool,
    /// Its first face's door object, and the volumes on its two sides.
    door: Option<u32>,
    a: Option<u32>,
    b: Option<u32>,
}

/// The generator at work on one body.
struct Hull<'a> {
    voxels: &'a HashMap<Cell, u32>,
    pipes: Map<u8>,
    index: Map<u32>,
    nodes: Vec<Node>,
    /// The box around the cells with faces.
    low: Cell,
    high: Cell,
    /// The cell of the first downward face entered.
    start: Option<Cell>,
    /// Edges entered that run across a side of their cell.
    diagonals: Vec<(Cell, u16)>,
    /// Faces of doors that a walk came to, in the order it did, with the
    /// volume the walk was of (`None`: the outside).
    seen: Vec<(Cell, u8, Option<u32>)>,
    /// The volume of each inside cell, -1 while it has none.
    inside: Map<i32>,
    /// How many cells the outside has inside it.
    enclosed: u32,
    /// Each of them with how many halves of it are inside (1 or 2): the
    /// volume cells of the body's buoyancy, a half of 0.015625 m3 each.
    halves: Vec<(Cell, u8)>,
    found: Vec<Found>,
    /// Whole cells of each volume, in its load order (Cv+224). A type-19
    /// physics_flooder copies only its linked volume's cells into collision.
    whole_by_volume: Vec<Vec<Cell>>,
    /// The cells of the volume being walked.
    shape: Shape,
    /// The faces of the volume being walked.
    walls: Vec<(Cell, u8)>,
    /// The faces of each volume as its own grid has them (`vol+128`).
    volume_faces: Vec<Vec<(Cell, u64)>>,
    /// The faces of doors with their door objects, in the order entered
    /// (`B+1952`: object, cell, type).
    door_faces: Vec<(u32, Cell, u8)>,
    doorways: Vec<Doorway>,
    queue: VecDeque<(Cell, usize, u32)>,
    visited: Vec<Cell>,
}

impl Hull<'_> {
    fn node(&self, cell: Cell) -> Option<usize> {
        self.index.get(&key(cell)).map(|index| *index as usize)
    }

    /// Enters a face (`sub_140391700`).
    fn enter(&mut self, cell: Cell, t: u8, door: bool) {
        let index = match self.node(cell) {
            Some(index) => index,
            None => {
                if self.nodes.is_empty() {
                    (self.low, self.high) = (cell, cell);
                }
                for axis in 0..3 {
                    self.low[axis] = self.low[axis].min(cell[axis]);
                    self.high[axis] = self.high[axis].max(cell[axis]);
                }
                self.index.insert(key(cell), self.nodes.len() as u32);
                self.nodes.push(Node::default());
                self.nodes.len() - 1
            }
        };
        let node = &mut self.nodes[index];
        node.present = settle(node.present | 1 << t, t);
        if door {
            node.door = settle(node.door | 1 << t, t);
        }
        for id in FACE_EDGES[t as usize] {
            let (_, a, b) = EDGES[*id as usize];
            if (0..3).filter(|axis| a[*axis] != b[*axis]).count() == 2 {
                self.diagonals.push((cell, *id));
            }
        }
        if self.start.is_none() && DOWN >> t & 1 != 0 {
            self.start = Some(cell);
        }
    }

    /// Whether something stands in the opening of a door built from
    /// pieces: a face with a corner strictly inside the box between the
    /// middles of the opening's corner cells.
    fn is_blocked(&self, faces: &[(Cell, u8)]) -> bool {
        let (Some((first, _)), Some((last, _))) = (faces.first(), faces.last()) else { return false };
        let low = [0, 1, 2].map(|axis| 2 * first[axis].min(last[axis]));
        let high = [0, 1, 2].map(|axis| 2 * first[axis].max(last[axis]));
        let within = |cell: &Cell, corner: Cell| (0..3).all(|axis| low[axis] < 2 * cell[axis] + corner[axis] && 2 * cell[axis] + corner[axis] < high[axis]);
        faces.iter().any(|(cell, _)| {
            let Some(index) = self.node(*cell) else { return false };
            let present = self.nodes[index].present;
            (0..58).filter(|t| present >> t & 1 != 0).any(|t| {
                FACE_EDGES[t].iter().any(|id| {
                    let (_, a, b) = EDGES[*id as usize];
                    within(cell, a) || within(cell, b)
                })
            })
        })
    }

    /// A face of a door that a walk has come to is noted
    /// (`sub_140391C20`).
    fn note(&mut self, index: usize, cell: Cell, t: u8, outside: bool) {
        if self.nodes[index].door >> t & 1 != 0 {
            self.seen.push((cell, t, if outside { None } else { Some(self.found.len() as u32) }));
        }
    }

    /// From a face that a walk has just come to, through the pipes in
    /// front of it to the faces at their other ends, each of which begins
    /// a ring of its own (`sub_1403A0210`). `outside` for the walk of
    /// the outside, else the faces go to the volume being walked.
    fn through_pipes(&mut self, cell: Cell, t: u8, outside: bool, rings: &mut Rings) {
        if t > 29 || self.pipes.is_empty() {
            return;
        }
        let side = (t % 6) as usize;
        let front = step(cell, NORMAL[t as usize]);
        // The way in, as the bit of the side it comes in through.
        self.queue.clear();
        self.visited.clear();
        self.queue.push_back((front, [0, 3, 1, 4, 2, 5][side], 0));
        self.visited.push(front);
        while let Some((at, entry, depth)) = self.queue.pop_front() {
            if depth > 0 {
                if let Some(index) = self.node(at) {
                    let present = self.nodes[index].present;
                    let back = (0..5u8).map(|quarter| PIPE_SIDES[entry] + 6 * quarter).find(|t| present >> t & 1 != 0);
                    if let Some(t) = back {
                        if self.nodes[index].assigned >> t & 1 == 0 {
                            rings.begin(at, t);
                            self.nodes[index].assigned |= 1 << t;
                            if outside {
                                self.nodes[index].skin |= 1 << t;
                                self.note(index, at, t, true);
                            } else {
                                self.walls.push((at, t));
                            }
                        }
                        continue;
                    }
                }
            }
            let Some(&open) = self.pipes.get(&key(at)) else { continue };
            if open >> entry & 1 == 0 {
                continue;
            }
            for way in (0..6).filter(|way| *way != entry && open >> way & 1 != 0) {
                let next = step(at, PIPE_WAYS[way]);
                if !self.visited.contains(&next) {
                    self.visited.push(next);
                    self.queue.push_back((next, (way + 3) % 6, depth + 1));
                }
            }
        }
    }

    /// One step of a walk (`sub_140396FB0` for the outside,
    /// `sub_14039B190` for a volume): the edge at the head of the last
    /// ring goes on to the first face there is around it.
    fn walk(&mut self, rings: &mut Rings, outside: bool) -> Result<(), String> {
        while let Some(ring) = rings.heads.len().checked_sub(1) {
            let head = rings.heads[ring];
            if head == NONE {
                rings.heads.pop();
                continue;
            }
            let edge = rings.edges[head as usize];
            let next = CANDIDATES[edge.id as usize].iter().find_map(|(offset, twin, t)| {
                let cell = step(edge.cell, *offset);
                self.node(cell).filter(|index| self.nodes[*index].present >> t & 1 != 0).map(|index| (index, cell, *twin, *t))
            });
            let Some((index, cell, twin, t)) = next else {
                return Err(format!("a face of the hull at {:?} has an edge with no face to go on to: the original goes round for ever there", edge.cell));
            };
            if self.nodes[index].assigned >> t & 1 == 0 {
                rings.expand(ring, head, cell, t, twin);
                self.nodes[index].assigned |= 1 << t;
                if outside {
                    self.through_pipes(cell, t, true, rings);
                    self.nodes[index].skin |= 1 << t;
                } else {
                    self.walls.push((cell, t));
                    self.through_pipes(cell, t, false, rings);
                }
                self.note(index, cell, t, outside);
            } else if !rings.meet(ring, head, twin, cell)? {
                return Err(format!("a walk of the hull comes back to the face at {cell:?} over an edge it does not have: the original goes round for ever there"));
            }
        }
        Ok(())
    }

    /// Everything before the volumes (`sub_140395B00`, the walk of the
    /// outside).
    fn outside(&mut self, inputs: &Inputs, rings: &mut Rings) -> Result<(), String> {
        for (cell, t) in &inputs.faces {
            self.enter(*cell, *t, false);
        }
        for (object, door) in inputs.doors.iter().enumerate() {
            if door.tested && self.is_blocked(&door.faces) {
                continue;
            }
            for (cell, t) in &door.faces {
                self.enter(*cell, *t, true);
                self.door_faces.push((object as u32, *cell, *t));
            }
        }
        // A square that shares a diagonal with a slope or a quarter is
        // cut into its quarters.
        for (cell, id) in std::mem::take(&mut self.diagonals) {
            for (offset, _, t) in CANDIDATES[id as usize] {
                if (6..=29).contains(t) {
                    if let Some(index) = self.node(step(cell, *offset)) {
                        self.nodes[index].present = settle(self.nodes[index].present, *t);
                    }
                }
            }
        }
        // The lowest downward face in the column of the first.
        let Some(column) = self.start else { return Ok(()) };
        for z in self.low[2]..=self.high[2] {
            let cell = [column[0], column[1], z];
            let Some(index) = self.node(cell) else { continue };
            let down = self.nodes[index].present & DOWN;
            if down != 0 {
                let t = down.trailing_zeros() as u8;
                rings.begin(cell, t);
                self.nodes[index].assigned |= 1 << t;
                self.through_pipes(cell, t, true, rings);
                self.nodes[index].skin |= 1 << t;
                self.note(index, cell, t, true);
                break;
            }
        }
        self.walk(rings, true)
    }

    /// Which cells are inside the outside, and the seeds among them
    /// (`sub_140397A70`): the type of a square, its cell, and the empty
    /// cell it looks into.
    fn seeds(&mut self) -> Vec<(u8, Cell, Cell)> {
        let mut seeds = Vec::new();
        let mut skin: Vec<(Cell, u64)> = Vec::new();
        for (key, index) in &self.index {
            let node = &self.nodes[*index as usize];
            if node.skin != 0 {
                let coordinate = |shift: u32| (key >> shift & 1023) as i32 - 512;
                skin.push(([coordinate(0), coordinate(10), coordinate(20)], node.skin));
            }
        }
        skin.sort_unstable_by_key(|(cell, _)| *cell);
        // A column at a time, upwards; columns without a face of the
        // outside have nothing inside.
        for column in skin.chunk_by(|a, b| a.0[..2] == b.0[..2]) {
            let at = |z: i32| column.binary_search_by_key(&z, |(cell, _)| cell[2]).map_or(0, |place| column[place].1);
            let (x, y) = (column[0].0[0], column[0].0[1]);
            let last = column[column.len() - 1].0[2];
            let mut inside = false;
            let mut z = column[0].0[2] - 1;
            while z <= self.high[2] + 1 && (inside || z <= last + 1) {
                let (below, here, above) = (at(z - 1), at(z), at(z + 1));
                let (down, up, ceiling) = (here & SLOPES_DOWN != 0, here & SLOPES_UP != 0, above & CEILINGS != 0);
                let cell = [x, y, z];
                let mut halves = 0;
                if inside {
                    if below & FLOORS != 0 {
                        inside = false;
                    } else {
                        halves = 1;
                        if !(down || up || ceiling) && !self.voxels.contains_key(&folded(cell)) {
                            for side in 0..6u8 {
                                let wall = step(cell, scaled(NORMAL[side as usize], -1));
                                if self.node(wall).is_some_and(|index| self.nodes[index].present >> side & 1 != 0) {
                                    seeds.push((side, wall, cell));
                                }
                            }
                        }
                    }
                }
                let mut filled = inside || down;
                if up {
                    filled = false;
                } else if filled {
                    halves += 1;
                }
                inside = ceiling || filled;
                if halves > 0 {
                    self.inside.insert(key(folded(cell)), -1);
                    self.enclosed += 1;
                    // The original adds a volume cell of `halves` x 0.5 x
                    // 0.015625 m3 here, at the cell itself (0x140398128:
                    // the 0.5 steps times `dword_1409AD324`; 0x140398140,
                    // `sub_1406FF4F0` into the octree at B+32).
                    self.halves.push((cell, halves as u8));
                }
                z += 1;
            }
        }
        seeds
    }

    /// The cells of the volume whose faces are in `walls`
    /// (`sub_14020AFF0`): those between its own floors and ceilings.
    /// Those that are inside cells become its own; how many whole ones
    /// it has.
    fn cells(&mut self, volume: i32) -> u32 {
        self.whole_by_volume.push(Vec::new());
        let mut walls = std::mem::take(&mut self.walls);
        self.shape.wall(&walls);
        // At the edge of the grid the original's own way is gone, cell
        // by cell: there its lookups fall on other cells than they name.
        if walls.iter().any(|(cell, _)| folded(*cell) != *cell || !(-254..=253).contains(&cell[2])) {
            let whole = self.cells_at_the_edge(&walls, volume);
            let mut own: Vec<(Cell, u64)> = Vec::new();
            for (cell, t) in &walls {
                let cell = folded(*cell);
                match own.iter_mut().find(|(c, _)| *c == cell) {
                    Some((_, word)) => *word = settle(*word | 1 << t, *t),
                    None => own.push((cell, 1 << t)),
                }
            }
            own.sort_unstable_by_key(|(cell, _)| *cell);
            self.volume_faces.push(own);
            walls.clear();
            self.walls = walls;
            return whole;
        }
        walls.sort_unstable();
        // Its own faces by cell, squares and quarters settled.
        let mut own: Vec<(Cell, u64)> = Vec::new();
        for (cell, t) in &walls {
            match own.last_mut() {
                Some((last, word)) if last == cell => *word = settle(*word | 1 << t, *t),
                _ => own.push((*cell, 1 << t)),
            }
        }
        let top = own.iter().map(|(cell, _)| cell[2]).max().unwrap_or(0);
        self.volume_faces.push(own.clone());
        let mut whole = 0;
        for column in own.chunk_by(|a, b| a.0[..2] == b.0[..2]) {
            let at = |z: i32| column.binary_search_by_key(&z, |(cell, _)| cell[2]).map_or(0, |place| column[place].1);
            let (x, y) = (column[0].0[0], column[0].0[1]);
            let last = column[column.len() - 1].0[2];
            let mut inside = false;
            let mut z = column[0].0[2];
            while z <= top + 1 && (inside || z <= last + 1) {
                let (below, here, above) = (at(z - 1), at(z), at(z + 1));
                if below & FLOORS != 0 {
                    inside = true;
                }
                let mut halves = u32::from(inside);
                let mut filled = inside && here & SLOPES_DOWN == 0;
                if here & SLOPES_UP != 0 {
                    filled = true;
                }
                halves += u32::from(filled);
                inside = filled && above & CEILINGS == 0;
                if halves > 0 {
                    if let Some(of) = self.inside.get_mut(&key([x, y, z])) {
                        *of = volume;
                    }
                    self.shape.take([x, y, z], halves);
                }
                if halves == 2 {
                    self.whole_by_volume.last_mut().unwrap().push([x, y, z]);
                    whole += 1;
                }
                z += 1;
            }
        }
        walls.clear();
        self.walls = walls;
        whole
    }

    /// The same for a volume with a face at the edge of the grid, as the
    /// original goes about it: its faces in a grid of their own, 512
    /// cells wide; a box around the cells that got a place in that grid;
    /// every column of the box, from two cells under it to one above.
    fn cells_at_the_edge(&mut self, walls: &[(Cell, u8)], volume: i32) -> u32 {
        let mut own: HashMap<Cell, u64> = HashMap::default();
        let (mut low, mut high) = ([0; 3], [0; 3]);
        for (cell, t) in walls {
            if !own.contains_key(&folded(*cell)) {
                if own.is_empty() {
                    (low, high) = (*cell, *cell);
                }
                for axis in 0..3 {
                    low[axis] = low[axis].min(cell[axis]);
                    high[axis] = high[axis].max(cell[axis]);
                }
            }
            let word = own.entry(folded(*cell)).or_insert(0);
            *word = settle(*word | 1 << t, *t);
        }
        let at = |cell: Cell| own.get(&folded(cell)).copied().unwrap_or(0);
        let mut whole = 0;
        for x in low[0]..=high[0] {
            for y in low[1]..=high[1] {
                let mut inside = false;
                let mut z = low[2] - 2;
                let (mut below, mut next) = (at([x, y, z]), at([x, y, z + 1]));
                while z <= high[2] + 1 {
                    let (here, above) = (next, at([x, y, z + 1]));
                    next = above;
                    if below & FLOORS != 0 {
                        inside = true;
                    }
                    let mut halves = u32::from(inside);
                    let mut filled = inside && here & SLOPES_DOWN == 0;
                    if here & SLOPES_UP != 0 {
                        filled = true;
                    }
                    halves += u32::from(filled);
                    inside = filled && above & CEILINGS == 0;
                    if halves > 0 {
                        if let Some(of) = self.inside.get_mut(&key(folded([x, y, z]))) {
                            *of = volume;
                        }
                        self.shape.take([x, y, z], halves);
                    }
                    if halves == 2 {
                        self.whole_by_volume.last_mut().unwrap().push([x, y, z]);
                        whole += 1;
                    }
                    below = here;
                    z += 1;
                }
            }
        }
        whole
    }

    /// The volumes that seeds begin (0x14039858F .. 0x140398A55).
    fn from_seeds(&mut self, seeds: &[(u8, Cell, Cell)], ports: usize, rings: &mut Rings) -> Result<(), String> {
        for (place, (t, cell, front)) in seeds.iter().enumerate() {
            let node = self.node(*cell);
            if let Some(index) = node {
                let node = &self.nodes[index];
                if node.present >> t & 1 == 0 || node.assigned >> t & 1 != 0 {
                    continue;
                }
            }
            if self.inside.get(&key(folded(*front))).is_some_and(|of| *of != -1) {
                continue;
            }
            let volume = self.found.len() as i32;
            self.inside.insert(key(folded(*front)), volume);
            let Some(index) = node else {
                return Err(format!("the fluid port at {cell:?} has no face of its own to look for a volume from: the original reads what is not there"));
            };
            rings.clear();
            rings.begin(*cell, *t);
            self.nodes[index].assigned |= 1 << t;
            self.walls.push((*cell, *t));
            self.note(index, *cell, *t, false);
            self.through_pipes(*cell, *t, false, rings);
            self.walk(rings, false)?;
            self.shape = Shape::default();
            let cells = self.cells(volume);
            self.found.push(Found { source: if place < seeds.len() - ports { Source::Cell } else { Source::Port }, cells, shape: self.shape });
        }
        Ok(())
    }

    /// The walk around a door from one of its faces, over the faces of
    /// doors of the same type that lie in one plane with it. Whether it
    /// came to an end; if not the generator stops where it is.
    fn around_door(&mut self, portal: &mut Doorway, cell: Cell, t: u8, rings: &mut Rings) -> Result<bool, String> {
        rings.clear();
        rings.begin(cell, t);
        if let Some(index) = self.node(cell) {
            self.nodes[index].taken |= 1 << t;
        }
        let mut steps = 0u32;
        loop {
            if steps > STEP_LIMIT {
                return Ok(false);
            }
            let Some(ring) = rings.heads.len().checked_sub(1) else {
                return Err("the walk around a door is left without a ring of edges: the original reads what is not there".into());
            };
            let head = rings.heads[ring];
            let mut moved = false;
            if head == NONE {
                rings.heads.pop();
            } else {
                let edge = rings.edges[head as usize];
                let candidates = CANDIDATES[edge.id as usize];
                // The last is the other side of the face itself.
                let next = candidates[..candidates.len() - 1].iter().find_map(|(offset, twin, t)| {
                    let cell = step(edge.cell, *offset);
                    self.node(cell).filter(|index| self.nodes[*index].door >> t & 1 != 0).map(|index| (index, cell, *twin, *t))
                });
                if let Some((index, cell, twin, t)) = next {
                    if t != EDGES[edge.id as usize].0 {
                        // A door's face of another type: no way on.
                    } else if self.nodes[index].taken >> t & 1 == 0 {
                        if let Some(place) = self.seen.iter().position(|seen| (seen.0, seen.1) == (cell, t)) {
                            self.seen.remove(place);
                            portal.near.push((cell, t));
                        }
                        rings.expand(ring, head, cell, t, twin);
                        self.nodes[index].taken |= 1 << t;
                        moved = true;
                    } else {
                        moved = rings.meet(ring, head, twin, cell)?;
                    }
                }
            }
            if moved {
                steps = 0;
            } else {
                steps += 1;
                let Some(ring) = rings.heads.len().checked_sub(1) else {
                    return Err("the walk around a door is left without a ring of edges: the original divides by zero".into());
                };
                let head = rings.heads[ring];
                if head == NONE {
                    return Err("the walk around a door turns an empty ring of edges: the original reads what is not there".into());
                }
                rings.heads[ring] = rings.edges[head as usize].next;
                if rings.heads.len() > 1 {
                    let top = rings.heads.pop().expect("more than one");
                    rings.heads.insert(0, top);
                }
            }
            if rings.heads.len() == 1 && rings.len(0) == steps {
                for (cell, t) in &portal.near {
                    let other = if *t <= 29 { step(*cell, NORMAL[*t as usize]) } else { *cell };
                    let is_door = self.node(other).is_some_and(|index| self.nodes[index].door != 0);
                    portal.far.push((is_door, other, OPPOSITE[*t as usize]));
                }
                return Ok(true);
            }
        }
    }

    /// The volumes behind doors (0x140399522 .. 0x14039AFD6): a door
    /// whose other side no walk came to has one there.
    fn behind_doors(&mut self, rings: &mut Rings) -> Result<(), String> {
        let mut portals = Vec::new();
        let done = self.behind_doors_into(&mut portals, rings);
        self.doorways = portals;
        done
    }

    fn behind_doors_into(&mut self, portals: &mut Vec<Doorway>, rings: &mut Rings) -> Result<(), String> {
        loop {
            // The faces of doors that walks came to, from the last: each
            // is the other side of a door already begun, or begins one.
            while let Some((cell, t, of)) = self.seen.pop() {
                let known = portals.iter().position(|portal| portal.far.iter().any(|far| *far == (true, cell, t)));
                if let Some(known) = known {
                    for (is_door, cell, t) in &portals[known].far {
                        if let Some(place) = self.seen.iter().position(|seen| *is_door && (seen.0, seen.1) == (*cell, *t)) {
                            self.seen.remove(place);
                        }
                    }
                    portals[known].b = of;
                    portals[known].done = true;
                } else {
                    let door = self.door_faces.iter().find(|face| (face.1, face.2) == (cell, t)).map(|face| face.0);
                    let mut portal = Doorway { near: vec![(cell, t)], door, a: of, ..Doorway::default() };
                    let ended = self.around_door(&mut portal, cell, t, rings)?;
                    portals.push(portal);
                    if !ended {
                        return Ok(());
                    }
                }
            }
            let Some(portal) = portals.iter_mut().find(|portal| !portal.done) else { return Ok(()) };
            portal.done = true;
            let (is_door, cell, t) = portal.far[0];
            let index = self.node(cell).filter(|_| is_door);
            let Some(index) = index else {
                return Err(format!("the other side of a door's face at {cell:?} is not a door's: the original reads what is not there"));
            };
            if self.nodes[index].assigned >> t & 1 != 0 {
                continue;
            }
            let volume = self.found.len() as i32;
            self.walls.push((cell, t));
            rings.clear();
            rings.begin(cell, t);
            self.nodes[index].assigned |= 1 << t;
            self.walk(rings, false)?;
            self.shape = Shape::default();
            let cells = self.cells(volume);
            self.found.push(Found { source: Source::Door, cells, shape: self.shape });
        }
    }
}

/// How far the generator got on the way to the volumes, which the tests
/// hold against the model: the faces of the outside, the cells inside
/// it, the seeds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Survey {
    skin: u32,
    inside: u32,
    seeds: u32,
}

/// The volumes of a body, in the order the original has them. `plates`
/// has for each component the width and length it has as a
/// microprocessor.
pub(super) fn of(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]], grid: &Grid) -> Result<Vec<Found>, String> {
    survey(components, kinds, plates, grid).map(|(found, _)| found)
}

/// [`of`], with the volume of each inside cell that has one (`B+2144`),
/// sorted by cell, for [`volume_at`].
/// The third is what the body's fires go by ([`crate::fire::Geometry`]).
/// It is taken from a [`Run`] of the generator.
pub(super) fn with_inside_of(run: &Run) -> Result<(Vec<Found>, Vec<(Cell, u32)>, crate::fire::Geometry), String> {
    let volumes = generated_volumes(run)?;
    Ok((volumes.found.clone(), volumes.inside.clone(), volumes.fire.clone()))
}

/// One run of the hull generator on a body, to its end, with everything
/// its three users take from it: the state's layout ([`with_inside_of`]),
/// the water of the weighing ([`displacing_and_skin`]) and the logic's
/// compartments ([`compartments`]). They used to run it each for
/// themselves on the same body; it is the same walk, step for step, and
/// each takes from it what it took before, at the point it took it, with
/// the errors it had (the water goes on without its compartments when the
/// walk of the volumes fails; the others fail).
pub(super) struct Run {
    /// The body has faces of `<buoyancy_surfaces>` or of doors: without
    /// them its water is nothing, whatever the generator makes of its
    /// ports.
    faced: bool,
    /// The walk of the outside, and what follows it.
    walked: Result<Walked, String>,
}

/// What the generator has when the walk of the outside is done.
struct Walked {
    /// A downward face was entered (`B+1556`).
    down: bool,
    /// The faces of the outside by cell, sorted (only for a faced body).
    skin: Vec<(Cell, u64)>,
    /// The halves of the inside cells, as [`Hull::seeds`] leaves them.
    displaced: Vec<(Cell, u8)>,
    survey: Survey,
    /// The walk of the volumes from the seeds and behind the doors.
    volumes: Result<Walls, String>,
}

/// What the generator has at its end.
struct Walls {
    found: Vec<Found>,
    /// Each inside cell of a volume with that volume, sorted by cell.
    inside: Vec<(Cell, u32)>,
    fire: crate::fire::Geometry,
    /// [`Generated::collision`].
    collision: Vec<Cell>,
    /// The doors that walks came to: the door object, and the volumes on
    /// the two sides ([`Portal`]).
    doorways: Vec<(u32, Option<u32>, Option<u32>)>,
    /// [`Inside`], for a body with volumes.
    cells: Arc<Inside>,
}

/// Every cell inside a body's hull with its volume, as the generator's map
/// has it at the end (`B+2144` = `body+3904`): -1 for a cell of none,
/// which the hull's own blocks are too.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Inside {
    /// By [`key`], sorted.
    cells: Vec<(u32, i32)>,
    /// The first and the last cell each way with a face of the outside (the
    /// box `B+280` is around them), for a body that floats (`B+1556`).
    pub skin: Option<(Cell, Cell)>,
}

impl Inside {
    /// What the map has for a cell; `None` for one outside the hull. A
    /// cell beyond the map is the outermost of its row ([`folded`]).
    pub fn at(&self, cell: Cell) -> Option<i32> {
        let key = key(folded(cell));
        self.cells.binary_search_by_key(&key, |(k, _)| *k).ok().map(|i| self.cells[i].1)
    }

    /// The cells the map has from `from` on, `count` along x, which must
    /// lie within the map: how far along, and the volume.
    pub fn row(&self, from: Cell, count: u32) -> impl Iterator<Item = (u32, i32)> + '_ {
        let first = key(from);
        let at = self.cells.partition_point(|(k, _)| *k < first);
        self.cells[at..].iter().take_while(move |(k, _)| *k < first + count).map(move |(k, volume)| (k - first, *volume))
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }
}

/// The hull generator on a body, to its end ([`Run`]). An error only where
/// both ways of using it failed alike (the inputs).
pub(super) fn run(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]], grid: &Grid) -> Result<Run, String> {
    let inputs = Inputs::of(components, kinds, plates, grid)?;
    let faced = !(inputs.faces.is_empty() && inputs.doors.iter().all(|door| door.faces.is_empty()));
    if !faced && inputs.ports.is_empty() {
        let walls = Walls { found: Vec::new(), inside: Vec::new(), fire: crate::fire::Geometry::default(), collision: Vec::new(), doorways: Vec::new(), cells: Arc::default() };
        let walked = Walked { down: false, skin: Vec::new(), displaced: Vec::new(), survey: Survey::default(), volumes: Ok(walls) };
        return Ok(Run { faced, walked: Ok(walked) });
    }
    let mut hull = Hull::new(&inputs, grid);
    let mut rings = Rings::default();
    if let Err(e) = hull.outside(&inputs, &mut rings) {
        return Ok(Run { faced, walked: Err(e) });
    }
    let down = hull.start.is_some();
    let mut skin: Vec<(Cell, u64)> = if faced {
        hull.index
            .iter()
            .filter_map(|(key, index)| {
                let node = &hull.nodes[*index as usize];
                let coordinate = |shift: u32| (key >> shift & 1023) as i32 - 512;
                (node.skin != 0).then(|| ([coordinate(0), coordinate(10), coordinate(20)], node.skin))
            })
            .collect()
    } else {
        Vec::new()
    };
    skin.sort_unstable_by_key(|(cell, _)| *cell);
    let mut seeds = hull.seeds();
    let displaced = if faced { hull.halves.clone() } else { Vec::new() };
    // The volumes, for which cells are a closed compartment's.
    seeds.extend(&inputs.ports);
    let survey = Survey { skin: hull.nodes.iter().map(|node| node.skin.count_ones()).sum(), inside: hull.enclosed, seeds: seeds.len() as u32 };
    let walked = hull.from_seeds(&seeds, inputs.ports.len(), &mut rings).and_then(|_| hull.behind_doors(&mut rings));
    let volumes = match walked {
        Err(e) => Err(e),
        Ok(()) => {
            // sub_140398270: only an axis-aligned class-24 type-19 component
            // linked to a volume marks it. The volume's Cv+224 list contains
            // exactly the whole cells gathered by sub_14020AFF0; it is copied
            // to the body physics shape once, even if several flooders link it.
            let mut collision = Vec::new();
            let mut marked = vec![false; hull.found.len()];
            for (component, kind) in components.iter().zip(kinds) {
                if kind.class != super::CLASS_FLUID || kind.water_component_type != 19 || !is_turn(&component.rotation) {
                    continue;
                }
                let sample = kind.drive.compartment_sample_pos.map(|v| v as i32);
                if let Some(&volume) = hull.inside.get(&key(folded(component.place(sample)))) {
                    if volume >= 0 {
                        marked[volume as usize] = true;
                    }
                }
            }
            for (marked, cells) in marked.into_iter().zip(&hull.whole_by_volume) {
                if marked {
                    collision.extend_from_slice(cells);
                }
            }
            let decode = |k: u32| [(k & 1023) as i32 - 512, (k >> 10 & 1023) as i32 - 512, (k >> 20 & 1023) as i32 - 512];
            let mut inside: Vec<(Cell, u32)> = hull.inside.iter().filter(|(_, of)| **of >= 0).map(|(k, of)| (decode(*k), *of as u32)).collect();
            inside.sort_unstable();
            let fire = hull.fire_geometry(inputs.sides);
            let doorways = hull.doorways.iter().filter_map(|way| Some((way.door?, way.a, way.b))).collect();
            let mut cells = Vec::new();
            if !hull.found.is_empty() {
                cells.extend(hull.inside.iter().map(|(k, of)| (*k, *of)));
                cells.sort_unstable();
            }
            let around = skin.iter().fold(None, |of: Option<(Cell, Cell)>, (cell, _)| {
                let (low, high) = of.unwrap_or((*cell, *cell));
                Some(([0, 1, 2].map(|i| low[i].min(cell[i])), [0, 1, 2].map(|i| high[i].max(cell[i]))))
            });
            let cells = Arc::new(Inside { cells, skin: around.filter(|_| down) });
            Ok(Walls { found: std::mem::take(&mut hull.found), inside, fire, collision, doorways, cells })
        }
    };
    Ok(Run { faced, walked: Ok(Walked { down, skin, displaced, survey, volumes }) })
}

/// What [`generate`] made of a run: the walk to its end, or its error.
fn generated_volumes(run: &Run) -> Result<&Walls, String> {
    match &run.walked {
        Err(e) => Err(e.clone()),
        Ok(walked) => walked.volumes.as_ref().map_err(Clone::clone),
    }
}

/// The fluid parts (class 24) of a body linked to a volume, with its index
/// among the body's (`read_volumes_fluids.md` 1.5, 0x140398A70..: the
/// accessor `vt+192`, a part turned by whole quarters only, the cell
/// `compartment_sample_pos` (`def+312`) as its voxels are placed, stored
/// at `comp+1192` / `comp+1200` when that cell is of a volume).
pub(super) fn mouths(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], inside: &[(Cell, u32)]) -> Vec<(u32, u32)> {
    let mut found = Vec::new();
    for (index, (component, kind)) in components.iter().zip(kinds).enumerate() {
        if kind.class != super::CLASS_FLUID || !is_turn(&component.rotation) {
            continue;
        }
        let sample = kind.drive.compartment_sample_pos.map(|v| v as i32);
        if let Some(volume) = volume_at(inside, component.place(sample)) {
            found.push((index as u32, volume));
        }
    }
    found
}

/// The compartment link of the class-16 types 47 (player sensor), 53
/// (temperature probe) and 59 (radiation detector) in sub_1402D5EC0
/// (0x14032A1F0 of v1.15.33), from the definition's sample cell
/// +312..320, mirrored and turned. With them the parts that feel the
/// temperature of their compartment, linked by the generator (v1.15.33
/// 0x1403EC5A0): the steam parts by the same cell (vt+416, `comp+440`), the
/// class-5 engines by the one over them (vt+168, `comp+1000`).
pub(super) fn temperature_probes(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], inside: &[(Cell, u32)]) -> Vec<(u32, u32)> {
    let mut linked = Vec::new();
    for (index, (component, kind)) in components.iter().zip(kinds).enumerate() {
        let sample = match kind.class {
            crate::logic::gate::CLASS_GATE if matches!(kind.logic_gate_type, 47 | 53 | 59) => kind.drive.compartment_sample_pos.map(|v| v as i32),
            crate::steam::CLASS_STEAM => kind.drive.compartment_sample_pos.map(|v| v as i32),
            crate::drive::attributes::CLASS_ENGINE => [0, 1, 0],
            _ => continue,
        };
        if !is_turn(&component.rotation) {
            continue;
        }
        if let Some(volume) = volume_at(inside, component.place(sample)) {
            linked.push((index as u32, volume));
        }
    }
    linked
}

/// Heater class 39's vt+456 link in sub_140398270. Its sample cell is
/// the component origin plus the mirrored, rotated local +Y voxel:
/// comp+60..68, negated for definition mirror bit 1.
pub(super) fn heaters(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], inside: &[(Cell, u32)]) -> Vec<(u32, u32)> {
    let mut linked = Vec::new();
    for (index, (component, kind)) in components.iter().zip(kinds).enumerate() {
        if kind.class != crate::logic::misc::CLASS_HEATER || !is_turn(&component.rotation) {
            continue;
        }
        if let Some(volume) = volume_at(inside, component.place([0, 1, 0])) {
            linked.push((index as u32, volume));
        }
    }
    linked
}

/// Reactor class 54's vt+424 link in sub_140398270 (0x140398E5D..,
/// `comp+1052` / `+1056`): the same cell as the heater's, the component's
/// voxel plus its +y (`comp+60..68`), negated for the y mirror
/// (`def+64 & 2`).
pub(super) fn reactors(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], inside: &[(Cell, u32)]) -> Vec<(u32, u32)> {
    let mut linked = Vec::new();
    for (index, (component, kind)) in components.iter().zip(kinds).enumerate() {
        if kind.class != crate::nuclear::CLASS_NUCLEAR || !is_turn(&component.rotation) {
            continue;
        }
        if let Some(volume) = volume_at(inside, component.place([0, 1, 0])) {
            linked.push((index as u32, volume));
        }
    }
    linked
}

/// The portals of a body from a [`Run`] of the generator, with its door
/// objects ([`door_objects`]), and the cells inside its hull.
pub(super) fn portals(run: &Run, objects: &[DoorObject]) -> Result<(Vec<Portal>, Arc<Inside>), String> {
    let volumes = generated_volumes(run)?;
    let portals = volumes
        .doorways
        .iter()
        .filter_map(|&(door, a, b)| Some(Portal { b, ..Portal::of(a, door, objects.get(door as usize)?) }))
        .collect();
    Ok((portals, volumes.cells.clone()))
}

/// The volume a cell is in, looked up as the original looks it up in
/// `B+2144` (`sub_14023D6F0`; a cell of no volume, -1, gives none).
pub(super) fn volume_at(inside: &[(Cell, u32)], cell: Cell) -> Option<u32> {
    let cell = folded(cell);
    inside.binary_search_by(|(c, _)| c.cmp(&cell)).ok().map(|i| inside[i].1)
}

/// The cells of a body that displace water, as the original's hull
/// generator finds them (`sub_140398270`, its cell pass `sub_140397A70`):
/// every cell inside the outside of the hull - the faces of
/// `<buoyancy_surfaces>` a walk from the lowest downward face comes to -
/// with how many halves of it are inside: 2 for a whole cell, 1 for one a
/// slope cuts. A body without such faces has none: it does not float.
/// The cells of the body's compartments are among them; what makes a
/// compartment different is only the water that comes into it.
pub(super) fn displacing(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]], grid: &Grid) -> Result<Vec<(Cell, u8)>, String> {
    let inputs = Inputs::of(components, kinds, plates, grid)?;
    if inputs.faces.is_empty() && inputs.doors.iter().all(|door| door.faces.is_empty()) {
        return Ok(Vec::new());
    }
    let mut hull = Hull::new(&inputs, grid);
    let mut rings = Rings::default();
    hull.outside(&inputs, &mut rings)?;
    hull.seeds();
    Ok(hull.halves)
}

/// The faces of a body's skin as the original's hull generator finds them
/// (`sub_140396FB0` / `sub_1403A0210`): the faces of `<buoyancy_surfaces>`
/// the walk of the outside comes to, by cell, a bit for each of the 58
/// types. Empty for a body without such faces.
pub(super) fn skin(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]], grid: &Grid) -> Result<Vec<(Cell, u64)>, String> {
    displacing_and_skin(components, kinds, plates, grid).map(|generated| generated.skin)
}

/// What one run of the generator gives a body's water (`read_water.md` 1,
/// 2.1, 7.5): [`displacing`], [`skin`], whether a downward face was entered
/// (`B+1556`), and the cells of its closed compartments with which it is
/// (as [`compartments`];
/// empty when the walk of the volumes fails, which leaves the rest).
pub(super) struct Generated {
    pub displaced: Vec<(Cell, u8)>,
    pub skin: Vec<(Cell, u64)>,
    pub down: bool,
    pub compartments: Vec<(Cell, u32)>,
    /// Whole cells copied from volumes marked by physics_flooder (type 19).
    pub collision: Vec<Cell>,
}

/// [`Generated`] for a body.
pub(super) fn displacing_and_skin(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]], grid: &Grid) -> Result<Generated, String> {
    displacing_and_skin_of(&run(components, kinds, plates, grid)?)
}

/// [`displacing_and_skin`] from a [`Run`] of the generator.
pub(super) fn displacing_and_skin_of(run: &Run) -> Result<Generated, String> {
    if !run.faced {
        return Ok(Generated { displaced: Vec::new(), skin: Vec::new(), down: false, compartments: Vec::new(), collision: Vec::new() });
    }
    let walked = run.walked.as_ref().map_err(Clone::clone)?;
    let (compartments, collision) = match &walked.volumes {
        Ok(walls) => (walls.inside.clone(), walls.collision.clone()),
        Err(_) => (Vec::new(), Vec::new()),
    };
    Ok(Generated { displaced: walked.displaced.clone(), skin: walked.skin.clone(), down: walked.down, compartments, collision })
}

/// The rows of the original's table of faces (`sub_140205780`) a fire
/// spreads by: for each edge of a type of face, in the table's order,
/// the faces that go on from it in the order they are tried - the cell
/// from the face's own, the edge, the type ([`CANDIDATES`]).
pub(crate) fn spread_rows(t: u8) -> impl Iterator<Item = &'static [([i32; 3], u16, u8)]> {
    FACE_EDGES.get(t as usize).copied().unwrap_or(&[]).iter().map(|id| CANDIDATES[*id as usize])
}

/// A cell as the grids 512 cells wide take it ([`folded`]).
pub(crate) fn fold(cell: Cell) -> Cell {
    folded(cell)
}

/// Which way a type of face looks, outward ([`NORMAL`], `sub_140204820`).
pub(crate) fn face_normal(t: u8) -> [i32; 3] {
    NORMAL[t as usize]
}

/// The middle of a type of face from the middle of its cell, in eighths of
/// a voxel: the mean of its corners ([`FACE_EDGES`], [`EDGES`]).
pub(crate) fn face_middle(t: u8) -> [f32; 3] {
    let ids = FACE_EDGES[t as usize];
    let mut sum = [0.0f32; 3];
    for id in ids {
        let (_, a, _) = EDGES[*id as usize];
        for i in 0..3 {
            sum[i] += a[i] as f32;
        }
    }
    sum.map(|s| s / ids.len().max(1) as f32)
}

impl<'a> Hull<'a> {
    fn new(inputs: &Inputs, grid: &'a Grid) -> Hull<'a> {
        let mut pipes: Map<u8> = Map::default();
        for (cell, ways) in &inputs.pipes {
            *pipes.entry(key(*cell)).or_insert(0) |= *ways;
        }
        Hull {
            voxels: &grid.cells,
            pipes,
            index: Map::default(),
            nodes: Vec::new(),
            low: [0; 3],
            high: [0; 3],
            start: None,
            diagonals: Vec::new(),
            seen: Vec::new(),
            inside: Map::default(),
            enclosed: 0,
            halves: Vec::new(),
            found: Vec::new(),
            whole_by_volume: Vec::new(),
            shape: Shape::default(),
            walls: Vec::new(),
            volume_faces: Vec::new(),
            door_faces: Vec::new(),
            doorways: Vec::new(),
            queue: VecDeque::new(),
            visited: Vec::new(),
        }
    }
}

/// The cells of a body that are in one of its volumes - its closed
/// compartments - as the original's map of inside cells has them when
/// the hull generator is done (`B+2144`: a cell's volume, or -1): those
/// with a volume. A cell is looked up in that map with no test of the
/// range, so one beyond it is taken for the outermost of its row
/// ([`in_compartment`]).
pub(super) fn compartments(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]], grid: &Grid) -> Result<Vec<Cell>, String> {
    compartments_of(&run(components, kinds, plates, grid)?)
}

/// [`compartments`] from a [`Run`] of the generator.
pub(super) fn compartments_of(run: &Run) -> Result<Vec<Cell>, String> {
    Ok(generated_volumes(run)?.inside.iter().map(|(cell, _)| *cell).collect())
}

/// Whether a cell is in one of the [`compartments`] (sorted), looked up
/// as the original looks it up (`sub_14023D6F0` -> `sub_1406F7570`).
pub(super) fn in_compartment(compartments: &[Cell], cell: Cell) -> bool {
    compartments.binary_search(&folded(cell)).is_ok()
}

fn survey(components: &[ComponentPlan], kinds: &[Arc<ComponentDefinition>], plates: &[[u32; 2]], grid: &Grid) -> Result<(Vec<Found>, Survey), String> {
    let run = run(components, kinds, plates, grid)?;
    let found = generated_volumes(&run)?.found.clone();
    let survey = run.walked.as_ref().map_or_else(|_| Survey::default(), |walked| walked.survey);
    Ok((found, survey))
}

impl Hull<'_> {
    /// What the fires of the body go by when the generator is done: the
    /// face grid (`B+1632`), the door grid (`B+1704`) with its list of
    /// door faces (`B+1952`), each volume's own faces (`vol+128`) and what
    /// each component lights.
    fn fire_geometry(&mut self, sides: Vec<(u32, Cell, u8)>) -> crate::fire::Geometry {
        let decode = |k: u32| [(k & 1023) as i32 - 512, (k >> 10 & 1023) as i32 - 512, (k >> 20 & 1023) as i32 - 512];
        let mut faces = Vec::with_capacity(self.nodes.len());
        let mut doors = Vec::new();
        for (k, index) in &self.index {
            let node = &self.nodes[*index as usize];
            let cell = decode(*k);
            if node.present != 0 {
                faces.push((cell, node.present));
            }
            if node.door != 0 {
                doors.push((cell, node.door));
            }
        }
        crate::fire::Geometry::new(faces, doors, std::mem::take(&mut self.door_faces), std::mem::take(&mut self.volume_faces), sides)
    }
}

#[cfg(test)]
mod tests {
    use super::super::{Layout, Volume};
    use super::*;
    use crate::blueprint::Blueprint;
    use crate::definition::Catalog;
    use std::path::Path;

    /// A definition cut down to what the hull is made from: the faces
    /// that keep water out as (orientation, rotation, shape), all on the
    /// definition's first cell.
    fn part(attributes: &str, faces: &[(u32, u32, u32)], voxels: &str, more: &str) -> ComponentDefinition {
        let faces: String = faces
            .iter()
            .map(|(orientation, rotation, shape)| format!("<surface orientation=\"{orientation}\" rotation=\"{rotation}\" shape=\"{shape}\"><position x=\"0\" y=\"0\" z=\"0\"/></surface>"))
            .collect();
        ComponentDefinition::parse(&format!("<definition {attributes}><buoyancy_surfaces>{faces}</buoyancy_surfaces><voxels>{voxels}</voxels>{more}</definition>")).unwrap()
    }

    const SOLID: &str = "<voxel flags=\"1\"><position/></voxel>";
    /// A cell kept free, as a door's opening is.
    const FREE: &str = "<voxel flags=\"4\"><position/></voxel>";
    const ONE_CELL: &str = "door_side_dist=\"0\" door_up_dist=\"0\"";
    const SQUARES: [(u32, u32, u32); 6] = [(5, 0, 1), (1, 0, 1), (4, 0, 1), (2, 0, 1), (0, 0, 1), (3, 0, 1)];
    /// The game's wedge, pyramid and inverse pyramid: a slope and what
    /// is left of the sides.
    const WEDGE: [(u32, u32, u32); 5] = [(5, 0, 6), (0, 2, 2), (4, 0, 1), (1, 1, 2), (3, 0, 1)];
    const PYRAMID: [(u32, u32, u32); 4] = [(5, 0, 7), (0, 2, 2), (4, 2, 2), (3, 1, 2)];
    const INVERSE: [(u32, u32, u32); 7] = [(5, 3, 2), (0, 0, 1), (2, 2, 2), (4, 0, 1), (1, 1, 2), (3, 0, 1), (5, 0, 8)];

    fn catalog() -> Catalog {
        let mut catalog = Catalog::empty();
        catalog.insert("block", part("type=\"0\"", &SQUARES, SOLID, ""));
        catalog.insert("wedge", part("type=\"0\"", &WEDGE, SOLID, ""));
        // A pipe piece: no face, open along x.
        catalog.insert("pipe", part("type=\"6\"", &[], "<voxel flags=\"1\" buoy_pipes=\"9\"><position/></voxel>", ""));
        // A fluid port: six squares, and a cell kept free in front of its
        // mouth, which looks along y.
        let mouth = "<voxel flags=\"0\"><position y=\"1\"/></voxel>";
        catalog.insert("inlet", part("type=\"24\" water_component_type=\"0\"", &[(2, 0, 1), (1, 0, 1), (5, 0, 1), (3, 0, 1), (0, 0, 1), (4, 0, 1)], &format!("{SOLID}{mouth}"), ""));
        // Doors of one cell with no face of their own: the opening looks
        // along -x. One of a class whose state is known, too.
        let opening = "<door_normal x=\"-1\" y=\"0\" z=\"0\"/><door_side x=\"0\" y=\"0\" z=\"1\"/><door_up x=\"0\" y=\"1\" z=\"0\"/><door_base_pos x=\"0\" y=\"0\" z=\"0\"/>";
        catalog.insert("hatch", part(&format!("type=\"13\" {ONE_CELL}"), &[], FREE, opening));
        catalog.insert("sliding", part(&format!("type=\"51\" {ONE_CELL}"), &[], FREE, opening));
        // What is left out of a door's normal is what a door has that
        // says nothing: (0, 0, 1), so this one looks along (-1, 0, 1).
        catalog.insert("askew", part(&format!("type=\"13\" {ONE_CELL}"), &[], FREE, "<door_normal x=\"-1\"/>"));
        // A window: one square, on -x.
        catalog.insert("window", part("type=\"9\"", &[(1, 0, 1)], SOLID, ""));
        catalog
    }

    const UP: &str = "1,0,0,0,1,0,0,0,1";

    fn c(name: &str, [x, y, z]: [i32; 3], turned: &str, mirror: u8) -> String {
        format!("<c d=\"{name}\" t=\"{mirror}\"><o r=\"{turned}\"><vp x=\"{x}\" y=\"{y}\" z=\"{z}\"/></o></c>")
    }

    fn vehicle(bodies: &[String]) -> String {
        let bodies: String = bodies.iter().map(|body| format!("<body><components>{body}</components></body>")).collect();
        format!("<vehicle><bodies>{bodies}</bodies></vehicle>")
    }

    /// The cells of the outermost layer of a cube, in the order x, y, z.
    fn shell(size: i32, skip: &[[i32; 3]]) -> Vec<[i32; 3]> {
        let on = |v: i32| v == 0 || v == size - 1;
        let all = (0..size).flat_map(|x| (0..size).flat_map(move |y| (0..size).map(move |z| [x, y, z])));
        all.filter(|[x, y, z]| on(*x) || on(*y) || on(*z)).filter(|cell| !skip.contains(cell)).collect()
    }

    /// A cube of three by three by three blocks of some kind with its
    /// middle left free.
    fn cube(of: &str, origin: [i32; 3], skip: &[[i32; 3]]) -> String {
        shell(3, skip).into_iter().map(|cell| c(of, step(origin, cell), UP, 0)).collect()
    }

    /// What the generator comes to for each body, written as the model
    /// writes it: faces of the outside / cells inside / seeds, then each
    /// volume's source and whole cells; `!` for a body that is refused.
    fn surveyed(text: &str, catalog: &mut Catalog) -> String {
        let plan = Blueprint::parse(text).unwrap();
        let mut bodies = Vec::new();
        for (index, body) in plan.bodies.iter().enumerate() {
            let kinds: Vec<_> = body.components.iter().map(|component| catalog.get(&component.definition).unwrap()).collect();
            let plates: Vec<[u32; 2]> = (0..kinds.len()).map(|place| plan.chip(index, place).map_or([0; 2], |chip| [chip.width, chip.length])).collect();
            let grid = Grid::of(&body.components, &kinds, &plates).unwrap();
            bodies.push(match survey(&body.components, &kinds, &plates, &grid) {
                Err(_) => "!".to_owned(),
                Ok((found, survey)) => {
                    let volumes: Vec<String> = found
                        .iter()
                        .map(|volume| {
                            let source = match volume.source {
                                Source::Cell => 'c',
                                Source::Port => 'p',
                                Source::Door => 'd',
                            };
                            format!("{source}{}", volume.cells)
                        })
                        .collect();
                    format!("{}/{}/{} {}", survey.skin, survey.inside, survey.seeds, if volumes.is_empty() { "-".to_owned() } else { volumes.join(" ") })
                }
            });
        }
        bodies.join(" | ")
    }

    /// A layout has each body's volumes, 64 bytes each, right ahead of
    /// its components. How many each body has.
    fn laid_out(text: &str, catalog: &mut Catalog) -> Vec<usize> {
        let plan = Blueprint::parse(text).unwrap();
        let layout = Layout::of(text, &plan, catalog).unwrap();
        (0..plan.bodies.len())
            .map(|body| {
                let volumes: Vec<&Volume> = layout.volumes.iter().filter(|v| v.body == body as u32).collect();
                let first = layout.components[layout.part(body as u32, 0).unwrap()].at;
                for (place, volume) in volumes.iter().enumerate() {
                    assert_eq!((volume.at, volume.len), (first - 64 * (volumes.len() - place), 64));
                    let mut empty = [0u8; 64];
                    empty[4..8].copy_from_slice(&20.0f32.to_le_bytes());
                    assert_eq!(layout.block[volume.at..volume.at + 64], empty);
                }
                volumes.len()
            })
            .collect()
    }

    /// The cells that displace water of the first body, and how many
    /// halves of each.
    fn displaced(text: &str, catalog: &mut Catalog) -> Vec<([i32; 3], u8)> {
        let plan = Blueprint::parse(text).unwrap();
        let body = &plan.bodies[0];
        let kinds: Vec<_> = body.components.iter().map(|component| catalog.get(&component.definition).unwrap()).collect();
        let plates = vec![[0u32; 2]; kinds.len()];
        let grid = Grid::of(&body.components, &kinds, &plates).unwrap();
        let mut cells = displacing(&body.components, &kinds, &plates, &grid).unwrap();
        cells.sort_unstable();
        cells
    }

    /// The faces of the skin of the first body (`skin`).
    fn skin_of(text: &str, catalog: &mut Catalog) -> Vec<([i32; 3], u64)> {
        let plan = Blueprint::parse(text).unwrap();
        let body = &plan.bodies[0];
        let kinds: Vec<_> = body.components.iter().map(|component| catalog.get(&component.definition).unwrap()).collect();
        let plates = vec![[0u32; 2]; kinds.len()];
        let grid = Grid::of(&body.components, &kinds, &plates).unwrap();
        skin(&body.components, &kinds, &plates, &grid).unwrap()
    }

    /// The players' "drag glitch": the walk of the outside starts in the
    /// column of the first downward face entered (`sub_140391700` keeps
    /// the first one's cell at `B+1544` while `B+1556` is 0), and entering
    /// goes component by component in the body's order - the file's. A
    /// block that comes first and touches nothing gives the seed, and the
    /// walk (`sub_140396FB0`, faces joined by edges) never leaves it: the
    /// skin - all the air and water on faces, and `B+1944` - is that
    /// block's alone. Put anywhere else in the list, or in a column of the
    /// build below it, it changes nothing.
    #[test]
    fn a_first_block_on_its_own_is_the_whole_skin() {
        let mut catalog = catalog();
        let lone = c("block", [10, 0, 0], UP, 0);
        let build: String = (0..4).flat_map(|x| (0..4).flat_map(move |y| (0..4).map(move |z| [x, y, z]))).map(|cell| c("block", cell, UP, 0)).collect();
        let alone = skin_of(&vehicle(&[lone.clone()]), &mut catalog);
        let build_alone = skin_of(&vehicle(&[build.clone()]), &mut catalog);
        assert!(!alone.is_empty() && build_alone.len() > alone.len());
        // First: the lone block's skin only.
        assert_eq!(skin_of(&vehicle(&[format!("{lone}{build}")]), &mut catalog), alone);
        // Last: the build's only (the lone block is not reached either).
        assert_eq!(skin_of(&vehicle(&[format!("{build}{lone}")]), &mut catalog), build_alone);
        // First, but above the build in the column the walk starts from
        // (the grid's z): the lowest downward face there is the build's.
        let above = c("block", [1, 1, 9], UP, 0);
        assert_eq!(skin_of(&vehicle(&[format!("{above}{build}")]), &mut catalog), build_alone);
        // What the air goes by: six squares of 0.0625 m2.
        let area = |faces: &[([i32; 3], u64)]| crate::skin::Skin::from_faces(faces, 0).area;
        assert!((area(&alone) - 0.375).abs() < 1e-6 && area(&build_alone) > 5.0, "{} {}", area(&alone), area(&build_alone));
    }

    #[test]
    fn what_is_inside_the_skin_displaces_water() {
        let mut catalog = catalog();
        // One block: its own cell, whole.
        assert_eq!(displaced(&vehicle(&[c("block", [0; 3], UP, 0)]), &mut catalog), [([0, 0, 0], 2)]);
        // A closed box: its 26 blocks and the cell they close in.
        let closed = displaced(&vehicle(&[cube("block", [0; 3], &[])]), &mut catalog);
        assert_eq!(closed.len(), 27);
        assert!(closed.iter().all(|(_, halves)| *halves == 2));
        // With a hole in a wall the walk of the outside comes in: only the
        // blocks are inside, each on its own.
        let open = displaced(&vehicle(&[cube("block", [0; 3], &[[2, 1, 1]])]), &mut catalog);
        assert_eq!(open.len(), 25);
        assert!(!open.iter().any(|(cell, _)| *cell == [1, 1, 1]));
        // A wedge is half a cell; a pipe, with no faces, nothing.
        assert_eq!(displaced(&vehicle(&[c("wedge", [0; 3], UP, 0)]), &mut catalog), [([0, 0, 0], 1)]);
        assert_eq!(displaced(&vehicle(&[c("pipe", [0; 3], UP, 0)]), &mut catalog), []);
    }

    #[test]
    fn closed_spaces_are_volumes_as_the_model_has_them() {
        // Wedges with their whole sides to -x and -y, and to -z and -x.
        let (bow, roof) = ("0,0,1,0,1,0,-1,0,0", "0,-1,0,0,0,1,-1,0,0");
        let side = |axis: usize| -> Vec<[i32; 3]> { shell(3, &[]).into_iter().filter(|cell| cell[axis] == 2).collect() };
        let wedges = |cells: &[[i32; 3]], turned: &str| -> String { cells.iter().map(|cell| c("wedge", *cell, turned, 0)).collect() };
        let around_mouth: String = [[1, 1, 0], [-1, 1, 0], [0, 1, 1], [0, 1, -1]].iter().map(|cell| c("block", *cell, UP, 0)).collect();
        let hole = [[2, 1, 1]];
        let cases: Vec<(&str, String, &str)> = vec![
            ("one block", c("block", [0; 3], UP, 0), "6/1/0 -"),
            ("a closed box", cube("block", [0; 3], &[]), "54/27/6 c1"),
            // A pipe keeps no water out, but its cell is not empty.
            ("a pipe in the box", cube("block", [0; 3], &[]) + &c("pipe", [1, 1, 1], UP, 0), "54/27/0 -"),
            // A port's own second cell walled in.
            ("a port walled in", c("inlet", [0; 3], UP, 0) + &around_mouth + &c("block", [0, 2, 0], UP, 0), "30/7/1 p1"),
            ("a port left open", c("inlet", [0; 3], UP, 0) + &around_mouth, "30/5/1 -"),
            // The walk of the outside comes to the first box only; a
            // pipe between them carries it on to the second.
            ("two boxes", cube("block", [0; 3], &[]) + &cube("block", [4, 0, 0], &[]), "54/27/6 c1"),
            ("two boxes and a pipe", cube("block", [0; 3], &[]) + &cube("block", [4, 0, 0], &[]) + &c("pipe", [3, 1, 1], UP, 0), "108/54/12 c1 c1"),
            ("a pipe and two boxes", c("pipe", [3, 1, 1], UP, 0) + &cube("block", [4, 0, 0], &[]) + &cube("block", [0; 3], &[]), "108/54/12 c1 c1"),
            // A door closes a room; with the room filled it is the door
            // that the volume is found from.
            ("a room with a door", cube("block", [0; 3], &hole) + &c("hatch", [2, 1, 1], UP, 0), "58/26/6 c1"),
            ("a full room with a door", cube("block", [0; 3], &hole) + &c("hatch", [2, 1, 1], UP, 0) + &c("pipe", [1, 1, 1], UP, 0), "58/26/0 d1"),
            ("a room with a hole", cube("block", [0; 3], &hole), "62/25/0 -"),
            ("an open hull", cube("block", [0; 3], &side(1)), "46/17/0 -"),
            ("a hull open to z", cube("block", [0; 3], &side(2)), "46/17/0 -"),
            ("a bow of wedges", cube("block", [0; 3], &side(0)) + &wedges(&side(0), bow), "63/27/6 c1"),
            ("a roof of wedges", cube("block", [0; 3], &side(2)) + &wedges(&side(2), roof), "63/27/6 c1"),
            // A window is one square: on the room's side of its cell, or
            // on the far side with its cell part of the room.
            ("a window", cube("block", [0; 3], &hole) + &c("window", [2, 1, 1], UP, 0), "58/26/6 c1"),
            ("a window turned round", cube("block", [0; 3], &hole) + &c("window", [2, 1, 1], "-1,0,0,0,1,0,0,0,-1", 0), "54/27/5 c2"),
        ];
        let mut catalog = catalog();
        for (name, body, expected) in &cases {
            let text = vehicle(&[body.clone()]);
            assert_eq!(surveyed(&text, &mut catalog), *expected, "{name}");
            // Laid out, where the classes are ones whose state is known.
            if !name.contains("door") {
                let volumes = expected.split(' ').skip(1).filter(|v| *v != "-").count();
                assert_eq!(laid_out(&text, &mut catalog), [volumes], "{name}");
            }
        }
        // Each body by itself, each with its volumes ahead of its own
        // components.
        let three = vehicle(&[cube("block", [0; 3], &[]), c("block", [9, 0, 0], UP, 0), cube("block", [20, 0, 0], &[])]);
        assert_eq!(surveyed(&three, &mut catalog), "54/27/6 c1 | 6/1/0 - | 54/27/6 c1");
        assert_eq!(laid_out(&three, &mut catalog), [1, 0, 1]);
        let door = vehicle(&[cube("block", [0; 3], &hole) + &c("sliding", [2, 1, 1], UP, 0) + &c("pipe", [1, 1, 1], UP, 0)]);
        assert_eq!(surveyed(&door, &mut catalog), "58/26/0 d1");
        assert_eq!(laid_out(&door, &mut catalog), [1]);
        let layout = Layout::of(&door, &Blueprint::parse(&door).unwrap(), &mut catalog).unwrap();
        assert_eq!(layout.volumes[0], Volume { body: 0, at: 0, len: 64, source: Source::Door, cells: 1 });
    }

    /// The cells in a compartment are those of the volumes: the middle of
    /// a closed cube, and the cell of a part without faces of its own in
    /// it; not the cube's own cells, not the middle of an open cube.
    #[test]
    fn a_compartment_has_the_cells_of_the_volumes() {
        let mut catalog = catalog();
        catalog.insert("nozzle", part("type=\"47\"", &[], SOLID, ""));
        let compartments_of = |text: &str, catalog: &mut Catalog| {
            let plan = Blueprint::parse(text).unwrap();
            let body = &plan.bodies[0];
            let kinds: Vec<_> = body.components.iter().map(|component| catalog.get(&component.definition).unwrap()).collect();
            let plates = vec![[0; 2]; kinds.len()];
            let grid = Grid::of(&body.components, &kinds, &plates).unwrap();
            compartments(&body.components, &kinds, &plates, &grid).unwrap()
        };
        // A cube of four: its middle is two by two by two, one cell of it
        // taken by the part.
        let closed = vehicle(&[shell(4, &[]).into_iter().map(|cell| c("block", cell, UP, 0)).collect::<String>() + &c("nozzle", [1, 1, 1], UP, 0)]);
        let cells = compartments_of(&closed, &mut catalog);
        assert!(in_compartment(&cells, [1, 1, 1]) && in_compartment(&cells, [2, 2, 2]), "{cells:?}");
        assert!(!in_compartment(&cells, [0, 1, 1]) && !in_compartment(&cells, [5, 5, 5]));
        // Open on one side: no compartment.
        let open = vehicle(&[shell(4, &[[0, 1, 1], [0, 2, 1], [0, 1, 2], [0, 2, 2]]).into_iter().map(|cell| c("block", cell, UP, 0)).collect::<String>() + &c("nozzle", [1, 1, 1], UP, 0)]);
        assert!(compartments_of(&open, &mut catalog).is_empty());
    }

    /// What the fires of a body go by: every face the hull has, the faces
    /// of its doors with their objects, each volume's own faces, and the
    /// other sides of each component's faces.
    #[test]
    fn the_fires_of_a_room_go_by_its_hull() {
        let mut catalog = catalog();
        let text = vehicle(&[cube("block", [0; 3], &[[2, 1, 1]]) + &c("sliding", [2, 1, 1], UP, 0)]);
        let plan = Blueprint::parse(&text).unwrap();
        let layout = Layout::of(&text, &plan, &mut catalog).unwrap();
        let geometry = &layout.fire[0];
        assert_eq!(geometry.volumes(), 1);
        assert_eq!(geometry.faces_at([0, 0, 0]) & 0x3F, 0x3F, "a block has its six squares in its cell");
        let mut fire = crate::fire::BodyFire::new(1);
        // The outside of the corner block burns outside.
        fire.add(geometry, [0, 0, 0], 1);
        // A wall's block: its square that looks into the room is the
        // room's (the volume's walk came to it from the inside); its
        // others, and the backs of the walls in the room's own cell, are
        // the outside's.
        fire.ignite(geometry, [0, 1, 1]);
        fire.ignite(geometry, [1, 1, 1]);
        let cells: Vec<(i32, [i32; 3])> = fire.cells().collect();
        for cell in [(-1, [0, 0, 0]), (-1, [0, 1, 1]), (-1, [1, 1, 1]), (0, [0, 1, 1])] {
            assert!(cells.contains(&cell), "{cell:?} in {cells:?}");
        }
    }

    /// A fire lit on the outside of a room spreads for 300 ticks, then the
    /// block it burns on gets the damage 1, once; the room's fire eats its
    /// oxygen.
    #[test]
    fn a_burning_block_gets_the_damage_1_once() {
        let mut catalog = catalog();
        let text = vehicle(&[cube("block", [0; 3], &[])]);
        let plan = Blueprint::parse(&text).unwrap();
        let layout = Layout::of(&text, &plan, &mut catalog).unwrap();
        let mut logic = crate::logic::Logic::of(&plan, &mut catalog);
        logic.fit_state(&layout);
        logic.drive_mut().fluids.initialize_air(None, None);
        logic.drive_mut().fluids.compartments[0].v.react();
        let oxygen = logic.drive().fluids.compartments[0].v.vol[crate::fluid::OXYGEN];
        assert!(oxygen > 0.0);
        let frames = [crate::drive::BodyFrame::new([0.0, 100.0, 0.0], [0.0, 0.0, 0.0, 1.0], [0.0; 3], [0.0; 3], 1.0)];
        let mut sea = |_: u32, _: &crate::drive::BodyFrame| -> Box<dyn crate::fire::Water> { Box::new(crate::fire::Flat(-1000.0)) };
        logic.ignite(0, [0.0, 0.0, 0.0]);
        logic.ignite(0, [0.0, 0.25, 0.25]);
        let mut changed = Vec::new();
        for tick in 1..=600 {
            let done = logic.fire_tick(&frames, &[[0.25; 3]], true, &mut sea);
            assert!(done.out.is_empty());
            if tick < 300 {
                assert!(done.changed.is_empty(), "{tick}");
            }
            changed.extend(done.changed);
        }
        assert!(changed.contains(&crate::damage::Changed { body: 0, component: 0, voxel: [0, 0, 0], amount: 1 }), "{changed:?}");
        assert_eq!(changed.iter().filter(|c| c.component == 0).count(), 1);
        assert_eq!(logic.damage().value(0, 0), 1);
        assert!(logic.drive().fluids.compartments[0].v.vol[crate::fluid::OXYGEN] < oxygen);
        // Put out (event 152): the count of the last tick is kept
        // (`sub_1403B9040` leaves `+232`), so the next tick asks once more
        // to put it out - the original's - and then nothing.
        logic.extinguish(0);
        assert_eq!(logic.fire_tick(&frames, &[[0.25; 3]], true, &mut sea).out, [0]);
        assert!(logic.fire_tick(&frames, &[[0.25; 3]], true, &mut sea).out.is_empty());
        assert!(!logic.fires().any());
    }

    #[test]
    fn a_hull_the_original_would_not_get_through_is_refused() {
        // A door that does not look along an axis has one face in one
        // place and its other side in another.
        let mut catalog = catalog();
        let text = vehicle(&[cube("block", [0; 3], &[[2, 1, 1]]) + &c("askew", [2, 1, 1], UP, 0)]);
        assert_eq!(catalog.get("askew").unwrap().door.normal, [-1, 0, 1]);
        assert_eq!(surveyed(&text, &mut catalog), "!");
        let sliding = text.replace("askew", "sliding");
        assert!(Layout::of(&sliding, &Blueprint::parse(&sliding).unwrap(), &mut catalog).is_ok());
        catalog.insert("sliding", part(&format!("type=\"51\" {ONE_CELL}"), &[], FREE, "<door_normal x=\"-1\"/>"));
        let refused = Layout::of(&sliding, &Blueprint::parse(&sliding).unwrap(), &mut catalog).unwrap_err();
        assert!(refused.ends_with("the original goes round for ever there"), "{refused}");
    }

    #[test]
    fn a_hull_at_the_edge_of_the_grid_is_walked_like_any_other() {
        // The model's numbers again: its grids fold what lies beyond
        // them onto their outermost cells, which changes nothing here.
        let mut catalog = catalog();
        for origin in [[253, 0, 0], [0, 253, 0], [0, 0, 253], [253, 253, 253], [-255, 0, 0], [0, 0, -255], [-255, -255, -255], [0, 0, 252], [0, 0, -254]] {
            let text = vehicle(&[cube("block", origin, &[])]);
            assert_eq!(surveyed(&text, &mut catalog), "54/27/6 c1", "{origin:?}");
            assert_eq!(laid_out(&text, &mut catalog), [1]);
        }
        // A room three cells high along z, at the top and at the bottom.
        for low in [251, -255] {
            let cells = (0..3).flat_map(|x| (0..3).flat_map(move |y| (0..5).map(move |z| [x, y, z])));
            let room: String = cells.filter(|[x, y, z]| !(*x == 1 && *y == 1 && (1..=3).contains(z))).map(|[x, y, z]| c("block", [x, y, low + z], UP, 0)).collect();
            assert_eq!(surveyed(&vehicle(&[room]), &mut catalog), "78/45/14 c3", "{low}");
        }
    }

    /// The 24 ways to turn a part, in a fixed order: where x goes and
    /// which way round, the same for y and z.
    fn turns() -> Vec<[i32; 9]> {
        let mut turns = Vec::new();
        for axes in [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]] {
            for signs in 0..8 {
                let mut m = [0; 9];
                for column in 0..3 {
                    m[3 * column + axes[column]] = if signs >> (2 - column) & 1 == 0 { 1 } else { -1 };
                }
                let determinant = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[3] * (m[1] * m[8] - m[2] * m[7]) + m[6] * (m[1] * m[5] - m[2] * m[4]);
                if determinant == 1 {
                    turns.push(m);
                }
            }
        }
        assert_eq!(turns.len(), 24);
        turns
    }

    fn written(m: &[i32; 9]) -> String {
        m.map(|v| v.to_string()).join(",")
    }

    #[test]
    fn a_part_turned_or_mirrored_has_its_faces_turned_or_mirrored() {
        // The corners of the faces of a surface on a part that is
        // mirrored and then turned are those of the part as it is,
        // mirrored and turned.
        let corners = |shape: u32, orientation: u32, rotation: u32, m: &[i32; 9]| -> Vec<Cell> {
            let (types, count) = types_of(shape, orientation, rotation, m);
            let mut corners: Vec<Cell> = types[..count].iter().flat_map(|t| FACE_EDGES[*t as usize].iter().map(|id| EDGES[*id as usize].1)).collect();
            corners.sort_unstable();
            corners.dedup();
            corners
        };
        let upright = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        let mut checked = 0;
        for (orientation, rotation, shape) in SQUARES.iter().chain(&WEDGE).chain(&PYRAMID).chain(&INVERSE).copied() {
            let plain = corners(shape, orientation, rotation, &upright);
            assert!(!plain.is_empty());
            for mirror in 0..8u8 {
                let (o, r) = mirrored(orientation, rotation, shape, mirror);
                let sign = signs(mirror);
                for m in turns() {
                    let mut expected: Vec<Cell> = plain.iter().map(|corner| turn(&m, [0, 1, 2].map(|axis| corner[axis] * sign[axis]))).collect();
                    expected.sort_unstable();
                    assert_eq!(corners(shape, o, r, &m), expected, "shape {shape} facing {orientation} turned {rotation}, mirrored {mirror}, by {m:?}");
                    checked += 1;
                }
            }
        }
        assert_eq!(checked, 22 * 8 * 24);
        // Every face has its other side: the same corners, seen from the
        // cell it looks into or, for a slope, from its own.
        for t in 0..58 {
            let ends = |t: usize, by: Cell| -> Vec<(Cell, Cell)> {
                let mut ends: Vec<(Cell, Cell)> = FACE_EDGES[t].iter().map(|id| (step(EDGES[*id as usize].1, by), step(EDGES[*id as usize].2, by))).collect();
                ends.sort_unstable();
                ends
            };
            let other = OPPOSITE[t] as usize;
            assert_eq!(OPPOSITE[other] as usize, t);
            let apart = if t < 30 { scaled(NORMAL[t], 2) } else { [0; 3] };
            let mut back: Vec<(Cell, Cell)> = ends(other, apart).into_iter().map(|(a, b)| (b, a)).collect();
            back.sort_unstable();
            assert_eq!(ends(t, [0; 3]), back, "type {t}");
        }
    }

    /// The model's numbers for the game's own vehicles and for vehicles
    /// made up of the game's parts, with `SW_GAME_ROM` the game's `rom`
    /// folder: the
    /// port comes to the same faces of the outside, cells inside, seeds
    /// and volumes, cell for cell, for every body.
    #[test]
    fn the_volumes_of_the_games_vehicles_are_the_models() {
        let Ok(rom) = std::env::var("SW_GAME_ROM") else {
            eprintln!("SW_GAME_ROM is not set: nothing checked");
            return;
        };
        let rom = Path::new(&rom);
        let mut catalog = Catalog::new(rom.join("data/definitions"));
        let presets = [
            ("container", "2190/2625/1133 c2178"),
            ("missile_laser", "220/90/0 - | 68/20/0 - | 38/9/0 - | 128/53/0 -"),
            ("missile_tracking", "216/89/0 - | 60/18/0 - | 38/9/0 - | 128/53/0 -"),
            ("preset_engines", "6278/3974/0 -"),
            ("preset_helicopter", "1130/256/63 c77"),
            ("preset_oil_rig", "22392/27744/9790 c6401 c1600 c6400 c320 c320 c1600 c1362 | 72/19/0 - | 534/160/0 - | 118/29/0 - | 30/7/0 -"),
            ("preset_sailboat", "4608/4654/2551 c1294 c75 c1123 c99 c300 c272 c1 d30 | 120/21/0 - | 16/4/0 - | 50/12/0 - | 28/7/0 -"),
            ("preset_semi_trailer", "3053/5357/1677 c3239 | 10/2/0 -"),
            ("preset_steam", "12548/8265/0 -"),
            ("preset_tractor", "560/159/1 -"),
            ("space_rocket", "1742/1683/127 c264 | 174/180/0 - | 174/180/0 -"),
            ("starter_boat", "2172/1341/868 c466 c9 c20 | 84/31/1 - | 84/31/1 -"),
            ("torpedo_example", "198/215/0 - | 460/392/0 -"),
        ];
        for (name, expected) in presets {
            let path = rom.join("data/preset_vehicles_advanced").join(format!("{name}.xml"));
            let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))).into_owned();
            assert_eq!(surveyed(&text, &mut catalog), expected, "{name}");
            // What a layout of it comes to, or what stands in its way.
            let plan = Blueprint::parse(&text).unwrap();
            match Layout::of(&text, &plan, &mut catalog) {
                Ok(layout) => {
                    let islands: usize = layout.islands.iter().map(|island| island.len).sum();
                    let components: Vec<usize> = (0..plan.bodies.len() as u32).map(|body| layout.components.iter().filter(|p| p.body == body).map(|p| p.len).sum()).collect();
                    let volumes: Vec<usize> = (0..plan.bodies.len() as u32).map(|body| layout.volumes.iter().filter(|v| v.body == body).map(|v| v.len).sum()).collect();
                    assert_eq!(islands + volumes.iter().sum::<usize>() + components.iter().sum::<usize>(), layout.block.len());
                    println!("vehicle preset {name}: {} bytes = networks {islands} + volumes {volumes:?} + components {components:?}", layout.block.len());
                }
                Err(why) => println!("vehicle preset {name}: no layout: {}", &why[..why.len().min(150)]),
            }
        }

        // A door built from frame pieces in the wall x = 4 of a hollow
        // cube of five: a corner piece in each corner, a straight one
        // between each two. Empty it closes the room; with something
        // standing in the opening it is no door.
        let all = turns();
        let turned = |z: Cell, fits: &dyn Fn(Cell, Cell) -> bool| -> String {
            written(all.iter().find(|m| [m[6], m[7], m[8]] == z && fits([m[0], m[1], m[2]], [m[3], m[4], m[5]])).unwrap())
        };
        let frame_room = |more: &str| -> String {
            let wall: Vec<Cell> = (0..5).flat_map(|y| (0..5).map(move |z| [4, y, z])).collect();
            let mut parts: String = shell(5, &wall).into_iter().map(|cell| c("01_block", cell, UP, 0)).collect();
            for (corner, u, v) in [([4, 0, 0], [0, 1, 0], [0, 0, 1]), ([4, 4, 0], [0, -1, 0], [0, 0, 1]), ([4, 4, 4], [0, -1, 0], [0, 0, -1]), ([4, 0, 4], [0, 1, 0], [0, 0, -1])] {
                let arms = |x: Cell, y: Cell| (scaled(x, -1) == u && y == v) || (scaled(x, -1) == v && y == u);
                parts += &c("door_frame_corner", corner, &turned([1, 0, 0], &arms), 0);
            }
            for (at, along) in [([4, 2, 0], [0, 1, 0]), ([4, 4, 2], [0, 0, 1]), ([4, 2, 4], [0, 1, 0]), ([4, 0, 2], [0, 0, 1])] {
                parts += &c("door_frame_straight", at, &turned([1, 0, 0], &|x: Cell, _: Cell| x == along), 0);
            }
            vehicle(&[parts + more])
        };
        // A turret ring as the lid of a hollow box: its own faces close
        // the opening in its middle.
        let turret_room = |filled: bool| -> String {
            let mut parts = c("multibody_turret_small_a", [0; 3], UP, 0);
            for corner in [[-2, 0, 0], [2, 0, 0], [-2, 0, 4], [2, 0, 4]] {
                parts += &c("01_block", corner, UP, 0);
            }
            for y in [-1, -2, -3] {
                for x in -2..3 {
                    for z in 0..5 {
                        if y == -3 || x == -2 || x == 2 || z == 0 || z == 4 {
                            parts += &c("01_block", [x, y, z], UP, 0);
                        }
                    }
                }
            }
            if filled {
                for y in [-1, -2] {
                    for x in [-1, 0, 1] {
                        for z in [1, 2, 3] {
                            parts += &c("trans_straight", [x, y, z], UP, 0);
                        }
                    }
                }
            }
            vehicle(&[parts])
        };
        // Hulls at random: a hollow cube of five, each cell of its shell
        // a block or, one time in twelve, a sloped piece turned and
        // mirrored some way.
        let random_hull = |seed: u32| -> String {
            let mut state = seed;
            let mut next = |below: u32| -> u32 {
                state = state.wrapping_mul(1_103_515_245).wrapping_add(12_345) & 0x7FFF_FFFF;
                (state >> 16) % below
            };
            let mut parts = String::new();
            for cell in shell(5, &[]) {
                let kind = next(36);
                if kind >= 3 {
                    parts += &c("01_block", cell, UP, 0);
                } else {
                    let turned = written(&all[next(24) as usize]);
                    parts += &c(["02_wedge", "03_pyramid", "04_invpyramid"][kind as usize], cell, &turned, next(8) as u8);
                }
            }
            vehicle(&[parts])
        };
        let made_up = [
            (frame_room(""), "150/125/66 c36"),
            (frame_room(&c("01_block", [4, 2, 2], UP, 0)), "198/89/0 -"),
            (frame_room(&c("01_block", [4, 1, 1], UP, 0)), "200/90/0 -"),
            (turret_room(false), "130/100/42 c27"),
            (turret_room(true), "130/100/9 c27"),
        ];
        for (index, (text, expected)) in made_up.iter().enumerate() {
            assert_eq!(surveyed(text, &mut catalog), *expected, "made up {index}");
        }
        let random = [
            "248/96/0 -", "253/97/0 -", "251/96/0 -", "256/96/0 -", "223/97/0 -", "241/98/0 -", "238/98/0 -", "242/97/0 -", "264/96/0 -", "258/98/0 -",
            "238/94/0 -", "247/98/0 -", "250/95/0 -", "239/97/0 -", "250/96/0 -", "258/94/0 -", "230/98/0 -", "246/97/0 -", "238/97/0 -", "258/96/0 -",
            "225/98/0 -", "274/95/0 -", "261/96/0 -", "267/94/0 -", "259/98/0 -", "238/96/0 -", "266/97/0 -", "240/96/0 -", "250/97/0 -", "236/97/0 -",
            "245/97/0 -", "210/124/53 c27", "280/93/0 -", "254/97/0 -", "259/95/0 -", "176/124/53 c27", "166/125/51 c27", "247/98/0 -", "271/95/0 -", "227/98/0 -",
        ];
        for (seed, expected) in (1..).zip(random) {
            assert_eq!(surveyed(&random_hull(seed), &mut catalog), expected, "random hull {seed}");
        }
        println!("vehicle volumes: 13 presets, 5 made up and 40 random hulls as the model has them");
    }
}
