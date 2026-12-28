//! The trees of the world and their fires (`c_tree_manager`,
//! `scene+765632`, v1.15.33; `reference/notes/damage_weapons.md` 2.11).
//!
//! A tile's trees are in `data/tiles/<tile>_instances.xml` beside the
//! tile's file: `<Trees><T><p x y z w/></T>..`, the place on the tile and
//! the size `w`. Loading the world (`sub_1404D4AF0`) puts each at the
//! tile's place, 1000 m a step, into its cell of 500 m (`sub_1404BB880`):
//! a list in the order the tiles are loaded, so the same on every peer. A
//! tree is told by its cell and its place in it.
//!
//! A tree has two bytes: how far it burns (0 not at all, 255 at most) and
//! [`flag`]s. They are what `tree_state.bin` and event 62
//! `load_tree_states` hold (`sub_1404B9DC0`, read by `sub_1404B99E0`).
//!
//! Every 30th tick, on the host (`sub_1404BE860`), for every burning tree:
//!
//! * one burnt already falls, one time in 750: it leaves its cell and is
//!   on the list of the fallen, 50 at most;
//! * one under the sea goes out;
//! * else its fire grows by 1 until 255 - it is burnt then - and after
//!   that dies down by 1 until it is out;
//! * burning by more than `100 + 100 * rain`, one time in 25 it lights a
//!   tree within 10 m of where the wind carries it; when there is none it
//!   does not try again;
//! * a fallen one does the same, but does not go out for good when it dies
//!   down; and a fire of the world of magnitude above 0.8 lights a tree
//!   near it one time in 50, lit or not.
//!
//! So a tree burns for 255 + 255 steps of half a second. The peers are
//! told what changed (events 63 `update_tree`, 64 `update_tree_dynamic`)
//! and count for themselves in between (`sub_1404BF130`).
//!
//! The drops of what sprays ([`crate::spray`]) take 25 off a burning tree
//! within 4 m of them (`sub_1404BC730`); explosions fell and light trees
//! (`sub_1404BD3B0`), and a lit flare lights one (`sub_1404BDAC0`).
//!
//! Trees are solid (`damage_weapons.md` 2.12): those of every cell a
//! vehicle is near have a static body, a capsule leaning one of eight ways
//! ([`leans`]), from then until ten ticks after the last one left
//! ([`Forest::near`]). A hit of more than 10000 N s fells one
//! ([`Forest::hit`]); a fallen one is a body of 2500 kg that any may push.
//! The bodies are the world's ([`crate::space::Space::add_trees`]); here is
//! which there are to be.

use crate::hash::HashMap;

/// What else is kept of a tree (its second byte).
pub mod flag {
    /// It has burnt.
    pub const BURNT: u8 = 1;
    /// It is not there any more: it fell.
    pub const GONE: u8 = 2;
    /// Its fire found nothing near to light.
    pub const ALONE: u8 = 4;
}

/// The ticks between two steps of the fires (`+264`).
pub const PERIOD: u32 = 30;
/// The metres of a cell.
const CELL: f64 = 500.0;
/// The most fallen trees there are.
const FELLED_MOST: usize = 50;
/// How far a tree's fire carries, and the wind's part in it.
const CATCH: f64 = 10.0;
const WIND: f64 = 5.0;
/// What a drop takes off a burning tree, and how near it must be, squared.
const DOUSE: u8 = 25;
const REACH_2: f32 = 16.0;
/// How far around the bodies of the vehicles the trees are made solid
/// (`sub_1404BA380`), and how many ticks they stay so (`+268`).
const NEAR: f64 = 10.0;
const NEAR_TICKS: u32 = 10;
/// What an explosion pushes a fallen tree with, N for each of its
/// magnitude.
const PUSH: f32 = 200_000.0;

/// A tree: its place in its cell, and its size (16 bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tree {
    pub at: [f32; 3],
    pub size: f32,
}

/// A cell of 500 m (344 bytes).
#[derive(Debug, Clone, PartialEq)]
pub struct Cell {
    /// `+80`: its middle over 500.
    pub key: (i32, i32),
    pub trees: Vec<Tree>,
    /// `+24`: how far each burns, and its flags.
    pub state: Vec<[u8; 2]>,
    /// `+56`: those that burn, in the order they caught.
    pub alight: Vec<u32>,
    /// `+216`, `+240`: the box of its trees, 10 m over their feet.
    low: [f64; 3],
    high: [f64; 3],
    /// `+264`: its trees are solid.
    solid: bool,
    /// `+268`: for how many ticks yet.
    near: u32,
}

/// The x, y and z axes of something turned.
pub type Axes = [[f64; 3]; 3];

/// A tree that fell (200 bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Felled {
    pub id: u32,
    /// Its foot, and the way it lies (`+8`, the axes times the size there).
    pub at: [f64; 3],
    pub axes: Axes,
    pub size: f32,
    pub state: [u8; 2],
}

/// The eight ways a tree leans (`sub_1404B91A0`), by the lowest bits of its
/// place in its cell: about x by up to 0.05, any way about y, about z by up
/// to 0.05 - the first 24 numbers of `rand` as the C library starts it
/// (seed 1; measured with rays: every one of the eight fits to 0.0006).
pub fn leans() -> &'static [Axes; 8] {
    static LEANS: std::sync::OnceLock<[Axes; 8]> = std::sync::OnceLock::new();
    LEANS.get_or_init(|| {
        let mut state = 1u32;
        let mut draw = |span: f32, half: f32| {
            state = state.wrapping_mul(214_013).wrapping_add(2_531_011);
            let turn = (((state >> 16) & 0x7FFF) as f32 / 32767.0) * span - half;
            (turn.cos(), turn.sin())
        };
        // `sub_1400DABE0`: by `b`, then by `a`; the rows are the axes.
        let by = |a: [[f32; 3]; 3], b: [[f32; 3]; 3]| b.map(|r| [0, 1, 2].map(|c| (r[1] * a[1][c] + r[0] * a[0][c]) + r[2] * a[2][c]));
        std::array::from_fn(|_| {
            let (c, s) = draw(0.1, 0.050_000_001);
            let x = [[1.0, 0.0, 0.0], [0.0, c, s], [0.0, -s, c]];
            let (c, s) = draw(6.283_185_5, 3.141_592_7);
            let y = [[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]];
            let (c, s) = draw(0.1, 0.050_000_001);
            let z = [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]];
            by(by(z, y), x).map(|r| r.map(f64::from))
        })
    })
}

/// How tall a tree is.
fn height(size: f32) -> f32 {
    size * 10.0
}

impl Felled {
    /// How tall it is.
    pub fn height(&self) -> f32 {
        height(self.size)
    }

    /// Where its body's origin is: a fifth of its height from its foot.
    pub fn origin(&self) -> [f64; 3] {
        let up = f64::from(self.height()) * 0.2;
        [0, 1, 2].map(|i| self.at[i] + self.axes[1][i] * up)
    }

    /// It is where its body went (`sub_1404BAE70`).
    pub fn put(&mut self, origin: [f64; 3], axes: Axes) {
        let up = f64::from(height(self.size) * 0.2);
        self.axes = axes;
        self.at = [0, 1, 2].map(|i| origin[i] - axes[1][i] * up);
    }
}

/// What the peers are told.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Told {
    /// Event 63: `kind` 0 it fell (`id` is its number then), 1 it caught,
    /// 2 it is out, 3 its state changed.
    Tree { kind: u32, key: (i32, i32), tree: u32, id: u32, state: [u8; 2] },
    /// Event 64: a fallen one, the same kinds.
    Felled { kind: u32, id: u32, state: [u8; 2] },
}

impl Told {
    /// The event's number and body.
    pub fn wire(&self) -> (u32, Vec<u8>) {
        let mut body = Vec::with_capacity(22);
        match *self {
            Told::Tree { kind, key, tree, id, state } => {
                for v in [kind, key.0 as u32, key.1 as u32, tree, id] {
                    body.extend(v.to_le_bytes());
                }
                body.extend(state);
                (63, body)
            }
            Told::Felled { kind, id, state } => {
                body.extend(kind.to_le_bytes());
                body.extend(id.to_le_bytes());
                body.extend(state);
                (64, body)
            }
        }
    }
}

/// The burning trees of a cell, or the fallen ones: the box of the cell's
/// trees, and the foot of each and how far it burns, 0 to 1.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Grove {
    around: Option<([f64; 3], [f64; 3])>,
    trees: Vec<([f64; 3], f32)>,
}

impl Grove {
    /// How near a burning tree is, 0 to 1 (`sub_1404BCBF0`, `sub_1404B8470`):
    /// one that burns wholly is felt up to `reach` from its foot.
    pub fn heat(&self, at: [f64; 3], reach: f32) -> f32 {
        if self.around.is_some_and(|around| !within(around, at, reach)) {
            return 0.0;
        }
        self.trees.iter().fold(0.0, |most, &(foot, burn)| most.max(warmth(at, foot, burn, reach)))
    }
}

/// Whether a place is in a box or no further than `reach` from its sides.
fn within((low, high): ([f64; 3], [f64; 3]), at: [f64; 3], reach: f32) -> bool {
    let far = f64::from(reach);
    (0..3).all(|k| low[k] <= at[k] + far && at[k] - far <= high[k])
}

/// How near one burning tree is.
fn warmth(at: [f64; 3], foot: [f64; 3], burn: f32, reach: f32) -> f32 {
    let d2 = square(at[0] - foot[0], at[1] - foot[1], at[2] - foot[2]) as f32;
    let r2 = burn * reach * (burn * reach);
    if r2 > d2 { 1.0 - (d2 / r2).sqrt() } else { 0.0 }
}

/// The world around the trees, as their fires ask for it.
pub trait Around {
    /// The height of the sea at a place.
    fn sea(&self, x: f64, z: f64) -> f64;
    /// The rain at a place, 0 to 1.
    fn rain(&self, at: [f64; 3]) -> f32;
}

/// The trees of the world.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Forest {
    /// `+168`, in the order they were made.
    cells: Vec<Cell>,
    index: HashMap<(i32, i32), u32>,
    /// `+216`: the cells with a burning tree, in the order they caught.
    burning: Vec<u32>,
    /// `+240`.
    felled: Vec<Felled>,
    /// `+264`, `+268`.
    counter: u32,
    next: u32,
    /// `+104`: the wind's direction times its strength, as of last tick.
    pub wind: [f64; 3],
    told: Vec<Told>,
    /// The cells whose trees are solid.
    solid: Vec<u32>,
    /// The solid trees that fell since last asked.
    fell: Vec<(u32, u32)>,
    /// What explosions pushed fallen trees with since last asked, N, by
    /// their numbers.
    pushes: Vec<(u32, [f32; 3])>,
}

/// What became of the trees of a cell ([`Forest::near`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Solid {
    /// They are solid from now on.
    Made(u32),
    /// They no longer are.
    Gone(u32),
}

/// The cell a place is in, along one axis.
fn cell_of(v: f64) -> i32 {
    ((v * 0.002 + 0.5).floor() * 500.0 / 500.0 + 0.5).floor() as i32
}

/// The order of two cells in the original's quadtree: by the first half
/// they differ in; of two the same, x is first.
fn quadtree(a: (i32, i32), b: (i32, i32)) -> std::cmp::Ordering {
    let (dx, dz) = ((a.0 ^ b.0) as u32, (a.1 ^ b.1) as u32);
    if dx.leading_zeros() <= dz.leading_zeros() { a.0.cmp(&b.0) } else { a.1.cmp(&b.1) }
}

/// The places and sizes in a tile's `_instances.xml`, as the tile has them.
pub fn read(text: &str) -> Vec<Tree> {
    let number = |tag: &str, name: &str| -> Option<f32> {
        let at = tag.find(name)? + name.len();
        let end = tag[at..].find('"')?;
        Some(crate::tile_scene::atof(&tag[at..at + end]) as f32)
    };
    text.split("<p ")
        .skip(1)
        .map(|rest| {
            let tag = &rest[..rest.find('>').unwrap_or(rest.len())];
            let v = |name| number(tag, name).unwrap_or(0.0);
            Tree { at: [v("x=\""), v("y=\""), v("z=\"")], size: number(tag, "w=\"").unwrap_or(1.0) }
        })
        .collect()
}

fn square(a: f64, b: f64, c: f64) -> f64 {
    a * a + b * b + c * c
}

impl Cell {
    fn place(&self) -> [f64; 3] {
        [f64::from(self.key.0) * CELL, 0.0, f64::from(self.key.1) * CELL]
    }

    /// Where a tree stands in the world.
    pub fn stands(&self, tree: u32) -> [f64; 3] {
        let (p, t) = (self.place(), self.trees[tree as usize].at);
        [0, 1, 2].map(|i| f64::from(t[i]) + p[i])
    }

    /// The capsules of its trees (`sub_1404B8970`): the middle of each and
    /// the height of its cylinder, no height for one that is gone.
    pub fn capsules(&self) -> Vec<[f64; 4]> {
        (0..self.trees.len())
            .map(|i| {
                let foot = self.stands(i as u32);
                if self.state[i][1] & flag::GONE != 0 {
                    return [foot[0], foot[1], foot[2], 0.0];
                }
                let tall = height(self.trees[i].size);
                let (half, up) = (f64::from(tall * 0.5), leans()[i & 7][1]);
                [half * up[0] + foot[0], half * up[1] + foot[1], half * up[2] + foot[2], f64::from(tall)]
            })
            .collect()
    }

    /// Whether the box of its trees meets another.
    fn meets(&self, low: [f64; 3], high: [f64; 3]) -> bool {
        (0..3).all(|i| self.low[i] <= high[i] && low[i] <= self.high[i])
    }
}

impl Forest {
    /// The trees of a tile, put in after those of the tiles before it
    /// (`sub_1404D4AF0`).
    pub fn plant(&mut self, tile: (i32, i32), trees: &[Tree]) {
        for t in trees {
            let at = [f64::from(tile.0 as f32 * 1000.0) + f64::from(t.at[0]), f64::from(t.at[1]), f64::from(tile.1 as f32 * 1000.0) + f64::from(t.at[2])];
            let key = (cell_of(at[0]), cell_of(at[2]));
            let cells = &mut self.cells;
            let i = *self.index.entry(key).or_insert_with(|| {
                cells.push(Cell { key, trees: Vec::new(), state: Vec::new(), alight: Vec::new(), low: [f64::from(f32::MAX); 3], high: [f64::from(f32::MIN); 3], solid: false, near: 0 });
                cells.len() as u32 - 1
            });
            let cell = &mut cells[i as usize];
            let p = cell.place();
            let local = [0, 1, 2].map(|k| (at[k] - p[k]) as f32);
            cell.trees.push(Tree { at: local, size: t.size });
            cell.state.push([0; 2]);
            for k in 0..3 {
                let v = f64::from(local[k]) + p[k];
                cell.low[k] = cell.low[k].min(v);
                cell.high[k] = cell.high[k].max(if k == 1 { v + 10.0 } else { v });
            }
        }
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    pub fn cells(&self) -> &[Cell] {
        &self.cells
    }

    pub fn felled(&self) -> &[Felled] {
        &self.felled
    }

    /// The cells with a burning tree.
    pub fn burning(&self) -> impl Iterator<Item = &Cell> + '_ {
        self.burning.iter().map(|&i| &self.cells[i as usize])
    }

    /// A tick of what makes trees solid (`sub_1404BAE70`, then
    /// `sub_1404BA380`): `bodies` are the boxes about the bodies of the
    /// vehicles. One that meets a box there is already widens it to hold it
    /// and 10 m around it, else it is one itself; the trees of every cell
    /// whose own box one of them meets are solid for the ten ticks after.
    /// What changed goes into `changes`.
    pub fn near(&mut self, bodies: &[([f64; 3], [f64; 3])], changes: &mut Vec<Solid>) {
        let Forest { cells, solid, .. } = self;
        solid.retain(|&i| {
            let c = &mut cells[i as usize];
            c.solid = c.near > 0;
            c.near = c.near.saturating_sub(1);
            if !c.solid {
                changes.push(Solid::Gone(i));
            }
            c.solid
        });
        let mut boxes: Vec<([f64; 3], [f64; 3])> = Vec::new();
        for (low, high) in bodies {
            let wide = (low.map(|v| v - NEAR), high.map(|v| v + NEAR));
            match boxes.iter_mut().find(|b| (0..3).all(|i| b.0[i] <= high[i] && low[i] <= b.1[i])) {
                Some(b) => *b = ([0, 1, 2].map(|i| b.0[i].min(wide.0[i])), [0, 1, 2].map(|i| b.1[i].max(wide.1[i]))),
                None => boxes.push(wide),
            }
        }
        for (low, high) in boxes {
            let (from, to) = (low.map(cell_of), high.map(cell_of));
            let mut meet = |i: u32| {
                let c = &mut self.cells[i as usize];
                if !c.meets(low, high) {
                    return;
                }
                c.near = NEAR_TICKS;
                if !c.solid {
                    c.solid = true;
                    self.solid.push(i);
                    changes.push(Solid::Made(i));
                }
            };
            let wide = (i64::from(to[0]) - i64::from(from[0]) + 1).saturating_mul(i64::from(to[2]) - i64::from(from[2]) + 1);
            if wide > self.index.len() as i64 {
                (0..self.index.len() as u32).for_each(meet);
                continue;
            }
            for x in from[0]..=to[0] {
                for z in from[2]..=to[2] {
                    self.index.get(&(x, z)).copied().into_iter().for_each(&mut meet);
                }
            }
        }
    }

    /// Whether the trees of any cell are solid.
    pub fn is_solid(&self) -> bool {
        !self.solid.is_empty()
    }

    /// The solid trees, by cell and place in it, that fell since last asked.
    pub fn take_fell(&mut self) -> Vec<(u32, u32)> {
        std::mem::take(&mut self.fell)
    }

    /// What the fallen trees were pushed with since last asked, by their
    /// numbers: at the origins of their bodies, for one step.
    pub fn take_pushes(&mut self) -> Vec<(u32, [f32; 3])> {
        std::mem::take(&mut self.pushes)
    }

    /// The fallen trees, to be put where their bodies are.
    pub fn felled_mut(&mut self) -> &mut [Felled] {
        &mut self.felled
    }

    /// A tree was hit hard enough to fall (`sub_1404BC1E0`).
    pub fn hit(&mut self, cell: u32, tree: u32, rand: &mut dyn FnMut() -> u32) {
        if self.cells.get(cell as usize).is_some_and(|c| (tree as usize) < c.trees.len()) {
            self.fall(cell, tree, rand);
        }
    }

    /// The ticks since its fires' last step.
    pub fn counter(&self) -> u32 {
        self.counter
    }

    /// Whether anything of it burns.
    pub fn burns(&self) -> bool {
        !self.burning.is_empty() || self.felled.iter().any(|f| f.state[0] != 0)
    }

    /// [`Grove::heat`] of all that burns of it.
    pub fn heat(&self, at: [f64; 3], reach: f32) -> f32 {
        let burn = |state: [u8; 2]| f32::from(state[0]) / 255.0;
        let standing = self.burning().filter(|c| within((c.low, c.high), at, reach)).flat_map(|c| c.alight.iter().map(|&t| (c.stands(t), burn(c.state[t as usize]))));
        let fallen = self.felled.iter().filter(|f| f.state[0] != 0).map(|f| (f.at, burn(f.state)));
        standing.chain(fallen).fold(0.0, |most, (foot, burn)| most.max(warmth(at, foot, burn, reach)))
    }

    /// What burns of it, for [`Grove::heat`].
    pub fn groves(&self) -> impl Iterator<Item = Grove> + '_ {
        let burn = |state: [u8; 2]| f32::from(state[0]) / 255.0;
        let standing = self.burning().map(move |c| Grove {
            around: Some((c.low, c.high)),
            trees: c.alight.iter().map(|&t| (c.stands(t), burn(c.state[t as usize]))).collect(),
        });
        let fallen: Vec<_> = self.felled.iter().filter(|f| f.state[0] != 0).map(|f| (f.at, burn(f.state))).collect();
        standing.chain((!fallen.is_empty()).then_some(Grove { around: None, trees: fallen }))
    }

    /// The content of `tree_state.bin` and event 62 (`sub_1404B9DC0`).
    pub fn save(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(4 + self.cells.iter().map(|c| 12 + 2 * c.state.len()).sum::<usize>());
        out.extend((self.cells.len() as u32).to_le_bytes());
        for c in &self.cells {
            out.extend(c.key.0.to_le_bytes());
            out.extend(c.key.1.to_le_bytes());
            out.extend((c.state.len() as u32).to_le_bytes());
            out.extend(c.state.iter().flatten());
        }
        out
    }

    /// Whether such a content has a tree that burns, burnt or fell.
    pub fn changed_in(data: &[u8]) -> bool {
        let mut rest = data.get(4..).unwrap_or(&[]);
        while let Some((head, more)) = rest.split_first_chunk::<12>() {
            let trees = u32::from_le_bytes([head[8], head[9], head[10], head[11]]) as usize;
            let (states, after) = more.split_at(trees.saturating_mul(2).min(more.len()));
            if states.iter().any(|b| *b != 0) {
                return true;
            }
            rest = after;
        }
        false
    }

    /// Takes the state of the trees from it (`sub_1404B99E0`): of each cell
    /// that is there with as many trees; the others are passed over. What
    /// the data ends before is as new. How many cells were passed over.
    pub fn load(&mut self, data: &[u8]) -> u32 {
        /// Zeros, and nothing taken, when there are not as many bytes.
        fn take<const N: usize>(rest: &mut &[u8]) -> [u8; N] {
            let Some((v, after)) = rest.split_first_chunk::<N>() else { return [0; N] };
            *rest = after;
            *v
        }
        let mut rest = data;
        let mut passed = 0;
        for _ in 0..u32::from_le_bytes(take(&mut rest)) {
            if rest.len() < 4 {
                break;
            }
            let key = u64::from_le_bytes(take(&mut rest));
            let n = u32::from_le_bytes(take(&mut rest));
            let here = self.index.get(&(key as i32, (key >> 32) as i32)).copied().filter(|&i| self.cells[i as usize].trees.len() == n as usize);
            let Some(i) = here else {
                passed += 1;
                rest = &rest[(n as usize).saturating_mul(2).min(rest.len())..];
                continue;
            };
            let cell = &mut self.cells[i as usize];
            for s in &mut cell.state {
                *s = take(&mut rest);
            }
            cell.alight = (0..n).filter(|&t| cell.state[t as usize][0] != 0).collect();
            self.burning.retain(|&b| b != i);
            if !cell.alight.is_empty() {
                self.burning.push(i);
            }
        }
        passed
    }

    /// What there is to tell since it was last asked.
    pub fn take_told(&mut self) -> Vec<Told> {
        std::mem::take(&mut self.told)
    }

    /// The cells from the one `low` is in to that of `high`, in the order
    /// the original's quadtree gives them (`sub_140751EF0`): halves along
    /// x, then along z.
    fn cells_between(&self, low: [f64; 2], high: [f64; 2]) -> Vec<u32> {
        let (from, to) = (low.map(cell_of), high.map(cell_of));
        let mut found: Vec<((i32, i32), u32)> = Vec::new();
        for x in from[0].max(-256)..=to[0].min(255) {
            for z in from[1].max(-256)..=to[1].min(255) {
                found.extend(self.index.get(&(x, z)).map(|&i| ((x, z), i)));
            }
        }
        found.sort_by(|(a, _), (b, _)| quadtree(*a, *b));
        found.into_iter().map(|(_, i)| i).collect()
    }

    fn tell(&mut self, kind: u32, cell: u32, tree: u32) {
        let c = &self.cells[cell as usize];
        self.told.push(Told::Tree { kind, key: c.key, tree, id: 0, state: c.state[tree as usize] });
    }

    fn tell_felled(&mut self, kind: u32, i: usize) {
        let f = &self.felled[i];
        self.told.push(Told::Felled { kind, id: f.id, state: f.state });
    }

    /// Lights a tree (`sub_1404BC320`).
    fn light(&mut self, cell: u32, tree: u32, by: u8) {
        let c = &mut self.cells[cell as usize];
        if c.alight.is_empty() && !self.burning.contains(&cell) {
            self.burning.push(cell);
        }
        c.state[tree as usize][0] = by;
        c.alight.push(tree);
        self.tell(1, cell, tree);
    }

    /// Lights a tree near where the wind carries what is at `from`
    /// (`sub_1404BF460`): the first of a cell's list within 10 m flat, not
    /// the nearest - the original stops at it - or that of a later cell
    /// when it is nearer; or else the first fallen one within 10 m that has
    /// not burnt. Whether there was one.
    pub fn catch_near(&mut self, from: [f64; 3]) -> bool {
        let p = [0, 1, 2].map(|i| self.wind[i] * WIND + from[i]);
        let mut best: Option<(u32, u32)> = None;
        let mut nearest = 100.0f32;
        for i in self.cells_between([p[0] - CATCH, p[2] - CATCH], [p[0] + CATCH, p[2] + CATCH]) {
            let c = &self.cells[i as usize];
            if !(p[1] > c.low[1] - 10.0 && c.high[1] + 10.0 > p[1]) {
                continue;
            }
            let place = c.place();
            let (x, z) = ((p[0] - place[0]) as f32, (p[2] - place[2]) as f32);
            for (k, (t, s)) in c.trees.iter().zip(&c.state).enumerate() {
                if s[0] == 0 && s[1] & (flag::BURNT | flag::GONE) == 0 {
                    let d = (t.at[2] - z) * (t.at[2] - z) + (t.at[0] - x) * (t.at[0] - x);
                    if nearest > d {
                        nearest = d;
                        best = Some((i, k as u32));
                        break;
                    }
                }
            }
        }
        if let Some((cell, tree)) = best {
            self.light(cell, tree, 1);
            return true;
        }
        let near = self.felled.iter().position(|f| f.state[1] & flag::BURNT == 0 && f.state[0] == 0 && square(p[1] - f.at[1], p[0] - f.at[0], p[2] - f.at[2]) < 100.0);
        if let Some(i) = near {
            self.felled[i].state[0] = 1;
            self.tell_felled(1, i);
        }
        near.is_some()
    }

    /// Lights the tree nearest to a place, within `reach` of its foot, that
    /// does not burn and has not (`sub_1404BDAC0`: only the cell the place
    /// is in is looked at).
    pub fn light_at(&mut self, at: [f64; 3], reach: f32) {
        let Some(&i) = self.index.get(&(cell_of(at[0]), cell_of(at[2]))) else { return };
        let c = &self.cells[i as usize];
        let place = c.place();
        let from = [0, 1, 2].map(|k| (at[k] - place[k]) as f32);
        let mut nearest = reach * reach;
        let mut best = None;
        for (k, (t, s)) in c.trees.iter().zip(&c.state).enumerate() {
            let d = [0, 1, 2].map(|k| from[k] - t.at[k]);
            let d = d[1] * d[1] + d[0] * d[0] + d[2] * d[2];
            if nearest > d && s[1] & flag::BURNT == 0 && s[0] == 0 {
                nearest = d;
                best = Some(k as u32);
            }
        }
        if let Some(tree) = best {
            self.light(i, tree, 1);
        }
    }

    /// A tree falls (`sub_1404BDF30`, told by `sub_1404BE7A0`): it is gone
    /// from its cell, and on the list of the fallen, whose oldest go when
    /// there are 50. Making its body takes one `rand()`.
    fn fall(&mut self, cell: u32, tree: u32, rand: &mut dyn FnMut() -> u32) {
        let id = self.next;
        let c = &mut self.cells[cell as usize];
        let state = c.state[tree as usize];
        if state[1] & flag::GONE != 0 {
            return;
        }
        let (at, size, key) = (c.stands(tree), c.trees[tree as usize].size, c.key);
        if c.solid {
            self.fell.push((cell, tree));
        }
        c.alight.retain(|&t| t != tree);
        c.state[tree as usize][1] |= flag::GONE;
        while self.felled.len() >= FELLED_MOST {
            self.felled.remove(0);
        }
        self.felled.push(Felled { id, at, axes: leans()[tree as usize & 7], size, state });
        rand();
        self.told.push(Told::Tree { kind: 0, key, tree, id, state: [0; 2] });
        self.next += 1;
    }

    /// The forest's tick on the host (`sub_1404BAE70`): `fires` are the
    /// places and magnitudes of the fires of the world. The wind is the
    /// caller's to set after it.
    pub fn tick(&mut self, around: &dyn Around, fires: &[([f64; 3], f32)], rand: &mut dyn FnMut() -> u32) {
        if self.counter == 0 && (self.burns() || !fires.is_empty()) {
            self.burn(around, fires, rand);
        }
        self.counter = (self.counter + 1) % PERIOD;
        if !self.burning.is_empty() {
            self.settle();
        }
    }

    /// The cells without a burning tree leave the list (`sub_1404BF340`).
    fn settle(&mut self) {
        let cells = &self.cells;
        self.burning.retain(|&i| !cells[i as usize].alight.is_empty());
    }

    fn burn(&mut self, around: &dyn Around, fires: &[([f64; 3], f32)], rand: &mut dyn FnMut() -> u32) {
        // Cells that catch while it goes on wait for the next step.
        for k in 0..self.burning.len() {
            let i = self.burning[k];
            let c = &self.cells[i as usize];
            if c.alight.is_empty() {
                continue;
            }
            let wet = (around.rain(c.place()) * 100.0 + 100.0) as i32;
            // The sea at the corners says whether any may stand in it.
            let mut most = around.sea(c.low[0], c.low[2]) as f32;
            for (x, z) in [(c.low[0], c.high[2]), (c.high[0], c.low[2]), (c.high[0], c.high[2])] {
                most = most.max(around.sea(x, z) as f32);
            }
            let flooded = f64::from(most) > c.low[1] + 2.0;
            let mut n = 0;
            while let Some(&tree) = self.cells[i as usize].alight.get(n) {
                if self.cells[i as usize].state[tree as usize][1] & flag::BURNT != 0 && rand() % 750 == 0 {
                    self.fall(i, tree, rand);
                    continue;
                }
                let c = &mut self.cells[i as usize];
                let at = c.stands(tree);
                if flooded {
                    let y = at[1] + f64::from(c.trees[tree as usize].size * 10.0) * 0.2;
                    if around.sea(at[0], at[2]) as f32 as f64 > y {
                        self.out(i, n);
                        continue;
                    }
                }
                let s = &mut c.state[tree as usize];
                let mut burnt = false;
                if s[1] & flag::BURNT != 0 && s[0] != 0 {
                    s[0] -= 1;
                } else if s[0] != 0xFF {
                    s[0] += 1;
                    if s[0] == 0xFF {
                        s[1] |= flag::BURNT;
                        burnt = true;
                    }
                }
                let s = *s;
                if burnt {
                    self.tell(3, i, tree);
                }
                if s[0] == 0 || s[1] & flag::GONE != 0 {
                    self.out(i, n);
                    continue;
                }
                if i32::from(s[0]) > wet && s[1] & flag::ALONE == 0 && rand() % 25 == 0 {
                    let caught = self.catch_near(at);
                    if !caught {
                        self.cells[i as usize].state[tree as usize][1] |= flag::ALONE;
                    }
                }
                n += 1;
            }
        }
        for i in 0..self.felled.len() {
            let f = self.felled[i];
            if f.state[0] == 0 {
                continue;
            }
            // A fifth of its height along it, but that its axes are kept
            // times its size: that far for a tree of size 1 only.
            let up = f64::from(f.height()) * 0.2 * f64::from(f.size);
            let at = [0, 1, 2].map(|k| f.at[k] + f.axes[1][k] * up);
            if around.sea(at[0], at[2]) as f32 as f64 > at[1] {
                self.felled[i].state[0] = 0;
                self.tell_felled(2, i);
                continue;
            }
            let wet = (around.rain(at) * 100.0 + 100.0) as i32;
            let s = &mut self.felled[i].state;
            let mut burnt = false;
            if s[1] & flag::BURNT != 0 {
                s[0] -= 1;
            } else if s[0] != 0xFF {
                s[0] += 1;
                if s[0] == 0xFF {
                    s[1] |= flag::BURNT;
                    burnt = true;
                }
            }
            let s = *s;
            if burnt {
                self.tell_felled(3, i);
            }
            if i32::from(s[0]) > wet && s[1] & flag::ALONE == 0 && rand() % 25 == 0 && !self.catch_near(f.at) {
                self.felled[i].state[1] |= flag::ALONE;
            }
        }
        for (at, magnitude) in fires {
            if *magnitude > 0.800_000_01 && rand() % 50 == 0 {
                self.catch_near(*at);
            }
        }
    }

    /// The `n`th burning tree of a cell is out (`sub_1404BC5F0`).
    fn out(&mut self, cell: u32, n: usize) {
        let c = &mut self.cells[cell as usize];
        let tree = c.alight.remove(n);
        c.state[tree as usize][0] = 0;
        self.tell(2, cell, tree);
    }

    /// The drops of one system of what sprays (`sub_1404BC730`), each with
    /// whether it was used: those within 4 m of a burning tree take 25 off
    /// it - off each, a drop is used only after all of a cell - and one
    /// with no more is out. `low` and `high` are the system's box (`+56`,
    /// `+80`): a cell whose trees' box it does not meet is passed over.
    pub fn douse(&mut self, drops: &mut [([f64; 3], bool)], low: [f64; 3], high: [f64; 3]) {
        if !self.burns() || drops.is_empty() {
            return;
        }
        // The cells the box is over in the quadtree's order; those that do
        // not burn are passed over there too.
        let (from, to) = (low.map(cell_of), high.map(cell_of));
        let over = |c: &Cell| (from[0]..=to[0]).contains(&c.key.0) && (from[2]..=to[2]).contains(&c.key.1);
        let cells = &self.cells;
        let mut met: Vec<u32> = self.burning.iter().copied().filter(|&i| !cells[i as usize].alight.is_empty() && over(&cells[i as usize]) && cells[i as usize].meets(low, high)).collect();
        met.sort_by(|&a, &b| quadtree(cells[a as usize].key, cells[b as usize].key));
        for i in met {
            let place = self.cells[i as usize].place();
            for (at, used) in drops.iter_mut().filter(|d| !d.1) {
                let from = [0, 1, 2].map(|k| at[k] - place[k]);
                let mut n = 0;
                while let Some(&tree) = self.cells[i as usize].alight.get(n) {
                    let c = &mut self.cells[i as usize];
                    let d = [0, 1, 2].map(|k| from[k] as f32 - c.trees[tree as usize].at[k]);
                    if (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2] >= REACH_2 {
                        n += 1;
                        continue;
                    }
                    *used = true;
                    let burns = &mut c.state[tree as usize][0];
                    if *burns <= DOUSE {
                        self.out(i, n);
                    } else {
                        *burns -= DOUSE;
                        self.tell(3, i, tree);
                        n += 1;
                    }
                }
            }
        }
        for (at, used) in drops.iter_mut().filter(|d| !d.1) {
            for i in 0..self.felled.len() {
                let f = &mut self.felled[i];
                if f.state[0] != 0 && (square(at[0] - f.at[0], at[1] - f.at[1], at[2] - f.at[2]) as f32) < REACH_2 {
                    *used = true;
                    let kind = if f.state[0] <= DOUSE { 2 } else { 3 };
                    f.state[0] = f.state[0].saturating_sub(DOUSE);
                    self.tell_felled(kind, i);
                }
            }
        }
    }

    /// An explosion's shell of `radius` about a place, each tick of it
    /// (`sub_1404BD3B0`): of the trees within, one in ten of those within
    /// half of it falls; of the others, one in four catches, well alight.
    /// The fallen ones catch as often, those it has just felled too, and
    /// each is pushed away from the place, as hard wherever it is.
    pub fn blast(&mut self, at: [f64; 3], radius: f32, magnitude: f32, rand: &mut dyn FnMut() -> u32) {
        let r = f64::from(radius);
        let (whole, half) = (radius * radius, (radius * 0.5) * (radius * 0.5));
        for i in self.cells_between([at[0] - r, at[2] - r], [at[0] + r, at[2] + r]) {
            let place = self.cells[i as usize].place();
            let from = [0, 1, 2].map(|k| (at[k] - place[k]) as f32);
            for tree in 0..self.cells[i as usize].trees.len() {
                let c = &self.cells[i as usize];
                let s = c.state[tree];
                if s[1] & flag::GONE != 0 {
                    continue;
                }
                let d = [0, 1, 2].map(|k| from[k] - c.trees[tree].at[k]);
                let d = (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2];
                if !(whole > d) {
                    continue;
                }
                if half > d && rand() % 10 == 0 {
                    self.fall(i, tree as u32, rand);
                } else if rand() % 4 == 0 && s[1] & flag::BURNT == 0 && s[0] == 0 {
                    let by = (rand() % 100 + 100) as u8;
                    self.light(i, tree as u32, by);
                }
            }
        }
        for i in 0..self.felled.len() {
            let f = self.felled[i];
            let from = f.origin();
            if !(whole > square(at[1] - from[1], at[0] - from[0], at[2] - from[2]) as f32) {
                continue;
            }
            if rand() % 4 == 0 && f.state[1] & flag::BURNT == 0 && f.state[0] == 0 {
                self.felled[i].state[0] = (rand() % 100 + 100) as u8;
                self.tell_felled(1, i);
            }
            let d = [0, 1, 2].map(|k| (from[k] - at[k]) as f32);
            let far = ((d[1] * d[1] + d[0] * d[0]) + d[2] * d[2]).sqrt();
            let away = if far <= 0.0 { [1.0, 0.0, 0.0] } else { d.map(|v| v / far) };
            let push = away.map(|v| (v * magnitude) * PUSH);
            if push != [0.0; 3] {
                self.pushes.push((f.id, push));
            }
        }
    }
}

/// A forest fire the addons were told of: its cell, where it is said to be,
/// and its objective.
pub type ForestFire = ((i32, i32), [f64; 3], u32);

/// The forest fires the addons are told of (`missions_global`'s
/// `tracked_fires`, `sub_140532A50`): a cell with more than five burning
/// trees is one, until none of them burns.
///
/// The original never sets their objective (`+32` of 40 bytes from `new`):
/// its addons get what was in the memory before. Measured: the first of a
/// run had 0 (four runs), 512 or 29548; five at once had 0, 2344102133,
/// 3193782640, 3193787632 and 0. Here it is the least that none has, so that
/// the missions the addons keep by it (`default_forest_fire_missions`) are
/// told apart, as there but for chance.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Tracked {
    fires: Vec<ForestFire>,
}

impl Tracked {
    /// Those a save kept (`sub_140531A40`, `tracked_fires` in `scene.xml`):
    /// the addons were told of them.
    pub fn of(fires: Vec<ForestFire>) -> Tracked {
        Tracked { fires }
    }

    pub fn fires(&self) -> &[ForestFire] {
        &self.fires
    }

    /// A tick: what began and what is out, `(began, place, objective)`.
    pub fn tick(&mut self, forest: &Forest) -> Vec<(bool, [f64; 3], u32)> {
        let mut said = Vec::new();
        if self.fires.is_empty() && forest.burning.is_empty() {
            return said;
        }
        self.fires.retain(|(key, at, id)| {
            let out = forest.index.get(key).is_some_and(|&i| forest.cells[i as usize].alight.is_empty());
            if out {
                said.push((false, *at, *id));
            }
            !out
        });
        for c in forest.burning() {
            if c.alight.len() > 5 && !self.fires.iter().any(|(key, _, _)| *key == c.key) {
                let at = [0, 1, 2].map(|k| (c.high[k] + c.low[k]) * 0.5);
                let id = (0..).find(|id| self.fires.iter().all(|f| f.2 != *id)).unwrap_or(0);
                self.fires.push((c.key, at, id));
                said.push((true, at, id));
            }
        }
        said
    }
}

#[cfg(test)]
mod tests;
