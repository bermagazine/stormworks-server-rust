//! The world's path nodes and the way between two places over them, as
//! `server.pathfind` and `server.pathfindOcean` find it (addresses of
//! 1.15.33; `reference/notes/npc_creatures_ai.md` 5).
//!
//! * The nodes a playlist places (components of type 11) are kept with the
//!   world (`grid+264`, saved as `tiles/addon_nodes`). From them, and from
//!   every cell of the grid without a tile, the graph is made when the
//!   world is created or loaded (`sub_1404D8A00`).
//! * A point within 10 m of a node there is already is that node
//!   (`sub_1404D8560`, `sub_1404D86A0`); links go both ways, each as long
//!   as the line between its ends (`sub_1404D3580`).
//! * The search (`sub_1404D9330`) is an A* of at most 512 nodes, its heap
//!   and the order it meets nodes in kept as they are: among ways of the
//!   same length the original's is given.

use crate::hash::{HashMap, HashSet};

/// A path node as its playlist has it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PlacedNode {
    /// x and z.
    pub at: [f32; 2],
    /// The component's `name`: the tags, comma separated.
    pub tags: String,
    /// The places in the list of the nodes it leads to.
    pub links: Vec<u32>,
}

#[derive(Debug, Clone)]
struct Node {
    at: [f32; 2],
    edges: Vec<(u32, f32)>,
    tags: Vec<String>,
    /// Which leaf of the original's quadtree it is in: nodes are met leaf
    /// by leaf, in a leaf as they came.
    leaf: u8,
}

/// The graph of one world's grid.
#[derive(Debug, Clone, Default)]
pub struct PathGraph {
    nodes: Vec<Node>,
    /// The nodes by squares of [`BUCKET`] metres, while the graph is made.
    buckets: HashMap<(i32, i32), Vec<u32>>,
    /// The nodes in the order the quadtree gives them.
    order: Vec<u32>,
}

/// `grid+616`, and `grid+620` its square: how near a point is the node's.
const SAME: f32 = 10.0;
const SAME_SQUARED: f32 = 100.0;
const BUCKET: f32 = 32.0;
/// How far from a place its nearest node is looked for (each axis).
const REACH: f32 = 10_000.0;
/// Most nodes a search takes out of its heap.
const EXPANSIONS: u32 = 0x200;
/// How far a node of the way found is moved about at most, unless a tag
/// `precision=` of it says.
const JITTER: f32 = 40.0;
/// Placed nodes further out than this, or at no number, are left out: with
/// one in the heap a search might never end (its repair waits for an order
/// a cost that is no number does not have).
const FARTHEST: f32 = 1.0e30;

/// The leaf of the quadtree at `grid+160` (centre 0, 0; `sub_140752750`): a
/// node's box is 20 m wide, so it goes four levels down, the centre moved
/// by 256, 128, 64 and 32 m.
fn leaf([x, z]: [f32; 2]) -> u8 {
    let (mut cx, mut cz, mut step, mut path) = (0.0f32, 0.0f32, 256.0f32, 0u8);
    for _ in 0..4 {
        let (right, up) = (cx <= x, cz <= z);
        path = path << 2 | u8::from(right) | u8::from(up) << 1;
        cx += if right { step } else { -step };
        cz += if up { step } else { -step };
        step *= 0.5;
    }
    path
}

fn squared(a: [f32; 2], b: [f32; 2]) -> f32 {
    (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1])
}

/// The octile distance (`sub_1404D9260`).
fn heuristic(a: [f32; 2], b: [f32; 2]) -> f32 {
    let (dx, dz) = ((a[0] - b[0]).abs(), (a[1] - b[1]).abs());
    let least = dx.min(dz);
    ((dz + dx) - (least + least)) + least * std::f32::consts::SQRT_2
}

impl PathGraph {
    /// The graph of the placed nodes and of the cells about `tiles` that
    /// have none, for a grid of `size` cells about `centre`
    /// (`sub_1404D8A00`).
    pub fn new(placed: &[PlacedNode], tiles: &HashSet<(i32, i32)>, centre: (i32, i32), size: (i32, i32)) -> PathGraph {
        let mut g = PathGraph::default();
        let usable = |n: &&PlacedNode| n.at.iter().all(|v| v.abs() < FARTHEST);
        for one in placed.iter().filter(usable) {
            let a = g.find_or_make(one.at);
            g.tag(a, &one.tags);
            for link in &one.links {
                let Some(other) = placed.get(*link as usize).filter(usable) else { continue };
                let b = g.find_or_make(other.at);
                g.tag(b, &other.tags);
                g.connect(a, b);
                g.connect(b, a);
            }
        }
        g.open_sea(tiles, centre, size);
        g.buckets = HashMap::default();
        g.order = (0..g.nodes.len() as u32).collect();
        g.order.sort_by_key(|n| g.nodes[*n as usize].leaf);
        g
    }

    /// The corners of each cell without a tile, from one cell before the
    /// tiles to one after them, joined with each other: open sea. A corner
    /// that has a tile on both sides of it is only taken when there is a
    /// node already.
    fn open_sea(&mut self, tiles: &HashSet<(i32, i32)>, centre: (i32, i32), size: (i32, i32)) {
        let (mut min, mut max) = (centre, centre);
        for (x, z) in tiles {
            min = (min.0.min(*x), min.1.min(*z));
            max = (max.0.max(*x), max.1.max(*z));
        }
        let on_grid = |v: i32, c: i32, size: i32| v >= c - size / 2 && v < c + size / 2;
        for x in min.0 - 1..=max.0 + 1 {
            for z in min.1 - 1..=max.1 + 1 {
                if !on_grid(x, centre.0, size.0) || !on_grid(z, centre.1, size.1) || tiles.contains(&(x, z)) {
                    continue;
                }
                let corner = |i: i32, j: i32| [i as f32 * 1000.0 + (x as f32 * 1000.0 - 500.0), j as f32 * 1000.0 + (z as f32 * 1000.0 - 500.0)];
                let mut corners = [None; 4];
                for (k, (i, j)) in [(0, 0), (0, 1), (1, 0), (1, 1)].into_iter().enumerate() {
                    let beside = tiles.contains(&(x + if i == 0 { -1 } else { 1 }, z)) && tiles.contains(&(x, z + if j == 0 { -1 } else { 1 }));
                    corners[k] = if beside {
                        self.find(corner(i, j))
                    } else {
                        let node = self.find_or_make(corner(i, j));
                        self.tag(node, "ocean_path");
                        Some(node)
                    };
                }
                for (a, b) in [(0, 1), (1, 3), (3, 2), (2, 0), (0, 3), (1, 2)] {
                    if let (Some(a), Some(b)) = (corners[a], corners[b]) {
                        self.connect(a, b);
                        self.connect(b, a);
                    }
                }
            }
        }
    }

    /// The first node, in the quadtree's order, less than 10 m away.
    fn find(&self, at: [f32; 2]) -> Option<u32> {
        let cell = |v: f32| (v / BUCKET).floor() as i32;
        let mut best: Option<(u8, u32)> = None;
        for x in cell(at[0] - SAME)..=cell(at[0] + SAME) {
            for z in cell(at[1] - SAME)..=cell(at[1] + SAME) {
                for n in self.buckets.get(&(x, z)).into_iter().flatten() {
                    let node = &self.nodes[*n as usize];
                    if SAME_SQUARED > squared(node.at, at) && best.is_none_or(|b| (node.leaf, *n) < b) {
                        best = Some((node.leaf, *n));
                    }
                }
            }
        }
        best.map(|(_, n)| n)
    }

    fn find_or_make(&mut self, at: [f32; 2]) -> u32 {
        if let Some(node) = self.find(at) {
            return node;
        }
        let node = self.nodes.len() as u32;
        self.nodes.push(Node { at, edges: Vec::new(), tags: Vec::new(), leaf: leaf(at) });
        self.buckets.entry(((at[0] / BUCKET).floor() as i32, (at[1] / BUCKET).floor() as i32)).or_default().push(node);
        node
    }

    /// Every piece of `tags` the node has not yet (`sub_1404D8810`).
    fn tag(&mut self, node: u32, tags: &str) {
        let have = &mut self.nodes[node as usize].tags;
        for tag in tags.split(',') {
            if !have.iter().any(|t| t == tag) {
                have.push(tag.to_owned());
            }
        }
    }

    fn connect(&mut self, a: u32, b: u32) {
        let length = squared(self.nodes[b as usize].at, self.nodes[a as usize].at).sqrt();
        let edges = &mut self.nodes[a as usize].edges;
        if !edges.iter().any(|(to, _)| *to == b) {
            edges.push((b, length));
        }
    }

    /// The nearest node to a place (`sub_1404D9130`).
    fn nearest(&self, at: [f32; 2]) -> Option<u32> {
        let near = |v: f32, c: f32| v - SAME <= c + REACH && c - REACH <= v + SAME;
        let mut best = (f32::MAX, None);
        for n in &self.order {
            let p = self.nodes[*n as usize].at;
            if near(p[0], at[0]) && near(p[1], at[1]) {
                let d = squared(p, at);
                if best.0 > d {
                    best = (d, Some(*n));
                }
            }
        }
        best.1
    }

    /// Whether a node may be gone to (`sub_1404D9AD0`): it has every tag of
    /// `required` and none of `avoided`.
    fn may_enter(&self, node: u32, required: &[String], avoided: &[String]) -> bool {
        let tags = &self.nodes[node as usize].tags;
        required.iter().all(|r| tags.contains(r)) && !tags.iter().any(|t| avoided.contains(t))
    }

    /// The way from one place to another (`sub_1404D9330`): the nodes from
    /// the one nearest the start to the one nearest the end, each but the
    /// last moved about by up to 40 m or its `precision=`; when the end is
    /// not reached, the way to the node met that is nearest to it, that one
    /// twice and none moved; when there is no node at either, one point at
    /// most 1000 m towards the end. `rand` is the original's (15 bits).
    pub fn path(&self, from: [f32; 2], to: [f32; 2], required: &[String], avoided: &[String], mut rand: impl FnMut() -> u32) -> Vec<[f32; 2]> {
        let (Some(start), Some(goal)) = (self.nearest(from), self.nearest(to)) else {
            let (mut dx, mut dz) = (to[0] - from[0], to[1] - from[1]);
            let length = (dz * dz + dx * dx).sqrt();
            if length > 1000.0 {
                dz = dz * 1000.0 / length;
                dx = dx * 1000.0 / length;
            }
            return vec![[from[0] + dx, from[1] + dz]];
        };
        let place = |n: u32| self.nodes[n as usize].at;
        let goal_at = place(goal);
        let mut search = Search::default();
        search.meet(start, None, 0.0, heuristic(place(start), goal_at));
        for _ in 0..EXPANSIONS {
            let Some(at) = search.pop() else { break };
            search.met[at as usize].closed = true;
            let (node, g) = (search.met[at as usize].node, search.met[at as usize].g);
            for (to, length) in &self.nodes[node as usize].edges {
                if !self.may_enter(*to, required, avoided) {
                    continue;
                }
                let cost = length + g;
                match search.by_node.get(to).copied() {
                    None => search.meet(*to, Some(at), cost, heuristic(place(*to), goal_at)),
                    Some(known) => {
                        let known = &mut search.met[known as usize];
                        if !known.closed && known.g > cost {
                            known.parent = Some(at);
                            known.g = cost;
                            while !search.repair(0, 1) {}
                            while !search.repair(0, 2) {}
                        }
                    }
                }
                if *to == goal {
                    let mut way = vec![goal_at];
                    let mut step = Some(at);
                    while let Some(k) = step {
                        let met = &search.met[k as usize];
                        let node = &self.nodes[met.node as usize];
                        let by = precision(&node.tags);
                        let mut moved = || {
                            let u = (rand() & 0x7FFF) as f32 / 32767.0;
                            (u + u) * by - by
                        };
                        let dx = moved();
                        let dz = moved();
                        way.push([dx + node.at[0], dz + node.at[1]]);
                        step = met.parent;
                    }
                    way.reverse();
                    return way;
                }
            }
        }
        let mut nearest = 0;
        for (k, met) in search.met.iter().enumerate() {
            if search.met[nearest].h > met.h {
                nearest = k;
            }
        }
        let mut way = vec![place(search.met[nearest].node)];
        let mut step = Some(nearest as u32);
        while let Some(k) = step {
            way.push(place(search.met[k as usize].node));
            step = search.met[k as usize].parent;
        }
        way.reverse();
        way
    }

    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }
}

/// How far a node of a way is moved: what follows the first ten bytes of
/// its last tag with `precision=` in it, read as `atof` reads.
fn precision(tags: &[String]) -> f32 {
    let mut by = JITTER;
    for tag in tags.iter().filter(|t| t.contains("precision=")) {
        by = tag.get(10..).map_or(0.0, leading_number);
    }
    by
}

/// The number a text begins with, 0 for none.
fn leading_number(text: &str) -> f32 {
    let text = text.trim_start();
    let mut end = 0;
    for (k, c) in text.char_indices() {
        if !(c.is_ascii_digit() || c == '.' || (k == 0 && (c == '-' || c == '+'))) {
            break;
        }
        end = k + 1;
    }
    text[..end].parse::<f64>().map_or(0.0, |v| v as f32)
}

struct Met {
    node: u32,
    parent: Option<u32>,
    g: f32,
    h: f32,
    closed: bool,
}

/// A search's nodes in the order they were met, and its heap of them.
#[derive(Default)]
struct Search {
    met: Vec<Met>,
    by_node: HashMap<u32, u32>,
    heap: Vec<u32>,
}

impl Search {
    fn cost(&self, slot: usize) -> f32 {
        let met = &self.met[self.heap[slot] as usize];
        met.h + met.g
    }

    /// A node met for the first time, into the heap (`sub_140729120`).
    fn meet(&mut self, node: u32, parent: Option<u32>, g: f32, h: f32) {
        let k = self.met.len() as u32;
        self.met.push(Met { node, parent, g, h, closed: false });
        self.by_node.insert(node, k);
        self.heap.push(k);
        let mut at = self.heap.len() - 1;
        while at > 0 {
            let above = (at - 1) / 2;
            if self.cost(above) <= self.cost(at) {
                break;
            }
            self.heap.swap(above, at);
            at = above;
        }
    }

    /// The cheapest, out of the heap (`sub_140728EF0`): of two children as
    /// cheap as each other the second is moved up.
    fn pop(&mut self) -> Option<u32> {
        if self.heap.is_empty() {
            return None;
        }
        let first = self.heap.swap_remove(0);
        let mut at = 0;
        loop {
            let (left, right) = (2 * at + 1, 2 * at + 2);
            let child = if right < self.heap.len() && self.cost(right) <= self.cost(left) { right } else { left };
            if child >= self.heap.len() || self.cost(at) <= self.cost(child) {
                return Some(first);
            }
            self.heap.swap(at, child);
            at = child;
        }
    }

    /// `sub_140751B90`: whether slot `a` is no dearer than slot `b` and `b`
    /// than what is under it; if not, one exchange towards that.
    fn repair(&mut self, a: usize, b: usize) -> bool {
        if a >= self.heap.len() || b >= self.heap.len() {
            return true;
        }
        if self.cost(a) <= self.cost(b) {
            let mut good = true;
            for child in [2 * b + 1, 2 * b + 2] {
                while good && child < self.heap.len() && !self.repair(b, child) {
                    good = self.cost(a) <= self.cost(b);
                }
            }
            if good {
                return true;
            }
        }
        self.heap.swap(a, b);
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tags(list: &[&str]) -> Vec<String> {
        list.iter().map(|t| (*t).to_owned()).collect()
    }

    /// Three nodes in a line, the middle one of a size of its own, and a
    /// way round it.
    fn placed() -> Vec<PlacedNode> {
        let node = |x: f32, z: f32, tags: &str, links: &[u32]| PlacedNode { at: [x, z], tags: tags.into(), links: links.to_vec() };
        vec![
            node(0.0, 0.0, "ocean_path,precision=3", &[1, 3]),
            node(1000.0, 0.0, "ocean_path,size=null", &[2]),
            node(2000.0, 0.0, "ocean_path", &[]),
            node(1000.0, 900.0, "ocean_path,precision=0", &[2]),
        ]
    }

    /// Every cell of the grid a tile: no open sea.
    fn all_land() -> HashSet<(i32, i32)> {
        (-8..8).flat_map(|x| (-8..8).map(move |z| (x, z))).collect()
    }

    #[test]
    fn the_shortest_way_is_given_with_its_nodes_moved_but_the_last() {
        let g = PathGraph::new(&placed(), &all_land(), (0, 0), (16, 16));
        assert_eq!(g.len(), 4);
        // rand 0: every node 1 * precision down.
        let way = g.path([10.0, 5.0], [2100.0, 0.0], &tags(&["ocean_path"]), &[], || 0);
        assert_eq!(way, [[-3.0, -3.0], [960.0, -40.0], [2000.0, 0.0]]);
        // The largest draw: up as far.
        let way = g.path([10.0, 5.0], [2100.0, 0.0], &tags(&["ocean_path"]), &[], || 0x7FFF);
        assert_eq!(way, [[3.0, 3.0], [1040.0, 40.0], [2000.0, 0.0]]);
    }

    #[test]
    fn avoided_tags_are_gone_round_and_missing_ones_stop_the_way() {
        let g = PathGraph::new(&placed(), &all_land(), (0, 0), (16, 16));
        let way = g.path([0.0, 0.0], [2000.0, 0.0], &[], &tags(&["size=null"]), || 0);
        assert_eq!(way, [[-3.0, -3.0], [1000.0, 900.0], [2000.0, 0.0]]);
        // Nothing may be entered: the start, twice, as it is.
        let way = g.path([0.0, 0.0], [2000.0, 0.0], &tags(&["road"]), &[], || 0);
        assert_eq!(way, [[0.0, 0.0], [0.0, 0.0]]);
    }

    #[test]
    fn without_nodes_the_way_is_a_point_towards_the_end() {
        let g = PathGraph::new(&[], &all_land(), (0, 0), (16, 16));
        assert!(g.is_empty());
        assert_eq!(g.path([100.0, 0.0], [3100.0, 4000.0], &[], &[], || 0), [[700.0, 800.0]]);
        assert_eq!(g.path([100.0, 0.0], [200.0, 50.0], &[], &[], || 0), [[200.0, 50.0]]);
    }

    /// A node a playlist puts at no number, or beyond any map, is not in the
    /// graph; the links of the others stay theirs.
    #[test]
    fn a_node_at_no_place_is_left_out() {
        let mut nodes = placed();
        for (k, at) in [[f32::NAN, 0.0], [0.0, f32::INFINITY], [3.0e38, 3.0e38]].into_iter().enumerate() {
            nodes.insert(k, PlacedNode { at, tags: "ocean_path".into(), links: vec![3, 4] });
        }
        for node in &mut nodes[3..] {
            node.links.iter_mut().for_each(|l| *l += 3);
            node.links.extend([0, 1, 2]);
        }
        let g = PathGraph::new(&nodes, &all_land(), (0, 0), (16, 16));
        assert_eq!(g.len(), 4);
        let way = g.path([10.0, 5.0], [2100.0, 0.0], &tags(&["ocean_path"]), &[], || 0);
        assert_eq!(way, [[-3.0, -3.0], [960.0, -40.0], [2000.0, 0.0]]);
    }

    /// A cell without a tile has its corners as nodes, joined with each
    /// other; a node a playlist put there is the same one.
    #[test]
    fn cells_without_a_tile_are_open_sea() {
        let mut tiles = all_land();
        tiles.remove(&(2, 0));
        tiles.remove(&(3, 0));
        let g = PathGraph::new(&[], &tiles, (0, 0), (16, 16));
        // Of the first cell the corners towards the second, of the second
        // those towards the first: they have no tile on one side.
        assert_eq!(g.len(), 2);
        let way = g.path([2500.0, -500.0], [2500.0, 500.0], &tags(&["ocean_path"]), &[], || 0);
        assert_eq!(way, [[2460.0, -540.0], [2500.0, 500.0]]);
        let shore = [PlacedNode { at: [2505.0, -500.0], tags: "size=small".into(), links: Vec::new() }];
        let g = PathGraph::new(&shore, &tiles, (0, 0), (16, 16));
        assert_eq!(g.len(), 2);
        assert_eq!(g.nodes[0].tags, ["size=small", "ocean_path"]);
    }

    /// The nearest of four as near as each other is the one the quadtree
    /// gives first.
    #[test]
    fn the_first_leaf_wins_a_tie() {
        let mut tiles = all_land();
        for x in -1..=1 {
            for z in -1..=1 {
                tiles.remove(&(x, z));
            }
        }
        let g = PathGraph::new(&[], &tiles, (0, 0), (16, 16));
        assert_eq!(g.nodes[g.nearest([0.0, 0.0]).unwrap() as usize].at, [-500.0, -500.0]);
        assert_eq!(leaf([-500.0, -500.0]), 0);
        assert_eq!(leaf([500.0, 500.0]), 0xFF);
        assert_eq!(leaf([500.0, -500.0]), 0b01010101);
    }
}
