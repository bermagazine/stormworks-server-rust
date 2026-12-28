//! The world's rails (`reference/notes/rails.md`): the graph the original
//! builds from the `<train_tracks>` of every tile of the world, its
//! junctions, and the segments the trains are looked up on.
//!
//! * Each `<track>` of a tile is one node, at the tile's place plus the
//!   track's own (`sub_14047B300` tail, 0x14047C7D0..): the tile's
//!   `(1000 x, 0, 1000 z)` added to the `30`, `31`, `32` of its transform;
//!   its `<link>`s join it both ways to the tracks they name in the same
//!   tile (`sub_1401AECD0`).
//! * When every tile is in, nodes closer than a metre are made one, their
//!   links moved over (`sub_1401AF650`), the length and direction of every
//!   link worked out anew (`sub_1401B05F0`), and a segment made of every
//!   link, one each way, boxed 10 m around its two ends (`sub_1401AEFA0`).
//! * A rail junction (class 16 type 46) takes the nearest node with three
//!   links or more within 30 m (`sub_1401AF390`); its byte `+56` is the
//!   switch that the train tick reads.
//!
//! The graph keeps the original's order: nodes as the tiles' tracks come,
//! links as they were made, segments node by node and link by link. The
//! original keeps its segments in a tree (`sub_140701E60`) whose query
//! (`sub_1406FD650`) gives every segment whose box holds a point; which
//! order the tree gives them in was not read, and here they come in the
//! order they were made **[I]**.

use crate::xml;

/// A link of a node to another: the other node's place in [`Rails::nodes`],
/// how far it is and the direction to it (20 bytes in the original:
/// `+0` index, `+4` length, `+8` direction).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Link {
    pub to: u32,
    pub length: f32,
    pub dir: [f32; 3],
}

/// A node (64 bytes in the original): `+8` its place, `+32` its links,
/// `+56` the switch of a junction.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Node {
    pub position: [f64; 3],
    pub links: Vec<Link>,
    pub switch: bool,
}

/// A segment of rail from one node to another (32 bytes: `+0`, `+8` the
/// two nodes, `+16` length, `+20` direction), and the box it is kept in.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Segment {
    pub from: u32,
    pub to: u32,
    pub length: f32,
    pub dir: [f32; 3],
    pub low: [f64; 3],
    pub high: [f64; 3],
}

/// A `<track>` of a tile: its id, where it is in the tile, and the ids of
/// the tracks it links to.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Track {
    pub id: String,
    pub position: [f64; 3],
    pub links: Vec<String>,
}

/// The rails of the world.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Rails {
    pub nodes: Vec<Node>,
    pub segments: Vec<Segment>,
    /// The segments whose box reaches into a square of [`CELL`] metres (x,
    /// z), in their order: a bogie off the rails looks for one every tick.
    cells: std::collections::HashMap<[i32; 2], Vec<u32>>,
}

/// A side of the squares of [`Rails::cells`].
const CELL: f64 = 64.0;

fn cell(v: f64) -> i32 {
    (v / CELL).floor() as i32
}

/// How near two nodes are made one: under a metre (squared, in single
/// precision; `sub_1401AF650`).
const SAME: f32 = 1.0;
/// How far a segment's box reaches past its ends (`sub_1401AEFA0`).
const BOX: f64 = 10.0;

/// The `<train_tracks>` of a tile's file (`sub_140734BA0`, links
/// `sub_140727E30`).
pub fn parse_tracks(text: &str) -> Result<Vec<Track>, String> {
    let mut tracks: Vec<Track> = Vec::new();
    xml::walk(text, |path, tag| {
        match (path, tag.name) {
            (["definition", "train_tracks"], "track") => tracks.push(Track { id: tag.get("id").unwrap_or("").to_owned(), ..Track::default() }),
            (["definition", "train_tracks", "track"], "transform") => {
                let track = tracks.last_mut().expect("inside a track");
                for (name, at) in [("30", 0), ("31", 1), ("32", 2)] {
                    if let Some(value) = tag.get(name) {
                        track.position[at] = value.trim().parse().map_err(|_| format!("a track's transform has {name}={value:?}"))?;
                    }
                }
            }
            (["definition", "train_tracks", "track", "links"], "link") => {
                let track = tracks.last_mut().expect("inside a track");
                track.links.push(tag.get("id").unwrap_or("").to_owned());
            }
            _ => {}
        }
        Ok(())
    })?;
    Ok(tracks)
}

impl Rails {
    /// The tracks of the tile at `(x, z)` of the grid of tiles: a node for
    /// each, then each track's links (`sub_14047B300`, 0x14047C7D0..
    /// 0x14047CA40). The tile's place is `(float)(x * 1000.0f)` added to
    /// the track's (double) place, nothing to its height. A link to an id
    /// the tile does not have is left out.
    pub fn add_tile(&mut self, x: i32, z: i32, tracks: &[Track]) {
        let first = self.nodes.len() as u32;
        let (dx, dz) = (f64::from(x as f32 * 1000.0), f64::from(z as f32 * 1000.0));
        for t in tracks {
            self.nodes.push(Node { position: [dx + t.position[0], t.position[1] + 0.0, dz + t.position[2]], links: Vec::new(), switch: false });
        }
        for (i, t) in tracks.iter().enumerate() {
            for id in &t.links {
                if let Some(j) = tracks.iter().position(|o| &o.id == id) {
                    self.link(first + i as u32, first + j as u32);
                }
            }
        }
    }

    /// Joins two nodes both ways (`sub_1401AECD0`): nothing when they are
    /// the same, or when the first links to the second already (the second
    /// is not looked at; a duplicate there goes in [`Rails::finish`]).
    pub fn link(&mut self, a: u32, b: u32) {
        if a == b || self.nodes[a as usize].links.iter().any(|l| l.to == b) {
            return;
        }
        let (pa, pb) = (self.nodes[a as usize].position, self.nodes[b as usize].position);
        let d = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
        let length = (d[1] * d[1] + d[0] * d[0] + d[2] * d[2]).sqrt() as f32;
        let l = f64::from(length);
        let dir = [(d[0] / l) as f32, (d[1] / l) as f32, (d[2] / l) as f32];
        self.nodes[a as usize].links.push(Link { to: b, length, dir });
        self.nodes[b as usize].links.push(Link { to: a, length, dir: dir.map(|v| -v) });
    }

    /// What the world does once every tile is in (`sub_1404F2B00`):
    /// [`Rails::merge`], [`Rails::measure`], [`Rails::cut`].
    pub fn finish(&mut self) {
        self.merge();
        self.measure();
        self.cut();
    }

    /// Nodes under a metre apart made one (`sub_1401AF650`) **[D]**: for
    /// each pair (`a` before `b`) that close, every link to `b` goes to
    /// `a` instead - one of `a`'s own is dropped - and `a` gets a link back
    /// to its owner (no length, no direction; [`Rails::measure`] gives
    /// them); links past `b` count one less; `b` goes. Then each node's
    /// links to the same node are cut down to the first. The original's
    /// indices are kept as they are made, also where a link it gave `a`
    /// is then looked at again in the same pass.
    fn merge(&mut self) {
        let mut a = 0usize;
        while a < self.nodes.len() {
            let mut b = a + 1;
            while b < self.nodes.len() {
                let (pa, pb) = (self.nodes[a].position, self.nodes[b].position);
                let (dz, dy, dx) = (pb[2] - pa[2], pb[1] - pa[1], pb[0] - pa[0]);
                if ((dx * dx + dy * dy + dz * dz) as f32) < SAME {
                    let (ai, bi) = (a as u32, b as u32);
                    for owner in 0..self.nodes.len() {
                        let mut k = 0usize;
                        while k < self.nodes[owner].links.len() {
                            let to = self.nodes[owner].links[k].to;
                            if to == bi {
                                if owner == a {
                                    self.nodes[owner].links.remove(k);
                                    continue;
                                }
                                self.nodes[owner].links[k].to = ai;
                                let back = if owner as u32 > bi { owner as u32 - 1 } else { owner as u32 };
                                self.nodes[a].links.push(Link { to: back, length: 0.0, dir: [0.0; 3] });
                            } else if to > bi {
                                self.nodes[owner].links[k].to = to - 1;
                            }
                            k += 1;
                        }
                    }
                    self.nodes.remove(b);
                    continue;
                }
                b += 1;
            }
            a += 1;
        }
        for node in &mut self.nodes {
            let mut i = 0;
            while i < node.links.len() {
                let mut j = i + 1;
                while j < node.links.len() {
                    if node.links[j].to == node.links[i].to {
                        node.links.remove(j);
                    } else {
                        j += 1;
                    }
                }
                i += 1;
            }
        }
    }

    /// Every link's length and direction from the two nodes' places
    /// (`sub_1401B05F0`): the length in single precision, the direction the
    /// difference over it.
    fn measure(&mut self) {
        for i in 0..self.nodes.len() {
            for k in 0..self.nodes[i].links.len() {
                let p = self.nodes[i].position;
                let to = self.nodes[i].links[k].to as usize;
                let Some(q) = self.nodes.get(to).map(|n| n.position) else { continue };
                let (dz, dx, dy) = (q[2] - p[2], q[0] - p[0], q[1] - p[1]);
                let length = (dy * dy + dx * dx + dz * dz).sqrt() as f32;
                let l = f64::from(length);
                let link = &mut self.nodes[i].links[k];
                link.length = length;
                link.dir = [(dx / l) as f32, (dy / l) as f32, (dz / l) as f32];
            }
        }
    }

    /// A segment of every link, from its node to the one it names, in a
    /// box 10 m past the two ends (`sub_1401AEFA0`).
    fn cut(&mut self) {
        self.segments.clear();
        self.cells.clear();
        for (i, node) in self.nodes.iter().enumerate() {
            for link in &node.links {
                let Some(other) = self.nodes.get(link.to as usize) else { continue };
                let (a, b) = (node.position, other.position);
                let low = [0, 1, 2].map(|k| (if b[k] <= a[k] { b[k] } else { a[k] }) - BOX);
                let high = [0, 1, 2].map(|k| (if a[k] <= b[k] { b[k] } else { a[k] }) + BOX);
                for x in cell(low[0])..=cell(high[0]) {
                    for z in cell(low[2])..=cell(high[2]) {
                        self.cells.entry([x, z]).or_default().push(self.segments.len() as u32);
                    }
                }
                self.segments.push(Segment { from: i as u32, to: link.to, length: link.length, dir: link.dir, low, high });
            }
        }
    }

    /// The segments whose box holds a point (`sub_1406FD650` with a box of
    /// no size).
    pub fn segments_at(&self, p: [f64; 3]) -> impl Iterator<Item = &Segment> + '_ {
        let near = self.cells.get(&[cell(p[0]), cell(p[2])]).map_or(&[][..], |c| &c[..]);
        near.iter().map(|&i| &self.segments[i as usize]).filter(move |s| (0..3).all(|k| s.low[k] <= p[k] && p[k] <= s.high[k]))
    }

    /// The nearest node with three links or more within `radius` of a place
    /// (`sub_1401AF390`) **[D]**: distances squared in single precision,
    /// the first of equals.
    pub fn nearest_junction(&self, at: [f64; 3], radius: f32) -> Option<u32> {
        let mut best = (f32::MAX, None);
        for (i, node) in self.nodes.iter().enumerate() {
            if node.links.len() < 3 {
                continue;
            }
            let p = node.position;
            let d = ((p[1] - at[1]) * (p[1] - at[1]) + (p[0] - at[0]) * (p[0] - at[0]) + (p[2] - at[2]) * (p[2] - at[2])) as f32;
            if best.0 > d && radius * radius > d {
                best = (d, Some(i as u32));
            }
        }
        best.1
    }

    /// Sets a junction's switch (a type-46 gate, `sub_1402D7680` case 0x2E).
    pub fn set_switch(&mut self, node: u32, on: bool) {
        if let Some(n) = self.nodes.get_mut(node as usize) {
            n.switch = on;
        }
    }

    /// The index of the last link of `from` to `to` (the original's search
    /// keeps the last match), if any.
    pub fn link_index(&self, from: u32, to: u32) -> Option<usize> {
        self.nodes.get(from as usize)?.links.iter().rposition(|l| l.to == to)
    }

    /// The rails of a world: the `<train_tracks>` of each tile `(x, z,
    /// text)` in the order given, then [`Rails::finish`]. A tile whose file
    /// does not parse adds nothing.
    pub fn of_tiles<'a>(tiles: impl IntoIterator<Item = (i32, i32, &'a str)>) -> Rails {
        let mut rails = Rails::default();
        for (x, z, text) in tiles {
            if let Ok(tracks) = parse_tracks(text) {
                rails.add_tile(x, z, &tracks);
            }
        }
        rails.finish();
        rails
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tile(tracks: &[(&str, [f64; 3], &[&str])]) -> String {
        let mut text = String::from("<?xml version=\"1.0\"?><definition><train_tracks>");
        for (id, p, links) in tracks {
            text += &format!("<track id=\"{id}\"><transform 00=\"1\" 30=\"{}\" 31=\"{}\" 32=\"{}\"/><links>", p[0], p[1], p[2]);
            for l in *links {
                text += &format!("<link id=\"{l}\"/>");
            }
            text += "</links></track>";
        }
        text + "</train_tracks></definition>"
    }

    #[test]
    fn a_tiles_tracks_are_parsed_as_the_game_writes_them() {
        let text = "<definition><train_tracks>\n\t\t<track id=\"train_track_0\">\n\t\t\t<transform 30=\"-498.44989\" 31=\"15.96151\" 32=\"-501.54483\"/>\n\t\t\t<links>\n\t\t\t\t<link id=\"train_track_3\"/>\n\t\t\t</links>\n\t\t</track>\n</train_tracks></definition>";
        let tracks = parse_tracks(text).unwrap();
        assert_eq!(tracks, vec![Track { id: "train_track_0".into(), position: [-498.44989, 15.96151, -501.54483], links: vec!["train_track_3".into()] }]);
    }

    #[test]
    fn tracks_of_two_tiles_meet_where_their_ends_lie_within_a_metre() {
        // A straight line along x over two tiles: the last track of tile 0
        // at x = 500 and the first of tile 1 at x = -499.6 (1000 - 499.6 =
        // 500.4) are made one.
        let a = tile(&[("a", [0.0, 10.0, 0.0], &["b"]), ("b", [500.0, 10.0, 0.0], &["a"])]);
        let b = tile(&[("c", [-499.6, 10.0, 0.0], &["d"]), ("d", [0.0, 10.0, 0.0], &["c"])]);
        let rails = Rails::of_tiles([(0, 0, a.as_str()), (1, 0, b.as_str())]);
        assert_eq!(rails.nodes.len(), 3);
        assert_eq!(rails.nodes.iter().map(|n| n.position[0]).collect::<Vec<_>>(), [0.0, 500.0, 1000.0]);
        let to = |i: usize| rails.nodes[i].links.iter().map(|l| l.to).collect::<Vec<_>>();
        assert_eq!((to(0), to(1), to(2)), (vec![1], vec![0, 2], vec![1]));
        // Lengths and directions from the places, both ways.
        let l = rails.nodes[1].links[1];
        assert_eq!((l.length, l.dir), (500.0, [1.0, 0.0, 0.0]));
        assert_eq!(rails.nodes[2].links[0].dir, [-1.0, 0.0, 0.0]);
        // A segment for each link, each way, boxed 10 m past its ends.
        assert_eq!(rails.segments.len(), 4);
        assert_eq!(rails.segments[1], Segment { from: 1, to: 0, length: 500.0, dir: [-1.0, 0.0, 0.0], low: [-10.0, 0.0, -10.0], high: [510.0, 20.0, 10.0] });
        // The squares give what going through all of them would.
        for p in (-60..1100).step_by(7).flat_map(|x| [-11.0, -10.0, 0.0, 9.5, 64.0].map(|z| [f64::from(x), 5.0, z])) {
            let all: Vec<_> = rails.segments.iter().filter(|s| (0..3).all(|k| s.low[k] <= p[k] && p[k] <= s.high[k])).collect();
            assert_eq!(rails.segments_at(p).collect::<Vec<_>>(), all, "{p:?}");
        }
        assert_eq!(rails.segments_at([700.0, 10.0, 3.0]).map(|s| (s.from, s.to)).collect::<Vec<_>>(), [(1, 2), (2, 1)]);
    }

    #[test]
    fn a_junction_is_the_nearest_node_of_three_links_within_reach() {
        // A Y: the stem from 0 to 1, two branches from 1.
        let t = tile(&[("s", [0.0, 0.0, 0.0], &["j"]), ("j", [0.0, 0.0, 20.0], &["s", "l", "r"]), ("l", [-5.0, 0.0, 60.0], &["j"]), ("r", [5.0, 0.0, 60.0], &["j"])]);
        let mut rails = Rails::of_tiles([(0, 0, t.as_str())]);
        assert_eq!(rails.nearest_junction([0.0, 0.0, 0.0], 30.0), Some(1));
        assert_eq!(rails.nearest_junction([0.0, 0.0, -11.0], 30.0), None);
        rails.set_switch(1, true);
        assert!(rails.nodes[1].switch);
        assert_eq!(rails.link_index(1, 3), Some(2));
    }

    #[test]
    fn a_merged_node_keeps_the_links_of_both_and_no_link_to_itself() {
        // Two tracks a metre's fraction apart, each linked to a third: the
        // pair is one node linked to both others.
        let t = tile(&[("p", [0.0, 0.0, 0.0], &["q"]), ("q", [0.0, 0.0, 50.0], &["p"]), ("r", [0.0, 0.0, 50.5], &["s"]), ("s", [0.0, 0.0, 100.0], &["r"])]);
        let rails = Rails::of_tiles([(0, 0, t.as_str())]);
        assert_eq!(rails.nodes.len(), 3);
        let to = |i: usize| rails.nodes[i].links.iter().map(|l| l.to).collect::<Vec<_>>();
        assert_eq!((to(0), to(1), to(2)), (vec![1], vec![0, 2], vec![1]));
        assert!((rails.nodes[1].links[1].length - 50.0).abs() < 1e-4);
    }
}
